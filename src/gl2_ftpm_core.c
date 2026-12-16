/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Self-contained, freestanding, position-independent GL2 resident fTPM monitor.
 * Runs exclusively in Apple Silicon Guarded Level 2 (GL2) inside SPRR slot 0
 * (G:RX, N:--), accessing:
 *   - STATE   at base + 0x10000 (SPRR slot 1: G:RW, N:--)
 *   - RO_VIEW at base + 0x20000 (SPRR slot 8: G:RW, N:RO)
 *   - MAILBOX at base + 0x30000 (SPRR slot 3: G:RW, N:RW)
 *
 * Implements:
 *   - Hardware-seeded, non-exportable NIST P-256 ECDSA AK at handle 0x80000000
 *   - Real TCG TPM 2.0 Locality-0 command processor with adversarial policy
 *     enforcement (refuses PCR_Allocate, Clear, FlushContext(AK), Quote(AK),
 *     HierarchyChangeAuth from Locality 0)
 *   - aurora-platform#89 attestation quote (TPMS_ATTEST + ECDSA P-256
 *     TPMT_SIGNATURE + domain-separated binding digest d)
 *   - Remotely verifiable ECDSA P-256 GL2 quote and PCR-bound AEAD Seal/Unseal
 *   - Owner-tracked spinlock synchronized with gl2_ftpm_abort unwinding
 */

#include <stddef.h>
#include <stdint.h>

#include "gl2_ftpm_abi.h"
#include "gl2_ftpm_sha256.h"
#include "gl2_ftpm_p256.h"
#include "gl2_ppl.h"

/* Enforce ABI offsets shared with gl2_ftpm_entry.S at compile time */
_Static_assert(offsetof(struct gl2_ftpm_state, magic) == GL2_STATE_OFF_MAGIC,
	       "magic offset mismatch");
_Static_assert(offsetof(struct gl2_ftpm_state, lock) == GL2_STATE_OFF_LOCK,
	       "lock offset mismatch");
_Static_assert(offsetof(struct gl2_ftpm_state, cpu_table_lock) == GL2_STATE_OFF_CPU_LOCK,
	       "cpu_table_lock offset mismatch");
_Static_assert(offsetof(struct gl2_ftpm_state, cpu_mpidr) == GL2_STATE_OFF_CPU_MPIDR,
	       "cpu_mpidr offset mismatch");
_Static_assert(offsetof(struct gl2_ftpm_ro_view, ppl_trap_count) == GL2_RO_OFF_TRAP_CNT,
	       "ppl_trap_count offset mismatch");
_Static_assert(offsetof(struct gl2_ftpm_ro_view, ppl_last_trap_esr) == GL2_RO_OFF_TRAP_ESR,
	       "ppl_last_trap_esr offset mismatch");
_Static_assert(offsetof(struct gl2_ftpm_ro_view, ppl_last_trap_elr) == GL2_RO_OFF_TRAP_ELR,
	       "ppl_last_trap_elr offset mismatch");
_Static_assert(sizeof(struct gl2_ftpm_state) <= GL2_FTPM_STATE_SIZE,
	       "gl2_ftpm_state exceeds 64 KiB STATE slot");
_Static_assert(sizeof(struct gl2_ftpm_ro_view) <= GL2_FTPM_RO_SIZE,
	       "gl2_ftpm_ro_view exceeds 64 KiB RO_VIEW slot");
_Static_assert(sizeof(struct gl2_ftpm_mailbox) <= GL2_FTPM_MBOX_SIZE,
	       "gl2_ftpm_mailbox exceeds 16 KiB MAILBOX slot");
_Static_assert(sizeof(struct gl2_ftpm_attest_reply) <= GL2_FTPM_MAX_TPM_BUF,
	       "gl2_ftpm_attest_reply exceeds resp_buf");
_Static_assert((offsetof(struct gl2_ftpm_state, scratch_cmd) & 7U) == 0,
	       "scratch_cmd must be 8-byte aligned");
_Static_assert((offsetof(struct gl2_ftpm_state, scratch_resp) & 7U) == 0,
	       "scratch_resp must be 8-byte aligned");

/* TPM 2.0 constants */
#define TPM2_ST_NO_SESSIONS		0x8001U
#define TPM2_ST_SESSIONS		0x8002U

#define TPM2_RC_SUCCESS			0x00000000U
#define TPM2_RC_HANDLE			0x0000008BU
#define TPM2_RC_VALUE			0x00000084U
#define TPM2_RC_FAILURE			0x00000101U
#define TPM2_RC_COMMAND_SIZE		0x00000142U
#define TPM2_RC_COMMAND_CODE		0x00000143U

#define TPM2_CC_CLEAR			0x00000126U
#define TPM2_CC_PCR_ALLOCATE		0x0000012BU
#define TPM2_CC_HIERARCHY_CHANGE_AUTH	0x00000129U
#define TPM2_CC_SELF_TEST		0x00000143U
#define TPM2_CC_STARTUP			0x00000144U
#define TPM2_CC_SHUTDOWN		0x00000145U
#define TPM2_CC_QUOTE			0x00000158U
#define TPM2_CC_FLUSH_CONTEXT		0x00000165U
#define TPM2_CC_READ_PUBLIC		0x00000173U
#define TPM2_CC_GET_CAPABILITY		0x0000017AU
#define TPM2_CC_GET_RANDOM		0x0000017BU
#define TPM2_CC_PCR_READ		0x0000017EU
#define TPM2_CC_PCR_EXTEND		0x00000182U

#define TPM2_CAP_ALGS			0x00000000U
#define TPM2_CAP_HANDLES		0x00000001U
#define TPM2_CAP_COMMANDS		0x00000002U
#define TPM2_CAP_PCRS			0x00000005U
#define TPM2_CAP_TPM_PROPERTIES		0x00000006U

#define TPM2_ALG_SHA1			0x0004U
#define TPM2_ALG_HMAC			0x0005U
#define TPM2_ALG_SHA256			0x000BU
#define TPM2_ALG_SHA384			0x000CU
#define TPM2_ALG_SHA512			0x000DU
#define TPM2_ALG_NULL			0x0010U
#define TPM2_ALG_ECDSA			0x0018U
#define TPM2_ALG_ECC			0x0023U
#define TPM2_ECC_NIST_P256		0x0003U

#define TPM2_GENERATED_VALUE		0xff544347U
#define TPM2_ST_ATTEST_QUOTE		0x8018U

/* TPMA_OBJECT for restricted signing P-256 AK: fixedTPM|fixedParent|sensitiveDataOrigin|userWithAuth|restricted|sign */
#define TPM2_AK_OBJECT_ATTRS		0x00050072U

static void ftpm_memcpy(void *dst, const void *src, size_t n)
{
	uint8_t *d = (uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;

	while (n--)
		*d++ = *s++;
}

static void ftpm_memset(void *dst, uint8_t v, size_t n)
{
	uint8_t *d = (uint8_t *)dst;

	while (n--)
		*d++ = v;
}

#ifndef GL2_FTPM_HOST_TEST
/* Provide freestanding libcalls in case the compiler synthesizes them. */
void *memcpy(void *dst, const void *src, size_t n)
{
	ftpm_memcpy(dst, src, n);
	return dst;
}

void *memset(void *dst, int c, size_t n)
{
	ftpm_memset(dst, (uint8_t)c, n);
	return dst;
}
#endif

static void ftpm_zero(volatile void *dst, size_t n)
{
	volatile uint8_t *d = (volatile uint8_t *)dst;

	while (n--)
		*d++ = 0;
}

static int ftpm_ct_eq(const uint8_t *a, const uint8_t *b, size_t n)
{
	uint8_t diff = 0;

	while (n--)
		diff |= (*a++ ^ *b++);
	return diff == 0;
}

static int ftpm_is_all_zero(const uint8_t *p, size_t n)
{
	uint8_t acc = 0;

	while (n--)
		acc |= *p++;
	return acc == 0;
}

static inline uint64_t ftpm_cntpct(void)
{
#ifdef GL2_FTPM_HOST_TEST
	static uint64_t fake_cnt = 1000;

	return ++fake_cnt;
#else
	uint64_t v;

	asm volatile("mrs %0, cntpct_el0" : "=r"(v));
	return v;
#endif
}

static inline uint64_t ftpm_gxf_status(void)
{
#ifdef GL2_FTPM_HOST_TEST
	return 1ULL;
#else
	uint64_t v;

	asm volatile("mrs %0, s3_6_c15_c8_0" : "=r"(v));
	return v;
#endif
}

static inline uint64_t ftpm_sprr_config(void)
{
#ifdef GL2_FTPM_HOST_TEST
	return 1ULL;
#else
	uint64_t v;

	asm volatile("mrs %0, s3_6_c15_c1_0" : "=r"(v));
	return v;
#endif
}

static inline void ftpm_spin_lock(struct gl2_ftpm_state *st, uint32_t slot_1based)
{
#ifdef GL2_FTPM_HOST_TEST
	st->lock = slot_1based;
#else
	uint32_t val, status;
	volatile uint32_t *lock = &st->lock;

	/* Fold the 1-based owning CPU slot directly into st->lock atomically. */
	asm volatile(
		"1: ldaxr %w0, [%2]\n"
		"   cbnz  %w0, 2f\n"
		"   stxr  %w1, %w3, [%2]\n"
		"   cbnz  %w1, 1b\n"
		"   b     3f\n"
		"2: wfe\n"
		"   b     1b\n"
		"3:\n"
		: "=&r"(val), "=&r"(status)
		: "r"(lock), "r"(slot_1based)
		: "memory");
#endif
}

static inline void ftpm_spin_unlock(struct gl2_ftpm_state *st)
{
#ifdef GL2_FTPM_HOST_TEST
	st->lock = 0;
#else
	volatile uint32_t *lock = &st->lock;

	asm volatile("stlr wzr, [%0]\nsev\n" :: "r"(lock) : "memory");
#endif
}

/*
 * Called from gl2_ftpm_abort (with TPIDR_GL1 cleared) to scrub transient
 * scratch buffers and release st->lock iff this CPU slot holds it.
 */
void gl2_ftpm_abort_cleanup(uintptr_t base, uint64_t cpu_slot_1based);
void gl2_ftpm_abort_cleanup(uintptr_t base, uint64_t cpu_slot_1based)
{
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	uint32_t slot = (uint32_t)cpu_slot_1based;

	if (st->magic != GL2_FTPM_STATE_MAGIC || slot == 0 || slot > GL2_FTPM_MAX_CPUS)
		return;

	gl2_ppl_abort_unlock(base, st, slot);

	if (st->lock != slot)
		return;

	ftpm_zero(st->scratch_cmd, sizeof(st->scratch_cmd));
	ftpm_zero(st->scratch_resp, sizeof(st->scratch_resp));
	ftpm_spin_unlock(st);
}

static void ftpm_put_be64(uint8_t *p, uint64_t v)
{
	ftpm_put_be32(p, (uint32_t)(v >> 32));
	ftpm_put_be32(p + 4, (uint32_t)v);
}

static void ftpm_drbg_bytes(struct gl2_ftpm_state *st, uint8_t *out, size_t len)
{
	uint8_t input[16];
	uint8_t blk[32];

	while (len) {
		uint64_t ctr = ++st->drbg_counter;
		uint64_t t = ftpm_cntpct();
		size_t take = len < 32 ? len : 32;

		for (int i = 0; i < 8; i++) {
			input[i] = (uint8_t)(ctr >> (8 * i));
			input[8 + i] = (uint8_t)(t >> (8 * i));
		}
		ftpm_hmac_sha256(st->drbg_key, input, sizeof(input), blk);
		/* Forward secrecy: ratchet drbg_key on every block */
		ftpm_hmac_sha256(st->drbg_key, blk, sizeof(blk), st->drbg_key);

		ftpm_memcpy(out, blk, take);
		out += take;
		len -= take;
	}
	ftpm_zero(blk, sizeof(blk));
	ftpm_zero(input, sizeof(input));
}

/*
 * Build exact TCG TPMT_PUBLIC (88 bytes) for the GL2 non-exportable restricted
 * NIST P-256 ECDSA AK at handle 0x80000000.
 */
static size_t ftpm_encode_ak_public(const struct gl2_ftpm_state *st, uint8_t out[96])
{
	size_t pos = 0;

	ftpm_put_be16(out + pos, TPM2_ALG_ECC);		pos += 2;
	ftpm_put_be16(out + pos, TPM2_ALG_SHA256);	pos += 2;
	ftpm_put_be32(out + pos, TPM2_AK_OBJECT_ATTRS);	pos += 4;
	ftpm_put_be16(out + pos, 0);			pos += 2; /* authPolicy len */
	/* TPMS_ECC_PARMS */
	ftpm_put_be16(out + pos, TPM2_ALG_NULL);	pos += 2; /* symmetric */
	ftpm_put_be16(out + pos, TPM2_ALG_ECDSA);	pos += 2; /* scheme */
	ftpm_put_be16(out + pos, TPM2_ALG_SHA256);	pos += 2; /* scheme.hashAlg */
	ftpm_put_be16(out + pos, TPM2_ECC_NIST_P256);	pos += 2; /* curveID */
	ftpm_put_be16(out + pos, TPM2_ALG_NULL);	pos += 2; /* kdf */
	/* TPMS_ECC_POINT */
	ftpm_put_be16(out + pos, 32);			pos += 2;
	ftpm_memcpy(out + pos, st->ak_pub_x, 32);	pos += 32;
	ftpm_put_be16(out + pos, 32);			pos += 2;
	ftpm_memcpy(out + pos, st->ak_pub_y, 32);	pos += 32;
	return pos; /* 88 bytes */
}

static void ftpm_pcr_extend_locked(struct gl2_ftpm_state *st,
				   struct gl2_ftpm_ro_view *ro,
				   uint32_t idx, const uint8_t digest[32],
				   uint32_t ev_type, const char *desc)
{
	uint8_t buf[64];

	ftpm_memcpy(buf, st->pcrs[idx], 32);
	ftpm_memcpy(buf + 32, digest, 32);
	ftpm_sha256_once(buf, 64, st->pcrs[idx]);
	ftpm_memcpy(ro->pcrs[idx], st->pcrs[idx], 32);
	ro->pcr_gen++;

	if (ro->event_count < GL2_FTPM_MAX_EVENTS) {
		struct gl2_ftpm_event *ev = &ro->log[ro->event_count++];

		ev->pcr_index = idx;
		ev->event_type = ev_type;
		ev->seq = ro->pcr_gen;
		ftpm_memcpy(ev->digest, digest, 32);
		ftpm_memset(ev->desc, 0, sizeof(ev->desc));
		if (desc) {
			size_t i = 0;

			while (desc[i] && i + 1 < sizeof(ev->desc)) {
				ev->desc[i] = desc[i];
				i++;
			}
		}
	}
	ftpm_zero(buf, sizeof(buf));
}

static int ftpm_tpm2_err(uint8_t *resp, uint32_t rc)
{
	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, 10);
	ftpm_put_be32(resp + 6, rc);
	return 10;
}

#include "gl2_ftpm_sso.h"

static int ftpm_tpm2_selftest(uint8_t *resp)
{
	/* 1. FIPS 180-4 SHA-256("abc") known-answer test */
	static const uint8_t abc[3] = { 'a', 'b', 'c' };
	static const uint8_t expected_sha[32] = {
		0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea,
		0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
		0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c,
		0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad,
	};
	/* 2. NIST P-256 ECDSA sign + verify KAT */
	static const uint8_t kat_seed[32] = {
		0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
		0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x01,
		0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef, 0x10,
		0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80, 0x90,
	};
	uint8_t out[32], priv[32], px[32], py[32], sig_r[32], sig_s[32];

	ftpm_sha256_once(abc, 3, out);
	if (!ftpm_ct_eq(out, expected_sha, 32))
		return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);

	if (ftpm_p256_keygen(kat_seed, priv, px, py) != 0 ||
	    ftpm_p256_ecdsa_sign(priv, expected_sha, NULL, sig_r, sig_s) != 0 ||
	    ftpm_p256_ecdsa_verify(px, py, expected_sha, sig_r, sig_s) != 0) {
		ftpm_zero(priv, sizeof(priv));
		return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);
	}
	ftpm_zero(priv, sizeof(priv));

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, 10);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return 10;
}

static int ftpm_tpm2_getcap(struct gl2_ftpm_state *st, const uint8_t *cmd,
			    uint32_t cmd_len, uint8_t *resp)
{
	/* Strict ascending CC order with accurate TCG Part 3 cHandles (27:25) & rHandle (28) */
	static const uint32_t cc_table[] = {
		TPM2_CC_EVICT_CONTROL      | (2U << 25),
		TPM2_CC_NV_UNDEFINE_SPACE  | (2U << 25),
		TPM2_CC_NV_DEFINE_SPACE    | (1U << 25),
		TPM2_CC_CREATE_PRIMARY     | (1U << 25) | (1U << 28),
		TPM2_CC_NV_WRITE           | (2U << 25),
		TPM2_CC_SELF_TEST,
		TPM2_CC_STARTUP,
		TPM2_CC_SHUTDOWN,
		TPM2_CC_NV_READ            | (2U << 25),
		TPM2_CC_CREATE             | (1U << 25),
		TPM2_CC_LOAD               | (1U << 25) | (1U << 28),
		TPM2_CC_SIGN               | (1U << 25),
		TPM2_CC_UNSEAL             | (1U << 25),
		TPM2_CC_CONTEXT_LOAD       | (1U << 28),
		TPM2_CC_CONTEXT_SAVE       | (1U << 25),
		TPM2_CC_FLUSH_CONTEXT,
		TPM2_CC_NV_READ_PUBLIC     | (1U << 25),
		TPM2_CC_READ_PUBLIC        | (1U << 25),
		TPM2_CC_START_AUTH_SESSION | (2U << 25) | (1U << 28),
		TPM2_CC_GET_CAPABILITY,
		TPM2_CC_GET_RANDOM,
		TPM2_CC_PCR_READ,
		TPM2_CC_POLICY_PCR         | (1U << 25),
		TPM2_CC_PCR_EXTEND         | (1U << 25),
		TPM2_CC_POLICY_GET_DIGEST  | (1U << 25),
	};
	static const struct {
		uint32_t prop;
		uint32_t val;
	} pt_table[] = {
		{ 0x100U, 0x322E3000U }, /* FAMILY_INDICATOR "2.0\0" */
		{ 0x101U, 0U },          /* LEVEL */
		{ 0x102U, 159U },        /* REVISION 1.59 */
		{ 0x103U, 350U },        /* DAY_OF_YEAR */
		{ 0x104U, 2026U },       /* YEAR */
		{ 0x105U, 0x41555241U }, /* MANUFACTURER "AURA" */
		{ 0x106U, 0x474C3220U }, /* VENDOR_STRING_1 "GL2 " */
		{ 0x107U, 0x6654504DU }, /* VENDOR_STRING_2 "fTPM" */
		{ 0x10AU, 1U },          /* VENDOR_TPM_TYPE */
		{ 0x10BU, 0x00010000U }, /* FIRMWARE_VERSION_1 */
		{ 0x10CU, 0x00000003U }, /* FIRMWARE_VERSION_2 */
		{ 0x10DU, GL2_FTPM_MAX_TPM_BUF }, /* INPUT_BUFFER */
		{ 0x10EU, 3U },          /* HR_TRANSIENT_MIN */
		{ 0x10FU, 7U },          /* HR_PERSISTENT_MIN */
		{ 0x110U, 3U },          /* HR_LOADED_MIN */
		{ 0x111U, GL2_FTPM_MAX_SESSIONS }, /* ACTIVE_SESSIONS_MAX */
		{ 0x112U, GL2_FTPM_PCR_COUNT }, /* PCR_COUNT */
		{ 0x113U, 3U },          /* PCR_SELECT_MIN */
		{ 0x11EU, GL2_FTPM_MAX_TPM_BUF }, /* MAX_COMMAND_SIZE */
		{ 0x11FU, GL2_FTPM_MAX_TPM_BUF }, /* MAX_RESPONSE_SIZE */
		{ 0x120U, GL2_FTPM_SHA256_SIZE }, /* MAX_DIGEST */
		{ 0x129U, sizeof(cc_table) / sizeof(cc_table[0]) }, /* TOTAL_COMMANDS */
		{ 0x12CU, GL2_FTPM_NV_MAX_DATA }, /* NV_INDEX_MAX */
		{ 0x200U, 0U },          /* PERMANENT */
		{ 0x201U, 7U },          /* STARTUP_CLEAR */
		{ 0x207U, GL2_FTPM_MAX_OBJECTS }, /* HR_TRANSIENT_AVAIL */
	};

	if (cmd_len < 22)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint32_t cap = ftpm_get_be32(cmd + 10);
	uint32_t prop = ftpm_get_be32(cmd + 14);
	uint32_t max_cnt = ftpm_get_be32(cmd + 18);
	uint32_t pos = 10;
	uint8_t more = 0;

	resp[pos++] = 0; /* moreData placeholder */
	ftpm_put_be32(resp + pos, cap);
	pos += 4;

	if (cap == TPM2_CAP_TPM_PROPERTIES) {
		uint32_t cnt_pos = pos;
		uint32_t n = 0;
		size_t total = sizeof(pt_table) / sizeof(pt_table[0]);

		pos += 4;
		for (size_t i = 0; i < total; i++) {
			if (pt_table[i].prop < prop)
				continue;
			if (n >= max_cnt) {
				more = 1;
				break;
			}
			ftpm_put_be32(resp + pos, pt_table[i].prop);
			pos += 4;
			ftpm_put_be32(resp + pos, pt_table[i].val);
			pos += 4;
			n++;
		}
		ftpm_put_be32(resp + cnt_pos, n);
	} else if (cap == TPM2_CAP_HANDLES) {
		uint32_t hlist[GL2_FTPM_MAX_OBJECTS + GL2_FTPM_MAX_NV + GL2_FTPM_MAX_SESSIONS + 1];
		uint32_t hcnt = 0;
		uint32_t htype = prop & 0xFF000000U;

		if (htype == 0x80000000U) {
			if (GL2_FTPM_AK_HANDLE >= prop)
				hlist[hcnt++] = GL2_FTPM_AK_HANDLE;
			for (uint32_t i = 0; i < GL2_FTPM_MAX_OBJECTS; i++) {
				uint32_t h = st->objects[i].handle;
				if ((h & 0xFF000000U) == 0x80000000U && h >= prop)
					hlist[hcnt++] = h;
			}
		} else if (htype == 0x81000000U) {
			for (uint32_t i = 0; i < GL2_FTPM_MAX_OBJECTS; i++) {
				uint32_t h = st->objects[i].handle;
				if ((h & 0xFF000000U) == 0x81000000U && h >= prop)
					hlist[hcnt++] = h;
			}
		} else if (htype == 0x01000000U) {
			for (uint32_t i = 0; i < GL2_FTPM_MAX_NV; i++) {
				uint32_t h = st->nv[i].handle;
				if (h && h >= prop)
					hlist[hcnt++] = h;
			}
		} else if (htype == 0x02000000U || htype == 0x03000000U) {
			for (uint32_t i = 0; i < GL2_FTPM_MAX_SESSIONS; i++) {
				if (st->sessions[i].active &&
				    (st->sessions[i].handle & 0xFF000000U) == htype &&
				    st->sessions[i].handle >= prop)
					hlist[hcnt++] = st->sessions[i].handle;
			}
		}
		/* Insertion sort handles ascending */
		for (uint32_t i = 1; i < hcnt; i++) {
			uint32_t key = hlist[i];
			uint32_t j = i;
			while (j > 0 && hlist[j - 1] > key) {
				hlist[j] = hlist[j - 1];
				j--;
			}
			hlist[j] = key;
		}
		uint32_t out_n = hcnt;
		if (out_n > max_cnt) {
			out_n = max_cnt;
			more = 1;
		}
		ftpm_put_be32(resp + pos, out_n);
		pos += 4;
		for (uint32_t i = 0; i < out_n; i++) {
			ftpm_put_be32(resp + pos, hlist[i]);
			pos += 4;
		}
	} else if (cap == TPM2_CAP_PCRS) {
		ftpm_put_be32(resp + pos, 1); /* 1 bank: SHA-256 */
		pos += 4;
		ftpm_put_be16(resp + pos, TPM2_ALG_SHA256);
		pos += 2;
		resp[pos++] = 3;
		resp[pos++] = 0xFF;
		resp[pos++] = 0xFF;
		resp[pos++] = 0xFF;
	} else if (cap == TPM2_CAP_COMMANDS) {
		uint32_t cnt_pos = pos;
		uint32_t n = 0;
		size_t total = sizeof(cc_table) / sizeof(cc_table[0]);

		pos += 4;
		for (size_t i = 0; i < total; i++) {
			uint32_t cc = cc_table[i] & 0xFFFFU;

			if (cc < prop)
				continue;
			if (n >= max_cnt) {
				more = 1;
				break;
			}
			ftpm_put_be32(resp + pos, cc_table[i]);
			pos += 4;
			n++;
		}
		ftpm_put_be32(resp + cnt_pos, n);
	} else if (cap == TPM2_CAP_ALGS) {
		static const struct {
			uint16_t alg;
			uint32_t props;
		} algs[] = {
			{ TPM2_ALG_HMAC, 0x00000004U },      /* hash + signing */
			{ TPM2_ALG_AES, 0x00000002U },       /* symmetric */
			{ TPM2_ALG_KEYEDHASH, 0x0000000CU }, /* hash + object */
			{ TPM2_ALG_SHA256, 0x00000004U },    /* hash */
			{ TPM2_ALG_ECDSA, 0x00000009U },     /* asymmetric + signing */
			{ TPM2_ALG_ECC, 0x00000009U },       /* asymmetric + object */
			{ TPM2_ALG_CFB, 0x00000002U },       /* symmetric mode */
		};
		uint32_t cnt_pos = pos;
		uint32_t n = 0;
		size_t total = sizeof(algs) / sizeof(algs[0]);

		pos += 4;
		for (size_t i = 0; i < total; i++) {
			if (algs[i].alg < prop)
				continue;
			if (n >= max_cnt) {
				more = 1;
				break;
			}
			ftpm_put_be16(resp + pos, algs[i].alg);
			pos += 2;
			ftpm_put_be32(resp + pos, algs[i].props);
			pos += 4;
			n++;
		}
		ftpm_put_be32(resp + cnt_pos, n);
	} else {
		ftpm_put_be32(resp + pos, 0);
		pos += 4;
	}

	resp[10] = more;
	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, pos);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)pos;
}

static int ftpm_tpm2_read_public(struct gl2_ftpm_state *st, const uint8_t *cmd,
				 uint32_t cmd_len, uint8_t *resp)
{
	uint8_t pub[GL2_FTPM_OBJ_PUB_MAX];
	const uint8_t *pub_ptr;
	const uint8_t *name_ptr;
	size_t pub_len;

	if (cmd_len < 14)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint32_t handle = ftpm_get_be32(cmd + 10);

	if (handle == GL2_FTPM_AK_HANDLE) {
		pub_len = ftpm_encode_ak_public(st, pub);
		pub_ptr = pub;
		name_ptr = st->ak_name;
	} else {
		struct gl2_ftpm_obj *obj = ftpm_find_obj(st, handle);
		if (!obj)
			return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
		pub_len = obj->pub_len;
		pub_ptr = obj->pub_blob;
		name_ptr = obj->name;
	}

	uint32_t pos = 10;

	/* TPM2B_PUBLIC outPublic */
	ftpm_put_be16(resp + pos, (uint16_t)pub_len);
	pos += 2;
	ftpm_memcpy(resp + pos, pub_ptr, pub_len);
	pos += (uint32_t)pub_len;

	/* TPM2B_NAME name */
	ftpm_put_be16(resp + pos, GL2_FTPM_AK_NAME_LEN);
	pos += 2;
	ftpm_memcpy(resp + pos, name_ptr, GL2_FTPM_AK_NAME_LEN);
	pos += GL2_FTPM_AK_NAME_LEN;

	/* TPM2B_NAME qualifiedName */
	ftpm_put_be16(resp + pos, GL2_FTPM_AK_NAME_LEN);
	pos += 2;
	ftpm_memcpy(resp + pos, name_ptr, GL2_FTPM_AK_NAME_LEN);
	pos += GL2_FTPM_AK_NAME_LEN;

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, pos);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)pos;
}

static int ftpm_tpm2_pcr_read(struct gl2_ftpm_state *st,
			      struct gl2_ftpm_ro_view *ro,
			      const uint8_t *cmd, uint32_t cmd_len,
			      uint8_t *resp)
{
	if (cmd_len < 14)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint32_t sel_cnt = ftpm_get_be32(cmd + 10);
	uint32_t in_pos = 14;
	uint8_t req_mask[3] = { 0, 0, 0 };

	if (sel_cnt > 16)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	for (uint32_t i = 0; i < sel_cnt; i++) {
		if (in_pos + 3 > cmd_len)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		uint16_t alg = ftpm_get_be16(cmd + in_pos);
		uint8_t sz = cmd[in_pos + 2];

		in_pos += 3;
		if (in_pos + sz > cmd_len)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		if (alg == TPM2_ALG_SHA256) {
			for (uint8_t b = 0; b < sz && b < 3; b++)
				req_mask[b] |= cmd[in_pos + b];
		}
		in_pos += sz;
	}

	uint8_t out_mask[3] = { 0, 0, 0 };
	uint32_t dig_cnt = 0;
	uint32_t pos = 10;

	ftpm_put_be32(resp + pos, ro->pcr_gen);
	pos += 4;
	/* TPML_PCR_SELECTION */
	ftpm_put_be32(resp + pos, 1);
	pos += 4;
	ftpm_put_be16(resp + pos, TPM2_ALG_SHA256);
	pos += 2;
	resp[pos++] = 3;
	uint32_t mask_pos = pos;
	pos += 3;

	/* TPML_DIGEST */
	uint32_t dig_cnt_pos = pos;
	pos += 4;

	for (uint32_t p = 0; p < GL2_FTPM_PCR_COUNT && dig_cnt < 8; p++) {
		if (!(req_mask[p >> 3] & (1U << (p & 7))))
			continue;
		out_mask[p >> 3] |= (uint8_t)(1U << (p & 7));
		ftpm_put_be16(resp + pos, 32);
		pos += 2;
		ftpm_memcpy(resp + pos, st->pcrs[p], 32);
		pos += 32;
		dig_cnt++;
	}

	resp[mask_pos + 0] = out_mask[0];
	resp[mask_pos + 1] = out_mask[1];
	resp[mask_pos + 2] = out_mask[2];
	ftpm_put_be32(resp + dig_cnt_pos, dig_cnt);

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, pos);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)pos;
}

static uint32_t ftpm_alg_digest_len(uint16_t alg)
{
	switch (alg) {
	case TPM2_ALG_SHA1:
		return 20;
	case TPM2_ALG_SHA256:
		return 32;
	case TPM2_ALG_SHA384:
		return 48;
	case TPM2_ALG_SHA512:
		return 64;
	default:
		return 0;
	}
}

static int ftpm_tpm2_pcr_extend(struct gl2_ftpm_state *st,
				struct gl2_ftpm_ro_view *ro,
				uint16_t tag, const uint8_t *cmd,
				uint32_t cmd_len, uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t handle = ftpm_get_be32(cmd + pos);

	pos += 4;
	if (handle >= GL2_FTPM_PCR_COUNT)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	if (tag == TPM2_ST_SESSIONS) {
		if (pos + 4 > cmd_len)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		uint32_t auth_sz = ftpm_get_be32(cmd + pos);

		pos += 4;
		if (auth_sz > cmd_len - pos)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		pos += auth_sz;
	}

	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint32_t cnt = ftpm_get_be32(cmd + pos);
	pos += 4;
	if (cnt > 8)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	/* Validate the full digest list before mutating any PCR. */
	uint32_t list_pos = pos;

	for (int pass = 0; pass < 2; pass++) {
		pos = list_pos;
		for (uint32_t i = 0; i < cnt; i++) {
			if (pos + 2 > cmd_len)
				return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
			uint16_t alg = ftpm_get_be16(cmd + pos);
			uint32_t dlen = ftpm_alg_digest_len(alg);

			pos += 2;
			if (!dlen || pos + dlen > cmd_len)
				return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
			if (pass && alg == TPM2_ALG_SHA256)
				ftpm_pcr_extend_locked(st, ro, handle, cmd + pos,
						       GL2_FTPM_EV_RUNTIME_EXT,
						       "tpm2_pcr_extend");
			pos += dlen;
		}
	}

	if (tag == TPM2_ST_SESSIONS) {
		ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(resp + 2, 19);
		ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
		ftpm_put_be32(resp + 10, 0); /* parameterSize */
		ftpm_memset(resp + 14, 0, 5); /* empty TPMS_AUTH_RESPONSE */
		return 19;
	}

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, 10);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return 10;
}

static int ftpm_tpm2_get_random(struct gl2_ftpm_state *st, uint16_t tag,
				const uint8_t *cmd, uint32_t cmd_len,
				uint8_t *resp)
{
	uint32_t pos = 10;

	if (tag == TPM2_ST_SESSIONS) {
		if (pos + 4 > cmd_len)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		uint32_t auth_sz = ftpm_get_be32(cmd + pos);

		pos += 4;
		if (auth_sz > cmd_len - pos)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		pos += auth_sz;
	}

	if (pos + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint16_t req = ftpm_get_be16(cmd + pos);
	uint16_t n = req > 64 ? 64 : req;
	uint32_t out_pos = 10;

	if (tag == TPM2_ST_SESSIONS) {
		ftpm_put_be32(resp + out_pos, (uint32_t)(2 + n));
		out_pos += 4;
	}
	ftpm_put_be16(resp + out_pos, n);
	out_pos += 2;
	if (n)
		ftpm_drbg_bytes(st, resp + out_pos, n);
	out_pos += n;
	if (tag == TPM2_ST_SESSIONS) {
		ftpm_memset(resp + out_pos, 0, 5);
		out_pos += 5;
	}

	ftpm_put_be16(resp + 0, tag);
	ftpm_put_be32(resp + 2, out_pos);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out_pos;
}

static int ftpm_tpm2_flush_context(struct gl2_ftpm_state *st,
				   const uint8_t *cmd, uint32_t cmd_len,
				   uint8_t *resp)
{
	if (cmd_len < 14)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint32_t handle = ftpm_get_be32(cmd + 10);

	/* Protect GL2-resident AK from Locality-0 eviction */
	if (handle == GL2_FTPM_AK_HANDLE)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	if ((handle & 0xFF000000U) == 0x80000000U) {
		struct gl2_ftpm_obj *obj = ftpm_find_obj(st, handle);
		if (obj)
			ftpm_zero(obj, sizeof(*obj));
	} else if ((handle & 0xFF000000U) == 0x03000000U ||
		   (handle & 0xFF000000U) == 0x02000000U) {
		struct gl2_ftpm_session *sess = ftpm_find_session(st, handle);
		if (sess)
			ftpm_zero(sess, sizeof(*sess));
	}

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, 10);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return 10;
}

static int ftpm_process_tpm2(struct gl2_ftpm_state *st,
			     struct gl2_ftpm_ro_view *ro,
			     const uint8_t *cmd, uint32_t cmd_len,
			     uint8_t *resp)
{
	if (cmd_len < 10 || cmd_len > GL2_FTPM_MAX_TPM_BUF)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint16_t tag = ftpm_get_be16(cmd + 0);
	uint32_t size = ftpm_get_be32(cmd + 2);
	uint32_t cc = ftpm_get_be32(cmd + 6);

	if ((tag != TPM2_ST_NO_SESSIONS && tag != TPM2_ST_SESSIONS) ||
	    size < 10 || size > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	ro->cmd_count++;

	switch (cc) {
	case TPM2_CC_STARTUP:
		st->started = 1;
		st->shutdown = 0;
		ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(resp + 2, 10);
		ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
		return 10;
	case TPM2_CC_SHUTDOWN:
		st->shutdown = 1;
		ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(resp + 2, 10);
		ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
		return 10;
	case TPM2_CC_FLUSH_CONTEXT:
		return ftpm_tpm2_flush_context(st, cmd, size, resp);
	case TPM2_CC_READ_PUBLIC:
		return ftpm_tpm2_read_public(st, cmd, size, resp);
	case TPM2_CC_SELF_TEST:
		return ftpm_tpm2_selftest(resp);
	case TPM2_CC_GET_CAPABILITY:
		return ftpm_tpm2_getcap(st, cmd, size, resp);
	case TPM2_CC_PCR_READ:
		return ftpm_tpm2_pcr_read(st, ro, cmd, size, resp);
	case TPM2_CC_PCR_EXTEND:
		return ftpm_tpm2_pcr_extend(st, ro, tag, cmd, size, resp);
	case TPM2_CC_GET_RANDOM:
		return ftpm_tpm2_get_random(st, tag, cmd, size, resp);
	case TPM2_CC_CREATE_PRIMARY:
		return ftpm_tpm2_create_primary(st, tag, cmd, size, resp);
	case TPM2_CC_CREATE:
		return ftpm_tpm2_create(st, tag, cmd, size, resp);
	case TPM2_CC_LOAD:
		return ftpm_tpm2_load(st, tag, cmd, size, resp);
	case TPM2_CC_SIGN:
		return ftpm_tpm2_sign(st, tag, cmd, size, resp);
	case TPM2_CC_UNSEAL:
		return ftpm_tpm2_unseal(st, tag, cmd, size, resp);
	case TPM2_CC_EVICT_CONTROL:
		return ftpm_tpm2_evict_control(st, tag, cmd, size, resp);
	case TPM2_CC_CONTEXT_SAVE:
		return ftpm_tpm2_context_save(st, cmd, size, resp);
	case TPM2_CC_CONTEXT_LOAD:
		return ftpm_tpm2_context_load(st, cmd, size, resp);
	case TPM2_CC_START_AUTH_SESSION:
		return ftpm_tpm2_start_auth_session(st, cmd, size, resp);
	case TPM2_CC_POLICY_PCR:
		return ftpm_tpm2_policy_pcr(st, cmd, size, resp);
	case TPM2_CC_POLICY_GET_DIGEST:
		return ftpm_tpm2_policy_get_digest(st, cmd, size, resp);
	case TPM2_CC_NV_DEFINE_SPACE:
		return ftpm_tpm2_nv_define(st, tag, cmd, size, resp);
	case TPM2_CC_NV_WRITE:
		return ftpm_tpm2_nv_write(st, tag, cmd, size, resp);
	case TPM2_CC_NV_READ:
		return ftpm_tpm2_nv_read(st, tag, cmd, size, resp);
	case TPM2_CC_NV_READ_PUBLIC:
		return ftpm_tpm2_nv_read_public(st, cmd, size, resp);
	case TPM2_CC_NV_UNDEFINE_SPACE:
		return ftpm_tpm2_nv_undefine(st, tag, cmd, size, resp);
	/* Locality-0 adversarial policy: direct AK Quote & hierarchy mutations refused */
	case TPM2_CC_QUOTE:
	case TPM2_CC_HIERARCHY_CHANGE_AUTH:
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	case TPM2_CC_PCR_ALLOCATE:
	case TPM2_CC_CLEAR:
	default:
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_CODE);
	}
}

static void ftpm_hash_selected_pcrs(struct gl2_ftpm_state *st, uint32_t mask,
				    uint8_t out[32])
{
	struct ftpm_sha256_ctx ctx;
	uint8_t mbuf[4];

	ftpm_put_be32(mbuf, mask);
	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, mbuf, 4);
	for (uint32_t i = 0; i < GL2_FTPM_PCR_COUNT; i++) {
		if (mask & (1U << i))
			ftpm_sha256_update(&ctx, st->pcrs[i], 32);
	}
	ftpm_sha256_final(&ctx, out);
}

/*
 * Remotely verifiable ECDSA P-256 GL2 quote signed by ak_priv inside STATE.
 * Verified externally with ro->ak_spki over SHA-256("Aurora/GL2-fTPM/Quote/v2" || body).
 */
static int64_t ftpm_op_quote(struct gl2_ftpm_state *st,
			     struct gl2_ftpm_ro_view *ro,
			     struct gl2_ftpm_mailbox *mb,
			     uint32_t pcr_mask)
{
	static const char domain[] = "Aurora/GL2-fTPM/Quote/v2";
	struct gl2_ftpm_quote q;
	struct ftpm_sha256_ctx ctx;
	uint8_t digest[32], hedge[32];
	uint32_t mask = pcr_mask & ((1U << GL2_FTPM_PCR_COUNT) - 1U);

	ftpm_memset(&q, 0, sizeof(q));
	q.magic = GL2_FTPM_QUOTE_MAGIC;
	q.version = GL2_FTPM_ABI_VERSION;
	q.pcr_mask = mask;
	q.pcr_gen = ro->pcr_gen;
	q.boot_epoch = st->boot_epoch;
	ftpm_memcpy(q.ak_id, st->ak_hash, 32);
	ftpm_memcpy(q.nonce, mb->cmd_buf, 32);
	ftpm_hash_selected_pcrs(st, mask, q.pcr_digest);

	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, domain, sizeof(domain));
	ftpm_sha256_update(&ctx, &q, offsetof(struct gl2_ftpm_quote, sig_r));
	ftpm_sha256_final(&ctx, digest);

	ftpm_drbg_bytes(st, hedge, sizeof(hedge));
	if (ftpm_p256_ecdsa_sign(st->ak_priv, digest, hedge, q.sig_r, q.sig_s) != 0) {
		ftpm_zero(digest, sizeof(digest));
		ftpm_zero(hedge, sizeof(hedge));
		return -5; /* -EIO */
	}

	ftpm_memcpy(mb->resp_buf, &q, sizeof(q));
	mb->resp_len = (uint32_t)sizeof(q);
	ftpm_zero(digest, sizeof(digest));
	ftpm_zero(hedge, sizeof(hedge));
	return (int64_t)sizeof(q);
}

/*
 * Exact aurora-platform#89 attestation quote inside GL2:
 *   1. Refuses all-zero 32-byte server challenge N or non-zero flags.
 *   2. Computes P = SHA-256(PCR[0..7, 9..12, 14]) (13 PCRs).
 *   3. Builds exact 145-byte TCG TPMS_ATTEST with qualifyingData = N and
 *      pcrSelect = 00000001000b03ff5e00.
 *   4. Signs SHA-256(TPMS_ATTEST) with non-exportable P-256 ak_priv into exact
 *      72-byte TCG TPMT_SIGNATURE.
 *   5. Computes d = SHA-256("Aurora/EL2/AK-Binding/v1\0" || N || H(AK_SPKI) || P).
 */
static int64_t ftpm_op_attest_quote(struct gl2_ftpm_state *st,
				    struct gl2_ftpm_mailbox *mb,
				    uint64_t flags)
{
	static const uint8_t pcr_idx_89[13] = {
		0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 14,
	};
	static const uint8_t pcr_select_89[10] = {
		0x00, 0x00, 0x00, 0x01, 0x00, 0x0b, 0x03, 0xff, 0x5e, 0x00,
	};
	static const uint8_t attest_domain_v1[25] = {
		'A', 'u', 'r', 'o', 'r', 'a', '/', 'E', 'L', '2', '/', 'A', 'K',
		'-', 'B', 'i', 'n', 'd', 'i', 'n', 'g', '/', 'v', '1', 0x00,
	};
	uint8_t nonce[32];
	uint8_t tpms_hash[32];
	uint8_t hedge[32];
	uint8_t sig_r[32], sig_s[32];
	struct ftpm_sha256_ctx ctx;
	struct gl2_ftpm_attest_reply rep_buf;
	struct gl2_ftpm_attest_reply *rep = &rep_buf;

	if (flags != 0ULL)
		return -22; /* -EINVAL */

	/* Anti-TOCTOU copy of 32-byte server challenge N into GL2 stack */
	ftpm_memcpy(nonce, mb->cmd_buf, sizeof(nonce));
	if (ftpm_is_all_zero(nonce, sizeof(nonce)))
		return -22; /* -EINVAL */

	ftpm_memset(rep, 0, sizeof(*rep));
	rep->magic = GL2_FTPM_ATTEST_MAGIC;
	rep->version = GL2_FTPM_ABI_VERSION;
	rep->ak_spki_len = GL2_FTPM_AK_SPKI_LEN;
	ftpm_memcpy(rep->ak_spki, st->ak_spki, GL2_FTPM_AK_SPKI_LEN);

	/* Compute composite P = SHA-256(PCR[0] || ... || PCR[14]) over exact 13 #89 PCRs */
	ftpm_sha256_init(&ctx);
	for (size_t i = 0; i < sizeof(pcr_idx_89); i++)
		ftpm_sha256_update(&ctx, st->pcrs[pcr_idx_89[i]], 32);
	ftpm_sha256_final(&ctx, rep->pcr_digest);

	/* Compute d = SHA-256("Aurora/EL2/AK-Binding/v1\0" || N || H(AK_SPKI) || P) */
	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, attest_domain_v1, sizeof(attest_domain_v1));
	ftpm_sha256_update(&ctx, nonce, sizeof(nonce));
	ftpm_sha256_update(&ctx, st->ak_hash, 32);
	ftpm_sha256_update(&ctx, rep->pcr_digest, 32);
	ftpm_sha256_final(&ctx, rep->binding_digest);

	/* Build exact 145-byte TCG TPMS_ATTEST */
	uint32_t pos = 0;
	uint8_t *t = rep->tpms;

	ftpm_put_be32(t + pos, TPM2_GENERATED_VALUE);	pos += 4;
	ftpm_put_be16(t + pos, TPM2_ST_ATTEST_QUOTE);	pos += 2;
	/* qualifiedSigner: TPM2B_NAME */
	ftpm_put_be16(t + pos, GL2_FTPM_AK_NAME_LEN);	pos += 2;
	ftpm_memcpy(t + pos, st->ak_name, GL2_FTPM_AK_NAME_LEN);
	pos += GL2_FTPM_AK_NAME_LEN;
	/* extraData: TPM2B_DATA = N */
	ftpm_put_be16(t + pos, 32);			pos += 2;
	ftpm_memcpy(t + pos, nonce, 32);		pos += 32;
	/* clockInfo: TPMS_CLOCK_INFO (17 bytes) */
	ftpm_put_be64(t + pos, ftpm_cntpct() - st->boot_epoch);
	pos += 8;
	ftpm_put_be32(t + pos, st->reset_count);	pos += 4;
	ftpm_put_be32(t + pos, st->restart_count);	pos += 4;
	t[pos++] = 1; /* safe = YES */
	/* firmwareVersion (8 bytes) */
	ftpm_put_be64(t + pos, 0x0001000000000002ULL);	pos += 8;
	/* attested.quote: TPMS_QUOTE_INFO */
	ftpm_memcpy(t + pos, pcr_select_89, sizeof(pcr_select_89));
	pos += (uint32_t)sizeof(pcr_select_89);
	ftpm_put_be16(t + pos, 32);			pos += 2;
	ftpm_memcpy(t + pos, rep->pcr_digest, 32);	pos += 32;
	rep->tpms_len = pos; /* 145 bytes */

	/* Sign SHA-256(TPMS_ATTEST) with ak_priv -> exact 72-byte TPMT_SIGNATURE */
	ftpm_sha256_once(rep->tpms, rep->tpms_len, tpms_hash);
	ftpm_drbg_bytes(st, hedge, sizeof(hedge));
	if (ftpm_p256_ecdsa_sign(st->ak_priv, tpms_hash, hedge, sig_r, sig_s) != 0) {
		ftpm_zero(rep, sizeof(*rep));
		ftpm_zero(tpms_hash, sizeof(tpms_hash));
		ftpm_zero(hedge, sizeof(hedge));
		return -5;
	}

	uint32_t spos = 0;

	ftpm_put_be16(rep->sig + spos, TPM2_ALG_ECDSA);	spos += 2;
	ftpm_put_be16(rep->sig + spos, TPM2_ALG_SHA256); spos += 2;
	ftpm_put_be16(rep->sig + spos, 32);		spos += 2;
	ftpm_memcpy(rep->sig + spos, sig_r, 32);	spos += 32;
	ftpm_put_be16(rep->sig + spos, 32);		spos += 2;
	ftpm_memcpy(rep->sig + spos, sig_s, 32);	spos += 32;
	rep->sig_len = spos; /* 72 bytes */

	ftpm_memcpy(mb->resp_buf, rep, sizeof(*rep));
	mb->resp_len = (uint32_t)sizeof(*rep);

	ftpm_zero(rep, sizeof(*rep));
	ftpm_zero(tpms_hash, sizeof(tpms_hash));
	ftpm_zero(hedge, sizeof(hedge));
	ftpm_zero(sig_r, sizeof(sig_r));
	ftpm_zero(sig_s, sizeof(sig_s));
	ftpm_zero(nonce, sizeof(nonce));
	return (int64_t)sizeof(*rep);
}

static void ftpm_derive_seal_keys(struct gl2_ftpm_state *st, uint32_t mask,
				  const uint8_t salt[16],
				  uint8_t enc_key[32], uint8_t mac_key[32])
{
	static const char d_enc[] = "Aurora/GL2-fTPM/SealEnc/v1";
	static const char d_mac[] = "Aurora/GL2-fTPM/SealMac/v1";
	uint8_t pcr_hash[32];
	uint8_t in[sizeof(d_enc) + 4 + 16 + 32];

	ftpm_hash_selected_pcrs(st, mask, pcr_hash);

	ftpm_memcpy(in, d_enc, sizeof(d_enc));
	ftpm_put_be32(in + sizeof(d_enc), mask);
	ftpm_memcpy(in + sizeof(d_enc) + 4, salt, 16);
	ftpm_memcpy(in + sizeof(d_enc) + 20, pcr_hash, 32);
	ftpm_hmac_sha256(st->sk, in, sizeof(in), enc_key);

	ftpm_memcpy(in, d_mac, sizeof(d_mac));
	ftpm_hmac_sha256(st->sk, in, sizeof(in), mac_key);

	ftpm_zero(pcr_hash, sizeof(pcr_hash));
	ftpm_zero(in, sizeof(in));
}

static void ftpm_xor_stream(const uint8_t enc_key[32], const uint8_t *in,
			    uint8_t *out, uint32_t len)
{
	uint8_t ctr_buf[4];
	uint8_t ks[32];
	uint32_t blk = 0;
	uint32_t off = 0;

	while (off < len) {
		uint32_t take = (len - off) < 32 ? (len - off) : 32;

		ftpm_put_be32(ctr_buf, blk++);
		ftpm_hmac_sha256(enc_key, ctr_buf, 4, ks);
		for (uint32_t i = 0; i < take; i++)
			out[off + i] = in[off + i] ^ ks[i];
		off += take;
	}
	ftpm_zero(ks, sizeof(ks));
}

static int64_t ftpm_op_seal(struct gl2_ftpm_state *st,
			    struct gl2_ftpm_mailbox *mb,
			    uint32_t pcr_mask, uint32_t pt_len)
{
	struct gl2_ftpm_sealed_hdr hdr;
	uint8_t enc_key[32], mac_key[32];
	uint32_t mask = pcr_mask & ((1U << GL2_FTPM_PCR_COUNT) - 1U);

	if (pt_len == 0 || pt_len > GL2_FTPM_MAX_SEAL_LEN)
		return -22; /* -EINVAL */

	/* Anti-TOCTOU copy into GL2-private scratch_cmd */
	ftpm_memcpy(st->scratch_cmd, mb->cmd_buf, pt_len);

	hdr.magic = GL2_FTPM_BLOB_MAGIC;
	hdr.version = GL2_FTPM_ABI_VERSION;
	hdr.pcr_mask = mask;
	hdr.data_len = pt_len;
	ftpm_drbg_bytes(st, hdr.salt, sizeof(hdr.salt));
	ftpm_memset(hdr.mac, 0, sizeof(hdr.mac));

	ftpm_derive_seal_keys(st, mask, hdr.salt, enc_key, mac_key);
	ftpm_xor_stream(enc_key, st->scratch_cmd,
			st->scratch_resp + sizeof(hdr), pt_len);

	/* Authenticate header fields (without mac) + ciphertext */
	ftpm_memcpy(st->scratch_resp, &hdr, sizeof(hdr));
	ftpm_hmac_sha256(mac_key, st->scratch_resp, sizeof(hdr) + pt_len, hdr.mac);
	ftpm_memcpy(st->scratch_resp, &hdr, sizeof(hdr));

	uint32_t total = (uint32_t)sizeof(hdr) + pt_len;
	ftpm_memcpy(mb->resp_buf, st->scratch_resp, total);
	mb->resp_len = total;

	ftpm_zero(enc_key, sizeof(enc_key));
	ftpm_zero(mac_key, sizeof(mac_key));
	ftpm_zero(st->scratch_cmd, pt_len);
	ftpm_zero(st->scratch_resp, total);
	return (int64_t)total;
}

static int64_t ftpm_op_unseal(struct gl2_ftpm_state *st,
			      struct gl2_ftpm_mailbox *mb,
			      uint32_t blob_len)
{
	struct gl2_ftpm_sealed_hdr hdr;
	uint8_t enc_key[32], mac_key[32], expect_mac[32];

	if (blob_len <= sizeof(hdr) ||
	    blob_len > sizeof(hdr) + GL2_FTPM_MAX_SEAL_LEN)
		return -22; /* -EINVAL */

	ftpm_memcpy(st->scratch_cmd, mb->cmd_buf, blob_len);
	ftpm_memcpy(&hdr, st->scratch_cmd, sizeof(hdr));

	if (hdr.magic != GL2_FTPM_BLOB_MAGIC ||
	    hdr.version != GL2_FTPM_ABI_VERSION ||
	    hdr.data_len == 0 ||
	    hdr.data_len > GL2_FTPM_MAX_SEAL_LEN ||
	    sizeof(hdr) + hdr.data_len != blob_len) {
		ftpm_zero(st->scratch_cmd, blob_len);
		return -22;
	}

	uint8_t saved_mac[32];
	ftpm_memcpy(saved_mac, hdr.mac, 32);
	ftpm_memset(st->scratch_cmd + offsetof(struct gl2_ftpm_sealed_hdr, mac),
		    0, 32);

	ftpm_derive_seal_keys(st, hdr.pcr_mask, hdr.salt, enc_key, mac_key);
	ftpm_hmac_sha256(mac_key, st->scratch_cmd, blob_len, expect_mac);

	int ok = ftpm_ct_eq(saved_mac, expect_mac, 32);
	if (!ok) {
		ftpm_zero(enc_key, sizeof(enc_key));
		ftpm_zero(mac_key, sizeof(mac_key));
		ftpm_zero(expect_mac, sizeof(expect_mac));
		ftpm_zero(st->scratch_cmd, blob_len);
		return -13; /* -EACCES: PCR policy mismatch or tampered blob */
	}

	ftpm_xor_stream(enc_key, st->scratch_cmd + sizeof(hdr),
			st->scratch_resp, hdr.data_len);
	ftpm_memcpy(mb->resp_buf, st->scratch_resp, hdr.data_len);
	mb->resp_len = hdr.data_len;

	ftpm_zero(enc_key, sizeof(enc_key));
	ftpm_zero(mac_key, sizeof(mac_key));
	ftpm_zero(expect_mac, sizeof(expect_mac));
	ftpm_zero(st->scratch_cmd, blob_len);
	ftpm_zero(st->scratch_resp, hdr.data_len);
	return (int64_t)hdr.data_len;
}

/*
 * Dedicated fast entry dispatcher for Open-PPL opcodes (op >= GL2_PPL_OP_INFO).
 * Reachable only via GXF_ENTER_EL1 (gl2_ppl_fast_entry), where hardware GXF
 * guarantees SPRR is active so GXF_STATUS_EL1 can be checked directly.
 */
int64_t gl2_ppl_entry_dispatch(uintptr_t base, uint64_t op, uint64_t arg0,
			       uint64_t arg1, uint64_t arg2,
			       uint64_t cpu_slot_1based, uint64_t *out_x1);
int64_t gl2_ppl_entry_dispatch(uintptr_t base, uint64_t op, uint64_t arg0,
			       uint64_t arg1, uint64_t arg2,
			       uint64_t cpu_slot_1based, uint64_t *out_x1)
{
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro = (struct gl2_ftpm_ro_view *)(base + GL2_FTPM_RO_OFF);
	uint32_t slot = (uint32_t)cpu_slot_1based;
	uint64_t local_x1 = 0;

	if (!out_x1)
		out_x1 = &local_x1;

	if (!(ftpm_gxf_status() & 1ULL))
		return -1;
	if (st->magic != GL2_FTPM_STATE_MAGIC || ro->magic != GL2_FTPM_RO_MAGIC)
		return -5; /* -EIO */
	if (slot == 0 || slot > GL2_FTPM_MAX_CPUS)
		return -22; /* -EINVAL */

	return gl2_ppl_dispatch(base, st, ro, op, arg0, arg1, arg2, slot, out_x1);
}

int64_t gl2_ftpm_dispatch(uintptr_t base, uint64_t op, uint64_t arg0,
			  uint64_t arg1, uint64_t arg2, uint64_t cpu_slot_1based,
			  uint64_t *out_x1)
{
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro = (struct gl2_ftpm_ro_view *)(base + GL2_FTPM_RO_OFF);
	struct gl2_ftpm_mailbox *mb = (struct gl2_ftpm_mailbox *)(base + GL2_FTPM_MBOX_OFF);
	uint32_t slot = (uint32_t)cpu_slot_1based;
	uint64_t local_x1 = 0;
	int64_t ret = -38; /* -ENOSYS */

	if (!out_x1)
		out_x1 = &local_x1;
	*out_x1 = 0;

	/*
	 * Verify hardware Guarded Mode (GL2). Only pre-OS boot firmware
	 * (SPRR_CONFIG_EL1 == 0, via gl2_ftpm_preos_entry) may invoke
	 * PING/INFO/SUBMIT_TPM2 before OS SPRR activation; once SPRR is
	 * enabled and locked, GL2 is unconditionally required for every op.
	 * Check SPRR_CONFIG_EL1 BEFORE reading GXF_STATUS_EL1, because
	 * GXF_STATUS_EL1 UNDEFs on Apple Silicon while SPRR_CONFIG_EL1 == 0.
	 */
	if (ftpm_sprr_config() == 0ULL) {
		if (op != GL2_FTPM_OP_PING && op != GL2_FTPM_OP_INFO &&
		    op != GL2_FTPM_OP_SUBMIT_TPM2)
			return -1;
	} else if (!(ftpm_gxf_status() & 1ULL)) {
		return -1;
	}

	if (st->magic != GL2_FTPM_STATE_MAGIC || ro->magic != GL2_FTPM_RO_MAGIC)
		return -5; /* -EIO */

	if (slot == 0 || slot > GL2_FTPM_MAX_CPUS)
		return -22; /* -EINVAL */

	if (op >= GL2_PPL_OP_INFO)
		return gl2_ppl_dispatch(base, st, ro, op, arg0, arg1, arg2, slot, out_x1);

	switch (op) {
	case GL2_FTPM_OP_PING:
		return (int64_t)GL2_FTPM_PING_MAGIC;

	case GL2_FTPM_OP_INFO:
		return ((int64_t)ro->version << 48) |
		       ((int64_t)(ro->cmd_count & 0xFFFFFFULL) << 24) |
		       ((int64_t)(ro->pcr_gen & 0xFFFFULL) << 8) |
		       (int64_t)(ro->event_count & 0xFFULL);

	case GL2_FTPM_OP_SUBMIT_TPM2: {
		uint32_t cmd_len = (uint32_t)arg0;

		if (arg0 < 10 || arg0 > GL2_FTPM_MAX_TPM_BUF)
			return -22;
		ftpm_spin_lock(st, slot);
		ftpm_memcpy(st->scratch_cmd, mb->cmd_buf, cmd_len);
		int rlen = ftpm_process_tpm2(st, ro, st->scratch_cmd, cmd_len,
					     st->scratch_resp);
		if (rlen > 0 && rlen <= (int)GL2_FTPM_MAX_TPM_BUF) {
			ftpm_memcpy(mb->resp_buf, st->scratch_resp, (size_t)rlen);
			mb->resp_len = (uint32_t)rlen;
			mb->req_seq++;
			mb->last_rc = 0;
			ret = rlen;
		} else {
			mb->last_rc = -5;
			ret = -5;
		}
		ftpm_zero(st->scratch_cmd, cmd_len);
		if (rlen > 0)
			ftpm_zero(st->scratch_resp, (size_t)rlen);
		ftpm_spin_unlock(st);
		return ret;
	}

	case GL2_FTPM_OP_QUOTE:
		ftpm_spin_lock(st, slot);
		ret = ftpm_op_quote(st, ro, mb, (uint32_t)arg0);
		ftpm_spin_unlock(st);
		return ret;

	case GL2_FTPM_OP_SEAL:
		ftpm_spin_lock(st, slot);
		ret = ftpm_op_seal(st, mb, (uint32_t)arg0, (uint32_t)arg1);
		ftpm_spin_unlock(st);
		return ret;

	case GL2_FTPM_OP_UNSEAL:
		ftpm_spin_lock(st, slot);
		ret = ftpm_op_unseal(st, mb, (uint32_t)arg0);
		ftpm_spin_unlock(st);
		return ret;

	case GL2_FTPM_OP_ATTEST_QUOTE:
		ftpm_spin_lock(st, slot);
		ret = ftpm_op_attest_quote(st, mb, arg0);
		ftpm_spin_unlock(st);
		return ret;

	case GL2_FTPM_OP_EXPORT_NVRAM:
		ftpm_spin_lock(st, slot);
		ret = ftpm_op_export_nvram(st, mb);
		ftpm_spin_unlock(st);
		return ret;

	case GL2_FTPM_OP_IMPORT_NVRAM:
		ftpm_spin_lock(st, slot);
		ret = ftpm_op_import_nvram(st, mb, arg0);
		ftpm_spin_unlock(st);
		return ret;

	default:
		return -38; /* -ENOSYS */
	}
}
