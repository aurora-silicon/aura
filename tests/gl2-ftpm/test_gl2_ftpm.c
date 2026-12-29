/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Host checks for the v1 fTPM commands, P-256 attestation and boot log.
 * tests/run-gl2-ftpm.sh verifies the wire data with a second implementation.
 */

#define GL2_FTPM_HOST_TEST 1

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../src/gl2_ftpm_core.c"
#include "../../src/gl2_ftpm_log.h"

static uint8_t carveout[GL2_FTPM_TOTAL_SIZE] __attribute__((aligned(16384)));

static void hex_print(FILE *f, const uint8_t *p, size_t n)
{
	for (size_t i = 0; i < n; i++)
		fprintf(f, "%02x", p[i]);
}

static void init_test_env(struct gl2_ftpm_state **st_out,
			  struct gl2_ftpm_ro_view **ro_out,
			  struct gl2_ftpm_mailbox **mb_out)
{
	memset(carveout, 0, sizeof(carveout));
	struct gl2_ftpm_state *st =
		(struct gl2_ftpm_state *)(carveout + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro =
		(struct gl2_ftpm_ro_view *)(carveout + GL2_FTPM_RO_OFF);
	struct gl2_ftpm_mailbox *mb =
		(struct gl2_ftpm_mailbox *)(carveout + GL2_FTPM_MBOX_OFF);

	st->magic = GL2_FTPM_STATE_MAGIC;
	ro->magic = GL2_FTPM_RO_MAGIC;
	ro->version = GL2_FTPM_ABI_VERSION;
	ro->pcr_count = GL2_FTPM_PCR_COUNT;

	uint8_t seed[32];

	for (size_t i = 0; i < 32; i++) {
		seed[i] = (uint8_t)(0xa5U ^ (i * 17U));
		st->sk[i] = (uint8_t)(0x5aU ^ (i * 13U));
		st->drbg_key[i] = (uint8_t)(0x3cU ^ (i * 29U));
	}

	assert(ftpm_init_ak(st, ro, seed) == 0);
	assert(!memcmp(ro->ak_id, st->ak_hash, sizeof(ro->ak_id)));

	/* Seed non-zero boot measurements in PCR 0, 1, 4, 7 */
	uint8_t d[32];

	ftpm_sha256_once("boot-pcr0", 9, d);
	ftpm_pcr_extend_locked(st, ro, 0, d, GL2_FTPM_EV_AURA_CODE, "pcr0");
	ftpm_sha256_once("boot-pcr1", 9, d);
	ftpm_pcr_extend_locked(st, ro, 1, d, GL2_FTPM_EV_LINUX_FDT, "pcr1");
	ftpm_sha256_once("boot-pcr4", 9, d);
	ftpm_pcr_extend_locked(st, ro, 4, d, GL2_FTPM_EV_KERNEL_IMG, "pcr4");
	ftpm_sha256_once("secboot=enforce", 15, d);
	ftpm_pcr_extend_locked(st, ro, 7, d, GL2_FTPM_EV_SECBOOT, "secboot=enforce");

	gl2_ftpm_boot_log(ro);
	*st_out = st;
	*ro_out = ro;
	*mb_out = mb;
}

static uint32_t submit_tpm2(struct gl2_ftpm_mailbox *mb, const uint8_t *cmd,
			    size_t len, uint8_t *resp_out, size_t *rlen_out)
{
	memcpy(mb->cmd_buf, cmd, len);
	int64_t rc = gl2_ftpm_dispatch((uintptr_t)carveout,
				       GL2_FTPM_OP_SUBMIT_TPM2, len, 0, 0);

	assert(rc >= 10 && rc <= GL2_FTPM_MAX_TPM_BUF);
	if (resp_out)
		memcpy(resp_out, mb->resp_buf, (size_t)rc);
	if (rlen_out)
		*rlen_out = (size_t)rc;
	return ftpm_get_be32(mb->resp_buf + 6);
}

#ifdef HAVE_TSS2
extern void test_esys(void);

size_t test_submit(const uint8_t *cmd, size_t n, uint8_t *reply)
{
	struct gl2_ftpm_mailbox *mb = (void *)(carveout + GL2_FTPM_MBOX_OFF);
	size_t len;
	submit_tpm2(mb, cmd, n, reply, &len);
	return len;
}
#endif

static size_t submit_wire(struct gl2_ftpm_mailbox *mb, const uint8_t *cmd, size_t len)
{
	size_t n;
	uint8_t prefix[GL2_FTPM_MAX_TPM_BUF];
	assert(len <= sizeof(prefix));
	memcpy(prefix, cmd, len);
	for (size_t i = 10; i < len; i++) {
		ftpm_put_be32(prefix + 2, i);
		assert(submit_tpm2(mb, prefix, i, NULL, NULL) != TPM2_RC_SUCCESS);
	}
	submit_tpm2(mb, cmd, len, NULL, &n);
	assert(n == ftpm_get_be32(mb->resp_buf + 2));
	return n;
}

static uint32_t handle_op(struct gl2_ftpm_mailbox *mb, uint32_t cc, uint32_t h)
{
	uint8_t cmd[14] = { 0x80, 1, 0, 0, 0, 14 };

	ftpm_put_be32(cmd + 6, cc);
	ftpm_put_be32(cmd + 10, h);
	return submit_tpm2(mb, cmd, sizeof(cmd), NULL, NULL);
}

static void test_storage_boundary(struct gl2_ftpm_state *st, struct gl2_ftpm_mailbox *mb)
{
	static const uint32_t refused[] = {
		0x122, 0x12a, 0x137, 0x14e, 0x169, /* NV commands */
	};
	struct gl2_ftpm_state before = *st;
	uint8_t *pt = carveout + GL2_PT_STATE_OFF;

	memset(pt, 0x5c, 64);
	memset(mb->cmd_buf, 0xa5, sizeof(mb->cmd_buf));
	/* Standalone monitor (non-FULL) refuses NV export (-EOPNOTSUPP) and unknown ops (-ENOSYS). */
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV, 0, 0, 0) == -95);
	for (int i = 0; i < 3; i++) {
		mb->cmd_buf[64] ^= i == 2;
		assert(gl2_ftpm_dispatch((uintptr_t)carveout, 8, 688, 0, 0) == -38);
	}
	assert(!memcmp(st, &before, sizeof(before)));
	for (unsigned i = 0; i < sizeof(refused) / sizeof(refused[0]); i++)
		assert(handle_op(mb, refused[i], TPM2_RH_OWNER) == TPM2_RC_COMMAND_CODE);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, 1, 4097, 0, 0) == -22);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, 1, (1ULL << 32) + 10, 0, 0) == -22);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, 4, 1, (1ULL << 32) + 1, 0) == -22);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, 5, (1ULL << 32) + 72, 0, 0) == -22);

	/* Linux uses these attributes to translate handles across save/load. */
	uint8_t cap[22] = { 0x80, 1, 0, 0, 0, 22, 0, 0, 1, 0x7a, 0, 0, 0, 2 };
	ftpm_put_be32(cap + 18, UINT32_MAX);
	assert(!submit_tpm2(mb, cap, sizeof(cap), NULL, NULL));
	assert(ftpm_get_be32(mb->resp_buf + 15) == 32);
	uint32_t last = 0;
	for (unsigned i = 0; i < 32; i++) {
		uint32_t attr = ftpm_get_be32(mb->resp_buf + 19 + i * 4);
		uint32_t cc = attr & 0xffff;
		assert(cc > last);
		last = cc;
		assert(!!(attr & (1U << 28)) == (cc == TPM2_CC_CREATE_PRIMARY ||
			cc == TPM2_CC_LOAD || cc == TPM2_CC_START_AUTH_SESSION ||
			cc == TPM2_CC_CONTEXT_LOAD));
		if (cc == TPM2_CC_START_AUTH_SESSION || cc == TPM2_CC_CERTIFY ||
		    cc == TPM2_CC_OBJECT_CHANGE_AUTH || cc == TPM2_CC_EVICT_CONTROL)
			assert(((attr >> 25) & 7) == 2);
		for (unsigned j = 0; j < sizeof(refused) / sizeof(refused[0]); j++)
			assert(cc != refused[j]);
	}
}

static uint32_t policy_pcr(struct gl2_ftpm_mailbox *mb, uint32_t h)
{
	/* SHA-256 bank, PCRs 0 and 10, no caller digest. */
	uint8_t cmd[26] = { 0x80, 1, 0, 0, 0, 26, 0, 0, 1, 0x7f, 0, 0, 0, 0,
			    0, 0, 0, 0, 0, 1, 0, 11, 3, 1, 4, 0 };

	ftpm_put_be32(cmd + 10, h);
	return submit_tpm2(mb, cmd, sizeof(cmd), NULL, NULL);
}

/* Is want among the handles GetCapability(HANDLES) lists from prop? */
static int cap_lists(struct gl2_ftpm_mailbox *mb, uint32_t prop, uint32_t want)
{
	uint8_t cmd[22] = { 0x80, 1, 0, 0, 0, 22, 0, 0, 1, 0x7a, 0, 0, 0, 1 };

	ftpm_put_be32(cmd + 14, prop);
	ftpm_put_be32(cmd + 18, 8);
	assert(!submit_tpm2(mb, cmd, sizeof(cmd), NULL, NULL));
	uint32_t n = ftpm_get_be32(mb->resp_buf + 15);
	assert(n <= GL2_FTPM_MAX_SESSIONS);
	for (uint32_t i = 0; i < n; i++)
		if (ftpm_get_be32(mb->resp_buf + 19 + 4 * i) == want)
			return 1;
	return 0;
}

static void test_stale_session(struct gl2_ftpm_state *st, struct gl2_ftpm_ro_view *ro,
			       struct gl2_ftpm_mailbox *mb, uint32_t h, uint8_t unseal[27])
{
	uint8_t load[60] = { 0x80, 1, 0, 0, 0, 60, 0, 0, 1, 0x61 };
	uint32_t saved_h = h - TPM2_POLICY_BASE + TPM2_SAVED_BASE;

	/* Loaded sessions list under 0x02 by policy handle, saved ones under 0x03. */
	assert(cap_lists(mb, TPM2_SAVED_BASE, h));
	assert(!cap_lists(mb, TPM2_POLICY_BASE, saved_h));
	assert(handle_op(mb, TPM2_CC_FLUSH_CONTEXT, saved_h) == TPM2_RC_HANDLE);
	assert(!handle_op(mb, TPM2_CC_CONTEXT_SAVE, h));
	memcpy(load + 10, mb->resp_buf + 10, 50);
	assert(!cap_lists(mb, TPM2_SAVED_BASE, h));
	assert(cap_lists(mb, TPM2_POLICY_BASE, saved_h));
	assert(!cap_lists(mb, saved_h + 0x01000001U, saved_h));
	assert(submit_tpm2(mb, unseal, 27, NULL, NULL) == TPM2_RC_POLICY_FAIL);
	load[59] ^= 1;
	assert(submit_tpm2(mb, load, 60, NULL, NULL) == TPM2_RC_INTEGRITY);
	load[59] ^= 1;
	uint8_t d[32] = { 1 };
	ftpm_pcr_extend_locked(st, ro, 10, d, GL2_FTPM_EV_RUNTIME_EXT, "saved");
	assert(!submit_tpm2(mb, load, 60, NULL, NULL));
	assert(submit_tpm2(mb, load, 60, NULL, NULL) == TPM2_RC_HANDLE);
	assert(submit_tpm2(mb, unseal, 27, NULL, NULL) == TPM2_RC_PCR_CHANGED);
	/* Even a generation wrap cannot clear the invalidation. */
	uint32_t gen = ro->pcr_gen;
	ro->pcr_gen = st->sessions[h - TPM2_POLICY_BASE].pcr_gen;
	assert(submit_tpm2(mb, unseal, 27, NULL, NULL) == TPM2_RC_PCR_CHANGED);
	ro->pcr_gen = gen;
	assert(!handle_op(mb, TPM2_CC_CONTEXT_SAVE, h));
	assert(submit_tpm2(mb, load, 60, NULL, NULL) == TPM2_RC_INTEGRITY);
	assert(!handle_op(mb, TPM2_CC_FLUSH_CONTEXT, saved_h));
	assert(submit_tpm2(mb, load, 60, NULL, NULL) == TPM2_RC_HANDLE);
}

static void test_objects(struct gl2_ftpm_state *st, struct gl2_ftpm_ro_view *ro,
			 struct gl2_ftpm_mailbox *mb, uint8_t sign_pub[88], uint8_t signature[72])
{
	uint8_t cmd[2048];
	test_storage_boundary(st, mb);
	uint32_t p;

	/* Helper macro: append password session auth (RS_PW, empty pw) */
#define APPEND_PW_AUTH(buf, pos) do { \
		ftpm_put_be32((buf) + (pos), 9); (pos) += 4; \
		ftpm_put_be32((buf) + (pos), TPM2_RS_PW); (pos) += 4; \
		ftpm_put_be16((buf) + (pos), 0); (pos) += 2; \
		(buf)[(pos)++] = 0; \
		ftpm_put_be16((buf) + (pos), 0); (pos) += 2; \
	} while (0)

	/*
	 * Reproduce Linux CONFIG_TCG_TPM2_HMAC's tpm2_create_null_primary()
	 * (drivers/char/tpm/tpm2-sessions.c): TPM2_CreatePrimary under
	 * TPM2_RH_NULL with TPM2_OA_NULL_KEY (FTPM_PRIMARY | TPMA_OBJ_NO_DA).
	 * GL2 fTPM intentionally restricts primaries to TPM2_RH_OWNER (no
	 * salted/AES-CFB bus encryption), so TPM2_RH_NULL must fail cleanly
	 * with TPM2_RC_HANDLE (0x8b / 139), while the exact same NO_DA
	 * template succeeds under TPM2_RH_OWNER.
	 */
	p = 10;
	ftpm_put_be32(cmd + p, TPM2_RH_NULL); p += 4;
	APPEND_PW_AUTH(cmd, p);
	ftpm_put_be16(cmd + p, 4); p += 2;
	ftpm_put_be16(cmd + p, 0); p += 2;
	ftpm_put_be16(cmd + p, 0); p += 2;
	uint8_t null_tmpl[26] = {0};
	ftpm_put_be16(null_tmpl + 0, TPM2_ALG_ECC);
	ftpm_put_be16(null_tmpl + 2, TPM2_ALG_SHA256);
	ftpm_put_be32(null_tmpl + 4, FTPM_PRIMARY | TPMA_OBJ_NO_DA);
	ftpm_put_be16(null_tmpl + 8, 0);
	memcpy(null_tmpl + 10, ftpm_storage_params, sizeof(ftpm_storage_params));
	ftpm_put_be16(cmd + p, sizeof(null_tmpl)); p += 2;
	memcpy(cmd + p, null_tmpl, sizeof(null_tmpl)); p += sizeof(null_tmpl);
	memset(cmd + p, 0, 6); p += 6;
	ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_CREATE_PRIMARY);
	assert(submit_wire(mb, cmd, p) == 10);
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_HANDLE);

	/* Same NO_DA P-256 primary template under TPM2_RH_OWNER succeeds */
	ftpm_put_be32(cmd + 10, TPM2_RH_OWNER);
	assert(submit_wire(mb, cmd, p) > 30);
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	assert(!handle_op(mb, TPM2_CC_FLUSH_CONTEXT, ftpm_get_be32(mb->resp_buf + 10)));

	/* CreatePrimary (SRK P-256 storage key under RH_OWNER) */
	p = 10;
	ftpm_put_be32(cmd + p, TPM2_RH_OWNER); p += 4;
	APPEND_PW_AUTH(cmd, p);
	/* inSensitive: empty */
	ftpm_put_be16(cmd + p, 4); p += 2;
	ftpm_put_be16(cmd + p, 0); p += 2;
	ftpm_put_be16(cmd + p, 0); p += 2;
	/* inPublic: ECC SHA256 restricted|decrypt|userWithAuth */
	uint8_t srk_tmpl[26] = {0};
	ftpm_put_be16(srk_tmpl + 0, TPM2_ALG_ECC);
	ftpm_put_be16(srk_tmpl + 2, TPM2_ALG_SHA256);
	ftpm_put_be32(srk_tmpl + 4, FTPM_PRIMARY);
	ftpm_put_be16(srk_tmpl + 8, 0);
	memcpy(srk_tmpl + 10, ftpm_storage_params, sizeof(ftpm_storage_params));
	ftpm_put_be16(cmd + p, sizeof(srk_tmpl)); p += 2;
	memcpy(cmd + p, srk_tmpl, sizeof(srk_tmpl)); p += sizeof(srk_tmpl);
	memset(cmd + p, 0, 6); p += 6;
	ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_CREATE_PRIMARY);
	int64_t rlen = submit_wire(mb, cmd, p);
	assert(rlen > 30 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	uint32_t srk_h = ftpm_get_be32(mb->resp_buf + 10);
	assert((srk_h & 0xFF000000U) == 0x80000000U && srk_h != GL2_FTPM_AK_HANDLE);

	/* Create + Load child ECC P-256 signing key under SRK */
	p = 10;
	ftpm_put_be32(cmd + p, srk_h); p += 4;
	APPEND_PW_AUTH(cmd, p);
	ftpm_put_be16(cmd + p, 4); p += 2;
	ftpm_put_be16(cmd + p, 0); p += 2;
	ftpm_put_be16(cmd + p, 0); p += 2;
	uint8_t sign_tmpl[24] = {0};
	ftpm_put_be16(sign_tmpl + 0, TPM2_ALG_ECC);
	ftpm_put_be16(sign_tmpl + 2, TPM2_ALG_SHA256);
	ftpm_put_be32(sign_tmpl + 4, FTPM_SIGNING);
	ftpm_put_be16(sign_tmpl + 8, 0);
	memcpy(sign_tmpl + 10, ftpm_sign_params, sizeof(ftpm_sign_params));
	ftpm_put_be16(cmd + p, sizeof(sign_tmpl)); p += 2;
	memcpy(cmd + p, sign_tmpl, sizeof(sign_tmpl)); p += sizeof(sign_tmpl);
	memset(cmd + p, 0, 6); p += 6;
	ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_CREATE);
	rlen = submit_wire(mb, cmd, p);
	assert(rlen > 100 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	uint32_t roff = 14; /* skip hdr(10) + paramSize(4) */
	uint16_t priv_len = ftpm_get_be16(mb->resp_buf + roff); roff += 2;
	uint8_t child_priv[512];
	assert(priv_len <= sizeof(child_priv));
	memcpy(child_priv, mb->resp_buf + roff, priv_len); roff += priv_len;
	uint16_t pub_len = ftpm_get_be16(mb->resp_buf + roff); roff += 2;
	uint8_t child_pub[256];
	assert(pub_len <= sizeof(child_pub));
	memcpy(child_pub, mb->resp_buf + roff, pub_len);

	/* Test TPM2_EvictControl persistent handle lifecycle (0x81000000) */
	{
		uint32_t ph = 0x81000000U;

		/* Persist SRK transient handle to 0x81000000 */
		p = 10;
		ftpm_put_be32(cmd + p, TPM2_RH_OWNER); p += 4;
		ftpm_put_be32(cmd + p, srk_h); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be32(cmd + p, ph); p += 4;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_EVICT_CONTROL);
		rlen = submit_wire(mb, cmd, p);
		assert(rlen >= 19 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);

		/* Duplicate persist to occupied slot must fail with NV_DEFINED */
		rlen = submit_wire(mb, cmd, p);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_NV_DEFINED);

		/* Persistent handle outside 0x81000000..0x81000003 must fail with TPM2_RC_HANDLE */
		ftpm_put_be32(cmd + p - 4, 0x81000004U);
		assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_HANDLE);
		ftpm_put_be32(cmd + p - 4, 0x81FFFFFFU);
		assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_HANDLE);
		ftpm_put_be32(cmd + p - 4, ph);

		/* FlushContext on persistent handle must fail (not transient) */
		uint8_t flush_ph[14];
		ftpm_put_be16(flush_ph + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(flush_ph + 2, 14);
		ftpm_put_be32(flush_ph + 6, TPM2_CC_FLUSH_CONTEXT);
		ftpm_put_be32(flush_ph + 10, ph);
		assert(submit_tpm2(mb, flush_ph, sizeof(flush_ph), NULL, NULL) == TPM2_RC_HANDLE);

		/* ReadPublic on 0x81000000 succeeds */
		uint8_t rp_ph[14];
		ftpm_put_be16(rp_ph + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(rp_ph + 2, 14);
		ftpm_put_be32(rp_ph + 6, TPM2_CC_READ_PUBLIC);
		ftpm_put_be32(rp_ph + 10, ph);
		assert(submit_tpm2(mb, rp_ph, sizeof(rp_ph), NULL, NULL) == TPM2_RC_SUCCESS);

		/* GetCapability(CAP_HANDLES, 0x81000000) returns [0x81000000] */
		uint8_t gcap[22];
		ftpm_put_be16(gcap + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(gcap + 2, 22);
		ftpm_put_be32(gcap + 6, TPM2_CC_GET_CAPABILITY);
		ftpm_put_be32(gcap + 10, TPM2_CAP_HANDLES);
		ftpm_put_be32(gcap + 14, ph);
		ftpm_put_be32(gcap + 18, 4);
		assert(submit_tpm2(mb, gcap, sizeof(gcap), NULL, NULL) == TPM2_RC_SUCCESS);
		assert(ftpm_get_be32(mb->resp_buf + 15) == 1U);
		assert(ftpm_get_be32(mb->resp_buf + 19) == ph);

		/* Load child key directly under persistent parent 0x81000000 */
		p = 10;
		ftpm_put_be32(cmd + p, ph); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be16(cmd + p, priv_len); p += 2;
		memcpy(cmd + p, child_priv, priv_len); p += priv_len;
		ftpm_put_be16(cmd + p, pub_len); p += 2;
		memcpy(cmd + p, child_pub, pub_len); p += pub_len;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_LOAD);
		rlen = submit_wire(mb, cmd, p);
		assert(rlen > 20 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		uint32_t ph_child = ftpm_get_be32(mb->resp_buf + 10);
		uint8_t flush_c[14];
		ftpm_put_be16(flush_c + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(flush_c + 2, 14);
		ftpm_put_be32(flush_c + 6, TPM2_CC_FLUSH_CONTEXT);
		ftpm_put_be32(flush_c + 10, ph_child);
		assert(submit_tpm2(mb, flush_c, sizeof(flush_c), NULL, NULL) == TPM2_RC_SUCCESS);

		/* Evict 0x81000000 and verify ReadPublic now fails */
		p = 10;
		ftpm_put_be32(cmd + p, TPM2_RH_OWNER); p += 4;
		ftpm_put_be32(cmd + p, ph); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be32(cmd + p, ph); p += 4;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_EVICT_CONTROL);
		rlen = submit_wire(mb, cmd, p);
		assert(rlen >= 19 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		assert(submit_tpm2(mb, rp_ph, sizeof(rp_ph), NULL, NULL) == TPM2_RC_HANDLE);
	}

	/* Load child signing key */
	p = 10;
	ftpm_put_be32(cmd + p, srk_h); p += 4;
	APPEND_PW_AUTH(cmd, p);
	ftpm_put_be16(cmd + p, priv_len); p += 2;
	memcpy(cmd + p, child_priv, priv_len); p += priv_len;
	ftpm_put_be16(cmd + p, pub_len); p += 2;
	memcpy(cmd + p, child_pub, pub_len); p += pub_len;
	ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_LOAD);
	rlen = submit_wire(mb, cmd, p);
	assert(rlen > 20 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	uint32_t sign_h = ftpm_get_be32(mb->resp_buf + 10);

	/* Sign a 32B digest for independent verification */
	uint8_t msg_digest[32];
	ftpm_sha256_once((const uint8_t *)"sso-oidc-token-2026", 19, msg_digest);
	p = 10;
	ftpm_put_be32(cmd + p, sign_h); p += 4;
	APPEND_PW_AUTH(cmd, p);
	ftpm_put_be16(cmd + p, 32); p += 2;
	memcpy(cmd + p, msg_digest, 32); p += 32;
	ftpm_put_be16(cmd + p, TPM2_ALG_NULL); p += 2;
	ftpm_put_be16(cmd + p, 0x8024); p += 2;
	ftpm_put_be32(cmd + p, TPM2_RH_NULL); p += 4;
	ftpm_put_be16(cmd + p, 0); p += 2;
	ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_SIGN);
	rlen = submit_wire(mb, cmd, p);
	assert(rlen == 91 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	memcpy(sign_pub, child_pub, 88);
	memcpy(signature, mb->resp_buf + 14, 72);

	/* Adversarial: Sign(AK 0x80000000) MUST be refused! */
	ftpm_put_be32(cmd + 10, GL2_FTPM_AK_HANDLE);
	rlen = submit_wire(mb, cmd, p);
	assert(rlen == 10 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_HANDLE);

	/* ContextSave + FlushContext + ContextLoad (for Linux /dev/tpmrm0!) */
	p = 10;
	ftpm_put_be32(cmd + p, sign_h); p += 4;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_SAVE);
	rlen = submit_wire(mb, cmd, p);
	assert(rlen > 60 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	uint8_t saved_ctx[1024];
	uint32_t saved_ctx_len = (uint32_t)(rlen - 10);
	assert(saved_ctx_len <= sizeof(saved_ctx));
	memcpy(saved_ctx, mb->resp_buf + 10, saved_ctx_len);

	/* Flush original transient object, verify ContextSave on missing -> TPM2_RC_REFERENCE_H0 */
	ftpm_put_be32(cmd + 6, TPM2_CC_FLUSH_CONTEXT);
	assert(submit_wire(mb, cmd, 14) == 10);
	ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_SAVE);
	assert(submit_wire(mb, cmd, 14) == 10);
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_REFERENCE_H0);

	/* Tampered ContextLoad MUST fail with TPM2_RC_INTEGRITY */
	p = 10;
	memcpy(cmd + p, saved_ctx, saved_ctx_len);
	cmd[p + saved_ctx_len - 1] ^= 0x01;
	p += saved_ctx_len;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_LOAD);
	assert(submit_wire(mb, cmd, p) == 10);
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_INTEGRITY);

	/* Reject authenticated records with malformed internal lengths or types. */
	uint8_t invalid[1024];
	struct gl2_ftpm_obj malformed;
	memcpy(invalid, cmd, p);
	assert(ftpm_unwrap(st, &malformed, saved_ctx, FTPM_CTX_HEADER));
	malformed.pub_len = 255;
	ftpm_wrap(st, &malformed, invalid + 10, FTPM_CTX_HEADER);
	assert(submit_tpm2(mb, invalid, p, NULL, NULL) == TPM2_RC_INTEGRITY);
	malformed.pub_len = pub_len;
	malformed.secret_len = 255;
	ftpm_wrap(st, &malformed, invalid + 10, FTPM_CTX_HEADER);
	assert(submit_tpm2(mb, invalid, p, NULL, NULL) == TPM2_RC_INTEGRITY);
	malformed.secret_len = 32;
	malformed.pub[1] = 0xff;
	ftpm_wrap(st, &malformed, invalid + 10, FTPM_CTX_HEADER);
	assert(submit_tpm2(mb, invalid, p, NULL, NULL) == TPM2_RC_INTEGRITY);
	assert(!ftpm_find_obj(st, sign_h));

	/* Valid ContextLoad restores key */
	cmd[10 + saved_ctx_len - 1] ^= 0x01;
	assert(submit_wire(mb, cmd, p) == 14);
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	assert(sign_h == ftpm_get_be32(mb->resp_buf + 10));

	/* Trial PolicyPCR -> Create KEYEDHASH -> Load -> PolicyPCR Unseal (pass, then fail on extend) */
	p = 10;
	ftpm_put_be32(cmd + p, TPM2_RH_NULL); p += 4;
	ftpm_put_be32(cmd + p, TPM2_RH_NULL); p += 4;
	ftpm_put_be16(cmd + p, 16); p += 2;
	memset(cmd + p, 0x42, 16); p += 16; /* nonceCaller */
	ftpm_put_be16(cmd + p, 0); p += 2;  /* encryptedSalt */
	cmd[p++] = TPM2_SE_TRIAL;
	ftpm_put_be16(cmd + p, TPM2_ALG_NULL); p += 2;
	ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_START_AUTH_SESSION);
	rlen = submit_wire(mb, cmd, p);
	assert(rlen == 32 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	uint32_t trial_sh = ftpm_get_be32(mb->resp_buf + 10);

	/* PolicyPCR on PCR 0 + PCR 10 */
	p = 10;
	ftpm_put_be32(cmd + p, trial_sh); p += 4;
	ftpm_put_be16(cmd + p, 0); p += 2; /* empty expected digest -> use live PCRs */
	ftpm_put_be32(cmd + p, 1); p += 4; /* 1 bank */
	ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
	cmd[p++] = 3; cmd[p++] = 0x01; cmd[p++] = 0x04; cmd[p++] = 0x00; /* PCR 0 & 10 */
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_POLICY_PCR);
	assert(submit_wire(mb, cmd, p) == 10);
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);

	/* PolicyGetDigest */
	p = 14;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_POLICY_GET_DIGEST);
	ftpm_put_be32(cmd + 10, trial_sh);
	assert(submit_wire(mb, cmd, p) == 44);
	uint8_t pcr_policy[32];
	memcpy(pcr_policy, mb->resp_buf + 12, 32);

	/* Create KEYEDHASH sealed secret bound to pcr_policy (NO userWithAuth!) */
	const char *secret_str = "luks-root-passphrase-2026";
	uint16_t secret_len = (uint16_t)strlen(secret_str);
	p = 10;
	ftpm_put_be32(cmd + p, srk_h); p += 4;
	APPEND_PW_AUTH(cmd, p);
	ftpm_put_be16(cmd + p, (uint16_t)(4 + secret_len)); p += 2;
	ftpm_put_be16(cmd + p, 0); p += 2;
	ftpm_put_be16(cmd + p, secret_len); p += 2;
	memcpy(cmd + p, secret_str, secret_len); p += secret_len;
	ftpm_put_be16(cmd + p, 46); p += 2;
	ftpm_put_be16(cmd + p, TPM2_ALG_KEYEDHASH); p += 2;
	ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
	ftpm_put_be32(cmd + p, TPMA_OBJ_FIXED_TPM | TPMA_OBJ_FIXED_PARENT); p += 4;
	ftpm_put_be16(cmd + p, 32); p += 2;
	memcpy(cmd + p, pcr_policy, 32); p += 32;
	ftpm_put_be16(cmd + p, TPM2_ALG_NULL); p += 2;
	memset(cmd + p, 0, 8); p += 8;
	ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_CREATE);
	rlen = submit_wire(mb, cmd, p);
	assert(rlen > 100 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	roff = 14;
	uint16_t kh_priv_len = ftpm_get_be16(mb->resp_buf + roff); roff += 2;
	uint8_t kh_priv[512];
	assert(kh_priv_len <= sizeof(kh_priv));
	memcpy(kh_priv, mb->resp_buf + roff, kh_priv_len); roff += kh_priv_len;
	uint16_t kh_pub_len = ftpm_get_be16(mb->resp_buf + roff); roff += 2;
	uint8_t kh_pub[256];
	assert(kh_pub_len <= sizeof(kh_pub));
	memcpy(kh_pub, mb->resp_buf + roff, kh_pub_len);

	/* Load KEYEDHASH */
	p = 10;
	ftpm_put_be32(cmd + p, srk_h); p += 4;
	APPEND_PW_AUTH(cmd, p);
	ftpm_put_be16(cmd + p, kh_priv_len); p += 2;
	memcpy(cmd + p, kh_priv, kh_priv_len); p += kh_priv_len;
	ftpm_put_be16(cmd + p, kh_pub_len); p += 2;
	memcpy(cmd + p, kh_pub, kh_pub_len); p += kh_pub_len;
	ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_LOAD);
	assert(submit_wire(mb, cmd, p) > 20);
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	uint32_t kh_h = ftpm_get_be32(mb->resp_buf + 10);
	/* Fill remaining transient object slots and verify OBJECT_MEMORY when full. */
	uint32_t extra_objs[GL2_FTPM_MAX_OBJECTS];
	uint32_t extra_obj_cnt = 0;
	while (submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_SUCCESS) {
		assert(extra_obj_cnt < GL2_FTPM_MAX_OBJECTS);
		extra_objs[extra_obj_cnt++] = ftpm_get_be32(mb->resp_buf + 10);
	}
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_OBJECT_MEMORY);
	for (uint32_t i = 0; i < extra_obj_cnt; i++)
		assert(!handle_op(mb, TPM2_CC_FLUSH_CONTEXT, extra_objs[i]));
	cmd[p - 1] ^= 1;
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_INTEGRITY);
	cmd[p - 1] ^= 1;
	cmd[29] ^= 1;
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_INTEGRITY);
	cmd[29] ^= 1;
	st->sk[0] ^= 1;
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_INTEGRITY);
	st->sk[0] ^= 1;
	ftpm_put_be16(cmd + 27, UINT16_MAX);
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_SIZE);
	ftpm_put_be32(cmd + 14, UINT32_MAX);
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_AUTH_FAIL);
	struct gl2_ftpm_obj *kh = ftpm_find_obj(st, kh_h);
	kh->pub_len = 255;
	assert(handle_op(mb, TPM2_CC_READ_PUBLIC, kh_h) == TPM2_RC_HANDLE);
	kh->pub_len = kh_pub_len;
	assert(!handle_op(mb, TPM2_CC_READ_PUBLIC, kh_h));

	/* StartAuthSession(POLICY) + PolicyPCR + ContextSave/Load session + Unseal PASS */
	p = 10;
	ftpm_put_be32(cmd + p, TPM2_RH_NULL); p += 4;
	ftpm_put_be32(cmd + p, TPM2_RH_NULL); p += 4;
	ftpm_put_be16(cmd + p, 16); p += 2;
	memset(cmd + p, 0x43, 16); p += 16;
	ftpm_put_be16(cmd + p, 0); p += 2;
	cmd[p++] = TPM2_SE_POLICY;
	ftpm_put_be16(cmd + p, TPM2_ALG_NULL); p += 2;
	ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_START_AUTH_SESSION);
	assert(submit_wire(mb, cmd, p) == 32);
	uint32_t pol_sh = ftpm_get_be32(mb->resp_buf + 10);
	uint32_t spares[GL2_FTPM_MAX_SESSIONS];
	uint32_t spare_cnt = 0;
	while (submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_SUCCESS) {
		assert(spare_cnt < GL2_FTPM_MAX_SESSIONS);
		spares[spare_cnt++] = ftpm_get_be32(mb->resp_buf + 10);
	}
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SESSION_MEMORY);
	for (uint32_t i = 0; i < spare_cnt; i++)
		assert(!handle_op(mb, TPM2_CC_FLUSH_CONTEXT, spares[i]));
	ftpm_put_be16(cmd + 18, UINT16_MAX);
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_SIZE);

	p = 10;
	ftpm_put_be32(cmd + p, pol_sh); p += 4;
	ftpm_put_be16(cmd + p, 0); p += 2;
	ftpm_put_be32(cmd + p, 1); p += 4;
	ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
	cmd[p++] = 3; cmd[p++] = 0x01; cmd[p++] = 0x04; cmd[p++] = 0x00;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_POLICY_PCR);
	assert(submit_wire(mb, cmd, p) == 10);
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);

	/* Verify session ContextSave/Load preserves exact handle pol_sh */
	p = 14;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_SAVE);
	ftpm_put_be32(cmd + 10, pol_sh);
	rlen = submit_wire(mb, cmd, p);
	assert(rlen == 60 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	uint32_t sctx_len = (uint32_t)(rlen - 10);
	memcpy(saved_ctx, mb->resp_buf + 10, sctx_len);
	p = 10 + sctx_len;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_LOAD);
	memcpy(cmd + 10, saved_ctx, sctx_len);
	assert(submit_wire(mb, cmd, p) == 14);
	assert(ftpm_get_be32(mb->resp_buf + 10) == pol_sh);

	/* Unseal with valid PolicyPCR session -> exact secret! */
	p = 10;
	ftpm_put_be32(cmd + p, kh_h); p += 4;
	ftpm_put_be32(cmd + p, 9); p += 4;
	ftpm_put_be32(cmd + p, pol_sh); p += 4;
	ftpm_put_be16(cmd + p, 0); p += 2;
	cmd[p++] = 1; /* continue across an extend */
	ftpm_put_be16(cmd + p, 0); p += 2;
	ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_UNSEAL);
	ftpm_put_be32(cmd + 18, trial_sh);
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_POLICY_FAIL);
	ftpm_put_be32(cmd + 18, TPM2_RS_PW);
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_POLICY_FAIL);
	ftpm_put_be32(cmd + 18, pol_sh);
	kh->secret_len = 255;
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_HANDLE);
	kh->secret_len = secret_len;
	cmd[24] = 0x21;
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_AUTH_FAIL);
	cmd[24] = 1;
	rlen = submit_wire(mb, cmd, p);
	assert(rlen == (int64_t)(10 + 4 + 2 + secret_len + 5 + 16));
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
	assert(ftpm_get_be16(mb->resp_buf + 14) == secret_len);
	assert(memcmp(mb->resp_buf + 16, secret_str, secret_len) == 0);

	/* A continued session keeps its handle but not its authorization. */
	assert(submit_tpm2(mb, cmd, p, NULL, NULL) == TPM2_RC_POLICY_FAIL);
	assert(ftpm_is_all_zero(st->sessions[pol_sh - TPM2_POLICY_BASE].digest, 32));
	assert(!policy_pcr(mb, pol_sh));
	/* The digest follows the specification's PolicyPCR update from zero. */
	{
		struct ftpm_sha256_ctx c;
		uint8_t pcrs[32], want[32], zero[32] = { 0 };
		static const uint8_t tail[] = { 0, 0, 1, 0x7f, 0, 0, 0, 1, 0, 11, 3, 1, 4, 0 };

		ftpm_sha256_init(&c);
		ftpm_sha256_update(&c, st->pcrs[0], 32);
		ftpm_sha256_update(&c, st->pcrs[10], 32);
		ftpm_sha256_final(&c, pcrs);
		ftpm_sha256_init(&c);
		ftpm_sha256_update(&c, zero, 32);
		ftpm_sha256_update(&c, tail, sizeof(tail));
		ftpm_sha256_update(&c, pcrs, 32);
		ftpm_sha256_final(&c, want);
		assert(!memcmp(st->sessions[pol_sh - TPM2_POLICY_BASE].digest, want, 32));
	}
	assert(!submit_tpm2(mb, cmd, p, NULL, NULL));
	assert(!memcmp(mb->resp_buf + 16, secret_str, secret_len));
	assert(!policy_pcr(mb, pol_sh));

	/* Sign refuses a storage primary and a sealed object. */
	{
		uint8_t sign[71] = { 0x80, 2, 0, 0, 0, 71, 0, 0, 1, 0x5d };

		ftpm_put_be32(sign + 14, 9);
		ftpm_put_be32(sign + 18, TPM2_RS_PW);
		ftpm_put_be16(sign + 27, 32);
		ftpm_put_be16(sign + 61, TPM2_ALG_NULL);
		ftpm_put_be16(sign + 63, 0x8024);
		ftpm_put_be32(sign + 65, TPM2_RH_NULL);
		ftpm_put_be32(sign + 10, srk_h);
		assert(submit_tpm2(mb, sign, sizeof(sign), NULL, NULL) == TPM2_RC_HANDLE);
		ftpm_put_be32(sign + 10, kh_h);
		assert(submit_tpm2(mb, sign, sizeof(sign), NULL, NULL) == TPM2_RC_HANDLE);
	}

	test_stale_session(st, ro, mb, pol_sh, cmd);

	/* Mutate PCR 10 -> fresh PolicyPCR + Unseal MUST FAIL with TPM2_RC_POLICY_FAIL */
	uint8_t mut[32];
	memset(mut, 0xEE, 32);
	ftpm_pcr_extend_locked(st, ro, 10, mut, GL2_FTPM_EV_RUNTIME_EXT, "pcr10-mutate");
	p = 10;
	ftpm_put_be32(cmd + p, TPM2_RH_NULL); p += 4;
	ftpm_put_be32(cmd + p, TPM2_RH_NULL); p += 4;
	ftpm_put_be16(cmd + p, 16); p += 2;
	memset(cmd + p, 0x44, 16); p += 16;
	ftpm_put_be16(cmd + p, 0); p += 2;
	cmd[p++] = TPM2_SE_POLICY;
	ftpm_put_be16(cmd + p, TPM2_ALG_NULL); p += 2;
	ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_START_AUTH_SESSION);
	assert(submit_wire(mb, cmd, p) == 32);
	uint32_t pol_sh2 = ftpm_get_be32(mb->resp_buf + 10);

	/* A real session cannot supply an arbitrary PCR digest like a trial. */
	uint8_t wrong[58] = { 0x80, 1, 0, 0, 0, 58, 0, 0, 1, 0x7f };
	ftpm_put_be32(wrong + 10, pol_sh2);
	ftpm_put_be16(wrong + 14, 32);
	memcpy(wrong + 48, (uint8_t[]){ 0, 0, 0, 1, 0, 11, 3, 1, 4, 0 }, 10);
	assert(submit_tpm2(mb, wrong, sizeof(wrong), NULL, NULL) == TPM2_RC_VALUE);
	wrong[53] = TPM2_ALG_SHA384;
	assert(submit_tpm2(mb, wrong, sizeof(wrong), NULL, NULL) == TPM2_RC_VALUE);

	p = 10;
	ftpm_put_be32(cmd + p, pol_sh2); p += 4;
	ftpm_put_be16(cmd + p, 0); p += 2;
	ftpm_put_be32(cmd + p, 1); p += 4;
	ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
	cmd[p++] = 3; cmd[p++] = 0x01; cmd[p++] = 0x04; cmd[p++] = 0x00;
	ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_POLICY_PCR);
	assert(submit_wire(mb, cmd, p) == 10);

	p = 10;
	ftpm_put_be32(cmd + p, kh_h); p += 4;
	ftpm_put_be32(cmd + p, 9); p += 4;
	ftpm_put_be32(cmd + p, pol_sh2); p += 4;
	ftpm_put_be16(cmd + p, 0); p += 2;
	cmd[p++] = 0;
	ftpm_put_be16(cmd + p, 0); p += 2;
	ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(cmd + 2, p);
	ftpm_put_be32(cmd + 6, TPM2_CC_UNSEAL);
	assert(submit_wire(mb, cmd, p) == 10);
	assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_POLICY_FAIL);
	assert(ftpm_is_all_zero(st->scratch_cmd, sizeof(st->scratch_cmd)));
	assert(ftpm_is_all_zero(st->scratch_resp, sizeof(st->scratch_resp)));
	for (unsigned i = 0; i < 64; i++)
		assert(carveout[GL2_PT_STATE_OFF + i] == 0x5c);
#undef APPEND_PW_AUTH
}

int main(int argc, char **argv)
{
	struct gl2_ftpm_state *st;
	struct gl2_ftpm_ro_view *ro;
	struct gl2_ftpm_mailbox *mb;

	init_test_env(&st, &ro, &mb);

	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0, 0, 0) ==
	       GL2_FTPM_PING_MAGIC);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_INFO, 0, 0, 0) >> 48 == 1);

	/* 2. TPM2_SelfTest */
	uint8_t cmd_selftest[11] = {
		0x80, 0x01, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x01, 0x43, 0x01,
	};
	assert(submit_tpm2(mb, cmd_selftest, sizeof(cmd_selftest), NULL, NULL) ==
	       TPM2_RC_SUCCESS);

	/* 3. TPM2_ReadPublic(0x80000000) returns exact P-256 AK matching st->ak_spki */
	uint8_t cmd_readpub[14] = {
		0x80, 0x01, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x00, 0x01, 0x73,
		0x80, 0x00, 0x00, 0x00,
	};
	uint8_t rsp[512];
	size_t rlen = 0;

	assert(submit_tpm2(mb, cmd_readpub, sizeof(cmd_readpub), rsp, &rlen) ==
	       TPM2_RC_SUCCESS);
	assert(ftpm_get_be16(rsp + 10) == 88);
	/* Verify x, y inside TPM2B_PUBLIC match SPKI bytes [27..59] and [59..91] */
	assert(memcmp(rsp + 12 + 22, st->ak_spki + 27, 32) == 0);
	assert(memcmp(rsp + 12 + 56, st->ak_spki + 59, 32) == 0);

	/* The AK is the single advertised transient handle. */
	uint8_t handles[22] = {
		0x80, 1, 0, 0, 0, 22, 0, 0, 1, 0x7a,
		0, 0, 0, 1, 0x80, 0, 0, 0, 0, 0, 0, 1,
	};
	assert(submit_tpm2(mb, handles, sizeof(handles), NULL, NULL) == TPM2_RC_SUCCESS);
	assert(ftpm_get_be32(mb->resp_buf + 15) == 1);
	assert(ftpm_get_be32(mb->resp_buf + 19) == GL2_FTPM_AK_HANDLE);
	handles[17] = 1;
	assert(submit_tpm2(mb, handles, sizeof(handles), NULL, NULL) == TPM2_RC_SUCCESS);
	assert(ftpm_get_be32(mb->resp_buf + 15) == 0);

	/* 4. Locality-0 command refusals */
	uint8_t cmd_pcr_alloc[10] = {
		0x80, 0x02, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x01, 0x2b,
	};
	assert(submit_tpm2(mb, cmd_pcr_alloc, sizeof(cmd_pcr_alloc), NULL, NULL) ==
	       TPM2_RC_COMMAND_CODE);

	uint8_t cmd_clear[10] = {
		0x80, 0x02, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x01, 0x26,
	};
	assert(submit_tpm2(mb, cmd_clear, sizeof(cmd_clear), NULL, NULL) ==
	       TPM2_RC_COMMAND_CODE);

	uint8_t cmd_flush_ak[14] = {
		0x80, 0x01, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x00, 0x01, 0x65,
		0x80, 0x00, 0x00, 0x00,
	};
	assert(submit_tpm2(mb, cmd_flush_ak, sizeof(cmd_flush_ak), NULL, NULL) ==
	       TPM2_RC_HANDLE);

	uint8_t cmd_quote_ak[14] = {
		0x80, 0x02, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x00, 0x01, 0x58,
		0x80, 0x00, 0x00, 0x00,
	};
	assert(submit_tpm2(mb, cmd_quote_ak, sizeof(cmd_quote_ak), NULL, NULL) ==
	       TPM2_RC_HANDLE);

	uint8_t cmd_hier_auth[14] = {
		0x80, 0x02, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x00, 0x01, 0x29,
		0x40, 0x00, 0x00, 0x0b,
	};
	assert(submit_tpm2(mb, cmd_hier_auth, sizeof(cmd_hier_auth), NULL, NULL) ==
	       TPM2_RC_HANDLE);

	/* 5. GL2_FTPM_OP_ATTEST_QUOTE negative checks */
	memset(mb->cmd_buf, 0, 32);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_ATTEST_QUOTE,
				 0, 0, 0) == -22);
	uint8_t nonce[32];

	for (size_t i = 0; i < 32; i++)
		nonce[i] = (uint8_t)(0x10U + i);
	memcpy(mb->cmd_buf, nonce, 32);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_ATTEST_QUOTE,
				 1, 0, 0) == -22);

	/* 6. GL2_FTPM_OP_ATTEST_QUOTE positive + full ECDSA P-256 verification */
	memcpy(mb->cmd_buf, nonce, 32);
	int64_t ar = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_ATTEST_QUOTE,
				       0, 0, 0);

	assert(ar == (int64_t)sizeof(struct gl2_ftpm_attest_reply));
	struct gl2_ftpm_attest_reply rep;

	memcpy(&rep, mb->resp_buf, sizeof(rep));
	assert(rep.magic == GL2_FTPM_ATTEST_MAGIC);
	assert(rep.version == GL2_FTPM_ATTEST_VERSION);
	assert(sizeof(rep.tpms) == 145);
	assert(sizeof(rep.sig) == 72);
	assert(sizeof(rep.ak_spki) == 91);
	assert(memcmp(rep.ak_spki, st->ak_spki, 91) == 0);

	/* The independent verifier checks the TPM name, signature and binding. */
	assert(ftpm_is_all_zero(st->scratch_resp, sizeof(rep)));
	assert(mb->resp_len == sizeof(rep));

	/* 7. Opcode 3 is reserved. Never reinterpret an old HMAC request. */
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, 3, 0x93, 0, 0) == -38);

	/* 8. Seal & Unseal + PCR change invalidation */
	const char *secret = "aurora-gl2-ftpm-secret-payload";
	size_t slen = strlen(secret);

	memcpy(mb->cmd_buf, secret, slen);
	int64_t sealed_len = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SEAL,
					       (1U << 10), slen, 0);
	assert(sealed_len == (int64_t)(sizeof(struct gl2_ftpm_sealed_hdr) + slen));
	uint8_t sealed[256];

	memcpy(sealed, mb->resp_buf, (size_t)sealed_len);
	memcpy(mb->cmd_buf, sealed, (size_t)sealed_len);
	int64_t ulen = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_UNSEAL,
					 (uint64_t)sealed_len, 0, 0);
	assert(ulen == (int64_t)slen);
	assert(memcmp(mb->resp_buf, secret, slen) == 0);

	/* Extend PCR 10 -> unseal MUST fail with -EACCES (-13) */
	uint8_t ext[32] = { 0x42 };

	ftpm_pcr_extend_locked(st, ro, 10, ext, GL2_FTPM_EV_RUNTIME_EXT, "pcr10");
	memcpy(mb->cmd_buf, sealed, (size_t)sealed_len);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_UNSEAL,
				 (uint64_t)sealed_len, 0, 0) == -13);

	/* 9. TPM_PT_TOTAL_COMMANDS (0x129) for /dev/tpmrm0 */
	{
		uint8_t cap_cmd[22] = {
			0x80, 0x01, 0, 0, 0, 22, 0, 0, 0x01, 0x7a,
			0, 0, 0, 6, 0, 0, 0x01, 0x29, 0, 0, 0, 1
		};
		memcpy(mb->cmd_buf, cap_cmd, sizeof(cap_cmd));
		int64_t clen = gl2_ftpm_dispatch((uintptr_t)carveout,
						 GL2_FTPM_OP_SUBMIT_TPM2,
						 sizeof(cap_cmd), 0, 0);
		assert(clen == 27);
		assert(ftpm_get_be32(mb->resp_buf + 6) == 0);
		assert(ftpm_get_be32(mb->resp_buf + 19) == 0x129U);
		assert(ftpm_get_be32(mb->resp_buf + 23) == 32U);
	}

	/* 10. Two-pass PCR_Extend: malformed 2nd digest MUST leave PCR 16 untouched */
	{
		uint8_t before[32];
		uint8_t bad_ext[10 + 4 + 4 + (2 + 32) + (2 + 8)];

		memcpy(before, st->pcrs[16], 32);
		memset(bad_ext, 0, sizeof(bad_ext));
		bad_ext[0] = 0x80; bad_ext[1] = 0x01;
		bad_ext[5] = sizeof(bad_ext);
		bad_ext[8] = 0x01; bad_ext[9] = 0x82; /* TPM2_CC_PCR_Extend */
		bad_ext[13] = 16;                     /* PCR 16 */
		bad_ext[17] = 2;                      /* count = 2 */
		bad_ext[18] = 0x00; bad_ext[19] = 0x0b; /* 1st: SHA-256 (valid 32B) */
		memset(bad_ext + 20, 0x77, 32);
		bad_ext[52] = 0x00; bad_ext[53] = 0x0b; /* 2nd: SHA-256 (truncated 8B!) */
		memcpy(mb->cmd_buf, bad_ext, sizeof(bad_ext));
		int64_t rlen = gl2_ftpm_dispatch((uintptr_t)carveout,
						 GL2_FTPM_OP_SUBMIT_TPM2,
						 sizeof(bad_ext), 0, 0);
		assert(rlen == 10);
		assert(ftpm_get_be32(mb->resp_buf + 6) == 0x84U); /* TPM2_RC_VALUE */
		assert(memcmp(before, st->pcrs[16], 32) == 0);
	}

	/* 11. Abort cleanup: owner-scoped lock release + scratch buffer wipe */
	{
		memset(st->scratch_cmd, 0xaa, sizeof(st->scratch_cmd));
		memset(st->scratch_resp, 0xbb, sizeof(st->scratch_resp));
		st->lock = 5;
		/* Non-owner slot MUST NOT release lock or touch scratch */
		gl2_ftpm_abort_cleanup((uintptr_t)carveout);
		assert(st->lock == 5);
		assert(st->scratch_cmd[0] == 0xaa && st->scratch_resp[0] == 0xbb);
		/* Owning slot MUST wipe both scratch buffers and release lock */
		st->lock = ftpm_cpu_token();
		gl2_ftpm_abort_cleanup((uintptr_t)carveout);
		assert(st->lock == 0);
		assert(ftpm_is_all_zero(st->scratch_cmd, sizeof(st->scratch_cmd)));
		assert(ftpm_is_all_zero(st->scratch_resp, sizeof(st->scratch_resp)));
	}

	/* 12. The longest boot log must still fit before the ptmon view. */
	static struct gl2_ftpm_ro_view full;
	full.event_count = GL2_FTPM_MAX_EVENTS;
	memset(full.log, 'X', sizeof(full.log));
	gl2_ftpm_boot_log(&full);
	assert(full.tcg_log_len == 65 + 64 * (58 + 36));

	/*
	 * 13. Pre-OS dispatch vs normal GL2 dispatch:
	 *   - gl2_ftpm_preos_dispatch() allows only PING/INFO/SUBMIT_TPM2 when
	 *     SPRR_CONFIG_EL1 == 0 and refuses everything else (or SPRR != 0).
	 *   - gl2_ftpm_dispatch() always requires GL2 (GXF_STATUS_EL1 bit 0),
	 *     even when SPRR_CONFIG_EL1 == 0.
	 */
	{
		static const uint64_t denied_ops[] = {
			3ULL, GL2_FTPM_OP_SEAL, GL2_FTPM_OP_UNSEAL,
			GL2_FTPM_OP_ATTEST_QUOTE, 7ULL, 0xFFULL,
			0x0100ULL, 0x0101ULL, 0x0105ULL, 0x011FULL,
			0x0150ULL, 0x01FFULL, 0x0200ULL, UINT64_MAX,
		};
		static const uint8_t get_random[] = {
			0x80, 0x01, 0x00, 0x00, 0x00, 0x0c,
			0x00, 0x00, 0x01, 0x7b, 0x00, 0x10,
		};

		ftpm_host_sprr_config = 0ULL;
		ftpm_host_gxf_status = 0ULL;

		/* Normal GL2 dispatch still fails closed without GL2. */
		assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0, 0, 0) == -1);
		assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_INFO, 0, 0, 0) == -1);
		assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2, 0, 0, 0) ==
		       -1);

		/* Pre-OS dispatch allows PING, INFO, and SUBMIT_TPM2. */
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0) ==
		       (int64_t)GL2_FTPM_PING_MAGIC);
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_INFO, 0) >> 48 ==
		       1);
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2, 0) ==
		       -22);
		memcpy(mb->cmd_buf, get_random, sizeof(get_random));
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
					       sizeof(get_random)) == 28);
		assert(ftpm_get_be32(mb->resp_buf + 6) == 0);

		for (size_t i = 0; i < sizeof(denied_ops) / sizeof(denied_ops[0]); i++)
			assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, denied_ops[i], 0) ==
			       -1);

		/* Bad state/ro magic returns -EIO (-5). */
		st->magic = 0;
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0) == -5);
		st->magic = GL2_FTPM_STATE_MAGIC;

		/* Once SPRR is enabled, pre-OS dispatch refuses even when GXF == 1. */
		ftpm_host_sprr_config = 1ULL;
		ftpm_host_gxf_status = 1ULL;
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0) == -1);
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_INFO, 0) == -1);
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
					       sizeof(get_random)) == -1);

		/* Normal dispatch works again when GXF == 1 (even if SPRR were 0). */
		ftpm_host_sprr_config = 0ULL;
		assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0, 0, 0) ==
		       (int64_t)GL2_FTPM_PING_MAGIC);
		ftpm_host_sprr_config = 1ULL;
	}

	/*
	 * 14. Hibernation state save/restore clears volatile sessions[] while
	 *     preserving loaded and persistent TPM objects across cold S4 resume.
	 */
	{
		uint8_t saved_ext[FTPM_HIB_EXT_LEN];
		struct gl2_ftpm_obj expect_obj0;
		struct gl2_ftpm_persist expect_p0;
		const uint8_t uuid_a[16] = {
			0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
			0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x01,
		};
		const uint8_t uuid_b[16] = {
			0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
			0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x02,
		};

		memset(st->hib_key, 0x73, sizeof(st->hib_key));
		memcpy(st->os_uuid, uuid_a, sizeof(uuid_a));
		st->objects[0].kind = FTPM_KIND_SEALED;
		st->objects[0].secret_len = 16;
		memset(st->objects[0].secret, 0x42, 16);
		st->persist[0].used = 1U;
		st->persist[0].handle = GL2_FTPM_PERSIST_BASE;
		st->persist[0].obj = st->objects[0];
		expect_obj0 = st->objects[0];
		expect_p0 = st->persist[0];

		st->sessions[0].type = FTPM_SESS_POLICY;
		st->sessions[0].bound = FTPM_POL_ACTIVE | FTPM_POL_PCR;
		st->sessions[0].pcr_gen = ro->pcr_gen;
		memset(st->sessions[0].digest, 0xAB, 32);

		assert(ftpm_hib_state_crypt(st, false));
		memcpy(saved_ext, st->scratch_resp, FTPM_HIB_EXT_LEN);

		/* Resuming under a different os_uuid MUST fail and NEVER overwrite os_uuid or state */
		memset(st->objects, 0, sizeof(st->objects));
		memset(st->persist, 0, sizeof(st->persist));
		st->objects[0].kind = FTPM_KIND_HMAC;
		st->persist[0].handle = 0x81000002U;
		memcpy(st->os_uuid, uuid_b, sizeof(uuid_b));
		memcpy(st->scratch_resp, saved_ext, FTPM_HIB_EXT_LEN);
		assert(!ftpm_hib_state_crypt(st, true));
		assert(memcmp(st->os_uuid, uuid_b, sizeof(uuid_b)) == 0);
		assert(st->objects[0].kind == FTPM_KIND_HMAC);
		assert(st->persist[0].handle == 0x81000002U);

		/* Simulate resuming boot of the same OS install with fresh empty objects/persist */
		memset(st->objects, 0, sizeof(st->objects));
		memset(st->persist, 0, sizeof(st->persist));
		memcpy(st->os_uuid, uuid_a, sizeof(uuid_a));
		ro->pcr_gen += 5U;
		memcpy(st->scratch_resp, saved_ext, FTPM_HIB_EXT_LEN);
		assert(ftpm_hib_state_crypt(st, true));
		assert(memcmp(st->os_uuid, uuid_a, sizeof(uuid_a)) == 0);

		for (size_t i = 0; i < GL2_FTPM_MAX_SESSIONS; i++) {
			assert(st->sessions[i].type == 0);
			assert(st->sessions[i].bound == 0);
		}
		assert(memcmp(&st->objects[0], &expect_obj0, sizeof(expect_obj0)) == 0);
		assert(memcmp(&st->persist[0], &expect_p0, sizeof(expect_p0)) == 0);
		memset(st->objects, 0, sizeof(st->objects));
		memset(st->persist, 0, sizeof(st->persist));
	}

#ifdef HAVE_TSS2
	test_esys();
#endif

	uint8_t sign_pub[88], signature[72];
	test_objects(st, ro, mb, sign_pub, signature);

	/* Optional JSON dump for Python cryptography independent verification */
	if (argc == 2 && strcmp(argv[1], "--json") == 0) {
		printf("{\"sign_pub\":\""); hex_print(stdout, sign_pub, 88);
		printf("\",\"signature\":\""); hex_print(stdout, signature, 72);
		printf("\",\"log\":\""); hex_print(stdout, ro->tcg_log, ro->tcg_log_len);
		printf("\",\"public\":\""); hex_print(stdout, rsp + 12, 88);
		printf("\",\"nonce\":\""); hex_print(stdout, nonce, 32);
		printf("\",\"ak_spki\":\""); hex_print(stdout, rep.ak_spki, sizeof(rep.ak_spki));
		printf("\",\"pcr_digest\":\""); hex_print(stdout, rep.tpms + 113, 32);
		printf("\",\"binding_digest\":\""); hex_print(stdout, rep.binding_digest, 32);
		printf("\",\"tpms\":\""); hex_print(stdout, rep.tpms, sizeof(rep.tpms));
		printf("\",\"sig\":\""); hex_print(stdout, rep.sig, sizeof(rep.sig));
		printf("\"}\n");
	} else {
		printf("GL2 fTPM tests passed\n");
	}
	return 0;
}
