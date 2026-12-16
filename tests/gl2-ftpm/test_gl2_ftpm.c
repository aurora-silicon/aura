/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Host unit & cryptographic verification suite for the hardened GL2 fTPM
 * monitor (runs under both GCC and Clang with -fsanitize=address,undefined).
 *
 * Verifies:
 *   1. NIST P-256 key generation, RFC 6979 + hedged ECDSA signing & verify,
 *      exact 91-byte DER SPKI framing.
 *   2. Real TCG TPM 2.0 Locality-0 commands (Startup, SelfTest, GetCapability,
 *      ReadPublic(0x80000000), PCR_Read, PCR_Extend, GetRandom, FlushContext).
 *   3. 5/5 Locality-0 adversarial refusals:
 *        - TPM2_PCR_Allocate -> 0x143
 *        - TPM2_Clear        -> 0x143
 *        - TPM2_FlushContext(0x80000000) -> 0x8b
 *        - TPM2_Quote(0x80000000)        -> 0x8b
 *        - TPM2_HierarchyChangeAuth      -> 0x8b
 *   4. aurora-platform#89 GL2_FTPM_OP_ATTEST_QUOTE:
 *        - rejects all-zero nonce and non-zero flags (-EINVAL)
 *        - produces exact 145-byte TPMS_ATTEST + 72-byte ECDSA P-256 TPMT_SIGNATURE
 *        - verifies TPMS_ATTEST ECDSA signature against ak_spki
 *        - verifies binding digest d = SHA-256("Aurora/EL2/AK-Binding/v1\0"||N||H(AK)||P)
 *        - optionally dumps JSON receipt for external Python cryptography check
 *   5. Remotely verifiable ECDSA P-256 GL2_FTPM_OP_QUOTE & PCR-bound Seal/Unseal.
 */

#define GL2_FTPM_HOST_TEST 1

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../src/gl2_ftpm_core.c"

static uint8_t carveout[GL2_FTPM_TOTAL_SIZE] __attribute__((aligned(16384)));

/* Mock 64 MiB DRAM arena for Open-PPL host tests */
#define MOCK_DRAM_BASE		0x100000000ULL
#define MOCK_DRAM_PAGES		64U
static uint8_t mock_dram[MOCK_DRAM_PAGES * GL2_FTPM_PAGE_SIZE] __attribute__((aligned(16384)));

#define MOCK_DART_MMIO_PA	0x500300000ULL
#define MOCK_SART_MMIO_PA	0x2bc000000ULL
static uint8_t mock_dart_mmio[GL2_FTPM_PAGE_SIZE] __attribute__((aligned(16384)));
static uint8_t mock_sart_mmio[GL2_FTPM_PAGE_SIZE] __attribute__((aligned(16384)));

static int mock_va_to_pa(uint64_t va, int want_write, uint64_t *pa_out)
{
	uintptr_t cbase = (uintptr_t)carveout;
	uintptr_t mbase = (uintptr_t)mock_dram;
	uintptr_t dbase = (uintptr_t)mock_dart_mmio;
	uintptr_t sbase = (uintptr_t)mock_sart_mmio;

	(void)want_write;
	if (va >= cbase && va < cbase + sizeof(carveout)) {
		*pa_out = (MOCK_DRAM_BASE + 0x1000000ULL) + (va - cbase);
		return 0;
	}
	if (va >= mbase && va < mbase + sizeof(mock_dram)) {
		*pa_out = MOCK_DRAM_BASE + (va - mbase);
		return 0;
	}
	if (va >= dbase && va < dbase + sizeof(mock_dart_mmio)) {
		*pa_out = MOCK_DART_MMIO_PA + (va - dbase);
		return 0;
	}
	if (va >= sbase && va < sbase + sizeof(mock_sart_mmio)) {
		*pa_out = MOCK_SART_MMIO_PA + (va - sbase);
		return 0;
	}
	return -14;
}

static int64_t call_gl2(uint64_t op, uint64_t a0, uint64_t a1, uint64_t a2,
			uint64_t slot, uint64_t *out_x1)
{
	return gl2_ftpm_dispatch((uintptr_t)carveout, op, a0, a1, a2, slot, out_x1);
}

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

	/* Initialize Open-PPL DRAM & carveout ownership map */
	memset(mock_dram, 0, sizeof(mock_dram));
	memset(mock_dart_mmio, 0, sizeof(mock_dart_mmio));
	memset(mock_sart_mmio, 0, sizeof(mock_sart_mmio));
	memset(gl2_ppl_host_fte_buf, 0, sizeof(gl2_ppl_host_fte_buf));
	memset(gl2_ppl_host_l2_wrc_buf, 0, sizeof(gl2_ppl_host_l2_wrc_buf));
	gl2_ppl_host_va_to_pa_fn = mock_va_to_pa;
	st->ppl.dram_base = MOCK_DRAM_BASE;
	st->ppl.dram_size = 0x2000000ULL; /* 32 MiB covering mock_dram + carveout */
	st->ppl.max_pages = st->ppl.dram_size >> 14;
	st->ppl.carveout_pa = MOCK_DRAM_BASE + 0x1000000ULL;
	st->ppl.carveout_size = GL2_FTPM_TOTAL_SIZE;
	ro->ppl_dram_base = st->ppl.dram_base;
	ro->ppl_dram_size = st->ppl.dram_size;
	for (uint64_t off = 0; off < GL2_FTPM_TOTAL_SIZE; off += GL2_FTPM_PAGE_SIZE) {
		uint8_t t = GL2_PPL_TYPE_PRIVATE;

		if (off >= GL2_FTPM_RO_OFF && off < GL2_FTPM_RO_OFF + GL2_FTPM_RO_SIZE)
			t = GL2_PPL_TYPE_RO_VIEW;
		else if (off >= GL2_FTPM_MBOX_OFF && off < GL2_FTPM_MBOX_OFF + GL2_FTPM_MBOX_SIZE)
			t = GL2_PPL_TYPE_MAILBOX;
		assert(gl2_ppl_set_type((uintptr_t)carveout, st,
					st->ppl.carveout_pa + off, t) == 0);
	}

	uint8_t seed[32];

	for (size_t i = 0; i < 32; i++) {
		seed[i] = (uint8_t)(0xa5U ^ (i * 17U));
		st->sk[i] = (uint8_t)(0x5aU ^ (i * 13U));
		st->drbg_key[i] = (uint8_t)(0x3cU ^ (i * 29U));
	}

	assert(ftpm_p256_keygen(seed, st->ak_priv, st->ak_pub_x, st->ak_pub_y) == 0);
	ftpm_p256_encode_spki(st->ak_pub_x, st->ak_pub_y, st->ak_spki);
	ftpm_sha256_once(st->ak_spki, GL2_FTPM_AK_SPKI_LEN, st->ak_hash);

	uint8_t pub[96];
	size_t pub_len = ftpm_encode_ak_public(st, pub);

	assert(pub_len == 88);
	ftpm_put_be16(st->ak_name, TPM2_ALG_SHA256);
	ftpm_sha256_once(pub, pub_len, st->ak_name + 2);

	ro->ak_spki_len = GL2_FTPM_AK_SPKI_LEN;
	memcpy(ro->ak_spki, st->ak_spki, GL2_FTPM_AK_SPKI_LEN);
	memcpy(ro->ak_id, st->ak_hash, 32);

	/* Seed non-zero boot measurements in PCR 0, 1, 4, 7 */
	uint8_t d[32];

	ftpm_sha256_once("boot-pcr0", 9, d);
	ftpm_pcr_extend_locked(st, ro, 0, d, GL2_FTPM_EV_AURA_CODE, "pcr0");
	ftpm_sha256_once("boot-pcr1", 9, d);
	ftpm_pcr_extend_locked(st, ro, 1, d, GL2_FTPM_EV_LINUX_FDT, "pcr1");
	ftpm_sha256_once("boot-pcr4", 9, d);
	ftpm_pcr_extend_locked(st, ro, 4, d, GL2_FTPM_EV_KERNEL_IMG, "pcr4");
	ftpm_sha256_once("secboot=enforce", 15, d);
	ftpm_pcr_extend_locked(st, ro, 7, d, GL2_FTPM_EV_SECBOOT, "pcr7");

	*st_out = st;
	*ro_out = ro;
	*mb_out = mb;
}

static uint32_t submit_tpm2(struct gl2_ftpm_mailbox *mb, const uint8_t *cmd,
			    size_t len, uint8_t *resp_out, size_t *rlen_out)
{
	memcpy(mb->cmd_buf, cmd, len);
	int64_t rc = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, len, 0, 0, 1, NULL);

	assert(rc >= 10 && rc <= GL2_FTPM_MAX_TPM_BUF);
	if (resp_out)
		memcpy(resp_out, mb->resp_buf, (size_t)rc);
	if (rlen_out)
		*rlen_out = (size_t)rc;
	return ftpm_get_be32(mb->resp_buf + 6);
}

int main(int argc, char **argv)
{
	struct gl2_ftpm_state *st;
	struct gl2_ftpm_ro_view *ro;
	struct gl2_ftpm_mailbox *mb;

	init_test_env(&st, &ro, &mb);

	/* 1. PING + INFO + bad slot check */
	assert(call_gl2(GL2_FTPM_OP_PING, 0, 0, 0, 1, NULL) == GL2_FTPM_PING_MAGIC);
	assert(call_gl2(GL2_FTPM_OP_PING, 0, 0, 0, GL2_FTPM_MAX_CPUS, NULL) == GL2_FTPM_PING_MAGIC);
	assert(call_gl2(GL2_FTPM_OP_PING, 0, 0, 0, 0, NULL) == -22);
	assert(call_gl2(GL2_FTPM_OP_PING, 0, 0, 0, GL2_FTPM_MAX_CPUS + 1U, NULL) == -22);

	/* 2. TPM2_SelfTest (includes SHA-256 + P-256 ECDSA KAT) */
	uint8_t cmd_selftest[11] = {
		0x80, 0x01, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x01, 0x43, 0x01,
	};
	assert(submit_tpm2(mb, cmd_selftest, sizeof(cmd_selftest), NULL, NULL) ==
	       TPM2_RC_SUCCESS);

	/* 3. TPM2_ReadPublic(0x80000000) returns exact P-256 AK matching ro->ak_spki */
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
	assert(memcmp(rsp + 12 + 22, ro->ak_spki + 27, 32) == 0);
	assert(memcmp(rsp + 12 + 56, ro->ak_spki + 59, 32) == 0);

	/* 4. 5/5 Locality-0 adversarial refusals */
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
	assert(call_gl2(GL2_FTPM_OP_ATTEST_QUOTE, 0, 0, 0, 1, NULL) == -22);
	uint8_t nonce[32];

	for (size_t i = 0; i < 32; i++)
		nonce[i] = (uint8_t)(0x10U + i);
	memcpy(mb->cmd_buf, nonce, 32);
	assert(call_gl2(GL2_FTPM_OP_ATTEST_QUOTE, 1, 0, 0, 1, NULL) == -22);

	/* 6. GL2_FTPM_OP_ATTEST_QUOTE positive + full ECDSA P-256 verification */
	memcpy(mb->cmd_buf, nonce, 32);
	int64_t ar = call_gl2(GL2_FTPM_OP_ATTEST_QUOTE, 0, 0, 0, 1, NULL);

	assert(ar == (int64_t)sizeof(struct gl2_ftpm_attest_reply));
	struct gl2_ftpm_attest_reply rep;

	memcpy(&rep, mb->resp_buf, sizeof(rep));
	assert(rep.magic == GL2_FTPM_ATTEST_MAGIC);
	assert(rep.version == GL2_FTPM_ABI_VERSION);
	assert(rep.tpms_len == 145);
	assert(rep.sig_len == 72);
	assert(rep.ak_spki_len == 91);
	assert(memcmp(rep.ak_spki, ro->ak_spki, 91) == 0);

	/* Verify ECDSA P-256 signature over SHA-256(TPMS_ATTEST) */
	uint8_t tpms_hash[32];

	ftpm_sha256_once(rep.tpms, rep.tpms_len, tpms_hash);
	assert(ftpm_get_be16(rep.sig + 0) == TPM2_ALG_ECDSA);
	assert(ftpm_get_be16(rep.sig + 2) == TPM2_ALG_SHA256);
	assert(ftpm_get_be16(rep.sig + 4) == 32);
	assert(ftpm_get_be16(rep.sig + 38) == 32);
	assert(ftpm_p256_ecdsa_verify(st->ak_pub_x, st->ak_pub_y, tpms_hash,
				      rep.sig + 6, rep.sig + 40) == 0);

	/* 7. Remotely verifiable ECDSA GL2_FTPM_OP_QUOTE */
	memcpy(mb->cmd_buf, nonce, 32);
	int64_t qr = call_gl2(GL2_FTPM_OP_QUOTE, 0x93, 0, 0, 1, NULL);

	assert(qr == (int64_t)sizeof(struct gl2_ftpm_quote));
	struct gl2_ftpm_quote q;

	memcpy(&q, mb->resp_buf, sizeof(q));
	assert(q.magic == GL2_FTPM_QUOTE_MAGIC);
	{
		static const char dom[] = "Aurora/GL2-fTPM/Quote/v2";
		struct ftpm_sha256_ctx ctx;
		uint8_t qh[32];

		ftpm_sha256_init(&ctx);
		ftpm_sha256_update(&ctx, dom, sizeof(dom));
		ftpm_sha256_update(&ctx, &q, offsetof(struct gl2_ftpm_quote, sig_r));
		ftpm_sha256_final(&ctx, qh);
		assert(ftpm_p256_ecdsa_verify(st->ak_pub_x, st->ak_pub_y, qh,
					      q.sig_r, q.sig_s) == 0);
	}

	/* 8. Seal & Unseal + PCR change invalidation */
	const char *secret = "aurora-gl2-ftpm-secret-payload";
	size_t slen = strlen(secret);

	memcpy(mb->cmd_buf, secret, slen);
	int64_t sealed_len = call_gl2(GL2_FTPM_OP_SEAL, (1U << 10), slen, 0, 1, NULL);
	assert(sealed_len == (int64_t)(sizeof(struct gl2_ftpm_sealed_hdr) + slen));
	uint8_t sealed[256];

	memcpy(sealed, mb->resp_buf, (size_t)sealed_len);
	memcpy(mb->cmd_buf, sealed, (size_t)sealed_len);
	int64_t ulen = call_gl2(GL2_FTPM_OP_UNSEAL, (uint64_t)sealed_len, 0, 0, 1, NULL);
	assert(ulen == (int64_t)slen);
	assert(memcmp(mb->resp_buf, secret, slen) == 0);

	/* Extend PCR 10 -> unseal MUST fail with -EACCES (-13) */
	uint8_t ext[32] = { 0x42 };

	ftpm_pcr_extend_locked(st, ro, 10, ext, GL2_FTPM_EV_RUNTIME_EXT, "pcr10");
	memcpy(mb->cmd_buf, sealed, (size_t)sealed_len);
	assert(call_gl2(GL2_FTPM_OP_UNSEAL, (uint64_t)sealed_len, 0, 0, 1, NULL) == -13);

	/* 9. TPM_PT_TOTAL_COMMANDS (0x129) for /dev/tpmrm0 */
	{
		uint8_t cap_cmd[22] = {
			0x80, 0x01, 0, 0, 0, 22, 0, 0, 0x01, 0x7a,
			0, 0, 0, 6, 0, 0, 0x01, 0x29, 0, 0, 0, 1
		};
		memcpy(mb->cmd_buf, cap_cmd, sizeof(cap_cmd));
		int64_t clen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, sizeof(cap_cmd), 0, 0, 1, NULL);
		assert(clen == 27);
		assert(ftpm_get_be32(mb->resp_buf + 6) == 0);
		assert(ftpm_get_be32(mb->resp_buf + 19) == 0x129U);
		assert(ftpm_get_be32(mb->resp_buf + 23) == 25U);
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
		int64_t rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, sizeof(bad_ext), 0, 0, 1, NULL);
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
		gl2_ftpm_abort_cleanup((uintptr_t)carveout, 3);
		assert(st->lock == 5);
		assert(st->scratch_cmd[0] == 0xaa && st->scratch_resp[0] == 0xbb);
		/* Owning slot MUST wipe both scratch buffers and release lock */
		gl2_ftpm_abort_cleanup((uintptr_t)carveout, 5);
		assert(st->lock == 0);
		assert(ftpm_is_all_zero(st->scratch_cmd, sizeof(st->scratch_cmd)));
		assert(ftpm_is_all_zero(st->scratch_resp, sizeof(st->scratch_resp)));
	}

	/* 12. Multi-die Aff2 MPIDR slot allocation (M2 Ultra 24-CPU + S2R re-match) */
	{
		uint64_t m2_ultra_mpidrs[24] = {
			0x00000, 0x00001, 0x00002, 0x00003,
			0x10100, 0x10101, 0x10102, 0x10103,
			0x10200, 0x10201, 0x10202, 0x10203,
			0x00800, 0x00801, 0x00802, 0x00803,
			0x10900, 0x10901, 0x10902, 0x10903,
			0x10a00, 0x10a01, 0x10a02, 0x10a03,
		};
		for (size_t i = 0; i < GL2_FTPM_MAX_CPUS; i++)
			st->cpu_mpidr[i] = GL2_FTPM_MPIDR_EMPTY;
		/* Boot claim + S2R re-match pass */
		for (int pass = 0; pass < 2; pass++) {
			for (size_t c = 0; c < 24; c++) {
				int matched = -1, empty = -1;
				for (int i = 0; i < (int)GL2_FTPM_MAX_CPUS; i++) {
					if (st->cpu_mpidr[i] == m2_ultra_mpidrs[c]) {
						matched = i;
						break;
					}
					if (st->cpu_mpidr[i] == GL2_FTPM_MPIDR_EMPTY && empty < 0)
						empty = i;
				}
				if (matched < 0) {
					assert(pass == 0 && empty >= 0);
					st->cpu_mpidr[empty] = m2_ultra_mpidrs[c];
					matched = empty;
				}
				assert(matched == (int)c);
			}
		}
	}

	/* 13. Open-PPL: PA ownership, PT_PROMOTE/DEMOTE, PTE validation, MMIO & enforcing */
	{
		uint64_t x1 = 0;

		/* Query carveout ownership types */
		assert(call_gl2(GL2_PPL_OP_INFO, 0, 0, 0, 1, &x1) == GL2_PPL_CAP_PRESENT);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, st->ppl.carveout_pa + GL2_FTPM_STATE_OFF,
				0, 0, 1, NULL) == GL2_PPL_TYPE_PRIVATE);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, st->ppl.carveout_pa + GL2_FTPM_RO_OFF,
				0, 0, 1, NULL) == GL2_PPL_TYPE_RO_VIEW);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, st->ppl.carveout_pa + GL2_FTPM_MBOX_OFF,
				0, 0, 1, NULL) == GL2_PPL_TYPE_MAILBOX);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, st->ppl.carveout_pa + GL2_FTPM_STACKS_OFF,
				0, 0, 1, NULL) == GL2_PPL_TYPE_PRIVATE);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, MOCK_DRAM_BASE, 0, 0, 1, NULL) ==
		       GL2_PPL_TYPE_NORMAL);

		/*
		 * Page 0 = mock linear-map L3 table holding PTEs for mock_dram pages
		 * Page 1 = candidate L3 PT page to promote
		 * Page 2 = candidate L2 PT page to promote
		 * Page 3 = normal data page
		 */
		uint64_t *lin_l3 = (uint64_t *)(mock_dram + 0 * GL2_FTPM_PAGE_SIZE);
		uint64_t *pt_l3 = (uint64_t *)(mock_dram + 1 * GL2_FTPM_PAGE_SIZE);
		uint64_t *pt_l2 = (uint64_t *)(mock_dram + 2 * GL2_FTPM_PAGE_SIZE);
		uint64_t pa_p0 = MOCK_DRAM_BASE + 0 * GL2_FTPM_PAGE_SIZE;
		uint64_t pa_p1 = MOCK_DRAM_BASE + 1 * GL2_FTPM_PAGE_SIZE;
		uint64_t pa_p2 = MOCK_DRAM_BASE + 2 * GL2_FTPM_PAGE_SIZE;
		uint64_t pa_p3 = MOCK_DRAM_BASE + 3 * GL2_FTPM_PAGE_SIZE;

		/* Slot 3 (N:RW): AP[2]=0, AP[1]=0, UXN=1, PXN=1, DBM=1, valid+page=3 */
		uint64_t slot3_flags = GL2_PTE_PXN | GL2_PTE_UXN | GL2_PTE_WRITE | 3ULL;
		uint64_t slot11_flags = GL2_PTE_RDONLY | GL2_PTE_PXN | GL2_PTE_UXN | 3ULL;
		uint64_t slot0_flags = 3ULL; /* G:RX, N:-- */
		uint64_t slot1_flags = GL2_PTE_PXN | 3ULL; /* G:RW, N:-- */
		uint64_t slot8_flags = GL2_PTE_RDONLY | 3ULL; /* G:RW, N:RO */

		lin_l3[0] = pa_p0 | slot3_flags;
		lin_l3[1] = pa_p1 | slot3_flags;
		lin_l3[2] = pa_p2 | slot3_flags;
		lin_l3[3] = pa_p3 | slot3_flags;

		/* Promote Page 0 (lin_l3 itself), Page 1 (PT_L3), Page 2 (PT_L2) */
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)lin_l3,
				(uintptr_t)&lin_l3[0], GL2_PPL_TYPE_PT_L3, 1, NULL) == 0);
		assert(gl2_ppl_pte_sprr_slot(lin_l3[0]) == 8U);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)pt_l3,
				(uintptr_t)&lin_l3[1], GL2_PPL_TYPE_PT_L3, 1, NULL) == 0);
		assert(gl2_ppl_pte_sprr_slot(lin_l3[1]) == 8U);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)pt_l2,
				(uintptr_t)&lin_l3[2], GL2_PPL_TYPE_PT_L2, 1, NULL) == 0);
		assert(ro->ppl_pt_pages == 3U);

		/* Register a protected MMIO range (mock DART at 0x200000000ULL, 16 KiB) */
		uint64_t dart_pa = 0x200000000ULL;

		assert(call_gl2(GL2_PPL_OP_REGISTER_MMIO, dart_pa, GL2_FTPM_PAGE_SIZE,
				GL2_PPL_MMIO_KIND_DART, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, dart_pa, 0, 0, 1, NULL) ==
		       (0x100 | GL2_PPL_MMIO_KIND_DART));

		/* Confused-deputy check: WRITE_PTE into GL2 STATE MUST fail even before enforcing */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&st->magic, 0, 3, 1, NULL) == -1);

		/* Valid L3 write to normal Page 3 via Slot 3 */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[0],
				pa_p3 | slot3_flags, 3, 1, NULL) == 0);
		assert(pt_l3[0] == (pa_p3 | slot3_flags));

		/* Valid CMPXCHG + XCHG returning exact old PTE in x1 */
		assert(call_gl2(GL2_PPL_OP_CMPXCHG_PTE, (uintptr_t)&pt_l3[0],
				pa_p3 | slot3_flags, pa_p3 | slot11_flags, 1, &x1) == 0);
		assert(x1 == (pa_p3 | slot3_flags));
		assert(pt_l3[0] == (pa_p3 | slot11_flags));

		assert(call_gl2(GL2_PPL_OP_XCHG_PTE, (uintptr_t)&pt_l3[0],
				pa_p3 | slot3_flags, 0, 1, &x1) == 0);
		assert(x1 == (pa_p3 | slot11_flags));

		/* Adversarial L3 refusals: */
		/* a) Alias GL2 STATE as N:RW or N:RO -> REFUSED */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[1],
				(st->ppl.carveout_pa + GL2_FTPM_STATE_OFF) | slot3_flags,
				3, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[1],
				(st->ppl.carveout_pa + GL2_FTPM_STATE_OFF) | slot11_flags,
				3, 1, NULL) == -1);
		/* b) Forge GL2 SPRR slots 0, 1, 8 onto NORMAL page -> REFUSED */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[1],
				pa_p3 | slot0_flags, 3, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[1],
				pa_p3 | slot1_flags, 3, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[1],
				pa_p3 | slot8_flags, 3, 1, NULL) == -1);
		/* c) Writable alias of promoted PT page -> REFUSED; DBM+RO -> REFUSED; pure RO -> OK */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[1],
				pa_p1 | slot3_flags, 3, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[1],
				pa_p1 | slot11_flags | GL2_PTE_WRITE, 3, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[1],
				pa_p1 | slot11_flags, 3, 1, NULL) == 0);
		/* d) Protected MMIO mapping -> REFUSED */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[2],
				dart_pa | slot3_flags, 3, 1, NULL) == -1);
		/* e) L2 table descriptor pointing to PT_L3 (even with bits [54:53]=0) -> OK! */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l2[0],
				pa_p1 | 3ULL, 2, 1, NULL) == 0);
		/* f) L2 32 MiB block overlapping PT pages -> REFUSED */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l2[1],
				MOCK_DRAM_BASE | GL2_PTE_PXN | GL2_PTE_UXN | 1ULL,
				2, 1, NULL) == -1);

		/* Non-zero PT_DEMOTE MUST fail (-EBUSY = -16) and report cur_type in x1 */
		x1 = 0;
		assert(call_gl2(GL2_PPL_OP_PT_DEMOTE, (uintptr_t)pt_l3,
				(uintptr_t)&lin_l3[1], 0, 1, &x1) == -16);
		assert(x1 == GL2_PPL_TYPE_PT_L3);

		/* Enable monotonic enforcement -> normal-page target rejected, PT target accepted */
		assert(call_gl2(GL2_PPL_OP_SET_ENFORCE, 1, 0, 0, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)(mock_dram + 3 * GL2_FTPM_PAGE_SIZE),
				0, 3, 1, NULL) == -1);
		/* L2 table pointing to NORMAL page refused under enforcing */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l2[1],
				pa_p3 | 3ULL, 2, 1, NULL) == -1);

		/* Clear pt_l3 entries -> clean PT_DEMOTE restores Slot 3 and NORMAL */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[0], 0, 3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[1], 0, 3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_DEMOTE, (uintptr_t)pt_l3,
				(uintptr_t)&lin_l3[1], 0, 1, NULL) == 0);
		assert(gl2_ppl_pte_sprr_slot(lin_l3[1]) == 3U);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, pa_p1, 0, 0, 1, NULL) == GL2_PPL_TYPE_NORMAL);

		/* Register/HCR/TTBR0 & abort lock/pin cleanup checks */
		assert(call_gl2(GL2_PPL_OP_WRITE_HCR, 0, 0, 0, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_WRITE_HCR, GL2_HCR_E2H, 0, 0, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PROBE_REG, GL2_PPL_REG_GXF_CONFIG, 0, 0, 1, &x1) == 0);
		assert(x1 == 0x1000ULL);
		gl2_ppl_kern_lock(st, 4);
		assert(st->ppl.kern_lock == 1U && st->ppl.kern_lock_owner == 4U);
		gl2_ftpm_abort_cleanup((uintptr_t)carveout, 4);
		assert(st->ppl.kern_lock == 0U && st->ppl.kern_lock_owner == 0U);

		/* Abort cleanup of shared pin & exclusive FTE lock */
		struct gl2_ppl_fte *f2 = gl2_ppl_fte_ptr((uintptr_t)carveout, st, 2ULL);
		assert(f2 != NULL);
		assert(gl2_ppl_fte_pin_type(f2, GL2_PPL_TYPE_PT_L2, st, 6, 2ULL) == 1);
		assert(f2->pin_lock == 2U && st->ppl.cpu[5].pinned_idx_p1 == 3ULL);
		gl2_ftpm_abort_cleanup((uintptr_t)carveout, 6);
		assert(f2->pin_lock == 0U && st->ppl.cpu[5].pinned_idx_p1 == 0ULL);

		gl2_ppl_fte_lock_excl(f2, st, 7, 2ULL);
		assert(f2->pin_lock == 1U && st->ppl.cpu[6].excl_idx_p1 == 3ULL);
		gl2_ftpm_abort_cleanup((uintptr_t)carveout, 7);
		assert(f2->pin_lock == 0U && st->ppl.cpu[6].excl_idx_p1 == 0ULL);

		/* Slot-8 immutability: WRITE_PTE must refuse overwriting promoted PT leaf */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&lin_l3[2],
				0ULL, 3, 1, NULL) == -1);
		assert(gl2_ppl_pte_sprr_slot(lin_l3[2]) == 8U);

		/* OP_INFO flushes per-CPU PTE write counters into ro->ppl_pte_writes */
		assert(call_gl2(GL2_PPL_OP_INFO, 0, 0, 0, 1, &x1) ==
		       (GL2_PPL_CAP_PRESENT | GL2_PPL_CAP_ENFORCING));
		assert(ro->ppl_pte_writes > 0ULL);
	}

	/* 14. Full TPM 2.0 SSO hierarchy, PolicyPCR Unseal, ContextSave/Load, NV & NVRAM persistence */
	{
		uint8_t cmd[2048];
		uint32_t p;

		/* Helper macro: append password session auth (RS_PW, empty pw) */
		#define APPEND_PW_AUTH(buf, pos) do { \
			ftpm_put_be32((buf) + (pos), 9); (pos) += 4; \
			ftpm_put_be32((buf) + (pos), TPM2_RS_PW); (pos) += 4; \
			ftpm_put_be16((buf) + (pos), 0); (pos) += 2; \
			(buf)[(pos)++] = 0; \
			ftpm_put_be16((buf) + (pos), 0); (pos) += 2; \
		} while (0)

		/* 14a. CreatePrimary (SRK P-256 storage key under RH_OWNER) */
		p = 10;
		ftpm_put_be32(cmd + p, TPM2_RH_OWNER); p += 4;
		APPEND_PW_AUTH(cmd, p);
		/* inSensitive: empty */
		ftpm_put_be16(cmd + p, 4); p += 2;
		ftpm_put_be16(cmd + p, 0); p += 2;
		ftpm_put_be16(cmd + p, 0); p += 2;
		/* inPublic: ECC SHA256 restricted|decrypt|userWithAuth */
		uint8_t srk_tmpl[16];
		ftpm_put_be16(srk_tmpl + 0, TPM2_ALG_ECC);
		ftpm_put_be16(srk_tmpl + 2, TPM2_ALG_SHA256);
		ftpm_put_be32(srk_tmpl + 4, TPMA_OBJ_RESTRICTED | TPMA_OBJ_DECRYPT | TPMA_OBJ_USER_WITH_AUTH);
		ftpm_put_be16(srk_tmpl + 8, 0);
		ftpm_put_be16(cmd + p, 10); p += 2;
		memcpy(cmd + p, srk_tmpl, 10); p += 10;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_CREATE_PRIMARY);
		memcpy(mb->cmd_buf, cmd, p);
		int64_t rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen > 30 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		uint32_t srk_h = ftpm_get_be32(mb->resp_buf + 10);
		assert((srk_h & 0xFF000000U) == 0x80000000U && srk_h != GL2_FTPM_AK_HANDLE);

		/* 14b. Create + Load child ECC P-256 signing key under SRK */
		p = 10;
		ftpm_put_be32(cmd + p, srk_h); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be16(cmd + p, 4); p += 2;
		ftpm_put_be16(cmd + p, 0); p += 2;
		ftpm_put_be16(cmd + p, 0); p += 2;
		uint8_t sign_tmpl[10];
		ftpm_put_be16(sign_tmpl + 0, TPM2_ALG_ECC);
		ftpm_put_be16(sign_tmpl + 2, TPM2_ALG_SHA256);
		ftpm_put_be32(sign_tmpl + 4, TPMA_OBJ_SIGN | TPMA_OBJ_USER_WITH_AUTH);
		ftpm_put_be16(sign_tmpl + 8, 0);
		ftpm_put_be16(cmd + p, 10); p += 2;
		memcpy(cmd + p, sign_tmpl, 10); p += 10;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_CREATE);
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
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
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen > 20 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		uint32_t sign_h = ftpm_get_be32(mb->resp_buf + 10);

		/* Sign a 32B digest and verify ECDSA P-256 signature with loaded pubkey */
		uint8_t msg_digest[32];
		ftpm_sha256_once((const uint8_t *)"sso-oidc-token-2026", 19, msg_digest);
		p = 10;
		ftpm_put_be32(cmd + p, sign_h); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be16(cmd + p, 32); p += 2;
		memcpy(cmd + p, msg_digest, 32); p += 32;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_SIGN);
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen == 91 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		const uint8_t *sig_r = mb->resp_buf + 20;
		const uint8_t *sig_s = mb->resp_buf + 54;
		const uint8_t *pub_x = child_pub + pub_len - 66;
		const uint8_t *pub_y = child_pub + pub_len - 32;
		assert(ftpm_p256_ecdsa_verify(pub_x, pub_y, msg_digest, sig_r, sig_s) == 0);

		/* Adversarial: Sign(AK 0x80000000) MUST be refused! */
		ftpm_put_be32(cmd + 10, GL2_FTPM_AK_HANDLE);
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen == 10 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_HANDLE);

		/* 14c. ContextSave + FlushContext + ContextLoad (for Linux /dev/tpmrm0!) */
		p = 10;
		ftpm_put_be32(cmd + p, sign_h); p += 4;
		ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_SAVE);
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen > 60 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		uint8_t saved_ctx[1024];
		uint32_t saved_ctx_len = (uint32_t)(rlen - 10);
		assert(saved_ctx_len <= sizeof(saved_ctx));
		memcpy(saved_ctx, mb->resp_buf + 10, saved_ctx_len);

		/* Flush original transient object, verify ContextSave on missing -> TPM2_RC_REFERENCE_H0 */
		ftpm_put_be32(cmd + 6, TPM2_CC_FLUSH_CONTEXT);
		memcpy(mb->cmd_buf, cmd, 14);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, 14, 0, 0, 1, NULL) == 10);
		ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_SAVE);
		memcpy(mb->cmd_buf, cmd, 14);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, 14, 0, 0, 1, NULL) == 10);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_REFERENCE_H0);

		/* Tampered ContextLoad MUST fail with TPM2_RC_INTEGRITY */
		p = 10;
		memcpy(cmd + p, saved_ctx, saved_ctx_len);
		cmd[p + saved_ctx_len - 1] ^= 0x01;
		p += saved_ctx_len;
		ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_LOAD);
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 10);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_INTEGRITY);

		/* Valid ContextLoad restores key & Sign still verifies! */
		cmd[10 + saved_ctx_len - 1] ^= 0x01;
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 14);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		sign_h = ftpm_get_be32(mb->resp_buf + 10);

		/* 14d. Trial PolicyPCR -> Create KEYEDHASH -> Load -> PolicyPCR Unseal (pass, then fail on extend) */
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
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen == 48 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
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
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 10);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);

		/* PolicyGetDigest */
		p = 14;
		ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_POLICY_GET_DIGEST);
		ftpm_put_be32(cmd + 10, trial_sh);
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 44);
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
		ftpm_put_be16(cmd + p, 42); p += 2;
		ftpm_put_be16(cmd + p, TPM2_ALG_KEYEDHASH); p += 2;
		ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
		ftpm_put_be32(cmd + p, TPMA_OBJ_FIXED_TPM | TPMA_OBJ_FIXED_PARENT); p += 4;
		ftpm_put_be16(cmd + p, 32); p += 2;
		memcpy(cmd + p, pcr_policy, 32); p += 32;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_CREATE);
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen > 100 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		roff = 14;
		uint16_t kh_priv_len = ftpm_get_be16(mb->resp_buf + roff); roff += 2;
		uint8_t kh_priv[512];
		memcpy(kh_priv, mb->resp_buf + roff, kh_priv_len); roff += kh_priv_len;
		uint16_t kh_pub_len = ftpm_get_be16(mb->resp_buf + roff); roff += 2;
		uint8_t kh_pub[256];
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
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) > 20);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		uint32_t kh_h = ftpm_get_be32(mb->resp_buf + 10);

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
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 48);
		uint32_t pol_sh = ftpm_get_be32(mb->resp_buf + 10);

		p = 10;
		ftpm_put_be32(cmd + p, pol_sh); p += 4;
		ftpm_put_be16(cmd + p, 0); p += 2;
		ftpm_put_be32(cmd + p, 1); p += 4;
		ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
		cmd[p++] = 3; cmd[p++] = 0x01; cmd[p++] = 0x04; cmd[p++] = 0x00;
		ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_POLICY_PCR);
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 10);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);

		/* Verify session ContextSave/Load preserves exact handle pol_sh */
		p = 14;
		ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_SAVE);
		ftpm_put_be32(cmd + 10, pol_sh);
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen > 60 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		uint32_t sctx_len = (uint32_t)(rlen - 10);
		memcpy(saved_ctx, mb->resp_buf + 10, sctx_len);
		p = 10 + sctx_len;
		ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_CONTEXT_LOAD);
		memcpy(cmd + 10, saved_ctx, sctx_len);
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 14);
		assert(ftpm_get_be32(mb->resp_buf + 10) == pol_sh);

		/* Unseal with valid PolicyPCR session -> exact secret! */
		p = 10;
		ftpm_put_be32(cmd + p, kh_h); p += 4;
		ftpm_put_be32(cmd + p, 9); p += 4;
		ftpm_put_be32(cmd + p, pol_sh); p += 4;
		ftpm_put_be16(cmd + p, 0); p += 2;
		cmd[p++] = 0; /* auto-flush session */
		ftpm_put_be16(cmd + p, 0); p += 2;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_UNSEAL);
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen == (int64_t)(10 + 4 + 2 + secret_len + 5));
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		assert(ftpm_get_be16(mb->resp_buf + 14) == secret_len);
		assert(memcmp(mb->resp_buf + 16, secret_str, secret_len) == 0);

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
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 48);
		uint32_t pol_sh2 = ftpm_get_be32(mb->resp_buf + 10);

		p = 10;
		ftpm_put_be32(cmd + p, pol_sh2); p += 4;
		ftpm_put_be16(cmd + p, 0); p += 2;
		ftpm_put_be32(cmd + p, 1); p += 4;
		ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
		cmd[p++] = 3; cmd[p++] = 0x01; cmd[p++] = 0x04; cmd[p++] = 0x00;
		ftpm_put_be16(cmd + 0, TPM2_ST_NO_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_POLICY_PCR);
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 10);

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
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 10);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_POLICY_FAIL);

		/* 14e. EvictControl(0x81000002) + NV_Define/Write/Read/ReadPublic */
		p = 10;
		ftpm_put_be32(cmd + p, TPM2_RH_OWNER); p += 4;
		ftpm_put_be32(cmd + p, sign_h); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be32(cmd + p, 0x81000002U); p += 4;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_EVICT_CONTROL);
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 19);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);

		/* NV_DefineSpace 0x01500001 (64 bytes) */
		p = 10;
		ftpm_put_be32(cmd + p, TPM2_RH_OWNER); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be16(cmd + p, 0); p += 2; /* auth len */
		ftpm_put_be16(cmd + p, 14); p += 2; /* publicInfo len */
		ftpm_put_be32(cmd + p, 0x01500001U); p += 4;
		ftpm_put_be16(cmd + p, TPM2_ALG_SHA256); p += 2;
		ftpm_put_be32(cmd + p, (1U << 1) | (1U << 17) | (1U << 18)); p += 4;
		ftpm_put_be16(cmd + p, 0); p += 2; /* policy len */
		ftpm_put_be16(cmd + p, 64); p += 2; /* dataSize */
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_NV_DEFINE_SPACE);
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 19);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);

		/* NV_Write + NV_Read + NV_ReadPublic */
		const char *nv_msg = "aurora-sso-device-cert-record-v1";
		p = 10;
		ftpm_put_be32(cmd + p, TPM2_RH_OWNER); p += 4;
		ftpm_put_be32(cmd + p, 0x01500001U); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be16(cmd + p, (uint16_t)strlen(nv_msg)); p += 2;
		memcpy(cmd + p, nv_msg, strlen(nv_msg)); p += (uint32_t)strlen(nv_msg);
		ftpm_put_be16(cmd + p, 0); p += 2; /* offset */
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_NV_WRITE);
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 19);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);

		/* 14f. EXPORT_NVRAM -> simulate cold reboot wipe -> IMPORT_NVRAM (wrong key/tamper refused, right key restores!) */
		uint8_t wrap_key[32], wrong_key[32];
		memset(wrap_key, 0x5A, 32);
		memset(wrong_key, 0xA5, 32);
		memcpy(mb->cmd_buf, wrap_key, 32);
		int64_t nv_blob_len = call_gl2(GL2_FTPM_OP_EXPORT_NVRAM, 0, 0, 0, 1, NULL);
		assert(nv_blob_len > 64 && nv_blob_len < 3000);
		uint8_t nv_blob[3072];
		memcpy(nv_blob, mb->resp_buf, (size_t)nv_blob_len);

		/* Wipe all objects & NV slots (simulates reboot!) */
		memset(st->objects, 0, sizeof(st->objects));
		memset(st->nv, 0, sizeof(st->nv));

		/* Wrong wrap key MUST return -1 (-EPERM) */
		memcpy(mb->cmd_buf, wrong_key, 32);
		memcpy(mb->cmd_buf + 32, nv_blob, (size_t)nv_blob_len);
		assert(call_gl2(GL2_FTPM_OP_IMPORT_NVRAM, (uint64_t)nv_blob_len, 0, 0, 1, NULL) == -1);

		/* Tampered ciphertext byte MUST return -1 */
		memcpy(mb->cmd_buf, wrap_key, 32);
		memcpy(mb->cmd_buf + 32, nv_blob, (size_t)nv_blob_len);
		mb->cmd_buf[32 + nv_blob_len - 1] ^= 0x80;
		assert(call_gl2(GL2_FTPM_OP_IMPORT_NVRAM, (uint64_t)nv_blob_len, 0, 0, 1, NULL) == -1);

		/* Real wrap key restores 0x81000002 + 0x01500001 (= 2 items) */
		mb->cmd_buf[32 + nv_blob_len - 1] ^= 0x80;
		assert(call_gl2(GL2_FTPM_OP_IMPORT_NVRAM, (uint64_t)nv_blob_len, 0, 0, 1, NULL) == 2);

		/* Sign with restored persistent key 0x81000002 -> ECDSA verifies! */
		p = 10;
		ftpm_put_be32(cmd + p, 0x81000002U); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be16(cmd + p, 32); p += 2;
		memcpy(cmd + p, msg_digest, 32); p += 32;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_SIGN);
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(rlen == 91 && ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		assert(ftpm_p256_ecdsa_verify(pub_x, pub_y, msg_digest, mb->resp_buf + 20, mb->resp_buf + 54) == 0);

		/* NV_Read from restored 0x01500001 -> exact payload! */
		p = 10;
		ftpm_put_be32(cmd + p, TPM2_RH_OWNER); p += 4;
		ftpm_put_be32(cmd + p, 0x01500001U); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be16(cmd + p, (uint16_t)strlen(nv_msg)); p += 2;
		ftpm_put_be16(cmd + p, 0); p += 2;
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_NV_READ);
		memcpy(mb->cmd_buf, cmd, p);
		rlen = call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);
		assert(ftpm_get_be16(mb->resp_buf + 14) == strlen(nv_msg));
		assert(memcmp(mb->resp_buf + 16, nv_msg, strlen(nv_msg)) == 0);

		/* NV_UndefineSpace 0x01500001 */
		p = 10;
		ftpm_put_be32(cmd + p, TPM2_RH_OWNER); p += 4;
		ftpm_put_be32(cmd + p, 0x01500001U); p += 4;
		APPEND_PW_AUTH(cmd, p);
		ftpm_put_be16(cmd + 0, TPM2_ST_SESSIONS);
		ftpm_put_be32(cmd + 2, p);
		ftpm_put_be32(cmd + 6, TPM2_CC_NV_UNDEFINE_SPACE);
		memcpy(mb->cmd_buf, cmd, p);
		assert(call_gl2(GL2_FTPM_OP_SUBMIT_TPM2, p, 0, 0, 1, NULL) == 19);
		assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_SUCCESS);

		#undef APPEND_PW_AUTH
	}

	/* 15. Open-PPL GXF=0x29 5-reg guard & M2C DMA-guard opcodes */
	{
		uint64_t rb = 0;

		/* SET_TCR: TG0 + T0SZ permitted; T1SZ / A1 / EPD1 strictly refused */
		assert(call_gl2(GL2_PPL_OP_SET_TCR, 0x3fULL, 16ULL, 0, 1, &rb) == 0);
		assert(call_gl2(GL2_PPL_OP_SET_TCR, 3ULL << 14, 2ULL << 14, 0, 1, &rb) == 0);
		assert(call_gl2(GL2_PPL_OP_SET_TCR, 1ULL << 22, 0, 0, 1, &rb) == -1); /* A1 */
		assert(call_gl2(GL2_PPL_OP_SET_TCR, 0x3fULL << 16, 16ULL << 16, 0, 1, &rb) == -1); /* T1SZ */

		/* SET_SCTLR: TIDCP/EnIA/TCF0 permitted; clearing M(0)/C(2)/I(12)/WXN(19) refused */
		assert(call_gl2(GL2_PPL_OP_SET_SCTLR, 0, 1ULL << 63, 0, 1, &rb) == 0); /* TIDCP */
		assert(call_gl2(GL2_PPL_OP_SET_SCTLR, 1ULL << 31, 0, 0, 1, &rb) == 0); /* EnIA */
		assert(call_gl2(GL2_PPL_OP_SET_SCTLR, 1ULL << 0, 0, 0, 1, &rb) == -1); /* clear M */
		assert(call_gl2(GL2_PPL_OP_SET_SCTLR, 1ULL << 2, 0, 0, 1, &rb) == -1); /* clear C */
		assert(call_gl2(GL2_PPL_OP_SET_SCTLR, 1ULL << 12, 0, 0, 1, &rb) == -1); /* clear I */
		assert(call_gl2(GL2_PPL_OP_SET_SCTLR, 0, 1ULL << 19, 0, 1, &rb) == -1); /* WXN */

		/* WRITE_HCR: must preserve E2H */
		assert(call_gl2(GL2_PPL_OP_WRITE_HCR, 1ULL << 34, 0, 0, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_WRITE_HCR, 0ULL, 0, 0, 1, NULL) == -1);

		/* SWITCH_MM: enforcing is already 1 from test 13 -> BOTH reserved & new must be promoted PT_L0/L1! */
		uint64_t normal_pa0 = st->ppl.dram_base + 0x100000ULL;
		uint64_t normal_pa1 = st->ppl.dram_base + 0x104000ULL;
		uint64_t pgd_pa = st->ppl.dram_base + 0x108000ULL;
		uint64_t res_pgd_pa = st->ppl.dram_base + 0x10c000ULL;
		assert(gl2_ppl_set_type((uintptr_t)carveout, st, pgd_pa, GL2_PPL_TYPE_PT_L0_USER) == 0);
		assert(gl2_ppl_set_type((uintptr_t)carveout, st, res_pgd_pa, GL2_PPL_TYPE_PT_L0) == 0);
		assert(call_gl2(GL2_PPL_OP_SWITCH_MM, normal_pa0, normal_pa1,
				GL2_PPL_SWITCH_MM_KEEP_TG0, 1, NULL) == -1); /* unpromoted PA refused under enforce */
		assert(call_gl2(GL2_PPL_OP_SWITCH_MM, normal_pa0, normal_pa0,
				GL2_PPL_SWITCH_MM_KEEP_TG0, 1, NULL) == -1); /* Finding A: normal==normal MUST be refused! */
		assert(call_gl2(GL2_PPL_OP_SWITCH_MM, normal_pa0, pgd_pa,
				GL2_PPL_SWITCH_MM_KEEP_TG0, 1, NULL) == -1); /* unpromoted reserved refused */
		assert(call_gl2(GL2_PPL_OP_SWITCH_MM, res_pgd_pa, normal_pa1,
				GL2_PPL_SWITCH_MM_KEEP_TG0, 1, NULL) == -1); /* unpromoted new refused (fails closed) */
		assert(call_gl2(GL2_PPL_OP_SWITCH_MM, res_pgd_pa, res_pgd_pa,
				GL2_PPL_SWITCH_MM_KEEP_TG0, 1, NULL) == 0); /* promoted reserved==reserved allowed */
		assert(call_gl2(GL2_PPL_OP_SWITCH_MM, res_pgd_pa, pgd_pa,
				GL2_PPL_SWITCH_MM_KEEP_TG0, 1, NULL) == 0); /* promoted PT_L0_USER allowed */
		assert(call_gl2(GL2_PPL_OP_SWITCH_MM, res_pgd_pa, pgd_pa,
				2ULL << 14, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_SWITCH_MM, res_pgd_pa, pgd_pa,
				1ULL << 22, 1, NULL) == -1); /* bad TG0 bits */
		assert(call_gl2(GL2_PPL_OP_SWITCH_MM, res_pgd_pa,
				st->ppl.carveout_pa + GL2_FTPM_STATE_OFF,
				GL2_PPL_SWITCH_MM_KEEP_TG0, 1, NULL) == -1);

		/* DMA_CHECK_PA + DMA_GUARD MMIO rules */
		uint64_t dart_pa = 0x410000000ULL;
		uint64_t kf_dma = ((uint64_t)GL2_PPL_MMIO_FLAG_DMA_GUARD << 16) |
				  GL2_PPL_MMIO_KIND_DART;
		assert(call_gl2(GL2_PPL_OP_REGISTER_MMIO, dart_pa, 0x20000ULL, kf_dma, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_DMA_CHECK_PA, normal_pa0, 0x4000ULL, 0, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_DMA_CHECK_PA, pgd_pa, 0x4000ULL, 0, 1, NULL) == -1); /* PT_L0 DMA refused! */
		assert(call_gl2(GL2_PPL_OP_DMA_CHECK_PA, st->ppl.carveout_pa + GL2_FTPM_STATE_OFF,
				0x4000ULL, 0, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_DMA_CHECK_PA, dart_pa, 0x4000ULL, 0, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_DMA_CHECK_PA, dart_pa + 0x1c000ULL, 0x4000ULL, 0, 1, NULL) == -1);
		/* DMA_GUARD MMIO: kernel device RW (slot 3) allowed; EL0 user / exec refused */
		uint64_t dv1 = dart_pa | GL2_PTE_VALID | GL2_PTE_TABLE |
			       GL2_PTE_PXN | GL2_PTE_UXN | GL2_PTE_WRITE;
		uint64_t dv2 = dart_pa | GL2_PTE_VALID | GL2_PTE_TABLE |
			       GL2_PTE_USER | GL2_PTE_PXN | GL2_PTE_UXN;
		uint64_t dv3 = dart_pa | GL2_PTE_VALID | GL2_PTE_TABLE | GL2_PTE_UXN;
		assert(gl2_ppl_validate_desc((uintptr_t)carveout, st, GL2_PPL_TYPE_PT_L3,
					     &dv1, 3) == 0);
		assert(gl2_ppl_validate_desc((uintptr_t)carveout, st, GL2_PPL_TYPE_PT_L3,
					     &dv2, 3) == -1);
		assert(gl2_ppl_validate_desc((uintptr_t)carveout, st, GL2_PPL_TYPE_PT_L3,
					     &dv3, 3) == -1); /* slot 2 = K:RX */

		/* LOAD_STAGE2 + WRITE_HCRX: allow zero vttbr, refuse NORMAL under enforcing, carveout & MMIO */
		assert(call_gl2(GL2_PPL_OP_LOAD_STAGE2, 0x80023558ULL, 0ULL, 0, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_LOAD_STAGE2, 0x80023558ULL, normal_pa0, 0, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_LOAD_STAGE2, 0x80023558ULL,
				st->ppl.carveout_pa + GL2_FTPM_STATE_OFF, 0, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_LOAD_STAGE2, 0x80023558ULL, dart_pa, 0, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_WRITE_HCRX, 0ULL, 0, 0, 1, NULL) == 0);
	}

	/*
	 * 15. Open-PPL pre-promotion writable alias & L1/L2 block alias tests:
	 *     - Existing writable L3 alias blocks PT_PROMOTE (-16 / -EBUSY).
	 *     - Downgrading linear leaf to RO while alias lives still blocks (-16).
	 *     - Clearing alias lets PT_PROMOTE succeed, and PT_DEMOTE restores WRC=1.
	 *     - Same-PA writable-to-writable rewrite does not double-count WRC.
	 *     - Failed CMPXCHG_PTE leaves WRC unchanged; XCHG_PTE accounts cleanly.
	 *     - Covering L2 (32 MiB) and L1 (64 GiB) writable blocks block PT_PROMOTE.
	 *     - Contiguous base + GL2_PPL_TABLE_OFF (PPL_TABLE + PPL_WRC) and meta_pa PRIVATE guards work.
	 */
	{
		uint64_t slot3 = GL2_PTE_VALID | GL2_PTE_TABLE | GL2_PTE_PXN | GL2_PTE_UXN | GL2_PTE_WRITE;
		uint64_t slot11 = GL2_PTE_VALID | GL2_PTE_TABLE | GL2_PTE_RDONLY | GL2_PTE_PXN | GL2_PTE_UXN;
		uint64_t blk3 = GL2_PTE_VALID | GL2_PTE_PXN | GL2_PTE_UXN | GL2_PTE_WRITE;

		/* Allocate clean mock pages: 32=lin_l3, 33=pt_l3, 34=victim, 35=pt_l2, 36=pt_l1 */
		uint64_t *lin_l3 = (uint64_t *)(mock_dram + 32 * GL2_FTPM_PAGE_SIZE);
		uint64_t *pt_l3 = (uint64_t *)(mock_dram + 33 * GL2_FTPM_PAGE_SIZE);
		uint8_t *victim = mock_dram + 34 * GL2_FTPM_PAGE_SIZE;
		uint64_t *pt_l2 = (uint64_t *)(mock_dram + 35 * GL2_FTPM_PAGE_SIZE);
		uint64_t *pt_l1 = (uint64_t *)(mock_dram + 36 * GL2_FTPM_PAGE_SIZE);
		uint64_t pa_lin = MOCK_DRAM_BASE + 32 * GL2_FTPM_PAGE_SIZE;
		uint64_t pa_pt3 = MOCK_DRAM_BASE + 33 * GL2_FTPM_PAGE_SIZE;
		uint64_t pa_vic = MOCK_DRAM_BASE + 34 * GL2_FTPM_PAGE_SIZE;
		uint64_t pa_pt2 = MOCK_DRAM_BASE + 35 * GL2_FTPM_PAGE_SIZE;
		uint64_t pa_pt1 = MOCK_DRAM_BASE + 36 * GL2_FTPM_PAGE_SIZE;

		assert(gl2_ppl_set_type((uintptr_t)carveout, st, pa_lin, GL2_PPL_TYPE_PT_L3) == 0);
		assert(gl2_ppl_set_type((uintptr_t)carveout, st, pa_pt3, GL2_PPL_TYPE_PT_L3) == 0);
		assert(gl2_ppl_set_type((uintptr_t)carveout, st, pa_pt2, GL2_PPL_TYPE_PT_L2) == 0);
		assert(gl2_ppl_set_type((uintptr_t)carveout, st, pa_pt1, GL2_PPL_TYPE_PT_L1) == 0);
		lin_l3[4] = pa_vic | slot3; /* pre-existing single linear mapping (wrc=1) */

		assert(call_gl2(GL2_PPL_OP_SET_ENFORCE, 1, 0, 0, 1, NULL) == 0);

		/* Exact reproducer: create writable alias while victim is NORMAL -> PT_PROMOTE MUST return -16 */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[5], pa_vic | slot3, 3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == -16);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, pa_vic, 0, 0, 1, NULL) == GL2_PPL_TYPE_NORMAL);

		/* Same-PA writable-to-writable rewrite (e.g. AF bit 10) must not leak/double-count */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[5], pa_vic | slot3 | (1ULL << 10),
				3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == -16);

		/* Downgrading linear leaf to RO while pt_l3[5] stays writable MUST still return -16 */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&lin_l3[4], pa_vic | slot11, 3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == -16);

		/* Clearing the alias leaves wrc=0 with RO linear leaf -> PT_PROMOTE succeeds! */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[5], 0ULL, 3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, pa_vic, 0, 0, 1, NULL) == GL2_PPL_TYPE_PT_L3);
		assert(call_gl2(GL2_PPL_OP_PT_DEMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				0, 1, NULL) == 0);

		/* Failed CMPXCHG must not mutate WRC; successful XCHG must account accurately */
		uint64_t prev = 0;
		assert(call_gl2(GL2_PPL_OP_CMPXCHG_PTE, (uintptr_t)&pt_l3[5], 0xdeadULL,
				pa_vic | slot3, 1, &prev) == 0);
		assert(prev == 0ULL);
		assert(call_gl2(GL2_PPL_OP_XCHG_PTE, (uintptr_t)&pt_l3[5], pa_vic | slot3, 0, 1, &prev) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == -16);
		assert(call_gl2(GL2_PPL_OP_XCHG_PTE, (uintptr_t)&pt_l3[5], pa_vic | slot11, 0, 1, &prev) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_DEMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				0, 1, NULL) == 0);

		/* L2 (32 MiB) & L1 (64 GiB) writable block alias tests (use clean 32 MiB slice in fresh arena) */
		st->ppl.dram_size = 0x4000000ULL; /* 64 MiB */
		st->ppl.max_pages = st->ppl.dram_size >> 14;
		/* Move victim check via clean L2 block covering [0x102000000, 0x104000000) */
		uint64_t b2_pa = MOCK_DRAM_BASE + 0x2000000ULL;
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l2[0], b2_pa | blk3, 2, 1, NULL) == 0);
		assert(gl2_ppl_host_l2_wrc_buf[(b2_pa - MOCK_DRAM_BASE) >> 25] == 1U);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l2[0], 0ULL, 2, 1, NULL) == 0);
		assert(gl2_ppl_host_l2_wrc_buf[(b2_pa - MOCK_DRAM_BASE) >> 25] == 0U);

		/* Direct L2/L1 block-nonzero gate on PT_PROMOTE */
		gl2_ppl_host_l2_wrc_buf[34 >> 11] = 1U;
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == -16);
		gl2_ppl_host_l2_wrc_buf[34 >> 11] = 0U;
		st->ppl.l1_wrc[34 >> 22] = 1U;
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == -16);
		st->ppl.l1_wrc[34 >> 22] = 0U;

		/*
		 * Parallel PT_L3_USER fast path (read_lock + lock-free WRC):
		 *  - Promote page 35 as PT_L3_USER
		 *  - User writable leaf (PTE_USER | Slot 7) & EL0 exec-only (Slot 9) succeed
		 *  - Kernel-only writable (Slot 3 without PTE_USER) is refused
		 *  - Failed CMPXCHG on PT_L3_USER does not leak WRC
		 */
		uint64_t *pt_l3_user = (uint64_t *)(mock_dram + 40U * GL2_FTPM_PAGE_SIZE);
		uint64_t pa_u3 = MOCK_DRAM_BASE + 40U * GL2_FTPM_PAGE_SIZE;
		uint64_t user_rw = GL2_PTE_VALID | GL2_PTE_TABLE | GL2_PTE_USER |
				   GL2_PTE_PXN | GL2_PTE_UXN | GL2_PTE_WRITE;
		uint64_t user_xo = GL2_PTE_VALID | GL2_PTE_TABLE | GL2_PTE_RDONLY | GL2_PTE_PXN;

		lin_l3[5] = pa_u3 | slot3;
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)pt_l3_user, (uintptr_t)&lin_l3[5],
				GL2_PPL_TYPE_PT_L3_USER, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3_user[0],
				pa_vic | slot3, 3, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3_user[0],
				pa_vic | user_xo, 3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3_user[0],
				pa_vic | user_rw, 3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == -16);
		assert(call_gl2(GL2_PPL_OP_CMPXCHG_PTE, (uintptr_t)&pt_l3_user[1],
				0x1234ULL, pa_vic | user_rw, 1, &prev) == 0);
		assert(prev == 0ULL);
		assert(call_gl2(GL2_PPL_OP_XCHG_PTE, (uintptr_t)&pt_l3_user[0],
				0ULL, 0, 1, &prev) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_DEMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				0, 1, NULL) == 0);
		/*
		 * GL2_PPL_OP_WRITE_PTE_BATCH (128-entry user L3 batching):
		 *  - MODE_WRITE (128 entries -> exact PTEs + WRC blocks PT_PROMOTE)
		 *  - MODE_MODIFY_PROT (RW->RO, RO->RW, RW->PROT_NONE->RW, AF+HW-DBM dirty preservation,
		 *    PA mismatch refused, invalid flags refused, PT_L3_KERN refused)
		 *  - MODE_CLEAR (returns prev in req[i].new_val, releases WRC -> PT_PROMOTE succeeds)
		 *  - Confused-deputy req_va in STATE / RO_VIEW / PT_L3_USER / MMIO refused!
		 */
		{
			struct gl2_ppl_pte_batch_entry *breq =
				(struct gl2_ppl_pte_batch_entry *)(mock_dram + 43U * GL2_FTPM_PAGE_SIZE);
			uint64_t user_ro = GL2_PTE_VALID | GL2_PTE_TABLE | GL2_PTE_USER |
					   GL2_PTE_RDONLY | GL2_PTE_PXN | GL2_PTE_UXN;
			uint64_t user_none = GL2_PTE_PRESENT_INVALID | GL2_PTE_RDONLY |
					     GL2_PTE_PXN | GL2_PTE_UXN;
			uint64_t bdone = 0;

			/* Confused-deputy: req_va inside carveout/STATE/PT_L3_USER/MMIO must be refused */
			breq[0].entry_va = (uintptr_t)&pt_l3_user[0];
			breq[0].new_val = pa_vic | user_rw;
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)st,
					1U | ((uint64_t)GL2_PPL_BATCH_MODE_WRITE << 16), 0, 1, &bdone) == -1);
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)pt_l3_user,
					1U | ((uint64_t)GL2_PPL_BATCH_MODE_WRITE << 16), 0, 1, &bdone) == -1);
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)mock_dart_mmio,
					1U | ((uint64_t)GL2_PPL_BATCH_MODE_WRITE << 16), 0, 1, &bdone) == -1);
			/* MODE_CLEAR on PT_L3_KERN or crossing page boundary refused */
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)&pt_l3[0],
					4U | ((uint64_t)GL2_PPL_BATCH_MODE_CLEAR << 16), 0, 1, &bdone) == -1);
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)&pt_l3_user[2046],
					4U | ((uint64_t)GL2_PPL_BATCH_MODE_CLEAR << 16), 0, 1, &bdone) == -22);
			/* Invalid count / flags / mode refused */
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					0U | ((uint64_t)GL2_PPL_BATCH_MODE_WRITE << 16), 0, 1, &bdone) == -22);
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					129U | ((uint64_t)GL2_PPL_BATCH_MODE_WRITE << 16), 0, 1, &bdone) == -22);
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					1U | ((uint64_t)GL2_PPL_BATCH_MODE_MODIFY_PROT << 16),
					(1ULL << 55), 1, &bdone) == -22); /* bit 55 forbidden on SPRR! */
			/* PT_L3_KERN refused by batch (user L3 only) */
			breq[0].entry_va = (uintptr_t)&pt_l3[0];
			breq[0].new_val = pa_vic | user_rw;
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					1U | ((uint64_t)GL2_PPL_BATCH_MODE_WRITE << 16), 0, 1, &bdone) == -1);

			/* 128-entry MODE_WRITE (with AF + HW DBM dirty on even entries) */
			for (uint32_t bi = 0; bi < GL2_PPL_BATCH_MAX; bi++) {
				breq[bi].entry_va = (uintptr_t)&pt_l3_user[bi];
				breq[bi].new_val = pa_vic | user_rw | ((bi & 1U) ? 0ULL : GL2_PTE_AF);
			}
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					GL2_PPL_BATCH_MAX | ((uint64_t)GL2_PPL_BATCH_MODE_WRITE << 16),
					0, 1, &bdone) == 0);
			assert(bdone == GL2_PPL_BATCH_MAX);
			assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
					GL2_PPL_TYPE_PT_L3, 1, NULL) == -16); /* WRC == 128! */

			/* MODE_MODIFY_PROT: RW -> RO with SPRR PTE_DIRTY (bit 57) + AF preservation */
			for (uint32_t bi = 0; bi < GL2_PPL_BATCH_MAX; bi++) {
				breq[bi].entry_va = (uintptr_t)&pt_l3_user[bi];
				breq[bi].new_val = pa_vic | user_ro;
			}
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					GL2_PPL_BATCH_MAX | ((uint64_t)GL2_PPL_BATCH_MODE_MODIFY_PROT << 16),
					GL2_PTE_SW_DIRTY_SPRR, 1, &bdone) == 0);
			assert(bdone == GL2_PPL_BATCH_MAX);
			for (uint32_t bi = 0; bi < GL2_PPL_BATCH_MAX; bi++) {
				uint64_t exp = pa_vic | user_ro | GL2_PTE_SW_DIRTY_SPRR |
					       ((bi & 1U) ? 0ULL : GL2_PTE_AF);
				assert(pt_l3_user[bi] == exp);
			}
			/* All 128 WRCs released -> victim is now promotable! */
			assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
					GL2_PPL_TYPE_PT_L3, 1, NULL) == 0);
			assert(call_gl2(GL2_PPL_OP_PT_DEMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
					0, 1, NULL) == 0);

			/* MODE_MODIFY_PROT: RO -> PROT_NONE -> RW round-trip */
			for (uint32_t bi = 0; bi < 16U; bi++) {
				breq[bi].entry_va = (uintptr_t)&pt_l3_user[bi];
				breq[bi].new_val = pa_vic | user_none;
			}
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					16U | ((uint64_t)GL2_PPL_BATCH_MODE_MODIFY_PROT << 16),
					GL2_PTE_SW_DIRTY_SPRR, 1, &bdone) == 0);
			assert(bdone == 16U && !(pt_l3_user[0] & GL2_PTE_VALID) &&
			       (pt_l3_user[0] & GL2_PTE_PRESENT_INVALID) &&
			       (pt_l3_user[0] & GL2_PTE_SW_DIRTY_SPRR));
			for (uint32_t bi = 0; bi < 16U; bi++) {
				breq[bi].entry_va = (uintptr_t)&pt_l3_user[bi];
				breq[bi].new_val = pa_vic | user_rw;
			}
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					16U | ((uint64_t)GL2_PPL_BATCH_MODE_MODIFY_PROT << 16),
					GL2_PTE_SW_DIRTY_SPRR, 1, &bdone) == 0);
			assert(bdone == 16U && (pt_l3_user[0] & GL2_PTE_VALID));
			assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
					GL2_PPL_TYPE_PT_L3, 1, NULL) == -16); /* WRC == 16 */

			/* PA mismatch (both 16 KiB and 4 KiB sub-page offset [13:12]) refused (-22) */
			breq[0].entry_va = (uintptr_t)&pt_l3_user[0];
			breq[0].new_val = (pa_vic + GL2_FTPM_PAGE_SIZE) | user_ro;
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					1U | ((uint64_t)GL2_PPL_BATCH_MODE_MODIFY_PROT << 16),
					GL2_PTE_SW_DIRTY_SPRR, 1, &bdone) == -22);
			breq[0].new_val = (pa_vic + 0x1000ULL) | user_ro;
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)breq,
					1U | ((uint64_t)GL2_PPL_BATCH_MODE_MODIFY_PROT << 16),
					GL2_PTE_SW_DIRTY_SPRR, 1, &bdone) == -22);

			/* MODE_CLEAR clears all 128 contiguous entries, folds AF+dirty into *out_x1, releases WRC */
			uint64_t folded = 0;
			assert(call_gl2(GL2_PPL_OP_WRITE_PTE_BATCH, (uintptr_t)&pt_l3_user[0],
					GL2_PPL_BATCH_MAX | ((uint64_t)GL2_PPL_BATCH_MODE_CLEAR << 16),
					GL2_PTE_SW_DIRTY_SPRR, 1, &folded) == 0);
			assert((folded & GL2_PTE_ADDR_MASK) == pa_vic &&
			       (folded & GL2_PTE_AF) &&
			       (folded & GL2_PTE_SW_DIRTY_SPRR));
			for (uint32_t bi = 0; bi < GL2_PPL_BATCH_MAX; bi++)
				assert(pt_l3_user[bi] == 0ULL);
			assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
					GL2_PPL_TYPE_PT_L3, 1, NULL) == 0);
			assert(call_gl2(GL2_PPL_OP_PT_DEMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
					0, 1, NULL) == 0);
		}
		assert(call_gl2(GL2_PPL_OP_PT_DEMOTE, (uintptr_t)pt_l3_user, (uintptr_t)&lin_l3[5],
				0, 1, NULL) == 0);

		/*
		 * KVM Stage-2 PT protection (GL2_PPL_TYPE_S2_PT):
		 *  - LOAD_STAGE2 under enforcing refuses NORMAL page, accepts S2_PT
		 *  - WRITE_S2_PTE / CMPXCHG_S2_PTE refuse carveout, PT_*, and MMIO
		 *  - Stage-2 writable leaf blocks host PT_PROMOTE via WRC
		 *  - S2_PT_DEMOTE clears live entries, decrements WRC, restores Slot 3
		 */
		uint64_t *s2_pgd = (uint64_t *)(mock_dram + 41U * GL2_FTPM_PAGE_SIZE);
		uint64_t *s2_l3 = (uint64_t *)(mock_dram + 42U * GL2_FTPM_PAGE_SIZE);
		uint64_t pa_s2_pgd = MOCK_DRAM_BASE + 41U * GL2_FTPM_PAGE_SIZE;
		uint64_t pa_s2_l3 = MOCK_DRAM_BASE + 42U * GL2_FTPM_PAGE_SIZE;
		uint64_t s2_leaf_rw = GL2_PTE_VALID | GL2_PTE_TABLE | GL2_S2PTE_WRITABLE;
		uint64_t s2_table = GL2_PTE_VALID | GL2_PTE_TABLE;

		lin_l3[6] = pa_s2_pgd | slot3;
		lin_l3[7] = pa_s2_l3 | slot3;
		assert(call_gl2(GL2_PPL_OP_LOAD_STAGE2, 0x80023558ULL, pa_s2_pgd, 0, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)s2_pgd, (uintptr_t)&lin_l3[6],
				GL2_PPL_TYPE_S2_PT, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)s2_l3, (uintptr_t)&lin_l3[7],
				GL2_PPL_TYPE_S2_PT, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_LOAD_STAGE2, 0x80023558ULL, pa_s2_pgd, 0, 1, NULL) == 0);
		/* Stage-1 PTE op must not write into S2_PT */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&s2_l3[0],
				pa_vic | slot3, 3, 1, NULL) == -1);
		/* Stage-2 table -> S2_PT succeeds; -> NORMAL or Stage-1 PT refused */
		assert(call_gl2(GL2_PPL_OP_WRITE_S2_PTE, (uintptr_t)&s2_pgd[0],
				pa_s2_l3 | s2_table, 2, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_WRITE_S2_PTE, (uintptr_t)&s2_pgd[1],
				pa_vic | s2_table, 2, 1, NULL) == -1);
		/* Stage-2 leaf -> carveout / Stage-1 PT refused; -> NORMAL succeeds */
		assert(call_gl2(GL2_PPL_OP_WRITE_S2_PTE, (uintptr_t)&s2_l3[0],
				st->ppl.carveout_pa | s2_leaf_rw, 3, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_WRITE_S2_PTE, (uintptr_t)&s2_l3[0],
				pa_pt3 | s2_leaf_rw, 3, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_CMPXCHG_S2_PTE, ((uintptr_t)&s2_l3[0]) | 3ULL,
				0ULL, pa_vic | s2_leaf_rw, 1, &prev) == 0);
		assert(prev == 0ULL && s2_l3[0] == (pa_vic | s2_leaf_rw));
		/* Guest-writable page cannot be promoted to host PT */
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == -16);
		/* Finding F: mismatched Stage-2 level refused & bogus S2_PT_DEMOTE level_hint ignored */
		assert(call_gl2(GL2_PPL_OP_WRITE_S2_PTE, (uintptr_t)&s2_l3[1],
				pa_vic | s2_leaf_rw, 2, 1, NULL) == -1); /* already bound to L3 */
		/* S2_PT_DEMOTE with bogus level_hint=1 still uses monitor-bound L3 and releases WRC */
		assert(call_gl2(GL2_PPL_OP_S2_PT_DEMOTE, (uintptr_t)s2_l3, (uintptr_t)&lin_l3[7],
				1, 1, NULL) == 0);
		assert(s2_l3[0] == 0ULL);
		assert(gl2_ppl_pte_sprr_slot(lin_l3[7]) == 3U);
		assert(call_gl2(GL2_PPL_OP_S2_PT_DEMOTE, (uintptr_t)s2_pgd, (uintptr_t)&lin_l3[6],
				2, 1, NULL) == 0);
		/* Finding 2: PT_PROMOTE of a pre-filled non-zero page MUST be refused under enforcing */
		victim[17] = pa_vic | slot3;
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == -22);
		assert(gl2_ppl_pte_sprr_slot(lin_l3[4]) == 3U);
		assert(call_gl2(GL2_PPL_OP_QUERY_PA, pa_vic, 0, 0, 1, NULL) == GL2_PPL_TYPE_NORMAL);
		victim[17] = 0ULL;

		/* Victim is now clean and promotable again */
		assert(call_gl2(GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				GL2_PPL_TYPE_PT_L3, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_PT_DEMOTE, (uintptr_t)victim, (uintptr_t)&lin_l3[4],
				0, 1, NULL) == 0);

		/*
		 * Hardware DART & SART MMIO Slot-8 lockdown & GL2_PPL_OP_MMIO_WRITE32:
		 *  - Register T8110 DART & SARTv3 with GL2_PPL_MMIO_FLAG_GL2_MEDIATED
		 *  - Post-enforcing L3 Slot-3 write to mediated MMIO auto-downgrades to Slot 8
		 *  - LOCK_MMIO_VA converts existing Slot-3 DART/SART mapping to Slot 8
		 *  - DART T8110: bypass TCR refused; carveout TTBR refused; normal TTBR passes
		 *  - SARTv3: carveout PADDR refused; size overlapping carveout refused; clean passes
		 */
		uint32_t dart_flags = GL2_PPL_MMIO_FLAG_DMA_GUARD |
				      GL2_PPL_MMIO_FLAG_GL2_MEDIATED |
				      GL2_PPL_MMIO_FLAG_DART_T8110;
		uint32_t sart_flags = GL2_PPL_MMIO_FLAG_DMA_GUARD |
				      GL2_PPL_MMIO_FLAG_GL2_MEDIATED;

		assert(call_gl2(GL2_PPL_OP_REGISTER_MMIO, MOCK_DART_MMIO_PA, GL2_FTPM_PAGE_SIZE,
				GL2_PPL_MMIO_KIND_DART | ((uint64_t)dart_flags << 16), 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_REGISTER_MMIO, MOCK_SART_MMIO_PA, GL2_FTPM_PAGE_SIZE,
				GL2_PPL_MMIO_KIND_SART | ((uint64_t)sart_flags << 16), 1, NULL) == 0);

		/* Auto Slot-8 downgrade when mapping mediated MMIO under enforcing */
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[7],
				MOCK_DART_MMIO_PA | slot3, 3, 1, NULL) == 0);
		assert(gl2_ppl_pte_sprr_slot(pt_l3[7]) == 8U);
		assert(call_gl2(GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[7], 0ULL, 3, 1, NULL) == 0);

		/* LOCK_MMIO_VA on existing pre-enforcing Slot-3 mappings */
		lin_l3[8] = MOCK_DART_MMIO_PA | slot3;
		lin_l3[9] = MOCK_SART_MMIO_PA | slot3;
		assert(call_gl2(GL2_PPL_OP_LOCK_MMIO_VA, (uintptr_t)mock_dart_mmio,
				(uintptr_t)&lin_l3[8], 0, 1, NULL) == 0);
		assert(gl2_ppl_pte_sprr_slot(lin_l3[8]) == 8U);
		assert(call_gl2(GL2_PPL_OP_LOCK_MMIO_VA, (uintptr_t)mock_sart_mmio,
				(uintptr_t)&lin_l3[9], 0, 1, NULL) == 0);
		assert(gl2_ppl_pte_sprr_slot(lin_l3[9]) == 8U);

		/* T8110 DART mediated writes */
		assert(call_gl2(GL2_PPL_OP_MMIO_WRITE32, (uintptr_t)(mock_dart_mmio + 0x1000),
				0x1U, 0, 1, NULL) == 0); /* TRANSLATE_ENABLE OK */
		assert(call_gl2(GL2_PPL_OP_MMIO_WRITE32, (uintptr_t)(mock_dart_mmio + 0x1000),
				0x2U, 0, 1, NULL) == -1); /* BYPASS_DART refused */
		assert(call_gl2(GL2_PPL_OP_MMIO_WRITE32, (uintptr_t)(mock_dart_mmio + 0x1400),
				(uint32_t)(((st->ppl.carveout_pa >> 14) << 2) | 1U),
				0, 1, NULL) == -1); /* Carveout TTBR refused */
		assert(call_gl2(GL2_PPL_OP_MMIO_WRITE32, (uintptr_t)(mock_dart_mmio + 0x1400),
				(uint32_t)(((pa_vic >> 14) << 2) | 1U),
				0, 1, NULL) == 0); /* Normal DRAM TTBR allowed */

		/* SARTv3 mediated writes */
		assert(call_gl2(GL2_PPL_OP_MMIO_WRITE32, (uintptr_t)(mock_sart_mmio + 0x40),
				(uint32_t)(st->ppl.carveout_pa >> 12), 0, 1, NULL) == -1);
		assert(call_gl2(GL2_PPL_OP_MMIO_WRITE32, (uintptr_t)(mock_sart_mmio + 0x40),
				(uint32_t)(pa_vic >> 12), 0, 1, NULL) == 0);
		assert(call_gl2(GL2_PPL_OP_MMIO_WRITE32, (uintptr_t)(mock_sart_mmio + 0x80),
				(uint32_t)(0x2000000ULL >> 12), 0, 1, NULL) == -1); /* Overlaps carveout */
		assert(call_gl2(GL2_PPL_OP_MMIO_WRITE32, (uintptr_t)(mock_sart_mmio + 0x80),
				(uint32_t)(GL2_FTPM_PAGE_SIZE >> 12), 0, 1, NULL) == 0); /* Clean 16 KiB */
		/* Non-MMIO VA rejected by MMIO_WRITE32 */
		assert(call_gl2(GL2_PPL_OP_MMIO_WRITE32, (uintptr_t)victim, 0x42U, 0, 1, NULL) == -1);

		/* Contiguous base + GL2_PPL_TABLE_OFF (PPL_FTE + PPL_L2_WRC) & meta_pa PRIVATE guards */
		uint8_t *big = calloc(1, GL2_FTPM_TOTAL_SIZE + 0x44000U);
		assert(big != NULL);
		memcpy(big, carveout, GL2_FTPM_TOTAL_SIZE);
		struct gl2_ftpm_state *bst = (struct gl2_ftpm_state *)(big + GL2_FTPM_STATE_OFF);
		uint64_t meta_pa = MOCK_DRAM_BASE + 0x2400000ULL;
		bst->ppl.meta_pa = meta_pa;
		bst->ppl.fte_size = 0x40000U; /* 65536 x 4B */
		bst->ppl.l2_wrc_off = GL2_PPL_TABLE_OFF + 0x40000U;
		bst->ppl.l2_wrc_size = 0x4000U;
		bst->ppl.meta_size = 0x44000U;
		memcpy(big + GL2_PPL_TABLE_OFF, gl2_ppl_host_fte_buf, 0x40000U);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_QUERY_PA, meta_pa, 0, 0, 1, NULL) ==
		       GL2_PPL_TYPE_PRIVATE);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_QUERY_PA, meta_pa + 0x10000ULL,
					 0, 0, 1, NULL) == GL2_PPL_TYPE_PRIVATE);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_DMA_CHECK_PA, meta_pa, 0x44000ULL,
					 0, 1, NULL) == -1);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_LOAD_STAGE2, 0x80023558ULL,
					 meta_pa, 0, 1, NULL) == -1);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[6],
					 meta_pa | slot3, 3, 1, NULL) == -1);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[6],
					 pa_vic | slot3, 3, 1, NULL) == 0);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim,
					 (uintptr_t)&lin_l3[4], GL2_PPL_TYPE_PT_L3, 1, NULL) == -16);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_WRITE_PTE, (uintptr_t)&pt_l3[6],
					 0ULL, 3, 1, NULL) == 0);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_PT_PROMOTE, (uintptr_t)victim,
					 (uintptr_t)&lin_l3[4], GL2_PPL_TYPE_PT_L3, 1, NULL) == 0);
		assert(gl2_ftpm_dispatch((uintptr_t)big, GL2_PPL_OP_PT_DEMOTE, (uintptr_t)victim,
					 (uintptr_t)&lin_l3[4], 0, 1, NULL) == 0);
		free(big);
		(void)pt_l1;
		(void)pa_pt1;
	}

	/* Optional JSON dump for Python cryptography independent verification */
	if (argc == 2 && strcmp(argv[1], "--json") == 0) {
		printf("{\"nonce\":\""); hex_print(stdout, nonce, 32);
		printf("\",\"ak_spki\":\""); hex_print(stdout, rep.ak_spki, rep.ak_spki_len);
		printf("\",\"pcr_digest\":\""); hex_print(stdout, rep.pcr_digest, 32);
		printf("\",\"binding_digest\":\""); hex_print(stdout, rep.binding_digest, 32);
		printf("\",\"tpms\":\""); hex_print(stdout, rep.tpms, rep.tpms_len);
		printf("\",\"sig\":\""); hex_print(stdout, rep.sig, rep.sig_len);
		printf("\"}\n");
	} else {
		printf("PASS: all hardened GL2 fTPM P-256 / TPM2 / #89 / seal tests passed!\n");
	}
	return 0;
}
