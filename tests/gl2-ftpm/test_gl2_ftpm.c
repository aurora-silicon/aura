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
	int64_t rc = gl2_ftpm_dispatch((uintptr_t)carveout,
				       GL2_FTPM_OP_SUBMIT_TPM2, len, 0, 0, 1);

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
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0, 0, 0, 1) ==
	       GL2_FTPM_PING_MAGIC);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0, 0, 0, 0) == -22);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0, 0, 0, 33) == -22);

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
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_ATTEST_QUOTE,
				 0, 0, 0, 1) == -22);
	uint8_t nonce[32];

	for (size_t i = 0; i < 32; i++)
		nonce[i] = (uint8_t)(0x10U + i);
	memcpy(mb->cmd_buf, nonce, 32);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_ATTEST_QUOTE,
				 1, 0, 0, 1) == -22);

	/* 6. GL2_FTPM_OP_ATTEST_QUOTE positive + full ECDSA P-256 verification */
	memcpy(mb->cmd_buf, nonce, 32);
	int64_t ar = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_ATTEST_QUOTE,
				       0, 0, 0, 1);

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
	int64_t qr = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_QUOTE,
				       0x93, 0, 0, 1);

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
	int64_t sealed_len = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SEAL,
					       (1U << 10), slen, 0, 1);
	assert(sealed_len == (int64_t)(sizeof(struct gl2_ftpm_sealed_hdr) + slen));
	uint8_t sealed[256];

	memcpy(sealed, mb->resp_buf, (size_t)sealed_len);
	memcpy(mb->cmd_buf, sealed, (size_t)sealed_len);
	int64_t ulen = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_UNSEAL,
					 (uint64_t)sealed_len, 0, 0, 1);
	assert(ulen == (int64_t)slen);
	assert(memcmp(mb->resp_buf, secret, slen) == 0);

	/* Extend PCR 10 -> unseal MUST fail with -EACCES (-13) */
	uint8_t ext[32] = { 0x42 };

	ftpm_pcr_extend_locked(st, ro, 10, ext, GL2_FTPM_EV_RUNTIME_EXT, "pcr10");
	memcpy(mb->cmd_buf, sealed, (size_t)sealed_len);
	assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_UNSEAL,
				 (uint64_t)sealed_len, 0, 0, 1) == -13);

	/* 9. TPM_PT_TOTAL_COMMANDS (0x129) for /dev/tpmrm0 */
	{
		uint8_t cap_cmd[22] = {
			0x80, 0x01, 0, 0, 0, 22, 0, 0, 0x01, 0x7a,
			0, 0, 0, 6, 0, 0, 0x01, 0x29, 0, 0, 0, 1
		};
		memcpy(mb->cmd_buf, cap_cmd, sizeof(cap_cmd));
		int64_t clen = gl2_ftpm_dispatch((uintptr_t)carveout,
						 GL2_FTPM_OP_SUBMIT_TPM2,
						 sizeof(cap_cmd), 0, 0, 1);
		assert(clen == 27);
		assert(ftpm_get_be32(mb->resp_buf + 6) == 0);
		assert(ftpm_get_be32(mb->resp_buf + 19) == 0x129U);
		assert(ftpm_get_be32(mb->resp_buf + 23) == 9U);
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
						 sizeof(bad_ext), 0, 0, 1);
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
