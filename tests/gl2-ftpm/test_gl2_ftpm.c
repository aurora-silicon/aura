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
		assert(ftpm_get_be32(mb->resp_buf + 23) == 19U);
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

#ifdef HAVE_TSS2
	test_esys();
#endif

	/* Optional JSON dump for Python cryptography independent verification */
	if (argc == 2 && strcmp(argv[1], "--json") == 0) {
		printf("{\"log\":\""); hex_print(stdout, ro->tcg_log, ro->tcg_log_len);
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
