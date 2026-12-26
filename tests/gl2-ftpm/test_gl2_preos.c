/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Host check for gl2_ftpm_preos_dispatch() and the unconditional GL2 gate on
 * gl2_ftpm_dispatch() in both standalone and GL2_PTMON_BLOB builds.
 */

#define GL2_FTPM_HOST_TEST 1

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../../src/gl2_ftpm_core.c"
#ifdef GL2_PTMON_BLOB
#include "../../src/gl2_ftpm_nv_load.h"
#endif

static uint8_t carveout[GL2_FTPM_TOTAL_SIZE] __attribute__((aligned(16384)));

static int64_t call_normal(uint64_t op, uint64_t arg0)
{
#ifdef GL2_PTMON_BLOB
	uint64_t ctx[4] = { 0 };

	return gl2_ftpm_dispatch((uintptr_t)carveout, op, arg0, 0, 0, 0, 0, ctx).rc;
#else
	return gl2_ftpm_dispatch((uintptr_t)carveout, op, arg0, 0, 0);
#endif
}

int main(void)
{
	struct gl2_ftpm_state *st =
		(struct gl2_ftpm_state *)(carveout + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro =
		(struct gl2_ftpm_ro_view *)(carveout + GL2_FTPM_RO_OFF);
	struct gl2_ftpm_mailbox *mb =
		(struct gl2_ftpm_mailbox *)(carveout + GL2_FTPM_MBOX_OFF);
	static const uint8_t startup_clear[] = {
		0x80, 0x01, 0x00, 0x00, 0x00, 0x0c,
		0x00, 0x00, 0x01, 0x44, 0x00, 0x00,
	};
	static const uint8_t get_random[] = {
		0x80, 0x01, 0x00, 0x00, 0x00, 0x0c,
		0x00, 0x00, 0x01, 0x7b, 0x00, 0x10,
	};

	memset(carveout, 0, sizeof(carveout));
	st->magic = GL2_FTPM_STATE_MAGIC;
	ro->magic = GL2_FTPM_RO_MAGIC;
	ro->version = GL2_FTPM_ABI_VERSION;
	ro->pcr_count = GL2_FTPM_PCR_COUNT;
	memset(st->drbg_key, 0x5a, sizeof(st->drbg_key));

	/* Normal dispatch MUST require GL2 even when SPRR_CONFIG_EL1 == 0. */
	ftpm_host_sprr_config = 0ULL;
	ftpm_host_gxf_status = 0ULL;
	assert(call_normal(GL2_FTPM_OP_PING, 0) == -1);
	assert(call_normal(GL2_FTPM_OP_INFO, 0) == -1);
	assert(call_normal(GL2_FTPM_OP_SUBMIT_TPM2, 0) == -1);
	assert(call_normal(0x0100ULL, 0) == -1);

	/* Pre-OS dispatch succeeds for PING, INFO, SUBMIT_TPM2 when SPRR == 0. */
	assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0) ==
	       (int64_t)GL2_FTPM_PING_MAGIC);
	assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_INFO, 0) >> 48 == 1);
	assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2, 9) == -22);

	memcpy(mb->cmd_buf, startup_clear, sizeof(startup_clear));
	assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
				       sizeof(startup_clear)) == 10);
	assert(ftpm_get_be32(mb->resp_buf + 6) == 0);

	memcpy(mb->cmd_buf, get_random, sizeof(get_random));
	assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
				       sizeof(get_random)) == 28);
	assert(ftpm_get_be32(mb->resp_buf + 6) == 0);
	assert(st->lock == 0);

	/* Every opcode in 0x0003..0x02FF (including full ptmon range) plus max is refused. */
	for (uint64_t op = 3; op <= 0x02FFULL; op++)
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, op, 0) == -1);
	assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, UINT64_MAX, 0) == -1);

	/* Bad magic returns -EIO (-5). */
	ro->magic = 0;
	assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0) == -5);
	ro->magic = GL2_FTPM_RO_MAGIC;

	/* Any non-zero SPRR_CONFIG_EL1 refuses pre-OS calls, even with GXF == 1. */
	ftpm_host_gxf_status = 1ULL;
	for (unsigned int bit = 0; bit < 6; bit++) {
		ftpm_host_sprr_config = 1ULL << bit;
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_PING, 0) == -1);
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_INFO, 0) == -1);
		assert(gl2_ftpm_preos_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
					       sizeof(get_random)) == -1);
	}

	/* Normal dispatch works when GXF == 1, independent of SPRR_CONFIG_EL1. */
	ftpm_host_sprr_config = 0ULL;
	assert(call_normal(GL2_FTPM_OP_PING, 0) == (int64_t)GL2_FTPM_PING_MAGIC);
	assert(call_normal(GL2_FTPM_OP_INFO, 0) >> 48 == 1);
	assert(call_normal(3ULL, 0) == -38);
#ifdef GL2_PTMON_BLOB
	{
		struct gl2_pt_state *pt =
			(struct gl2_pt_state *)(carveout + GL2_PT_STATE_OFF);
		uint64_t ctx[4] = { 0 };

		pt->magic = GL2_PT_STATE_MAGIC;
		pt->mode = GL2_PT_MODE_FULL;
		pt->active = 1U;
		pt->boot.mon_hib_ttbr1_pa = 0x810000000ULL;
		pt->hib.mon_hib_ttbr1_ready = 1U;
		ftpm_host_hcr_el2 = (1ULL << 34); /* HCR_EL2.E2H = 1 */

		/* Without GL2_FTPM_HW_FLAG_UID1_LOCKED, VERSION clears HIBERNATE and 0x0152..0x0156 return -EOPNOTSUPP (-95) */
		st->hw_root_flags = 0U;
		struct gl2_dispatch_ret vr =
			gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_VERSION,
					  0, 0, 0, 0, 0, ctx);
		assert(vr.rc > 0 && (vr.val & GL2_PT_FEAT_HIBERNATE) == 0ULL);
		for (uint64_t hop = GL2_PT_OP_HIBERNATE_BEGIN;
		     hop <= GL2_PT_OP_HIBERNATE_PARK; hop++) {
			struct gl2_dispatch_ret hr =
				gl2_ftpm_dispatch((uintptr_t)carveout, hop,
						  0, 0, 0, 0, 0, ctx);
			assert(hr.rc == GL2_PT_ERR_OPNOTSUPP);
		}

		/* With GL2_FTPM_HW_FLAG_UID1_LOCKED set, VERSION advertises GL2_PT_FEAT_HIBERNATE and GL2_PT_FEAT_FTPM_NV */
		st->hw_root_flags = GL2_FTPM_HW_FLAG_UID1_LOCKED;
		vr = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_VERSION,
				       0, 0, 0, 0, 0, ctx);
		assert(vr.rc > 0 && (vr.val & GL2_PT_FEAT_HIBERNATE) != 0ULL);
		assert((vr.val & GL2_PT_FEAT_FTPM_NV) != 0ULL);
		assert((vr.val & GL2_PT_FEAT_GXF_STICKY_LOCK) != 0ULL);

		/* Phase 2.1: GL2_FTPM_OP_EXPORT_NV + Stage 2 cold-boot gl2_ftpm_nv_try_load + anti-rollback */
		{
			uint8_t create_srk[67] = {
				0x80, 0x02, 0x00, 0x00, 0x00, 0x43,
				0x00, 0x00, 0x01, 0x31, 0x40, 0x00, 0x00, 0x01,
				0x00, 0x00, 0x00, 0x09, 0x40, 0x00, 0x00, 0x09,
				0x00, 0x00, 0x00, 0x00, 0x00,
				0x00, 0x04, 0x00, 0x00, 0x00, 0x00,
				0x00, 0x1a, 0x00, 0x23, 0x00, 0x0b,
			};
			ftpm_put_be32(create_srk + 39, FTPM_PRIMARY);
			ftpm_put_be16(create_srk + 43, 0);
			memcpy(create_srk + 45, ftpm_storage_params, sizeof(ftpm_storage_params));
			uint8_t evict_cmd[35] = {
				0x80, 0x02, 0x00, 0x00, 0x00, 0x23,
				0x00, 0x00, 0x01, 0x20,
				0x40, 0x00, 0x00, 0x01, /* TPM2_RH_OWNER */
				0x80, 0x00, 0x00, 0x01, /* transient handle */
				0x00, 0x00, 0x00, 0x09, 0x40, 0x00, 0x00, 0x09,
				0x00, 0x00, 0x00, 0x00, 0x00,
				0x81, 0x00, 0x00, 0x00, /* persistent handle */
			};
			uint8_t read_pub[14] = {
				0x80, 0x01, 0x00, 0x00, 0x00, 0x0e,
				0x00, 0x00, 0x01, 0x73,
				0x81, 0x00, 0x00, 0x00,
			};

			for (size_t i = 0; i < 32; i++) {
				st->hw_root_key[i] = (uint8_t)(0x91U ^ (i * 19U));
				st->sk[i] = (uint8_t)(0x44U ^ (i * 7U));
				st->drbg_key[i] = (uint8_t)(0x73U ^ (i * 11U));
			}
			for (size_t i = 0; i < 16; i++)
				st->os_uuid[i] = (uint8_t)(0x10U + i);
			st->nv_seq = 0ULL;
			st->sep_rev_floor = 40ULL;
			pt->nv_seq_floor = 0ULL;
			pt->sep_rev_floor = 40ULL;

			/* Gate checks: UID1 unlocked or REGS mode must refuse EXPORT_NV (-EOPNOTSUPP) */
			st->hw_root_flags = 0U;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 40ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_OPNOTSUPP);
			st->hw_root_flags = GL2_FTPM_HW_FLAG_UID1_LOCKED;
			pt->mode = GL2_PT_MODE_REGS;
			vr = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_VERSION,
					       0, 0, 0, 0, 0, ctx);
			assert(vr.rc > 0 && (vr.val & GL2_PT_FEAT_FTPM_NV) == 0ULL);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 40ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_OPNOTSUPP);
			pt->mode = GL2_PT_MODE_FULL;

			/* Create primary SRK and persist to 0x81000000 and 0x81000003 */
			memcpy(mb->cmd_buf, create_srk, sizeof(create_srk));
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
						 sizeof(create_srk), 0, 0, 0, 0, ctx).rc > 14);
			assert(ftpm_get_be32(mb->resp_buf + 6) == 0U);
			uint32_t srk_h = ftpm_get_be32(mb->resp_buf + 10);
			ftpm_put_be32(evict_cmd + 14, srk_h);

			/* Out-of-range 0x81000004 rejected */
			ftpm_put_be32(evict_cmd + 31, 0x81000004U);
			memcpy(mb->cmd_buf, evict_cmd, sizeof(evict_cmd));
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
						 sizeof(evict_cmd), 0, 0, 0, 0, ctx).rc == 10);
			assert(ftpm_get_be32(mb->resp_buf + 6) == TPM2_RC_HANDLE);

			/* Persist to 0x81000000 and 0x81000003 */
			ftpm_put_be32(evict_cmd + 31, 0x81000000U);
			memcpy(mb->cmd_buf, evict_cmd, sizeof(evict_cmd));
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
						 sizeof(evict_cmd), 0, 0, 0, 0, ctx).rc >= 19);
			assert(ftpm_get_be32(mb->resp_buf + 6) == 0U);

			ftpm_put_be32(evict_cmd + 31, 0x81000003U);
			memcpy(mb->cmd_buf, evict_cmd, sizeof(evict_cmd));
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
						 sizeof(evict_cmd), 0, 0, 0, 0, ctx).rc >= 19);
			assert(ftpm_get_be32(mb->resp_buf + 6) == 0U);

			/* Anti-rollback on export: x1 < st->sep_rev_floor (39 < 40) rejected */
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 39ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(st->nv_seq == 0ULL);

			/* Valid export at sep_xart_rev_floor = 42 */
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 42ULL, 0, 0, 0, 0, ctx).rc == 0);
			assert(mb->resp_len == GL2_FTPM_NV_BLOB_SIZE);
			assert(st->nv_seq == 1ULL && pt->nv_seq_floor == 1ULL);
			assert(st->sep_rev_floor == 42ULL && pt->sep_rev_floor == 42ULL);

			struct gl2_dispatch_ret cap_seq =
				gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_GET_CAPS,
						  GL2_PT_CAP_FTPM_NV_SEQ, 0, 0, 0, 0, ctx);
			struct gl2_dispatch_ret cap_rev =
				gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_GET_CAPS,
						  GL2_PT_CAP_SEP_REV_FLOOR, 0, 0, 0, 0, ctx);
			assert(cap_seq.rc == 0 && cap_seq.val == 1ULL);
			assert(cap_rev.rc == 0 && cap_rev.val == 42ULL);

			/* Export at 41 < 42 now fails; UINT64_MAX fails; export at 45 succeeds (nv_seq == 2) */
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 41ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 UINT64_MAX, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 45ULL, 0, 0, 0, 0, ctx).rc == 0);
			assert(st->nv_seq == 2ULL && st->sep_rev_floor == 45ULL);

			/* Active hibernation is immediately aborted by EXPORT_NV or EvictControl */
			pt->hib.in_progress = 1U;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 45ULL, 0, 0, 0, 0, ctx).rc == 0);
			assert(pt->hib.in_progress == 0U);
			st->nv_seq = 2ULL;
			pt->nv_seq_floor = 2ULL;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 45ULL, 0, 0, 0, 0, ctx).rc == 0);
			st->nv_seq = 2ULL;
			pt->nv_seq_floor = 2ULL;
			/* Re-export with nv_seq == 2 at rev == 45 */
			st->nv_seq = 1ULL;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 45ULL, 0, 0, 0, 0, ctx).rc == 0);
			assert(st->nv_seq == 2ULL && st->sep_rev_floor == 45ULL);

			struct gl2_ftpm_nv_blob saved_blob;
			memcpy(&saved_blob, mb->resp_buf, sizeof(saved_blob));
			assert(saved_blob.magic == GL2_FTPM_NV_MAGIC);
			assert(saved_blob.version == GL2_FTPM_NV_VERSION);
			assert(saved_blob.flags == GL2_FTPM_NV_FLAG_FULL_UID1);
			assert(saved_blob.persist_bitmap == 0x9U);
			assert(saved_blob.nv_seq == 2ULL);
			assert(saved_blob.sep_xart_rev_floor == 45ULL);

			/* Negative cold-boot checks before valid load */
			uint8_t expect_uuid[16];
			memcpy(expect_uuid, st->os_uuid, 16);
			memset(st->persist, 0, sizeof(st->persist));

			/* 1) Tampered HMAC tag */
			struct gl2_ftpm_nv_blob bad = saved_blob;
			bad.tag[0] ^= 0x01U;
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, 45ULL, expect_uuid,
						    false, &bad, sizeof(bad)) == -13);
			assert(st->persist[0].used == 0U && st->nv_seq == 0ULL);

			/* 2) Tampered ciphertext */
			bad = saved_blob;
			bad.ciphertext[17] ^= 0x80U;
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, 45ULL, expect_uuid,
						    false, &bad, sizeof(bad)) == -13);

			/* 3) Wrong os_uuid */
			uint8_t wrong_uuid[16];
			memcpy(wrong_uuid, expect_uuid, 16);
			wrong_uuid[15] ^= 0xffU;
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, 45ULL, wrong_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -13);

			/* 4) SEP xART live revision advanced past replayed NV blob (46 > 45) */
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, 46ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -13);

			/* 4b) Forged/ahead NV blob revision above live xART (45 > 42) refused */
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, 42ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -13);

			/* 5) SEP xART attach refused */
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, 45ULL, expect_uuid,
						    true, &saved_blob, sizeof(saved_blob)) == -13);

			/* 6) Non-FULL mode or UID1 unlocked */
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_REGS, 45ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -95);

			/* 7) Valid cold-boot decrypt & load (live_xart == 45 == blob 45) */
			memset(st->objects, 0, sizeof(st->objects));
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, 45ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == 1);
			assert(st->nv_seq == 2ULL && st->sep_rev_floor == 45ULL);
			assert(st->persist[0].used == 1U && st->persist[0].handle == 0x81000000U);
			assert(st->persist[1].used == 0U && st->persist[2].used == 0U);
			assert(st->persist[3].used == 1U && st->persist[3].handle == 0x81000003U);

			/* EvictControl (evict 0x81000003) while hib.in_progress != 0 aborts hibernation */
			pt->hib.in_progress = 1U;
			ftpm_put_be32(evict_cmd + 14, 0x81000003U);
			ftpm_put_be32(evict_cmd + 31, 0x81000003U);
			memcpy(mb->cmd_buf, evict_cmd, sizeof(evict_cmd));
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
						 sizeof(evict_cmd), 0, 0, 0, 0, ctx).rc >= 15);
			assert(ftpm_get_be32(mb->resp_buf + 6) == 0U);
			assert(pt->hib.in_progress == 0U);

			/* Verify TPM2_ReadPublic succeeds on restored 0x81000000 */
			ftpm_put_be32(read_pub + 10, 0x81000000U);
			memcpy(mb->cmd_buf, read_pub, sizeof(read_pub));
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_SUBMIT_TPM2,
						 sizeof(read_pub), 0, 0, 0, 0, ctx).rc > 14);
			assert(ftpm_get_be32(mb->resp_buf + 6) == 0U);
		}
	}
	printf("GL2 pre-OS host tests passed (ptmon build)\n");
#else
	printf("GL2 pre-OS host tests passed (standalone build)\n");
#endif
	return 0;
}
