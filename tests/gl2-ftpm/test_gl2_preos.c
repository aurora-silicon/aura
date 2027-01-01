/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Host check for gl2_ftpm_preos_dispatch() and the unconditional GL2 gate on
 * gl2_ftpm_dispatch() in both standalone and GL2_PTMON_BLOB builds.
 */

#define GL2_FTPM_HOST_TEST 1

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef GL2_PTMON_UNITY
#include "../../src/gl2_ptmon_unity.c"
#else
#include "../../src/gl2_ftpm_core.c"
#endif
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

	/* Write-once Stage 2 AK derivation helper requires SPRR == 0, non-NULL seed, and unset AK. */
	{
		static const uint8_t ak_seed[32] = {
			0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
			0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x01,
			0x12, 0x23, 0x34, 0x45, 0x56, 0x67, 0x78, 0x89,
			0x9a, 0xab, 0xbc, 0xcd, 0xde, 0xef, 0xf0, 0x02,
		};

		assert(gl2_ftpm_ak_init_dispatch((uintptr_t)carveout, NULL) == -1);
		ftpm_host_sprr_config = 1ULL;
		assert(gl2_ftpm_ak_init_dispatch((uintptr_t)carveout, ak_seed) == -1);
		ftpm_host_sprr_config = 0ULL;
		assert(gl2_ftpm_ak_init_dispatch((uintptr_t)carveout, ak_seed) == 0);
		assert(st->ak_spki[0] == 0x30U);
		assert(!ftpm_is_all_zero(ro->ak_id, sizeof(ro->ak_id)));
		assert(gl2_ftpm_ak_init_dispatch((uintptr_t)carveout, ak_seed) == -1);
	}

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

		/* With UID1_LOCKED alone and all-zero os_uuid, VERSION still clears HIBERNATE and FTPM_NV */
		st->hw_root_flags = GL2_FTPM_HW_FLAG_UID1_LOCKED | GL2_FTPM_HW_FLAG_XART_READY;
		vr = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_VERSION,
				       0, 0, 0, 0, 0, ctx);
		assert(vr.rc > 0 &&
		       (vr.val & (GL2_PT_FEAT_HIBERNATE | GL2_PT_FEAT_FTPM_NV)) == 0ULL);

		/* With non-zero os_uuid + UID1_LOCKED + XART_READY + SEP_MBOX, VERSION advertises both */
		st->os_uuid[0] = 0x10U;
		pt->dma.sep_flags = 0U;
		vr = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_VERSION,
				       0, 0, 0, 0, 0, ctx);
		assert(vr.rc > 0 && (vr.val & GL2_PT_FEAT_FTPM_NV) == 0ULL);
		pt->dma.sep_flags = GL2_SEP_F_MBOX_PRESENT;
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
			pt->dma.sep_xart_store_min = 40ULL;
			pt->dma.sep_xart_store_max = 40ULL;
			pt->dma.sep_xart_kind1_min = 40ULL;
			pt->dma.sep_xart_kind1_max = 40ULL;

			/* Gate checks: UID1 unlocked, XART unready, all-zero os_uuid, or REGS mode must refuse EXPORT_NV (-EOPNOTSUPP) */
			st->hw_root_flags = 0U;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 41ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_OPNOTSUPP);
			st->hw_root_flags = GL2_FTPM_HW_FLAG_UID1_LOCKED;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 41ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_OPNOTSUPP);
			vr = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_VERSION,
					       0, 0, 0, 0, 0, ctx);
			assert(vr.rc > 0 && (vr.val & GL2_PT_FEAT_HIBERNATE) != 0ULL &&
			       (vr.val & GL2_PT_FEAT_FTPM_NV) == 0ULL);
			st->hw_root_flags = GL2_FTPM_HW_FLAG_UID1_LOCKED | GL2_FTPM_HW_FLAG_XART_READY;
			{
				uint8_t saved_u[16];
				memcpy(saved_u, st->os_uuid, 16);
				memset(st->os_uuid, 0, 16);
				vr = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_VERSION,
						       0, 0, 0, 0, 0, ctx);
				assert(vr.rc > 0 &&
				       (vr.val & (GL2_PT_FEAT_HIBERNATE | GL2_PT_FEAT_FTPM_NV)) == 0ULL);
				assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
							 41ULL, 0, 0, 0, 0, ctx).rc ==
				       GL2_PT_ERR_OPNOTSUPP);
				memcpy(st->os_uuid, saved_u, 16);
			}
			pt->mode = GL2_PT_MODE_REGS;
			vr = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_VERSION,
					       0, 0, 0, 0, 0, ctx);
			assert(vr.rc > 0 && (vr.val & GL2_PT_FEAT_FTPM_NV) == 0ULL);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 41ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_OPNOTSUPP);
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

			/* Reserved non-zero x2..x5 rejected (-EINVAL); unratcheted floor rejected (-EACCES) */
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 42ULL, 1ULL, 0, 0, 0, ctx).rc == GL2_PT_ERR_INVAL);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 42ULL, 0, 1ULL, 0, 0, ctx).rc == GL2_PT_ERR_INVAL);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 42ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(st->nv_seq == 0ULL && st->sep_rev_floor == 40ULL);

			/* Anti-rollback on export: x1 <= st->sep_rev_floor (0, 39, and equal 40) rejected */
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 0ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 39ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 40ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(st->nv_seq == 0ULL);

			/* Valid export at sep_xart_rev_floor = 42 once mediated SEP xART observed rev 42 */
			pt->dma.sep_xart_store_min = 42ULL;
			pt->dma.sep_xart_store_max = 42ULL;
			pt->dma.sep_xart_kind1_min = 42ULL;
			pt->dma.sep_xart_kind1_max = 42ULL;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 43ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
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

			/* Export at 41 < 42 or equal 42 fails; UINT64_MAX fails; unratcheted 44 fails; ratcheted 44 succeeds (nv_seq == 2) */
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 41ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 42ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 UINT64_MAX, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 44ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			pt->dma.sep_xart_store_min = 44ULL;
			pt->dma.sep_xart_store_max = 44ULL;
			pt->dma.sep_xart_kind1_min = 44ULL;
			pt->dma.sep_xart_kind1_max = 44ULL;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 44ULL, 0, 0, 0, 0, ctx).rc == 0);
			assert(st->nv_seq == 2ULL && st->sep_rev_floor == 44ULL);

			/* Active hibernation is immediately aborted by EXPORT_NV (even on refused equal floor) */
			pt->hib.in_progress = 1U;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_FTPM_OP_EXPORT_NV,
						 44ULL, 0, 0, 0, 0, ctx).rc == GL2_PT_ERR_ACCES);
			assert(pt->hib.in_progress == 0U);
			/* Advancing sep_xart_rev_floor to 45 succeeds and invalidates prior rev 44 blob */
			st->nv_seq = 1ULL;
			pt->dma.sep_xart_store_min = 45ULL;
			pt->dma.sep_xart_store_max = 45ULL;
			pt->dma.sep_xart_kind1_min = 45ULL;
			pt->dma.sep_xart_kind1_max = 45ULL;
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
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, true, 45ULL, expect_uuid,
						    false, &bad, sizeof(bad)) == -13);
			assert(st->persist[0].used == 0U && st->nv_seq == 0ULL);

			/* 2) Tampered ciphertext */
			bad = saved_blob;
			bad.ciphertext[17] ^= 0x80U;
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, true, 45ULL, expect_uuid,
						    false, &bad, sizeof(bad)) == -13);

			/* 3) Wrong or all-zero os_uuid */
			uint8_t wrong_uuid[16], zero_uuid[16] = { 0 };
			memcpy(wrong_uuid, expect_uuid, 16);
			wrong_uuid[15] ^= 0xffU;
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, true, 45ULL, wrong_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -13);
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, true, 45ULL, zero_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -95);
			assert((st->hw_root_flags & GL2_FTPM_HW_FLAG_XART_READY) == 0U);

			/* 4) SEP xART live revision advanced past replayed NV blob (46 > 45) */
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, true, 46ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -13);

			/* 4b) Forged/ahead NV blob revision above live xART (45 > 42) refused */
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, true, 42ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -13);

			/* 5) SEP xART unattached, live_rev == 0, or attach refused */
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, false, 45ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -13);
			assert((st->hw_root_flags & GL2_FTPM_HW_FLAG_XART_READY) == 0U);
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, true, 0ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -13);
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, true, 45ULL, expect_uuid,
						    true, &saved_blob, sizeof(saved_blob)) == -13);
			assert((st->hw_root_flags & GL2_FTPM_HW_FLAG_XART_READY) == 0U);

			/* 6) Non-FULL mode or UID1 unlocked */
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_REGS, true, 45ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == -95);

			/* 7) Valid cold-boot decrypt & load (xart_attached && live_xart == 45 == blob 45) */
			memset(st->objects, 0, sizeof(st->objects));
			assert(gl2_ftpm_nv_try_load(st, GL2_PT_MODE_FULL, true, 45ULL, expect_uuid,
						    false, &saved_blob, sizeof(saved_blob)) == 1);
			assert((st->hw_root_flags & GL2_FTPM_HW_FLAG_XART_READY) != 0U);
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

		/*
		 * Full gl2_ftpm_dispatch() (including GL2_PTMON_UNITY) hibernation test:
		 * - Fixmap RO+NX WRITE_ENTRY and XCHG_ENTRY during HIBERNATE_HASH keep
		 *   in_progress == 1U (not aborted by OP_FULL_MUT upfront check), while
		 *   any non-fixmap / writable mutation aborts in_progress to 0U.
		 * - Resuming under a mismatched os_uuid fails in Phase 1 with
		 *   GL2_PT_ERR_ACCES without overwriting st->os_uuid or RAM; matching
		 *   os_uuid restores cleanly and preserves st->os_uuid.
		 */
		{
			enum { U_NPAGES = 80 };
			const uint64_t ram_base = 0x800000000ULL;
			const uint64_t ram_size = (uint64_t)U_NPAGES << GL2_PT_PAGE_SHIFT;
			const uint64_t mon_va = 0xFFFF000000000000ULL;
			#define U_SPRR(s, n) (((uint64_t)(n) & 0xFULL) << ((s) * 4U))
			const uint64_t sprr_el1 =
				U_SPRR(0, 4) | U_SPRR(1, 12) | U_SPRR(2, 5) | U_SPRR(3, 15) |
				U_SPRR(6, 9) | U_SPRR(7, 10) | U_SPRR(8, 14) |
				U_SPRR(10, 1) | U_SPRR(11, 10) | U_SPRR(15, 10);
			const uint64_t pte_table = GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
			const uint64_t pte_af_page = (1ULL << 10) | pte_table;
			const uint64_t pte_slot0_glrx = pte_af_page;
			const uint64_t pte_slot1_glrw = GL2_PTE_PXN | pte_af_page;
			const uint64_t pte_slot3_krw = GL2_PTE_UXN | GL2_PTE_PXN | pte_af_page;
			const uint64_t pte_slot8_kro_glrw = GL2_PTE_AP_RO | pte_af_page;
			const uint64_t pte_slot10_krx = GL2_PTE_AP_RO | GL2_PTE_UXN | pte_af_page;
			const uint64_t pte_slot11_kro = GL2_PTE_AP_RO | GL2_PTE_UXN |
							GL2_PTE_PXN | pte_af_page;
			uint8_t *sim_ram = aligned_alloc(16384, (size_t)ram_size);
			uint64_t *sim_ft = aligned_alloc(16384, GL2_PT_PAGE_SIZE);
			assert(sim_ram && sim_ft);
			memset(sim_ram, 0, (size_t)ram_size);
			memset(sim_ft, 0, GL2_PT_PAGE_SIZE);

			#define U_PA(p) (ram_base + ((uint64_t)(p) << GL2_PT_PAGE_SHIFT))
			#define U_VA(p) ((uint64_t *)(sim_ram + ((size_t)(p) << GL2_PT_PAGE_SHIFT)))
			memset(pt, 0, sizeof(*pt));
			struct gl2_pt_boot_info bi = {
				.carveout_pa = U_PA(0),
				.carveout_size = GL2_MON_WIN_TOTAL_SIZE, /* 29 pages: 0..28 */
				.ram_base = ram_base,
				.ram_size = ram_size,
				.frame_table_pa = U_PA(29),
				.frame_table_size = gl2_pt_frame_table_bytes(ram_size),
				.frame_count = U_NPAGES,
				.mon_ttbr0_pa = U_PA(30),
				.mon_ttbr0_size = 4ULL << GL2_PT_PAGE_SHIFT,
				.mon_hib_ttbr1_pa = U_PA(34),
				.mon_phys_va_base = (uint64_t)(uintptr_t)sim_ram,
				.mon_ft_va_base = (uint64_t)(uintptr_t)sim_ft,
				.kernel_root_level = 0U,
				.user_root_level = 0U,
				.mon_asid = 0xFFFEU,
			};
			assert(gl2_pt_init_boot(pt, &bi) == GL2_PT_OK);
			assert(gl2_pt_mark_monitor_range(pt, U_PA(0),
							 20ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
			assert(gl2_pt_mark_monitor_range(pt, U_PA(21),
							 8ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
			assert(gl2_pt_mark_monitor_range(pt, U_PA(29),
							 9ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
			gl2_pt_register_cpu(pt, 0U);
			assert(gl2_pt_set_layout(pt, 0ULL, sprr_el1) == GL2_PT_OK);

			const uint32_t l0 = 38, l1 = 39, l2 = 40, l3 = 41, fix_l3 = 42;
			const uint32_t kexec_p = 43, data_p = 44;
			const uint32_t snap0_p = 45, snap1_p = 46, snap2_p = 47, snap3_p = 48;
			const uint32_t req_p = 50, desc_p = 51, hdr_p = 52;
			const uint32_t pbe_l_p = 53, pbe_p = 54, rng_l_p = 55, rng_p = 56, cpy_p = 57;

			U_VA(l0)[0] = U_PA(l1) | pte_table;
			U_VA(l1)[0] = U_PA(l2) | pte_table;
			U_VA(l2)[0] = U_PA(l3) | pte_table;
			U_VA(l2)[1] = U_PA(fix_l3) | pte_table;
			for (uint32_t m = 0; m < 8; m++)
				U_VA(l3)[m] = U_PA(m) | pte_slot0_glrx;
			for (uint32_t m = 8; m < 16; m++)
				U_VA(l3)[m] = U_PA(m) | pte_slot1_glrw;
			for (uint32_t m = 16; m < 20; m++)
				U_VA(l3)[m] = U_PA(m) | pte_slot8_kro_glrw;
			U_VA(l3)[20] = U_PA(20) | pte_slot3_krw;
			for (uint32_t m = 21; m < 29; m++)
				U_VA(l3)[m] = U_PA(m) | pte_slot1_glrw;

			uint32_t *kw = (uint32_t *)U_VA(kexec_p);
			for (size_t i = 0; i < GL2_PT_PAGE_SIZE / 4; i++)
				kw[i] = 0xD503201FU;
			const uint64_t kexec_va = mon_va + (64ULL << GL2_PT_PAGE_SHIFT);
			U_VA(l3)[64] = U_PA(kexec_p) | pte_slot10_krx;
			U_VA(l3)[65] = U_PA(data_p) | pte_slot3_krw;
			memset(U_VA(data_p), 0xA7, GL2_PT_PAGE_SIZE);

			assert(gl2_pt_activate_and_adopt(
				       pt, 0U, U_PA(l0),
				       GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
				       GL2_PT_ADOPT_ALLOW_MONITOR_GL,
				       mon_va) == GL2_PT_OK);
			assert(gl2_pt_hib_prepare_ttbr1(pt) == GL2_PT_OK);
			struct gl2_pt_arm_regs ar = {
				.tcr_el1 = 16ULL | GL2_TCR_EPD0 | GL2_TCR_TG0_16K |
					   (16ULL << GL2_TCR_T1SZ_SHIFT) | GL2_TCR_TG1_16K |
					   (5ULL << 32) | (1ULL << 36),
				.sctlr_el1 = GL2_SCTLR_M | GL2_SCTLR_C | (1ULL << 12) | (1ULL << 23),
				.mair_el1 = 0x000000BB0400FF44ULL,
				.hcr_el2 = GL2_HCR_E2H | GL2_HCR_TGE | (1ULL << 31),
				.vbar_el1 = kexec_va,
				.ttbr0_el1 = 0ULL,
				.ttbr1_el1 = U_PA(l0),
				.sprr_perm_el1 = sprr_el1,
				.sprr_perm_el0 = U_SPRR(7, 3) | U_SPRR(15, 2),
				.sprr_el1_locked = 1U,
				.sprr_el0_locked = 1U,
			};
			assert(gl2_pt_arm_cpu(pt, 0U, 0ULL, &ar, NULL, NULL) == GL2_PT_OK);
			ftpm_host_sprr_config = GL2_SPRR_CONFIG_ALL_LOCK_MASK;
			ftpm_host_hcr_el2 = GL2_HCR_E2H | GL2_HCR_TGE | (1ULL << 31);
			st->hw_root_flags = GL2_FTPM_HW_FLAG_UID1_LOCKED;

			uint8_t uuid_a[16], uuid_b[16], hib_in[35], key_a[32], key_b[32];
			for (size_t i = 0; i < 16; i++) {
				uuid_a[i] = (uint8_t)(0x30U + i);
				uuid_b[i] = (uint8_t)(0x80U + i);
			}
			memcpy(hib_in, "HIB-PERSIST-FULL-v2", 19);
			memcpy(hib_in + 19, uuid_a, 16);
			ftpm_hmac_sha256(st->hw_root_key, hib_in, sizeof(hib_in), key_a);
			memcpy(hib_in + 19, uuid_b, 16);
			ftpm_hmac_sha256(st->hw_root_key, hib_in, sizeof(hib_in), key_b);
			assert(memcmp(key_a, key_b, 32) != 0);

			memcpy(st->os_uuid, uuid_a, 16);
			memcpy(st->hib_key, key_a, 32);
			uint64_t hctx[6] = { 0 };

			struct gl2_pt_hib_begin_req *breq =
				(struct gl2_pt_hib_begin_req *)U_VA(req_p);
			breq->snap_page_count = 4U;
			breq->snap_pages[0] = U_PA(snap0_p);
			breq->snap_pages[1] = U_PA(snap1_p);
			breq->snap_pages[2] = U_PA(snap2_p);
			breq->snap_pages[3] = U_PA(snap3_p);

			/* 0) All-zero os_uuid refused across HIBERNATE_BEGIN and HIBERNATE_RESTORE */
			memset(st->os_uuid, 0, 16);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_HIBERNATE_BEGIN,
						 U_PA(req_p), 0, 0, 0, 0, hctx).rc ==
			       GL2_PT_ERR_OPNOTSUPP);
			memcpy(st->os_uuid, uuid_a, 16);

			/* 1) Disallowed writable L3 mutation through gl2_ftpm_dispatch aborts */
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_HIBERNATE_BEGIN,
						 U_PA(req_p), 0, 0, 0, 0, hctx).rc == GL2_PT_OK);
			assert(pt->hib.in_progress == 1U);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_WRITE_ENTRY,
						 U_PA(fix_l3), 12,
						 U_PA(data_p) | pte_slot3_krw, 3, 0, hctx).rc ==
			       GL2_PT_OK);
			assert(pt->hib.in_progress == 0U);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_WRITE_ENTRY,
						 U_PA(fix_l3), 12, 0, 3, 0, hctx).rc == GL2_PT_OK);

			/* 2) Fixmap RO+NX WRITE_ENTRY and XCHG_ENTRY keep in_progress == 1U! */
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_HIBERNATE_BEGIN,
						 U_PA(req_p), 0, 0, 0, 0, hctx).rc == GL2_PT_OK);
			assert(pt->hib.in_progress == 1U);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_WRITE_ENTRY,
						 U_PA(fix_l3), 12,
						 U_PA(data_p) | pte_slot11_kro, 3, 0, hctx).rc ==
			       GL2_PT_OK);
			assert(pt->hib.in_progress == 1U && pt->hib.fixmap_slot_active == 1U);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_WRITE_ENTRY,
						 U_PA(fix_l3), 12, 0, 3, 0, hctx).rc == GL2_PT_OK);
			assert(pt->hib.in_progress == 1U && pt->hib.fixmap_slot_active == 0U);

			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_XCHG_ENTRY,
						 U_PA(fix_l3), 13,
						 U_PA(data_p) | pte_slot11_kro, 3, 0, hctx).rc ==
			       GL2_PT_OK);
			assert(pt->hib.in_progress == 1U && pt->hib.fixmap_slot_active == 1U);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_XCHG_ENTRY,
						 U_PA(fix_l3), 13, 0, 3, 0, hctx).rc == GL2_PT_OK);
			assert(pt->hib.in_progress == 1U && pt->hib.fixmap_slot_active == 0U);

			uint32_t saved[] = {
				20, l0, l1, l2, l3, fix_l3, kexec_p, data_p,
				snap0_p, snap1_p, snap2_p, snap3_p,
			};
			struct gl2_pt_hib_hash_entry *hd =
				(struct gl2_pt_hib_hash_entry *)U_VA(desc_p);
			for (size_t i = 0; i < sizeof(saved) / sizeof(saved[0]); i++) {
				hd[i].orig_pa = U_PA(saved[i]);
				hd[i].data_pa = U_PA(saved[i]);
			}
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_HIBERNATE_HASH,
						 U_PA(desc_p),
						 sizeof(saved) / sizeof(saved[0]),
						 0, 0, 0, hctx).rc == GL2_PT_OK);

			struct gl2_pt_hib_header *hdr =
				(struct gl2_pt_hib_header *)U_VA(hdr_p);
			memset(hdr, 0, sizeof(*hdr));
			hdr->target_ttbr1 = U_PA(l0);
			hdr->reenter_va = kexec_va;
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_HIBERNATE_FINALIZE,
						 U_PA(hdr_p), 0, 0, 0, 0, hctx).rc == GL2_PT_OK);
			assert(pt->hib.in_progress == 0U);

			/* Relocate data_p via PBE and corrupt live data_p */
			memcpy(U_VA(cpy_p), U_VA(data_p), GL2_PT_PAGE_SIZE);
			memset(U_VA(data_p), 0xEE, GL2_PT_PAGE_SIZE);
			struct gl2_pt_hib_pbe *pbes = (struct gl2_pt_hib_pbe *)U_VA(pbe_p);
			pbes[0] = (struct gl2_pt_hib_pbe){ U_PA(data_p), U_PA(cpy_p) };
			U_VA(pbe_l_p)[0] = U_PA(pbe_p);
			struct gl2_pt_hib_range *rgs = (struct gl2_pt_hib_range *)U_VA(rng_p);
			rgs[0] = (struct gl2_pt_hib_range){ U_PA(20), 1ULL };
			rgs[1] = (struct gl2_pt_hib_range){ U_PA(l0), 11ULL };
			U_VA(rng_l_p)[0] = U_PA(rng_p);
			struct gl2_pt_hib_restore_req *rreq =
				(struct gl2_pt_hib_restore_req *)U_VA(req_p);
			memset(rreq, 0, sizeof(*rreq));
			rreq->hdr = *hdr;
			rreq->pbe_pages_pa = U_PA(pbe_l_p);
			rreq->pbe_page_count = 1U;
			rreq->pbe_count = 1U;
			rreq->range_pages_pa = U_PA(rng_l_p);
			rreq->range_page_count = 1U;
			rreq->range_count = 2U;

			/* 3) Mismatched os_uuid rejected in Phase 1 (both key_b and shared key_a) */
			memcpy(st->os_uuid, uuid_b, 16);
			memcpy(st->hib_key, key_b, 32);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_HIBERNATE_RESTORE,
						 U_PA(req_p), 0, 0, 0, 0, hctx).rc ==
			       GL2_PT_ERR_ACCES);
			assert(memcmp(st->os_uuid, uuid_b, 16) == 0);
			assert(((uint8_t *)U_VA(data_p))[0] == 0xEEU);

			memcpy(st->hib_key, key_a, 32);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_HIBERNATE_RESTORE,
						 U_PA(req_p), 0, 0, 0, 0, hctx).rc ==
			       GL2_PT_ERR_ACCES);
			assert(memcmp(st->os_uuid, uuid_b, 16) == 0);
			assert(((uint8_t *)U_VA(data_p))[0] == 0xEEU);

			/* 3c) Corrupted fTPM extension body (valid snap_sha + header HMAC) rejected BEFORE Phase-2 RAM copy! */
			memcpy(st->os_uuid, uuid_a, 16);
			memcpy(st->hib_key, key_a, 32);
			{
				/* Flip 1 byte in trailing encrypted os_uuid inside snapshot page, update snap_sha + hdr.tag */
				uint64_t last_pg_pa = hdr->snap_pages[hdr->snap_page_count - 1U];
				uint8_t *snap_last = sim_ram + (last_pg_pa - ram_base);
				size_t last_off = (size_t)((hdr->snap_bytes - 1ULL) & GL2_PT_PAGE_MASK);
				struct ftpm_sha256_ctx sctx;
				uint8_t subk[32];

				snap_last[last_off] ^= 0x5AU;
				ftpm_sha256_init(&sctx);
				uint64_t rem = hdr->snap_bytes;
				for (uint32_t si = 0; si < hdr->snap_page_count && rem > 0ULL; si++) {
					size_t ch = rem > GL2_PT_PAGE_SIZE ? GL2_PT_PAGE_SIZE : (size_t)rem;
					ftpm_sha256_update(&sctx, (const uint8_t *)(sim_ram + (hdr->snap_pages[si] - ram_base)), ch);
					rem -= ch;
				}
				ftpm_sha256_final(&sctx, rreq->hdr.snap_sha);
				ftpm_hmac_sha256(key_a, uuid_a, 16U, subk);
				ftpm_hmac_sha256(subk, &rreq->hdr, offsetof(struct gl2_pt_hib_header, tag), rreq->hdr.tag);

				st->persist[0].handle = 0x81000077U;
				assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_HIBERNATE_RESTORE,
							 U_PA(req_p), 0, 0, 0, 0, hctx).rc ==
				       GL2_PT_ERR_ACCES);
				/* Phase 2 did NOT commit: neither kernel RAM nor st->persist was overwritten! */
				assert(((uint8_t *)U_VA(data_p))[0] == 0xEEU);
				assert(st->persist[0].handle == 0x81000077U);

				snap_last[last_off] ^= 0x5AU;
				rreq->hdr = *hdr;
			}

			/* 4) Matching os_uuid succeeds and preserves st->os_uuid */
			memcpy(st->os_uuid, uuid_a, 16);
			assert(gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_HIBERNATE_RESTORE,
						 U_PA(req_p), 0, 0, 0, 0, hctx).rc == GL2_PT_OK);
			assert(memcmp(st->os_uuid, uuid_a, 16) == 0);
			assert(((uint8_t *)U_VA(data_p))[0] == 0xA7U);

			#undef U_SPRR
			#undef U_VA
			#undef U_PA
			free(sim_ft);
			free(sim_ram);
		}
	}
	printf("GL2 pre-OS host tests passed (ptmon build)\n");
#else
	printf("GL2 pre-OS host tests passed (standalone build)\n");
#endif
	return 0;
}
