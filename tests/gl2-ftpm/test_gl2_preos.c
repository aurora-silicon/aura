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

		/* With GL2_FTPM_HW_FLAG_UID1_LOCKED set, VERSION advertises GL2_PT_FEAT_HIBERNATE */
		st->hw_root_flags = GL2_FTPM_HW_FLAG_UID1_LOCKED;
		vr = gl2_ftpm_dispatch((uintptr_t)carveout, GL2_PT_OP_VERSION,
				       0, 0, 0, 0, 0, ctx);
		assert(vr.rc > 0 && (vr.val & GL2_PT_FEAT_HIBERNATE) != 0ULL);
	}
	printf("GL2 pre-OS host tests passed (ptmon build)\n");
#else
	printf("GL2 pre-OS host tests passed (standalone build)\n");
#endif
	return 0;
}
