/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Standalone host unit tests for the GL2 page-table monitor validation core
 * (src/gl2_pt_core.c + src/gl2_ptmon_abi.h). Zero dependency on fTPM code.
 */

#define _POSIX_C_SOURCE 200809L

#include <assert.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gl2_pt_core.h"

#define TEST_RAM_BASE		0x100000000ULL
#define TEST_RAM_PAGES		6144ULL
#define TEST_RAM_SIZE		(TEST_RAM_PAGES << GL2_PT_PAGE_SHIFT) /* 96 MiB */
#define TEST_MON_ASID		0xFFFFU

#define SPRR_SET(slot, nib)	(((uint64_t)(nib) & 0xFULL) << ((slot) * 4U))

/*
 * Test SPRR_PERM_EL1 table (validator is independent of unlocked SPRR_PERM_EL0):
 *   slot 0  (0000): EL0_GLrx  (4)  -> CODE (G:RX, N:--)
 *   slot 1  (0001): EL0_GLrw (12)  -> STATE/STACKS/FT (G:RW, N:--)
 *   slot 3  (0011): ELrw_GLrw(15)  -> Kernel RW / MAILBOX (G:RW, N:RW)
 *   slot 6  (0110): ELx_GLr   (9)  -> AP_EL0 + kernel X (W+X conflict test!)
 *   slot 7  (0111): ELr_GLr  (10)  -> User RW (AP_EL0=1)
 *   slot 8  (1000): ELr_GLrw (14)  -> PT / RO_VIEW (G:RW, N:RO)
 *   slot 10 (1010): ELrx_GL0  (1)  -> Kernel RX (G:--, N:RX)
 *   slot 11 (1011): ELr_GLr  (10)  -> Kernel RO (G:R, N:RO)
 *   slot 15 (1111): ELr_GLr  (10)  -> User RO (AP_EL0=1: conservatively writable!)
 */
static const uint64_t TEST_SPRR_EL1 =
	SPRR_SET(0, 4) |
	SPRR_SET(1, 12) |
	SPRR_SET(3, 15) |
	SPRR_SET(6, 9) |
	SPRR_SET(7, 10) |
	SPRR_SET(8, 14) |
	SPRR_SET(10, 1) |
	SPRR_SET(11, 10) |
	SPRR_SET(15, 10);

#define PTE_SLOT0_GL_RX		(0ULL)
#define PTE_SLOT1_GL_RW		(GL2_PTE_PXN)
#define PTE_SLOT3_KRW		(GL2_PTE_UXN | GL2_PTE_PXN)
#define PTE_SLOT6_WX_CONFLICT	(GL2_PTE_AP_EL0 | GL2_PTE_UXN)
#define PTE_SLOT7_URW		(GL2_PTE_AP_EL0 | GL2_PTE_UXN | GL2_PTE_PXN)
#define PTE_SLOT8_KRO_GLRW	(GL2_PTE_AP_RO)
#define PTE_SLOT10_KRX		(GL2_PTE_AP_RO | GL2_PTE_UXN)
#define PTE_SLOT11_KRO		(GL2_PTE_AP_RO | GL2_PTE_UXN | GL2_PTE_PXN)
#define PTE_SLOT15_URO		(GL2_PTE_AP_RO | GL2_PTE_AP_EL0 | GL2_PTE_UXN | GL2_PTE_PXN)
#define PTE_AF			(1ULL << 10)

static uint64_t mk_table_pte(uint64_t child_pa)
{
	return (child_pa & GL2_PTE_OA_MASK) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
}

static uint64_t mk_l3_pte(uint64_t pa, uint64_t perm_bits)
{
	return (pa & GL2_PTE_OA_MASK) | perm_bits | PTE_AF |
	       GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
}

static uint64_t mk_l2_blk_pte(uint64_t pa, uint64_t perm_bits)
{
	return (pa & GL2_PTE_L2_BLOCK_OA_MASK) | perm_bits | PTE_AF | GL2_PTE_VALID;
}

struct test_env {
	struct gl2_pt_state pt;
	uint8_t *ram;
	uint64_t *frames;
	uint64_t tlbi_count;
	uint64_t last_ttbr0;
	uint64_t last_ttbr1;
	uint64_t last_tcr;
	uint64_t last_sctlr;
	uint64_t last_mair;
	uint64_t last_hcr;
	uint64_t last_vttbr;
	uint64_t last_vtcr;
	uint64_t last_s2_tlbi_vttbr;
	uint64_t last_s2_tlbi_op;
	uint64_t last_s2_tlbi_arg0;
	uint64_t last_s2_tlbi_arg1;
	uint64_t ttbr0_writes;
	uint64_t ttbr1_writes;
	uint64_t tcr_writes;
	uint64_t sctlr_writes;
	uint64_t mair_writes;
	uint64_t hcr_writes;
	uint64_t vttbr_writes;
	uint64_t vtcr_writes;
	uint64_t s2_tlbi_calls;
	uint64_t arm_hw_calls;
};

static void host_tlbi_all(void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->tlbi_count++;
}

static void host_write_ttbr0(uint64_t ttbr0, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_ttbr0 = ttbr0;
	env->ttbr0_writes++;
}

static void host_write_ttbr1(uint64_t ttbr1, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_ttbr1 = ttbr1;
	env->ttbr1_writes++;
}

static void host_write_tcr(uint64_t tcr, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_tcr = tcr;
	env->tcr_writes++;
}

static void host_write_sctlr(uint64_t sctlr, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_sctlr = sctlr;
	env->sctlr_writes++;
}

static void host_write_mair(uint64_t mair, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_mair = mair;
	env->mair_writes++;
}

static void host_write_hcr(uint64_t hcr, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_hcr = hcr;
	env->hcr_writes++;
}

static void host_write_vttbr(uint64_t vttbr, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_vttbr = vttbr;
	env->vttbr_writes++;
}

static void host_write_vtcr(uint64_t vtcr, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_vtcr = vtcr;
	env->vtcr_writes++;
}

static void host_s2_tlbi(uint64_t vttbr, uint64_t tlbi_op,
			 uint64_t arg0, uint64_t arg1, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_s2_tlbi_vttbr = vttbr;
	env->last_s2_tlbi_op = tlbi_op;
	env->last_s2_tlbi_arg0 = arg0;
	env->last_s2_tlbi_arg1 = arg1;
	env->s2_tlbi_calls++;
}

static void host_arm_hw(void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->arm_hw_calls++;
}

static const struct gl2_pt_host_ops TEST_HOST_OPS = {
	.tlbi_all = host_tlbi_all,
	.write_ttbr0 = host_write_ttbr0,
	.write_ttbr1 = host_write_ttbr1,
	.write_tcr = host_write_tcr,
	.write_sctlr = host_write_sctlr,
	.write_mair = host_write_mair,
	.write_hcr = host_write_hcr,
	.write_vttbr = host_write_vttbr,
	.write_vtcr = host_write_vtcr,
	.s2_tlbi = host_s2_tlbi,
};

/* Valid baseline VHE host registers (16 KiB TG0/TG1, 48-bit VA, EPD0=1, ASID in TTBR0) */
static struct gl2_pt_arm_regs make_valid_host_regs(uint64_t kernel_root_pa, bool asid_in_ttbr1)
{
	struct gl2_pt_arm_regs r;

	memset(&r, 0, sizeof(r));
	r.tcr_el1 = 16ULL | GL2_TCR_EPD0 | GL2_TCR_TG0_16K |
		    (16ULL << GL2_TCR_T1SZ_SHIFT) | GL2_TCR_TG1_16K |
		    (asid_in_ttbr1 ? GL2_TCR_A1 : 0ULL) |
		    (5ULL << 32) | (1ULL << 36); /* IPS=48b, AS=16b */
	r.sctlr_el1 = GL2_SCTLR_M | GL2_SCTLR_C | (1ULL << 12) | (1ULL << 23); /* M|C|I|SPAN */
	r.mair_el1 = 0x000000BB0400FF44ULL;
	r.hcr_el2 = GL2_HCR_E2H | GL2_HCR_TGE | (1ULL << 31); /* E2H|TGE|RW */
	r.ttbr0_el1 = 0ULL;
	r.ttbr1_el1 = kernel_root_pa;
	r.sprr_perm_el1 = TEST_SPRR_EL1;
	r.sprr_el1_locked = 1U;
	return r;
}

static uint64_t mk_s2_l3_pte(uint64_t pa, bool read, bool write, bool dbm)
{
	return (pa & GL2_PTE_OA_MASK) |
	       (read ? GL2_S2PTE_READ : 0ULL) |
	       (write ? GL2_S2PTE_WRITE : 0ULL) |
	       (dbm ? GL2_PTE_DBM : 0ULL) |
	       PTE_AF | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
}

static uint64_t mk_s2_l2_blk_pte(uint64_t pa, bool read, bool write)
{
	return (pa & GL2_PTE_L2_BLOCK_OA_MASK) |
	       (read ? GL2_S2PTE_READ : 0ULL) |
	       (write ? GL2_S2PTE_WRITE : 0ULL) |
	       PTE_AF | GL2_PTE_VALID;
}

/* Valid 16 KiB Stage-2 VTCR_EL2 for a single non-concatenated root at level 0..3 */
static uint64_t mk_valid_vtcr(uint32_t level, uint32_t t0sz)
{
	static const uint64_t lvl_to_sl0[4] = { 2ULL, 1ULL, 0ULL, 3ULL };

	return (uint64_t)t0sz |
	       (lvl_to_sl0[level] << GL2_VTCR_SL0_SHIFT) |
	       GL2_VTCR_TG0_16K |
	       (5ULL << GL2_VTCR_PS_SHIFT) | /* 48-bit PS */
	       (1ULL << 19) | (1ULL << 31);  /* 16-bit VMID, RES1 */
}

static uint64_t pfn_pa(uint64_t pfn)
{
	return TEST_RAM_BASE + (pfn << GL2_PT_PAGE_SHIFT);
}

static uint64_t *pfn_va(struct test_env *env, uint64_t pfn)
{
	return (uint64_t *)(env->ram + (pfn << GL2_PT_PAGE_SHIFT));
}

static void *alloc_page_aligned(size_t size)
{
	void *p = NULL;
	int rc = posix_memalign(&p, GL2_PT_PAGE_SIZE, size);

	assert(rc == 0 && p != NULL);
	memset(p, 0, size);
	return p;
}

/*
 * Standard test memory reservation inside synthetic RAM:
 *   PFN 0..20  : 336 KiB monitor carveout (CODE 0..3, STATE 4..7, RO_VIEW 8..11,
 *                MAILBOX 12 [ORDINARY], STACKS 13..20)
 *   PFN 21..23 : frame table (48 KiB = 3 pages)
 *   PFN 24..27 : monitor-owned TTBR0 table pages (4 pages)
 */
static void make_standard_boot(struct test_env *env, struct gl2_pt_boot_info *boot)
{
	memset(boot, 0, sizeof(*boot));
	boot->ram_base = TEST_RAM_BASE;
	boot->ram_size = TEST_RAM_SIZE;
	boot->carveout_pa = pfn_pa(0);
	boot->carveout_size = GL2_MON_WIN_TOTAL_SIZE; /* 21 pages: PFN 0..20 */
	boot->frame_table_pa = pfn_pa(21);
	boot->frame_table_size = gl2_pt_frame_table_bytes(TEST_RAM_SIZE); /* 3 pages: 21..23 */
	boot->frame_count = TEST_RAM_PAGES;
	boot->user_root_level = 0;
	boot->kernel_root_level = 0;
	boot->mon_ttbr0_pa = pfn_pa(24);
	boot->mon_ttbr0_size = 4ULL << GL2_PT_PAGE_SHIFT; /* PFN 24..27 */
	boot->mon_phys_va_base = (uint64_t)(uintptr_t)env->ram;
	boot->mon_ft_va_base = (uint64_t)(uintptr_t)env->frames;
	boot->mon_asid = TEST_MON_ASID;
}

static void mark_standard_monitor_frames(struct test_env *env)
{
	/* CODE (0..3), STATE (4..7), RO_VIEW (8..11): MONITOR; MAILBOX (12): ORDINARY; STACKS (13..20): MONITOR */
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(0), 12ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(13), 8ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
	/* Frame table (21..23) + monitor TTBR0 tables (24..27): MONITOR */
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(21),
					 gl2_pt_frame_table_bytes(TEST_RAM_SIZE)) == GL2_PT_OK);
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(24), 4ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
}

static void env_init_pre_activate(struct test_env *env)
{
	struct gl2_pt_boot_info boot;

	memset(env, 0, sizeof(*env));
	env->ram = alloc_page_aligned(TEST_RAM_SIZE);
	env->frames = alloc_page_aligned((size_t)gl2_pt_frame_table_bytes(TEST_RAM_SIZE));
	make_standard_boot(env, &boot);

	assert(gl2_pt_init_boot(&env->pt, &boot) == GL2_PT_OK);
	env->pt.host_ops = &TEST_HOST_OPS;
	env->pt.host_opaque = env;
	mark_standard_monitor_frames(env);
}

static void env_init(struct test_env *env)
{
	struct gl2_pt_boot_info boot;

	memset(env, 0, sizeof(*env));
	env->ram = alloc_page_aligned(TEST_RAM_SIZE);
	env->frames = alloc_page_aligned((size_t)gl2_pt_frame_table_bytes(TEST_RAM_SIZE));
	make_standard_boot(env, &boot);

	assert(gl2_pt_init_state(&env->pt, &boot, TEST_SPRR_EL1) == GL2_PT_OK);
	env->pt.host_ops = &TEST_HOST_OPS;
	env->pt.host_opaque = env;
	mark_standard_monitor_frames(env);
}

static void env_destroy(struct test_env *env)
{
	free(env->frames);
	free(env->ram);
	memset(env, 0, sizeof(*env));
}

/* Populate L3 entries [0..20] with the valid 336 KiB monitor window mapping */
static void map_valid_monitor_window(struct test_env *env, uint64_t pfn_l3, uint32_t base_idx)
{
	uint64_t *l3 = pfn_va(env, pfn_l3);

	for (uint32_t i = 0; i < 4; i++)
		l3[base_idx + i] = mk_l3_pte(pfn_pa(i), PTE_SLOT0_GL_RX);          /* CODE */
	for (uint32_t i = 4; i < 8; i++)
		l3[base_idx + i] = mk_l3_pte(pfn_pa(i), PTE_SLOT1_GL_RW);          /* STATE */
	for (uint32_t i = 8; i < 12; i++)
		l3[base_idx + i] = mk_l3_pte(pfn_pa(i), PTE_SLOT8_KRO_GLRW);       /* RO_VIEW */
	l3[base_idx + 12] = mk_l3_pte(pfn_pa(12), PTE_SLOT3_KRW);                  /* MAILBOX */
	for (uint32_t i = 13; i < 21; i++)
		l3[base_idx + i] = mk_l3_pte(pfn_pa(i), PTE_SLOT1_GL_RW);          /* STACKS */
}

/* --- Finding 1 + 3 + 8: Monitor TTBR0, frozen window, shrunk SET_LAYOUT, PARK --- */

struct park_thread_arg {
	struct gl2_pt_state *pt;
	uint32_t cpu_id;
	int64_t rc;
};

static void *park_worker(void *opaque)
{
	struct park_thread_arg *arg = (struct park_thread_arg *)opaque;

	arg->rc = gl2_pt_park(arg->pt, arg->cpu_id);
	return NULL;
}

static void test_finding1_frozen_window_and_finding3_parking(void)
{
	struct test_env env;
	uint64_t feat = 0, val = 0;

	/* Unreserved stub state: READY=0, MON_TTBR0=0, SET_LAYOUT=-ENOSYS */
	memset(&env, 0, sizeof(env));
	env.ram = alloc_page_aligned(TEST_RAM_SIZE);
	env.frames = alloc_page_aligned((size_t)gl2_pt_frame_table_bytes(TEST_RAM_SIZE));
	struct gl2_pt_boot_info stub_boot;

	memset(&stub_boot, 0, sizeof(stub_boot));
	stub_boot.ram_base = TEST_RAM_BASE;
	stub_boot.ram_size = TEST_RAM_SIZE;
	stub_boot.frame_count = TEST_RAM_PAGES;
	stub_boot.mon_asid = TEST_MON_ASID;
	assert(gl2_pt_init_boot(&env.pt, &stub_boot) == GL2_PT_OK);
	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & (GL2_PT_FEAT_READY | GL2_PT_FEAT_ACTIVE | GL2_PT_FEAT_MON_TTBR0)) == 0);
	assert((feat & (GL2_PT_FEAT_EXEC_REVOKE | GL2_PT_FEAT_PARK)) ==
	       (GL2_PT_FEAT_EXEC_REVOKE | GL2_PT_FEAT_PARK));
	assert(gl2_pt_set_layout(&env.pt, 0, TEST_SPRR_EL1) == GL2_PT_ERR_NOSYS);
	env_destroy(&env);

	/* Full pre-activation state with monitor-owned TTBR0 */
	env_init_pre_activate(&env);
	assert(gl2_pt_version(&env.pt, 0, &feat) == (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_READY) != 0);
	assert((feat & GL2_PT_FEAT_MON_TTBR0) != 0);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MON_ASID, &val) == GL2_PT_OK &&
	       val == TEST_MON_ASID);

	const uint64_t pfn_l0 = 40;
	const uint64_t pfn_l1 = 41;
	const uint64_t pfn_l2 = 42;
	const uint64_t pfn_l3_mon = 43;
	const uint64_t pfn_l3_sib = 44;
	const uint64_t pfn_ord = 45;
	const uint64_t pfn_batch = 46;
	const uint64_t mon_va = 0xFFFF000000000000ULL + (10ULL << GL2_PT_PAGE_SHIFT);

	/* ADOPT fails before SET_LAYOUT */
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL, mon_va) == GL2_PT_ERR_IO);

	/* SET_LAYOUT rejects unknown flags, accepts clean layout_flags (no VAs!) */
	assert(gl2_pt_set_layout(&env.pt, 1ULL << 10, TEST_SPRR_EL1) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_layout(&env.pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);

	/* Build kernel tree mapping the 21-page monitor window at mon_va (L0[0]->L1[0]->L2[0]->L3[10..30]) */
	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3_mon));
	map_valid_monitor_window(&env, pfn_l3_mon, 10);

	/* Tamper STATE permission (N:RW instead of N:--): activation MUST refuse! */
	pfn_va(&env, pfn_l3_mon)[14] = mk_l3_pte(pfn_pa(4), PTE_SLOT3_KRW);
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
					 mon_va) == GL2_PT_ERR_ACCES);
	assert(env.pt.active == 0 && env.frames[pfn_l0] == 0);
	pfn_va(&env, pfn_l3_mon)[14] = mk_l3_pte(pfn_pa(4), PTE_SLOT1_GL_RW);

	/* Finding 3: Register CPU 0 and CPU 1; activation MUST fail (-EBUSY) while CPU 1 is unparked */
	gl2_pt_register_cpu(&env.pt, 0);
	gl2_pt_register_cpu(&env.pt, 1);
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
					 mon_va) == GL2_PT_ERR_BUSY);

	/* Park CPU 1 on a worker thread, fail activation once -> CPU 1 wakes with -EAGAIN */
	pthread_t thr;
	struct park_thread_arg pa = { .pt = &env.pt, .cpu_id = 1, .rc = -999 };

	assert(pthread_create(&thr, NULL, park_worker, &pa) == 0);
	while ((__atomic_load_n(&env.pt.parked_cpu_mask, __ATOMIC_ACQUIRE) & (1U << 1)) == 0)
		;
	/* Force a Pass 2 failure (no ALLOW_MONITOR_GL) -> CPU 1 must wake with -EAGAIN */
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT,
					 mon_va) == GL2_PT_ERR_ACCES);
	assert(pthread_join(thr, NULL) == 0);
	assert(pa.rc == GL2_PT_ERR_AGAIN);
	assert(env.frames[pfn_l0] == 0);

	/* Park CPU 1 again, succeed activation -> CPU 1 wakes with GL2_PT_OK */
	pa.rc = -999;
	assert(pthread_create(&thr, NULL, park_worker, &pa) == 0);
	while ((__atomic_load_n(&env.pt.parked_cpu_mask, __ATOMIC_ACQUIRE) & (1U << 1)) == 0)
		;
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
					 mon_va) == GL2_PT_OK);
	assert(pthread_join(thr, NULL) == 0);
	assert(pa.rc == GL2_PT_OK);
	assert(env.pt.active == 1);

	/* Post-activation ADOPT and PARK and SET_LAYOUT are all forbidden (-EBUSY) */
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL, mon_va) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_park(&env.pt, 1) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_set_layout(&env.pt, 0, TEST_SPRR_EL1) == GL2_PT_ERR_BUSY);

	/* Finding 1b: L3 page mapping monitor window is GL2_FR_FROZEN; no slot in it can be edited */
	assert(gl2_fr_is_frozen(env.frames[pfn_l3_mon]));
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3_mon), 14,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT1_GL_RW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3_mon), 100,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	uint64_t old = 0;

	assert(gl2_pt_xchg_entry(&env.pt, 0, pfn_pa(pfn_l3_mon), 100, 0, 3, &old) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_l3_mon), 100, 0, 0, 3, &old) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3_mon), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_ACCES);

	/* Ancestor path slots (L0[0], L1[0], L2[0]) are frozen across write/cmpxchg/batch */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3_sib), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 0, 0, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l1), 0, 0, 1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0,
				  mk_table_pte(pfn_pa(pfn_l3_sib)), 2) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_l2), 0,
				    mk_table_pte(pfn_pa(pfn_l3_mon)), 0, 2, &old) ==
	       GL2_PT_ERR_ACCES);

	struct gl2_pt_batch_entry *b = (struct gl2_pt_batch_entry *)pfn_va(&env, pfn_batch);
	uint64_t fail_idx = 999;

	b[0] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_l2), mk_table_pte(pfn_pa(pfn_l3_sib)), 1, 2 };
	b[1] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_l2), 0, 0, 2 }; /* frozen path slot! */
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 2, 0, &fail_idx) ==
	       GL2_PT_ERR_ACCES);
	assert(fail_idx == 1 && pfn_va(&env, pfn_l2)[1] == 0);

	/* Non-frozen sibling slot L2[1] in the same L2 table STILL WORKS (vmalloc stays functional) */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 1,
				  mk_table_pte(pfn_pa(pfn_l3_sib)), 2) == GL2_PT_OK);

	env_destroy(&env);
}

/* --- Finding 2: Abort mid-ADOPT rolls back Pass 1 tables + Pass 2 leaf refs --- */

static void test_finding2_adopt_abort_rollback(void)
{
	struct test_env env;

	env_init_pre_activate(&env);
	assert(gl2_pt_set_layout(&env.pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);

	const uint64_t pfn_l0 = 50;
	const uint64_t pfn_l1 = 51;
	const uint64_t pfn_l2 = 52;
	const uint64_t pfn_l3 = 53;
	const uint64_t pfn_data = 54;
	const uint64_t blk1_pa = pfn_pa(2048);

	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	pfn_va(&env, pfn_l2)[1] = mk_l2_blk_pte(blk1_pa, PTE_SLOT3_KRW);
	pfn_va(&env, pfn_l3)[0] = mk_l3_pte(pfn_pa(pfn_data), PTE_SLOT3_KRW);

	/*
	 * Simulate an exception occurring mid-Pass-2 after Pass 1 claimed all 4 tables
	 * (holding PT_LOCK | TYPE_LOCK) and Pass 2 already acquired both leaf entries.
	 */
	uint64_t claimed_l0 = gl2_fr_make(GL2_PT_FRAME_PT, 0, GL2_PT_ROOT_KERNEL, true, 0, 1, 0) |
			      GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK;
	uint64_t claimed_l1 = gl2_fr_make(GL2_PT_FRAME_PT, 1, GL2_PT_ROOT_KERNEL, false, 1, 1, 0) |
			      GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK;
	uint64_t claimed_l2 = gl2_fr_make(GL2_PT_FRAME_PT, 2, GL2_PT_ROOT_KERNEL, false, 1, 2, 0) |
			      GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK;
	uint64_t claimed_l3 = gl2_fr_make(GL2_PT_FRAME_PT, 3, GL2_PT_ROOT_KERNEL, false, 1, 1, 0) |
			      GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK;

	env.frames[pfn_l0] = claimed_l0;
	env.frames[pfn_l1] = claimed_l1;
	env.frames[pfn_l2] = claimed_l2;
	env.frames[pfn_l3] = claimed_l3;
	env.frames[pfn_data] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 1, 0, 0);
	for (uint64_t i = 0; i < GL2_PT_L2_BLOCK_PAGES; i++)
		env.frames[2048 + i] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 1, 0, 0);

	env.pt.adopt_lock = 1U;
	env.pt.cpus[0].adopt_in_progress = 1U;
	env.pt.cpus[0].adopt_root_pa = pfn_pa(pfn_l0);
	env.pt.cpus[0].adopt_root_level = 0U;
	env.pt.cpus[0].adopt_typed_count = 4ULL;
	env.pt.cpus[0].adopt_leaves_done = 2ULL; /* L3[0] + L2[1] block */

	uint32_t park_gen_before = env.pt.park_abort;

	gl2_pt_abort_cleanup(&env.pt, 0);

	assert(env.pt.adopt_lock == 0);
	assert(env.pt.cpus[0].adopt_in_progress == 0);
	assert(env.pt.park_abort == park_gen_before + 1U);
	assert(env.frames[pfn_l0] == 0 && env.frames[pfn_l1] == 0 &&
	       env.frames[pfn_l2] == 0 && env.frames[pfn_l3] == 0);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data]) == 0);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 0 && gl2_fr_ref_cnt(env.frames[4095]) == 0);

	/* Subsequent clean activation on the same tables succeeds */
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT,
					 0) == GL2_PT_OK);

	env_destroy(&env);
}

/* --- Finding 5: Table-descriptor attribute bits [63:59] rejected --- */

static void test_finding5_table_attr_bits_rejected(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l2 = 60;
	const uint64_t pfn_l3 = 61;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);

	/* Reject each of PXNTable[59], UXNTable[60], APTable[62:61], NSTable[63] */
	for (uint32_t bit = 59; bit <= 63; bit++) {
		uint64_t bad_tbl = mk_table_pte(pfn_pa(pfn_l3)) | (1ULL << bit);

		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, bad_tbl, 2) ==
		       GL2_PT_ERR_INVAL);
	}
	assert(gl2_fr_ref_cnt(env.frames[pfn_l3]) == 0);

	/* Software-defined table bits [11:2] and [58:52] still pass through untouched */
	uint64_t sw_tbl = mk_table_pte(pfn_pa(pfn_l3)) | (0x3FFULL << 2) | (0x7FULL << 52);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, sw_tbl, 2) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_l2)[0] == sw_tbl);
	env_destroy(&env);

	/* Also rejected during ADOPT Pass 1 with full rollback */
	env_init_pre_activate(&env);
	assert(gl2_pt_set_layout(&env.pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);
	pfn_va(&env, 60)[0] = mk_table_pte(pfn_pa(61)) | (1ULL << 59); /* PXNTable */
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(60),
					 GL2_PT_ADOPT_KERNEL, 0) == GL2_PT_ERR_INVAL);
	assert(env.frames[60] == 0 && env.frames[61] == 0);
	env_destroy(&env);
}

/* --- Finding 6 + 8: KERNEL_EXEC -> ORDINARY demotion & release-leaf type invariant --- */

struct scan_cfg {
	uint32_t reject_word;
	uint64_t pages_scanned;
};

static int test_exec_scanner(uint64_t pa, const void *page_va, void *opaque)
{
	struct scan_cfg *cfg = (struct scan_cfg *)opaque;
	const uint32_t *insns = (const uint32_t *)page_va;

	(void)pa;
	cfg->pages_scanned++;
	if (cfg->reject_word != 0) {
		for (size_t i = 0; i < GL2_PT_PAGE_SIZE / sizeof(uint32_t); i++) {
			if (insns[i] == cfg->reject_word)
				return GL2_PT_ERR_ACCES;
		}
	}
	return 0;
}

static void test_finding6_exec_demotion_and_invariant(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l3 = 70;
	const uint64_t pfn_code = 72; /* 2 pages: 72, 73 */
	struct scan_cfg scan = { .reject_word = 0x00201400U, .pages_scanned = 0 };
	uint64_t failed_idx = 999;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);

	/* Fail closed without scanner */
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_code), 2, 0, NULL, NULL,
				   &failed_idx) == GL2_PT_ERR_NOSYS);

	/* Approve 2 pages */
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_code), 2, 0,
				   test_exec_scanner, &scan, &failed_idx) == GL2_PT_OK);
	assert(gl2_fr_type(env.frames[pfn_code]) == GL2_PT_FRAME_KERNEL_EXEC);

	/* Map page 0 as kernel-RX and kernel-RO */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 1,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_code]) == 1);

	/* Cannot demote while x_map_cnt > 0 (pins release_leaf current-type invariant!) */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_code), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_fr_type(env.frames[pfn_code]) == GL2_PT_FRAME_KERNEL_EXEC);

	/* Unmap kernel-RX (keeping kernel-RO) -> x_map_cnt == 0 -> demotion succeeds with TLBI */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_code]) == 0);
	uint64_t tlbi_before = env.tlbi_count;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_code), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);
	assert(env.tlbi_count == tlbi_before + 1);
	assert(gl2_fr_type(env.frames[pfn_code]) == GL2_PT_FRAME_ORDINARY);

	/* Now kernel-RX is refused, kernel-RW succeeds, and re-approval fails while RW mapped */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT10_KRX), 3) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_code]) == 1);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_code), 1, 0,
				   test_exec_scanner, &scan, &failed_idx) == GL2_PT_ERR_BUSY);

	/* Unmap RW -> w_map_cnt drops to 0 -> re-approval succeeds cleanly */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_code]) == 0);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_code), 1, 0,
				   test_exec_scanner, &scan, &failed_idx) == GL2_PT_OK);
	assert(gl2_fr_type(env.frames[pfn_code]) == GL2_PT_FRAME_KERNEL_EXEC);

	env_destroy(&env);
}

/* --- Finding 7: SPRR_PERM_EL0 independence (AP[1]=1 conservatively writable) --- */

static void test_finding7_sprr_el0_independence(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l3 = 80;
	const uint64_t pfn_pt_target = 81;
	const uint64_t pfn_exec = 82;
	const uint64_t pfn_ord = 83;
	struct scan_cfg scan = { .reject_word = 0, .pages_scanned = 0 };

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_pt_target), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_exec), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);

	/*
	 * Even on PTE_SLOT15_URO (AP_RO=1, AP_EL0=1: EL1 is RO, no EL0 register consulted),
	 * AP[1]==1 is treated as potentially user-writable regardless of SPRR_PERM_EL0:
	 *   - refused on PT and KERNEL_EXEC frames
	 *   - refused when combined with kernel-X (PTE_SLOT6_WX_CONFLICT)
	 *   - increments w_map_cnt on ORDINARY frames, blocking retype/approve until unmapped
	 */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_pt_target), PTE_SLOT15_URO), 3) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_exec), PTE_SLOT15_URO), 3) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_exec), PTE_SLOT6_WX_CONFLICT), 3) ==
	       GL2_PT_ERR_ACCES);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT15_URO), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 1);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_ord), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_ERR_BUSY);

	/* Unmapping user slot drops w_map_cnt to 0 -> retype succeeds */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);

	env_destroy(&env);
}

/* --- Core validation, L2 blocks, batches, xchg/cmpxchg, and Finding 8 ASID modes --- */

static void test_core_rules_blocks_batches_and_asid_modes(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l0 = 100;
	const uint64_t pfn_l1 = 101;
	const uint64_t pfn_l2 = 102;
	const uint64_t pfn_l3 = 103;
	const uint64_t pfn_t2 = 104;
	const uint64_t pfn_batch = 105;
	const uint64_t pfn_a = 106;
	const uint64_t pfn_b = 107;
	const uint64_t pfn_u1 = 108;
	const uint64_t pfn_u2 = 109;
	const uint64_t blk1_pa = pfn_pa(2048);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_t2), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u1), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u2), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);

	/* Link L0->L1->L2->L3 and verify cross-root rejection */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 0, mk_table_pte(pfn_pa(pfn_l1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l1), 0, mk_table_pte(pfn_pa(pfn_l2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, mk_table_pte(pfn_pa(pfn_l3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 1, mk_table_pte(pfn_pa(pfn_t2)), 2) ==
	       GL2_PT_ERR_ACCES);

	/* Software-defined bits pass through untouched on invalid and leaf PTEs */
	uint64_t sw_inv = 0xDEADCAFEBEEF0002ULL;

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, sw_inv, 3) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_l3)[0] == sw_inv && gl2_fr_valid_cnt(env.frames[pfn_l3]) == 0);

	uint64_t sw_leaf = mk_l3_pte(pfn_pa(pfn_a), PTE_SLOT3_KRW) |
			   (0x5ULL << 2) | (1ULL << 5) | (0x3ULL << 8) | (1ULL << 11) |
			   (1ULL << 50) | (0xFULL << 55) | (0xAULL << 59) | (1ULL << 63);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 1, sw_leaf, 3) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_l3)[1] == sw_leaf);

	/* Monitor frames (including mon_ttbr0 tables PFN 24..27) unmappable */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(24), PTE_SLOT1_GL_RW), 3) == GL2_PT_ERR_ACCES);

	/* L2 32 MiB block: valid all-ORDINARY, rollback if covering MONITOR */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 1,
				  mk_l2_blk_pte(pfn_pa(0), PTE_SLOT3_KRW), 2) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 1,
				  mk_l2_blk_pte(blk1_pa, PTE_SLOT3_KRW), 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 1 && gl2_fr_ref_cnt(env.frames[4095]) == 1);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 1, 0, 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 0 && gl2_fr_ref_cnt(env.frames[4095]) == 0);

	/* All-or-nothing batch failure + commit */
	struct gl2_pt_batch_entry *b = (struct gl2_pt_batch_entry *)pfn_va(&env, pfn_batch);
	uint64_t fail_idx = 999;

	b[0] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_t2), mk_l3_pte(pfn_pa(pfn_b), PTE_SLOT7_URW), 3, 3 };
	b[1] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_t2), mk_l3_pte(pfn_pa(0), PTE_SLOT7_URW), 4, 3 };
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 2, 0, &fail_idx) == GL2_PT_ERR_ACCES);
	assert(fail_idx == 1 && pfn_va(&env, pfn_t2)[3] == 0 && gl2_fr_ref_cnt(env.frames[pfn_b]) == 0);
	b[1] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_t2), mk_l3_pte(pfn_pa(pfn_b), PTE_SLOT11_KRO), 4, 3 };
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 2, 0, &fail_idx) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_b]) == 1 && gl2_fr_valid_cnt(env.frames[pfn_t2]) == 2);

	/* XCHG + CMPXCHG single-CPU semantics */
	uint64_t old = 0;
	uint64_t pte_ro = mk_l3_pte(pfn_pa(pfn_b), PTE_SLOT11_KRO) & ~PTE_AF;
	uint64_t pte_ro_af = pte_ro | PTE_AF;

	assert(gl2_pt_xchg_entry(&env.pt, 0, pfn_pa(pfn_l3), 5, pte_ro, 3, &old) == GL2_PT_OK);
	assert(old == 0);
	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_l3), 5, 0ULL, pte_ro_af, 3, &old) ==
	       GL2_PT_ERR_AGAIN);
	assert(old == pte_ro);
	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_l3), 5, pte_ro, pte_ro_af, 3, &old) ==
	       GL2_PT_OK);
	assert(old == pte_ro && pfn_va(&env, pfn_l3)[5] == pte_ro_af);

	/* Finding 8 & Round 3: SWITCH_USER_ROOT requires armed CPU, refuses mon_asid & CnP, single TTBR0 write by default */
	uint64_t caller_slot = 0x1234ULL;

	env.pt.kernel_root_pa = pfn_pa(pfn_l0);
	/* Before arming -> -EPERM */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), 42ULL, &caller_slot) ==
	       GL2_PT_ERR_PERM);
	assert(caller_slot == 0x1234ULL);

	struct gl2_pt_arm_regs host_regs = make_valid_host_regs(pfn_pa(pfn_l0), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &host_regs, host_arm_hw, &env) == GL2_PT_OK);

	/* Reserved mon_asid and out-of-range ASID (> 0xFFFF) refused */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), TEST_MON_ASID, &caller_slot) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), (1ULL << 16), &caller_slot) ==
	       GL2_PT_ERR_INVAL);
	assert(caller_slot == 0x1234ULL);

	/* Default (ASID in TTBR0, CnP=0): single register write, TTBR1 untouched */
	uint64_t ttbr1_cnt = env.ttbr1_writes;

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), 42ULL, &caller_slot) == GL2_PT_OK);
	assert(caller_slot == ((42ULL << 48) | pfn_pa(pfn_u1)));
	assert((caller_slot & 1ULL) == 0); /* CnP == 0 */
	assert(env.ttbr1_writes == ttbr1_cnt);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u1]) == 1);

	/* Optional ASID-in-TTBR1 mode: TTBR0 carries root_pa (CnP=0) and TTBR1 carries ASID|kernel_root_pa */
	env.pt.asid_in_ttbr1 = 1U;
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u2), TEST_MON_ASID, &caller_slot) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u2), 77ULL, &caller_slot) == GL2_PT_OK);
	assert(caller_slot == pfn_pa(pfn_u2));
	assert(env.last_ttbr1 == ((77ULL << 48) | pfn_pa(pfn_l0)));
	assert(gl2_fr_aux_cnt(env.frames[pfn_u1]) == 0 && gl2_fr_aux_cnt(env.frames[pfn_u2]) == 1);

	/* ASID 0 also updates TTBR1 in ASID-in-TTBR1 mode */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), 0ULL, &caller_slot) == GL2_PT_OK);
	assert(caller_slot == pfn_pa(pfn_u1) && env.last_ttbr1 == pfn_pa(pfn_l0));

	env_destroy(&env);
}

/* --- Round 3: Per-CPU arming and mediated register ops (TCR/SCTLR/MAIR/HCR) --- */

static void test_round3_arming_and_register_ops(void)
{
	struct test_env env;
	uint64_t feat = 0, val = 0;

	env_init(&env);

	/* Verify v1.2 features and policy-mask caps */
	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & (GL2_PT_FEAT_ARM_GXF | GL2_PT_FEAT_REG_OPS |
			GL2_PT_FEAT_STAGE2 | GL2_PT_FEAT_CPU_LIFECYCLE)) ==
	       (GL2_PT_FEAT_ARM_GXF | GL2_PT_FEAT_REG_OPS |
		GL2_PT_FEAT_STAGE2 | GL2_PT_FEAT_CPU_LIFECYCLE));
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_TCR_MUTABLE_MASK, &val) == GL2_PT_OK &&
	       val == GL2_PT_TCR_MUTABLE_MASK);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_SCTLR_MUTABLE_MASK, &val) == GL2_PT_OK &&
	       val == GL2_PT_SCTLR_MUTABLE_MASK);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_HCR_GUEST_MUST_SET, &val) == GL2_PT_OK &&
	       val == GL2_PT_HCR_GUEST_MUST_SET);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_HCR_GUEST_MUST_CLR, &val) == GL2_PT_OK &&
	       val == GL2_PT_HCR_GUEST_MUST_CLR);

	const uint64_t pfn_kroot = 120;
	const uint64_t pfn_uroot = 121;
	const uint64_t pfn_s2root = 122;
	const uint64_t pfn_req = 123;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_uroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2root), GL2_PT_FRAME_S2_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);

	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	uint64_t vtcr_l1 = mk_valid_vtcr(1, 24); /* 40-bit IPA, L1 single root */
	uint64_t guest_hcr = GL2_PT_HCR_GUEST_MUST_SET | (1ULL << 46); /* +FWB */
	uint64_t caller_tcr = base.tcr_el1;
	uint64_t caller_ttbr0 = 0;

	/* Every mediated op MUST refuse with -EPERM before CPU 0 is armed */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_uroot), 1, &caller_ttbr0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1, &caller_tcr) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_mair(&env.pt, 0, base.mair_el1) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_hcr(&env.pt, 0, base.hcr_el2) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2root), 0, vtcr_l1) == GL2_PT_ERR_PERM);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2root), 0, vtcr_l1, guest_hcr) == GL2_PT_ERR_PERM);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, 0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2root), 0, GL2_PT_S2_TLBI_VMALLS12, 0, 0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_ERR_PERM);

	/* ARM_CPU negative checks */
	struct gl2_pt_arm_regs bad = base;

	bad.sprr_el1_locked = 0;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_PERM);
	bad = base;
	bad.ttbr1_el1 = pfn_pa(pfn_uroot);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	bad = base;
	bad.ttbr0_el1 = ((uint64_t)TEST_MON_ASID) << 48;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	bad = base;
	bad.tcr_el1 &= ~GL2_TCR_EPD0;
	bad.ttbr0_el1 = pfn_pa(150); /* untyped frame with EPD0=0 */
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_arm_cpu(&env.pt, 0, GL2_PT_ARM_REARM, &base, host_arm_hw, &env) == GL2_PT_ERR_INVAL);
	assert(env.arm_hw_calls == 0);

	/* Arm CPU 0 -> captures baseline, clears VTTBR, invokes arm_hw_fn */
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(env.arm_hw_calls == 1 && env.last_vttbr == 0 && env.vttbr_writes == 1);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_ARMED);
	assert((env.pt.armed_cpu_mask & 1U) == 1U);

	/* Arming twice MUST fail with -EBUSY */
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_arm_cpu(&env.pt, 0, GL2_PT_ARM_REARM, &base, host_arm_hw, &env) == GL2_PT_ERR_BUSY);
	assert(env.arm_hw_calls == 1);

	/* Secondary CPU 1 baseline mismatch refused; matching baseline succeeds */
	bad = base;
	bad.mair_el1 ^= 1ULL;
	assert(gl2_pt_arm_cpu(&env.pt, 1, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_arm_cpu(&env.pt, 1, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(env.pt.cpus[1].cpu_state == GL2_PT_CPU_ARMED);

	/* SET_TCR: cannot clear EPD0 without active user root; mutable T0SZ while EPD0=1 ok */
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 & ~GL2_TCR_EPD0, &caller_tcr) == GL2_PT_ERR_ACCES);
	uint64_t tcr_epd0_t24 = (base.tcr_el1 & ~GL2_TCR_T0SZ_MASK) | 24ULL;

	assert(gl2_pt_set_tcr(&env.pt, 0, tcr_epd0_t24, &caller_tcr) == GL2_PT_OK);
	assert(caller_tcr == tcr_epd0_t24);

	/* Switch to user root, then EPD0=0 requires T0SZ == 16 for L0 user_root_level (prevents level confusion!) */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_uroot), 5, &caller_ttbr0) == GL2_PT_OK);
	assert(gl2_pt_set_tcr(&env.pt, 0, tcr_epd0_t24 & ~GL2_TCR_EPD0, &caller_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 & ~GL2_TCR_EPD0, &caller_tcr) == GL2_PT_OK);
	assert(caller_tcr == (base.tcr_el1 & ~GL2_TCR_EPD0));
	/* Immutable TCR bits refused */
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 | GL2_TCR_A1, &caller_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 | GL2_TCR_EPD1, &caller_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 | GL2_TCR_DS, &caller_tcr) == GL2_PT_ERR_ACCES);

	/* SET_SCTLR: mutable PAC/BTI/MTE/DSSBS bits allowed; M/C/WXN refused */
	uint64_t sctlr_mut = base.sctlr_el1 ^ GL2_PT_SCTLR_MUTABLE_MASK;

	assert(gl2_pt_set_sctlr(&env.pt, 0, sctlr_mut) == GL2_PT_OK && env.last_sctlr == sctlr_mut);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 & ~GL2_SCTLR_M) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 & ~GL2_SCTLR_C) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 | (1ULL << 19)) == GL2_PT_ERR_ACCES); /* WXN */

	/* SET_MAIR: only exact baseline allowed */
	assert(gl2_pt_set_mair(&env.pt, 0, base.mair_el1) == GL2_PT_OK && env.last_mair == base.mair_el1);
	assert(gl2_pt_set_mair(&env.pt, 0, base.mair_el1 ^ 0xFFULL) == GL2_PT_ERR_ACCES);

	/* SET_HCR: guest HCR refused without active S2 root */
	assert(gl2_pt_set_hcr(&env.pt, 0, guest_hcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2root), (3ULL << 48), vtcr_l1) == GL2_PT_OK);

	/* Dropping ANY required bit in HCR_GUEST_MUST_SET MUST fail */
	for (uint32_t b = 0; b < 64; b++) {
		if (GL2_PT_HCR_GUEST_MUST_SET & (1ULL << b)) {
			assert(gl2_pt_set_hcr(&env.pt, 0, guest_hcr & ~(1ULL << b)) ==
			       GL2_PT_ERR_ACCES);
		}
	}
	/* Setting ANY forbidden bit in HCR_GUEST_MUST_CLR MUST fail */
	for (uint32_t b = 0; b < 64; b++) {
		if (GL2_PT_HCR_GUEST_MUST_CLR & (1ULL << b)) {
			assert(gl2_pt_set_hcr(&env.pt, 0, guest_hcr | (1ULL << b)) ==
			       GL2_PT_ERR_ACCES);
		}
	}

	/* Valid guest HCR succeeds; restoring host HCR clears in_guest_ctx */
	assert(gl2_pt_set_hcr(&env.pt, 0, guest_hcr) == GL2_PT_OK);
	assert(env.last_hcr == guest_hcr && env.pt.cpus[0].in_guest_ctx == 1);
	assert(gl2_pt_set_hcr(&env.pt, 0, base.hcr_el2) == GL2_PT_OK);
	assert(env.last_hcr == base.hcr_el2 && env.pt.cpus[0].in_guest_ctx == 0);

	env_destroy(&env);
}

/* --- Round 3: Stage-2 tables, VTCR/VTTBR, ENTER/LEAVE_GUEST_CTX, STAGE2_TLBI --- */

static void test_round3_stage2_and_guest_world_switch(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_kroot = 130;
	const uint64_t pfn_kl3 = 131;
	const uint64_t pfn_s2_l1 = 132;
	const uint64_t pfn_s2_l2 = 133;
	const uint64_t pfn_s2_l3 = 134;
	const uint64_t pfn_s2_nonroot = 135;
	const uint64_t pfn_ord = 136;
	const uint64_t pfn_exec = 137;
	const uint64_t pfn_batch = 138;
	const uint64_t blk1_pa = pfn_pa(2048);
	struct scan_cfg scan = { .reject_word = 0, .pages_scanned = 0 };

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_exec), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);

	/* S2_PT retype rejects RETYPE_KERNEL, accepts IS_ROOT or 0 */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_l1), GL2_PT_FRAME_S2_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_l1), GL2_PT_FRAME_S2_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_l2), GL2_PT_FRAME_S2_PT, 2, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_l3), GL2_PT_FRAME_S2_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_nonroot), GL2_PT_FRAME_S2_PT, 1, 0) == GL2_PT_OK);

	/* Stage-1 leaf cannot map S2_PT writable or executable (RO ok) */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pfn_pa(pfn_s2_l3), PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pfn_pa(pfn_s2_l3), PTE_SLOT10_KRX), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pfn_pa(pfn_s2_l3), PTE_SLOT11_KRO), 3) == GL2_PT_OK);

	/* Stage-2 hierarchy links S2_PT -> S2_PT; cross-link to Stage-1 PT refused */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l1), 0,
				  mk_table_pte(pfn_pa(pfn_s2_l2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l2), 0,
				  mk_table_pte(pfn_pa(pfn_s2_l3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l2), 1,
				  mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_ERR_ACCES);

	/* Stage-2 leaf rules: MONITOR never mappable (even RO!) */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 0,
				  mk_s2_l3_pte(pfn_pa(0), true, false, false), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 0,
				  mk_s2_l3_pte(pfn_pa(4), true, true, false), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 0,
				  mk_s2_l3_pte(pfn_pa(21), true, false, false), 3) == GL2_PT_ERR_ACCES);

	/* Stage-2 leaf never maps PT, S2_PT, or KERNEL_EXEC writable (S2AP[2] or DBM) */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 1,
				  mk_s2_l3_pte(pfn_pa(pfn_kl3), true, true, false), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 1,
				  mk_s2_l3_pte(pfn_pa(pfn_s2_l3), true, false, true), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 1,
				  mk_s2_l3_pte(pfn_pa(pfn_exec), true, true, false), 3) == GL2_PT_ERR_ACCES);
	/* Read-only Stage-2 on non-monitor with guest execute bits allowed */
	uint64_t s2_ro_exec = mk_s2_l3_pte(pfn_pa(pfn_exec), true, false, false) | (0ULL << 53);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 1, s2_ro_exec, 3) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_s2_l3)[1] == s2_ro_exec);

	/* Stage-2 writable on ORDINARY takes w_map_cnt -> blocks RETYPE & APPROVE_EXEC */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 2,
				  mk_s2_l3_pte(pfn_pa(pfn_ord), true, true, false), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 1);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_ord), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 2, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0);

	/* Stage-2 L2 32 MiB block: rejects MONITOR, accepts all-ORDINARY with refcount + release */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l2), 2,
				  mk_s2_l2_blk_pte(pfn_pa(0), true, false), 2) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l2), 2,
				  mk_s2_l2_blk_pte(blk1_pa, true, true), 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 1 && gl2_fr_ref_cnt(env.frames[4095]) == 1);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l2), 2, 0, 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 0 && gl2_fr_ref_cnt(env.frames[4095]) == 0);

	/* Stage-2 WRITE_BATCH rollback + commit */
	struct gl2_pt_batch_entry *b = (struct gl2_pt_batch_entry *)pfn_va(&env, pfn_batch);
	uint64_t fail_idx = 999;

	b[0] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_s2_l3),
					    mk_s2_l3_pte(pfn_pa(pfn_ord), true, true, false), 3, 3 };
	b[1] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_s2_l3),
					    mk_s2_l3_pte(pfn_pa(0), true, false, false), 4, 3 };
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 2, 0, &fail_idx) == GL2_PT_ERR_ACCES);
	assert(fail_idx == 1 && pfn_va(&env, pfn_s2_l3)[3] == 0 && gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0);
	b[1] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_s2_l3),
					    mk_s2_l3_pte(pfn_pa(pfn_ord), true, false, false), 4, 3 };
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 2, 0, &fail_idx) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 1);

	/* Arm CPU 0 and test VTCR validation, ENTER/LEAVE_GUEST_CTX, and STAGE2_TLBI */
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	uint64_t vtcr_l1 = mk_valid_vtcr(1, 24);
	uint64_t guest_hcr = GL2_PT_HCR_GUEST_MUST_SET;
	uint64_t vmid_meta = (9ULL << 48);

	/* Bad VTCR_EL2 cases: 4K granule, DS=1, SL2=1, PS=6, concatenated L1 (T0SZ=16), wrong root level */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 (vtcr_l1 & ~GL2_VTCR_TG0_MASK)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 vtcr_l1 | GL2_VTCR_DS) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 vtcr_l1 | GL2_VTCR_SL2) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 (vtcr_l1 & ~GL2_VTCR_PS_MASK) | (6ULL << GL2_VTCR_PS_SHIFT)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 mk_valid_vtcr(1, 16)) == GL2_PT_ERR_INVAL); /* concatenated L1 refused */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 mk_valid_vtcr(0, 16)) == GL2_PT_ERR_ACCES); /* L0 VTCR vs L1 root */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_nonroot), vmid_meta, vtcr_l1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_kroot), vmid_meta, vtcr_l1) == GL2_PT_ERR_ACCES);

	/* ENTER_GUEST_CTX: all-or-nothing on bad HCR */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta, vtcr_l1,
				      guest_hcr & ~GL2_HCR_VM) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 0 && env.pt.cpus[0].in_guest_ctx == 0);

	/* ENTER_GUEST_CTX success: writes VTCR + VTTBR + HCR in one call, pins root */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta, vtcr_l1,
				      guest_hcr) == GL2_PT_OK);
	assert(env.last_vtcr == vtcr_l1);
	assert(env.last_vttbr == (vmid_meta | pfn_pa(pfn_s2_l1)));
	assert(env.last_hcr == guest_hcr);
	assert(env.pt.cpus[0].in_guest_ctx == 1 && gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 1);
	/* Cannot unpin S2 root via SET_STAGE2(0) while in_guest_ctx */
	assert(gl2_pt_set_stage2(&env.pt, 0, 0, 0, 0) == GL2_PT_ERR_BUSY);

	/* LEAVE_GUEST_CTX(0) restores host HCR while keeping S2 root pinned */
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, 0) == GL2_PT_OK);
	assert(env.last_hcr == base.hcr_el2 && env.pt.cpus[0].in_guest_ctx == 0);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 1);

	/* LEAVE_GUEST_CTX(UNPIN_S2) clears VTTBR and unpins S2 root */
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, GL2_PT_LEAVE_UNPIN_S2) == GL2_PT_OK);
	assert(env.last_vttbr == 0 && gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 0);

	/* STAGE2_TLBI: VMALLS12, IPA, IPA_RANGE + negative cases */
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_VMALLS12, 0, 0) == GL2_PT_OK);
	assert(env.s2_tlbi_calls == 1 && env.last_s2_tlbi_vttbr == (vmid_meta | pfn_pa(pfn_s2_l1)));
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 0); /* transiently pinned & unpinned */

	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_IPA, 0x10000ULL,
				  GL2_PT_S2_TLBI_F_LEAF) == GL2_PT_OK);
	assert(env.s2_tlbi_calls == 2 && env.last_s2_tlbi_op == GL2_PT_S2_TLBI_IPA);

	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_IPA_RANGE, 0x10000ULL,
				  (GL2_PT_S2_TLBI_F_SKIP_S1 << 32) | 16ULL) == GL2_PT_OK);
	assert(env.s2_tlbi_calls == 3 && env.last_s2_tlbi_op == GL2_PT_S2_TLBI_IPA_RANGE);

	/* STAGE2_TLBI negative cases */
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_kroot), vmid_meta,
				  GL2_PT_S2_TLBI_VMALLS12, 0, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  99, 0, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_IPA_RANGE, 0x10000ULL, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_IPA_RANGE, 0x10000ULL,
				  GL2_PT_S2_TLBI_MAX_PAGES + 1U) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_IPA_RANGE, 0x10001ULL, 4) == GL2_PT_ERR_INVAL);

	env_destroy(&env);
}

/* --- Round 3: Per-CPU start requests, PREPARE_SLEEP, and reset-vector state machine --- */

static void test_round3_cpu_start_sleep_and_reset_lifecycle(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l0 = 160;
	const uint64_t pfn_l1 = 161;
	const uint64_t pfn_l2 = 162;
	const uint64_t pfn_l3 = 163;
	const uint64_t pfn_ktext = 164;
	const uint64_t pfn_data = 165;
	const uint64_t pfn_req = 166;
	const uint64_t pfn_uroot = 167;
	const uint64_t pfn_s2root = 168;
	const uint64_t entry_va = 0xFFFF000000000000ULL + (5ULL << GL2_PT_PAGE_SHIFT) + 0x100ULL;
	const uint64_t data_va = 0xFFFF000000000000ULL + (6ULL << GL2_PT_PAGE_SHIFT);
	struct scan_cfg scan = { .reject_word = 0, .pages_scanned = 0 };

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_uroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2root), GL2_PT_FRAME_S2_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_ktext), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);

	/* Map L0[0]->L1[0]->L2[0]->L3[5] = KERNEL_EXEC RX, L3[6] = ORDINARY RW */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 0, mk_table_pte(pfn_pa(pfn_l1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l1), 0, mk_table_pte(pfn_pa(pfn_l2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, mk_table_pte(pfn_pa(pfn_l3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 5,
				  mk_l3_pte(pfn_pa(pfn_ktext), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 6,
				  mk_l3_pte(pfn_pa(pfn_data), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_l0);

	/* Arm boot CPU 0 */
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_l0), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_ARMED);
	assert(env.pt.cpus[1].cpu_state == GL2_PT_CPU_NEVER_STARTED);

	/* Secondary CPU 1 reset without registered start request MUST fail (-EIO) */
	struct gl2_pt_cpu_start_req out_req;

	assert(gl2_pt_cpu_reset_enter(&env.pt, 1, host_arm_hw, &env, &out_req) == GL2_PT_ERR_IO);

	struct gl2_pt_cpu_start_req *req = (struct gl2_pt_cpu_start_req *)pfn_va(&env, pfn_req);
	struct gl2_pt_cpu_start_req valid_req = {
		.kernel_root_pa = pfn_pa(pfn_l0),
		.tcr_el1 = base.tcr_el1,
		.mair_el1 = base.mair_el1,
		.sctlr_el1 = base.sctlr_el1,
		.vbar_el1 = 0xFFFF000000008000ULL,
		.entry_va = entry_va,
		.context_arg = 0xCAFEBABE12345678ULL,
		.flags = 0,
	};

	/* Negative SET_CPU_START cases */
	*req = valid_req;
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(4), 0) == GL2_PT_ERR_ACCES); /* MONITOR frame */
	req->entry_va = data_va; /* ORDINARY RW page, not KERNEL_EXEC! */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);
	*req = valid_req;
	req->entry_va = 0xFFFF000000000000ULL + (99ULL << GL2_PT_PAGE_SHIFT); /* unmapped VA */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);
	*req = valid_req;
	req->tcr_el1 &= ~GL2_TCR_EPD0; /* EPD0=0 refused on reset start */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);
	*req = valid_req;
	req->sctlr_el1 &= ~GL2_SCTLR_M; /* MMU off refused */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);
	*req = valid_req;
	req->vbar_el1 |= 0x100ULL; /* not 2 KiB aligned */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_INVAL);
	*req = valid_req;
	req->kernel_root_pa = pfn_pa(pfn_uroot); /* wrong kernel root */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);

	/* Valid SET_CPU_START for CPU 1 (secondary) and CPU 0 (wake) */
	*req = valid_req;
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_OK);
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 0, pfn_pa(pfn_req), 0) == GL2_PT_OK);

	/* Bootloader reset-vector start on CPU 1: NEVER_STARTED -> ARMED */
	uint64_t tlbi_before = env.tlbi_count;
	uint64_t arm_before = env.arm_hw_calls;

	assert(gl2_pt_cpu_reset_enter(&env.pt, 1, host_arm_hw, &env, &out_req) == GL2_PT_OK);
	assert(env.pt.cpus[1].cpu_state == GL2_PT_CPU_ARMED);
	assert((env.pt.armed_cpu_mask & (1U << 1)) != 0);
	assert(env.arm_hw_calls == arm_before + 1 && env.tlbi_count == tlbi_before + 1);
	assert(out_req.entry_va == entry_va && out_req.context_arg == valid_req.context_arg);
	/* Already armed CPU cannot re-enter reset path */
	assert(gl2_pt_cpu_reset_enter(&env.pt, 1, host_arm_hw, &env, &out_req) == GL2_PT_ERR_BUSY);

	/* Pin user + S2 roots on CPU 0, enter guest ctx: PREPARE_SLEEP refused while in guest ctx */
	uint64_t slot0 = 0;

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_uroot), 11, &slot0) == GL2_PT_OK);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2root), (2ULL << 48),
				      mk_valid_vtcr(1, 24), GL2_PT_HCR_GUEST_MUST_SET) == GL2_PT_OK);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, 0) == GL2_PT_OK);

	/* PREPARE_SLEEP: clears SCTLR.C, clears VTTBR, unpins user+S2 roots, parks CPU 0 */
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_OK);
	assert(env.last_sctlr == (base.sctlr_el1 & ~GL2_SCTLR_C));
	assert(env.last_vttbr == 0);
	assert(gl2_fr_aux_cnt(env.frames[pfn_uroot]) == 0);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2root]) == 0);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_PARKED_SLEEP);
	assert((env.pt.armed_cpu_mask & 1U) == 0);

	/* Mediated ops refused on CPU 0 while PARKED_SLEEP */
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1) == GL2_PT_ERR_PERM);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_ERR_PERM);

	/* TOCTOU check: unmapping entry_va in kernel tree causes wake reset_enter to refuse */
	assert(gl2_pt_write_entry(&env.pt, 1, pfn_pa(pfn_l3), 5, 0, 3) == GL2_PT_OK);
	assert(gl2_pt_cpu_reset_enter(&env.pt, 0, host_arm_hw, &env, &out_req) == GL2_PT_ERR_ACCES);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_PARKED_SLEEP);

	/* Restore mapping -> wake reset_enter transitions PARKED_SLEEP -> REARMED */
	assert(gl2_pt_write_entry(&env.pt, 1, pfn_pa(pfn_l3), 5,
				  mk_l3_pte(pfn_pa(pfn_ktext), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	assert(gl2_pt_cpu_reset_enter(&env.pt, 0, host_arm_hw, &env, &out_req) == GL2_PT_OK);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_REARMED);
	assert((env.pt.armed_cpu_mask & 1U) != 0);
	/* Armed ops work again after REARMED */
	assert(gl2_pt_set_mair(&env.pt, 0, base.mair_el1) == GL2_PT_OK);

	/* Second sleep cycle tested via ARM_CPU(REARM) path too */
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_OK);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_PARKED_SLEEP);
	struct gl2_pt_arm_regs bad_wake = base;

	bad_wake.mair_el1 ^= 1ULL;
	assert(gl2_pt_arm_cpu(&env.pt, 0, GL2_PT_ARM_REARM, &bad_wake, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_arm_cpu(&env.pt, 0, GL2_PT_ARM_REARM, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_REARMED);

	env_destroy(&env);
}

int main(void)
{
	test_finding1_frozen_window_and_finding3_parking();
	test_finding2_adopt_abort_rollback();
	test_finding5_table_attr_bits_rejected();
	test_finding6_exec_demotion_and_invariant();
	test_finding7_sprr_el0_independence();
	test_core_rules_blocks_batches_and_asid_modes();
	test_round3_arming_and_register_ops();
	test_round3_stage2_and_guest_world_switch();
	test_round3_cpu_start_sleep_and_reset_lifecycle();
	printf("PASS: GL2 page-table monitor validation core host tests (v1.2)\n");
	return 0;
}
