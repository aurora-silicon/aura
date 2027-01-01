/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Standalone host unit tests for the GL2 page-table monitor validation core
 * (src/gl2_pt_core.c + src/gl2_ptmon_abi.h). Zero dependency on fTPM code.
 */

#define _POSIX_C_SOURCE 200809L

#include <assert.h>
#include <pthread.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "boot_options.h"
#include "gl2_pt_core.h"
#include "gl2_pt_dma.h"
#include "gl2_pt_dt.h"
#include "gl2_pt_insn_scan.h"
#include "gl2_ptmon_select.h"
#include "libfdt/libfdt.h"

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
	SPRR_SET(2, 5) |
	SPRR_SET(3, 15) |
	SPRR_SET(6, 9) |
	SPRR_SET(7, 10) |
	SPRR_SET(8, 14) |
	SPRR_SET(10, 1) |
	SPRR_SET(11, 10) |
	SPRR_SET(15, 10);

#define PTE_SLOT0_GL_RX		(0ULL)
#define PTE_SLOT1_GL_RW		(GL2_PTE_PXN)
#define PTE_SLOT2_KRX_GLRX	(GL2_PTE_UXN)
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
	uint64_t tlbi_local_count;
	uint64_t tlbi_local_watch_pfn0;
	uint64_t tlbi_local_watch_pfn1;
	uint32_t tlbi_local_seen_aux0;
	uint32_t tlbi_local_seen_aux1;
	uint64_t last_ttbr0;
	uint64_t last_ttbr1;
	uint64_t last_tcr;
	uint64_t last_sctlr;
	uint64_t last_mair;
	uint64_t last_hcr;
	uint64_t last_hcrx;
	uint64_t last_vbar;
	uint64_t last_vttbr;
	uint64_t last_vtcr;
	uint64_t last_sprr_el0;
	uint64_t last_s2_tlbi_vttbr;
	uint64_t last_s2_tlbi_vtcr;
	uint64_t last_s2_tlbi_op;
	uint64_t last_s2_tlbi_arg0;
	uint64_t last_s2_tlbi_arg1;
	uint64_t s2_tlbi_vtcr_calls;
	uint64_t ttbr0_writes;
	uint64_t ttbr1_writes;
	uint64_t tcr_writes;
	uint64_t sctlr_writes;
	uint64_t mair_writes;
	uint64_t hcr_writes;
	uint64_t hcrx_writes;
	uint64_t vbar_writes;
	uint64_t vttbr_writes;
	uint64_t vtcr_writes;
	uint64_t sprr_el0_writes;
	uint64_t s2_tlbi_calls;
	uint64_t at_exec_calls;
	uint32_t last_at_op;
	uint64_t last_at_hcr;
	uint64_t last_at_vaddr;
	uint64_t arm_hw_calls;
	uint64_t sync_icache_calls;
	const void *last_sync_icache_addr;
	size_t last_sync_icache_len;
	uint64_t mmio_writes;
	uint64_t last_mmio_pa;
	uint32_t last_mmio_val;
	uint32_t mmio_bank_regs[6][4096]; /* 6 x 16 KiB simulated MMIO banks */
	uint64_t mmio_bank_base[6];
	uint64_t mmio_stuck_pa; /* If non-zero, writes to this PA are ignored */
};

/* Keep the 2048-slot TLB off struct test_env (some tests place test_env on stack). */
static bool g_host_mon_tlb_valid[GL2_PT_MON_MMIO_SLOTS];
static uint64_t g_host_mon_tlb_pa[GL2_PT_MON_MMIO_SLOTS];

static uint64_t host_mon_tlb_xlat(bool *valid, uint64_t *slot_pa,
				  uint64_t mon_va, uint64_t pa)
{
	if (mon_va >= GL2_PT_MON_MMIO_VA_BASE &&
	    mon_va < GL2_PT_MON_MMIO_VA_BASE + GL2_PT_MON_MMIO_SIZE) {
		uint32_t slot = (uint32_t)((mon_va - GL2_PT_MON_MMIO_VA_BASE) >>
					   GL2_PT_PAGE_SHIFT);
		uint64_t page_pa = pa & ~GL2_PT_PAGE_MASK;
		uint64_t page_off = pa & GL2_PT_PAGE_MASK;

		if (!valid[slot]) {
			valid[slot] = true;
			slot_pa[slot] = page_pa;
			return pa;
		}
		return slot_pa[slot] | page_off;
	}
	return pa;
}

static void host_tlbi_all(void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->tlbi_count++;
	memset(g_host_mon_tlb_valid, 0, sizeof(g_host_mon_tlb_valid));
}

static void host_tlbi_local(void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->tlbi_local_count++;
	if (env->tlbi_local_watch_pfn0 != 0)
		env->tlbi_local_seen_aux0 = gl2_fr_aux_cnt(env->frames[env->tlbi_local_watch_pfn0]);
	if (env->tlbi_local_watch_pfn1 != 0)
		env->tlbi_local_seen_aux1 = gl2_fr_aux_cnt(env->frames[env->tlbi_local_watch_pfn1]);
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

static void host_write_hcrx(uint64_t hcrx, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_hcrx = hcrx;
	env->hcrx_writes++;
}

static void host_write_vbar(uint64_t vbar, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_vbar = vbar;
	env->vbar_writes++;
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

static void host_write_sprr_el0(uint64_t val, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_sprr_el0 = val;
	env->sprr_el0_writes++;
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

static void host_s2_tlbi_vtcr(uint64_t vtcr, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->last_s2_tlbi_vtcr = vtcr;
	env->s2_tlbi_vtcr_calls++;
}

static void host_arm_hw(void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->arm_hw_calls++;
}

static uint64_t host_at_exec(const struct gl2_pt_at_req *req, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->at_exec_calls++;
	env->last_at_op = req->at_op;
	env->last_at_hcr = req->hcr_el2;
	env->last_at_vaddr = req->vaddr;
	return 0x0000000100040000ULL; /* synthetic successful PAR_EL1 (F=0) */
}

static void host_sync_icache(const void *addr, size_t len, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	env->sync_icache_calls++;
	env->last_sync_icache_addr = addr;
	env->last_sync_icache_len = len;
}

static uint32_t host_mmio_read32(uint64_t mmio_va, uint64_t pa, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	assert(mmio_va >= GL2_PT_MON_MMIO_VA_BASE &&
	       mmio_va < GL2_PT_MON_MMIO_VA_BASE + GL2_PT_MON_MMIO_SIZE);
	pa = host_mon_tlb_xlat(g_host_mon_tlb_valid, g_host_mon_tlb_pa, mmio_va, pa);
	for (uint32_t b = 0; b < 6U; b++) {
		if (env->mmio_bank_base[b] != 0 &&
		    pa >= env->mmio_bank_base[b] &&
		    pa - env->mmio_bank_base[b] < 0x4000ULL) {
			return env->mmio_bank_regs[b][(pa - env->mmio_bank_base[b]) >> 2];
		}
	}
	return 0U;
}

static void host_mmio_write32(uint64_t mmio_va, uint64_t pa, uint32_t val, void *opaque)
{
	struct test_env *env = (struct test_env *)opaque;

	assert(mmio_va >= GL2_PT_MON_MMIO_VA_BASE &&
	       mmio_va < GL2_PT_MON_MMIO_VA_BASE + GL2_PT_MON_MMIO_SIZE);
	pa = host_mon_tlb_xlat(g_host_mon_tlb_valid, g_host_mon_tlb_pa, mmio_va, pa);
	env->mmio_writes++;
	env->last_mmio_pa = pa;
	env->last_mmio_val = val;
	if (env->mmio_stuck_pa != 0ULL && pa == env->mmio_stuck_pa)
		return;
	for (uint32_t b = 0; b < 6U; b++) {
		if (env->mmio_bank_base[b] != 0 &&
		    pa >= env->mmio_bank_base[b] &&
		    pa - env->mmio_bank_base[b] < 0x4000ULL) {
			env->mmio_bank_regs[b][(pa - env->mmio_bank_base[b]) >> 2] = val;
			return;
		}
	}
}

static void host_mmio_write64(uint64_t mmio_va, uint64_t pa, uint64_t val, void *opaque)
{
	host_mmio_write32(mmio_va, pa, (uint32_t)(val & 0xFFFFFFFFULL), opaque);
	host_mmio_write32(mmio_va + 4ULL, pa + 4ULL, (uint32_t)(val >> 32), opaque);
}

static const struct gl2_pt_host_ops TEST_HOST_OPS = {
	.tlbi_all = host_tlbi_all,
	.tlbi_local = host_tlbi_local,
	.write_ttbr0 = host_write_ttbr0,
	.write_ttbr1 = host_write_ttbr1,
	.write_tcr = host_write_tcr,
	.write_sctlr = host_write_sctlr,
	.write_mair = host_write_mair,
	.write_hcr = host_write_hcr,
	.write_hcrx = host_write_hcrx,
	.write_vbar = host_write_vbar,
	.write_vttbr = host_write_vttbr,
	.write_vtcr = host_write_vtcr,
	.write_sprr_el0 = host_write_sprr_el0,
	.s2_tlbi = host_s2_tlbi,
	.s2_tlbi_vtcr = host_s2_tlbi_vtcr,
	.at_exec = host_at_exec,
	.sync_icache = host_sync_icache,
	.mmio_read32 = host_mmio_read32,
	.mmio_write32 = host_mmio_write32,
	.mmio_write64 = host_mmio_write64,
};

#define TEST_HOST_VBAR_VA	0xFFFFFFFFFFE00000ULL
#define TEST_GUEST_VBAR_VA	0xFFFFFFFFFFE04000ULL
#define TEST_GUEST_VBAR1_VA	0xFFFFFFFFFFE04800ULL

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
	r.hcrx_el2 = 0x0000000000000003ULL; /* sample host HCRX baseline */
	r.hacr_el2 = 1ULL << 56;             /* sample host HACR baseline */
	r.vbar_el1 = TEST_HOST_VBAR_VA;
	r.ttbr0_el1 = 0ULL;
	r.ttbr1_el1 = kernel_root_pa;
	r.sprr_perm_el1 = TEST_SPRR_EL1;
	r.sprr_perm_el0 = SPRR_SET(7, 3) | SPRR_SET(15, 2); /* AP[1]==0 slots strictly 0 */
	r.sprr_el1_locked = 1U;
	r.sprr_el0_locked = 1U;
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

/* Valid 16 KiB Stage-2 VTCR_EL2 for level 0..3 (ARMv8-A 16 KiB: SL0 = 3 - level) */
static uint64_t mk_valid_vtcr(uint32_t level, uint32_t t0sz)
{
	static const uint64_t lvl_to_sl0[4] = { 3ULL, 2ULL, 1ULL, 0ULL };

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
 *   PFN 0..28  : 464 KiB monitor carveout (CODE 0..7, STATE 8..15, RO_VIEW 16..19,
 *                MAILBOX 20 [ORDINARY], STACKS 21..28)
 *   PFN 6100..6102 : frame table (48 KiB = 3 pages)
 *   PFN 6104..6107 : monitor-owned TTBR0 table pages (4 pages)
 */
static void make_standard_boot(struct test_env *env, struct gl2_pt_boot_info *boot)
{
	memset(boot, 0, sizeof(*boot));
	boot->ram_base = TEST_RAM_BASE;
	boot->ram_size = TEST_RAM_SIZE;
	boot->carveout_pa = pfn_pa(0);
	boot->carveout_size = GL2_MON_WIN_TOTAL_SIZE; /* 29 pages: PFN 0..28 */
	boot->frame_table_pa = pfn_pa(6100);
	boot->frame_table_size = gl2_pt_frame_table_bytes(TEST_RAM_SIZE); /* 3 pages: 6100..6102 */
	boot->frame_count = TEST_RAM_PAGES;
	boot->user_root_level = 0;
	boot->kernel_root_level = 0;
	boot->mon_ttbr0_pa = pfn_pa(6104);
	boot->mon_ttbr0_size = 4ULL << GL2_PT_PAGE_SHIFT; /* PFN 6104..6107 */
	boot->mon_phys_va_base = (uint64_t)(uintptr_t)env->ram;
	boot->mon_ft_va_base = (uint64_t)(uintptr_t)env->frames;
	boot->mon_asid = TEST_MON_ASID;
}

static void mark_standard_monitor_frames(struct test_env *env)
{
	/* CODE (0..7), STATE (8..15), RO_VIEW (16..19): MONITOR; MAILBOX (20): ORDINARY; STACKS (21..28): MONITOR */
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(0), 20ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(21), 8ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
	/* Frame table (6100..6102) + monitor TTBR0 tables (6104..6107): MONITOR */
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(6100),
					 gl2_pt_frame_table_bytes(TEST_RAM_SIZE)) == GL2_PT_OK);
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(6104), 4ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
}

static void env_init_pre_activate(struct test_env *env)
{
	memset(g_host_mon_tlb_valid, 0, sizeof(g_host_mon_tlb_valid));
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

static int noop_exec_scanner(uint64_t pa, const void *page_va, void *opaque)
{
	(void)pa;
	(void)page_va;
	(void)opaque;
	return 0;
}

/*
 * Map TEST_HOST_VBAR_VA (PFN 6133) and TEST_GUEST_VBAR_VA (PFN 6134) as
 * approved KERNEL_EXEC pages inside pfn_kroot (using high indices 2047/1920..1921
 * so existing test mappings at low indices are untouched), and optionally
 * pre-register TEST_GUEST_VBAR_VA in guest VBAR slot 0.
 */
static void setup_test_vbars(struct test_env *env, uint64_t pfn_kroot, bool reg_guest)
{
	if (env->pt.mode != GL2_PT_MODE_REGS) {
		uint64_t pfn_l1 = 6130, pfn_l2 = 6131, pfn_l3 = 6132;
		uint64_t pfn_hv = 6133, pfn_gv = 6134;
		uint64_t cur_pfn = pfn_kroot;

		if (env->pt.boot.kernel_root_level == 0) {
			uint64_t e0 = pfn_va(env, pfn_kroot)[1];

			if (e0 & GL2_PTE_VALID) {
				pfn_l1 = ((e0 & GL2_PTE_OA_MASK) - TEST_RAM_BASE) >> GL2_PT_PAGE_SHIFT;
			} else {
				assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l1), GL2_PT_FRAME_PT, 1,
						     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
				assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kroot), 1,
							  mk_table_pte(pfn_pa(pfn_l1)), 0) == GL2_PT_OK);
			}
			cur_pfn = pfn_l1;
		}

		uint64_t e1 = pfn_va(env, cur_pfn)[2047];

		if (e1 & GL2_PTE_VALID) {
			pfn_l2 = ((e1 & GL2_PTE_OA_MASK) - TEST_RAM_BASE) >> GL2_PT_PAGE_SHIFT;
		} else {
			assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2,
					     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
			assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(cur_pfn), 2047,
						  mk_table_pte(pfn_pa(pfn_l2)), 1) == GL2_PT_OK);
		}

		uint64_t e2 = pfn_va(env, pfn_l2)[2047];

		if (e2 & GL2_PTE_VALID) {
			pfn_l3 = ((e2 & GL2_PTE_OA_MASK) - TEST_RAM_BASE) >> GL2_PT_PAGE_SHIFT;
		} else {
			assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
					     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
			assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_l2), 2047,
						  mk_table_pte(pfn_pa(pfn_l3)), 2) == GL2_PT_OK);
		}

		if (gl2_fr_type(env->frames[pfn_hv]) == GL2_PT_FRAME_ORDINARY)
			assert(gl2_pt_approve_exec(&env->pt, 0, pfn_pa(pfn_hv), 1, 0,
						   noop_exec_scanner, NULL, NULL) == GL2_PT_OK);
		if (gl2_fr_type(env->frames[pfn_gv]) == GL2_PT_FRAME_ORDINARY)
			assert(gl2_pt_approve_exec(&env->pt, 0, pfn_pa(pfn_gv), 1, 0,
						   noop_exec_scanner, NULL, NULL) == GL2_PT_OK);

		if (!(pfn_va(env, pfn_l3)[1920] & GL2_PTE_VALID))
			assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 1920,
						  mk_l3_pte(pfn_pa(pfn_hv), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
		if (!(pfn_va(env, pfn_l3)[1921] & GL2_PTE_VALID))
			assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 1921,
						  mk_l3_pte(pfn_pa(pfn_gv), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	}

	if (reg_guest && env->pt.guest_vbar_el1[0] == 0)
		assert(gl2_pt_set_guest_vbar(&env->pt, 0, TEST_GUEST_VBAR_VA, 0, 0) == GL2_PT_OK);
}

/* Populate L3 entries [0..28] with the valid 464 KiB monitor window mapping */
static void map_valid_monitor_window(struct test_env *env, uint64_t pfn_l3, uint32_t base_idx)
{
	uint64_t *l3 = pfn_va(env, pfn_l3);

	for (uint32_t i = 0; i < 8; i++)
		l3[base_idx + i] = mk_l3_pte(pfn_pa(i), PTE_SLOT0_GL_RX);          /* CODE */
	for (uint32_t i = 8; i < 16; i++)
		l3[base_idx + i] = mk_l3_pte(pfn_pa(i), PTE_SLOT1_GL_RW);          /* STATE */
	for (uint32_t i = 16; i < 20; i++)
		l3[base_idx + i] = mk_l3_pte(pfn_pa(i), PTE_SLOT8_KRO_GLRW);       /* RO_VIEW */
	l3[base_idx + 20] = mk_l3_pte(pfn_pa(20), PTE_SLOT3_KRW);                  /* MAILBOX */
	for (uint32_t i = 21; i < 29; i++)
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
	pfn_va(&env, pfn_l3_mon)[18] = mk_l3_pte(pfn_pa(8), PTE_SLOT3_KRW);
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
					 mon_va) == GL2_PT_ERR_ACCES);
	assert(env.pt.active == 0 && env.frames[pfn_l0] == 0);

	/*
	 * PRE_ADOPT_WRITE: after a refused ADOPT the kernel has no writable
	 * mapping of its tables left; the monitor writes one entry for it.
	 */
	assert((feat & GL2_PT_FEAT_PRE_ADOPT_WRITE) != 0);
	{
		uint64_t good = mk_l3_pte(pfn_pa(8), PTE_SLOT1_GL_RW);
		uint64_t bad = pfn_va(&env, pfn_l3_mon)[18];
		uint64_t n17 = pfn_va(&env, pfn_l3_mon)[17];
		uint64_t n19 = pfn_va(&env, pfn_l3_mon)[19];

		/* Misaligned table, index past the page, address outside RAM */
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(pfn_l3_mon) + 8ULL, 18, good) ==
		       GL2_PT_ERR_INVAL);
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(pfn_l3_mon),
					      GL2_PT_ENTRIES_PER_PAGE, good) == GL2_PT_ERR_INVAL);
		assert(gl2_pt_pre_adopt_write(&env.pt, GL2_PT_MAX_CPUS, pfn_pa(pfn_l3_mon), 18,
					      good) == GL2_PT_ERR_INVAL);
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, TEST_RAM_BASE - GL2_PT_PAGE_SIZE, 18,
					      good) == GL2_PT_ERR_FAULT);
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, TEST_RAM_BASE + TEST_RAM_SIZE, 18,
					      good) == GL2_PT_ERR_FAULT);
		/* Monitor memory: code, state, mailbox, stacks, frame table, monitor tables */
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(0), 0, good) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(8), 0, good) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(20), 0, good) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(28), 0, good) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(6100), 0, good) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(6107), 0, good) == GL2_PT_ERR_ACCES);
		assert(pfn_va(&env, 0)[0] == 0 && pfn_va(&env, 8)[0] == 0 &&
		       pfn_va(&env, 20)[0] == 0 && pfn_va(&env, 28)[0] == 0 &&
		       pfn_va(&env, 6100)[0] == 0 && pfn_va(&env, 6107)[0] == 0);
		/* A page outside those ranges that is not ordinary is refused by its type */
		{
			uint64_t saved = env.frames[pfn_ord];

			env.frames[pfn_ord] = gl2_fr_make(GL2_PT_FRAME_KERNEL_EXEC, 0, 0, false,
							  0, 0, 0);
			assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(pfn_ord), 0, good) ==
			       GL2_PT_ERR_ACCES);
			env.frames[pfn_ord] = saved;
			assert(pfn_va(&env, pfn_ord)[0] == 0);
		}
		/* Nothing above changed the entry; the real write restores it */
		assert(pfn_va(&env, pfn_l3_mon)[18] == bad);
		assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(pfn_l3_mon), 18, good) ==
		       GL2_PT_OK);
		assert(pfn_va(&env, pfn_l3_mon)[18] == good);
		assert(pfn_va(&env, pfn_l3_mon)[17] == n17 && pfn_va(&env, pfn_l3_mon)[19] == n19);
	}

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

	/*
	 * That refusal came after every table was typed and leaves were counted.
	 * All of it is rolled back, so PRE_ADOPT_WRITE reaches a table of the tree.
	 */
	assert(env.frames[pfn_l3_mon] == 0);
	assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(pfn_l3_mon), 200, 0x5a5aULL) ==
	       GL2_PT_OK);
	assert(pfn_va(&env, pfn_l3_mon)[200] == 0x5a5aULL);
	assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(pfn_l3_mon), 200, 0) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_l3_mon)[200] == 0);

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

	/* PRE_ADOPT_WRITE is refused once active, for page tables and ordinary pages alike */
	assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(pfn_l3_sib), 0, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(pfn_ord), 0, 0x1234ULL) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_pre_adopt_write(&env.pt, 0, pfn_pa(pfn_l3_mon), 18, 0) == GL2_PT_ERR_BUSY);
	assert(pfn_va(&env, pfn_ord)[0] == 0 &&
	       pfn_va(&env, pfn_l3_mon)[18] == mk_l3_pte(pfn_pa(8), PTE_SLOT1_GL_RW));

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

	/* Monitor frames (including mon_ttbr0 tables PFN 6104..6107) unmappable */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(6104), PTE_SLOT1_GL_RW), 3) == GL2_PT_ERR_ACCES);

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
	setup_test_vbars(&env, pfn_l0, false);
	/* Before arming -> -EPERM */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), 42ULL, 0,
				       &caller_slot, NULL) == GL2_PT_ERR_PERM);
	assert(caller_slot == 0x1234ULL);

	struct gl2_pt_arm_regs host_regs = make_valid_host_regs(pfn_pa(pfn_l0), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &host_regs, host_arm_hw, &env) == GL2_PT_OK);

	/* Reserved mon_asid and out-of-range ASID (> 0xFFFF) refused */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), TEST_MON_ASID, 0,
				       &caller_slot, NULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), (1ULL << 16), 0,
				       &caller_slot, NULL) == GL2_PT_ERR_INVAL);
	assert(caller_slot == 0x1234ULL);

	/* Default (ASID in TTBR0, CnP=0): single register write, TTBR1 untouched */
	uint64_t ttbr1_cnt = env.ttbr1_writes;

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), 42ULL, 0,
				       &caller_slot, NULL) == GL2_PT_OK);
	assert(caller_slot == ((42ULL << 48) | pfn_pa(pfn_u1)));
	assert((caller_slot & 1ULL) == 0); /* CnP == 0 */
	assert(env.ttbr1_writes == ttbr1_cnt);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u1]) == 1);

	/* Optional ASID-in-TTBR1 mode: TTBR0 carries root_pa (CnP=0) and TTBR1 carries ASID|kernel_root_pa */
	env.pt.asid_in_ttbr1 = 1U;
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u2), TEST_MON_ASID, 0,
				       &caller_slot, NULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u2), 77ULL, 0,
				       &caller_slot, NULL) == GL2_PT_OK);
	assert(caller_slot == pfn_pa(pfn_u2));
	assert(env.last_ttbr1 == ((77ULL << 48) | pfn_pa(pfn_l0)));
	assert(gl2_fr_aux_cnt(env.frames[pfn_u1]) == 0 && gl2_fr_aux_cnt(env.frames[pfn_u2]) == 1);

	/* ASID 0 also updates TTBR1 in ASID-in-TTBR1 mode */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), 0ULL, 0,
				       &caller_slot, NULL) == GL2_PT_OK);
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
	setup_test_vbars(&env, pfn_kroot, true);

	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	uint64_t vtcr_l1 = mk_valid_vtcr(1, 24); /* 40-bit IPA, L1 single root */
	uint64_t guest_hcr = GL2_PT_HCR_GUEST_MUST_SET | (1ULL << 46); /* +FWB */
	uint64_t caller_tcr = base.tcr_el1;
	uint64_t caller_ttbr0 = 0;

	/* Every mediated op MUST refuse with -EPERM before CPU 0 is armed */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_uroot), 1, 0,
				       &caller_ttbr0, &caller_tcr) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1, &caller_tcr) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_mair(&env.pt, 0, base.mair_el1) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_hcr(&env.pt, 0, base.hcr_el2) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2root), 0, vtcr_l1) == GL2_PT_ERR_PERM);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2root), 0, vtcr_l1, guest_hcr, 0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, 0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2root), 0, GL2_PT_S2_TLBI_VMALLS12, 0, 0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_set_user_perm(&env.pt, 0, base.sprr_perm_el0) == GL2_PT_ERR_PERM);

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
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_uroot), 5, 0,
				       &caller_ttbr0, &caller_tcr) == GL2_PT_OK);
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
				  mk_s2_l3_pte(pfn_pa(6100), true, false, false), 3) == GL2_PT_ERR_ACCES);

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
	setup_test_vbars(&env, pfn_kroot, true);
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	uint64_t vtcr_l1 = mk_valid_vtcr(1, 24);
	uint64_t guest_hcr = GL2_PT_HCR_GUEST_MUST_SET;
	uint64_t vmid_meta = (9ULL << 48);

	/* Bad VTCR_EL2 cases: 4K granule, DS=1, SL2=1, PS=6, T0SZ out of L1 window (28), wrong root level */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 (vtcr_l1 & ~GL2_VTCR_TG0_MASK)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 vtcr_l1 | GL2_VTCR_DS) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 vtcr_l1 | GL2_VTCR_SL2) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 (vtcr_l1 & ~GL2_VTCR_PS_MASK) | (6ULL << GL2_VTCR_PS_SHIFT)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 mk_valid_vtcr(1, 28)) == GL2_PT_ERR_INVAL); /* T0SZ=28 out of L1 [16..27] */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 mk_valid_vtcr(0, 16)) == GL2_PT_ERR_INVAL); /* SL0=0b11 reserved w/o DS=1 */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				 mk_valid_vtcr(2, 28)) == GL2_PT_ERR_ACCES); /* L2 VTCR vs L1 root */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_nonroot), vmid_meta, vtcr_l1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_kroot), vmid_meta, vtcr_l1) == GL2_PT_ERR_ACCES);

	/* ENTER_GUEST_CTX: all-or-nothing on bad HCR */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta, vtcr_l1,
				      guest_hcr & ~GL2_HCR_VM, 0x55ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 0 && env.pt.cpus[0].in_guest_ctx == 0);

	/* ENTER_GUEST_CTX success: writes VTCR + VTTBR + HCR + HCRX in one call, pins root */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta, vtcr_l1,
				      guest_hcr, 0x55ULL) == GL2_PT_OK);
	assert(env.last_vtcr == vtcr_l1);
	assert(env.last_vttbr == (vmid_meta | pfn_pa(pfn_s2_l1)));
	assert(env.last_hcr == guest_hcr && env.last_hcrx == 0x55ULL);
	assert(env.pt.cpus[0].in_guest_ctx == 1 && gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 1);
	/* Cannot unpin S2 root via SET_STAGE2(0) while in_guest_ctx */
	assert(gl2_pt_set_stage2(&env.pt, 0, 0, 0, 0) == GL2_PT_ERR_BUSY);

	/* LEAVE_GUEST_CTX(0) restores host HCR and HCRX while keeping S2 root pinned */
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, 0) == GL2_PT_OK);
	assert(env.last_hcr == base.hcr_el2 && env.last_hcrx == base.hcrx_el2 &&
	       env.pt.cpus[0].in_guest_ctx == 0);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 1);

	/* LEAVE_GUEST_CTX(UNPIN_S2) clears VTTBR and unpins S2 root */
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, GL2_PT_LEAVE_UNPIN_S2) == GL2_PT_OK);
	assert(env.last_vttbr == 0 && gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 0);

	/* STAGE2_TLBI: non-active root in FULL mode requires HAS_VTCR (-EINVAL without) */
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_VMALLS12, 0, 0) == GL2_PT_ERR_INVAL);
	uint64_t vtcr_l1_pack = GL2_PT_S2_TLBI_OP_HAS_VTCR |
				((vtcr_l1 & 0xFFFFFFFFULL) << GL2_PT_S2_TLBI_VTCR_SHIFT);

	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_VMALLS12 | vtcr_l1_pack, 0, 0) == GL2_PT_OK);
	assert(env.s2_tlbi_calls == 1 && env.last_s2_tlbi_vttbr == (vmid_meta | pfn_pa(pfn_s2_l1)));
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 0); /* transiently pinned & unpinned */

	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_IPA | vtcr_l1_pack, 0x10000ULL,
				  GL2_PT_S2_TLBI_F_LEAF) == GL2_PT_OK);
	assert(env.s2_tlbi_calls == 2 && env.last_s2_tlbi_op == GL2_PT_S2_TLBI_IPA);

	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_l1), vmid_meta,
				  GL2_PT_S2_TLBI_IPA_RANGE | vtcr_l1_pack, 0x10000ULL,
				  (GL2_PT_S2_TLBI_F_SKIP_S1 << 32) | 16ULL) == GL2_PT_OK);
	assert(env.s2_tlbi_calls == 3 && env.last_s2_tlbi_op == GL2_PT_S2_TLBI_IPA_RANGE);

	/* STAGE2_TLBI negative cases */
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_kroot), vmid_meta,
				  GL2_PT_S2_TLBI_VMALLS12 | vtcr_l1_pack, 0, 0) == GL2_PT_ERR_ACCES);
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
	setup_test_vbars(&env, pfn_l0, true);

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
		.vbar_el1 = TEST_HOST_VBAR_VA,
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

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_uroot), 11, 0,
				       &slot0, NULL) == GL2_PT_OK);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2root), (2ULL << 48),
				      mk_valid_vtcr(1, 24), GL2_PT_HCR_GUEST_MUST_SET,
				      0xAAULL) == GL2_PT_OK);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, 0) == GL2_PT_OK);

	/* PREPARE_SLEEP(0): keeps SCTLR.C=1, clears VTTBR/TTBR0, unpins user+S2 roots, parks CPU 0 */
	uint64_t sctlr_w_before = env.sctlr_writes;

	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_OK);
	assert(env.sctlr_writes == sctlr_w_before);
	assert(env.last_vttbr == 0);
	assert(env.last_ttbr0 == 0);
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

	/* Restore mapping -> wake reset_enter transitions PARKED_SLEEP -> REARMED and consumes start_req */
	assert(gl2_pt_write_entry(&env.pt, 1, pfn_pa(pfn_l3), 5,
				  mk_l3_pte(pfn_pa(pfn_ktext), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	assert(gl2_pt_cpu_reset_enter(&env.pt, 0, host_arm_hw, &env, &out_req) == GL2_PT_OK);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_REARMED);
	assert(env.pt.cpus[0].start_req_valid == 0);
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

/* --- Round 4: Nested virt HCR_EL2 (3 classes), HCRX_EL2, SPRR_PERM_EL0 lock --- */

static void test_round4_nested_virt_hcr_hcrx_and_user_perm(void)
{
	struct test_env env;
	uint64_t feat = 0, val = 0;

	env_init(&env);

	/* Verify v1.3 features and CAP_MAX_RANGE */
	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1 | GL2_PT_FEAT_LOCKED_EL0, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & (GL2_PT_FEAT_LOCKED_EL0 | GL2_PT_FEAT_HCRX |
			GL2_PT_FEAT_ALT_GRANULES | GL2_PT_FEAT_WRITE_RANGE |
			GL2_PT_FEAT_AT_EXEC)) ==
	       (GL2_PT_FEAT_LOCKED_EL0 | GL2_PT_FEAT_HCRX |
		GL2_PT_FEAT_ALT_GRANULES | GL2_PT_FEAT_WRITE_RANGE |
		GL2_PT_FEAT_AT_EXEC));
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_RANGE, &val) == GL2_PT_OK &&
	       val == GL2_PT_MAX_RANGE);

	/* DART_PT (v1.14) and NVMMU_TCB (v1.15) active (bad level/role -> EINVAL); GPU_UAT_PT remains -ENOSYS */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(175), GL2_PT_FRAME_DART_PT, 0, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(175), GL2_PT_FRAME_GPU_UAT_PT, 3, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(175), GL2_PT_FRAME_NVMMU_TCB, 2, 0) == GL2_PT_ERR_INVAL);

	const uint64_t pfn_kroot = 170;
	const uint64_t pfn_s2root = 171;
	const uint64_t pfn_at_req = 172;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2root), GL2_PT_FRAME_S2_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, true);

	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	struct gl2_pt_arm_regs bad = base;

	/* ARM_CPU rejects unlocked SPRR_PERM_EL0 (-EPERM) and non-zero AP[1]==0 slot (-EACCES) */
	bad.sprr_el0_locked = 0;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_PERM);
	bad = base;
	bad.sprr_perm_el0 |= SPRR_SET(1, 3); /* slot 1 is AP[1]==0 STATE/STACKS! */
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	bad = base;
	bad.sprr_perm_el0 |= SPRR_SET(8, 3); /* slot 8 is AP[1]==0 PT! */
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	/* SET_USER_PERM allows arbitrary user AP[1]==1 slots, refuses ANY AP[1]==0 slot */
	uint64_t jit_el0 = SPRR_SET(4, 1) | SPRR_SET(5, 3) | SPRR_SET(7, 3) |
			   SPRR_SET(12, 2) | SPRR_SET(15, 2);
	assert(gl2_pt_set_user_perm(&env.pt, 0, jit_el0) == GL2_PT_OK);
	assert(env.last_sprr_el0 == jit_el0 && env.sprr_el0_writes == 1);
	for (uint32_t s = 0; s < 16; s++) {
		bool is_kern_slot = (s < 4) || (s >= 8 && s < 12);
		uint64_t cand = jit_el0 | SPRR_SET(s, 3);

		assert(gl2_pt_set_user_perm(&env.pt, 0, cand) ==
		       (is_kern_slot ? GL2_PT_ERR_ACCES : GL2_PT_OK));
	}

	/*
	 * Free-standing SET_HCR MUST reject transient KVM windows:
	 *   - TLB maintenance window (host & ~TGE: VM=0, TIDCP=0)
	 *   - vEL2 AT fast path ((host & ~TGE) | VM: TIDCP=0)
	 */
	uint64_t tlb_window_hcr = base.hcr_el2 & ~GL2_HCR_TGE;
	uint64_t at_vel2_hcr = (base.hcr_el2 & ~GL2_HCR_TGE) | GL2_HCR_VM |
			       (1ULL << 42) | (1ULL << 43); /* +NV|NV1, TIDCP=0 */
	uint64_t vtcr_l1 = mk_valid_vtcr(1, 24);

	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2root), (4ULL << 48), vtcr_l1) == GL2_PT_OK);
	assert(gl2_pt_set_hcr(&env.pt, 0, tlb_window_hcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_hcr(&env.pt, 0, at_vel2_hcr) == GL2_PT_ERR_ACCES);

	/* Guest class: nested virt NV|NV1|NV2|DC set, TACR[21] & host-comfort bits clear! */
	uint64_t nv_hcr = GL2_PT_HCR_GUEST_MUST_SET |
			  (1ULL << 12) | /* DC */
			  (1ULL << 42) | /* NV */
			  (1ULL << 43) | /* NV1 */
			  (1ULL << 45);  /* NV2 */
	/* Confirm TACR[21] and host-comfort bits FMO[3], IMO[4], AMO[5], TSC[19], RW[31] are NOT required */
	assert((nv_hcr & ((1ULL << 3) | (1ULL << 4) | (1ULL << 5) |
			  (1ULL << 19) | (1ULL << 21) | (1ULL << 31))) == 0);
	assert(gl2_pt_set_hcr(&env.pt, 0, nv_hcr) == GL2_PT_OK);
	assert(env.last_hcr == nv_hcr && env.pt.cpus[0].in_guest_ctx == 1);
	assert(gl2_pt_set_hcr(&env.pt, 0, base.hcr_el2) == GL2_PT_OK);

	/* Split load_stage2 + enter_guest (s2_root_pa=0 reuses active S2) + LEAVE_SKIP_HCRX */
	uint64_t guest_hcrx = (1ULL << 0) | (1ULL << 2) | (1ULL << 11);
	uint64_t hcrx_before = env.hcrx_writes;

	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, 0, 0, 0, nv_hcr, guest_hcrx) == GL2_PT_OK);
	assert(env.last_hcr == nv_hcr && env.last_hcrx == guest_hcrx &&
	       env.hcrx_writes == hcrx_before + 1);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, GL2_PT_LEAVE_SKIP_HCRX) == GL2_PT_OK);
	assert(env.last_hcr == base.hcr_el2 && env.hcrx_writes == hcrx_before + 1);

	/* Combined ENTER_GUEST_CTX / LEAVE_GUEST_CTX restores host HCRX */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2root), (5ULL << 48),
				      vtcr_l1, nv_hcr, guest_hcrx) == GL2_PT_OK);
	assert(env.last_hcr == nv_hcr && env.last_hcrx == guest_hcrx);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, GL2_PT_LEAVE_UNPIN_S2) == GL2_PT_OK);
	assert(env.last_hcr == base.hcr_el2 && env.last_hcrx == base.hcrx_el2 &&
	       env.last_vttbr == 0);

	/* Extended STAGE2_TLBI ops: IPA_NSH, CPU_CTX (with s2_root=0), and nested S1E2 */
	uint64_t vtcr_l1_pack = GL2_PT_S2_TLBI_OP_HAS_VTCR |
				((vtcr_l1 & 0xFFFFFFFFULL) << GL2_PT_S2_TLBI_VTCR_SHIFT);

	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2root), (4ULL << 48),
				  GL2_PT_S2_TLBI_IPA_NSH | vtcr_l1_pack, 0x20000ULL, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, 0, 0, GL2_PT_S2_TLBI_CPU_CTX, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2root), (4ULL << 48),
				  GL2_PT_S2_TLBI_S1E2 | vtcr_l1_pack, 0x1000ULL,
				  GL2_PT_S1E2_TLBI_RVALE1IS) == GL2_PT_OK);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2root), (4ULL << 48),
				  GL2_PT_S2_TLBI_S1E2 | vtcr_l1_pack, 0x1000ULL, 99) ==
	       GL2_PT_ERR_INVAL);

	/* GL2_PT_OP_AT_EXEC: vEL2 AT fast path (TIDCP=0 allowed ONLY inside AT_EXEC) */
	struct gl2_pt_at_req *at = (struct gl2_pt_at_req *)pfn_va(&env, pfn_at_req);
	uint64_t par = 0;

	memset(at, 0, sizeof(*at));
	at->s2_root_pa = pfn_pa(pfn_s2root);
	at->vttbr_meta = (6ULL << 48);
	at->vtcr_el2 = vtcr_l1;
	at->hcr_el2 = at_vel2_hcr;
	at->vaddr = 0x40000000ULL;
	at->at_op = GL2_PT_AT_S1E1RP;
	at->flags = GL2_PT_AT_F_SWITCH_S2 | GL2_PT_AT_F_PAN;

	/* Negative AT_EXEC cases: MONITOR req_pa, VM=0, TGE=1, missing active S2 when !SWITCH_S2 */
	assert(gl2_pt_at_exec(&env.pt, 0, pfn_pa(4), 0, &par) == GL2_PT_ERR_ACCES);
	at->hcr_el2 = tlb_window_hcr; /* VM=0 refused even inside AT_EXEC */
	assert(gl2_pt_at_exec(&env.pt, 0, pfn_pa(pfn_at_req), 0, &par) == GL2_PT_ERR_ACCES);
	at->hcr_el2 = base.hcr_el2; /* TGE=1 refused */
	assert(gl2_pt_at_exec(&env.pt, 0, pfn_pa(pfn_at_req), 0, &par) == GL2_PT_ERR_ACCES);
	at->hcr_el2 = at_vel2_hcr;
	at->flags = 0;
	at->s2_root_pa = 0;
	at->vttbr_meta = 0;
	at->vtcr_el2 = 0;
	assert(gl2_pt_at_exec(&env.pt, 0, pfn_pa(pfn_at_req), 0, &par) == GL2_PT_ERR_ACCES); /* no active S2 */

	/* Valid AT_EXEC with SWITCH_S2: executes, returns PAR_EL1, unpins transient S2 root */
	at->s2_root_pa = pfn_pa(pfn_s2root);
	at->vttbr_meta = (6ULL << 48);
	at->vtcr_el2 = vtcr_l1;
	at->flags = GL2_PT_AT_F_SWITCH_S2 | GL2_PT_AT_F_PAN;
	assert(gl2_pt_at_exec(&env.pt, 0, pfn_pa(pfn_at_req), 0, &par) == GL2_PT_OK);
	assert(par == 0x0000000100040000ULL && env.at_exec_calls == 1 &&
	       env.last_at_op == GL2_PT_AT_S1E1RP && env.last_at_hcr == at_vel2_hcr);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2root]) == 0);

	env_destroy(&env);
}

/* --- Round 4: mon_ttbr0 builder (16..128 GiB sizing + walk) & frozen shared parents --- */

static void test_round4_mon_ttbr0_builder_and_frozen_siblings(void)
{
	/* Verify exact frame-table sizes for 16, 24, 32, 64, and 128 GiB machines */
	const uint64_t gib = 1ULL << 30;

	assert(gl2_pt_frame_table_bytes(16ULL * gib) == (8ULL << 20));
	assert(gl2_pt_frame_table_bytes(24ULL * gib) == (12ULL << 20));
	assert(gl2_pt_frame_table_bytes(32ULL * gib) == (16ULL << 20));
	assert(gl2_pt_frame_table_bytes(64ULL * gib) == (32ULL << 20));
	assert(gl2_pt_frame_table_bytes(128ULL * gib) == (64ULL << 20));

	/* Verify mon_ttbr0_bytes for all 5 sizes (with & without reset trampoline) */
	const uint64_t sizes_gib[5] = { 16, 24, 32, 64, 128 };

	for (int i = 0; i < 5; i++) {
		uint64_t ram_sz = sizes_gib[i] * gib;
		uint64_t ft_sz = gl2_pt_frame_table_bytes(ram_sz);
		uint64_t mt_no_tramp = gl2_pt_mon_ttbr0_bytes(0x10000000000ULL, ram_sz, ft_sz, false);
		uint64_t mt_tramp = gl2_pt_mon_ttbr0_bytes(0x10000000000ULL, ram_sz, ft_sz, true);

		assert(mt_no_tramp >= 3ULL * GL2_PT_PAGE_SIZE && mt_no_tramp <= 10ULL * GL2_PT_PAGE_SIZE);
		assert(mt_tramp == mt_no_tramp + 2ULL * GL2_PT_PAGE_SIZE);
	}

	/* Build real mon_ttbr0 for 96 MiB synthetic RAM + 64 KiB FT + 16 KiB trampoline */
	uint64_t ram_base = TEST_RAM_BASE;
	uint64_t ram_size = TEST_RAM_SIZE;
	uint64_t ft_pa = ram_base + (100ULL << GL2_PT_PAGE_SHIFT);
	uint64_t ft_size = 4ULL << GL2_PT_PAGE_SHIFT; /* 64 KiB */
	uint64_t tramp_pa = ram_base + (200ULL << GL2_PT_PAGE_SHIFT);
	uint64_t tbl_bytes = gl2_pt_mon_ttbr0_bytes(ram_base, ram_size, ft_size, true);
	uint8_t *tbl_mem = NULL;

	assert(posix_memalign((void **)&tbl_mem, GL2_PT_PAGE_SIZE, tbl_bytes) == 0);
	uint64_t tbl_pa = ram_base + (300ULL << GL2_PT_PAGE_SHIFT);

	assert(gl2_pt_build_mon_ttbr0(tbl_mem, tbl_pa, tbl_bytes,
				      ram_base, ram_size, ft_pa, ft_size,
				      GL2_PT_MON_PHYS_VA_BASE, GL2_PT_MON_FT_VA_BASE,
				      tramp_pa) == GL2_PT_OK);

	/* Walk L0 -> L1 -> L2 for PHYS VA (32 MiB block, G:RW N:--, nG=1) */
	const uint64_t *l0 = (const uint64_t *)tbl_mem;
	uint64_t l0e = l0[0];

	assert((l0e & (GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE)) ==
	       (GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE));
	const uint64_t *l1 = (const uint64_t *)(tbl_mem + ((l0e & GL2_PTE_OA_MASK) - tbl_pa));
	uint32_t phys_l1_idx = (uint32_t)((GL2_PT_MON_PHYS_VA_BASE >> 36) & 0x7FFU);
	uint64_t l1_phys = l1[phys_l1_idx];

	assert((l1_phys & (GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE)) ==
	       (GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE));
	const uint64_t *l2_phys = (const uint64_t *)(tbl_mem + ((l1_phys & GL2_PTE_OA_MASK) - tbl_pa));
	uint64_t blk0 = l2_phys[0];

	assert((blk0 & 3ULL) == GL2_PTE_VALID);
	assert((blk0 & GL2_PTE_L2_BLOCK_OA_MASK) == ram_base);
	assert((blk0 & GL2_PTE_NG) != 0 && gl2_pt_sprr_slot(blk0) == 1U);

	/* Walk L0 -> L1 -> L2 -> L3 for reset trampoline VA == tramp_pa (slot 10 N:RX, nG=1) */
	uint32_t tr_l1_idx = (uint32_t)((tramp_pa >> 36) & 0x7FFU);
	uint32_t tr_l2_idx = (uint32_t)((tramp_pa >> 25) & 0x7FFU);
	uint32_t tr_l3_idx = (uint32_t)((tramp_pa >> 14) & 0x7FFU);
	const uint64_t *l2_tr = (const uint64_t *)(tbl_mem + ((l1[tr_l1_idx] & GL2_PTE_OA_MASK) - tbl_pa));
	const uint64_t *l3_tr = (const uint64_t *)(tbl_mem + ((l2_tr[tr_l2_idx] & GL2_PTE_OA_MASK) - tbl_pa));
	uint64_t tr_pte = l3_tr[tr_l3_idx];

	assert((tr_pte & (GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE)) ==
	       (GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE));
	assert((tr_pte & GL2_PTE_OA_MASK) == tramp_pa);
	assert((tr_pte & GL2_PTE_NG) != 0 && gl2_pt_sprr_slot(tr_pte) == 10U);
	free(tbl_mem);

	/* Frozen window: shared L0/L1/L2 parent sibling slots MUST remain writable! */
	struct test_env env;

	env_init_pre_activate(&env);
	assert(gl2_pt_set_layout(&env.pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);
	gl2_pt_register_cpu(&env.pt, 0);

	const uint64_t mon_va = 0xFFFF800000000000ULL;
	const uint64_t pfn_l0 = 32;
	const uint64_t pfn_l1 = 33;
	const uint64_t pfn_l2 = 34;
	const uint64_t pfn_l3 = 35;
	const uint64_t pfn_sib_l1 = 36;
	const uint64_t pfn_sib_l2 = 37;
	const uint64_t pfn_sib_l3 = 38;

	pfn_va(&env, pfn_l0)[1] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	map_valid_monitor_window(&env, pfn_l3, 0);
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL, mon_va) == GL2_PT_OK);

	/* Retype sibling tables and link them into non-frozen slots of shared L0, L1, and L2! */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_sib_l1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_sib_l2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_sib_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);

	/* Frozen slots (L0[1], L1[0], L2[0]) refused; sibling slots (L0[0], L1[1], L2[1]) succeed! */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 1, 0, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 0, mk_table_pte(pfn_pa(pfn_sib_l1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l1), 0, 0, 1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l1), 1, mk_table_pte(pfn_pa(pfn_sib_l2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, 0, 2) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 1, mk_table_pte(pfn_pa(pfn_sib_l3)), 2) == GL2_PT_OK);
	/* Entire monitor L3 table (32 MiB reserved) is frozen */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 500, 0, 3) == GL2_PT_ERR_ACCES);

	env_destroy(&env);
}

/* --- Round 4: Alternate user granules (4 KiB sub-tables & 64 KiB 4-frame tables) --- */

static uint64_t mk_4k_table_pte(uint64_t child_pa)
{
	return (child_pa & GL2_PTE_4K_OA_MASK) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
}

static uint64_t mk_4k_l3_pte(uint64_t pa_4k, uint64_t perm_bits)
{
	return (pa_4k & GL2_PTE_4K_OA_MASK) | perm_bits | PTE_AF |
	       GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
}

static uint64_t mk_4k_l2_blk_pte(uint64_t pa_2m, uint64_t perm_bits)
{
	return (pa_2m & GL2_PTE_4K_L2_BLOCK_OA_MASK) | perm_bits | PTE_AF | GL2_PTE_VALID;
}

static uint64_t mk_64k_table_pte(uint64_t child_pa)
{
	return (child_pa & GL2_PTE_64K_OA_MASK) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
}

static uint64_t mk_64k_l3_pte(uint64_t pa_64k, uint64_t perm_bits)
{
	return (pa_64k & GL2_PTE_64K_OA_MASK) | perm_bits | PTE_AF |
	       GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
}

static void test_round4_alt_user_granules_4k_and_64k(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_kroot = 180;
	const uint64_t pfn_u16_root = 181;
	const uint64_t pfn_4k_slab = 182; /* 1 x 16 KiB frame holding 4 x 4 KiB sub-tables! */
	const uint64_t pfn_ord = 183;
	const uint64_t pfn_exec = 184;
	const uint64_t pfn_2m_base = 256; /* 256 * 16 KiB = 4 MiB -> 2 MiB aligned! */
	struct scan_cfg scan = { .reject_word = 0, .pages_scanned = 0 };

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u16_root), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_exec), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);

	/* --- 4 KiB user granule: 4 mixed-level sub-tables inside ONE 16 KiB frame --- */
	uint64_t sub0_l0 = pfn_pa(pfn_4k_slab) + 0x0000ULL;
	uint64_t sub1_l1 = pfn_pa(pfn_4k_slab) + 0x1000ULL;
	uint64_t sub2_l2 = pfn_pa(pfn_4k_slab) + 0x2000ULL;
	uint64_t sub3_l3 = pfn_pa(pfn_4k_slab) + 0x3000ULL;

	assert(gl2_pt_retype(&env.pt, 0, sub0_l0, GL2_PT_FRAME_USER_4K_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, sub1_l1, GL2_PT_FRAME_USER_4K_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, sub2_l2, GL2_PT_FRAME_USER_4K_PT, 2, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, sub3_l3, GL2_PT_FRAME_USER_4K_PT, 3, 0) == GL2_PT_OK);
	/* Double-typing an active 4K sub-slot fails (-EBUSY) */
	assert(gl2_pt_retype(&env.pt, 0, sub3_l3, GL2_PT_FRAME_USER_4K_PT, 3, 0) == GL2_PT_ERR_BUSY);

	/* Link L0 -> L1 -> L2 -> L3 using 4 KiB sub-table addresses */
	assert(gl2_pt_write_entry(&env.pt, 0, sub0_l0, 0, mk_4k_table_pte(sub1_l1), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, sub1_l1, 0, mk_4k_table_pte(sub2_l2), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, sub2_l2, 0, mk_4k_table_pte(sub3_l3), 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_4k_slab]) == 3);
	/* Index >= 512 refused for 4K sub-table */
	assert(gl2_pt_write_entry(&env.pt, 0, sub3_l3, 512, 0, 3) == GL2_PT_ERR_INVAL);
	/* 4K L1 1 GiB block refused (-EINVAL) */
	assert(gl2_pt_write_entry(&env.pt, 0, sub1_l1, 1,
				  (0x100000000ULL) | PTE_SLOT7_URW | PTE_AF | GL2_PTE_VALID,
				  1) == GL2_PT_ERR_INVAL);

	/* Map all 4 x 4 KiB quarters of ONE 16 KiB ORDINARY frame -> ref_cnt == 4! */
	for (uint32_t q = 0; q < 4; q++) {
		uint64_t pa4k = pfn_pa(pfn_ord) + ((uint64_t)q << 12);

		assert(gl2_pt_write_entry(&env.pt, 0, sub3_l3, q,
					  mk_4k_l3_pte(pa4k, PTE_SLOT7_URW), 3) == GL2_PT_OK);
	}
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 4);
	/* Reject MONITOR, USER_4K_PT writable, KERNEL_EXEC writable, ORDINARY k_exec */
	assert(gl2_pt_write_entry(&env.pt, 0, sub3_l3, 4,
				  mk_4k_l3_pte(pfn_pa(0), PTE_SLOT11_KRO), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, sub3_l3, 4,
				  mk_4k_l3_pte(sub3_l3, PTE_SLOT7_URW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, sub3_l3, 4,
				  mk_4k_l3_pte(pfn_pa(pfn_exec), PTE_SLOT7_URW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, sub3_l3, 4,
				  mk_4k_l3_pte(pfn_pa(pfn_ord), PTE_SLOT10_KRX), 3) == GL2_PT_ERR_ACCES);

	/* 4K L2 2 MiB block (128 x 16 KiB frames) */
	assert(gl2_pt_write_entry(&env.pt, 0, sub2_l2, 1,
				  mk_4k_l2_blk_pte(pfn_pa(pfn_2m_base), PTE_SLOT7_URW), 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_2m_base]) == 1 &&
	       gl2_fr_ref_cnt(env.frames[pfn_2m_base + 127]) == 1);
	assert(gl2_pt_write_entry(&env.pt, 0, sub2_l2, 1, 0, 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_2m_base]) == 0 &&
	       gl2_fr_ref_cnt(env.frames[pfn_2m_base + 127]) == 0);

	/* Arm CPU 0 and test SWITCH_USER_ROOT 16K -> 4K (L1 at offset +0x1000, T0SZ=25) -> 16K */
	setup_test_vbars(&env, pfn_kroot, false);
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	uint64_t slot_ttbr0 = 0;
	uint64_t slot_tcr = base.tcr_el1 & ~GL2_TCR_EPD0;
	uint64_t cfg_4k_l1 = GL2_PT_SWITCH_USE_GRANULE |
			     ((uint64_t)GL2_PT_GRANULE_4K << GL2_PT_SWITCH_GRANULE_SHIFT) | 25ULL;
	uint64_t cfg_4k_bad_t0sz = GL2_PT_SWITCH_USE_GRANULE |
				   ((uint64_t)GL2_PT_GRANULE_4K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16ULL;

	/* T0SZ=16 invalid for 4K L1 root (requires 25..33) */
	assert(gl2_pt_switch_user_root(&env.pt, 0, sub1_l1, 7, cfg_4k_bad_t0sz,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);
	/* Valid switch to 4K L1 root at +0x1000: preserves bits [13:12], sets TG0=4K + T0SZ=25 + local TLBI */
	uint64_t loc_before = env.tlbi_local_count;

	assert(gl2_pt_switch_user_root(&env.pt, 0, sub1_l1, 7, cfg_4k_l1,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((7ULL << 48) | sub1_l1));
	assert((slot_ttbr0 & 0x3000ULL) == 0x1000ULL);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert((slot_tcr & GL2_TCR_T0SZ_MASK) == 25ULL);
	assert(env.tlbi_local_count == loc_before + 1);

	/* SET_TCR while 4K root active: toggling EPD0 with TG0=4K works; TG0=16K with EPD0=0 refused */
	assert(gl2_pt_set_tcr(&env.pt, 0, slot_tcr | GL2_TCR_EPD0, &slot_tcr) == GL2_PT_OK);
	assert(gl2_pt_set_tcr(&env.pt, 0, slot_tcr & ~GL2_TCR_EPD0, &slot_tcr) == GL2_PT_OK);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 & ~GL2_TCR_EPD0, &slot_tcr) == GL2_PT_ERR_ACCES);

	/* Same-granule 4K -> 4K switch with cfg=0 preserves TG0=4K + T0SZ=25 and skips local TLBI */
	assert(gl2_pt_switch_user_root(&env.pt, 0, sub1_l1, 77, 0,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((77ULL << 48) | sub1_l1));
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert((slot_tcr & GL2_TCR_T0SZ_MASK) == 25ULL);
	assert(env.tlbi_local_count == loc_before + 1);
	/* 16K root refused with cfg=0 while 4K granule is active */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u16_root), 8, 0,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);

	/* Explicit switch back to 16K user root: restores TG0=16K + T0SZ=16 + local TLBI */
	uint64_t cfg_16k_l0 = GL2_PT_SWITCH_USE_GRANULE |
			      ((uint64_t)GL2_PT_GRANULE_16K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16ULL;

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u16_root), 8, cfg_16k_l0,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_16K);
	assert((slot_tcr & GL2_TCR_T0SZ_MASK) == 16ULL);
	assert(env.tlbi_local_count == loc_before + 2);
	/* Same-granule 16K -> 16K switch (cfg=0) preserves 16K and does NOT trigger local TLBI */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u16_root), 9, 0,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(env.tlbi_local_count == loc_before + 2);

	/* Clear 4K tree and verify retype back to ORDINARY requires empty+unlinked+unpinned */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_4k_slab), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);
	for (uint32_t q = 0; q < 4; q++)
		assert(gl2_pt_write_entry(&env.pt, 0, sub3_l3, q, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0);
	assert(gl2_pt_write_entry(&env.pt, 0, sub2_l2, 0, 0, 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, sub1_l1, 0, 0, 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, sub0_l0, 0, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_4k_slab), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	assert(gl2_fr_type(env.frames[pfn_4k_slab]) == GL2_PT_FRAME_ORDINARY);

	/* --- 64 KiB user granule: 4 contiguous 16 KiB frames (64 KiB aligned) --- */
	const uint64_t pfn_64k_l1 = 400; /* 400 % 4 == 0 -> 64 KiB aligned */
	const uint64_t pfn_64k_l2 = 404;
	const uint64_t pfn_64k_l3 = 408;
	const uint64_t pfn_64k_data = 412;

	/* Unaligned or L0 rejected */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_64k_l1 + 1), GL2_PT_FRAME_USER_64K_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_64k_l1), GL2_PT_FRAME_USER_64K_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_64k_l1), GL2_PT_FRAME_USER_64K_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_64k_l2), GL2_PT_FRAME_USER_64K_PT, 2, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_64k_l3), GL2_PT_FRAME_USER_64K_PT, 3, 0) == GL2_PT_OK);
	/* Tail frame direct write rejected */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_64k_l3 + 1), 0, 0, 3) == GL2_PT_ERR_INVAL);

	/* Link L1 -> L2 -> L3 and write 64 KiB leaves at slot 0 (quarter 0) and slot 5000 (quarter 2) */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_64k_l1), 0, mk_64k_table_pte(pfn_pa(pfn_64k_l2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_64k_l2), 0, mk_64k_table_pte(pfn_pa(pfn_64k_l3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_64k_l3), 0,
				  mk_64k_l3_pte(pfn_pa(pfn_64k_data), PTE_SLOT7_URW), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_64k_l3), 5000,
				  mk_64k_l3_pte(pfn_pa(pfn_64k_data), PTE_SLOT7_URW), 3) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_64k_l3 + 0]) == 1);
	assert(gl2_fr_valid_cnt(env.frames[pfn_64k_l3 + 2]) == 1);
	for (uint32_t q = 0; q < 4; q++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_64k_data + q]) == 2);

	/* Switch to 64 KiB user root (L1, T0SZ=16) */
	uint64_t cfg_64k_l1 = GL2_PT_SWITCH_USE_GRANULE |
			      ((uint64_t)GL2_PT_GRANULE_64K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16ULL;

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_64k_l1), 10, cfg_64k_l1,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_64K);
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u16_root), 11, cfg_16k_l0,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_16K);

	/* Retype 64K L3 blocked while quarter 2 still has valid_cnt == 1, succeeds once cleared */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_64k_l2), 0, 0, 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_64k_l3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_64k_l3), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_64k_l3), 5000, 0, 3) == GL2_PT_OK);
	for (uint32_t q = 0; q < 4; q++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_64k_data + q]) == 0);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_64k_l3), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	for (uint32_t q = 0; q < 4; q++)
		assert(gl2_fr_type(env.frames[pfn_64k_l3 + q]) == GL2_PT_FRAME_ORDINARY);

	env_destroy(&env);
}

/* --- Round 4: GL2_PT_OP_WRITE_RANGE (SET / CLEAR / CHPROT + rollback + bounds) --- */

static void test_round4_write_range_set_clear_chprot(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l2 = 500;
	const uint64_t pfn_l3 = 501;
	const uint64_t pfn_run = 510; /* 8 ordinary frames: 510..517 */
	uint64_t aux = 0;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);

	/* Bounds enforcement: count == 0, count > MAX_RANGE (513), > 1 L2 32 MiB block */
	uint64_t mode_set_l3 = 3ULL | ((uint64_t)GL2_PT_RANGE_SET << GL2_PT_RANGE_MODE_SHIFT);
	uint64_t mode_clr_l3 = 3ULL | ((uint64_t)GL2_PT_RANGE_CLEAR << GL2_PT_RANGE_MODE_SHIFT);
	uint64_t mode_chp_l3 = 3ULL | ((uint64_t)GL2_PT_RANGE_CHPROT << GL2_PT_RANGE_MODE_SHIFT);
	uint64_t mode_set_l2 = 2ULL | ((uint64_t)GL2_PT_RANGE_SET << GL2_PT_RANGE_MODE_SHIFT);

	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), (0ULL << 32) | 0ULL,
				  0, 0, mode_set_l3, &aux) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), ((uint64_t)(GL2_PT_MAX_RANGE + 1U) << 32) | 0ULL,
				  0, 0, mode_clr_l3, &aux) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l2), (2ULL << 32) | 0ULL,
				  mk_l2_blk_pte(pfn_pa(2048), PTE_SLOT3_KRW), GL2_PT_L2_BLOCK_SIZE,
				  mode_set_l2, &aux) == GL2_PT_ERR_INVAL);

	/* SET all-or-nothing rollback: stride hits MONITOR frame (PFN 21 STACKS) at relative index 1 */
	uint64_t bad_first = mk_l3_pte(pfn_pa(20), PTE_SLOT3_KRW); /* 20=MBOX(ord), 21=STACK(mon), 22=STACK(mon) */

	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), (3ULL << 32) | 10ULL,
				  bad_first, GL2_PT_PAGE_SIZE, mode_set_l3, &aux) == GL2_PT_ERR_ACCES);
	assert(aux == 1 && pfn_va(&env, pfn_l3)[10] == 0 && gl2_fr_ref_cnt(env.frames[20]) == 0);

	/* SET 8 contiguous L3 pages with KRW + DBM + AF */
	uint64_t first_krw = mk_l3_pte(pfn_pa(pfn_run), PTE_SLOT3_KRW) | GL2_PTE_DBM;

	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), (8ULL << 32) | 10ULL,
				  first_krw, GL2_PT_PAGE_SIZE, mode_set_l3, &aux) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 8);
	for (uint32_t i = 0; i < 8; i++) {
		assert(pfn_va(&env, pfn_l3)[10 + i] == (first_krw + (uint64_t)i * GL2_PT_PAGE_SIZE));
		assert(gl2_fr_ref_cnt(env.frames[pfn_run + i]) == 1);
	}

	/* CHPROT forbidden OA/VALID mask rejected */
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), (8ULL << 32) | 10ULL,
				  0, GL2_PT_PAGE_SIZE, mode_chp_l3, &aux) == GL2_PT_ERR_INVAL);

	/* CHPROT write-protect (clear DBM, set AP_RO -> slot 11 KRO) across slots 8..19 (includes holes!) */
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), (12ULL << 32) | 8ULL,
				  GL2_PTE_DBM, GL2_PTE_AP_RO, mode_chp_l3, &aux) == GL2_PT_OK);
	assert((aux & (GL2_PT_RANGE_ACC_AF | GL2_PT_RANGE_ACC_DIRTY | GL2_PT_RANGE_ACC_DBM)) ==
	       (GL2_PT_RANGE_ACC_AF | GL2_PT_RANGE_ACC_DIRTY | GL2_PT_RANGE_ACC_DBM));
	assert((aux >> GL2_PT_RANGE_ACC_CNT_SHIFT) == 8ULL);
	for (uint32_t i = 0; i < 8; i++) {
		assert(gl2_fr_ref_cnt(env.frames[pfn_run + i]) == 0);
		assert((pfn_va(&env, pfn_l3)[10 + i] & GL2_PTE_AP_RO) != 0);
	}

	/* CHPROT attempting illegal KRX on ORDINARY pages fails all-or-nothing */
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), (8ULL << 32) | 10ULL,
				  GL2_PTE_PXN, 0, mode_chp_l3, &aux) == GL2_PT_ERR_ACCES);
	assert(aux == 0 && (pfn_va(&env, pfn_l3)[10] & GL2_PTE_PXN) != 0);

	/* CLEAR slots 8..19 -> zeroes all 8 leaves, returns AF (not DIRTY since write-protected) + count 8 */
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), (12ULL << 32) | 8ULL,
				  0, 0, mode_clr_l3, &aux) == GL2_PT_OK);
	assert((aux & (GL2_PT_RANGE_ACC_AF | GL2_PT_RANGE_ACC_DIRTY | GL2_PT_RANGE_ACC_DBM)) ==
	       GL2_PT_RANGE_ACC_AF);
	assert((aux >> GL2_PT_RANGE_ACC_CNT_SHIFT) == 8ULL);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 0);

	env_destroy(&env);
}

/* --- Register-level bring-up mode (GL2_PT_MODE_REGS), SWITCH_USER_ROOT TCR mask, diagnostics --- */

static void test_regs_mode_lifecycle_and_structural_checks(void)
{
	struct test_env env;

	memset(&env, 0, sizeof(env));
	env.ram = aligned_alloc(GL2_PT_PAGE_SIZE, TEST_RAM_SIZE);
	assert(env.ram != NULL);
	memset(env.ram, 0, TEST_RAM_SIZE);

	/* Build mon_ttbr0 with ft_size == 0 (no frame table allocated in REGS mode) */
	uint64_t need = gl2_pt_mon_ttbr0_bytes(TEST_RAM_BASE, TEST_RAM_SIZE, 0ULL, true);

	assert(need > 0);
	uint8_t *ttbr0_buf = aligned_alloc(GL2_PT_PAGE_SIZE, need);

	assert(ttbr0_buf != NULL);
	assert(gl2_pt_build_mon_ttbr0(ttbr0_buf, TEST_RAM_BASE + 0x200000ULL, need,
				      TEST_RAM_BASE, TEST_RAM_SIZE, 0ULL, 0ULL,
				      GL2_PT_MON_PHYS_VA_BASE, 0ULL,
				      TEST_RAM_BASE + 0x40000ULL) == GL2_PT_OK);
	free(ttbr0_buf);

	struct gl2_pt_boot_info boot = {
		.ram_base = TEST_RAM_BASE,
		.ram_size = TEST_RAM_SIZE,
		.carveout_pa = TEST_RAM_BASE,
		.carveout_size = GL2_MON_WIN_TOTAL_SIZE,
		.frame_table_pa = 0ULL,
		.frame_table_size = 0ULL,
		.frame_count = TEST_RAM_PAGES,
		.user_root_level = 0U,
		.kernel_root_level = 0U,
		.mon_ttbr0_pa = TEST_RAM_BASE + 0x200000ULL,
		.mon_ttbr0_size = need,
		.mon_phys_va_base = (uint64_t)(uintptr_t)env.ram,
		.mon_ft_va_base = 0ULL,
		.mon_asid = TEST_MON_ASID,
		.mode = GL2_PT_MODE_REGS,
	};
	assert(gl2_pt_init_boot(&env.pt, &boot) == GL2_PT_OK);
	env.pt.host_ops = &TEST_HOST_OPS;
	env.pt.host_opaque = &env;

	/* VERSION & GET_CAPS expose REGS mode clearly and clear page-table feature bits */
	uint64_t feats = 0, cap = 0;

	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1 | GL2_PT_FEAT_LOCKED_EL0, &feats) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feats & GL2_PT_FEAT_READY) != 0);
	assert((feats & GL2_PT_FEAT_REGS_MODE) != 0);
	assert((feats & GL2_PT_FEAT_DIAG) != 0);
	assert((feats & GL2_PT_FEAT_REG_OPS) != 0);
	assert((feats & GL2_PT_FEAT_ACTIVE) == 0);
	assert((feats & (GL2_PT_FEAT_L2_BLOCKS | GL2_PT_FEAT_BATCH | GL2_PT_FEAT_XCHG |
			 GL2_PT_FEAT_WRITE_RANGE | GL2_PT_FEAT_PARK)) == 0);

	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MODE, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_MODE_REGS);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_FRAME_TABLE_PA, &cap) == GL2_PT_OK && cap == 0);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_DIAG_RO_OFF, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_DIAG_RO_OFF);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_DIAG_RO_SIZE, &cap) == GL2_PT_OK &&
	       cap == sizeof(struct gl2_pt_diag_view));

	/* SET_LAYOUT activates directly in REGS mode (no ADOPT) */
	assert(gl2_pt_set_layout_ex(&env.pt, 0ULL, TEST_SPRR_EL1,
				    0xFFFF800000100000ULL) == GL2_PT_OK);
	assert(env.pt.active == 1U && env.pt.monitor_va_base == 0xFFFF800000100000ULL);
	assert(gl2_pt_version(&env.pt, 0, &feats) == (int64_t)GL2_PT_ABI_VERSION);
	assert((feats & GL2_PT_FEAT_ACTIVE) != 0);

	/* All page-table ops return distinct GL2_PT_ERR_OPNOTSUPP (-95) in REGS mode */
	uint64_t aux = 0;

	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(100),
					 GL2_PT_ADOPT_KERNEL, 0) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(100), GL2_PT_FRAME_PT, 3, 0) ==
	       GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(100), 0, 0, 3) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(100), 1, 0, &aux) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_xchg_entry(&env.pt, 0, pfn_pa(100), 0, 0, 3, &aux) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(100), 0, 0, 0, 3, &aux) ==
	       GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(100), 1, 0, NULL, NULL, &aux) ==
	       GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(100), (1ULL << 32) | 0ULL, 0, 0, 3, &aux) ==
	       GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_park(&env.pt, 0) == GL2_PT_ERR_OPNOTSUPP);

	/* Arm boot CPU with TTBR1.CnP=1, SPRR_UMASK0=0x800, and arbitrary untyped TTBR0 */
	uint64_t kroot = pfn_pa(60);
	struct gl2_pt_arm_regs regs = make_valid_host_regs(kroot, false);

	regs.ttbr1_el1 = kroot | 1ULL; /* CnP=1 */
	regs.ttbr0_el1 = (7ULL << 48) | pfn_pa(70); /* untyped user root accepted in REGS */
	regs.tcr_el1 &= ~GL2_TCR_EPD0;
	regs.sprr_umask0 = 0x800ULL;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &regs, host_arm_hw, &env) == GL2_PT_OK);
	assert(env.pt.kernel_root_pa == kroot);
	assert(env.pt.host_ttbr1_cnp == 1U);
	assert(env.pt.host_sprr_umask0 == 0x800ULL);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &regs, host_arm_hw, &env) == GL2_PT_ERR_BUSY);

	/* Structural register checks stay enforced in REGS mode */
	/* SCTLR_EL1: TIDCP (bit 63) allowed, clearing M (bit 0) rejected */
	assert(gl2_pt_set_sctlr(&env.pt, 0, regs.sctlr_el1 | (1ULL << 63)) == GL2_PT_OK);
	assert(gl2_pt_set_sctlr(&env.pt, 0, regs.sctlr_el1 & ~GL2_SCTLR_M) == GL2_PT_ERR_ACCES);

	/* TCR_EL1: TG0/T0SZ/EPD0 allowed, TG0=11 rejected, immutable TG1 rejected */
	uint64_t slot_tcr = regs.tcr_el1;

	assert(gl2_pt_set_tcr(&env.pt, 0,
			      (regs.tcr_el1 & ~GL2_TCR_TG0_MASK) | GL2_TCR_TG0_4K,
			      &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert(gl2_pt_set_tcr(&env.pt, 0, regs.tcr_el1 | GL2_TCR_TG0_MASK, &slot_tcr) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_tcr(&env.pt, 0, regs.tcr_el1 | GL2_TCR_EPD1, &slot_tcr) ==
	       GL2_PT_ERR_ACCES);

	/* MAIR & USER_PERM structural checks (real Linux APPLE_SPRR_USER_RX + slot-9 RW reject) */
	assert(gl2_pt_set_mair(&env.pt, 0, regs.mair_el1) == GL2_PT_OK);
	assert(gl2_pt_set_mair(&env.pt, 0, regs.mair_el1 ^ 0xFFULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_user_perm(&env.pt, 0, 0xA0500090F0D00000ULL) == GL2_PT_OK);
	assert(gl2_pt_set_user_perm(&env.pt, 0, 0xA05000F0F0D00000ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_user_perm(&env.pt, 0, 0xA0500090F0D0000FULL) == GL2_PT_ERR_ACCES);

	/* Stage-2 & KVM ops accept any aligned root while enforcing HCR/VTCR checks */
	uint64_t s2_untyped = pfn_pa(90);
	uint64_t vtcr_l1 = GL2_VTCR_TG0_16K | (2ULL << GL2_VTCR_SL0_SHIFT) | 24ULL;
	uint64_t guest_hcr = (1ULL << 34) | (1ULL << 20) | (1ULL << 1) | (1ULL << 0);

	assert(gl2_pt_set_stage2(&env.pt, 0, s2_untyped, (5ULL << 48), vtcr_l1) == GL2_PT_OK);
	assert(gl2_pt_set_stage2(&env.pt, 0, s2_untyped + 8ULL, 0, vtcr_l1) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, s2_untyped, (5ULL << 48), vtcr_l1,
				      guest_hcr & ~(1ULL << 20), 0ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, s2_untyped, (5ULL << 48), vtcr_l1,
				      guest_hcr, 0x3ULL) == GL2_PT_OK);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, GL2_PT_LEAVE_UNPIN_S2) == GL2_PT_OK);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, s2_untyped, (5ULL << 48),
				  GL2_PT_S2_TLBI_VMALLS12, 0, 0) == GL2_PT_OK);

	/* AT_EXEC accepts untyped s2 root in REGS mode */
	uint64_t at_req_pa = pfn_pa(95);
	struct gl2_pt_at_req *at_req = (struct gl2_pt_at_req *)(env.ram + (at_req_pa - TEST_RAM_BASE));

	memset(at_req, 0, sizeof(*at_req));
	at_req->s2_root_pa = s2_untyped;
	at_req->vttbr_meta = (5ULL << 48);
	at_req->vtcr_el2 = vtcr_l1;
	at_req->hcr_el2 = (1ULL << 34) | (1ULL << 0); /* E2H|VM, TGE=0, TIDCP=0 */
	at_req->vaddr = 0x10000ULL;
	at_req->at_op = GL2_PT_AT_S1E1R;
	at_req->flags = GL2_PT_AT_F_SWITCH_S2;
	uint64_t par = 0;

	assert(gl2_pt_at_exec(&env.pt, 0, at_req_pa, 0, &par) == GL2_PT_OK);
	assert(env.at_exec_calls == 1);

	/* Secondary start, sleep entry, and wake cycle in REGS mode */
	uint64_t req_pa = pfn_pa(96);
	struct gl2_pt_cpu_start_req *sreq =
		(struct gl2_pt_cpu_start_req *)(env.ram + (req_pa - TEST_RAM_BASE));

	memset(sreq, 0, sizeof(*sreq));
	sreq->kernel_root_pa = kroot; /* pure PA; monitor normalizes CnP from boot CPU */
	sreq->tcr_el1 = regs.tcr_el1 | GL2_TCR_EPD0;
	sreq->mair_el1 = regs.mair_el1;
	sreq->sctlr_el1 = regs.sctlr_el1;
	sreq->vbar_el1 = 0xFFFF800000200000ULL;
	sreq->entry_va = 0xFFFF800000201000ULL; /* untyped VA accepted in REGS mode */
	sreq->context_arg = 0xCAFEBABEULL;

	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, req_pa, 0) == GL2_PT_OK);

	/* Structural rejection still applies to SET_CPU_START in REGS mode */
	sreq->entry_va = 0ULL;
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, req_pa, 0) == GL2_PT_ERR_INVAL);
	sreq->entry_va = 0xFFFF800000201000ULL;
	sreq->tcr_el1 &= ~GL2_TCR_EPD0;
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, req_pa, 0) == GL2_PT_ERR_ACCES);

	struct gl2_pt_cpu_start_req out_req;

	assert(gl2_pt_cpu_reset_enter(&env.pt, 1, host_arm_hw, &env, &out_req) == GL2_PT_OK);
	assert(env.pt.cpus[1].cpu_state == GL2_PT_CPU_ARMED);
	assert(out_req.kernel_root_pa == (kroot | 1ULL)); /* CnP normalized */
	assert(out_req.context_arg == 0xCAFEBABEULL);

	/* Sleep entry & deep-sleep wake on CPU 1 (fresh SET_CPU_START required after boot consumed it) */
	assert(env.pt.cpus[1].start_req_valid == 0);
	assert(gl2_pt_prepare_sleep(&env.pt, 1, 0) == GL2_PT_OK);
	assert(env.pt.cpus[1].cpu_state == GL2_PT_CPU_PARKED_SLEEP);
	assert(gl2_pt_cpu_reset_enter(&env.pt, 1, host_arm_hw, &env, &out_req) == GL2_PT_ERR_IO);
	sreq->tcr_el1 = regs.tcr_el1 | GL2_TCR_EPD0;
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, req_pa, 0) == GL2_PT_OK);
	assert(gl2_pt_cpu_reset_enter(&env.pt, 1, host_arm_hw, &env, &out_req) == GL2_PT_OK);
	assert(env.pt.cpus[1].cpu_state == GL2_PT_CPU_REARMED);

	free(env.ram);
}

static void test_switch_user_root_tcr_mask_and_cnp(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_u16 = 600;
	const uint64_t pfn_u4k = 601;
	const uint64_t pfn_k0 = 602;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_k0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u16), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u4k), GL2_PT_FRAME_USER_4K_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_k0);
	setup_test_vbars(&env, pfn_k0, false);

	struct gl2_pt_arm_regs host_regs = make_valid_host_regs(pfn_pa(pfn_k0), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &host_regs, host_arm_hw, &env) == GL2_PT_OK);

	uint64_t slot_ttbr0 = 0;
	uint64_t slot_tcr = host_regs.tcr_el1;
	uint64_t tlbi_before = env.tlbi_local_count;

	/* v1.4 switch_user_root_tcr: 16K -> 4K via (tcr_clear=TG0_MASK, tcr_set=TG0_4K) */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u4k),
					  15ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_TG0_MASK, GL2_TCR_TG0_4K,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((15ULL << 48) | pfn_pa(pfn_u4k)));
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert(env.tlbi_local_count == tlbi_before + 1);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4k]) == 1);

	/* Switch back 4K -> 16K with CnP flag set */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16),
					  16ULL | GL2_PT_SWITCH_F_CNP | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_TG0_MASK, GL2_TCR_TG0_16K,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((16ULL << 48) | pfn_pa(pfn_u16) | 1ULL));
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_16K);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4k]) == 0);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u16]) == 1);

	/* Negative cases: mon_asid, unknown x2 flag, immutable TCR bit, invalid TG0=11, untyped root */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16),
					  TEST_MON_ASID | GL2_PT_SWITCH_F_TCR_MASK,
					  0, 0, &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16),
					  17ULL | (1ULL << 18),
					  0, 0, &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16),
					  17ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  0, GL2_TCR_EPD1, &slot_ttbr0, &slot_tcr) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16),
					  17ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_TG0_MASK, GL2_TCR_TG0_MASK,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(605),
					  17ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_TG0_MASK, GL2_TCR_TG0_4K,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);

	env_destroy(&env);
}

static void test_per_cpu_diag_counters_and_last_err(void)
{
	struct test_env env;
	struct gl2_pt_diag_view diag;
	uint64_t val = 0;

	env_init(&env);
	gl2_pt_diag_init(&diag, GL2_PT_MODE_REGS);
	assert(diag.magic == GL2_PT_DIAG_MAGIC);
	assert(diag.abi_version == GL2_PT_ABI_VERSION);
	assert(diag.mode == GL2_PT_MODE_REGS);
	assert(diag.cpu_stride == 320U);

	/* Record calls on CPU 0 and CPU 1 */
	gl2_pt_diag_record(&diag, 0, GL2_PT_OP_SWITCH_USER_ROOT, 0x1000, 5, GL2_PT_OK);
	gl2_pt_diag_record(&diag, 0, GL2_PT_OP_SWITCH_USER_ROOT, 0x2000, 6, GL2_PT_OK);
	gl2_pt_diag_record(&diag, 0, GL2_PT_OP_SET_HCR, 0xDEADULL, 0ULL, GL2_PT_ERR_ACCES);
	/* Successful call afterwards must NOT overwrite last_err */
	gl2_pt_diag_record(&diag, 0, GL2_PT_OP_SET_SCTLR, 0x1234ULL, 0ULL, GL2_PT_OK);
	/* Failed GET_LAST_ERR itself must NOT overwrite last_err */
	gl2_pt_diag_record(&diag, 0, GL2_PT_OP_GET_LAST_ERR, 99, 0, GL2_PT_ERR_INVAL);

	gl2_pt_diag_record(&diag, 1, GL2_PT_OP_WRITE_ENTRY, 0x4000, 1, GL2_PT_ERR_OPNOTSUPP);

	/* Verify GET_STATS on CPU 0 (via SELF) and CPU 1 (explicit) */
	assert(gl2_pt_get_stats(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				GL2_PT_OP_SWITCH_USER_ROOT, 0, &val) == GL2_PT_OK && val == 2);
	assert(gl2_pt_get_stats(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				GL2_PT_STAT_TOTAL_CALLS, 0, &val) == GL2_PT_OK && val == 5);
	assert(gl2_pt_get_stats(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				GL2_PT_STAT_TOTAL_ERRORS, 0, &val) == GL2_PT_OK && val == 1);
	assert(gl2_pt_get_stats(&env.pt, &diag, 0, 1, GL2_PT_OP_WRITE_ENTRY, 0, &val) ==
	       GL2_PT_OK && val == 1);
	assert(gl2_pt_get_stats(&env.pt, &diag, 0, 32, GL2_PT_STAT_TOTAL_CALLS, 0, &val) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_get_stats(&env.pt, &diag, 0, 0, 0x9999, 0, &val) == GL2_PT_ERR_INVAL);

	/* Verify GET_LAST_ERR fields on CPU 0 and CPU 1 */
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				   GL2_PT_ERR_INFO_SUMMARY, 0, &val) == GL2_PT_OK);
	assert((int32_t)(val & 0xFFFFFFFFULL) == GL2_PT_ERR_ACCES);
	assert(((val >> 32) & 0xFFFFULL) == GL2_PT_OP_SET_HCR);
	assert(((val >> 48) & 0xFFFFULL) == 1ULL);

	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, 0, GL2_PT_ERR_INFO_ARG0, 0, &val) ==
	       GL2_PT_OK && val == 0xDEADULL);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, 0, GL2_PT_ERR_INFO_CODE, 0, &val) ==
	       GL2_PT_OK && (int64_t)val == GL2_PT_ERR_ACCES);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, 1, GL2_PT_ERR_INFO_CODE, 0, &val) ==
	       GL2_PT_OK && (int64_t)val == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, 1, GL2_PT_ERR_INFO_OP, 0, &val) ==
	       GL2_PT_OK && val == GL2_PT_OP_WRITE_ENTRY);

	/* Clear flag zeroes last_err fields while preserving monotonic seq */
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, 0, GL2_PT_ERR_INFO_CODE,
				   GL2_PT_ERR_F_CLEAR, &val) == GL2_PT_OK &&
	       (int64_t)val == GL2_PT_ERR_ACCES);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, 0, GL2_PT_ERR_INFO_CODE, 0, &val) ==
	       GL2_PT_OK && val == 0);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, 0, GL2_PT_ERR_INFO_SEQ, 0, &val) ==
	       GL2_PT_OK && val == 1);

	/* Reset flag clears per-CPU op counts */
	assert(gl2_pt_get_stats(&env.pt, &diag, 0, 0, GL2_PT_STAT_TOTAL_CALLS,
				GL2_PT_STAT_F_RESET, &val) == GL2_PT_OK && val == 5);
	assert(gl2_pt_get_stats(&env.pt, &diag, 0, 0, GL2_PT_STAT_TOTAL_CALLS, 0, &val) ==
	       GL2_PT_OK && val == 0);
	assert(gl2_pt_get_stats(&env.pt, &diag, 0, 0, GL2_PT_OP_SWITCH_USER_ROOT, 0, &val) ==
	       GL2_PT_OK && val == 0);

	env_destroy(&env);
}

static void sim_pcr0_extend(uint8_t pcr0[32], const void *data, size_t len)
{
	uint8_t d[32];
	uint8_t pair[64];

	ftpm_sha256_once(data, len, d);
	memcpy(pair, pcr0, 32);
	memcpy(pair + 32, d, 32);
	ftpm_sha256_once(pair, 64, pcr0);
}

static void test_nonvital_blob_verify_and_fallback(void)
{
	uint8_t ftpm_blob[256];
	uint8_t ptmon_blob[4096];
	uint8_t expected_sha[32];
	uint8_t actual_sha[32];
	const char *ver = "aura-test-v1";

	for (size_t i = 0; i < sizeof(ftpm_blob); i++)
		ftpm_blob[i] = (uint8_t)(0xA5U ^ i);
	for (size_t i = 0; i < sizeof(ptmon_blob); i++)
		ptmon_blob[i] = (uint8_t)((i * 37U + 13U) & 0xFFU);

	ftpm_sha256_once(ptmon_blob, sizeof(ptmon_blob), expected_sha);

	/* 1. Default boot (ptmon_requested == false): never touches ptmon_blob, no fallback event */
	assert(gl2_ptmon_select_blob(false, false, NULL, 0, NULL, 0, NULL) ==
	       GL2_PTMON_BLOB_FTPM_ONLY);
	assert(gl2_ptmon_select_blob(false, true, NULL, sizeof(ptmon_blob),
				     expected_sha, sizeof(ptmon_blob), NULL) ==
	       GL2_PTMON_BLOB_FTPM_ONLY);
	assert(gl2_ptmon_fallback_event_desc(GL2_PTMON_BLOB_FTPM_ONLY) == NULL);

	/* 2. Unlocked RVBAR: refuses before reading ptmon_blob, records rvbar fallback event */
	assert(gl2_ptmon_select_blob(true, false, NULL, sizeof(ptmon_blob),
				     expected_sha, sizeof(ptmon_blob), NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_RVBAR);
	assert(strcmp(gl2_ptmon_fallback_event_desc(GL2_PTMON_BLOB_FALLBACK_RVBAR),
		      "aura:gl2-ptmon-fallback:rvbar") == 0);

	/* 3. Valid non-vital ptmon blob with locked RVBAR: verified and selected */
	memset(actual_sha, 0, sizeof(actual_sha));
	assert(gl2_ptmon_select_blob(true, true, ptmon_blob, sizeof(ptmon_blob),
				     expected_sha, sizeof(ptmon_blob), actual_sha) ==
	       GL2_PTMON_BLOB_PTMON);
	assert(memcmp(actual_sha, expected_sha, 32) == 0);
	assert(gl2_ptmon_fallback_event_desc(GL2_PTMON_BLOB_PTMON) == NULL);

	/* 4. Single-bit corruption at start, middle, and end -> hash mismatch fallback */
	const size_t flip_offsets[3] = { 0, sizeof(ptmon_blob) / 2, sizeof(ptmon_blob) - 1 };

	for (size_t k = 0; k < 3; k++) {
		size_t off = flip_offsets[k];

		ptmon_blob[off] ^= 0x01U;
		memset(actual_sha, 0, sizeof(actual_sha));
		assert(gl2_ptmon_select_blob(true, true, ptmon_blob, sizeof(ptmon_blob),
					     expected_sha, sizeof(ptmon_blob), actual_sha) ==
		       GL2_PTMON_BLOB_FALLBACK_HASH);
		assert(memcmp(actual_sha, expected_sha, 32) != 0);
		assert(strcmp(gl2_ptmon_fallback_event_desc(GL2_PTMON_BLOB_FALLBACK_HASH),
			      "aura:gl2-ptmon-fallback:hash") == 0);
		ptmon_blob[off] ^= 0x01U;
	}

	/* 5. Length, size-cap, and NULL checks fail closed to hash fallback */
	assert(gl2_ptmon_select_blob(true, true, ptmon_blob, sizeof(ptmon_blob) - 1,
				     expected_sha, sizeof(ptmon_blob), NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_HASH);
	assert(gl2_ptmon_select_blob(true, true, ptmon_blob, sizeof(ptmon_blob) + 1,
				     expected_sha, sizeof(ptmon_blob), NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_HASH);
	assert(gl2_ptmon_select_blob(true, true, ptmon_blob, 0, expected_sha, 0, NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_HASH);
	assert(gl2_ptmon_select_blob(true, true, ptmon_blob, GL2_FTPM_CODE_SIZE + 1,
				     expected_sha, GL2_FTPM_CODE_SIZE + 1, NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_HASH);
	assert(gl2_ptmon_select_blob(true, true, NULL, sizeof(ptmon_blob),
				     expected_sha, sizeof(ptmon_blob), NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_HASH);
	assert(gl2_ptmon_select_blob(true, true, ptmon_blob, sizeof(ptmon_blob),
				     NULL, sizeof(ptmon_blob), NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_HASH);

	/* 6. End-to-end PCR 0 measurement distinction: default vs ptmon vs hash fallback */
	uint8_t pcr0_default[32] = { 0 };
	uint8_t pcr0_ptmon[32] = { 0 };
	uint8_t pcr0_fallback[32] = { 0 };

	/* Default boot (vital fTPM-only blob + version) */
	sim_pcr0_extend(pcr0_default, ftpm_blob, sizeof(ftpm_blob));
	sim_pcr0_extend(pcr0_default, ver, strlen(ver));

	/* Verified ptmon boot (non-vital ptmon blob + version) */
	sim_pcr0_extend(pcr0_ptmon, ptmon_blob, sizeof(ptmon_blob));
	sim_pcr0_extend(pcr0_ptmon, ver, strlen(ver));

	/* Hash-mismatch fallback (vital fTPM-only blob + version + fallback event) */
	const char *fb = gl2_ptmon_fallback_event_desc(GL2_PTMON_BLOB_FALLBACK_HASH);

	sim_pcr0_extend(pcr0_fallback, ftpm_blob, sizeof(ftpm_blob));
	sim_pcr0_extend(pcr0_fallback, ver, strlen(ver));
	sim_pcr0_extend(pcr0_fallback, fb, strlen(fb));

	assert(memcmp(pcr0_default, pcr0_ptmon, 32) != 0);
	assert(memcmp(pcr0_default, pcr0_fallback, 32) != 0);
	assert(memcmp(pcr0_ptmon, pcr0_fallback, 32) != 0);

	/* 7. Copy-to-CODE-then-hash: verify staged bytes, wipe CODE on failure */
	uint8_t code_buf[8192];

	/* 7a. Default-off and RVBAR-unlocked leave CODE untouched and never read source */
	memset(code_buf, 0xCC, sizeof(code_buf));
	assert(gl2_ptmon_stage_and_verify(false, true, code_buf, sizeof(code_buf),
					  NULL, sizeof(ptmon_blob), expected_sha,
					  sizeof(ptmon_blob), NULL) == GL2_PTMON_BLOB_FTPM_ONLY);
	assert(code_buf[0] == 0xCC && code_buf[sizeof(code_buf) - 1] == 0xCC);
	assert(gl2_ptmon_stage_and_verify(true, false, code_buf, sizeof(code_buf),
					  NULL, sizeof(ptmon_blob), expected_sha,
					  sizeof(ptmon_blob), NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_RVBAR);
	assert(code_buf[0] == 0xCC && code_buf[sizeof(code_buf) - 1] == 0xCC);

	/* 7b. Valid stage-and-verify copies into CODE, zeroes tail, and verifies staged copy */
	memset(code_buf, 0xEE, sizeof(code_buf));
	memset(actual_sha, 0, sizeof(actual_sha));
	assert(gl2_ptmon_stage_and_verify(true, true, code_buf, sizeof(code_buf),
					  ptmon_blob, sizeof(ptmon_blob), expected_sha,
					  sizeof(ptmon_blob), actual_sha) == GL2_PTMON_BLOB_PTMON);
	assert(memcmp(actual_sha, expected_sha, 32) == 0);
	assert(memcmp(code_buf, ptmon_blob, sizeof(ptmon_blob)) == 0);
	for (size_t i = sizeof(ptmon_blob); i < sizeof(code_buf); i++)
		assert(code_buf[i] == 0);

	/* 7c. Source mutation after copy into CODE does not affect staged verification */
	uint8_t src_copy[sizeof(ptmon_blob)];

	memcpy(src_copy, ptmon_blob, sizeof(ptmon_blob));
	memset(code_buf, 0, sizeof(code_buf));
	memcpy(code_buf, src_copy, sizeof(src_copy));
	/* Mutate the source buffer after copy (simulates non-vital memory changing post-copy) */
	src_copy[0] ^= 0xFFU;
	src_copy[sizeof(src_copy) - 1] ^= 0xFFU;
	assert(gl2_ptmon_verify_staged(code_buf, sizeof(ptmon_blob), expected_sha,
				       sizeof(ptmon_blob), actual_sha));
	assert(memcmp(actual_sha, expected_sha, 32) == 0);

	/* 7d. Corrupted candidate fails verification and wipes entire CODE before fallback */
	memset(code_buf, 0xDD, sizeof(code_buf));
	assert(gl2_ptmon_stage_and_verify(true, true, code_buf, sizeof(code_buf),
					  src_copy, sizeof(src_copy), expected_sha,
					  sizeof(ptmon_blob), NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_HASH);
	for (size_t i = 0; i < sizeof(code_buf); i++)
		assert(code_buf[i] == 0);

	/* 7e. Length mismatch also wipes pre-existing contents of CODE before fallback */
	memset(code_buf, 0xBB, sizeof(code_buf));
	assert(gl2_ptmon_stage_and_verify(true, true, code_buf, sizeof(code_buf),
					  ptmon_blob, sizeof(ptmon_blob) - 1, expected_sha,
					  sizeof(ptmon_blob), NULL) ==
	       GL2_PTMON_BLOB_FALLBACK_HASH);
	for (size_t i = 0; i < sizeof(code_buf); i++)
		assert(code_buf[i] == 0);

	/* 7f. Simulated loader-init failure after staging wipes entire CODE before fallback */
	assert(gl2_ptmon_stage_and_verify(true, true, code_buf, sizeof(code_buf),
					  ptmon_blob, sizeof(ptmon_blob), expected_sha,
					  sizeof(ptmon_blob), NULL) == GL2_PTMON_BLOB_PTMON);
	assert(code_buf[0] == ptmon_blob[0]);
	gl2_ptmon_wipe_code(code_buf, sizeof(code_buf));
	for (size_t i = 0; i < sizeof(code_buf); i++)
		assert(code_buf[i] == 0);
}

static void test_ptmon_mode_parser_and_precedence(void)
{
	enum aura_ptmon_mode mode = AURA_PTMON_FULL;

	/* Shared value parser: off | regs | on | full */
	assert(aura_ptmon_parse_value("off", 3, &mode) && mode == AURA_PTMON_OFF);
	assert(aura_ptmon_parse_value("regs", 4, &mode) && mode == AURA_PTMON_REGS);
	assert(aura_ptmon_parse_value("on", 2, &mode) && mode == AURA_PTMON_FULL);
	assert(aura_ptmon_parse_value("full", 4, &mode) && mode == AURA_PTMON_FULL);

	/* Unknown / empty / prefix-only values fail and yield OFF */
	mode = AURA_PTMON_FULL;
	assert(!aura_ptmon_parse_value("", 0, &mode) && mode == AURA_PTMON_OFF);
	assert(!aura_ptmon_parse_value("bogus", 5, &mode) && mode == AURA_PTMON_OFF);
	assert(!aura_ptmon_parse_value("regs2", 5, &mode) && mode == AURA_PTMON_OFF);
	assert(!aura_ptmon_parse_value(NULL, 0, &mode) && mode == AURA_PTMON_OFF);

	/* Payload variable alone (no command-line option) */
	assert(aura_ptmon_default_mode() == AURA_PTMON_OFF);
	boot_options_init_ptmon("quiet splash", 13);
	assert(aura_ptmon_mode() == AURA_PTMON_OFF && !aura_ptmon_enabled());
	assert(!aura_ptmon_cmdline_invalid());

	assert(boot_options_set_ptmon_var("regs"));
	assert(aura_ptmon_mode() == AURA_PTMON_REGS && aura_ptmon_enabled());

	/* Later duplicate payload variable overrides earlier one */
	assert(boot_options_set_ptmon_var("full"));
	assert(aura_ptmon_mode() == AURA_PTMON_FULL);
	assert(boot_options_set_ptmon_var("on"));
	assert(aura_ptmon_mode() == AURA_PTMON_FULL);
	assert(boot_options_set_ptmon_var("off"));
	assert(aura_ptmon_mode() == AURA_PTMON_OFF);

	/* Unknown payload variable returns false and forces OFF */
	assert(boot_options_set_ptmon_var("regs"));
	assert(!boot_options_set_ptmon_var("invalid"));
	assert(aura_ptmon_mode() == AURA_PTMON_OFF);

	/* Command line wins when both are present (including explicit aura-ptmon=off) */
	boot_options_init_ptmon("aura-ptmon=off", 15);
	assert(!aura_ptmon_cmdline_invalid());
	assert(boot_options_set_ptmon_var("regs"));
	assert(aura_ptmon_mode() == AURA_PTMON_OFF);

	boot_options_init_ptmon("aura-ptmon=regs", 16);
	assert(!aura_ptmon_cmdline_invalid());
	assert(boot_options_set_ptmon_var("full"));
	assert(aura_ptmon_mode() == AURA_PTMON_REGS);

	boot_options_init_ptmon("aura-ptmon", 11);
	assert(!aura_ptmon_cmdline_invalid());
	assert(boot_options_set_ptmon_var("off"));
	assert(aura_ptmon_mode() == AURA_PTMON_FULL);

	/* Unknown command-line value is treated as OFF, flagged invalid, and still wins over var */
	boot_options_init_ptmon("aura-ptmon=nope", 16);
	assert(aura_ptmon_cmdline_invalid());
	assert(aura_ptmon_mode() == AURA_PTMON_OFF);
	assert(boot_options_set_ptmon_var("regs"));
	assert(aura_ptmon_mode() == AURA_PTMON_OFF);

	/* Valid later command-line token clears invalid flag */
	boot_options_init_ptmon("aura-ptmon=nope aura-ptmon=regs", 32);
	assert(!aura_ptmon_cmdline_invalid());
	assert(aura_ptmon_mode() == AURA_PTMON_REGS);

	/* PCR 0 mode-event distinction: regs vs full vs default */
	uint8_t pcr0_regs[32] = { 0 };
	uint8_t pcr0_full[32] = { 0 };
	const char *blob_stub = "ptmon-code";
	const char *ver = "aura-test-v1";
	const char *m_regs = "aura:gl2-ptmon-mode:regs";
	const char *m_full = "aura:gl2-ptmon-mode:full";

	sim_pcr0_extend(pcr0_regs, blob_stub, strlen(blob_stub));
	sim_pcr0_extend(pcr0_regs, ver, strlen(ver));
	sim_pcr0_extend(pcr0_regs, m_regs, strlen(m_regs));

	sim_pcr0_extend(pcr0_full, blob_stub, strlen(blob_stub));
	sim_pcr0_extend(pcr0_full, ver, strlen(ver));
	sim_pcr0_extend(pcr0_full, m_full, strlen(m_full));

	assert(memcmp(pcr0_regs, pcr0_full, 32) != 0);
}

static void test_concatenated_stage2_roots_and_sctlr_late_bits(void)
{
	struct test_env env;

	env_init(&env);

	/* Version is v1.7 (>= v1.4), and GET_CAPS exposes the updated SCTLR mask */
	uint64_t feat = 0, sctlr_mask = 0;

	assert(gl2_pt_version(&env.pt, 0, &feat) == 0x00010013LL);
	assert(gl2_pt_version(&env.pt, 0, &feat) >= 0x00010004LL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_SCTLR_MUTABLE_MASK, &sctlr_mask) == GL2_PT_OK);
	assert(sctlr_mask == GL2_PT_SCTLR_MUTABLE_MASK);
	assert(sctlr_mask == 0x980417D8C8002000ULL);

	const uint64_t pfn_kroot = 100;
	const uint64_t pfn_kl1 = 101;
	const uint64_t pfn_kl2 = 102;
	const uint64_t pfn_kl3 = 103;
	const uint64_t pfn_kexec = 110;
	const uint64_t pfn_req = 120;
	/* Align 16-page Stage-2 root block to 256 KiB (16 frames) */
	const uint64_t pfn_s2_base = 256;
	struct scan_cfg scan = { .reject_word = 0, .pages_scanned = 0 };

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_kexec), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kroot), 0,
				  mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0,
				  mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0,
				  mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 10,
				  mk_l3_pte(pfn_pa(pfn_kexec), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, true);

	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	/* Clear the four late-enabled SCTLR bits in baseline to simulate early boot arming */
	const uint64_t late_bits = (1ULL << 36) | /* BT1 */
				   (1ULL << 50) | /* EnFPM */
				   (1ULL << 59) | /* MSCEn */
				   (1ULL << 60);  /* EnTP2 */
	base.sctlr_el1 &= ~late_bits;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	/* --- SCTLR_EL1 late feature enables --- */
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 | (1ULL << 36)) == GL2_PT_OK);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 | (1ULL << 50)) == GL2_PT_OK);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 | (1ULL << 59)) == GL2_PT_OK);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 | (1ULL << 60)) == GL2_PT_OK);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 | late_bits) == GL2_PT_OK);
	assert(env.last_sctlr == (base.sctlr_el1 | late_bits));

	/* Forbidden SCTLR bits remain strictly rejected (SPAN is tested separately as clear-only) */
	const uint64_t forbidden_bits[] = {
		1ULL << 0,  /* M */
		1ULL << 2,  /* C */
		1ULL << 12, /* I */
		1ULL << 19, /* WXN */
		1ULL << 24, /* E0E */
		1ULL << 25, /* EE */
		1ULL << 57, /* EPAN */
	};
	for (size_t i = 0; i < sizeof(forbidden_bits) / sizeof(forbidden_bits[0]); i++) {
		assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 ^ forbidden_bits[i]) ==
		       GL2_PT_ERR_ACCES);
	}

	/* SET_CPU_START accepts post-setup_system_features() SCTLR_EL1 with all 4 bits set */
	struct gl2_pt_cpu_start_req *sreq = (struct gl2_pt_cpu_start_req *)pfn_va(&env, pfn_req);

	memset(sreq, 0, sizeof(*sreq));
	sreq->kernel_root_pa = pfn_pa(pfn_kroot);
	sreq->tcr_el1 = base.tcr_el1 | GL2_TCR_EPD0;
	sreq->mair_el1 = base.mair_el1;
	sreq->sctlr_el1 = base.sctlr_el1 | late_bits;
	sreq->vbar_el1 = TEST_HOST_VBAR_VA;
	sreq->entry_va = 0xFFFF000000000000ULL + (10ULL << GL2_PT_PAGE_SHIFT);
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_OK);

	/* --- Concatenated Stage-2 roots (16 KiB granule, FULL mode) --- */
	uint64_t vmid_meta = (12ULL << 48);
	uint64_t guest_hcr = GL2_PT_HCR_GUEST_MUST_SET;
	uint64_t vtcr_l2_16 = mk_valid_vtcr(2, 24); /* SL0=1 (L2), T0SZ=24 -> 40-bit IPA, 16 pages */

	/* Type all 16 contiguous pages as S2_PT L2 roots */
	for (uint32_t i = 0; i < 16; i++) {
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + i),
				     GL2_PT_FRAME_S2_PT, 2, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	}

	/* Misaligned base (16 KiB aligned, not 256 KiB aligned) refused for 16-page root */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base + 1), vmid_meta,
				 vtcr_l2_16) == GL2_PT_ERR_INVAL);

	/* Off-by-one T0SZ boundaries at L2: 23 (needs 32 pages) and 39 (0 bits at L2) refused */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(2, 23)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(2, 39)) == GL2_PT_ERR_INVAL);

	/* Off-by-one T0SZ at L0 (15, 17), L1 (15, 28), L3 (34, 49) refused */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(0, 15)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(0, 17)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(1, 15)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(1, 28)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(3, 34)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(3, 49)) == GL2_PT_ERR_INVAL);

	/* Valid L2 T0SZ=24 (16 pages): pins all 16 pages together */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 vtcr_l2_16) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 16U);
	for (uint32_t i = 0; i < 16; i++) {
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 1U);
		/* Cannot retype any pinned page of the 16 back to ORDINARY */
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + i),
				     GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);
	}

	/* STAGE2_TLBI on active 16-page root keeps all 16 pin counts balanced at 1 */
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				  GL2_PT_S2_TLBI_VMALLS12, 0, 0) == GL2_PT_OK);
	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 1U);

	/* ENTER_GUEST_CTX + LEAVE_GUEST_CTX(UNPIN_S2) unpins all 16 pages */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, 0, 0, 0, guest_hcr, 0) == GL2_PT_OK);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, GL2_PT_LEAVE_UNPIN_S2) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pa == 0);
	assert(env.pt.cpus[0].active_s2_root_pages == 0);
	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 0U);

	/* AT_EXEC(SWITCH_S2) with 16-page root pins and unpins all 16 */
	struct gl2_pt_at_req *atreq = (struct gl2_pt_at_req *)pfn_va(&env, pfn_req);

	memset(atreq, 0, sizeof(*atreq));
	atreq->at_op = GL2_PT_AT_S1E1R;
	atreq->vaddr = 0x1000ULL;
	atreq->hcr_el2 = GL2_HCR_E2H | GL2_HCR_VM;
	atreq->s2_root_pa = pfn_pa(pfn_s2_base);
	atreq->vttbr_meta = vmid_meta;
	atreq->vtcr_el2 = vtcr_l2_16;
	atreq->flags = GL2_PT_AT_F_SWITCH_S2;
	uint64_t par = 0;

	assert(gl2_pt_at_exec(&env.pt, 0, pfn_pa(pfn_req), 0, &par) == GL2_PT_OK);
	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 0U);

	/* Other valid L2 concatenated counts: T0SZ=25 (8), 26 (4), 27 (2), 28 (1), 38 (1) */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(2, 25)) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 8U);
	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == (i < 8 ? 1U : 0U));

	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(2, 26)) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 4U);
	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == (i < 4 ? 1U : 0U));

	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(2, 27)) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 2U);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(2, 38)) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 1U);
	assert(gl2_pt_set_stage2(&env.pt, 0, 0, 0, 0) == GL2_PT_OK);

	/* One page of the 16 has wrong type -> refused and earlier pages rolled back to 0 pins */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + 11),
			     GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 vtcr_l2_16) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				      vtcr_l2_16, guest_hcr, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_at_exec(&env.pt, 0, pfn_pa(pfn_req), 0, &par) == GL2_PT_ERR_ACCES);
	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 0U);

	/* Restore page 11, load 16-page root, then PREPARE_SLEEP unpins all 16 */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + 11),
			     GL2_PT_FRAME_S2_PT, 2, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 vtcr_l2_16) == GL2_PT_OK);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_OK);
	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 0U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base),
			     GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_PERM);

	/* Verify concatenated L1 (T0SZ=16 -> 2 pages) and L3 (T0SZ=35 -> 16 pages, T0SZ=48 -> 1) */
	assert(gl2_pt_arm_cpu(&env.pt, 0, GL2_PT_ARM_REARM, &base, host_arm_hw, &env) == GL2_PT_OK);
	for (uint32_t i = 0; i < 16; i++) {
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + i),
				     GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	}
	for (uint32_t i = 0; i < 2; i++) {
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + i),
				     GL2_PT_FRAME_S2_PT, 1, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	}
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(1, 16)) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 2U);
	assert(gl2_pt_set_stage2(&env.pt, 0, 0, 0, 0) == GL2_PT_OK);
	for (uint32_t i = 0; i < 2; i++) {
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 0U);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + i),
				     GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	}

	for (uint32_t i = 0; i < 16; i++) {
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + i),
				     GL2_PT_FRAME_S2_PT, 3, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	}
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(3, 35)) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 16U);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(3, 48)) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 1U);
	assert(gl2_pt_set_stage2(&env.pt, 0, 0, 0, 0) == GL2_PT_OK);

	env_destroy(&env);

	/* REGS mode structural alignment check for concatenated 16-page Stage-2 root */
	memset(&env, 0, sizeof(env));
	assert(posix_memalign((void **)&env.ram, GL2_PT_PAGE_SIZE, TEST_RAM_SIZE) == 0);
	memset(env.ram, 0, TEST_RAM_SIZE);
	uint64_t need = gl2_pt_mon_ttbr0_bytes(TEST_RAM_BASE, TEST_RAM_SIZE, 0ULL, false);
	struct gl2_pt_boot_info rboot = {
		.ram_base = TEST_RAM_BASE,
		.ram_size = TEST_RAM_SIZE,
		.carveout_pa = TEST_RAM_BASE,
		.carveout_size = 0x74000ULL,
		.frame_count = TEST_RAM_PAGES,
		.mon_ttbr0_pa = TEST_RAM_BASE + 0x200000ULL,
		.mon_ttbr0_size = need,
		.mon_phys_va_base = (uint64_t)(uintptr_t)env.ram,
		.mon_asid = TEST_MON_ASID,
		.mode = GL2_PT_MODE_REGS,
	};
	assert(gl2_pt_init_boot(&env.pt, &rboot) == GL2_PT_OK);
	env.pt.host_ops = &TEST_HOST_OPS;
	env.pt.host_opaque = &env;
	assert(gl2_pt_set_layout_ex(&env.pt, 0ULL, TEST_SPRR_EL1,
				    0xFFFF800000100000ULL) == GL2_PT_OK);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 vtcr_l2_16) == GL2_PT_OK);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base + 1), vmid_meta,
				 vtcr_l2_16) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta,
				 mk_valid_vtcr(2, 23)) == GL2_PT_ERR_INVAL);
	env_destroy(&env);
}

static void env_init_regs(struct test_env *env)
{
	memset(env, 0, sizeof(*env));
	assert(posix_memalign((void **)&env->ram, GL2_PT_PAGE_SIZE, TEST_RAM_SIZE) == 0);
	memset(env->ram, 0, TEST_RAM_SIZE);
	uint64_t need = gl2_pt_mon_ttbr0_bytes(TEST_RAM_BASE, TEST_RAM_SIZE, 0ULL, false);
	struct gl2_pt_boot_info rboot = {
		.ram_base = TEST_RAM_BASE,
		.ram_size = TEST_RAM_SIZE,
		.carveout_pa = TEST_RAM_BASE,
		.carveout_size = 0x74000ULL,
		.frame_count = TEST_RAM_PAGES,
		.mon_ttbr0_pa = TEST_RAM_BASE + 0x200000ULL,
		.mon_ttbr0_size = need,
		.mon_phys_va_base = (uint64_t)(uintptr_t)env->ram,
		.mon_asid = TEST_MON_ASID,
		.mode = GL2_PT_MODE_REGS,
	};
	assert(gl2_pt_init_boot(&env->pt, &rboot) == GL2_PT_OK);
	env->pt.host_ops = &TEST_HOST_OPS;
	env->pt.host_opaque = env;
	assert(gl2_pt_set_layout_ex(&env->pt, 0ULL, TEST_SPRR_EL1,
				    0xFFFF800000100000ULL) == GL2_PT_OK);
}

static void test_oneway_register_policies_v16(void)
{
	const uint64_t bit_span = 1ULL << 23;  /* SCTLR_EL1.SPAN (clear-only 1->0) */
	const uint64_t bit_uct = 1ULL << 15;   /* SCTLR_EL1.UCT (clear-only 1->0) */
	const uint64_t bit_ha = 1ULL << 39;    /* TCR_EL1.HA (immutable from baseline) */
	const uint64_t bit_hd = 1ULL << 40;    /* TCR_EL1.HD (set-only 0->1, REGS only) */
	const uint64_t bit_e0pd1 = 1ULL << 56; /* TCR_EL1.E0PD1 (set-only 0->1, FULL & REGS) */

	/* --- Part 1: FULL mode --- */
	struct test_env env;

	env_init(&env);

	uint64_t cap = 0;

	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_TCR_SET_ONLY_MASK, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_TCR_SET_ONLY_FULL && cap == bit_e0pd1);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_TCR_CLR_ONLY_MASK, &cap) == GL2_PT_OK &&
	       cap == 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_SCTLR_SET_ONLY_MASK, &cap) == GL2_PT_OK &&
	       cap == 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_SCTLR_CLR_ONLY_MASK, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_SCTLR_CLR_ONLY_MASK && cap == (bit_span | bit_uct));
	assert((GL2_PT_TCR_MUTABLE_MASK & GL2_PT_TCR_SET_ONLY_REGS) == 0ULL);
	assert((GL2_PT_SCTLR_MUTABLE_MASK & GL2_PT_SCTLR_CLR_ONLY_MASK) == 0ULL);

	const uint64_t pfn_kroot = 100;
	const uint64_t pfn_kl1 = 101;
	const uint64_t pfn_kl2 = 102;
	const uint64_t pfn_kl3 = 103;
	const uint64_t pfn_kexec = 110;
	const uint64_t pfn_uroot = 115;
	const uint64_t pfn_req = 120;
	struct scan_cfg scan = { .reject_word = 0, .pages_scanned = 0 };

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_uroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_kexec), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kroot), 0,
				  mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0,
				  mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0,
				  mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 10,
				  mk_l3_pte(pfn_pa(pfn_kexec), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, false);

	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	/* Boot baseline: SPAN=1, HA=1, HD=0, E0PD1=0 */
	base.sctlr_el1 |= bit_span;
	base.tcr_el1 = (base.tcr_el1 | bit_ha) & ~(bit_hd | bit_e0pd1);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	/* SPAN: 1 -> 0 accepted; once latched, 0 -> 1 refused; 0 -> 0 idempotent */
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 & ~bit_span) == GL2_PT_OK);
	assert((env.last_sctlr & bit_span) == 0ULL);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 & ~bit_span) == GL2_PT_OK);

	/* E0PD1: 0 -> 1 accepted; once latched, 1 -> 0 refused */
	uint64_t slot_tcr = base.tcr_el1;

	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 | bit_e0pd1, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & bit_e0pd1) == bit_e0pd1);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1, &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 | bit_e0pd1, &slot_tcr) == GL2_PT_OK);

	/* HD: 0 -> 1 refused in FULL mode; HA cannot be cleared */
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 | bit_e0pd1 | bit_hd, &slot_tcr) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 0, (base.tcr_el1 | bit_e0pd1) & ~bit_ha, &slot_tcr) ==
	       GL2_PT_ERR_ACCES);

	/* SWITCH_USER_ROOT(TCR_MASK) preserves latched E0PD1 and refuses clearing it or setting HD */
	uint64_t slot_ttbr0 = 0;

	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot),
					  7ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_EPD0, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & bit_e0pd1) == bit_e0pd1);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot),
					  7ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  bit_e0pd1, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot),
					  7ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  0ULL, bit_hd,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);

	/* SET_CPU_START for fresh secondary CPU 1 accepts post-feature SPAN=0, E0PD1=1; refuses HD=1 */
	struct gl2_pt_cpu_start_req *sreq = (struct gl2_pt_cpu_start_req *)pfn_va(&env, pfn_req);

	memset(sreq, 0, sizeof(*sreq));
	sreq->kernel_root_pa = pfn_pa(pfn_kroot);
	sreq->tcr_el1 = (base.tcr_el1 | GL2_TCR_EPD0 | bit_e0pd1 | bit_hd);
	sreq->mair_el1 = base.mair_el1;
	sreq->sctlr_el1 = base.sctlr_el1 & ~bit_span;
	sreq->vbar_el1 = TEST_HOST_VBAR_VA;
	sreq->entry_va = 0xFFFF000000000000ULL + (10ULL << GL2_PT_PAGE_SHIFT);
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);

	sreq->tcr_el1 = (base.tcr_el1 | GL2_TCR_EPD0 | bit_e0pd1);
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_OK);

	struct gl2_pt_cpu_start_req entered;

	assert(gl2_pt_cpu_reset_enter(&env.pt, 1, host_arm_hw, &env, &entered) == GL2_PT_OK);
	assert((entered.sctlr_el1 & bit_span) == 0ULL);
	assert((entered.tcr_el1 & bit_e0pd1) == bit_e0pd1);

	/* CPU 1 has SPAN=0 and E0PD1=1 latched: cannot revert either */
	uint64_t cpu1_tcr = entered.tcr_el1;

	assert(gl2_pt_set_sctlr(&env.pt, 1, base.sctlr_el1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 1, base.tcr_el1 | GL2_TCR_EPD0, &cpu1_tcr) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 1, entered.tcr_el1 | bit_hd, &cpu1_tcr) ==
	       GL2_PT_ERR_ACCES);

	/* PREPARE_SLEEP(DISABLE_DCACHE) preserves SPAN=0 and latched bits survive across sleep/wake */
	assert(gl2_pt_prepare_sleep(&env.pt, 1, GL2_PT_SLEEP_F_DISABLE_DCACHE) == GL2_PT_OK);
	assert((env.last_sctlr & GL2_SCTLR_C) == 0ULL);
	assert((env.last_sctlr & bit_span) == 0ULL);

	/* Cannot revert SPAN or E0PD1 via SET_CPU_START or ARM_CPU(REARM) after sleep */
	sreq->sctlr_el1 = base.sctlr_el1; /* SPAN=1 reversion */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);
	sreq->sctlr_el1 = base.sctlr_el1 & ~bit_span;
	sreq->tcr_el1 = base.tcr_el1 | GL2_TCR_EPD0; /* E0PD1=0 reversion */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);

	struct gl2_pt_arm_regs rearm = base;

	rearm.sctlr_el1 = base.sctlr_el1; /* SPAN=1 reversion */
	rearm.tcr_el1 = base.tcr_el1 | bit_e0pd1;
	assert(gl2_pt_arm_cpu(&env.pt, 1, GL2_PT_ARM_REARM, &rearm, host_arm_hw, &env) ==
	       GL2_PT_ERR_ACCES);
	rearm.sctlr_el1 = base.sctlr_el1 & ~bit_span;
	rearm.tcr_el1 = base.tcr_el1; /* E0PD1=0 reversion */
	assert(gl2_pt_arm_cpu(&env.pt, 1, GL2_PT_ARM_REARM, &rearm, host_arm_hw, &env) ==
	       GL2_PT_ERR_ACCES);
	rearm.tcr_el1 = base.tcr_el1 | bit_e0pd1;
	assert(gl2_pt_arm_cpu(&env.pt, 1, GL2_PT_ARM_REARM, &rearm, host_arm_hw, &env) ==
	       GL2_PT_OK);
	env_destroy(&env);

	/* --- Part 2: Baseline already tightened at boot (SPAN=0, E0PD1=1) --- */
	env_init(&env);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, false);
	base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	base.sctlr_el1 = (base.sctlr_el1 & ~bit_span) | bit_uct;
	base.tcr_el1 |= bit_e0pd1;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 | bit_span) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 & ~bit_e0pd1, NULL) == GL2_PT_ERR_ACCES);

	/* UCT: 1 -> 0 accepted; once latched, 0 -> 1 refused; SPAN stays latched */
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 & ~bit_uct) == GL2_PT_OK);
	assert((env.last_sctlr & bit_uct) == 0ULL);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_sctlr(&env.pt, 0, (base.sctlr_el1 & ~bit_uct) | bit_span) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 & ~bit_uct) == GL2_PT_OK);
	env_destroy(&env);

	/* --- Part 3: REGS mode (HD 0->1 allowed one-way in addition to SPAN & E0PD1) --- */
	env_init_regs(&env);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_TCR_SET_ONLY_MASK, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_TCR_SET_ONLY_REGS && cap == (bit_hd | bit_e0pd1));
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_TCR_CLR_ONLY_MASK, &cap) == GL2_PT_OK &&
	       cap == 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_SCTLR_SET_ONLY_MASK, &cap) == GL2_PT_OK &&
	       cap == 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_SCTLR_CLR_ONLY_MASK, &cap) == GL2_PT_OK &&
	       cap == (bit_span | bit_uct));

	base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	base.sctlr_el1 |= bit_span;
	base.tcr_el1 = (base.tcr_el1 | bit_ha) & ~(bit_hd | bit_e0pd1);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	/* SPAN 1->0 allowed, 0->1 refused */
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1 & ~bit_span) == GL2_PT_OK);
	assert(gl2_pt_set_sctlr(&env.pt, 0, base.sctlr_el1) == GL2_PT_ERR_ACCES);

	/* HD 0->1 and E0PD1 0->1 allowed; reverting either refused */
	slot_tcr = base.tcr_el1;
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 | bit_hd, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & bit_hd) == bit_hd);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1, &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 0, slot_tcr | bit_e0pd1, &slot_tcr) == GL2_PT_OK);
	assert(gl2_pt_set_tcr(&env.pt, 0, slot_tcr & ~bit_hd, &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 0, slot_tcr & ~bit_e0pd1, &slot_tcr) == GL2_PT_ERR_ACCES);

	/* SWITCH_USER_ROOT(TCR_MASK) preserves HD|E0PD1 and refuses clearing HD */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot),
					  9ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_EPD0, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & (bit_hd | bit_e0pd1)) == (bit_hd | bit_e0pd1));
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot),
					  9ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  bit_hd, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);

	/* Secondary start in REGS mode accepts SPAN=0, HD=1, E0PD1=1 and latches them */
	sreq = (struct gl2_pt_cpu_start_req *)pfn_va(&env, pfn_req);
	memset(sreq, 0, sizeof(*sreq));
	sreq->kernel_root_pa = pfn_pa(pfn_kroot);
	sreq->tcr_el1 = base.tcr_el1 | GL2_TCR_EPD0 | bit_hd | bit_e0pd1;
	sreq->mair_el1 = base.mair_el1;
	sreq->sctlr_el1 = base.sctlr_el1 & ~bit_span;
	sreq->vbar_el1 = 0xFFFF800000000800ULL;
	sreq->entry_va = 0xFFFF000000000000ULL + (10ULL << GL2_PT_PAGE_SHIFT);
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_OK);
	assert(gl2_pt_cpu_reset_enter(&env.pt, 1, host_arm_hw, &env, &entered) == GL2_PT_OK);
	assert(gl2_pt_set_tcr(&env.pt, 1, entered.tcr_el1 & ~bit_hd, NULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 1, entered.tcr_el1 & ~bit_e0pd1, NULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_sctlr(&env.pt, 1, entered.sctlr_el1 | bit_span) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_prepare_sleep(&env.pt, 1, 0) == GL2_PT_OK);
	sreq->tcr_el1 = base.tcr_el1 | GL2_TCR_EPD0 | bit_e0pd1; /* HD=0 reversion */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);
	env_destroy(&env);

	/* REGS mode with HD=1 already set in baseline: 1->0 immediately refused */
	env_init_regs(&env);
	base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	base.tcr_el1 |= bit_hd;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(gl2_pt_set_tcr(&env.pt, 0, base.tcr_el1 & ~bit_hd, NULL) == GL2_PT_ERR_ACCES);
	env_destroy(&env);
}

static void test_mpidr_cpu_slot_map_with_gap(void)
{
	/*
	 * Simulate a 15-core topology with an ADT gap (like J616s where ADT
	 * cpu9 is missing): ADT cpu0..cpu8 (0x000..0x003, 0x10100..0x10104)
	 * and ADT cpu10..cpu15 (0x10200..0x10205). FDT holds the 15 surviving
	 * /cpus/cpu@* nodes in dense order; Linux assigns logical CPUs 0..14.
	 */
	const uint64_t fdt_mpidrs[15] = {
		0x000000ULL, 0x000001ULL, 0x000002ULL, 0x000003ULL, /* ADT 0..3 -> slots 0..3 */
		0x010100ULL, 0x010101ULL, 0x010102ULL, 0x010103ULL, 0x010104ULL, /* ADT 4..8 -> slots 4..8 */
		/* ADT 9 (0x010105) absent */
		0x010200ULL, 0x010201ULL, 0x010202ULL, 0x010203ULL, 0x010204ULL, 0x010205ULL, /* ADT 10..15 -> slots 9..14 */
	};
	const uint64_t mpidr_res1 = 0x80000000ULL; /* Hardware MPIDR_EL1 bit 31 RES1 */
	uint64_t slot_map[GL2_PT_MAX_CPUS];

	size_t n = gl2_ptmon_cpu_map_build(slot_map, GL2_PT_MAX_CPUS,
					   mpidr_res1 | fdt_mpidrs[0],
					   fdt_mpidrs, 15);
	assert(n == 15);
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x000000ULL) == 0);
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x010104ULL) == 8);
	/* ADT cpu10 maps to Linux dense logical slot 9; ADT cpu15 maps to slot 14 */
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x010200ULL) == 9);
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x010205ULL) == 14);
	/* Absent ADT cpu9 and unknown MPIDR are refused */
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x010105ULL) == -1);
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x099999ULL) == -1);
	for (size_t i = 15; i < GL2_PT_MAX_CPUS; i++)
		assert(slot_map[i] == GL2_PTMON_MPIDR_INVALID);

	/* Boot CPU at non-zero FDT position still gets slot 0; duplicates/invalid skipped */
	const uint64_t non_zero_boot[6] = {
		0x010100ULL,
		0x010101ULL,
		0x000002ULL,          /* boot CPU appears 3rd in FDT */
		0x010101ULL,          /* duplicate */
		(1ULL << 40) | 0x10U, /* invalid bits outside MPIDR_HWID_BITMASK */
		0x010200ULL,
	};
	n = gl2_ptmon_cpu_map_build(slot_map, GL2_PT_MAX_CPUS,
				    mpidr_res1 | 0x000002ULL,
				    non_zero_boot, 6);
	assert(n == 4);
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x000002ULL) == 0);
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x010100ULL) == 1);
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x010101ULL) == 2);
	assert(gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS, mpidr_res1 | 0x010200ULL) == 3);

	/* End-to-end: SET_CPU_START(logical 9) -> ADT cpu10 wakes via MPIDR lookup -> slot 9 */
	n = gl2_ptmon_cpu_map_build(slot_map, GL2_PT_MAX_CPUS,
				    mpidr_res1 | fdt_mpidrs[0],
				    fdt_mpidrs, 15);
	assert(n == 15);

	struct test_env env;

	env_init_regs(&env);
	const uint64_t pfn_kroot = 100;
	const uint64_t pfn_req = 120;
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	struct gl2_pt_cpu_start_req *sreq = (struct gl2_pt_cpu_start_req *)pfn_va(&env, pfn_req);

	memset(sreq, 0, sizeof(*sreq));
	sreq->kernel_root_pa = pfn_pa(pfn_kroot);
	sreq->tcr_el1 = base.tcr_el1 | GL2_TCR_EPD0;
	sreq->mair_el1 = base.mair_el1;
	sreq->sctlr_el1 = base.sctlr_el1;
	sreq->vbar_el1 = 0xFFFF800000000800ULL;
	sreq->entry_va = 0xFFFF000000000000ULL + (10ULL << GL2_PT_PAGE_SHIFT);
	sreq->context_arg = 0xCAFE0009ULL;

	/* Linux passes logical CPU 9 (the core at ADT cpu10, MPIDR 0x010200) */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 9, pfn_pa(pfn_req), 0) == GL2_PT_OK);

	int resolved_slot = gl2_ptmon_lookup_cpu_slot(slot_map, GL2_PT_MAX_CPUS,
						      mpidr_res1 | 0x010200ULL);
	assert(resolved_slot == 9);
	/* Using raw ADT index 10 would have missed the staged start request */
	assert(gl2_pt_cpu_reset_enter(&env.pt, 10, host_arm_hw, &env, NULL) == GL2_PT_ERR_IO);

	struct gl2_pt_cpu_start_req entered;

	assert(gl2_pt_cpu_reset_enter(&env.pt, (uint32_t)resolved_slot,
				      host_arm_hw, &env, &entered) == GL2_PT_OK);
	assert(entered.context_arg == 0xCAFE0009ULL);
	assert(env.pt.cpus[9].cpu_state == GL2_PT_CPU_ARMED);
	assert(env.pt.cpus[10].cpu_state == GL2_PT_CPU_NEVER_STARTED);
	env_destroy(&env);
}

static void test_regs_natural_l0_alignment_and_full_strictness(void)
{
	struct test_env env;

	/* --- Part 1: REGS mode natural architectural alignment --- */
	env_init_regs(&env);

	const uint64_t pfn_kroot = 100;
	const uint64_t pfn_uroot = 150;
	const uint64_t slab_pgd_pa = pfn_pa(pfn_uroot) + 0xB00ULL; /* 16-byte aligned, like pgd_cache */
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	/* ARM_CPU with a 16-byte-aligned 16 KiB T0SZ=16 user PGD preserves bits [47:4] */
	base.tcr_el1 &= ~GL2_TCR_EPD0;
	base.ttbr0_el1 = (42ULL << 48) | slab_pgd_pa | 1ULL;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_user_root_pa == slab_pgd_pa);

	/* v1.3 SWITCH_USER_ROOT: 16-byte aligned L0 PGD accepted and exact BADDR[47:4] preserved */
	uint64_t slot_ttbr0 = 0;
	uint64_t slot_tcr = base.tcr_el1;

	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, slab_pgd_pa, 7ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((7ULL << 48) | slab_pgd_pa));

	/* v1.4 TCR_MASK form with +0x10 and +0x3FF0 offsets + CnP */
	uint64_t slab_pgd_10 = pfn_pa(pfn_uroot) + 0x10ULL;
	uint64_t slab_pgd_top = pfn_pa(pfn_uroot) + 0x3FF0ULL;

	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, slab_pgd_10,
					  8ULL | GL2_PT_SWITCH_F_CNP | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_EPD0, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((8ULL << 48) | slab_pgd_10 | 1ULL));

	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, slab_pgd_top,
					  9ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((9ULL << 48) | slab_pgd_top));

	/* Sub-16-byte misalignment (+8) and high bits [63:48] rejected */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot) + 0x8ULL,
					  9ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, (1ULL << 48) | slab_pgd_pa,
					  9ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);

	/* 16 KiB granule with T0SZ=17 (3-level L1 root, 2048 entries = 16 KiB) requires 16 KiB align */
	uint64_t cfg_16k_t17 = GL2_PT_SWITCH_USE_GRANULE |
			       ((uint64_t)GL2_PT_GRANULE_16K << GL2_PT_SWITCH_GRANULE_SHIFT) | 17ULL;
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, slab_pgd_10, 10ULL, cfg_16k_t17, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot) + 0x1000ULL,
					  10ULL, cfg_16k_t17, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot), 10ULL, cfg_16k_t17, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((10ULL << 48) | pfn_pa(pfn_uroot)));

	/* 4 KiB granule (T0SZ=16, 512 entries = 4 KiB) requires 4 KiB alignment */
	uint64_t cfg_4k_t16 = GL2_PT_SWITCH_USE_GRANULE |
			      ((uint64_t)GL2_PT_GRANULE_4K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16ULL;
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, slab_pgd_10, 11ULL, cfg_4k_t16, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot) + 0x1000ULL,
					  11ULL, cfg_4k_t16, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((11ULL << 48) | (pfn_pa(pfn_uroot) + 0x1000ULL)));

	/* 64 KiB granule requires 64 KiB alignment */
	const uint64_t pfn_u64 = 160; /* 64 KiB aligned (160 % 4 == 0) */
	uint64_t cfg_64k_t16 = GL2_PT_SWITCH_USE_GRANULE |
			       ((uint64_t)GL2_PT_GRANULE_64K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16ULL;
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u64) + 0x4000ULL,
					  12ULL, cfg_64k_t16, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u64),
					  12ULL, cfg_64k_t16, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((12ULL << 48) | pfn_pa(pfn_u64)));
	env_destroy(&env);

	/* --- Part 2: FULL mode still strictly requires whole 16 KiB frame alignment --- */
	env_init(&env);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_uroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, false);
	base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	slot_tcr = base.tcr_el1;
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, slab_pgd_10, 7ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_uroot), 7ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	env_destroy(&env);
}

static void test_crash_record_panic_entry_and_breadcrumbs(void)
{
	_Static_assert(sizeof(struct gl2_pt_crash_record) == 128, "crash record size");
	_Static_assert(sizeof(struct gl2_pt_cpu_diag) == 320, "cpu diag size");

	struct test_env env;
	struct gl2_pt_diag_view diag;
	struct gl2_pt_crash_record crash;

	memset(&diag, 0, sizeof(diag));
	memset(&crash, 0, sizeof(crash));
	gl2_pt_diag_init(&diag, GL2_PT_MODE_REGS);

	/* --- Part 1: Version, GET_CAPS, SET_PANIC_ENTRY in REGS mode --- */
	env_init_regs(&env);

	uint64_t feat = 0, cap = 0;

	assert(gl2_pt_version(&env.pt, 0, &feat) == 0x00010013LL);
	assert((feat & GL2_PT_FEAT_CRASH_REC) != 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_CRASH_RO_OFF, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_CRASH_RO_OFF && cap == 0x8000ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_CRASH_RO_SIZE, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_CRASH_RO_SIZE && cap == 128ULL);

	/* Inactive check */
	env.pt.active = 0;
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0xFFFF800000001000ULL, 0x1234ULL) ==
	       GL2_PT_ERR_IO);
	env.pt.active = 1;

	/* Invalid VAs and arg rules */
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0x0000100000001000ULL, 0ULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0xFFFF800000001002ULL, 0ULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0ULL, 0x1ULL) == GL2_PT_ERR_INVAL);

	/* Valid registration and pre-arm clear */
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0xFFFF800000001000ULL, 0xDEADBEEFULL) ==
	       GL2_PT_OK);
	assert(env.pt.panic_entry_va == 0xFFFF800000001000ULL);
	assert(env.pt.panic_arg == 0xDEADBEEFULL);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0ULL, 0ULL) == GL2_PT_OK);
	assert(env.pt.panic_entry_va == 0ULL);

	/* Re-register, arm CPU 0: clearing is now refused, updating to another valid VA works */
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0xFFFF800000001000ULL, 0xCAFEBABEULL) ==
	       GL2_PT_OK);
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(100), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0ULL, 0ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0xFFFF800000002004ULL, 0x55AAULL) == GL2_PT_OK);
	assert(env.pt.panic_entry_va == 0xFFFF800000002004ULL);
	assert(env.pt.panic_arg == 0x55AAULL);

	/* --- Part 2: Per-CPU liveness breadcrumbs --- */
	assert(diag.cpus[3].last_op_entered == 0ULL);
	assert(diag.cpus[3].last_op_completed == 0ULL);

	gl2_pt_diag_enter(&diag, 3, GL2_PT_OP_SWITCH_USER_ROOT);
	uint64_t tok1 = diag.cpus[3].last_op_entered;

	assert(tok1 == ((1ULL << GL2_PT_BREADCRUMB_SEQ_SHIFT) | GL2_PT_OP_SWITCH_USER_ROOT));
	assert(diag.cpus[3].last_op_completed == 0ULL);
	assert(diag.cpus[3].last_op_entered != diag.cpus[3].last_op_completed);

	gl2_pt_diag_exit(&diag, 3);
	assert(diag.cpus[3].last_op_completed == tok1);
	assert(diag.cpus[3].last_op_entered == diag.cpus[3].last_op_completed);

	gl2_pt_diag_enter(&diag, 3, GL2_PT_OP_SET_SCTLR);
	uint64_t tok2 = diag.cpus[3].last_op_entered;

	assert((tok2 >> GL2_PT_BREADCRUMB_SEQ_SHIFT) == 2ULL);
	assert((tok2 & GL2_PT_BREADCRUMB_OP_MASK) == GL2_PT_OP_SET_SCTLR);
	assert(diag.cpus[3].last_op_completed == tok1);
	gl2_pt_diag_exit(&diag, 3);
	assert(diag.cpus[3].last_op_completed == tok2);
	assert(diag.cpus[0].last_op_entered == 0ULL);

	/* --- Part 3: Crash record population & monotonic seq --- */
	gl2_pt_crash_record_write(&crash, 2, GL2_PT_ABORT_NO_LIVE_FRAME, GL2_PT_VEC_GXF_ABORT,
				  GL2_PT_CRASH_F_PANIC_REDIRECT,
				  0x1111ULL, 0x2222ULL, 0x3333ULL,
				  0x9600000FULL, 0xFFFF800080123456ULL, 0xFFFF800081000000ULL,
				  0x000003C9ULL, 0x0ULL, 0xFFFF800081037000ULL,
				  0ULL, 0ULL, 0x00000032B5103510ULL);
	assert(crash.magic == GL2_PT_CRASH_MAGIC);
	assert(crash.version == GL2_PT_CRASH_VERSION);
	assert(crash.seq == 1ULL);
	assert(crash.cpu_slot == 2U);
	assert(crash.check_failed == GL2_PT_ABORT_NO_LIVE_FRAME);
	assert(crash.vector_slot == GL2_PT_VEC_GXF_ABORT);
	assert(crash.flags == GL2_PT_CRASH_F_PANIC_REDIRECT);
	assert(crash.esr_gl1 == 0x9600000FULL);
	assert(crash.far_gl1 == 0xFFFF800081000000ULL);
	assert(crash.tcr_at_abort == 0x00000032B5103510ULL);

	gl2_pt_crash_record_write(&crash, 0, GL2_PT_ABORT_OK_EFAULT, 4,
				  GL2_PT_CRASH_F_FROM_GUARDED | GL2_PT_CRASH_F_INTACT_FRAME,
				  GL2_PT_OP_SWITCH_USER_ROOT, 0x1000ULL, 0x5ULL,
				  0x96000044ULL, 0xFFFF800081001234ULL, 0xDEAD0000ULL,
				  0x000003C9ULL, 0x1ULL, 0xFFFF800081034F40ULL,
				  0xFFFF800080050000ULL, 0x000003C9ULL, 0x00000032B5103510ULL);
	assert(crash.seq == 2ULL);
	assert(crash.check_failed == GL2_PT_ABORT_OK_EFAULT);
	assert(crash.vector_slot == 4U);
	assert(crash.orig_elr_gl1 == 0xFFFF800080050000ULL);
	env_destroy(&env);

	/* --- Part 4: FULL mode SET_PANIC_ENTRY enforces KERNEL_EXEC mapping --- */
	env_init(&env);
	const uint64_t pfn_kroot = 100, pfn_kl1 = 101, pfn_kl2 = 102, pfn_kl3 = 103;
	const uint64_t pfn_kexec = 110, pfn_kdata = 111;
	struct scan_cfg scan = { .reject_word = 0, .pages_scanned = 0 };

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_kexec), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kroot), 0,
				  mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0,
				  mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0,
				  mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 10,
				  mk_l3_pte(pfn_pa(pfn_kexec), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 11,
				  mk_l3_pte(pfn_pa(pfn_kdata), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);

	uint64_t exec_va = 0xFFFF000000000000ULL + (10ULL << GL2_PT_PAGE_SHIFT) + 0x100ULL;
	uint64_t data_va = 0xFFFF000000000000ULL + (11ULL << GL2_PT_PAGE_SHIFT);
	uint64_t unmapped_va = 0xFFFF000000000000ULL + (12ULL << GL2_PT_PAGE_SHIFT);

	assert(gl2_pt_set_panic_entry(&env.pt, 0, data_va, 0ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, unmapped_va, 0ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, exec_va, 0x777ULL) == GL2_PT_OK);
	assert(env.pt.panic_entry_va == exec_va);
	assert(env.pt.panic_arg == 0x777ULL);
	env_destroy(&env);
}

/*
 * Build a raw Linux KVM 16 KiB VTCR_EL2 directly from the architecture/Linux
 * formula (SL0 = 3 - start_level, TG0 = 0b10, PS = 0b011 for 42-bit host)
 * without going through mk_valid_vtcr().
 */
static uint64_t mk_linux_16k_vtcr(uint32_t ipa_bits, uint32_t start_level, uint32_t ps_code)
{
	uint64_t t0sz = 64ULL - (uint64_t)ipa_bits;
	uint64_t sl0 = 3ULL - (uint64_t)start_level;

	return t0sz |
	       (sl0 << 6) |
	       (1ULL << 8) |  /* IRGN0 WBWA */
	       (1ULL << 10) | /* ORGN0 WBWA */
	       (3ULL << 12) | /* SH0 Inner */
	       (2ULL << 14) | /* TG0 16 KiB */
	       ((uint64_t)ps_code << 16) |
	       (1ULL << 19) | /* VS 16-bit VMID */
	       (1ULL << 21) | /* HA */
	       (1ULL << 31);  /* RES1 */
}

static void test_stage2_16k_sl0_linux_ipa_modes(void)
{
	struct test_env env;

	/* --- Part 1: REGS mode with exact J713 KVM selftest addresses & VMIDs --- */
	env_init_regs(&env);

	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(100), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	/*
	 * Exact hardware calls from J713 (42-bit host PS=0b011, 16 KiB pages):
	 *   x1 = 0x100c923c000 (16 KiB aligned, not 32 KiB aligned), x2 = 0x34000000000000
	 *   x1 = 0x10120098000 (32 KiB aligned, not 64 KiB aligned), x2 = 0x2d000000000000
	 */
	const uint64_t root_16k = 0x100c923c000ULL;
	const uint64_t meta_34  = 0x0034000000000000ULL;
	const uint64_t root_32k = 0x10120098000ULL;
	const uint64_t meta_2d  = 0x002d000000000000ULL;

	/* VM_MODE_P36V48_* (IPA=36 -> T0SZ=28, L2, SL0=1, 1 page = 16 KiB align) */
	uint64_t vtcr_p36 = mk_linux_16k_vtcr(36, 2, 3);

	assert(gl2_pt_set_stage2(&env.pt, 0, root_16k, meta_34, vtcr_p36) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 1U);
	assert(gl2_pt_set_stage2(&env.pt, 0, root_32k, meta_2d, vtcr_p36) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 1U);

	/* IPA=42 (T0SZ=22, L1, SL0=2, 1 page = 16 KiB align) */
	uint64_t vtcr_p42 = mk_linux_16k_vtcr(42, 1, 3);

	assert(gl2_pt_set_stage2(&env.pt, 0, root_16k, meta_34, vtcr_p42) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 1U);
	assert(gl2_pt_set_stage2(&env.pt, 0, root_32k, meta_2d, vtcr_p42) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 1U);

	/* IPA=37 (T0SZ=27, L2, SL0=1, 2 concatenated pages = 32 KiB align) */
	uint64_t vtcr_p37 = mk_linux_16k_vtcr(37, 2, 3);

	assert(gl2_pt_set_stage2(&env.pt, 0, root_16k, meta_34, vtcr_p37) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, root_32k, meta_2d, vtcr_p37) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 2U);

	/* IPA=40 (VM_MODE_P40V48_*: T0SZ=24, L2, SL0=1, 16 concatenated pages = 256 KiB align) */
	uint64_t vtcr_p40 = mk_linux_16k_vtcr(40, 2, 3);

	assert(gl2_pt_set_stage2(&env.pt, 0, root_16k, meta_34, vtcr_p40) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, root_32k, meta_2d, vtcr_p40) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_stage2(&env.pt, 0, 0x100c9240000ULL, meta_34, vtcr_p40) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 16U);

	/* Reserved SL0=0b11 without DS=1 and unknown/unsupported VTCR_EL2 bits refused */
	assert(gl2_pt_set_stage2(&env.pt, 0, root_16k, meta_34,
				 mk_linux_16k_vtcr(48, 0, 3)) == GL2_PT_ERR_INVAL);
	static const uint64_t bad_vtcr_bits[] = {
		(1ULL << 20), /* RES0 bit 20 */
		(1ULL << 22), /* HD */
		(1ULL << 25), /* HWU59 */
		(1ULL << 29), /* NSW */
		(1ULL << 30), /* NSA */
		(1ULL << 32), /* DS */
		(1ULL << 33), /* SL2 */
		(1ULL << 35), /* S2PIE */
		(1ULL << 36), /* S2POE */
		(1ULL << 38), /* D128 */
		(1ULL << 40), /* HAFT / upper reserved */
	};

	for (size_t i = 0; i < sizeof(bad_vtcr_bits) / sizeof(bad_vtcr_bits[0]); i++) {
		assert(gl2_pt_set_stage2(&env.pt, 0, root_16k, meta_34,
					 vtcr_p42 | bad_vtcr_bits[i]) == GL2_PT_ERR_INVAL);
	}
	/* Real Linux KVM VTCR_EL2 values on Apple Silicon (42b PS=3 and 48b PS=5) accepted */
	assert(gl2_pt_set_stage2(&env.pt, 0, 0x100c9240000ULL, meta_34,
				 0x802BB558ULL) == GL2_PT_OK); /* IPA=40, L2, 16p, PS=3 */
	assert(gl2_pt_set_stage2(&env.pt, 0, 0x100c9240000ULL, meta_34,
				 0x802DB558ULL) == GL2_PT_OK); /* IPA=40, L2, 16p, PS=5 */
	assert(gl2_pt_set_stage2(&env.pt, 0, root_16k, meta_34,
				 0x802DB596ULL) == GL2_PT_OK); /* IPA=42, L1, 1p, PS=5 */
	assert(gl2_pt_set_stage2(&env.pt, 0, root_32k, meta_2d,
				 0x802DB590ULL) == GL2_PT_OK); /* IPA=48, L1, 2p, PS=5 */

	/* Sweeping every Linux KVM IPA size 32..48 bits using Linux's exact stage2_pgtable_levels */
	for (uint32_t ipa = 32; ipa <= 48; ipa++) {
		/* Linux: lvls = max(2, ARM64_HW_PGTABLE_LEVELS(ipa - 4)), start = 4 - lvls */
		uint32_t eff = ipa - 4U;
		uint32_t lvls = (eff <= 25U) ? 1U :
				(eff <= 36U) ? 2U :
				(eff <= 47U) ? 3U : 4U;
		if (lvls < 2U)
			lvls = 2U;
		uint32_t start_lvl = 4U - lvls;
		uint32_t single_ia = (start_lvl == 0U) ? 48U :
				     (start_lvl == 1U) ? 47U :
				     (start_lvl == 2U) ? 36U : 25U;
		uint32_t expect_pages = (ipa > single_ia) ? (1U << (ipa - single_ia)) : 1U;
		uint64_t vtcr = mk_linux_16k_vtcr(ipa, start_lvl, 5);
		uint64_t aligned_root = 0x10100000000ULL;

		assert(gl2_pt_set_stage2(&env.pt, 0, aligned_root, meta_34, vtcr) == GL2_PT_OK);
		assert(env.pt.cpus[0].active_s2_root_pages == expect_pages);
		if (expect_pages > 1U) {
			/* Off by one 16 KiB page fails architectural concatenated alignment */
			assert(gl2_pt_set_stage2(&env.pt, 0, aligned_root + GL2_PT_PAGE_SIZE,
						 meta_34, vtcr) == GL2_PT_ERR_INVAL);
		}
	}

	/* Verify old 4 KiB SL0=0b00 with T0SZ=24 (40-bit IPA) is now rejected (SL0=0 is L3!) */
	uint64_t bogus_4k_sl0_p40 = 24ULL | (0ULL << 6) | GL2_VTCR_TG0_16K |
				    (3ULL << 16) | (1ULL << 19) | (1ULL << 31);
	assert(gl2_pt_set_stage2(&env.pt, 0, 0x10100000000ULL, meta_34,
				 bogus_4k_sl0_p40) == GL2_PT_ERR_INVAL);
	env_destroy(&env);

	/* --- Part 2: FULL mode pins exact level & page count for SL0=1 (L2) and SL0=2 (L1) --- */
	env_init(&env);
	const uint64_t pfn_kroot = 100;
	const uint64_t pfn_s2_l2 = 256; /* 256 KiB aligned */
	const uint64_t pfn_s2_l1 = 280; /* 16 KiB aligned */

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, false);
	base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_l2 + i),
				     GL2_PT_FRAME_S2_PT, 2, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_l1),
			     GL2_PT_FRAME_S2_PT, 1, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);

	/* IPA=36 (SL0=1 -> L2, 1 page): pins page 0 only, refuses L1-typed page */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), meta_34, vtcr_p36) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l2), meta_34, vtcr_p36) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 1U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l2]) == 1U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l2 + 1]) == 0U);

	/* IPA=40 (SL0=1 -> L2, 16 pages): pins all 16 L2 pages */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l2), meta_34, vtcr_p40) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 16U);
	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l2 + i]) == 1U);

	/* IPA=42 (SL0=2 -> L1, 1 page): pins L1 page and unpins all 16 L2 pages */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_l1), meta_2d, vtcr_p42) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_s2_root_pages == 1U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 1U);
	for (uint32_t i = 0; i < 16; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l2 + i]) == 0U);

	assert(gl2_pt_set_stage2(&env.pt, 0, 0, 0, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_l1]) == 0U);
	env_destroy(&env);
}

static void test_secondary_reset_diag_v18(void)
{
	/* ABI v1.8..v1.11 diag layout preserves all v1.4..v1.10 offsets and appends cpu_reset[32] + adopt_fail. */
	assert(GL2_PT_ABI_VERSION == 0x00010013ULL);
	assert(sizeof(struct gl2_pt_cpu_reset_diag) == 16U);
	assert(offsetof(struct gl2_pt_diag_view, cpu_reset) == GL2_PT_DIAG_RESET_OFF);
	assert(GL2_PT_DIAG_RESET_OFF == 10304U);
	assert(sizeof(struct gl2_pt_diag_view) == 11264U);
	assert(GL2_PT_DIAG_RO_OFF + sizeof(struct gl2_pt_diag_view) <= GL2_PT_CRASH_RO_OFF);

	/* Distinct secondary reset abort reason codes */
	assert(GL2_PT_ABORT_RESET_FAIL == 4U);
	assert(GL2_PT_ABORT_RESET_BAD_MPIDR == 5U);
	assert(GL2_PT_ABORT_RESET_BAD_STATE == 6U);
	assert(GL2_PT_ABORT_RESET_EXC == 7U);

	/* GET_CAPS reports updated DIAG_RO_SIZE = 10816 in both FULL and REGS modes */
	struct test_env env;
	uint64_t val = 0;

	env_init(&env);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_DIAG_RO_OFF, &val) == GL2_PT_OK &&
	       val == GL2_PT_DIAG_RO_OFF);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_DIAG_RO_SIZE, &val) == GL2_PT_OK &&
	       val == sizeof(struct gl2_pt_diag_view) && val == 11264ULL);
	env_destroy(&env);

	env_init_regs(&env);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_DIAG_RO_SIZE, &val) == GL2_PT_OK &&
	       val == 11264ULL);

	/* Verify cpu_reset[slot] milestone & failure bitfield encoding/decoding */
	assert(GL2_PT_RESET_ST_NONE == 0U);
	assert(GL2_PT_RESET_ST_WAITING == 1U);
	assert(GL2_PT_RESET_ST_PREP_MMU == 2U);
	assert(GL2_PT_RESET_ST_TRAMPOLINE == 3U);
	assert(GL2_PT_RESET_ST_IN_GL2 == 4U);
	assert(GL2_PT_RESET_ST_ARMED == 5U);
	assert(GL2_PT_RESET_ST_FAILED == 0x80U);

	/* Simulate a failing secondary CPU 3 at PREP_MMU with EL2 sync ESR=0x02000000 */
	const uint32_t slot = 3U;
	const uint64_t mpidr = 0x80000101ULL;
	const uint32_t esr = 0x02000000U;
	const uint64_t fail_status = GL2_PT_RESET_ST_FAILED |
				     (uint64_t)GL2_PT_RESET_ST_PREP_MMU |
				     ((uint64_t)GL2_PT_ABORT_RESET_EXC << 8) |
				     ((uint64_t)esr << 16);

	struct gl2_pt_diag_view diag;
	struct gl2_pt_diag_view *dv = &diag;

	memset(&diag, 0xA5, sizeof(diag));
	gl2_pt_diag_init(dv, GL2_PT_MODE_REGS);
	assert(dv->magic == GL2_PT_DIAG_MAGIC);
	assert(dv->abi_version == GL2_PT_ABI_VERSION);
	assert(dv->cpu_stride == sizeof(struct gl2_pt_cpu_diag));
	for (uint32_t i = 0; i < GL2_PT_MAX_CPUS; i++) {
		assert(dv->cpu_reset[i].status == GL2_PT_RESET_ST_NONE);
		assert(dv->cpu_reset[i].mpidr == 0ULL);
	}

	dv->cpu_reset[slot].mpidr = mpidr;
	dv->cpu_reset[slot].status = fail_status;

	assert((dv->cpu_reset[slot].status & GL2_PT_RESET_ST_FAILED) != 0ULL);
	assert((dv->cpu_reset[slot].status & 0x7FULL) == GL2_PT_RESET_ST_PREP_MMU);
	assert(((dv->cpu_reset[slot].status >> 8) & 0xFFULL) == GL2_PT_ABORT_RESET_EXC);
	assert((uint32_t)(dv->cpu_reset[slot].status >> 16) == esr);
	assert(dv->cpu_reset[slot].mpidr == mpidr);

	/* Crash record records GL2_PT_VEC_RESET_FAIL + reason + MPIDR in arg0 */
	struct gl2_pt_crash_record rec;
	struct gl2_pt_crash_record *cr = &rec;

	memset(cr, 0, sizeof(*cr));
	cr->magic = GL2_PT_CRASH_MAGIC;
	cr->version = GL2_PT_CRASH_VERSION;
	cr->seq = 1U;
	cr->cpu_slot = slot;
	cr->check_failed = GL2_PT_ABORT_RESET_EXC;
	cr->vector_slot = GL2_PT_VEC_RESET_FAIL;
	cr->arg0 = mpidr;
	cr->arg1 = GL2_PT_RESET_ST_PREP_MMU;
	cr->esr_gl1 = esr;

	assert(cr->magic == GL2_PT_CRASH_MAGIC);
	assert(cr->check_failed == GL2_PT_ABORT_RESET_EXC);
	assert(cr->vector_slot == GL2_PT_VEC_RESET_FAIL);
	assert(cr->arg0 == mpidr);
	assert(cr->esr_gl1 == esr);

	env_destroy(&env);
}

static void test_el2_exc_park_predicate(void)
{
	/* Disabled monitor or active exc_guard never parks */
	for (int b = 0; b <= 1; b++) {
		for (int h = 0; h <= 1; h++) {
			for (int r = 0; r <= 1; r++) {
				assert(!gl2_ptmon_should_park_el2_exc(false, true, b, h, r));
				assert(!gl2_ptmon_should_park_el2_exc(true, false, b, h, r));
				assert(!gl2_ptmon_should_park_el2_exc(false, false, b, h, r));
			}
		}
	}

	/*
	 * Boot CPU inside Stage 2 between gl2_ftpm_install() and kernel hand-off:
	 * must NOT park (keeps normal Stage 2 print + reboot).
	 */
	assert(!gl2_ptmon_should_park_el2_exc(true, true, true, false, false));
	assert(!gl2_ptmon_should_park_el2_exc(true, true, true, false, true));

	/* Boot CPU right after hand-off before RVBAR S2R re-entry: must NOT park */
	assert(!gl2_ptmon_should_park_el2_exc(true, true, true, true, false));

	/* Boot CPU on deep-sleep RVBAR wake after hand-off: MUST park */
	assert(gl2_ptmon_should_park_el2_exc(true, true, true, true, true));

	/* Secondary CPU before entering reset path and before hand-off: does not park */
	assert(!gl2_ptmon_should_park_el2_exc(true, true, false, false, false));

	/* Secondary CPU on locked reset path (before or after hand-off) or post-handoff wake: MUST park */
	assert(gl2_ptmon_should_park_el2_exc(true, true, false, false, true));
	assert(gl2_ptmon_should_park_el2_exc(true, true, false, true, false));
	assert(gl2_ptmon_should_park_el2_exc(true, true, false, true, true));
}

static void test_switch_user_root_preserves_4k_granule(void)
{
	/*
	 * Regression test for 4K fork / exec (activate_mm) same-granule switches:
	 * when CPU is already in TG0=4K, Linux cpu_do_switch_mm() sees
	 * cpu_mm_tg0_mismatch() == false and calls SWITCH_USER_ROOT without
	 * GL2_PT_SWITCH_F_TCR_MASK (x3=0, x4=0). The monitor MUST preserve
	 * TCR_EL1 (TG0=4K, T0SZ, HD, E0PD1) instead of reverting TG0 to 16K.
	 */
	const uint64_t bit_hd = 1ULL << 40;
	const uint64_t bit_e0pd1 = 1ULL << 56;
	struct test_env env;

	/* --- Part 1: REGS mode (16K -> 4K -> 4K -> reserved -> 4K -> 16K) --- */
	env_init_regs(&env);
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(100), false);

	base.tcr_el1 &= ~(bit_hd | bit_e0pd1);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	uint64_t slot_ttbr0 = 0;
	uint64_t slot_tcr = base.tcr_el1 & ~GL2_TCR_EPD0;

	/* Latch HD and E0PD1 via SET_TCR as setup_system_features() does */
	assert(gl2_pt_set_tcr(&env.pt, 0, slot_tcr | bit_hd | bit_e0pd1, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & (bit_hd | bit_e0pd1)) == (bit_hd | bit_e0pd1));

	const uint64_t mm_a_4k = pfn_pa(200) + 0x1000ULL;
	const uint64_t mm_b_4k = pfn_pa(200) + 0x2000ULL;
	const uint64_t mm_c_4k = pfn_pa(200) + 0x3000ULL;
	const uint64_t reserved_pgd = pfn_pa(201);
	const uint64_t mm_16k = pfn_pa(202) + 0x10ULL; /* 16-byte slab L0 root */

	/* Step 1: 16K -> 4K via F_TCR_MASK (cpu_mm_tg0_mismatch == true) */
	uint64_t loc0 = env.tlbi_local_count;

	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, mm_a_4k,
					  10ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_TG0_MASK, GL2_TCR_TG0_4K,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((10ULL << 48) | mm_a_4k));
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert((slot_tcr & (bit_hd | bit_e0pd1)) == (bit_hd | bit_e0pd1));
	assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_4K);
	assert(env.tlbi_local_count == loc0 + 1);

	/* Step 2: 4K -> 4K fork/activate_mm WITHOUT F_TCR_MASK (x3=0, x4=0) */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, mm_b_4k, 12ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((12ULL << 48) | mm_b_4k));
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert((slot_tcr & GL2_TCR_T0SZ_MASK) == 16ULL);
	assert((slot_tcr & (bit_hd | bit_e0pd1)) == (bit_hd | bit_e0pd1));
	assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_4K);
	assert(env.tlbi_local_count == loc0 + 1); /* no redundant TLBI */

	/* Step 3: sub-4K aligned root rejected while TG0=4K */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, mm_16k, 14ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_INVAL);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);

	/* Step 4: set_reserved_ttbr0_nosync (x2=0, x3=0, x4=0) preserves TG0=4K */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, reserved_pgd, 0ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == reserved_pgd);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert(env.tlbi_local_count == loc0 + 1);

	/* Step 5: back to another 4K root without F_TCR_MASK */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, mm_c_4k, 16ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((16ULL << 48) | mm_c_4k));
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);

	/* Step 6: 4K -> 16K via F_TCR_MASK restores TG0=16K and accepts 16-byte slab root */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, mm_16k,
					  18ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_TG0_MASK, GL2_TCR_TG0_16K,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(slot_ttbr0 == ((18ULL << 48) | mm_16k));
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_16K);
	assert((slot_tcr & (bit_hd | bit_e0pd1)) == (bit_hd | bit_e0pd1));
	assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_16K);
	assert(env.tlbi_local_count == loc0 + 2);
	env_destroy(&env);

	/* --- Part 2: FULL mode 4K -> 4K switch (cfg=0) pins new 4K root & unpins old --- */
	env_init(&env);
	const uint64_t pfn_kroot = 100;
	const uint64_t pfn_4k_a = 210;
	const uint64_t pfn_4k_b = 211;
	const uint64_t pfn_u16 = 212;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_4k_a) + 0x1000ULL,
			     GL2_PT_FRAME_USER_4K_PT, 0, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_4k_b) + 0x2000ULL,
			     GL2_PT_FRAME_USER_4K_PT, 0, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u16), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, false);

	base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	slot_tcr = base.tcr_el1 & ~GL2_TCR_EPD0;
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_4k_a) + 0x1000ULL,
					  20ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_TG0_MASK, GL2_TCR_TG0_4K,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_4k_a]) == 1U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_4k_b]) == 0U);

	/* Switch to second 4K root without F_TCR_MASK */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_4k_b) + 0x2000ULL,
					  22ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert(gl2_fr_aux_cnt(env.frames[pfn_4k_a]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_4k_b]) == 1U);

	/* 16K root refused while 4K active without F_TCR_MASK; succeeds with F_TCR_MASK */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16),
					  24ULL, 0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16),
					  24ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_TG0_MASK, GL2_TCR_TG0_16K,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_16K);
	assert(gl2_fr_aux_cnt(env.frames[pfn_4k_b]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u16]) == 1U);
	env_destroy(&env);
}

static void build_test_handoff_fdt(void *buf, int bufsize, uint64_t mon_pa,
				   bool drop_cpu2_reg, bool disable_all_cpus)
{
	assert(fdt_create_empty_tree(buf, bufsize) == 0);

	int resv = fdt_add_subnode(buf, 0, "reserved-memory");
	assert(resv >= 0);
	assert(fdt_setprop_u32(buf, resv, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(buf, resv, "#size-cells", 2) == 0);
	assert(fdt_setprop_empty(buf, resv, "ranges") == 0);

	char mon_name[64];
	snprintf(mon_name, sizeof(mon_name), "aura-gl2-ftpm@%lx", (unsigned long)mon_pa);
	int mnode = fdt_add_subnode(buf, resv, mon_name);
	assert(mnode >= 0);
	fdt64_t mreg[2] = { cpu_to_fdt64(mon_pa), cpu_to_fdt64(0x74000ULL) };
	assert(fdt_setprop(buf, mnode, "reg", mreg, sizeof(mreg)) == 0);
	assert(fdt_setprop_empty(buf, mnode, "no-map") == 0);

	int cpus = fdt_add_subnode(buf, 0, "cpus");
	assert(cpus >= 0);
	/* fdt_add_subnode prepends, so add 2..0 to get FDT order cpu@0, cpu@1, cpu@2 */
	for (int idx = 2; idx >= 0; idx--) {
		uint32_t i = (uint32_t)idx;
		char cname[32];
		snprintf(cname, sizeof(cname), "cpu@%u", i);
		int cnode = fdt_add_subnode(buf, cpus, cname);
		assert(cnode >= 0);
		if (!(drop_cpu2_reg && i == 2U))
			assert(fdt_setprop_u64(buf, cnode, "reg", 0x100ULL + i) == 0);
		assert(fdt_setprop_string(buf, cnode, "enable-method", "spin-table") == 0);
		assert(fdt_setprop_u64(buf, cnode, "cpu-release-addr",
				       0x900000000ULL + (i * 0x1000ULL)) == 0);
		if (disable_all_cpus)
			assert(fdt_setprop_string(buf, cnode, "status", "disabled") == 0);
	}

	int chosen = fdt_add_subnode(buf, 0, "chosen");
	assert(chosen >= 0);
	assert(fdt_setprop_u64(buf, chosen, "aurora,s2r-mailbox", 0x910000000ULL) == 0);

	assert(fdt_pack(buf) == 0);
}

static void assert_fdt_fallback_intact(const void *fdt, const void *orig, uint32_t orig_size)
{
	assert(fdt_check_header(fdt) == 0);
	assert(fdt_totalsize(fdt) == orig_size);
	assert(memcmp(fdt, orig, orig_size) == 0);

	assert(fdt_path_offset(fdt, "/firmware/gl2-ptmon") < 0);
	for (uint32_t i = 0; i < 3U; i++) {
		char path[32];
		snprintf(path, sizeof(path), "/cpus/cpu@%u", i);
		int cnode = fdt_path_offset(fdt, path);
		assert(cnode >= 0);
		const char *em = fdt_getprop(fdt, cnode, "enable-method", NULL);
		assert(em != NULL && strcmp(em, "spin-table") == 0);
		int rlen = 0;
		const void *ra = fdt_getprop(fdt, cnode, "cpu-release-addr", &rlen);
		assert(ra != NULL && rlen == 8);
	}
	int chosen = fdt_path_offset(fdt, "/chosen");
	assert(chosen >= 0);
	int mlen = 0;
	assert(fdt_getprop(fdt, chosen, "aurora,s2r-mailbox", &mlen) != NULL && mlen == 8);
	assert(fdt_getprop(fdt, chosen, "aurora,s2r-method", NULL) == NULL);
}

static void test_transactional_dt_publish_and_rollback(void)
{
	const uint64_t mon_pa = 0x800800000ULL;
	const uint64_t aux_pa = 0x810000000ULL;
	const uint64_t aux_size = 0x400000ULL;
	uint8_t fdt[8192];
	uint8_t orig[8192];
	uint8_t scratch[8192];
	uint64_t mpidrs[GL2_PT_MAX_CPUS];
	size_t n_cpus = 0xdeadU;

	/* 1. Mid-CPU-loop failure (CPU 2 missing reg after CPUs 0..1 mutated in scratch) */
	build_test_handoff_fdt(fdt, sizeof(fdt), mon_pa, true, false);
	uint32_t orig_sz = fdt_totalsize(fdt);
	memcpy(orig, fdt, orig_sz);
	memset(mpidrs, 0xAA, sizeof(mpidrs));
	assert(gl2_pt_publish_dt_tx(fdt, scratch, (int)sizeof(fdt), mon_pa,
				    aux_pa, aux_size, GL2_PT_MODE_FULL,
				    mpidrs, GL2_PT_MAX_CPUS, &n_cpus) == -1);
	assert_fdt_fallback_intact(fdt, orig, orig_sz);
	assert(n_cpus == 0xdeadU);

	/* 2. Zero enabled CPUs -> fails cleanly with FDT untouched */
	build_test_handoff_fdt(fdt, sizeof(fdt), mon_pa, false, true);
	orig_sz = fdt_totalsize(fdt);
	memcpy(orig, fdt, orig_sz);
	assert(gl2_pt_publish_dt_tx(fdt, scratch, (int)sizeof(fdt), mon_pa,
				    aux_pa, aux_size, GL2_PT_MODE_FULL,
				    mpidrs, GL2_PT_MAX_CPUS, &n_cpus) == -1);
	assert_fdt_fallback_intact(fdt, orig, orig_sz);

	/* 3. NULL scratch (simulates OOM) -> fails cleanly with FDT untouched */
	build_test_handoff_fdt(fdt, sizeof(fdt), mon_pa, false, false);
	orig_sz = fdt_totalsize(fdt);
	memcpy(orig, fdt, orig_sz);
	assert(gl2_pt_publish_dt_tx(fdt, NULL, (int)sizeof(fdt), mon_pa,
				    aux_pa, aux_size, GL2_PT_MODE_FULL,
				    mpidrs, GL2_PT_MAX_CPUS, &n_cpus) == -1);
	assert_fdt_fallback_intact(fdt, orig, orig_sz);

	assert(gl2_pt_publish_dt_tx(fdt, fdt, (int)sizeof(fdt), mon_pa,
				    aux_pa, aux_size, GL2_PT_MODE_REGS,
				    mpidrs, GL2_PT_MAX_CPUS, &n_cpus) == -1);
	assert_fdt_fallback_intact(fdt, orig, orig_sz);

	/* 4. Exhaustive FDT_ERR_NOSPACE sweep across every intermediate failure boundary */
	bool saw_fail = false;
	bool saw_pass = false;

	for (int limit = (int)orig_sz; limit <= (int)orig_sz + 2048; limit++) {
		memcpy(fdt, orig, orig_sz);
		n_cpus = 0xdeadU;
		int rc = gl2_pt_publish_dt_tx(fdt, scratch, limit, mon_pa,
					      aux_pa, aux_size, GL2_PT_MODE_FULL,
					      mpidrs, GL2_PT_MAX_CPUS, &n_cpus);
		if (rc != 0) {
			for (size_t i = 0; i < GL2_PT_MAX_CPUS; i++)
				assert(mpidrs[i] == UINT64_C(0xaaaaaaaaaaaaaaaa));
			saw_fail = true;
			assert_fdt_fallback_intact(fdt, orig, orig_sz);
			assert(n_cpus == 0xdeadU);
		} else {
			saw_pass = true;
			assert(fdt_check_header(fdt) == 0);
			assert(fdt_totalsize(fdt) <= (uint32_t)limit);
			assert(n_cpus == 3U);
			assert(mpidrs[0] == 0x100ULL && mpidrs[1] == 0x101ULL &&
			       mpidrs[2] == 0x102ULL);
			int pnode = fdt_path_offset(fdt, "/firmware/gl2-ptmon");
			assert(pnode >= 0);
			const char *mode_s = fdt_getprop(fdt, pnode, "aurora,mode", NULL);
			assert(mode_s != NULL && strcmp(mode_s, "full") == 0);
			for (uint32_t i = 0; i < 3U; i++) {
				char path[32];
				snprintf(path, sizeof(path), "/cpus/cpu@%u", i);
				int cnode = fdt_path_offset(fdt, path);
				assert(cnode >= 0);
				assert(fdt_getprop(fdt, cnode, "cpu-release-addr", NULL) == NULL);
				const char *em = fdt_getprop(fdt, cnode, "enable-method", NULL);
				assert(em != NULL && strcmp(em, "aurora,gl2-ptmon") == 0);
			}
			int chosen = fdt_path_offset(fdt, "/chosen");
			assert(chosen >= 0);
			assert(fdt_getprop(fdt, chosen, "aurora,s2r-mailbox", NULL) == NULL);
			const char *sm = fdt_getprop(fdt, chosen, "aurora,s2r-method", NULL);
			assert(sm != NULL && strcmp(sm, "aurora,gl2-ptmon") == 0);
			break;
		}
	}
	assert(saw_fail && saw_pass);

	/* 5. REGS mode publishes aurora,mode="regs" and mon-ttbr0 reserved region */
	memcpy(fdt, orig, orig_sz);
	assert(gl2_pt_publish_dt_tx(fdt, scratch, (int)sizeof(fdt), mon_pa,
				    aux_pa, 0x10000ULL, GL2_PT_MODE_REGS,
				    mpidrs, GL2_PT_MAX_CPUS, &n_cpus) == 0);
	int pnode = fdt_path_offset(fdt, "/firmware/gl2-ptmon");
	assert(pnode >= 0);
	const char *mode_s = fdt_getprop(fdt, pnode, "aurora,mode", NULL);
	assert(mode_s != NULL && strcmp(mode_s, "regs") == 0);
	assert(fdt_getprop(fdt, pnode, "aurora,frame-record-size", NULL) == NULL);
	assert(fdt_path_offset(fdt, "/reserved-memory/aurora-gl2-ptmon-ttbr0@810000000") >= 0);
}

static void add_test_resv_node(void *fdt, int resv, const char *name,
			       uint64_t pa, uint64_t size, bool nomap,
			       bool disabled)
{
	int n = fdt_add_subnode(fdt, resv, name);
	assert(n >= 0);
	fdt64_t reg[2] = { cpu_to_fdt64(pa), cpu_to_fdt64(size) };
	assert(fdt_setprop(fdt, n, "reg", reg, sizeof(reg)) == 0);
	if (nomap)
		assert(fdt_setprop_empty(fdt, n, "no-map") == 0);
	if (disabled)
		assert(fdt_setprop_string(fdt, n, "status", "disabled") == 0);
}

static void assert_no_overlapping_enabled_resv(const void *fdt)
{
	struct gl2_pt_pa_range seen[128];
	size_t nseen = 0;
	int resv = fdt_path_offset(fdt, "/reserved-memory");
	assert(resv >= 0);
	int sub;
	fdt_for_each_subnode(sub, fdt, resv) {
		const char *status = fdt_getprop(fdt, sub, "status", NULL);
		if (status && strcmp(status, "okay") != 0 && strcmp(status, "ok") != 0)
			continue;
		int rlen = 0;
		const void *reg = fdt_getprop(fdt, sub, "reg", &rlen);
		if (!reg || rlen < 16)
			continue;
		fdt64_t raw[2];
		memcpy(raw, reg, sizeof(raw));
		uint64_t s = fdt64_to_cpu(raw[0]);
		uint64_t sz = fdt64_to_cpu(raw[1]);
		if (sz == 0ULL)
			continue;
		uint64_t e = s + sz;
		for (size_t i = 0; i < nseen; i++)
			assert(e <= seen[i].start || s >= seen[i].end);
		assert(nseen < 128U);
		seen[nseen].start = s;
		seen[nseen].end = e;
		nseen++;
	}
	assert(sub == -FDT_ERR_NOTFOUND);
}

static bool pa_covered_by_enabled_nomap(const void *fdt, uint64_t pa, uint64_t size)
{
	int resv = fdt_path_offset(fdt, "/reserved-memory");
	assert(resv >= 0);
	int sub;
	fdt_for_each_subnode(sub, fdt, resv) {
		const char *status = fdt_getprop(fdt, sub, "status", NULL);
		if (status && strcmp(status, "okay") != 0 && strcmp(status, "ok") != 0)
			continue;
		if (!fdt_getprop(fdt, sub, "no-map", NULL))
			continue;
		int rlen = 0;
		const void *reg = fdt_getprop(fdt, sub, "reg", &rlen);
		if (!reg || rlen < 16)
			continue;
		fdt64_t raw[2];
		memcpy(raw, reg, sizeof(raw));
		uint64_t s = fdt64_to_cpu(raw[0]);
		uint64_t sz = fdt64_to_cpu(raw[1]);
		if (sz > 0ULL && s <= pa && pa + size <= s + sz)
			return true;
	}
	return false;
}

static void test_monitor_frames_published_nomap(void)
{
	struct test_env env;
	struct gl2_pt_boot_info boot;

	memset(&env, 0, sizeof(env));
	env.ram = alloc_page_aligned(TEST_RAM_SIZE);
	env.frames = alloc_page_aligned((size_t)gl2_pt_frame_table_bytes(TEST_RAM_SIZE));
	make_standard_boot(&env, &boot);
	assert(gl2_pt_init_boot(&env.pt, &boot) == GL2_PT_OK);

	const uint64_t mon_pa = boot.carveout_pa;
	const uint64_t aux_pa = TEST_RAM_BASE + (1000ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t aux_size = 8ULL << GL2_PT_PAGE_SHIFT;
	const uint64_t img_pa = TEST_RAM_BASE + (200ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t split_pa = TEST_RAM_BASE + (300ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t relay_pa = TEST_RAM_BASE + (400ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t reloc_pa = TEST_RAM_BASE + (410ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t smp_blk_pa = TEST_RAM_BASE + (500ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t stack0_pa = TEST_RAM_BASE + (600ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t stack1_pa = TEST_RAM_BASE + (601ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t stack2_pa = TEST_RAM_BASE + (620ULL << GL2_PT_PAGE_SHIFT);

	struct gl2_pt_pa_range ranges[GL2_PT_MAX_MONITOR_NOMAP];
	size_t cnt = 0;

	/* Overflow, empty, out-of-RAM, and capacity checks */
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      UINT64_MAX - 0x100ULL, 0x200ULL) == -1);
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      UINT64_MAX - 0x100ULL, 0x100ULL) == -1);
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      img_pa, 0ULL) == 0 && cnt == 0U);
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      TEST_RAM_BASE + TEST_RAM_SIZE,
					      GL2_PT_PAGE_SIZE) == 0 && cnt == 0U);
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 0U,
					      img_pa, GL2_PT_PAGE_SIZE) == -1 && cnt == 0U);

	/* 1. Carveout (CODE/STATE/RO/STACKS, leaving MAILBOX 0x50000..0x54000 unmarked) */
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      mon_pa, 0x50000ULL) == 0);
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      mon_pa + 0x54000ULL, 0x20000ULL) == 0);
	/* 2. Frame table + mon_ttbr0 */
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      aux_pa, aux_size) == 0);
	/* 3. Unaligned resident image: rounds outward to [img_pa, img_pa + 3 pages) */
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      img_pa + 0x123ULL,
					      (2ULL << GL2_PT_PAGE_SHIFT) + 0x456ULL) == 0);
	/* Range spanning 5 pages whose middle 2 pages are covered by aura-secondary-ro@ */
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      split_pa, 5ULL << GL2_PT_PAGE_SHIFT) == 0);
	/* 4. Relay (fully covered by existing no-map) + relocated_from (uncovered) */
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      relay_pa, GL2_PT_PAGE_SIZE) == 0);
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      reloc_pa, GL2_PT_PAGE_SIZE) == 0);
	/* 5. Secondary block + two adjacent stacks (merged) + one stack over disabled node */
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      smp_blk_pa, 2ULL << GL2_PT_PAGE_SHIFT) == 0);
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      stack1_pa, GL2_PT_PAGE_SIZE) == 0);
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      stack0_pa, GL2_PT_PAGE_SIZE) == 0);
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, 64U,
					      stack2_pa, GL2_PT_PAGE_SIZE) == 0);

	/* Verify list capacity overflow on disjoint range */
	assert(gl2_pt_mark_and_record_monitor(&env.pt, ranges, &cnt, cnt,
					      TEST_RAM_BASE + (700ULL << GL2_PT_PAGE_SHIFT),
					      GL2_PT_PAGE_SIZE) == -1);

	uint8_t fdt[16384], orig[16384], scratch[16384];
	uint64_t mpidrs[GL2_PT_MAX_CPUS];
	size_t n_cpus = 0;

	build_test_handoff_fdt(fdt, sizeof(fdt), mon_pa, false, false);
	assert(fdt_open_into(fdt, fdt, sizeof(fdt)) == 0);
	int resv = fdt_path_offset(fdt, "/reserved-memory");
	assert(resv >= 0);
	/* Existing enabled no-map splitting split_pa[1..3) */
	add_test_resv_node(fdt, resv, "aura-secondary-ro@mid",
			   split_pa + (1ULL << GL2_PT_PAGE_SHIFT),
			   2ULL << GL2_PT_PAGE_SHIFT, true, false);
	/* Existing enabled no-map fully covering relay_pa */
	add_test_resv_node(fdt, resv, "aura-secondary-ro@relay",
			   relay_pa, GL2_PT_PAGE_SIZE, true, false);
	/* Disabled no-map covering stack2_pa: must NOT suppress publication */
	add_test_resv_node(fdt, resv, "disabled-nomap@stack2",
			   stack2_pa, GL2_PT_PAGE_SIZE, true, true);
	/* Zero-size placeholder and dynamic size-only node: ignored */
	add_test_resv_node(fdt, resv, "placeholder@0", 0ULL, 0ULL, false, false);
	assert(fdt_pack(fdt) == 0);
	uint32_t orig_sz = fdt_totalsize(fdt);
	memcpy(orig, fdt, orig_sz);

	/* REGS mode leaves aurora-gl2-ptmon-mon@ nodes out */
	assert(gl2_pt_publish_dt_tx_ex(fdt, scratch, (int)sizeof(fdt), mon_pa,
				       aux_pa, aux_size, GL2_PT_MODE_REGS,
				       ranges, cnt, mpidrs, GL2_PT_MAX_CPUS,
				       &n_cpus) == 0);
	char path[96];
	snprintf(path, sizeof(path), "/reserved-memory/aurora-gl2-ptmon-mon@%lx",
		 (unsigned long)img_pa);
	assert(fdt_path_offset(fdt, path) == -FDT_ERR_NOTFOUND);

	/* FULL mode publishes every uncovered monitor-typed sub-range */
	memcpy(fdt, orig, orig_sz);
	assert(gl2_pt_publish_dt_tx_ex(fdt, scratch, (int)sizeof(fdt), mon_pa,
				       aux_pa, aux_size, GL2_PT_MODE_FULL,
				       ranges, cnt, mpidrs, GL2_PT_MAX_CPUS,
				       &n_cpus) == 0);
	assert_no_overlapping_enabled_resv(fdt);

	/* Every GL2_PT_FRAME_MONITOR frame is covered by an enabled no-map node */
	for (uint64_t pfn = 0; pfn < TEST_RAM_PAGES; pfn++) {
		if (gl2_fr_type(env.frames[pfn]) == GL2_PT_FRAME_MONITOR) {
			assert(pa_covered_by_enabled_nomap(
				fdt, pfn_pa(pfn), GL2_PT_PAGE_SIZE));
		}
	}

	/* No duplicates for carveout, aux, or relay */
	snprintf(path, sizeof(path), "/reserved-memory/aurora-gl2-ptmon-mon@%lx",
		 (unsigned long)mon_pa);
	assert(fdt_path_offset(fdt, path) == -FDT_ERR_NOTFOUND);
	snprintf(path, sizeof(path), "/reserved-memory/aurora-gl2-ptmon-mon@%lx",
		 (unsigned long)aux_pa);
	assert(fdt_path_offset(fdt, path) == -FDT_ERR_NOTFOUND);
	snprintf(path, sizeof(path), "/reserved-memory/aurora-gl2-ptmon-mon@%lx",
		 (unsigned long)relay_pa);
	assert(fdt_path_offset(fdt, path) == -FDT_ERR_NOTFOUND);

	/* Adjacent stacks merged into one 2-page node */
	snprintf(path, sizeof(path), "/reserved-memory/aurora-gl2-ptmon-mon@%lx",
		 (unsigned long)stack0_pa);
	int snode = fdt_path_offset(fdt, path);
	assert(snode >= 0);
	int slen = 0;
	const void *sreg = fdt_getprop(fdt, snode, "reg", &slen);
	assert(sreg && slen == 16);
	fdt64_t sraw[2];
	memcpy(sraw, sreg, sizeof(sraw));
	assert(fdt64_to_cpu(sraw[0]) == stack0_pa &&
	       fdt64_to_cpu(sraw[1]) == (2ULL << GL2_PT_PAGE_SHIFT));
	snprintf(path, sizeof(path), "/reserved-memory/aurora-gl2-ptmon-mon@%lx",
		 (unsigned long)stack1_pa);
	assert(fdt_path_offset(fdt, path) == -FDT_ERR_NOTFOUND);

	/* Split range emitted left [0..1) and right [3..5) */
	snprintf(path, sizeof(path), "/reserved-memory/aurora-gl2-ptmon-mon@%lx",
		 (unsigned long)split_pa);
	assert(fdt_path_offset(fdt, path) >= 0);
	snprintf(path, sizeof(path), "/reserved-memory/aurora-gl2-ptmon-mon@%lx",
		 (unsigned long)(split_pa + (3ULL << GL2_PT_PAGE_SHIFT)));
	assert(fdt_path_offset(fdt, path) >= 0);

	/* Stack over disabled no-map node was published */
	snprintf(path, sizeof(path), "/reserved-memory/aurora-gl2-ptmon-mon@%lx",
		 (unsigned long)stack2_pa);
	assert(fdt_path_offset(fdt, path) >= 0);

	/* Overlapping enabled non-no-map node fails closed with FDT intact */
	memcpy(fdt, orig, orig_sz);
	assert(fdt_open_into(fdt, fdt, sizeof(fdt)) == 0);
	resv = fdt_path_offset(fdt, "/reserved-memory");
	add_test_resv_node(fdt, resv, "mapped-conflict@reloc",
			   reloc_pa, GL2_PT_PAGE_SIZE, false, false);
	assert(fdt_pack(fdt) == 0);
	uint32_t bad_sz = fdt_totalsize(fdt);
	uint8_t bad_orig[16384];
	memcpy(bad_orig, fdt, bad_sz);
	assert(gl2_pt_publish_dt_tx_ex(fdt, scratch, (int)sizeof(fdt), mon_pa,
				       aux_pa, aux_size, GL2_PT_MODE_FULL,
				       ranges, cnt, mpidrs, GL2_PT_MAX_CPUS,
				       &n_cpus) == -1);
	assert_fdt_fallback_intact(fdt, bad_orig, bad_sz);

	/* Unaligned boundary of existing enabled no-map node inside range fails closed */
	memcpy(fdt, orig, orig_sz);
	assert(fdt_open_into(fdt, fdt, sizeof(fdt)) == 0);
	resv = fdt_path_offset(fdt, "/reserved-memory");
	add_test_resv_node(fdt, resv, "unaligned-nomap@img",
			   img_pa + 0x1000ULL, 0x1000ULL, true, false);
	assert(fdt_pack(fdt) == 0);
	bad_sz = fdt_totalsize(fdt);
	memcpy(bad_orig, fdt, bad_sz);
	assert(gl2_pt_publish_dt_tx_ex(fdt, scratch, (int)sizeof(fdt), mon_pa,
				       aux_pa, aux_size, GL2_PT_MODE_FULL,
				       ranges, cnt, mpidrs, GL2_PT_MAX_CPUS,
				       &n_cpus) == -1);
	assert_fdt_fallback_intact(fdt, bad_orig, bad_sz);

	/* Out-of-space fails closed with FDT intact */
	memcpy(fdt, orig, orig_sz);
	assert(gl2_pt_publish_dt_tx_ex(fdt, scratch, (int)orig_sz + 16, mon_pa,
				       aux_pa, aux_size, GL2_PT_MODE_FULL,
				       ranges, cnt, mpidrs, GL2_PT_MAX_CPUS,
				       &n_cpus) == -1);
	assert_fdt_fallback_intact(fdt, orig, orig_sz);

	env_destroy(&env);
}

static void test_set_tcr_granule_confusion_refused(void)
{
	struct test_env env;

	env_init(&env);

	uint64_t pfn_kroot = 40;
	uint64_t pfn_u16 = 300; /* 64 KiB aligned */
	uint64_t pfn_u64 = 304; /* 64 KiB aligned (4 x 16 KiB frames: 304..307) */
	uint64_t pfn_u4 = 308;  /* 64 KiB aligned so cross-granule checks hit frame type */

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u16), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u4), GL2_PT_FRAME_USER_4K_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u64), GL2_PT_FRAME_USER_64K_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);

	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, false);
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	uint64_t slot_ttbr0 = 0;
	uint64_t slot_tcr = base.tcr_el1;
	uint64_t base_tcr_no_geom = base.tcr_el1 & ~(GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK |
						     GL2_TCR_EPD0);

	/*
	 * 4 KiB root attack & regression checks:
	 *   1) Install 4 KiB L0 root R4 (TG0=4K, T0SZ=16, EPD0=0).
	 *   2) SET_TCR(EPD0=1, TG0=16K, T0SZ=16): allowed while walks disabled,
	 *      must NOT overwrite pinned_user_root_granule.
	 *   3a) SET_TCR(EPD0=0, TG0=16K, T0SZ=16): reproduces the e179db20 bug;
	 *       must be refused -EACCES with TCR and granule state unchanged.
	 *   3b) SWITCH_USER_ROOT(R4, ...): regression coverage (already refused
	 *       at e179db20 because SWITCH_USER_ROOT re-validates R4's type).
	 *   4) SET_TCR(EPD0=0, TG0=4K, T0SZ=16): legitimate restore succeeds.
	 */
	uint64_t cfg_4k = GL2_PT_SWITCH_USE_GRANULE |
			  ((uint64_t)GL2_PT_GRANULE_4K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16ULL;

	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u4), 10ULL,
					  cfg_4k, 0ULL, &slot_ttbr0, &slot_tcr) ==
	       GL2_PT_OK);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_4K);
	assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_4K);

	uint64_t tcr_epd0_16k = base_tcr_no_geom | GL2_TCR_EPD0 | GL2_TCR_TG0_16K | 16ULL;

	assert(gl2_pt_set_tcr(&env.pt, 0, tcr_epd0_16k, &slot_tcr) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_16K);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_4K);

	/* 3a: SET_TCR -> SET_TCR(EPD0=0, TG0=16K) attack refused */
	assert(gl2_pt_set_tcr(&env.pt, 0, base_tcr_no_geom | GL2_TCR_TG0_16K | 16ULL,
			      &slot_tcr) == GL2_PT_ERR_ACCES);
	assert((slot_tcr & GL2_TCR_EPD0) != 0ULL);

	/* 3b: SET_TCR -> SWITCH_USER_ROOT(R4, clear EPD0 while TG0=16K) attack refused */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u4),
					  10ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_EPD0, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u4), 10ULL,
					  0ULL, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4]) == 1U);

	/* 4: Re-enabling EPD0=0 with the pinned 4K granule succeeds */
	assert(gl2_pt_set_tcr(&env.pt, 0, base_tcr_no_geom | GL2_TCR_TG0_4K | 16ULL,
			      &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_EPD0) == 0ULL && (slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);

	/*
	 * 64 KiB L1 root (T0SZ=17 is valid for both 64K L1 and 16K L1):
	 * SET_TCR -> SET_TCR reproduces the e179db20 bug; SWITCH_USER_ROOT is
	 * regression coverage.
	 */
	uint64_t cfg_64k = GL2_PT_SWITCH_USE_GRANULE |
			   ((uint64_t)GL2_PT_GRANULE_64K << GL2_PT_SWITCH_GRANULE_SHIFT) | 17ULL;

	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u64), 11ULL,
					  cfg_64k, 0ULL, &slot_ttbr0, &slot_tcr) ==
	       GL2_PT_OK);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_64K);

	uint64_t tcr_epd0_16k_17 = base_tcr_no_geom | GL2_TCR_EPD0 | GL2_TCR_TG0_16K | 17ULL;

	assert(gl2_pt_set_tcr(&env.pt, 0, tcr_epd0_16k_17, &slot_tcr) == GL2_PT_OK);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_64K);

	assert(gl2_pt_set_tcr(&env.pt, 0, base_tcr_no_geom | GL2_TCR_TG0_16K | 17ULL,
			      &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u64),
					  11ULL | GL2_PT_SWITCH_F_TCR_MASK,
					  GL2_TCR_EPD0, 0ULL,
					  &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_tcr(&env.pt, 0, base_tcr_no_geom | GL2_TCR_TG0_64K | 17ULL,
			      &slot_tcr) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u64]) == 1U);

	/*
	 * Exhaustive matrix: all 18 (pinned granule x requested TG0 x EPD0)
	 * combinations, each run directly and after a SET_TCR(EPD0=1, 16K) park
	 * step, through both SET_TCR and SWITCH_USER_ROOT. On every refusal,
	 * verify saved TCR/TTBR0 and both granule fields remain unchanged.
	 */
	const struct {
		uint32_t gran;
		uint64_t tg0;
		uint64_t pa;
		uint64_t t0sz;
	} roots[3] = {
		{ GL2_PT_GRANULE_16K, GL2_TCR_TG0_16K, pfn_pa(pfn_u16), 16ULL },
		{ GL2_PT_GRANULE_4K,  GL2_TCR_TG0_4K,  pfn_pa(pfn_u4),  16ULL },
		{ GL2_PT_GRANULE_64K, GL2_TCR_TG0_64K, pfn_pa(pfn_u64), 17ULL },
	};
	const uint64_t req_tg0s[3] = { GL2_TCR_TG0_16K, GL2_TCR_TG0_4K, GL2_TCR_TG0_64K };
	const uint32_t req_grans[3] = { GL2_PT_GRANULE_16K, GL2_PT_GRANULE_4K, GL2_PT_GRANULE_64K };

	for (uint32_t p = 0; p < 3U; p++) {
		for (uint32_t pre_16k = 0; pre_16k < 2U; pre_16k++) {
			for (uint32_t r = 0; r < 3U; r++) {
				for (uint32_t epd0 = 0; epd0 < 2U; epd0++) {
					/* Pin root[p] with EPD0=0 and its exact granule */
					uint64_t pin_set = roots[p].tg0 | roots[p].t0sz;
					uint64_t pin_clr = GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK |
							   GL2_TCR_EPD0;

					assert(gl2_pt_switch_user_root_ex(&env.pt, 0, roots[p].pa,
									  20ULL | GL2_PT_SWITCH_F_TCR_MASK,
									  pin_clr, pin_set,
									  &slot_ttbr0, &slot_tcr) ==
					       GL2_PT_OK);
					assert(env.pt.cpus[0].pinned_user_root_granule ==
					       roots[p].gran);

					if (pre_16k) {
						uint64_t park_tcr = base_tcr_no_geom |
								    GL2_TCR_EPD0 |
								    GL2_TCR_TG0_16K |
								    roots[p].t0sz;

						assert(gl2_pt_set_tcr(&env.pt, 0, park_tcr,
								      &slot_tcr) == GL2_PT_OK);
						assert(env.pt.cpus[0].pinned_user_root_granule ==
						       roots[p].gran);
					}

					uint64_t saved_tcr_before = slot_tcr;
					uint64_t saved_ttbr0_before = slot_ttbr0;
					uint8_t pinned_before = env.pt.cpus[0].pinned_user_root_granule;
					uint8_t active_before = env.pt.cpus[0].active_user_granule;

					/* Expected SET_TCR verdict */
					bool want_set_tcr = epd0 ?
							    (req_grans[r] == roots[p].gran ||
							     req_grans[r] == GL2_PT_GRANULE_16K) :
							    (req_grans[r] == roots[p].gran);
					uint64_t try_tcr = base_tcr_no_geom | req_tg0s[r] |
							   roots[p].t0sz |
							   (epd0 ? GL2_TCR_EPD0 : 0ULL);
					int64_t rc_tcr = gl2_pt_set_tcr(&env.pt, 0, try_tcr,
									&slot_tcr);

					assert(rc_tcr == (want_set_tcr ? GL2_PT_OK : GL2_PT_ERR_ACCES));
					if (!want_set_tcr) {
						assert(slot_tcr == saved_tcr_before);
						assert(slot_ttbr0 == saved_ttbr0_before);
						assert(env.pt.cpus[0].pinned_user_root_granule ==
						       pinned_before);
						assert(env.pt.cpus[0].active_user_granule ==
						       active_before);
					}

					/* Re-establish state before testing SWITCH_USER_ROOT */
					assert(gl2_pt_switch_user_root_ex(&env.pt, 0, roots[p].pa,
									  20ULL | GL2_PT_SWITCH_F_TCR_MASK,
									  pin_clr, pin_set,
									  &slot_ttbr0, &slot_tcr) ==
					       GL2_PT_OK);
					if (pre_16k) {
						uint64_t park_tcr = base_tcr_no_geom |
								    GL2_TCR_EPD0 |
								    GL2_TCR_TG0_16K |
								    roots[p].t0sz;

						assert(gl2_pt_set_tcr(&env.pt, 0, park_tcr,
								      &slot_tcr) == GL2_PT_OK);
					}

					saved_tcr_before = slot_tcr;
					saved_ttbr0_before = slot_ttbr0;
					pinned_before = env.pt.cpus[0].pinned_user_root_granule;
					active_before = env.pt.cpus[0].active_user_granule;

					/*
					 * SWITCH_USER_ROOT always pins/validates root[p] against
					 * requested TG0, so only req_grans[r] == roots[p].gran
					 * is ever valid (even with EPD0=1).
					 */
					uint64_t sw_clr = GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK |
							  GL2_TCR_EPD0;
					uint64_t sw_set = req_tg0s[r] | roots[p].t0sz |
							  (epd0 ? GL2_TCR_EPD0 : 0ULL);
					int64_t rc_sw = gl2_pt_switch_user_root_ex(
						&env.pt, 0, roots[p].pa,
						21ULL | GL2_PT_SWITCH_F_TCR_MASK,
						sw_clr, sw_set, &slot_ttbr0, &slot_tcr);

					assert(rc_sw == ((req_grans[r] == roots[p].gran) ?
							 GL2_PT_OK : GL2_PT_ERR_ACCES));
					if (req_grans[r] != roots[p].gran) {
						assert(slot_tcr == saved_tcr_before);
						assert(slot_ttbr0 == saved_ttbr0_before);
						assert(env.pt.cpus[0].pinned_user_root_granule ==
						       pinned_before);
						assert(env.pt.cpus[0].active_user_granule ==
						       active_before);
					}
				}
			}
		}
	}

	/*
	 * Reserved TG0 encoding (0b11) in caller_tcr_slot must be refused with
	 * -EINVAL by SWITCH_USER_ROOT rather than falling back to active_user_granule.
	 */
	{
		uint64_t bad_tcr = base_tcr_no_geom | GL2_TCR_EPD0 | (3ULL << 14) | 16ULL;
		uint64_t bad_ttbr0 = slot_ttbr0;
		uint8_t p_before = env.pt.cpus[0].pinned_user_root_granule;
		uint8_t a_before = env.pt.cpus[0].active_user_granule;

		assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16), 22ULL,
						  0ULL, 0ULL, &bad_ttbr0, &bad_tcr) ==
		       GL2_PT_ERR_INVAL);
		assert(bad_tcr == (base_tcr_no_geom | GL2_TCR_EPD0 | (3ULL << 14) | 16ULL));
		assert(bad_ttbr0 == slot_ttbr0);
		assert(env.pt.cpus[0].pinned_user_root_granule == p_before);
		assert(env.pt.cpus[0].active_user_granule == a_before);
	}

	/*
	 * Lifecycle reset checks (no root pinned, sleep -> re-arm, sleep -> reset):
	 * Pin 4K root, park via PREPARE_SLEEP, then verify both ARM_CPU(REARM)
	 * and CPU_RESET_ENTER reset pinned_user_root_granule back to 16K so
	 * SET_TCR with TG0=4K or TG0=64K (either EPD0 value) is refused.
	 */
	uint64_t pfn_kl1 = 310, pfn_kl2 = 311, pfn_kl3 = 312, pfn_ktext = 313, pfn_req = 314;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	struct scan_cfg scan_ok = { 0 };

	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_ktext), 1, 0,
				   test_exec_scanner, &scan_ok, NULL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kroot), 0,
				  mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0,
				  mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0,
				  mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(pfn_pa(pfn_ktext), PTE_SLOT10_KRX), 3) == GL2_PT_OK);

	/* 1) Pin 4K root -> PREPARE_SLEEP -> ARM_CPU(REARM) */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u4), 23ULL,
					  cfg_4k, 0ULL, &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_4K);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_user_root_pa == 0ULL);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_16K);

	struct gl2_pt_arm_regs wake_regs = base;

	assert(gl2_pt_arm_cpu(&env.pt, 0, GL2_PT_ARM_REARM, &wake_regs,
			      host_arm_hw, &env) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_user_root_pa == 0ULL);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_16K);
	assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_16K);

	/* No root pinned: TG0=4K and TG0=64K refused for both EPD0=0 and EPD0=1; 16K EPD0=0 refused */
	slot_tcr = base.tcr_el1;
	for (uint32_t r = 0; r < 3U; r++) {
		for (uint32_t epd0 = 0; epd0 < 2U; epd0++) {
			bool want_ok = (epd0 == 1U && req_grans[r] == GL2_PT_GRANULE_16K);
			uint64_t try_tcr = base_tcr_no_geom | req_tg0s[r] | 16ULL |
					   (epd0 ? GL2_TCR_EPD0 : 0ULL);
			uint64_t tcr_before = slot_tcr;

			assert(gl2_pt_set_tcr(&env.pt, 0, try_tcr, &slot_tcr) ==
			       (want_ok ? GL2_PT_OK : GL2_PT_ERR_ACCES));
			if (!want_ok) {
				assert(slot_tcr == tcr_before);
				assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_16K);
				assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_16K);
			}
		}
	}

	/* 2) Pin 4K root -> SET_CPU_START -> PREPARE_SLEEP -> CPU_RESET_ENTER */
	struct gl2_pt_cpu_start_req *sreq = (struct gl2_pt_cpu_start_req *)pfn_va(&env, pfn_req);

	*sreq = (struct gl2_pt_cpu_start_req){
		.kernel_root_pa = pfn_pa(pfn_kroot),
		.tcr_el1 = base.tcr_el1,
		.mair_el1 = base.mair_el1,
		.sctlr_el1 = base.sctlr_el1,
		.vbar_el1 = 0xFFFF000000000000ULL + (1ULL << GL2_PT_PAGE_SHIFT),
		.entry_va = 0xFFFF000000000000ULL + (1ULL << GL2_PT_PAGE_SHIFT),
		.context_arg = 0x12345678ULL,
		.flags = 0,
	};
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 0, pfn_pa(pfn_req), 0) == GL2_PT_OK);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u4), 24ULL,
					  cfg_4k, 0ULL, &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_4K);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_OK);

	struct gl2_pt_cpu_start_req out_req;

	assert(gl2_pt_cpu_reset_enter(&env.pt, 0, host_arm_hw, &env, &out_req) == GL2_PT_OK);
	assert(env.pt.cpus[0].active_user_root_pa == 0ULL);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_16K);
	assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_16K);

	slot_tcr = out_req.tcr_el1;
	assert(gl2_pt_set_tcr(&env.pt, 0, base_tcr_no_geom | GL2_TCR_EPD0 | GL2_TCR_TG0_4K | 16ULL,
			      &slot_tcr) == GL2_PT_ERR_ACCES);
	assert(slot_tcr == out_req.tcr_el1);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_16K);
	assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_16K);

	env_destroy(&env);
}

static void test_prepare_sleep_disables_walks_before_unpin(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_kroot = 40;
	const uint64_t pfn_u16 = 300;
	const uint64_t pfn_u4 = 304;
	const uint64_t pfn_s2 = 308;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u16), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u4), GL2_PT_FRAME_USER_4K_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2), GL2_PT_FRAME_S2_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);

	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, true);
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(gl2_pt_arm_cpu(&env.pt, 1, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	/*
	 * Attack reproducer (mon_ttbr0 / caller_ctx slot path):
	 *   1) CPU 0 installs 4 KiB user root A (EPD0=0, TG0=4K) and Stage-2 root S2.
	 *   2) While pinned, CPU 1 cannot retype A or S2 to ORDINARY (-EBUSY).
	 *   3) CPU 0 calls PREPARE_SLEEP and returns without actually powering down.
	 *   4) Saved caller state MUST have EPD0=1, TG0=16K, TTBR0=0, VTTBR=0 and
	 *      a local TLBI executed before pins drop, so CPU 0 cannot walk A or S2
	 *      when CPU 1 subsequently retypes A and S2 to ORDINARY.
	 */
	uint64_t slot_ttbr0 = 0;
	uint64_t slot_tcr = base.tcr_el1;
	uint64_t cfg_4k = GL2_PT_SWITCH_USE_GRANULE |
			  ((uint64_t)GL2_PT_GRANULE_4K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16ULL;

	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u4), 10ULL,
					  cfg_4k, 0ULL, &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	/* Enable lower-half walks (EPD0=0) on CPU 0 */
	slot_tcr &= ~GL2_TCR_EPD0;
	assert(gl2_pt_set_tcr(&env.pt, 0, slot_tcr, &slot_tcr) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_EPD0) == 0ULL);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert((slot_ttbr0 & GL2_PTE_4K_OA_MASK) == pfn_pa(pfn_u4));

	uint64_t vtcr_l1 = mk_valid_vtcr(1, 24);

	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2), 1ULL << 48, vtcr_l1) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4]) == 1U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2]) == 1U);
	assert(gl2_pt_retype(&env.pt, 1, pfn_pa(pfn_u4), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_retype(&env.pt, 1, pfn_pa(pfn_s2), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);

	/* Error cases must not clobber caller slots or pins */
	uint64_t saved_tcr = slot_tcr, saved_ttbr0 = slot_ttbr0;

	assert(gl2_pt_prepare_sleep_ex(&env.pt, 0, 1ULL << 2, &slot_ttbr0, &slot_tcr,
				       NULL, 0) == GL2_PT_ERR_INVAL);
	assert(slot_tcr == saved_tcr && slot_ttbr0 == saved_ttbr0);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4]) == 1U &&
	       gl2_fr_aux_cnt(env.frames[pfn_s2]) == 1U);

	/* Refused while in_guest_ctx != 0 without modifying slots or pins */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, 0, 0, 0, GL2_PT_HCR_GUEST_MUST_SET, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_prepare_sleep_ex(&env.pt, 0, 0, &slot_ttbr0, &slot_tcr,
				       NULL, 0) == GL2_PT_ERR_BUSY);
	assert(slot_tcr == saved_tcr && slot_ttbr0 == saved_ttbr0);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, 0) == GL2_PT_OK);

	/* Now call PREPARE_SLEEP on CPU 0; assert pins are STILL 1 when tlbi_local fires */
	uint64_t tlbi_local_before = env.tlbi_local_count;

	env.tlbi_local_watch_pfn0 = pfn_u4;
	env.tlbi_local_watch_pfn1 = pfn_s2;
	env.tlbi_local_seen_aux0 = 0;
	env.tlbi_local_seen_aux1 = 0;

	assert(gl2_pt_prepare_sleep_ex(&env.pt, 0, GL2_PT_SLEEP_F_DISABLE_DCACHE,
				       &slot_ttbr0, &slot_tcr, NULL, 0) == GL2_PT_OK);
	assert(env.tlbi_local_seen_aux0 == 1U);
	assert(env.tlbi_local_seen_aux1 == 1U);
	env.tlbi_local_watch_pfn0 = 0;
	env.tlbi_local_watch_pfn1 = 0;
	assert(slot_ttbr0 == 0ULL);
	assert((slot_tcr & GL2_TCR_EPD0) != 0ULL);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_16K);
	assert((slot_tcr & GL2_TCR_T0SZ_MASK) == (base.tcr_el1 & GL2_TCR_T0SZ_MASK));
	assert(env.last_vttbr == 0ULL);
	assert((env.last_sctlr & GL2_SCTLR_C) == 0ULL);
	assert(env.tlbi_local_count == tlbi_local_before + 1U);
	assert(env.pt.cpus[0].active_user_root_pa == 0ULL);
	assert(env.pt.cpus[0].active_s2_root_pa == 0ULL);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_PARKED_SLEEP);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2]) == 0U);

	/* CPU 1 can now safely retype both A and S2 to ORDINARY; CPU 0 cannot walk them */
	assert(gl2_pt_retype(&env.pt, 1, pfn_pa(pfn_u4), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 1, pfn_pa(pfn_s2), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);

	/* Parked CPU 0 cannot re-enable EPD0=0 or switch roots until re-armed */
	assert(gl2_pt_set_tcr(&env.pt, 0, slot_tcr & ~GL2_TCR_EPD0, &slot_tcr) == GL2_PT_ERR_PERM);
	assert((slot_tcr & GL2_TCR_EPD0) != 0ULL && slot_ttbr0 == 0ULL);
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16), 11ULL,
					  0ULL, 0ULL, &slot_ttbr0, &slot_tcr) == GL2_PT_ERR_PERM);

	/* Re-arming CPU 0 with its returned state (EPD0=1, TTBR0=0) succeeds */
	struct gl2_pt_arm_regs ok_rearm = base;

	ok_rearm.tcr_el1 = slot_tcr;
	ok_rearm.ttbr0_el1 = slot_ttbr0;
	assert(gl2_pt_arm_cpu(&env.pt, 0, GL2_PT_ARM_REARM, &ok_rearm,
			      host_arm_hw, &env) == GL2_PT_OK);

	/* Direct-write path (caller slots NULL, mon_ttbr0 == 0) with 16 KiB user root */
	assert(gl2_pt_switch_user_root_ex(&env.pt, 0, pfn_pa(pfn_u16), 12ULL,
					  0ULL, 0ULL, NULL, NULL) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u16]) == 1U);
	env.last_ttbr0 = pfn_pa(pfn_u16);
	env.last_tcr = base.tcr_el1 & ~GL2_TCR_EPD0;
	tlbi_local_before = env.tlbi_local_count;
	env.tlbi_local_watch_pfn0 = pfn_u16;
	env.tlbi_local_seen_aux0 = 0;

	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_OK);
	assert(env.tlbi_local_seen_aux0 == 1U);
	env.tlbi_local_watch_pfn0 = 0;
	assert(env.last_ttbr0 == 0ULL);
	assert((env.last_tcr & GL2_TCR_EPD0) != 0ULL);
	assert((env.last_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_16K);
	assert(env.last_vttbr == 0ULL);
	assert(env.tlbi_local_count == tlbi_local_before + 1U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u16]) == 0U);
	assert(gl2_pt_retype(&env.pt, 1, pfn_pa(pfn_u16), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);

	/* Re-arming CPU 0 with the retyped 16 KiB ORDINARY frame and EPD0=0 is refused */
	struct gl2_pt_arm_regs bad_rearm = base;

	bad_rearm.tcr_el1 &= ~GL2_TCR_EPD0;
	bad_rearm.ttbr0_el1 = pfn_pa(pfn_u16);
	assert(gl2_pt_arm_cpu(&env.pt, 0, GL2_PT_ARM_REARM, &bad_rearm,
			      host_arm_hw, &env) == GL2_PT_ERR_ACCES);

	/* GL2_PT_SLEEP_F_ABORT enforces EPD0=1/TTBR0=0/16K even if caller slots drifted */
	slot_tcr = (base.tcr_el1 & ~(GL2_TCR_EPD0 | GL2_TCR_TG0_MASK)) | GL2_TCR_TG0_4K;
	slot_ttbr0 = pfn_pa(pfn_u16);
	assert(gl2_pt_prepare_sleep_ex(&env.pt, 0, GL2_PT_SLEEP_F_ABORT,
				       &slot_ttbr0, &slot_tcr, NULL, 0) == GL2_PT_OK);
	assert(slot_ttbr0 == 0ULL);
	assert((slot_tcr & GL2_TCR_EPD0) != 0ULL);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_16K);
	assert(env.pt.cpus[0].active_user_root_pa == 0ULL);
	assert(env.pt.cpus[0].pinned_user_root_granule == GL2_PT_GRANULE_16K);
	assert(env.pt.cpus[0].active_user_granule == GL2_PT_GRANULE_16K);
	/* Re-enabling EPD0=0 without SWITCH_USER_ROOT stays refused */
	assert(gl2_pt_set_tcr(&env.pt, 0, slot_tcr & ~GL2_TCR_EPD0, &slot_tcr) ==
	       GL2_PT_ERR_ACCES);

	env_destroy(&env);
}

static void test_sleep_abort_pre_sleep_wake_and_s2_tlbi_vtcr(void)
{
	struct test_env env;

	/* --- Part 1: Sleep flags, abort recovery, pre-sleep wake race, S2 across suspend --- */
	env_init(&env);

	const uint64_t pfn_kroot = 100;
	const uint64_t pfn_l1 = 101;
	const uint64_t pfn_l2 = 102;
	const uint64_t pfn_l3 = 103;
	const uint64_t pfn_ktext = 104;
	const uint64_t pfn_uroot = 105;
	const uint64_t pfn_req = 106;
	const uint64_t pfn_s2_base = 128; /* 16-page aligned for concatenated L2 T0SZ=24 root */

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	struct scan_cfg scan = { 0 };

	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_ktext), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_uroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	for (uint32_t i = 0; i < 16U; i++) {
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + i),
				     GL2_PT_FRAME_S2_PT, 2,
				     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	}
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kroot), 0,
				  mk_table_pte(pfn_pa(pfn_l1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l1), 0,
				  mk_table_pte(pfn_pa(pfn_l2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0,
				  mk_table_pte(pfn_pa(pfn_l3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 3,
				  mk_l3_pte(pfn_pa(pfn_ktext), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, false);

	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	/* Invalid PREPARE_SLEEP flag combinations */
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0x4ULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_prepare_sleep(&env.pt, 0,
				    GL2_PT_SLEEP_F_DISABLE_DCACHE | GL2_PT_SLEEP_F_ABORT) ==
	       GL2_PT_ERR_INVAL);
	/* ABORT refused when CPU is not PARKED_SLEEP */
	assert(gl2_pt_prepare_sleep(&env.pt, 0, GL2_PT_SLEEP_F_ABORT) == GL2_PT_ERR_PERM);

	const uint64_t vtcr_l2_16p = (24ULL) | (1ULL << 6) | (2ULL << 14) |
				     (5ULL << 16) | (1ULL << 19) | (1ULL << 31);
	const uint64_t entry_va = 0xFFFF00000000C000ULL;
	struct gl2_pt_cpu_start_req *req = (struct gl2_pt_cpu_start_req *)pfn_va(&env, pfn_req);
	struct gl2_pt_cpu_start_req out_req;

	memset(req, 0, sizeof(*req));
	req->kernel_root_pa = pfn_pa(pfn_kroot);
	req->tcr_el1 = base.tcr_el1;
	req->mair_el1 = base.mair_el1;
	req->sctlr_el1 = base.sctlr_el1;
	req->vbar_el1 = TEST_HOST_VBAR_VA;
	req->entry_va = entry_va;
	req->context_arg = 0xBEEFULL;

	/* Aborted suspend after flags == 0: unpins roots, sets EPD0, ABORT restores REARMED */
	uint64_t slot_ttbr0 = 0;
	uint64_t slot_tcr = base.tcr_el1 & ~GL2_TCR_EPD0;

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_uroot), 7, 0,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), (5ULL << 48),
				 vtcr_l2_16p) == GL2_PT_OK);
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 0, pfn_pa(pfn_req), 0) == GL2_PT_OK);
	assert(env.pt.cpus[0].start_req_valid == 1);

	uint64_t sctlr_writes_before = env.sctlr_writes;

	assert(gl2_pt_prepare_sleep_ex(&env.pt, 0, 0, &slot_ttbr0, &slot_tcr,
				       NULL, 0) == GL2_PT_OK);
	assert(env.sctlr_writes == sctlr_writes_before); /* C kept enabled */
	assert(slot_ttbr0 == 0 && (slot_tcr & GL2_TCR_EPD0) != 0);
	assert(gl2_fr_aux_cnt(env.frames[pfn_uroot]) == 0);
	for (uint32_t i = 0; i < 16U; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 0);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_PARKED_SLEEP);

	/* Abort suspend: returns PARKED_SLEEP -> REARMED and clears stale start_req_valid */
	assert(gl2_pt_prepare_sleep_ex(&env.pt, 0, GL2_PT_SLEEP_F_ABORT,
				       &slot_ttbr0, &slot_tcr, NULL, 0) == GL2_PT_OK);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_REARMED);
	assert(env.pt.cpus[0].start_req_valid == 0);
	assert((env.pt.armed_cpu_mask & 1U) != 0);
	assert(env.sctlr_writes == sctlr_writes_before);

	/* Aborted suspend after DISABLE_DCACHE: restores SCTLR_EL1.C == 1 */
	assert(gl2_pt_prepare_sleep(&env.pt, 0, GL2_PT_SLEEP_F_DISABLE_DCACHE) == GL2_PT_OK);
	assert((env.last_sctlr & GL2_SCTLR_C) == 0);
	assert(env.pt.cpus[0].sleep_disabled_dcache == 1);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, GL2_PT_SLEEP_F_ABORT) == GL2_PT_OK);
	assert((env.last_sctlr & GL2_SCTLR_C) != 0);
	assert(env.pt.cpus[0].sleep_disabled_dcache == 0);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_REARMED);

	/* Wake arriving BEFORE PREPARE_SLEEP completes (still REARMED with pinned roots) */
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_uroot), 9, 0,
				       &slot_ttbr0, &slot_tcr) == GL2_PT_OK);
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), (6ULL << 48),
				 vtcr_l2_16p) == GL2_PT_OK);
	/* Without a fresh SET_CPU_START, reset entry while armed returns -EBUSY */
	assert(gl2_pt_cpu_reset_enter(&env.pt, 0, host_arm_hw, &env, &out_req) == GL2_PT_ERR_BUSY);
	/* Register fresh SET_CPU_START while still armed, then hardware reset arrives early */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 0, pfn_pa(pfn_req), 0) == GL2_PT_OK);
	assert(gl2_pt_cpu_reset_enter(&env.pt, 0, host_arm_hw, &env, &out_req) == GL2_PT_OK);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_REARMED);
	assert(env.pt.cpus[0].start_req_valid == 0);
	assert(gl2_fr_aux_cnt(env.frames[pfn_uroot]) == 0);
	for (uint32_t i = 0; i < 16U; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 0);
	/* Subsequent reset without fresh SET_CPU_START refused -EBUSY */
	assert(gl2_pt_cpu_reset_enter(&env.pt, 0, host_arm_hw, &env, &out_req) == GL2_PT_ERR_BUSY);

	/* Boot CPU 0 clean sleep -> wake cycle (normal path) */
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 0, pfn_pa(pfn_req), 0) == GL2_PT_OK);
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_OK);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_PARKED_SLEEP);
	assert(gl2_pt_cpu_reset_enter(&env.pt, 0, host_arm_hw, &env, &out_req) == GL2_PT_OK);
	assert(env.pt.cpus[0].cpu_state == GL2_PT_CPU_REARMED);
	assert(env.pt.cpus[0].start_req_valid == 0);
	assert(out_req.entry_va == entry_va && out_req.context_arg == 0xBEEFULL);

	/* --- Part 2: STAGE2_TLBI with HAS_VTCR (ABI v1.10) --- */
	uint64_t op_with_vtcr = GL2_PT_S2_TLBI_VMALLS12 | GL2_PT_S2_TLBI_OP_HAS_VTCR |
				(vtcr_l2_16p << GL2_PT_S2_TLBI_VTCR_SHIFT);
	uint64_t vtcr_calls_before = env.s2_tlbi_vtcr_calls;

	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_base), (9ULL << 48),
				  op_with_vtcr, 0, 0) == GL2_PT_OK);
	assert(env.s2_tlbi_vtcr_calls == vtcr_calls_before + 1);
	assert(env.last_s2_tlbi_vtcr == vtcr_l2_16p);
	assert(env.last_s2_tlbi_op == GL2_PT_S2_TLBI_VMALLS12);
	for (uint32_t i = 0; i < 16U; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 0);

	/* HAS_VTCR with s2_root_pa == 0 refused (-EINVAL) */
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, 0, 0,
				  GL2_PT_S2_TLBI_CPU_CTX | GL2_PT_S2_TLBI_OP_HAS_VTCR |
				  (vtcr_l2_16p << GL2_PT_S2_TLBI_VTCR_SHIFT), 0, 0) ==
	       GL2_PT_ERR_INVAL);

	/* HAS_VTCR with invalid VTCR (TG0=4K) refused (-EINVAL) */
	uint64_t bad_vtcr = vtcr_l2_16p & ~GL2_VTCR_TG0_MASK;

	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_base), (9ULL << 48),
				  GL2_PT_S2_TLBI_VMALLS12 | GL2_PT_S2_TLBI_OP_HAS_VTCR |
				  (bad_vtcr << GL2_PT_S2_TLBI_VTCR_SHIFT), 0, 0) ==
	       GL2_PT_ERR_INVAL);

	/* HAS_VTCR validates all 16 concatenated pages: demoting page 15 causes refusal */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + 15U),
			     GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_base), (9ULL << 48),
				  op_with_vtcr, 0, 0) == GL2_PT_ERR_ACCES);

	env_destroy(&env);
}

static void test_insn_scanner_policy_and_approve_exec(void)
{
	size_t nrules = 0;
	const struct gl2_pt_insn_rule *rules = gl2_pt_insn_policy_rules(&nrules);
	size_t forbid_cnt = 0, report_cnt = 0;

	assert(rules != NULL && nrules == 79U);

	/* 1. Every rule passes invariant checks and matches all 32 Rt values */
	for (size_t i = 0; i < nrules; i++) {
		const struct gl2_pt_insn_rule *r = &rules[i];

		assert((r->value & ~r->mask) == 0U);
		assert((r->flags & GL2_PT_INSN_RULE_ANY) != 0U);
		assert((r->flags & ~GL2_PT_INSN_RULE_ANY) == 0U);
		assert((r->mask & GL2_PT_INSN_FAST_MASK) == GL2_PT_INSN_FAST_MASK);
		assert((r->value & GL2_PT_INSN_FAST_MASK) == GL2_PT_INSN_FAST_VALUE);

		if (r->flags & GL2_PT_INSN_RULE_FORBID)
			forbid_cnt++;
		if (r->flags & GL2_PT_INSN_RULE_REPORT)
			report_cnt++;

		for (uint32_t rt = 0; rt < 32U; rt++) {
			uint32_t insn = r->value | rt;
			const struct gl2_pt_insn_rule *m =
				gl2_pt_insn_match(insn, GL2_PT_INSN_RULE_ANY);

			assert(m == r);
		}
	}
	assert(forbid_cnt == 68U && report_cnt == 11U);

	/* 2. Exact FORBID vs REPORT split across the monitor instruction policy */
	uint32_t sprr_user = GL2_PT_ENC_MSR(3, 6, 15, 1, 5) | 1U;
	uint32_t sprr_umask0 = GL2_PT_ENC_MSR(3, 6, 15, 3, 0) | 2U;
	uint32_t vbar_el1 = GL2_PT_ENC_MSR(3, 0, 12, 0, 0) | 3U;
	uint32_t vbar_el2 = GL2_PT_ENC_MSR(3, 4, 12, 0, 0) | 4U;
	uint32_t gxf_enter = GL2_PT_ENC_MSR(3, 6, 15, 8, 1) | 5U;
	uint32_t gxf_cfg = GL2_PT_ENC_MSR(3, 6, 15, 1, 2) | 6U;
	uint32_t dc_isw = GL2_PT_ENC_SYS(0, 7, 6, 2) | 7U;
	uint32_t msrr_ttbr0 = GL2_PT_ENC_MSRR(3, 0, 2, 0, 0) | 8U;

	assert(gl2_pt_insn_match(sprr_user, GL2_PT_INSN_RULE_FORBID)->id == GL2_IR_APPLE_SPRR_USER);
	assert(gl2_pt_insn_match(sprr_umask0, GL2_PT_INSN_RULE_FORBID)->id == GL2_IR_APPLE_SPRR_UMASK0);
	assert(gl2_pt_insn_match(vbar_el1, GL2_PT_INSN_RULE_FORBID)->id == GL2_IR_VBAR_EL1);
	assert(gl2_pt_insn_match(vbar_el2, GL2_PT_INSN_RULE_FORBID)->id == GL2_IR_VBAR_EL2);
	assert(gl2_pt_insn_match(gxf_enter, GL2_PT_INSN_RULE_FORBID)->id == GL2_IR_APPLE_GXF_ENTER);
	assert(gl2_pt_insn_match(gxf_cfg, GL2_PT_INSN_RULE_FORBID)->id == GL2_IR_APPLE_GXF_CONFIG);
	assert(gl2_pt_insn_match(dc_isw, GL2_PT_INSN_RULE_FORBID)->id == GL2_IR_DC_ISW);
	assert(gl2_pt_insn_match(msrr_ttbr0, GL2_PT_INSN_RULE_FORBID)->id == GL2_IR_MSRR_TTBR0_EL1);

	/* 2b. GL-banked, alias, and lockdown Apple system registers: MSR forbidden, MRS allowed */
	static const struct {
		uint16_t id;
		uint32_t msr;
	} gl_forbid_cases[] = {
		{ GL2_IR_APPLE_SP_GL12,          GL2_PT_ENC_MSR(3, 6, 15, 10, 0) },
		{ GL2_IR_APPLE_TPIDR_GL1,        GL2_PT_ENC_MSR(3, 6, 15, 10, 1) },
		{ GL2_IR_APPLE_SPSR_GL1,         GL2_PT_ENC_MSR(3, 6, 15, 10, 3) },
		{ GL2_IR_APPLE_ASPSR_GL1,        GL2_PT_ENC_MSR(3, 6, 15, 10, 4) },
		{ GL2_IR_APPLE_ESR_GL1,          GL2_PT_ENC_MSR(3, 6, 15, 10, 5) },
		{ GL2_IR_APPLE_ELR_GL1,          GL2_PT_ENC_MSR(3, 6, 15, 10, 6) },
		{ GL2_IR_APPLE_FAR_GL1,          GL2_PT_ENC_MSR(3, 6, 15, 10, 7) },
		{ GL2_IR_APPLE_VBAR_GL12,        GL2_PT_ENC_MSR(3, 6, 15,  9, 2) },
		{ GL2_IR_APPLE_SPSR_GL12,        GL2_PT_ENC_MSR(3, 6, 15,  9, 3) },
		{ GL2_IR_APPLE_ASPSR_GL12,       GL2_PT_ENC_MSR(3, 6, 15,  9, 4) },
		{ GL2_IR_APPLE_ESR_GL12,         GL2_PT_ENC_MSR(3, 6, 15,  9, 5) },
		{ GL2_IR_APPLE_ELR_GL12,         GL2_PT_ENC_MSR(3, 6, 15,  9, 6) },
		{ GL2_IR_APPLE_FAR_GL12,         GL2_PT_ENC_MSR(3, 6, 15,  9, 7) },
		{ GL2_IR_APPLE_AFSR1_GL1,        GL2_PT_ENC_MSR(3, 6, 15,  0, 1) },
		{ GL2_IR_APPLE_AFSR1_GL12,       GL2_PT_ENC_MSR(3, 6, 15,  0, 3) },
		{ GL2_IR_APPLE_GXF_ENTER_EL12,   GL2_PT_ENC_MSR(3, 6, 15, 15, 2) },
		{ GL2_IR_APPLE_GXF_ABORT_EL12,   GL2_PT_ENC_MSR(3, 6, 15, 15, 3) },
		{ GL2_IR_APPLE_SPRR_PERM_EL12,   GL2_PT_ENC_MSR(3, 6, 15, 15, 7) },
		{ GL2_IR_APPLE_SPRR_PERM_EL02,   GL2_PT_ENC_MSR(3, 4, 15,  5, 2) },
		{ GL2_IR_APPLE_SPR_LOCKDOWN_EL2, GL2_PT_ENC_MSR(3, 4, 15,  0, 5) },
		{ GL2_IR_APPLE_SPR_LOCKDOWN_EL1, GL2_PT_ENC_MSR(3, 4, 15,  0, 6) },
		{ GL2_IR_APPLE_AHCR_EL2,         GL2_PT_ENC_MSR(3, 4, 15, 12, 1) },
		{ GL2_IR_APPLE_VMSA_LOCK_EL1,    GL2_PT_ENC_MSR(3, 4, 15,  1, 2) },
		{ GL2_IR_APPLE_VMSA_LOCK_EL12,   GL2_PT_ENC_MSR(3, 4, 15,  2, 6) },
	};

	for (size_t i = 0; i < sizeof(gl_forbid_cases) / sizeof(gl_forbid_cases[0]); i++) {
		uint32_t msr_w = gl_forbid_cases[i].msr | (uint32_t)(i & 31U);
		uint32_t mrs_w = msr_w | (1U << 21); /* L=1: MRS read form */
		const struct gl2_pt_insn_rule *m =
			gl2_pt_insn_match(msr_w, GL2_PT_INSN_RULE_FORBID);

		assert(m != NULL && m->id == gl_forbid_cases[i].id);
		assert(gl2_pt_insn_match(mrs_w, GL2_PT_INSN_RULE_ANY) == NULL);
	}

	/* Neighbouring allowed Apple system registers must still pass */
	static const uint32_t apple_allowed_msrs[] = {
		GL2_PT_ENC_MSR(3, 6, 15,  8, 3) | 1U, /* ASPSR_EL1 */
		GL2_PT_ENC_MSR(3, 6, 15, 14, 6) | 2U, /* ACTLR_EL12 */
		GL2_PT_ENC_MSR(3, 4, 15,  1, 4) | 3U, /* AMX_CTL_EL1 */
		GL2_PT_ENC_MSR(3, 6, 15,  2, 5) | 4U, /* AFPCR_EL0 */
		GL2_PT_ENC_MSR(3, 4, 15, 10, 4) | 5U, /* SIQ_CFG_EL1 */
	};

	for (size_t i = 0; i < sizeof(apple_allowed_msrs) / sizeof(apple_allowed_msrs[0]); i++)
		assert(gl2_pt_insn_match(apple_allowed_msrs[i], GL2_PT_INSN_RULE_ANY) == NULL);

	/* Hardware-blocked/locked instructions must be REPORT, not FORBID */
	static const uint32_t report_insns[] = {
		GL2_PT_ENC_MSR(3, 6, 15, 1, 0) | 0U, /* SYS_APPLE_SPRR_CONFIG */
		GL2_PT_ENC_MSR(3, 6, 15, 1, 6) | 1U, /* SYS_APPLE_SPRR_KERNEL */
		GL2_PT_ENC_MSR(3, 0,  2, 0, 0) | 2U, /* TTBR0_EL1 */
		GL2_PT_ENC_MSR(3, 0,  2, 0, 1) | 3U, /* TTBR1_EL1 */
		GL2_PT_ENC_MSR(3, 0,  2, 0, 2) | 4U, /* TCR_EL1 */
		GL2_PT_ENC_MSR(3, 0,  1, 0, 0) | 5U, /* SCTLR_EL1 */
		GL2_PT_ENC_MSR(3, 0, 10, 2, 0) | 6U, /* MAIR_EL1 */
		GL2_PT_ENC_MSR(3, 4,  2, 1, 0) | 7U, /* VTTBR_EL2 */
		GL2_PT_ENC_MSR(3, 4,  2, 1, 2) | 8U, /* VTCR_EL2 */
		GL2_PT_ENC_MSR(3, 4,  1, 1, 0) | 9U, /* HCR_EL2 */
		GL2_PT_ENC_MSR(3, 4,  1, 2, 2) | 10U,/* HCRX_EL2 */
	};

	for (size_t i = 0; i < sizeof(report_insns) / sizeof(report_insns[0]); i++) {
		assert(gl2_pt_insn_match(report_insns[i], GL2_PT_INSN_RULE_FORBID) == NULL);
		assert(gl2_pt_insn_match(report_insns[i], GL2_PT_INSN_RULE_REPORT) != NULL);
	}

	/* 3. Near-misses: genter, MRS/MRRS reads, _EL12 guest bank, DC CISW/IVAC, ALU/NOP */
	static const uint32_t allowed_insns[] = {
		0x00201420U,                                  /* genter #0 */
		0xD503201FU,                                  /* nop */
		0xD65F03C0U,                                  /* ret */
		0x91000000U,                                  /* add x0, x0, #0 */
		/* MRS reads (bit 21 = 1) of Apple SPRR/GXF and VHE sysregs */
		GL2_PT_ENC_MSR(3, 6, 15, 1, 0) | (1U << 21),
		GL2_PT_ENC_MSR(3, 6, 15, 1, 2) | (1U << 21),
		GL2_PT_ENC_MSR(3, 6, 15, 1, 5) | (1U << 21),
		GL2_PT_ENC_MSR(3, 6, 15, 1, 6) | (1U << 21),
		GL2_PT_ENC_MSR(3, 6, 15, 3, 0) | (1U << 21),
		GL2_PT_ENC_MSR(3, 6, 15, 8, 1) | (1U << 21),
		GL2_PT_ENC_MSR(3, 0, 12, 0, 0) | (1U << 21),
		GL2_PT_ENC_MSR(3, 4, 12, 0, 0) | (1U << 21),
		GL2_PT_ENC_MSRR(3, 0, 2, 0, 0) | (1U << 21),  /* MRRS TTBR0_EL1 */
		/* Adjacent CRm/op2 encodings */
		GL2_PT_ENC_MSR(3, 6, 15, 1, 1),
		GL2_PT_ENC_MSR(3, 6, 15, 1, 3),
		GL2_PT_ENC_MSR(3, 6, 15, 1, 4),
		GL2_PT_ENC_MSR(3, 6, 15, 8, 3),
		/* _EL12 guest bank aliases (op1 = 5) */
		GL2_PT_ENC_MSR(3, 5,  2, 0, 0),
		GL2_PT_ENC_MSR(3, 5,  1, 0, 0),
		GL2_PT_ENC_MSR(3, 5, 12, 0, 0),
		/* Safe DC ops (DC CISW, DC CSW, DC CIVAC, DC IVAC, DC CVAU) */
		GL2_PT_ENC_SYS(0, 7, 14, 2),                  /* DC CISW */
		GL2_PT_ENC_SYS(0, 7, 10, 2),                  /* DC CSW */
		GL2_PT_ENC_SYS(3, 7, 14, 1),                  /* DC CIVAC */
		GL2_PT_ENC_SYS(0, 7,  6, 1),                  /* DC IVAC */
		GL2_PT_ENC_SYS(3, 7, 11, 1),                  /* DC CVAU */
	};

	for (size_t i = 0; i < sizeof(allowed_insns) / sizeof(allowed_insns[0]); i++)
		assert(gl2_pt_insn_match(allowed_insns[i], GL2_PT_INSN_RULE_ANY) == NULL);

	/* 4. Unaligned straddling bytes (offsets 1..3) do not falsely trigger */
	uint8_t straddle[12];

	memset(straddle, 0, sizeof(straddle));
	for (size_t shift = 1; shift <= 3U; shift++) {
		memset(straddle, 0, sizeof(straddle));
		straddle[shift + 0] = (uint8_t)(vbar_el1 & 0xFFU);
		straddle[shift + 1] = (uint8_t)((vbar_el1 >> 8) & 0xFFU);
		straddle[shift + 2] = (uint8_t)((vbar_el1 >> 16) & 0xFFU);
		straddle[shift + 3] = (uint8_t)((vbar_el1 >> 24) & 0xFFU);
		assert(!gl2_pt_insn_scan_buf(straddle, sizeof(straddle),
					     GL2_PT_INSN_RULE_FORBID, NULL));
	}
	/* Trailing <4 bytes ignored */
	uint8_t tail_only[7];

	memset(tail_only, 0, sizeof(tail_only));
	tail_only[4] = (uint8_t)(vbar_el1 & 0xFFU);
	tail_only[5] = (uint8_t)((vbar_el1 >> 8) & 0xFFU);
	tail_only[6] = (uint8_t)((vbar_el1 >> 16) & 0xFFU);
	assert(!gl2_pt_insn_scan_buf(tail_only, sizeof(tail_only),
				     GL2_PT_INSN_RULE_FORBID, NULL));

	/* 5. 16 KiB frame boundary (offset 0 and last word offset 16380) + APPROVE_EXEC */
	struct test_env env;
	uint64_t aux = 0;

	env_init(&env);

	uint64_t feat = 0;

	assert(gl2_pt_version(&env.pt, 0, &feat) == (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_EXEC_APPROVE) != 0);

	uint64_t pfn_base = 1200;
	uint32_t *p0 = (uint32_t *)pfn_va(&env, pfn_base);
	uint32_t *p1 = (uint32_t *)pfn_va(&env, pfn_base + 1);
	uint32_t *p2 = (uint32_t *)pfn_va(&env, pfn_base + 2);

	/* Fill 3 pages with valid code + REPORT instructions + genter */
	for (uint32_t i = 0; i < GL2_PT_PAGE_SIZE / 4U; i++) {
		p0[i] = 0xD503201FU; /* nop */
		p1[i] = 0xD503201FU;
		p2[i] = 0xD503201FU;
	}
	p0[0] = 0x00201420U;                   /* genter #0 */
	p0[1] = report_insns[2];               /* msr ttbr0_el1 (REPORT only) */
	p1[4095] = report_insns[9];            /* msr hcr_el2 at last word (REPORT only) */

	/* Forbidden word at the very last 4-byte slot of page 2 (offset 16380) */
	p2[4095] = vbar_el1;
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_base), 3, 0,
				   gl2_pt_scan_exec_page, NULL, &aux) == GL2_PT_ERR_ACCES);
	assert(aux == 2ULL);
	for (uint32_t i = 0; i < 3U; i++)
		assert(gl2_fr_type(env.frames[pfn_base + i]) == GL2_PT_FRAME_ORDINARY);

	/* Forbidden word at offset 0 of page 0 (e.g. embedded literal matching DC ISW) */
	p2[4095] = 0xD503201FU;
	p0[0] = dc_isw;
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_base), 3, 0,
				   gl2_pt_scan_exec_page, NULL, &aux) == GL2_PT_ERR_ACCES);
	assert(aux == 0ULL);

	/* Clean all 3 pages -> APPROVE_EXEC promotes all 3 to KERNEL_EXEC */
	p0[0] = 0x00201420U;
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_base), 3, 0,
				   gl2_pt_scan_exec_page, NULL, &aux) == GL2_PT_OK);
	for (uint32_t i = 0; i < 3U; i++)
		assert(gl2_fr_type(env.frames[pfn_base + i]) == GL2_PT_FRAME_KERNEL_EXEC);

	/* Host scan cost measurement (1000 x 16 KiB frames) */
	struct timespec ts0, ts1;

	clock_gettime(CLOCK_MONOTONIC, &ts0);
	for (int iter = 0; iter < 1000; iter++)
		assert(gl2_pt_scan_exec_page(pfn_pa(pfn_base), p0, NULL) == GL2_PT_OK);
	clock_gettime(CLOCK_MONOTONIC, &ts1);
	double ns_per_page = ((double)(ts1.tv_sec - ts0.tv_sec) * 1e9 +
			      (double)(ts1.tv_nsec - ts0.tv_nsec)) / 1000.0;
	printf("INFO: gl2_pt_scan_exec_page host cost: %.1f ns / 16 KiB frame (4096 words)\n",
	       ns_per_page);

	env_destroy(&env);
}

static void test_adopt_kernel_text_promotion_and_rollback(void)
{
	struct test_env env;
	const uint64_t mon_va = 0xFFFF000000000000ULL; /* L0[0], L1[0], L2[0], L3[0..20] */
	const uint64_t text_va0 = 0xFFFF000000080000ULL; /* L3[32] */
	const uint64_t text_va1 = 0xFFFF000000084000ULL; /* L3[33] */
	const uint64_t text_va2 = 0xFFFF000000088000ULL; /* L3[34] (alias of text0) */
	const uint64_t blk_va = 0xFFFF000002000000ULL; /* L2[1]: 32 MiB exec block */
	const uint32_t insn_nop = 0xD503201FU;
	const uint32_t insn_vbar_el1 = GL2_PT_ENC_MSR(3, 0, 12, 0, 0);
	const uint32_t insn_dc_isw = GL2_PT_ENC_SYS(0, 7, 6, 2);

	/* 1. Successful ADOPT promoting L3 (G:--/N:RX & G:RX/N:RX) + double-map + 32 MiB L2 block */
	env_init_pre_activate(&env);
	gl2_pt_register_cpu(&env.pt, 0);
	assert(gl2_pt_set_layout_ex(&env.pt, 0, TEST_SPRR_EL1, mon_va) == GL2_PT_OK);

	uint64_t pfn_l0 = 40, pfn_l1 = 41, pfn_l2 = 42, pfn_l3 = 43;
	uint64_t pfn_t0 = 60, pfn_t1 = 61, pfn_rw = 62;
	uint64_t pfn_blk = 2048; /* 32 MiB aligned (2048..4095) */

	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	pfn_va(&env, pfn_l2)[1] = mk_l2_blk_pte(pfn_pa(pfn_blk), PTE_SLOT10_KRX);
	map_valid_monitor_window(&env, pfn_l3, 0);

	/* Populate clean text pages and 32 MiB block */
	for (uint32_t i = 0; i < GL2_PT_PAGE_SIZE / 4U; i++) {
		((uint32_t *)pfn_va(&env, pfn_t0))[i] = insn_nop;
		((uint32_t *)pfn_va(&env, pfn_t1))[i] = insn_nop;
	}
	/* L3[32]=t0 (G:--,N:RX), L3[33]=t1 (G:RX,N:RX), L3[34]=t0 alias (x_map_cnt=2), L3[35]=rw */
	pfn_va(&env, pfn_l3)[32] = mk_l3_pte(pfn_pa(pfn_t0), PTE_SLOT10_KRX);
	pfn_va(&env, pfn_l3)[33] = mk_l3_pte(pfn_pa(pfn_t1), PTE_SLOT2_KRX_GLRX);
	pfn_va(&env, pfn_l3)[34] = mk_l3_pte(pfn_pa(pfn_t0), PTE_SLOT10_KRX);
	pfn_va(&env, pfn_l3)[35] = mk_l3_pte(pfn_pa(pfn_rw), PTE_SLOT3_KRW);
	/* RO non-exec linear alias of t1 must also be accepted without bumping x_map_cnt */
	pfn_va(&env, pfn_l3)[36] = mk_l3_pte(pfn_pa(pfn_t1), PTE_SLOT11_KRO);

	uint64_t adopt_flags = GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
			       GL2_PT_ADOPT_ALLOW_MONITOR_GL;

	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_OK);
	assert(gl2_fr_type(env.frames[pfn_t0]) == GL2_PT_FRAME_KERNEL_EXEC);
	assert(gl2_fr_ref_cnt(env.frames[pfn_t0]) == 2U);
	assert(gl2_fr_type(env.frames[pfn_t1]) == GL2_PT_FRAME_KERNEL_EXEC);
	assert(gl2_fr_ref_cnt(env.frames[pfn_t1]) == 1U);
	assert(gl2_fr_type(env.frames[pfn_rw]) == GL2_PT_FRAME_ORDINARY);
	assert(gl2_fr_ref_cnt(env.frames[pfn_rw]) == 1U);
	assert(gl2_fr_type(env.frames[pfn_blk]) == GL2_PT_FRAME_KERNEL_EXEC);
	assert(gl2_fr_ref_cnt(env.frames[pfn_blk]) == 1U);
	assert(gl2_fr_type(env.frames[pfn_blk + 2047]) == GL2_PT_FRAME_KERNEL_EXEC);
	assert(gl2_fr_ref_cnt(env.frames[pfn_blk + 2047]) == 1U);

	/* SET_PANIC_ENTRY accepts adopted text (both L3 slots and L2 block) and rejects RW */
	assert(gl2_pt_set_panic_entry(&env.pt, 0, text_va0, 0x11ULL) == GL2_PT_OK);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, text_va1, 0x22ULL) == GL2_PT_OK);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, text_va2, 0x33ULL) == GL2_PT_OK);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, blk_va + 0x10000ULL, 0x44ULL) == GL2_PT_OK);
	assert(gl2_pt_set_panic_entry(&env.pt, 0, 0xFFFF00000008C000ULL, 0) == GL2_PT_ERR_ACCES);
	env_destroy(&env);

	/* 2. ADOPT rollback: writable alias BEFORE exec leaf -> -EACCES, all frames ORDINARY */
	env_init_pre_activate(&env);
	gl2_pt_register_cpu(&env.pt, 0);
	assert(gl2_pt_set_layout_ex(&env.pt, 0, TEST_SPRR_EL1, mon_va) == GL2_PT_OK);
	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	map_valid_monitor_window(&env, pfn_l3, 0);
	pfn_va(&env, pfn_l3)[32] = mk_l3_pte(pfn_pa(pfn_t0), PTE_SLOT10_KRX);
	pfn_va(&env, pfn_l3)[33] = mk_l3_pte(pfn_pa(pfn_t1), PTE_SLOT3_KRW);
	pfn_va(&env, pfn_l3)[34] = mk_l3_pte(pfn_pa(pfn_t1), PTE_SLOT10_KRX); /* W^X conflict */
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_ACCES);
	assert(env.pt.active == 0U);
	assert(env.frames[pfn_t0] == 0ULL && env.frames[pfn_t1] == 0ULL);
	assert(env.frames[pfn_l0] == 0ULL && env.frames[pfn_l3] == 0ULL);
	env_destroy(&env);

	/* 3. ADOPT rollback: writable alias AFTER exec leaf -> -EACCES, promoted frame reverted */
	env_init_pre_activate(&env);
	gl2_pt_register_cpu(&env.pt, 0);
	assert(gl2_pt_set_layout_ex(&env.pt, 0, TEST_SPRR_EL1, mon_va) == GL2_PT_OK);
	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	map_valid_monitor_window(&env, pfn_l3, 0);
	pfn_va(&env, pfn_l3)[32] = mk_l3_pte(pfn_pa(pfn_t0), PTE_SLOT10_KRX);
	pfn_va(&env, pfn_l3)[33] = mk_l3_pte(pfn_pa(pfn_t0), PTE_SLOT10_KRX); /* x_map_cnt=2 */
	pfn_va(&env, pfn_l3)[34] = mk_l3_pte(pfn_pa(pfn_t0), PTE_SLOT3_KRW);  /* conflict after */
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_ACCES);
	assert(env.pt.active == 0U);
	assert(env.frames[pfn_t0] == 0ULL);
	assert(env.frames[pfn_l0] == 0ULL && env.frames[pfn_l3] == 0ULL);
	env_destroy(&env);

	/* 4. ADOPT rollback: forbidden instruction in text frame & mid-block L2 failure */
	env_init_pre_activate(&env);
	gl2_pt_register_cpu(&env.pt, 0);
	assert(gl2_pt_set_layout_ex(&env.pt, 0, TEST_SPRR_EL1, mon_va) == GL2_PT_OK);
	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	pfn_va(&env, pfn_l2)[1] = mk_l2_blk_pte(pfn_pa(pfn_blk), PTE_SLOT10_KRX);
	map_valid_monitor_window(&env, pfn_l3, 0);
	pfn_va(&env, pfn_l3)[32] = mk_l3_pte(pfn_pa(pfn_t0), PTE_SLOT10_KRX);
	((uint32_t *)pfn_va(&env, pfn_blk + 17))[42] = insn_dc_isw; /* fail inside L2 block */
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_ACCES);
	assert(env.pt.active == 0U);
	assert(env.frames[pfn_t0] == 0ULL);
	for (uint64_t i = 0; i < 32ULL; i++)
		assert(env.frames[pfn_blk + i] == 0ULL);

	/* GL2-only executable slot (G:RX, N:--) on ORDINARY RAM still refused */
	pfn_va(&env, pfn_l2)[1] = 0ULL;
	pfn_va(&env, pfn_l3)[33] = mk_l3_pte(pfn_pa(pfn_t1), PTE_SLOT0_GL_RX);
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_ACCES);
	assert(env.frames[pfn_t0] == 0ULL && env.frames[pfn_t1] == 0ULL);

	/* Forbidden instruction in L3 text page -> -EACCES + clean rollback */
	pfn_va(&env, pfn_l3)[33] = mk_l3_pte(pfn_pa(pfn_t1), PTE_SLOT10_KRX);
	((uint32_t *)pfn_va(&env, pfn_t1))[4095] = insn_vbar_el1;
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_ACCES);
	assert(env.frames[pfn_t0] == 0ULL && env.frames[pfn_t1] == 0ULL);

	/* Mid-ADOPT abort cleanup rolls back promoted KERNEL_EXEC frames */
	((uint32_t *)pfn_va(&env, pfn_t1))[4095] = insn_nop;
	env.frames[pfn_l0] = gl2_fr_make(GL2_PT_FRAME_PT, 0, GL2_PT_ROOT_KERNEL, true, 0, 0, 0) |
			     GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK;
	env.frames[pfn_l1] = gl2_fr_make(GL2_PT_FRAME_PT, 1, GL2_PT_ROOT_KERNEL, false, 1, 0, 0) |
			     GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK;
	env.frames[pfn_l2] = gl2_fr_make(GL2_PT_FRAME_PT, 2, GL2_PT_ROOT_KERNEL, false, 1, 0, 0) |
			     GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK;
	env.frames[pfn_l3] = gl2_fr_make(GL2_PT_FRAME_PT, 3, GL2_PT_ROOT_KERNEL, false, 1, 0, 0) |
			     GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK;
	env.frames[pfn_t0] = gl2_fr_make(GL2_PT_FRAME_KERNEL_EXEC, 0, 0, false, 1, 0, 0);
	env.pt.cpus[0].adopt_root_pa = pfn_pa(pfn_l0);
	env.pt.cpus[0].adopt_root_level = 0;
	env.pt.cpus[0].adopt_typed_count = 4;
	env.pt.cpus[0].adopt_leaves_done = 30; /* 29 monitor window leaves + L3[32] (t0) */
	env.pt.cpus[0].adopt_in_progress = 1;
	gl2_pt_abort_cleanup(&env.pt, 0);
	assert(env.frames[pfn_t0] == 0ULL);
	assert(env.frames[pfn_l0] == 0ULL && env.frames[pfn_l3] == 0ULL);
	env_destroy(&env);
}

static void test_patch_exec_and_exec_reclamation_lifecycle(void)
{
	struct test_env env;
	const uint64_t mon_va = 0xFFFF000000000000ULL;      /* L2[0] -> pfn_l3 (frozen) */
	const uint64_t init_va = 0xFFFF000002000000ULL;     /* L2[1] -> pfn_l3_kern[0]: .init.text */
	const uint64_t text_va = 0xFFFF000002004000ULL;     /* L2[1] -> pfn_l3_kern[1]: .text */
	const uint64_t rw_va = 0xFFFF000002008000ULL;       /* L2[1] -> pfn_l3_kern[2]: ORDINARY RW */
	const uint64_t ro_va = 0xFFFF00000200C000ULL;       /* L2[1] -> pfn_l3_kern[3]: ORDINARY RO */
	const uint64_t mod_va = 0xFFFF000002010000ULL;      /* L2[1] -> pfn_l3_kern[4]: dynamic module/BPF */
	const uint64_t unmapped_va = 0xFFFF000002014000ULL; /* L2[1] -> pfn_l3_kern[5]: unmapped */
	const uint32_t insn_nop = 0xD503201FU;
	const uint32_t insn_ret = 0xD65F03C0U;
	const uint32_t insn_brk = 0xD4200000U;
	const uint32_t insn_vbar_el1 = GL2_PT_ENC_MSR(3, 0, 12, 0, 0);
	const uint32_t insn_dc_isw = GL2_PT_ENC_SYS(0, 7, 6, 2);
	uint64_t feat = 0, cap = 0, fail_idx = 99;

	/* 1. REGS mode refuses PATCH_EXEC (-EOPNOTSUPP) and clears FEAT_PATCH_EXEC */
	env_init_pre_activate(&env);
	env.pt.mode = GL2_PT_MODE_REGS;
	assert(gl2_pt_version(&env.pt, 0, &feat) == (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_PATCH_EXEC) == 0);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_PATCH_WORDS, &cap) == GL2_PT_OK);
	assert(cap == GL2_PT_MAX_PATCH_WORDS);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, insn_nop, 1, 0, &fail_idx) ==
	       GL2_PT_ERR_OPNOTSUPP);
	env_destroy(&env);

	/* 2. FULL mode: FEAT_PATCH_EXEC advertised, -EIO before ADOPT */
	env_init_pre_activate(&env);
	gl2_pt_register_cpu(&env.pt, 0);
	assert(gl2_pt_version(&env.pt, 0, &feat) == (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_PATCH_EXEC) != 0);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_PATCH_WORDS, &cap) == GL2_PT_OK);
	assert(cap == 64ULL);
	assert(gl2_pt_set_layout_ex(&env.pt, 0, TEST_SPRR_EL1, mon_va) == GL2_PT_OK);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, insn_nop, 1, 0, &fail_idx) ==
	       GL2_PT_ERR_IO);

	uint64_t pfn_l0 = 40, pfn_l1 = 41, pfn_l2 = 42, pfn_l3 = 43, pfn_l3_kern = 44;
	uint64_t pfn_init = 70, pfn_text = 71, pfn_rw = 72, pfn_ro = 73;
	uint64_t pfn_mod = 74, pfn_buf = 75;

	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	pfn_va(&env, pfn_l2)[1] = mk_table_pte(pfn_pa(pfn_l3_kern));
	map_valid_monitor_window(&env, pfn_l3, 0);
	for (uint32_t i = 0; i < GL2_PT_PAGE_SIZE / 4U; i++) {
		((uint32_t *)pfn_va(&env, pfn_init))[i] = insn_nop;
		((uint32_t *)pfn_va(&env, pfn_text))[i] = insn_nop;
	}
	pfn_va(&env, pfn_l3_kern)[0] = mk_l3_pte(pfn_pa(pfn_init), PTE_SLOT10_KRX);
	pfn_va(&env, pfn_l3_kern)[1] = mk_l3_pte(pfn_pa(pfn_text), PTE_SLOT10_KRX);
	pfn_va(&env, pfn_l3_kern)[2] = mk_l3_pte(pfn_pa(pfn_rw), PTE_SLOT3_KRW);
	pfn_va(&env, pfn_l3_kern)[3] = mk_l3_pte(pfn_pa(pfn_ro), PTE_SLOT11_KRO);

	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL, mon_va) == GL2_PT_OK);

	/* 3. Single-word inline PATCH_EXEC + D/I-cache sync */
	uint32_t *text_words = (uint32_t *)pfn_va(&env, pfn_text);

	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 16, insn_ret, 1, 0, &fail_idx) ==
	       GL2_PT_OK);
	assert(fail_idx == 0ULL);
	assert(text_words[4] == insn_ret);
	assert(env.sync_icache_calls == 1ULL);
	assert(env.last_sync_icache_addr == &text_words[4]);
	assert(env.last_sync_icache_len == 4U);

	/* 4. GL2_PT_PATCH_F_RANGE (all-or-nothing + full 64-word max) */
	uint32_t *buf_words = (uint32_t *)pfn_va(&env, pfn_buf);

	for (uint32_t i = 0; i < GL2_PT_MAX_PATCH_WORDS; i++)
		buf_words[i] = (i & 1U) ? insn_ret : insn_brk;
	buf_words[19] = insn_vbar_el1;
	/* Scanner rejects word 19 -> -EACCES, fail_idx=19, target completely unchanged */
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 64, pfn_pa(pfn_buf),
				 GL2_PT_MAX_PATCH_WORDS, GL2_PT_PATCH_F_RANGE, &fail_idx) ==
	       GL2_PT_ERR_ACCES);
	assert(fail_idx == 19ULL);
	for (uint32_t i = 0; i < GL2_PT_MAX_PATCH_WORDS; i++)
		assert(text_words[16 + i] == insn_nop);
	assert(env.sync_icache_calls == 1ULL);

	/* Clean word 19 -> full 64-word range succeeds */
	buf_words[19] = insn_nop;
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 64, pfn_pa(pfn_buf),
				 GL2_PT_MAX_PATCH_WORDS, GL2_PT_PATCH_F_RANGE, &fail_idx) ==
	       GL2_PT_OK);
	assert(fail_idx == 0ULL);
	for (uint32_t i = 0; i < GL2_PT_MAX_PATCH_WORDS; i++)
		assert(text_words[16 + i] == buf_words[i]);
	assert(env.sync_icache_calls == 2ULL);
	assert(env.last_sync_icache_len == GL2_PT_MAX_PATCH_WORDS * 4U);

	/* 5. GL2_PT_PATCH_F_FILL */
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 512, insn_dc_isw, 8,
				 GL2_PT_PATCH_F_FILL, &fail_idx) == GL2_PT_ERR_ACCES);
	assert(fail_idx == 0ULL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 512, insn_brk, 8,
				 GL2_PT_PATCH_F_FILL, &fail_idx) == GL2_PT_OK);
	for (uint32_t i = 0; i < 8U; i++)
		assert(text_words[128 + i] == insn_brk);
	assert(env.sync_icache_calls == 3ULL);
	assert(env.last_sync_icache_len == 32U);

	/* 6. GL2_PT_PATCH_F_LITERAL64 (valid canonical ptr + forbidden low/high 32-bit halves) */
	uint64_t lit_ok = 0xFFFF800012345678ULL;
	uint64_t lit_bad_lo = (0xFFFF8000ULL << 32) | (uint64_t)insn_vbar_el1;
	uint64_t lit_bad_hi = ((uint64_t)insn_dc_isw << 32) | 0x12345678ULL;

	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 1024, lit_bad_lo, 2,
				 GL2_PT_PATCH_F_LITERAL64, &fail_idx) == GL2_PT_ERR_ACCES);
	assert(fail_idx == 0ULL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 1024, lit_bad_hi, 2,
				 GL2_PT_PATCH_F_LITERAL64, &fail_idx) == GL2_PT_ERR_ACCES);
	assert(fail_idx == 1ULL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 1024, lit_ok, 2,
				 GL2_PT_PATCH_F_LITERAL64, &fail_idx) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_text)[1024 / 8] == lit_ok);
	assert(env.sync_icache_calls == 4ULL);
	assert(env.last_sync_icache_len == 8U);

	/* 7. Distinguishable refusal codes (-EINVAL, -EFAULT, -EPERM, -EACCES) */
	/* -EINVAL: bad counts, conflicting/unknown flags, alignment, lower-half VA, cross-page */
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, insn_nop, 0, 0, NULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, insn_nop, 2, 0, NULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, (1ULL << 32) | insn_nop, 1, 0, NULL) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 2, insn_nop, 1, 0, NULL) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, 0x0000100000000000ULL, insn_nop, 1, 0, NULL) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, pfn_pa(pfn_buf), 65,
				 GL2_PT_PATCH_F_RANGE, NULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, pfn_pa(pfn_buf) + 2, 1,
				 GL2_PT_PATCH_F_RANGE, NULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, insn_nop, 4,
				 GL2_PT_PATCH_F_RANGE | GL2_PT_PATCH_F_FILL, NULL) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, insn_nop, 1, (1ULL << 7), NULL) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + 4, lit_ok, 2,
				 GL2_PT_PATCH_F_LITERAL64, NULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, lit_ok, 1,
				 GL2_PT_PATCH_F_LITERAL64, NULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va + GL2_PT_PAGE_SIZE - 4, insn_nop, 2,
				 GL2_PT_PATCH_F_FILL, NULL) == GL2_PT_ERR_INVAL);

	/* -EFAULT: unmapped target VA or out-of-RAM RANGE buf_pa */
	assert(gl2_pt_patch_exec(&env.pt, 0, unmapped_va, insn_nop, 1, 0, NULL) ==
	       GL2_PT_ERR_FAULT);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, TEST_RAM_BASE + TEST_RAM_SIZE, 1,
				 GL2_PT_PATCH_F_RANGE, NULL) == GL2_PT_ERR_FAULT);

	/* -EPERM: non-exec target (ORDINARY RW/RO, MONITOR CODE) or MONITOR buf_pa */
	assert(gl2_pt_patch_exec(&env.pt, 0, rw_va, insn_nop, 1, 0, NULL) == GL2_PT_ERR_PERM);
	assert(gl2_pt_patch_exec(&env.pt, 0, ro_va, insn_nop, 1, 0, NULL) == GL2_PT_ERR_PERM);
	assert(gl2_pt_patch_exec(&env.pt, 0, mon_va, insn_nop, 1, 0, NULL) == GL2_PT_ERR_PERM);
	assert(gl2_pt_patch_exec(&env.pt, 0, text_va, pfn_pa(4), 1,
				 GL2_PT_PATCH_F_RANGE, NULL) == GL2_PT_ERR_PERM);

	/* 8. Reverse transition KERNEL_EXEC -> ORDINARY: free_initmem() on adopted .init.text */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_init), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3_kern), 0, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_init]) == 0U);
	assert(gl2_pt_patch_exec(&env.pt, 0, init_va, insn_nop, 1, 0, NULL) == GL2_PT_ERR_FAULT);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_init), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);
	assert(gl2_fr_type(env.frames[pfn_init]) == GL2_PT_FRAME_ORDINARY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3_kern), 0,
				  mk_l3_pte(pfn_pa(pfn_init), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_init]) == 1U);
	assert(gl2_pt_patch_exec(&env.pt, 0, init_va, insn_nop, 1, 0, NULL) == GL2_PT_ERR_PERM);

	/* 9. Dynamic module / BPF lifecycle: APPROVE_EXEC -> map RX -> PATCH_EXEC -> unmap -> RETYPE -> RW */
	for (uint32_t i = 0; i < GL2_PT_PAGE_SIZE / 4U; i++)
		((uint32_t *)pfn_va(&env, pfn_mod))[i] = insn_nop;
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_mod), 1, 0,
				   gl2_pt_scan_exec_page, NULL, NULL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3_kern), 4,
				  mk_l3_pte(pfn_pa(pfn_mod), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	assert(gl2_pt_patch_exec(&env.pt, 0, mod_va, insn_ret, 1, 0, NULL) == GL2_PT_OK);
	assert(((uint32_t *)pfn_va(&env, pfn_mod))[0] == insn_ret);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_mod), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3_kern), 4, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_mod), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3_kern), 4,
				  mk_l3_pte(pfn_pa(pfn_mod), PTE_SLOT3_KRW), 3) == GL2_PT_OK);

	env_destroy(&env);
}

static void test_mon_tcr_preserves_a1_and_deferred_ttbr1_switch(void)
{
	struct test_env env;

	env_init(&env);
	gl2_pt_register_cpu(&env.pt, 0);

	/* 1. mon_tcr_clr must NOT clear A1 so stock Linux (A1=1) takes zero TLBI */
	assert((env.pt.mon_tcr_clr & GL2_TCR_A1) == 0ULL);

	const uint64_t linux_tcr_a1_user =
		16ULL | GL2_TCR_TG0_16K | (1ULL << 8) | (1ULL << 10) | (3ULL << 12) |
		(16ULL << GL2_TCR_T1SZ_SHIFT) | GL2_TCR_TG1_16K | GL2_TCR_A1 |
		(5ULL << 32) | (1ULL << 36);
	const uint64_t linux_tcr_a1_kthread = linux_tcr_a1_user | GL2_TCR_EPD0;
	const uint64_t linux_tcr_a1_4k = (linux_tcr_a1_user & ~GL2_TCR_TG0_MASK) | GL2_TCR_TG0_4K;

	uint64_t mon_u = (linux_tcr_a1_user & ~env.pt.mon_tcr_clr) | env.pt.mon_tcr_set;
	uint64_t mon_k = (linux_tcr_a1_kthread & ~env.pt.mon_tcr_clr) | env.pt.mon_tcr_set;
	uint64_t mon_4k = (linux_tcr_a1_4k & ~env.pt.mon_tcr_clr) | env.pt.mon_tcr_set;

	assert((mon_u & GL2_TCR_A1) == GL2_TCR_A1);
	assert(((mon_u ^ linux_tcr_a1_user) & ~GL2_TCR_EPD0) == 0ULL);
	assert(mon_u == linux_tcr_a1_user);
	assert(((mon_k ^ linux_tcr_a1_kthread) & ~GL2_TCR_EPD0) == 0ULL);
	assert(((mon_4k ^ linux_tcr_a1_4k) & ~GL2_TCR_EPD0) == GL2_TCR_TG0_16K);

	/* 2. A1=1 SWITCH_USER_ROOT updates deferred caller_ttbr1_slot without live TTBR1 write */
	uint64_t pfn_k0 = 90, pfn_u0 = 91, pfn_u1 = 92, pfn_4k = 93;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_k0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u1), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_4k), GL2_PT_FRAME_USER_4K_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);

	env.pt.kernel_root_pa = pfn_pa(pfn_k0);
	setup_test_vbars(&env, pfn_k0, false);
	env.pt.asid_in_ttbr1 = 1U;

	struct gl2_pt_arm_regs host_regs = make_valid_host_regs(pfn_pa(pfn_k0), true);

	host_regs.tcr_el1 = linux_tcr_a1_kthread;
	host_regs.ttbr1_el1 = (7ULL << 48) | pfn_pa(pfn_k0);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &host_regs, host_arm_hw, &env) == GL2_PT_OK);

	uint64_t slot_ttbr0 = pfn_pa(pfn_u0);
	uint64_t slot_tcr = linux_tcr_a1_user;
	uint64_t slot_ttbr1 = (7ULL << 48) | pfn_pa(pfn_k0);
	uint64_t loc_before = env.tlbi_local_count;

	/* Same-granule switch under A1=1: updates deferred slot_ttbr1 + slot_ttbr0, zero TLBI */
	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_u1), 42ULL, 0ULL, 0ULL,
					   &slot_ttbr0, &slot_tcr, &slot_ttbr1) == GL2_PT_OK);
	assert(slot_ttbr0 == pfn_pa(pfn_u1));
	assert(slot_ttbr1 == ((42ULL << 48) | pfn_pa(pfn_k0)));
	assert(env.ttbr1_writes == 0ULL);
	assert(env.tlbi_local_count == loc_before);

	/* Reserved mon_asid still rejected under A1=1 without mutating slots */
	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_u0), TEST_MON_ASID, 0ULL, 0ULL,
					   &slot_ttbr0, &slot_tcr, &slot_ttbr1) ==
	       GL2_PT_ERR_ACCES);
	assert(slot_ttbr1 == ((42ULL << 48) | pfn_pa(pfn_k0)));

	/* EPD0-only toggle under A1=1: updates slot_tcr, ZERO local TLBI */
	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_u0),
					   43ULL | GL2_PT_SWITCH_F_TCR_MASK,
					   0ULL, GL2_TCR_EPD0,
					   &slot_ttbr0, &slot_tcr, &slot_ttbr1) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_EPD0) == GL2_TCR_EPD0);
	assert(slot_ttbr1 == ((43ULL << 48) | pfn_pa(pfn_k0)));
	assert(env.tlbi_local_count == loc_before);

	/* 16K -> 4K granule switch DOES trigger local TLBI */
	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_4k),
					   44ULL | GL2_PT_SWITCH_F_TCR_MASK,
					   GL2_TCR_TG0_MASK | GL2_TCR_EPD0, GL2_TCR_TG0_4K,
					   &slot_ttbr0, &slot_tcr, &slot_ttbr1) == GL2_PT_OK);
	assert((slot_tcr & GL2_TCR_TG0_MASK) == GL2_TCR_TG0_4K);
	assert(slot_ttbr1 == ((44ULL << 48) | pfn_pa(pfn_k0)));
	assert(env.tlbi_local_count == loc_before + 1ULL);

	env_destroy(&env);
}

static void test_adopt_refusal_diag_and_zero_partial_state(void)
{
	struct test_env env;
	struct gl2_pt_diag_view diag;
	const uint64_t mon_va = 0xFFFF000000000000ULL;
	const uint64_t text_va0 = 0xFFFF000000080000ULL; /* L3[32] */
	const uint64_t text_va1 = 0xFFFF000000084000ULL; /* L3[33] */
	const uint64_t text_va2 = 0xFFFF000000088000ULL; /* L3[34] */
	const uint64_t blk_va = 0xFFFF000002000000ULL;   /* L2[1]: 32 MiB block */
	const uint32_t insn_nop = 0xD503201FU;
	const uint32_t insn_vbar_el1 = GL2_PT_ENC_MSR(3, 0, 12, 0, 0);
	const uint32_t insn_dc_isw = GL2_PT_ENC_SYS(0, 7, 6, 2);
	const uint64_t adopt_flags = GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
				     GL2_PT_ADOPT_ALLOW_MONITOR_GL;
	uint64_t pfn_l0 = 40, pfn_l1 = 41, pfn_l2 = 42, pfn_l3 = 43;
	uint64_t pfn_t0 = 60, pfn_t1 = 61;
	uint64_t pfn_blk = 2048;

	env_init_pre_activate(&env);
	gl2_pt_diag_init(&diag, GL2_PT_MODE_FULL);
	gl2_pt_register_cpu(&env.pt, 0);
	assert(gl2_pt_set_layout_ex(&env.pt, 0, TEST_SPRR_EL1, mon_va) == GL2_PT_OK);

	uint64_t feat = 0;

	assert(gl2_pt_version(&env.pt, 0, &feat) == 0x00010013LL);
	assert((feat & GL2_PT_FEAT_ADOPT_DIAG) != 0ULL);

	/* Snapshot entire frame table before any ADOPT attempts */
	size_t ft_bytes = (size_t)(env.pt.boot.frame_count * sizeof(uint64_t));
	uint64_t *ft_snap = malloc(ft_bytes);

	assert(ft_snap != NULL);
	memcpy(ft_snap, env.frames, ft_bytes);

	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	map_valid_monitor_window(&env, pfn_l3, 0);

	for (uint32_t i = 0; i < GL2_PT_PAGE_SIZE / 4U; i++) {
		((uint32_t *)pfn_va(&env, pfn_t0))[i] = insn_nop;
		((uint32_t *)pfn_va(&env, pfn_t1))[i] = insn_nop;
	}

	/* 1. L3 FORBID instruction refusal -> exact insn PA/VA/rule/word + zero partial state */
	pfn_va(&env, pfn_l3)[32] = mk_l3_pte(pfn_pa(pfn_t0), PTE_SLOT10_KRX);
	pfn_va(&env, pfn_l3)[33] = mk_l3_pte(pfn_pa(pfn_t1), PTE_SLOT10_KRX);
	((uint32_t *)pfn_va(&env, pfn_t1))[37] = insn_vbar_el1; /* byte offset 0x94 */

	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_ACCES);
	gl2_pt_diag_sync_adopt(&env.pt, &diag);

	/* Zero partial state */
	assert(memcmp(env.frames, ft_snap, ft_bytes) == 0);
	assert(env.pt.active == 0U && env.pt.kernel_root_pa == 0ULL);
	assert(env.pt.frozen_path_count == 0U);
	assert(env.pt.cpus[0].adopt_in_progress == 0U && env.pt.cpus[0].adopt_root_pa == 0ULL &&
	       env.pt.cpus[0].adopt_typed_count == 0ULL && env.pt.cpus[0].adopt_leaves_done == 0ULL);

	/* Verify RO_VIEW adopt_fail */
	assert(diag.adopt_fail.seq == 1ULL);
	assert(diag.adopt_fail.err == GL2_PT_ERR_ACCES);
	assert(diag.adopt_fail.fail_pa == pfn_pa(pfn_t1) + 37ULL * 4ULL);
	assert(diag.adopt_fail.fail_va == text_va1 + 37ULL * 4ULL);
	assert(diag.adopt_fail.pte == pfn_va(&env, pfn_l3)[33]);
	assert(diag.adopt_fail.rule_id == GL2_IR_VBAR_EL1);
	assert(diag.adopt_fail.insn == insn_vbar_el1);
	assert(diag.adopt_fail.reason == GL2_PT_ADOPT_REASON_FORBID_INSN);
	assert(diag.adopt_fail.level == 3U);

	/* Verify GET_LAST_ERR fields 6..10 match RO_VIEW */
	uint64_t val = 0;

	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				   GL2_PT_ERR_INFO_ADOPT_PA, 0, &val) == GL2_PT_OK &&
	       val == pfn_pa(pfn_t1) + 37ULL * 4ULL);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				   GL2_PT_ERR_INFO_ADOPT_VA, 0, &val) == GL2_PT_OK &&
	       val == text_va1 + 37ULL * 4ULL);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				   GL2_PT_ERR_INFO_ADOPT_RULE, 0, &val) == GL2_PT_OK &&
	       (val & 0xFFFFULL) == GL2_IR_VBAR_EL1 &&
	       ((val >> 16) & 0xFFULL) == GL2_PT_ADOPT_REASON_FORBID_INSN &&
	       ((val >> 24) & 0xFFULL) == 3ULL &&
	       (val >> 32) == 1ULL);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				   GL2_PT_ERR_INFO_ADOPT_INSN, 0, &val) == GL2_PT_OK &&
	       val == insn_vbar_el1);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				   GL2_PT_ERR_INFO_ADOPT_PTE, 0, &val) == GL2_PT_OK &&
	       val == pfn_va(&env, pfn_l3)[33]);
	assert(gl2_pt_get_last_err(&env.pt, &diag, 0, GL2_PT_CPU_SELF,
				   GL2_PT_ERR_INFO_ADOPT_PA, GL2_PT_ERR_F_CLEAR, &val) ==
	       GL2_PT_ERR_INVAL);

	/* 2. 32 MiB L2 block FORBID hit inside sub-frame 17, word 42 -> exact PA/VA + full rollback */
	((uint32_t *)pfn_va(&env, pfn_t1))[37] = insn_nop;
	pfn_va(&env, pfn_l2)[1] = mk_l2_blk_pte(pfn_pa(pfn_blk), PTE_SLOT10_KRX);
	((uint32_t *)pfn_va(&env, pfn_blk + 17))[42] = insn_dc_isw;

	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_ACCES);
	gl2_pt_diag_sync_adopt(&env.pt, &diag);
	assert(memcmp(env.frames, ft_snap, ft_bytes) == 0);
	assert(env.pt.active == 0U && env.pt.frozen_path_count == 0U);
	assert(diag.adopt_fail.seq == 2ULL);
	assert(diag.adopt_fail.fail_pa == pfn_pa(pfn_blk + 17) + 42ULL * 4ULL);
	assert(diag.adopt_fail.fail_va == blk_va + (17ULL << GL2_PT_PAGE_SHIFT) + 42ULL * 4ULL);
	assert(diag.adopt_fail.rule_id == GL2_IR_DC_ISW);
	assert(diag.adopt_fail.insn == insn_dc_isw);
	assert(diag.adopt_fail.reason == GL2_PT_ADOPT_REASON_FORBID_INSN);
	assert(diag.adopt_fail.level == 2U);
	assert(diag.adopt_fail.pte == pfn_va(&env, pfn_l2)[1]);

	/* 3. Non-scanner refusal: W^X alias conflict (writable alias after exec) */
	((uint32_t *)pfn_va(&env, pfn_blk + 17))[42] = insn_nop;
	pfn_va(&env, pfn_l2)[1] = 0ULL;
	pfn_va(&env, pfn_l3)[34] = mk_l3_pte(pfn_pa(pfn_t0), PTE_SLOT3_KRW);
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_ACCES);
	gl2_pt_diag_sync_adopt(&env.pt, &diag);
	assert(memcmp(env.frames, ft_snap, ft_bytes) == 0);
	assert(diag.adopt_fail.seq == 3ULL);
	assert(diag.adopt_fail.fail_pa == pfn_pa(pfn_t0));
	assert(diag.adopt_fail.fail_va == text_va2);
	assert(diag.adopt_fail.rule_id == 0U && diag.adopt_fail.insn == 0U);
	assert(diag.adopt_fail.reason == GL2_PT_ADOPT_REASON_LEAF_FRAME);
	assert(diag.adopt_fail.level == 3U);

	/* 4. Non-scanner refusal: bad monitor window (PXNTable bit 59 on monitor path) */
	pfn_va(&env, pfn_l3)[34] = 0ULL;
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2)) | (1ULL << 59);
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_INVAL);
	gl2_pt_diag_sync_adopt(&env.pt, &diag);
	assert(memcmp(env.frames, ft_snap, ft_bytes) == 0);
	assert(diag.adopt_fail.seq == 4ULL);
	assert(diag.adopt_fail.reason == GL2_PT_ADOPT_REASON_MONITOR_WIN);
	assert(diag.adopt_fail.fail_va == mon_va);
	assert(diag.adopt_fail.rule_id == 0U && diag.adopt_fail.insn == 0U);
	assert(diag.adopt_fail.level == 1U);

	/* 5. Non-scanner refusal: Pass-1 bad table attribute bit (PXNTable) on non-monitor sibling */
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l1)[1] = mk_table_pte(pfn_pa(44)) | (1ULL << 59);
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_ERR_INVAL);
	gl2_pt_diag_sync_adopt(&env.pt, &diag);
	assert(memcmp(env.frames, ft_snap, ft_bytes) == 0);
	assert(diag.adopt_fail.seq == 5ULL);
	assert(diag.adopt_fail.reason == GL2_PT_ADOPT_REASON_TABLE_ATTR);
	assert(diag.adopt_fail.fail_pa == pfn_pa(pfn_l1));
	assert(diag.adopt_fail.fail_va == mon_va + (1ULL << 36));
	assert(diag.adopt_fail.rule_id == 0U && diag.adopt_fail.insn == 0U);
	assert(diag.adopt_fail.level == 1U);

	/* 6. Clean retry after fixing the table succeeds with no stale rollback residue */
	pfn_va(&env, pfn_l1)[1] = 0ULL;
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), adopt_flags, mon_va) ==
	       GL2_PT_OK);
	assert(env.pt.active == 1U && env.pt.kernel_root_pa == pfn_pa(pfn_l0));
	assert(gl2_pt_set_panic_entry(&env.pt, 0, text_va0, 0x55ULL) == GL2_PT_OK);

	free(ft_snap);
	env_destroy(&env);
}

static void test_mon_ttbr0_no_block_ctrr_ctxr_splitting(void)
{
	/*
	 * Regression test for secondary-CPU level-2 address size faults (DFSC=0x02)
	 * when mon_ttbr0 maps a 32 MiB L2 block over an armed CTRR/CTXR physical
	 * range. Models J713's 32 MiB blocks:
	 *   - [0x10000000000, 0x10007400000): pre-_base (blocks 0..3)
	 *   - [0x10007400000, 0x1000f600000): CTXR_D exec window (blocks 3..7)
	 *   - [0x1000fe6c000, 0x1000fe78000): CTRR_C 48 KiB RO (block 7)
	 *   - [0x10018040000, 0x10018050000): isolated CTRR range (block 12)
	 *   - [0x1001c000000, 0x1001c000000): empty range (block 14 stays L2 block)
	 */
	const uint64_t ram_base = 0x10000000000ULL;
	const uint64_t ram_size = 16ULL * GL2_PT_L2_BLOCK_SIZE; /* 512 MiB */
	const uint64_t ft_pa = ram_base + (10ULL * GL2_PT_L2_BLOCK_SIZE);
	const uint64_t ft_size = gl2_pt_frame_table_bytes(ram_size);
	const uint64_t tramp_pa = ram_base + (11ULL * GL2_PT_L2_BLOCK_SIZE);
	const struct gl2_pt_pa_range no_block[] = {
		{ ram_base, ram_base + 0x07400000ULL },
		{ ram_base + 0x07400000ULL, ram_base + 0x0f600000ULL },
		{ ram_base + 0x0fe6c000ULL, ram_base + 0x0fe78000ULL },
		{ ram_base + 0x18040000ULL, ram_base + 0x18050000ULL },
		{ ram_base + 0x1c000000ULL, ram_base + 0x1c000000ULL },
	};
	const size_t n_no_block = sizeof(no_block) / sizeof(no_block[0]);

	/* Invalid arguments rejected */
	assert(gl2_pt_mon_ttbr0_bytes_ex(ram_base, ram_size, ft_size, true, NULL, 1) == 0);
	assert(gl2_pt_mon_ttbr0_bytes_ex(UINT64_MAX - 0x3FFFULL, 0x8000ULL, 0, false,
					 no_block, n_no_block) == 0);

	/* Exactly 9 distinct L2 blocks overlap (0..7 and 12); blocks 3 & 7 deduplicated */
	uint64_t base_bytes = gl2_pt_mon_ttbr0_bytes(ram_base, ram_size, ft_size, true);
	uint64_t split_bytes = gl2_pt_mon_ttbr0_bytes_ex(ram_base, ram_size, ft_size, true,
							 no_block, n_no_block);

	assert(base_bytes > 0);
	assert(split_bytes == base_bytes + 9ULL * GL2_PT_PAGE_SIZE);

	uint8_t *tbl_mem = NULL;

	assert(posix_memalign((void **)&tbl_mem, GL2_PT_PAGE_SIZE, split_bytes) == 0);
	uint64_t tbl_pa = ram_base + (10ULL * GL2_PT_L2_BLOCK_SIZE) + ft_size;

	/* Undersized buffer and NULL ranges with non-zero count must fail */
	assert(gl2_pt_build_mon_ttbr0_ex(tbl_mem, tbl_pa, split_bytes - GL2_PT_PAGE_SIZE,
					 ram_base, ram_size, ft_pa, ft_size,
					 GL2_PT_MON_PHYS_VA_BASE, GL2_PT_MON_FT_VA_BASE,
					 tramp_pa, no_block, n_no_block) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_build_mon_ttbr0_ex(tbl_mem, tbl_pa, split_bytes,
					 ram_base, ram_size, ft_pa, ft_size,
					 GL2_PT_MON_PHYS_VA_BASE, GL2_PT_MON_FT_VA_BASE,
					 tramp_pa, NULL, 1) == GL2_PT_ERR_INVAL);

	assert(gl2_pt_build_mon_ttbr0_ex(tbl_mem, tbl_pa, split_bytes,
					 ram_base, ram_size, ft_pa, ft_size,
					 GL2_PT_MON_PHYS_VA_BASE, GL2_PT_MON_FT_VA_BASE,
					 tramp_pa, no_block, n_no_block) == GL2_PT_OK);

	const uint64_t *l0 = (const uint64_t *)tbl_mem;
	const uint64_t *l1 = (const uint64_t *)(tbl_mem + ((l0[0] & GL2_PTE_OA_MASK) - tbl_pa));
	uint32_t phys_l1_idx = (uint32_t)((GL2_PT_MON_PHYS_VA_BASE >> 36) & 0x7FFU);
	const uint64_t *l2 = (const uint64_t *)(tbl_mem + ((l1[phys_l1_idx] & GL2_PTE_OA_MASK) - tbl_pa));

	for (uint32_t blk = 0; blk < 16U; blk++) {
		uint64_t blk_pa = ram_base + ((uint64_t)blk * GL2_PT_L2_BLOCK_SIZE);
		uint64_t blk_end = blk_pa + GL2_PT_L2_BLOCK_SIZE;
		bool expect_l3 = (blk <= 7U || blk == 12U);
		uint64_t l2e = l2[blk];

		if (expect_l3) {
			/* Must be L2 table descriptor pointing to a full 2048-entry L3 page */
			assert((l2e & 3ULL) == (GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE));
			uint64_t l3_pa = l2e & GL2_PTE_OA_MASK;

			assert(l3_pa >= tbl_pa && l3_pa + GL2_PT_PAGE_SIZE <= tbl_pa + split_bytes);
			const uint64_t *l3 = (const uint64_t *)(tbl_mem + (l3_pa - tbl_pa));

			for (uint32_t j = 0; j < GL2_PT_ENTRIES_PER_PAGE; j++) {
				uint64_t pte = l3[j];
				uint64_t want_pa = blk_pa + ((uint64_t)j << GL2_PT_PAGE_SHIFT);

				assert((pte & 3ULL) == (GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE));
				assert((pte & GL2_PTE_OA_MASK) == want_pa);
				assert((pte & GL2_PTE_NG) != 0 && (pte & GL2_PTE_AF) != 0);
				assert((pte & GL2_PTE_SH_IS) == GL2_PTE_SH_IS);
				assert(gl2_pt_sprr_slot(pte) == 1U);
			}
		} else {
			/* Must stay a 32 MiB L2 block and must not overlap any no_block range */
			assert((l2e & 3ULL) == GL2_PTE_VALID);
			assert((l2e & GL2_PTE_L2_BLOCK_OA_MASK) == blk_pa);
			assert((l2e & GL2_PTE_NG) != 0 && gl2_pt_sprr_slot(l2e) == 1U);
			for (size_t r = 0; r < n_no_block; r++) {
				if (no_block[r].end <= no_block[r].start)
					continue;
				assert(!(blk_pa < no_block[r].end && blk_end > no_block[r].start));
			}
		}
	}

	/* Walk exact J713 faulting VAs (block 3 kernel text, block 7 module/BPF pool) */
	const uint64_t probe_offs[3] = { 0x077b8000ULL, 0x0ef94000ULL, 0x0f540000ULL };

	for (size_t i = 0; i < 3; i++) {
		uint64_t va = GL2_PT_MON_PHYS_VA_BASE + probe_offs[i];
		uint32_t l2_i = (uint32_t)((va >> 25) & 0x7FFU);
		uint32_t l3_i = (uint32_t)((va >> 14) & 0x7FFU);

		assert((l2[l2_i] & 3ULL) == (GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE));
		const uint64_t *l3 = (const uint64_t *)(tbl_mem + ((l2[l2_i] & GL2_PTE_OA_MASK) - tbl_pa));

		assert((l3[l3_i] & GL2_PTE_OA_MASK) == ram_base + probe_offs[i]);
		assert(gl2_pt_sprr_slot(l3[l3_i]) == 1U);
	}

	free(tbl_mem);
}

/* --- ABI v1.13: Guest VBAR_EL1 mediation + end-to-end FULL-mode Stage-2 KVM lifecycle --- */

static void test_guest_vbar_and_full_stage2(void)
{
	struct test_env env;
	uint64_t feat = 0, cap = 0;

	/* --- Part 1: Pre-active refusal, version/caps, fail-closed FULL mode without registration --- */
	env_init_pre_activate(&env);
	assert(gl2_pt_version(&env.pt, 0, &feat) == 0x00010013LL);
	assert((feat & (GL2_PT_FEAT_DMA_DART | GL2_PT_FEAT_DMA_SART)) ==
	       (GL2_PT_FEAT_DMA_DART | GL2_PT_FEAT_DMA_SART));
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_DMA_MMIO, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_MAX_DMA_MMIO);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_DMA_MMIO_COUNT, &cap) == GL2_PT_OK &&
	       cap == 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_DMA_TTBR_PINS, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_MAX_DMA_TTBR_PINS);
	assert((feat & GL2_PT_FEAT_GUEST_VBAR) != 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_GUEST_VBAR_SLOTS, &cap) == GL2_PT_OK);
	assert(cap == GL2_PT_MAX_GUEST_VBAR_SLOTS && cap == 4ULL);
	/* Refused before ADOPT (active == 0) */
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA, 0, 0) == GL2_PT_ERR_IO);
	env_destroy(&env);

	/* Fail-closed FULL mode: no guest VBAR registered before ARM_CPU -> ENTER_GUEST_CTX refused */
	env_init(&env);
	const uint64_t pfn_kroot = 100;
	const uint64_t pfn_s2 = 110;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2), GL2_PT_FRAME_S2_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, false);

	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	/* ARM_CPU host VBAR validation: reject 0, misaligned, lower-half, unmapped */
	struct gl2_pt_arm_regs bad = base;

	bad.vbar_el1 = 0ULL;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	bad.vbar_el1 = TEST_HOST_VBAR_VA + 0x400ULL;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	bad.vbar_el1 = 0x0000000000008000ULL;
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	bad.vbar_el1 = 0xFFFFFFFFFFE80000ULL; /* unmapped */
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);

	uint32_t hv_ref_before = gl2_fr_ref_cnt(env.frames[6133]);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	/* Boot CPU host VBAR frame was pinned (+1 ref) */
	assert(gl2_fr_ref_cnt(env.frames[6133]) == hv_ref_before + 1U);
	assert(env.pt.host_vbar_el1 == TEST_HOST_VBAR_VA);
	assert(env.pt.cpus[0].host_vbar_el1 == TEST_HOST_VBAR_VA);
	/* Boot-CPU HACR_EL2 is recorded for the reset path to replay */
	assert(env.pt.host_hacr_el2 == base.hacr_el2 && base.hacr_el2 == (1ULL << 56));

	/* Post-arming SET_GUEST_VBAR strictly refused */
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA, 0, 0) == GL2_PT_ERR_ACCES);

	/* Without any registered guest VBAR, entering guest context fails closed */
	uint64_t vtcr_l1 = mk_valid_vtcr(1, 24);
	uint64_t guest_hcr = GL2_PT_HCR_GUEST_MUST_SET;
	uint64_t hcr_w0 = env.hcr_writes, vbar_w0 = env.vbar_writes;

	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2), (1ULL << 48), vtcr_l1) == GL2_PT_OK);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, 0, 0, 0, guest_hcr, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2), (1ULL << 48), vtcr_l1,
				      guest_hcr, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_hcr(&env.pt, 0, guest_hcr) == GL2_PT_ERR_ACCES);
	assert(env.hcr_writes == hcr_w0 && env.vbar_writes == vbar_w0);
	assert(env.pt.cpus[0].in_guest_ctx == 0 && env.pt.cpus[0].guest_vbar_active == 0);
	env_destroy(&env);

	/* --- Part 2: Full-mode pre-arming SET_GUEST_VBAR + atomic swap + distinct secondary VBAR --- */
	env_init(&env);
	const uint64_t pfn_data = 115;
	const uint64_t pfn_hv2 = 6135;
	const uint64_t pfn_req = 120;
	const uint64_t pfn_s2_base = 256; /* 16-page aligned for 40-bit IPA L2 concatenated root */
	const uint64_t pfn_s2_l3 = 280;
	const uint64_t pfn_g_page = 300;
	const uint64_t pfn_g_blk = 2048; /* 32 MiB aligned for S2 L2 block */

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	setup_test_vbars(&env, pfn_kroot, false);

	/* Map an ORDINARY RW page at L3[1922] and a second KERNEL_EXEC host VBAR at L3[1923] */
	const uint64_t rw_va = TEST_HOST_VBAR_VA + (2ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t hv2_va = TEST_HOST_VBAR_VA + (3ULL << GL2_PT_PAGE_SHIFT);
	const uint64_t unmapped_va = TEST_HOST_VBAR_VA + (4ULL << GL2_PT_PAGE_SHIFT);

	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_hv2), 1, 0,
				   noop_exec_scanner, NULL, NULL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(6132), 1922,
				  mk_l3_pte(pfn_pa(pfn_data), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(6132), 1923,
				  mk_l3_pte(pfn_pa(pfn_hv2), PTE_SLOT10_KRX), 3) == GL2_PT_OK);

	/* Negative SET_GUEST_VBAR checks */
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, 0ULL, 0, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA + 0x100ULL, 0, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, 0x0000100000000000ULL, 0, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA, 4, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA, 0, 1) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, rw_va, 0, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, unmapped_va, 0, 0) == GL2_PT_ERR_ACCES);

	/* Register slot 0 (base) and slot 1 (+0x800 in same KERNEL_EXEC page); write-once enforced */
	uint32_t gv_ref0 = gl2_fr_ref_cnt(env.frames[6134]);

	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR1_VA, 1, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[6134]) == gv_ref0 + 2U);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA, 0, 0) == GL2_PT_ERR_BUSY);
	/* Even if the kernel unmapped L3[1921], the pin prevents demoting frame 6134 to ORDINARY */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(6134), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);

	/* Arm CPU 0 with TEST_HOST_VBAR_VA, CPU 1 with distinct hv2_va (pins pfn_hv2 once) */
	base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	/* Unused slot 2 cannot be registered after any CPU is armed */
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA, 2, 0) == GL2_PT_ERR_ACCES);

	struct gl2_pt_arm_regs cpu1_regs = base;

	cpu1_regs.vbar_el1 = hv2_va;
	uint32_t hv2_ref0 = gl2_fr_ref_cnt(env.frames[pfn_hv2]);

	assert(gl2_pt_arm_cpu(&env.pt, 1, 0, &cpu1_regs, host_arm_hw, &env) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_hv2]) == hv2_ref0 + 1U);
	assert(env.pt.cpus[1].host_vbar_el1 == hv2_va);

	/* --- Part 3: End-to-end FULL-mode Stage-2 KVM lifecycle (40-bit IPA 16-page L2 root) --- */
	for (uint32_t i = 0; i < 16U; i++) {
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + i),
				     GL2_PT_FRAME_S2_PT, 2, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	}
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_l3), GL2_PT_FRAME_S2_PT, 3, 0) == GL2_PT_OK);

	/* Link L2[0] -> L3, install L2[1] 32 MiB writable block, L3[0] DBM=1 leaf */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_base), 0,
				  mk_table_pte(pfn_pa(pfn_s2_l3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_base), 1,
				  mk_s2_l2_blk_pte(pfn_pa(pfn_g_blk), true, true), 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_g_blk]) == 1U &&
	       gl2_fr_ref_cnt(env.frames[pfn_g_blk + 2047]) == 1U);

	uint64_t s2_dbm_pte = mk_s2_l3_pte(pfn_pa(pfn_g_page), true, false, true);
	uint64_t s2_ro_pte = mk_s2_l3_pte(pfn_pa(pfn_g_page), true, false, false);
	uint64_t s2_locked_bbm = (1ULL << 1); /* VALID=0 KVM_INVALID_PTE_TYPE_LOCKED */
	uint64_t old_pte = 0;

	/* DBM=1 conservatively increments w_map_cnt */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 0, s2_dbm_pte, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_g_page]) == 1U);
	/* CMPXCHG BBM to invalid LOCKED releases w_map_cnt, then installs RO */
	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 0,
				    s2_dbm_pte, s2_locked_bbm, 3, &old_pte) == GL2_PT_OK);
	assert(old_pte == s2_dbm_pte && gl2_fr_ref_cnt(env.frames[pfn_g_page]) == 0U);
	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 0,
				    s2_locked_bbm, s2_ro_pte, 3, &old_pte) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_g_page]) == 0U);
	/* WRITE_RANGE(CHPROT) RO -> RW -> RO keeps w_map_cnt balanced */
	uint64_t chprot_l3 = 3ULL | ((uint64_t)GL2_PT_RANGE_CHPROT << GL2_PT_RANGE_MODE_SHIFT);

	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_s2_l3), (1ULL << 32) | 0ULL,
				  0ULL, GL2_S2PTE_WRITE, chprot_l3, NULL) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_g_page]) == 1U);
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_s2_l3), (1ULL << 32) | 0ULL,
				  GL2_S2PTE_WRITE, 0ULL, chprot_l3, NULL) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_g_page]) == 0U);

	/* Load 16-page Stage-2 root on CPU 0 & CPU 1; test slot 0, slot 1, unregistered slot 2 */
	uint64_t vtcr_l2_16 = mk_valid_vtcr(2, 24);
	uint64_t vmid_meta = (7ULL << 48);
	uint64_t guest_hcrx = 0x5ULL;

	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_base), vmid_meta, vtcr_l2_16) == GL2_PT_OK);

	/* Unregistered slot 2 refused without writing HCR or VBAR */
	hcr_w0 = env.hcr_writes;
	vbar_w0 = env.vbar_writes;
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, 0, (2ULL << GL2_PT_ENTER_VBAR_SLOT_SHIFT), 0,
				      guest_hcr, guest_hcrx) == GL2_PT_ERR_ACCES);
	assert(env.hcr_writes == hcr_w0 && env.vbar_writes == vbar_w0);

	/* Split enter with default slot 0: atomically installs TEST_GUEST_VBAR_VA */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, 0, 0, 0, guest_hcr, guest_hcrx) == GL2_PT_OK);
	assert(env.last_hcr == guest_hcr && env.last_hcrx == guest_hcrx);
	assert(env.last_vbar == TEST_GUEST_VBAR_VA);
	assert(env.pt.cpus[0].in_guest_ctx == 1 && env.pt.cpus[0].guest_vbar_active == 1);

	/* PREPARE_SLEEP refused while in_guest_ctx */
	assert(gl2_pt_prepare_sleep(&env.pt, 0, 0) == GL2_PT_ERR_BUSY);

	/* LEAVE_GUEST_CTX atomically restores CPU 0's host VBAR_EL1 */
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, 0) == GL2_PT_OK);
	assert(env.last_hcr == base.hcr_el2 && env.last_vbar == TEST_HOST_VBAR_VA);
	assert(env.pt.cpus[0].in_guest_ctx == 0 && env.pt.cpus[0].guest_vbar_active == 0);

	/* Combined enter on CPU 1 with slot 1: installs TEST_GUEST_VBAR1_VA, leave restores hv2_va */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 1, pfn_pa(pfn_s2_base),
				      vmid_meta | (1ULL << GL2_PT_ENTER_VBAR_SLOT_SHIFT),
				      vtcr_l2_16, guest_hcr, guest_hcrx) == GL2_PT_OK);
	assert(env.last_vttbr == (vmid_meta | pfn_pa(pfn_s2_base)));
	assert(env.last_vbar == TEST_GUEST_VBAR1_VA);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 1, GL2_PT_LEAVE_UNPIN_S2) == GL2_PT_OK);
	assert(env.last_vbar == hv2_va && env.pt.cpus[1].guest_vbar_active == 0);
	assert(env.pt.cpus[1].active_s2_root_pa == 0);

	/* SET_HCR guest/host also swaps slot 0 and restores host VBAR */
	assert(gl2_pt_set_hcr(&env.pt, 0, guest_hcr) == GL2_PT_OK);
	assert(env.last_vbar == TEST_GUEST_VBAR_VA && env.pt.cpus[0].guest_vbar_active == 1);
	assert(gl2_pt_set_hcr(&env.pt, 0, base.hcr_el2) == GL2_PT_OK);
	assert(env.last_vbar == TEST_HOST_VBAR_VA && env.pt.cpus[0].guest_vbar_active == 0);

	/* Abort cleanup restores host VBAR if guest_vbar_active was left set outside guest ctx */
	env.pt.cpus[0].guest_vbar_active = 1;
	env.last_vbar = TEST_GUEST_VBAR_VA;
	gl2_pt_abort_cleanup(&env.pt, 0);
	assert(env.last_vbar == TEST_HOST_VBAR_VA && env.pt.cpus[0].guest_vbar_active == 0);

	/* STAGE2_TLBI with HAS_VTCR (both VMALLS12 and nested S1E2) on 16-page root */
	uint64_t tlbi_vmall_vtcr = GL2_PT_S2_TLBI_VMALLS12 | GL2_PT_S2_TLBI_OP_HAS_VTCR |
				   ((vtcr_l2_16 & 0xFFFFFFFFULL) << 32);
	uint64_t tlbi_s1e2_vtcr = GL2_PT_S2_TLBI_S1E2 | GL2_PT_S2_TLBI_OP_HAS_VTCR |
				  ((vtcr_l2_16 & 0xFFFFFFFFULL) << 32);

	assert(gl2_pt_stage2_tlbi(&env.pt, 1, pfn_pa(pfn_s2_base), vmid_meta,
				  tlbi_vmall_vtcr, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_stage2_tlbi(&env.pt, 1, pfn_pa(pfn_s2_base), vmid_meta,
				  tlbi_s1e2_vtcr, 0x1000ULL, GL2_PT_S1E2_TLBI_VMALLE1IS) == GL2_PT_OK);
	for (uint32_t i = 0; i < 16U; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 1U); /* only CPU 0 still pinned */

	/* AT_EXEC(SWITCH_S2) on CPU 1 pins & unpins all 16 pages cleanly */
	struct gl2_pt_at_req *at = (struct gl2_pt_at_req *)pfn_va(&env, pfn_req);
	uint64_t par = 0;

	memset(at, 0, sizeof(*at));
	at->s2_root_pa = pfn_pa(pfn_s2_base);
	at->vttbr_meta = vmid_meta;
	at->vtcr_el2 = vtcr_l2_16;
	at->hcr_el2 = GL2_HCR_E2H | GL2_HCR_VM;
	at->vaddr = 0x20000ULL;
	at->at_op = GL2_PT_AT_S1E1R;
	at->flags = GL2_PT_AT_F_SWITCH_S2;
	assert(gl2_pt_at_exec(&env.pt, 1, pfn_pa(pfn_req), 0, &par) == GL2_PT_OK);
	for (uint32_t i = 0; i < 16U; i++)
		assert(gl2_fr_aux_cnt(env.frames[pfn_s2_base + i]) == 1U);

	/* Stage-2 teardown: demotion refused while pinned by CPU 0 or while entries valid */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_set_stage2(&env.pt, 0, 0, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY); /* still has L2[0] and L2[1] valid */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_l3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_base), 0, 0, 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2_base), 1, 0, 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_g_blk]) == 0U &&
	       gl2_fr_ref_cnt(env.frames[pfn_g_blk + 2047]) == 0U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_l3), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	for (uint32_t i = 0; i < 16U; i++) {
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_base + i),
				     GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	}

	/* SET_CPU_START refuses non-KERNEL_EXEC vbar_el1, accepts hv2_va; ARM_REARM rejects mismatch */
	struct gl2_pt_cpu_start_req *sreq = (struct gl2_pt_cpu_start_req *)pfn_va(&env, pfn_req);

	memset(sreq, 0, sizeof(*sreq));
	sreq->kernel_root_pa = pfn_pa(pfn_kroot);
	sreq->tcr_el1 = base.tcr_el1 | GL2_TCR_EPD0;
	sreq->mair_el1 = base.mair_el1;
	sreq->sctlr_el1 = base.sctlr_el1;
	sreq->vbar_el1 = rw_va; /* not KERNEL_EXEC */
	sreq->entry_va = TEST_HOST_VBAR_VA;
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_ERR_ACCES);
	sreq->vbar_el1 = hv2_va;
	assert(gl2_pt_set_cpu_start(&env.pt, 0, 1, pfn_pa(pfn_req), 0) == GL2_PT_OK);
	assert(gl2_pt_prepare_sleep(&env.pt, 1, 0) == GL2_PT_OK);
	bad = cpu1_regs;
	bad.vbar_el1 = TEST_HOST_VBAR_VA; /* mismatch vs CPU 1's prior host_vbar_el1 */
	assert(gl2_pt_arm_cpu(&env.pt, 1, GL2_PT_ARM_REARM, &bad, host_arm_hw, &env) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_cpu_reset_enter(&env.pt, 1, host_arm_hw, &env, NULL) == GL2_PT_OK);
	assert(env.pt.cpus[1].host_vbar_el1 == hv2_va && env.pt.cpus[1].guest_vbar_active == 0);
	env_destroy(&env);

	/* --- Part 4: REGS mode guest VBAR backward-compat + opt-in registration --- */
	env_init_regs(&env);
	assert(gl2_pt_version(&env.pt, 0, &feat) == 0x00010013LL);
	assert((feat & GL2_PT_FEAT_GUEST_VBAR) != 0ULL);
	base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA, 0, 0) == GL2_PT_ERR_ACCES);
	/* Unregistered slot 0 remains backward-compatible in REGS mode; unregistered slot 1 refused */
	vbar_w0 = env.vbar_writes;
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2), (1ULL << 48), vtcr_l1,
				      guest_hcr, 0) == GL2_PT_OK);
	assert(env.vbar_writes == vbar_w0 && env.pt.cpus[0].guest_vbar_active == 0);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, GL2_PT_LEAVE_UNPIN_S2) == GL2_PT_OK);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2),
				      (1ULL << 48) | (1ULL << GL2_PT_ENTER_VBAR_SLOT_SHIFT),
				      vtcr_l1, guest_hcr, 0) == GL2_PT_ERR_ACCES);
	env_destroy(&env);

	/* REGS mode with pre-arming registration swaps VBAR_EL1 atomically */
	env_init_regs(&env);
	assert(gl2_pt_set_guest_vbar(&env.pt, 0, TEST_GUEST_VBAR_VA, 0, 0) == GL2_PT_OK);
	base = make_valid_host_regs(pfn_pa(pfn_kroot), false);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, pfn_pa(pfn_s2), (1ULL << 48), vtcr_l1,
				      guest_hcr, 0) == GL2_PT_OK);
	assert(env.last_vbar == TEST_GUEST_VBAR_VA && env.pt.cpus[0].guest_vbar_active == 1);
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, GL2_PT_LEAVE_UNPIN_S2) == GL2_PT_OK);
	assert(env.last_vbar == TEST_HOST_VBAR_VA && env.pt.cpus[0].guest_vbar_active == 0);
	env_destroy(&env);
}

static void test_switch_user_root_pin_reuse(void)
{
	struct test_env env;

	env_init(&env);
	uint64_t kroot = 40, pfn_uroot1 = 44, pfn_uroot2 = 45;
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(kroot), false);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_uroot1), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_uroot2), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(kroot);
	setup_test_vbars(&env, kroot, false);
	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	uint64_t slot_ttbr0 = 0;
	uint64_t slot_tcr = base.tcr_el1 & ~GL2_TCR_EPD0;

	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_uroot1), 5ULL, 0, 0,
					   &slot_ttbr0, &slot_tcr, NULL) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_uroot1]) == 1U);
	assert(slot_ttbr0 == ((5ULL << 48) | pfn_pa(pfn_uroot1)));

	/* Same root with new ASID + CnP reuses pin cleanly */
	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_uroot1),
					   6ULL | GL2_PT_SWITCH_F_CNP, 0, 0,
					   &slot_ttbr0, &slot_tcr, NULL) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_uroot1]) == 1U);
	assert(slot_ttbr0 == ((6ULL << 48) | pfn_pa(pfn_uroot1) | 1ULL));

	/* Same root with invalid T0SZ (17 for 16K L0) refused without dropping pin */
	uint64_t bad_t0sz_cfg = GL2_PT_SWITCH_USE_GRANULE |
				((uint64_t)GL2_PT_GRANULE_16K << GL2_PT_SWITCH_GRANULE_SHIFT) | 17U;

	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_uroot1), 7ULL,
					   bad_t0sz_cfg, 0, &slot_ttbr0, &slot_tcr, NULL) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_fr_aux_cnt(env.frames[pfn_uroot1]) == 1U);

	/* Same root with wrong granule (4K) refused without dropping pin */
	uint64_t bad_gran_cfg = GL2_PT_SWITCH_USE_GRANULE |
				((uint64_t)GL2_PT_GRANULE_4K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16U;

	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_uroot1), 7ULL,
					   bad_gran_cfg, 0, &slot_ttbr0, &slot_tcr, NULL) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_fr_aux_cnt(env.frames[pfn_uroot1]) == 1U);

	/*
	 * Verify SET_TCR(EPD0=1, 16K) on a pinned 4K root cannot fool same-root
	 * pin reuse into accepting the 4K root as 16K (pinned_user_root_granule
	 * stays 4K).
	 */
	uint64_t pfn_u4 = 48;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u4), GL2_PT_FRAME_USER_4K_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	uint64_t ok_4k_cfg = GL2_PT_SWITCH_USE_GRANULE |
			     ((uint64_t)GL2_PT_GRANULE_4K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16U;

	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_u4), 9ULL,
					   ok_4k_cfg, 0,
					   &slot_ttbr0, &slot_tcr, NULL) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_uroot1]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4]) == 1U);
	uint64_t tcr_epd0_16k = (slot_tcr & ~(GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK)) |
				GL2_TCR_EPD0 | GL2_TCR_TG0_16K | 16ULL;

	assert(gl2_pt_set_tcr(&env.pt, 0, tcr_epd0_16k, &slot_tcr) == GL2_PT_OK);
	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_u4),
					   9ULL | GL2_PT_SWITCH_F_TCR_MASK,
					   GL2_TCR_EPD0, 0ULL,
					   &slot_ttbr0, &slot_tcr, NULL) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4]) == 1U);

	/* Switch to uroot2 (explicit 16K) drops u4 pin and pins uroot2 */
	uint64_t ok_16k_cfg = GL2_PT_SWITCH_USE_GRANULE |
			      ((uint64_t)GL2_PT_GRANULE_16K << GL2_PT_SWITCH_GRANULE_SHIFT) | 16U;

	assert(gl2_pt_switch_user_root_ctx(&env.pt, 0, pfn_pa(pfn_uroot2), 8ULL,
					   ok_16k_cfg, 0,
					   &slot_ttbr0, &slot_tcr, NULL) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_uroot2]) == 1U);

	env_destroy(&env);
}

static uint64_t diff_make_s1_pte(uint64_t pa, uint32_t slot, uint64_t extra_flags)
{
	uint64_t pte = pa | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE | extra_flags;

	if (slot & 1U)
		pte |= (1ULL << 6);  /* AP[1] */
	if (slot & 2U)
		pte |= (1ULL << 7);  /* AP[2] */
	if (slot & 4U)
		pte |= (1ULL << 53); /* PXN */
	if (slot & 8U)
		pte |= (1ULL << 54); /* UXN */
	return pte;
}

static void diff_check_pair(struct test_env *ef, struct test_env *es,
			    uint64_t tbl_pa, uint64_t tbl_pfn,
			    const uint64_t *watch_pfns, size_t n_watch,
			    uint64_t old_pte, uint64_t new_pte)
{
	uint64_t out_f = 0, out_s = 0;

	/* Reset slot 0 on both environments via full path so starting state matches */
	gl2_pt_host_disable_wref_fastpath = true;
	assert(gl2_pt_write_entry(&ef->pt, 0, tbl_pa, 0, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&es->pt, 0, tbl_pa, 0, 0ULL, 3) == GL2_PT_OK);

	int64_t init_f = gl2_pt_write_entry(&ef->pt, 0, tbl_pa, 0, old_pte, 3);
	int64_t init_s = gl2_pt_write_entry(&es->pt, 0, tbl_pa, 0, old_pte, 3);

	assert(init_f == init_s);
	if (init_f != GL2_PT_OK)
		return; /* Illegal initial PTE can never exist in a validated table */

	/* 1) XCHG_ENTRY (also covers WRITE_ENTRY) */
	gl2_pt_host_disable_wref_fastpath = false;
	int64_t rc_f = gl2_pt_xchg_entry(&ef->pt, 0, tbl_pa, 0, new_pte, 3, &out_f);

	gl2_pt_host_disable_wref_fastpath = true;
	int64_t rc_s = gl2_pt_xchg_entry(&es->pt, 0, tbl_pa, 0, new_pte, 3, &out_s);

	assert(rc_f == rc_s);
	assert(out_f == out_s);
	assert(*(const uint64_t *)(ef->ram + (tbl_pa - TEST_RAM_BASE)) ==
	       *(const uint64_t *)(es->ram + (tbl_pa - TEST_RAM_BASE)));
	assert(ef->frames[tbl_pfn] == es->frames[tbl_pfn]);
	for (size_t w = 0; w < n_watch; w++)
		assert(ef->frames[watch_pfns[w]] == es->frames[watch_pfns[w]]);

	/* Restore old_pte on both via full path and test CMPXCHG_ENTRY (match + mismatch) */
	gl2_pt_host_disable_wref_fastpath = true;
	assert(gl2_pt_write_entry(&ef->pt, 0, tbl_pa, 0, old_pte, 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&es->pt, 0, tbl_pa, 0, old_pte, 3) == GL2_PT_OK);

	/* Mismatch check */
	uint64_t wrong_old = old_pte ^ (1ULL << 55);

	gl2_pt_host_disable_wref_fastpath = false;
	rc_f = gl2_pt_cmpxchg_entry(&ef->pt, 0, tbl_pa, 0, wrong_old, new_pte, 3, &out_f);
	gl2_pt_host_disable_wref_fastpath = true;
	rc_s = gl2_pt_cmpxchg_entry(&es->pt, 0, tbl_pa, 0, wrong_old, new_pte, 3, &out_s);
	assert(rc_f == rc_s && out_f == out_s);

	/* Match check */
	gl2_pt_host_disable_wref_fastpath = false;
	rc_f = gl2_pt_cmpxchg_entry(&ef->pt, 0, tbl_pa, 0, old_pte, new_pte, 3, &out_f);
	gl2_pt_host_disable_wref_fastpath = true;
	rc_s = gl2_pt_cmpxchg_entry(&es->pt, 0, tbl_pa, 0, old_pte, new_pte, 3, &out_s);

	assert(rc_f == rc_s);
	assert(out_f == out_s);
	assert(*(const uint64_t *)(ef->ram + (tbl_pa - TEST_RAM_BASE)) ==
	       *(const uint64_t *)(es->ram + (tbl_pa - TEST_RAM_BASE)));
	assert(ef->frames[tbl_pfn] == es->frames[tbl_pfn]);
	for (size_t w = 0; w < n_watch; w++)
		assert(ef->frames[watch_pfns[w]] == es->frames[watch_pfns[w]]);
}

static void diff_setup_env(struct test_env *e, uint64_t pfn_u16, uint64_t pfn_k16,
			   uint64_t pfn_u4, uint64_t pfn_s2,
			   uint64_t pfn_kexec, uint64_t pfn_pt, uint64_t pfn_mon)
{
	env_init(e);
	assert(gl2_pt_retype(&e->pt, 0, pfn_pa(pfn_u16), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&e->pt, 0, pfn_pa(pfn_k16), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&e->pt, 0, pfn_pa(pfn_u4), GL2_PT_FRAME_USER_4K_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&e->pt, 0, pfn_pa(pfn_s2), GL2_PT_FRAME_S2_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&e->pt, 0, pfn_pa(pfn_pt), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	/* Populate valid NOPs and approve pfn_kexec as KERNEL_EXEC */
	uint32_t *kwords = (uint32_t *)pfn_va(e, pfn_kexec);

	for (uint32_t i = 0; i < GL2_PT_PAGE_SIZE / 4U; i++)
		kwords[i] = 0xD503201FU;
	assert(gl2_pt_approve_exec(&e->pt, 0, pfn_pa(pfn_kexec), 1, 0,
				   gl2_pt_scan_exec_page, NULL, NULL) == GL2_PT_OK);
	/* Mark pfn_mon as MONITOR */
	e->frames[pfn_mon] = gl2_fr_make(GL2_PT_FRAME_MONITOR, 0, 0, false, 0, 0, 0);
}

static void test_wref_fastpath_differential(void)
{
	struct test_env ef, es;
	const uint64_t pfn_u16 = 60, pfn_k16 = 61, pfn_u4 = 62, pfn_s2 = 63;
	const uint64_t pfn_ord_a = 64, pfn_ord_b = 65;
	const uint64_t pfn_kexec = 66, pfn_pt = 67, pfn_mon = 68;
	const uint64_t mmio_pa = 0x200000000ULL;
	const uint64_t watch[] = { pfn_ord_a, pfn_ord_b, pfn_kexec, pfn_pt, pfn_u4, pfn_s2, pfn_mon };
	const size_t n_watch = sizeof(watch) / sizeof(watch[0]);

	diff_setup_env(&ef, pfn_u16, pfn_k16, pfn_u4, pfn_s2, pfn_kexec, pfn_pt, pfn_mon);
	diff_setup_env(&es, pfn_u16, pfn_k16, pfn_u4, pfn_s2, pfn_kexec, pfn_pt, pfn_mon);

	gl2_pt_host_wref_reuse_hits = 0;

	/* --- 1. Stage-1 16 KiB (user & kernel L3) --- */
	uint64_t s1_olds[64];
	size_t n_s1_olds = 0;

	s1_olds[n_s1_olds++] = 0ULL;
	s1_olds[n_s1_olds++] = 0x123400ULL; /* swap entry (VALID=0) */
	for (uint32_t slot = 0; slot < 16U; slot++) {
		s1_olds[n_s1_olds++] = diff_make_s1_pte(pfn_pa(pfn_ord_a), slot, GL2_PTE_AF);
		if (slot == 3U || slot == 7U || slot == 11U || slot == 15U)
			s1_olds[n_s1_olds++] = diff_make_s1_pte(pfn_pa(pfn_ord_a), slot,
								GL2_PTE_AF | GL2_PTE_DBM);
	}
	s1_olds[n_s1_olds++] = diff_make_s1_pte(pfn_pa(pfn_kexec), 9U, GL2_PTE_AF);
	s1_olds[n_s1_olds++] = diff_make_s1_pte(pfn_pa(pfn_kexec), 11U, GL2_PTE_AF);
	s1_olds[n_s1_olds++] = diff_make_s1_pte(pfn_pa(pfn_pt), 11U, GL2_PTE_AF);
	s1_olds[n_s1_olds++] = diff_make_s1_pte(mmio_pa, 15U, GL2_PTE_AF);

	uint64_t s1_news[96];
	size_t n_s1_news = 0;

	s1_news[n_s1_news++] = 0ULL;
	s1_news[n_s1_news++] = 0x567800ULL; /* swap entry */
	for (uint32_t slot = 0; slot < 16U; slot++) {
		s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_ord_a), slot,
							GL2_PTE_AF | GL2_PTE_NG | (1ULL << 55) | (4ULL << 2));
		if (slot == 3U || slot == 7U || slot == 10U || slot == 11U || slot == 14U || slot == 15U)
			s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_ord_a), slot,
								GL2_PTE_DBM);
	}
	/* Edge flags on same frame: block type (bit 1=0), CONT, HIGH_OA */
	s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_ord_a), 15U, GL2_PTE_AF) & ~GL2_PTE_TYPE_TABLE_PAGE;
	s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_ord_a), 15U, GL2_PTE_AF | GL2_PTE_CONT);
	s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_ord_a), 15U, GL2_PTE_AF | (1ULL << 48));
	/* Different frames / types */
	s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_ord_b), 15U, GL2_PTE_AF);
	s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_kexec), 9U, GL2_PTE_AF);
	s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_kexec), 15U, GL2_PTE_AF);
	s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_pt), 15U, GL2_PTE_AF);
	s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_pt), 11U, GL2_PTE_AF);
	s1_news[n_s1_news++] = diff_make_s1_pte(pfn_pa(pfn_mon), 11U, GL2_PTE_AF);
	s1_news[n_s1_news++] = diff_make_s1_pte(mmio_pa, 15U, GL2_PTE_AF);
	s1_news[n_s1_news++] = diff_make_s1_pte(mmio_pa, 9U, GL2_PTE_AF);

	for (size_t oi = 0; oi < n_s1_olds; oi++) {
		for (size_t ni = 0; ni < n_s1_news; ni++) {
			diff_check_pair(&ef, &es, pfn_pa(pfn_u16), pfn_u16,
					watch, n_watch, s1_olds[oi], s1_news[ni]);
			diff_check_pair(&ef, &es, pfn_pa(pfn_k16), pfn_k16,
					watch, n_watch, s1_olds[oi], s1_news[ni]);
		}
	}

	/* --- 2. Stage-1 4 KiB user L3 (including different 4 KiB sub-pages in same 16 KiB frame) --- */
	uint64_t u4_olds[24];
	size_t n_u4_olds = 0;

	u4_olds[n_u4_olds++] = 0ULL;
	for (uint32_t slot = 0; slot < 16U; slot += 2U)
		u4_olds[n_u4_olds++] = diff_make_s1_pte(pfn_pa(pfn_ord_a), slot, GL2_PTE_AF);
	u4_olds[n_u4_olds++] = diff_make_s1_pte(pfn_pa(pfn_ord_a) + 0x1000ULL, 7U, GL2_PTE_AF);
	u4_olds[n_u4_olds++] = diff_make_s1_pte(pfn_pa(pfn_ord_a) + 0x2000ULL, 15U, GL2_PTE_AF | GL2_PTE_DBM);

	uint64_t u4_news[32];
	size_t n_u4_news = 0;

	u4_news[n_u4_news++] = 0ULL;
	for (uint32_t slot = 0; slot < 16U; slot++)
		u4_news[n_u4_news++] = diff_make_s1_pte(pfn_pa(pfn_ord_a) + ((slot & 3U) * 0x1000ULL),
							slot, GL2_PTE_AF);
	u4_news[n_u4_news++] = diff_make_s1_pte(pfn_pa(pfn_ord_a) + 0x3000ULL, 7U, GL2_PTE_AF | GL2_PTE_CONT);
	u4_news[n_u4_news++] = diff_make_s1_pte(pfn_pa(pfn_ord_b) + 0x1000ULL, 7U, GL2_PTE_AF);
	u4_news[n_u4_news++] = diff_make_s1_pte(pfn_pa(pfn_pt), 11U, GL2_PTE_AF);
	u4_news[n_u4_news++] = diff_make_s1_pte(pfn_pa(pfn_mon), 11U, GL2_PTE_AF);
	u4_news[n_u4_news++] = diff_make_s1_pte(mmio_pa, 15U, GL2_PTE_AF);

	for (size_t oi = 0; oi < n_u4_olds; oi++) {
		for (size_t ni = 0; ni < n_u4_news; ni++) {
			diff_check_pair(&ef, &es, pfn_pa(pfn_u4), pfn_u4,
					watch, n_watch, u4_olds[oi], u4_news[ni]);
		}
	}

	/* --- 3. Stage-2 16 KiB L3 --- */
	uint64_t s2_entries[40];
	size_t n_s2 = 0;

	s2_entries[n_s2++] = 0ULL;
	s2_entries[n_s2++] = 0x800ULL; /* invalid locked PTE */
	for (uint32_t s2ap = 0; s2ap < 4U; s2ap++) {
		for (uint32_t dbm = 0; dbm < 2U; dbm++) {
			uint64_t attrs = ((uint64_t)s2ap << 6) |
					 (dbm ? GL2_PTE_DBM : 0ULL) |
					 GL2_PTE_AF | (0xFU << 2);
			s2_entries[n_s2++] = pfn_pa(pfn_ord_a) | GL2_PTE_VALID |
					     GL2_PTE_TYPE_TABLE_PAGE | attrs;
		}
	}
	s2_entries[n_s2++] = pfn_pa(pfn_ord_a) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     GL2_S2PTE_WRITE | (2ULL << 53) | (1ULL << 55);
	s2_entries[n_s2++] = pfn_pa(pfn_ord_a) | GL2_PTE_VALID | GL2_S2PTE_WRITE; /* block at L3 */
	s2_entries[n_s2++] = pfn_pa(pfn_ord_a) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     GL2_S2PTE_WRITE | GL2_PTE_CONT;
	s2_entries[n_s2++] = pfn_pa(pfn_ord_a) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     GL2_S2PTE_WRITE | (1ULL << 48);
	s2_entries[n_s2++] = pfn_pa(pfn_ord_b) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     GL2_S2PTE_WRITE | GL2_PTE_AF;
	s2_entries[n_s2++] = pfn_pa(pfn_kexec) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     (1ULL << 6) | GL2_PTE_AF;
	s2_entries[n_s2++] = pfn_pa(pfn_kexec) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     GL2_S2PTE_WRITE | GL2_PTE_AF;
	s2_entries[n_s2++] = pfn_pa(pfn_pt) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     (1ULL << 6) | GL2_PTE_AF;
	s2_entries[n_s2++] = pfn_pa(pfn_pt) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     GL2_S2PTE_WRITE | GL2_PTE_AF;
	s2_entries[n_s2++] = pfn_pa(pfn_mon) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     (1ULL << 6) | GL2_PTE_AF;
	s2_entries[n_s2++] = mmio_pa | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE |
			     GL2_S2PTE_WRITE | GL2_PTE_AF;

	for (size_t oi = 0; oi < n_s2; oi++) {
		for (size_t ni = 0; ni < n_s2; ni++) {
			diff_check_pair(&ef, &es, pfn_pa(pfn_s2), pfn_s2,
					watch, n_watch, s2_entries[oi], s2_entries[ni]);
		}
	}

	gl2_pt_host_disable_wref_fastpath = false;
	printf("INFO: differential wref fast-path vs full-path: %llu reuse hits matched bit-for-bit\n",
	       (unsigned long long)gl2_pt_host_wref_reuse_hits);
	assert(gl2_pt_host_wref_reuse_hits >= 500ULL);

	env_destroy(&ef);
	env_destroy(&es);
}

static void test_batch_range_chprot_and_abort_valid_cnt(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l3 = 70, pfn_s2_l3 = 71, pfn_batch = 72;
	const uint64_t pfn_kexec = 73, pfn_d0 = 80, pfn_d1 = 81, pfn_d2 = 82;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_l3), GL2_PT_FRAME_S2_PT, 3, 0) == GL2_PT_OK);

	uint32_t *kw = (uint32_t *)pfn_va(&env, pfn_kexec);

	for (uint32_t i = 0; i < GL2_PT_PAGE_SIZE / 4U; i++)
		kw[i] = 0xD503201FU;
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_kexec), 1, 0,
				   gl2_pt_scan_exec_page, NULL, NULL) == GL2_PT_OK);

	uint64_t u_rw = mk_l3_pte(pfn_pa(pfn_d0), PTE_SLOT7_URW);
	uint64_t u_ro = mk_l3_pte(pfn_pa(pfn_d0), PTE_SLOT15_URO);
	uint64_t u_rw_noaf = u_rw & ~GL2_PTE_AF;
	uint64_t s2_rw = pfn_pa(pfn_d0) | GL2_S2PTE_READ | GL2_S2PTE_WRITE |
			 GL2_PTE_DBM | GL2_PTE_AF | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	uint64_t aux = 0;

	/* --- Part 1: WRITE_BATCH coalesced valid_cnt, duplicate slot, rollback, unaligned --- */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, u_rw, 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 1,
				  mk_l3_pte(pfn_pa(pfn_d1), PTE_SLOT7_URW), 3) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 2U);

	struct gl2_pt_batch_entry *b = (struct gl2_pt_batch_entry *)pfn_va(&env, pfn_batch);

	b[0] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_l3), u_ro, 0, 3 };
	b[1] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_l3), u_rw_noaf, 0, 3 };
	b[2] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_l3), 0ULL, 1, 3 };
	b[3] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_l3),
					    mk_l3_pte(pfn_pa(pfn_d2), PTE_SLOT7_URW), 2, 3 };
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 4, 0, &aux) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 2U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_d0]) == 1U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_d1]) == 0U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_d2]) == 1U);

	/* Rollback after mix of reused + cleared + installed + bad entry at index 3 */
	b[0] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_l3), u_ro, 0, 3 };
	b[1] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_l3), 0ULL, 2, 3 };
	b[2] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_s2_l3), s2_rw, 0, 3 };
	b[3] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_l3),
					    mk_l3_pte(pfn_pa(pfn_d0), PTE_SLOT10_KRX), 3, 3 };
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 4, 0, &aux) == GL2_PT_ERR_ACCES);
	assert(aux == 3ULL);
	assert(pfn_va(&env, pfn_l3)[0] == u_rw_noaf);
	assert(pfn_va(&env, pfn_l3)[2] == mk_l3_pte(pfn_pa(pfn_d2), PTE_SLOT7_URW));
	assert(pfn_va(&env, pfn_s2_l3)[0] == 0ULL);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 2U);
	assert(gl2_fr_valid_cnt(env.frames[pfn_s2_l3]) == 0U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_d0]) == 1U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_d2]) == 1U);

	/* Unaligned batch_pa (+1 byte) exercises byte-copy fallback */
	uint8_t *unaligned_dst = ((uint8_t *)pfn_va(&env, pfn_batch)) + 1;
	struct gl2_pt_batch_entry ube[2] = {
		{ pfn_pa(pfn_l3), 0ULL, 0, 3 },
		{ pfn_pa(pfn_l3), 0ULL, 2, 3 },
	};

	memcpy(unaligned_dst, ube, sizeof(ube));
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch) + 1ULL, 2, 0, &aux) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 0U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_d0]) == 0U && gl2_fr_ref_cnt(env.frames[pfn_d2]) == 0U);

	/* --- Part 2: WRITE_RANGE SET / CHPROT (CAS + wref reuse + rollback) / CLEAR --- */
	uint64_t r_start_cnt = 10ULL | (8ULL << 32);

	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), r_start_cnt,
				  mk_l3_pte(pfn_pa(pfn_d0), PTE_SLOT7_URW),
				  GL2_PT_PAGE_SIZE,
				  3ULL | ((uint64_t)GL2_PT_RANGE_SET << GL2_PT_RANGE_MODE_SHIFT),
				  &aux) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 8U);
	for (uint32_t i = 0; i < 8U; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_d0 + i]) == 1U);

	/* CHPROT toggling AP_RO + clearing AF across 8 writable user slots */
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), r_start_cnt,
				  GL2_PTE_AF, GL2_PTE_AP_RO,
				  3ULL | ((uint64_t)GL2_PT_RANGE_CHPROT << GL2_PT_RANGE_MODE_SHIFT),
				  &aux) == GL2_PT_OK);
	assert((aux >> GL2_PT_RANGE_ACC_CNT_SHIFT) == 8ULL);
	for (uint32_t i = 0; i < 8U; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_d0 + i]) == 1U);

	/* CHPROT rollback when slot 15 is KERNEL_EXEC RO and clear_mask clears AP_RO */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 15,
				  mk_l3_pte(pfn_pa(pfn_kexec), PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), r_start_cnt,
				  GL2_PTE_AP_RO, 0ULL,
				  3ULL | ((uint64_t)GL2_PT_RANGE_CHPROT << GL2_PT_RANGE_MODE_SHIFT),
				  &aux) == GL2_PT_ERR_ACCES);
	assert(aux == 5ULL);
	for (uint32_t i = 0; i < 8U; i++) {
		if (i != 5U)
			assert(gl2_fr_ref_cnt(env.frames[pfn_d0 + i]) == 1U);
	}
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 15,
				  mk_l3_pte(pfn_pa(pfn_d0 + 5U), PTE_SLOT7_URW), 3) == GL2_PT_OK);

	/* Stage-2 CHPROT DBM/S2PTE_WRITE round-trip (RW -> RO -> RW -> clear) */
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_s2_l3), 0ULL | (4ULL << 32),
				  s2_rw, GL2_PT_PAGE_SIZE,
				  3ULL | ((uint64_t)GL2_PT_RANGE_SET << GL2_PT_RANGE_MODE_SHIFT),
				  &aux) == GL2_PT_OK);
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_s2_l3), 0ULL | (4ULL << 32),
				  GL2_S2PTE_WRITE | GL2_PTE_DBM, 0ULL,
				  3ULL | ((uint64_t)GL2_PT_RANGE_CHPROT << GL2_PT_RANGE_MODE_SHIFT),
				  &aux) == GL2_PT_OK);
	for (uint32_t i = 0; i < 4U; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_d0 + i]) == 1U); /* only S1 holds ref */
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_s2_l3), 0ULL | (4ULL << 32),
				  0ULL, GL2_S2PTE_WRITE | GL2_PTE_DBM,
				  3ULL | ((uint64_t)GL2_PT_RANGE_CHPROT << GL2_PT_RANGE_MODE_SHIFT),
				  &aux) == GL2_PT_OK);
	for (uint32_t i = 0; i < 4U; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_d0 + i]) == 2U); /* S1 + S2 */
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_s2_l3), 0ULL | (4ULL << 32),
				  0, 0,
				  3ULL | ((uint64_t)GL2_PT_RANGE_CLEAR << GL2_PT_RANGE_MODE_SHIFT),
				  &aux) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_s2_l3]) == 0U);

	/* Install swap entry at slot 18, leave 19..21 zero, CLEAR 10..21 */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 18, 0x123400ULL, 3) == GL2_PT_OK);
	assert(gl2_pt_write_range(&env.pt, 0, pfn_pa(pfn_l3), 10ULL | (12ULL << 32), 0, 0,
				  3ULL | ((uint64_t)GL2_PT_RANGE_CLEAR << GL2_PT_RANGE_MODE_SHIFT),
				  &aux) == GL2_PT_OK);
	assert((aux >> GL2_PT_RANGE_ACC_CNT_SHIFT) == 8ULL);
	assert(pfn_va(&env, pfn_l3)[18] == 0ULL);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 0U);
	for (uint32_t i = 0; i < 8U; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_d0 + i]) == 0U);

	/* --- Part 3: Abort cleanup flushes pending deferred valid_cnt deltas --- */
	env.frames[pfn_l3] |= GL2_FR_PT_LOCK;
	env.frames[pfn_s2_l3] |= GL2_FR_PT_LOCK;
	/* Give pfn_s2_l3 an initial valid_cnt of 5 and simulate -2 clear before abort */
	env.frames[pfn_s2_l3] += (5ULL << GL2_FR_VALID_SHIFT);
	env.pt.cpus[0].held_pfns[0] = pfn_l3;
	env.pt.cpus[0].held_valid_deltas[0] = 4;
	env.pt.cpus[0].held_pfns[1] = pfn_s2_l3;
	env.pt.cpus[0].held_valid_deltas[1] = -2;
	env.pt.cpus[0].held_lock_bits = GL2_FR_PT_LOCK;
	env.pt.cpus[0].held_lock_count = 2U;

	gl2_pt_abort_cleanup(&env.pt, 0);
	assert((env.frames[pfn_l3] & GL2_FR_PT_LOCK) == 0ULL);
	assert((env.frames[pfn_s2_l3] & GL2_FR_PT_LOCK) == 0ULL);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 4U);
	assert(gl2_fr_valid_cnt(env.frames[pfn_s2_l3]) == 3U);
	assert(env.pt.cpus[0].held_valid_deltas[0] == 0);
	assert(env.pt.cpus[0].held_valid_deltas[1] == 0);

	env_destroy(&env);
}

struct wide_ref_worker_arg {
	struct gl2_pt_state *pt;
	uint32_t cpu_id;
	uint64_t l3_pa;
	uint64_t target_pa;
	uint32_t iters;
};

static void *wide_ref_worker(void *opaque)
{
	struct wide_ref_worker_arg *w = (struct wide_ref_worker_arg *)opaque;
	uint64_t pte_uro = mk_l3_pte(w->target_pa, PTE_SLOT15_URO);
	uint64_t pte_urw = mk_l3_pte(w->target_pa, PTE_SLOT7_URW);

	for (uint32_t i = 0; i < w->iters; i++) {
		/* Map 4 slots (+4), unmap 2 (-2), map 2 (+2), unmap 4 (-4): net 0 */
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 0, pte_uro, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 1, pte_urw, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 2, pte_uro, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 3, pte_urw, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 0, 0, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 2, 0, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 4, pte_uro, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 5, pte_urw, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 1, 0, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 3, 0, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 4, 0, 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(w->pt, w->cpu_id, w->l3_pa, 5, 0, 3) == GL2_PT_OK);
		if ((i & 0x3FU) == 0U) {
			/* Retype MUST stay refused while high-bit ref_cnt > 0 */
			assert(gl2_pt_retype(w->pt, w->cpu_id, w->target_pa,
					     GL2_PT_FRAME_PT, 3, 0) == GL2_PT_ERR_BUSY);
		}
	}
	return NULL;
}

static void test_wide_ordinary_refcnt(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_kroot = 40;
	const uint64_t pfn_kl3 = 41;
	const uint64_t pfn_ul2 = 42;
	const uint64_t pfn_ul3 = 43;
	const uint64_t pfn_s2l2 = 44;
	const uint64_t pfn_s2l3 = 45;
	const uint64_t pfn_u4l2 = 46;
	const uint64_t pfn_u4l3 = 47;
	const uint64_t pfn_ord = 50;
	const uint64_t pfn_kexec = 51;
	const uint64_t pfn_worker_l3[4] = { 60, 61, 62, 63 };

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ul2), GL2_PT_FRAME_PT, 2, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ul3), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2l2), GL2_PT_FRAME_S2_PT, 2, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2l3), GL2_PT_FRAME_S2_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u4l2), GL2_PT_FRAME_USER_4K_PT, 2, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u4l3), GL2_PT_FRAME_USER_4K_PT, 3, 0) ==
	       GL2_PT_OK);
	for (uint32_t c = 0; c < 4U; c++) {
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_worker_l3[c]),
				     GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	}

	struct scan_cfg scan = { 0 };

	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_kexec), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);

	/* 1) ORDINARY counts above 2^25 (and across 2^32) via Stage-1 URO and Stage-2 writable */
	assert(gl2_fr_ref_max(GL2_PT_FRAME_ORDINARY) == GL2_FR_WIDE_REF_MAX);
	assert(gl2_fr_ref_max(GL2_PT_FRAME_KERNEL_EXEC) == GL2_FR_WIDE_REF_MAX);

	env.frames[pfn_ord] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false,
					  GL2_FR_REF_MAX, 0, 0);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == GL2_FR_REF_MAX);
	assert(gl2_fr_valid_cnt(env.frames[pfn_ord]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_ord]) == 0U);
	assert(!gl2_fr_is_frozen(env.frames[pfn_ord]));

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_ul3), 0,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT15_URO), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == GL2_FR_REF_MAX + 1ULL); /* 2^25 */
	assert(gl2_fr_valid_cnt(env.frames[pfn_ord]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_ord]) == 0U);

	/* Stage-2 writable acquire must also preserve and increment wide ref_cnt above 2^25 */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 0,
				  mk_s2_l3_pte(pfn_pa(pfn_ord), true, true, false), 3) ==
	       GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == GL2_FR_REF_MAX + 2ULL);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_ul3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == GL2_FR_REF_MAX);

	/* Cross 2^32 boundary: zero 32-bit truncation in Stage-1 or Stage-2 */
	env.frames[pfn_ord] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false,
					  0xFFFFFFFFULL, 0, 0);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_ul3), 0,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT15_URO), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0x100000000ULL);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 0,
				  mk_s2_l3_pte(pfn_pa(pfn_ord), true, true, false), 3) ==
	       GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0x100000001ULL);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_ul3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0xFFFFFFFFULL);

	/* Exact 53-bit ceiling still refuses with -EOVERFLOW without wrapping */
	env.frames[pfn_ord] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false,
					  GL2_FR_WIDE_REF_MAX, 0, 0);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_ul3), 0,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT15_URO), 3) ==
	       GL2_PT_ERR_OVERFLOW);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 0,
				  mk_s2_l3_pte(pfn_pa(pfn_ord), true, true, false), 3) ==
	       GL2_PT_ERR_OVERFLOW);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == GL2_FR_WIDE_REF_MAX);

	/* KERNEL_EXEC also supports wide ref_cnt above 2^25 */
	env.frames[pfn_kexec] = gl2_fr_make(GL2_PT_FRAME_KERNEL_EXEC, 0, 0, false,
					    GL2_FR_REF_MAX, 0, 0);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pfn_pa(pfn_kexec), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_kexec]) == GL2_FR_REF_MAX + 1ULL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kexec), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_kexec]) == GL2_FR_REF_MAX);
	env.frames[pfn_kexec] = gl2_fr_make(GL2_PT_FRAME_KERNEL_EXEC, 0, 0, false, 0, 0, 0);

	/* 2) Retype refused whenever any bit of the 53-bit ref_cnt is non-zero */
	const uint64_t high_only_refs[] = { 1ULL << 25, 1ULL << 32, 1ULL << 52 };

	for (size_t i = 0; i < sizeof(high_only_refs) / sizeof(high_only_refs[0]); i++) {
		env.frames[pfn_ord] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false,
						  high_only_refs[i], 0, 0);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) ==
		       GL2_PT_ERR_BUSY);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_USER_4K_PT, 3, 0) ==
		       GL2_PT_ERR_BUSY);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_S2_PT, 3, 0) ==
		       GL2_PT_ERR_BUSY);
		assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_ord), 1, 0,
					   test_exec_scanner, &scan, NULL) == GL2_PT_ERR_BUSY);
	}

	/* 3) Concurrent mixed inc/dec across 4 threads crossing 2^32 stays exact */
	const uint64_t seed_ref = 0xFFFFFFF0ULL;

	env.frames[pfn_ord] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, seed_ref, 0, 0);
	pthread_t tids[4];
	struct wide_ref_worker_arg wargs[4];

	for (uint32_t c = 0; c < 4U; c++) {
		wargs[c] = (struct wide_ref_worker_arg){
			.pt = &env.pt,
			.cpu_id = c,
			.l3_pa = pfn_pa(pfn_worker_l3[c]),
			.target_pa = pfn_pa(pfn_ord),
			.iters = 1000U,
		};
		assert(pthread_create(&tids[c], NULL, wide_ref_worker, &wargs[c]) == 0);
	}
	for (uint32_t c = 0; c < 4U; c++)
		assert(pthread_join(tids[c], NULL) == 0);

	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == seed_ref);
	assert((env.frames[pfn_ord] & 0x7FFULL) == GL2_PT_FRAME_ORDINARY);

	/* Return count to 0 via live map/unmap and verify retype succeeds only at 0 */
	env.frames[pfn_ord] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 0, 0, 0);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_ul3), 0,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT15_URO), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 1ULL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_ul3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0ULL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);

	/* 4) Narrow-layout PT types remain completely unaffected (25-bit PT/S2_PT, 14-bit 4K) */
	assert(gl2_fr_ref_max(GL2_PT_FRAME_PT) == GL2_FR_REF_MAX);
	assert(gl2_fr_ref_max(GL2_PT_FRAME_S2_PT) == GL2_FR_REF_MAX);
	assert(gl2_fr_ref_max(GL2_PT_FRAME_USER_64K_PT) == GL2_FR_REF_MAX);
	assert(gl2_fr_ref_max(GL2_PT_FRAME_USER_4K_PT) == GL2_FR_4K_REF_MAX);

	env.frames[pfn_ul3] = gl2_fr_make(GL2_PT_FRAME_PT, 3, GL2_PT_ROOT_USER, false,
					  GL2_FR_REF_MAX, 5U, 2U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ul3]) == GL2_FR_REF_MAX);
	assert(gl2_fr_valid_cnt(env.frames[pfn_ul3]) == 5U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_ul3]) == 2U);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_ul2), 0,
				  mk_table_pte(pfn_pa(pfn_ul3)), 2) == GL2_PT_ERR_OVERFLOW);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ul3]) == GL2_FR_REF_MAX);
	assert(gl2_fr_valid_cnt(env.frames[pfn_ul3]) == 5U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_ul3]) == 2U);

	env.frames[pfn_s2l3] = gl2_fr_make(GL2_PT_FRAME_S2_PT, 3, 0, false,
					   GL2_FR_REF_MAX, 7U, 3U);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l2), 0,
				  mk_table_pte(pfn_pa(pfn_s2l3)), 2) == GL2_PT_ERR_OVERFLOW);
	assert(gl2_fr_ref_cnt(env.frames[pfn_s2l3]) == GL2_FR_REF_MAX);
	assert(gl2_fr_valid_cnt(env.frames[pfn_s2l3]) == 7U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2l3]) == 3U);

	/* 4K user PT keeps 14-bit ref_cnt + intact sub_meta/valid_cnt/aux_cnt */
	uint64_t fr4k = env.frames[pfn_u4l3];

	fr4k = (fr4k & ~(GL2_FR_VALID_MASK | GL2_FR_AUX_MASK)) |
	       (9ULL << GL2_FR_VALID_SHIFT) | (4ULL << GL2_FR_AUX_SHIFT);
	fr4k = gl2_fr_with_ref_cnt(fr4k, GL2_FR_4K_REF_MAX);
	env.frames[pfn_u4l3] = fr4k;
	assert(gl2_fr_ref_cnt(env.frames[pfn_u4l3]) == GL2_FR_4K_REF_MAX);
	assert(gl2_fr_valid_cnt(env.frames[pfn_u4l3]) == 9U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u4l3]) == 4U);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_u4l2), 0,
				  mk_table_pte(pfn_pa(pfn_u4l3)), 2) == GL2_PT_ERR_OVERFLOW);
	assert(env.frames[pfn_u4l3] == fr4k);

	env_destroy(&env);
}

static uint64_t mk_dart2_pte(uint64_t pa)
{
	return ((pa >> 4) & 0x0000003FFFFFFC00ULL) | 1ULL;
}

static uint64_t mk_dart1_pte(uint64_t pa)
{
	return (pa & 0x0000000FFFFFF000ULL) | 1ULL;
}

static void test_inv_add(struct gl2_pt_state *pt, uint64_t pa, uint64_t size,
			 uint16_t kind, uint16_t flags, bool unmediated)
{
	uint32_t saved_active = pt->active;
	uint32_t saved_sealed = pt->dma.inventory_sealed;

	pt->active = 0U;
	pt->dma.inventory_sealed = 0U;
	assert(gl2_pt_dma_inventory_add(pt, pa, size, kind, flags, unmediated) == 0);
	pt->dma.inventory_sealed = saved_sealed;
	pt->active = saved_active;
}

static void test_uat_inv_add_ex(struct gl2_pt_state *pt, uint64_t pa,
				uint64_t size, uint8_t role, uint8_t sec_root)
{
	uint32_t saved_active = pt->active;
	uint32_t saved_sealed = pt->dma.inventory_sealed;

	pt->active = 0U;
	pt->dma.inventory_sealed = 0U;
	if (pt->dma.uat.inv_oas_bits == 0U)
		assert(gl2_pt_dma_uat_set_oas(pt, 42U) == 0);
	assert(gl2_pt_dma_uat_inventory_add_ex(pt, pa, size, role, sec_root) == 0);
	pt->dma.inventory_sealed = saved_sealed;
	pt->active = saved_active;
}

static void test_uat_inv_add(struct gl2_pt_state *pt, uint64_t pa,
			     uint64_t size, uint8_t role)
{
	test_uat_inv_add_ex(pt, pa, size, role, 0U);
}

static void test_uat_mmio_add(struct gl2_pt_state *pt, uint64_t pa, uint64_t size)
{
	uint32_t saved_active = pt->active;
	uint32_t saved_sealed = pt->dma.inventory_sealed;

	pt->active = 0U;
	pt->dma.inventory_sealed = 0U;
	assert(gl2_pt_dma_uat_mmio_add(pt, pa, size) == 0);
	pt->dma.inventory_sealed = saved_sealed;
	pt->active = saved_active;
}

static void test_nvmmu_status_add(struct gl2_pt_state *pt, uint64_t nvmmu_pa,
				  uint64_t status_pa)
{
	uint32_t saved_active = pt->active;
	uint32_t saved_sealed = pt->dma.inventory_sealed;

	pt->active = 0U;
	pt->dma.inventory_sealed = 0U;
	assert(gl2_pt_dma_nvmmu_status_add(pt, nvmmu_pa, status_pa) == 0);
	pt->dma.inventory_sealed = saved_sealed;
	pt->active = saved_active;
}

static void test_dma_isolation_dart_and_sart(void)
{
	struct test_env env;
	uint64_t feat = 0, val = 0, actual = 0, fail_idx = 0;

	/* 1. FULL mode advertises DMA_DART & DMA_SART features and DMA caps */
	env_init(&env);
	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1 | GL2_PT_FEAT_LOCKED_EL0, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & (GL2_PT_FEAT_DMA_DART | GL2_PT_FEAT_DMA_SART)) ==
	       (GL2_PT_FEAT_DMA_DART | GL2_PT_FEAT_DMA_SART));
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_DMA_MMIO, &val) == GL2_PT_OK &&
	       val == GL2_PT_MAX_DMA_MMIO);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_DMA_MMIO_COUNT, &val) == GL2_PT_OK &&
	       val == 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_DMA_TTBR_PINS, &val) == GL2_PT_OK &&
	       val == GL2_PT_MAX_DMA_TTBR_PINS);

	/* Build a 4-level kernel Stage-1 tree to map simulated DART/SART MMIO in TTBR1 */
	const uint64_t pfn_kl0 = 300;
	const uint64_t pfn_kl1 = 301;
	const uint64_t pfn_kl2 = 302;
	const uint64_t pfn_kl3 = 303;
	const uint64_t pfn_s2l1 = 304;
	const uint64_t pfn_s2l2 = 305;
	const uint64_t pfn_s2l3 = 306;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kl0);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2l1), GL2_PT_FRAME_S2_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2l2), GL2_PT_FRAME_S2_PT, 2, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2l3), GL2_PT_FRAME_S2_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l1), 0, mk_table_pte(pfn_pa(pfn_s2l2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l2), 0, mk_table_pte(pfn_pa(pfn_s2l3)), 2) == GL2_PT_OK);

	/* 2. DART_PT promotion/demotion rules (zero check, level/flags, busy refs, Stage-1/2 RO) */
	const uint64_t pfn_d2_l1 = 310;
	const uint64_t pfn_d2_l2 = 311;
	const uint64_t pfn_d2_l3 = 312;
	const uint64_t pfn_d2_root2 = 313;
	const uint64_t pfn_d1_l2 = 314;
	const uint64_t pfn_d1_l3 = 315;
	const uint64_t pfn_dirty = 316;
	const uint64_t pfn_busy = 317;
	const uint64_t pfn_mon = 350; /* 345..349 are clean ORDINARY pages before pfn_mon */
	const uint64_t pfn_dma_buf = 320; /* 16 contiguous ORDINARY frames: 320..335 */

	assert(gl2_pt_mark_monitor_range(&env.pt, pfn_pa(pfn_mon), GL2_PT_PAGE_SIZE) == GL2_PT_OK);

	/* Non-zero page refused */
	((uint64_t *)pfn_va(&env, pfn_dirty))[42] = 0x1234ULL;
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dirty), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_ERR_INVAL);
	((uint64_t *)pfn_va(&env, pfn_dirty))[42] = 0ULL;

	/* Invalid level/flags refused */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l1), GL2_PT_FRAME_DART_PT, 0,
			     GL2_PT_RETYPE_DART2) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l3), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l1), GL2_PT_FRAME_DART_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_mon), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_ERR_ACCES);

	/* Stage-1 writable ref blocks promotion to DART_PT */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 50,
				  mk_l3_pte(pfn_pa(pfn_busy), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_busy), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 50, 0, 3) == GL2_PT_OK);

	/* Promote valid DART2 (3-table hierarchy + alternate root) and DART1 (2-table) hierarchies */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l1), GL2_PT_FRAME_DART_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l2), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l3), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_root2), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d1_l2), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d1_l3), GL2_PT_FRAME_DART_PT, 3,
			     0) == GL2_PT_OK);

	/* DART_PT cannot be mapped writable or exec in Stage-1 or writable in Stage-2 */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 51,
				  mk_l3_pte(pfn_pa(pfn_d2_l3), PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 51,
				  mk_l3_pte(pfn_pa(pfn_d2_l3), PTE_SLOT10_KRX), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 51,
				  mk_l3_pte(pfn_pa(pfn_d2_l3), PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 1,
				  mk_l3_pte(pfn_pa(pfn_d2_l3), GL2_S2PTE_READ | GL2_S2PTE_WRITE), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 1,
				  mk_l3_pte(pfn_pa(pfn_d2_l3), GL2_S2PTE_READ), 3) == GL2_PT_OK);

	/* 3. DART branch linking, CMPXCHG race, and leaf validation */
	/* Reject linking non-DART_PT, wrong level, or wrong DART1/DART2 format */
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l1), 0,
					   mk_dart2_pte(pfn_pa(pfn_dma_buf)), 1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l1), 0,
					   mk_dart2_pte(pfn_pa(pfn_d2_l3)), 1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l1), 0,
					   mk_dart2_pte(pfn_pa(pfn_d1_l2)), 1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l1), 0,
					   mk_dart2_pte(pfn_pa(pfn_kl1)), 1) == GL2_PT_ERR_ACCES);

	/* Valid CMPXCHG branch install: L1 -> L2 -> L3 (rejects linking an IS_ROOT table as child) */
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l1), 0,
					   mk_dart2_pte(pfn_pa(pfn_d2_root2)), 1) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_d2_l1), 0, 0ULL,
					     mk_dart2_pte(pfn_pa(pfn_d2_l2)), 1, &actual) == GL2_PT_OK);
	assert(actual == 0ULL);
	assert((gl2_fr_ref_cnt(env.frames[pfn_d2_l2]) & 1U) == 1U);
	assert(gl2_fr_valid_cnt(env.frames[pfn_d2_l1]) == 1U);

	/* Stale expected_old returns AGAIN with actual value and zero refcount leak */
	assert(gl2_pt_dma_dart_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_d2_l1), 0, 0ULL,
					     mk_dart2_pte(pfn_pa(pfn_d2_root2)), 1, &actual) == GL2_PT_ERR_AGAIN);
	assert(actual == mk_dart2_pte(pfn_pa(pfn_d2_l2)));
	assert(gl2_fr_ref_cnt(env.frames[pfn_d2_root2]) == 0U);
	assert((gl2_fr_ref_cnt(env.frames[pfn_d2_l2]) & 1U) == 1U);

	assert(gl2_pt_dma_dart_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_d2_l2), 3, 0ULL,
					     mk_dart2_pte(pfn_pa(pfn_d2_l3)), 2, &actual) == GL2_PT_OK);
	assert((gl2_fr_ref_cnt(env.frames[pfn_d2_l3]) & 1U) == 1U);

	/* Leaf table rejects MONITOR, PT, S2_PT, DART_PT, and non-RAM without MMIO flag */
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 0,
					   mk_dart2_pte(pfn_pa(pfn_mon)), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 0,
					   mk_dart2_pte(pfn_pa(pfn_kl0)), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 0,
					   mk_dart2_pte(pfn_pa(pfn_s2l1)), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 0,
					   mk_dart2_pte(pfn_pa(pfn_d2_l2)), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 0,
					   mk_dart2_pte(0x381204000ULL), 3) == GL2_PT_ERR_ACCES);

	/* Non-RAM MMIO refused even with F_MMIO unless in sealed leaf_mmio[] */
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 100,
					   mk_dart2_pte(0x381204000ULL),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	env.pt.dma.leaf_mmio[0].pa_base = 0x381204000ULL;
	env.pt.dma.leaf_mmio[0].size = GL2_PT_PAGE_SIZE;
	env.pt.dma.leaf_mmio_count = 1U;
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 100,
					   mk_dart2_pte(0x381204000ULL),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 100,
					   0ULL, 3) == GL2_PT_OK);
	env.pt.dma.leaf_mmio_count = 0U;

	/* 4. DART_WRITE_RANGE (SET, all-or-nothing rollback, CLEAR) */
	/* Rollback test: place MONITOR page inside range -> entry 5 fails, refs 0..4 rolled back */
	assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_d2_l3),
					   (0ULL) | (16ULL << 32),
					   mk_dart2_pte(pfn_pa(pfn_mon - 5)),
					   GL2_PT_PAGE_SIZE, GL2_PT_DART_RANGE_SET,
					   &fail_idx) == GL2_PT_ERR_ACCES);
	assert(fail_idx == 5ULL);
	assert(gl2_fr_valid_cnt(env.frames[pfn_d2_l3]) == 0U);
	for (uint64_t i = 0; i < 5; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_mon - 5 + i]) == 0U);

	/* Valid 16-page contiguous SET maps all 16 ORDINARY pages and pins them against RETYPE */
	assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_d2_l3),
					   (16ULL) | (16ULL << 32),
					   mk_dart2_pte(pfn_pa(pfn_dma_buf)),
					   GL2_PT_PAGE_SIZE, GL2_PT_DART_RANGE_SET,
					   &fail_idx) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_d2_l3]) == 16U);
	for (uint64_t i = 0; i < 16; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_dma_buf + i]) == 1U);
	/* DMA-mapped ORDINARY page cannot be promoted to PT or DART_PT while live! */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dma_buf + 3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dma_buf + 3), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_ERR_BUSY);

	/* CLEAR drops valid_cnt and releases all 16 leaf refcounts */
	assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_d2_l3),
					   (16ULL) | (16ULL << 32), 0ULL, 0ULL,
					   GL2_PT_DART_RANGE_CLEAR, &fail_idx) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_d2_l3]) == 0U);
	for (uint64_t i = 0; i < 16; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_dma_buf + i]) == 0U);

	/* DART1 (16 KiB step) branch link + leaf range SET/CLEAR + teardown */
	assert(gl2_pt_dma_dart_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_d1_l2), 1, 0ULL,
					     mk_dart1_pte(pfn_pa(pfn_d1_l3)), 2, &actual) == GL2_PT_OK);
	assert((gl2_fr_ref_cnt(env.frames[pfn_d1_l3]) & 1U) == 1U);
	assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_d1_l3),
					   (0ULL) | (4ULL << 32),
					   mk_dart1_pte(pfn_pa(pfn_dma_buf)),
					   GL2_PT_PAGE_SIZE, GL2_PT_DART_RANGE_SET,
					   &fail_idx) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_d1_l3]) == 4U);
	for (uint64_t i = 0; i < 4; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_dma_buf + i]) == 1U);
	assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_d1_l3),
					   (0ULL) | (4ULL << 32), 0ULL, 0ULL,
					   GL2_PT_DART_RANGE_CLEAR, &fail_idx) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_d1_l3]) == 0U);
	for (uint64_t i = 0; i < 4; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_dma_buf + i]) == 0U);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d1_l2), 1, 0ULL, 2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d1_l3), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

	/* 5. DART & SART MMIO registration + Stage-1/Stage-2 lockdown + real VA walk mediation */
	const uint64_t dart2_pa = 0x235004000ULL;
	const uint64_t dart1_pa = 0x235008000ULL;
	const uint64_t sart4_pa = 0x23500C000ULL;
	const uint64_t sart2_pa = 0x235010000ULL;
	const uint64_t dart_t6000_pa = 0x235014000ULL;
	const uint64_t dart_usb4_pa = 0x235018000ULL;
	const uint64_t mmio_va_base = 0xFFFF000000000000ULL; /* L0[0]->L1[0]->L2[0]->L3[idx] */

	env.mmio_bank_base[0] = dart2_pa;
	env.mmio_bank_base[1] = dart1_pa;
	env.mmio_bank_base[2] = sart4_pa;
	env.mmio_bank_base[3] = sart2_pa;
	env.mmio_bank_base[4] = dart_t6000_pa;
	env.mmio_bank_base[5] = dart_usb4_pa;

	/* Reject RAM overlap, unaligned, or bad/conflicting flags */
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, pfn_pa(pfn_dma_buf),
					     GL2_PT_PAGE_SIZE, GL2_PT_DART_MMIO_F_T8110) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart2_pa + 0x1000ULL,
					     GL2_PT_PAGE_SIZE, GL2_PT_DART_MMIO_F_T8110) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart_usb4_pa, GL2_PT_PAGE_SIZE,
					     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_T8020_USB4) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, sart4_pa, GL2_PT_PAGE_SIZE,
					     GL2_PT_SART_MMIO_F_V3 | GL2_PT_SART_MMIO_F_V4) == GL2_PT_ERR_INVAL);

	test_inv_add(&env.pt, dart2_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART,
		     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false);
	test_inv_add(&env.pt, dart1_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART, 0U, false);
	test_inv_add(&env.pt, sart4_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_SART,
		     GL2_PT_SART_MMIO_F_V4, false);
	test_inv_add(&env.pt, sart2_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_SART,
		     GL2_PT_SART_MMIO_F_V2, false);
	test_inv_add(&env.pt, dart_t6000_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART,
		     GL2_PT_DART_MMIO_F_DART2_FMT, false);
	test_inv_add(&env.pt, dart_usb4_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART,
		     GL2_PT_DART_MMIO_F_T8020_USB4, false);

	env.mmio_bank_base[0] = dart2_pa;
	env.mmio_bank_regs[0][0x08 >> 2] = 0x0200U; /* pre-V2 T8110 PARAMS3 */
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart2_pa, GL2_PT_PAGE_SIZE,
					     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);
	/* Idempotent re-register OK; mismatched kind/flags ACCES */
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart2_pa, GL2_PT_PAGE_SIZE,
					     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart2_pa, GL2_PT_PAGE_SIZE,
					     0ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, dart2_pa, GL2_PT_PAGE_SIZE,
					     GL2_PT_SART_MMIO_F_V4) == GL2_PT_ERR_ACCES);

	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart1_pa, GL2_PT_PAGE_SIZE, 0ULL) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, sart4_pa, GL2_PT_PAGE_SIZE,
					     GL2_PT_SART_MMIO_F_V4) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, sart2_pa, GL2_PT_PAGE_SIZE,
					     GL2_PT_SART_MMIO_F_V2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart_t6000_pa, GL2_PT_PAGE_SIZE,
					     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart_usb4_pa, GL2_PT_PAGE_SIZE,
					     GL2_PT_DART_MMIO_F_T8020_USB4) == GL2_PT_OK);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_DMA_MMIO_COUNT, &val) == GL2_PT_OK && val == 6ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_DMA_MMIO, &val) == GL2_PT_OK && val == GL2_PT_MAX_DMA_MMIO);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_DMA_TLBI_PINS, &val) == GL2_PT_OK && val == GL2_PT_MAX_DMA_TLBI_PINS);

	/* DART leaf with MMIO flag CANNOT map a registered DART/SART control window! */
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 101,
					   mk_dart2_pte(dart2_pa),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 101,
					   mk_dart2_pte(sart4_pa),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);

	/* Stage-1 writable & Stage-2 (RO or RW) mappings of registered DART/SART MMIO rejected */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(dart2_pa, PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 2,
				  mk_l3_pte(sart4_pa, PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 2,
				  mk_l3_pte(dart2_pa, GL2_S2PTE_READ), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 2,
				  mk_l3_pte(sart4_pa, GL2_S2PTE_READ | GL2_S2PTE_WRITE), 3) == GL2_PT_ERR_ACCES);

	/* Slot 8 (G:RW, N:RO) is rejected on registered MMIO; map with Slot 11 (G:R, N:RO) */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(dart2_pa, PTE_SLOT8_KRO_GLRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(dart2_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(dart1_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 2,
				  mk_l3_pte(sart4_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 3,
				  mk_l3_pte(sart2_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 5,
				  mk_l3_pte(dart_t6000_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 6,
				  mk_l3_pte(dart_usb4_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);

	uint64_t dart2_va = mmio_va_base + (0ULL << GL2_PT_PAGE_SHIFT);
	uint64_t dart1_va = mmio_va_base + (1ULL << GL2_PT_PAGE_SHIFT);
	uint64_t sart4_va = mmio_va_base + (2ULL << GL2_PT_PAGE_SHIFT);
	uint64_t sart2_va = mmio_va_base + (3ULL << GL2_PT_PAGE_SHIFT);
	uint64_t dart_t6000_va = mmio_va_base + (5ULL << GL2_PT_PAGE_SHIFT);
	uint64_t dart_usb4_va = mmio_va_base + (6ULL << GL2_PT_PAGE_SHIFT);

	/* Cross-kind (SART VA passed to DART write) refused */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, sart4_va + 0x0ULL, 0x0U, 0) ==
	       GL2_PT_ERR_ACCES);

	/* 6. DART2 MMIO policy: TCR bypass blocked, TTBR requires DART2 root & pins aux_cnt */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1000ULL, 0x2U, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1000ULL, 0x4U, 0) == GL2_PT_ERR_ACCES);
	/* DART1 level-1 (4-level) root is rejected */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(349), GL2_PT_FRAME_DART_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_ERR_INVAL);
	/* Enable 3-level translation first: 4-level root (pfn_d2_l1) must be rejected */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1000ULL, 0x1U, 0) == GL2_PT_OK);
	assert(env.mmio_bank_regs[0][0x1000 >> 2] == 0x1U);

	/* TTBR rejects ORDINARY, non-root DART2, and DART1 root */
	uint32_t bad_ttbr_ord = 1U | ((uint32_t)(pfn_pa(pfn_dma_buf) >> 14) << 2);
	uint32_t bad_ttbr_leaf = 1U | ((uint32_t)(pfn_pa(pfn_d2_l3) >> 14) << 2);
	uint32_t bad_ttbr_d1 = 1U | ((uint32_t)(pfn_pa(pfn_d1_l2) >> 14) << 2);
	uint32_t good_ttbr_d2 = 1U | ((uint32_t)(pfn_pa(pfn_d2_l1) >> 14) << 2);
	uint32_t good_ttbr_d2b = 1U | ((uint32_t)(pfn_pa(pfn_d2_root2) >> 14) << 2);

	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, bad_ttbr_ord, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, bad_ttbr_leaf, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, bad_ttbr_d1, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, good_ttbr_d2, 0) == GL2_PT_ERR_ACCES);

	/* Switch TCR to 4-level (TRANSLATE_EN | FOUR_LEVEL = 0x9) before installing pfn_d2_l1 */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1000ULL, 0x9U, 0) == GL2_PT_OK);
	/* 3-level root (pfn_d2_root2) is rejected while 4-level TCR is active */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, good_ttbr_d2b, 0) == GL2_PT_ERR_ACCES);

	/* Valid TTBR pins aux_cnt == 1; idempotent reprogram (S2R resume) keeps aux_cnt == 1 */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, good_ttbr_d2, 0) == GL2_PT_OK);
	/* Flipping FOUR_LEVEL off while 4-level root is active must be rejected */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1000ULL, 0x1U, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1]) == 1U);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, good_ttbr_d2, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1]) == 1U);

	/*
	 * Stale-IOTLB retype negative test (leaf clear while root is pinned):
	 * Clearing a leaf PTE without a completed DART TLB flush MUST keep the
	 * frame pinned (RETYPE -> PT returns BUSY), and flushing an unrelated
	 * stream, unrelated DART, or a narrow range flush MUST NOT release it.
	 */
	const uint64_t pfn_victim = 345;
	memset(pfn_va(&env, pfn_victim), 0, GL2_PT_PAGE_SIZE);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 200,
					   mk_dart2_pte(pfn_pa(pfn_victim)), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_victim]) == 1U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_victim), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 200, 0ULL, 3) == GL2_PT_OK);
	/* No DART TLB flush yet -> victim MUST stay pinned and refuse PT promotion */
	assert(gl2_fr_ref_cnt(env.frames[pfn_victim]) == 1U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_victim), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
	/* Narrow range flush (BIT(14)) is not in allowlist -> ACCES, pin stays held */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x80ULL,
					    (1U << 8) | (1U << 14) | 0U, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_victim), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
	/* Flushing a different SID (SID 1) MUST NOT drain SID 0's pin */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x80ULL,
					    (1U << 8) | 1U, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_victim), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
	/* Flushing a different DART (dart1) MUST NOT drain dart2's pin */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x34ULL, 1U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x20ULL, 1U << 20, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_victim), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
	/* Completed non-range FLUSH_SID on SID 0 drains pin -> RETYPE succeeds */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_victim]) == 0U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_victim), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_victim), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

	/* Branch clear while root pinned: child DART_PT stays busy until FLUSH_SID completes */
	const uint64_t pfn_d2_l3_tmp = 346;
	memset(pfn_va(&env, pfn_d2_l3_tmp), 0, GL2_PT_PAGE_SIZE);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l3_tmp), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l2), 4,
					   mk_dart2_pte(pfn_pa(pfn_d2_l3_tmp)), 2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l2), 4, 0ULL, 2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l3_tmp), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l3_tmp), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

	/* Clearing a leaf after TTBR clear (ZOMBIE slot) must keep victim pinned until flush */
	const uint64_t pfn_victim_z = 347;
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 201,
					   mk_dart2_pte(pfn_pa(pfn_victim_z)), 3) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1]) == 1U);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 201, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_victim_z]) == 1U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_victim_z), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_victim_z]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1]) == 0U);

	/* Re-arm pfn_d2_l1, replace TTBR with another 4-level root (pfn_d2_l1b), then clear leaf on old tree */
	const uint64_t pfn_d2_l1b = 349;
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l1b), GL2_PT_FRAME_DART_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	uint32_t good_ttbr_d2_l1b = 1U | ((uint32_t)(pfn_pa(pfn_d2_l1b) >> 14) << 2);

	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, good_ttbr_d2, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 201,
					   mk_dart2_pte(pfn_pa(pfn_victim_z)), 3) == GL2_PT_OK);
	/* Replacing TTBR pins new root and keeps old root pinned until SID 0 TLB flush */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, good_ttbr_d2_l1b, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1]) == 1U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1b]) == 1U);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 201, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_victim_z]) == 1U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_victim_z), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_victim_z]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1b]) == 1U);

	/* Wide 53-bit ORDINARY ref_cnt: DART map/unmap preserves counts above 2^32 */
	const uint64_t pfn_wide = 348;
	const uint64_t wide_seed = 0x100000005ULL;
	env.frames[pfn_wide] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, wide_seed, 0, 0);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 202,
					   mk_dart2_pte(pfn_pa(pfn_wide)), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_wide]) == wide_seed + 1ULL);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l3), 202, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_wide]) == wide_seed);
	env.frames[pfn_wide] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 0ULL, 0, 0);
	/* Pinned root cannot be demoted back to ORDINARY */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l1b), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);
	/* Clearing TTBR keeps root pinned until FLUSH_SID completes, then demotion succeeds */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1b]) == 1U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l1b), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_l1b]) == 0U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l1b), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	/* Program TTBR while TCR.TRANSLATE_EN == 0, then verify TCR enables only matching depth */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1000ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, good_ttbr_d2b, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1000ULL, 0x9U, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1000ULL, 0x1U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x1400ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart2_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK);

	/* DART1 TCR bypass blocked; TTBR accepts DART1 root, rejects DART2 root, drains via STREAM_CMD */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x100ULL, 1U << 8, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x100ULL, 1U << 12, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x100ULL, 1U << 7, 0) == GL2_PT_OK);
	uint32_t d1_ttbr_bad = (1U << 31) | (uint32_t)(pfn_pa(pfn_d2_l1) >> 12);
	uint32_t d1_ttbr_ok = (1U << 31) | (uint32_t)(pfn_pa(pfn_d1_l2) >> 12);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x200ULL, d1_ttbr_bad, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x200ULL, d1_ttbr_ok, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d1_l2]) == 1U);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x200ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d1_l2]) == 1U);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x34ULL, 1U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart1_va + 0x20ULL, 1U << 20, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d1_l2]) == 0U);

	/* DART_T6000 (T8020 MMIO layout + DART2 PTE format, 3-level only): rejects DART1 and level-1 DART2 */
	uint32_t t6000_ttbr_l2 = (1U << 31) | (uint32_t)(pfn_pa(pfn_d2_root2) >> 12);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_t6000_va + 0x100ULL, 1U << 8, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_t6000_va + 0x200ULL, d1_ttbr_ok, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_t6000_va + 0x200ULL, d1_ttbr_bad, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_t6000_va + 0x200ULL, t6000_ttbr_l2, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_root2]) == 1U);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_t6000_va + 0x200ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_root2]) == 1U);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_t6000_va + 0x34ULL, 1U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_t6000_va + 0x20ULL, 1U << 20, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d2_root2]) == 0U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_root2), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

	/* T8103-USB4 (64-stream T8020 layout): TCR@0x1FC (SID 63) blocks bypass; TTBR@0x7F0 pins & drains via SEL1 */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_usb4_va + 0x1FCULL, 1U << 8, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_usb4_va + 0x7F0ULL, d1_ttbr_ok, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d1_l2]) == 1U);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_usb4_va + 0x7F0ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d1_l2]) == 1U);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_usb4_va + 0x38ULL, 1U << 31, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, dart_usb4_va + 0x20ULL, 1U << 20, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d1_l2]) == 0U);

	/* 7. SARTv4 & SARTv2 MMIO validation + DMA_CHECK_PA */
	uint32_t p_buf = (uint32_t)(pfn_pa(pfn_dma_buf) >> 12);
	uint32_t p_mon = (uint32_t)(pfn_pa(pfn_mon) >> 12);
	uint32_t sz_4pages = (uint32_t)((4ULL * GL2_PT_PAGE_SIZE) >> 12);

	/* SARTv4: PADDR@0x60, SIZE@0xc0, CONFIG@0x00 */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0x60ULL, p_mon, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0x60ULL, p_buf, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0xC0ULL, sz_4pages, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0x00ULL, 0xFFU, 0) == GL2_PT_OK);
	/* SARTv4 replay order on slot 1: PADDR -> SIZE -> CONFIG (CONFIG while SIZE==0 refused) */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0x04ULL, 0xFFU, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0x64ULL, p_buf, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0xC4ULL, sz_4pages, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0x04ULL, 0xFFU, 0) == GL2_PT_OK);
	/* Expanding SIZE to span into a non-ORDINARY page is rejected */
	uint32_t p_before_mon = (uint32_t)(pfn_pa(pfn_mon - 1) >> 12);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0x68ULL, p_before_mon, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart4_va + 0xC8ULL, sz_4pages, 0) == GL2_PT_ERR_ACCES);

	/* SARTv2: PADDR@0x40, CONFIG@0x00 (flags[31:24] | size[23:0]) */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart2_va + 0x40ULL, p_before_mon, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart2_va + 0x00ULL,
					    (0xFFU << 24) | sz_4pages, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart2_va + 0x40ULL, p_buf, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, sart2_va + 0x00ULL,
					    (0xFFU << 24) | sz_4pages, 0) == GL2_PT_OK);

	/* DMA_CHECK_PA */
	assert(gl2_pt_dma_check_pa(&env.pt, pfn_pa(pfn_dma_buf), 4ULL * GL2_PT_PAGE_SIZE, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_check_pa(&env.pt, pfn_pa(pfn_mon), GL2_PT_PAGE_SIZE, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_check_pa(&env.pt, pfn_pa(pfn_d2_l1), GL2_PT_PAGE_SIZE, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_check_pa(&env.pt, dart2_pa, GL2_PT_PAGE_SIZE, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_check_pa(&env.pt, pfn_pa(pfn_dma_buf), 0ULL, 0) == GL2_PT_ERR_INVAL);

	/* 8. Full DART hierarchy teardown: refuses busy child/parent, succeeds in order */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l3), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l2), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l2), 3, 0ULL, 2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l3), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d2_l1), 0, 0ULL, 1) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l2), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d2_l1), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	env_destroy(&env);

	/* 9. REGS mode: DMA features not advertised and DMA ops return -EOPNOTSUPP */
	env_init_regs(&env);
	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1 | GL2_PT_FEAT_LOCKED_EL0, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & (GL2_PT_FEAT_DMA_DART | GL2_PT_FEAT_DMA_SART)) == 0ULL);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart2_pa, GL2_PT_PAGE_SIZE, 0) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, sart4_pa, GL2_PT_PAGE_SIZE, 0) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_dma_check_pa(&env.pt, pfn_pa(pfn_dma_buf), GL2_PT_PAGE_SIZE, 0) == GL2_PT_ERR_OPNOTSUPP);
	env_destroy(&env);
}

static void test_dma_mon_ttbr0_and_slot8(void)
{
	struct test_env env;

	env_init(&env);

	/* Build a real mon_ttbr0 with pre-allocated DMA MMIO L2+L3 inside synthetic RAM */
	const uint64_t pfn_mt = 5000;
	uint64_t need = gl2_pt_mon_ttbr0_bytes(TEST_RAM_BASE, TEST_RAM_SIZE,
					       gl2_pt_frame_table_bytes(TEST_RAM_SIZE),
					       false);
	assert(need <= (100ULL << GL2_PT_PAGE_SHIFT));
	assert(gl2_pt_build_mon_ttbr0(pfn_va(&env, pfn_mt), pfn_pa(pfn_mt), need,
				      TEST_RAM_BASE, TEST_RAM_SIZE,
				      pfn_pa(6100), gl2_pt_frame_table_bytes(TEST_RAM_SIZE),
				      GL2_PT_MON_PHYS_VA_BASE, GL2_PT_MON_FT_VA_BASE,
				      0ULL) == GL2_PT_OK);
	env.pt.boot.mon_ttbr0_pa = pfn_pa(pfn_mt);
	env.pt.boot.mon_ttbr0_size = need;
	/* Byte 3 = 0x00 (Device-nGnRnE), byte 0 = 0xFF (Normal WB) */
	env.pt.host_mair_el1 = 0xFF044400BB0044FFULL;

	const uint64_t pfn_kl0 = 300, pfn_kl1 = 301, pfn_kl2 = 302, pfn_kl3 = 303;
	const uint64_t pfn_pt = 310, pfn_s2 = 311, pfn_dpt = 312, pfn_ord = 313, pfn_kex = 314;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kl0);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_pt), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2), GL2_PT_FRAME_S2_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dpt), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	env.frames[pfn_kex] = gl2_fr_make(GL2_PT_FRAME_KERNEL_EXEC, 0, 0, false, 1, 0, 0);

	/* Slot 8 (G:RW, N:RO) and Slot 1 (G:RW, N:--) must be rejected on PT, S2_PT, DART_PT, KERNEL_EXEC */
	const uint64_t protected_pfns[] = { pfn_pt, pfn_s2, pfn_dpt, pfn_kex };

	for (size_t i = 0; i < sizeof(protected_pfns) / sizeof(protected_pfns[0]); i++) {
		uint64_t pa = pfn_pa(protected_pfns[i]);

		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 10,
					  mk_l3_pte(pa, PTE_SLOT8_KRO_GLRW), 3) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 10,
					  mk_l3_pte(pa, PTE_SLOT1_GL_RW), 3) == GL2_PT_ERR_ACCES);
	}

	/* Slot 8 on ORDINARY pins ref_cnt (blocking retype to PT) and releases on clear */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 11,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT8_KRO_GLRW), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 1ULL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 11, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0ULL);

	/* Fail closed if MAIR_EL1 has no Device-nGnRnE/nGnRE attribute */
	const uint64_t dart_pa = 0x200000000ULL;

	test_inv_add(&env.pt, dart_pa, 0x8000ULL, GL2_PT_DMA_MMIO_KIND_DART,
		     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false);
	env.pt.host_mair_el1 = 0xFFFFFFFFFFFFFFFFULL;
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart_pa, 0x8000ULL,
					     GL2_PT_DART_MMIO_F_T8110 |
					     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_ERR_IO);
	assert(!(env.pt.dma.mmio[0].state & GL2_DMA_MMIO_S_READY) &&
	       env.pt.dma.mon_mmio_next_slot == 0U);

	/* Byte 2 = 0x00 (Device-nGnRnE), byte 4 = 0x00 -> selects lowest index 2 */
	env.pt.host_mair_el1 = 0xFF0004000044BBFFULL;
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, dart_pa, 0x8000ULL,
					     GL2_PT_DART_MMIO_F_T8110 |
					     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);
	assert(env.pt.dma.mon_mmio_l3_pa != 0ULL);
	assert(env.pt.dma.mon_mmio_next_slot == 2U);

	const uint64_t *l3 = (const uint64_t *)((uintptr_t)env.ram +
						(env.pt.dma.mon_mmio_l3_pa - TEST_RAM_BASE));
	for (uint32_t i = 0; i < 2U; i++) {
		uint64_t pte = l3[i];

		assert((pte & GL2_PTE_VALID) && (pte & GL2_PTE_TYPE_TABLE_PAGE));
		assert((pte & GL2_PTE_OA_MASK) == dart_pa + ((uint64_t)i << GL2_PT_PAGE_SHIFT));
		assert(((pte >> 2) & 7ULL) == 3ULL); /* byte 3 is first 0x00 in 0xFF0004000044BBFF */
		assert(gl2_pt_sprr_slot(pte) == 1U); /* G:RW, N:-- */
	}

	/* Map with Slot 11 (N:RO, G:R) and verify host_mmio_write32 receives mon_va (not TTBR1 VA) */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(dart_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	env.mmio_bank_base[0] = dart_pa;
	uint64_t caller_va = 0xFFFF000000000000ULL;

	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, caller_va + 0x1000ULL, 0x1U, 0) == GL2_PT_OK);
	assert(env.mmio_bank_regs[0][0x1000 >> 2] == 0x1U);

	env_destroy(&env);
}

struct b3_poll_ctx {
	struct test_env *env;
	uint64_t l3_pa;
	uint64_t d1_va;
	uint32_t polls;
	bool inject_dart2_late;
	bool inject_dart1_sel;
};

static uint32_t b3_mmio_read32(uint64_t mon_va, uint64_t pa, void *opaque)
{
	struct b3_poll_ctx *ctx = (struct b3_poll_ctx *)opaque;

	assert(mon_va >= GL2_PT_MON_MMIO_VA_BASE &&
	       mon_va < GL2_PT_MON_MMIO_VA_BASE + GL2_PT_MON_MMIO_SIZE);
	if (ctx->inject_dart2_late && (pa & 0x3FFFULL) == 0x80ULL && ctx->polls == 1U) {
		/* During CPU 0's poll (after snap_seq + write), CPU 1 clears index 1 */
		ctx->polls++;
		assert(gl2_pt_dma_dart_write_entry(&ctx->env->pt, 1, ctx->l3_pa,
						   1, 0ULL, 3) == GL2_PT_OK);
		return 0U;
	}
	if (ctx->inject_dart1_sel && (pa & 0x3FFFULL) == 0x20ULL && ctx->polls == 1U) {
		/* During CPU 0's poll, CPU 1 expands STREAM_SEL0 to include SID 1 */
		ctx->polls++;
		assert(gl2_pt_dma_dart_write_mmio32(&ctx->env->pt, 1,
						    ctx->d1_va + 0x34ULL, 0x3U, 0) == GL2_PT_OK);
		return 0U;
	}
	if ((ctx->inject_dart2_late && (pa & 0x3FFFULL) == 0x80ULL) ||
	    (ctx->inject_dart1_sel && (pa & 0x3FFFULL) == 0x20ULL))
		ctx->polls++;
	return host_mmio_read32(mon_va, pa, ctx->env);
}

static void b3_mmio_write32(uint64_t mon_va, uint64_t pa, uint32_t val, void *opaque)
{
	struct b3_poll_ctx *ctx = (struct b3_poll_ctx *)opaque;

	host_mmio_write32(mon_va, pa, val, ctx->env);
}

static void test_dma_tlbi_seq_and_sel_snapshot(void)
{
	struct test_env env;
	const uint64_t pfn_kl0 = 300, pfn_kl1 = 301, pfn_kl2 = 302, pfn_kl3 = 303;
	const uint64_t pfn_r2 = 310, pfn_l3 = 311, pfn_early = 312, pfn_late = 313;
	const uint64_t pfn_d1_r0 = 320, pfn_d1_r1 = 321;
	const uint64_t d2_pa = 0x210000000ULL, d1_pa = 0x210010000ULL;
	const uint64_t va_base = 0xFFFF000000000000ULL;

	env_init(&env);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kl0);

	test_inv_add(&env.pt, d2_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART,
		     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false);
	test_inv_add(&env.pt, d1_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART, 0U, false);
	env.mmio_bank_base[0] = d2_pa;
	env.mmio_bank_base[1] = d1_pa;
	env.mmio_bank_regs[0][0x08 >> 2] = 0x0200U; /* pre-V2 T8110 PARAMS3 */
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, d2_pa, 0x4000ULL,
					     GL2_PT_DART_MMIO_F_T8110 |
					     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, d1_pa, 0x4000ULL, 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(d2_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(d1_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_r2), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_r2), 0,
					   mk_dart2_pte(pfn_pa(pfn_l3)), 2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
					   mk_dart2_pte(pfn_pa(pfn_early)), 3) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 1,
					   mk_dart2_pte(pfn_pa(pfn_late)), 3) == GL2_PT_OK);

	uint64_t d2_va = va_base, d1_va = va_base + GL2_PT_PAGE_SIZE;
	uint32_t ttbr = 1U | ((uint32_t)(pfn_pa(pfn_r2) >> 14) << 2);

	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x1000ULL, 0x1U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x1400ULL, ttbr, 0) == GL2_PT_OK);

	/* Clear pfn_early BEFORE flush; BUSY=1 rejects overlapping flush with -EAGAIN */
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_early]) == 1ULL);
	env.mmio_bank_regs[0][0x80 >> 2] = (1U << 31);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_ERR_AGAIN);
	env.mmio_bank_regs[0][0x80 >> 2] = 0U;

	struct gl2_pt_host_ops ops = TEST_HOST_OPS;
	struct b3_poll_ctx ctx = {
		.env = &env, .l3_pa = pfn_pa(pfn_l3), .d1_va = d1_va,
		.inject_dart2_late = true,
	};
	ops.mmio_read32 = b3_mmio_read32;
	ops.mmio_write32 = b3_mmio_write32;
	env.pt.host_ops = &ops;
	env.pt.host_opaque = &ctx;

	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK);
	/* pfn_early drained; pfn_late queued during poll MUST remain pinned */
	assert(gl2_fr_ref_cnt(env.frames[pfn_early]) == 0ULL);
	assert(gl2_fr_ref_cnt(env.frames[pfn_late]) == 1ULL);
	ctx.inject_dart2_late = false;
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_late]) == 0ULL);

	/* T8020 STREAM_SELECT snapshot: changing SEL0 mid-poll does not drain SID 1 */
	env.pt.host_ops = &TEST_HOST_OPS;
	env.pt.host_opaque = &env;
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d1_r0), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d1_r1), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x200ULL,
					    (1U << 31) | (uint32_t)(pfn_pa(pfn_d1_r0) >> 12), 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x210ULL,
					    (1U << 31) | (uint32_t)(pfn_pa(pfn_d1_r1) >> 12), 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x200ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x210ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x34ULL, 0x1U, 0) == GL2_PT_OK);

	ctx.polls = 0;
	ctx.inject_dart1_sel = true;
	env.pt.host_ops = &ops;
	env.pt.host_opaque = &ctx;
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x20ULL, 1U << 20, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d1_r0]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_d1_r1]) == 1U);

	env_destroy(&env);
}

static void test_dma_sart_pinning_and_boot_replay(void)
{
	struct test_env env;
	const uint64_t pfn_kl0 = 300, pfn_kl1 = 301, pfn_kl2 = 302, pfn_kl3 = 303;
	const uint64_t pfn_buf = 400, pfn_pt = 402; /* pfn_buf..pfn_buf+1 ordinary, +2 PT */
	const uint64_t s2_pa = 0x220000000ULL, s4_pa = 0x220010000ULL;
	const uint64_t va_base = 0xFFFF000000000000ULL;

	env_init(&env);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kl0);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_pt), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);

	/* Pre-populate SARTv4 entry 0 with a non-RAM bootloader-owned window before registration */
	const uint64_t boot_pa = 0x500000000ULL;
	const uint32_t boot_sz_4k = 8U; /* 32 KiB */
	env.mmio_bank_base[0] = s2_pa;
	env.mmio_bank_base[1] = s4_pa;
	env.mmio_bank_regs[1][0x00 >> 2] = 0xFFU;
	env.mmio_bank_regs[1][0x60 >> 2] = (uint32_t)(boot_pa >> 12);
	env.mmio_bank_regs[1][0xC0 >> 2] = boot_sz_4k;

	test_inv_add(&env.pt, s2_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_SART,
		     GL2_PT_SART_MMIO_F_V2, false);
	test_inv_add(&env.pt, s4_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_SART,
		     GL2_PT_SART_MMIO_F_V4, false);
	assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, s2_pa, 0x4000ULL,
					     GL2_PT_SART_MMIO_F_V2) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, s4_pa, 0x4000ULL,
					     GL2_PT_SART_MMIO_F_V4) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(s2_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(s4_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);

	uint64_t s2_va = va_base, s4_va = va_base + GL2_PT_PAGE_SIZE;

	/* SARTv2: enable 2-page window [pfn_buf, pfn_buf+2) -> pins against retype */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s2_va + 0x40ULL,
					    (uint32_t)(pfn_pa(pfn_buf) >> 12), 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s2_va + 0x00ULL,
					    (0xFFU << 24) | 8U, 0) == GL2_PT_OK); /* 8*4K = 32K */
	/* Pinned frames cannot be retyped to PT or DART_PT */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_buf), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_buf + 1), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_ERR_BUSY);

	/* SARTv2: rewriting PADDR while CONFIG is enabled checks FULL 32 KiB (hits pfn_pt at +1) */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s2_va + 0x40ULL,
					    (uint32_t)(pfn_pa(pfn_buf + 1) >> 12), 0) == GL2_PT_ERR_ACCES);
	/* SARTv2: setting PADDR=0 while CONFIG is enabled must NOT skip validation */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s2_va + 0x40ULL, 0U, 0) == GL2_PT_ERR_ACCES);

	/* Disable entry -> unpins and allows retype */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s2_va + 0x00ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_buf), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_buf), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

	/* SARTv4: exact boot-snapshot replay succeeds (CONFIG=0 -> PADDR -> SIZE -> CONFIG=0xFF) */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0x00ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0x60ULL,
					    (uint32_t)(boot_pa >> 12), 0) == GL2_PT_OK);
	/* Expanding boot entry size by 1 page must be refused immediately */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0xC0ULL,
					    boot_sz_4k + 1U, 0) == GL2_PT_ERR_ACCES);
	/* Exact size succeeds */
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0xC0ULL,
					    boot_sz_4k, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0x00ULL, 0xFFU, 0) == GL2_PT_OK);

	env_destroy(&env);
}

static void test_dma_register_mmio_alias_scan(void)
{
	struct test_env env;
	const uint64_t pfn_kl3 = 303, pfn_s2l3 = 306, pfn_dl3 = 312;
	const uint64_t pa_pre = 0x230000000ULL;
	const uint64_t pa_s1w = 0x230010000ULL;
	const uint64_t pa_s1ro = 0x230020000ULL;
	const uint64_t pa_s2 = 0x230030000ULL;
	const uint64_t pa_dart = 0x230040000ULL;

	/* Pre-ADOPT claim is refused (IO) until ADOPT activates the monitor */
	env_init_pre_activate(&env);
	assert(gl2_pt_dma_inventory_add(&env.pt, pa_pre, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART,
					GL2_PT_DART_MMIO_F_T8110 |
					GL2_PT_DART_MMIO_F_DART2_FMT, false) == 0);
	assert(gl2_pt_set_layout(&env.pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);
	assert(env.pt.active == 0U);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, pa_pre, 0x4000ULL,
					     GL2_PT_DART_MMIO_F_T8110 |
					     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_ERR_IO);
	assert(env.pt.dma.mmio_count == 1U &&
	       (env.pt.dma.mmio[0].state & GL2_DMA_MMIO_S_READY) == 0U);
	env_destroy(&env);

	/* Post-ADOPT claim rejects existing writable S1, any S2, and any DART_PT alias */
	env_init(&env);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2l3), GL2_PT_FRAME_S2_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dl3), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);

	/* Install pre-existing aliases before inserting into boot inventory */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pa_s1w, PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(pa_s1ro, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 0,
				  mk_l3_pte(pa_s2, GL2_S2PTE_READ), 3) == GL2_PT_OK);
	env.pt.dma.leaf_mmio[0].pa_base = pa_dart;
	env.pt.dma.leaf_mmio[0].size = GL2_PT_PAGE_SIZE;
	env.pt.dma.leaf_mmio_count = 1U;
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_dl3), 0,
					   mk_dart2_pte(pa_dart),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_OK);
	env.pt.dma.leaf_mmio_count = 0U;

	test_inv_add(&env.pt, pa_s1w, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART, 0U, false);
	test_inv_add(&env.pt, pa_s1ro, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART, 0U, false);
	test_inv_add(&env.pt, pa_s2, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART, 0U, false);
	test_inv_add(&env.pt, pa_dart, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART, 0U, false);

	/* 1. Pre-existing Stage-1 writable (slot 3) -> BUSY + rollback (not READY) */
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, pa_s1w, 0x4000ULL, 0) == GL2_PT_ERR_BUSY);
	assert(!(env.pt.dma.mmio[0].state & GL2_DMA_MMIO_S_READY) &&
	       env.pt.dma.mon_mmio_next_slot == 0U);
	/* New slot 8 (G:RW, N:RO) mapping of inventoried window is immediately blocked */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pa_s1w, PTE_SLOT8_KRO_GLRW), 3) == GL2_PT_ERR_ACCES);
	/* Clear writable alias -> claim now succeeds */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, pa_s1w, 0x4000ULL, 0) == GL2_PT_OK);
	assert((env.pt.dma.mmio[0].state & GL2_DMA_MMIO_S_READY) != 0U);

	/* 2. Pre-existing Stage-1 RO (slot 11) -> OK */
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, pa_s1ro, 0x4000ULL, 0) == GL2_PT_OK);
	assert((env.pt.dma.mmio[1].state & GL2_DMA_MMIO_S_READY) != 0U);

	/* 3. Pre-existing Stage-2 RO leaf -> BUSY + rollback */
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, pa_s2, 0x4000ULL, 0) == GL2_PT_ERR_BUSY);
	assert(!(env.pt.dma.mmio[2].state & GL2_DMA_MMIO_S_READY) &&
	       env.pt.dma.mon_mmio_next_slot == 2U);

	/* 4. Pre-existing DART_PT MMIO leaf -> BUSY + rollback */
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, pa_dart, 0x4000ULL, 0) == GL2_PT_ERR_BUSY);
	assert(!(env.pt.dma.mmio[3].state & GL2_DMA_MMIO_S_READY) &&
	       env.pt.dma.mon_mmio_next_slot == 2U);

	env_destroy(&env);
}

static void test_dma_remap_and_per_dart_quarantine(void)
{
	struct test_env env;
	const uint64_t pfn_kl0 = 300, pfn_kl1 = 301, pfn_kl2 = 302, pfn_kl3 = 303;
	const uint64_t pfn_ra = 310, pfn_la = 311, pfn_rb = 312, pfn_lb = 313;
	const uint64_t da_pa = 0x240000000ULL, db_pa = 0x240010000ULL;
	const uint64_t va_base = 0xFFFF000000000000ULL;

	env_init(&env);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kl0);

	test_inv_add(&env.pt, da_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART,
		     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false);
	test_inv_add(&env.pt, db_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART,
		     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false);
	env.mmio_bank_base[0] = da_pa;
	env.mmio_bank_base[1] = db_pa;
	env.mmio_bank_regs[0][0x08 >> 2] = 0x0200U;
	env.mmio_bank_regs[1][0x08 >> 2] = 0x0200U;
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, da_pa, 0x4000ULL,
					     GL2_PT_DART_MMIO_F_T8110 |
					     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, db_pa, 0x4000ULL,
					     GL2_PT_DART_MMIO_F_T8110 |
					     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(da_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(db_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ra), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_la), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_rb), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_lb), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_ra), 0,
					   mk_dart2_pte(pfn_pa(pfn_la)), 2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_rb), 0,
					   mk_dart2_pte(pfn_pa(pfn_lb)), 2) == GL2_PT_OK);

	uint64_t da_va = va_base, db_va = va_base + GL2_PT_PAGE_SIZE;

	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, da_va + 0x1000ULL, 0x1U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, da_va + 0x1400ULL,
					    1U | ((uint32_t)(pfn_pa(pfn_ra) >> 14) << 2), 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, db_va + 0x1000ULL, 0x1U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, db_va + 0x1400ULL,
					    1U | ((uint32_t)(pfn_pa(pfn_rb) >> 14) << 2), 0) == GL2_PT_OK);

	/* 1. Fill DART A's per-DART cap (64 discontiguous range records); 65th -> -EAGAIN, DART B OK */
	uint64_t fail = 0;
	uint32_t cap = GL2_PT_MAX_DMA_TLBI_PINS_PER_DART;

	for (uint32_t i = 0; i < cap + 1U; i++) {
		assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_la), i,
						   mk_dart2_pte(pfn_pa(500 + 2ULL * i)), 3) == GL2_PT_OK);
	}
	assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_lb),
					   (4ULL << 32) | 0ULL,
					   mk_dart2_pte(pfn_pa(700)), GL2_PT_PAGE_SIZE,
					   GL2_PT_DART_RANGE_SET, &fail) == GL2_PT_OK);

	assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_la),
					   (((uint64_t)cap) << 32) | 0ULL,
					   0ULL, 0ULL, GL2_PT_DART_RANGE_CLEAR, &fail) == GL2_PT_OK);
	assert(env.pt.dma.mmio[0].tlbi_pending == cap);
	assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_la), cap,
					   0ULL, 3) == GL2_PT_ERR_AGAIN);
	/* DART B is unaffected by DART A hitting its per-DART cap (4 contiguous pages = 1 record) */
	assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_lb),
					   (4ULL << 32) | 0ULL,
					   0ULL, 0ULL, GL2_PT_DART_RANGE_CLEAR, &fail) == GL2_PT_OK);
	assert(env.pt.dma.mmio[1].tlbi_pending == 1U);

	/* 2. REMAP_ENABLE on DART B SID 1 -> SID 0: FLUSH_SID(0) must NOT drain, FLUSH_ALL must */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, db_va + 0x1004ULL,
					    (1U << 7) | (0U << 8), 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, db_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK); /* FLUSH_SID 0 */
	assert(env.pt.dma.mmio[1].tlbi_pending == 1U);
	assert(gl2_fr_ref_cnt(env.frames[700]) == 1ULL);
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, db_va + 0x80ULL,
					    (0U << 8), 0) == GL2_PT_OK); /* FLUSH_ALL */
	assert(env.pt.dma.mmio[1].tlbi_pending == 0U);
	assert(gl2_fr_ref_cnt(env.frames[700]) == 0ULL);

	/* Flush DART A and confirm tlbi_pending returns to 0 */
	assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, da_va + 0x80ULL,
					    (1U << 8) | 0U, 0) == GL2_PT_OK);
	assert(env.pt.dma.mmio[0].tlbi_pending == 0U);
	assert(env.pt.dma.tlbi_pin_count == 0U);

	env_destroy(&env);
}

static enum gl2_pt_dart_probe_result
test_r3_locked_cb(const void *fdt, int node, uint64_t pa, uint64_t size,
		  uint32_t dart_flags, bool may_inherit_live, void *opaque)
{
	const uint64_t *locked_pa = (const uint64_t *)opaque;

	(void)fdt;
	(void)node;
	(void)size;
	(void)dart_flags;
	(void)may_inherit_live;
	return (pa == *locked_pa) ? GL2_DART_PROBE_UNMEDIATED_LOCKED :
				    GL2_DART_PROBE_MEDIATED;
}

static void test_dma_fdt_add_reg64(void *fdt, int off, uint64_t addr, uint64_t size)
{
	uint64_t vals[2] = { cpu_to_fdt64(addr), cpu_to_fdt64(size) };

	assert(fdt_setprop(fdt, off, "reg", vals, sizeof(vals)) == 0);
}

static __attribute__((noinline)) void test_dma_inventory_and_pin_hardening(void)
{
	/* loader FDT inventory, compat order, exemptions, sealing, claim-only */
	{
		struct test_env env;
		uint8_t fdt_buf[8192];
		void *fdt = fdt_buf;
		uint64_t locked_pa = 0x260060000ULL;
		size_t total = 0, unmed = 0;

		assert(fdt_create_empty_tree(fdt, sizeof(fdt_buf)) == 0);
		assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
		assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);

		int soc = fdt_add_subnode(fdt, 0, "soc");
		assert(soc >= 0);
		assert(fdt_setprop_u32(fdt, soc, "#address-cells", 2) == 0);
		assert(fdt_setprop_u32(fdt, soc, "#size-cells", 2) == 0);
		assert(fdt_setprop(fdt, soc, "ranges", NULL, 0) == 0);

		/* PMGR power-state node so the disabled DART below stays probeable */
		int pmgr = fdt_add_subnode(fdt, soc, "power-management@250000000");
		assert(pmgr >= 0);
		assert(fdt_setprop_string(fdt, pmgr, "compatible", "apple,t8103-pmgr") == 0);
		assert(fdt_setprop_u32(fdt, pmgr, "#address-cells", 1) == 0);
		assert(fdt_setprop_u32(fdt, pmgr, "#size-cells", 1) == 0);
		test_dma_fdt_add_reg64(fdt, pmgr, 0x250000000ULL, 0x10000ULL);
		int ps = fdt_add_subnode(fdt, pmgr, "power-controller@100");
		assert(ps >= 0);
		assert(fdt_setprop_string(fdt, ps, "compatible", "apple,pmgr-pwrstate") == 0);
		assert(fdt_setprop_u32(fdt, ps, "#power-domain-cells", 0) == 0);
		assert(fdt_setprop_u32(fdt, ps, "phandle", 0x99U) == 0);
		fdt32_t ps_reg[2] = { cpu_to_fdt32(0x100U), cpu_to_fdt32(0x4U) };
		assert(fdt_setprop(fdt, ps, "reg", ps_reg, sizeof(ps_reg)) == 0);

		/* 1. Mediated t8132-dart (status="disabled" with a power domain) */
		int n = fdt_add_subnode(fdt, soc, "iommu@260000000");
		assert(n >= 0);
		assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
		assert(fdt_setprop_string(fdt, n, "status", "disabled") == 0);
		assert(fdt_setprop_u32(fdt, n, "power-domains", 0x99U) == 0);
		test_dma_fdt_add_reg64(fdt, n, 0x260000000ULL, 0x8000ULL);

		/* 2. Compat order: "apple,t6000-dart", "apple,t8110-dart" -> t6000 (DART2_FMT only) */
		n = fdt_add_subnode(fdt, soc, "iommu@260010000");
		assert(n >= 0);
		assert(fdt_setprop_string(fdt, n, "compatible", "apple,t6000-dart") == 0);
		assert(fdt_appendprop_string(fdt, n, "compatible", "apple,t8110-dart") == 0);
		test_dma_fdt_add_reg64(fdt, n, 0x260010000ULL, 0x4000ULL);

		/* 3. Mediated t6050-sart (v4) */
		n = fdt_add_subnode(fdt, soc, "sart@260020000");
		assert(n >= 0);
		assert(fdt_setprop_string(fdt, n, "compatible", "apple,t6050-sart") == 0);
		test_dma_fdt_add_reg64(fdt, n, 0x260020000ULL, 0x4000ULL);

		/* 4. Unmediated Gen3 */
		n = fdt_add_subnode(fdt, soc, "iommu@260030000");
		assert(n >= 0);
		assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8152-dart-gen3") == 0);
		test_dma_fdt_add_reg64(fdt, n, 0x260030000ULL, 0x4000ULL);

		/* 5. Unmediated apple,bypass-sids */
		n = fdt_add_subnode(fdt, soc, "iommu@260040000");
		assert(n >= 0);
		assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
		assert(fdt_setprop_u32(fdt, n, "apple,bypass-sids", 0) == 0);
		test_dma_fdt_add_reg64(fdt, n, 0x260040000ULL, 0x4000ULL);

		/* 6. Unmediated display consumer */
		n = fdt_add_subnode(fdt, soc, "iommu@260050000");
		assert(n >= 0);
		assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
		assert(fdt_setprop_u32(fdt, n, "phandle", 0x42U) == 0);
		test_dma_fdt_add_reg64(fdt, n, 0x260050000ULL, 0x4000ULL);
		int dcp = fdt_add_subnode(fdt, soc, "display-subsystem");
		assert(dcp >= 0);
		assert(fdt_setprop_string(fdt, dcp, "compatible", "apple,display-subsystem") == 0);
		uint32_t iommus[2] = { cpu_to_fdt32(0x42U), cpu_to_fdt32(0U) };
		assert(fdt_setprop(fdt, dcp, "iommus", iommus, sizeof(iommus)) == 0);

		/* 7. Unmediated via is_locked_fn callback */
		n = fdt_add_subnode(fdt, soc, "iommu@260060000");
		assert(n >= 0);
		assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
		test_dma_fdt_add_reg64(fdt, n, locked_pa, 0x4000ULL);

		/* 8. Undersized (< 16 KiB) -> unmediated */
		n = fdt_add_subnode(fdt, soc, "iommu@260070000");
		assert(n >= 0);
		assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
		test_dma_fdt_add_reg64(fdt, n, 0x260070000ULL, 0x1000ULL);

		env_init_pre_activate(&env);
		assert(gl2_pt_dma_inventory_from_fdt(&env.pt, fdt, test_r3_locked_cb,
						     &locked_pa, &total, &unmed) == 0);
		assert(total == 8U && unmed == 5U);
		assert(env.pt.dma.inventory_sealed == 1U);
		/* Adding after sealing is rejected */
		assert(gl2_pt_dma_inventory_add(&env.pt, 0x260080000ULL, 0x4000ULL,
						GL2_PT_DMA_MMIO_KIND_DART, 0, false) == -1);
		/* Verify compat-order flags for t6000+t8110 */
		bool saw_t6000 = false;
		for (uint32_t i = 0; i < env.pt.dma.mmio_count; i++) {
			if (env.pt.dma.mmio[i].pa_base == 0x260010000ULL) {
				assert(env.pt.dma.mmio[i].flags == GL2_PT_DART_MMIO_F_DART2_FMT);
				assert(!(env.pt.dma.mmio[i].state & GL2_DMA_MMIO_S_UNMEDIATED));
				saw_t6000 = true;
			}
		}
		assert(saw_t6000);

		/* ADOPT rejects writable S1 mapping of inventoried DART, and pins SART boot entry */
		const uint64_t pfn_l0 = 40, pfn_l1 = 41, pfn_l2 = 42, pfn_l3_mon = 43, pfn_l3_io = 44;
		const uint64_t pfn_sart_buf = 500;
		const uint64_t mon_va = 0xFFFF000000000000ULL + (10ULL << GL2_PT_PAGE_SHIFT);

		env.mmio_bank_base[0] = 0x260020000ULL;
		env.mmio_bank_regs[0][0x00 >> 2] = 0xFFU;
		env.mmio_bank_regs[0][0x60 >> 2] = (uint32_t)(pfn_pa(pfn_sart_buf) >> 12);
		env.mmio_bank_regs[0][0xC0 >> 2] = 4U; /* 16 KiB */

		assert(gl2_pt_set_layout(&env.pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);
		pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
		pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
		pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3_mon));
		pfn_va(&env, pfn_l2)[1] = mk_table_pte(pfn_pa(pfn_l3_io));
		map_valid_monitor_window(&env, pfn_l3_mon, 10);
		/* Writable S1 mapping of inventoried t8132-dart -> ADOPT must reject */
		pfn_va(&env, pfn_l3_io)[0] = mk_l3_pte(0x260000000ULL, PTE_SLOT3_KRW);
		assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
						 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
						 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
						 mon_va) == GL2_PT_ERR_ACCES);
		assert(env.pt.active == 0U);
		/* Switch to slot 11 RO -> ADOPT succeeds and SART boot entry is pinned */
		pfn_va(&env, pfn_l3_io)[0] = mk_l3_pte(0x260000000ULL, PTE_SLOT11_KRO);
		assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
						 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
						 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
						 mon_va) == GL2_PT_OK);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_sart_buf), GL2_PT_FRAME_PT, 3,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
		/* Claim-only: unknown window -> ACCES; unmediated -> OPNOTSUPP */
		assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, 0x260090000ULL, 0x4000ULL,
						     0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, 0x260040000ULL, 0x4000ULL,
						     GL2_PT_DART_MMIO_F_T8110 |
						     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_ERR_OPNOTSUPP);
		env_destroy(&env);
	}

	/* Items 2, 3, 4, 5, 6, 7, 8, 9, 14, 15 */
	{
		struct test_env env;
		const uint64_t pfn_kl0 = 300, pfn_kl1 = 301, pfn_kl2 = 302, pfn_kl3 = 303;
		const uint64_t d2_pa = 0x270000000ULL; /* 32 KiB for >=0x4000 offset tests */
		const uint64_t d1_pa = 0x270010000ULL;
		const uint64_t d2_live_pa = 0x270020000ULL;
		const uint64_t s0_pa = 0x270030000ULL;
		const uint64_t s4_pa = 0x270040000ULL;
		const uint64_t s4_bad_pa = 0x270050000ULL;
		const uint64_t va_base = 0xFFFF000000000000ULL;

		env_init(&env);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
				     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
		env.pt.kernel_root_pa = pfn_pa(pfn_kl0);

		env.mmio_bank_base[0] = d2_pa;
		env.mmio_bank_base[1] = d1_pa;
		env.mmio_bank_base[2] = d2_live_pa;
		env.mmio_bank_base[3] = s0_pa;
		env.mmio_bank_base[4] = s4_pa;
		env.mmio_bank_base[5] = s4_bad_pa;

		/* Enable PARAMS2.CTC (bit 4) and pre-V2 PARAMS3 on d2_pa */
		env.mmio_bank_regs[0][0x04 >> 2] = (1U << 4);
		env.mmio_bank_regs[0][0x08 >> 2] = 0x0200U;

		test_inv_add(&env.pt, d2_pa, 0x8000ULL, GL2_PT_DMA_MMIO_KIND_DART,
			     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false);
		test_inv_add(&env.pt, d1_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART, 0U, false);
		test_inv_add(&env.pt, d2_live_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART,
			     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false);
		test_inv_add(&env.pt, s0_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_SART, 0U, false);
		test_inv_add(&env.pt, s4_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_SART,
			     GL2_PT_SART_MMIO_F_V4, false);
		test_inv_add(&env.pt, s4_bad_pa, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_SART,
			     GL2_PT_SART_MMIO_F_V4, false);

		/* Map all via slot 11 */
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0, mk_l3_pte(d2_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1, mk_l3_pte(d2_pa + 0x4000ULL, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 2, mk_l3_pte(d1_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 3, mk_l3_pte(d2_live_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 4, mk_l3_pte(s0_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 5, mk_l3_pte(s4_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);

		uint64_t d2_va = va_base + (0ULL << GL2_PT_PAGE_SHIFT);
		uint64_t d1_va = va_base + (2ULL << GL2_PT_PAGE_SHIFT);
		uint64_t s0_va = va_base + (4ULL << GL2_PT_PAGE_SHIFT);
		uint64_t s4_va = va_base + (5ULL << GL2_PT_PAGE_SHIFT);

		/* SCANNING visible to overlap check, rejected by WRITE_MMIO32 */
		env.pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_SCANNING;
		assert(gl2_pt_dma_mmio_overlaps(&env.pt, d2_pa, 0x4000ULL));
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x1000ULL, 0x1U, 0) == GL2_PT_ERR_ACCES);
		env.pt.dma.mmio[0].state &= (uint16_t)~GL2_DMA_MMIO_S_SCANNING;

		/* pre-scan tlbi_all increments on claim */
		uint64_t tlbi_before = env.tlbi_count;
		assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, d2_pa, 0x8000ULL,
						     GL2_PT_DART_MMIO_F_T8110 |
						     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);
		assert(env.tlbi_count >= tlbi_before + 2ULL); /* pre-scan + post-scan */
		assert((env.pt.dma.mmio[0].state & GL2_DMA_MMIO_S_HAS_CTC) != 0U);
		assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, d1_pa, 0x4000ULL, 0U) == GL2_PT_OK);
		assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, s0_pa, 0x4000ULL, 0U) == GL2_PT_OK);
		assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, s4_pa, 0x4000ULL,
						     GL2_PT_SART_MMIO_F_V4) == GL2_PT_OK);

		/* partial SART boot snapshot rollback (slot 0 valid RAM, slot 1 invalid reserved bits) */
		env.mmio_bank_regs[5][0x00 >> 2] = 0xFFU;
		env.mmio_bank_regs[5][0x60 >> 2] = (uint32_t)(pfn_pa(600) >> 12);
		env.mmio_bank_regs[5][0xC0 >> 2] = 4U;
		env.mmio_bank_regs[5][0x04 >> 2] = 0x100U; /* reserved bit 8 in SARTv4 CONFIG */
		assert(gl2_pt_dma_sart_register_mmio(&env.pt, 0, s4_bad_pa, 0x4000ULL,
						     GL2_PT_SART_MMIO_F_V4) == GL2_PT_ERR_INVAL);
		assert(!(env.pt.dma.mmio[5].state & GL2_DMA_MMIO_S_READY));
		assert(gl2_fr_ref_cnt(env.frames[600]) == 0ULL);

		/* Stuck bypass/TTBR: stuck bypass/TTBR fails closed with rollback;
		 * unlocked stale bypass/unpinned TTBR is quiesced to 0 and flushed. */
		const uint64_t pfn_lr0 = 310, pfn_lr1 = 311;
		uint64_t claim_detail = 0ULL;
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_lr0), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		env.mmio_bank_regs[2][0x1000 >> 2] = 0x2U; /* BYPASS_DART stuck */
		env.mmio_stuck_pa = d2_live_pa + 0x1000ULL;
		assert(gl2_pt_dma_dart_register_mmio_ex(&env.pt, 0, d2_live_pa, 0x4000ULL,
							GL2_PT_DART_MMIO_F_T8110 |
							GL2_PT_DART_MMIO_F_DART2_FMT,
							&claim_detail) == GL2_PT_ERR_ACCES);
		assert((claim_detail >> 56) == GL2_DMA_CLAIM_ERR_TCR_STUCK);
		assert((claim_detail & 0xFFFFFFFFULL) == 0x2U);
		env.mmio_bank_regs[2][0x1000 >> 2] = 0x1U; /* SID 0: 3-level translate */
		env.mmio_bank_regs[2][0x1400 >> 2] = 1U | ((uint32_t)(pfn_pa(pfn_lr0) >> 14) << 2);
		env.mmio_bank_regs[2][0x1004 >> 2] = (1U << 7) | (0U << 8); /* SID 1: remap -> SID 0 */
		env.mmio_bank_regs[2][0x1410 >> 2] = 1U | ((uint32_t)(pfn_pa(pfn_lr1) >> 14) << 2); /* ORDINARY stuck */
		env.mmio_stuck_pa = d2_live_pa + 0x1410ULL;
		assert(gl2_pt_dma_dart_register_mmio_ex(&env.pt, 0, d2_live_pa, 0x4000ULL,
							GL2_PT_DART_MMIO_F_T8110 |
							GL2_PT_DART_MMIO_F_DART2_FMT,
							&claim_detail) == GL2_PT_ERR_ACCES);
		assert((claim_detail >> 56) == GL2_DMA_CLAIM_ERR_TTBR_STUCK);
		assert(((claim_detail >> 48) & 0xFFULL) == 4ULL); /* SID 4 */
		/* SID 0 was not quiesced, so pfn_lr0 stays pinned while SID 4 fails */
		assert(gl2_fr_aux_cnt(env.frames[pfn_lr0]) == 1U);
		assert(env.pt.dma.mmio[2].remap_targets == 0ULL);
		/* Now unlocked: stale ORDINARY TTBR on SID 4 is cleared to 0 and flushed */
		env.mmio_stuck_pa = 0ULL;
		assert(gl2_pt_dma_dart_register_mmio_ex(&env.pt, 0, d2_live_pa, 0x4000ULL,
							GL2_PT_DART_MMIO_F_T8110 |
							GL2_PT_DART_MMIO_F_DART2_FMT,
							&claim_detail) == GL2_PT_OK);
		assert(claim_detail == 0ULL);
		assert(env.mmio_bank_regs[2][0x1410 >> 2] == 0U);
		assert(env.last_mmio_pa == d2_live_pa + 0x80ULL && env.last_mmio_val == 0U);
		assert(gl2_fr_aux_cnt(env.frames[pfn_lr0]) == 1U);
		assert(env.pt.dma.mmio[2].remap_targets == 1ULL);

		/* TLB_CMD allowlist (pre-V2) + CTC-aware drain + DART1 SEL busy */
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x0000U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x8000U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0xA000U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x2000U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x0105U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x8105U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x0400U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x0200U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x8001U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0xC100U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x80000000U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x600ULL, 1U, 0) == GL2_PT_ERR_ACCES);

		const uint64_t pfn_r = 320, pfn_l3 = 321, pfn_l3b = 322, pfn_leaf = 323;
		/* promotion triggers tlbi_all; demotion does NOT */
		tlbi_before = env.tlbi_count;
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_r), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(env.tlbi_count > tlbi_before);
		tlbi_before = env.tlbi_count;
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_r), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
		assert(env.tlbi_count == tlbi_before);

		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_r), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_DART_PT, 3,
				     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3b), GL2_PT_FRAME_DART_PT, 3,
				     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_r), 0, mk_dart2_pte(pfn_pa(pfn_l3)), 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_r), 1, mk_dart2_pte(pfn_pa(pfn_l3b)), 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, mk_dart2_pte(pfn_pa(pfn_leaf)), 3) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x1000ULL, 0x1U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x1400ULL,
						    1U | ((uint32_t)(pfn_pa(pfn_r) >> 14) << 2), 0) == GL2_PT_OK);
		/* Clear leaf + branch; FLUSH_SID drains leaf, keeps branch pinned until CTC_FLUSH */
		assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, 0ULL, 3) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_r), 1, 0ULL, 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x0100U, 0) == GL2_PT_OK);
		assert(gl2_fr_ref_cnt(env.frames[pfn_leaf]) == 0ULL);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3b), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x600ULL, 0U, 0) == GL2_PT_OK);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3b), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

		/* DART1 STREAM_SEL busy check + STREAM_CMD allowlist */
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x20ULL, 0U, 0) == GL2_PT_ERR_ACCES);
		env.mmio_bank_regs[1][0x20 >> 2] = (1U << 2); /* BUSY */
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x34ULL, 1U, 0) == GL2_PT_ERR_BUSY);
		env.mmio_bank_regs[1][0x20 >> 2] = 0U;

		/* T8110 REMAP_EN + TRANSLATE_EN / FOUR_LEVEL refused */
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x1008ULL,
						    (1U << 7) | (1U << 0), 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x1008ULL,
						    (1U << 7) | (1U << 3), 0) == GL2_PT_ERR_ACCES);

		/* SART reserved CONFIG bits, zero-size active, no remap_targets pollution */
		assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s0_va + 0x00ULL, (1U << 29), 0) == GL2_PT_ERR_INVAL);
		assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0x00ULL, 0x100U, 0) == GL2_PT_ERR_INVAL);
		assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0x00ULL, 0x80U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0x60ULL,
						    (uint32_t)(pfn_pa(600) >> 12), 0) == GL2_PT_OK);
		assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0xC0ULL, 4U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0x00ULL, 0x80U, 0) == GL2_PT_OK);
		assert(env.pt.dma.mmio[4].remap_targets == 0ULL);

		/* DART1 leaf requires 16 KiB alignment and pa_step */
		const uint64_t pfn_d1l3 = 324;
		uint64_t fail = 0;
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_d1l3), GL2_PT_FRAME_DART_PT, 3, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d1l3), 0,
						   mk_dart1_pte(pfn_pa(600) + 0x1000ULL), 3) == GL2_PT_ERR_INVAL);
		assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_d1l3),
						   (2ULL << 32) | 0ULL,
						   mk_dart1_pte(pfn_pa(600)), GL2_PT_4K_SIZE,
						   GL2_PT_DART_RANGE_SET, &fail) == GL2_PT_ERR_INVAL);
		/* DART1 leaf alias scan covers full 16 KiB frame */
		env.pt.dma.leaf_mmio[0].pa_base = 0x280000000ULL;
		env.pt.dma.leaf_mmio[0].size = GL2_PT_PAGE_SIZE;
		env.pt.dma.leaf_mmio_count = 1U;
		assert(gl2_pt_dma_dart_write_entry(&env.pt, 0, pfn_pa(pfn_d1l3), 0,
						   mk_dart1_pte(0x280000000ULL),
						   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_OK);
		env.pt.dma.leaf_mmio_count = 0U;
		test_inv_add(&env.pt, 0x280000000ULL, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_DART, 0U, false);
		assert(gl2_pt_dma_dart_register_mmio(&env.pt, 0, 0x280000000ULL, 0x4000ULL, 0U) == GL2_PT_ERR_BUSY);

		/* per-layout offset & TCR allowlists including >= 0x4000 */
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x200ULL, 1U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x20CULL, 1U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x500ULL, 1U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x4240ULL, 1U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x1008ULL, (1U << 20), 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x4000ULL, 0U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x4060ULL, 0U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x4200ULL, 0U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x4220ULL, 0U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x60ULL, 0U, 0) == GL2_PT_ERR_ACCES);
		assert(gl2_pt_dma_sart_write_mmio32(&env.pt, 0, s4_va + 0x100ULL, 0U, 0) == GL2_PT_ERR_ACCES);

		/* 512 contiguous 16 KiB pages (8 MiB) coalesce into 1 quarantine record */
		assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_l3),
						   (512ULL << 32) | 0ULL,
						   mk_dart2_pte(pfn_pa(1000)), GL2_PT_PAGE_SIZE,
						   GL2_PT_DART_RANGE_SET, &fail) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_range(&env.pt, 0, pfn_pa(pfn_l3),
						   (512ULL << 32) | 0ULL,
						   0ULL, 0ULL, GL2_PT_DART_RANGE_CLEAR, &fail) == GL2_PT_OK);
		assert(env.pt.dma.tlbi_pin_count == 1U);
		assert(env.pt.dma.tlbi_pins[0].count == 512U);
		assert(env.pt.dma.mmio[0].tlbi_pending == 1U);
		assert(gl2_fr_ref_cnt(env.frames[1000]) == 1ULL);
		assert(gl2_fr_ref_cnt(env.frames[1511]) == 1ULL);
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d2_va + 0x80ULL, 0x0100U, 0) == GL2_PT_OK);
		assert(env.pt.dma.tlbi_pin_count == 0U);
		assert(env.pt.dma.mmio[0].tlbi_pending == 0U);
		assert(gl2_fr_ref_cnt(env.frames[1000]) == 0ULL);
		assert(gl2_fr_ref_cnt(env.frames[1511]) == 0ULL);

		/* prepare_sleep_ex on last CPU resets stream_select */
		assert(gl2_pt_dma_dart_write_mmio32(&env.pt, 0, d1_va + 0x34ULL, 0x5U, 0) == GL2_PT_OK);
		assert(env.pt.dma.mmio[1].stream_select == 0x5ULL);
		gl2_pt_dma_prepare_sleep(&env.pt);
		assert(env.pt.dma.mmio[1].stream_select == 0ULL);

		/* abort cleanup releases PT_LOCK recorded in cpu->held_pfns[0] */
		env.frames[pfn_kl3] |= GL2_FR_PT_LOCK;
		env.pt.cpus[0].held_pfns[0] = (uint32_t)pfn_kl3;
		env.pt.cpus[0].held_lock_bits = GL2_FR_PT_LOCK;
		env.pt.cpus[0].held_lock_count = 1U;
		gl2_pt_abort_cleanup(&env.pt, 0);
		assert((env.frames[pfn_kl3] & GL2_FR_PT_LOCK) == 0ULL);

		env_destroy(&env);
	}
}

static __attribute__((noinline)) void test_dma_boot_lock_and_tunable_policy(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	uint8_t *fdt_buf = calloc(1, 16384);
	const uint64_t t8110_f = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT;
	const uint64_t pa_locked = 0x300000000ULL;
	const uint64_t pa_soft = 0x300010000ULL;
	const uint64_t pa_d1_locked = 0x300020000ULL;
	const uint64_t pa_mtp_ok = 0x300030000ULL;
	const uint64_t pa_mtp_dis = 0x300040000ULL;
	const uint64_t pa_tun = 0x300050000ULL;
	const uint64_t pa_isp = 0x300060000ULL;
	const uint64_t pa_quiesce = 0x300070000ULL;
	const uint64_t va_base = 0xFFFF000000000000ULL;
	const uint64_t pfn_kl0 = 300, pfn_kl1 = 301, pfn_kl2 = 302, pfn_kl3 = 303;
	uint64_t detail = 0ULL;

	assert(env && fdt_buf);
	env_init_pre_activate(env);

	assert(fdt_create_empty_tree(fdt_buf, 16384) == 0);
	assert(fdt_setprop_u32(fdt_buf, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt_buf, 0, "#size-cells", 2) == 0);
	int soc = fdt_add_subnode(fdt_buf, 0, "soc");
	assert(soc >= 0);
	assert(fdt_setprop_u32(fdt_buf, soc, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt_buf, soc, "#size-cells", 2) == 0);
	assert(fdt_setprop_empty(fdt_buf, soc, "ranges") == 0);

	int n = fdt_add_subnode(fdt_buf, soc, "iommu@300000000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t8132-dart") == 0);
	test_dma_fdt_add_reg64(fdt_buf, n, pa_locked, 0x4000ULL);

	n = fdt_add_subnode(fdt_buf, soc, "iommu@300010000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t8132-dart") == 0);
	test_dma_fdt_add_reg64(fdt_buf, n, pa_soft, 0x4000ULL);

	n = fdt_add_subnode(fdt_buf, soc, "iommu@300020000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t8103-dart") == 0);
	test_dma_fdt_add_reg64(fdt_buf, n, pa_d1_locked, 0x4000ULL);

	/* Live MTP consumer (okay) without apple,rtkit-handoff -> UNMEDIATED */
	n = fdt_add_subnode(fdt_buf, soc, "iommu@300030000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_u32(fdt_buf, n, "phandle", 0x101U) == 0);
	assert(fdt_setprop_u32(fdt_buf, n, "#iommu-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt_buf, n, pa_mtp_ok, 0x4000ULL);
	n = fdt_add_subnode(fdt_buf, soc, "mtp@1");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t8132-mtp") == 0);
	assert(fdt_setprop_string(fdt_buf, n, "status", "okay") == 0);
	{
		fdt32_t iom[2] = { cpu_to_fdt32(0x101U), cpu_to_fdt32(0U) };
		assert(fdt_setprop(fdt_buf, n, "iommus", iom, sizeof(iom)) == 0);
	}

	/* Disabled MTP consumer -> stays MEDIATED */
	n = fdt_add_subnode(fdt_buf, soc, "iommu@300040000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_u32(fdt_buf, n, "phandle", 0x102U) == 0);
	assert(fdt_setprop_u32(fdt_buf, n, "#iommu-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt_buf, n, pa_mtp_dis, 0x4000ULL);
	n = fdt_add_subnode(fdt_buf, soc, "mtp@2");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t8132-mtp") == 0);
	assert(fdt_setprop_string(fdt_buf, n, "status", "disabled") == 0);
	{
		fdt32_t iom[2] = { cpu_to_fdt32(0x102U), cpu_to_fdt32(0U) };
		assert(fdt_setprop(fdt_buf, n, "iommus", iom, sizeof(iom)) == 0);
	}

	/* apple,t6050-isp-dart -> UNMEDIATED */
	n = fdt_add_subnode(fdt_buf, soc, "iommu@300060000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t6050-isp-dart") == 0);
	assert(fdt_appendprop_string(fdt_buf, n, "compatible", "apple,t8110-dart") == 0);
	test_dma_fdt_add_reg64(fdt_buf, n, pa_isp, 0x4000ULL);

	/* DART with 6 J713 tunables + unsafe rows (must be filtered) + resume-tunable */
	n = fdt_add_subnode(fdt_buf, soc, "iommu@300050000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t8132-dart") == 0);
	test_dma_fdt_add_reg64(fdt_buf, n, pa_tun, 0x4000ULL);
	{
		const uint32_t raw[] = {
			0x20cU, 0x80000121U, 0x80000121U,
			0x220U, 0x000f0f0fU, 0x000f0f0fU,
			0x224U, 0x00ffffffU, 0x00080808U,
			0x300U, 0x00001f31U, 0x00000001U,
			0x308U, 0x3ffffffcU, 0x10000000U,
			0x310U, 0x3ffffffcU, 0x3ffffffcU,
			/* Security-critical offsets must be ignored */
			0x200U, 0x1U, 0x1U,
			0x204U, 0x1U, 0x1U,
			0x208U, 0x1U, 0x1U,
			0x210U, 0x1U, 0x1U,
			0x500U, 0x7U, 0x7U,
			0x80U,  0x400U, 0x400U,
			0x600U, 0x1U, 0x1U,
			0x1000U, 0x2U, 0x2U,
			0x1400U, 0x1U, 0x1U,
			/* Value exceeding mask must be ignored */
			0x228U, 0x1U, 0x3U,
		};
		fdt32_t cells[sizeof(raw) / sizeof(raw[0])];
		for (size_t i = 0; i < sizeof(raw) / sizeof(raw[0]); i++)
			cells[i] = cpu_to_fdt32(raw[i]);
		assert(fdt_setprop(fdt_buf, n, "apple,tunable", cells, sizeof(cells)) == 0);
		/* Resume tunable: 1 duplicate (0x20c) + 1 new (0x314) */
		fdt32_t rcells[6] = {
			cpu_to_fdt32(0x20cU), cpu_to_fdt32(0x80000121U), cpu_to_fdt32(0x80000121U),
			cpu_to_fdt32(0x314U), cpu_to_fdt32(0x0000000fU), cpu_to_fdt32(0x00000005U),
		};
		assert(fdt_setprop(fdt_buf, n, "apple,resume-tunable", rcells, sizeof(rcells)) == 0);
	}

	/* DART for CTC + bypass quiesce test */
	n = fdt_add_subnode(fdt_buf, soc, "iommu@300070000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt_buf, n, "compatible", "apple,t8132-dart") == 0);
	test_dma_fdt_add_reg64(fdt_buf, n, pa_quiesce, 0x4000ULL);

	assert(fdt_pack(fdt_buf) == 0);

	size_t total = 0, unmed = 0;
	assert(gl2_pt_dma_inventory_from_fdt(&env->pt, fdt_buf, NULL, NULL,
					     &total, &unmed) == 0);
	assert(total == 8U);
	assert(unmed == 3U); /* pa_mtp_ok + pa_mtp_dis (R1 disabled consumers) + pa_isp */
	assert(env->pt.dma.tunable_count == 7U); /* 6 + 1 deduped resume */
	assert(env->pt.dma.tunable_overflow == 0U);

	env->pt.active = 1U;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	env->pt.kernel_root_pa = pfn_pa(pfn_kl0);

	/* Wire up mock MMIO banks */
	env->mmio_bank_base[0] = pa_locked;
	env->mmio_bank_regs[0][0x200 >> 2] = 0x1U; /* PROTECT bit 0 */
	env->mmio_bank_regs[0][0x208 >> 2] = 0x1U; /* PROTECT_LOCK bit 0 */
	env->mmio_bank_base[1] = pa_soft;
	env->mmio_bank_regs[1][0x200 >> 2] = 0x1U; /* PROTECT only, LOCK=0 */
	env->mmio_bank_base[2] = pa_d1_locked;
	env->mmio_bank_regs[2][0x60 >> 2] = (1U << 15); /* DART1 CONFIG.LOCK */
	env->mmio_bank_base[3] = pa_tun;
	env->mmio_bank_regs[3][0x20c >> 2] = 0x000000d4U; /* existing bits */
	env->mmio_bank_regs[3][0x310 >> 2] = 0x00000003U; /* existing bits */
	env->mmio_bank_base[4] = pa_quiesce;
	env->mmio_bank_regs[4][0x04 >> 2] = (1U << 4); /* PARAMS2.CTC */
	env->mmio_bank_regs[4][0x0c >> 2] = 4U; /* 4 streams */
	env->mmio_bank_regs[4][0x1004 >> 2] = 0x6U; /* SID 1: BYPASS_DART|DAPF */
	env->mmio_bank_base[5] = pa_mtp_dis;

	/* Detail codes for not-in-inventory and flags mismatch */
	assert(gl2_pt_dma_dart_register_mmio_ex(&env->pt, 0, 0x399990000ULL, 0x4000ULL,
						t8110_f, &detail) == GL2_PT_ERR_ACCES);
	assert((detail >> 56) == GL2_DMA_CLAIM_ERR_NOT_IN_INV);
	assert(gl2_pt_dma_dart_register_mmio_ex(&env->pt, 0, pa_tun, 0x4000ULL,
						0U, &detail) == GL2_PT_ERR_ACCES);
	assert((detail >> 56) == GL2_DMA_CLAIM_ERR_FLAGS);
	assert((detail & 0xFFFFFFFFULL) == t8110_f);

	/* Helper lookup since fdt_add_subnode() prepends children in libfdt */
	const struct gl2_pt_dma_mmio_range *r_locked = NULL, *r_soft = NULL, *r_d1 = NULL;
	for (uint32_t i = 0; i < env->pt.dma.mmio_count; i++) {
		if (env->pt.dma.mmio[i].pa_base == pa_locked)
			r_locked = &env->pt.dma.mmio[i];
		else if (env->pt.dma.mmio[i].pa_base == pa_soft)
			r_soft = &env->pt.dma.mmio[i];
		else if (env->pt.dma.mmio[i].pa_base == pa_d1_locked)
			r_d1 = &env->pt.dma.mmio[i];
	}
	assert(r_locked && r_soft && r_d1);

	/* Hardware-locked DARTs discovered at claim time -> OPNOTSUPP + UNMEDIATED */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_locked, 0x4000ULL,
					     t8110_f) == GL2_PT_ERR_OPNOTSUPP);
	assert((r_locked->state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
	assert(!(r_locked->state & GL2_DMA_MMIO_S_READY));
	assert(!gl2_pt_dma_mmio_overlaps(&env->pt, pa_locked, 0x4000ULL));

	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_d1_locked, 0x4000ULL,
					     0U) == GL2_PT_ERR_OPNOTSUPP);
	assert((r_d1->state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);

	/* Soft-protected (PROTECT=1, LOCK=0) stays mediated */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_soft, 0x4000ULL,
					     t8110_f) == GL2_PT_OK);
	assert((r_soft->state & GL2_DMA_MMIO_S_READY) != 0U);

	/* MTP (okay or disabled) & t6050-isp-dart -> OPNOTSUPP */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_mtp_ok, 0x4000ULL,
					     t8110_f) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_isp, 0x4000ULL,
					     t8110_f) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_mtp_dis, 0x4000ULL,
					     t8110_f) == GL2_PT_ERR_OPNOTSUPP);

	/* Unlocked bypass TCR quiesced + flushed including CTC */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_quiesce, 0x4000ULL,
					     t8110_f) == GL2_PT_OK);
	assert(env->mmio_bank_regs[4][0x1004 >> 2] == 0U);
	assert(env->last_mmio_pa == pa_quiesce + 0x600ULL && env->last_mmio_val == 0U);

	/* Tunable DART claim + exact RMW checks */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_tun, 0x4000ULL,
					     t8110_f) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pa_tun, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(pa_soft, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	uint64_t tun_va = va_base;
	uint64_t soft_va = va_base + GL2_PT_PAGE_SIZE;

	/* Wrong masked value or modified unmasked bit -> refused */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x20cULL, 0x80000121U, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x20cULL, 0x800001f4U, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x20cULL, 0x000001f5U, 0) == GL2_PT_ERR_ACCES);
	/* Exact RMW on all 6 J713 tunables + 1 resume tunable -> allowed */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x20cULL, 0x800001f5U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x220ULL, 0x000f0f0fU, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x224ULL, 0x00080808U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x300ULL, 0x00000001U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x308ULL, 0x10000000U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x310ULL, 0x3fffffffU, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x314ULL, 0x00000005U, 0) == GL2_PT_OK);
	/* Same tunable on another DART without it -> refused */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, soft_va + 0x20cULL, 0x80000121U, 0) == GL2_PT_ERR_ACCES);
	/* Neighbouring & filtered security-critical offsets -> refused */
	const uint64_t bad_offs[] = {
		0x200ULL, 0x204ULL, 0x208ULL, 0x210ULL, 0x214ULL,
		0x21cULL, 0x228ULL, 0x2fcULL, 0x304ULL, 0x30cULL, 0x318ULL, 0x500ULL,
	};
	for (size_t i = 0; i < sizeof(bad_offs) / sizeof(bad_offs[0]); i++)
		assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + bad_offs[i], 1U, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, tun_va + 0x1000ULL, 2U, 0) == GL2_PT_ERR_ACCES);

	env_destroy(env);
	free(fdt_buf);
	free(env);
}

struct r3_rr_probe_ctx {
	uint64_t usb_pa;
	uint64_t unread_pa;
	bool saw_usb_inherit;
	bool saw_other_no_inherit;
};

static enum gl2_pt_dart_probe_result
r3_rr_probe_cb(const void *fdt, int node, uint64_t pa, uint64_t size,
	       uint32_t dart_flags, bool may_inherit_live, void *opaque)
{
	struct r3_rr_probe_ctx *ctx = (struct r3_rr_probe_ctx *)opaque;

	(void)fdt;
	(void)node;
	(void)size;
	(void)dart_flags;
	if (pa == ctx->usb_pa) {
		ctx->saw_usb_inherit = may_inherit_live;
		return GL2_DART_PROBE_UNMEDIATED_LIVE;
	}
	if (pa == ctx->unread_pa)
		return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
	if (!may_inherit_live)
		ctx->saw_other_no_inherit = true;
	return GL2_DART_PROBE_MEDIATED;
}

static __attribute__((noinline)) void test_dma_exempt_consumers_and_busy_gates(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	uint8_t *fdt = calloc(1, 16384);
	const uint64_t t8110_f = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT;
	const uint64_t pa_sep = 0x310000000ULL;
	const uint64_t pa_dcp = 0x310010000ULL;
	const uint64_t pa_usb = 0x310020000ULL;
	const uint64_t pa_unread = 0x310030000ULL;
	const uint64_t pa_med = 0x310040000ULL;
	const uint64_t pa_sart_end = 0x310050000ULL;
	const uint64_t pa_sart_beg = 0x310060000ULL;
	const uint64_t va_base = 0xFFFF000000000000ULL;
	const uint64_t pfn_kl0 = 300, pfn_kl1 = 301, pfn_kl2 = 302, pfn_kl3 = 303;
	const uint64_t pfn_r = 320, pfn_l3 = 321, pfn_leaf = 322;

	assert(env && fdt);
	env_init_pre_activate(env);

	assert(fdt_create_empty_tree(fdt, 16384) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);

	int n;

	/* Untranslatable missing/partial ranges fail closed (-1); covered in test_dma_fdt_ranges_leaf_and_adopt_gating */
	/* empty ranges carrying cells across 1-cell child -> 2-cell parent */
	int soc = fdt_add_subnode(fdt, 0, "soc");
	assert(soc >= 0);
	assert(fdt_setprop_u32(fdt, soc, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, soc, "#size-cells", 2) == 0);
	assert(fdt_setprop_empty(fdt, soc, "ranges") == 0);
	int sub1 = fdt_add_subnode(fdt, soc, "sub1");
	assert(sub1 >= 0);
	assert(fdt_setprop_u32(fdt, sub1, "#address-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, sub1, "#size-cells", 1) == 0);
	assert(fdt_setprop_empty(fdt, sub1, "ranges") == 0);
	n = fdt_add_subnode(fdt, sub1, "iommu@10000000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
	{
		fdt32_t r1[2] = { cpu_to_fdt32(0x10000000U), cpu_to_fdt32(0x4000U) };
		assert(fdt_setprop(fdt, n, "reg", r1, sizeof(r1)) == 0);
	}

	/* Disabled MTP and disabled DCP consumers -> UNMEDIATED */
	n = fdt_add_subnode(fdt, soc, "iommu@310000000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
	assert(fdt_setprop_u32(fdt, n, "phandle", 0x201U) == 0);
	assert(fdt_setprop_u32(fdt, n, "#iommu-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt, n, pa_sep, 0x4000ULL);
	n = fdt_add_subnode(fdt, soc, "mtp@1");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t6050-mtp") == 0);
	assert(fdt_setprop_string(fdt, n, "status", "disabled") == 0);
	{
		fdt32_t iom[2] = { cpu_to_fdt32(0x201U), cpu_to_fdt32(0U) };
		assert(fdt_setprop(fdt, n, "iommus", iom, sizeof(iom)) == 0);
	}

	n = fdt_add_subnode(fdt, soc, "iommu@310010000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
	assert(fdt_setprop_u32(fdt, n, "phandle", 0x202U) == 0);
	assert(fdt_setprop_u32(fdt, n, "#iommu-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt, n, pa_dcp, 0x4000ULL);
	n = fdt_add_subnode(fdt, soc, "dcp@1");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t6050-dcp") == 0);
	assert(fdt_setprop_string(fdt, n, "status", "disabled") == 0);
	{
		fdt32_t iom[2] = { cpu_to_fdt32(0x202U), cpu_to_fdt32(0U) };
		assert(fdt_setprop(fdt, n, "iommus", iom, sizeof(iom)) == 0);
	}

	/* USB DART gets may_inherit_live=true */
	n = fdt_add_subnode(fdt, soc, "iommu@310020000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
	assert(fdt_setprop_u32(fdt, n, "phandle", 0x203U) == 0);
	assert(fdt_setprop_u32(fdt, n, "#iommu-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt, n, pa_usb, 0x4000ULL);
	n = fdt_add_subnode(fdt, soc, "usb@1");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "snps,dwc3") == 0);
	{
		fdt32_t iom[2] = { cpu_to_fdt32(0x203U), cpu_to_fdt32(1U) };
		assert(fdt_setprop(fdt, n, "iommus", iom, sizeof(iom)) == 0);
	}

	n = fdt_add_subnode(fdt, soc, "iommu@310030000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
	test_dma_fdt_add_reg64(fdt, n, pa_unread, 0x4000ULL);

	n = fdt_add_subnode(fdt, soc, "iommu@310040000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8132-dart") == 0);
	test_dma_fdt_add_reg64(fdt, n, pa_med, 0x4000ULL);

	n = fdt_add_subnode(fdt, soc, "sart@310050000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t6050-sart") == 0);
	test_dma_fdt_add_reg64(fdt, n, pa_sart_end, 0x4000ULL);

	n = fdt_add_subnode(fdt, soc, "sart@310060000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t6050-sart") == 0);
	test_dma_fdt_add_reg64(fdt, n, pa_sart_beg, 0x4000ULL);

	assert(fdt_pack(fdt) == 0);

	struct r3_rr_probe_ctx ctx = { .usb_pa = pa_usb, .unread_pa = pa_unread };
	size_t total = 0, unmed = 0;

	assert(gl2_pt_dma_inventory_from_fdt(&env->pt, fdt, r3_rr_probe_cb, &ctx,
					     &total, &unmed) == 0);
	/* 0x10000000 + sep + dcp + usb + unread + med + 2 sarts = 8 (norng & partial skipped) */
	assert(total == 8U);
	assert(unmed == 4U); /* sep, dcp, usb, unread */
	assert(ctx.saw_usb_inherit);
	assert(ctx.saw_other_no_inherit);

	env->pt.active = 1U;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	env->pt.kernel_root_pa = pfn_pa(pfn_kl0);

	/* ADOPT and PMGR power-domain verification */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, 0x399000000ULL, 0x4000ULL, t8110_f) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, 0x398000000ULL, 0x8000ULL, t8110_f) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, 0x10000000ULL, 0x4000ULL, t8110_f) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_sep, 0x4000ULL, t8110_f) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_dcp, 0x4000ULL, t8110_f) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_usb, 0x4000ULL, t8110_f) == GL2_PT_ERR_OPNOTSUPP);
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_unread, 0x4000ULL, t8110_f) == GL2_PT_ERR_OPNOTSUPP);

	/* BUSY gates for 0x0400, 0xA000, CTC_FLUSH; 0xA000 does not drain pins */
	env->mmio_bank_base[0] = pa_med;
	env->mmio_bank_regs[0][0x04 >> 2] = (1U << 4); /* PARAMS2.CTC */
	env->mmio_bank_regs[0][0x08 >> 2] = 0x0202U;   /* V2 T8110 PARAMS3 */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_med, 0x4000ULL, t8110_f) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pa_med, PTE_SLOT11_KRO), 3) == GL2_PT_OK);

	env->mmio_bank_regs[0][0x80 >> 2] = (1U << 31); /* TLB_CMD.BUSY */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x80ULL, 0x0400U, 0) == GL2_PT_ERR_AGAIN);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x80ULL, 0xA000U, 0) == GL2_PT_ERR_AGAIN);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x600ULL, 0U, 0) == GL2_PT_ERR_AGAIN);
	env->mmio_bank_regs[0][0x80 >> 2] = 0U;
	env->mmio_bank_regs[0][0x604 >> 2] = 1U; /* TLB_BUSY2 */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x600ULL, 0U, 0) == GL2_PT_ERR_AGAIN);
	env->mmio_bank_regs[0][0x604 >> 2] = 0U;

	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_r), 0, mk_dart2_pte(pfn_pa(pfn_l3)), 2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 0, mk_dart2_pte(pfn_pa(pfn_leaf)), 3) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x1000ULL, 1U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x1400ULL,
					    1U | ((uint32_t)(pfn_pa(pfn_r) >> 14) << 2), 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 0, 0ULL, 3) == GL2_PT_OK);
	assert(env->pt.dma.tlbi_pin_count == 1U);
	assert(gl2_fr_ref_cnt(env->frames[pfn_leaf]) == 1ULL);
	/* 0xA000 accepted, does NOT drain leaf pin */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x80ULL, 0xA000U, 0) == GL2_PT_OK);
	assert(env->pt.dma.tlbi_pin_count == 1U);
	assert(gl2_fr_ref_cnt(env->frames[pfn_leaf]) == 1ULL);
	/* 0x0000 drains it */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x80ULL, 0x0000U, 0) == GL2_PT_OK);
	assert(env->pt.dma.tlbi_pin_count == 0U);
	assert(gl2_fr_ref_cnt(env->frames[pfn_leaf]) == 0ULL);

	/* SART boot entries straddling end or start of RAM must be refused */
	env->mmio_bank_base[1] = pa_sart_end;
	env->mmio_bank_regs[1][0x00 >> 2] = 0xFFU;
	env->mmio_bank_regs[1][0x60 >> 2] = (uint32_t)((TEST_RAM_BASE + TEST_RAM_SIZE - 0x4000ULL) >> 12);
	env->mmio_bank_regs[1][0xC0 >> 2] = 8U; /* 32 KiB straddling end of RAM */
	assert(gl2_pt_dma_sart_register_mmio(&env->pt, 0, pa_sart_end, 0x4000ULL,
					     GL2_PT_SART_MMIO_F_V4) == GL2_PT_ERR_ACCES);
	assert(env->pt.dma.sart_pin_count == 0U);

	env->mmio_bank_base[2] = pa_sart_beg;
	env->mmio_bank_regs[2][0x00 >> 2] = 0xFFU;
	env->mmio_bank_regs[2][0x60 >> 2] = (uint32_t)((TEST_RAM_BASE - 0x4000ULL) >> 12);
	env->mmio_bank_regs[2][0xC0 >> 2] = 8U; /* 32 KiB straddling start of RAM */
	assert(gl2_pt_dma_sart_register_mmio(&env->pt, 0, pa_sart_beg, 0x4000ULL,
					     GL2_PT_SART_MMIO_F_V4) == GL2_PT_ERR_ACCES);
	assert(env->pt.dma.sart_pin_count == 0U);

	env_destroy(env);
	env_destroy(env);
	free(fdt);
	free(env);
}

static const struct gl2_pt_dma_mmio_range *
test_find_mmio_by_pa(const struct gl2_pt_state *pt, uint64_t pa)
{
	for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
		if (pt->dma.mmio[i].pa_base == pa)
			return &pt->dma.mmio[i];
	}
	return NULL;
}

static enum gl2_pt_dart_probe_result
r5_reason_probe_cb(const void *fdt, int node, uint64_t pa, uint64_t size,
		   uint32_t dart_flags, bool may_inherit_live, void *opaque)
{
	(void)fdt;
	(void)node;
	(void)size;
	(void)dart_flags;
	(void)may_inherit_live;
	(void)opaque;
	switch (pa) {
	case 0x320000000ULL:
		return GL2_DART_PROBE_MEDIATED;
	case 0x320010000ULL:
		return GL2_DART_PROBE_MEDIATED_QUIESCED;
	case 0x320020000ULL:
		return GL2_DART_PROBE_UNMEDIATED_LOCKED;
	case 0x320030000ULL:
		return GL2_DART_PROBE_UNMEDIATED_LIVE;
	case 0x320040000ULL:
		return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
	case 0x320050000ULL:
		return GL2_DART_PROBE_UNMEDIATED_FAULT;
	default:
		return GL2_DART_PROBE_MEDIATED;
	}
}

struct mock_unpowered_probe_ctx {
	uint64_t probed_pas[8];
	int probed_nodes[8];
	size_t probed_cnt;
	bool simulate_persistent_serr;
	uint64_t serr_target_pa;
	bool serr_latched;
	uint32_t serr_iters;
};

static enum gl2_pt_dart_probe_result
mock_unpowered_probe(const void *fdt, int node, uint64_t pa, uint64_t size,
		     uint32_t dart_flags, bool may_inherit_live, void *opaque)
{
	struct mock_unpowered_probe_ctx *ctx = (struct mock_unpowered_probe_ctx *)opaque;

	(void)fdt;
	(void)node;
	(void)size;
	(void)dart_flags;
	(void)may_inherit_live;
	if (ctx->serr_latched)
		return GL2_DART_PROBE_UNMEDIATED_FAULT;
	assert(ctx->probed_cnt < 8U);
	ctx->probed_nodes[ctx->probed_cnt] = node;
	ctx->probed_pas[ctx->probed_cnt++] = pa;
	if (ctx->simulate_persistent_serr && pa == ctx->serr_target_pa) {
		volatile uint32_t cnt = 0U;
		volatile uint64_t last_elr = 0ULL;
		volatile bool latched = false;
		bool masked = false;

		while (!masked && ctx->serr_iters < 100U) {
			ctx->serr_iters++;
			masked = gl2_pt_guard_serr_record(&cnt, &last_elr,
							  GL2_PT_PROBE_SERR_LIMIT,
							  0x10000100ULL, &latched);
		}
		assert(masked && latched);
		ctx->serr_latched = true;
		return GL2_DART_PROBE_UNMEDIATED_FAULT;
	}
	return GL2_DART_PROBE_MEDIATED;
}

static const struct gl2_pt_dma_mmio_range *
find_inv_by_pa(const struct gl2_pt_state *pt, uint64_t pa)
{
	for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
		if (pt->dma.mmio[i].pa_base == pa)
			return &pt->dma.mmio[i];
	}
	return NULL;
}

static __attribute__((noinline)) void test_dma_probe_unpowered_and_serr_guard(void)
{
	/* 1. gl2_pt_guard_serr_record(): unbounded, distinct-ELR, and same-ELR latch */
	volatile uint32_t cnt = 0U;
	volatile uint64_t last_elr = 0ULL;
	volatile bool latched = false;

	for (uint32_t i = 0; i < 10U; i++)
		assert(!gl2_pt_guard_serr_record(&cnt, &last_elr, 0U, 0x1000ULL, &latched));
	assert(cnt == 10U && !latched);

	/* Two or more different-ELR SErrors do not latch; count resets to 1 each time */
	cnt = 0U; last_elr = 0ULL; latched = false;
	for (uint32_t i = 0; i < 10U; i++) {
		assert(!gl2_pt_guard_serr_record(&cnt, &last_elr, GL2_PT_PROBE_SERR_LIMIT,
						 0x2000ULL + (uint64_t)i * 4ULL, &latched));
		assert(cnt == 1U && !latched);
	}

	/* Alternating ELRs never latch with limit=2 */
	cnt = 0U; last_elr = 0ULL; latched = false;
	for (uint32_t i = 0; i < 6U; i++) {
		uint64_t elr = (i & 1U) ? 0x3004ULL : 0x3000ULL;
		assert(!gl2_pt_guard_serr_record(&cnt, &last_elr, 2U, elr, &latched));
		assert(cnt == 1U && !latched);
	}

	/* Different ELR breaks a run below limit=3 */
	cnt = 0U; last_elr = 0ULL; latched = false;
	assert(!gl2_pt_guard_serr_record(&cnt, &last_elr, 3U, 0x4000ULL, &latched));
	assert(cnt == 1U && !latched);
	assert(!gl2_pt_guard_serr_record(&cnt, &last_elr, 3U, 0x4000ULL, &latched));
	assert(cnt == 2U && !latched);
	assert(!gl2_pt_guard_serr_record(&cnt, &last_elr, 3U, 0x4004ULL, &latched));
	assert(cnt == 1U && !latched);

	/* ELR == 0 does not match initial uninitialized last_elr == 0 on first hit */
	cnt = 0U; last_elr = 0ULL; latched = false;
	assert(!gl2_pt_guard_serr_record(&cnt, &last_elr, 2U, 0ULL, &latched));
	assert(cnt == 1U && !latched);
	assert(gl2_pt_guard_serr_record(&cnt, &last_elr, 2U, 0ULL, &latched));
	assert(cnt == 2U && latched);

	/* Repeated same-ELR latches at GL2_PT_PROBE_SERR_LIMIT */
	cnt = 0U; last_elr = 0ULL; latched = false;
	bool masked = false;
	uint32_t iters = 0U;
	while (!masked && iters < 100U) {
		iters++;
		masked = gl2_pt_guard_serr_record(&cnt, &last_elr, GL2_PT_PROBE_SERR_LIMIT,
						  0x5000ULL, &latched);
	}
	assert(masked && latched && cnt == GL2_PT_PROBE_SERR_LIMIT &&
	       iters == GL2_PT_PROBE_SERR_LIMIT);

	/* 1b. gl2_pt_serr_decide(): ISR_EL1.A decision seam (all outcomes) */
	assert(gl2_pt_serr_decide(false, 0ULL, false) == GL2_PT_SERR_NONE);
	assert(gl2_pt_serr_decide(false, GL2_PT_ISR_EL1_A, true) == GL2_PT_SERR_NONE);
	assert(gl2_pt_serr_decide(true, 0ULL, false) == GL2_PT_SERR_FALLBACK_FTPM);
	assert(gl2_pt_serr_decide(true, 0ULL, true) == GL2_PT_SERR_FALLBACK_FTPM);
	assert(gl2_pt_serr_decide(true, 0xC0ULL, true) == GL2_PT_SERR_FALLBACK_FTPM);
	assert(gl2_pt_serr_decide(true, GL2_PT_ISR_EL1_A, true) == GL2_PT_SERR_REBOOT_TRIAL);
	assert(gl2_pt_serr_decide(true, GL2_PT_ISR_EL1_A | 0xC0ULL, true) ==
	       GL2_PT_SERR_REBOOT_TRIAL);
	assert(gl2_pt_serr_decide(true, GL2_PT_ISR_EL1_A, false) == GL2_PT_SERR_STOP_PROXY);
	assert(gl2_pt_serr_decide(true, GL2_PT_ISR_EL1_A | 0x40ULL, false) ==
	       GL2_PT_SERR_STOP_PROXY);

	/* 1c. gl2_pt_serr_should_unmask(): restore DAIF.A only on fallback when saved clear */
	assert(!gl2_pt_serr_should_unmask(GL2_PT_SERR_NONE, false));
	assert(!gl2_pt_serr_should_unmask(GL2_PT_SERR_NONE, true));
	assert(gl2_pt_serr_should_unmask(GL2_PT_SERR_FALLBACK_FTPM, false));
	assert(!gl2_pt_serr_should_unmask(GL2_PT_SERR_FALLBACK_FTPM, true));
	assert(!gl2_pt_serr_should_unmask(GL2_PT_SERR_REBOOT_TRIAL, false));
	assert(!gl2_pt_serr_should_unmask(GL2_PT_SERR_REBOOT_TRIAL, true));
	assert(!gl2_pt_serr_should_unmask(GL2_PT_SERR_STOP_PROXY, false));
	assert(!gl2_pt_serr_should_unmask(GL2_PT_SERR_STOP_PROXY, true));

	/* 2. DT classification rule: disabled + no/empty power-domains is never probed */
	uint8_t fdt[8192];
	assert(fdt_create_empty_tree(fdt, sizeof(fdt)) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);

	int soc = fdt_add_subnode(fdt, 0, "soc");
	assert(soc >= 0);
	assert(fdt_setprop_u32(fdt, soc, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, soc, "#size-cells", 2) == 0);
	assert(fdt_setprop_empty(fdt, soc, "ranges") == 0);

	int pmgr = fdt_add_subnode(fdt, soc, "power-management@280000000");
	assert(pmgr >= 0);
	assert(fdt_setprop_string(fdt, pmgr, "compatible", "apple,t8103-pmgr") == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#address-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#size-cells", 1) == 0);
	fdt64_t pmgr_reg[2] = { cpu_to_fdt64(0x280000000ULL), cpu_to_fdt64(0x10000ULL) };
	assert(fdt_setprop(fdt, pmgr, "reg", pmgr_reg, sizeof(pmgr_reg)) == 0);

	int ps = fdt_add_subnode(fdt, pmgr, "power-controller@100");
	assert(ps >= 0);
	assert(fdt_setprop_string(fdt, ps, "compatible", "apple,pmgr-pwrstate") == 0);
	assert(fdt_setprop_u32(fdt, ps, "#power-domain-cells", 0) == 0);
	assert(fdt_setprop_u32(fdt, ps, "phandle", 0x42U) == 0);
	fdt32_t ps_reg[2] = { cpu_to_fdt32(0x100U), cpu_to_fdt32(0x4U) };
	assert(fdt_setprop(fdt, ps, "reg", ps_reg, sizeof(ps_reg)) == 0);

	const uint64_t pa_dis_nopd = 0x412000000ULL;
	const uint64_t pa_dis_emptypd = 0x413000000ULL;
	const uint64_t pa_ok_nopd = 0x290fc0000ULL;
	const uint64_t pa_dis_pd = 0x2889a0000ULL;
	const uint64_t pa_implicit_ok = 0x290fd0000ULL;

	int n;
	fdt64_t dreg[2];

	/* fdt_add_subnode prepends; add in reverse of desired visit order */
	n = fdt_add_subnode(fdt, soc, "iommu@290fd0000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8110-dart") == 0);
	dreg[0] = cpu_to_fdt64(pa_implicit_ok); dreg[1] = cpu_to_fdt64(0x20000ULL);
	assert(fdt_setprop(fdt, n, "reg", dreg, sizeof(dreg)) == 0);

	n = fdt_add_subnode(fdt, soc, "iommu@2889a0000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_string(fdt, n, "status", "disabled") == 0);
	assert(fdt_setprop_u32(fdt, n, "power-domains", 0x42U) == 0);
	dreg[0] = cpu_to_fdt64(pa_dis_pd); dreg[1] = cpu_to_fdt64(0xc000ULL);
	assert(fdt_setprop(fdt, n, "reg", dreg, sizeof(dreg)) == 0);

	n = fdt_add_subnode(fdt, soc, "iommu@290fc0000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_string(fdt, n, "status", "okay") == 0);
	dreg[0] = cpu_to_fdt64(pa_ok_nopd); dreg[1] = cpu_to_fdt64(0xc000ULL);
	assert(fdt_setprop(fdt, n, "reg", dreg, sizeof(dreg)) == 0);

	n = fdt_add_subnode(fdt, soc, "iommu@413000000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_string(fdt, n, "status", "disabled") == 0);
	assert(fdt_setprop_empty(fdt, n, "power-domains") == 0);
	dreg[0] = cpu_to_fdt64(pa_dis_emptypd); dreg[1] = cpu_to_fdt64(0x20000ULL);
	assert(fdt_setprop(fdt, n, "reg", dreg, sizeof(dreg)) == 0);

	n = fdt_add_subnode(fdt, soc, "iommu@412000000");
	assert(n >= 0);
	assert(fdt_setprop_string(fdt, n, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_string(fdt, n, "status", "disabled") == 0);
	dreg[0] = cpu_to_fdt64(pa_dis_nopd); dreg[1] = cpu_to_fdt64(0x20000ULL);
	assert(fdt_setprop(fdt, n, "reg", dreg, sizeof(dreg)) == 0);

	assert(fdt_pack(fdt) == 0);

	struct test_env env;
	env_init_pre_activate(&env);
	struct mock_unpowered_probe_ctx ctx;
	memset(&ctx, 0, sizeof(ctx));
	size_t total = 0, unmed = 0;

	assert(gl2_pt_dma_inventory_from_fdt(&env.pt, fdt, mock_unpowered_probe,
					     &ctx, &total, &unmed) == 0);
	assert(total == 5U && unmed == 2U);
	assert(ctx.probed_cnt == 3U);
	assert(ctx.probed_pas[0] == pa_ok_nopd &&
	       ctx.probed_pas[1] == pa_dis_pd &&
	       ctx.probed_pas[2] == pa_implicit_ok);

	const struct gl2_pt_dma_mmio_range *r;
	r = find_inv_by_pa(&env.pt, pa_dis_nopd);
	assert(r && (r->state & GL2_DMA_MMIO_S_UNMEDIATED) &&
	       r->reason == GL2_DMA_INV_REASON_UNMED_POWER_FAIL);
	r = find_inv_by_pa(&env.pt, pa_dis_emptypd);
	assert(r && (r->state & GL2_DMA_MMIO_S_UNMEDIATED) &&
	       r->reason == GL2_DMA_INV_REASON_UNMED_POWER_FAIL);
	r = find_inv_by_pa(&env.pt, pa_ok_nopd);
	assert(r && !(r->state & GL2_DMA_MMIO_S_UNMEDIATED));
	r = find_inv_by_pa(&env.pt, pa_dis_pd);
	assert(r && !(r->state & GL2_DMA_MMIO_S_UNMEDIATED));
	r = find_inv_by_pa(&env.pt, pa_implicit_ok);
	assert(r && !(r->state & GL2_DMA_MMIO_S_UNMEDIATED));
	env_destroy(&env);

	/* 3. Persistent SError on first probed DART stops probing subsequent DARTs */
	env_init_pre_activate(&env);
	memset(&ctx, 0, sizeof(ctx));
	ctx.simulate_persistent_serr = true;
	ctx.serr_target_pa = pa_ok_nopd;
	total = 0; unmed = 0;

	assert(gl2_pt_dma_inventory_from_fdt(&env.pt, fdt, mock_unpowered_probe,
					     &ctx, &total, &unmed) == 0);
	assert(ctx.serr_latched && ctx.serr_iters == GL2_PT_PROBE_SERR_LIMIT);
	assert(ctx.probed_cnt == 1U && ctx.probed_pas[0] == pa_ok_nopd);
	assert(total == 5U && unmed == 5U);
	r = find_inv_by_pa(&env.pt, pa_ok_nopd);
	assert(r && (r->state & GL2_DMA_MMIO_S_UNMEDIATED) &&
	       r->reason == GL2_DMA_INV_REASON_UNMED_FAULT);
	r = find_inv_by_pa(&env.pt, pa_dis_pd);
	assert(r && (r->state & GL2_DMA_MMIO_S_UNMEDIATED) &&
	       r->reason == GL2_DMA_INV_REASON_UNMED_FAULT);
	env_destroy(&env);

	/* 4. Exact-length status check: non-NUL-terminated "okay" (len 4) is disabled */
	uint8_t fdt2[4096];
	assert(fdt_create_empty_tree(fdt2, sizeof(fdt2)) == 0);
	assert(fdt_setprop_u32(fdt2, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt2, 0, "#size-cells", 2) == 0);
	int soc2 = fdt_add_subnode(fdt2, 0, "soc");
	assert(soc2 >= 0);
	assert(fdt_setprop_u32(fdt2, soc2, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt2, soc2, "#size-cells", 2) == 0);
	assert(fdt_setprop_empty(fdt2, soc2, "ranges") == 0);
	int bad_st = fdt_add_subnode(fdt2, soc2, "iommu@414000000");
	assert(bad_st >= 0);
	assert(fdt_setprop_string(fdt2, bad_st, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop(fdt2, bad_st, "status", "okay", 4) == 0);
	dreg[0] = cpu_to_fdt64(0x414000000ULL); dreg[1] = cpu_to_fdt64(0x20000ULL);
	assert(fdt_setprop(fdt2, bad_st, "reg", dreg, sizeof(dreg)) == 0);
	assert(fdt_pack(fdt2) == 0);

	env_init_pre_activate(&env);
	memset(&ctx, 0, sizeof(ctx));
	total = 0; unmed = 0;
	assert(gl2_pt_dma_inventory_from_fdt(&env.pt, fdt2, mock_unpowered_probe,
					     &ctx, &total, &unmed) == 0);
	assert(total == 1U && unmed == 1U && ctx.probed_cnt == 0U);
	env_destroy(&env);

	/* 5. Duplicate disabled placeholder + real PD sibling: visit-order independent */
	uint16_t dup_state[2] = { 0, 0 };
	uint8_t dup_reason[2] = { 0, 0 };
	uint8_t dup_pdcnt[2] = { 0, 0 };
	for (int order = 0; order < 2; order++) {
		uint8_t dfdt[4096];
		assert(fdt_create_empty_tree(dfdt, sizeof(dfdt)) == 0);
		assert(fdt_setprop_u32(dfdt, 0, "#address-cells", 2) == 0);
		assert(fdt_setprop_u32(dfdt, 0, "#size-cells", 2) == 0);
		int dsoc = fdt_add_subnode(dfdt, 0, "soc-b");
		assert(dsoc >= 0);
		assert(fdt_setprop_u32(dfdt, dsoc, "#address-cells", 2) == 0);
		assert(fdt_setprop_u32(dfdt, dsoc, "#size-cells", 2) == 0);
		assert(fdt_setprop_empty(dfdt, dsoc, "ranges") == 0);
		int dpmgr = fdt_add_subnode(dfdt, dsoc, "power-management@280000000");
		assert(dpmgr >= 0);
		assert(fdt_setprop_string(dfdt, dpmgr, "compatible", "apple,t8103-pmgr") == 0);
		assert(fdt_setprop_u32(dfdt, dpmgr, "#address-cells", 1) == 0);
		assert(fdt_setprop_u32(dfdt, dpmgr, "#size-cells", 1) == 0);
		assert(fdt_setprop(dfdt, dpmgr, "reg", pmgr_reg, sizeof(pmgr_reg)) == 0);
		int dps = fdt_add_subnode(dfdt, dpmgr, "power-controller@100");
		assert(dps >= 0);
		assert(fdt_setprop_string(dfdt, dps, "compatible", "apple,pmgr-pwrstate") == 0);
		assert(fdt_setprop_u32(dfdt, dps, "#power-domain-cells", 0) == 0);
		assert(fdt_setprop_u32(dfdt, dps, "phandle", 0x42U) == 0);
		assert(fdt_setprop(dfdt, dps, "reg", ps_reg, sizeof(ps_reg)) == 0);

		/* fdt_add_subnode prepends; add second node first so order controls visit order */
		int dsoc2 = fdt_add_subnode(dfdt, 0, "soc-a");
		assert(dsoc2 >= 0);
		assert(fdt_setprop_u32(dfdt, dsoc2, "#address-cells", 2) == 0);
		assert(fdt_setprop_u32(dfdt, dsoc2, "#size-cells", 2) == 0);
		assert(fdt_setprop_empty(dfdt, dsoc2, "ranges") == 0);

		const char *pnames[2] = {
			order == 0 ? "soc-a" : "soc-b",
			order == 0 ? "soc-b" : "soc-a",
		};
		int ph_parent = fdt_subnode_offset(dfdt, 0, pnames[0]);
		assert(ph_parent >= 0);
		int ph_node = fdt_add_subnode(dfdt, ph_parent, "iommu@411000000");
		assert(ph_node >= 0);
		assert(fdt_setprop_string(dfdt, ph_node, "compatible", "apple,t8110-dart") == 0);
		assert(fdt_setprop_string(dfdt, ph_node, "status", "disabled") == 0);
		dreg[0] = cpu_to_fdt64(0x411000000ULL); dreg[1] = cpu_to_fdt64(0x20000ULL);
		assert(fdt_setprop(dfdt, ph_node, "reg", dreg, sizeof(dreg)) == 0);

		int real_parent = fdt_subnode_offset(dfdt, 0, pnames[1]);
		assert(real_parent >= 0);
		int real_node = fdt_add_subnode(dfdt, real_parent, "iommu@411000000");
		assert(real_node >= 0);
		assert(fdt_setprop_string(dfdt, real_node, "compatible", "apple,t8110-dart") == 0);
		assert(fdt_setprop_string(dfdt, real_node, "status", "disabled") == 0);
		assert(fdt_setprop_u32(dfdt, real_node, "power-domains", 0x42U) == 0);
		assert(fdt_setprop(dfdt, real_node, "reg", dreg, sizeof(dreg)) == 0);
		assert(fdt_pack(dfdt) == 0);

		int exp_ph_off = fdt_subnode_offset(dfdt, fdt_subnode_offset(dfdt, 0, pnames[0]),
						    "iommu@411000000");
		int exp_real_off = fdt_subnode_offset(dfdt, fdt_subnode_offset(dfdt, 0, pnames[1]),
						      "iommu@411000000");
		assert(exp_ph_off >= 0 && exp_real_off >= 0 && exp_ph_off != exp_real_off);
		if (order == 0)
			assert(exp_ph_off < exp_real_off);
		else
			assert(exp_real_off < exp_ph_off);

		env_init_pre_activate(&env);
		memset(&ctx, 0, sizeof(ctx));
		total = 0; unmed = 0;
		assert(gl2_pt_dma_inventory_from_fdt(&env.pt, dfdt, mock_unpowered_probe,
						     &ctx, &total, &unmed) == 0);
		assert(total == 1U && unmed == 0U && ctx.probed_cnt == 1U);
		assert(ctx.probed_pas[0] == 0x411000000ULL);
		assert(ctx.probed_nodes[0] == exp_real_off);
		r = find_inv_by_pa(&env.pt, 0x411000000ULL);
		assert(r && !(r->state & GL2_DMA_MMIO_S_UNMEDIATED) && r->pd_count == 1U);
		dup_state[order] = r->state;
		dup_reason[order] = r->reason;
		dup_pdcnt[order] = r->pd_count;
		env_destroy(&env);
	}
	assert(dup_state[0] == dup_state[1] && dup_reason[0] == dup_reason[1] &&
	       dup_pdcnt[0] == dup_pdcnt[1]);
}

static __attribute__((noinline)) void test_dma_inventory_reasons_and_caps(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	uint8_t *fdt = calloc(1, 16384);
	const uint64_t t8110_f = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT;

	assert(env && fdt);
	env_init_pre_activate(env);

	uint64_t cap_off = 0, cap_sz = 0;

	assert(gl2_pt_get_caps(&env->pt, GL2_PT_CAP_DMA_INV_RO_OFF, &cap_off) == GL2_PT_OK);
	assert(gl2_pt_get_caps(&env->pt, GL2_PT_CAP_DMA_INV_RO_SIZE, &cap_sz) == GL2_PT_OK);
	assert(cap_off == GL2_PT_DMA_INV_RO_OFF);
	assert(cap_sz == sizeof(struct gl2_pt_dma_inv_view));
	assert(cap_sz == GL2_PT_DMA_INV_RO_SIZE);

	assert(fdt_create(fdt, 16384) == 0);
	assert(fdt_finish_reservemap(fdt) == 0);
	assert(fdt_begin_node(fdt, "") == 0);
	assert(fdt_property_u32(fdt, "#address-cells", 2) == 0);
	assert(fdt_property_u32(fdt, "#size-cells", 2) == 0);
	assert(fdt_end_node(fdt) == 0);
	assert(fdt_finish(fdt) == 0);
	assert(fdt_open_into(fdt, fdt, 16384) == 0);

	int soc = fdt_add_subnode(fdt, 0, "soc");

	assert(soc >= 0);
	assert(fdt_setprop_u32(fdt, soc, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, soc, "#size-cells", 2) == 0);
	assert(fdt_setprop(fdt, soc, "ranges", NULL, 0) == 0);

	const struct {
		const char *name;
		uint64_t pa;
		uint64_t sz;
		const char *compat;
		const char *prop;
		uint32_t ph;
	} nodes[] = {
		{ "iommu@320000000", 0x320000000ULL, 0x4000ULL, "apple,t8110-dart", NULL, 0 },
		{ "iommu@320010000", 0x320010000ULL, 0x4000ULL, "apple,t8110-dart", NULL, 0 },
		{ "iommu@320020000", 0x320020000ULL, 0x4000ULL, "apple,t8110-dart", NULL, 0 },
		{ "iommu@320030000", 0x320030000ULL, 0x4000ULL, "apple,t8110-dart", NULL, 0 },
		{ "iommu@320040000", 0x320040000ULL, 0x4000ULL, "apple,t8110-dart", NULL, 0 },
		{ "iommu@320050000", 0x320050000ULL, 0x4000ULL, "apple,t8110-dart", NULL, 0 },
		{ "iommu@320060000", 0x320060000ULL, 0x4000ULL, "apple,t8110-dart", NULL, 0 },
		{ "iommu@320070000", 0x320070000ULL, 0x4000ULL, "apple,t8152-dart-gen3", NULL, 0 },
		{ "iommu@320080000", 0x320080000ULL, 0x1000ULL, "apple,t8110-dart", NULL, 0 },
		{ "iommu@320090000", 0x320090000ULL, 0x4000ULL, "apple,t8110-dart", "apple,bypass-sids", 0 },
		{ "iommu@3200a0000", 0x3200a0000ULL, 0x4000ULL, "apple,t8110-dart", NULL, 77 },
	};
	for (size_t i = 0; i < sizeof(nodes) / sizeof(nodes[0]); i++) {
		int n = fdt_add_subnode(fdt, soc, nodes[i].name);

		assert(n >= 0);
		assert(fdt_setprop_string(fdt, n, "compatible", nodes[i].compat) == 0);
		test_dma_fdt_add_reg64(fdt, n, nodes[i].pa, nodes[i].sz);
		if (nodes[i].prop)
			assert(fdt_setprop_u32(fdt, n, nodes[i].prop, 0) == 0);
		if (nodes[i].ph) {
			assert(fdt_setprop_u32(fdt, n, "phandle", nodes[i].ph) == 0);
			assert(fdt_setprop_u32(fdt, n, "#iommu-cells", 1) == 0);
		}
	}
	int sep = fdt_add_subnode(fdt, soc, "mtp@3200b0000");

	assert(sep >= 0);
	assert(fdt_setprop_string(fdt, sep, "compatible", "apple,t8132-mtp") == 0);
	fdt32_t iom[2] = { cpu_to_fdt32(77), cpu_to_fdt32(0) };

	assert(fdt_setprop(fdt, sep, "iommus", iom, sizeof(iom)) == 0);
	assert(fdt_pack(fdt) == 0);

	size_t total = 0, unmed = 0;

	assert(gl2_pt_dma_inventory_from_fdt(&env->pt, fdt, r5_reason_probe_cb, NULL,
					     &total, &unmed) == 0);
	assert(total == 11U);
	assert(unmed == 8U); /* 2,3,4,5 + 7,8,9,a */

	const struct gl2_pt_dma_mmio_range *r;

	r = test_find_mmio_by_pa(&env->pt, 0x320000000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_MEDIATED && !(r->state & GL2_DMA_MMIO_S_UNMEDIATED));
	r = test_find_mmio_by_pa(&env->pt, 0x320010000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_MEDIATED_QUIESCED && !(r->state & GL2_DMA_MMIO_S_UNMEDIATED));
	r = test_find_mmio_by_pa(&env->pt, 0x320020000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_UNMED_LOCKED && (r->state & GL2_DMA_MMIO_S_UNMEDIATED));
	r = test_find_mmio_by_pa(&env->pt, 0x320030000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_UNMED_LIVE_USB && (r->state & GL2_DMA_MMIO_S_UNMEDIATED));
	r = test_find_mmio_by_pa(&env->pt, 0x320040000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_UNMED_POWER_FAIL && (r->state & GL2_DMA_MMIO_S_UNMEDIATED));
	r = test_find_mmio_by_pa(&env->pt, 0x320050000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_UNMED_FAULT && (r->state & GL2_DMA_MMIO_S_UNMEDIATED));
	r = test_find_mmio_by_pa(&env->pt, 0x320070000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_UNMED_COMPAT);
	r = test_find_mmio_by_pa(&env->pt, 0x320080000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_UNMED_GEOMETRY);
	r = test_find_mmio_by_pa(&env->pt, 0x320090000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_UNMED_DT_PROP);
	r = test_find_mmio_by_pa(&env->pt, 0x3200a0000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_UNMED_CONSUMER);

	/* Claim-time lock discovery updates reason to UNMED_LOCKED_CLAIM */
	env->pt.active = 1U;
	env->mmio_bank_base[0] = 0x320060000ULL;
	env->mmio_bank_regs[0][0x200 >> 2] = 1U; /* PROTECT */
	env->mmio_bank_regs[0][0x208 >> 2] = 1U; /* PROTECT_LOCK */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, 0x320060000ULL, 0x4000ULL, t8110_f) ==
	       GL2_PT_ERR_ACCES);
	r = test_find_mmio_by_pa(&env->pt, 0x320060000ULL);
	assert(r && r->reason == GL2_DMA_INV_REASON_UNMED_LOCKED_CLAIM &&
	       !(r->state & GL2_DMA_MMIO_S_UNMEDIATED));

	/* Quiesced DART claims cleanly */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, 0x320010000ULL, 0x4000ULL, t8110_f) ==
	       GL2_PT_OK);

	env_destroy(env);
	env_destroy(env);
	free(fdt);
	free(env);
}

struct r6_mmio_ctx {
	uint64_t ps_pa;
	uint32_t ps_val;
	uint64_t dart_pa;
	uint32_t dart_reads;
	bool dart_locked;
	uint32_t sid0_tcr;
	uint32_t sid0_ttbr;
	uint32_t tlb_flushes;
};

static uint32_t r6_mmio_read32(uint64_t mon_va, uint64_t pa, void *opaque)
{
	struct r6_mmio_ctx *c = (struct r6_mmio_ctx *)opaque;

	(void)mon_va;
	if (c->ps_pa && pa == c->ps_pa)
		return c->ps_val;
	if (c->dart_pa && pa >= c->dart_pa && pa < c->dart_pa + 0x4000ULL) {
		uint64_t off = pa - c->dart_pa;

		c->dart_reads++;
		if (off == 0x0CULL)
			return 4U; /* num_sids = 4 */
		if (off == 0x200ULL || off == 0x208ULL)
			return c->dart_locked ? 1U : 0U;
		if (off == 0x1000ULL)
			return c->sid0_tcr;
		if (off == 0x1400ULL)
			return c->sid0_ttbr;
	}
	return 0U;
}

static void r6_mmio_write32(uint64_t mon_va, uint64_t pa, uint32_t val, void *opaque)
{
	struct r6_mmio_ctx *c = (struct r6_mmio_ctx *)opaque;

	(void)mon_va;
	if (c->dart_pa && pa >= c->dart_pa && pa < c->dart_pa + 0x4000ULL) {
		uint64_t off = pa - c->dart_pa;

		if (off == 0x1000ULL)
			c->sid0_tcr = val;
		else if (off == 0x1400ULL)
			c->sid0_ttbr = val;
		else if (off == 0x80ULL && val == 0U)
			c->tlb_flushes++;
	}
}

static enum gl2_pt_dart_probe_result
r6_defer_usb_probe(const void *fdt, int node, uint64_t pa, uint64_t size,
		   uint32_t dart_flags, bool may_inherit_live, void *opaque)
{
	(void)fdt;
	(void)node;
	(void)pa;
	(void)size;
	(void)dart_flags;
	(void)opaque;
	if (may_inherit_live)
		return GL2_DART_PROBE_DEFER_USB;
	return GL2_DART_PROBE_MEDIATED;
}

__attribute__((noinline))
static void test_dma_fdt_ranges_leaf_and_adopt_gating(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	void *fdt = calloc(1, 16384);
	const uint64_t t8110_f = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT;
	const uint64_t pa_dart = 0x390f00000ULL;
	const uint64_t pa_unmed = 0x394800000ULL;
	const uint64_t pa_usb = 0x402f00000ULL;
	const uint64_t pa_pmgr = 0x380700000ULL;
	const uint64_t pa_ps = pa_pmgr + 0x100ULL;

	assert(env && fdt);

	/* 1. Untranslatable reg[0] (missing ranges and partial-span ranges) fails closed */
	for (int kind = 0; kind < 2; kind++) {
		env_init_pre_activate(env);
		assert(fdt_create_empty_tree(fdt, 16384) == 0);
		assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
		assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);
		int bus = fdt_add_subnode(fdt, 0, "bad-bus");

		assert(bus >= 0);
		assert(fdt_setprop_u32(fdt, bus, "#address-cells", 2) == 0);
		assert(fdt_setprop_u32(fdt, bus, "#size-cells", 2) == 0);
		if (kind == 1) {
			fdt32_t rng[6] = {
				cpu_to_fdt32(0), cpu_to_fdt32(0x10000U),
				cpu_to_fdt32(3), cpu_to_fdt32(0x98000000U),
				cpu_to_fdt32(0), cpu_to_fdt32(0x4000U),
			};
			assert(fdt_setprop(fdt, bus, "ranges", rng, sizeof(rng)) == 0);
		}
		int dn = fdt_add_subnode(fdt, bus, "iommu@10000");

		assert(dn >= 0);
		assert(fdt_setprop_string(fdt, dn, "compatible", "apple,t8132-dart") == 0);
		test_dma_fdt_add_reg64(fdt, dn, 0x10000ULL, 0x8000ULL);
		assert(fdt_pack(fdt) == 0);
		assert(gl2_pt_dma_inventory_from_fdt(&env->pt, fdt, NULL, NULL, NULL, NULL) == -1);
		env_destroy(env);
	}

	/* 2. gl2_dt_pmgr_domain_is_protected walks ancestors and detects cycles */
	{
		assert(fdt_create_empty_tree(fdt, 16384) == 0);
		int p_fw = fdt_add_subnode(fdt, 0, "pd-fw");
		int p_cs = fdt_add_subnode(fdt, 0, "pd-cs");
		int p_inh = fdt_add_subnode(fdt, 0, "pd-inh");
		int p_ok = fdt_add_subnode(fdt, 0, "pd-ok");
		int p_cyc = fdt_add_subnode(fdt, 0, "pd-cyc");

		assert(p_fw >= 0 && p_cs >= 0 && p_inh >= 0 && p_ok >= 0 && p_cyc >= 0);
		p_fw = fdt_subnode_offset(fdt, 0, "pd-fw");
		assert(fdt_setprop_u32(fdt, p_fw, "phandle", 0x10U) == 0);
		assert(fdt_setprop_empty(fdt, p_fw, "apple,firmware-owned") == 0);
		p_cs = fdt_subnode_offset(fdt, 0, "pd-cs");
		assert(fdt_setprop_u32(fdt, p_cs, "phandle", 0x11U) == 0);
		assert(fdt_setprop_empty(fdt, p_cs, "apple,consumer-switched") == 0);
		p_inh = fdt_subnode_offset(fdt, 0, "pd-inh");
		assert(fdt_setprop_u32(fdt, p_inh, "phandle", 0x12U) == 0);
		assert(fdt_setprop_empty(fdt, p_inh, "apple,inherited-on") == 0);
		p_ok = fdt_subnode_offset(fdt, 0, "pd-ok");
		assert(fdt_setprop_u32(fdt, p_ok, "phandle", 0x13U) == 0);
		p_cyc = fdt_subnode_offset(fdt, 0, "pd-cyc");
		assert(fdt_setprop_u32(fdt, p_cyc, "phandle", 0x14U) == 0);
		assert(fdt_setprop_u32(fdt, p_cyc, "power-domains", 0x14U) == 0);

		int c_fw = fdt_add_subnode(fdt, 0, "c-fw");
		assert(fdt_setprop_u32(fdt, c_fw, "power-domains", 0x10U) == 0);
		int c_cs = fdt_add_subnode(fdt, 0, "c-cs");
		assert(fdt_setprop_u32(fdt, c_cs, "power-domains", 0x11U) == 0);
		int c_inh = fdt_add_subnode(fdt, 0, "c-inh");
		assert(fdt_setprop_u32(fdt, c_inh, "power-domains", 0x12U) == 0);
		int c_ok = fdt_add_subnode(fdt, 0, "c-ok");
		assert(fdt_setprop_u32(fdt, c_ok, "power-domains", 0x13U) == 0);
		assert(fdt_pack(fdt) == 0);

		bool inh = false;

		assert(gl2_dt_pmgr_domain_is_protected(fdt, fdt_subnode_offset(fdt, 0, "c-fw"), &inh));
		assert(gl2_dt_pmgr_domain_is_protected(fdt, fdt_subnode_offset(fdt, 0, "c-cs"), &inh));
		assert(!gl2_dt_pmgr_domain_is_protected(fdt, fdt_subnode_offset(fdt, 0, "c-inh"), &inh));
		assert(inh);
		assert(!gl2_dt_pmgr_domain_is_protected(fdt, fdt_subnode_offset(fdt, 0, "c-ok"), &inh));
		assert(!inh);
		assert(gl2_dt_pmgr_domain_is_protected(fdt, fdt_subnode_offset(fdt, 0, "pd-cyc"), &inh));
	}

	/* 3. Sealed DT leaf_mmio[] + DEFER_USB tunables/pd_psregs */
	env_init_pre_activate(env);
	assert(fdt_create_empty_tree(fdt, 16384) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);
	{
		int pmgr = fdt_add_subnode(fdt, 0, "pmgr@380700000");

		assert(pmgr >= 0);
		assert(fdt_setprop_string(fdt, pmgr, "compatible", "apple,t8103-pmgr") == 0);
		assert(fdt_setprop_u32(fdt, pmgr, "#address-cells", 1) == 0);
		assert(fdt_setprop_u32(fdt, pmgr, "#size-cells", 1) == 0);
		test_dma_fdt_add_reg64(fdt, pmgr, pa_pmgr, 0x4000ULL);
		int ps = fdt_add_subnode(fdt, pmgr, "power-controller@100");

		assert(ps >= 0);
		assert(fdt_setprop_string(fdt, ps, "compatible", "apple,t8103-pmgr-pwrstate") == 0);
		assert(fdt_setprop_u32(fdt, ps, "#power-domain-cells", 0) == 0);
		assert(fdt_setprop_u32(fdt, ps, "phandle", 0x30U) == 0);
		fdt32_t preg[2] = { cpu_to_fdt32(0x100U), cpu_to_fdt32(4U) };
		assert(fdt_setprop(fdt, ps, "reg", preg, sizeof(preg)) == 0);

		int dn = fdt_add_subnode(fdt, 0, "iommu@390f00000");
		assert(fdt_setprop_string(fdt, dn, "compatible", "apple,t8132-dart") == 0);
		assert(fdt_setprop_u32(fdt, dn, "phandle", 0x40U) == 0);
		assert(fdt_setprop_u32(fdt, dn, "#iommu-cells", 1) == 0);
		assert(fdt_setprop_u32(fdt, dn, "power-domains", 0x30U) == 0);
		test_dma_fdt_add_reg64(fdt, dn, pa_dart, 0x4000ULL);

		int un = fdt_add_subnode(fdt, 0, "iommu@394800000");
		assert(fdt_setprop_string(fdt, un, "compatible", "apple,t8110-dart") == 0);
		assert(fdt_setprop_u32(fdt, un, "apple,bypass-sids", 0) == 0);
		test_dma_fdt_add_reg64(fdt, un, pa_unmed, 0x4000ULL);
		fdt64_t udapf[2] = { cpu_to_fdt64(0x299000000ULL), cpu_to_fdt64(0x299003fffULL) };
		assert(fdt_setprop(fdt, un, "apple,dapf-ranges", udapf, sizeof(udapf)) == 0);

		int usbd = fdt_add_subnode(fdt, 0, "iommu@402f00000");
		assert(fdt_setprop_string(fdt, usbd, "compatible", "apple,t8132-dart") == 0);
		assert(fdt_setprop_u32(fdt, usbd, "phandle", 0x41U) == 0);
		assert(fdt_setprop_u32(fdt, usbd, "#iommu-cells", 1) == 0);
		assert(fdt_setprop_u32(fdt, usbd, "power-domains", 0x30U) == 0);
		test_dma_fdt_add_reg64(fdt, usbd, pa_usb, 0x4000ULL);
		fdt32_t tun[3] = { cpu_to_fdt32(0x20cU), cpu_to_fdt32(1U), cpu_to_fdt32(1U) };
		assert(fdt_setprop(fdt, usbd, "apple,tunable", tun, sizeof(tun)) == 0);

		int usb = fdt_add_subnode(fdt, 0, "usb@1");
		assert(fdt_setprop_string(fdt, usb, "compatible", "snps,dwc3") == 0);
		fdt32_t uiom[2] = { cpu_to_fdt32(0x41U), cpu_to_fdt32(0U) };
		assert(fdt_setprop(fdt, usb, "iommus", uiom, sizeof(uiom)) == 0);

		int aop = fdt_add_subnode(fdt, 0, "aop@1");
		assert(fdt_setprop_u32(fdt, aop, "phandle", 0x50U) == 0);
		fdt32_t aiom[2] = { cpu_to_fdt32(0x40U), cpu_to_fdt32(0U) };
		assert(fdt_setprop(fdt, aop, "iommus", aiom, sizeof(aiom)) == 0);

		int isp = fdt_add_subnode(fdt, 0, "isp@1");
		assert(fdt_setprop(fdt, isp, "iommus", aiom, sizeof(aiom)) == 0);
		fdt64_t idapf[4] = {
			cpu_to_fdt64(0ULL), cpu_to_fdt64(0xffffffffULL), /* start==0 skipped */
			cpu_to_fdt64(0x220004000ULL), cpu_to_fdt64(0x220017fffULL),
		};
		assert(fdt_setprop(fdt, isp, "apple,dapf-ranges", idapf, sizeof(idapf)) == 0);

		/*
		 * A PMP coprocessor behind the mediated DART: its plain window is
		 * allowlisted, the one over the mediated DART is left out, and a
		 * disabled or unmediated one adds nothing.
		 */
		int pmp = fdt_add_subnode(fdt, 0, "coprocessor@2a0000000");
		assert(fdt_setprop_string(fdt, pmp, "compatible", "apple,pmp") == 0);
		assert(fdt_setprop(fdt, pmp, "iommus", aiom, sizeof(aiom)) == 0);
		fdt64_t preg2[4] = {
			cpu_to_fdt64(0x2a0000000ULL), cpu_to_fdt64(0x4000ULL),
			cpu_to_fdt64(pa_dart), cpu_to_fdt64(0x4000ULL),
		};
		assert(fdt_setprop(fdt, pmp, "reg", preg2, sizeof(preg2)) == 0);
		int pmp_off = fdt_add_subnode(fdt, 0, "coprocessor@2a1000000");
		assert(fdt_setprop_string(fdt, pmp_off, "compatible", "apple,pmp") == 0);
		assert(fdt_setprop_string(fdt, pmp_off, "status", "disabled") == 0);
		assert(fdt_setprop(fdt, pmp_off, "iommus", aiom, sizeof(aiom)) == 0);
		test_dma_fdt_add_reg64(fdt, pmp_off, 0x2a1000000ULL, 0x4000ULL);
		int pmp_un = fdt_add_subnode(fdt, 0, "coprocessor@2a2000000");
		assert(fdt_setprop_string(fdt, pmp_un, "compatible", "apple,pmp") == 0);
		test_dma_fdt_add_reg64(fdt, pmp_un, 0x2a2000000ULL, 0x4000ULL);

		int resv = fdt_add_subnode(fdt, 0, "reserved-memory");
		assert(fdt_setprop_u32(fdt, resv, "#address-cells", 2) == 0);
		assert(fdt_setprop_u32(fdt, resv, "#size-cells", 2) == 0);
		assert(fdt_setprop_empty(fdt, resv, "ranges") == 0);
		int am = fdt_add_subnode(fdt, resv, "asc-mmio@388020000");
		assert(fdt_setprop_string(fdt, am, "compatible", "apple,asc-mmio") == 0);
		test_dma_fdt_add_reg64(fdt, am, 0x388020000ULL, 0x8000ULL);
		uint8_t ia[20];
		fdt32_t ia_ph = cpu_to_fdt32(0x50U);
		fdt64_t ia_iova = cpu_to_fdt64(0x388020000ULL);
		fdt64_t ia_sz = cpu_to_fdt64(0x8000ULL);
		memcpy(ia, &ia_ph, 4);
		memcpy(ia + 4, &ia_iova, 8);
		memcpy(ia + 12, &ia_sz, 8);
		assert(fdt_setprop(fdt, am, "iommu-addresses", ia, sizeof(ia)) == 0);
	}
	assert(fdt_pack(fdt) == 0);

	size_t total = 0, unmed = 0;
	assert(gl2_pt_dma_inventory_from_fdt(&env->pt, fdt, r6_defer_usb_probe,
					     NULL, &total, &unmed) == 0);
	assert(total == 3U && unmed == 2U);
	assert(env->pt.dma.leaf_mmio_count == 3U);
	{
		bool saw_pmp = false;

		for (uint32_t i = 0; i < env->pt.dma.leaf_mmio_count; i++) {
			uint64_t lb = env->pt.dma.leaf_mmio[i].pa_base;
			uint64_t ls = env->pt.dma.leaf_mmio[i].size;

			assert(!(pa_dart >= lb && pa_dart - lb < ls));
			assert(lb != 0x2a1000000ULL && lb != 0x2a2000000ULL);
			if (lb == 0x2a0000000ULL && ls == GL2_PT_PAGE_SIZE)
				saw_pmp = true;
		}
		assert(saw_pmp);
	}

	/* Verify DEFER_USB recorded tunable and pd_psreg */
	bool saw_usb = false, saw_med = false;
	for (uint32_t i = 0; i < env->pt.dma.mmio_count; i++) {
		const struct gl2_pt_dma_mmio_range *r = &env->pt.dma.mmio[i];

		if (r->pa_base == pa_usb) {
			assert((r->state & (GL2_DMA_MMIO_S_UNMEDIATED |
					    GL2_DMA_MMIO_S_DEFER_USB)) ==
			       (GL2_DMA_MMIO_S_UNMEDIATED | GL2_DMA_MMIO_S_DEFER_USB));
			assert(r->tun_count == 1U && r->pd_count == 1U);
			saw_usb = true;
		} else if (r->pa_base == pa_dart) {
			assert((r->state & GL2_DMA_MMIO_S_PROBED) != 0U);
			assert(r->pd_count == 1U &&
			       env->pt.dma.pd_psregs[r->pd_start] == pa_ps);
			saw_med = true;
		}
	}
	assert(saw_usb && saw_med);

	/* 4. gl2_pt_dma_adopt_finalize PMGR gating & active quiesce */
	struct r6_mmio_ctx mctx;
	struct gl2_pt_host_ops hops = { 0 };

	memset(&mctx, 0, sizeof(mctx));
	mctx.ps_pa = pa_ps;
	mctx.dart_pa = pa_dart;
	hops.mmio_read32 = r6_mmio_read32;
	hops.mmio_write32 = r6_mmio_write32;
	env->pt.host_ops = &hops;
	env->pt.host_opaque = &mctx;

	/* CLKGATE (0x4) -> fail ADOPT and keep mon_mmio_next_slot rolled back */
	mctx.ps_val = 0x44U;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_ERR_ACCES);
	assert(mctx.dart_reads == 0U && env->pt.dma.mon_mmio_next_slot == 0U);

	/* PWRGATE (0x0) -> skip DART MMIO and succeed */
	mctx.ps_val = 0x00U;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
	assert(mctx.dart_reads == 0U);

	/* ACTIVE (0xf) + locked -> fail ADOPT and roll back */
	mctx.ps_val = 0xFFU;
	mctx.dart_locked = true;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_ERR_ACCES);
	assert(mctx.dart_reads > 0U && env->pt.dma.mon_mmio_next_slot == 0U);

	/* ACTIVE (0xf) + stale bypass TCR=0x6 -> quiesce and flush */
	mctx.dart_locked = false;
	mctx.sid0_tcr = 0x6U;
	mctx.sid0_ttbr = 0x12345U;
	mctx.tlb_flushes = 0U;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
	assert(mctx.sid0_tcr == 0U && mctx.sid0_ttbr == 0U && mctx.tlb_flushes == 1U);

	/* Verify H1/H2 DART leaf MMIO allowlist with and without F_MMIO */
	env->pt.active = 1U;
	const uint64_t pfn_l3 = 325;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 0,
					   mk_dart2_pte(0x388020000ULL), 3) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 1,
					   mk_dart2_pte(0x388024000ULL),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 2,
					   mk_dart2_pte(0x220004000ULL), 3) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 3,
					   mk_dart2_pte(0x220014000ULL), 3) == GL2_PT_OK);
	/* Neighbors, arbitrary MMIO, and unmediated DART's dapf-ranges all refused even with F_MMIO */
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 4,
					   mk_dart2_pte(0x38801c000ULL),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 4,
					   mk_dart2_pte(0x388028000ULL),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 4,
					   mk_dart2_pte(0x220018000ULL),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 4,
					   mk_dart2_pte(0x381204000ULL),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 4,
					   mk_dart2_pte(0x299000000ULL),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	/* Mediated DART's own MMIO window refused even if manually injected into leaf_mmio */
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 4,
					   mk_dart2_pte(pa_dart),
					   3 | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);

	/* 5. hw-locked-claim keeps UNMEDIATED clear for PROBED DART, sets it for unprobed */
	const uint64_t pfn_kl0 = 326, pfn_kl1 = 327, pfn_kl2 = 328, pfn_kl3 = 329;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	env->pt.kernel_root_pa = pfn_pa(pfn_kl0);

	mctx.dart_locked = true;
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_dart, 0x4000ULL,
					     t8110_f) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_mmio_overlaps(&env->pt, pa_dart, 0x4000ULL));
	for (uint32_t i = 0; i < env->pt.dma.mmio_count; i++) {
		if (env->pt.dma.mmio[i].pa_base == pa_dart) {
			assert(!(env->pt.dma.mmio[i].state & GL2_DMA_MMIO_S_UNMEDIATED));
			assert(env->pt.dma.mmio[i].reason ==
			       GL2_DMA_INV_REASON_UNMED_LOCKED_CLAIM);
			/* Now test unprobed entry -> allowed to downgrade to UNMEDIATED */
			env->pt.dma.mmio[i].state &= ~GL2_DMA_MMIO_S_PROBED;
		}
	}
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_dart, 0x4000ULL,
					     t8110_f) == GL2_PT_ERR_OPNOTSUPP);
	assert(!gl2_pt_dma_mmio_overlaps(&env->pt, pa_dart, 0x4000ULL));

	/* 6. leaf_mmio_add interval merge & sensitive-overlap rejection */
	env_destroy(env);
	env_init_pre_activate(env);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_dart, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, false) == 0);
	assert(gl2_pt_dma_leaf_mmio_add(&env->pt, 0x200000000ULL, 0x4000ULL) == 0);
	assert(gl2_pt_dma_leaf_mmio_add(&env->pt, 0x200008000ULL, 0x4000ULL) == 0);
	assert(env->pt.dma.leaf_mmio_count == 2U);
	assert(gl2_pt_dma_leaf_mmio_add(&env->pt, 0x200004000ULL, 0x4000ULL) == 0);
	assert(env->pt.dma.leaf_mmio_count == 1U &&
	       env->pt.dma.leaf_mmio[0].pa_base == 0x200000000ULL &&
	       env->pt.dma.leaf_mmio[0].size == 0xC000ULL);
	assert(gl2_pt_dma_leaf_mmio_add(&env->pt, pa_dart, 0x4000ULL) == -1);
	assert(gl2_pt_dma_leaf_mmio_add(&env->pt, env->pt.boot.carveout_pa, 0x4000ULL) == -1);
	/* RAM overlap is ignored (returns 0, not added) */
	assert(gl2_pt_dma_leaf_mmio_add(&env->pt, env->pt.boot.ram_base + 0x100000ULL,
					0x4000ULL) == 0);
	assert(env->pt.dma.leaf_mmio_count == 1U);

	env_destroy(env);
	free(fdt);
	free(env);
}

struct dma_mmio_ctx {
	uint64_t ps_pa[GL2_PT_PROBE_MAX_PDS];
	uint32_t ps_val[GL2_PT_PROBE_MAX_PDS];
	uint64_t dart_pa[2];
	uint32_t dart_reads[2];
	uint32_t dart_writes[2];
	uint32_t dart_version[2];
	bool inject_param;
	uint32_t param_off, param_val;
	bool gate_after_streams;
	uint64_t fail_probe_pa;
	bool dart_locked[2];
	bool ttbr_ro[2];
	bool ttbr_partial_latch[2];
	bool ttbr_clear_stuck[2];
	bool ttbr_clear_third[2];
	bool tcr_ro[2];
	bool tlb_busy[2];
	uint32_t last_tlb_cmd[2];
	uint32_t tlb_cmd_count[2];
	bool has_ctc[2];
	uint32_t ctc_flush_count[2];
	bool ctc_before_tlb[2];
	uint32_t sid0_tcr[2];
	uint32_t sid0_ttbr[2];
	uint32_t sid1_tcr[2];
	uint32_t sid1_ttbr[2];
	uint32_t dart1_tcr0;
	uint32_t dart1_ttbr0[4];
	bool dart1_tcr0_ro;
	bool dart1_ttbr0_ro[4];
	bool is_dart1[2];
	bool use_tlb;
	bool tlb_valid[GL2_PT_MON_MMIO_SLOTS];
	uint64_t tlb_pa[GL2_PT_MON_MMIO_SLOTS];
	uint64_t tlbi_count;
};

static void dma_host_tlbi_all(void *opaque)
{
	struct dma_mmio_ctx *c = (struct dma_mmio_ctx *)opaque;

	c->tlbi_count++;
	memset(c->tlb_valid, 0, sizeof(c->tlb_valid));
}

static uint32_t dma_host_mmio_read32(uint64_t mon_va, uint64_t pa, void *opaque)
{
	struct dma_mmio_ctx *c = (struct dma_mmio_ctx *)opaque;

	if (c->use_tlb)
		pa = host_mon_tlb_xlat(c->tlb_valid, c->tlb_pa, mon_va, pa);
	for (unsigned int i = 0; i < GL2_PT_PROBE_MAX_PDS; i++)
		if (c->ps_pa[i] && pa == c->ps_pa[i])
			return c->ps_val[i];
	for (int i = 0; i < 2; i++) {
		if (c->dart_pa[i] && pa >= c->dart_pa[i] && pa < c->dart_pa[i] + 0x4000ULL) {
			uint64_t off = pa - c->dart_pa[i];

			c->dart_reads[i]++;
			if (c->is_dart1[i]) {
				if (off == 0x20ULL)
					return c->tlb_busy[i] ? (1U << 2) : 0U;
				if (off == 0x60ULL)
					return c->dart_locked[i] ? (1U << 15) : 0U;
				if (off == 0x100ULL)
					return c->dart1_tcr0;
				if (off >= 0x200ULL && off < 0x210ULL)
					return c->dart1_ttbr0[(off - 0x200ULL) >> 2];
				return 0U;
			}
			if (c->inject_param && c->param_off == off)
				return c->param_val;
			if (off == 0)
				return 14U << 24;
			if (off == 0x04ULL)
				return (1U << 16) | (c->has_ctc[i] ? (1U << 4) : 0U);
			if (off == 0x140c && c->gate_after_streams)
				c->ps_val[0] = 0x300;
			if (off == 0x08ULL)
				return c->dart_version[i];
			if (off == 0x0CULL)
				return 4U;
			if (off == 0x80ULL)
				return c->tlb_busy[i] ? ((1U << 31) | (1U << 2)) : 0U;
			if (off == 0x200ULL || off == 0x208ULL)
				return c->dart_locked[i] ? 1U : 0U;
			if (off == 0x1000ULL)
				return c->sid0_tcr[i];
			if (off == 0x1004ULL)
				return c->sid1_tcr[i];
			if (off == 0x1400ULL)
				return c->sid0_ttbr[i];
			if (off == 0x1404ULL)
				return c->sid1_ttbr[i];
		}
	}
	return 0U;
}

static void dma_host_mmio_write32(uint64_t mon_va, uint64_t pa, uint32_t val, void *opaque)
{
	struct dma_mmio_ctx *c = (struct dma_mmio_ctx *)opaque;

	if (c->use_tlb)
		pa = host_mon_tlb_xlat(c->tlb_valid, c->tlb_pa, mon_va, pa);
	for (int i = 0; i < 2; i++) {
		if (c->dart_pa[i] && pa >= c->dart_pa[i] && pa < c->dart_pa[i] + 0x4000ULL) {
			uint64_t off = pa - c->dart_pa[i];

			c->dart_writes[i]++;
			if (c->is_dart1[i]) {
				if (off == 0x100ULL && !c->dart1_tcr0_ro)
					c->dart1_tcr0 = val;
				else if (off >= 0x200ULL && off < 0x210ULL) {
					uint32_t k = (uint32_t)((off - 0x200ULL) >> 2);

					if (!c->dart1_ttbr0_ro[k])
						c->dart1_ttbr0[k] = val;
				}
				return;
			}
			if (off == 0x80ULL) {
				c->last_tlb_cmd[i] = val;
				c->tlb_cmd_count[i]++;
			} else if (off == 0x600ULL) {
				c->ctc_before_tlb[i] = (c->tlb_cmd_count[i] == 0U);
				c->ctc_flush_count[i]++;
			} else if (off == 0x1000ULL && !c->tcr_ro[i])
				c->sid0_tcr[i] = val;
			else if (off == 0x1004ULL && !c->tcr_ro[i])
				c->sid1_tcr[i] = val;
			else if (off == 0x1400ULL && !c->ttbr_ro[i]) {
				if (val == 0U && c->ttbr_clear_third[i]) {
					c->ttbr_clear_third[i] = false;
					c->sid0_ttbr[i] = (c->sid0_ttbr[i] ^ 0x200U) | 1U;
					return;
				}
				if (val == 0U && c->ttbr_clear_stuck[i])
					return;
				if (c->ttbr_partial_latch[i] && val != 0U)
					c->sid0_ttbr[i] = (val ^ 0x100U) | 1U;
				else
					c->sid0_ttbr[i] = val;
			} else if (off == 0x1404ULL && !c->ttbr_ro[i]) {
				c->sid1_ttbr[i] = val;
			}
		}
	}
}

/* Supply synthetic guarded reads to the same power decision as Stage 2. */
static enum gl2_pt_dart_probe_result
usb_fabric_probe(const void *fdt, int node, uint64_t pa, uint64_t size,
		 uint32_t flags, bool usb, void *opaque)
{
	struct dma_mmio_ctx *ctx = opaque;
	uint64_t regs[GL2_PT_PROBE_MAX_PDS];
	const char *names[GL2_PT_PROBE_MAX_PDS];
	struct gl2_usb_pd policy;
	uint32_t count = gl2_dt_usb_fabric_psregs(fdt, node, regs, names, &policy);
	uint32_t bad;

	(void)size;
	(void)flags;
	assert(usb && (count == 3 || count == 5));
	assert(policy.firmware == (count == 3 ? 4 : 0x18));
	assert(policy.always_on == (count == 3 ? 0 : 4));
	if (pa == ctx->fail_probe_pa)
		return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
	for (uint32_t i = 0; i < count; i++)
		assert(regs[i] == ctx->ps_pa[i]);
	switch (gl2_pt_usb_power(ctx->ps_val, count, policy, &bad)) {
	case GL2_USB_UNSAFE:
		assert(bad < count && !strcmp(names[bad], bad == 2 ? "aon" :
					      bad == 1 ? "common" : "child"));
		return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
	case GL2_USB_GATED:
		return GL2_DART_PROBE_DEFER_USB_GATED;
	case GL2_USB_ACTIVE:
		assert(!dma_host_mmio_read32(GL2_PT_MON_MMIO_VA_BASE, pa + 0x200, ctx));
		dma_host_tlbi_all(ctx);
		return GL2_DART_PROBE_DEFER_USB_IDLE;
	}
	abort();
}

static void test_usb_fabric_claim(struct gl2_pt_state *pt, struct dma_mmio_ctx *ctx,
				  uint64_t va, bool locked, bool ctc)
{
	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[0];
	uint64_t detail;

	/* Premature claim cannot read the lock or release RO protection. */
	assert(gl2_pt_dma_dart_register_mmio(pt, 0, r->pa_base, r->size,
					     r->flags) == GL2_PT_ERR_ACCES);
	assert(!ctx->dart_reads[0] && !ctx->dart_writes[0]);
	assert(gl2_pt_dma_mmio_overlaps(pt, r->pa_base, r->size));
	ctx->ps_val[0] = ctx->ps_val[1] = 0xff;
	if (!locked && !ctc) {
		/* A logical vote need not mean an active register interface. */
		for (uint32_t i = 0; i < 2; i++) {
			ctx->ps_val[i] = 0x4f;
			assert(gl2_pt_dma_dart_register_mmio_ex(pt, 0, r->pa_base, r->size,
								r->flags, &detail) == GL2_PT_ERR_ACCES);
			assert(detail == gl2_dma_claim_detail(GL2_DMA_CLAIM_ERR_USB_POWER, i,
							      4 * i, ctx->ps_val[i]));
			assert(!ctx->dart_reads[0] && !ctx->dart_writes[0]);
			ctx->ps_val[i] = 0xff;
		}
		ctx->inject_param = true;
		for (uint32_t i = 0; i < 8; i++) {
			ctx->param_off = (i / 2) * 4;
			ctx->param_val = i & 1U ? UINT32_MAX : 0U;
			assert(gl2_pt_dma_dart_register_mmio_ex(pt, 0, r->pa_base, r->size,
								r->flags, &detail) == GL2_PT_ERR_ACCES);
			assert(detail == gl2_dma_claim_detail(GL2_DMA_CLAIM_ERR_USB_PARAMS, 0,
							      ctx->param_off, ctx->param_val));
			assert(!ctx->dart_writes[0] && !pt->dma.mmio_version[0]);
			assert(r->state == GL2_DMA_MMIO_S_BOOT_INV);
		}
		ctx->inject_param = false;
		ctx->gate_after_streams = true;
		assert(gl2_pt_dma_dart_register_mmio_ex(pt, 0, r->pa_base, r->size,
							r->flags, &detail) == GL2_PT_ERR_ACCES);
		assert(detail == gl2_dma_claim_detail(GL2_DMA_CLAIM_ERR_USB_RECHECK, 0, 0, 0x300));
		assert(r->state == GL2_DMA_MMIO_S_BOOT_INV && !pt->dma.mmio_version[0]);
		assert(!ctx->dart_writes[0] && gl2_pt_dma_mmio_overlaps(pt, r->pa_base, r->size));
		ctx->gate_after_streams = false;
		ctx->ps_val[0] = 0xff;
	}
	ctx->dart_locked[0] = locked;
	ctx->has_ctc[0] = ctc;
	ctx->sid0_tcr[0] = 0;
	if (ctc)
		ctx->sid0_ttbr[0] = 1U; /* Invalid root must be cleared at first claim. */
	int64_t rc = gl2_pt_dma_dart_register_mmio(pt, 0, r->pa_base, r->size, r->flags);

	assert(ctx->dart_reads[0]);
	if (locked) {
		assert(rc == GL2_PT_ERR_ACCES);
		assert(!(r->state & (GL2_DMA_MMIO_S_READY | GL2_DMA_MMIO_S_UNMEDIATED)));
		assert(gl2_pt_dma_mmio_overlaps(pt, r->pa_base, r->size));
		assert(!ctx->dart_writes[0]);
		assert(r->reason == GL2_DMA_INV_REASON_UNMED_LOCKED_CLAIM);
		return;
	}
	assert(rc == GL2_PT_OK && r->state == (GL2_DMA_MMIO_S_READY | GL2_DMA_MMIO_S_BOOT_INV |
					       GL2_DMA_MMIO_S_MON_MAPPED |
					       (ctc ? GL2_DMA_MMIO_S_HAS_CTC : 0U)));
	assert(pt->dma.mmio_version[0] == 0x202);
	if (ctc)
		assert(!ctx->sid0_ttbr[0] && ctx->tlb_cmd_count[0] && ctx->ctc_flush_count[0]);
	assert(gl2_pt_retype(pt, 0, pfn_pa(330), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	uint32_t ttbr = (uint32_t)((pfn_pa(330) >> 12) | 1U);

	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + 0x1400, ttbr, 0) == GL2_PT_OK);
	assert(ctx->sid0_ttbr[0] == ttbr && pt->dma.ttbr_pin_count == 1);
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + 0x1000, 1, 0) == GL2_PT_OK);
	assert(ctx->sid0_tcr[0] == 1);
	for (int i = 0; i < 2; i++) {
		ctx->ps_val[i] = 0;
		ctx->dart_reads[0] = ctx->dart_writes[0] = 0;
		assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + 0x1400, 0, 0) == GL2_PT_ERR_ACCES);
		assert(!ctx->dart_reads[0] && !ctx->dart_writes[0]);
		assert(pt->dma.ttbr_pin_count == 1);
		ctx->ps_val[i] = 0xff;
	}
}

static void test_usb_fabric_pair(struct test_env *env, void *fdt, uint64_t dart_pa,
				 uint64_t pmgr_pa)
{
	/* Put the second bank first in inventory, last in the consumer list. */
	const uint64_t second = dart_pa + 0x80000;
	int dn = fdt_add_subnode(fdt, 0, "second");
	fdt32_t pair[] = { cpu_to_fdt32(4), 0, cpu_to_fdt32(5), cpu_to_fdt32(1) };

	assert(dn >= 0);
	assert(!fdt_setprop_string(fdt, dn, "compatible", "apple,t8110-dart"));
	assert(!fdt_setprop_u32(fdt, dn, "phandle", 5));
	assert(!fdt_setprop_u32(fdt, dn, "#iommu-cells", 1));
	assert(!fdt_setprop_u32(fdt, dn, "power-domains", 1));
	test_dma_fdt_add_reg64(fdt, dn, second, 0x4000ULL);
	assert(!fdt_setprop(fdt, fdt_path_offset(fdt, "/usb"), "iommus", pair, sizeof(pair)));

	fdt64_t dapf[] = { cpu_to_fdt64(0x340000000ULL), cpu_to_fdt64(0x340003fffULL) };
	assert(!fdt_setprop(fdt, fdt_node_offset_by_phandle(fdt, 4), "apple,dapf-ranges",
			    dapf, sizeof(dapf)));

	const struct gl2_pt_host_ops hops = {
		.mmio_read32 = dma_host_mmio_read32,
		.mmio_write32 = dma_host_mmio_write32,
		.tlbi_all = dma_host_tlbi_all,
	};
	for (unsigned int i = 0; i < 4; i++) {
		struct dma_mmio_ctx ctx = {
			.ps_pa = { pmgr_pa, pmgr_pa + 4, pmgr_pa + 8 },
			.ps_val = { 0, 0, 0xff },
			.dart_pa = { second, dart_pa }, .use_tlb = true,
		};
		env_init_pre_activate(env);
		struct gl2_pt_state *pt = &env->pt;

		if (i >= 2)
			ctx.fail_probe_pa = ctx.dart_pa[i - 2];
		assert(!gl2_pt_dma_inventory_from_fdt(pt, fdt, usb_fabric_probe, &ctx, NULL, NULL));
		assert(pt->dma.mmio_count == 2);
		if (i < 2) {
			assert(pt->dma.usb_group[0] == 1 && pt->dma.usb_group[1] == 1);
			assert(pt->dma.defer_leaf_count == 1 && !pt->dma.defer_leaf_mmio[0].mmio_idx);
			/* Either bank can fail handoff, including after its peer passed. */
			pt->dma.mmio_probe_flags[i] |= GL2_DMA_PROBE_F_USB_RETAINED;
		} else {
			assert(!pt->dma.usb_group[0] && !pt->dma.usb_group[1]);
			assert(!pt->dma.defer_leaf_count);
		}
		pt->host_ops = &hops;
		pt->host_opaque = &ctx;
		assert(gl2_pt_dma_adopt_finalize(pt) == GL2_PT_OK);
		assert(!pt->dma.leaf_mmio_count);
		pt->active = 1;
		for (unsigned int j = 0; j < 2; j++) {
			struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[j];

			assert(r->state == (GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_UNMEDIATED));
			assert(!(pt->dma.mmio_probe_flags[j] & GL2_DMA_PROBE_F_ADOPT_PROMOTED));
			assert(!gl2_pt_dma_mmio_overlaps(pt, r->pa_base, r->size));
			assert(gl2_pt_dma_dart_register_mmio(pt, 0, r->pa_base, r->size,
							     r->flags) == GL2_PT_ERR_OPNOTSUPP);
			assert(!ctx.dart_reads[j] && !ctx.dart_writes[j]);
		}
		env_destroy(env);
	}
}

/* Run the measured idle -> active sequence separately from failed claims. */
static void test_usb_fabric_power_words(struct test_env *env, void *fdt, uint64_t dart_pa,
					uint64_t pmgr_pa)
{
	const struct gl2_pt_host_ops hops = {
		.mmio_read32 = dma_host_mmio_read32,
		.mmio_write32 = dma_host_mmio_write32,
		.tlbi_all = dma_host_tlbi_all,
	};
	const uint64_t second = dart_pa + 0x80000;

	/* Add the always-on sibling and the second firmware-owned ancestor.
	 * In breadth-first order these are USB, common, always-on, fabric,
	 * and the fabric's parent. Exercise both banks of each controller.
	 */
	int pmgr = fdt_path_offset(fdt, "/pmgr");
	fdt32_t parents[] = { cpu_to_fdt32(2), cpu_to_fdt32(6) };

	for (unsigned int i = 0; i < 2; i++) {
		int ps = fdt_add_subnode(fdt, pmgr, i ? "root" : "aon");
		fdt32_t reg[] = { cpu_to_fdt32(i ? 16 : 8), cpu_to_fdt32(4) };

		assert(!fdt_setprop_string(fdt, ps, "compatible", "apple,pmgr-pwrstate"));
		assert(!fdt_setprop_u32(fdt, ps, "#power-domain-cells", 0));
		assert(!fdt_setprop_u32(fdt, ps, "phandle", 6 + i));
		assert(!fdt_setprop(fdt, ps, "reg", reg, sizeof(reg)));
		assert(!fdt_setprop_empty(fdt, ps, i ? "apple,firmware-owned" : "apple,always-on"));
	}
	int fabric = fdt_node_offset_by_phandle(fdt, 3);
	fdt32_t reg[] = { cpu_to_fdt32(12), cpu_to_fdt32(4) };

	assert(!fdt_setprop(fdt, fabric, "reg", reg, sizeof(reg)));
	assert(!fdt_setprop_u32(fdt, fabric, "power-domains", 7));
	assert(!fdt_setprop(fdt, fdt_node_offset_by_phandle(fdt, 1), "power-domains",
			    parents, sizeof(parents)));
	/* Run the third controller again with premature and interrupted claims. */
	for (unsigned int trial = 0; trial < 4; trial++) {
		struct dma_mmio_ctx ctx = {
			.ps_pa = { pmgr_pa, pmgr_pa + 4, pmgr_pa + 8, pmgr_pa + 12, pmgr_pa + 16 },
			.ps_val = { 0x300, 0x300, 0x2ff, trial >= 2 ? 0x1000030f : 0x1f0003ff,
				    0x1f0003ff },
			.dart_pa = { second, dart_pa }, .dart_version = { 0x202, 0x202 },
			.use_tlb = true,
		};
		struct gl2_pt_state *pt = &env->pt;

		env_init_pre_activate(env);
		assert(!gl2_pt_dma_inventory_from_fdt(pt, fdt, usb_fabric_probe, &ctx, NULL, NULL));
		assert(pt->dma.mmio_count == 2 && pt->dma.pd_psreg_count == 10);
		assert(gl2_pt_set_layout(pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);
		pfn_va(env, 40)[0] = mk_table_pte(pfn_pa(41));
		pfn_va(env, 41)[0] = mk_table_pte(pfn_pa(42));
		pfn_va(env, 42)[0] = mk_table_pte(pfn_pa(43));
		map_valid_monitor_window(env, 43, 10);
		const uint64_t va = 0xffff000000000000ULL;

		for (unsigned int j = 0; j < 2; j++) {
			assert(pt->dma.mmio[j].state == (GL2_DMA_MMIO_S_BOOT_INV |
				GL2_DMA_MMIO_S_DEFER_USB | GL2_DMA_MMIO_S_UNMEDIATED));
			assert(pt->dma.usb_group[j] == 1 && pt->dma.mmio[j].pd_count == 5);
			pfn_va(env, 43)[j] = mk_l3_pte(ctx.dart_pa[j], PTE_SLOT11_KRO);
		}
		pt->host_ops = &hops;
		pt->host_opaque = &ctx;
		assert(gl2_pt_activate_and_adopt(pt, 0, pfn_pa(40),
						 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
						 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
						 va + (10ULL << GL2_PT_PAGE_SHIFT)) == GL2_PT_OK);
		assert(pt->dma.leaf_mmio_count == 1);
		for (unsigned int j = 0; j < 2; j++) {
			const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[j];

			assert(!memcmp(&pt->dma.usb_adopt_ps[r->pd_start], ctx.ps_val,
				       r->pd_count * sizeof(*ctx.ps_val)));
		}
		for (unsigned int j = 0; j < 2; j++) {
			struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[j];

			assert(!ctx.dart_reads[j] && !ctx.dart_writes[j]);
			assert(pt->dma.mmio_probe_flags[j] ==
			       (GL2_DMA_PROBE_F_ADOPT_RAN | GL2_DMA_PROBE_F_ADOPT_PROMOTED |
				GL2_DMA_PROBE_F_ADOPT_GATED));
			assert(gl2_pt_dma_mmio_overlaps(pt, r->pa_base, r->size));
			ctx.ps_val[1] = 0x3ff;
			if (trial == 3) {
				uint64_t detail;

				assert(gl2_pt_dma_dart_register_mmio_ex(pt, 0, r->pa_base, r->size,
									r->flags, &detail) == GL2_PT_ERR_ACCES);
				assert(detail == gl2_dma_claim_detail(GL2_DMA_CLAIM_ERR_USB_POWER, 0, 0, 0x300));
				assert(!ctx.dart_reads[j] && !ctx.dart_writes[j]);
				ctx.ps_val[0] = 0x3ff;
				ctx.gate_after_streams = true;
				assert(gl2_pt_dma_dart_register_mmio_ex(pt, 0, r->pa_base, r->size,
									r->flags, &detail) == GL2_PT_ERR_ACCES);
				assert(detail == gl2_dma_claim_detail(GL2_DMA_CLAIM_ERR_USB_RECHECK, 0, 0, 0x300));
				assert(r->state == GL2_DMA_MMIO_S_BOOT_INV && !pt->dma.mmio_version[j]);
				assert(!ctx.dart_writes[j] && gl2_pt_dma_mmio_overlaps(pt, r->pa_base, r->size));
				ctx.gate_after_streams = false;
			}
			ctx.ps_val[0] = 0x3ff;
			assert(!gl2_pt_dma_dart_register_mmio(pt, 0, r->pa_base, r->size, r->flags));
			assert(r->state == (GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
					    GL2_DMA_MMIO_S_MON_MAPPED));
			assert(!r->reason && !pt->dma.pd_mon_slot[r->pd_start + 3] &&
			       !pt->dma.pd_mon_slot[r->pd_start + 4]);
			uint64_t tcr = va + j * GL2_PT_PAGE_SIZE + 0x1000;

			assert(!gl2_pt_dma_dart_write_mmio32(pt, 0, tcr, 0, 0));
			assert(ctx.dart_writes[j] == 1);
			ctx.ps_val[2] = 0x200;
			assert(gl2_pt_dma_dart_write_mmio32(pt, 0, tcr, 0, 0) == GL2_PT_ERR_ACCES);
			ctx.ps_val[2] = 0x2ff;
			ctx.ps_val[0] = ctx.ps_val[1] = 0x300;
			assert(gl2_pt_dma_dart_write_mmio32(pt, 0, tcr, 0, 0) == GL2_PT_ERR_ACCES);
			assert(ctx.dart_writes[j] == 1);
		}
		env_destroy(env);
	}
}

static __attribute__((noinline)) void test_dma_usb_fabric(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	void *fdt = calloc(1, 8192);
	const uint64_t pmgr_pa = 0x310000000ULL, dart_pa = 0x320000000ULL;
	uint64_t regs[GL2_PT_PROBE_MAX_PDS];
	struct gl2_usb_pd policy;

	assert(env && fdt);
	assert(fdt_create_empty_tree(fdt, 8192) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);
	int pmgr = fdt_add_subnode(fdt, 0, "pmgr");

	assert(fdt_setprop_string(fdt, pmgr, "compatible", "apple,pmgr") == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#address-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#size-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt, pmgr, pmgr_pa, 0x4000ULL);
	for (unsigned int i = 0; i < 3; i++) {
		int ps = fdt_add_subnode(fdt, pmgr, i == 2 ? "parent" : i ? "common" : "child");
		fdt32_t reg[] = { cpu_to_fdt32(4U * i), cpu_to_fdt32(4U) };

		assert(fdt_setprop_string(fdt, ps, "compatible", "apple,pmgr-pwrstate") == 0);
		assert(fdt_setprop_u32(fdt, ps, "#power-domain-cells", 0) == 0);
		assert(fdt_setprop_u32(fdt, ps, "phandle", 1U + i) == 0);
		assert(fdt_setprop(fdt, ps, "reg", reg, sizeof(reg)) == 0);
		if (i < 2)
			assert(fdt_setprop_u32(fdt, ps, "power-domains", i + 2) == 0);
	}
	int usb = fdt_add_subnode(fdt, 0, "usb");
	fdt32_t iom[] = { cpu_to_fdt32(4), cpu_to_fdt32(0) };

	assert(fdt_setprop_string(fdt, usb, "compatible", "snps,dwc3") == 0);
	assert(fdt_setprop(fdt, usb, "iommus", iom, sizeof(iom)) == 0);
	int dn = fdt_add_subnode(fdt, 0, "iommu");

	assert(fdt_setprop_string(fdt, dn, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_u32(fdt, dn, "phandle", 4) == 0);
	assert(fdt_setprop_u32(fdt, dn, "#iommu-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, dn, "power-domains", 1) == 0);
	test_dma_fdt_add_reg64(fdt, dn, dart_pa, 0x4000ULL);
	int parent = fdt_node_offset_by_phandle(fdt, 3);

	assert(!gl2_dt_usb_fabric_psregs(fdt, dn, regs, NULL, &policy));
	assert(fdt_setprop_empty(fdt, parent, "apple,firmware-owned") == 0);
	assert(gl2_dt_usb_fabric_psregs(fdt, dn, regs, NULL, &policy) == 3);
	assert(policy.firmware == 4 && !policy.always_on && regs[0] == pmgr_pa && regs[2] == pmgr_pa + 8);
	enum { GATED, COMMON_OFF, ACTIVE, WAKE, PROBED_THEN_GATED_LOCKED, BAD_CHILD, FABRIC_OFF,
	       BAD_COMMON, FABRIC_AUTO, BUSY_CHILD, RESET_ADOPT, DISABLED_ADOPT, CLOCKED_OFF, ALIAS, LOCKED, RETAINED };
	for (int tc = GATED; tc <= RETAINED; tc++) {
		struct dma_mmio_ctx ctx = {
			.ps_pa = { pmgr_pa, pmgr_pa + 4, pmgr_pa + 8 },
			.ps_val = { 0, 0xff, 0xff },
			.dart_pa = { dart_pa }, .dart_version = { 0x202 }, .use_tlb = true,
		};
		const struct gl2_pt_host_ops hops = {
			.mmio_read32 = dma_host_mmio_read32,
			.mmio_write32 = dma_host_mmio_write32,
			.tlbi_all = dma_host_tlbi_all,
		};
		bool active = tc == ACTIVE || tc == PROBED_THEN_GATED_LOCKED || tc == BAD_COMMON;

		env_init_pre_activate(env);
		if (active)
			ctx.ps_val[0] = 0xff;
		if (tc == BAD_CHILD)
			ctx.ps_val[0] = 0x44;
		if (tc == FABRIC_OFF)
			ctx.ps_val[2] = 0;
		if (tc == FABRIC_AUTO)
			ctx.ps_val[2] = 0x1000034f;
		if (tc == BUSY_CHILD)
			ctx.ps_val[0] |= GL2_USB_PS_BUSY;
		if (tc == BAD_COMMON || tc == COMMON_OFF)
			ctx.ps_val[1] = 0;
		assert(!gl2_pt_dma_inventory_from_fdt(&env->pt, fdt, usb_fabric_probe,
						       &ctx, NULL, NULL));
		struct gl2_pt_dma_mmio_range *r = &env->pt.dma.mmio[0];

		assert(!ctx.dart_writes[0]);
		if (tc == BAD_CHILD || tc == BAD_COMMON || tc == BUSY_CHILD) {
			assert(!ctx.dart_reads[0] && !r->pd_count);
			assert(r->reason == GL2_DMA_INV_REASON_UNMED_POWER_FAIL);
			assert(!(r->state & GL2_DMA_MMIO_S_DEFER_USB));
			env_destroy(env);
			continue;
		}
		assert(!!ctx.dart_reads[0] == active);
		assert(!!(r->state & GL2_DMA_MMIO_S_PROBED) == active);
		assert(r->pd_count == 3 && env->pt.dma.usb_pd[0].firmware == policy.firmware);
		assert((r->state & GL2_DMA_MMIO_S_DEFER_USB) && !r->reason);
		assert(!gl2_pt_dma_mmio_overlaps(&env->pt, dart_pa, r->size));

		ctx.dart_reads[0] = 0;
		ctx.ps_val[0] = tc == ACTIVE || tc == WAKE ? 0xff : 0;
		if (tc == RESET_ADOPT)
			ctx.ps_val[1] |= GL2_USB_PS_RESET;
		if (tc == DISABLED_ADOPT)
			ctx.ps_val[0] |= GL2_USB_PS_DISABLE;
		if (tc == CLOCKED_OFF)
			ctx.ps_val[1] = 0x44;
		if (tc == RETAINED)
			env->pt.dma.mmio_probe_flags[0] |= GL2_DMA_PROBE_F_USB_RETAINED;
		ctx.sid0_tcr[0] = 1;
		assert(gl2_pt_set_layout(&env->pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);
		pfn_va(env, 40)[0] = mk_table_pte(pfn_pa(41));
		pfn_va(env, 41)[0] = mk_table_pte(pfn_pa(42));
		pfn_va(env, 42)[0] = mk_table_pte(pfn_pa(43));
		map_valid_monitor_window(env, 43, 10);
		pfn_va(env, 43)[0] = mk_l3_pte(dart_pa, tc == ALIAS ? PTE_SLOT3_KRW : PTE_SLOT11_KRO);
		const uint64_t va = 0xffff000000000000ULL;

		env->pt.host_ops = &hops;
		env->pt.host_opaque = &ctx;
		assert(gl2_pt_activate_and_adopt(&env->pt, 0, pfn_pa(40),
						 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
						 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
						 va + (10ULL << GL2_PT_PAGE_SHIFT)) == GL2_PT_OK);
		assert(!(r->state & GL2_DMA_MMIO_S_DEFER_USB));
		if (tc == ACTIVE || tc == WAKE) {
			assert(!(r->state & GL2_DMA_MMIO_S_UNMEDIATED));
			assert(r->reason == GL2_DMA_INV_REASON_MEDIATED_QUIESCED);
			assert(ctx.dart_reads[0] && !ctx.sid0_tcr[0]);
		} else if (tc == DISABLED_ADOPT || tc == RESET_ADOPT || tc == CLOCKED_OFF ||
			   tc == ALIAS || tc == RETAINED) {
			assert(r->state & GL2_DMA_MMIO_S_UNMEDIATED);
			assert(!gl2_pt_dma_mmio_overlaps(&env->pt, dart_pa, r->size));
			assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, dart_pa, r->size,
							     r->flags) == GL2_PT_ERR_OPNOTSUPP);
			assert(r->reason == ((tc == ALIAS || tc == RETAINED) ?
			       GL2_DMA_INV_REASON_UNMED_LIVE_USB : GL2_DMA_INV_REASON_UNMED_POWER_FAIL));
			assert(!ctx.dart_reads[0] && !ctx.dart_writes[0]);
		} else {
			assert(!ctx.dart_reads[0] && !ctx.dart_writes[0] && !r->reason);
			assert(gl2_pt_dma_mmio_overlaps(&env->pt, dart_pa, r->size));
			assert(env->pt.dma.mmio_probe_flags[0] ==
			       (GL2_DMA_PROBE_F_ADOPT_RAN | GL2_DMA_PROBE_F_ADOPT_PROMOTED |
				GL2_DMA_PROBE_F_ADOPT_GATED));
			test_usb_fabric_claim(&env->pt, &ctx, va, tc == LOCKED || tc == PROBED_THEN_GATED_LOCKED,
					      tc == COMMON_OFF);
		}
		env_destroy(env);
	}

	assert(fdt_setprop_u32(fdt, parent, "power-domains", 1) == 0);
	assert(!gl2_dt_usb_fabric_psregs(fdt, dn, regs, NULL, &policy));
	assert(fdt_delprop(fdt, parent, "power-domains") == 0);
	assert(fdt_setprop_empty(fdt, parent, "apple,consumer-switched") == 0);
	assert(!gl2_dt_usb_fabric_psregs(fdt, dn, regs, NULL, &policy));
	assert(fdt_delprop(fdt, parent, "apple,consumer-switched") == 0);
	assert(!fdt_setprop_string(fdt, parent, "status", "disabled"));
	assert(!gl2_dt_usb_fabric_psregs(fdt, dn, regs, NULL, &policy));
	assert(!fdt_delprop(fdt, parent, "status"));
	const char *conflicts[] = { "apple,auto-pm", "apple,auto-managed", "apple,externally-clocked",
				    "apple,always-on", "apple,inherited-on" };
	for (size_t i = 0; i < sizeof(conflicts) / sizeof(conflicts[0]); i++) {
		int child = fdt_node_offset_by_phandle(fdt, 1);

		assert(!fdt_setprop_empty(fdt, child, conflicts[i]));
		assert(!gl2_dt_usb_fabric_psregs(fdt, dn, regs, NULL, &policy));
		assert(!fdt_delprop(fdt, child, conflicts[i]));
	}
	assert(fdt_setprop_string(fdt, dn, "status", "disabled") == 0);
	assert(!gl2_dt_usb_fabric_psregs(fdt, dn, regs, NULL, &policy));
	assert(fdt_delprop(fdt, dn, "status") == 0);
	assert(fdt_setprop_u32(fdt, dn, "power-domains", 3) == 0);
	assert(!gl2_dt_usb_fabric_psregs(fdt, dn, regs, NULL, &policy));
	assert(!fdt_setprop_u32(fdt, dn, "power-domains", 1));
	test_usb_fabric_pair(env, fdt, dart_pa, pmgr_pa);
	test_usb_fabric_power_words(env, fdt, dart_pa, pmgr_pa);
	free(fdt);
	free(env);
}

static __attribute__((noinline)) void test_dma_adopt_pins_and_ttbr_readback(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	void *fdt = calloc(1, 16384);

	assert(env && fdt);
	const uint32_t t8110_f = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT;
	const uint64_t pa_d0 = 0x350000000ULL;
	const uint64_t pa_d1 = 0x350020000ULL;
	const uint64_t pa_ps0 = 0x23b700100ULL;
	const uint64_t pa_ps1 = 0x23b700108ULL;

	/* 1. leaf_view caps 30/31 and inv_entry size */
	env_init_pre_activate(env);
	uint64_t cap = 0ULL;
	assert(sizeof(struct gl2_pt_dma_inv_entry) == 24U);
	assert(sizeof(struct gl2_pt_dma_leaf_view) == GL2_PT_DMA_LEAF_RO_SIZE);
	assert(gl2_pt_get_caps(&env->pt, GL2_PT_CAP_DMA_LEAF_RO_OFF, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_DMA_LEAF_RO_OFF);
	assert(gl2_pt_get_caps(&env->pt, GL2_PT_CAP_DMA_LEAF_RO_SIZE, &cap) == GL2_PT_OK &&
	       cap == GL2_PT_DMA_LEAF_RO_SIZE);
	env_destroy(env);

	/* 2. Malformed/unresolvable power-domains on mediated DART fails closed */
	env_init_pre_activate(env);
	assert(fdt_create_empty_tree(fdt, 16384) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);
	int soc = fdt_add_subnode(fdt, 0, "soc");
	assert(soc >= 0);
	assert(fdt_setprop_u32(fdt, soc, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, soc, "#size-cells", 2) == 0);
	assert(fdt_setprop_empty(fdt, soc, "ranges") == 0);
	int dn = fdt_add_subnode(fdt, soc, "iommu@350000000");
	assert(dn >= 0);
	assert(fdt_setprop_string(fdt, dn, "compatible", "apple,t8110-dart") == 0);
	fdt64_t dreg[2] = { cpu_to_fdt64(pa_d0), cpu_to_fdt64(0x4000ULL) };
	assert(fdt_setprop(fdt, dn, "reg", dreg, sizeof(dreg)) == 0);
	assert(fdt_setprop_u32(fdt, dn, "power-domains", 0xdeadbeefU) == 0);
	assert(fdt_pack(fdt) == 0);
	assert(gl2_pt_dma_inventory_from_fdt(&env->pt, fdt, NULL, NULL, NULL, NULL) == -1);
	env_destroy(env);

	/* 3. PMGR gating (all-PWRGATE skip vs mixed), ADOPT live TTBR + rollback, pin preservation, TTBR readback */
	env_init_pre_activate(env);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, false) == 0);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d1, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, false) == 0);
	env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_PROBED;
	env->pt.dma.mmio[1].state |= GL2_DMA_MMIO_S_PROBED;
	env->pt.dma.mmio[0].pd_start = 0U;
	env->pt.dma.mmio[0].pd_count = 2U;
	env->pt.dma.pd_psregs[0] = pa_ps0;
	env->pt.dma.pd_psregs[1] = pa_ps1;
	env->pt.dma.pd_psreg_count = 2U;
	env->pt.dma.inventory_sealed = 1U;

	/* Retype DART L2 roots for live adoption and TTBR readback test */
	const uint64_t pfn_r0 = 330, pfn_r1 = 331, pfn_r2 = 332;
	env->pt.active = 1U;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r0), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r1), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r2), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	/* Kernel root mapping pa_d1 at mmio_va_base with Slot 11 (G:R, N:RO) */
	const uint64_t pfn_kl0 = 333, pfn_kl1 = 334, pfn_kl2 = 335, pfn_kl3 = 336;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl0), 0,
				  mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl1), 0,
				  mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl2), 0,
				  mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pa_d1, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	env->pt.kernel_root_pa = pfn_pa(pfn_kl0);
	env->pt.active = 0U;

	struct dma_mmio_ctx mctx;
	struct gl2_pt_host_ops hops;

	memset(&mctx, 0, sizeof(mctx));
	memset(&hops, 0, sizeof(hops));
	mctx.ps_pa[0] = pa_ps0;
	mctx.ps_pa[1] = pa_ps1;
	mctx.dart_pa[0] = pa_d0;
	mctx.dart_pa[1] = pa_d1;
	mctx.dart_version[0] = 0x0200U;
	mctx.dart_version[1] = 0x0200U;
	mctx.sid0_tcr[0] = 1U; /* T8110 TCR_TRANSLATE_EN */
	mctx.sid0_ttbr[0] = (uint32_t)(((pfn_pa(pfn_r0) >> 14) << 2) | 1U);
	hops.mmio_read32 = dma_host_mmio_read32;
	hops.mmio_write32 = dma_host_mmio_write32;
	env->pt.host_ops = &hops;
	env->pt.host_opaque = &mctx;

	/* Mixed PWRGATE/ACTIVE fails ADOPT */
	mctx.ps_val[0] = 0x00U;
	mctx.ps_val[1] = 0xFFU;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_ERR_ACCES);
	assert(mctx.dart_reads[0] == 0U && env->pt.dma.mon_mmio_next_slot == 0U);
	mctx.ps_val[0] = 0xFFU;
	mctx.ps_val[1] = 0x00U;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_ERR_ACCES);
	assert(mctx.dart_reads[0] == 0U && env->pt.dma.mon_mmio_next_slot == 0U);

	/* All PWRGATE skips d0, adopts d1 */
	mctx.ps_val[0] = 0x00U;
	mctx.ps_val[1] = 0x00U;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
	assert(mctx.dart_reads[0] == 0U && env->pt.dma.ttbr_pin_count == 0U);

	/* Reset d1 MON_MAPPED and test multi-IOMMU ADOPT rollback (d0 pins live TTBR, d1 locked) */
	env->pt.dma.mmio[1].state &= ~GL2_DMA_MMIO_S_MON_MAPPED;
	env->pt.dma.mon_mmio_next_slot = 0U;
	mctx.ps_val[0] = 0xFFU;
	mctx.ps_val[1] = 0xFFU;
	mctx.dart_locked[1] = true;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_ERR_ACCES);
	assert(env->pt.dma.ttbr_pin_count == 0U);
	assert(env->pt.dma.mon_mmio_next_slot == 0U);
	assert(!(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_MON_MAPPED));

	/* ADOPT succeeds with both unlocked; d0 live TTBR root pfn_r0 is pinned */
	mctx.dart_locked[1] = false;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
	assert(env->pt.dma.ttbr_pin_count == 1U);
	assert((env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_ADOPTED) != 0U);

	/* Failed claim on d0 (now locked while PROBED) returns ACCES & preserves ADOPT pin */
	env->pt.active = 1U;
	mctx.dart_locked[0] = true;
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_d0, 0x4000ULL, t8110_f) ==
	       GL2_PT_ERR_ACCES);
	assert(env->pt.dma.ttbr_pin_count == 1U);
	assert((env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_MON_MAPPED) != 0U);
	assert(!(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED));

	/* Claim d1, verify T8110 TTBR readback mismatch returns ACCES without retiring old root */
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_d1, 0x4000ULL, t8110_f) ==
	       GL2_PT_OK);
	const uint64_t d1_va = 0xFFFF000000000000ULL;
	uint32_t ttbr_r1 = (uint32_t)(((pfn_pa(pfn_r1) >> 14) << 2) | 1U);
	uint32_t ttbr_r2 = (uint32_t)(((pfn_pa(pfn_r2) >> 14) << 2) | 1U);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL, ttbr_r1, 0) ==
	       GL2_PT_OK);
	assert(env->pt.dma.ttbr_pin_count == 2U);

	mctx.ttbr_ro[1] = true;
	/* Valid write ignored -> ACCES, pfn_r2 unpinned, pfn_r1 still active */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL, ttbr_r2, 0) ==
	       GL2_PT_ERR_ACCES);
	assert(env->pt.dma.ttbr_pin_count == 2U);
	assert(env->pt.dma.tlbi_pin_count == 0U);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r2), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);
	/* Clear write ignored -> ACCES, pfn_r1 still active, TCR untouched, not FAULTED */
	mctx.sid0_tcr[1] = 1U;
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL, 0U, 0) ==
	       GL2_PT_ERR_ACCES);
	assert(env->pt.dma.ttbr_pin_count == 2U);
	assert(env->pt.dma.tlbi_pin_count == 0U);
	assert(mctx.sid0_tcr[1] == 1U);
	assert(!(env->pt.dma.mmio[1].state & GL2_DMA_MMIO_S_FAULTED));

	/* Reserved bit 1 in T8110 TTBR is rejected with INVAL (valid and invalid) */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL,
					    ttbr_r2 | 2U, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL,
					    2U, 0) == GL2_PT_ERR_INVAL);
	/* Partial latch -> monitor writes 0 and verifies clear (not FAULTED) */
	const uint64_t pfn_r3 = 337;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r3), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	uint32_t ttbr_r3 = (uint32_t)(((pfn_pa(pfn_r3) >> 14) << 2) | 1U);
	mctx.ttbr_ro[1] = false;
	mctx.ttbr_partial_latch[1] = true;
	mctx.ttbr_clear_stuck[1] = false;
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL,
					    ttbr_r3, 0) == GL2_PT_ERR_ACCES);
	/* Hardware register was cleared to 0 after bogus VALID latch; not FAULTED */
	assert(mctx.sid0_ttbr[1] == 0U);
	assert(!(env->pt.dma.mmio[1].state & GL2_DMA_MMIO_S_FAULTED));
	/* Both old (pfn_r1) and new (pfn_r3) remain pinned */
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r3), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(env->pt.dma.ttbr_pin_count == 2U);
	/* Partial latch + write-0 stuck VALID -> latches FAULTED and refuses further writes */
	const uint64_t pfn_r4 = 338;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r4), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	uint32_t ttbr_r4 = (uint32_t)(((pfn_pa(pfn_r4) >> 14) << 2) | 1U);
	mctx.sid0_tcr[1] = 1U;
	mctx.ttbr_clear_stuck[1] = true;
	mctx.tlb_cmd_count[1] = 0U;
	mctx.last_tlb_cmd[1] = 0U;
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL,
					    ttbr_r4, 0) == GL2_PT_ERR_ACCES);
	assert(mctx.sid0_ttbr[1] == ((ttbr_r4 ^ 0x100U) | 1U));
	assert(mctx.sid0_tcr[1] == 0U);
	assert(mctx.tlb_cmd_count[1] == 1U && mctx.last_tlb_cmd[1] == 0U);
	assert((env->pt.dma.mmio[1].state & GL2_DMA_MMIO_S_FAULTED) != 0U);
	mctx.ttbr_partial_latch[1] = false;
	mctx.ttbr_clear_stuck[1] = false;
	/* Subsequent write is refused while FAULTED */
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL,
					    0U, 0) == GL2_PT_ERR_ACCES);
	/* Invalidate-path third-address latch also clears TCR and latches FAULTED */
	env->pt.dma.mmio[1].state &= ~GL2_DMA_MMIO_S_FAULTED;
	mctx.sid0_tcr[1] = 1U;
	mctx.sid0_ttbr[1] = ttbr_r1;
	mctx.ttbr_clear_third[1] = true;
	mctx.ttbr_clear_stuck[1] = true;
	mctx.tlb_cmd_count[1] = 0U;
	mctx.last_tlb_cmd[1] = 0U;
	mctx.ctc_flush_count[1] = 0U;
	mctx.ctc_before_tlb[1] = false;
	env->pt.dma.mmio[1].state |= GL2_DMA_MMIO_S_HAS_CTC;
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL,
					    0U, 0) == GL2_PT_ERR_ACCES);
	assert(mctx.sid0_tcr[1] == 0U);
	assert(mctx.ctc_flush_count[1] == 1U && mctx.ctc_before_tlb[1]);
	assert(mctx.tlb_cmd_count[1] == 1U && mctx.last_tlb_cmd[1] == 0U);
	assert((env->pt.dma.mmio[1].state & GL2_DMA_MMIO_S_FAULTED) != 0U);
	env->pt.dma.mmio[1].state &= ~GL2_DMA_MMIO_S_HAS_CTC;
	mctx.ttbr_clear_stuck[1] = false;
	/* Clear FAULTED only for the remaining subtests in this fixture */
	env->pt.dma.mmio[1].state &= ~GL2_DMA_MMIO_S_FAULTED;

	/* Pre-V2 powerdown TLB_CMD 0x2000: BUSY -> EAGAIN, accepted without draining pins */
	uint32_t pins_before = env->pt.dma.ttbr_pin_count;
	mctx.tlb_busy[1] = true;
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x80ULL,
					    0x2000U, 0) == GL2_PT_ERR_AGAIN);
	mctx.tlb_busy[1] = false;
	mctx.tlb_cmd_count[1] = 0U;
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x80ULL,
					    0x2000U, 0) == GL2_PT_OK);
	assert(mctx.tlb_cmd_count[1] == 1U && mctx.last_tlb_cmd[1] == 0x2000U);
	assert(env->pt.dma.ttbr_pin_count == pins_before);

	/* Failed claim on unprobed ADOPTED DART downgrades to UNMEDIATED and drops pin */
	env->pt.dma.mmio[0].state &= ~GL2_DMA_MMIO_S_PROBED;
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_d0, 0x4000ULL, t8110_f) ==
	       GL2_PT_ERR_OPNOTSUPP);
	assert((env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
	assert((env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_ADOPTED) == 0U);
	assert(env->pt.dma.mmio_version[0] == 0U);
	assert(env->pt.dma.ttbr_pin_count == 1U);

	/* gl2_pt_dma_adopt_finalize_ex reports IOMMU PA, subcode, and packed PD states */
	assert(GL2_DMA_PRE_PS_NONE == 0x0FU && GL2_DMA_PRE_PS_NONE != 0xFFU);
	env->pt.active = 0U;
	env->pt.dma.mmio[0].state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_PROBED;
	mctx.ps_val[0] = 0x00U;
	mctx.ps_val[1] = 0xFFU;
	struct gl2_pt_dma_adopt_err derr;
	assert(gl2_pt_dma_adopt_finalize_ex(&env->pt, &derr) == GL2_PT_ERR_ACCES);
	assert(derr.pa_base == pa_d0 && derr.code == GL2_DMA_ADOPT_ERR_PD_MIXED);
	assert((derr.detail & 0xFFULL) == 0xF0ULL && ((derr.detail >> 32) & 0xFFULL) == 2ULL);
	mctx.ps_val[0] = 0x44U;
	assert(gl2_pt_dma_adopt_finalize_ex(&env->pt, &derr) == GL2_PT_ERR_ACCES);
	assert(derr.pa_base == pa_d0 && derr.code == GL2_DMA_ADOPT_ERR_PD_NONACTIVE);

	/* Writable again -> clear succeeds and queues pfn_r1 */
	env->pt.active = 1U;
	mctx.ttbr_ro[1] = false;
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, d1_va + 0x1400ULL, 0U, 0) == GL2_PT_OK);
	assert(env->pt.dma.ttbr_pin_count == 0U);
	assert(env->pt.dma.tlbi_pin_count == 1U);

	/* SARTv3 monitor refuses flags=0xc0 when PADDR=0 and SIZE=0 */
	env_destroy(env);
	env_init_pre_activate(env);
	const uint64_t pa_sart = 0x485c50000ULL;
	env->mmio_bank_base[0] = pa_sart;
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_sart, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_SART,
					GL2_PT_SART_MMIO_F_V3, false) == 0);
	env->pt.dma.inventory_sealed = 1U;
	env->pt.active = 1U;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl0), 0,
				  mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl1), 0,
				  mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl2), 0,
				  mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pa_sart, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	env->pt.kernel_root_pa = pfn_pa(pfn_kl0);
	assert(gl2_pt_dma_sart_register_mmio(&env->pt, 0, pa_sart, 0x4000ULL,
					     GL2_PT_SART_MMIO_F_V3) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env->pt, 0, d1_va + 0x24ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env->pt, 0, d1_va + 0x64ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env->pt, 0, d1_va + 0xa4ULL, 0U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_sart_write_mmio32(&env->pt, 0, d1_va + 0x24ULL, 0xc0U, 0) ==
	       GL2_PT_ERR_ACCES);

	env_destroy(env);
	free(fdt);
	free(env);
}

static __attribute__((noinline)) void test_dma_deferred_usb_and_sart_v3_policy(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	void *fdt = calloc(1, 16384);

	assert(env && fdt);
	const uint32_t t8110_f = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT;
	const uint64_t pa_d0 = 0x350000000ULL;
	const uint64_t pa_d1 = 0x350020000ULL;
	const uint64_t pa_ps0 = 0x23b700100ULL;
	const uint64_t pa_ps1 = 0x23b700108ULL;
	const uint64_t pa_leaf = 0x399000000ULL;

	/* Inventory view version bumped to 2 */
	assert(GL2_PT_DMA_INV_VERSION == 2U);

	/* T8020 claim keeps SID0 TTBR[0] pin when TCR=0 or TTBR=0 is stuck */
	env_init_pre_activate(env);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, 0U, false) == 0);
	env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_PROBED;
	env->pt.dma.inventory_sealed = 1U;
	const uint64_t pfn_a = 340, pfn_b = 341;
	env->pt.active = 1U;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_a), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_b), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	struct dma_mmio_ctx mctx;
	struct gl2_pt_host_ops hops;

	memset(&mctx, 0, sizeof(mctx));
	memset(&hops, 0, sizeof(hops));
	mctx.dart_pa[0] = pa_d0;
	mctx.is_dart1[0] = true;
	mctx.dart1_tcr0 = (1U << 7); /* TRANSLATE_EN */
	mctx.dart1_ttbr0[0] = (uint32_t)((pfn_pa(pfn_a) >> 12) | (1U << 31));
	mctx.dart1_ttbr0[1] = (uint32_t)((pfn_pa(350) >> 12) | (1U << 31)); /* unpinned -> quiesce */
	mctx.dart1_tcr0_ro = true;
	hops.mmio_read32 = dma_host_mmio_read32;
	hops.mmio_write32 = dma_host_mmio_write32;
	env->pt.host_ops = &hops;
	env->pt.host_opaque = &mctx;
	uint64_t detail = 0ULL;
	assert(gl2_pt_dma_dart_register_mmio_ex(&env->pt, 0, pa_d0, 0x4000ULL, 0U, &detail) ==
	       GL2_PT_ERR_ACCES);
	assert((detail >> 56) == GL2_DMA_CLAIM_ERR_TCR_STUCK);
	/* pfn_a must remain pinned (cannot retype to ORDINARY) */
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_a), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	/* Same when TCR clears to 0 but TTBR[1] is stuck VALID */
	mctx.dart1_tcr0_ro = false;
	mctx.dart1_ttbr0_ro[1] = true;
	assert(gl2_pt_dma_dart_register_mmio_ex(&env->pt, 0, pa_d0, 0x4000ULL, 0U, &detail) ==
	       GL2_PT_ERR_ACCES);
	assert((detail >> 56) == GL2_DMA_CLAIM_ERR_TTBR_STUCK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_a), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	env_destroy(env);

	/* ADOPT-skipped (all-PWRGATE) DART failing claim on SID1 keeps SID0 pin */
	env_init_pre_activate(env);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, false) == 0);
	env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_PROBED;
	env->pt.dma.mmio[0].pd_start = 0U;
	env->pt.dma.mmio[0].pd_count = 1U;
	env->pt.dma.pd_psregs[0] = pa_ps0;
	env->pt.dma.pd_psreg_count = 1U;
	env->pt.dma.inventory_sealed = 1U;
	env->pt.active = 1U;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_b), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env->pt.active = 0U;
	memset(&mctx, 0, sizeof(mctx));
	mctx.ps_pa[0] = pa_ps0;
	mctx.ps_val[0] = 0x00U; /* PWRGATE -> skipped at ADOPT */
	mctx.dart_pa[0] = pa_d0;
	env->pt.host_ops = &hops;
	env->pt.host_opaque = &mctx;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
	assert(!(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_ADOPTED));
	/* Power on with SID0 valid root and SID1 stuck bypass TCR */
	env->pt.active = 1U;
	mctx.sid0_tcr[0] = 1U;
	mctx.sid0_ttbr[0] = (uint32_t)(((pfn_pa(pfn_b) >> 14) << 2) | 1U);
	mctx.sid1_tcr[0] = (1U << 12); /* BYPASS_EN -> bad */
	mctx.tcr_ro[0] = true;
	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_d0, 0x4000ULL, t8110_f) ==
	       GL2_PT_ERR_ACCES);
	assert(!(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED));
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_b), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	env_destroy(env);

	/* Deferred USB DART promote, downgrade causes (ADOPT still OK), and defer_leaf */
	for (int tc = 0; tc < 7; tc++) {
		env_init_pre_activate(env);
		assert(gl2_pt_dma_inventory_add(&env->pt, pa_d0, 0x4000ULL,
						GL2_PT_DMA_MMIO_KIND_DART, t8110_f, true) == 0);
		env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_DEFER_USB;
		env->pt.dma.mmio[0].reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB;
		env->pt.dma.mmio[0].pd_start = 0U;
		env->pt.dma.mmio[0].pd_count = (tc == 3) ? 2U : 1U;
		env->pt.dma.pd_psregs[0] = pa_ps0;
		env->pt.dma.pd_psregs[1] = pa_ps1;
		env->pt.dma.pd_psreg_count = 2U;
		/* Conditional leaf owned solely by USB DART 0 */
		env->pt.dma.defer_leaf_mmio[0].pa_base = pa_leaf;
		env->pt.dma.defer_leaf_mmio[0].size = 0x4000ULL;
		env->pt.dma.defer_leaf_mmio[0].mmio_idx = 0U;
		env->pt.dma.defer_leaf_count = 1U;
		env->pt.dma.inventory_sealed = 1U;

		/* Pre-ADOPT: USB DART is NOT in RO overlap set */
		assert(!gl2_pt_dma_mmio_overlaps(&env->pt, pa_d0, 0x4000ULL));

		memset(&mctx, 0, sizeof(mctx));
		mctx.ps_pa[0] = pa_ps0;
		mctx.ps_pa[1] = pa_ps1;
		mctx.ps_val[0] = 0xFFU;
		mctx.ps_val[1] = 0xFFU;
		mctx.dart_pa[0] = pa_d0;
		mctx.sid0_tcr[0] = 1U; /* active stream */
		mctx.sid0_ttbr[0] = (uint32_t)(((pfn_pa(350) >> 14) << 2) | 1U);
		env->pt.host_ops = &hops;
		env->pt.host_opaque = &mctx;

		if (tc == 1)
			env->pt.dma.mmio_probe_flags[0] |= (uint8_t)GL2_DMA_PROBE_F_USB_RETAINED;
		else if (tc == 2)
			mctx.ps_val[0] = 0x44U; /* CLKGATE */
		else if (tc == 3)
			mctx.ps_val[1] = 0x00U; /* mixed ACTIVE/PWRGATE */
		else if (tc == 4)
			mctx.dart_locked[0] = true;
		else if (tc == 5)
			mctx.tcr_ro[0] = true; /* stuck TCR */
		else if (tc == 6)
			mctx.ps_val[0] = 0x00U; /* all PWRGATE -> promote without MMIO */

		/* ADOPT must ALWAYS succeed regardless of USB downgrade */
		assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
		assert(!(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_DEFER_USB));
		assert((env->pt.dma.mmio_probe_flags[0] & GL2_DMA_PROBE_F_ADOPT_RAN) != 0U);

		if (tc == 0) {
			/* Promoted active USB DART: quiesced, RO protected, leaf merged */
			assert(!(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED));
			assert(env->pt.dma.mmio[0].reason == GL2_DMA_INV_REASON_MEDIATED_QUIESCED);
			assert(mctx.sid0_tcr[0] == 0U && mctx.sid0_ttbr[0] == 0U);
			assert((env->pt.dma.mmio_probe_flags[0] &
				(GL2_DMA_PROBE_F_ADOPT_PROMOTED |
				 GL2_DMA_PROBE_F_ADOPT_SAW_TCR |
				 GL2_DMA_PROBE_F_ADOPT_SAW_TTBR)) ==
			       (GL2_DMA_PROBE_F_ADOPT_PROMOTED |
				GL2_DMA_PROBE_F_ADOPT_SAW_TCR |
				GL2_DMA_PROBE_F_ADOPT_SAW_TTBR));
			assert(gl2_pt_dma_mmio_overlaps(&env->pt, pa_d0, 0x4000ULL));
			assert(env->pt.dma.leaf_mmio_count == 1U &&
			       env->pt.dma.leaf_mmio[0].pa_base == pa_leaf);
		} else if (tc == 6) {
			/* Promoted all-PWRGATE USB DART */
			assert(!(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED));
			assert(env->pt.dma.mmio[0].reason == GL2_DMA_INV_REASON_MEDIATED);
			assert((env->pt.dma.mmio_probe_flags[0] &
				(GL2_DMA_PROBE_F_ADOPT_PROMOTED |
				 GL2_DMA_PROBE_F_ADOPT_GATED)) ==
			       (GL2_DMA_PROBE_F_ADOPT_PROMOTED |
				GL2_DMA_PROBE_F_ADOPT_GATED));
			assert(env->pt.dma.leaf_mmio_count == 1U);
		} else {
			/* Downgraded: stays unmediated, leaf NOT merged */
			assert((env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
			assert(!gl2_pt_dma_mmio_overlaps(&env->pt, pa_d0, 0x4000ULL));
			assert(env->pt.dma.leaf_mmio_count == 0U);
			assert(!(env->pt.dma.mmio_probe_flags[0] &
				 GL2_DMA_PROBE_F_ADOPT_PROMOTED));
			if (tc == 1)
				assert(env->pt.dma.mmio[0].reason ==
				       GL2_DMA_INV_REASON_UNMED_LIVE_USB);
			else if (tc == 2 || tc == 3)
				assert(env->pt.dma.mmio[0].reason ==
				       GL2_DMA_INV_REASON_UNMED_POWER_FAIL);
			else if (tc == 4)
				assert(env->pt.dma.mmio[0].reason ==
				       GL2_DMA_INV_REASON_UNMED_LOCKED);
			else if (tc == 5)
				assert(env->pt.dma.mmio[0].reason ==
				       GL2_DMA_INV_REASON_UNMED_FAULT);
		}
		env_destroy(env);
	}

	/* Rollback: later non-USB ADOPT failure restores DEFER_USB entry */
	env_init_pre_activate(env);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, true) == 0);
	env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_DEFER_USB;
	env->pt.dma.mmio[0].reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB;
	env->pt.dma.mmio[0].pd_start = 0U;
	env->pt.dma.mmio[0].pd_count = 1U;
	env->pt.dma.pd_psregs[0] = pa_ps0;
	env->pt.dma.pd_psreg_count = 1U;
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d1, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, false) == 0);
	env->pt.dma.mmio[1].state |= GL2_DMA_MMIO_S_PROBED;
	env->pt.dma.defer_leaf_mmio[0].pa_base = pa_leaf;
	env->pt.dma.defer_leaf_mmio[0].size = 0x4000ULL;
	env->pt.dma.defer_leaf_mmio[0].mmio_idx = 0U;
	env->pt.dma.defer_leaf_count = 1U;
	env->pt.dma.inventory_sealed = 1U;
	memset(&mctx, 0, sizeof(mctx));
	mctx.ps_pa[0] = pa_ps0;
	mctx.ps_val[0] = 0xFFU;
	mctx.dart_pa[0] = pa_d0;
	mctx.dart_pa[1] = pa_d1;
	mctx.dart_version[0] = 0x0200U;
	mctx.dart_version[1] = 0x0200U;
	mctx.dart_locked[1] = true; /* causes non-USB ADOPT failure */
	env->pt.host_ops = &hops;
	env->pt.host_opaque = &mctx;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_ERR_ACCES);
	assert((env->pt.dma.mmio[0].state &
		(GL2_DMA_MMIO_S_UNMEDIATED | GL2_DMA_MMIO_S_DEFER_USB)) ==
	       (GL2_DMA_MMIO_S_UNMEDIATED | GL2_DMA_MMIO_S_DEFER_USB));
	assert(env->pt.dma.mmio_probe_flags[0] == 0U);
	assert(env->pt.dma.mmio_version[0] == 0U);
	assert(env->pt.dma.leaf_mmio_count == 0U);
	env_destroy(env);

	free(fdt);
	free(env);
}

static __attribute__((noinline)) void test_dma_slot_tlbi_and_atomic_leaf_merge(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	struct dma_mmio_ctx *mctx = calloc(1, sizeof(*mctx));

	assert(env && mctx);
	const uint32_t t8110_f = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT;
	const uint64_t pa_d0 = 0x350000000ULL;
	const uint64_t pa_d1 = 0x350020000ULL;
	const uint64_t pa_ps1 = 0x23b700000ULL;

	/* Stale-TLB model self-check: remapping slot 0 without flush returns old PA */
	mctx->use_tlb = true;
	assert(host_mon_tlb_xlat(mctx->tlb_valid, mctx->tlb_pa,
				 GL2_PT_MON_MMIO_VA_BASE + 0x10ULL,
				 pa_d0 + 0x10ULL) == pa_d0 + 0x10ULL);
	assert(host_mon_tlb_xlat(mctx->tlb_valid, mctx->tlb_pa,
				 GL2_PT_MON_MMIO_VA_BASE + 0x10ULL,
				 pa_d1 + 0x10ULL) == pa_d0 + 0x10ULL);
	dma_host_tlbi_all(mctx);
	assert(host_mon_tlb_xlat(mctx->tlb_valid, mctx->tlb_pa,
				 GL2_PT_MON_MMIO_VA_BASE + 0x10ULL,
				 pa_d1 + 0x10ULL) == pa_d1 + 0x10ULL);

	/*
	 * Deferred USB DART d0 fails adopt_live (locked) and is downgraded,
	 * rewinding slot 0. Without TLBI, d1's subsequent PMGR read and quiesce
	 * at slot 0 would hit stale pa_d0 (reading 0/PWRGATE or locked).
	 */
	env_init_pre_activate(env);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, true) == 0);
	env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_DEFER_USB;
	env->pt.dma.mmio[0].reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB;
	env->pt.dma.mmio[0].pd_start = 0U;
	env->pt.dma.mmio[0].pd_count = 1U;
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d1, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, false) == 0);
	env->pt.dma.mmio[1].state |= GL2_DMA_MMIO_S_PROBED;
	env->pt.dma.mmio[1].pd_start = 0U;
	env->pt.dma.mmio[1].pd_count = 1U;
	env->pt.dma.pd_psregs[0] = pa_ps1;
	env->pt.dma.pd_psreg_count = 1U;
	env->pt.dma.inventory_sealed = 1U;

	struct gl2_pt_host_ops hops;

	memset(&hops, 0, sizeof(hops));
	memset(mctx, 0, sizeof(*mctx));
	mctx->use_tlb = true;
	mctx->dart_pa[0] = pa_d0;
	mctx->dart_pa[1] = pa_d1;
	mctx->dart_locked[0] = true;
	mctx->ps_pa[0] = pa_ps1;
	mctx->ps_val[0] = 0xFFU; /* ACTIVE */
	mctx->sid0_tcr[1] = 1U;
	mctx->sid0_ttbr[1] = (uint32_t)(((pfn_pa(360) >> 14) << 2) | 1U); /* unpinned -> quiesce */
	hops.mmio_read32 = dma_host_mmio_read32;
	hops.mmio_write32 = dma_host_mmio_write32;
	hops.tlbi_all = dma_host_tlbi_all;
	env->pt.host_ops = &hops;
	env->pt.host_opaque = mctx;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
	assert((env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
	assert(env->pt.dma.mmio[0].reason == GL2_DMA_INV_REASON_UNMED_LOCKED);
	assert((env->pt.dma.mmio[1].state & GL2_DMA_MMIO_S_ADOPTED) != 0U);
	assert(mctx->dart_reads[1] > 0U);
	assert(mctx->sid0_tcr[1] == 0U);
	assert(mctx->tlbi_count >= 2U); /* downgrade flush + PMGR read flush */
	env_destroy(env);

	/*
	 * Atomic per-entry deferred-leaf commit. With 127 existing entries
	 * and 2 disjoint deferred leaves on d0, the second would overflow; d0
	 * must be downgraded and the first leaf must NOT be left in leaf_mmio[].
	 */
	env_init_pre_activate(env);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, true) == 0);
	env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_DEFER_USB;
	env->pt.dma.mmio[0].reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB;
	env->pt.dma.mmio[0].pd_start = 0U;
	env->pt.dma.mmio[0].pd_count = 1U;
	env->pt.dma.pd_psregs[0] = pa_ps1;
	env->pt.dma.pd_psreg_count = 1U;
	for (uint32_t k = 0; k < GL2_PT_MAX_DMA_LEAF_MMIO - 1U; k++) {
		uint64_t lp = 0x600000000ULL + (uint64_t)k * 0x8000ULL;

		assert(gl2_pt_dma_leaf_mmio_insert(env->pt.dma.leaf_mmio,
						   &env->pt.dma.leaf_mmio_count,
						   GL2_PT_MAX_DMA_LEAF_MMIO,
						   lp, 0x4000ULL) == 0);
	}
	assert(env->pt.dma.leaf_mmio_count == GL2_PT_MAX_DMA_LEAF_MMIO - 1U);
	const uint64_t pa_leaf0 = 0x700000000ULL;
	const uint64_t pa_leaf1 = 0x700010000ULL;
	env->pt.dma.defer_leaf_mmio[0] = (struct gl2_pt_dma_defer_leaf){ pa_leaf0, 0x4000ULL, 0U, 0U };
	env->pt.dma.defer_leaf_mmio[1] = (struct gl2_pt_dma_defer_leaf){ pa_leaf1, 0x4000ULL, 0U, 0U };
	env->pt.dma.defer_leaf_count = 2U;
	env->pt.dma.inventory_sealed = 1U;
	memset(mctx, 0, sizeof(*mctx));
	mctx->use_tlb = true;
	mctx->dart_pa[0] = pa_d0;
	mctx->ps_pa[0] = pa_ps1;
	mctx->ps_val[0] = 0xFFU;
	env->pt.host_ops = &hops;
	env->pt.host_opaque = mctx;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
	assert((env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
	assert(env->pt.dma.mmio[0].reason == GL2_DMA_INV_REASON_UNMED_FAULT);
	assert(env->pt.dma.leaf_mmio_count == GL2_PT_MAX_DMA_LEAF_MMIO - 1U);
	for (uint32_t k = 0; k < env->pt.dma.leaf_mmio_count; k++)
		assert(env->pt.dma.leaf_mmio[k].pa_base != pa_leaf0 &&
		       env->pt.dma.leaf_mmio[k].pa_base != pa_leaf1);
	env_destroy(env);

	/* Bridging: 128 full entries + 1 disjoint + 1 bridging -> fits at 128 */
	env_init_pre_activate(env);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, true) == 0);
	env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_DEFER_USB;
	env->pt.dma.mmio[0].reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB;
	env->pt.dma.mmio[0].pd_start = 0U;
	env->pt.dma.mmio[0].pd_count = 1U;
	env->pt.dma.pd_psregs[0] = pa_ps1;
	env->pt.dma.pd_psreg_count = 1U;
	for (uint32_t k = 0; k < GL2_PT_MAX_DMA_LEAF_MMIO; k++) {
		uint64_t lp = 0x600000000ULL + (uint64_t)k * 0x8000ULL;

		assert(gl2_pt_dma_leaf_mmio_insert(env->pt.dma.leaf_mmio,
						   &env->pt.dma.leaf_mmio_count,
						   GL2_PT_MAX_DMA_LEAF_MMIO,
						   lp, 0x4000ULL) == 0);
	}
	assert(env->pt.dma.leaf_mmio_count == GL2_PT_MAX_DMA_LEAF_MMIO);
	/* Disjoint leaf first, bridging leaf [0x600004000, +0x4000) second */
	env->pt.dma.defer_leaf_mmio[0] = (struct gl2_pt_dma_defer_leaf){ pa_leaf0, 0x4000ULL, 0U, 0U };
	env->pt.dma.defer_leaf_mmio[1] = (struct gl2_pt_dma_defer_leaf){ 0x600004000ULL, 0x4000ULL, 0U, 0U };
	env->pt.dma.defer_leaf_count = 2U;
	env->pt.dma.inventory_sealed = 1U;
	memset(mctx, 0, sizeof(*mctx));
	mctx->use_tlb = true;
	mctx->dart_pa[0] = pa_d0;
	mctx->ps_pa[0] = pa_ps1;
	mctx->ps_val[0] = 0xFFU;
	env->pt.host_ops = &hops;
	env->pt.host_opaque = mctx;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
	assert(!(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED));
	assert(env->pt.dma.leaf_mmio_count == GL2_PT_MAX_DMA_LEAF_MMIO);
	assert(env->pt.dma.leaf_mmio[0].pa_base == 0x600000000ULL &&
	       env->pt.dma.leaf_mmio[0].size == 0xC000ULL);
	assert(env->pt.dma.leaf_mmio[GL2_PT_MAX_DMA_LEAF_MMIO - 1U].pa_base == pa_leaf0);
	env_destroy(env);

	/* Deferred USB DART with no recorded power domain downgrades untouched at ADOPT */
	env_init_pre_activate(env);
	assert(gl2_pt_dma_inventory_add(&env->pt, pa_d0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, t8110_f, true) == 0);
	env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_DEFER_USB;
	env->pt.dma.mmio[0].reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB;
	env->pt.dma.mmio[0].pd_count = 0U;
	env->pt.dma.inventory_sealed = 1U;
	memset(mctx, 0, sizeof(*mctx));
	mctx->dart_pa[0] = pa_d0;
	env->pt.host_ops = &hops;
	env->pt.host_opaque = mctx;
	assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
	assert((env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
	assert(!(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_DEFER_USB));
	assert(env->pt.dma.mmio[0].reason == GL2_DMA_INV_REASON_UNMED_POWER_FAIL);
	assert(mctx->dart_reads[0] == 0U);
	env_destroy(env);

	/* gl2_dt_read_pmgr_psreg requires a PMGR-compatible parent node */
	{
		void *fdt = calloc(1, 4096);
		uint64_t ps_pa = 0ULL;

		assert(fdt && fdt_create_empty_tree(fdt, 4096) == 0);
		assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
		assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);
		int par = fdt_add_subnode(fdt, 0, "power-management@380700000");
		assert(par >= 0);
		assert(fdt_setprop_u32(fdt, par, "#address-cells", 1) == 0);
		assert(fdt_setprop_u32(fdt, par, "#size-cells", 1) == 0);
		fdt64_t preg[2] = { cpu_to_fdt64(0x380700000ULL), cpu_to_fdt64(0x4000ULL) };
		assert(fdt_setprop(fdt, par, "reg", preg, sizeof(preg)) == 0);
		int ps = fdt_add_subnode(fdt, par, "power-controller@100");
		assert(ps >= 0);
		fdt32_t sreg[2] = { cpu_to_fdt32(0x100U), cpu_to_fdt32(4U) };
		assert(fdt_setprop(fdt, ps, "reg", sreg, sizeof(sreg)) == 0);
		assert(!gl2_dt_read_pmgr_psreg(fdt, ps, &ps_pa));
		assert(fdt_setprop_string(fdt, par, "compatible", "apple,not-pmgr") == 0);
		ps = fdt_subnode_offset(fdt, par, "power-controller@100");
		assert(ps >= 0 && !gl2_dt_read_pmgr_psreg(fdt, ps, &ps_pa));
		assert(fdt_setprop_string(fdt, par, "compatible", "apple,pmgr") == 0);
		ps = fdt_subnode_offset(fdt, par, "power-controller@100");
		assert(ps >= 0 && gl2_dt_read_pmgr_psreg(fdt, ps, &ps_pa) &&
		       ps_pa == 0x380700100ULL);
		assert(fdt_setprop_string(fdt, par, "compatible", "apple,t8103-pmgr") == 0);
		ps = fdt_subnode_offset(fdt, par, "power-controller@100");
		assert(ps >= 0 && gl2_dt_read_pmgr_psreg(fdt, ps, &ps_pa) &&
		       ps_pa == 0x380700100ULL);
		free(fdt);
	}

	free(mctx);
	free(env);
}

static __attribute__((noinline)) void test_dma_t8110_tlb_cmd_version_gate(void)
{
	static const uint32_t versions[] = { 0U, 0xFFFFFFFFU, 0x0200U, 0x0201U, 0x0202U, 0x0204U };
	const uint64_t t8110_f = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT;

	for (size_t vi = 0; vi < sizeof(versions) / sizeof(versions[0]); vi++) {
		struct test_env *env = calloc(1, sizeof(*env));
		assert(env != NULL);
		env_init_pre_activate(env);

		const uint64_t dart_pa = 0x380000000ULL;
		const uint64_t ps_pa = 0x23B700000ULL;
		const uint64_t va_base = 0xFFFF000000000000ULL;
		const uint64_t pfn_kl0 = 330, pfn_kl1 = 331, pfn_kl2 = 332, pfn_kl3 = 333;
		const uint64_t pfn_r = 340, pfn_l3 = 341, pfn_leaf = 342;

		assert(gl2_pt_dma_inventory_add(&env->pt, dart_pa, 0x4000ULL,
						GL2_PT_DMA_MMIO_KIND_DART, t8110_f, false) == 0);
		env->pt.dma.mmio[0].pd_start = 0U;
		env->pt.dma.mmio[0].pd_count = 1U;
		env->pt.dma.pd_psregs[0] = ps_pa;
		env->pt.dma.pd_psreg_count = 1U;
		env->pt.dma.inventory_sealed = 1U;
		env->pt.active = 1U;

		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
				     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl3), 0, mk_l3_pte(dart_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
		env->pt.kernel_root_pa = pfn_pa(pfn_kl0);
		env->pt.active = 0U;

		struct dma_mmio_ctx mctx;
		struct gl2_pt_host_ops hops;

		memset(&mctx, 0, sizeof(mctx));
		memset(&hops, 0, sizeof(hops));
		mctx.ps_pa[0] = ps_pa;
		mctx.dart_pa[0] = dart_pa;
		mctx.ps_val[0] = 0x00U; /* PWRGATE */
		hops.mmio_read32 = dma_host_mmio_read32;
		hops.mmio_write32 = dma_host_mmio_write32;
		env->pt.host_ops = &hops;
		env->pt.host_opaque = &mctx;

		/* Power-gated at ADOPT: version stays 0 (unknown) until claim */
		assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
		assert(env->pt.dma.mmio_version[0] == 0U);
		env->pt.active = 1U;

		/* Power on and claim: monitor reads PARAMS3[15:0] (0xFFFFFFFF -> 0) */
		mctx.ps_val[0] = 0xFFU;
		mctx.dart_version[0] = versions[vi];
		assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, dart_pa, 0x4000ULL, t8110_f) == GL2_PT_OK);
		uint16_t want_ver = (versions[vi] != 0xFFFFFFFFU) ? (uint16_t)(versions[vi] & 0xFFFFU) : 0U;
		assert(env->pt.dma.mmio_version[0] == want_ver);

		bool known = (want_ver != 0U);
		bool is_v2 = (want_ver >= 0x0202U);

		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_DART_PT, 3,
				     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_r), 0, mk_dart2_pte(pfn_pa(pfn_l3)), 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x1000ULL, 1U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x1400ULL,
						    1U | ((uint32_t)(pfn_pa(pfn_r) >> 14) << 2), 0) == GL2_PT_OK);

		static const struct {
			uint32_t cmd;
			int mode; /* 0=always, 1=pre-v2, 2=v2 */
			bool drains;
		} cases[] = {
			{ 0x0000U, 0, true },
			{ 0x8000U, 2, true },
			{ 0x0100U, 1, true },
			{ 0x8100U, 2, true },
			{ 0x2000U, 1, false },
			{ 0xA000U, 2, false },
			{ 0x0400U, 0, false },
		};

		for (size_t ci = 0; ci < sizeof(cases) / sizeof(cases[0]); ci++) {
			assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 0,
							   mk_dart2_pte(pfn_pa(pfn_leaf)), 3) == GL2_PT_OK);
			assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 0, 0ULL, 3) == GL2_PT_OK);
			assert(env->pt.dma.tlbi_pin_count == 1U);

			bool expect_ok = (cases[ci].mode == 0) ||
					 (cases[ci].mode == 1 && known && !is_v2) ||
					 (cases[ci].mode == 2 && is_v2);
			int64_t rc = gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x80ULL,
								  cases[ci].cmd, 0);
			assert(rc == (expect_ok ? GL2_PT_OK : GL2_PT_ERR_ACCES));
			if (expect_ok && cases[ci].drains) {
				assert(env->pt.dma.tlbi_pin_count == 0U);
			} else {
				assert(env->pt.dma.tlbi_pin_count == 1U);
				assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x80ULL,
								    0x0000U, 0) == GL2_PT_OK);
				assert(env->pt.dma.tlbi_pin_count == 0U);
			}
		}

		env_destroy(env);
		free(env);
	}

	/* Active V2 DART at ADOPT records version; claim mismatch refused; 0/all-ones keeps it;
	 * V2 two-stream 0x8100|sid flush drains only the targeted stream;
	 * deferred-USB downgrade paths clear mmio_version. */
	{
		struct test_env *env = calloc(1, sizeof(*env));
		assert(env != NULL);
		env_init_pre_activate(env);

		const uint64_t dart_pa = 0x380000000ULL;
		const uint64_t usb_pa = 0x380010000ULL;
		const uint64_t ps_pa = 0x23B700000ULL;
		const uint64_t va_base = 0xFFFF000000000000ULL;
		const uint64_t pfn_kl0 = 330, pfn_kl1 = 331, pfn_kl2 = 332, pfn_kl3 = 333;
		const uint64_t pfn_r = 340, pfn_l3a = 341, pfn_l3b = 342, pfn_la = 343, pfn_lb = 344;
		const uint64_t pfn_r2 = 345;

		assert(gl2_pt_dma_inventory_add(&env->pt, dart_pa, 0x4000ULL,
						GL2_PT_DMA_MMIO_KIND_DART, t8110_f, false) == 0);
		assert(gl2_pt_dma_inventory_add(&env->pt, usb_pa, 0x4000ULL,
						GL2_PT_DMA_MMIO_KIND_DART, t8110_f, true) == 0);
		env->pt.dma.mmio[0].state |= GL2_DMA_MMIO_S_PROBED;
		env->pt.dma.mmio[0].pd_start = 0U;
		env->pt.dma.mmio[0].pd_count = 1U;
		env->pt.dma.mmio[1].state |= GL2_DMA_MMIO_S_DEFER_USB;
		env->pt.dma.mmio[1].pd_start = 0U;
		env->pt.dma.mmio[1].pd_count = 1U;
		env->pt.dma.pd_psregs[0] = ps_pa;
		env->pt.dma.pd_psreg_count = 1U;
		env->pt.dma.inventory_sealed = 1U;
		env->pt.active = 1U;

		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
				     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
				     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
		assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_kl3), 0, mk_l3_pte(dart_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
		env->pt.kernel_root_pa = pfn_pa(pfn_kl0);
		env->pt.active = 0U;

		struct dma_mmio_ctx mctx;
		struct gl2_pt_host_ops hops;

		memset(&mctx, 0, sizeof(mctx));
		memset(&hops, 0, sizeof(hops));
		mctx.ps_pa[0] = ps_pa;
		mctx.ps_val[0] = 0xFFU; /* ACTIVE */
		mctx.dart_pa[0] = dart_pa;
		mctx.dart_version[0] = 0x0202U;
		/* Deferred USB DART reads 0x0202 then fails quiesce (tcr_ro) -> cleared to 0 */
		mctx.dart_pa[1] = usb_pa;
		mctx.dart_version[1] = 0x0202U;
		mctx.sid0_tcr[1] = 1U;
		mctx.tcr_ro[1] = true;
		hops.mmio_read32 = dma_host_mmio_read32;
		hops.mmio_write32 = dma_host_mmio_write32;
		env->pt.host_ops = &hops;
		env->pt.host_opaque = &mctx;

		assert(gl2_pt_dma_adopt_finalize(&env->pt) == GL2_PT_OK);
		assert(env->pt.dma.mmio_version[0] == 0x0202U);
		assert((env->pt.dma.mmio[1].state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
		assert(env->pt.dma.mmio_version[1] == 0U);

		env->pt.active = 1U;
		/* Claim re-read mismatch -> ACCES, keeps recorded 0x0202 */
		mctx.dart_version[0] = 0x0200U;
		assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, dart_pa, 0x4000ULL, t8110_f) == GL2_PT_ERR_ACCES);
		assert(env->pt.dma.mmio_version[0] == 0x0202U);
		assert((env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_READY) == 0U);

		/* Claim re-read of 0 -> succeeds, keeps recorded 0x0202 */
		mctx.dart_version[0] = 0U;
		assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, dart_pa, 0x4000ULL, t8110_f) == GL2_PT_OK);
		assert(env->pt.dma.mmio_version[0] == 0x0202U);

		/* Two-stream V2 flush isolation: 0x8100 drains SID 0 only, SID 1 stays quarantined */
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_r2), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l3a), GL2_PT_FRAME_DART_PT, 3,
				     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l3b), GL2_PT_FRAME_DART_PT, 3,
				     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_r), 0, mk_dart2_pte(pfn_pa(pfn_l3a)), 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_r2), 0, mk_dart2_pte(pfn_pa(pfn_l3b)), 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3a), 0, mk_dart2_pte(pfn_pa(pfn_la)), 3) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3b), 0, mk_dart2_pte(pfn_pa(pfn_lb)), 3) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x1000ULL, 1U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x1004ULL, 1U, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x1400ULL,
						    1U | ((uint32_t)(pfn_pa(pfn_r) >> 14) << 2), 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x1404ULL,
						    1U | ((uint32_t)(pfn_pa(pfn_r2) >> 14) << 2), 0) == GL2_PT_OK);

		assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3a), 0, 0ULL, 3) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_l3b), 0, 0ULL, 3) == GL2_PT_OK);
		assert(env->pt.dma.tlbi_pin_count == 2U);
		assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x80ULL, 0x8100U, 0) == GL2_PT_OK);
		assert(gl2_fr_ref_cnt(env->frames[pfn_la]) == 0ULL);
		assert(gl2_fr_ref_cnt(env->frames[pfn_lb]) == 1ULL);
		assert(env->pt.dma.tlbi_pin_count == 1U);
		assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, va_base + 0x80ULL, 0x8101U, 0) == GL2_PT_OK);
		assert(gl2_fr_ref_cnt(env->frames[pfn_lb]) == 0ULL);
		assert(env->pt.dma.tlbi_pin_count == 0U);

		env_destroy(env);
		free(env);
	}
}

struct ro_sealed_probe_ctx {
	uint32_t probe_calls;
	uint32_t mmio_reads;
	uint32_t mmio_writes;
	uint64_t ro_pa;
	uint64_t ro_size;
};

static struct ro_sealed_probe_ctx *g_ro_ctx;

static enum gl2_pt_dart_probe_result
ro_sealed_probe_cb(const void *fdt, int node, uint64_t pa, uint64_t size,
		   uint32_t dart_flags, bool may_inherit_live, void *opaque)
{
	struct ro_sealed_probe_ctx *c = (struct ro_sealed_probe_ctx *)opaque;

	(void)fdt;
	(void)node;
	(void)pa;
	(void)size;
	(void)dart_flags;
	(void)may_inherit_live;
	c->probe_calls++;
	return GL2_DART_PROBE_MEDIATED;
}

static uint32_t ro_sealed_read32(uint64_t mmio_va, uint64_t pa, void *opaque)
{
	(void)mmio_va;
	(void)opaque;
	if (g_ro_ctx && pa >= g_ro_ctx->ro_pa && pa < g_ro_ctx->ro_pa + g_ro_ctx->ro_size)
		g_ro_ctx->mmio_reads++;
	return 0U;
}

static void ro_sealed_write32(uint64_t mmio_va, uint64_t pa, uint32_t val, void *opaque)
{
	(void)mmio_va;
	(void)val;
	(void)opaque;
	if (g_ro_ctx && pa >= g_ro_ctx->ro_pa && pa < g_ro_ctx->ro_pa + g_ro_ctx->ro_size)
		g_ro_ctx->mmio_writes++;
}

static void test_dma_ro_sealed(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	void *fdt = calloc(1, 16384);
	const uint64_t pa_dis1 = 0x390000000ULL;
	const uint64_t pa_dis2 = 0x390010000ULL;
	const uint64_t pa_en = 0x390020000ULL;
	const uint64_t pa_small = 0x390030000ULL;
	const uint64_t pa_dapf = 0x390040000ULL;
	struct ro_sealed_probe_ctx ctx;
	struct gl2_pt_host_ops hops;
	struct gl2_pt_dma_adopt_err derr;
	size_t total = 0, unmed = 0;

	assert(env && fdt);
	env_init_pre_activate(env);
	assert(fdt_create_empty_tree(fdt, 16384) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);

	/* 1. Disabled *-dart-smmu with page-aligned reg[0] -> RO_ONLY, no probe/tun/pd/leaf */
	int n1 = fdt_add_subnode(fdt, 0, "iommu@390000000");

	assert(n1 >= 0);
	assert(fdt_setprop_string(fdt, n1, "compatible", "apple,t8132-dart-smmu") == 0);
	assert(fdt_setprop_string(fdt, n1, "status", "disabled") == 0);
	assert(fdt_setprop_u32(fdt, n1, "phandle", 101) == 0);
	assert(fdt_setprop_u32(fdt, n1, "#iommu-cells", 1) == 0);
	fdt64_t r1[2] = { cpu_to_fdt64(pa_dis1), cpu_to_fdt64(0x10000ULL) };
	assert(fdt_setprop(fdt, n1, "reg", r1, sizeof(r1)) == 0);
	/* Even with tunables & bad power-domains, RO_ONLY skips recording them. */
	fdt32_t tun[3] = { cpu_to_fdt32(0x100), cpu_to_fdt32(0x1), cpu_to_fdt32(0x1) };
	assert(fdt_setprop(fdt, n1, "apple,tunable", tun, sizeof(tun)) == 0);
	assert(fdt_setprop_u32(fdt, n1, "power-domains", 9999) == 0);

	/* Consumer referencing disabled dart-smmu must not add leaf_mmio[]. */
	int dev = fdt_add_subnode(fdt, 0, "isp@0");

	assert(dev >= 0);
	fdt32_t iom[2] = { cpu_to_fdt32(101), cpu_to_fdt32(0) };
	assert(fdt_setprop(fdt, dev, "iommus", iom, sizeof(iom)) == 0);
	fdt64_t dapf[2] = { cpu_to_fdt64(pa_dapf), cpu_to_fdt64(0x4000ULL) };
	assert(fdt_setprop(fdt, dev, "apple,dapf-ranges", dapf, sizeof(dapf)) == 0);

	/* 2. Exact apple,dart-smmu disabled -> RO_ONLY */
	int n2 = fdt_add_subnode(fdt, 0, "iommu@390010000");

	assert(n2 >= 0);
	assert(fdt_setprop_string(fdt, n2, "compatible", "apple,dart-smmu") == 0);
	assert(fdt_setprop_string(fdt, n2, "status", "disabled") == 0);
	fdt64_t r2[2] = { cpu_to_fdt64(pa_dis2), cpu_to_fdt64(0x4000ULL) };
	assert(fdt_setprop(fdt, n2, "reg", r2, sizeof(r2)) == 0);

	/* 3. Enabled *-dart-smmu -> stays UNMEDIATED (compat) */
	int n3 = fdt_add_subnode(fdt, 0, "iommu@390020000");

	assert(n3 >= 0);
	assert(fdt_setprop_string(fdt, n3, "compatible", "apple,t8132-dart-smmu") == 0);
	assert(fdt_setprop_string(fdt, n3, "status", "okay") == 0);
	fdt64_t r3[2] = { cpu_to_fdt64(pa_en), cpu_to_fdt64(0x4000ULL) };
	assert(fdt_setprop(fdt, n3, "reg", r3, sizeof(r3)) == 0);

	/* 4. Disabled *-dart-smmu undersized (< 1 page) -> stays UNMEDIATED (compat) */
	int n4 = fdt_add_subnode(fdt, 0, "iommu@390030000");

	assert(n4 >= 0);
	assert(fdt_setprop_string(fdt, n4, "compatible", "apple,t8132-dart-smmu") == 0);
	assert(fdt_setprop_string(fdt, n4, "status", "disabled") == 0);
	fdt64_t r4[2] = { cpu_to_fdt64(pa_small), cpu_to_fdt64(0x1000ULL) };
	assert(fdt_setprop(fdt, n4, "reg", r4, sizeof(r4)) == 0);

	memset(&ctx, 0, sizeof(ctx));
	ctx.ro_pa = pa_dis1;
	ctx.ro_size = 0x10000ULL;
	assert(gl2_pt_dma_inventory_from_fdt(&env->pt, fdt, ro_sealed_probe_cb,
					     &ctx, &total, &unmed) == 0);
	assert(ctx.probe_calls == 0U);
	assert(total == 4U && unmed == 2U);
	assert(env->pt.dma.tunable_count == 0U);
	assert(env->pt.dma.pd_psreg_count == 0U);
	assert(env->pt.dma.leaf_mmio_count == 0U);

	int idx_dis1 = -1, idx_dis2 = -1, idx_en = -1, idx_small = -1;

	for (uint32_t i = 0; i < env->pt.dma.mmio_count; i++) {
		if (env->pt.dma.mmio[i].pa_base == pa_dis1)
			idx_dis1 = (int)i;
		else if (env->pt.dma.mmio[i].pa_base == pa_dis2)
			idx_dis2 = (int)i;
		else if (env->pt.dma.mmio[i].pa_base == pa_en)
			idx_en = (int)i;
		else if (env->pt.dma.mmio[i].pa_base == pa_small)
			idx_small = (int)i;
	}
	assert(idx_dis1 >= 0 && idx_dis2 >= 0 && idx_en >= 0 && idx_small >= 0);

	assert((env->pt.dma.mmio[idx_dis1].state & GL2_DMA_MMIO_S_RO_ONLY) != 0U);
	assert((env->pt.dma.mmio[idx_dis1].state & GL2_DMA_MMIO_S_UNMEDIATED) == 0U);
	assert(env->pt.dma.mmio[idx_dis1].reason == GL2_DMA_INV_REASON_RO_SEALED);
	assert((env->pt.dma.mmio[idx_dis2].state & GL2_DMA_MMIO_S_RO_ONLY) != 0U);
	assert(env->pt.dma.mmio[idx_dis2].reason == GL2_DMA_INV_REASON_RO_SEALED);
	assert((env->pt.dma.mmio[idx_en].state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
	assert(env->pt.dma.mmio[idx_en].reason == GL2_DMA_INV_REASON_UNMED_COMPAT);
	assert((env->pt.dma.mmio[idx_small].state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
	assert(env->pt.dma.mmio[idx_small].reason == GL2_DMA_INV_REASON_UNMED_COMPAT);

	/* 5. ADOPT skips RO_ONLY without touching MMIO; claim returns -EOPNOTSUPP unchanged */
	hops = *env->pt.host_ops;
	hops.mmio_read32 = ro_sealed_read32;
	hops.mmio_write32 = ro_sealed_write32;
	env->pt.host_ops = &hops;
	g_ro_ctx = &ctx;

	assert(gl2_pt_dma_adopt_finalize_ex(&env->pt, &derr) == GL2_PT_OK);
	assert(ctx.mmio_reads == 0U && ctx.mmio_writes == 0U);
	env->pt.sprr_perm_el1 = TEST_SPRR_EL1;
	env->pt.layout_set = 1U;
	env->pt.active = 1U;

	uint16_t saved_st = env->pt.dma.mmio[idx_dis1].state;
	uint8_t saved_rsn = env->pt.dma.mmio[idx_dis1].reason;

	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pa_dis1, 0x10000ULL,
					     0U) == GL2_PT_ERR_OPNOTSUPP);
	assert(env->pt.dma.mmio[idx_dis1].state == saved_st);
	assert(env->pt.dma.mmio[idx_dis1].reason == saved_rsn);

	/* 6. Overlap checks protect RO_ONLY: S1 RW, S2, IOMMU leaf, leaf-allowlist refused; S1 RO allowed */
	uint32_t pfn_l3 = 60U;
	uint32_t pfn_s2 = 61U;
	uint32_t pfn_dl3 = 62U;

	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pa_dis1, PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pa_dis1, PTE_SLOT11_KRO), 3) == GL2_PT_OK);

	/* WRITE_MMIO32 via the valid Slot-11 VA is refused because entry is never READY */
	env->pt.boot.kernel_root_level = 3U;
	env->pt.kernel_root_pa = pfn_pa(pfn_l3);
	assert(gl2_pt_dma_dart_write_mmio32(&env->pt, 0, 0xFFFF000000000000ULL,
					    0x1234U, 0ULL) == GL2_PT_ERR_ACCES);
	assert(ctx.mmio_reads == 0U && ctx.mmio_writes == 0U);

	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_s2), GL2_PT_FRAME_S2_PT, 3,
			     0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_s2), 0,
				  mk_s2_l3_pte(pa_dis1, true, false, false), 3) == GL2_PT_ERR_ACCES);

	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_dl3), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_dl3), 0,
					   mk_dart2_pte(pa_dis1),
					   3U | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);

	assert(gl2_pt_dma_mmio_overlaps(&env->pt, pa_dis1, 0x4000ULL));
	assert(gl2_pt_dma_leaf_mmio_add(&env->pt, pa_dis1, 0x4000ULL) != 0);

	/* 7. Overlapping mediated DART with RO_ONLY fails inventory closed */
	g_ro_ctx = NULL;
	env_destroy(env);
	env_init_pre_activate(env);
	int n_ov = fdt_add_subnode(fdt, 0, "dart@390004000");

	assert(n_ov >= 0);
	assert(fdt_setprop_string(fdt, n_ov, "compatible", "apple,t8110-dart") == 0);
	fdt64_t r_ov[2] = { cpu_to_fdt64(pa_dis1 + 0x4000ULL), cpu_to_fdt64(0x4000ULL) };
	assert(fdt_setprop(fdt, n_ov, "reg", r_ov, sizeof(r_ov)) == 0);
	assert(gl2_pt_dma_inventory_from_fdt(&env->pt, fdt, NULL, NULL, NULL, NULL) != 0);

	env_destroy(env);
	free(fdt);
	free(env);
}

/* CPU reset-vector registers the loader seals where no hardware lock holds them */
static uint64_t g_rv_regs[3];
static uint64_t g_rv_vals[3];
static uint32_t g_rv_writes;

static uint32_t reset_vec_read32(uint64_t mmio_va, uint64_t pa, void *opaque)
{
	(void)mmio_va;
	(void)opaque;
	for (int i = 0; i < 3; i++) {
		if (pa == g_rv_regs[i])
			return (uint32_t)g_rv_vals[i];
		if (pa == g_rv_regs[i] + 4ULL)
			return (uint32_t)(g_rv_vals[i] >> 32);
	}
	return 0U;
}

static void reset_vec_write32(uint64_t mmio_va, uint64_t pa, uint32_t val, void *opaque)
{
	(void)mmio_va;
	(void)pa;
	(void)val;
	(void)opaque;
	g_rv_writes++;
}

static void test_dma_reset_vector_seal(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	const uint64_t pg0 = 0x210050000ULL;
	const uint64_t pg1 = 0x210150000ULL;
	const uint64_t mask = 0x0000FFFFFFFFF001ULL;
	const uint64_t vec = 0x0000000808F0C000ULL;
	struct gl2_pt_host_ops hops;
	struct gl2_pt_dma_adopt_err derr;
	int idx0 = -1, idx1 = -1;

	assert(env);
	env_init_pre_activate(env);

	/* 1. The kind is read-only by construction; no flags, never unmediated */
	assert(gl2_pt_dma_inventory_add(&env->pt, pg0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_CPU_RESET, 0U, true) != 0);
	assert(gl2_pt_dma_inventory_add(&env->pt, pg0, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_CPU_RESET, 1U, false) != 0);
	assert(env->pt.dma.mmio_count == 0U);

	/* 2. Bad register descriptions are refused and leave nothing behind */
	assert(gl2_pt_dma_reset_vector_add(&env->pt, pg0 + 4ULL, mask, vec) != 0);
	assert(gl2_pt_dma_reset_vector_add(&env->pt, pg0, 0ULL, 0ULL) != 0);
	assert(gl2_pt_dma_reset_vector_add(&env->pt, pg0, mask, vec | 2ULL) != 0);
	assert(gl2_pt_dma_reset_vector_add(&env->pt, pfn_pa(40), mask, vec) != 0);
	assert(env->pt.dma.mmio_count == 0U && env->pt.dma.reset_vec_count == 0U);

	/* 3. Two cores in one page share a range; a repeated register is refused */
	assert(gl2_pt_dma_reset_vector_add(&env->pt, pg0, mask, vec | 1ULL) == 0);
	assert(gl2_pt_dma_reset_vector_add(&env->pt, pg0 + 0x100ULL, mask, vec) == 0);
	assert(gl2_pt_dma_reset_vector_add(&env->pt, pg0, mask, vec) != 0);
	assert(gl2_pt_dma_reset_vector_add(&env->pt, pg1, mask, vec) == 0);
	assert(env->pt.dma.mmio_count == 2U && env->pt.dma.reset_vec_count == 3U);
	for (uint32_t i = 0; i < env->pt.dma.mmio_count; i++) {
		const struct gl2_pt_dma_mmio_range *r = &env->pt.dma.mmio[i];

		assert(r->kind == GL2_PT_DMA_MMIO_KIND_CPU_RESET);
		assert(r->state == (GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_RO_ONLY));
		assert(r->reason == GL2_DMA_INV_REASON_RESET_VECTOR);
		if (r->pa_base == pg0)
			idx0 = (int)i;
		if (r->pa_base == pg1)
			idx1 = (int)i;
	}
	assert(idx0 >= 0 && idx1 >= 0);

	/* 4. A mediated range over a sealed page fails; nothing is added once sealed */
	assert(gl2_pt_dma_inventory_add(&env->pt, pg1, 0x4000ULL,
					GL2_PT_DMA_MMIO_KIND_DART, 0U, false) != 0);
	env->pt.dma.inventory_sealed = 1U;
	assert(gl2_pt_dma_reset_vector_add(&env->pt, pg1 + 0x4000ULL, mask, vec) != 0);

	hops = *env->pt.host_ops;
	hops.mmio_read32 = reset_vec_read32;
	hops.mmio_write32 = reset_vec_write32;
	env->pt.host_ops = &hops;
	g_rv_regs[0] = pg0;
	g_rv_regs[1] = pg1;
	g_rv_regs[2] = pg0 + 0x100ULL;
	g_rv_vals[2] = vec;
	g_rv_writes = 0U;

	/* 5. ADOPT refuses a vector that moved, naming the register and what it holds */
	g_rv_vals[0] = 0x0110000000000000ULL | vec | 1ULL;
	g_rv_vals[1] = 0x0110000000000000ULL | (vec + 0x4000ULL);
	uint32_t slot0 = env->pt.dma.mon_mmio_next_slot;

	memset(&derr, 0, sizeof(derr));
	assert(gl2_pt_dma_adopt_finalize_ex(&env->pt, &derr) == GL2_PT_ERR_ACCES);
	assert(derr.code == GL2_DMA_ADOPT_ERR_RESET_VECTOR);
	assert(derr.pa_base == pg1 && derr.detail == g_rv_vals[1]);
	assert(!(env->pt.dma.mmio[idx0].state & GL2_DMA_MMIO_S_MON_MAPPED));
	assert(!(env->pt.dma.mmio[idx1].state & GL2_DMA_MMIO_S_MON_MAPPED));
	assert(env->pt.dma.mon_mmio_next_slot == slot0);

	/* A lock bit that went away is a change too */
	g_rv_vals[0] = vec;
	g_rv_vals[1] = vec;
	memset(&derr, 0, sizeof(derr));
	assert(gl2_pt_dma_adopt_finalize_ex(&env->pt, &derr) == GL2_PT_ERR_ACCES);
	assert(derr.code == GL2_DMA_ADOPT_ERR_RESET_VECTOR && derr.pa_base == pg0);
	assert(env->pt.dma.mon_mmio_next_slot == slot0);

	/* 6. Bits outside the mask do not matter; ADOPT passes without a write */
	g_rv_vals[0] = 0x0100000000000000ULL | vec | 1ULL;
	g_rv_vals[1] = 0x0110000000000000ULL | vec | 0x10ULL;
	assert(gl2_pt_dma_adopt_finalize_ex(&env->pt, &derr) == GL2_PT_OK);
	assert(g_rv_writes == 0U);
	assert(env->pt.dma.mmio[idx0].state & GL2_DMA_MMIO_S_RO_ONLY);
	env->pt.sprr_perm_el1 = TEST_SPRR_EL1;
	env->pt.layout_set = 1U;
	env->pt.active = 1U;

	/* 7. The kernel can read the page, never write it, never hand it to a guest or a device */
	uint32_t pfn_l3 = 60U;
	uint32_t pfn_s2 = 61U;
	uint32_t pfn_dl3 = 62U;

	assert(gl2_pt_dma_dart_register_mmio(&env->pt, 0, pg1, 0x4000ULL,
					     0U) != GL2_PT_OK);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pg1, PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pg1, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	/* Read-only to EL0 still counts as writable */
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_l3), 1,
				  mk_l3_pte(pg1, PTE_SLOT11_KRO | GL2_PTE_AP_EL0),
				  3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_s2), GL2_PT_FRAME_S2_PT, 3,
			     0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(pfn_s2), 0,
				  mk_s2_l3_pte(pg1, true, false, false), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(pfn_dl3), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(pfn_dl3), 0,
					   mk_dart2_pte(pg1),
					   3U | GL2_PT_DART_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(g_rv_writes == 0U);

	/* 8. A sealed page with no register recorded for it fails ADOPT closed */
	env_destroy(env);
	env_init_pre_activate(env);
	test_inv_add(&env->pt, pg0, 0x4000ULL, GL2_PT_DMA_MMIO_KIND_CPU_RESET, 0U, false);
	memset(&derr, 0, sizeof(derr));
	assert(gl2_pt_dma_adopt_finalize_ex(&env->pt, &derr) == GL2_PT_ERR_ACCES);
	assert(derr.code == GL2_DMA_ADOPT_ERR_RESET_VECTOR && derr.pa_base == pg0);

	env_destroy(env);
	free(env);
}

static void test_dma_nvmmu_tcb_and_shadow_prp(void)
{
	struct test_env env;
	uint64_t feat = 0, val = 0, stat = 0;

	env_init(&env);

	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1 | GL2_PT_FEAT_LOCKED_EL0, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_DMA_NVMMU) != 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_DMA_NVMMU, &val) == GL2_PT_OK &&
	       val == GL2_PT_MAX_DMA_NVMMU);

	const uint64_t pfn_kl0 = 300, pfn_kl1 = 301, pfn_kl2 = 302, pfn_kl3 = 303;
	const uint64_t pfn_s2l1 = 304, pfn_s2l2 = 305, pfn_s2l3 = 306;
	const uint64_t pfn_mon = 350;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kl0);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2l1), GL2_PT_FRAME_S2_PT, 1,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2l2), GL2_PT_FRAME_S2_PT, 2, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2l3), GL2_PT_FRAME_S2_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l1), 0, mk_table_pte(pfn_pa(pfn_s2l2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l2), 0, mk_table_pte(pfn_pa(pfn_s2l3)), 2) == GL2_PT_OK);
	assert(gl2_pt_mark_monitor_range(&env.pt, pfn_pa(pfn_mon), GL2_PT_PAGE_SIZE) == GL2_PT_OK);

	/* 1. Retype NVMMU_TCB frames (ASQ TCB, IOSQ TCB, shadow PRP) & verify kernel-RO */
	const uint64_t pfn_asq_tcb = 310;
	const uint64_t pfn_iosq_tcb = 311;
	const uint64_t pfn_sh_prp = 312;
	const uint64_t pfn_req = 313;
	const uint64_t pfn_src_prp0 = 314;
	const uint64_t pfn_src_prp1 = 315;
	const uint64_t pfn_data_base = 320;

	((uint64_t *)pfn_va(&env, pfn_asq_tcb))[7] = 1ULL;
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_asq_tcb), GL2_PT_FRAME_NVMMU_TCB,
			     GL2_PT_NVMMU_ROLE_TCB, 0) == GL2_PT_ERR_INVAL);
	((uint64_t *)pfn_va(&env, pfn_asq_tcb))[7] = 0ULL;
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_asq_tcb), GL2_PT_FRAME_NVMMU_TCB,
			     2, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_asq_tcb), GL2_PT_FRAME_NVMMU_TCB,
			     GL2_PT_NVMMU_ROLE_TCB, 1) == GL2_PT_ERR_INVAL);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_asq_tcb), GL2_PT_FRAME_NVMMU_TCB,
			     GL2_PT_NVMMU_ROLE_TCB, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_iosq_tcb), GL2_PT_FRAME_NVMMU_TCB,
			     GL2_PT_NVMMU_ROLE_TCB, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_sh_prp), GL2_PT_FRAME_NVMMU_TCB,
			     GL2_PT_NVMMU_ROLE_PRP, 0) == GL2_PT_OK);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pfn_pa(pfn_asq_tcb), PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pfn_pa(pfn_asq_tcb), PTE_SLOT8_KRO_GLRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0,
				  mk_l3_pte(pfn_pa(pfn_asq_tcb), PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_s2l3), 0,
				  mk_l3_pte(pfn_pa(pfn_sh_prp), GL2_S2PTE_READ | GL2_S2PTE_WRITE), 3) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 0, 0ULL, 3) == GL2_PT_OK);

	/* 2. Claim-only NVMMU_REGISTER_MMIO: alias check, sealed status PA, RO mapping */
	const uint64_t nvmmu_pa = 0x40dce8000ULL;
	const uint64_t status_pa = 0x44dcc0000ULL;
	const uint64_t unmed_pa = 0x259cc0000ULL;
	const uint16_t nv_flags = GL2_PT_NVMMU_MMIO_F_WRITEQ_32 | GL2_PT_NVMMU_MMIO_F_SECURE_LSQ;

	env.mmio_bank_base[0] = nvmmu_pa;
	env.mmio_bank_base[1] = status_pa;

	/* Uninventoried NVMMU range rejected */
	assert(gl2_pt_dma_nvmmu_register_mmio(&env.pt, 0, nvmmu_pa, GL2_PT_PAGE_SIZE,
					      nv_flags, status_pa) == GL2_PT_ERR_ACCES);

	/* Unmediated NVMMU returns -EOPNOTSUPP */
	test_inv_add(&env.pt, unmed_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_NVMMU, 0U, true);
	assert(gl2_pt_dma_nvmmu_register_mmio(&env.pt, 0, unmed_pa, GL2_PT_PAGE_SIZE,
					      0U, 0ULL) == GL2_PT_ERR_OPNOTSUPP);

	/* Pre-existing writable Stage-1 alias blocks registration */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(nvmmu_pa, PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	test_inv_add(&env.pt, nvmmu_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_NVMMU,
		     nv_flags, false);
	test_nvmmu_status_add(&env.pt, nvmmu_pa, status_pa);
	env.pt.dma.inventory_sealed = 1U;

	/* Forged ctrl_status_pa refused when inventory is sealed */
	assert(gl2_pt_dma_nvmmu_register_mmio(&env.pt, 0, nvmmu_pa, GL2_PT_PAGE_SIZE,
					      nv_flags, status_pa + 0x4000ULL) == GL2_PT_ERR_INVAL);

	assert(gl2_pt_dma_nvmmu_register_mmio(&env.pt, 0, nvmmu_pa, GL2_PT_PAGE_SIZE,
					      nv_flags, status_pa) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1, 0ULL, 3) == GL2_PT_OK);

	assert(gl2_pt_dma_nvmmu_register_mmio(&env.pt, 0, nvmmu_pa, GL2_PT_PAGE_SIZE,
					      nv_flags, status_pa) == GL2_PT_OK);
	/* Idempotent re-register with matching status_pa succeeds; mismatch fails */
	assert(gl2_pt_dma_nvmmu_register_mmio(&env.pt, 0, nvmmu_pa, GL2_PT_PAGE_SIZE,
					      nv_flags, status_pa) == GL2_PT_OK);
	assert(gl2_pt_dma_nvmmu_register_mmio(&env.pt, 0, nvmmu_pa, GL2_PT_PAGE_SIZE,
					      nv_flags, 0ULL) == GL2_PT_ERR_INVAL);

	/* Verify mon_ttbr0 status page PTE uses SPRR slot 11 (AP_RO|UXN|PXN -> G:R) */
	if (env.pt.dma.mon_mmio_l3_pa != 0ULL && env.pt.dma.nvmmu[0].has_status) {
		const uint64_t *mmio_l3 = (const uint64_t *)(env.pt.phys_map_va_base +
					  (env.pt.dma.mon_mmio_l3_pa - env.pt.boot.ram_base));
		uint32_t st_slot = env.pt.dma.nvmmu[0].status_mon_va_off >> GL2_PT_PAGE_SHIFT;
		uint64_t st_pte = mmio_l3[st_slot];

		assert((st_pte & GL2_PTE_OA_MASK) == status_pa);
		assert(gl2_pt_sprr_slot(st_pte) == 11U);
	}

	/* Post-registration writable mapping of nvmmu_pa refused, RO allowed */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(nvmmu_pa, PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(nvmmu_pa, PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1, 0ULL, 3) == GL2_PT_OK);

	/* 3. NVMMU_CONFIG_QUEUE */
	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_ASQ | (64ULL << 8),
					     pfn_pa(pfn_sh_prp), 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_ASQ | (64ULL << 8),
					     pfn_pa(pfn_data_base), 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_ASQ |
					     (GL2_PT_NVMMU_CFG_F_LSQ_ONLY << 16),
					     0ULL, 0) == GL2_PT_OK);
	assert(env.mmio_bank_regs[0][0x13C >> 2] == 1U);

	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_ASQ | (64ULL << 8),
					     pfn_pa(pfn_asq_tcb), 0) == GL2_PT_OK);
	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_IOSQ,
					     pfn_pa(pfn_iosq_tcb), 0) == GL2_PT_OK);
	assert(env.mmio_bank_regs[0][0x100 >> 2] == 63U);
	assert(((uint64_t)env.mmio_bank_regs[0][0x10C >> 2] << 32 |
		env.mmio_bank_regs[0][0x108 >> 2]) == pfn_pa(pfn_asq_tcb));
	assert(((uint64_t)env.mmio_bank_regs[0][0x114 >> 2] << 32 |
		env.mmio_bank_regs[0][0x110 >> 2]) == pfn_pa(pfn_iosq_tcb));
	assert(gl2_fr_aux_cnt(env.frames[pfn_asq_tcb]) == 1U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_iosq_tcb]) == 1U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_asq_tcb), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);

	/* 4. NVMMU_SET_TCB: 0-PRP, 1-PRP, 2-PRP, length bypass checks, and >512 chained PRP list */
	struct gl2_pt_nvmmu_tcb_req *req = (struct gl2_pt_nvmmu_tcb_req *)pfn_va(&env, pfn_req);

	memset(req, 0, sizeof(*req));
	req->command_id = 0;
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_ASQ | (0ULL << 8) | (0ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_OK);
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (0ULL << 8) | (0ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_dma_nvmmu_inval_tcb(&env.pt, 0, nvmmu_pa,
					  GL2_PT_NVMMU_Q_ASQ | (0ULL << 8), &stat) == GL2_PT_OK);
	assert(stat == 0ULL && gl2_fr_valid_cnt(env.frames[pfn_asq_tcb]) == 0U);

	/* Blocker regression: nprps=1/2/3 must reject length exceeding PRP span */
	memset(req, 0, sizeof(*req));
	req->command_id = 2;
	req->dma_flags = 1;
	req->prp1 = pfn_pa(pfn_data_base);
	req->length = 1; /* 2 blocks with nprps=1 */
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8) | (1ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_ERR_INVAL);
	req->prp2 = pfn_pa(pfn_data_base + 1);
	req->length = 15; /* 16 blocks with nprps=2 (would dereference prp2 as PRP list) */
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8) | (2ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_ERR_INVAL);
	req->prp1 = pfn_pa(pfn_data_base) + 0x100ULL;
	req->length = 1; /* 8 KiB + 0x100 > 2 * 4 KiB */
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8) | (2ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_ERR_INVAL);
	req->prp1 = pfn_pa(pfn_data_base);
	req->length = 0;

	/* 1-PRP targeting MONITOR / PT / NVMMU_TCB refused */
	req->prp2 = 0ULL;
	req->prp1 = pfn_pa(pfn_mon);
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8) | (1ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_ERR_ACCES);
	req->prp1 = pfn_pa(pfn_kl3);
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8) | (1ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_ERR_ACCES);
	req->prp1 = pfn_pa(pfn_asq_tcb);
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8) | (1ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_ERR_ACCES);

	/* 2-PRP with aligned length=1 (8 KiB) succeeds */
	req->prp1 = pfn_pa(pfn_data_base);
	req->prp2 = pfn_pa(pfn_data_base + 1);
	req->length = 1;
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8) | (2ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_OK);
	assert(gl2_pt_dma_nvmmu_inval_tcb(&env.pt, 0, nvmmu_pa,
					  GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8), &stat) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base]) == 0U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base + 1]) == 0U);

	/* 2-PRP with AES key/IV on IOSQ tag 2, verifying frame pin & AES scrub on INVAL */
	req->length = 0;
	req->prp1 = pfn_pa(pfn_data_base) + 0x100ULL;
	req->prp2 = pfn_pa(pfn_data_base + 1);
	req->dma_flags = 0x7U;
	memset(req->aes_iv, 0xA5, sizeof(req->aes_iv));
	memset(req->aes_key, 0x5A, sizeof(req->aes_key));
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8) | (2ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base]) == 1U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base + 1]) == 1U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_data_base), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);

	env.mmio_bank_regs[0][0x120 >> 2] = 1U;
	assert(gl2_pt_dma_nvmmu_inval_tcb(&env.pt, 0, nvmmu_pa,
					  GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8), &stat) == GL2_PT_ERR_IO);
	assert(stat == 1ULL);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base]) == 1U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base + 1]) == 1U);

	env.mmio_bank_regs[0][0x120 >> 2] = 0U;
	assert(gl2_pt_dma_nvmmu_inval_tcb(&env.pt, 0, nvmmu_pa,
					  GL2_PT_NVMMU_Q_IOSQ | (2ULL << 8), &stat) == GL2_PT_OK);
	assert(stat == 0ULL);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base]) == 0U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base + 1]) == 0U);
	const uint64_t *iosq_tcb2 = (const uint64_t *)((const uint8_t *)pfn_va(&env, pfn_iosq_tcb) + 2U * 128U);

	for (uint32_t w = 0; w < 16U; w++)
		assert(iosq_tcb2[w] == 0ULL);

	/* 5. Chained multi-page PRP list (600 PRPs), mid-list rollback, then success */
	uint64_t *src0 = (uint64_t *)pfn_va(&env, pfn_src_prp0);
	uint64_t *src1 = (uint64_t *)pfn_va(&env, pfn_src_prp1);
	const uint32_t nprps_big = 600U;

	for (uint32_t i = 0; i < 511U; i++)
		src0[i] = pfn_pa(pfn_data_base + (i % 8U)) + ((i & 3U) * GL2_PT_4K_SIZE);
	src0[511] = pfn_pa(pfn_src_prp1);
	for (uint32_t i = 0; i < 88U; i++)
		src1[i] = pfn_pa(pfn_data_base + 8U + (i % 8U)) + ((i & 3U) * GL2_PT_4K_SIZE);

	src1[1] = pfn_pa(pfn_mon);
	memset(req, 0, sizeof(*req));
	req->command_id = 5;
	req->dma_flags = 1;
	req->prp1 = pfn_pa(pfn_data_base);
	req->prp2 = pfn_pa(pfn_src_prp0);
	req->length = (uint16_t)nprps_big; /* 601 > 600 -> rejected before scanning */
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (5ULL << 8) |
					((uint64_t)nprps_big << 16),
					pfn_pa(pfn_req), pfn_pa(pfn_sh_prp)) == GL2_PT_ERR_INVAL);
	req->length = (uint16_t)(nprps_big - 1U);
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (5ULL << 8) |
					((uint64_t)nprps_big << 16),
					pfn_pa(pfn_req), pfn_pa(pfn_sh_prp)) == GL2_PT_ERR_ACCES);
	for (uint64_t i = 0; i < 16U; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_data_base + i]) == 0U);
	assert(gl2_fr_valid_cnt(env.frames[pfn_sh_prp]) == 0U);

	src1[1] = pfn_pa(pfn_data_base + 9U);
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (5ULL << 8) |
					((uint64_t)nprps_big << 16),
					pfn_pa(pfn_req), pfn_pa(pfn_sh_prp)) == GL2_PT_OK);
	const uint64_t *iosq_tcb5 = (const uint64_t *)((const uint8_t *)pfn_va(&env, pfn_iosq_tcb) + 5U * 128U);
	const uint64_t *sh_words = (const uint64_t *)pfn_va(&env, pfn_sh_prp);

	assert(iosq_tcb5[4] == pfn_pa(pfn_sh_prp));
	assert(sh_words[511] == pfn_pa(pfn_sh_prp) + GL2_PT_4K_SIZE);
	assert(sh_words[512 + 1] == pfn_pa(pfn_data_base + 9U));
	assert(gl2_fr_valid_cnt(env.frames[pfn_sh_prp]) == 1U);

	req->command_id = 6;
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (6ULL << 8) |
					((uint64_t)nprps_big << 16),
					pfn_pa(pfn_req), pfn_pa(pfn_sh_prp)) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_sh_prp), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);

	/* 6. RESET_CTRL(FORCE_STOPPED): refused while CC.EN=1 or CSTS.RDY=1 */
	env.mmio_bank_regs[0][0x120 >> 2] = 1U;
	env.mmio_bank_regs[1][0x14 >> 2] = 1U;
	env.mmio_bank_regs[1][0x1C >> 2] = 1U;
	assert(gl2_pt_dma_nvmmu_reset_ctrl(&env.pt, 0, nvmmu_pa,
					   GL2_PT_NVMMU_RESET_F_STOPPED) == GL2_PT_ERR_BUSY);
	env.mmio_bank_regs[1][0x14 >> 2] = 0U;
	assert(gl2_pt_dma_nvmmu_reset_ctrl(&env.pt, 0, nvmmu_pa,
					   GL2_PT_NVMMU_RESET_F_STOPPED) == GL2_PT_ERR_BUSY);
	env.mmio_bank_regs[1][0x1C >> 2] = 0U;
	assert(gl2_pt_dma_nvmmu_reset_ctrl(&env.pt, 0, nvmmu_pa,
					   GL2_PT_NVMMU_RESET_F_STOPPED) == GL2_PT_OK);
	for (uint64_t i = 0; i < 16U; i++)
		assert(gl2_fr_ref_cnt(env.frames[pfn_data_base + i]) == 0U);
	assert(gl2_fr_valid_cnt(env.frames[pfn_sh_prp]) == 0U);
	assert(gl2_fr_valid_cnt(env.frames[pfn_iosq_tcb]) == 0U);

	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa, GL2_PT_NVMMU_Q_ASQ, 0ULL, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa, GL2_PT_NVMMU_Q_IOSQ, 0ULL, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_asq_tcb), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_iosq_tcb), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_sh_prp), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

	env_destroy(&env);

	/* REGS mode refuses NVMMU ops and omits GL2_PT_FEAT_DMA_NVMMU */
	env_init_regs(&env);
	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1 | GL2_PT_FEAT_LOCKED_EL0, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_DMA_NVMMU) == 0ULL);
	assert(gl2_pt_dma_nvmmu_register_mmio(&env.pt, 0, nvmmu_pa, GL2_PT_PAGE_SIZE, 0, 0) ==
	       GL2_PT_ERR_OPNOTSUPP);
	env_destroy(&env);
}

static void test_uat_fw_mem_add(struct gl2_pt_state *pt, uint64_t pa, uint64_t size)
{
	uint32_t sa = pt->active, ss = pt->dma.inventory_sealed;

	pt->active = 0U;
	pt->dma.inventory_sealed = 0U;
	assert(gl2_pt_dma_uat_fw_mem_add(pt, pa, size) == 0);
	pt->dma.inventory_sealed = ss;
	pt->active = sa;
}

static void test_dma_gpu_uat(void)
{
	struct test_env env;
	uint64_t feat = 0, cap = 0;

	env_init(&env);

	const uint64_t pfn_kl0 = 40;
	const uint64_t pfn_kl1 = 41;
	const uint64_t pfn_kl2 = 42;
	const uint64_t pfn_kl3 = 43;
	const uint64_t pfn_ttbat = 50;
	const uint64_t pfn_fw_root = 52; /* 20 contiguous pages: page 0=L1, 1=L2, 2=L3, 16=sec L1 */
	const uint64_t pfn_res_l2 = 74;
	const uint64_t pfn_dyn_l1 = 76;
	const uint64_t pfn_dyn_l2 = 77;
	const uint64_t pfn_dyn_l3 = 78;
	const uint64_t pfn_fw_leaf = 79;
	const uint64_t pfn_sec_l2 = 80;
	const uint64_t pfn_sec_l3 = 81;
	const uint64_t pfn_sec_leaf = 82;
	const uint64_t pfn_data_base = 100; /* 300 contiguous ORDINARY data frames */
	const uint64_t pfn_mon_target = 410;
	const uint64_t pfn_bad_fw = 420;
	const uint64_t leaf_attr = (1ULL << 10) | (2ULL << 6) | (2ULL << 2) | (0x9ULL << 52) | 3ULL;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl0), 0, mk_table_pte(pfn_pa(pfn_kl1)), 0) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0, mk_table_pte(pfn_pa(pfn_kl2)), 1) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl2), 0, mk_table_pte(pfn_pa(pfn_kl3)), 2) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kl0);

	/* Mark a MONITOR frame for forged-leaf test */
	env.frames[pfn_mon_target] = gl2_fr_make(GL2_PT_FRAME_MONITOR, 0U, 0U, false, 0ULL, 0U, 0U);

	/* 1. Version, feature bit, and capability */
	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1 | GL2_PT_FEAT_LOCKED_EL0, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_DMA_GPU_UAT) != 0ULL);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_DMA_UAT, &cap) == GL2_PT_OK);
	assert(cap == GL2_PT_UAT_MAX_CTX);

	/* Blocker #1a: un-adopted GPU_UAT_REGISTER rejected */
	const uint64_t gpu_mmio = 0x28a600000ULL;
	const uint64_t dart_mmio = 0x500300000ULL;
	const uint64_t unmed_dart_mmio = 0x500400000ULL;

	env.pt.dma.inventory_sealed = 1U;
	assert(gl2_pt_dma_uat_register(&env.pt, 0, pfn_pa(pfn_res_l2), GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_RES_TABLE,
				       GL2_PT_UAT_REG_F_CLEAN_POC) == GL2_PT_ERR_ACCES);

	/* Populate sealed UAT inventory (OAS=42, secondary root=16, GPU MMIO allowlist) */
	test_uat_inv_add(&env.pt, pfn_pa(pfn_res_l2), GL2_PT_PAGE_SIZE, GL2_PT_UAT_ROLE_RES_TABLE);
	test_uat_inv_add_ex(&env.pt, pfn_pa(pfn_fw_root), 20ULL * GL2_PT_PAGE_SIZE,
			    GL2_PT_UAT_ROLE_FW_ROOT, 16U);
	test_uat_inv_add(&env.pt, pfn_pa(pfn_ttbat), GL2_PT_PAGE_SIZE, GL2_PT_UAT_ROLE_TTBAT);
	test_uat_mmio_add(&env.pt, gpu_mmio, GL2_PT_PAGE_SIZE);
	test_uat_fw_mem_add(&env.pt, pfn_pa(pfn_fw_leaf), GL2_PT_PAGE_SIZE);
	test_uat_fw_mem_add(&env.pt, pfn_pa(pfn_sec_leaf), GL2_PT_PAGE_SIZE);

	/* Blocker #1b: crafted pre-ADOPT FW_ROOT L1 -> ORDINARY rejected and rolled back */
	((uint64_t *)pfn_va(&env, pfn_fw_root))[0] = pfn_pa(pfn_data_base) | 3ULL;
	assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_type(env.frames[pfn_res_l2]) == GL2_PT_FRAME_ORDINARY);
	assert(gl2_fr_type(env.frames[pfn_fw_root]) == GL2_PT_FRAME_ORDINARY);
	assert(gl2_fr_type(env.frames[pfn_ttbat]) == GL2_PT_FRAME_ORDINARY);
	assert(env.pt.dma.uat.adopted == 0U && env.pt.dma.uat.res_count == 0U);

	/* Blocker #1c: crafted pre-ADOPT FW_ROOT L3 -> MONITOR rejected without leaf pin leak */
	((uint64_t *)pfn_va(&env, pfn_fw_root))[0] = pfn_pa(pfn_fw_root + 1) | 3ULL;
	((uint64_t *)pfn_va(&env, pfn_fw_root + 1))[0] = pfn_pa(pfn_fw_root + 2) | 3ULL;
	((uint64_t *)pfn_va(&env, pfn_fw_root + 2))[0] = pfn_pa(pfn_fw_leaf) | leaf_attr;
	((uint64_t *)pfn_va(&env, pfn_fw_root + 2))[1] = pfn_pa(pfn_mon_target) | leaf_attr;
	assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_type(env.frames[pfn_fw_root]) == GL2_PT_FRAME_ORDINARY);
	assert(gl2_fr_ref_cnt(env.frames[pfn_fw_leaf]) == 0ULL);

	/* Blocker #1d: crafted pre-ADOPT RES_TABLE L2 -> untyped ORDINARY rejected */
	((uint64_t *)pfn_va(&env, pfn_fw_root + 2))[1] = 0ULL;
	((uint64_t *)pfn_va(&env, pfn_res_l2))[0] = pfn_pa(pfn_data_base) | 3ULL;
	assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_type(env.frames[pfn_res_l2]) == GL2_PT_FRAME_ORDINARY);
	((uint64_t *)pfn_va(&env, pfn_res_l2))[0] = 0ULL;

	/* Blocker #1e: crafted pre-ADOPT secondary root L3 -> MONITOR rejected */
	((uint64_t *)pfn_va(&env, pfn_fw_root + 16))[0] = pfn_pa(pfn_fw_root + 17) | 3ULL;
	((uint64_t *)pfn_va(&env, pfn_fw_root + 17))[0] = pfn_pa(pfn_fw_root + 18) | 3ULL;
	((uint64_t *)pfn_va(&env, pfn_fw_root + 18))[0] = pfn_pa(pfn_sec_leaf) | leaf_attr;
	((uint64_t *)pfn_va(&env, pfn_fw_root + 18))[1] = pfn_pa(pfn_mon_target) | leaf_attr;
	assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_ERR_ACCES);
	((uint64_t *)pfn_va(&env, pfn_fw_root + 18))[1] = 0ULL;

	/* Blocker #1f: writable Stage-1 alias blocks ADOPT */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(pfn_pa(pfn_ttbat), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1, 0ULL, 3) == GL2_PT_OK);

	/* Blocker #1g: pre-ADOPT TTBAT with untyped ORDINARY entry rejected and rolled back */
	((uint64_t *)pfn_va(&env, pfn_ttbat))[0] = pfn_pa(pfn_data_base) | 1ULL;
	assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_type(env.frames[pfn_ttbat]) == GL2_PT_FRAME_ORDINARY);
	((uint64_t *)pfn_va(&env, pfn_ttbat))[0] = 0ULL;

	/* 2. ADOPT succeeds: tables are immediately RO even before GPU_UAT_REGISTER */
	assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_OK);
	assert(gl2_fr_type(env.frames[pfn_ttbat]) == GL2_PT_FRAME_GPU_UAT_PT);
	assert(gl2_fr_type(env.frames[pfn_fw_root]) == GL2_PT_FRAME_GPU_UAT_PT);
	assert(gl2_fr_type(env.frames[pfn_res_l2]) == GL2_PT_FRAME_GPU_UAT_PT);
	/* Never-registered table cannot be mapped writable in Stage-1 */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(pfn_pa(pfn_ttbat), PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);

	/* Blocker #2: OAS override and secondary-root override refused on claim */
	assert(gl2_pt_dma_uat_register(&env.pt, 0, pfn_pa(pfn_res_l2), GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_RES_TABLE,
				       GL2_PT_UAT_REG_F_CLEAN_POC | (40ULL << 8)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_uat_register(&env.pt, 0, pfn_pa(pfn_res_l2), GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_RES_TABLE,
				       GL2_PT_UAT_REG_F_CLEAN_POC | (1ULL << 16)) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_uat_register(&env.pt, 0, pfn_pa(pfn_fw_root), 20ULL * GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_FW_ROOT,
				       GL2_PT_UAT_REG_F_CLEAN_POC | (5ULL << 16)) == GL2_PT_ERR_INVAL);

	/* Pure claim succeeds with matching or zero OAS/sec_root */
	assert(gl2_pt_dma_uat_register(&env.pt, 0, pfn_pa(pfn_res_l2), GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_RES_TABLE,
				       GL2_PT_UAT_REG_F_CLEAN_POC) == GL2_PT_OK);
	assert(gl2_pt_dma_uat_register(&env.pt, 0, pfn_pa(pfn_fw_root), 20ULL * GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_FW_ROOT,
				       GL2_PT_UAT_REG_F_CLEAN_POC | (16ULL << 16)) == GL2_PT_OK);
	assert(gl2_pt_dma_uat_register(&env.pt, 0, pfn_pa(pfn_fw_root), 20ULL * GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_FW_ROOT,
				       GL2_PT_UAT_REG_F_CLEAN_POC) == GL2_PT_OK);
	assert(gl2_pt_dma_uat_register(&env.pt, 0, pfn_pa(pfn_ttbat), GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_TTBAT,
				       GL2_PT_UAT_REG_F_CLEAN_POC | (42ULL << 8)) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_fw_leaf]) == 0ULL);
	assert(gl2_fr_ref_cnt(env.frames[pfn_sec_leaf]) == 0ULL);
	assert(gl2_fr_level(env.frames[pfn_fw_root]) == 2U && gl2_fr_is_root(env.frames[pfn_fw_root]));
	assert(gl2_fr_level(env.frames[pfn_fw_root + 1]) == 1U);
	assert(gl2_fr_level(env.frames[pfn_fw_root + 2]) == 0U);
	assert(gl2_fr_level(env.frames[pfn_fw_root + 16]) == 2U &&
	       gl2_fr_is_root(env.frames[pfn_fw_root + 16]));
	assert(gl2_fr_level(env.frames[pfn_fw_root + 17]) == 1U);
	assert(gl2_fr_level(env.frames[pfn_fw_root + 18]) == 0U);
	assert(gl2_fr_level(env.frames[pfn_res_l2]) == 1U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ttbat), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1,
				  mk_l3_pte(pfn_pa(pfn_ttbat), PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_kl3), 1, 0ULL, 3) == GL2_PT_OK);

	/* 3. Dynamic RETYPE L1/L2/L3 + zero verification + write into secondary L1 root */
	((uint64_t *)pfn_va(&env, pfn_dyn_l1))[0] = 0xDEADBEEFULL;
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dyn_l1), GL2_PT_FRAME_GPU_UAT_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_ERR_INVAL);
	((uint64_t *)pfn_va(&env, pfn_dyn_l1))[0] = 0ULL;
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dyn_l1), GL2_PT_FRAME_GPU_UAT_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT | GL2_PT_UAT_RETYPE_F_CLEAN_POC) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dyn_l2), GL2_PT_FRAME_GPU_UAT_PT, 1, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dyn_l3), GL2_PT_FRAME_GPU_UAT_PT, 0, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_fw_root + 16), 2,
					  pfn_pa(pfn_dyn_l2) | 3ULL, 2ULL) == GL2_PT_OK);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_fw_root + 16), 2,
					  0ULL, 2ULL) == GL2_PT_OK);
	(void)pfn_sec_l2;
	(void)pfn_sec_l3;
	(void)pfn_bad_fw;

	/* 4. TTBAT mediation: rejects ORDINARY, non-root L2, bad ASID, missing valid bit */
	assert(gl2_pt_dma_uat_set_ttb(&env.pt, 0, pfn_pa(pfn_ttbat), 0,
				      pfn_pa(pfn_data_base) | 1ULL, 0ULL, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_uat_set_ttb(&env.pt, 0, pfn_pa(pfn_ttbat), 0,
				      pfn_pa(pfn_dyn_l2) | 1ULL, 0ULL, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_uat_set_ttb(&env.pt, 0, pfn_pa(pfn_ttbat), 0,
				      pfn_pa(pfn_dyn_l1), 0ULL, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_uat_set_ttb(&env.pt, 0, pfn_pa(pfn_ttbat), 2,
				      pfn_pa(pfn_dyn_l1) | 1ULL | (3ULL << 48), 0ULL, 0) ==
	       GL2_PT_ERR_INVAL);

	assert(gl2_pt_dma_uat_set_ttb(&env.pt, 0, pfn_pa(pfn_ttbat), 0,
				      pfn_pa(pfn_dyn_l1) | 1ULL,
				      pfn_pa(pfn_fw_root) | 1ULL, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_uat_set_ttb(&env.pt, 0, pfn_pa(pfn_ttbat), 1,
				      pfn_pa(pfn_dyn_l1) | 1ULL | (1ULL << 48),
				      pfn_pa(pfn_fw_root) | 1ULL | (1ULL << 48), 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_dyn_l1]) == 2U);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dyn_l1), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);

	/* 5. Branch links L1->L2 and L2->L3 (strict level check) */
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l1), 0,
					  pfn_pa(pfn_dyn_l3) | 3ULL, 2ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l1), 0,
					  pfn_pa(pfn_dyn_l2) | 3ULL, 2ULL) == GL2_PT_OK);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l2), 0,
					  pfn_pa(pfn_dyn_l3) | 3ULL, 1ULL) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_dyn_l3]) == 1ULL);

	/* 6. Batched leaf SET (300 pages > 256 quarantine), REPROT, MMIO, rollback, CLEAR */
	uint64_t set_packed = 0ULL | (300ULL << 16) | ((uint64_t)GL2_PT_UAT_RANGE_SET << 32);

	assert(gl2_pt_dma_uat_write_range(&env.pt, 0, pfn_pa(pfn_dyn_l3), set_packed,
					  pfn_pa(pfn_data_base) | leaf_attr,
					  GL2_PT_PAGE_SIZE) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_dyn_l3]) == 300U);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base]) == 1ULL);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base + 299]) == 1ULL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_data_base), GL2_PT_FRAME_PT, 3, 0) ==
	       GL2_PT_ERR_BUSY);

	uint64_t reprot_packed = 0ULL | (4ULL << 16) | ((uint64_t)GL2_PT_UAT_RANGE_REPROT << 32);

	assert(gl2_pt_dma_uat_write_range(&env.pt, 0, pfn_pa(pfn_dyn_l3), reprot_packed,
					  GL2_PT_PAGE_SIZE, 0ULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_uat_write_range(&env.pt, 0, pfn_pa(pfn_dyn_l3), reprot_packed,
					  0xFFF00000000000DCULL,
					  (1ULL << 10) | (0ULL << 6) | (0xBULL << 52)) ==
	       GL2_PT_OK);
	assert((((uint64_t *)pfn_va(&env, pfn_dyn_l3))[0] & GL2_PTE_OA_MASK) == pfn_pa(pfn_data_base));
	assert((((uint64_t *)pfn_va(&env, pfn_dyn_l3))[0] >> 52) == 0xBULL);

	/* High-bit [51:oas] / TTBR [47:oas] attack regressions (Blocker #2) */
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l3), 400,
					  pfn_pa(pfn_data_base) | (1ULL << 42) | leaf_attr,
					  0ULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l3), 400,
					  pfn_pa(pfn_data_base) | (1ULL << 51) | leaf_attr,
					  0ULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_uat_write_range(&env.pt, 0, pfn_pa(pfn_dyn_l3),
					  400ULL | (1ULL << 16) | ((uint64_t)GL2_PT_UAT_RANGE_SET << 32),
					  pfn_pa(pfn_data_base) | (1ULL << 45) | leaf_attr,
					  0ULL) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_dma_uat_set_ttb(&env.pt, 0, pfn_pa(pfn_ttbat), 3,
				      pfn_pa(pfn_dyn_l1) | (1ULL << 44) | 1ULL, 0ULL, 0) ==
	       GL2_PT_ERR_INVAL);

	/* Strict MMIO allowlist (Blocker #3): unclaimed/unmediated DART, NVMe, and unlisted MMIO refused */
	test_inv_add(&env.pt, dart_mmio, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART, 0, false);
	test_inv_add(&env.pt, unmed_dart_mmio, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART, 0, true);
	test_inv_add(&env.pt, 0x500500000ULL, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_NVMMU, 0, false);
	/* Unsealed allowlist refusal codes & bridged-range coalescing */
	{
		uint32_t sa = env.pt.active, ss = env.pt.dma.inventory_sealed;

		env.pt.active = 0U;
		env.pt.dma.inventory_sealed = 0U;
		assert(gl2_pt_dma_uat_mmio_add(&env.pt, env.pt.boot.ram_base,
					       GL2_PT_PAGE_SIZE) == -3);
		assert(gl2_pt_dma_uat_mmio_add(&env.pt, unmed_dart_mmio,
					       GL2_PT_PAGE_SIZE) == -4);
		assert(gl2_pt_dma_uat_mmio_add(&env.pt, 0x2300d01000ULL,
					       GL2_PT_PAGE_SIZE) == -5);
		assert(gl2_pt_dma_uat_mmio_add(&env.pt, 0x2300d00000ULL,
					       0x1000ULL) == -5);
		uint32_t base_cnt = env.pt.dma.uat.mmio_count;

		assert(gl2_pt_dma_uat_mmio_add(&env.pt, 0x2300d00000ULL, 0x4000ULL) == 0);
		assert(gl2_pt_dma_uat_mmio_add(&env.pt, 0x2300d08000ULL, 0x4000ULL) == 0);
		assert(env.pt.dma.uat.mmio_count == base_cnt + 2U);
		/* Bridging middle page collapses all three into one */
		assert(gl2_pt_dma_uat_mmio_add(&env.pt, 0x2300d04000ULL, 0x4000ULL) == 0);
		assert(env.pt.dma.uat.mmio_count == base_cnt + 1U);
		env.pt.dma.inventory_sealed = ss;
		env.pt.active = sa;
	}
	assert(gl2_pt_dma_uat_mmio_add(&env.pt, unmed_dart_mmio, GL2_PT_PAGE_SIZE) == -1);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l3), 400,
					  gpu_mmio | leaf_attr, 0ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l3), 400,
					  dart_mmio | leaf_attr,
					  GL2_PT_UAT_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l3), 400,
					  unmed_dart_mmio | leaf_attr,
					  GL2_PT_UAT_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l3), 400,
					  0x500500000ULL | leaf_attr,
					  GL2_PT_UAT_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l3), 400,
					  0x28b000000ULL | leaf_attr,
					  GL2_PT_UAT_PTE_F_MMIO) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l3), 400,
					  gpu_mmio | leaf_attr,
					  GL2_PT_UAT_PTE_F_MMIO) == GL2_PT_OK);
	assert(gl2_pt_scan_pt_for_mmio_alias(&env.pt, 0, gpu_mmio, GL2_PT_PAGE_SIZE));
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l3), 400, 0ULL, 0ULL) ==
	       GL2_PT_OK);
	assert(!gl2_pt_scan_pt_for_mmio_alias(&env.pt, 0, gpu_mmio, GL2_PT_PAGE_SIZE));
	{
		uint64_t tail_pfn = env.pt.boot.frame_count - 1ULL;
		uint64_t saved_fr = env.frames[tail_pfn];

		env.frames[tail_pfn] = gl2_fr_make(GL2_PT_FRAME_USER_64K_PT, 3U, 0U,
						   false, 1ULL, 0U, 2U) | GL2_FR_64K_TAIL;
		assert(!gl2_pt_scan_pt_for_mmio_alias(&env.pt, 0, gpu_mmio, GL2_PT_PAGE_SIZE));
		assert(env.pt.cpus[0].held_lock_count == 0U);
		env.frames[tail_pfn] = saved_fr;
	}

	/* Mid-range rollback hitting typed pfn_mon_target at offset 2 leaves 408..409 unpinned */
	uint64_t bad_set = 401ULL | (4ULL << 16) | ((uint64_t)GL2_PT_UAT_RANGE_SET << 32);

	assert(gl2_pt_dma_uat_write_range(&env.pt, 0, pfn_pa(pfn_dyn_l3), bad_set,
					  pfn_pa(pfn_mon_target - 2) | leaf_attr,
					  GL2_PT_PAGE_SIZE) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_ref_cnt(env.frames[pfn_mon_target - 2]) == 0ULL);
	assert(gl2_fr_ref_cnt(env.frames[pfn_mon_target - 1]) == 0ULL);

	/* Clear all 300 leaves (exercises >256 quarantine auto-drain) + explicit TLBI_ALL */
	uint64_t clr_packed = 0ULL | (300ULL << 16) | ((uint64_t)GL2_PT_UAT_RANGE_CLEAR << 32);

	assert(gl2_pt_dma_uat_write_range(&env.pt, 0, pfn_pa(pfn_dyn_l3), clr_packed, 0, 0) ==
	       GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_dyn_l3]) == 0U);
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_ALL, 0, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base]) == 0ULL);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data_base + 299]) == 0ULL);

	/* 7. Tear down TTBAT + branch links and verify auto-drain untype back to ORDINARY */
	assert(gl2_pt_dma_uat_set_ttb(&env.pt, 0, pfn_pa(pfn_ttbat), 0, 0, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_uat_set_ttb(&env.pt, 0, pfn_pa(pfn_ttbat), 1, 0, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l2), 0, 0ULL, 1ULL) ==
	       GL2_PT_OK);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_dyn_l1), 0, 0ULL, 2ULL) ==
	       GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dyn_l3), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dyn_l2), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_dyn_l1), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) == GL2_PT_OK);

	env_destroy(&env);

	/* REGS mode omits GL2_PT_FEAT_DMA_GPU_UAT and refuses UAT ops */
	env_init_regs(&env);
	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1 | GL2_PT_FEAT_LOCKED_EL0, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_DMA_GPU_UAT) == 0ULL);
	assert(gl2_pt_dma_uat_register(&env.pt, 0, pfn_pa(pfn_ttbat), GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_TTBAT, 0) == GL2_PT_ERR_OPNOTSUPP);
	env_destroy(&env);
}

static void test_dma_nvmmu_and_uat_review_attacks(void)
{
	struct test_env env;
	uint64_t stat = 0;

	/* 1. NVMe short-transfer PRP, single-PRP offset, shared TCB, and monitor-record unpin */
	env_init(&env);
	const uint64_t nvmmu_pa = 0x510028000ULL;
	const uint64_t status_pa = 0x510000000ULL;
	const uint64_t pfn_asq = 450, pfn_iosq = 451, pfn_shadow = 452, pfn_req = 453;
	const uint64_t pfn_data = 460, pfn_victim = 461;

	test_inv_add(&env.pt, nvmmu_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_NVMMU, 0, false);
	test_nvmmu_status_add(&env.pt, nvmmu_pa, status_pa);
	assert(gl2_pt_dma_nvmmu_register_mmio(&env.pt, 0, nvmmu_pa, GL2_PT_PAGE_SIZE,
					      0, status_pa) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_asq), GL2_PT_FRAME_NVMMU_TCB, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_iosq), GL2_PT_FRAME_NVMMU_TCB, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_shadow), GL2_PT_FRAME_NVMMU_TCB, 1, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_ASQ | (64ULL << 8),
					     pfn_pa(pfn_asq), 0) == GL2_PT_OK);
	/* Shared descriptor table refused (same controller IOSQ) */
	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_IOSQ | (64ULL << 8),
					     pfn_pa(pfn_asq), 0) == GL2_PT_ERR_BUSY);
	assert(gl2_pt_dma_nvmmu_config_queue(&env.pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_IOSQ | (64ULL << 8),
					     pfn_pa(pfn_iosq), 0) == GL2_PT_OK);

	struct gl2_pt_nvmmu_tcb_req *req = (struct gl2_pt_nvmmu_tcb_req *)pfn_va(&env, pfn_req);

	memset(req, 0, sizeof(*req));
	req->command_id = 1;
	req->dma_flags = 1;
	/* Single-PRP with non-zero in-page offset + 4 KiB spills page -> refused */
	req->prp1 = pfn_pa(pfn_data) + 0x100ULL;
	req->length = 0;
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (1ULL << 8) | (1ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_ERR_INVAL);
	/* 2-PRP with 1-page transfer -> refused */
	req->prp1 = pfn_pa(pfn_data);
	req->prp2 = pfn_pa(pfn_victim);
	req->length = 0;
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (1ULL << 8) | (2ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_ERR_INVAL);
	/* 3-PRP with 2-page short transfer (would let drive overwrite shadow PRP) -> refused */
	req->prp1 = pfn_pa(pfn_data);
	req->prp2 = pfn_pa(pfn_victim);
	req->length = 1; /* 8 KiB <= (3 - 1) * 4 KiB */
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (1ULL << 8) | (3ULL << 16),
					pfn_pa(pfn_req), pfn_pa(pfn_shadow)) == GL2_PT_ERR_INVAL);

	/* Unpin uses monitor record, not tampered TCB words */
	req->prp1 = pfn_pa(pfn_data);
	req->prp2 = 0ULL;
	req->length = 0;
	env.frames[pfn_victim] = gl2_fr_with_ref_cnt(env.frames[pfn_victim], 1ULL);
	assert(gl2_pt_dma_nvmmu_set_tcb(&env.pt, 0, nvmmu_pa,
					GL2_PT_NVMMU_Q_IOSQ | (1ULL << 8) | (1ULL << 16),
					pfn_pa(pfn_req), 0ULL) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data]) == 1ULL);
	uint64_t *tcb1 = (uint64_t *)((uint8_t *)pfn_va(&env, pfn_iosq) + 128U);

	tcb1[3] = pfn_pa(pfn_victim); /* Simulate tampered TCB */
	assert(gl2_pt_dma_nvmmu_inval_tcb(&env.pt, 0, nvmmu_pa,
					  GL2_PT_NVMMU_Q_IOSQ | (1ULL << 8), &stat) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data]) == 0ULL);
	assert(gl2_fr_ref_cnt(env.frames[pfn_victim]) == 1ULL);
	env.frames[pfn_victim] = gl2_fr_with_ref_cnt(env.frames[pfn_victim], 0ULL);
	env_destroy(&env);

	/* 2. Bounded scan attack: 2048x fan-out kernel L2 -> 2048x kernel L3 completes fast */
	env_init(&env);
	const uint64_t pfn_fw = 500, pfn_kl2 = 504, pfn_kl3 = 505, pfn_unref = 506;

	env.pt.dma.inventory_sealed = 1U;
	test_uat_inv_add(&env.pt, pfn_pa(pfn_fw), GL2_PT_PAGE_SIZE, GL2_PT_UAT_ROLE_FW_ROOT);
	assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2), GL2_PT_FRAME_GPU_UAT_PT, 1, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3), GL2_PT_FRAME_GPU_UAT_PT, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_unref), GL2_PT_FRAME_GPU_UAT_PT, 1, 0) == GL2_PT_OK);
	uint64_t *kl2w = (uint64_t *)pfn_va(&env, pfn_kl2);
	uint64_t *fww = (uint64_t *)pfn_va(&env, pfn_fw);

	for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++)
		kl2w[i] = pfn_pa(pfn_kl3) | 3ULL;
	/* Unreferenced kernel L2 injected directly into FW_ROOT must be rejected */
	fww[0] = pfn_pa(pfn_unref) | 3ULL;
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
	       GL2_PT_ERR_ACCES);
	/* Referenced kernel L2 the monitor did not link must be rejected with CHILD_UNOWNED */
	fww[0] = pfn_pa(pfn_kl2) | 3ULL;
	env.frames[pfn_kl2] = gl2_fr_with_ref_cnt(env.frames[pfn_kl2], 1ULL);
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
	       GL2_PT_ERR_ACCES);
	assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_CHILD_UNOWNED);
	/* Referenced kernel L2 linked 2048x via monitor WRITE_ENTRY is NOT descended into */
	fww[0] = 0ULL;
	env.frames[pfn_kl2] = gl2_fr_with_ref_cnt(env.frames[pfn_kl2], 0ULL);
	for (uint32_t i = 0; i < GL2_PT_UAT_MAX_OWNED_SLOTS; i++) {
		bool queued = true;
		/* Descending index order exercises sorted insertion at the front */
		uint32_t idx = GL2_PT_UAT_MAX_OWNED_SLOTS - 1U - i;

		assert(gl2_pt_dma_uat_write_entry_ex(&env.pt, 0, pfn_pa(pfn_fw), idx,
						     pfn_pa(pfn_kl2) | 3ULL, 2ULL,
						     &queued) == GL2_PT_OK);
		assert(!queued);
	}
	assert(env.pt.dma.uat.mon_slot_count == GL2_PT_UAT_MAX_OWNED_SLOTS);
	assert(gl2_fr_ref_cnt(env.frames[pfn_kl2]) == GL2_PT_UAT_MAX_OWNED_SLOTS);
	/* One more owned entry than the record table holds is refused and changes nothing */
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_fw), GL2_PT_UAT_MAX_OWNED_SLOTS,
					  pfn_pa(pfn_kl2) | 3ULL, 2ULL) == GL2_PT_ERR_OVERFLOW);
	assert(fww[GL2_PT_UAT_MAX_OWNED_SLOTS] == 0ULL);
	assert(gl2_fr_ref_cnt(env.frames[pfn_kl2]) == GL2_PT_UAT_MAX_OWNED_SLOTS);
	/* Rewriting an entry the monitor already owns still works when full */
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_fw), 3,
					  pfn_pa(pfn_kl2) | 3ULL, 2ULL) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_kl2]) == GL2_PT_UAT_MAX_OWNED_SLOTS);
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) == GL2_PT_OK);
	for (uint32_t i = 0; i < GL2_PT_UAT_MAX_OWNED_SLOTS; i++) {
		bool queued = false;

		assert(gl2_pt_dma_uat_write_entry_ex(&env.pt, 0, pfn_pa(pfn_fw), i,
						     0ULL, 2ULL, &queued) == GL2_PT_OK);
		assert(queued);
	}
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_ALL, 0, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_kl2]) == 0ULL);
	assert(env.pt.dma.uat.mon_slot_count == 0U);
	env_destroy(&env);

	/* 2. Reserved-table soundness attacks + scan diagnostics */
	env_init(&env);
	const uint64_t pfn_root = 520; /* 20 pages: 0=pri, 1=l2, 2=l3, 3=flip, 16=sec */
	const uint64_t pfn_fwmem = 560, pfn_ord = 561, pfn_mon = 562;
	const uint64_t pfn_kl1 = 563, pfn_kl3b = 564, pfn_kl2b = 565;
	const uint64_t leaf_attr = (1ULL << 10) | 3ULL;

	env.pt.dma.inventory_sealed = 1U;
	test_uat_inv_add_ex(&env.pt, pfn_pa(pfn_root), 20ULL * GL2_PT_PAGE_SIZE,
			    GL2_PT_UAT_ROLE_FW_ROOT, 16U);
	test_uat_fw_mem_add(&env.pt, pfn_pa(pfn_fwmem), GL2_PT_PAGE_SIZE);
	env.frames[pfn_mon] = gl2_fr_make(GL2_PT_FRAME_MONITOR, 0, 0, false, 0, 0, 0);
	((uint64_t *)pfn_va(&env, pfn_root))[0] = pfn_pa(pfn_root + 1) | 3ULL;
	((uint64_t *)pfn_va(&env, pfn_root + 1))[0] = pfn_pa(pfn_root + 2) | 3ULL;
	((uint64_t *)pfn_va(&env, pfn_root + 2))[0] = pfn_pa(pfn_fwmem) | leaf_attr;
	assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_fwmem]) == 0ULL);

	/* 2a. Retype of GPU firmware memory frame refused for PT, KERNEL_EXEC, DART_PT, NVMMU_TCB, UAT_PT */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_fwmem), GL2_PT_FRAME_PT, 3, 0) != GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_fwmem), GL2_PT_FRAME_USER_4K_PT, 0, 0) != GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_fwmem), GL2_PT_FRAME_DART_PT, 0, 0) != GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_fwmem), GL2_PT_FRAME_NVMMU_TCB, 0, 0) != GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_fwmem), GL2_PT_FRAME_GPU_UAT_PT, 0, 0) != GL2_PT_OK);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_fwmem), 1, 0, NULL, NULL, NULL) != GL2_PT_OK);
	assert(gl2_pt_dma_is_gpu_fw_mem(&env.pt, pfn_pa(pfn_fwmem), GL2_PT_PAGE_SIZE));
	assert(!gl2_pt_dma_is_gpu_fw_mem(&env.pt, pfn_pa(pfn_ord), GL2_PT_PAGE_SIZE));
	/* ADOPT-time table claim / monitor freeze of GPU firmware memory is refused */
	{
		struct test_env fenv;

		env_init(&fenv);
		fenv.pt.active = 0U;
		fenv.pt.dma.inventory_sealed = 0U;
		test_uat_fw_mem_add(&fenv.pt, pfn_pa(pfn_fwmem), GL2_PT_PAGE_SIZE);
		fenv.pt.dma.inventory_sealed = 1U;
		/* Root table inside GPU firmware memory refused during ADOPT */
		assert(gl2_pt_activate_and_adopt(&fenv.pt, 0, pfn_pa(pfn_fwmem), 0ULL,
						 0xffff800000000000ULL) != GL2_PT_OK);
		assert(gl2_fr_type(fenv.frames[pfn_fwmem]) == GL2_PT_FRAME_ORDINARY);
		assert(!gl2_fr_is_frozen(fenv.frames[pfn_fwmem]));
		env_destroy(&fenv);
	}

	/* 2b. Reference-steal 5-step attack: firmware writes leaf to already-walked L3 page */
	((uint64_t *)pfn_va(&env, pfn_root + 2))[1] = pfn_pa(pfn_ord) | leaf_attr;
	/* Firmware leaf to ordinary kernel RAM fails scan with LEAF_NOT_FW_MEM */
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
	       GL2_PT_ERR_ACCES);
	assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_LEAF_NOT_FW_MEM);
	assert(env.pt.dma.uat.scan_fail.target_pa == pfn_pa(pfn_ord));
	assert(env.pt.dma.uat.scan_fail.level == 0U && env.pt.dma.uat.scan_fail.entry_idx == 1U);
	assert(env.pt.dma.uat.scan_fail.page_idx == 2U);
	assert(env.pt.dma.uat.scan_fail.region_role == GL2_PT_UAT_ROLE_FW_ROOT);
	/* Even if firmware wrote a leaf to fwmem (passes scan), refcount stays 0 */
	((uint64_t *)pfn_va(&env, pfn_root + 2))[1] = pfn_pa(pfn_fwmem) | leaf_attr;
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_fwmem]) == 0ULL);
	/* Kernel takes legitimate ref on pfn_ord (count 1) */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl1), GL2_PT_FRAME_GPU_UAT_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2b), GL2_PT_FRAME_GPU_UAT_PT, 1, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl3b), GL2_PT_FRAME_GPU_UAT_PT, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_kl3b), 0,
					  pfn_pa(pfn_ord) | leaf_attr, 0ULL) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 1ULL);
	/* Step 4: clearing reserved L3 entry via WRITE_ENTRY(level 0) or WRITE_RANGE is refused */
	((uint64_t *)pfn_va(&env, pfn_root + 2))[1] = pfn_pa(pfn_ord) | leaf_attr;
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_root + 2), 1, 0ULL, 0ULL) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_uat_write_range(&env.pt, 0, pfn_pa(pfn_root + 2),
					  1ULL | (1ULL << 16) | ((uint64_t)GL2_PT_UAT_RANGE_CLEAR << 32),
					  0ULL, 0ULL) == GL2_PT_ERR_ACCES);
	/* Step 5: pfn_ord still has ref_cnt 1 after TLBI, so RETYPE(PT) is refused */
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_ALL, 0, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 1ULL);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_ERR_BUSY);
	((uint64_t *)pfn_va(&env, pfn_root + 2))[1] = 0ULL;

	/* 2c. Clearing a firmware-written L1 entry (not monitor-owned) does NOT steal child refcount */
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 0,
					  pfn_pa(pfn_kl2b) | 3ULL, 2ULL) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_kl2b]) == 1ULL);
	((uint64_t *)pfn_va(&env, pfn_root))[5] = pfn_pa(pfn_kl2b) | 3ULL;
	{
		bool queued = true;

		assert(gl2_pt_dma_uat_write_entry_ex(&env.pt, 0, pfn_pa(pfn_root), 5,
						     0ULL, 2ULL, &queued) == GL2_PT_OK);
		assert(!queued);
	}
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_ALL, 0, 0) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_kl2b]) == 1ULL);

	/*
	 * 2c-i. Release redirection: the kernel owns root[7] -> K2a, GPU firmware
	 * rewrites the word to K2b (linked from K1[0]). The rescan must refuse it
	 * and clearing the entry must release K2a, never K2b.
	 */
	{
		const uint64_t pfn_k2a = 566;
		uint64_t *rootw = (uint64_t *)pfn_va(&env, pfn_root);
		bool queued = false;

		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_k2a), GL2_PT_FRAME_GPU_UAT_PT, 1, 0) ==
		       GL2_PT_OK);
		assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_root), 7,
						  pfn_pa(pfn_k2a) | 3ULL, 2ULL) == GL2_PT_OK);
		assert(gl2_fr_ref_cnt(env.frames[pfn_k2a]) == 1ULL);
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_OK);
		rootw[7] = pfn_pa(pfn_kl2b) | 3ULL;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_CHILD_UNOWNED);
		assert(env.pt.dma.uat.scan_fail.target_pa == pfn_pa(pfn_kl2b));
		assert(gl2_pt_dma_uat_write_entry_ex(&env.pt, 0, pfn_pa(pfn_root), 7,
						     0ULL, 2ULL, &queued) == GL2_PT_OK);
		assert(queued);
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_ALL, 0, 0) == GL2_PT_OK);
		assert(gl2_fr_ref_cnt(env.frames[pfn_k2a]) == 0ULL);
		assert(gl2_fr_ref_cnt(env.frames[pfn_kl2b]) == 1ULL);
		/* K2b is still linked from K1[0], so it cannot be untyped */
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kl2b), GL2_PT_FRAME_ORDINARY, 0, 0) ==
		       GL2_PT_ERR_BUSY);

		/*
		 * 2c-ii. Same-address reinstall after a firmware rewrite: the new
		 * child gets its own reference and the recorded one is released.
		 */
		assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_root), 7,
						  pfn_pa(pfn_k2a) | 3ULL, 2ULL) == GL2_PT_OK);
		rootw[7] = pfn_pa(pfn_kl2b) | 3ULL;
		queued = false;
		assert(gl2_pt_dma_uat_write_entry_ex(&env.pt, 0, pfn_pa(pfn_root), 7,
						     pfn_pa(pfn_kl2b) | 3ULL, 2ULL, &queued) ==
		       GL2_PT_OK);
		assert(queued);
		assert(gl2_fr_ref_cnt(env.frames[pfn_kl2b]) == 2ULL);
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_ALL, 0, 0) == GL2_PT_OK);
		assert(gl2_fr_ref_cnt(env.frames[pfn_k2a]) == 0ULL);
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_OK);
		/* A firmware-zeroed word does not lose the recorded reference */
		rootw[7] = 0ULL;
		queued = false;
		assert(gl2_pt_dma_uat_write_entry_ex(&env.pt, 0, pfn_pa(pfn_root), 7,
						     0ULL, 2ULL, &queued) == GL2_PT_OK);
		assert(queued);
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_ALL, 0, 0) == GL2_PT_OK);
		assert(gl2_fr_ref_cnt(env.frames[pfn_kl2b]) == 1ULL);

		/*
		 * 2c-iii. The kernel may replace a firmware-written root entry (a
		 * documented residual). The firmware's child is not released and
		 * the entry becomes monitor-owned.
		 */
		rootw[8] = pfn_pa(pfn_kl2b) | 3ULL;
		queued = true;
		assert(gl2_pt_dma_uat_write_entry_ex(&env.pt, 0, pfn_pa(pfn_root), 8,
						     pfn_pa(pfn_k2a) | 3ULL, 2ULL, &queued) ==
		       GL2_PT_OK);
		assert(!queued);
		assert(gl2_fr_ref_cnt(env.frames[pfn_kl2b]) == 1ULL);
		assert(gl2_fr_ref_cnt(env.frames[pfn_k2a]) == 1ULL);
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_OK);
		assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_root), 8, 0ULL, 2ULL) ==
		       GL2_PT_OK);
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_ALL, 0, 0) == GL2_PT_OK);
		assert(gl2_fr_ref_cnt(env.frames[pfn_k2a]) == 0ULL);
		assert(env.pt.dma.uat.mon_slot_count == 0U);
	}

	/* 2c-iv. GPU firmware memory is refused as a Stage-2 or 64K user table */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_fwmem), GL2_PT_FRAME_S2_PT, 3, 0) != GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_fwmem & ~3ULL), GL2_PT_FRAME_USER_64K_PT, 0, 0) !=
	       GL2_PT_OK);
	assert(gl2_fr_type(env.frames[pfn_fwmem]) == GL2_PT_FRAME_ORDINARY);

	/* 2c-v. Firmware memory registration refusal codes */
	{
		struct test_env menv;

		env_init(&menv);
		menv.pt.active = 0U;
		menv.pt.dma.inventory_sealed = 0U;
		assert(gl2_pt_dma_uat_fw_mem_add(&menv.pt, pfn_pa(pfn_fwmem) + 0x1000ULL,
						 GL2_PT_PAGE_SIZE) == -5);
		assert(gl2_pt_dma_uat_fw_mem_add(&menv.pt, pfn_pa(pfn_fwmem), 0x1000ULL) == -5);
		assert(gl2_pt_dma_uat_fw_mem_add(&menv.pt,
						 menv.pt.boot.ram_base + menv.pt.boot.ram_size,
						 GL2_PT_PAGE_SIZE) == -3);
		assert(gl2_pt_dma_uat_fw_mem_add(&menv.pt, menv.pt.boot.frame_table_pa,
						 GL2_PT_PAGE_SIZE) == -3);
		assert(menv.pt.dma.uat.fw_mem_count == 0U);
		for (uint32_t k = 0; k < GL2_PT_MAX_DMA_UAT_FW_MEM; k++)
			assert(gl2_pt_dma_uat_fw_mem_add(&menv.pt, pfn_pa(600 + 2ULL * k),
							 GL2_PT_PAGE_SIZE) == 0);
		assert(gl2_pt_dma_uat_fw_mem_add(&menv.pt, pfn_pa(700), GL2_PT_PAGE_SIZE) == -2);
		/* Sealed or active state refuses any addition */
		menv.pt.dma.inventory_sealed = 1U;
		assert(gl2_pt_dma_uat_fw_mem_add(&menv.pt, pfn_pa(702), GL2_PT_PAGE_SIZE) == -1);
		env_destroy(&menv);

		/* Firmware memory that contains monitor memory fails GPU ADOPT closed */
		env_init(&menv);
		menv.pt.dma.inventory_sealed = 1U;
		test_uat_inv_add(&menv.pt, pfn_pa(500), GL2_PT_PAGE_SIZE, GL2_PT_UAT_ROLE_FW_ROOT);
		test_uat_fw_mem_add(&menv.pt, pfn_pa(pfn_fwmem), 3ULL * GL2_PT_PAGE_SIZE);
		menv.frames[pfn_mon] = gl2_fr_make(GL2_PT_FRAME_MONITOR, 0, 0, false, 0, 0, 0);
		assert(gl2_pt_dma_adopt_finalize(&menv.pt) == GL2_PT_ERR_ACCES);
		assert(gl2_fr_type(menv.frames[500]) == GL2_PT_FRAME_ORDINARY);
		assert(menv.pt.dma.uat.adopted == 0U);
		env_destroy(&menv);
	}

	/*
	 * 2c-vi. A page unmapped from a GPU leaf stays busy until the GPU TLB
	 * invalidation, and the refusal says why.
	 */
	{
		bool queued = false;
		uint64_t cause;

		assert(gl2_pt_dma_uat_write_entry_ex(&env.pt, 0, pfn_pa(pfn_kl3b), 0,
						     0ULL, 0ULL, &queued) == GL2_PT_OK);
		assert(queued);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) ==
		       GL2_PT_ERR_BUSY);
		cause = gl2_pt_dma_busy_cause(&env.pt, pfn_pa(pfn_ord));
		assert((cause & 0xFFFFULL) == 1ULL);
		assert(((cause >> 16) & 0xFFULL) == GL2_PT_FRAME_ORDINARY);
		assert((cause & GL2_PT_BUSY_CAUSE_GPU_QUEUED) != 0ULL);
		assert((cause & (GL2_PT_BUSY_CAUSE_SART | GL2_PT_BUSY_CAUSE_GPU_FW_MEM |
				 GL2_PT_BUSY_CAUSE_DART_QUEUED)) == 0ULL);
		assert(((cause >> 32) & 0xFFFFULL) == 1ULL);
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_ALL, 0, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_busy_cause(&env.pt, pfn_pa(pfn_ord)) == 0ULL);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_ORDINARY, 0, 0) ==
		       GL2_PT_OK);
	}

	/* 2d. Linking a reserved page from a non-reserved parent is refused */
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_kl1), 1,
					  pfn_pa(pfn_root + 1) | 3ULL, 2ULL) == GL2_PT_ERR_ACCES);

	/* 2e. Level-latch conflict: page linked as L2 cannot be re-latched as L3 */
	assert(gl2_pt_dma_uat_write_entry(&env.pt, 0, pfn_pa(pfn_root), 6,
					  pfn_pa(pfn_root + 1) | 3ULL, 2ULL) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_root + 1]) == 1ULL);
	((uint64_t *)pfn_va(&env, pfn_root + 1))[1] = pfn_pa(pfn_root + 3) | 3ULL;
	((uint64_t *)pfn_va(&env, pfn_root + 1))[1] = 0ULL;
	((uint64_t *)pfn_va(&env, pfn_root))[1] = pfn_pa(pfn_root + 3) | 3ULL;
	((uint64_t *)pfn_va(&env, pfn_root + 3))[0] = pfn_pa(pfn_root + 1) | 3ULL;
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
	       GL2_PT_ERR_ACCES);
	assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_ROLE_CONFLICT ||
	       env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_CHILD_LEVEL);
	/* Even without seen_l2 (remove root[0]), ref_cnt == 1 blocks 1->0 latch */
	((uint64_t *)pfn_va(&env, pfn_root))[0] = 0ULL;
	((uint64_t *)pfn_va(&env, pfn_root))[6] = 0ULL; /* raw clear by FW; the monitor record stays */
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
	       GL2_PT_ERR_ACCES);
	assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_CHILD_LEVEL);
	((uint64_t *)pfn_va(&env, pfn_root))[1] = 0ULL;
	((uint64_t *)pfn_va(&env, pfn_root + 3))[0] = 0ULL;
	((uint64_t *)pfn_va(&env, pfn_root))[0] = pfn_pa(pfn_root + 1) | 3ULL;

	/* 2f. Scan diagnostic sync to RO_VIEW diag struct */
	((uint64_t *)pfn_va(&env, pfn_root + 16))[7] = 0x1ULL; /* block desc in secondary root */
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
	       GL2_PT_ERR_ACCES);
	struct gl2_pt_diag_view udiag;

	memset(&udiag, 0, sizeof(udiag));
	udiag.magic = GL2_PT_DIAG_MAGIC;
	gl2_pt_diag_sync_uat_scan(&env.pt, &udiag);
	assert(udiag.uat_scan_fail.seq == env.pt.dma.uat.scan_fail.seq && udiag.uat_scan_fail.seq > 0);
	assert(udiag.uat_scan_fail.reason == GL2_PT_UAT_SCAN_ERR_BAD_DESC);
	assert(udiag.uat_scan_fail.pte == 0x1ULL);
	assert(udiag.uat_scan_fail.page_idx == 16U && udiag.uat_scan_fail.entry_idx == 7U);
	assert((udiag.uat_scan_fail.flags & GL2_PT_UAT_SCAN_F_SEC_ROOT) != 0U);
	/* 2g. Secondary root out-of-bounds diagnostic */
	((uint64_t *)pfn_va(&env, pfn_root + 16))[7] = 0ULL;
	env.pt.dma.uat.res_sec_root[0] = 25U;
	assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
	       GL2_PT_ERR_ACCES);
	assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_SEC_ROOT);
	env_destroy(&env);

	/* 2h. Firmware self-map admission & refusals, plus multi-failure diagnostic log */
	{
		env_init(&env);
		const uint64_t pfn_fw_r = 600; /* 8 pages: 0=root, 1=l2, 2=l3, 3=unlatched_l2 */
		const uint64_t pfn_rl2 = 610;  /* RES_TABLE */
		const uint64_t pfn_ttb = 611;  /* TTBAT */
		const uint64_t pfn_ku = 612;   /* kernel-made GPU_UAT_PT */
		const uint64_t pfn_dart = 613; /* DART_PT */
		const uint64_t pfn_cpt = 614;  /* CPU PT */
		const uint64_t pfn_frz = 615;  /* frozen ORDINARY */
		const uint64_t pfn_oth = 616;  /* reserved-flagged GPU_UAT_PT outside u->res_* */
		const uint64_t pfn_bad0 = 620; /* ordinary RAM outside fw_mem (10 pages) */
		const uint64_t self_attr = 0x00200000000004cbULL;

		env.pt.dma.inventory_sealed = 1U;
		test_uat_inv_add_ex(&env.pt, pfn_pa(pfn_fw_r), 8ULL * GL2_PT_PAGE_SIZE,
				    GL2_PT_UAT_ROLE_FW_ROOT, 0U);
		test_uat_inv_add_ex(&env.pt, pfn_pa(pfn_rl2), GL2_PT_PAGE_SIZE,
				    GL2_PT_UAT_ROLE_RES_TABLE, 0U);
		test_uat_inv_add_ex(&env.pt, pfn_pa(pfn_ttb), GL2_PT_PAGE_SIZE,
				    GL2_PT_UAT_ROLE_TTBAT, 0U);
		((uint64_t *)pfn_va(&env, pfn_fw_r))[0] = pfn_pa(pfn_fw_r + 1) | 3ULL;
		((uint64_t *)pfn_va(&env, pfn_fw_r + 1))[0] = pfn_pa(pfn_fw_r + 2) | 3ULL;
		assert(gl2_pt_dma_adopt_finalize(&env.pt) == GL2_PT_OK);

		/* Prepare non-ordinary targets */
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ku),
				     GL2_PT_FRAME_GPU_UAT_PT, 0, 0) == GL2_PT_OK);
		env.frames[pfn_dart] = gl2_fr_make(GL2_PT_FRAME_DART_PT, 0, 0, false, 0, 0, 0);
		assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_cpt),
				     GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
		env.frames[pfn_frz] = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 0, 0, 0) |
				      GL2_FR_FROZEN;
		env.frames[pfn_oth] = gl2_fr_make(GL2_PT_FRAME_GPU_UAT_PT, 0, 0, false, 0, 0, 1) |
				      GL2_FR_UAT_RESERVED;

		uint64_t *l3 = (uint64_t *)pfn_va(&env, pfn_fw_r + 2);

		/* Same-GPU reserved table self-maps (FW_ROOT, RES_TABLE, TTBAT) accepted, ref_cnt == 0 */
		l3[2032] = pfn_pa(pfn_fw_r) | self_attr;
		l3[2033] = pfn_pa(pfn_rl2) | self_attr;
		l3[2034] = pfn_pa(pfn_ttb) | self_attr;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_OK);
		assert(gl2_fr_ref_cnt(env.frames[pfn_fw_r]) == 0ULL);
		assert(gl2_fr_ref_cnt(env.frames[pfn_rl2]) == 0ULL);
		assert(gl2_fr_ref_cnt(env.frames[pfn_ttb]) == 0ULL);

		/*
		 * A self-map that grants GPU-side (shader) write is refused: AP 0
		 * with UXN, and AP 2 with UXN != PXN.
		 */
		l3[2035] = pfn_pa(pfn_fw_r + 2) | 0x00e000000000040bULL;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD);
		assert(env.pt.dma.uat.scan_fail.entry_idx == 2035U);
		l3[2035] = pfn_pa(pfn_ttb) | 0x00c000000000048bULL;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD);
		/* AP 0 without UXN (GPU read-only) and AP 1 are accepted */
		l3[2035] = pfn_pa(pfn_fw_r + 2) | 0x00a000000000040bULL;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_OK);
		l3[2035] = pfn_pa(pfn_fw_r + 2) | 0x00e000000000044bULL;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_OK);
		l3[2035] = 0ULL;

		/* Kernel-made GPU table refused */
		l3[0] = pfn_pa(pfn_ku) | self_attr;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD);
		/* IOMMU (DART) table refused */
		l3[0] = pfn_pa(pfn_dart) | self_attr;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD);
		/* CPU page table refused */
		l3[0] = pfn_pa(pfn_cpt) | self_attr;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD);
		/* Reserved-flagged GPU table outside this GPU's sealed inventory refused */
		l3[0] = pfn_pa(pfn_oth) | self_attr;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD);
		/* Frozen ordinary frame refused */
		l3[0] = pfn_pa(pfn_frz) | leaf_attr;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_LEAF_FROZEN);
		/* Frozen reserved GPU table frame refused */
		env.frames[pfn_ttb] |= GL2_FR_FROZEN;
		l3[0] = 0ULL;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(env.pt.dma.uat.scan_fail.reason == GL2_PT_UAT_SCAN_ERR_LEAF_FROZEN);
		env.frames[pfn_ttb] &= ~GL2_FR_FROZEN;

		/* Multi-failure diagnostic: records up to 8 distinct failures + per-reason counts,
		 * continues past first failure, and does NOT latch levels on a failed scan. */
		((uint64_t *)pfn_va(&env, pfn_fw_r))[1] = pfn_pa(pfn_fw_r + 3) | 3ULL; /* candidate L2 */
		l3[0] = 0x1ULL; /* BAD_DESC (1) */
		l3[1] = 0x1ULL; /* duplicate BAD_DESC */
		l3[2] = pfn_pa(pfn_ku) | self_attr; /* LEAF_NOT_ORD (1) */
		l3[3] = pfn_pa(pfn_frz) | leaf_attr; /* LEAF_FROZEN (1) */
		for (uint32_t k = 0; k < 7U; k++)
			l3[10 + k] = pfn_pa(pfn_bad0 + k) | leaf_attr; /* 7 distinct LEAF_NOT_FW_MEM */
		l3[20] = pfn_pa(pfn_bad0) | leaf_attr; /* duplicate LEAF_NOT_FW_MEM */
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_ERR_ACCES);
		assert(gl2_fr_level(env.frames[pfn_fw_r + 3]) == 0U); /* no level latch on fail */
		assert(env.pt.dma.uat.scan_log.seq == env.pt.dma.uat.scan_fail.seq);
		assert(env.pt.dma.uat.scan_log.total_count == 12U);
		assert(env.pt.dma.uat.scan_log.recorded == GL2_PT_UAT_SCAN_LOG_MAX);
		assert(env.pt.dma.uat.scan_log.reason_counts[GL2_PT_UAT_SCAN_ERR_BAD_DESC] == 2U);
		assert(env.pt.dma.uat.scan_log.reason_counts[GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD] == 1U);
		assert(env.pt.dma.uat.scan_log.reason_counts[GL2_PT_UAT_SCAN_ERR_LEAF_FROZEN] == 1U);
		assert(env.pt.dma.uat.scan_log.reason_counts[GL2_PT_UAT_SCAN_ERR_LEAF_NOT_FW_MEM] == 8U);
		assert(env.pt.dma.uat.scan_log.entries[0].reason == GL2_PT_UAT_SCAN_ERR_BAD_DESC);
		assert(env.pt.dma.uat.scan_log.entries[1].reason == GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD);
		assert(env.pt.dma.uat.scan_log.entries[2].reason == GL2_PT_UAT_SCAN_ERR_LEAF_FROZEN);
		assert(env.pt.dma.uat.scan_log.entries[3].reason == GL2_PT_UAT_SCAN_ERR_LEAF_NOT_FW_MEM);

		struct gl2_pt_diag_view mdiag;

		memset(&mdiag, 0, sizeof(mdiag));
		mdiag.magic = GL2_PT_DIAG_MAGIC;
		gl2_pt_diag_sync_uat_scan(&env.pt, &mdiag);
		assert(mdiag.uat_scan_log.seq == env.pt.dma.uat.scan_fail.seq);
		assert(mdiag.uat_scan_log.total_count == 12U);
		assert(mdiag.uat_scan_log.recorded == GL2_PT_UAT_SCAN_LOG_MAX);
		assert(mdiag.uat_scan_log.reason_counts[GL2_PT_UAT_SCAN_ERR_LEAF_NOT_FW_MEM] == 8U);
		assert(mdiag.uat_scan_log.entries[7].target_pa == pfn_pa(pfn_bad0 + 4));

		/* Subsequent passing scan preserves last failure record and latches candidate L2 */
		uint64_t prev_seq = env.pt.dma.uat.scan_fail.seq;

		l3[0] = l3[1] = l3[2] = l3[3] = l3[20] = 0ULL;
		for (uint32_t k = 0; k < 7U; k++)
			l3[10 + k] = 0ULL;
		assert(gl2_pt_dma_uat_tlbi(&env.pt, 0, GL2_PT_UAT_TLBI_INVAL_RESERVED, 0, 0) ==
		       GL2_PT_OK);
		assert(env.pt.dma.uat.scan_fail.seq == prev_seq);
		assert(gl2_fr_level(env.frames[pfn_fw_r + 3]) == 1U);
		env_destroy(&env);
	}
}

struct abort_reg_ctx {
	struct test_env *env;
	jmp_buf jmp;
	uint64_t hcr;
	uint64_t vttbr;
	uint64_t vtcr;
	uint64_t pan;
	uint64_t vbar;
	uint64_t seen_hcr;
	uint64_t seen_vttbr;
	uint64_t seen_vtcr;
	uint64_t seen_pan;
	uint64_t hcr_writes;
	uint64_t vttbr_writes;
	uint64_t vtcr_writes;
	uint64_t pan_writes;
	uint64_t vbar_writes;
	uint64_t watch_pfn;
	uint32_t pin_at_last_vttbr_write;
	bool abort_on_at;
	bool abort_on_tlbi;
};

static uint64_t abort_read_hcr(void *opaque) { return ((struct abort_reg_ctx *)opaque)->hcr; }
static uint64_t abort_read_vttbr(void *opaque) { return ((struct abort_reg_ctx *)opaque)->vttbr; }
static uint64_t abort_read_vtcr(void *opaque) { return ((struct abort_reg_ctx *)opaque)->vtcr; }
static uint64_t abort_read_pan(void *opaque) { return ((struct abort_reg_ctx *)opaque)->pan; }

static void abort_write_hcr(uint64_t v, void *opaque)
{
	struct abort_reg_ctx *c = (struct abort_reg_ctx *)opaque;

	c->hcr = v;
	c->hcr_writes++;
}

static void abort_write_vttbr(uint64_t v, void *opaque)
{
	struct abort_reg_ctx *c = (struct abort_reg_ctx *)opaque;

	c->vttbr = v;
	c->vttbr_writes++;
	if (c->watch_pfn != 0ULL)
		c->pin_at_last_vttbr_write =
			gl2_fr_aux_cnt(c->env->frames[c->watch_pfn]);
}

static void abort_write_vtcr(uint64_t v, void *opaque)
{
	struct abort_reg_ctx *c = (struct abort_reg_ctx *)opaque;

	c->vtcr = v;
	c->vtcr_writes++;
}

static void abort_write_pan(uint64_t v, void *opaque)
{
	struct abort_reg_ctx *c = (struct abort_reg_ctx *)opaque;

	c->pan = v;
	c->pan_writes++;
}

static void abort_write_vbar(uint64_t v, void *opaque)
{
	struct abort_reg_ctx *c = (struct abort_reg_ctx *)opaque;

	c->vbar = v;
	c->vbar_writes++;
}

static uint64_t abort_at_exec(const struct gl2_pt_at_req *req, void *opaque)
{
	struct abort_reg_ctx *c = (struct abort_reg_ctx *)opaque;

	(void)req;
	c->seen_hcr = c->hcr;
	c->seen_vttbr = c->vttbr;
	c->seen_vtcr = c->vtcr;
	c->seen_pan = c->pan;
	if (c->abort_on_at)
		longjmp(c->jmp, 1);
	return 0x12340000ULL;
}

static void abort_s2_tlbi(uint64_t vttbr, uint64_t tlbi_op,
			  uint64_t arg0, uint64_t arg1, void *opaque)
{
	struct abort_reg_ctx *c = (struct abort_reg_ctx *)opaque;

	(void)vttbr;
	(void)tlbi_op;
	(void)arg0;
	(void)arg1;
	c->seen_hcr = c->hcr;
	c->seen_vttbr = c->vttbr;
	c->seen_vtcr = c->vtcr;
	if (c->abort_on_tlbi)
		longjmp(c->jmp, 2);
}

static void test_abort_cleanup_at_exec_and_s2_tlbi(void)
{
	static struct test_env env;
	static struct abort_reg_ctx ctx;

	env_init(&env);
	const uint64_t pfn_kroot = 50;
	const uint64_t pfn_s2_active = 60;
	const uint64_t pfn_s2_temp = 61;
	const uint64_t pfn_req = 62;
	uint64_t vtcr_active = mk_valid_vtcr(1, 20);
	uint64_t vtcr_temp = mk_valid_vtcr(1, 22);
	uint64_t vmid_active = (3ULL << 48);
	uint64_t vmid_temp = (9ULL << 48);
	uint64_t vttbr_active = vmid_active | pfn_pa(pfn_s2_active);
	uint64_t vttbr_temp = vmid_temp | pfn_pa(pfn_s2_temp);
	uint64_t guest_hcr = GL2_PT_HCR_GUEST_MUST_SET | (1ULL << 42); /* NV */
	uint64_t req_hcr = GL2_HCR_E2H | GL2_HCR_VM; /* TIDCP=0, TGE=0 */
	uint64_t guest_pan = (1ULL << 22);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_kroot), GL2_PT_FRAME_PT,
			     0, GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	env.pt.kernel_root_pa = pfn_pa(pfn_kroot);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_active), GL2_PT_FRAME_S2_PT,
			     1, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_s2_temp), GL2_PT_FRAME_S2_PT,
			     1, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);

	setup_test_vbars(&env, pfn_kroot, true);
	struct gl2_pt_arm_regs base = make_valid_host_regs(pfn_pa(pfn_kroot), false);

	assert(gl2_pt_arm_cpu(&env.pt, 0, 0, &base, host_arm_hw, &env) == GL2_PT_OK);

	struct gl2_pt_host_ops abort_ops = TEST_HOST_OPS;

	abort_ops.read_hcr = abort_read_hcr;
	abort_ops.read_vttbr = abort_read_vttbr;
	abort_ops.read_vtcr = abort_read_vtcr;
	abort_ops.read_pan = abort_read_pan;
	abort_ops.write_hcr = abort_write_hcr;
	abort_ops.write_vttbr = abort_write_vttbr;
	abort_ops.write_vtcr = abort_write_vtcr;
	abort_ops.write_pan = abort_write_pan;
	abort_ops.write_vbar = abort_write_vbar;
	abort_ops.at_exec = abort_at_exec;
	abort_ops.s2_tlbi = abort_s2_tlbi;

	memset(&ctx, 0, sizeof(ctx));
	ctx.env = &env;
	ctx.watch_pfn = pfn_s2_temp;
	ctx.hcr = base.hcr_el2;
	ctx.vbar = base.vbar_el1;
	ctx.pan = 0ULL;

	env.pt.host_ops = &abort_ops;
	env.pt.host_opaque = &ctx;

	/* Load active Stage-2 root on CPU 0 */
	assert(gl2_pt_set_stage2(&env.pt, 0, pfn_pa(pfn_s2_active),
				 vmid_active, vtcr_active) == GL2_PT_OK);
	assert(ctx.vttbr == vttbr_active && ctx.vtcr == vtcr_active);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_active]) == 1U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 0U);

	struct gl2_pt_at_req *at = (struct gl2_pt_at_req *)pfn_va(&env, pfn_req);

	memset(at, 0, sizeof(*at));
	at->s2_root_pa = pfn_pa(pfn_s2_temp);
	at->vttbr_meta = vmid_temp;
	at->vtcr_el2 = vtcr_temp;
	at->hcr_el2 = req_hcr;
	at->vaddr = 0x40000ULL;
	at->at_op = GL2_PT_AT_S1E1RP;
	at->flags = GL2_PT_AT_F_SWITCH_S2; /* guest_pan = 0 while saved pan = BIT(22) */

	/* 1. Mid-AT_EXEC(SWITCH_S2, S1E1RP) abort while in guest context */
	assert(gl2_pt_enter_guest_ctx(&env.pt, 0, 0, 0, 0, guest_hcr, 0) == GL2_PT_OK);
	env.pt.cpus[0].guest_vbar_active = 1U;
	ctx.vbar = TEST_GUEST_VBAR_VA;
	ctx.pan = guest_pan;
	ctx.abort_on_at = true;
	uint64_t par = 0;

	if (setjmp(ctx.jmp) == 0) {
		(void)gl2_pt_at_exec(&env.pt, 0, pfn_pa(pfn_req), 0, &par);
		assert(0 && "expected simulated abort in AT_EXEC");
	}
	assert(ctx.seen_hcr == req_hcr);
	assert(ctx.seen_vttbr == vttbr_temp);
	assert(ctx.seen_vtcr == vtcr_temp);
	assert(ctx.seen_pan == 0ULL);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 1U);
	assert(env.pt.cpus[0].temp_reg_restore_mask ==
	       (GL2_PT_RESTORE_VTCR | GL2_PT_RESTORE_VTTBR |
		GL2_PT_RESTORE_HCR | GL2_PT_RESTORE_PAN));
	assert(env.pt.cpus[0].temp_s2_root_pa == pfn_pa(pfn_s2_temp) &&
	       env.pt.cpus[0].temp_s2_root_pages == 1U);

	uint64_t vbar_w0 = ctx.vbar_writes;

	gl2_pt_abort_cleanup(&env.pt, 0);
	assert(ctx.pan == guest_pan);
	assert(ctx.hcr == guest_hcr);
	assert(ctx.vttbr == vttbr_active);
	assert(ctx.vtcr == vtcr_active);
	assert(ctx.pin_at_last_vttbr_write == 1U); /* VTTBR restored before temp pin dropped */
	assert(ctx.vbar == TEST_GUEST_VBAR_VA && ctx.vbar_writes == vbar_w0);
	assert(env.pt.cpus[0].in_guest_ctx == 1U && env.pt.cpus[0].guest_vbar_active == 1U);
	assert(env.pt.cpus[0].temp_reg_restore_mask == 0U);
	assert(env.pt.cpus[0].temp_s2_root_pa == 0ULL &&
	       env.pt.cpus[0].temp_s2_root_pages == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_active]) == 1U);

	/* Second abort cleanup call is idempotent (no double-unpin) */
	gl2_pt_abort_cleanup(&env.pt, 0);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_active]) == 1U);
	assert(ctx.hcr == guest_hcr && ctx.vttbr == vttbr_active && ctx.vtcr == vtcr_active);

	/* 2. Mid-STAGE2_TLBI(HAS_VTCR) abort while in guest context */
	uint64_t tlbi_vtcr_op = GL2_PT_S2_TLBI_VMALLS12 | GL2_PT_S2_TLBI_OP_HAS_VTCR |
				((vtcr_temp & 0xFFFFFFFFULL) << 32);

	ctx.abort_on_at = false;
	ctx.abort_on_tlbi = true;
	if (setjmp(ctx.jmp) == 0) {
		(void)gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_temp), vmid_temp,
					 tlbi_vtcr_op, 0, 0);
		assert(0 && "expected simulated abort in STAGE2_TLBI (guest)");
	}
	assert(ctx.seen_hcr == guest_hcr); /* TGE already 0 in guest ctx */
	assert(ctx.seen_vttbr == vttbr_temp && ctx.seen_vtcr == vtcr_temp);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 1U);
	gl2_pt_abort_cleanup(&env.pt, 0);
	assert(ctx.hcr == guest_hcr);
	assert(ctx.vttbr == vttbr_active && ctx.vtcr == vtcr_active);
	assert(ctx.pin_at_last_vttbr_write == 1U); /* VTTBR restored before temp pin dropped */
	assert(env.pt.cpus[0].temp_reg_restore_mask == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 0U);

	/* 3. Mid-AT_EXEC(SWITCH_S2, S1E1WP) abort in host context */
	env.pt.cpus[0].guest_vbar_active = 0U;
	assert(gl2_pt_leave_guest_ctx(&env.pt, 0, 0) == GL2_PT_OK);
	ctx.vbar = base.vbar_el1;
	ctx.pan = 0ULL;
	at->at_op = GL2_PT_AT_S1E1WP;
	at->flags = GL2_PT_AT_F_SWITCH_S2 | GL2_PT_AT_F_PAN;
	ctx.abort_on_tlbi = false;
	ctx.abort_on_at = true;
	if (setjmp(ctx.jmp) == 0) {
		(void)gl2_pt_at_exec(&env.pt, 0, pfn_pa(pfn_req), 0, &par);
		assert(0 && "expected simulated abort in AT_EXEC (host)");
	}
	assert(ctx.seen_hcr == req_hcr && ctx.seen_pan == (1ULL << 22));
	assert(ctx.seen_vttbr == vttbr_temp && ctx.seen_vtcr == vtcr_temp);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 1U);
	gl2_pt_abort_cleanup(&env.pt, 0);
	assert(ctx.pan == 0ULL);
	assert(ctx.hcr == base.hcr_el2);
	assert(ctx.vttbr == vttbr_active && ctx.vtcr == vtcr_active);
	assert(env.pt.cpus[0].temp_reg_restore_mask == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 0U);

	/* 4. Mid-STAGE2_TLBI(HAS_VTCR) abort in host context (TGE cleared temporarily) */
	ctx.abort_on_at = false;
	ctx.abort_on_tlbi = true;
	if (setjmp(ctx.jmp) == 0) {
		(void)gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_temp), vmid_temp,
					 tlbi_vtcr_op, 0, 0);
		assert(0 && "expected simulated abort in STAGE2_TLBI (host)");
	}
	assert((ctx.seen_hcr & GL2_HCR_TGE) == 0ULL);
	assert(ctx.seen_vttbr == vttbr_temp && ctx.seen_vtcr == vtcr_temp);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 1U);
	gl2_pt_abort_cleanup(&env.pt, 0);
	assert(ctx.hcr == base.hcr_el2);
	assert(ctx.vttbr == vttbr_active && ctx.vtcr == vtcr_active);
	assert(env.pt.cpus[0].temp_reg_restore_mask == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 0U);

	/* 5. Normal AT_EXEC and STAGE2_TLBI restore regs and clear mask/pin cleanly */
	ctx.abort_on_at = false;
	ctx.abort_on_tlbi = false;
	assert(gl2_pt_at_exec(&env.pt, 0, pfn_pa(pfn_req), 0, &par) == GL2_PT_OK);
	assert(par == 0x12340000ULL && ctx.pan == 0ULL && ctx.hcr == base.hcr_el2 &&
	       ctx.vttbr == vttbr_active && ctx.vtcr == vtcr_active);
	assert(env.pt.cpus[0].temp_reg_restore_mask == 0U &&
	       env.pt.cpus[0].temp_s2_root_pages == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 0U);

	assert(gl2_pt_stage2_tlbi(&env.pt, 0, pfn_pa(pfn_s2_temp), vmid_temp,
				  tlbi_vtcr_op, 0, 0) == GL2_PT_OK);
	assert(ctx.hcr == base.hcr_el2 && ctx.vttbr == vttbr_active && ctx.vtcr == vtcr_active);
	assert(env.pt.cpus[0].temp_reg_restore_mask == 0U &&
	       env.pt.cpus[0].temp_s2_root_pages == 0U);
	assert(gl2_fr_aux_cnt(env.frames[pfn_s2_temp]) == 0U);

	env.pt.host_ops = &TEST_HOST_OPS;
	env.pt.host_opaque = &env;
	env_destroy(&env);
}

struct hib_park_worker_arg {
	struct gl2_pt_state *pt;
	uint32_t cpu_id;
	uint64_t caller_ctx[6];
	uint64_t ctx_arg;
	int64_t rc;
};

static void *hib_park_worker(void *opaque)
{
	struct hib_park_worker_arg *a = (struct hib_park_worker_arg *)opaque;

	a->rc = gl2_pt_hib_park(a->pt, a->cpu_id, 0ULL, a->caller_ctx, &a->ctx_arg);
	return NULL;
}

static void test_gl2_hibernate_authenticated_restore(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	assert(env != NULL);

	env_init_pre_activate(env);
	/* Reserve mon_hib_ttbr1 (4 MONITOR pages at PFN 6108..6111) & hmac_mmio_pa */
	uint64_t hmac_pa = 0x429050000ULL;
	env->pt.boot.mon_hib_ttbr1_pa = pfn_pa(6108);
	env->pt.boot.hmac_mmio_pa = hmac_pa;
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(6108),
					 (uint64_t)GL2_PT_HIB_TTBR1_PAGES << GL2_PT_PAGE_SHIFT) ==
	       GL2_PT_OK);

	/* Register CPUs 0 and 1 */
	gl2_pt_register_cpu(&env->pt, 0);
	gl2_pt_register_cpu(&env->pt, 1);
	assert(gl2_pt_set_layout(&env->pt, 0ULL, TEST_SPRR_EL1) == GL2_PT_OK);

	/* Build minimal 4-level kernel root (L0=100, L1=101, L2=102, L3=103, non-frozen fixmap L3=104) */
	uint64_t l0 = 100, l1 = 101, l2 = 102, l3 = 103, fix_l3 = 104;
	uint64_t kexec_pfn = 200;
	uint64_t data0_pfn = 201, data1_pfn = 202;
	uint64_t snap0_pfn = 210, snap1_pfn = 211;
	uint64_t req_pfn = 220, desc_pfn = 221, hdr_pfn = 222;
	uint64_t pbe_list_pfn = 230, pbe_pg_pfn = 231;
	uint64_t rng_list_pfn = 232, rng_pg_pfn = 233;
	uint64_t copy_data0_pfn = 240, copy_snap0_pfn = 241, copy_l3_pfn = 242;

	/* Monitor VA base at upper-half L0=0, L1=0, L2=0, L3=0 */
	uint64_t mon_va = 0xFFFF000000000000ULL;
	uint64_t kexec_va = mon_va + (64ULL << GL2_PT_PAGE_SHIFT);

	/* Populate L0 -> L1 -> L2 -> {L3 (monitor window), fix_l3 (mutable kernel L3)} */
	pfn_va(env, l0)[0] = mk_table_pte(pfn_pa(l1));
	pfn_va(env, l1)[0] = mk_table_pte(pfn_pa(l2));
	pfn_va(env, l2)[0] = mk_table_pte(pfn_pa(l3));
	pfn_va(env, l2)[1] = mk_table_pte(pfn_pa(fix_l3));

	/* Map 29-page monitor carveout (PFN 0..28) with exact SPRR slots */
	map_valid_monitor_window(env, l3, 0);

	/* Map kernel exec page (reenter_va) with clean NOP instructions */
	uint32_t *kexec_words = (uint32_t *)pfn_va(env, kexec_pfn);
	for (size_t i = 0; i < GL2_PT_PAGE_SIZE / 4; i++)
		kexec_words[i] = 0xD503201FU; /* NOP */
	pfn_va(env, l3)[64] = mk_l3_pte(pfn_pa(kexec_pfn), PTE_SLOT10_KRX);
	pfn_va(env, l3)[65] = mk_l3_pte(pfn_pa(data0_pfn), PTE_SLOT3_KRW);
	pfn_va(env, l3)[66] = mk_l3_pte(pfn_pa(data1_pfn), PTE_SLOT3_KRW);

	/* Park CPU 1 and adopt kernel root */
	env->pt.parked_cpu_mask = 1U << 1;
	assert(gl2_pt_activate_and_adopt(&env->pt, 0, pfn_pa(l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
					 mon_va) == GL2_PT_OK);
	/* Ensure host VBAR VA is mapped in kernel root before arm_cpu */
	struct gl2_pt_arm_regs hregs = make_valid_host_regs(pfn_pa(l0), false);
	hregs.vbar_el1 = kexec_va;
	assert(gl2_pt_arm_cpu(&env->pt, 0, 0ULL, &hregs, host_arm_hw, env) == GL2_PT_OK);
	assert(gl2_pt_arm_cpu(&env->pt, 1, 0ULL, &hregs, host_arm_hw, env) == GL2_PT_OK);

	/* Verify GL2_PT_FEAT_HIBERNATE requires durable UID1 hardware flag */
	uint64_t feat = 0;
	assert(gl2_pt_version(&env->pt, 0ULL, &feat) > 0);
	assert((feat & GL2_PT_FEAT_HIBERNATE) == 0ULL);
	assert(gl2_pt_version(&env->pt, GL2_PT_FEAT_HIBERNATE, &feat) > 0);
	assert((feat & GL2_PT_FEAT_HIBERNATE) != 0ULL);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(fix_l3), 0,
				  mk_l3_pte(hmac_pa, PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);

	/* Fill Boot A data pages: data0=0xA5, data1=all-zero (exercises data_pa==0 zero-page fastpath!) */
	memset(pfn_va(env, data0_pfn), 0xA5, GL2_PT_PAGE_SIZE);
	memset(pfn_va(env, data1_pfn), 0x00, GL2_PT_PAGE_SIZE);
	for (size_t i = 0; i < 16U; i++)
		env->pt.hib.os_uuid[i] = (uint8_t)(0x50U + i);

	/* Exercise PREPARE_SLEEP + ABORT on CPU 0 so active_user_root_pa == 0 before DMA seeding */
	assert(gl2_pt_prepare_sleep(&env->pt, 1, 0ULL) == GL2_PT_OK);
	assert(gl2_pt_prepare_sleep(&env->pt, 0, 0ULL) == GL2_PT_OK);
	assert(gl2_pt_prepare_sleep(&env->pt, 0, GL2_PT_SLEEP_F_ABORT) == GL2_PT_OK);
	assert(gl2_pt_prepare_sleep(&env->pt, 1, GL2_PT_SLEEP_F_ABORT) == GL2_PT_OK);
	assert(env->pt.cpus[0].active_user_root_pa == 0ULL);

	/* Seed Boot A DMA state: USB DART + SART boot/driver pins + NVMMU status mapping */
	env->pt.dma.mmio_count = 3U;
	env->pt.dma.mmio[0].pa_base = 0x382f00000ULL;
	env->pt.dma.mmio[0].size = GL2_PT_PAGE_SIZE;
	env->pt.dma.mmio[0].kind = GL2_PT_DMA_MMIO_KIND_DART;
	env->pt.dma.mmio[0].state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
				    GL2_DMA_MMIO_S_MON_MAPPED;
	env->pt.dma.mmio[0].stream_select = 0x5ULL;
	env->pt.dma.mmio[0].remap_targets = 0x3ULL;
	env->pt.dma.mmio[0].pd_start = 0U;
	env->pt.dma.mmio[0].pd_count = 2U;
	env->pt.dma.mmio_version[0] = 0x0202U;
	env->pt.dma.usb_pd[0].firmware = 0x1U;
	env->pt.dma.pd_psreg_count = 2U;
	env->pt.dma.pd_psregs[0] = 0x502800200ULL;
	env->pt.dma.pd_psregs[1] = 0x502800208ULL;
	env->pt.dma.mmio[1].pa_base = 0x44dcc4000ULL;
	env->pt.dma.mmio[1].size = GL2_PT_PAGE_SIZE;
	env->pt.dma.mmio[1].kind = GL2_PT_DMA_MMIO_KIND_SART;
	env->pt.dma.mmio[1].state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
				    GL2_DMA_MMIO_S_SART_SNAP | GL2_DMA_MMIO_S_MON_MAPPED;
	env->pt.dma.mmio[2].pa_base = 0x40dce8000ULL;
	env->pt.dma.mmio[2].size = GL2_PT_PAGE_SIZE;
	env->pt.dma.mmio[2].kind = GL2_PT_DMA_MMIO_KIND_NVMMU;
	env->pt.dma.mmio[2].state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
				    GL2_DMA_MMIO_S_MON_MAPPED;
	env->pt.dma.nvmmu_status_count = 1U;
	env->pt.dma.nvmmu_inv_status[0].nvmmu_pa = 0x40dce8000ULL;
	env->pt.dma.nvmmu_inv_status[0].status_pa = 0x44dcc0000ULL;
	env->pt.dma.nvmmu_count = 1U;
	env->pt.dma.nvmmu[0].mmio_idx = 2U;
	env->pt.dma.nvmmu[0].active = 1U;
	env->pt.dma.nvmmu[0].num_tcbs = 64U;
	env->pt.dma.nvmmu[0].has_status = 1U;
	env->pt.dma.nvmmu[0].status_pa = 0x44dcc0000ULL;
	env->pt.dma.nvmmu[0].status_mon_va_off = 0x8000U;
	env->pt.dma.sart_pins[0] = (struct gl2_pt_dma_sart_pin){
		.pa_start = pfn_pa(280), .size = GL2_PT_PAGE_SIZE,
		.mmio_idx = 1U, .entry_idx = 0U,
		.flags = GL2_SART_PIN_BOOT | GL2_SART_PIN_ACTIVE, .boot_cfg = 0xFFU,
	};
	env->pt.dma.sart_pins[1] = (struct gl2_pt_dma_sart_pin){
		.pa_start = pfn_pa(281), .size = GL2_PT_PAGE_SIZE,
		.mmio_idx = 1U, .entry_idx = 1U,
		.flags = GL2_SART_PIN_ACTIVE, .boot_cfg = 0U,
	};
	env->pt.dma.sart_pin_count = 2U;

	/* Loader-pretyped no-map SEP DART_PT (GL2_FR_FROZEN): immutable and nosave across S4 */
	env->frames[270] = gl2_fr_make(GL2_PT_FRAME_DART_PT, 1U, 1U, true, 0U, 0U, 0U) |
			   GL2_FR_FROZEN;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(270), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(&env->pt, 0, pfn_pa(270), 0, 0ULL, 1U) ==
	       GL2_PT_ERR_ACCES);

	/* Step 1: HIBERNATE_BEGIN rejects while secondary CPU 1 is ARMED, and rejects non-ORDINARY snap_pages[] */
	uint8_t ext_in[64], ext_out[64];
	for (size_t i = 0; i < sizeof(ext_in); i++)
		ext_in[i] = (uint8_t)(0x5AU ^ i);
	memset(ext_out, 0, sizeof(ext_out));
	struct gl2_pt_hib_begin_req *breq = (struct gl2_pt_hib_begin_req *)pfn_va(env, req_pfn);
	memset(breq, 0, sizeof(*breq));
	breq->snap_page_count = 2U;
	uint64_t snap_bytes = 0;

	/* Valid ORDINARY snap_pages[]: must reject with -EBUSY while secondary CPU 1 is ARMED */
	breq->snap_pages[0] = pfn_pa(snap0_pfn);
	breq->snap_pages[1] = pfn_pa(snap1_pfn);
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_ERR_BUSY);

	/* Park secondary CPU 1 before HIBERNATE_BEGIN */
	assert(gl2_pt_prepare_sleep(&env->pt, 1, 0ULL) == GL2_PT_OK);
	assert(env->pt.cpus[0].active_user_root_pa == 0ULL);

	breq->snap_pages[0] = pfn_pa(l3); /* PT frame -> must reject! */
	breq->snap_pages[1] = pfn_pa(snap1_pfn);
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_ERR_ACCES);
	breq->snap_pages[0] = pfn_pa(kexec_pfn); /* KERNEL_EXEC frame -> must reject! */
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_ERR_ACCES);

	/* Valid ORDINARY snap_pages[]: verify they are pinned against RETYPE while active */
	breq->snap_pages[0] = pfn_pa(snap0_pfn);
	breq->snap_pages[1] = pfn_pa(snap1_pfn);
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_OK);
	assert(snap_bytes > 0ULL && snap_bytes <= 2ULL * GL2_PT_PAGE_SIZE);
	/* Waking secondary CPU 1 after HIBERNATE_BEGIN immediately aborts in_progress */
	assert(gl2_pt_prepare_sleep(&env->pt, 1, GL2_PT_SLEEP_F_ABORT) == GL2_PT_OK);
	assert(env->pt.hib.in_progress == 0U);
	assert(gl2_pt_prepare_sleep(&env->pt, 1, 0ULL) == GL2_PT_OK);
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_OK);
	memset(pfn_va(env, 255), 0, GL2_PT_PAGE_SIZE);
	/* Retype of snap_pages[0] must fail with -EBUSY because snapshot holds +1 ref */
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(snap0_pfn), GL2_PT_FRAME_PT, 3, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(env->pt.hib.in_progress == 1U);
	/* Any successful RETYPE on another frame before HASH completes aborts in_progress */
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(255), GL2_PT_FRAME_PT, 3, 0) ==
	       GL2_PT_OK);
	assert(env->pt.hib.in_progress == 0U);
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(255), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_OK);

	/* Restart HIBERNATE_BEGIN and verify forged tracked PT data_pa is rejected in HASH */
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_OK);
	{
		struct gl2_pt_hib_hash_entry *fdesc =
			(struct gl2_pt_hib_hash_entry *)pfn_va(env, desc_pfn);
		memset(pfn_va(env, 255), 0x41, GL2_PT_PAGE_SIZE);
		fdesc[0].orig_pa = pfn_pa(l0);
		fdesc[0].data_pa = pfn_pa(255); /* Forged PT image != live l0 */
		uint64_t th = 0;
		assert(gl2_pt_hib_hash(&env->pt, 0, pfn_pa(desc_pfn), 1ULL, &th) ==
		       GL2_PT_ERR_ACCES);
		assert(env->pt.hib.in_progress == 0U);
	}

	/* Restart HIBERNATE_BEGIN and verify temporary RO kernel L3 fixmap copy slot is allowed */
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(fix_l3), 80,
				  mk_l3_pte(pfn_pa(kexec_pfn), PTE_SLOT11_KRO), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(fix_l3), 80, 0ULL, 3) == GL2_PT_OK);
	assert(env->pt.hib.in_progress == 1U && env->pt.hib.fixmap_slot_active == 0U);

	/* Step 2: HIBERNATE_HASH all saved Boot A pages in ascending PA order */
	uint64_t saved_pfns[] = { l0, l1, l2, l3, fix_l3, kexec_pfn, data0_pfn, data1_pfn, snap0_pfn, snap1_pfn };
	size_t n_saved = sizeof(saved_pfns) / sizeof(saved_pfns[0]);
	struct gl2_pt_hib_hash_entry *hdesc = (struct gl2_pt_hib_hash_entry *)pfn_va(env, desc_pfn);
	for (size_t i = 0; i < n_saved; i++) {
		hdesc[i].orig_pa = pfn_pa(saved_pfns[i]);
		hdesc[i].data_pa = (saved_pfns[i] == data1_pfn) ? 0ULL : pfn_pa(saved_pfns[i]);
	}
	uint64_t total_hashed = 0;
	assert(gl2_pt_hib_hash(&env->pt, 0, pfn_pa(desc_pfn), n_saved, &total_hashed) == GL2_PT_OK);
	assert(total_hashed == n_saved);

	/* Step 3: HIBERNATE_FINALIZE aborts & unpins on every error, rejects post-hash mutation */
	uint8_t hib_key[32], wrong_key[32], nonce[16];
	memset(hib_key, 0x3C, sizeof(hib_key));
	memset(wrong_key, 0xC3, sizeof(wrong_key));
	memset(nonce, 0x77, sizeof(nonce));
	assert(gl2_pt_hib_finalize(&env->pt, 0, pfn_pa(l3), 0ULL, hib_key, nonce) ==
	       GL2_PT_ERR_ACCES);
	assert(env->pt.hib.in_progress == 0U);
	assert(gl2_fr_ref_cnt(env->frames[snap0_pfn]) == 0ULL);
	assert(gl2_fr_ref_cnt(env->frames[snap1_pfn]) == 0ULL);

	struct gl2_pt_hib_header *hdr = (struct gl2_pt_hib_header *)pfn_va(env, hdr_pfn);

	/* Post-hash non-fixmap PT mutation MUST abort in_progress (no post-hash T0 bypass!) */
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_OK);
	assert(gl2_pt_hib_hash(&env->pt, 0, pfn_pa(desc_pfn), n_saved, &total_hashed) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(fix_l3), 80,
				  mk_l3_pte(pfn_pa(data0_pfn), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(env->pt.hib.in_progress == 0U);
	assert(gl2_fr_ref_cnt(env->frames[snap0_pfn]) == 0ULL);
	assert(gl2_pt_write_entry(&env->pt, 0, pfn_pa(fix_l3), 80, 0ULL, 3) == GL2_PT_OK);
	memset(hdr, 0, sizeof(*hdr));
	hdr->target_ttbr1 = pfn_pa(l0);
	hdr->reenter_va = kexec_va;
	assert(gl2_pt_hib_finalize(&env->pt, 0, pfn_pa(hdr_pfn), 0ULL, hib_key, nonce) ==
	       GL2_PT_ERR_INVAL);

	/* Non-executable or misaligned reenter_va in FINALIZE returns -EACCES and aborts/unpins */
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_OK);
	assert(gl2_pt_hib_hash(&env->pt, 0, pfn_pa(desc_pfn), n_saved, &total_hashed) == GL2_PT_OK);
	memset(hdr, 0, sizeof(*hdr));
	hdr->target_ttbr1 = pfn_pa(l0);
	hdr->reenter_va = mon_va + (65ULL << GL2_PT_PAGE_SHIFT); /* data0_pfn: RW+NX! */
	assert(gl2_pt_hib_finalize(&env->pt, 0, pfn_pa(hdr_pfn), 0ULL, hib_key, nonce) ==
	       GL2_PT_ERR_ACCES);
	assert(env->pt.hib.in_progress == 0U && gl2_fr_ref_cnt(env->frames[snap0_pfn]) == 0ULL);

	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_OK);
	assert(gl2_pt_hib_hash(&env->pt, 0, pfn_pa(desc_pfn), n_saved, &total_hashed) == GL2_PT_OK);
	memset(hdr, 0, sizeof(*hdr));
	hdr->target_ttbr1 = pfn_pa(l0);
	hdr->reenter_va = kexec_va + 2ULL; /* misaligned instruction address! */
	assert(gl2_pt_hib_finalize(&env->pt, 0, pfn_pa(hdr_pfn), 0ULL, hib_key, nonce) ==
	       GL2_PT_ERR_ACCES);
	assert(env->pt.hib.in_progress == 0U && gl2_fr_ref_cnt(env->frames[snap0_pfn]) == 0ULL);

	/* Re-run clean BEGIN -> HASH -> valid FINALIZE */
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL,
				ext_in, sizeof(ext_in), &snap_bytes) == GL2_PT_OK);
	assert(gl2_pt_hib_hash(&env->pt, 0, pfn_pa(desc_pfn), n_saved, &total_hashed) == GL2_PT_OK);
	memset(hdr, 0, sizeof(*hdr));
	hdr->target_ttbr1 = pfn_pa(l0);
	hdr->reenter_va = kexec_va;
	hdr->reserved_ttbr0 = pfn_pa(250);
	hdr->boot_layout = 0x123456789ABCDEF0ULL;
	assert(gl2_pt_hib_finalize(&env->pt, 0, pfn_pa(hdr_pfn), 0ULL, hib_key, nonce) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env->frames[snap0_pfn]) == 0ULL);
	assert(gl2_fr_ref_cnt(env->frames[snap1_pfn]) == 0ULL);

	/* Simulate Boot B: relocate data0, snap0, l3 into PBE copy pages and corrupt live destinations */
	memcpy(pfn_va(env, copy_l3_pfn), pfn_va(env, l3), GL2_PT_PAGE_SIZE);
	memcpy(pfn_va(env, copy_data0_pfn), pfn_va(env, data0_pfn), GL2_PT_PAGE_SIZE);
	memcpy(pfn_va(env, copy_snap0_pfn), pfn_va(env, snap0_pfn), GL2_PT_PAGE_SIZE);
	memset(pfn_va(env, data0_pfn), 0xEE, GL2_PT_PAGE_SIZE);
	memset(pfn_va(env, snap0_pfn), 0xDD, GL2_PT_PAGE_SIZE);

	/* Build sorted PBE list (l3=103, data0=201, snap0=210) */
	struct gl2_pt_hib_pbe *pbes = (struct gl2_pt_hib_pbe *)pfn_va(env, pbe_pg_pfn);
	pbes[0] = (struct gl2_pt_hib_pbe){ .dst_pa = pfn_pa(l3), .src_pa = pfn_pa(copy_l3_pfn) };
	pbes[1] = (struct gl2_pt_hib_pbe){ .dst_pa = pfn_pa(data0_pfn), .src_pa = pfn_pa(copy_data0_pfn) };
	pbes[2] = (struct gl2_pt_hib_pbe){ .dst_pa = pfn_pa(snap0_pfn), .src_pa = pfn_pa(copy_snap0_pfn) };
	pfn_va(env, pbe_list_pfn)[0] = pfn_pa(pbe_pg_pfn);

	/* Build sorted contiguous range list covering saved_pfns[] */
	struct gl2_pt_hib_range *rgs = (struct gl2_pt_hib_range *)pfn_va(env, rng_pg_pfn);
	rgs[0] = (struct gl2_pt_hib_range){ pfn_pa(l0), 5ULL };        /* 100..104 */
	rgs[1] = (struct gl2_pt_hib_range){ pfn_pa(kexec_pfn), 3ULL }; /* 200..202 */
	rgs[2] = (struct gl2_pt_hib_range){ pfn_pa(snap0_pfn), 2ULL }; /* 210..211 */
	pfn_va(env, rng_list_pfn)[0] = pfn_pa(rng_pg_pfn);

	struct gl2_pt_hib_restore_req *rreq =
		(struct gl2_pt_hib_restore_req *)pfn_va(env, req_pfn);
	memset(rreq, 0, sizeof(*rreq));
	rreq->hdr = *hdr;
	rreq->pbe_pages_pa = pfn_pa(pbe_list_pfn);
	rreq->pbe_page_count = 1U;
	rreq->pbe_count = 3U;
	rreq->range_pages_pa = pfn_pa(rng_list_pfn);
	rreq->range_page_count = 1U;
	rreq->range_count = 3U;

	uint64_t caller_ctx[6] = { 0 };
	uint32_t ext_out_len = 0U;

	/* Simulate Boot B cold-boot DMA state before restore:
	 * different live SART boot entry, unprobed USB DART (pd_mon_slot=0,
	 * version/stream_select/remap_targets cleared), existing NVMMU status slot.
	 */
	env->pt.dma.sart_pins[0].pa_start = pfn_pa(290);
	env->pt.dma.sart_pins[1].flags = 0U;
	env->pt.dma.sart_pin_count = 1U;
	env->pt.dma.mmio[0].state = GL2_DMA_MMIO_S_BOOT_INV;
	env->pt.dma.mmio[0].stream_select = 0ULL;
	env->pt.dma.mmio[0].remap_targets = 0ULL;
	env->pt.dma.mmio_version[0] = 0U;
	env->pt.dma.pd_mon_slot[0] = 0U;
	env->pt.dma.pd_mon_slot[1] = 0U;
	env->pt.dma.mon_mmio_next_slot = 10U;
	env->pt.dma.nvmmu[0].status_mon_va_off = 0x8000U;

	/* Simulate Boot B: secondary CPU 1 starts ARMED again on the resuming boot */
	assert(gl2_pt_prepare_sleep(&env->pt, 1, GL2_PT_SLEEP_F_ABORT) == GL2_PT_OK);

	/* Negative 1a: Secondary CPU 1 still ARMED -> -EBUSY, destination untouched */
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  ext_out, sizeof(ext_out), &ext_out_len) ==
	       GL2_PT_ERR_BUSY);
	assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEE);

	/* Negative 1b: Secondary CPU 1 in PARKED_SLEEP (PREPARE_SLEEP) without HIBERNATE_PARK -> -EBUSY! */
	assert(gl2_pt_prepare_sleep(&env->pt, 1, 0ULL) == GL2_PT_OK);
	assert(env->pt.cpus[1].cpu_state == GL2_PT_CPU_PARKED_SLEEP);
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  ext_out, sizeof(ext_out), &ext_out_len) ==
	       GL2_PT_ERR_BUSY);
	assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEE);
	assert(gl2_pt_prepare_sleep(&env->pt, 1, GL2_PT_SLEEP_F_ABORT) == GL2_PT_OK);

	/* Verify mon_hib_ttbr1 prepared at ADOPT and HIBERNATE_PARK rejects CPU 0 / bad flags */
	assert(env->pt.hib.mon_hib_ttbr1_ready == 1U);
	{
		uint64_t dummy_ctx[6] = { 0 }, dummy_arg = 0;

		assert(gl2_pt_hib_park(&env->pt, 0, 0ULL, dummy_ctx, &dummy_arg) == GL2_PT_ERR_INVAL);
		assert(gl2_pt_hib_park(&env->pt, 1, 1ULL, dummy_ctx, &dummy_arg) == GL2_PT_ERR_INVAL);
	}

	/* Park secondary CPU 1 concurrently inside GL2 HIBERNATE_PARK */
	struct hib_park_worker_arg hp = {
		.pt = &env->pt,
		.cpu_id = 1U,
		.rc = -999,
	};
	pthread_t hib_thr;

	assert(pthread_create(&hib_thr, NULL, hib_park_worker, &hp) == 0);
	for (;;) {
		uint64_t pmask = 0;

		assert(gl2_pt_get_caps(&env->pt, GL2_PT_CAP_HIB_PARKED_MASK, &pmask) == GL2_PT_OK);
		if (pmask == (1ULL << 1))
			break;
		sched_yield();
	}

	/* Negative 2: Wrong HMAC key -> -EACCES, destination untouched */
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, wrong_key, caller_ctx,
				  ext_out, sizeof(ext_out), &ext_out_len) ==
	       GL2_PT_ERR_ACCES);
	assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEE);

	/* Negative 3: Single-bit tamper in PBE source page -> -EACCES, destination untouched */
	((uint8_t *)pfn_va(env, copy_data0_pfn))[77] ^= 0x01;
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  ext_out, sizeof(ext_out), &ext_out_len) ==
	       GL2_PT_ERR_ACCES);
	assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEE);
	((uint8_t *)pfn_va(env, copy_data0_pfn))[77] ^= 0x01;

	/* Negative 4: PBE src_pa inside ranges[] -> -EACCES */
	pbes[1].src_pa = pfn_pa(data1_pfn);
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  ext_out, sizeof(ext_out), &ext_out_len) ==
	       GL2_PT_ERR_ACCES);
	pbes[1].src_pa = pfn_pa(copy_data0_pfn);

	/* Positive: Full authenticated restore succeeds while CPU 1 stays in HIBERNATE_PARK! */
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  ext_out, sizeof(ext_out), &ext_out_len) ==
	       GL2_PT_OK);
	assert(ext_out_len == sizeof(ext_in));
	assert(memcmp(ext_out, ext_in, sizeof(ext_in)) == 0);
	/* Verify cold-boot DMA preservation: Boot B SART boot pin kept, driver pin restored */
	assert(env->pt.dma.sart_pin_count == 2U);
	{
		bool found_boot_b = false, found_drv = false;

		for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
			if ((env->pt.dma.sart_pins[i].flags & GL2_SART_PIN_BOOT) &&
			    env->pt.dma.sart_pins[i].pa_start == pfn_pa(290))
				found_boot_b = true;
			if (env->pt.dma.sart_pins[i].flags == GL2_SART_PIN_ACTIVE &&
			    env->pt.dma.sart_pins[i].pa_start == pfn_pa(281))
				found_drv = true;
			assert(env->pt.dma.sart_pins[i].pa_start != pfn_pa(280));
		}
		assert(found_boot_b && found_drv);
	}
	/* Verify NVMMU status slot reused (no L3 leak) and USB DART version/PD restored */
	assert(env->pt.dma.nvmmu_count == 1U);
	assert(env->pt.dma.nvmmu[0].has_status == 1U);
	assert(env->pt.dma.nvmmu[0].status_mon_va_off == 0x8000U);
	assert(env->pt.dma.mmio_version[0] == 0x0202U);
	assert(env->pt.dma.mmio[0].stream_select == 0x5ULL);
	assert(env->pt.dma.mmio[0].remap_targets == 0x3ULL);
	assert(env->pt.dma.mmio[0].state & GL2_DMA_MMIO_S_MON_MAPPED);
	assert(env->pt.dma.pd_mon_slot[0] == 0U);
	assert(env->pt.dma.pd_mon_slot[1] != 0U);
	/* Untyped hdr->reserved_ttbr0 must never be restored when cpu0_user_root_pa == 0 */
	assert(caller_ctx[0] == 0ULL);
	assert((caller_ctx[1] & GL2_TCR_EPD0) != 0ULL);
	assert(caller_ctx[2] == pfn_pa(l0));
	assert(caller_ctx[5] == kexec_va);
	assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xA5);
	assert(((uint8_t *)pfn_va(env, data0_pfn))[77] == 0xA5);
	assert(gl2_fr_type(env->frames[0]) == GL2_PT_FRAME_MONITOR);
	assert(gl2_fr_type(env->frames[6108]) == GL2_PT_FRAME_MONITOR);
	assert(gl2_fr_type(env->frames[kexec_pfn]) == GL2_PT_FRAME_KERNEL_EXEC);
	assert(env->pt.frozen_path_count > 0U);

	/* Wake CPU 1 from HIBERNATE_PARK via SET_CPU_START and verify clean re-arm */
	{
		uint64_t pmask = 0;
		struct gl2_pt_cpu_start_req *sreq =
			(struct gl2_pt_cpu_start_req *)pfn_va(env, 260);

		assert(gl2_pt_get_caps(&env->pt, GL2_PT_CAP_HIB_PARKED_MASK, &pmask) == GL2_PT_OK);
		assert(pmask == (1ULL << 1));
		memset(sreq, 0, sizeof(*sreq));
		sreq->kernel_root_pa = pfn_pa(l0);
		sreq->tcr_el1 = hregs.tcr_el1 | GL2_TCR_EPD0;
		sreq->mair_el1 = hregs.mair_el1;
		sreq->sctlr_el1 = hregs.sctlr_el1;
		sreq->vbar_el1 = kexec_va;
		sreq->entry_va = kexec_va;
		sreq->context_arg = 0xCAFEBABE12345678ULL;
		assert(gl2_pt_set_cpu_start(&env->pt, 0, 1, pfn_pa(260), 0ULL) == GL2_PT_OK);
		assert(pthread_join(hib_thr, NULL) == 0);
		assert(hp.rc == GL2_PT_OK);
		assert(hp.ctx_arg == 0xCAFEBABE12345678ULL);
		assert(hp.caller_ctx[0] == 0ULL);
		assert(hp.caller_ctx[2] == pfn_pa(l0));
		assert(hp.caller_ctx[5] == kexec_va);
		assert(env->pt.cpus[1].cpu_state == GL2_PT_CPU_REARMED);
		assert(gl2_pt_get_caps(&env->pt, GL2_PT_CAP_HIB_PARKED_MASK, &pmask) == GL2_PT_OK);
		assert(pmask == 0ULL);
	}

	env_destroy(env);
	free(env);
}

static __attribute__((noinline)) void test_dma_usb4_acio_exempt_and_ancestor_pds(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	uint8_t *fdt = calloc(1, 16384);
	const uint64_t pa_pmgr = 0x502800000ULL;
	const uint64_t pa_acio_dart = 0x381a80000ULL;
	const uint64_t pa_usb_dart = 0x382f00000ULL;

	assert(env && fdt);
	env_init_pre_activate(env);

	assert(fdt_create_empty_tree(fdt, 16384) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);

	/* PMGR with always-on fab -> non-always-on atc0_common -> atc0_usb */
	int pmgr = fdt_add_subnode(fdt, 0, "power-management@502800000");
	assert(pmgr >= 0);
	assert(fdt_setprop_string(fdt, pmgr, "compatible", "apple,pmgr") == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#address-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#size-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt, pmgr, pa_pmgr, 0x4000ULL);

	int ps_fab = fdt_add_subnode(fdt, pmgr, "power-controller@100");
	assert(ps_fab >= 0);
	assert(fdt_setprop_string(fdt, ps_fab, "compatible", "apple,pmgr-pwrstate") == 0);
	assert(fdt_setprop_u32(fdt, ps_fab, "phandle", 0x301U) == 0);
	assert(fdt_setprop_u32(fdt, ps_fab, "#power-domain-cells", 0) == 0);
	assert(fdt_setprop_empty(fdt, ps_fab, "apple,always-on") == 0);
	{
		fdt32_t r[2] = { cpu_to_fdt32(0x100U), cpu_to_fdt32(4U) };
		assert(fdt_setprop(fdt, ps_fab, "reg", r, sizeof(r)) == 0);
	}

	int ps_common = fdt_add_subnode(fdt, pmgr, "power-controller@200");
	assert(ps_common >= 0);
	assert(fdt_setprop_string(fdt, ps_common, "compatible", "apple,pmgr-pwrstate") == 0);
	assert(fdt_setprop_u32(fdt, ps_common, "phandle", 0x302U) == 0);
	assert(fdt_setprop_u32(fdt, ps_common, "#power-domain-cells", 0) == 0);
	assert(fdt_setprop_u32(fdt, ps_common, "power-domains", 0x301U) == 0);
	{
		fdt32_t r[2] = { cpu_to_fdt32(0x200U), cpu_to_fdt32(4U) };
		assert(fdt_setprop(fdt, ps_common, "reg", r, sizeof(r)) == 0);
	}

	int ps_usb = fdt_add_subnode(fdt, pmgr, "power-controller@240");
	assert(ps_usb >= 0);
	assert(fdt_setprop_string(fdt, ps_usb, "compatible", "apple,pmgr-pwrstate") == 0);
	assert(fdt_setprop_u32(fdt, ps_usb, "phandle", 0x303U) == 0);
	assert(fdt_setprop_u32(fdt, ps_usb, "#power-domain-cells", 0) == 0);
	assert(fdt_setprop_u32(fdt, ps_usb, "power-domains", 0x302U) == 0);
	{
		fdt32_t r[2] = { cpu_to_fdt32(0x240U), cpu_to_fdt32(4U) };
		assert(fdt_setprop(fdt, ps_usb, "reg", r, sizeof(r)) == 0);
	}

	int ps_cio = fdt_add_subnode(fdt, pmgr, "power-controller@280");
	assert(ps_cio >= 0);
	assert(fdt_setprop_string(fdt, ps_cio, "compatible", "apple,pmgr-pwrstate") == 0);
	assert(fdt_setprop_u32(fdt, ps_cio, "phandle", 0x304U) == 0);
	assert(fdt_setprop_u32(fdt, ps_cio, "#power-domain-cells", 0) == 0);
	assert(fdt_setprop_u32(fdt, ps_cio, "power-domains", 0x302U) == 0);
	{
		fdt32_t r[2] = { cpu_to_fdt32(0x280U), cpu_to_fdt32(4U) };
		assert(fdt_setprop(fdt, ps_cio, "reg", r, sizeof(r)) == 0);
	}

	/* USB4 ACIO parent holding an internal DART -> Phase 3.1 mediated with cio_gated=1 */
	int cio = fdt_add_subnode(fdt, 0, "cio@381ac0000");
	assert(cio >= 0);
	assert(fdt_setprop_string(fdt, cio, "compatible", "apple,t6040-usb4-acio") == 0);
	assert(fdt_setprop_u32(fdt, cio, "#address-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, cio, "#size-cells", 1) == 0);
	{
		fdt32_t rng[4] = {
			cpu_to_fdt32(0U), cpu_to_fdt32(0x3U), cpu_to_fdt32(0x80000000U),
			cpu_to_fdt32(0x4000000U)
		};
		assert(fdt_setprop(fdt, cio, "ranges", rng, sizeof(rng)) == 0);
	}
	int cio_dart = fdt_add_subnode(fdt, cio, "iommu@1a80000");
	assert(cio_dart >= 0);
	assert(fdt_setprop_string(fdt, cio_dart, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_u32(fdt, cio_dart, "phandle", 0x310U) == 0);
	assert(fdt_setprop_u32(fdt, cio_dart, "#iommu-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, cio_dart, "power-domains", 0x304U) == 0);
	{
		fdt32_t r[2] = { cpu_to_fdt32(0x1a80000U), cpu_to_fdt32(0xc000U) };
		assert(fdt_setprop(fdt, cio_dart, "reg", r, sizeof(r)) == 0);
	}

	/* Mediated DART under atc0_usb -> must record atc0_common before atc0_usb */
	int usb_dart = fdt_add_subnode(fdt, 0, "iommu@382f00000");
	assert(usb_dart >= 0);
	assert(fdt_setprop_string(fdt, usb_dart, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_u32(fdt, usb_dart, "phandle", 0x311U) == 0);
	assert(fdt_setprop_u32(fdt, usb_dart, "#iommu-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, usb_dart, "power-domains", 0x303U) == 0);
	test_dma_fdt_add_reg64(fdt, usb_dart, pa_usb_dart, 0xc000ULL);

	assert(fdt_pack(fdt) == 0);
	size_t total = 0, unmed = 0;
	assert(gl2_pt_dma_inventory_from_fdt(&env->pt, fdt, NULL, NULL, &total, &unmed) == 0);
	assert(total == 2U && unmed == 0U);

	const struct gl2_pt_dma_mmio_range *r_acio = NULL, *r_usb = NULL;
	uint32_t acio_idx = UINT32_MAX;
	for (uint32_t i = 0; i < env->pt.dma.mmio_count; i++) {
		if (env->pt.dma.mmio[i].pa_base == pa_acio_dart) {
			r_acio = &env->pt.dma.mmio[i];
			acio_idx = i;
		}
		if (env->pt.dma.mmio[i].pa_base == pa_usb_dart)
			r_usb = &env->pt.dma.mmio[i];
	}
	assert(r_acio && (r_acio->state & GL2_DMA_MMIO_S_UNMEDIATED) == 0U &&
	       r_acio->reason == GL2_DMA_INV_REASON_MEDIATED &&
	       acio_idx < env->pt.dma.mmio_count &&
	       env->pt.dma.usb_pd[acio_idx].cio_gated == 1U &&
	       env->pt.dma.usb_pd[acio_idx].firmware == 0U &&
	       gl2_usb_pd_tracked(&env->pt.dma.usb_pd[acio_idx]) &&
	       r_acio->pd_count == 3U);
	assert(env->pt.dma.pd_psregs[r_acio->pd_start] == pa_pmgr + 0x280ULL);
	assert(env->pt.dma.pd_psregs[r_acio->pd_start + 1U] == pa_pmgr + 0x200ULL);
	assert(env->pt.dma.pd_psregs[r_acio->pd_start + 2U] == pa_pmgr + 0x100ULL);
	assert(r_usb && (r_usb->state & GL2_DMA_MMIO_S_UNMEDIATED) == 0U &&
	       r_usb->pd_count == 2U);
	assert(env->pt.dma.pd_psregs[r_usb->pd_start] == pa_pmgr + 0x200ULL);
	assert(env->pt.dma.pd_psregs[r_usb->pd_start + 1U] == pa_pmgr + 0x240ULL);

	free(fdt);
	env_destroy(env);
	free(env);
}

static enum gl2_pt_dart_probe_result
usb4_cio_gated_probe(const void *fdt, int node, uint64_t pa, uint64_t size,
		     uint32_t flags, bool may_inherit_live, void *opaque)
{
	struct dma_mmio_ctx *ctx = opaque;
	uint64_t regs[GL2_PT_PROBE_MAX_PDS];
	struct gl2_usb_pd policy;
	uint32_t count = gl2_dt_usb_fabric_psregs(fdt, node, regs, NULL, &policy);
	uint32_t bad = 0U;

	(void)pa;
	(void)size;
	(void)flags;
	assert(may_inherit_live && count == 3U);
	assert(policy.cio_gated == 1U && policy.firmware == 0U && policy.always_on == 4U);
	switch (gl2_pt_usb_power(ctx->ps_val, count, policy, &bad)) {
	case GL2_USB_GATED:
		return GL2_DART_PROBE_DEFER_USB_GATED;
	case GL2_USB_ACTIVE:
		return GL2_DART_PROBE_DEFER_USB;
	default:
		return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
	}
}

static __attribute__((noinline)) void
test_phase31_usb4_cio_gated_adoption_reaudit_and_pwrgate_reap(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	void *fdt = calloc(1, 16384);
	const uint64_t pmgr_pa = 0x502800000ULL;
	const uint64_t usb4_dart_pa = 0x381a80000ULL;

	assert(env && fdt);
	assert(fdt_create_empty_tree(fdt, 16384) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);

	int pmgr = fdt_add_subnode(fdt, 0, "pmgr@502800000");
	assert(pmgr >= 0);
	assert(fdt_setprop_string(fdt, pmgr, "compatible", "apple,pmgr") == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#address-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#size-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt, pmgr, pmgr_pa, 0x4000ULL);

	for (unsigned int i = 0; i < 3; i++) {
		int ps = fdt_add_subnode(fdt, pmgr, i == 2 ? "fab" : i ? "common" : "cio");
		fdt32_t reg[] = { cpu_to_fdt32(4U * i), cpu_to_fdt32(4U) };

		assert(ps >= 0);
		assert(fdt_setprop_string(fdt, ps, "compatible", "apple,pmgr-pwrstate") == 0);
		assert(fdt_setprop_u32(fdt, ps, "#power-domain-cells", 0) == 0);
		assert(fdt_setprop_u32(fdt, ps, "phandle", 0x400U + i) == 0);
		assert(fdt_setprop(fdt, ps, "reg", reg, sizeof(reg)) == 0);
		if (i < 2)
			assert(fdt_setprop_u32(fdt, ps, "power-domains", 0x401U + i) == 0);
		else
			assert(fdt_setprop_empty(fdt, ps, "apple,always-on") == 0);
	}

	int nhi = fdt_add_subnode(fdt, 0, "usb4@381ac0000");
	assert(nhi >= 0);
	assert(fdt_setprop_string(fdt, nhi, "compatible", "apple,t6040-usb4-nhi") == 0);
	assert(fdt_setprop_empty(fdt, nhi, "thunderbolt-switch") == 0);
	{
		fdt32_t iom[2] = { cpu_to_fdt32(0x410U), cpu_to_fdt32(0U) };
		assert(fdt_setprop(fdt, nhi, "iommus", iom, sizeof(iom)) == 0);
	}

	int dn = fdt_add_subnode(fdt, 0, "iommu@381a80000");
	assert(dn >= 0);
	assert(fdt_setprop_string(fdt, dn, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_u32(fdt, dn, "phandle", 0x410U) == 0);
	assert(fdt_setprop_u32(fdt, dn, "#iommu-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, dn, "power-domains", 0x400U) == 0);
	test_dma_fdt_add_reg64(fdt, dn, usb4_dart_pa, 0x4000ULL);
	assert(fdt_pack(fdt) == 0);

	struct dma_mmio_ctx ctx = {
		.ps_pa = { pmgr_pa, pmgr_pa + 4, pmgr_pa + 8 },
		.ps_val = { 0x300, 0x300, 0x2ff }, /* ps_cio & ps_common PWRGATE at boot */
		.dart_pa = { usb4_dart_pa },
		.dart_version = { 0x0202 },
		.use_tlb = true,
	};
	const struct gl2_pt_host_ops hops = {
		.mmio_read32 = dma_host_mmio_read32,
		.mmio_write32 = dma_host_mmio_write32,
		.tlbi_all = dma_host_tlbi_all,
	};

	env_init_pre_activate(env);
	struct gl2_pt_state *pt = &env->pt;
	assert(gl2_pt_dma_inventory_from_fdt(pt, fdt, usb4_cio_gated_probe, &ctx, NULL, NULL) == 0);
	assert(pt->dma.mmio_count == 1U);
	assert(pt->dma.usb_pd[0].cio_gated == 1U && pt->dma.usb_pd[0].firmware == 0U);
	assert(pt->dma.mmio[0].state ==
	       (GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_DEFER_USB | GL2_DMA_MMIO_S_UNMEDIATED));

	/* Build Stage-1 kernel tree with RO mapping of usb4_dart_pa and run ADOPT */
	const uint64_t va = 0xffff000000000000ULL;
	assert(gl2_pt_set_layout(pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);
	pfn_va(env, 40)[0] = mk_table_pte(pfn_pa(41));
	pfn_va(env, 41)[0] = mk_table_pte(pfn_pa(42));
	pfn_va(env, 42)[0] = mk_table_pte(pfn_pa(43));
	map_valid_monitor_window(env, 43, 10);
	pfn_va(env, 43)[0] = mk_l3_pte(usb4_dart_pa, PTE_SLOT11_KRO);

	pt->host_ops = &hops;
	pt->host_opaque = &ctx;
	assert(gl2_pt_activate_and_adopt(pt, 0, pfn_pa(40),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
					 va + (10ULL << GL2_PT_PAGE_SHIFT)) == GL2_PT_OK);
	/* ADOPT promoted CIO-gated USB4 DART without touching DART MMIO and mapped pd_mon_slot */
	assert(ctx.dart_reads[0] == 0U && ctx.dart_writes[0] == 0U);
	assert(pt->dma.mmio[0].state == GL2_DMA_MMIO_S_BOOT_INV);
	assert(pt->dma.pd_mon_slot[0] != 0U);

	/* Claim fails while ps_cio is PWRGATE */
	uint64_t detail = 0ULL;
	assert(gl2_pt_dma_dart_register_mmio_ex(pt, 0, usb4_dart_pa, 0x4000ULL,
						pt->dma.mmio[0].flags, &detail) == GL2_PT_ERR_ACCES);
	assert(ctx.dart_reads[0] == 0U);

	/* Power on ps_cio + ps_common: first DART_REGISTER_MMIO succeeds */
	ctx.ps_val[0] = 0x3ff;
	ctx.ps_val[1] = 0x3ff;
	assert(gl2_pt_dma_dart_register_mmio(pt, 0, usb4_dart_pa, 0x4000ULL,
					     pt->dma.mmio[0].flags) == GL2_PT_OK);
	assert(pt->dma.mmio[0].state & GL2_DMA_MMIO_S_READY);

	/* Build L2 root (PFN 330) -> L3 child (PFN 331) -> leaf (PFN 332), pin TTBR, queue TLBI pin */
	assert(gl2_pt_retype(pt, 0, pfn_pa(330), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(pt, 0, pfn_pa(331), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(330), 0, mk_dart2_pte(pfn_pa(331)), 2) ==
	       GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(331), 0, mk_dart2_pte(pfn_pa(332)), 3) ==
	       GL2_PT_OK);
	uint32_t ttbr_val = (uint32_t)((pfn_pa(330) >> 12) | 1U);
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + 0x1400, ttbr_val, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + 0x1000, 1U, 0) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env->frames[330]) == 1U);
	assert(pt->dma.ttbr_pin_count == 1U);

	/* Unmap leaf while stream live -> queues tlbi_pin on PFN 332 */
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(331), 0, 0ULL, 3) == GL2_PT_OK);
	assert(pt->dma.tlbi_pin_count == 1U && gl2_fr_ref_cnt(env->frames[332]) == 1ULL);

	/* Case A0 (Blocker 2): Merely clock-gated / unstable USB domain (ACTUAL != 0) on an
	 * already-S_READY DART MUST fail DART_REGISTER_MMIO with -EACCES while KEEPING
	 * S_READY, root TTBR pins, and queued TLBI pins intact (hardware TTBR is still live)! */
	ctx.ps_val[0] = 0x3ffU | (1U << 11); /* ACTUAL == 0xf, UNSTABLE == 1 */
	assert(gl2_pt_dma_dart_register_mmio(pt, 0, usb4_dart_pa, 0x4000ULL,
					     pt->dma.mmio[0].flags) == GL2_PT_ERR_ACCES);
	assert((pt->dma.mmio[0].state & GL2_DMA_MMIO_S_READY) != 0U);
	assert(pt->dma.ttbr_pin_count == 1U && pt->dma.tlbi_pin_count == 1U);
	assert(gl2_fr_aux_cnt(env->frames[330]) == 1U && gl2_fr_ref_cnt(env->frames[332]) == 1ULL);

	/* Case A: Re-calling DART_REGISTER_MMIO while ALREADY S_READY must NOT blindly return OK!
	 * 1) If ps_cio stably power-gated (ACTUAL == 0), reap stale pins and clear S_READY;
	 * 2) If ps_cio comes back ON after hardware reset (TCR=0, TTBR=0), re-audit purges stale pins! */
	ctx.ps_val[0] = 0x300; /* PWRGATE */
	ctx.sid0_tcr[0] = 0U;
	ctx.sid0_ttbr[0] = 0U;
	assert(gl2_pt_dma_dart_register_mmio(pt, 0, usb4_dart_pa, 0x4000ULL,
					     pt->dma.mmio[0].flags) == GL2_PT_ERR_ACCES);
	/* Stale pins were reaped even when re-register noticed gated domain */
	assert(pt->dma.ttbr_pin_count == 0U && pt->dma.tlbi_pin_count == 0U);
	assert(gl2_fr_aux_cnt(env->frames[330]) == 0U && gl2_fr_ref_cnt(env->frames[332]) == 0ULL);

	/* Power back on with PROTECT locked -> re-audit fails closed and drops S_READY! */
	ctx.ps_val[0] = 0x3ff;
	ctx.dart_locked[0] = true;
	assert(gl2_pt_dma_dart_register_mmio(pt, 0, usb4_dart_pa, 0x4000ULL,
					     pt->dma.mmio[0].flags) == GL2_PT_ERR_ACCES);
	assert(!(pt->dma.mmio[0].state & GL2_DMA_MMIO_S_READY));
	ctx.dart_locked[0] = false;
	assert(gl2_pt_dma_dart_register_mmio(pt, 0, usb4_dart_pa, 0x4000ULL,
					     pt->dma.mmio[0].flags) == GL2_PT_OK);
	assert(pt->dma.mmio[0].state & GL2_DMA_MMIO_S_READY);

	/* Case B: Surprise USB4 link-loss (ps_cio -> PWRGATE 0x300, stable) with live TTBR + TLBI pins:
	 * DART_WRITE_ENTRY + RETYPE(DART_PT -> ORDINARY) must cleanly reap stale pins with zero leaks! */
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(331), 0, mk_dart2_pte(pfn_pa(332)), 3) ==
	       GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + 0x1400, ttbr_val, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + 0x1000, 1U, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(331), 0, 0ULL, 3) == GL2_PT_OK);
	assert(pt->dma.ttbr_pin_count == 1U && pt->dma.tlbi_pin_count == 1U);

	/* Surprise hot-unplug: ps_cio drops to PWRGATE (ACTUAL == 0, UNSTABLE == 0) */
	ctx.ps_val[0] = 0x300;
	ctx.sid0_tcr[0] = 0U;
	ctx.sid0_ttbr[0] = 0U;
	/* Unlink L3 from L2 and demote BOTH L3 (331) and root L2 (330) back to ORDINARY! */
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(330), 0, 0ULL, 2) == GL2_PT_OK);
	assert(pt->dma.ttbr_pin_count == 0U && pt->dma.tlbi_pin_count == 0U);
	assert(gl2_fr_ref_cnt(env->frames[332]) == 0ULL);
	assert(gl2_pt_retype(pt, 0, pfn_pa(331), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(pt, 0, pfn_pa(330), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

	free(fdt);
	env_destroy(env);
	free(env);
}

struct sep_test_mmio {
	uint64_t mbox_pa;
	uint64_t dart_pa;
	uint64_t other_dart_pa;
	uint64_t send0_val;
	uint64_t send1_val;
	uint32_t send_writes;
	uint64_t recv0_val;
	uint64_t recv1_val;
	uint32_t recv_pops;
	uint32_t dart_tcr;
	uint32_t dart_ttbr;
	uint32_t dart_cfg20c;
	uint32_t other_tcr;
	uint32_t other_ttbr;
	uint64_t other_pmgr_ps_pa;
	uint32_t other_pmgr_ps;
	uint32_t a2i_ctrl;
	uint32_t i2a_ctrl;
};

static void sep_test_tlbi(void *opaque)
{
	(void)opaque;
	memset(g_host_mon_tlb_valid, 0, sizeof(g_host_mon_tlb_valid));
}

static void sep_test_queue_rx(struct sep_test_mmio *m, uint64_t msg0, uint32_t msg1)
{
	m->recv0_val = msg0;
	m->recv1_val = (uint64_t)msg1;
	m->i2a_ctrl &= ~(1U << 17);
}

static uint32_t sep_test_read32(uint64_t mmio_va, uint64_t pa, void *opaque)
{
	struct sep_test_mmio *m = opaque;

	(void)mmio_va;
	if (m->other_pmgr_ps_pa != 0ULL && pa == m->other_pmgr_ps_pa)
		return m->other_pmgr_ps;
	if (pa == m->mbox_pa + 0x110ULL)
		return m->a2i_ctrl;
	if (pa == m->mbox_pa + 0x114ULL)
		return m->i2a_ctrl;
	if (pa == m->mbox_pa + 0x830ULL)
		return (uint32_t)(m->recv0_val & 0xFFFFFFFFULL);
	if (pa == m->mbox_pa + 0x834ULL)
		return (uint32_t)(m->recv0_val >> 32);
	if (pa == m->mbox_pa + 0x838ULL)
		return (uint32_t)(m->recv1_val & 0xFFFFFFFFULL);
	if (pa == m->mbox_pa + 0x83CULL) {
		uint32_t hi = (uint32_t)(m->recv1_val >> 32);

		m->i2a_ctrl |= (1U << 17);
		m->recv_pops++;
		return hi;
	}
	if (pa >= m->dart_pa && pa - m->dart_pa < 0x4000ULL) {
		uint64_t off = pa - m->dart_pa;
		if (off == 0x08ULL) return 0x0202U;
		if (off == 0x0CULL) return 4U;
		if (off == 0x20CULL) return m->dart_cfg20c;
		if (off == 0x1000ULL) return m->dart_tcr;
		if (off == 0x1400ULL) return m->dart_ttbr;
		return 0U;
	}
	if (pa >= m->other_dart_pa && pa - m->other_dart_pa < 0x4000ULL) {
		uint64_t off = pa - m->other_dart_pa;
		if (off == 0x08ULL) return 0x0202U;
		if (off == 0x0CULL) return 4U;
		if (off == 0x1000ULL) return m->other_tcr;
		if (off == 0x1400ULL) return m->other_ttbr;
		return 0U;
	}
	return 0U;
}

static void sep_test_write32(uint64_t mmio_va, uint64_t pa, uint32_t val, void *opaque)
{
	struct sep_test_mmio *m = opaque;

	(void)mmio_va;
	if (pa == m->mbox_pa + 0x110ULL) {
		m->a2i_ctrl = val;
		return;
	}
	if (pa == m->mbox_pa + 0x114ULL) {
		m->i2a_ctrl = val;
		return;
	}
	if (pa >= m->dart_pa && pa - m->dart_pa < 0x4000ULL) {
		uint64_t off = pa - m->dart_pa;
		if (off == 0x20CULL) m->dart_cfg20c = val;
		else if (off == 0x1000ULL) m->dart_tcr = val;
		else if (off == 0x1400ULL) m->dart_ttbr = val;
	} else if (pa >= m->other_dart_pa && pa - m->other_dart_pa < 0x4000ULL) {
		uint64_t off = pa - m->other_dart_pa;
		if (off == 0x1000ULL) m->other_tcr = val;
		else if (off == 0x1400ULL) m->other_ttbr = val;
	}
}

static void sep_test_write64(uint64_t mmio_va, uint64_t pa, uint64_t val, void *opaque)
{
	struct sep_test_mmio *m = opaque;

	(void)mmio_va;
	if (pa == m->mbox_pa + 0x800ULL) {
		m->send0_val = val;
		m->send_writes++;
	} else if (pa == m->mbox_pa + 0x808ULL) {
		m->send1_val = val;
		m->send_writes++;
	}
}

static size_t sep_der_put_kv_str(uint8_t *dst, const char *k, const char *v)
{
	size_t kl = strlen(k), vl = strlen(v);
	size_t body = 2U + kl + 2U + vl;
	size_t p = 0U;

	dst[p++] = 0x30U;
	dst[p++] = (uint8_t)body;
	dst[p++] = 0x0CU; /* UTF8String key */
	dst[p++] = (uint8_t)kl;
	memcpy(dst + p, k, kl);
	p += kl;
	dst[p++] = 0x0CU; /* UTF8String value */
	dst[p++] = (uint8_t)vl;
	memcpy(dst + p, v, vl);
	p += vl;
	return p;
}

static size_t sep_der_put_kv_u8(uint8_t *dst, const char *k, uint8_t v)
{
	size_t kl = strlen(k);
	size_t body = 2U + kl + 3U;
	size_t p = 0U;

	dst[p++] = 0x30U;
	dst[p++] = (uint8_t)body;
	dst[p++] = 0x0CU;
	dst[p++] = (uint8_t)kl;
	memcpy(dst + p, k, kl);
	p += kl;
	dst[p++] = 0x02U;
	dst[p++] = 1U;
	dst[p++] = v;
	return p;
}

static size_t sep_der_put_kv_bytes(uint8_t *dst, const char *k, const uint8_t *v, size_t vl)
{
	size_t kl = strlen(k);
	size_t body = 2U + kl + 2U + vl;
	size_t p = 0U;

	dst[p++] = 0x30U;
	dst[p++] = (uint8_t)body;
	dst[p++] = 0x0CU;
	dst[p++] = (uint8_t)kl;
	memcpy(dst + p, k, kl);
	p += kl;
	dst[p++] = 0x04U;
	dst[p++] = (uint8_t)vl;
	memcpy(dst + p, v, vl);
	p += vl;
	return p;
}

static uint16_t sep_build_sks_perform_ool(uint8_t *stage, uint8_t seq,
					  const uint8_t *kvs, size_t kvs_len)
{
	uint8_t dict[512];
	size_t dp = 0U;

	(void)seq;
	assert(kvs_len < 126U);
	dict[dp++] = 0x31U; /* SET */
	dict[dp++] = (uint8_t)kvs_len;
	memcpy(dict + dp, kvs, kvs_len);
	dp += kvs_len;

	memset(stage, 0, 0x8000U);
	stage[0x00] = 0x50U; /* V1 header size = 0x50 */
	stage[0x14] = 0x01U; /* V1 version = 1 */
	uint32_t dlen = (uint32_t)dp;
	memcpy(stage + 0x54U + 20U, &dlen, 4U);
	memcpy(stage + 0x54U + 24U, dict, dp);
	uint32_t pad = (0U - dlen) & 3U;
	return (uint16_t)(0x54U + 24U + dlen + pad);
}

static __attribute__((noinline)) void
test_phase22_sep_mbox_tx_and_dart_sep_mediation(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	void *fdt = calloc(1, 16384);
	const uint64_t sep_base_pa = 0x395000000ULL; /* 0x8000 wrapper enclosing mbox at +0x4000 */
	const uint64_t sep_mbox_pa = 0x395004000ULL;
	const uint64_t sep_dart_pa = 0x395008000ULL;
	const uint64_t oth_dart_pa = 0x396000000ULL;
	const uint64_t sks_iova = 0x10000054000ULL; /* BIT(40) 1 TiB + L3 slots 21 and 22 */

	assert(env && fdt);
	assert(fdt_create_empty_tree(fdt, 16384) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#address-cells", 2) == 0);
	assert(fdt_setprop_u32(fdt, 0, "#size-cells", 2) == 0);

	int pmgr = fdt_add_subnode(fdt, 0, "power-management@502280000");
	assert(pmgr >= 0);
	assert(fdt_setprop_string(fdt, pmgr, "compatible", "apple,pmgr") == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#address-cells", 1) == 0);
	assert(fdt_setprop_u32(fdt, pmgr, "#size-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt, pmgr, 0x502280000ULL, 0x4000ULL);
	int ps_oth = fdt_add_subnode(fdt, pmgr, "power-controller@120");
	assert(ps_oth >= 0);
	assert(fdt_setprop_string(fdt, ps_oth, "compatible", "apple,pmgr-pwrstate") == 0);
	assert(fdt_setprop_u32(fdt, ps_oth, "phandle", 0x503U) == 0);
	assert(fdt_setprop_u32(fdt, ps_oth, "#power-domain-cells", 0) == 0);
	{
		fdt32_t ps_reg[2] = { cpu_to_fdt32(0x120U), cpu_to_fdt32(4U) };
		assert(fdt_setprop(fdt, ps_oth, "reg", ps_reg, sizeof(ps_reg)) == 0);
	}

	int d_oth = fdt_add_subnode(fdt, 0, "iommu@396000000");
	assert(d_oth >= 0);
	assert(fdt_setprop_string(fdt, d_oth, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_u32(fdt, d_oth, "power-domains", 0x503U) == 0);
	test_dma_fdt_add_reg64(fdt, d_oth, oth_dart_pa, 0x4000ULL);

	int d_sep = fdt_add_subnode(fdt, 0, "iommu@395008000");
	assert(d_sep >= 0);
	assert(fdt_setprop_string(fdt, d_sep, "compatible", "apple,t8110-dart") == 0);
	assert(fdt_setprop_u32(fdt, d_sep, "phandle", 0x501U) == 0);
	assert(fdt_setprop_u32(fdt, d_sep, "#iommu-cells", 1) == 0);
	test_dma_fdt_add_reg64(fdt, d_sep, sep_dart_pa, 0x4000ULL);
	{
		fdt32_t sprep[2] = { cpu_to_fdt32(0x80U), cpu_to_fdt32(0xa102U) };
		fdt32_t srest[2] = { cpu_to_fdt32(0x20cU), cpu_to_fdt32(0x800005f5U) };
		assert(fdt_setprop(fdt, d_sep, "apple,sleep-prepare", sprep, sizeof(sprep)) == 0);
		assert(fdt_setprop(fdt, d_sep, "apple,sleep-restore", srest, sizeof(srest)) == 0);
	}

	int mbox = fdt_add_subnode(fdt, 0, "mbox@395004000");
	assert(mbox >= 0);
	assert(fdt_setprop_string(fdt, mbox, "compatible", "apple,asc-mailbox-v4") == 0);
	assert(fdt_setprop_u32(fdt, mbox, "phandle", 0x502U) == 0);
	assert(fdt_setprop_u32(fdt, mbox, "#mbox-cells", 0) == 0);
	test_dma_fdt_add_reg64(fdt, mbox, sep_mbox_pa, 0x4000ULL);

	int sep = fdt_add_subnode(fdt, 0, "sep@395000000");
	assert(sep >= 0);
	assert(fdt_setprop(fdt, sep, "compatible", "apple,t6040-sep\0apple,sep", 26) == 0);
	test_dma_fdt_add_reg64(fdt, sep, sep_base_pa, 0x8000ULL);
	{
		fdt32_t iom[2] = { cpu_to_fdt32(0x501U), cpu_to_fdt32(0U) };
		assert(fdt_setprop(fdt, sep, "iommus", iom, sizeof(iom)) == 0);
		assert(fdt_setprop_u32(fdt, sep, "mboxes", 0x502U) == 0);
	}
	assert(fdt_pack(fdt) == 0);

	env_init_pre_activate(env);
	struct gl2_pt_state *pt = &env->pt;
	size_t total = 0, unmed = 0;
	assert(gl2_pt_dma_inventory_from_fdt(pt, fdt, NULL, NULL, &total, &unmed) == 0);
	/* oth_dart + sep_dart + sep_mbox (KIND_SEP_MBOX) + adjacent sep wrapper slice (S_RO_ONLY) = 4 */
	assert(total == 4U && unmed == 0U);
	assert(pt->dma.sep_dart_pa == sep_dart_pa && pt->dma.sep_mbox_pa == sep_mbox_pa);

	const struct gl2_pt_dma_mmio_range *r_mb = test_find_mmio_by_pa(pt, sep_mbox_pa);
	const struct gl2_pt_dma_mmio_range *r_ro = test_find_mmio_by_pa(pt, sep_base_pa);
	assert(r_mb && r_mb->kind == GL2_PT_DMA_MMIO_KIND_SEP_MBOX &&
	       r_mb->reason == GL2_DMA_INV_REASON_SEP_MBOX &&
	       !(r_mb->state & (GL2_DMA_MMIO_S_RO_ONLY | GL2_DMA_MMIO_S_UNMEDIATED)));
	assert(r_ro && r_ro->kind == GL2_PT_DMA_MMIO_KIND_SEP_MBOX &&
	       (r_ro->state & GL2_DMA_MMIO_S_RO_ONLY) &&
	       r_ro->reason == GL2_DMA_INV_REASON_RO_SEALED);

	/* Wire live SKS OOL staging (PFN 340..341, ORDINARY), shadow HW DMA buffer (PFN 342..343, MONITOR),
	 * and monitor-private SKS inspection buffer (PFN 344..345, MONITOR). */
	const uint64_t stage_pa = pfn_pa(340);
	const uint64_t hw_in_pa = pfn_pa(342);
	const uint64_t mon_in_pa = pfn_pa(344);
	assert(gl2_pt_mark_monitor_range(pt, hw_in_pa, 2ULL * GL2_PT_PAGE_SIZE) == GL2_PT_OK);
	assert(gl2_pt_mark_monitor_range(pt, mon_in_pa, 2ULL * GL2_PT_PAGE_SIZE) == GL2_PT_OK);
	pt->dma.sep_sks_stage_pa = stage_pa;
	pt->dma.sep_sks_hw_in_pa = hw_in_pa;
	pt->dma.sep_sks_mon_pa = mon_in_pa;
	pt->dma.sep_sks_in_iova = sks_iova;
	pt->dma.sep_flags |= GL2_SEP_F_SKS_OOL_LIVE;

	/* Pre-populate Stage 2's live dart-sep L2 (PFN 350) -> L3 (PFN 351) mapping sks_iova -> hw_in_pa (RO = 0x4) */
	const uint32_t l3_slot = (uint32_t)((sks_iova >> 14) & 0x7FFU);
	pfn_va(env, 350)[0] = mk_dart2_pte(pfn_pa(351));
	pfn_va(env, 351)[l3_slot] = mk_dart2_pte(hw_in_pa) | 0x4ULL;
	pfn_va(env, 351)[l3_slot + 1U] = mk_dart2_pte(hw_in_pa + GL2_PT_PAGE_SIZE) | 0x4ULL;
	env->frames[350] = gl2_fr_make(GL2_PT_FRAME_DART_PT, 2U, 1U, true, 0ULL, 1U, 0U);
	env->frames[351] = gl2_fr_make(GL2_PT_FRAME_DART_PT, 3U, 1U, false,
				       1ULL | (350ULL << 1), 2U, 0U);

	struct sep_test_mmio smmio = {
		.mbox_pa = sep_mbox_pa,
		.dart_pa = sep_dart_pa,
		.other_dart_pa = oth_dart_pa,
		.other_pmgr_ps_pa = 0x502280120ULL,
		.other_pmgr_ps = 0x0f0000ffU,
		.dart_tcr = 1U,
		.dart_ttbr = 1U | ((uint32_t)(pfn_pa(350) >> 14) << 2),
		.dart_cfg20c = 0x800005f7U,
	};
	const struct gl2_pt_host_ops shops = {
		.tlbi_all = sep_test_tlbi,
		.tlbi_local = sep_test_tlbi,
		.mmio_read32 = sep_test_read32,
		.mmio_write32 = sep_test_write32,
		.mmio_write64 = sep_test_write64,
	};

	const uint64_t va = 0xffff000000000000ULL;
	assert(gl2_pt_set_layout(pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);
	pfn_va(env, 40)[0] = mk_table_pte(pfn_pa(41));
	pfn_va(env, 41)[0] = mk_table_pte(pfn_pa(42));
	pfn_va(env, 42)[0] = mk_table_pte(pfn_pa(43));
	map_valid_monitor_window(env, 43, 10);
	/* Even a read-only EL2 mapping of sep_mbox_pa MUST be refused at ADOPT! */
	pfn_va(env, 43)[0] = mk_l3_pte(sep_mbox_pa, PTE_SLOT11_KRO);
	pfn_va(env, 43)[1] = mk_l3_pte(sep_dart_pa, PTE_SLOT11_KRO);
	pfn_va(env, 43)[2] = mk_l3_pte(oth_dart_pa, PTE_SLOT11_KRO);

	pt->host_ops = &shops;
	pt->host_opaque = &smmio;
	assert(gl2_pt_activate_and_adopt(pt, 0, pfn_pa(40),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
					 va + (10ULL << GL2_PT_PAGE_SHIFT)) == GL2_PT_ERR_ACCES);

	/* Replace slot 0 with the adjacent RO_SEALED apple,sep wrapper slice: ADOPT succeeds! */
	pfn_va(env, 43)[0] = mk_l3_pte(sep_base_pa, PTE_SLOT11_KRO);
	assert(gl2_pt_activate_and_adopt(pt, 0, pfn_pa(40),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
					 va + (10ULL << GL2_PT_PAGE_SHIFT)) == GL2_PT_OK);
	/* Post-ADOPT Stage-1 read-only mapping of sep_mbox_pa is also refused */
	assert(gl2_pt_write_entry(pt, 0, pfn_pa(43), 3,
				  mk_l3_pte(sep_mbox_pa, PTE_SLOT11_KRO), 3) == GL2_PT_ERR_ACCES);

	uint64_t feat = 0ULL;
	assert(gl2_pt_version(pt, 0, &feat) == 0x00010013LL);
	assert((feat & GL2_PT_FEAT_SEP_MBOX) != 0ULL);
	assert((feat & GL2_PT_FEAT_GXF_STICKY_LOCK) != 0ULL);

	/* Claim dart-sep and other DART */
	const uint64_t t8110_f = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT;
	assert(gl2_pt_dma_dart_register_mmio(pt, 0, sep_dart_pa, 0x4000ULL, t8110_f) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_register_mmio(pt, 0, oth_dart_pa, 0x4000ULL, t8110_f) == GL2_PT_OK);

	/* 1. dart-sep IOVA/PA pinning:
	 * - Mapping any ORDINARY PA at sks_iova on dart-sep MUST be denied;
	 * - Mapping hw_in_pa at any other IOVA on dart-sep MUST be denied;
	 * - Mapping hw_in_pa on oth_dart MUST be denied;
	 * - Mapping ORDINARY PA at non-SKS IOVA on dart-sep succeeds! */
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(351), l3_slot,
					   mk_dart2_pte(pfn_pa(360)), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(351), 0,
					   mk_dart2_pte(hw_in_pa), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(351), 0,
					   mk_dart2_pte(pfn_pa(360)), 3) == GL2_PT_OK);

	assert(gl2_pt_retype(pt, 0, pfn_pa(352), GL2_PT_FRAME_DART_PT, 2,
			     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(pt, 0, pfn_pa(353), GL2_PT_FRAME_DART_PT, 3,
			     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(352), 0,
					   mk_dart2_pte(pfn_pa(353)), 2) == GL2_PT_OK);
	/* RW (!PROT_NO_WRITE) PTE to hw_in_pa at l3_slot is forced RO (0x4) in RAM by GL2
	 * (matching Linux of_iommu_get_resv_regions() direct mappings while enforcing DART RO),
	 * and offline tree with hw_in_pa at l3_slot cannot be installed on non-SEP oth_dart TTBR! */
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(353), l3_slot,
					   mk_dart2_pte(hw_in_pa), 3) == GL2_PT_OK);
	assert((pfn_va(env, 353)[l3_slot] & 0x4ULL) != 0ULL);
	assert(gl2_pt_dma_dart_write_range(pt, 0, pfn_pa(353),
					   (uint64_t)l3_slot | (2ULL << 32),
					   mk_dart2_pte(hw_in_pa), GL2_PT_PAGE_SIZE,
					   GL2_PT_DART_RANGE_SET, NULL) == GL2_PT_OK);
	assert((pfn_va(env, 353)[l3_slot] & 0x4ULL) != 0ULL);
	assert((pfn_va(env, 353)[l3_slot + 1U] & 0x4ULL) != 0ULL);
	assert(gl2_pt_dma_dart_write_range(pt, 0, pfn_pa(353),
					   (uint64_t)(l3_slot + 1U) | (1ULL << 32),
					   0ULL, 0ULL,
					   GL2_PT_DART_RANGE_CLEAR, NULL) == GL2_PT_OK);
	uint32_t ttbr_352 = 1U | ((uint32_t)(pfn_pa(352) >> 14) << 2);
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + 2ULL * GL2_PT_PAGE_SIZE + 0x1400ULL,
					    ttbr_352, 0) == GL2_PT_ERR_ACCES);
	/* Clear l3_slot, pin 352 on oth_dart TTBR, then live edit of RO hw_in_pa onto oth_dart MUST fail! */
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(353), l3_slot, 0ULL, 3) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + 2ULL * GL2_PT_PAGE_SIZE + 0x1400ULL,
					    ttbr_352, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(353), l3_slot,
					   mk_dart2_pte(hw_in_pa) | 0x4ULL, 3) == GL2_PT_ERR_ACCES);

	/* Verify sleep-prepare STT|FLUSH_SID (0xa102) and sleep-restore kept boot config (0x800005f7) */
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + GL2_PT_PAGE_SIZE + 0x80ULL,
					    0xa102U, 0) == GL2_PT_OK);
	smmio.dart_cfg20c = 0U;
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + GL2_PT_PAGE_SIZE + 0x20cULL,
					    0xdeadbeefU, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_dart_write_mmio32(pt, 0, va + GL2_PT_PAGE_SIZE + 0x20cULL,
					    0x800005f7U, 0) == GL2_PT_OK);
	assert(smmio.dart_cfg20c == 0x800005f7U);

	/* 2. SEP_MBOX_SEND / SEP_MBOX_RECV MMIO PA & EP_CONTROL OOL_IN lock verification */
	const uint64_t mbox_send0_pa = sep_mbox_pa + 0x800ULL;
	const uint64_t mbox_recv0_pa = sep_mbox_pa + 0x830ULL;
	uint8_t attest_digest[32];
	uint8_t attest_valid = 0U;
	uint64_t rx_val = 0ULL;
	memset(attest_digest, 0, sizeof(attest_digest));

	/* Wrong offset (+0x808 / +0x838) or non-mbox PA rejected */
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, sep_mbox_pa + 0x808ULL, 0ULL, 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, sep_dart_pa + 0x800ULL, 0ULL, 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_recv(pt, 0, sep_mbox_pa + 0x838ULL, 0ULL,
					&rx_val) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_recv(pt, 0, sep_dart_pa + 0x830ULL, 0ULL,
					&rx_val) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_recv(pt, 0, mbox_recv0_pa, 1ULL,
					&rx_val) == GL2_PT_ERR_INVAL);

	/* Mediated A2I_CONTROL (+0x110) and I2A_CONTROL (+0x114) bit-0 toggle & 32-bit read */
	smmio.i2a_ctrl = 0x00020001U;
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, sep_mbox_pa + 0x114ULL, 2ULL, 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, sep_mbox_pa + 0x114ULL, 0ULL, 1ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, sep_mbox_pa + 0x114ULL, 0ULL, 0ULL,
					attest_digest, &attest_valid) == GL2_PT_OK);
	assert(smmio.i2a_ctrl == 0x00020000U);
	assert(gl2_pt_dma_sep_mbox_recv(pt, 0, sep_mbox_pa + 0x114ULL, 0ULL,
					&rx_val) == GL2_PT_OK && rx_val == 0x00020000ULL);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, sep_mbox_pa + 0x114ULL, 1ULL, 0ULL,
					attest_digest, &attest_valid) == GL2_PT_OK);
	assert(smmio.i2a_ctrl == 0x00020001U);
	/* Empty RX FIFO returns rc == GL2_PT_OK (0) without popping */
	assert(gl2_pt_dma_sep_mbox_recv(pt, 0, mbox_recv0_pa, 0ULL,
					&rx_val) == GL2_PT_OK && rx_val == 0ULL &&
	       smmio.recv_pops == 0U);

	/* EP_CONTROL (ep=0x00): OOL_IN_ADDR (ty=2) and OOL_IN_SIZE (ty=4) for param=0x12 (EP_SKS) denied */
	uint64_t ctrl_in_addr_sks = (0x02ULL << 16) | (0x12ULL << 24);
	uint64_t ctrl_in_size_sks = (0x04ULL << 16) | (0x12ULL << 24);
	uint64_t ctrl_out_addr_sks = (0x03ULL << 16) | (0x12ULL << 24);
	uint64_t ctrl_in_addr_xart = (0x02ULL << 16) | (0x13ULL << 24);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, ctrl_in_addr_sks, 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, ctrl_in_size_sks, 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(smmio.send_writes == 0U);
	/* OOL_OUT_ADDR for EP_SKS and OOL_IN_ADDR for EP_XART (0x13) allowed */
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, ctrl_out_addr_sks, 0x1111ULL,
					attest_digest, &attest_valid) == GL2_PT_OK);
	assert(smmio.send_writes == 2U && smmio.send0_val == ctrl_out_addr_sks &&
	       smmio.send1_val == 0x1111ULL);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, ctrl_in_addr_xart, 0x2222ULL,
					attest_digest, &attest_valid) == GL2_PT_OK);

	/* 3. EP_SKS (ep=0x12) PERFORM_OP (ty=0x22) + single-in-flight TX/RX gate */
	uint8_t *stage = (uint8_t *)pfn_va(env, 340);
	uint8_t *hw_in = (uint8_t *)pfn_va(env, 342);
	uint8_t kvs[256];
	size_t kp;
	uint16_t img_len;
	const uint8_t seq = 0x67U;
	#define MK_SKS_MSG0(sel_v, seq_v, len_v) \
		(0x12ULL | ((uint64_t)(sel_v) << 8) | ((uint64_t)(seq_v) << 16) | \
		 ((uint64_t)(len_v) << 48))
	#define MK_SKS_PERFORM_MSG0(len) MK_SKS_MSG0(0x22U, seq, (len))
	#define POP_SKS_REPLY(sel_v, seq_v) do { \
		sep_test_queue_rx(&smmio, MK_SKS_MSG0((sel_v) | 0x80U, (seq_v), 0U), 0x55AAU); \
		assert(gl2_pt_dma_sep_mbox_recv(pt, 0, mbox_recv0_pa, 0ULL, &rx_val) == \
		       (int64_t)(GL2_PT_SEP_RECV_POPPED | 0x55AAULL)); \
		assert(rx_val == MK_SKS_MSG0((sel_v) | 0x80U, (seq_v), 0U)); \
		assert(pt->dma.sep_sks_inflight == 0U); \
	} while (0)

	/* Reply bit (0x80) set on outgoing SKS request is refused */
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa,
					MK_SKS_MSG0(0x22U | 0x80U, seq, 0U), 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);

	/* When GL2_SEP_F_SKS_OOL_LIVE is clear, EP_SKS (including 0x22) and EP_CONTROL SKS IN_ADDR/IN_SIZE fail closed! */
	pt->dma.sep_flags &= ~GL2_SEP_F_SKS_OOL_LIVE;
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, ctrl_in_addr_sks, 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, ctrl_in_size_sks, 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(0U), 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_MSG0(0x12U, seq, 0U), 0ULL,
					attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	pt->dma.sep_flags |= GL2_SEP_F_SKS_OOL_LIVE;

	/* EP_XARM (0x13) mediated write tracking for Key::root(1) anti-rollback floor */
	pt->dma.sep_xart_store_min = 105ULL;
	pt->dma.sep_xart_store_max = 105ULL;
	pt->dma.sep_xart_kind1_min = 100ULL;
	pt->dma.sep_xart_kind1_max = 100ULL;
	assert(gl2_pt_dma_sep_xart_verify_floor(pt, 0, 101ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_xart_verify_floor(pt, 0, 106ULL) == GL2_PT_ERR_ACCES);
	/* Session write (op=0x06) advances store_min/max to 106, NOT kind1_min/max */
	sep_test_queue_rx(&smmio, 0x13ULL | (0x31ULL << 8) | (0x06ULL << 16), 0U);
	assert((gl2_pt_dma_sep_mbox_recv(pt, 0, mbox_recv0_pa, 0ULL, &rx_val) &
		GL2_PT_SEP_RECV_POPPED) != 0ULL);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, 0x13ULL | (0x31ULL << 8), 0ULL,
					attest_digest, &attest_valid) == GL2_PT_OK);
	assert(gl2_pt_dma_sep_xart_verify_floor(pt, 0, 106ULL) == GL2_PT_ERR_ACCES);
	/* Key::root(1) write (op=0x01, arg0 bit 0 == 0) + STATUS_OK advances kind1_min/max to 107 */
	sep_test_queue_rx(&smmio, 0x13ULL | (0x32ULL << 8) | (0x01ULL << 16) | (0x00ULL << 40), 0U);
	assert((gl2_pt_dma_sep_mbox_recv(pt, 0, mbox_recv0_pa, 0ULL, &rx_val) &
		GL2_PT_SEP_RECV_POPPED) != 0ULL);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, 0x13ULL | (0x32ULL << 8), 0ULL,
					attest_digest, &attest_valid) == GL2_PT_OK);
	assert(gl2_pt_dma_sep_xart_verify_floor(pt, 0, 106ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_xart_verify_floor(pt, 0, 108ULL) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_dma_sep_xart_verify_floor(pt, 0, 107ULL) == GL2_PT_OK);

	/* Forbidden ops: osko, osks, oa, osc — refused request MUST NEVER touch hw_in or arm inflight! */
	uint8_t *mon_in = (uint8_t *)pfn_va(env, 344);
	const char *bad_ops[] = { "osko", "osks", "oa", "osc" };
	memset(hw_in, 0xEE, 0x8000U);
	for (size_t i = 0; i < 4; i++) {
		kp = sep_der_put_kv_str(kvs, "o", bad_ops[i]);
		img_len = sep_build_sks_perform_ool(stage, seq, kvs, kp);
		assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
						0ULL, attest_digest, &attest_valid) ==
		       GL2_PT_ERR_ACCES);
		assert(pt->dma.sep_sks_inflight == 0U);
		for (size_t b = 0; b < 0x8000U; b++) {
			assert(hw_in[b] == 0xEEU);
			assert(mon_in[b] == 0x00U);
		}
	}

	/* Duplicate "o" key denied even if second one is benign "ogd" */
	kp = sep_der_put_kv_str(kvs, "o", "osko");
	kp += sep_der_put_kv_str(kvs + kp, "o", "ogd");
	img_len = sep_build_sks_perform_ool(stage, seq, kvs, kp);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);

	/* Trailing bytes inside image_len denied; stale bytes past image_len scrubbed to 0 in hw_in */
	kp = sep_der_put_kv_str(kvs, "o", "ogd");
	img_len = sep_build_sks_perform_ool(stage, seq, kvs, kp);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa,
					MK_SKS_PERFORM_MSG0((uint16_t)(img_len + 4U)),
					0ULL, attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);

	/* Benign ops allowed, copied into sep_sks_hw_in_pa, tail scrubbed, and single-in-flight enforced */
	const char *ok_ops[] = { "oc", "od", "ock", "oskgp", "omd", "oecd", "ogd" };
	for (size_t i = 0; i < sizeof(ok_ops) / sizeof(ok_ops[0]); i++) {
		kp = sep_der_put_kv_str(kvs, "o", ok_ops[i]);
		img_len = sep_build_sks_perform_ool(stage, seq, kvs, kp);
		stage[0x7FFF] = 0xAAU;
		memset(hw_in, 0xCC, 0x8000U);
		assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
						0ULL, attest_digest, &attest_valid) == GL2_PT_OK);
		assert(pt->dma.sep_sks_inflight == 1U);
		assert(memcmp(hw_in, stage, img_len) == 0);
		assert(hw_in[0x7FFF] == 0U);

		if (i == 0U) {
			/* Blocker #7 regression test: while PERFORM_OP is in flight, a hostile
			 * non-PERFORM_OP (e.g. 0x4d GET_CAPABILITIES) or second PERFORM_OP MUST
			 * fail with -EBUSY without overwriting a single byte of hw_in! */
			uint8_t saved_hw[512];

			memcpy(saved_hw, hw_in, img_len);
			memset(stage, 0x99, 0x8000U);
			assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa,
							MK_SKS_MSG0(0x4dU, 0x68U, 64U), 0ULL,
							attest_digest, &attest_valid) ==
			       GL2_PT_ERR_BUSY);
			assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa,
							MK_SKS_PERFORM_MSG0(img_len), 0ULL,
							attest_digest, &attest_valid) ==
			       GL2_PT_ERR_BUSY);
			assert(memcmp(hw_in, saved_hw, img_len) == 0);
			/* EP_CONTROL SLEEP (ty=0x0c) and hib_quiesce also refused while in flight */
			assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa,
							(0x08ULL << 8) | (0x0cULL << 16) |
							(0x02ULL << 24), 0ULL,
							attest_digest, &attest_valid) ==
			       GL2_PT_ERR_BUSY);
			assert(gl2_pt_dma_hib_quiesce(pt) == GL2_PT_ERR_BUSY);

			/* Non-SKS replies and mismatched sel/seq SKS replies keep inflight armed */
			sep_test_queue_rx(&smmio, 0x0000000000010800ULL, 0U);
			assert(gl2_pt_dma_sep_mbox_recv(pt, 0, mbox_recv0_pa, 0ULL, &rx_val) ==
			       (int64_t)GL2_PT_SEP_RECV_POPPED);
			assert(pt->dma.sep_sks_inflight == 1U);
			sep_test_queue_rx(&smmio, MK_SKS_MSG0(0x4dU | 0x80U, seq, 0U), 0U);
			assert(gl2_pt_dma_sep_mbox_recv(pt, 0, mbox_recv0_pa, 0ULL, &rx_val) ==
			       (int64_t)GL2_PT_SEP_RECV_POPPED);
			assert(pt->dma.sep_sks_inflight == 1U);
			sep_test_queue_rx(&smmio, MK_SKS_MSG0(0x22U | 0x80U, seq ^ 1U, 0U), 0U);
			assert(gl2_pt_dma_sep_mbox_recv(pt, 0, mbox_recv0_pa, 0ULL, &rx_val) ==
			       (int64_t)GL2_PT_SEP_RECV_POPPED);
			assert(pt->dma.sep_sks_inflight == 1U);
		}
		POP_SKS_REPLY(0x22U, seq);
		/* Matching reply scrubs hw_in to zero */
		for (size_t b = 0; b < img_len; b++)
			assert(hw_in[b] == 0U);
	}

	/* Non-PERFORM_OP selector (0x4d GET_CAPABILITIES) passes req_len bytes + tail scrub + inflight */
	memset(stage, 0x5AU, 0x8000U);
	memset(hw_in, 0xCCU, 0x8000U);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_MSG0(0x4dU, 0x69U, 88U),
					0ULL, attest_digest, &attest_valid) == GL2_PT_OK);
	assert(pt->dma.sep_sks_inflight == 1U);
	for (size_t b = 0; b < 88U; b++)
		assert(hw_in[b] == 0x5AU);
	for (size_t b = 88U; b < 0x8000U; b++)
		assert(hw_in[b] == 0U);
	POP_SKS_REPLY(0x4dU, 0x69U);

	/* oskc / oskc2: allowed iff skt == 2 (UIK) */
	kp = sep_der_put_kv_str(kvs, "o", "oskc");
	kp += sep_der_put_kv_u8(kvs + kp, "skt", 1U);
	img_len = sep_build_sks_perform_ool(stage, seq, kvs, kp);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);

	kp = sep_der_put_kv_str(kvs, "o", "oskc2");
	kp += sep_der_put_kv_u8(kvs + kp, "skt", 2U);
	img_len = sep_build_sks_perform_ool(stage, seq, kvs, kp);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_OK);
	POP_SKS_REPLY(0x22U, seq);

	/* oska: skt==2 (UIK) allowed without consuming attest_digest; skt==1 denied;
	 * skt==9 (DAK) allowed iff skg==2 (COMMITTED) && attest_valid && salt==attest_digest, ONE-SHOT
	 */
	uint8_t digest32[32];
	for (size_t i = 0; i < 32; i++)
		digest32[i] = (uint8_t)(0xA0U + i);
	memcpy(attest_digest, digest32, 32U);
	attest_valid = 1U;

	kp = sep_der_put_kv_str(kvs, "o", "oska");
	kp += sep_der_put_kv_u8(kvs + kp, "skt", 1U);
	kp += sep_der_put_kv_u8(kvs + kp, "skg", 1U);
	img_len = sep_build_sks_perform_ool(stage, seq, kvs, kp);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);

	kp = sep_der_put_kv_str(kvs, "o", "oska");
	kp += sep_der_put_kv_u8(kvs + kp, "skt", 2U);
	kp += sep_der_put_kv_u8(kvs + kp, "skg", 2U);
	img_len = sep_build_sks_perform_ool(stage, seq, kvs, kp);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_OK);
	assert(attest_valid == 1U);
	assert(memcmp(attest_digest, digest32, 32U) == 0);
	POP_SKS_REPLY(0x22U, seq);

	kp = sep_der_put_kv_str(kvs, "o", "oska");
	kp += sep_der_put_kv_u8(kvs + kp, "skt", 9U);
	kp += sep_der_put_kv_u8(kvs + kp, "skg", 2U);
	kp += sep_der_put_kv_bytes(kvs + kp, "salt", digest32, 32U);
	img_len = sep_build_sks_perform_ool(stage, seq, kvs, kp);

	/* Full A2I FIFO (BIT(16)) returns -EAGAIN without consuming one-shot attest_valid! */
	smmio.a2i_ctrl = (1U << 16);
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_ERR_AGAIN);
	assert(attest_valid == 1U && pt->dma.sep_sks_inflight == 0U);
	smmio.a2i_ctrl = 0U;

	/* Denied when attest_valid == 0 */
	memcpy(attest_digest, digest32, 32U);
	attest_valid = 0U;
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);

	/* Denied when salt differs by 1 bit */
	attest_valid = 1U;
	attest_digest[31] ^= 1U;
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	assert(attest_valid == 1U);
	memcpy(attest_digest, digest32, 32U);

	/* First call with matching digest SUCCEEDS and atomically clears attest_valid + zeroes digest */
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_OK);
	assert(attest_valid == 0U);
	for (size_t i = 0; i < 32; i++)
		assert(attest_digest[i] == 0U);
	POP_SKS_REPLY(0x22U, seq);

	/* Replay of the exact same oska frame even after reply MUST be denied! */
	assert(gl2_pt_dma_sep_mbox_send(pt, 0, mbox_send0_pa, MK_SKS_PERFORM_MSG0(img_len),
					0ULL, attest_digest, &attest_valid) == GL2_PT_ERR_ACCES);
	#undef POP_SKS_REPLY
	#undef MK_SKS_PERFORM_MSG0
	#undef MK_SKS_MSG0

	/* 4. S4 gl2_pt_dma_hib_quiesce keeps live dart-sep TCR/TTBR active while zeroing other DARTs,
	 *    refuses non-AUTO_ENABLE mid-transition or BUSY domains, and accepts AUTO_ENABLE idle (0x1400024f) */
	smmio.other_tcr = 1U;
	smmio.other_pmgr_ps = 0x0000000fU; /* target=0xf, actual=0x0 without AUTO_ENABLE */
	assert(gl2_pt_dma_hib_quiesce(pt) == GL2_PT_ERR_BUSY);
	smmio.other_pmgr_ps = 0x1400024fU | GL2_USB_PS_BUSY;
	assert(gl2_pt_dma_hib_quiesce(pt) == GL2_PT_ERR_BUSY);
	smmio.other_pmgr_ps = 0x1400024fU; /* AUTO_ENABLE + target=0xf + actual=0x4 (CLKGATE) */
	assert(gl2_pt_dma_hib_quiesce(pt) == GL2_PT_OK);
	assert(smmio.dart_tcr == 1U && smmio.dart_ttbr != 0U);
	assert(smmio.other_tcr == 0U);

	free(fdt);
	env_destroy(env);
	free(env);
}

static __attribute__((noinline)) void
test_phase21_s4_nv_seq_and_sep_rev_anti_rollback(void)
{
	struct test_env *env = calloc(1, sizeof(*env));
	assert(env != NULL);
	env_init_pre_activate(env);

	const uint64_t hmac_pa = pfn_pa(6108);
	assert(gl2_pt_mark_monitor_range(&env->pt, hmac_pa, GL2_PT_PAGE_SIZE) == GL2_PT_OK);
	env->pt.boot.mon_hib_ttbr1_pa = hmac_pa;
	gl2_pt_register_cpu(&env->pt, 0);
	assert(gl2_pt_set_layout(&env->pt, 0ULL, TEST_SPRR_EL1) == GL2_PT_OK);

	uint64_t l0 = 100, l1 = 101, l2 = 102, l3 = 103;
	uint64_t kexec_pfn = 200, data0_pfn = 201, snap0_pfn = 210, snap1_pfn = 211;
	uint64_t req_pfn = 220, desc_pfn = 221, hdr_pfn = 222;
	uint64_t pbe_list_pfn = 230, pbe_pg_pfn = 231, rng_list_pfn = 232, rng_pg_pfn = 233;
	uint64_t copy_data0_pfn = 240;
	uint64_t mon_va = 0xFFFF000000000000ULL;
	uint64_t kexec_va = mon_va + (64ULL << GL2_PT_PAGE_SHIFT);

	pfn_va(env, l0)[0] = mk_table_pte(pfn_pa(l1));
	pfn_va(env, l1)[0] = mk_table_pte(pfn_pa(l2));
	pfn_va(env, l2)[0] = mk_table_pte(pfn_pa(l3));
	map_valid_monitor_window(env, l3, 0);
	uint32_t *kexec_words = (uint32_t *)pfn_va(env, kexec_pfn);
	for (size_t i = 0; i < GL2_PT_PAGE_SIZE / 4; i++)
		kexec_words[i] = 0xD503201FU;
	pfn_va(env, l3)[64] = mk_l3_pte(pfn_pa(kexec_pfn), PTE_SLOT10_KRX);
	pfn_va(env, l3)[65] = mk_l3_pte(pfn_pa(data0_pfn), PTE_SLOT3_KRW);

	assert(gl2_pt_activate_and_adopt(&env->pt, 0, pfn_pa(l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
					 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
					 mon_va) == GL2_PT_OK);
	struct gl2_pt_arm_regs hregs = make_valid_host_regs(pfn_pa(l0), false);
	hregs.vbar_el1 = kexec_va;
	assert(gl2_pt_arm_cpu(&env->pt, 0, 0ULL, &hregs, host_arm_hw, env) == GL2_PT_OK);

	/* Stamp Boot A anti-rollback floors: nv_seq_floor = 7, sep_rev_floor = 19 */
	env->pt.nv_seq_floor = 7ULL;
	env->pt.sep_rev_floor = 19ULL;
	for (size_t i = 0; i < 16U; i++)
		env->pt.hib.os_uuid[i] = (uint8_t)(0x70U + i);
	memset(pfn_va(env, data0_pfn), 0x5CU, GL2_PT_PAGE_SIZE);

	/* Wire a hardware-frozen SEP DART_PT frame (PFN 270) and secondary CPU 1 */
	const uint64_t fdart_pfn = 270;
	env->frames[fdart_pfn] = gl2_fr_make(GL2_PT_FRAME_DART_PT, 2U, 1U, true, 0U, 0U, 0U) |
				 GL2_FR_FROZEN;
	gl2_pt_register_cpu(&env->pt, 1);
	env->pt.cpus[1].cpu_state = GL2_PT_CPU_PARKED_SLEEP;

	struct gl2_pt_hib_begin_req *breq = (struct gl2_pt_hib_begin_req *)pfn_va(env, req_pfn);
	memset(breq, 0, sizeof(*breq));
	breq->snap_page_count = 2U;
	breq->snap_pages[0] = pfn_pa(snap0_pfn);
	breq->snap_pages[1] = pfn_pa(snap1_pfn);
	uint64_t snap_bytes = 0ULL;
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL, NULL, 0U, &snap_bytes) ==
	       GL2_PT_OK);

	/* Blocker 4: PARKED_SLEEP secondary CPU 1 cannot execute ANY PT/DMA mutation,
	 * and its refused calls do NOT abort CPU 0's active hibernation snapshot! */
	assert(gl2_pt_retype(&env->pt, 1, pfn_pa(255), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_ERR_PERM);
	assert(gl2_pt_write_entry(&env->pt, 1, pfn_pa(l3), 70, 0ULL, 3) == GL2_PT_ERR_PERM);
	assert(gl2_pt_cmpxchg_entry(&env->pt, 1, pfn_pa(l3), 70, 0ULL, 0ULL, 3, NULL) ==
	       GL2_PT_ERR_PERM);
	assert(gl2_pt_write_range(&env->pt, 1, pfn_pa(l3), 70ULL | (1ULL << 32), 0ULL, 0ULL,
				  3ULL | ((uint64_t)GL2_PT_RANGE_CLEAR << GL2_PT_RANGE_MODE_SHIFT),
				  NULL) == GL2_PT_ERR_PERM);
	assert(gl2_pt_dma_retype_to_dart_pt(&env->pt, 1, pfn_pa(255), 3,
					    GL2_PT_RETYPE_DART2) == GL2_PT_ERR_PERM);
	assert(env->pt.hib.in_progress == 1U);

	/* Blocker 3a: HIBERNATE_HASH refuses frozen SEP DART_PT as orig_pa or data_pa */
	struct gl2_pt_hib_hash_entry *hdesc = (struct gl2_pt_hib_hash_entry *)pfn_va(env, desc_pfn);
	uint64_t total_hashed = 0ULL;
	hdesc[0].orig_pa = pfn_pa(fdart_pfn);
	hdesc[0].data_pa = pfn_pa(data0_pfn);
	assert(gl2_pt_hib_hash(&env->pt, 0, pfn_pa(desc_pfn), 1ULL, &total_hashed) ==
	       GL2_PT_ERR_ACCES);
	assert(env->pt.hib.in_progress == 0U);

	/* Blocker 5: Floor mutation between BEGIN and FINALIZE is refused by FINALIZE */
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL, NULL, 0U, &snap_bytes) ==
	       GL2_PT_OK);
	uint64_t saved_pfns[] = { l0, l1, l2, l3, kexec_pfn, data0_pfn, snap0_pfn, snap1_pfn };
	size_t n_saved = sizeof(saved_pfns) / sizeof(saved_pfns[0]);
	for (size_t i = 0; i < n_saved; i++) {
		hdesc[i].orig_pa = pfn_pa(saved_pfns[i]);
		hdesc[i].data_pa = pfn_pa(saved_pfns[i]);
	}
	assert(gl2_pt_hib_hash(&env->pt, 0, pfn_pa(desc_pfn), n_saved, &total_hashed) == GL2_PT_OK);
	uint8_t hib_key[32], nonce[16];
	memset(hib_key, 0x99, sizeof(hib_key));
	memset(nonce, 0x42, sizeof(nonce));
	struct gl2_pt_hib_header *hdr = (struct gl2_pt_hib_header *)pfn_va(env, hdr_pfn);
	memset(hdr, 0, sizeof(*hdr));
	hdr->target_ttbr1 = pfn_pa(l0);
	hdr->reenter_va = kexec_va;
	hdr->reserved_ttbr0 = pfn_pa(250);
	env->pt.nv_seq_floor = 8ULL; /* Mutated after BEGIN! */
	assert(gl2_pt_hib_finalize(&env->pt, 0, pfn_pa(hdr_pfn), 0ULL, hib_key, nonce) ==
	       GL2_PT_ERR_ACCES);
	assert(env->pt.hib.in_progress == 0U);
	env->pt.nv_seq_floor = 7ULL;

	/* Re-run clean BEGIN -> HASH -> FINALIZE at nv_seq_floor=7, sep_rev_floor=19 */
	assert(gl2_pt_hib_begin(&env->pt, 0, pfn_pa(req_pfn), 0ULL, NULL, 0U, &snap_bytes) ==
	       GL2_PT_OK);
	for (size_t i = 0; i < n_saved; i++) {
		hdesc[i].orig_pa = pfn_pa(saved_pfns[i]);
		hdesc[i].data_pa = pfn_pa(saved_pfns[i]);
	}
	assert(gl2_pt_hib_hash(&env->pt, 0, pfn_pa(desc_pfn), n_saved, &total_hashed) == GL2_PT_OK);
	memset(hdr, 0, sizeof(*hdr));
	hdr->target_ttbr1 = pfn_pa(l0);
	hdr->reenter_va = kexec_va;
	hdr->reserved_ttbr0 = pfn_pa(250);
	assert(gl2_pt_hib_finalize(&env->pt, 0, pfn_pa(hdr_pfn), 0ULL, hib_key, nonce) == GL2_PT_OK);
	assert(hdr->nv_seq_floor == 7ULL && hdr->sep_rev_floor == 19ULL);
	/* Penned secondary CPU 1 for restore checks */
	env->pt.hib.parked_cpu_mask = (1U << 1);

	memcpy(pfn_va(env, copy_data0_pfn), pfn_va(env, data0_pfn), GL2_PT_PAGE_SIZE);
	struct gl2_pt_hib_pbe *pbes = (struct gl2_pt_hib_pbe *)pfn_va(env, pbe_pg_pfn);
	pbes[0] = (struct gl2_pt_hib_pbe){ .dst_pa = pfn_pa(data0_pfn), .src_pa = pfn_pa(copy_data0_pfn) };
	pfn_va(env, pbe_list_pfn)[0] = pfn_pa(pbe_pg_pfn);

	struct gl2_pt_hib_range *rgs = (struct gl2_pt_hib_range *)pfn_va(env, rng_pg_pfn);
	rgs[0] = (struct gl2_pt_hib_range){ pfn_pa(l0), 4ULL };
	rgs[1] = (struct gl2_pt_hib_range){ pfn_pa(kexec_pfn), 2ULL };
	rgs[2] = (struct gl2_pt_hib_range){ pfn_pa(snap0_pfn), 2ULL };
	pfn_va(env, rng_list_pfn)[0] = pfn_pa(rng_pg_pfn);

	struct gl2_pt_hib_restore_req *rreq = (struct gl2_pt_hib_restore_req *)pfn_va(env, req_pfn);
	memset(rreq, 0, sizeof(*rreq));
	rreq->hdr = *hdr;
	rreq->pbe_pages_pa = pfn_pa(pbe_list_pfn);
	rreq->pbe_page_count = 1U;
	rreq->pbe_count = 1U;
	rreq->range_pages_pa = pfn_pa(rng_list_pfn);
	rreq->range_page_count = 1U;
	rreq->range_count = 3U;
	uint64_t caller_ctx[6] = { 0 };

	/* Attack 1: Resuming boot has newer fTPM NV counter (8 > 7) -> stale S4 replay REJECTED! */
	env->pt.nv_seq_floor = 8ULL;
	env->pt.sep_rev_floor = 19ULL;
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);

	/* Attack 2: Resuming boot has newer SEP xART revision (20 > 19) -> stale S4 replay REJECTED! */
	env->pt.nv_seq_floor = 7ULL;
	env->pt.sep_rev_floor = 20ULL;
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);

	/* Attack 3: Forging hdr.nv_seq_floor = 8 fails HMAC verification -> REJECTED! */
	env->pt.nv_seq_floor = 8ULL;
	env->pt.sep_rev_floor = 19ULL;
	rreq->hdr.nv_seq_floor = 8ULL;
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);
	rreq->hdr = *hdr;

	/* Blocker 3b: Forged PBE targeting frozen SEP DART_PT dst_pa -> REJECTED before Phase 2! */
	env->pt.nv_seq_floor = 5ULL;
	env->pt.sep_rev_floor = 18ULL;
	pbes[0].dst_pa = pfn_pa(fdart_pfn);
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);
	pbes[0].dst_pa = pfn_pa(data0_pfn);

	/* Blocker 3c: Forged range covering frozen SEP DART_PT -> REJECTED before Phase 2! */
	struct gl2_pt_hib_range saved_rg2 = rgs[2];
	rgs[2] = (struct gl2_pt_hib_range){ pfn_pa(fdart_pfn), 1ULL };
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);
	rgs[2] = saved_rg2;

	/*
	 * Blocker 3d: Saved non-empty frame colliding with a resuming-boot
	 * hardware-frozen SEP DART_PT frame is REJECTED in Phase 1, and an
	 * active NVMMU controller on the resuming boot stays registered
	 * (c->active == 1) across a refused restore so NVMMU_RESET_CTRL recovers
	 * cleanly without breaking rootfs mount!
	 */
	const uint64_t nvmmu_pa = 0x40dce8000ULL;
	env->mmio_bank_base[0] = nvmmu_pa;
	test_inv_add(&env->pt, nvmmu_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_NVMMU, 0U, false);
	env->pt.dma.inventory_sealed = 1U;
	assert(gl2_pt_retype(&env->pt, 0, pfn_pa(260), GL2_PT_FRAME_NVMMU_TCB,
			     GL2_PT_NVMMU_ROLE_TCB, 0) == GL2_PT_OK);
	assert(gl2_pt_dma_nvmmu_register_mmio(&env->pt, 0, nvmmu_pa, GL2_PT_PAGE_SIZE,
					      0ULL, 0ULL) == GL2_PT_OK);
	assert(gl2_pt_dma_nvmmu_config_queue(&env->pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_ASQ | (64ULL << 8),
					     pfn_pa(260), 0ULL) == GL2_PT_OK);

	uint64_t saved_fdart = env->frames[fdart_pfn];
	uint64_t saved_snap0_fr = env->frames[snap0_pfn];
	/* Make snap0_pfn carry ref_cnt=1 in live/saved frame? Even better, l0 is tracked PT! */
	uint64_t saved_l0_fr = env->frames[l0];
	env->frames[l0] = saved_fdart;
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);
	env->frames[l0] = saved_l0_fr;
	(void)saved_snap0_fr;

	/* Verify NVMMU controller stays registered and resettable after refused restore! */
	assert(env->pt.dma.nvmmu[0].active == 1U);
	assert(env->pt.dma.nvmmu[0].tcb_pa[0] == 0ULL);
	assert(gl2_pt_dma_nvmmu_reset_ctrl(&env->pt, 0, nvmmu_pa, 0ULL) == GL2_PT_OK);
	assert(gl2_pt_dma_nvmmu_config_queue(&env->pt, 0, nvmmu_pa,
					     GL2_PT_NVMMU_Q_ASQ | (64ULL << 8),
					     pfn_pa(260), 0ULL) == GL2_PT_OK);

	/*
	 * Cold-S4 cross-boot SEP DART_PT restore:
	 * Saving desktop boot had fdart_pfn aux_cnt == 0 (after apple_sep.ko
	 * replaced DART_TTBR(0) with Linux's own DART_PT), while resuming
	 * initramfs boot still has Stage 2's fdart_pfn pinned (aux_cnt == 1,
	 * different valid_cnt = 23) plus an extra cold-SEP frozen L3 leaf at
	 * PFN 271. Restore succeeds, reconciles fdart_pfn aux_cnt to 0 to match
	 * restored ttbr_pins[], and preserves resuming boot's frozen L2/L3 tables!
	 */
	uint64_t resume_fdart_l2 = gl2_fr_make(GL2_PT_FRAME_DART_PT, 2U, 1U, true, 0U, 2U, 1U) |
				   GL2_FR_FROZEN;
	uint64_t resume_fdart_l3 = gl2_fr_make(GL2_PT_FRAME_DART_PT, 3U, 1U, false,
					       1U | ((uint32_t)fdart_pfn << 1), 23U, 0U) |
				   GL2_FR_FROZEN;
	env->frames[fdart_pfn] = resume_fdart_l2;
	env->frames[271] = resume_fdart_l3;

	/* Valid restore when resuming boot floors are <= image floors (advances live floors to max) */
	env->pt.nv_seq_floor = 5ULL;
	env->pt.sep_rev_floor = 18ULL;
	assert(gl2_pt_hib_restore(&env->pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
				  NULL, 0U, NULL) == GL2_PT_OK);
	assert(env->pt.nv_seq_floor == 7ULL && env->pt.sep_rev_floor == 19ULL);
	assert(env->frames[fdart_pfn] == (resume_fdart_l2 & ~GL2_FR_AUX_MASK));
	assert(env->frames[271] == resume_fdart_l3);
	assert(env->pt.dma.nvmmu_count == 0U);

	env_destroy(env);
	free(env);
}

extern void gl2_hib_sha256_init(struct gl2_pt_hib_sha_state *ctx);
extern void gl2_hib_sha256_update(struct gl2_pt_hib_sha_state *ctx, const void *data, size_t len);
extern void gl2_hib_sha256_final(struct gl2_pt_hib_sha_state *ctx, uint8_t out[32]);
extern void gl2_hib_hmac_sha256(const uint8_t key[32], const void *data, size_t len,
				uint8_t out[32]);

static void test_resign_hib_hdr(struct test_env *env, struct gl2_pt_hib_header *hdr,
				const uint8_t hib_key[32], const uint8_t os_uuid[16])
{
	struct gl2_pt_hib_sha_state sha;
	uint64_t rem = hdr->snap_bytes;

	gl2_hib_sha256_init(&sha);
	for (uint32_t i = 0; i < hdr->snap_page_count && rem > 0ULL; i++) {
		size_t chunk = rem > GL2_PT_PAGE_SIZE ? GL2_PT_PAGE_SIZE : (size_t)rem;

		gl2_hib_sha256_update(&sha,
				      env->ram + (hdr->snap_pages[i] - TEST_RAM_BASE),
				      chunk);
		rem -= chunk;
	}
	gl2_hib_sha256_final(&sha, hdr->snap_sha);

	uint8_t subkey[32];

	gl2_hib_hmac_sha256(hib_key, os_uuid, 16U, subkey);
	gl2_hib_hmac_sha256(subkey, hdr, offsetof(struct gl2_pt_hib_header, tag), hdr->tag);
}

static __attribute__((noinline)) void
test_review_1018_regressions(void)
{
	/*
	 * Part A: Fix 1 (non-SEP DART1 sep_sks_hw_in_pa rejection across all TTBR
	 * slots & offline ancestor index validation) + Fix 5 (exhaustive 256-value
	 * EP_SKS selector allowlist sweep).
	 */
	{
		struct test_env *env = calloc(1, sizeof(*env));
		assert(env != NULL);
		env_init_pre_activate(env);
		struct gl2_pt_state *pt = &env->pt;

		const uint64_t sep_dart_pa = 0x241008000ULL;
		const uint64_t d1_t8020_pa = 0x235004000ULL;
		const uint64_t d1_t6000_pa = 0x235008000ULL;
		const uint64_t d1_usb4_pa  = 0x23500c000ULL;
		const uint64_t d3_t8110_pa = 0x235010000ULL;
		const uint64_t sep_mbox_pa = 0x242404000ULL;
		/* top = (sks_iova >> 36) & 0x3f = 0 -> (top & 3) == 0 */
		const uint64_t sks_iova    = 0x002010000ULL;
		const uint32_t top_idx     = (uint32_t)((sks_iova >> 36) & 0x3FU);
		const uint32_t l2_idx      = (uint32_t)((sks_iova >> 25) & 0x7FFU);
		const uint32_t exp_l3      = (uint32_t)((sks_iova >> 14) & 0x7FFU);

		test_inv_add(pt, sep_dart_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART,
			     0U, false);
		test_inv_add(pt, d1_t8020_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART,
			     0U, false);
		test_inv_add(pt, d1_t6000_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART,
			     GL2_PT_DART_MMIO_F_DART2_FMT, false);
		test_inv_add(pt, d1_usb4_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART,
			     GL2_PT_DART_MMIO_F_T8020_USB4, false);
		test_inv_add(pt, d3_t8110_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_DART,
			     GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false);
		test_inv_add(pt, sep_mbox_pa, GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_SEP_MBOX,
			     0U, false);
		pt->dma.mmio[5].reason = GL2_DMA_INV_REASON_SEP_MBOX;
		pt->dma.sep_dart_pa = sep_dart_pa;
		pt->dma.sep_mbox_pa = sep_mbox_pa;
		pt->dma.inventory_sealed = 1U;

		const uint64_t stage_pa = pfn_pa(340);
		const uint64_t hw_in_pa = pfn_pa(342);
		const uint64_t mon_in_pa = pfn_pa(344);
		assert(gl2_pt_mark_monitor_range(pt, hw_in_pa, 2ULL * GL2_PT_PAGE_SIZE) ==
		       GL2_PT_OK);
		assert(gl2_pt_mark_monitor_range(pt, mon_in_pa, 2ULL * GL2_PT_PAGE_SIZE) ==
		       GL2_PT_OK);
		pt->dma.sep_sks_stage_pa = stage_pa;
		pt->dma.sep_sks_hw_in_pa = hw_in_pa;
		pt->dma.sep_sks_mon_pa = mon_in_pa;
		pt->dma.sep_sks_in_iova = sks_iova;
		pt->dma.sep_flags |= GL2_SEP_F_MBOX_PRESENT | GL2_SEP_F_SKS_OOL_LIVE;

		env->mmio_bank_base[0] = sep_dart_pa;
		env->mmio_bank_base[1] = d1_t8020_pa;
		env->mmio_bank_base[2] = d1_t6000_pa;
		env->mmio_bank_base[3] = d1_usb4_pa;
		env->mmio_bank_base[4] = d3_t8110_pa;
		env->mmio_bank_base[5] = sep_mbox_pa;
		env->mmio_bank_regs[4][0x08 >> 2] = 0x0200U;

		const uint64_t va = 0xffff000000000000ULL;
		assert(gl2_pt_set_layout(pt, 0, TEST_SPRR_EL1) == GL2_PT_OK);
		pfn_va(env, 40)[0] = mk_table_pte(pfn_pa(41));
		pfn_va(env, 41)[0] = mk_table_pte(pfn_pa(42));
		pfn_va(env, 42)[0] = mk_table_pte(pfn_pa(43));
		map_valid_monitor_window(env, 43, 10);
		pfn_va(env, 43)[0] = mk_l3_pte(sep_dart_pa, PTE_SLOT11_KRO);
		pfn_va(env, 43)[1] = mk_l3_pte(d1_t8020_pa, PTE_SLOT11_KRO);
		pfn_va(env, 43)[2] = mk_l3_pte(d1_t6000_pa, PTE_SLOT11_KRO);
		pfn_va(env, 43)[3] = mk_l3_pte(d1_usb4_pa,  PTE_SLOT11_KRO);
		pfn_va(env, 43)[4] = mk_l3_pte(d3_t8110_pa, PTE_SLOT11_KRO);
		assert(gl2_pt_activate_and_adopt(pt, 0, pfn_pa(40),
						 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
						 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
						 va + (10ULL << GL2_PT_PAGE_SHIFT)) == GL2_PT_OK);

		assert(gl2_pt_dma_dart_register_mmio(pt, 0, sep_dart_pa, GL2_PT_PAGE_SIZE,
						     0ULL) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_register_mmio(pt, 0, d1_t8020_pa, GL2_PT_PAGE_SIZE,
						     0ULL) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_register_mmio(pt, 0, d1_t6000_pa, GL2_PT_PAGE_SIZE,
						     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_register_mmio(pt, 0, d1_usb4_pa, GL2_PT_PAGE_SIZE,
						     GL2_PT_DART_MMIO_F_T8020_USB4) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_register_mmio(pt, 0, d3_t8110_pa, GL2_PT_PAGE_SIZE,
						     GL2_PT_DART_MMIO_F_T8110 |
						     GL2_PT_DART_MMIO_F_DART2_FMT) == GL2_PT_OK);

		const uint64_t sep_va   = va + 0ULL * GL2_PT_PAGE_SIZE;
		const uint64_t t8020_va = va + 1ULL * GL2_PT_PAGE_SIZE;
		const uint64_t t6000_va = va + 2ULL * GL2_PT_PAGE_SIZE;
		const uint64_t usb4_va  = va + 3ULL * GL2_PT_PAGE_SIZE;

		/* Build DART1-fmt L2(350)->L3(351) and DART2-fmt L2(352)->L3(353) with hw_in_pa */
		assert(gl2_pt_retype(pt, 0, pfn_pa(350), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(pt, 0, pfn_pa(351), GL2_PT_FRAME_DART_PT, 3, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(350), l2_idx,
						   mk_dart1_pte(pfn_pa(351)), 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(351), exp_l3,
						   mk_dart1_pte(hw_in_pa), 3) == GL2_PT_OK);
		assert((pfn_va(env, 351)[exp_l3] & 0x80ULL) != 0ULL);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(351), exp_l3 + 1U,
						   mk_dart1_pte(hw_in_pa + GL2_PT_PAGE_SIZE),
						   3) == GL2_PT_OK);
		assert((pfn_va(env, 351)[exp_l3 + 1U] & 0x80ULL) != 0ULL);

		assert(gl2_pt_retype(pt, 0, pfn_pa(352), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(pt, 0, pfn_pa(353), GL2_PT_FRAME_DART_PT, 3,
				     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(352), l2_idx,
						   mk_dart2_pte(pfn_pa(353)), 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(353), exp_l3,
						   mk_dart2_pte(hw_in_pa) | 0x4ULL, 3) == GL2_PT_OK);

		uint32_t ttbr_d1 = (1U << 31) | (uint32_t)(pfn_pa(350) >> 12);
		uint32_t ttbr_d2 = (1U << 31) | (uint32_t)(pfn_pa(352) >> 12);

		/* Non-SEP DART1 (T8020, T6000, USB4) MUST reject across ALL 4 TTBR slots! */
		for (uint32_t slot = 0U; slot < 4U; slot++) {
			assert(gl2_pt_dma_dart_write_mmio32(pt, 0,
							    t8020_va + 0x200ULL + slot * 4ULL,
							    ttbr_d1, 0) == GL2_PT_ERR_ACCES);
			assert(gl2_pt_dma_dart_write_mmio32(pt, 0,
							    t6000_va + 0x200ULL + slot * 4ULL,
							    ttbr_d2, 0) == GL2_PT_ERR_ACCES);
			assert(gl2_pt_dma_dart_write_mmio32(pt, 0,
							    usb4_va + 0x400ULL + slot * 4ULL,
							    ttbr_d1, 0) == GL2_PT_ERR_ACCES);
		}
		/* SEP DART1: slot != (top & 3) MUST also reject aliasing; slot == (top & 3) OK! */
		for (uint32_t slot = 1U; slot < 4U; slot++) {
			assert(gl2_pt_dma_dart_write_mmio32(pt, 0,
							    sep_va + 0x200ULL + slot * 4ULL,
							    ttbr_d1, 0) == GL2_PT_ERR_ACCES);
		}
		assert(gl2_pt_dma_dart_write_mmio32(pt, 0,
						    sep_va + 0x200ULL + (top_idx & 3U) * 4ULL,
						    ttbr_d1, 0) == GL2_PT_OK);

		/* Live DART_WRITE_ENTRY & DART_WRITE_RANGE on non-SEP DART1 TTBR1 rejected! */
		assert(gl2_pt_retype(pt, 0, pfn_pa(354), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(pt, 0, pfn_pa(355), GL2_PT_FRAME_DART_PT, 3, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(354), l2_idx,
						   mk_dart1_pte(pfn_pa(355)), 2) == GL2_PT_OK);
		uint32_t ttbr_clean = (1U << 31) | (uint32_t)(pfn_pa(354) >> 12);
		assert(gl2_pt_dma_dart_write_mmio32(pt, 0, t8020_va + 0x204ULL, /* TTBR1 != 0 */
						    ttbr_clean, 0) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(355), exp_l3,
						   mk_dart1_pte(hw_in_pa) | 0x80ULL, 3) == GL2_PT_ERR_ACCES);
		uint64_t fail_idx = 0ULL;
		assert(gl2_pt_dma_dart_write_range(pt, 0, pfn_pa(355),
						   (uint64_t)exp_l3 | (2ULL << 32),
						   mk_dart1_pte(hw_in_pa) | 0x80ULL, GL2_PT_PAGE_SIZE,
						   GL2_PT_DART_RANGE_SET, &fail_idx) ==
		       GL2_PT_ERR_ACCES);

		/* Ancestor link index bypass: offline L2[l2_idx ^ 1] -> L3 or L1[top ^ 1] -> L2 */
		assert(gl2_pt_retype(pt, 0, pfn_pa(356), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(pt, 0, pfn_pa(357), GL2_PT_FRAME_DART_PT, 3,
				     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(356), l2_idx ^ 1U,
						   mk_dart2_pte(pfn_pa(357)), 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(357), exp_l3,
						   mk_dart2_pte(hw_in_pa) | 0x4ULL, 3) == GL2_PT_ERR_ACCES);

		assert(gl2_pt_retype(pt, 0, pfn_pa(358), GL2_PT_FRAME_DART_PT, 1,
				     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		assert(gl2_pt_retype(pt, 0, pfn_pa(359), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_retype(pt, 0, pfn_pa(360), GL2_PT_FRAME_DART_PT, 3,
				     GL2_PT_RETYPE_DART2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(358), top_idx ^ 1U,
						   mk_dart2_pte(pfn_pa(359)), 1) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(359), l2_idx,
						   mk_dart2_pte(pfn_pa(360)), 2) == GL2_PT_OK);
		assert(gl2_pt_dma_dart_write_entry(pt, 0, pfn_pa(360), exp_l3,
						   mk_dart2_pte(hw_in_pa) | 0x4ULL, 3) == GL2_PT_ERR_ACCES);

		/* Fix 5: Exhaustive 256-value EP_SKS (0x12) selector allowlist sweep */
		static const uint8_t allowed_sks[] = {
			0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x09,
			0x0d, 0x10, 0x18, 0x19, 0x21, 0x22, 0x23, 0x2a,
			0x2f, 0x32, 0x40, 0x41, 0x42, 0x47, 0x48, 0x4d,
		};
		bool expect_ok[256] = { false };
		for (size_t i = 0; i < sizeof(allowed_sks); i++)
			expect_ok[allowed_sks[i]] = true;
		assert(!expect_ok[0x1a]); /* Stage 2 boot-only sealed_hashes_set must be blocked */

		uint8_t *stage = (uint8_t *)pfn_va(env, 340);
		uint8_t *hw_in = (uint8_t *)pfn_va(env, 342);
		uint8_t attest_digest[32] = { 0 };
		uint8_t attest_valid = 0U;
		uint64_t rx_val = 0ULL;
		const uint64_t send0_pa = sep_mbox_pa + 0x800ULL;
		const uint64_t recv0_pa = sep_mbox_pa + 0x830ULL;
		pt->dma.mmio[5].state |= GL2_DMA_MMIO_S_MON_MAPPED | GL2_DMA_MMIO_S_READY;
		pt->dma.mmio[5].mon_va_off = 0x20000U;

		for (uint32_t sel = 0U; sel < 256U; sel++) {
			uint16_t pay_len = 32U;

			if (sel == 0x22U) {
				uint8_t kvs[64];
				size_t kp = sep_der_put_kv_str(kvs, "o", "ogd");
				pay_len = sep_build_sks_perform_ool(stage, 0x33U, kvs, kp);
			} else {
				memset(stage, 0x7BU, pay_len);
			}
			memset(hw_in, 0xEEU, 64U);
			uint64_t msg0 = 0x12ULL | ((uint64_t)sel << 8) |
					(0x33ULL << 16) | ((uint64_t)pay_len << 48);
			int64_t rc = gl2_pt_dma_sep_mbox_send(pt, 0, send0_pa, msg0, 0ULL,
							      attest_digest, &attest_valid);
			if (expect_ok[sel]) {
				assert(rc == GL2_PT_OK);
				assert(pt->dma.sep_sks_inflight == 1U);
				/* Queue matching reply in mmio_bank_regs[5] and pop */
				env->mmio_bank_regs[5][0x114 >> 2] = 0U; /* !EMPTY */
				uint64_t rep0 = 0x12ULL | ((uint64_t)(sel | 0x80U) << 8) |
						(0x33ULL << 16);
				env->mmio_bank_regs[5][0x830 >> 2] = (uint32_t)rep0;
				env->mmio_bank_regs[5][0x834 >> 2] = (uint32_t)(rep0 >> 32);
				assert((gl2_pt_dma_sep_mbox_recv(pt, 0, recv0_pa, 0ULL, &rx_val) &
					GL2_PT_SEP_RECV_POPPED) != 0);
				assert(pt->dma.sep_sks_inflight == 0U);
			} else {
				assert(rc == GL2_PT_ERR_ACCES);
				assert(pt->dma.sep_sks_inflight == 0U);
				assert(hw_in[0] == 0xEEU);
			}
		}

		/* Cross-endpoint CTL_OUT_ADDR / CTL_OUT_SIZE / CTL_IN_ADDR / EP_SHMEM overlap with sks_iova rejected! */
		{
			uint64_t sks_iova4k = sks_iova >> 12;
			/* EP_XARM (0x13) CTL_OUT_ADDR (0x03) overlapping sks_iova before OUT_SIZE -> rejected */
			uint64_t m_out_overlap = 0x00ULL | (1ULL << 8) | (0x03ULL << 16) |
						 (0x13ULL << 24) | ((sks_iova4k - 4ULL) << 32);
			assert(gl2_pt_dma_sep_mbox_send(pt, 0, send0_pa, m_out_overlap, 0ULL,
							attest_digest, &attest_valid) ==
			       GL2_PT_ERR_ACCES);
			/* Non-overlapping OUT_SIZE (0x4000) + OUT_ADDR (sks_iova - 0x4000) -> allowed,
			 * then growing OUT_SIZE to 0x8000 (which now reaches sks_iova) -> rejected! */
			uint64_t m_sz_ok = 0x00ULL | (2ULL << 8) | (0x05ULL << 16) |
					   (0x13ULL << 24) | (0x4000ULL << 32);
			uint64_t m_ad_ok = 0x00ULL | (3ULL << 8) | (0x03ULL << 16) |
					   (0x13ULL << 24) | ((sks_iova4k - 4ULL) << 32);
			uint64_t m_sz_grow = 0x00ULL | (4ULL << 8) | (0x05ULL << 16) |
					     (0x13ULL << 24) | (0x8000ULL << 32);
			assert(gl2_pt_dma_sep_mbox_send(pt, 0, send0_pa, m_sz_ok, 0ULL,
							attest_digest, &attest_valid) == GL2_PT_OK);
			assert(gl2_pt_dma_sep_mbox_send(pt, 0, send0_pa, m_ad_ok, 0ULL,
							attest_digest, &attest_valid) == GL2_PT_OK);
			assert(gl2_pt_dma_sep_mbox_send(pt, 0, send0_pa, m_sz_grow, 0ULL,
							attest_digest, &attest_valid) ==
			       GL2_PT_ERR_ACCES);
			/* EP_XARM CTL_IN_ADDR (0x02) overlapping sks_iova -> rejected */
			uint64_t m_in_overlap = 0x00ULL | (5ULL << 8) | (0x02ULL << 16) |
						(0x13ULL << 24) | (sks_iova4k << 32);
			assert(gl2_pt_dma_sep_mbox_send(pt, 0, send0_pa, m_in_overlap, 0ULL,
							attest_digest, &attest_valid) ==
			       GL2_PT_ERR_ACCES);
			/* EP_SHMEM (0xFE) overlapping sks_iova -> rejected */
			uint64_t m_shm_overlap = 0xFEULL | (0x10ULL << 16) |
						 ((sks_iova4k - 8ULL) << 32);
			assert(gl2_pt_dma_sep_mbox_send(pt, 0, send0_pa, m_shm_overlap, 0ULL,
							attest_digest, &attest_valid) ==
			       GL2_PT_ERR_ACCES);
		}

		env_destroy(env);
		free(env);
	}
	/*
	 * Part B: Fix 2 (os_uuid S4 binding & mismatch refusal) + Fix 4
	 * (hib_process_dma_snap MMIO/USB-PD mapping failures, nvmmu_slot_bytes
	 * bounds check, and cross-boot mmio_idx remapping across ttbr_pins,
	 * tlbi_pins.need_ctc, sart_pins, and nvmmu).
	 */
	{
		struct test_env *env = calloc(1, sizeof(*env));
		assert(env != NULL);
		env_init_pre_activate(env);
		struct gl2_pt_state *pt = &env->pt;

		const uint64_t hmac_pa = pfn_pa(6108);
		assert(gl2_pt_mark_monitor_range(pt, hmac_pa, 4ULL * GL2_PT_PAGE_SIZE) ==
		       GL2_PT_OK);
		pt->boot.mon_hib_ttbr1_pa = hmac_pa;
		gl2_pt_register_cpu(pt, 0);
		assert(gl2_pt_set_layout(pt, 0ULL, TEST_SPRR_EL1) == GL2_PT_OK);

		const uint64_t l0 = 100, l1 = 101, l2 = 102, l3 = 103;
		const uint64_t kexec_pfn = 200, data0_pfn = 201, droot_pfn = 202;
		const uint64_t snap0_pfn = 210, snap1_pfn = 211;
		const uint64_t req_pfn = 220, desc_pfn = 221, hdr_pfn = 222;
		const uint64_t pbe_list_pfn = 230, pbe_pg_pfn = 231;
		const uint64_t rng_list_pfn = 232, rng_pg_pfn = 233, copy_data0_pfn = 240;
		const uint64_t mon_va = 0xFFFF000000000000ULL;
		const uint64_t kexec_va = mon_va + (64ULL << GL2_PT_PAGE_SHIFT);

		pfn_va(env, l0)[0] = mk_table_pte(pfn_pa(l1));
		pfn_va(env, l1)[0] = mk_table_pte(pfn_pa(l2));
		pfn_va(env, l2)[0] = mk_table_pte(pfn_pa(l3));
		map_valid_monitor_window(env, l3, 0);
		uint32_t *kw = (uint32_t *)pfn_va(env, kexec_pfn);
		for (size_t i = 0; i < GL2_PT_PAGE_SIZE / 4; i++)
			kw[i] = 0xD503201FU;
		pfn_va(env, l3)[64] = mk_l3_pte(pfn_pa(kexec_pfn), PTE_SLOT10_KRX);
		pfn_va(env, l3)[65] = mk_l3_pte(pfn_pa(data0_pfn), PTE_SLOT3_KRW);

		assert(gl2_pt_activate_and_adopt(pt, 0, pfn_pa(l0),
						 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
						 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
						 mon_va) == GL2_PT_OK);
		struct gl2_pt_arm_regs hregs = make_valid_host_regs(pfn_pa(l0), false);
		hregs.vbar_el1 = kexec_va;
		assert(gl2_pt_arm_cpu(pt, 0, 0ULL, &hregs, host_arm_hw, env) == GL2_PT_OK);
		assert(gl2_pt_retype(pt, 0, pfn_pa(droot_pfn), GL2_PT_FRAME_DART_PT, 2,
				     GL2_PT_RETYPE_DART2 | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		/* Simulate live TTBR pin + pending CTC TLBI pin + SART driver pin + NVMMU */
		env->frames[droot_pfn] += (1ULL << GL2_FR_AUX_SHIFT);

		const uint64_t dart_pa  = 0x382f00000ULL;
		const uint64_t sart_pa  = 0x44dcc4000ULL;
		const uint64_t nvmmu_pa = 0x40dce8000ULL;
		env->mmio_bank_base[0] = dart_pa;
		env->mmio_bank_base[1] = sart_pa;
		env->mmio_bank_base[2] = nvmmu_pa;
		env->mmio_bank_base[3] = 0x502800000ULL;
		env->mmio_bank_regs[3][0x208 >> 2] = 0x0f0000ffU; /* USB PD powered */

		pt->dma.mmio_count = 3U;
		pt->dma.mmio[0] = (struct gl2_pt_dma_mmio_range){
			.pa_base = dart_pa, .size = GL2_PT_PAGE_SIZE,
			.kind = GL2_PT_DMA_MMIO_KIND_DART,
			.flags = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT,
			.state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
				 GL2_DMA_MMIO_S_MON_MAPPED | GL2_DMA_MMIO_S_HAS_CTC,
			.mon_va_off = 0x4000U, .pd_start = 0U, .pd_count = 2U,
		};
		pt->dma.usb_pd[0].firmware = 0x1U;
		pt->dma.pd_psreg_count = 2U;
		pt->dma.pd_psregs[0] = 0x502800200ULL;
		pt->dma.pd_psregs[1] = 0x502800208ULL;
		pt->dma.pd_mon_slot[1] = 5U;

		pt->dma.mmio[1] = (struct gl2_pt_dma_mmio_range){
			.pa_base = sart_pa, .size = GL2_PT_PAGE_SIZE,
			.kind = GL2_PT_DMA_MMIO_KIND_SART,
			.flags = GL2_PT_SART_MMIO_F_V4,
			.state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
				 GL2_DMA_MMIO_S_SART_SNAP | GL2_DMA_MMIO_S_MON_MAPPED,
			.mon_va_off = 0x8000U,
		};
		pt->dma.mmio[2] = (struct gl2_pt_dma_mmio_range){
			.pa_base = nvmmu_pa, .size = GL2_PT_PAGE_SIZE,
			.kind = GL2_PT_DMA_MMIO_KIND_NVMMU,
			.state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
				 GL2_DMA_MMIO_S_MON_MAPPED,
			.mon_va_off = 0xC000U,
		};
		pt->dma.ttbr_pin_count = 1U;
		pt->dma.ttbr_pins[0] = GL2_TTBR_PIN_USED |
				       (0ULL << GL2_TTBR_PIN_IDX_SHIFT) |
				       (0x1400ULL << GL2_TTBR_PIN_OFF_SHIFT) |
				       (droot_pfn << GL2_TTBR_PIN_PFN_SHIFT);
		pt->dma.tlbi_pin_count = 1U;
		pt->dma.tlbi_pins[0].pfn_and_kind = (uint32_t)pfn_pa(250) >> GL2_PT_PAGE_SHIFT;
		pt->dma.tlbi_pins[0].count = 1U;
		pt->dma.tlbi_pins[0].need_ctc[0] = (1ULL << 0); /* mmio_idx 0 */
		env->frames[250] = gl2_fr_with_ref_cnt(env->frames[250], 1ULL);

		pt->dma.sart_pin_count = 2U;
		pt->dma.sart_pins[0] = (struct gl2_pt_dma_sart_pin){
			.pa_start = pfn_pa(280), .size = GL2_PT_PAGE_SIZE,
			.mmio_idx = 1U, .entry_idx = 0U,
			.flags = GL2_SART_PIN_BOOT | GL2_SART_PIN_ACTIVE,
		};
		pt->dma.sart_pins[1] = (struct gl2_pt_dma_sart_pin){
			.pa_start = pfn_pa(281), .size = GL2_PT_PAGE_SIZE,
			.mmio_idx = 1U, .entry_idx = 1U,
			.flags = GL2_SART_PIN_ACTIVE,
		};
		pt->dma.nvmmu_status_count = 1U;
		pt->dma.nvmmu_inv_status[0].nvmmu_pa = nvmmu_pa;
		pt->dma.nvmmu_inv_status[0].status_pa = 0x44dcc0000ULL;
		pt->dma.nvmmu_count = 1U;
		pt->dma.nvmmu[0].mmio_idx = 2U;
		pt->dma.nvmmu[0].active = 1U;
		pt->dma.nvmmu[0].num_tcbs = 64U;
		pt->dma.nvmmu[0].has_status = 1U;
		pt->dma.nvmmu[0].status_pa = 0x44dcc0000ULL;
		pt->dma.nvmmu[0].status_mon_va_off = 0x10000U;

		const uint8_t uuid_a[16] = {
			0xa1, 0xb2, 0xc3, 0xd4, 0xe5, 0xf6, 0x07, 0x18,
			0x29, 0x3a, 0x4b, 0x5c, 0x6d, 0x7e, 0x8f, 0x90,
		};
		const uint8_t uuid_b[16] = {
			0xa1, 0xb2, 0xc3, 0xd4, 0xe5, 0xf6, 0x07, 0x18,
			0x29, 0x3a, 0x4b, 0x5c, 0x6d, 0x7e, 0x8f, 0x91,
		};
		memcpy(pt->hib.os_uuid, uuid_a, 16U);
		memset(pfn_va(env, data0_pfn), 0x6BU, GL2_PT_PAGE_SIZE);

		struct gl2_pt_hib_begin_req *breq =
			(struct gl2_pt_hib_begin_req *)pfn_va(env, req_pfn);
		memset(breq, 0, sizeof(*breq));
		breq->snap_page_count = 2U;
		breq->snap_pages[0] = pfn_pa(snap0_pfn);
		breq->snap_pages[1] = pfn_pa(snap1_pfn);
		uint64_t snap_bytes = 0ULL;
		assert(gl2_pt_hib_begin(pt, 0, pfn_pa(req_pfn), 0ULL, NULL, 0U, &snap_bytes) ==
		       GL2_PT_OK);

		uint64_t saved_pfns[] = {
			l0, l1, l2, l3, kexec_pfn, data0_pfn, droot_pfn, snap0_pfn, snap1_pfn,
		};
		size_t n_saved = sizeof(saved_pfns) / sizeof(saved_pfns[0]);
		struct gl2_pt_hib_hash_entry *hdesc =
			(struct gl2_pt_hib_hash_entry *)pfn_va(env, desc_pfn);
		for (size_t i = 0; i < n_saved; i++) {
			hdesc[i].orig_pa = pfn_pa(saved_pfns[i]);
			hdesc[i].data_pa = pfn_pa(saved_pfns[i]);
		}
		uint64_t total_hashed = 0ULL;
		assert(gl2_pt_hib_hash(pt, 0, pfn_pa(desc_pfn), n_saved, &total_hashed) ==
		       GL2_PT_OK);

		uint8_t hib_key[32], nonce[16];
		memset(hib_key, 0x51, sizeof(hib_key));
		memset(nonce, 0x22, sizeof(nonce));
		struct gl2_pt_hib_header *hdr = (struct gl2_pt_hib_header *)pfn_va(env, hdr_pfn);
		memset(hdr, 0, sizeof(*hdr));
		hdr->target_ttbr1 = pfn_pa(l0);
		hdr->reenter_va = kexec_va;
		assert(gl2_pt_hib_finalize(pt, 0, pfn_pa(hdr_pfn), 0ULL, hib_key, nonce) ==
		       GL2_PT_OK);
		struct gl2_pt_hib_header orig_hdr = *hdr;

		memcpy(pfn_va(env, copy_data0_pfn), pfn_va(env, data0_pfn), GL2_PT_PAGE_SIZE);
		memset(pfn_va(env, data0_pfn), 0xEE, GL2_PT_PAGE_SIZE);
		struct gl2_pt_hib_pbe *pbes = (struct gl2_pt_hib_pbe *)pfn_va(env, pbe_pg_pfn);
		pbes[0] = (struct gl2_pt_hib_pbe){ pfn_pa(data0_pfn), pfn_pa(copy_data0_pfn) };
		pfn_va(env, pbe_list_pfn)[0] = pfn_pa(pbe_pg_pfn);
		struct gl2_pt_hib_range *rgs = (struct gl2_pt_hib_range *)pfn_va(env, rng_pg_pfn);
		rgs[0] = (struct gl2_pt_hib_range){ pfn_pa(l0), 4ULL };
		rgs[1] = (struct gl2_pt_hib_range){ pfn_pa(kexec_pfn), 3ULL };
		rgs[2] = (struct gl2_pt_hib_range){ pfn_pa(snap0_pfn), 2ULL };
		pfn_va(env, rng_list_pfn)[0] = pfn_pa(rng_pg_pfn);

		struct gl2_pt_hib_restore_req *rreq =
			(struct gl2_pt_hib_restore_req *)pfn_va(env, req_pfn);
		memset(rreq, 0, sizeof(*rreq));
		rreq->hdr = orig_hdr;
		rreq->pbe_pages_pa = pfn_pa(pbe_list_pfn);
		rreq->pbe_page_count = 1U;
		rreq->pbe_count = 1U;
		rreq->range_pages_pa = pfn_pa(rng_list_pfn);
		rreq->range_page_count = 1U;
		rreq->range_count = 3U;
		uint64_t caller_ctx[6] = { 0 };

		/* Fix 5a: All-zero os_uuid refused by BEGIN and RESTORE (-EOPNOTSUPP) */
		memset(pt->hib.os_uuid, 0, 16U);
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_ERR_OPNOTSUPP);
		assert(gl2_pt_hib_begin(pt, 0, pfn_pa(req_pfn), 0ULL, NULL, 0U, &snap_bytes) ==
		       GL2_PT_ERR_OPNOTSUPP);

		/* Fix 2a: Resuming boot with uuid_b rejects at header HMAC in Phase 1 */
		memcpy(pt->hib.os_uuid, uuid_b, 16U);
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);
		assert(memcmp(pt->hib.os_uuid, uuid_b, 16U) == 0);
		assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEEU);

		/* Fix 2b: Even with header re-MACed for uuid_b, hs.os_uuid check in Phase 1 rejects */
		rreq->hdr = orig_hdr;
		test_resign_hib_hdr(env, &rreq->hdr, hib_key, uuid_b);
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);
		assert(memcmp(pt->hib.os_uuid, uuid_b, 16U) == 0);
		assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEEU);

		memcpy(pt->hib.os_uuid, uuid_a, 16U);
		rreq->hdr = orig_hdr;

		/*
		 * Permute Boot B MMIO table:
		 *   Boot A: [0]=DART, [1]=SART, [2]=NVMMU
		 *   Boot B: [0]=SART, [1]=NVMMU, [2]=DART
		 */
		pt->dma.mmio[0] = (struct gl2_pt_dma_mmio_range){
			.pa_base = sart_pa, .size = GL2_PT_PAGE_SIZE,
			.kind = GL2_PT_DMA_MMIO_KIND_SART,
			.flags = GL2_PT_SART_MMIO_F_V4,
			.state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
				 GL2_DMA_MMIO_S_SART_SNAP | GL2_DMA_MMIO_S_MON_MAPPED,
			.mon_va_off = 0x8000U,
		};
		pt->dma.mmio[1] = (struct gl2_pt_dma_mmio_range){
			.pa_base = nvmmu_pa, .size = GL2_PT_PAGE_SIZE,
			.kind = GL2_PT_DMA_MMIO_KIND_NVMMU,
			.state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_MON_MAPPED,
			.mon_va_off = 0xC000U,
		};
		pt->dma.mmio[2] = (struct gl2_pt_dma_mmio_range){
			.pa_base = dart_pa, .size = GL2_PT_PAGE_SIZE,
			.kind = GL2_PT_DMA_MMIO_KIND_DART,
			.flags = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT,
			.state = GL2_DMA_MMIO_S_BOOT_INV, /* unmapped on Boot B! */
			.mon_va_off = 0U, .pd_start = 0U, .pd_count = 2U,
		};
		memset(pt->dma.usb_pd, 0, sizeof(pt->dma.usb_pd));
		pt->dma.usb_pd[2].firmware = 0x1U;
		pt->dma.pd_mon_slot[0] = 0U;
		pt->dma.pd_mon_slot[1] = 0U;
		pt->dma.nvmmu_count = 0U;
		memset(pt->dma.sart_pins, 0, sizeof(pt->dma.sart_pins));
		pt->dma.sart_pin_count = 1U;
		pt->dma.sart_pins[0] = (struct gl2_pt_dma_sart_pin){
			.pa_start = pfn_pa(290), .size = GL2_PT_PAGE_SIZE,
			.mmio_idx = 0U, /* SART is now slot 0 on Boot B! */
			.entry_idx = 0U,
			.flags = GL2_SART_PIN_BOOT | GL2_SART_PIN_ACTIVE,
		};

		/* Fix 4a: gl2_pt_dma_hib_map_mmio failure fails cleanly without setting S_READY */
		pt->dma.mon_mmio_next_slot = GL2_PT_MON_MMIO_SLOTS;
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_ERR_OVERFLOW);
		assert((pt->dma.mmio[2].state & GL2_DMA_MMIO_S_READY) == 0U);
		assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEEU);

		/* Fix 4b: gl2_pt_dma_hib_map_usb_pd failure propagates cleanly */
		pt->dma.mmio[2].state |= GL2_DMA_MMIO_S_MON_MAPPED;
		pt->dma.mmio[2].mon_va_off = 0x4000U;
		pt->dma.mon_mmio_next_slot = GL2_PT_MON_MMIO_SLOTS;
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_ERR_OVERFLOW);
		assert((pt->dma.mmio[2].state & GL2_DMA_MMIO_S_READY) == 0U);
		pt->dma.mmio[2].state &= ~GL2_DMA_MMIO_S_MON_MAPPED;
		pt->dma.mmio[2].mon_va_off = 0U;
		pt->dma.mon_mmio_next_slot = 16U;

		/* Fix 4c: nvmmu_slot_bytes > s->limit - s->pos truncated stream bounds check */
		{
			const size_t nv_bytes = sizeof(pt->dma.nvmmu[0].slots) +
						sizeof(pt->dma.nvmmu[0].slot_prp1) +
						sizeof(pt->dma.nvmmu[0].slot_prp2);
			const size_t pins_uat_tail = 8U + sizeof(pt->dma.ttbr_pins) +
						     sizeof(pt->dma.tlbi_pins) +
						     sizeof(pt->dma.sart_pins) +
						     (offsetof(struct gl2_pt_dma_uat_state, inv_base) -
						      offsetof(struct gl2_pt_dma_uat_state, ttbat_pa)) +
						     sizeof(uint32_t) +
						     (offsetof(struct gl2_pt_dma_uat_state, scan_fail) -
						      offsetof(struct gl2_pt_dma_uat_state, res_count)) +
						     sizeof(uint32_t);
			rreq->hdr = orig_hdr;
			assert(rreq->hdr.snap_bytes > pins_uat_tail + 16U &&
			       nv_bytes > 16U);
			/* Truncate snap_bytes mid-way inside nvmmu_slot_bytes! */
			rreq->hdr.snap_bytes -= (pins_uat_tail + 16U);
			test_resign_hib_hdr(env, &rreq->hdr, hib_key, uuid_a);
			assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key,
						  caller_ctx, NULL, 0U, NULL) ==
			       GL2_PT_ERR_INVAL);
			assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEEU);
			rreq->hdr = orig_hdr;
		}

		/* Fix 4d: Kind mismatch on Boot B slot (DART PA registered as SART) -> -EACCES */
		pt->dma.mmio[2].kind = GL2_PT_DMA_MMIO_KIND_SART;
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);
		assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEEU);
		pt->dma.mmio[2].kind = GL2_PT_DMA_MMIO_KIND_DART;

		/* Fix 8: SART pin overflow (boot_cnt == MAX_DMA_SART_PINS + 1 snapshot pin) caught in Phase 1! */
		for (uint32_t si = 0; si < GL2_PT_MAX_DMA_SART_PINS; si++) {
			pt->dma.sart_pins[si] = (struct gl2_pt_dma_sart_pin){
				.pa_start = pfn_pa(290), .size = GL2_PT_PAGE_SIZE,
				.mmio_idx = 0U, .entry_idx = (uint8_t)(10U + si),
				.flags = GL2_SART_PIN_BOOT | GL2_SART_PIN_ACTIVE,
			};
		}
		pt->dma.sart_pin_count = GL2_PT_MAX_DMA_SART_PINS;
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_ERR_OVERFLOW);
		assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEEU);
		memset(pt->dma.sart_pins, 0, sizeof(pt->dma.sart_pins));
		pt->dma.sart_pin_count = 1U;
		pt->dma.sart_pins[0] = (struct gl2_pt_dma_sart_pin){
			.pa_start = pfn_pa(290), .size = GL2_PT_PAGE_SIZE,
			.mmio_idx = 0U, .entry_idx = 0U,
			.flags = GL2_SART_PIN_BOOT | GL2_SART_PIN_ACTIVE,
		};

		/* Fix 1: Aborted gl2_pt_dma_hib_quiesce() on unstable power domain leaves live DART root pinned! */
		{
			const uint64_t live_root_pfn = 260U;
			struct dma_mmio_ctx qctx = {
				.ps_pa = { 0x502800200ULL, 0x502800208ULL },
				.ps_val = { 0xffU, 0x0fU },
			};
			const struct gl2_pt_host_ops qhops = {
				.mmio_read32 = dma_host_mmio_read32,
				.mmio_write32 = dma_host_mmio_write32,
				.tlbi_all = dma_host_tlbi_all,
			};
			const struct gl2_pt_host_ops *prev_ops = pt->host_ops;
			void *prev_opq = pt->host_opaque;

			pt->host_ops = &qhops;
			pt->host_opaque = &qctx;
			pt->dma.mmio[2].state |= GL2_DMA_MMIO_S_READY | GL2_DMA_MMIO_S_MON_MAPPED;
			pt->dma.mmio[2].mon_va_off = 0x4000U;
			pt->dma.mmio[2].pd_start = 0U;
			pt->dma.mmio[2].pd_count = 1U;
			pt->dma.mmio[3] = (struct gl2_pt_dma_mmio_range){
				.pa_base = 0x392f00000ULL, .size = GL2_PT_PAGE_SIZE,
				.kind = GL2_PT_DMA_MMIO_KIND_DART,
				.flags = GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT,
				.state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
					 GL2_DMA_MMIO_S_MON_MAPPED,
				.mon_va_off = 0x10000U, .pd_start = 1U, .pd_count = 1U,
			};
			pt->dma.mmio_count = 4U;
			pt->dma.pd_psreg_count = 2U;
			pt->dma.pd_psregs[0] = 0x502800200ULL;
			pt->dma.pd_psregs[1] = 0x502800208ULL;
			memset(pt->dma.usb_pd, 0, sizeof(pt->dma.usb_pd));
			pt->dma.usb_pd[2].always_on = 1U;
			pt->dma.usb_pd[3].always_on = 1U;
			pt->dma.pd_mon_slot[0] = 5U;
			pt->dma.pd_mon_slot[1] = 6U;
			pt->dma.ttbr_pins[0] = GL2_TTBR_PIN_USED | (2ULL << GL2_TTBR_PIN_IDX_SHIFT) |
					       (live_root_pfn << GL2_TTBR_PIN_PFN_SHIFT);
			pt->dma.ttbr_pins[1] = GL2_TTBR_PIN_USED | (3ULL << GL2_TTBR_PIN_IDX_SHIFT) |
					       (live_root_pfn << GL2_TTBR_PIN_PFN_SHIFT);
			env->frames[live_root_pfn] = gl2_fr_make(GL2_PT_FRAME_DART_PT, 1U, 1U,
								 true, 0U, 0U, 2U);
			pt->dma.ttbr_pin_count = 2U;

			assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
						  NULL, 0U, NULL) == GL2_PT_ERR_BUSY);
			/* Earlier pin [0] MUST remain pinned (aux_cnt == 2, ttbr_pins[0] intact)! */
			assert(gl2_fr_aux_cnt(env->frames[live_root_pfn]) == 2U);
			assert((pt->dma.ttbr_pins[0] & GL2_TTBR_PIN_USED) != 0ULL);
			assert(pt->dma.ttbr_pin_count == 2U);
			/* Cannot RETYPE live_root_pfn to ORDINARY while still pinned! */
			assert(gl2_pt_retype(pt, 0, pfn_pa(live_root_pfn),
					     GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_ERR_BUSY);

			/* Clean up mock live pins before Fix 4e */
			pt->host_ops = prev_ops;
			pt->host_opaque = prev_opq;
			pt->dma.ttbr_pins[0] = 0ULL;
			pt->dma.ttbr_pins[1] = 0ULL;
			pt->dma.ttbr_pin_count = 0U;
			env->frames[live_root_pfn] = 0ULL;
			pt->dma.mmio_count = 3U;
			memset(pt->dma.usb_pd, 0, sizeof(pt->dma.usb_pd));
			pt->dma.usb_pd[2].firmware = 0x1U;
			pt->dma.pd_mon_slot[0] = 0U;
			pt->dma.pd_mon_slot[1] = 0U;
			pt->dma.mmio[2].pd_start = 0U;
			pt->dma.mmio[2].pd_count = 2U;
			pt->dma.mmio[2].state = GL2_DMA_MMIO_S_BOOT_INV;
			pt->dma.mmio[2].mon_va_off = 0U;
			pt->dma.mon_mmio_next_slot = 16U;
		}

		/* Active NVMMU missing from resuming inventory MUST fail Phase 1 with GL2_PT_ERR_ACCES! */
		{
			struct gl2_pt_dma_mmio_range saved_nvmmu = pt->dma.mmio[1];
			pt->dma.mmio[1] = pt->dma.mmio[2];
			pt->dma.mmio_count = 2U;
			assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
						  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);
			/* Phase 1 failed before Phase 2 memory overwrite */
			assert(((uint8_t *)pfn_va(env, data0_pfn))[0] != 0x6BU);
			pt->dma.mmio[2] = pt->dma.mmio[1];
			pt->dma.mmio[1] = saved_nvmmu;
			pt->dma.mmio_count = 3U;
		}

		/* Fix 4e: Valid permuted Boot B restore remaps ttbr_pins, tlbi_pins, sart_pins, nvmmu! */
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_OK);
		assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0x6BU);
		assert((pt->dma.mmio[2].state & (GL2_DMA_MMIO_S_READY |
						 GL2_DMA_MMIO_S_MON_MAPPED)) ==
		       (GL2_DMA_MMIO_S_READY | GL2_DMA_MMIO_S_MON_MAPPED));
		assert(pt->dma.pd_mon_slot[1] != 0U);
		/* TTBR pin remapped from Boot A mmio_idx 0 -> Boot B mmio_idx 2 */
		assert(((pt->dma.ttbr_pins[0] & GL2_TTBR_PIN_IDX_MASK) >>
			GL2_TTBR_PIN_IDX_SHIFT) == 2ULL);
		/* TLBI pin need_ctc remapped from bit 0 -> bit 2 */
		assert(pt->dma.tlbi_pins[0].need_ctc[0] == (1ULL << 2));
		/* NVMMU controller remapped from Boot A mmio_idx 2 -> Boot B mmio_idx 1 */
		assert(pt->dma.nvmmu_count == 1U && pt->dma.nvmmu[0].mmio_idx == 1U &&
		       pt->dma.nvmmu[0].has_status == 1U &&
		       pt->dma.nvmmu[0].status_mon_va_off != 0U);
		/* SART boot pin (entry 0) + remapped driver pin (entry 1) both point to mmio_idx 0 */
		assert(pt->dma.sart_pin_count == 2U);
		assert((pt->dma.sart_pins[0].flags & GL2_SART_PIN_BOOT) &&
		       pt->dma.sart_pins[0].mmio_idx == 0U &&
		       pt->dma.sart_pins[0].pa_start == pfn_pa(290));
		assert(pt->dma.sart_pins[1].flags == GL2_SART_PIN_ACTIVE &&
		       pt->dma.sart_pins[1].mmio_idx == 0U &&
		       pt->dma.sart_pins[1].entry_idx == 1U &&
		       pt->dma.sart_pins[1].pa_start == pfn_pa(281));

		env_destroy(env);
		free(env);
	}
	/*
	 * Part C: Review 6584127357 regressions:
	 *   1. GL2_FR_UAT_RESERVED rejected as orig_pa in gl2_pt_hib_hash() and
	 *      dst_pa in gl2_pt_hib_restore(), u->mon_slots zeroed + child ref
	 *      released by gl2_pt_dma_hib_quiesce(), and Boot A snapshot
	 *      mon_slots/ttbat_pins unpinned cleanly across gl2_pt_hib_restore().
	 *   2. dart-sep (GL2_SEP_F_SKS_OOL_LIVE): Boot B live frozen dart-sep pin
	 *      P_B preserved in ttbr_pins[] with aux_cnt == 1 while Boot A
	 *      non-frozen dart-sep pin P_A is stripped and its aux_cnt -> 0.
	 *   3. gl2_pt_arm_cpu() aborts in-progress hibernation snapshot, and
	 *      gl2_pt_hib_finalize() returns GL2_PT_ERR_BUSY (and aborts) if a
	 *      secondary CPU transitions back to GL2_PT_CPU_ARMED before finalize.
	 */
	{
		struct test_env *env = calloc(1, sizeof(*env));
		assert(env != NULL);
		env_init_pre_activate(env);
		struct gl2_pt_state *pt = &env->pt;

		const uint64_t hmac_pa = pfn_pa(6108);
		assert(gl2_pt_mark_monitor_range(pt, hmac_pa, 4ULL * GL2_PT_PAGE_SIZE) ==
		       GL2_PT_OK);
		pt->boot.mon_hib_ttbr1_pa = hmac_pa;
		gl2_pt_register_cpu(pt, 0);
		gl2_pt_register_cpu(pt, 1);
		pt->parked_cpu_mask = 1U << 1;
		assert(gl2_pt_set_layout(pt, 0ULL, TEST_SPRR_EL1) == GL2_PT_OK);

		const uint64_t l0 = 100, l1 = 101, l2 = 102, l3 = 103;
		const uint64_t kexec_pfn = 200, data0_pfn = 201;
		const uint64_t snap0_pfn = 210, snap1_pfn = 211;
		const uint64_t req_pfn = 220, desc_pfn = 221, hdr_pfn = 222;
		const uint64_t pbe_list_pfn = 230, pbe_pg_pfn = 231;
		const uint64_t rng_list_pfn = 232, rng_pg_pfn = 233, copy_data0_pfn = 240;
		const uint64_t uat_res_pfn = 300, uat_ttbat_pfn = 301;
		const uint64_t uat_child_a = 302, uat_root_a = 303, sep_root_a = 304;
		const uint64_t uat_child_b = 305, uat_root_b = 306, sep_root_b = 307;
		const uint64_t mon_va = 0xFFFF000000000000ULL;
		const uint64_t kexec_va = mon_va + (64ULL << GL2_PT_PAGE_SHIFT);
		const uint64_t sep_dart_pa = 0x241008000ULL;

		pfn_va(env, l0)[0] = mk_table_pte(pfn_pa(l1));
		pfn_va(env, l1)[0] = mk_table_pte(pfn_pa(l2));
		pfn_va(env, l2)[0] = mk_table_pte(pfn_pa(l3));
		map_valid_monitor_window(env, l3, 0);
		uint32_t *kw = (uint32_t *)pfn_va(env, kexec_pfn);
		for (size_t i = 0; i < GL2_PT_PAGE_SIZE / 4; i++)
			kw[i] = 0xD503201FU;
		pfn_va(env, l3)[64] = mk_l3_pte(pfn_pa(kexec_pfn), PTE_SLOT10_KRX);
		pfn_va(env, l3)[65] = mk_l3_pte(pfn_pa(data0_pfn), PTE_SLOT3_KRW);

		assert(gl2_pt_activate_and_adopt(pt, 0, pfn_pa(l0),
						 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
						 GL2_PT_ADOPT_ALLOW_MONITOR_GL,
						 mon_va) == GL2_PT_OK);
		struct gl2_pt_arm_regs hregs = make_valid_host_regs(pfn_pa(l0), false);
		hregs.vbar_el1 = kexec_va;
		assert(gl2_pt_arm_cpu(pt, 0, 0ULL, &hregs, host_arm_hw, env) == GL2_PT_OK);

		const uint8_t uuid_a[16] = {
			0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
			0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x01,
		};
		uint8_t hib_key[32], nonce[16];
		memset(hib_key, 0x42, sizeof(hib_key));
		memset(nonce, 0x37, sizeof(nonce));
		memcpy(pt->hib.os_uuid, uuid_a, 16U);
		memset(pfn_va(env, data0_pfn), 0x5AU, GL2_PT_PAGE_SIZE);

		struct gl2_pt_hib_begin_req *breq =
			(struct gl2_pt_hib_begin_req *)pfn_va(env, req_pfn);
		memset(breq, 0, sizeof(*breq));
		breq->snap_page_count = 2U;
		breq->snap_pages[0] = pfn_pa(snap0_pfn);
		breq->snap_pages[1] = pfn_pa(snap1_pfn);
		uint64_t snap_bytes = 0ULL;

		/*
		 * (3) gl2_pt_arm_cpu() on secondary CPU 1 aborts an in-progress
		 * hibernation snapshot, and gl2_pt_hib_finalize() returns
		 * GL2_PT_ERR_BUSY (and aborts) if CPU 1 returns to ARMED.
		 */
		assert(gl2_pt_hib_begin(pt, 0, pfn_pa(req_pfn), 0ULL, NULL, 0U, &snap_bytes) ==
		       GL2_PT_OK);
		assert(pt->hib.in_progress == 1U);
		assert(gl2_pt_arm_cpu(pt, 1, 0ULL, &hregs, host_arm_hw, env) == GL2_PT_OK);
		assert(pt->hib.in_progress == 0U);

		assert(gl2_pt_prepare_sleep(pt, 1, 0ULL) == GL2_PT_OK);
		assert(gl2_pt_hib_begin(pt, 0, pfn_pa(req_pfn), 0ULL, NULL, 0U, &snap_bytes) ==
		       GL2_PT_OK);
		assert(pt->hib.in_progress == 1U);
		pt->cpus[1].cpu_state = GL2_PT_CPU_ARMED;
		pt->armed_cpu_mask |= (1U << 1);
		assert(gl2_pt_hib_finalize(pt, 0, pfn_pa(hdr_pfn), 0ULL, hib_key, nonce) ==
		       GL2_PT_ERR_BUSY);
		assert(pt->hib.in_progress == 0U);
		pt->cpus[1].cpu_state = GL2_PT_CPU_PARKED_SLEEP;
		pt->armed_cpu_mask = 1U;
		pt->hib.parked_cpu_mask = 1U << 1;

		/*
		 * Configure Boot A GPU UAT (reserved L2 + TTBAT, monitor-owned slot
		 * pointing to uat_child_a, TTBAT ctx 1 pin pointing to uat_root_a)
		 * and dart-sep (GL2_SEP_F_SKS_OOL_LIVE) with non-frozen pin P_A.
		 */
		struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
		u->ttbat_pa = pfn_pa(uat_ttbat_pfn);
		u->res_base[0] = pfn_pa(uat_res_pfn);
		u->res_size[0] = GL2_PT_PAGE_SIZE;
		u->res_count = 1U;
		u->adopted = 1U;
		u->active = 1U;
		env->frames[uat_res_pfn] =
			gl2_fr_make(GL2_PT_FRAME_GPU_UAT_PT, 2U, 1U, false, 0U, 0U, 1U) |
			GL2_FR_UAT_RESERVED;
		env->frames[uat_ttbat_pfn] =
			gl2_fr_make(GL2_PT_FRAME_GPU_UAT_PT, 0U, 0U, false, 0U, 0U, 1U) |
			GL2_FR_UAT_RESERVED;

		assert(gl2_pt_retype(pt, 0, pfn_pa(uat_child_a), GL2_PT_FRAME_GPU_UAT_PT,
				     1, 0) == GL2_PT_OK);
		env->frames[uat_child_a] = gl2_fr_with_ref_cnt(env->frames[uat_child_a], 1ULL);
		u->mon_slots[0] = (7ULL << 32) | uat_child_a;
		u->mon_slot_count = 1U;
		pfn_va(env, uat_res_pfn)[7] = pfn_pa(uat_child_a) | 3ULL;

		assert(gl2_pt_retype(pt, 0, pfn_pa(uat_root_a), GL2_PT_FRAME_GPU_UAT_PT,
				     2, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		env->frames[uat_root_a] += (1ULL << GL2_FR_AUX_SHIFT);
		u->ttbat_pins[1][0] = GL2_UAT_TTB_PIN_VALID | uat_root_a;
		pfn_va(env, uat_ttbat_pfn)[2] = pfn_pa(uat_root_a) | 1ULL;

		env->mmio_bank_base[0] = sep_dart_pa;
		pt->dma.mmio_count = 1U;
		pt->dma.mmio[0] = (struct gl2_pt_dma_mmio_range){
			.pa_base = sep_dart_pa, .size = GL2_PT_PAGE_SIZE,
			.kind = GL2_PT_DMA_MMIO_KIND_DART,
			.state = GL2_DMA_MMIO_S_BOOT_INV | GL2_DMA_MMIO_S_READY |
				 GL2_DMA_MMIO_S_MON_MAPPED,
			.mon_va_off = 0x4000U,
		};
		pt->dma.sep_dart_pa = sep_dart_pa;
		pt->dma.sep_flags = GL2_SEP_F_SKS_OOL_LIVE;

		assert(gl2_pt_retype(pt, 0, pfn_pa(sep_root_a), GL2_PT_FRAME_DART_PT,
				     2, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		env->frames[sep_root_a] += (1ULL << GL2_FR_AUX_SHIFT);
		pt->dma.ttbr_pins[0] = GL2_TTBR_PIN_USED |
				       (0ULL << GL2_TTBR_PIN_IDX_SHIFT) |
				       (0x200ULL << GL2_TTBR_PIN_OFF_SHIFT) |
				       (sep_root_a << GL2_TTBR_PIN_PFN_SHIFT);
		pt->dma.ttbr_pin_count = 1U;

		/* (1a) GL2_FR_UAT_RESERVED frame rejected as orig_pa in gl2_pt_hib_hash() */
		assert(gl2_pt_hib_begin(pt, 0, pfn_pa(req_pfn), 0ULL, NULL, 0U, &snap_bytes) ==
		       GL2_PT_OK);
		struct gl2_pt_hib_hash_entry *hdesc =
			(struct gl2_pt_hib_hash_entry *)pfn_va(env, desc_pfn);
		hdesc[0] = (struct gl2_pt_hib_hash_entry){
			.orig_pa = pfn_pa(uat_res_pfn), .data_pa = pfn_pa(uat_res_pfn),
		};
		uint64_t total_hashed = 0ULL;
		assert(gl2_pt_hib_hash(pt, 0, pfn_pa(desc_pfn), 1U, &total_hashed) ==
		       GL2_PT_ERR_ACCES);
		assert(pt->hib.in_progress == 0U);

		/* Capture valid Boot A hibernation image */
		assert(gl2_pt_hib_begin(pt, 0, pfn_pa(req_pfn), 0ULL, NULL, 0U, &snap_bytes) ==
		       GL2_PT_OK);
		uint64_t saved_pfns[] = {
			l0, l1, l2, l3, kexec_pfn, data0_pfn, snap0_pfn, snap1_pfn,
			uat_child_a, uat_root_a, sep_root_a,
		};
		size_t n_saved = sizeof(saved_pfns) / sizeof(saved_pfns[0]);
		for (size_t i = 0; i < n_saved; i++) {
			hdesc[i].orig_pa = pfn_pa(saved_pfns[i]);
			hdesc[i].data_pa = pfn_pa(saved_pfns[i]);
		}
		assert(gl2_pt_hib_hash(pt, 0, pfn_pa(desc_pfn), n_saved, &total_hashed) ==
		       GL2_PT_OK);
		struct gl2_pt_hib_header *hdr = (struct gl2_pt_hib_header *)pfn_va(env, hdr_pfn);
		memset(hdr, 0, sizeof(*hdr));
		hdr->target_ttbr1 = pfn_pa(l0);
		hdr->reenter_va = kexec_va;
		assert(gl2_pt_hib_finalize(pt, 0, pfn_pa(hdr_pfn), 0ULL, hib_key, nonce) ==
		       GL2_PT_OK);
		struct gl2_pt_hib_header orig_hdr = *hdr;

		/*
		 * Simulate Boot B before restore:
		 *   - Live Boot B UAT mon_slots[0] -> uat_child_b & ttbat_pins[1][0] -> uat_root_b
		 *   - Live Boot B frozen dart-sep pin P_B -> sep_root_b (aux_cnt == 1)
		 */
		memcpy(pfn_va(env, copy_data0_pfn), pfn_va(env, data0_pfn), GL2_PT_PAGE_SIZE);
		memset(pfn_va(env, data0_pfn), 0xEEU, GL2_PT_PAGE_SIZE);

		assert(gl2_pt_retype(pt, 0, pfn_pa(uat_child_b), GL2_PT_FRAME_GPU_UAT_PT,
				     1, 0) == GL2_PT_OK);
		env->frames[uat_child_b] = gl2_fr_with_ref_cnt(env->frames[uat_child_b], 1ULL);
		u->mon_slots[0] = (7ULL << 32) | uat_child_b;
		u->mon_slot_count = 1U;
		pfn_va(env, uat_res_pfn)[7] = pfn_pa(uat_child_b) | 3ULL;
		env->frames[uat_res_pfn] =
			gl2_fr_make(GL2_PT_FRAME_GPU_UAT_PT, 2U, 1U, false, 0U, 0U, 1U) |
			GL2_FR_UAT_RESERVED;

		assert(gl2_pt_retype(pt, 0, pfn_pa(uat_root_b), GL2_PT_FRAME_GPU_UAT_PT,
				     2, GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
		env->frames[uat_root_b] += (1ULL << GL2_FR_AUX_SHIFT);
		u->ttbat_pins[1][0] = GL2_UAT_TTB_PIN_VALID | uat_root_b;
		pfn_va(env, uat_ttbat_pfn)[2] = pfn_pa(uat_root_b) | 1ULL;

		env->frames[sep_root_b] =
			gl2_fr_make(GL2_PT_FRAME_DART_PT, 2U, 1U, true, 0U, 0U, 1U) |
			GL2_FR_FROZEN;
		pt->dma.ttbr_pins[0] = GL2_TTBR_PIN_USED |
				       (0ULL << GL2_TTBR_PIN_IDX_SHIFT) |
				       (0x204ULL << GL2_TTBR_PIN_OFF_SHIFT) |
				       (sep_root_b << GL2_TTBR_PIN_PFN_SHIFT);
		pt->dma.ttbr_pin_count = 1U;

		/* (1b) gl2_pt_dma_hib_quiesce() zeroes mon_slots PTE, releases child ref & unpins TTBAT */
		assert(gl2_pt_dma_hib_quiesce(pt) == GL2_PT_OK);
		assert(pfn_va(env, uat_res_pfn)[7] == 0ULL);
		assert(gl2_fr_valid_cnt(env->frames[uat_res_pfn]) == 0U);
		assert(gl2_fr_ref_cnt(env->frames[uat_child_b]) == 0ULL);
		assert(u->mon_slot_count == 0U);
		assert(pfn_va(env, uat_ttbat_pfn)[2] == 0ULL);
		assert(gl2_fr_aux_cnt(env->frames[uat_root_b]) == 0U);
		assert(gl2_fr_aux_cnt(env->frames[sep_root_b]) == 1U);
		assert(pt->dma.ttbr_pin_count == 1U);

		struct gl2_pt_hib_pbe *pbes = (struct gl2_pt_hib_pbe *)pfn_va(env, pbe_pg_pfn);
		pfn_va(env, pbe_list_pfn)[0] = pfn_pa(pbe_pg_pfn);
		struct gl2_pt_hib_range *rgs = (struct gl2_pt_hib_range *)pfn_va(env, rng_pg_pfn);
		rgs[0] = (struct gl2_pt_hib_range){ pfn_pa(l0), 4ULL };
		rgs[1] = (struct gl2_pt_hib_range){ pfn_pa(kexec_pfn), 2ULL };
		rgs[2] = (struct gl2_pt_hib_range){ pfn_pa(snap0_pfn), 2ULL };
		rgs[3] = (struct gl2_pt_hib_range){ pfn_pa(uat_child_a), 3ULL };
		pfn_va(env, rng_list_pfn)[0] = pfn_pa(rng_pg_pfn);

		struct gl2_pt_hib_restore_req *rreq =
			(struct gl2_pt_hib_restore_req *)pfn_va(env, req_pfn);
		memset(rreq, 0, sizeof(*rreq));
		rreq->hdr = orig_hdr;
		rreq->pbe_pages_pa = pfn_pa(pbe_list_pfn);
		rreq->pbe_page_count = 1U;
		rreq->pbe_count = 1U;
		rreq->range_pages_pa = pfn_pa(rng_list_pfn);
		rreq->range_page_count = 1U;
		rreq->range_count = 4U;
		uint64_t caller_ctx[6] = { 0 };

		/* (1c) GL2_FR_UAT_RESERVED frame rejected as dst_pa in gl2_pt_hib_restore() */
		pbes[0] = (struct gl2_pt_hib_pbe){ pfn_pa(uat_res_pfn), pfn_pa(copy_data0_pfn) };
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_ERR_ACCES);
		assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0xEEU);

		/*
		 * (1d) + (2) Full gl2_pt_hib_restore():
		 *   - Boot A snapshot mon_slots (uat_child_a) & ttbat_pins (uat_root_a) unpinned
		 *   - Boot B frozen dart-sep pin P_B (sep_root_b) preserved with aux_cnt == 1
		 *   - Boot A non-frozen dart-sep pin P_A (sep_root_a) stripped with aux_cnt == 0
		 */
		pbes[0] = (struct gl2_pt_hib_pbe){ pfn_pa(data0_pfn), pfn_pa(copy_data0_pfn) };
		assert(gl2_pt_hib_restore(pt, 0, pfn_pa(req_pfn), 0ULL, hib_key, caller_ctx,
					  NULL, 0U, NULL) == GL2_PT_OK);
		assert(((uint8_t *)pfn_va(env, data0_pfn))[0] == 0x5AU);
		assert(gl2_fr_ref_cnt(env->frames[uat_child_a]) == 0ULL);
		assert(gl2_fr_aux_cnt(env->frames[uat_root_a]) == 0U);
		assert(gl2_pt_retype(pt, 0, pfn_pa(uat_child_a), GL2_PT_FRAME_ORDINARY,
				     0, 0) == GL2_PT_OK);
		assert(gl2_pt_retype(pt, 0, pfn_pa(uat_root_a), GL2_PT_FRAME_ORDINARY,
				     0, 0) == GL2_PT_OK);

		assert(pt->dma.ttbr_pin_count == 1U);
		assert((pt->dma.ttbr_pins[0] & GL2_TTBR_PIN_USED) != 0ULL &&
		       (pt->dma.ttbr_pins[0] >> GL2_TTBR_PIN_PFN_SHIFT) == sep_root_b);
		assert(gl2_fr_aux_cnt(env->frames[sep_root_b]) == 1U);
		assert(gl2_fr_aux_cnt(env->frames[sep_root_a]) == 0U);
		assert(gl2_pt_retype(pt, 0, pfn_pa(sep_root_a), GL2_PT_FRAME_ORDINARY,
				     0, 0) == GL2_PT_OK);

		env_destroy(env);
		free(env);
	}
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
	test_round4_nested_virt_hcr_hcrx_and_user_perm();
	test_round4_mon_ttbr0_builder_and_frozen_siblings();
	test_round4_alt_user_granules_4k_and_64k();
	test_round4_write_range_set_clear_chprot();
	test_regs_mode_lifecycle_and_structural_checks();
	test_switch_user_root_tcr_mask_and_cnp();
	test_per_cpu_diag_counters_and_last_err();
	test_nonvital_blob_verify_and_fallback();
	test_ptmon_mode_parser_and_precedence();
	test_concatenated_stage2_roots_and_sctlr_late_bits();
	test_oneway_register_policies_v16();
	test_mpidr_cpu_slot_map_with_gap();
	test_regs_natural_l0_alignment_and_full_strictness();
	test_crash_record_panic_entry_and_breadcrumbs();
	test_stage2_16k_sl0_linux_ipa_modes();
	test_secondary_reset_diag_v18();
	test_el2_exc_park_predicate();
	test_switch_user_root_preserves_4k_granule();
	test_transactional_dt_publish_and_rollback();
	test_monitor_frames_published_nomap();
	test_set_tcr_granule_confusion_refused();
	test_prepare_sleep_disables_walks_before_unpin();
	test_sleep_abort_pre_sleep_wake_and_s2_tlbi_vtcr();
	test_insn_scanner_policy_and_approve_exec();
	test_adopt_kernel_text_promotion_and_rollback();
	test_patch_exec_and_exec_reclamation_lifecycle();
	test_mon_tcr_preserves_a1_and_deferred_ttbr1_switch();
	test_adopt_refusal_diag_and_zero_partial_state();
	test_mon_ttbr0_no_block_ctrr_ctxr_splitting();
	test_guest_vbar_and_full_stage2();
	test_switch_user_root_pin_reuse();
	test_wref_fastpath_differential();
	test_batch_range_chprot_and_abort_valid_cnt();
	test_wide_ordinary_refcnt();
	test_dma_isolation_dart_and_sart();
	test_dma_mon_ttbr0_and_slot8();
	test_dma_tlbi_seq_and_sel_snapshot();
	test_dma_sart_pinning_and_boot_replay();
	test_dma_register_mmio_alias_scan();
	test_dma_remap_and_per_dart_quarantine();
	test_dma_inventory_and_pin_hardening();
	test_dma_boot_lock_and_tunable_policy();
	test_dma_exempt_consumers_and_busy_gates();
	test_dma_inventory_reasons_and_caps();
	test_dma_probe_unpowered_and_serr_guard();
	test_dma_fdt_ranges_leaf_and_adopt_gating();
	test_dma_usb_fabric();
	test_dma_adopt_pins_and_ttbr_readback();
	test_dma_deferred_usb_and_sart_v3_policy();
	test_dma_slot_tlbi_and_atomic_leaf_merge();
	test_dma_t8110_tlb_cmd_version_gate();
	test_dma_ro_sealed();
	test_dma_reset_vector_seal();
	test_dma_nvmmu_tcb_and_shadow_prp();
	test_dma_gpu_uat();
	test_dma_nvmmu_and_uat_review_attacks();
	test_abort_cleanup_at_exec_and_s2_tlbi();
	test_dma_usb4_acio_exempt_and_ancestor_pds();
	test_gl2_hibernate_authenticated_restore();
	test_phase31_usb4_cio_gated_adoption_reaudit_and_pwrgate_reap();
	test_phase22_sep_mbox_tx_and_dart_sep_mediation();
	test_phase21_s4_nv_seq_and_sep_rev_anti_rollback();
	test_review_1018_regressions();
	printf("PASS: GL2 page-table monitor validation core host tests (v1.19)\n");
	return 0;
}
