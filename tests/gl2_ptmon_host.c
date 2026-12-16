/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Standalone host unit tests for the GL2 page-table monitor validation core
 * (src/gl2_pt_core.c + src/gl2_ptmon_abi.h). Zero dependency on fTPM code.
 *
 * Covers:
 *   - Version / feature discovery (GL2_PT_OP_VERSION) and capability queries
 *     (GL2_PT_OP_GET_CAPS)
 *   - Explicit layout registration (GL2_PT_OP_SET_LAYOUT) and activation
 *     lifecycle including frame-table VA verification
 *   - SPRR permission slot decoding and every validation rule (pass + fail)
 *   - Software-defined PTE bits passthrough (invalid, table, leaf descriptors)
 *   - 32 MiB L2 block mappings (all 2048 frames validated + rollback)
 *   - Synthetic 4-level adopt walk + Pass 1 / Pass 2 rollback
 *   - Retype in both directions (ORDINARY <-> PT)
 *   - All-or-nothing batch writes (including halfway failure & duplicate slots)
 *   - Single-CPU xchg / cmpxchg semantics
 *   - User root switching and abort lock cleanup
 */

#define _POSIX_C_SOURCE 200809L

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gl2_pt_core.h"

/*
 * Synthetic RAM: 96 MiB at physical base 0x100000000ULL (6144 x 16 KiB frames).
 */
#define TEST_RAM_BASE		0x100000000ULL
#define TEST_RAM_PAGES		6144ULL
#define TEST_RAM_SIZE		(TEST_RAM_PAGES << GL2_PT_PAGE_SHIFT) /* 96 MiB */

#define SPRR_SET(slot, nib)	(((uint64_t)(nib) & 0xFULL) << ((slot) * 4U))

static const uint64_t TEST_SPRR_EL1 =
	SPRR_SET(0, 4) |   /* slot 0:  G:RX, N:--  (CODE) */
	SPRR_SET(1, 12) |  /* slot 1:  G:RW, N:--  (STATE / STACKS / FRAME_TABLE) */
	SPRR_SET(3, 15) |  /* slot 3:  G:RW, N:RW  (Kernel RW) */
	SPRR_SET(6, 9) |   /* slot 6:  EL1=X, EL0=RW (deliberate W+X conflict test) */
	SPRR_SET(7, 10) |  /* slot 7:  EL1=RO, EL0=RW (User RW) */
	SPRR_SET(8, 14) |  /* slot 8:  G:RW, N:RO  (PT / RO_VIEW) */
	SPRR_SET(10, 1) |  /* slot 10: G:--, N:RX  (Kernel RX) */
	SPRR_SET(11, 10) | /* slot 11: G:R,  N:RO  (Kernel RO) */
	SPRR_SET(15, 10);  /* slot 15: EL1=RO, EL0=RO (User RO) */

static const uint64_t TEST_SPRR_EL0 =
	SPRR_SET(6, 3) |
	SPRR_SET(7, 3) |
	SPRR_SET(15, 2);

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
	uint64_t ttbr0_writes;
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

static const struct gl2_pt_host_ops TEST_HOST_OPS = {
	.tlbi_all = host_tlbi_all,
	.write_ttbr0 = host_write_ttbr0,
};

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

static void env_init(struct test_env *env)
{
	memset(env, 0, sizeof(*env));
	env->ram = alloc_page_aligned(TEST_RAM_SIZE);
	env->frames = alloc_page_aligned((size_t)gl2_pt_frame_table_bytes(TEST_RAM_SIZE));

	struct gl2_pt_boot_info boot;

	memset(&boot, 0, sizeof(boot));
	boot.ram_base = TEST_RAM_BASE;
	boot.ram_size = TEST_RAM_SIZE;
	boot.carveout_pa = pfn_pa(0);
	boot.carveout_size = 4ULL << GL2_PT_PAGE_SHIFT; /* PFN 0..3 */
	boot.frame_table_pa = pfn_pa(4);
	boot.frame_table_size = gl2_pt_frame_table_bytes(TEST_RAM_SIZE);
	boot.frame_count = TEST_RAM_PAGES;
	boot.user_root_level = 0;
	boot.kernel_root_level = 0;

	assert(gl2_pt_init_state(&env->pt, &boot, (uintptr_t)env->ram,
				 (uintptr_t)env->frames,
				 TEST_SPRR_EL1, TEST_SPRR_EL0) == GL2_PT_OK);
	env->pt.host_ops = &TEST_HOST_OPS;
	env->pt.host_opaque = env;

	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(0),
					 4ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
	assert(gl2_pt_mark_monitor_range(&env->pt, pfn_pa(4),
					 gl2_pt_frame_table_bytes(TEST_RAM_SIZE)) == GL2_PT_OK);
}

static void env_destroy(struct test_env *env)
{
	free(env->frames);
	free(env->ram);
	memset(env, 0, sizeof(*env));
}

static void test_version_caps_and_layout_lifecycle(void)
{
	struct test_env env;
	uint64_t feat = 0, val = 0;

	memset(&env, 0, sizeof(env));
	env.ram = alloc_page_aligned(TEST_RAM_SIZE);
	env.frames = alloc_page_aligned((size_t)gl2_pt_frame_table_bytes(TEST_RAM_SIZE));

	/* 1. Unreserved frame table (stub loader state): VERSION works, READY=0, SET_LAYOUT=-ENOSYS */
	struct gl2_pt_boot_info boot;

	memset(&boot, 0, sizeof(boot));
	boot.ram_base = TEST_RAM_BASE;
	boot.ram_size = TEST_RAM_SIZE;
	boot.carveout_pa = pfn_pa(0);
	boot.carveout_size = 4ULL << GL2_PT_PAGE_SHIFT;
	boot.frame_count = TEST_RAM_PAGES;

	assert(gl2_pt_init_boot(&env.pt, &boot) == GL2_PT_OK);
	assert(gl2_pt_version(&env.pt, GL2_PT_FEAT_LOCKED_EL1, &feat) ==
	       (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_L2_BLOCKS) != 0);
	assert((feat & GL2_PT_FEAT_BATCH) != 0);
	assert((feat & GL2_PT_FEAT_XCHG) != 0);
	assert((feat & GL2_PT_FEAT_LOCKED_EL1) != 0);
	assert((feat & GL2_PT_FEAT_READY) == 0);
	assert((feat & GL2_PT_FEAT_ACTIVE) == 0);
	assert((feat & GL2_PT_FEAT_EXEC_APPROVE) == 0);

	assert(gl2_pt_set_layout(&env.pt, (uintptr_t)env.ram, (uintptr_t)env.frames, 0,
				 TEST_SPRR_EL1, TEST_SPRR_EL0) == GL2_PT_ERR_NOSYS);

	/* 2. Reserve frame table: READY=1, GET_CAPS returns exact geometry */
	boot.frame_table_pa = pfn_pa(4);
	boot.frame_table_size = gl2_pt_frame_table_bytes(TEST_RAM_SIZE);
	assert(gl2_pt_init_boot(&env.pt, &boot) == GL2_PT_OK);
	env.pt.host_ops = &TEST_HOST_OPS;
	env.pt.host_opaque = &env;

	assert(gl2_pt_version(&env.pt, 0, &feat) == (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_READY) != 0);
	assert((feat & GL2_PT_FEAT_ACTIVE) == 0);

	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_BATCH, &val) == GL2_PT_OK &&
	       val == GL2_PT_MAX_BATCH);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_GRANULE_SHIFT, &val) == GL2_PT_OK &&
	       val == GL2_PT_PAGE_SHIFT);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_RAM_BASE, &val) == GL2_PT_OK &&
	       val == TEST_RAM_BASE);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_RAM_SIZE, &val) == GL2_PT_OK &&
	       val == TEST_RAM_SIZE);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_FRAME_TABLE_PA, &val) == GL2_PT_OK &&
	       val == pfn_pa(4));
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_FRAME_TABLE_SIZE, &val) == GL2_PT_OK &&
	       val == boot.frame_table_size);
	assert(gl2_pt_get_caps(&env.pt, GL2_PT_CAP_MAX_CPUS, &val) == GL2_PT_OK &&
	       val == GL2_PT_MAX_CPUS);
	assert(gl2_pt_get_caps(&env.pt, 99, &val) == GL2_PT_ERR_INVAL);

	/* 3. ADOPT fails before SET_LAYOUT */
	const uint64_t pfn_l0 = 32;
	const uint64_t pfn_l1 = 33;
	const uint64_t pfn_l2 = 34;
	const uint64_t pfn_l3 = 35;

	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL, false) == GL2_PT_ERR_IO);

	/* 4. SET_LAYOUT rejects unaligned VAs and unknown flag bits */
	assert(gl2_pt_set_layout(&env.pt, (uintptr_t)env.ram + 8, (uintptr_t)env.frames, 0,
				 TEST_SPRR_EL1, TEST_SPRR_EL0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_set_layout(&env.pt, (uintptr_t)env.ram, (uintptr_t)env.frames, 1ULL << 10,
				 TEST_SPRR_EL1, TEST_SPRR_EL0) == GL2_PT_ERR_INVAL);

	/* Valid SET_LAYOUT (user_root_level=0, kernel_root_level=0) */
	assert(gl2_pt_set_layout(&env.pt, (uintptr_t)env.ram, (uintptr_t)env.frames, 0,
				 TEST_SPRR_EL1, TEST_SPRR_EL0) == GL2_PT_OK);
	assert(gl2_pt_mark_monitor_range(&env.pt, pfn_pa(0),
					 4ULL << GL2_PT_PAGE_SHIFT) == GL2_PT_OK);
	assert(gl2_pt_mark_monitor_range(&env.pt, pfn_pa(4),
					 boot.frame_table_size) == GL2_PT_OK);

	/* First activation MUST be a KERNEL root */
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0), 0, false) ==
	       GL2_PT_ERR_INVAL);

	/* Build minimal kernel tree and activate */
	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	assert(gl2_pt_activate_and_adopt(&env.pt, 0, pfn_pa(pfn_l0),
					 GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT,
					 false) == GL2_PT_OK);

	/* Now ACTIVE=1 and SET_LAYOUT is permanently locked (-EBUSY) */
	assert(gl2_pt_version(&env.pt, 0, &feat) == (int64_t)GL2_PT_ABI_VERSION);
	assert((feat & GL2_PT_FEAT_ACTIVE) != 0);
	assert(gl2_pt_set_layout(&env.pt, (uintptr_t)env.ram, (uintptr_t)env.frames, 0,
				 TEST_SPRR_EL1, TEST_SPRR_EL0) == GL2_PT_ERR_BUSY);

	env_destroy(&env);
}

static void test_sprr_slots_and_sw_bits(void)
{
	assert(gl2_pt_sprr_slot(PTE_SLOT0_GL_RX) == 0U);
	assert(gl2_pt_sprr_slot(PTE_SLOT1_GL_RW) == 1U);
	assert(gl2_pt_sprr_slot(PTE_SLOT3_KRW) == 3U);
	assert(gl2_pt_sprr_slot(PTE_SLOT6_WX_CONFLICT) == 6U);
	assert(gl2_pt_sprr_slot(PTE_SLOT7_URW) == 7U);
	assert(gl2_pt_sprr_slot(PTE_SLOT8_KRO_GLRW) == 8U);
	assert(gl2_pt_sprr_slot(PTE_SLOT10_KRX) == 10U);
	assert(gl2_pt_sprr_slot(PTE_SLOT11_KRO) == 11U);
	assert(gl2_pt_sprr_slot(PTE_SLOT15_URO) == 15U);

	assert(gl2_pt_frame_table_bytes(128ULL << 30) == (64ULL << 20));
	assert(gl2_pt_frame_table_bytes(8ULL << 30) == (4ULL << 20));

	/* Verify software-defined PTE bits pass through untouched across invalid/table/leaf */
	struct test_env env;

	env_init(&env);
	const uint64_t pfn_l2 = 12;
	const uint64_t pfn_l3 = 13;
	const uint64_t pfn_ord = 14;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);

	/* Invalid descriptor: bits [63:1] completely untouched (e.g. swap/PROT_NONE encoding) */
	uint64_t sw_invalid = 0xDEADCAFEBEEF0002ULL; /* bit 0 == 0 */

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, sw_invalid, 3) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_l3)[0] == sw_invalid);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 0);

	/* Table descriptor: software bits [11:2] and [58:52] preserved untouched */
	uint64_t sw_table = mk_table_pte(pfn_pa(pfn_l3)) | (0x3FFULL << 2) | (0x7FULL << 52);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, sw_table, 2) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_l2)[0] == sw_table);

	/* Leaf descriptor: SW[58:55], bit[63], AttrIndx, NS, SH, AF, nG, GP, PBHA untouched */
	uint64_t sw_leaf = mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT3_KRW) |
			   (0x5ULL << 2) |   /* AttrIndx */
			   (1ULL << 5) |     /* NS */
			   (0x3ULL << 8) |   /* SH */
			   (1ULL << 11) |    /* nG */
			   (1ULL << 50) |    /* GP */
			   (0xFULL << 55) |  /* SW[58:55] */
			   (0xAULL << 59) |  /* PBHA[62:59] */
			   (1ULL << 63);     /* SW bit 63 */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 1, sw_leaf, 3) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_l3)[1] == sw_leaf);

	env_destroy(&env);
}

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

static void test_retype_and_basic_rules(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l0 = 16;
	const uint64_t pfn_l1 = 17;
	const uint64_t pfn_l2 = 18;
	const uint64_t pfn_l3 = 19;
	const uint64_t pfn_u_l3 = 20;
	const uint64_t pfn_ord = 21;
	const uint64_t pfn_nonzero = 22;

	/* Fail: non-zero page cannot be retyped to PT */
	pfn_va(&env, pfn_nonzero)[42] = 0xdeadbeefULL;
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_nonzero), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_INVAL);
	assert(gl2_fr_type(env.frames[pfn_nonzero]) == GL2_PT_FRAME_ORDINARY);

	/* Fail: cannot retype MONITOR frame, or retype directly to KERNEL_EXEC */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(0), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_KERNEL_EXEC, 0, 0) ==
	       GL2_PT_ERR_INVAL);

	/* Fail: IS_ROOT at non-root level */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_ERR_INVAL);

	/* Pass: retype L0..L3 kernel tables + one USER L3 table */
	uint64_t tlbi_before = env.tlbi_count;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(env.tlbi_count == tlbi_before + 1);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l1), GL2_PT_FRAME_PT, 1,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u_l3), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);

	/* Rule 1: slot must lie in PT page of matching level and valid index */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_ord), 0, 0, 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(0), 0, 0, 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, 0, 2) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 2, 0, 0) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2048, 0, 3) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3) + 8, 0, 0, 3) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_entry(&env.pt, 0, 0x50000000ULL, 0, 0, 3) == GL2_PT_ERR_FAULT);

	/* Rule 2: table entries must point to PT of next level and same root_kind */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 0, mk_table_pte(pfn_pa(pfn_ord)), 0) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 0, mk_table_pte(pfn_pa(0)), 0) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 0, mk_table_pte(pfn_pa(pfn_l2)), 0) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, mk_table_pte(pfn_pa(pfn_l2)), 2) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, mk_table_pte(pfn_pa(pfn_u_l3)), 2) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 0,
				  (pfn_pa(pfn_ord) & GL2_PTE_OA_MASK) | GL2_PTE_VALID, 0) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l1), 0,
				  (pfn_pa(pfn_ord) & GL2_PTE_OA_MASK) | GL2_PTE_VALID, 1) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  (pfn_pa(pfn_ord) & GL2_PTE_OA_MASK) | GL2_PTE_VALID, 3) ==
	       GL2_PT_ERR_INVAL);

	/* Pass: link L0 -> L1 -> L2 -> L3 */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l0), 0, mk_table_pte(pfn_pa(pfn_l1)), 0) ==
	       GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l1), 0, mk_table_pte(pfn_pa(pfn_l2)), 1) ==
	       GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, mk_table_pte(pfn_pa(pfn_l3)), 2) ==
	       GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_l1]) == 1);
	assert(gl2_fr_ref_cnt(env.frames[pfn_l2]) == 1);
	assert(gl2_fr_ref_cnt(env.frames[pfn_l3]) == 1);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l0]) == 1);

	/* Rule 3: no leaf may map a monitor-owned frame at all (not even N:--) */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(0), PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(0), PTE_SLOT11_KRO), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(1), PTE_SLOT1_GL_RW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(4), PTE_SLOT1_GL_RW), 3) == GL2_PT_ERR_ACCES);

	/* Rule 4: PT page cannot be mapped writable (kernel, user, or DBM) or executable */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_l2), PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_l2), PTE_SLOT7_URW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_l2), PTE_SLOT8_KRO_GLRW | GL2_PTE_DBM), 3) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_l2), PTE_SLOT10_KRX), 3) == GL2_PT_ERR_ACCES);
	/* Pass: PT page CAN be mapped kernel RO */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_l2), PTE_SLOT8_KRO_GLRW), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 1,
				  mk_l3_pte(pfn_pa(pfn_l2), PTE_SLOT11_KRO), 3) == GL2_PT_OK);

	/* PTE_CONT is rejected */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT3_KRW | GL2_PTE_CONT), 3) ==
	       GL2_PT_ERR_INVAL);

	/* ORDINARY frame cannot be mapped kernel-RX or GL-RX, CAN be mapped RW */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT10_KRX), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT0_GL_RX), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 1);

	/* MMIO (non-RAM) non-exec RW passes; MMIO kernel-RX fails */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 3,
				  mk_l3_pte(0x200000000ULL, PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 4,
				  mk_l3_pte(0x200000000ULL, PTE_SLOT10_KRX), 3) == GL2_PT_ERR_ACCES);

	/* Cannot retype ORDINARY -> PT while w_map_cnt > 0 */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);
	/* Downgrade mapping from RW to RO -> w_map_cnt drops to 0 -> retype succeeds */
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_ord), PTE_SLOT8_KRO_GLRW), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_ord]) == 0);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_ord), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_fr_type(env.frames[pfn_ord]) == GL2_PT_FRAME_PT);

	/* Retype PT -> ORDINARY fails while referenced or containing valid entries */
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	for (uint64_t i = 0; i < 4; i++)
		assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), i, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 0);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, 0, 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_l3]) == 0);
	tlbi_before = env.tlbi_count;
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);
	assert(env.tlbi_count == tlbi_before + 1);
	assert(gl2_fr_type(env.frames[pfn_l3]) == GL2_PT_FRAME_ORDINARY);

	env_destroy(&env);
}

static void test_approve_exec_and_wx(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l3 = 30;
	const uint64_t pfn_code = 40;
	uint64_t failed_idx = 999;
	struct scan_cfg scan = { .reject_word = 0x00201400U, .pages_scanned = 0 };

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);

	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_code), 3, 0, NULL, NULL,
				   &failed_idx) == GL2_PT_ERR_NOSYS);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_code + 1), PTE_SLOT3_KRW), 3) == GL2_PT_OK);
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_code), 3, 0,
				   test_exec_scanner, &scan, &failed_idx) == GL2_PT_ERR_BUSY);
	assert(failed_idx == 1 && scan.pages_scanned == 0);
	for (uint64_t i = 0; i < 3; i++)
		assert(gl2_fr_type(env.frames[pfn_code + i]) == GL2_PT_FRAME_ORDINARY);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, 0, 3) == GL2_PT_OK);
	((uint32_t *)pfn_va(&env, pfn_code + 2))[7] = 0x00201400U;
	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_code), 3, 0,
				   test_exec_scanner, &scan, &failed_idx) == GL2_PT_ERR_ACCES);
	assert(failed_idx == 2 && scan.pages_scanned == 3);
	for (uint64_t i = 0; i < 3; i++)
		assert(gl2_fr_type(env.frames[pfn_code + i]) == GL2_PT_FRAME_ORDINARY);

	((uint32_t *)pfn_va(&env, pfn_code + 2))[7] = 0xD503201FU;
	scan.pages_scanned = 0;
	uint64_t tlbi_before = env.tlbi_count;

	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_code), 3, 0,
				   test_exec_scanner, &scan, &failed_idx) == GL2_PT_OK);
	assert(scan.pages_scanned == 3 && env.tlbi_count == tlbi_before + 1);
	for (uint64_t i = 0; i < 3; i++)
		assert(gl2_fr_type(env.frames[pfn_code + i]) == GL2_PT_FRAME_KERNEL_EXEC);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT10_KRX), 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_code]) == 1);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 1,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT11_KRO), 3) == GL2_PT_OK);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT3_KRW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT7_URW), 3) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT11_KRO | GL2_PTE_DBM), 3) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT6_WX_CONFLICT), 3) ==
	       GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 2,
				  mk_l3_pte(pfn_pa(pfn_code), PTE_SLOT10_KRX | GL2_PTE_DBM), 3) ==
	       GL2_PT_ERR_ACCES);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l3), 0, 0, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_code]) == 0);

	env_destroy(&env);
}

static void test_l2_blocks(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l2 = 100;
	const uint64_t pfn_l3 = 101;
	const uint64_t blk0_pa = pfn_pa(0);
	const uint64_t blk1_pa = pfn_pa(2048);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l2), GL2_PT_FRAME_PT, 2,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);

	uint64_t bad_align = (pfn_pa(2049) & GL2_PTE_OA_MASK) | PTE_SLOT3_KRW | GL2_PTE_VALID;

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0, bad_align, 2) == GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 0,
				  mk_l2_blk_pte(blk0_pa, PTE_SLOT3_KRW), 2) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_ref_cnt(env.frames[500]) == 0);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 1,
				  mk_l2_blk_pte(blk1_pa, PTE_SLOT3_KRW), 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 1);
	assert(gl2_fr_ref_cnt(env.frames[3000]) == 1);
	assert(gl2_fr_ref_cnt(env.frames[4095]) == 1);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(3000), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_ERR_BUSY);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 1,
				  mk_table_pte(pfn_pa(pfn_l3)), 2) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 0);
	assert(gl2_fr_ref_cnt(env.frames[3000]) == 0);
	assert(gl2_fr_ref_cnt(env.frames[4095]) == 0);
	assert(gl2_fr_ref_cnt(env.frames[pfn_l3]) == 1);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(3000), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 2,
				  mk_l2_blk_pte(blk1_pa, PTE_SLOT3_KRW), 2) == GL2_PT_ERR_ACCES);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 0);
	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_l2), 2,
				  mk_l2_blk_pte(blk1_pa, PTE_SLOT11_KRO), 2) == GL2_PT_OK);

	env_destroy(&env);
}

static void test_adopt_walk_and_rollback(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l0 = 50;
	const uint64_t pfn_l1 = 51;
	const uint64_t pfn_l2 = 52;
	const uint64_t pfn_l3 = 53;
	const uint64_t pfn_data = 54;
	const uint64_t pfn_exec = 55;
	const uint64_t blk1_pa = pfn_pa(2048);
	struct scan_cfg scan = { .reject_word = 0, .pages_scanned = 0 };

	assert(gl2_pt_approve_exec(&env.pt, 0, pfn_pa(pfn_exec), 1, 0,
				   test_exec_scanner, &scan, NULL) == GL2_PT_OK);

	pfn_va(&env, pfn_l0)[0] = mk_table_pte(pfn_pa(pfn_l1));
	pfn_va(&env, pfn_l1)[0] = mk_table_pte(pfn_pa(pfn_l2));
	pfn_va(&env, pfn_l2)[0] = mk_table_pte(pfn_pa(pfn_l3));
	pfn_va(&env, pfn_l2)[1] = mk_l2_blk_pte(blk1_pa, PTE_SLOT3_KRW);
	pfn_va(&env, pfn_l3)[0] = mk_l3_pte(pfn_pa(pfn_data), PTE_SLOT3_KRW);
	pfn_va(&env, pfn_l3)[1] = mk_l3_pte(pfn_pa(pfn_l0), PTE_SLOT8_KRO_GLRW);
	pfn_va(&env, pfn_l3)[2] = mk_l3_pte(pfn_pa(pfn_exec), PTE_SLOT10_KRX);
	pfn_va(&env, pfn_l3)[3] = mk_l3_pte(pfn_pa(4), PTE_SLOT1_GL_RW);

	/* Without ALLOW_MONITOR_GL: Pass 2 fails and rolls back all tables and leaf refs */
	assert(gl2_pt_adopt(&env.pt, 0, pfn_pa(pfn_l0),
			    GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT) == GL2_PT_ERR_ACCES);
	assert(env.frames[pfn_l0] == 0 && env.frames[pfn_l1] == 0 &&
	       env.frames[pfn_l2] == 0 && env.frames[pfn_l3] == 0);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data]) == 0);
	assert(gl2_fr_ref_cnt(env.frames[pfn_exec]) == 0);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 0 && gl2_fr_ref_cnt(env.frames[4095]) == 0);

	assert(gl2_pt_adopt(&env.pt, 0, pfn_pa(pfn_l0),
			    GL2_PT_ADOPT_ALLOW_MONITOR_GL) == GL2_PT_ERR_INVAL);

	/* Writable mapping of a PT page inside the same tree fails + rolls back */
	pfn_va(&env, pfn_l3)[1] = mk_l3_pte(pfn_pa(pfn_l0), PTE_SLOT3_KRW);
	assert(gl2_pt_adopt(&env.pt, 0, pfn_pa(pfn_l0),
			    GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_ALLOW_MONITOR_GL) == GL2_PT_ERR_ACCES);
	assert(env.frames[pfn_l0] == 0 && env.frames[pfn_l3] == 0);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data]) == 0 && gl2_fr_ref_cnt(env.frames[2048]) == 0);
	pfn_va(&env, pfn_l3)[1] = mk_l3_pte(pfn_pa(pfn_l0), PTE_SLOT8_KRO_GLRW);

	/* Wrong root_level rejected */
	assert(gl2_pt_adopt(&env.pt, 0, pfn_pa(pfn_l0),
			    2ULL | GL2_PT_ADOPT_KERNEL) == GL2_PT_ERR_INVAL);
	assert(env.frames[pfn_l0] == 0);

	/* Duplicate child PT (shared L3 in same tree) rolls back Pass 1 */
	pfn_va(&env, pfn_l2)[2] = mk_table_pte(pfn_pa(pfn_l3));
	assert(gl2_pt_adopt(&env.pt, 0, pfn_pa(pfn_l0),
			    GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_ALLOW_MONITOR_GL) == GL2_PT_ERR_BUSY);
	assert(env.frames[pfn_l0] == 0 && env.frames[pfn_l1] == 0 &&
	       env.frames[pfn_l2] == 0 && env.frames[pfn_l3] == 0);
	pfn_va(&env, pfn_l2)[2] = 0;

	/* Table descriptor pointing at MONITOR page rolls back Pass 1 */
	pfn_va(&env, pfn_l2)[2] = mk_table_pte(pfn_pa(0));
	assert(gl2_pt_adopt(&env.pt, 0, pfn_pa(pfn_l0),
			    GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_ALLOW_MONITOR_GL) == GL2_PT_ERR_ACCES);
	assert(env.frames[pfn_l0] == 0 && env.frames[pfn_l1] == 0 &&
	       env.frames[pfn_l2] == 0 && env.frames[pfn_l3] == 0);
	assert(gl2_fr_type(env.frames[0]) == GL2_PT_FRAME_MONITOR);
	pfn_va(&env, pfn_l2)[2] = 0;

	/* Verify VA range helper */
	assert(gl2_pt_verify_va_range(&env.pt, pfn_pa(pfn_l0), 0,
				      3ULL << GL2_PT_PAGE_SHIFT, pfn_pa(4),
				      GL2_PT_PAGE_SIZE, true) == GL2_PT_OK);
	assert(gl2_pt_verify_va_range(&env.pt, pfn_pa(pfn_l0), 0,
				      0ULL, pfn_pa(pfn_data),
				      GL2_PT_PAGE_SIZE, true) == GL2_PT_ERR_ACCES);

	/* Valid adopt succeeds */
	uint64_t tlbi_before = env.tlbi_count;

	assert(gl2_pt_adopt(&env.pt, 0, pfn_pa(pfn_l0),
			    GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT |
			    GL2_PT_ADOPT_ALLOW_MONITOR_GL) == GL2_PT_OK);
	assert(env.tlbi_count == tlbi_before + 1);
	assert(gl2_fr_type(env.frames[pfn_l0]) == GL2_PT_FRAME_PT);
	assert(gl2_fr_level(env.frames[pfn_l0]) == 0 && gl2_fr_is_root(env.frames[pfn_l0]));
	assert(gl2_fr_aux_cnt(env.frames[pfn_l0]) == 1);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l0]) == 1);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l2]) == 2);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 4);
	assert(gl2_fr_ref_cnt(env.frames[pfn_l1]) == 1 &&
	       gl2_fr_ref_cnt(env.frames[pfn_l2]) == 1 &&
	       gl2_fr_ref_cnt(env.frames[pfn_l3]) == 1);
	assert(gl2_fr_ref_cnt(env.frames[pfn_data]) == 1);
	assert(gl2_fr_ref_cnt(env.frames[pfn_exec]) == 1);
	assert(gl2_fr_ref_cnt(env.frames[2048]) == 1 && gl2_fr_ref_cnt(env.frames[4095]) == 1);
	assert((env.frames[pfn_l0] & GL2_FR_PT_LOCK) == 0 &&
	       (env.frames[pfn_l3] & GL2_FR_PT_LOCK) == 0);

	env_destroy(&env);
}

static void test_write_batch_all_or_nothing(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_t1 = 70;
	const uint64_t pfn_t2 = 71;
	const uint64_t pfn_batch = 72;
	const uint64_t pfn_a = 73;
	const uint64_t pfn_b = 74;
	const uint64_t pfn_c = 75;
	uint64_t failed_idx = 999;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_t1), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_t2), GL2_PT_FRAME_PT, 3, 0) == GL2_PT_OK);

	uint64_t orig_pte = mk_l3_pte(pfn_pa(pfn_a), PTE_SLOT7_URW);

	assert(gl2_pt_write_entry(&env.pt, 0, pfn_pa(pfn_t1), 0, orig_pte, 3) == GL2_PT_OK);
	assert(gl2_fr_ref_cnt(env.frames[pfn_a]) == 1);

	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(0), 1, 0, &failed_idx) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 0, 0, &failed_idx) ==
	       GL2_PT_ERR_INVAL);
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), GL2_PT_MAX_BATCH + 1, 0,
				  &failed_idx) == GL2_PT_ERR_INVAL);

	struct gl2_pt_batch_entry *b = (struct gl2_pt_batch_entry *)pfn_va(&env, pfn_batch);

	b[0] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_t2), mk_l3_pte(pfn_pa(pfn_b), PTE_SLOT7_URW), 5, 3 };
	b[1] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_t1), mk_l3_pte(pfn_pa(pfn_c), PTE_SLOT7_URW), 0, 3 };
	b[2] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_t1), mk_l3_pte(pfn_pa(pfn_b), PTE_SLOT7_URW), 0, 3 };
	b[3] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_t2), mk_l3_pte(pfn_pa(0), PTE_SLOT7_URW), 6, 3 };

	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 4, 0, &failed_idx) ==
	       GL2_PT_ERR_ACCES);
	assert(failed_idx == 3);
	assert(pfn_va(&env, pfn_t1)[0] == orig_pte);
	assert(pfn_va(&env, pfn_t2)[5] == 0 && pfn_va(&env, pfn_t2)[6] == 0);
	assert(gl2_fr_valid_cnt(env.frames[pfn_t1]) == 1 &&
	       gl2_fr_valid_cnt(env.frames[pfn_t2]) == 0);
	assert(gl2_fr_ref_cnt(env.frames[pfn_a]) == 1 &&
	       gl2_fr_ref_cnt(env.frames[pfn_b]) == 0 &&
	       gl2_fr_ref_cnt(env.frames[pfn_c]) == 0);

	b[3] = (struct gl2_pt_batch_entry){ pfn_pa(pfn_t2), mk_l3_pte(pfn_pa(pfn_c), PTE_SLOT15_URO), 6, 3 };
	assert(gl2_pt_write_batch(&env.pt, 0, pfn_pa(pfn_batch), 4, 0, &failed_idx) == GL2_PT_OK);
	assert(pfn_va(&env, pfn_t1)[0] == b[2].new_pte);
	assert(pfn_va(&env, pfn_t2)[5] == b[0].new_pte);
	assert(pfn_va(&env, pfn_t2)[6] == b[3].new_pte);
	assert(gl2_fr_valid_cnt(env.frames[pfn_t1]) == 1 &&
	       gl2_fr_valid_cnt(env.frames[pfn_t2]) == 2);
	assert(gl2_fr_ref_cnt(env.frames[pfn_a]) == 0 &&
	       gl2_fr_ref_cnt(env.frames[pfn_b]) == 2 &&
	       gl2_fr_ref_cnt(env.frames[pfn_c]) == 0);

	env_destroy(&env);
}

static void test_xchg_and_cmpxchg(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_l3 = 80;
	const uint64_t pfn_page = 81;
	uint64_t old = 0;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_l3), GL2_PT_FRAME_PT, 3,
			     GL2_PT_RETYPE_KERNEL) == GL2_PT_OK);

	uint64_t pte_ro = mk_l3_pte(pfn_pa(pfn_page), PTE_SLOT11_KRO) & ~PTE_AF;
	uint64_t pte_ro_af = pte_ro | PTE_AF;
	uint64_t pte_rw = mk_l3_pte(pfn_pa(pfn_page), PTE_SLOT3_KRW);

	assert(gl2_pt_xchg_entry(&env.pt, 0, pfn_pa(pfn_l3), 10, pte_ro, 3, &old) == GL2_PT_OK);
	assert(old == 0 && pfn_va(&env, pfn_l3)[10] == pte_ro);
	assert(gl2_fr_valid_cnt(env.frames[pfn_l3]) == 1 &&
	       gl2_fr_ref_cnt(env.frames[pfn_page]) == 0);

	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_l3), 10, 0ULL, pte_rw, 3, &old) ==
	       GL2_PT_ERR_AGAIN);
	assert(old == pte_ro && pfn_va(&env, pfn_l3)[10] == pte_ro);

	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_l3), 10, pte_ro, pte_ro_af, 3, &old) ==
	       GL2_PT_OK);
	assert(old == pte_ro && pfn_va(&env, pfn_l3)[10] == pte_ro_af);

	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_l3), 10, pte_ro_af, pte_rw, 3, &old) ==
	       GL2_PT_OK);
	assert(old == pte_ro_af && gl2_fr_ref_cnt(env.frames[pfn_page]) == 1);

	assert(gl2_pt_cmpxchg_entry(&env.pt, 0, pfn_pa(pfn_l3), 10, pte_rw,
				    mk_l3_pte(pfn_pa(0), PTE_SLOT11_KRO), 3, &old) ==
	       GL2_PT_ERR_ACCES);
	assert(pfn_va(&env, pfn_l3)[10] == pte_rw && gl2_fr_ref_cnt(env.frames[pfn_page]) == 1);

	assert(gl2_pt_xchg_entry(&env.pt, 0, pfn_pa(pfn_l3), 10, 0, 3, &old) == GL2_PT_OK);
	assert(old == pte_rw && gl2_fr_valid_cnt(env.frames[pfn_l3]) == 0 &&
	       gl2_fr_ref_cnt(env.frames[pfn_page]) == 0);

	env_destroy(&env);
}

static void test_switch_user_root_and_abort(void)
{
	struct test_env env;

	env_init(&env);

	const uint64_t pfn_u1 = 90;
	const uint64_t pfn_u2 = 91;
	const uint64_t pfn_k0 = 92;
	const uint64_t pfn_u_l1 = 93;
	const uint64_t pfn_ord = 94;

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u1), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u2), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_k0), GL2_PT_FRAME_PT, 0,
			     GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT) == GL2_PT_OK);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u_l1), GL2_PT_FRAME_PT, 1, 0) == GL2_PT_OK);

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_ord), 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_k0), 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u_l1), 0) == GL2_PT_ERR_ACCES);
	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), 0x100ULL) == GL2_PT_ERR_INVAL);

	uint64_t meta1 = (7ULL << 48) | 1ULL;

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u1), meta1) == GL2_PT_OK);
	assert(env.last_ttbr0 == (meta1 | pfn_pa(pfn_u1)));
	assert(gl2_fr_aux_cnt(env.frames[pfn_u1]) == 1);

	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u1), GL2_PT_FRAME_ORDINARY, 0, 0) ==
	       GL2_PT_ERR_BUSY);

	assert(gl2_pt_switch_user_root(&env.pt, 1, pfn_pa(pfn_u1), meta1) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u1]) == 2);

	uint64_t meta2 = (9ULL << 48);

	assert(gl2_pt_switch_user_root(&env.pt, 0, pfn_pa(pfn_u2), meta2) == GL2_PT_OK);
	assert(gl2_pt_switch_user_root(&env.pt, 1, pfn_pa(pfn_u2), meta2) == GL2_PT_OK);
	assert(gl2_fr_aux_cnt(env.frames[pfn_u1]) == 0 &&
	       gl2_fr_aux_cnt(env.frames[pfn_u2]) == 2);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u1), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

	env.frames[pfn_u_l1] |= GL2_FR_PT_LOCK;
	env.pt.cpus[3].held_pfns[0] = pfn_u_l1;
	env.pt.cpus[3].held_lock_bits = GL2_FR_PT_LOCK;
	env.pt.cpus[3].held_lock_count = 1;
	env.frames[pfn_ord] |= GL2_FR_TYPE_LOCK;
	env.pt.cpus[3].held_range_pfn = pfn_ord;
	env.pt.cpus[3].held_range_count = 1;
	env.pt.adopt_lock = 3U + 1U;

	gl2_pt_abort_cleanup(&env.pt, 3);
	assert((env.frames[pfn_u_l1] & GL2_FR_PT_LOCK) == 0);
	assert((env.frames[pfn_ord] & GL2_FR_TYPE_LOCK) == 0);
	assert(env.pt.adopt_lock == 0);
	assert(gl2_pt_retype(&env.pt, 0, pfn_pa(pfn_u_l1), GL2_PT_FRAME_ORDINARY, 0, 0) == GL2_PT_OK);

	env_destroy(&env);
}

int main(void)
{
	test_version_caps_and_layout_lifecycle();
	test_sprr_slots_and_sw_bits();
	test_retype_and_basic_rules();
	test_approve_exec_and_wx();
	test_l2_blocks();
	test_adopt_walk_and_rollback();
	test_write_batch_all_or_nothing();
	test_xchg_and_cmpxchg();
	test_switch_user_root_and_abort();
	printf("PASS: GL2 page-table monitor validation core host tests\n");
	return 0;
}
