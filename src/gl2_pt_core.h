/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PT_CORE_H__
#define __GL2_PT_CORE_H__

/*
 * Self-contained, freestanding page-table monitor validation core.
 * Depends only on gl2_ptmon_abi.h and freestanding C11 headers; contains no
 * fTPM, bootloader, or OS-specific dependencies.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gl2_ptmon_abi.h"

/* 16 KiB granule, 48-bit VA/PA architectural constants */
#define GL2_PT_ENTRIES_PER_PAGE		2048U
#define GL2_PT_L0_ENTRIES		2U
#define GL2_PT_L2_BLOCK_PAGES		2048ULL
#define GL2_PT_L2_BLOCK_SIZE		(GL2_PT_L2_BLOCK_PAGES << GL2_PT_PAGE_SHIFT)
#define GL2_PT_L2_BLOCK_MASK		(GL2_PT_L2_BLOCK_SIZE - 1ULL)

/* AArch64 Stage-1 descriptor bits */
#define GL2_PTE_VALID			(1ULL << 0)
#define GL2_PTE_TYPE_TABLE_PAGE		(1ULL << 1)
#define GL2_PTE_AP_EL0			(1ULL << 6)  /* AP[1] */
#define GL2_PTE_AP_RO			(1ULL << 7)  /* AP[2] */
#define GL2_PTE_DBM			(1ULL << 51) /* Hardware Dirty Bit Modifier */
#define GL2_PTE_CONT			(1ULL << 52) /* Contiguous TLB hint */
#define GL2_PTE_PXN			(1ULL << 53)
#define GL2_PTE_UXN			(1ULL << 54)

#define GL2_PTE_OA_MASK			0x0000FFFFFFFFC000ULL /* bits [47:14] */
#define GL2_PTE_HIGH_OA_MASK		0x0003000000000000ULL /* bits [49:48] RES0 */
#define GL2_PTE_L2_BLOCK_OA_MASK	0x0000FFFFFE000000ULL /* bits [47:25] */
#define GL2_PTE_L2_BLOCK_LOW_OA		0x0000000001FFC000ULL /* bits [24:14] RES0 */

/* TTBR0_EL1 allowed metadata mask: ASID [63:48] and CnP [0] */
#define GL2_TTBR0_META_MASK		0xFFFF000000000001ULL

/* SPRR permission bitmasks (matches src/hv/hv_sprr.c and src/memory.c) */
#define GL2_SPRR_R			(1U << 2)
#define GL2_SPRR_W			(1U << 1)
#define GL2_SPRR_X			(1U << 0)

/*
 * 64-bit per-frame record layout stored in the dynamically sized frame table
 * (one uint64_t per 16 KiB physical RAM frame, 8 B / 16 KiB = 0.0488% of RAM):
 *
 *   [2:0]   type          (GL2_PT_FRAME_ORDINARY / PT / KERNEL_EXEC / MONITOR)
 *   [3]     PT_LOCK       (serializes PTE edits inside a PT page)
 *   [4]     TYPE_LOCK     (serializes frame type transitions)
 *   [6:5]   pt_level      (0..3, valid when type == PT)
 *   [7]     pt_root_kind  (0 = USER/TTBR0, 1 = KERNEL/TTBR1, when type == PT)
 *   [8]     pt_is_root    (1 if PT page is permitted as a table root)
 *   [35:9]  ref_cnt       (27 bits: w_map_cnt for ORDINARY, parent_ref_cnt for PT,
 *                          x_map_cnt for KERNEL_EXEC, 0 for MONITOR)
 *   [47:36] valid_cnt     (12 bits: 0..2048 valid PTEs in a PT page)
 *   [63:48] aux_cnt       (16 bits: root_pin_cnt for PT)
 */
#define GL2_FR_TYPE_SHIFT		0U
#define GL2_FR_TYPE_MASK		0x7ULL
#define GL2_FR_PT_LOCK			(1ULL << 3)
#define GL2_FR_TYPE_LOCK		(1ULL << 4)
#define GL2_FR_LEVEL_SHIFT		5U
#define GL2_FR_LEVEL_MASK		(0x3ULL << GL2_FR_LEVEL_SHIFT)
#define GL2_FR_ROOT_KIND_BIT		(1ULL << 7)
#define GL2_FR_IS_ROOT_BIT		(1ULL << 8)
#define GL2_FR_REF_SHIFT		9U
#define GL2_FR_REF_MAX			0x7FFFFFFULL
#define GL2_FR_REF_MASK			(GL2_FR_REF_MAX << GL2_FR_REF_SHIFT)
#define GL2_FR_VALID_SHIFT		36U
#define GL2_FR_VALID_MAX		0xFFFULL
#define GL2_FR_VALID_MASK		(GL2_FR_VALID_MAX << GL2_FR_VALID_SHIFT)
#define GL2_FR_AUX_SHIFT		48U
#define GL2_FR_AUX_MAX			0xFFFFULL
#define GL2_FR_AUX_MASK			(GL2_FR_AUX_MAX << GL2_FR_AUX_SHIFT)

static inline uint32_t gl2_fr_type(uint64_t fr)
{
	return (uint32_t)((fr >> GL2_FR_TYPE_SHIFT) & GL2_FR_TYPE_MASK);
}

static inline uint32_t gl2_fr_level(uint64_t fr)
{
	return (uint32_t)((fr & GL2_FR_LEVEL_MASK) >> GL2_FR_LEVEL_SHIFT);
}

static inline uint32_t gl2_fr_root_kind(uint64_t fr)
{
	return (fr & GL2_FR_ROOT_KIND_BIT) ? GL2_PT_ROOT_KERNEL : GL2_PT_ROOT_USER;
}

static inline bool gl2_fr_is_root(uint64_t fr)
{
	return (fr & GL2_FR_IS_ROOT_BIT) != 0;
}

static inline uint32_t gl2_fr_ref_cnt(uint64_t fr)
{
	return (uint32_t)((fr & GL2_FR_REF_MASK) >> GL2_FR_REF_SHIFT);
}

static inline uint32_t gl2_fr_valid_cnt(uint64_t fr)
{
	return (uint32_t)((fr & GL2_FR_VALID_MASK) >> GL2_FR_VALID_SHIFT);
}

static inline uint32_t gl2_fr_aux_cnt(uint64_t fr)
{
	return (uint32_t)((fr & GL2_FR_AUX_MASK) >> GL2_FR_AUX_SHIFT);
}

static inline uint64_t gl2_fr_make(uint32_t type, uint32_t level, uint32_t root_kind,
				   bool is_root, uint32_t ref_cnt, uint32_t valid_cnt,
				   uint32_t aux_cnt)
{
	uint64_t v = ((uint64_t)type & GL2_FR_TYPE_MASK) << GL2_FR_TYPE_SHIFT;

	if (type == GL2_PT_FRAME_PT) {
		v |= ((uint64_t)level & 0x3ULL) << GL2_FR_LEVEL_SHIFT;
		if (root_kind == GL2_PT_ROOT_KERNEL)
			v |= GL2_FR_ROOT_KIND_BIT;
		if (is_root)
			v |= GL2_FR_IS_ROOT_BIT;
		v |= ((uint64_t)valid_cnt & GL2_FR_VALID_MAX) << GL2_FR_VALID_SHIFT;
		v |= ((uint64_t)aux_cnt & GL2_FR_AUX_MAX) << GL2_FR_AUX_SHIFT;
	}
	v |= ((uint64_t)ref_cnt & GL2_FR_REF_MAX) << GL2_FR_REF_SHIFT;
	return v;
}

/*
 * Callback invoked by gl2_pt_approve_exec() for each 16 KiB page before
 * marking it GL2_PT_FRAME_KERNEL_EXEC. Returning 0 approves the page; any
 * non-zero return rejects the entire approve_exec range.
 */
typedef int (*gl2_pt_exec_scan_fn)(uint64_t pa, const void *page_va, void *opaque);

#ifdef GL2_PT_HOST
struct gl2_pt_host_ops {
	void (*tlbi_all)(void *opaque);
	void (*write_ttbr0)(uint64_t ttbr0, void *opaque);
};
#endif

/*
 * Per-CPU monitor-private state. Holds active TTBR0 root PA, anti-TOCTOU
 * batch scratch, and currently held frame lock records so gl2_pt_abort_cleanup()
 * can release them on synchronous fault.
 */
struct gl2_pt_cpu_state {
	uint64_t active_user_root_pa;
	uint64_t held_range_pfn;
	uint64_t held_range_count;
	uint32_t held_lock_count;
	uint32_t held_lock_bits;
	uint64_t held_pfns[GL2_PT_MAX_BATCH];
	struct gl2_pt_batch_entry batch_entries[GL2_PT_MAX_BATCH];
	uint64_t batch_old_ptes[GL2_PT_MAX_BATCH];
};

struct gl2_pt_state {
	uint32_t magic;
	uint32_t active;
	uint32_t layout_set;
	uint32_t adopt_lock;
	struct gl2_pt_boot_info boot;
	uintptr_t phys_map_va_base;
	uintptr_t frame_table_va;
	uint64_t sprr_perm_el1;
	uint64_t sprr_perm_el0;
#ifdef GL2_PT_HOST
	const struct gl2_pt_host_ops *host_ops;
	void *host_opaque;
#endif
	struct gl2_pt_cpu_state cpus[GL2_PT_MAX_CPUS];
};

static inline uint64_t gl2_pt_frame_table_bytes(uint64_t ram_size)
{
	uint64_t frames = ram_size >> GL2_PT_PAGE_SHIFT;
	uint64_t raw = frames * sizeof(uint64_t);

	return (raw + GL2_PT_PAGE_MASK) & ~GL2_PT_PAGE_MASK;
}

static inline uint32_t gl2_pt_sprr_slot(uint64_t pte)
{
	return ((pte & GL2_PTE_AP_RO)  ? 8U : 0U) |
	       ((pte & GL2_PTE_AP_EL0) ? 4U : 0U) |
	       ((pte & GL2_PTE_UXN)    ? 2U : 0U) |
	       ((pte & GL2_PTE_PXN)    ? 1U : 0U);
}

/* Boot initialization, layout verification, and helper setup */
int gl2_pt_init_boot(struct gl2_pt_state *pt, const struct gl2_pt_boot_info *boot);
int gl2_pt_init_state(struct gl2_pt_state *pt, const struct gl2_pt_boot_info *boot,
		      uintptr_t phys_map_va_base, uintptr_t frame_table_va,
		      uint64_t sprr_perm_el1, uint64_t sprr_perm_el0);
int gl2_pt_mark_monitor_range(struct gl2_pt_state *pt, uint64_t pa, uint64_t size);
int gl2_pt_verify_va_range(const struct gl2_pt_state *pt, uint64_t root_pa,
			   uint32_t root_level, uint64_t va_start,
			   uint64_t expected_pa, uint64_t size,
			   bool require_gl_rw_no_el);

/* Core monitor operations (opcodes 0x0100..0x010A) */
int64_t gl2_pt_version(const struct gl2_pt_state *pt, uint64_t hw_features,
		       uint64_t *features_out);
int64_t gl2_pt_get_caps(const struct gl2_pt_state *pt, uint64_t cap_id,
			uint64_t *val_out);
int64_t gl2_pt_set_layout(struct gl2_pt_state *pt, uintptr_t phys_map_va_base,
			  uintptr_t frame_table_va, uint64_t layout_flags,
			  uint64_t sprr_perm_el1, uint64_t sprr_perm_el0);
int64_t gl2_pt_activate_and_adopt(struct gl2_pt_state *pt, uint32_t cpu_id,
				  uint64_t root_pa, uint64_t flags,
				  bool verify_ft_mapping);
int64_t gl2_pt_adopt(struct gl2_pt_state *pt, uint32_t cpu_id,
		     uint64_t root_pa, uint64_t flags);
int64_t gl2_pt_retype(struct gl2_pt_state *pt, uint32_t cpu_id,
		      uint64_t page_pa, uint64_t new_type,
		      uint64_t pt_level, uint64_t pt_flags);
int64_t gl2_pt_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t table_pa, uint64_t index,
			   uint64_t new_pte, uint64_t expected_level);
int64_t gl2_pt_write_batch(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t batch_pa, uint64_t count,
			   uint64_t flags, uint64_t *failed_idx_out);
int64_t gl2_pt_xchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t table_pa, uint64_t index,
			  uint64_t new_pte, uint64_t expected_level,
			  uint64_t *old_pte_out);
int64_t gl2_pt_cmpxchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t table_pa, uint64_t index,
			     uint64_t expected_old_pte, uint64_t new_pte,
			     uint64_t expected_level, uint64_t *actual_old_out);
int64_t gl2_pt_switch_user_root(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t root_pa, uint64_t ttbr0_meta);
int64_t gl2_pt_approve_exec(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t start_pa, uint64_t page_count,
			    uint64_t flags, gl2_pt_exec_scan_fn scan_fn,
			    void *scan_opaque, uint64_t *failed_idx_out);

/* Abort cleanup: releases any per-frame or adopt locks owned by cpu_id */
void gl2_pt_abort_cleanup(struct gl2_pt_state *pt, uint32_t cpu_id);

#endif /* __GL2_PT_CORE_H__ */
