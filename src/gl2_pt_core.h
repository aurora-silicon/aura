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

#ifdef GL2_PTMON_BLOB
void *memcpy(void *dst, const void *src, size_t n);
void *memset(void *dst, int c, size_t n);
#endif

#if defined(__clang__) && __has_attribute(no_outline)
#define GL2_LEAN_OPT_NOOUTLINE __attribute__((no_outline))
#define GL2_LEAN_NOOUTLINE __attribute__((no_outline))
#elif defined(__clang__) && defined(GL2_PTMON_BLOB) && defined(__aarch64__) && \
	!defined(GL2_PT_HOST) && !defined(GL2_FTPM_HOST_TEST)
/* Clang < 19 lacks no_outline; an explicit section prevents MachineOutliner. */
#define GL2_LEAN_OPT_NOOUTLINE
#define GL2_LEAN_NOOUTLINE __attribute__((section(".text.lean")))
#else
#define GL2_LEAN_OPT_NOOUTLINE
#define GL2_LEAN_NOOUTLINE
#endif

#ifdef GL2_PTMON_UNITY
#define GL2_UNITY_LOCAL static __attribute__((noinline, unused))
#define GL2_LEAN_LOCAL static __attribute__((noinline, unused)) GL2_LEAN_NOOUTLINE
#define GL2_UNITY_HELPER static __attribute__((unused))
#define GL2_CLANG_HELPER static __attribute__((unused))
#else
#define GL2_UNITY_LOCAL
#define GL2_LEAN_LOCAL GL2_LEAN_NOOUTLINE
#define GL2_UNITY_HELPER
#define GL2_CLANG_HELPER
#endif

#ifndef GL2_CLANG_SINGLE
#define GL2_CLANG_SINGLE inline __attribute__((always_inline))
#endif

#ifndef GL2_VCAVE
#if defined(GL2_PTMON_BLOB) && defined(__aarch64__) && !defined(GL2_PT_HOST) && !defined(GL2_FTPM_HOST_TEST)
#ifdef __clang__
#define GL2_VCAVE(n) __attribute__((noinline, section(".text.vcave" #n)))
#else
#define GL2_VCAVE(n) __attribute__((noinline, noclone, section(".text.vcave" #n)))
#endif
#else
#define GL2_VCAVE(n) __attribute__((noinline))
#endif
#endif

/* 16 KiB, 4 KiB, and 64 KiB granule 48-bit VA/PA architectural constants */
#define GL2_PT_ENTRIES_PER_PAGE		2048U
#define GL2_PT_L0_ENTRIES		2U
#define GL2_PT_L2_BLOCK_PAGES		2048ULL
#define GL2_PT_L2_BLOCK_SIZE		(GL2_PT_L2_BLOCK_PAGES << GL2_PT_PAGE_SHIFT)
#define GL2_PT_L2_BLOCK_MASK		(GL2_PT_L2_BLOCK_SIZE - 1ULL)

#define GL2_PT_4K_ENTRIES		512U
#define GL2_PT_4K_SUBS_PER_FRAME	4U
#define GL2_PT_4K_L2_BLOCK_PAGES	128ULL   /* 2 MiB = 128 x 16 KiB frames */
#define GL2_PT_4K_L2_BLOCK_SIZE		(1ULL << 21)
#define GL2_PT_4K_L2_BLOCK_MASK		(GL2_PT_4K_L2_BLOCK_SIZE - 1ULL)

#define GL2_PT_64K_L1_ENTRIES		64U
#define GL2_PT_64K_ENTRIES		8192U
#define GL2_PT_64K_FRAMES		4ULL     /* 64 KiB = 4 x 16 KiB frames */
#define GL2_PT_64K_L2_BLOCK_PAGES	32768ULL /* 512 MiB = 32768 x 16 KiB frames */
#define GL2_PT_64K_L2_BLOCK_SIZE	(1ULL << 29)
#define GL2_PT_64K_L2_BLOCK_MASK	(GL2_PT_64K_L2_BLOCK_SIZE - 1ULL)

/* AArch64 Stage-1 descriptor bits */
#define GL2_PTE_VALID			(1ULL << 0)
#define GL2_PTE_TYPE_TABLE_PAGE		(1ULL << 1)
#define GL2_PTE_AP_EL0			(1ULL << 6)  /* AP[1] */
#define GL2_PTE_AP_RO			(1ULL << 7)  /* AP[2] */
#define GL2_PTE_SH_IS			(3ULL << 8)  /* Inner Shareable */
#define GL2_PTE_AF			(1ULL << 10) /* Access Flag */
#define GL2_PTE_NG			(1ULL << 11) /* Non-Global (ASID-tagged) */
#define GL2_PTE_DBM			(1ULL << 51) /* Hardware Dirty Bit Modifier */
#define GL2_PTE_CONT			(1ULL << 52) /* Contiguous TLB hint */
#define GL2_PTE_PXN			(1ULL << 53)
#define GL2_PTE_UXN			(1ULL << 54)
/* Hierarchical table attributes [63:59]: NSTable, APTable, UXNTable, PXNTable */
#define GL2_PTE_TABLE_ATTR_MASK		0xF800000000000000ULL

#define GL2_PTE_OA_MASK			0x0000FFFFFFFFC000ULL /* 16K OA [47:14] */
#define GL2_PTE_L0_16K_OA_MASK		0x0000FFFFFFFFFFF0ULL /* 16K L0 2-entry root OA [47:4] */
#define GL2_PT_L0_16K_MASK		0xFULL                /* 16-byte natural align for 16K L0 */
#define GL2_PTE_4K_OA_MASK		0x0000FFFFFFFFF000ULL /* 4K OA [47:12] */
#define GL2_PTE_64K_OA_MASK		0x0000FFFFFFFF0000ULL /* 64K OA [47:16] */
#define GL2_PTE_64K_LOW_OA		0x000000000000F000ULL /* 64K bits [15:12] RES0 (DS=0) */
#define GL2_PTE_HIGH_OA_MASK		0x0003000000000000ULL /* bits [49:48] RES0 */
#define GL2_PTE_L2_BLOCK_OA_MASK	0x0000FFFFFE000000ULL /* 16K L2 32 MiB [47:25] */
#define GL2_PTE_L2_BLOCK_LOW_OA		0x0000000001FFC000ULL /* bits [24:14] RES0 */
#define GL2_PTE_4K_L2_BLOCK_OA_MASK	0x0000FFFFFFE00000ULL /* 4K L2 2 MiB [47:21] */
#define GL2_PTE_4K_L2_BLOCK_LOW_OA	0x00000000001FF000ULL /* bits [20:12] RES0 */
#define GL2_PTE_64K_L2_BLOCK_OA_MASK	0x0000FFFFE0000000ULL /* 64K L2 512 MiB [47:29] */
#define GL2_PTE_64K_L2_BLOCK_LOW_OA	0x000000001FFFF000ULL /* bits [28:12] RES0 */
/* Bits forbidden in WRITE_RANGE CHPROT clear/set masks: VALID, TYPE, OA[49:12] */
#define GL2_PTE_CHPROT_FORBIDDEN_MASK	(GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE | \
					 0x0003FFFFFFFFF000ULL)

/* AArch64 Stage-2 descriptor permission bits */
#define GL2_S2PTE_READ			(1ULL << 6)  /* S2AP[1] */
#define GL2_S2PTE_WRITE			(1ULL << 7)  /* S2AP[2] */

/* TTBR0_EL1 and VTTBR_EL2 allowed metadata masks: ASID/VMID [63:48] and CnP [0] */
#define GL2_TTBR0_META_MASK		0xFFFF000000000001ULL
#define GL2_VTTBR_META_MASK		0xFFFF000000000001ULL

/* TCR_EL1 / SCTLR_EL1 / HCR_EL2 / VTCR_EL2 validation masks */
#define GL2_TCR_T0SZ_MASK		0x3FULL
#define GL2_TCR_EPD0			(1ULL << 7)
#define GL2_TCR_TG0_MASK		(0x3ULL << 14)
#define GL2_TCR_TG0_4K			(0x0ULL << 14)
#define GL2_TCR_TG0_64K			(0x1ULL << 14)
#define GL2_TCR_TG0_16K			(0x2ULL << 14)
#define GL2_TCR_T1SZ_SHIFT		16U
#define GL2_TCR_T1SZ_MASK		(0x3FULL << 16)
#define GL2_TCR_A1			(1ULL << 22)
#define GL2_TCR_EPD1			(1ULL << 23)
#define GL2_TCR_TG1_MASK		(0x3ULL << 30)
#define GL2_TCR_TG1_16K			(0x1ULL << 30)
#define GL2_TCR_DS			(1ULL << 59)

#define GL2_SCTLR_M			(1ULL << 0)
#define GL2_SCTLR_C			(1ULL << 2)

#define GL2_HCR_VM			(1ULL << 0)
#define GL2_HCR_TGE			(1ULL << 27)
#define GL2_HCR_E2H			(1ULL << 34)

#define GL2_VTCR_T0SZ_MASK		0x3FULL
#define GL2_VTCR_SL0_SHIFT		6U
#define GL2_VTCR_SL0_MASK		(0x3ULL << 6)
#define GL2_VTCR_IRGN0_MASK		(0x3ULL << 8)
#define GL2_VTCR_ORGN0_MASK		(0x3ULL << 10)
#define GL2_VTCR_SH0_MASK		(0x3ULL << 12)
#define GL2_VTCR_TG0_MASK		(0x3ULL << 14)
#define GL2_VTCR_TG0_16K		(0x2ULL << 14)
#define GL2_VTCR_PS_SHIFT		16U
#define GL2_VTCR_PS_MASK		(0x7ULL << 16)
#define GL2_VTCR_PS_MAX_48B		5U
#define GL2_VTCR_VS			(1ULL << 19)
#define GL2_VTCR_HA			(1ULL << 21)
#define GL2_VTCR_RES1			(1ULL << 31)
#define GL2_VTCR_DS			(1ULL << 32)
#define GL2_VTCR_SL2			(1ULL << 33)
/*
 * Strict VTCR_EL2 allowlist for 16 KiB Stage-2 without LPA2/DS:
 *   T0SZ[5:0], SL0[7:6], IRGN0[9:8], ORGN0[11:10], SH0[13:12], TG0[15:14],
 *   PS[18:16], VS[19], HA[21], RES1[31].
 * Rejects HD[22], HWU59..62[28:25], NSW/NSA[30:29], DS[32], SL2[33],
 * S2PIE/S2POE/D128, and all other reserved or unsupported bits.
 */
#define GL2_VTCR_ALLOWED_MASK		(GL2_VTCR_T0SZ_MASK | GL2_VTCR_SL0_MASK | \
					 GL2_VTCR_IRGN0_MASK | GL2_VTCR_ORGN0_MASK | \
					 GL2_VTCR_SH0_MASK | GL2_VTCR_TG0_MASK | \
					 GL2_VTCR_PS_MASK | GL2_VTCR_VS | \
					 GL2_VTCR_HA | GL2_VTCR_RES1)

/* TCR_EL1 masks for monitor-owned TTBR0 (EPD0=0, TG0=16K, T0SZ=16, IS WB-WA; preserves A1) */
#define GL2_MON_TCR_CLR			0x0000FFBFULL
#define GL2_MON_TCR_SET			0x0000B510ULL

/* Fixed byte offsets inside struct gl2_pt_state read by entry/abort assembly */
#define GL2_PT_OFF_MON_TTBR0		0x10U
#define GL2_PT_OFF_MON_TCR_CLR		0x18U
#define GL2_PT_OFF_MON_TCR_SET		0x20U
#define GL2_PT_OFF_SETUP_CPU_MASK	0x28U
#define GL2_PT_OFF_PANIC_ENTRY_VA	0x48U
#define GL2_PT_OFF_PANIC_ARG		0x50U
#define GL2_PT_OFF_HOST_HCR_EL2		0x78U
#define GL2_PT_OFF_HOST_VBAR_EL1	0x88U

/* Monitor carveout sub-region offsets (v2 464 KiB layout) */
#define GL2_MON_WIN_TOTAL_SIZE		0x74000ULL
#define GL2_MON_WIN_CODE_END		0x20000ULL
#define GL2_MON_WIN_STATE_END		0x40000ULL
#define GL2_MON_WIN_RO_END		0x50000ULL
#define GL2_MON_WIN_MBOX_END		0x54000ULL

/* Maximum ancestor path slots (L0..L2) frozen for the monitor upper-half window */
#define GL2_PT_MAX_FROZEN_PATH		8U

/* SPRR permission bitmasks (matches src/hv/hv_sprr.c and src/memory.c) */
#define GL2_SPRR_R			(1U << 2)
#define GL2_SPRR_W			(1U << 1)
#define GL2_SPRR_X			(1U << 0)

/*
 * 64-bit per-frame record layout stored in the dynamically sized frame table
 * (one uint64_t per 16 KiB physical RAM frame, 8 B / 16 KiB = 0.0488% of RAM;
 *  ZERO extra memory for 4 KiB and 64 KiB alternate user granules and reserved
 *  DMA frame types):
 *
 *   Wide-ref leaf types (ORDINARY, KERNEL_EXEC — never PT/root/frozen):
 *   [3:0]   type          (0=ORDINARY, 2=KERNEL_EXEC)
 *   [4]     reserved 0    (PT_LOCK unused)
 *   [5]     TYPE_LOCK     (serializes frame type transitions)
 *   [10:6]  reserved 0    (level/root_kind/is_root/FROZEN unused)
 *   [63:11] ref_cnt       (53 bits: w_map_cnt / x_map_cnt; max 2^53 - 1)
 *
 *   Standard PT / DMA types (PT, MONITOR, S2_PT, USER_64K_PT,
 *                            reserved DART_PT / GPU_UAT_PT / NVMMU_TCB):
 *   [3:0]   type          (1, 3, 4, 6; 7..9 reserved DMA)
 *   [4]     PT_LOCK       (serializes PTE edits inside a PT page; head for 64K)
 *   [5]     TYPE_LOCK     (serializes frame type transitions)
 *   [7:6]   pt_level      (0..3 for PT/S2_PT; 1..3 for USER_64K_PT)
 *   [8]     pt_root_kind  (PT: 0=USER, 1=KERNEL; USER_64K_PT: 0=head, 1=tail)
 *   [9]     pt_is_root    (1 if PT/S2_PT/USER_64K_PT head may be a table root)
 *   [10]    FROZEN        (1 if PT page maps the monitor window: immutable)
 *   [35:11] ref_cnt       (25 bits: parent_ref_cnt / reserved DMA)
 *   [47:36] valid_cnt     (12 bits: 0..2048 valid PTEs in this 16 KiB page/quarter)
 *   [63:48] aux_cnt       (16 bits: root_pin_cnt for PT/S2_PT/USER_64K_PT head)
 *
 *   GL2_PT_FRAME_USER_4K_PT (type == 5, four 4 KiB user sub-tables per 16 KiB frame):
 *   [3:0]   type = 5
 *   [4]     PT_LOCK       (serializes PTE edits across the 4 sub-tables)
 *   [5]     TYPE_LOCK     (serializes frame and sub-table type transitions)
 *   [21:6]  sub_meta      (4 x 4-bit nibbles, s=0..3 at bit 6+4*s:
 *                          [1:0]=level(0..3), [2]=is_root, [3]=typed)
 *   [35:22] ref_cnt       (14 bits: sum of parent_ref_cnt across the 4 sub-tables)
 *   [47:36] valid_cnt     (12 bits: sum of valid PTEs across the 4 sub-tables, <=2048)
 *   [63:48] aux_cnt       (16 bits: sum of root_pin_cnt across the 4 sub-tables)
 */
#define GL2_FR_TYPE_SHIFT		0U
#define GL2_FR_TYPE_MASK		0xFULL
#define GL2_FR_PT_LOCK			(1ULL << 4)
#define GL2_FR_TYPE_LOCK		(1ULL << 5)
#define GL2_FR_LEVEL_SHIFT		6U
#define GL2_FR_LEVEL_MASK		(0x3ULL << GL2_FR_LEVEL_SHIFT)
#define GL2_FR_ROOT_KIND_BIT		(1ULL << 8)
#define GL2_FR_64K_TAIL			(1ULL << 8)
#define GL2_FR_DART2			(1ULL << 8)
#define GL2_FR_NVMMU_PRP		(1ULL << 8)
#define GL2_FR_UAT_RESERVED		(1ULL << 8)
#define GL2_FR_IS_ROOT_BIT		(1ULL << 9)
#define GL2_FR_FROZEN			(1ULL << 10)
#define GL2_FR_REF_SHIFT		11U
#define GL2_FR_REF_MAX			0x1FFFFFFULL
#define GL2_FR_REF_MASK			(GL2_FR_REF_MAX << GL2_FR_REF_SHIFT)
#define GL2_FR_WIDE_REF_MAX		0x001FFFFFFFFFFFFFULL
#define GL2_FR_WIDE_REF_MASK		(GL2_FR_WIDE_REF_MAX << GL2_FR_REF_SHIFT)
#define GL2_FR_4K_SUB_BASE_SHIFT	6U
#define GL2_FR_4K_SUB_MASK		0xFULL
#define GL2_FR_4K_SUB_TYPED		0x8U
#define GL2_FR_4K_SUB_ROOT		0x4U
#define GL2_FR_4K_SUB_LVL_MASK		0x3U
#define GL2_FR_4K_REF_SHIFT		22U
#define GL2_FR_4K_REF_MAX		0x3FFFULL
#define GL2_FR_4K_REF_MASK		(GL2_FR_4K_REF_MAX << GL2_FR_4K_REF_SHIFT)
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

static inline bool gl2_fr_is_frozen(uint64_t fr)
{
	/* Bit 9 is sub1.level[0] in GL2_PT_FRAME_USER_4K_PT; only non-4K frames can be frozen */
	return gl2_fr_type(fr) != GL2_PT_FRAME_USER_4K_PT && (fr & GL2_FR_FROZEN) != 0;
}

static inline bool gl2_fr_has_wide_ref(uint32_t type)
{
	return type == GL2_PT_FRAME_ORDINARY || type == GL2_PT_FRAME_KERNEL_EXEC;
}

static inline uint64_t gl2_fr_ref_cnt(uint64_t fr)
{
	uint32_t type = gl2_fr_type(fr);

	if (gl2_fr_has_wide_ref(type))
		return (fr & GL2_FR_WIDE_REF_MASK) >> GL2_FR_REF_SHIFT;
	if (type == GL2_PT_FRAME_USER_4K_PT)
		return (fr & GL2_FR_4K_REF_MASK) >> GL2_FR_4K_REF_SHIFT;
	return (fr & GL2_FR_REF_MASK) >> GL2_FR_REF_SHIFT;
}

static inline uint64_t gl2_fr_ref_max(uint32_t type)
{
	if (gl2_fr_has_wide_ref(type))
		return GL2_FR_WIDE_REF_MAX;
	return (type == GL2_PT_FRAME_USER_4K_PT) ? GL2_FR_4K_REF_MAX : GL2_FR_REF_MAX;
}

static inline uint64_t gl2_fr_with_ref_cnt(uint64_t fr, uint64_t new_ref)
{
	uint32_t type = gl2_fr_type(fr);

	if (gl2_fr_has_wide_ref(type))
		return (fr & ~GL2_FR_WIDE_REF_MASK) |
		       ((new_ref & GL2_FR_WIDE_REF_MAX) << GL2_FR_REF_SHIFT);
	if (type == GL2_PT_FRAME_USER_4K_PT)
		return (fr & ~GL2_FR_4K_REF_MASK) |
		       ((new_ref & GL2_FR_4K_REF_MAX) << GL2_FR_4K_REF_SHIFT);
	return (fr & ~GL2_FR_REF_MASK) |
	       ((new_ref & GL2_FR_REF_MAX) << GL2_FR_REF_SHIFT);
}

static inline uint32_t gl2_fr_4k_sub_meta(uint64_t fr, uint32_t sub_idx)
{
	return (uint32_t)((fr >> (GL2_FR_4K_SUB_BASE_SHIFT + (sub_idx * 4U))) &
			  GL2_FR_4K_SUB_MASK);
}

static inline bool gl2_fr_4k_sub_is_typed(uint64_t fr, uint32_t sub_idx)
{
	return (gl2_fr_4k_sub_meta(fr, sub_idx) & GL2_FR_4K_SUB_TYPED) != 0;
}

static inline bool gl2_fr_4k_sub_is_root(uint64_t fr, uint32_t sub_idx)
{
	return (gl2_fr_4k_sub_meta(fr, sub_idx) & GL2_FR_4K_SUB_ROOT) != 0;
}

static inline uint32_t gl2_fr_4k_sub_level(uint64_t fr, uint32_t sub_idx)
{
	return gl2_fr_4k_sub_meta(fr, sub_idx) & GL2_FR_4K_SUB_LVL_MASK;
}

static inline uint64_t gl2_fr_4k_set_sub(uint64_t fr, uint32_t sub_idx,
					 uint32_t level, bool is_root)
{
	uint32_t shift = GL2_FR_4K_SUB_BASE_SHIFT + (sub_idx * 4U);
	uint64_t nib = (uint64_t)(GL2_FR_4K_SUB_TYPED |
				  (is_root ? GL2_FR_4K_SUB_ROOT : 0U) |
				  (level & GL2_FR_4K_SUB_LVL_MASK));

	return (fr & ~(GL2_FR_4K_SUB_MASK << shift)) | (nib << shift);
}

static inline uint32_t gl2_fr_valid_cnt(uint64_t fr)
{
	if (gl2_fr_has_wide_ref(gl2_fr_type(fr)))
		return 0U;
	return (uint32_t)((fr & GL2_FR_VALID_MASK) >> GL2_FR_VALID_SHIFT);
}

static inline uint32_t gl2_fr_aux_cnt(uint64_t fr)
{
	if (gl2_fr_has_wide_ref(gl2_fr_type(fr)))
		return 0U;
	return (uint32_t)((fr & GL2_FR_AUX_MASK) >> GL2_FR_AUX_SHIFT);
}

static inline bool gl2_fr_is_pt_type(uint32_t type)
{
	return type == GL2_PT_FRAME_PT || type == GL2_PT_FRAME_S2_PT ||
	       type == GL2_PT_FRAME_USER_4K_PT || type == GL2_PT_FRAME_USER_64K_PT;
}

static inline bool gl2_fr_is_dart2(uint64_t fr)
{
	return (fr & GL2_FR_DART2) != 0;
}

static inline bool gl2_fr_is_nvmmu_prp(uint64_t fr)
{
	return (fr & GL2_FR_NVMMU_PRP) != 0;
}

static inline bool gl2_fr_is_uat_reserved(uint64_t fr)
{
	return (fr & GL2_FR_UAT_RESERVED) != 0;
}

static inline bool gl2_fr_is_dma_reserved_type(uint32_t type)
{
	return type == GL2_PT_FRAME_DART_PT ||
	       type == GL2_PT_FRAME_GPU_UAT_PT ||
	       type == GL2_PT_FRAME_NVMMU_TCB;
}

static inline uint64_t gl2_fr_make(uint32_t type, uint32_t level, uint32_t root_kind,
				   bool is_root, uint64_t ref_cnt, uint32_t valid_cnt,
				   uint32_t aux_cnt)
{
	uint64_t v = ((uint64_t)type & GL2_FR_TYPE_MASK) << GL2_FR_TYPE_SHIFT;

	if (type == GL2_PT_FRAME_PT || type == GL2_PT_FRAME_S2_PT ||
	    type == GL2_PT_FRAME_USER_64K_PT || type == GL2_PT_FRAME_DART_PT ||
	    type == GL2_PT_FRAME_NVMMU_TCB || type == GL2_PT_FRAME_GPU_UAT_PT) {
		v |= ((uint64_t)level & 0x3ULL) << GL2_FR_LEVEL_SHIFT;
		if (type == GL2_PT_FRAME_PT && root_kind == GL2_PT_ROOT_KERNEL)
			v |= GL2_FR_ROOT_KIND_BIT;
		if (type == GL2_PT_FRAME_USER_64K_PT && root_kind != 0)
			v |= GL2_FR_64K_TAIL;
		if (type == GL2_PT_FRAME_DART_PT && root_kind != 0)
			v |= GL2_FR_DART2;
		if (type == GL2_PT_FRAME_NVMMU_TCB && root_kind != 0)
			v |= GL2_FR_NVMMU_PRP;
		if (type == GL2_PT_FRAME_GPU_UAT_PT && root_kind != 0)
			v |= GL2_FR_UAT_RESERVED;
		if (is_root)
			v |= GL2_FR_IS_ROOT_BIT;
		v |= ((uint64_t)valid_cnt & GL2_FR_VALID_MAX) << GL2_FR_VALID_SHIFT;
		v |= ((uint64_t)aux_cnt & GL2_FR_AUX_MAX) << GL2_FR_AUX_SHIFT;
	}
	return gl2_fr_with_ref_cnt(v, ref_cnt);
}

typedef int (*gl2_pt_exec_scan_fn)(uint64_t pa, const void *page_va, void *opaque);
typedef void (*gl2_pt_arm_hw_fn)(void *opaque);

/* Snapshot of calling CPU system registers passed into gl2_pt_arm_cpu() */
struct gl2_pt_arm_regs {
	uint64_t tcr_el1;
	uint64_t sctlr_el1;
	uint64_t mair_el1;
	uint64_t hcr_el2;
	uint64_t hcrx_el2;
	uint64_t hacr_el2;
	uint64_t vbar_el1;
	uint64_t ttbr0_el1;
	uint64_t ttbr1_el1;
	uint64_t sprr_perm_el1;
	uint64_t sprr_perm_el0;
	uint64_t sprr_umask0;
	uint32_t sprr_el1_locked;
	uint32_t sprr_el0_locked;
};

#ifdef GL2_PT_HOST
struct gl2_pt_host_ops {
	void (*tlbi_all)(void *opaque);
	void (*tlbi_local)(void *opaque);
	void (*write_ttbr0)(uint64_t ttbr0, void *opaque);
	void (*write_ttbr1)(uint64_t ttbr1, void *opaque);
	void (*write_tcr)(uint64_t tcr, void *opaque);
	void (*write_sctlr)(uint64_t sctlr, void *opaque);
	void (*write_mair)(uint64_t mair, void *opaque);
	void (*write_hcr)(uint64_t hcr, void *opaque);
	void (*write_hcrx)(uint64_t hcrx, void *opaque);
	void (*write_vbar)(uint64_t vbar, void *opaque);
	void (*write_vttbr)(uint64_t vttbr, void *opaque);
	void (*write_vtcr)(uint64_t vtcr, void *opaque);
	void (*write_pan)(uint64_t pan, void *opaque);
	void (*write_sprr_el0)(uint64_t sprr_perm_el0, void *opaque);
	uint64_t (*read_hcr)(void *opaque);
	uint64_t (*read_vttbr)(void *opaque);
	uint64_t (*read_vtcr)(void *opaque);
	uint64_t (*read_pan)(void *opaque);
	void (*s2_tlbi)(uint64_t vttbr, uint64_t tlbi_op,
			uint64_t arg0, uint64_t arg1, void *opaque);
	void (*s2_tlbi_vtcr)(uint64_t vtcr, void *opaque);
	uint64_t (*at_exec)(const struct gl2_pt_at_req *req, void *opaque);
	void (*sync_icache)(const void *addr, size_t len, void *opaque);
	int (*mmio_va_to_pa)(uint64_t mmio_va, uint64_t *pa_out,
			     uint64_t *pte_out, void *opaque);
	uint32_t (*mmio_read32)(uint64_t mmio_va, uint64_t pa, void *opaque);
	void (*mmio_write32)(uint64_t mmio_va, uint64_t pa, uint32_t val, void *opaque);
	void (*mmio_write64)(uint64_t mmio_va, uint64_t pa, uint64_t val, void *opaque);
};
#endif

/* DMA MMIO mediation registry and active DART TTBR root pin tracker */
#define GL2_PT_DMA_MMIO_KIND_NONE	0U
#define GL2_PT_DMA_MMIO_KIND_DART	1U
#define GL2_PT_DMA_MMIO_KIND_SART	2U
#define GL2_PT_DMA_MMIO_KIND_NVMMU	3U
#define GL2_PT_DMA_MMIO_KIND_CPU_RESET	4U /* CPU reset-vector register page; always RO_ONLY */
#define GL2_PT_DMA_MMIO_KIND_SEP_MBOX	5U /* SEP ASC mailbox v4 register window */

#define GL2_SEP_F_SKS_OOL_LIVE		(1U << 0)
#define GL2_SEP_F_MBOX_PRESENT		(1U << 1)

/* Internal monitor state flags in gl2_pt_dma_mmio_range.state */
#define GL2_DMA_MMIO_S_SCANNING		(1U << 0) /* Alias scan in progress; visible to overlap, not MMIO write */
#define GL2_DMA_MMIO_S_READY		(1U << 1) /* Claimed and usable for WRITE_MMIO32 */
#define GL2_DMA_MMIO_S_UNMEDIATED	(1U << 2) /* Exempt by loader inventory policy */
#define GL2_DMA_MMIO_S_HAS_CTC		(1U << 3) /* T8110 PARAMS2.CTC bit 4 set */
#define GL2_DMA_MMIO_S_BOOT_INV		(1U << 4) /* Populated by loader boot inventory */
#define GL2_DMA_MMIO_S_MON_MAPPED	(1U << 5) /* Mapped into monitor mon_ttbr0 */
#define GL2_DMA_MMIO_S_SART_SNAP	(1U << 6) /* SART boot entries snapshotted */
#define GL2_DMA_MMIO_S_PROBED		(1U << 7) /* Probed unlocked at install/handoff */
#define GL2_DMA_MMIO_S_DEFER_USB	(1U << 8) /* Deferred USB DART, decided at ADOPT */
#define GL2_DMA_MMIO_S_ADOPTED		(1U << 9) /* DART processed and pinned by ADOPT finalize */
#define GL2_DMA_MMIO_S_FAULTED		(1U << 10) /* Latched faulted after unrecoverable TTBR mismatch */
#define GL2_DMA_MMIO_S_RO_ONLY		(1U << 11) /* Disabled compat sealed read-only; never claimed/probed */

/* One bit per PMGR word. Word zero is the sole direct domain. */
#define GL2_PT_PROBE_MAX_PDS 8U

enum gl2_usb_power {
	GL2_USB_ACTIVE,
	GL2_USB_GATED,
	GL2_USB_UNSAFE,
};

struct gl2_usb_pd {
	uint8_t firmware;  /* Recorded for topology and diagnostics only. */
	uint8_t always_on; /* Must be active even when the direct domain is off. */
	uint8_t cio_gated; /* USB4 CIO/NHI/thunderbolt-switch DART without firmware-owned PD. */
};

static inline bool gl2_usb_pd_tracked(const struct gl2_usb_pd *pd)
{
	return (pd->firmware | pd->cio_gated) != 0U;
}

/* ACTUAL reports power on the driver-owned domains. Reject a transition,
 * reset or disable even if the state field still reads ACTIVE.
 */
#define GL2_USB_PS_ACTUAL      (0xfU << 4)
#define GL2_USB_PS_RESET       (1U << 31)
#define GL2_USB_PS_RESET_REQ   (1U << 12)
#define GL2_USB_PS_BUSY        (1U << 11)
#define GL2_USB_PS_DISABLE     (1U << 10)
#define GL2_USB_PS_UNSTABLE    (GL2_USB_PS_RESET | \
				GL2_USB_PS_RESET_REQ | GL2_USB_PS_BUSY | GL2_USB_PS_DISABLE)

static inline bool gl2_usb_ps_active(uint32_t word)
{
	return (word & (GL2_USB_PS_UNSTABLE | GL2_USB_PS_ACTUAL)) == GL2_USB_PS_ACTUAL;
}

/* Only PWRGATE on the direct domain guarantees loss of DART state. */
#ifdef GL2_PTMON_UNITY
static __attribute__((noinline, unused)) enum gl2_usb_power
#else
static inline enum gl2_usb_power
#endif
gl2_pt_usb_power(const uint32_t *words, uint32_t count,
		 struct gl2_usb_pd policy, uint32_t *bad)
{
	bool gated = (words[0] & GL2_USB_PS_ACTUAL) == 0U;

	for (uint32_t i = 0; i < count; i++) {
		if ((policy.firmware & (1U << i)) || gl2_usb_ps_active(words[i]) ||
		    (gated && !(policy.always_on & (1U << i)) &&
		     !(words[i] & (GL2_USB_PS_UNSTABLE | GL2_USB_PS_ACTUAL))))
			continue;
		if (bad)
			*bad = i;
		return GL2_USB_UNSAFE;
	}
	return gated ? GL2_USB_GATED : GL2_USB_ACTIVE;
}

struct gl2_pt_dma_mmio_range {
	uint64_t pa_base;
	uint64_t stream_select; /* Last T8020/T6000/USB4 STREAM_SELECT bitmap */
	uint64_t remap_targets; /* SIDs targeted by REMAP_ENABLE (require all-SID flush) */
	uint32_t size;
	uint32_t mon_va_off;    /* Byte offset from GL2_PT_MON_MMIO_VA_BASE */
	uint16_t kind;
	uint16_t flags;
	uint16_t tlbi_pending;  /* Queued tlbi_pins[] referencing this DART */
	uint16_t state;         /* GL2_DMA_MMIO_S_* */
	uint16_t tun_start;     /* First index in pt->dma.tunables[] */
	uint16_t tun_count;     /* Number of loader-verified tunables for this DART */
	uint8_t reason;         /* GL2_DMA_INV_REASON_* */
	uint8_t pd_count;       /* Number of PMGR PS regs in pt->dma.pd_psregs[] */
	uint16_t pd_start;      /* First index in pt->dma.pd_psregs[] */
};

/*
 * Deferred DART IOTLB pin release record: keeps a DMA-derived refcount
 * (ORDINARY leaf, child DART_PT link, or root TTBR aux_cnt) pinned until
 * every active TTBR slot in need_pins[4] completes a verified DART TLB flush
 * (and, for non-leaf pins on CTC-equipped DARTs, every DART in need_ctc[2]
 * completes a verified CTC flush).
 */
struct gl2_pt_dma_tlbi_pin {
	uint32_t pfn_and_kind; /* [29:0]=start_pfn, bit 30=is_dart_pt, bit 31=is_aux */
	uint16_t count;        /* Number of contiguous PFNs (>= 1) */
	uint16_t pad;
	uint64_t seq;          /* Monotonic tlbi_seq assigned when queued */
	uint64_t need_pins[4]; /* 256-bit mask matching ttbr_pins[0..255] */
	uint64_t need_ctc[2];  /* 128-bit mask matching mmio[0..127] */
};

#define GL2_PT_MAX_DMA_SART_PINS	64U
#define GL2_PT_MAX_DMA_TUNABLES		1024U
#define GL2_PT_MAX_DMA_LEAF_MMIO	128U
#define GL2_PT_MAX_DMA_DEFER_LEAF	16U
#define GL2_PT_MAX_DMA_PD_REGS		128U

/*
 * A CPU reset-vector register the loader found without a hardware lock. Its page
 * is in mmio[] as GL2_PT_DMA_MMIO_KIND_CPU_RESET; ADOPT checks the value.
 */
struct gl2_pt_dma_reset_vec {
	uint64_t reg_pa;
	uint64_t mask;  /* Bits that decide where the core resets to */
	uint64_t value; /* What the loader left there, under mask */
};

struct gl2_pt_dma_tunable {
	uint32_t offset;
	uint32_t mask;
	uint32_t value;
};

struct gl2_pt_dma_leaf_mmio {
	uint64_t pa_base;
	uint64_t size;
};

/*
 * ANS2 NVMMU controller state: tracks programmed ASQ/IOSQ TCB table PAs,
 * optional read-only CC/CSTS status address range in mon_ttbr0, and 64
 * unified tag slots (packed: [63:32]=shadow_prp_pfn, [27:16]=nprps,
 * [1]=qid, [0]=active).
 */
struct gl2_pt_dma_nvmmu_ctrl {
	uint64_t tcb_pa[2];
	uint64_t status_pa;
	uint32_t status_mon_va_off;
	uint16_t mmio_idx;
	uint8_t active;
	uint8_t num_tcbs;
	uint8_t has_status;
	uint8_t coherent;
	uint8_t pad[2];
	uint64_t slots[GL2_PT_NVMMU_MAX_TAGS];
	uint64_t slot_prp1[GL2_PT_NVMMU_MAX_TAGS];
	uint64_t slot_prp2[GL2_PT_NVMMU_MAX_TAGS];
};

struct gl2_pt_dma_nvmmu_status_inv {
	uint64_t nvmmu_pa;
	uint64_t status_pa;
	uint8_t coherent;
	uint8_t pad[7];
};

struct gl2_pt_dma_defer_leaf {
	uint64_t pa_base;
	uint64_t size;
	uint32_t mmio_idx; /* Deferred USB DART that owns this conditional leaf range */
	uint32_t pad;
};

#define GL2_SART_PIN_ACTIVE		(1U << 0)
#define GL2_SART_PIN_BOOT		(1U << 1)

struct gl2_pt_dma_sart_pin {
	uint64_t pa_start;
	uint64_t size;
	uint16_t mmio_idx;
	uint8_t entry_idx;
	uint8_t flags;     /* GL2_SART_PIN_ACTIVE | GL2_SART_PIN_BOOT */
	uint32_t boot_cfg; /* Exact hardware flags field when BOOT is set */
};

struct gl2_pt_dma_state {
	uint32_t lock;
	uint32_t reg_lock;
	uint32_t mmio_count;
	uint32_t ttbr_pin_count;
	uint32_t tlbi_pin_count;
	uint32_t mon_mmio_next_slot;
	uint32_t sart_pin_count;
	uint32_t inventory_sealed; /* 1 once loader finishes populating boot DMA inventory */
	uint32_t tunable_count;    /* Used entries in tunables[] */
	uint32_t tunable_overflow; /* 1 if FDT contained more tunables than fit */
	uint32_t leaf_mmio_count;  /* Used entries in leaf_mmio[] */
	uint32_t defer_leaf_count; /* Used entries in defer_leaf_mmio[] */
	uint32_t pd_psreg_count;   /* Used entries in pd_psregs[] */
	uint32_t nvmmu_count;      /* Active claimed entries in nvmmu[] */
	uint32_t nvmmu_status_count; /* Loader-recorded NVMMU -> status PA pairs */
	uint64_t mon_mmio_l3_pa;
	uint64_t tlbi_seq;
	struct gl2_pt_dma_mmio_range mmio[GL2_PT_MAX_DMA_MMIO];
	/* Packed TTBR pin: [63:32]=root_pfn, [31:16]=reg_off, [15:8]=mmio_idx, [1]=zombie, [0]=used */
	uint64_t ttbr_pins[GL2_PT_MAX_DMA_TTBR_PINS];
	struct gl2_pt_dma_tlbi_pin tlbi_pins[GL2_PT_MAX_DMA_TLBI_PINS];
	struct gl2_pt_dma_sart_pin sart_pins[GL2_PT_MAX_DMA_SART_PINS];
	struct gl2_pt_dma_tunable tunables[GL2_PT_MAX_DMA_TUNABLES];
	struct gl2_pt_dma_leaf_mmio leaf_mmio[GL2_PT_MAX_DMA_LEAF_MMIO];
	struct gl2_pt_dma_defer_leaf defer_leaf_mmio[GL2_PT_MAX_DMA_DEFER_LEAF];
	uint64_t pd_psregs[GL2_PT_MAX_DMA_PD_REGS];
	/* Monitor-private ADOPT samples in the same order as pd_psregs. */
	uint32_t usb_adopt_ps[GL2_PT_MAX_DMA_PD_REGS];
	/* Nonzero only for a single USB domain under firmware-owned parents. */
	struct gl2_usb_pd usb_pd[GL2_PT_MAX_DMA_MMIO];
	/* First bank index + 1 for each USB fabric controller, zero otherwise. */
	uint8_t usb_group[GL2_PT_MAX_DMA_MMIO];
	/* Read-only PMGR mapping for claim and writes, slot + 1 (zero if absent). */
	uint16_t pd_mon_slot[GL2_PT_MAX_DMA_PD_REGS];
	uint8_t mmio_probe_flags[GL2_PT_MAX_DMA_MMIO];
	uint16_t mmio_version[GL2_PT_MAX_DMA_MMIO]; /* T8110 PARAMS3[15:0]; 0 = unknown */
	/* Scratch rollback arrays for single-CPU gl2_pt_dma_adopt_finalize_ex(). */
	uint16_t adopt_orig_state[GL2_PT_MAX_DMA_MMIO];
	uint8_t adopt_orig_reason[GL2_PT_MAX_DMA_MMIO];
	uint8_t adopt_orig_pflags[GL2_PT_MAX_DMA_MMIO];
	uint32_t reset_vec_count;
	struct gl2_pt_dma_reset_vec reset_vecs[GL2_PT_MAX_CPUS];
	uint32_t sep_lock;
	uint8_t sep_flags;
	uint8_t sep_sks_inflight;
	uint8_t sep_sks_inflight_sel;
	uint8_t sep_sks_inflight_seq;
	uint8_t sep_xarm_wr_inflight;
	uint8_t sep_xarm_wr_tag;
	uint8_t sep_pad[6];
	uint64_t sep_xart_store_min;
	uint64_t sep_xart_store_max;
	uint64_t sep_xart_kind1_min;
	uint64_t sep_xart_kind1_max;
	uint64_t sep_mbox_pa;
	uint64_t sep_dart_pa;
	uint64_t sep_sks_stage_pa;
	uint64_t sep_sks_hw_in_pa;
	uint64_t sep_sks_mon_pa;
	uint64_t sep_sks_in_iova;
#define GL2_SEP_MAX_EP_OUT	16U
	struct gl2_pt_sep_ep_out {
		uint32_t iova4k;
		uint32_t size;
		uint8_t ep;
		uint8_t flags;
		uint16_t pad;
	} sep_ep_out[GL2_SEP_MAX_EP_OUT];
	struct gl2_pt_dma_nvmmu_status_inv nvmmu_inv_status[GL2_PT_MAX_DMA_NVMMU];
	struct gl2_pt_dma_nvmmu_ctrl nvmmu[GL2_PT_MAX_DMA_NVMMU];
	struct gl2_pt_dma_uat_state {
		uint64_t ttbat_pa;
		uint64_t oas_mask;
		uint64_t res_base[GL2_PT_UAT_MAX_REGIONS];
		uint32_t res_size[GL2_PT_UAT_MAX_REGIONS];
		uint8_t res_role[GL2_PT_UAT_MAX_REGIONS];
		uint8_t res_sec_root[GL2_PT_UAT_MAX_REGIONS];
		uint64_t inv_base[GL2_PT_UAT_MAX_REGIONS];
		uint32_t inv_size[GL2_PT_UAT_MAX_REGIONS];
		uint8_t inv_role[GL2_PT_UAT_MAX_REGIONS];
		uint8_t inv_sec_root[GL2_PT_UAT_MAX_REGIONS];
		/* Scratch bitmaps for gl2_dma_uat_scan_fw_tables_locked (under dma.lock). */
		uint64_t scan_walked_l2[GL2_PT_UAT_MAX_REGIONS];
		uint64_t scan_walked_l3[GL2_PT_UAT_MAX_REGIONS];
		uint64_t scan_seen_l2[GL2_PT_UAT_MAX_REGIONS];
		uint64_t scan_seen_l3[GL2_PT_UAT_MAX_REGIONS];
		struct gl2_pt_dma_leaf_mmio mmio[GL2_PT_MAX_DMA_UAT_MMIO];
		struct gl2_pt_dma_leaf_mmio fw_mem[GL2_PT_MAX_DMA_UAT_FW_MEM];
		uint32_t mmio_count;
		uint32_t fw_mem_count;
		uint32_t tlbi_pin_count;
		uint8_t inv_count;
		uint8_t inv_oas_bits;
		uint8_t res_count;
		uint8_t adopted;
		uint8_t active;
		uint8_t clean_poc;
		uint8_t unmediated;
		uint8_t unmed_reason; /* GL2_DMA_INV_REASON_* when unmediated != 0 */
		uint16_t mon_slot_count;
		/*
		 * Entries the monitor wrote into firmware-reserved tables, sorted by
		 * key. [63:32] = (region << 17) | (page << 11) | index,
		 * [31:0] = PFN of the child table the entry holds a reference on.
		 */
		uint64_t mon_slots[GL2_PT_UAT_MAX_OWNED_SLOTS];
		/* Bit 63 = valid pin, [29:0] = pinned root PFN */
		uint64_t ttbat_pins[GL2_PT_UAT_MAX_CTX][2];
		/* Bit 31 = is_aux (root aux_cnt), [29:0] = PFN */
		uint32_t tlbi_pins[GL2_PT_UAT_MAX_TLBI_PINS];
		struct gl2_pt_uat_scan_diag scan_fail;
		struct gl2_pt_uat_scan_log scan_log;
	} uat;
};

_Static_assert(sizeof(struct gl2_pt_nvmmu_tcb_req) == 128U,
	       "struct gl2_pt_nvmmu_tcb_req must be 128 bytes");

struct gl2_pt_frozen_slot {
	uint64_t table_pa;
	uint32_t index;
	uint32_t level;
};

/*
 * Per-CPU monitor-private state. Holds active TTBR0 root PA, anti-TOCTOU
 * batch scratch, held frame locks, and in-progress ADOPT cursor so
 * gl2_pt_abort_cleanup() can roll back cleanly on synchronous fault.
 */
static inline bool gl2_pt_cpu_state_is_armed(uint32_t st)
{
	return st == GL2_PT_CPU_ARMED || st == GL2_PT_CPU_REARMED;
}

#define GL2_PT_RESTORE_HCR	(1U << 0)
#define GL2_PT_RESTORE_VTTBR	(1U << 1)
#define GL2_PT_RESTORE_VTCR	(1U << 2)
#define GL2_PT_RESTORE_PAN	(1U << 3)

struct gl2_pt_cpu_state {
	uint64_t active_user_root_pa;
	uint64_t active_s2_root_pa;
	uint64_t held_range_pfn;
	uint64_t held_range_count;
	uint32_t held_lock_count;
	uint32_t held_lock_bits;
	uint8_t adopt_in_progress;
	uint8_t adopt_root_level;
	uint8_t cpu_state;       /* GL2_PT_CPU_NEVER_STARTED / ARMED / PARKED_SLEEP / REARMED */
	uint8_t in_guest_ctx;
	uint8_t start_req_valid;
	uint8_t active_user_granule;     /* Live TCR_EL1.TG0: GL2_PT_GRANULE_16K / 4K / 64K */
	uint8_t pinned_user_root_granule; /* Granule active_user_root_pa was pinned as */
	uint8_t active_user_root_level;  /* Level of active user root */
	uint8_t active_user_t0sz;       /* Active TCR_EL1.T0SZ */
	uint8_t active_s2_root_pages;   /* Concatenated Stage-2 root pages (0 or 1..16) */
	uint8_t sleep_disabled_dcache;  /* 1 if PREPARE_SLEEP cleared SCTLR_EL1.C */
	uint8_t guest_vbar_active;      /* 1 if VBAR_EL1 currently holds a guest vector base */
	uint64_t host_vbar_el1;         /* Per-CPU validated host VBAR_EL1 restored on exit */
	uint64_t adopt_root_pa;
	uint64_t adopt_typed_count;
	uint64_t adopt_leaves_done;
	uint64_t tcr_oneway_latched;   /* One-way TCR_EL1 bits latched on this CPU */
	uint64_t sctlr_oneway_latched; /* One-way SCTLR_EL1 bits latched on this CPU */
	struct gl2_pt_cpu_start_req start_req;
	uint64_t held_pfns[GL2_PT_MAX_BATCH];
	int16_t held_valid_deltas[GL2_PT_MAX_BATCH]; /* Deferred PT valid_cnt deltas for abort cleanup */
	struct gl2_pt_batch_entry batch_entries[GL2_PT_MAX_BATCH];
	uint64_t batch_old_ptes[GL2_PT_MAX_BATCH];
	/* Per-CPU temporary register & S2-root pin rollback state for AT_EXEC / STAGE2_TLBI */
	uint64_t saved_hcr;
	uint64_t saved_vttbr;
	uint64_t saved_vtcr;
	uint64_t saved_pan;
	uint64_t temp_s2_root_pa;
	uint32_t temp_s2_root_pages;
	uint32_t temp_reg_restore_mask; /* GL2_PT_RESTORE_* */
};

static inline bool gl2_pt_cpu_is_parked_sleep(const struct gl2_pt_cpu_state *cpu)
{
	return cpu &&
	       __atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE) == GL2_PT_CPU_PARKED_SLEEP;
}

struct gl2_pt_hib_sha_state {
	uint32_t state[8];
	uint64_t count;
	uint8_t buf[64];
	uint32_t buf_len;
	uint32_t pad;
};

struct gl2_pt_hib_state {
	uint32_t in_progress;
	uint32_t has_last_orig;
	uint64_t last_orig_pa;
	uint64_t page_count;
	uint64_t snap_bytes;
	uint64_t ft_runs;
	uint64_t tracked_expect;
	uint64_t tracked_hashed;
	uint64_t fixmap_pa;
	uint32_t fixmap_idx;
	uint32_t fixmap_slot_active;
	uint32_t snap_page_count;
	uint32_t mon_hib_ttbr1_ready;
	uint32_t parked_cpu_mask;
	uint32_t pad;
	uint8_t os_uuid[16];
	struct gl2_pt_hib_sha_state sha;
	/*
	 * Suspend-only and restore-only scratch buffers live in STATE (never
	 * on the 4 KiB GL2 stack) and are mutually exclusive across S4 phases.
	 */
	union {
		struct {
			uint64_t snap_pages[GL2_PT_HIB_MAX_SNAP_PAGES];
			uint8_t snap_sha[32];
			uint8_t begin_os_uuid[16];
			struct gl2_pt_hib_header build_hdr;
		} s;
		struct {
			struct gl2_pt_hib_header restore_hdr;
			uint64_t pbe_pages[GL2_PT_HIB_MAX_PBE_PAGES];
			uint64_t range_pages[GL2_PT_HIB_MAX_RANGE_PAGES];
		} r;
	} u;
};

struct gl2_pt_state {
	uint32_t magic;            /* +0x00 */
	uint32_t active;           /* +0x04 */
	uint32_t layout_set;       /* +0x08 */
	uint32_t adopt_lock;       /* +0x0C */
	uint64_t mon_ttbr0;        /* +0x10: (mon_asid<<48) | mon_ttbr0_pa (0 if unconfigured) */
	uint64_t mon_tcr_clr;      /* +0x18: TCR_EL1 bits cleared on GL2 entry */
	uint64_t mon_tcr_set;      /* +0x20: TCR_EL1 bits set on GL2 entry */
	uint32_t setup_cpu_mask;   /* +0x28: bitmask of CPUs that ran gl2_ftpm_setup */
	uint32_t parked_cpu_mask;  /* +0x2C: bitmask of CPUs currently inside GL2_PT_OP_PARK */
	uint32_t park_abort;       /* +0x30: non-zero releases parked CPUs on abort */
	uint32_t asid_in_ttbr1;    /* +0x34: 1 if OS keeps active ASID in TTBR1_EL1 */
	uint64_t kernel_root_pa;   /* +0x38: adopted kernel TTBR1 root PA */
	uint64_t monitor_va_base;  /* +0x40: frozen upper-half monitor CODE VA base */
	uint64_t panic_entry_va;   /* +0x48: kernel-registered non-intact abort panic entry */
	uint64_t panic_arg;        /* +0x50: opaque cookie passed in x1 to panic_entry_va */
	uint32_t armed_cpu_mask;   /* bitmask of CPUs currently armed with GXF lock */
	uint32_t host_baseline_captured;
	uint64_t host_tcr_el1;
	uint64_t host_sctlr_el1;
	uint64_t host_mair_el1;
	uint64_t host_hcr_el2;     /* +0x78 */
	uint64_t host_hcrx_el2;    /* +0x80 */
	uint64_t host_vbar_el1;    /* +0x88: boot-CPU host VBAR_EL1 (fallback on fatal abort) */
	uint64_t guest_vbar_el1[GL2_PT_MAX_GUEST_VBAR_SLOTS]; /* Pre-arming registered guest VBARs */
	uint64_t host_sprr_perm_el0;
	uint64_t host_sprr_umask0;
	uint32_t mode;             /* GL2_PT_MODE_OFF / REGS / FULL */
	uint32_t host_ttbr1_cnp;   /* Boot CPU TTBR1_EL1.CnP bit (0 or 1) */
	uint64_t tcr_mutable_mask;
	uint64_t tcr_set_only_mask;
	uint64_t tcr_clr_only_mask;
	uint64_t sctlr_mutable_mask;
	uint64_t sctlr_set_only_mask;
	uint64_t sctlr_clr_only_mask;
	uint64_t hcr_guest_must_set;
	uint64_t hcr_guest_must_clr;
	struct gl2_pt_boot_info boot;
	uintptr_t phys_map_va_base;/* monitor-owned VA for ram_base (from boot.mon_phys_va_base) */
	uintptr_t frame_table_va;  /* monitor-owned VA for frame_table (from boot.mon_ft_va_base) */
	uint64_t sprr_perm_el1;    /* latched hardware-locked SPRR_PERM_EL1 */
	uint64_t host_hacr_el2;    /* boot-CPU HACR_EL2 at ARM_CPU(0), replayed on reset */
	uint64_t nv_seq_floor;     /* monotonic fTPM persistent-handle NV counter floor */
	uint64_t sep_rev_floor;    /* monotonic SEP xART revision anti-rollback floor */
	uint32_t frozen_path_count;
	uint32_t hw_has_hcx;       /* 0=unprobed, 1=absent, 2=FEAT_HCX present (cached ID_AA64MMFR1) */
	struct gl2_pt_frozen_slot frozen_path[GL2_PT_MAX_FROZEN_PATH];
	struct gl2_pt_adopt_diag adopt_fail;
#ifdef GL2_PT_HOST
	const struct gl2_pt_host_ops *host_ops;
	void *host_opaque;
#endif
	struct gl2_pt_cpu_state cpus[GL2_PT_MAX_CPUS];
	struct gl2_pt_dma_state dma;
	struct gl2_pt_hib_state hib;
};

_Static_assert(offsetof(struct gl2_pt_state, mon_ttbr0) == GL2_PT_OFF_MON_TTBR0,
	       "mon_ttbr0 offset mismatch with entry assembly");
_Static_assert(offsetof(struct gl2_pt_state, mon_tcr_clr) == GL2_PT_OFF_MON_TCR_CLR,
	       "mon_tcr_clr offset mismatch with entry assembly");
_Static_assert(offsetof(struct gl2_pt_state, mon_tcr_set) == GL2_PT_OFF_MON_TCR_SET,
	       "mon_tcr_set offset mismatch with entry assembly");
_Static_assert(offsetof(struct gl2_pt_state, setup_cpu_mask) == GL2_PT_OFF_SETUP_CPU_MASK,
	       "setup_cpu_mask offset mismatch with entry assembly");
_Static_assert(offsetof(struct gl2_pt_state, panic_entry_va) == GL2_PT_OFF_PANIC_ENTRY_VA,
	       "panic_entry_va offset mismatch with abort assembly");
_Static_assert(offsetof(struct gl2_pt_state, panic_arg) == GL2_PT_OFF_PANIC_ARG,
	       "panic_arg offset mismatch with abort assembly");
_Static_assert(offsetof(struct gl2_pt_state, host_hcr_el2) == GL2_PT_OFF_HOST_HCR_EL2,
	       "host_hcr_el2 offset mismatch with abort assembly");
_Static_assert(offsetof(struct gl2_pt_state, host_vbar_el1) == GL2_PT_OFF_HOST_VBAR_EL1,
	       "host_vbar_el1 offset mismatch with abort assembly");
#ifndef GL2_PT_HOST
_Static_assert(offsetof(struct gl2_pt_state, sprr_perm_el1) == 0x190,
	       "sprr_perm_el1 offset mismatch with BinVerify.lean");
_Static_assert(offsetof(struct gl2_pt_state, cpus) == 0x278,
	       "cpus offset mismatch with BinVerify.lean");
#endif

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

/* Physical address range [start, end) that must not be covered by an L2 block */
struct gl2_pt_pa_range {
	uint64_t start;
	uint64_t end;
};

/* Boot initialization, mon_ttbr0 builder, and setup helpers */
GL2_UNITY_HELPER uint64_t gl2_pt_mon_ttbr0_bytes_ex(uint64_t ram_base, uint64_t ram_size,
				   uint64_t ft_size, bool has_trampoline,
				   const struct gl2_pt_pa_range *no_block_ranges,
				   size_t no_block_count);
GL2_UNITY_HELPER uint64_t gl2_pt_mon_ttbr0_bytes(uint64_t ram_base, uint64_t ram_size,
				uint64_t ft_size, bool has_trampoline);
GL2_UNITY_HELPER int gl2_pt_build_mon_ttbr0_ex(void *tables_va, uint64_t tables_pa,
			      uint64_t tables_size, uint64_t ram_base,
			      uint64_t ram_size, uint64_t ft_pa, uint64_t ft_size,
			      uint64_t phys_va_base, uint64_t ft_va_base,
			      uint64_t tramp_pa,
			      const struct gl2_pt_pa_range *no_block_ranges,
			      size_t no_block_count);
GL2_UNITY_HELPER int gl2_pt_build_mon_ttbr0(void *tables_va, uint64_t tables_pa,
			   uint64_t tables_size, uint64_t ram_base,
			   uint64_t ram_size, uint64_t ft_pa, uint64_t ft_size,
			   uint64_t phys_va_base, uint64_t ft_va_base,
			   uint64_t tramp_pa);
GL2_UNITY_HELPER int gl2_pt_init_boot(struct gl2_pt_state *pt, const struct gl2_pt_boot_info *boot);
GL2_UNITY_HELPER int gl2_pt_init_state(struct gl2_pt_state *pt, const struct gl2_pt_boot_info *boot,
		      uint64_t sprr_perm_el1);
GL2_UNITY_HELPER int gl2_pt_mark_monitor_range(struct gl2_pt_state *pt, uint64_t pa, uint64_t size);
GL2_UNITY_HELPER void gl2_pt_register_cpu(struct gl2_pt_state *pt, uint32_t cpu_id);

static inline void gl2_pt_diag_init(struct gl2_pt_diag_view *diag, uint32_t mode)
{
	if (!diag)
		return;

	uint8_t *p = (uint8_t *)diag;

	for (size_t i = 0; i < sizeof(*diag); i++)
		p[i] = 0;

	diag->magic = GL2_PT_DIAG_MAGIC;
	diag->abi_version = GL2_PT_ABI_VERSION;
	diag->mode = mode;
	diag->max_cpus = GL2_PT_MAX_CPUS;
	diag->op_slots = GL2_PT_DIAG_OP_SLOTS;
	diag->cpu_stride = (uint32_t)sizeof(struct gl2_pt_cpu_diag);
}

GL2_UNITY_HELPER void gl2_pt_diag_record(struct gl2_pt_diag_view *diag, uint32_t cpu_id,
			uint64_t op, uint64_t arg0, uint64_t arg1, int64_t rc);
GL2_UNITY_HELPER void gl2_pt_diag_sync_adopt(const struct gl2_pt_state *pt,
			    struct gl2_pt_diag_view *diag);
GL2_UNITY_HELPER void gl2_pt_diag_sync_uat_scan(const struct gl2_pt_state *pt,
			       struct gl2_pt_diag_view *diag);
GL2_UNITY_HELPER void gl2_pt_dma_uat_diag_sync(struct gl2_pt_state *pt, uint32_t cpu_id,
			      struct gl2_pt_diag_view *diag);
GL2_UNITY_HELPER void gl2_pt_record_adopt_precond_fail(struct gl2_pt_state *pt, int64_t err,
				      uint64_t root_pa);

/* Core monitor operations (opcodes 0x0100..0x010B) */
GL2_UNITY_HELPER int64_t gl2_pt_version(const struct gl2_pt_state *pt, uint64_t hw_features,
		       uint64_t *features_out);
GL2_UNITY_HELPER int64_t gl2_pt_get_caps(const struct gl2_pt_state *pt, uint64_t cap_id,
			uint64_t *val_out);
GL2_UNITY_HELPER int64_t gl2_pt_set_layout_ex(struct gl2_pt_state *pt, uint64_t layout_flags,
			     uint64_t sprr_perm_el1, uint64_t monitor_va_base);
GL2_UNITY_HELPER int64_t gl2_pt_set_layout(struct gl2_pt_state *pt, uint64_t layout_flags,
			  uint64_t sprr_perm_el1);
GL2_UNITY_LOCAL int64_t gl2_pt_activate_and_adopt(struct gl2_pt_state *pt, uint32_t cpu_id,
				  uint64_t root_pa, uint64_t flags,
				  uint64_t monitor_va_base);
GL2_UNITY_LOCAL int64_t gl2_pt_retype(struct gl2_pt_state *pt, uint32_t cpu_id,
		      uint64_t page_pa, uint64_t new_type,
		      uint64_t pt_level, uint64_t pt_flags);
GL2_UNITY_HELPER int64_t gl2_pt_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t table_pa, uint64_t index,
			   uint64_t new_pte, uint64_t expected_level);
GL2_CLANG_HELPER int64_t gl2_pt_write_batch(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t batch_pa, uint64_t count,
			   uint64_t flags, uint64_t *failed_idx_out);
GL2_UNITY_LOCAL int64_t gl2_pt_xchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t table_pa, uint64_t index,
			  uint64_t new_pte, uint64_t expected_level,
			  uint64_t *old_pte_out);
GL2_UNITY_HELPER int64_t gl2_pt_cmpxchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t table_pa, uint64_t index,
			     uint64_t expected_old_pte, uint64_t new_pte,
			     uint64_t expected_level, uint64_t *actual_old_out);
GL2_UNITY_LOCAL int64_t gl2_pt_switch_user_root_ctx(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t root_pa, uint64_t asid_and_flags,
				    uint64_t arg2, uint64_t arg3,
				    uint64_t *caller_ttbr0_slot,
				    uint64_t *caller_tcr_slot,
				    uint64_t *caller_ttbr1_slot);
GL2_UNITY_HELPER int64_t gl2_pt_switch_user_root_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t root_pa, uint64_t asid_and_flags,
				   uint64_t arg2, uint64_t arg3,
				   uint64_t *caller_ttbr0_slot,
				   uint64_t *caller_tcr_slot);
GL2_UNITY_HELPER int64_t gl2_pt_switch_user_root(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t root_pa, uint64_t asid,
				uint64_t granule_cfg,
				uint64_t *caller_ttbr0_slot,
				uint64_t *caller_tcr_slot);
GL2_UNITY_HELPER int64_t gl2_pt_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t table_pa, uint64_t start_and_count,
			   uint64_t arg0, uint64_t arg1,
			   uint64_t level_and_mode, uint64_t *aux_out);
GL2_LEAN_LOCAL int64_t gl2_pt_approve_exec(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t start_pa, uint64_t page_count,
			    uint64_t flags, gl2_pt_exec_scan_fn scan_fn,
			    void *scan_opaque, uint64_t *failed_idx_out);
GL2_UNITY_HELPER int64_t gl2_pt_park(struct gl2_pt_state *pt, uint32_t cpu_id);

/* Per-CPU arming, mediated register writes, and Stage-2 world switch (0x010C..0x0114) */
GL2_UNITY_LOCAL int64_t gl2_pt_arm_cpu(struct gl2_pt_state *pt, uint32_t cpu_id,
		       uint64_t arm_flags, const struct gl2_pt_arm_regs *cur_regs,
		       gl2_pt_arm_hw_fn arm_hw_fn, void *arm_hw_opaque);
GL2_UNITY_HELPER int64_t gl2_pt_set_tcr(struct gl2_pt_state *pt, uint32_t cpu_id,
		       uint64_t tcr_el1, uint64_t *caller_tcr_slot);
GL2_UNITY_HELPER int64_t gl2_pt_set_sctlr(struct gl2_pt_state *pt, uint32_t cpu_id,
			 uint64_t sctlr_el1);
GL2_UNITY_HELPER int64_t gl2_pt_set_mair(struct gl2_pt_state *pt, uint32_t cpu_id,
			uint64_t mair_el1);
GL2_LEAN_LOCAL int64_t gl2_pt_set_hcr(struct gl2_pt_state *pt, uint32_t cpu_id,
		       uint64_t hcr_el2);
GL2_UNITY_HELPER int64_t gl2_pt_set_stage2(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t s2_root_pa, uint64_t vttbr_meta,
			  uint64_t vtcr_el2);
GL2_UNITY_HELPER int64_t gl2_pt_enter_guest_ctx(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t s2_root_pa, uint64_t vttbr_meta,
			       uint64_t vtcr_el2, uint64_t guest_hcr_el2,
			       uint64_t guest_hcrx_el2);
GL2_UNITY_HELPER int64_t gl2_pt_leave_guest_ctx(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t leave_flags);
GL2_UNITY_HELPER int64_t gl2_pt_stage2_tlbi(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t s2_root_pa, uint64_t vttbr_meta,
			   uint64_t tlbi_op, uint64_t arg0, uint64_t arg1);
GL2_UNITY_HELPER int64_t gl2_pt_at_exec(struct gl2_pt_state *pt, uint32_t cpu_id,
		       uint64_t req_pa, uint64_t flags, uint64_t *par_out);
GL2_UNITY_HELPER int64_t gl2_pt_set_cpu_start(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t target_cpu_id, uint64_t req_pa,
			     uint64_t flags);
GL2_UNITY_LOCAL int64_t gl2_pt_prepare_sleep_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t flags, uint64_t *caller_ttbr0_slot,
				uint64_t *caller_tcr_slot,
				const void *stack_base, size_t stack_size);
GL2_UNITY_HELPER int64_t gl2_pt_prepare_sleep(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t flags);
GL2_LEAN_LOCAL int64_t gl2_pt_set_user_perm(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t sprr_perm_el0);
GL2_UNITY_LOCAL int64_t gl2_pt_cpu_reset_enter(struct gl2_pt_state *pt, uint32_t cpu_id,
			       gl2_pt_arm_hw_fn arm_hw_fn, void *arm_hw_opaque,
			       struct gl2_pt_cpu_start_req *req_out);
GL2_UNITY_HELPER int64_t gl2_pt_get_stats(const struct gl2_pt_state *pt,
			 struct gl2_pt_diag_view *diag, uint32_t cpu_id,
			 uint64_t target_cpu, uint64_t op_sel, uint64_t flags,
			 uint64_t *val_out);
GL2_UNITY_HELPER int64_t gl2_pt_get_last_err(const struct gl2_pt_state *pt,
			    struct gl2_pt_diag_view *diag, uint32_t cpu_id,
			    uint64_t target_cpu, uint64_t field, uint64_t flags,
			    uint64_t *val_out);
GL2_UNITY_HELPER int64_t gl2_pt_set_panic_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t entry_va, uint64_t panic_arg);
GL2_UNITY_HELPER int64_t gl2_pt_set_guest_vbar(struct gl2_pt_state *pt, uint32_t cpu_id,
			      uint64_t vbar_va, uint64_t slot, uint64_t flags);
GL2_UNITY_HELPER int64_t gl2_pt_pre_adopt_write(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t tbl_pa, uint64_t idx, uint64_t pte);
GL2_CLANG_HELPER int64_t gl2_pt_patch_exec(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t target_va, uint64_t insn_or_buf_pa,
			  uint64_t word_count, uint64_t flags,
			  uint64_t *fail_idx_out);
GL2_UNITY_HELPER void gl2_pt_diag_enter(struct gl2_pt_diag_view *diag, uint32_t cpu_id, uint64_t op);
GL2_UNITY_HELPER void gl2_pt_diag_exit(struct gl2_pt_diag_view *diag, uint32_t cpu_id);
GL2_UNITY_HELPER void gl2_pt_crash_record_write(struct gl2_pt_crash_record *rec,
			       uint32_t cpu_slot, uint32_t check_failed,
			       uint32_t vector_slot, uint32_t flags,
			       uint64_t op, uint64_t arg0, uint64_t arg1,
			       uint64_t esr_gl1, uint64_t elr_gl1,
			       uint64_t far_gl1, uint64_t spsr_gl1,
			       uint64_t aspsr_gl1, uint64_t sp_at_abort,
			       uint64_t orig_elr_gl1, uint64_t orig_spsr_gl1,
			       uint64_t tcr_at_abort);

/* Scan all typed PT/S2_PT/DART_PT tables for an alias overlapping [pa_base, +size) */
GL2_UNITY_HELPER bool gl2_pt_scan_pt_for_mmio_alias(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t pa_base, uint64_t size);

/* Abort cleanup: rolls back in-progress adopt and releases per-CPU held locks */
GL2_UNITY_HELPER void gl2_pt_abort_cleanup(struct gl2_pt_state *pt, uint32_t cpu_id);

/* Helpers shared with gl2_pt_dma.c and gl2_pt_hib.c */
GL2_UNITY_HELPER bool gl2_pt_pte_is_ro_nx(const struct gl2_pt_state *pt, uint64_t pte);
GL2_UNITY_HELPER bool gl2_pt_overlaps_mon_carveouts(const struct gl2_pt_state *pt,
						    uint64_t pa, uint64_t size);
GL2_UNITY_HELPER int gl2_pt_walk_kernel_va(const struct gl2_pt_state *pt,
					   uint64_t va, int tbl_attr_err,
					   uint64_t *pa_out, uint64_t *pte_out);
GL2_UNITY_HELPER int gl2_pt_copy_non_mon_ram(const struct gl2_pt_state *pt,
					     uint64_t pa, size_t len,
					     void *dst, int mon_err);
GL2_UNITY_HELPER int gl2_pt_hib_refreeze_monitor_window(struct gl2_pt_state *pt,
							uint64_t root_pa,
							uint64_t monitor_va_base);
GL2_UNITY_HELPER bool gl2_pt_hib_va_is_kernel_exec(const struct gl2_pt_state *pt,
						   uint64_t root_pa, uint64_t va);
GL2_UNITY_HELPER int gl2_pt_hib_prepare_ttbr1(struct gl2_pt_state *pt);
GL2_UNITY_HELPER void gl2_pt_hib_adopt_lock(struct gl2_pt_state *pt, uint32_t cpu_id);
GL2_UNITY_HELPER void gl2_pt_hib_adopt_unlock(struct gl2_pt_state *pt);
GL2_UNITY_HELPER int gl2_pt_hib_lock_ordinary(struct gl2_pt_state *pt, uint64_t pa);
GL2_UNITY_HELPER void gl2_pt_hib_unlock_ordinary(struct gl2_pt_state *pt, uint64_t pa);
GL2_UNITY_HELPER void gl2_pt_hib_abort(struct gl2_pt_state *pt);
GL2_UNITY_HELPER void gl2_pt_hib_on_mutation(struct gl2_pt_state *pt);

/* GL2-mediated authenticated S4 hibernation (gl2_pt_hib.c + gl2_pt_core.c) */
GL2_UNITY_LOCAL int64_t gl2_pt_hib_park(struct gl2_pt_state *pt, uint32_t cpu_id,
					uint64_t flags, uint64_t *caller_ctx,
					uint64_t *ctx_arg_out);
GL2_CLANG_HELPER int64_t gl2_pt_hib_begin(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t req_pa, uint64_t flags,
					 const void *ext_buf, uint32_t ext_len,
					 uint64_t *snap_bytes_out);
GL2_UNITY_HELPER int64_t gl2_pt_hib_hash(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t desc_pa, uint64_t count,
					 uint64_t *total_pages_out);
GL2_UNITY_HELPER int64_t gl2_pt_hib_finalize(struct gl2_pt_state *pt, uint32_t cpu_id,
					     uint64_t hdr_pa, uint64_t flags,
					     const uint8_t hib_key[32],
					     const uint8_t nonce[16]);
GL2_UNITY_LOCAL int64_t gl2_pt_hib_restore(struct gl2_pt_state *pt, uint32_t cpu_id,
					   uint64_t req_pa, uint64_t flags,
					   const uint8_t hib_key[32],
					   uint64_t *caller_ctx,
					   void *ext_buf, uint32_t ext_cap,
					   uint32_t *ext_len_out);

/*
 * Insert [pa_base, pa_base + size) into a sorted, disjoint, coalesced array of
 * leaf MMIO ranges without relying on libc memmove (shared by loader and blob).
 * Returns 0 on success or -1 on invalid range or capacity overflow.
 */
#ifdef GL2_PTMON_UNITY
static __attribute__((noinline, unused)) int
#else
static inline int
#endif
gl2_pt_dma_leaf_mmio_insert(struct gl2_pt_dma_leaf_mmio *arr,
			    uint32_t *cnt_io, uint32_t max_cnt,
			    uint64_t pa_base, uint64_t size)
{
	if (!arr || !cnt_io || size == 0ULL || pa_base > UINT64_MAX - (size - 1ULL))
		return -1;
	uint32_t cnt = *cnt_io;

	if (cnt > max_cnt)
		return -1;
	uint64_t new_start = pa_base;
	uint64_t new_end = pa_base + (size - 1ULL);
	uint32_t ins = 0U;
	uint32_t merge_cnt = 0U;

	while (ins < cnt) {
		uint64_t e_end = arr[ins].pa_base + (arr[ins].size - 1ULL);

		if (e_end < new_start && (new_start - e_end) > 1ULL)
			ins++;
		else
			break;
	}
	uint32_t cur = ins;

	while (cur < cnt) {
		uint64_t e_start = arr[cur].pa_base;
		uint64_t e_end = e_start + (arr[cur].size - 1ULL);

		if (new_end < e_start && (e_start - new_end) > 1ULL)
			break;
		if (e_start < new_start)
			new_start = e_start;
		if (e_end > new_end)
			new_end = e_end;
		merge_cnt++;
		cur++;
	}
	if ((new_end - new_start) == UINT64_MAX)
		return -1;
	uint64_t new_size = (new_end - new_start) + 1ULL;

	if (merge_cnt == 0U) {
		if (cnt >= max_cnt)
			return -1;
		for (uint32_t k = cnt; k > ins; k--)
			arr[k] = arr[k - 1U];
		arr[ins].pa_base = new_start;
		arr[ins].size = new_size;
		*cnt_io = cnt + 1U;
	} else {
		arr[ins].pa_base = new_start;
		arr[ins].size = new_size;
		if (merge_cnt > 1U) {
			uint32_t drop = merge_cnt - 1U;

			for (uint32_t k = ins + 1U; k + drop < cnt; k++)
				arr[k] = arr[k + drop];
			*cnt_io = cnt - drop;
		}
	}
	return 0;
}

#ifndef GL2_PTMON_UNITY
GL2_UNITY_HELPER int gl2_pt_dma_hib_map_mmio(struct gl2_pt_state *pt, uint64_t pa_base,
					     uint64_t size, bool ro, uint32_t *mon_va_off_out);
GL2_UNITY_HELPER int gl2_pt_dma_hib_map_usb_pd(struct gl2_pt_state *pt, uint32_t mmio_idx);
#endif

void gl2_hib_sha256_init(struct gl2_pt_hib_sha_state *ctx);
void gl2_hib_sha256_update(struct gl2_pt_hib_sha_state *ctx, const void *data, size_t len);
void gl2_hib_sha256_final(struct gl2_pt_hib_sha_state *ctx, uint8_t out[32]);
void gl2_hib_hmac_sha256(const uint8_t key[32], const void *data, size_t len, uint8_t out[32]);
GL2_UNITY_HELPER bool gl2_ftpm_hib_ext_verify(void *ext_buf, uint32_t ext_len);
#if (defined(GL2_PTMON_BLOB) && !defined(GL2_PT_HOST) && !defined(GL2_FTPM_HOST_TEST)) || \
    defined(GL2_HIB_HOST_HW_SHA256)
#define GL2_HIB_USE_HW_ASM 1
void gl2_hib_sha256_hw_blocks(uint32_t state[8], const uint8_t *data,
			      uint64_t blocks, const uint32_t k[64],
			      uint64_t advance_stride, void *simd_save);
void gl2_hib_sha256_blocks(uint32_t h[8], const void *data, uint64_t blocks, uint64_t stride);
void gl2_hib_copy_page_64(void *dst, const void *src);
#endif

#ifdef GL2_PT_HOST
/* Host-only test controls for differential fast-path vs full-path testing */
extern bool gl2_pt_host_disable_wref_fastpath;
extern uint64_t gl2_pt_host_wref_reuse_hits;
#endif

#endif /* __GL2_PT_CORE_H__ */
