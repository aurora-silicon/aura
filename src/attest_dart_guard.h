/* SPDX-License-Identifier: MIT */
/*
 * EL2 T8110 DART DMA containment and dart-sep shadow page-table guard (P3).
 *
 * Enforces hardware DMA isolation prerequisites for aurora-platform#89:
 *
 * 1. Traps guest MMIO accesses to the T8110 DART control page (0x0000..0x3fff):
 *    - Masks PARAMS2_BYPASS on reads and refuses TCR writes setting
 *      BYPASS_DART, BYPASS_DAPF, or FOUR_LEVEL on all 256 streams.
 *    - Refuses TCR_REMAP_EN on any stream of dart-sep so no sibling stream
 *      can alias sep_sid.
 *    - Refuses unaligned or sub-32-bit writes, and refuses guest writes to
 *      PROTECT / UNPROTECT / PROTECT_LOCK / DIAG_LOCK (0x200..0x210).
 *    - Refuses guest TTBR writes pointing L1 outside safe guest DRAM
 *      (blocking EL2 image, EL2 carve-out, and TZ0/TZ2 carveouts).
 *
 * 2. Maintains EL2-owned shadow L1 + L2 page tables in unmapped EL2 carve-out
 *    RAM for dart-sep's hardware stream (sep_sid):
 *    - Hardware TTBR[sep_sid] ALWAYS points to EL2's private shadow_l1 (never
 *      to guest-writable RAM), eliminating multi-core guest PTE race attacks.
 *    - On init, TTBR[sep_sid], and TLB_CMD writes, mirrors only validated safe
 *      guest PTEs (stripping any PTE overlapping EL2-private RAM, TZ0/TZ2, or
 *      the EL2-reserved shadow_iova slot) and pins shadow_iova -> sep_shadow_pa
 *      (EL2-private SKS inbound shadow buffer) inside EL2's shadow L2.
 *    - Enables true anti-TOCTOU EP_SKS mediation: SEP hardware DMAs inbound SKS
 *      requests exclusively from EL2-private shadow memory via shadow_iova.
 */

#ifndef ATTEST_DART_GUARD_H
#define ATTEST_DART_GUARD_H

#ifdef ATTEST_MONITOR_HOST
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#ifndef AURA_XTEXT
#define AURA_XTEXT
#endif
#else
#include "types.h"
#endif

/* T8110 DART register offsets and bit definitions (matching src/dart.c). */
#define DART_G_PARAMS2          0x0004U
#define DART_G_PARAMS2_BYPASS   0x00000001U
#define DART_G_PARAMS4          0x000cU
#define DART_G_PARAMS4_SIDS     0x000001ffU
#define DART_G_TLB_CMD          0x0080U
#define DART_G_TLB_CMD_OP_MASK  0x00000700U
#define DART_G_TLB_CMD_OP_SHIFT 8U
#define DART_G_TLB_CMD_OP_ALL   0U
#define DART_G_TLB_CMD_OP_SID   1U
#define DART_G_TLB_CMD_STREAM   0x000000ffU
#define DART_G_PROTECT_START    0x0200U /* PROTECT (0x200)..DIAG_LOCK (0x210) */
#define DART_G_PROTECT_END      0x0214U
#define DART_G_CTC_FLUSH        0x0600U
#define DART_G_TCR_BASE         0x1000U
#define DART_G_TTBR_BASE        0x1400U
#define DART_G_MAX_SIDS         256U

#define DART_G_TCR_TRANSLATE   0x00000001U /* BIT(0) */
#define DART_G_TCR_BYPASS_DART 0x00000002U /* BIT(1) */
#define DART_G_TCR_BYPASS_DAPF 0x00000004U /* BIT(2) */
#define DART_G_TCR_FOUR_LEVEL  0x00000008U /* BIT(3) */
#define DART_G_TCR_REMAP_EN    0x00000080U /* BIT(7) */

#define DART_G_TTBR_VALID 0x00000001U
#define DART_G_PTE_VALID  0x0000000000000001ULL
/* T8110/Gen3 valid leaf PTE flags: SP_START=0, SP_END=0xfff (bits 51:40), VALID (bit 0). */
#define DART_G_PTE_LEAF_FLAGS ((0xfffULL << 40) | DART_G_PTE_VALID)

#define DART_G_PG_SHIFT  14U
#define DART_G_PG_SIZE   (1ULL << DART_G_PG_SHIFT) /* 16 KiB */
#define DART_G_L1_SHIFT  25U                       /* 32 MiB per L1 slot */
#define DART_G_PTE_COUNT 2048U                     /* 16 KiB / 8 B */
#define DART_G_LOW_MASK  ((1ULL << 36) - 1ULL)     /* 36-bit two-level T8110 DVA */

/*
 * Reserved EL2-only IOVA slots for dart-sep SKS inbound/outbound shadow buffers:
 * top two 16 KiB pages of the 1 GiB window (strictly above typical apple,dma-range
 * size 0x3ff00000), sharing the same L1 slot (0x1f) and EL2 pinned L2 page.
 */
#define DART_G_SHADOW_IOVA     0x3fffc000ULL
#define DART_G_SHADOW_OUT_IOVA 0x3fff8000ULL

/* Number of EL2-owned shadow L2 pages in the pool (covers up to 512 MiB of SEP IOVA space). */
#define DART_G_SHADOW_L2_POOL 16U

/* Checks whether [pa, pa + size) is safe guest DRAM (not EL2 image, carve-out, or TZ). */
typedef bool (*dart_guard_pa_safe_fn)(void *ctx, u64 pa, u64 size);
/* Reads a 16 KiB guest page at physical address pa into EL2 dst. */
typedef bool (*dart_guard_read_page_fn)(void *ctx, u64 pa, u64 dst[DART_G_PTE_COUNT]);
/* Performs a real 32-bit MMIO read/write on the underlying DART hardware. */
typedef u32 (*dart_guard_hw_read32_fn)(void *ctx, u32 off);
typedef void (*dart_guard_hw_write32_fn)(void *ctx, u32 off, u32 val);
/* Cleans EL2 shadow page table memory to PoC so hardware DART sees updated PTEs. */
typedef void (*dart_guard_clean_pt_fn)(void *ctx, const void *va, size_t len);

/* Optional logging callback when a guest TCR bypass write is dropped. */
typedef void (*dart_guard_log_bypass_fn)(void *ctx, u32 sid, u32 wval);

struct dart_guard_ops {
    dart_guard_pa_safe_fn pa_safe;
    dart_guard_read_page_fn read_page;
    dart_guard_hw_read32_fn hw_read32;
    dart_guard_hw_write32_fn hw_write32;
    dart_guard_clean_pt_fn clean_pt;
    dart_guard_log_bypass_fn log_bypass;
};

struct attest_dart_shadow_cfg {
    u64 *l1;
    u64 l1_pa;
    u64 *const *l2_vas;
    const u64 *l2_pas;
    u32 l2_count;
};

struct attest_dart_shadow_l0_cfg {
    u64 *l0;
    u64 l0_pa;
    u64 *l1_aux;
    u64 l1_aux_pa;
};

struct attest_dart_shadow_bank {
    u64 *l0;
    u64 l0_pa;
    u64 *l1;
    u64 l1_pa;
    u64 *l1_aux;
    u64 l1_aux_pa;
    u64 *l2[DART_G_SHADOW_L2_POOL];
    u64 l2_pa[DART_G_SHADOW_L2_POOL];
    u32 l2_count;
    u32 ttbr_l1_val;
    u32 ttbr_l0_val;
};

struct attest_dart_guard {
    bool is_sep_dart;
    u32 sep_sid;

    /* Double-buffered EL2-owned shadow tables (inactive bank built before TTBR flip). */
    struct attest_dart_shadow_bank banks[2];
    u32 active_bank;
    bool hw_ttbr_installed;
    u32 shadow_l0_idx;
    u32 shadow_ttbr_val;
    u32 shadow_ttbr_l0_val;

    /* Pinned EL2-private SKS shadow buffer mappings (is_sep_dart only). */
    u64 shadow_iova;
    u64 shadow_buf_pa;
    u64 shadow_out_iova;
    u64 shadow_out_pa;

    /* Guest's programmed L1/L0 PAs per stream (kept in EL2; HW gets shadow root for sep_sid). */
    u64 guest_l1_pa[DART_G_MAX_SIDS];
    bool guest_ttbr_valid[DART_G_MAX_SIDS];
    bool guest_four_level[DART_G_MAX_SIDS];
    bool synced_hw;
    u32 num_sids;

    /* Scratch pages in EL2 carve-out for reading guest L0/L1/L2 without stack blowup. */
    u64 *scratch_page;
    u64 *scratch_l2;
    u64 *scratch_l3;

    const struct dart_guard_ops *ops;
    void *ops_ctx;

    /* Telemetry counters. */
    u64 blocked_bypass;
    u64 blocked_remap;
    u64 blocked_bad_ttbr;
    u64 stripped_ptes;
    u64 shadow_syncs;
};

/*
 * Initializes a T8110 DART guard. For dart-sep, adopts any pre-existing safe
 * hardware TTBR[sep_sid], builds EL2's double-buffered shadow L1/L2 in bank 0
 * with pinned shadow_iova, installs its PA into HW TTBR[sep_sid], and
 * invalidates sep_sid TLB. Subsequent syncs build into the inactive bank,
 * clean to PoC, flip HW TTBR, then flush TLB.
 */
int attest_dart_guard_init(struct attest_dart_guard *g, bool is_sep_dart, u32 sep_sid,
                           const struct attest_dart_shadow_cfg banks[2], u64 shadow_iova,
                           u64 shadow_buf_pa, u64 *scratch_page, u64 *scratch_l2,
                           const struct dart_guard_ops *ops, void *ops_ctx);

/*
 * Pins an additional EL2-private outbound SKS shadow buffer at shadow_out_iova
 * (adjacent to shadow_iova inside the same pinned L2 page) and refreshes HW TLB.
 */
int attest_dart_guard_set_shadow_out(struct attest_dart_guard *g, u64 shadow_out_iova,
                                     u64 shadow_out_pa);

/*
 * Attaches a third distinct 16 KiB scratch page so 4-level T8110 DART streams
 * (L0 -> L1 -> L2, TCR_FOUR_LEVEL) can be audited without stack growth.
 */
void attest_dart_guard_set_scratch_l3(struct attest_dart_guard *g, u64 *scratch_l3);

/*
 * Attaches double-buffered EL2-owned 4-level shadow L0 (+ optional aux L1) for
 * 42-bit dart-sep streams where TCR_FOUR_LEVEL is enabled.
 */
int attest_dart_guard_set_shadow_l0(struct attest_dart_guard *g,
                                    const struct attest_dart_shadow_l0_cfg l0_banks[2],
                                    u32 shadow_l0_idx);

/*
 * Audits a 3-table-level (4-level DART) guest tree rooted at l0_pa (L0 -> L1 -> L2 -> leaf).
 */
bool attest_dart_audit_l0_l1_l2(const struct dart_guard_ops *ops, void *ops_ctx, u64 *scratch_l0,
                                u64 *scratch_l1, u64 *scratch_l2, u64 l0_pa, u64 *stripped_ptes);

/*
 * Synchronizes EL2's shadow L1/L2 for sep_sid from guest_l1_pa[sep_sid],
 * stripping any PTE targeting unsafe PA or shadow_iova, and pinning
 * shadow_iova -> shadow_buf_pa. Returns 0 on success, -1 on failure.
 */
int attest_dart_guard_sync_shadow(struct attest_dart_guard *g);

/*
 * Translates a guest SEP IOVA through EL2's validated shadow L1/L2 tables.
 * Refuses the EL2-reserved shadow_iova slot and returns 0 if unmapped or unsafe.
 */
u64 attest_dart_guard_translate(const struct attest_dart_guard *g, u64 iova);

/*
 * Audits a 2-level DART guest page-table tree rooted at l1_pa.
 * legacy_t8020=true uses GENMASK(39,14) PTE extraction; false uses T8110/T6000 GENMASK(39,10)<<14.
 * scratch_l2 (distinct 16 KiB page from scratch_l1) allows auditing all 2048 L1 entries without
 * any artificial L2 table cap.
 */
bool attest_dart_audit_l1_l2(const struct dart_guard_ops *ops, void *ops_ctx, u64 *scratch_l1,
                             u64 *scratch_l2, u64 l1_pa, bool legacy_t8020, u64 *stripped_ptes);

/*
 * Handles one trapped guest MMIO access to a guarded T8110 DART control page.
 * Returns true if handled (either forwarded safely or refused fail-closed).
 */
bool attest_dart_guard_mmio(struct attest_dart_guard *g, u32 off, u64 *val, bool write, int width);

#endif
