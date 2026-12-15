/* SPDX-License-Identifier: MIT */
/*
 * EL2 platform-wide DMA containment guards (P3):
 *   1. T8020 / T6000 DART guard (M1 / M1 Pro / M1 Max / M1 Ultra)
 *   2. Apple SART v0 / v2 / v3 / v4 guard (NVMe ANS2 DMA windows)
 *   3. Apple AGX GPU UAT guard (TTBAT + shared kernel root ARM64-16K tables)
 *
 * Companion to src/attest_dart_guard.{h,c} (T8110 DARTs + dart-sep shadow
 * tables). Pure freestanding C, zero heap allocations, tiny stack frames,
 * and lazy hardware adoption (zero MMIO reads on potentially power-gated
 * peripherals during EL2 boot setup).
 */

#ifndef ATTEST_DMA_GUARD_H
#define ATTEST_DMA_GUARD_H

#include "attest_dart_guard.h"

/* ---- 1. T8020 / T6000 DART guard ---- */

#define DART_T8020_G_STREAM_CMD       0x0020U
#define DART_T8020_G_STREAM_CMD_INVAL 0x00100000U /* BIT(20) */
#define DART_T8020_G_CONFIG           0x0060U
#define DART_T8020_G_STREAM_REMAP     0x0080U
#define DART_T8020_G_TCR_BASE         0x0100U
#define DART_T8020_G_TCR_TRANSLATE    0x00000080U /* BIT(7) */
#define DART_T8020_G_TCR_BYPASS_DART  0x00000100U /* BIT(8) */
#define DART_T8020_G_TCR_BYPASS_DAPF  0x00001000U /* BIT(12) */
#define DART_T8020_G_TCR_REMAP_EN     0x01000000U /* BIT(24) */
#define DART_T8020_G_TTBR_BASE        0x0200U
#define DART_T8020_G_TTBR_VALID       0x80000000U /* BIT(31) */
#define DART_T8020_G_MAX_SIDS         32U
#define DART_T8020_G_TTBR_PER_SID     4U

struct attest_dart_t8020_guard {
    bool is_t6000; /* true: GENMASK(39,10) PTE offset; false: GENMASK(39,14) */
    bool synced_hw;
    u64 guest_l1_pa[DART_T8020_G_MAX_SIDS][DART_T8020_G_TTBR_PER_SID];
    bool guest_ttbr_valid[DART_T8020_G_MAX_SIDS][DART_T8020_G_TTBR_PER_SID];
    u64 *scratch_page;
    u64 *scratch_l2;
    const struct dart_guard_ops *ops;
    void *ops_ctx;

    u64 blocked_bypass;
    u64 blocked_config;
    u64 blocked_bad_ttbr;
    u64 stripped_ptes;
};

int attest_dart_t8020_guard_init(struct attest_dart_t8020_guard *g, bool is_t6000,
                                 u64 *scratch_page, u64 *scratch_l2,
                                 const struct dart_guard_ops *ops, void *ops_ctx);
bool attest_dart_t8020_guard_mmio(struct attest_dart_t8020_guard *g, u32 off, u64 *val, bool write,
                                  int width);

/* ---- 2. Apple SART v0 / v2 / v3 / v4 guard ---- */

#define SART_G_MAX_ENTRIES 24U /* v0/v2/v3: 16 entries; v4: 24 entries */

struct attest_sart_guard {
    u32 version; /* 0, 2, 3, or 4 */
    u32 n_entries;
    bool synced_hw;
    u8 flags[SART_G_MAX_ENTRIES];
    u64 paddr[SART_G_MAX_ENTRIES];
    u64 size[SART_G_MAX_ENTRIES];
    const struct dart_guard_ops *ops;
    void *ops_ctx;

    u64 blocked_unsafe;
    u64 blocked_malformed;
};

int attest_sart_guard_init(struct attest_sart_guard *g, u32 version,
                           const struct dart_guard_ops *ops, void *ops_ctx);
bool attest_sart_guard_mmio(struct attest_sart_guard *g, u32 off, u64 *val, bool write, int width);

/* ---- 3. Apple AGX GPU UAT TTBAT / root-table guard ---- */

#define UAT_G_DESC_VALID  0x0000000000000001ULL
#define UAT_G_DESC_TABLE  0x0000000000000002ULL
#define UAT_G_PA_MASK     0x0000ffffffffc000ULL /* bits [47:14] (16 KiB aligned) */
#define UAT_G_TTBAT_BYTES 1024U                 /* 64 contexts * 16 bytes {ttb0, ttb1} */
#define UAT_G_MAX_TABLES  512U                  /* bounded audit cap per trapped write */

enum attest_uat_role {
    /* gpu-region / uat-ttbs: 64-context TTBAT {ttb0, ttb1} pointing to ARM64-16K L1 roots. */
    ATTEST_UAT_TTBAT = 0,
    /* gfx-shared-region / uat-pagetables: page 0 is shared L1 root; pages 1..N-1 (e.g. 0x40000 on
     * G15/G16/G17) hold firmware-owned immutable L2/L3 tables (read-only to guest). */
    ATTEST_UAT_L1_ROOT = 1,
    /* gfx-shared-l2-region / uat-l2-pagetables (G15/G16/G17): shared L2 pointing to RAM L3s. */
    ATTEST_UAT_L2_TABLE = 2,
};

typedef u64 (*uat_guard_read64_fn)(void *ctx, u32 off);
typedef void (*uat_guard_write64_fn)(void *ctx, u32 off, u64 val);

struct uat_guard_ops {
    dart_guard_pa_safe_fn pa_safe;
    dart_guard_read_page_fn read_page;
    uat_guard_read64_fn hw_read64;
    uat_guard_write64_fn hw_write64;
};

struct attest_uat_guard {
    enum attest_uat_role role;
    u32 region_size;
    u64 *scratch[3]; /* 3 EL2 scratch pages for bounded L1/L2/L3 walk without recursion */
    const struct uat_guard_ops *ops;
    void *ops_ctx;

    u64 blocked_unsafe;
    u64 blocked_malformed;
    u64 audited_writes;
};

int attest_uat_guard_init(struct attest_uat_guard *g, enum attest_uat_role role, u32 region_size,
                          u64 *scratch0, u64 *scratch1, u64 *scratch2,
                          const struct uat_guard_ops *ops, void *ops_ctx);
bool attest_uat_guard_mmio(struct attest_uat_guard *g, u32 off, u64 *val, bool write, int width);

#endif
