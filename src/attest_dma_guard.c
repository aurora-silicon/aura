/* SPDX-License-Identifier: MIT */
/*
 * EL2 platform-wide DMA containment guards (P3):
 *   - T8020 / T6000 DART (M1 family)
 *   - SART v0 / v2 / v3 / v4 (NVMe ANS2)
 *   - AGX GPU UAT (TTBAT + shared kernel root ARM64-16K tables)
 */

#include "attest_dma_guard.h"
#include "attest_monitor.h"

#ifdef ATTEST_MONITOR_HOST
#include <string.h>
#else
#include "string.h"
#endif

/* ========================================================================
 * 1. T8020 / T6000 DART Guard
 * ======================================================================== */

static u64 t8020_ttbr_to_pa(u32 ttbr)
{
    return (u64)(ttbr & 0x7fffffffU) << 12;
}

static bool t8020_audit_table_safe(struct attest_dart_t8020_guard *g, u64 l1_pa)
{
    return attest_dart_audit_l1_l2(g->ops, g->ops_ctx, g->scratch_page, g->scratch_l2, l1_pa,
                                   !g->is_t6000, &g->stripped_ptes);
}

static void t8020_lazy_sync_hw(struct attest_dart_t8020_guard *g)
{
    if (g->synced_hw)
        return;
    for (u32 sid = 0; sid < DART_T8020_G_MAX_SIDS; sid++) {
        for (u32 slot = 0; slot < DART_T8020_G_TTBR_PER_SID; slot++) {
            u32 reg = DART_T8020_G_TTBR_BASE + 4U * (sid * DART_T8020_G_TTBR_PER_SID + slot);
            u32 cur = g->ops->hw_read32(g->ops_ctx, reg);
            if (cur & DART_T8020_G_TTBR_VALID) {
                g->guest_l1_pa[sid][slot] = t8020_ttbr_to_pa(cur);
                g->guest_ttbr_valid[sid][slot] = true;
            }
        }
    }
    g->synced_hw = true;
}

int attest_dart_t8020_guard_init(struct attest_dart_t8020_guard *g, bool is_t6000,
                                 u64 *scratch_page, u64 *scratch_l2,
                                 const struct dart_guard_ops *ops, void *ops_ctx)
{
    if (!g || !scratch_page || !scratch_l2 || scratch_page == scratch_l2 || !ops || !ops->pa_safe ||
        !ops->read_page || !ops->hw_read32 || !ops->hw_write32)
        return -1;
    memset(g, 0, sizeof(*g));
    g->is_t6000 = is_t6000;
    g->scratch_page = scratch_page;
    g->scratch_l2 = scratch_l2;
    g->ops = ops;
    g->ops_ctx = ops_ctx;
    return 0;
}

bool attest_dart_t8020_guard_mmio(struct attest_dart_t8020_guard *g, u32 off, u64 *val, bool write,
                                  int width)
{
    if (!g || !val || !g->ops)
        return false;

    if (write && (width != 2 || (off & 3U) != 0)) {
        g->blocked_bad_ttbr++;
        return true;
    }
    if (!write) {
        if (width == 2 && (off & 3U) == 0) {
            *val = g->ops->hw_read32(g->ops_ctx, off);
            return true;
        }
        if (width == 3 && (off & 7U) == 0) {
            u64 lo = g->ops->hw_read32(g->ops_ctx, off);
            u64 hi = g->ops->hw_read32(g->ops_ctx, off + 4U);
            *val = lo | (hi << 32);
            return true;
        }
        return false;
    }

    t8020_lazy_sync_hw(g);

    u32 wval = (u32)*val;

    /* 1. CONFIG (0x60) & STREAM_REMAP (0x80..0x8c): refuse guest writes. */
    if (off == DART_T8020_G_CONFIG ||
        (off >= DART_T8020_G_STREAM_REMAP && off < DART_T8020_G_STREAM_REMAP + 16U)) {
        g->blocked_config++;
        return true;
    } else if (off >= DART_T8020_G_TCR_BASE &&
               off < DART_T8020_G_TCR_BASE + 4U * DART_T8020_G_MAX_SIDS) {
        if (wval & (DART_T8020_G_TCR_BYPASS_DART | DART_T8020_G_TCR_BYPASS_DAPF |
                    DART_T8020_G_TCR_REMAP_EN)) {
            g->blocked_bypass++;
            return true;
        }
    } else if (off >= DART_T8020_G_TTBR_BASE &&
               off < DART_T8020_G_TTBR_BASE +
                         4U * DART_T8020_G_MAX_SIDS * DART_T8020_G_TTBR_PER_SID) {
        u32 idx = (off - DART_T8020_G_TTBR_BASE) / 4U;
        u32 sid = idx / DART_T8020_G_TTBR_PER_SID;
        u32 slot = idx % DART_T8020_G_TTBR_PER_SID;
        bool valid = (wval & DART_T8020_G_TTBR_VALID) != 0;
        u64 l1_pa = valid ? t8020_ttbr_to_pa(wval) : 0;

        if (valid && !t8020_audit_table_safe(g, l1_pa)) {
            g->blocked_bad_ttbr++;
            return true;
        }
        g->guest_l1_pa[sid][slot] = l1_pa;
        g->guest_ttbr_valid[sid][slot] = valid;
    } else if (off == DART_T8020_G_STREAM_CMD && (wval & DART_T8020_G_STREAM_CMD_INVAL)) {
        for (u32 sid = 0; sid < DART_T8020_G_MAX_SIDS; sid++) {
            for (u32 slot = 0; slot < DART_T8020_G_TTBR_PER_SID; slot++) {
                if (g->guest_ttbr_valid[sid][slot] &&
                    !t8020_audit_table_safe(g, g->guest_l1_pa[sid][slot])) {
                    g->blocked_bad_ttbr++;
                    u32 reg =
                        DART_T8020_G_TTBR_BASE + 4U * (sid * DART_T8020_G_TTBR_PER_SID + slot);
                    g->ops->hw_write32(g->ops_ctx, reg, 0);
                    g->guest_ttbr_valid[sid][slot] = false;
                }
            }
        }
    }

    g->ops->hw_write32(g->ops_ctx, off, wval);
    return true;
}

/* ========================================================================
 * 2. Apple SART v0 / v2 / v3 / v4 Guard (NVMe ANS2)
 * ======================================================================== */

static u32 sart_paddr_base(u32 version)
{
    return version == 4U ? 0x60U : 0x40U;
}

static u32 sart_size_base(u32 version)
{
    if (version == 3U)
        return 0x80U;
    if (version == 4U)
        return 0xc0U;
    return 0U;
}

static void sart_decode_cfg(u32 ver, u32 cfg, u8 *flags, u64 *size)
{
    if (ver == 0U) {
        *flags = (u8)((cfg >> 24) & 0x1fU);
        *size = (u64)(cfg & 0x7ffffU) << 12;
    } else if (ver == 2U) {
        *flags = (u8)((cfg >> 24) & 0xffU);
        *size = (u64)(cfg & 0xffffffU) << 12;
    } else {
        *flags = (u8)(cfg & 0xffU);
    }
}

static void sart_lazy_sync_hw(struct attest_sart_guard *g)
{
    if (g->synced_hw)
        return;
    u32 pbase = sart_paddr_base(g->version);
    u32 sbase = sart_size_base(g->version);
    for (u32 i = 0; i < g->n_entries; i++) {
        u32 cfg = g->ops->hw_read32(g->ops_ctx, 4U * i);
        g->paddr[i] = (u64)g->ops->hw_read32(g->ops_ctx, pbase + 4U * i) << 12;
        sart_decode_cfg(g->version, cfg, &g->flags[i], &g->size[i]);
        if (sbase)
            g->size[i] = (u64)(g->ops->hw_read32(g->ops_ctx, sbase + 4U * i) & 0x3fffffffU) << 12;
    }
    g->synced_hw = true;
}

static bool sart_range_safe(struct attest_sart_guard *g, u64 pa, u64 sz)
{
    if (sz == 0 || pa > UINT64_MAX - sz)
        return false;
    return g->ops->pa_safe(g->ops_ctx, pa, sz);
}

int attest_sart_guard_init(struct attest_sart_guard *g, u32 version,
                           const struct dart_guard_ops *ops, void *ops_ctx)
{
    if (!g || !ops || !ops->pa_safe || !ops->hw_read32 || !ops->hw_write32)
        return -1;
    if (version != 0U && version != 2U && version != 3U && version != 4U)
        return -1;
    memset(g, 0, sizeof(*g));
    g->version = version;
    g->n_entries = (version == 4U) ? 24U : 16U;
    g->ops = ops;
    g->ops_ctx = ops_ctx;
    /* Do NOT read SART hardware here; lazily adopt on first trapped access when powered on. */
    return 0;
}

bool attest_sart_guard_mmio(struct attest_sart_guard *g, u32 off, u64 *val, bool write, int width)
{
    if (!g || !val || !g->ops)
        return false;

    if (write && (width != 2 || (off & 3U) != 0)) {
        g->blocked_malformed++;
        return true;
    }
    if (!write) {
        if (width == 2 && (off & 3U) == 0) {
            *val = g->ops->hw_read32(g->ops_ctx, off);
            return true;
        }
        if (width == 3 && (off & 7U) == 0) {
            u64 lo = g->ops->hw_read32(g->ops_ctx, off);
            u64 hi = g->ops->hw_read32(g->ops_ctx, off + 4U);
            *val = lo | (hi << 32);
            return true;
        }
        return false;
    }

    sart_lazy_sync_hw(g);

    u32 wval = (u32)*val;
    u32 pbase = sart_paddr_base(g->version);
    u32 sbase = sart_size_base(g->version);
    u32 span = 4U * g->n_entries;

    /* 1. CONFIG[0..N-1] (0x00..span-4), 2. PADDR[0..N-1], 3. SIZE[0..N-1] (v3/v4). */
    if (off < span) {
        u32 idx = off / 4U;
        u8 new_flags = 0;
        u64 new_size = g->size[idx];
        sart_decode_cfg(g->version, wval, &new_flags, &new_size);
        if (new_flags != 0 && !sart_range_safe(g, g->paddr[idx], new_size)) {
            g->blocked_unsafe++;
            return true;
        }
        g->flags[idx] = new_flags;
        g->size[idx] = new_size;
    } else if (off >= pbase && off < pbase + span) {
        u32 idx = (off - pbase) / 4U;
        u64 new_pa = (u64)wval << 12;
        if (g->flags[idx] != 0 && !sart_range_safe(g, new_pa, g->size[idx])) {
            g->blocked_unsafe++;
            return true;
        }
        g->paddr[idx] = new_pa;
    } else if (sbase != 0U && off >= sbase && off < sbase + span) {
        u32 idx = (off - sbase) / 4U;
        u64 new_sz = (u64)(wval & 0x3fffffffU) << 12;
        if (g->flags[idx] != 0 && !sart_range_safe(g, g->paddr[idx], new_sz)) {
            g->blocked_unsafe++;
            return true;
        }
        g->size[idx] = new_sz;
    } else {
        g->blocked_malformed++;
        return true;
    }

    g->ops->hw_write32(g->ops_ctx, off, wval);
    return true;
}

/* ========================================================================
 * 3. Apple AGX GPU UAT Guard (TTBAT + Shared Root ARM64-16K Page Tables)
 * ======================================================================== */

/* Audits one ARM64-16K L2 descriptor (32 MiB block or L3 leaf table page). */
static bool uat_audit_l2_entry(struct attest_uat_guard *g, u64 l2e, u32 *tables_visited)
{
    if (!(l2e & UAT_G_DESC_VALID))
        return true;
    u64 l2_target = l2e & UAT_G_PA_MASK;
    if (!(l2e & UAT_G_DESC_TABLE))
        return g->ops->pa_safe(g->ops_ctx, l2_target, 1ULL << 25);
    if (++(*tables_visited) > UAT_G_MAX_TABLES)
        return false;
    if (!g->ops->pa_safe(g->ops_ctx, l2_target, DART_G_PG_SIZE) ||
        !g->ops->read_page(g->ops_ctx, l2_target, g->scratch[2]))
        return false;
    for (u32 k = 0; k < DART_G_PTE_COUNT; k++) {
        u64 l3e = g->scratch[2][k];
        if ((l3e & UAT_G_DESC_VALID) &&
            !g->ops->pa_safe(g->ops_ctx, l3e & UAT_G_PA_MASK, DART_G_PG_SIZE))
            return false;
    }
    return true;
}

/* Audits one ARM64-16K L1 descriptor (block or L2->L3 table subtree) with shared table budget. */
static bool uat_audit_l1_entry(struct attest_uat_guard *g, u64 l1e, u32 *tables_visited)
{
    if (!(l1e & UAT_G_DESC_VALID))
        return true;
    u64 target = l1e & UAT_G_PA_MASK;
    if (!(l1e & UAT_G_DESC_TABLE))
        return g->ops->pa_safe(g->ops_ctx, target, 1ULL << 36);
    if (++(*tables_visited) > UAT_G_MAX_TABLES)
        return false;
    if (!g->ops->pa_safe(g->ops_ctx, target, DART_G_PG_SIZE) ||
        !g->ops->read_page(g->ops_ctx, target, g->scratch[1]))
        return false;

    for (u32 j = 0; j < DART_G_PTE_COUNT; j++) {
        if (!uat_audit_l2_entry(g, g->scratch[1][j], tables_visited))
            return false;
    }
    return true;
}

static bool uat_audit_l1_tree(struct attest_uat_guard *g, u64 l1_pa)
{
    if (!g->ops->pa_safe(g->ops_ctx, l1_pa, DART_G_PG_SIZE) ||
        !g->ops->read_page(g->ops_ctx, l1_pa, g->scratch[0]))
        return false;

    u32 tables_visited = 1;
    for (u32 i = 0; i < DART_G_PTE_COUNT; i++) {
        if (!uat_audit_l1_entry(g, g->scratch[0][i], &tables_visited))
            return false;
    }
    return true;
}

int attest_uat_guard_init(struct attest_uat_guard *g, enum attest_uat_role role, u32 region_size,
                          u64 *scratch0, u64 *scratch1, u64 *scratch2,
                          const struct uat_guard_ops *ops, void *ops_ctx)
{
    if (!g || !scratch0 || !scratch1 || !scratch2 || !ops || !ops->pa_safe || !ops->read_page ||
        !ops->hw_read64 || !ops->hw_write64)
        return -1;
    if (role != ATTEST_UAT_TTBAT && role != ATTEST_UAT_L1_ROOT && role != ATTEST_UAT_L2_TABLE)
        return -1;
    if (region_size < DART_G_PG_SIZE || (region_size & (DART_G_PG_SIZE - 1)))
        return -1;
    memset(g, 0, sizeof(*g));
    g->role = role;
    g->region_size = region_size;
    g->scratch[0] = scratch0;
    g->scratch[1] = scratch1;
    g->scratch[2] = scratch2;
    g->ops = ops;
    g->ops_ctx = ops_ctx;
    return 0;
}

static bool uat_audit_one_word(struct attest_uat_guard *g, u32 off, u64 wval)
{
    if (g->role == ATTEST_UAT_TTBAT) {
        if (off >= UAT_G_TTBAT_BYTES) {
            g->blocked_malformed++;
            return false;
        }
        if (wval & UAT_G_DESC_VALID) {
            u64 root_pa = wval & UAT_G_PA_MASK;
            if (!uat_audit_l1_tree(g, root_pa)) {
                g->blocked_unsafe++;
                return false;
            }
        }
        return true;
    }
    if (g->role == ATTEST_UAT_L1_ROOT) {
        /* Pages 1..N-1 of gfx-shared-region hold firmware-owned immutable L2/L3 subtables. */
        if (off >= DART_G_PG_SIZE) {
            g->blocked_unsafe++;
            return false;
        }
        u32 tables_visited = 0;
        if (!uat_audit_l1_entry(g, wval, &tables_visited)) {
            g->blocked_unsafe++;
            return false;
        }
        return true;
    }
    if (off >= DART_G_PG_SIZE) {
        g->blocked_unsafe++;
        return false;
    }
    u32 tables_visited = 0;
    if (!uat_audit_l2_entry(g, wval, &tables_visited)) {
        g->blocked_unsafe++;
        return false;
    }
    return true;
}

bool attest_uat_guard_mmio(struct attest_uat_guard *g, u32 off, u64 *val, bool write, int width)
{
    if (!g || !val || !g->ops || width < 0 || width > 6)
        return false;

    u32 bytes = 1U << (u32)width;
    if (off >= g->region_size || bytes > g->region_size - off) {
        if (write) {
            g->blocked_malformed++;
            return true;
        }
        return false;
    }

    if (!write) {
        if (width < 3) {
            if ((off & (bytes - 1U)) != 0)
                return false;
            u64 w = g->ops->hw_read64(g->ops_ctx, off & ~7U);
            u32 shift = (off & 7U) * 8U;
            u64 mask = (1ULL << (bytes * 8U)) - 1ULL;
            *val = (w >> shift) & mask;
            return true;
        }
        if (width > 5 || (off & 7U) != 0)
            return false;
        u32 nwords = bytes / 8U;
        for (u32 i = 0; i < nwords; i++)
            val[i] = g->ops->hw_read64(g->ops_ctx, off + 8U * i);
        return true;
    }

    /* UAT writes must be 64-bit aligned (8B STR/STLR, 16B STP/STR Q, 32B STP Q, 64B DC ZVA). */
    if (width < 3 || (off & 7U) != 0) {
        g->blocked_malformed++;
        return true;
    }

    u32 nwords = bytes / 8U;
    /* Audit every 64-bit word before committing any word so partial bad writes never land. */
    for (u32 i = 0; i < nwords; i++) {
        if (!uat_audit_one_word(g, off + 8U * i, val[i]))
            return true;
    }
    for (u32 i = 0; i < nwords; i++) {
        g->audited_writes++;
        g->ops->hw_write64(g->ops_ctx, off + 8U * i, val[i]);
    }
    return true;
}
