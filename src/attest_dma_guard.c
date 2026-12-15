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

static u64 t8020_pte_to_pa(u64 pte, bool is_t6000)
{
    if (is_t6000)
        return ((pte >> 10) & 0x3fffffffULL) << DART_G_PG_SHIFT;
    return pte & 0x000000ffffffc000ULL; /* GENMASK(39, 14) */
}

static bool t8020_audit_table_safe(struct attest_dart_t8020_guard *g, u64 l1_pa)
{
    if (!g->ops->pa_safe(g->ops_ctx, l1_pa, DART_G_PG_SIZE))
        return false;
    if (!g->ops->read_page(g->ops_ctx, l1_pa, g->scratch_page))
        return false;

    u64 l2_pas[32];
    u32 n_l2 = 0;
    for (u32 i = 0; i < DART_G_PTE_COUNT; i++) {
        u64 l1e = g->scratch_page[i];
        if (!(l1e & DART_G_PTE_VALID))
            continue;
        u64 l2_pa = t8020_pte_to_pa(l1e, g->is_t6000);
        if (!g->ops->pa_safe(g->ops_ctx, l2_pa, DART_G_PG_SIZE)) {
            g->stripped_ptes++;
            return false;
        }
        if (n_l2 >= 32)
            return false;
        l2_pas[n_l2++] = l2_pa;
    }

    for (u32 k = 0; k < n_l2; k++) {
        if (!g->ops->read_page(g->ops_ctx, l2_pas[k], g->scratch_page))
            return false;
        for (u32 j = 0; j < DART_G_PTE_COUNT; j++) {
            u64 pte = g->scratch_page[j];
            if (!(pte & DART_G_PTE_VALID))
                continue;
            u64 page_pa = t8020_pte_to_pa(pte, g->is_t6000);
            if (!g->ops->pa_safe(g->ops_ctx, page_pa, DART_G_PG_SIZE)) {
                g->stripped_ptes++;
                return false;
            }
        }
    }
    return true;
}

AURA_XTEXT int attest_dart_t8020_guard_init(struct attest_dart_t8020_guard *g, bool is_t6000,
                                            u64 *scratch_page, const struct dart_guard_ops *ops,
                                            void *ops_ctx)
{
    if (!g || !scratch_page || !ops || !ops->pa_safe || !ops->read_page || !ops->hw_read32 ||
        !ops->hw_write32)
        return -1;
    memset(g, 0, sizeof(*g));
    g->is_t6000 = is_t6000;
    g->scratch_page = scratch_page;
    g->ops = ops;
    g->ops_ctx = ops_ctx;
    return 0;
}

AURA_XTEXT bool attest_dart_t8020_guard_mmio(struct attest_dart_t8020_guard *g, u32 off, u64 *val,
                                             bool write, int width)
{
    if (!g || !val || !g->ops)
        return false;

    if (write && (width != 2 || (off & 3U) != 0)) {
        g->blocked_bad_ttbr++;
        return true;
    }
    if (!write) {
        if (width != 2 || (off & 3U) != 0)
            return false;
        *val = g->ops->hw_read32(g->ops_ctx, off);
        return true;
    }

    u32 wval = (u32)*val;

    /* 1. CONFIG (0x60) & STREAM_REMAP (0x80..0x8c): refuse guest writes. */
    if (off == DART_T8020_G_CONFIG ||
        (off >= DART_T8020_G_STREAM_REMAP && off < DART_T8020_G_STREAM_REMAP + 16U)) {
        g->blocked_config++;
        return true;
    }

    /* 2. TCR[0..31] (0x100..0x17c): forbid bypass (DART/DAPF) and stream remap. */
    if (off >= DART_T8020_G_TCR_BASE && off < DART_T8020_G_TCR_BASE + 4U * DART_T8020_G_MAX_SIDS) {
        if (wval & (DART_T8020_G_TCR_BYPASS_DART | DART_T8020_G_TCR_BYPASS_DAPF |
                    DART_T8020_G_TCR_REMAP_EN)) {
            g->blocked_bypass++;
            return true;
        }
        g->ops->hw_write32(g->ops_ctx, off, wval);
        return true;
    }

    /* 3. TTBR[0..31][0..3] (0x200..0x3fc): validate L1+L2 before programming HW. */
    if (off >= DART_T8020_G_TTBR_BASE &&
        off < DART_T8020_G_TTBR_BASE + 4U * DART_T8020_G_MAX_SIDS * DART_T8020_G_TTBR_PER_SID) {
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
        g->ops->hw_write32(g->ops_ctx, off, wval);
        return true;
    }

    /* 4. STREAM_COMMAND (0x20): re-audit all active TTBRs before TLB invalidation. */
    if (off == DART_T8020_G_STREAM_CMD && (wval & DART_T8020_G_STREAM_CMD_INVAL)) {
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

static void sart_lazy_sync_hw(struct attest_sart_guard *g)
{
    if (g->synced_hw)
        return;
    u32 pbase = sart_paddr_base(g->version);
    u32 sbase = sart_size_base(g->version);
    for (u32 i = 0; i < g->n_entries; i++) {
        u32 cfg = g->ops->hw_read32(g->ops_ctx, 4U * i);
        u32 pa_raw = g->ops->hw_read32(g->ops_ctx, pbase + 4U * i);
        g->paddr[i] = (u64)pa_raw << 12;
        if (g->version == 0U) {
            g->flags[i] = (u8)((cfg >> 24) & 0x1fU);
            g->size[i] = (u64)(cfg & 0x7ffffU) << 12;
        } else if (g->version == 2U) {
            g->flags[i] = (u8)((cfg >> 24) & 0xffU);
            g->size[i] = (u64)(cfg & 0xffffffU) << 12;
        } else {
            g->flags[i] = (u8)(cfg & 0xffU);
            u32 sz_raw = g->ops->hw_read32(g->ops_ctx, sbase + 4U * i);
            g->size[i] = (u64)(sz_raw & 0x3fffffffU) << 12;
        }
    }
    g->synced_hw = true;
}

static bool sart_range_safe(struct attest_sart_guard *g, u64 pa, u64 sz)
{
    if (sz == 0 || pa > UINT64_MAX - sz)
        return false;
    return g->ops->pa_safe(g->ops_ctx, pa, sz);
}

AURA_XTEXT int attest_sart_guard_init(struct attest_sart_guard *g, u32 version,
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

AURA_XTEXT bool attest_sart_guard_mmio(struct attest_sart_guard *g, u32 off, u64 *val, bool write,
                                       int width)
{
    if (!g || !val || !g->ops)
        return false;

    if (write && (width != 2 || (off & 3U) != 0)) {
        g->blocked_malformed++;
        return true;
    }
    if (!write) {
        if (width != 2 || (off & 3U) != 0)
            return false;
        *val = g->ops->hw_read32(g->ops_ctx, off);
        return true;
    }

    sart_lazy_sync_hw(g);

    u32 wval = (u32)*val;
    u32 pbase = sart_paddr_base(g->version);
    u32 sbase = sart_size_base(g->version);
    u32 span = 4U * g->n_entries;

    /* 1. CONFIG[0..N-1] (0x00..span-4). */
    if (off < span) {
        u32 idx = off / 4U;
        u8 new_flags;
        u64 new_size;
        if (g->version == 0U) {
            new_flags = (u8)((wval >> 24) & 0x1fU);
            new_size = (u64)(wval & 0x7ffffU) << 12;
        } else if (g->version == 2U) {
            new_flags = (u8)((wval >> 24) & 0xffU);
            new_size = (u64)(wval & 0xffffffU) << 12;
        } else {
            new_flags = (u8)(wval & 0xffU);
            new_size = g->size[idx];
        }
        if (new_flags != 0 && !sart_range_safe(g, g->paddr[idx], new_size)) {
            g->blocked_unsafe++;
            return true;
        }
        g->flags[idx] = new_flags;
        if (g->version == 0U || g->version == 2U)
            g->size[idx] = new_size;
        g->ops->hw_write32(g->ops_ctx, off, wval);
        return true;
    }

    /* 2. PADDR[0..N-1]. */
    if (off >= pbase && off < pbase + span) {
        u32 idx = (off - pbase) / 4U;
        u64 new_pa = (u64)wval << 12;
        if (g->flags[idx] != 0 && !sart_range_safe(g, new_pa, g->size[idx])) {
            g->blocked_unsafe++;
            return true;
        }
        g->paddr[idx] = new_pa;
        g->ops->hw_write32(g->ops_ctx, off, wval);
        return true;
    }

    /* 3. SIZE[0..N-1] (v3 / v4 only). */
    if (sbase != 0U && off >= sbase && off < sbase + span) {
        u32 idx = (off - sbase) / 4U;
        u64 new_sz = (u64)(wval & 0x3fffffffU) << 12;
        if (g->flags[idx] != 0 && !sart_range_safe(g, g->paddr[idx], new_sz)) {
            g->blocked_unsafe++;
            return true;
        }
        g->size[idx] = new_sz;
        g->ops->hw_write32(g->ops_ctx, off, wval);
        return true;
    }

    /* Refuse unknown register writes inside the SART page fail-closed. */
    g->blocked_malformed++;
    return true;
}

/* ========================================================================
 * 3. Apple AGX GPU UAT Guard (TTBAT + Shared Root ARM64-16K Page Tables)
 * ======================================================================== */

/* Bounded non-recursive walk of an ARM64 16 KiB page-table tree rooted at l1_pa. */
static bool uat_audit_l1_tree(struct attest_uat_guard *g, u64 l1_pa)
{
    if (!g->ops->pa_safe(g->ops_ctx, l1_pa, DART_G_PG_SIZE))
        return false;
    if (!g->ops->read_page(g->ops_ctx, l1_pa, g->scratch[0]))
        return false;

    u32 tables_visited = 1;
    for (u32 i = 0; i < DART_G_PTE_COUNT; i++) {
        u64 l1e = g->scratch[0][i];
        if (!(l1e & UAT_G_DESC_VALID))
            continue;
        u64 target = l1e & UAT_G_PA_MASK;
        if (!(l1e & UAT_G_DESC_TABLE)) {
            /* L1 64 GiB block descriptor: check entire 64 GiB range (always rejects EL2 RAM). */
            if (!g->ops->pa_safe(g->ops_ctx, target, 1ULL << 36))
                return false;
            continue;
        }
        if (++tables_visited > UAT_G_MAX_TABLES)
            return false;
        if (!g->ops->pa_safe(g->ops_ctx, target, DART_G_PG_SIZE))
            return false;
        if (!g->ops->read_page(g->ops_ctx, target, g->scratch[1]))
            return false;

        for (u32 j = 0; j < DART_G_PTE_COUNT; j++) {
            u64 l2e = g->scratch[1][j];
            if (!(l2e & UAT_G_DESC_VALID))
                continue;
            u64 l2_target = l2e & UAT_G_PA_MASK;
            if (!(l2e & UAT_G_DESC_TABLE)) {
                /* L2 32 MiB block descriptor. */
                if (!g->ops->pa_safe(g->ops_ctx, l2_target, 1ULL << 25))
                    return false;
                continue;
            }
            if (++tables_visited > UAT_G_MAX_TABLES)
                return false;
            if (!g->ops->pa_safe(g->ops_ctx, l2_target, DART_G_PG_SIZE))
                return false;
            if (!g->ops->read_page(g->ops_ctx, l2_target, g->scratch[2]))
                return false;

            for (u32 k = 0; k < DART_G_PTE_COUNT; k++) {
                u64 l3e = g->scratch[2][k];
                if (!(l3e & UAT_G_DESC_VALID))
                    continue;
                u64 leaf_pa = l3e & UAT_G_PA_MASK;
                if (!g->ops->pa_safe(g->ops_ctx, leaf_pa, DART_G_PG_SIZE))
                    return false;
            }
        }
    }
    return true;
}

/* Audits a single L1 entry written directly into uat-pagetables (shared kernel root). */
static bool uat_audit_single_l1_entry(struct attest_uat_guard *g, u64 l1e)
{
    if (!(l1e & UAT_G_DESC_VALID))
        return true;
    u64 target = l1e & UAT_G_PA_MASK;
    if (!(l1e & UAT_G_DESC_TABLE))
        return g->ops->pa_safe(g->ops_ctx, target, 1ULL << 36);
    if (!g->ops->pa_safe(g->ops_ctx, target, DART_G_PG_SIZE))
        return false;
    if (!g->ops->read_page(g->ops_ctx, target, g->scratch[1]))
        return false;

    u32 tables_visited = 1;
    for (u32 j = 0; j < DART_G_PTE_COUNT; j++) {
        u64 l2e = g->scratch[1][j];
        if (!(l2e & UAT_G_DESC_VALID))
            continue;
        u64 l2_target = l2e & UAT_G_PA_MASK;
        if (!(l2e & UAT_G_DESC_TABLE)) {
            if (!g->ops->pa_safe(g->ops_ctx, l2_target, 1ULL << 25))
                return false;
            continue;
        }
        if (++tables_visited > UAT_G_MAX_TABLES)
            return false;
        if (!g->ops->pa_safe(g->ops_ctx, l2_target, DART_G_PG_SIZE))
            return false;
        if (!g->ops->read_page(g->ops_ctx, l2_target, g->scratch[2]))
            return false;
        for (u32 k = 0; k < DART_G_PTE_COUNT; k++) {
            u64 l3e = g->scratch[2][k];
            if (!(l3e & UAT_G_DESC_VALID))
                continue;
            if (!g->ops->pa_safe(g->ops_ctx, l3e & UAT_G_PA_MASK, DART_G_PG_SIZE))
                return false;
        }
    }
    return true;
}

AURA_XTEXT int attest_uat_guard_init(struct attest_uat_guard *g, bool is_ttbat, u64 *scratch0,
                                     u64 *scratch1, u64 *scratch2, const struct uat_guard_ops *ops,
                                     void *ops_ctx)
{
    if (!g || !scratch0 || !scratch1 || !scratch2 || !ops || !ops->pa_safe || !ops->read_page ||
        !ops->hw_read64 || !ops->hw_write64)
        return -1;
    memset(g, 0, sizeof(*g));
    g->is_ttbat = is_ttbat;
    g->scratch[0] = scratch0;
    g->scratch[1] = scratch1;
    g->scratch[2] = scratch2;
    g->ops = ops;
    g->ops_ctx = ops_ctx;
    return 0;
}

AURA_XTEXT bool attest_uat_guard_mmio(struct attest_uat_guard *g, u32 off, u64 *val, bool write,
                                      int width)
{
    if (!g || !val || !g->ops)
        return false;

    /* UAT TTBAT and L1 root entries are 64-bit aligned; reject sub-64b/unaligned writes. */
    if (write && (width != 3 || (off & 7U) != 0 || off >= DART_G_PG_SIZE)) {
        g->blocked_malformed++;
        return true;
    }
    if (!write) {
        if (width != 3 || (off & 7U) != 0 || off >= DART_G_PG_SIZE)
            return false;
        *val = g->ops->hw_read64(g->ops_ctx, off);
        return true;
    }

    u64 wval = *val;
    if (g->is_ttbat) {
        if (off >= UAT_G_TTBAT_BYTES) {
            g->blocked_malformed++;
            return true;
        }
        if (wval & UAT_G_DESC_VALID) {
            u64 root_pa = wval & UAT_G_PA_MASK;
            if (!uat_audit_l1_tree(g, root_pa)) {
                g->blocked_unsafe++;
                return true;
            }
        }
    } else {
        if (!uat_audit_single_l1_entry(g, wval)) {
            g->blocked_unsafe++;
            return true;
        }
    }

    g->audited_writes++;
    g->ops->hw_write64(g->ops_ctx, off, wval);
    return true;
}
