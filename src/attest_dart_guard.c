/* SPDX-License-Identifier: MIT */
/*
 * EL2 T8110 DART DMA containment and dart-sep shadow page-table guard (P3).
 *
 * Pure freestanding C (zero heap allocations, tiny stack frames < 512 B)
 * verified under QEMU AArch64 EL2 and host ASan/UBSan.
 */

#include "attest_dart_guard.h"
#include "attest_monitor.h"

#ifdef ATTEST_MONITOR_HOST
#include <string.h>
#else
#include "string.h"
#endif

static u64 dart_ttbr_to_pa(u32 ttbr)
{
    return (u64)((ttbr >> 2) & 0x0fffffffU) << DART_G_PG_SHIFT;
}

static u32 dart_pa_to_ttbr(u64 pa)
{
    return (u32)(((pa >> DART_G_PG_SHIFT) & 0x0fffffffULL) << 2) | DART_G_TTBR_VALID;
}

static u64 dart_pte_to_pa(u64 pte)
{
    /* APPLE_DART2 PTE PA field is bits [37:10] -> 42-bit PA (bits [41:14]). */
    return ((pte >> 10) & 0x0fffffffULL) << DART_G_PG_SHIFT;
}

static u64 dart_pa_to_pte(u64 pa, u64 flags)
{
    return (((pa >> DART_G_PG_SHIFT) & 0x0fffffffULL) << 10) | flags;
}

static void dart_clean(struct attest_dart_guard *g, const void *va, size_t len)
{
    if (g->ops && g->ops->clean_pt)
        g->ops->clean_pt(g->ops_ctx, va, len);
}

static bool dart_banks_disjoint(const struct attest_dart_shadow_bank *a,
                                const struct attest_dart_shadow_bank *b)
{
    if (a->l1_pa == b->l1_pa)
        return false;
    for (u32 i = 0; i < a->l2_count; i++) {
        if (a->l2_pa[i] == b->l1_pa)
            return false;
        for (u32 j = 0; j < b->l2_count; j++) {
            if (a->l2_pa[i] == b->l2_pa[j] || b->l2_pa[j] == a->l1_pa)
                return false;
        }
    }
    return true;
}

int attest_dart_guard_init(struct attest_dart_guard *g, bool is_sep_dart, u32 sep_sid,
                           const struct attest_dart_shadow_cfg banks[2], u64 shadow_iova,
                           u64 shadow_buf_pa, u64 *scratch_page, u64 *scratch_l2,
                           const struct dart_guard_ops *ops, void *ops_ctx)
{
    if (!g || !ops || !ops->pa_safe || !ops->read_page || !ops->hw_read32 || !ops->hw_write32 ||
        !scratch_page || !scratch_l2 || scratch_page == scratch_l2)
        return -1;
    if (is_sep_dart) {
        if (sep_sid >= DART_G_MAX_SIDS || !banks || (shadow_iova & (DART_G_PG_SIZE - 1)) ||
            (shadow_buf_pa & (DART_G_PG_SIZE - 1)) || shadow_iova == 0 ||
            (shadow_iova & ~DART_G_LOW_MASK) != 0 || shadow_buf_pa == 0)
            return -1;
        for (u32 b = 0; b < 2; b++) {
            if (!banks[b].l1 || (banks[b].l1_pa & (DART_G_PG_SIZE - 1)) ||
                (banks[b].l1_pa >> DART_G_PG_SHIFT) > 0x0fffffffULL || !banks[b].l2_vas ||
                !banks[b].l2_pas || banks[b].l2_count < 2 ||
                banks[b].l2_count > DART_G_SHADOW_L2_POOL)
                return -1;
            for (u32 i = 0; i < banks[b].l2_count; i++) {
                if (!banks[b].l2_vas[i] || (banks[b].l2_pas[i] & (DART_G_PG_SIZE - 1)) ||
                    banks[b].l2_pas[i] == banks[b].l1_pa)
                    return -1;
                for (u32 j = i + 1; j < banks[b].l2_count; j++) {
                    if (banks[b].l2_pas[i] == banks[b].l2_pas[j])
                        return -1;
                }
            }
        }
    }

    memset(g, 0, sizeof(*g));
    g->is_sep_dart = is_sep_dart;
    g->sep_sid = sep_sid;
    g->num_sids = DART_G_MAX_SIDS;
    g->scratch_page = scratch_page;
    g->scratch_l2 = scratch_l2;
    g->ops = ops;
    g->ops_ctx = ops_ctx;

    if (is_sep_dart) {
        g->shadow_iova = shadow_iova;
        g->shadow_buf_pa = shadow_buf_pa;
        for (u32 b = 0; b < 2; b++) {
            g->banks[b].l1 = banks[b].l1;
            g->banks[b].l1_pa = banks[b].l1_pa;
            g->banks[b].l2_count = banks[b].l2_count;
            for (u32 i = 0; i < banks[b].l2_count; i++) {
                g->banks[b].l2[i] = banks[b].l2_vas[i];
                g->banks[b].l2_pa[i] = banks[b].l2_pas[i];
            }
            g->banks[b].ttbr_l1_val = dart_pa_to_ttbr(banks[b].l1_pa);
        }
        if (!dart_banks_disjoint(&g->banks[0], &g->banks[1]))
            return -1;
        g->shadow_ttbr_val = g->banks[0].ttbr_l1_val;

        /* Adopt any safe boot-time TCR/TTBR[sep_sid] so existing SEP mappings remain intact. */
        u32 cur_tcr = ops->hw_read32(ops_ctx, DART_G_TCR_BASE + 4U * sep_sid);
        g->guest_four_level[sep_sid] = (cur_tcr & DART_G_TCR_FOUR_LEVEL) != 0;
        u32 cur_ttbr = ops->hw_read32(ops_ctx, DART_G_TTBR_BASE + 4U * sep_sid);
        if (cur_ttbr & DART_G_TTBR_VALID) {
            u64 cur_pa = dart_ttbr_to_pa(cur_ttbr);
            if (cur_pa != g->banks[0].l1_pa && cur_pa != g->banks[1].l1_pa &&
                ops->pa_safe(ops_ctx, cur_pa, DART_G_PG_SIZE)) {
                g->guest_l1_pa[sep_sid] = cur_pa;
                g->guest_ttbr_valid[sep_sid] = true;
            }
        }

        /*
         * For 3-level dart-sep, build clean shadow L1/L2 in bank 0, clean to PoC,
         * switch HW TTBR, then invalidate sep_sid TLB.
         * For 4-level dart-sep, attest_dart_guard_set_shadow_l0() installs L0.
         */
        if (!g->guest_four_level[sep_sid]) {
            if (attest_dart_guard_sync_shadow(g) != 0)
                return -1;
            ops->hw_write32(ops_ctx, DART_G_TLB_CMD,
                            (DART_G_TLB_CMD_OP_SID << DART_G_TLB_CMD_OP_SHIFT) |
                                (sep_sid & DART_G_TLB_CMD_STREAM));
        }
    }

    return 0;
}

void attest_dart_guard_set_scratch_l3(struct attest_dart_guard *g, u64 *scratch_l3)
{
    if (!g || !scratch_l3 || scratch_l3 == g->scratch_page || scratch_l3 == g->scratch_l2)
        return;
    g->scratch_l3 = scratch_l3;
}

int attest_dart_guard_set_shadow_l0(struct attest_dart_guard *g,
                                    const struct attest_dart_shadow_l0_cfg l0_banks[2],
                                    u32 shadow_l0_idx)
{
    if (!g || !g->is_sep_dart || !g->banks[0].l1 || !g->banks[1].l1 || !g->ops || !g->scratch_l3 ||
        !l0_banks || shadow_l0_idx >= DART_G_PTE_COUNT)
        return -1;
    for (u32 b = 0; b < 2; b++) {
        if (!l0_banks[b].l0 || (l0_banks[b].l0_pa & (DART_G_PG_SIZE - 1)) ||
            (l0_banks[b].l0_pa >> DART_G_PG_SHIFT) > 0x0fffffffULL)
            return -1;
        if (l0_banks[b].l1_aux && (l0_banks[b].l1_aux_pa & (DART_G_PG_SIZE - 1)))
            return -1;
        if (l0_banks[b].l0_pa == g->banks[0].l1_pa || l0_banks[b].l0_pa == g->banks[1].l1_pa)
            return -1;
    }
    if (l0_banks[0].l0_pa == l0_banks[1].l0_pa)
        return -1;
    if (l0_banks[0].l1_aux && l0_banks[1].l1_aux && l0_banks[0].l1_aux_pa == l0_banks[1].l1_aux_pa)
        return -1;

    for (u32 b = 0; b < 2; b++) {
        g->banks[b].l0 = l0_banks[b].l0;
        g->banks[b].l0_pa = l0_banks[b].l0_pa;
        g->banks[b].l1_aux = l0_banks[b].l1_aux;
        g->banks[b].l1_aux_pa = l0_banks[b].l1_aux_pa;
        g->banks[b].ttbr_l0_val = dart_pa_to_ttbr(l0_banks[b].l0_pa);
    }
    g->shadow_l0_idx = shadow_l0_idx;

    if (g->guest_ttbr_valid[g->sep_sid] &&
        (g->guest_l1_pa[g->sep_sid] == g->banks[0].l0_pa ||
         g->guest_l1_pa[g->sep_sid] == g->banks[1].l0_pa)) {
        g->guest_l1_pa[g->sep_sid] = 0;
        g->guest_ttbr_valid[g->sep_sid] = false;
    }

    if (attest_dart_guard_sync_shadow(g) != 0)
        return -1;
    g->ops->hw_write32(g->ops_ctx, DART_G_TLB_CMD,
                       (DART_G_TLB_CMD_OP_SID << DART_G_TLB_CMD_OP_SHIFT) |
                           (g->sep_sid & DART_G_TLB_CMD_STREAM));
    return 0;
}

/* Shared 2-level DART guest table audit (T8110/T6000 and legacy T8020). */
bool attest_dart_audit_l1_l2(const struct dart_guard_ops *ops, void *ops_ctx, u64 *scratch_l1,
                             u64 *scratch_l2, u64 l1_pa, bool legacy_t8020, u64 *stripped_ptes)
{
    if (!scratch_l1 || !scratch_l2 || scratch_l1 == scratch_l2 ||
        !ops->pa_safe(ops_ctx, l1_pa, DART_G_PG_SIZE) ||
        !ops->read_page(ops_ctx, l1_pa, scratch_l1))
        return false;

    for (u32 i = 0; i < DART_G_PTE_COUNT; i++) {
        u64 l1e = scratch_l1[i];
        if (!(l1e & DART_G_PTE_VALID))
            continue;
        u64 l2_pa = legacy_t8020 ? (l1e & 0x000000ffffffc000ULL) : dart_pte_to_pa(l1e);
        if (!ops->pa_safe(ops_ctx, l2_pa, DART_G_PG_SIZE)) {
            if (stripped_ptes)
                (*stripped_ptes)++;
            return false;
        }
        if (!ops->read_page(ops_ctx, l2_pa, scratch_l2))
            return false;
        for (u32 j = 0; j < DART_G_PTE_COUNT; j++) {
            u64 pte = scratch_l2[j];
            if (!(pte & DART_G_PTE_VALID))
                continue;
            u64 page_pa = legacy_t8020 ? (pte & 0x000000ffffffc000ULL) : dart_pte_to_pa(pte);
            if (!ops->pa_safe(ops_ctx, page_pa, DART_G_PG_SIZE)) {
                if (stripped_ptes)
                    (*stripped_ptes)++;
                return false;
            }
        }
    }
    return true;
}

/* 3-table-level (4-level T8110 DART) guest table audit: L0 -> L1 -> L2 -> leaf PA. */
bool attest_dart_audit_l0_l1_l2(const struct dart_guard_ops *ops, void *ops_ctx, u64 *scratch_l0,
                                u64 *scratch_l1, u64 *scratch_l2, u64 l0_pa, u64 *stripped_ptes)
{
    if (!scratch_l0 || !scratch_l1 || !scratch_l2 || scratch_l0 == scratch_l1 ||
        scratch_l0 == scratch_l2 || scratch_l1 == scratch_l2 ||
        !ops->pa_safe(ops_ctx, l0_pa, DART_G_PG_SIZE) ||
        !ops->read_page(ops_ctx, l0_pa, scratch_l0))
        return false;

    for (u32 i = 0; i < DART_G_PTE_COUNT; i++) {
        u64 l0e = scratch_l0[i];
        if (!(l0e & DART_G_PTE_VALID))
            continue;
        u64 l1_pa = dart_pte_to_pa(l0e);
        if (!attest_dart_audit_l1_l2(ops, ops_ctx, scratch_l1, scratch_l2, l1_pa, false,
                                     stripped_ptes))
            return false;
    }
    return true;
}

static bool audit_guest_table_safe(struct attest_dart_guard *g, u32 sid, u64 root_pa,
                                   bool four_level)
{
    (void)sid;
    if (four_level) {
        if (!g->scratch_l3)
            return false;
        return attest_dart_audit_l0_l1_l2(g->ops, g->ops_ctx, g->scratch_page, g->scratch_l2,
                                          g->scratch_l3, root_pa, &g->stripped_ptes);
    }
    return attest_dart_audit_l1_l2(g->ops, g->ops_ctx, g->scratch_page, g->scratch_l2, root_pa,
                                   false, &g->stripped_ptes);
}

/* Lazily adopts pre-existing boot-time HW TCR/TTBRs on first write when powered on. */
static void dart_t8110_lazy_sync_hw(struct attest_dart_guard *g)
{
    if (g->synced_hw)
        return;
    u32 n_sids = g->ops->hw_read32(g->ops_ctx, DART_G_PARAMS4) & DART_G_PARAMS4_SIDS;
    if (n_sids == 0 || n_sids > DART_G_MAX_SIDS)
        n_sids = DART_G_MAX_SIDS;
    g->num_sids = n_sids;
    for (u32 sid = 0; sid < n_sids; sid++) {
        if (g->is_sep_dart && sid == g->sep_sid)
            continue;
        u32 tcr = g->ops->hw_read32(g->ops_ctx, DART_G_TCR_BASE + 4U * sid);
        g->guest_four_level[sid] = (tcr & DART_G_TCR_FOUR_LEVEL) != 0;
        u32 cur = g->ops->hw_read32(g->ops_ctx, DART_G_TTBR_BASE + 4U * sid);
        if (cur & DART_G_TTBR_VALID) {
            g->guest_l1_pa[sid] = dart_ttbr_to_pa(cur);
            g->guest_ttbr_valid[sid] = true;
        }
    }
    g->synced_hw = true;
}

int attest_dart_guard_set_shadow_out(struct attest_dart_guard *g, u64 shadow_out_iova,
                                     u64 shadow_out_pa)
{
    if (!g || !g->is_sep_dart || !g->banks[0].l1 || !g->ops)
        return -1;
    if ((shadow_out_iova & (DART_G_PG_SIZE - 1)) || (shadow_out_pa & (DART_G_PG_SIZE - 1)) ||
        shadow_out_iova == 0 || (shadow_out_iova & ~DART_G_LOW_MASK) != 0 || shadow_out_pa == 0 ||
        shadow_out_iova == g->shadow_iova)
        return -1;
    /* Must share the same L1 slot as shadow_iova so both live in EL2's pinned_l2 page. */
    if (((shadow_out_iova >> DART_G_L1_SHIFT) & 0x7ffULL) !=
        ((g->shadow_iova >> DART_G_L1_SHIFT) & 0x7ffULL))
        return -1;

    g->shadow_out_iova = shadow_out_iova;
    g->shadow_out_pa = shadow_out_pa;
    if (attest_dart_guard_sync_shadow(g) != 0)
        return -1;
    g->ops->hw_write32(g->ops_ctx, DART_G_TLB_CMD,
                       (DART_G_TLB_CMD_OP_SID << DART_G_TLB_CMD_OP_SHIFT) |
                           (g->sep_sid & DART_G_TLB_CMD_STREAM));
    return 0;
}

static void dart_sync_l1_table(struct attest_dart_guard *g, struct attest_dart_shadow_bank *bank,
                               u64 guest_l1_pa, u64 *dst_l1, bool pin_shadow, u64 *pinned_l2,
                               u64 pinned_l2_pa, u32 *next_l2)
{
    u32 shadow_l1_idx = (u32)((g->shadow_iova >> DART_G_L1_SHIFT) & 0x7ffULL);
    u32 shadow_l2_idx = (u32)((g->shadow_iova >> DART_G_PG_SHIFT) & 0x7ffULL);
    bool has_out = (g->shadow_out_pa != 0 && g->shadow_out_iova != 0);
    u32 shadow_out_l2_idx = (u32)((g->shadow_out_iova >> DART_G_PG_SHIFT) & 0x7ffULL);

    memset(dst_l1, 0, DART_G_PG_SIZE);

    if (guest_l1_pa != 0 && g->ops->pa_safe(g->ops_ctx, guest_l1_pa, DART_G_PG_SIZE) &&
        g->ops->read_page(g->ops_ctx, guest_l1_pa, g->scratch_page)) {
        u32 idx_list[DART_G_SHADOW_L2_POOL];
        u64 l2_list[DART_G_SHADOW_L2_POOL];
        u32 n_entries = 0;

        for (u32 i = 0; i < DART_G_PTE_COUNT; i++) {
            u64 l1e = g->scratch_page[i];
            if (!(l1e & DART_G_PTE_VALID))
                continue;
            u64 gl2_pa = dart_pte_to_pa(l1e);
            if (!g->ops->pa_safe(g->ops_ctx, gl2_pa, DART_G_PG_SIZE)) {
                g->stripped_ptes++;
                continue;
            }
            if (n_entries >= DART_G_SHADOW_L2_POOL) {
                g->stripped_ptes++;
                continue;
            }
            idx_list[n_entries] = i;
            l2_list[n_entries] = gl2_pa;
            n_entries++;
        }

        for (u32 k = 0; k < n_entries; k++) {
            u32 l1_i = idx_list[k];
            u64 *dst_l2;
            u64 dst_l2_pa;

            if (pin_shadow && l1_i == shadow_l1_idx) {
                dst_l2 = pinned_l2;
                dst_l2_pa = pinned_l2_pa;
            } else {
                if (*next_l2 >= bank->l2_count) {
                    g->stripped_ptes++;
                    continue;
                }
                dst_l2 = bank->l2[*next_l2];
                dst_l2_pa = bank->l2_pa[*next_l2];
                (*next_l2)++;
                memset(dst_l2, 0, DART_G_PG_SIZE);
            }

            if (!g->ops->read_page(g->ops_ctx, l2_list[k], g->scratch_page)) {
                g->stripped_ptes++;
                continue;
            }

            for (u32 j = 0; j < DART_G_PTE_COUNT; j++) {
                /* Never allow guest to alias EL2's reserved shadow IOVA slots. */
                if (pin_shadow && l1_i == shadow_l1_idx &&
                    (j == shadow_l2_idx || (has_out && j == shadow_out_l2_idx))) {
                    if (g->scratch_page[j] & DART_G_PTE_VALID)
                        g->stripped_ptes++;
                    continue;
                }
                u64 pte = g->scratch_page[j];
                if (!(pte & DART_G_PTE_VALID))
                    continue;
                u64 page_pa = dart_pte_to_pa(pte);
                if (!g->ops->pa_safe(g->ops_ctx, page_pa, DART_G_PG_SIZE)) {
                    g->stripped_ptes++;
                    continue;
                }
                dst_l2[j] = pte;
            }

            if (!pin_shadow || l1_i != shadow_l1_idx) {
                dart_clean(g, dst_l2, DART_G_PG_SIZE);
                dst_l1[l1_i] = dart_pa_to_pte(dst_l2_pa, DART_G_PTE_VALID);
            }
        }
    }

    if (pin_shadow) {
        pinned_l2[shadow_l2_idx] = dart_pa_to_pte(g->shadow_buf_pa, DART_G_PTE_LEAF_FLAGS);
        if (has_out)
            pinned_l2[shadow_out_l2_idx] = dart_pa_to_pte(g->shadow_out_pa, DART_G_PTE_LEAF_FLAGS);
        dart_clean(g, pinned_l2, DART_G_PG_SIZE);
        dst_l1[shadow_l1_idx] = dart_pa_to_pte(pinned_l2_pa, DART_G_PTE_VALID);
    }
    dart_clean(g, dst_l1, DART_G_PG_SIZE);
}

int attest_dart_guard_sync_shadow(struct attest_dart_guard *g)
{
    if (!g || !g->is_sep_dart)
        return -1;

    u32 next = g->hw_ttbr_installed ? (g->active_bank ^ 1U) : 0U;
    struct attest_dart_shadow_bank *b = &g->banks[next];
    if (!b->l1 || b->l2_count < 2)
        return -1;
    if (g->guest_four_level[g->sep_sid] && (!b->l0 || !g->scratch_l3))
        return -1;

    u64 *pinned_l2 = b->l2[0];
    u64 pinned_l2_pa = b->l2_pa[0];
    memset(pinned_l2, 0, DART_G_PG_SIZE);
    u32 next_l2 = 1;

    if (!g->guest_four_level[g->sep_sid]) {
        u64 guest_l1 = g->guest_ttbr_valid[g->sep_sid] ? g->guest_l1_pa[g->sep_sid] : 0;
        dart_sync_l1_table(g, b, guest_l1, b->l1, true, pinned_l2, pinned_l2_pa, &next_l2);
    } else {
        memset(b->l0, 0, DART_G_PG_SIZE);
        u64 pinned_guest_l1 = 0;
        bool used_aux = false;
        u64 guest_l0 = g->guest_ttbr_valid[g->sep_sid] ? g->guest_l1_pa[g->sep_sid] : 0;

        if (guest_l0 != 0 && g->ops->pa_safe(g->ops_ctx, guest_l0, DART_G_PG_SIZE) &&
            g->ops->read_page(g->ops_ctx, guest_l0, g->scratch_l3)) {
            for (u32 i = 0; i < DART_G_PTE_COUNT; i++) {
                u64 l0e = g->scratch_l3[i];
                if (!(l0e & DART_G_PTE_VALID))
                    continue;
                u64 gl1_pa = dart_pte_to_pa(l0e);
                if (!g->ops->pa_safe(g->ops_ctx, gl1_pa, DART_G_PG_SIZE)) {
                    g->stripped_ptes++;
                    continue;
                }
                if (i == g->shadow_l0_idx) {
                    pinned_guest_l1 = gl1_pa;
                } else if (b->l1_aux && !used_aux) {
                    used_aux = true;
                    dart_sync_l1_table(g, b, gl1_pa, b->l1_aux, false, pinned_l2, pinned_l2_pa,
                                       &next_l2);
                    b->l0[i] = dart_pa_to_pte(b->l1_aux_pa, DART_G_PTE_VALID);
                } else {
                    g->stripped_ptes++;
                }
            }
        }

        dart_sync_l1_table(g, b, pinned_guest_l1, b->l1, true, pinned_l2, pinned_l2_pa, &next_l2);
        b->l0[g->shadow_l0_idx] = dart_pa_to_pte(b->l1_pa, DART_G_PTE_VALID);
        dart_clean(g, b->l0, DART_G_PG_SIZE);
    }

    /* Publish only after the entire inactive bank is built and cleaned to PoC. */
    g->active_bank = next;
    g->shadow_ttbr_val = b->ttbr_l1_val;
    g->shadow_ttbr_l0_val = b->ttbr_l0_val;
    g->hw_ttbr_installed = true;
    g->ops->hw_write32(g->ops_ctx, DART_G_TTBR_BASE + 4U * g->sep_sid,
                       g->guest_four_level[g->sep_sid] ? b->ttbr_l0_val : b->ttbr_l1_val);
    g->shadow_syncs++;
    return 0;
}

u64 attest_dart_guard_translate(const struct attest_dart_guard *g, u64 iova)
{
    if (!g || !g->is_sep_dart)
        return 0;

    const struct attest_dart_shadow_bank *b = &g->banks[g->active_bank];
    if (!b->l1)
        return 0;

    u64 low = iova & DART_G_LOW_MASK;
    u64 low_pg = low & ~(DART_G_PG_SIZE - 1);
    const u64 *l1 = b->l1;

    if (g->guest_four_level[g->sep_sid]) {
        if (!b->l0)
            return 0;
        u32 l0_idx = (u32)((iova >> 36) & 0x7ffULL);
        if (l0_idx == g->shadow_l0_idx &&
            (low_pg == g->shadow_iova || (g->shadow_out_pa != 0 && low_pg == g->shadow_out_iova)))
            return 0;
        u64 l0e = b->l0[l0_idx];
        if (!(l0e & DART_G_PTE_VALID))
            return 0;
        u64 l1_pa = dart_pte_to_pa(l0e);
        if (l1_pa == b->l1_pa)
            l1 = b->l1;
        else if (b->l1_aux && l1_pa == b->l1_aux_pa)
            l1 = b->l1_aux;
        else
            return 0;
    } else {
        /* Refuse translation of EL2's reserved shadow IOVA slots so guest cannot self-alias. */
        if (low_pg == g->shadow_iova || (g->shadow_out_pa != 0 && low_pg == g->shadow_out_iova))
            return 0;
    }

    u32 l1_idx = (u32)((low >> DART_G_L1_SHIFT) & 0x7ffULL);
    u32 l2_idx = (u32)((low >> DART_G_PG_SHIFT) & 0x7ffULL);

    u64 l1e = l1[l1_idx];
    if (!(l1e & DART_G_PTE_VALID))
        return 0;
    u64 l2_pa = dart_pte_to_pa(l1e);

    const u64 *l2 = NULL;
    for (u32 k = 0; k < b->l2_count; k++) {
        if (b->l2_pa[k] == l2_pa) {
            l2 = b->l2[k];
            break;
        }
    }
    if (!l2)
        return 0;

    u64 pte = l2[l2_idx];
    if (!(pte & DART_G_PTE_VALID))
        return 0;
    u64 page_pa = dart_pte_to_pa(pte);
    if (!g->ops->pa_safe(g->ops_ctx, page_pa, DART_G_PG_SIZE))
        return 0;
    return page_pa | (low & (DART_G_PG_SIZE - 1));
}

static u32 dart_mmio_read32(struct attest_dart_guard *g, u32 off)
{
    /* Return guest's virtual TTBR value for sep_sid so EL2 shadow root PA is never leaked. */
    if (g->is_sep_dart && off == DART_G_TTBR_BASE + 4U * g->sep_sid) {
        if (g->guest_ttbr_valid[g->sep_sid])
            return dart_pa_to_ttbr(g->guest_l1_pa[g->sep_sid]);
        return 0;
    }
    u32 rval = g->ops->hw_read32(g->ops_ctx, off);
    /* Advertise bypass as unsupported on guarded DARTs. */
    if (off == DART_G_PARAMS2)
        rval &= ~DART_G_PARAMS2_BYPASS;
    return rval;
}

bool attest_dart_guard_mmio(struct attest_dart_guard *g, u32 off, u64 *val, bool write, int width)
{
    if (!g || !val || !g->ops)
        return false;

    /* T8110 DART registers are 32-bit aligned; reject sub-32-bit or unaligned writes fail-closed.
     */
    if (write && (width != 2 || (off & 3U) != 0)) {
        g->blocked_bad_ttbr++;
        return true;
    }

    if (!write) {
        if (width == 2 && (off & 3U) == 0) {
            *val = dart_mmio_read32(g, off);
            return true;
        }
        if (width == 3 && (off & 7U) == 0) {
            u64 lo = dart_mmio_read32(g, off);
            u64 hi = dart_mmio_read32(g, off + 4U);
            *val = lo | (hi << 32);
            return true;
        }
        return false;
    }

    dart_t8110_lazy_sync_hw(g);

    u32 wval = (u32)*val;

    /* 1. TCR[0..255]: forbid bypass (DART/DAPF), forbid remap on dart-sep, audit 4-level transitions. */
    if (off >= DART_G_TCR_BASE && off < DART_G_TCR_BASE + 4U * DART_G_MAX_SIDS) {
        u32 sid = (off - DART_G_TCR_BASE) / 4U;
        if (wval & (DART_G_TCR_BYPASS_DART | DART_G_TCR_BYPASS_DAPF)) {
            g->blocked_bypass++;
            if (g->ops->log_bypass)
                g->ops->log_bypass(g->ops_ctx, sid, wval);
            return true;
        }
        if (g->is_sep_dart && (wval & DART_G_TCR_REMAP_EN)) {
            g->blocked_remap++;
            return true;
        }
        bool new_four = (wval & DART_G_TCR_FOUR_LEVEL) != 0;
        if (new_four) {
            if (!g->scratch_l3 || (g->is_sep_dart && sid == g->sep_sid && !g->banks[0].l0)) {
                g->blocked_bad_ttbr++;
                return true;
            }
        }
        if (new_four != g->guest_four_level[sid]) {
            if (g->is_sep_dart && sid == g->sep_sid) {
                g->guest_four_level[sid] = new_four;
                if (attest_dart_guard_sync_shadow(g) != 0) {
                    g->blocked_bad_ttbr++;
                    return true;
                }
                g->ops->hw_write32(g->ops_ctx, off, wval);
                g->ops->hw_write32(g->ops_ctx, DART_G_TLB_CMD,
                                   (DART_G_TLB_CMD_OP_SID << DART_G_TLB_CMD_OP_SHIFT) |
                                       (sid & DART_G_TLB_CMD_STREAM));
                return true;
            } else {
                if (g->guest_ttbr_valid[sid] &&
                    !audit_guest_table_safe(g, sid, g->guest_l1_pa[sid], new_four)) {
                    g->blocked_bad_ttbr++;
                    return true;
                }
                g->guest_four_level[sid] = new_four;
            }
        }
    } else if (off >= DART_G_TTBR_BASE && off < DART_G_TTBR_BASE + 4U * DART_G_MAX_SIDS) {
        /* 2. TTBR[0..255]: shadow-translate sep_sid; validate guest tables on all other streams. */
        u32 sid = (off - DART_G_TTBR_BASE) / 4U;
        bool valid = (wval & DART_G_TTBR_VALID) != 0;
        u64 l1_pa = valid ? dart_ttbr_to_pa(wval) : 0;

        if (valid && !g->ops->pa_safe(g->ops_ctx, l1_pa, DART_G_PG_SIZE)) {
            g->blocked_bad_ttbr++;
            return true;
        }
        if (g->is_sep_dart && sid == g->sep_sid) {
            g->guest_l1_pa[sid] = l1_pa;
            g->guest_ttbr_valid[sid] = valid;
            attest_dart_guard_sync_shadow(g);
            return true;
        } else {
            if (valid && !audit_guest_table_safe(g, sid, l1_pa, g->guest_four_level[sid])) {
                g->blocked_bad_ttbr++;
                return true;
            }
            g->guest_l1_pa[sid] = l1_pa;
            g->guest_ttbr_valid[sid] = valid;
        }
    } else if (off == DART_G_TLB_CMD || off == DART_G_CTC_FLUSH) {
        /* 3. TLB_CMD (0x80) / CTC_FLUSH (0x600): re-sync EL2 shadow tables & re-audit streams. */
        bool single_sid = false;
        u32 target_sid = 0;
        if (off == DART_G_TLB_CMD) {
            u32 op = (wval & DART_G_TLB_CMD_OP_MASK) >> DART_G_TLB_CMD_OP_SHIFT;
            if (op == DART_G_TLB_CMD_OP_SID) {
                single_sid = true;
                target_sid = wval & DART_G_TLB_CMD_STREAM;
            }
        }
        if (g->is_sep_dart && (!single_sid || target_sid == g->sep_sid))
            attest_dart_guard_sync_shadow(g);

        u32 sid_lo = single_sid ? target_sid : 0;
        u32 sid_hi = single_sid ? (target_sid + 1U) : g->num_sids;
        if (sid_hi > g->num_sids)
            sid_hi = g->num_sids;
        for (u32 sid = sid_lo; sid < sid_hi; sid++) {
            if (g->is_sep_dart && sid == g->sep_sid)
                continue;
            if (g->guest_ttbr_valid[sid] &&
                !audit_guest_table_safe(g, sid, g->guest_l1_pa[sid], g->guest_four_level[sid])) {
                g->blocked_bad_ttbr++;
                g->ops->hw_write32(g->ops_ctx, DART_G_TTBR_BASE + 4U * sid, 0);
                g->guest_ttbr_valid[sid] = false;
            }
        }
    } else if (off >= DART_G_PROTECT_START && off < DART_G_PROTECT_END) {
        /* 4. PROTECT / UNPROTECT / PROTECT_LOCK / DIAG_LOCK (0x200..0x210): deny guest writes. */
        g->blocked_bad_ttbr++;
        return true;
    }

    g->ops->hw_write32(g->ops_ctx, off, wval);
    return true;
}
