/* SPDX-License-Identifier: MIT */

#include "hv_shadow_s2.h"
#include "arm_cpu_regs.h"
#include "cpu_regs.h"
#include "hv.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "string.h"
#include "utils.h"

/*
 * 4 KiB Shadow Stage-2 pool: 2048 pages = 8 MiB from Aura's heap, allocated
 * lazily only when nested EL2 is active. If the pool fills up, all shadow
 * roots are cleanly recycled and TLBs invalidated (safe demand-refault).
 */
#define SHADOW_PAGE_SIZE   4096UL
#ifndef SZ_2M
#define SZ_2M              (2UL << 20)
#endif
#define SHADOW_PAGE_SHIFT  12
#define SHADOW_ENTRIES     512UL
#define SHADOW_POOL_PAGES  6144U
#define SHADOW_MAX_ROOTS   16U

#define SHADOW_PTE_VALID   BIT(0)
#define SHADOW_PTE_TABLE   BIT(1)
#define SHADOW_PTE_PAGE    BIT(1)
#define SHADOW_PTE_AF      BIT(10)
#define SHADOW_PTE_OA_MASK GENMASK(47, 12)

/* L0 16 KiB stage-2 walk constants (match hv_vm.c). */
#define L0_PTE_VALID       BIT(0)
#define L0_PTE_TARGET_MASK GENMASK(49, 14)

struct shadow_root {
    bool in_use;
    u16 hw_vmid; /* 1..SHADOW_MAX_ROOTS (VMID 0 reserved for L0 Stage-2) */
    u64 l1_vttbr;
    u64 *l1_table;
    u64 last_used;
};

static DECLARE_SPINLOCK(shadow_lock);
static u8 *shadow_pools[2];
static u32 shadow_active_pool;
static u32 shadow_pool_next;
static u64 *shadow_l1_tables;
static u64 shadow_ia_bits;
static u64 shadow_l1_entries;
static size_t shadow_l1_bytes;
static struct shadow_root shadow_roots[SHADOW_MAX_ROOTS];
static u64 shadow_use_seq;
static u64 shadow_flush_count;
static u64 shadow_hw_vtcr;

static u64 *shadow_alloc_page_locked(void)
{
    u8 *pool = shadow_pools[shadow_active_pool];
    if (!pool || shadow_pool_next >= SHADOW_POOL_PAGES)
        return NULL;
    u64 *p = (u64 *)(pool + (size_t)shadow_pool_next * SHADOW_PAGE_SIZE);
    shadow_pool_next++;
    memset(p, 0, SHADOW_PAGE_SIZE);
    return p;
}

static void shadow_recycle_all_locked(bool keep_bindings)
{
    /*
     * Zero the dedicated L1 root tables first and broadcast TLBI before
     * switching pools so no concurrent core's in-flight hardware PTW ever
     * walks a recycled L2/L3 page. Keep root->l1_vttbr bindings when called
     * from TLBI ALLE1* so running sibling CPUs never alias another VM's slot.
     */
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        u64 *tbl = shadow_l1_tables + (size_t)i * shadow_l1_entries;
        memset(tbl, 0, shadow_l1_bytes);
        shadow_roots[i].l1_table = tbl;
        if (!keep_bindings) {
            shadow_roots[i].in_use = false;
            shadow_roots[i].l1_vttbr = 0;
        }
    }
    sysop("dsb ishst");
    __asm__ volatile("tlbi alle1is" ::: "memory");
    sysop("dsb ish");
    sysop("isb");

    shadow_active_pool ^= 1U;
    shadow_pool_next = 0;
    shadow_flush_count++;
}

void hv_shadow_s2_init(void)
{
    spin_lock(&shadow_lock);
    if (shadow_pools[0]) {
        spin_unlock(&shadow_lock);
        return;
    }

    shadow_pools[0] = memalign(SZ_16K, (size_t)SHADOW_POOL_PAGES * SHADOW_PAGE_SIZE);
    shadow_pools[1] = memalign(SZ_16K, (size_t)SHADOW_POOL_PAGES * SHADOW_PAGE_SIZE);
    if (!shadow_pools[0] || !shadow_pools[1]) {
        printf("HV NV2: failed to allocate shadow Stage-2 pools (%u KiB x2)\n",
               (SHADOW_POOL_PAGES * 4U));
        spin_unlock(&shadow_lock);
        return;
    }

    u64 mmfr0 = mrs(ID_AA64MMFR0_EL1);
    u64 pa_range = FIELD_GET(ID_AA64MMFR0_PARange, mmfr0);
    const u64 pa_bits_tbl[] = {32, 36, 40, 42, 44, 48, 52};
    u64 ia_bits = pa_range < ARRAY_SIZE(pa_bits_tbl) ? pa_bits_tbl[pa_range] : 42;
    /*
     * 4 KiB Stage-2 granule (TG0 = 0), SL0 = 1 (start at Level 1 with
     * concatenated L1 tables): valid per ARM ARM for 37..43-bit IPA
     * (T0SZ = 21..27), matching Apple Silicon PARange = 40/42 bits cleanly
     * with 3 hardware walk levels (L1 -> L2 -> L3).
     */
    if (ia_bits > 43)
        ia_bits = 43;
    if (ia_bits < 40)
        ia_bits = 40;

    shadow_ia_bits = ia_bits;
    shadow_l1_entries = 1ULL << (ia_bits - 30);
    shadow_l1_bytes = (size_t)shadow_l1_entries * sizeof(u64);
    shadow_l1_tables = memalign(shadow_l1_bytes, SHADOW_MAX_ROOTS * shadow_l1_bytes);
    if (!shadow_l1_tables) {
        printf("HV NV2: failed to allocate shadow Stage-2 L1 tables (%zu KiB)\n",
               (SHADOW_MAX_ROOTS * shadow_l1_bytes) / 1024);
        spin_unlock(&shadow_lock);
        return;
    }

    shadow_hw_vtcr = BIT(31) |
                     FIELD_PREP(VTCR_PS, pa_range) |
                     FIELD_PREP(VTCR_TG0, 0) |
                     FIELD_PREP(VTCR_SH0, 3) |
                     FIELD_PREP(VTCR_ORGN0, 1) |
                     FIELD_PREP(VTCR_IRGN0, 1) |
                     FIELD_PREP(VTCR_SL0, 1) |
                     FIELD_PREP(VTCR_T0SZ, 64 - ia_bits);

    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        u64 *tbl = shadow_l1_tables + (size_t)i * shadow_l1_entries;
        memset(tbl, 0, shadow_l1_bytes);
        shadow_roots[i].in_use = false;
        shadow_roots[i].hw_vmid = (u16)(i + 1);
        shadow_roots[i].l1_vttbr = 0;
        shadow_roots[i].l1_table = tbl;
    }
    shadow_active_pool = 0;
    shadow_pool_next = 0;
    shadow_use_seq = 0;
    shadow_flush_count = 0;
    spin_unlock(&shadow_lock);

    printf("HV NV2: 4 KiB Shadow Stage-2 ready (pool=%u pages x2, ia=%lu, l1=%zuKiB, "
           "hw_vtcr=0x%lx, TGRAN4_2=%lu)\n",
           SHADOW_POOL_PAGES, ia_bits, shadow_l1_bytes / 1024, shadow_hw_vtcr,
           (mmfr0 >> 40) & 0xf);
}

static struct shadow_root *shadow_find_or_alloc_locked(u64 l1_vttbr)
{
    if (!shadow_pools[0])
        return NULL;

    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        if (shadow_roots[i].in_use && shadow_roots[i].l1_vttbr == l1_vttbr) {
            shadow_roots[i].last_used = ++shadow_use_seq;
            return &shadow_roots[i];
        }
    }

    int slot = -1;
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        if (!shadow_roots[i].in_use) {
            slot = (int)i;
            break;
        }
    }

    if (slot < 0) {
        /* Evict the least-recently-used shadow root and flush its hardware VMID. */
        slot = 0;
        for (u32 i = 1; i < SHADOW_MAX_ROOTS; i++) {
            if (shadow_roots[i].last_used < shadow_roots[slot].last_used)
                slot = (int)i;
        }
        struct shadow_root *ev = &shadow_roots[slot];
        memset(ev->l1_table, 0, shadow_l1_bytes);
        sysop("dsb ishst");
        u64 saved = mrs(VTTBR_EL2);
        msr(VTTBR_EL2, (((u64)ev->hw_vmid) << 48) | ((u64)ev->l1_table & SHADOW_PTE_OA_MASK));
        sysop("isb");
        __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
        sysop("dsb ish");
        msr(VTTBR_EL2, saved);
        sysop("isb");
    }

    struct shadow_root *r = &shadow_roots[slot];
    u64 *tbl = shadow_l1_tables + (size_t)slot * shadow_l1_entries;
    memset(tbl, 0, shadow_l1_bytes);
    r->in_use = true;
    r->l1_vttbr = l1_vttbr;
    r->l1_table = tbl;
    r->last_used = ++shadow_use_seq;
    return r;
}

static inline u64 shadow_make_hw_vttbr(const struct shadow_root *r)
{
    return (((u64)r->hw_vmid) << 48) | ((u64)r->l1_table & SHADOW_PTE_OA_MASK);
}

void hv_shadow_s2_get(u64 l1_vttbr, u64 l1_vtcr, u64 *hw_vttbr_out, u64 *hw_vtcr_out)
{
    UNUSED(l1_vtcr);
    spin_lock(&shadow_lock);
    struct shadow_root *r = shadow_find_or_alloc_locked(l1_vttbr);
    u64 vttbr = r ? shadow_make_hw_vttbr(r) : 0;
    u64 vtcr = shadow_hw_vtcr;
    spin_unlock(&shadow_lock);

    if (hw_vttbr_out)
        *hw_vttbr_out = vttbr;
    if (hw_vtcr_out)
        *hw_vtcr_out = vtcr;
}

bool hv_shadow_s2_lookup_hw_vttbr(u64 l1_vttbr, u64 *hw_vttbr_out)
{
    spin_lock(&shadow_lock);
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        if (shadow_roots[i].in_use && shadow_roots[i].l1_vttbr == l1_vttbr) {
            if (hw_vttbr_out)
                *hw_vttbr_out = shadow_make_hw_vttbr(&shadow_roots[i]);
            spin_unlock(&shadow_lock);
            return true;
        }
    }
    spin_unlock(&shadow_lock);
    return false;
}

struct l1_s2_leaf {
    u64 l1_ipa;
    u64 block_size;
    u32 s2ap;
    u32 xn;
    u32 memattr;
    u32 sh;
};

/*
 * Software walker for L1's Stage-2 translation tables (4 KiB or 16 KiB granule).
 * Returns true on a valid permitted leaf, false with architectural DFSC/IFSC on fault.
 */
static bool shadow_walk_l1(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa, bool is_write, bool is_exec,
                           bool is_el0, struct l1_s2_leaf *out, u32 *fsc_out)
{
    u32 t0sz = (u32)(l1_vtcr & 0x3f);
    u32 sl0 = (u32)((l1_vtcr >> 6) & 3);
    u32 tg0 = (u32)((l1_vtcr >> 14) & 3);

    u32 page_shift, stride;
    int start_level;

    if (tg0 == 0) {
        /* 4 KiB granule */
        page_shift = 12;
        stride = 9;
        start_level = 2 - (int)sl0; /* SL0=2 -> L0, SL0=1 -> L1, SL0=0 -> L2 */
    } else if (tg0 == 2) {
        /* 16 KiB granule */
        page_shift = 14;
        stride = 11;
        start_level = 3 - (int)sl0; /* SL0=2 -> L1, SL0=1 -> L2, SL0=0 -> L3 */
    } else {
        /* 64 KiB granule */
        page_shift = 16;
        stride = 13;
        start_level = 3 - (int)sl0;
    }

    if (start_level < 0 || start_level > 3 || t0sz < 16 || t0sz > 48) {
        if (fsc_out)
            *fsc_out = 0x04; /* L0 translation fault */
        return false;
    }

    u32 ia_bits = 64 - t0sz;
    if (ia_bits < 64 && (l2_ipa >> ia_bits) != 0) {
        if (fsc_out)
            *fsc_out = (u32)(0x04 + start_level);
        return false;
    }

    u32 sub_bits = page_shift + (u32)(3 - start_level) * stride;
    if (ia_bits <= sub_bits) {
        if (fsc_out)
            *fsc_out = (u32)(0x04 + start_level);
        return false;
    }
    u32 top_bits = ia_bits - sub_bits;
    u32 concat_shift = top_bits > stride ? (top_bits - stride) : 0;
    if (concat_shift > 4) {
        if (fsc_out)
            *fsc_out = (u32)(0x04 + start_level);
        return false;
    }

    u64 table_pa = l1_vttbr & GENMASK(47, page_shift);
    table_pa &= ~((1ULL << (page_shift + concat_shift)) - 1ULL);

    for (int level = start_level; level <= 3; level++) {
        u32 shift = page_shift + (u32)(3 - level) * stride;
        u64 idx = (level == start_level) ? ((l2_ipa >> shift) & MASK(top_bits))
                                         : ((l2_ipa >> shift) & MASK(stride));
        u64 ent_ipa = table_pa + idx * sizeof(u64);

        if (!hv_pt_is_ram(ent_ipa)) {
            if (fsc_out)
                *fsc_out = (u32)(0x04 + level);
            return false;
        }

        u64 desc = *(const volatile u64 *)ent_ipa;
        if (!(desc & 1ULL)) {
            if (fsc_out)
                *fsc_out = (u32)(0x04 + level); /* Translation fault */
            return false;
        }

        bool is_table = (level < 3) && ((desc & 2ULL) != 0);
        if (is_table) {
            table_pa = desc & GENMASK(47, page_shift);
            continue;
        }

        if (level == 3 && !(desc & 2ULL)) {
            if (fsc_out)
                *fsc_out = 0x07; /* L3 translation fault (invalid type=0 at L3) */
            return false;
        }

        /* Leaf block or page descriptor */
        if (!(desc & BIT(10))) {
            if (fsc_out)
                *fsc_out = (u32)(0x08 + level); /* Access flag fault */
            return false;
        }

        u32 s2ap = (u32)((desc >> 6) & 3);
        u32 xn = (u32)((desc >> 53) & 3);

        if (is_exec) {
            /*
             * Without FEAT_XNX, bit 54 (xn bit 1) is XN and bit 53 is RES0.
             * With FEAT_XNX: 0=exec all, 1=EL0 only, 2=no exec, 3=EL1 only.
             */
            bool denied = (xn == 2) || (is_el0 && xn == 3) || (!is_el0 && xn == 1);
            if (denied) {
                if (fsc_out)
                    *fsc_out = (u32)(0x0c + level); /* Permission fault */
                return false;
            }
        } else {
            if (is_write && !(s2ap & 2)) {
                if (fsc_out)
                    *fsc_out = (u32)(0x0c + level);
                return false;
            }
            if (!is_write && !(s2ap & 1)) {
                if (fsc_out)
                    *fsc_out = (u32)(0x0c + level);
                return false;
            }
        }

        u64 block_size = 1ULL << shift;
        out->l1_ipa = (desc & GENMASK(47, shift)) | (l2_ipa & (block_size - 1ULL));
        out->block_size = block_size;
        out->s2ap = s2ap;
        out->xn = xn;
        out->memattr = (u32)((desc >> 2) & 0xf);
        out->sh = (u32)((desc >> 8) & 3);
        return true;
    }

    if (fsc_out)
        *fsc_out = 0x07;
    return false;
}

static bool shadow_map_leaf_locked(struct shadow_root *r, u64 l2_ipa, u64 pa, u64 size, u64 attrs,
                                   bool *was_valid)
{
    *was_valid = false;
    if ((l2_ipa >> shadow_ia_bits) != 0)
        return false;

    u64 *l1 = r->l1_table;
    u64 i1 = (l2_ipa >> 30) & (shadow_l1_entries - 1);
    u64 i2 = (l2_ipa >> 21) & 0x1ff;
    u64 i3 = (l2_ipa >> 12) & 0x1ff;

    if (!(l1[i1] & SHADOW_PTE_VALID)) {
        u64 *l2 = shadow_alloc_page_locked();
        if (!l2)
            return false;
        l1[i1] = ((u64)l2 & SHADOW_PTE_OA_MASK) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID;
    }
    u64 *l2 = (u64 *)(l1[i1] & SHADOW_PTE_OA_MASK);

    if (size == SZ_2M) {
        if (!(l2[i2] & SHADOW_PTE_VALID)) {
            u64 pte = (pa & ~MASK(21)) | attrs | SHADOW_PTE_VALID;
            l2[i2] = pte;
            sysop("dsb ishst");
            return true;
        }
        if ((l2[i2] & SHADOW_PTE_TABLE) == 0) {
            *was_valid = true;
            u64 pte = (pa & ~MASK(21)) | attrs | SHADOW_PTE_VALID;
            l2[i2] = pte;
            sysop("dsb ishst");
            return true;
        }
    }

    if (!(l2[i2] & SHADOW_PTE_VALID)) {
        u64 *l3 = shadow_alloc_page_locked();
        if (!l3)
            return false;
        l2[i2] = ((u64)l3 & SHADOW_PTE_OA_MASK) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID;
    } else if ((l2[i2] & SHADOW_PTE_TABLE) == 0) {
        *was_valid = true;
        u64 old = l2[i2];
        u64 *l3 = shadow_alloc_page_locked();
        if (!l3)
            return false;
        u64 base_pa = old & ~MASK(21);
        u64 old_attrs = old & ~(GENMASK(47, 12) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID);
        for (u64 k = 0; k < SHADOW_ENTRIES; k++)
            l3[k] = (base_pa + (k << 12)) | old_attrs | SHADOW_PTE_PAGE | SHADOW_PTE_VALID;
        sysop("dsb ishst");
        l2[i2] = ((u64)l3 & SHADOW_PTE_OA_MASK) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID;
        sysop("dsb ishst");
    }

    u64 *l3 = (u64 *)(l2[i2] & SHADOW_PTE_OA_MASK);
    if (l3[i3] & SHADOW_PTE_VALID)
        *was_valid = true;
    l3[i3] = (pa & SHADOW_PTE_OA_MASK) | attrs | SHADOW_PTE_PAGE | SHADOW_PTE_VALID;
    sysop("dsb ishst");
    return true;
}

enum hv_s2_fault_res hv_shadow_s2_handle_fault(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa,
                                               bool is_write, bool is_exec, bool is_el0,
                                               u64 *l1_ipa_out, u32 *l1_fsc_out)
{
    struct l1_s2_leaf leaf;
    u32 fsc = 0;

    if (!shadow_walk_l1(l1_vttbr, l1_vtcr, l2_ipa, is_write, is_exec, is_el0, &leaf, &fsc)) {
        if (l1_fsc_out)
            *l1_fsc_out = fsc;
        return HV_S2_INJECT_L1;
    }

    if (l1_ipa_out)
        *l1_ipa_out = leaf.l1_ipa;

    u64 l0_pte = hv_pt_walk(leaf.l1_ipa);
    if (!l0_pte)
        return HV_S2_UNMAPPED_L0;

    if (!(l0_pte & L0_PTE_VALID))
        return HV_S2_EMULATE_L0;

    /* Hardware-mapped in L0 Stage-2: compose permissions and install into Shadow S2. */
    u64 l0_pa = (l0_pte & L0_PTE_TARGET_MASK) | (leaf.l1_ipa & 0x3fffULL);
    bool l0_wr = hv_pt_is_hw_writable(leaf.l1_ipa);
    u32 s2ap = leaf.s2ap;
    if (!l0_wr)
        s2ap &= ~2U;

    u64 map_size = SHADOW_PAGE_SIZE;
    bool l0_blk_wr = false;
    if (leaf.block_size >= SZ_2M &&
        ((l2_ipa & (SZ_2M - 1)) == (leaf.l1_ipa & (SZ_2M - 1))) &&
        ((l0_pa & (SZ_2M - 1)) == (leaf.l1_ipa & (SZ_2M - 1))) &&
        hv_pt_l2_is_hw_block(leaf.l1_ipa, &l0_blk_wr)) {
        if (!l0_blk_wr)
            s2ap &= ~2U;
        map_size = SZ_2M;
    }

    u32 l0_memattr = hv_pt_hw_memattr(leaf.l1_ipa);
    u32 memattr = leaf.memattr;
    /* Compose L0 and L1 Stage-2 MemAttr: Device beats Normal-NC beats Normal-WB. */
    if ((l0_memattr & 0xcU) == 0) {
        if ((memattr & 0xcU) != 0 || l0_memattr < memattr)
            memattr = l0_memattr;
    } else if (l0_memattr == 0x5U && (memattr & 0xcU) != 0) {
        memattr = l0_memattr;
    }

    u64 attrs = SHADOW_PTE_AF |
                (((u64)memattr) << 2) |
                (((u64)s2ap) << 6) |
                (((u64)leaf.sh) << 8) |
                (((u64)leaf.xn) << 53);

    bool was_valid = false;
    spin_lock(&shadow_lock);
    struct shadow_root *r = shadow_find_or_alloc_locked(l1_vttbr);
    if (!r || !shadow_map_leaf_locked(r, l2_ipa, l0_pa, map_size, attrs, &was_valid)) {
        shadow_recycle_all_locked(true);
        r = shadow_find_or_alloc_locked(l1_vttbr);
        if (r)
            shadow_map_leaf_locked(r, l2_ipa, l0_pa, map_size, attrs, &was_valid);
    }
    u64 hw_vttbr = r ? shadow_make_hw_vttbr(r) : 0;
    spin_unlock(&shadow_lock);

    if (hw_vttbr && mrs(VTTBR_EL2) != hw_vttbr) {
        msr(VTTBR_EL2, hw_vttbr);
        sysop("isb");
    }

    /* Flush any stale TLB entry only when upgrading an already-valid PTE. */
    if (hw_vttbr && was_valid) {
        __asm__ volatile("tlbi ipas2e1is, %0" ::"r"(l2_ipa >> 12) : "memory");
        sysop("dsb ish");
        __asm__ volatile("tlbi vmalle1is" ::: "memory");
        sysop("dsb ish");
    }

    return HV_S2_MAPPED;
}

void hv_shadow_s2_inv_ipa(u64 l1_vttbr, u64 l2_ipa)
{
    u64 hw_vttbr = 0;

    spin_lock(&shadow_lock);
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        struct shadow_root *r = &shadow_roots[i];
        if (!r->in_use)
            continue;
        /* Match by exact VTTBR or same L1 VMID. */
        if (r->l1_vttbr != l1_vttbr && ((r->l1_vttbr >> 48) != (l1_vttbr >> 48)))
            continue;
        hw_vttbr = shadow_make_hw_vttbr(r);
        if ((l2_ipa >> shadow_ia_bits) != 0)
            continue;
        u64 *l1 = r->l1_table;
        u64 i1 = (l2_ipa >> 30) & (shadow_l1_entries - 1);
        if (!(l1[i1] & SHADOW_PTE_VALID))
            continue;
        u64 *l2 = (u64 *)(l1[i1] & SHADOW_PTE_OA_MASK);
        u64 i2 = (l2_ipa >> 21) & 0x1ff;
        if (!(l2[i2] & SHADOW_PTE_VALID))
            continue;
        if ((l2[i2] & SHADOW_PTE_TABLE) == 0) {
            /* Drop the 2 MiB block so any live pages demand-refault cleanly. */
            l2[i2] = 0;
        } else {
            u64 *l3 = (u64 *)(l2[i2] & SHADOW_PTE_OA_MASK);
            l3[(l2_ipa >> 12) & 0x1ff] = 0;
        }
    }
    sysop("dsb ishst");
    spin_unlock(&shadow_lock);

    if (hw_vttbr) {
        u64 saved = mrs(VTTBR_EL2);
        msr(VTTBR_EL2, hw_vttbr);
        sysop("isb");
        __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
        sysop("dsb ish");
        msr(VTTBR_EL2, saved);
        sysop("isb");
    }
}

void hv_shadow_s2_inv_vm(u64 l1_vttbr)
{
    u64 hw_vttbrs[SHADOW_MAX_ROOTS];
    u32 n_inv = 0;

    spin_lock(&shadow_lock);
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        struct shadow_root *r = &shadow_roots[i];
        if (!r->in_use)
            continue;
        if (r->l1_vttbr != l1_vttbr && ((r->l1_vttbr >> 48) != (l1_vttbr >> 48)))
            continue;
        hw_vttbrs[n_inv++] = shadow_make_hw_vttbr(r);
        /* Zero the root table so all sub-mappings demand-refault cleanly. */
        memset(r->l1_table, 0, shadow_l1_bytes);
    }
    sysop("dsb ishst");
    spin_unlock(&shadow_lock);

    if (n_inv) {
        u64 saved = mrs(VTTBR_EL2);
        for (u32 i = 0; i < n_inv; i++) {
            msr(VTTBR_EL2, hw_vttbrs[i]);
            sysop("isb");
            __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
        }
        sysop("dsb ish");
        msr(VTTBR_EL2, saved);
        sysop("isb");
    }
}

void hv_shadow_s2_inv_all(void)
{
    spin_lock(&shadow_lock);
    shadow_recycle_all_locked(true);
    spin_unlock(&shadow_lock);
}

bool hv_shadow_s2_translate_ipa_ex(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa, bool is_write,
                                   bool is_exec, bool is_el0, u64 *pa_out)
{
    struct l1_s2_leaf leaf;
    if (!shadow_walk_l1(l1_vttbr, l1_vtcr, l2_ipa, is_write, is_exec, is_el0, &leaf, NULL))
        return false;
    u64 l0_pte = hv_pt_walk(leaf.l1_ipa);
    if (!(l0_pte & L0_PTE_VALID))
        return false;
    if (is_write && !hv_pt_is_hw_writable(leaf.l1_ipa))
        return false;
    if (pa_out)
        *pa_out = (l0_pte & L0_PTE_TARGET_MASK) | (leaf.l1_ipa & 0x3fffULL);
    return true;
}

bool hv_shadow_s2_translate_ipa(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa, bool is_write, u64 *pa_out)
{
    return hv_shadow_s2_translate_ipa_ex(l1_vttbr, l1_vtcr, l2_ipa, is_write, false, false, pa_out);
}

u64 hv_shadow_s2_walk_for_at(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa, bool is_write)
{
    struct l1_s2_leaf leaf;
    u32 fsc = 0;
    if (!shadow_walk_l1(l1_vttbr, l1_vtcr, l2_ipa, is_write, false, false, &leaf, &fsc)) {
        /* Fault PAR_EL1: F=1, FST[6:1]=fsc, S[9]=1 (stage 2 fault) */
        return 1ULL | (((u64)(fsc & 0x3f)) << 1) | BIT(9);
    }
    /* Success PAR_EL1: F=0, SH[8:7], PA[47:12], ATTR[63:56] */
    u64 attr = 0xffULL; /* Normal WB */
    if ((leaf.memattr & 0xc) == 0)
        attr = ((u64)(leaf.memattr & 3)) << 2; /* Device */
    return (attr << 56) | (((u64)leaf.sh) << 7) | (leaf.l1_ipa & GENMASK(47, 12));
}

void hv_shadow_s2_stats(u64 *used_pages, u64 *total_pages, u64 *flushes, u64 *active_roots)
{
    spin_lock(&shadow_lock);
    if (used_pages)
        *used_pages = shadow_pool_next;
    if (total_pages)
        *total_pages = SHADOW_POOL_PAGES;
    if (flushes)
        *flushes = shadow_flush_count;
    if (active_roots) {
        u64 n = 0;
        for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++)
            if (shadow_roots[i].in_use)
                n++;
        *active_roots = n;
    }
    spin_unlock(&shadow_lock);
}
