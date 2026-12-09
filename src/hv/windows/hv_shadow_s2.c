/* SPDX-License-Identifier: MIT */

#include "hv_shadow_s2.h"
#include "hv_sw_vel2.h"
#include "arm_cpu_regs.h"
#include "cpu_regs.h"
#include "hv.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "string.h"
#include "utils.h"

/*
 * 4 KiB Shadow Stage-2 pool: allocated lazily on first L2 VM entry so
 * bare-metal / disarmed NV2 boots pay zero heap cost. Per-root page lists
 * reclaim L2/L3 tables in O(1) on TLBI VMALLS12E1* and LRU eviction (after
 * hardware TLB invalidation completes), preventing pool exhaustion and global
 * TLBI ALLE1IS storms.
 */
#define SHADOW_PAGE_SIZE   4096UL
#ifndef SZ_2M
#define SZ_2M              (2UL << 20)
#endif
#define SHADOW_PAGE_SHIFT  12
#define SHADOW_ENTRIES     512UL
#define SHADOW_POOL_PAGES  6144U
#define SHADOW_MAX_ROOTS   16U
#define SHADOW_PAGE_NONE   0xffffU
#define SHADOW_BATCH_MAX   32U
#define SHADOW_IPA_TLBI_MAX 64U

#define SHADOW_PTE_VALID   BIT(0)
#define SHADOW_PTE_TABLE   BIT(1)
#define SHADOW_PTE_PAGE    BIT(1)
#define SHADOW_PTE_AF      BIT(10)
#define SHADOW_PTE_OA_MASK GENMASK(47, 12)

/*
 * WINDOWS_NV2_FAST_TLBI (Makefile, off by default): L1 TLBIs by IPA or IPA range clear exactly
 * the shadow entries built from an L1 leaf that holds/overlaps the address(es), at any range
 * size, instead of one 4K page (too little for a block leaf) or the whole root (range > 4 MiB).
 * A fault that walked L1 while an invalidation ran does not install what it walked.
 * tests/windows_shadow_s2/run.sh checks both builds against a reference model.
 *
 * FAST_TLBI invariant: every valid shadow leaf records in software bits [58:55] (ignored by
 * the hardware walker) the size of the L1 stage-2 leaf it was built from;
 * shadow_page_maxleaf[] is an upper bound of those sizes in each L3 table and
 * root->max_leaf_log2 in the whole root. Both only grow until the table/root is dropped. A TLBI
 * by IPA removes the whole L1 leaf that holds the IPA, so every shadow entry whose recorded
 * leaf holds it must go: they all lie within max_leaf of the IPA.
 */
#define SHADOW_PTE_SW_SHIFT 55
#define SHADOW_PTE_SW_MASK  GENMASK(58, 55)
#define SHADOW_LEAF_MIN_LOG2 12U

struct shadow_root {
    bool in_use;
    u16 hw_vmid; /* 1..SHADOW_MAX_ROOTS (VMID 0 reserved for L0 Stage-2) */
    u64 l1_vttbr;
    u64 *l1_table;
    u64 last_used;
    u16 page_head;
    u16 page_tail;
    u32 page_count;
    /* FAST_TLBI bookkeeping (reset whenever the root's tables are dropped). */
    u8 max_leaf_log2;
};

struct shadow_cpu_cache {
    u64 gen;
    u64 l1_vttbr;
    u64 hw_vttbr;
    u64 hw_vtcr;
} __attribute__((aligned(64)));

static DECLARE_SPINLOCK(shadow_lock);
static u8 *shadow_pools[2];
static u32 shadow_active_pool;
static u32 shadow_pool_next;
static u16 shadow_page_next[SHADOW_POOL_PAGES];
static u16 shadow_free_head = SHADOW_PAGE_NONE;
static u32 shadow_pages_used;
static u64 shadow_pool_epoch;
static u64 shadow_root_gen;
static u64 *shadow_l1_tables;
static u64 shadow_ia_bits;
static u64 shadow_l1_entries;
static size_t shadow_l1_bytes;
static size_t shadow_l1_stride;
static struct shadow_root shadow_roots[SHADOW_MAX_ROOTS];
static struct shadow_cpu_cache shadow_cpu_caches[MAX_CPUS];
static u64 shadow_use_seq;
static u64 shadow_flush_count;
static u64 shadow_hw_vtcr;

static inline void shadow_root_reset_meta(struct shadow_root *r)
{
    r->max_leaf_log2 = SHADOW_LEAF_MIN_LOG2;
}

#ifdef WINDOWS_NV2_FAST_TLBI
/* Bumped (under shadow_lock) by every invalidation; a fault that sees it move does not install. */
static u64 shadow_inv_seq;
/* Upper bound of the recorded L1 leaf size (log2) in each pool page used as an L3 table. */
static u8 shadow_page_maxleaf[SHADOW_POOL_PAGES];
/* Code in PTE bits [58:55] -> log2 of the L1 leaf size (4K, 16K, 64K, 2M, 32M, 512M, 1G, ...). */
static const u8 shadow_leaf_log2_tbl[16] = {12, 14, 16, 21, 25, 29, 30, 36,
                                            39, 42, 48, 48, 48, 48, 48, 48};

static inline u64 shadow_sw_leaf(u64 leaf_size)
{
    u32 lg = (u32)__builtin_ctzll(leaf_size);
    for (u32 c = 0; c < 10; c++)
        if (shadow_leaf_log2_tbl[c] >= lg) /* never smaller than the real leaf */
            return (u64)c << SHADOW_PTE_SW_SHIFT;
    return 15ULL << SHADOW_PTE_SW_SHIFT;
}

static inline u32 shadow_pte_leaf_log2(u64 pte)
{
    return shadow_leaf_log2_tbl[(pte & SHADOW_PTE_SW_MASK) >> SHADOW_PTE_SW_SHIFT];
}

/* Pool page index of a live shadow table (all live tables are in the active pool). */
static inline u32 shadow_page_idx(const void *p);
#endif

static inline u64 shadow_make_hw_vttbr(const struct shadow_root *r)
{
    return (((u64)r->hw_vmid) << 48) | ((u64)r->l1_table & SHADOW_PTE_OA_MASK);
}

static u64 *shadow_alloc_page_locked(struct shadow_root *r)
{
    u8 *pool = shadow_pools[shadow_active_pool];
    if (!pool)
        return NULL;

    u16 idx;
    if (shadow_free_head != SHADOW_PAGE_NONE) {
        idx = shadow_free_head;
        shadow_free_head = shadow_page_next[idx];
    } else if (shadow_pool_next < SHADOW_POOL_PAGES) {
        idx = (u16)shadow_pool_next++;
    } else {
        return NULL;
    }

    shadow_page_next[idx] = r->page_head;
    r->page_head = idx;
    if (r->page_tail == SHADOW_PAGE_NONE)
        r->page_tail = idx;
    r->page_count++;
    shadow_pages_used++;

    u64 *p = (u64 *)(pool + (size_t)idx * SHADOW_PAGE_SIZE);
    memset(p, 0, SHADOW_PAGE_SIZE);
#ifdef WINDOWS_NV2_FAST_TLBI
    shadow_page_maxleaf[idx] = SHADOW_LEAF_MIN_LOG2;
#endif
    return p;
}

#ifdef WINDOWS_NV2_FAST_TLBI
static inline u32 shadow_page_idx(const void *p)
{
    return (u32)(((const u8 *)p - shadow_pools[shadow_active_pool]) / SHADOW_PAGE_SIZE);
}

/* Upper bound of the L1 leaf size (log2) behind any entry of this L3 table. */
static inline u32 shadow_table_maxleaf(const void *l3)
{
    u32 idx = shadow_page_idx(l3);
    return idx < SHADOW_POOL_PAGES ? shadow_page_maxleaf[idx] : 64U;
}

static inline void shadow_note_leaf_locked(struct shadow_root *r, u64 *l3, u32 lg)
{
    if (lg > r->max_leaf_log2)
        r->max_leaf_log2 = (u8)lg;
    if (l3) {
        u32 idx = shadow_page_idx(l3);
        if (idx < SHADOW_POOL_PAGES && lg > shadow_page_maxleaf[idx])
            shadow_page_maxleaf[idx] = (u8)lg;
    }
}
#endif

static void shadow_detach_root_pages_locked(struct shadow_root *r, u16 *head_io, u16 *tail_io,
                                            u32 *cnt_io)
{
    if (r->page_head == SHADOW_PAGE_NONE)
        return;

    if (*head_io == SHADOW_PAGE_NONE) {
        *head_io = r->page_head;
        *tail_io = r->page_tail;
    } else {
        shadow_page_next[*tail_io] = r->page_head;
        *tail_io = r->page_tail;
    }
    *cnt_io += r->page_count;

    r->page_head = SHADOW_PAGE_NONE;
    r->page_tail = SHADOW_PAGE_NONE;
    r->page_count = 0;
}

static void shadow_reclaim_pages_locked(u16 head, u16 tail, u32 cnt, u64 saved_epoch)
{
    if (head == SHADOW_PAGE_NONE || shadow_pool_epoch != saved_epoch)
        return;

    shadow_page_next[tail] = shadow_free_head;
    shadow_free_head = head;
    shadow_pages_used = (shadow_pages_used >= cnt) ? (shadow_pages_used - cnt) : 0;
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
        u64 *tbl = (u64 *)((u8 *)shadow_l1_tables + (size_t)i * shadow_l1_stride);
        memset(tbl, 0, shadow_l1_bytes);
        shadow_roots[i].l1_table = tbl;
        shadow_roots[i].page_head = SHADOW_PAGE_NONE;
        shadow_roots[i].page_tail = SHADOW_PAGE_NONE;
        shadow_roots[i].page_count = 0;
        shadow_root_reset_meta(&shadow_roots[i]);
        if (!keep_bindings) {
            shadow_roots[i].in_use = false;
            shadow_roots[i].l1_vttbr = 0;
        }
    }
#ifdef WINDOWS_NV2_FAST_TLBI
    shadow_inv_seq++;
#endif
    sysop("dsb ishst");
    __asm__ volatile("tlbi alle1is" ::: "memory");
    sysop("dsb ish");
    sysop("isb");

    shadow_active_pool ^= 1U;
    shadow_pool_next = 0;
    shadow_free_head = SHADOW_PAGE_NONE;
    shadow_pages_used = 0;
    shadow_pool_epoch++;
    shadow_flush_count++;
    if (!keep_bindings)
        __atomic_store_n(&shadow_root_gen, shadow_root_gen + 1, __ATOMIC_RELEASE);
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
     * concatenated L1 tables): valid per ARM ARM for 36..43-bit IPA
     * (T0SZ = 21..28), matching Apple Silicon PARange = 36/40/42 bits cleanly
     * with 3 hardware walk levels (L1 -> L2 -> L3).
     */
    if (ia_bits > 43)
        ia_bits = 43;
    if (ia_bits < 36)
        ia_bits = 36;

    shadow_ia_bits = ia_bits;
    shadow_l1_entries = 1ULL << (ia_bits - 30);
    shadow_l1_bytes = (size_t)shadow_l1_entries * sizeof(u64);
    shadow_l1_stride = shadow_l1_bytes < SHADOW_PAGE_SIZE ? SHADOW_PAGE_SIZE : shadow_l1_bytes;
    shadow_l1_tables = memalign(shadow_l1_stride, SHADOW_MAX_ROOTS * shadow_l1_stride);
    if (!shadow_l1_tables) {
        printf("HV NV2: failed to allocate shadow Stage-2 L1 tables (%zu KiB)\n",
               (SHADOW_MAX_ROOTS * shadow_l1_stride) / 1024);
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
        u64 *tbl = (u64 *)((u8 *)shadow_l1_tables + (size_t)i * shadow_l1_stride);
        memset(tbl, 0, shadow_l1_stride);
        shadow_roots[i].in_use = false;
        shadow_roots[i].hw_vmid = (u16)(i + 1);
        shadow_roots[i].l1_vttbr = 0;
        shadow_roots[i].l1_table = tbl;
        shadow_roots[i].page_head = SHADOW_PAGE_NONE;
        shadow_roots[i].page_tail = SHADOW_PAGE_NONE;
        shadow_roots[i].page_count = 0;
        shadow_root_reset_meta(&shadow_roots[i]);
    }
    memset(shadow_cpu_caches, 0, sizeof(shadow_cpu_caches));
    shadow_active_pool = 0;
    shadow_pool_next = 0;
    shadow_free_head = SHADOW_PAGE_NONE;
    shadow_pages_used = 0;
    shadow_pool_epoch = 1;
    shadow_use_seq = 0;
    shadow_flush_count = 0;
    __atomic_store_n(&shadow_root_gen, 1, __ATOMIC_RELEASE);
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
        /* Evict the least-recently-used shadow root, flush its HW VMID, and reclaim pages. */
        slot = 0;
        for (u32 i = 1; i < SHADOW_MAX_ROOTS; i++) {
            if (shadow_roots[i].last_used < shadow_roots[slot].last_used)
                slot = (int)i;
        }
        struct shadow_root *ev = &shadow_roots[slot];
        u16 ev_head = SHADOW_PAGE_NONE, ev_tail = SHADOW_PAGE_NONE;
        u32 ev_cnt = 0;
        u64 ev_epoch = shadow_pool_epoch;
        memset(ev->l1_table, 0, shadow_l1_bytes);
        shadow_detach_root_pages_locked(ev, &ev_head, &ev_tail, &ev_cnt);
        sysop("dsb ishst");
        u64 saved = mrs(VTTBR_EL2);
        msr(VTTBR_EL2, shadow_make_hw_vttbr(ev));
        sysop("isb");
        __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
        sysop("dsb ish");
        msr(VTTBR_EL2, saved);
        sysop("isb");
        shadow_reclaim_pages_locked(ev_head, ev_tail, ev_cnt, ev_epoch);
        __atomic_store_n(&shadow_root_gen, shadow_root_gen + 1, __ATOMIC_RELEASE);
    }

    struct shadow_root *r = &shadow_roots[slot];
    u64 *tbl = (u64 *)((u8 *)shadow_l1_tables + (size_t)slot * shadow_l1_stride);
    memset(tbl, 0, shadow_l1_bytes);
    r->in_use = true;
    r->l1_vttbr = l1_vttbr;
    r->l1_table = tbl;
    r->page_head = SHADOW_PAGE_NONE;
    r->page_tail = SHADOW_PAGE_NONE;
    r->page_count = 0;
    shadow_root_reset_meta(r);
    r->last_used = ++shadow_use_seq;
    return r;
}

void hv_shadow_s2_get(u64 l1_vttbr, u64 l1_vtcr, u64 *hw_vttbr_out, u64 *hw_vtcr_out)
{
    UNUSED(l1_vtcr);
    u32 cpu = smp_id();
    u64 gen = __atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE);

    if (__builtin_expect(gen == 0, 0)) {
        hv_shadow_s2_init();
        gen = __atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE);
    } else if (__builtin_expect(cpu < MAX_CPUS, 1)) {
        struct shadow_cpu_cache *cc = &shadow_cpu_caches[cpu];
        if (__builtin_expect(cc->gen == gen && cc->l1_vttbr == l1_vttbr, 1)) {
            if (hw_vttbr_out)
                *hw_vttbr_out = cc->hw_vttbr;
            if (hw_vtcr_out)
                *hw_vtcr_out = cc->hw_vtcr;
            return;
        }
    }

    spin_lock(&shadow_lock);
    struct shadow_root *r = shadow_find_or_alloc_locked(l1_vttbr);
    u64 vttbr = r ? shadow_make_hw_vttbr(r) : 0;
    u64 vtcr = shadow_hw_vtcr;
    u64 cur_gen = __atomic_load_n(&shadow_root_gen, __ATOMIC_RELAXED);
    spin_unlock(&shadow_lock);

    if (r && cpu < MAX_CPUS) {
        struct shadow_cpu_cache *cc = &shadow_cpu_caches[cpu];
        cc->l1_vttbr = l1_vttbr;
        cc->hw_vttbr = vttbr;
        cc->hw_vtcr = vtcr;
        cc->gen = cur_gen;
    }

    if (hw_vttbr_out)
        *hw_vttbr_out = vttbr;
    if (hw_vtcr_out)
        *hw_vtcr_out = vtcr;
}

bool hv_shadow_s2_lookup_hw_vttbr(u64 l1_vttbr, u64 *hw_vttbr_out)
{
    u64 gen = __atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE);
    if (__builtin_expect(gen == 0, 0))
        return false;

    u32 cpu = smp_id();
    if (__builtin_expect(cpu < MAX_CPUS, 1)) {
        struct shadow_cpu_cache *cc = &shadow_cpu_caches[cpu];
        if (__builtin_expect(cc->gen == gen && cc->l1_vttbr == l1_vttbr, 1)) {
            if (hw_vttbr_out)
                *hw_vttbr_out = cc->hw_vttbr;
            return true;
        }
    }

    spin_lock(&shadow_lock);
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        if (shadow_roots[i].in_use && shadow_roots[i].l1_vttbr == l1_vttbr) {
            u64 vttbr = shadow_make_hw_vttbr(&shadow_roots[i]);
            u64 vtcr = shadow_hw_vtcr;
            u64 cur_gen = __atomic_load_n(&shadow_root_gen, __ATOMIC_RELAXED);
            spin_unlock(&shadow_lock);
            if (cpu < MAX_CPUS) {
                struct shadow_cpu_cache *cc = &shadow_cpu_caches[cpu];
                cc->l1_vttbr = l1_vttbr;
                cc->hw_vttbr = vttbr;
                cc->hw_vtcr = vtcr;
                cc->gen = cur_gen;
            }
            if (hw_vttbr_out)
                *hw_vttbr_out = vttbr;
            return true;
        }
    }
    spin_unlock(&shadow_lock);
    return false;
}

struct l1_s2_leaf {
    u64 l1_ipa;
    u64 block_size;
    u64 l1_l3_table_pa; /* Non-zero only for 4 KiB granule L3 leaves (enables batching) */
    u64 l1_raw_desc;
    u32 l1_l3_idx;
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
        out->l1_l3_table_pa = (tg0 == 0 && level == 3) ? table_pa : 0;
        out->l1_raw_desc = desc;
        out->l1_l3_idx = (u32)idx;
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
                                   bool *was_valid, u64 **l3_out)
{
    *was_valid = false;
    if (l3_out)
        *l3_out = NULL;
    if ((l2_ipa >> shadow_ia_bits) != 0)
        return false;

    u64 *l1 = r->l1_table;
    u64 i1 = (l2_ipa >> 30) & (shadow_l1_entries - 1);
    u64 i2 = (l2_ipa >> 21) & 0x1ff;
    u64 i3 = (l2_ipa >> 12) & 0x1ff;

    if (!(l1[i1] & SHADOW_PTE_VALID)) {
        u64 *l2 = shadow_alloc_page_locked(r);
        if (!l2)
            return false;
        l1[i1] = ((u64)l2 & SHADOW_PTE_OA_MASK) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID;
    }
    u64 *l2 = (u64 *)(l1[i1] & SHADOW_PTE_OA_MASK);

    if (size == SZ_2M) {
        u64 pte = (pa & GENMASK(47, 21)) | attrs | SHADOW_PTE_VALID;
        if (!(l2[i2] & SHADOW_PTE_VALID)) {
            l2[i2] = pte;
            sysop("dsb ishst");
            return true;
        }
        if ((l2[i2] & SHADOW_PTE_TABLE) == 0) {
            if (l2[i2] != pte) {
                *was_valid = true;
                l2[i2] = pte;
                sysop("dsb ishst");
            }
            return true;
        }
    }

    if (!(l2[i2] & SHADOW_PTE_VALID)) {
        u64 *l3 = shadow_alloc_page_locked(r);
        if (!l3)
            return false;
        l2[i2] = ((u64)l3 & SHADOW_PTE_OA_MASK) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID;
    } else if ((l2[i2] & SHADOW_PTE_TABLE) == 0) {
        *was_valid = true;
        u64 old = l2[i2];
        u64 *l3 = shadow_alloc_page_locked(r);
        if (!l3)
            return false;
        u64 base_pa = old & GENMASK(47, 21);
        u64 old_attrs = old & ~(GENMASK(47, 12) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID);
#ifdef WINDOWS_NV2_FAST_TLBI
        shadow_note_leaf_locked(r, l3, shadow_pte_leaf_log2(old));
#endif
        for (u64 k = 0; k < SHADOW_ENTRIES; k++)
            l3[k] = (base_pa + (k << 12)) | old_attrs | SHADOW_PTE_PAGE | SHADOW_PTE_VALID;
        sysop("dsb ishst");
        l2[i2] = ((u64)l3 & SHADOW_PTE_OA_MASK) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID;
        sysop("dsb ishst");
    }

    u64 *l3 = (u64 *)(l2[i2] & SHADOW_PTE_OA_MASK);
    u64 pte = (pa & SHADOW_PTE_OA_MASK) | attrs | SHADOW_PTE_PAGE | SHADOW_PTE_VALID;
    if (l3[i3] & SHADOW_PTE_VALID) {
        if (l3[i3] != pte)
            *was_valid = true;
    }
    l3[i3] = pte;
    sysop("dsb ishst");
    if (l3_out)
        *l3_out = l3;
    return true;
}

enum hv_s2_fault_res hv_shadow_s2_handle_fault(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa,
                                               bool is_write, bool is_exec, bool is_el0,
                                               u64 *l1_ipa_out, u32 *l1_fsc_out)
{
    struct l1_s2_leaf leaf;
    u32 fsc = 0;
#ifdef WINDOWS_NV2_FAST_TLBI
    /* Any invalidation from here to the install below may have removed what we walk now. */
    u64 seq0 = __atomic_load_n(&shadow_inv_seq, __ATOMIC_ACQUIRE);
#endif

    if (!shadow_walk_l1(l1_vttbr, l1_vtcr, l2_ipa, is_write, is_exec, is_el0, &leaf, &fsc)) {
        if (l1_fsc_out)
            *l1_fsc_out = fsc;
        return HV_S2_INJECT_L1;
    }

    if (l1_ipa_out)
        *l1_ipa_out = leaf.l1_ipa;

    struct hv_pt_hw_info l0;
    if (!hv_pt_lookup_hw(leaf.l1_ipa, &l0))
        return l0.is_mapped ? HV_S2_EMULATE_L0 : HV_S2_UNMAPPED_L0;
    hv_sw_vel2_resolve_l0_ram(leaf.l1_ipa, is_write, &l0);

    /*
     * Hardware-mapped in L0 Stage-2: promote to a 2 MiB Shadow Stage-2 block
     * only when L0 itself backs the region with a contiguous >= 2 MiB HW block
     * (32 MiB L2 block in 16 KiB granule) and IPA/PA share 2 MiB alignment.
     * Keep L0 fine-grained 16 KiB L3 regions (e.g. RAM-LOW on M3 Max T6031)
     * at 4 KiB page granularity (with adjacent L3 batching) so we never span
     * sub-2 MiB hardware/firmware boundaries with a synthesized L2 block.
     */
    u64 l0_pa = l0.pa;
    bool l0_wr = l0.writable;
    u32 l0_memattr = l0.memattr;
    u64 map_size = SHADOW_PAGE_SIZE;

    if (leaf.block_size >= SZ_2M && l0.span_size >= SZ_2M &&
        ((l2_ipa & (SZ_2M - 1)) == (leaf.l1_ipa & (SZ_2M - 1))) &&
        ((l0_pa & (SZ_2M - 1)) == (leaf.l1_ipa & (SZ_2M - 1)))) {
        map_size = SZ_2M;
    }

    u32 s2ap = leaf.s2ap;
    if (!l0_wr)
        s2ap &= ~2U;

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
#ifdef WINDOWS_NV2_FAST_TLBI
    attrs |= shadow_sw_leaf(leaf.block_size);
#endif

    if (__builtin_expect(__atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE) == 0, 0))
        hv_shadow_s2_init();

    bool was_valid = false;
    u64 *l3_tbl = NULL;
    spin_lock(&shadow_lock);
#ifdef WINDOWS_NV2_FAST_TLBI
    if (__atomic_load_n(&shadow_inv_seq, __ATOMIC_RELAXED) != seq0) {
        spin_unlock(&shadow_lock);
        return HV_S2_MAPPED; /* nothing installed: L2 retries the access and walks again */
    }
#endif
    struct shadow_root *r = shadow_find_or_alloc_locked(l1_vttbr);
    if (!r || !shadow_map_leaf_locked(r, l2_ipa, l0_pa, map_size, attrs, &was_valid, &l3_tbl)) {
        shadow_recycle_all_locked(true);
        r = shadow_find_or_alloc_locked(l1_vttbr);
        if (r)
            shadow_map_leaf_locked(r, l2_ipa, l0_pa, map_size, attrs, &was_valid, &l3_tbl);
    }

    /*
     * 4 KiB L3 batch pre-faulting: while holding shadow_lock and with both L1's
     * L3 page and Shadow's L3 page hot in cache, populate up to SHADOW_BATCH_MAX-1
     * adjacent valid identical-attr L1 entries that lie within the same L0 HW
     * block/page (zero extra L0 PT walks, only filling empty shadow slots).
     */
    if (map_size == SHADOW_PAGE_SIZE && l3_tbl && leaf.l1_l3_table_pa &&
        (l0_memattr & 0xcU) != 0 && l0.span_size >= SHADOW_PAGE_SIZE) {
        u32 i3 = (u32)((l2_ipa >> 12) & 0x1ffU);
        u32 l1_idx = leaf.l1_l3_idx;
        u32 rem_sh = (u32)(SHADOW_ENTRIES - i3);
        u32 rem_l1 = (u32)(SHADOW_ENTRIES - l1_idx);
        u32 limit = rem_sh < rem_l1 ? rem_sh : rem_l1;
        if (limit > SHADOW_BATCH_MAX)
            limit = SHADOW_BATCH_MAX;

        u64 span_mask = ~(l0.span_size - 1ULL);
        u64 base_span = leaf.l1_ipa & span_mask;
        u64 pa_delta = (l0.pa & SHADOW_PTE_OA_MASK) - (leaf.l1_ipa & SHADOW_PTE_OA_MASK);
        const u64 attr_mask = BIT(10) | GENMASK(9, 2) | GENMASK(54, 53) | 3ULL;
        u64 want_attr = leaf.l1_raw_desc & attr_mask;
        const volatile u64 *l1_l3 = (const volatile u64 *)leaf.l1_l3_table_pa;
        u32 batched = 0;

        for (u32 k = 1; k < limit; k++) {
            if (l3_tbl[i3 + k] & SHADOW_PTE_VALID)
                break;
            u64 d = l1_l3[l1_idx + k];
            if ((d & attr_mask) != want_attr)
                break;
            u64 next_l1_ipa = d & SHADOW_PTE_OA_MASK;
            if ((next_l1_ipa & span_mask) != base_span)
                break;
            u64 next_pa = next_l1_ipa + pa_delta;
            l3_tbl[i3 + k] = (next_pa & SHADOW_PTE_OA_MASK) | attrs | SHADOW_PTE_PAGE |
                             SHADOW_PTE_VALID;
            batched++;
        }
        if (batched)
            sysop("dsb ishst");
    }
#ifdef WINDOWS_NV2_FAST_TLBI
    if (r)
        shadow_note_leaf_locked(r, l3_tbl, shadow_pte_leaf_log2(attrs));
#endif

    u64 hw_vttbr = r ? shadow_make_hw_vttbr(r) : 0;
    spin_unlock(&shadow_lock);

    if (hw_vttbr && mrs(VTTBR_EL2) != hw_vttbr) {
        msr(VTTBR_EL2, hw_vttbr);
        sysop("isb");
    }

    /* Flush any stale TLB entry only when modifying an already-valid PTE. */
    if (hw_vttbr && was_valid) {
        __asm__ volatile("tlbi ipas2e1is, %0" ::"r"(l2_ipa >> 12) : "memory");
        sysop("dsb ish");
        __asm__ volatile("tlbi vmalle1is" ::: "memory");
        sysop("dsb ish");
    }

    return HV_S2_MAPPED;
}

#ifndef WINDOWS_NV2_FAST_TLBI
static void shadow_inv_ipa_range_default(u64 l1_vttbr, u64 base_ipa, u64 pages)
{
    if (!pages || __atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE) == 0)
        return;

    u64 hw_vttbrs[SHADOW_MAX_ROOTS];
    bool root_vmall[SHADOW_MAX_ROOTS];
    u64 cleared_ipas[SHADOW_IPA_TLBI_MAX];
    u32 n_roots = 0;
    u32 n_cleared = 0;
    bool overflow = false;

    spin_lock(&shadow_lock);
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        struct shadow_root *r = &shadow_roots[i];
        if (!r->in_use)
            continue;
        /* Match by exact VTTBR or same L1 VMID. */
        if (r->l1_vttbr != l1_vttbr && ((r->l1_vttbr >> 48) != (l1_vttbr >> 48)))
            continue;

        bool dirty = false;
        bool need_vmall = false;
        u64 *l1 = r->l1_table;

        for (u64 p = 0; p < pages;) {
            u64 ipa = base_ipa + (p << 12);
            if ((ipa >> shadow_ia_bits) != 0)
                break;

            u64 i1 = (ipa >> 30) & (shadow_l1_entries - 1);
            u64 d1 = l1[i1];
            if (!(d1 & SHADOW_PTE_VALID)) {
                u64 next = ((ipa >> 30) + 1ULL) << 30;
                u64 step = (next - ipa) >> 12;
                p += step;
                continue;
            }
            if ((d1 & SHADOW_PTE_TABLE) == 0) {
                /* Drop 1 GiB block so live pages demand-refault cleanly. */
                l1[i1] = 0;
                dirty = true;
                need_vmall = true;
                u64 next = ((ipa >> 30) + 1ULL) << 30;
                p += (next - ipa) >> 12;
                continue;
            }

            u64 *l2 = (u64 *)(d1 & SHADOW_PTE_OA_MASK);
            u64 i2 = (ipa >> 21) & 0x1ff;
            u64 d2 = l2[i2];
            if (!(d2 & SHADOW_PTE_VALID)) {
                u64 next = ((ipa >> 21) + 1ULL) << 21;
                p += (next - ipa) >> 12;
                continue;
            }
            if ((d2 & SHADOW_PTE_TABLE) == 0) {
                /* Drop 2 MiB block and force VMALLS12E1IS so combined S1+S2 TLBs
                 * across the whole 2 MiB span cannot remain stale. */
                l2[i2] = 0;
                dirty = true;
                need_vmall = true;
                u64 next = ((ipa >> 21) + 1ULL) << 21;
                p += (next - ipa) >> 12;
                continue;
            }

            u64 *l3 = (u64 *)(d2 & SHADOW_PTE_OA_MASK);
            u64 i3 = (ipa >> 12) & 0x1ff;
            u64 run = SHADOW_ENTRIES - i3;
            if (run > pages - p)
                run = pages - p;
            for (u64 k = 0; k < run; k++) {
                if (l3[i3 + k] & SHADOW_PTE_VALID) {
                    l3[i3 + k] = 0;
                    dirty = true;
                    if (n_cleared < SHADOW_IPA_TLBI_MAX)
                        cleared_ipas[n_cleared++] = ipa + (k << 12);
                    else
                        overflow = true;
                }
            }
            p += run;
        }

        if (dirty) {
            hw_vttbrs[n_roots] = shadow_make_hw_vttbr(r);
            root_vmall[n_roots] = need_vmall;
            n_roots++;
        }
    }
    if (n_roots)
        sysop("dsb ishst");
    spin_unlock(&shadow_lock);

    if (!n_roots)
        return;

    u64 saved = mrs(VTTBR_EL2);
    for (u32 i = 0; i < n_roots; i++) {
        msr(VTTBR_EL2, hw_vttbrs[i]);
        sysop("isb");
        if (overflow || root_vmall[i] || n_roots > 1) {
            __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
        } else {
            for (u32 j = 0; j < n_cleared; j++)
                __asm__ volatile("tlbi ipas2e1is, %0" ::"r"(cleared_ipas[j] >> 12) : "memory");
        }
    }
    sysop("dsb ish");
    msr(VTTBR_EL2, saved);
    sysop("isb");
}

#endif

static void shadow_inv_vm_drop(u64 l1_vttbr)
{
    if (__atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE) == 0)
        return;

    u64 hw_vttbrs[SHADOW_MAX_ROOTS];
    u32 n_inv = 0;
    u16 reclaim_head = SHADOW_PAGE_NONE;
    u16 reclaim_tail = SHADOW_PAGE_NONE;
    u32 reclaim_cnt = 0;
    u64 saved_epoch = 0;

    spin_lock(&shadow_lock);
    saved_epoch = shadow_pool_epoch;
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        struct shadow_root *r = &shadow_roots[i];
        if (!r->in_use)
            continue;
        if (r->l1_vttbr != l1_vttbr && ((r->l1_vttbr >> 48) != (l1_vttbr >> 48)))
            continue;
        hw_vttbrs[n_inv++] = shadow_make_hw_vttbr(r);
        /* Zero the root table and detach L2/L3 pages for post-TLBI reclaim. */
        memset(r->l1_table, 0, shadow_l1_bytes);
        shadow_detach_root_pages_locked(r, &reclaim_head, &reclaim_tail, &reclaim_cnt);
        shadow_root_reset_meta(r);
    }
#ifdef WINDOWS_NV2_FAST_TLBI
    shadow_inv_seq++;
#endif
    if (n_inv)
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

    if (reclaim_head != SHADOW_PAGE_NONE) {
        spin_lock(&shadow_lock);
        shadow_reclaim_pages_locked(reclaim_head, reclaim_tail, reclaim_cnt, saved_epoch);
        spin_unlock(&shadow_lock);
    }
}

#ifdef WINDOWS_NV2_FAST_TLBI
/* Hardware TLBIs one invalidation owes, gathered under shadow_lock and issued after it. */
struct shadow_tlbi_plan {
    bool vmall;
    u32 n;
    u64 ipas[SHADOW_IPA_TLBI_MAX];
};

static inline void shadow_plan_add(struct shadow_tlbi_plan *pl, u64 ipa)
{
    if (pl->n < SHADOW_IPA_TLBI_MAX)
        pl->ipas[pl->n++] = ipa;
    else
        pl->vmall = true;
}

/* Does the L1 leaf recorded in pte (a shadow leaf at ipa) overlap [start, end)? */
static inline bool shadow_leaf_overlaps(u64 ipa, u64 pte, u64 start, u64 end)
{
    u64 sz = 1ULL << shadow_pte_leaf_log2(pte);
    u64 lb = ipa & ~(sz - 1);
    return lb < end && lb + sz > start;
}

/*
 * Clear every shadow leaf of r built from an L1 leaf that overlaps [start, end). Such leaves
 * lie within root->max_leaf_log2 of the range; 2M slots outside the range are skipped unless
 * their table can hold entries from an L1 leaf larger than 2M.
 */
static bool shadow_fast_inv_root_locked(struct shadow_root *r, u64 start, u64 end,
                                        struct shadow_tlbi_plan *pl)
{
    u64 lim = 1ULL << shadow_ia_bits;
    u64 msz = 1ULL << r->max_leaf_log2;
    u64 lo = start & ~(msz - 1);
    u64 hi = (end > lim - msz) ? lim : ((end + msz - 1) & ~(msz - 1));
    if (hi > lim)
        hi = lim;
    if (lo >= hi)
        return false;

    bool dirty = false;
    u64 *l1 = r->l1_table;
    for (u64 slot = lo & ~(SZ_2M - 1); slot < hi;) {
        u64 d1 = l1[(slot >> 30) & (shadow_l1_entries - 1)];
        if (!(d1 & SHADOW_PTE_VALID)) { /* the shadow has no 1G blocks: only tables or nothing */
            slot = ((slot >> 30) + 1ULL) << 30;
            continue;
        }
        u64 slot_end = slot + SZ_2M;
        u64 *e2 = &((u64 *)(d1 & SHADOW_PTE_OA_MASK))[(slot >> 21) & 0x1ff];
        u64 d2 = *e2;
        if (!(d2 & SHADOW_PTE_VALID)) {
            slot = slot_end;
            continue;
        }
        if (!(d2 & SHADOW_PTE_TABLE)) {
            if (shadow_leaf_overlaps(slot, d2, start, end)) {
                *e2 = 0;
                dirty = true;
                pl->vmall = true; /* as the default path: whole-VMID flush after a block */
            }
            slot = slot_end;
            continue;
        }

        u64 *l3 = (u64 *)(d2 & SHADOW_PTE_OA_MASK);
        u32 mx = shadow_table_maxleaf(l3);
        bool in = slot < end && slot_end > start;
        if (!in && mx <= 21) { /* every leaf here lies inside this 2M, which misses the range */
            slot = slot_end;
            continue;
        }
        u64 a = slot, b = slot_end;
        if (mx <= 21) { /* only the overlap, widened to this table's largest leaf */
            u64 g = 1ULL << mx;
            a = (start > slot ? start : slot) & ~(g - 1);
            b = ((end < slot_end ? end : slot_end) + g - 1) & ~(g - 1);
            if (a < slot)
                a = slot;
            if (b > slot_end)
                b = slot_end;
        }
        for (u64 ipa = a; ipa < b; ipa += SHADOW_PAGE_SIZE) {
            u64 *pe = &l3[(ipa >> 12) & 0x1ff];
            if (!(*pe & SHADOW_PTE_VALID) || !shadow_leaf_overlaps(ipa, *pe, start, end))
                continue;
            *pe = 0;
            dirty = true;
            shadow_plan_add(pl, ipa);
        }
        slot = slot_end;
    }
    return dirty;
}

static void shadow_fast_inv_range(u64 l1_vttbr, u64 base_ipa, u64 pages)
{
    u64 lim = 1ULL << shadow_ia_bits;
    u64 start = base_ipa & ~(SHADOW_PAGE_SIZE - 1);
    if (start >= lim)
        return;
    u64 end = (pages >= ((lim - start) >> 12)) ? lim : start + (pages << 12);

    u64 hw_vttbrs[SHADOW_MAX_ROOTS];
    u32 n_roots = 0;
    struct shadow_tlbi_plan pl;
    pl.vmall = false;
    pl.n = 0;

    spin_lock(&shadow_lock);
    shadow_inv_seq++; /* even if nothing is cleared: a fault may be walking the old L1 entry */
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        struct shadow_root *r = &shadow_roots[i];
        if (!r->in_use)
            continue;
        if (r->l1_vttbr != l1_vttbr && ((r->l1_vttbr >> 48) != (l1_vttbr >> 48)))
            continue;
        if (shadow_fast_inv_root_locked(r, start, end, &pl))
            hw_vttbrs[n_roots++] = shadow_make_hw_vttbr(r);
    }
    bool vmall = pl.vmall || n_roots > 1;
    if (n_roots)
        sysop("dsb ishst");
    spin_unlock(&shadow_lock);

    if (!n_roots)
        return;

    u64 saved = mrs(VTTBR_EL2);
    for (u32 i = 0; i < n_roots; i++) {
        msr(VTTBR_EL2, hw_vttbrs[i]);
        sysop("isb");
        if (vmall) {
            __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
        } else {
            for (u32 j = 0; j < pl.n; j++)
                __asm__ volatile("tlbi ipas2e1is, %0" ::"r"(pl.ipas[j] >> 12) : "memory");
        }
    }
    sysop("dsb ish");
    msr(VTTBR_EL2, saved);
    sysop("isb");
}
#endif

void hv_shadow_s2_inv_ipa_range(u64 l1_vttbr, u64 base_ipa, u64 pages)
{
    if (!pages || __atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE) == 0)
        return;
#ifdef WINDOWS_NV2_FAST_TLBI
    shadow_fast_inv_range(l1_vttbr, base_ipa, pages);
#else
    shadow_inv_ipa_range_default(l1_vttbr, base_ipa, pages);
#endif
}

void hv_shadow_s2_inv_ipa(u64 l1_vttbr, u64 l2_ipa)
{
    hv_shadow_s2_inv_ipa_range(l1_vttbr, l2_ipa, 1);
}

void hv_shadow_s2_inv_vm(u64 l1_vttbr)
{
    if (__atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE) == 0)
        return;
    shadow_inv_vm_drop(l1_vttbr);
}

void hv_shadow_s2_inv_all(void)
{
    if (__atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE) == 0)
        return;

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
    struct hv_pt_hw_info l0;
    if (!hv_pt_lookup_hw(leaf.l1_ipa, &l0))
        return false;
    hv_sw_vel2_resolve_l0_ram(leaf.l1_ipa, false, &l0);
    if (is_write && !l0.writable)
        return false;
    if (pa_out)
        *pa_out = l0.pa;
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
    if (__atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE) == 0) {
        if (used_pages)
            *used_pages = 0;
        if (total_pages)
            *total_pages = SHADOW_POOL_PAGES;
        if (flushes)
            *flushes = 0;
        if (active_roots)
            *active_roots = 0;
        return;
    }

    spin_lock(&shadow_lock);
    if (used_pages)
        *used_pages = shadow_pages_used;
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
