/* SPDX-License-Identifier: MIT */

#include "hv_shadow_s2.h"
#include "arm_cpu_regs.h"
#include "cpu_regs.h"
#include "heapblock.h"
#include "hv.h"
#include "hv_sw_vel2.h"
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
#define SHADOW_PAGE_SIZE 4096UL
#ifndef SZ_2M
#define SZ_2M (2UL << 20)
#endif
#define SHADOW_PAGE_SHIFT         12
#define SHADOW_ENTRIES            512UL
#define SHADOW_POOL_PAGES_MIN     2048U  /* 8 MiB x2 floor when heap is tight */
#define SHADOW_POOL_PAGES_DEFAULT 6144U  /* 24 MiB x2 legacy baseline */
#define SHADOW_POOL_PAGES_MAX     16384U /* 64 MiB x2 ceiling (fits u16 indices) */
#define SHADOW_HEAP_RESERVE       (8UL << 20)
#define SHADOW_MAX_ROOTS          16U
#define SHADOW_PAGE_NONE          0xffffU
#define SHADOW_BATCH_MAX          32U
#define SHADOW_IPA_TLBI_MAX       64U

_Static_assert(SHADOW_POOL_PAGES_MAX < SHADOW_PAGE_NONE, "shadow pool exceeds u16 page index");

#define SHADOW_PTE_VALID   BIT(0)
#define SHADOW_PTE_TABLE   BIT(1)
#define SHADOW_PTE_PAGE    BIT(1)
#define SHADOW_PTE_AF      BIT(10)
#define SHADOW_PTE_OA_MASK GENMASK(47, 12)

/*
 * L1 TLBIs by IPA or IPA range clear exactly the shadow entries built from an L1 leaf that
 * holds/overlaps the address(es), at any range size. A fault that walked L1 while an
 * invalidation ran does not install what it walked. tests/windows_shadow_s2/run.sh checks this
 * against a reference model.
 *
 * Invariant: every valid shadow leaf records in software bits [58:55] (ignored by
 * the hardware walker) the size of the L1 stage-2 leaf it was built from;
 * shadow_page_maxleaf[] is an upper bound of those sizes in each L3 table and
 * root->max_leaf_log2 in the whole root. Both only grow until the table/root is dropped. A TLBI
 * by IPA removes the whole L1 leaf that holds the IPA, so every shadow entry whose recorded
 * leaf holds it must go: they all lie within max_leaf of the IPA.
 */
#define SHADOW_PTE_SW_SHIFT  55
#define SHADOW_PTE_SW_MASK   GENMASK(58, 55)
#define SHADOW_LEAF_MIN_LOG2 12U

struct shadow_root {
    bool in_use;
    bool evicting;
    u16 hw_vmid; /* 1..SHADOW_MAX_ROOTS (VMID 0 reserved for L0 Stage-2) */
    u64 l1_vttbr;
    u64 *l1_table;
    u64 last_used;
    u16 page_head;
    u16 page_tail;
    u32 page_count;
    /* Half-open span of installed L1 descriptors. At most 8192 slots (43-bit IPA). */
    u16 l1_first;
    u16 l1_end;
    /* Largest recorded L1 leaf size (reset whenever the root's tables are dropped). */
    u8 max_leaf_log2;
};

struct shadow_cpu_cache {
    u64 gen;
    u64 l1_vttbr;
    u64 hw_vttbr;
    u64 hw_vtcr;
    u8 root_slot;
} __attribute__((aligned(64)));

static DECLARE_SPINLOCK(shadow_lock);
static u8 *shadow_pools[2];
static u32 shadow_pool_pages;
static u32 shadow_active_pool;
static u32 shadow_pool_next;
static u16 *shadow_page_next;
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
    r->l1_first = shadow_l1_entries;
    r->l1_end = 0;
}

/*
 * Each root starts zeroed. Only installing an L2 table can populate a slot,
 * and individual IPA invalidations leave that table attached. Clear the span
 * before the TLBI, including any tables left empty by those invalidations.
 */
static void shadow_clear_root_locked(struct shadow_root *r)
{
    if (r->l1_end)
        memset(&r->l1_table[r->l1_first], 0, (r->l1_end - r->l1_first) * sizeof(u64));
    shadow_root_reset_meta(r);
}

/* Bumped (under shadow_lock) by every invalidation; a fault that sees it move does not install. */
static u64 shadow_inv_seq;
/* Upper bound of the recorded L1 leaf size (log2) in each pool page used as an L3 table. */
static u8 *shadow_page_maxleaf;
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
    } else if (shadow_pool_next < shadow_pool_pages) {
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
    shadow_page_maxleaf[idx] = SHADOW_LEAF_MIN_LOG2;
    return p;
}

static inline u32 shadow_page_idx(const void *p)
{
    return (u32)(((const u8 *)p - shadow_pools[shadow_active_pool]) / SHADOW_PAGE_SIZE);
}

/* Upper bound of the L1 leaf size (log2) behind any entry of this L3 table. */
static inline u32 shadow_table_maxleaf(const void *l3)
{
    u32 idx = shadow_page_idx(l3);
    return idx < shadow_pool_pages ? shadow_page_maxleaf[idx] : 64U;
}

static inline void shadow_note_leaf_locked(struct shadow_root *r, u64 *l3, u32 lg)
{
    if (lg > r->max_leaf_log2)
        r->max_leaf_log2 = (u8)lg;
    if (l3) {
        u32 idx = shadow_page_idx(l3);
        if (idx < shadow_pool_pages && lg > shadow_page_maxleaf[idx])
            shadow_page_maxleaf[idx] = (u8)lg;
    }
}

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
        shadow_clear_root_locked(&shadow_roots[i]);
        shadow_roots[i].page_head = SHADOW_PAGE_NONE;
        shadow_roots[i].page_tail = SHADOW_PAGE_NONE;
        shadow_roots[i].page_count = 0;
        if (!keep_bindings) {
            shadow_roots[i].in_use = false;
            shadow_roots[i].l1_vttbr = 0;
        }
    }
    shadow_inv_seq++;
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

static u32 shadow_choose_pool_pages(size_t l1_bytes)
{
    uintptr_t lim = heapblock_limit();
    uintptr_t high = heapblock_high_water();
    u32 pages = SHADOW_POOL_PAGES_MAX;

    if (lim) {
        size_t avail = (lim > high) ? (size_t)(lim - high) : 0;
        size_t overhead = l1_bytes + SHADOW_HEAP_RESERVE;
        if (avail <= overhead) {
            /* Tight heap: keep a 2 MiB floor for runtime allocations. */
            overhead = l1_bytes + (2UL << 20);
        }
        size_t budget = (avail > overhead) ? (avail - overhead) : 0;
        size_t per_page = 2 * SHADOW_PAGE_SIZE + sizeof(u16) + sizeof(u8);
        u32 fit = (u32)(budget / per_page);
        fit &= ~255U; /* 1 MiB per-pool granularity */
        if (fit > SHADOW_POOL_PAGES_MAX)
            fit = SHADOW_POOL_PAGES_MAX;
        pages = fit;
    }

    while (pages >= SHADOW_POOL_PAGES_MIN) {
        size_t pool_bytes = (size_t)pages * SHADOW_PAGE_SIZE;
        size_t meta_bytes =
            ALIGN_UP((size_t)pages * sizeof(u16), 64) + ALIGN_UP((size_t)pages * sizeof(u8), 64);
        size_t need = l1_bytes + 2 * pool_bytes + meta_bytes + (128UL << 10);
        if (heapblock_malloc_fits(need))
            return pages;
        if (pages <= SHADOW_POOL_PAGES_MIN)
            break;
        pages = (pages > SHADOW_POOL_PAGES_MIN + 512U) ? (pages - 512U) : SHADOW_POOL_PAGES_MIN;
    }

    return 0;
}

void hv_shadow_s2_init(void)
{
    spin_lock(&shadow_lock);
    if (shadow_pools[0]) {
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

    size_t l1_total = SHADOW_MAX_ROOTS * shadow_l1_stride;
    u32 pages = shadow_choose_pool_pages(l1_total);
    if (!pages) {
        printf("HV NV2: insufficient heap for shadow Stage-2 pools (min %u KiB x2)\n",
               SHADOW_POOL_PAGES_MIN * 4U);
        spin_unlock(&shadow_lock);
        return;
    }

    size_t pool_bytes = (size_t)pages * SHADOW_PAGE_SIZE;
    u8 *p0 = memalign(SZ_16K, pool_bytes);
    u8 *p1 = p0 ? memalign(SZ_16K, pool_bytes) : NULL;
    u16 *next_tbl = p1 ? memalign(64, (size_t)pages * sizeof(u16)) : NULL;
    u8 *maxleaf_tbl = next_tbl ? memalign(64, (size_t)pages * sizeof(u8)) : NULL;
    u64 *l1_tbls = maxleaf_tbl ? memalign(shadow_l1_stride, l1_total) : NULL;
    if (!l1_tbls) {
        free(maxleaf_tbl);
        free(next_tbl);
        free(p1);
        free(p0);
        printf("HV NV2: failed to allocate shadow Stage-2 pools (%u KiB x2 + %zu KiB L1)\n",
               pages * 4U, l1_total / 1024);
        spin_unlock(&shadow_lock);
        return;
    }

    shadow_pools[0] = p0;
    shadow_pools[1] = p1;
    shadow_page_next = next_tbl;
    shadow_page_maxleaf = maxleaf_tbl;
    shadow_pool_pages = pages;
    shadow_l1_tables = l1_tbls;

    shadow_hw_vtcr = BIT(31) | FIELD_PREP(VTCR_PS, pa_range) | FIELD_PREP(VTCR_TG0, 0) |
                     FIELD_PREP(VTCR_SH0, 3) | FIELD_PREP(VTCR_ORGN0, 1) |
                     FIELD_PREP(VTCR_IRGN0, 1) | FIELD_PREP(VTCR_SL0, 1) |
                     FIELD_PREP(VTCR_T0SZ, 64 - ia_bits);

    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        u64 *tbl = (u64 *)((u8 *)shadow_l1_tables + (size_t)i * shadow_l1_stride);
        memset(tbl, 0, shadow_l1_stride);
        shadow_roots[i].in_use = false;
        shadow_roots[i].evicting = false;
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

    printf("HV NV2: 4 KiB Shadow Stage-2 ready (pool=%u pages x2 [%u MiB], ia=%lu, l1=%zuKiB, "
           "hw_vtcr=0x%lx, TGRAN4_2=%lu)\n",
           shadow_pool_pages, (shadow_pool_pages * 4U) / 1024U, ia_bits, shadow_l1_bytes / 1024,
           shadow_hw_vtcr, (mmfr0 >> 40) & 0xf);
}

static inline void shadow_touch_root_locked(struct shadow_root *r)
{
    if (r->last_used != shadow_use_seq)
        r->last_used = ++shadow_use_seq;
}

static struct shadow_root *shadow_find_or_alloc_ex_locked(u64 l1_vttbr, bool *evicted_out)
{
    if (evicted_out)
        *evicted_out = false;
    if (!shadow_pools[0])
        return NULL;

    u32 cpu = smp_id();
    if (cpu < MAX_CPUS) {
        u8 hint = shadow_cpu_caches[cpu].root_slot;
        if (hint < SHADOW_MAX_ROOTS && shadow_roots[hint].in_use &&
            shadow_roots[hint].l1_vttbr == l1_vttbr) {
            shadow_touch_root_locked(&shadow_roots[hint]);
            return &shadow_roots[hint];
        }
    }

    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        if (shadow_roots[i].in_use && shadow_roots[i].l1_vttbr == l1_vttbr) {
            shadow_touch_root_locked(&shadow_roots[i]);
            if (cpu < MAX_CPUS)
                shadow_cpu_caches[cpu].root_slot = (u8)i;
            return &shadow_roots[i];
        }
    }

    int slot = -1;
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
        if (!shadow_roots[i].in_use && !shadow_roots[i].evicting) {
            slot = (int)i;
            break;
        }
    }

    if (slot < 0) {
        /*
         * Evict the least-recently-used shadow root. Clear its L1 root table
         * and detach its L2/L3 pages under shadow_lock, then release
         * shadow_lock while broadcasting tlbi vmalls12e1is so other cores do
         * not stall behind the cross-core TLB shootdown.
         */
        for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
            if (!shadow_roots[i].in_use || shadow_roots[i].evicting)
                continue;
            if (slot < 0 || shadow_roots[i].last_used < shadow_roots[slot].last_used)
                slot = (int)i;
        }
        if (slot < 0)
            return NULL;

        struct shadow_root *ev = &shadow_roots[slot];
        u16 ev_head = SHADOW_PAGE_NONE, ev_tail = SHADOW_PAGE_NONE;
        u32 ev_cnt = 0;
        u64 ev_epoch = shadow_pool_epoch;
        u64 ev_hw_vttbr = shadow_make_hw_vttbr(ev);

        shadow_clear_root_locked(ev);
        shadow_detach_root_pages_locked(ev, &ev_head, &ev_tail, &ev_cnt);
        ev->in_use = false;
        ev->l1_vttbr = 0;
        ev->evicting = true;
        shadow_inv_seq++;
        __atomic_store_n(&shadow_root_gen, shadow_root_gen + 1, __ATOMIC_RELEASE);
        sysop("dsb ishst");
        spin_unlock(&shadow_lock);

        u64 saved = mrs(VTTBR_EL2);
        msr(VTTBR_EL2, ev_hw_vttbr);
        sysop("isb");
        __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
        sysop("dsb ish");
        msr(VTTBR_EL2, saved);
        sysop("isb");

        spin_lock(&shadow_lock);
        shadow_reclaim_pages_locked(ev_head, ev_tail, ev_cnt, ev_epoch);
        ev->evicting = false;
        if (evicted_out)
            *evicted_out = true;

        /* Another CPU may have bound l1_vttbr into another slot during TLBI. */
        for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++) {
            if (shadow_roots[i].in_use && shadow_roots[i].l1_vttbr == l1_vttbr) {
                shadow_touch_root_locked(&shadow_roots[i]);
                if (cpu < MAX_CPUS)
                    shadow_cpu_caches[cpu].root_slot = (u8)i;
                return &shadow_roots[i];
            }
        }
    }

    struct shadow_root *r = &shadow_roots[slot];
    r->in_use = true;
    r->l1_vttbr = l1_vttbr;
    r->last_used = ++shadow_use_seq;
    if (cpu < MAX_CPUS)
        shadow_cpu_caches[cpu].root_slot = (u8)slot;
    return r;
}

static struct shadow_root *shadow_find_or_alloc_locked(u64 l1_vttbr)
{
    return shadow_find_or_alloc_ex_locked(l1_vttbr, NULL);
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

static bool shadow_map_leaf_ex_locked(struct shadow_root *r, u64 l2_ipa, u64 pa, u64 size,
                                      u64 attrs, bool *was_valid, u64 **l3_out, bool barrier)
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
        if (i1 < r->l1_first)
            r->l1_first = i1;
        if (i1 >= r->l1_end)
            r->l1_end = i1 + 1;
        sysop("dsb ishst");
        l1[i1] = ((u64)l2 & SHADOW_PTE_OA_MASK) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID;
    }
    u64 *l2 = (u64 *)(l1[i1] & SHADOW_PTE_OA_MASK);

    if (size == SZ_2M) {
        u64 pte = (pa & GENMASK(47, 21)) | attrs | SHADOW_PTE_VALID;
        if (!(l2[i2] & SHADOW_PTE_VALID)) {
            l2[i2] = pte;
            if (barrier)
                sysop("dsb ishst");
            return true;
        }
        if ((l2[i2] & SHADOW_PTE_TABLE) == 0) {
            if (l2[i2] != pte) {
                *was_valid = true;
                l2[i2] = pte;
                if (barrier)
                    sysop("dsb ishst");
            }
            return true;
        }
    }

    if (!(l2[i2] & SHADOW_PTE_VALID)) {
        u64 *l3 = shadow_alloc_page_locked(r);
        if (!l3)
            return false;
        sysop("dsb ishst");
        l2[i2] = ((u64)l3 & SHADOW_PTE_OA_MASK) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID;
    } else if ((l2[i2] & SHADOW_PTE_TABLE) == 0) {
        *was_valid = true;
        u64 old = l2[i2];
        u64 *l3 = shadow_alloc_page_locked(r);
        if (!l3)
            return false;
        u64 base_pa = old & GENMASK(47, 21);
        u64 old_attrs = old & ~(GENMASK(47, 12) | SHADOW_PTE_TABLE | SHADOW_PTE_VALID);
        shadow_note_leaf_locked(r, l3, shadow_pte_leaf_log2(old));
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
    if (barrier)
        sysop("dsb ishst");
    if (l3_out)
        *l3_out = l3;
    return true;
}

static inline __attribute__((unused)) bool shadow_map_leaf_locked(struct shadow_root *r, u64 l2_ipa,
                                                                  u64 pa, u64 size, u64 attrs,
                                                                  bool *was_valid, u64 **l3_out)
{
    return shadow_map_leaf_ex_locked(r, l2_ipa, pa, size, attrs, was_valid, l3_out, true);
}

enum hv_s2_fault_res hv_shadow_s2_handle_fault(u64 l1_vttbr, u64 l1_vtcr, u64 l2_ipa, bool is_write,
                                               bool is_exec, bool is_el0, u64 *l1_ipa_out,
                                               u32 *l1_fsc_out)
{
    struct l1_s2_leaf leaf;
    u32 fsc = 0;
    /* Any invalidation from here to the install below may have removed what we walk now. */
    u64 seq0 = __atomic_load_n(&shadow_inv_seq, __ATOMIC_ACQUIRE);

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

    u64 attrs = SHADOW_PTE_AF | (((u64)memattr) << 2) | (((u64)s2ap) << 6) | (((u64)leaf.sh) << 8) |
                (((u64)leaf.xn) << 53);
    attrs |= shadow_sw_leaf(leaf.block_size);

    /*
     * Snapshot up to SHADOW_BATCH_MAX-1 adjacent identical-attr L1 L3 entries
     * OUTSIDE shadow_lock so guest-RAM reads never extend global lock hold time.
     * Any concurrent invalidation bumps shadow_inv_seq and discards the batch.
     */
    u64 batch_ptes[SHADOW_BATCH_MAX];
    u32 batch_cnt = 0;
    u32 i3 = (u32)((l2_ipa >> 12) & 0x1ffU);
    if (map_size == SHADOW_PAGE_SIZE && leaf.l1_l3_table_pa && (l0_memattr & 0xcU) != 0 &&
        l0.span_size >= SHADOW_PAGE_SIZE) {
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

        for (u32 k = 1; k < limit; k++) {
            u64 d = l1_l3[l1_idx + k];
            if ((d & attr_mask) != want_attr)
                break;
            u64 next_l1_ipa = d & SHADOW_PTE_OA_MASK;
            if ((next_l1_ipa & span_mask) != base_span)
                break;
            u64 next_pa = next_l1_ipa + pa_delta;
            batch_ptes[batch_cnt++] =
                (next_pa & SHADOW_PTE_OA_MASK) | attrs | SHADOW_PTE_PAGE | SHADOW_PTE_VALID;
        }
    }

    if (__builtin_expect(__atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE) == 0, 0))
        hv_shadow_s2_init();

    bool was_valid = false;
    bool evicted = false;
    u64 *l3_tbl = NULL;
    spin_lock(&shadow_lock);
    if (__atomic_load_n(&shadow_inv_seq, __ATOMIC_RELAXED) != seq0) {
        spin_unlock(&shadow_lock);
        return HV_S2_MAPPED; /* nothing installed: L2 retries the access and walks again */
    }
    struct shadow_root *r = shadow_find_or_alloc_ex_locked(l1_vttbr, &evicted);
    if (evicted && __atomic_load_n(&shadow_inv_seq, __ATOMIC_RELAXED) != seq0 + 1) {
        spin_unlock(&shadow_lock);
        return HV_S2_MAPPED; /* concurrent invalidation during unlocked eviction TLBI */
    }
    if (!r) {
        spin_unlock(&shadow_lock);
        return HV_S2_MAPPED;
    }
    bool mapped =
        shadow_map_leaf_ex_locked(r, l2_ipa, l0_pa, map_size, attrs, &was_valid, &l3_tbl, false);
    if (!mapped) {
        shadow_recycle_all_locked(true);
        r = shadow_find_or_alloc_ex_locked(l1_vttbr, NULL);
        if (r)
            mapped = shadow_map_leaf_ex_locked(r, l2_ipa, l0_pa, map_size, attrs, &was_valid,
                                               &l3_tbl, false);
    }

    if (mapped) {
        if (l3_tbl && batch_cnt) {
            for (u32 k = 0; k < batch_cnt; k++) {
                if (l3_tbl[i3 + 1 + k] & SHADOW_PTE_VALID)
                    break;
                l3_tbl[i3 + 1 + k] = batch_ptes[k];
            }
        }
        sysop("dsb ishst");
        shadow_note_leaf_locked(r, l3_tbl, shadow_pte_leaf_log2(attrs));
    }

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
        shadow_clear_root_locked(r);
        shadow_detach_root_pages_locked(r, &reclaim_head, &reclaim_tail, &reclaim_cnt);
    }
    shadow_inv_seq++;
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

void hv_shadow_s2_inv_ipa_range(u64 l1_vttbr, u64 base_ipa, u64 pages)
{
    if (!pages || __atomic_load_n(&shadow_root_gen, __ATOMIC_ACQUIRE) == 0)
        return;
    shadow_fast_inv_range(l1_vttbr, base_ipa, pages);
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
            *total_pages = SHADOW_POOL_PAGES_DEFAULT;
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
        *total_pages = shadow_pool_pages;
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
