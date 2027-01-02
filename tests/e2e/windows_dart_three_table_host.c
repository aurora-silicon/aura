/* SPDX-License-Identifier: MIT */
/*
 * Failure-first host E2E replay of src/dart.c under AURA_WINDOWS covering:
 *  - D3T-1: Unlocked dart->keep T8110 three-table stream records newly allocated
 *           L1 (dart_l1_at) and L2 (dart_get_l2) tables in legacy_l2_pages[] and
 *           reserves both via dart_reserve_legacy_tables().
 *  - D3T-2: Cold (!locked && !keep) T8110 stream upgraded via
 *           dart_t8110_enable_four_level() across multiple 64 GiB root slots and
 *           L2 tables: dart_collect_tables() returns L0 + all L1 + all L2 and
 *           fails closed (-1) on undersized capacity; dart_shutdown_checked()
 *           frees every L2 -> L1 -> L0 -> dart with zero leaks and zero double-frees.
 *  - D3T-3: Failed TLB invalidation during dart_shutdown_checked() leaves every
 *           L0/L1/L2 table allocated so dart_collect_tables() still reports them all.
 */
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define AURA_WINDOWS
#define DART_H
#define XDT_H
#define ASSERT_H
#define DEVICETREE_H
#define MALLOC_H
#define MEMORY_H
#define STRING_H
#define UTILS_H
#define LIBFDT_H

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef unsigned long u64;
typedef long s64;

#define BIT(x)                (1ULL << (x))
#define GENMASK(h, l)         (((~0ULL) << (l)) & ((~0ULL) >> (63 - (h))))
#define FIELD_GET(mask, val)  (((val) & (mask)) / ((mask) & -(mask)))
#define FIELD_PREP(mask, val) (((u64)(val) * ((mask) & -(mask))) & (mask))
#define ALIGN_UP(x, a)        (((x) + ((a) - 1)) & ~((a) - 1))
#define ALIGN_DOWN(x, a)      ((x) & ~((a) - 1))
#define SZ_16K                0x4000
#define SZ_1M                 0x100000
#define SZ_32M                0x2000000
#define ARRAY_SIZE(a)         (sizeof(a) / sizeof((a)[0]))
#define min(a, b)             ((a) < (b) ? (a) : (b))
#define max(a, b)             ((a) > (b) ? (a) : (b))

#define DART_PTR_ERR     BIT(63)
#define DART_IS_ERR(val) FIELD_GET(DART_PTR_ERR, val)

typedef struct dart_dev dart_dev_t;

enum dart_type_t {
    DART_T8020,
    DART_T8110,
    DART_T6000,
    DART_GEN3,
};

dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type);
bool dart_t8110_is_locked(uintptr_t base, u64 size);
int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len);
int dart_map_flags(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len, u32 flags);
void dart_unmap(dart_dev_t *dart, uintptr_t iova, size_t len);
bool dart_unmap_checked(dart_dev_t *dart, uintptr_t iova, size_t len);
void *dart_translate(dart_dev_t *dart, uintptr_t iova);
void *dart_translate_silent(dart_dev_t *dart, uintptr_t iova);
void dart_shutdown(dart_dev_t *dart);
bool dart_shutdown_checked(dart_dev_t *dart);
int dart_collect_tables(dart_dev_t *dart, u64 *pages, size_t capacity, size_t *count);
int dart_reserve_legacy_tables(void *dt, u64 dram_base, u64 dram_size);
bool dart_t8110_enable_four_level(dart_dev_t *dart);
bool dart_is_three_tables(const dart_dev_t *dart);
u32 dart_t8110_va_width(const dart_dev_t *dart);
u32 dart_get_t8110_diag(const dart_dev_t *dart);

#define T8152 0x8152U
static u32 chip_id = 0x6031U;
static u64 get_ticks(void)
{
    return 0;
}
static u64 ticks_to_usecs(u64 t)
{
    return t;
}
static inline int adt_getprop_stub(const void *a, int n, const char *p, void *d)
{
    (void)a;
    (void)n;
    (void)p;
    (void)d;
    return -1;
}
#define ADT_GETPROP(a, n, p, d) adt_getprop_stub((a), (n), (p), (d))

/* ---- Host MMIO, slab allocator, and FDT reservation model ---- */
#define MMIO_WORDS 2048U
static u32 sim_mmio[MMIO_WORDS];
static bool sim_fail_tlbi;
static unsigned sim_tlbi_count;
static unsigned sim_cleans;

static u32 read32(uintptr_t addr)
{
    assert(addr < sizeof(sim_mmio) && (addr & 3U) == 0U);
    return sim_mmio[addr / 4U];
}

static void write32(uintptr_t addr, u32 val)
{
    assert(addr < sizeof(sim_mmio) && (addr & 3U) == 0U);
    sim_mmio[addr / 4U] = val;
    if (addr == 0x80U) { /* DART_T8110_TLB_CMD */
        sim_tlbi_count++;
        if (sim_fail_tlbi)
            sim_mmio[addr / 4U] |= BIT(31); /* Keep DART_T8110_TLB_CMD_BUSY set */
        else
            sim_mmio[addr / 4U] &= ~BIT(31);
    }
}

static void set32(uintptr_t addr, u32 val)
{
    write32(addr, read32(addr) | val);
}

static int poll32(uintptr_t addr, u32 mask, u32 target, u32 timeout_us)
{
    (void)timeout_us;
    return ((read32(addr) & mask) == target) ? 0 : -1;
}

static void dma_wmb(void)
{
}
static void sysop(const char *op)
{
    (void)op;
}
static void dc_cvac_range(void *p, size_t sz)
{
    (void)p;
    (void)sz;
    sim_cleans++;
}

/* 16 KiB-aligned page slab so addresses stay below 42-bit T8110 TTBR/PTE limits on macOS. */
#define SLAB_PAGES 64U
static u8 sim_slab[SLAB_PAGES * SZ_16K] __attribute__((aligned(SZ_16K)));
static bool sim_slab_used[SLAB_PAGES];
static bool sim_slab_freed[SLAB_PAGES];
static u32 sim_slab_alloc_count;
static u32 sim_slab_free_count;

/* Separate non-heap page simulating an inherited iBoot root table. */
static u8 sim_inherited_root[SZ_16K] __attribute__((aligned(SZ_16K)));

static bool is_heap(void *p)
{
    uintptr_t a = (uintptr_t)p;
    uintptr_t lo = (uintptr_t)sim_slab;
    uintptr_t hi = lo + sizeof(sim_slab);
    return a >= lo && a < hi;
}

static void *sim_memalign(size_t align, size_t size)
{
    assert(align == SZ_16K && size == SZ_16K);
    for (u32 i = 0; i < SLAB_PAGES; i++) {
        if (!sim_slab_used[i]) {
            sim_slab_used[i] = true;
            sim_slab_freed[i] = false;
            sim_slab_alloc_count++;
            return sim_slab + (size_t)i * SZ_16K;
        }
    }
    return NULL;
}

static void sim_free(void *p)
{
    if (!p)
        return;
    if (is_heap(p)) {
        uintptr_t off = (uintptr_t)p - (uintptr_t)sim_slab;
        assert((off & (SZ_16K - 1U)) == 0U);
        u32 idx = (u32)(off / SZ_16K);
        assert(idx < SLAB_PAGES && sim_slab_used[idx] && !sim_slab_freed[idx]);
        sim_slab_used[idx] = false;
        sim_slab_freed[idx] = true;
        sim_slab_free_count++;
        return;
    }
    free(p);
}

static u64 sim_rsv_addrs[64];
static u32 sim_rsv_count;

static int fdt_add_mem_rsv(void *dt, u64 addr, u64 size)
{
    (void)dt;
    assert(size == SZ_16K && sim_rsv_count < ARRAY_SIZE(sim_rsv_addrs));
    sim_rsv_addrs[sim_rsv_count++] = addr;
    return 0;
}

/* Unused ADT/FDT stubs needed only to compile the full unmodified src/dart.c. */
static void *adt;
static int adt_path_offset(const void *a, const char *p)
{
    (void)a;
    (void)p;
    return -1;
}
static int adt_path_offset_trace(const void *a, const char *p, int *t)
{
    (void)a;
    (void)p;
    (void)t;
    return -1;
}
static int adt_get_reg(const void *a, int *t, const char *p, int i, u64 *b, u64 *s)
{
    (void)a;
    (void)t;
    (void)p;
    (void)i;
    (void)b;
    (void)s;
    return -1;
}
static bool adt_is_compatible(const void *a, int n, const char *c)
{
    (void)a;
    (void)n;
    (void)c;
    return false;
}
static const void *adt_getprop(const void *a, int n, const char *p, u32 *l)
{
    (void)a;
    (void)n;
    (void)p;
    (void)l;
    return NULL;
}
static int adt_setprop(void *a, int n, const char *p, const void *v, size_t l)
{
    (void)a;
    (void)n;
    (void)p;
    (void)v;
    (void)l;
    return -1;
}
static int fdt_node_offset_by_phandle(const void *f, u32 p)
{
    (void)f;
    (void)p;
    return -1;
}
static const char *fdt_get_name(const void *f, int n, int *l)
{
    (void)f;
    (void)n;
    (void)l;
    return "";
}
static const void *fdt_getprop(const void *f, int n, const char *p, int *l)
{
    (void)f;
    (void)n;
    (void)p;
    (void)l;
    return NULL;
}
struct adt_property {
    char name[32];
    u32 size;
    u8 value[];
};
static const struct adt_property *adt_get_property(const void *a, int n, const char *p)
{
    (void)a;
    (void)n;
    (void)p;
    return NULL;
}
typedef u32 fdt32_t;
static u32 fdt32_ld(const fdt32_t *p)
{
    return __builtin_bswap32(*p);
}
static int fdt_parent_offset(const void *f, int n)
{
    (void)f;
    (void)n;
    return -1;
}
static int fdt_address_cells(const void *f, int n)
{
    (void)f;
    (void)n;
    return 2;
}
static int fdt_size_cells(const void *f, int n)
{
    (void)f;
    (void)n;
    return 2;
}
static int fdt_node_check_compatible(const void *f, int n, const char *c)
{
    (void)f;
    (void)n;
    (void)c;
    return -1;
}
static u64 dt_get_address(const void *f, int n)
{
    (void)f;
    (void)n;
    return 0;
}

#define memalign sim_memalign
#define free     sim_free

#include "../../src/dart.c"

#undef memalign
#undef free

static void sim_reset(void)
{
    memset(sim_mmio, 0, sizeof(sim_mmio));
    memset(sim_slab, 0, sizeof(sim_slab));
    memset(sim_slab_used, 0, sizeof(sim_slab_used));
    memset(sim_slab_freed, 0, sizeof(sim_slab_freed));
    memset(sim_inherited_root, 0, sizeof(sim_inherited_root));
    memset(legacy_l2_pages, 0, sizeof(legacy_l2_pages));
    legacy_l2_count = 0;
    sim_slab_alloc_count = 0;
    sim_slab_free_count = 0;
    sim_fail_tlbi = false;
    sim_tlbi_count = 0;
    sim_cleans = 0;
    sim_rsv_count = 0;

    /* T8110 v2.0.2 with VA_WIDTH=42 (4-level capable). */
    sim_mmio[0x08U / 4U] = (42U << 16) | 0x202U;
}

static bool has_addr(const u64 *arr, size_t n, u64 addr)
{
    for (size_t i = 0; i < n; i++)
        if (arr[i] == addr)
            return true;
    return false;
}

int main(void)
{
    /* Verify host slab fits within T8110 42-bit TTBR range before running assertions. */
    assert(((u64)(uintptr_t)sim_slab & ~((1ULL << 42) - 1ULL)) == 0ULL);
    assert(((u64)(uintptr_t)sim_inherited_root & ~((1ULL << 42) - 1ULL)) == 0ULL);

    /* D3T-1: Unlocked dart->keep T8110 three-table stream records BOTH L1 and L2 in
     * legacy_l2_pages[] and dart_reserve_legacy_tables() reserves both exact pages. */
    sim_reset();
    {
        u32 sid = 4U;
        u64 root_pa = (u64)(uintptr_t)sim_inherited_root;
        sim_mmio[(DART_T8110_TCR_OFF + 4U * sid) / 4U] =
            DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL;
        sim_mmio[(DART_T8110_TTBR_OFF + 4U * sid) / 4U] =
            DART_T8110_TTBR_VALID |
            (u32)FIELD_PREP(DART_T8110_TTBR_ADDR, root_pa >> DART_T8110_TTBR_SHIFT);

        dart_dev_t *d = dart_init(0, (u8)sid, true, DART_T8110);
        assert(d != NULL && d->keep && !d->locked && d->three_tables);
        assert(d->l1[0] == (u64 *)sim_inherited_root);
        assert(sim_slab_alloc_count == 0U && legacy_l2_count == 0U);

        /* Map 16 KiB at 1 TiB + 32 MiB (root[16], l1[1], l2[0]) -> allocates 1 L1 + 1 L2. */
        u64 target_pa = 0x800000000ULL;
        assert(dart_map(d, 0x10002000000ULL, (void *)(uintptr_t)target_pa, SZ_16K) == 0);
        assert(sim_slab_alloc_count == 2U);
        assert(legacy_l2_count == 2U);

        u64 root_e = ((u64 *)sim_inherited_root)[16];
        assert(root_e & DART_PTE_VALID);
        u64 l1_pa = FIELD_GET(DART_T6000_PTE_OFFSET, root_e) << DART_PTE_OFFSET_SHIFT;
        u64 l1_e = ((u64 *)(uintptr_t)l1_pa)[1];
        assert(l1_e & DART_PTE_VALID);
        u64 l2_pa = FIELD_GET(DART_T6000_PTE_OFFSET, l1_e) << DART_PTE_OFFSET_SHIFT;

        assert(has_addr(legacy_l2_pages, legacy_l2_count, l1_pa));
        assert(has_addr(legacy_l2_pages, legacy_l2_count, l2_pa));

        int dummy_dt = 0;
        u64 dram_lo = (u64)(uintptr_t)sim_slab;
        assert(dart_reserve_legacy_tables(&dummy_dt, dram_lo, sizeof(sim_slab)) == 0);
        assert(sim_rsv_count == 2U);
        assert(has_addr(sim_rsv_addrs, sim_rsv_count, l1_pa));
        assert(has_addr(sim_rsv_addrs, sim_rsv_count, l2_pa));

        /* Kept stream collect returns 0 (tables reserved via legacy_l2_pages) and shutdown keeps
         * hardware & tables untouched while freeing only the dart_dev_t handle. */
        u64 collected[16];
        size_t n = 99;
        assert(dart_collect_tables(d, collected, ARRAY_SIZE(collected), &n) == 0 && n == 0);
        assert(dart_shutdown_checked(d));
        assert(sim_slab_free_count == 0U);
    }

    /* D3T-2: Cold (!locked && !keep) T8110 upgraded via dart_t8110_enable_four_level():
     * map across 2 distinct 64 GiB root slots + 3 L2 tables (6 total heap tables: 1 L0 + 2 L1 + 3
     * L2). Verify dart_collect_tables() collects all 6, rejects capacity=5, and
     * dart_shutdown_checked() frees all 6 with 0 leaks & 0 double-frees. */
    sim_reset();
    {
        dart_dev_t *d = dart_init(0, 0, false, DART_T8110);
        assert(d != NULL && !d->keep && !d->locked && !d->three_tables);
        assert(dart_t8110_enable_four_level(d));
        assert(d->three_tables);
        assert(sim_slab_alloc_count == 1U); /* L0 root */

        u64 pa = 0x800000000ULL;
        assert(dart_map(d, 0x10000000000ULL, (void *)(uintptr_t)pa, SZ_16K) ==
               0); /* root[16], L1_a, L2_a0 */
        assert(dart_map(d, 0x10002000000ULL, (void *)(uintptr_t)(pa + SZ_16K), SZ_16K) ==
               0); /* root[16], L1_a, L2_a1 */
        assert(dart_map(d, 0x11000000000ULL, (void *)(uintptr_t)(pa + 2 * SZ_16K), SZ_16K) ==
               0); /* root[17], L1_b, L2_b0 */
        assert(sim_slab_alloc_count == 6U);
        assert(legacy_l2_count == 0U);

        /* Capacity too small (5 < 6) must fail closed with -1. */
        u64 small[5];
        size_t n = 0;
        assert(dart_collect_tables(d, small, ARRAY_SIZE(small), &n) == -1);

        /* Full collect returns all 6 unique heap pages (L0 + 2 L1 + 3 L2). */
        u64 pages[16];
        assert(dart_collect_tables(d, pages, ARRAY_SIZE(pages), &n) == 0 && n == 6U);
        for (size_t i = 0; i < n; i++) {
            assert(is_heap((void *)(uintptr_t)pages[i]));
            for (size_t j = i + 1; j < n; j++)
                assert(pages[i] != pages[j]);
        }

        /* D3T-3: Failed TLBI during dart_shutdown_checked() frees ZERO tables; all 6 remain
         * collectable afterwards. */
        sim_fail_tlbi = true;
        assert(!dart_shutdown_checked(d));
        assert(sim_slab_free_count == 0U);
        d->failed = false;
        assert(dart_collect_tables(d, pages, ARRAY_SIZE(pages), &n) == 0 && n == 6U);

        /* Healthy shutdown frees all 6 heap tables (L2 -> L1 -> L0) and dart_dev_t cleanly. */
        sim_fail_tlbi = false;
        assert(dart_shutdown_checked(d));
        assert(sim_slab_free_count == 6U);
        for (u32 i = 0; i < SLAB_PAGES; i++)
            assert(!sim_slab_used[i]);
    }

    /* D3T-4: AURA_WINDOWS bumps LEGACY_L2_MAX_PAGES from 32 to 64 so static display arenas
     * (128 MiB LFB + 128 MiB G72D + 128 KiB cursor = 9 L2 tables) fit comfortably alongside
     * dart-dcp / dart-piodma, while entry 65 still fails closed. */
    assert(LEGACY_L2_MAX_PAGES == 64);
    sim_reset();
    {
        u32 sid = 0U;
        u64 root_pa = (u64)(uintptr_t)sim_inherited_root;
        sim_mmio[DART_T8110_PARAMS3 / 4U] = 0x202U;
        sim_mmio[DART_T8110_PROTECT / 4U] = DART_T8110_PROTECT_TTBR_TCR;
        sim_mmio[(DART_T8110_TCR_OFF + 4U * sid) / 4U] = DART_T8110_TCR_TRANSLATE_ENABLE;
        sim_mmio[(DART_T8110_TTBR_OFF + 4U * sid) / 4U] =
            DART_T8110_TTBR_VALID |
            (u32)FIELD_PREP(DART_T8110_TTBR_ADDR, root_pa >> DART_T8110_TTBR_SHIFT);

        dart_dev_t *d = dart_init(0, (u8)sid, true, DART_T8110);
        assert(d != NULL && d->keep && d->locked && !d->three_tables);
        d->legacy_mutable = true;

        /* Map 40 distinct 32 MiB L1 slots (exceeding old 32-page limit) + verify 64 cap. */
        u64 pa = 0x880000000ULL;
        for (u64 slot = 8ULL; slot < 8ULL + 40ULL; slot++) {
            u64 iova = slot * (u64)SZ_32M;
            assert(dart_map(d, iova, (void *)(uintptr_t)(pa + (slot - 8ULL) * SZ_16K), SZ_16K) ==
                   0);
        }
        assert(legacy_l2_count == 40U);

        /* Reserve all 40 legacy L2 tables cleanly into FDT. */
        int dummy_dt = 0;
        u64 dram_lo = (u64)(uintptr_t)sim_slab;
        assert(dart_reserve_legacy_tables(&dummy_dt, dram_lo, sizeof(sim_slab)) == 0);
        assert(sim_rsv_count == 40U);

        /* Fill remaining 24 slots up to 64, then verify slot 65 refuses cleanly. */
        for (u64 slot = 48ULL; slot < 48ULL + 24ULL; slot++) {
            u64 iova = slot * (u64)SZ_32M;
            assert(dart_map(d, iova, (void *)(uintptr_t)(pa + slot * SZ_16K), SZ_16K) == 0);
        }
        assert(legacy_l2_count == 64U);
        assert(dart_map(d, 72ULL * (u64)SZ_32M, (void *)(uintptr_t)(pa + 72ULL * SZ_16K), SZ_16K) ==
               -1);
        assert(legacy_l2_count == 64U);
        assert(dart_shutdown_checked(d));
    }

    printf("[PASS] DART 3-table host E2E: dart->keep L1/L2 tracking, 64-entry LEGACY_L2_MAX_PAGES "
           "& 3-table L0->L1->L2 collect/shutdown verified\n");
    return 0;
}
