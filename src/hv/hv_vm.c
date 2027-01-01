/* SPDX-License-Identifier: MIT */

// #define DEBUG

#include "hv.h"
#include "assert.h"
#include "cpu_regs.h"
#include "exception.h"
#include "hv_sprr.h"
#include "iodev.h"
#include "malloc.h"
#include "smp.h"
#include "string.h"
#include "types.h"
#include "uartproxy.h"
#include "utils.h"
#ifdef AURA_WINDOWS
#include "windows/hv_nv2.h"
#include "windows/hv_sdxc_t6050.h"
#endif

extern uint64_t ram_base;

#define PAGE_SIZE       0x4000
#define CACHE_LINE_SIZE 64
#define CACHE_LINE_LOG2 6

#define PTE_ACCESS            BIT(10)
#define PTE_SH_NS             (0b11L << 8)
#define PTE_S2AP_NONE         (0b00L << 6)
#define PTE_S2AP_RW           (0b11L << 6)
#define PTE_S2AP_RO           (0b01L << 6)
#define PTE_XN_BOTH           BIT(54)
#define PTE_XN_MASK           (BIT(54) | BIT(53))
#define PTE_MEMATTR_UNCHANGED    (0b1111L << 2)
#define PTE_MEMATTR_DEVICE_nGnRE (0b0001L << 2)

#define PTE_ATTRIBUTES       (PTE_ACCESS | PTE_SH_NS | PTE_S2AP_RW | PTE_MEMATTR_UNCHANGED)
#define PTE_ATTRIBUTES_RO    (PTE_ACCESS | PTE_SH_NS | PTE_S2AP_RO | PTE_MEMATTR_UNCHANGED)
#define PTE_ATTRIBUTES_NGNRE (PTE_ACCESS | PTE_SH_NS | PTE_S2AP_RW | PTE_MEMATTR_DEVICE_nGnRE)

#define PTE_LOWER_ATTRIBUTES GENMASK(13, 2)

#define PTE_VALID BIT(0)
#define PTE_TYPE  BIT(1)
#define PTE_BLOCK 0
#define PTE_TABLE 1
#define PTE_PAGE  1

#define VADDR_L4_INDEX_BITS 12
#define VADDR_L3_INDEX_BITS 11
#define VADDR_L2_INDEX_BITS 11
#define VADDR_L1_INDEX_BITS 8

#define VADDR_L4_OFFSET_BITS 2
#define VADDR_L3_OFFSET_BITS 14
#define VADDR_L2_OFFSET_BITS 25
#define VADDR_L1_OFFSET_BITS 36

#define VADDR_L2_ALIGN_MASK GENMASK(VADDR_L2_OFFSET_BITS - 1, VADDR_L3_OFFSET_BITS)
#define VADDR_L3_ALIGN_MASK GENMASK(VADDR_L3_OFFSET_BITS - 1, VADDR_L4_OFFSET_BITS)
#define PTE_TARGET_MASK     GENMASK(49, VADDR_L3_OFFSET_BITS)
#define PTE_TARGET_MASK_L4  GENMASK(49, VADDR_L4_OFFSET_BITS)

#define ENTRIES_PER_L1_TABLE BIT(VADDR_L1_INDEX_BITS)
#define ENTRIES_PER_L2_TABLE BIT(VADDR_L2_INDEX_BITS)
#define ENTRIES_PER_L3_TABLE BIT(VADDR_L3_INDEX_BITS)
#define ENTRIES_PER_L4_TABLE BIT(VADDR_L4_INDEX_BITS)

#define SPTE_TRACE_READ    BIT(63)
#define SPTE_TRACE_WRITE   BIT(62)
#define SPTE_TRACE_UNBUF   BIT(61)
#define SPTE_TYPE          GENMASK(52, 50)
#define SPTE_MAP           0
#define SPTE_HOOK          1
#define SPTE_PROXY_HOOK_R  2
#define SPTE_PROXY_HOOK_W  3
#define SPTE_PROXY_HOOK_RW 4

#define IS_HW(pte) ((pte) && pte & PTE_VALID)
#define IS_SW(pte) ((pte) && !(pte & PTE_VALID))

#define L1_IS_TABLE(pte) ((pte) && FIELD_GET(PTE_TYPE, pte) == PTE_TABLE)

#define L2_IS_TABLE(pte)     ((pte) && FIELD_GET(PTE_TYPE, pte) == PTE_TABLE)
#define L2_IS_NOT_TABLE(pte) ((pte) && !L2_IS_TABLE(pte))
#define L2_IS_HW_BLOCK(pte)  (IS_HW(pte) && FIELD_GET(PTE_TYPE, pte) == PTE_BLOCK)
#define L2_IS_SW_BLOCK(pte)                                                                        \
    (IS_SW(pte) && FIELD_GET(PTE_TYPE, pte) == PTE_BLOCK && FIELD_GET(SPTE_TYPE, pte) == SPTE_MAP)
#define L3_IS_TABLE(pte)     (IS_SW(pte) && FIELD_GET(PTE_TYPE, pte) == PTE_TABLE)
#define L3_IS_NOT_TABLE(pte) ((pte) && !L3_IS_TABLE(pte))
#define L3_IS_HW_BLOCK(pte)  (IS_HW(pte) && FIELD_GET(PTE_TYPE, pte) == PTE_PAGE)
#define L3_IS_SW_BLOCK(pte)                                                                        \
    (IS_SW(pte) && FIELD_GET(PTE_TYPE, pte) == PTE_BLOCK && FIELD_GET(SPTE_TYPE, pte) == SPTE_MAP)

uint64_t vaddr_bits;

/*
 * We use 16KB page tables for stage 2 translation, and a 64GB (36-bit) guest
 * PA size, which results in the following virtual address space:
 *
 * [L2 index]  [L3 index] [page offset]
 *  11 bits     11 bits    14 bits
 *
 * 32MB L2 mappings look like this:
 * [L2 index]  [page offset]
 *  11 bits     25 bits
 *
 * We implement sub-page granularity mappings for software MMIO hooks, which behave
 * as an additional page table level used only by software. This works like this:
 *
 * [L2 index]  [L3 index] [L4 index]  [Word offset]
 *  11 bits     11 bits    12 bits     2 bits
 *
 * Thus, L4 sub-page tables are twice the size.
 *
 * We use invalid mappings (PTE_VALID == 0) to represent mmiotrace descriptors, but
 * otherwise the page table format is the same. The PTE_TYPE bit is weird, as 0 means
 * block but 1 means both table (at L<3) and page (at L3). For mmiotrace, this is
 * pushed to L4.
 *
 * On SoCs with more than 36-bit PA sizes there is an additional L1 translation level,
 * but no blocks or software mappings are allowed there. This level can have up to 8 bits
 * at this time.
 */

static u64 *hv_Ltop;

void hv_pt_init(void)
{
    const uint64_t pa_bits[] = {32, 36, 40, 42, 44, 48, 52};
    uint64_t pa_range = FIELD_GET(ID_AA64MMFR0_PARange, mrs(ID_AA64MMFR0_EL1));

    vaddr_bits = min(44, pa_bits[pa_range]);

    printf("HV: Initializing for %ld-bit PA range\n", vaddr_bits);

    hv_Ltop = memalign(PAGE_SIZE, sizeof(u64) * ENTRIES_PER_L2_TABLE);
    memset(hv_Ltop, 0, sizeof(u64) * ENTRIES_PER_L2_TABLE);

    u64 sl0 = vaddr_bits > 36 ? 2 : 1;

    msr(VTCR_EL2, FIELD_PREP(VTCR_PS, pa_range) |              // Full PA size
                      FIELD_PREP(VTCR_TG0, 2) |                // 16KB page size
                      FIELD_PREP(VTCR_SH0, 3) |                // PTWs Inner Sharable
                      FIELD_PREP(VTCR_ORGN0, 1) |              // PTWs Cacheable
                      FIELD_PREP(VTCR_IRGN0, 1) |              // PTWs Cacheable
                      FIELD_PREP(VTCR_SL0, sl0) |              // Start level
                      FIELD_PREP(VTCR_T0SZ, 64 - vaddr_bits)); // Translation region == PA

    msr(VTTBR_EL2, hv_Ltop);
}

/* FNV-1a over the whole stage-2 tree (top, L2 and L3 tables): a cheap integrity check
 * for tables that live in RAM another agent (the guest's SPTM) might write. */
static u64 hv_pt_fnv(u64 h, const u64 *t, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        h ^= t[i];
        h *= 0x100000001b3UL;
    }
    return h;
}

u64 hv_pt_checksum(u32 *ntables)
{
    u64 h = 0xcbf29ce484222325UL;
    u32 n = 1;
    if (!hv_Ltop)
        return 0;
    size_t ntop = vaddr_bits > 36 ? ENTRIES_PER_L1_TABLE : ENTRIES_PER_L2_TABLE;
    h = hv_pt_fnv(h, hv_Ltop, ntop);
    for (size_t i = 0; i < ntop; i++) {
        u64 *l2 = hv_Ltop;
        if (vaddr_bits > 36) {
            if (!L1_IS_TABLE(hv_Ltop[i]))
                continue;
            l2 = (u64 *)(hv_Ltop[i] & PTE_TARGET_MASK);
            h = hv_pt_fnv(h, l2, ENTRIES_PER_L2_TABLE);
            n++;
        } else if (i) {
            break;
        }
        for (size_t j = 0; j < ENTRIES_PER_L2_TABLE; j++) {
            if (!L2_IS_TABLE(l2[j]))
                continue;
            h = hv_pt_fnv(h, (u64 *)(l2[j] & PTE_TARGET_MASK), ENTRIES_PER_L3_TABLE);
            n++;
        }
    }
    if (ntables)
        *ntables = n;
    return h;
}

static u64 *hv_pt_get_l2(u64 from)
{
    u64 l1idx = from >> VADDR_L1_OFFSET_BITS;

    if (vaddr_bits <= 36) {
        assert(l1idx == 0);
        return hv_Ltop;
    }

    u64 l1d = hv_Ltop[l1idx];

    if (L1_IS_TABLE(l1d))
        return (u64 *)(l1d & PTE_TARGET_MASK);

    u64 *l2 = (u64 *)memalign(PAGE_SIZE, ENTRIES_PER_L2_TABLE * sizeof(u64));
    memset64(l2, 0, ENTRIES_PER_L2_TABLE * sizeof(u64));

    l1d = ((u64)l2) | FIELD_PREP(PTE_TYPE, PTE_TABLE) | PTE_VALID;
    hv_Ltop[l1idx] = l1d;
    return l2;
}

static void hv_pt_free_l3(u64 *l3)
{
    if (!l3)
        return;

    for (u64 idx = 0; idx < ENTRIES_PER_L3_TABLE; idx++)
        if (IS_SW(l3[idx]) && FIELD_GET(PTE_TYPE, l3[idx]) == PTE_TABLE)
            free((void *)(l3[idx] & PTE_TARGET_MASK));
    free(l3);
}

static void hv_pt_map_l2(u64 from, u64 to, u64 size, u64 incr)
{
    assert((from & MASK(VADDR_L2_OFFSET_BITS)) == 0);
    assert(IS_SW(to) || (to & PTE_TARGET_MASK & MASK(VADDR_L2_OFFSET_BITS)) == 0);
    assert((size & MASK(VADDR_L2_OFFSET_BITS)) == 0);

    to |= FIELD_PREP(PTE_TYPE, PTE_BLOCK);

    for (; size; size -= BIT(VADDR_L2_OFFSET_BITS)) {
        u64 *l2 = hv_pt_get_l2(from);
        u64 idx = (from >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS);

        if (L2_IS_TABLE(l2[idx]))
            hv_pt_free_l3((u64 *)(l2[idx] & PTE_TARGET_MASK));

        l2[idx] = to;
        from += BIT(VADDR_L2_OFFSET_BITS);
        to += incr * BIT(VADDR_L2_OFFSET_BITS);
    }
}

static u64 *hv_pt_get_l3(u64 from)
{
    u64 *l2 = hv_pt_get_l2(from);
    u64 l2idx = (from >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS);
    u64 l2d = l2[l2idx];

    if (L2_IS_TABLE(l2d))
        return (u64 *)(l2d & PTE_TARGET_MASK);

    u64 *l3 = (u64 *)memalign(PAGE_SIZE, ENTRIES_PER_L3_TABLE * sizeof(u64));
    if (l2d) {
        u64 incr = 0;
        u64 l3d = l2d;
        if (IS_HW(l2d)) {
            l3d &= ~PTE_TYPE;
            l3d |= FIELD_PREP(PTE_TYPE, PTE_PAGE);
            incr = BIT(VADDR_L3_OFFSET_BITS);
        } else if (IS_SW(l2d) && FIELD_GET(SPTE_TYPE, l3d) == SPTE_MAP) {
            incr = BIT(VADDR_L3_OFFSET_BITS);
        }
        for (u64 idx = 0; idx < ENTRIES_PER_L3_TABLE; idx++, l3d += incr)
            l3[idx] = l3d;
    } else {
        memset64(l3, 0, ENTRIES_PER_L3_TABLE * sizeof(u64));
    }

    l2d = ((u64)l3) | FIELD_PREP(PTE_TYPE, PTE_TABLE) | PTE_VALID;
    l2[l2idx] = l2d;
    return l3;
}

/* Replace the L2 block holding addr with an equivalent L3 table (no-op if already split). */
void hv_pt_split_block(u64 addr)
{
    hv_pt_get_l3(addr & ~MASK(VADDR_L2_OFFSET_BITS));
}

static void hv_pt_map_l3(u64 from, u64 to, u64 size, u64 incr)
{
    assert((from & MASK(VADDR_L3_OFFSET_BITS)) == 0);
    assert(IS_SW(to) || (to & PTE_TARGET_MASK & MASK(VADDR_L3_OFFSET_BITS)) == 0);
    assert((size & MASK(VADDR_L3_OFFSET_BITS)) == 0);

    if (IS_HW(to))
        to |= FIELD_PREP(PTE_TYPE, PTE_PAGE);
    else
        to |= FIELD_PREP(PTE_TYPE, PTE_BLOCK);

    for (; size; size -= BIT(VADDR_L3_OFFSET_BITS)) {
        u64 idx = (from >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);
        u64 *l3 = hv_pt_get_l3(from);

        if (L3_IS_TABLE(l3[idx]))
            free((void *)(l3[idx] & PTE_TARGET_MASK));

        l3[idx] = to;
        from += BIT(VADDR_L3_OFFSET_BITS);
        to += incr * BIT(VADDR_L3_OFFSET_BITS);
    }
}

static u64 *hv_pt_get_l4(u64 from)
{
    u64 *l3 = hv_pt_get_l3(from);
    u64 l3idx = (from >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);
    u64 l3d = l3[l3idx];

    if (L3_IS_TABLE(l3d)) {
        return (u64 *)(l3d & PTE_TARGET_MASK);
    }

    if (IS_HW(l3d)) {
        assert(FIELD_GET(PTE_TYPE, l3d) == PTE_PAGE);
        l3d &= PTE_TARGET_MASK;
        l3d |= FIELD_PREP(PTE_TYPE, PTE_BLOCK) | FIELD_PREP(SPTE_TYPE, SPTE_MAP);
    }

    u64 *l4 = (u64 *)memalign(PAGE_SIZE, ENTRIES_PER_L4_TABLE * sizeof(u64));
    if (l3d) {
        u64 incr = 0;
        u64 l4d = l3d;
        l4d &= ~PTE_TYPE;
        l4d |= FIELD_PREP(PTE_TYPE, PTE_PAGE);
        if (FIELD_GET(SPTE_TYPE, l4d) == SPTE_MAP)
            incr = BIT(VADDR_L4_OFFSET_BITS);
        for (u64 idx = 0; idx < ENTRIES_PER_L4_TABLE; idx++, l4d += incr)
            l4[idx] = l4d;
    } else {
        memset64(l4, 0, ENTRIES_PER_L4_TABLE * sizeof(u64));
    }

    l3d = ((u64)l4) | FIELD_PREP(PTE_TYPE, PTE_TABLE);
    l3[l3idx] = l3d;
    return l4;
}

static void hv_pt_map_l4(u64 from, u64 to, u64 size, u64 incr)
{
    assert((from & MASK(VADDR_L4_OFFSET_BITS)) == 0);
    assert((size & MASK(VADDR_L4_OFFSET_BITS)) == 0);

    assert(!IS_HW(to));

    if (IS_SW(to))
        to |= FIELD_PREP(PTE_TYPE, PTE_PAGE);

    for (; size; size -= BIT(VADDR_L4_OFFSET_BITS)) {
        u64 idx = (from >> VADDR_L4_OFFSET_BITS) & MASK(VADDR_L4_INDEX_BITS);
        u64 *l4 = hv_pt_get_l4(from);

        l4[idx] = to;
        from += BIT(VADDR_L4_OFFSET_BITS);
        to += incr * BIT(VADDR_L4_OFFSET_BITS);
    }
}

int hv_map(u64 from, u64 to, u64 size, u64 incr)
{
    u64 chunk;
    bool hw = IS_HW(to);

    if (from & MASK(VADDR_L4_OFFSET_BITS) || size & MASK(VADDR_L4_OFFSET_BITS))
        return -1;

    if (hw && (from & MASK(VADDR_L3_OFFSET_BITS) || size & MASK(VADDR_L3_OFFSET_BITS))) {
        printf("HV: cannot use L4 pages with HW mappings (0x%lx -> 0x%lx)\n", from, to);
        return -1;
    }

    // L4 mappings to boundary
    chunk = min(size, ALIGN_UP(from, BIT(VADDR_L3_OFFSET_BITS)) - from);
    if (chunk) {
        assert(!hw);
        hv_pt_map_l4(from, to, chunk, incr);
        from += chunk;
        to += incr * chunk;
        size -= chunk;
    }

    // L3 mappings to boundary
    u64 boundary = ALIGN_UP(from, MASK(VADDR_L2_OFFSET_BITS));
    // CPU CTRR doesn't like L2 mappings crossing CTRR boundaries!
    // Map everything below the aura base as L3
    if (boundary >= ram_base && boundary < (u64)_base)
        boundary = ALIGN_UP((u64)_base, MASK(VADDR_L2_OFFSET_BITS));
    chunk = ALIGN_DOWN(min(size, boundary - from), BIT(VADDR_L3_OFFSET_BITS));
    if (chunk) {
        hv_pt_map_l3(from, to, chunk, incr);
        from += chunk;
        to += incr * chunk;
        size -= chunk;
    }

    // L2 mappings
    chunk = ALIGN_DOWN(size, BIT(VADDR_L2_OFFSET_BITS));
    if (chunk && (!hw || (to & VADDR_L2_ALIGN_MASK) == 0)) {
        hv_pt_map_l2(from, to, chunk, incr);
        from += chunk;
        to += incr * chunk;
        size -= chunk;
    }

    // L3 mappings to end
    chunk = ALIGN_DOWN(size, BIT(VADDR_L3_OFFSET_BITS));
    if (chunk) {
        hv_pt_map_l3(from, to, chunk, incr);
        from += chunk;
        to += incr * chunk;
        size -= chunk;
    }

    // L4 mappings to end
    if (size) {
        assert(!hw);
        hv_pt_map_l4(from, to, size, incr);
    }

    return 0;
}

int hv_unmap(u64 from, u64 size)
{
    return hv_map(from, 0, size, 0);
}

int hv_map_hw(u64 from, u64 to, u64 size)
{
    return hv_map(from, to | PTE_ATTRIBUTES | PTE_VALID, size, 1);
}

int hv_map_hw_ngnre(u64 from, u64 to, u64 size)
{
    return hv_map(from, to | PTE_ATTRIBUTES_NGNRE | PTE_VALID, size, 1);
}

int hv_map_hw_ro(u64 from, u64 to, u64 size)
{
    return hv_map(from, to | PTE_ATTRIBUTES_RO | PTE_VALID, size, 1);
}

int hv_map_sw(u64 from, u64 to, u64 size)
{
    return hv_map(from, to | FIELD_PREP(SPTE_TYPE, SPTE_MAP), size, 1);
}

int hv_map_hook(u64 from, hv_hook_t *hook, u64 size)
{
    return hv_map(from, ((u64)hook) | FIELD_PREP(SPTE_TYPE, SPTE_HOOK), size, 0);
}

bool hv_pt_is_ram(u64 ipa)
{
    if (ipa >= BIT(vaddr_bits))
        return false;
    u64 *l2;
    if (vaddr_bits > 36) {
        u64 l1d = hv_Ltop[ipa >> VADDR_L1_OFFSET_BITS];
        if (!L1_IS_TABLE(l1d))
            return false;
        l2 = (u64 *)(l1d & PTE_TARGET_MASK);
    } else {
        l2 = hv_Ltop;
    }
    u64 l2d = l2[(ipa >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS)];
    if (!L2_IS_TABLE(l2d))
        return IS_HW(l2d);
    u64 l3d =
        ((u64 *)(l2d & PTE_TARGET_MASK))[(ipa >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS)];
    return IS_HW(l3d);
}

bool hv_pt_lookup_hw(u64 ipa, struct hv_pt_hw_info *out)
{
    out->pa = 0;
    out->span_size = 0;
    out->memattr = 0xfU;
    out->writable = false;
    out->is_hw = false;
    out->is_mapped = false;

    if (ipa >= BIT(vaddr_bits))
        return false;

    u64 *l2;
    if (vaddr_bits > 36) {
        u64 l1d = hv_Ltop[ipa >> VADDR_L1_OFFSET_BITS];
        if (!L1_IS_TABLE(l1d)) {
            out->is_mapped = (l1d != 0);
            return false;
        }
        l2 = (u64 *)(l1d & PTE_TARGET_MASK);
    } else {
        l2 = hv_Ltop;
    }

    u64 l2d = l2[(ipa >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS)];
    if (!L2_IS_TABLE(l2d)) {
        if (!l2d)
            return false;
        out->is_mapped = true;
        if (!IS_HW(l2d))
            return false;
        out->is_hw = true;
        out->span_size = BIT(VADDR_L2_OFFSET_BITS);
        out->pa = (l2d & PTE_TARGET_MASK) | (ipa & (VADDR_L2_ALIGN_MASK | VADDR_L3_ALIGN_MASK | 3ULL));
        out->writable = (l2d & PTE_S2AP_RW) == PTE_S2AP_RW;
        out->memattr = (u32)((l2d >> 2) & 0xfU);
        return true;
    }

    u64 l3d =
        ((u64 *)(l2d & PTE_TARGET_MASK))[(ipa >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS)];
    if (!L3_IS_TABLE(l3d)) {
        if (!l3d)
            return false;
        out->is_mapped = true;
        if (!IS_HW(l3d))
            return false;
        out->is_hw = true;
        out->span_size = BIT(VADDR_L3_OFFSET_BITS);
        out->pa = (l3d & PTE_TARGET_MASK) | (ipa & (VADDR_L3_ALIGN_MASK | 3ULL));
        out->writable = (l3d & PTE_S2AP_RW) == PTE_S2AP_RW;
        out->memattr = (u32)((l3d >> 2) & 0xfU);
        return true;
    }

    u64 l4d =
        ((u64 *)(l3d & PTE_TARGET_MASK))[(ipa >> VADDR_L4_OFFSET_BITS) & MASK(VADDR_L4_INDEX_BITS)];
    out->is_mapped = (l4d != 0);
    return false;
}

int hv_pt_set_writable(u64 ipa, bool writable)
{
    ipa &= ~MASK(VADDR_L3_OFFSET_BITS);

    u64 pte = hv_pt_walk(ipa);
    if (!IS_HW(pte)) {
        printf("HV: cannot reprotect non-HW IPA 0x%lx (pte 0x%lx)\n", ipa, pte);
        return -1;
    }

    // hv_pt_walk strips the lower attributes off HW leaves, so reapply the standard set; every
    // HW mapping is made with those anyway (memattr comes from stage 1).
    u64 attrs = (writable ? PTE_ATTRIBUTES : PTE_ATTRIBUTES_RO) | PTE_VALID;
    if (hv_map(ipa, (pte & PTE_TARGET_MASK) | attrs, PAGE_SIZE, 1) < 0)
        return -1;

    sysop("dsb ishst");
    sysop("tlbi vmalls12e1is");
    sysop("dsb ish");
    sysop("isb");
    return 0;
}

#ifdef AURA_WINDOWS
/*
 * Mark or unmark Execute-Never (XN[1:0] = 0b10 = BIT(54)) on all normal RW
 * guest RAM HW leaves (L2 32 MiB blocks and L3 16 KiB pages with pa >= ram_base).
 * Used by Software Virtual-EL2 (hv_sw_vel2.c) on non-FEAT_NV2 SoCs (T8103).
 */
void hv_pt_set_ram_xn(bool xn)
{
    u64 n1 = vaddr_bits > 36 ? BIT(vaddr_bits - VADDR_L1_OFFSET_BITS) : 1;

    for (u64 i1 = 0; i1 < n1; i1++) {
        u64 *l2 = hv_Ltop;
        if (vaddr_bits > 36) {
            u64 l1d = hv_Ltop[i1];
            if (!L1_IS_TABLE(l1d))
                continue;
            l2 = (u64 *)(l1d & PTE_TARGET_MASK);
        }
        for (u64 i2 = 0; i2 < ENTRIES_PER_L2_TABLE; i2++) {
            u64 l2d = l2[i2];
            if (!l2d)
                continue;
            if (!L2_IS_TABLE(l2d)) {
                if (IS_HW(l2d) && (l2d & PTE_TARGET_MASK) >= ram_base &&
                    (l2d & PTE_S2AP_RW) == PTE_S2AP_RW &&
                    ((l2d >> 2) & 0xfULL) == 0xfULL) {
                    u64 npte = (l2d & ~PTE_XN_MASK) | (xn ? PTE_XN_BOTH : 0ULL);
                    __atomic_store_n(&l2[i2], npte, __ATOMIC_RELEASE);
                }
                continue;
            }
            u64 *l3 = (u64 *)(l2d & PTE_TARGET_MASK);
            for (u64 i3 = 0; i3 < ENTRIES_PER_L3_TABLE; i3++) {
                u64 l3d = l3[i3];
                if (IS_HW(l3d) && (l3d & PTE_TARGET_MASK) >= ram_base &&
                    (l3d & PTE_S2AP_RW) == PTE_S2AP_RW &&
                    ((l3d >> 2) & 0xfULL) == 0xfULL) {
                    u64 npte = (l3d & ~PTE_XN_MASK) | (xn ? PTE_XN_BOTH : 0ULL);
                    __atomic_store_n(&l3[i3], npte, __ATOMIC_RELEASE);
                }
            }
        }
    }

    sysop("dsb ishst");
    sysop("tlbi vmalls12e1is");
    sysop("dsb ish");
    sysop("isb");
}

bool hv_pt_get_hw_leaf(u64 ipa, u64 *pte_out, bool *is_l2_out)
{
    if (ipa >= BIT(vaddr_bits))
        return false;
    u64 *l2 = hv_Ltop;
    if (vaddr_bits > 36) {
        u64 l1d = hv_Ltop[ipa >> VADDR_L1_OFFSET_BITS];
        if (!L1_IS_TABLE(l1d))
            return false;
        l2 = (u64 *)(l1d & PTE_TARGET_MASK);
    }
    u64 l2d = l2[(ipa >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS)];
    if (!L2_IS_TABLE(l2d)) {
        if (!IS_HW(l2d))
            return false;
        if (pte_out)
            *pte_out = l2d;
        if (is_l2_out)
            *is_l2_out = true;
        return true;
    }
    u64 l3d =
        ((u64 *)(l2d & PTE_TARGET_MASK))[(ipa >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS)];
    if (!IS_HW(l3d))
        return false;
    if (pte_out)
        *pte_out = l3d;
    if (is_l2_out)
        *is_l2_out = false;
    return true;
}

int hv_pt_remap_page_attrs(u64 ipa, u64 pa, bool readable, bool writable, bool executable,
                           bool flush_tlb)
{
    ipa &= ~MASK(VADDR_L3_OFFSET_BITS);
    pa &= PTE_TARGET_MASK;
    if (ipa >= BIT(vaddr_bits))
        return -1;

    u64 *l3 = hv_pt_get_l3(ipa);
    u64 idx = (ipa >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);
    if (!IS_HW(l3[idx]))
        return -1;

    u64 s2ap = writable ? PTE_S2AP_RW : (readable ? PTE_S2AP_RO : PTE_S2AP_NONE);
    u64 pte = pa | PTE_ACCESS | PTE_SH_NS | s2ap | PTE_MEMATTR_UNCHANGED |
              (executable ? 0ULL : PTE_XN_BOTH) | FIELD_PREP(PTE_TYPE, PTE_PAGE) | PTE_VALID;
    __atomic_store_n(&l3[idx], pte, __ATOMIC_RELEASE);

    if (flush_tlb) {
        sysop("dsb ishst");
        sysop("tlbi vmalls12e1is");
        sysop("dsb ish");
        sysop("isb");
    }
    return 0;
}

/*
 * Atomically restore a 16 KiB L3 page that was originally mapped with
 * hv_map_hw() (identity PA, default PTE_ATTRIBUTES) and later split into an L4
 * sub-page table for MMIO hooking back to a direct identity HW mapping.
 *
 * Callers must only use this on pages originally mapped via hv_map_hw()
 * (not hv_map_hw_ro() / hv_map_hw_ngnre() or custom stage-2 attributes, which
 * L4 SPTE_MAP entries do not preserve).
 *
 * Safe to invoke on unlocked fast paths:
 * - Walks L1/L2 read-only (never allocates or mutates upper page-table levels).
 * - Validates that every L4 sub-page entry is an untraced PTE_PAGE entry that
 *   is either an identity SPTE_MAP for its own word address or an SPTE_HOOK
 *   targeting expected_hook; if any unrelated hook, trace flag, non-identity
 *   mapping, or unmapped slot is present, refuses and returns -1 without
 *   modifying l3[idx].
 * - Does not free the superseded L4 sub-page table, so any AP concurrently in
 *   hv_pt_walk() completes safely without a use-after-free.
 */
int hv_pt_restore_hooked_hw_page(u64 ipa, hv_hook_t *expected_hook)
{
    ipa &= ~MASK(VADDR_L3_OFFSET_BITS);
    if (ipa >= BIT(vaddr_bits) || !expected_hook)
        return -1;

    u64 *l2 = hv_Ltop;
    if (vaddr_bits > 36) {
        u64 l1d = __atomic_load_n(&hv_Ltop[ipa >> VADDR_L1_OFFSET_BITS], __ATOMIC_ACQUIRE);
        if (!L1_IS_TABLE(l1d))
            return 0;
        l2 = (u64 *)(l1d & PTE_TARGET_MASK);
    }
    u64 l2d =
        __atomic_load_n(&l2[(ipa >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS)],
                        __ATOMIC_ACQUIRE);
    if (!L2_IS_TABLE(l2d))
        return 0;

    u64 *l3 = (u64 *)(l2d & PTE_TARGET_MASK);
    u64 idx = (ipa >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);
    u64 l3d = __atomic_load_n(&l3[idx], __ATOMIC_ACQUIRE);
    if (!L3_IS_TABLE(l3d))
        return 0;

    u64 *l4 = (u64 *)(l3d & PTE_TARGET_MASK);
    u64 hook_addr = (u64)expected_hook & PTE_TARGET_MASK_L4;
    for (u64 i = 0; i < ENTRIES_PER_L4_TABLE; i++) {
        u64 e = __atomic_load_n(&l4[i], __ATOMIC_ACQUIRE);
        if (!IS_SW(e) || FIELD_GET(PTE_TYPE, e) != PTE_PAGE ||
            (e & (SPTE_TRACE_READ | SPTE_TRACE_WRITE | SPTE_TRACE_UNBUF)))
            return -1;
        u64 stype = FIELD_GET(SPTE_TYPE, e);
        if (stype == SPTE_MAP) {
            if ((e & PTE_TARGET_MASK_L4) != ipa + (i << VADDR_L4_OFFSET_BITS))
                return -1;
        } else if (stype == SPTE_HOOK) {
            if ((e & PTE_TARGET_MASK_L4) != hook_addr)
                return -1;
        } else {
            return -1;
        }
    }

    u64 pte = ipa | PTE_ATTRIBUTES | FIELD_PREP(PTE_TYPE, PTE_PAGE) | PTE_VALID;
    __atomic_store_n(&l3[idx], pte, __ATOMIC_RELEASE);
    sysop("dsb ishst");
    sysop("tlbi vmalls12e1is");
    sysop("dsb ish");
    sysop("isb");
    return 0;
}

static u64 *hv_nonvm_Ltop;

static u64 *hv_pt_clone_l2_nonvm(u64 *src_l2)
{
    u64 *dst_l2 = memalign(PAGE_SIZE, PAGE_SIZE);
    if (!dst_l2)
        panic("HV SW-VEL2: failed to allocate nonvm L2 table\n");

    for (u64 i2 = 0; i2 < ENTRIES_PER_L2_TABLE; i2++) {
        u64 l2d = src_l2[i2];
        if (!l2d) {
            dst_l2[i2] = 0;
            continue;
        }
        if (!L2_IS_TABLE(l2d)) {
            if (IS_HW(l2d) && (l2d & PTE_TARGET_MASK) >= ram_base &&
                (l2d & PTE_S2AP_RW) == PTE_S2AP_RW && ((l2d >> 2) & 0xfULL) == 0xfULL)
                dst_l2[i2] = l2d & ~PTE_XN_MASK;
            else
                dst_l2[i2] = l2d;
            continue;
        }

        u64 *src_l3 = (u64 *)(l2d & PTE_TARGET_MASK);
        bool has_ram = false;
        for (u64 i3 = 0; i3 < ENTRIES_PER_L3_TABLE; i3++) {
            u64 l3d = src_l3[i3];
            if (IS_HW(l3d) && (l3d & PTE_TARGET_MASK) >= ram_base &&
                ((l3d >> 2) & 0xfULL) == 0xfULL) {
                has_ram = true;
                break;
            }
        }
        if (!has_ram) {
            /* Pure MMIO / hook L3 table: share directly with hv_Ltop. */
            dst_l2[i2] = l2d;
            continue;
        }

        u64 *dst_l3 = memalign(PAGE_SIZE, PAGE_SIZE);
        if (!dst_l3)
            panic("HV SW-VEL2: failed to allocate nonvm L3 table\n");
        for (u64 i3 = 0; i3 < ENTRIES_PER_L3_TABLE; i3++) {
            u64 l3d = src_l3[i3];
            if (IS_HW(l3d) && (l3d & PTE_TARGET_MASK) >= ram_base &&
                (l3d & PTE_S2AP_RW) == PTE_S2AP_RW && ((l3d >> 2) & 0xfULL) == 0xfULL)
                dst_l3[i3] = l3d & ~PTE_XN_MASK;
            else
                dst_l3[i3] = l3d;
        }
        dst_l2[i2] = (l2d & ~PTE_TARGET_MASK) | ((u64)dst_l3 & PTE_TARGET_MASK);
    }

    return dst_l2;
}

/*
 * Build a shadow-free L0 Stage-2 root (VMID 255) for non-VM EL1 child drops
 * (e.g. bootmgfw/winload/ntoskrnl with V_HCR.VM=0). Shares all MMIO hook L3
 * tables with hv_Ltop while mapping guest RAM directly to orig_pa with XN=0.
 */
u64 hv_pt_build_nonvm_vttbr(void)
{
    if (!hv_nonvm_Ltop) {
        if (vaddr_bits > 36) {
            u64 n1 = BIT(vaddr_bits - VADDR_L1_OFFSET_BITS);
            u64 *dst_l1 = memalign(PAGE_SIZE, PAGE_SIZE);
            if (!dst_l1)
                panic("HV SW-VEL2: failed to allocate nonvm L1 table\n");
            memset(dst_l1, 0, PAGE_SIZE);
            for (u64 i1 = 0; i1 < n1; i1++) {
                u64 l1d = hv_Ltop[i1];
                if (!l1d)
                    continue;
                if (!L1_IS_TABLE(l1d)) {
                    dst_l1[i1] = l1d;
                    continue;
                }
                u64 *dst_l2 = hv_pt_clone_l2_nonvm((u64 *)(l1d & PTE_TARGET_MASK));
                dst_l1[i1] = (l1d & ~PTE_TARGET_MASK) | ((u64)dst_l2 & PTE_TARGET_MASK);
            }
            hv_nonvm_Ltop = dst_l1;
        } else {
            hv_nonvm_Ltop = hv_pt_clone_l2_nonvm(hv_Ltop);
        }
        sysop("dsb ishst");
    }

    return (255ULL << 48) | ((u64)hv_nonvm_Ltop & PTE_TARGET_MASK);
}

int hv_pt_nonvm_set_page_ro(u64 ipa, bool ro, bool flush_tlb)
{
    if (!hv_nonvm_Ltop || ipa >= BIT(vaddr_bits))
        return -1;

    ipa &= ~MASK(VADDR_L3_OFFSET_BITS);
    u64 *l2 = hv_nonvm_Ltop;
    if (vaddr_bits > 36) {
        u64 l1d = hv_nonvm_Ltop[ipa >> VADDR_L1_OFFSET_BITS];
        if (!L1_IS_TABLE(l1d))
            return -1;
        l2 = (u64 *)(l1d & PTE_TARGET_MASK);
    }

    u64 i2 = (ipa >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS);
    u64 l2d = l2[i2];
    if (!l2d)
        return -1;

    if (!L2_IS_TABLE(l2d)) {
        if (!IS_HW(l2d))
            return -1;
        if (!ro)
            return 0; /* already RWX block */
        u64 *l3 = memalign(PAGE_SIZE, PAGE_SIZE);
        if (!l3)
            panic("HV SW-VEL2: failed to split nonvm L2 block\n");
        u64 base_pa = l2d & PTE_TARGET_MASK;
        u64 attr = (l2d & ~(PTE_TARGET_MASK | PTE_TYPE | PTE_XN_MASK)) |
                   FIELD_PREP(PTE_TYPE, PTE_PAGE) | PTE_VALID;
        for (u64 i3 = 0; i3 < ENTRIES_PER_L3_TABLE; i3++)
            l3[i3] = (base_pa + (i3 << VADDR_L3_OFFSET_BITS)) | attr;
        sysop("dsb ishst");
        l2d = ((u64)l3 & PTE_TARGET_MASK) | FIELD_PREP(PTE_TYPE, PTE_TABLE) | PTE_VALID;
        __atomic_store_n(&l2[i2], l2d, __ATOMIC_RELEASE);
    }

    u64 *l3 = (u64 *)(l2d & PTE_TARGET_MASK);
    u64 i3 = (ipa >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);
    u64 l3d = l3[i3];
    if (!IS_HW(l3d))
        return -1;

    u64 npte = (l3d & ~(PTE_S2AP_RW | PTE_XN_MASK)) | (ro ? PTE_S2AP_RO : PTE_S2AP_RW);
    __atomic_store_n(&l3[i3], npte, __ATOMIC_RELEASE);

    if (flush_tlb) {
        sysop("dsb ishst");
        sysop("tlbi vmalls12e1is");
        sysop("dsb ish");
        sysop("isb");
    }
    return 0;
}

bool hv_pt_nonvm_is_writable(u64 ipa)
{
    if (!hv_nonvm_Ltop || ipa >= BIT(vaddr_bits))
        return false;

    u64 *l2 = hv_nonvm_Ltop;
    if (vaddr_bits > 36) {
        u64 l1d = hv_nonvm_Ltop[ipa >> VADDR_L1_OFFSET_BITS];
        if (!L1_IS_TABLE(l1d))
            return false;
        l2 = (u64 *)(l1d & PTE_TARGET_MASK);
    }

    u64 l2d = l2[(ipa >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS)];
    if (!L2_IS_TABLE(l2d))
        return IS_HW(l2d) && (l2d & PTE_S2AP_RW) == PTE_S2AP_RW;

    u64 l3d =
        ((u64 *)(l2d & PTE_TARGET_MASK))[(ipa >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS)];
    return IS_HW(l3d) && (l3d & PTE_S2AP_RW) == PTE_S2AP_RW;
}
#endif

u64 hv_translate(u64 addr, bool s1, bool w, u64 *par_out)
{
    return hv_translate_el(addr, s1, w, FIELD_GET(SPSR_M, hv_get_spsr()) >> 2, par_out);
}

/*
 * hv_translate() with the translation regime named by the caller: el 0 walks with EL0
 * permissions (AT S1E0* / S12E0*), anything else with EL1's.  hv_translate() takes it from
 * the EL the guest trapped from, which is right for a guest-supplied address and wrong for a
 * kernel VA read while the guest happened to be in EL0 (an EL0 walk of a TTBR1 VA fails).
 */
u64 hv_translate_el(u64 addr, bool s1, bool w, u64 el, u64 *par_out)
{
    if (!(mrs(SCTLR_EL12) & SCTLR_M)) {
#ifdef AURA_WINDOWS
        if (!s1 && hv_nv2_cpu_in_vm()) {
            u64 sw_out = 0;
            if (hv_nv2_translate_l2_va_sw(addr, false, w, (int)el, &sw_out)) {
                if (par_out)
                    *par_out = sw_out & PAR_PA;
                return sw_out;
            }
            if (par_out)
                *par_out = PAR_F;
            return 0;
        }
#endif
        return addr; // MMU off (identity-mapped L1 or Stage-1-only request)
    }

    u64 save = mrs(PAR_EL1);

    if (w) {
        if (s1) {
            if (el == 0)
                asm("at s1e0w, %0" : : "r"(addr));
            else
                asm("at s1e1w, %0" : : "r"(addr));
        } else {
            if (el == 0)
                asm("at s12e0w, %0" : : "r"(addr));
            else
                asm("at s12e1w, %0" : : "r"(addr));
        }
    } else {
        if (s1) {
            if (el == 0)
                asm("at s1e0r, %0" : : "r"(addr));
            else
                asm("at s1e1r, %0" : : "r"(addr));
        } else {
            if (el == 0)
                asm("at s12e0r, %0" : : "r"(addr));
            else
                asm("at s12e1r, %0" : : "r"(addr));
        }
    }

    sysop("isb");
    u64 par = mrs(PAR_EL1);
    if (par_out)
        *par_out = par;
    msr(PAR_EL1, save);

    if (par & PAR_F) {
#ifdef AURA_WINDOWS
        if (hv_nv2_cpu_in_vm()) {
            u64 sw_out = 0;
            if (hv_nv2_translate_l2_va_sw(addr, s1, w, el, &sw_out)) {
                if (par_out)
                    *par_out = sw_out & PAR_PA;
                return sw_out;
            }
        }
#endif
        dprintf("hv_translate(0x%lx, %d, %d): fault 0x%lx\n", addr, s1, w, par);
        return 0; // fault
    } else {
        return (par & PAR_PA) | (addr & 0xfff);
    }
}

u64 hv_pt_walk(u64 addr)
{
    dprintf("hv_pt_walk(0x%lx)\n", addr);

    u64 idx = addr >> VADDR_L1_OFFSET_BITS;
    u64 *l2;
    if (vaddr_bits > 36) {
        assert(idx < ENTRIES_PER_L1_TABLE);

        u64 l1d = hv_Ltop[idx];

        dprintf("  l1d = 0x%lx\n", l1d);

        if (!L1_IS_TABLE(l1d)) {
            dprintf("  result: 0x%lx\n", l1d);
            return l1d;
        }
        l2 = (u64 *)(l1d & PTE_TARGET_MASK);
    } else {
        assert(idx == 0);
        l2 = hv_Ltop;
    }

    idx = (addr >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS);
    u64 l2d = l2[idx];
    dprintf("  l2d = 0x%lx\n", l2d);

    if (!L2_IS_TABLE(l2d)) {
        if (L2_IS_SW_BLOCK(l2d))
            l2d += addr & (VADDR_L2_ALIGN_MASK | VADDR_L3_ALIGN_MASK);
        if (L2_IS_HW_BLOCK(l2d)) {
            l2d &= ~PTE_LOWER_ATTRIBUTES;
            l2d |= addr & (VADDR_L2_ALIGN_MASK | VADDR_L3_ALIGN_MASK);
        }

        dprintf("  result: 0x%lx\n", l2d);
        return l2d;
    }

    idx = (addr >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);
    u64 l3d = __atomic_load_n(&((u64 *)(l2d & PTE_TARGET_MASK))[idx], __ATOMIC_ACQUIRE);
    dprintf("  l3d = 0x%lx\n", l3d);

    if (!L3_IS_TABLE(l3d)) {
        if (L3_IS_SW_BLOCK(l3d))
            l3d += addr & VADDR_L3_ALIGN_MASK;
        if (L3_IS_HW_BLOCK(l3d)) {
            l3d &= ~PTE_LOWER_ATTRIBUTES;
            l3d |= addr & VADDR_L3_ALIGN_MASK;
        }
        dprintf("  result: 0x%lx\n", l3d);
        return l3d;
    }

    idx = (addr >> VADDR_L4_OFFSET_BITS) & MASK(VADDR_L4_INDEX_BITS);
    dprintf("  l4 idx = 0x%lx\n", idx);
    u64 l4d = ((u64 *)(l3d & PTE_TARGET_MASK))[idx];
    dprintf("  l4d = 0x%lx\n", l4d);
    return l4d;
}

#define CHECK_RN                                                                                   \
    if (Rn == 31)                                                                                  \
    return false
#define DECODE_OK                                                                                  \
    if (!val)                                                                                      \
    return true

#define EXT(n, b) (((s32)(((u32)(n)) << (32 - (b)))) >> (32 - (b)))

union simd_reg {
    u64 d[2];
    u32 s[4];
    u16 h[8];
    u8 b[16];
};

static bool emulate_load(struct exc_info *ctx, u32 insn, u64 *val, u64 *width, u64 *vaddr)
{
    u64 Rt = insn & 0x1f;
    u64 Rn = (insn >> 5) & 0x1f;
    u64 uimm12 = (insn >> 10) & 0xfff;
    u64 imm9 = EXT((insn >> 12) & 0x1ff, 9);
    u64 imm7 = EXT((insn >> 15) & 0x7f, 7);
    u64 *regs = ctx->regs;

    union simd_reg simd[32];

    *width = insn >> 30;

    if (val)
        dprintf("emulate_load(%p, 0x%08x, 0x%08lx, %ld\n", regs, insn, *val, *width);

    if ((insn & 0x3fe00400) == 0x38400400) {
        // LDRx (immediate) Pre/Post-index
        CHECK_RN;
        DECODE_OK;
        regs[Rn] += imm9;
        regs[Rt] = *val;
    } else if ((insn & 0x3fc00000) == 0x39400000) {
        // LDRx (immediate) Unsigned offset
        DECODE_OK;
        regs[Rt] = *val;
    } else if ((insn & 0x3fa00400) == 0x38800400) {
        // LDRSx (immediate) Pre/Post-index
        CHECK_RN;
        DECODE_OK;
        regs[Rn] += imm9;
        regs[Rt] = (s64)EXT(*val, 8 << *width);
        if (insn & (1 << 22))
            regs[Rt] &= 0xffffffff;
    } else if ((insn & 0x3fa00000) == 0x39800000) {
        // LDRSx (immediate) Unsigned offset
        DECODE_OK;
        regs[Rt] = (s64)EXT(*val, 8 << *width);
        if (insn & (1 << 22))
            regs[Rt] &= 0xffffffff;
    } else if ((insn & 0x3fe04c00) == 0x38604800) {
        // LDRx (register)
        DECODE_OK;
        regs[Rt] = *val;
    } else if ((insn & 0x3fa04c00) == 0x38a04800) {
        // LDRSx (register)
        DECODE_OK;
        regs[Rt] = (s64)EXT(*val, 8 << *width);
        if (insn & (1 << 22))
            regs[Rt] &= 0xffffffff;
    } else if ((insn & 0x3fe00c00) == 0x38400000) {
        // LDURx (unscaled)
        DECODE_OK;
        regs[Rt] = *val;
    } else if ((insn & 0x3fa00c00) == 0x38a00000) {
        // LDURSx (unscaled)
        DECODE_OK;
        regs[Rt] = (s64)EXT(*val, (8 << *width));
        if (insn & (1 << 22))
            regs[Rt] &= 0xffffffff;
    } else if ((insn & 0xfec00000) == 0x28400000) {
        // LD[N]P (Signed offset, 32-bit)
        *width = 3;
        *vaddr = regs[Rn] + (imm7 * 4);
        DECODE_OK;
        u64 Rt2 = (insn >> 10) & 0x1f;
        regs[Rt] = val[0] & 0xffffffff;
        regs[Rt2] = val[0] >> 32;
    } else if ((insn & 0xfec00000) == 0xa8400000) {
        // LD[N]P (Signed offset, 64-bit)
        *width = 4;
        *vaddr = regs[Rn] + (imm7 * 8);
        DECODE_OK;
        u64 Rt2 = (insn >> 10) & 0x1f;
        regs[Rt] = val[0];
        regs[Rt2] = val[1];
    } else if ((insn & 0xfec00000) == 0xa8c00000) {
        // LDP (pre/post-increment, 64-bit)
        *width = 4;
        *vaddr = regs[Rn] + ((insn & BIT(24)) ? (imm7 * 8) : 0);
        DECODE_OK;
        regs[Rn] += imm7 * 8;
        u64 Rt2 = (insn >> 10) & 0x1f;
        regs[Rt] = val[0];
        regs[Rt2] = val[1];
    } else if ((insn & 0xfec00000) == 0xac400000) {
        // LD[N]P (SIMD&FP, 128-bit) Signed offset
        *width = 5;
        *vaddr = regs[Rn] + (imm7 * 16);
        DECODE_OK;
        u64 Rt2 = (insn >> 10) & 0x1f;
        get_simd_state(simd);
        simd[Rt].d[0] = val[0];
        simd[Rt].d[1] = val[1];
        simd[Rt2].d[0] = val[2];
        simd[Rt2].d[1] = val[3];
        put_simd_state(simd);
    } else if ((insn & 0x3fc00000) == 0x3d400000) {
        // LDR (immediate, SIMD&FP) Unsigned offset
        *vaddr = regs[Rn] + (uimm12 << *width);
        DECODE_OK;
        get_simd_state(simd);
        simd[Rt].d[0] = val[0];
        simd[Rt].d[1] = 0;
        put_simd_state(simd);
    } else if ((insn & 0x3fe00c00) == 0x3c400000) {
        // LDURx (unscaled, SIMD&FP)
        *vaddr = regs[Rn] + imm9;
        DECODE_OK;
        get_simd_state(simd);
        simd[Rt].d[0] = val[0];
        simd[Rt].d[1] = val[1];
        put_simd_state(simd);
    } else if ((insn & 0xffc00000) == 0x3dc00000) {
        // LDR (immediate, SIMD&FP) Unsigned offset, 128-bit
        *width = 4;
        *vaddr = regs[Rn] + (uimm12 << *width);
        DECODE_OK;
        get_simd_state(simd);
        simd[Rt].d[0] = val[0];
        simd[Rt].d[1] = val[1];
        put_simd_state(simd);
    } else if ((insn & 0xffe00c00) == 0x3cc00000) {
        // LDURx (unscaled, SIMD&FP, 128-bit)
        *width = 4;
        *vaddr = regs[Rn] + imm9;
        DECODE_OK;
        get_simd_state(simd);
        simd[Rt].d[0] = val[0];
        simd[Rt].d[1] = val[1];
        put_simd_state(simd);
    } else if ((insn & 0x3fe00400) == 0x3c400400) {
        // LDR (immediate, SIMD&FP) Pre/Post-index
        CHECK_RN;
        DECODE_OK;
        regs[Rn] += imm9;
        get_simd_state(simd);
        simd[Rt].d[0] = val[0];
        simd[Rt].d[1] = 0;
        put_simd_state(simd);
    } else if ((insn & 0xffe00400) == 0x3cc00400) {
        // LDR (immediate, SIMD&FP) Pre/Post-index, 128-bit
        *width = 4;
        CHECK_RN;
        DECODE_OK;
        regs[Rn] += imm9;
        get_simd_state(simd);
        simd[Rt].d[0] = val[0];
        simd[Rt].d[1] = val[1];
        put_simd_state(simd);
    } else if ((insn & 0x3fe04c00) == 0x3c604800) {
        // LDR (register, SIMD&FP)
        DECODE_OK;
        get_simd_state(simd);
        simd[Rt].d[0] = val[0];
        simd[Rt].d[1] = 0;
        put_simd_state(simd);
    } else if ((insn & 0xffe04c00) == 0x3ce04800) {
        // LDR (register, SIMD&FP), 128-bit
        *width = 4;
        DECODE_OK;
        get_simd_state(simd);
        simd[Rt].d[0] = val[0];
        simd[Rt].d[1] = val[1];
        put_simd_state(simd);
    } else if ((insn & 0xbffffc00) == 0x0d408400) {
        // LD1 (single structure) No offset, 64-bit
        *width = 3;
        DECODE_OK;
        u64 index = (insn >> 30) & 1;
        get_simd_state(simd);
        simd[Rt].d[index] = val[0];
        put_simd_state(simd);
    } else if ((insn & 0x3ffffc00) == 0x08dffc00) {
        // LDAR*
        DECODE_OK;
        regs[Rt] = *val;
    } else {
        return false;
    }
    return true;
}

static bool emulate_store(struct exc_info *ctx, u32 insn, u64 *val, u64 *width, u64 *vaddr)
{
    u64 Rt = insn & 0x1f;
    u64 Rn = (insn >> 5) & 0x1f;
    u64 imm9 = EXT((insn >> 12) & 0x1ff, 9);
    u64 imm7 = EXT((insn >> 15) & 0x7f, 7);
    u64 *regs = ctx->regs;

    union simd_reg simd[32];

    *width = insn >> 30;

    dprintf("emulate_store(%p, 0x%08x, ..., %ld) = ", regs, insn, *width);

    regs[31] = 0;

    u64 mask = 0xffffffffffffffffUL;

    if (*width < 3)
        mask = (1UL << (8 << *width)) - 1;

    if ((insn & 0x3fe00400) == 0x38000400) {
        // STRx (immediate) Pre/Post-index
        CHECK_RN;
        regs[Rn] += imm9;
        *val = regs[Rt] & mask;
    } else if ((insn & 0x3fc00000) == 0x39000000) {
        // STRx (immediate) Unsigned offset
        *val = regs[Rt] & mask;
    } else if ((insn & 0x3fe04c00) == 0x38204800) {
        // STRx (register)
        *val = regs[Rt] & mask;
    } else if ((insn & 0xfec00000) == 0x28000000) {
        // ST[N]P (Signed offset, 32-bit)
        *vaddr = regs[Rn] + (imm7 * 4);
        u64 Rt2 = (insn >> 10) & 0x1f;
        val[0] = (regs[Rt] & 0xffffffff) | (regs[Rt2] << 32);
        *width = 3;
    } else if ((insn & 0xfec00000) == 0xa8000000) {
        // ST[N]P (Signed offset, 64-bit)
        *vaddr = regs[Rn] + (imm7 * 8);
        u64 Rt2 = (insn >> 10) & 0x1f;
        val[0] = regs[Rt];
        val[1] = regs[Rt2];
        *width = 4;
    } else if ((insn & 0xfec00000) == 0xa8800000) {
        // ST[N]P (immediate, 64-bit, pre/post-index)
        CHECK_RN;
        *vaddr = regs[Rn] + ((insn & BIT(24)) ? (imm7 * 8) : 0);
        regs[Rn] += (imm7 * 8);
        u64 Rt2 = (insn >> 10) & 0x1f;
        val[0] = regs[Rt];
        val[1] = regs[Rt2];
        *width = 4;
    } else if ((insn & 0x3fc00000) == 0x3d000000) {
        // STR (immediate, SIMD&FP) Unsigned offset, 8..64-bit
        get_simd_state(simd);
        *val = simd[Rt].d[0];
    } else if ((insn & 0x3fe04c00) == 0x3c204800) {
        // STR (register, SIMD&FP) 8..64-bit
        get_simd_state(simd);
        *val = simd[Rt].d[0];
    } else if ((insn & 0xffe04c00) == 0x3ca04800) {
        // STR (register, SIMD&FP) 128-bit
        get_simd_state(simd);
        val[0] = simd[Rt].d[0];
        val[1] = simd[Rt].d[1];
        *width = 4;
    } else if ((insn & 0xffc00000) == 0x3d800000) {
        // STR (immediate, SIMD&FP) Unsigned offset, 128-bit
        get_simd_state(simd);
        val[0] = simd[Rt].d[0];
        val[1] = simd[Rt].d[1];
        *width = 4;
    } else if ((insn & 0xffe00000) == 0xbc000000) {
        // STUR (immediate, SIMD&FP) 32-bit
        get_simd_state(simd);
        val[0] = simd[Rt].s[0];
        *width = 2;
    } else if ((insn & 0xffe00000) == 0xfc000000) {
        // STUR (immediate, SIMD&FP) 64-bit
        get_simd_state(simd);
        val[0] = simd[Rt].d[0];
        *width = 3;
    } else if ((insn & 0xffe00000) == 0x3c800000) {
        // STUR (immediate, SIMD&FP) 128-bit
        get_simd_state(simd);
        val[0] = simd[Rt].d[0];
        val[1] = simd[Rt].d[1];
        *width = 4;
    } else if ((insn & 0xffc00000) == 0x2d000000) {
        // STP (SIMD&FP, 128-bit) Signed offset
        *vaddr = regs[Rn] + (imm7 * 4);
        u64 Rt2 = (insn >> 10) & 0x1f;
        get_simd_state(simd);
        val[0] = simd[Rt].s[0] | (((u64)simd[Rt2].s[0]) << 32);
        *width = 3;
    } else if ((insn & 0xffc00000) == 0xad000000) {
        // STP (SIMD&FP, 128-bit) Signed offset
        *vaddr = regs[Rn] + (imm7 * 16);
        u64 Rt2 = (insn >> 10) & 0x1f;
        get_simd_state(simd);
        val[0] = simd[Rt].d[0];
        val[1] = simd[Rt].d[1];
        val[2] = simd[Rt2].d[0];
        val[3] = simd[Rt2].d[1];
        *width = 5;
    } else if ((insn & 0x3fe00c00) == 0x38000000) {
        // STURx (unscaled)
        *val = regs[Rt] & mask;
    } else if ((insn & 0xffffffe0) == 0xd50b7420) {
        // DC ZVA
        *vaddr = regs[Rt];
        memset(val, 0, CACHE_LINE_SIZE);
        *width = CACHE_LINE_LOG2;
    } else if ((insn & 0x3ffffc00) == 0x089ffc00) {
        // STL  qR*
        *val = regs[Rt] & mask;
    } else {
        return false;
    }

    dprintf("0x%lx\n", *width);

    return true;
}

static void emit_mmiotrace(u64 pc, u64 addr, u64 *data, u64 width, u64 flags, bool sync)
{
    struct hv_evt_mmiotrace evt = {
        .flags = flags | FIELD_PREP(MMIO_EVT_CPU, smp_id()),
        .pc = pc,
        .addr = addr,
    };

    if (width > 3)
        evt.flags |= FIELD_PREP(MMIO_EVT_WIDTH, 3) | MMIO_EVT_MULTI;
    else
        evt.flags |= FIELD_PREP(MMIO_EVT_WIDTH, width);

    for (int i = 0; i < (1 << width); i += 8) {
        evt.data = *data++;
        hv_wdt_suspend();
        uartproxy_send_event(EVT_MMIOTRACE, &evt, sizeof(evt));
        if (sync) {
            iodev_flush(uartproxy_iodev);
        }
        hv_wdt_resume();
        evt.addr += 8;
    }
}

bool hv_pa_write(struct exc_info *ctx, u64 addr, u64 *val, int width)
{
    sysop("dsb sy");
    exc_count = 0;
    exc_guard = GUARD_SKIP;
    switch (width) {
        case 0:
            write8(addr, val[0]);
            break;
        case 1:
            write16(addr, val[0]);
            break;
        case 2:
            write32(addr, val[0]);
            break;
        case 3:
            write64(addr, val[0]);
            break;
        case 4:
        case 5:
        case 6:
            for (u64 i = 0; i < (1UL << (width - 3)); i++)
                write64(addr + 8 * i, val[i]);
            break;
        default:
            dprintf("HV: unsupported write width %d\n", width);
            exc_guard = GUARD_OFF;
            return false;
    }
    // Make sure we catch SErrors here
    sysop("dsb sy");
    sysop("isb");
    exc_guard = GUARD_OFF;
    if (exc_count) {
        printf("HV: Exception during write to 0x%lx (width: %d)\n", addr, width);
        // Update exception info with "real" cause
        ctx->esr = hv_get_esr();
        ctx->far = hv_get_far();
        return false;
    }
    return true;
}

bool hv_pa_read(struct exc_info *ctx, u64 addr, u64 *val, int width)
{
    sysop("dsb sy");
    exc_count = 0;
    exc_guard = GUARD_SKIP;
    switch (width) {
        case 0:
            val[0] = read8(addr);
            break;
        case 1:
            val[0] = read16(addr);
            break;
        case 2:
            val[0] = read32(addr);
            break;
        case 3:
            val[0] = read64(addr);
            break;
        case 4:
            val[0] = read64(addr);
            val[1] = read64(addr + 8);
            break;
        case 5:
            val[0] = read64(addr);
            val[1] = read64(addr + 8);
            val[2] = read64(addr + 16);
            val[3] = read64(addr + 24);
            break;
        default:
            dprintf("HV: unsupported read width %d\n", width);
            exc_guard = GUARD_OFF;
            return false;
    }
    sysop("dsb sy");
    exc_guard = GUARD_OFF;
    if (exc_count) {
        dprintf("HV: Exception during read from 0x%lx (width: %d)\n", addr, width);
        // Update exception info with "real" cause
        ctx->esr = hv_get_esr();
        ctx->far = hv_get_far();
        return false;
    }
    return true;
}

bool hv_pa_rw(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    if (write)
        return hv_pa_write(ctx, addr, val, width);
    else
        return hv_pa_read(ctx, addr, val, width);
}

static bool hv_emulate_rw_aligned(struct exc_info *ctx, u64 pte, u64 vaddr, u64 ipa, u64 *val,
                                  bool is_write, u64 width, u64 elr, u64 par)
{
    assert(pte);
    assert(((ipa & 0x3fff) + (1 << width)) <= 0x4000);

    u64 target = pte & PTE_TARGET_MASK_L4;
    u64 paddr = target | (vaddr & MASK(VADDR_L4_OFFSET_BITS));
    u64 flags = FIELD_PREP(MMIO_EVT_ATTR, FIELD_GET(PAR_ATTR, par)) |
                FIELD_PREP(MMIO_EVT_SH, FIELD_GET(PAR_SH, par));

    // For split ops, treat hardware mapped pages as SPTE_MAP
    if (IS_HW(pte))
        pte = target | FIELD_PREP(PTE_TYPE, PTE_BLOCK) | FIELD_PREP(SPTE_TYPE, SPTE_MAP);

    if (is_write) {
        // Write
        hv_wdt_breadcrumb('3');

        if (pte & SPTE_TRACE_WRITE)
            emit_mmiotrace(elr, ipa, val, width, flags | MMIO_EVT_WRITE, pte & SPTE_TRACE_UNBUF);

        hv_wdt_breadcrumb('4');

        switch (FIELD_GET(SPTE_TYPE, pte)) {
            case SPTE_PROXY_HOOK_R:
                paddr = ipa;
                // fallthrough
            case SPTE_MAP:
                hv_wdt_breadcrumb('5');
                dprintf("HV: SPTE_MAP[W] @0x%lx 0x%lx -> 0x%lx (w=%d): 0x%lx\n", elr, ipa, paddr,
                        1 << width, val[0]);
                if (!hv_pa_write(ctx, paddr, val, width))
                    return false;
                break;
            case SPTE_HOOK: {
                hv_wdt_breadcrumb('6');
                hv_hook_t *hook = (hv_hook_t *)target;
                if (!hook(ctx, ipa, val, true, width))
                    return false;
                dprintf("HV: SPTE_HOOK[W] @0x%lx 0x%lx -> 0x%lx (w=%d) @%p: 0x%lx\n", elr, ipa,
                        paddr, 1 << width, hook, val);
                break;
            }
            case SPTE_PROXY_HOOK_RW:
            case SPTE_PROXY_HOOK_W: {
                hv_wdt_breadcrumb('7');
                struct hv_vm_proxy_hook_data hook = {
                    .flags = FIELD_PREP(MMIO_EVT_WIDTH, width) | MMIO_EVT_WRITE | flags,
                    .id = FIELD_GET(PTE_TARGET_MASK_L4, pte),
                    .addr = ipa,
                    .data = {0},
                };
                memcpy(hook.data, val, 1 << width);
                hv_exc_proxy(ctx, START_HV, HV_HOOK_VM, &hook);
                break;
            }
            default:
                printf("HV: invalid SPTE 0x%016lx for IPA 0x%lx\n", pte, ipa);
                return false;
        }
    } else {
        hv_wdt_breadcrumb('3');
        switch (FIELD_GET(SPTE_TYPE, pte)) {
            case SPTE_PROXY_HOOK_W:
                paddr = ipa;
                // fallthrough
            case SPTE_MAP:
                hv_wdt_breadcrumb('4');
                if (!hv_pa_read(ctx, paddr, val, width))
                    return false;
                dprintf("HV: SPTE_MAP[R] @0x%lx 0x%lx -> 0x%lx (w=%d): 0x%lx\n", elr, ipa, paddr,
                        1 << width, val[0]);
                break;
            case SPTE_HOOK: {
                hv_wdt_breadcrumb('5');
                hv_hook_t *hook = (hv_hook_t *)target;
                if (!hook(ctx, ipa, val, false, width))
                    return false;
                dprintf("HV: SPTE_HOOK[R] @0x%lx 0x%lx -> 0x%lx (w=%d) @%p: 0x%lx\n", elr, ipa,
                        paddr, 1 << width, hook, val);
                break;
            }
            case SPTE_PROXY_HOOK_RW:
            case SPTE_PROXY_HOOK_R: {
                hv_wdt_breadcrumb('6');
                struct hv_vm_proxy_hook_data hook = {
                    .flags = FIELD_PREP(MMIO_EVT_WIDTH, width) | flags,
                    .id = FIELD_GET(PTE_TARGET_MASK_L4, pte),
                    .addr = ipa,
                };
                hv_exc_proxy(ctx, START_HV, HV_HOOK_VM, &hook);
                memcpy(val, hook.data, 1 << width);
                break;
            }
            default:
                printf("HV: invalid SPTE 0x%016lx for IPA 0x%lx\n", pte, ipa);
                return false;
        }

        hv_wdt_breadcrumb('7');
        if (pte & SPTE_TRACE_READ)
            emit_mmiotrace(elr, ipa, val, width, flags, pte & SPTE_TRACE_UNBUF);
    }

    hv_wdt_breadcrumb('*');

    return true;
}

static bool hv_emulate_rw(struct exc_info *ctx, u64 pte, u64 vaddr, u64 ipa, u8 *val, bool is_write,
                          u64 bytes, u64 elr, u64 par)
{
    u64 aval[HV_MAX_RW_WORDS];

    bool advance = (IS_HW(pte) || (IS_SW(pte) && FIELD_GET(SPTE_TYPE, pte) == SPTE_MAP)) ? 1 : 0;
    u64 off = 0;
    u64 width;

    bool first = true;

    u64 left = bytes;
    u64 paddr = (pte & PTE_TARGET_MASK_L4) | (vaddr & MASK(VADDR_L4_OFFSET_BITS));

    while (left > 0) {
        memset(aval, 0, sizeof(aval));

        if (left >= 64 && (ipa & 63) == 0)
            width = 6;
        else if (left >= 32 && (ipa & 31) == 0)
            width = 5;
        else if (left >= 16 && (ipa & 15) == 0)
            width = 4;
        else if (left >= 8 && (ipa & 7) == 0)
            width = 3;
        else if (left >= 4 && (ipa & 3) == 0)
            width = 2;
        else if (left >= 2 && (ipa & 1) == 0)
            width = 1;
        else
            width = 0;

        u64 chunk = 1 << width;

        /*
        if (chunk != bytes)
            printf("HV: Splitting unaligned %ld-byte %s: %ld bytes @ 0x%lx\n", bytes,
                is_write ? "write" : "read", chunk, vaddr);
        */

        if (is_write)
            memcpy(aval, val + off, chunk);

        if (advance)
            pte = (paddr & PTE_TARGET_MASK_L4) | (pte & ~PTE_TARGET_MASK_L4);

        if (!hv_emulate_rw_aligned(ctx, pte, vaddr, ipa, aval, is_write, width, elr, par)) {
            if (!first)
                printf("HV: WARNING: Failed to emulate split op but part of it did commit!\n");
            return false;
        }

        if (!is_write)
            memcpy(val + off, aval, chunk);

        left -= chunk;
        off += chunk;

        ipa += chunk;
        vaddr += chunk;
        if (advance)
            paddr += chunk;

        first = 0;
    }

    return true;
}

// CAS/CASA/CASL/CASAL, 32- and 64-bit (L and o0 masked out, CASP excluded by size >= 2).
#define PT_CAS_MASK 0x3fa07c00
#define PT_CAS_VAL  0x08a07c00

// Replayed as a real CAS on the PA rather than a read/compare/write, so it stays atomic against
// the guest's other cores.
static void hv_emulate_pt_cas(struct exc_info *ctx, u32 insn, u64 pa)
{
    u32 rs = FIELD_GET(GENMASK(20, 16), insn), rt = FIELD_GET(GENMASK(4, 0), insn);
    u64 old;

    ctx->regs[31] = 0;

    if ((insn >> 30) == 3) {
        old = ctx->regs[rs];
        __asm__ volatile("casal %0, %2, [%1]" : "+r"(old) : "r"(pa), "r"(ctx->regs[rt]) : "memory");
    } else {
        u32 old32 = ctx->regs[rs];
        __asm__ volatile("casal %w0, %w2, [%1]"
                         : "+r"(old32)
                         : "r"(pa), "r"((u32)ctx->regs[rt])
                         : "memory");
        old = old32;
    }

    if (rs != 31)
        ctx->regs[rs] = old;
}

// Guest stage-1 table pages are read-only in stage 2, so the guest's own PTE
// stores land here as permission aborts: commit the store to the pristine table, then let
// hv_sprr re-derive the shadow leaves it feeds.
bool hv_emulate_pt_store(struct exc_info *ctx, u64 far, u64 ipa, u64 *bytes)
{
    u64 elr_pa = hv_translate(ctx->elr, false, false, NULL);
    if (!elr_pa) {
        printf("HV: Failed to fetch instruction for PT store at 0x%lx\n", ctx->elr);
        return false;
    }

    u32 insn = read32(elr_pa);
    u64 width, vaddr = far;
    u8 val[HV_MAX_RW_SIZE] ALIGNED(HV_MAX_RW_SIZE);
    memset(val, 0, sizeof(val));

    bool cas = (insn & PT_CAS_MASK) == PT_CAS_VAL && (insn >> 30) >= 2;

    if (cas) {
        width = (insn >> 30) == 3 ? 3 : 2;
    } else {
        if (!emulate_store(ctx, insn, (u64 *)val, &width, &vaddr)) {
            printf("HV: PT store not emulated: 0x%08x at 0x%lx (IPA 0x%lx)\n", insn, ctx->elr, ipa);
            return false;
        }

        if (vaddr != far) {
            printf("HV: PT store faulted at 0x%lx, but expecting 0x%lx\n", far, vaddr);
            return false;
        }
    }

    *bytes = 1UL << width;
    if ((ipa & MASK(VADDR_L3_OFFSET_BITS)) + *bytes > PAGE_SIZE) {
        printf("HV: PT store at IPA 0x%lx straddles a page (%ld bytes)\n", ipa, *bytes);
        return false;
    }

    u64 pte = hv_pt_walk(ipa);
    if (!IS_HW(pte)) {
        printf("HV: PT store to non-HW IPA 0x%lx (pte 0x%lx)\n", ipa, pte);
        return false;
    }

    u64 pa = (pte & PTE_TARGET_MASK) | (ipa & MASK(VADDR_L3_OFFSET_BITS));

    if (cas)
        hv_emulate_pt_cas(ctx, insn, pa);
    else if (!hv_pa_write(ctx, pa, (u64 *)val, width))
        return false;

    return true;
}

#ifdef AURA_WINDOWS
bool hv_emulate_store_pa(struct exc_info *ctx, u32 insn, u64 far, u64 pa, u64 *bytes_out)
{
    u64 width, vaddr = far;
    u8 val[HV_MAX_RW_SIZE] ALIGNED(HV_MAX_RW_SIZE);
    memset(val, 0, sizeof(val));

    bool cas = (insn & PT_CAS_MASK) == PT_CAS_VAL && (insn >> 30) >= 2;
    if (cas) {
        width = (insn >> 30) == 3 ? 3 : 2;
        if (bytes_out)
            *bytes_out = 1UL << width;
        hv_emulate_pt_cas(ctx, insn, pa);
        return true;
    }

    /* Handle 32/64-bit LSE atomic ops (LDADD/LDCLR/LDEOR/LDSET/SWP). */
    if ((insn & 0x3f200c00U) == 0x38200000U && (insn >> 30) >= 2) {
        u32 opc = (insn >> 12) & 0x7U;
        bool is_swp = ((insn >> 12) & 0xfU) == 0x8U;
        if (is_swp || opc <= 3) {
            u32 rs = (insn >> 16) & 31U;
            u32 rt = insn & 31U;
            bool is64 = (insn >> 30) == 3;
            ctx->regs[31] = 0;
            u64 operand = ctx->regs[rs];
            u64 oldv;
            if (is64) {
                volatile u64 *p = (volatile u64 *)pa;
                if (is_swp)
                    oldv = __atomic_exchange_n(p, operand, __ATOMIC_ACQ_REL);
                else if (opc == 0)
                    oldv = __atomic_fetch_add(p, operand, __ATOMIC_ACQ_REL);
                else if (opc == 1)
                    oldv = __atomic_fetch_and(p, ~operand, __ATOMIC_ACQ_REL);
                else if (opc == 2)
                    oldv = __atomic_fetch_xor(p, operand, __ATOMIC_ACQ_REL);
                else
                    oldv = __atomic_fetch_or(p, operand, __ATOMIC_ACQ_REL);
            } else {
                volatile u32 *p = (volatile u32 *)pa;
                u32 op32 = (u32)operand;
                if (is_swp)
                    oldv = __atomic_exchange_n(p, op32, __ATOMIC_ACQ_REL);
                else if (opc == 0)
                    oldv = __atomic_fetch_add(p, op32, __ATOMIC_ACQ_REL);
                else if (opc == 1)
                    oldv = __atomic_fetch_and(p, ~op32, __ATOMIC_ACQ_REL);
                else if (opc == 2)
                    oldv = __atomic_fetch_xor(p, op32, __ATOMIC_ACQ_REL);
                else
                    oldv = __atomic_fetch_or(p, op32, __ATOMIC_ACQ_REL);
            }
            if (rt < 31)
                ctx->regs[rt] = oldv;
            if (bytes_out)
                *bytes_out = is64 ? 8 : 4;
            return true;
        }
    }

    if (!emulate_store(ctx, insn, (u64 *)val, &width, &vaddr))
        return false;
    if (vaddr != far)
        return false;

    if (bytes_out)
        *bytes_out = 1UL << width;
    return hv_pa_write(ctx, pa, (u64 *)val, width);
}
#endif

#ifdef AURA_WINDOWS
/*
 * Recover the effective guest VA of a common AArch64 MMIO load/store when a
 * Synchronous External Abort arrives with ESR.FnV=1 (FAR_EL2 not valid).
 */
static bool hv_tbt_decode_ea_vaddr(const struct exc_info *ctx, u32 insn, u64 *vaddr_out)
{
    u64 rn = (insn >> 5) & 0x1fu;
    u64 mode = FIELD_GET(SPSR_M, ctx->spsr);
    bool use_sp_el1 = (mode == SPSR_M_EL1H || mode == SPSR_M_EL1H_NV);
    u64 base = (rn == 31u) ? (use_sp_el1 ? ctx->sp[1] : ctx->sp[0]) : ctx->regs[rn];
    u64 size = insn >> 30;

    if ((insn & 0x3f000000u) == 0x39000000u) {
        /* LDR/STR/LDRS (unsigned immediate offset) */
        u64 uimm12 = (insn >> 10) & 0xfffu;
        *vaddr_out = base + (uimm12 << size);
        return true;
    }
    if ((insn & 0x3f200400u) == 0x38000400u) {
        /* LDR/STR/LDRS (pre/post-index imm9) */
        s64 imm9 = (s64)EXT((insn >> 12) & 0x1ffu, 9);
        bool pre = (insn & (1u << 11)) != 0u;
        *vaddr_out = pre ? (base + (u64)imm9) : base;
        return true;
    }
    if ((insn & 0x3f200c00u) == 0x38000000u) {
        /* LDUR/STUR/LDURS (unscaled imm9) */
        s64 imm9 = (s64)EXT((insn >> 12) & 0x1ffu, 9);
        *vaddr_out = base + (u64)imm9;
        return true;
    }
    if ((insn & 0x3f204c00u) == 0x38204800u) {
        /* LDR/STR/LDRS (register offset) */
        u64 rm = (insn >> 16) & 0x1fu;
        u64 opt = (insn >> 13) & 0x7u;
        bool s = (insn & (1u << 12)) != 0u;
        u64 idx = (rm == 31u) ? 0ULL : ctx->regs[rm];
        if (opt == 2u)
            idx = (u32)idx;
        else if (opt == 6u)
            idx = (u64)(s64)(s32)idx;
        if (s)
            idx <<= size;
        *vaddr_out = base + idx;
        return true;
    }
    if ((insn & 0x3e000000u) == 0x28000000u) {
        /* LDP/STP/LDNP/STNP (signed imm7) */
        s64 imm7 = (s64)EXT((insn >> 15) & 0x7fu, 7);
        u64 shift = (insn & (1u << 31)) ? 3u : 2u;
        bool post = ((insn >> 23) & 0x3u) == 1u;
        *vaddr_out = post ? base : (base + ((u64)imm7 << shift));
        return true;
    }
    return false;
}
#endif

bool hv_handle_dabort_ipa(struct exc_info *ctx, u64 ipa_override)
{
    hv_wdt_breadcrumb('0');
    u64 esr = hv_get_esr();
    bool is_write = esr & ESR_ISS_DABORT_WnR;

    u64 far = hv_get_far();
    u64 par = 0;
    u64 ipa = hv_translate(far, true, is_write, &par);

#ifdef AURA_WINDOWS
    /*
     * Synchronous External Abort (DFSC == 0x10, not on translation table walk):
     * When a Thunderbolt/USB4 PCIe device is hot-unplugged or powered off,
     * Apple Silicon's apciec bridge returns a Synchronous External Abort (often
     * with FnV=1, where FAR_EL2 is invalid). Recover the target IPA either from
     * FAR/PAR or by decoding the faulting instruction at ELR, fence apciec1
     * BAR64/BAR32 to the UR guard hook, and emulate PCIe Unsupported Request
     * semantics (all-ones on reads, drop writes) so Windows performs clean
     * surprise removal instead of halting the guest.
     */
    if (FIELD_GET(ESR_ISS_DABORT_DFSC, esr) == 0x10u && hv_tbt_t6050_ready()) {
        u64 elr = ctx->elr;
        u64 elr_pa = hv_translate(elr, false, false, NULL);
        if (!elr_pa && hv_nv2_cpu_in_vm())
            elr_pa = hv_nv2_translate_l2_insn_sw(elr, (ctx->spsr & 0xc) == 0);
        u32 insn = elr_pa ? read32(elr_pa) : 0u;
        u64 ea_ipa = ~0ULL;
        u64 vaddr = far;
        if (ipa_override != ~0ULL) {
            ea_ipa = ipa_override;
        } else if (esr & ESR_ISS_DABORT_FnV) {
            /* FAR_EL2 is architecturally UNKNOWN when FnV == 1: always decode the
             * faulting instruction at ELR instead of consulting FAR_EL2. */
            if (elr_pa && hv_tbt_decode_ea_vaddr(ctx, insn, &vaddr)) {
                u64 dec_par = 0;
                u64 dec_ipa = hv_translate(vaddr, true, is_write, &dec_par);
                if (!(dec_par & PAR_F))
                    ea_ipa = dec_ipa;
            }
        } else if (!(par & PAR_F)) {
            ea_ipa = ipa;
        }
        if (ea_ipa != ~0ULL && hv_tbt_t6050_is_bar_ipa(ea_ipa)) {
            hv_tbt_t6050_on_bar_fault(ea_ipa);
            if (elr_pa) {
                u64 width = 0;
                u8 val[HV_MAX_RW_SIZE] ALIGNED(HV_MAX_RW_SIZE);
                bool ok = false;
                if (is_write) {
                    memset(val, 0, sizeof(val));
                    ok = emulate_store(ctx, insn, (u64 *)val, &width, &vaddr);
                } else if (emulate_load(ctx, insn, NULL, &width, &vaddr)) {
                    memset(val, 0, sizeof(val));
                    u64 bytes = 1ULL << width;
                    if (bytes <= sizeof(val))
                        memset(val, 0xff, bytes);
                    ok = emulate_load(ctx, insn, (u64 *)val, &width, &vaddr);
                }
                if (ok) {
                    static u32 ur_count;
                    if (++ur_count <= 8u || (ur_count & 0xffu) == 0u)
                        printf("HV: TBT PCIe UR external abort #%u %s IPA 0x%lx at ELR 0x%lx (insn 0x%08x)\n",
                               ur_count, is_write ? "write" : "read", ea_ipa, elr, insn);
                    return true;
                }
            }
        }
    }
#endif

    dprintf("hv_handle_abort(): stage 1 0x%0lx -> 0x%lx\n", far, ipa);

    if (ipa_override != ~0ULL) {
        ipa = ipa_override;
        par &= ~PAR_F;
    } else if (par & PAR_F) {
        printf("HV: stage 1 translation failed at VA 0x%0lx\n", far);
        return false;
    }

    if (ipa >= BIT(vaddr_bits)) {
        printf("hv_handle_abort(): IPA out of bounds: 0x%0lx -> 0x%lx\n", far, ipa);
        return false;
    }

    // Must come before the IS_HW() race-retry below: a write-protected guest table page is
    // still a valid HW mapping, so that path would spin on the store forever.
    if (is_write && hv_sprr_is_pt_page(ipa)) {
        hv_wdt_breadcrumb('P');
        hv_sprr_pt_writer_check(ctx, ipa, far);

        u64 bytes;
        if (!hv_emulate_pt_store(ctx, far, ipa, &bytes))
            return false;

        hv_sprr_pt_updated(ctx, ipa, bytes);
        return true;
    }

    // The shadow is mapped read-only, so this is the guest holding a shadow root it should never
    // have seen. Bail to the proxy rather than letting the IS_HW() retry below spin on it.
    if (is_write && hv_sprr_is_shadow_page(ipa)) {
        printf("HV: guest wrote shadow page: VA 0x%lx -> IPA 0x%lx at ELR 0x%lx\n", far, ipa,
               ctx->elr);
        return false;
    }

    u64 pte = hv_pt_walk(ipa);

    if (!pte) {
        printf("HV: Unmapped IPA 0x%lx\n", ipa);
        return false;
    }

    if (IS_HW(pte)) {
        // Usually a benign race on a concurrently-updated mapping: retry. A fault that persists
        // on the same access would loop forever, so after a few retries report it to the caller.
        static u64 last_far[MAX_CPUS], last_elr[MAX_CPUS];
        static u32 reps[MAX_CPUS];
        int cpu = smp_id();
        if (far == last_far[cpu] && ctx->elr == last_elr[cpu]) {
            if (++reps[cpu] > 8) {
                printf("HV: PERSISTENT data abort on mapped page: far=0x%lx ipa->pte=0x%lx "
                       "esr=0x%lx %s elr=0x%lx par=0x%lx\n",
                       far, pte, esr, is_write ? "write" : "read", ctx->elr, par);
                reps[cpu] = 0;
                last_far[cpu] = last_elr[cpu] = 0;
                return false;
            }
        } else {
            last_far[cpu] = far;
            last_elr[cpu] = ctx->elr;
            reps[cpu] = 0;
        }
        ctx->elr -= 4;
        return true;
    }

    hv_wdt_breadcrumb('1');

    assert(IS_SW(pte));

    u64 elr = ctx->elr;
    u64 elr_pa = hv_translate(elr, false, false, NULL);
#ifdef AURA_WINDOWS
    if (!elr_pa && hv_nv2_cpu_in_vm())
        elr_pa = hv_nv2_translate_l2_insn_sw(elr, (ctx->spsr & 0xc) == 0);
#endif
    if (!elr_pa) {
        printf("HV: Failed to fetch instruction for data abort at 0x%lx\n", elr);
        return false;
    }

    u32 insn = read32(elr_pa);
    u64 width;

    hv_wdt_breadcrumb('2');

    u64 vaddr = far;

    u8 val[HV_MAX_RW_SIZE] ALIGNED(HV_MAX_RW_SIZE);
    memset(val, 0, sizeof(val));

    if (is_write) {
        hv_wdt_breadcrumb('W');

        if (!emulate_store(ctx, insn, (u64 *)val, &width, &vaddr)) {
            printf("HV: store not emulated: 0x%08x at 0x%lx\n", insn, ipa);
            return false;
        }
    } else {
        hv_wdt_breadcrumb('R');

        if (!emulate_load(ctx, insn, NULL, &width, &vaddr)) {
            printf("HV: load not emulated: 0x%08x at 0x%lx\n", insn, ipa);
            return false;
        }
    }

    /*
     Check for HW page-straddling conditions
     Right now we only support the case where the page boundary is exactly halfway
     through the read/write.
    */
    u64 bytes = 1 << width;
    u64 vaddrp0 = vaddr & ~MASK(VADDR_L3_OFFSET_BITS);
    u64 vaddrp1 = (vaddr + bytes - 1) & ~MASK(VADDR_L3_OFFSET_BITS);

    if (vaddrp0 == vaddrp1) {
        // Easy case, no page straddle
        if (far != vaddr) {
            printf("HV: faulted at 0x%lx, but expecting 0x%lx\n", far, vaddr);
            return false;
        }

        if (!hv_emulate_rw(ctx, pte, vaddr, ipa, val, is_write, bytes, elr, par))
            return false;
    } else {
        // Oops, we're straddling a page boundary
        // Treat it as two separate loads or stores

        assert(bytes > 1);
        hv_wdt_breadcrumb('s');

        u64 off = vaddrp1 - vaddr;

        u64 vaddr2;
        const char *other;
        if (far == vaddr) {
            other = "upper";
            vaddr2 = vaddrp1;
        } else {
            if (far != vaddrp1) {
                printf("HV: faulted at 0x%lx, but expecting 0x%lx\n", far, vaddrp1);
                return false;
            }
            other = "lower";
            vaddr2 = vaddr;
        }

        u64 par2 = 0;
        u64 ipa2 = hv_translate(vaddr2, true, esr & ESR_ISS_DABORT_WnR, &par2);
        if (par2 & PAR_F) {
            printf("HV: %s half stage 1 translation failed at VA 0x%0lx\n", other, vaddr2);
            return false;
        }
        if (ipa2 >= BIT(vaddr_bits)) {
            printf("hv_handle_abort(): %s half IPA out of bounds: 0x%0lx -> 0x%lx\n", other, vaddr2,
                   ipa2);
            return false;
        }

        u64 pte2 = hv_pt_walk(ipa2);
        if (!pte2) {
            printf("HV: Unmapped %s half IPA 0x%lx\n", other, ipa2);
            return false;
        }

        hv_wdt_breadcrumb('S');

        printf("HV: Emulating %s straddling page boundary as two ops @ 0x%lx (%ld bytes)\n",
               is_write ? "write" : "read", vaddr, bytes);

        bool upper_ret;
        if (far == vaddr) {
            if (!hv_emulate_rw(ctx, pte, vaddr, ipa, val, is_write, off, elr, par))
                return false;
            upper_ret =
                hv_emulate_rw(ctx, pte2, vaddr2, ipa2, val + off, is_write, bytes - off, elr, par2);
        } else {
            if (!hv_emulate_rw(ctx, pte2, vaddr2, ipa2, val, is_write, off, elr, par2))
                return false;
            upper_ret =
                hv_emulate_rw(ctx, pte, vaddrp1, ipa, val + off, is_write, bytes - off, elr, par);
        }

        if (!upper_ret) {
            printf("HV: WARNING: Failed to emulate upper half but lower half did commit!\n");
            return false;
        }
    }

    if (vaddrp0 != vaddrp1) {
        printf("HV: Straddled r/w data:\n");
        hexdump(val, bytes);
    }

    hv_wdt_breadcrumb('8');
    if (!is_write && !emulate_load(ctx, insn, (u64 *)val, &width, &vaddr))
        return false;

    hv_wdt_breadcrumb('9');

    return true;
}

bool hv_handle_dabort(struct exc_info *ctx)
{
    return hv_handle_dabort_ipa(ctx, ~0ULL);
}
