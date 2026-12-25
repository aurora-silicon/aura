/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "memory.h"
#include "adt.h"
#include "assert.h"
#include "cpu_regs.h"
#include "ctxr_exec.h"
#include "exception.h"
#include "fb.h"
#include "gxf.h"
#ifdef ESP_STAGE2
#include "heapblock.h"
#endif
#include "malloc.h"
#include "mcc.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#define PAGE_SIZE       get_page_size()
#define CACHE_LINE_SIZE 64

/* Keep the original boot-stage implementation outside the ESP image. */
#ifndef ESP_STAGE2
#define CACHE_RANGE_OP(func, op)                                                                   \
    void func(void *addr, size_t length)                                                           \
    {                                                                                              \
        if (func == dc_civac_range && cpu_features->workaround_cyclone_cache) {                    \
            reg_clr(SYS_IMP_APL_HID4, HID4_DISABLE_DC_MVA);                                        \
            sysop("isb");                                                                          \
        }                                                                                          \
        u64 p = (func == dc_ivac_range || func == dc_zva_range)                                    \
                    ? (u64)addr                                                                    \
                    : ALIGN_DOWN((u64)addr, CACHE_LINE_SIZE);                                      \
        u64 end = (u64)addr + length;                                                              \
        while (p < end) {                                                                          \
            cacheop(op, p);                                                                        \
            p += CACHE_LINE_SIZE;                                                                  \
        }                                                                                          \
        if (func == dc_civac_range && cpu_features->workaround_cyclone_cache) {                    \
            reg_set(SYS_IMP_APL_HID4, HID4_DISABLE_DC_MVA);                                        \
            sysop("isb");                                                                          \
        }                                                                                          \
    }

CACHE_RANGE_OP(ic_ivau_range, "ic ivau")
CACHE_RANGE_OP(dc_ivac_range, "dc ivac")
CACHE_RANGE_OP(dc_zva_range, "dc zva")
CACHE_RANGE_OP(dc_cvac_range, "dc cvac")
CACHE_RANGE_OP(dc_cvau_range, "dc cvau")
CACHE_RANGE_OP(dc_civac_range, "dc civac")
#else
#define CACHE_RANGE_OP(func, op)                                                                   \
    void func(void *addr, size_t length)                                                           \
    {                                                                                              \
        if (!length)                                                                               \
            return;                                                                                \
        if (func == dc_civac_range && cpu_features->workaround_cyclone_cache) {                    \
            reg_clr(SYS_IMP_APL_HID4, HID4_DISABLE_DC_MVA);                                        \
            sysop("isb");                                                                          \
        }                                                                                          \
        u64 start = (u64)addr;                                                                     \
        u64 last =                                                                                 \
            (start > UINT64_MAX - (u64)(length - 1)) ? UINT64_MAX : start + (u64)(length - 1);     \
        u64 p = ALIGN_DOWN(start, (u64)CACHE_LINE_SIZE);                                           \
        u64 last_line = ALIGN_DOWN(last, (u64)CACHE_LINE_SIZE);                                    \
        for (;;) {                                                                                 \
            cacheop(op, p);                                                                        \
            if (p == last_line)                                                                    \
                break;                                                                             \
            p += CACHE_LINE_SIZE;                                                                  \
        }                                                                                          \
        if (func == dc_civac_range && cpu_features->workaround_cyclone_cache) {                    \
            reg_set(SYS_IMP_APL_HID4, HID4_DISABLE_DC_MVA);                                        \
            sysop("isb");                                                                          \
        }                                                                                          \
    }

CACHE_RANGE_OP(ic_ivau_range, "ic ivau")
CACHE_RANGE_OP(dc_ivac_range, "dc ivac")
CACHE_RANGE_OP(dc_cvac_range, "dc cvac")
CACHE_RANGE_OP(dc_cvau_range, "dc cvau")
CACHE_RANGE_OP(dc_civac_range, "dc civac")

/*
 * DC ZVA zeroes a whole 64-byte line; never widen past [addr, addr + length).
 * Only zero full 64-byte-aligned lines wholly contained within the range.
 */
void dc_zva_range(void *addr, size_t length)
{
    if (length < CACHE_LINE_SIZE)
        return;

    u64 start = (u64)addr;
    u64 last = (start > UINT64_MAX - (u64)(length - 1)) ? UINT64_MAX : start + (u64)(length - 1);
    u64 rem = start & ((u64)CACHE_LINE_SIZE - 1);
    if (rem) {
        u64 skip = (u64)CACHE_LINE_SIZE - rem;
        if (start > UINT64_MAX - skip)
            return;
        start += skip;
    }

    if (start > last || last - start < (u64)CACHE_LINE_SIZE - 1)
        return;

    u64 last_line = ALIGN_DOWN(last - ((u64)CACHE_LINE_SIZE - 1), (u64)CACHE_LINE_SIZE);
    for (u64 p = start;; p += CACHE_LINE_SIZE) {
        cacheop("dc zva", p);
        if (p == last_line)
            break;
    }
}
#endif

extern u8 _stack_top[];

uint64_t ram_base = 0;
static u64 firmware_ro_start;
static u64 firmware_ro_end;
static bool firmware_ro_checked;
static bool firmware_ro_valid;
static int firmware_ro_none;

/* A CTRR_C pair that is set but unusable: print its raw values once and report none. */
static int firmware_ro_reject(u64 lower, u64 upper)
{
    printf("MMU: unusable CTRR_C range (LWR 0x%lx, UPR 0x%lx)\n", lower, upper);
    return firmware_ro_none;
}

/* No CTRR_C pair at all. That says nothing, except where no range is an error: name the cause. */
static int firmware_ro_absent(const char *why)
{
    if (firmware_ro_none < 0)
        printf("MMU: no CTRR_C range: %s\n", why);
    return firmware_ro_none;
}

/*
 * The firmware's read-only (CTRR_C) range at the bottom of managed RAM, read once on the boot CPU:
 * 1 with [start, end), 0 when there is none, -1 when it is invalid. Every chip that sets CTRR_C
 * reports its range. Only T8140 treats a range it cannot use as an error, because chainload, SMP
 * bring-up and the MMU rely on it there; elsewhere such a range reads as none, as before.
 * The log keeps the two kinds of "none" apart: registers that are unset or absent say nothing,
 * and a pair that is set but fails a check is printed once. Where "none" is the error return,
 * unset or absent registers are named as well, so the panic in mmu_init() has its cause above it.
 */
int memory_fw_ro_range(u64 *start, u64 *end)
{
    if (!firmware_ro_checked) {
        u64 lower = 0, upper = 0, ram_end;
        int exc_before = exc_count;

        firmware_ro_checked = true;
        firmware_ro_none = chip_id == T8140 ? -1 : 0;
        if (!is_boot_cpu())
            return firmware_ro_none;
        /* CTRR_C is an EL2 register; an aura guest at EL1 leaves the range to its host. */
        if (chip_id != T8140 && !in_el2())
            return firmware_ro_none;
        /*
         * Not every core has CTRR_C, and reading it there faults (see ctxr_range()). Read it under
         * the guard and take a fault as no range, so the core decides, not the chip id.
         */
        exc_guard = GUARD_MARK | GUARD_SILENT;
        lower = mrs(SYS_IMP_APL_CTRR_C_LWR_EL2);
        upper = mrs(SYS_IMP_APL_CTRR_C_UPR_EL2);
        exc_guard = GUARD_OFF;
        if (exc_count != exc_before)
            return firmware_ro_absent("the read faulted");
        /* An unset pair is no range. A set pair that fails a check below is reported. */
        if (!lower && !upper)
            return firmware_ro_absent("the registers are unset");
        if ((lower | upper) & (SZ_4K - 1))
            return firmware_ro_reject(lower, upper);
        if (!cur_boot_args.mem_size ||
            cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size ||
            upper > UINT64_MAX - SZ_4K)
            return firmware_ro_reject(lower, upper);
        ram_end = cur_boot_args.phys_base + cur_boot_args.mem_size;
        firmware_ro_end = upper + SZ_4K;
        if (firmware_ro_end <= lower || lower < cur_boot_args.phys_base ||
            firmware_ro_end > ram_end ||
            cur_boot_args.top_of_kernel_data < cur_boot_args.phys_base ||
            cur_boot_args.top_of_kernel_data >= ram_end)
            return firmware_ro_reject(lower, upper);
        /*
         * T8140 only: its iBoot always sets three 16 KiB pages, and chainload and SMP bring-up
         * were measured with that size. The other chips set a size of their own.
         */
        if (chip_id == T8140 && firmware_ro_end - lower != 3 * SZ_16K)
            return firmware_ro_reject(lower, upper);
        firmware_ro_start = lower;
        firmware_ro_valid = true;
        printf("MMU: firmware RO range [0x%lx, 0x%lx)\n", firmware_ro_start, firmware_ro_end);
    }

    if (!firmware_ro_valid)
        return firmware_ro_none;
    if (start)
        *start = firmware_ro_start;
    if (end)
        *end = firmware_ro_end;
    return 1;
}

static inline u64 read_sctlr(void)
{
    sysop("isb");
    return mrs(SCTLR_EL1);
}

static inline void write_sctlr(u64 val)
{
    msr(SCTLR_EL1, val);
    sysop("isb");
}

#define VADDR_L3_INDEX_BITS (is_16k() ? 11 : 9)
#define VADDR_L2_INDEX_BITS (is_16k() ? 11 : 9)
#define VADDR_L1_INDEX_BITS (is_16k() ? 11 : 9)
#define VADDR_L0_INDEX_BITS (is_16k() ? 1 : 9)

#define VADDR_L3_OFFSET_BITS (is_16k() ? 14 : 12)
#define VADDR_L2_OFFSET_BITS (is_16k() ? 25 : 21)
#define VADDR_L1_OFFSET_BITS (is_16k() ? 36 : 30)
#define VADDR_L0_OFFSET_BITS (is_16k() ? 47 : 39)

#define VADDR_L1_ALIGN_MASK GENMASK(VADDR_L1_OFFSET_BITS - 1, VADDR_L2_OFFSET_BITS)
#define VADDR_L2_ALIGN_MASK GENMASK(VADDR_L2_OFFSET_BITS - 1, VADDR_L3_OFFSET_BITS)
#define PTE_TARGET_MASK     GENMASK(49, VADDR_L3_OFFSET_BITS)

#define ENTRIES_PER_L0_TABLE BIT(VADDR_L0_INDEX_BITS)
#define ENTRIES_PER_L1_TABLE BIT(VADDR_L1_INDEX_BITS)
#define ENTRIES_PER_L2_TABLE BIT(VADDR_L2_INDEX_BITS)
#define ENTRIES_PER_L3_TABLE BIT(VADDR_L3_INDEX_BITS)

#define IS_PTE(pte) ((pte) && pte & PTE_VALID)

#define L0_IS_TABLE(pte) (IS_PTE(pte) && FIELD_GET(PTE_TYPE, pte) == PTE_TABLE)
#define L1_IS_TABLE(pte) (IS_PTE(pte) && FIELD_GET(PTE_TYPE, pte) == PTE_TABLE)
#define L2_IS_TABLE(pte) (IS_PTE(pte) && FIELD_GET(PTE_TYPE, pte) == PTE_TABLE)

/*
 * aura supports 4K and 16K paging. We prefer 16K paging whenever possible.
 *
 * On A7, A8, A8X, 4K paging is used, resulting in the following virtual address space:
 *
 * [L0 index]  [L1 index]  [L2 index]  [L3 index] [page offset]
 *   9 bits      9 bits      9 bits     9 bits      11 bits
 *
 * On all other platforms including all Apple Silicon Macs, 16K paging is used:
 *
 * [L0 index]  [L1 index]  [L2 index]  [L3 index] [page offset]
 *   1 bit       11 bits     11 bits     11 bits    14 bits
 */

/*
 * SPRR mappings interpret these bits as a 4-bit index as follows
 * [AP1][AP0][PXN][UXN]
 */
#define SPRR_INDEX(perm)                                                                           \
    (((PTE_AP_RO & (perm)) ? 0b1000 : 0) | ((PTE_AP_EL0 & (perm)) ? 0b0100 : 0) |                  \
     ((PTE_UXN & (perm)) ? 0b0010 : 0) | ((PTE_PXN & (perm)) ? 0b0001 : 0))

enum SPRR_val_t {
    EL0_GL0,
    ELrx_GL0,
    ELr_GL0,
    ELrw_GL0,
    EL0_GLrx,
    ELrx_GLrx,
    ELr_GLrx,
    EL0_GLrx_ALT,
    EL0_GLr,
    ELx_GLr,
    ELr_GLr,
    ELrw_GLr,
    EL0_GLrw,
    ELrx_GLrw,
    ELr_GLrw,
    ELrw_GLrw,
};

/*
 * With SPRR enabled, RWX mappings get downgraded to RW.
 */

#define SPRR_PERM(ap, val) (((u64)val) << (4 * SPRR_INDEX(ap)))

#define SPRR_DEFAULT_PERM_EL1                                                                      \
    SPRR_PERM(PERM_RO_EL0, ELrw_GLrw) | SPRR_PERM(PERM_RW_EL0, ELrw_GLrw) |                        \
        SPRR_PERM(PERM_RX_EL0, ELrx_GLrx) | SPRR_PERM(PERM_RWX_EL0, ELrw_GLrw) |                   \
        SPRR_PERM(PERM_RO, ELr_GLr) | SPRR_PERM(PERM_RW, ELrw_GLrw) |                              \
        SPRR_PERM(PERM_RX, ELrx_GLrx) | SPRR_PERM(PERM_RWX, ELrw_GLrw)

#define SPRR_DEFAULT_PERM_EL0                                                                      \
    SPRR_PERM(PERM_RO_EL0, ELr_GLr) | SPRR_PERM(PERM_RW_EL0, ELrw_GLrw) |                          \
        SPRR_PERM(PERM_RX_EL0, ELrx_GLrx) | SPRR_PERM(PERM_RWX_EL0, ELrx_GLrx) |                   \
        SPRR_PERM(PERM_RO, ELr_GLr) | SPRR_PERM(PERM_RW, ELrw_GLrw) |                              \
        SPRR_PERM(PERM_RX, ELrx_GLrx) | SPRR_PERM(PERM_RWX, ELrw_GLrw)

/*
 * aarch64 allows to configure attribute sets for up to eight different memory
 * types. we need normal memory and two types of device memory (nGnRnE and
 * nGnRE) in aura.
 * The indexes here are selected arbitrarily: A page table entry
 * contains a field to select one of these which will then be used
 * to select the corresponding memory access flags from MAIR.
 */

#define MAIR_SHIFT_NORMAL        (MAIR_IDX_NORMAL * 8)
#define MAIR_SHIFT_NORMAL_NC     (MAIR_IDX_NORMAL_NC * 8)
#define MAIR_SHIFT_DEVICE_nGnRnE (MAIR_IDX_DEVICE_nGnRnE * 8)
#define MAIR_SHIFT_DEVICE_nGnRE  (MAIR_IDX_DEVICE_nGnRE * 8)
#define MAIR_SHIFT_DEVICE_nGRE   (MAIR_IDX_DEVICE_nGRE * 8)
#define MAIR_SHIFT_DEVICE_GRE    (MAIR_IDX_DEVICE_GRE * 8)

/*
 * https://developer.arm.com/documentation/ddi0500/e/system-control/aarch64-register-descriptions/memory-attribute-indirection-register--el1
 *
 * MAIR_ATTR_NORMAL_DEFAULT sets Normal Memory, Outer Write-back non-transient,
 *                          Inner Write-back non-transient, R=1, W=1
 * MAIR_ATTR_DEVICE_nGnRnE  sets Device-nGnRnE memory
 * MAIR_ATTR_DEVICE_nGnRE   sets Device-nGnRE memory
 */
#define MAIR_ATTR_NORMAL_DEFAULT 0xffUL
#define MAIR_ATTR_NORMAL_NC      0x44UL
#define MAIR_ATTR_DEVICE_nGnRnE  0x00UL
#define MAIR_ATTR_DEVICE_nGnRE   0x04UL
#define MAIR_ATTR_DEVICE_nGRE    0x08UL
#define MAIR_ATTR_DEVICE_GRE     0x0cUL

static u64 *mmu_pt_L0;

static void mmu_publish_translation(void)
{
    sysop("dsb ishst");
    /* With TGE clear, VHE's EL1 invalidation targets guest translations. */
#ifdef ESP_STAGE2
    if (mrs(CurrentEL) == 8 && (mrs(HCR_EL2) & HCR_E2H) && !(mrs(HCR_EL2) & HCR_TGE))
#else
    if (chip_id == T6040 && mrs(CurrentEL) == 8 && (mrs(HCR_EL2) & HCR_E2H) &&
        !(mrs(HCR_EL2) & HCR_TGE))
#endif
        sysop("tlbi alle2is");
    else
        sysop("tlbi vmalle1is");
    sysop("dsb ish");
    sysop("isb");
}

static void mmu_write_descriptor(u64 *entry, u64 value, u64 from)
{
    u64 old = *entry;

    if (old == value)
        return;
    if (!mmu_active()) {
        *entry = value;
        return;
    }

    u64 daif = mrs(DAIF);
    msr(DAIF, daif | 0x3c0);

    /* Keep the table writable if its identity mapping is the block being broken. */
#ifdef ESP_STAGE2
    u64 write_addr = (u64)entry;
    if (!(from & (REGION_RWX_EL0 | REGION_RW_EL0 | REGION_RX_EL1)))
        write_addr |= REGION_RW_EL0;

    if (old & PTE_VALID) {
        write64(write_addr, 0);
        mmu_publish_translation();
        if (!value) {
            msr(DAIF, daif);
            return;
        }
    } else {
        sysop("dsb ishst");
    }
    write64(write_addr, value);
#else
    u64 *write_entry = entry;
    if (!(from & (REGION_RWX_EL0 | REGION_RW_EL0 | REGION_RX_EL1)))
        write_entry = (u64 *)((u64)entry | REGION_RW_EL0);

    if (old & PTE_VALID) {
        *write_entry = 0;
        mmu_publish_translation();
    } else {
        sysop("dsb ishst");
    }
    *write_entry = value;
#endif
    mmu_publish_translation();
    msr(DAIF, daif);
}

static u64 *mmu_pt_get_l1(u64 from, bool alloc)
{
    u64 l0idx = from >> VADDR_L0_OFFSET_BITS;
    assert(l0idx < ENTRIES_PER_L0_TABLE);
    u64 l0d = mmu_pt_L0[l0idx];

    if (L0_IS_TABLE(l0d))
        return (u64 *)(l0d & PTE_TARGET_MASK);

    if (!alloc)
        return NULL;

    u64 *l1 = (u64 *)memalign(PAGE_SIZE, ENTRIES_PER_L1_TABLE * sizeof(u64));
    assert(!IS_PTE(l0d));
    memset64(l1, 0, ENTRIES_PER_L1_TABLE * sizeof(u64));

    l0d = ((u64)l1) | FIELD_PREP(PTE_TYPE, PTE_TABLE) | PTE_VALID;
    mmu_write_descriptor(&mmu_pt_L0[l0idx], l0d, from);
    return l1;
}

static void mmu_pt_map_l1(u64 from, u64 to, u64 size)
{
    assert((from & MASK(VADDR_L1_OFFSET_BITS)) == 0);
    assert((to & PTE_TARGET_MASK & MASK(VADDR_L1_OFFSET_BITS)) == 0);
    assert((size & MASK(VADDR_L1_OFFSET_BITS)) == 0);

    bool valid = !!(to & PTE_VALID);
    if (valid)
        to |= FIELD_PREP(PTE_TYPE, PTE_BLOCK);

    for (; size; size -= BIT(VADDR_L1_OFFSET_BITS)) {
        u64 idx = (from >> VADDR_L1_OFFSET_BITS) & MASK(VADDR_L1_INDEX_BITS);
        u64 *l1 = mmu_pt_get_l1(from, valid);
        if (!l1) {
            from += BIT(VADDR_L1_OFFSET_BITS);
            if (valid)
                to += BIT(VADDR_L1_OFFSET_BITS);
            continue;
        }

        if (L1_IS_TABLE(l1[idx]))
            free((void *)(l1[idx] & PTE_TARGET_MASK));

        l1[idx] = to;
        from += BIT(VADDR_L1_OFFSET_BITS);
        if (valid)
            to += BIT(VADDR_L1_OFFSET_BITS);
    }
}

static u64 *mmu_pt_get_l2(u64 from, bool alloc)
{
    u64 *l1 = mmu_pt_get_l1(from, alloc);
    if (!l1)
        return NULL;
    u64 l1idx = (from >> VADDR_L1_OFFSET_BITS) & MASK(VADDR_L1_INDEX_BITS);
    assert(l1idx < ENTRIES_PER_L1_TABLE);
    u64 l1d = l1[l1idx];

    if (L1_IS_TABLE(l1d))
        return (u64 *)(l1d & PTE_TARGET_MASK);

    if (!alloc && !IS_PTE(l1d))
        return NULL;

    u64 *l2 = (u64 *)memalign(PAGE_SIZE, ENTRIES_PER_L2_TABLE * sizeof(u64));
    if (IS_PTE(l1d)) {
        u64 l2d = l1d;
        l2d &= ~PTE_TYPE;
        l2d |= FIELD_PREP(PTE_TYPE, PTE_BLOCK);
        for (u64 idx = 0; idx < ENTRIES_PER_L2_TABLE; idx++, l2d += BIT(VADDR_L2_OFFSET_BITS))
            l2[idx] = l2d;
    } else {
        memset64(l2, 0, ENTRIES_PER_L2_TABLE * sizeof(u64));
    }

    l1d = ((u64)l2) | FIELD_PREP(PTE_TYPE, PTE_TABLE) | PTE_VALID;
    mmu_write_descriptor(&l1[l1idx], l1d, from);
    return l2;
}

static void mmu_pt_map_l2(u64 from, u64 to, u64 size)
{
    assert((from & MASK(VADDR_L2_OFFSET_BITS)) == 0);
    assert((to & PTE_TARGET_MASK & MASK(VADDR_L2_OFFSET_BITS)) == 0);
    assert((size & MASK(VADDR_L2_OFFSET_BITS)) == 0);

    bool valid = !!(to & PTE_VALID);
    if (valid)
        to |= FIELD_PREP(PTE_TYPE, PTE_BLOCK);

    /* As for L3: one table lookup per L1 block, not per entry. */
    u64 *l2 = NULL;
    while (size) {
        u64 idx = (from >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS);
        if (!l2 || !idx) {
            l2 = mmu_pt_get_l2(from, valid);
            if (!l2) {
                u64 skip =
                    min(size, BIT(VADDR_L1_OFFSET_BITS) - (from & MASK(VADDR_L1_OFFSET_BITS)));
                from += skip;
                size -= skip;
                continue;
            }
        }

        if (L2_IS_TABLE(l2[idx]))
            free((void *)(l2[idx] & PTE_TARGET_MASK));

        l2[idx] = to;
        from += BIT(VADDR_L2_OFFSET_BITS);
        if (valid)
            to += BIT(VADDR_L2_OFFSET_BITS);
        size -= BIT(VADDR_L2_OFFSET_BITS);
    }
}

static u64 *mmu_pt_get_l3(u64 from, bool alloc)
{
    u64 *l2 = mmu_pt_get_l2(from, alloc);
    if (!l2)
        return NULL;
    u64 l2idx = (from >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS);
    assert(l2idx < ENTRIES_PER_L2_TABLE);
    u64 l2d = l2[l2idx];

    if (L2_IS_TABLE(l2d))
        return (u64 *)(l2d & PTE_TARGET_MASK);

    if (!alloc && !IS_PTE(l2d))
        return NULL;

    u64 *l3 = (u64 *)memalign(PAGE_SIZE, ENTRIES_PER_L3_TABLE * sizeof(u64));
    if (IS_PTE(l2d)) {
        u64 l3d = l2d;
        l3d &= ~PTE_TYPE;
        l3d |= FIELD_PREP(PTE_TYPE, PTE_PAGE);
        for (u64 idx = 0; idx < ENTRIES_PER_L3_TABLE; idx++, l3d += BIT(VADDR_L3_OFFSET_BITS))
            l3[idx] = l3d;
    } else {
        memset64(l3, 0, ENTRIES_PER_L3_TABLE * sizeof(u64));
    }

    l2d = ((u64)l3) | FIELD_PREP(PTE_TYPE, PTE_TABLE) | PTE_VALID;
    mmu_write_descriptor(&l2[l2idx], l2d, from);
    return l3;
}

#ifdef ESP_STAGE2
static u64 mmu_l3_span(u64 from, u64 size)
{
    return min(size, BIT(VADDR_L2_OFFSET_BITS) - (from & MASK(VADDR_L2_OFFSET_BITS)));
}

static bool mmu_can_batch_l3(u64 from, u64 size)
{
    /* Stay below the RAM aliases, including the one used for the descriptor stores. */
    if (from >= REGION_RWX_EL0 || size > REGION_RWX_EL0 - from)
        return false;
    u64 end = from + size;
    /* The image includes the boot stacks. Dynamic stacks and page tables come from the heap. */
    return !(from < (u64)_end && end > (u64)_base) &&
           !(from < heapblock_high_water() && end > heapblock_start());
}

static void mmu_l3_batch_pass(u64 from, u64 to, u64 size, bool make)
{
    bool changed = false;
    u64 page = PAGE_SIZE;
    while (size) {
        u64 span = mmu_l3_span(from, size);
        u64 idx = (from >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);
        u64 *l3 = mmu_pt_get_l3(from, false);
        if (l3) {
            for (u64 off = 0; off < span; off += page, idx++) {
                u64 old = l3[idx];
                u64 value = to ? to + off : 0;
                if (old == value || (!make && !(old & PTE_VALID)))
                    continue;
                write64((u64)&l3[idx] | REGION_RW_EL0, make ? value : 0);
                changed = true;
            }
        }
        from += span;
        if (to)
            to += span;
        size -= span;
    }
    if (changed)
        mmu_publish_translation();
}
#endif

static void mmu_pt_map_l3(u64 from, u64 to, u64 size)
{
    assert((from & MASK(VADDR_L3_OFFSET_BITS)) == 0);
    assert((to & PTE_TARGET_MASK & MASK(VADDR_L3_OFFSET_BITS)) == 0);
    assert((size & MASK(VADDR_L3_OFFSET_BITS)) == 0);

    bool valid = !!(to & PTE_VALID);
    bool active = mmu_active();
    if (valid)
        to |= FIELD_PREP(PTE_TYPE, PTE_PAGE);

#ifdef ESP_STAGE2
    if (active && (valid || !to) && mmu_can_batch_l3(from, size)) {
        u64 daif = mrs(DAIF);
        msr(DAIF, daif | 0x3c0);
        /*
         * Split blocks and publish new tables before breaking any leaves. A split can
         * grow the heap into this request, so check the live range again afterwards.
         */
        for (u64 off = 0; off < size; off += mmu_l3_span(from + off, size - off))
            mmu_pt_get_l3(from + off, valid);
        if (mmu_can_batch_l3(from, size)) {
            mmu_l3_batch_pass(from, to, size, false);
            if (valid)
                mmu_l3_batch_pass(from, to, size, true);
            msr(DAIF, daif);
            return;
        }
        msr(DAIF, daif);
    }
#endif

    /*
     * Look the L3 table up once per L2 block rather than once per page: before the MMU is on
     * every table access is uncached, and the walk costs three reads per entry.
     */
    u64 *l3 = NULL;
    while (size) {
        u64 idx = (from >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);
        if (!l3 || !idx) {
            l3 = mmu_pt_get_l3(from, valid);
            if (!l3) {
                u64 skip =
                    min(size, BIT(VADDR_L2_OFFSET_BITS) - (from & MASK(VADDR_L2_OFFSET_BITS)));
                from += skip;
                size -= skip;
                continue;
            }
        }

        if (active)
            mmu_write_descriptor(&l3[idx], to, from);
        else
            l3[idx] = to;
        from += BIT(VADDR_L3_OFFSET_BITS);
        if (valid)
            to += BIT(VADDR_L3_OFFSET_BITS);
        size -= BIT(VADDR_L3_OFFSET_BITS);
    }
}

/*
 * iBoot can arm CTRR_C and CTRR_D over physical ranges that L2 blocks would cover: on T8152 it
 * arms CTRR_C over the 48 KiB below its top_of_kernel_data, above the boot object. A secondary CPU
 * takes an address size fault on an L2 block whose output range contains an armed range, through
 * any of the RAM's virtual aliases, so mmu_map() builds those blocks from L3 pages, as it does for
 * the firmware's read-only range. The ranges are read once, and only with locked Apple system
 * registers, as kboot reads them; an absent or unarmed range changes nothing.
 */
static struct {
    u64 start, end;
} mmu_ctrr[2];
static int mmu_ctrr_count = -1;

static int mmu_ctrr_ranges(void)
{
    static const enum ctxr_range ranges[] = {CTRR_RANGE_C, CTRR_RANGE_D};
    static const char names[] = {'C', 'D'};
    u64 start, end;

    if (mmu_ctrr_count >= 0)
        return mmu_ctrr_count;
    mmu_ctrr_count = 0;
    if (cpu_features->apple_sysregs_unlocked)
        return 0;
    for (size_t i = 0; i < ARRAY_SIZE(ranges); i++) {
        if (!ctxr_range(ranges[i], &start, &end) || end <= start)
            continue;
        mmu_ctrr[mmu_ctrr_count].start = start;
        mmu_ctrr[mmu_ctrr_count].end = end;
        mmu_ctrr_count++;
        printf("MMU: L3 pages over CTRR_%c [0x%lx, 0x%lx)\n", names[i], start, end);
    }
    return mmu_ctrr_count;
}

static bool mmu_holds_ctrr(u64 target, u64 size)
{
    for (int i = 0; i < mmu_ctrr_count; i++)
        if (target < mmu_ctrr[i].end && target + size > mmu_ctrr[i].start)
            return true;
    return false;
}

int mmu_map(u64 from, u64 to, u64 size)
{
    u64 chunk;
    bool valid = !!(to & PTE_VALID);
    if (from & MASK(VADDR_L3_OFFSET_BITS) || size & MASK(VADDR_L3_OFFSET_BITS))
        return -1;

#ifdef ESP_STAGE2
    if (mmu_active()) {
        mmu_pt_map_l3(from, to, size);
        return 0;
    }
#endif

    // Map L3 until L2-aligned or reached end of mapping
    u64 boundary_l2 = ALIGN_UP(from, MASK(VADDR_L2_OFFSET_BITS));
    // CPU CTRR doesn't like L2 mappings crossing CTRR boundaries!
    // Map everything below the aura base as L3 (armed CTRR ranges above it: see below)
    if (boundary_l2 >= ram_base && boundary_l2 < (u64)_base)
        boundary_l2 = ALIGN_UP((u64)_base, MASK(VADDR_L2_OFFSET_BITS));

    chunk = min(size, boundary_l2 - from);
    if (chunk) {
        mmu_pt_map_l3(from, to, chunk);
        from += chunk;
        if (valid)
            to += chunk;
        size -= chunk;
    }

    // 16K does not support L1 blocks without FEAT_LPA2. The CTRR split below relies on that: it
    // checks L2 blocks only, so a 4K build would map an armed CTRR range here with an L1 block.
#ifdef ESP_STAGE2
    if (!is_16k() && chip_id != T8140) {
#else
    if (!mmu_active() && !is_16k() && chip_id != T8140) {
#endif
        // Map L2 until L1-aligned or reached end of mapping
        u64 boundary_l1 = ALIGN_UP(from, MASK(VADDR_L1_OFFSET_BITS));
        chunk = min(ALIGN_DOWN(size, MASK(VADDR_L1_OFFSET_BITS)), boundary_l1 - from);
        if (chunk) {
            mmu_pt_map_l2(from, to, chunk);
            from += chunk;
            if (valid)
                to += chunk;
            size -= chunk;
        }

        // L1 mappings
        chunk = ALIGN_DOWN(size, MASK(VADDR_L1_OFFSET_BITS));
        if (chunk && (to & VADDR_L1_ALIGN_MASK) == 0) {
            mmu_pt_map_l1(from, to, chunk);
            from += chunk;
            if (valid)
                to += chunk;
            size -= chunk;
        }
    }

    // L2 mappings
    chunk = ALIGN_DOWN(size, MASK(VADDR_L2_OFFSET_BITS));
#ifdef ESP_STAGE2
    if (chunk && (to & VADDR_L2_ALIGN_MASK) == 0) {
#else
    if (!mmu_active() && chunk && (to & VADDR_L2_ALIGN_MASK) == 0) {
#endif
        u64 ro_start, ro_end;
        bool split_ro = valid && memory_fw_ro_range(&ro_start, &ro_end) > 0;
        bool split_ctrr = valid && mmu_ctrr_ranges() > 0;
        u64 block_size = BIT(VADDR_L2_OFFSET_BITS);

        if (!split_ro && !split_ctrr) {
            mmu_pt_map_l2(from, to, chunk);
        } else {
            /* One call per run of plain blocks: a call per block costs far more than its entry
             * while every stack access is uncached (before the MMU is on). */
            u64 run = 0;
            for (u64 offset = 0; offset < chunk; offset += block_size) {
                u64 target = (to + offset) & PTE_TARGET_MASK;
                bool ro = split_ro && target < ro_end && target + block_size > ro_start;
                if (!ro && !(split_ctrr && mmu_holds_ctrr(target, block_size)))
                    continue;
                if (offset > run)
                    mmu_pt_map_l2(from + run, to + run, offset - run);
                if (ro)
                    printf("MMU: splitting firmware RO block at 0x%lx\n", target);
                mmu_pt_map_l3(from + offset, to + offset, block_size);
                run = offset + block_size;
            }
            if (chunk > run)
                mmu_pt_map_l2(from + run, to + run, chunk - run);
        }
        from += chunk;
        if (valid)
            to += chunk;
        size -= chunk;
    }

    // L3 mappings to end
    if (size) {
        mmu_pt_map_l3(from, to, size);
    }

    return 0;
}

static void mmu_init_pagetables(void)
{
    mmu_pt_L0 = memalign(PAGE_SIZE, sizeof(u64) * ENTRIES_PER_L0_TABLE);
    memset64(mmu_pt_L0, 0, sizeof(u64) * ENTRIES_PER_L0_TABLE);
    return;
}

void mmu_add_mapping(u64 from, u64 to, size_t size, u8 attribute_index, u64 perms)
{
    if (mmu_map(from,
                to | PTE_MAIR_IDX(attribute_index) | PTE_ACCESS | PTE_VALID | PTE_SH_OS | perms,
                size) < 0)
        panic("Failed to add MMU mapping 0x%lx -> 0x%lx (0x%lx)\n", from, to, size);
#ifndef ESP_STAGE2

    if (mmu_active()) {
        sysop("dsb ishst");
        sysop("tlbi vmalle1is");
        sysop("dsb ish");
        sysop("isb");
    }
#endif
}

/*
 * Make this side's own page-table changes visible in the regime it runs in.  mmu_add_mapping()
 * issues `tlbi vmalle1is`, which at EL2 with HCR_EL2.{E2H,TGE} = {1,0} (the hypervisor once
 * hv_init() ran) targets the guest's EL1&0 entries, not the EL2&0 ones this code translates
 * through: a stale block translation would keep the old memory attributes.  Here the EL2&0
 * entries go too (all of them: only this side's own translations, never a DART's).
 */
void mmu_flush_own_tlb(void)
{
    sysop("dsb ishst");
    if (mrs(CurrentEL) == 8)
        sysop("tlbi alle2is");
    else
        sysop("tlbi vmalle1is");
    sysop("dsb ish");
    sysop("isb");
}

/*
 * The MAIR attribute byte this side's stage-1 read translation of `va` uses now (AT S1E2R at
 * EL2, S1E1R otherwise), or -1 when it faults.  PAR_EL1 is restored, interrupts are masked for
 * the walk.
 */
int mmu_probe_attr(u64 va)
{
    u64 daif = mrs(DAIF);
    msr(DAIF, daif | 0x3c0);
    u64 save = mrs(PAR_EL1);
    if (mrs(CurrentEL) == 8)
        __asm__ volatile("at s1e2r, %0" : : "r"(va));
    else
        __asm__ volatile("at s1e1r, %0" : : "r"(va));
    sysop("isb");
    u64 par = mrs(PAR_EL1);
    msr(PAR_EL1, save);
    sysop("isb");
    msr(DAIF, daif);
    if (par & 1)
        return -1;
    return (int)(par >> 56);
}

void mmu_rm_mapping(u64 from, size_t size)
{
    if (mmu_map(from, 0, size) < 0)
        panic("Failed to rm MMU mapping at 0x%lx (0x%lx)\n", from, size);
}

static void mmu_map_mmio(void)
{
    int node = adt_path_offset(adt, "/arm-io");
    if (node < 0) {
        printf("MMU: ARM-IO node not found!\n");
        return;
    }
    u32 ranges_len;
    const u32 *ranges = adt_getprop(adt, node, "ranges", &ranges_len);
    if (!ranges) {
        printf("MMU: Failed to get ranges property!\n");
        return;
    }
    // Assume all cell counts are 2 (64bit)
    int range_cnt = ranges_len / 24;
    while (range_cnt--) {
        u64 bus = ranges[2] | ((u64)ranges[3] << 32);
        u64 size = ranges[4] | ((u64)ranges[5] << 32);

        /* T2 is really stupid */
        if (chip_id == T8012)
            size = ALIGN_UP(size, PAGE_SIZE);

        mmu_add_mapping(bus, bus, size, MAIR_IDX_DEVICE_nGnRnE, PERM_RW_EL0);
        ranges += 6;
    }
}

static void mmu_remap_ranges(void)
{

    int node = adt_path_offset(adt, "/defaults");
    if (node < 0) {
        printf("MMU: defaults node not found!\n");
        return;
    }
    u32 ranges_len;
    const u32 *ranges = adt_getprop(adt, node, "pmap-io-ranges", &ranges_len);
    if (!ranges) {
        printf("MMU: Failed to get pmap-io-ranges property!\n");
        return;
    }
    int range_cnt = ranges_len / 24;
    while (range_cnt--) {
        u64 addr = ranges[0] | ((u64)ranges[1] << 32);
        u64 size = ranges[2] | ((u64)ranges[3] << 32);
        u32 flags = ranges[4];

        // TODO: is this the right logic?
        if ((flags >> 28) == 8) {
            printf("MMU: Adding Device-nGnRE mapping at 0x%lx (0x%lx)\n", addr, size);
            mmu_add_mapping(addr, addr, size, MAIR_IDX_DEVICE_nGnRE, PERM_RW_EL0);
        } else if (flags == 0x60004016) {
            printf("MMU: Adding Normal-NC mapping at 0x%lx (0x%lx)\n", addr, size);
            mmu_add_mapping(addr, addr, size, MAIR_IDX_NORMAL_NC, PERM_RW_EL0);
        }

        ranges += 6;
    }
}

void mmu_map_framebuffer(u64 addr, size_t size)
{
    printf("MMU: Adding Normal-NC mapping at 0x%lx (0x%zx) for framebuffer\n", addr, size);
    dc_civac_range((void *)addr, size);
    mmu_add_mapping(addr, addr, size, MAIR_IDX_NORMAL_NC, PERM_RW_EL0);
}

static void mmu_remap_smp_shared(void)
{
    /* T8152 secondaries enable their MMU before publishing the handshake. */
    if (chip_id == T8152)
        return;
    extern u8 _smp_shared_start[], _smp_shared_end[];

    mmu_map_uncached((u64)_smp_shared_start, _smp_shared_end - _smp_shared_start);
}

void mmu_map_uncached(u64 base, u64 size)
{
    /*
     * Make sure there is absolutely no mapping anywhere that tries to access this area
     * through caches to prevent mismatched views of memory between cores that run with
     * MMU off vs. on.
     */
    mmu_add_mapping(base, base, size, MAIR_IDX_DEVICE_nGnRnE, PERM_RW);
    mmu_add_mapping(base | REGION_RWX_EL0, base, size, MAIR_IDX_DEVICE_nGnRnE, PERM_RW_EL0);
    mmu_add_mapping(base | REGION_RW_EL0, base, size, MAIR_IDX_DEVICE_nGnRnE, PERM_RW_EL0);
    mmu_add_mapping(base | REGION_RX_EL1, base, size, MAIR_IDX_DEVICE_nGnRnE, PERM_RW_EL0);
}

static void mmu_add_default_mappings(void)
{
    ram_base = ALIGN_DOWN(cur_boot_args.phys_base, BIT(32));
    uint64_t ram_size = cur_boot_args.mem_size + cur_boot_args.phys_base - ram_base;
    ram_size = ALIGN_DOWN(ram_size, PAGE_SIZE);

    printf("MMU: RAM base: 0x%lx\n", ram_base);
    printf("MMU: Top of normal RAM: 0x%lx\n", ram_base + ram_size);

    mmu_map_mmio();

    /*
     * Create identity mapping for RAM from 0x08_0000_0000
     * With SPRR enabled, this becomes RW.
     * This range includes all real RAM, including carveouts
     */
    mmu_add_mapping(ram_base, ram_base, mem_size_actual, MAIR_IDX_NORMAL, PERM_RWX);

    /*
     * Unmap carveout regions. A failure is fatal on every chip: it leaves firmware-owned TZ memory
     * mapped RWX. mcc_unmap_carveouts() returns 0 when it unmapped every range it found:
     * - MCC TZ registers known: every enabled TZ window, when the windows lie in RAM and cover
     *   the ADT's region-id-2 and region-id-4 (or the ADT has no usable list to compare);
     * - otherwise, with /arm-io/mcc in the ADT: region-id-2 and region-id-4 from
     *   /chosen/carveout-memory-map, both required (a missing or bad one returns -1);
     * - no /arm-io/mcc (A7-A11, T2): whichever of those ranges the ADT carries, none required.
     */
    if (mcc_unmap_carveouts())
        panic("MMU: Firmware carveouts are unavailable\n");

    /*
     * Remap aura executable code as RX.
     */
    mmu_add_mapping((u64)_base, (u64)_base, (u64)_rodata_end - (u64)_base, MAIR_IDX_NORMAL,
                    PERM_RX_EL0);

    /*
     * Make guard page at the end of the main stack
     */
    mmu_rm_mapping((u64)_stack_top, PAGE_SIZE);

    /*
     * Create mapping for RAM from 0x88_0000_0000,
     * read/writable/exec by EL0 (but not executable by EL1)
     * With SPRR enabled, this becomes RX_EL0.
     */
    mmu_add_mapping(ram_base | REGION_RWX_EL0, ram_base, ram_size, MAIR_IDX_NORMAL, PERM_RWX_EL0);
    /*
     * Create mapping for RAM from 0x98_0000_0000,
     * read/writable by EL0 (but not executable by EL1)
     * With SPRR enabled, this becomes RW_EL0.
     */
    mmu_add_mapping(ram_base | REGION_RW_EL0, ram_base, ram_size, MAIR_IDX_NORMAL, PERM_RW_EL0);
    /*
     * Create mapping for RAM from 0xa8_0000_0000,
     * read/executable by EL1
     * This allows executing from dynamic regions in EL1
     */
    mmu_add_mapping(ram_base | REGION_RX_EL1, ram_base, ram_size, MAIR_IDX_NORMAL, PERM_RX_EL0);

    /*
     * Create four separate full mappings of MMIO space, with different access types
     */
    mmu_add_mapping(0xc000000000, 0x0000000000, 0x0800000000, MAIR_IDX_DEVICE_GRE, PERM_RW_EL0);
    mmu_add_mapping(0xd000000000, 0x0000000000, 0x0800000000, MAIR_IDX_DEVICE_nGRE, PERM_RW_EL0);
    mmu_add_mapping(0xe000000000, 0x0000000000, 0x0800000000, MAIR_IDX_DEVICE_nGnRnE, PERM_RW_EL0);
    mmu_add_mapping(0xf000000000, 0x0000000000, 0x0800000000, MAIR_IDX_DEVICE_nGnRE, PERM_RW_EL0);

    /*
     * Handle pmap-ranges
     */
    mmu_remap_ranges();
    mmu_remap_smp_shared();
}

static void mmu_configure(void)
{
    msr(MAIR_EL1, (MAIR_ATTR_NORMAL_DEFAULT << MAIR_SHIFT_NORMAL) |
                      (MAIR_ATTR_DEVICE_nGnRnE << MAIR_SHIFT_DEVICE_nGnRnE) |
                      (MAIR_ATTR_DEVICE_nGnRE << MAIR_SHIFT_DEVICE_nGnRE) |
                      (MAIR_ATTR_NORMAL_NC << MAIR_SHIFT_NORMAL_NC));
    msr(TCR_EL1, FIELD_PREP(TCR_IPS, TCR_IPS_4TB) |
                     FIELD_PREP(TCR_TG1, is_16k() ? TCR_TG1_16K : TCR_TG1_4K) |
                     FIELD_PREP(TCR_SH1, TCR_SH1_IS) | FIELD_PREP(TCR_ORGN1, TCR_ORGN1_WBWA) |
                     FIELD_PREP(TCR_IRGN1, TCR_IRGN1_WBWA) | FIELD_PREP(TCR_T1SZ, TCR_T1SZ_48BIT) |
                     FIELD_PREP(TCR_TG0, is_16k() ? TCR_TG0_16K : TCR_TG0_4K) |
                     FIELD_PREP(TCR_SH0, TCR_SH0_IS) | FIELD_PREP(TCR_ORGN0, TCR_ORGN0_WBWA) |
                     FIELD_PREP(TCR_IRGN0, TCR_IRGN0_WBWA) | FIELD_PREP(TCR_T0SZ, TCR_T0SZ_48BIT));

    msr(TTBR0_EL1, (uintptr_t)mmu_pt_L0);
    msr(TTBR1_EL1, (uintptr_t)mmu_pt_L0);

    // Armv8-A Address Translation, 100940_0101_en, page 28
    sysop("dsb ishst");
    sysop("tlbi vmalle1is");
    sysop("dsb ish");
    sysop("isb");
}

static void mmu_init_sprr(void)
{
    msr_sync(SYS_IMP_APL_SPRR_CONFIG_EL1, 1);
    msr_sync(SYS_IMP_APL_SPRR_PERM_EL0, SPRR_DEFAULT_PERM_EL0);
    msr_sync(SYS_IMP_APL_SPRR_PERM_EL1, SPRR_DEFAULT_PERM_EL1);
    msr_sync(SYS_IMP_APL_SPRR_CONFIG_EL1, 0);
}

void mmu_init(void)
{
    printf("MMU: Initializing...\n");

    if (read_sctlr() & SCTLR_M) {
        printf("MMU: already initialized.\n");
        return;
    }

    if (memory_fw_ro_range(NULL, NULL) < 0)
        panic("MMU: invalid T8140 firmware RO range\n");

    mmu_init_pagetables();
    mmu_add_default_mappings();
    mmu_configure();
    if (mmu_uses_sprr())
        mmu_init_sprr();

    // Enable EL0 memory access by EL1
    if (supports_pan())
        msr(PAN, 0);

    sysop("dmb sy");

    // RES1 bits
    u64 sctlr = SCTLR_LSMAOE | SCTLR_nTLSMD | SCTLR_TSCXT | SCTLR_ITD;
    // Configure translation
    sctlr |= SCTLR_I | SCTLR_C | SCTLR_M | SCTLR_SPAN;

    printf("MMU: SCTLR_EL1: %lx -> %lx\n", mrs(SCTLR_EL1), sctlr);
    write_sctlr(sctlr);
    printf("MMU: running with MMU and caches enabled!\n");
}

void mmu_publish_secondary(void)
{
    if (mmu_pt_L0)
        dc_cvac_range(mmu_pt_L0, PAGE_SIZE);
    dc_cvac_range(&mmu_pt_L0, sizeof(mmu_pt_L0));
    sysop("dsb sy");
}

void mmu_init_secondary_local(void)
{
    mmu_configure();
    if (mmu_uses_sprr())
        mmu_init_sprr();

    // Enable EL0 memory access by EL1
    if (supports_pan())
        msr(PAN, 0);

    sysop("dmb sy");

    // RES1 bits
    u64 sctlr = SCTLR_LSMAOE | SCTLR_nTLSMD | SCTLR_TSCXT | SCTLR_ITD;
    // Configure translation
    sctlr |= SCTLR_I | SCTLR_C | SCTLR_M | SCTLR_SPAN;

    /*
     * aura issues #463 and #480 show that we sometimes crash with an invalid LR restored from
     * a previous stackframe when returning from this function. The invalid value comes from this
     * same core which points to some caching or load/store ordering issue.
     * Two possible causes:
     * 1) Until this point, this core's stack was only ever accessed as Device-nGnRnE since
     *    both MMU and caches were off. These are treated as outer sharable.
     *    Once we switch SCTRL.{C,M} on, any subsequent load is now Normal-NB and goes through
     *    the caches. Without any barries inbetween, these loads are specifically not ordered
     *    against the previous stores which may not have completed all the way to DRAM and result
     *    in stale loads. Adding a dsb sy ensures all these stores are completed before we turn
     *    on the MMU.
     * 2) Additionally, this core's stack is already mapped as Normal memory for at least the
     *    primary core and while it's not accessed directly there might still be speculative loads
     *    at just the wrong time resulting in a stale cache line with the previous stack frame.
     *    Invalidate the cache for our stack before enabling the MMU to prevent this.
     * It's not clear which of these two actually caused the issue because dsb sy already seems to
     * prevent it and that barrier is required after the cache invalidation anyway. Let's just do
     * both to be safe since this code only runs once after a core is started for the first time.
     */
    sysop("dsb sy"); // ensure all stores to RAM with Device-nGnRnE semantics are completed
    dc_ivac_range(smp_secondary_stack(smp_id()), SECONDARY_STACK_SIZE);
    sysop("dsb sy"); // ensure cache invalidation is completed

    write_sctlr(sctlr);
}

int mmu_init_secondary(int cpu)
{
    int ret = smp_call4(cpu, mmu_init_secondary_local, 0, 0, 0, 0);
    if (ret)
        return ret;
    return smp_wait(cpu, NULL);
}

void mmu_shutdown(void)
{
    fb_console_reserve_lines(3);
    printf("MMU: shutting down...\n");
    u64 sctlr = read_sctlr() & ~(SCTLR_C | SCTLR_M);
    write_sctlr(sctlr);
    printf("MMU: shutdown successful, clearing caches\n");
    dcsw_op_all(DCSW_OP_DCCISW);
    write_sctlr(sctlr & ~SCTLR_I);
    sysop("ic iallu");
    sysop("dsb sy");
    sysop("isb");
}

u64 mmu_disable(void)
{
    u64 sctlr_old = read_sctlr();
    if (!(sctlr_old & SCTLR_M))
        return sctlr_old;

    u64 sctlr = sctlr_old & ~(SCTLR_C | SCTLR_M);
    write_sctlr(sctlr);
    dcsw_op_all(DCSW_OP_DCCISW);
    write_sctlr(sctlr & ~SCTLR_I);
    sysop("ic iallu");
    sysop("dsb sy");
    sysop("isb");

    return sctlr_old;
}

void mmu_restore(u64 state)
{
    sysop("dsb sy"); // complete Device-nGnRnE stores (e.g. ADT proxy reservation) first
    write_sctlr(state);
}
