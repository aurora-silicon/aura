/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "dart.h"
#include "adt.h"
#include "assert.h"
#include "devicetree.h"
#include "malloc.h"
#include "memory.h"
#include "string.h"
#include "utils.h"

#include "libfdt/libfdt.h"

#define DART_T8020_CONFIG      0x60
#define DART_T8020_CONFIG_LOCK BIT(15)

#define DART_T8020_ERROR              0x40
#define DART_T8020_ERROR_STREAM_SHIFT 24
#define DART_T8020_ERROR_STREAM_MASK  0xf
#define DART_T8020_ERROR_CODE_MASK    0xffffff
#define DART_T8020_ERROR_FLAG         BIT(31)
#define DART_T8020_ERROR_READ_FAULT   BIT(4)
#define DART_T8020_ERROR_WRITE_FAULT  BIT(3)
#define DART_T8020_ERROR_NO_PTE       BIT(2)
#define DART_T8020_ERROR_NO_PMD       BIT(1)
#define DART_T8020_ERROR_NO_TTBR      BIT(0)

#define DART_T8020_STREAM_SELECT 0x34

#define DART_T8020_STREAM_COMMAND            0x20
#define DART_T8020_STREAM_COMMAND_BUSY       BIT(2)
#define DART_T8020_STREAM_COMMAND_INVALIDATE BIT(20)

#define DART_T8020_STREAM_COMMAND_BUSY_TIMEOUT 100

#define DART_T8020_STREAM_REMAP 0x80

#define DART_T8020_ERROR_ADDR_HI 0x54
#define DART_T8020_ERROR_ADDR_LO 0x50

#define DART_T8020_ENABLED_STREAMS 0xfc

#define DART_T8020_TCR_OFF              0x100
#define DART_T8020_TCR_TRANSLATE_ENABLE BIT(7)
#define DART_T8020_TCR_BYPASS_DART      BIT(8)
#define DART_T8020_TCR_BYPASS_DAPF      BIT(12)

#define DART_T8020_TTBR_OFF   0x200
#define DART_T8020_TTBR_VALID BIT(31)
#define DART_T8020_TTBR_ADDR  GENMASK(30, 0)
#define DART_T8020_TTBR_SHIFT 12

#define DART_PTE_OFFSET_SHIFT     14
#define DART_PTE_SP_START         GENMASK(63, 52)
#define DART_PTE_SP_END           GENMASK(51, 40)
#define DART_T8020_PTE_OFFSET     GENMASK(39, 14)
#define DART_T6000_PTE_OFFSET     GENMASK(39, 10)
#define DART_T8020_PTE_DISABLE_SP BIT(1)
#define DART_T6000_PTE_REALTIME   BIT(1)
#define DART_PTE_VALID            BIT(0)

#define DART_T8110_TTBR_OFF   0x1400
#define DART_T8110_TTBR_VALID BIT(0)
#define DART_T8110_TTBR_ADDR  GENMASK(29, 2)
#define DART_T8110_TTBR_SHIFT 14

#define DART_T8110_TCR_OFF              0x1000
#define DART_T8110_TCR_REMAP            GENMASK(11, 8)
#define DART_T8110_TCR_REMAP_EN         BIT(7)
#define DART_T8110_TCR_FOUR_LEVEL       BIT(3)
#define DART_T8110_TCR_BYPASS_DAPF      BIT(2)
#define DART_T8110_TCR_BYPASS_DART      BIT(1)
#define DART_T8110_TCR_TRANSLATE_ENABLE BIT(0)

#define DART_T8110_TLB_CMD              0x80
#define DART_T8110_TLB_CMD_BUSY         BIT(31)
#define DART_T8110_TLB_CMD_V2_FLUSH     BIT(15)
#define DART_T8110_TLB_CMD_OP           GENMASK(10, 8)
#define DART_T8110_TLB_CMD_OP_FLUSH_ALL 0
#define DART_T8110_TLB_CMD_OP_FLUSH_SID 1
#define DART_T8110_TLB_CMD_STREAM       GENMASK(7, 0)

#define DART_T8110_PARAMS2           0x4
#define DART_T8110_PARAMS2_BYPASS    BIT(0)
#define DART_T8110_PARAMS2_CTC_FLUSH BIT(4)

#define DART_T8110_PARAMS3          0x8
#define DART_T8110_PARAMS3_VER_MASK 0xfffU
#ifdef AURA_WINDOWS
#define DART_T8110_PARAMS3_VA_WIDTH GENMASK(21, 16)
#endif

#define DART_T8110_PARAMS4          0xc
#define DART_T8110_PARAMS4_NUM_SIDS GENMASK(8, 0)

#define DART_T8110_PROTECT          0x200
#define DART_T8110_PROTECT_TTBR_TCR BIT(0)

#define DART_T8110_CTC_FLUSH 0x600

#define DART_T8110_ENABLE_STREAMS  0xc00
#define DART_T8110_DISABLE_STREAMS 0xc20

#define DART_MAX_TTBR_COUNT 4

/* A three-table stream translates 42 bits, as Linux's io-pgtable-dart walks a 42-bit input space:
 * root index bits 41:36, then 35:25 and 35:14 as on a two-table stream. */
#define DART_THREE_TABLE_IOVA_MASK    GENMASK(41, 0)
#define DART_THREE_TABLE_ROOT_ENTRIES 64

#define DART_GEN3_PTE_OFFSET GENMASK(37, 10)
#define DART_GEN3_ROUTE      0x4604

/* Low word of the 128-bit TLBI aperture payload. */
#define DART_GEN3_TLBI_OP_SID     BIT(60)
#define DART_GEN3_TLBI_OP_RANGE   (BIT(60) | BIT(61))
#define DART_GEN3_TLBI_ADDR       GENMASK(41, 14)
#define DART_GEN3_TLBI_ROUTE      GENMASK(59, 56)
#define DART_GEN3_TLBI_SID        GENMASK(55, 48)
#define DART_GEN3_TLBI_TIMEOUT_US 1000

#define DART_TCR(dart) (dart->regs + dart->params->tcr_off + 4 * dart->device)
#define DART_TTBR(dart, idx)                                                                       \
    (dart->regs + dart->params->ttbr_off + 4 * dart->params->ttbr_count * dart->device + 4 * idx)

struct dart_params {
    int sid_count;

    u64 pte_flags;
    u64 offset_mask;

    u64 tcr_enabled;
    u64 tcr_disabled;
    u64 tcr_off;

    u64 ttbr_valid;
    u64 ttbr_addr;
    u64 ttbr_shift;
    u64 ttbr_off;
    int ttbr_count;

    void (*tlb_invalidate)(dart_dev_t *dart);
    /* Optional: only what [iova, iova + len) translates to. */
    void (*tlb_invalidate_range)(dart_dev_t *dart, uintptr_t iova, size_t len);
};

struct dart_dev {
    /* A TLB invalidation timed out: the DART may still translate through
     * entries software has changed, so nothing it can reach may be freed. */
    bool failed;
    bool locked;
    bool keep;
    bool legacy_mutable;
    /* The stream walks three tables (T8110 TCR four-level, counting the TTBR level): the root is
     * indexed by IOVA bits 41:36 and points to tables indexed by bits 35:25. */
    bool three_tables;
    uintptr_t regs;
    u8 device;
    enum dart_type_t type;
    const struct dart_params *params;
    u64 vm_base;
    uintptr_t tlbi_aperture;
    u8 tlbi_route;

    u64 *l1[DART_MAX_TTBR_COUNT];
};

/* A retained display root can outlive its software handle. Record every table
 * the display view publishes into an inherited root before publication, and
 * reserve it at handoff. */
#ifdef AURA_WINDOWS
#define LEGACY_L2_MAX_PAGES 64
#else
#define LEGACY_L2_MAX_PAGES 32
#endif
static u64 legacy_l2_pages[LEGACY_L2_MAX_PAGES];
static size_t legacy_l2_count;

static void dart_untrack_legacy_l2(u64 *l2)
{
    u64 addr = (u64)l2;

    for (size_t i = 0; i < legacy_l2_count; i++) {
        if (legacy_l2_pages[i] == addr) {
            legacy_l2_pages[i] = legacy_l2_pages[--legacy_l2_count];
            legacy_l2_pages[legacy_l2_count] = 0;
            return;
        }
    }
}

static bool dart_is_tracked_legacy_l2(const u64 *l2)
{
    u64 addr = (u64)l2;

    for (size_t i = 0; i < legacy_l2_count; i++) {
        if (legacy_l2_pages[i] == addr)
            return true;
    }
    return false;
}

/*
 * The table indexed by IOVA bits 35:25 under top-level entry @top: the TTBR's root for a
 * two-table stream, or the table the root's entry @top points to for a three-table one. With
 * @create, a missing one under a three-table root is allocated, recorded for reservation (the root
 * outlives this handle) and published. NULL if there is none.
 */
static u64 *dart_l1_at(dart_dev_t *dart, u32 top, bool create)
{
    if (!dart->three_tables)
        return (int)top < dart->params->ttbr_count ? dart->l1[top] : NULL;
    if (top >= DART_THREE_TABLE_ROOT_ENTRIES || !dart->l1[0])
        return NULL;

    u64 *entry = &dart->l1[0][top];
    if (*entry & DART_PTE_VALID)
        return (u64 *)(FIELD_GET(dart->params->offset_mask, *entry) << DART_PTE_OFFSET_SHIFT);
    if (!create)
        return NULL;
#ifdef AURA_WINDOWS
    bool track = dart->legacy_mutable || dart->locked || dart->keep;
    if (track && legacy_l2_count >= LEGACY_L2_MAX_PAGES) {
        printf("dart[%lx %u]: table pool full (%zu/%d) root[%u]\n", dart->regs, dart->device,
               legacy_l2_count, LEGACY_L2_MAX_PAGES, top);
        return NULL;
    }
    u64 *tbl = memalign(SZ_16K, SZ_16K);
    if (!tbl)
        return NULL;
    u64 offset = FIELD_PREP(dart->params->offset_mask, ((u64)tbl) >> DART_PTE_OFFSET_SHIFT);
    if ((FIELD_GET(dart->params->offset_mask, offset) << DART_PTE_OFFSET_SHIFT) != (u64)tbl) {
        free(tbl);
        return NULL;
    }
    memset(tbl, 0, SZ_16K);
    dc_cvac_range(tbl, SZ_16K);
    if (track)
        legacy_l2_pages[legacy_l2_count++] = (u64)tbl;
    dma_wmb();
    *entry = offset | DART_PTE_VALID;
    dc_cvac_range(entry, sizeof(*entry));
    return tbl;
#else
    if (legacy_l2_count >= LEGACY_L2_MAX_PAGES) {
        printf("dart[%lx %u]: table pool full (%zu/%d) root[%u]\n", dart->regs, dart->device,
               legacy_l2_count, LEGACY_L2_MAX_PAGES, top);
        return NULL;
    }
    u64 *tbl = memalign(SZ_16K, SZ_16K);
    if (!tbl)
        return NULL;
    u64 offset = FIELD_PREP(dart->params->offset_mask, ((u64)tbl) >> DART_PTE_OFFSET_SHIFT);
    if ((FIELD_GET(dart->params->offset_mask, offset) << DART_PTE_OFFSET_SHIFT) != (u64)tbl) {
        free(tbl);
        return NULL;
    }
    memset(tbl, 0, SZ_16K);
    legacy_l2_pages[legacy_l2_count++] = (u64)tbl;
    dma_wmb();
    *entry = offset | DART_PTE_VALID;
    return tbl;
#endif
}

/* The top-level entry for @iova: its TTBR on a two-table stream (bits 37:36), its root index on a
 * three-table one (bits 41:36; nothing above them). */
static bool dart_top_index(dart_dev_t *dart, uintptr_t iova, u32 *top)
{
    if (dart->three_tables) {
        if (iova & ~DART_THREE_TABLE_IOVA_MASK)
            return false;
        *top = iova >> 36;
        return true;
    }
    *top = (iova >> 36) & 0x3;
    return true;
}

static u32 dart_top_count(dart_dev_t *dart)
{
    return dart->three_tables ? DART_THREE_TABLE_ROOT_ENTRIES : (u32)dart->params->ttbr_count;
}

/* The IOVA bits this stream's tables translate. */
u64 dart_iova_mask(dart_dev_t *dart)
{
    return dart && dart->three_tables ? DART_THREE_TABLE_IOVA_MASK : GENMASK(35, 0);
}

/* On T8152 a locked Gen3 stream keeps its configuration (TTBR/TCR/stream
 * select) out of reach, but its page tables are ordinary memory and firmware
 * expects the AP side to add translations (RTKit buffers, __OS_LOG): on 26A434
 * iBoot hands the J873g DCP DARTs over locked with those unmapped. Every other
 * locked Gen3 DART stays read-only. */
static inline bool dart_locked_pt_writable(dart_dev_t *dart)
{
    return chip_id == T8152 && dart->type == DART_GEN3;
}

static void dart_t8020_tlb_invalidate(dart_dev_t *dart)
{
    if (dart->failed)
        return;
    write32(dart->regs + DART_T8020_STREAM_SELECT, BIT(dart->device));

    /* ensure that the DART can see the updated pagetables before invalidating */
    dma_wmb();
    write32(dart->regs + DART_T8020_STREAM_COMMAND, DART_T8020_STREAM_COMMAND_INVALIDATE);

    if (poll32(dart->regs + DART_T8020_STREAM_COMMAND, DART_T8020_STREAM_COMMAND_BUSY, 0, 100)) {
        printf("dart: DART_T8020_STREAM_COMMAND_BUSY did not clear.\n");
        dart->failed = true;
    }
}

static void dart_t8110_tlb_invalidate(dart_dev_t *dart)
{
    if (dart->failed)
        return;
    /* ensure that the DART can see the updated pagetables before invalidating */
    dma_wmb();
#ifdef AURA_WINDOWS
    u32 ver = read32(dart->regs + DART_T8110_PARAMS3) & DART_T8110_PARAMS3_VER_MASK;
    u32 cmd = FIELD_PREP(DART_T8110_TLB_CMD_OP, DART_T8110_TLB_CMD_OP_FLUSH_SID) |
              FIELD_PREP(DART_T8110_TLB_CMD_STREAM, dart->device);
    if (ver >= 0x202U)
        cmd |= DART_T8110_TLB_CMD_V2_FLUSH;
    write32(dart->regs + DART_T8110_TLB_CMD, cmd);

    if (poll32(dart->regs + DART_T8110_TLB_CMD, DART_T8110_TLB_CMD_BUSY, 0, 100000)) {
        printf("dart: DART_T8110_TLB_CMD_BUSY did not clear.\n");
        dart->failed = true;
        return;
    }
    /* Match Linux apple-dart.c: flush context cache AFTER V2 FLUSH_SID with 0 (no poll). */
    if (ver >= 0x202U && (read32(dart->regs + DART_T8110_PARAMS2) & DART_T8110_PARAMS2_CTC_FLUSH))
        write32(dart->regs + DART_T8110_CTC_FLUSH, 0U);
#else
    if (read32(dart->regs + DART_T8110_PARAMS2) & DART_T8110_PARAMS2_CTC_FLUSH) {
        write32(dart->regs + DART_T8110_CTC_FLUSH, 1U);
        dma_wmb();
        if (poll32(dart->regs + DART_T8110_CTC_FLUSH, 1U, 0, 100000)) {
            printf("dart: DART_T8110_CTC_FLUSH did not clear.\n");
            dart->failed = true;
            return;
        }
    }
    u32 ver = read32(dart->regs + DART_T8110_PARAMS3) & DART_T8110_PARAMS3_VER_MASK;
    u32 cmd = FIELD_PREP(DART_T8110_TLB_CMD_OP, DART_T8110_TLB_CMD_OP_FLUSH_SID) |
              FIELD_PREP(DART_T8110_TLB_CMD_STREAM, dart->device);
    if (ver >= 0x202U)
        cmd |= DART_T8110_TLB_CMD_V2_FLUSH;
    write32(dart->regs + DART_T8110_TLB_CMD, cmd);

    if (poll32(dart->regs + DART_T8110_TLB_CMD, DART_T8110_TLB_CMD_BUSY, 0, 100000)) {
        printf("dart: DART_T8110_TLB_CMD_BUSY did not clear.\n");
        dart->failed = true;
    }
#endif
}

/* A 128-bit aperture write, followed by VALE1OS, broadcasts a SID or a range
 * invalidation. The old +0x80 command register is used for translation
 * queries, not this invalidation path. DCP SID 23 accepted this sequence on
 * J873g without an exception. */
static inline void dart_gen3_tlbi_broadcast(uintptr_t aperture, u64 lo, u64 hi)
{
    asm volatile("stp %0, %1, [%2]\n"
                 "dsb ish\n"
                 ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
                 "dsb osh\n"
                 :
                 : "r"(lo), "r"(hi), "r"(aperture)
                 : "memory");
}

/* Gen3 has no busy bit to poll: the final DSB returns only once the broadcast
 * invalidation has completed. Time it instead. One that takes longer than this
 * means the DART or the fabric stalled, and the domain is marked failed just as
 * a busy bit that does not clear marks a T8020/T8110 domain. The bound is ten
 * times their 100 us poll, to leave room for the broadcast to reach every
 * cluster. */
static void dart_gen3_tlbi(dart_dev_t *dart, u64 op, u64 hi)
{
    if (dart->failed)
        return;
    if (!dart->tlbi_aperture || (dart->tlbi_aperture & 15)) {
        printf("dart: Gen3 SID %u has no usable TLBI aperture.\n", dart->device);
        dart->failed = true;
        return;
    }

    u64 lo = op | FIELD_PREP(DART_GEN3_TLBI_ROUTE, dart->tlbi_route) |
             FIELD_PREP(DART_GEN3_TLBI_SID, dart->device);
    /* ensure that the DART can see the updated pagetables before invalidating */
    dma_wmb();
    u64 start = get_ticks();
    dart_gen3_tlbi_broadcast(dart->tlbi_aperture, lo, hi);
    u64 us = ticks_to_usecs(get_ticks() - start);
    if (us > DART_GEN3_TLBI_TIMEOUT_US) {
        printf("dart: Gen3 TLBI for SID %u took %lu us.\n", dart->device, (unsigned long)us);
        dart->failed = true;
    }
}

static void dart_gen3_tlb_invalidate(dart_dev_t *dart)
{
    dart_gen3_tlbi(dart, DART_GEN3_TLBI_OP_SID, 0);
}

/* The first and the last page are both part of the range. The DART compares the
 * whole address, with the window tag of vm_base that a table walk ignores. An
 * address that the command has no bits for needs the whole stream. */
static void dart_gen3_tlb_invalidate_range(dart_dev_t *dart, uintptr_t iova, size_t len)
{
    u64 last = iova + len - 1;

    if (last < iova || last >= BIT(42)) {
        dart_gen3_tlb_invalidate(dart);
        return;
    }
    dart_gen3_tlbi(dart, DART_GEN3_TLBI_OP_RANGE | (iova & DART_GEN3_TLBI_ADDR),
                   last & DART_GEN3_TLBI_ADDR);
}

/* After a change to the pages of [iova, iova + len). The other translations of
 * the stream can be in use: on T8152, dropping those of a framebuffer that is
 * being scanned out faults the scanout, and the display firmware then stops. */
static void dart_tlb_invalidate_range(dart_dev_t *dart, uintptr_t iova, size_t len)
{
    if (!len)
        return;
    if (dart->params->tlb_invalidate_range)
        dart->params->tlb_invalidate_range(dart, iova, len);
    else
        dart->params->tlb_invalidate(dart);
}

const struct dart_params dart_t8020 = {
    .sid_count = 32,
    .pte_flags = FIELD_PREP(DART_PTE_SP_END, 0xfff) | FIELD_PREP(DART_PTE_SP_START, 0) |
                 DART_T8020_PTE_DISABLE_SP | DART_PTE_VALID,
    .offset_mask = DART_T8020_PTE_OFFSET,
    .tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
    .tcr_disabled = DART_T8020_TCR_BYPASS_DAPF | DART_T8020_TCR_BYPASS_DART,
    .tcr_off = DART_T8020_TCR_OFF,
    .ttbr_valid = DART_T8020_TTBR_VALID,
    .ttbr_addr = DART_T8020_TTBR_ADDR,
    .ttbr_shift = DART_T8020_TTBR_SHIFT,
    .ttbr_off = DART_T8020_TTBR_OFF,
    .ttbr_count = 4,
    .tlb_invalidate = dart_t8020_tlb_invalidate,
};

const struct dart_params dart_t6000 = {
    .sid_count = 32,
    .pte_flags =
        FIELD_PREP(DART_PTE_SP_END, 0xfff) | FIELD_PREP(DART_PTE_SP_START, 0) | DART_PTE_VALID,
    .offset_mask = DART_T6000_PTE_OFFSET,
    .tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
    .tcr_disabled = DART_T8020_TCR_BYPASS_DAPF | DART_T8020_TCR_BYPASS_DART,
    .tcr_off = DART_T8020_TCR_OFF,
    .ttbr_valid = DART_T8020_TTBR_VALID,
    .ttbr_addr = DART_T8020_TTBR_ADDR,
    .ttbr_shift = DART_T8020_TTBR_SHIFT,
    .ttbr_off = DART_T8020_TTBR_OFF,
    .ttbr_count = 4,
    .tlb_invalidate = dart_t8020_tlb_invalidate,
};

const struct dart_params dart_t8110 = {
    .sid_count = 256,
    .pte_flags =
        FIELD_PREP(DART_PTE_SP_END, 0xfff) | FIELD_PREP(DART_PTE_SP_START, 0) | DART_PTE_VALID,
    .offset_mask = DART_T6000_PTE_OFFSET,
    .tcr_enabled = DART_T8110_TCR_TRANSLATE_ENABLE,
    .tcr_disabled = DART_T8110_TCR_BYPASS_DAPF | DART_T8110_TCR_BYPASS_DART,
    .tcr_off = DART_T8110_TCR_OFF,
    .ttbr_valid = DART_T8110_TTBR_VALID,
    .ttbr_addr = DART_T8110_TTBR_ADDR,
    .ttbr_shift = DART_T8110_TTBR_SHIFT,
    .ttbr_off = DART_T8110_TTBR_OFF,
    .ttbr_count = 1,
    .tlb_invalidate = dart_t8110_tlb_invalidate,
};

/* The two-level Gen3 stream format was checked against live DCP firmware
 * mappings. Three-level streams, cold initialization and PMGR2 are separate
 * work; never substitute the older driver for those cases. */
static const struct dart_params dart_gen3 = {
    .sid_count = 256,
    .pte_flags = FIELD_PREP(DART_PTE_SP_END, 0xfff) | DART_PTE_VALID,
    .offset_mask = DART_GEN3_PTE_OFFSET,
    .tcr_enabled = DART_T8110_TCR_TRANSLATE_ENABLE,
    .tcr_disabled = DART_T8110_TCR_BYPASS_DAPF | DART_T8110_TCR_BYPASS_DART,
    .tcr_off = DART_T8110_TCR_OFF,
    .ttbr_valid = DART_T8110_TTBR_VALID,
    .ttbr_addr = DART_T8110_TTBR_ADDR,
    .ttbr_shift = DART_T8110_TTBR_SHIFT,
    .ttbr_off = DART_T8110_TTBR_OFF,
    .ttbr_count = 1,
    .tlb_invalidate = dart_gen3_tlb_invalidate,
    .tlb_invalidate_range = dart_gen3_tlb_invalidate_range,
};

static dart_dev_t *dart_gen3_adopt_adt(int node, uintptr_t base, int device, bool keep_pts)
{
    /* Require an iBoot-provisioned display stream. In particular, do not read
     * an unpowered USB DART while PMGR2 service control is unavailable. */
    if (!keep_pts || device < 0 || device >= dart_gen3.sid_count) {
        printf("dart: Gen3 cold initialization requires PMGR2 support\n");
        return NULL;
    }

    int tlbi_path[8];
    int tlbi_node = adt_path_offset_trace(adt, "/arm-io/dart-tlbi-aperture", tlbi_path);
    u64 aperture, size, offset;
    u32 sid_count;
    if (tlbi_node < 0 || adt_get_reg(adt, tlbi_path, "reg", 0, &aperture, &size) < 0 ||
        ADT_GETPROP(adt, node, "tlbi-aperture-offset", &offset) < 0 ||
        ADT_GETPROP(adt, node, "sid-count", &sid_count) < 0 || sid_count > 256 ||
        (u32)device >= sid_count || size < 16 || offset > size - 16 || (offset & 15)) {
        printf("dart: invalid Gen3 SID/TLBI metadata\n");
        return NULL;
    }

    u32 config = read32(base);
    u32 version = read32(base + 8) & 0xffff;
    u32 sid_config = read32(base + DART_T8110_TCR_OFF + 4 * device);
    u32 enabled = read32(base + DART_T8110_ENABLE_STREAMS + 4 * (device >> 5));
    u32 ttbr = read32(base + DART_T8110_TTBR_OFF + 4 * device);
    if (((config >> 24) & 15) != 14 || version != 0x300 || (sid_config & 15) != 1 ||
        !(enabled & BIT(device & 31)) || !(ttbr & DART_T8110_TTBR_VALID)) {
        printf("dart: Gen3 stream %d is not an active two-level 16K stream\n", device);
        return NULL;
    }

    dart_dev_t *dart = calloc(1, sizeof(*dart));
    if (!dart)
        return NULL;
    dart->regs = base;
    dart->device = device;
    dart->type = DART_GEN3;
    dart->params = &dart_gen3;
    dart->keep = true;
    dart->locked = !!(read32(base + 0x200) & read32(base + 0x208) & 1);
    dart->l1[0] = (u64 *)(FIELD_GET(DART_T8110_TTBR_ADDR, ttbr) << DART_T8110_TTBR_SHIFT);
    dart->tlbi_aperture = aperture + offset;
    dart->tlbi_route = read32(base + DART_GEN3_ROUTE) & 15;
    /* Table indices use the low 36 bits, but firmware buffer grants must
     * retain the ADT's high IOVA window. T8152 DCP rejects low addresses as
     * MMIO (observed for an RTKit buffer grant at 0x10000000). */
    char prop[24];
    snprintf(prop, sizeof(prop), "vm-base-%d", device);
    if (ADT_GETPROP(adt, node, prop, &dart->vm_base) < 0)
        ADT_GETPROP(adt, node, "vm-base", &dart->vm_base);
    printf("dart: adopted Gen3 SID %d at 0x%lx, root %p, TLBI route %u%s\n", device, base,
           dart->l1[0], dart->tlbi_route, dart->locked ? " (locked)" : "");
    return dart;
}

/*
 * Give an unused Gen3 stream a fresh two-level translation root, as the
 * T8152 USB controller driver does for its DART before the controller runs.
 * This is only for a stream nobody owns yet: the DART must be unlocked, the
 * stream disabled with no valid root, and its TCR set to plain translation.
 * Anything else (a display stream iBoot set up, a locked DART) is refused;
 * those are adopted with dart_init_adt(..., keep_pts=true) instead.
 */
dart_dev_t *dart_gen3_init_adt_cold(const char *path, int instance, int device)
{
    int dart_path[8];
    int node = adt_path_offset_trace(adt, path, dart_path);
    u64 base, register_size;
    if (node < 0 || !adt_is_compatible(adt, node, "dart,gen3") ||
        adt_get_reg(adt, dart_path, "reg", instance, &base, &register_size) < 0 ||
        register_size < DART_GEN3_ROUTE + 4) {
        printf("dart: %s is not a Gen3 DART\n", path);
        return NULL;
    }

    int tlbi_path[8];
    int tlbi_node = adt_path_offset_trace(adt, "/arm-io/dart-tlbi-aperture", tlbi_path);
    u64 aperture, size, offset;
    u32 sid_count;
    if (tlbi_node < 0 || adt_get_reg(adt, tlbi_path, "reg", 0, &aperture, &size) < 0 ||
        ADT_GETPROP(adt, node, "tlbi-aperture-offset", &offset) < 0 ||
        ADT_GETPROP(adt, node, "sid-count", &sid_count) < 0 || sid_count > 256 || device < 0 ||
        (u32)device >= sid_count || size < 16 || offset > size - 16 || (offset & 15)) {
        printf("dart: invalid Gen3 SID/TLBI metadata for %s\n", path);
        return NULL;
    }

    u32 config = read32(base);
    u32 version = read32(base + 8) & 0xffff;
    u32 protect = read32(base + DART_T8110_PROTECT) | read32(base + DART_T8110_PROTECT + 8);
    u32 enabled = read32(base + DART_T8110_ENABLE_STREAMS + 4 * (device >> 5));
    u32 tcr = read32(base + DART_T8110_TCR_OFF + 4 * device);
    u32 ttbr = read32(base + DART_T8110_TTBR_OFF + 4 * device);
    if (((config >> 24) & 15) != 14 || version != 0x300 || protect ||
        (enabled & BIT(device & 31)) || (ttbr & DART_T8110_TTBR_VALID) ||
        tcr != DART_T8110_TCR_TRANSLATE_ENABLE) {
        printf("dart: %s stream %d is not an idle Gen3 stream (cfg %#x ver %#x prot %#x en %#x "
               "tcr %#x ttbr %#x)\n",
               path, device, config, version, protect, enabled, tcr, ttbr);
        return NULL;
    }

    dart_dev_t *dart = calloc(1, sizeof(*dart));
    if (!dart)
        return NULL;
    u64 *root = memalign(SZ_16K, SZ_16K);
    if (!root) {
        free(dart);
        return NULL;
    }
    memset(root, 0, SZ_16K);
    dc_cvac_range(root, SZ_16K);
    u64 root_page = (uintptr_t)root >> DART_T8110_TTBR_SHIFT;
    if (root_page > (DART_T8110_TTBR_ADDR >> 2)) {
        free(root);
        free(dart);
        return NULL;
    }

    dart->regs = base;
    dart->device = device;
    dart->type = DART_GEN3;
    dart->params = &dart_gen3;
    dart->keep = false;
    dart->locked = false;
    dart->l1[0] = root;
    dart->tlbi_aperture = aperture + offset;
    dart->tlbi_route = read32(base + DART_GEN3_ROUTE) & 15;
    char prop[24];
    snprintf(prop, sizeof(prop), "vm-base-%d", device);
    if (ADT_GETPROP(adt, node, prop, &dart->vm_base) < 0)
        ADT_GETPROP(adt, node, "vm-base", &dart->vm_base);

    write32(base + DART_T8110_TTBR_OFF + 4 * device,
            DART_T8110_TTBR_VALID |
                FIELD_PREP(DART_T8110_TTBR_ADDR, ((uintptr_t)root) >> DART_T8110_TTBR_SHIFT));
    dart_gen3_tlb_invalidate(dart);
    write32(base + DART_T8110_ENABLE_STREAMS + 4 * (device >> 5), enabled | BIT(device & 31));

    printf("dart: new Gen3 SID %d root at 0x%lx, root %p, TLBI route %u\n", device, base, root,
           dart->tlbi_route);
    return dart;
}

/*
 * Resolve a Gen3 DART stream into a minimal dart_dev_t.  Callers that mutate stream
 * registers (quiesce) require an unprotected DART; aperture-only TLBI callers may set
 * allow_protected=true to invalidate iBoot-locked display DARTs because TLBI only reads
 * DART_GEN3_ROUTE and writes the TLBI aperture.
 */
static int dart_gen3_stream_adt(const char *path, int instance, int device, bool allow_protected,
                                dart_dev_t *out)
{
    int dart_path[8];
    int node = adt_path_offset_trace(adt, path, dart_path);
    u64 base, register_size;
    if (node < 0 || !adt_is_compatible(adt, node, "dart,gen3") ||
        adt_get_reg(adt, dart_path, "reg", instance, &base, &register_size) < 0 ||
        register_size < DART_GEN3_ROUTE + 4 || device < 0 || device > 255)
        return -1;

    int tlbi_path[8];
    int tlbi_node = adt_path_offset_trace(adt, "/arm-io/dart-tlbi-aperture", tlbi_path);
    u64 aperture, size, offset;
    if (tlbi_node < 0 || adt_get_reg(adt, tlbi_path, "reg", 0, &aperture, &size) < 0 ||
        ADT_GETPROP(adt, node, "tlbi-aperture-offset", &offset) < 0 || size < 16 ||
        offset > size - 16 || (offset & 15))
        return -1;

    if (!allow_protected &&
        (read32(base + DART_T8110_PROTECT) | read32(base + DART_T8110_PROTECT + 8))) {
        printf("dart: %s is protected; cannot change stream %d\n", path, device);
        return -1;
    }

    memset(out, 0, sizeof(*out));
    out->regs = base;
    out->device = device;
    out->type = DART_GEN3;
    out->params = &dart_gen3;
    out->tlbi_aperture = aperture + offset;
    out->tlbi_route = read32(base + DART_GEN3_ROUTE) & 15;
    return 0;
}

/* Invalidate one Gen3 stream's TLB through the aperture (D4: the carrier's USB DART map). */
int dart_gen3_tlbi_adt(const char *path, int instance, int device)
{
    dart_dev_t d;
    if (dart_gen3_stream_adt(path, instance, device, false, &d))
        return -1;
    dart_gen3_tlb_invalidate(&d);
    return d.failed ? -1 : 0;
}

/* Invalidate one Gen3 stream's TLB through the aperture on an iBoot-locked DART (e.g. display). */
int dart_gen3_tlbi_locked_adt(const char *path, int instance, int device)
{
    dart_dev_t d;
    if (dart_gen3_stream_adt(path, instance, device, true, &d))
        return -1;
    dart_gen3_tlb_invalidate(&d);
    return d.failed ? -1 : 0;
}

/*
 * Return a Gen3 stream that a previous aura stage owned to the idle state
 * dart_gen3_init_adt_cold() expects: disabled, no root, plain translation. Used when a
 * chainloaded stage takes over a controller that is still live, and to hand one to the OS.
 */
int dart_gen3_quiesce_adt(const char *path, int instance, int device)
{
    dart_dev_t d;
    if (dart_gen3_stream_adt(path, instance, device, false, &d))
        return -1;

    write32(d.regs + DART_T8110_DISABLE_STREAMS + 4 * (device >> 5), BIT(device & 31));
    write32(d.regs + DART_T8110_TTBR_OFF + 4 * device, 0);
    write32(d.regs + DART_T8110_TCR_OFF + 4 * device, DART_T8110_TCR_TRANSLATE_ENABLE);
    dart_gen3_tlb_invalidate(&d);
    if (d.failed)
        return -1;

    printf("dart: quiesced Gen3 SID %d at 0x%lx\n", device, d.regs);
    return 0;
}

dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type)
{
    if (type == DART_GEN3) {
        printf("dart: Gen3 requires ADT aperture and stream metadata\n");
        return NULL;
    }
    dart_dev_t *dart = calloc(1, sizeof(*dart));
    if (!dart)
        return NULL;

    dart->regs = base;
    dart->device = device;
    dart->type = type;
    dart->keep = keep_pts;

    switch (type) {
        case DART_T8020:
            dart->params = &dart_t8020;
            break;
        case DART_T8110:
            dart->params = &dart_t8110;
            break;
        case DART_T6000:
            dart->params = &dart_t6000;
            break;
        default:
            free(dart);
            return NULL;
    }

    if (device >= dart->params->sid_count) {
        printf("dart: device %d is too big for this DART type\n", device);
        free(dart);
        return NULL;
    }

    switch (type) {
        case DART_T8020:
        case DART_T6000:
            if (read32(dart->regs + DART_T8020_CONFIG) & DART_T8020_CONFIG_LOCK)
                dart->locked = true;
            break;
        case DART_T8110:
            if (read32(dart->regs + DART_T8110_PROTECT) & DART_T8110_PROTECT_TTBR_TCR)
                dart->locked = true;
            break;
        default:
            break; /* Unsupported types were rejected above. */
    }

    if (dart->locked || keep_pts) {
        for (int i = 0; i < dart->params->ttbr_count; i++) {
            u32 ttbr = read32(DART_TTBR(dart, i));
            if (ttbr & dart->params->ttbr_valid)
                dart->l1[i] =
                    (u64 *)(FIELD_GET(dart->params->ttbr_addr, ttbr) << dart->params->ttbr_shift);
        }
        /* Tables taken over as they are are walked the way the stream's TCR says. */
        dart->three_tables =
            type == DART_T8110 && (read32(DART_TCR(dart)) & DART_T8110_TCR_FOUR_LEVEL);
    }

    /* Allocate every missing root before publishing a table or enabling DMA.
     * A later allocation failure must leave the inherited hardware untouched. */
    u32 allocated_roots = 0;
    for (int i = 0; i < dart->params->ttbr_count; i++) {
        if (dart->l1[i])
            continue;

        /* Locked DARTs cannot accept a new translation root. */
        if (dart->locked)
            continue;

        dart->l1[i] = memalign(SZ_16K, SZ_16K);
        if (!dart->l1[i])
            goto error;
        allocated_roots |= BIT(i);
        memset(dart->l1[i], 0, SZ_16K);
        dc_cvac_range(dart->l1[i], SZ_16K);
    }

    /* Complete table cleans before any root becomes visible to the DART. */
    if (allocated_roots)
        sysop("dsb sy");

    for (int i = 0; i < dart->params->ttbr_count; i++) {
        if (!(allocated_roots & BIT(i)))
            continue;
        write32(DART_TTBR(dart, i),
                dart->params->ttbr_valid |
                    FIELD_PREP(dart->params->ttbr_addr,
                               ((uintptr_t)dart->l1[i]) >> dart->params->ttbr_shift));
    }

    if (!dart->locked) {
        if (type == DART_T8110)
            write32(dart->regs + DART_T8110_ENABLE_STREAMS + 4 * (device >> 5), BIT(device & 0x1f));
        else
            set32(dart->regs + DART_T8020_ENABLED_STREAMS, BIT(device & 0x1f));
    }
    if (!dart->locked && !keep_pts)
        write32(DART_TCR(dart), dart->params->tcr_enabled);

    if (!dart->locked && !dart->keep)
        dart->params->tlb_invalidate(dart);
    return dart;

error:
    for (int i = 0; i < dart->params->ttbr_count; i++) {
        if (allocated_roots & BIT(i))
            free(dart->l1[i]);
    }
    free(dart);
    return NULL;
}

dart_dev_t *dart_init_adt(const char *path, int instance, int device, bool keep_pts)
{
    int dart_path[8];
    int node = adt_path_offset_trace(adt, path, dart_path);
    if (node < 0) {
        printf("dart: Error getting DART node %s\n", path);
        return NULL;
    }

    u64 base;
    if (adt_get_reg(adt, dart_path, "reg", instance, &base, NULL) < 0) {
        printf("dart: Error getting DART %s base address.\n", path);
        return NULL;
    }

    enum dart_type_t type;
    const char *type_s;

    if (adt_is_compatible(adt, node, "dart,gen3")) {
        return dart_gen3_adopt_adt(node, base, device, keep_pts);
    } else if (adt_is_compatible(adt, node, "dart,t8020")) {
        type = DART_T8020;
        type_s = "t8020";
    } else if (adt_is_compatible(adt, node, "dart,t6000")) {
        type = DART_T6000;
        type_s = "t6000";
    } else if (adt_is_compatible(adt, node, "dart,t8110")) {
        type = DART_T8110;
        type_s = "t8110";
    } else {
        printf("dart: dart %s at 0x%lx is of an unknown type\n", path, base);
        return NULL;
    }

    dart_dev_t *dart = dart_init(base, device, keep_pts, type);

    if (!dart)
        return NULL;

    printf("dart: dart %s at 0x%lx is a %s%s\n", path, base, type_s,
           dart->locked ? " (locked)" : "");

    if (adt_getprop(adt, node, "real-time", NULL)) {
        for (int i = 0; i < dart->params->ttbr_count; i++) {
            printf("dart: dart %s.%d.%d L1 %d is real-time at %p\n", path, instance, device, i,
                   dart->l1[i]);
        }
    }
    u32 len;
    const void *prop = adt_getprop(adt, node, "vm-base", &len);
    if (prop) {
        if (len == sizeof(u32)) {
            u32 tmp;
            memcpy(&tmp, prop, sizeof(tmp));
            dart->vm_base = tmp;
        } else if (len == sizeof(u64)) {
            u64 tmp;
            memcpy(&tmp, prop, sizeof(tmp));
            dart->vm_base = tmp;
        } else {
            printf("dart: unexpected length of vm-base property: %u\n", len);
        }
    }
    /* A two-table walk covers 36 bits; a high vm-base is a tag the tables never see. A
     * three-table stream translates the whole 42-bit address. */
    if (dart->locked && !dart->three_tables)
        dart->vm_base &= (1LLU << 36) - 1;
    if (dart->three_tables) {
        dart->vm_base &= DART_THREE_TABLE_IOVA_MASK;
        int valid = 0;
        for (u32 i = 0; i < DART_THREE_TABLE_ROOT_ENTRIES; i++)
            valid += !!(dart->l1[0] && (dart->l1[0][i] & DART_PTE_VALID));
        printf("dart: %s: three-table stream, vm-base 0x%lx, %d root entr%s\n", path, dart->vm_base,
               valid, valid == 1 ? "y" : "ies");
    }

    return dart;
}

#ifdef AURA_WINDOWS
/*
 * Upgrade an unlocked, freshly initialized T8110 stream to 4-level (three-table, 42-bit)
 * translation when the hardware supports VA_WIDTH > 36 (e.g., T6030 dart-pmp at 1 TiB).
 */
bool dart_t8110_enable_four_level(dart_dev_t *dart)
{
    if (!dart || dart->failed || dart->type != DART_T8110 || dart->locked || dart->keep ||
        !dart->l1[0])
        return false;
    if (dart->three_tables)
        return true;

    u32 params3 = read32(dart->regs + DART_T8110_PARAMS3);
    if (FIELD_GET(DART_T8110_PARAMS3_VA_WIDTH, params3) <= 36U)
        return false;

    for (int i = 1; i < dart->params->ttbr_count; i++) {
        write32(DART_TTBR(dart, i), 0);
        if (dart->l1[i]) {
            free(dart->l1[i]);
            dart->l1[i] = NULL;
        }
    }

    dart->three_tables = true;
    dart->vm_base &= DART_THREE_TABLE_IOVA_MASK;
    write32(DART_TCR(dart), dart->params->tcr_enabled | DART_T8110_TCR_FOUR_LEVEL);
    dart->params->tlb_invalidate(dart);
    return !dart->failed;
}

bool dart_is_three_tables(const dart_dev_t *dart)
{
    return dart && dart->three_tables;
}

u32 dart_t8110_va_width(const dart_dev_t *dart)
{
    if (!dart || dart->type != DART_T8110)
        return 0;
    return FIELD_GET(DART_T8110_PARAMS3_VA_WIDTH, read32(dart->regs + DART_T8110_PARAMS3));
}

u32 dart_get_t8110_diag(const dart_dev_t *dart)
{
    if (!dart)
        return 0;
    u32 flags = (dart->three_tables ? BIT(23) : 0U) | (dart->locked ? BIT(22) : 0U) |
                (dart->failed ? BIT(21) : 0U);
    if (dart->type != DART_T8110)
        return flags;
    return flags | (read32(dart->regs + DART_T8110_PARAMS3) & 0x1fffffU);
}
#endif

int dart_set_bypass_fdt(void *dt, u32 phandle, u8 device)
{
    int node = fdt_node_offset_by_phandle(dt, phandle);
    if (node < 0) {
        printf("dart: FDT node for phandle %u not found\n", phandle);
        return -1;
    }

    const char *name = fdt_get_name(dt, node, NULL);
    u64 base = dt_get_address(dt, node);
    if (!base) {
        printf("dart: Error getting FDT DART %s base address\n", name);
        return -1;
    }

    if (fdt_node_check_compatible(dt, node, "apple,t8110-dart") || device >= dart_t8110.sid_count) {
        printf("dart: FDT DART %s cannot bypass stream %u\n", name, device);
        return -1;
    }

    if (read32(base + DART_T8110_PROTECT) & DART_T8110_PROTECT_TTBR_TCR) {
        printf("dart: FDT DART %s TTBR/TCR registers are locked\n", name);
        return -1;
    }

    if (!(read32(base + DART_T8110_PARAMS2) & DART_T8110_PARAMS2_BYPASS)) {
        printf("dart: FDT DART %s does not support bypass\n", name);
        return -1;
    }

    write32(base + DART_T8110_ENABLE_STREAMS + 4 * (device >> 5), BIT(device & 31));
    write32(base + DART_T8110_TCR_OFF + 4 * device, dart_t8110.tcr_disabled);

    u32 tcr = read32(base + DART_T8110_TCR_OFF + 4 * device);
    /*
     * AURORA_TODO: Find a reliable way to read back or otherwise verify the
     * DAPF-stage bypass request.
     *
     * T8132's DAPF bypass request does not remain set in the readable TCR,
     * while the DART bypass bit does. Request both stages, but validate the
     * persistent DART state.
     */
    if (!(tcr & DART_T8110_TCR_BYPASS_DART)) {
        printf("dart: FDT DART %s failed to bypass stream %u (TCR 0x%x)\n", name, device, tcr);
        return -1;
    }

    printf("dart: FDT DART %s stream %u is in bypass\n", name, device);
    return 0;
}

/* Display firmware keeps using the inherited tables of a locked DART. The lock
 * covers the TTBR and TCR registers, not the tables, which are ordinary RAM, so
 * map into them as upstream has done since it learned to handle locked
 * DARTs. The view never replaces a root or writes stream configuration, and is
 * not available through the FDT inspection or proxy constructors, which stay
 * read-only. Gen3 DARTs keep their own adoption. */
dart_dev_t *dart_init_adt_display(const char *path, int instance, int device)
{
    /* Keep the stream in dart_init()'s u8. dart_init() then bounds it by type
     * (32 streams on T8020/T6000, 256 on T8110) before any register access. */
    if (device < 0 || device > 255)
        return NULL;

    dart_dev_t *dart = dart_init_adt(path, instance, device, true);
    if (!dart || dart->type == DART_GEN3)
        return dart;

    u32 tcr = read32(DART_TCR(dart));
    bool enabled, translating;
    if (dart->type == DART_T8110) {
        /* Bypassing only the DAPF filter stage leaves translation through the tables on, as the
         * rest of this file reads TCR: iBoot locks dart-dispext0 that way (TCR 0x5) on firmware 27.
         */
        u32 mode =
            DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_BYPASS_DART | DART_T8110_TCR_REMAP_EN;
        enabled = read32(dart->regs + DART_T8110_ENABLE_STREAMS + 4 * (dart->device >> 5)) &
                  BIT(dart->device & 31);
        translating = (tcr & mode) == DART_T8110_TCR_TRANSLATE_ENABLE;
    } else {
        u32 mode = DART_T8020_TCR_TRANSLATE_ENABLE | DART_T8020_TCR_BYPASS_DART |
                   DART_T8020_TCR_BYPASS_DAPF;
        enabled = read32(dart->regs + DART_T8020_ENABLED_STREAMS) & BIT(dart->device);
        translating = (tcr & mode) == DART_T8020_TCR_TRANSLATE_ENABLE;
    }
    int roots = 0;
    for (int i = 0; i < dart->params->ttbr_count; i++)
        roots += !!dart->l1[i];
    printf("dart: %s sid %d %slocked, tcr 0x%x, stream %s, %d inherited root(s)\n", path, device,
           dart->locked ? "" : "not ", tcr, enabled ? "enabled" : "disabled", roots);

    if (dart->locked) {
        if (!enabled || !translating || !roots) {
            printf("dart: %s: locked stream does not translate through inherited tables\n", path);
            dart_shutdown(dart);
            return NULL;
        }
        dart->legacy_mutable = true;
    }

    /* The display constructor's initial invalidation of this stream, before
     * RTKit starts. The locked and keep paths retain every root. */
    dart->params->tlb_invalidate(dart);
    return dart;
}

/* Whether firmware locked this DART's configuration (read only). Gen3 DARTs
 * and unknown types report false: the display view never maps into them. */
bool dart_adt_locked(const char *path, int instance)
{
    int dart_path[8];
    int node = adt_path_offset_trace(adt, path, dart_path);
    u64 base, size;
    if (node < 0 || adt_get_reg(adt, dart_path, "reg", instance, &base, &size) < 0)
        return false;

    if (adt_is_compatible(adt, node, "dart,t8020") || adt_is_compatible(adt, node, "dart,t6000"))
        return read32(base + DART_T8020_CONFIG) & DART_T8020_CONFIG_LOCK;
    if (adt_is_compatible(adt, node, "dart,t8110"))
        return dart_t8110_is_locked(base, size);
    return false;
}

bool dart_t8110_is_locked(uintptr_t base, u64 size)
{
    return size >= DART_T8110_PROTECT + sizeof(u32) &&
           (read32(base + DART_T8110_PROTECT) & DART_T8110_PROTECT_TTBR_TCR);
}

void dart_lock_adt(const char *path, int instance)
{
    int dart_path[8];
    int node = adt_path_offset_trace(adt, path, dart_path);
    if (node < 0) {
        printf("dart: Error getting DART node %s\n", path);
        return;
    }

    u64 base;
    if (adt_get_reg(adt, dart_path, "reg", instance, &base, NULL) < 0) {
        printf("dart: Error getting DART %s base address.\n", path);
        return;
    }

    if (adt_is_compatible(adt, node, "dart,t8020") || adt_is_compatible(adt, node, "dart,t6000")) {
        if (!(read32(base + DART_T8020_CONFIG) & DART_T8020_CONFIG_LOCK))
            set32(base + DART_T8020_CONFIG, DART_T8020_CONFIG_LOCK);
    } else if (adt_is_compatible(adt, node, "dart,t8110")) {
        if (!(read32(base + DART_T8110_PROTECT) & DART_T8110_PROTECT_TTBR_TCR))
            set32(base + DART_T8110_PROTECT, DART_T8110_PROTECT_TTBR_TCR);
    } else {
        printf("dart: dart %s at 0x%lx is of an unknown type\n", path, base);
    }
}

dart_dev_t *dart_init_fdt(void *dt, u32 phandle, int device, bool keep_pts)
{
    int node = fdt_node_offset_by_phandle(dt, phandle);
    if (node < 0) {
        printf("FDT: node for phandle %u not found\n", phandle);
        return NULL;
    }

    u64 base = dt_get_address(dt, node);
    if (!base)
        return NULL;

    enum dart_type_t type;
    const char *type_s;
    const char *name = fdt_get_name(dt, node, NULL);

    if (fdt_node_check_compatible(dt, node, "apple,t8103-dart") == 0) {
        type = DART_T8020;
        type_s = "t8020";
    } else if (fdt_node_check_compatible(dt, node, "apple,t6000-dart") == 0) {
        type = DART_T6000;
        type_s = "t6000";
    } else if (fdt_node_check_compatible(dt, node, "apple,t8110-dart") == 0) {
        type = DART_T8110;
        type_s = "t8110";
    } else {
        printf("dart: dart %s at 0x%lx is of an unknown type\n", name, base);
        return NULL;
    }

    dart_dev_t *dart = dart_init(base, device, keep_pts, type);

    if (!dart)
        return NULL;

    printf("dart: dart %s at 0x%lx is a %s%s\n", name, base, type_s,
           dart->locked ? " (locked)" : "");

    return dart;
}

/* Inspect an inherited display translation without creating a root or
 * enabling a stream if firmware did not leave the DART locked. */
dart_dev_t *dart_init_fdt_locked(void *dt, u32 phandle, int device)
{
    int node = fdt_node_offset_by_phandle(dt, phandle);
    if (node < 0 || fdt_node_check_compatible(dt, node, "apple,t8110-dart"))
        return NULL;

    u64 base = dt_get_address(dt, node);
    if (!base || !(read32(base + DART_T8110_PROTECT) & DART_T8110_PROTECT_TTBR_TCR)) {
        printf("dart: inherited DART for phandle %u is not locked\n", phandle);
        return NULL;
    }

    return dart_init_fdt(dt, phandle, device, true);
}

static bool dart_table_in_dram(u64 page, u64 base, u64 size)
{
    return page && !(page & (SZ_16K - 1)) && size >= SZ_16K && base <= UINT64_MAX - size &&
           page >= base && page - base <= size - SZ_16K;
}

/* Read the inherited two-level tables without adopting the DART or invalidating its TLB.
 * Bit n denotes the nth 16 KiB page in this stream's ADT pt-region (at most 1 MiB).
 * Only TTBR0 is walked: display handoff translates through TTBR0, while dart_init() on an
 * unlocked stream populates TTBR1..3 with empty heap tables outside pt-region.
 * Only the validated TTBR0 root is dereferenced. L2 entries describe buffers, not tables. */
int dart_collect_t6000_tables(u64 base, u64 size, u32 sid, u64 lo, u64 hi, u64 *roots, u64 *l2)
{
    const u32 stride = 4 * dart_t6000.ttbr_count;
    if (!roots || !l2 || !base || (base & 3) || sid >= (u32)dart_t6000.sid_count ||
        size < DART_T8020_TTBR_OFF + (sid + 1) * stride || base > UINT64_MAX - size || !lo ||
        hi <= lo || hi - lo > SZ_1M || ((lo | hi) & (SZ_16K - 1)))
        return -1;

    *roots = *l2 = 0;
    if (!(read32(base + DART_T8020_ENABLED_STREAMS) & BIT(sid)))
        return 0;
    u32 tcr = read32(base + DART_T8020_TCR_OFF + 4 * sid);
    if (!(tcr & DART_T8020_TCR_TRANSLATE_ENABLE) || (tcr & DART_T8020_TCR_BYPASS_DART))
        return 0;

    u32 ttbr = read32(base + DART_T8020_TTBR_OFF + stride * sid);
    if (!(ttbr & DART_T8020_TTBR_VALID))
        return 0;
    u64 root = FIELD_GET(DART_T8020_TTBR_ADDR, ttbr) << DART_T8020_TTBR_SHIFT;
    if (!dart_table_in_dram(root, lo, hi - lo))
        return -1;
    *roots = BIT((root - lo) / SZ_16K);
    const u64 *entries = (const u64 *)root;
    for (size_t j = 0; j < SZ_16K / sizeof(*entries); j++) {
        u64 pte = entries[j];
        if (!(pte & DART_PTE_VALID))
            continue;
        u64 page = FIELD_GET(DART_T6000_PTE_OFFSET, pte) << DART_PTE_OFFSET_SHIFT;
        if ((pte & ~(DART_T6000_PTE_OFFSET | DART_PTE_VALID)) ||
            !dart_table_in_dram(page, lo, hi - lo))
            return -1;
        *l2 |= BIT((page - lo) / SZ_16K);
    }
    return (*roots & *l2) ? -1 : 0;
}

/*
 * The register window of a T8110 DART node: its translated base and the size of
 * its first reg entry. The parent must use two address and two size cells.
 */
int dart_fdt_t8110_window(void *dt, u32 phandle, u64 *base, u64 *size)
{
    int node = fdt_node_offset_by_phandle(dt, phandle), len;
    if (node < 0 || fdt_node_check_compatible(dt, node, "apple,t8110-dart"))
        return -1;
    int parent = fdt_parent_offset(dt, node);
    const fdt32_t *reg = fdt_getprop(dt, node, "reg", &len);
    if (parent < 0 || fdt_address_cells(dt, parent) != 2 || fdt_size_cells(dt, parent) != 2 ||
        !reg || len < 16)
        return -1;
    *base = dt_get_address(dt, node);
    *size = ((u64)fdt32_ld(&reg[2]) << 32) | fdt32_ld(&reg[3]);
    return *base ? 0 : -1;
}

/*
 * A T8110 stream's state, read from its registers before any DART view is made:
 * 1 if the DART is locked and the stream translates through a valid root, 0 if
 * it is not locked or the stream has no root, -1 if the node cannot be read.
 */
int dart_fdt_t8110_translating(void *dt, u32 phandle, u32 sid)
{
    u64 base, size;
    /* The stream's TTBR is the highest register read; the window must cover it. */
    if (sid >= (u32)dart_t8110.sid_count || dart_fdt_t8110_window(dt, phandle, &base, &size) ||
        size < DART_T8110_TTBR_OFF + 4 * ((u64)sid + 1))
        return -1;
    int node = fdt_node_offset_by_phandle(dt, phandle);
    u32 protect = read32(base + DART_T8110_PROTECT);
    u32 tcr = read32(base + DART_T8110_TCR_OFF + 4 * sid);
    u32 ttbr = read32(base + DART_T8110_TTBR_OFF + 4 * sid);
    printf("dart: %s at 0x%lx sid %u: protect %x tcr %x ttbr %x\n", fdt_get_name(dt, node, NULL),
           base, sid, protect, tcr, ttbr);
    if (!(protect & DART_T8110_PROTECT_TTBR_TCR))
        return 0;
    return (tcr & DART_T8110_TCR_TRANSLATE_ENABLE) && (ttbr & DART_T8110_TTBR_VALID);
}

int dart_collect_locked_tables(dart_dev_t *dart, u64 dram_base, u64 dram_size, u64 *pages,
                               size_t capacity, size_t *count)
{
    const u64 address_mask = GENMASK(37, 10);
    u64 entries[SZ_16K / sizeof(u64)];
    size_t used = 0;
    if (!count)
        return -1;
    *count = 0;
    if (!dart || dart->type != DART_T8110 || !dart->locked || !dart->keep || !pages || !capacity ||
        dart->params->ttbr_count != 1 ||
        !dart_table_in_dram((u64)dart->l1[0], dram_base, dram_size))
        return -1;
    u32 tcr = read32(DART_TCR(dart));
    u32 ttbr = read32(DART_TTBR(dart, 0));
    if (tcr != DART_T8110_TCR_TRANSLATE_ENABLE || !(ttbr & DART_T8110_TTBR_VALID) ||
        (FIELD_GET(DART_T8110_TTBR_ADDR, ttbr) << DART_T8110_TTBR_SHIFT) != (u64)dart->l1[0])
        return -1;

    /* Read table descriptors only after the complete root page is in DRAM. */
    memcpy(entries, dart->l1[0], sizeof(entries));
    pages[used++] = (u64)dart->l1[0];
    for (size_t i = 0; i < ARRAY_SIZE(entries); i++) {
        u64 entry = entries[i];
        if (!entry)
            continue;
        if (!(entry & DART_PTE_VALID) || (entry & ~(address_mask | DART_PTE_VALID)))
            return -1;
        u64 page = FIELD_GET(address_mask, entry) << DART_PTE_OFFSET_SHIFT;
        if (!dart_table_in_dram(page, dram_base, dram_size) || page == (u64)dart->l1[0])
            return -1;
        size_t j;
        for (j = 0; j < used && pages[j] != page; j++)
            ;
        if (j != used)
            continue;
        if (used == capacity)
            return -1;
        pages[used++] = page;
    }
    /* A changed root needs a new lifetime reservation before publication. */
    if (memcmp(entries, dart->l1[0], sizeof(entries)) || read32(DART_TCR(dart)) != tcr ||
        read32(DART_TTBR(dart, 0)) != ttbr)
        return -1;
    *count = used;
    return 0;
}

/* Collect ownership from the same two-level translation accepted by the native
 * page walker. This does not construct a DART view or write stream state. */
int dart_collect_native_t8110(uintptr_t base, u8 sid, u64 dram_base, u64 dram_size, u64 *pages,
                              size_t capacity, size_t *count, char *detail, size_t detail_size)
{
    if (!count || !detail || !detail_size)
        return -2;
    snprintf(detail, detail_size, "substep=arguments sid=%u capacity=%zu dram=%lx+%lx", sid,
             capacity, dram_base, dram_size);
    *count = 0;
    if (sid >= 16 || !pages || !capacity || dram_size < SZ_16K ||
        dram_base + dram_size <= dram_base)
        return -2;
    snprintf(detail, detail_size, "substep=control-read sid=%u", sid);
    u32 protect = read32(base + DART_T8110_PROTECT);
    u32 tcr = read32(base + DART_T8110_TCR_OFF + 4 * sid);
    u32 ttbr = read32(base + DART_T8110_TTBR_OFF + 4 * sid);
    printf("dart: native table collection sid=%u protect=%x tcr=%x ttbr=%x\n", sid, protect, tcr,
           ttbr);
    /* The walk below reads two levels: four-level tables are refused. DAPF bypass is not: the
     * stream still translates through the tables collected here. */
    if (!(protect & DART_T8110_PROTECT_TTBR_TCR) || !(tcr & DART_T8110_TCR_TRANSLATE_ENABLE) ||
        (tcr &
         (DART_T8110_TCR_BYPASS_DART | DART_T8110_TCR_REMAP_EN | DART_T8110_TCR_FOUR_LEVEL)) ||
        !(ttbr & DART_T8110_TTBR_VALID)) {
        snprintf(detail, detail_size,
                 "substep=controls protect=%x tcr=%x ttbr=%x "
                 "expected=locked,translate,!bypass,!remap,two-level,valid-root",
                 protect, tcr, ttbr);
        printf("dart: native table collection refused: %s\n", detail);
        return -3;
    }
    u64 root = FIELD_GET(DART_T8110_TTBR_ADDR, ttbr) << DART_T8110_TTBR_SHIFT;
    if (!dart_table_in_dram(root, dram_base, dram_size)) {
        snprintf(detail, detail_size, "substep=root-bounds root=%lx bytes=%lx dram=%lx+%lx", root,
                 (u64)SZ_16K, dram_base, dram_size);
        printf("dart: native table collection refused: %s\n", detail);
        return -4;
    }
    u64 entries[SZ_16K / sizeof(u64)];
    snprintf(detail, detail_size, "substep=root-read root=%lx expected-bytes=%lx", root,
             (u64)sizeof(entries));
    memcpy(entries, (void *)root, sizeof(entries));
    size_t used = 1;
    pages[0] = root;
    for (size_t i = 0; i < ARRAY_SIZE(entries); i++) {
        if (!(entries[i] & DART_PTE_VALID))
            continue;
        u64 page = FIELD_GET(DART_T6000_PTE_OFFSET, entries[i]) << DART_PTE_OFFSET_SHIFT;
        if (!dart_table_in_dram(page, dram_base, dram_size) || page == root) {
            snprintf(
                detail, detail_size,
                "substep=L1-target l1=%zu descriptor=%lx page=%lx bytes=%lx root=%lx dram=%lx+%lx",
                i, entries[i], page, (u64)SZ_16K, root, dram_base, dram_size);
            printf("dart: native table collection refused: %s\n", detail);
            return -5;
        }
        size_t j;
        for (j = 0; j < used && pages[j] != page; j++)
            ;
        if (j != used)
            continue;
        if (used == capacity) {
            snprintf(detail, detail_size,
                     "substep=capacity l1=%zu expected-pages=%zu actual-capacity=%zu", i, used + 1,
                     capacity);
            printf("dart: native table collection refused: %s\n", detail);
            return -6;
        }
        pages[used++] = page;
    }
    u32 final_protect = read32(base + DART_T8110_PROTECT);
    u32 final_tcr = read32(base + DART_T8110_TCR_OFF + 4 * sid);
    u32 final_ttbr = read32(base + DART_T8110_TTBR_OFF + 4 * sid);
    if (memcmp(entries, (void *)root, sizeof(entries)) || final_protect != protect ||
        final_tcr != tcr || final_ttbr != ttbr) {
        snprintf(detail, detail_size,
                 "substep=snapshot-changed root=%lx expected=%x/%x/%x actual=%x/%x/%x "
                 "(protect/tcr/ttbr)",
                 root, protect, tcr, ttbr, final_protect, final_tcr, final_ttbr);
        printf("dart: native table collection refused: %s\n", detail);
        return -7;
    }
    *count = used;
    snprintf(detail, detail_size, "substep=accepted root=%lx pages=%zu", root, used);
    printf("dart: native table collection accepted root=%lx pages=%zu\n", root, used);
    return 0;
}

/* A stream's bit in ENABLE_STREAMS (one word per 32 streams). */
static bool dart_t8110_stream_enabled(uintptr_t base, u32 sid)
{
    return read32(base + DART_T8110_ENABLE_STREAMS + 4 * (sid >> 5)) & BIT(sid & 31);
}

/*
 * Inspect a T8110 DART that an earlier boot stage may have left set up, before a kernel is
 * promised the processor behind it. Unlocked with every stream idle, the kernel programs it
 * itself: nothing to keep (*count = 0); an unlocked stream that still translates, bypasses or
 * remaps refuses. Locked, every enabled stream must translate through tables in DRAM,
 * which are collected for a reservation; a locked stream that bypasses, remaps or has no valid
 * root, or tables that cannot all be collected, refuse (nonzero).
 *
 * "Enabled" is the stream's bit in ENABLE_STREAMS. The DART drops traffic on a stream whose bit
 * is clear whatever its TCR/TTBR hold, and those registers are not reset, so a disabled stream's
 * TCR/TTBR are leftovers and are not judged.
 */
int dart_collect_inherited_t8110(uintptr_t base, u64 dram_base, u64 dram_size, u64 *pages,
                                 size_t capacity, size_t *count, char *detail, size_t detail_size)
{
    if (!count || !pages || !detail || !detail_size)
        return -2;
    *count = 0;
    u32 protect = read32(base + DART_T8110_PROTECT);
    u32 sids = FIELD_GET(DART_T8110_PARAMS4_NUM_SIDS, read32(base + DART_T8110_PARAMS4));
    if (!sids || sids > 256) {
        snprintf(detail, detail_size, "locked protect=%x streams=%u (no stream count)", protect,
                 sids);
        return -3;
    }
    if (!(protect & DART_T8110_PROTECT_TTBR_TCR)) {
        /* Unlocked: the kernel reprograms it, but a stream still translating would walk tables
         * nothing keeps until then. */
        for (u32 sid = 0; sid < sids; sid++) {
            if (!dart_t8110_stream_enabled(base, sid))
                continue;
            u32 tcr = read32(base + DART_T8110_TCR_OFF + 4 * sid);
            if (tcr & (DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_BYPASS_DART |
                       DART_T8110_TCR_BYPASS_DAPF | DART_T8110_TCR_REMAP_EN)) {
                snprintf(detail, detail_size,
                         "unlocked protect=%x streams=%u enable=%x live sid=%u tcr=%x", protect,
                         sids, read32(base + DART_T8110_ENABLE_STREAMS), sid, tcr);
                return -8;
            }
        }
        snprintf(detail, detail_size, "unlocked protect=%x streams=%u enable=%x idle", protect,
                 sids, read32(base + DART_T8110_ENABLE_STREAMS));
        return 0;
    }
    for (u32 word = 0; word < (sids + 31) / 32; word++)
        printf("dart: locked protect=%x streams=%u enable[%u]=%x\n", protect, sids, word,
               read32(base + DART_T8110_ENABLE_STREAMS + 4 * word));
    for (u32 sid = 0; sid < sids; sid++) {
        if (!dart_t8110_stream_enabled(base, sid))
            continue;
        if (!read32(base + DART_T8110_TCR_OFF + 4 * sid))
            continue;
        size_t found = 0;
        int ret = dart_collect_native_t8110(base, sid, dram_base, dram_size, pages + *count,
                                            capacity - *count, &found, detail, detail_size);
        if (ret)
            return ret;
        *count += found;
    }
    snprintf(detail, detail_size, "locked protect=%x streams=%u enable=%x tables=%zu", protect,
             sids, read32(base + DART_T8110_ENABLE_STREAMS), *count);
    return 0;
}

int dart_setup_pt_region(dart_dev_t *dart, const char *path, int device, u64 vm_base)
{
    /* The pt-region preallocation describes tables under a two-table root. */
    if (dart->failed || dart->three_tables || (dart->locked && !dart_locked_pt_writable(dart)))
        return -1;

    int node = adt_path_offset(adt, path);
    if (node < 0) {
        printf("dart: Error getting DART node %s\n", path);
        return -1;
    }
    char pt_region_str[24];
    snprintf(pt_region_str, sizeof(pt_region_str), "pt-region-%d", device);
    char l2_tt_str[24];
    snprintf(l2_tt_str, sizeof(l2_tt_str), "l2-tt-%d", device);

    const struct adt_property *pt_region = adt_get_property(adt, node, pt_region_str);
    if (pt_region && pt_region->size == 16) {
        u64 region[2];
        memcpy(region, pt_region->value, sizeof(region));
        u64 tbl_count = (region[1] - region[0]) / SZ_16K;
        if (tbl_count > 64) {
            printf("dart: dart %s ignoring large %s, %lu L2 tables\n", path, pt_region_str,
                   tbl_count);
            return -1;
        }
        /* first index may or may not be the l1 table? */
        u64 l2_free = region[0] + SZ_16K;
        u64 l2_free_end = region[1];

        /* find the lowest unused L2 PT address */
        u64 vmstart = vm_base >> (14 + 11);
        int ttbr = (vmstart >> 11) & 3;
        for (u64 index = 0; index < 2048; index++) {
            if (!(dart->l1[ttbr][index] & DART_PTE_VALID))
                continue;
            u64 off = FIELD_GET(dart->params->offset_mask, dart->l1[ttbr][index])
                      << DART_PTE_OFFSET_SHIFT;
            if (off >= l2_free && off < l2_free_end)
                l2_free = off + SZ_16K;
        }

        /* ensure the first 2 L2 tables are initialized */
        tbl_count = min(2, tbl_count - 1);
        for (u64 index = 0; index < tbl_count; index++) {
            int ttbr = ((vmstart + index) >> 11) & 3;
            int idx = (vmstart + index) & 0x7ff;

            if (dart->l1[ttbr][idx] & DART_PTE_VALID) {
                /* aura bug fixup: old versions used to clobber PTs */

                for (int j = 0; j < 2048; j++) {
                    if (j != idx && dart->l1[ttbr][j] == dart->l1[ttbr][idx]) {
                        printf("dart: clearing clobbered L1 PTE at %d, %d\n", ttbr, idx);
                        dart->l1[ttbr][idx] = 0;
                        break;
                    }
                }

                continue;
            }

            printf("dart: allocating L2 tbl at %d, %d to 0x%lx\n", ttbr, idx, l2_free);

            if (l2_free >= l2_free_end) {
                printf("dart: out of prealloc page tables\n");
                return -1;
            }

            memset((void *)l2_free, 0, SZ_16K);

            u64 offset = FIELD_PREP(dart->params->offset_mask, l2_free >> DART_PTE_OFFSET_SHIFT);
            dart->l1[ttbr][idx] = offset | DART_PTE_VALID;
            l2_free += SZ_16K;
        }

        u64 l2_tt[2] = {region[0], 2};
        int ret = adt_setprop(adt, node, l2_tt_str, &l2_tt, sizeof(l2_tt));
        if (ret < 0) {
            printf("dart: failed to update '%s/%s'\n", path, l2_tt_str);
        }

        dart->params->tlb_invalidate(dart);
        if (dart->failed)
            return -1;
    }

    return 0;
}

/* @idx: the top-level entry above bit 11, the index for IOVA bits 35:25 below it. */
static u64 *dart_get_l2(dart_dev_t *dart, u32 idx)
{
    u32 ttbr = idx >> 11;
    idx &= 0x7ff;

    u64 *l1 = dart_l1_at(dart, ttbr, true);
    if (!l1)
        return NULL;

    if (l1[idx] & DART_PTE_VALID) {
        u64 off = FIELD_GET(dart->params->offset_mask, l1[idx]) << DART_PTE_OFFSET_SHIFT;
        return (u64 *)off;
    }

#ifdef AURA_WINDOWS
    bool track_l2 = dart->legacy_mutable || dart->locked || dart->keep;
#else
    bool track_l2 = dart->legacy_mutable || dart->locked;
#endif

    if (track_l2 && legacy_l2_count >= LEGACY_L2_MAX_PAGES) {
        printf("dart[%lx %u]: legacy L2 reservation pool full (%zu/%d); refusing L1[%d][%u]\n",
               dart->regs, dart->device, legacy_l2_count, LEGACY_L2_MAX_PAGES, ttbr, idx);
        return NULL;
    }

    u64 *tbl = memalign(SZ_16K, SZ_16K);
    if (!tbl)
        return NULL;

    u64 offset = FIELD_PREP(dart->params->offset_mask, ((u64)tbl) >> DART_PTE_OFFSET_SHIFT);
    if (track_l2 &&
        (FIELD_GET(dart->params->offset_mask, offset) << DART_PTE_OFFSET_SHIFT) != (u64)tbl) {
        free(tbl);
        return NULL;
    }
    memset(tbl, 0, SZ_16K);
#ifdef AURA_WINDOWS
    dc_cvac_range(tbl, SZ_16K);
    dma_wmb();
#endif

    if (track_l2)
        legacy_l2_pages[legacy_l2_count++] = (u64)tbl;
    l1[idx] = offset | DART_PTE_VALID;
#ifdef AURA_WINDOWS
    dc_cvac_range(&l1[idx], sizeof(l1[idx]));
#endif

    return tbl;
}

static int dart_map_page(dart_dev_t *dart, uintptr_t iova, uintptr_t paddr, u32 flags)
{
    u32 top;
    u32 l2_index = (iova >> 14) & 0x7ff;

    u64 *l2 = dart_top_index(dart, iova, &top)
                  ? dart_get_l2(dart, (top << 11) | ((iova >> 25) & 0x7ff))
                  : NULL;
    if (!l2) {
        printf("dart: couldn't create l2 for iova %lx\n", iova);
        return -1;
    }

    if (l2[l2_index] & DART_PTE_VALID) {
        printf("dart: iova %lx already has a valid PTE: %lx\n", iova, l2[l2_index]);
        return -1;
    }

    u64 offset = FIELD_PREP(dart->params->offset_mask, paddr >> DART_PTE_OFFSET_SHIFT);

    l2[l2_index] = offset | dart->params->pte_flags | flags;
#ifdef AURA_WINDOWS
    dc_cvac_range(&l2[l2_index], sizeof(l2[l2_index]));
#endif

    return 0;
}

int dart_map_flags(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len, u32 flags)
{
    if (dart->failed || (dart->locked && !dart->legacy_mutable && !dart_locked_pt_writable(dart)))
        return -1;

    uintptr_t paddr = (uintptr_t)bfr;
    u64 offset = 0;

    if (len % SZ_16K)
        return -1;
    if (paddr % SZ_16K)
        return -1;
    if (iova % SZ_16K)
        return -1;

    while (offset < len) {
        int ret = dart_map_page(dart, iova + offset, paddr + offset, flags);

        if (ret) {
            dart_unmap(dart, iova, offset);
            return ret;
        }

        offset += SZ_16K;
    }

    dart_tlb_invalidate_range(dart, iova, len);
    /* The pages may already be visible to the device: the caller keeps them. */
    return dart->failed ? -1 : 0;
}

int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len)
{
    return dart_map_flags(dart, iova, bfr, len, 0);
}

static void dart_unmap_page(dart_dev_t *dart, uintptr_t iova)
{
    u32 ttbr;
    u32 l1_index = (iova >> 25) & 0x7ff;
    u32 l2_index = (iova >> 14) & 0x7ff;

    if (!dart_top_index(dart, iova, &ttbr))
        return;
    u64 *l1 = dart_l1_at(dart, ttbr, false);
    if (!l1)
        return;
    u64 entry = l1[l1_index];
    if (!(entry & DART_PTE_VALID))
        return;

    u64 off = FIELD_GET(dart->params->offset_mask, entry) << DART_PTE_OFFSET_SHIFT;
    u64 *l2 = (u64 *)off;
    l2[l2_index] = 0;
#ifdef AURA_WINDOWS
    dc_cvac_range(&l2[l2_index], sizeof(l2[l2_index]));
#endif
}

/* True only when the range is unmapped and the TLB invalidation completed, so the
 * pages behind it can be reused. */
bool dart_unmap_checked(dart_dev_t *dart, uintptr_t iova, size_t len)
{
    if (!dart || dart->failed ||
        (dart->locked && !dart->legacy_mutable && !dart_locked_pt_writable(dart)))
        return false;

    if (len % SZ_16K)
        return false;
    if (iova % SZ_16K)
        return false;

    for (size_t offset = 0; offset < len; offset += SZ_16K)
        dart_unmap_page(dart, iova + offset);

    dart_tlb_invalidate_range(dart, iova, len);
    return !dart->failed;
}

void dart_unmap(dart_dev_t *dart, uintptr_t iova, size_t len)
{
    (void)dart_unmap_checked(dart, iova, len);
}

void dart_free_l2(dart_dev_t *dart, uintptr_t iova)
{
    if (dart->failed || (dart->locked && !dart_locked_pt_writable(dart)))
        return;

    if (iova & ((1 << 25) - 1)) {
        printf("dart: %08lx is not at the start of L2 table\n", iova);
        return;
    }

    u32 ttbr;
    u32 l1_index = (iova >> 25) & 0x7ff;

    if (!dart_top_index(dart, iova, &ttbr))
        return;
    u64 *l1 = dart_l1_at(dart, ttbr, false);
    if (!l1)
        return;
    u64 entry = l1[l1_index];
    if (!(entry & DART_PTE_VALID))
        return;

    /* The table behind this root's entry: never look one up (or allocate one)
     * by the L1 index alone, which would land under root 0. */
    u64 *l2 = (u64 *)(FIELD_GET(dart->params->offset_mask, entry) << DART_PTE_OFFSET_SHIFT);

    for (u32 idx = 0; idx < 2048; idx++) {
        if (l2[idx] & DART_PTE_VALID) {
            printf("dart: %08lx is still mapped\n", iova + (idx << 14));
            return;
        }
    }
    /* A locked stream's inherited L2 tables belong to the bootloader; only
     * the ones dart_get_l2() allocated are ours to release. */
    if (dart->locked && !is_heap(l2))
        return;
    l1[l1_index] = 0;
    /* The unmaps flushed no more than their pages. The table must be out of the
     * DART's walks as well before its memory is used for anything else. */
    if (dart->params->tlb_invalidate_range) {
        dart->params->tlb_invalidate_range(dart, iova, SZ_32M);
        if (dart->failed)
            return;
    }
    dart_untrack_legacy_l2(l2);
    free(l2);
}

static void *dart_translate_internal(dart_dev_t *dart, uintptr_t iova, int silent)
{
    u32 ttbr;
    u32 l1_index = (iova >> 25) & 0x7ff;

    if (!dart->params || !dart_top_index(dart, iova, &ttbr) || ttbr >= dart_top_count(dart)) {
        if (!silent)
            printf("dart[%lx %u]: iova %lx is out of range\n", dart->regs, dart->device, iova);
        return NULL;
    }

    u64 *l1 = dart_l1_at(dart, ttbr, false);
    if (!l1) {
        if (!silent)
            printf("dart[%lx %u]: l1[%u] is not set\n", dart->regs, dart->device, ttbr);
        return NULL;
    }

    if (!(l1[l1_index] & DART_PTE_VALID)) {
        if (!silent)
            printf("dart[%lx %u]: l1 translation failure %x %lx\n", dart->regs, dart->device,
                   l1_index, iova);
        return NULL;
    }

    u32 l2_index = (iova >> 14) & 0x7ff;
    u64 *l2 = (u64 *)(FIELD_GET(dart->params->offset_mask, l1[l1_index]) << DART_PTE_OFFSET_SHIFT);

    if (!(l2[l2_index] & DART_PTE_VALID)) {
        if (!silent)
            printf("dart[%lx %u]: l2 translation failure %x:%x %lx\n", dart->regs, dart->device,
                   l1_index, l2_index, iova);
        return NULL;
    }

    u32 offset = iova & 0x3fff;
    void *base =
        (void *)(FIELD_GET(dart->params->offset_mask, l2[l2_index]) << DART_PTE_OFFSET_SHIFT);

    return base + offset;
}

void *dart_translate(dart_dev_t *dart, uintptr_t iova)
{
    return dart_translate_internal(dart, iova, 0);
}

/* Firmware locked this DART's root and stream registers; it keeps its tables. */
bool dart_is_locked(dart_dev_t *dart)
{
    return dart && dart->locked;
}

void *dart_translate_silent(dart_dev_t *dart, uintptr_t iova)
{
    return dart_translate_internal(dart, iova, 1);
}

/*
 * A T8110 stream's state for a walk that must not miss a live mapping. Read
 * only. 1: the DART is locked and the stream translates through a valid root,
 * which dart_walk_locked_t8110() can walk. 0: idle, the stream has no valid
 * translating root. -1: neither, which a caller must treat as live and
 * unwalkable: a SID past the T8110's streams, a window that does not cover the
 * stream's registers, a bypassed or remapping stream, or a valid root on a
 * DART that is not locked. DAPF bypass and a remap selector without remap
 * enable do not change the translation, as for the walk.
 */
int dart_t8110_stream_state(uintptr_t base, u64 size, u32 sid)
{
    if (sid >= (u32)dart_t8110.sid_count || size < DART_T8110_TTBR_OFF + 4 * ((u64)sid + 1))
        return -1;
    u32 protect = read32(base + DART_T8110_PROTECT);
    u32 tcr = read32(base + DART_T8110_TCR_OFF + 4 * sid);
    u32 ttbr = read32(base + DART_T8110_TTBR_OFF + 4 * sid);
    bool root = (tcr & DART_T8110_TCR_TRANSLATE_ENABLE) && (ttbr & DART_T8110_TTBR_VALID);
    if (!(tcr & (DART_T8110_TCR_BYPASS_DART | DART_T8110_TCR_REMAP_EN)) &&
        (!root || (protect & DART_T8110_PROTECT_TTBR_TCR)))
        return root;
    printf("dart: 0x%lx sid %u: protect %x tcr %x ttbr %x: not idle and not walkable\n", base, sid,
           protect, tcr, ttbr);
    return -1;
}

/*
 * The words that say how a T8110 stream translates: PROTECT, the stream's TCR and its TTBR.
 * Reads only; for a caller that checks a locked stream reads the same after a sleep.
 */
int dart_t8110_stream_regs(uintptr_t base, u64 size, u32 sid, u32 regs[3])
{
    if (sid >= (u32)dart_t8110.sid_count || size < DART_T8110_TTBR_OFF + 4 * ((u64)sid + 1))
        return -1;
    regs[0] = read32(base + DART_T8110_PROTECT);
    regs[1] = read32(base + DART_T8110_TCR_OFF + 4 * sid);
    regs[2] = read32(base + DART_T8110_TTBR_OFF + 4 * sid);
    return 0;
}

/*
 * The host address of a buffer a device names by its DVA, when every DART page it
 * touches (the tables' 16 KiB pages) translates to one contiguous range, else NULL.
 * The buffer need not start on a page boundary, so every page from the one holding
 * its first byte to the one holding its last is checked.
 */
void *dart_translate_range(dart_dev_t *dart, uintptr_t iova, size_t size)
{
    if (!dart || !size || iova > UINTPTR_MAX - (size - 1))
        return NULL;

    uintptr_t last = iova + (size - 1);
    /* High bits (>= 38) carry a window tag on some callers (e.g. Gen3 vm_base); a contiguous
     * range cannot cross a 256 GiB window boundary and alias into TTBR 0. */
    if ((iova >> 38) != (last >> 38))
        return NULL;

    void *start = dart_translate_silent(dart, iova);

    if (!start || (uintptr_t)start > UINTPTR_MAX - size)
        return NULL;
    uintptr_t next = (iova & ~(uintptr_t)(SZ_16K - 1)) + SZ_16K;
    for (uintptr_t page = next; page && page <= last; page += SZ_16K) {
        if (dart_translate_silent(dart, page) != (u8 *)start + (page - iova))
            return NULL;
    }
    return start;
}

/*
 * Walk the page tables of a locked T8110 DART stream without touching its
 * state: no stream is enabled, reset or invalidated. The stream must translate
 * through its tables (DAPF bypass and a remap selector without remap enable do
 * not change that); a bypassed or remapping stream, an invalid TTBR or tables
 * outside DRAM are refused. @visit is called for every valid L2 entry and stops
 * the walk by returning non-zero.
 */
int dart_walk_locked_t8110(uintptr_t base, u64 size, u8 sid, u64 dram_base, u64 dram_size,
                           int (*visit)(u64 iova, u64 paddr, void *opaque), void *opaque)
{
    u64 dram_end = dram_base + dram_size;

    /* The stream's TTBR is the highest register read; the window must cover it. */
    if (!visit || size < DART_T8110_TTBR_OFF + 4 * ((u64)sid + 1) || dram_size < SZ_16K ||
        dram_end <= dram_base)
        return -1;

    u32 tcr = read32(base + DART_T8110_TCR_OFF + 4 * sid);
    u32 ttbr = read32(base + DART_T8110_TTBR_OFF + 4 * sid);

    if (!(read32(base + DART_T8110_PROTECT) & DART_T8110_PROTECT_TTBR_TCR) ||
        !(tcr & DART_T8110_TCR_TRANSLATE_ENABLE) ||
        (tcr & (DART_T8110_TCR_BYPASS_DART | DART_T8110_TCR_REMAP_EN)) ||
        !(ttbr & DART_T8110_TTBR_VALID))
        return -1;

    u64 l1 = (u64)FIELD_GET(DART_T8110_TTBR_ADDR, ttbr) << DART_T8110_TTBR_SHIFT;
    if (l1 < dram_base || l1 > dram_end - SZ_16K)
        return -1;

    for (u32 i = 0; i < SZ_16K / sizeof(u64); i++) {
        u64 pte = ((const volatile u64 *)l1)[i];
        if (!(pte & DART_PTE_VALID))
            continue;

        u64 l2 = FIELD_GET(DART_T6000_PTE_OFFSET, pte) << DART_PTE_OFFSET_SHIFT;
        if (l2 < dram_base || l2 > dram_end - SZ_16K)
            return -1;

        for (u32 j = 0; j < SZ_16K / sizeof(u64); j++) {
            pte = ((const volatile u64 *)l2)[j];
            if (!(pte & DART_PTE_VALID))
                continue;

            u64 paddr = FIELD_GET(DART_T6000_PTE_OFFSET, pte) << DART_PTE_OFFSET_SHIFT;
            int ret = visit(((u64)i << 25) | ((u64)j << 14), paddr, opaque);
            if (ret)
                return ret;
        }
    }

    return 0;
}

u64 dart_search(dart_dev_t *dart, void *paddr)
{
    for (u32 ttbr = 0; ttbr < dart_top_count(dart); ++ttbr) {
        u64 *l1 = dart_l1_at(dart, ttbr, false);
        if (!l1)
            continue;
        for (u32 l1_index = 0; l1_index < 2048; l1_index++) {
            if (!(l1[l1_index] & DART_PTE_VALID))
                continue;

            u64 *l2 = (u64 *)(FIELD_GET(dart->params->offset_mask, l1[l1_index])
                              << DART_PTE_OFFSET_SHIFT);
            for (u32 l2_index = 0; l2_index < 2048; l2_index++) {
                if (!(l2[l2_index] & DART_PTE_VALID))
                    continue;
                u64 *dst = (u64 *)(FIELD_GET(dart->params->offset_mask, l2[l2_index])
                                   << DART_PTE_OFFSET_SHIFT);
                if (dst == paddr) {
                    u64 iova = ((u64)ttbr << 36) | ((u64)l1_index << 25) | ((u64)l2_index << 14);
                    if (dart->type == DART_GEN3)
                        iova |= dart->vm_base & ~GENMASK(35, 0);
                    return iova;
                }
            }
        }
    }

    return DART_PTR_ERR;
}

u64 dart_search_range(dart_dev_t *dart, u64 paddr, size_t len)
{
    if (!len || (paddr & (SZ_16K - 1)) || paddr > UINT64_MAX - len)
        return DART_PTR_ERR;

    for (u32 ttbr = 0; ttbr < dart_top_count(dart); ttbr++) {
        u64 *table = dart_l1_at(dart, ttbr, false);
        if (!table)
            continue;
        for (u32 l1 = 0; l1 < 2048; l1++) {
            if (!(table[l1] & DART_PTE_VALID))
                continue;
            u64 *l2 =
                (u64 *)(FIELD_GET(dart->params->offset_mask, table[l1]) << DART_PTE_OFFSET_SHIFT);
            for (u32 page = 0; page < 2048; page++) {
                if (!(l2[page] & DART_PTE_VALID))
                    continue;
                u64 first = FIELD_GET(dart->params->offset_mask, l2[page]) << DART_PTE_OFFSET_SHIFT;
                if (first != paddr)
                    continue;
                u64 iova = ((u64)ttbr << 36) | ((u64)l1 << 25) | ((u64)page << 14);
                if (dart_translate_range(dart, iova, len) == (void *)paddr) {
                    if (dart->type == DART_GEN3)
                        iova |= dart->vm_base & ~GENMASK(35, 0);
                    return iova;
                }
            }
        }
    }
    return DART_PTR_ERR;
}

u64 dart_find_iova(dart_dev_t *dart, s64 start, size_t len)
{
    if (len % SZ_16K)
        return -1;
    if (start < 0 || start % SZ_16K)
        return -1;

    /* High ADT windows still cover a 36-bit page-table address space. */
    uintptr_t end = dart->vm_base + (1LLU << 36);
    uintptr_t iova = start;

    while (iova + len <= end) {

        if (dart_translate_internal(dart, iova, 1) == NULL) {
            size_t size;
            for (size = SZ_16K; size < len; size += SZ_16K) {
                if (dart_translate_internal(dart, iova + size, 1) != NULL)
                    break;
            }
            if (size == len)
                return iova;

            iova += size + SZ_16K;
        } else
            iova += SZ_16K;
    }

    return DART_PTR_ERR;
}

/*
 * A locked DART's tables are the bootloader's, but the L2 tables dart_get_l2() added under its
 * roots are aura's heap, which the OS gets back as RAM. Unlink all empty heap L2s, invalidate once
 * per batch, and free/untrack them only if the invalidation succeeded. Any heap L2 that still maps
 * pages is kept; if it is not tracked in legacy_l2_pages for reservation, fail closed so the
 * caller does not hand unreserved heap back.
 */
static bool dart_release_locked_l2(dart_dev_t *dart)
{
    u64 *batch[64];
    size_t nbatch = 0;
    bool unlinked = false;
    bool kept_untracked = false;

    for (u32 ttbr = 0; ttbr < dart_top_count(dart); ++ttbr) {
        u64 *l1 = dart_l1_at(dart, ttbr, false);
        if (!l1)
            continue;
        for (int i = 0; i < SZ_16K / 8; ++i) {
            u64 entry = l1[i];
            if (!(entry & DART_PTE_VALID))
                continue;
            u64 *l2 = (u64 *)(FIELD_GET(dart->params->offset_mask, entry) << DART_PTE_OFFSET_SHIFT);
            if (!is_heap(l2))
                continue;
            int mapped = 0;
            for (int j = 0; j < SZ_16K / 8; ++j) {
                if (!(l2[j] & DART_PTE_VALID))
                    continue;
                if (mapped++ < 4)
                    printf("dart[%lx %u]: L1[%d][%d] keeps dva %lx -> %lx\n", dart->regs,
                           dart->device, ttbr, i,
                           ((u64)ttbr << 36) | ((u64)i << 25) | ((u64)j << 14),
                           FIELD_GET(dart->params->offset_mask, l2[j]) << DART_PTE_OFFSET_SHIFT);
            }
            if (mapped) {
                printf("dart[%lx %u]: L1[%d][%d] heap L2 %p still maps %d pages; kept\n",
                       dart->regs, dart->device, ttbr, i, l2, mapped);
                if (!dart_is_tracked_legacy_l2(l2)) {
                    if (legacy_l2_count < LEGACY_L2_MAX_PAGES)
                        legacy_l2_pages[legacy_l2_count++] = (u64)l2;
                    else
                        printf("dart[%lx %u]: legacy L2 reservation pool full (%zu/%d); "
                               "kept L1[%d][%d] heap L2 %p is unreserved\n",
                               dart->regs, dart->device, legacy_l2_count, LEGACY_L2_MAX_PAGES, ttbr,
                               i, l2);
                    kept_untracked = true;
                }
                continue;
            }
            l1[i] = 0;
            batch[nbatch++] = l2;
            if (nbatch == sizeof(batch) / sizeof(batch[0])) {
                dart->params->tlb_invalidate(dart);
                if (dart->failed)
                    return false;
                for (size_t k = 0; k < nbatch; k++) {
                    dart_untrack_legacy_l2(batch[k]);
                    free(batch[k]);
                }
                nbatch = 0;
                unlinked = true;
            }
        }
    }
    if (nbatch) {
        dart->params->tlb_invalidate(dart);
        if (dart->failed)
            return false;
        for (size_t k = 0; k < nbatch; k++) {
            dart_untrack_legacy_l2(batch[k]);
            free(batch[k]);
        }
        unlinked = true;
    }
    if (unlinked)
        printf("dart[%lx %u]: released aura's empty L2 tables from the locked DART\n", dart->regs,
               dart->device);
    if (kept_untracked)
        return false;
    return true;
}

/*
 * Disable the stream, then free its tables only once the invalidation that
 * retires them has completed. On failure the domain and every table stay
 * allocated, because the DART may still walk them.
 */
bool dart_shutdown_checked(dart_dev_t *dart)
{
    if (!dart || dart->failed)
        return false;
    if (dart->locked || dart->keep) {
        /* Display DARTs are opened with keep set; a locked one's heap L2s are still ours. */
        if (dart->locked && !dart_release_locked_l2(dart))
            return false;
        free(dart);
        return true;
    }

    write32(DART_TCR(dart), dart->params->tcr_disabled);

    for (int i = 0; i < dart->params->ttbr_count; ++i)
        if (is_heap(dart->l1[i]))
            write32(DART_TTBR(dart, i), 0);

    dart->params->tlb_invalidate(dart);
    if (dart->failed)
        return false;

#ifdef AURA_WINDOWS
    if (dart->three_tables) {
        if (dart->l1[0]) {
            for (u32 top = 0; top < DART_THREE_TABLE_ROOT_ENTRIES; ++top) {
                u64 root_entry = dart->l1[0][top];
                if (!(root_entry & DART_PTE_VALID))
                    continue;
                u64 *l1 = (u64 *)(FIELD_GET(dart->params->offset_mask, root_entry)
                                  << DART_PTE_OFFSET_SHIFT);
                for (int i = 0; i < SZ_16K / 8; ++i) {
                    u64 entry = l1[i];
                    if (!(entry & DART_PTE_VALID))
                        continue;
                    void *l2 = (void *)(FIELD_GET(dart->params->offset_mask, entry)
                                        << DART_PTE_OFFSET_SHIFT);
                    if (is_heap(l2)) {
                        dart_untrack_legacy_l2(l2);
                        free(l2);
                        l1[i] = 0;
                    }
                }
                if (is_heap(l1)) {
                    dart_untrack_legacy_l2(l1);
                    free(l1);
                    dart->l1[0][top] = 0;
                }
            }
        }
    } else
#endif
        for (int ttbr = 0; ttbr < dart->params->ttbr_count; ++ttbr) {
            if (!dart->l1[ttbr])
                continue;
            for (int i = 0; i < SZ_16K / 8; ++i) {
                u64 entry = dart->l1[ttbr][i];
                if (!(entry & DART_PTE_VALID))
                    continue;
                void *l2 =
                    (void *)(FIELD_GET(dart->params->offset_mask, entry) << DART_PTE_OFFSET_SHIFT);
                if (is_heap(l2)) {
                    free(l2);
                    dart->l1[ttbr][i] = 0;
                }
            }
        }

    for (int i = 0; i < dart->params->ttbr_count; ++i)
        if (is_heap(dart->l1[i]))
            free(dart->l1[i]);
    free(dart);
    return true;
}

/*
 * The tables a DART aura set up may still walk when its shutdown failed:
 * every heap root and every heap L2 table its roots point to. Locked and
 * kept DARTs have none of aura's; their tables are reserved elsewhere.
 */
int dart_collect_tables(dart_dev_t *dart, u64 *pages, size_t capacity, size_t *count)
{
    size_t used = 0;

    if (!count)
        return -1;
    *count = 0;
    if (!dart || !pages)
        return -1;
    if (dart->locked || dart->keep)
        return 0;
#ifdef AURA_WINDOWS
    if (dart->three_tables) {
        if (is_heap(dart->l1[0])) {
            if (used == capacity)
                return -1;
            pages[used++] = (u64)dart->l1[0];
            for (u32 top = 0; top < DART_THREE_TABLE_ROOT_ENTRIES; ++top) {
                u64 root_entry = dart->l1[0][top];
                if (!(root_entry & DART_PTE_VALID))
                    continue;
                u64 *l1 = (u64 *)(FIELD_GET(dart->params->offset_mask, root_entry)
                                  << DART_PTE_OFFSET_SHIFT);
                if (is_heap(l1)) {
                    if (used == capacity)
                        return -1;
                    pages[used++] = (u64)l1;
                }
                for (int i = 0; i < SZ_16K / 8; ++i) {
                    u64 entry = l1[i];
                    if (!(entry & DART_PTE_VALID))
                        continue;
                    void *l2 = (void *)(FIELD_GET(dart->params->offset_mask, entry)
                                        << DART_PTE_OFFSET_SHIFT);
                    if (!is_heap(l2))
                        continue;
                    if (used == capacity)
                        return -1;
                    pages[used++] = (u64)l2;
                }
            }
        }
    } else
#endif
        for (int ttbr = 0; ttbr < dart->params->ttbr_count; ++ttbr) {
            if (!is_heap(dart->l1[ttbr]))
                continue;
            if (used == capacity)
                return -1;
            pages[used++] = (u64)dart->l1[ttbr];
            for (int i = 0; i < SZ_16K / 8; ++i) {
                u64 entry = dart->l1[ttbr][i];
                if (!(entry & DART_PTE_VALID))
                    continue;
                void *l2 =
                    (void *)(FIELD_GET(dart->params->offset_mask, entry) << DART_PTE_OFFSET_SHIFT);
                if (!is_heap(l2))
                    continue;
                if (used == capacity)
                    return -1;
                pages[used++] = (u64)l2;
            }
        }
    *count = used;
    return 0;
}

void dart_shutdown(dart_dev_t *dart)
{
    (void)dart_shutdown_checked(dart);
}

bool dart_has_failed(dart_dev_t *dart)
{
    return !dart || dart->failed;
}

/* Reservation failure is fatal to handoff: firmware can still follow a table
 * after its handle has gone away, including when initialization is retried. */
int dart_reserve_legacy_tables(void *dt, u64 dram_base, u64 dram_size)
{
    if (!legacy_l2_count)
        return 0;
    if (!dt || legacy_l2_count > LEGACY_L2_MAX_PAGES || dram_size < SZ_16K ||
        dram_base > UINT64_MAX - dram_size)
        return -1;

    for (size_t i = 0; i < legacy_l2_count; i++) {
        u64 page = legacy_l2_pages[i];
        if ((page & (SZ_16K - 1)) || page < dram_base || page - dram_base > dram_size - SZ_16K)
            return -1;
    }
    for (size_t i = 0; i < legacy_l2_count; i++)
        if (fdt_add_mem_rsv(dt, legacy_l2_pages[i], SZ_16K))
            return -1;
    return 0;
}

u64 dart_vm_base(dart_dev_t *dart)
{
    return dart->vm_base;
}
