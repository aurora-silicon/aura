/* SPDX-License-Identifier: MIT */

#include "hv.h"
#include "adt.h"
#include "cpu_regs.h"
#include "dart.h"
#include "exception.h"
#include "guest_diag.h"
#include "hv_logstrip.h"
#include "hv_platform.h"
#include "hv_s2r_soc.h"
#include "hv_sleep.h"
#include "malloc.h"
#include "mcc.h"
#include "memory.h"
#include "pmgr.h"
#include "smp.h"
#include "string.h"
#include "usb.h"
#include "utils.h"
#include "xnuboot.h"

extern bool hv_started_cpus[MAX_CPUS];
extern bool hv_setup_pending[MAX_CPUS];
extern u64 hv_windows_flags;
extern u64 hv_tick_interval;

/*
 * Guest framebuffer shadow (J813).
 *
 * iBoot hands this panel over as 30bpp X2R10G10B10: still four bytes per pixel,
 * but ten bits per channel, B at [11:2], G at [21:12], R at [31:22]. Mu reports
 * that faithfully as a PixelBitMask mode (SimpleFbDxe.c), and Windows'
 * BasicDisplay drives only 32-bit BGRA -- so it declines the framebuffer and the
 * installer runs with nowhere to draw.
 *
 * m1n1 solves this on J414s inside display_configure(), by asking the DCP to
 * scan the surface out as BGRA. That path hangs on T8142, whose DCP is
 * iop,ascwrap-v6 (see the comment in src/display.c), so instead of changing what
 * the hardware scans out we change what the guest writes into: the guest gets a
 * real BGRA buffer and we repack it into the scanout from the tick.
 *
 * This is the same conversion Mu does in SimpleFbEncodePixel for its own Blt
 * calls. Mu's copy stops mattering at ExitBootServices, when Windows takes the
 * framebuffer over and writes it directly.
 *
 * The shadow comes from m1n1's heap, which sits in the hole between the guest's
 * RAM-LOW and RAM-HIGH windows: memory the guest will never allocate, but that
 * hv_map_hw() can hand it at its own address.
 */
static u32 *hv_fb_shadow;
/*
 * Where the converter reads the shadow: its write-back alias when there is one (see
 * hv_fb_convert_slice() and docs/windows-fb-cached-read.md), else the Normal-NC identity mapping.
 */
static const u32 *hv_fb_source;
static bool hv_fb_source_cached;
static u32 *hv_fb_scanout;
static u32 hv_fb_stride_px;
static u32 hv_fb_height;
static u64 hv_fb_cursor; /* lines converted since start; the line is cursor % height */
#ifndef RELEASE
static u32 hv_fb_lines;
static u64 hv_fb_report_next;
#endif
static u64 hv_fb_epoch; /* when pass 0 of the paced idle conversion was due */
static u64 hv_fb_tick_next_due;

/* Per-CPU cost of the conversion, one writer each, summed once a second by hv_fb_report(). */
struct hv_fb_cost {
    u64 maint; /* clean+invalidate of the band, host counter units */
    u64 copy;  /* reading, converting and writing it */
    u64 lines;
    u64 paced; /* idle steps declined because the next pass was not due */
} ALIGNED(64);
static struct hv_fb_cost hv_fb_cost[MAX_CPUS];

/*
 * The heap's write-back alias of a heap address. memory.c maps all of RAM a second time at
 * PA | REGION_RW_EL0 (Normal, write-back; m1n1 writes its page tables through it), and
 * hv_fb_init() remaps only the identity range of the shadow to Normal-NC, so this alias exists
 * already. NULL if the address cannot carry the alias bit.
 */
static const u32 *hv_fb_cached_alias(const u32 *p)
{
    u64 a = (u64)p;

    if (a & (REGION_RWX_EL0 | REGION_RW_EL0 | REGION_RX_EL1))
        return NULL;
    return (const u32 *)(a | REGION_RW_EL0);
}

/*
 * Start-up proof that the cached read is coherent here; docs/windows-fb-cached-read.md.
 *
 * Everything rests on "after dc civac and a DSB, a write-back read returns what a non-cacheable
 * write put in DRAM, on any core, whatever another core still holds". Apple cores can turn DC
 * by-VA operations into no-ops with a chicken bit we cannot read on T8142, and nobody can see
 * the panel, so the machine has to show it before the converter relies on it.
 */
#define HV_FB_SELFTEST_BYTES SZ_1M
#define HV_FB_SELFTEST_NOTE  48

enum hv_fb_selftest_op { HV_FB_ST_WRITE, HV_FB_ST_HOLD, HV_FB_ST_PEEK, HV_FB_ST_CHECK };

struct hv_fb_selftest {
    volatile u32 *nc;       /* the region through the shadow's Normal-NC identity mapping */
    const volatile u32 *wb; /* the same region through the write-back alias */
    u32 words;
    bool ok;   /* every call so far ran and returned; after the first failure none is made */
    bool hung; /* a secondary may still run a call later: it could write the region */
};

/* One step on the calling CPU: words that differ from (pattern ^ index) after it. */
static u64 hv_fb_selftest_step(u64 job, u64 op, u64 pattern)
{
    struct hv_fb_selftest *t = (struct hv_fb_selftest *)job;
    u64 bad = 0;

    if (op == HV_FB_ST_WRITE) {
        for (u32 i = 0; i < t->words; i++)
            t->nc[i] = (u32)pattern ^ i;
        sysop("dsb sy");
        return 0;
    }
    if (op == HV_FB_ST_CHECK) {
        dc_civac_range((void *)t->wb, (size_t)t->words * sizeof(u32));
        sysop("dsb sy");
    }
    for (u32 i = 0; i < t->words; i++)
        bad += t->wb[i] != ((u32)pattern ^ i);
    return op == HV_FB_ST_HOLD ? 0 : bad;
}

/* Runs on a secondary: MMU on for the test. Returns 1 if it was on already (it then stays on). */
static u64 hv_fb_selftest_mmu_on(void)
{
    sysop("isb");
    if (mrs(SCTLR_EL1) & SCTLR_M)
        return 1;
    mmu_init_secondary_local();
    return 0;
}

/* fn on a secondary, two seconds at most; any failure ends the test (no further calls). */
static u64 hv_fb_selftest_remote(struct hv_fb_selftest *t, int cpu, void *fn, u64 a0, u64 a1,
                                 u64 a2)
{
    u64 ret = ~0UL;

    if (!t->ok)
        return ~0UL;
    int rc = smp_call4(cpu, fn, a0, a1, a2, 0);
    if (!rc)
        rc = smp_wait_timed(cpu, &ret, 2000);
    if (rc) {
        t->ok = false;
        t->hung |= rc == SMP_TIMEOUT;
        return ~0UL;
    }
    return ret;
}

static u64 hv_fb_selftest_on(struct hv_fb_selftest *t, int cpu, enum hv_fb_selftest_op op,
                             u32 pattern)
{
    if (cpu == smp_id())
        return t->ok ? hv_fb_selftest_step((u64)t, op, pattern) : ~0UL;
    return hv_fb_selftest_remote(t, cpu, hv_fb_selftest_step, (u64)t, op, pattern);
}

static u64 hv_fb_selftest_mpidr(int cpu)
{
    return cpu == smp_id() ? mrs(MPIDR_EL1) & 0xffffff : smp_get_mpidr(cpu);
}

static char hv_fb_selftest_class(int cpu)
{
    u64 mpidr = hv_fb_selftest_mpidr(cpu);

    return mpidr & MPIDR_CORE_TYPE_P ? 'p' : mpidr & MPIDR_CORE_TYPE_M ? 'm' : 'e';
}

/*
 * One cross-core case: X reads the lines into its caches, Z writes new data through NC, Y checks,
 * then X checks. Only the two clean+invalidate reads must be exact; the reads before them say
 * whether a stale line was there to catch. The note names the case "<holder><checker>" by class.
 */
static bool hv_fb_selftest_cross(struct hv_fb_selftest *t, int x, int z, int y, u32 seed,
                                 char *note)
{
    int boot = smp_id();
    u64 base = hv_fb_selftest_on(t, boot, HV_FB_ST_WRITE, seed);
    base |= hv_fb_selftest_on(t, boot, HV_FB_ST_CHECK, seed);
    hv_fb_selftest_on(t, x, HV_FB_ST_HOLD, seed);
    hv_fb_selftest_on(t, z, HV_FB_ST_WRITE, seed ^ 0x5a5a5a5a);
    u64 y_peek = hv_fb_selftest_on(t, y, HV_FB_ST_PEEK, seed ^ 0x5a5a5a5a);
    u64 y_bad = hv_fb_selftest_on(t, y, HV_FB_ST_CHECK, seed ^ 0x5a5a5a5a);
    u64 x_peek = hv_fb_selftest_on(t, x, HV_FB_ST_PEEK, seed ^ 0x5a5a5a5a);
    u64 x_bad = hv_fb_selftest_on(t, x, HV_FB_ST_CHECK, seed ^ 0x5a5a5a5a);

    if (!t->ok)
        return false;
    snprintf(note, HV_FB_SELFTEST_NOTE, "%c%c checker %s/%lu holder %s/%lu",
             hv_fb_selftest_class(x), hv_fb_selftest_class(y), y_peek ? "stale" : "fresh", y_bad,
             x_peek ? "stale" : "fresh", x_bad);
    return !base && !y_bad && !x_bad;
}

/*
 * Two non-boot CPUs of the boot CPU's cluster and two of another; false if they do not exist.
 * CPUs already handed to the guest (or being started for it) are not ours to call.
 */
static bool hv_fb_selftest_pick(u64 cluster, bool match, u64 skip, int out[2])
{
    int n = 0;

    for (int cpu = 0; cpu < MAX_CPUS && n < 2; cpu++) {
        if (cpu == smp_id() || !smp_is_alive(cpu) || hv_started_cpus[cpu] || hv_setup_pending[cpu])
            continue;
        u64 c = (smp_get_mpidr(cpu) >> 8) & 0xffff;
        if ((c == cluster) != match || (!match && c == skip))
            continue;
        if (n == 1 && !match && ((smp_get_mpidr(out[0]) >> 8) & 0xffff) != c)
            continue;
        out[n++] = cpu;
    }
    return n == 2;
}

static bool hv_fb_selftest_cpus(int same[2], int other[2])
{
    u64 cluster = (hv_fb_selftest_mpidr(smp_id()) >> 8) & 0xffff;

    if (hv_fb_selftest_pick(cluster, true, 0, same))
        return hv_fb_selftest_pick(cluster, false, cluster, other);
    /* Boot cluster too small (T6000: two E cores): use two clusters that are not the boot one. */
    if (!hv_fb_selftest_pick(cluster, false, cluster, same))
        return false;
    return hv_fb_selftest_pick(cluster, false, (smp_get_mpidr(same[0]) >> 8) & 0xffff, other);
}

/*
 * Returns false only when a secondary hung (guest entry must then be refused: it may still write
 * the region). Otherwise it decides hv_fb_source_cached and prints one line; the region is zero
 * again either way.
 */
static bool hv_fb_selftest(void)
{
    struct hv_fb_selftest t = {
        .nc = hv_fb_shadow,
        .wb = hv_fb_source,
        .words = HV_FB_SELFTEST_BYTES / sizeof(u32),
        .ok = true,
    };
    int same[2] = {-1, -1}, other[2] = {-1, -1};
    char same_note[24] = "-", c1[HV_FB_SELFTEST_NOTE] = "-", c2[HV_FB_SELFTEST_NOTE] = "-";
    char c3[HV_FB_SELFTEST_NOTE] = "-";
    const char *failed = NULL;
    int boot = smp_id();
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    u64 t0 = hv_host_counter();

    if ((u64)hv_fb_stride_px * hv_fb_height * sizeof(u32) < HV_FB_SELFTEST_BYTES) {
        failed = "shadow smaller than the test region";
        goto verdict;
    }
    if (!hv_fb_selftest_cpus(same, other)) {
        failed = "fewer than two free non-boot CPUs in each of two clusters";
        goto verdict;
    }

    exc_guard = GUARD_MARK | GUARD_SILENT;

    /* Same core: the boot CPU caches A, B is written NC, maintenance must bring B. */
    u64 base = hv_fb_selftest_on(&t, boot, HV_FB_ST_WRITE, 0x13572468);
    base |= hv_fb_selftest_on(&t, boot, HV_FB_ST_CHECK, 0x13572468);
    hv_fb_selftest_on(&t, boot, HV_FB_ST_HOLD, 0x13572468);
    hv_fb_selftest_on(&t, boot, HV_FB_ST_WRITE, 0x24681357);
    u64 peek = hv_fb_selftest_on(&t, boot, HV_FB_ST_PEEK, 0x24681357);
    u64 bad = hv_fb_selftest_on(&t, boot, HV_FB_ST_CHECK, 0x24681357);
    snprintf(same_note, sizeof(same_note), "%s/%lu", peek ? "stale" : "fresh", bad);
    if (base || bad)
        failed = "same core";

    /* The participating secondaries need their MMU on to use the alias; restored afterwards. */
    int parts[4] = {same[0], same[1], other[0], other[1]};
    bool was_on[4] = {0};
    int up = 0; /* parts[0..up) answered */
    while (up < 4 && !failed) {
        u64 r = hv_fb_selftest_remote(&t, parts[up], hv_fb_selftest_mmu_on, 0, 0, 0);
        if (!t.ok)
            failed = "secondary MMU start";
        else
            was_on[up++] = r == 1;
    }
    /* Lines held on the other cluster, checked here; held here, checked there; same cluster. */
    if (!failed && !hv_fb_selftest_cross(&t, other[0], same[0], boot, 0x0badcafe, c1))
        failed = t.ok ? "cross-cluster, held there" : "secondary call";
    if (!failed && !hv_fb_selftest_cross(&t, same[0], other[0], other[1], 0x600df00d, c2))
        failed = t.ok ? "cross-cluster, held here" : "secondary call";
    if (!failed && !hv_fb_selftest_cross(&t, same[0], other[0], same[1], 0x7e57ab1e, c3))
        failed = t.ok ? "same cluster" : "secondary call";

    /* Zero again through NC and drop every cached copy, whatever the verdict. */
    for (u32 i = 0; i < t.words; i++)
        t.nc[i] = 0;
    sysop("dsb sy");
    dc_civac_range((void *)t.wb, HV_FB_SELFTEST_BYTES);
    sysop("dsb sy");
    /* Every CPU brought up goes back to MMU-off, even after a failed case. */
    for (int i = 0; i < up && !t.hung; i++) {
        if (was_on[i])
            continue;
        t.ok = true;
        hv_fb_selftest_remote(&t, parts[i], mmu_disable, 0, 0, 0); /* also flushes it by set/way */
        if (!t.ok && !failed)
            failed = "secondary MMU stop";
    }
    if (!failed && exc_count != before)
        failed = "exception"; /* a skipped load or maintenance op: trust nothing the test did */
    exc_guard = saved;
    if (failed) /* maintenance by VA may be a no-op: flush this CPU by set/way */
        dcsw_op_all(DCSW_OP_DCCISW);

verdict:;
    u64 us = (hv_host_counter() - t0) * 1000000 / (mrs(CNTFRQ_EL0) ? mrs(CNTFRQ_EL0) : 1);
    if (failed) {
        hv_fb_source = hv_fb_shadow;
        hv_fb_source_cached = false;
    }
    printf("HV: fb cached-read self-test: %s%s%s in %lu us, %u KiB (same %s; %s; %s; %s)%s\n",
           failed ? "FAIL (" : "PASS", failed ? failed : "", failed ? ")" : "", us,
           (u32)(HV_FB_SELFTEST_BYTES / 1024), same_note, c1, c2, c3,
           failed ? " -- reading the shadow non-cacheable" : "");
    return !t.hung;
}

/*
 * Rows beside the camera notch: the panel below them is 16:N, N a whole number (as
 * fb_notch_height() in kboot.c, which Windows builds do not link). 0 if there are none.
 */
static u64 hv_fb_notch_height(u64 width, u64 height)
{
    u64 below = width * (height * 16 / width) / 16;

    return below && below < height ? height - below : 0;
}

static u64 hv_fb_hidden_rows(const struct boot_args *gba)
{
    int product = adt_path_offset(adt, "/product");
    u32 notch = 0;

    if (!hv_soc_caps_get()->hide_notch || product < 0 ||
        ADT_GETPROP(adt, product, "partially-occluded-display", &notch) < 0 || !notch)
        return 0;
    return hv_fb_notch_height(gba->video.width, gba->video.height);
}

static void hv_fb_alloc_dirty_cache(u32 height);
static void hv_fb_reset_dirty_cache(void);

/* Standalone Mu omits RAM above the guest top. AppleDisplay needs the inherited
 * DCP, scanout and PIODMA tables there, including writable takeover slots in
 * the roots. Validate the whole set before creating any stage-2 mappings. */
static bool hv_fb_map_display_tables(const struct boot_args *gba)
{
    struct {
        const char *path;
        u32 sid;
        u64 region[2], roots, l2;
    } streams[] = {
        {.path = "/arm-io/dart-dcp", .sid = 0},
        {.path = "/arm-io/dart-disp0", .sid = 0},
        {.path = "/arm-io/dart-disp0", .sid = 4},
    };

    if (!hv_standalone_mu_active() || !gba || !gba->video.base || !ram_base ||
        ram_base > UINT64_MAX - mem_size_actual || gba->phys_base < ram_base ||
        gba->phys_base > UINT64_MAX - gba->mem_size)
        return true;

    u64 top = gba->phys_base + gba->mem_size;
    for (size_t i = 0; i < ARRAY_SIZE(streams); i++) {
        int trace[8];
        int node = adt_path_offset_trace(adt, streams[i].path, trace);
        if (node < 0 || !adt_is_compatible(adt, node, "dart,t6000"))
            return true;

        char prop[24];
        snprintf(prop, sizeof(prop), "pt-region-%u", streams[i].sid);
        u64 base, size;
        if (ADT_GETPROP_ARRAY(adt, node, prop, streams[i].region) != sizeof(streams[i].region) ||
            adt_get_reg(adt, trace, "reg", 0, &base, &size) < 0)
            return true;

        u64 lo = streams[i].region[0], hi = streams[i].region[1];
        if (lo < top || hi <= lo || hi > ram_base + mem_size_actual)
            goto invalid;
        for (size_t j = 0; j < mcc_carveout_count; j++) {
            u64 start = mcc_carveouts[j].base, len = mcc_carveouts[j].size;
            if (len && start < hi && (start >= lo || len > lo - start))
                goto invalid;
        }
        for (size_t j = 0; j < i; j++)
            if (lo < streams[j].region[1] && hi > streams[j].region[0])
                goto invalid;

        if (i == 0 &&
            (pmgr_adt_is_powered("/arm-io/dcp") != 1 || pmgr_adt_is_powered("/arm-io/disp0") != 1))
            return true;
        if (dart_collect_t6000_tables(base, size, streams[i].sid, lo, hi, &streams[i].roots,
                                      &streams[i].l2))
            goto invalid;
    }

    for (size_t i = 0; i < ARRAY_SIZE(streams); i++) {
        u64 pages = streams[i].roots | streams[i].l2;
        while (pages) {
            unsigned int index = __builtin_ctzll(pages);
            u64 pa = streams[i].region[0] + index * SZ_16K;
            bool root = streams[i].roots & BIT(index);
            if ((root ? hv_map_hw(pa, pa, SZ_16K) : hv_map_hw_ro(pa, pa, SZ_16K)) < 0)
                return false;
            pages &= pages - 1;
        }
    }
    return true;

invalid:
    printf("HV: invalid inherited display DART tables, leaving them unmapped\n");
    return true;
}

bool hv_fb_init(struct boot_args *gba)
{
    if (!hv_fb_map_display_tables(gba)) {
        printf("HV: cannot map display DART tables; guest entry refused\n");
        return false;
    }

    if (!(hv_windows_flags & HV_WINDOWS_FB_SHADOW))
        return true;

    /* Accept only the live X2R10G10B10 scanout; never reinterpret guessed memory. */
    if (!gba || (cur_boot_args.video.depth & 0xff) != 30 ||
        gba->video.base != cur_boot_args.video.base ||
        gba->video.stride != cur_boot_args.video.stride ||
        gba->video.width != cur_boot_args.video.width ||
        gba->video.height != cur_boot_args.video.height || (gba->video.depth & 0xff) != 30 ||
        !gba->video.base || !gba->video.width || !gba->video.height || gba->video.width > 16384 ||
        gba->video.height > 16384 || gba->video.stride < gba->video.width * 4 ||
        gba->video.stride > 65536 || (gba->video.stride & 3)) {
        printf("HV: unsupported framebuffer layout for BGRA conversion\n");
        return false;
    }

    /* The guest's screen starts below the notch; the rows beside it stay black. */
    u64 hidden = hv_fb_hidden_rows(gba);
    u64 height = gba->video.height - hidden;
    u64 size = ALIGN_UP((u64)gba->video.stride * height, SZ_16K);
    /* A session that may hibernate goes on drawing to the address it got before the image. */
    hv_fb_shadow = (u32 *)hv_windows_hib_fb_slot(size);
    if (!hv_fb_shadow)
        hv_fb_shadow = memalign(SZ_16K, size);
    if (!hv_fb_shadow) {
        printf("HV: cannot allocate BGRA shadow\n");
        return false;
    }
    memset(hv_fb_shadow, 0, size);
    dc_civac_range(hv_fb_shadow, size);
    sysop("dsb sy");
    mmu_add_mapping((u64)hv_fb_shadow, (u64)hv_fb_shadow, size, MAIR_IDX_NORMAL_NC, PERM_RW);
    if (hv_map_hw((u64)hv_fb_shadow, (u64)hv_fb_shadow, size) < 0) {
        printf("HV: cannot map BGRA shadow; guest entry refused\n");
        /* Keep the allocation reserved: its host mapping is now non-cacheable. */
        hv_fb_shadow = NULL;
        return false;
    }

    hv_fb_stride_px = gba->video.stride / 4;
    hv_fb_scanout = (u32 *)gba->video.base + hidden * hv_fb_stride_px;
    hv_fb_height = height;
    hv_fb_source = hv_fb_cached_alias(hv_fb_shadow);
    hv_fb_source_cached = hv_fb_source != NULL;
    if (!hv_fb_source_cached)
        hv_fb_source = hv_fb_shadow;
    /* Before the guest can touch the shadow: prove the cached read, or fall back to NC. */
    if (hv_fb_source_cached && !hv_fb_selftest()) {
        printf("HV: a secondary did not answer the framebuffer self-test; guest entry refused\n");
        hv_fb_shadow = NULL;
        return false;
    }
    hv_fb_epoch = hv_host_counter();
    __atomic_store_n(&hv_fb_tick_next_due, 0, __ATOMIC_RELEASE);
    hv_fb_alloc_dirty_cache(height);
    hv_fb_reset_dirty_cache();
    if (hidden) {
        memset((void *)gba->video.base, 0, hidden * gba->video.stride);
        printf("HV: %lu rows beside the notch hidden from the guest\n", hidden);
    }
    gba->video.base = (u64)hv_fb_shadow;
    gba->video.height = height;
    gba->video.depth = (gba->video.depth & ~0xffUL) | 32;
    /* Guest PrePi reads guest boot_args with MMU/caches off before enabling Stage-1. */
    dc_civac_range(gba, sizeof(*gba));
    sysop("dsb sy");
    printf("HV: BGRA shadow %p -> X2R10G10B10 scanout %p (%ux%u), read %s\n", hv_fb_shadow,
           hv_fb_scanout, hv_fb_stride_px, hv_fb_height,
           hv_fb_source_cached ? "write-back alias" : "non-cacheable");
    return true;
}

/*
 * Convert `lines` scanlines, continuing from wherever the previous caller
 * stopped.
 *
 * Deliberately not a whole frame. This first ran as one full pass from
 * hv_tick(), which executes with the big hypervisor lock held -- 17 MB of
 * non-cached read plus write, once a second, stalling every other core's EL2
 * entry. Measured cost: guest interrupt throughput fell from bursts of ~120 per
 * tick to a flat 2-3, and the installer's spinner visibly crawled.
 *
 * The callers that matter are cores about to park in WFI, which get here on the
 * fast path in hv_exc_sync() *without* taking that lock, so the work lands on
 * cores that were going to idle anyway. hv_tick() still contributes a slice so a
 * guest that never idles keeps refreshing. The cursor is shared and advanced
 * atomically, so several cores just take different bands.
 */
static u32 hv_fb_paused;
#define HV_FB_COLD_SWEEP_PERIOD 6U
#define HV_FB_HOT_FRAMES        6U
#define HV_FB_HOT_MARGIN        16U
static u64 *hv_fb_row_hash;
static u8 *hv_fb_row_hash_valid;
static u8 *hv_fb_row_hot;
static u32 hv_fb_hash_rows;

static void hv_fb_alloc_dirty_cache(u32 height)
{
    free(hv_fb_row_hash);
    free(hv_fb_row_hash_valid);
    free(hv_fb_row_hot);
    hv_fb_row_hash = NULL;
    hv_fb_row_hash_valid = NULL;
    hv_fb_row_hot = NULL;
    hv_fb_hash_rows = 0;

    if (!height || height > 8192)
        return;
    u64 *hashes = calloc(height, sizeof(*hashes));
    u8 *valid = calloc(height, sizeof(*valid));
    u8 *hot = calloc(height, sizeof(*hot));
    if (!hashes || !valid || !hot) {
        free(hashes);
        free(valid);
        free(hot);
        return;
    }
    hv_fb_row_hash = hashes;
    hv_fb_row_hash_valid = valid;
    hv_fb_row_hot = hot;
    hv_fb_hash_rows = height;
}

static void hv_fb_reset_dirty_cache(void)
{
    if (hv_fb_row_hash_valid && hv_fb_hash_rows)
        memset(hv_fb_row_hash_valid, 0, hv_fb_hash_rows);
    if (hv_fb_row_hot && hv_fb_hash_rows)
        memset(hv_fb_row_hot, 0, hv_fb_hash_rows);
    __atomic_store_n(&hv_fb_cursor, 0, __ATOMIC_RELAXED);
}

static void hv_fb_invalidate_rows(u32 from, u32 to)
{
    if (!hv_fb_row_hash_valid || !hv_fb_row_hot || !hv_fb_hash_rows)
        return;
    if (to > hv_fb_hash_rows)
        to = hv_fb_hash_rows;
    for (u32 y = from; y < to; y++) {
        __atomic_store_n(&hv_fb_row_hash_valid[y], 0, __ATOMIC_RELEASE);
        __atomic_store_n(&hv_fb_row_hot[y], HV_FB_HOT_FRAMES, __ATOMIC_RELAXED);
    }
}

static inline u64 hv_fb_hash_row(const u32 *src, u32 width_px)
{
    u32 h0 = 0xffffffffU;
    u32 h1 = 0x12345678U;
    u32 h2 = 0x9e3779b9U;
    u32 h3 = 0x85ebca6bU;
    const u64 *p = (const u64 *)src;
    u32 pairs = width_px >> 1;
    u32 i = 0;

    for (; i + 3 < pairs; i += 4) {
        u64 v0 = p[i];
        u64 v1 = p[i + 1];
        u64 v2 = p[i + 2];
        u64 v3 = p[i + 3];
        __asm__("crc32x %w0, %w0, %x1" : "+r"(h0) : "r"(v0));
        __asm__("crc32x %w0, %w0, %x1" : "+r"(h1) : "r"(v1));
        __asm__("crc32x %w0, %w0, %x1" : "+r"(h2) : "r"(v2));
        __asm__("crc32x %w0, %w0, %x1" : "+r"(h3) : "r"(v3));
    }
    for (; i < pairs; i++) {
        u64 v = p[i];
        __asm__("crc32x %w0, %w0, %x1" : "+r"(h0) : "r"(v));
    }
    if (width_px & 1) {
        u32 v = src[width_px - 1];
        __asm__("crc32w %w0, %w0, %w1" : "+r"(h0) : "r"(v));
    }
    u64 mix_lo = ((u64)h2 << 32) | h3;
    __asm__("crc32x %w0, %w0, %x1" : "+r"(h0) : "r"(mix_lo));
    __asm__("crc32cx %w0, %w0, %x1" : "+r"(h1) : "r"(mix_lo));
    return ((u64)h0 << 32) | h1;
}

/* Whether aura still copies the guest's framebuffer to the panel (not paused for DCP scanout). */
bool hv_fb_shadow_running(void)
{
    return !__atomic_load_n(&hv_fb_paused, __ATOMIC_RELAXED);
}

u64 hv_fb_shadow_ctl(u64 action)
{
    const struct hv_soc_caps *caps = hv_soc_caps_get();
    u32 prev = __atomic_load_n(&hv_fb_paused, __ATOMIC_RELAXED);

    if (action == HV_FB_SHADOW_CTL_PAUSE) {
        if (__atomic_exchange_n(&hv_fb_paused, 1, __ATOMIC_RELAXED) == 0) {
            printf("HV: fb shadow conversion paused (DCP direct scanout active)\n");
            if (caps->lower_tick_when_fb_paused) {
                u64 slow = mrs(CNTFRQ_EL0) / HV_WINDOWS_IDLE_TICK_RATE;
                __atomic_store_n(&hv_tick_interval, slow, __ATOMIC_RELEASE);
                printf("HV: %s: primary host tick lowered to %u Hz\n", caps->name,
                       HV_WINDOWS_IDLE_TICK_RATE);
            }
        }
    } else if (action == HV_FB_SHADOW_CTL_RESUME) {
        if (__atomic_load_n(&hv_fb_paused, __ATOMIC_RELAXED) != 0) {
            hv_fb_reset_dirty_cache();
            __atomic_store_n(&hv_fb_tick_next_due, 0, __ATOMIC_RELEASE);
            if (__atomic_exchange_n(&hv_fb_paused, 0, __ATOMIC_RELEASE) != 0) {
                if (caps->lower_tick_when_fb_paused) {
                    u64 rate = hv_windows_active_tick_rate();
                    __atomic_store_n(&hv_tick_interval, mrs(CNTFRQ_EL0) / rate, __ATOMIC_RELEASE);
                }
                printf("HV: fb shadow conversion resumed\n");
            }
        }
    } else if (action == HV_FB_SHADOW_CTL_QUERY_CAPS) {
        u64 out_caps = HV_AURA_CAP_VALID;
        if (caps->supports_deep_wfi_cap && cpu_features->apple_sysregs_unlocked)
            out_caps |= HV_AURA_CAP_DEEP_WFI;
        if (hv_standby_wake_supported())
            out_caps |= HV_AURA_CAP_STANDBY_WAKE;
        if (hv_sleep_supported())
            out_caps |= HV_AURA_CAP_SOC_SLEEP;
        if (usb_proxy_phy_supported())
            out_caps |= HV_AURA_CAP_USB_PROXY_CTL;
        if (hv_s2r_soc_can_commit())
            out_caps |= HV_AURA_CAP_STANDBY_SLEEP;
        if (hv_adt_el2_info(NULL, NULL, NULL))
            out_caps |= HV_AURA_CAP_ADT_INFO;
        return out_caps;
    }
    return prev;
}

static bool hv_fb_banner_active;
static char hv_fb_banner_lines[3][160];

static void hv_fb_stamp_banner_scanout(void);

#define HV_FB_LOGSTRIP_ROWS  23
#define HV_FB_LOGSTRIP_PITCH 34
static u32 hv_fb_logstrip_top(void);
static void hv_fb_stamp_logstrip_scanout(void);

void hv_fb_convert_slice(u32 lines)
{
    if (!hv_fb_shadow)
        return;
    if (__atomic_load_n(&hv_fb_paused, __ATOMIC_ACQUIRE))
        return;

#ifndef RELEASE
    struct hv_fb_cost *cost = &hv_fb_cost[smp_id()];
    u64 t0 = hv_host_counter();
#endif
    u64 cur = __atomic_fetch_add(&hv_fb_cursor, lines, __ATOMIC_RELAXED);
    u64 pass = cur / hv_fb_height;
    u32 start = (u32)(cur % hv_fb_height);
    u32 end = start + lines;
    if (end > hv_fb_height)
        end = hv_fb_height;

    bool use_tier = hv_fb_source_cached && hv_fb_row_hash && hv_fb_row_hash_valid &&
                    hv_fb_row_hot && hv_fb_height <= hv_fb_hash_rows;
    bool full_sweep =
        !use_tier || hv_soc_caps_get()->slow_primary_tick || (pass % HV_FB_COLD_SWEEP_PERIOD) == 0;
    u32 logstrip_top = hv_fb_logstrip_top();
    bool logstrip_vis = hv_logstrip_visible();
    u32 scan_start = start;
    u32 scan_end = end;
    if (!full_sweep) {
        u32 hmin = end;
        u32 hmax = start;
        for (u32 y = start; y < end; y++) {
            if (__atomic_load_n(&hv_fb_row_hot[y], __ATOMIC_RELAXED)) {
                if (hmin == end)
                    hmin = y;
                hmax = y + 1;
            }
        }
        scan_start = hmin;
        scan_end = hmax;
    }

    /*
     * Read through the write-back alias, but never from a line cached before the guest's latest
     * writes: an earlier pass, or a speculative fill through any write-back alias, can hold one.
     * Clean+invalidate the band to the point of coherency first -- clean, not just invalidate,
     * because a guest that maps the buffer write-back may hold dirty lines of it -- and let the
     * maintenance complete before the first load. EL2 never writes the shadow, so this changes
     * nothing the guest can see. Boot 146 paid ~130 us per scanline reading the NC mapping.
     */
    u32 maint_end = (logstrip_vis && scan_end > logstrip_top) ? logstrip_top : scan_end;
    if (hv_fb_source_cached && scan_start < maint_end) {
        dc_civac_range((void *)(hv_fb_source + (size_t)scan_start * hv_fb_stride_px),
                       (size_t)(maint_end - scan_start) * hv_fb_stride_px * sizeof(u32));
        sysop("dsb sy");
    }
#ifndef RELEASE
    u64 t1 = hv_host_counter();
#endif

    for (u32 y = scan_start; y < scan_end; y++) {
        if (logstrip_vis && y >= logstrip_top) {
            if (use_tier) {
                __atomic_store_n(&hv_fb_row_hash_valid[y], 0, __ATOMIC_RELEASE);
                __atomic_store_n(&hv_fb_row_hot[y], HV_FB_HOT_FRAMES, __ATOMIC_RELAXED);
            }
            continue;
        }
        if (!full_sweep && !__atomic_load_n(&hv_fb_row_hot[y], __ATOMIC_RELAXED))
            continue;
        const u32 *src = hv_fb_source + (size_t)y * hv_fb_stride_px;
        if (use_tier) {
            u64 h = hv_fb_hash_row(src, hv_fb_stride_px);
            if (__atomic_load_n(&hv_fb_row_hash_valid[y], __ATOMIC_ACQUIRE) &&
                __atomic_load_n(&hv_fb_row_hash[y], __ATOMIC_RELAXED) == h) {
                if (!full_sweep) {
                    u8 hot = __atomic_load_n(&hv_fb_row_hot[y], __ATOMIC_RELAXED);
                    if (hot)
                        __atomic_compare_exchange_n(&hv_fb_row_hot[y], &hot, (u8)(hot - 1), true,
                                                    __ATOMIC_RELAXED, __ATOMIC_RELAXED);
                }
                continue;
            }
            __atomic_store_n(&hv_fb_row_hash[y], h, __ATOMIC_RELAXED);
            __atomic_store_n(&hv_fb_row_hash_valid[y], 1, __ATOMIC_RELEASE);
            u32 lo = y > HV_FB_HOT_MARGIN ? y - HV_FB_HOT_MARGIN : 0;
            u32 hi = y + HV_FB_HOT_MARGIN + 1;
            if (hi > hv_fb_height)
                hi = hv_fb_height;
            for (u32 hy = lo; hy < hi; hy++)
                __atomic_store_n(&hv_fb_row_hot[hy], HV_FB_HOT_FRAMES, __ATOMIC_RELAXED);
        }
        u32 *dst = hv_fb_scanout + (size_t)y * hv_fb_stride_px;
        u32 x = 0;

        for (; x + 3 < hv_fb_stride_px; x += 4) {
            u64 p0 = *(const u64 *)(src + x);
            u64 p1 = *(const u64 *)(src + x + 2);
            u64 o0 = ((p0 & 0x000000ff000000ffULL) << 2) |
                     (((p0 >> 8) & 0x000000ff000000ffULL) << 12) |
                     (((p0 >> 16) & 0x000000ff000000ffULL) << 22);
            u64 o1 = ((p1 & 0x000000ff000000ffULL) << 2) |
                     (((p1 >> 8) & 0x000000ff000000ffULL) << 12) |
                     (((p1 >> 16) & 0x000000ff000000ffULL) << 22);
            *(u64 *)(dst + x) = o0;
            *(u64 *)(dst + x + 2) = o1;
        }
        for (; x + 1 < hv_fb_stride_px; x += 2) {
            u64 pair = *(const u64 *)(src + x);
            u64 b = (pair & 0x000000ff000000ffULL) << 2;
            u64 g = ((pair >> 8) & 0x000000ff000000ffULL) << 12;
            u64 r = ((pair >> 16) & 0x000000ff000000ffULL) << 22;
            *(u64 *)(dst + x) = b | g | r;
        }
        if (x < hv_fb_stride_px) {
            u32 p = src[x];
            dst[x] = ((p & 0xff) << 2) | (((p >> 8) & 0xff) << 12) | (((p >> 16) & 0xff) << 22);
        }
    }
    if (hv_fb_banner_active && start < 128)
        hv_fb_stamp_banner_scanout();
    if (logstrip_vis && end > logstrip_top)
        hv_fb_stamp_logstrip_scanout();

#ifndef RELEASE
    u64 t2 = hv_host_counter();
    __atomic_store_n(&cost->maint, cost->maint + (t1 - t0), __ATOMIC_RELAXED);
    __atomic_store_n(&cost->copy, cost->copy + (t2 - t1), __ATOMIC_RELAXED);
    __atomic_store_n(&cost->lines, cost->lines + (end - start), __ATOMIC_RELAXED);
    __atomic_fetch_add(&hv_fb_lines, end - start, __ATOMIC_RELAXED);
#endif
}

/*
 * Pace the idle conversion at HV_FB_IDLE_FPS full passes a second. Pass N may start once
 * hv_fb_epoch + N periods has come; a schedule more than a period late is moved to now, so a busy
 * stretch is never made up by a burst of back-to-back passes. Cheap reads made a slice short
 * enough that, unpaced, idle cores would convert hundreds of frames a second for nothing.
 */
static bool hv_fb_idle_due(void)
{
    u64 period = mrs(CNTFRQ_EL0) / HV_FB_IDLE_FPS;
    u64 now = hv_host_counter();
    u64 pass = __atomic_load_n(&hv_fb_cursor, __ATOMIC_RELAXED) / hv_fb_height;
    u64 due = __atomic_load_n(&hv_fb_epoch, __ATOMIC_RELAXED) + pass * period;

    if (!period)
        return true;
    if ((s64)(now - due) < 0) {
#ifndef RELEASE
        struct hv_fb_cost *cost = &hv_fb_cost[smp_id()];
        __atomic_store_n(&cost->paced, cost->paced + 1, __ATOMIC_RELAXED);
#endif
        return false;
    }
    if (now - due > period)
        __atomic_store_n(&hv_fb_epoch, now - pass * period, __ATOMIC_RELAXED);
    return true;
}

/*
 * The idle slice of a held guest WFI, in short steps that stop at the first pending physical
 * interrupt.  One 160-line call measured ~21 ms on boot 144, during which the core did not look
 * at its interrupts; now it notices one within a step and the WFI that follows returns at once.
 * With nothing pending the whole slice is converted, as before.
 */
void hv_fb_convert_idle(void)
{
    if (!hv_fb_shadow || __atomic_load_n(&hv_fb_paused, __ATOMIC_ACQUIRE))
        return;

    for (u32 done = 0; done < HV_FB_SLICE_IDLE; done += HV_FB_SLICE_STEP) {
        if (mrs(ISR_EL1) || !hv_fb_idle_due())
            return;
        hv_fb_convert_slice(HV_FB_SLICE_STEP);
    }
}

/*
 * Refresh rate actually achieved, once a second.
 *
 * Worth carrying: what limits this is how often the engines run, not the memory
 * system, and that is not something you can read off the source.  The slice
 * sizes in hv.h are derived from this number.
 */
void hv_fb_report(void)
{
#ifndef RELEASE
    u64 now = get_ticks();
    if (now < hv_fb_report_next)
        return;
    hv_fb_report_next = now + mrs(CNTFRQ_EL0);

    if (hv_fb_shadow) {
        u32 lines = __atomic_exchange_n(&hv_fb_lines, 0, __ATOMIC_RELAXED);
        printf("HV: fb: %u lines/s = %u.%02u fps\n", lines, lines / hv_fb_height,
               (lines * 100 / hv_fb_height) % 100);

        /* Where a converted line's time went, summed over CPUs, since the previous report. */
        static u64 last_maint, last_copy, last_lines, last_paced;
        u64 maint = 0, copy = 0, done = 0, paced = 0;
        for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
            maint += __atomic_load_n(&hv_fb_cost[cpu].maint, __ATOMIC_RELAXED);
            copy += __atomic_load_n(&hv_fb_cost[cpu].copy, __ATOMIC_RELAXED);
            done += __atomic_load_n(&hv_fb_cost[cpu].lines, __ATOMIC_RELAXED);
            paced += __atomic_load_n(&hv_fb_cost[cpu].paced, __ATOMIC_RELAXED);
        }
        u64 dm = maint - last_maint, dc = copy - last_copy, dl = done - last_lines;
        u64 freq = mrs(CNTFRQ_EL0) ? mrs(CNTFRQ_EL0) : 1;
        printf(
            "HV: fb cost: read=%s lines=%lu maint_us=%lu copy_us=%lu ns_per_line=%lu paced=%lu\n",
            hv_fb_source_cached ? "wb" : "nc", dl, dm * 1000000 / freq, dc * 1000000 / freq,
            dl ? (dm + dc) / dl * 1000000000 / freq : 0, paced - last_paced);
        last_maint = maint;
        last_copy = copy;
        last_lines = done;
        last_paced = paced;
        /* Same 1 Hz budget; silent until Windows owns the AIC. */
        hv_native_aic_delivery_report();
    }
    /* One line per guest CPU that ran since the last report (guest_diag.h). */
    hv_guest_diag_report();
#else
    (void)hv_fb_cost;
#endif
}

bool hv_fb_shadow_active(void)
{
    return hv_fb_shadow != NULL && !__atomic_load_n(&hv_fb_paused, __ATOMIC_ACQUIRE);
}

/*
 * Pace tick-driven shadow conversion on non-slow_primary_tick SoCs so a busy
 * single-core guest (Mu UEFI, winload.efi, winresume.efi) is not starved while
 * keeping active boot animations smooth when cached WB reads work:
 * - Use 256-line slices with per-row CRC32 dirty hashing and tiered hot/cold
 *   scanning so unchanged bands cost zero cache-maintenance or scanout writes,
 *   clamping at the bottom edge so wrap-around never skips top scanlines.
 * - Stay on HV_FB_SLICE_TICK (64 lines) for the slow NC fallback.
 * - Cap tick refresh at HV_FB_TICK_FPS (32 Hz) and <= 1/8 (12.5%) CPU duty
 *   cycle based on the measured duration of the previous slice.
 */
#define HV_FB_SLICE_TICK_CACHED 256
#define HV_FB_TICK_FPS          32
#define HV_FB_TICK_DUTY_DIVISOR 8

void hv_fb_convert_tick(void)
{
    if (!hv_fb_shadow_active() || !hv_fb_height)
        return;
    if (hv_soc_caps_get()->slow_primary_tick) {
        u32 lines = hv_fb_source_cached ? hv_fb_height : 256;
        if (lines >= hv_fb_height) {
            u32 start = (u32)(__atomic_load_n(&hv_fb_cursor, __ATOMIC_RELAXED) % hv_fb_height);
            if (start != 0) {
                hv_fb_convert_slice(hv_fb_height - start);
                hv_fb_convert_slice(start);
            } else {
                hv_fb_convert_slice(hv_fb_height);
            }
        } else {
            hv_fb_convert_slice(lines);
        }
        return;
    }

    u64 now = hv_host_counter();
    u64 next_due = __atomic_load_n(&hv_fb_tick_next_due, __ATOMIC_ACQUIRE);
    if (next_due && (s64)(now - next_due) < 0)
        return;

    u32 slice = hv_fb_source_cached ? HV_FB_SLICE_TICK_CACHED : HV_FB_SLICE_TICK;
    u32 rem = hv_fb_height - (u32)(__atomic_load_n(&hv_fb_cursor, __ATOMIC_RELAXED) % hv_fb_height);
    u32 chunk = rem < slice ? rem : slice;
    hv_fb_convert_slice(chunk);

    u64 end = hv_host_counter();
    u64 elapsed = end > now ? end - now : 0;
    u64 duty_gap = elapsed * (HV_FB_TICK_DUTY_DIVISOR - 1);
    u64 freq = mrs(CNTFRQ_EL0);
    u64 slices_per_frame = (hv_fb_height + slice - 1) / slice;
    u64 fps_gap = (freq && slices_per_frame) ? freq / (HV_FB_TICK_FPS * slices_per_frame) : 0;
    u64 due_fps = now + fps_gap;
    u64 due_duty = end + duty_gap;
    __atomic_store_n(&hv_fb_tick_next_due, due_duty > due_fps ? due_duty : due_fps,
                     __ATOMIC_RELEASE);
}

extern u8 _binary_build_font_retina_bin_start[];

static void hv_fb_draw_text_row_scanout(u32 y0, const char *s)
{
    if (!hv_fb_scanout || !s)
        return;
    u32 x0 = 24;
    for (const char *p = s; *p && x0 + 16 < hv_fb_stride_px; p++, x0 += 16) {
        u8 c = (u8)*p;
        if (c < 0x20 || c > 0x7e)
            c = '?';
        const u8 *glyph = &_binary_build_font_retina_bin_start[(size_t)(c - 0x20) * 16 * 32];
        for (u32 gy = 0; gy < 32 && y0 + gy < hv_fb_height; gy++) {
            u32 *row = hv_fb_scanout + (size_t)(y0 + gy) * hv_fb_stride_px + x0;
            for (u32 gx = 0; gx < 16; gx++) {
                u8 v = glyph[gy * 16 + gx];
                /* X2R10G10B10: bright white text on dark navy bar */
                row[gx] = v > 96 ? 0x3fffffffU : 0x04040140U;
            }
        }
    }
}

static void hv_fb_stamp_banner_scanout(void)
{
    if (!hv_fb_scanout || !hv_fb_stride_px || hv_fb_height < 128)
        return;
    for (u32 y = 0; y < 124; y++) {
        u32 *row = hv_fb_scanout + (size_t)y * hv_fb_stride_px;
        for (u32 x = 0; x < hv_fb_stride_px; x++)
            row[x] = 0x04040140U;
    }
    hv_fb_draw_text_row_scanout(8, hv_fb_banner_lines[0]);
    hv_fb_draw_text_row_scanout(46, hv_fb_banner_lines[1]);
    hv_fb_draw_text_row_scanout(84, hv_fb_banner_lines[2]);
}

static u32 hv_fb_logstrip_top(void)
{
    u32 h = HV_FB_LOGSTRIP_ROWS * HV_FB_LOGSTRIP_PITCH + 12;
    return hv_fb_height > h + 128 ? hv_fb_height - h : ~0U;
}

/* hv_logstrip.h: the last hypervisor and guest-serial lines over the bottom of the panel. */
static void hv_fb_stamp_logstrip_scanout(void)
{
    static char rows[HV_FB_LOGSTRIP_ROWS][HV_LOGSTRIP_COLS + 1];
    static DECLARE_SPINLOCK(strip_lock);
    u32 top = hv_fb_logstrip_top();
    if (!hv_fb_scanout || !hv_fb_stride_px || top == ~0U || !hv_logstrip_visible())
        return;
    spin_lock(&strip_lock);
    u32 n = hv_logstrip_snapshot(rows, HV_FB_LOGSTRIP_ROWS);
    for (u32 y = top; y < hv_fb_height; y++) {
        u32 *row = hv_fb_scanout + (size_t)y * hv_fb_stride_px;
        for (u32 x = 0; x < hv_fb_stride_px; x++)
            row[x] = 0x04040140U;
    }
    for (u32 i = 0; i < n; i++)
        hv_fb_draw_text_row_scanout(top + 6 + i * HV_FB_LOGSTRIP_PITCH, rows[i]);
    hv_fb_invalidate_rows(top, hv_fb_height);
    spin_unlock(&strip_lock);
}

void hv_fb_logstrip_refresh(void)
{
    if (!hv_fb_scanout)
        return;
    hv_fb_stamp_logstrip_scanout();
    sysop("dsb sy");
}

void hv_fb_logstrip_fatal(u32 seconds)
{
    if (!hv_fb_scanout)
        return;
    if (hv_logstrip_exit_was_clean() && hv_standalone_mu_active() &&
        hv_soc_caps_get()->standalone_hide_logstrip)
        return;
    hv_logstrip_force();
    hv_fb_stamp_logstrip_scanout();
    sysop("dsb sy");
    /* A guest restart: the strip stays drawn for the steps that follow, without the hold. */
    if (hv_logstrip_exit_was_clean())
        return;
    /* Long enough to photograph; the strip is redrawn as later lines arrive. */
    for (u32 i = 0; i < seconds * 4; i++) {
        udelay(250000);
        hv_fb_stamp_logstrip_scanout();
        sysop("dsb sy");
    }
}

void hv_fb_draw_bugcheck_banner(const char *line1, const char *line2, const char *line3)
{
    snprintf(hv_fb_banner_lines[0], sizeof(hv_fb_banner_lines[0]), "%s", line1 ? line1 : "");
    snprintf(hv_fb_banner_lines[1], sizeof(hv_fb_banner_lines[1]), "%s", line2 ? line2 : "");
    snprintf(hv_fb_banner_lines[2], sizeof(hv_fb_banner_lines[2]), "%s", line3 ? line3 : "");
    __atomic_store_n(&hv_fb_banner_active, true, __ATOMIC_RELEASE);
    hv_fb_stamp_banner_scanout();
    sysop("dsb sy");
}

bool hv_fb_shadow_contains(u64 pa)
{
    if (!hv_fb_shadow)
        return false;
    u64 base = (u64)hv_fb_shadow;
    return pa >= base && pa - base < (u64)hv_fb_stride_px * 4 * hv_fb_height;
}
