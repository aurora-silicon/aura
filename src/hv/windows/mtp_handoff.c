/* SPDX-License-Identifier: MIT */
/* ADT-driven MTP RTKit handoff for Apple Silicon laptops (M2-M5 / A18 Pro).
 * Windows owns DockChannel; Aura retains only the RTKit mailbox and DART.
 * Desktops lack /arm-io/mtp and are cleanly rejected during resource admission.
 */
#include "mtp_handoff.h"
#include "adt.h"
#include "asc.h"
#include "dapf.h"
#include "dart.h"
#include "exception.h"
#include "heapblock.h"
#include "hv.h"
#ifdef AURA_WINDOWS
#include "hv_mtp_t8152.h"
#include "hv_s2r_mtp.h"
#include "hv_s2r_mtp_dart.h"
#include "hv_s2r_soc.h"
#endif
#include "iova.h"
#include "mcc.h"
#include "memory.h"
#include "pmgr.h"
#include "rtkit.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#define MTP_PATH          "/arm-io/mtp"
#define DART_PATH         "/arm-io/dart-mtp"
#define DOCK_PATH         "/arm-io/dockchannel-mtp"
#define MTP_STAGE_DVA       0x1800000ULL
#define MTP_STAGE_SIZE      0x100000ULL
#define MTP_RESERVE_SIZE    0x200000ULL
#define MTP_V8_RESERVE_SIZE 0x800000ULL
#define MTP_SRAM_ALIGN    0x100000ULL
#define MTP_SRAM_MAX_SIZE 0x1000000ULL
#define MTP_TIMEOUT       (3 * USEC_PER_SEC)
#define DART_PROTECT      0x200
#define DART_ENABLE       0xc00
#define DART_DISABLE      0xc20
#define DART_TCR          0x1000
#define DART_TTBR         0x1400
#define DART_TLBI         0x80

#ifndef T8112
#define T8112 0x8112
#endif
#ifndef T6020
#define T6020 0x6020
#endif
#ifndef T6021
#define T6021 0x6021
#endif
#ifndef T8122
#define T8122 0x8122
#endif
#ifndef T8132
#define T8132 0x8132
#endif
#ifndef T6030
#define T6030 0x6030
#endif
#ifndef T6031
#define T6031 0x6031
#endif
#ifndef T6034
#define T6034 0x6034
#endif
#ifndef T6040
#define T6040 0x6040
#endif
#ifndef T6041
#define T6041 0x6041
#endif
#ifndef T8140
#define T8140 0x8140
#endif
#ifndef T8142
#define T8142 0x8142
#endif
#ifndef T6050
#define T6050 0x6050
#endif
#ifndef T6051
#define T6051 0x6051
#endif
#ifndef T8152
#define T8152 0x8152
#endif

struct mtp_resources {
    char model[64];
    u32 dart_sid;
    u64 stage_pa;
    u64 sram_base;
    u64 sram_size;
    u64 dock_irq;
    u64 dock_cfg;
    u64 dock_data;
    u64 dart_base;
    u64 dart_size;
    u64 dapf_base;
    u64 dapf_size;
    u64 mtp_base;
    u64 mtp_size;
};

static struct {
    struct mtp_resources res;
    bool res_valid;
    asc_dev_t *asc;
    dart_dev_t *dart;
    iova_domain_t *iovad;
    rtkit_dev_t *rtkit;
    u64 dart_base;
    bool attempted, owned, ready, failed, stopped;
    u32 busy;
    u64 next_poll;
    /* AURASTBY op 8 (hv_s2r_mtp.h): the guest's wish, and the word the poller last left */
    u32 ap_want;
    u64 ap_word;
    struct hv_s2r_mtp ap;        /* the poller's only, under busy */
    struct hv_s2r_mtp_dart kept; /* a SoC sleep's, the boot core's only */
    int kept_exc;                /* exc_count when its reads began */
} mtp;

/* Match Mu's PcdAppleMtpStagingBase per Apple Silicon SoC family. */
static u64 mtp_stage_pa_for_soc(u32 soc_chip_id)
{
    switch (soc_chip_id) {
        case T8112:
            return 0x900000000ULL;
        case T8142:
        case T8152:
        case T6020:
        case T6021:
            return 0x10020000000ULL;
        case T8132:
            /* Mu reserves one fixed address for both boot paths. The previous
             * lower slot overlaps the J713 iBoot carveouts. */
            return MTP_T8132_STAGE_PA;
        case T8122:
        case T6030:
        case T6031:
        case T6034:
        case T6040:
        case T6041:
        case T8140:
        case T6050:
        case T6051:
        default:
            return 0x10100000000ULL;
    }
}

static bool prop32(int node, const char *name, u32 *value)
{
    u32 size;
    const void *p = adt_getprop(adt, node, name, &size);
    if (!p || size != sizeof(*value))
        return false;
    memcpy(value, p, sizeof(*value));
    return true;
}

static bool reg(const char *path, int index, u64 *base, u64 *size)
{
    int nodes[8];
    return adt_path_offset_trace(adt, path, nodes) >= 0 &&
           adt_get_reg(adt, nodes, "reg", index, base, size) == 0 && *size &&
           *base <= UINT64_MAX - *size;
}

static bool overlaps(u64 base, u64 size, u64 other, u64 length)
{
    return size && length && base < other + length && other < base + size;
}

static bool memory_valid(const struct mtp_resources *r)
{
    u64 stage_pa = r->stage_pa;
    u64 end = stage_pa + MTP_RESERVE_SIZE;
    if (cur_boot_args.mem_size < MTP_RESERVE_SIZE ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size ||
        stage_pa < cur_boot_args.phys_base ||
        end > cur_boot_args.phys_base + cur_boot_args.mem_size || heapblock_high_water() > stage_pa)
        return false;
    u64 adt_pa =
        (uintptr_t)cur_boot_args.devtree - cur_boot_args.virt_base + cur_boot_args.phys_base;
    if (adt_pa > UINT64_MAX - cur_boot_args.devtree_size ||
        overlaps(stage_pa, MTP_RESERVE_SIZE, adt_pa, cur_boot_args.devtree_size))
        return false;
    int mm = adt_path_offset(adt, "/chosen/memory-map");
    if (mm < 0)
        return false;
    u64 orig_mem_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    ADT_FOREACH_PROPERTY(adt, mm, prop)
    {
        u64 range[2];
        if (prop->size != sizeof(range))
            continue;
        memcpy(range, prop->value, sizeof(range));
        if (!range[1] || range[0] == UINT64_MAX)
            continue;
        if (range[0] > UINT64_MAX - range[1]) {
            printf("mtp-handoff: memory-map '%s' overflow [0x%lx, +0x%lx)\n", prop->name, range[0],
                   range[1]);
            return false;
        }
        if (range[0] <= cur_boot_args.phys_base && range[0] + range[1] >= orig_mem_top)
            continue;
        if (overlaps(stage_pa, MTP_RESERVE_SIZE, range[0], range[1])) {
            printf("mtp-handoff: stage_pa 0x%lx overlaps memory-map '%s' [0x%lx, +0x%lx)\n",
                   stage_pa, prop->name, range[0], range[1]);
            return false;
        }
    }
    for (size_t i = 0; i < mcc_carveout_count; i++) {
        u64 cb = mcc_carveouts[i].base;
        u64 cs = mcc_carveouts[i].size;
        if (cs && (cb > UINT64_MAX - cs || overlaps(stage_pa, MTP_RESERVE_SIZE, cb, cs))) {
            printf("mtp-handoff: stage_pa 0x%lx overlaps mcc carveout %zu [0x%lx, +0x%lx)\n",
                   stage_pa, i, cb, cs);
            return false;
        }
    }
    if (cur_boot_args.video.base && cur_boot_args.video.stride && cur_boot_args.video.height) {
        u64 fb_len = (u64)cur_boot_args.video.stride * cur_boot_args.video.height;
        if (cur_boot_args.video.base > UINT64_MAX - fb_len ||
            overlaps(stage_pa, MTP_RESERVE_SIZE, cur_boot_args.video.base, fb_len)) {
            printf("mtp-handoff: stage_pa 0x%lx overlaps framebuffer [0x%lx, +0x%lx)\n", stage_pa,
                   cur_boot_args.video.base, fb_len);
            return false;
        }
    }
    if (!hv_windows_check_range_ctxr(stage_pa, MTP_RESERVE_SIZE)) {
        printf("mtp-handoff: stage_pa 0x%lx overlaps CTXR/CTRR\n", stage_pa);
        return false;
    }
    return true;
}

static bool range_in_carveout_map(u64 base, u64 size)
{
    int cnode = adt_path_offset(adt, "/chosen/carveout-memory-map");
    if (cnode < 0 || !size || base > UINT64_MAX - size ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size)
        return false;
    u64 end = base + size;
    u64 orig_mem_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    ADT_FOREACH_PROPERTY(adt, cnode, prop)
    {
        u64 r[2];
        if (prop->size != sizeof(r))
            continue;
        memcpy(r, prop->value, sizeof(r));
        if (!r[1] || r[0] == UINT64_MAX)
            continue;
        if (r[0] > UINT64_MAX - r[1])
            return false;
        if (r[0] <= cur_boot_args.phys_base && r[0] + r[1] >= orig_mem_top)
            continue;
        if (base >= r[0] && end <= r[0] + r[1])
            return true;
    }
    return false;
}

static bool range_overlaps_carveout_map(u64 base, u64 size)
{
    int cnode = adt_path_offset(adt, "/chosen/carveout-memory-map");
    /* Fail closed if the carveout map is absent or bounds overflow. */
    if (cnode < 0 || !size || base > UINT64_MAX - size ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size)
        return true;
    u64 orig_mem_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    ADT_FOREACH_PROPERTY(adt, cnode, prop)
    {
        u64 r[2];
        if (prop->size != sizeof(r))
            continue;
        memcpy(r, prop->value, sizeof(r));
        if (!r[1] || r[0] == UINT64_MAX)
            continue;
        if (r[0] > UINT64_MAX - r[1]) {
            printf("mtp-handoff: carveout-map '%s' overflow [0x%lx, +0x%lx)\n", prop->name, r[0],
                   r[1]);
            return true;
        }
        if (r[0] <= cur_boot_args.phys_base && r[0] + r[1] >= orig_mem_top)
            continue;
        if (overlaps(base, size, r[0], r[1])) {
            printf("mtp-handoff: stage_pa 0x%lx overlaps carveout '%s' [0x%lx, +0x%lx)\n", base,
                   prop->name, r[0], r[1]);
            return true;
        }
    }
    return false;
}

static bool resources_valid(void)
{
    struct mtp_resources r = {0};

    u32 length, value, phandle;
    const char *model = adt_getprop(adt, 0, "model", &length);
    if (!model || length < 2 || !model[0] || model[length - 1] != '\0')
        return false;
    size_t copy_len = length < sizeof(r.model) ? length : sizeof(r.model) - 1;
    memcpy(r.model, model, copy_len);
    r.model[sizeof(r.model) - 1] = '\0';

    int chosen = adt_path_offset(adt, "/chosen");
    int node = adt_path_offset(adt, MTP_PATH);
    int dart = adt_path_offset(adt, DART_PATH);
    int mapper = adt_path_offset(adt, DART_PATH "/mapper-mtp");
    int dock = adt_path_offset(adt, DOCK_PATH);
    int transport = adt_path_offset(adt, DOCK_PATH "/mtp-transport");
    if (chosen < 0 || node < 0 || dart < 0 || mapper < 0 || dock < 0 || transport < 0 ||
        !prop32(chosen, "chip-id", &value) || value != chip_id ||
        !prop32(chosen, "board-id", &value) || value != board_id ||
        !(adt_is_compatible(adt, node, "iop,ascwrap-v4") ||
          adt_is_compatible(adt, node, "iop,ascwrap-v6")) ||
        !adt_is_compatible(adt, dart, "dart,t8110") ||
        !adt_is_compatible(adt, mapper, "iommu-mapper") ||
        !adt_is_compatible(adt, dock, "dockchannel,t8002") || !prop32(mapper, "reg", &r.dart_sid) ||
        r.dart_sid >= 32 || !prop32(mapper, "AAPL,phandle", &phandle) ||
        !prop32(node, "iommu-parent", &value) || value != phandle ||
        !prop32(transport, "iommu-parent", &value) || value != phandle)
        return false;

    u64 size;
    if (!reg(DOCK_PATH, 1, &r.dock_irq, &size) || size < 0x1000 ||
        !reg(DOCK_PATH, 2, &r.dock_cfg, &size) || size < 0x1000 ||
        !reg(DOCK_PATH, 3, &r.dock_data, &size) || size != 0x1000 ||
        !reg(DART_PATH, 0, &r.dart_base, &r.dart_size) || r.dart_size < 0x4000 ||
        !reg(DART_PATH, 1, &r.dapf_base, &r.dapf_size) || r.dapf_size < 0x4000 ||
        !reg(MTP_PATH, 0, &r.mtp_base, &r.mtp_size) || r.mtp_size < 0x4000)
        return false;

    r.stage_pa = mtp_stage_pa_for_soc(chip_id);
    if (chip_id == T8132 && range_overlaps_carveout_map(r.stage_pa, MTP_RESERVE_SIZE))
        return false;

    /* Derive the enclosing 1 MiB-aligned SRAM window from live firmware segment-ranges
     * and reject malformed, overlapping, or out-of-bounds carveouts. */
    const u8 *segments = adt_getprop(adt, node, "segment-ranges", &length);
    if (!segments) {
        int child = adt_first_child_offset(adt, node);
        if (child >= 0)
            segments = adt_getprop(adt, child, "segment-ranges", &length);
    }
    if (!segments || !length || length % 32 || length > 16 * 32)
        return false;

    u64 last_iova = 0;
    u64 sram_min = UINT64_MAX;
    u64 sram_max = 0;
    bool found_sram = false;
    for (u32 offset = 0; offset < length; offset += 32) {
        u64 physical, iova, remap;
        u32 bytes;
        memcpy(&physical, segments + offset, 8);
        memcpy(&iova, segments + offset + 8, 8);
        memcpy(&remap, segments + offset + 16, 8);
        memcpy(&bytes, segments + offset + 24, 4);
        if (!bytes || remap != physical || iova < last_iova || iova > UINT64_MAX - bytes ||
            physical > UINT64_MAX - bytes)
            return false;
        if (physical < cur_boot_args.phys_base) {
            if (!physical || physical + bytes > cur_boot_args.phys_base)
                return false;
            if (physical < sram_min)
                sram_min = physical;
            if (physical + bytes > sram_max)
                sram_max = physical + bytes;
            found_sram = true;
        } else {
            /* Small IOP metadata segments may reside in iBoot-owned DRAM. On T8132,
             * iBoot places region-id-45 above top_of_kernel_data; only allow segments
             * above top_of_kernel_data when strictly enclosed in /chosen/carveout-memory-map. */
            bool within_iboot = physical + bytes <= cur_boot_args.top_of_kernel_data ||
                                (chip_id == T8132 && range_in_carveout_map(physical, bytes));
            if (!within_iboot || overlaps(r.stage_pa, MTP_RESERVE_SIZE, physical, bytes))
                return false;
        }
        last_iova = iova + bytes;
    }
    if (!found_sram || sram_max > UINT64_MAX - (MTP_SRAM_ALIGN - 1ULL))
        return false;

    r.sram_base = sram_min & ~(MTP_SRAM_ALIGN - 1ULL);
    u64 sram_end = (sram_max + MTP_SRAM_ALIGN - 1ULL) & ~(MTP_SRAM_ALIGN - 1ULL);
    r.sram_size = sram_end - r.sram_base;
    if (r.sram_size < MTP_SRAM_ALIGN || r.sram_size > MTP_SRAM_MAX_SIZE ||
        sram_end > cur_boot_args.phys_base || !memory_valid(&r))
        return false;

    mtp.res = r;
    mtp.dart_base = r.dart_base;
    mtp.res_valid = true;
    return true;
}

static bool power(const char *path)
{
    int node = adt_path_offset(adt, path);
    u32 length;
    const void *gates = adt_getprop(adt, node, "clock-gates", &length);
    return !gates || !length ||
           (!(length % 4) && pmgr_adt_power_enable(path) >= 0 && pmgr_adt_is_powered(path) == 1);
}

#ifdef AURA_WINDOWS
static bool mtp_ascwrap_v8_cached;

void hv_windows_mtp_init(void)
{
    int node = adt_path_offset(adt, MTP_PATH);
    bool is_v8 = node >= 0 && adt_is_compatible(adt, node, "iop,ascwrap-v8");
    __atomic_store_n(&mtp_ascwrap_v8_cached, is_v8, __ATOMIC_RELEASE);
}

static inline bool mtp_is_ascwrap_v8(void)
{
    return __atomic_load_n(&mtp_ascwrap_v8_cached, __ATOMIC_ACQUIRE);
}
#else
void hv_windows_mtp_init(void)
{
}
#endif

bool hv_windows_mtp_map_guest(void)
{
    if (!hv_windows_mtp_enabled())
        return true;
#ifdef AURA_WINDOWS
    if (mtp_is_ascwrap_v8())
        return hv_mtp_t8152_unified_map_guest();
#endif
    if (!mtp.res_valid || !__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE) ||
        hv_map_hw(MTP_STAGE_DVA, mtp.res.stage_pa, MTP_STAGE_SIZE) < 0)
        return false;
    printf("mtp-handoff: stage2 IPA %#lx -> %#lx/+%#lx\n", (unsigned long)MTP_STAGE_DVA,
           (unsigned long)mtp.res.stage_pa, (unsigned long)MTP_STAGE_SIZE);
    return true;
}

bool hv_windows_mtp_stop(void)
{
#ifdef AURA_WINDOWS
    if (mtp_is_ascwrap_v8())
        return hv_mtp_t8152_unified_stop();
#endif
    if (!mtp.owned)
        return true;
    if (mtp.stopped)
        return !__atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE);
    __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
    /* All guest CPUs must be drained before this call. Never free backing
     * allocations in this single-session resident, even on a clean stop. */
    if (__atomic_load_n(&mtp.busy, __ATOMIC_ACQUIRE))
        return false;
    u32 sid = mtp.res.dart_sid;
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    asc_cpu_stop(mtp.asc);
    for (int i = 0; i < 100 && asc_cpu_running(mtp.asc); i++)
        udelay(10);
    write32(mtp.dart_base + DART_TCR + 4 * sid, 0);
    write32(mtp.dart_base + DART_DISABLE, (u32)BIT(sid));
    write32(mtp.dart_base + DART_TLBI, (1U << 8) | sid);
    bool failed = poll32(mtp.dart_base + DART_TLBI, BIT(31), 0, 100) || asc_cpu_running(mtp.asc) ||
                  read32(mtp.dart_base + DART_TCR + 4 * sid) != 0;
    sysop("dsb sy");
    exc_guard = saved;
    if (failed || exc_count != before)
        __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
    mtp.stopped = !failed && exc_count == before;
    return !__atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE);
}

/*
 * Staging pages for an MTP handoff on this Mac, or false where it has no MTP node.
 * Sets *below_guest = true for +512 MiB low-DRAM staging chips (T8142/T8152/T6020/T6021) where
 * Aura's heap stays below staging and guest RAM starts above it; false for +4 GiB chips
 * (T6030/T6050/T6051/T8112/T8122/T8132/etc.) where staging sits inside guest RAM and Mu reserves
 * it in PEI.
 */
bool hv_windows_mtp_reservation(u64 *base, u64 *size, bool *below_guest)
{
    int node = adt_path_offset(adt, MTP_PATH);
    if (node < 0)
        return false;
    u64 stage = mtp_stage_pa_for_soc(chip_id);
    u64 reserve =
        adt_is_compatible(adt, node, "iop,ascwrap-v8") ? MTP_V8_RESERVE_SIZE : MTP_RESERVE_SIZE;
    if (base)
        *base = stage;
    if (size)
        *size = reserve;
    if (below_guest)
        *below_guest = (stage == 0x10020000000ULL);
    return true;
}

/*
 * A restart from macOS leaves dart-mtp's MTP stream configured (TCR translate/remap, TTBR into
 * macOS memory, or stream enabled) with the MTP ASC stopped. hv_windows_mtp_prepare() rejects
 * inherited state so a tethered session never clobbers a live ASC. On standalone winmu= boots,
 * tear down that stale macOS stream only while the ASC is stopped, the DART is unlocked, and
 * TLBI is idle; anything else is left untouched for hv_windows_mtp_prepare() to reject.
 */
void hv_windows_mtp_clear_stale_dart(void)
{
    int mtp_node = adt_path_offset(adt, MTP_PATH);
    int dart_node = adt_path_offset(adt, DART_PATH);
    int mapper = adt_path_offset(adt, DART_PATH "/mapper-mtp");
    if (mtp_node < 0 || dart_node < 0 || mapper < 0)
        return;
    if (!(adt_is_compatible(adt, mtp_node, "iop,ascwrap-v4") ||
          adt_is_compatible(adt, mtp_node, "iop,ascwrap-v6")) ||
        !adt_is_compatible(adt, dart_node, "dart,t8110"))
        return;

    u32 sid = 0;
    u64 asc_base = 0, asc_size = 0, dart_base = 0, dart_size = 0;
    if (!prop32(mapper, "reg", &sid) || sid >= 32 || !reg(MTP_PATH, 0, &asc_base, &asc_size) ||
        asc_size < 0x4000 || !reg(DART_PATH, 0, &dart_base, &dart_size) || dart_size < 0x4000)
        return;
    if (!power(MTP_PATH) || !power(DART_PATH))
        return;

    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    u32 ctrl = read32(asc_base + 0x44);
    u32 prot = read32(dart_base + DART_PROTECT);
    u32 en = read32(dart_base + DART_ENABLE);
    u32 tcr = read32(dart_base + DART_TCR + 4 * sid);
    u32 ttbr = read32(dart_base + DART_TTBR + 4 * sid);
    u32 tlbi = read32(dart_base + DART_TLBI);
    sysop("dsb sy");
    sysop("isb");
    bool stale = exc_count == before && !(ctrl & BIT(4)) && !(prot & 1) && !(tlbi & BIT(31)) &&
                 ((tcr & ~1U) || (ttbr & 1) || (en & (u32)BIT(sid)));
    if (stale) {
        write32(dart_base + DART_TCR + 4 * sid, 0);
        write32(dart_base + DART_TTBR + 4 * sid, 0);
        write32(dart_base + DART_DISABLE, (u32)BIT(sid));
        write32(dart_base + DART_TLBI, (1U << 8) | sid);
        poll32(dart_base + DART_TLBI, BIT(31), 0, 100);
        sysop("dsb sy");
    }
    u32 after_tcr = stale ? read32(dart_base + DART_TCR + 4 * sid) : tcr;
    u32 after_ttbr = stale ? read32(dart_base + DART_TTBR + 4 * sid) : ttbr;
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    if (stale)
        printf("mtp-handoff: cleared stale DART SID %u (TCR 0x%x TTBR 0x%x EN 0x%x -> "
               "TCR 0x%x TTBR 0x%x)%s\n",
               sid, tcr, ttbr, en, after_tcr, after_ttbr,
               exc_count != before ? " with exceptions" : "");
}

/*
 * Disable MTP handoff only if no Aura-owned MTP DMA can still be running.
 * Returns true ONLY iff !mtp.owned || mtp.stopped so DMA quarantine can never be bypassed.
 */
bool hv_windows_mtp_disable(void)
{
    hv_windows_mtp_init();
#ifdef AURA_WINDOWS
    if (mtp_is_ascwrap_v8())
        return hv_mtp_t8152_unified_stop();
#endif
    if (mtp.owned && !mtp.stopped)
        hv_windows_mtp_stop();
    if (mtp.owned && !mtp.stopped) {
        __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
        __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
    __atomic_store_n(&mtp.failed, false, __ATOMIC_RELEASE);
    return true;
}

bool hv_windows_mtp_prepare(void)
{
    hv_windows_mtp_init();
    if (!hv_windows_mtp_enabled())
        return true;
#ifdef AURA_WINDOWS
    if (mtp_is_ascwrap_v8())
        return hv_mtp_t8152_unified_prepare(mtp_stage_pa_for_soc(chip_id));
#endif
    if (mtp.attempted)
        return false;
    mtp.attempted = true;
    printf("mtp-handoff: phase1 resource and memory admission\n");
    if (!resources_valid()) {
        printf("mtp-handoff: resource or reserved-memory admission failed\n");
        return false;
    }
    const struct mtp_resources *r = &mtp.res;
    u32 sid = r->dart_sid;
    u64 stage_pa = r->stage_pa;
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    printf("mtp-handoff: phase2 power admission\n");
    if (!power(MTP_PATH) || !power(DART_PATH) || !power(DOCK_PATH) || exc_count != before)
        goto fail;
    printf("mtp-handoff: phase3 inherited ASC/DART state\n");
    mtp.asc = asc_init(MTP_PATH);
    u32 d_prot = read32(mtp.dart_base + DART_PROTECT);
    u32 d_ttbr = read32(mtp.dart_base + DART_TTBR + 4 * sid);
    u32 d_en = read32(mtp.dart_base + DART_ENABLE);
    u32 d_tcr = read32(mtp.dart_base + DART_TCR + 4 * sid);
    u32 d_tlbi = read32(mtp.dart_base + DART_TLBI);
    /* On DART_T8110, BIT(1)=BYPASS_DART and BIT(2)=BYPASS_DAPF may be left set on halted DART. */
    u32 allowed_tcr = (chip_id == T8132) ? (1U | (u32)BIT(1) | (u32)BIT(2)) : 1U;
    if (!mtp.asc || asc_cpu_running(mtp.asc) || exc_count != before ||
        (d_prot & 1) || (d_ttbr & 1) || (d_en & (u32)BIT(sid)) || (d_tcr & ~allowed_tcr) ||
        (d_tlbi & BIT(31)) || exc_count != before) {
        printf("mtp-handoff: phase3 fail asc=%d run=%d prot=0x%x ttbr=0x%x en=0x%x tcr=0x%x tlbi=0x%x\n",
               mtp.asc != NULL, mtp.asc ? asc_cpu_running(mtp.asc) : -1,
               d_prot, d_ttbr, d_en, d_tcr, d_tlbi);
        goto fail;
    }
    mtp.owned = true;
    printf("mtp-handoff: phase4 DAPF and DART setup\n");
    int dapf_rc = (chip_id == T8132) ? dapf_init_t8132_halted(DART_PATH, 1) : dapf_init(DART_PATH, 1);
    if (dapf_rc < 0 || !power(DART_PATH) || exc_count != before)
        goto fail;
    mtp.dart = dart_init_adt(DART_PATH, 0, sid, false);
    if (!mtp.dart || dart_is_locked(mtp.dart) || exc_count != before ||
        read32(mtp.dart_base + DART_TCR + 4 * sid) != 1 ||
        !(read32(mtp.dart_base + DART_TTBR + 4 * sid) & 1) ||
        (read32(mtp.dart_base + DART_TLBI) & BIT(31)))
        goto fail;
    mtp.iovad = iovad_init(SZ_32M, SZ_32M + 0x10000000ULL);
    if (!mtp.iovad)
        goto fail;
    printf("mtp-handoff: phase5 reserved staging and DMA mapping\n");
    memset((void *)stage_pa, 0, MTP_RESERVE_SIZE);
    dc_cvac_range((void *)stage_pa, MTP_RESERVE_SIZE);
    if (dart_map(mtp.dart, MTP_STAGE_DVA, (void *)stage_pa, MTP_STAGE_SIZE) < 0 ||
        exc_count != before || (read32(mtp.dart_base + DART_TLBI) & BIT(31)))
        goto fail;
    for (u64 offset = 0; offset < MTP_STAGE_SIZE; offset += SZ_16K)
        if ((u64)dart_translate_silent(mtp.dart, MTP_STAGE_DVA + offset) != stage_pa + offset)
            goto fail;
    printf("mtp-handoff: phase6 fixed-pool RTKit boot\n");
    mtp.rtkit = rtkit_init("mtp-handoff", mtp.asc, mtp.dart, mtp.iovad, NULL, false);
    if (!mtp.rtkit || !rtkit_set_phys_window(mtp.rtkit, r->sram_base, r->sram_size) ||
        !rtkit_set_buffer_pool(mtp.rtkit, stage_pa + MTP_STAGE_SIZE, MTP_STAGE_SIZE) ||
        !rtkit_set_early_ap_power(mtp.rtkit, true) || !rtkit_boot_timed(mtp.rtkit, MTP_TIMEOUT) ||
        exc_count != before)
        goto fail;
    u64 deadline = timeout_calculate(MTP_TIMEOUT);
    u32 count = 0;
    printf("mtp-handoff: phase7 non-consuming DockChannel readiness\n");
    do {
        int serviced = rtkit_service_quiet(mtp.rtkit, 4);
        if (exc_count != before) {
            printf("mtp-handoff: phase7 RTKit MMIO fault\n");
            goto fail;
        }
        if (serviced < 0) {
            struct rtkit_rejection rejection;
            if (rtkit_get_first_rejection(mtp.rtkit, &rejection))
                printf("mtp-handoff: phase7 RTKit rejected reason=%u msg0=%#lx msg1=%#lx\n",
                       (unsigned)rejection.reason, (unsigned long)rejection.msg0,
                       (unsigned long)rejection.msg1);
            else
                printf("mtp-handoff: phase7 RTKit service state failure\n");
            goto fail;
        }
        count = read32(r->dock_data + 0x2c); /* RX_COUNT only; never consume INIT. */
        if (exc_count != before) {
            printf("mtp-handoff: phase7 DockChannel MMIO fault\n");
            goto fail;
        }
        if (count)
            break;
    } while (!timeout_expired(deadline));
    if (!count) {
        printf("mtp-handoff: phase7 readiness timeout\n");
        goto fail;
    }
    __atomic_store_n(&mtp.ready, true, __ATOMIC_RELEASE);
    if (!hv_windows_mtp_map_guest() || exc_count != before)
        goto fail;
    exc_guard = saved;
    struct rtkit_notification_counts notifications = {0};
    rtkit_get_notification_counts(mtp.rtkit, &notifications);
    printf("mtp-handoff: phase7 notifications app=%lu debug=%lu oslog=%lu\n",
           (unsigned long)notifications.app, (unsigned long)notifications.debug,
           (unsigned long)notifications.oslog_notifications);
    printf("mtp-handoff: %s ready, preserved DockChannel RX=%u, DART SID%u, pool %#lx/+%#lx\n",
           r->model, count, sid, (unsigned long)(stage_pa + MTP_STAGE_SIZE),
           (unsigned long)MTP_STAGE_SIZE);
    return true;
fail:
    exc_guard = saved;
    hv_windows_mtp_stop();
    __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
    printf("mtp-handoff: failed; allocations retained, fresh Aura required\n");
    return false;
}

static bool mtp_ap_send(void *ctx, bool on)
{
    (void)ctx;
    return rtkit_send_ap_power_quiet(mtp.rtkit, on);
}

static void mtp_ap_answers(void *ctx, u32 *count, u32 *state)
{
    (void)ctx;
    rtkit_get_ap_power(mtp.rtkit, count, state);
}

static u64 mtp_ap_now(void *ctx)
{
    u64 c = hv_host_counter(), f = mrs(CNTFRQ_EL0);

    (void)ctx;
    return (c / f) * 1000000 + (c % f) * 1000000 / f;
}

static const struct hv_s2r_mtp_io mtp_ap_io = {
    .send = mtp_ap_send,
    .answers = mtp_ap_answers,
    .now_us = mtp_ap_now,
};

/* hv_s2r_mtp.h, 4: after the service, under busy, so the notice has the mailbox to itself. */
static void mtp_ap_tick(void)
{
    u64 before = __atomic_load_n(&mtp.ap_word, __ATOMIC_RELAXED), w;
    const u64 shown = HV_S2R_MTP_WORD_IDLE | HV_S2R_MTP_WORD_WAITING | HV_S2R_MTP_WORD_PENDING;

    hv_s2r_mtp_tick(&mtp.ap, &mtp_ap_io, __atomic_load_n(&mtp.ap_want, __ATOMIC_ACQUIRE));
    w = hv_s2r_mtp_word(&mtp.ap);
    __atomic_store_n(&mtp.ap_word, w, __ATOMIC_RELEASE);
    if ((w ^ before) & shown) {
        struct rtkit_notification_counts n = {0};

        rtkit_get_notification_counts(mtp.rtkit, &n);
        printf("mtp-handoff: AP power word %#lx (%s%s%s), %lu log counts echoed\n",
               (unsigned long)w, w & HV_S2R_MTP_WORD_IDLE ? "idle" : "on",
               w & HV_S2R_MTP_WORD_WAITING ? ", waiting" : "",
               w & HV_S2R_MTP_WORD_PENDING ? ", pending: no sleep" : "", n.oslog_notifications);
    }
}

/*
 * AURASTBY op 8 (HV_STANDBY_CTL_SOC_MTP_AP_POWER, hv.h): records the guest's wish and returns
 * the word the poller last left; never touches the mailbox (hv_s2r_mtp.h, 4).  0: refused.
 */
u64 hv_windows_mtp_ap_power(u64 want)
{
    bool epoch = hv_standby_ctl(HV_STANDBY_CTL_QUERY) & 1;
    u64 w;

    if (!mtp.owned || !mtp.rtkit || !__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE))
        return 0;
    if (want > HV_S2R_MTP_WANT_ON || !hv_s2r_mtp_want_ok((u32)want, epoch, hv_s2r_soc_can_commit()))
        return 0;
    if (want != HV_S2R_MTP_WANT_STATUS)
        __atomic_store_n(&mtp.ap_want, (u32)want, __ATOMIC_RELEASE);
    w = __atomic_load_n(&mtp.ap_word, __ATOMIC_ACQUIRE);
    return w ? w : HV_S2R_MTP_WORD_ACCEPTED; /* before the poller's first look */
}

void hv_windows_mtp_poll(void)
{
#ifdef AURA_WINDOWS
    if (mtp_is_ascwrap_v8()) {
        hv_mtp_t8152_unified_poll();
        return;
    }
#endif
    if (!__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE) || !mtp.rtkit)
        return;
    u64 now = hv_host_counter();
    if (now < __atomic_load_n(&mtp.next_poll, __ATOMIC_RELAXED))
        return;
    if (__atomic_exchange_n(&mtp.busy, 1, __ATOMIC_ACQUIRE))
        return;
    if (now >= __atomic_load_n(&mtp.next_poll, __ATOMIC_RELAXED)) {
        __atomic_store_n(&mtp.next_poll, now + mrs(CNTFRQ_EL0) / 100, __ATOMIC_RELAXED);
        if (rtkit_service_quiet(mtp.rtkit, 4) < 0) {
            __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
            __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
        } else {
            mtp_ap_tick();
        }
    }
    __atomic_store_n(&mtp.busy, 0, __ATOMIC_RELEASE);
}

/* hv_s2r_mtp_dart.h: dart-mtp's window, the MTP's CPU and mailbox, across a sleep of the SoC */
static u32 mtp_kept_r32(void *ctx, u32 offset)
{
    (void)ctx;
    return read32(mtp.dart_base + offset);
}

static void mtp_kept_w32(void *ctx, u32 offset, u32 val)
{
    (void)ctx;
    write32(mtp.dart_base + offset, val);
}

static bool mtp_kept_running(void *ctx)
{
    (void)ctx;
    return asc_cpu_running(mtp.asc);
}

static bool mtp_kept_message(void *ctx)
{
    (void)ctx;
    return asc_can_recv(mtp.asc);
}

static bool mtp_kept_faulted(void *ctx)
{
    (void)ctx;
    sysop("dsb sy"); /* a write's fault too */
    return exc_count != mtp.kept_exc;
}

static void mtp_kept_delay(void *ctx, u32 us)
{
    (void)ctx;
    udelay(us);
}

static const struct hv_s2r_mtp_dart_io mtp_kept_io = {
    .r32 = mtp_kept_r32,
    .w32 = mtp_kept_w32,
    .cpu_running = mtp_kept_running,
    .message = mtp_kept_message,
    .faulted = mtp_kept_faulted,
    .delay_us = mtp_kept_delay,
};

/* hv_s2r_mtp_dart.h, 1: the guest's wish read now, the word from the last tick */
static bool mtp_rests(void)
{
    u64 word = __atomic_load_n(&mtp.ap_word, __ATOMIC_ACQUIRE);

    return hv_s2r_mtp_rests(word, __atomic_load_n(&mtp.ap_want, __ATOMIC_ACQUIRE));
}

bool hv_windows_mtp_holds_soc(void)
{
    return hv_windows_mtp_active() && !mtp_rests();
}

bool hv_windows_mtp_soc_save(void)
{
    if (!hv_windows_mtp_active() || !mtp.rtkit) {
        mtp.kept.taken = false; /* 10 */
        return true;
    }

    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    mtp.kept_exc = exc_count;
    enum hv_s2r_mtp_save r =
        hv_s2r_mtp_dart_save(&mtp.kept, &mtp_kept_io, mtp.res.dart_sid, mtp_rests(),
                             __atomic_load_n(&mtp.busy, __ATOMIC_ACQUIRE));
    exc_guard = saved;
    if (r > HV_S2R_MTP_SAVE_BUSY)
        printf("mtp-handoff: no SoC sleep: the MTP is not as aura set it up (%u: enable %#x "
               "TCR %#x TTBR %#x)\n",
               r, mtp.kept.enable, mtp.kept.tcr, mtp.kept.ttbr);
    if (r == HV_S2R_MTP_SAVE_OK) {
        if (mtp.asc)
            asc_clean(mtp.asc);
        if (mtp.rtkit)
            rtkit_clean(mtp.rtkit);
    }
    return r == HV_S2R_MTP_SAVE_OK;
}

bool hv_windows_mtp_soc_woke(void)
{
    if (!mtp.kept.taken)
        return true;
    __atomic_store_n(&mtp.next_poll, 0, __ATOMIC_RELAXED); /* 11 */

    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    mtp.kept_exc = exc_count;
    enum hv_s2r_mtp_woke r = hv_s2r_mtp_dart_woke(&mtp.kept, &mtp_kept_io);
    exc_guard = saved;
    if (r == HV_S2R_MTP_WOKE_KEPT)
        return true;
    /* 6: given up, not failed: hv_windows_mtp_report() would abort the guest for that */
    __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
    printf("mtp-handoff: the MTP did not come through the SoC sleep (%u); no keyboard and "
           "trackpad until a reboot\n",
           r);
    return false;
}

bool hv_windows_mtp_active(void)
{
    return __atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE);
}

void hv_windows_mtp_report(void)
{
#ifdef AURA_WINDOWS
    if (mtp_is_ascwrap_v8()) {
        if (hv_mtp_t8152_unified_failed() && hv_windows_mtp_enabled()) {
            printf("mtp-handoff: ascwrap-v8 unified MTP failed; aborting guest\n");
            hv_windows_abort_guest();
        }
        return;
    }
#endif
    if (__atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE) && hv_windows_mtp_enabled()) {
        printf("mtp-handoff: RTKit service failed; aborting guest\n");
        hv_windows_abort_guest();
    }
}
