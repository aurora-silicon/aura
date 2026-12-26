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
#endif
#include "iova.h"
#include "memory.h"
#include "pmgr.h"
#include "rtkit.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#define MTP_PATH          "/arm-io/mtp"
#define DART_PATH         "/arm-io/dart-mtp"
#define DOCK_PATH         "/arm-io/dockchannel-mtp"
#define MTP_STAGE_DVA     0x1800000ULL
#define MTP_STAGE_SIZE    0x100000ULL
#define MTP_RESERVE_SIZE  0x200000ULL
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
        case T8122:
        case T6030:
        case T6031:
        case T6034:
        case T8132:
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
    const char *names[] = {"SEPFW", "TrustCache", "preoslog"};
    for (unsigned i = 0; i < ARRAY_SIZE(names); i++) {
        u32 length;
        const void *p = adt_getprop(adt, mm, names[i], &length);
        if (!p)
            continue;
        u64 range[2];
        if (length != sizeof(range))
            return false;
        memcpy(range, p, sizeof(range));
        if (range[0] > UINT64_MAX - range[1] ||
            overlaps(stage_pa, MTP_RESERVE_SIZE, range[0], range[1]))
            return false;
    }
    return true;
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
            /* Small IOP metadata segments may reside in iBoot-owned DRAM. */
            if (physical + bytes > cur_boot_args.top_of_kernel_data ||
                overlaps(r.stage_pa, MTP_RESERVE_SIZE, physical, bytes))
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
    if (!mtp.asc || asc_cpu_running(mtp.asc) || exc_count != before ||
        read32(mtp.dart_base + DART_PROTECT) & 1 ||
        read32(mtp.dart_base + DART_TTBR + 4 * sid) & 1 ||
        read32(mtp.dart_base + DART_ENABLE) & (u32)BIT(sid) ||
        (read32(mtp.dart_base + DART_TCR + 4 * sid) & ~1U) ||
        (read32(mtp.dart_base + DART_TLBI) & BIT(31)) || exc_count != before) {
        printf("mtp-handoff: inherited ASC/DART is active, locked or unreadable\n");
        goto fail;
    }
    mtp.owned = true;
    printf("mtp-handoff: phase4 DAPF and DART setup\n");
    if (dapf_init(DART_PATH, 1) < 0 || !power(DART_PATH) || exc_count != before)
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
        }
    }
    __atomic_store_n(&mtp.busy, 0, __ATOMIC_RELEASE);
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
