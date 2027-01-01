/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * Unified ADT-driven SCM-over-RTKit hardware glue for ASCWrap-v8 MTP
 * controllers. Discovers ASC, DART, stream ID, DVA base, and parent-first PMGR
 * domains purely from live ADT with zero hardcoded board or SoC addresses.
 */

#include "hv_mtp_t8152.h"
#include "adt.h"
#include "asc.h"
#include "exception.h"
#include "heapblock.h"
#include "hv.h"
#include "memory.h"
#include "mtp_bringup.h"
#include "pmgr.h"
#include "rtkit.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#define MTP_ATTR_NORMAL_NC     0x44
#define MTP_ATTR_NORMAL_NC_XS0 0x40
#define MTP_ASC_CPU_CTRL_OFF   0x44ULL
#define MTP_DART_TCR_OFF       0x1000ULL
#define MTP_DART_TTBR_OFF      0x1400ULL

static struct mtp_bringup mb;
static struct mtp_hw_cfg hw_cfg;
static asc_dev_t *asc;
static rtkit_dev_t *rtk;
static u64 area_pa;
static u64 freq_mhz;
static bool session_used;
static bool unified_ready;
static bool unified_failed;
static bool unified_stopped;

static u64 now_us(void *ctx)
{
    UNUSED(ctx);
    return mrs(CNTPCT_EL0) / freq_mhz;
}

static bool pmgr_reg(u64 addr)
{
    for (u32 i = 0; i < hw_cfg.pmgr_count; i++)
        if (hw_cfg.pmgr_ps[i] == addr)
            return true;
    return false;
}

static bool read_allowed(u64 addr)
{
    return addr == hw_cfg.asc_cpu_ctrl || addr == hw_cfg.dart_ttbr || addr == hw_cfg.dart_tcr ||
           pmgr_reg(addr);
}

static u32 op_read32(void *ctx, u64 addr)
{
    UNUSED(ctx);
    if (!read_allowed(addr)) {
        printf("mtp-handoff: MTP read of 0x%lx refused\n", addr);
        return ~0u;
    }
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    u32 v = read32(addr);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    if (exc_count != before) {
        printf("mtp-handoff: MTP read of 0x%lx faulted\n", addr);
        return ~0u;
    }
    return v;
}

static void op_write32(void *ctx, u64 addr, u32 value)
{
    UNUSED(ctx);
    if (!pmgr_reg(addr)) {
        printf("mtp-handoff: MTP write to 0x%lx refused\n", addr);
        return;
    }
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    write32(addr, value);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    if (exc_count != before)
        printf("mtp-handoff: PMGR write to 0x%lx faulted\n", addr);
}

static bool table_mem(u64 pa)
{
    if (pa >= mb.root && pa < mb.root + MTP_DART_PAGE)
        return true;
    u64 tables = area_pa + MTP_AREA_TABLES;
    return pa >= tables && pa < tables + MTP_DART_MAX_TABLES * MTP_DART_PAGE;
}

static u64 op_mem_read(void *ctx, u64 pa)
{
    UNUSED(ctx);
    if ((pa & 7) || !table_mem(pa))
        return 0;
    dc_civac_range((void *)pa, 8);
    return *(volatile u64 *)pa;
}

static void op_mem_write(void *ctx, u64 pa, u64 value)
{
    UNUSED(ctx);
    if ((pa & 7) || !table_mem(pa))
        return;
    *(volatile u64 *)pa = value;
    dc_cvac_range((void *)pa, 8);
}

static void op_dart_sync(void *ctx)
{
    UNUSED(ctx);
    sysop("dsb sy");
}

static bool unified_overlaps(u64 a, u64 alen, u64 b, u64 blen)
{
    return alen && blen && a < b + blen && b < a + alen;
}

static bool op_root_ok(void *ctx, u64 root)
{
    UNUSED(ctx);
    u64 map_hi = ram_base + mem_size_actual;
    bool ok = !(root & (MTP_DART_PAGE - 1)) && root >= ram_base && root + MTP_DART_PAGE <= map_hi &&
              !unified_overlaps(root, MTP_DART_PAGE, area_pa, MTP_AREA_SIZE);
    printf("mtp-handoff: ascwrap-v8 DART root 0x%lx %s\n", root, ok ? "accepted" : "refused");
    return ok;
}

static void app_handler(void *ctx, u8 ep, u64 msg)
{
    UNUSED(ctx);
    mtp_bringup_app_msg(&mb, ep, msg);
}

static bool op_rtkit_start(void *ctx, u64 pool_dva, u32 timeout_ms)
{
    UNUSED(ctx);
    rtk = rtkit_init("mtp-ascwrap-v8", asc, NULL, NULL, NULL, false);
    if (!rtk ||
        !rtkit_set_buffer_pool_premapped(rtk, area_pa + MTP_AREA_POOL, pool_dva,
                                         MTP_AREA_POOL_SIZE) ||
        !rtkit_set_app_handler(rtk, app_handler, NULL) || !rtkit_set_early_ap_power(rtk, true)) {
        printf("mtp-handoff: ascwrap-v8 RTKit set-up refused\n");
        return false;
    }
    if (!rtkit_boot_timed(rtk, timeout_ms * 1000)) {
        struct rtkit_rejection r;
        if (rtkit_get_first_rejection(rtk, &r))
            printf("mtp-handoff: ascwrap-v8 RTKit boot rejected ep 0x%lx msg 0x%lx (reason %d)\n",
                   r.msg1, r.msg0, (int)r.reason);
        else
            printf("mtp-handoff: ascwrap-v8 RTKit boot failed\n");
        return false;
    }
    if (!rtkit_start_ep(rtk, MTP_SCM_EP)) {
        printf("mtp-handoff: ascwrap-v8 RTKit endpoint 0x20 did not start\n");
        return false;
    }
    return true;
}

static int op_rtkit_service(void *ctx, int max)
{
    UNUSED(ctx);
    return rtkit_service_quiet(rtk, max);
}

static bool op_scm_send(void *ctx, u64 msg)
{
    UNUSED(ctx);
    return rtkit_send_quiet(rtk, MTP_SCM_EP, msg);
}

static const struct mtp_ops ops = {
    .now_us = now_us,
    .read32 = op_read32,
    .write32 = op_write32,
    .dart_mem = {.read64 = op_mem_read, .write64 = op_mem_write},
    .dart_sync = op_dart_sync,
    .root_ok = op_root_ok,
    .rtkit_start = op_rtkit_start,
    .rtkit_service = op_rtkit_service,
    .scm_send = op_scm_send,
};

static void pmgr_collect_rec(struct mtp_hw_cfg *cfg, u8 die, u16 id, u32 depth)
{
    if (!id || depth > 16)
        return;
    struct pmgr_gate g;
    if (pmgr_device_gate(die, id, &g) < 0 || !g.found)
        return;
    for (int i = 0; i < 2; i++)
        if (g.parent[i])
            pmgr_collect_rec(cfg, g.die, g.parent[i], depth + 1);
    if (g.virt || !g.psreg)
        return;
    for (u32 i = 0; i < cfg->pmgr_count; i++)
        if (cfg->pmgr_ps[i] == g.psreg)
            return;
    if (cfg->pmgr_count < MTP_MAX_PMGR_GATES)
        cfg->pmgr_ps[cfg->pmgr_count++] = g.psreg;
}

static void pmgr_collect_node(struct mtp_hw_cfg *cfg, const char *path)
{
    static const char *const props[] = {"clock-gates", "power-gates"};
    for (unsigned p = 0; p < ARRAY_SIZE(props); p++) {
        for (u32 i = 0; i < 32; i++) {
            struct pmgr_gate g;
            if (pmgr_adt_gate(path, props[p], i, &g) < 0)
                break;
            if (g.found)
                pmgr_collect_rec(cfg, g.die, g.id, 0);
        }
    }
}

static bool discover_hw_from_adt(struct mtp_hw_cfg *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    if (!adt)
        return false;

    int mtp_path[8];
    int mtp_node = adt_path_offset_trace(adt, "/arm-io/mtp", mtp_path);
    if (mtp_node < 0 || !adt_is_compatible(adt, mtp_node, "iop,ascwrap-v8"))
        return false;

    u64 asc_base = 0, asc_size = 0;
    if (adt_get_reg(adt, mtp_path, "reg", 0, &asc_base, &asc_size) < 0 || !asc_base ||
        asc_size < 0x4000)
        return false;

    u32 iommu_phandle = 0;
    if (ADT_GETPROP(adt, mtp_node, "iommu-parent", &iommu_phandle) != sizeof(iommu_phandle) ||
        !iommu_phandle)
        return false;

    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0)
        return false;

    u64 dart_base = 0, dart_size = 0, dva_base = 0;
    u32 sid = 0;
    char dart_path_str[96] = {0};
    bool found_dart = false;

    int child_cnt = adt_get_child_count(adt, arm_io);
    for (int child = adt_first_child_offset(adt, arm_io); child_cnt-- > 0 && child >= 0;
         child = adt_next_sibling_offset(adt, child)) {
        const char *cname = adt_get_name(adt, child);
        if (!cname || strncmp(cname, "dart-", 5))
            continue;
        int sub_cnt = adt_get_child_count(adt, child);
        for (int sub = adt_first_child_offset(adt, child); sub_cnt-- > 0 && sub >= 0;
             sub = adt_next_sibling_offset(adt, sub)) {
            u32 ph = 0;
            if (ADT_GETPROP(adt, sub, "AAPL,phandle", &ph) != sizeof(ph) || ph != iommu_phandle)
                continue;
            if (ADT_GETPROP(adt, sub, "reg", &sid) != sizeof(sid) || sid >= 256)
                return false;
            snprintf(dart_path_str, sizeof(dart_path_str), "/arm-io/%s", cname);
            int dpath[8];
            if (adt_path_offset_trace(adt, dart_path_str, dpath) < 0 ||
                adt_get_reg(adt, dpath, "reg", 0, &dart_base, &dart_size) < 0 || !dart_base ||
                dart_size < 0x1800)
                return false;
            if (ADT_GETPROP(adt, child, "vm-base", &dva_base) != sizeof(dva_base) || !dva_base)
                return false;
            found_dart = true;
            break;
        }
        if (found_dart)
            break;
    }

    if (!found_dart)
        return false;

    cfg->asc_cpu_ctrl = asc_base + MTP_ASC_CPU_CTRL_OFF;
    cfg->dart_tcr = dart_base + MTP_DART_TCR_OFF + 4ULL * sid;
    cfg->dart_ttbr = dart_base + MTP_DART_TTBR_OFF + 4ULL * sid;
    cfg->dva_base = dva_base;
    cfg->dva_window = MTP_DVA_WINDOW;
    cfg->fw_dva = dva_base + MTP_AREA_FW;

    pmgr_collect_node(cfg, dart_path_str);
    pmgr_collect_node(cfg, "/arm-io/mtp");
    int msub = mtp_node;
    ADT_FOREACH_CHILD(adt, msub)
    {
        const char *sname = adt_get_name(adt, msub);
        if (!sname)
            continue;
        char sub_path[96];
        snprintf(sub_path, sizeof(sub_path), "/arm-io/mtp/%s", sname);
        pmgr_collect_node(cfg, sub_path);
    }

    if (cfg->pmgr_count == 0)
        return false;

    printf("mtp-handoff: ADT ascwrap-v8 asc=0x%lx dart=%s(0x%lx) sid=%u vm_base=0x%lx pmgr=%u\n",
           (unsigned long)asc_base, dart_path_str, (unsigned long)dart_base, sid,
           (unsigned long)dva_base, cfg->pmgr_count);
    return true;
}

static bool prepare_area(void)
{
    u64 rings = area_pa + MTP_AREA_TX, size = MTP_AREA_RINGS_END - MTP_AREA_TX;
    dc_civac_range((void *)rings, size);
    sysop("dsb sy");
    mmu_add_mapping(rings, rings, size, MAIR_IDX_NORMAL_NC, PERM_RW);
    mmu_add_mapping(rings | REGION_RWX_EL0, rings, size, MAIR_IDX_NORMAL_NC, PERM_RW_EL0);
    mmu_add_mapping(rings | REGION_RW_EL0, rings, size, MAIR_IDX_NORMAL_NC, PERM_RW_EL0);
    mmu_add_mapping(rings | REGION_RX_EL1, rings, size, MAIR_IDX_NORMAL_NC, PERM_RW_EL0);
    mmu_flush_own_tlb();
    for (u64 off = 0; off < size; off += MTP_DART_PAGE) {
        int attr = mmu_probe_attr(rings + off);
        if (attr != MTP_ATTR_NORMAL_NC && attr != MTP_ATTR_NORMAL_NC_XS0) {
            printf("mtp-handoff: ring page 0x%lx attr %d != Normal-NC\n", rings + off, attr);
            return false;
        }
    }
    dc_civac_range((void *)rings, size);
    sysop("dsb sy");
    memset((void *)rings, 0, size);
    sysop("dsb sy");
    u64 tables = area_pa + MTP_AREA_TABLES;
    memset((void *)tables, 0, MTP_DART_MAX_TABLES * MTP_DART_PAGE);
    dc_civac_range((void *)tables, MTP_DART_MAX_TABLES * MTP_DART_PAGE);
    sysop("dsb sy");
    return true;
}

static bool unified_area_valid(u64 base)
{
    u64 end = base + MTP_AREA_SIZE;
    if (!base || (base & (MTP_AREA_ALIGN - 1)) || cur_boot_args.mem_size < MTP_AREA_SIZE ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size ||
        base < cur_boot_args.phys_base || end > cur_boot_args.phys_base + cur_boot_args.mem_size ||
        heapblock_high_water() > base)
        return false;
    u64 adt_pa =
        (uintptr_t)cur_boot_args.devtree - cur_boot_args.virt_base + cur_boot_args.phys_base;
    if (adt_pa > UINT64_MAX - cur_boot_args.devtree_size ||
        unified_overlaps(base, MTP_AREA_SIZE, adt_pa, cur_boot_args.devtree_size))
        return false;
    int mm = adt_path_offset(adt, "/chosen/memory-map");
    if (mm < 0)
        return false;
    static const char *const names[] = {"SEPFW", "TrustCache", "preoslog"};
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
            unified_overlaps(base, MTP_AREA_SIZE, range[0], range[1]))
            return false;
    }
    return true;
}

bool hv_mtp_t8152_unified_map_guest(void)
{
    if (!__atomic_load_n(&unified_ready, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&unified_failed, __ATOMIC_ACQUIRE))
        return false;

    u64 tx_pa = area_pa + MTP_AREA_TX;
    u64 rx_pa = area_pa + MTP_AREA_RX;
    u64 wake_pa = area_pa + MTP_AREA_WAKE;
    u64 fw_pa = area_pa + MTP_AREA_FW;

    /*
     * Expose ONLY the TX/RX/WAKE rings and the 1 MiB FW staging window to
     * Windows AppleMtpHid.sys; keep DART page tables and RTKit pool unmapped.
     */
    if (hv_map_hw(tx_pa, tx_pa, MTP_RING_BYTES) < 0 ||
        hv_map_hw(rx_pa, rx_pa, MTP_RING_BYTES) < 0 ||
        hv_map_hw(wake_pa, wake_pa, MTP_WAKE_BYTES) < 0 ||
        hv_map_hw(hw_cfg.fw_dva, fw_pa, MTP_UNIFIED_FW_SIZE) < 0)
        return false;

    printf("mtp-handoff: ascwrap-v8 stage2 tx=0x%lx rx=0x%lx wake=0x%lx fw=0x%lx->0x%lx\n",
           (unsigned long)tx_pa, (unsigned long)rx_pa, (unsigned long)wake_pa,
           (unsigned long)hw_cfg.fw_dva, (unsigned long)fw_pa);
    return true;
}

bool hv_mtp_t8152_unified_prepare(u64 area_base)
{
    if (session_used) {
        printf("mtp-handoff: ascwrap-v8 prepare refused: once per session\n");
        return false;
    }
    session_used = true;
    freq_mhz = mrs(CNTFRQ_EL0) / 1000000;
    if (!freq_mhz)
        freq_mhz = 24;

    if (!discover_hw_from_adt(&hw_cfg) || !unified_area_valid(area_base)) {
        printf("mtp-handoff: ascwrap-v8 ADT discovery or 8 MiB carveout check failed\n");
        __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
        return false;
    }

    area_pa = area_base;
    asc = asc_init("/arm-io/mtp");
    if (!asc || !prepare_area()) {
        printf("mtp-handoff: ascwrap-v8 ASC init or Normal-NC ring setup failed\n");
        __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
        return false;
    }

    memset((void *)(area_pa + MTP_AREA_FW), 0, MTP_UNIFIED_FW_SIZE);
    dc_cvac_range((void *)(area_pa + MTP_AREA_FW), MTP_UNIFIED_FW_SIZE);
    sysop("dsb sy");

    int rc = mtp_bringup_handoff_scm(&mb, &ops, &hw_cfg, area_pa, (void *)area_pa);
    if (rc != MTP_E_NONE) {
        printf("mtp-handoff: ascwrap-v8 SCM bring-up failed (state=0x%x reason=%u)\n", mb.state,
               mb.reason);
        __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
        hv_mtp_t8152_unified_stop();
        return false;
    }

    __atomic_store_n(&unified_ready, true, __ATOMIC_RELEASE);
    if (!hv_mtp_t8152_unified_map_guest()) {
        __atomic_store_n(&unified_ready, false, __ATOMIC_RELEASE);
        __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
        hv_mtp_t8152_unified_stop();
        return false;
    }

    printf("mtp-handoff: ascwrap-v8 SCM-over-RTKit ready (tx=0x%lx rx=0x%lx wake=0x%lx fw=0x%lx)\n",
           (unsigned long)mb.tx_dva, (unsigned long)mb.rx_dva, (unsigned long)mb.wake_dva,
           (unsigned long)mb.fw_dva);
    return true;
}

bool hv_mtp_t8152_unified_stop(void)
{
    __atomic_store_n(&unified_ready, false, __ATOMIC_RELEASE);
    if (!asc || unified_stopped)
        return !__atomic_load_n(&unified_failed, __ATOMIC_ACQUIRE);
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    asc_cpu_stop(asc);
    for (int i = 0; i < 100 && asc_cpu_running(asc); i++)
        udelay(10);
    bool still_running = asc_cpu_running(asc);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    if (exc_count != before || still_running) {
        __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
        return false;
    }
    unified_stopped = true;
    return !__atomic_load_n(&unified_failed, __ATOMIC_ACQUIRE);
}

void hv_mtp_t8152_unified_poll(void)
{
    /* Windows AppleMtpHid.sys owns the ASCWrap-v8 mailbox and live SCM rings exclusively. */
}

bool hv_mtp_t8152_unified_failed(void)
{
    return __atomic_load_n(&unified_failed, __ATOMIC_ACQUIRE);
}
