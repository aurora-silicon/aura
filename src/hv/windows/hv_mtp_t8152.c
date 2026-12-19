/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * I1/I2: hardware glue for the T8152 MTP keyboard and trackpad.  See hv_mtp_t8152.h for the rules and
 * mtp_bringup.c for the protocol.  Written on this branch; no third-party source.
 */

#include "hv_mtp_t8152.h"
#include "adt.h"
#include "asc.h"
#include "exception.h"
#include "heapblock.h"
#include "hv.h"
#include "hv_input.h"
#include "hv_t8152.h"
#include "memory.h"
#include "mtp_bringup.h"
#include "rtkit.h"
#include "smc.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#define MTP_ASC_REG2      0x314700000UL
#define MTP_POLL_US       1000u
#define MTP_PROBE_MAX_MS  10000u
#define MTP_LOG_PER_S     50u

/* I2: the ADT's multi-touch function-afe-reset, pKW8('pcIO', 0x10000, 0x1c0000). */
#define MTP_AFE_FOURCC    "8WKp"
#define MTP_AFE_KEY       0x7063494fu /* 'pcIO' */
#define MTP_AFE_LO        0x10000u
#define MTP_AFE_HI        0x1c0000u
#define MTP_SMC_TIMEOUT_US 200000u   /* each SMC command's answer */
#define MTP_SMC_INIT_US    2000000u  /* each wait of the SMC session set-up (smc_init_timed) */

static struct mtp_bringup mb;
static asc_dev_t *asc;
static rtkit_dev_t *rtk;
static u64 area_pa;
static bool session_used, attached;
static bool live; /* the keyboard is up and nothing latched (read without the servicer flag) */
static u8 servicer;
static u64 next_poll;
static u64 freq_mhz;
static bool probing;
static u32 log_budget;
static u64 log_window;

/* Counters for the report and STATUS. */
static u32 mmio_refused, mmio_faults, mem_refused;
static u64 poll_max_us, polls, last_frames;
static u32 reported_kbd, reported_bad, reported_tp;
static bool reported_latch;
/* I2 */
static bool tp_wanted, tp_up, act_up;
static u8 tp_refused; /* the glue's own refusal (identity), kept over mtp_bringup_attach() */
static smc_dev_t *smc;
static u32 smc_pcio_writes, smc_pcio_failed;

/* Leaf lock for non-blocking M6IN v1.1 config/test updates (never calls hv_input_*). */
static DECLARE_SPINLOCK(mtp_cfg_lock);
static bool pending_ptp_valid, pending_ptp_mode;
static bool pending_cfg_valid, pending_cfg_preview;
static u32 pending_cfg_flags, pending_cfg_haptic, pending_cfg_dwt_ms;
static bool pending_test_valid;
static u8 pending_test_kind, pending_test_intensity;
static bool pending_trig_valid;
static u8 pending_trig_buf[8];
static u16 pending_trig_len;

static u64 ticks(void)
{
    return mrs(CNTPCT_EL0);
}

static u64 now_us(void *ctx)
{
    UNUSED(ctx);
    return ticks() / freq_mhz;
}

/* ---- allow-listed MMIO ------------------------------------------------------------------ */

static bool pmgr_reg(u64 addr)
{
    return addr >= MTP_T8152_PMGR_PS &&
           addr < MTP_T8152_PMGR_PS + MTP_T8152_PMGR_COUNT * MTP_T8152_PMGR_STRIDE &&
           !((addr - MTP_T8152_PMGR_PS) % MTP_T8152_PMGR_STRIDE);
}

static bool read_allowed(u64 addr)
{
    return addr == MTP_T8152_ASC_CPU_CTRL || addr == MTP_T8152_DART_TTBR ||
           addr == MTP_T8152_DART_TCR || pmgr_reg(addr);
}

static u32 op_read32(void *ctx, u64 addr)
{
    UNUSED(ctx);
    if (!read_allowed(addr)) {
        mmio_refused++;
        printf("HV: input: MTP read of 0x%lx refused (not on the allow-list)\n", addr);
        return ~0u; /* fails every check that reads it */
    }
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    u32 v = read32(addr);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = GUARD_OFF;
    if (exc_count != before) {
        mmio_faults++;
        printf("HV: input: MTP read of 0x%lx faulted\n", addr);
        return ~0u;
    }
    return v;
}

static void op_write32(void *ctx, u64 addr, u32 value)
{
    UNUSED(ctx);
    if (!pmgr_reg(addr)) {
        mmio_refused++;
        printf("HV: input: MTP write of 0x%x to 0x%lx refused (not on the allow-list)\n", value,
               addr);
        return;
    }
    printf("HV: input: PMGR MTP state 0x%lx: write 0x%x (target on)\n", addr, value);
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    write32(addr, value);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = GUARD_OFF;
    if (exc_count != before) {
        mmio_faults++;
        printf("HV: input: PMGR write to 0x%lx faulted\n", addr);
    }
}

/* ---- the stream-4 tables ---------------------------------------------------------------- */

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
    if ((pa & 7) || !table_mem(pa)) {
        mem_refused++;
        return 0;
    }
    /* Only this side and iBoot write these tables: the line is cleaned as it is read. */
    dc_civac_range((void *)pa, 8);
    return *(volatile u64 *)pa;
}

static void op_mem_write(void *ctx, u64 pa, u64 value)
{
    UNUSED(ctx);
    if ((pa & 7) || !table_mem(pa)) {
        mem_refused++;
        return;
    }
    *(volatile u64 *)pa = value;
    dc_cvac_range((void *)pa, 8);
}

static void op_dart_sync(void *ctx)
{
    UNUSED(ctx);
    sysop("dsb sy");
}

static bool op_root_ok(void *ctx, u64 root)
{
    UNUSED(ctx);
    u64 map_hi = ram_base + mem_size_actual;
    bool ok = !(root & (MTP_DART_PAGE - 1)) &&
              hv_t8152_carrier_ram(root, root + MTP_DART_PAGE, ram_base, map_hi);
    printf("HV: input: dart-sbr stream %u root 0x%lx %s\n", MTP_T8152_SID, root,
           ok ? "accepted" : "refused (not carrier-mapped RAM, or inside guest RAM/store/area)");
    return ok;
}

/* ---- RTKit ------------------------------------------------------------------------------ */

static void app_handler(void *ctx, u8 ep, u64 msg)
{
    UNUSED(ctx);
    mtp_bringup_app_msg(&mb, ep, msg);
}

static bool op_rtkit_start(void *ctx, u64 pool_dva, u32 timeout_ms)
{
    UNUSED(ctx);
    rtk = rtkit_init("mtp-t8152", asc, NULL, NULL, NULL, false);
    if (!rtk || !rtkit_set_buffer_pool_premapped(rtk, area_pa + MTP_AREA_POOL, pool_dva,
                                                  MTP_AREA_POOL_SIZE) ||
        !rtkit_set_app_handler(rtk, app_handler, NULL) || !rtkit_set_early_ap_power(rtk, true)) {
        printf("HV: input: MTP RTKit set-up refused\n");
        return false;
    }
    printf("HV: input: MTP RUN (ASC_CPU_CONTROL bit 4), RTKit boot, pool DVA 0x%lx\n", pool_dva);
    if (!rtkit_boot_timed(rtk, timeout_ms * 1000)) {
        struct rtkit_rejection r;
        if (rtkit_get_first_rejection(rtk, &r))
            printf("HV: input: MTP RTKit boot failed: rejected ep 0x%lx msg 0x%lx (reason %d)\n",
                   r.msg1, r.msg0, (int)r.reason);
        else
            printf("HV: input: MTP RTKit boot failed (timeout or handshake)\n");
        return false;
    }
    if (!rtkit_start_ep(rtk, MTP_SCM_EP)) {
        printf("HV: input: MTP RTKit endpoint 0x20 did not start\n");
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

/* ---- logging (pre-entry only: ATTACH and PROBE) -------------------------------------------- */

static bool log_ok(void)
{
    if (!probing)
        return false;
    u64 t = ticks();
    if (t - log_window >= freq_mhz * 1000000) {
        log_window = t;
        log_budget = MTP_LOG_PER_S;
    }
    if (!log_budget)
        return false;
    log_budget--;
    return true;
}

static void hex(const u8 *p, u32 n)
{
    for (u32 i = 0; i < n; i++)
        printf("%02x", p[i]);
}

static void op_frame(void *ctx, const struct mtp_msg *m)
{
    UNUSED(ctx);
    if (!log_ok())
        return;
    printf("HV: input: mtp frame ch 0x%02x if %u seq %u flags 0x%02x ret 0x%x len %u: ", m->channel,
           m->iface, m->seq, m->flags, m->retcode, m->len);
    hex(m->data, m->len > 64 ? 64 : m->len);
    printf("%s\n", m->len > 64 ? "..." : "");
}

static void op_keyboard(void *ctx, u8 mods, const u8 keys[KBD_BITMAP_BYTES], u16 consumer)
{
    UNUSED(ctx);
    if (log_ok()) {
        printf("HV: input: mtp keyboard -> mods 0x%02x consumer 0x%x keys", mods, consumer);
        for (u32 u = 0; u < KBD_BITMAP_BYTES * 8; u++)
            if (keys[u / 8] & (1u << (u % 8)))
                printf(" 0x%02x", u);
        printf("\n");
    }
    hv_input_internal_keyboard(mods, keys, consumer);
}

/*
 * ---- I2: the AFE reset, the firmware buffer, the pointer ---------------------------------
 *
 * The SMC mailbox traffic of a trackpad attach, all of it (the same session pattern the
 * carrier's boot already runs on J804 for N1 and the SD reader):
 *   smc_init_timed()  RTKit: wake (IOP power state INIT); on a HELLO, the version, the
 *                     endpoint map and the IOP/AP power states ON; otherwise the session the
 *                     boot left running is adopted.  Endpoint 0x20 started, SMC_INITIALIZE
 *                     (its answer is the shared-memory address).
 *   smc_write_u64()   exactly twice: pcIO <- 0x1c0000_00010001 (AFE reset asserted), then
 *                     pcIO <- 0x1c0000_00010000 (released); after a failed write, none more.
 *   smc_shutdown()    RTKit AP, then IOP power state QUIESCED (as every carrier SMC session
 *                     ends; the main-boot N1/SD sessions do the same).
 * No other key is read or written: no audio, speaker-amp, NVRAM or power key.
 */

static void smc_close(void)
{
    if (smc) {
        smc_shutdown(smc);
        smc = NULL;
    }
}

static bool op_afe_reset(void *ctx, bool assert)
{
    UNUSED(ctx);
    if (!tp_wanted || hv_windows_guest_entered()) {
        printf("HV: input: SMC pcIO write refused (no trackpad attach in progress)\n");
        return false;
    }
    if (!smc) {
        smc = smc_init_timed(MTP_SMC_INIT_US);
        if (!smc) {
            printf("HV: input: SMC unavailable: the trackpad AFE reset was not written\n");
            smc_pcio_failed++;
            return false;
        }
        smc_set_timeout(smc, MTP_SMC_TIMEOUT_US);
    }
    u64 value = (u64)MTP_AFE_HI << 32 | MTP_AFE_LO | (assert ? 1 : 0);
    printf("HV: input: SMC pcIO <- 0x%lx (trackpad AFE reset %s)\n", value,
           assert ? "asserted" : "released");
    int rc = smc_write_u64(smc, MTP_AFE_KEY, value);
    smc_pcio_writes++;
    if (rc) {
        smc_pcio_failed++;
        printf("HV: input: SMC pcIO write failed (%d): no further SMC access this session\n", rc);
    }
    if (rc || !assert)
        smc_close();
    return rc == 0;
}

static void op_dma_sync(void *ctx, u64 pa, u64 size)
{
    UNUSED(ctx);
    u64 fw = area_pa + MTP_AREA_FW;
    if (pa < fw || size > MTP_AREA_FW_SIZE || pa + size > fw + MTP_AREA_FW_SIZE) {
        mem_refused++;
        return;
    }
    dc_civac_range((void *)pa, size);
    sysop("dsb sy");
}

static void op_pointer(void *ctx, const struct tp_report *r)
{
    UNUSED(ctx);
    if (log_ok())
        printf("HV: input: mtp trackpad -> buttons 0x%x dx %d dy %d wheel %d pan %d\n", r->buttons,
               r->dx, r->dy, r->wheel, r->pan);
    hv_input_internal_pointer(r->buttons, r->dx, r->dy, r->wheel, r->pan);
}

static void op_ptp(void *ctx, const u8 report[APPLE_TRACKPAD_PRECISION_REPORT_LENGTH])
{
    UNUSED(ctx);
    if (log_ok())
        printf("HV: input: mtp ptp -> contacts %u btn %u\n", report[48], report[49]);
    hv_input_internal_ptp(report);
}

static const struct mtp_ops ops = {
    .ctx = NULL,
    .now_us = now_us,
    .read32 = op_read32,
    .write32 = op_write32,
    .dart_mem = {NULL, op_mem_read, op_mem_write},
    .dart_sync = op_dart_sync,
    .root_ok = op_root_ok,
    .rtkit_start = op_rtkit_start,
    .rtkit_service = op_rtkit_service,
    .scm_send = op_scm_send,
    .keyboard = op_keyboard,
    .frame = op_frame,
    .pointer = op_pointer,
    .afe_reset = op_afe_reset,
    .dma_sync = op_dma_sync,
    .ptp = op_ptp,
};

/* I2: the multi-touch nub and its AFE reset, exactly the J804 function. */
struct afe_fn {
    u32 phandle;
    char four_cc[4];
    u32 key;
    u32 lo;
    u32 hi;
};

static bool tp_identity(void)
{
    u32 len = 0;
    int mt = adt_path_offset(adt, "/arm-io/mtp/iop-mtp-nub/multi-touch");
    const struct afe_fn *fn = mt < 0 ? NULL : adt_getprop(adt, mt, "function-afe-reset", &len);
    if (!fn || len != sizeof(*fn) || memcmp(fn->four_cc, MTP_AFE_FOURCC, 4) ||
        fn->key != MTP_AFE_KEY || fn->lo != MTP_AFE_LO || fn->hi != MTP_AFE_HI) {
        printf("HV: input: trackpad refused: the ADT has no multi-touch nub with "
               "function-afe-reset pKW8('pcIO', 0x%x, 0x%x)\n",
               MTP_AFE_LO, MTP_AFE_HI);
        return false;
    }
    printf("HV: input: trackpad AFE reset: ADT pKW8 phandle %u, pcIO 0x%x/0x%x\n", fn->phandle,
           fn->lo, fn->hi);
    return true;
}

/* ---- identity --------------------------------------------------------------------------- */

static bool reg_is(const char *path, int idx, u64 want)
{
    int trace[8];
    u64 addr, size;
    if (adt_path_offset_trace(adt, path, trace) < 0 ||
        adt_get_reg(adt, trace, "reg", idx, &addr, &size) < 0 || addr != want) {
        printf("HV: input: ADT %s reg[%d] is not 0x%lx\n", path, idx, want);
        return false;
    }
    return true;
}

static bool identity(void)
{
    int mtp = adt_path_offset(adt, "/arm-io/mtp");
    int dart = adt_path_offset(adt, "/arm-io/dart-sbr");
    int mapper = adt_path_offset(adt, "/arm-io/dart-sbr/mapper-mtp");
    int kbd = adt_path_offset(adt, "/arm-io/mtp/iop-mtp-nub/keyboard");
    u32 parent = 0, phandle = ~0u, sid = ~0u;
    u64 vm_base = 0;
    if (chip_id != T8152 || board_id != 0x22 || mtp < 0 || dart < 0 || mapper < 0 || kbd < 0) {
        printf("HV: input: MTP identity: not J804, or the ADT lacks mtp, dart-sbr, mapper-mtp or "
               "the keyboard nub\n");
        return false;
    }
    if (!adt_is_compatible(adt, mtp, "iop,ascwrap-v8") ||
        ADT_GETPROP(adt, mtp, "iommu-parent", &parent) != sizeof(parent) ||
        ADT_GETPROP(adt, mapper, "AAPL,phandle", &phandle) != sizeof(phandle) ||
        ADT_GETPROP(adt, mapper, "reg", &sid) != sizeof(sid) || parent != phandle ||
        sid != MTP_T8152_SID || ADT_GETPROP(adt, dart, "vm-base", &vm_base) != sizeof(vm_base) ||
        vm_base != MTP_T8152_DVA_BASE) {
        printf("HV: input: MTP identity: compatible, iommu-parent (stream %u) or dart-sbr vm-base "
               "0x%lx differ from J804's\n",
               sid, vm_base);
        return false;
    }
    return reg_is("/arm-io/mtp", 0, MTP_T8152_ASC) && reg_is("/arm-io/mtp", 2, MTP_ASC_REG2) &&
           reg_is("/arm-io/dart-sbr", 0, MTP_T8152_DART);
}

/* ---- the area --------------------------------------------------------------------------- */

/*
 * The device-written rings become Normal-NC in every alias of the carrier's map (the way
 * mmu_remap_smp_shared() treats shared memory), after their lines are cleaned: both ring
 * indices share one line, so a cached write-back of the consumer would also write back a stale
 * producer.  mmu_add_mapping() only invalidates EL1&0 translations, and ATTACH runs at EL2 after
 * hv_init() (E2H=1, TGE=0): the carrier's own EL2&0 entries are invalidated here
 * (mmu_flush_own_tlb()), and every ring page is then checked to translate as Normal-NC (AT, the
 * MAIR byte in PAR_EL1).  Any other answer refuses the attach before the MTP is touched.  The
 * table pages stay cacheable (the device only reads them; every write is cleaned).
 */
#define MTP_ATTR_NORMAL_NC 0x44
#define MTP_ATTR_NORMAL_NC_XS0 0x40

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
        /* PAR_EL1.ATTR reports Normal Inner/Outer Non-cacheable as 0x44, or, with FEAT_XS, as
         * 0x40 (the XS=0 encoding of the same memory type; seen on the M6). */
        if (attr != MTP_ATTR_NORMAL_NC && attr != MTP_ATTR_NORMAL_NC_XS0) {
            printf("HV: input: MTP ring page 0x%lx translates with attribute %d, not Normal-NC "
                   "0x%x: attach refused (nothing on the MTP was touched)\n",
                   rings + off, attr, MTP_ATTR_NORMAL_NC);
            return false;
        }
    }
    /* Lines a speculative fill brought in through the old cacheable translation go too. */
    dc_civac_range((void *)rings, size);
    sysop("dsb sy");
    memset((void *)rings, 0, size);
    sysop("dsb sy");
    u64 tables = area_pa + MTP_AREA_TABLES;
    memset((void *)tables, 0, MTP_DART_MAX_TABLES * MTP_DART_PAGE);
    dc_civac_range((void *)tables, MTP_DART_MAX_TABLES * MTP_DART_PAGE);
    sysop("dsb sy");
    printf("HV: input: MTP rings [0x%lx, 0x%lx) Normal-NC in the carrier's EL2 map (%lu pages "
           "checked)\n",
           rings, rings + size, (unsigned long)(size / MTP_DART_PAGE));
    return true;
}

static void log_attach(void)
{
    printf("HV: input: MTP: ASC_CPU_CONTROL 0x%x, TTBR[4] 0x%x, TCR[4] 0x%x, root 0x%lx; DVAs tx "
           "0x%lx rx 0x%lx wake 0x%lx pool 0x%lx; %u table(s), %u PMGR write(s)\n",
           mb.asc_ctrl, mb.ttbr, mb.tcr, mb.root, mb.tx_dva, mb.rx_dva, mb.wake_dva, mb.pool_dva,
           mb.dart.used, mb.pmgr_writes);
    printf("HV: input: MTP PMGR states before:");
    for (u32 i = 0; i < MTP_T8152_PMGR_COUNT; i++)
        printf(" %x", mb.ps_before[i]);
    printf("; RUN read %s\n",
           mb.run_read_powered ? "with every domain already on (before any write)"
                               : "after the off domains were switched on");
    printf("HV: input: MTP steps (ms from start): power %u dart %u rtkit %u scm %u init %u "
           "kbd %u\n",
           mb.step_ms[MTP_ST_POWER], mb.step_ms[MTP_ST_DART], mb.step_ms[MTP_ST_RTKIT],
           mb.step_ms[MTP_ST_SCM], mb.step_ms[MTP_ST_INIT], mb.step_ms[MTP_ST_KBD_READY]);
    for (u32 i = 0; i < MTP_MAX_IFACES; i++) {
        const struct mtp_iface_info *f = &mb.comm.iface[i];
        if (f->seen)
            printf("HV: input: MTP INIT iface %u \"%s\"%s%s descriptor %u bytes%s%s\n", i, f->name,
                   f->complete ? "" : f->last ? " (last packet, no descriptor)" : " (incomplete)",
                   f->gpio ? " gpio" : "", f->desc_len,
                   f->desc_truncated ? " (truncated)" : "", f->ready ? " READY" : "");
    }
    if (mb.kbd_iface >= 0) {
        const struct mtp_iface_info *k = &mb.comm.iface[mb.kbd_iface];
        for (u32 at = 0; at < k->desc_len; at += 32) {
            printf("HV: input: MTP keyboard descriptor +%03x: ", at);
            hex(k->desc + at, k->desc_len - at > 32 ? 32 : k->desc_len - at);
            printf("\n");
        }
        if (mb.kbd.valid)
            printf("HV: input: MTP keyboard layout: report ID %u, %u data bytes, %u key "
                   "field(s), Fn %s (bit %u), %u other field(s)\n",
                   mb.kbd.report_id, mb.kbd.data_bytes, mb.kbd.n_fields,
                   mb.kbd.has_fn ? "present" : "absent", mb.kbd.fn_bit, mb.kbd.ignored_fields);
    }
    if (tp_wanted || tp_refused) {
        const struct tp_state *t = &mb.tp;
        printf("HV: input: MTP trackpad: %s (reason %u, step %u); firmware %u bytes at DVA 0x%lx, "
               "SMC pcIO writes %u (failed %u); geometry %s: %ux%u (0.01 mm) X %d..%d Y %d..%d, "
               "%u/%u units per mm\n",
               mb.tp_live ? "up" : "not available", mb.tp_reason ? mb.tp_reason : tp_refused,
               mb.tp_step, mb.params.fw_size, mb.fw_dva, smc_pcio_writes, smc_pcio_failed,
               mb.tp_geometry_device ? "from 0xD9" : "defaults [?]", t->geo.width, t->geo.height,
               t->geo.min_x, t->geo.max_x, t->geo.min_y, t->geo.max_y, t->res_x, t->res_y);
        if (mb.tp_iface >= 0) {
            const struct mtp_iface_info *f = &mb.comm.iface[mb.tp_iface];
            for (u32 at = 0; at < f->desc_len; at += 32) {
                printf("HV: input: MTP multi-touch descriptor +%03x: ", at);
                hex(f->desc + at, f->desc_len - at > 32 ? 32 : f->desc_len - at);
                printf("\n");
            }
        }
        if (smc_pcio_writes == 1)
            printf("HV: input: the trackpad AFE was left in reset (the safe state after a failed "
                   "upload)\n");
        if (mb.act_iface >= 0) {
            printf("HV: input: MTP actuator: iface %d %s (host_mode %d, step %u, press_wf %zu "
                   "str 0x%02x, rel_wf %zu str 0x%02x)\n",
                   mb.act_iface, mb.act_live ? "READY" : "unavailable", (int)mb.act_host_mode,
                   mb.act_step, mb.haptics.PressBodyLength,
                   mb.haptics.PressBodyLength >= APPLE_TAPTIC_WAVEFORM_MIN_BODY
                       ? mb.haptics.PressBody[1]
                       : 0u,
                   mb.haptics.ReleaseBodyLength,
                   mb.haptics.ReleaseBodyLength >= APPLE_TAPTIC_WAVEFORM_MIN_BODY
                       ? mb.haptics.ReleaseBody[1]
                       : 0u);
        }
    }
    printf("HV: input: MTP %s (state 0x%x, reason %u) in %u ms; GPIO refused %u, frames %u, "
           "checksum errors %u, mmio refused %u faulted %u, table refusals %u\n",
           mb.reason ? "bring-up stopped" : mb.tp_live ? "up (keyboard, trackpad)" : "up (keyboard)",
           mb.state, mb.reason,
           mb.step_ms[mb.state & ~MTP_ST_FAILED], mb.gpio_refused, mb.frames, mb.csum_errors,
           mmio_refused, mmio_faults, mem_refused);
    if (mb.reason == MTP_E_RUNNING)
        printf("HV: input: MTP already running: reboot through iBoot for a fresh MTP\n");
    /* Stream-4 entries point into the area once mapping started; the MTP runs once its RTKit
     * start was tried (RUN is set there). */
    u8 st = mb.state & ~MTP_ST_FAILED;
    bool entries = st >= MTP_ST_DART || mb.reason == MTP_E_MAP;
    bool running = st >= MTP_ST_RTKIT || (st == MTP_ST_DART && mb.reason == MTP_E_RTKIT);
    if (entries)
        printf("HV: input: stream-4 entries%s point into the area: leave this session by a "
               "reboot (the launcher refuses every later T8152 launch while RUN is set)\n",
               running ? " and a running MTP" : "");
    if (mb.pmgr_writes && !running)
        printf("HV: input: %u MTP domain(s) were switched on; the MTP CPU was not started\n",
               mb.pmgr_writes);
}

bool hv_mtp_t8152_attach(u64 area, u64 size, bool fn_fkeys, bool trackpad)
{
    if (session_used) {
        printf("HV: input: MTP attach refused: once per carrier session\n");
        return false;
    }
    session_used = true;
    freq_mhz = mrs(CNTFRQ_EL0) / 1000000;
    if (!freq_mhz)
        freq_mhz = 24;
    mb.kbd_iface = -1;
    if (!identity()) {
        mb.state = MTP_ST_FAILED;
        mb.reason = MTP_E_IDENTITY;
        return false;
    }
    if (size != MTP_AREA_SIZE || (area & (MTP_AREA_ALIGN - 1)) ||
        hv_t8152_reserve_input_area(area, area + size) < 0) {
        printf("HV: input: MTP area 0x%lx+0x%lx refused (8 MiB, 2 MiB aligned, above guest RAM)\n",
               area, size);
        mb.state = MTP_ST_FAILED | MTP_ST_IDENTITY;
        mb.reason = MTP_E_AREA;
        return false;
    }
    area_pa = area;
    asc = asc_init("/arm-io/mtp");
    if (!asc) {
        mb.state = MTP_ST_FAILED | MTP_ST_IDENTITY;
        mb.reason = MTP_E_IDENTITY;
        return false;
    }
    if (trackpad && !tp_identity())
        tp_refused = MTP_E_TP_IDENTITY;
    tp_wanted = trackpad && !tp_refused;
    if (!prepare_area()) {
        tp_wanted = false;
        mb.state = MTP_ST_FAILED | MTP_ST_IDENTITY;
        mb.reason = MTP_E_AREA;
        return false;
    }
    attached = true;
    probing = true; /* log the bring-up's frames too */
    log_budget = MTP_LOG_PER_S;
    log_window = ticks();
    int rc = mtp_bringup_attach(&mb, &ops, area, (void *)area,
                                fn_fkeys ? KBD_FN_FKEYS : KBD_FN_MEDIA, tp_wanted);
    probing = false;
    smc_close(); /* an AFE left asserted after a failure: the session ends, no further write */
    if (tp_refused)
        mb.tp_reason = tp_refused;
    tp_up = rc == MTP_E_NONE && mb.tp_live;
    act_up = tp_up && mb.act_live;
    tp_wanted = false; /* no SMC access after ATTACH */
    log_attach();
    __atomic_store_n(&live, rc == MTP_E_NONE, __ATOMIC_RELEASE);
    return rc == MTP_E_NONE;
}

bool hv_mtp_t8152_trackpad_up(void)
{
    return tp_up;
}

bool hv_mtp_t8152_actuator_up(void)
{
    return act_up;
}

void hv_mtp_t8152_get_tp_info(u32 *width_001mm, u32 *height_001mm, s32 *min_x, s32 *max_x,
                              s32 *min_y, s32 *max_y, u32 *caps_flags)
{
    *width_001mm = mb.tp.geo.width;
    *height_001mm = mb.tp.geo.height;
    *min_x = mb.tp.geo.min_x;
    *max_x = mb.tp.geo.max_x;
    *min_y = mb.tp.geo.min_y;
    *max_y = mb.tp.geo.max_y;
    u32 caps = 0;
    if (mb.tp_geometry_device)
        caps |= BIT(0);
    if (mb.act_live)
        caps |= BIT(1);
    if (mb.act_host_mode)
        caps |= BIT(2);
    if (mb.haptics.PressBodyLength >= APPLE_TAPTIC_WAVEFORM_MIN_BODY)
        caps |= (u32)mb.haptics.PressBody[1] << 8;
    if (mb.haptics.ReleaseBodyLength >= APPLE_TAPTIC_WAVEFORM_MIN_BODY)
        caps |= (u32)mb.haptics.ReleaseBody[1] << 16;
    *caps_flags = caps;
}

void hv_mtp_t8152_get_tp_stats(u32 *palm_rejects, u32 *haptic_clicks, u32 *deep_clicks,
                               u32 *manual_triggers)
{
    *palm_rejects = __atomic_load_n(&mb.ptp.PalmClassRejections, __ATOMIC_RELAXED) +
                    __atomic_load_n(&mb.ptp.PalmAreaRejections, __ATOMIC_RELAXED) +
                    __atomic_load_n(&mb.ptp.PalmTypingRejections, __ATOMIC_RELAXED);
    *haptic_clicks = __atomic_load_n(&mb.haptics.ClicksPlayed, __ATOMIC_RELAXED);
    *deep_clicks = __atomic_load_n(&mb.haptics.DeepClicksPlayed, __ATOMIC_RELAXED);
    *manual_triggers = __atomic_load_n(&mb.haptics.ManualTriggersPlayed, __ATOMIC_RELAXED);
}

static void flush_pending_cfg(void)
{
    bool do_ptp, ptp_en;
    bool do_cfg, cfg_prev;
    u32 c_flags, c_haptic, c_dwt;
    bool do_test;
    u8 t_kind, t_int;
    bool do_trig;
    u8 trig[8];
    u16 trig_len;

    spin_lock(&mtp_cfg_lock);
    do_ptp = pending_ptp_valid;
    ptp_en = pending_ptp_mode;
    pending_ptp_valid = false;

    do_cfg = pending_cfg_valid;
    cfg_prev = pending_cfg_preview;
    c_flags = pending_cfg_flags;
    c_haptic = pending_cfg_haptic;
    c_dwt = pending_cfg_dwt_ms;
    pending_cfg_valid = false;
    pending_cfg_preview = false;

    do_test = pending_test_valid;
    t_kind = pending_test_kind;
    t_int = pending_test_intensity;
    pending_test_valid = false;

    do_trig = pending_trig_valid;
    trig_len = pending_trig_len;
    if (do_trig && trig_len <= sizeof(trig))
        memcpy(trig, pending_trig_buf, trig_len);
    pending_trig_valid = false;
    spin_unlock(&mtp_cfg_lock);

    if (do_ptp)
        mtp_bringup_set_ptp_mode(&mb, ptp_en);
    if (do_cfg)
        mtp_bringup_apply_config(&mb, c_flags, c_haptic, c_dwt, cfg_prev);
    if (do_test)
        mtp_bringup_haptic_test(&mb, t_kind, t_int);
    if (do_trig)
        mtp_bringup_manual_trigger(&mb, trig, trig_len);
}

static void try_flush_pending(void)
{
    if (!hv_mtp_t8152_live())
        return;
    if (!__atomic_test_and_set(&servicer, __ATOMIC_ACQUIRE)) {
        flush_pending_cfg();
        __atomic_clear(&servicer, __ATOMIC_RELEASE);
    }
}

void hv_mtp_t8152_set_ptp_mode(bool enabled)
{
    spin_lock(&mtp_cfg_lock);
    pending_ptp_mode = enabled;
    pending_ptp_valid = true;
    spin_unlock(&mtp_cfg_lock);
    try_flush_pending();
}

void hv_mtp_t8152_apply_config(u32 cfg_flags, u32 cfg_haptic, u32 cfg_dwt_ms, bool preview)
{
    spin_lock(&mtp_cfg_lock);
    pending_cfg_flags = cfg_flags;
    pending_cfg_haptic = cfg_haptic;
    pending_cfg_dwt_ms = cfg_dwt_ms;
    if (preview)
        pending_cfg_preview = true;
    pending_cfg_valid = true;
    spin_unlock(&mtp_cfg_lock);
    try_flush_pending();
}

void hv_mtp_t8152_haptic_test(u8 kind, u8 intensity)
{
    spin_lock(&mtp_cfg_lock);
    pending_test_kind = kind;
    pending_test_intensity = intensity;
    pending_test_valid = true;
    spin_unlock(&mtp_cfg_lock);
    try_flush_pending();
}

void hv_mtp_t8152_manual_trigger(const u8 *report, u16 len)
{
    if (!report || len > sizeof(pending_trig_buf))
        return;
    spin_lock(&mtp_cfg_lock);
    memcpy(pending_trig_buf, report, len);
    pending_trig_len = len;
    pending_trig_valid = true;
    spin_unlock(&mtp_cfg_lock);
    try_flush_pending();
}

void hv_mtp_t8152_restore_actuator(void)
{
    if (!hv_mtp_t8152_live())
        return;
    if (!__atomic_test_and_set(&servicer, __ATOMIC_ACQUIRE)) {
        mtp_bringup_restore_actuator(&mb);
        __atomic_clear(&servicer, __ATOMIC_RELEASE);
    }
}

bool hv_mtp_t8152_live(void)
{
    return __atomic_load_n(&live, __ATOMIC_ACQUIRE);
}

static void service(void)
{
    u64 t0 = ticks();
    flush_pending_cfg();
    int rc = mtp_bringup_poll(&mb, 32);
    flush_pending_cfg();
    u64 dt = (ticks() - t0) / freq_mhz;
    if (dt > poll_max_us)
        poll_max_us = dt;
    polls++;
    if (rc < 0)
        __atomic_store_n(&live, false, __ATOMIC_RELEASE);
    else
        last_frames += (u64)rc;
}

void hv_mtp_t8152_poll(void)
{
    if (!hv_mtp_t8152_live() || __atomic_test_and_set(&servicer, __ATOMIC_ACQUIRE))
        return;
    u64 t = ticks();
    if (t >= next_poll) {
        next_poll = t + MTP_POLL_US * freq_mhz;
        service();
    }
    __atomic_clear(&servicer, __ATOMIC_RELEASE);
}

s64 hv_mtp_t8152_probe(u32 ms)
{
    if (!hv_mtp_t8152_live())
        return -1;
    if (ms > MTP_PROBE_MAX_MS)
        ms = MTP_PROBE_MAX_MS;
    u64 before = mb.frames, end = ticks() + (u64)ms * 1000 * freq_mhz;
    probing = true;
    log_budget = MTP_LOG_PER_S;
    log_window = ticks();
    while (ticks() < end && hv_mtp_t8152_live()) {
        if (__atomic_test_and_set(&servicer, __ATOMIC_ACQUIRE))
            continue;
        service();
        __atomic_clear(&servicer, __ATOMIC_RELEASE);
        udelay(MTP_POLL_US);
    }
    probing = false;
    hv_mtp_t8152_report();
    return hv_mtp_t8152_live() ? (s64)(mb.frames - before) : -1;
}

u64 hv_mtp_t8152_status(u32 index)
{
    struct rtkit_notification_counts n = {0};
    switch (index) {
        case 23:
            return mb.state;
        case 24:
            return (u64)mb.reason | (u64)mb.tp_reason << 8 | (u64)mb.tp_step << 16;
        case 25:
            return (u64)mb.kbd_reports | (u64)mb.kbd_bad << 32;
        case 26:
            return (u64)mb.tp_frames | (u64)mb.tp_bad << 32;
        case 27:
            if (rtk)
                rtkit_get_notification_counts(rtk, &n);
            return (n.app & 0xffffffff) | (u64)(mb.doorbells) << 32;
        case 28:
            return poll_max_us;
        case 29:
            return (u64)mb.csum_errors | (u64)mb.ring_errors << 16 | (u64)mb.oversize << 32 |
                   (u64)mb.parse_errors << 48;
        case 30:
            return (u64)smc_pcio_writes | (u64)smc_pcio_failed << 16;
        case 31:
            return mb.gpio_refused;
        default:
            return ~0ull;
    }
}

void hv_mtp_t8152_report(void)
{
    if (!attached)
        return;
    bool latched = (mb.state & MTP_ST_FAILED) && mb.reason >= MTP_E_RTKIT_FAILED;
    u32 bad = mb.kbd_bad + mb.tp_bad + mb.csum_errors + mb.parse_errors + mb.ring_errors;
    if (mb.kbd_reports == reported_kbd && mb.tp_frames == reported_tp && bad == reported_bad &&
        latched == reported_latch && !probing)
        return;
    reported_kbd = mb.kbd_reports;
    reported_tp = mb.tp_frames;
    reported_bad = bad;
    reported_latch = latched;
    struct rtkit_notification_counts n = {0};
    if (rtk)
        rtkit_get_notification_counts(rtk, &n);
    printf("HV: input: mtp kbd %u tp %u (reports %u taps %u (silent %u) clicks %u detents %u "
           "stale %u lifts %u) bad %u (csum %u ring %u tp %u) frames %u gpio %u doorbells owed "
           "%u; svc max %lu us polls %lu; rtk app %lu oslog %lu presets replaced %lu%s\n",
           mb.kbd_reports, mb.tp_frames, mb.tp_reports, mb.tp.taps, mb.tp.silent_taps,
           mb.tp.clicks, mb.tp.detents, mb.tp.stale, mb.tp.lifts, bad, mb.csum_errors,
           mb.ring_errors, mb.tp_bad, mb.frames, mb.gpio_refused, mb.doorbells_owed, poll_max_us,
           polls, n.app, n.oslog_notifications, n.presets_replaced,
           latched ? "; LATCHED, keyboard and trackpad released" : "");
}

void hv_mtp_t8152_fatal_report(void)
{
    if (!session_used)
        return;
    printf("HV: fatal: input: MTP state 0x%x reason %u live %d; kbd %u bad %u csum %u ring %u "
           "frames %u; svc max %lu us, polls %lu; area 0x%lx (stream 4 DMA, never guest RAM)\n",
           mb.state, mb.reason, (int)live, mb.kbd_reports, mb.kbd_bad, mb.csum_errors,
           mb.ring_errors, mb.frames, poll_max_us, polls, area_pa);
    printf("HV: fatal: input: trackpad live %d reason %u step %u frames %u bad %u; SMC pcIO "
           "writes %u failed %u\n",
           (int)mb.tp_live, mb.tp_reason, mb.tp_step, mb.tp_frames, mb.tp_bad, smc_pcio_writes,
           smc_pcio_failed);
}

/* ---- Unified 4-tier J804 direct SCM-over-RTKit handoff (ACPI\NTAS0050) ----------------- */

#define MTP_UNIFIED_AREA_PA    0x10020000000ULL
#define MTP_UNIFIED_MBOX_PAGE  0x314710000ULL
#define MTP_UNIFIED_MBOX_SIZE  0x4000ULL

static bool unified_ready;
static bool unified_failed;
static bool unified_stopped;

static bool unified_overlaps(u64 a, u64 alen, u64 b, u64 blen)
{
    return alen && blen && a < b + blen && b < a + alen;
}

static bool unified_area_valid(u64 base)
{
    u64 end = base + MTP_AREA_SIZE;
    if (cur_boot_args.mem_size < MTP_AREA_SIZE ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size ||
        base < cur_boot_args.phys_base ||
        end > cur_boot_args.phys_base + cur_boot_args.mem_size ||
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
     * Expose ONLY the TX/RX/WAKE rings and the 1 MiB FW staging window to Windows
     * AppleMtpHid.sys; keep dart-sbr stream-4 page tables (+0x10000) and the RTKit
     * buffer pool (+0x504000) unmapped from stage 2.
     */
    if (hv_t8152_allow(tx_pa, tx_pa, MTP_RING_BYTES, false, "MTP SCM TX ring") < 0 ||
        hv_map_hw(tx_pa, tx_pa, MTP_RING_BYTES) < 0 ||
        hv_t8152_allow(rx_pa, rx_pa, MTP_RING_BYTES, false, "MTP SCM RX ring") < 0 ||
        hv_map_hw(rx_pa, rx_pa, MTP_RING_BYTES) < 0 ||
        hv_t8152_allow(wake_pa, wake_pa, MTP_WAKE_BYTES, false, "MTP SCM wake ring") < 0 ||
        hv_map_hw(wake_pa, wake_pa, MTP_WAKE_BYTES) < 0 ||
        hv_t8152_allow(MTP_UNIFIED_FW_DVA, fw_pa, MTP_UNIFIED_FW_SIZE, false,
                       "MTP SCM FW staging") < 0 ||
        hv_map_hw(MTP_UNIFIED_FW_DVA, fw_pa, MTP_UNIFIED_FW_SIZE) < 0)
        return false;

    /* Carve and map the ASCWrap-v8 mailbox page once guest RAM is bound (before verify). */
    u64 ram_base_tmp = 0, ram_size_tmp = 0;
    if (hv_t8152_guest_ram(&ram_base_tmp, &ram_size_tmp)) {
        if (hv_t8152_unified_mmio_allow(MTP_UNIFIED_MBOX_PAGE, MTP_UNIFIED_MBOX_SIZE,
                                        "MTP ASCWrap-v8 mailbox") < 0)
            return false;
    }

    printf("mtp-handoff: J804 unified SCM stage2 tx=0x%lx rx=0x%lx wake=0x%lx fw=0x%lx->0x%lx\n",
           (unsigned long)tx_pa, (unsigned long)rx_pa, (unsigned long)wake_pa,
           (unsigned long)MTP_UNIFIED_FW_DVA, (unsigned long)fw_pa);
    return true;
}

bool hv_mtp_t8152_unified_prepare(void)
{
    if (session_used) {
        printf("mtp-handoff: J804 unified MTP prepare refused: once per session\n");
        return false;
    }
    session_used = true;
    freq_mhz = mrs(CNTFRQ_EL0) / 1000000;
    if (!freq_mhz)
        freq_mhz = 24;

    if (!identity() || !unified_area_valid(MTP_UNIFIED_AREA_PA)) {
        printf("mtp-handoff: J804 unified identity or 8 MiB carveout check failed\n");
        __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
        return false;
    }

    area_pa = MTP_UNIFIED_AREA_PA;
    asc = asc_init("/arm-io/mtp");
    if (!asc || !prepare_area()) {
        printf("mtp-handoff: J804 unified ASC init or Normal-NC ring setup failed\n");
        __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
        return false;
    }

    /* Zero and clean the 1 MiB FW staging / telemetry window before mapping into SID 4. */
    memset((void *)(area_pa + MTP_AREA_FW), 0, MTP_UNIFIED_FW_SIZE);
    dc_cvac_range((void *)(area_pa + MTP_AREA_FW), MTP_UNIFIED_FW_SIZE);
    sysop("dsb sy");

    int rc = mtp_bringup_handoff_scm(&mb, &ops, area_pa, (void *)area_pa);
    if (rc != MTP_E_NONE) {
        printf("mtp-handoff: J804 unified SCM bring-up failed (state=0x%x reason=%u)\n",
               mb.state, mb.reason);
        __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
        return false;
    }

    __atomic_store_n(&unified_ready, true, __ATOMIC_RELEASE);
    if (!hv_mtp_t8152_unified_map_guest()) {
        __atomic_store_n(&unified_ready, false, __ATOMIC_RELEASE);
        __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
        return false;
    }

    printf("mtp-handoff: J804 unified SCM-over-RTKit ready (tx=0x%lx rx=0x%lx wake=0x%lx fw=0x%lx)\n",
           (unsigned long)mb.tx_dva, (unsigned long)mb.rx_dva, (unsigned long)mb.wake_dva,
           (unsigned long)mb.fw_dva);
    return true;
}

bool hv_mtp_t8152_unified_stop(void)
{
    if (!__atomic_load_n(&unified_ready, __ATOMIC_ACQUIRE) && !unified_stopped)
        return !__atomic_load_n(&unified_failed, __ATOMIC_ACQUIRE);
    __atomic_store_n(&unified_ready, false, __ATOMIC_RELEASE);
    if (unified_stopped)
        return !__atomic_load_n(&unified_failed, __ATOMIC_ACQUIRE);
    if (asc) {
        int before = exc_count;
        enum exc_guard_t saved = exc_guard;
        exc_guard = GUARD_MARK | GUARD_SILENT;
        asc_cpu_stop(asc);
        sysop("dsb sy");
        exc_guard = saved;
        if (exc_count != before || asc_cpu_running(asc))
            __atomic_store_n(&unified_failed, true, __ATOMIC_RELEASE);
    }
    unified_stopped = true;
    return !__atomic_load_n(&unified_failed, __ATOMIC_ACQUIRE);
}

void hv_mtp_t8152_unified_poll(void)
{
    /*
     * Windows AppleMtpHid.sys owns the ASCWrap-v8 mailbox (0x314710080) and live
     * SCM rings exclusively once handed off; Aura must not race on the mailbox FIFO.
     */
}

bool hv_mtp_t8152_unified_failed(void)
{
    return __atomic_load_n(&unified_failed, __ATOMIC_ACQUIRE);
}
