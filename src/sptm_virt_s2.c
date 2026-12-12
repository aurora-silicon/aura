/* SPDX-License-Identifier: MIT */

/*
 * The stage 2 aura gives the OS at virtual EL2 under the virtualized SPTM: an identity map of the
 * CPU's whole PA range up to 2 TiB (all MMIO and DRAM; 2 TiB on T8140, 64 GiB where
 * ID_AA64MMFR0_EL1.PARange is 36 bits) with a few pages trapped. uart0 becomes aura's vuart
 * (XNU's console is moved there in the ADT, so its serial stack never binds the DockChannel that
 * carries the proxy), the SoC watchdogs are guarded so XNU cannot reset the Mac, and aura's own
 * memory is unmapped so a stray guest access stops in aura. SPTM's own bring-up runs without it:
 * each core arms it at its GEXIT into XNU.
 */

#include "sptm_virt.h"
#include "adt.h"
#include "cpu_regs.h"
#include "exception.h"
#include "hv.h"
#include "iodev.h"
#include "mcc.h"
#include "memory.h"
#include "nv2.h"
#include "smp.h"
#include "sptm_virt_priv.h"
#include "string.h"
#include "uartproxy.h"
#include "utils.h"
#include "xnuboot.h"

static u64 sptm_s2_sum;
static u32 sptm_s2_tables;
static bool sptm_s2_ready;

#ifdef AURACTL
/* auractl changes the tree with the guest running (sptm_virt_ctl.c). That change, with the new
 * reference taken, and each core's check at its XNU entry run one at a time. */
static spinlock_t sptm_s2_ref_lock = SPINLOCK_INIT;

AURA_XTEXT void sptm_virt_s2_ctl_begin(void)
{
    spin_lock(&sptm_s2_ref_lock);
}

AURA_XTEXT void sptm_virt_s2_ctl_end(bool changed)
{
    if (changed && sptm_s2_ready)
        sptm_s2_sum = hv_pt_checksum(&sptm_s2_tables);
    spin_unlock(&sptm_s2_ref_lock);
}
#endif

/* A guest MMIO access, performed for real at its width. */
void sptm_virt_mmio_rw(u64 addr, u64 *val, bool write, int width)
{
    if (write) {
        switch (width) {
            case 3:
                write64(addr, *val);
                break;
            case 2:
                write32(addr, *val);
                break;
            case 1:
                write16(addr, *val);
                break;
            default:
                write8(addr, *val);
                break;
        }
    } else {
        switch (width) {
            case 3:
                *val = read64(addr);
                break;
            case 2:
                *val = read32(addr);
                break;
            case 1:
                *val = read16(addr);
                break;
            default:
                *val = read8(addr);
                break;
        }
    }
}

/*
 * CTRR-class range registers refuse a block translation whose output overlaps their range: the
 * walk takes an address-size fault although the block descriptor is valid. On T8140 the firmware's
 * secondary-RO range and the CTRR A/B ranges do this, so every block over one is mapped with L3
 * pages.
 */
static void sptm_s2_split_range(const char *what, u64 lo, u64 hi)
{
    const u64 blk = 1UL << 25; /* 32 MiB L2 block at 16K granule */

    if (hi <= lo)
        return;
    for (u64 b = lo & ~(blk - 1); b < hi; b += blk)
        hv_pt_split_block(b);
    printf("SPTM-virt[s2]: %s 0x%lx..0x%lx: blocks 0x%lx..0x%lx mapped with L3 pages\n", what, lo,
           hi, lo & ~(blk - 1), (hi + blk - 1) & ~(blk - 1));
}

static void sptm_virt_s2_split_ctrr_blocks(void)
{
    u64 lower = SAFE_MRS("s3_0_c11_c0_0"), upper = SAFE_MRS("s3_0_c11_c0_1");
    if (lower != SAFE_MRS_FAILED && upper != SAFE_MRS_FAILED && upper >= lower && lower)
        sptm_s2_split_range("M4 secondary-RO", lower, upper + 0x1000);
    /* CTRR A/B, EL2 and EL1 copies; the upper bound includes its last page */
    const struct {
        const char *name;
        u64 lo, hi;
    } r[] = {
        {"CTRR A (EL2)", SAFE_MRS("s3_4_c15_c11_0"), SAFE_MRS("s3_4_c15_c11_1")},
        {"CTRR B (EL2)", SAFE_MRS("s3_4_c15_c11_2"), SAFE_MRS("s3_4_c15_c11_3")},
        {"CTRR A (EL1)", SAFE_MRS("s3_4_c15_c9_0"), SAFE_MRS("s3_4_c15_c9_1")},
        {"CTRR B (EL1)", SAFE_MRS("s3_4_c15_c9_2"), SAFE_MRS("s3_4_c15_c9_3")},
    };
    for (unsigned i = 0; i < ARRAY_SIZE(r); i++)
        if (r[i].lo && r[i].lo != SAFE_MRS_FAILED && r[i].hi != SAFE_MRS_FAILED &&
            r[i].hi >= r[i].lo)
            sptm_s2_split_range(r[i].name, r[i].lo, r[i].hi + 0x4000);
}

/* ---- reset guard: XNU can never reset the Mac --------------------------------------------
 * Every SoC watchdog page is trapped. Reads pass through. A write that would let a watchdog reset
 * the SoC is neutered (reset enable stripped, the secondary watchdog kept at 0, the node's other
 * registers never written) and logged. A restart (reset enabled with an alarm under ~1 s) parks
 * the core in aura's proxy instead, so a reset becomes a hypervisor event.
 */
#define RG_MAX         8
#define WDT_ALARM      0x14
#define WDT_CTL        0x1c
#define WDT_CTL_RESET  BIT(2)
#define WDT2_CTL       0x2c /* the third timer: macOS's sleep-time reconfig watchdog */
#define WDT2_CTL_EN    BIT(0)
#define WDT_RESTART_TK 24000000 /* an alarm under ~1 s at 24 MHz is a restart */

static struct {
    u64 base;
    const char *what;
} rg_pages[RG_MAX];
static int rg_n;
static u64 rg_wdt, rg_wdt2, rg_xwdt; /* primary, secondary register, exclave watchdog */
static u64 rg_extra[4];              /* the wdt node's other single registers */
static u32 rg_alarm_shadow[2];
static bool rg_xwdt_seeded;  /* the exclave watchdog's ALARM is read at the guest's first access */
static bool rg_extra_passed; /* the wdt node's single registers are written while XNU starts */
static u32 rg_events;

/* Set while macOS sleeps in go mode: the guard records but changes nothing, so macOS programs its
 * sleep-time watchdog exactly as natively. A restart is still caught. */
volatile bool sptm_virt_rg_passthrough;

static void sptm_virt_rg_report(struct exc_info *ctx, const char *what, u64 addr, u64 val,
                                bool park)
{
    printf("SPTM-virt[rst c%d]: %s: XNU write 0x%lx -> [0x%lx] at pc=0x%lx lr=0x%lx%s\n", smp_id(),
           what, val, addr, ctx->elr, ctx->regs[30],
           park ? " -- RESET REQUEST BLOCKED, parking this CPU" : " (blocked, continuing)");
    if (!park)
        return;
    printf("SPTM-virt[rst]: x0=0x%lx x1=0x%lx x2=0x%lx x3=0x%lx x19=0x%lx x20=0x%lx x21=0x%lx "
           "x29=0x%lx spsr=0x%lx\n",
           ctx->regs[0], ctx->regs[1], ctx->regs[2], ctx->regs[3], ctx->regs[19], ctx->regs[20],
           ctx->regs[21], ctx->regs[29], ctx->spsr);
    printf("SPTM-virt[rst]: RESET TRAPPED (%s) on cpu%d at XNU pc 0x%lx: the Mac stays up; XNU's "
           "panic text is in the console above. aura is entering the proxy.\n",
           what, smp_id(), ctx->elr);
    sptm_virt_s2r_dump_tail(512); /* the power-management accesses that led here */
    iodev_console_flush();
    struct uartproxy_msg_start start = {
        .reason = START_HV,
        .code = 0x52535421, /* 'RST!' */
        .info = ctx,
    };
    uartproxy_run(&start);
    while (1)
        sysop("wfe");
}

static bool sptm_virt_rg_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    u64 a = addr & ~3UL;

    /* Not at setup: where the exclaves own it, an EL2 read of that page takes an SError, and the
     * guest never touches it. */
    if (rg_xwdt && !rg_xwdt_seeded && (a & ~0x3fffUL) == rg_xwdt) {
        rg_alarm_shadow[1] = read32(rg_xwdt + WDT_ALARM);
        rg_xwdt_seeded = true;
    }
    /* Who touches the exclave watchdog page at all (the exclave's own driver, or XNU)? */
    static u32 xlog;
    if (rg_xwdt && (a & ~0x3fffUL) == rg_xwdt && xlog++ < 24)
        printf("SPTM-virt[rst c%d]: xwdt %s +0x%lx%s0x%lx pc 0x%lx%s\n", smp_id(),
               write ? "wr" : "rd", a - rg_xwdt, write ? " <- " : " ", write ? *val : 0, ctx->elr,
               sptm_virt_in_cl4() ? " (cL4)" : "");
    sptm_virt_s2r_note(ctx, addr, write ? *val : 0, write, width);
    if (write && rg_wdt && (a == rg_wdt || a == rg_wdt + 0x10))
        sptm_virt_s2r_early_release();
    if (sptm_virt_rg_passthrough) {
        for (int w = 0; write && width == 2 && w < 2; w++) {
            u64 base = w ? rg_xwdt : rg_wdt;
            if (!base)
                continue;
            if (a == base + WDT_ALARM)
                rg_alarm_shadow[w] = *val;
            if (a == base + WDT_CTL && (*val & WDT_CTL_RESET) &&
                rg_alarm_shadow[w] < WDT_RESTART_TK) {
                sptm_virt_rg_report(ctx, w ? "exclave watchdog CTL" : "SoC watchdog CTL", addr,
                                    *val, true);
                return true;
            }
            if (a == base + WDT2_CTL && !(*val & WDT2_CTL_EN))
                sptm_virt_s2r_wd_stopped();
        }
        sptm_virt_mmio_rw(addr, val, write, width);
        return true;
    }
    if (!write) {
        sptm_virt_mmio_rw(addr, val, false, width);
        if (width == 2 && (a == rg_wdt + WDT_ALARM || a == rg_xwdt + WDT_ALARM))
            *val = rg_alarm_shadow[a == rg_xwdt + WDT_ALARM];
        return true;
    }
    u64 v = *val;
    bool log = rg_events++ < 64;
    sptm_virt_gpu_deadline(ctx);
    for (int w = 0; w < 2; w++) {
        u64 base = w ? rg_xwdt : rg_wdt;
        if (!base || a < base || a >= base + 0x4000)
            continue;
        if (a == base + WDT_ALARM && width == 2) { /* keep XNU's value, never arm short */
            rg_alarm_shadow[w] = v;
            if (log)
                printf("SPTM-virt[rst]: %s ALARM <- 0x%lx (pc 0x%lx)\n", w ? "xwdt" : "wdt", v,
                       ctx->elr);
            return true;
        }
        if (a == base + WDT_CTL) {
            if (v & WDT_CTL_RESET)
                sptm_virt_rg_report(ctx, w ? "exclave watchdog CTL" : "SoC watchdog CTL", addr, v,
                                    rg_alarm_shadow[w] < WDT_RESTART_TK);
            write32(a, v & ~WDT_CTL_RESET);
            return true;
        }
        if (log)
            printf("SPTM-virt[rst]: %s +0x%lx <- 0x%lx (pc 0x%lx, passed)\n", w ? "xwdt" : "wdt",
                   a - base, v, ctx->elr);
        if (width == 3)
            write64(addr, v);
        else
            write32(a, v);
        return true;
    }
    if (rg_wdt2 && a == rg_wdt2) {
        if (v)
            sptm_virt_rg_report(ctx, "secondary watchdog", addr, v, true);
        write32(a, 0);
        return true;
    }
    for (int i = 0; i < 4; i++) {
        if (rg_extra[i] && a == rg_extra[i]) {
            /* With a version-2 watchdog XNU writes these only on its way down, so the first
             * attempt stops it. With version 3 it writes one while IOKit starts, so they are
             * logged and performed and only the CTL paths above stop a reset. */
            if (rg_extra_passed) {
                if (log)
                    printf("SPTM-virt[rst]: watchdog-node register 0x%lx <- 0x%lx (pc 0x%lx, "
                           "passed)\n",
                           addr, v, ctx->elr);
                sptm_virt_mmio_rw(addr, val, true, width);
            } else {
                sptm_virt_rg_report(ctx, "watchdog-node register", addr, v, v != 0);
            }
            return true;
        }
    }
    if (log)
        printf("SPTM-virt[rst]: other write 0x%lx -> [0x%lx] (pc 0x%lx, passed)\n", v, addr,
               ctx->elr);
    sptm_virt_mmio_rw(addr, val, true, width);
    return true;
}

/* Stop mode: XNU armed its 5 s reconfig watchdog for the sleep, and the stop takes longer. */
void sptm_virt_rg_stop_wd2(void)
{
    if (rg_wdt)
        write32(rg_wdt + WDT2_CTL, 0);
}

/* A stop after native-watchdog (go) sleeps: neither SoC watchdog may reset the held machine. */
void sptm_virt_rg_disarm(void)
{
    sptm_virt_rg_passthrough = false;
    if (rg_wdt) {
        write32(rg_wdt + WDT_CTL, read32(rg_wdt + WDT_CTL) & ~WDT_CTL_RESET);
        write32(rg_wdt + WDT2_CTL, 0);
    }
}

bool sptm_virt_rg_owns(u64 page)
{
    for (int i = 0; i < rg_n; i++)
        if (rg_pages[i].base == page)
            return true;
    return false;
}

static void sptm_virt_rg_page(u64 pa, const char *what)
{
    u64 page = pa & ~0x3fffUL;

    if (sptm_virt_rg_owns(page) || rg_n >= RG_MAX)
        return;
    rg_pages[rg_n].base = page;
    rg_pages[rg_n].what = what;
    rg_n++;
    hv_map_hook(page, sptm_virt_rg_hook, 0x4000);
}

/* AURA_RG_XWDT=0: leave the exclave watchdog's page (hib-exclave-watchdog, also eic's
 * mmio-wd-e) unhooked, to the exclaves that own it. */
u32 sptm_virt_rg_xwdt = 1;

static void sptm_virt_reset_guard_setup(void)
{
    int path[8];
    u64 pa, sz;
    int node = adt_path_offset_trace(adt, "/arm-io/wdt", path);

    if (node >= 0) {
        u32 version = 0;
        rg_extra_passed = ADT_GETPROP(adt, node, "wdt-version", &version) >= 0 && version >= 3;
        for (int i = 0; i < 5; i++) {
            if (adt_get_reg(adt, path, "reg", i, &pa, &sz) < 0)
                break;
            if (i == 0)
                rg_wdt = pa;
            else if (i == 1)
                rg_extra[0] = pa;
            else if (i == 2)
                rg_wdt2 = pa;
            else
                rg_extra[i - 2] = pa;
            sptm_virt_rg_page(pa, "wdt");
        }
        rg_alarm_shadow[0] = rg_wdt ? read32(rg_wdt + WDT_ALARM) : 0;
    }
    node = adt_path_offset_trace(adt, "/arm-io/hib-exclave-watchdog", path);
    if (sptm_virt_rg_xwdt && node >= 0 && adt_get_reg(adt, path, "reg", 0, &pa, &sz) >= 0) {
        rg_xwdt = pa;
        sptm_virt_rg_page(pa, "hib-exclave-watchdog");
    }
    printf("SPTM-virt[rst]: reset guard on %d pages (wdt 0x%lx, 2nd 0x%lx, "
           "extra 0x%lx/0x%lx/0x%lx, exclave wdt 0x%lx); XNU cannot reset the SoC through them\n",
           rg_n, rg_wdt, rg_wdt2, rg_extra[0], rg_extra[1], rg_extra[2], rg_xwdt);
}

/* ---- the memory controller's planes, watched -----------------------------------------------
 * aura's image loses its writes once the guest runs: data goes back to what DRAM held at one
 * moment and stays there, as if the memory controller stopped taking writes to it. The AMCC's
 * range registers (TZ carveouts, read-only regions) are where that would be set. Print what the
 * planes hold before the guest runs, and every write the guest makes to them.
 */
/*
 * The three range locks SPTM sets ~1 s into XNU (plane +0xacc/+0xadc/+0xaec, 0x1 on every plane).
 * iBoot left the ranges behind them (+0xaa8..+0xabc, 16 KiB pages) programmed for the image it
 * booted -- stage 1, where aura now runs -- and once they are locked the memory controller stops
 * taking aura's writes: its data falls back to what DRAM held at the lock and stays there. With
 * sptm_virt_amcc_nolock (AURA_AMCC_NOLOCK) the locks are shadowed: the guest reads back what it
 * wrote, the hardware keeps them open. On by default; AURA_AMCC_NOLOCK=0 lets SPTM lock them.
 */
u32 sptm_virt_amcc_nolock = 1;
static u64 amcc_lock_shadow[640][2]; /* {pa, value} */

/*
 * Where stock SPTM finds the AMCC protection registers: /chosen/lock-regs/amcc. Its properties
 * give the apertures (aperture-phys-addr, -count, -size), the planes behind each (plane-count,
 * plane-stride), an optional cache status the guest polls (cache-status-reg-*), and one child per
 * protection bank whose *-reg-offset properties name the bank's registers within a plane.
 * Stage 1 has already protected its own image in the real AMCC when the volatile guest starts,
 * while SPTM requires an unlocked bank for the image it boots: the guest gets a zero-initialized
 * shadow of exactly the described bank registers, and the host's bounds and locks stay intact.
 * A missing or malformed node, or one that disagrees with the MCC driver's planes, is refused
 * before any page is hooked.
 */
#define AMCC_LR_MAX_APERTURES 8
#define AMCC_LR_MAX_BANKS     4
#define AMCC_LR_BANK_REGS     5
#define AMCC_LR_PAGE          0x4000UL

struct amcc_lockregs {
    u32 napertures, nplanes, nbanks;
    u64 aperture[AMCC_LR_MAX_APERTURES];
    u64 aperture_size, plane_stride;
    u32 bank_reg[AMCC_LR_MAX_BANKS][AMCC_LR_BANK_REGS];
    bool has_cache_status;
    u32 cache_status, cache_status_mask, cache_status_value;
};
static struct amcc_lockregs amcc_lr;
static bool amcc_lr_ready;

static const char *const amcc_lr_bank_props[AMCC_LR_BANK_REGS] = {
    "lower-limit-reg-offset", "upper-limit-reg-offset",   "enable-reg-offset",
    "lock-reg-offset",        "write-disable-reg-offset",
};

/* A 32-bit value, stored as a 4- or 8-byte property (as mcc_get_count() reads them). */
static bool amcc_lr_u32(int node, const char *name, u32 *out)
{
    u32 len = 0;
    u64 wide;
    const void *p = adt_getprop(adt, node, name, &len);
    if (p && len == sizeof(u32)) {
        memcpy(out, p, sizeof(u32));
        return true;
    }
    if (!p || len != sizeof(u64))
        return false;
    memcpy(&wide, p, sizeof(wide));
    if (wide > UINT32_MAX)
        return false;
    *out = wide;
    return true;
}

/* A register the guest may reach through a hooked plane page: word-aligned, inside the page. */
static bool amcc_lr_reg_ok(u32 off)
{
    return !(off & 3) && off < AMCC_LR_PAGE;
}

static bool amcc_lockregs_parse(struct amcc_lockregs *lr)
{
    int node = adt_path_offset(adt, "/chosen/lock-regs/amcc"), bank;
    u32 len = 0, count, size, stride, has;
    const void *ap;

    memset(lr, 0, sizeof(*lr));
    if (node < 0) {
        printf("SPTM-virt[amcc]: no /chosen/lock-regs/amcc; not admitted\n");
        return false;
    }
    ap = adt_getprop(adt, node, "aperture-phys-addr", &len);
    if (!ap || !len || len % sizeof(u64) || len / sizeof(u64) > AMCC_LR_MAX_APERTURES ||
        !amcc_lr_u32(node, "aperture-count", &count) || count != len / sizeof(u64) ||
        !amcc_lr_u32(node, "aperture-size", &size) ||
        !amcc_lr_u32(node, "plane-count", &lr->nplanes) ||
        !amcc_lr_u32(node, "plane-stride", &stride) || !lr->nplanes || !stride ||
        (stride % AMCC_LR_PAGE) || (size % AMCC_LR_PAGE) ||
        (u64)(lr->nplanes - 1) * stride + AMCC_LR_PAGE > size)
        goto malformed;
    lr->napertures = count;
    lr->aperture_size = size;
    lr->plane_stride = stride;
    memcpy(lr->aperture, ap, len);
    for (u32 i = 0; i < lr->napertures; i++)
        if (!lr->aperture[i] || (lr->aperture[i] % AMCC_LR_PAGE))
            goto malformed;

    /* The cache status is all three properties or none. */
    has = !!adt_getprop(adt, node, "cache-status-reg-offset", NULL) +
          !!adt_getprop(adt, node, "cache-status-reg-mask", NULL) +
          !!adt_getprop(adt, node, "cache-status-reg-value", NULL);
    if (has == 3) {
        if (!amcc_lr_u32(node, "cache-status-reg-offset", &lr->cache_status) ||
            !amcc_lr_u32(node, "cache-status-reg-mask", &lr->cache_status_mask) ||
            !amcc_lr_u32(node, "cache-status-reg-value", &lr->cache_status_value) ||
            !amcc_lr_reg_ok(lr->cache_status) || (lr->cache_status_value & ~lr->cache_status_mask))
            goto malformed;
        lr->has_cache_status = true;
    } else if (has) {
        goto malformed;
    }

    /* Every populated child is a bank naming all of its registers; empty sibling children
     * (no *-reg-offset properties) are skipped, while partial banks are refused. */
    bank = node;
    ADT_FOREACH_CHILD(adt, bank)
    {
        u32 bank_has = 0;
        for (int r = 0; r < AMCC_LR_BANK_REGS; r++)
            bank_has += !!adt_getprop(adt, bank, amcc_lr_bank_props[r], NULL);
        if (!bank_has)
            continue;
        if (bank_has != AMCC_LR_BANK_REGS || lr->nbanks == AMCC_LR_MAX_BANKS)
            goto malformed;
        for (int r = 0; r < AMCC_LR_BANK_REGS; r++) {
            u32 off;
            if (!amcc_lr_u32(bank, amcc_lr_bank_props[r], &off) || !amcc_lr_reg_ok(off) ||
                (lr->has_cache_status && off == lr->cache_status))
                goto malformed;
            for (u32 b = 0; b <= lr->nbanks; b++)
                for (int q = 0; q < (b == lr->nbanks ? r : AMCC_LR_BANK_REGS); q++)
                    if (lr->bank_reg[b][q] == off)
                        goto malformed;
            lr->bank_reg[lr->nbanks][r] = off;
        }
        lr->nbanks++;
    }
    if (!lr->nbanks || (u64)lr->napertures * lr->nplanes * lr->nbanks * AMCC_LR_BANK_REGS >
                           ARRAY_SIZE(amcc_lock_shadow))
        goto malformed;

    /* The memory controller aura drives must be the one the node describes. */
    for (u32 i = 0; i < lr->napertures; i++) {
        u64 base, pstride;
        int planes;
        if (mcc_plane_info(i, &base, &pstride, &planes) < 0 || base != lr->aperture[i] ||
            pstride != lr->plane_stride || planes < 0 || (u32)planes != lr->nplanes) {
            printf("SPTM-virt[amcc]: lock-regs aperture %u disagrees with the MCC planes; "
                   "not admitted\n",
                   i);
            return false;
        }
    }
    {
        u64 base, pstride;
        int planes;
        if (mcc_plane_info(lr->napertures, &base, &pstride, &planes) >= 0) {
            printf("SPTM-virt[amcc]: MCC has more instances than lock-regs apertures; "
                   "not admitted\n");
            return false;
        }
    }
    return true;

malformed:
    printf("SPTM-virt[amcc]: malformed /chosen/lock-regs/amcc; not admitted\n");
    return false;
}

static bool amcc_shadow_rw(u64 addr, u64 *val, bool write)
{
    for (unsigned i = 0; i < ARRAY_SIZE(amcc_lock_shadow); i++) {
        if (amcc_lock_shadow[i][0] == addr || !amcc_lock_shadow[i][0]) {
            if (write) {
                amcc_lock_shadow[i][0] = addr;
                amcc_lock_shadow[i][1] = *val;
                return true;
            }
            if (amcc_lock_shadow[i][0] == addr)
                *val = amcc_lock_shadow[i][1];
            else {
                amcc_lock_shadow[i][0] = addr;
                amcc_lock_shadow[i][1] = 0;
                *val = 0;
            }
            return true;
        }
    }
    return false;
}

static bool amcc_lr_is_shadow(u64 addr)
{
    u32 off = addr & (AMCC_LR_PAGE - 1);
    for (u32 b = 0; b < amcc_lr.nbanks; b++)
        for (int r = 0; r < AMCC_LR_BANK_REGS; r++)
            if (amcc_lr.bank_reg[b][r] == off)
                return true;
    return false;
}

/* sptm_virt_amcc_nolock is a mask over the three locks: bit 0 +0xacc, bit 1 +0xadc, bit 2 +0xaec.
 * Only +0xacc covers aura (t124: shadowing it alone keeps aura's memory; the other two -- the
 * CTRR span low in DRAM, where the GPU firmware's text lives, and the range after stage 1 --
 * are locked by SPTM as on real hardware). */
static bool amcc_is_lock(u64 addr)
{
    u32 off = addr & 0x3ffff;
    int bit = off == 0xacc ? 0 : off == 0xadc ? 1 : off == 0xaec ? 2 : -1;
    return bit >= 0 && (sptm_virt_amcc_nolock & BIT(bit));
}

/* Does [addr, addr + size) overlap the 32-bit register at page offset reg? */
static bool amcc_overlaps(u64 addr, u64 size, u32 reg)
{
    u64 off = addr & (AMCC_LR_PAGE - 1);
    return off < (u64)reg + 4 && (u64)reg < off + size;
}

/*
 * The shadow and the cache-status fake only model 32-bit accesses. Any other width (byte,
 * halfword, 64-bit, pair) that touches one of those registers would reach the real AMCC lock,
 * limit, enable or write-disable registers, so it is refused and the guest takes the fault.
 */
static bool amcc_wide_touches_shadow(u64 addr, int width)
{
    u64 size = 1ULL << width;
    if (amcc_lr_ready) {
        for (u32 b = 0; b < amcc_lr.nbanks; b++)
            for (int r = 0; r < AMCC_LR_BANK_REGS; r++)
                if (amcc_overlaps(addr, size, amcc_lr.bank_reg[b][r]))
                    return true;
        return amcc_lr.has_cache_status && amcc_overlaps(addr, size, amcc_lr.cache_status);
    }
    if (!sptm_virt_amcc_nolock)
        return false;
    static const u32 lock_off[] = {0xacc, 0xadc, 0xaec};
    u64 off = addr & 0x3ffff;
    for (int bit = 0; bit < 3; bit++)
        if ((sptm_virt_amcc_nolock & BIT(bit)) && off < (u64)lock_off[bit] + 4 &&
            (u64)lock_off[bit] < off + size)
            return true;
    return false;
}

static bool amcc_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    static u32 logs;
    bool shadowed =
        amcc_lr_ready ? amcc_lr_is_shadow(addr) : sptm_virt_amcc_nolock && amcc_is_lock(addr);
    if (write && logs++ < 256)
        printf("SPTM-virt[amcc]: guest wrote 0x%lx -> 0x%lx (w%d) at pc 0x%lx%s\n", *val, addr,
               width, ctx->elr, shadowed ? " -- range lock shadowed" : "");
    if (width != 2 && amcc_wide_touches_shadow(addr, width)) {
        printf("SPTM-virt[amcc]: refused a %s of width %d at 0x%lx over a shadowed register "
               "(pc 0x%lx)\n",
               write ? "write" : "read", width, addr, ctx->elr);
        return false;
    }
    if (width == 2 && amcc_lr_ready) {
        if (amcc_lr_is_shadow(addr))
            return amcc_shadow_rw(addr, val, write);
        if (amcc_lr.has_cache_status && (addr & (AMCC_LR_PAGE - 1)) == amcc_lr.cache_status) {
            if (!write) {
                sptm_virt_mmio_rw(addr, val, false, width);
                *val = (*val & ~(u64)amcc_lr.cache_status_mask) | amcc_lr.cache_status_value;
            }
            return true;
        }
    }
    /* The plane-offset locks are T8142's; a lock-regs shadow covers only what the node names. */
    if (!amcc_lr_ready && sptm_virt_amcc_nolock && amcc_is_lock(addr) && width == 2)
        return amcc_shadow_rw(addr, val, write);
    sptm_virt_mmio_rw(addr, val, write, width);
    return true;
}

/*
 * T8142 keeps its own plane-offset shadow (amcc_is_lock above, AURA_AMCC_NOLOCK): its lock-regs
 * node has not been checked against those offsets on an M5. Every other chip uses the node.
 */
static bool amcc_uses_plane_offsets(void)
{
    return chip_id == T8142;
}

/*
 * aura has no MCC driver for some chips (T6050). Their AMCC stays unhooked, as before the
 * lock-regs shadow: there are no planes to check the node against, and nothing to hook.
 */
static bool amcc_undriven(void)
{
    u64 base, stride;
    int count;
    return mcc_plane_info(0, &base, &stride, &count) < 0;
}

bool sptm_virt_s2_admit(void)
{
    struct amcc_lockregs lr;
    return amcc_uses_plane_offsets() || amcc_undriven() || amcc_lockregs_parse(&lr);
}

static bool sptm_virt_amcc_watch_lockregs(void)
{
    if (!amcc_lockregs_parse(&amcc_lr))
        return false;

    memset(amcc_lock_shadow, 0, sizeof(amcc_lock_shadow));
    amcc_lr_ready = true;
    for (u32 i = 0; i < amcc_lr.napertures; i++) {
        for (u32 p = 0; p < amcc_lr.nplanes; p++) {
            u64 page = amcc_lr.aperture[i] + p * amcc_lr.plane_stride;
            if (hv_map_hook(page, amcc_hook, AMCC_LR_PAGE) < 0) {
                amcc_lr_ready = false;
                printf("SPTM-virt[amcc]: cannot hook aperture %u plane %u at 0x%lx\n", i, p, page);
                return false;
            }
        }
    }
    printf("SPTM-virt[amcc]: lock-regs bank%s shadowed: %u bank(s) on %u aperture(s) x %u "
           "plane(s); host protection unchanged\n",
           amcc_lr.nbanks == 1 ? "" : "s", amcc_lr.nbanks, amcc_lr.napertures, amcc_lr.nplanes);
    return true;
}

static void sptm_virt_amcc_watch(void)
{
    u64 base, stride;
    int count;
    if (!amcc_uses_plane_offsets()) {
        if (amcc_undriven()) {
            printf("SPTM-virt[amcc]: no MCC driver for this chip; AMCC left unhooked\n");
            return;
        }
        if (!sptm_virt_amcc_watch_lockregs())
            panic("SPTM-virt[amcc]: lock-regs shadow setup failed before guest entry\n");
        return;
    }
    /* The plane offsets above are T8142's. */
    if (mcc_plane_info(0, &base, &stride, &count) < 0) {
        printf("SPTM-virt[amcc]: no AMCC planes; not watched\n");
        return;
    }
    for (u32 off = 0xaa0; off < 0xaf0; off += 0x10) {
        u32 v[4];
        for (int k = 0; k < 4; k++)
            v[k] = read32(base + off + 4 * k);
        if (v[0] | v[1] | v[2] | v[3])
            printf("SPTM-virt[amcc]: plane0+0x%03x: %08x %08x %08x %08x\n", off, v[0], v[1], v[2],
                   v[3]);
    }
    for (int p = 0; p < count; p++) {
        u64 pb = (base + p * stride) & ~0x3fffUL;
        if (hv_map_hook(pb, amcc_hook, 0x4000) < 0)
            printf("SPTM-virt[amcc]: cannot hook plane %d at 0x%lx\n", p, pb);
    }
    printf("SPTM-virt[amcc]: %d planes at 0x%lx (stride 0x%lx) watched; aura's image is "
           "[%p, %p)\n",
           count, base, stride, _base, _end);
}

/* ---- aura's own memory is never the guest's ----------------------------------------------
 * The guest's stage 2 identity-maps all RAM, including aura's image (at stage 1's base, inside
 * SPTM's window as an SPTM-reserved region) and its carve-out. Unmap both, so a guest access stops
 * here and names who made it. A writer this does not catch is a DMA master, not a CPU.
 */
static u64 sptm_guard_lo[2], sptm_guard_hi[2];

static void sptm_virt_aura_guard_setup(void)
{
    struct sptm_virt_layout l;

    sptm_guard_lo[0] = ALIGN_DOWN((u64)_base, SZ_16K);
    sptm_guard_hi[0] = ALIGN_UP((u64)_end, SZ_16K);
    if (sptm_virt_layout(&l) == 0) {
        sptm_guard_lo[1] = l.aura_base;
        sptm_guard_hi[1] = l.aura_top;
    }
    for (int i = 0; i < 2; i++) {
        if (sptm_guard_hi[i] <= sptm_guard_lo[i])
            continue;
        int rc = hv_unmap(sptm_guard_lo[i], sptm_guard_hi[i] - sptm_guard_lo[i]);
        printf("SPTM-virt[guard]: aura %s [0x%lx, 0x%lx) unmapped from the guest%s\n",
               i ? "carve-out" : "image", sptm_guard_lo[i], sptm_guard_hi[i],
               rc ? " -- FAILED" : "");
    }
}

void sptm_virt_fill_ctx(struct exc_info *ctx, u64 *regs, bool gl)
{
    memset(ctx, 0, sizeof(*ctx));
    memcpy(ctx->regs, regs, 31 * sizeof(u64));
    ctx->spsr = gl ? mrs(SYS_IMP_APL_SPSR_GL1) : mrs(SPSR_EL2);
    ctx->elr = gl ? mrs(SYS_IMP_APL_ELR_GL1) : mrs(ELR_EL2);
    ctx->esr = gl ? mrs(SYS_IMP_APL_ESR_GL1) : mrs(ESR_EL2);
    ctx->far = gl ? mrs(SYS_IMP_APL_FAR_GL1) : mrs(FAR_EL2);
    if (!gl)
        ctx->afsr1 = mrs(AFSR1_EL2);
    ctx->cpu_id = smp_id();
    ctx->mpidr = mrs(MPIDR_EL1);
}

/* A stage-2 abort on aura's own memory: report it with the guest's frame chain and stop in the
 * proxy. False for any other abort. */
static bool sptm_virt_aura_guard_fault(u64 *regs, bool gl)
{
    u64 far = gl ? mrs(SYS_IMP_APL_FAR_GL1) : mrs(FAR_EL2);
    u64 ipa = ((mrs(HPFAR_EL2) & GENMASK(43, 4)) << 8) | (far & 0x3fff);
    int hit = -1;

    for (int i = 0; i < 2; i++)
        if (ipa >= sptm_guard_lo[i] && ipa < sptm_guard_hi[i])
            hit = i;
    if (hit < 0)
        return false;
    struct exc_info ctx;
    sptm_virt_fill_ctx(&ctx, regs, gl);
    printf("SPTM-virt[guard c%d]: GUEST %s aura's %s at ipa 0x%lx (+0x%lx): pc=0x%lx far=0x%lx "
           "esr=0x%lx lr=0x%lx spsr=0x%lx%s\n",
           smp_id(), (ctx.esr & BIT(6)) ? "WROTE" : "READ", hit ? "carve-out" : "image", ipa,
           ipa - sptm_guard_lo[hit], ctx.elr, far, ctx.esr, regs[30], ctx.spsr,
           gl ? " (from SPTM, GL1)" : "");
    printf("SPTM-virt[guard]: x0=0x%lx x1=0x%lx x2=0x%lx x3=0x%lx x8=0x%lx x19=0x%lx x20=0x%lx "
           "x21=0x%lx x29=0x%lx\n",
           regs[0], regs[1], regs[2], regs[3], regs[8], regs[19], regs[20], regs[21], regs[29]);
    u64 fp = regs[29];
    for (int i = 0; i < 16 && fp; i++) {
        u64 nfp, lr;
        if (!sptm_virt_el1_va_read64(fp, &nfp) || !sptm_virt_el1_va_read64(fp + 8, &lr))
            break;
        printf("SPTM-virt[guard]:   frame %d lr 0x%lx\n", i, lr | 0xffff000000000000UL);
        if (nfp <= fp)
            break;
        fp = nfp;
    }
    iodev_console_flush();
    struct uartproxy_msg_start start = {
        .reason = START_HV,
        .code = 0x41555221, /* 'AUR!' */
        .info = &ctx,
    };
    uartproxy_run(&start);
    while (1)
        sysop("wfe");
}

extern uint64_t vaddr_bits; /* hv_vm.c: the stage 2's IPA bits */
static u64 sptm_s2_ipa_end;

void sptm_virt_s2_setup(void)
{
    hv_pt_init(); /* programs this CPU's VTCR/VTTBR */
    /* The stage 2's input range is the CPU's PA range (hv_pt_init); mapping past it would index
     * beyond the top table. */
    sptm_s2_ipa_end = 1UL << min(vaddr_bits, 41UL);
    if (hv_map_hw(0, 0, sptm_s2_ipa_end)) {
        printf("SPTM-virt[s2]: identity map failed; stage 2 off\n");
        return;
    }
    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/uart0", path);
    u64 base = 0;
    u32 len = 0;
    const u32 *irqs = node >= 0 ? adt_getprop(adt, node, "interrupts", &len) : NULL;
    if (node < 0 || adt_get_reg(adt, path, "reg", 0, &base, NULL) < 0 || !irqs || len < 4) {
        printf("SPTM-virt[s2]: no /arm-io/uart0; stage 2 off\n");
        return;
    }
    hv_map_vuart(base, irqs[0], uartproxy_iodev);
    sptm_virt_aura_guard_setup();
    sptm_virt_amcc_watch();
    sptm_virt_s2_split_ctrr_blocks();
    sptm_virt_reset_guard_setup();
    /* After the guard, whose pages the sleep path leaves alone. */
    /*
     * Keep the proxy link's power domains whichever transport carries it. Only the DWC3 CDC
     * gadget asked for this before, so a proxy on the DockChannel the debug tether carries went
     * unprotected: the guest's power manager switches that port off as it brings its own drivers
     * up, around 95 s into the boot, and takes aura's console, the proxy and the park with it --
     * which is why a trial could only be recovered by a VDM reset.
     */
    bool link_on_usb = uartproxy_iodev >= IODEV_USB0 && uartproxy_iodev < IODEV_MAX;
    bool link_on_dockchannel = uartproxy_iodev == IODEV_DOCKCHANNEL_UART;
    printf("SPTM-virt[s2]: proxy link on iodev %d (%s); its domains are %s\n", uartproxy_iodev,
           link_on_usb           ? "USB CDC"
           : link_on_dockchannel ? "DockChannel"
                                 : "other",
           link_on_usb || link_on_dockchannel ? "kept on" : "NOT kept on");
    sptm_virt_s2r_setup(link_on_usb || link_on_dockchannel);
    sptm_virt_gpu_setup();
    sptm_virt_sep_setup();
#ifdef AURACTL
    sptm_virt_ctl_s2_setup(); /* splits blocks: before the tree is summed */
#endif

    /* SPTM's own bring-up runs without it; each core arms it at its GEXIT into XNU, after
     * checking that nothing changed the tree in between. */
    u64 vtcr = mrs(VTCR_EL2), vttbr = mrs(VTTBR_EL2);
    sptm_s2_sum = hv_pt_checksum(&sptm_s2_tables);
    sptm_s2_ready = true;
    nv2_set_l1_stage2_deferred(vtcr, vttbr);
    msr(VTTBR_EL2, 0);
    printf("SPTM-virt[s2]: stage 2 deferred to each CPU's XNU entry: identity [0, 0x%lx), vuart at "
           "0x%lx irq %u -> iodev %d, %u tables at 0x%lx sum 0x%lx\n",
           sptm_s2_ipa_end, base, irqs[0], uartproxy_iodev, sptm_s2_tables, vttbr, sptm_s2_sum);
}

void sptm_virt_s2_enter_xnu(int cpu)
{
    static u32 checks;

    if (!sptm_s2_ready)
        return;
    bool verbose = checks++ < 8;
    u32 nt = 0;
#ifdef AURACTL
    spin_lock(&sptm_s2_ref_lock);
#endif
    u64 sum = hv_pt_checksum(&nt);
    bool ok = sum == sptm_s2_sum && nt == sptm_s2_tables;
#ifdef AURACTL
    spin_unlock(&sptm_s2_ref_lock);
#endif
    if (verbose || !ok)
        printf("SPTM-virt[s2]: cpu%d XNU entry: stage-2 tree %s (%u tables, 0x%lx vs 0x%lx)%s\n",
               cpu, ok ? "intact" : "CHANGED", nt, sum, sptm_s2_sum,
               ok ? "; arming it" : "; NOT arming");
    if (ok)
        nv2_l1_stage2_enable_here();
}

/* A stage-2 abort from SPTM at GL1 (its runtime calls run with the stage 2 armed): the GL1 banks
 * hold the faulting state; resume through the mirrored ELR_EL1. */
bool sptm_virt_s2_dabort_gl(u64 *regs)
{
    static u32 n;
    struct exc_info ctx;

    if (sptm_virt_aura_guard_fault(regs, true))
        return true;
    sptm_virt_fill_ctx(&ctx, regs, true);
    if (n++ < 8)
        printf("SPTM-virt[s2]: stage-2 abort from SPTM (GL1) pc=0x%lx far=0x%lx esr=0x%lx\n",
               ctx.elr, ctx.far, ctx.esr);
    if (!hv_handle_dabort(&ctx))
        return false;
    memcpy(regs, ctx.regs, 31 * sizeof(u64));
    msr(ELR_EL1, ctx.elr + 4);
    return true;
}

/*
 * A guest that stops calling SPTM may still be busy on a trapped page (polling a register aura
 * hooks). Every 10 s of trapped accesses, one line: how many, and the last one.
 */
static void sptm_virt_s2_activity(struct exc_info *ctx)
{
    static u64 n, n_last, t_last;
    u64 now = mrs(CNTPCT_EL0), f = mrs(CNTFRQ_EL0);
    n++;
    if (!t_last)
        t_last = now;
    if (now - t_last < 10 * f)
        return;
    printf("SPTM-virt[s2 traps]: %lu in the last %lu s (%lu in all), the last far 0x%lx esr 0x%lx "
           "pc 0x%lx\n",
           n - n_last, (now - t_last) / f, n, ctx->far, ctx->esr, ctx->elr);
    n_last = n;
    t_last = now;
    sptm_virt_usb_pump();
}

/* A stage-2 abort from the OS at virtual EL2: a trapped page, emulated by the HV's MMIO code. */
bool sptm_virt_s2_dabort(u64 *regs)
{
    struct exc_info ctx;

    if (sptm_virt_aura_guard_fault(regs, false))
        return true;
    sptm_virt_fill_ctx(&ctx, regs, false);
    sptm_virt_s2_activity(&ctx);
    if (hv_handle_dabort(&ctx)) {
        memcpy(regs, ctx.regs, 31 * sizeof(u64));
        msr(ELR_EL2, ctx.elr + 4);
        return true;
    }

    /*
     * XNU touches iBoot's reserved low RAM, [DRAM base, physBase): a boot handoff, SEP and USB
     * regions. The identity map's entry there faults; map the page identity-RW and retry.
     */
    u64 dram_base = ALIGN_DOWN(cur_boot_args.phys_base, BIT(32));
    u64 par = 0;
    u64 ipa = hv_translate(ctx.far, true, false, &par);
    if (ipa >= dram_base && ipa < cur_boot_args.phys_base) {
        static u32 mapped;
        if (mapped++ < 16)
            printf("SPTM-virt[s2]: mapping iBoot low page identity-RW: ipa=0x%lx far=0x%lx "
                   "esr=0x%lx\n",
                   ipa, ctx.far, ctx.esr);
        hv_map_hw(ipa & ~0x3fffUL, ipa & ~0x3fffUL, 0x4000);
        __asm__ volatile("tlbi vmalls12e1" ::: "memory");
        sysop("dsb ish");
        sysop("isb");
        return true;
    }

    /* A stale stage-2 TLB entry: invalidate and retry once per page; a repeat is reported. */
    static u64 retried[32];
    static u32 nretried;
    u64 pg = ipa & ~0x3fffUL;
    bool seen = false;
    for (u32 i = 0; i < nretried; i++)
        seen |= retried[i] == pg;
    if (!seen && nretried < ARRAY_SIZE(retried)) {
        retried[nretried++] = pg;
        __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
        sysop("dsb ish");
        sysop("isb");
        return true;
    }

    static u32 fails;
    if (fails++ < 8) {
        u64 hpfar_ipa = (mrs(HPFAR_EL2) & GENMASK(43, 4)) << 8 | (ctx.far & 0x3fff);
        u32 nt = 0;
        u64 sum = hv_pt_checksum(&nt);
        printf("SPTM-virt[s2]: unhandled stage-2 abort pc=0x%lx far=0x%lx esr=0x%lx ipa(s1)=0x%lx "
               "ipa(hpfar)=0x%lx s2desc=0x%lx tree %u tables sum 0x%lx (%s)\n",
               ctx.elr, ctx.far, ctx.esr, ipa, hpfar_ipa, hv_pt_walk(hpfar_ipa), nt, sum,
               sum == sptm_s2_sum && nt == sptm_s2_tables ? "intact" : "CHANGED");
    }
    return false;
}
