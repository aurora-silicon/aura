/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * T8152 (J804) SMC Power (ACPI Control Method Battery + AC Adapter) & Keyboard Backlight.
 *
 * Polls Apple SMC battery/AC keys (ACIN, CH0C, B0FC, B0RM, B0AV, B0AC, B0DC, BRSC)
 * on a 5-second cadence in EL2 and serves cached values on HV_POWER_BASE (0xF70004000)
 * for Windows inbox CmBatt.sys / acpipagr via DSDT BAT0 (PNP0C0A) and ADP1 (ACPI0003).
 * Also controls J804 keyboard backlight PWM (fpwm0 at 0x331040000).
 */

#include "hv_power.h"
#include "hv.h"
#include "smc.h"
#include "soc.h"
#include "utils.h"

#define POWER_MAGIC 0x50575231u /* "PWR1" */

/* J804 keyboard backlight PWM (ADT fpwm0, apple,s5l-fpwm, 24 MHz clkref, 25 kHz = 960 cycles). */
#define J804_FPWM0_BASE 0x331040000UL
#define FPWM_CR         0x00
#define FPWM_OFF_CYCLES 0x1c
#define FPWM_ON_CYCLES  0x20
#define FPWM_PERIOD     960u

#define SMC_FOURCC(a, b, c, d) \
    (((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | (u32)(d))

static bool power_hooked;
static bool power_ready;
static DECLARE_SPINLOCK(power_lock);

/* Cached ACPI battery/AC state (mAh / mV / mA units, matching DSDT _BIF PowerUnit=1) */
static u32 pwr_ac_online = 1;
static u32 pwr_bat_state = 0;     /* ACPI _BST: 1=discharging, 2=charging, 4=critical */
static u32 pwr_bat_rate = 0;      /* mA (unsigned) */
static u32 pwr_bat_rem = 5000;    /* mAh */
static u32 pwr_bat_volt = 11400;  /* mV */
static u32 pwr_bat_design = 6000; /* mAh */
static u32 pwr_bat_full = 6000;   /* mAh */
static u32 pwr_bat_dvolt = 11400; /* mV */
static u32 pwr_bat_pct = 100;     /* 0..100 */
static u32 pwr_kbd_bl = 64;       /* 0..255 */

static void fpwm_set_kbd_backlight(u32 level)
{
    if (level > 255)
        level = 255;
    pwr_kbd_bl = level;
    u32 on = (level * FPWM_PERIOD + 127) / 255;
    u32 off = FPWM_PERIOD - on;
    if (level == 0) {
        write32(J804_FPWM0_BASE + FPWM_CR, 0);
        return;
    }
    write32(J804_FPWM0_BASE + FPWM_OFF_CYCLES, off);
    write32(J804_FPWM0_BASE + FPWM_ON_CYCLES, on);
    write32(J804_FPWM0_BASE + FPWM_CR, 0x0f); /* enable | output | update | set_mode */
}

void hv_power_kbd_backlight_step(int delta)
{
    if (chip_id != T8152)
        return;
    spin_lock(&power_lock);
    int next = (int)pwr_kbd_bl + delta;
    if (next < 0)
        next = 0;
    if (next > 255)
        next = 255;
    fpwm_set_kbd_backlight((u32)next);
    spin_unlock(&power_lock);
}

static void power_sample_smc(smc_dev_t *smc, bool log_line)
{
    if (!smc)
        return;

    u8 acin = 0, ch0c = 0;
    u16 b0fc = 0, b0rm = 0, b0av = 0, b0dc = 0, brsc = 0;
    s16 b0ac = 0;

    bool ok_ac = (smc_read_key(smc, SMC_FOURCC('A', 'C', 'I', 'N'), &acin, 1) == 0);
    bool ok_ch = (smc_read_key(smc, SMC_FOURCC('C', 'H', '0', 'C'), &ch0c, 1) == 0);
    bool ok_fc = (smc_read_key(smc, SMC_FOURCC('B', '0', 'F', 'C'), &b0fc, 2) == 0);
    bool ok_rm = (smc_read_key(smc, SMC_FOURCC('B', '0', 'R', 'M'), &b0rm, 2) == 0);
    bool ok_av = (smc_read_key(smc, SMC_FOURCC('B', '0', 'A', 'V'), &b0av, 2) == 0);
    bool ok_cur = (smc_read_key(smc, SMC_FOURCC('B', '0', 'A', 'C'), &b0ac, 2) == 0);
    bool ok_dc = (smc_read_key(smc, SMC_FOURCC('B', '0', 'D', 'C'), &b0dc, 2) == 0);
    bool ok_pct = (smc_read_key(smc, SMC_FOURCC('B', 'R', 'S', 'C'), &brsc, 2) == 0);

    spin_lock(&power_lock);
    if (ok_ac)
        pwr_ac_online = acin ? 1u : 0u;
    if (ok_fc && b0fc > 0)
        pwr_bat_full = b0fc;
    if (ok_dc && b0dc > 0)
        pwr_bat_design = b0dc;
    else if (ok_fc && b0fc > 0 && pwr_bat_design == 6000)
        pwr_bat_design = b0fc;
    if (ok_rm)
        pwr_bat_rem = b0rm;
    if (ok_av && b0av > 0)
        pwr_bat_volt = b0av;
    if (ok_pct) {
        u32 pct = brsc > 100 ? (brsc / 100) : brsc;
        if (pct > 100)
            pct = 100;
        pwr_bat_pct = pct;
    } else if (pwr_bat_full > 0) {
        u32 pct = (pwr_bat_rem * 100u) / pwr_bat_full;
        pwr_bat_pct = pct > 100 ? 100 : pct;
    }

    u32 state = 0;
    u32 rate = 0;
    if (ok_cur) {
        if (b0ac < 0) {
            state = 1u; /* discharging */
            rate = (u32)(-(int)b0ac);
        } else if (b0ac > 0) {
            state = 2u; /* charging */
            rate = (u32)b0ac;
        } else {
            state = (pwr_ac_online && ok_ch && ch0c == 0 && pwr_bat_rem < pwr_bat_full) ? 2u : 0u;
            rate = 0;
        }
    } else {
        state = pwr_ac_online ? 0u : 1u;
    }
    if (pwr_bat_pct <= 5 && (state & 1u))
        state |= 4u; /* critical */

    pwr_bat_state = state;
    pwr_bat_rate = rate;
    power_ready = true;
    spin_unlock(&power_lock);

    if (log_line) {
        printf("HV: T8152: power: AC=%u state=0x%x bat=%u/%u mAh (%u%%) %u mV %d mA\n",
               pwr_ac_online, pwr_bat_state, pwr_bat_rem, pwr_bat_full, pwr_bat_pct,
               pwr_bat_volt, (int)b0ac);
    }
}

static bool hv_power_mmio(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_POWER_BASE;

    spin_lock(&power_lock);
    if (write) {
        if (off == 0x24)
            fpwm_set_kbd_backlight((u32)val[0]);
    } else {
        u32 out = 0;
        switch (off) {
            case 0x00:
                out = power_ready ? POWER_MAGIC : 0u;
                break;
            case 0x04:
                out = pwr_ac_online;
                break;
            case 0x08:
                out = pwr_bat_state;
                break;
            case 0x0c:
                out = pwr_bat_rate;
                break;
            case 0x10:
                out = pwr_bat_rem;
                break;
            case 0x14:
                out = pwr_bat_volt;
                break;
            case 0x18:
                out = pwr_bat_design;
                break;
            case 0x1c:
                out = pwr_bat_full;
                break;
            case 0x20:
                out = pwr_bat_dvolt;
                break;
            case 0x24:
                out = pwr_kbd_bl;
                break;
            case 0x28:
                out = pwr_bat_pct;
                break;
            default:
                out = 0;
                break;
        }
        val[0] = (width < 3) ? out : (u64)out;
    }
    spin_unlock(&power_lock);
    return true;
}

void hv_power_guest_entered(void)
{
    if (chip_id != T8152)
        return;

    spin_lock(&power_lock);
    if (!power_hooked) {
        if (hv_map_hook(HV_POWER_BASE, hv_power_mmio, HV_POWER_SIZE) == 0)
            power_hooked = true;
        else
            printf("HV: T8152: power: failed to hook page 0x%lx\n", HV_POWER_BASE);
    }
    spin_unlock(&power_lock);

    /*
     * Sample SMC battery/AC telemetry once at guest entry and immediately quiesce SMC
     * via smc_shutdown() (matching hv_mtp_t8152.c discipline: never leave SMC AP=ON
     * unserviced across guest execution, which trips the SMC AP-liveness watchdog).
     */
    smc_dev_t *smc = smc_init_timed(2000000u);
    if (smc) {
        smc_set_timeout(smc, 50000u); /* 50 ms per key read */
        power_sample_smc(smc, true);
        smc_shutdown(smc);
    } else {
        printf("HV: T8152: power: SMC init failed; battery telemetry disabled\n");
    }
}

void hv_power_poll(void)
{
    /* No-op: SMC is quiesced after guest-entry sampling; kbd backlight uses direct fpwm0 MMIO. */
}

void hv_power_guest_exited(void)
{
}
