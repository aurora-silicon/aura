/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * T8152 (J804) Power stub page (HV_POWER_BASE 0xF70004000).
 *
 * With Borealis Windows drivers active on J804, AppleSmcGpio.sys (NTAS0052) owns
 * the SMC mailbox directly and AppleKbdBacklight.sys (NTAS0051) owns fpwm0
 * (0x331040000) directly.  EL2 must NEVER poll SMC or write fpwm0 after guest
 * entry; this stub keeps HV_POWER_BASE hooked as read-zero/write-ignore
 * (offset 0 returns 0, never "PWR1") so legacy probes do not fault and EL2
 * never contends with Windows on SMC or fpwm0.
 */

#include "hv_power.h"
#include "hv.h"
#include "soc.h"
#include "utils.h"

static bool power_hooked;
static DECLARE_SPINLOCK(power_lock);

void hv_power_kbd_backlight_step(int delta)
{
    UNUSED(delta);
}

static bool hv_power_mmio(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    UNUSED(addr);

    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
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
}

void hv_power_poll(void)
{
    /* No-op: AppleSmcGpio.sys owns SMC and AppleKbdBacklight.sys owns fpwm0. */
}

void hv_power_guest_exited(void)
{
}
