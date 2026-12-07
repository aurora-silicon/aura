/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_POWER_H
#define HV_POWER_H

#include "types.h"

/*
 * T8152 (J804) SMC Power (ACPI Battery + AC Adapter) & Keyboard Backlight service.
 *
 * Exposes a 16 KiB carrier-emulated MMIO page at IPA 0xF70004000 (hooked, never mapped)
 * backing DSDT ADP1 (ACPI0003) and BAT0 (PNP0C0A) + keyboard backlight (fpwm0).
 */
#define HV_POWER_BASE 0xf70004000UL
#define HV_POWER_SIZE 0x4000UL

void hv_power_guest_entered(void);
void hv_power_poll(void);
void hv_power_guest_exited(void);
void hv_power_kbd_backlight_step(int delta);

#endif
