/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_BOREALIS_J804_H
#define HV_BOREALIS_J804_H

/*
 * J804 (T8152, board_id 0x22) Stage-2 hardware pass-through for the Borealis
 * SMC (AppleSmcGpio / NTAS0052) and keyboard backlight (AppleKbdBacklight /
 * NTAS0051) Windows drivers.
 *
 * Must be called BEFORE hv_t8152_verify() so every hardware mapping and
 * SPTE_HOOK page is audited by the pre-entry Stage-2 walk.
 */
#include "types.h"

#define HV_WINDOWS_J804_MEDIA_CAPS_CALL 0x4A384D4544434150ULL /* "J8MEDCAP" */
#define HV_WINDOWS_J804_MEDIA_CAPS_ACK  0x4A384D45444F4BULL   /* "J8MEDOK\0" */

int hv_borealis_j804_prepare(void);
int hv_borealis_j804_unified_prepare(bool allow_ans, bool allow_usb, bool allow_cpufreq);
bool hv_borealis_j804_media_caps_hvc(u64 regs[4]);

#endif
