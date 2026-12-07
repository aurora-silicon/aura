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
int hv_borealis_j804_prepare(void);

#endif
