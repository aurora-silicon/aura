/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_PMP_J804_H
#define HV_PMP_J804_H

#include "types.h"

/*
 * J804 (T8152, board_id 0x22) pre-guest EL2 PMP bring-up.
 *
 * iBoot leaves the PMP powered (PMGR +0x1540 = 0xf0000ff) with firmware
 * resident in SRAM (0x300500000), but stopped (ASC+0x44 = 0). The FaceTime
 * HD camera ISP requires PMP running so PMP_CTRL_SET (0x001C) succeeds.
 *
 * PMP stays strictly EL2-owned (its SRAM, ASC, mailbox #0, and dart-sbr
 * stream 6 are never exposed to the Windows guest).
 */
int hv_pmp_j804_prepare(void);
bool hv_pmp_j804_running(void);
void hv_pmp_j804_poll(void);
void hv_pmp_j804_debug_stats(u32 *out_ioregs, u32 *out_hits, u32 *out_poll_rx, u32 *out_unk);

#endif
