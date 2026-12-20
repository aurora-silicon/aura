/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef T6050_N1_H
#define T6050_N1_H

#include "types.h"

/*
 * J714s (T6050, board_id 0x08) Apple N1 Wi-Fi/Bluetooth (ACPI\AURA8130)
 * pre-guest bring-up, handoff descriptor, guarded census, and relink HVC.
 */
int hv_t6050_apcie0_shared_prep(void);
int hv_t6050_n1_prepare(void *descriptor, size_t size);
bool hv_t6050_n1_prepared(void);
bool hv_t6050_n1_census_hvc(u64 regs[4]);
bool hv_t6050_n1_relink_hvc(u64 regs[4]);

#endif
