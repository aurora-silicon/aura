/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef J804_N1_H
#define J804_N1_H

#include "types.h"

/*
 * J804 (T8152, board_id 0x22) Apple N1 Wi-Fi/Bluetooth (ACPI\AURA8040)
 * handoff, Stage-2 pass-through, guarded census, SMC-free relink, and
 * Gen3 DART TLB invalidation (N1TLBI).
 */
int hv_j804_n1_prepare(void *descriptor, size_t size);
bool hv_j804_n1_prepared(void);
bool hv_j804_n1_census_hvc(u64 regs[4]);
bool hv_j804_n1_relink_hvc(u64 regs[4]);
bool hv_j804_n1_tlbi_hvc(u64 regs[4]);

#endif
