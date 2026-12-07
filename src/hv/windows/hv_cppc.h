/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_CPPC_H
#define HV_CPPC_H

#include "types.h"

/*
 * T8152 (J804) ACPI 6.5 CPPC v3 dynamic DVFS service.
 *
 * Exposes a 16 KiB carrier-emulated MMIO page at IPA 0xF70000000 (hooked, never mapped)
 * backing the DSDT _CPC objects for:
 *   - Domain 0 (+0x000): ECPU0 (E cores CPU0..5, 972..2940 MHz, P2..P8)
 *   - Domain 1 (+0x100): PCPU0 (P cores CPU6..7 + M cores CPU8..11, 1440..4788 MHz, P2..P21)
 */
#define HV_CPPC_BASE 0xf70000000UL
#define HV_CPPC_SIZE 0x4000UL

void hv_cppc_guest_entered(void);

#endif
