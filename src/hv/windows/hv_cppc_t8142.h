/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_CPPC_T8142_H
#define HV_CPPC_T8142_H

#include "types.h"

/*
 * T8142 (J813 / M5) ACPI 6.5 CPPC v3 DVFS for Windows' inbox processor driver, the J804
 * (hv_cppc.c) approach on M5. Built only with WINDOWS_CPPC=1.
 *
 * One 16 KiB hooked (never mapped) page at IPA 0xF70000000, the IPA hv_cppc.c uses on T8152
 * (that service returns early on T8142). Per ACPI processor UID u (E 0..5, P 6..9), at
 * base + u * 0x40:
 *   +0x00 DesiredPerformance   u32 RW (MHz; clamped; cluster = max over its cores)
 *   +0x08 ReferencePerfCounter u64 RO (host counter, 24 MHz)
 *   +0x10 DeliveredPerfCounter u64 RO (reference ticks * command MHz / nominal MHz)
 *   +0x18 PerformanceLimited   u32 RO (0)
 *   +0x20 command MHz          u32 RO (diagnostic)
 *   +0x24 command state        u32 RO (diagnostic)
 * Status at base + 0x1000 (u32s): magic 'C8PC', E state, P state, failed mask (bit 0 E,
 * bit 1 P), E transitions, P transitions, desired-write count.
 *
 * Mu's J813CPPC SSDT (NTASI_J813_CPPC) carries the matching _CPC objects and is published only
 * when /chosen/aura,windows-cppc-v1 = 1, which hv_boot_windows_mu_standalone() sets only after
 * hv_cppc_t8142_prepare() succeeded. That boot never sets aura,windows-cpufreq-v1, so Mu also
 * withholds AURA8142, the manual-DVFS device, and Windows' processor driver is the one owner.
 */
#define HV_CPPC_T8142_BASE 0xf70000000UL
#define HV_CPPC_T8142_SIZE 0x4000UL

/* Before guest entry: check the clusters and register the hook. 0 when CPPC is served. */
int hv_cppc_t8142_prepare(void);

#endif
