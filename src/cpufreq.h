/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef CPUFREQ_H
#define CPUFREQ_H

#include "types.h"

int cpufreq_init(void);
void cpufreq_fixup(void);
void cpufreq_payload_boost(bool enable);

/*
 * Explicit requests on a cluster with an ADT ladder (index into the chip's cluster table: E first);
 * get reports the command state's ADT frequency.
 */
u64 cpufreq_get_cluster_hz(unsigned int cluster);
int cpufreq_set_cluster_pstate(unsigned int cluster, unsigned int pstate);

/* J813 Windows image only (AURA_WINDOWS): E boot state before guest entry. */
u32 cpufreq_t8142_ecpu_khz(u32 state);
int cpufreq_t8142_raise_ecpu(u32 state);
/* J813 Windows CPPC (AURA_WINDOWS): command state of cluster 0 (E) / 1 (P), and a bounded set. */
u32 cpufreq_t8142_state(unsigned int cluster);
int cpufreq_t8142_set_state(unsigned int cluster, u32 state);

/* J516c (T6031) Windows image only (AURA_WINDOWS): init clusters + raise PCPU0/1 before guest entry. */
int cpufreq_t6031_windows_boot(void);

#endif
