/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_SDXC_J804_H
#define HV_SDXC_J804_H

#include "types.h"

#define HV_SDXC_J804_ECAM_BASE 0x0000000F90000000UL
#define HV_SDXC_J804_ECAM_SIZE 0x00100000UL /* 1 MiB synthetic bus-0 ECAM */

#define HV_SDXC_J804_BAR_BUS  0x81000000U
#define HV_SDXC_J804_BAR_CPU  0x0000000B81000000UL
#define HV_SDXC_J804_BAR_SIZE 0x00100000UL /* 1 MiB above N1's 6 MiB window */

int hv_sdxc_j804_prepare(void);
bool hv_sdxc_j804_ready(void);
void hv_sdxc_j804_teardown(const char *why);

#endif
