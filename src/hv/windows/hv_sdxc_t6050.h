/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_SDXC_T6050_H
#define HV_SDXC_T6050_H

#include "types.h"

#define HV_SDXC_T6050_ECAM_BASE 0x0000000F90000000UL
#define HV_SDXC_T6050_ECAM_SIZE 0x00100000UL /* 1 MiB synthetic bus-0 ECAM */

#define HV_SDXC_T6050_BAR_BUS  0x81000000U
#define HV_SDXC_T6050_BAR_CPU  0x0000000B81000000UL
#define HV_SDXC_T6050_BAR_SIZE 0x00100000UL /* 1 MiB above N1's 6 MiB window */

int hv_sdxc_t6050_prepare(u64 guest_ram_base, u64 guest_ram_size);
bool hv_sdxc_t6050_ready(void);
void hv_sdxc_t6050_teardown(const char *why);

#endif
