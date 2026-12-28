/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_SDXC_T6050_H
#define HV_SDXC_T6050_H

#include "types.h"

struct exc_info;

#define HV_SDXC_T6050_ECAM_BASE 0x0000000F90000000UL
#define HV_SDXC_T6050_ECAM_SIZE 0x00100000UL /* 1 MiB synthetic bus-0 ECAM */

#define HV_SDXC_T6050_BAR_BUS  0x81000000U
#define HV_SDXC_T6050_BAR_CPU  0x0000000B81000000UL
#define HV_SDXC_T6050_BAR_SIZE 0x00100000UL /* 1 MiB above N1's 6 MiB window */

#define HV_TBT_T6050_MAX_PORTS   3u
#define HV_TBT_T6050_ECAM_SIZE   0x01000000UL /* 16 MiB (buses 0..15) per port */
#define HV_TBT_T6050_BAR64_SIZE  0x0000000200000000UL /* 8 GiB 64-bit pref per port */
#define HV_TBT_T6050_BAR32_SIZE  0x000000007FF00000UL /* 32-bit nonpref + pref per port */

#define HV_TBT0_T6050_ECAM_BASE  0x0000001C50000000UL
#define HV_TBT0_T6050_BAR64_CPU  0x0000000800000000UL
#define HV_TBT0_T6050_BAR32_CPU  0x0000000A00100000UL

#define HV_TBT1_T6050_ECAM_BASE  0x0000001C60000000UL
#define HV_TBT1_T6050_ECAM_SIZE  HV_TBT_T6050_ECAM_SIZE
#define HV_TBT1_T6050_BAR64_CPU  0x0000000C00000000UL
#define HV_TBT1_T6050_BAR64_SIZE HV_TBT_T6050_BAR64_SIZE
#define HV_TBT1_T6050_BAR32_CPU  0x0000000E00100000UL
#define HV_TBT1_T6050_BAR32_SIZE HV_TBT_T6050_BAR32_SIZE

#define HV_TBT2_T6050_ECAM_BASE  0x0000001C70000000UL
#define HV_TBT2_T6050_BAR64_CPU  0x0000001000000000UL
#define HV_TBT2_T6050_BAR32_CPU  0x0000001200100000UL

int hv_sdxc_t6050_prepare(u64 guest_ram_base, u64 guest_ram_size);
bool hv_sdxc_t6050_ready(void);
void hv_sdxc_t6050_teardown(const char *why);

int hv_tbt_t6050_prepare(void);
bool hv_tbt_t6050_ready(void);
u32 hv_tbt_t6050_ready_mask(void);
bool hv_tbt_t6050_is_bar_ipa(u64 ipa);
void hv_tbt_t6050_on_bar_fault(u64 ipa);
bool hv_tbt_t6050_try_absorb_serror(const struct exc_info *ctx);
void hv_tbt_t6050_teardown(void);

void hv_t6050_pcie_msi_set_mask(u32 guest_spi, bool mask);
bool hv_t6050_pcie_msi_to_guest_spi(u32 phys_irq, u32 *guest_spi);

#endif
