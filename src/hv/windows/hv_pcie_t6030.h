/* SPDX-License-Identifier: MIT */
/*
 * Standalone Windows (winmu=) PCIe bring-up and NWH2 v2 DART handoff for T6030
 * (J514s/J516s: BCM4388 Wi-Fi/BT on port 0, GL9755 SDXC on port 1).
 */

#ifndef HV_WINDOWS_PCIE_T6030_H
#define HV_WINDOWS_PCIE_T6030_H

#include "mcc.h"
#include "types.h"

#define HV_NWH2_MAGIC        0x3248574eU /* "NWH2" */
#define HV_NWH2_VERSION      2U
#define HV_NWH2_PAGE_SHIFT   14U
#define HV_NWH2_PAGE_SIZE    (1UL << HV_NWH2_PAGE_SHIFT)
#define HV_NWH2_RSV_SIZE     0x10000UL
#define HV_NWH2_MSI_PA       0xffffc000ULL
#define HV_PCIE_T6030_SHARED 7U
#define HV_PCIE_T6030_V2M_SPI   144U
#define HV_PCIE_T6030_V2M_COUNT 16U
#define HV_ADT_GPIO_FOURCC   0x4750494fU /* "GPIO" */

struct hv_nwh2_desc {
    u32 magic;
    u16 version;
    u16 size;
    u32 count;
    u16 sid;
    u16 page_shift;
    u64 rsv_base;
    u64 rsv_size;
    u64 guest_top;
    u64 phys_top;
    u64 dart_base;
    u64 l1;
    u64 msi_l2;
    u64 desc;
    u32 l1_crc;
    u32 msi_l2_crc;
    u32 desc_crc;
    u32 reserved;
} PACKED;

_Static_assert(sizeof(struct hv_nwh2_desc) == 96, "NWH2 v2 descriptor must be 96 bytes");

/* Pure helpers (host-testable without hardware MMIO). */
u64 hv_nwh2_pte(u64 pa);
bool hv_apcie_port_regs_from_geometry(u32 shared_regs, u32 total_regs, u32 num_ports, u32 port_idx,
                                      u32 *port_reg_out, u32 *phy_reg_out);
bool hv_apcie_parse_function_perst(const u8 *prop, u32 prop_len, u32 gpio_phandle, u32 *pin_out);
bool hv_nwh2_derive_reservation(u64 guest_top, u64 phys_top, const u8 *pmap_io_ranges, u32 pmap_len,
                                const struct mcc_carveout *carveouts, size_t carveout_count,
                                u64 *rsv_base_out);
void hv_nwh2_build_carveout(u8 *rsv_buf, u64 rsv_base, u64 guest_top, u64 phys_top, u64 dart0_base,
                            u32 *desc_crc_out);

#ifndef HV_PCIE_T6030_HOST
/* Power Wi-Fi/BT (gP13) and SDXC (gP19) SMC rails before hv_init(). */
int hv_pcie_t6030_power_rails(void);
/* Bring up apcie ports 0/1 and install NWH2 v2 handoff after hv_init(). */
int hv_pcie_t6030_handoff(u64 guest_top, u64 phys_top);
/* Roll back an installed PCIe/NWH2 v2 handoff (quiesce dart-apcie0, zero carveout, pcie_shutdown). */
void hv_pcie_t6030_teardown(void);
#endif

#endif /* HV_WINDOWS_PCIE_T6030_H */
