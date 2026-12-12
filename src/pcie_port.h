/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef PCIE_PORT_H
#define PCIE_PORT_H

#include "types.h"

/* Port reset registers. MSIADDR, INT_RESET (PERST), RID2SID and MSIMAP use the
 * T602X layout in Linux drivers/pci/controller/pcie-apple.c. */
#define PORT_LTSSMCTL     0x080
#define PORT_PME_TURN_OFF 0x088
#define PORT_INTSTAT      0x100
#define PORT_INTMSK       0x104
#define PORT_MSICFG       0x124
#define PORT_MSIADDR      0x16c
#define PORT_LINKCMDSTS   0x210
#define PORT_APPCLK       0x800
#define PORT_INT_RESET    0x82c
#define PORT_RID2SID      0x3000
#define PORT_MSIMAP       0x3800

#ifdef ESP_STAGE2
/* Retain the original reset implementations in Stage 1. The host comparison
 * covers both stages so a layout change cannot silently diverge. */
/* Pass exactly one layout. The GP sequences leave both mapping tables intact. */
enum pcie_port_layout {
    PCIE_PORT_MSI = BIT(0),
    PCIE_PORT_MSI_GE = BIT(1),
    PCIE_PORT_RID_MSI = BIT(2),
    PCIE_PORT_RID_MSI_GE = BIT(3),
    PCIE_PORT_GP_GEN4 = BIT(4),
    PCIE_PORT_GP_GEN5 = BIT(5),
};

void pcie_reset_port(u64 port, enum pcie_port_layout layout);
#endif

#endif
