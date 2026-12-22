/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef PCIE_T8142_H
#define PCIE_T8142_H

/* Train the J813 N1 PCIe link before Linux; disables the ECAM host on failure. */
int t8142_radio_prepare(void *dt);

#endif
