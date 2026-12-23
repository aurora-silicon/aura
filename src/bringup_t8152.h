/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef BRINGUP_T8152_H
#define BRINGUP_T8152_H

int t8152_usb_prep(void);
int t8152_usb_handoff(const void *fdt);
int t8152_pcie_prep(void);
int t8152_n1_power(void);
int t8152_sdreader_power(void);

#endif
