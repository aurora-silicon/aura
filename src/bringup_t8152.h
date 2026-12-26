/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef BRINGUP_T8152_H
#define BRINGUP_T8152_H

#include "types.h"

int t8152_usb_prep(void);
int t8152_usb_handoff(const void *fdt);
/*
 * Ahead of t8152_usb_handoff(), with the same device tree: do its part with the port controllers up
 * to the 0.3 s it waits for their cold resets. Not from a proxy session, whose host may still need
 * them. Whoever wants the controllers instead of that handoff calls the wait first.
 */
void t8152_usb_reset_early(const void *fdt);
void t8152_usb_reset_early_wait(void);
int t8152_pcie_prep(void);
int t8152_n1_power(void);
int t8152_sdreader_power(void);

#endif
