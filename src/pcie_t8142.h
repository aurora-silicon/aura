/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef PCIE_T8142_H
#define PCIE_T8142_H

#include "types.h"

/* Train the T8142 radio's PCIe link before Linux; disables the ECAM host on failure. */
int t8142_radio_prepare(void *dt);

/* Explicit Windows handoff only; caller validates the live ADT/resources. */
int j813_n1_validate_windows(void);
int j813_n1_prepare_fabric_windows(void);
int j813_n1_prepare_fabric_acquired_windows(void);
/* port_ready permits full drain only after known port/root setup completed. */
int j813_n1_finish_windows(bool *port_ready);
int j813_n1_relink_windows(bool *port_ready);
int j813_n1_fabric_after_sleep_windows(void);

#endif
