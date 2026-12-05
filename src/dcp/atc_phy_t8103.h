/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef DCP_ATC_PHY_T8103_H
#define DCP_ATC_PHY_T8103_H

#include "../types.h"

typedef struct atc_t8103_phy atc_t8103_phy_t;

/* Scan T8103 USB-C port controllers (hpm0/hpm1) for a connected DP Alt Mode sink.
 * Returns port index (0 or 1) on match, -1 otherwise. */
int atc_t8103_find_dp_port(void);

atc_t8103_phy_t *atc_t8103_phy_init(const char *path);
int atc_t8103_phy_activate(atc_t8103_phy_t *phy);
int atc_t8103_phy_deactivate(atc_t8103_phy_t *phy);
int atc_t8103_phy_set_link_rate(atc_t8103_phy_t *phy, u32 link_rate_mhz);
int atc_t8103_phy_set_route(atc_t8103_phy_t *phy, bool enable);
u32 atc_t8103_phy_dcp_output(const atc_t8103_phy_t *phy);
u32 atc_t8103_phy_max_lanes(const atc_t8103_phy_t *phy);
void atc_t8103_phy_shutdown(atc_t8103_phy_t *phy);

#endif /* DCP_ATC_PHY_T8103_H */
