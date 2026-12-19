/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef DCP_ATC_PHY_H
#define DCP_ATC_PHY_H

#include "../types.h"

typedef struct atc_phy atc_phy_t;
struct dptx_drive_settings;

/* T8152/J873g rear USB-C ports (ATC0/ATC1/ATC3), 2-lane and 4-lane DisplayPort. */
const char *atc_phy_find_port(void);
atc_phy_t *atc_phy_init(const char *path);
int atc_phy_activate(atc_phy_t *phy);
int atc_phy_set_link_rate(atc_phy_t *phy, u32 rate);
int atc_phy_set_route(atc_phy_t *phy, bool enable);
int atc_phy_set_drive_settings(atc_phy_t *phy, const struct dptx_drive_settings *settings,
                               u32 count);
u32 atc_phy_dcp_output(const atc_phy_t *phy);
u32 atc_phy_max_lanes(const atc_phy_t *phy);
int atc_phy_deactivate(atc_phy_t *phy);
void atc_phy_shutdown(atc_phy_t *phy);

#endif
