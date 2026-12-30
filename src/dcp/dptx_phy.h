/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef DCP_DPTX_PHY_H
#define DCP_DPTX_PHY_H

#include "../types.h"

typedef struct dptx_phy dptx_phy_t;

typedef struct dptx_drive_settings {
    u32 format;
    u32 voltage;
    u32 pre_emphasis;
} dptx_drive_settings_t;

/* The T8152 DPTX tunable groups in the ADT and where each group starts in the
 * core register block (regs[0]), in the order they are applied. */
struct dptx_t8152_tunable {
    const char *name;
    u32 offset;
};
#define DPTX_T8152_TUNABLES 16
extern const struct dptx_t8152_tunable dptx_t8152_tunables[DPTX_T8152_TUNABLES];

int dptx_phy_activate(dptx_phy_t *phy);
int dptx_phy_deactivate(dptx_phy_t *phy);
int dptx_phy_set_route(dptx_phy_t *phy, bool enable);
int dptx_phy_set_active_lane_count(dptx_phy_t *phy, u32 num_lanes);
u32 dptx_phy_get_active_lane_count(dptx_phy_t *phy);
int dptx_phy_set_drive_settings(dptx_phy_t *phy, const dptx_drive_settings_t *settings, u32 count);
int dptx_phy_set_link_rate(dptx_phy_t *phy, u32 link_rate);
u32 dptx_phy_max_link_rate(dptx_phy_t *phy);
u32 dptx_phy_max_lane_count(dptx_phy_t *phy);
bool dptx_phy_single_rate(dptx_phy_t *phy);

u32 dptx_phy_dcp_output(dptx_phy_t *phy);

dptx_phy_t *dptx_phy_init(const char *phy_path, u32 dcp_index);
/* Whether dptx_phy_init() drives the PHY at ADT node @node (its compatible) */
bool dptx_phy_drives(int node);

/*
 * The display crossbar source a dedicated DPTX PHY was left set to by an earlier owner (the boot
 * loader), read without changing anything: 0 and the source in *source, -1 if the PHY has no
 * source select or its registers do not respond.
 */
int dptx_phy_inherited_source(const char *phy_path, u32 *source);
void dptx_phy_shutdown(dptx_phy_t *phy);

#endif /* DCP_DPTX_PHY_H */
