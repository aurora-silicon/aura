/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef DISPLAY_ROUTE_H
#define DISPLAY_ROUTE_H

#include "types.h"

/* Sized as the fields of display_config_t (dcp.h) they are copied into. */
#define DISPLAY_ROUTE_PATH  24
#define DISPLAY_ROUTE_ALIAS 8

/* The display engine and output of a dedicated DP-to-HDMI port, as the ADT describes them. */
struct display_route {
    char dcp[DISPLAY_ROUTE_PATH];          /* the engine's DCP */
    char dcp_dart[DISPLAY_ROUTE_PATH];     /* its DCP's DART */
    char disp_dart[DISPLAY_ROUTE_PATH];    /* its display subsystem's DART */
    char dptx_phy[DISPLAY_ROUTE_PATH];     /* the DPTX PHY behind the converter */
    char dp2hdmi_gpio[DISPLAY_ROUTE_PATH]; /* the converter's power and HPD functions */
    char pmgr_dev[DISPLAY_ROUTE_PATH];     /* the engine's processor, the device it resets */
    char dcp_alias[DISPLAY_ROUTE_ALIAS];   /* the engine's node name */
    u32 source;                            /* the crossbar input the PHY selects */
    u8 die;
};

enum display_route_result {
    DISPLAY_ROUTE_FOUND = 0,
    DISPLAY_ROUTE_NONE = -1,      /* no HDMI PHY, or the internal engine drives a panel */
    DISPLAY_ROUTE_MALFORMED = -2, /* the ADT's description is incomplete or too long */
    DISPLAY_ROUTE_UNPOWERED = -3, /* the PHY, or the engine on its source, was not left powered */
    DISPLAY_ROUTE_AMBIGUOUS = -4, /* more than one HDMI PHY, or DCP on the PHY's source */
    DISPLAY_ROUTE_UNROUTED = -5,  /* the PHY's source is no DCP's crossbar input */
};

/*
 * Which display engine drives the dedicated HDMI port, from the ADT and the PHY's state: the
 * DPTX PHY that has a DP-to-HDMI converter (dp2hdmi-gpio-parent), the display crossbar in front
 * of it (dp-switch-parent), and the DCP (device_type "dcp") on the crossbar input
 * (dp-switch-ufp-endpoint into its ufp-endpoints) that the PHY was left selecting, less its
 * source-select-offset: the engine the boot loader drove the port from. That engine must still
 * be on. Only machines whose internal engine has no panel (/arm-io/disp0 carries "external") are
 * routed this way.
 */
int display_route_hdmi(struct display_route *route);

#endif
