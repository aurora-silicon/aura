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
    DISPLAY_ROUTE_NONE = -1,      /* no HDMI PHY it drives on die 0, or an internal panel */
    DISPLAY_ROUTE_MALFORMED = -2, /* the ADT's description is incomplete or too long */
    DISPLAY_ROUTE_AMBIGUOUS = -4, /* more than one HDMI PHY, or DCP on the lowest input */
    DISPLAY_ROUTE_UNROUTED = -5,  /* no DCP on any of the crossbar's inputs */
};

/*
 * Which display engine drives the dedicated HDMI port, from the ADT alone: the DPTX PHY that has
 * a DP-to-HDMI converter (dp2hdmi-gpio-parent) and that dptx_phy_init() drives (its
 * compatible), the display crossbar in front of it
 * (dp-switch-parent), and the DCP (device_type "dcp") on the lowest-numbered crossbar input
 * (dp-switch-ufp-endpoint into its ufp-endpoints) of the PHY's domain. The route's source is
 * that input plus the PHY's source-select-offset; the PHY driver selects it when it brings the
 * link up. Nothing the boot loader left (the PHY's source select, which engines are on) is used.
 * Only machines without an internal panel (/arm-io/disp0 absent or carrying "external") are
 * routed this way, and only a port on the first die.
 */
int display_route_hdmi(struct display_route *route);

#endif
