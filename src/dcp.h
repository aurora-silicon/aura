/* SPDX-License-Identifier: MIT */

#ifndef DCP_H
#define DCP_H

#include "adt_gpio.h"
#include "afk.h"
#include "asc.h"
#include "dart.h"
#include "rtkit.h"

#include "dcp/dpav_ep.h"
#include "dcp/dptx_port_ep.h"
#include "dcp/system_ep.h"

/* The fixed configurations are const; display.c fills one from the ADT (display_route.h). */
typedef struct {
    char dcp[24];
    char dcp_dart[24];
    char disp_dart[24];
    char dptx_phy[24];
    char dp2hdmi_gpio[24];
    char pmgr_dev[24];
    char dcp_alias[8];
    u32 dcp_index;
    u8 num_dptxports;
    u8 die;
} display_config_t;

typedef struct dcp_dev {
    dart_dev_t *dart_dcp;
    dart_dev_t *dart_disp;
    iova_domain_t *iovad_dcp;
    asc_dev_t *asc;
    rtkit_dev_t *rtkit;
    afk_epic_t *afk;
    dcp_system_if_t *system_ep;
    dcp_dpav_if_t *dpav_ep;
    dcp_dptx_if_t *dptx_ep;
    dptx_phy_t *phy;
    u32 die;
    u32 dp2hdmi_pwr_gpio;
    u32 hdmi_pwr_gpio;
    bool hpd_on_ap; /* the converter's HPD reaches an AP gpio (ADT function-hdmi_hpd) */
    bool dp2hdmi;   /* the dptx-phy feeds a DP-to-HDMI converter (cfg->dp2hdmi_gpio) */
    struct adt_gpio_pin hpd_pin; /* that gpio, reg 0 when it is not an AP-visible pin */
    bool hdmi_5v_was_on;         /* the connector's 5 V was on before this stage switched it */
} dcp_dev_t;

int dcp_connect_dptx(dcp_dev_t *dcp);
bool dcp_dptx_needs_ap_hpd(dcp_dev_t *dcp);
int dcp_hdmi_hpd_level(dcp_dev_t *dcp, bool needed);
int dcp_work(dcp_dev_t *dcp);

dcp_dev_t *dcp_init(const display_config_t *config);

int dcp_shutdown(dcp_dev_t *dcp, bool sleep);
int dcp_handoff(dcp_dev_t *dcp);
int dcp_hand_on(dcp_dev_t *dcp);
bool dcp_handed_on_live(void);
const struct rtkit_live_state *dcp_live_rtkit_state(void);
bool dcp_left_running(void);
u32 t8152_psd_state(u32 service);
bool dcp_init_left_quiesced(void);

#endif
