/* SPDX-License-Identifier: GPL-2.0 OR BSD-2-Clause */
#ifndef T6050_DPTX_H
#define T6050_DPTX_H

#include "../types.h"

/* The PLL core calibration values a board's ADT may give (absent or 0xffffffff: not set) */
enum {
    T6050_DCOCFG,
    T6050_DTCVREG,
    T6050_DTCCAL,
    T6050_DCDADJ,
    T6050_DLFCFG,
    T6050_RODCOROLEAKCOMP,
    T6050_NR_CAL
};

struct t6050_dptx {
    struct {
        u64 core, dptx;
    } regs;
    u32 cal[T6050_NR_CAL];
    bool cal_set[T6050_NR_CAL];
    u32 source_select; /* the display crossbar input this PHY takes */
    bool pclkdrv_select, active;
    u32 rate, active_lanes;
};

int t6050_activate(struct t6050_dptx *phy);
int t6050_deactivate(struct t6050_dptx *phy);
int t6050_reconfigure(struct t6050_dptx *phy, bool set_lanes, u32 lanes, bool set_rate, u32 rate);

#endif
