/* SPDX-License-Identifier: MIT */
/*
 * T8142's camera, neural and video engines at a sleep of the SoC.  See hv_s2r_t8142_engines.h for
 * what can go wrong here.
 */

#include <stdbool.h>

#include "hv_s2r_t8142_engines.h"
#include "hv_s2r_t8142_ps.h"

static const struct {
    uint32_t word;
    bool below_isp; /* 4: read only while the camera's parent is on */
} engines[HV_S2R_T8142_ENGINES] = {
    [HV_S2R_T8142_ENGINE_ANE] = {0x2e8, false},
    [HV_S2R_T8142_ENGINE_ISP] = {0x2f8, false},
    [HV_S2R_T8142_ENGINE_AVD] = {0x310, false},
    [HV_S2R_T8142_ENGINE_JPG] = {0x2a0, false},
    [HV_S2R_T8142_ENGINE_VENC] = {0x298, false},
    [HV_S2R_T8142_ENGINE_ISP_CPU] = {0x4000, true},
    [HV_S2R_T8142_ENGINE_ISP_CORE0] = {0x4008, true},
    [HV_S2R_T8142_ENGINE_ISP_FE] = {0x4018, true},
    [HV_S2R_T8142_ENGINE_ISP_DPRX] = {0x4020, false},
    [HV_S2R_T8142_ENGINE_ISP_STS0] = {0x4030, false},
    [HV_S2R_T8142_ENGINE_ISP_BE] = {0x4048, false},
    [HV_S2R_T8142_ENGINE_ISP_CLR] = {0x4050, false},
};

uint32_t hv_s2r_t8142_engines_on(const struct hv_s2r_t8142_io *io)
{
    uint32_t on = 0;

    /* the camera's parent comes before its children in the table */
    for (unsigned int i = 0; i < HV_S2R_T8142_ENGINES; i++) {
        if (engines[i].below_isp && !(on & BIT32(HV_S2R_T8142_ENGINE_ISP)))
            continue;
        if (PS_ACTUAL(rd(io, PS_BASE + engines[i].word))) /* 3 */
            on |= BIT32(i);
    }
    return on;
}
