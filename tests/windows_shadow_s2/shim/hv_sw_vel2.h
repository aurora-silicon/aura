/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIM_HV_SW_VEL2_H
#define SHIM_HV_SW_VEL2_H

#include "types.h"

struct hv_pt_hw_info;

/* The host's fixed L0 map has no SW-vEL2 overlays. hv_pt_lookup_hw() already
 * returns the backing RAM and permissions that the reference walk sees. */
static inline void hv_sw_vel2_resolve_l0_ram(u64 l1_ipa, bool is_write, struct hv_pt_hw_info *l0)
{
    UNUSED(l1_ipa);
    UNUSED(is_write);
    UNUSED(l0);
}

#endif
