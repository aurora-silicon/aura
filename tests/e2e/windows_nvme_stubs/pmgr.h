/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once
#include "types.h"
#define PMGR_DIE_ID    GENMASK(31, 28)
#define PMGR_PS_ACTIVE 0xf
struct pmgr_gate {
    u32 entry;
    u16 id;
    u8 die;
    bool found;
    bool virt;
    const char *name;
    u64 psreg;
    u16 parent[2];
};
int pmgr_reset(int die, const char *name);
int pmgr_reset_held(int die, const char *name);
int pmgr_adt_is_powered(const char *path);
static inline int pmgr_name_is_powered(u32 die, const char *name)
{
    (void)die;
    (void)name;
    return 0;
}
static inline int pmgr_power_is_on(int die, const char *name)
{
    (void)die;
    (void)name;
    return 1;
}
/* nvme_prepare_wake_handoff() inspects T8142's ST0_AUS5 gate; the simulated T8152 never calls it. */
static inline int pmgr_device_count(void) { return 0; }
static inline int pmgr_device_at(u32 index, struct pmgr_gate *gate)
{
    (void)index;
    (void)gate;
    return -1;
}
