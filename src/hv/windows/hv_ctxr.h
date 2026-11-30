/* SPDX-License-Identifier: MIT */

#ifndef HV_CTXR_H
#define HV_CTXR_H

#include "types.h"

/*
 * Pure bounds checks for running the Windows EL2 hypervisor under a kcbz=0
 * Mach-O Stage 1 with armed CTXR/CTRR windows:
 *  - At EL2, secondary CPUs may fetch instructions only inside CTXR_D.
 *  - At EL1/EL0, the rule inverts: fetching inside CTXR_A..D faults to EL2
 *    (ESR 0x8200000c), and storing into armed CTRR_C..D faults on secondaries.
 */
static inline bool hv_ctxr_ranges_overlap(u64 a_lo, u64 a_hi, u64 b_lo, u64 b_hi)
{
    return a_lo < a_hi && b_lo < b_hi && a_lo < b_hi && b_lo < a_hi;
}

static inline bool hv_ctxr_el2_code_confined(u64 code_lo, u64 code_hi, bool ctxr_d_armed,
                                             u64 ctxr_d_lo, u64 ctxr_d_hi)
{
    if (code_hi <= code_lo)
        return false;
    if (!ctxr_d_armed)
        return true;
    return ctxr_d_hi > ctxr_d_lo && code_lo >= ctxr_d_lo && code_hi <= ctxr_d_hi;
}

static inline bool hv_ctxr_guest_ram_clear(u64 guest_lo, u64 guest_size, bool range_armed,
                                           u64 range_lo, u64 range_hi)
{
    if (!guest_size || guest_lo > UINT64_MAX - guest_size)
        return false;
    if (!range_armed)
        return true;
    return !hv_ctxr_ranges_overlap(guest_lo, guest_lo + guest_size, range_lo, range_hi);
}

#endif
