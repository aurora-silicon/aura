/* SPDX-License-Identifier: MIT */

#ifndef CTXR_EXEC_H
#define CTXR_EXEC_H

#include "types.h"

enum ctxr_range {
    CTXR_RANGE_A,
    CTXR_RANGE_B,
    CTXR_RANGE_C,
    CTXR_RANGE_D,
    CTRR_RANGE_C,
    CTRR_RANGE_D,
};

/*
 * An armed range as [start, end), or false if its bounds read as empty or invalid, cannot be read
 * here, or (for CTXR_A to CTXR_D) its cluster control register ACC_CTXR_*_CTL_EL2 reads with no
 * policy bits set below lock bits [63:62]. If reading ACC_CTXR_*_CTL_EL2 faults after valid bounds
 * were read, the range fails safe as armed.
 * Kept out of line: inlined copies cost Stage 1 room it doesn't have.
 */
__attribute__((noinline)) bool ctxr_range(enum ctxr_range range, u64 *start, u64 *end);
/* Secondaries can't execute outside the armed CTXR windows at EL2. Asks a secondary, once a boot.
 */
bool ctxr_exec_confined(void);
/* Whether this chip is expected to boot with a CTXR execute window (data/execute-window.json). */
bool ctxr_exec_expected(void);
/* The physical window the OS runs in at EL2, false if there is none to use. */
bool ctxr_exec_window(u64 *base, u64 *size);
/*
 * Ask for the window at the same address on every boot of this boot object (kboot's hib=1), before
 * the window is first looked up. False when it is too late for this boot.
 */
bool ctxr_exec_request_fixed_window(bool on);
/* Whether the window the OS gets is that fixed one. */
bool ctxr_exec_window_is_fixed(void);
/* False on a confined machine with no window, or with a probe still pending, having said why. */
bool ctxr_exec_os_may_start(void);
/*
 * Pre-check of the window ctxr_exec_window() will settle on, the fixed one when that was asked
 * for: *span is the largest kernel (text_offset + image_size) it holds, or UINT64_MAX with CTXR_D
 * not armed. False when CTXR_D is armed but has no usable window: no kernel may be placed. Latches
 * nothing and asks no secondary, so callers may use it before smp_start_secondaries().
 */
bool ctxr_exec_max_kernel_span(u64 *span);

#endif
