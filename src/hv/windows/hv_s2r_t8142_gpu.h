/* SPDX-License-Identifier: MIT */
/*
 * The M5's (T8142) GPU at a sleep of the SoC: its two coprocessors (GFX and GFX1) told to idle,
 * stopped, and their one power word lowered.  The Linux GPU driver's stop at the commit
 * (drivers/gpu/drm/asahi/g17/sleep.c, asahi_g17_commit_stop(); drivers/soc/apple/rtkit.c,
 * apple_rtkit_sleep_idle_polled(); drivers/soc/apple/mailbox.c, the ascwrap-v6 stop; GPL-2.0-only
 * OR MIT), which takes a J815 through a deep sleep and back.  The T8142 tree gives the GPU no PMP
 * request and the M5 runs without the SGX bridge, so neither step is here.
 *
 * Under Windows the GPU belongs to the guest's graphics driver (Glass AppleAgxWddm).  It votes for
 * a sleep only with nothing running and nothing queued, and from then on touches no register of
 * the GPU until it has taken the vote back.  Its firmware keeps running until this stop.
 *
 * The caller's order (hv_s2r_soc.c): after the SEP went down, the last step that can call the
 * sleep off, and before the PMP's stop, with every other core held and interrupts masked.  Nothing
 * here refuses: past the idle request the firmware cannot carry on, so the sleep goes on whatever
 * it answers.  There is no way back but the reset, and nothing to undo on it.
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. The GPU gates itself between frames, about 95 times a second, and reads partly off at a
 *     commit (0x244 on a J815).  Below full power its coprocessors' registers may not answer, and
 *     a read that stalls with interrupts masked ends at the watchdog.  So the domain is brought to
 *     full power, out of automatic management, and waited for, before anything else is read.
 *  2. It does not come to full power: its registers are not touched at all; the domain is only
 *     lowered (raise_late).
 *  3. Only full power counts as up.  A partly on domain (ACTUAL 4) is not.
 *  4. The domain reads full but is under automatic management: it could gate itself between that
 *     read and the next access.  Linux leaves that word as it is; here it is taken out of automatic
 *     management as well, which Linux's own stop does a moment later.
 *  5. A coprocessor's run bit is clear: the driver never started it, or an earlier sleep stopped
 *     it and the driver has not taken its vote back since.  It is not told anything, which would
 *     only wait for every timeout, and its run bit is left; its part of the report says so.
 *  6. GFX1 works for GFX: both are told to idle before either is stopped, GFX first.
 *  7. A coprocessor does not answer, answers something else, or does not read stopped: noted, and
 *     the rest still runs, the other coprocessor's idle too.  Every wait is bounded.
 *  8. Its last words raise an interrupt nobody takes: the mailbox's receive side goes off before
 *     its CPU does.
 *  9. The CPU's stop is two writes, the second clear of bit 5, as the Linux driver's for
 *     ascwrap-v6; the SSD's coprocessor gets a different pair (hv_s2r_ans.h 11).
 * 10. A notification is echoed that the GPU's firmware does not expect an answer to: OSLOG is not
 *     echoed (hv_s2r_ans_io.oslog_echo off), as in Linux for the GPU.
 * 11. The domain does not go off: noted (lower_late), and the commit goes on, as in Linux.
 * 12. The word's other bits: the floor (19:16) and the state of automatic management (27:24) are
 *     kept through all of it.  The word from before is for the report only; the guest's driver has
 *     its own copy, from before it voted.
 * 13. Who raises the domain after the sleep: the guest's driver, alone, as in Linux.  aura leaves
 *     it as it is.  Until then nobody may read behind it, which is the driver's side of the vote.
 * 14. The GPU is not where this file has it (another machine's ADT, a word that is not the one the
 *     query reads): the caller never calls this, and the query keeps blocking on the GPU
 *     (hv_soc_sleep.h 15).
 * 15. The guest's driver has already powered the GPU off: the word asks for nothing and reads
 *     nothing.  There is no firmware to stop, and a raise would only start the domain to take it
 *     down again, so the word is left alone.
 */

#ifndef HV_S2R_T8142_GPU_H
#define HV_S2R_T8142_GPU_H

#include "hv_s2r_ans.h"
#include "hv_s2r_t8142.h"

#define HV_S2R_T8142_GPU_ROLES 2 /* GFX, GFX1 */

/* The GPU's power word: one for both coprocessors.  Compared with the query's (14). */
#define HV_S2R_T8142_GPU_PS 0x580e80110ULL

/* Each ASC, /arm-io/gfx-asc and gfx1-asc reg[0], up to CPU_STATUS; for the caller to compare. */
extern const struct hv_s2r_t8142_window hv_s2r_t8142_gpu_windows[HV_S2R_T8142_GPU_ROLES];

struct hv_s2r_t8142_gpu {
    struct hv_s2r_ans role[HV_S2R_T8142_GPU_ROLES]; /* each one's idle, with its report */
    uint32_t entry;                                 /* the power word as the stop found it */
    uint32_t lowered;                               /* and as it left it */
    uint32_t stopped; /* bits by role: run bit set, and stopped here */
    bool ran;
    bool raise_late; /* 2 */
    bool lower_late; /* 11 */
};

/* @asc: each role's registers and mailbox; only the fields hv_s2r_ans_idle() uses, plus cpu_w32. */
void hv_s2r_t8142_gpu_stop(struct hv_s2r_t8142_gpu *g, const struct hv_s2r_t8142_io *io,
                           const struct hv_s2r_ans_io *const asc[HV_S2R_T8142_GPU_ROLES]);

#endif
