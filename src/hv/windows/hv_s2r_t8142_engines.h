/* SPDX-License-Identifier: MIT */
/*
 * The M5's (T8142) camera, neural and video engines at a sleep of the SoC: the look, right before
 * the commit, at whether their drivers powered them off.  The Linux sleep driver's list
 * (drivers/soc/apple/sleep.c, GPL-2.0-only OR MIT: t8142_gate_off) with the camera's own domains.
 *
 * Nothing here lowers anything.  Each engine runs its own firmware, which only its driver can
 * stop; the commit writes the engines' parent words off whatever is below them.
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. An engine's driver has no vote and keeps the engine on through a standby: under Modern
 *     Standby a device may never be told to leave D0.  The commit would take the domain away under
 *     a running processor.  Any word that is not off is a bit in the answer, and the caller does
 *     not sleep (HV_S2R_SOC_ENGINES).
 *  2. The camera's parent word reads off, or goes off at the commit, with one of its children
 *     still on.  Under Linux the sync receiver's (DPRX) alone, left on from boot, ended the commit
 *     in a watchdog reset.  So the children are looked at too, each with its own bit.
 *  3. A word reads its target, not its state: these can be under AUTO_ENABLE, or be written off
 *     and not get there.  Only ACTUAL counts, as in the Linux driver.
 *  4. A read that is not known to be safe, where nothing can take an SError.  The words the Linux
 *     sleep driver reads with the camera off are always read; the camera's CPU, CORE0 and FE only
 *     while its parent is on.  Below a parent that is off they cannot be on.
 */

#ifndef HV_S2R_T8142_ENGINES_H
#define HV_S2R_T8142_ENGINES_H

#include "hv_s2r_t8142.h"

/* The answer's bits.  They reach the guest (hv_s2r_soc_detail_word()): new ones only at the end. */
enum hv_s2r_t8142_engine {
    HV_S2R_T8142_ENGINE_ANE = 0,
    HV_S2R_T8142_ENGINE_ISP, /* the camera's parent */
    HV_S2R_T8142_ENGINE_AVD,
    HV_S2R_T8142_ENGINE_JPG,
    HV_S2R_T8142_ENGINE_VENC,
    HV_S2R_T8142_ENGINE_ISP_CPU,
    HV_S2R_T8142_ENGINE_ISP_CORE0,
    HV_S2R_T8142_ENGINE_ISP_FE,
    HV_S2R_T8142_ENGINE_ISP_DPRX,
    HV_S2R_T8142_ENGINE_ISP_STS0,
    HV_S2R_T8142_ENGINE_ISP_BE,
    HV_S2R_T8142_ENGINE_ISP_CLR,
    HV_S2R_T8142_ENGINES, /* at most 16 */
};

/* The engines' domains that are on now, bits as above; 0 when a sleep may go on. */
uint32_t hv_s2r_t8142_engines_on(const struct hv_s2r_t8142_io *io);

#endif
