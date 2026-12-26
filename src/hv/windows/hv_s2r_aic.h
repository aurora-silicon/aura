/* SPDX-License-Identifier: MIT */
/*
 * The interrupt controller (AICv3) around a sleep of the SoC.  Under aura, Windows owns the AIC
 * itself: it sets each line's target and configuration and masks and unmasks lines as it likes.
 * The sleep takes the AIC's power, and with it all of that.  Windows never learns that a sleep
 * happened, so aura puts back on its behalf what the controller had a moment before.
 *
 * Follows the Linux driver's save and restore for a firmware-driven sleep
 * (drivers/irqchip/irq-apple-aic.c, GPL-2.0-only OR MIT; T8142 is one of its fw_suspend AICs):
 * the three global words, every line's configuration word, all lines masked for the last steps,
 * and the masks given back after.  Linux takes the masks from its IRQ core's books; aura has no
 * such books for Windows, so the mask words are read before and written back as they were.
 *
 * The caller has every other core held at EL2 (hv_s2r_cpu.h).
 *
 * Ways this can go wrong, and what is done about it:
 *
 *  1. aura's view of the AIC is not what this expects: no AIC, an AIC1 or AIC2, no dies or more
 *     than it can keep, or a die's blocks that do not fit in its stride.  save() refuses then,
 *     touches nothing, and the caller refuses the sleep.
 *  2. The configuration words do not fit the caller's buffer.  Refused the same way, before
 *     anything is masked.
 *  3. A line comes back with no target, or with another one: it goes to no core, or to the wrong
 *     one, and its device's driver waits forever.  Every configuration word is read before and
 *     written back after if it differs.  The test wipes the controller and compares.
 *  4. A line raises during the last steps.  It would end the last WFI early, with interrupts off
 *     too.  Every line is masked before the commit, and the caller takes events with take().
 *  5. A line comes back unmasked that Windows had masked: an interrupt its driver is not ready
 *     for.  Or masked that Windows had unmasked: its device is never served again, which is the
 *     same hang as 3.  The mask words come back exactly as they were, including lines whose
 *     events take() took (taking an event masks its line).
 *  6. The wake source's own line.  Its event is taken by aura in the last WFI and Windows never
 *     sees it.  The line is level: unmasked again by restore(), it raises again, now to Windows.
 *  7. A line is set up while it can already fire: its old or empty target catches it.  Every line
 *     is masked first, the configuration goes back, and only then are lines unmasked.
 *  8. The controller as a whole stays off after the reset (its config word's enable bit), and no
 *     line reaches any core.  The global words go back first, the config word last of them, as
 *     in Linux.  They are written only if they differ, so a sleep that did not happen changes
 *     nothing that is live.
 *  9. Lines raised by software are lost in the sleep.  Linux clears them all; so does this.
 *     How many were set is in @sw_lost for the caller's log, since restoring them would raise
 *     interrupts that may no longer be wanted.
 * 10. An event that never stops (a line that cannot be masked): take() ends after a bound.
 * 11. restore() without a save, or twice: it does nothing.  The caller's abort path calls it
 *     whatever happened.
 * 12. The save area is read after the reset: the caller keeps it, with @cfg, in memory the sleep
 *     preserves and cleans it from the caches.  See 7 in hv_s2r_t8142.h.
 * 13. An access outside the controller's own words, or to the per-core IPI words, which aura
 *     uses: the test fails on any access it does not expect.
 *
 * Register access goes through hv_s2r_t8142_io so that the host test can stand in for the
 * hardware.
 */

#ifndef HV_S2R_AIC_H
#define HV_S2R_AIC_H

#include "hv_s2r_t8142.h"

#define HV_S2R_AIC_MAX_DIES  4
#define HV_S2R_AIC_MAX_IRQ   4096
#define HV_S2R_AIC_MAX_WORDS (HV_S2R_AIC_MAX_IRQ / 32)

/* The global words a sleep loses; the AIC's own, the same on AIC2 and AIC3 */
#define HV_S2R_AIC_CONFIG       0x0014
#define HV_S2R_AIC_TIMEOUT      0x0028
#define HV_S2R_AIC_CLUSTER_PRIO 0x0030

/* Where the words are, offsets from base; die n's are n * die_stride further on. */
struct hv_s2r_aic_layout {
    uint64_t base;
    uint32_t version;
    uint32_t nr_die;
    uint32_t nr_irq;  /* lines in use per die */
    uint32_t max_irq; /* lines the blocks are sized for */
    uint32_t die_stride;
    uint32_t event;
    uint32_t irq_cfg;
    uint32_t sw_set;
    uint32_t sw_clr;
    uint32_t mask_set;
    uint32_t mask_clr;
};

struct hv_s2r_aic {
    struct hv_s2r_aic_layout l;
    uint32_t config, timeout, cluster_prio;
    uint32_t *cfg; /* nr_die * nr_irq words, the caller's */
    uint32_t mask[HV_S2R_AIC_MAX_DIES][HV_S2R_AIC_MAX_WORDS];
    uint32_t sw_lost;  /* lines raised by software at the save */
    uint32_t taken;    /* events take() took */
    uint32_t restored; /* configuration and global words that had to be written back */
    int saved;
};

enum hv_s2r_aic_ret {
    HV_S2R_AIC_OK = 0,
    HV_S2R_AIC_BAD_LAYOUT = -1,
    HV_S2R_AIC_NO_ROOM = -2,
};

/*
 * Reads the global words, every configuration word into @cfg (@cfg_words long) and the mask
 * words, then masks every line.  Refuses (1, 2) without touching anything.
 */
int hv_s2r_aic_save(struct hv_s2r_aic *a, const struct hv_s2r_t8142_io *io,
                    const struct hv_s2r_aic_layout *l, uint32_t *cfg, uint32_t cfg_words);

/* Takes the events that are waiting, at most @max; how many it took. */
uint32_t hv_s2r_aic_take(struct hv_s2r_aic *a, const struct hv_s2r_t8142_io *io, uint32_t max);

/* Puts it all back (7, 8).  Nothing without a save, and only once. */
void hv_s2r_aic_restore(struct hv_s2r_aic *a, const struct hv_s2r_t8142_io *io);

#endif
