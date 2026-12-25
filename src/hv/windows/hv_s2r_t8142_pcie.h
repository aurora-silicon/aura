/* SPDX-License-Identifier: MIT */
/*
 * The M5's (T8142) PCIe block around a sleep of the SoC: the SSD's lane and the radio's port hang
 * off one shared PHY, and all of it loses its power.  Down stops the radio's port, the PHY, its
 * PLLs and the block's way into the fabric, then takes the domains off.  Up gives the domains
 * back; the PHY and the root complex are then set up as at boot, which is j813_n1.c's.
 *
 * Follows the Linux sleep driver (drivers/soc/apple/sleep.c, GPL-2.0-only OR MIT).  Its way down
 * has run on a J815.
 *
 * The caller has the SSD's coprocessor stopped with nothing in flight and the radio's driver
 * quiet, and puts this where hv_s2r_t8142_commit.h says "PCIe down" and "PCIe up".  After up it
 * calls hv_windows_n1_after_sleep() if @fabric is set.  The radio stays in reset until its driver
 * asks for the link (hv_windows_n1_relink_hvc()).
 *
 * Ways this can go wrong, and what is done about it:
 *
 *  1. A register behind a domain that is off does not answer, and that stalls the bus.  Each block
 *     is used only with all of the block's domains on.  pcie_ready() refuses a half-on block, and
     down() without it touches none of these registers.
 *  2. The radio's port was never set up, or its driver took it down already.  Then there is no
 *     link to stop: only its reset pin is driven.
 *  3. The port, the PHY or a PLL does not say it stopped.  Every wait ends; the first one that did
 *     not is noted and the rest goes on, since the power goes next whatever they say.
 *  4. The storage PHY's domains go while the PHY still asks for its clock.  They are left on then,
 *     and that is in @still_on.
 *  5. The block goes off with its fabric link enabled: the fabric keeps an error for it.  The
 *     enables are cleared first, and set again once their domain is back, before anything behind
 *     it is used.
 *  6. A domain that was off is switched on, or one that was on stays off.  Each gets back what it
 *     had; children after parents.  What did not come up is in @late and up() says so.
 *  7. The radio comes out of reset with no link to talk to.  Its pin is held low from before the
 *     power goes until after up(), and the hold is written again first thing on the way back.
 *  8. The sleep is called off after down.  up() is right then too, as long as the power was really
 *     gone: the PLLs only start again with it.  Down waits for that and notes in @still_on what
 *     did not go.
 *  9. The wrong machine: see 2 in hv_s2r_t8142.h.  10. The save area: see 7 there.
 */

#ifndef HV_S2R_T8142_PCIE_H
#define HV_S2R_T8142_PCIE_H

#include "hv_s2r_t8142.h"

/* As hv_s2r_t8142_windows[]: for the caller to compare with the ADT.  This file's own. */
extern const struct hv_s2r_t8142_window hv_s2r_t8142_pcie_windows[];
extern const size_t hv_s2r_t8142_pcie_window_count;

/* The block's domains, parents first; the bits of still_on and late. */
enum hv_s2r_t8142_pcie_domain {
    HV_S2R_T8142_PCIE_ANS,
    HV_S2R_T8142_PCIE_GP,
    HV_S2R_T8142_PCIE_SYS_GP,
    HV_S2R_T8142_PCIE_ST,
    HV_S2R_T8142_PCIE_SYS_ST,
    HV_S2R_T8142_PCIE_PHY_SW,
    HV_S2R_T8142_PCIE_AUS5_AON,
    HV_S2R_T8142_PCIE_AUS5,
    HV_S2R_T8142_PCIE_DOMAINS,
};

/* The waits on the way down; the bits of unanswered. */
enum hv_s2r_t8142_pcie_wait {
    HV_S2R_T8142_PCIE_WAIT_RESET,
    HV_S2R_T8142_PCIE_WAIT_DRAIN,
    HV_S2R_T8142_PCIE_WAIT_L1,
    HV_S2R_T8142_PCIE_WAIT_PHY_STATUS,
    HV_S2R_T8142_PCIE_WAIT_PIPE,
    HV_S2R_T8142_PCIE_WAIT_LANE_IDLE,
    HV_S2R_T8142_PCIE_WAIT_PORT_OFF,
    HV_S2R_T8142_PCIE_WAIT_CLK1,
    HV_S2R_T8142_PCIE_WAIT_CLK0,
    HV_S2R_T8142_PCIE_WAIT_PLL,
};

struct hv_s2r_t8142_pcie {
    uint32_t lowered;
    uint32_t ps[HV_S2R_T8142_PCIE_DOMAINS]; /* as the machine had them */
    uint32_t axi[2];
    uint32_t fabric; /* the shared block ran, and needs its setup again after up() */

    /* for the caller's log */
    uint32_t port_stopped; /* the radio's port had a link to stop */
    uint32_t pin_locked;   /* the reset pin does not take writes */
    uint32_t unanswered;   /* waits that ran out */
    uint32_t still_on;     /* domains that did not go off */
    uint32_t late;         /* domains that did not come back */
    uint32_t raise_late;   /* domains that did not come to full power for the stop */
};

/*
 * Whether the block can be taken through a sleep: its domains all on, or all off.  Part of it idle
 * or off is a state that down() cannot read its way out of; the caller does not sleep then.
 */
int hv_s2r_t8142_pcie_ready(const struct hv_s2r_t8142_io *io);

void hv_s2r_t8142_pcie_down(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io);

/* 0 with every domain back.  Does nothing if down() did not run, or the second time. */
int hv_s2r_t8142_pcie_up(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io);

#endif
