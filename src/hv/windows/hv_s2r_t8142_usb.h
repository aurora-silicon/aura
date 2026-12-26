/* SPDX-License-Identifier: MIT */
/*
 * The M5's (T8142) USB-C ports at a sleep of the SoC: what the firmware set up once for the guest's
 * xHCI driver, saved before the ports lose their power and set up again at the wake.
 *
 * A port is a USB controller (DWC3) behind two DARTs, a USB2 PHY and a switch for its SuperSpeed
 * lines (the pipe handler).  The loader and the UEFI firmware set them up at boot and the guest's
 * own xHCI driver knows only the controller's standard registers, so nobody else does it again:
 * after a sleep that driver finds a controller in reset behind a DART that blocks everything, and
 * gives the device up until a restart.  Linux's drivers do the same steps at every resume
 * (drivers/iommu/apple-dart.c, drivers/phy/apple/atc.c, drivers/usb/dwc3/dwc3-apple.c).
 *
 * The caller's order (hv_s2r_soc.c):
 *
 *     hv_s2r_t8142_usb_save()       after the last step that can call the sleep off, before
 *                                   hv_s2r_t8142_arm(): that and the steps after it change the
 *                                   ports' power words
 *   -- the sleep --
 *     hv_s2r_t8142_restore_late()   the ports' power words among others
 *     hv_s2r_t8142_usb_restore()    with the watchdog on, before any core runs the guest
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. The controller's registers do not answer in reset, and nothing of a port's does without its
 *     power.  save() looks at the power words first, then at the pipe handler, which has the
 *     controller's reset, and only then at the rest.
 *  2. A port that is not the guest's (the loader's own debug link, or one that was never handed
 *     over) is set up as a host.  Only one that runs as a host at the save is taken.
 *  3. The power words come back with the hardware's own gating on (AUTO_ENABLE), which arm() turns
 *     on for the sleep: an idle port would lose all of this again, later and unseen.  Each word
 *     goes back to what it was at the save, parents first, and is asked again if it did not come.
 *  4. The controller reaches memory through a DART that is not set up.  It is held in reset until
 *     both DARTs read back what they had.
 *  5. The SuperSpeed lines need a PHY that lost its setup too, which the guest's USB-C driver does
 *     again when it finds it gone.  Until then the switch goes where the firmware leaves it, to
 *     the dummy PHY, and the port runs at USB2 speed.
 *  6. The port did not lose anything.  Then it is left alone: a reset would only disturb it.
 *  7. A step does not take.  Every wait ends, the controller goes back into reset, and the step is
 *     in @failed.  The other port and the wake go on.
 *  8. The guest's driver expects the state of the xHCI registers from before the sleep.  They are
 *     not kept: the controller comes back as after a reset, with nothing running, which the xHCI
 *     standard has drivers expect of a controller that lost its power.
 *  9. The wrong machine: the caller fills a port from the ADT, and only for this chip's blocks.
 */

#ifndef HV_S2R_T8142_USB_H
#define HV_S2R_T8142_USB_H

#include "hv_s2r_t8142.h"

#define HV_S2R_T8142_USB_PORTS     4
#define HV_S2R_T8142_USB_WORDS     4  /* a port's power words */
#define HV_S2R_T8142_USB_SIDS      16 /* a DART's streams */
#define HV_S2R_T8142_USB_DART_REGS 16 /* both DARTs' settings from the ADT */
#define HV_S2R_T8142_USB_SETTINGS  32 /* the controller's and the pipe handler's */
#define HV_S2R_T8142_USB_CORE      9  /* the controller's registers that are kept */

/* What is used of each block, its settings too, for the caller to compare with the ADT. */
#define HV_S2R_T8142_USB_DWC_SIZE  0xe000
#define HV_S2R_T8142_USB_CFG_SIZE  0x4000
#define HV_S2R_T8142_USB_PIPE_SIZE 0x4000
#define HV_S2R_T8142_USB_PHY_SIZE  0x20
#define HV_S2R_T8142_USB_EVT_SIZE  0x4
#define HV_S2R_T8142_USB_DART_SIZE 0x1800

struct hv_s2r_t8142_usb_reg {
    uint64_t pa;
    uint32_t mask;
    uint32_t val;
};

/* A port as the ADT has it. */
struct hv_s2r_t8142_usb_port {
    uint64_t dwc, pipe, phy, evt, dart[2];
    uint64_t ps[HV_S2R_T8142_USB_WORDS]; /* its power words, children first */
    uint32_t ps_n;
    uint32_t sids;
    /* the DARTs' settings: what they held is kept, @val is not used */
    struct hv_s2r_t8142_usb_reg dart_regs[HV_S2R_T8142_USB_DART_REGS];
    uint32_t dart_regs_n;
    /* the controller's settings for a host, in the order they are applied */
    struct hv_s2r_t8142_usb_reg settings[HV_S2R_T8142_USB_SETTINGS];
    uint32_t settings_n;
};

enum hv_s2r_t8142_usb_step {
    HV_S2R_T8142_USB_OK = 0,
    HV_S2R_T8142_USB_POWER, /* a power word did not come on */
    HV_S2R_T8142_USB_DART,
    HV_S2R_T8142_USB_RELEASE,
    HV_S2R_T8142_USB_PHY,
    HV_S2R_T8142_USB_ID, /* the controller does not answer as itself */
    HV_S2R_T8142_USB_RESET,
    HV_S2R_T8142_USB_HOST, /* it is not a host again */
};

/* A few registers of a port, for the caller's log; @cmd and @sts are the xHCI's, 0 in reset. */
struct hv_s2r_t8142_usb_look {
    uint32_t aon, mux, nso, usbctl, ctl, ttbr, tcr, streams, cmd, sts;
};

struct hv_s2r_t8142_usb_state {
    uint32_t ps[HV_S2R_T8142_USB_WORDS];
    uint32_t phy_sig, phy_tune, phy_misc;
    uint32_t dart_regs[HV_S2R_T8142_USB_DART_REGS];
    uint32_t ttbr[2][HV_S2R_T8142_USB_SIDS];
    uint32_t tcr[2][HV_S2R_T8142_USB_SIDS];
    uint32_t streams[2];
    uint32_t id;
    uint32_t core[HV_S2R_T8142_USB_CORE];
    struct hv_s2r_t8142_usb_look slept, woke, now;
};

struct hv_s2r_t8142_usb {
    struct hv_s2r_t8142_usb_state port[HV_S2R_T8142_USB_PORTS];
    uint32_t saved; /* ports restore() has to look at */

    /* for the caller's log, by port */
    uint32_t unpowered; /* a power word was not on at the save: not saved (1) */
    uint32_t kept;      /* 6 */
    uint32_t restored;
    uint8_t failed[HV_S2R_T8142_USB_PORTS];   /* enum hv_s2r_t8142_usb_step */
    uint16_t differs[HV_S2R_T8142_USB_PORTS]; /* kept registers that read back different */
};

/* @ports: by the ADT's number; one that is not there has no @dwc. */
void hv_s2r_t8142_usb_save(struct hv_s2r_t8142_usb *u, const struct hv_s2r_t8142_io *io,
                           const struct hv_s2r_t8142_usb_port ports[HV_S2R_T8142_USB_PORTS]);
/* 0, or -1 with a port in @failed.  Does nothing without a save, or the second time. */
int hv_s2r_t8142_usb_restore(struct hv_s2r_t8142_usb *u, const struct hv_s2r_t8142_io *io,
                             const struct hv_s2r_t8142_usb_port ports[HV_S2R_T8142_USB_PORTS]);

#endif
