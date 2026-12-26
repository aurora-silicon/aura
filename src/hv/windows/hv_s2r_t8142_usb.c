/* SPDX-License-Identifier: MIT */
/*
 * T8142's USB-C ports at a sleep of the SoC.  See hv_s2r_t8142_usb.h for the order and for what can
 * go wrong here.
 */

#include <stdbool.h>

#include "hv_s2r_t8142_ps.h"
#include "hv_s2r_t8142_usb.h"

/* The pipe handler */
#define PIPE_MUX          0x0c
#define PIPE_MUX_DATA     0x3U
#define PIPE_MUX_CLK      (0x7U << 4)
#define PIPE_MUX_DATA_DMY 0x2U
#define PIPE_MUX_CLK_DMY  (0x4U << 4)
#define PIPE_AON          0x1c
#define PIPE_AON_RESET_N  BIT32(0)
#define PIPE_AON_CLAMP    BIT32(4)
#define PIPE_NSO          0x20
#define PIPE_NSO_DUMMY_EN BIT32(15)
#define PIPE_NSO_HOLD     BIT32(16)

/* The USB2 PHY */
#define PHY_USBCTL       0x00
#define PHY_USBCTL_MODE  0x7U
#define PHY_USBCTL_RUN   0x2U
#define PHY_USBCTL_ISO   0x4U
#define PHY_CTL          0x04
#define PHY_CTL_RESET    BIT32(0)
#define PHY_CTL_PORT_RST BIT32(1)
#define PHY_CTL_APB_RSTN BIT32(2)
#define PHY_CTL_SIDDQ    BIT32(3)
#define PHY_CTL_ALL      0xfU
#define PHY_SIG          0x08
#define PHY_TUNE         0x18
#define PHY_MISC         0x1c
#define PHY_MISC_GATES   (BIT32(29) | BIT32(30))
#define PHY_EVT_ON       (BIT32(0) | BIT32(3))
#define PHY_SETTLE_US    5000 /* the eUSB2 repeater, as in Linux's atcphy_usb2_power_on() */

/* The DART (T8110's registers) */
#define DART_TLB      0x80
#define DART_TLB_BUSY BIT32(31)
#define DART_STREAMS  0xc00
#define DART_TCR(sid) (0x1000 + 4 * (sid))
#define DART_TTBR(s)  (0x1400 + 4 * (s))
#define DART_TLB_US   1000

/* The controller */
#define DWC_GSBUSCFG0     0xc100
#define DWC_GSBUSCFG1     0xc104
#define DWC_GCTL          0xc110
#define DWC_GCTL_PRTCAP   (0x3U << 12)
#define DWC_GCTL_HOST     (0x1U << 12)
#define DWC_GSNPSID       0xc120
#define DWC_GUSB2PHYCFG   0xc200
#define DWC_USB2_SUSPHY   BIT32(6)
#define DWC_GUSB3PIPECTL  0xc2c0
#define DWC_USB3_SUSPHY   BIT32(17)
#define DWC_GFLADJ        0xc630
#define DWC_DCTL          0xc704
#define DWC_DCTL_RUN      BIT32(31)
#define DWC_DCTL_CSFTRST  BIT32(30)
#define DWC_DCTL_LINK_REQ (0xfU << 5)
#define DWC_LINK_CFG0     0xcd38 /* Apple's own, as in dwc3-apple.c */
#define DWC_LINK_CFG1     0xcd3c
#define DWC_LINK_TIMERS   0xcd40
#define DWC_RESET_US      200000 /* ten times 20 ms in dwc3_core_soft_reset() */

/* The xHCI's own registers */
#define XHCI_CAPLENGTH 0xffU
#define XHCI_CMD       0x0
#define XHCI_STS       0x4

/*
 * What the firmware gave the controller besides the ADT's settings.  GCTL makes the port a host and
 * comes first.  The two of the PHYs come last: they let it suspend them, which its reset must not
 * find.
 */
static const uint16_t core_regs[HV_S2R_T8142_USB_CORE] = {
    DWC_GCTL,      DWC_LINK_CFG0, DWC_LINK_CFG1,    DWC_LINK_TIMERS, DWC_GSBUSCFG0,
    DWC_GSBUSCFG1, DWC_GFLADJ,    DWC_GUSB3PIPECTL, DWC_GUSB2PHYCFG,
};

static void clear_bits(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t bits)
{
    wr(io, pa, rd(io, pa) & ~bits);
}

static void put(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t mask, uint32_t val)
{
    wr(io, pa, (rd(io, pa) & ~mask) | (val & mask));
}

static void wait_us(const struct hv_s2r_t8142_io *io, uint32_t us)
{
    io->delay_us(io->ctx, us);
}

/* 1: the controller's registers may be read */
static bool released(uint32_t aon)
{
    return (aon & (PIPE_AON_RESET_N | PIPE_AON_CLAMP)) == PIPE_AON_RESET_N;
}

static void look(struct hv_s2r_t8142_usb_look *l, const struct hv_s2r_t8142_io *io,
                 const struct hv_s2r_t8142_usb_port *p)
{
    *l = (struct hv_s2r_t8142_usb_look){
        .aon = rd(io, p->pipe + PIPE_AON),
        .mux = rd(io, p->pipe + PIPE_MUX),
        .nso = rd(io, p->pipe + PIPE_NSO),
        .usbctl = rd(io, p->phy + PHY_USBCTL),
        .ctl = rd(io, p->phy + PHY_CTL),
        .ttbr = rd(io, p->dart[0] + DART_TTBR(0)),
        .tcr = rd(io, p->dart[0] + DART_TCR(0)),
        .streams = rd(io, p->dart[0] + DART_STREAMS),
    };
    if (released(l->aon)) {
        uint64_t op = p->dwc + (rd(io, p->dwc) & XHCI_CAPLENGTH);

        l->cmd = rd(io, op + XHCI_CMD);
        l->sts = rd(io, op + XHCI_STS);
    }
}

/* 1, 2 */
static bool port_save(struct hv_s2r_t8142_usb_state *s, const struct hv_s2r_t8142_io *io,
                      const struct hv_s2r_t8142_usb_port *p)
{
    look(&s->slept, io, p);
    if (!released(s->slept.aon) || (s->slept.usbctl & PHY_USBCTL_MODE) != PHY_USBCTL_RUN ||
        (rd(io, p->dwc + DWC_GCTL) & DWC_GCTL_PRTCAP) != DWC_GCTL_HOST)
        return false;

    s->phy_sig = rd(io, p->phy + PHY_SIG);
    s->phy_tune = rd(io, p->phy + PHY_TUNE);
    s->phy_misc = rd(io, p->phy + PHY_MISC);
    for (uint32_t i = 0; i < p->dart_regs_n; i++)
        s->dart_regs[i] = rd(io, p->dart_regs[i].pa);
    for (uint32_t d = 0; d < COUNT_OF(p->dart); d++) {
        for (uint32_t sid = 0; sid < p->sids; sid++) {
            s->ttbr[d][sid] = rd(io, p->dart[d] + DART_TTBR(sid));
            s->tcr[d][sid] = rd(io, p->dart[d] + DART_TCR(sid));
        }
        s->streams[d] = rd(io, p->dart[d] + DART_STREAMS);
    }
    s->id = rd(io, p->dwc + DWC_GSNPSID);
    for (uint32_t i = 0; i < COUNT_OF(core_regs); i++)
        s->core[i] = rd(io, p->dwc + core_regs[i]);
    return true;
}

void hv_s2r_t8142_usb_save(struct hv_s2r_t8142_usb *u, const struct hv_s2r_t8142_io *io,
                           const struct hv_s2r_t8142_usb_port ports[HV_S2R_T8142_USB_PORTS])
{
    *u = (struct hv_s2r_t8142_usb){0};
    for (uint32_t n = 0; n < HV_S2R_T8142_USB_PORTS; n++) {
        const struct hv_s2r_t8142_usb_port *p = &ports[n];

        if (!p->dwc)
            continue;
        for (uint32_t i = 0; i < p->ps_n; i++) {
            u->port[n].ps[i] = rd(io, p->ps[i]);
            if (PS_ACTUAL(u->port[n].ps[i]) != PS_TARGET)
                u->unpowered |= BIT32(n);
        }
        if (!(u->unpowered & BIT32(n)) && port_save(&u->port[n], io, p))
            u->saved |= BIT32(n);
    }
}

/* 4: whether both DARTs hold what they held */
static bool dart_same(const struct hv_s2r_t8142_usb_state *s, const struct hv_s2r_t8142_io *io,
                      const struct hv_s2r_t8142_usb_port *p)
{
    for (uint32_t i = 0; i < p->dart_regs_n; i++)
        if ((rd(io, p->dart_regs[i].pa) ^ s->dart_regs[i]) & p->dart_regs[i].mask)
            return false;
    for (uint32_t d = 0; d < COUNT_OF(p->dart); d++) {
        if (rd(io, p->dart[d] + DART_STREAMS) != s->streams[d])
            return false;
        for (uint32_t sid = 0; sid < p->sids; sid++)
            if (rd(io, p->dart[d] + DART_TTBR(sid)) != s->ttbr[d][sid] ||
                rd(io, p->dart[d] + DART_TCR(sid)) != s->tcr[d][sid])
                return false;
    }
    return true;
}

static uint16_t core_differs(const struct hv_s2r_t8142_usb_state *s,
                             const struct hv_s2r_t8142_io *io,
                             const struct hv_s2r_t8142_usb_port *p)
{
    uint16_t differs = 0;

    for (uint32_t i = 0; i < COUNT_OF(core_regs); i++)
        if (rd(io, p->dwc + core_regs[i]) != s->core[i])
            differs |= (uint16_t)BIT32(i);
    return differs;
}

/* 6 */
static bool port_kept(const struct hv_s2r_t8142_usb_state *s, const struct hv_s2r_t8142_io *io,
                      const struct hv_s2r_t8142_usb_port *p)
{
    const struct hv_s2r_t8142_usb_look *a = &s->slept, *b = &s->woke;

    return released(b->aon) && a->mux == b->mux && a->nso == b->nso && a->usbctl == b->usbctl &&
           a->ctl == b->ctl && dart_same(s, io, p) && !core_differs(s, io, p);
}

/* 1, 4, 7: reset first, as atcphy_dwc3_reset_assert() */
static void hold(const struct hv_s2r_t8142_io *io, const struct hv_s2r_t8142_usb_port *p)
{
    clear_bits(io, p->pipe + PIPE_AON, PIPE_AON_RESET_N);
    set_bits(io, p->pipe + PIPE_AON, PIPE_AON_CLAMP);
    wait_us(io, 10);
}

/* 0, or -1 when a flush did not end */
static int dart_flush(const struct hv_s2r_t8142_io *io, uint64_t dart)
{
    wr(io, dart + DART_TLB, 0); /* all streams */
    return wait_for(io, dart + DART_TLB, DART_TLB_BUSY, 0, DART_TLB_US);
}

static int dart_back(const struct hv_s2r_t8142_usb_state *s, const struct hv_s2r_t8142_io *io,
                     const struct hv_s2r_t8142_usb_port *p)
{
    int ret = 0;

    for (uint32_t i = 0; i < p->dart_regs_n; i++)
        put(io, p->dart_regs[i].pa, p->dart_regs[i].mask, s->dart_regs[i]);
    for (uint32_t d = 0; d < COUNT_OF(p->dart); d++) {
        for (uint32_t sid = 0; sid < p->sids; sid++)
            wr(io, p->dart[d] + DART_TCR(sid), 0);
        for (uint32_t sid = 0; sid < p->sids; sid++)
            wr(io, p->dart[d] + DART_TTBR(sid), s->ttbr[d][sid]);
        ret |= dart_flush(io, p->dart[d]);
        wr(io, p->dart[d] + DART_STREAMS, s->streams[d]);
        for (uint32_t sid = 0; sid < p->sids; sid++)
            wr(io, p->dart[d] + DART_TCR(sid), s->tcr[d][sid]);
        ret |= dart_flush(io, p->dart[d]);
    }
    return ret || !dart_same(s, io, p) ? -1 : 0;
}

/* 5: the clock leaves its source before the data lines move, and comes back after */
static void pipe_to_dummy(const struct hv_s2r_t8142_io *io, const struct hv_s2r_t8142_usb_port *p)
{
    put(io, p->pipe + PIPE_MUX, PIPE_MUX_CLK, 0);
    wait_us(io, 10);
    put(io, p->pipe + PIPE_MUX, PIPE_MUX_DATA, PIPE_MUX_DATA_DMY);
    wait_us(io, 10);
    put(io, p->pipe + PIPE_MUX, PIPE_MUX_CLK, PIPE_MUX_CLK_DMY);
    wait_us(io, 10);
    put(io, p->pipe + PIPE_NSO, PIPE_NSO_HOLD | PIPE_NSO_DUMMY_EN, PIPE_NSO_DUMMY_EN);
}

/* Off, whatever the wake left, with its settings back; the controller is still in reset. */
static void phy_off(const struct hv_s2r_t8142_usb_state *s, const struct hv_s2r_t8142_io *io,
                    const struct hv_s2r_t8142_usb_port *p)
{
    put(io, p->phy + PHY_USBCTL, PHY_USBCTL_MODE, PHY_USBCTL_ISO);
    wait_us(io, 10);
    put(io, p->phy + PHY_CTL, PHY_CTL_ALL, PHY_CTL_RESET | PHY_CTL_PORT_RST | PHY_CTL_SIDDQ);
    wait_us(io, 10);
    wr(io, p->phy + PHY_TUNE, s->phy_tune);
}

/* As Linux's atcphy_usb2_power_on() */
static int phy_on(const struct hv_s2r_t8142_usb_state *s, const struct hv_s2r_t8142_io *io,
                  const struct hv_s2r_t8142_usb_port *p)
{
    static const uint32_t down[] = {PHY_CTL_SIDDQ, PHY_CTL_RESET, PHY_CTL_PORT_RST};

    wr(io, p->phy + PHY_SIG, s->phy_sig);
    wait_us(io, 10);
    for (uint32_t i = 0; i < COUNT_OF(down); i++) {
        clear_bits(io, p->phy + PHY_CTL, down[i]);
        wait_us(io, 10);
    }
    set_bits(io, p->evt, PHY_EVT_ON);
    wait_us(io, 10);
    set_bits(io, p->phy + PHY_CTL, PHY_CTL_APB_RSTN);
    wait_us(io, 10);
    wr(io, p->phy + PHY_MISC, s->phy_misc & ~PHY_MISC_GATES);
    wait_us(io, PHY_SETTLE_US);
    wr(io, p->phy + PHY_USBCTL, PHY_USBCTL_RUN);

    return (rd(io, p->phy + PHY_USBCTL) & PHY_USBCTL_MODE) == PHY_USBCTL_RUN &&
                   (rd(io, p->phy + PHY_CTL) & PHY_CTL_ALL) == PHY_CTL_APB_RSTN
               ? 0
               : -1;
}

/* As dwc3_core_soft_reset(), which runs before the port is made a host */
static int core_reset(const struct hv_s2r_t8142_io *io, const struct hv_s2r_t8142_usb_port *p)
{
    uint32_t dctl;

    clear_bits(io, p->dwc + DWC_GUSB3PIPECTL, DWC_USB3_SUSPHY);
    clear_bits(io, p->dwc + DWC_GUSB2PHYCFG, DWC_USB2_SUSPHY);
    dctl = rd(io, p->dwc + DWC_DCTL) & ~(DWC_DCTL_RUN | DWC_DCTL_LINK_REQ);
    wr(io, p->dwc + DWC_DCTL, dctl | DWC_DCTL_CSFTRST);
    return wait_for(io, p->dwc + DWC_DCTL, DWC_DCTL_CSFTRST, 0, DWC_RESET_US);
}

static enum hv_s2r_t8142_usb_step port_restore(struct hv_s2r_t8142_usb_state *s,
                                               const struct hv_s2r_t8142_io *io,
                                               const struct hv_s2r_t8142_usb_port *p)
{
    hold(io, p);
    if (dart_back(s, io, p))
        return HV_S2R_T8142_USB_DART;
    pipe_to_dummy(io, p);
    phy_off(s, io, p);

    clear_bits(io, p->pipe + PIPE_AON, PIPE_AON_CLAMP);
    set_bits(io, p->pipe + PIPE_AON, PIPE_AON_RESET_N);
    if (!released(rd(io, p->pipe + PIPE_AON)))
        return HV_S2R_T8142_USB_RELEASE;
    if (phy_on(s, io, p))
        return HV_S2R_T8142_USB_PHY;

    if (rd(io, p->dwc + DWC_GSNPSID) != s->id)
        return HV_S2R_T8142_USB_ID;
    if (core_reset(io, p))
        return HV_S2R_T8142_USB_RESET;
    wr(io, p->dwc + core_regs[0], s->core[0]);
    for (uint32_t i = 0; i < p->settings_n; i++)
        put(io, p->settings[i].pa, p->settings[i].mask, p->settings[i].val);
    for (uint32_t i = 1; i < COUNT_OF(core_regs); i++)
        wr(io, p->dwc + core_regs[i], s->core[i]);
    if ((rd(io, p->dwc + DWC_GCTL) & DWC_GCTL_PRTCAP) != DWC_GCTL_HOST)
        return HV_S2R_T8142_USB_HOST;
    return HV_S2R_T8142_USB_OK;
}

int hv_s2r_t8142_usb_restore(struct hv_s2r_t8142_usb *u, const struct hv_s2r_t8142_io *io,
                             const struct hv_s2r_t8142_usb_port ports[HV_S2R_T8142_USB_PORTS])
{
    int ret = 0;

    for (uint32_t n = 0; n < HV_S2R_T8142_USB_PORTS; n++) {
        const struct hv_s2r_t8142_usb_port *p = &ports[n];
        struct hv_s2r_t8142_usb_state *s = &u->port[n];
        bool on = false;

        if (!(u->saved & BIT32(n)))
            continue;
        for (uint32_t tries = 0; tries < 2 && !on; tries++) { /* 3 */
            on = true;
            for (uint32_t i = p->ps_n; i-- > 0;)
                on &= !ps_restore(io, p->ps[i], s->ps[i]);
        }
        if (!on) {
            u->failed[n] = HV_S2R_T8142_USB_POWER;
            ret = -1;
            continue;
        }

        look(&s->woke, io, p);
        if (port_kept(s, io, p)) {
            u->kept |= BIT32(n);
            continue;
        }
        u->failed[n] = (uint8_t)port_restore(s, io, p);
        if (u->failed[n]) {
            hold(io, p); /* 7 */
            ret = -1;
        } else {
            u->restored |= BIT32(n);
            u->differs[n] = core_differs(s, io, p);
        }
        look(&s->now, io, p);
    }
    u->saved = 0;
    return ret;
}
