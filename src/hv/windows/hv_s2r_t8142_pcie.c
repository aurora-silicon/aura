/* SPDX-License-Identifier: MIT */
/*
 * T8142's PCIe block around a sleep of the SoC.  See hv_s2r_t8142_pcie.h for what the caller owes
 * and for what can go wrong here.
 *
 * Order and register use are those of the Linux sleep driver (drivers/soc/apple/sleep.c,
 * GPL-2.0-only OR MIT).
 */

#include "hv_s2r_t8142_pcie.h"
#include "hv_s2r_t8142_ps.h"

#define ECAM_BASE 0x1cb0000000ULL
#define PHY_BASE  0x48f020000ULL
#define PHY_IP    0x48f040000ULL
#define AXI_BASE  0x48e000000ULL
#define CLK_BASE  0x48d044000ULL
#define PORT_BASE 0x488028000ULL
#define LANE      0x48f010000ULL
#define GPIO_BASE 0x39a000000ULL

#define PMGR  "/arm-io/pmgr"
#define APCIE "/arm-io/apcie"

/* clang-format off */
const struct hv_s2r_t8142_window hv_s2r_t8142_pcie_windows[] = {
    {PMGR, 32, 0x380700000ULL, 0x0, 0x588},            /* power-state words */
    {APCIE, 0, ECAM_BASE, 0x728, 0x4},                 /* the radio's root port */
    {APCIE, 3, PHY_BASE, 0x0, 0x8},                    /* the shared PHY */
    {APCIE, 4, PHY_IP, 0x0, 0x90},
    {APCIE, 5, AXI_BASE, 0x104, 0x8},                  /* the block's link to the fabric */
    {APCIE, 6, CLK_BASE, 0x0, 0x4},                    /* its PLLs */
    {APCIE, 8, PORT_BASE, 0x0, 0x830},                 /* the radio's port */
    {APCIE, 10, LANE, 0x0, 0x4},
    {"/arm-io/gpio0", 0, GPIO_BASE, 0x300, 0x4},       /* the radio's reset pin */
};
const size_t hv_s2r_t8142_pcie_window_count = COUNT_OF(hv_s2r_t8142_pcie_windows);

static const uint32_t ps_words[HV_S2R_T8142_PCIE_DOMAINS] = {
    [HV_S2R_T8142_PCIE_ANS] = 0x300,      [HV_S2R_T8142_PCIE_GP] = 0x2f0,
    [HV_S2R_T8142_PCIE_SYS_GP] = 0x408,   [HV_S2R_T8142_PCIE_ST] = 0x410,
    [HV_S2R_T8142_PCIE_SYS_ST] = 0x520,   [HV_S2R_T8142_PCIE_PHY_SW] = 0x560,
    [HV_S2R_T8142_PCIE_AUS5_AON] = 0x578, [HV_S2R_T8142_PCIE_AUS5] = 0x580,
};
/* clang-format on */

#define PS_GPIO_WORD 0x120

#define BIT_ALL (BIT32(HV_S2R_T8142_PCIE_DOMAINS) - 1)

/* the radio's port */
#define PORT_PIPE_STS         (PORT_BASE + 0xa8)
#define PORT_PIPE_RESET       BIT32(0)
#define PORT_PIPE_IDLE        BIT32(16)
#define PORT_INTSTAT          (PORT_BASE + 0x100)
#define PORT_INTMSK           (PORT_BASE + 0x104)
#define PORT_PERST_GUARD      (PORT_BASE + 0x13c)
#define PORT_PERST_GUARD_ON   BIT32(8)
#define PORT_LINKSTS          (PORT_BASE + 0x208)
#define PORT_LINKSTS_PHY_ALL0 BIT32(12)
#define PORT_APPCLK           (PORT_BASE + 0x800)
#define PORT_APPCLK_EN        BIT32(0)
#define PORT_STATUS           (PORT_BASE + 0x804)
#define PORT_STATUS_READY     BIT32(0)
#define PORT_STATUS_RESET     BIT32(2)
#define PORT_OUTS             (PORT_BASE + 0x820)
#define PORT_PERST            (PORT_BASE + 0x82c)
#define PORT_PERST_OFF        BIT32(0)
#define PORT_PERST_IDLE       BIT32(16)
#define PORT_PERST_REQ        BIT32(24)

#define ROOT_DEBUG0  (ECAM_BASE + 0x728)
#define ROOT_LTSSM   0x3fU
#define ROOT_L1_IDLE 0x14U

/* PHY and lane control share their request bits */
#define CLK0REQ     BIT32(0)
#define CLK1REQ     BIT32(1)
#define CLK0ACK     BIT32(2)
#define CLK1ACK     BIT32(3)
#define PHY_RESET   BIT32(4)
#define PHY_UP      BIT32(27)
#define LANE_EN0    BIT32(9)
#define LANE_EN1    BIT32(10)
#define LANE_CGEN   BIT32(31)
#define LANE_HOLD   BIT32(4)
#define PHY_CTRL    (PHY_BASE + 0x0)
#define PHY_RUN     (PHY_BASE + 0x4)
#define PHY_RUN_EN  BIT32(0)
#define PHY_RUN_EN2 BIT32(4)

#define PHY_IP_38    (PHY_IP + 0x38)
#define PHY_IP_38_EN (0x3U << 26)
#define PHY_IP_8C    (PHY_IP + 0x8c)
#define PHY_IP_8C_OV (0xfU << 24)

#define AXI_EN(n) (AXI_BASE + 0x104 + 4 * (n))
#define AXI_EN_ON BIT32(0)

#define CLK_EN   BIT32(0)
#define CLK_OFF  BIT32(1)
#define CLK_OFF2 BIT32(2)
#define CLK_HOLD (0x3U << 3)
#define CLK_RUN  BIT32(5)
#define CLK_BUSY BIT32(31)

#define STOP_US 50000

#define PAD        (GPIO_BASE + 0x300)
#define PAD_LEVEL  0xfU /* mode and data */
#define PAD_LOW    0x2U /* an output, low */
#define PAD_LOCKED BIT32(21)

static void clear_bits(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t bits)
{
    wr(io, pa, rd(io, pa) & ~bits);
}

static void wait_us(const struct hv_s2r_t8142_io *io, uint32_t us)
{
    io->delay_us(io->ctx, us);
}

static uint64_t ps(uint32_t domain)
{
    return PS_BASE + ps_words[domain];
}

/* Bit per domain that has power (including AUTO_ENABLE domains); *off gets those at 0. */
static uint32_t domains_on(const struct hv_s2r_t8142_io *io, uint32_t *off)
{
    uint32_t on = 0;

    *off = 0;
    for (uint32_t i = 0; i < HV_S2R_T8142_PCIE_DOMAINS; i++) {
        uint32_t val = rd(io, ps(i));
        uint32_t state = PS_ACTUAL(val);

        if (state || (val & PS_AUTO_ENABLE))
            on |= BIT32(i);
        else
            *off |= BIT32(i);
    }
    return on;
}

static void stop_wait(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io,
                      enum hv_s2r_t8142_pcie_wait what, uint64_t pa, uint32_t mask, uint32_t want,
                      uint32_t us)
{
    if (wait_for(io, pa, mask, want, us))
        p->unanswered |= BIT32(what);
}

/* The radio in reset, whatever state its port is in. */
static void pin_hold(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io)
{
    uint32_t pad;

    if (!PS_ACTUAL(rd(io, PS_BASE + PS_GPIO_WORD)))
        return;
    pad = rd(io, PAD);
    p->pin_locked = !!(pad & PAD_LOCKED);
    wr(io, PAD, (pad & ~PAD_LEVEL) | PAD_LOW);
}

static void port_stop(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io)
{
    uint32_t us;

    if (!(rd(io, PORT_STATUS) & PORT_STATUS_READY))
        return;
    p->port_stopped = 1;

    stop_wait(p, io, HV_S2R_T8142_PCIE_WAIT_RESET, PORT_STATUS, PORT_STATUS_RESET,
              PORT_STATUS_RESET, 10000);
    /* drained once either count is down */
    for (us = 10000; us; us--) {
        uint32_t outs = rd(io, PORT_OUTS);

        if (!(outs & 0x1ff) || !(outs & 0xff0000))
            break;
        wait_us(io, 1);
    }
    if (!us)
        p->unanswered |= BIT32(HV_S2R_T8142_PCIE_WAIT_DRAIN);
    set_bits(io, PORT_PERST_GUARD, PORT_PERST_GUARD_ON);

    for (us = 5000; us; us--) {
        if ((rd(io, ROOT_DEBUG0) & ROOT_LTSSM) != ROOT_L1_IDLE)
            break;
        wait_us(io, 1);
    }
    if (!us)
        p->unanswered |= BIT32(HV_S2R_T8142_PCIE_WAIT_L1);
    stop_wait(p, io, HV_S2R_T8142_PCIE_WAIT_PHY_STATUS, PORT_LINKSTS, PORT_LINKSTS_PHY_ALL0,
              PORT_LINKSTS_PHY_ALL0, 5000);
    stop_wait(p, io, HV_S2R_T8142_PCIE_WAIT_PIPE, PORT_PIPE_STS, PORT_PIPE_RESET, PORT_PIPE_RESET,
              10000);

    set_bits(io, PORT_PERST, PORT_PERST_REQ);
    stop_wait(p, io, HV_S2R_T8142_PCIE_WAIT_LANE_IDLE, PORT_PIPE_STS, PORT_PIPE_IDLE,
              PORT_PIPE_IDLE, 2000);
    set_bits(io, PORT_PERST, PORT_PERST_IDLE);
    wait_us(io, 1);
    clear_bits(io, PORT_PERST, PORT_PERST_OFF);
    wait_us(io, 1);
    clear_bits(io, PORT_PERST, PORT_PERST_REQ);
    clear_bits(io, PORT_PERST_GUARD, PORT_PERST_GUARD_ON);

    clear_bits(io, LANE, LANE_CGEN);
    clear_bits(io, LANE, LANE_EN1);
    clear_bits(io, LANE, LANE_EN0);
    set_bits(io, LANE, LANE_HOLD);
    clear_bits(io, LANE, CLK0REQ);
    clear_bits(io, LANE, CLK1REQ);

    /* Linux #6973: mask all port interrupts via PORT_INTMSK (+0x104) before W1C clear. */
    wr(io, PORT_INTMSK, ~0U);
    wr(io, PORT_INTSTAT, ~0U);
    clear_bits(io, PORT_APPCLK, PORT_APPCLK_EN);
    stop_wait(p, io, HV_S2R_T8142_PCIE_WAIT_PORT_OFF, PORT_STATUS, PORT_STATUS_READY, 0, 250000);
}

static void phy_off(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io)
{
    set_bits(io, PHY_CTRL, PHY_UP);
    wait_us(io, 10);
    clear_bits(io, PHY_IP_38, PHY_IP_38_EN);
    set_bits(io, PHY_IP_8C, PHY_IP_8C_OV);
    wait_us(io, 5);
    set_bits(io, PHY_CTRL, PHY_RESET);
    wait_us(io, 1);
    clear_bits(io, PHY_CTRL, CLK1REQ);
    stop_wait(p, io, HV_S2R_T8142_PCIE_WAIT_CLK1, PHY_CTRL, CLK1ACK, 0, STOP_US);
    wait_us(io, 1);
    clear_bits(io, PHY_CTRL, CLK0REQ);
    stop_wait(p, io, HV_S2R_T8142_PCIE_WAIT_CLK0, PHY_CTRL, CLK0ACK, 0, STOP_US);
    wait_us(io, 1);
    clear_bits(io, PHY_CTRL, PHY_UP);
    wait_us(io, 10);
    clear_bits(io, PHY_RUN, PHY_RUN_EN2);
    clear_bits(io, PHY_RUN, PHY_RUN_EN);
}

/* Nothing starts them again but the block's power. */
static void pll_off(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io)
{
    wr(io, CLK_BASE, (rd(io, CLK_BASE) | CLK_HOLD) & ~CLK_RUN);
    set_bits(io, CLK_BASE, CLK_OFF);
    clear_bits(io, CLK_BASE, CLK_EN);
    stop_wait(p, io, HV_S2R_T8142_PCIE_WAIT_PLL, CLK_BASE, CLK_BUSY, 0, STOP_US);
    set_bits(io, CLK_BASE, CLK_OFF2);
    wr(io, CLK_BASE, (rd(io, CLK_BASE) & ~CLK_OFF) | CLK_EN);
}

int hv_s2r_t8142_pcie_ready(const struct hv_s2r_t8142_io *io)
{
    uint32_t off, on = domains_on(io, &off);

    return on == BIT_ALL || off == BIT_ALL;
}

static void shared_off(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io)
{
    port_stop(p, io);
    pin_hold(p, io);
    wait_us(io, 10);
    phy_off(p, io);

    /* The storage PHY's own domains go inside this window, and not under a running clock. */
    if (!(rd(io, PHY_CTRL) & CLK0REQ)) {
        set_bits(io, PHY_CTRL, PHY_UP);
        wait_us(io, 10);
        ps_lower(io, ps(HV_S2R_T8142_PCIE_AUS5));
        ps_lower(io, ps(HV_S2R_T8142_PCIE_AUS5_AON));
        clear_bits(io, PHY_CTRL, PHY_UP);
    }

    pll_off(p, io);
    for (uint32_t i = 0; i < COUNT_OF(p->axi); i++) {
        p->axi[i] = rd(io, AXI_EN(i));
        wr(io, AXI_EN(i), p->axi[i] & ~AXI_EN_ON);
    }
}

void hv_s2r_t8142_pcie_down(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io)
{
    uint32_t off, on = domains_on(io, &off), last = HV_S2R_T8142_PCIE_DOMAINS;

    *p = (struct hv_s2r_t8142_pcie){0};
    for (uint32_t i = 0; i < HV_S2R_T8142_PCIE_DOMAINS; i++)
        p->ps[i] = rd(io, ps(i));
    p->lowered = 1;
    p->fabric = on == BIT_ALL;

    if (p->fabric) {
        /*
         * Domains gated by AUTO_ENABLE come to full power before shared_off().  With one that
         * does not, no register of the block's is touched: its domains only go down, as in Linux.
         */
        for (uint32_t i = 0; i < HV_S2R_T8142_PCIE_DOMAINS; i++) {
            uint32_t cur = rd(io, ps(i));
            if (PS_ACTUAL(cur) != PS_TARGET &&
                ps_restore(io, ps(i), (cur & ~PS_AUTO_ENABLE) | PS_TARGET))
                p->raise_late |= BIT32(i);
        }
        p->fabric = !p->raise_late;
    }
    if (p->fabric) {
        shared_off(p, io);
        last = HV_S2R_T8142_PCIE_AUS5_AON;
    } else {
        pin_hold(p, io);
    }
    while (last--)
        if (!(off & BIT32(last)))
            ps_lower(io, ps(last));

    for (uint32_t i = HV_S2R_T8142_PCIE_DOMAINS; i--;)
        if (wait_for(io, ps(i), PS_ACTUAL_MASK, 0, PS_TIMEOUT_US))
            p->still_on |= BIT32(i);
}

int hv_s2r_t8142_pcie_up(struct hv_s2r_t8142_pcie *p, const struct hv_s2r_t8142_io *io)
{
    if (!p->lowered)
        return 0;
    p->lowered = 0;

    pin_hold(p, io);
    for (uint32_t i = 0; i < HV_S2R_T8142_PCIE_DOMAINS; i++) {
        uint32_t saved = p->ps[i];

        if (!(saved & PS_TARGET) && !(saved & PS_AUTO_ENABLE))
            continue;
        /*
         * Match Linux apple_sleep_raise_apcie_gen4(): raise all active PCIe domains with
         * PS_AUTO_ENABLE cleared and wait for PS_ACTUAL == 0xf so j813_n1_fabric() never
         * races with hardware auto-gating. Re-apply PS_AUTO_ENABLE after AXI enables.
         */
        if (ps_restore(io, ps(i), (saved & ~PS_AUTO_ENABLE) | PS_TARGET))
            p->late |= BIT32(i);
        if (i == HV_S2R_T8142_PCIE_SYS_GP && p->fabric) {
            for (uint32_t n = 0; n < COUNT_OF(p->axi) && !p->late; n++)
                if (p->axi[n] & AXI_EN_ON)
                    set_bits(io, AXI_EN(n), AXI_EN_ON);
        }
        if (saved & PS_AUTO_ENABLE)
            set_bits(io, ps(i), PS_AUTO_ENABLE);
    }
    return p->late ? -1 : 0;
}
