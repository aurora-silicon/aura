# SPDX-License-Identifier: MIT
"""The M5's PCIe block around a sleep of the SoC (src/hv/windows/hv_s2r_t8142_pcie.h), simulated.

The model has the block's eight domains with their parents, and registers that may only be used
with all of them on and that lose everything when the power goes.  The cases follow the list of
failures in the header.  Nothing here touches hardware.
"""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hv_s2r_t8142_pcie.h"

#define PS    0x380700000ULL
#define ROOT  0x1cb0000728ULL
#define PHY   0x48f020000ULL
#define IP    0x48f040000ULL
#define AXI   0x48e000104ULL
#define CLK   0x48d044000ULL
#define PORT  0x488028000ULL
#define LANE  0x48f010000ULL
#define PAD   0x39a000300ULL
#define AUTO  (1u << 28)
#define PINLOCK (1u << 21)

/* parents first; parent[] by index, as the machine's device tree has them */
static const uint32_t word[8] = {0x300, 0x2f0, 0x408, 0x410, 0x520, 0x560, 0x578, 0x580};
static const int parent[8][2] = {{-1, -1}, {-1, -1}, {1, -1}, {0, -1}, {0, 3}, {4, 2}, {5, -1},
                                 {6, -1}};
enum { ANS, GP, SYS_GP, ST, SYS_ST, PHY_SW, AON, AUS5 };

static uint32_t regs[16][0x900 / 4], saved_ps[8];
static struct hv_s2r_t8142_pcie p;
static unsigned long now_us, accesses, ps_writes;
static uint32_t dead_waits;   /* every status bit frozen */
static int stuck_on, stuck_off, clk0_stuck, linked, drain_by, bus_quiet;
static uint32_t lowered_order[16], lowered_n, raised_order[16], raised_n;
static int whole, pll_asleep, axi_error, phy_window_seen;

/* the writes whose order matters, with when they came */
static struct step {
    uint64_t pa;
    uint32_t val;
    unsigned long at;
} trace[64];
static int traced;

static uint32_t *at(uint64_t pa)
{
    assert(!(pa & 3));
    for (size_t i = 0; i < hv_s2r_t8142_pcie_window_count; i++) {
        const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_pcie_windows[i];

        if (pa >= w->reg_base + w->offset && pa < w->reg_base + w->offset + w->size)
            return &regs[i][(pa - w->reg_base - w->offset) / 4];
    }
    printf("outside every window: %llx\n", (unsigned long long)pa);
    abort();
}

static uint32_t actual(int d)
{
    return (*at(PS + word[d]) >> 4) & 0xf;
}

static int all_on(void)
{
    for (int d = 0; d < 8; d++)
        if (actual(d) != 0xf)
            return 0;
    return 1;
}

static int domain(uint64_t pa)
{
    for (int d = 0; d < 8; d++)
        if (pa == PS + word[d])
            return d;
    return -1;
}

/* how the block has to look when its power goes */
static void check_stopped(void)
{
    assert(!(*at(PHY) & ((1u << 27) | 3)) && (*at(PHY) & 0x10) && !(*at(PHY + 4) & 0x11));
    assert(*at(IP + 0x38) == 0xf3ffffff && *at(IP + 0x8c) == 0x0f123456);
    assert((*at(CLK) & 0x3f) == 0x1d);
    if (p.port_stopped) {
        assert(!(*at(PORT + 0x82c) & ((1u << 24) | 1)) && !(*at(PORT + 0x13c) & 0x100));
        assert(!*at(PORT + 0x100) && !(*at(PORT + 0x800) & 1) && (*at(LANE) & 0x10));
    }
}

static void lose_shared(void)
{
    for (uint64_t pa = PORT; pa < PORT + 0x830; pa += 4)
        *at(pa) = 0;
    *at(PHY) = 0x10;
    *at(PHY + 4) = *at(LANE) = *at(CLK) = *at(AXI) = *at(AXI + 4) = *at(ROOT) = 0;
    *at(IP + 0x38) = *at(IP + 0x8c) = 0;
    pll_asleep = 0;
}

/* a block's registers: with every domain on, or not at all */
static void check_access(uint64_t pa, int write)
{
    accesses++;
    if (pa >= PS && pa < PS + 0x588) {
        int d = domain(pa);

        assert(d >= 0 || (pa == PS + 0x120 && !write));
        return;
    }
    if (pa == PAD) {
        assert(*at(PS + 0x120) & 0xf0);
        return;
    }
    if (pa == AXI || pa == AXI + 4) {
        assert(actual(GP) == 0xf && actual(SYS_GP) == 0xf);
        return;
    }
    if (pa == PHY || pa == CLK) /* the PHY's control and the PLLs outlast the storage domains */
        assert(actual(PHY_SW) == 0xf && actual(SYS_ST) == 0xf && actual(SYS_GP) == 0xf);
    else
        assert(all_on());
}

static uint32_t r32(void *ctx, uint64_t pa)
{
    uint32_t v;

    (void)ctx;
    check_access(pa, 0);
    v = *at(pa);
    if (dead_waits)
        return v;
    if (pa == PORT + 0x820 && drain_by && !--drain_by)
        *at(pa) &= bus_quiet == 1 ? ~0x1ffu : ~0xff0000u;
    if (pa == ROOT && linked && v == 0x14)
        *at(pa) = 0x11;
    if (pa == PHY)
        *at(pa) = (v & ~0xcu) | ((v & 3) << 2);
    if (pa == CLK && pll_asleep)
        *at(pa) = v & ~(1u << 31);
    return v;
}

static void ps_write(int d, uint32_t val)
{
    uint32_t old = *at(PS + word[d]), state = (old >> 4) & 0xf, want = val & 0xf;

    ps_writes++;
    assert(!(val & (1u << 10)) && !(val & (1u << 31)));
    if (state && !want) {
        if (whole && d >= AON && !clk0_stuck) {
            /* inside the PHY's window, with its clock request down */
            assert((*at(PHY) & (1u << 27)) && !(*at(PHY) & 1));
            phy_window_seen++;
        }
        for (int c = 0; c < 8; c++) /* children before parents, except one told to stay */
            if ((parent[c][0] == d || parent[c][1] == d) && c != stuck_on)
                assert(!actual(c) || (clk0_stuck && c >= AON));
        if (d == SYS_GP || d == GP)
            axi_error |= (*at(AXI) | *at(AXI + 4)) & 1;
        if (d == SYS_GP)
            assert(!linked || (*at(PAD) & 0xf) == 2); /* the radio in reset by now */
        lowered_order[lowered_n++] = d;
        if (d == PHY_SW && whole && !clk0_stuck)
            check_stopped();
        if (d != stuck_on)
            state = 0;
    }
    if (want && !state) {
        int ok = d != stuck_off;

        for (int i = 0; i < 2; i++)
            if (parent[d][i] >= 0 && !actual(parent[d][i]))
                ok = 0;
        if (!(val & AUTO))
            raised_order[raised_n++] = d;
        if (ok && !(val & AUTO))
            state = want;
    }
    *at(PS + word[d]) = (val & ~0xf0u & ~0x300u) | state << 4;
    if (!actual(SYS_ST) && !actual(SYS_GP))
        lose_shared();
}

static void w32(void *ctx, uint64_t pa, uint32_t val)
{
    uint32_t old;

    (void)ctx;
    check_access(pa, 1);
    if (pa == PORT + 0x82c || pa == PAD || pa == PHY || pa == PHY + 4 || pa == IP + 0x38 ||
        pa == IP + 0x8c || pa == CLK || pa == PS + word[AON] || pa == PS + word[AUS5]) {
        assert(traced < 64);
        trace[traced++] = (struct step){pa, val, now_us};
    }
    if (domain(pa) >= 0) {
        ps_write(domain(pa), val);
        return;
    }
    old = *at(pa);
    if (pa == AXI || pa == AXI + 4) /* the hardware may not idle its way out yet */
        assert(!(val & 1) || !(*at(PS + word[SYS_GP]) & AUTO));
    if (pa == PAD) {
        assert((val & 0xf) == 2 && !((val ^ old) & ~0xfu));
        if (old & PINLOCK)
            return;
    }
    if (pa == PHY && clk0_stuck)
        val |= old & 1;
    if (pa == PHY && !dead_waits) /* answers at once, so only the delays asked for pass */
        val = (val & ~0xcu) | ((val & 3) << 2);
    if (pa == PHY && !(val & 3) && !clk0_stuck && !dead_waits)
        assert(val & 0x10); /* clocks go under reset */
    if (pa == PORT + 0x82c) {
        /* reset only with the lane quiet, and the guard bit around it */
        if ((old & 1) && !(val & 1))
            assert((val & (1u << 16)) && (*at(PORT + 0x13c) & 0x100));
        if (!dead_waits && (val & (1u << 24)))
            *at(PORT + 0xa8) |= 1u << 16;
    }
    if (pa == LANE && (old & 3) && !(val & 3))
        assert(!(*at(PORT + 0x82c) & 1) && (val & 0x10) && !(val & 0x80000600));
    if (pa == PORT + 0x100) {
        assert(val == ~0u);
        val = 0;
    }
    if (pa == PORT + 0x800 && (old & 1) && !(val & 1)) {
        assert(!(*at(LANE) & 3));
        if (!dead_waits)
            *at(PORT + 0x804) &= ~1u;
    }
    if (pa == CLK) {
        assert(!(*at(PHY + 4) & 0x11)); /* the PHY was stopped first */
        if (val & 2)
            pll_asleep = 1;
        if ((val & 2) && !dead_waits)
            val &= ~(1u << 31);
    }
    *at(pa) = val;
}

static uint64_t r64(void *ctx, uint64_t pa)
{
    (void)ctx;
    (void)pa;
    abort();
}

static void w64(void *ctx, uint64_t pa, uint64_t val)
{
    (void)ctx;
    (void)pa;
    (void)val;
    abort();
}

static void delay_us(void *ctx, uint32_t us)
{
    (void)ctx;
    now_us += us;
}

static const struct hv_s2r_t8142_io io = {r32, w32, r64, w64, delay_us, NULL};

static void fill(uint32_t state)
{
    memset(regs, 0, sizeof(regs));
    memset(&p, 0xa5, sizeof(p));
    now_us = accesses = ps_writes = 0;
    dead_waits = clk0_stuck = drain_by = pll_asleep = axi_error = phy_window_seen = 0;
    lowered_n = raised_n = traced = 0;
    stuck_on = stuck_off = -1;
    linked = bus_quiet = whole = 1;
    for (int d = 0; d < 8; d++)
        *at(PS + word[d]) = saved_ps[d] = state ? (d != ST ? AUTO : 0) | 0x0f000000 | state * 0x11
                                                : 0x0f000000;
    *at(PS + 0x120) = 0xff;
    *at(PAD) = 0x76a03; /* released, with the pad's other settings */
    *at(PHY) = 0x0800000f;
    *at(PHY + 4) = 0x11;
    *at(IP + 0x38) = 0xffffffff;
    *at(IP + 0x8c) = 0x00123456;
    *at(CLK) = 0x80000021;
    *at(AXI) = 0x10001;
    *at(AXI + 4) = 0x1;
    *at(LANE) = 0x8000060f;
    *at(PORT + 0x800) = 0x100101;
    *at(PORT + 0x804) = 5;
    *at(PORT + 0x100) = 0xf0;
    *at(PORT + 0x820) = 0x00030007;
    *at(PORT + 0x82c) = 0x1;
    *at(PORT + 0x208) = 0x1001;
    *at(PORT + 0xa8) = 1;
    *at(ROOT) = 0x14;
    drain_by = 3;
}

static void check_up(void)
{
    static const uint32_t order[] = {ANS, GP, SYS_GP, ST, SYS_ST, PHY_SW, AON, AUS5};

    assert(hv_s2r_t8142_pcie_up(&p, &io) == 0 && p.late == 0);
    assert(raised_n == 8 && !memcmp(raised_order, order, sizeof(order)));
    for (int d = 0; d < 8; d++)
        assert((*at(PS + word[d]) & (AUTO | 0xff)) == (saved_ps[d] & (AUTO | 0xff)));
    assert((*at(AXI) & 1) && (*at(AXI + 4) & 1));
    assert((*at(PAD) & 0xf) == 2); /* the radio's driver lets it go, not this */

    accesses = 0;
    assert(hv_s2r_t8142_pcie_up(&p, &io) == 0 && accesses == 0);
}

static void all_off(void)
{
    for (int d = 0; d < 8; d++)
        assert(!(*at(PS + word[d]) & (AUTO | 0xff)));
}

/*
 * The way down (the port's reset, the PHY, the storage PHY's window, the PLLs) as Linux's
 * sleep.c has it: each write, and the delay it is owed before the next one.
 */
static void check_trace(void)
{
    static const struct {
        uint64_t pa;
        uint32_t val, gap;
    } want[] = {
        {PORT + 0x82c, 0x01000001, 0},
        {PORT + 0x82c, 0x01010001, 1},
        {PORT + 0x82c, 0x01010000, 1},
        {PORT + 0x82c, 0x00010000, 0},
        {PAD, 0x00076a02, 10},
        {PHY, 0x0800000f, 10},
        {IP + 0x38, 0xf3ffffff, 0},
        {IP + 0x8c, 0x0f123456, 5},
        {PHY, 0x0800001f, 1},
        {PHY, 0x0800001d, 1},
        {PHY, 0x08000014, 1},
        {PHY, 0x00000010, 10},
        {PHY + 4, 0x00000001, 0},
        {PHY + 4, 0x00000000, 0},
        {PHY, 0x08000010, 10},
        {PS + 0x580, 0x0f0000ff, 0}, /* AUS5, then AUS5_AON, inside the window */
        {PS + 0x580, 0x0f0003f0, 0},
        {PS + 0x578, 0x0f0000ff, 0},
        {PS + 0x578, 0x0f0003f0, 0},
        {PHY, 0x00000010, 0},
        {CLK, 0x80000019, 0},
        {CLK, 0x8000001b, 0},
        {CLK, 0x0000001a, 0},
        {CLK, 0x0000001e, 0},
        {CLK, 0x0000001d, 0},
    };

    assert(traced == (int)(sizeof(want) / sizeof(want[0])));
    for (int i = 0; i < traced; i++) {
        assert(trace[i].pa == want[i].pa && trace[i].val == want[i].val);
        assert(i + 1 == traced || trace[i + 1].at - trace[i].at >= want[i].gap);
    }
}

static void there_and_back(int how_drained)
{
    static const uint32_t order[] = {AUS5, AON, PHY_SW, SYS_ST, ST, SYS_GP, GP, ANS};

    fill(0xf);
    bus_quiet = how_drained;
    assert(hv_s2r_t8142_pcie_ready(&io));
    hv_s2r_t8142_pcie_down(&p, &io);
    assert(lowered_n == 8 && !memcmp(lowered_order, order, sizeof(order)));
    assert(p.fabric && p.port_stopped && !p.unanswered && !p.still_on && !p.pin_locked);
    assert(phy_window_seen == 2 && !axi_error);
    assert(*at(PAD) == 0x76a02);
    assert(now_us < 1000);
    check_trace();
    all_off();

    *at(PAD) = 0x76a03; /* the sleep may lose the pad: held again before anything is on */
    for (int d = 0; d < 8; d++)
        *at(PS + word[d]) |= AUTO | 0xf00; /* whatever the reset leaves in the flags */
    check_up();
}

/* a port nobody set up, or that its driver took down: only the pin is driven */
static void no_link(void)
{
    fill(0xf);
    *at(PORT + 0x804) = 0;
    hv_s2r_t8142_pcie_down(&p, &io);
    assert(!p.port_stopped && p.fabric && !p.unanswered && *at(PAD) == 0x76a02);
    all_off();
    check_up();
}

static void nothing_answers(void)
{
    uint32_t every = (1u << (HV_S2R_T8142_PCIE_WAIT_PLL + 1)) - 1;

    fill(0xf);
    dead_waits = 1;
    *at(PORT + 0x804) = 1;
    *at(PORT + 0x208) = *at(PORT + 0xa8) = 0;
    hv_s2r_t8142_pcie_down(&p, &io);
    assert(p.unanswered == every && p.fabric && !p.still_on);
    /* each wait its full length (442 ms between them), and the watchdog has seconds */
    assert(now_us >= 442000 && now_us < 500000);
    assert(*at(PAD) == 0x76a02 && !axi_error);
    all_off();
    dead_waits = 0;
    check_up();
}

static void clock_still_wanted(void)
{
    fill(0xf);
    clk0_stuck = 1;
    hv_s2r_t8142_pcie_down(&p, &io);
    assert((p.still_on & 0xc0) == 0xc0 && !phy_window_seen);
    assert(actual(AUS5) == 0xf && actual(AON) == 0xf && !actual(ANS));
    assert(p.unanswered == 1u << HV_S2R_T8142_PCIE_WAIT_CLK0);
}

static void half_on(void)
{
    for (int d = 0; d < 8; d++) {
        /* state 0: domain and children off -> half-on (refused) */
        fill(0xf);
        whole = 0;
        for (int c = d; c < 8; c++)
            if (c == d || parent[c][0] >= d || parent[c][1] >= d)
                *at(PS + word[c]) = saved_ps[c] = 0;
        assert(!hv_s2r_t8142_pcie_ready(&io));
        hv_s2r_t8142_pcie_down(&p, &io); /* not asked first: no register of the block's */
        assert(!p.fabric && !p.port_stopped && *at(PAD) == 0x76a02);
        all_off();
        axi_error = 0;
        hv_s2r_t8142_pcie_up(&p, &io);
        for (int c = 0; c < 8; c++)
            assert(!(saved_ps[c] & 0xf) == !actual(c));

        /* state 1: domain has AUTO_ENABLE set (iBoot default on T8142) -> accepted as ready */
        fill(0xf);
        whole = 0;
        *at(PS + word[d]) = saved_ps[d] = AUTO | 0x4f;
        assert(hv_s2r_t8142_pcie_ready(&io));
    }
}

/* a gated domain that does not come up for the stop: only lowered, no register of the block's */
static void gated_and_stuck(void)
{
    for (int d = 0; d < 8; d++) {
        fill(0xf);
        whole = 0;
        *at(PS + word[d]) = AUTO | 0x0f;
        for (int c = d; c < 8; c++) /* what depends on it is gated too */
            if (parent[c][0] >= 0 && (!actual(parent[c][0]) ||
                                      (parent[c][1] >= 0 && !actual(parent[c][1]))))
                *at(PS + word[c]) = AUTO | 0x0f;
        stuck_off = d;
        assert(hv_s2r_t8142_pcie_ready(&io));
        hv_s2r_t8142_pcie_down(&p, &io);
        assert((p.raise_late & (1u << d)) && !p.fabric && !p.port_stopped && !p.unanswered);
        assert((*at(PAD) & 0xf) == 2);
        for (int i = 0; i < traced; i++)
            assert(trace[i].pa == PAD || domain(trace[i].pa) >= 0);
        all_off();
    }
}

static void already_off(void)
{
    fill(0);
    linked = 0;
    assert(hv_s2r_t8142_pcie_ready(&io));
    hv_s2r_t8142_pcie_down(&p, &io);
    assert(!p.fabric && !p.still_on);
    assert(hv_s2r_t8142_pcie_up(&p, &io) == 0 && !ps_writes);
    for (int d = 0; d < 8; d++)
        assert(*at(PS + word[d]) == saved_ps[d]);
}

static void domains_in_trouble(void)
{
    for (int d = 0; d < 8; d++) {
        fill(0xf);
        stuck_on = d;
        hv_s2r_t8142_pcie_down(&p, &io);
        assert(p.still_on == 1u << d);

        fill(0xf);
        hv_s2r_t8142_pcie_down(&p, &io);
        stuck_off = d;
        now_us = 0;
        assert(hv_s2r_t8142_pcie_up(&p, &io) != 0 && (p.late & (1u << d)));
        assert(now_us < 50000);
    }
}

static void pins(void)
{
    fill(0xf);
    linked = 0;
    *at(PAD) |= PINLOCK;
    hv_s2r_t8142_pcie_down(&p, &io);
    assert(p.pin_locked);

    fill(0xf);
    linked = 0;
    *at(PS + 0x120) = 0; /* then the pad must not be read at all */
    hv_s2r_t8142_pcie_down(&p, &io);
    assert(hv_s2r_t8142_pcie_up(&p, &io) == 0);
}

/* an enable that was off is not for this to set */
static void axi_as_found(void)
{
    fill(0xf);
    *at(AXI + 4) = 0;
    hv_s2r_t8142_pcie_down(&p, &io);
    assert(hv_s2r_t8142_pcie_up(&p, &io) == 0);
    assert((*at(AXI) & 1) && !(*at(AXI + 4) & 1));
}

int main(void)
{
    there_and_back(1);
    there_and_back(2);
    no_link();
    nothing_answers();
    clock_still_wanted();
    half_on();
    gated_and_stuck();
    already_off();
    domains_in_trouble();
    pins();
    axi_as_found();
    for (size_t i = 0; i < hv_s2r_t8142_pcie_window_count; i++)
        printf("%s %d %llx\n", hv_s2r_t8142_pcie_windows[i].node, hv_s2r_t8142_pcie_windows[i].idx,
               (unsigned long long)hv_s2r_t8142_pcie_windows[i].reg_base);
    return 0;
}
"""


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_t8142_pcie")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_t8142_pcie.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_pcie_down_and_up(output):
    # every window names where the ADT has it, so the caller can refuse another machine
    assert output
    assert all(line.startswith(("/arm-io/pmgr ", "/arm-io/apcie ", "/arm-io/gpio0 "))
               for line in output.splitlines())
