# SPDX-License-Identifier: MIT
"""The M5's USB-C ports at a sleep of the SoC (src/hv/windows/hv_s2r_t8142_usb.h), simulated.

Two ports, each with its power words, pipe handler, USB2 PHY, DARTs and controller.  Nothing of a
port answers without its power, and nothing of a controller in reset; both abort the test.  A sleep
puts every register of a port back to its reset value and leaves the power words gating themselves,
as hv_s2r_t8142_arm() does.  The cases follow the list of failures in the header.  Nothing here
touches hardware.
"""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hv_s2r_t8142_usb.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))
#define PORTS 2
#define SIDS  16

#define AUTO (1u << 28)
#define ON   0xffu

#define MUX 0x0c
#define AON 0x1c
#define NSO 0x20

#define GCTL  0xc110
#define ID    0xc120
#define DCTL  0xc704
#define PIPE3 0xc2c0
#define PHY2  0xc200

/* where things are: a port's power words, then its blocks */
static uint64_t ps_pa(int n, int i)
{
    static const uint64_t pa[PORTS][3] = {
        {0x3882800d0, 0x3882800c8, 0x3807002c8}, /* USB, USB_AON, COMMON */
        {0x3882800e0, 0x3882800d8, 0x3807002d0},
    };
    return pa[n][i];
}

static uint64_t base(int n)
{
    return 0x402000000ULL + n * 0x8000000ULL;
}

struct sim {
    uint32_t ps[3];
    uint32_t dwc[0xe000 / 4], cfg[0x4000 / 4], pipe[0x4000 / 4], phy[0x20 / 4], evt;
    uint32_t dart[2][0x1800 / 4];
    uint32_t tlb_left[2], reset_left;
};
static struct sim now[PORTS], before[PORTS];
static struct hv_s2r_t8142_usb_port ports[HV_S2R_T8142_USB_PORTS];
static struct hv_s2r_t8142_usb u;

/* a register of port 0 that does not take what is written, or a step that does not end */
static enum { NONE, POWER, TLB, TTBR, RELEASE, PHY, RESET, HOST } broken;
static unsigned long now_us;
static unsigned int accesses, port_writes, resets;

static bool powered(int n)
{
    for (int i = 0; i < 3; i++)
        if (((now[n].ps[i] >> 4) & 0xf) != 0xf)
            return false;
    return true;
}

static bool out_of_reset(const struct sim *s)
{
    return (s->pipe[AON / 4] & 0x11) == 1;
}

static void dwc_reset(struct sim *s)
{
    memset(s->dwc, 0, sizeof(s->dwc));
    s->dwc[0] = 0x01200040; /* CAPLENGTH */
    s->dwc[0x44 / 4] = 1;   /* USBSTS: halted */
    s->dwc[ID / 4] = 0x33313130;
    s->dwc[GCTL / 4] = 0x00102000; /* a device */
    s->dwc[PIPE3 / 4] = 1u << 17;
    s->dwc[PHY2 / 4] = 1u << 6;
    s->reset_left = 0;
}

/* Every register but the power words as after a reset of the SoC */
static void lose(int n)
{
    struct sim *s = &now[n];

    memset((char *)s + sizeof(s->ps), 0, sizeof(*s) - sizeof(s->ps));
    s->pipe[AON / 4] = 0x10;
    s->pipe[NSO / 4] = 1u << 16;
    s->phy[0] = 4;
    s->phy[1] = 0xb;
    s->phy[7] = 3u << 29;
    dwc_reset(s);
}

/* What the DARTs of a port held before the sleep, all of it */
static bool darts_back(int n)
{
    for (int d = 0; d < 2; d++)
        if (now[n].tlb_left[d] || memcmp(now[n].dart[d], before[n].dart[d], sizeof(now[n].dart[d])))
            return false;
    return true;
}

static uint32_t *find(uint64_t pa, int *n, uint32_t *off)
{
    assert(!(pa & 3));
    for (*n = 0; *n < PORTS; ++*n) {
        struct sim *s = &now[*n];
        uint64_t b = base(*n);
        struct {
            uint64_t at;
            size_t size;
            uint32_t *regs;
        } blocks[] = {
            {b + 0x280000, sizeof(s->dwc), s->dwc},       {b + 0x200000, sizeof(s->cfg), s->cfg},
            {b + 0xa84000, sizeof(s->pipe), s->pipe},     {b + 0xa90000, sizeof(s->phy), s->phy},
            {b + 0x800000, sizeof(s->evt), &s->evt},      {b + 0xf00000, 0x1800, s->dart[0]},
            {b + 0xf80000, 0x1800, s->dart[1]},
        };

        for (int i = 0; i < 3; i++)
            if (pa == ps_pa(*n, i))
                return &s->ps[i];
        for (size_t i = 0; i < COUNT(blocks); i++)
            if (pa >= blocks[i].at && pa < blocks[i].at + blocks[i].size) {
                assert(powered(*n)); /* 1 */
                assert(blocks[i].regs != s->dwc || out_of_reset(s)); /* 1 */
                *off = pa - blocks[i].at;
                return &blocks[i].regs[*off / 4];
            }
    }
    printf("outside every block: %llx\n", (unsigned long long)pa);
    abort();
}

static uint32_t r32(void *ctx, uint64_t pa)
{
    uint32_t off = 0, *reg;
    int n;

    (void)ctx;
    accesses++;
    reg = find(pa, &n, &off);
    for (int d = 0; d < 2; d++)
        if (reg == &now[n].dart[d][0x80 / 4] && now[n].tlb_left[d]) {
            if (!(broken == TLB && !n))
                now[n].tlb_left[d]--;
            return 1u << 31;
        }
    if (reg == &now[n].dwc[DCTL / 4] && now[n].reset_left) {
        if (!(broken == RESET && !n) && !--now[n].reset_left)
            *reg &= ~(1u << 30);
    }
    return *reg;
}

static void w32(void *ctx, uint64_t pa, uint32_t val)
{
    uint32_t off = 0, *reg;
    struct sim *s;
    int n;

    (void)ctx;
    accesses++;
    reg = find(pa, &n, &off);
    s = &now[n];
    for (int i = 0; i < 3; i++)
        if (reg == &s->ps[i]) {
            uint32_t actual = val & 0xf;

            if (broken == POWER && !n && i == 1)
                actual = 0;
            *reg = (val & ~(0xf0u | 3u << 8)) | actual << 4;
            return;
        }
    port_writes++;
    for (int d = 0; d < 2; d++)
        if (reg == &s->dart[d][0x80 / 4]) {
            assert(!val);
            s->tlb_left[d] = 3;
            return;
        }
    /* 4, 5: neither the DARTs nor the switch move under a controller that runs */
    if ((reg >= s->dart[0] && reg < s->dart[0] + COUNT(s->dart) * COUNT(s->dart[0])) ||
        reg == &s->pipe[MUX / 4])
        assert(!out_of_reset(s));
    if (broken == TTBR && !n && reg == &s->dart[1][0x1404 / 4])
        return;
    if (broken == PHY && !n && reg == &s->phy[0])
        return;
    if (reg == &s->pipe[AON / 4]) {
        bool was = out_of_reset(s);

        if (broken == RELEASE && !n)
            val &= ~1u;
        *reg = val;
        if (was && !out_of_reset(s))
            dwc_reset(s);
        if (!was && out_of_reset(s))
            assert(darts_back(n)); /* 4 */
        return;
    }
    if (reg == &s->dwc[DCTL / 4] && val & (1u << 30)) {
        assert(!(s->dwc[PIPE3 / 4] & 1u << 17) && !(s->dwc[PHY2 / 4] & 1u << 6));
        assert(s->phy[0] == 2 && (s->phy[1] & 0xf) == 4); /* the PHY's clock */
        assert(!(val & 1u << 31));
        s->reset_left = 5;
        resets++;
    }
    if (broken == HOST && !n && reg == &s->dwc[GCTL / 4])
        return;
    *reg = val;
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

static const struct hv_s2r_t8142_io io = {
    .r32 = r32, .w32 = w32, .r64 = r64, .w64 = w64, .delay_us = delay_us,
};

/* The ports as the firmware leaves them, with the guest's driver running on both */
static void start(void)
{
    broken = NONE;
    memset(&u, 0, sizeof(u));
    memset(ports, 0, sizeof(ports));
    for (int n = 0; n < PORTS; n++) {
        struct hv_s2r_t8142_usb_port *p = &ports[n];
        struct sim *s = &now[n];

        *p = (struct hv_s2r_t8142_usb_port){
            .dwc = base(n) + 0x280000,
            .pipe = base(n) + 0xa84000,
            .phy = base(n) + 0xa90000,
            .evt = base(n) + 0x800000,
            .dart = {base(n) + 0xf00000, base(n) + 0xf80000},
            .ps = {ps_pa(n, 0), ps_pa(n, 1), ps_pa(n, 2)},
            .ps_n = 3,
            .sids = SIDS,
            .dart_regs = {{base(n) + 0xf00000 + 0x20c, 0xff, 0}, {base(n) + 0xf80000 + 0x300, ~0u, 0}},
            .dart_regs_n = 2,
            .settings = {{base(n) + 0x280000 + 0xc100 + 0x14, 0xf0, 0x50},
                         {base(n) + 0x280000 + 0xd000 + 0x10, 0xffff, 0x1234},
                         {base(n) + 0x280000 + 0xd800, 1, 1},
                         {base(n) + 0xa84000 + 0x44, 0x7, 0x5},
                         {base(n) + 0x200000 + 0x3000, 0x100, 0x100}},
            .settings_n = 5,
        };
        lose(n);
        for (int i = 0; i < 3; i++)
            s->ps[i] = 0x01000000 | ON;
        s->pipe[AON / 4] = 1;
        s->pipe[MUX / 4] = 0x42;
        s->pipe[NSO / 4] = 1u << 15;
        s->pipe[0x44 / 4] = 5;
        s->cfg[0x3000 / 4] = 0x100;
        s->phy[0] = 2;
        s->phy[1] = 4;
        s->phy[2] = 0x1000 + n;
        s->phy[6] = 0x2000 + n;
        s->phy[7] = 0x3000 + n;
        s->evt = 9;
        for (int d = 0; d < 2; d++) {
            s->dart[d][0xc00 / 4] = 0xffff;
            for (int sid = 0; sid < SIDS; sid++) {
                s->dart[d][0x1000 / 4 + sid] = sid < 2 ? 1 : 0;
                s->dart[d][0x1400 / 4 + sid] = sid < 2 ? 0x80000001u + (n << 12 | d << 8 | sid) : 0;
            }
        }
        s->dart[0][0x20c / 4] = 0x5a;
        s->dart[1][0x300 / 4] = 0x12345678;
        s->dwc[GCTL / 4] = 0x30c11004;
        s->dwc[0xc114 / 4] = 0x50;
        s->dwc[0xd010 / 4] = 0x1234;
        s->dwc[0xd800 / 4] = 1;
        s->dwc[0xc100 / 4] = 0xe;
        s->dwc[0xc104 / 4] = 0xf00;
        s->dwc[0xc630 / 4] = 0x0a87f020;
        s->dwc[PIPE3 / 4] = 0x010e0002;
        s->dwc[PHY2 / 4] = 0x40102440;
        s->dwc[0xcd38 / 4] = 0x11 + n;
        s->dwc[0xcd3c / 4] = 0x22 + n;
        s->dwc[0xcd40 / 4] = 0x33 + n;
        s->dwc[0x40 / 4] = 5; /* USBCMD: runs */
        s->dwc[0x44 / 4] = 0;
    }
    memcpy(before, now, sizeof(now));
    accesses = port_writes = resets = 0;
    now_us = 0;
}

/* The words after the wake: on, but gating themselves */
static void wake(int lost)
{
    for (int n = 0; n < PORTS; n++) {
        for (int i = 0; i < 3; i++)
            now[n].ps[i] |= AUTO;
        if (lost & 1 << n)
            lose(n);
    }
    accesses = port_writes = resets = 0;
}

static bool held(int n)
{
    return (now[n].pipe[AON / 4] & 0x11) == 0x10;
}

/* 3 to 5, 8: what the firmware gave the port, and a controller that does not run */
static void check_back(int n)
{
    struct sim *s = &now[n], *b = &before[n];

    for (int i = 0; i < 3; i++)
        assert(s->ps[i] == b->ps[i]);
    assert(darts_back(n) && s->evt == b->evt);
    assert(!memcmp(s->phy, b->phy, sizeof(s->phy)));
    assert(!memcmp(s->pipe, b->pipe, sizeof(s->pipe)));
    assert(!memcmp(s->cfg, b->cfg, sizeof(s->cfg)));
    assert(!s->dwc[0x40 / 4] && s->dwc[0x44 / 4] == 1);
    /* all of the controller but the xHCI's own registers */
    assert(!memcmp(&s->dwc[0xc100 / 4], &b->dwc[0xc100 / 4], sizeof(s->dwc) - 0xc100));
}

static void check_untouched(int n)
{
    struct sim want = before[n];

    memcpy(want.ps, now[n].ps, sizeof(want.ps));
    assert(!memcmp(&now[n], &want, sizeof(want)));
}

int main(void)
{
    /* a save only reads */
    start();
    hv_s2r_t8142_usb_save(&u, &io, ports);
    assert(u.saved == 3 && !u.unpowered && !port_writes && !memcmp(now, before, sizeof(now)));
    assert(u.port[0].slept.cmd == 5);

    /* both ports lost everything */
    wake(3);
    assert(!hv_s2r_t8142_usb_restore(&u, &io, ports));
    assert(u.restored == 3 && !u.kept && !u.failed[0] && !u.failed[1] && resets == 2);
    assert(!u.differs[0] && !u.differs[1]);
    assert(u.port[0].woke.aon == 0x10 && !u.port[0].woke.ttbr);
    assert(u.port[0].now.aon == 1 && u.port[0].now.ttbr == 0x80000001u && u.port[0].now.sts == 1);
    check_back(0);
    check_back(1);
    assert(now_us < 20000);

    /* the second time does nothing, nor does one without a save */
    accesses = 0;
    assert(!hv_s2r_t8142_usb_restore(&u, &io, ports) && !accesses);
    memset(&u, 0, sizeof(u));
    assert(!hv_s2r_t8142_usb_restore(&u, &io, ports) && !accesses);

    /* 6: nothing lost: only the power words, which gate themselves no more (3) */
    start();
    hv_s2r_t8142_usb_save(&u, &io, ports);
    wake(0);
    assert(!hv_s2r_t8142_usb_restore(&u, &io, ports));
    assert(u.kept == 3 && !u.restored && !port_writes);
    for (int n = 0; n < PORTS; n++) {
        assert(!memcmp(now[n].ps, before[n].ps, sizeof(now[n].ps)));
        check_untouched(n);
    }

    /* 6: only one of them, or only one register of one */
    start();
    hv_s2r_t8142_usb_save(&u, &io, ports);
    wake(2);
    assert(!hv_s2r_t8142_usb_restore(&u, &io, ports) && u.kept == 1 && u.restored == 2);
    check_untouched(0);
    check_back(1);
    static const uint32_t one[] = {0x1000, 0x1404, 0xc00, 0x300};
    for (size_t i = 0; i < COUNT(one); i++) {
        start();
        hv_s2r_t8142_usb_save(&u, &io, ports);
        wake(0);
        now[1].dart[1][one[i] / 4] ^= 1;
        assert(!hv_s2r_t8142_usb_restore(&u, &io, ports) && u.kept == 1 && u.restored == 2);
        check_back(1);
    }

    /* the state of AUTO that the guest or the firmware chose comes back */
    start();
    now[0].ps[0] |= AUTO;
    before[0].ps[0] |= AUTO;
    hv_s2r_t8142_usb_save(&u, &io, ports);
    wake(3);
    assert(!hv_s2r_t8142_usb_restore(&u, &io, ports));
    check_back(0);

    /* 2: a device, or a port in reset, or without its PHY, is not the guest's */
    for (int why = 0; why < 3; why++) {
        start();
        if (!why)
            now[0].dwc[GCTL / 4] = 0x30c12004;
        else if (why == 1)
            now[0].pipe[AON / 4] = 0x10;
        else
            now[0].phy[0] = 4;
        hv_s2r_t8142_usb_save(&u, &io, ports);
        assert(u.saved == 2 && !u.unpowered);
        wake(3);
        assert(!hv_s2r_t8142_usb_restore(&u, &io, ports) && u.restored == 2 && !u.kept);
        assert(held(0) && !now[0].phy[2] && now[0].ps[0] & AUTO);
        check_back(1);
    }

    /* 1: one without power is not even looked at (find() aborts) */
    start();
    now[0].ps[1] = 0x01000000;
    hv_s2r_t8142_usb_save(&u, &io, ports);
    assert(u.saved == 2 && u.unpowered == 1);
    wake(2);
    assert(!hv_s2r_t8142_usb_restore(&u, &io, ports) && u.restored == 2);

    /* 9: a port that the ADT does not have */
    start();
    ports[0].dwc = 0;
    hv_s2r_t8142_usb_save(&u, &io, ports);
    assert(u.saved == 2 && !u.unpowered);

    /* an older save goes with the next one */
    start();
    hv_s2r_t8142_usb_save(&u, &io, ports);
    ports[0].dwc = ports[1].dwc = 0;
    hv_s2r_t8142_usb_save(&u, &io, ports);
    assert(!u.saved);

    /* 7: each step that does not take: held in reset, named, and the other port comes back */
    static const struct {
        int broken;
        enum hv_s2r_t8142_usb_step step;
    } fails[] = {
        {POWER, HV_S2R_T8142_USB_POWER}, {TLB, HV_S2R_T8142_USB_DART},
        {TTBR, HV_S2R_T8142_USB_DART},   {RELEASE, HV_S2R_T8142_USB_RELEASE},
        {PHY, HV_S2R_T8142_USB_PHY},     {RESET, HV_S2R_T8142_USB_RESET},
        {HOST, HV_S2R_T8142_USB_HOST},
    };
    for (size_t i = 0; i < COUNT(fails); i++) {
        start();
        hv_s2r_t8142_usb_save(&u, &io, ports);
        wake(3);
        broken = fails[i].broken;
        assert(hv_s2r_t8142_usb_restore(&u, &io, ports) == -1);
        assert(u.failed[0] == fails[i].step && !u.failed[1] && u.restored == 2 && !u.kept);
        assert(held(0));
        check_back(1);
        assert(now_us < 250000);
    }
    start();
    hv_s2r_t8142_usb_save(&u, &io, ports);
    wake(3);
    u.port[0].id ^= 1;
    assert(hv_s2r_t8142_usb_restore(&u, &io, ports) == -1);
    assert(u.failed[0] == HV_S2R_T8142_USB_ID && held(0) && resets == 1);
    check_back(1);

    puts("ok");
    return 0;
}
"""


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    d = tmp_path_factory.mktemp("s2r_usb")
    src, exe = d / "t.c", d / "t"
    src.write_text(HARNESS)
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(src), str(WIN / "hv_s2r_t8142_usb.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_ports_set_up_again(output):
    assert output.splitlines() == ["ok"]


def test_order_in_the_sleep():
    """30: saved behind every refusal and before the power words change, set up again with every
    domain back and the watchdog on, never a reason to refuse or to stop sleeping."""
    soc = (WIN / "hv_s2r_soc.c").read_text()

    def body(head):
        text = soc[soc.index(head):]
        return text[:text.index("\n}\n")]

    def in_order(text, names):
        at = -1
        for name in names:
            at = text.index(name, at + 1)

    down = body("static u64 s2r_soc_down(void *arg)")
    in_order(down, ["HV_S2R_SOC_FAIL_SEP", "soc_usb_save(s)", "hv_s2r_t8142_arm(",
                    "hv_s2r_t8142_match(", "hv_s2r_t8142_usb_down("])
    up = body("static void s2r_soc_up(void *arg)")
    in_order(up, ["hv_s2r_t8142_up(", "soc_pmp_woke(s)", "hv_s2r_t8142_restore_late(",
                  "soc_usb_restore(s)", "PHASE_DONE", "hv_s2r_t8142_finish("])
    for name in ("static void soc_usb_save(", "static void soc_usb_restore("):
        part = body(name)
        in_order(part, ["GUARD_MARK | GUARD_SILENT", "hv_s2r_t8142_usb_", "dsb sy",
                        "exc_guard = saved"])
        assert "failure" not in part and "refused" not in part
    commit = (WIN / "hv_s2r_t8142_commit.c").read_text()
    finish = commit[commit.index("void hv_s2r_t8142_finish("):]
    in_order(finish, ["hv_s2r_t8142_restore_late(", "WD2_CTL, 0"])
