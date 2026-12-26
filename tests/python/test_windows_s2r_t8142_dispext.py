# SPDX-License-Identifier: MIT
"""The M5's external display ports at a sleep of the SoC (src/hv/windows/hv_s2r_t8142_dispext.h),
simulated.

Behind the module's windows are the PMGR's power-state words, whose ACTUAL follows the target
unless a case holds one, and each port's ASC CPU_CONTROL, which must never be read or written
below full power.  The cases follow the list of failures in the header.  Nothing here touches
hardware.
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
#include "hv_s2r_t8142_dispext.h"

#define PS   0x380700000ULL
#define ASC0 0x506e00044ULL
#define ASC1 0x3aae00044ULL

#define AUTO (1u << 28)
#define RUN  (1u << 4)

static const uint32_t words[2][4] = {
    {0x428, 0x418, 0x308, 0x420}, /* CPU, FE, SYS, ADMA */
    {0x3b8, 0x3a8, 0x2b8, 0x3b0},
};
static const uint32_t wr_dis[2][2] = {{0x17fe8, 15}, {0x17fec, 31}};

static uint32_t ps[0x18000 / 4], asc[2];
static uint64_t stuck_pa, dead_pa; /* a word that does not go off / does not come back */
static unsigned long now_us;

/* what happened, in order */
static struct {
    int w;
    uint64_t pa;
    uint32_t val;
} log_[1 << 16];
static unsigned int log_n;

static uint32_t *at(uint64_t pa)
{
    assert(!(pa & 3));
    if (pa >= PS && pa < PS + sizeof(ps))
        return &ps[(pa - PS) / 4];
    printf("outside every window: %llx\n", (unsigned long long)pa);
    abort();
}

static int port_of_asc(uint64_t pa)
{
    return pa == ASC0 ? 0 : pa == ASC1 ? 1 : -1;
}

/* 1: below full power a read or write of the ASC stalls the bus */
static void asc_guard(int j)
{
    assert(((ps[words[j][0] / 4] >> 4) & 0xf) == 0xf);
}

static void note(int w, uint64_t pa, uint32_t val)
{
    assert(log_n < sizeof(log_) / sizeof(log_[0]));
    log_[log_n].w = w;
    log_[log_n].pa = pa;
    log_[log_n++].val = val;
}

static uint32_t r32(void *ctx, uint64_t pa)
{
    int j = port_of_asc(pa);

    (void)ctx;
    note(0, pa, 0);
    if (j >= 0) {
        asc_guard(j);
        return asc[j];
    }
    return *at(pa);
}

static void w32(void *ctx, uint64_t pa, uint32_t val)
{
    int j = port_of_asc(pa);
    uint32_t *p;

    (void)ctx;
    note(1, pa, val);
    if (j >= 0) {
        asc_guard(j);
        asc[j] = val;
        return;
    }
    p = at(pa);
    if (pa >= PS + 0x17000) { /* the write-disable registers: plain */
        *p = val;
        return;
    }
    {
        uint32_t actual = (*p >> 4) & 0xf, target = val & 0xf;

        /* stuck stays on, dead stays off; otherwise the domain reaches its target */
        if (!(pa == stuck_pa && !target) && !(pa == dead_pa && target))
            actual = target;
        *p = (val & ~0xf0u & ~(3u << 8)) | actual << 4;
    }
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
static struct hv_s2r_t8142_dispext d;

static uint32_t *word(int j, int k)
{
    return at(PS + words[j][k]);
}

/* a port in use: every word at full power under AUTO, the firmware running */
static void running(int j)
{
    for (int k = 0; k < 4; k++)
        *word(j, k) = AUTO | 0xf0 | 0xf;
    asc[j] = RUN | 0x1;
}

static void fresh(void)
{
    memset(ps, 0, sizeof(ps));
    memset(asc, 0, sizeof(asc));
    stuck_pa = dead_pa = 0;
    log_n = 0;
    now_us = 0;
    running(0);
    running(1);
}

static int writes_to(uint64_t pa, unsigned int from)
{
    int n = 0;

    for (unsigned int i = from; i < log_n; i++)
        n += log_[i].w && log_[i].pa == pa;
    return n;
}

static int touched(uint64_t pa, unsigned int from)
{
    int n = 0;

    for (unsigned int i = from; i < log_n; i++)
        n += log_[i].pa == pa;
    return n;
}

static int first_write(uint64_t pa, unsigned int from)
{
    for (unsigned int i = from; i < log_n; i++)
        if (log_[i].w && log_[i].pa == pa)
            return (int)i;
    return -1;
}

static int last_write(uint64_t pa, unsigned int from)
{
    int at_ = -1;

    for (unsigned int i = from; i < log_n; i++)
        if (log_[i].w && log_[i].pa == pa)
            at_ = (int)i;
    return at_;
}

static int off(int j, int k)
{
    return !((*word(j, k) >> 4) & 0xf);
}

/* both ports in use: stopped, lowered in order, and back as they were */
static void sleep_and_back(void)
{
    uint32_t saved[2][4];
    uint64_t ascs[2] = {ASC0, ASC1};

    fresh();
    for (int j = 0; j < 2; j++)
        for (int k = 0; k < 4; k++)
            saved[j][k] = *word(j, k);
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == 0);
    assert(d.lowered == 3 && d.adma_lowered == 3 && d.stopped == 3 && !d.stuck && !d.wr_dis);
    for (int j = 0; j < 2; j++) {
        for (int k = 0; k < 4; k++)
            assert(off(j, k));
        assert(asc[j] == 0 && writes_to(ascs[j], 0) == 2);
        /* 4: the ADMA before the stop; the stop before the CPU word; CPU, FE, SYS */
        assert(first_write(PS + words[j][3], 0) < first_write(ascs[j], 0));
        assert(last_write(ascs[j], 0) < first_write(PS + words[j][0], 0));
        assert(first_write(PS + words[j][0], 0) < first_write(PS + words[j][1], 0));
        assert(first_write(PS + words[j][1], 0) < first_write(PS + words[j][2], 0));
    }
    /* 10: DISPEXT0 before DISPEXT1 */
    assert(last_write(PS + words[0][2], 0) < first_write(PS + words[1][3], 0));

    unsigned int mark = log_n;

    hv_s2r_t8142_dispext_back(&d, &io);
    assert(!d.late && !d.lowered && !d.adma_lowered);
    for (int j = 0; j < 2; j++) {
        for (int k = 0; k < 4; k++)
            assert(*word(j, k) == saved[j][k]);
        /* 3: SYS, FE, CPU; 4: the ADMA once SYS is up */
        assert(first_write(PS + words[j][2], mark) < first_write(PS + words[j][1], mark));
        assert(first_write(PS + words[j][1], mark) < first_write(PS + words[j][0], mark));
        assert(first_write(PS + words[j][2], mark) < first_write(PS + words[j][3], mark));
        assert(!touched(ascs[j], mark)); /* the firmware is not started again */
    }

    /* 9: a second back() does nothing */
    mark = log_n;
    hv_s2r_t8142_dispext_back(&d, &io);
    assert(log_n == mark && !d.late);
}

/* 1, 2: a word idled by the hardware, a CPU below full power, a firmware not running */
static void idle_ports(void)
{
    fresh();
    *word(0, 0) = AUTO | 0xf;            /* idled: ACTUAL 0, target on */
    *word(1, 0) = AUTO | 0x40 | 0xf;     /* partly on */
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == 0);
    assert(!touched(ASC0, 0) && !touched(ASC1, 0) && !d.stopped);
    for (int j = 0; j < 2; j++)
        for (int k = 0; k < 3; k++)
            assert(writes_to(PS + words[j][k], 0) >= 1 && !(*word(j, k) & 0xf));
    hv_s2r_t8142_dispext_back(&d, &io);
    assert(!d.late);
    assert(*word(0, 0) & AUTO && (*word(0, 0) & 0xf) == 0xf); /* back under AUTO, target on */

    fresh();
    asc[0] = 0x1; /* full power, not running: read, never written */
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == 0);
    assert(touched(ASC0, 0) && !writes_to(ASC0, 0) && d.stopped == 2);
    hv_s2r_t8142_dispext_back(&d, &io);
}

/* 5: a CPU word that stays on refuses; back() gives every word back */
static void stuck_cpu(void)
{
    fresh();
    stuck_pa = PS + words[1][0];
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == -1);
    assert(d.stuck == 2 && d.stopped == 3);
    assert(now_us >= 5000 && now_us < 20000); /* waited, and not forever */
    stuck_pa = 0;
    hv_s2r_t8142_dispext_back(&d, &io);
    assert(!d.late);
    for (int j = 0; j < 2; j++)
        for (int k = 0; k < 4; k++)
            assert(((*word(j, k) >> 4) & 0xf) == 0xf);
}

/* 11: a pipe the firmware left on refuses, with nothing written and nothing to give back */
static void pipes_on(void)
{
    static const uint32_t pipe[2][7] = {
        {0x528, 0x530, 0x538, 0x540, 0x548, 0x550, 0x570},
        {0x4a8, 0x4b0, 0x4b8, 0x4c0, 0x4c8, 0x4d0, 0x558},
    };

    for (int j = 0; j < 2; j++)
        for (int k = 0; k < 7; k++)
            for (uint32_t want = 0; want < 4; want++) {
                fresh();
                *at(PS + pipe[j][k]) = 0x3ff;
                assert(hv_s2r_t8142_dispext_down(&d, &io, want) == -1);
                assert(d.pipes == 1u << (8 * j + k) && !d.stuck && !d.lowered);
                hv_s2r_t8142_dispext_back(&d, &io);
                for (unsigned int i = 0; i < log_n; i++)
                    assert(!log_[i].w);
                assert(!touched(ASC0, 0) && !touched(ASC1, 0));
            }

    /* off, whatever is asked for: no refusal, and never written */
    fresh();
    for (int j = 0; j < 2; j++)
        for (int k = 0; k < 7; k++)
            *at(PS + pipe[j][k]) = 0x30f;
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == 0 && !d.pipes);
    hv_s2r_t8142_dispext_back(&d, &io);
    for (int j = 0; j < 2; j++)
        for (int k = 0; k < 7; k++)
            assert(!writes_to(PS + pipe[j][k], 0));
}

/* 12: the internal display's CPU word on refuses the same way */
static void internal_on(void)
{
    for (uint32_t want = 0; want < 4; want++) {
        fresh();
        *at(PS + 0x10000) = AUTO | 0x4f;
        assert(hv_s2r_t8142_dispext_down(&d, &io, want) == -1);
        assert(d.disp_on == 4 && !d.pipes && !d.stuck && !d.lowered);
        hv_s2r_t8142_dispext_back(&d, &io);
        for (unsigned int i = 0; i < log_n; i++)
            assert(!log_[i].w);
    }
}

/* 8: a port left out is only read, and only the firmware's own domains (11) */
static void missing_port(void)
{
    fresh();
    ps[wr_dis[0][0] / 4] = 1u << wr_dis[0][1];
    assert(hv_s2r_t8142_dispext_down(&d, &io, 2) == 0);
    for (int k = 0; k < 4; k++)
        assert(!touched(PS + words[0][k], 0));
    assert(!touched(ASC0, 0) && !writes_to(PS + wr_dis[0][0], 0));
    assert(d.lowered == 2 && off(1, 0));
    hv_s2r_t8142_dispext_back(&d, &io);
    for (int k = 0; k < 4; k++)
        assert(!touched(PS + words[0][k], 0));

    fresh();
    assert(hv_s2r_t8142_dispext_down(&d, &io, 0) == 0 && !d.lowered);
    hv_s2r_t8142_dispext_back(&d, &io);
    assert(log_n == 2 * HV_S2R_T8142_DISPEXT_PIPES + 1); /* and DISP_CPU (12) */
    for (unsigned int i = 0; i < log_n; i++)
        assert(!log_[i].w);
}

/* 7: the write-disable bit cleared and left so; the register's other bits kept */
static void write_disable(void)
{
    fresh();
    ps[wr_dis[0][0] / 4] = (1u << wr_dis[0][1]) | 0x5;
    ps[wr_dis[1][0] / 4] = (1u << wr_dis[1][1]) | 0xa00;
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == 0 && d.wr_dis == 3);
    assert(ps[wr_dis[0][0] / 4] == 0x5 && ps[wr_dis[1][0] / 4] == 0xa00);
    /* before the port's first power word */
    assert(first_write(PS + wr_dis[0][0], 0) < first_write(PS + words[0][3], 0));
    hv_s2r_t8142_dispext_back(&d, &io);
    assert(ps[wr_dis[0][0] / 4] == 0x5 && ps[wr_dis[1][0] / 4] == 0xa00);

    fresh();
    ps[wr_dis[0][0] / 4] = 0x5; /* clear already: not written */
    assert(hv_s2r_t8142_dispext_down(&d, &io, 1) == 0 && !d.wr_dis);
    assert(!writes_to(PS + wr_dis[0][0], 0));
    hv_s2r_t8142_dispext_back(&d, &io);
}

/* 3, 4, 6: what was off stays off; a SYS that does not come back keeps the ADMA down */
static void the_way_back(void)
{
    fresh();
    for (int k = 0; k < 4; k++)
        *word(1, k) = 0; /* port 1 off before the sleep */
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == 0);
    assert(d.lowered == 3 && d.adma_lowered == 1 && d.stopped == 1);
    unsigned int mark = log_n;
    hv_s2r_t8142_dispext_back(&d, &io);
    for (int k = 0; k < 4; k++)
        assert(*word(1, k) == 0 && !writes_to(PS + words[1][k], mark));

    fresh();
    dead_pa = PS + words[0][2]; /* SYS does not come back */
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == 0);
    mark = log_n;
    hv_s2r_t8142_dispext_back(&d, &io);
    assert(d.late >= 1);
    assert(!writes_to(PS + words[0][3], mark) && off(0, 3)); /* 4 */
    assert(((*word(1, 3) >> 4) & 0xf) == 0xf);                /* the other port's is back */

    fresh();
    dead_pa = PS + words[1][0]; /* a CPU word that does not come back is counted */
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == 0);
    hv_s2r_t8142_dispext_back(&d, &io);
    assert(d.late == 1);
}

/* an ADMA that stays on is reported, not a refusal */
static void adma_stuck(void)
{
    fresh();
    stuck_pa = PS + words[0][3];
    assert(hv_s2r_t8142_dispext_down(&d, &io, 3) == 0 && d.adma_stuck == 1 && !d.stuck);
    stuck_pa = 0;
    hv_s2r_t8142_dispext_back(&d, &io);
}

/* one port's words down and back at once, whatever its pipes; the other port is not touched */
static void cycle(void)
{
    static const uint64_t ascs[2] = {ASC0, ASC1};
    static const uint32_t pipe[2] = {0x528, 0x4b8};

    for (int j = 0; j < 2; j++)
        for (int left_on = 0; left_on < 2; left_on++) {
            uint32_t saved[4];

            fresh();
            asc[j] = 0; /* stopped before */
            *at(PS + pipe[j]) = left_on ? 0x3ff : 0x30f;
            for (int k = 0; k < 4; k++)
                saved[k] = *word(j, k);
            assert(hv_s2r_t8142_dispext_cycle(&d, &io, j) == 0);
            assert(!d.stopped && !writes_to(ascs[j], 0));
            assert(d.pipes == (left_on ? 1u << (8 * j + (j ? 2 : 0)) : 0));
            assert(now_us <= HV_S2R_T8142_DISPEXT_CYCLE_US + 1000);
            for (int k = 0; k < 4; k++) {
                assert(writes_to(PS + words[j][k], 0) >= 2);
                assert(*word(j, k) == saved[k]);
                assert(!touched(PS + words[!j][k], 0));
            }
            assert(!touched(ascs[!j], 0) && !writes_to(PS + pipe[j], 0));
        }

    fresh();
    stuck_pa = PS + words[0][0];
    assert(hv_s2r_t8142_dispext_cycle(&d, &io, 0) == -1 && d.stuck == 1);
    fresh();
    dead_pa = PS + words[1][0];
    assert(hv_s2r_t8142_dispext_cycle(&d, &io, 1) == -1 && d.late == 1);
}

int main(void)
{
    assert(hv_s2r_t8142_dispext_cpu_word(0) == PS + 0x428);
    assert(hv_s2r_t8142_dispext_cpu_word(1) == PS + 0x3b8);
    assert(hv_s2r_t8142_dispext_cpu_word(2) == 0);
    sleep_and_back();
    idle_ports();
    stuck_cpu();
    pipes_on();
    internal_on();
    missing_port();
    write_disable();
    the_way_back();
    adma_stuck();
    cycle();
    for (int j = 0; j < HV_S2R_T8142_DISPEXT_PORTS; j++)
        printf("%s %d %llx %x %x\n", hv_s2r_t8142_dispext_windows[j].node,
               hv_s2r_t8142_dispext_windows[j].idx,
               (unsigned long long)hv_s2r_t8142_dispext_windows[j].reg_base,
               hv_s2r_t8142_dispext_windows[j].offset, hv_s2r_t8142_dispext_windows[j].size);
    return 0;
}
"""


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_t8142_dispext")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_t8142_dispext.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_ports_lowered_and_back(output):
    # each port's ASC is the ADT's dcpext<n> reg[0], CPU_CONTROL only (8)
    assert output.splitlines() == [
        "/arm-io/dcpext0 0 506e00000 44 4",
        "/arm-io/dcpext1 0 3aae00000 44 4",
    ]


def test_commit_order_and_refusal():
    c = (WIN / "hv_s2r_soc.c").read_text()
    down = c[c.index("static u64 s2r_soc_down(void *arg)"):c.index("static void s2r_soc_early")]
    up = c[c.index("static void s2r_soc_up(void *arg)"):c.index("static bool soc_backs_off")]
    # 24: after the PMP's last check, before the SEP is told, and a refusal undoes it all
    assert down.index("soc_pmp_check(s, false)") < down.index("hv_s2r_t8142_dispext_down(")
    assert down.index("hv_s2r_t8142_dispext_down(") < down.index("hv_sep_soc_stop(")
    refuse = down[down.index("hv_s2r_t8142_dispext_down("):down.index("hv_sep_soc_stop(")]
    for need in ("hv_s2r_t8142_dispext_back(", "hv_s2r_aic_restore(", "hv_s2r_t8142_finish(",
                 "HV_S2R_SOC_DISPEXT", "return 0;"):
        assert need in refuse, need
    sep = down[down.index("hv_sep_soc_stop("):down.index("soc_pmp_stop(s)")]
    assert sep.index("hv_s2r_t8142_dispext_back(") < sep.index("hv_s2r_aic_restore(")
    # back before finish(), so before the PMP's and the extra words', and counted as a domain
    assert up.index("hv_s2r_t8142_dispext_back(") < up.index("hv_s2r_t8142_finish(")
    assert "s->x.late" in up[up.index("a.ps_late"):]
    assert "v == HV_S2R_SOC_DISPEXT" in c[c.index("static bool soc_backs_off"):]
