# SPDX-License-Identifier: MIT
"""The M5's side of a sleep of the SoC (src/hv/windows/hv_s2r_t8142.h), against a simulated one.

The registers behind the module's windows are plain memory with the few reactions its waits
depend on.  The test takes them down, throws them away as the sleep does, brings them back and
compares.  It shows that every word comes back, in which order, and that no access leaves the
windows; it cannot show that the list of words is complete.  Nothing here touches hardware.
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
#include "hv_s2r_t8142.h"

#define PS      0x380700000ULL
#define PS_AON  0x388280000ULL
#define CLUSTER 0x380780000ULL
#define CLLT    0x380768050ULL
#define MEMCLK  0x380038000ULL
#define CLK     0x380038100ULL
#define AMCC(n) (0x220028000ULL + (n) * 0x40000ULL)
#define CFG(n)  (0x22002a000ULL + (n) * 0x40000ULL)
#define NI(n)   (0x24f010000ULL + (n) * 0x1000000ULL)
#define MCC(n)  (0x221000580ULL + (n) * 0x200000ULL)
#define VOTER   0x38270c000ULL

#define AUTO (1u << 28)

static uint32_t *mem[64], *before[64];
static unsigned long now, first_w[8], last_w[8], last_write, waited;
static int stuck_ps, child, parent, all_dead, cluster_stuck, jitter;
static uint32_t jitter_val, strobed;

enum { B_PS, B_CLUSTER, B_MEM, B_CLK, B_CLLT, B_PWRGATE, B_NONE };

/* the memory slices: reading one of these power words hangs a J815 */
static const uint32_t slices[] = {0x1d8, 0x1e0, 0x1e8, 0x1f0, 0x218, 0x220, 0x228, 0x230};

static uint32_t *at(uint64_t pa, unsigned len)
{
    assert(!(pa & (len - 1)));
    for (size_t i = 0; i < sizeof(slices) / sizeof(slices[0]); i++)
        assert(pa != PS + slices[i]);
    for (size_t i = 0; i < hv_s2r_t8142_window_count; i++) {
        const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_windows[i];
        uint64_t base = w->reg_base + w->offset;

        if (pa >= base && pa + len <= base + w->size)
            return &mem[i][(pa - base) / 4];
    }
    printf("outside every window: %llx\n", (unsigned long long)pa);
    abort();
}

static int in(uint64_t pa, uint64_t base, uint64_t size)
{
    return pa >= base && pa < base + size;
}

static int block(uint64_t pa)
{
    if (in(pa, PS, 0x18000) || in(pa, PS_AON, 0x10000))
        return B_PS;
    if (in(pa, CLUSTER, 8))
        return B_CLUSTER;
    if (in(pa, MEMCLK, 4) || in(pa, CLK, 0xfc0))
        return B_CLK;
    if (pa == CLLT)
        return B_CLLT;
    if (in(pa, 0x380724000ULL, 0x2000))
        return B_PWRGATE;
    if (in(pa, 0x220000000ULL, 0x2000000) || in(pa, NI(0), 0x6000000))
        return B_MEM;
    return B_NONE;
}

static int is64(uint64_t pa)
{
    for (int n = 0; n < 4; n++)
        if (in(pa, AMCC(n), 8) || in(pa, CFG(n), 0x18))
            return 1;
    return 0;
}

static void wrote(uint64_t pa)
{
    int b = block(pa);

    last_write = ++now;
    if (!first_w[b])
        first_w[b] = now;
    last_w[b] = now;
}

static uint32_t r32(void *ctx, uint64_t pa)
{
    (void)ctx;
    now++;
    assert(!is64(pa));
    if (jitter && pa == CLK + 7 * 0x20 + 0x14)
        return jitter_val++;
    return *at(pa, 4);
}

static void ps_write(uint64_t pa, uint32_t val)
{
    uint32_t *p = at(pa, 4);
    int off = in(pa, PS, 0x18000) ? (int)(pa - PS) : -1;
    uint32_t actual = *p & 0xf0, target = val & 0xf;
    int orphan = off >= 0 && off == child && target && !(*at(PS + parent, 4) & 0xf0);

    if (val & (1u << 10))
        actual = 0;
    else if (!all_dead && !(off >= 0 && off == stuck_ps) && !orphan)
        actual = target << 4;
    *p = (val & ~0xf0u) | actual;
}

static void w32(void *ctx, uint64_t pa, uint32_t val)
{
    uint32_t *p = at(pa, 4);

    (void)ctx;
    assert(!is64(pa));
    wrote(pa);
    if (block(pa) == B_PS) {
        ps_write(pa, val);
        return;
    }
    if (block(pa) == B_CLUSTER) {
        *p = (val & ~(1u << 4)) | (cluster_stuck ? 1u << 4 : 0);
        return;
    }
    for (int ch = 0; ch < 8; ch++)
        if (pa == MCC(ch) + 8) {
            /* a lane changes alone, and only right after its strobe */
            uint32_t diff = (*p ^ val) & 0x1111;

            if (diff)
                assert(strobed == diff << 16);
            strobed = val & 0x11110000;
            *p = val & ~0x11110000u;
            return;
        }
    *p = val;
}

static uint64_t r64(void *ctx, uint64_t pa)
{
    uint64_t v;

    (void)ctx;
    now++;
    assert(is64(pa));
    memcpy(&v, at(pa, 8), 8);
    return v;
}

static void w64(void *ctx, uint64_t pa, uint64_t val)
{
    uint64_t old;

    (void)ctx;
    assert(is64(pa));
    memcpy(&old, at(pa, 8), 8);
    for (int n = 0; n < 4; n++)
        if (pa == AMCC(n)) /* one bit at a time, both ways */
            assert((old ^ val) && !((old ^ val) & ((old ^ val) - 1)));
    wrote(pa);
    memcpy(at(pa, 8), &val, 8);
}

static void delay_us(void *ctx, uint32_t us)
{
    (void)ctx;
    waited += us;
}

static const struct hv_s2r_t8142_io io = {r32, w32, r64, w64, delay_us, NULL};
static struct hv_s2r_t8142 s;

static void put(uint64_t pa, uint32_t v)
{
    *at(pa, 4) = v;
}

static void remember(void)
{
    for (size_t i = 0; i < hv_s2r_t8142_window_count; i++)
        memcpy(before[i], mem[i], hv_s2r_t8142_windows[i].size);
}

static void fill(void)
{
    static const uint32_t some_off[] = {0x300, 0x2f0, 0x290, 0x598, 0x10000};

    memset(&s, 0xa5, sizeof(s)); /* nothing may count on a cleared save area */
    stuck_ps = child = parent = -1;
    all_dead = cluster_stuck = jitter = 0;
    assert(hv_s2r_t8142_window_count <= 64);
    for (size_t i = 0; i < hv_s2r_t8142_window_count; i++) {
        const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_windows[i];
        uint64_t base = w->reg_base + w->offset;

        free(mem[i]);
        free(before[i]);
        assert(!(w->size & 3));
        mem[i] = calloc(1, w->size);
        before[i] = calloc(1, w->size);
        for (uint32_t k = 0; k < w->size / 4; k++) {
            uint32_t v = (uint32_t)(0x9e3779b9u * (k + 1) + i * 0x1003f);

            if (block(base) == B_PS) { /* on under AUTO, on without it, off, idled under AUTO */
                static const uint32_t kinds[] = {AUTO | 0x0f0000ff, 0xff, 0, AUTO | 0xf};

                v = kinds[(k ^ (k >> 2)) % 4];
            }
            mem[i][k] = v;
        }
    }
    for (size_t i = 0; i < sizeof(some_off) / sizeof(some_off[0]); i++)
        put(PS + some_off[i], 0);
    put(PS + 0xc00, AUTO | 0x40f); /* held off by its disable bit, as after the enclave's stop */
    put(PS + 0x2c8, AUTO | 0xff);
    put(PS_AON + 0xc8, 0xff);
    put(PS_AON + 0xd0, AUTO | 0xff);
    put(CLUSTER, 0xef);
    put(CLUSTER + 4, 0x10f);
    put(CLLT, 0x30001);
    for (int n = 0; n < 4; n++) {
        put(AMCC(n), 0x80000c01 | (n == 3 ? 0x1e : 0x1fe));
        put(AMCC(n) + 4, 0x1234);
    }
    for (int ch = 0; ch < 8; ch++) {
        put(MCC(ch) + 4, ch == 2 ? 0x2a5 : 0x3ff);
        put(MCC(ch) + 8, (ch == 4 ? 0x0101 : 0x1111) | 0xc00c0000);
    }
    remember();
    memset(first_w, 0, sizeof(first_w));
    memset(last_w, 0, sizeof(last_w));
    now = waited = 0;
}

static uint32_t was(uint64_t pa)
{
    uint32_t *p = at(pa, 4);

    for (size_t i = 0; i < hv_s2r_t8142_window_count; i++)
        if (p >= mem[i] && p < mem[i] + hv_s2r_t8142_windows[i].size / 4)
            return before[i][p - mem[i]];
    abort();
}

static void down(void)
{
    unsigned long usb_done;

    hv_s2r_t8142_usb_down(&s, &io);
    assert(!(*at(PS + 0x2c8, 4) & 0xff) && !(*at(PS_AON + 0xc8, 4) & 0xff) &&
           !(*at(PS_AON + 0xd0, 4) & 0xff));
    usb_done = now;

    hv_s2r_t8142_memory_down(&s, &io);
    assert(first_w[B_MEM] > usb_done);
    assert(first_w[B_CLK] > last_w[B_MEM]); /* the clock only once the memory side is down */
    assert(!first_w[B_CLUSTER] && !first_w[B_CLLT]);
    for (int n = 0; n < 4; n++)
        assert(*at(AMCC(n), 4) == 0x80000c01 && *at(AMCC(n) + 4, 4) == 0x1234);
    for (int n = 0; n < 6; n++)
        assert(*at(NI(n), 4) == 0);
    for (int ch = 0; ch < 8; ch++)
        assert(*at(MCC(ch) + 4, 4) == 0 && *at(MCC(ch) + 8, 4) == 0xc00c0000);
    assert(*at(MEMCLK, 4) == 0x30000);
    assert(*at(VOTER, 4) == 0);

    hv_s2r_t8142_power_down(&s, &io);
    assert(first_w[B_CLUSTER] > last_w[B_CLK] && first_w[B_CLLT] > last_w[B_CLUSTER]);
    assert(last_write == last_w[B_CLLT]); /* then only reads: the record is what the commit sees */
    assert(!(*at(CLUSTER, 4) & 0xf) && !(*at(CLUSTER + 4, 4) & 0xf));
    assert(*at(CLLT, 4) == 1);
}

static void lose(void)
{
    for (size_t i = 0; i < hv_s2r_t8142_window_count; i++)
        memset(mem[i], 0, hv_s2r_t8142_windows[i].size);
}

static void up(void)
{
    memset(first_w, 0, sizeof(first_w));
    memset(last_w, 0, sizeof(last_w));
    hv_s2r_t8142_up(&s, &io);
    assert(last_w[B_CLUSTER] < first_w[B_PS]);
    assert(last_w[B_PS] < first_w[B_CLK]);
    assert(last_w[B_CLK] < first_w[B_MEM]);
}

/* a power word: the same target and AUTO, and it really reached its state */
static void check_ps(uint64_t pa)
{
    uint32_t v = *at(pa, 4), w = was(pa);

    if (!(w & 0xf)) {
        assert(!(v & 0xff));
        return;
    }
    assert((v & 0xf) == (w & 0xf) && (v & AUTO) == (w & AUTO) && !(v & (1u << 10)));
    if (w & 0xf0)
        assert((v & 0xf0) == (w & 0xf0));
}

static void check_back(void)
{
    static const uint32_t ps[] = {0x110, 0x118, 0x120, 0x190, 0x2c8,  0x2f0,  0x300,  0x340, 0x348,
                                  0x358, 0x5a0, 0xc00, 0x4020, 0x8020, 0xc010, 0x10000, 0x10078};
    static const uint32_t aon[] = {0x58, 0x88, 0xa8, 0xc8, 0xd0, 0x100, 0x4000, 0x8088, 0xc060};
    static const int ni_words[] = {15, 16, 28, 30, 21, 14};

    for (size_t i = 0; i < sizeof(ps) / sizeof(ps[0]); i++)
        check_ps(PS + ps[i]);
    for (size_t i = 0; i < sizeof(aon) / sizeof(aon[0]); i++)
        check_ps(PS_AON + aon[i]);
    assert((*at(CLUSTER, 4) & 0xf) == 0xf && (*at(CLUSTER + 4, 4) & 0xf) == 0xf);
    for (int n = 0; n < 4; n++) {
        /* the rest of this word is not ours to write */
        assert((*at(AMCC(n), 4) & 0x1fe) == (was(AMCC(n)) & 0x1fe));
        for (int k = 0; k < (n ? 4 : 6); k++)
            assert(*at(CFG(n) + 4 * k, 4) == was(CFG(n) + 4 * k));
        assert(*at(CFG(n) + 0x4000, 4) == was(CFG(n) + 0x4000));
    }
    for (int n = 0; n < 6; n++)
        for (int k = 0; k < ni_words[n]; k++)
            assert(*at(NI(n) + 4 * k, 4) == was(NI(n) + 4 * k));
    for (int ch = 0; ch < 8; ch++) {
        assert(*at(MCC(ch), 4) == was(MCC(ch)));
        assert(*at(MCC(ch) + 4, 4) == was(MCC(ch) + 4));
        assert((*at(MCC(ch) + 8, 4) & 0x1111) == (was(MCC(ch) + 8) & 0x1111));
        assert(*at(MCC(ch) + 0xc, 4) == was(MCC(ch) + 0xc));
        assert(*at(MCC(ch) + 0x100, 4) == was(MCC(ch) + 0x100));
        for (int g = 0; g < 10; g++)
            if (was(MCC(ch) + 4) & (1u << g))
                for (int k = 0; k < 6; k++)
                    assert(*at(MCC(ch) + 0x10 + g * 0x18 + 4 * k, 4) ==
                           was(MCC(ch) + 0x10 + g * 0x18 + 4 * k));
    }
    assert(*at(MEMCLK, 4) == was(MEMCLK));
    for (int n = 0; n < 126; n++)
        for (int k = 0x10; k <= 0x14; k += 4)
            assert(*at(CLK + n * 0x20 + k, 4) == was(CLK + n * 0x20 + k));
}

static void lost_and_back(void)
{
    fill();
    down();
    lose();
    up();
    check_back();
    assert(s.ps_late == 0 && s.cluster_late == 0 && s.clk_unsteady == 0 && s.ps_rewoken > 50);
    assert(s.cfg_lost == 0xe); /* said, not repaired: see mem_restore() */
}

/* a wake source fires at the commit: nothing was lost, and the same way back must hold */
static void never_slept(void)
{
    fill();
    put(PS + 0xc00, AUTO | 0x400); /* held off and not asked for: still has to be let go */
    remember();
    down();
    up();
    check_back();
    assert(!(*at(PS + 0xc00, 4) & 0x400));
    assert(s.cfg_lost == 0 && s.ps_late == 0);
}

static void broken_domain(void)
{
    fill();
    put(PS + 0x120, 0xff);
    down();
    lose();
    stuck_ps = 0x120;
    up();
    assert(s.ps_late == 1);
    assert(waited < 50000);
}

/* neither is among the words with a known order, and the child's word comes first */
static void late_parent(void)
{
    fill();
    put(PS + 0x110, AUTO | 0xff);
    put(PS + 0x4020, AUTO | 0xff);
    down();
    lose();
    child = 0x110;
    parent = 0x4020;
    up();
    assert(s.ps_late == 0);
    assert((*at(PS + 0x110, 4) & 0xff) == 0xff);
}

static void nothing_answers(void)
{
    fill();
    down();
    lose();
    all_dead = cluster_stuck = 1;
    hv_s2r_t8142_up(&s, &io);
    assert(s.cluster_late == 3);
    assert(s.ps_late > 50 && s.ps_late <= s.ps_rewoken);
    assert(waited < 5000000); /* well inside the watchdog's time */
}

static void unsteady_clock(void)
{
    fill();
    jitter = 1;
    down();
    assert(s.clk_unsteady == 1);
}

int main(void)
{
    lost_and_back();
    never_slept();
    broken_domain();
    late_parent();
    nothing_answers();
    unsteady_clock();
    for (size_t i = 0; i < hv_s2r_t8142_window_count; i++)
        printf("%s %d %llx\n", hv_s2r_t8142_windows[i].node, hv_s2r_t8142_windows[i].idx,
               (unsigned long long)hv_s2r_t8142_windows[i].reg_base);
    return 0;
}
"""


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_t8142")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_t8142.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_soc_comes_back_whole(output):
    # every window names where the ADT has it, so the caller can refuse another machine
    assert output
    assert all(line.startswith(("/arm-io/pmgr ", "/arm-io/mcc ")) for line in output.splitlines())
