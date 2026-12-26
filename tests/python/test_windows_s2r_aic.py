# SPDX-License-Identifier: MIT
"""The AIC around a sleep of the SoC (src/hv/windows/hv_s2r_aic.h), simulated.

The simulated controller has two dies of lines with configuration, mask and software words, an
event word that hands out raised, unmasked lines and masks them, and the three global words.  A
sleep wipes all of it.  The cases follow the list of failures in the header.  Nothing here touches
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
#include "hv_s2r_aic.h"

#define BASE  0x28e100000ULL
#define DIES  2
#define MAX   2048
#define NR    1700
#define WORDS (MAX / 32)
#define CFG   0x10000
#define STRIDE (4 * MAX + 5 * 4 * WORDS)
#define EVENT 0xc000

static const struct hv_s2r_aic_layout L = {
    .base = BASE, .version = 3, .nr_die = DIES, .nr_irq = NR, .max_irq = MAX,
    .die_stride = STRIDE, .event = EVENT, .irq_cfg = CFG,
    .sw_set = CFG + 4 * MAX, .sw_clr = CFG + 4 * MAX + 4 * WORDS,
    .mask_set = CFG + 4 * MAX + 8 * WORDS, .mask_clr = CFG + 4 * MAX + 12 * WORDS,
};

static uint32_t cfg[DIES][MAX], mask[DIES][WORDS], sw[DIES][WORDS], hw[DIES][WORDS];
static uint32_t config, timeout, prio;
static unsigned long accesses, cfg_writes, global_writes;
static int stuck, checking;

/* what restore() has to end with */
static uint32_t want_cfg[DIES][MAX], want_mask[DIES][WORDS], want_config;

static int bit(const uint32_t *w, uint32_t n)
{
    return (w[n / 32] >> (n % 32)) & 1;
}

/* which block of which die, and which word in it */
static int find(uint64_t pa, uint32_t *die, uint32_t *idx)
{
    uint64_t off;

    assert(!(pa & 3));
    if (pa < BASE + CFG || pa >= BASE + CFG + DIES * STRIDE)
        return -1;
    off = pa - BASE - CFG;
    *die = off / STRIDE;
    off %= STRIDE;
    if (off < 4 * MAX) {
        *idx = off / 4;
        assert(*idx < NR); /* not past the lines in use */
        return 0;
    }
    off -= 4 * MAX;
    *idx = (off / 4) % WORDS;
    assert(*idx < (NR + 31) / 32);
    return 1 + off / (4 * WORDS); /* 1 sw_set, 2 sw_clr, 3 mask_set, 4 mask_clr, 5 hw_state */
}

static uint32_t r32(void *ctx, uint64_t pa)
{
    uint32_t die, idx;

    (void)ctx;
    accesses++;
    if (pa == BASE + EVENT) {
        if (stuck)
            return 1u << 16 | 5;
        for (die = 0; die < DIES; die++)
            for (uint32_t n = 0; n < NR; n++)
                if (bit(hw[die], n) && !bit(mask[die], n)) {
                    mask[die][n / 32] |= 1u << (n % 32);
                    return die << 24 | 1u << 16 | n;
                }
        return 0;
    }
    if (pa == BASE + HV_S2R_AIC_CONFIG)
        return config;
    if (pa == BASE + HV_S2R_AIC_TIMEOUT)
        return timeout;
    if (pa == BASE + HV_S2R_AIC_CLUSTER_PRIO)
        return prio;
    switch (find(pa, &die, &idx)) {
    case 0:
        return cfg[die][idx];
    case 1:
        return sw[die][idx];
    case 3:
    case 4:
        return mask[die][idx];
    }
    printf("read of %llx\n", (unsigned long long)pa);
    abort();
}

static void w32(void *ctx, uint64_t pa, uint32_t val)
{
    uint32_t die, idx;

    (void)ctx;
    accesses++;
    if (pa == BASE + HV_S2R_AIC_CONFIG || pa == BASE + HV_S2R_AIC_TIMEOUT ||
        pa == BASE + HV_S2R_AIC_CLUSTER_PRIO) {
        global_writes++;
        if (pa == BASE + HV_S2R_AIC_CONFIG)
            config = val;
        else if (pa == BASE + HV_S2R_AIC_TIMEOUT)
            timeout = val;
        else
            prio = val;
        return;
    }
    switch (find(pa, &die, &idx)) {
    case 0:
        /* only behind a mask */
        assert(bit(mask[die], idx));
        cfg_writes++;
        cfg[die][idx] = val;
        return;
    case 1:
        sw[die][idx] |= val;
        return;
    case 2:
        sw[die][idx] &= ~val;
        return;
    case 3:
        mask[die][idx] |= val;
        return;
    case 4:
        if (checking) {
            /* a line unmasked is one that is ready: its word back, the controller on */
            assert(config == want_config);
            for (uint32_t k = 0; k < 32; k++)
                if ((val >> k) & 1 && idx * 32 + k < NR)
                    assert(cfg[die][idx * 32 + k] == want_cfg[die][idx * 32 + k]);
        }
        mask[die][idx] &= ~val;
        return;
    }
    printf("write of %llx\n", (unsigned long long)pa);
    abort();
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
    (void)us;
}

static const struct hv_s2r_t8142_io io = {r32, w32, r64, w64, delay_us, NULL};
static struct hv_s2r_aic a;
static uint32_t buf[DIES * NR];

/* as Windows had it */
static void fill(void)
{
    memset(&a, 0xa5, sizeof(a));
    a.saved = 0;
    memset(hw, 0, sizeof(hw));
    memset(sw, 0, sizeof(sw));
    for (int d = 0; d < DIES; d++) {
        for (int n = 0; n < MAX; n++)
            cfg[d][n] = n < NR ? (uint32_t)(n * 2654435761u + d) & 0xef : 0;
        for (int w = 0; w < WORDS; w++)
            mask[d][w] = 32 * w >= NR ? 0 : (uint32_t)(w * 0x9e3779b9u ^ d) | 1;
        if (NR % 32)
            mask[d][NR / 32] &= (1u << (NR % 32)) - 1;
        for (int w = (NR + 31) / 32; w < WORDS; w++)
            mask[d][w] = 0;
    }
    config = 0x10000001;
    timeout = 0x123;
    prio = 0x77;
    memcpy(want_cfg, cfg, sizeof(cfg));
    memcpy(want_mask, mask, sizeof(mask));
    want_config = config;
    accesses = cfg_writes = global_writes = 0;
    stuck = checking = 0;
}

static void wipe(void)
{
    memset(cfg, 0, sizeof(cfg));
    for (int d = 0; d < DIES; d++)
        for (int w = 0; w < (NR + 31) / 32; w++)
            mask[d][w] = ~0u;
    memset(sw, 0, sizeof(sw));
    config = timeout = prio = 0;
}

static void all_masked(void)
{
    for (int d = 0; d < DIES; d++)
        for (int n = 0; n < NR; n++)
            assert(bit(mask[d], n));
}

static void as_before(void)
{
    assert(!memcmp(cfg, want_cfg, sizeof(cfg)));
    assert(!memcmp(mask, want_mask, sizeof(mask)));
    assert(config == want_config && timeout == 0x123 && prio == 0x77);
}

/* 3, 4, 5, 6, 7, 8, 9 */
static void there_and_back(void)
{
    fill();
    sw[0][1] = 0x5;  /* two lines raised by software */
    sw[1][3] = 0x80;
    /* the wake source, unmasked, on die 1; and a line Windows has masked */
    want_mask[1][152 / 32] &= ~(1u << (152 % 32));
    mask[1][152 / 32] = want_mask[1][152 / 32];
    want_mask[0][40 / 32] |= 1u << (40 % 32);
    mask[0][40 / 32] = want_mask[0][40 / 32];
    assert(hv_s2r_aic_save(&a, &io, &L, buf, DIES * NR) == HV_S2R_AIC_OK);
    all_masked();
    assert(a.sw_lost == 3);
    assert(hv_s2r_aic_take(&a, &io, 64) == 0); /* nothing gets through the masks */

    /* the last WFI: the wake source raises, but every line is masked; the reset */
    hw[1][152 / 32] |= 1u << (152 % 32);
    hw[0][40 / 32] |= 1u << (40 % 32);
    assert(hv_s2r_aic_take(&a, &io, 64) == 0);
    wipe();

    /* on the way back, raised already, before restore(): taken by aura */
    mask[1][152 / 32] &= ~(1u << (152 % 32));
    assert(hv_s2r_aic_take(&a, &io, 64) == 1 && a.taken == 1);
    assert(bit(mask[1], 152));

    checking = 1;
    hv_s2r_aic_restore(&a, &io);
    checking = 0;
    as_before();
    assert(!memcmp(sw, (uint32_t[DIES][WORDS]){0}, sizeof(sw)));
    assert(a.restored > 0);
    /* 6: Windows now gets the wake source's line, but not the one it masked */
    assert(bit(hw[1], 152) && !bit(mask[1], 152));
    assert(bit(hw[0], 40) && bit(mask[0], 40));

    /* 11: only once */
    accesses = 0;
    hv_s2r_aic_restore(&a, &io);
    assert(accesses == 0);
}

/* 8: a sleep that did not happen writes no configuration and no global word */
static void no_sleep(void)
{
    fill();
    assert(hv_s2r_aic_save(&a, &io, &L, buf, DIES * NR) == HV_S2R_AIC_OK);
    cfg_writes = global_writes = 0;
    hv_s2r_aic_restore(&a, &io);
    as_before();
    assert(cfg_writes == 0 && global_writes == 0 && a.restored == 0);
}

/* 1, 2: refused without a single access */
static void refused(void)
{
    struct hv_s2r_aic_layout l;

#define BAD(change, want)                                                              \
    do {                                                                               \
        fill();                                                                        \
        l = L;                                                                         \
        change;                                                                        \
        assert(hv_s2r_aic_save(&a, &io, &l, buf, DIES * NR) == (want));                \
        assert(accesses == 0 && !a.saved);                                             \
        hv_s2r_aic_restore(&a, &io);                                                   \
        assert(accesses == 0);                                                         \
    } while (0)

    BAD(l.version = 2, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.base = 0, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.nr_die = 0, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.nr_die = HV_S2R_AIC_MAX_DIES + 1, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.nr_irq = 0, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.nr_irq = MAX + 1, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.max_irq = HV_S2R_AIC_MAX_IRQ + 32, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.max_irq = MAX - 1, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.die_stride = STRIDE - 4, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.mask_clr = l.irq_cfg + 4 * MAX + 12 * WORDS + 2, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.mask_clr = l.irq_cfg + STRIDE, HV_S2R_AIC_BAD_LAYOUT);
    BAD(l.event = 0, HV_S2R_AIC_BAD_LAYOUT);

    fill();
    assert(hv_s2r_aic_save(&a, &io, &L, buf, DIES * NR - 1) == HV_S2R_AIC_NO_ROOM);
    assert(accesses == 0 && !a.saved);
    assert(hv_s2r_aic_save(&a, &io, &L, NULL, DIES * NR) == HV_S2R_AIC_NO_ROOM);
    assert(accesses == 0 && !a.saved);
}

/* 10 */
static void endless(void)
{
    fill();
    assert(hv_s2r_aic_save(&a, &io, &L, buf, DIES * NR) == HV_S2R_AIC_OK);
    stuck = 1;
    assert(hv_s2r_aic_take(&a, &io, 64) == 64);
    stuck = 0;
    hv_s2r_aic_restore(&a, &io);
    as_before();
}

/* a second sleep after the first starts from what the first gave back */
static void twice(void)
{
    there_and_back();
    memcpy(want_mask, mask, sizeof(mask));
    assert(hv_s2r_aic_save(&a, &io, &L, buf, DIES * NR) == HV_S2R_AIC_OK);
    all_masked();
    wipe();
    hv_s2r_aic_restore(&a, &io);
    as_before();
}

int main(void)
{
    there_and_back();
    no_sleep();
    refused();
    endless();
    twice();
    printf("ok\n");
    return 0;
}
"""


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_aic")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_aic.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_aic_through_a_sleep(output):
    assert output.strip() == "ok"
