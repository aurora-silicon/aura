# SPDX-License-Identifier: MIT
"""The M5's commit to a sleep of the SoC (src/hv/windows/hv_s2r_t8142_commit.h), simulated.

Behind the module's windows are plain registers, plus a PMU with a clock and an alarm on a bus
that can be slow, silent or in use, and watchdogs that count.  The cases follow the list of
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
#include "hv_s2r_t8142_commit.h"

#define PS     0x380700000ULL
#define PS_AON 0x388280000ULL
#define WAKE   0x388004000ULL
#define MISC   0x3882b8000ULL
#define TIMER  0x3882d4000ULL
#define WDT    0x3882b0000ULL
#define SPMI   0x388714000ULL
#define A0     0x388908420ULL

#define AUTO (1u << 28)
#define RX_EMPTY (1u << 30)
#define TX_EMPTY (1u << 14)

static uint32_t *mem[16], *before[16];
static unsigned long now_us, writes, committed_at;
static int committed, bus_dead, bus_dead_after, no_done, lost_reply, stuck_ps, ps_dead;
static int family; /* a domain waits for its parents, see tree[] */
static unsigned long slow_ps_at; /* one that comes back only then */

/* the PMU */
static uint8_t pmu[0x10000];
static uint64_t clock16; /* 1/65536 s */

/* its bus */
static uint32_t fifo[64], cmd, want_words, data_words, fifo_n;
static uint32_t xfers;
static uint32_t late[4], late_n; /* a reply that takes reply_us */
static unsigned long late_at;
static int slow_reply, reply_us;

static int in(uint64_t pa, uint64_t base, uint64_t size)
{
    return pa >= base && pa < base + size;
}

static uint32_t *at(uint64_t pa)
{
    static const uint32_t slices[] = {0x1d8, 0x1e0, 0x1e8, 0x1f0, 0x218, 0x220, 0x228, 0x230};

    assert(!(pa & 3));
    for (size_t i = 0; i < sizeof(slices) / sizeof(slices[0]); i++)
        assert(pa != PS + slices[i]); /* hangs a J815 */
    for (size_t i = 0; i < hv_s2r_t8142_commit_window_count; i++) {
        const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_commit_windows[i];

        if (in(pa, w->reg_base + w->offset, w->size))
            return &mem[i][(pa - w->reg_base - w->offset) / 4];
    }
    printf("outside every window: %llx\n", (unsigned long long)pa);
    abort();
}

static int rtc_armed(void)
{
    return (pmu[0x2000] & 0x41) == 0x41 && !(pmu[0x200e] & 1);
}

static uint32_t rtc_compare(void)
{
    uint32_t v;

    memcpy(&v, pmu + 0x2008, 4);
    return v;
}

static void push(uint32_t v)
{
    if (late_at > now_us) {
        late[late_n++] = v;
        return;
    }
    assert(fifo_n < 64);
    fifo[fifo_n++] = v;
}

static void pmu_answer(const uint32_t *data)
{
    uint32_t op = cmd & 0xff, len = (op & 7) + 1, reg = cmd >> 16;

    assert((cmd & 0x8000) && ((cmd >> 8) & 0x7f) == 0xe);
    assert((op & ~7u) == 0x30 || (op & ~7u) == 0x38);
    xfers++;
    if (bus_dead || (bus_dead_after && xfers > (uint32_t)bus_dead_after))
        return;
    if (lost_reply && --lost_reply == 0)
        return;
    if (slow_reply && --slow_reply == 0)
        late_at = now_us + reply_us;
    if ((op & ~7u) == 0x30) {
        for (uint32_t i = 0; i < len; i++) {
            uint8_t v = data[i / 4] >> (8 * (i % 4));

            if (reg + i == 0x2000) /* the event is cleared by writing it */
                v = (v & ~2) | (pmu[0x2000] & 2 & ~v);
            pmu[reg + i] = v;
        }
        push(op | 0xe00 | 0x8000);
    } else {
        for (int i = 0; i < 6; i++)
            pmu[0x2002 + i] = clock16 >> (8 * i);
        push(op | 0xe00 | 0xffff0000u);
        for (uint32_t i = 0; i < len; i += 4) {
            uint32_t v = 0;

            for (uint32_t k = 0; k < 4 && i + k < len; k++)
                v |= (uint32_t)pmu[reg + i + k] << (8 * k);
            push(v);
        }
    }
    if (!no_done && (*at(SPMI + 0x420) & 1))
        *at(SPMI + 0x620) |= 1;
}

/* a domain and what must be on for it, as the device tree has them */
static const struct {
    uint64_t child, parent;
} tree[] = {
    {PS + 0x510, PS + 0x400},     {PS + 0x508, PS + 0x400},   {PS + 0x400, PS + 0x2e0},
    {PS + 0x3f8, PS + 0x2e0},     {PS + 0x3f8, PS_AON + 0xf8}, {PS + 0x500, PS + 0x3f0},
    {PS + 0x4f8, PS + 0x3f0},     {PS + 0x3f0, PS + 0x2d8},   {PS + 0x3e8, PS + 0x2d8},
    {PS + 0x3e8, PS_AON + 0xe8},  {PS + 0x4f0, PS + 0x3e0},   {PS + 0x4e8, PS + 0x3e0},
    {PS + 0x3e0, PS + 0x2d0},     {PS + 0x3d8, PS + 0x2d0},   {PS + 0x3d8, PS_AON + 0xd8},
    {PS + 0x4e0, PS + 0x3d0},     {PS + 0x4d8, PS + 0x3d0},   {PS + 0x320, PS + 0x2a8},
    {PS + 0x8020, PS + 0x8018},   {PS + 0x8018, PS + 0x8000}, {PS + 0x8010, PS + 0x8000},
    {PS + 0x8008, PS + 0x8000},   {PS + 0x8000, PS + 0x298},  {PS_AON + 0xe0, PS + 0x2d0},
    {PS_AON + 0xe0, PS_AON + 0xd8}, {PS_AON + 0xe8, PS + 0x2d8}, {PS_AON + 0xf0, PS + 0x2d8},
    {PS_AON + 0xf0, PS_AON + 0xe8}, {PS_AON + 0x100, PS + 0x2e0}, {PS_AON + 0x100, PS_AON + 0xf8},
};
#define TREE (sizeof(tree) / sizeof(tree[0]))

static int orphan(uint64_t pa)
{
    if (!family)
        return 0;
    for (size_t i = 0; i < TREE; i++)
        if (tree[i].child == pa && !(*at(tree[i].parent) & 0xf0))
            return 1;
    return 0;
}

/* those that were asked for, once their parents are there */
static void grow(void)
{
    for (int n = 0; family && n < 4; n++)
        for (size_t i = 0; i < TREE; i++) {
            uint32_t *p = at(tree[i].child);

            if ((*p & 0xf) && !(*p & 0xf0) && !orphan(tree[i].child))
                *p |= (*p & 0xf) << 4;
        }
}

static uint32_t r32(void *ctx, uint64_t pa)
{
    uint32_t *p = at(pa), v;

    (void)ctx;
    if (pa == SPMI + 0x200)
        return TX_EMPTY | (fifo_n ? 0 : RX_EMPTY) | (*p & 0xff);
    if (pa == SPMI + 0x220) {
        assert(fifo_n); /* reading an empty queue */
        v = fifo[0];
        memmove(fifo, fifo + 1, --fifo_n * 4);
        return v;
    }
    return *p;
}

static void w32(void *ctx, uint64_t pa, uint32_t val)
{
    static uint32_t data[2];
    uint32_t *p = at(pa);

    (void)ctx;
    writes++;
    if (pa == SPMI + 0x210) {
        if (!want_words) {
            cmd = val;
            data_words = 0;
            want_words = (val & 0xf8) == 0x30 ? ((val & 7) + 4) / 4 : 0;
        } else {
            data[data_words++] = val;
            want_words--;
        }
        if (!want_words)
            pmu_answer(data);
        return;
    }
    if (in(pa, SPMI + 0x600, 0x24)) {
        *p &= ~val;
        return;
    }
    if (in(pa, PS, 0x17000) || in(pa, PS_AON, 0x10000)) {
        uint32_t actual = *p & 0xf0;

        assert(!committed);
        if (!ps_dead && pa != PS + (uint32_t)stuck_ps && now_us >= slow_ps_at)
            actual = (val & 0xf) << 4;
        if (orphan(pa))
            actual = 0;
        *p = (val & ~0xf0u) | actual;
        grow();
        return;
    }
    if (pa == TIMER) {
        assert(val == 1 && !committed);
        /* not without a watchdog of a few seconds, marked to live through the sleep */
        assert(*at(WDT + 0x2c) == 1 && *at(WDT + 0x20) == 0);
        assert(*at(WDT + 0x28) == 5 * 24000000u && (*at(MISC + 0x2c) & 0x20));
        committed = 1;
        committed_at = now_us;
    }
    *p = val;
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
    if (late_at && now_us >= late_at) {
        late_at = 0;
        for (uint32_t i = 0; i < late_n; i++)
            push(late[i]);
        late_n = 0;
    }
    /* whatever else: the watchdog must not bite on the way */
    if (*at(WDT + 0x2c) == 1) {
        *at(WDT + 0x20) += us * 24;
        assert(*at(WDT + 0x20) < *at(WDT + 0x28));
    }
}

static const struct hv_s2r_t8142_io io = {r32, w32, r64, w64, delay_us, NULL};
static struct hv_s2r_t8142_commit c;

static void remember(void)
{
    for (size_t i = 0; i < hv_s2r_t8142_commit_window_count; i++)
        memcpy(before[i], mem[i], hv_s2r_t8142_commit_windows[i].size);
}

static uint32_t was(uint64_t pa)
{
    uint32_t *p = at(pa);

    for (size_t i = 0; i < hv_s2r_t8142_commit_window_count; i++)
        if (p >= mem[i] && p < mem[i] + hv_s2r_t8142_commit_windows[i].size / 4)
            return before[i][p - mem[i]];
    abort();
}

static uint8_t pmu_before[0x10000];

/* the reference's kept domains: the PMU, SMC and firmware use them during the sleep */
static const uint32_t kept[] = {0x170, 0x178, 0x348, 0x358, 0x368, 0x430, 0x438, 0x448, 0x458,
                                0x110, 0x118, 0x120, 0xc00, 0x300, 0x2c8};

static void fill(void)
{
    memset(&c, 0xa5, sizeof(c));
    committed = bus_dead = bus_dead_after = no_done = lost_reply = ps_dead = 0;
    fifo_n = want_words = xfers = slow_reply = late_n = late_at = 0;
    family = slow_ps_at = 0;
    reply_us = 1500;
    stuck_ps = 0x16ffc;
    for (size_t i = 0; i < hv_s2r_t8142_commit_window_count; i++) {
        const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_commit_windows[i];

        free(mem[i]);
        free(before[i]);
        mem[i] = calloc(1, w->size);
        before[i] = calloc(1, w->size);
        for (uint32_t k = 0; i < 2 && k < w->size / 4; k++) {
            static const uint32_t kinds[] = {AUTO | 0x0f0000ff, 0xff, 0, AUTO | 0xf};

            mem[i][k] = kinds[(k ^ (k >> 2)) % 4];
        }
    }
    for (size_t i = 0; i < sizeof(kept) / sizeof(kept[0]); i++)
        *at(PS + kept[i]) = 0xff;
    *at(PS + 0x598) = AUTO | 0xff;
    /* on, under parents that are on */
    *at(PS + 0x330) = *at(PS + 0x518) = *at(PS + 0x568) = 0xff;
    *at(PS + 0x2b0) = *at(PS + 0x408) = *at(PS + 0x520) = AUTO | 0xff;
    *at(PS + 0x17fe0) = 0x00ffffff; /* locks */
    *at(PS + 0x17fe8) = 0x00000400;
    *at(PS + 0x17ff0) = 0;
    *at(PS + 0x17ff8) = 0xffffffff;
    *at(WDT + 0xc) = 4;
    *at(WDT + 0x28) = 60 * 24000000u; /* somebody's, and running */
    *at(WDT + 0x2c) = 1;
    *at(MISC + 0x2c) = 0x11;
    *at(MISC + 0x8) = 99;
    *at(WAKE + 0xc) = 0x8001;
    *at(WAKE) = 0x31; /* SLP_DDR, as an earlier owner left it */
    *at(SPMI + 0x400) = 0x8;
    *at(SPMI + 0x420) = 0x3000000;
    *at(SPMI + 0x600) = 0x5; /* the last alarm's event, and somebody else's */
    *at(A0) = 0x3000001;
    for (int i = 0; i < 0x10000; i++)
        pmu[i] = i * 7;
    memcpy(pmu + 0x2000, "\x02\x00\x00\x00\x00\x00\x00\x00\x11\x22\x33\x44\x00\x00\x03\x00", 16);
    clock16 = 0x12fff8000ULL;    /* so that the seconds carry past 16 bits */
    memcpy(pmu_before, pmu, sizeof(pmu));
    now_us = writes = 0;
    remember();
}

static void check_kept(void)
{
    for (size_t i = 0; i < sizeof(kept) / sizeof(kept[0]); i++) {
        uint32_t v = *at(PS + kept[i]), o = was(PS + kept[i]);
        /* sleep_boot_auto() may set AUTO_ENABLE on kept words, never lowering their target/actual */
        assert((v & ~AUTO & ~0x300u) == (o & ~AUTO & ~0x300u));
    }
}

static void down_to_commit(uint32_t seconds)
{
    assert(hv_s2r_t8142_prepare(&c, &io, seconds) == HV_S2R_T8142_OK);
    assert(now_us < 20000);
    assert(*at(WDT + 0x2c) == 1 && *at(WDT + 0x28) == 120 * 24000000u);
    assert(pmu[0xf801] != 0x50);
    hv_s2r_t8142_arm(&c, &io);
    hv_s2r_t8142_match(&c, &io);
    assert(pmu[0xf801] == 0x50);
    assert(*at(WAKE) == 0x30);
    assert(!(*at(SPMI + 0x600) & 4) && (*at(SPMI + 0x600) & 1));
    assert(*at(SPMI + 0x420) == 0x2000001 && *at(A0) == 0x2000001);
    assert(*at(PS + 0x17fe0) == 0x00ffefff && *at(PS + 0x17fe8) == 0 &&
           *at(PS + 0x17ff8) == 0xfffdffff);
    /* 72, 74, 76, 78, 89, 108, 152, 168 and 190 let through, everything else not */
    for (int n = 0; n < 9 * 32; n++) {
        int open = n == 72 || n == 74 || n == 76 || n == 78 || n == 89 || n == 108 || n == 152 ||
                   n == 168 || n == 190 || n >= 268;

        assert(((*at(WAKE + 8 + 4 * (n / 32)) >> (n % 32)) & 1) != (uint32_t)open);
    }
    hv_s2r_t8142_extra_down(&c, &io);
    hv_s2r_t8142_pmp_down(&c, &io);
    assert(!(*at(PS + 0x598) & 0xf0) && !(*at(PS + 0x330) & 0xf0) && !(*at(PS + 0x2d0) & 0xf0));
    check_kept();
    hv_s2r_t8142_last_watchdog(&c, &io);
    assert(*at(WDT + 0xc) == 0 && *at(MISC + 0x8) == 0);
    assert(!rtc_armed()); /* only behind the commit */
}

/* the domains as the machine had them */
static void check_domains(void)
{
    for (size_t w = 0; w < 2; w++)
        for (uint32_t k = 0; k < (w ? 0x10000 : 0x17000) / 4; k++) {
            uint32_t v = mem[w][k], o = before[w][k];

            if (o & 0xf0) {
                assert((v & 0xff) == (o & 0xff));
                assert(((v ^ o) & AUTO) == 0 || (c.armed && (v & AUTO)));
            } else {
                assert(v == o);
            }
        }
}

/* and the rest of the registers */
static void check_back(void)
{
    check_domains();
    for (int i = 0; i < 9; i++)
        assert(*at(WAKE + 8 + 4 * i) == was(WAKE + 8 + 4 * i));
    assert(*at(WDT + 0xc) == 4 && *at(WDT + 0x2c) == 1 && *at(WDT + 0x28) == 60 * 24000000u);
    assert(*at(MISC + 0x2c) == 0x11);
    assert(*at(SPMI + 0x400) == 0x8 && *at(SPMI + 0x420) == 0x3000000 && *at(A0) == 0x3000001);
    assert(!(*at(SPMI + 0x600) & 4) && !(*at(SPMI + 0x620) & 1) && !fifo_n);
}

static void check_rtc_back(void)
{
    assert(!rtc_armed() && !(pmu[0x2000] & 2));
    assert(pmu[0x200e] == pmu_before[0x200e] && !memcmp(pmu + 0x2008, pmu_before + 0x2008, 4));
    pmu[0x2000] |= pmu_before[0x2000] & 2;
    memset(pmu + 0x2002, 0, 6);
    pmu[0xf801] = pmu_before[0xf801];
    assert(!memcmp(pmu, pmu_before, sizeof(pmu))); /* and nothing else in the PMU */
}

static void sleep_and_back(int by_alarm)
{
    uint32_t sec;

    fill();
    sec = (uint32_t)(clock16 >> 16);
    down_to_commit(40);
    *at(SPMI + 0x600) |= 4; /* the PMU has something to say on the way down */
    hv_s2r_t8142_go(&io);
    assert(hv_s2r_t8142_alarm(&c, &io) == 0);
    assert(now_us - committed_at < 1000);
    assert(rtc_armed() && rtc_compare() == sec + 40 && !(pmu[0x2000] & 2));
    assert((*at(SPMI + 0x400) & 0xc) == 0xc && !(*at(SPMI + 0x600) & 4));
    assert(*at(SPMI + 0x420) == 0x2000000);

    committed = 0;
    if (by_alarm) {
        clock16 += 40 << 16;
        pmu[0x2000] |= 2;
        *at(SPMI + 0x600) |= 4;
        *at(WAKE + 0x2c + 16) = 1u << 24 | 1u << 3; /* 152, and one that was not let through */
    } else {
        *at(WAKE + 0x2c + 20) = 1u << 30; /* 190 */
    }
    hv_s2r_t8142_watchdog(&io, 30);
    assert(*at(WDT + 0x28) == 30 * 24000000u && *at(WDT + 0x2c) == 1);
    hv_s2r_t8142_woke(&c, &io);
    assert(*at(MISC + 0x2c) == 0x11 && *at(WDT + 0x28) == 120 * 24000000u);
    assert(c.woke[4] == (by_alarm ? 1u << 24 : 0) && c.woke[5] == (by_alarm ? 0 : 1u << 30));

    /* every domain back with the watchdog still on, and only once */
    hv_s2r_t8142_restore_late(&c, &io);
    check_domains();
    assert(*at(WDT + 0x2c) == 1 && *at(WDT + 0x28) == 120 * 24000000u && rtc_armed());
    writes = 0;
    hv_s2r_t8142_restore_late(&c, &io);
    assert(writes == 0);

    hv_s2r_t8142_finish(&c, &io);
    assert(c.alarm_ret == 0 && c.rtc_ret == 0 && c.still_on == 0 && c.late == 0 && c.slow == 0);
    /* 11: the sleep's length by the PMU's clock */
    assert(c.clock_ret == 0 && c.clock[0] == 0x12fff8000ULL);
    assert(c.clock[1] - c.clock[0] == (by_alarm ? 40ULL << 16 : 0));
    check_back();
    check_rtc_back();

    /* once is enough */
    writes = 0;
    hv_s2r_t8142_finish(&c, &io);
    assert(writes == 0);
}

/* 12: called for on the way down, with the alarm @seconds away */
static void called_for(uint32_t seconds)
{
    uint32_t sec, soon = seconds < HV_S2R_T8142_ALARM_MIN ? seconds : HV_S2R_T8142_ALARM_MIN;

    fill();
    sec = (uint32_t)(clock16 >> 16);
    down_to_commit(seconds);
    writes = 0;
    hv_s2r_t8142_alarm_soon(&c);
    assert(writes == 0 && c.seconds == soon);
    hv_s2r_t8142_alarm_soon(&c); /* once is as good as twice */
    hv_s2r_t8142_go(&io);
    assert(hv_s2r_t8142_alarm(&c, &io) == 0);
    assert(rtc_armed() && rtc_compare() == sec + soon);
    committed = 0;
    hv_s2r_t8142_watchdog(&io, 30);
    hv_s2r_t8142_woke(&c, &io);
    hv_s2r_t8142_finish(&c, &io);
    check_rtc_back();
}

/* called off at each point before the commit */
static void called_off(int steps)
{
    fill();
    assert(hv_s2r_t8142_prepare(&c, &io, 10) == HV_S2R_T8142_OK);
    if (steps == 0) {
        /* refused before arm(): PMU stage and the AUTO bits untouched */
        assert(pmu[0xf801] == pmu_before[0xf801]);
    }
    if (steps > 0) {
        hv_s2r_t8142_arm(&c, &io);
        hv_s2r_t8142_match(&c, &io);
        hv_s2r_t8142_extra_down(&c, &io);
    }
    if (steps > 1)
        hv_s2r_t8142_pmp_down(&c, &io);
    if (steps > 2)
        hv_s2r_t8142_last_watchdog(&c, &io);
    hv_s2r_t8142_finish(&c, &io);
    check_back();
    pmu[0xf801] = pmu_before[0xf801];
    memcpy(pmu + 0x2002, pmu_before + 0x2002, 6);
    assert(!memcmp(pmu, pmu_before, sizeof(pmu)));
}

static void untouched(void)
{
    *at(WDT + 0x20) = 0; /* it counts by itself */
    for (size_t i = 0; i < hv_s2r_t8142_commit_window_count; i++)
        assert(!memcmp(before[i], mem[i], hv_s2r_t8142_commit_windows[i].size));
    writes = 0;
    hv_s2r_t8142_finish(&c, &io);
    assert(writes == 0);
}

static void refusals(void)
{
    fill();
    assert(hv_s2r_t8142_prepare(&c, &io, 0) == HV_S2R_T8142_TOO_SHORT);
    assert(writes == 0);
    untouched();

    fill();
    push(0xe30 | 0x8000); /* somebody's reply, which is theirs to read */
    assert(hv_s2r_t8142_prepare(&c, &io, 60) == HV_S2R_T8142_BUS_BUSY);
    assert(writes == 0 && fifo_n == 1);
    untouched();
    hv_s2r_t8142_bus_drain(&io); /* still there much later: nobody's */
    assert(writes == 0 && fifo_n == 0);
    hv_s2r_t8142_bus_drain(&io);
    assert(hv_s2r_t8142_prepare(&c, &io, 60) == HV_S2R_T8142_OK);
    hv_s2r_t8142_finish(&c, &io);

    for (int good = 0; good < 4; good++) { /* the bus dies at each rtc_read exchange in turn */
        fill();
        bus_dead = !good;
        bus_dead_after = good;
        assert(hv_s2r_t8142_prepare(&c, &io, 60) == HV_S2R_T8142_NO_PMU);
        assert(now_us < 10000 && !fifo_n);
        untouched();
    }
}

/* a PMU slower than the polls is refused, and its reply not left for the bus's next user */
static void slow_pmu(void)
{
    for (int n = 1; n <= 5; n++) {
        fill();
        no_done = 1;
        slow_reply = n;
        reply_us = 3000;
        if (hv_s2r_t8142_prepare(&c, &io, 60) == HV_S2R_T8142_NO_PMU)
            untouched();
        assert(!fifo_n && !late_n);
    }
}

/* the done event never shows, only the replies do */
static void quiet_events(void)
{
    fill();
    no_done = 1;
    down_to_commit(40);
    hv_s2r_t8142_go(&io);
    assert(hv_s2r_t8142_alarm(&c, &io) == 0 && rtc_armed());
    assert(now_us - committed_at < 15000);
}

static void alarm_trouble(void)
{
    /* one lost reply, at each exchange: the second go sets it */
    for (int n = 1; n <= 5; n++) {
        fill();
        down_to_commit(40);
        hv_s2r_t8142_go(&io);
        lost_reply = n;
        assert(hv_s2r_t8142_alarm(&c, &io) == 0 && rtc_armed());
        assert(now_us - committed_at < 15000);
    }
    /* one that comes late: not taken for the answer to what is asked next */
    for (int n = 1; n <= 5; n++) {
        fill();
        down_to_commit(40);
        hv_s2r_t8142_go(&io);
        slow_reply = n;
        assert(hv_s2r_t8142_alarm(&c, &io) == 0 && rtc_armed());
        assert(now_us - committed_at < 15000 && !fifo_n && !late_n);
    }
    /* a dead bus: told, and quickly */
    fill();
    down_to_commit(40);
    hv_s2r_t8142_go(&io);
    bus_dead = 1;
    assert(hv_s2r_t8142_alarm(&c, &io) != 0);
    assert(now_us - committed_at < 15000);
    committed = 0;
    hv_s2r_t8142_woke(&c, &io);
    hv_s2r_t8142_finish(&c, &io);
    check_back();

    /* and one that dies between the alarm and the way back */
    fill();
    down_to_commit(40);
    hv_s2r_t8142_go(&io);
    assert(hv_s2r_t8142_alarm(&c, &io) == 0);
    committed = 0;
    bus_dead = 1;
    hv_s2r_t8142_woke(&c, &io);
    hv_s2r_t8142_finish(&c, &io);
    assert(c.rtc_ret != 0 && c.clock_ret != 0); /* 11: the length is not known */
    check_back();

    /* a reply lost when the clock is read again: the second try has it */
    fill();
    down_to_commit(40);
    hv_s2r_t8142_go(&io);
    assert(hv_s2r_t8142_alarm(&c, &io) == 0);
    committed = 0;
    clock16 += 7 << 16;
    hv_s2r_t8142_woke(&c, &io);
    lost_reply = 1;
    hv_s2r_t8142_finish(&c, &io);
    assert(c.clock_ret == 0 && c.clock[1] - c.clock[0] == 7ULL << 16 && c.rtc_ret == 0);
    check_back();
}

static void domains_in_trouble(void)
{
    fill();
    stuck_ps = 0x2d0;
    assert(hv_s2r_t8142_prepare(&c, &io, 40) == HV_S2R_T8142_OK);
    hv_s2r_t8142_arm(&c, &io);
    hv_s2r_t8142_match(&c, &io);
    assert(c.still_on == 1);
    hv_s2r_t8142_finish(&c, &io);
    check_back();

    /* none comes back: every wait ends inside the watchdog's time (see delay_us) */
    fill();
    assert(hv_s2r_t8142_prepare(&c, &io, 40) == HV_S2R_T8142_OK);
    hv_s2r_t8142_arm(&c, &io);
    hv_s2r_t8142_match(&c, &io);
    hv_s2r_t8142_extra_down(&c, &io);
    ps_dead = 1;
    hv_s2r_t8142_finish(&c, &io);
    assert(c.late > 20);
    assert(*at(WDT + 0x2c) == 1 && *at(WDT + 0x28) == 60 * 24000000u);

    /* a parent somebody else left off: its children are skipped without failing the sleep */
    fill();
    assert(hv_s2r_t8142_prepare(&c, &io, 40) == HV_S2R_T8142_OK);
    hv_s2r_t8142_arm(&c, &io);
    hv_s2r_t8142_match(&c, &io);
    hv_s2r_t8142_extra_down(&c, &io);
    *at(PS + 0x2b0) = 0;
    now_us = 0;
    hv_s2r_t8142_finish(&c, &io);
    assert(c.late == 0 && now_us < 1000 && !(*at(PS + 0x330) & 0xff));
}

/* 7: every port, coder and pipe in use, whose words wait for their parents in both blocks */
static void parents_first(uint32_t on)
{
    fill();
    for (size_t i = 0; i < TREE; i++)
        *at(tree[i].child) = *at(tree[i].parent) = on;
    remember();
    family = 1;
    down_to_commit(40);
    for (size_t i = 0; i < TREE; i++)
        assert(!(*at(tree[i].child) & 0xf0));
    hv_s2r_t8142_go(&io);
    assert(hv_s2r_t8142_alarm(&c, &io) == 0);
    committed = 0;
    hv_s2r_t8142_woke(&c, &io);
    now_us = 0;
    hv_s2r_t8142_finish(&c, &io);
    assert(c.late == 0 && c.slow == 0 && !c.late_pa && !c.slow_pa);
    assert(now_us < 1000); /* and none of them was waited for */
    check_back();
}

static void asked_again(void)
{
    /* the first ones come only after their wait: asked again, and no failure */
    fill();
    assert(hv_s2r_t8142_prepare(&c, &io, 40) == HV_S2R_T8142_OK);
    hv_s2r_t8142_arm(&c, &io);
    hv_s2r_t8142_match(&c, &io);
    slow_ps_at = now_us + 12000;
    hv_s2r_t8142_finish(&c, &io);
    assert(c.slow == 3 && c.slow_pa && c.late == 0 && !c.late_pa);
    check_back();

    /* one that never comes is late, named, and the others are not */
    fill();
    *at(PS + 0x2d0) = 0xff;
    remember();
    assert(hv_s2r_t8142_prepare(&c, &io, 40) == HV_S2R_T8142_OK);
    hv_s2r_t8142_arm(&c, &io);
    hv_s2r_t8142_match(&c, &io);
    stuck_ps = 0x2d0;
    hv_s2r_t8142_finish(&c, &io);
    assert(c.late == 1 && c.late_pa == PS + 0x2d0 && c.slow == 0);
}

/* the internal display: its CPU idles under AUTO, or was powered down by its driver */
static void display_words(uint32_t cpu)
{
    fill();
    *at(PS + 0x10000) = cpu;
    *at(PS + 0x290) = *at(PS + 0x318) = AUTO | 0xff;
    *at(PS + 0x10068) = 0xff;
    *at(PS + 0x17fdc) = 0xffffffff;
    *at(0x3807251ccULL) = 0;
    *at(0x3807251f0ULL) = 1;
    assert(hv_s2r_t8142_prepare(&c, &io, 40) == HV_S2R_T8142_OK);
    hv_s2r_t8142_arm(&c, &io);
    hv_s2r_t8142_match(&c, &io);
    c.still_on = 0;
    hv_s2r_t8142_extra_down(&c, &io);
    assert(!c.still_on && *at(PS + 0x17fdc) == ~(1u << 6));
    assert(*at(0x3807251ccULL) == 3 && !*at(0x3807251f0ULL));
    for (int i = 0; i < 4; i++) {
        static const uint32_t word[] = {0x10000, 0x290, 0x318, 0x10068};

        assert(!(*at(PS + word[i]) & (AUTO | 0xffu)));
    }
}

static void alarm_times(void)
{
    const uint64_t ms[] = {0, 999, 11999, 12000, 12999, 60000, 61999, 3601999, 3602000, 3700000,
                           1ULL << 40, UINT64_MAX - 1};

    for (size_t i = 0; i < sizeof(ms) / sizeof(ms[0]); i++) {
        uint32_t s = hv_s2r_t8142_alarm_seconds(ms[i]);

        assert(s == 0 ? ms[i] < 12000 : s >= 10 && s <= 3600);
        if (s)
            assert((uint64_t)s * 1000 + 2000 <= ms[i]); /* time for the way back */
        if (ms[i] >= 12000 && ms[i] < 3602000)
            assert(ms[i] - s * 1000ULL < 3000); /* and not needlessly early */
    }
    assert(hv_s2r_t8142_alarm_seconds(HV_S2R_T8142_NO_DEADLINE) == 3600);
    fill();
    hv_s2r_t8142_watchdog(&io, 1000000); /* more than the register holds is cut, not wrapped */
    assert(*at(WDT + 0x28) == 170 * 24000000u);
}

int main(void)
{
    fill();
    sleep_and_back(1);
    sleep_and_back(0);
    called_for(3600);
    called_for(10);
    called_for(4);
    for (int i = 0; i < 4; i++)
        called_off(i);
    display_words(AUTO | 0x30f);
    display_words(0x300);
    refusals();
    slow_pmu();
    quiet_events();
    alarm_trouble();
    domains_in_trouble();
    parents_first(0xff);
    parents_first(AUTO | 0xff);
    asked_again();
    alarm_times();
    for (size_t i = 0; i < hv_s2r_t8142_commit_window_count; i++)
        printf("%s %d %llx\n", hv_s2r_t8142_commit_windows[i].node,
               hv_s2r_t8142_commit_windows[i].idx,
               (unsigned long long)hv_s2r_t8142_commit_windows[i].reg_base);
    return 0;
}
"""


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_t8142_commit")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_t8142_commit.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_commit_and_the_way_back(output):
    # every window names where the ADT has it, so the caller can refuse another machine
    assert output
    assert all(line.startswith(("/arm-io/pmgr ", "/arm-io/wdt ", "/arm-io/nub-spmi"))
               for line in output.splitlines())
