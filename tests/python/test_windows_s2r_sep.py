# SPDX-License-Identifier: MIT
"""The SEP and its DART across a sleep of the SoC (src/hv/windows/hv_s2r_sep.h), simulated.

Behind the module is a model SEP: its DART, its power word, a mailbox with a queue in time, and a
script of what it says after the sleep request and after the wake message.  The model stops the
test where the hardware would hang: the DART or the mailbox touched while the domain is disabled.
The cases follow the list of failures in the header.  Nothing here touches hardware.
"""

from pathlib import Path
import re
import subprocess

import pytest

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "hv_s2r_sep.h"

#define DIS     (1u << 10)
#define ACTUAL  (0xfu << 4)
#define RUNNING 0x1000230fu
#define ANSWER  0x00010800ull
#define FIRST   0x000d0000ull
#define SECOND  0x00100000ull
#define OTHER   0x0000000012345612ull
#define NEVER   0xffffffffu
#define TLB_BSY (1u << 31)

static const uint32_t tuned[] = {0x20c, 0x220, 0x224, 0x300, 0x308, 0x310};

static uint32_t regs[0x2000 / 4], ps;
static uint32_t now;
static struct { uint32_t at; struct hv_s2r_sep_msg m; } in[128];
static int in_n, in_at;
static bool full, exc, side_on;
static uint32_t fault_dart; /* this offset faults */
static bool fault_ps, fault_mbox_after_send, fault_kick;
static bool stuck_enable, stuck_ttbr;
static uint32_t flush_us, flush_end;
/* the script */
static uint32_t answer_at, gate_at, actual_at, first_at, second_at;
static uint64_t answer;
static uint32_t gate_time, actual_time;
static int slept_n, kicked_n, writes, flushes, others_before, others_wake;
static uint32_t flushed;
static char order[64];

static void note(char c)
{
    size_t n = strlen(order);
    if (n + 1 < sizeof(order) && (!n || order[n - 1] != c))
        order[n] = c;
}

static void tick(void)
{
    if (now >= gate_time)
        ps |= DIS;
    if (now >= actual_time)
        ps &= ~ACTUAL;
}

static void post(uint32_t at, uint64_t lo, uint64_t hi)
{
    assert(in_n < 128);
    in[in_n].at = at;
    in[in_n].m = (struct hv_s2r_sep_msg){lo, hi};
    in_n++;
}

static uint32_t m_dart_r32(void *ctx, uint32_t off)
{
    (void)ctx;
    tick();
    assert(!(ps & DIS)); /* 7: it would hang */
    assert(off < sizeof(regs) && !(off & 3));
    if (off == fault_dart) {
        exc = true;
        return 0xacce5515;
    }
    if (off == 0x80)
        return regs[off / 4] | (now < flush_end ? TLB_BSY : 0);
    return regs[off / 4];
}

static void m_dart_w32(void *ctx, uint32_t off, uint32_t val)
{
    (void)ctx;
    tick();
    assert(!(ps & DIS));
    note('d');
    if (off == 0x80) {
        assert((val & ~0xffu) == 0x100 && (val & 0xff) < 3);
        flushes++;
        flushed |= 1u << (val & 0xff);
        flush_end = flush_us == NEVER ? NEVER : now + flush_us;
        return;
    }
    writes++;
    if (off == 0xc00) {
        if (!stuck_enable)
            regs[off / 4] |= val;
    } else if (!(stuck_ttbr && off == 0x1400)) {
        regs[off / 4] = val;
    }
}

static uint32_t m_ps_r32(void *ctx)
{
    (void)ctx;
    tick();
    if (fault_ps)
        exc = true;
    return ps;
}

static void m_ps_w32(void *ctx, uint32_t val)
{
    (void)ctx;
    note('p');
    assert(val == (ps & ~DIS)); /* nothing else of the word */
    ps = val;
    gate_time = NEVER;
}

static void mbox(void)
{
    tick();
    assert(!(ps & DIS));
    assert(side_on);
}

static bool m_can_send(void *ctx)
{
    (void)ctx;
    mbox();
    return !full;
}

static bool m_can_recv(void *ctx)
{
    (void)ctx;
    mbox();
    if (fault_mbox_after_send && slept_n)
        exc = true;
    return in_at < in_n && in[in_at].at <= now;
}

static void m_recv(void *ctx, struct hv_s2r_sep_msg *m)
{
    assert(m_can_recv(ctx));
    *m = in[in_at++].m;
}

static void m_send(void *ctx, const struct hv_s2r_sep_msg *m)
{
    (void)ctx;
    mbox();
    assert(!full && m->hi == 0);
    if (m->lo == 0x00000000020c0800ull) {
        note('s');
        slept_n++;
        for (int i = 0; i < others_before; i++)
            post(now + 20 * (i / 2), OTHER + ((uint64_t)i << 32), i);
        if (answer_at != NEVER)
            post(now + answer_at, answer, 0);
        gate_time = gate_at == NEVER ? NEVER : now + gate_at;
        actual_time = actual_at == NEVER ? NEVER : now + actual_at;
    } else {
        assert(m->lo == 0xffffffffa4829303ull);
        note('k');
        kicked_n++;
        if (fault_kick)
            exc = true;
        for (int i = 0; i < others_wake; i++)
            post(now, OTHER + ((uint64_t)i << 32), 100 + i);
        if (first_at != NEVER)
            post(now + first_at, FIRST | 0x3400ull, 0);
        if (second_at != NEVER)
            post(now + second_at, SECOND | 0xabcd000000000000ull, 0);
    }
}

static void m_recv_enable(void *ctx, bool on)
{
    (void)ctx;
    tick();
    assert(!(ps & DIS) || !on);
    note(on ? 'e' : 'x');
    side_on = on;
}

static bool m_faulted(void *ctx)
{
    (void)ctx;
    return exc;
}

static void m_delay(void *ctx, uint32_t us)
{
    (void)ctx;
    now += us;
}

static const struct hv_s2r_sep_io io = {
    .dart_r32 = m_dart_r32, .dart_w32 = m_dart_w32, .ps_r32 = m_ps_r32, .ps_w32 = m_ps_w32,
    .can_send = m_can_send, .can_recv = m_can_recv, .send = m_send,     .recv = m_recv,
    .recv_enable = m_recv_enable, .faulted = m_faulted, .delay_us = m_delay,
};

static void live(void)
{
    memset(regs, 0, sizeof(regs));
    memset(in, 0, sizeof(in));
    memset(order, 0, sizeof(order));
    regs[0xc00 / 4] = 0xf; /* a fourth stream's bit is nobody's business */
    for (unsigned sid = 0; sid < 3; sid++) {
        regs[0x1000 / 4 + sid] = 1;
        regs[0x1400 / 4 + sid] = 0x00801001 + 0x100 * sid;
    }
    for (unsigned i = 0; i < 6; i++)
        regs[tuned[i] / 4] = 0x1000 + i;
    ps = RUNNING;
    now = in_n = in_at = 0;
    full = exc = fault_ps = fault_mbox_after_send = fault_kick = false;
    stuck_enable = stuck_ttbr = false;
    side_on = true;
    fault_dart = NEVER;
    flush_us = 3;
    flush_end = 0;
    answer_at = 22000;
    gate_at = 22500;
    actual_at = NEVER;
    first_at = second_at = 4700;
    answer = ANSWER;
    gate_time = actual_time = NEVER;
    slept_n = kicked_n = writes = flushes = others_before = others_wake = 0;
    flushed = 0;
}

static struct hv_s2r_sep s;

static void saved(void)
{
    memset(&s, 0, sizeof(s));
    live();
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_STOPPED && s.saved);
    assert(!writes && !slept_n && !order[0]); /* the save only reads */
}

static void asleep(void)
{
    saved();
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_STOPPED && s.asleep && !s.lost);
    memset(order, 0, sizeof(order));
    now += 1000000;
}

static void refusals(void)
{
    /* 1: nothing is read; the model has no SEP at all then */
    memset(&s, 0xff, sizeof(s));
    live();
    ps = DIS;
    assert(hv_s2r_sep_save(&s, &io, false) == HV_S2R_SEP_NO_SEP && !s.saved && !s.asleep);
    /* 4: lost stays lost, and is not read */
    memset(&s, 0, sizeof(s));
    s.lost = true;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_LOST && !s.saved);
    s.lost = false;

    /* 3: disabled already: nothing behind the word is read */
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_NOT_LIVE && !s.saved);

    /* 2: each alone */
    live();
    post(0, OTHER, 0);
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_BUSY && !s.saved);
    live();
    full = true;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_BUSY && !s.saved);
    live();
    s.carried = 1;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_BUSY && !s.saved);
    s.carried = 0;

    /* 3: each alone */
    live(); regs[0x200 / 4] = 1;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_NOT_LIVE && !s.saved);
    live(); regs[0xc00 / 4] = 0xe;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_NOT_LIVE && !s.saved);
    live(); regs[0x1000 / 4] = 3;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_NOT_LIVE && !s.saved);
    live(); regs[0x1400 / 4] &= ~1u;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_NOT_LIVE && !s.saved);
    live(); fault_ps = true;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_FAULT && !s.saved);
    live(); fault_dart = 0x1408;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_FAULT && !s.saved);

    /* not told without a save before it, nor twice for one */
    live();
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_NOT_LIVE && !slept_n && !s.lost);
    /* 2: it came in between; nothing was told, and it is still the mailbox's */
    saved();
    post(0, OTHER, 0);
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_BUSY && !slept_n && !s.lost && !s.carried);
    assert(in_at == 0 && !s.asleep && side_on);
    in_n = 0;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_NOT_LIVE && !slept_n);
    saved();
    full = true;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_BUSY && !slept_n && !s.lost);
    saved();
    exc = true;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_FAULT && !slept_n && !s.lost);
}

static void stops(void)
{
    asleep();
    assert(slept_n == 1 && !side_on && !s.no_disable && !s.carried);
    assert(s.answer == ANSWER && s.answer_us >= 22000 && s.answer_us <= 22100);
    assert(s.ps & DIS);

    /* 5: the running word reads 0 already, as on the machine: the grace still waits for the sign */
    saved();
    gate_at = 22000 + HV_S2R_SEP_GRACE_US - 1000;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_STOPPED && !s.no_disable && (s.ps & DIS));
    /* never disabled, the actual state 0: taken after the grace, and noted */
    saved();
    gate_at = NEVER;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_STOPPED && s.no_disable && s.asleep);
    assert(now >= 22000 + HV_S2R_SEP_GRACE_US && now <= 23000 + HV_S2R_SEP_GRACE_US);
    /* the actual state goes to 0 later than the grace */
    saved();
    gate_at = NEVER; actual_at = 1000000; ps |= ACTUAL;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_STOPPED && s.no_disable && now >= 1000000);

    /* 6: others before the answer are kept, in order and whole */
    saved();
    others_before = 5;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_STOPPED && s.carried == 5 && !s.dropped);
    struct hv_s2r_sep_msg m;
    for (int i = 0; i < 5; i++)
        assert(hv_s2r_sep_pop(&s, &m) && m.lo == OTHER + ((uint64_t)i << 32) &&
               m.hi == (uint64_t)i);
    assert(!hv_s2r_sep_pop(&s, &m));
    /* a second sleep's go round the end of the ring */
    live();
    others_before = HV_S2R_SEP_CARRY;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_STOPPED);
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_STOPPED && s.carried == HV_S2R_SEP_CARRY);
    for (int i = 0; i < HV_S2R_SEP_CARRY; i++)
        assert(hv_s2r_sep_pop(&s, &m) && m.hi == (uint64_t)i);
    assert(!hv_s2r_sep_pop(&s, &m) && !s.dropped);
    /* more than there is room for: the oldest are kept, the rest counted */
    saved();
    others_before = HV_S2R_SEP_CARRY + 3;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_STOPPED && s.carried == HV_S2R_SEP_CARRY);
    assert(s.dropped == 3 && hv_s2r_sep_pop(&s, &m) && m.hi == 0);
}

static void not_stopped(void)
{
    /* 4: no answer; bounded */
    saved();
    answer_at = gate_at = NEVER;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_LOST && s.lost && !s.asleep);
    assert(now >= HV_S2R_SEP_WAIT_US && now <= HV_S2R_SEP_WAIT_US + 100);
    /* 13: a mailbox that never runs dry is no endless loop either */
    saved();
    answer_at = gate_at = NEVER; others_before = 100;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_LOST && s.dropped == 100 - HV_S2R_SEP_CARRY);
    /* 4: refused */
    saved();
    answer = ANSWER | 0x01000000;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_LOST && s.lost && side_on);
    /* 4: down without an answer: the model stops a mailbox read past that */
    saved();
    answer_at = NEVER; gate_at = 5000;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_LOST && s.lost && now <= 5100);
    /* 5: answered, neither sign */
    saved();
    gate_at = NEVER; ps |= ACTUAL;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_LOST && s.lost && !s.asleep);
    assert(now >= HV_S2R_SEP_WAIT_US && now <= 22000 + HV_S2R_SEP_WAIT_US + 100);
    saved();
    fault_mbox_after_send = true;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_LOST && s.lost);
    /* an answer with another tag or endpoint is a message like any other */
    saved();
    answer = ANSWER | 1; gate_at = NEVER;
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_LOST && s.carried == 1);
}

static void wakes(void)
{
    /* 7, 8, 9: the state held: the domain, the flushes, the side, the kick */
    asleep();
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE && !s.lost && !s.asleep);
    assert(!strcmp(order, "pdek"));
    assert(kicked_n == 1 && !writes && flushes == 3 && flushed == 7 && !s.restored);
    assert(s.seen == 3 && s.wake_us >= 4700 && s.wake_us <= 4800 && !s.carried && side_on);
    /* 12 */
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE && kicked_n == 1 && flushes == 3);
    /* and again: the next sleep is like the first */
    live();
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_STOPPED);
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_STOPPED);
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE && s.seen == 3);
    /* 10: what the last wake heard does not stand in for this one's */
    live();
    second_at = NEVER;
    assert(hv_s2r_sep_save(&s, &io, true) == HV_S2R_SEP_STOPPED);
    assert(hv_s2r_sep_stop(&s, &io) == HV_S2R_SEP_STOPPED);
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_SILENT && s.seen == 1 && s.lost);

    /* 7: cleared already by the SoC's own steps: the word is left */
    asleep();
    ps &= ~DIS; gate_time = NEVER;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE && !strcmp(order, "dek"));

    /* 10, 11: in either order, the guest's kept */
    asleep();
    first_at = 9000; second_at = 3000; others_wake = 2;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE && s.carried == 2);
    struct hv_s2r_sep_msg m;
    assert(hv_s2r_sep_pop(&s, &m) && m.hi == 100 && hv_s2r_sep_pop(&s, &m) && m.hi == 101);
    /* the same one twice is not both */
    asleep();
    second_at = NEVER; post(0, FIRST, 0);
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_SILENT && s.seen == 1 && s.lost);
    assert(s.wake_us >= HV_S2R_SEP_WAKE_US && s.wake_us <= HV_S2R_SEP_WAKE_US + 100);
    asleep();
    first_at = NEVER;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_SILENT && s.seen == 2 && s.lost);
    /* a type 0x0d of another endpoint's is the guest's */
    asleep();
    first_at = NEVER; post(0, FIRST | 8, 0);
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_SILENT && s.carried == 1);
    asleep();
    full = true;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_NO_ROOM && s.lost && !kicked_n);
    asleep();
    fault_kick = true;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_FAULT && s.lost);
    asleep();
    fault_ps = true;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_FAULT && s.lost && !order[0]);
}

static void dart_lost(void)
{
    static uint32_t was[sizeof(regs) / 4];

    /* 8: everything gone: written back, and the kick after it */
    asleep();
    memcpy(was, regs, sizeof(was));
    memset(regs, 0, sizeof(regs));
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE && !strcmp(order, "pdek"));
    was[0xc00 / 4] = 7; /* the fourth stream is not saved */
    assert(!memcmp(was, regs, sizeof(was)) && s.restored == 6 + 6 + 1 && flushed == 7);

    /* the firmware's streams hold something else: left; aura's own is put right */
    asleep();
    regs[0x1404 / 4] = 0x00999001;
    regs[0x1008 / 4] = 0; /* half of it only */
    regs[0x1400 / 4] = 0x00999001;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE);
    assert(regs[0x1404 / 4] == 0x00999001 && regs[0x1008 / 4] == 0 && s.restored == 1);
    assert(regs[0x1400 / 4] == 0x00801001);

    /* one tuned register, one enable bit */
    asleep();
    regs[0x308 / 4] = 0; regs[0xc00 / 4] = 0xd;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE && s.restored == 2);
    assert(regs[0x308 / 4] == 0x1004 && regs[0xc00 / 4] == 0xf);

    /* not as saved after all: no kick */
    asleep();
    stuck_ttbr = true; regs[0x1400 / 4] = 0;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_DART && s.lost && !kicked_n && !side_on);
    asleep();
    stuck_enable = true; regs[0xc00 / 4] = 0;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_DART && s.lost && !kicked_n);
    asleep();
    fault_dart = 0x20c;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_FAULT && !writes && !kicked_n);

    /* 9: the bound is in, one past it is out */
    asleep();
    flush_us = HV_S2R_SEP_TLBI_US;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE);
    asleep();
    flush_us = HV_S2R_SEP_TLBI_US + 1;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_TLB && s.lost && !kicked_n);
    asleep();
    fault_dart = 0x80;
    assert(hv_s2r_sep_woke(&s, &io) == HV_S2R_SEP_WOKE_FAULT && s.lost && !kicked_n);
}

int main(void)
{
    refusals();
    stops();
    not_stopped();
    wakes();
    dart_lost();
    puts("ok");
    return 0;
}
"""


def _body(src, head):
    i = src.index(head)
    j = src.index("{", i)
    depth = 0
    for k in range(j, len(src)):
        depth += {"{": 1, "}": -1}.get(src[k], 0)
        if depth == 0:
            return src[j:k + 1]
    raise AssertionError(head)


def _code(name):
    text = re.sub(r"/\*.*?\*/", "", (WIN / name).read_text(encoding="utf-8"), flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_sep")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_sep.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_sep_across_a_sleep(output):
    assert output.strip().endswith("ok")


def test_glue_runs_guarded():
    """3: every call looks at the faults since it began, with the guard on and given back; the
    state the way back reads is cleaned after the stop changed it."""
    code = _code("hv_sep_j804.c")
    for head, call in (("bool hv_sep_soc_save(void)", "hv_s2r_sep_save("),
                       ("bool hv_sep_soc_stop(bool *lost)", "hv_s2r_sep_stop("),
                       ("bool hv_sep_soc_woke(void)", "hv_s2r_sep_woke(")):
        fn = _body(code, head)
        assert fn.index("exc_guard = GUARD_MARK | GUARD_SILENT") < fn.index(
            "sep_kept_exc = exc_count") < fn.index(call) < fn.index("exc_guard = saved")
    assert "return exc_count != sep_kept_exc;" in _body(code, "static bool sep_kept_faulted(")
    woke = _body(code, "bool hv_sep_soc_woke(void)")
    assert "return false;" in _body(woke, "if (r != HV_S2R_SEP_WOKE)")
    stop = _body(code, "bool hv_sep_soc_stop(bool *lost)")
    assert stop.index("hv_s2r_sep_stop(") < stop.index("dc_cvac_range(&sep_kept, sizeof(sep_kept))")
