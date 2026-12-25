# SPDX-License-Identifier: MIT
"""The MTP's AP power notices around a sleep of the SoC (src/hv/windows/hv_s2r_mtp.h), simulated.

Behind the module's mailbox is a model MTP: it answers an AP power notice after a delay (or late,
or never, or with another state), its mailbox may refuse a message, and it asserts, as T8142's
does, on an idle notice while it still holds one.  Time is the poller's: a tick every 10 ms.  The
cases follow the list of failures in the header.  Nothing here touches hardware.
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
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include "hv_s2r_mtp.h"

#define TICK_US 10000ULL
#define NEVER   ULLONG_MAX

/* the model MTP */
static uint64_t now;
static uint64_t delay_us;       /* the next notice's answer comes this long after it */
static uint32_t answer_with;    /* 0: the state asked for */
static uint64_t due = NEVER;    /* when the answer owed lands */
static uint32_t due_state;
static uint32_t count, state = HV_S2R_MTP_STATE_ON;
static bool holds_idle, asserted;
static int full;                /* sends the mailbox refuses */
static int idles_in, ons_in;

static void land(void)
{
    if (now >= due) {
        count++;
        state = due_state;
        due = NEVER;
    }
}

static bool m_send(void *ctx, bool on)
{
    (void)ctx;
    if (full) {
        full--;
        return false;
    }
    if (on) {
        ons_in++;
        holds_idle = false;
    } else {
        idles_in++;
        if (holds_idle)
            asserted = true; /* "Invalid AP power": keyboard and trackpad gone */
        holds_idle = true;
    }
    due = delay_us == NEVER ? NEVER : now + delay_us;
    due_state = answer_with ? answer_with : on ? HV_S2R_MTP_STATE_ON : HV_S2R_MTP_STATE_IDLE;
    return true;
}

static void m_answers(void *ctx, uint32_t *c, uint32_t *s)
{
    (void)ctx;
    land();
    *c = count;
    *s = state;
}

static uint64_t m_now(void *ctx)
{
    (void)ctx;
    return now;
}

static const struct hv_s2r_mtp_io io = {
    .send = m_send,
    .answers = m_answers,
    .now_us = m_now,
};

static void reset(struct hv_s2r_mtp *m)
{
    memset(m, 0, sizeof(*m));
    now = 1000000;
    delay_us = 3000;
    answer_with = 0;
    due = NEVER;
    count = 7; /* answers before the module's time: boot's AP on */
    state = HV_S2R_MTP_STATE_ON;
    holds_idle = asserted = false;
    full = 0;
    idles_in = ons_in = 0;
    m->seen = count;
}

/* @n poller ticks wanting @want */
static void run(struct hv_s2r_mtp *m, uint32_t want, int n)
{
    for (int i = 0; i < n; i++) {
        hv_s2r_mtp_tick(m, &io, want);
        now += TICK_US;
    }
}

static int ticks_for(uint64_t us)
{
    return (int)(us / TICK_US) + 2;
}

/* the guest's view */
static bool idle_word(const struct hv_s2r_mtp *m)
{
    uint64_t w = hv_s2r_mtp_word(m);

    return (w & HV_S2R_MTP_WORD_IDLE) && !(w & HV_S2R_MTP_WORD_WAITING) &&
           ((w >> HV_S2R_MTP_WORD_WANT) & 3) == HV_S2R_MTP_WANT_IDLE;
}

static bool on_word(const struct hv_s2r_mtp *m)
{
    uint64_t w = hv_s2r_mtp_word(m);

    return !(w & (HV_S2R_MTP_WORD_IDLE | HV_S2R_MTP_WORD_WAITING | HV_S2R_MTP_WORD_PENDING));
}

/* the plain round: idle answered, on answered */
static void round_trip(void)
{
    struct hv_s2r_mtp m;

    reset(&m);
    run(&m, HV_S2R_MTP_WANT_STATUS, 5);
    assert(idles_in == 0 && ons_in == 0 && on_word(&m));
    run(&m, HV_S2R_MTP_WANT_IDLE, 1);
    assert(idles_in == 1 && (hv_s2r_mtp_word(&m) & HV_S2R_MTP_WORD_WAITING));
    assert(!idle_word(&m));
    run(&m, HV_S2R_MTP_WANT_IDLE, 1);
    assert(idle_word(&m) && m.idles == 1);
    assert(((hv_s2r_mtp_word(&m) >> HV_S2R_MTP_WORD_ANSWER_MS) & 0xffff) == 10);
    run(&m, HV_S2R_MTP_WANT_IDLE, 50);
    assert(idles_in == 1 && idle_word(&m));
    run(&m, HV_S2R_MTP_WANT_ON, 2);
    assert(ons_in == 1 && on_word(&m) && m.ons == 1 && !holds_idle);
    run(&m, HV_S2R_MTP_WANT_ON, 50);
    assert(ons_in == 1);
    /* and again: a second sleep is fine once the AP on went out */
    run(&m, HV_S2R_MTP_WANT_IDLE, 2);
    assert(idles_in == 2 && idle_word(&m) && !asserted);
    assert(m.wrong == 0 && m.unanswered == 0 && m.late == 0);
}

/* 1: never answered.  No second idle, ever; no AP on either, until it lands. */
static void never(void)
{
    struct hv_s2r_mtp m;

    reset(&m);
    delay_us = NEVER;
    run(&m, HV_S2R_MTP_WANT_IDLE, ticks_for(HV_S2R_MTP_ANSWER_US) - 3);
    assert((hv_s2r_mtp_word(&m) & HV_S2R_MTP_WORD_WAITING) && !m.pending);
    run(&m, HV_S2R_MTP_WANT_IDLE, 4);
    assert(m.pending && m.unanswered == 1 && !(hv_s2r_mtp_word(&m) & HV_S2R_MTP_WORD_WAITING));
    assert(hv_s2r_mtp_word(&m) & HV_S2R_MTP_WORD_PENDING);
    assert(!idle_word(&m) && !on_word(&m));
    run(&m, HV_S2R_MTP_WANT_ON, 200);
    run(&m, HV_S2R_MTP_WANT_IDLE, 200);
    run(&m, HV_S2R_MTP_WANT_ON, 200);
    assert(idles_in == 1 && ons_in == 0 && !asserted && m.pending);
}

/* 1, 2: the answer lands late while Windows is awake again: AP on goes out from the tick. */
static void late_awake(void)
{
    struct hv_s2r_mtp m;

    reset(&m);
    delay_us = HV_S2R_MTP_ANSWER_US + 300000;
    run(&m, HV_S2R_MTP_WANT_IDLE, ticks_for(HV_S2R_MTP_ANSWER_US));
    assert(m.pending);
    run(&m, HV_S2R_MTP_WANT_ON, 20);
    assert(ons_in == 0 && m.pending);
    delay_us = 3000;
    run(&m, HV_S2R_MTP_WANT_ON, 20);
    assert(!m.pending && m.late == 1 && ons_in == 1 && on_word(&m) && !holds_idle);
    /* and the next sleep goes as usual */
    run(&m, HV_S2R_MTP_WANT_IDLE, 2);
    assert(idles_in == 2 && idle_word(&m) && !asserted);
}

/* 1: the late answer lands while the guest still wants idle: idle, nothing more sent. */
static void late_still_idle(void)
{
    struct hv_s2r_mtp m;

    reset(&m);
    delay_us = HV_S2R_MTP_ANSWER_US + 300000;
    run(&m, HV_S2R_MTP_WANT_IDLE, ticks_for(HV_S2R_MTP_ANSWER_US + 300000));
    assert(!m.pending && m.late == 1 && idle_word(&m));
    assert(idles_in == 1 && ons_in == 0);
    delay_us = 3000;
    run(&m, HV_S2R_MTP_WANT_ON, 2);
    assert(ons_in == 1 && on_word(&m) && !asserted);
}

/* 1: answered with another state.  Linux's -EINVAL: unanswered, held until the state moves. */
static void wrong_state(void)
{
    struct hv_s2r_mtp m;

    reset(&m);
    answer_with = HV_S2R_MTP_STATE_ON;
    run(&m, HV_S2R_MTP_WANT_IDLE, 2);
    assert(m.wrong == 1 && m.pending && !idle_word(&m));
    run(&m, HV_S2R_MTP_WANT_IDLE, 200);
    run(&m, HV_S2R_MTP_WANT_ON, 200);
    assert(idles_in == 1 && ons_in == 0 && !asserted && m.pending);
    /* only the low byte says on: flags above it change nothing */
    due = now;
    due_state = 0x100 | HV_S2R_MTP_STATE_ON;
    run(&m, HV_S2R_MTP_WANT_ON, 20);
    assert(m.pending && ons_in == 0 && m.late == 0);
    /* then a real idle answer comes on its own */
    due = now;
    due_state = HV_S2R_MTP_STATE_IDLE;
    answer_with = 0;
    run(&m, HV_S2R_MTP_WANT_ON, 2);
    assert(!m.pending && m.late == 1 && ons_in == 1);

    /* an unexpected state (neither ON nor IDLE) stays pending; do not mark idle on the same tick */
    reset(&m);
    answer_with = 0x10;
    run(&m, HV_S2R_MTP_WANT_IDLE, 2);
    assert(m.wrong == 1 && m.pending && !idle_word(&m) && m.late == 0);
    run(&m, HV_S2R_MTP_WANT_ON, 2);
    assert(m.pending && ons_in == 0 && !asserted);
}

/* 5: an unanswered AP on keeps pending set so a second AP idle is not sent until ON lands. */
static void on_unanswered(void)
{
    struct hv_s2r_mtp m;

    reset(&m);
    run(&m, HV_S2R_MTP_WANT_IDLE, 2);
    assert(idle_word(&m));
    /* the bound runs from the AP on, not from the idle before it */
    run(&m, HV_S2R_MTP_WANT_IDLE, ticks_for(2 * HV_S2R_MTP_ANSWER_US));
    delay_us = NEVER;
    run(&m, HV_S2R_MTP_WANT_ON, 2);
    assert((hv_s2r_mtp_word(&m) & HV_S2R_MTP_WORD_WAITING) && !idle_word(&m));
    /* no idle goes out over an AP on still unanswered */
    run(&m, HV_S2R_MTP_WANT_IDLE, 20);
    assert(idles_in == 1 && m.unanswered == 0);
    run(&m, HV_S2R_MTP_WANT_ON, ticks_for(HV_S2R_MTP_ANSWER_US));
    assert(m.unanswered == 1 && m.pending && ons_in == 1);
    run(&m, HV_S2R_MTP_WANT_ON, 200);
    assert(ons_in == 1);
    delay_us = 3000;
    run(&m, HV_S2R_MTP_WANT_IDLE, 2);
    assert(idles_in == 1 && m.pending && !asserted);
    /* once the ON ack arrives late, pending clears and a new idle may be sent */
    due = now;
    due_state = HV_S2R_MTP_STATE_ON;
    run(&m, HV_S2R_MTP_WANT_IDLE, 2);
    assert(!m.pending && idles_in == 2 && idle_word(&m) && !asserted);

    /* an AP on answered with IDLE: counted and kept pending */
    answer_with = HV_S2R_MTP_STATE_IDLE;
    run(&m, HV_S2R_MTP_WANT_ON, 2);
    assert(m.wrong == 1 && ons_in == 2 && m.pending);
}

/* 1, 3: a revoke while the idle is out: nothing goes out until it is answered, then AP on. */
static void revoke_while_waiting(void)
{
    struct hv_s2r_mtp m;

    reset(&m);
    delay_us = 200000;
    run(&m, HV_S2R_MTP_WANT_IDLE, 1);
    run(&m, HV_S2R_MTP_WANT_ON, 5);
    assert(ons_in == 0 && (hv_s2r_mtp_word(&m) & HV_S2R_MTP_WORD_WAITING));
    run(&m, HV_S2R_MTP_WANT_ON, 50);
    assert(ons_in == 1 && on_word(&m) && !holds_idle && m.late == 0);

    /* and while it is out, an idle asked again sends nothing more */
    reset(&m);
    delay_us = 500000;
    run(&m, HV_S2R_MTP_WANT_IDLE, 30);
    run(&m, HV_S2R_MTP_WANT_STATUS, 5);
    run(&m, HV_S2R_MTP_WANT_IDLE, 30);
    assert(idles_in == 1 && idle_word(&m) && !asserted);
}

/* 6: the mailbox refuses: nothing marked, the next tick sends, still only one notice. */
static void full_mailbox(void)
{
    struct hv_s2r_mtp m;

    reset(&m);
    full = 3;
    run(&m, HV_S2R_MTP_WANT_IDLE, 1);
    assert(idles_in == 0 && !(hv_s2r_mtp_word(&m) & HV_S2R_MTP_WORD_WAITING) && !m.pending);
    assert(m.send_failed == 1);
    run(&m, HV_S2R_MTP_WANT_IDLE, 4);
    assert(idles_in == 1 && idle_word(&m) && m.send_failed == 3);
    full = 2;
    run(&m, HV_S2R_MTP_WANT_ON, 1);
    assert(ons_in == 0 && idle_word(&m) == false && (hv_s2r_mtp_word(&m) & HV_S2R_MTP_WORD_IDLE));
    run(&m, HV_S2R_MTP_WANT_ON, 4);
    assert(ons_in == 1 && on_word(&m) && !asserted);
}

/* an answer that was not asked for (another owner's, or one counted before): taken, not acted on */
static void stray(void)
{
    struct hv_s2r_mtp m;

    reset(&m);
    count += 3;
    state = HV_S2R_MTP_STATE_IDLE;
    run(&m, HV_S2R_MTP_WANT_STATUS, 2);
    assert(on_word(&m) && idles_in == 0 && ons_in == 0);
    state = HV_S2R_MTP_STATE_ON;
    run(&m, HV_S2R_MTP_WANT_IDLE, 2);
    assert(idles_in == 1 && idle_word(&m));
}

/* 8 and the word */
static void words(void)
{
    struct hv_s2r_mtp m;

    assert(hv_s2r_mtp_want_ok(HV_S2R_MTP_WANT_IDLE, true, true));
    assert(!hv_s2r_mtp_want_ok(HV_S2R_MTP_WANT_IDLE, false, true));
    assert(!hv_s2r_mtp_want_ok(HV_S2R_MTP_WANT_IDLE, true, false));
    assert(hv_s2r_mtp_want_ok(HV_S2R_MTP_WANT_ON, false, false));
    assert(hv_s2r_mtp_want_ok(HV_S2R_MTP_WANT_STATUS, false, false));
    assert(!hv_s2r_mtp_want_ok(3, true, true));
    assert(!hv_s2r_mtp_want_ok(~0U, true, true));

    memset(&m, 0, sizeof(m));
    assert(hv_s2r_mtp_word(&m) == HV_S2R_MTP_WORD_ACCEPTED);
    m.wrong = 300;
    m.unanswered = 2;
    m.late = 255;
    m.answer_us = 70000000;
    m.want = HV_S2R_MTP_WANT_ON;
    uint64_t w = hv_s2r_mtp_word(&m);
    assert(((w >> HV_S2R_MTP_WORD_WRONG) & 0xff) == 255);
    assert(((w >> HV_S2R_MTP_WORD_UNANSWERED) & 0xff) == 2);
    assert(((w >> HV_S2R_MTP_WORD_LATE) & 0xff) == 255);
    assert(((w >> HV_S2R_MTP_WORD_ANSWER_MS) & 0xffff) == 0xffff);
    assert(((w >> HV_S2R_MTP_WORD_WANT) & 3) == HV_S2R_MTP_WANT_ON);
    assert((w & 0x7fff000000000000ULL) == 0);
}

int main(void)
{
    round_trip();
    never();
    late_awake();
    late_still_idle();
    wrong_state();
    on_unanswered();
    revoke_while_waiting();
    full_mailbox();
    stray();
    words();
    puts("ok");
    return 0;
}
"""


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_mtp")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_mtp.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_mtp_ap_power_notices(output):
    assert output.strip().endswith("ok")


def test_mtp_module_never_waits_or_stops_the_mtp():
    # 4, 5: nothing here waits, sleeps or reaches the mailbox but through the io; no CPU stop
    src = (WIN / "hv_s2r_mtp.c").read_text()
    for banned in (r"\brtkit_\w*\(", r"\basc_\w*\(", r"\budelay\(", r"\bwhile\s*\(",
                   r"\bfor\s*\(", r"\bquiesce"):
        assert not re.search(banned, src), banned


def _body(src, head):
    i = src.index(head)
    j = src.index("{", i)
    depth = 0
    for k in range(j, len(src)):
        depth += {"{": 1, "}": -1}.get(src[k], 0)
        if depth == 0:
            return src[j:k + 1]
    raise AssertionError(head)


def test_mtp_glue():
    handoff = (WIN / "mtp_handoff.c").read_text()
    # 4: op 8 records the wish only; the tick runs in the poller, under busy, after the service
    op = _body(handoff, "u64 hv_windows_mtp_ap_power(u64 want)")
    assert not re.search(r"\brtkit_\w*\(|\bhv_s2r_mtp_tick\(|\bmtp_ap_tick\(", op)
    poll = _body(handoff, "void hv_windows_mtp_poll(void)")
    assert poll.count("mtp_ap_tick()") == 1
    assert poll.index("__atomic_exchange_n(&mtp.busy") < poll.index("rtkit_service_quiet(") \
        < poll.index("mtp_ap_tick()") < poll.index("__atomic_store_n(&mtp.busy, 0")
    assert handoff.count("mtp_ap_tick()") == 1  # the poller is its only caller
    # 3: the standby epoch's end takes an idle back, whatever the guest did
    hv = (WIN / "hv.c").read_text()
    stby = _body(hv, "u64 hv_standby_ctl(u64 op)")
    exit_ = _body(stby, "if (op == HV_STANDBY_CTL_EXIT)")
    assert "hv_windows_mtp_ap_power(HV_S2R_MTP_WANT_ON)" in exit_
