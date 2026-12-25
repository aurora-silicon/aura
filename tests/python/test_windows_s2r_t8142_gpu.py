# SPDX-License-Identifier: MIT
"""The M5's GPU at a sleep of the SoC (src/hv/windows/hv_s2r_t8142_gpu.h), simulated.

Behind the module are the GPU's one power word, whose ACTUAL follows the target after a while, and
its two coprocessors with their mailboxes.  The model stops the test where the hardware would
hang: an access to a coprocessor while the domain is below full power or free to gate itself.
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
#include "hv_s2r_t8142_gpu.h"

#define AUTO  (1u << 28)
#define RUN   HV_S2R_ANS_CPU_CONTROL_RUN
#define BIT5  (1u << 5)
#define NEVER 0xffffffffu
#define MSG(t, s) (((uint64_t)(t) << HV_S2R_ANS_TYPE_SHIFT) | (s))
/* as a J815 had it at a commit: partly on, floor 4, automatic, its state 2 */
#define PARTLY (AUTO | 0x2000000u | 0x40000u | 0x244u)

static uint32_t now, ps, reach_at, raise_us, lower_us;
static uint32_t ps_writes[32];
static int ps_n;

struct in { uint32_t at; uint64_t m; uint32_t ep; };
static struct gpu {
    uint32_t control, down_at, ack_after, ap_state, iop_state;
    bool recv_on, fault;
    struct in in[32];
    int in_n, in_at, sent_ap, sent_iop, echoes, touched;
    int idle_seq, recv_off_seq, writes;
    uint32_t wrote[8];
} role[2];
static int seq;

static void settle(void)
{
    if (reach_at != NEVER && now >= reach_at)
        ps = (ps & ~0xf0u) | (ps & 0xf) << 4;
}

static uint32_t r32(void *ctx, uint64_t pa)
{
    (void)ctx;
    assert(pa == HV_S2R_T8142_GPU_PS);
    settle();
    return ps;
}

static void w32(void *ctx, uint64_t pa, uint32_t val)
{
    (void)ctx;
    assert(pa == HV_S2R_T8142_GPU_PS && ps_n < 32);
    settle();
    ps_writes[ps_n++] = val;
    ps = (val & ~0xf0u & ~0xb00u) | (ps & 0xf0u); /* ACTUAL is the hardware's, the flags clear */
    if ((val & 0xf) == ((ps >> 4) & 0xf))
        reach_at = now;
    else if (val & 0xf)
        reach_at = raise_us == NEVER ? NEVER : now + raise_us;
    else
        reach_at = lower_us == NEVER ? NEVER : now + lower_us;
}

static uint64_t r64(void *ctx, uint64_t pa) { (void)ctx; (void)pa; assert(0); return 0; }
static void w64(void *ctx, uint64_t pa, uint64_t v) { (void)ctx; (void)pa; (void)v; assert(0); }
static void delay(void *ctx, uint32_t us) { (void)ctx; now += us; }

/* 1, 3, 4: hangs below full power, and may when the domain can still gate itself */
static struct gpu *touch(void *ctx)
{
    struct gpu *g = ctx;

    settle();
    assert((ps & 0xf0) == 0xf0 && (ps & 0xf) == 0xf && !(ps & AUTO));
    g->touched++;
    return g;
}

static uint32_t cpu_r32(void *ctx, uint32_t off)
{
    struct gpu *g = touch(ctx);

    if (off == HV_S2R_ANS_CPU_STATUS)
        return now >= g->down_at ? HV_S2R_ANS_CPU_STATUS_DOWN : 0;
    assert(off == HV_S2R_ANS_CPU_CONTROL);
    return g->control;
}

static void cpu_w32(void *ctx, uint32_t off, uint32_t val)
{
    struct gpu *g = touch(ctx);

    assert(off == HV_S2R_ANS_CPU_CONTROL && g->writes < 8);
    /* 6: nobody stops before both were told to idle; 8: the receive side first */
    for (int i = 0; i < 2; i++)
        assert(!(role[i].control & RUN) || role[i].idle_seq || role[i].ap_state == NEVER ||
               role[i].fault);
    assert(g->recv_off_seq);
    g->wrote[g->writes++] = val;
    g->control = val;
}

static bool can_send(void *ctx) { touch(ctx); return true; }

static bool can_recv(void *ctx)
{
    struct gpu *g = touch(ctx);

    return g->recv_on && g->in_at < g->in_n && g->in[g->in_at].at <= now;
}

static void post(struct gpu *g, uint32_t at, uint64_t m, uint32_t ep)
{
    assert(g->in_n < 32);
    g->in[g->in_n++] = (struct in){at, m, ep};
}

static bool send(void *ctx, uint64_t m, uint32_t ep)
{
    struct gpu *g = touch(ctx);

    assert(g->control & RUN); /* 5: nothing is told to a stopped one */
    if (ep != HV_S2R_ANS_EP_MGMT) {
        g->echoes++;
        assert(ep != HV_S2R_ANS_EP_OSLOG); /* 10 */
        return true;
    }
    if (HV_S2R_ANS_TYPE(m) == HV_S2R_ANS_AP_PWR) {
        assert(HV_S2R_ANS_STATE(m) == HV_S2R_ANS_PWR_IDLE);
        g->sent_ap++;
        g->idle_seq = ++seq;
        if (g->ap_state != NEVER)
            post(g, now + g->ack_after, MSG(HV_S2R_ANS_AP_PWR, g->ap_state), 0);
    } else {
        assert(HV_S2R_ANS_TYPE(m) == HV_S2R_ANS_IOP_PWR);
        assert(HV_S2R_ANS_STATE(m) == HV_S2R_ANS_PWR_IDLE);
        g->sent_iop++;
        post(g, now + g->ack_after, MSG(HV_S2R_ANS_IOP_PWR_ACK, g->iop_state), 0);
        g->down_at = now + g->ack_after + 30;
    }
    return true;
}

static bool recv(void *ctx, uint64_t *m, uint32_t *ep)
{
    struct gpu *g = ctx;

    if (!can_recv(ctx))
        return false;
    *m = g->in[g->in_at].m;
    *ep = g->in[g->in_at++].ep;
    return true;
}

static void recv_enable(void *ctx, bool on)
{
    struct gpu *g = touch(ctx);

    assert(!on);
    g->recv_on = false;
    g->recv_off_seq = ++seq;
}

static bool faulted(void *ctx) { return ((struct gpu *)ctx)->fault; }

#define ROLE(n)                                                                                    \
    {.ctx = &role[n], .cpu_r32 = cpu_r32, .cpu_w32 = cpu_w32, .can_send = can_send,                \
     .can_recv = can_recv, .send = send, .recv = recv, .recv_enable = recv_enable,                 \
     .faulted = faulted, .delay_us = delay}
static const struct hv_s2r_ans_io asc0 = ROLE(0), asc1 = ROLE(1);
static const struct hv_s2r_ans_io *const asc[2] = {&asc0, &asc1};
static const struct hv_s2r_t8142_io io = {r32, w32, r64, w64, delay, NULL};
static struct hv_s2r_t8142_gpu g;

static void fresh(void)
{
    memset(&g, 0xa5, sizeof(g)); /* 5: nothing of an earlier sleep's report may count */
    memset(role, 0, sizeof(role));
    for (int i = 0; i < 2; i++) {
        role[i].control = RUN | BIT5 | 0x1;
        role[i].down_at = NEVER;
        role[i].ack_after = 100;
        role[i].ap_state = role[i].iop_state = HV_S2R_ANS_PWR_IDLE;
        role[i].recv_on = true;
    }
    ps = PARTLY;
    raise_us = 40;
    lower_us = 20;
    reach_at = NEVER;
    now = 0;
    seq = ps_n = 0;
}

static void stop(void) { hv_s2r_t8142_gpu_stop(&g, &io, asc); }

/* 9: RUN cleared, then bit 5, each other bit kept */
static void cpu_off(int i)
{
    assert(role[i].writes == 2);
    assert(role[i].wrote[0] == (BIT5 | 0x1) && role[i].wrote[1] == 0x1);
}

/* 11, 12: off, out of automatic management, floor and state kept */
static void word_low(void)
{
    uint32_t last = ps_writes[ps_n - 1];

    assert(!(last & 0xf) && !(last & AUTO) && (last & 0x300) == 0x300 && !(last & 0x800));
    for (int i = 0; i < ps_n; i++)
        assert((ps_writes[i] & 0xf0f0000u) == (PARTLY & 0xf0f0000u));
}

static void whole(void)
{
    fresh();
    stop();
    assert(g.ran && g.entry == PARTLY && !g.raise_late && !g.lower_late);
    assert(g.stopped == 3 && !(g.lowered & 0xff));
    for (int i = 0; i < 2; i++) {
        assert(g.role[i].stop_error == HV_S2R_ANS_STOP_OK && !g.role[i].faulted);
        assert((g.role[i].status & HV_S2R_ANS_CPU_STATUS_DOWN) == HV_S2R_ANS_CPU_STATUS_DOWN);
        assert(role[i].sent_ap == 1 && role[i].sent_iop == 1 && !role[i].recv_on);
        cpu_off(i);
    }
    /* 6: GFX before GFX1, both before either stop */
    assert(role[0].idle_seq < role[1].idle_seq && role[1].idle_seq < role[0].recv_off_seq);
    assert(role[0].recv_off_seq < role[1].recv_off_seq);
    word_low();
    assert(now < 1000);

    /* the words it can be found at: off, full under AUTO, full without */
    static const uint32_t at[] = {AUTO | 0x2040000u | 0xf, AUTO | 0x20400ffu, 0x20400ffu};
    for (unsigned int i = 0; i < 3; i++) {
        fresh();
        ps = at[i];
        reach_at = now;
        if (!i)
            reach_at = NEVER;
        stop();
        assert(g.stopped == 3 && g.entry == at[i] && !g.raise_late && !(g.lowered & 0xff));
        word_low();
    }
}

/* 2: no full power: nothing behind the domain is touched, it is only lowered */
static void no_power(void)
{
    fresh();
    raise_us = NEVER;
    stop();
    assert(g.ran && g.raise_late && !g.stopped);
    assert(!role[0].touched && !role[1].touched);
    assert(now >= 50000 && now < 200000);
    word_low();
    for (int i = 0; i < 2; i++)
        assert(g.role[i].stop_error == HV_S2R_ANS_STOP_NOT_CHECKED && !g.role[i].seen);
}

/* 5 */
static void not_running(void)
{
    fresh();
    role[0].control = role[1].control = 0x1;
    stop();
    assert(!g.stopped && !g.raise_late && now < 1000);
    for (int i = 0; i < 2; i++) {
        assert(!role[i].sent_ap && !role[i].sent_iop && !role[i].writes);
        assert(g.role[i].stop_error == HV_S2R_ANS_STOP_NOT_CHECKED);
    }
    word_low();

    fresh();
    role[1].control = 0x1;
    stop();
    assert(g.stopped == 1 && role[0].sent_iop == 1 && !role[1].sent_ap && !role[1].writes);
    cpu_off(0);
}

/* 7 */
static void no_answer(void)
{
    for (int bad = 0; bad < 2; bad++) {
        fresh();
        role[bad].ap_state = NEVER;
        stop();
        assert(g.stopped == 3);
        assert(g.role[bad].stop_error == HV_S2R_ANS_STOP_AP_ACK);
        assert(g.role[!bad].stop_error == HV_S2R_ANS_STOP_OK && role[!bad].sent_iop == 1);
        cpu_off(0);
        cpu_off(1);
        word_low();
        assert(now < 1000000);
    }
    fresh();
    role[0].iop_state = 0x10;
    stop();
    assert(g.role[0].stop_error == HV_S2R_ANS_STOP_IOP_STATE && g.stopped == 3);
    cpu_off(0);
    fresh();
    role[1].fault = true;
    stop();
    assert(g.role[1].faulted && !g.role[0].faulted && g.stopped == 1);
}

/* 7, 10 */
static void notifications(void)
{
    fresh();
    post(&role[0], 0, MSG(HV_S2R_ANS_SYSLOG_LOG, 3), HV_S2R_ANS_EP_SYSLOG);
    post(&role[0], 0, (uint64_t)HV_S2R_ANS_OSLOG_LOG << 56 | 4, HV_S2R_ANS_EP_OSLOG);
    post(&role[0], 0, 0x42ULL << 48, 0x20);
    stop();
    assert(role[0].echoes == 1 && g.role[0].echoed == 1 && g.role[0].other == 2);
    assert(g.role[0].stop_error == HV_S2R_ANS_STOP_OK && g.stopped == 3);
}

/* 11 */
static void stays_on(void)
{
    fresh();
    lower_us = NEVER;
    stop();
    assert(g.lower_late && g.stopped == 3 && (g.lowered & 0xf0) == 0xf0);
    assert(now < 200000);
}

/* a second sleep whose driver never came back in between (5) */
/* 15: the driver took its power already: the word is not written at all */
static void already_off(void)
{
    fresh();
    ps = 0x0f000300;
    stop();
    assert(g.ran && !g.stopped && !g.raise_late && !g.lower_late && !ps_n && !now);
    assert(!role[0].touched && !role[1].touched && g.entry == 0x0f000300 && g.lowered == g.entry);

    fresh();
    ps = AUTO | 0x0f; /* gated by the hardware, still wanted: raised and stopped as ever */
    stop();
    assert(ps_n && g.stopped == 3);
}

static void twice(void)
{
    fresh();
    stop();
    now += 1000;
    ps_n = 0;
    stop();
    assert(!g.stopped && !g.raise_late && !(g.lowered & 0xff));
    assert(role[0].writes == 2 && role[1].writes == 2 && role[0].sent_ap == 1);
}

int main(void)
{
    assert(hv_s2r_t8142_gpu_windows[0].reg_base == 0x582600000ULL);
    assert(hv_s2r_t8142_gpu_windows[1].reg_base == 0x582e00000ULL);
    for (int i = 0; i < 2; i++)
        assert(hv_s2r_t8142_gpu_windows[i].offset <= 0x44 &&
               hv_s2r_t8142_gpu_windows[i].offset + hv_s2r_t8142_gpu_windows[i].size >= 0x4c);
    whole();
    no_power();
    not_running();
    no_answer();
    notifications();
    stays_on();
    already_off();
    twice();
    puts("ok");
    return 0;
}
"""


@pytest.fixture(scope="module")
def harness(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_gpu")
    src = tmp / "main.c"
    src.write_text(HARNESS)
    exe = tmp / "main"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", f"-I{WIN}", str(src),
                    str(WIN / "hv_s2r_t8142_gpu.c"), str(WIN / "hv_s2r_ans.c"), "-o", str(exe)],
                   check=True)
    return exe


def test_gpu_stop(harness):
    out = subprocess.run([str(harness)], capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip() == "ok"


def test_order_in_the_commit():
    """After the last step that can refuse, before the PMP and the SSD stop."""
    body = (WIN / "hv_s2r_soc.c").read_text()
    down = body[body.index("static u64 s2r_soc_down("):body.index("static void s2r_soc_early(")]
    assert down.count("soc_gpu_stop(s)") == 1
    stop = down.index("soc_gpu_stop(s)")
    assert down.rindex("return 0;") < stop
    assert down.index("hv_sep_soc_stop(") < stop < down.index("soc_pmp_stop(s)")
    # 13: nothing of aura's raises the domain after the sleep
    up = body[body.index("static void s2r_soc_up("):body.index("static bool soc_backs_off(")]
    assert not re.search(r"gpu", up)
