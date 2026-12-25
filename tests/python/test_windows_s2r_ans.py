# SPDX-License-Identifier: MIT
"""The SSD's coprocessor across a sleep of the SoC (src/hv/windows/hv_s2r_ans.h), simulated.

Behind the module is a model ANS: its NVMe and CPU registers, its power, and a mailbox with a
queue in time that answers the idle requests as a script says.  The model stops the test where the
hardware would hang or lose something: a register read with the domain off, a send with no room.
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
#include "hv_s2r_ans.h"

#define NEVER 0xffffffffu
#define SHUT_CC   (HV_S2R_ANS_CC_EN | HV_S2R_ANS_CC_SHN_SUSPEND | 0x460000u)
#define SHUT_CSTS (HV_S2R_ANS_CSTS_SHST_DONE | 1u)
#define RUNNING   (HV_S2R_ANS_CPU_CONTROL_RUN)
#define MSG(t, s) (((uint64_t)(t) << HV_S2R_ANS_TYPE_SHIFT) | (s))

static uint32_t cc, csts, control, status;
static bool powered, fault_nvme, fault_cpu, fault_any, recv_on, full_always;
static uint32_t now;
static struct { uint32_t at; uint64_t m; uint32_t ep; } in[64];
static int in_n, in_at;
static struct { uint64_t m; uint32_t ep; uint32_t at; } out[64];
static int out_n;
static int reads, run_clears, recv_offs, recv_ons;
/* the script: when each answer comes, and what it says */
static uint32_t ap_after, iop_after, down_after, full_from, full_until;
static uint32_t ap_state, iop_state;
static uint32_t down_at;

static void post(uint32_t at, uint64_t m, uint32_t ep)
{
    assert(in_n < 64);
    in[in_n].at = at;
    in[in_n].m = m;
    in[in_n].ep = ep;
    in_n++;
}

static bool m_powered(void *ctx) { (void)ctx; return powered; }

static uint32_t m_nvme_r32(void *ctx, uint32_t off)
{
    (void)ctx;
    assert(powered); /* 2: hangs */
    reads++;
    if (fault_nvme)
        fault_any = true;
    return off == HV_S2R_ANS_CC ? cc : off == HV_S2R_ANS_CSTS ? csts : 0;
}

static uint32_t m_cpu_r32(void *ctx, uint32_t off)
{
    (void)ctx;
    assert(powered);
    reads++;
    if (fault_cpu)
        fault_any = true;
    if (off == HV_S2R_ANS_CPU_STATUS)
        return now >= down_at ? status | HV_S2R_ANS_CPU_STATUS_DOWN : status;
    return off == HV_S2R_ANS_CPU_CONTROL ? control : 0;
}

static void m_cpu_w32(void *ctx, uint32_t off, uint32_t val)
{
    (void)ctx;
    assert(powered);
    assert(off == HV_S2R_ANS_CPU_CONTROL);
    if (!(val & HV_S2R_ANS_CPU_CONTROL_RUN))
        run_clears++;
    control = val;
}

static bool m_can_send(void *ctx) { (void)ctx; assert(powered); return !full_always && !(now >= full_from && now < full_until); }

static bool m_can_recv(void *ctx)
{
    (void)ctx;
    assert(powered);
    return recv_on && in_at < in_n && in[in_at].at <= now;
}

static bool m_send(void *ctx, uint64_t m, uint32_t ep)
{
    (void)ctx;
    assert(powered);
    assert(m_can_send(ctx)); /* never sends into a full mailbox */
    assert(out_n < 64);
    out[out_n].m = m;
    out[out_n].ep = ep;
    out[out_n].at = now;
    out_n++;
    if (ep == HV_S2R_ANS_EP_MGMT && HV_S2R_ANS_TYPE(m) == HV_S2R_ANS_AP_PWR && ap_after != NEVER)
        post(now + ap_after, MSG(HV_S2R_ANS_AP_PWR, ap_state), HV_S2R_ANS_EP_MGMT);
    if (ep == HV_S2R_ANS_EP_MGMT && HV_S2R_ANS_TYPE(m) == HV_S2R_ANS_IOP_PWR && iop_after != NEVER) {
        post(now + iop_after, MSG(HV_S2R_ANS_IOP_PWR_ACK, iop_state), HV_S2R_ANS_EP_MGMT);
        if (down_after != NEVER && iop_state == HV_S2R_ANS_PWR_IDLE)
            down_at = now + iop_after + down_after;
    }
    return true;
}

static bool m_recv(void *ctx, uint64_t *m, uint32_t *ep)
{
    if (!m_can_recv(ctx))
        return false;
    *m = in[in_at].m;
    *ep = in[in_at].ep;
    in_at++;
    return true;
}

static void m_recv_enable(void *ctx, bool on)
{
    (void)ctx;
    assert(powered);
    if (on)
        recv_ons++;
    else
        recv_offs++;
    recv_on = on;
}

static bool m_faulted(void *ctx) { (void)ctx; return fault_any; }
static void m_delay(void *ctx, uint32_t us) { (void)ctx; now += us; }

static struct hv_s2r_ans_io io = {
    .powered = m_powered,
    .nvme_r32 = m_nvme_r32,
    .cpu_r32 = m_cpu_r32,
    .cpu_w32 = m_cpu_w32,
    .can_send = m_can_send,
    .can_recv = m_can_recv,
    .send = m_send,
    .recv = m_recv,
    .recv_enable = m_recv_enable,
    .faulted = m_faulted,
    .delay_us = m_delay,
};

static struct hv_s2r_ans s;

/* A driver that shut the controller down for a sleep, its RTKit running, the mailbox quiet. */
static void reset(void)
{
    memset(&s, 0, sizeof(s));
    io.oslog_echo = false;
    cc = SHUT_CC;
    csts = SHUT_CSTS;
    control = RUNNING | 0x1;
    status = 0;
    powered = recv_on = true;
    fault_nvme = fault_cpu = fault_any = full_always = false;
    now = 0;
    in_n = in_at = out_n = 0;
    reads = run_clears = recv_offs = recv_ons = 0;
    ap_after = 300;
    iop_after = 500;
    down_after = 50;
    full_from = full_until = 0;
    ap_state = iop_state = HV_S2R_ANS_PWR_IDLE;
    down_at = NEVER;
}

static int sent(uint32_t ep, uint32_t type)
{
    int n = 0;
    for (int i = 0; i < out_n; i++)
        if (out[i].ep == ep && (ep != HV_S2R_ANS_EP_MGMT || HV_S2R_ANS_TYPE(out[i].m) == type))
            n++;
    return n;
}

static int sent_at(uint32_t type)
{
    for (int i = 0; i < out_n; i++)
        if (out[i].ep == HV_S2R_ANS_EP_MGMT && HV_S2R_ANS_TYPE(out[i].m) == type)
            return i;
    return -1;
}

static void stopped_whole(void)
{
    /* 11: the receive side off, RUN cleared twice, as the stop always ends */
    assert(recv_offs == 1 && !recv_on);
    assert(run_clears == 2);
    assert(!(control & HV_S2R_ANS_CPU_CONTROL_RUN));
    assert(control & 0x1); /* other bits kept */
}

static void check_ok(void)
{
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_OK);
    assert(s.checked);
    assert(out_n == 0 && run_clears == 0 && recv_offs == 0); /* reads only */
}

int main(void)
{
    /* 1 */
    reset();
    assert(hv_s2r_ans_check(&s, &io, false) == HV_S2R_ANS_NO_ANS);
    assert(!s.checked && reads == 0);

    /* 2: nothing read behind a domain that is off */
    reset();
    powered = false;
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_OFF);
    assert(!s.checked && reads == 0);

    /* 3: not shut down for a sleep */
    reset();
    csts = 1u; /* SHST none: I/O may run */
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_NOT_SHUT && !s.checked);
    reset();
    csts = (1u << 2) | 1u; /* still saving */
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_NOT_SHUT);
    reset();
    cc = (cc & ~HV_S2R_ANS_CC_SHN) | (1u << 14); /* a reboot's shutdown */
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_NOT_SHUT);
    reset();
    cc &= ~HV_S2R_ANS_CC_EN; /* the driver's own stop: disabled, RTKit asleep */
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_NOT_SHUT);
    reset();
    csts |= HV_S2R_ANS_CSTS_CFS;
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_FATAL && !s.checked);

    /* 4 */
    reset();
    control &= ~HV_S2R_ANS_CPU_CONTROL_RUN;
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_NOT_RUNNING && !s.checked);
    reset();
    status = 0x6e; /* a running one that waits for work */
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_OK && s.checked);
    assert(s.status == 0x6e && (s.control & HV_S2R_ANS_CPU_CONTROL_RUN));

    /* 5 */
    reset();
    post(0, MSG(HV_S2R_ANS_SYSLOG_LOG, 7), HV_S2R_ANS_EP_SYSLOG);
    post(0, MSG(HV_S2R_ANS_IOREPORT_NOTE1, 9), HV_S2R_ANS_EP_IOREPORT);
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_OK && s.checked && !s.other);
    assert(in_at == 2 && out_n == 2); /* each answered with itself, in order */
    assert(out[0].m == MSG(HV_S2R_ANS_SYSLOG_LOG, 7) && out[0].ep == HV_S2R_ANS_EP_SYSLOG);
    assert(out[1].m == MSG(HV_S2R_ANS_IOREPORT_NOTE1, 9) && out[1].ep == HV_S2R_ANS_EP_IOREPORT);
    reset();
    post(0, 0x1234, 0x20); /* somebody's: reported, and nothing after it is taken */
    post(0, MSG(HV_S2R_ANS_SYSLOG_LOG, 7), HV_S2R_ANS_EP_SYSLOG);
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_BUSY && !s.checked);
    assert(in_at == 1 && out_n == 0 && s.other == 1 && s.other_msg == 0x1234 && s.other_ep == 0x20);
    reset();
    full_always = true;
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_BUSY);
    post(0, MSG(HV_S2R_ANS_SYSLOG_LOG, 7), HV_S2R_ANS_EP_SYSLOG);
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_BUSY && !s.checked);
    assert(in_at == 0); /* no room for the answer: the message stays */

    /* 6 */
    reset();
    fault_nvme = true;
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_FAULT && !s.checked);
    reset();
    fault_cpu = true;
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_FAULT);

    /* a refusal after an OK takes the OK back: the second check is the one that counts */
    reset();
    check_ok();
    csts = 1u;
    assert(hv_s2r_ans_check(&s, &io, true) == HV_S2R_ANS_NOT_SHUT && !s.checked);
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_NOT_CHECKED && out_n == 0 && recv_offs == 0);

    /* 13: no stop without a check */
    reset();
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_NOT_CHECKED);
    assert(out_n == 0 && run_clears == 0 && recv_offs == 0 && !s.stopped);

    /* the whole way: AP idle, IOP idle, down, receive off, RUN off twice */
    reset();
    check_ok();
    assert(s.cc == SHUT_CC && s.csts == SHUT_CSTS);
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_OK);
    assert(sent_at(HV_S2R_ANS_AP_PWR) == 0 && sent_at(HV_S2R_ANS_IOP_PWR) == 1 && out_n == 2);
    assert(out[0].m == MSG(HV_S2R_ANS_AP_PWR, HV_S2R_ANS_PWR_IDLE));
    assert(out[1].m == MSG(HV_S2R_ANS_IOP_PWR, HV_S2R_ANS_PWR_IDLE));
    assert(out[1].at >= 300); /* 9: the IOP request only after the AP's acknowledgment */
    assert(s.ap_state == HV_S2R_ANS_PWR_IDLE && s.iop_state == HV_S2R_ANS_PWR_IDLE);
    assert((s.status & HV_S2R_ANS_CPU_STATUS_DOWN) == HV_S2R_ANS_CPU_STATUS_DOWN);
    assert(s.stopped && !s.checked && !s.faulted);
    assert(s.stop_us >= 850 && s.stop_us < 2000);
    stopped_whole();
    /* 13: twice does nothing */
    hv_s2r_ans_stop(&s, &io);
    assert(out_n == 2 && run_clears == 2 && recv_offs == 1);
    assert(s.stop_error == HV_S2R_ANS_STOP_OK); /* the first stop's report stays */
    /* 14: the receive side back on, once */
    hv_s2r_ans_woke(&s, &io);
    assert(recv_ons == 1 && recv_on && !s.stopped);
    hv_s2r_ans_woke(&s, &io);
    assert(recv_ons == 1);

    /* 14: a domain that reads off at the wake: nothing touched, and the next sleep still stops */
    reset();
    check_ok();
    hv_s2r_ans_stop(&s, &io);
    stopped_whole();
    powered = false;
    hv_s2r_ans_woke(&s, &io);
    assert(recv_ons == 0 && !s.stopped && s.woke_off);
    powered = true;
    recv_on = true; /* the driver's warm restart turns it on */
    control |= HV_S2R_ANS_CPU_CONTROL_RUN;
    down_at = NEVER;
    out_n = 0;
    run_clears = recv_offs = 0;
    check_ok();
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_OK && out_n == 2 && !s.woke_off);
    stopped_whole();

    /* 13, 14: a stop whose wake never ran is no reason to skip the next sleep's stop */
    reset();
    check_ok();
    hv_s2r_ans_stop(&s, &io);
    recv_on = true;
    control |= HV_S2R_ANS_CPU_CONTROL_RUN;
    down_at = NEVER;
    out_n = 0;
    run_clears = recv_offs = 0;
    check_ok();
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_OK && out_n == 2);
    stopped_whole();

    /* 14: nothing on the way back without a stop */
    reset();
    hv_s2r_ans_woke(&s, &io);
    assert(recv_ons == 0 && reads == 0);
    reset();
    check_ok();
    hv_s2r_ans_woke(&s, &io);
    assert(recv_ons == 0);

    /* 7: notifications echoed, the rest counted and dropped */
    reset();
    check_ok();
    post(100, MSG(HV_S2R_ANS_SYSLOG_LOG, 0x42), HV_S2R_ANS_EP_SYSLOG);
    post(120, MSG(HV_S2R_ANS_IOREPORT_NOTE1, 0x1), HV_S2R_ANS_EP_IOREPORT);
    post(130, MSG(HV_S2R_ANS_IOREPORT_NOTE2, 0x2), HV_S2R_ANS_EP_IOREPORT);
    post(140, 0x0200000000000123ull, 8);       /* OSLOG counter: no echo unless asked */
    post(150, 0x1234ull, 0x20);                /* an app endpoint: nobody's */
    post(160, MSG(0x4, 0x3), HV_S2R_ANS_EP_IOREPORT); /* a sample: not a notification */
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_OK);
    assert(sent(HV_S2R_ANS_EP_SYSLOG, 0) == 1 && sent(HV_S2R_ANS_EP_IOREPORT, 0) == 2);
    assert(sent(8, 0) == 0 && sent(0x20, 0) == 0);
    for (int i = 0; i < out_n; i++)
        if (out[i].ep == HV_S2R_ANS_EP_SYSLOG)
            assert(out[i].m == MSG(HV_S2R_ANS_SYSLOG_LOG, 0x42)); /* echoed as it came */
    assert(s.echoed == 3 && s.other == 3 && s.seen == 8);
    stopped_whole();

    /* 7: with oslog_echo (Linux's T8142 default), an OSLOG counter is echoed as it came;
     * a buffer request on the same endpoint is not a counter */
    reset();
    io.oslog_echo = true;
    check_ok();
    post(100, 0x0200000000000123ull, HV_S2R_ANS_EP_OSLOG);
    post(110, 0x0100000000000456ull, HV_S2R_ANS_EP_OSLOG);
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_OK);
    assert(sent(HV_S2R_ANS_EP_OSLOG, 0) == 1);
    for (int i = 0; i < out_n; i++)
        if (out[i].ep == HV_S2R_ANS_EP_OSLOG)
            assert(out[i].m == 0x0200000000000123ull && out[i].at < out[sent_at(HV_S2R_ANS_IOP_PWR)].at);
    assert(s.echoed == 1 && s.other == 1);
    stopped_whole();

    /* 7, 8: an echo with no room waits its turn, in order, before the next request */
    reset();
    check_ok();
    post(10, MSG(HV_S2R_ANS_SYSLOG_LOG, 1), HV_S2R_ANS_EP_SYSLOG);
    post(10, MSG(HV_S2R_ANS_SYSLOG_LOG, 2), HV_S2R_ANS_EP_SYSLOG);
    ap_after = 50;
    full_from = 5; /* no room from just after the AP request until 200 us */
    full_until = 200;
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_OK && s.echoed == 2 && s.echoes_dropped == 0);
    assert(out[sent_at(HV_S2R_ANS_IOP_PWR)].at >= 200);
    {
        int a = -1, b = -1, iop = sent_at(HV_S2R_ANS_IOP_PWR);
        for (int i = 0; i < out_n; i++)
            if (out[i].ep == HV_S2R_ANS_EP_SYSLOG) {
                if (out[i].m == MSG(HV_S2R_ANS_SYSLOG_LOG, 1)) a = i;
                if (out[i].m == MSG(HV_S2R_ANS_SYSLOG_LOG, 2)) b = i;
            }
        assert(a >= 0 && b > a && iop > b);
    }

    /* 8: more echoes than fit, while there is no room: counted, the rest still runs */
    reset();
    check_ok();
    full_until = 5000;
    for (int i = 0; i < HV_S2R_ANS_ECHOES + 4; i++)
        post(0, MSG(HV_S2R_ANS_SYSLOG_LOG, i), HV_S2R_ANS_EP_SYSLOG);
    hv_s2r_ans_stop(&s, &io);
    assert(s.echoes_dropped == 4 && s.echoed == HV_S2R_ANS_ECHOES);
    assert(s.stop_error == HV_S2R_ANS_STOP_OK);
    stopped_whole();

    /* 8: no room for the AP request: bounded, nothing more sent, the end still runs */
    reset();
    check_ok();
    full_always = true;
    post(20, MSG(HV_S2R_ANS_SYSLOG_LOG, 9), HV_S2R_ANS_EP_SYSLOG);
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_AP_ROOM && out_n == 0);
    assert(s.echoes_dropped == 1 && s.echoed == 0 && s.echoes == 0); /* 8: owed at the end */
    assert(now >= HV_S2R_ANS_ROOM_US && now < HV_S2R_ANS_ROOM_US + 1000);
    stopped_whole();

    /* 8: no AP acknowledgment: no IOP request, the end still runs */
    reset();
    check_ok();
    ap_after = NEVER;
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_AP_ACK);
    assert(sent(HV_S2R_ANS_EP_MGMT, HV_S2R_ANS_IOP_PWR) == 0);
    assert(now >= HV_S2R_ANS_ACK_US && now < HV_S2R_ANS_ACK_US + 1000);
    stopped_whole();

    /* 9: an AP acknowledgment of another state is not the idle */
    reset();
    check_ok();
    ap_state = 0x20;
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_AP_ACK && s.ap_state == 0x20);
    stopped_whole();

    /* 8: no IOP acknowledgment */
    reset();
    check_ok();
    iop_after = NEVER;
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_IOP_ACK);
    stopped_whole();

    /* 9: an IOP acknowledgment from before the request does not count */
    reset();
    check_ok();
    post(10, MSG(HV_S2R_ANS_IOP_PWR_ACK, HV_S2R_ANS_PWR_IDLE), HV_S2R_ANS_EP_MGMT);
    iop_after = NEVER;
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_IOP_ACK);
    stopped_whole();

    /* 9: acknowledged with another state */
    reset();
    check_ok();
    iop_state = 0x20;
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_IOP_STATE && s.iop_state == 0x20);
    stopped_whole();

    /* 10: idle acknowledged, never stopped */
    reset();
    check_ok();
    down_after = NEVER;
    hv_s2r_ans_stop(&s, &io);
    assert(s.stop_error == HV_S2R_ANS_STOP_NOT_DOWN);
    stopped_whole();

    /* 12: a fault during the stop is noted; the rest still runs */
    reset();
    check_ok();
    fault_cpu = true;
    hv_s2r_ans_stop(&s, &io);
    assert(s.faulted);
    stopped_whole();

    /* every wait is bounded, whatever the script: worst case well inside the 5 s watchdog */
    reset();
    check_ok();
    full_until = HV_S2R_ANS_ROOM_US - 10;
    iop_after = NEVER;
    hv_s2r_ans_stop(&s, &io);
    assert(now < HV_S2R_ANS_ROOM_US * 2 + HV_S2R_ANS_ACK_US * 2 + HV_S2R_ANS_DOWN_US + 10000);
    stopped_whole();

    printf("ok\n");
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
    tmp = tmp_path_factory.mktemp("s2r_ans")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_ans.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_ans_across_a_sleep(output):
    assert output.strip().endswith("ok")


def test_caller_order():
    """The check twice (read-only block, then right before the SEP is told), the stop after the
    SEP and before the PCIe block goes down, the wake after the PCIe block is back."""
    down = _body(_code("hv_s2r_soc.c"), "static u64 s2r_soc_down(void *arg)")
    first = down.index("hv_s2r_soc_ans_check(")
    assert first < down.index("s2r_soc_clean(s)") < down.index("hv_s2r_cpu_boot_arm()")
    second = down.index("hv_s2r_soc_ans_check(", first + 1)
    assert down.index("hv_s2r_aic_save(") < second < down.index("hv_sep_soc_stop(")
    stop = down.index("soc_ans_stop(s)")
    assert down.index("hv_sep_soc_stop(") < stop < down.index("hv_s2r_t8142_pcie_down(")
    assert stop < down.index("hv_s2r_smc_stop(")
    up = _body(_code("hv_s2r_soc.c"), "static void s2r_soc_up(void *arg)")
    assert up.index("hv_s2r_t8142_pcie_up(") < up.index("soc_ans_woke(s)")
    # a refusal of the second check undoes what the first part armed
    tail = down[second:down.index("hv_sep_soc_stop(")]
    assert "hv_s2r_aic_restore(" in tail and "hv_s2r_t8142_finish(" in tail
    assert "HV_S2R_SOC_ANS" in tail


def test_caller_refuses_without_ans():
    """1: no ANS window found at init keeps winsleep=5 off; the check runs unconditionally."""
    code = _code("hv_s2r_soc.c")
    init = _body(code, "void hv_s2r_soc_init(void)")
    assert "soc_ans_init()" in init
    chk = _body(code, "static bool hv_s2r_soc_ans_check(")
    assert "hv_s2r_ans_check(" in chk and "soc_ans_have" in chk
    assert "hv_s2r_ans_stop(" in _body(code, "static void soc_ans_stop(")
    assert "hv_s2r_ans_woke(" in _body(code, "static void soc_ans_woke(")
    # every touch of its registers under the fault guard
    for f in ("static bool hv_s2r_soc_ans_check(", "static void soc_ans_stop(",
              "static void soc_ans_woke("):
        assert "exc_guard = GUARD_MARK | GUARD_SILENT" in _body(code, f)
    assert "HV_S2R_SOC_ANS" in _body(code, "static bool soc_backs_off(")
