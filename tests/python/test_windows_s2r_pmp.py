# SPDX-License-Identifier: MIT
"""The PMP across a sleep of the SoC (src/hv/windows/hv_s2r_pmp.h), simulated.

Behind the module is a model PMP: its CPU registers, its power, and a mailbox with a queue in time.
It answers the idle requests as a script says, and after RUN is set again it plays a warm restart:
HELLO, a two-part endpoint map, its IOP power acknowledgment, then the AP's, each only once the
host's answer to the step before has come.  The model stops the test where the hardware would hang
or lose something: a register read with the domain off, a send with no room.  The cases follow the
list of failures in the header.  Nothing here touches hardware.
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
#include "hv_s2r_pmp.h"

#define NEVER 0xffffffffu
#define RUN   HV_S2R_ANS_CPU_CONTROL_RUN
#define MSG(t, s) (((uint64_t)(t) << HV_S2R_ANS_TYPE_SHIFT) | (uint64_t)(s))
#define EPMAP0 (MSG(HV_S2R_PMP_EPMAP, 0) | 0x0000051dULL)          /* base 0, more to come */
#define EPMAP1 (MSG(HV_S2R_PMP_EPMAP, 1ULL << 32) | HV_S2R_PMP_EPMAP_LAST | 0x1ULL) /* last */

static uint32_t control, now;
static bool powered, fault_any, fault_sig, recv_on, full_always, dapf_ok;
static uint64_t dart_now, sram_now;
static struct { uint32_t at; uint64_t m; uint32_t ep; } in[128];
static int in_n, in_at;
static struct { uint64_t m; uint32_t ep; uint32_t at; } out[128];
static int out_n;
static int reads, run_sets, run_clears, recv_offs, recv_ons, dapfs, handled, sig_reads;
/* the idle script */
static uint32_t ap_after, iop_after;
/* the warm restart's script: each step's delay after the host's answer, NEVER to stop there */
static uint32_t hello_after, map_after, iop_on_after, ap_on_after;
static uint32_t hello_min, hello_max, ap_on_state;
static bool crash_on_boot, chatty_boot, early_iop, crash_on_req;
static bool booting;
/* the table: entries 0..31 as read, what was written to it, and how the firmware takes it */
static uint64_t table[32];
static struct { uint32_t entry; uint64_t v; uint32_t at; } asked[64];
static int asked_n, table_reads;
static uint32_t takes_after, taken_at; /* NEVER: it does not acknowledge */
static bool holds;                     /* firmware that is asked for does not answer an idle */
#define STATUS_ENT 1
#define REQ  3
#define ACK  4
#define PERF 8
#define DEVICES 0x1ffffc00ULL
static uint32_t status_after, status_at;
static uint64_t wake_off_mask;
static uint32_t wake_off_perf_mask;
static void post(uint32_t at, uint64_t m, uint32_t ep);

static uint64_t m_wake_off_devices(void *ctx, uint32_t *perf_skip_mask)
{
    (void)ctx;
    if (perf_skip_mask)
        *perf_skip_mask = wake_off_perf_mask;
    return wake_off_mask;
}

static uint64_t m_table_read(void *ctx, uint32_t entry)
{
    (void)ctx;
    assert(powered && entry < 32);
    table_reads++;
    if (entry == STATUS_ENT && status_at != NEVER && now >= status_at)
        table[STATUS_ENT] = 1;
    if (entry == ACK && taken_at != NEVER && now >= taken_at)
        table[ACK] = table[REQ];
    return table[entry];
}

static void m_table_write(void *ctx, uint32_t entry, uint64_t v)
{
    (void)ctx;
    assert(powered && entry < 32 && entry != ACK && asked_n < 64);
    asked[asked_n].entry = entry;
    asked[asked_n].v = v;
    asked[asked_n++].at = now;
    table[entry] = v;
    if (entry == REQ) {
        taken_at = takes_after == NEVER ? NEVER : now + takes_after;
        if (crash_on_req)
            post(now + 200, 0x0010100020000000ULL, HV_S2R_PMP_EP_CRASHLOG);
    }
}

static void post(uint32_t at, uint64_t m, uint32_t ep)
{
    assert(in_n < 128);
    in[in_n].at = at;
    in[in_n].m = m;
    in[in_n].ep = ep;
    in_n++;
}

static bool m_powered(void *ctx) { (void)ctx; return powered; }

static uint32_t m_cpu_r32(void *ctx, uint32_t off)
{
    (void)ctx;
    assert(powered); /* hangs */
    reads++;
    return off == HV_S2R_ANS_CPU_CONTROL ? control : 0; /* never DOWN, as on T8142 */
}

static void m_cpu_w32(void *ctx, uint32_t off, uint32_t val)
{
    (void)ctx;
    assert(powered);
    assert(off == HV_S2R_ANS_CPU_CONTROL);
    if (!(val & RUN))
        run_clears++;
    if ((val & RUN) && !(control & RUN)) {
        run_sets++;
        /* a warm restart: the firmware starts only with the receive side on */
        assert(recv_on);
        booting = true;
        if (hello_after != NEVER)
            post(now + hello_after, MSG(HV_S2R_PMP_HELLO, (hello_max << 16) | hello_min), 0);
        if (crash_on_boot)
            post(now + 50, 0x0010000000000001ULL, HV_S2R_PMP_EP_CRASHLOG);
        if (chatty_boot) {
            post(now + 20, MSG(5, 3), HV_S2R_ANS_EP_SYSLOG);
            post(now + 30, 0x0036000000000000ULL, 0x20);
        }
        if (early_iop)
            post(now + 40, MSG(HV_S2R_ANS_IOP_PWR_ACK, HV_S2R_PMP_PWR_ON), 0);
    }
    control = val;
}

static bool m_can_send(void *ctx) { (void)ctx; assert(powered); return !full_always; }

static bool m_can_recv(void *ctx)
{
    (void)ctx;
    assert(powered);
    return recv_on && in_at < in_n && in[in_at].at <= now;
}

static bool m_send(void *ctx, uint64_t m, uint32_t ep)
{
    uint32_t type = HV_S2R_ANS_TYPE(m);

    (void)ctx;
    assert(powered);
    assert(m_can_send(ctx));
    assert(out_n < 128);
    out[out_n].m = m;
    out[out_n].ep = ep;
    out[out_n].at = now;
    out_n++;
    if (ep != 0)
        return true;
    if (!booting) {
        if (type == HV_S2R_ANS_AP_PWR && ap_after != NEVER && !(holds && (table[ACK] & DEVICES)))
            post(now + ap_after, MSG(HV_S2R_ANS_AP_PWR, HV_S2R_ANS_PWR_IDLE), 0);
        if (type == HV_S2R_ANS_IOP_PWR && iop_after != NEVER)
            post(now + iop_after, MSG(HV_S2R_ANS_IOP_PWR_ACK, HV_S2R_ANS_PWR_IDLE), 0);
        return true;
    }
    if (type == HV_S2R_PMP_HELLO_ACK && map_after != NEVER)
        post(now + map_after, EPMAP0, 0);
    if (type == HV_S2R_PMP_EPMAP && !(m & HV_S2R_PMP_EPMAP_LAST))
        post(now + 10, EPMAP1, 0);
    if (type == HV_S2R_PMP_EPMAP && (m & HV_S2R_PMP_EPMAP_LAST) && iop_on_after != NEVER &&
        !early_iop)
        post(now + iop_on_after, MSG(HV_S2R_ANS_IOP_PWR_ACK, HV_S2R_PMP_PWR_ON), 0);
    if (type == HV_S2R_ANS_AP_PWR && ap_on_after != NEVER) {
        post(now + ap_on_after, MSG(HV_S2R_ANS_AP_PWR, ap_on_state), 0);
        if (status_after != NEVER)
            status_at = now + ap_on_after + status_after;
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

static uint64_t m_dart_sig(void *ctx) { (void)ctx; assert(powered); sig_reads++; if (fault_sig) fault_any = true; return dart_now; }
static uint64_t m_sram_sig(void *ctx) { (void)ctx; assert(powered); sig_reads++; return sram_now; }
static bool m_dapf(void *ctx) { (void)ctx; assert(powered); dapfs++; return dapf_ok; }
static bool m_handle(void *ctx, uint64_t m, uint32_t ep)
{
    (void)ctx;
    (void)m;
    handled++;
    return ep != HV_S2R_PMP_EP_CRASHLOG;
}

static const struct hv_s2r_ans_io rio = {
    .powered = m_powered,
    .cpu_r32 = m_cpu_r32,
    .cpu_w32 = m_cpu_w32,
    .can_send = m_can_send,
    .can_recv = m_can_recv,
    .send = m_send,
    .recv = m_recv,
    .recv_enable = m_recv_enable,
    .faulted = m_faulted,
    .delay_us = m_delay,
    .oslog_echo = true,
};

static const struct hv_s2r_pmp_io io = {
    .rtkit = &rio,
    .dart_sig = m_dart_sig,
    .sram_sig = m_sram_sig,
    .dapf_replay = m_dapf,
    .handle = m_handle,
};

static const struct hv_s2r_pmp_requests requests = {
    .read = m_table_read,
    .write = m_table_write,
    .request = REQ,
    .ack = ACK,
    .perf = PERF,
    .perf_n = 4,
    .devices = DEVICES,
};

static const struct hv_s2r_pmp_io io_requests = {
    .rtkit = &rio,
    .dart_sig = m_dart_sig,
    .sram_sig = m_sram_sig,
    .dapf_replay = m_dapf,
    .handle = m_handle,
    .requests = &requests,
};

static const struct hv_s2r_pmp_requests requests_v2 = {
    .read = m_table_read,
    .write = m_table_write,
    .request = REQ,
    .ack = ACK,
    .perf = PERF,
    .perf_n = 4,
    .devices = DEVICES,
    .status = STATUS_ENT,
    .wake_off_devices = m_wake_off_devices,
};

static const struct hv_s2r_pmp_io io_requests_v2 = {
    .rtkit = &rio,
    .dart_sig = m_dart_sig,
    .sram_sig = m_sram_sig,
    .dapf_replay = m_dapf,
    .handle = m_handle,
    .requests = &requests_v2,
};

static struct hv_s2r_pmp s;

/* aura's running session, the mailbox quiet */
static void reset(void)
{
    memset(&s, 0, sizeof(s));
    control = RUN | 0x1;
    powered = recv_on = dapf_ok = true;
    fault_any = fault_sig = full_always = false;
    dart_now = 0x1111;
    sram_now = 0x2222;
    now = 0;
    in_n = in_at = out_n = 0;
    reads = run_sets = run_clears = recv_offs = recv_ons = dapfs = handled = sig_reads = 0;
    ap_after = 300;
    iop_after = 500;
    hello_after = 100;
    map_after = 50;
    iop_on_after = 200;
    ap_on_after = 30;
    hello_min = 11;
    hello_max = 12;
    ap_on_state = HV_S2R_PMP_PWR_ON;
    crash_on_boot = chatty_boot = early_iop = crash_on_req = booting = false;
    memset(table, 0, sizeof(table));
    asked_n = table_reads = 0;
    takes_after = 200;
    taken_at = NEVER;
    status_after = NEVER;
    status_at = NEVER;
    wake_off_mask = 0;
    wake_off_perf_mask = 0;
    holds = false;
}

static int find(uint32_t ep, uint32_t type, int from)
{
    for (int i = from; i < out_n; i++)
        if (out[i].ep == ep && (ep != 0 || HV_S2R_ANS_TYPE(out[i].m) == type))
            return i;
    return -1;
}

static void checked_twice(void)
{
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_OK);
    assert(s.sigs && s.dart_sig == 0x1111 && s.sram_sig == 0x2222 && s.rtkit.checked);
    assert(hv_s2r_pmp_check(&s, &io, true, false, false) == HV_S2R_PMP_OK);
    assert(out_n == 0 && run_clears == 0 && recv_offs == 0); /* reads only */
}

static void stopped(void)
{
    hv_s2r_pmp_stop(&s, &io);
    assert(s.rtkit.stopped);
    assert(recv_offs == 1 && !recv_on && run_clears == 2 && !(control & RUN));
    /* the idle pair went out; T8142's PMP never reads DOWN: noted, not fatal */
    assert(find(0, HV_S2R_ANS_AP_PWR, 0) == 0 && find(0, HV_S2R_ANS_IOP_PWR, 0) == 1);
    assert(s.rtkit.stop_error == HV_S2R_ANS_STOP_NOT_DOWN);
    out_n = 0;
    run_clears = recv_offs = 0;
}

static void gave_up(enum hv_s2r_pmp_wake why)
{
    assert(hv_s2r_pmp_woke(&s, &io) == why && s.wake == why);
    assert(!recv_on && run_clears == 2 && !(control & RUN)); /* 12: the end of a stop again */
    assert(!s.rtkit.stopped);
}

static void gave_up_before_start(enum hv_s2r_pmp_wake why)
{
    assert(hv_s2r_pmp_woke(&s, &io) == why && s.wake == why);
    assert(run_sets == 0 && run_clears == 0 && recv_ons == 0 && recv_offs == 0);
    assert(!s.rtkit.stopped);
}

/* as Windows leaves it: the SSD, three displays and the GPU, one bit that is no device's, and
 * two performance words of four */
#define STANDING 0x10039000ULL
#define OTHER    0x1ULL
static void standing(void)
{
    reset();
    table[REQ] = STANDING | OTHER;
    table[ACK] = STANDING | OTHER | 0x2;
    table[PERF] = HV_S2R_PMP_PERF_VALID | 5;
    table[PERF + 1] = 5; /* not valid */
    table[PERF + 3] = HV_S2R_PMP_PERF_VALID | 7;
}

/* 19: the word first, then the valid performance words, and nothing else */
static void asked_back(void)
{
    assert(asked_n == 3);
    assert(asked[0].entry == REQ && asked[0].v == (STANDING | OTHER));
    assert(asked[1].entry == PERF && asked[1].v == (HV_S2R_PMP_PERF_VALID | 5));
    assert(asked[2].entry == PERF + 3 && asked[2].v == (HV_S2R_PMP_PERF_VALID | 7));
    assert(!s.withdrawn);
}

static void stopped_with_requests(void)
{
    assert(hv_s2r_pmp_check(&s, &io_requests, true, false, true) == HV_S2R_PMP_OK);
    assert(hv_s2r_pmp_check(&s, &io_requests, true, false, false) == HV_S2R_PMP_OK);
    assert(!table_reads && !asked_n); /* only once checks pass */
    hv_s2r_pmp_stop(&s, &io_requests);
    assert(s.rtkit.stopped && s.withdrawn && s.request == (STANDING | OTHER));
    /* active DVFS floors drop to level 0 before PS-REQ is cleared */
    assert(asked_n == 3);
    assert(asked[0].entry == PERF && asked[0].v == HV_S2R_PMP_PERF_VALID);
    assert(asked[1].entry == PERF + 3 && asked[1].v == HV_S2R_PMP_PERF_VALID);
    assert(asked[2].entry == REQ && asked[2].v == OTHER);
    asked_n = 0;
    out_n = 0;
    run_clears = recv_offs = 0;
    /* the sleep loses it */
    memset(table, 0, sizeof(table));
    taken_at = NEVER;
}

static void the_requests(void)
{
    /* 17: without the withdrawal such firmware does not answer the idle request */
    standing();
    holds = true;
    checked_twice();
    hv_s2r_pmp_stop(&s, &io);
    assert(s.rtkit.stop_error == HV_S2R_ANS_STOP_AP_ACK && !asked_n && !s.withdrawn);
    /* with it, it does, and it is asked for idle only after it took the withdrawal */
    standing();
    holds = true;
    stopped_with_requests();
    assert(s.rtkit.stop_error == HV_S2R_ANS_STOP_NOT_DOWN);
    assert(s.down_us >= 200 && s.down_us < 1000 && !(s.ack_down & DEVICES));
    /* 19 */
    assert(hv_s2r_pmp_woke(&s, &io_requests) == HV_S2R_PMP_WOKE);
    asked_back();
    assert(asked[0].at >= out[3].at); /* after the firmware is told that the AP is back */
    assert(s.up_us >= 200 && s.up_us < 1000 && (s.ack_up & STANDING) == STANDING);
    /* once is enough */
    assert(hv_s2r_pmp_woke(&s, &io_requests) == HV_S2R_PMP_WAKE_NOT_STOPPED && asked_n == 3);

    /* 18: never taken in: bounded, and the stop goes on */
    standing();
    takes_after = NEVER;
    stopped_with_requests();
    assert(s.down_us == HV_S2R_PMP_ACK_DOWN_US && (s.ack_down & STANDING) == STANDING);
    assert(s.rtkit.stop_error == HV_S2R_ANS_STOP_NOT_DOWN);
    /* 19: nor when it is asked for again: bounded, and still a wake */
    assert(hv_s2r_pmp_woke(&s, &io_requests) == HV_S2R_PMP_WOKE);
    asked_back();
    assert(s.up_us == HV_S2R_PMP_ACK_UP_US);

    /* 19: a PMP that is given up gets them back too, with no wait */
    standing();
    stopped_with_requests();
    hello_after = NEVER;
    assert(hv_s2r_pmp_woke(&s, &io_requests) == HV_S2R_PMP_WAKE_TIMEOUT);
    asked_back();
    assert(!s.up_us);
    /* not behind a domain that is off (the model stops the test there), nor after a fault */
    standing();
    stopped_with_requests();
    powered = false;
    assert(hv_s2r_pmp_woke(&s, &io_requests) == HV_S2R_PMP_WAKE_OFF && !asked_n && !s.withdrawn);
    standing();
    stopped_with_requests();
    fault_any = true;
    assert(hv_s2r_pmp_woke(&s, &io_requests) == HV_S2R_PMP_WAKE_FAULT && !asked_n && !s.withdrawn);

    /* nothing stands: nothing is written before the stop, and nothing is waited for */
    reset();
    table[REQ] = OTHER;
    checked_twice();
    hv_s2r_pmp_stop(&s, &io_requests);
    assert(!asked_n && !s.down_us && s.rtkit.stopped);

    /* 20: the table faults: not written, now or later */
    standing();
    checked_twice();
    fault_any = true;
    hv_s2r_pmp_stop(&s, &io_requests);
    assert(!asked_n && !s.withdrawn);

    /* a stop that was not allowed, and a PMP given up earlier: the table is not touched */
    standing();
    hv_s2r_pmp_stop(&s, &io_requests);
    assert(!table_reads && !asked_n && !s.withdrawn);
    standing();
    assert(hv_s2r_pmp_check(&s, &io_requests, false, true, true) == HV_S2R_PMP_GIVEN_UP);
    hv_s2r_pmp_stop(&s, &io_requests);
    assert(hv_s2r_pmp_woke(&s, &io_requests) == HV_S2R_PMP_WAKE_NOT_STOPPED);
    assert(!table_reads && !asked_n && !s.withdrawn);

    /* split withdraw before dispext/GPU power down, then rollback restore on refusal */
    standing();
    holds = true;
    assert(hv_s2r_pmp_check(&s, &io_requests, true, false, true) == HV_S2R_PMP_OK);
    assert(hv_s2r_pmp_check(&s, &io_requests, true, false, false) == HV_S2R_PMP_OK);
    hv_s2r_pmp_withdraw(&s, &io_requests);
    assert(s.withdrawn && asked_n == 3 && asked[2].entry == REQ && asked[2].v == OTHER);
    assert(s.down_us >= 200 && !(s.ack_down & DEVICES));
    asked_n = 0;
    hv_s2r_pmp_restore_requests(&s, &io_requests, true);
    asked_back();
    assert(s.up_us >= 200 && (s.ack_up & STANDING) == STANDING);

    /* split withdraw followed by stop does not re-withdraw or clobber saved requests */
    standing();
    holds = true;
    assert(hv_s2r_pmp_check(&s, &io_requests, true, false, true) == HV_S2R_PMP_OK);
    assert(hv_s2r_pmp_check(&s, &io_requests, true, false, false) == HV_S2R_PMP_OK);
    hv_s2r_pmp_withdraw(&s, &io_requests);
    assert(asked_n == 3 && s.withdrawn);
    asked_n = 0;
    hv_s2r_pmp_stop(&s, &io_requests);
    assert(asked_n == 0 && s.withdrawn && s.rtkit.stopped);
    assert(s.rtkit.stop_error == HV_S2R_ANS_STOP_NOT_DOWN);
    memset(table, 0, sizeof(table));
    taken_at = NEVER;
    out_n = 0;
    run_clears = recv_offs = 0;
    assert(hv_s2r_pmp_woke(&s, &io_requests) == HV_S2R_PMP_WOKE);
    asked_back();
    assert((s.ack_up & STANDING) == STANDING);

    /* wake waits for PMP-STATUS, skips powered-off devices & their DVFS, writes DVFS after PS-ACK */
    standing();
    holds = true;
    status_after = 300;
    wake_off_mask = 0x9000ULL;
    wake_off_perf_mask = (1u << 3);
    assert(hv_s2r_pmp_check(&s, &io_requests_v2, true, false, true) == HV_S2R_PMP_OK);
    assert(hv_s2r_pmp_check(&s, &io_requests_v2, true, false, false) == HV_S2R_PMP_OK);
    hv_s2r_pmp_stop(&s, &io_requests_v2);
    asked_n = 0;
    out_n = 0;
    run_clears = recv_offs = 0;
    memset(table, 0, sizeof(table));
    taken_at = NEVER;
    assert(hv_s2r_pmp_woke(&s, &io_requests_v2) == HV_S2R_PMP_WOKE);
    assert(s.status_wake == 1 && s.status_us >= 300 && s.status_us < 1000);
    assert(s.restored_request == ((STANDING | OTHER) & ~0x9000ULL));
    assert(asked_n == 2);
    assert(asked[0].entry == REQ && asked[0].v == s.restored_request);
    assert(asked[1].entry == PERF && asked[1].v == (HV_S2R_PMP_PERF_VALID | 5));
    assert(asked[1].at >= asked[0].at + takes_after);
    assert(!s.restore_crashed);

    /* EP 1 crashlog arriving during PS-ACK restore aborts early and gives up PMP */
    standing();
    holds = true;
    status_after = 50;
    takes_after = NEVER;
    assert(hv_s2r_pmp_check(&s, &io_requests_v2, true, false, true) == HV_S2R_PMP_OK);
    assert(hv_s2r_pmp_check(&s, &io_requests_v2, true, false, false) == HV_S2R_PMP_OK);
    hv_s2r_pmp_stop(&s, &io_requests_v2);
    asked_n = 0;
    out_n = 0;
    run_clears = recv_offs = 0;
    memset(table, 0, sizeof(table));
    taken_at = NEVER;
    crash_on_req = true;
    assert(hv_s2r_pmp_woke(&s, &io_requests_v2) == HV_S2R_PMP_WAKE_CRASHED);
    assert(s.restore_crashed && s.up_us >= 200 && s.up_us < 2000);
    assert(!recv_on && !(control & RUN));
}

int main(void)
{
    the_requests();

    /* 1 */
    reset();
    assert(hv_s2r_pmp_check(&s, &io, false, false, true) == HV_S2R_PMP_NOT_OWNED);
    assert(!s.rtkit.checked && reads == 0 && !s.sigs);

    /* 2: given up: passes, nothing read, the stop and the wake do nothing */
    reset();
    powered = false; /* not even its domain is read */
    assert(hv_s2r_pmp_check(&s, &io, false, true, true) == HV_S2R_PMP_GIVEN_UP);
    hv_s2r_pmp_stop(&s, &io);
    assert(out_n == 0 && !s.rtkit.stopped);
    assert(hv_s2r_pmp_woke(&s, &io) == HV_S2R_PMP_WAKE_NOT_STOPPED);
    assert(reads == 0 && run_sets == 0);

    /* 3 */
    reset();
    powered = false;
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_OFF && reads == 0);

    /* 4 */
    reset();
    control &= ~RUN;
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_NOT_RUNNING);
    assert(!s.rtkit.checked);

    /* 5: notifications are answered, the other system endpoints' go to the caller */
    reset();
    post(0, MSG(HV_S2R_ANS_SYSLOG_LOG, 1), HV_S2R_ANS_EP_SYSLOG);
    post(0, MSG(0, 1), 0xd);
    post(0, MSG(HV_S2R_ANS_SYSLOG_LOG, 2), HV_S2R_ANS_EP_SYSLOG);
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_OK);
    assert(in_at == 3 && out_n == 2 && handled == 1);
    /* ... but not what the caller does not take, management's, or the guest driver's own */
    reset();
    post(0, MSG(0, 1), HV_S2R_PMP_EP_CRASHLOG);
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_BUSY && handled == 1);
    reset();
    post(0, MSG(HV_S2R_PMP_HELLO, 0), HV_S2R_ANS_EP_MGMT);
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_BUSY && handled == 0);
    reset();
    post(0, 5, HV_S2R_PMP_EP_APP);
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_BUSY && handled == 0);
    assert(s.rtkit.other_msg == 5 && s.rtkit.other_ep == HV_S2R_PMP_EP_APP);
    /* no room */
    reset();
    full_always = true;
    post(0, MSG(HV_S2R_ANS_SYSLOG_LOG, 1), HV_S2R_ANS_EP_SYSLOG);
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_BUSY && in_at == 0);

    /* 6 */
    reset();
    fault_any = true;
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_FAULT);
    reset();
    fault_sig = true;
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_FAULT && !s.sigs);

    /* a refusal at the second check takes the OK back; no stop follows */
    reset();
    assert(hv_s2r_pmp_check(&s, &io, true, false, true) == HV_S2R_PMP_OK);
    post(0, 5, HV_S2R_PMP_EP_APP);
    assert(hv_s2r_pmp_check(&s, &io, true, false, false) == HV_S2R_PMP_BUSY);
    hv_s2r_pmp_stop(&s, &io);
    assert(out_n == 0 && !s.rtkit.stopped && s.rtkit.stop_error == HV_S2R_ANS_STOP_NOT_CHECKED);
    /* a second check with no first one has nothing to compare the wake to */
    reset();
    assert(hv_s2r_pmp_check(&s, &io, true, false, false) == HV_S2R_PMP_NOT_OWNED);

    /* the whole way: stop, then a warm restart in Linux's order */
    reset();
    checked_twice();
    stopped();
    assert(hv_s2r_pmp_woke(&s, &io) == HV_S2R_PMP_WOKE && s.wake == HV_S2R_PMP_WOKE);
    assert(dapfs == 1 && run_sets == 1 && recv_ons == 1 && recv_on && (control & RUN));
    assert(control & 0x1); /* other bits kept */
    {
        int hello = find(0, HV_S2R_PMP_HELLO_ACK, 0);
        int map0 = find(0, HV_S2R_PMP_EPMAP, 0);
        int map1 = find(0, HV_S2R_PMP_EPMAP, map0 + 1);
        int ap = find(0, HV_S2R_ANS_AP_PWR, 0);
        assert(hello == 0 && map0 == 1 && map1 == 2 && ap == 3 && out_n == 4);
        assert(out[hello].m == MSG(HV_S2R_PMP_HELLO_ACK, (12u << 16) | 12u));
        /* the map echoed, bit 1 added before the last part, no endpoint started */
        assert(out[map0].m == (MSG(HV_S2R_PMP_EPMAP, 0) | HV_S2R_PMP_EPMAP_MORE | 0x51f));
        assert(out[map1].m == (MSG(HV_S2R_PMP_EPMAP, 1ULL << 32) | HV_S2R_PMP_EPMAP_LAST | 0x1));
        assert(find(0, 0x5, 0) < 0);  /* no START_EP */
        assert(find(0, HV_S2R_ANS_IOP_PWR, 0) < 0); /* no IOP INIT: that is the cold boot's */
        assert(out[ap].m == MSG(HV_S2R_ANS_AP_PWR, HV_S2R_PMP_PWR_ON));
    }
    assert(s.hello && s.version == 12 && s.epmap_parts == 2 && s.iop_state == HV_S2R_PMP_PWR_ON);
    assert(s.ap_state == HV_S2R_PMP_PWR_ON && !s.sigs && !s.rtkit.stopped);
    assert(s.wake_us < 1000);
    /* and the next sleep stops it again */
    out_n = 0;
    booting = false;
    in_n = in_at = 0;
    run_clears = recv_offs = 0;
    checked_twice();
    stopped();

    /* 7: notifications and OSLOG counters during the idle are echoed */
    reset();
    checked_twice();
    post(100, 0x0200000000000077ULL, HV_S2R_ANS_EP_OSLOG);
    post(110, MSG(5, 2), HV_S2R_ANS_EP_SYSLOG);
    hv_s2r_pmp_stop(&s, &io);
    assert(s.rtkit.echoed == 2 && find(HV_S2R_ANS_EP_OSLOG, 0, 0) >= 0);

    /* 8: nothing stopped, nothing touched */
    reset();
    assert(hv_s2r_pmp_woke(&s, &io) == HV_S2R_PMP_WAKE_NOT_STOPPED);
    assert(reads == 0 && dapfs == 0 && run_sets == 0);

    /* 9: the domain reads off at the wake */
    reset();
    checked_twice();
    stopped();
    powered = false;
    assert(hv_s2r_pmp_woke(&s, &io) == HV_S2R_PMP_WAKE_OFF);
    assert(dapfs == 0 && run_sets == 0 && s.rtkit.woke_off && !s.rtkit.stopped);

    /* 10 */
    reset();
    checked_twice();
    stopped();
    dapf_ok = false;
    gave_up_before_start(HV_S2R_PMP_WAKE_DAPF);

    /* 11: tables or record not as they were: not started */
    reset();
    checked_twice();
    stopped();
    dart_now = 0x9999;
    gave_up_before_start(HV_S2R_PMP_WAKE_DART);
    reset();
    checked_twice();
    stopped();
    sram_now = 0x9999;
    gave_up_before_start(HV_S2R_PMP_WAKE_SRAM);
    reset();
    checked_twice();
    stopped();
    fault_any = true;
    gave_up_before_start(HV_S2R_PMP_WAKE_FAULT);

    /* 12: no HELLO: bounded by the one deadline */
    reset();
    checked_twice();
    stopped();
    hello_after = NEVER;
    gave_up(HV_S2R_PMP_WAKE_TIMEOUT);
    assert(run_sets == 1 && s.wake_us >= HV_S2R_PMP_WAKE_US && s.wake_us < HV_S2R_PMP_WAKE_US + 100);
    /* no map, no IOP acknowledgment, no AP acknowledgment: each the same deadline */
    reset();
    checked_twice();
    stopped();
    map_after = NEVER;
    gave_up(HV_S2R_PMP_WAKE_TIMEOUT);
    assert(s.hello && !s.epmap_done);
    reset();
    checked_twice();
    stopped();
    iop_on_after = NEVER;
    gave_up(HV_S2R_PMP_WAKE_TIMEOUT);
    assert(s.epmap_done && !s.iop_acked && !s.ap_sent);
    reset();
    checked_twice();
    stopped();
    ap_on_after = NEVER;
    gave_up(HV_S2R_PMP_WAKE_TIMEOUT);
    assert(s.ap_sent);
    /* an AP state that is not ON is not the answer */
    reset();
    checked_twice();
    stopped();
    ap_on_state = HV_S2R_ANS_PWR_IDLE;
    gave_up(HV_S2R_PMP_WAKE_TIMEOUT);
    /* no version in common */
    reset();
    checked_twice();
    stopped();
    hello_min = 13;
    hello_max = 14;
    gave_up(HV_S2R_PMP_WAKE_HELLO);
    assert(find(0, HV_S2R_PMP_HELLO_ACK, 0) < 0);
    /* an older firmware's highest version is taken */
    reset();
    checked_twice();
    stopped();
    hello_min = 10;
    hello_max = 11;
    assert(hv_s2r_pmp_woke(&s, &io) == HV_S2R_PMP_WOKE && s.version == 11);
    /* a crash report */
    reset();
    checked_twice();
    stopped();
    crash_on_boot = true;
    gave_up(HV_S2R_PMP_WAKE_CRASHED);
    /* no room to answer */
    reset();
    checked_twice();
    stopped();
    full_always = true;
    gave_up(HV_S2R_PMP_WAKE_ROOM);
    assert(s.wake_us >= HV_S2R_PMP_WAKE_US);

    /* 13: the IOP's acknowledgment before the map is done: AP ON still only after the map */
    reset();
    checked_twice();
    stopped();
    early_iop = true;
    assert(hv_s2r_pmp_woke(&s, &io) == HV_S2R_PMP_WOKE);
    assert(find(0, HV_S2R_ANS_AP_PWR, 0) > find(0, HV_S2R_PMP_EPMAP, 2));
    /* an AP acknowledgment from before the request is not the answer */
    reset();
    checked_twice();
    stopped();
    post(0, MSG(HV_S2R_ANS_AP_PWR, HV_S2R_PMP_PWR_ON), 0);
    post(5000, MSG(5, 9), HV_S2R_ANS_EP_SYSLOG); /* something after AP ON is sent */
    recv_on = false;
    ap_on_after = NEVER;
    gave_up(HV_S2R_PMP_WAKE_TIMEOUT);
    assert(s.ap_sent && s.ap_state == 0);

    /* 14: other endpoints go to the handler, in the order they came */
    reset();
    checked_twice();
    stopped();
    chatty_boot = true;
    assert(hv_s2r_pmp_woke(&s, &io) == HV_S2R_PMP_WOKE);
    assert(handled == 2 && s.handled == 2);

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
    tmp = tmp_path_factory.mktemp("s2r_pmp")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_pmp.c"), str(WIN / "hv_s2r_ans.c"),
                    "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_pmp_across_a_sleep(output):
    assert output.strip().endswith("ok")


def _in_order(text, calls):
    at = 0
    for c in calls:
        i = text.find(c, at)
        assert i >= 0, (c, "missing or out of order")
        at = i + len(c)


def test_caller_order_in_the_sleep():
    """23 (hv_s2r_soc.h): checked with the SSD, again after its second look (undoing the AIC and
    the PMU), stopped after the SEP and before the ANS and the PS_PMP step, woken under WD2
    before finish(); a lost PMP never reaches the judge."""
    soc = _code("hv_s2r_soc.c")
    down = _body(soc, "static u64 s2r_soc_down(void *arg)")
    _in_order(down, ["hv_s2r_soc_ans_check(s)", "soc_pmp_check(s, true)", "s2r_soc_clean(",
                     "hv_s2r_aic_save(", "hv_s2r_soc_ans_check(s)", "soc_pmp_check(s, false)",
                     "hv_s2r_aic_restore(", "hv_s2r_t8142_finish(", "return 0",
                     "soc_pmp_withdraw(s)", "hv_s2r_t8142_dispext_down(",
                     "soc_pmp_restore_requests(s)", "hv_sep_soc_stop(",
                     "soc_pmp_restore_requests(s)", "soc_gpu_stop(s)", "soc_pmp_stop(s)",
                     "soc_ans_stop(s)", "hv_s2r_t8142_pmp_down(", "s2r_soc_clean_last(",
                     "hv_s2r_t8142_go("])
    assert down.count("soc_pmp_stop(") == 1
    # nothing between the PMP's stop and the commit can call the sleep off
    assert "return" not in down[down.index("soc_pmp_stop("):]
    up = _body(soc, "static void s2r_soc_up(void *arg)")
    _in_order(up, ["hv_s2r_t8142_dispext_back(", "soc_pmp_woke(s)", "hv_s2r_t8142_finish(",
                   "s->after = soc_mark()", "hv_s2r_clock_judge(", "timer_windows_offset",
                   "hv_s2r_soc_judge("])
    assert "a.pmp" not in up
    backs = _body(soc, "static bool soc_backs_off(enum hv_s2r_soc_verdict v)")
    assert "HV_S2R_SOC_PMP" in backs
    check = _body(soc, "static bool soc_pmp_check(struct s2r_soc *s, bool first)")
    assert re.search(r"r == HV_S2R_PMP_OK \|\| r == HV_S2R_PMP_GIVEN_UP", check)


def test_driver_holds_its_session_across_the_sleep():
    """Passive guest-owned PMP S2R in hv_s2r_soc.c (Windows ApplePmp.sys owns PMP)."""
    soc = _code("hv_s2r_soc.c")
    stop = _body(soc, "static void soc_pmp_stop(struct s2r_soc *s)")
    _in_order(stop, ["!s->pmp_guest_running", "GUARD_MARK", "hv_s2r_pmp_stop(&s->pmp, &soc_pmp_io)",
                     "exc_guard = saved"])
    woke = _body(soc, "static void soc_pmp_woke(struct s2r_soc *s)")
    _in_order(woke, ["!s->pmp_guest_running", "pmgr_adt_power_enable(SOC_PMP_DART_PATH)",
                     "pmgr_adt_power_enable(SOC_PMP_PATH)",
                     "hv_s2r_pmp_woke(&s->pmp, &soc_pmp_io)",
                     "w != HV_S2R_PMP_WOKE", "soc_pmp_given_up = true"])
    check = _body(soc, "static bool soc_pmp_check(struct s2r_soc *s, bool first)")
    _in_order(check, ["!soc_pmp_have || soc_pmp_given_up", "soc_pmp_powered",
                      "HV_S2R_ANS_CPU_CONTROL_RUN", "hv_s2r_pmp_check(&s->pmp, &soc_pmp_io"])
    sig = _body(soc, "static uint64_t soc_pmp_dart_sig(void *ctx)")
    assert "soc_pmp_sig_failures" in sig and "return 0" not in sig


def test_session_echoes_oslog_and_reuses_buffers():
    """Passive PMP wake handler echoes OSLOG and ACKs CoreAnalytics events, and rejects CRASHLOG."""
    soc = _code("hv_s2r_soc.c")
    h = _body(soc, "static bool soc_pmp_handle(void *ctx, uint64_t msg, uint32_t ep)")
    assert "HV_S2R_ANS_EP_OSLOG" in h
    assert "SOC_PMP_EP_COREANALYT" in h
    assert "HV_S2R_PMP_EP_CRASHLOG" in h
    assert "soc_pmp_dump_crashlog" in h


def test_pmp_ptd_read_and_write_strides():
    """PTD reads use 16-byte entry stride; writes at +0x10000 use 8-byte entry stride."""
    soc = _code("hv_s2r_soc.c")
    assert re.search(r"#define\s+SOC_PMP_PTD_READ_ENTRY\s+16u", soc)
    assert re.search(r"#define\s+SOC_PMP_PTD_WRITE_ENTRY\s+8u", soc)
    rd = _body(soc, "static uint64_t soc_pmp_ptd_read(void *ctx, uint32_t entry)")
    wr = _body(soc, "static void soc_pmp_ptd_write(void *ctx, uint32_t entry, uint64_t val)")
    init = _body(soc, "static bool soc_pmp_ptd_init(int *path, int pmp, int nub)")
    assert "entry * SOC_PMP_PTD_READ_ENTRY" in rd
    assert "SOC_PMP_PTD_WRITE + entry * SOC_PMP_PTD_WRITE_ENTRY" in wr
    assert "SOC_PMP_PTD_READ_ENTRY > SOC_PMP_PTD_WRITE" in init
    assert "SOC_PMP_PTD_WRITE_ENTRY > upd_size" in init
