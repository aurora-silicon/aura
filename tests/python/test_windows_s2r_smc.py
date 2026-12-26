# SPDX-License-Identifier: MIT
"""The SMC's part of a sleep of the SoC under Windows (src/hv/windows/hv_s2r_smc.h), simulated.

Behind the module's mailbox is a model SMC: it reads a key's value from its session buffer,
answers after a delay (or late, or never), keeps the AP's power state, sends events and syslog
lines of its own, and logs every command with the time it came in.  The cases follow the list of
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
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include "hv_s2r_smc.h"

#define SRAM_BASE 0x23e400000ULL
#define SRAM_SIZE 0x4000ULL
#define SHMEM     (SRAM_BASE + 0x1000)
#define NEVER     ULONG_MAX

#define K(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (d))
#define MBSE K('M', 'B', 'S', 'E')
#define MBSW K('M', 'B', 'S', 'W')
#define PMVC K('p', 'm', 'V', 'C')
#define SLPW K('s', 'l', 'p', 'w')
#define SLPA K('s', 'l', 'p', 'a')
#define WAKA K('w', 'a', 'k', 'a')

static uint8_t sram[SRAM_SIZE];
static unsigned long now_us;

struct msg {
    uint64_t msg0;
    uint32_t ep;
    unsigned long at;
};
static struct msg outbox[128];
static int out_n;

struct cmd {
    unsigned long at;
    uint32_t key;
    uint64_t val;
    int size, read, id;
};
static struct cmd cmds[64];
static int cmd_n;

/* the model */
static unsigned long reply_us, dead_from, dead_until; /* [from, until): no answers */
static unsigned long inbox_busy_us, inbox_until; /* the inbox takes nothing for a while */
static int mgmt_dead, inbox_full, need_echo, echoes, iop_touched, sends, stale_next;
static uint8_t slpa_result;
static uint32_t ap_state, ap_msgs[16], ap_n;
static unsigned long ap_at[16];
static const uint32_t mbse_val = 0x12345678u;
static const uint64_t mbsw_val = 0x0000010000000400ULL;

static void push(uint64_t m, uint32_t ep, unsigned long at)
{
    int i = out_n++;

    assert(out_n <= 128);
    /* in order of arrival */
    while (i > 0 && outbox[i - 1].at > at) {
        outbox[i] = outbox[i - 1];
        i--;
    }
    outbox[i] = (struct msg){m, ep, at};
}

static unsigned long answer_at(void)
{
    if (now_us >= dead_from && now_us < dead_until)
        return dead_until == NEVER ? NEVER : dead_until + reply_us;
    return now_us + reply_us;
}

static uint64_t le(const uint8_t *p, int n)
{
    uint64_t v = 0;

    for (int i = n - 1; i >= 0; i--)
        v = v << 8 | p[i];
    return v;
}

static bool m_can_send(void *c)
{
    (void)c;
    return !inbox_full && now_us >= inbox_until;
}

static bool m_send(void *c, uint64_t m, uint32_t ep)
{
    (void)c;
    if (inbox_full || now_us < inbox_until)
        return false;
    sends++;
    if (ep == HV_S2R_SMC_ENDPOINT) {
        uint8_t type = m & 0xff, id = (m >> 12) & 0xf, size = (m >> 16) & 0xff;
        uint32_t key = m >> 32;
        uint64_t value = 0, result = 0;

        assert(type == 0x10 || type == 0x11); /* reads and writes only: no INITIALIZE */
        assert(cmd_n < 64);
        cmds[cmd_n++] = (struct cmd){now_us, key, type == 0x11 ? le(&sram[SHMEM - SRAM_BASE], size)
                                                               : 0, size, type == 0x10, id};
        if (type == 0x11 && key == MBSE && cmds[cmd_n - 1].val == SLPA)
            result = slpa_result;
        if (type == 0x10 && key == MBSE)
            value = mbse_val;
        if (type == 0x10 && key == MBSW)
            for (int i = 0; i < 8; i++)
                sram[SHMEM - SRAM_BASE + i] = (uint8_t)(mbsw_val >> (8 * i));
        if (stale_next && type == 0x10) { /* someone else's answer comes first */
            stale_next = 0;
            push((uint64_t)((id + 5) & 0xf) << 12 | 4 << 16 | 0xdeadULL << 32, ep, now_us);
        }
        push(result | (uint64_t)id << 12 | (uint64_t)size << 16 | value << 32, ep, answer_at());
    } else if (ep == 0) {
        uint32_t type = (m >> 52) & 0xff, state = m & 0xffff;

        if (type != 0xb) {
            iop_touched++;
            return true;
        }
        assert(ap_n < 16);
        ap_at[ap_n] = now_us;
        ap_msgs[ap_n++] = state;
        if (mgmt_dead || (state == 0x201 && need_echo))
            return true;
        ap_state = state;
        push((uint64_t)0xb << 52 | state, 0, now_us + reply_us);
    } else if (ep == 2 || ep == 4 || ep == 8) {
        assert(ep != 8 || m >> 56 == 2);
        echoes++;
        need_echo = 0;
    } else {
        assert(0);
    }
    return true;
}

static bool m_can_recv(void *c)
{
    (void)c;
    return out_n && outbox[0].at <= now_us;
}

static bool m_recv(void *c, uint64_t *m, uint32_t *ep)
{
    (void)c;
    if (!out_n || outbox[0].at > now_us)
        return false;
    *m = outbox[0].msg0;
    *ep = outbox[0].ep;
    if (*ep == HV_S2R_SMC_ENDPOINT)
        inbox_until = now_us + inbox_busy_us; /* busy again after each answer */
    memmove(outbox, outbox + 1, sizeof(outbox[0]) * --out_n);
    return true;
}

static void m_write(void *c, uint64_t pa, const void *buf, size_t size)
{
    (void)c;
    assert(pa >= SRAM_BASE && pa + size <= SRAM_BASE + SRAM_SIZE);
    memcpy(&sram[pa - SRAM_BASE], buf, size);
}

static void m_read(void *c, uint64_t pa, void *buf, size_t size)
{
    (void)c;
    assert(pa >= SRAM_BASE && pa + size <= SRAM_BASE + SRAM_SIZE);
    memcpy(buf, &sram[pa - SRAM_BASE], size);
}

static void m_udelay(void *c, uint32_t us)
{
    (void)c;
    now_us += us;
}

static const struct hv_s2r_smc_io io = {
    NULL, m_can_send, m_can_recv, m_send, m_recv, m_write, m_read, m_udelay,
};

static void reset(void)
{
    memset(sram, 0xee, sizeof(sram));
    out_n = cmd_n = sends = echoes = iop_touched = need_echo = mgmt_dead = inbox_full = 0;
    stale_next = 0;
    inbox_busy_us = inbox_until = 0;
    ap_n = 0;
    ap_state = 0x20;
    now_us = 1000000;
    reply_us = 300;
    dead_from = dead_until = 0;
    slpa_result = 0;
}

static int find(uint32_t key, int read, int from)
{
    for (int i = from; i < cmd_n; i++)
        if (cmds[i].key == key && cmds[i].read == read)
            return i;
    return -1;
}

static void prepared(struct hv_s2r_smc *s)
{
    memset(s, 0x5a, sizeof(*s)); /* whatever a previous sleep left */
    assert(hv_s2r_smc_prepare(s, &io, SRAM_BASE, SRAM_SIZE, SHMEM) == HV_S2R_SMC_OK);
    assert(!s->use_pmvc);
    assert(sends == 0);
}

static void sleep_and_back_t8142_no_pmvc(void)
{
    struct hv_s2r_smc s;

    reset();
    prepared(&s);
    hv_s2r_smc_stop(&s, &io);
    assert(s.stop_failed == HV_S2R_SMC_STEP_NONE && s.warned && !s.pmvc_sent && s.idle_sent);
    assert(cmd_n == 2 && find(PMVC, 0, 0) < 0);
    now_us += 60000000;
    hv_s2r_smc_wake(&s, &io);
    assert(s.wake_failed == HV_S2R_SMC_STEP_NONE && s.waka_sent && !s.pmvc_back_sent);
    assert(cmd_n == 5 && find(PMVC, 0, 0) < 0);
}

/* 1, 2, 9, 10: the whole sequence, in Linux's order and gaps, on the guest's buffer. */
static void sleep_and_back(void)
{
    struct hv_s2r_smc s;
    unsigned long t0;
    uint64_t word;
    int w, p, a, k, b;

    reset();
    prepared(&s);
    s.use_pmvc = true;
    s.next_id = 14;
    t0 = now_us;
    hv_s2r_smc_stop(&s, &io);
    assert(s.stop_failed == HV_S2R_SMC_STEP_NONE && s.warned && s.pmvc_sent && s.idle_sent);
    assert(s.idle_acked && ap_state == 0x201 && iop_touched == 0);
    assert(s.stop_us == now_us - t0 && s.stop_us <= HV_S2R_SMC_STOP_MAX_US);
    w = find(MBSE, 0, 0);
    p = find(PMVC, 0, 0);
    a = find(MBSE, 0, w + 1);
    assert(w == 0 && p == 1 && a == 2 && cmd_n == 3);
    assert(cmds[w].val == SLPW && cmds[w].size == 4);
    assert(cmds[p].val == HV_S2R_SMC_PMVC_SLEEP && cmds[p].size == 4);
    assert(cmds[a].val == SLPA);
    /* as Linux: each gap starts at the answer of the command before it */
    assert(cmds[p].at - cmds[w].at >= reply_us + HV_S2R_SMC_PMVC_US);
    assert(cmds[p].at - cmds[w].at <= reply_us + HV_S2R_SMC_PMVC_US + 1000);
    assert(cmds[a].at - cmds[p].at >= reply_us + HV_S2R_SMC_WARN_US - HV_S2R_SMC_PMVC_US);
    assert(cmds[a].at - cmds[p].at <= reply_us + HV_S2R_SMC_WARN_US - HV_S2R_SMC_PMVC_US + 1000);
    assert(ap_n == 1 && ap_msgs[0] == 0x201 && ap_at[0] - cmds[a].at >= HV_S2R_SMC_ARM_US);
    assert(now_us - ap_at[0] >= HV_S2R_SMC_IDLE_US);
    assert(cmds[0].id == 14 && cmds[1].id == 15 && cmds[2].id == 0);

    now_us += 60000000; /* the sleep */
    t0 = now_us;
    hv_s2r_smc_wake(&s, &io);
    assert(s.wake_failed == HV_S2R_SMC_STEP_NONE && !s.late && s.on_acked && ap_state == 0x20);
    assert(ap_n == 2 && ap_msgs[1] == 0x20 && ap_at[1] == t0);
    k = find(MBSE, 1, 3);
    b = find(MBSW, 1, 3);
    w = find(MBSE, 0, 3);
    p = find(PMVC, 0, 3);
    assert(k == 3 && b == 4 && w == 5 && p == 6 && cmd_n == 7);
    assert(cmds[b].size == 8 && s.mbsw_valid && s.mbsw == mbsw_val && s.mbse == mbse_val);
    assert(cmds[w].val == WAKA && cmds[p].val == HV_S2R_SMC_PMVC_WAKE);
    assert(cmds[p].at - cmds[w].at >= reply_us + HV_S2R_SMC_WAKE_PMVC_US);
    assert(s.wake_us == now_us - t0 && iop_touched == 0 && out_n == 0);
    assert(s.waka_sent && s.pmvc_back_sent);
    /* op 7's word: accepted, the sleep it tells of, nothing left for the guest, the ids on */
    word = hv_s2r_smc_word(&s, 3);
    assert(word == (HV_S2R_SMC_WORD_ACCEPTED | 3 | (uint64_t)5 << HV_S2R_SMC_WORD_NEXT_ID));

    /* once: a second wake() sends nothing */
    b = sends;
    hv_s2r_smc_wake(&s, &io);
    hv_s2r_smc_stop(&s, &io);
    assert(sends == b);
}

/* 1, 2, 3: every refusal leaves stop() and wake() nothing to do. */
static void refusals(void)
{
    struct hv_s2r_smc s;

    reset();
    memset(&s, 0, sizeof(s));
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, 0) == HV_S2R_SMC_NO_BUFFER);
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, SRAM_BASE - 8) ==
           HV_S2R_SMC_NO_BUFFER);
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, SRAM_BASE + SRAM_SIZE - 4) ==
           HV_S2R_SMC_NO_BUFFER);
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, 0, SRAM_BASE) == HV_S2R_SMC_NO_BUFFER);
    assert(hv_s2r_smc_prepare(&s, &io, UINT64_MAX - 3, 4, UINT64_MAX - 3) ==
           HV_S2R_SMC_NO_BUFFER);
    /* the window is device memory, read and written a word at a time */
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, SHMEM + 2) == HV_S2R_SMC_NO_BUFFER);
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, SRAM_BASE + SRAM_SIZE - 8) ==
           HV_S2R_SMC_OK);
    hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, 0);
    assert(!s.ready);
    hv_s2r_smc_stop(&s, &io);
    hv_s2r_smc_wake(&s, &io);
    assert(sends == 0 && cmd_n == 0);

    /* 3: with no room for an answer nothing is taken */
    push(0x18 | (uint64_t)0xabcd << 32, HV_S2R_SMC_ENDPOINT, now_us);
    inbox_full = 1;
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, SHMEM) == HV_S2R_SMC_INBOX_FULL);
    assert(!s.ready && sends == 0 && out_n == 1);
    inbox_full = 0;
    /* an event refuses once: the guest reads the state it tells of */
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, SHMEM) == HV_S2R_SMC_BUSY);
    assert(out_n == 0 && !s.ready && s.events == 1 && s.last_event == 0xabcd);
    hv_s2r_smc_stop(&s, &io);
    assert(sends == 0);
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, SHMEM) == HV_S2R_SMC_OK && s.ready);
    /* a command's answer is nobody's here: refused, and counted */
    push(1u << 12, HV_S2R_SMC_ENDPOINT, now_us);
    assert(hv_s2r_smc_prepare(&s, &io, SRAM_BASE, SRAM_SIZE, SHMEM) == HV_S2R_SMC_BUSY);
    assert(!s.ready && s.foreign == 1 && sends == 0);

    /* no stop(), no wake(): a prepared sleep that was called off sends nothing */
    inbox_full = 0;
    prepared(&s);
    hv_s2r_smc_wake(&s, &io);
    assert(sends == 0);
}

/* 4, 5: events are taken and counted, syslog, ioreport and oslog answered, the rest counted. */
static void traffic(void)
{
    struct hv_s2r_smc s;
    unsigned long t;

    reset();
    prepared(&s);
    t = now_us;
    push(0x18 | (uint64_t)0x1111 << 32, HV_S2R_SMC_ENDPOINT, t + 10000);
    push(0x18 | (uint64_t)0x2222 << 32, HV_S2R_SMC_ENDPOINT, t + 100000);
    push((uint64_t)5 << 52 | 3, 2, t + 150000);   /* a syslog line */
    push((uint64_t)8 << 52 | 1, 4, t + 160000);   /* ioreport */
    push((uint64_t)2 << 56 | 0x1234, 8, t + 165000); /* oslog's write count */
    push((uint64_t)3 << 56 | 1, 8, t + 166000);   /* another oslog message: no answer expected */
    push((uint64_t)1 << 52 | 7, 1, t + 170000);   /* crashlog: not answered here */
    push(0x00 | (uint64_t)9 << 12, HV_S2R_SMC_ENDPOINT, t + 180000); /* no such command */
    need_echo = 1;              /* the idle notice waits for the syslog answer */
    inbox_until = t + 155000;   /* which the inbox takes only some time after the line came */
    hv_s2r_smc_stop(&s, &io);
    assert(s.events == 2 && s.last_event == 0x2222);
    assert(s.echoed == 3 && echoes == 3 && s.foreign == 3);
    assert(s.idle_acked && s.stop_failed == HV_S2R_SMC_STEP_NONE);

    /* an answer with another id, while a command waits for its own: not taken for it */
    stale_next = 1;
    hv_s2r_smc_wake(&s, &io);
    assert(s.mbse == mbse_val && s.foreign == 4 && s.wake_failed == HV_S2R_SMC_STEP_NONE);

    /* one that waits past the syslog: the idle notice is not answered, the rest goes on */
    reset();
    prepared(&s);
    need_echo = 1; /* owed, but nothing comes to answer */
    hv_s2r_smc_stop(&s, &io);
    assert(s.idle_sent && !s.idle_acked && s.stop_failed == HV_S2R_SMC_STEP_IDLE);
    assert(s.stop_us <= HV_S2R_SMC_STOP_MAX_US);
    hv_s2r_smc_wake(&s, &io);
    assert(ap_msgs[ap_n - 1] == 0x20 && find(MBSE, 0, 3) >= 0); /* 8: the way back all the same */
}

#define EVENT(what, state) (0x18 | (uint64_t)((what) << 16 | (state)) << 32)
#define BUTTON 0x7201u
#define LID    0x7203u

/* 4: what comes since prepare() refuses once more; what comes during stop() calls for the Mac. */
static void called(void)
{
    struct hv_s2r_smc s;

    /* nothing came: ready as before, nothing sent */
    reset();
    prepared(&s);
    assert(hv_s2r_smc_look(&s, &io) == HV_S2R_SMC_OK && s.ready && sends == 0);

    /* the lid opens after prepare(): called off, and stop() and wake() have nothing to do */
    push(EVENT(LID, 0x0001), HV_S2R_SMC_ENDPOINT, now_us);
    assert(hv_s2r_smc_look(&s, &io) == HV_S2R_SMC_BUSY && !s.ready && s.events == 1);
    hv_s2r_smc_stop(&s, &io);
    hv_s2r_smc_wake(&s, &io);
    assert(sends == 0);
    /* a syslog line is answered and does not call it off */
    prepared(&s);
    push((uint64_t)5 << 52 | 3, 2, now_us);
    assert(hv_s2r_smc_look(&s, &io) == HV_S2R_SMC_OK && s.echoed == 1);
    /* no room for an answer: called off, the message left where it is */
    reset();
    prepared(&s);
    push(EVENT(LID, 0x0001), HV_S2R_SMC_ENDPOINT, now_us);
    inbox_full = 1;
    assert(hv_s2r_smc_look(&s, &io) == HV_S2R_SMC_INBOX_FULL && !s.ready && out_n == 1);

    static const struct {
        uint32_t ev[3];
        uint64_t word;
    } cases[] = {
        {{BUTTON << 16 | 0x0101}, HV_S2R_SMC_WAKE_BUTTON},             /* the power button */
        {{BUTTON << 16 | 0x0601, BUTTON << 16 | 0x0600}, HV_S2R_SMC_WAKE_BUTTON}, /* and up again */
        {{BUTTON << 16 | 0x0600}, 0},                                  /* only let go */
        {{BUTTON << 16 | 0xfe01}, 0},                                  /* held for a while */
        {{LID << 16 | 0x0001}, HV_S2R_SMC_WAKE_LID},                   /* open */
        {{LID << 16 | 0x0101}, 0},                                     /* shut */
        {{LID << 16 | 0x0001, LID << 16 | 0x0101}, 0},                 /* open and shut again */
        {{LID << 16 | 0x0101, LID << 16 | 0x0001}, HV_S2R_SMC_WAKE_LID},
        {{0x71130001}, 0},                                             /* another driver's */
        {{0x71130001, LID << 16 | 0x0001, BUTTON << 16 | 0x0101},
         HV_S2R_SMC_WAKE_LID | HV_S2R_SMC_WAKE_BUTTON},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        uint32_t n = 0;

        reset();
        prepared(&s);
        assert(!hv_s2r_smc_called(&s) && !hv_s2r_smc_called_word(&s));
        for (; n < 3 && cases[i].ev[n]; n++) /* the last of them in the gap after the idle notice */
            push(0x18 | (uint64_t)cases[i].ev[n] << 32, HV_S2R_SMC_ENDPOINT,
                 now_us + 60000 + n * 80000);
        hv_s2r_smc_stop(&s, &io);
        assert(s.events == n && s.stop_failed == HV_S2R_SMC_STEP_NONE);
        assert(hv_s2r_smc_called(&s) == !!cases[i].word);
        assert(hv_s2r_smc_called_word(&s) == cases[i].word);
    }
}

/* 6, 7, 8: an SMC that stops answering, at each step, for good or until after the sleep. */
static void dead(int step, int recovers)
{
    struct hv_s2r_smc s;
    uint64_t word;
    int before;

    reset();
    prepared(&s);
    s.use_pmvc = true;
    dead_from = 0;
    dead_until = NEVER;
    if (step == 1) { /* pmVC: let slpw through */
        dead_from = now_us + 1000;
    } else if (step == 2) { /* slpa */
        dead_from = now_us + HV_S2R_SMC_PMVC_US + 1000;
    } else if (step == 3) { /* the idle notice only */
        dead_until = 0;
        mgmt_dead = 1;
    }
    hv_s2r_smc_stop(&s, &io);
    assert(s.stop_us <= HV_S2R_SMC_STOP_MAX_US);
    assert(s.warned);
    if (step == 0) {
        assert(s.stop_failed == HV_S2R_SMC_STEP_SLPW && cmd_n == 1 && !s.idle_sent && ap_n == 0);
    } else if (step == 1) {
        assert(s.stop_failed == HV_S2R_SMC_STEP_PMVC && cmd_n == 2 && !s.idle_sent);
    } else if (step == 2) {
        assert(s.stop_failed == HV_S2R_SMC_STEP_SLPA && cmd_n == 3 && !s.idle_sent);
    } else {
        assert(s.stop_failed == HV_S2R_SMC_STEP_IDLE && s.idle_sent && !s.idle_acked);
    }
    assert(s.pending == (step < 3));

    now_us += 60000000;
    if (recovers && step < 3) {
        dead_until = now_us - reply_us; /* the owed answer is there at the wake */
        for (int i = 0; i < out_n; i++)
            if (outbox[i].at == NEVER)
                outbox[i].at = now_us;
    }
    mgmt_dead = 0;
    before = cmd_n;
    hv_s2r_smc_wake(&s, &io);
    assert(s.wake_us <= 2 * HV_S2R_SMC_REPLY_US + 6 * HV_S2R_SMC_REPLY_US + 20000);
    if (step < 3 && !recovers) {
        /* 7: the answer is still owed; nothing more is sent on top of it */
        assert(s.late && cmd_n == before && s.wake_failed != HV_S2R_SMC_STEP_NONE);
        assert(ap_n == 0 || ap_msgs[ap_n - 1] == 0x20);
        /* the guest's driver starts over, sends waka, and pmVC back if it went out */
        assert(!s.waka_sent && !s.pmvc_back_sent);
        word = hv_s2r_smc_word(&s, 1);
        assert(word & HV_S2R_SMC_WORD_LATE && word & HV_S2R_SMC_WORD_WARNED);
        assert(!!(word & HV_S2R_SMC_WORD_PMVC) == s.pmvc_sent);
        assert((word >> HV_S2R_SMC_WORD_STOP_FAILED & 15) == (uint64_t)step + 1);
        return;
    }
    assert(!s.late && !s.pending && s.wake_failed == HV_S2R_SMC_STEP_NONE);
    assert(find(MBSE, 0, before) >= 0 && cmds[find(MBSE, 0, before)].val == WAKA);
    /* pmVC is taken back only if it went out */
    assert((find(PMVC, 0, before) >= 0) == s.pmvc_sent);
    /* 8: the AP on notice only if the idle notice went out */
    assert((ap_n && ap_msgs[ap_n - 1] == 0x20) == s.idle_sent);
    assert(s.waka_sent && s.pmvc_back_sent == s.pmvc_sent);
    word = hv_s2r_smc_word(&s, 1);
    assert(!(word & (HV_S2R_SMC_WORD_LATE | HV_S2R_SMC_WORD_WARNED | HV_S2R_SMC_WORD_PMVC)));
    assert(!(word & HV_S2R_SMC_WORD_OWED));
    assert((word >> HV_S2R_SMC_WORD_STOP_FAILED & 15) == (uint64_t)step + 1);
    assert((word >> HV_S2R_SMC_WORD_WAKE_FAILED & 15) == 0);
}

/* 2: the buffer check op 7 and prepare() share; 7, 10: op 7's word */
static void pure(void)
{
    struct hv_s2r_smc s;
    uint64_t w;

    assert(hv_s2r_smc_buffer_ok(SRAM_BASE, SRAM_SIZE, SHMEM));
    assert(hv_s2r_smc_buffer_ok(SRAM_BASE, SRAM_SIZE, SRAM_BASE));
    assert(hv_s2r_smc_buffer_ok(SRAM_BASE, SRAM_SIZE, SRAM_BASE + SRAM_SIZE - 8));
    assert(hv_s2r_smc_buffer_ok(SRAM_BASE, 8, SRAM_BASE));
    assert(!hv_s2r_smc_buffer_ok(SRAM_BASE, SRAM_SIZE, 0));
    assert(!hv_s2r_smc_buffer_ok(0, SRAM_SIZE, 0));
    assert(!hv_s2r_smc_buffer_ok(SRAM_BASE, SRAM_SIZE, SRAM_BASE + SRAM_SIZE - 4));
    assert(!hv_s2r_smc_buffer_ok(SRAM_BASE, SRAM_SIZE, SRAM_BASE - 4));
    assert(!hv_s2r_smc_buffer_ok(SRAM_BASE, SRAM_SIZE, SHMEM + 1));
    assert(!hv_s2r_smc_buffer_ok(SRAM_BASE, SRAM_SIZE, SHMEM + 4 + 2));
    assert(hv_s2r_smc_buffer_ok(SRAM_BASE, SRAM_SIZE, SHMEM + 4));
    assert(!hv_s2r_smc_buffer_ok(SRAM_BASE, 4, SRAM_BASE));
    assert(!hv_s2r_smc_buffer_ok(SRAM_BASE, 0, SRAM_BASE));
    assert(!hv_s2r_smc_buffer_ok(UINT64_MAX - 7, 16, UINT64_MAX - 7));
    assert(!hv_s2r_smc_buffer_ok(UINT64_MAX - 7, 8, UINT64_MAX - 7));

    /* no sleep yet: accepted and nothing else */
    memset(&s, 0, sizeof(s));
    assert(hv_s2r_smc_word(&s, 0) == HV_S2R_SMC_WORD_ACCEPTED);
    /* each field in its place, and none spills into the next */
    s.late = true;
    s.warned = true;
    s.pmvc_sent = true;
    s.stop_failed = HV_S2R_SMC_STEP_IDLE;
    s.wake_failed = HV_S2R_SMC_STEP_PMVC_BACK;
    s.next_id = 0x1f;
    s.events = 300;
    s.foreign = 7;
    w = hv_s2r_smc_word(&s, 0xffffffffu);
    assert((w & HV_S2R_SMC_WORD_WAKES) == 0xffffffffu);
    assert(w & HV_S2R_SMC_WORD_ACCEPTED && w & HV_S2R_SMC_WORD_LATE);
    assert(w & HV_S2R_SMC_WORD_WARNED && w & HV_S2R_SMC_WORD_PMVC);
    /* 10: what the guest owes, and only that: the soc module holds the next sleep on it */
    assert(HV_S2R_SMC_WORD_OWED ==
           (HV_S2R_SMC_WORD_LATE | HV_S2R_SMC_WORD_WARNED | HV_S2R_SMC_WORD_PMVC));
    assert((w >> HV_S2R_SMC_WORD_STOP_FAILED & 15) == HV_S2R_SMC_STEP_IDLE);
    assert((w >> HV_S2R_SMC_WORD_WAKE_FAILED & 15) == HV_S2R_SMC_STEP_PMVC_BACK);
    assert((w >> HV_S2R_SMC_WORD_NEXT_ID & 15) == 0xf);
    assert((w >> HV_S2R_SMC_WORD_EVENTS & 255) == 255);
    assert((w >> HV_S2R_SMC_WORD_FOREIGN & 255) == 7);
    /* taken back: no longer warned, no longer holding pmVC */
    s.waka_sent = true;
    s.pmvc_back_sent = true;
    w = hv_s2r_smc_word(&s, 1);
    assert(!(w & HV_S2R_SMC_WORD_WARNED) && !(w & HV_S2R_SMC_WORD_PMVC));
    s.foreign = 1000;
    assert((hv_s2r_smc_word(&s, 1) >> HV_S2R_SMC_WORD_FOREIGN & 255) == 255);
    assert(HV_S2R_SMC_STEP_PMVC_BACK < 16);
}

/* 4: the wake record, by the names of a machine's ADT */
static void wake_record(void)
{
    struct hv_s2r_smc_wake_bits b = {0};
    uint64_t v = HV_S2R_SMC_WAKE_VALID;

    /* no names: nothing is taken for a button */
    assert(hv_s2r_smc_wake_word(&b, true, 1, 1) == (v | 1 | HV_S2R_SMC_WAKE_OTHER));
    hv_s2r_smc_wake_name(&b, 0, "pwrbtn", 7);
    hv_s2r_smc_wake_name(&b, 8, "lid", 4);
    hv_s2r_smc_wake_name(&b, 11, "charger", 8);
    hv_s2r_smc_wake_name(&b, 12, NULL, 0);
    hv_s2r_smc_wake_name(&b, 13, "lid", 3);     /* not ended inside its length */
    hv_s2r_smc_wake_name(&b, 14, "lidx", 5);
    hv_s2r_smc_wake_name(&b, 64, "pwrbtn", 7);
    assert(b.button == 1 && b.lid == 1 << 8);
    /* before the first sleep, and one whose record could not be read */
    assert(hv_s2r_smc_wake_word(&b, false, 0, 0) == v);
    assert(hv_s2r_smc_wake_word(&b, false, 1, 3) == (v | 3 | HV_S2R_SMC_WAKE_UNREAD));
    /* the PMU's alarm: nothing the SMC watches */
    assert(hv_s2r_smc_wake_word(&b, true, 0, 4) == (v | 4));
    assert(hv_s2r_smc_wake_word(&b, true, 1, 5) == (v | 5 | HV_S2R_SMC_WAKE_BUTTON));
    assert(hv_s2r_smc_wake_word(&b, true, 0x100, 6) == (v | 6 | HV_S2R_SMC_WAKE_LID));
    assert(hv_s2r_smc_wake_word(&b, true, 1ULL << 48, 7) == (v | 7 | HV_S2R_SMC_WAKE_OTHER));
    assert(hv_s2r_smc_wake_word(&b, true, 0x901, ~0u) ==
           (v | 0xffffffffULL | HV_S2R_SMC_WAKE_BUTTON | HV_S2R_SMC_WAKE_LID |
            HV_S2R_SMC_WAKE_OTHER));
}

/* /arm-io's ranges, laid out as the M5's ADT has them (child, parent, size); the first two are
 * its own, the third one past the first's end. */
static const uint32_t arm_io[] = {
    0x00000000, 0x0, 0x10000000, 0x2, 0xf0000000, 0x3,
    0x00000000, 0x4, 0x00000000, 0x4, 0x04074000, 0x0,
    0x00000000, 0x7, 0x00000000, 0x7, 0x04074000, 0x0,
};

static void window(void)
{
    uint32_t n = sizeof(arm_io);

    assert(hv_s2r_smc_window(arm_io, n, 0x38de00000ULL, 0x120000) == HV_S2R_SMC_WINDOW_DEVICE);
    assert(hv_s2r_smc_window(arm_io, n, 0x210000000ULL, 0x3f0000000ULL) ==
           HV_S2R_SMC_WINDOW_DEVICE);
    assert(hv_s2r_smc_window(arm_io, n, 0x700000000ULL, 0x4074000) == HV_S2R_SMC_WINDOW_DEVICE);
    /* the same window as the bus sees it: not where aura maps it */
    assert(hv_s2r_smc_window(arm_io, n, 0x17de00000ULL, 0x120000) == HV_S2R_SMC_WINDOW_BUS);
    /* across a range's end, in no range, empty, overflowing */
    assert(hv_s2r_smc_window(arm_io, n, 0x5fffffff0ULL, 0x20) == HV_S2R_SMC_WINDOW_NONE);
    assert(hv_s2r_smc_window(arm_io, n, 0x5fffffff0ULL, 0x10) == HV_S2R_SMC_WINDOW_DEVICE);
    assert(hv_s2r_smc_window(arm_io, n, 0x700000000ULL, 0x4074001) == HV_S2R_SMC_WINDOW_NONE);
    assert(hv_s2r_smc_window(arm_io, n, 0x800000000ULL, 0x1000) == HV_S2R_SMC_WINDOW_NONE);
    assert(hv_s2r_smc_window(arm_io, n, 0x38de00000ULL, 0) == HV_S2R_SMC_WINDOW_NONE);
    assert(hv_s2r_smc_window(arm_io, n, UINT64_MAX - 7, 16) == HV_S2R_SMC_WINDOW_NONE);
    /* only whole entries count, however many there are */
    assert(hv_s2r_smc_window(arm_io, 24, 0x700000000ULL, 0x1000) == HV_S2R_SMC_WINDOW_NONE);
    assert(hv_s2r_smc_window(arm_io, 24 * 3 - 1, 0x700000000ULL, 0x1000) ==
           HV_S2R_SMC_WINDOW_NONE);
    assert(hv_s2r_smc_window(arm_io, 24 * 3, 0x700000000ULL, 0x1000) ==
           HV_S2R_SMC_WINDOW_DEVICE);
    assert(hv_s2r_smc_window(arm_io, 24 * 2 + 4, 0x400000000ULL, 0x1000) ==
           HV_S2R_SMC_WINDOW_DEVICE);
    assert(hv_s2r_smc_window(arm_io, 0, 0x38de00000ULL, 0x120000) == HV_S2R_SMC_WINDOW_NONE);
    assert(hv_s2r_smc_window(NULL, 0, 0x38de00000ULL, 0x120000) == HV_S2R_SMC_WINDOW_NONE);
    /* a range that wraps does not make a wrapping window fit */
    static const uint32_t wraps[] = {0, 0, 0xfffffff0, 0xffffffff, 0x100, 0};
    assert(hv_s2r_smc_window(wraps, sizeof(wraps), UINT64_MAX - 7, 16) == HV_S2R_SMC_WINDOW_NONE);
    assert(hv_s2r_smc_window(wraps, sizeof(wraps), UINT64_MAX - 15, 8) == HV_S2R_SMC_WINDOW_DEVICE);
}

/* The SRAM is device memory: 32-bit accesses only, aligned, and a short tail keeps its word. */
static uint8_t dev[16];
static unsigned dev_reads, dev_writes, dev_bad;

static uint32_t dev_r32(uint64_t pa)
{
    uint32_t w;

    dev_reads++;
    dev_bad += pa & 3 || pa + 4 > sizeof(dev);
    memcpy(&w, &dev[pa & 15], 4);
    return w;
}

static void dev_w32(uint64_t pa, uint32_t w)
{
    dev_writes++;
    dev_bad += pa & 3 || pa + 4 > sizeof(dev);
    memcpy(&dev[pa & 15], &w, 4);
}

static void sram_words(void)
{
    const uint8_t in[8] = {1, 2, 3, 4, 5, 6, 7, 8};

    for (size_t n = 1; n <= 8; n++) {
        uint8_t out[8];

        memset(dev, 0xa5, sizeof(dev));
        dev_reads = dev_writes = dev_bad = 0;
        hv_s2r_smc_sram_out(4, in, n, dev_r32, dev_w32);
        assert(!dev_bad && dev_writes == (n + 3) / 4 && dev_reads == (n % 4 != 0));
        for (size_t i = 0; i < sizeof(dev); i++)
            assert(dev[i] == (i >= 4 && i < 4 + n ? in[i - 4] : 0xa5));

        memset(out, 0x5a, sizeof(out));
        dev_reads = dev_writes = dev_bad = 0;
        hv_s2r_smc_sram_in(4, out, n, dev_r32);
        assert(!dev_bad && !dev_writes && dev_reads == (n + 3) / 4);
        for (size_t i = 0; i < sizeof(out); i++)
            assert(out[i] == (i < n ? in[i] : 0x5a));
    }
}

/* A result byte that is not 0: logged, and the sequence goes on (Linux does the same). */
static void refused_key(void)
{
    struct hv_s2r_smc s;

    reset();
    prepared(&s);
    slpa_result = 0x84;
    hv_s2r_smc_stop(&s, &io);
    assert(s.first_result == 0x84 && s.idle_sent && s.idle_acked);
    assert(s.stop_failed == HV_S2R_SMC_STEP_NONE);
}

/* A slow but living SMC: every answer just inside the limit, the whole stop still bounded. */
static void slow(void)
{
    struct hv_s2r_smc s;

    reset();
    reply_us = HV_S2R_SMC_REPLY_US - 2 * HV_S2R_SMC_POLL_US;
    prepared(&s);
    hv_s2r_smc_stop(&s, &io);
    assert(s.stop_failed == HV_S2R_SMC_STEP_NONE && s.idle_acked);
    assert(s.stop_us <= HV_S2R_SMC_STOP_MAX_US);
    hv_s2r_smc_wake(&s, &io);
    assert(s.wake_failed == HV_S2R_SMC_STEP_NONE && !s.late);
}

/* 6: an inbox slow to take each command and an SMC slow to answer it share one wait. */
static void slow_inbox(void)
{
    struct hv_s2r_smc s;

    reset();
    reply_us = HV_S2R_SMC_REPLY_US - 2 * HV_S2R_SMC_POLL_US;
    prepared(&s);
    s.use_pmvc = true;
    inbox_busy_us = HV_S2R_SMC_REPLY_US - 2 * HV_S2R_SMC_POLL_US;
    hv_s2r_smc_stop(&s, &io);
    assert(s.stop_us <= HV_S2R_SMC_STOP_MAX_US);
    assert(s.stop_failed == HV_S2R_SMC_STEP_PMVC);
}

int main(void)
{
    pure();
    window();
    wake_record();
    sram_words();
    sleep_and_back_t8142_no_pmvc();
    sleep_and_back();
    refusals();
    traffic();
    called();
    for (int step = 0; step < 4; step++) {
        dead(step, 0);
        dead(step, 1);
    }
    refused_key();
    slow();
    slow_inbox();
    puts("ok");
    return 0;
}
"""


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_smc")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_smc.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_smc_sleep_and_wake(output):
    assert output.strip().endswith("ok")


def test_smc_module_never_restarts_the_session():
    # 2, 9: no INITIALIZE, no IOP power state, no CPU stop, nothing from smc.c or rtkit.c
    src = (WIN / "hv_s2r_smc.c").read_text()
    for banned in ("rtkit_", "smc_init", "smc_shutdown", "asc_cpu", "0x17", "INITIALIZE"):
        assert banned not in src, banned
