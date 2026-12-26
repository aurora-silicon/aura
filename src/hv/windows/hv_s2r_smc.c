/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "hv_s2r_smc.h"

#define SMC_READ_KEY     0x10
#define SMC_WRITE_KEY    0x11
#define SMC_NOTIFICATION 0x18

#define RTKIT_EP_MGMT     0
#define RTKIT_EP_SYSLOG   2
#define RTKIT_EP_IOREPORT 4
#define RTKIT_EP_OSLOG    8
#define MGMT_AP_PWR_STATE 0xbULL
#define SYSLOG_LOG        5
#define IOREPORT_UNKNOWN1 8
#define IOREPORT_UNKNOWN2 0xc
#define OSLOG_LOG         2 /* in bits 63:56 */
#define AP_PWR_STATE_IDLE 0x201
#define AP_PWR_STATE_ON   0x20

/* An event's word (Linux macsmc-input.c): what in bits 31:16, then the button or the lid's state,
 * then whether the button is down. */
#define EVENT_BUTTON   0x7201
#define EVENT_LID      0x7203
#define BUTTON_POWER   0x01
#define BUTTON_TOUCHID 0x06

#define KEY(a, b, c, d)                                                                            \
    ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))
#define KEY_MBSE  KEY('M', 'B', 'S', 'E')
#define KEY_MBSW  KEY('M', 'B', 'S', 'W')
#define KEY_PMVC  KEY('p', 'm', 'V', 'C')
#define MBSE_SLPW KEY('s', 'l', 'p', 'w')
#define MBSE_SLPA KEY('s', 'l', 'p', 'a')
#define MBSE_WAKA KEY('w', 'a', 'k', 'a')

/* The time a half has waited so far; only the waits here move it. */
struct clock {
    uint32_t us;
};

static void wait_us(const struct hv_s2r_smc_io *io, struct clock *c, uint32_t us)
{
    io->udelay(io->ctx, us);
    c->us += us;
}

/* 4: what Linux wakes for: the button going down, the lid open at the last word on it. */
static void event(struct hv_s2r_smc *s, uint32_t word)
{
    uint8_t what = (word >> 8) & 0xff;

    s->events++;
    s->last_event = word;
    if (word >> 16 == EVENT_BUTTON && (what == BUTTON_POWER || what == BUTTON_TOUCHID))
        s->pressed |= (word & 0xff) != 0;
    else if (word >> 16 == EVENT_LID)
        s->opened = !what;
}

static void take(struct hv_s2r_smc *s, uint64_t msg, uint32_t ep)
{
    uint32_t type = (msg >> 52) & 0xff;

    if (ep == HV_S2R_SMC_ENDPOINT) {
        uint8_t result = msg & 0xff;

        if (result == SMC_NOTIFICATION) {
            event(s, msg >> 32);
        } else if (s->pending && ((msg >> 12) & 0xf) == s->pending_id) {
            s->pending = false;
            s->answer = msg;
            if (result && !s->first_result)
                s->first_result = result;
        } else {
            s->foreign++;
        }
    } else if (ep == RTKIT_EP_MGMT && type == MGMT_AP_PWR_STATE) {
        uint32_t state = msg & 0xffff;

        if (state == AP_PWR_STATE_IDLE)
            s->idle_acked = true;
        else if (state == AP_PWR_STATE_ON)
            s->on_acked = true;
        else
            s->foreign++;
    } else if ((ep == RTKIT_EP_SYSLOG && type == SYSLOG_LOG) ||
               (ep == RTKIT_EP_IOREPORT &&
                (type == IOREPORT_UNKNOWN1 || type == IOREPORT_UNKNOWN2)) ||
               (ep == RTKIT_EP_OSLOG && msg >> 56 == OSLOG_LOG)) {
        /* the answer the guest's RTKit would give: the message back, when the inbox takes it */
        if (s->owed_n < HV_S2R_SMC_OWED) {
            s->owed[s->owed_n].msg = msg;
            s->owed[s->owed_n++].ep = ep;
        } else {
            s->foreign++;
        }
    } else {
        s->foreign++;
    }
}

/* The answers owed go first, as far as the inbox takes them; nothing waits for it here. */
static void pay(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io)
{
    while (s->owed_n && io->can_send(io->ctx) && io->send(io->ctx, s->owed[0].msg, s->owed[0].ep)) {
        s->echoed++;
        memmove(&s->owed[0], &s->owed[1], sizeof(s->owed[0]) * --s->owed_n);
    }
}

static void drain(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io)
{
    uint64_t msg;
    uint32_t ep;

    pay(s, io);
    for (unsigned int i = 0; i < 64 && io->recv(io->ctx, &msg, &ep); i++) {
        take(s, msg, ep);
        pay(s, io);
    }
}

/* Waits @us, taking what comes meanwhile. */
static void gap(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io, struct clock *c, uint32_t us)
{
    uint32_t end = c->us + us;

    drain(s, io);
    while (c->us < end) {
        uint32_t step = end - c->us;

        wait_us(io, c, step < HV_S2R_SMC_POLL_US ? step : HV_S2R_SMC_POLL_US);
        drain(s, io);
    }
}

/*
 * Waits for the command in flight to be answered, until HV_S2R_SMC_REPLY_US after @start: the wait
 * for the inbox and the wait for the answer share one.
 */
static bool answered(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io, struct clock *c,
                     uint32_t start)
{
    for (;;) {
        drain(s, io);
        if (!s->pending)
            return true;
        if (c->us - start >= HV_S2R_SMC_REPLY_US)
            return false;
        wait_us(io, c, HV_S2R_SMC_POLL_US);
    }
}

static bool inbox_free(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io, struct clock *c,
                       uint32_t start)
{
    while (!io->can_send(io->ctx)) {
        if (c->us - start >= HV_S2R_SMC_REPLY_US)
            return false;
        wait_us(io, c, HV_S2R_SMC_POLL_US);
        drain(s, io);
    }
    return true;
}

/*
 * One key command, polled to its answer.  @sent says whether it went out, answered or not.  A
 * nonzero result byte is kept in @first_result and is not a failure, as in Linux.
 */
static bool command(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io, struct clock *c,
                    uint8_t type, uint32_t key, uint32_t size, uint32_t value, bool *sent)
{
    uint32_t start = c->us;
    uint8_t id = s->next_id & 0xf;
    uint64_t msg = type | (uint64_t)id << 12 | (uint64_t)size << 16 | (uint64_t)key << 32;

    if (sent)
        *sent = false;
    if (!inbox_free(s, io, c, start))
        return false;
    if (type == SMC_WRITE_KEY) {
        uint8_t buf[4] = {(uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16),
                          (uint8_t)(value >> 24)};

        io->sram_write(io->ctx, s->shmem, buf, size);
    }
    s->pending = true;
    s->pending_id = id;
    if (!io->send(io->ctx, msg, HV_S2R_SMC_ENDPOINT)) {
        s->pending = false;
        return false;
    }
    s->next_id++;
    if (sent)
        *sent = true;
    return answered(s, io, c, start);
}

/* The AP power state notice on the SMC's management endpoint, polled to its answer. */
static bool notice(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io, struct clock *c,
                   uint32_t state, bool *acked)
{
    uint32_t start = c->us;

    *acked = false;
    if (!inbox_free(s, io, c, start))
        return false;
    if (!io->send(io->ctx, MGMT_AP_PWR_STATE << 52 | state, RTKIT_EP_MGMT))
        return false;
    for (;;) {
        drain(s, io);
        if (*acked)
            return true;
        if (c->us - start >= HV_S2R_SMC_REPLY_US)
            return false;
        wait_us(io, c, HV_S2R_SMC_POLL_US);
    }
}

enum hv_s2r_smc_refusal hv_s2r_smc_look(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io)
{
    s->ready = false;
    /* 3: one at a time; with no room for its answer, a message stays where it is */
    for (unsigned int i = 0; i < 64 && io->can_send(io->ctx) && io->can_recv(io->ctx); i++) {
        uint64_t msg;
        uint32_t ep;

        if (io->recv(io->ctx, &msg, &ep)) {
            take(s, msg, ep);
            pay(s, io);
        }
    }
    if (!io->can_send(io->ctx))
        return HV_S2R_SMC_INBOX_FULL;
    if (s->events || s->foreign || s->owed_n || io->can_recv(io->ctx))
        return HV_S2R_SMC_BUSY;
    s->ready = true;
    return HV_S2R_SMC_OK;
}

enum hv_s2r_smc_refusal hv_s2r_smc_prepare(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io,
                                           uint64_t sram_base, uint64_t sram_size, uint64_t shmem)
{
    memset(s, 0, sizeof(*s));
    s->sram_base = sram_base;
    s->sram_size = sram_size;
    s->shmem = shmem;

    if (!hv_s2r_smc_buffer_ok(sram_base, sram_size, shmem))
        return HV_S2R_SMC_NO_BUFFER;
    return hv_s2r_smc_look(s, io);
}

void hv_s2r_smc_stop(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io)
{
    struct clock c = {0};

    if (!s->ready || s->warned || s->idle_sent)
        return;

    /* The warning: from here the sleep follows, or a reset. */
    if (!command(s, io, &c, SMC_WRITE_KEY, KEY_MBSE, 4, MBSE_SLPW, &s->warned)) {
        s->stop_failed = HV_S2R_SMC_STEP_SLPW;
        goto out;
    }
    /* As in Linux, each gap starts at the answer of the command before it. */
    if (s->use_pmvc) {
        gap(s, io, &c, HV_S2R_SMC_PMVC_US);
        if (!command(s, io, &c, SMC_WRITE_KEY, KEY_PMVC, 4, HV_S2R_SMC_PMVC_SLEEP, &s->pmvc_sent)) {
            s->stop_failed = HV_S2R_SMC_STEP_PMVC;
            goto out;
        }
        gap(s, io, &c, HV_S2R_SMC_WARN_US - HV_S2R_SMC_PMVC_US);
    } else {
        gap(s, io, &c, HV_S2R_SMC_WARN_US);
    }
    if (!command(s, io, &c, SMC_WRITE_KEY, KEY_MBSE, 4, MBSE_SLPA, NULL)) {
        s->stop_failed = HV_S2R_SMC_STEP_SLPA;
        goto out;
    }
    gap(s, io, &c, HV_S2R_SMC_ARM_US);
    s->idle_sent = true; /* tried: wake() sends the AP on notice either way */
    if (!notice(s, io, &c, AP_PWR_STATE_IDLE, &s->idle_acked)) {
        s->stop_failed = HV_S2R_SMC_STEP_IDLE;
        goto out;
    }
    gap(s, io, &c, HV_S2R_SMC_IDLE_US);
out:
    s->stop_us = c.us;
}

void hv_s2r_smc_wake(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io)
{
    struct clock c = {0};
    uint8_t buf[8];

    if (!s->ready)
        return;
    s->ready = false;

    /* Linux logs a failed AP on notice and goes on. */
    if (s->idle_sent && !notice(s, io, &c, AP_PWR_STATE_ON, &s->on_acked))
        s->wake_failed = HV_S2R_SMC_STEP_AP_ON;

    if (s->pending && !answered(s, io, &c, c.us)) {
        /* An answer still owed: anything more would be mistaken for it. */
        s->late = true;
        s->wake_failed = s->stop_failed;
        goto out;
    }
    if (!s->warned)
        goto out;

    if (!command(s, io, &c, SMC_READ_KEY, KEY_MBSE, 4, 0, NULL)) {
        s->wake_failed = HV_S2R_SMC_STEP_MBSE;
        goto out;
    }
    if ((s->answer & 0xff) == 0)
        s->mbse = s->answer >> 32;
    else
        s->wake_failed = HV_S2R_SMC_STEP_MBSE;
    if (!command(s, io, &c, SMC_READ_KEY, KEY_MBSW, 8, 0, NULL)) {
        s->wake_failed = HV_S2R_SMC_STEP_MBSW;
        goto out;
    }
    if ((s->answer & 0xff) == 0) {
        io->sram_read(io->ctx, s->shmem, buf, sizeof(buf));
        s->mbsw = 0;
        for (int i = 7; i >= 0; i--)
            s->mbsw = s->mbsw << 8 | buf[i];
        s->mbsw_valid = true;
    } else if (!s->wake_failed) {
        s->wake_failed = HV_S2R_SMC_STEP_MBSW;
    }
    if (!command(s, io, &c, SMC_WRITE_KEY, KEY_MBSE, 4, MBSE_WAKA, &s->waka_sent)) {
        s->wake_failed = HV_S2R_SMC_STEP_WAKA;
        goto out;
    }
    if (s->pmvc_sent) {
        gap(s, io, &c, HV_S2R_SMC_WAKE_PMVC_US);
        if (!command(s, io, &c, SMC_WRITE_KEY, KEY_PMVC, 4, HV_S2R_SMC_PMVC_WAKE,
                     &s->pmvc_back_sent))
            s->wake_failed = HV_S2R_SMC_STEP_PMVC_BACK;
    }
out:
    s->late = s->pending;
    s->wake_us = c.us;
}
