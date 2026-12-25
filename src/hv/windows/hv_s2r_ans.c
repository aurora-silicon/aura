/* SPDX-License-Identifier: MIT */
/* The SSD's coprocessor across a sleep of the SoC: see hv_s2r_ans.h for the list of failures. */

#include "hv_s2r_ans.h"

#define ANS_MSG(type, state) (((uint64_t)(type) << HV_S2R_ANS_TYPE_SHIFT) | (uint64_t)(state))

enum hv_s2r_ans_check hv_s2r_ans_check(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io,
                                       bool have)
{
    uint32_t cc, csts, control, status;

    s->checked = false; /* a refusal takes back an earlier OK */
    if (!have)
        return HV_S2R_ANS_NO_ANS; /* 1 */
    if (!io->powered(io->ctx))
        return HV_S2R_ANS_OFF; /* 2 */

    cc = io->nvme_r32(io->ctx, HV_S2R_ANS_CC);
    csts = io->nvme_r32(io->ctx, HV_S2R_ANS_CSTS);
    if (io->faulted(io->ctx))
        return HV_S2R_ANS_FAULT; /* 6 */
    s->cc = cc;
    s->csts = csts;
    if (csts & HV_S2R_ANS_CSTS_CFS)
        return HV_S2R_ANS_FATAL; /* 3 */
    if (!(cc & HV_S2R_ANS_CC_EN) || (cc & HV_S2R_ANS_CC_SHN) != HV_S2R_ANS_CC_SHN_SUSPEND ||
        (csts & HV_S2R_ANS_CSTS_SHST) != HV_S2R_ANS_CSTS_SHST_DONE)
        return HV_S2R_ANS_NOT_SHUT; /* 3 */

    control = io->cpu_r32(io->ctx, HV_S2R_ANS_CPU_CONTROL);
    status = io->cpu_r32(io->ctx, HV_S2R_ANS_CPU_STATUS);
    if (io->faulted(io->ctx))
        return HV_S2R_ANS_FAULT; /* 6 */
    s->control = control;
    s->status = status;
    if (!(control & HV_S2R_ANS_CPU_CONTROL_RUN))
        return HV_S2R_ANS_NOT_RUNNING; /* 4 */

    if (!hv_s2r_ans_drain(s, io))
        return io->faulted(io->ctx) ? HV_S2R_ANS_FAULT : HV_S2R_ANS_BUSY; /* 5 */

    hv_s2r_ans_arm(s);
    return HV_S2R_ANS_OK;
}

void hv_s2r_ans_arm(struct hv_s2r_ans *s)
{
    s->checked = true;
    s->stopped = false; /* 14: a new sleep; an earlier stop's mark must not skip this one's */
}

/* What the stop waits for, as the messages come in */
struct ans_wait {
    bool ap_acked;      /* an AP acknowledgment read IDLE */
    bool iop_requested; /* only acknowledgments after this count (9) */
    bool iop_acked;
    uint32_t elapsed;
};

static void ans_queue_echo(struct hv_s2r_ans *s, uint64_t msg, uint32_t ep)
{
    if (s->echoes >= HV_S2R_ANS_ECHOES) {
        s->echoes_dropped++; /* 8 */
        return;
    }
    s->echo[s->echoes] = msg;
    s->echo_ep[s->echoes] = ep;
    s->echoes++;
}

/* 7: one message waiting: an answer to the stop's own requests, or a notification to answer */
static void ans_take(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io, struct ans_wait *w,
                     uint64_t msg, uint32_t ep)
{
    uint32_t type = HV_S2R_ANS_TYPE(msg);

    s->seen++;
    if (ep == HV_S2R_ANS_EP_MGMT && type == HV_S2R_ANS_AP_PWR) {
        s->ap_state = HV_S2R_ANS_STATE(msg);
        if (s->ap_state == HV_S2R_ANS_PWR_IDLE)
            w->ap_acked = true;
    } else if (ep == HV_S2R_ANS_EP_MGMT && type == HV_S2R_ANS_IOP_PWR_ACK && w->iop_requested) {
        s->iop_state = HV_S2R_ANS_STATE(msg);
        w->iop_acked = true;
    } else if ((ep == HV_S2R_ANS_EP_SYSLOG && type == HV_S2R_ANS_SYSLOG_LOG) ||
               (ep == HV_S2R_ANS_EP_IOREPORT &&
                (type == HV_S2R_ANS_IOREPORT_NOTE1 || type == HV_S2R_ANS_IOREPORT_NOTE2)) ||
               (io->oslog_echo && ep == HV_S2R_ANS_EP_OSLOG &&
                HV_S2R_ANS_OSLOG_TYPE(msg) == HV_S2R_ANS_OSLOG_LOG)) {
        ans_queue_echo(s, msg, ep);
    } else {
        s->other++; /* nobody's; an IOP state from before the request is not the answer */
        s->other_msg = msg;
        s->other_ep = ep;
    }
}

static void ans_pay(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io)
{
    while (s->echoes && !io->faulted(io->ctx) && io->can_send(io->ctx)) {
        if (io->send(io->ctx, s->echo[0], s->echo_ep[0]))
            s->echoed++;
        else
            s->echoes_dropped++;
        for (uint32_t i = 1; i < s->echoes; i++) {
            s->echo[i - 1] = s->echo[i];
            s->echo_ep[i - 1] = s->echo_ep[i];
        }
        s->echoes--;
    }
}

/* 7: read everything waiting, answer the notifications in order as room allows */
static void ans_pump(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io, struct ans_wait *w)
{
    uint64_t msg;
    uint32_t ep;

    for (unsigned int i = 0; i < 64 && io->can_recv(io->ctx) && io->recv(io->ctx, &msg, &ep); i++) {
        if (io->faulted(io->ctx))
            return;
        ans_take(s, io, w, msg, ep);
    }
    ans_pay(s, io);
}

bool hv_s2r_ans_drain(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io)
{
    struct ans_wait w = {0};
    uint64_t msg;
    uint32_t ep;

    s->echoes = s->other = 0;
    /* one at a time: with no room for its answer, a message stays where it is */
    for (unsigned int i = 0; i < 64 && io->can_send(io->ctx) && io->can_recv(io->ctx); i++) {
        if (!io->recv(io->ctx, &msg, &ep) || io->faulted(io->ctx))
            return false;
        ans_take(s, io, &w, msg, ep);
        if (s->other)
            return false;
        ans_pay(s, io);
    }
    return !s->echoes && !io->can_recv(io->ctx) && io->can_send(io->ctx) && !io->faulted(io->ctx);
}

static void ans_delay(const struct hv_s2r_ans_io *io, struct ans_wait *w)
{
    io->delay_us(io->ctx, HV_S2R_ANS_POLL_US);
    w->elapsed += HV_S2R_ANS_POLL_US;
}

/* 8: room for a request, once the echoes owed have gone ahead of it */
static bool ans_wait_room(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io, struct ans_wait *w)
{
    for (uint32_t waited = 0;; waited += HV_S2R_ANS_POLL_US) {
        ans_pump(s, io, w);
        if (io->faulted(io->ctx))
            return false;
        if (!s->echoes && io->can_send(io->ctx))
            return true;
        if (waited >= HV_S2R_ANS_ROOM_US)
            return false;
        ans_delay(io, w);
    }
}

static bool ans_wait_ack(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io, struct ans_wait *w,
                         const bool *acked)
{
    for (uint32_t waited = 0;; waited += HV_S2R_ANS_POLL_US) {
        ans_pump(s, io, w);
        if (*acked)
            return true;
        if (io->faulted(io->ctx))
            return false;
        if (waited >= HV_S2R_ANS_ACK_US)
            return false;
        ans_delay(io, w);
    }
}

static enum hv_s2r_ans_stop_error ans_request(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io,
                                              struct ans_wait *w)
{
    if (!ans_wait_room(s, io, w))
        return HV_S2R_ANS_STOP_AP_ROOM;
    if (!io->send(io->ctx, ANS_MSG(HV_S2R_ANS_AP_PWR, HV_S2R_ANS_PWR_IDLE), HV_S2R_ANS_EP_MGMT))
        return HV_S2R_ANS_STOP_AP_SEND;
    if (!ans_wait_ack(s, io, w, &w->ap_acked))
        return HV_S2R_ANS_STOP_AP_ACK; /* 9: no IOP request without the AP's idle */

    if (!ans_wait_room(s, io, w))
        return HV_S2R_ANS_STOP_IOP_ROOM;
    w->iop_requested = true;
    if (!io->send(io->ctx, ANS_MSG(HV_S2R_ANS_IOP_PWR, HV_S2R_ANS_PWR_IDLE), HV_S2R_ANS_EP_MGMT))
        return HV_S2R_ANS_STOP_IOP_SEND;
    if (!ans_wait_ack(s, io, w, &w->iop_acked))
        return HV_S2R_ANS_STOP_IOP_ACK;
    if (s->iop_state != HV_S2R_ANS_PWR_IDLE)
        return HV_S2R_ANS_STOP_IOP_STATE;

    /* 10: the coprocessor reads stopped and idle */
    for (uint32_t waited = 0;; waited += HV_S2R_ANS_POLL_US) {
        s->status = io->cpu_r32(io->ctx, HV_S2R_ANS_CPU_STATUS);
        if (io->faulted(io->ctx))
            return HV_S2R_ANS_STOP_NOT_DOWN;
        if ((s->status & HV_S2R_ANS_CPU_STATUS_DOWN) == HV_S2R_ANS_CPU_STATUS_DOWN)
            return HV_S2R_ANS_STOP_OK;
        if (waited >= HV_S2R_ANS_DOWN_US)
            return HV_S2R_ANS_STOP_NOT_DOWN;
        ans_delay(io, w);
    }
}

bool hv_s2r_ans_idle(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io)
{
    struct ans_wait w = {0};

    if (s->stopped)
        return false; /* 13: twice; the first's report stays */
    if (!s->checked) {
        s->stop_error = HV_S2R_ANS_STOP_NOT_CHECKED; /* 13 */
        return false;
    }
    s->checked = false;
    s->echoes = 0;
    s->seen = s->echoed = s->other = s->echoes_dropped = 0;
    s->ap_state = s->iop_state = 0;
    s->faulted = false;
    s->woke_off = false;

    s->stop_error = ans_request(s, io, &w); /* 8: the first wait that ran out */
    s->echoes_dropped += s->echoes;         /* 8: owed when the waiting ended */
    s->echoes = 0;
    s->stop_us = w.elapsed;
    return true;
}

void hv_s2r_ans_stop(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io)
{
    uint32_t control;

    if (!hv_s2r_ans_idle(s, io))
        return;
    /* 8: whatever it answered, the end still runs.  11: nothing more taken from it, then its CPU
     * stopped */
    io->recv_enable(io->ctx, false);
    for (int i = 0; i < 2; i++) {
        control = io->cpu_r32(io->ctx, HV_S2R_ANS_CPU_CONTROL);
        io->cpu_w32(io->ctx, HV_S2R_ANS_CPU_CONTROL, control & ~HV_S2R_ANS_CPU_CONTROL_RUN);
    }
    s->status = io->cpu_r32(io->ctx, HV_S2R_ANS_CPU_STATUS);
    s->faulted = io->faulted(io->ctx); /* 12 */
    s->stopped = true;
}

void hv_s2r_ans_woke(struct hv_s2r_ans *s, const struct hv_s2r_ans_io *io)
{
    if (!s->stopped)
        return; /* 14: only after a stop */
    s->stopped = false;
    s->woke_off = !io->powered(io->ctx);
    if (!s->woke_off) /* never behind a domain that is off */
        io->recv_enable(io->ctx, true);
}
