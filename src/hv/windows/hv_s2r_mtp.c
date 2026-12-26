// SPDX-License-Identifier: MIT
/*
 * The MTP's AP power notices around a sleep of the SoC: see hv_s2r_mtp.h.  Called by the MTP
 * poller only, under its busy flag, after its service of the mailbox; nothing here waits.
 */

#include "hv_s2r_mtp.h"

static void hv_s2r_mtp_answered(struct hv_s2r_mtp *m, uint64_t now)
{
    uint64_t d = now - m->sent_us;

    m->answer_us = d > UINT32_MAX ? UINT32_MAX : (uint32_t)d;
}

void hv_s2r_mtp_tick(struct hv_s2r_mtp *m, const struct hv_s2r_mtp_io *io, uint32_t want)
{
    uint32_t count = m->seen, state = m->state;
    uint64_t now;
    bool fresh;

    io->answers(io->ctx, &count, &state);
    now = io->now_us(io->ctx);
    fresh = count != m->seen;
    m->seen = count;
    m->state = state;
    m->want = want;

    if (m->idle_waiting) {
        if (fresh) {
            m->idle_waiting = false;
            hv_s2r_mtp_answered(m, now);
            if (state == HV_S2R_MTP_STATE_IDLE) {
                m->idle = true;
            } else {
                /* 1: Linux's -EINVAL, an idle notice that went unanswered */
                m->wrong++;
                m->pending = true;
            }
        } else if (now - m->sent_us >= HV_S2R_MTP_ANSWER_US) {
            m->idle_waiting = false; /* 1, 5 */
            m->unanswered++;
            m->pending = true;
        }
    } else if (m->on_waiting) {
        if (fresh) {
            m->on_waiting = false;
            hv_s2r_mtp_answered(m, now);
            if (state != HV_S2R_MTP_STATE_ON) {
                m->wrong++;
                /* Do not send another AP IDLE until an ON ack confirms the MTP is awake. */
                m->pending = true;
            }
        } else if (now - m->sent_us >= HV_S2R_MTP_ANSWER_US) {
            m->on_waiting = false; /* 5: sent once, as in Linux */
            m->unanswered++;
            m->pending = true;
        }
    } else if (m->pending && fresh) {
        /* 1: a late answer landed after the previous notice timed out or was wrong */
        if (state == HV_S2R_MTP_STATE_IDLE) {
            m->pending = false;
            m->idle = true;
            m->late++;
        } else if (state == HV_S2R_MTP_STATE_ON) {
            m->pending = false;
            m->idle = false;
        }
    }

    if (m->idle_waiting || m->on_waiting || m->pending)
        return;

    if (want == HV_S2R_MTP_WANT_IDLE) {
        if (m->idle)
            return;
        if (!io->send(io->ctx, false)) {
            m->send_failed++; /* 6 */
            return;
        }
        m->idle_waiting = true;
        m->sent_us = now;
        m->idles++;
        return;
    }

    /* 2, 3: anything but idle wanted, and the MTP idle: AP on */
    if (!m->idle)
        return;
    if (!io->send(io->ctx, true)) {
        m->send_failed++; /* 6 */
        return;
    }
    m->idle = false;
    m->on_waiting = true;
    m->sent_us = now;
    m->ons++;
}
