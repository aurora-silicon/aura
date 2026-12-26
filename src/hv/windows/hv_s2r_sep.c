// SPDX-License-Identifier: MIT
/*
 * The SEP across a sleep of the SoC: see hv_s2r_sep.h, whose numbers these are.  On the boot
 * core, every other core off, before the commit and on the way back.
 */

#include "hv_s2r_sep.h"

/* What the ADT's tunables of dart-sep set on this SoC: kept as they are, not known by value. */
static const uint16_t hv_s2r_sep_tuned[HV_S2R_SEP_TUNED] = {0x20c, 0x220, 0x224,
                                                            0x300, 0x308, 0x310};

static void hv_s2r_sep_dart_read(const struct hv_s2r_sep_io *io, struct hv_s2r_sep_dart *d)
{
    d->protect = io->dart_r32(io->ctx, HV_S2R_SEP_DART_PROTECT);
    d->enable = io->dart_r32(io->ctx, HV_S2R_SEP_DART_ENABLE) & ((1U << HV_S2R_SEP_STREAMS) - 1);
    for (uint32_t sid = 0; sid < HV_S2R_SEP_STREAMS; sid++) {
        d->tcr[sid] = io->dart_r32(io->ctx, HV_S2R_SEP_DART_TCR(sid));
        d->ttbr[sid] = io->dart_r32(io->ctx, HV_S2R_SEP_DART_TTBR(sid));
    }
    for (uint32_t i = 0; i < HV_S2R_SEP_TUNED; i++)
        d->tuned[i] = io->dart_r32(io->ctx, hv_s2r_sep_tuned[i]);
}

/* 2 */
static bool hv_s2r_sep_quiet(const struct hv_s2r_sep *s, const struct hv_s2r_sep_io *io)
{
    return !s->carried && !io->can_recv(io->ctx) && io->can_send(io->ctx);
}

/* 6 */
static void hv_s2r_sep_keep(struct hv_s2r_sep *s, const struct hv_s2r_sep_msg *m)
{
    if (s->carried == HV_S2R_SEP_CARRY) {
        s->dropped++;
        return;
    }
    s->carry[(s->carry_first + s->carried++) % HV_S2R_SEP_CARRY] = *m;
}

bool hv_s2r_sep_pop(struct hv_s2r_sep *s, struct hv_s2r_sep_msg *m)
{
    if (!s->carried)
        return false;
    *m = s->carry[s->carry_first];
    s->carry_first = (s->carry_first + 1) % HV_S2R_SEP_CARRY;
    s->carried--;
    return true;
}

enum hv_s2r_sep_stop hv_s2r_sep_save(struct hv_s2r_sep *s, const struct hv_s2r_sep_io *io,
                                     bool have)
{
    const struct hv_s2r_sep_dart *d = &s->dart;
    bool quiet;

    s->saved = s->asleep = false;
    if (!have)
        return HV_S2R_SEP_NO_SEP;
    if (s->lost)
        return HV_S2R_SEP_LOST;

    s->ps = io->ps_r32(io->ctx);
    if (io->faulted(io->ctx))
        return HV_S2R_SEP_FAULT;
    if (s->ps & HV_S2R_SEP_PS_DEV_DISABLE)
        return HV_S2R_SEP_NOT_LIVE;
    quiet = hv_s2r_sep_quiet(s, io);
    hv_s2r_sep_dart_read(io, &s->dart);
    if (io->faulted(io->ctx))
        return HV_S2R_SEP_FAULT;
    if ((d->protect & HV_S2R_SEP_DART_PROTECT_LOCK) || !(d->enable & 1) ||
        d->tcr[0] != HV_S2R_SEP_DART_TCR_TRANSLATE || !(d->ttbr[0] & HV_S2R_SEP_DART_TTBR_VALID))
        return HV_S2R_SEP_NOT_LIVE;
    if (!quiet)
        return HV_S2R_SEP_BUSY;
    s->saved = true;
    return HV_S2R_SEP_STOPPED;
}

static enum hv_s2r_sep_stop hv_s2r_sep_stop_lost(struct hv_s2r_sep *s)
{
    s->lost = true;
    return HV_S2R_SEP_LOST;
}

enum hv_s2r_sep_stop hv_s2r_sep_stop(struct hv_s2r_sep *s, const struct hv_s2r_sep_io *io)
{
    const struct hv_s2r_sep_msg sleep = {.lo = HV_S2R_SEP_MSG_SLEEP};
    struct hv_s2r_sep_msg m;
    bool answered = false, quiet;
    uint32_t us;

    if (!s->saved)
        return HV_S2R_SEP_NOT_LIVE;
    s->saved = false;
    quiet = hv_s2r_sep_quiet(s, io);
    if (io->faulted(io->ctx))
        return HV_S2R_SEP_FAULT;
    if (!quiet)
        return HV_S2R_SEP_BUSY;

    s->no_disable = false;
    s->answer = 0;
    io->send(io->ctx, &sleep);
    for (us = 0;; us += HV_S2R_SEP_POLL_US) {
        /* 5: the power word first, then the mailbox only if the block is still there */
        s->ps = io->ps_r32(io->ctx);
        if (io->faulted(io->ctx) || (s->ps & HV_S2R_SEP_PS_DEV_DISABLE))
            return hv_s2r_sep_stop_lost(s);
        if (io->can_recv(io->ctx)) {
            io->recv(io->ctx, &m);
            if (io->faulted(io->ctx))
                return hv_s2r_sep_stop_lost(s);
            if ((m.lo & HV_S2R_SEP_REPLY_MASK) == HV_S2R_SEP_REPLY_SLEEP) {
                s->answer = m.lo;
                answered = true;
                break;
            }
            hv_s2r_sep_keep(s, &m);
        }
        if (us >= HV_S2R_SEP_WAIT_US)
            break;
        io->delay_us(io->ctx, HV_S2R_SEP_POLL_US);
    }
    s->answer_us = us;
    if (!answered || (s->answer & HV_S2R_SEP_REPLY_RESULT))
        return hv_s2r_sep_stop_lost(s);

    /* Nothing touches the mailbox after this until the wake. */
    io->recv_enable(io->ctx, false);
    for (us = 0;; us += HV_S2R_SEP_POLL_US) {
        s->ps = io->ps_r32(io->ctx);
        if (io->faulted(io->ctx))
            return hv_s2r_sep_stop_lost(s);
        if (s->ps & HV_S2R_SEP_PS_DEV_DISABLE)
            break;
        if (us >= HV_S2R_SEP_GRACE_US && !(s->ps & HV_S2R_SEP_PS_ACTUAL)) {
            s->no_disable = true;
            break;
        }
        if (us >= HV_S2R_SEP_WAIT_US)
            return hv_s2r_sep_stop_lost(s);
        io->delay_us(io->ctx, HV_S2R_SEP_POLL_US);
    }
    s->asleep = true;
    return HV_S2R_SEP_STOPPED;
}

static void hv_s2r_sep_put(struct hv_s2r_sep *s, const struct hv_s2r_sep_io *io, uint32_t offset,
                           uint32_t now, uint32_t saved)
{
    if (now == saved)
        return;
    io->dart_w32(io->ctx, offset, saved);
    s->restored++;
}

/* 8, 9 */
static enum hv_s2r_sep_woke hv_s2r_sep_dart_woke(struct hv_s2r_sep *s,
                                                 const struct hv_s2r_sep_io *io)
{
    const struct hv_s2r_sep_dart *was = &s->dart;
    struct hv_s2r_sep_dart now;
    uint32_t sid, us;

    s->restored = 0;
    hv_s2r_sep_dart_read(io, &now);
    if (io->faulted(io->ctx))
        return HV_S2R_SEP_WOKE_FAULT;
    for (uint32_t i = 0; i < HV_S2R_SEP_TUNED; i++)
        hv_s2r_sep_put(s, io, hv_s2r_sep_tuned[i], now.tuned[i], was->tuned[i]);
    for (sid = 0; sid < HV_S2R_SEP_STREAMS; sid++) {
        /* a stream of the firmware's that holds something is the firmware's */
        if (sid && (now.tcr[sid] || now.ttbr[sid]))
            continue;
        hv_s2r_sep_put(s, io, HV_S2R_SEP_DART_TTBR(sid), now.ttbr[sid], was->ttbr[sid]);
        hv_s2r_sep_put(s, io, HV_S2R_SEP_DART_TCR(sid), now.tcr[sid], was->tcr[sid]);
    }
    if (was->enable & ~now.enable) {
        io->dart_w32(io->ctx, HV_S2R_SEP_DART_ENABLE, was->enable);
        s->restored++;
    }
    if (s->restored) {
        hv_s2r_sep_dart_read(io, &now);
        if (io->faulted(io->ctx))
            return HV_S2R_SEP_WOKE_FAULT;
        if (now.tcr[0] != was->tcr[0] || now.ttbr[0] != was->ttbr[0] || (was->enable & ~now.enable))
            return HV_S2R_SEP_WOKE_DART;
    }

    for (sid = 0; sid < HV_S2R_SEP_STREAMS; sid++) {
        io->dart_w32(io->ctx, HV_S2R_SEP_DART_TLB_CMD, HV_S2R_SEP_DART_TLB_CMD_SID | sid);
        for (us = 0;; us++) {
            uint32_t cmd = io->dart_r32(io->ctx, HV_S2R_SEP_DART_TLB_CMD);

            if (io->faulted(io->ctx))
                return HV_S2R_SEP_WOKE_FAULT;
            if (!(cmd & HV_S2R_SEP_DART_TLB_CMD_BUSY))
                break;
            if (us == HV_S2R_SEP_TLBI_US)
                return HV_S2R_SEP_WOKE_TLB;
            io->delay_us(io->ctx, 1);
        }
    }
    return HV_S2R_SEP_WOKE;
}

static enum hv_s2r_sep_woke hv_s2r_sep_kick(struct hv_s2r_sep *s, const struct hv_s2r_sep_io *io)
{
    const struct hv_s2r_sep_msg kick = {.lo = HV_S2R_SEP_MSG_KICK};
    enum hv_s2r_sep_woke r;
    struct hv_s2r_sep_msg m;
    bool room;

    /* 7: on the AP's side nothing else of the SEP's may be touched before this */
    s->ps = io->ps_r32(io->ctx);
    if (io->faulted(io->ctx))
        return HV_S2R_SEP_WOKE_FAULT;
    if (s->ps & HV_S2R_SEP_PS_DEV_DISABLE)
        io->ps_w32(io->ctx, s->ps & ~HV_S2R_SEP_PS_DEV_DISABLE);

    r = hv_s2r_sep_dart_woke(s, io);
    if (r != HV_S2R_SEP_WOKE)
        return r;

    io->recv_enable(io->ctx, true);
    room = io->can_send(io->ctx);
    if (io->faulted(io->ctx))
        return HV_S2R_SEP_WOKE_FAULT;
    if (!room)
        return HV_S2R_SEP_WOKE_NO_ROOM;
    io->send(io->ctx, &kick);
    for (s->wake_us = 0;; s->wake_us += HV_S2R_SEP_POLL_US) {
        bool got = io->can_recv(io->ctx);

        if (got)
            io->recv(io->ctx, &m);
        if (io->faulted(io->ctx))
            return HV_S2R_SEP_WOKE_FAULT;
        if (got) {
            uint64_t what = m.lo & HV_S2R_SEP_WAKE_MASK;

            if (what == HV_S2R_SEP_WAKE_FIRST)
                s->seen |= 1;
            else if (what == HV_S2R_SEP_WAKE_SECOND)
                s->seen |= 2;
            else
                hv_s2r_sep_keep(s, &m);
            if (s->seen == 3)
                return HV_S2R_SEP_WOKE;
        }
        if (s->wake_us >= HV_S2R_SEP_WAKE_US)
            return HV_S2R_SEP_WOKE_SILENT;
        io->delay_us(io->ctx, HV_S2R_SEP_POLL_US);
    }
}

enum hv_s2r_sep_woke hv_s2r_sep_woke(struct hv_s2r_sep *s, const struct hv_s2r_sep_io *io)
{
    enum hv_s2r_sep_woke r;

    if (!s->asleep)
        return HV_S2R_SEP_WOKE;
    s->asleep = false; /* 12 */
    s->seen = 0;
    s->wake_us = 0;
    r = hv_s2r_sep_kick(s, io);
    if (r != HV_S2R_SEP_WOKE)
        s->lost = true;
    return r;
}
