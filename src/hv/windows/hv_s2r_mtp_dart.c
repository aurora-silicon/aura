// SPDX-License-Identifier: MIT
/*
 * The MTP's DART across a sleep of the SoC: see hv_s2r_mtp_dart.h, whose numbers these are.
 * On the boot core, every other core off, before the commit and on the way back.
 */

#include "hv_s2r_mtp_dart.h"

static void hv_s2r_mtp_dart_read(const struct hv_s2r_mtp_dart_io *io, uint32_t sid,
                                 struct hv_s2r_mtp_dart *d)
{
    d->sid = sid;
    d->enable =
        io->r32(io->ctx, HV_S2R_MTP_DART_ENABLE + 4 * (sid / 32)) & (uint32_t)(1ULL << (sid % 32));
    d->tcr = io->r32(io->ctx, HV_S2R_MTP_DART_TCR + 4 * sid);
    d->ttbr = io->r32(io->ctx, HV_S2R_MTP_DART_TTBR + 4 * sid);
}

enum hv_s2r_mtp_save hv_s2r_mtp_dart_save(struct hv_s2r_mtp_dart *d,
                                          const struct hv_s2r_mtp_dart_io *io, uint32_t sid,
                                          bool rests, bool busy)
{
    bool running, message, flushing;

    d->taken = false; /* 9 */
    if (!rests)
        return HV_S2R_MTP_SAVE_AWAKE;
    if (busy)
        return HV_S2R_MTP_SAVE_BUSY;

    running = io->cpu_running(io->ctx);
    message = io->message(io->ctx);
    flushing = io->r32(io->ctx, HV_S2R_MTP_DART_TLB_CMD) & HV_S2R_MTP_DART_TLB_CMD_BUSY;
    hv_s2r_mtp_dart_read(io, sid, d);
    if (io->faulted(io->ctx))
        return HV_S2R_MTP_SAVE_FAULT;
    /* ENABLE is only compared: that it reads back on this DART is not known from Linux */
    if (!running || flushing || d->tcr != HV_S2R_MTP_DART_TCR_TRANSLATE ||
        !(d->ttbr & HV_S2R_MTP_DART_TTBR_VALID))
        return HV_S2R_MTP_SAVE_NOT_LIVE;
    if (message)
        return HV_S2R_MTP_SAVE_BUSY;
    d->taken = true;
    return HV_S2R_MTP_SAVE_OK;
}

enum hv_s2r_mtp_woke hv_s2r_mtp_dart_woke(struct hv_s2r_mtp_dart *d,
                                          const struct hv_s2r_mtp_dart_io *io)
{
    struct hv_s2r_mtp_dart now = {0};
    uint32_t cmd, us;
    bool running;

    if (!d->taken)
        return HV_S2R_MTP_WOKE_KEPT;
    d->taken = false;

    hv_s2r_mtp_dart_read(io, d->sid, &now);
    if (io->faulted(io->ctx))
        return HV_S2R_MTP_WOKE_FAULT;
    if (now.enable != d->enable || now.tcr != d->tcr || now.ttbr != d->ttbr)
        return HV_S2R_MTP_WOKE_LOST;
    running = io->cpu_running(io->ctx);
    if (io->faulted(io->ctx))
        return HV_S2R_MTP_WOKE_FAULT;
    if (!running)
        return HV_S2R_MTP_WOKE_STOPPED;

    io->w32(io->ctx, HV_S2R_MTP_DART_TLB_CMD, HV_S2R_MTP_DART_TLB_CMD_SID | d->sid);
    for (us = 0;; us++) {
        cmd = io->r32(io->ctx, HV_S2R_MTP_DART_TLB_CMD);
        if (io->faulted(io->ctx))
            return HV_S2R_MTP_WOKE_FAULT;
        if (!(cmd & HV_S2R_MTP_DART_TLB_CMD_BUSY))
            return HV_S2R_MTP_WOKE_KEPT;
        if (us == HV_S2R_MTP_DART_TLBI_US)
            return HV_S2R_MTP_WOKE_TLB;
        io->delay_us(io->ctx, 1);
    }
}
