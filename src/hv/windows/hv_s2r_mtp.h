/* SPDX-License-Identifier: MIT */
/*
 * The MTP's part of a sleep of the SoC under Windows: the AP power notice, idle before the sleep
 * and on after it.  Follows the Linux RTKit helper's sleep notices for the M5's MTP
 * (drivers/soc/apple/rtkit-helper.c, apple_rtkit_helper_ap_idle() and _ap_on(), with
 * apple_rtkit_ap_power() and apple_rtkit_is_running() in rtkit.c; GPL-2.0-only OR MIT).
 *
 * aura owns the MTP's RTKit session under Windows (mtp_handoff.c); Windows owns its DockChannel,
 * the keyboard and the trackpad.  So the notice is aura's to send, and the guest's MTP driver asks
 * for it: AURASTBY op 8 (HV_STANDBY_CTL_SOC_MTP_AP_POWER, hv.h) only records what the guest wants
 * and returns where things stand; hv_s2r_mtp_tick(), from the MTP poller, does the rest:
 *
 *     guest: op 8 IDLE          the guest's other devices have voted; the MTP is told last
 *       tick: AP idle out, its answer taken by the poller's service of the mailbox
 *     guest: op 8 STATUS        until IDLE (or PENDING: no sleep), then HOST_STATE SLEEP, its vote
 *   -- sleep, wake; or a revoke, an input frame, no commit --
 *     guest: op 8 ON            then HOST_STATE AWAKE
 *       tick: AP on out
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. A second AP idle while the first is unanswered: T8142's MTP asserts ("Invalid AP power") and
 *     takes the keyboard and trackpad with it until a reboot.  An idle notice gets no other idle
 *     after it until it is answered and an AP on has gone out.  One unanswered within
 *     HV_S2R_MTP_ANSWER_US, or answered with another state, sets @pending: no idle is sent and
 *     the word says PENDING (no sleep) until the power state the MTP last reported is no longer
 *     on (apple_rtkit_is_running()); then it counts as answered late, as in Linux.
 *  2. The late answer comes while Windows is awake: the MTP sits in AP idle with nobody asking
 *     for it back.  Linux looks again only at the next sleep; here each tick looks, and sends
 *     AP on whenever the guest does not want idle (as Linux's sleep end does).
 *  3. The guest idles the MTP and never asks for it back (a crash, a driver unload, a lost
 *     revoke).  The standby epoch's end, which is never refused, takes the guest's wish back
 *     (hv_windows_mtp_ap_power() with ON, from AURASTBY EXIT), so the next tick sends AP on.
 *     A reboot of the guest stops the MTP's CPU anyway (hv_windows_mtp_stop()).
 *  4. Two senders on one mailbox: the poller's service answers the MTP's own requests.  Only the
 *     tick sends, called by the poller under its busy flag right after its service; op 8 never
 *     touches the mailbox and never waits.
 *  5. A dead or slow MTP holds a CPU: nothing here waits.  A notice not answered within
 *     HV_S2R_MTP_ANSWER_US (Linux's handshake timeout) is given up on (1 for idle; an AP on is
 *     sent once, as in Linux, and counted).  The word carries the last answer's delay, so the
 *     first runs can show how near the bound it comes.
 *  6. The mailbox does not take the notice: nothing went out, nothing is marked, the next tick
 *     tries again.
 *  7. An idle MTP sends a management message the session had no case for (IDLE_NOTIFY, type 0xc,
 *     which Linux only logs): the Windows-mode RTKit failed the session for it, which aborts the
 *     guest.  rtkit.c now takes and counts it.
 *  8. No MTP of aura's (no handoff, a failed one, or another path): op 8 answers 0 and the tick
 *     never runs.  An idle wanted outside a standby epoch, or without winsleep=5, is refused (0)
 *     and changes nothing.
 *  9. Not handled here: the MTP and dart-mtp across the commit, hv_s2r_mtp_dart.h.  The SoC
 *     sleep refuses (EL2_USER, hv_soc_sleep.c) while aura's MTP is in any state but this idle.
 * 10. A key pressed while the MTP is in AP idle: what the firmware delivers is not known.  The
 *     guest's driver asks for ON on any input frame.
 */

#ifndef HV_S2R_MTP_H
#define HV_S2R_MTP_H

#include <stdbool.h>
#include <stdint.h>

/* RTKit's AP power states (apple_rtkit_pwr_state in Linux). */
#define HV_S2R_MTP_STATE_IDLE 0x201
#define HV_S2R_MTP_STATE_ON   0x20

/* Linux's handshake timeout (APPLE_RTKIT_HANDSHAKE_TIMEOUT_MS). */
#define HV_S2R_MTP_ANSWER_US 1000000

/* What the guest asks of op 8 (its x2). */
enum hv_s2r_mtp_want {
    HV_S2R_MTP_WANT_STATUS = 0, /* nothing; the word only */
    HV_S2R_MTP_WANT_IDLE = 1,
    HV_S2R_MTP_WANT_ON = 2,
};

/* The MTP's mailbox, as the poller has it.  Plain functions, so a host test can stand in. */
struct hv_s2r_mtp_io {
    void *ctx;
    bool (*send)(void *ctx, bool on); /* false: the mailbox did not take it */
    /* the number of AP power answers so far and the state the last one gave */
    void (*answers)(void *ctx, uint32_t *count, uint32_t *state);
    uint64_t (*now_us)(void *ctx);
};

struct hv_s2r_mtp {
    uint32_t want; /* enum hv_s2r_mtp_want: what the tick last acted on */

    bool idle;         /* the idle notice answered with idle, no AP on sent since */
    bool idle_waiting; /* the idle notice out, not answered, within the bound */
    bool on_waiting;   /* the AP on out, not answered, within the bound */
    bool pending;      /* 1: an idle notice the MTP may still hold; no other goes out */

    uint32_t seen;  /* answers counted when last looked */
    uint32_t state; /* the last state answered */
    uint64_t sent_us;
    uint32_t answer_us; /* the last answer's delay */

    uint32_t idles, ons, late, wrong, unanswered, send_failed;
};

/* The word op 8 returns (x0).  0 is a refusal; HV_S2R_MTP_WORD_ACCEPTED is set otherwise. */
#define HV_S2R_MTP_WORD_IDLE       (1ULL << 0) /* answered idle: the guest may vote */
#define HV_S2R_MTP_WORD_WAITING    (1ULL << 1) /* a notice out, not answered yet */
#define HV_S2R_MTP_WORD_PENDING    (1ULL << 2) /* 1: no sleep, nothing sent, until it lands */
#define HV_S2R_MTP_WORD_WANT       4           /* 2 bits: the wish the tick last acted on */
#define HV_S2R_MTP_WORD_WRONG      8           /* 8 bits, at most 255 */
#define HV_S2R_MTP_WORD_UNANSWERED 16          /* 8 bits, at most 255 */
#define HV_S2R_MTP_WORD_LATE       24          /* 8 bits, at most 255 */
#define HV_S2R_MTP_WORD_ANSWER_MS  32          /* 16 bits: the last answer's delay, ms */
#define HV_S2R_MTP_WORD_ACCEPTED   (1ULL << 63)

static inline uint64_t hv_s2r_mtp_cap8(uint32_t v)
{
    return v > 255 ? 255 : v;
}

static inline uint64_t hv_s2r_mtp_word(const struct hv_s2r_mtp *m)
{
    uint64_t w = HV_S2R_MTP_WORD_ACCEPTED;
    uint32_t ms = m->answer_us / 1000;

    if (m->idle)
        w |= HV_S2R_MTP_WORD_IDLE;
    if (m->idle_waiting || m->on_waiting)
        w |= HV_S2R_MTP_WORD_WAITING;
    if (m->pending)
        w |= HV_S2R_MTP_WORD_PENDING;
    w |= (uint64_t)(m->want & 3) << HV_S2R_MTP_WORD_WANT;
    w |= hv_s2r_mtp_cap8(m->wrong) << HV_S2R_MTP_WORD_WRONG;
    w |= hv_s2r_mtp_cap8(m->unanswered) << HV_S2R_MTP_WORD_UNANSWERED;
    w |= hv_s2r_mtp_cap8(m->late) << HV_S2R_MTP_WORD_LATE;
    w |= (uint64_t)(ms > 0xffff ? 0xffff : ms) << HV_S2R_MTP_WORD_ANSWER_MS;
    return w;
}

/* @want: enum hv_s2r_mtp_want, the guest's last IDLE or ON (STATUS changes nothing). */
void hv_s2r_mtp_tick(struct hv_s2r_mtp *m, const struct hv_s2r_mtp_io *io, uint32_t want);

/* Whether the guest's wish may be taken: an idle only inside a standby epoch with winsleep=5. */
static inline bool hv_s2r_mtp_want_ok(uint32_t want, bool epoch, bool soc_ready)
{
    if (want == HV_S2R_MTP_WANT_IDLE)
        return epoch && soc_ready;
    return want == HV_S2R_MTP_WANT_ON || want == HV_S2R_MTP_WANT_STATUS;
}

#endif
