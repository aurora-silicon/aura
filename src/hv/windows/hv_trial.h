/* SPDX-License-Identifier: MIT */

#ifndef HV_TRIAL_H
#define HV_TRIAL_H

#include "../../types.h"

/*
 * A bounded trial of a standalone Windows boot, for a Mac nobody is watching.
 *
 * aura-try (chainload.c) boots an image once and leaves the next boot on the configured one, and
 * every aura stage of it runs under the trial watchdog. Windows does not feed that watchdog, so
 * the guest is normally entered with it off and a hang in Windows lasts until somebody holds the
 * power button. A payload line wintrial=<seconds> keeps it on instead, in a trial boot only:
 *
 *  - the host tick re-arms it, so it also ends a session whose host tick has stopped;
 *  - after <seconds> the guest is stopped and the Mac restarts by the path of a SYSTEM_RESET, with
 *    the guest's NVMe controller shut down first;
 *  - SYSTEM_OFF closes everything as for a power-off, then restarts, so that the Mac comes back.
 *
 * A sleep of the SoC does not count towards <seconds> (hv_trial_slept()): CNTPCT runs through it on
 * T8142, and a limit that passed meanwhile ended the session with the first tick after the wake,
 * before the guest ran again (J815, twice on 2026-12-25).  So that nobody waits for hours, a sleep
 * in a trial is short, and only so much of them is taken off.
 *
 * The exit note (pmu_counter.h) tells the three endings apart. Without the line, or in a boot that
 * is not a trial, nothing changes.
 */
#define HV_TRIAL_MIN_S 60
#define HV_TRIAL_MAX_S 3600
/* The watchdog's period, and how often the tick re-arms it: one late tick must not end a trial. */
#define HV_TRIAL_WDT_S  90
#define HV_TRIAL_FEED_S 10
/* The period once the guest asked for its end, or a fault ended it. Each differs from the one
 * above, so that the time the Mac was away also tells which of the three ended the session. */
#define HV_TRIAL_EXIT_S  60
#define HV_TRIAL_FAULT_S 30
/* A host tick (1 Hz) this late, or the hypervisor lock taken this long, is a stuck CPU. */
#define HV_TRIAL_STUCK_S 5
/* The longest a sleep of the SoC gets, and how much of all of them the limit is moved by. */
#define HV_TRIAL_SLEEP_S     600
#define HV_TRIAL_SLEEP_MIN_S 30
#define HV_TRIAL_SLEEP_ALL_S 1800

enum hv_trial_event {
    HV_TRIAL_NOTHING,
    HV_TRIAL_FEED,     /* re-arm the watchdog */
    HV_TRIAL_DEADLINE, /* once: end the session */
};

struct hv_trial {
    bool active;
    bool ending;
    u64 deadline; /* 0: at the next tick, whatever else happens */
    u64 next_feed;
    u64 slept; /* what the deadline was moved by */
};

/* A plain number of at most five digits, or 0; @s goes behind it. */
static inline u32 hv_trial_number(const char **s)
{
    u32 v = 0;

    for (int digits = 0; **s >= '0' && **s <= '9' && digits < 5; (*s)++, digits++)
        v = v * 10 + (u32)(**s - '0');
    return v;
}

/*
 * wintrial=<seconds>[,<seconds of one sleep>]: 0 for anything but plain numbers in range.  With
 * shorter sleeps a trial goes through several of them in one standby.
 */
static inline u32 hv_trial_parse(const char *s)
{
    u32 v = hv_trial_number(&s);

    if (*s == ',') {
        s++;
        u32 sleep = hv_trial_number(&s);
        if (sleep < HV_TRIAL_SLEEP_MIN_S || sleep > HV_TRIAL_SLEEP_S)
            return 0;
    }
    if ((*s && *s != '\n') || v < HV_TRIAL_MIN_S || v > HV_TRIAL_MAX_S)
        return 0;
    return v;
}

/* The second number, for a line that hv_trial_parse() takes; else the longest. */
static inline u32 hv_trial_parse_sleep(const char *s)
{
    if (!hv_trial_parse(s))
        return HV_TRIAL_SLEEP_S;
    (void)hv_trial_number(&s);
    if (*s != ',')
        return HV_TRIAL_SLEEP_S;
    s++;
    return hv_trial_number(&s);
}

static inline void hv_trial_begin(struct hv_trial *t, u64 now, u64 freq, u32 seconds)
{
    t->active = seconds != 0 && freq != 0;
    t->ending = false;
    t->deadline = now + seconds * freq;
    t->next_feed = now + HV_TRIAL_FEED_S * freq;
    t->slept = 0;
}

/* The SoC slept, and the counter the deadline is in moved by @moved meanwhile. */
static inline void hv_trial_slept(struct hv_trial *t, u64 moved, u64 freq)
{
    u64 room = HV_TRIAL_SLEEP_ALL_S * freq - t->slept;

    if (!t->active || t->ending || !t->deadline || (s64)moved <= 0)
        return;
    if (moved > room)
        moved = room;
    t->slept += moved;
    t->deadline += moved;
}

/* Once the session ends, by itself or at the deadline, the exit path owns the watchdog. */
static inline enum hv_trial_event hv_trial_step(struct hv_trial *t, u64 now, u64 freq)
{
    if (!t->active || t->ending)
        return HV_TRIAL_NOTHING;
    if (now >= t->deadline) {
        t->ending = true;
        return HV_TRIAL_DEADLINE;
    }
    if (now < t->next_feed)
        return HV_TRIAL_NOTHING;
    t->next_feed = now + HV_TRIAL_FEED_S * freq;
    return HV_TRIAL_FEED;
}

/* payload.c: the wintrial= line. */
void hv_windows_set_trial(u32 seconds, u32 sleep_seconds);

#endif
