/* SPDX-License-Identifier: MIT */
/*
 * The guest's time across a sleep of the SoC.  Windows does not know that it slept.  To it, the
 * sleep is one long idle wait, and its clocks have to say exactly that.  Whatever the hardware
 * counters did, each must:
 *  - never go back,
 *  - have moved by as much as the sleep lasted, by the PMU's clock, which runs through it.
 *
 * On T8142 the guest has two clocks:
 *  - Its physical counter is aura's get_ticks(): the 24 MHz alias, scaled to 1 GHz, plus
 *    timer_windows_offset.
 *  - Its virtual counter is the architectural CNTPCT minus CNTVOFF_EL2, which is aura's
 *    stolen_time and is written at every exit.
 * Both ran through the first sleep that was measured here (J815, 2026-12-25), as Linux finds on
 * the same SoC.  Still nothing is assumed.  Each counter is read before and after, and this module
 * works out, for each, what to add so that it moved by the sleep.
 *
 * Pure arithmetic: the caller reads the counters close to the PMU clock reads in
 * hv_s2r_t8142_commit (prepare() and finish()), and applies what is worked out here.
 *
 * Ways this can go wrong, and what is done about it:
 *
 *  1. The counter ran through the sleep, the usual case.  Then nothing is to change, and a
 *     correction that is only noise must not be made either: within the tolerance, nothing is
 *     added.
 *  2. The counter stopped, or was reset to near zero.  The guest's time would stand still or go
 *     back, its timers would not fire, and Windows would hang or bugcheck on a clock that went
 *     back.  The amount that brings it to "before + slept" is added.
 *  3. The counter ran, but at another rate than the PMU's clock says (a sleep with the 24 MHz
 *     source stopped part of the time).  Outside the tolerance it is corrected like 2.
 *  4. The PMU's clock could not be read after the wake, or went back, or says the sleep lasted
 *     longer than any alarm allows.  Then the length is not known.  A counter that moved forward
 *     is left as it is.  One that went back is brought to where it was before, as if the sleep
 *     took no time: time stands still across the sleep but never goes back.
 *  5. Overflow: the clocks are 48-bit 1/65536 s and 64-bit counters at up to a few GHz.  The
 *     arithmetic is done so that a sleep as long as HV_S2R_CLOCK_MAX_S cannot overflow, and
 *     every subtraction wraps as the counters do.
 *  6. The guest's physical timers compare against the architectural counter, which nothing can
 *     move, not against get_ticks().  After a correction of the first (2, 3) the two are apart
 *     for the rest of the boot.  The caller keeps by how much (hv_timer_skew, all sleeps
 *     together): a compare value the guest writes or reads after goes through it, the ones saved
 *     before the sleep are moved with the counter, and aura's own look at the guest's deadlines
 *     adds it.
 */

#ifndef HV_S2R_CLOCK_H
#define HV_S2R_CLOCK_H

#include <stdint.h>

#define HV_S2R_CLOCK_MAX_S 4000 /* longer than any alarm: HV_S2R_T8142_ALARM_MAX and the rest */

/* The two counters, read at one moment. */
struct hv_s2r_clock_mark {
    uint64_t counter; /* the architectural CNTPCT */
    uint64_t ticks;   /* get_ticks() */
};

enum hv_s2r_clock_flags {
    HV_S2R_CLOCK_COUNTER_FIXED = 1 << 0, /* CNTPCT did not move by the sleep */
    HV_S2R_CLOCK_TICKS_FIXED = 1 << 1,   /* get_ticks() did not */
    HV_S2R_CLOCK_NO_LENGTH = 1 << 2,     /* the PMU's clock did not tell the length (4) */
};

struct hv_s2r_clock {
    uint32_t flags;
    uint64_t slept;     /* in counter ticks, by the PMU's clock; 0 if not known */
    uint64_t virt_add;  /* to add to stolen_time (CNTVOFF_EL2), wrapping */
    uint64_t ticks_add; /* to add to timer_windows_offset, wrapping */
};

/*
 * @clock: the PMU's clock before and after, in 1/65536 s; @clock_ok: the second read worked.
 * @hz: the counters' frequency.
 */
void hv_s2r_clock_judge(struct hv_s2r_clock *k, const struct hv_s2r_clock_mark *before,
                        const struct hv_s2r_clock_mark *after, const uint64_t clock[2],
                        int clock_ok, uint64_t hz);

#endif
