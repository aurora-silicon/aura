/* SPDX-License-Identifier: MIT */

#include "hv_s2r_clock.h"

/* 1/65536 s to ticks, without the product overflowing (5) */
static uint64_t to_ticks(uint64_t d, uint64_t hz)
{
    return (d >> 16) * hz + (((d & 0xffff) * (hz & 0xffffffff)) >> 16) +
           (d & 0xffff) * (hz >> 32) * 65536;
}

/*
 * What to add to a counter read as @b before and @a after, so that it moved by @slept;
 * 0 if it did within the tolerance.  @known: whether @slept is the length at all (4).
 */
static uint64_t fix(uint64_t b, uint64_t a, uint64_t slept, int known, uint64_t tol, int *fixed)
{
    uint64_t moved = a - b;
    int back = (int64_t)moved < 0;

    *fixed = 0;
    if (!known) {
        if (!back)
            return 0;
        *fixed = 1;
        return b - a; /* stand still */
    }
    if (!back && moved + tol >= slept && moved <= slept + tol)
        return 0;
    *fixed = 1;
    return b + slept - a;
}

void hv_s2r_clock_judge(struct hv_s2r_clock *k, const struct hv_s2r_clock_mark *before,
                        const struct hv_s2r_clock_mark *after, const uint64_t clock[2],
                        int clock_ok, uint64_t hz)
{
    uint64_t d = clock[1] - clock[0], tol;
    int known, fixed;

    *k = (struct hv_s2r_clock){0};
    known = clock_ok && (int64_t)d >= 0 && (d >> 16) <= HV_S2R_CLOCK_MAX_S &&
            !((d >> 16) == HV_S2R_CLOCK_MAX_S && (d & 0xffff));
    if (known)
        k->slept = to_ticks(d, hz);
    else
        k->flags |= HV_S2R_CLOCK_NO_LENGTH;
    tol = hz / 20 + k->slept / 1000;

    /* virtual = counter - stolen_time: what the counter lacks comes off stolen_time */
    k->virt_add = -fix(before->counter, after->counter, k->slept, known, tol, &fixed);
    if (fixed)
        k->flags |= HV_S2R_CLOCK_COUNTER_FIXED;

    /* physical = ticks + offset */
    k->ticks_add = fix(before->ticks, after->ticks, k->slept, known, tol, &fixed);
    if (fixed)
        k->flags |= HV_S2R_CLOCK_TICKS_FIXED;
}
