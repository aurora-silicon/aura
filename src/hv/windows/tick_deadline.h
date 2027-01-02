/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_TICK_DEADLINE_H
#define HV_WINDOWS_TICK_DEADLINE_H

#include <stdbool.h>
#include <stdint.h>

/* CPU-local state; intervals and elapsed delays stay below the signed half-range. */
struct hv_tick_deadline {
    uint64_t next;
    uint64_t interval;
    bool valid;
};

static inline void hv_tick_deadline_init(struct hv_tick_deadline *state, uint64_t now,
                                         uint64_t interval)
{
    if (!state->valid) {
        state->next = now + interval;
        state->valid = true;
    }
    /* A role/interval change must not postpone the already armed deadline. */
    state->interval = interval;
}

static inline bool hv_tick_deadline_due(const struct hv_tick_deadline *state, uint64_t now)
{
    return state->valid && (int64_t)(now - state->next) >= 0;
}

static inline uint64_t hv_tick_deadline_delay(const struct hv_tick_deadline *state, uint64_t now,
                                              uint64_t limit)
{
    if (hv_tick_deadline_due(state, now))
        return 1;
    uint64_t remaining = state->next - now;
    return remaining < limit ? remaining : limit;
}

static inline void hv_tick_deadline_complete(struct hv_tick_deadline *state, uint64_t now)
{
    if (hv_tick_deadline_due(state, now)) {
        /* Skip elapsed periods, retaining phase without a catch-up interrupt storm. */
        uint64_t periods = (now - state->next) / state->interval + 1;
        state->next += periods * state->interval;
    }
}

/*
 * Non-CNTHP (CNTP_EL0) display-poll deadline helpers for boot_cpu_idx.
 *
 * Only track a pending full housekeeping deadline while boot_cpu_idx IS the
 * tick owner (the CPU that runs hv_tick()). When another CPU owns hv_tick()
 * (e.g. T6031 preferred_tick_cpu=3), boot_cpu_idx never runs hv_tick() so
 * retaining a deadline would pin hv_tick_deadline_delay() at 1 tick forever;
 * clear valid and arm min(interval, disp_interval) directly.
 */
static inline bool hv_disp_cntp_arm_poll(struct hv_tick_deadline *dl, uint64_t now,
                                         uint64_t primary_interval, uint64_t want, bool armed,
                                         int64_t rem, bool is_tick_owner, uint64_t *new_tval_out)
{
    /* Never push an already-due timer forward. */
    if (armed && rem <= 0)
        return false;

    if (!is_tick_owner) {
        dl->valid = false;
        if (!armed || (uint64_t)rem > want) {
            *new_tval_out = want;
            return true;
        }
        return false;
    }

    /* Capture the currently armed housekeeping deadline before shortening CNTP. */
    if (!dl->valid) {
        dl->next = armed ? (now + (uint64_t)rem) : (now + primary_interval);
        dl->interval = primary_interval;
        dl->valid = true;
    }

    /* Never push an already-due housekeeping tick forward. */
    if (hv_tick_deadline_due(dl, now)) {
        if (!armed || rem > 1) {
            *new_tval_out = 1;
            return true;
        }
        return false;
    }

    uint64_t delay = hv_tick_deadline_delay(dl, now, want);
    if (!armed || (uint64_t)rem > delay) {
        *new_tval_out = delay;
        return true;
    }
    return false;
}

static inline bool hv_disp_cntp_fast_only(const struct hv_tick_deadline *dl, uint64_t now,
                                          bool is_tick_owner)
{
    return is_tick_owner && dl->valid && !hv_tick_deadline_due(dl, now);
}

static inline uint64_t hv_disp_cntp_arm_tick(struct hv_tick_deadline *dl, uint64_t now,
                                             uint64_t interval, uint64_t disp_interval,
                                             bool is_tick_owner)
{
    if (!is_tick_owner) {
        dl->valid = false;
        if (disp_interval && disp_interval < interval)
            return disp_interval;
        return interval;
    }
    if (!disp_interval && !dl->valid)
        return interval;

    hv_tick_deadline_init(dl, now, interval);
    uint64_t limit = interval;
    if (disp_interval && disp_interval < limit)
        limit = disp_interval;
    return hv_tick_deadline_delay(dl, now, limit);
}

static inline uint64_t hv_disp_cntp_wfi_wake(struct hv_tick_deadline *dl, uint64_t now,
                                             uint64_t primary_interval, uint64_t wake,
                                             uint64_t disp_interval, bool armed, int64_t rem,
                                             bool is_tick_owner)
{
    if (!is_tick_owner) {
        dl->valid = false;
        return wake;
    }
    if (!disp_interval && !dl->valid)
        return wake;
    if (!dl->valid && armed && rem > 0) {
        dl->next = now + (uint64_t)rem;
        dl->interval = primary_interval;
        dl->valid = true;
    }
    if (dl->valid)
        return hv_tick_deadline_delay(dl, now, wake);
    return wake;
}

#endif
