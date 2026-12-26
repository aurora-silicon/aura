/* SPDX-License-Identifier: MIT */
/*
 * The M5's (T8142) commit to a sleep of the SoC: what may wake it, the alarm that always does,
 * the watchdog behind that, the domains nothing needs in the sleep, and the write that starts it.
 * hv_s2r_t8142.h has the memory, clock and cluster steps that go between these.
 *
 * Follows the Linux sleep driver that takes a J815 through a deep sleep and back
 * (drivers/soc/apple/sleep.c, GPL-2.0-only OR MIT).
 *
 * The caller's order.  It has every other core held at EL2 (hv_s2r_cpu.h), interrupts masked, the
 * coprocessors stopped, and nobody using either USB-C port: both ports' domains go off here.
 *
 *     hv_s2r_t8142_prepare()            may refuse, and then nothing has to be undone
 *       the last refusals, the coprocessors' stops, then the other cores off
 *     hv_s2r_t8142_extra_down()
 *     hv_s2r_t8142_usb_down()
 *       PCIe down
 *     hv_s2r_t8142_pmp_down()
 *     hv_s2r_t8142_last_watchdog()      5 s from here to the commit's last wait, and to the wake
 *     hv_s2r_t8142_memory_down()
 *     hv_s2r_t8142_power_down()
 *     hv_s2r_t8142_go()                 the sleep starts; no way to call it off
 *       every interrupt masked in the AIC
 *     hv_s2r_t8142_alarm()
 *       3 ms, then the last wait for an interrupt
 *   -- reset --
 *     hv_s2r_t8142_watchdog(30)         first thing: the 5 s still run
 *     hv_s2r_t8142_up()
 *     hv_s2r_t8142_woke()
 *     hv_s2r_t8142_restore_early()
 *       the other cores started, all at once, then PCIe up and the rest of EL2
 *     hv_s2r_t8142_restore_late()       every other domain, for what needs one with the watchdog on
 *     hv_s2r_t8142_finish()             also the way back from any point after prepare()
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. Nothing wakes the machine.  The alarm is always set: prepare() refuses if the PMU does not
 *     answer, before it lowers or masks anything.  Behind it the watchdog resets a sleep that goes
 *     wrong.
 *  2. It wakes too late, and Windows misses a timer.  hv_s2r_t8142_alarm_seconds() only ever
 *     rounds to the early side and keeps time for the way back.
 *  3. It wakes at once, every time: a source latched from before, or the last alarm's, holds the
 *     controller's output up.  The latch is cleared before the sleep and after it.
 *  4. The alarm stays armed after another source woke the machine, and later wakes a sleeping or
 *     starts a switched-off Mac.  finish() gives the PMU's alarm registers back as they were.
 *  5. The PMU's bus has another user, whose exchange was under way.  prepare() refuses if a
 *     command or a reply is waiting.  Afterwards the reply queue is left empty and the bus's
 *     interrupt enables as they were.
 *  6. A reply that never comes holds the boot core while the SoC waits for it to stop.  Every
 *     poll ends, all of them together well within the 30 ms there are after the clusters go.
 *  7. A domain that was on stays off.  Each one lowered here is remembered and put back to what
 *     it had, parents first; one that was off is not touched either way.  The parents go across
 *     the two blocks: a USB-C port's always-on words need its common word in the main block, and
 *     its PCIe word needs both.  One that is not there in time is asked again once all the others
 *     are back (@slow); only one that still does not come is @late, which costs the boot its next
 *     sleeps.
 *  8. Something here hangs.  The watchdog runs from prepare() to finish().
 *  9. The watchdog outlives the sleep and resets a healthy machine.  finish() stops it and gives
 *     back whatever was set before.
 * 10. The save area is read after the reset: see 7 in hv_s2r_t8142.h.
 * 11. How long the sleep was is not known, and the guest's time cannot be made right.  The PMU's
 *     clock, which runs through the sleep, is read in prepare() and again in finish(), before
 *     its alarm is given back; @clock_ret says whether the second read worked.
 * 12. Somebody opens the lid or presses the button once nothing can be called off any more, and
 *     the alarm is an hour away.  hv_s2r_t8142_alarm_soon() brings it to the shortest time a sleep
 *     may have, which is as far ahead of the way down as for any other sleep that short.
 */

#ifndef HV_S2R_T8142_COMMIT_H
#define HV_S2R_T8142_COMMIT_H

#include "hv_s2r_t8142.h"

/* As hv_s2r_t8142_windows[]: for the caller to compare with the ADT.  This file's own. */
extern const struct hv_s2r_t8142_window hv_s2r_t8142_commit_windows[];
extern const size_t hv_s2r_t8142_commit_window_count;

#define HV_S2R_T8142_WAKE_WORDS    9
#define HV_S2R_T8142_OFF           45
#define HV_S2R_T8142_AON_OFF       12
#define HV_S2R_T8142_EXTRA         16
#define HV_S2R_T8142_BOOT_AUTO     41
#define HV_S2R_T8142_AON_BOOT_AUTO 13
#define HV_S2R_T8142_AGAIN         16

#define HV_S2R_T8142_NO_DEADLINE UINT64_MAX
#define HV_S2R_T8142_ALARM_MIN   10   /* seconds; less is not worth the way there and back */
#define HV_S2R_T8142_ALARM_MAX   3600 /* seconds; with nothing to wake for, look in hourly */

enum hv_s2r_t8142_refusal {
    HV_S2R_T8142_OK = 0,
    HV_S2R_T8142_TOO_SHORT, /* no alarm time given */
    HV_S2R_T8142_BUS_BUSY,  /* somebody's command or reply is on the PMU's bus */
    HV_S2R_T8142_NO_PMU,    /* the PMU's clock and alarm could not be read */
};

struct hv_s2r_t8142_commit {
    /* what finish() has to undo */
    uint32_t prepared;
    uint32_t armed;
    uint32_t alarm_touched;
    uint32_t wake_armed;
    uint32_t wdt_routed;
    uint32_t wdt_marked;
    uint32_t pmp_lowered;
    uint32_t disp_adma_lowered;
    uint32_t early_restored;
    uint32_t late_restored;
    uint64_t off_lowered;
    uint32_t aon_lowered;
    uint32_t extra_lowered;

    /* as the machine had it */
    uint32_t wake_mask[HV_S2R_T8142_WAKE_WORDS];
    uint32_t off[HV_S2R_T8142_OFF];
    uint32_t aon_off[HV_S2R_T8142_AON_OFF];
    uint32_t extra[HV_S2R_T8142_EXTRA];
    uint32_t pmp;
    uint32_t disp_adma;
    uint32_t wdt[3];
    uint32_t wdt_aon;
    uint32_t notify[2];
    uint32_t src_enable;
    uint8_t rtc_ctl, rtc_mask, rtc_compare[4];

    uint8_t wake_at[4]; /* the PMU's clock at the alarm, in its byte order */

    /* asked again at the end of restore_late() */
    uint32_t again_n;
    uint32_t again_saved[HV_S2R_T8142_AGAIN];
    uint64_t again_pa[HV_S2R_T8142_AGAIN];

    /* for the caller's log */
    uint32_t seconds;  /* the alarm, from prepare() or alarm_soon() */
    uint32_t still_on; /* domains that did not go off */
    uint32_t late;     /* domains that did not come back, by the end of restore_late() */
    uint64_t late_pa;  /* the first of them */
    uint32_t slow;     /* domains that only came back when asked again */
    uint64_t slow_pa;  /* the first of them */
    int alarm_ret;     /* 0 once the alarm was set behind the commit */
    int rtc_ret;       /* 0 once the PMU's alarm was given back */
    uint64_t clock[2]; /* the PMU's clock in prepare() and in finish(), in 1/65536 s */
    int clock_ret;     /* 0 once the second was read */
    uint32_t woke[HV_S2R_T8142_WAKE_WORDS]; /* the sources that called, of the ones let through */
};

/*
 * The alarm for the guest's nearest timer, @ms_left from now or HV_S2R_T8142_NO_DEADLINE.
 * 0: too close to sleep at all.
 */
uint32_t hv_s2r_t8142_alarm_seconds(uint64_t ms_left);

/*
 * After woke(): which of the sources let through called, by their place in the list: USB-C ports 0
 * to 3, keyboard and trackpad (two), the PMU's bus (the alarm), the system controller (two).
 */
uint32_t hv_s2r_t8142_woke_by(const struct hv_s2r_t8142_commit *c);

/* One byte into the PMU between prepare() and last_watchdog(), or between woke() and finish(): the
 * exit note's writer (pmu_counter.h) also sets the bus's power word, which is the sleep's then.
 * 0, or -1 without an answer. */
int hv_s2r_t8142_note(const struct hv_s2r_t8142_io *io, uint16_t addr, uint8_t val);

/* The SoC's watchdog, @seconds from now.  Also right with the MMU and the caches off. */
void hv_s2r_t8142_watchdog(const struct hv_s2r_t8142_io *io, uint32_t seconds);

/* Takes the replies waiting on the PMU's bus: for a caller that BUS_BUSY refused and that comes
 * back much later (5). */
void hv_s2r_t8142_bus_drain(const struct hv_s2r_t8142_io *io);

enum hv_s2r_t8142_refusal hv_s2r_t8142_prepare(struct hv_s2r_t8142_commit *c,
                                               const struct hv_s2r_t8142_io *io, uint32_t seconds);
/* After the last refusal (SEP stop): clear ps_locks, mask wakes, write PMU stage. */
void hv_s2r_t8142_arm(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);
/* After GPU/PMP/ANS stops: lower off_words and aon_off_words. */
void hv_s2r_t8142_match(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);
void hv_s2r_t8142_extra_down(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);
void hv_s2r_t8142_pmp_down(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);
void hv_s2r_t8142_last_watchdog(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);
void hv_s2r_t8142_go(const struct hv_s2r_t8142_io *io);
/* 12: any time before alarm(). */
void hv_s2r_t8142_alarm_soon(struct hv_s2r_t8142_commit *c);
int hv_s2r_t8142_alarm(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);
void hv_s2r_t8142_woke(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);
void hv_s2r_t8142_restore_early(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);
/* The rest of the domains.  finish() does it too, where nobody did it before. */
void hv_s2r_t8142_restore_late(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);
void hv_s2r_t8142_finish(struct hv_s2r_t8142_commit *c, const struct hv_s2r_t8142_io *io);

#endif
