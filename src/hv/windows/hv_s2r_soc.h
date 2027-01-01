/* SPDX-License-Identifier: MIT */
/*
 * winsleep=5: the SoC sleeps under Windows' Modern Standby, and Windows only sees a long wait.
 *
 * Windows on Arm knows no S3.  So the sleep goes underneath Modern Standby: once every other core
 * is held in a freeze (hv_s2r_cpu.h), the boot core, which waits at EL2 for the guest too, saves
 * itself, steps the SoC down as the Linux sleep driver does on a J815 (hv_s2r_t8142_commit.h for
 * the order), commits, and comes back through its reset vector.  The other cores stop themselves
 * on the way, once nothing can call the sleep off, and are started together early on the way
 * back.  Windows' devices are Windows' own: aura only sleeps while the guest has said that it
 * stopped them and will start them cold again (HV_STANDBY_CTL_SOC_ALLOW, hv.h).
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  Before the commit
 *
 *  1. The machine is not the one the steps were written for.  Every window of the T8142, commit
 *     and PCIe steps is compared with this machine's ADT at boot (hv_s2r_soc_window_ok()); one
 *     that differs leaves winsleep=5 off, and the query says NO_COMMIT.
 *  2. The way back is not proven.  No sleep before a freeze came back this boot, and none
 *     after a register, a core, a domain or the clock did not come back from one: such a failure
 *     stops the sleeps until the next boot (hv_s2r_soc_stops()).
 *  3. A device Windows still drives loses its power and its state.  The guest's allowance is
 *     needed, it ends with the standby epoch, and the query's own blockers (coprocessors with
 *     power, a core in the guest, aura's own users, the reset vector) must all be clear: the
 *     answer must be HV_SOC_SLEEP_VALID and nothing else.
 *  4. It is checked too early: the guest takes the allowance back, or a core wakes, between the
 *     check and the commit.  Every gate is checked again on the boot core with every other core
 *     held and its own interrupts masked, where no guest code can run until it is done.  Holding
 *     them costs the guest a few milliseconds, so the same gates are looked at before
 *     (hv_s2r_soc_due()), and nothing is held while one of them stands.
 *  5. A guest timer falls due in the sleep and Windows misses it.  The alarm is set for the
 *     nearest one, on the early side (hv_s2r_t8142_alarm_seconds()); with less than its minimum
 *     to go, there is no sleep.  With no timer at all it wakes hourly to look.  Such a timer
 *     may be a driver's poll: the epoch's end prints how many tries were too soon and how far
 *     the nearest and the farthest of those timers were (hv_s2r_soc_soon_note()), so a poll
 *     shows as its period.
 *  6. An interrupt is pending for the boot core.  The last WFI would end at once with nothing to
 *     wake it later.  No sleep with ISR_EL1 non-zero.
 *  7. The PCIe block is half on, the PMU's bus has another user, or the AIC is not laid out as
 *     expected.  Each refuses before anything is lowered (or, for the AIC, with finish() undoing
 *     what prepare() did), and the sleep is not tried again for HV_S2R_SOC_BACKOFF_S.
 *  8. The caches are lost in the sleep.  aura's image and every object the way back reads are
 *     cleaned to memory before the first step, its data again once the blocks are down, and the
 *     stack and the context right before the commit; the rest is the hardware's to write back, as
 *     in Linux.  The SLC behind them all is off for the whole of it (hv_sleep_pre_s2r()): written
 *     back with its power still on, and set up again after the wake, which only aura can do.  One
 *     that does not go off refuses (HV_S2R_SOC_REFUSED), before the first step.
 *
 *  The commit and the reset
 *
 *  9. The reset takes the boot core to the reset vector with the MMU off, and its normal stack
 *     holds the frames it returns to.  It gets a wake stack of its own, uncached, and the reset
 *     path takes it only while this sleep armed it (smp_cycle_arm_boot()).
 * 10. A reset that this sleep did not arm, or a context that is not the one saved: the context
 *     has a magic and a state, both checked with the MMU off; anything else reboots.  The SoC's
 *     watchdog is set again first thing, before anything that could hang.
 * 11. Something hangs after the commit.  The watchdog behind it resets the machine, which is a
 *     cold boot: Windows is lost.  That is the price of the opt-in, as with Linux.
 *     In a trial the exit record says how far it got (enum hv_s2r_soc_phase).
 *
 *  After the wake
 *
 * 12. A domain, a cluster or a memory plane did not come back, or the PCIe block came back late.
 *     The sleep is finished all the same (finish() is always the way back), the guest runs, and
 *     no further sleep is tried this boot (2).  Another core that does not come back cannot be
 *     had back: the guest misses it, and the session ends in a restart (hv_s2r_cpu.h, 4).
 * 13. The guest's time.  The counter's jump is judged against the PMU's clock
 *     (hv_s2r_clock_judge()).  If the counter has to be corrected, every core's saved timer
 *     compare values and CNTVOFF move with it before any core runs again (hv_s2r_soc_shift(),
 *     saturating: a deadline never wraps into the far future or the past).  From then on the
 *     guest's physical timers go through hv_timer_skew (hv_s2r_clock.h, 6).  A length that could
 *     not be read leaves time standing still, and that stops the sleeps.  See 29 as well.
 * 14. Windows' interrupts.  The AIC is saved and every line masked before the first step, events
 *     are taken in the last WFI, and all of it goes back before any core runs the guest.
 * 15. The guest is not told.  The sleeps, the last reason there was none and the first failure
 *     go into the epoch's report word (hv_s2r.h), which Glass keeps as StandbyLastRet.
 * 16. A Windows driver cannot tell whether its device lost power.  It stopped its hardware for
 *     the allowance, and later starts it again, inside the epoch or after it; the report word
 *     comes only with EXIT, too late for a device started before.  So the number of wakes
 *     through the reset vector this boot is AURASTBY op 6 (HV_STANDBY_CTL_SOC_GENERATION).  It
 *     grows first thing in the way back, before any core runs the guest again, and for every
 *     wake, whole or not: the domains went down either way.  A driver takes the allowance back
 *     before it touches its hardware (no sleep can start while a core runs the guest), then
 *     compares the number with the one it read when it stopped.
 * 17. A hibernation's resume is a fresh boot: the count starts again, so a driver that stopped
 *     before the image was written would read the same word and call its device warm.  The
 *     word also carries a tag of this boot (bits 32-62), chosen once at boot from the ADT's
 *     random seed and the counter, on every Windows SoC whether winsleep is on or not.  Two boots
 *     share a tag only by chance (2^-31), and then only if they also share the count.  Drivers
 *     compare the word for equality only.
 * 18. The SMC.  Its sleep warning and the commit's notices go out on the guest's own session
 *     (hv_s2r_smc.h), which needs the session's buffer: the guest's SMC driver gives it with
 *     AURASTBY op 7 (HV_STANDBY_CTL_SOC_SMC_BUFFER), checked against a window from the ADT: the
 *     SMC nub's region-base and region-size: the SRAM, taken as an absolute address as aura's
 *     rtkit already takes it on T8152 (inferred: no node's reg has it; every M5 boot prints it
 *     and where it lies, since the public dumps zero it).  A window outside /arm-io's device
 *     ranges, or no mailbox, leaves winsleep=5 off; no buffer is a standing reason
 *     (HV_S2R_SOC_SMC_NO_BUFFER), a message in the mailbox one that backs off
 *     (HV_S2R_SOC_SMC_BUSY), both before anything is armed.  The mailbox is looked at again right
 *     before the last step that can refuse (21), for a lid opened or a button pressed meanwhile;
 *     one that comes after that brings the alarm forward, and op 12 names it to the guest.  The
 *     warning goes out after every refusal and after the PMP, before the last watchdog, as the
 *     Linux driver's T8142 last stop does; the PMU's alarm counts from prepare()'s clock read, so
 *     its 0.6 s at most do not make the wake late.  The wake half runs under the watchdog, once the
 *     PCIe block and the pins are back: told that the AP is up, the SMC can wake the radio before
 *     its port is set up.  Op 7's answer then tells the guest what it left (a late answer, waka or
 *     pmVC not sent): that is the guest's to finish on its session, and not a failure of the sleep.
 * 19. The SoC sleeps again before the guest finished the last wake's SMC steps.  aura keeps the
 *     allowance across a sleep, and the guest's SMC driver reads op 7 only at its next command,
 *     so a second sleep could send slpw and pmVC 0x101 to an SMC still waiting for waka or
 *     0x100, or take a late answer meant for the guest: an order the Linux driver never uses.
 *     A wake whose word owes anything (HV_S2R_SMC_WORD_OWED) holds every later sleep, a
 *     standing reason (HV_S2R_SOC_SMC_OWED), until op 7 takes a buffer again.  The driver takes
 *     the allowance back before that op (16), and gives it again only after its steps, so the
 *     latch is never needed past it.  A buffer refused, or a 0 (the driver going), leaves it.
 * 20. The MTP, which runs on through the sleep, and whose session and DART are aura's.  Before
 *     the commit it must be idle, its mailbox empty and its DART as aura set it up
 *     (hv_s2r_mtp_dart.h): checked first on the way down, where a refusal has nothing to undo,
 *     and backed off from (HV_S2R_SOC_MTP).  On the way back its DART is looked at under the
 *     watchdog, before any core can run the poller; one that lost its state costs the keyboard
 *     and the trackpad until a reboot, and stops the sleeps (HV_S2R_SOC_FAIL_MTP).
 * 21. The SEP, which has to be told to sleep and woken by a message (hv_s2r_sep.h).  What
 *     refuses is looked at first on the way down and backed off from (HV_S2R_SOC_SEP): no Touch
 *     ID set up by aura, a message waiting, its DART not as set up.  It is told after the last
 *     step that can refuse, and before the first that lowers anything but the external
 *     displays (24): if a message came in between, or it does not go down, the displays' words,
 *     the AIC and the PMU are given back and there is no sleep.  One that was told and did not
 *     go down is given up until a reboot, and so is one that does not wake: no Touch ID, no
 *     further sleep (HV_S2R_SOC_FAIL_SEP).  Windows runs on either way.
 * 22. The SSD's coprocessor (ANS), whose controller, queues and RTKit session are the guest
 *     storage driver's (hv_s2r_ans.h).  Its registers say whether the driver shut the
 *     controller down for a sleep, whatever the guest's vote says: looked at with the MTP and
 *     the SEP, where a refusal has nothing to undo, and again right before the SEP is told, where
 *     the AIC and the PMU are given back; backed off from (HV_S2R_SOC_ANS).  No ANS window in the
 *     ADT keeps winsleep=5 off: the PCIe block's domains would go down under a running SSD.  Its
 *     last stop comes after the SEP's and before the PCIe block goes down; what it could not
 *     finish is reported on the way back and is not a failure: the controller was already shut
 *     down and the driver starts it again from a warm restart.
 * 23. The PMP, which Windows' driver starts and services and never stops for a sleep
 *     (hv_s2r_pmp.h).  A session aura could not stop and bring back refuses (HV_S2R_SOC_PMP,
 *     backed off from): looked at with the SSD, where what waits in its mailbox is answered
 *     first, and again right before the SEP is told, where the AIC and the PMU are given back.
 *     Its polled idle comes after the SEP's stop and before the ANS's, so the commit's PS_PMP
 *     step lowers a stopped PMP.  The warm restart runs at the end of the way back, after the
 *     clock is judged, under one deadline; one that does not come back is given up until a
 *     reboot (the camera with it) and is not a failure of the sleep.  A PMP that
 *     does not run has nothing to stop.
 * 24. The external display coprocessors, DISPEXT0/1, whose ports are the guest's external display
 *     driver's (hv_s2r_t8142_dispext.h).  The guest votes for a sleep only once it holds a
 *     port, so the commit stops the firmware and lowers the port's words, as the Linux driver
 *     does, right before the SEP is told (the Linux order: displays, then the enclave).  A CPU
 *     word that stays on refuses: the words are given back with the AIC and the PMU, and the
 *     sleep backs off (HV_S2R_SOC_DISPEXT).  The firmware stays stopped either way, so a
 *     refusal here or at the SEP costs the port until a reboot, as a sleep does: the guest's
 *     driver finds its run bit clear when it takes its vote back.  The words come back before
 *     hv_s2r_t8142_finish() on the way back, before any core runs the guest; one that does not
 *     is a domain that did not come back (HV_S2R_SOC_FAIL_DOMAIN).  A port whose ASC or CPU
 *     word is not where the ADT has it is not lowered, and the query keeps blocking on it
 *     (hv_soc_sleep.h 14); it does not keep winsleep=5 off.
 * 25. The GPU, whose two coprocessors run the guest graphics driver's firmware
 *     (hv_s2r_t8142_gpu.h).  The guest votes with nothing running and then leaves its registers
 *     alone; the firmware runs on until the commit stops it, as the Linux driver does, first of
 *     the coprocessors: after the SEP, the last step that can call the sleep off, because a GPU
 *     told to idle cannot carry on.  It never refuses, and what did not answer is only
 *     reported.  Nothing here brings its domain back: the guest's driver does, after it sees the
 *     SoC generation move (16), and restarts the firmware.  A GPU that is not where the ADT has
 *     it is not stopped, and the query keeps blocking on it (hv_soc_sleep.h 15); it does not
 *     keep winsleep=5 off.
 * 26. The radio (N1) behind the PCIe block, whose firmware is the guest's Wi-Fi and Bluetooth
 *     drivers'.  It is no coprocessor of the query, and those drivers have no vote: a sleep with
 *     them running would take the port away under a radio's DMA, and their next poll would read
 *     a port without a clock.  So the port itself is asked, with the MTP and the SEP, where a
 *     refusal has nothing to undo (hv_windows_n1_quiet()): its reset pin held, no link, or bus
 *     mastering off.  Anything else backs off (HV_S2R_SOC_RADIO).
 * 27. A core that debug asked to keep powered only goes through the motions of powering off.  The
 *     Linux driver takes that request back before each core's last WFI.  Here the first write of
 *     it, to the lock of the core's own debug block, ends in an L2 error, with the core's debug
 *     locks shut and open alike.  In the last WFI its SError would be masked and pending, and no
 *     WFI would wait.  The request itself was not there, so nothing here writes to those blocks.
 * 28. The camera, neural and video engines (hv_s2r_t8142_engines.h).  Each runs its own firmware,
 *     and their drivers have no vote either: one that stays powered through a standby is reset
 *     with the SoC when the commit takes its domain away, and the Mac does not come back.  So
 *     their power words are looked at with the radio, where a refusal has nothing to undo; one
 *     that is on backs off (HV_S2R_SOC_ENGINES) and is named in the detail word.  Nothing can
 *     power one on later: every other core is held, and interrupts are masked.
 * 29. The physical timer that the guest never uses.  Firmware leaves it on and expired on every
 *     core but the boot core, and hv_gic_cpuif_timer_pend() refuses it by its compare value.
 *     Moved with the others by a correction (13), it is no longer that value and goes to a guest
 *     that has no handler for it: active for good, it blocks every tick of the clock after it,
 *     and Windows stands still without a crash.  So it stays as it is
 *     (hv_gic_cpuif_timer_inherited()), and a PPI the guest has off is not delivered at all.
 *     Found by reading; no sleep has needed a correction yet.
 * 30. The USB-C ports' controllers (hv_s2r_t8142_usb.h), which the guest runs with its own xHCI
 *     driver and has no vote for.  Their domains go off with the others, and that driver cannot
 *     set up again what the firmware did once: after such a wake it lost both controllers until a
 *     restart.  So they are saved after the last refusal, before arm() changes their power words,
 *     and set up again once every domain is back, under the watchdog and before any core runs the
 *     guest.  It never refuses, and one that does not come back is held in reset and reported,
 *     not a failure of the sleep: the guest loses that port, as it did both before.  A port that
 *     is not where the ADT has it is left out.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_S2R_SOC_H
#define HV_S2R_SOC_H

#define HV_S2R_SOC_BACKOFF_S 30

#define HV_S2R_SOC_NO_DEADLINE (~0ULL)

/* Why there is no sleep now.  At most 31: it is five bits of the report word. */
enum hv_s2r_soc_verdict {
    HV_S2R_SOC_OK = 0,
    HV_S2R_SOC_OFF,           /* not winsleep=5, or its set-up failed (1) */
    HV_S2R_SOC_STOPPED,       /* an earlier sleep did not come back whole (2) */
    HV_S2R_SOC_UNPROVEN,      /* no freeze came back yet (2) */
    HV_S2R_SOC_NOT_ALLOWED,   /* the guest did not give its devices up (3) */
    HV_S2R_SOC_BLOCKED,       /* the query has a reason (3) */
    HV_S2R_SOC_TOO_SOON,      /* a guest timer is too near (5) */
    HV_S2R_SOC_PENDING,       /* the boot core has an interrupt (6) */
    HV_S2R_SOC_BACKOFF,       /* a step refused a moment ago (7) */
    HV_S2R_SOC_PCIE,          /* the PCIe block is half on (7) */
    HV_S2R_SOC_PMU_BUSY,      /* prepare(): another user on the PMU's bus (7) */
    HV_S2R_SOC_NO_PMU,        /* prepare(): the PMU did not answer (7) */
    HV_S2R_SOC_AIC,           /* the AIC could not be saved (7) */
    HV_S2R_SOC_REFUSED,       /* the boot core's own registers cannot be saved */
    HV_S2R_SOC_SMC_NO_BUFFER, /* the guest's SMC driver gave no buffer (18) */
    HV_S2R_SOC_SMC_BUSY,      /* a message waits in the SMC's mailbox (18) */
    HV_S2R_SOC_SMC_OWED,      /* the guest has not taken the last wake's SMC steps (19) */
    HV_S2R_SOC_MTP,           /* the MTP or its DART is not ready to be left (20) */
    HV_S2R_SOC_SEP,           /* the SEP cannot be told to sleep, or did not go down (21) */
    HV_S2R_SOC_ANS,           /* the SSD's controller is not shut down for a sleep (22) */
    HV_S2R_SOC_PMP,           /* aura's PMP session cannot be stopped for one (23) */
    HV_S2R_SOC_DISPEXT,       /* an external display's CPU or pipe domain is still on (24) */
    HV_S2R_SOC_RADIO,         /* the radio may still reach memory (26) */
    HV_S2R_SOC_ENGINES,       /* a camera, neural or video engine has power (28) */
    HV_S2R_SOC_VERDICTS,
};

/* What did not come back.  At most 15: it is four bits of the report word. */
enum hv_s2r_soc_failure {
    HV_S2R_SOC_WHOLE = 0,
    HV_S2R_SOC_FAIL_CLUSTER, /* a cluster stayed busy */
    HV_S2R_SOC_FAIL_DOMAIN,  /* a power domain did not reach its state */
    HV_S2R_SOC_FAIL_MEMORY,  /* a memory plane's setting came back different */
    HV_S2R_SOC_FAIL_PCIE,    /* a PCIe domain did not come back */
    HV_S2R_SOC_FAIL_FABRIC,  /* the PCIe block's set-up after the sleep failed */
    HV_S2R_SOC_FAIL_ALARM,   /* the PMU's alarm was not given back: it may wake the Mac later */
    HV_S2R_SOC_FAIL_CLOCK,   /* the guest's time could not be made right (13) */
    /* 8 is not used any more */
    HV_S2R_SOC_FAIL_CPUS = 9, /* another core did not come back whole */
    HV_S2R_SOC_FAIL_MTP,      /* the MTP's DART lost its state: no keyboard, no trackpad (20) */
    HV_S2R_SOC_FAIL_SEP,      /* the SEP did not go down, or did not wake: no Touch ID (21) */
    HV_S2R_SOC_FAILURES,
};

/* Everything a decision is made from, read by the boot core with its interrupts masked. */
struct hv_s2r_soc_state {
    int ready;                     /* winsleep=5 and its set-up passed (1) */
    int stopped;                   /* (2) */
    int proven;                    /* a freeze came back this boot (2) */
    int allowed;                   /* the guest's allowance, this epoch (3) */
    unsigned long long reasons;    /* hv_soc_sleep_query()'s x0 (3) */
    unsigned int alarm;            /* hv_s2r_t8142_alarm_seconds() for the nearest timer (5) */
    int pending;                   /* ISR_EL1 (6) */
    unsigned long long now;        /* the host counter */
    unsigned long long not_before; /* the back-off's end, same counter (7) */
    int pcie_ready;                /* hv_s2r_t8142_pcie_ready() (7) */
    int smc_buffer;                /* the guest gave the SMC's session buffer (18) */
    int smc_owed;                  /* the last wake left the guest SMC steps (19) */
};

/* The query's x0 with nothing in the way: HV_SOC_SLEEP_VALID alone (hv_soc_sleep.h). */
#define HV_S2R_SOC_QUERY_CLEAR (1ULL << 63)

static inline enum hv_s2r_soc_verdict hv_s2r_soc_decide(const struct hv_s2r_soc_state *s)
{
    if (!s->ready)
        return HV_S2R_SOC_OFF;
    if (s->stopped)
        return HV_S2R_SOC_STOPPED;
    if (!s->proven)
        return HV_S2R_SOC_UNPROVEN;
    if (!s->allowed)
        return HV_S2R_SOC_NOT_ALLOWED;
    if (!s->smc_buffer)
        return HV_S2R_SOC_SMC_NO_BUFFER;
    if (s->smc_owed)
        return HV_S2R_SOC_SMC_OWED;
    if (s->reasons != HV_S2R_SOC_QUERY_CLEAR)
        return HV_S2R_SOC_BLOCKED;
    if (!s->alarm)
        return HV_S2R_SOC_TOO_SOON;
    if (s->pending)
        return HV_S2R_SOC_PENDING;
    if (s->now < s->not_before)
        return HV_S2R_SOC_BACKOFF;
    if (!s->pcie_ready)
        return HV_S2R_SOC_PCIE;
    return HV_S2R_SOC_OK;
}

/* 5: the tries of an epoch a guest timer turned down, and how far that timer was. */
struct hv_s2r_soc_soon {
    unsigned int tries;
    unsigned long long near_ms, far_ms;
};

static inline void hv_s2r_soc_soon_note(struct hv_s2r_soc_soon *n, unsigned long long ms)
{
    if (!n->tries || ms < n->near_ms)
        n->near_ms = ms;
    if (!n->tries || ms > n->far_ms)
        n->far_ms = ms;
    if (n->tries != ~0u)
        n->tries++;
}

/* Milliseconds from @now to @deadline in a counter of @freq; 0 if it is due, and
 * HV_S2R_SOC_NO_DEADLINE (which hv_s2r_t8142_alarm_seconds() takes as "none") if there is none. */
static inline unsigned long long hv_s2r_soc_ms_left(unsigned long long deadline,
                                                    unsigned long long now, unsigned long long freq)
{
    if (deadline == HV_S2R_SOC_NO_DEADLINE)
        return HV_S2R_SOC_NO_DEADLINE;
    if (deadline <= now || freq < 1000)
        return 0;
    return (deadline - now) / (freq / 1000);
}

/*
 * A compare value moved by @add, a two's complement amount (13).  A value that would go below 0
 * becomes 0, due now; one that would go past the top stays at the top, never.
 */
static inline unsigned long long hv_s2r_soc_shift(unsigned long long cval, unsigned long long add)
{
    unsigned long long to = cval + add;

    if (add >> 63)
        return to > cval ? 0 : to;
    return to < cval ? ~0ULL : to;
}

/* Whether a step's window lies where the ADT has its range: @adt_base, @adt_size (1). */
static inline int hv_s2r_soc_window_ok(unsigned long long reg_base, unsigned int offset,
                                       unsigned int size, unsigned long long adt_base,
                                       unsigned long long adt_size)
{
    return reg_base == adt_base && size && (unsigned long long)offset + size <= adt_size;
}

/* What the way back found (12, 13), the first one that matters. */
struct hv_s2r_soc_after {
    unsigned int cluster_late, ps_late, cfg_lost; /* struct hv_s2r_t8142 */
    unsigned int pcie_late;                       /* struct hv_s2r_t8142_pcie */
    int fabric_ret;                               /* hv_windows_n1_after_sleep(), 0 if not run */
    int mtp_lost;                                 /* hv_windows_mtp_soc_woke() gave it up (20) */
    int sep_lost;                                 /* hv_sep_soc_woke() gave it up (21) */
    int rtc_ret;                                  /* struct hv_s2r_t8142_commit */
    unsigned int clock_flags;                     /* struct hv_s2r_clock */
};

#define HV_S2R_SOC_CLOCK_STOPS (1u << 2) /* NO_LENGTH (hv_s2r_clock.h) */

static inline enum hv_s2r_soc_failure hv_s2r_soc_judge(const struct hv_s2r_soc_after *a)
{
    if (a->cluster_late)
        return HV_S2R_SOC_FAIL_CLUSTER;
    if (a->ps_late)
        return HV_S2R_SOC_FAIL_DOMAIN;
    if (a->cfg_lost)
        return HV_S2R_SOC_FAIL_MEMORY;
    if (a->pcie_late)
        return HV_S2R_SOC_FAIL_PCIE;
    if (a->fabric_ret)
        return HV_S2R_SOC_FAIL_FABRIC;
    if (a->mtp_lost)
        return HV_S2R_SOC_FAIL_MTP;
    if (a->sep_lost)
        return HV_S2R_SOC_FAIL_SEP;
    if (a->rtc_ret)
        return HV_S2R_SOC_FAIL_ALARM;
    if (a->clock_flags & HV_S2R_SOC_CLOCK_STOPS)
        return HV_S2R_SOC_FAIL_CLOCK;
    return HV_S2R_SOC_WHOLE;
}

/* hv_s2r_soc.c, at EL2 */
void hv_s2r_soc_init(void);
void hv_s2r_soc_disarm(void);
/* winsleep=5 is set up and not stopped: the query may leave NO_COMMIT out. */
int hv_s2r_soc_can_commit(void);
/* HV_STANDBY_CTL_SOC_ALLOW and _REVOKE; the epoch's end revokes too. */
unsigned long long hv_s2r_soc_allow(int allow);
/* 24: the external display ports the commit lowers, bit n for dcpext<n>; 0 while it cannot. */
unsigned int hv_s2r_soc_dispext_ports(void);
/* 25: the commit stops the GPU; 0 while it cannot. */
int hv_s2r_soc_gpu_stops(void);
/* 23: the commit can stop and warm-restart a guest-owned PMP session. */
int hv_s2r_soc_pmp_ready(void);
int hv_s2r_soc_allowed(void);
/* 18: AURASTBY op 7, x2 = the buffer (0 takes it back); 0 refused, else hv_s2r_smc_word(). */
unsigned long long hv_s2r_soc_smc_buffer(unsigned long long pa);
/* 18: AURASTBY op 12, hv_s2r_smc_wake_word() of the last sleep, and the SMC's record itself. */
unsigned long long hv_s2r_soc_wake_record(void);
unsigned long long hv_s2r_soc_wake_raw(void);
/* For the exit record of a trial (hv_exit_record.h); 0 while nothing slept this boot. */
struct hv_exit_slept;
int hv_s2r_soc_slept(struct hv_exit_slept *o);

/*
 * 16, 17: AURASTBY op 6's answer, HV_S2R_SOC_GEN_VALID always set; 0 from a firmware without it.
 * Bits 32-62 tag the boot, bits 0-31 count the wakes.
 */
#define HV_S2R_SOC_GEN_VALID (1ULL << 63)
#define HV_S2R_SOC_GEN_TAG   ((1ULL << 31) - 1)
#define HV_S2R_SOC_GEN_COUNT ((1ULL << 32) - 1)

static inline unsigned long long hv_s2r_soc_generation_word(unsigned long long tag,
                                                            unsigned long long wakes)
{
    return HV_S2R_SOC_GEN_VALID | ((tag & HV_S2R_SOC_GEN_TAG) << 32) |
           (wakes & HV_S2R_SOC_GEN_COUNT);
}

/* 17: the boot's tag from the seed (0 without one) and the counter; a 64-bit mix, then 31 bits. */
static inline unsigned long long hv_s2r_soc_boot_tag(unsigned long long seed,
                                                     unsigned long long ticks)
{
    unsigned long long z = seed + ticks * 0x9e3779b97f4a7c15ULL;

    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    z ^= z >> 31;
    return z & HV_S2R_SOC_GEN_TAG;
}

/* 17: at boot, before the guest runs; called from hv_init() for every Windows SoC */
void hv_s2r_soc_tag_init(void);
unsigned long long hv_s2r_soc_generation(void);

/*
 * HV_STANDBY_CTL_SOC_DETAIL's answer: what the report word has no room for.  Our log is written
 * before the guest starts, so this is the only way out for it.
 *   0..15  @pipes: the external displays' own domains that were on at the last refusal for them
 *          (HV_S2R_SOC_DISPEXT), 8 bits a port, in hv_s2r_t8142_dispext.c's order
 *   16..23 @stuck: the ports whose CPU word did not go off at that refusal; or
 *          HV_S2R_SOC_DETAIL_ENGINES alone: the last refusal of the two was HV_S2R_SOC_ENGINES,
 *          and 0..15 are the engines' domains that were on (enum hv_s2r_t8142_engine)
 *   24..39 how often the last finished epoch was too soon (HV_S2R_SOC_TOO_SOON), at most 65535
 *   40..62 the farthest of those timers in ms, at most 8388607
 *   63     always 1: 0 is an aura without the op
 */
#define HV_S2R_SOC_DETAIL_ENGINES 0x80u
static inline unsigned long long hv_s2r_soc_detail_word(unsigned int pipes, unsigned int stuck,
                                                        const struct hv_s2r_soc_soon *soon)
{
    unsigned long long tries = soon->tries > 0xffff ? 0xffff : soon->tries;
    unsigned long long far = soon->far_ms > 0x7fffff ? 0x7fffff : soon->far_ms;

    return (1ULL << 63) | (pipes & 0xffffu) | ((stuck & 0xffULL) << 16) | (tries << 24) |
           (far << 40);
}
unsigned long long hv_s2r_soc_detail(void);
/* On the boot core, before it holds @others for a sleep: whether every gate is clear now (4). */
int hv_s2r_soc_due(unsigned long long others);
/*
 * From the freeze on the boot core, every core in @others held: sleeps if every gate is clear.
 * Whether the SoC slept, and then @others were started; if not they are still held.  A failure is
 * in the report and stops the rest.
 */
int hv_s2r_soc_try(unsigned long long others, int proven);
/* After a sleep, once the freeze waited for @others: whether all came back whole (12). */
void hv_s2r_soc_cpus_back(int whole);
struct hv_s2r_report;
void hv_s2r_soc_epoch_end(struct hv_s2r_report *r);

#endif
