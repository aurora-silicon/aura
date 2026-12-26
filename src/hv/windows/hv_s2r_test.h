/* SPDX-License-Identifier: MIT */

#ifndef HV_S2R_TEST_H
#define HV_S2R_TEST_H

#include "../../types.h"

/*
 * The standby steps of hv_s2r.h under a running Windows desktop, one step per epoch.
 *
 * In Modern Standby all of them run in the same epoch with the panel off, so a crash there does
 * not say which one it was. A payload line wins2rtest=<seconds>[:<steps>] in a bounded trial
 * (hv_trial.h) runs them apart instead: from <seconds> after the guest's start, aura opens an epoch
 * of its own for each step in <steps>, closes it when the step has passed often enough, failed or
 * run out of time, and goes on with the next. After a failure nothing more runs. <steps> has one
 * digit for each step, in the order they run. No core loses its power in any of them: one that does
 * while the SoC is up stays off (hv_s2r_cpu.h).
 *
 * The guest does not take part: its own requests for an epoch are refused while the line is there,
 * and the SoC never sleeps. Without the line, or in a boot that is not a trial, nothing changes.
 *
 * Each attempt leaves a mark in the PMU before it starts (hv_exit_record.h), so that a Mac that
 * just stops says which core and which part of the attempt it was.
 */
enum hv_s2r_test_step {
    HV_S2R_TEST_NONE,
    HV_S2R_TEST_REHEARSE, /* 1: save, clobber and restore each core's registers */
    HV_S2R_TEST_CYCLE,    /* 2: one core at a time is held and goes through its wake */
    HV_S2R_TEST_NO_STEP,  /* 3: was a freeze of some of the cores; refused */
    HV_S2R_TEST_WHOLE,    /* 4: all but the boot core together */
    HV_S2R_TEST_STEPS,
};

/* Not a step of the test: the SoC's sleep (hv_s2r_soc.h), for hv_s2r_test_where(). */
#define HV_S2R_STEP_SOC 6

#define HV_S2R_TEST_ORDER "124"
#define HV_S2R_TEST_MAX_S 3000
/* Between two epochs, and the least time one stays open. */
#define HV_S2R_TEST_GAP_S 3
#define HV_S2R_TEST_MIN_S 5
/* A desktop always has a timer due within its clock tick (15.6 ms). A held core has its interrupts
 * masked, so one that is due then is only late by the few milliseconds a freeze takes; this is the
 * time the cores need to be held before it would wake one. */
#define HV_S2R_TEST_HEADROOM_MS 2

enum hv_s2r_test_event {
    HV_S2R_TEST_NOTHING,
    HV_S2R_TEST_OPEN,
    HV_S2R_TEST_CLOSE,
};

enum hv_s2r_test_result {
    HV_S2R_TEST_NOT_RUN,
    HV_S2R_TEST_PASSED,
    HV_S2R_TEST_TIME_UP, /* not often enough, without a failure */
    HV_S2R_TEST_FAILED,
};

struct hv_s2r_test {
    u32 start_s;                 /* 0: no test */
    u8 order[HV_S2R_TEST_STEPS]; /* ends with HV_S2R_TEST_NONE */
    u32 pos;                     /* the next one in order[] */
    u32 step;                    /* the open one, or the last one */
    bool open;
    bool done;
    u64 next;         /* when to look for the next step */
    u64 since, until; /* of the open epoch */
    u8 result[HV_S2R_TEST_STEPS];
};

/* What one step may take, in seconds. */
static inline u32 hv_s2r_test_budget_s(u32 step)
{
    return step == HV_S2R_TEST_REHEARSE ? 20 : step == HV_S2R_TEST_WHOLE ? 60 : 45;
}

/* The steps there are, each at most once: false for anything else. */
static inline bool hv_s2r_test_order(const char *s, struct hv_s2r_test *t)
{
    u32 seen = 0, n = 0;

    for (; *s && *s != '\n'; s++) {
        u32 step = (u32)(*s - '0');

        if (step <= HV_S2R_TEST_NONE || step >= HV_S2R_TEST_STEPS || step == HV_S2R_TEST_NO_STEP ||
            (seen >> step & 1))
            return false;
        seen |= 1u << step;
        t->order[n++] = (u8)step;
    }
    return n;
}

/* wins2rtest=<seconds>[:<steps>]: true and *t set only for a line that is right. */
static inline bool hv_s2r_test_parse(const char *s, struct hv_s2r_test *t)
{
    struct hv_s2r_test new = {0};

    for (int digits = 0; *s >= '0' && *s <= '9' && digits < 5; s++, digits++)
        new.start_s = new.start_s * 10 + (u32)(*s - '0');
    if (!new.start_s || new.start_s > HV_S2R_TEST_MAX_S || (*s && *s != '\n' && *s != ':'))
        return false;
    if (!hv_s2r_test_order(*s == ':' ? s + 1 : HV_S2R_TEST_ORDER, &new))
        return false;
    *t = new;
    return true;
}

static inline void hv_s2r_test_begin(struct hv_s2r_test *t, u64 now, u64 freq)
{
    t->next = now + t->start_s * freq;
}

/*
 * One look at the clock, from the host tick. passed: the open step has run often enough; failed:
 * something did not come back. The caller opens or closes the epoch of t->step.
 */
static inline enum hv_s2r_test_event hv_s2r_test_tick(struct hv_s2r_test *t, u64 now, u64 freq,
                                                      bool passed, bool failed)
{
    if (!t->start_s || t->done)
        return HV_S2R_TEST_NOTHING;
    if (t->open) {
        bool enough = passed && now >= t->since + HV_S2R_TEST_MIN_S * freq;

        if (!failed && !enough && now < t->until)
            return HV_S2R_TEST_NOTHING;
        t->result[t->step] = failed   ? HV_S2R_TEST_FAILED
                             : passed ? HV_S2R_TEST_PASSED
                                      : HV_S2R_TEST_TIME_UP;
        t->open = false;
        t->done = failed;
        t->next = now + HV_S2R_TEST_GAP_S * freq;
        return HV_S2R_TEST_CLOSE;
    }
    if (now < t->next)
        return HV_S2R_TEST_NOTHING;

    u32 step = t->order[t->pos];

    if (step == HV_S2R_TEST_NONE) {
        t->done = true;
        return HV_S2R_TEST_NOTHING;
    }
    t->pos++;
    t->step = step;
    t->open = true;
    t->since = now;
    t->until = now + hv_s2r_test_budget_s(step) * freq;
    return HV_S2R_TEST_OPEN;
}

/* The parts of one attempt; the `where` byte of its record has the step too. */
enum hv_s2r_test_phase {
    HV_S2R_PHASE_ASK = 1, /* the request is out */
    HV_S2R_PHASE_HELD,    /* waiting until the cores are held */
    HV_S2R_PHASE_HOLD,    /* they are */
    HV_S2R_PHASE_START,   /* they have their order, waiting for them */
    HV_S2R_PHASE_COMPARE,
};

/* Of HV_S2R_STEP_SOC.  None between LAST and UP: a note is a write on the PMU's bus, which the
 * commit has for itself by then. */
enum hv_s2r_soc_phase {
    HV_S2R_SOC_PHASE_CHECK = 1, /* can still be called off */
    HV_S2R_SOC_PHASE_ARMED,     /* cannot any more */
    HV_S2R_SOC_PHASE_COPROC,    /* the GPU, the PMP and the SSD stopped */
    HV_S2R_SOC_PHASE_SMC,       /* the SMC told */
    HV_S2R_SOC_PHASE_CPUS,      /* the other cores off */
    HV_S2R_SOC_PHASE_IO,        /* USB and PCIe down */
    HV_S2R_SOC_PHASE_LAST,      /* right before the last watchdog */
    HV_S2R_SOC_PHASE_UP = 9,    /* the boot core is back, and the SoC's own steps are done */
    HV_S2R_SOC_PHASE_START,     /* the other cores started */
    HV_S2R_SOC_PHASE_PCIE_UP,
    HV_S2R_SOC_PHASE_SSD_UP,    /* and the N1's fabric */
    HV_S2R_SOC_PHASE_COPROC_UP, /* the MTP, the SEP and the external displays */
    HV_S2R_SOC_PHASE_DONE,      /* the PMP, and the PMU given back */
    HV_S2R_SOC_PHASE_WAIT,      /* waiting for the other cores */
};

static inline u8 hv_s2r_test_where(u32 step, u32 phase)
{
    return (u8)(0x80 | (step & 7) << 4 | (phase & 0xf));
}

/* The low bits of an S2R_FAIL record's syndrome have the details, bits 28..31 one of these. */
enum hv_s2r_test_fail {
    /* a core did not come back: bits 0..7 its state, 8 from a sleep of the SoC, 9 it is off */
    HV_S2R_FAIL_LOST = 1,
    HV_S2R_FAIL_DIFFERS, /* a register did: bits 0..15 its index, 0xffff for one of EL2's */
    HV_S2R_FAIL_NO_WAKE, /* came back another way: bits 0..7 its state, 8..15 times through it */
    HV_S2R_FAIL_FREEZE,  /* not all of the cores: bits 0..9 were held, 10..19 came back */
    HV_S2R_FAIL_TWICE,   /* through its wake again for one request: bits 0..7 its state */
};

static inline u32 hv_s2r_test_fail_word(enum hv_s2r_test_fail what, u32 details)
{
    return (u32)what << 28 | (details & 0xfffffff);
}

/* hv_s2r.c: payload.c's line, the guest's start, and what the host tick and the steps ask. */
void hv_s2r_test_set(const char *line);
void hv_s2r_test_start(u64 now, u64 freq);
bool hv_s2r_test_armed(void);
/* The step whose epoch is open, HV_S2R_TEST_NONE outside of the test. */
enum hv_s2r_test_step hv_s2r_test_now(void);
enum hv_s2r_test_event hv_s2r_test_poll(u64 now, u64 freq);
/* After the epoch of a CLOSE has ended. */
void hv_s2r_test_closed(void);
/* For the tick's record once the first step has started: the counts and results so far. */
bool hv_s2r_test_record(u64 *esr, u64 *addr);
/* Two bits of enum hv_s2r_test_result for each step, HV_S2R_TEST_REHEARSE lowest. The records have
 * room for the first four. */
u32 hv_s2r_test_results(void);
/* Whether its first step has begun. */
bool hv_s2r_test_started(void);
/* Bits 0..3 the number of cores that passed the rehearsal, 4..7 its last enum hv_vcpu_refusal. */
u8 hv_s2r_test_rehearsed(void);

/* hv.c: one attempt of the boot core in the exit record; no-ops outside of a trial. */
void hv_windows_s2r_mark(u32 step, int cpu, u64 cores, u32 attempt);
void hv_windows_s2r_phase(u32 step, u32 phase);
/* As phase(), but the caller writes *where, the record's second byte, itself: whether it should. */
bool hv_windows_s2r_where(u32 step, u32 phase, u8 *where);
void hv_windows_s2r_mark_end(void);
/* The SoC slept while CNTPCT moved by @moved: a host tick that is late by that is not a stuck one,
 * and a trial's limit does not count it (hv_trial.h). */
void hv_windows_trial_slept(u64 moved);
/* The longest a sleep of the SoC may be, in seconds; 0 outside of a trial: any. */
u32 hv_windows_trial_sleep_limit(void);
/* The first failure stays in the record. lost: the guest misses a core, or must not have it back,
 * so the session ends in a restart, in a trial or not. */
void hv_windows_s2r_fail(int cpu, u32 word, u64 was, u64 is, bool lost);

#endif
