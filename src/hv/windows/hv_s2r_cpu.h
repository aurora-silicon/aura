/* SPDX-License-Identifier: MIT */
/*
 * Guest cores through the way back of a power loss, during Modern Standby: one at a time
 * (winsleep=3), then all but the boot core together (winsleep=4), which is the state a sleep of
 * the SoC is committed from (winsleep=5, hv_s2r_soc.h).
 *
 * A sleep of the SoC takes every core's registers, caches and EL2 set-up with it.  No core can be
 * made to lose them alone: on this family a core that powers off while the SoC stays up does not
 * answer the start registers any more; only the reset of the power manager that comes with a sleep
 * brings it back.  A T8142 core that aura switched off by itself stayed off, and the Linux driver
 * lets its cores stop themselves only for a sleep, for the same reason.  So an idle core that is
 * asked saves everything and waits at EL2 with its interrupts masked: it is held.  The boot core
 * then tells it one of these:
 *
 *   run on    nothing was lost, back to the guest;
 *   re-enter  it overwrites what a power loss would take, turns its MMU off and jumps to where the
 *             reset path hands over, smp_cycle_wake(), on its wake stack.  From there on it is the
 *             way back of a real sleep: EL2's translation, the hypervisor's registers, the
 *             guest's, and everything compared.  Only the reset itself is left unproven, and a
 *             mistake costs one core and not a sleeping machine;
 *   go off    from a sleep that nothing can call off any more: it stops itself, and all of them
 *             are started together once the SoC is up again.
 *
 * The boot core runs it from its own idle hook.  The core that is asked only answers.
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. A core is told to go off and the sleep does not follow: it is lost, see above.  Only
 *     hv_s2r_cpu_off() says it, and that is called past the last step that can refuse.
 *  2. The asked core never answers (it runs the guest, or left standby).  The request is taken
 *     back after a short wait.  Asking and answering are one compare-and-swap each way, so a late
 *     answer cannot meet a request that is already gone.
 *  3. A held core waits for a word that never comes.  Every path of the boot core past the request
 *     ends in one for each core that answered, also for one that is late.
 *  4. A core does not come back.  The guest has lost it and will stop in time; nothing at EL2 can
 *     repair it.  It goes on record with how far the core got, no other core is asked, and the
 *     session ends in a restart (hv_windows_s2r_fail()).
 *  5. On the way back the MMU is off, and a cached copy is invisible.  What is read then is
 *     cleaned to memory before, and the stack used then is uncached memory of its own: the
 *     core's normal stack holds the frames it returns to.  What the boot core still writes next to
 *     it is read only with the MMU on again.
 *  6. The core's caches are lost with it.  Its stack and its saved registers are cleaned by
 *     address.  Other dirty lines are the hardware's to write back, as in any core power-down.
 *  7. A register that the snapshot tables do not list comes back with its reset value and is
 *     silent corruption.  After the return everything is saved again and compared, the
 *     hypervisor's registers included, while the core still waits at EL2.  One that differs
 *     never runs the guest again: the first difference goes on record, and the session ends as
 *     for a lost core (4).  The boot core, whose tick would end it, restarts the Mac itself.
 *     A register in neither list stays invisible here too, and so does one that the rehearsal
 *     does not overwrite: EL2's vectors and the parts' own registers.
 *  8. An interrupt for the core is lost while it is off, or waits while it is held.  It sends
 *     itself one after the return, so anything pending for the guest is looked at again.
 *  9. A fault on the way back would fault again on an incomplete set-up.  There is nothing to
 *     run then; `state` tells the boot core how far it got.
 *
 * All together (the freeze), also:
 *
 * 10. A core still has work, or will in a moment.  The boot core asks only when every other core
 *     waits at EL2, each came back whole on its own, no guest timer is near and nothing is
 *     pending for the boot core (hv_s2r_freeze_decide()).  A core that aura knows and the guest
 *     does not run would stay awake through a sleep, so it blocks too.  If one core then does not
 *     answer, all run on.
 * 11. With its last core a cluster goes off, and a read of a core's own registers then hangs the
 *     bus.  From hv_s2r_cpu_off() on only the power manager's words are read.
 * 12. Cores started one after the other, each waited for, do not come back: only the first of each
 *     cluster did under Linux.  smp_cycle_start() writes for all of them at once.
 * 13. A core that is back would run the guest while others are off, and an interrupt it sends
 *     them, or a rendezvous, is lost or late.  Each waits at EL2 until all are back and it was
 *     found whole.
 * 14. A core that is back before the boot core knows how long the sleep was would put the old
 *     timers back.  It waits for `go` with its registers still saved.
 * 15. A core comes through its reset once more for the same request.  Its context is used up: it
 *     stays at EL2, and the session ends.
 * 16. The request itself wakes the core, and a guest that is let go for that leaves its idle state
 *     and comes back to it with other timers than the ones the boot core looked at.  On a T8142
 *     every try to sleep ended there, with a timer due at once.  A core with nothing for the
 *     guest is held right from its wait (hv_s2r_cpu_waited()); one with an interrupt goes the
 *     long way, and the look with all of them held then sees its new timers.
 * 17. An interrupt for the guest comes to a core that is held already, and would wait for the
 *     whole sleep.  The core says so, and the sleep is called off (hv_s2r_cpu_stirred()).
 *
 * And for the turns of the single cores again:
 *
 * 18. A core is up at every look, though the guest idles nearly all the time: the looks come right
 *     after the boot core's own wake, and the core that wakes it is still up then.  On a T8142 one
 *     core missed its turn 238 times in a row while the others took theirs again and again, and
 *     without it no freeze is ever tried.  So the cores still to do come first, they are given the
 *     same moment to come to rest as before a freeze, and with none of them there the next look is
 *     soon.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_S2R_CPU_H
#define HV_S2R_CPU_H

/*
 * Who moves it: the boot core sets REQUEST and takes it back (REQUEST to IDLE); the core moves
 * REQUEST to SAVING and everything after; the boot core ends with IDLE.
 */
enum hv_s2r_cpu_state {
    HV_S2R_CPU_IDLE = 0,
    HV_S2R_CPU_REQUEST,
    HV_S2R_CPU_SAVING,
    HV_S2R_CPU_DOWN,    /* it stopped itself, on its way off */
    HV_S2R_CPU_MMU_ON,  /* back, on its own stack again */
    HV_S2R_CPU_REFUSED, /* not a core that can be saved now (enum hv_vcpu_refusal) */
    HV_S2R_CPU_HELD,    /* everything saved, waiting for its order */
    HV_S2R_CPU_AWAKE,   /* done: everything is back, or was never lost */
};

/* What the boot core answers a held core. */
enum hv_s2r_cpu_order {
    HV_S2R_CPU_WAIT = 0,
    HV_S2R_CPU_RUN_ON,
    HV_S2R_CPU_REENTER,
    HV_S2R_CPU_GO_OFF,
};

/* The core is done with this one, whatever the outcome. */
static inline int hv_s2r_cpu_settled(unsigned int state)
{
    return state == HV_S2R_CPU_REFUSED || state == HV_S2R_CPU_AWAKE;
}

/* Whose turn it can be (failure mode 18): those of `cores` not seen yet, or all of them again. */
static inline unsigned long long hv_s2r_cpu_wanted(unsigned long long cores,
                                                   unsigned long long seen)
{
    return cores & ~seen ? cores & ~seen : cores;
}

/* The next of `cores` after `last`, round and round; -1 if there is none. */
static inline int hv_s2r_cpu_next(unsigned long long cores, int last)
{
    for (int i = 1; i <= 64; i++) {
        int cpu = (last + i) & 63;

        if ((cores >> cpu) & 1)
            return cpu;
    }
    return -1;
}

/* Why the cores are not all held now (failure mode 10). */
enum hv_s2r_freeze_verdict {
    HV_S2R_FREEZE_OK = 0,
    HV_S2R_FREEZE_NOT_PROVEN, /* a core has not come back on its own yet */
    HV_S2R_FREEZE_NOT_GUEST,  /* a core is up that the guest does not run */
    HV_S2R_FREEZE_AWAKE,      /* a core runs the guest */
    HV_S2R_FREEZE_TIMER,      /* a guest timer is near */
    HV_S2R_FREEZE_PENDING,    /* the boot core has an interrupt */
    HV_S2R_FREEZE_VERDICTS,
};

struct hv_s2r_freeze_state {
    unsigned long long others;   /* every started core but the boot core, by CPU index */
    unsigned long long proven;   /* passed this epoch's rehearsal, and came back on its own */
    unsigned long long in_guest; /* running the guest */
    unsigned long long idle;     /* waiting at EL2 for it */
    unsigned long long deadline; /* the nearest guest timer, every core's, host counter */
    unsigned long long now, freq;
    int pending; /* the boot core's own interrupts */
};

/* A freeze without a sleep should take under 5 ms.  This leaves room for a core or two that are
 * slow. */
#define HV_S2R_FREEZE_HEADROOM_MS 200

/* For a record: the verdict most freezes were not taken for in bits 0..2, and in bits 3..7 how
 * often that was, as the number of bits of the count.  0: none was refused. */
static inline unsigned char hv_s2r_freeze_not_byte(const unsigned int not[HV_S2R_FREEZE_VERDICTS])
{
    unsigned int most = HV_S2R_FREEZE_OK, bits = 0;

    for (unsigned int v = HV_S2R_FREEZE_OK + 1; v < HV_S2R_FREEZE_VERDICTS; v++)
        if (not[v] && (most == HV_S2R_FREEZE_OK || not[v] > not[most]))
            most = v;
    if (most == HV_S2R_FREEZE_OK)
        return 0;
    for (unsigned int n = not[most]; n; n >>= 1)
        bits++;
    return (unsigned char)((bits < 31 ? bits : 31) << 3 | most);
}

static inline enum hv_s2r_freeze_verdict hv_s2r_freeze_decide(const struct hv_s2r_freeze_state *s)
{
    if (!s->others || (s->others & ~s->proven))
        return HV_S2R_FREEZE_NOT_PROVEN;
    if (s->others & ~s->in_guest)
        return HV_S2R_FREEZE_NOT_GUEST;
    if (s->others & ~s->idle)
        return HV_S2R_FREEZE_AWAKE;
    if (s->deadline <= s->now || s->deadline - s->now < s->freq / 1000 * HV_S2R_FREEZE_HEADROOM_MS)
        return HV_S2R_FREEZE_TIMER;
    if (s->pending)
        return HV_S2R_FREEZE_PENDING;
    return HV_S2R_FREEZE_OK;
}

/*
 * X(name, bits compared): EL2's own live registers on an idle core, past what the snapshot's host
 * table has.  In restore order: a timer's compare value before its control.  ELR and SPSR are the
 * way back to the guest and are read again after the idle wait.
 */
#define HV_S2R_ALL_BITS   (~0ULL)
#define HV_S2R_TIMER_BITS (~4ULL) /* ISTATUS moves with the counter */

#define HV_S2R_EL2_REGS(X)                                                                         \
    X(VBAR_EL2, HV_S2R_ALL_BITS)                                                                   \
    X(SYS_IMP_APL_SIQ_CFG_EL1, HV_S2R_ALL_BITS)                                                    \
    X(SYS_IMP_APL_C1_6_EL1, HV_S2R_ALL_BITS)                                                       \
    X(SYS_IMP_APL_DEEP_SLEEP_EL1, HV_S2R_ALL_BITS)                                                 \
    X(SYS_IMP_APL_PMCR0, ~(1ULL << 11)) /* the interrupt status */                                 \
    X(ICH_VMCR_EL2, HV_S2R_ALL_BITS)                                                               \
    X(ICH_AP0R0_EL2, HV_S2R_ALL_BITS)                                                              \
    X(ICH_AP1R0_EL2, HV_S2R_ALL_BITS)                                                              \
    X(CNTP_CVAL_EL0, HV_S2R_ALL_BITS)                                                              \
    X(CNTP_CTL_EL0, HV_S2R_TIMER_BITS)                                                             \
    X(CNTV_CVAL_EL0, HV_S2R_ALL_BITS)                                                              \
    X(CNTV_CTL_EL0, HV_S2R_TIMER_BITS)                                                             \
    X(ESR_EL2, HV_S2R_ALL_BITS)                                                                    \
    X(FAR_EL2, HV_S2R_ALL_BITS)                                                                    \
    X(HPFAR_EL2, HV_S2R_ALL_BITS)                                                                  \
    X(ELR_EL2, HV_S2R_ALL_BITS)                                                                    \
    X(SPSR_EL2, HV_S2R_ALL_BITS)

/* hv_s2r_cpu.c, at EL2 */
void hv_s2r_cpu_init(int freeze);
void hv_s2r_cpu_limit(int cycle, int freeze);
/* For the test of the steps (hv_s2r_test.h): the cores that can be asked; whether its step has
 * passed; whether something failed; the counts for the tick's record. */
unsigned long long hv_s2r_cpu_cores(void);
int hv_s2r_cpu_passed(unsigned int step);
int hv_s2r_cpu_stopped(void);
void hv_s2r_cpu_test_record(unsigned long *esr, unsigned long *addr);
/* The attempt an SError meets, or the last one before it (hv_exit_record.h). */
struct hv_exit_s2r_serror;
void hv_s2r_cpu_fault(struct hv_exit_s2r_serror *s);
/* From hv_s2r_idle().  `proven` has the cores whose registers passed the rehearsal. */
void hv_s2r_cpu_idle(int standby, unsigned long long proven);
/* From hv_guest_idle_wait(), right after the wait (16). */
void hv_s2r_cpu_waited(void);
/* Those of the held @cores that got an interrupt since (17). */
unsigned long long hv_s2r_cpu_stirred(unsigned long long cores);
struct hv_s2r_report;
/* Prints the epoch and adds its cores and freezes to `r`. */
void hv_s2r_cpu_epoch_end(struct hv_s2r_report *r);

/* winsleep=5 (hv_s2r_soc.h): the boot core's own context and wake stack, set up at boot. */
int hv_s2r_cpu_boot_init(void);
/* Points the boot core's reset at its wake stack and the context; right before the commit. */
int hv_s2r_cpu_boot_arm(void);
/* Cleans the boot core's stack from the caller up, and the context, to memory. */
void hv_s2r_cpu_boot_clean(void);
/* Past the last refusal of a sleep: the held @cores stop themselves.  Gives them the time to, and
 * returns those the power manager then has as off.  The sleep goes on either way. */
unsigned long long hv_s2r_cpu_off(unsigned long long cores);
/* On the way back, once the clusters and the memory are up: starts them, and does not wait. */
void hv_s2r_cpu_start(unsigned long long cores);
/* Moves every saved timer of @cores and the boot core by @add, saturating. */
void hv_s2r_cpu_shift_saved(unsigned long long cores, unsigned long long add);

enum hv_s2r_cpu_boot {
    HV_S2R_CPU_BOOT_NOT_DOWN, /* down() returned: nothing was committed */
    HV_S2R_CPU_BOOT_WHOLE,    /* slept, and every register came back */
    HV_S2R_CPU_BOOT_REFUSED,  /* the guest's registers cannot be saved now */
};
enum hv_s2r_cpu_boot hv_s2r_cpu_boot_cycle(unsigned long (*down)(void *arg),
                                           void (*early)(void *arg), void (*up)(void *arg),
                                           void *arg);

#endif
