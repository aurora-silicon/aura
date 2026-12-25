/* SPDX-License-Identifier: MIT */
/*
 * Suspend to RAM under a Windows guest, the part that decides when and in which mode.
 *
 * Windows on Arm knows no S3, so the sleep is aura's own: during Modern Standby, once every core
 * in the guest waits at EL2, aura saves the cores, sleeps the SoC and puts everything back, and
 * the guest only sees a long wait (hv_vcpu_snapshot.h).  It is an opt-in, in steps, so that each
 * step can be proven on the machine before the next one is allowed:
 *
 *   winsleep=1  Modern Standby only
 *   winsleep=2  and, during standby, each idle core saves, clobbers and restores its registers
 *               and checks that all came back.  The SoC never sleeps.
 *   winsleep=3  and each core that passed that is also held at EL2 and comes back through the
 *               reset path's own way, one at a time (hv_s2r_cpu.h).  No core loses its power:
 *               outside of a sleep it would stay off.  The SoC never sleeps.
 *   winsleep=4  and, once each core did that, all of them but the boot core are held together
 *               and come back that way, which is the state a sleep is committed from.  The SoC
 *               never sleeps.
 *   winsleep=5  and, from such a freeze, the SoC sleeps while the guest allows it
 *               (hv_s2r_soc.h).
 *
 * Below winsleep=5 nothing commits a sleep; hv_soc_sleep_query() says so (HV_SOC_SLEEP_NO_COMMIT).
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. A typo or an option from a newer build could turn on more than was asked.  Only the exact
 *     values above count; anything else is off.
 *  2. winsleep=2 and up must still offer Modern Standby, or there is no standby to rehearse in.
 *  3. The idle path is hot and runs on every core.  Below winsleep=2 the hook is one load;
 *     from there, each core rehearses at most once a second and only during a standby epoch.
 *  4. Two cores rehearse at the same time.  Each has its own two snapshots and next time.
 *  5. A register that does not come back leaves the guest with the wrong value.  The first
 *     failure is printed with both values and stops all rehearsals until the next boot, so one
 *     bad register cannot be hit again on every core.
 *  6. A core that refuses (hv_vcpu_refusal()) would refuse once a second.  It is counted and
 *     reported once with the epoch, not printed each time.
 *  7. No memory for the snapshots means no rehearsal, not a failed boot.
 *
 * aura's console is not readable from Windows, so the last finished epoch also goes back to the
 * guest: HV_STANDBY_CTL_EXIT returns hv_s2r_report_word() (hv.h).  Glass's AppleCpuFreqPep
 * already stores that return in its service key as StandbyLastRet on every wake.
 *
 *  8. An older reader treats EXIT's x0 as "1 accepted".  Below winsleep=2 it is exactly 1, and
 *     bit 0 is always set.
 *  9. The PEP keeps the low 32 bits as a LONG.  The word fits in 31 bits, so it never reads
 *     negative and nothing is cut off.
 * 10. A field that overflows would change its neighbour.  Counts saturate, masks keep their
 *     width (HV_S2R_REPORT_CPUS cores; T8142 has 10).
 * 11. EXIT also comes with the display already on, no epoch ending.  The word stays the one of the
 *     last finished epoch; it is not cleared.
 * 12. "Nothing ran" must not read like "everything failed": the armed bit and the mode say what
 *     was asked, the masks what passed, and a stop has its own bit even after earlier passes.
 * 13. winsleep=5 has more to say than there are bits.  With mode 5 the two core masks give way to
 *     the SoC's sleeps, why there was none and what did not come back; the mode bits say which
 *     layout a reader has.  Each freeze proves every core anyway, which is what the masks said.
 * 14. A core that waits elsewhere is never gathered.  Windows waits in its platform idle state
 *     through AURASLP's ENTER_IDLE (hv_sleep.c) and not in a WFI: on the J815 one core sat there
 *     for a whole standby.  While hv_s2r_gathers(), that call waits in hv_guest_idle_wait() too.
 * 15. The SoC slept, and the guest goes straight back into the wait it never left: nobody looks
 *     whether the lid was opened.  hv_s2r_idle() says so, and the wait then ends once on every
 *     core, as a WFI may at any time; the PEP finds SOC_GENERATION moved and tells the drivers.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_S2R_H
#define HV_S2R_H

enum hv_s2r_mode {
    HV_S2R_OFF = 0,
    HV_S2R_STANDBY = 1,
    HV_S2R_REHEARSE = 2,
    HV_S2R_CYCLE = 3,
    HV_S2R_FREEZE = 4,
    HV_S2R_SOC = 5,
};

/* The value of winsleep=, ended by the string's or the line's end (failure mode 1). */
static inline enum hv_s2r_mode hv_s2r_parse_mode(const char *val)
{
    if (val[0] < '1' || val[0] > '5' || (val[1] != '\0' && val[1] != '\n'))
        return HV_S2R_OFF;
    return (enum hv_s2r_mode)(val[0] - '0');
}

/* Whether this core rehearses now (failure mode 3). */
static inline int hv_s2r_rehearsal_due(int on, int standby_active, unsigned long long now,
                                       unsigned long long next)
{
    return on && standby_active && now >= next;
}

/* Failure modes 8 to 12: one finished epoch, as HV_STANDBY_CTL_EXIT gives it back to the guest. */
#define HV_S2R_REPORT_CPUS 10

struct hv_s2r_report {
    int armed; /* the rehearsals were turned on at boot (winsleep=2 and up) */
    enum hv_s2r_mode mode;
    unsigned long long rehearsed; /* cores with a good rehearsal in the epoch */
    unsigned refused;             /* rehearsals a core refused */
    int rehearsal_stopped;        /* a register did not come back: rehearsals are off */
    unsigned long long cycled;    /* cores that came back whole through their wake (winsleep=3) */
    int cycle_stopped;            /* one of those or a freeze failed: they are off */
    unsigned freezes;             /* freezes that came back (winsleep=4) */
    unsigned soc_sleeps;          /* sleeps of the SoC that came back (winsleep=5) */
    unsigned soc_verdict;         /* the last reason there was none (enum hv_s2r_soc_verdict) */
    unsigned soc_failure; /* what did not come back (enum hv_s2r_soc_failure), 0 if all did */
    int soc_stopped;      /* a sleep failed: they are off */
};

/*
 * The word, bit by bit:
 *   0      always 1 ("accepted", as before)
 *   1      armed                     2..4   mode
 *   5      rehearsals stopped        6      wakes and freezes stopped
 *   7..16  rehearsed cores           17..26 cores back through their wake
 *   27..28 refused, at most 3        29     always 0 (was: a freeze of some of the cores)
 *   30     a freeze came back        31     always 0
 *
 * With mode 5, bits 7..26 are instead (failure mode 13):
 *   7..16  sleeps of the SoC, at most 1023    17..21 the last reason there was none
 *   22     sleeps stopped                     23..26 what did not come back
 */
static inline unsigned hv_s2r_report_word(const struct hv_s2r_report *r)
{
    const unsigned long long cpus = (1ULL << HV_S2R_REPORT_CPUS) - 1;
    unsigned w = 1;

    if (!r->armed)
        return w;
    w |= 1u << 1;
    w |= ((unsigned)r->mode & 7u) << 2;
    w |= (r->rehearsal_stopped ? 1u : 0u) << 5;
    w |= (r->cycle_stopped ? 1u : 0u) << 6;
    if (r->mode == HV_S2R_SOC) {
        w |= (r->soc_sleeps > 1023 ? 1023u : r->soc_sleeps) << 7;
        w |= (r->soc_verdict & 31u) << 17;
        w |= (r->soc_stopped ? 1u : 0u) << 22;
        w |= (r->soc_failure & 15u) << 23;
    } else {
        w |= (unsigned)(r->rehearsed & cpus) << 7;
        w |= (unsigned)(r->cycled & cpus) << 17;
    }
    w |= (r->refused > 3 ? 3u : r->refused) << 27;
    w |= (r->freezes ? 1u : 0u) << 30;
    return w;
}

/* hv_s2r.c, at EL2 */
void hv_s2r_set_mode(enum hv_s2r_mode mode);
int hv_s2r_standby_wanted(void);
int hv_s2r_standby_disabled(void);
unsigned long long hv_s2r_limit_mode(unsigned long long max_mode);
unsigned long long hv_s2r_caps_word(int winhib);
void hv_s2r_init(void);
/* 14: whether the steps want every idle core in hv_guest_idle_wait(). */
int hv_s2r_gathers(void);
/* From hv_guest_idle_wait(); true when the SoC slept meanwhile (15). */
int hv_s2r_idle(void);
void hv_s2r_epoch_end(void);
/* HV_STANDBY_CTL_EXIT's answer: 1, or the last finished epoch's hv_s2r_report_word(). */
unsigned int hv_s2r_exit_word(void);

#endif
