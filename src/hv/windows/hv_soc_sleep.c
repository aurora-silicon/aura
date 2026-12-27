/* SPDX-License-Identifier: MIT */
/*
 * The read-only SoC sleep query for the Windows guest: see hv_soc_sleep.h for what it answers
 * and the ways it could go wrong.  Set up once at boot from the ADT; the query itself reads
 * PMGR power-state words and aura's own state, and nothing else.
 */

#include "hv_soc_sleep.h"
#include "adt.h"
#include "ctxr_exec.h"
#include "hv.h"
#include "hv_exc_internal.h"
#include "hv_platform.h"
#include "hv_s2r_soc.h"
#include "mtp_handoff.h"
#include "pcie.h"
#include "pmgr.h"
#include "smp.h"
#include "utils.h"
#include "wdt.h"

extern u64 hv_cpus_in_guest;
extern u64 hv_cpus_idle_el2;

struct hv_soc_sleep_coproc_entry {
    const char *name; /* under /arm-io */
    u64 psreg[HV_SOC_SLEEP_MAX_GATES];
    u32 ngates;
};

/*
 * The coprocessors the Linux T8142 sleep stops or hands over, found here by ADT name.  The
 * must-stop ones count by their PMGR power gates; the protocol ones by their presence only, as
 * their sleep is their owner's (the ADT lists no gate for them).
 */
static struct hv_soc_sleep_coproc_entry hv_soc_sleep_table[HV_SOC_SLEEP_COPROC_COUNT] = {
    [HV_SOC_SLEEP_COPROC_DCP] = {"dcp"},         [HV_SOC_SLEEP_COPROC_DCPEXT0] = {"dcpext0"},
    [HV_SOC_SLEEP_COPROC_DCPEXT1] = {"dcpext1"}, [HV_SOC_SLEEP_COPROC_PMP] = {"pmp"},
    [HV_SOC_SLEEP_COPROC_GPU] = {"gfx-asc"},     [HV_SOC_SLEEP_COPROC_ANS] = {"ans"},
    [HV_SOC_SLEEP_COPROC_MTP] = {"mtp"},         [HV_SOC_SLEEP_COPROC_AOP] = {"aop"},
    [HV_SOC_SLEEP_COPROC_SMC] = {"smc"},         [HV_SOC_SLEEP_COPROC_SEP] = {"sep"},
};

static bool hv_soc_sleep_ready;
static u64 hv_soc_sleep_boot_reasons;
static u64 hv_soc_sleep_unresolved;
static u64 hv_soc_sleep_last;
static u64 hv_soc_sleep_next; /* CNTPCT of the idle-path sampler's next sample */
/*
 * Failure mode 11.  Each core's next guest timer deadline in the host counter, written by that
 * core as it goes idle in a standby epoch.  0, a core that has not written one yet, counts as
 * due now, so a missing record can only understate the headroom.
 */
static unsigned long long hv_soc_sleep_deadline[MAX_CPUS];
/* What it was made of, for hv_soc_sleep_print_nearest(). */
static struct {
    u64 at, vctl, vcval, voff, pctl, pcval;
} hv_soc_sleep_timers[MAX_CPUS];
static u32 hv_soc_sleep_headroom[HV_SOC_SLEEP_HEADROOM_COUNT];

#ifndef RELEASE
/* Failure mode 16: which guest code reached a trapped page in the epoch, by its address. */
#define HV_SOC_SLEEP_TRAPS 12
static struct hv_soc_sleep_trap {
    u64 pc;
    u64 page;
    u32 count;
} hv_soc_sleep_traps[HV_SOC_SLEEP_TRAPS];
static u32 hv_soc_sleep_traps_more;
#endif

/* hv_soc_sleep_gate_words()'s view of the ADT's PMGR table (failure mode 12). */
static int hv_soc_sleep_pmgr_lookup(void *ctx, unsigned int die, unsigned int id,
                                    struct hv_soc_sleep_gate_view *out)
{
    struct pmgr_gate gate;

    (void)ctx;
    if (pmgr_device_gate(die, id, &gate) < 0)
        return -1;
    out->found = gate.found;
    out->virt = gate.virt;
    out->psreg = gate.psreg;
    out->parent[0] = gate.parent[0];
    out->parent[1] = gate.parent[1];
    return 0;
}

/* All of a must-stop node's power words, or false: one it cannot resolve leaves it unresolved. */
static bool hv_soc_sleep_resolve_gates(const char *path, struct hv_soc_sleep_coproc_entry *e)
{
    unsigned long long words[HV_SOC_SLEEP_MAX_GATES];
    unsigned int n = 0;
    int node = adt_path_offset(adt, path);
    u32 len = 0;

    if (node < 0 || !adt_getprop(adt, node, "power-gates", &len) || !len || len % 4 ||
        len / 4 > HV_SOC_SLEEP_MAX_GATES)
        return false;
    for (u32 i = 0; i < len / 4; i++) {
        struct pmgr_gate gate;

        if (pmgr_adt_gate(path, "power-gates", i, &gate) < 0 || !gate.found)
            return false;
        if (hv_soc_sleep_gate_words(hv_soc_sleep_pmgr_lookup, NULL, gate.die, gate.id, words, &n) <
            0)
            return false;
        if (gate.virt)
            printf("HV: soc sleep: %s gate %u is virtual (%.16s), its real parents count\n", path,
                   i, gate.name);
    }
    for (u32 i = 0; i < n; i++)
        e->psreg[i] = words[i];
    e->ngates = n;
    return true;
}

void hv_soc_sleep_init(void)
{
    char path[32];
    u64 lower, upper;

    if (!hv_soc_caps_get()->supports_soc_sleep_query)
        return;

    for (int i = 0; i < HV_SOC_SLEEP_COPROC_COUNT; i++) {
        struct hv_soc_sleep_coproc_entry *e = &hv_soc_sleep_table[i];

        snprintf(path, sizeof(path), "/arm-io/%s", e->name);
        e->ngates = 0;
        if (i < HV_SOC_SLEEP_COPROC_FIRST_PROTOCOL ? !hv_soc_sleep_resolve_gates(path, e)
                                                   : adt_path_offset(adt, path) < 0) {
            hv_soc_sleep_unresolved |= BIT(i);
            printf("HV: soc sleep: %s is not resolved; it blocks\n", path);
        }
        /* Logged so a first boot can check them against the Linux table. */
        for (u32 g = 0; g < e->ngates; g++)
            printf("HV: soc sleep: %s gate %u ps 0x%lx\n", path, g, (u64)e->psreg[g]);
    }

    /* The checks the Linux boot path makes before it offers an S2R mailbox, without writes. */
    if (!smp_resets_would_return_here())
        hv_soc_sleep_boot_reasons |= HV_SOC_SLEEP_RVBAR;
    if ((ctxr_range(CTXR_RANGE_D, &lower, &upper) || ctxr_exec_expected()) &&
        !ctxr_exec_window(NULL, NULL))
        hv_soc_sleep_boot_reasons |= HV_SOC_SLEEP_CTXR;
    if (pcie_sleep_reinit_possible() && !wdt_s2r_guard_supported())
        hv_soc_sleep_boot_reasons |= HV_SOC_SLEEP_PCIE_WDT;

    __atomic_store_n(&hv_soc_sleep_ready, true, __ATOMIC_RELEASE);
    printf("HV: soc sleep query offered (boot reasons 0x%lx, unresolved 0x%lx)\n",
           hv_soc_sleep_boot_reasons, hv_soc_sleep_unresolved);
}

/* Failure mode 14: for the commit's check of its own table against this one. */
int hv_soc_sleep_gate_word(unsigned int coproc, unsigned int i, unsigned long long *out)
{
    if (coproc >= HV_SOC_SLEEP_COPROC_FIRST_PROTOCOL || (hv_soc_sleep_unresolved & BIT(coproc)) ||
        i >= hv_soc_sleep_table[coproc].ngates)
        return -1;
    *out = hv_soc_sleep_table[coproc].psreg[i];
    return 0;
}

int hv_soc_sleep_supported(void)
{
    return hv_soc_caps_get()->supports_soc_sleep_query &&
           __atomic_load_n(&hv_soc_sleep_ready, __ATOMIC_ACQUIRE);
}

/* AURASTBY op 3.  Unlocked: a snapshot, see hv_soc_sleep.h. */
struct hv_soc_sleep_answer hv_soc_sleep_query(void)
{
    struct hv_soc_sleep_state s = {
        .qualified = hv_soc_sleep_supported(),
        .self = smp_id(),
        .can_commit = hv_s2r_soc_can_commit(),
        .guest_allowed = hv_s2r_soc_allowed(),
    };

    if (s.qualified) {
        s.boot_reasons = hv_soc_sleep_boot_reasons;
        s.unresolved = hv_soc_sleep_unresolved;
        s.standby_active = hv_standby_ctl(HV_STANDBY_CTL_QUERY) & 1;
        s.in_guest = __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE);
        s.idle_at_el2 = __atomic_load_n(&hv_cpus_idle_el2, __ATOMIC_ACQUIRE);
        s.el2_user = hv_windows_mtp_holds_soc() || hv_fb_shadow_running();
        if (hv_s2r_soc_pmp_ready())
            s.aura_stops |= BIT(HV_SOC_SLEEP_COPROC_PMP); /* 13 */
        if (s.guest_allowed) {                            /* 14 */
            unsigned int ports = hv_s2r_soc_dispext_ports();

            if (ports & BIT(0))
                s.aura_stops |= BIT(HV_SOC_SLEEP_COPROC_DCPEXT0);
            if (ports & BIT(1))
                s.aura_stops |= BIT(HV_SOC_SLEEP_COPROC_DCPEXT1);
            if (hv_s2r_soc_gpu_stops())
                s.aura_stops |= BIT(HV_SOC_SLEEP_COPROC_GPU); /* 15 */
        }
        for (int i = 0; i < HV_SOC_SLEEP_COPROC_FIRST_PROTOCOL; i++) {
            const struct hv_soc_sleep_coproc_entry *e = &hv_soc_sleep_table[i];

            if (s.unresolved & BIT(i))
                continue;
            /* Power words only: never the coprocessor's own registers. */
            for (u32 g = 0; g < e->ngates; g++)
                if (!hv_soc_sleep_ps_off(read32(e->psreg[g])))
                    s.coproc_on |= BIT(i);
        }
    }

    struct hv_soc_sleep_answer a = hv_soc_sleep_decide(&s);
    /* Logged when the reasons or the coprocessors change.  Which cores are awake changes on
     * nearly every call, so neither the mask nor its reason bit is part of the key. */
    u64 seen = (a.reasons & ~HV_SOC_SLEEP_VCPU_AWAKE) ^ (a.coprocs << 16);
    if (__atomic_exchange_n(&hv_soc_sleep_last, seen, __ATOMIC_RELAXED) != seen)
        printf("HV: soc sleep query: reasons 0x%lx coprocs 0x%lx vcpus 0x%lx\n", (u64)a.reasons,
               (u64)a.coprocs, (u64)a.vcpus);
    return a;
}

/* This core's next guest timer deadline, from its own EL02 timers (failure mode 11). */
static unsigned long long hv_soc_sleep_own_deadline(void)
{
    u64 vctl = mrs(CNTV_CTL_EL02), vcval = mrs(CNTV_CVAL_EL02), voff = mrs(CNTVOFF_EL2);
    u64 pctl = mrs(CNTP_CTL_EL02), pcval = mrs(CNTP_CVAL_EL02);
    /* Both in hv_host_counter()'s time, which is ahead of the timers' own after a sleep. */
    unsigned long long v = hv_soc_sleep_timer_deadline(vctl, vcval, voff + hv_timer_skew);
    unsigned long long p = hv_soc_sleep_timer_deadline(pctl, pcval, hv_timer_skew);

    hv_soc_sleep_timers[smp_id()] =
        (typeof(hv_soc_sleep_timers[0])){hv_host_counter(), vctl, vcval, voff, pctl, pcval};

    /* Fired, and nobody waits for it: it would read as due now for the whole epoch. */
    if (v == 0 && !hv_gic_cpuif_timer_reaches_guest(false))
        v = HV_SOC_SLEEP_NO_DEADLINE;
    if (p == 0 && !hv_gic_cpuif_timer_reaches_guest(true))
        p = HV_SOC_SLEEP_NO_DEADLINE;
    return v < p ? v : p;
}

unsigned long long hv_soc_sleep_nearest_deadline(unsigned long long mask)
{
    return hv_soc_sleep_min_deadline(hv_soc_sleep_deadline, MAX_CPUS, mask);
}

void hv_soc_sleep_print_nearest(unsigned long long mask)
{
    u64 nearest = hv_soc_sleep_nearest_deadline(mask);
    u64 now = hv_host_counter(), mhz = mrs(CNTFRQ_EL0) / 1000000;

    for (int i = 0; i < MAX_CPUS; i++) {
        if (!(mask & BIT(i)) || hv_soc_sleep_deadline[i] != nearest)
            continue;
        printf(
            "HV: soc sleep: nearest timer: CPU %d, recorded %lu us ago as %lu us away; virtual "
            "ctl %lu cval 0x%lx offset 0x%lx, physical ctl %lu cval 0x%lx, now 0x%lx\n",
            i, (now - hv_soc_sleep_timers[i].at) / mhz,
            nearest > hv_soc_sleep_timers[i].at ? (nearest - hv_soc_sleep_timers[i].at) / mhz : 0,
            hv_soc_sleep_timers[i].vctl, hv_soc_sleep_timers[i].vcval, hv_soc_sleep_timers[i].voff,
            hv_soc_sleep_timers[i].pctl, hv_soc_sleep_timers[i].pcval, now);
        return;
    }
}

/* One sample's headroom: the nearest deadline of the idle cores and this one, unless another
 * core is running the guest. */
static void hv_soc_sleep_note_headroom(void)
{
    u64 self = BIT(smp_id());
    u64 in_guest = __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE);
    u64 idle = __atomic_load_n(&hv_cpus_idle_el2, __ATOMIC_ACQUIRE);
    unsigned int b = HV_SOC_SLEEP_HEADROOM_AWAKE;

    if (!(in_guest & ~idle & ~self))
        b = hv_soc_sleep_headroom_bucket(hv_soc_sleep_nearest_deadline((in_guest & idle) | self),
                                         hv_host_counter(), mrs(CNTFRQ_EL0));
    __atomic_add_fetch(&hv_soc_sleep_headroom[b], 1, __ATOMIC_RELAXED);
}

/*
 * From hv_guest_idle_wait(), before the core marks itself idle: during a standby epoch, each
 * core records its next guest deadline, and one core runs the query at most once a second.
 * The query logs what changed (failure mode 10); the headroom waits for the epoch's end (11).
 */
void hv_soc_sleep_sample(void)
{
    if (!__atomic_load_n(&hv_soc_sleep_ready, __ATOMIC_ACQUIRE))
        return;

    int standby = hv_standby_ctl(HV_STANDBY_CTL_QUERY) & 1;
    u64 now = hv_host_counter();
    u64 next = __atomic_load_n(&hv_soc_sleep_next, __ATOMIC_RELAXED);

    if (standby)
        __atomic_store_n(&hv_soc_sleep_deadline[smp_id()], hv_soc_sleep_own_deadline(),
                         __ATOMIC_RELEASE);
    if (!hv_soc_sleep_sample_due(1, standby, now, next))
        return;
    if (!__atomic_compare_exchange_n(&hv_soc_sleep_next, &next, now + mrs(CNTFRQ_EL0), false,
                                     __ATOMIC_RELAXED, __ATOMIC_RELAXED))
        return;
    hv_soc_sleep_query();
    hv_soc_sleep_note_headroom();
}

/* From every trapped access of the guest: a few loads outside a standby epoch. */
void hv_soc_sleep_note_trap(unsigned long long pc, unsigned long long ipa)
{
#ifndef RELEASE
    if (!__atomic_load_n(&hv_soc_sleep_ready, __ATOMIC_ACQUIRE) || pc == 0 ||
        !(hv_standby_ctl(HV_STANDBY_CTL_QUERY) & 1))
        return;
    for (int i = 0; i < HV_SOC_SLEEP_TRAPS; i++) {
        struct hv_soc_sleep_trap *t = &hv_soc_sleep_traps[i];
        u64 seen = 0;

        if (__atomic_compare_exchange_n(&t->pc, &seen, pc, false, __ATOMIC_RELAXED,
                                        __ATOMIC_RELAXED))
            __atomic_store_n(&t->page, ipa & ~0xfffUL, __ATOMIC_RELAXED);
        else if (seen != pc)
            continue;
        __atomic_add_fetch(&t->count, 1, __ATOMIC_RELAXED);
        return;
    }
    __atomic_add_fetch(&hv_soc_sleep_traps_more, 1, __ATOMIC_RELAXED);
#else
    (void)pc;
    (void)ipa;
#endif
}

#ifndef RELEASE
static void hv_soc_sleep_print_traps(void)
{
    u32 more = __atomic_exchange_n(&hv_soc_sleep_traps_more, 0, __ATOMIC_RELAXED);

    for (int i = 0; i < HV_SOC_SLEEP_TRAPS; i++) {
        struct hv_soc_sleep_trap *t = &hv_soc_sleep_traps[i];
        u32 count = __atomic_exchange_n(&t->count, 0, __ATOMIC_RELAXED);
        u64 pc = __atomic_exchange_n(&t->pc, 0, __ATOMIC_RELAXED);

        if (count)
            printf("HV: soc sleep: epoch trapped accesses: %u to 0x%lx from 0x%lx\n", count,
                   t->page, pc);
    }
    if (more)
        printf("HV: soc sleep: epoch trapped accesses: %u from elsewhere\n", more);
}
#endif

/* From hv_standby_ctl() as the epoch ends: one line for the whole epoch, then a clean start. */
void hv_soc_sleep_epoch_end(void)
{
    u32 h[HV_SOC_SLEEP_HEADROOM_COUNT];
    u32 total = 0;

    if (!__atomic_load_n(&hv_soc_sleep_ready, __ATOMIC_ACQUIRE))
        return;
    for (int i = 0; i < HV_SOC_SLEEP_HEADROOM_COUNT; i++) {
        h[i] = __atomic_exchange_n(&hv_soc_sleep_headroom[i], 0, __ATOMIC_RELAXED);
        total += h[i];
    }
    for (int i = 0; i < MAX_CPUS; i++)
        __atomic_store_n(&hv_soc_sleep_deadline[i], 0, __ATOMIC_RELAXED);
#ifndef RELEASE
    hv_soc_sleep_print_traps();
#endif
    if (!total)
        return;
    printf("HV: soc sleep: epoch guest timer headroom <1ms %u <10ms %u <100ms %u <1s %u <10s %u "
           ">=10s %u none %u, core awake %u\n",
           h[HV_SOC_SLEEP_HEADROOM_1MS], h[HV_SOC_SLEEP_HEADROOM_10MS],
           h[HV_SOC_SLEEP_HEADROOM_100MS], h[HV_SOC_SLEEP_HEADROOM_1S],
           h[HV_SOC_SLEEP_HEADROOM_10S], h[HV_SOC_SLEEP_HEADROOM_LONGER],
           h[HV_SOC_SLEEP_HEADROOM_NONE], h[HV_SOC_SLEEP_HEADROOM_AWAKE]);
}
