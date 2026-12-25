/* SPDX-License-Identifier: MIT */

#include "fb.h"
#include "hv_ane_j804.h"
#include "hv_avd_j804.h"
#include "hv_ave_j804.h"
#include "hv_borealis_j804.h"
#include "hv_exc_internal.h"
#include "hv_isp_j804.h"
#include "hv_platform.h"
#include "hv_s2r.h"
#include "hv_s2r_cpu.h"
#include "hv_secboot.h"
#include "hv_sep_j804.h"
#include "hv_sleep.h"
#include "hv_soc_sleep.h"
#include "hv_sw_vel2.h"

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
/*
 * T8142 can return a Mu SP_EL0 value with its upper 32 bits cleared even
 * though SP_EL1 remains in the firmware's high VA window.  The first SP0
 * exception entry then underflows into unmapped low memory while saving x0/x1.
 *
 * Keep the workaround outside hv_pcpu_data: that structure is a debugger ABI.
 * It is deliberately restricted to Mu's pre-Windows timer phase; a legitimate
 * low userspace stack after ExitBootServices must never be canonicalized.
 */
static bool t8142_sp_el0_repair_logged[MAX_CPUS];
#endif


struct hv_pcpu_data pcpu[MAX_CPUS];

/*
 * Per-CPU EL2 time accounting; see docs/windows-el2-accounting.md.
 *
 * Every lower-EL vector in hv_asm.S brackets its handler with hv_el2_enter()
 * and hv_el2_exit(), so one "stay" is everything between the register spill
 * and the reload.  The handler may re-classify the stay with hv_el2_cause();
 * the last cause recorded before the return gets the whole stay, minus any
 * time spent waiting for bhl, which goes to HV_EL2_LOCK.
 *
 * Hot-path cost is two hv_host_counter() reads per stay (two more around a bhl
 * acquisition) and plain stores into this CPU's own cache-line-aligned record.
 * Each record has one writer, its CPU; the boot CPU only reads it, once a
 * second, in hv_report_t8142_el2_acct().  Nothing here prints or takes a lock.
 */
struct hv_el2_acct {
    u64 ticks[HV_EL2_CAUSES]; /* exclusive stay time per cause, host counter units */
    u64 count[HV_EL2_CAUSES]; /* stays per cause; HV_EL2_LOCK counts bhl acquisitions */
    u64 held;                 /* time this CPU held bhl */
    u64 longest;              /* longest stay since the last report; the reporter zeroes it */
    u64 entered;
    u64 lock_wait;
    u64 lock_taken;
    u32 cause;
} ALIGNED(64);

static struct hv_el2_acct hv_el2_acct[MAX_CPUS];

/* Single writer: a relaxed store is enough to keep the reporter's load untorn. */
static inline void hv_el2_add(u64 *field, u64 delta)
{
    __atomic_store_n(field, *field + delta, __ATOMIC_RELAXED);
}

static inline bool hv_el2_acct_active(void)
{
    return chip_id == T8142 || chip_id == T8152;
}

void hv_el2_enter(u64 cause)
{
    if (!hv_el2_acct_active())
        return;
    struct hv_el2_acct *a = &hv_el2_acct[smp_id()];

    a->entered = hv_host_counter();
    a->lock_wait = 0;
    a->cause = cause;
}

void hv_el2_exit(void)
{
    if (!hv_el2_acct_active())
        return;
    struct hv_el2_acct *a = &hv_el2_acct[smp_id()];
    u64 stay = hv_host_counter() - a->entered;
    u32 cause = a->cause < HV_EL2_LOCK ? a->cause : HV_EL2_SYNC;

    if ((s64)stay < 0)
        stay = 0;
    u64 wait = a->lock_wait < stay ? a->lock_wait : stay;

    hv_el2_add(&a->ticks[HV_EL2_LOCK], wait);
    hv_el2_add(&a->ticks[cause], stay - wait);
    hv_el2_add(&a->count[cause], 1);
    if (stay > __atomic_load_n(&a->longest, __ATOMIC_RELAXED))
        __atomic_store_n(&a->longest, stay, __ATOMIC_RELAXED);
}

void hv_el2_cause(u32 cause)
{
    if (cause < HV_EL2_LOCK)
        hv_el2_acct[smp_id()].cause = cause;
}

/*
 * An emulated system-register instruction is interrupt reflection when it is
 * part of the GICv3 CPU interface the guest drives its interrupts through:
 * op0=3, op1=0, CRn=12 with CRm 8/9/11/12 (IAR, EOIR, HPPIR, BPR, AP*R, DIR,
 * RPR, SGI*R, CTLR, SRE, IGRPEN), or ICC_PMR_EL1 (S3_0_C4_C6_0).  Anything else
 * is absent-register emulation.
 */
void hv_el2_site_cause(u32 insn)
{
    u32 key = (insn >> 5) & 0x7fff; /* o0:op1:CRn:CRm:op2 */
    u32 crm = (key >> 3) & 0xf;
    bool icc = (key & 0x7f80) == 0x4600 && (crm == 8 || crm == 9 || crm == 11 || crm == 12);

    hv_el2_cause(icc || key == 0x4230 ? HV_EL2_IRQ : HV_EL2_ABS);
}

static void hv_el2_lock_acquired(u64 started)
{
    struct hv_el2_acct *a = &hv_el2_acct[smp_id()];
    u64 now = hv_host_counter();

    a->lock_wait += now - started;
    a->lock_taken = now;
    hv_el2_add(&a->count[HV_EL2_LOCK], 1);
}

static void hv_el2_lock_released(void)
{
    struct hv_el2_acct *a = &hv_el2_acct[smp_id()];

    hv_el2_add(&a->held, hv_host_counter() - a->lock_taken);
}

void hv_bhl_release_for_slow_op(void)
{
    hv_el2_lock_released();
    spin_unlock(&bhl);
}

void hv_bhl_reacquire_for_slow_op(void)
{
    u64 lock_started = hv_host_counter();
    hv_windows_trial_lock_wait();
    spin_lock(&bhl);
    hv_el2_lock_acquired(lock_started);
}

static u64 hv_el2_us(u64 ticks, u64 freq)
{
    return (ticks / freq) * 1000000 + ((ticks % freq) * 1000000) / freq;
}

/*
 * One line per live CPU, boot CPU included, from the 1 Hz T8142 housekeeping
 * tick.  The first call only takes the baseline.  A stay still in progress
 * (an idle CPU in WFI) is reported in the window in which it ends.
 */
void hv_report_t8142_el2_acct(void)
{
    static u64 last_ticks[MAX_CPUS][HV_EL2_CAUSES];
    static u64 last_count[MAX_CPUS][HV_EL2_CAUSES];
    static u64 last_held[MAX_CPUS];
    static u64 last_report;
    static bool have_baseline;

    u64 freq = mrs(CNTFRQ_EL0);
    u64 now = hv_host_counter();

    if ((chip_id != T8142 && chip_id != T8152) || !freq)
        return;
    /* Housekeeping is 1 Hz on T8142 (5 kHz on T8152); never let a faster caller flood the console. */
    bool baseline = !have_baseline;
    if (!baseline && now - last_report < freq / 2)
        return;
    if (!baseline && chip_id == T8152 && now - last_report < freq)
        return;
    u64 window = now - last_report;
    last_report = now;
    have_baseline = true;

    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu != boot_cpu_idx && !smp_is_alive(cpu))
            continue;

        struct hv_el2_acct *a = &hv_el2_acct[cpu];
        u64 us[HV_EL2_CAUSES], n[HV_EL2_CAUSES], total = 0;

        for (int c = 0; c < HV_EL2_CAUSES; c++) {
            u64 ticks = __atomic_load_n(&a->ticks[c], __ATOMIC_RELAXED);
            u64 count = __atomic_load_n(&a->count[c], __ATOMIC_RELAXED);

            total += ticks - last_ticks[cpu][c];
            us[c] = hv_el2_us(ticks - last_ticks[cpu][c], freq);
            n[c] = count - last_count[cpu][c];
            last_ticks[cpu][c] = ticks;
            last_count[cpu][c] = count;
        }
        u64 held = __atomic_load_n(&a->held, __ATOMIC_RELAXED);
        u64 held_us = hv_el2_us(held - last_held[cpu], freq);
        u64 longest = __atomic_exchange_n(&a->longest, 0, __ATOMIC_RELAXED);
        last_held[cpu] = held;

        if (baseline)
            continue;
        printf("HV: el2 cpu%d win=%lu el2=%lu max=%lu tick=%lu:%lu irq=%lu:%lu abs=%lu:%lu "
               "vec=%lu:%lu sync=%lu:%lu wfi=%lu:%lu lock=%lu:%lu hold=%lu\n",
               cpu, hv_el2_us(window, freq), hv_el2_us(total, freq), hv_el2_us(longest, freq),
               n[HV_EL2_TICK], us[HV_EL2_TICK], n[HV_EL2_IRQ], us[HV_EL2_IRQ], n[HV_EL2_ABS],
               us[HV_EL2_ABS], n[HV_EL2_VEC], us[HV_EL2_VEC], n[HV_EL2_SYNC], us[HV_EL2_SYNC],
               n[HV_EL2_WFI], us[HV_EL2_WFI], n[HV_EL2_LOCK], us[HV_EL2_LOCK], held_us);
    }
}

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
/*
 * A native level IRQ can reach EL2 during the short interval in which a
 * synthetic timer/IPI wake has HCR.IMO asserted.  Keep this outside
 * hv_pcpu_data: that structure's exact 0x800-byte layout is a debugger ABI.
 * While set, doorbell synchronization must not restore IMO until EL1 reads
 * AIC EVENT and thereby auto-masks the real source. If the physical IRQ input
 * remains asserted for a bounded interval, EL2 reads EVENT exactly once,
 * retains the raw token, and replays it before any newer physical or synthetic
 * token. m1n1's private tick stays armed so an idle AP reaches that fallback.
 */
#define HV_NATIVE_AIC_ISR_IRQ_PENDING       BIT(7)
#define HV_NATIVE_AIC_REARM_CAPTURE_DIVISOR 4

static bool native_irq_rearm_deferred[MAX_CPUS];
static u32 native_irq_bounce_count[MAX_CPUS];
static u32 native_irq_entry_epoch[MAX_CPUS];
static u32 native_irq_rearm_entry_epoch[MAX_CPUS];
static u32 native_irq_rearm_start_time[MAX_CPUS];
static u32 native_irq_rearm_still_asserted_count[MAX_CPUS];
static u32 native_irq_rearm_release_count[MAX_CPUS];
/*
 * AIC3 announces local-unit readiness before InitializeIoUnit. Keep the last
 * progress marker per CPU so the otherwise-identical CONTROLLER_READY SMCs can
 * be separated without changing the already-deployed v5 HAL extension:
 *
 *   step 35 + CONTROLLER_READY  -> keep the startup carrier
 *   step 23 + CONTROLLER_READY  -> InitializeIoUnit is live; retire carrier
 *
 * These stay outside hv_pcpu_data, whose 0x800-byte layout is a debugger ABI.
 */
u32 native_aic_last_progress[MAX_CPUS];
bool native_aic_local_unit_ready[MAX_CPUS];

static bool hv_native_aic_carrier_local_ready(void)
{
    u32 cpu = smp_id();

    return cpu < MAX_CPUS && native_aic_local_unit_ready[cpu] && hv_native_aic_windows_active() &&
           !hv_native_aic_windows_ready();
}
static u32 native_irq_rearm_capture_count[MAX_CPUS];
static u32 native_irq_rearm_empty_capture_count[MAX_CPUS];
static u32 native_irq_rearm_replay_count[MAX_CPUS];
static volatile u32 native_irq_rearm_last_captured_event[MAX_CPUS];
static bool native_irq_rearm_replay_valid[MAX_CPUS];
static u32 native_irq_rearm_replay_event[MAX_CPUS];

/*
 * Timer reflection latency evidence lives outside hv_pcpu_data so the stable
 * debugger ABI remains exactly 0x800 bytes.  Every field has one CPU-local
 * writer.  The host reads this structure only after stopping the guest.
 *
 * Source 0 is CNTP and source 1 is CNTV.  Host-counter deltas measure time
 * spent in the reflector independent of CNTVOFF_EL2.  The deadline fields use
 * the same architectural counter domain as the corresponding guest compare
 * register, so a late physical FIQ is distinguishable from a delayed EVENT or
 * a Windows handler that accepted EVENT but did not reprogram its timer.
 */
struct hv_native_aic_timer_diag {
    u64 last_programmed_cval[2];
    u64 last_fiq_counter[2];
    u64 last_fiq_guest_counter[2];
    u64 last_event_counter[2];
    u64 last_rearm_counter[2];
    u64 max_deadline_lateness[2];
    u64 max_fiq_to_event[2];
    u64 max_event_to_rearm[2];
    u64 event_count[2];
    u64 ipi_bypass_count[2];
    u64 max_ipi_bypass_age[2];
    u64 repost_count[2];
    u64 repost_already_unread_count[2];
    u64 repost_stale_count[2];
};


static struct hv_native_aic_timer_diag native_aic_timer_diag[MAX_CPUS];

static unsigned int hv_timer_diag_source(bool physical)
{
    return physical ? 0 : 1;
}

u64 hv_timer_skew;

/* What the CVAL of this core's EL02 timer compares with. */
static u64 hv_guest_timer_counter(bool physical)
{
    if (physical)
        return hv_host_counter() - hv_timer_skew;
    /* CNTVOFF and stolen_time use architectural ticks. Avoid the frozen
     * T8142 CNTVCT view while retaining the guest's virtual timer epoch. */
    if (chip_id == T8142)
        return hv_host_counter() - hv_timer_skew - mrs(CNTVOFF_EL2);
    return mrs(CNTVCT_EL0);
}

static void hv_timer_diag_note_fiq(bool physical)
{
    unsigned int source = hv_timer_diag_source(physical);
    struct hv_native_aic_timer_diag *diag = &native_aic_timer_diag[smp_id()];
    u64 guest_counter = hv_guest_timer_counter(physical);
    u64 cval = physical ? mrs(CNTP_CVAL_EL02) : mrs(CNTV_CVAL_EL02);
    u64 lateness = (s64)(guest_counter - cval) > 0 ? guest_counter - cval : 0;

    diag->last_fiq_counter[source] = hv_host_counter();
    diag->last_fiq_guest_counter[source] = guest_counter;
    diag->last_programmed_cval[source] = cval;
    if (lateness > diag->max_deadline_lateness[source])
        diag->max_deadline_lateness[source] = lateness;
}

static void hv_timer_diag_note_event(bool physical)
{
    unsigned int source = hv_timer_diag_source(physical);
    struct hv_native_aic_timer_diag *diag = &native_aic_timer_diag[smp_id()];
    u64 now = hv_host_counter();
    u64 latency = now - diag->last_fiq_counter[source];

    diag->last_event_counter[source] = now;
    diag->event_count[source]++;
    if (latency > diag->max_fiq_to_event[source])
        diag->max_fiq_to_event[source] = latency;
}

static void hv_timer_diag_note_rearm(bool physical)
{
    unsigned int source = hv_timer_diag_source(physical);
    struct hv_native_aic_timer_diag *diag = &native_aic_timer_diag[smp_id()];
    u64 now = hv_host_counter();

    if (diag->last_event_counter[source] != 0 &&
        diag->last_rearm_counter[source] < diag->last_event_counter[source]) {
        u64 latency = now - diag->last_event_counter[source];

        if (latency > diag->max_event_to_rearm[source])
            diag->max_event_to_rearm[source] = latency;
    }
    diag->last_rearm_counter[source] = now;
    diag->last_programmed_cval[source] = physical ? mrs(CNTP_CVAL_EL02) : mrs(CNTV_CVAL_EL02);
}

static void hv_timer_diag_note_ipi_bypass(void)
{
    struct hv_native_aic_timer_diag *diag = &native_aic_timer_diag[smp_id()];
    u64 now = hv_host_counter();

    for (unsigned int source = 0; source < 2; source++) {
        bool unread = source == 0 ? PERCPU(timer_p_event_unread) : PERCPU(timer_v_event_unread);

        if (!unread)
            continue;
        u64 age = now - diag->last_fiq_counter[source];
        diag->ipi_bypass_count[source]++;
        if (age > diag->max_ipi_bypass_age[source])
            diag->max_ipi_bypass_age[source] = age;
    }
}

static bool hv_carrier_irq_pending(void);

static void hv_native_aic_exception_entry(void)
{
    native_irq_entry_epoch[smp_id()]++;
}
#endif

void hv_exit_guest(void) __attribute__((noreturn));

static u64 stolen_time = 0;
static u64 exc_entry_time;

void hv_reset_stolen_time(void)
{
    stolen_time = 0;
    exc_entry_time = hv_host_counter();
    msr(CNTVOFF_EL2, 0);
}
extern u64 hv_cpus_in_guest;
extern u64 hv_cpus_idle_el2;
extern u64 hv_rendezvous_pending;
extern int hv_pinned_cpu;
extern int hv_want_cpu;

static bool time_stealing = true;

void init_vgic_irq_queues(void)
{
#ifdef ENABLE_VGIC_MODULE
    for (int i = 0; i < MAX_CPUS; i++) {
        virq_queue_init(&PERCPU_N(i, irq_queue));
        virq_queue_init(&PERCPU_N(i, sgi_queue));
        virq_queue_init(&PERCPU_N(i, timer_queue));
        __atomic_store_n(&PERCPU_N(i, sgi_queued_mask), 0, __ATOMIC_RELAXED);
        __atomic_store_n(&PERCPU_N(i, sgi_coalesced), 0, __ATOMIC_RELAXED);
        PERCPU_N(i, guest_pmuserenr) = 0;
    }
#endif
}

#ifdef ENABLE_VGIC_MODULE
/*
 * A GIC SGI is a pending state, not an edge counter.  Windows can write the
 * same ICC_SGI1R target repeatedly while that SGI is already queued.  Keeping
 * every write in a FIFO replays stale IPIs after EOI and can corrupt scheduler
 * state during processor startup.  Keep at most one queued instance per
 * target/INTID; once the target removes it from the queue, a new write can
 * become the active+pending state in hv_vgic3_inject_irq().
 */
bool hv_sgi_queue_push(int cpu, const virq_t *pending)
{
    if (cpu < 0 || cpu >= MAX_CPUS || pending->vintid >= 16)
        return false;

    u32 bit = (u32)BIT(pending->vintid);
    if (__atomic_fetch_or(&PERCPU_N(cpu, sgi_queued_mask), bit, __ATOMIC_ACQ_REL) & bit) {
        __atomic_fetch_add(&PERCPU_N(cpu, sgi_coalesced), 1, __ATOMIC_RELAXED);
        return false;
    }

    if (virq_queue_push(&PERCPU_N(cpu, sgi_queue), pending))
        return true;

    __atomic_fetch_and(&PERCPU_N(cpu, sgi_queued_mask), ~bit, __ATOMIC_RELEASE);
    return false;
}

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
/*
 * Windows starts issuing Apple Fast-IPIs while some processors are still in
 * the short GIC startup-carrier phase.  Do not consume those sends into the
 * native EVENT transaction before the first Windows AIC2 CONFIG enable: the
 * readiness bit is global, HCR.VI is CPU-local, and an AP can otherwise take
 * the transport FIQ just before readiness changes, return with no doorbell,
 * mask FIQs in KiInitializeKernel, and never enter EL2 again to arm it.
 *
 * Keep the request as carrier SGI 0 during that window.  If CONFIG becomes
 * ready before the target handles it, hv_carrier_migrate_sgis_to_native()
 * converts the queued SGI into the native transactional EVENT.  If not, the
 * existing carrier path delivers it directly.  Either ordering therefore
 * leaves a CPU-local HCR.VI armed before the target returns to EL1.
 */
bool hv_guest_ipi_queue_pre_config_carrier(int cpu)
{
    if (!hv_native_aic_windows_active() || hv_native_aic_windows_ready())
        return false;

    virq_t pending = {
        .vintid = 0,
        .priority = hv_vgic3_get_priority_cpu(cpu, 0),
        .active = false,
        .pending = true,
        .hw_status = false,
        .hw_irq = 0,
    };

    if (hv_sgi_queue_push(cpu, &pending))
        hv_kick_cpu(cpu);
    return true;
}
#endif

static bool hv_sgi_queue_pop(virq_t *pending)
{
    if (!virq_queue_pop(&PERCPU(sgi_queue), pending))
        return false;

    if (pending->vintid < 16) {
        u32 bit = (u32)BIT(pending->vintid);
        __atomic_fetch_and(&PERCPU(sgi_queued_mask), ~bit, __ATOMIC_RELEASE);
    }
    return true;
}

static bool hv_sgi_queue_pop_best(u32 max_prio_exclusive, virq_t *pending)
{
    if (!virq_queue_pop_best(&PERCPU(sgi_queue), max_prio_exclusive, pending))
        return false;

    if (pending->vintid < 16) {
        u32 bit = (u32)BIT(pending->vintid);
        __atomic_fetch_and(&PERCPU(sgi_queued_mask), ~bit, __ATOMIC_RELEASE);
    }
    return true;
}

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
#define HV_CARRIER_MAX_ACTIVE 16

struct hv_carrier_active_stack {
    u32 depth;
    u32 intids[HV_CARRIER_MAX_ACTIVE];
    u8 prios[HV_CARRIER_MAX_ACTIVE];
};

static struct hv_carrier_active_stack carrier_active[MAX_CPUS];

static u8 hv_carrier_running_priority(void)
{
    struct hv_carrier_active_stack *st = &carrier_active[smp_id()];
    u8 running = 0xff;
    for (u32 i = 0; i < st->depth; i++) {
        if (st->prios[i] < running)
            running = st->prios[i];
    }
    return running;
}

static bool hv_carrier_intid_active(u32 intid)
{
    struct hv_carrier_active_stack *st = &carrier_active[smp_id()];
    for (u32 i = 0; i < st->depth; i++) {
        if (st->intids[i] == intid)
            return true;
    }
    return false;
}

static void hv_carrier_sync_active_summary(int cpu)
{
    struct hv_carrier_active_stack *st = &carrier_active[cpu];
    if (st->depth > 0) {
        __atomic_store_n(&pcpu[cpu].carrier_active_intid, st->intids[st->depth - 1],
                         __ATOMIC_RELEASE);
        __atomic_store_n(&pcpu[cpu].carrier_irq_active, true, __ATOMIC_RELEASE);
    } else {
        __atomic_store_n(&pcpu[cpu].carrier_active_intid, 0x3ff, __ATOMIC_RELEASE);
        __atomic_store_n(&pcpu[cpu].carrier_irq_active, false, __ATOMIC_RELEASE);
    }
}
#endif
#endif

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
/*
 * The reserved block has HV_TIMER_REFLECT_SLOTS lines per bank, fewer than
 * MAX_CPUS: a CPU index past the block owns no line (none exists on a SoC this
 * carrier runs a guest on), and must not reach into the other bank or past the
 * top of the AIC.
 */
extern unsigned int psci_num_cores;

static bool hv_timer_swirq_is_reserved(u32 flat_irq)
{
    if (flat_irq < HV_TIMER_SWIRQ_BASE ||
        flat_irq >= HV_TIMER_SWIRQ_BASE + HV_TIMER_SWIRQ_COUNT)
        return false;
    u32 slot = (flat_irq - HV_TIMER_SWIRQ_BASE) % HV_TIMER_REFLECT_SLOTS;
    u32 cpus = psci_num_cores ? (u32)psci_num_cores : 1;
    return slot < cpus;
}

static void hv_timer_swirq_set(bool physical, int cpu, bool on)
{
    if (cpu < 0 || cpu >= HV_TIMER_REFLECT_SLOTS)
        return;
    aic_set_sw(physical ? HV_TIMER_P_SWIRQ(cpu) : HV_TIMER_V_SWIRQ(cpu), on);
}

static void hv_timer_swirq_clear(int cpu)
{
    hv_timer_swirq_set(true, cpu, false);
    hv_timer_swirq_set(false, cpu, false);
}

//
// windows-native-aic: initialize per-CPU timer reflection state and clear any
// stale Mu-only AIC software events.  The reserved lines are not configured as
// Windows timer affinity targets here: J414s AIC2 target/SW_SET probing did not
// establish a valid per-CPU encoding, and the Windows-ready path does not use
// these lines.  Must run after aic_init() so the implementation-private range
// derived from aic->nr_irq is valid.
//
void hv_timer_reflect_init(void)
{
    memset(native_aic_timer_diag, 0, sizeof(native_aic_timer_diag));
    memset(native_aic_last_progress, 0, sizeof(native_aic_last_progress));
    memset(native_aic_local_unit_ready, 0, sizeof(native_aic_local_unit_ready));
#ifdef ENABLE_VGIC_MODULE
    memset(carrier_active, 0, sizeof(carrier_active));
#endif
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        PERCPU_N(cpu, ipi_queued) = 0;
        PERCPU_N(cpu, ipi_pending) = 0;
        PERCPU_N(cpu, timer_p_reflection_pending) = false;
        PERCPU_N(cpu, timer_v_reflection_pending) = false;
        PERCPU_N(cpu, timer_p_event_unread) = false;
        PERCPU_N(cpu, timer_v_event_unread) = false;
        PERCPU_N(cpu, native_doorbell_posted) = false;
        PERCPU_N(cpu, carrier_timer_ready) = false;
        PERCPU_N(cpu, carrier_stack_defer_logged) = false;
        PERCPU_N(cpu, carrier_stack_ready) = false;
        PERCPU_N(cpu, carrier_vi_logged) = false;
        PERCPU_N(cpu, carrier_irq_active) = false;
        PERCPU_N(cpu, carrier_delivery_proven) = false;
        PERCPU_N(cpu, carrier_active_intid) = 0x3ff;
        PERCPU_N(cpu, carrier_iar_count) = 0;
        PERCPU_N(cpu, carrier_eoi_count) = 0;
        PERCPU_N(cpu, guest_ipi_send_count) = 0;
        PERCPU_N(cpu, guest_ipi_tag_take_count) = 0;
        PERCPU_N(cpu, guest_ipi_event_emit_count) = 0;
        PERCPU_N(cpu, guest_ipi_commit_count) = 0;
        native_irq_rearm_deferred[cpu] = false;
        native_irq_bounce_count[cpu] = 0;
        native_irq_entry_epoch[cpu] = 0;
        native_irq_rearm_entry_epoch[cpu] = 0;
        native_irq_rearm_start_time[cpu] = 0;
        native_irq_rearm_still_asserted_count[cpu] = 0;
        native_irq_rearm_release_count[cpu] = 0;
        native_irq_rearm_capture_count[cpu] = 0;
        native_irq_rearm_empty_capture_count[cpu] = 0;
        native_irq_rearm_replay_count[cpu] = 0;
        native_irq_rearm_last_captured_event[cpu] = 0;
        native_irq_rearm_replay_valid[cpu] = false;
        native_irq_rearm_replay_event[cpu] = 0;
        hv_timer_swirq_clear(cpu);
    }
    vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P | VM_TMR_FIQ_ENA_ENA_V);
    printf("HV: windows-native-aic: holding timer FIQ until Mu AIC is ready\n");
    printf("HV: windows-native-aic: timer SW IRQs CNTP [%u, %u) CNTV [%u, %u), %u per bank "
           "(Mu AIC_TIMER_REFLECT_CPU_SLOTS)\n",
           HV_TIMER_SWIRQ_BASE, HV_TIMER_SWIRQ_BASE + HV_TIMER_REFLECT_SLOTS,
           HV_TIMER_SWIRQ_BASE + HV_TIMER_REFLECT_SLOTS, HV_TIMER_SWIRQ_BASE + HV_TIMER_SWIRQ_COUNT,
           HV_TIMER_REFLECT_SLOTS);
}

void hv_timer_native_enable(void)
{
    PERCPU(timer_p_reflection_pending) = false;
    PERCPU(timer_v_reflection_pending) = false;
    PERCPU(timer_p_event_unread) = false;
    PERCPU(timer_v_event_unread) = false;
    PERCPU(native_doorbell_posted) = false;
    vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P | VM_TMR_FIQ_ENA_ENA_V);
}

void hv_timer_reflect_enable(void)
{
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        hv_timer_swirq_clear(cpu);
        PERCPU_N(cpu, carrier_timer_ready) = false;
        PERCPU_N(cpu, carrier_stack_ready) = false;
        PERCPU_N(cpu, carrier_delivery_proven) = false;
        PERCPU_N(cpu, carrier_vi_logged) = false;
        PERCPU_N(cpu, native_doorbell_posted) = false;
    }
    PERCPU(timer_p_reflection_pending) = false;
    PERCPU(timer_v_reflection_pending) = false;
    PERCPU(timer_p_event_unread) = false;
    PERCPU(timer_v_event_unread) = false;
    PERCPU(native_doorbell_posted) = false;
    vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P | VM_TMR_FIQ_ENA_ENA_V);
    printf("HV: windows-native-aic: enabled FIQ-to-AIC-EVENT timer bridge\n");
}

void hv_timer_reflect_hold(void)
{
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        hv_timer_swirq_clear(cpu);
        PERCPU_N(cpu, timer_p_reflection_pending) = false;
        PERCPU_N(cpu, timer_v_reflection_pending) = false;
        PERCPU_N(cpu, timer_p_event_unread) = false;
        PERCPU_N(cpu, timer_v_event_unread) = false;
        PERCPU_N(cpu, native_doorbell_posted) = false;
        PERCPU_N(cpu, carrier_timer_ready) = false;
    }
    hv_native_aic_apply_hcr_route(HV_NATIVE_AIC_HCR_CLEAR_VI);
    vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P | VM_TMR_FIQ_ENA_ENA_V);
    printf("HV: windows-native-aic: holding timer bridge until Windows enables AIC2\n");
}

void hv_carrier_retire_active_sgis(void)
{
#if defined(ENABLE_VGIC_MODULE) && defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        u32 intid = __atomic_load_n(&pcpu[cpu].carrier_active_intid, __ATOMIC_ACQUIRE);

        /*
         * CONFIG changes the interrupt-controller callbacks globally.  An AP
         * can already have accepted a startup-carrier SGI when the BSP makes
         * that change; its ISR then completes through the native AIC callback
         * and no GIC EOIR is issued.  Leaving the software carrier active in
         * that case suppresses HCR.VI forever on the AP.  The SGI has already
         * reached Windows, so retire only accepted SGIs here.  Other carrier
         * interrupt classes remain fail-closed for diagnosis.
         */
        if (__atomic_load_n(&pcpu[cpu].carrier_irq_active, __ATOMIC_ACQUIRE) && intid < 16) {
            struct hv_carrier_active_stack *st = &carrier_active[cpu];
            if (st->depth > 0 && st->intids[st->depth - 1] == intid)
                st->depth--;
            hv_carrier_sync_active_summary(cpu);
            hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_RETIRE, cpu, intid);
        }
    }
#endif
}

static bool hv_guest_ipi_doorbell_pending(void)
{
    u32 state = PERCPU(ipi_pending);

    return ((state & HV_GUEST_IPI_DELIVERABLE) && !(state & HV_GUEST_IPI_INFLIGHT)) ||
           (state & HV_GUEST_IPI_RETRY_ARMED);
}

static u32 hv_guest_ipi_clock_now(void)
{
    return (u32)(hv_host_counter() >> HV_GUEST_IPI_CLOCK_SHIFT) & HV_GUEST_IPI_CLOCK_MASK;
}

static u32 hv_guest_ipi_stamp(u32 state)
{
    state &= ~HV_GUEST_IPI_START_TIME;
    state |= FIELD_PREP(HV_GUEST_IPI_START_TIME, hv_guest_ipi_clock_now());
    return state;
}

static bool hv_guest_ipi_begin_delivery(u32 *event_token)
{
    u32 state = PERCPU(ipi_pending);
    u32 next_generation;
    bool carrier;

    if (event_token == NULL)
        return false;

    if ((state & HV_GUEST_IPI_INFLIGHT) && (state & HV_GUEST_IPI_RETRY_ARMED)) {
        /* Re-emit the same uncommitted generation. */
        state &= ~HV_GUEST_IPI_RETRY_ARMED;
    } else if ((state & HV_GUEST_IPI_DELIVERABLE) && !(state & HV_GUEST_IPI_INFLIGHT)) {
        /*
         * Begin a new transaction. Bits 30:24 of the synthetic EVENT carry a
         * seven-bit generation, while bit 31 records that this wake came from
         * a GIC-carrier SGI migrated across CONFIG. The origin bit lets the
         * HAL distinguish real class-0 carrier work from an ordinary
         * redundant Fast-IPI edge whose class bitmap is already empty.
         */
        carrier = (state & HV_GUEST_IPI_QUEUED_CARRIER) != 0;
        next_generation = (FIELD_GET(HV_GUEST_IPI_GENERATION, state) + 1) & MASK(7);
        state &=
            ~(HV_GUEST_IPI_DELIVERABLE | HV_GUEST_IPI_QUEUED_CARRIER | HV_GUEST_IPI_RETRY_ARMED |
              HV_GUEST_IPI_RETRY_COUNT | HV_GUEST_IPI_START_TIME | HV_GUEST_IPI_EVENT_TOKEN);
        state |= HV_GUEST_IPI_INFLIGHT | FIELD_PREP(HV_GUEST_IPI_GENERATION, next_generation);
        if (carrier)
            state |= HV_GUEST_IPI_INFLIGHT_CARRIER;
    } else {
        return false;
    }

    PERCPU(ipi_pending) = hv_guest_ipi_stamp(state);
    PERCPU(guest_ipi_event_emit_count)++;
    *event_token = FIELD_GET(HV_GUEST_IPI_EVENT_TOKEN, state);
    HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_IPI_BEGIN, state, *event_token);
    return true;
}

bool hv_guest_ipi_commit_delivery(void)
{
    u32 state = PERCPU(ipi_pending);

    if (!(state & HV_GUEST_IPI_INFLIGHT))
        return false;

    /* Preserve a newer DELIVERABLE generation across this EOI commit. */
    state &= ~(HV_GUEST_IPI_INFLIGHT | HV_GUEST_IPI_INFLIGHT_CARRIER | HV_GUEST_IPI_RETRY_ARMED |
               HV_GUEST_IPI_RETRY_COUNT | HV_GUEST_IPI_START_TIME);
    PERCPU(ipi_pending) = state;
    PERCPU(guest_ipi_commit_count)++;
    HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_IPI_COMMIT, state, 0);
    return true;
}

static void hv_guest_ipi_retry_tick(void)
{
    u32 state;
    u32 retries;
    u32 now;
    u32 started;
    u32 elapsed;
    u32 delay;

    if (!hv_native_aic_windows_ready())
        return;

    state = PERCPU(ipi_pending);
    if (!(state & HV_GUEST_IPI_INFLIGHT) || (state & HV_GUEST_IPI_RETRY_ARMED))
        return;

    now = hv_guest_ipi_clock_now();
    started = FIELD_GET(HV_GUEST_IPI_START_TIME, state);
    elapsed = (now - started) & HV_GUEST_IPI_CLOCK_MASK;
    delay = (u32)((mrs(CNTFRQ_EL0) / 4) >> HV_GUEST_IPI_CLOCK_SHIFT);
    if (delay == 0)
        delay = 1;
    if (elapsed < delay)
        return;

    /*
     * A non-interruptible AP receives m1n1's one-Hz slow tick even while EL1
     * is parked in WFI.  The boot CPU ticks at 5 kHz, so use the architectural
     * counter rather than tick count and wait at least 250 ms between attempts.
     * The stored 17-bit coarse timestamp wraps after tens of minutes on J414s;
     * unsigned modular subtraction is unambiguous for this sub-second delay.
     * Retry frequency is bounded, but the transport is never abandoned while
     * NT still owes an EOI. Saturate the diagnostic count rather than recreating
     * the original permanent INFLIGHT-with-no-doorbell hang after a fixed cap.
     */
    retries = FIELD_GET(HV_GUEST_IPI_RETRY_COUNT, state);
    if (retries < HV_GUEST_IPI_RETRY_COUNT_MAX)
        retries++;
    state &= ~HV_GUEST_IPI_RETRY_COUNT;
    state |= FIELD_PREP(HV_GUEST_IPI_RETRY_COUNT, retries) | HV_GUEST_IPI_RETRY_ARMED;
    PERCPU(ipi_pending) = hv_guest_ipi_stamp(state);
}

/*
 * A real AIC IRQ can enter EL2 during the short HCR.IMO window used for a
 * synthetic timer/IPI doorbell.  The direct handoff clears IMO and leaves the
 * destructive EVENT read to Windows.  Usually that read clears the deferred
 * guard immediately, but another CPU can mask or the device can deassert the
 * source before this CPU reaches EVENT.  Waiting only for that read then
 * suppresses every later Fast-IPI forever.
 *
 * Release only from a later top-level EL2 entry and only after ISR_EL1.I says
 * the physical IRQ input is quiescent.  If a new source races the check, the
 * restored IMO route takes it back through the same bounded handoff.  This is
 * the UNREAD_REAL quiescence rule from the reviewed capture/replay model,
 * without putting physical EVENT reads or a replay FIFO in the direct path.
 */
static void hv_native_aic_progress_deferred_irq(void)
{
    u32 cpu = smp_id();
    u32 now;
    u32 elapsed;
    u32 delay;
    u32 raw_event;
    u32 type;
    u32 die;
    u32 irq;
    u32 flat_irq;

    if (!native_irq_rearm_deferred[cpu] ||
        native_irq_rearm_entry_epoch[cpu] == native_irq_entry_epoch[cpu])
        return;

    sysop("isb");
    if (mrs(ISR_EL1) & HV_NATIVE_AIC_ISR_IRQ_PENDING) {
        native_irq_rearm_still_asserted_count[cpu]++;
        /*
         * The direct path gets a full quarter second to reach Windows EVENT.
         * If IRQ remains asserted after that, retaining UNREAD_REAL forever
         * suppresses every later timer and Fast-IPI doorbell. Capture only in
         * this cold fallback, and only when the one-token replay slot is free.
         *
         * The coarse counter is the same wrap-safe clock used by the IPI retry
         * transaction. An idle AP enters EL2 at least once per second, so this
         * remains bounded even when Windows parks the target in WFI.
         */
        now = hv_guest_ipi_clock_now();
        elapsed = (now - native_irq_rearm_start_time[cpu]) & HV_GUEST_IPI_CLOCK_MASK;
        delay = (u32)((mrs(CNTFRQ_EL0) / HV_NATIVE_AIC_REARM_CAPTURE_DIVISOR) >>
                      HV_GUEST_IPI_CLOCK_SHIFT);
        if (delay == 0)
            delay = 1;
        if (elapsed < delay || native_irq_rearm_replay_valid[cpu])
            return;

        /*
         * EVENT is destructive and auto-masks a hardware source. Retain every
         * nonzero raw token before allowing the synthetic doorbell to overtake
         * it. A zero read proves no token was consumed; releasing the stale
         * guard is then safe. If a physical source races the route change it
         * simply re-enters this IRQ path and acquires a fresh guard.
         */
        raw_event = aic_ack();
        sysop("dsb sy");
        sysop("isb");
        native_irq_rearm_capture_count[cpu]++;
        native_irq_rearm_last_captured_event[cpu] = raw_event;
        native_irq_rearm_deferred[cpu] = false;
        native_irq_rearm_start_time[cpu] = 0;
        native_irq_rearm_release_count[cpu]++;

        if (raw_event == 0) {
            native_irq_rearm_empty_capture_count[cpu]++;
            HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_IRQ_REARM, elapsed, 0);
            return;
        }

        type = FIELD_GET(AIC_EVENT_TYPE, raw_event);
        die = FIELD_GET(AIC_EVENT_DIE, raw_event);
        irq = FIELD_GET(AIC_EVENT_NUM, raw_event);
        flat_irq = die * aic->max_irq + irq;
        if (type == AIC_EVENT_TYPE_HW && hv_timer_swirq_is_reserved(flat_irq)) {
            aic_set_sw(flat_irq, false);
            aic_set_mask(flat_irq, true);
            HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_EVENT_RESERVED, flat_irq, raw_event);
            return;
        }

        native_irq_rearm_replay_event[cpu] = raw_event;
        native_irq_rearm_replay_valid[cpu] = true;
        HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_IRQ_REARM, elapsed, raw_event);
        return;
    }

    native_irq_rearm_deferred[cpu] = false;
    native_irq_rearm_start_time[cpu] = 0;
    native_irq_rearm_release_count[cpu]++;
    HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_IRQ_REARM, native_irq_rearm_entry_epoch[cpu],
                            native_irq_entry_epoch[cpu]);
}

/*
 * Guest EVENT reads, i.e. "Windows' interrupt handler actually ran".  The one
 * number that separates "the timer bridge is delivering" from "EL2 is posting
 * doorbells nobody collects"; see hv_native_aic_delivery_report().
 */
static u32 native_event_read_count[MAX_CPUS];

/*
 * One line per second once Windows owns the AIC, answering the only question
 * that matters after the handover: does an interrupt actually reach the guest?
 *
 * fiq   - the Apple timer FIQ arrived at EL2 and was coalesced
 * evrd  - the guest read the AIC EVENT aperture, i.e. its ISR ran
 * IMO/VI - what EL2 is asking for right now
 * gI    - guest PSTATE.I at the last trap; a guest spinning with interrupts
 *         masked cannot take VI no matter how correct the routing is, which is
 *         the difference between "not delivered" and "not delivarable".
 */
void hv_native_aic_delivery_report(void)
{
    u32 fiq = 0, evrd = 0, unread = 0;
    u64 hcr = mrs(HCR_EL2);
    u64 spsr = mrs(SPSR_EL2);

    if (!hv_native_aic_windows_ready())
        return;

    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        fiq += PERCPU_N(cpu, timer_p_fiq_count) + PERCPU_N(cpu, timer_v_fiq_count);
        evrd += native_event_read_count[cpu];
        unread += PERCPU_N(cpu, timer_p_event_unread) || PERCPU_N(cpu, timer_v_event_unread);
    }

    /*
     * Keep reporting IGRPEN1 as phase evidence, not as a controller-owner
     * verdict. J813 proved that Windows can clear it and still acknowledge the
     * transition clock through ICC_IAR1_EL1 until InitializeIoUnit installs the
     * native EVENT callback.
     */
    printf("HV: native-aic: fiq=%u evrd=%u unread=%u IMO=%d VI=%d gI=%d gEL=%d "
           "igrpen1=%d elr=0x%lx\n",
           fiq, evrd, unread, !!(hcr & HCR_IMO), !!(hcr & HCR_VI), !!(spsr & BIT(7)),
           (int)((spsr >> 2) & 3), !!hv_vgic3_get_igrpen1(), (unsigned long)mrs(ELR_EL2));
}

void hv_native_aic_doorbell_sync(void)
{
    bool pending;
    bool carrier_active = hv_native_aic_windows_ready() && PERCPU(carrier_irq_active);

    if (!hv_native_aic_windows_ready())
        return;

    hv_native_aic_progress_deferred_irq();
    pending = hv_guest_ipi_doorbell_pending() || PERCPU(timer_p_event_unread) ||
              PERCPU(timer_v_event_unread) || native_irq_rearm_replay_valid[smp_id()];
    if (native_irq_rearm_deferred[smp_id()]) {
        PERCPU(native_doorbell_posted) = false;
        hv_native_aic_apply_hcr_route(HV_NATIVE_AIC_HCR_PASSTHROUGH);
        return;
    }

    if (carrier_active) {
        PERCPU(native_doorbell_posted) = false;
        hv_native_aic_apply_hcr_route(HV_NATIVE_AIC_HCR_PASSTHROUGH);
        return;
    }

    if (pending) {
        PERCPU(native_doorbell_posted) = true;
        hv_native_aic_apply_hcr_route(HV_NATIVE_AIC_HCR_SYNTHETIC_DOORBELL);
    } else {
        PERCPU(native_doorbell_posted) = false;
        hv_native_aic_apply_hcr_route(HV_NATIVE_AIC_HCR_PASSTHROUGH);
    }
}
#endif

static void _hv_exc_proxy(struct exc_info *ctx, uartproxy_boot_reason_t reason, u32 type,
                          void *extra)
{
    int from_el = FIELD_GET(SPSR_M, ctx->spsr) >> 2;

    hv_wdt_breadcrumb('P');
    /* A standalone session ends below: note why before anything else can stall. */
    bool serror = reason == START_EXCEPTION_LOWER && type == EXC_SERROR;
    hv_windows_exit_fault(
        serror ? HV_EXIT_GUEST_SERROR : HV_EXIT_GUEST_SYNC, ctx->elr, ctx->esr,
        serror ? ctx->afsr1 : hv_exit_abort_ipa(ctx->esr, ctx->far, mrs(HPFAR_EL2)), ctx->spsr);

    /*
     * Get all the CPUs into the HV before running the proxy, to make sure they all exit to
     * the guest with a consistent time offset.
     */
    if (time_stealing)
        hv_rendezvous();

    u64 entry_time = hv_host_counter();

    /* For the fatal report on the reset path below: the translations just after this, and
     * anything uartproxy_run() translates, overwrite PAR_EL1. */
    u64 par_before = mrs(PAR_EL1);

    ctx->elr_phys = hv_translate(ctx->elr, false, false, NULL);
    ctx->far_phys = hv_translate(ctx->far, false, false, NULL);
    ctx->sp_phys = hv_translate(from_el == 0 ? ctx->sp[0] : ctx->sp[1], false, false, NULL);
    ctx->extra = extra;

    struct uartproxy_msg_start start = {
        .reason = reason,
        .code = type,
        .info = ctx,
    };

    if (hv_standalone_mu_active()) {
        hv_fb_shadow_ctl(HV_FB_SHADOW_CTL_PAUSE);
        fb_set_active(true);
        u64 hpfar = mrs(HPFAR_EL2);
        u64 ipa = (((hpfar >> 4) & GENMASK(43, 0)) << 12) | (ctx->far & 0xfff);
        u32 insn = ctx->elr_phys ? read32(ctx->elr_phys) : 0;
        printf("\nHV: PROXY TRAP reason=%u type=%u cpu=%d\n", reason, type, smp_id());
        printf("HV:   ELR=0x%lx (pa=0x%lx insn=0x%08x) ESR=0x%lx (EC=0x%lx)\n",
               ctx->elr, ctx->elr_phys, insn, ctx->esr, (ctx->esr >> 26) & 0x3f);
        printf("HV:   FAR=0x%lx (pa=0x%lx ipa=0x%lx) AFSR1=0x%lx SPSR=0x%lx\n",
               ctx->far, ctx->far_phys, ipa, ctx->afsr1, ctx->spsr);
        printf("HV:   x0=0x%lx x1=0x%lx x2=0x%lx x3=0x%lx\n",
               ctx->regs[0], ctx->regs[1], ctx->regs[2], ctx->regs[3]);
        printf("HV:   EL1 VBAR=0x%lx ESR=0x%lx ELR=0x%lx FAR=0x%lx\n",
               mrs(VBAR_EL12), mrs(ESR_EL12), mrs(ELR_EL12), mrs(FAR_EL12));
        if (cpu_features->apple_sysregs_unlocked) {
            printf("HV:   L2C_ERR_STS=0x%lx ADR=0x%lx INF=0x%lx\n",
                   mrs(SYS_IMP_APL_L2C_ERR_STS), mrs(SYS_IMP_APL_L2C_ERR_ADR),
                   mrs(SYS_IMP_APL_L2C_ERR_INF));
        }
        hv_safe_reset("unhandled trap in standalone mode");
    }

    hv_wdt_suspend();
    int ret = uartproxy_run(&start);
    hv_wdt_resume();

    switch (ret) {
        case EXC_RET_HANDLED:
            hv_wdt_breadcrumb('p');
            if (time_stealing) {
                u64 lost = hv_host_counter() - entry_time;
                stolen_time += lost;
            }
            break;
        case EXC_EXIT_GUEST:
            hv_windows_abort_guest();
            hv_rendezvous();
            spin_unlock(&bhl);
            hv_exit_guest(); // does not return
        default:
            printf("Guest exception not handled, resetting.\n");
            print_regs(ctx->regs, 0);
            /* NULL frame: these are guest registers, there is no EL2 chain to walk. */
            iodev_console_must_deliver(2000); /* G5b C-3: bounded, then the reset path */
            hv_windows_fatal_report(NULL, "unhandled guest exception", par_before,
                                    "before the proxy's translations");
            iodev_console_must_deliver(0);
            hv_safe_reset("unhandled guest exception"); // does not return
    }
}

static void hv_maybe_switch_cpu(struct exc_info *ctx, uartproxy_boot_reason_t reason, u32 type,
                                void *extra)
{
    while (hv_want_cpu != -1) {
        if (hv_want_cpu == smp_id()) {
            hv_want_cpu = -1;
            _hv_exc_proxy(ctx, reason, type, extra);
        } else {
            // Unlock the HV so the target CPU can get into the proxy
            spin_unlock(&bhl);
            while (hv_want_cpu != -1)
                sysop("dmb sy");
            spin_lock(&bhl);
        }
    }
}

void hv_exc_proxy(struct exc_info *ctx, uartproxy_boot_reason_t reason, u32 type, void *extra)
{
    /*
     * Wait while another CPU is pinned or being switched to.
     * If a CPU switch is requested, handle it before actually handling the
     * exception. We still tell the host the real reason code, though.
     */
    while ((hv_pinned_cpu != -1 && hv_pinned_cpu != smp_id()) || hv_want_cpu != -1) {
        if (hv_want_cpu == smp_id()) {
            hv_want_cpu = -1;
            _hv_exc_proxy(ctx, reason, type, extra);
        } else {
            // Unlock the HV so the target CPU can get into the proxy
            spin_unlock(&bhl);
            while ((hv_pinned_cpu != -1 && hv_pinned_cpu != smp_id()) || hv_want_cpu != -1)
                sysop("dmb sy");
            spin_lock(&bhl);
        }
    }

    /* Handle the actual exception */
    _hv_exc_proxy(ctx, reason, type, extra);

    /*
     * If as part of handling this exception we want to switch CPUs, handle it without returning
     * to the guest.
     */
    hv_maybe_switch_cpu(ctx, reason, type, extra);
}

void hv_set_time_stealing(bool enabled, bool reset)
{
    time_stealing = enabled;
    if (reset)
        stolen_time = 0;
}

void hv_add_time(s64 time)
{
    stolen_time -= (u64)time;
}

static void hv_windows_update_carrier_readiness(struct exc_info *ctx)
{
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    if (ctx == NULL || !hv_native_aic_windows_active() || hv_native_aic_windows_ready() ||
        (FIELD_GET(SPSR_M, ctx->spsr) >> 2) != 1 || ctx->regs[18] == 0 ||
        PERCPU(carrier_stack_ready))
        return;

    /*
     * This gate exists only for the pre-AIC startup carrier.  Windows owns x18
     * architecturally and may legally use it as scratch after saving it.  The
     * 26200 exception-vector hardening stubs do exactly that: they save x18,
     * count it down to zero, execute SB, and reload it.  A bare x18 == 0 is
     * therefore not evidence of register loss and must never cause EL2 to
     * rewrite guest state.
     *
     * TPIDR_EL1 may carry Windows-private low-bit tags while the established
     * KPCR alias is page aligned.  Admit startup delivery only when Windows
     * itself presents the exact tag-stripped alias in x18.  If the register is
     * absent or temporarily in use, the queued carrier remains pending.
     */
    u64 guest_pcr = mrs(TPIDR_EL1) & ~0xfffULL;
    if (guest_pcr == 0 || ctx->regs[18] != guest_pcr)
        return;

    /*
     * Do not cache this translation. Windows changes AP page tables during
     * bring-up and can tear the temporary KPCR mapping down after a startup
     * timeout. A once-valid PanicStackBase is therefore not proof that a later
     * carrier exception is safe.
     */
    u64 stack_slot =
        hv_translate(guest_pcr + HV_WINDOWS_PANIC_STACK_SLOT_OFFSET, false, false, NULL);
    u64 panic_stack = stack_slot ? read64(stack_slot) : 0;
    u64 interrupt_stack_slot =
        hv_translate(guest_pcr + HV_WINDOWS_INTERRUPT_STACK_SLOT_OFFSET, false, false, NULL);
    u64 interrupt_stack = interrupt_stack_slot ? read64(interrupt_stack_slot) : 0;
    bool panic_stack_ready =
        panic_stack >= HV_WINDOWS_PANIC_STACK_RESERVE &&
        hv_translate(panic_stack - 8, false, true, NULL) != 0 &&
        hv_translate(panic_stack - HV_WINDOWS_PANIC_STACK_RESERVE, false, true, NULL) != 0;
    bool interrupt_stack_ready =
        interrupt_stack >= HV_WINDOWS_PANIC_STACK_RESERVE &&
        hv_translate(interrupt_stack - 16, false, true, NULL) != 0 &&
        hv_translate(interrupt_stack - HV_WINDOWS_PANIC_STACK_RESERVE, false, true, NULL) != 0;
    bool stack_ready = panic_stack_ready && interrupt_stack_ready;
    if (!stack_ready) {
        /*
         * This runs from exception/interrupt paths.  Do not serialize the
         * guest behind UART while Windows is rebuilding a per-CPU mapping;
         * the old transition log could itself create an interrupt storm.
         * Record the first defer and every ready->lost edge in the bounded
         * binary trace instead.
         */
        if (PERCPU(carrier_stack_ready) || !PERCPU(carrier_stack_defer_logged)) {
            hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_STACK, panic_stack, interrupt_stack);
            PERCPU(carrier_stack_defer_logged) = true;
        }
        PERCPU(carrier_stack_ready) = false;
        return;
    }

    if (!PERCPU(carrier_stack_ready)) {
        hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_STACK, panic_stack, interrupt_stack);
        PERCPU(carrier_stack_ready) = true;
    }

#else
    (void)ctx;
#endif
}


enum hv_carrier_queue hv_carrier_select_pending(virq_t *selected)
{
#if defined(ENABLE_VGIC_MODULE) && defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
    enum hv_carrier_queue best_queue = HV_CARRIER_QUEUE_NONE;
    virq_t candidate;

#define CONSIDER_CARRIER_QUEUE(queue, which)                                                       \
    do {                                                                                           \
        if (virq_queue_peek_best((queue), &candidate) &&                                           \
            (best_queue == HV_CARRIER_QUEUE_NONE || candidate.priority < selected->priority)) {    \
            *selected = candidate;                                                                 \
            best_queue = (which);                                                                  \
        }                                                                                          \
    } while (0)

    CONSIDER_CARRIER_QUEUE(&PERCPU(sgi_queue), HV_CARRIER_QUEUE_SGI);
    CONSIDER_CARRIER_QUEUE(&PERCPU(timer_queue), HV_CARRIER_QUEUE_TIMER);
    CONSIDER_CARRIER_QUEUE(&PERCPU(irq_queue), HV_CARRIER_QUEUE_IRQ);
#undef CONSIDER_CARRIER_QUEUE
    return best_queue;
#else
    (void)selected;
    return HV_CARRIER_QUEUE_NONE;
#endif
}

u32 hv_carrier_do_iar1(void)
{
#if defined(ENABLE_VGIC_MODULE) && defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
    int cpu = smp_id();
    struct hv_carrier_active_stack *st = &carrier_active[cpu];
    if (st->depth >= HV_CARRIER_MAX_ACTIVE)
        return 0x3ff;

    u32 limit = hv_carrier_running_priority();
    if (!hv_native_aic_carrier_local_ready()) {
        u8 pmr = (mrs(ICH_VMCR_EL2) >> 24) & 0xff;
        if (pmr < limit)
            limit = pmr;
    }

    virq_t selected = {.priority = 0xff};
    enum hv_carrier_queue queue = hv_carrier_select_pending(&selected);
    if (queue == HV_CARRIER_QUEUE_NONE || (u32)selected.priority >= limit)
        return 0x3ff;

    bool popped = false;
    switch (queue) {
        case HV_CARRIER_QUEUE_SGI:
            popped = hv_sgi_queue_pop_best(limit, &selected);
            break;
        case HV_CARRIER_QUEUE_TIMER:
            popped = virq_queue_pop_best(&PERCPU(timer_queue), limit, &selected);
            break;
        case HV_CARRIER_QUEUE_IRQ:
            popped = virq_queue_pop_best(&PERCPU(irq_queue), limit, &selected);
            break;
        default:
            break;
    }
    if (!popped)
        return 0x3ff;

    st->intids[st->depth] = selected.vintid;
    st->prios[st->depth] = selected.priority;
    st->depth++;
    hv_carrier_sync_active_summary(cpu);
    return selected.vintid;
#else
    return 0x3ff;
#endif
}

void hv_carrier_do_eoir1(u32 intid)
{
#if defined(ENABLE_VGIC_MODULE) && defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
    int cpu = smp_id();
    struct hv_carrier_active_stack *st = &carrier_active[cpu];
    int match = -1;
    for (int i = (int)st->depth - 1; i >= 0; i--) {
        if (st->intids[i] == intid) {
            match = i;
            break;
        }
    }
    if (match >= 0) {
        for (u32 i = (u32)match; i + 1 < st->depth; i++) {
            st->intids[i] = st->intids[i + 1];
            st->prios[i] = st->prios[i + 1];
        }
        st->depth--;
        hv_carrier_sync_active_summary(cpu);
        PERCPU(carrier_delivery_proven) = true;
        if (intid == HV_GIC_TIMER_P_INTID)
            PERCPU(timer_p_reflection_pending) = false;
        else if (intid == HV_GIC_TIMER_V_INTID)
            PERCPU(timer_v_reflection_pending) = false;
    }
#else
    (void)intid;
#endif
}

static bool hv_guest_ipi_take_tag(void)
{
    if (!__atomic_exchange_n(&PERCPU(ipi_queued), false, __ATOMIC_ACQUIRE))
        return false;

    /* Do not overwrite an older INFLIGHT transaction. */
    PERCPU(ipi_pending) |= HV_GUEST_IPI_DELIVERABLE;
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    PERCPU(guest_ipi_tag_take_count)++;
#endif
    return true;
}

/*
 * A Windows GIC-carrier SGI can race the global AIC2 CONFIG write.  The old
 * post-CONFIG FIQ path popped such an SGI into an ICH LR after the local CPU
 * interface had been disabled.  That made every hypervisor pending field
 * read zero while NT's per-source IPI node remained queued forever.
 *
 * Once native AIC is ready, an architectural SGI no longer needs its GIC
 * INTID: Windows' own per-processor IPI queue is authoritative.  Preserve one
 * level wake for any queued SGI and let the native EVENT hook return the
 * Apple Fast-IPI token.  Coalescing is correct because one KiIpiInterrupt
 * drains the target's NT queue.
 */
static void hv_carrier_migrate_sgis_to_native(void)
{
#if defined(ENABLE_VGIC_MODULE) && defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
    if (!hv_native_aic_windows_ready())
        return;

    virq_t pending;
    u32 migrated = 0;
    while (hv_sgi_queue_pop(&pending))
        migrated++;

    if (migrated != 0) {
        PERCPU(ipi_pending) |= HV_GUEST_IPI_DELIVERABLE | HV_GUEST_IPI_QUEUED_CARRIER;
        hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_MIGRATE, migrated,
                                   PERCPU(ipi_pending));
    }
#endif
}

static bool hv_carrier_irq_pending(void)
{
#if defined(ENABLE_VGIC_MODULE) && defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
    if (!hv_native_aic_windows_active() || hv_native_aic_windows_ready() ||
        (!hv_vgic3_get_igrpen1() && !hv_native_aic_carrier_local_ready()) ||
        (!PERCPU(carrier_stack_ready) && !PERCPU(carrier_delivery_proven)))
        return false;

    /*
     * J414s' Blizzard cores assert a virtual IRQ for a pending ICH LR, but the
     * first Avalanche core can leave the same LR pending indefinitely. Keep
     * the carrier's pending/active state in software and drive the IRQ line
     * with HCR.VI while a deliverable Group-1 entry is queued.
     *
     * HCR.VI bypasses the virtual CPU interface's priority filter, so mirror
     * GICv3 priority preemption here: a pending interrupt is deliverable only
     * when its priority is strictly higher (numerically lower) than both the
     * current running priority on this CPU and ICC_PMR_EL1.
     */
    if (carrier_active[smp_id()].depth >= HV_CARRIER_MAX_ACTIVE)
        return false;

    u32 limit = hv_carrier_running_priority();
    if (!hv_native_aic_carrier_local_ready()) {
        u8 pmr = (mrs(ICH_VMCR_EL2) >> 24) & 0xff;
        if (pmr < limit)
            limit = pmr;
    }

    virq_t selected = {.priority = 0xff};
    if (hv_carrier_select_pending(&selected) != HV_CARRIER_QUEUE_NONE &&
        (u32)selected.priority < limit)
        return true;
#endif
    return false;
}


static u64 hv_timer_posted_cval[MAX_CPUS][2];

void hv_update_fiq(struct exc_info *ctx)
{
    /* Never clobber an active L2 VM's HCR_EL2.VI or L2 timer gates. */
    if (hv_nv2_cpu_in_vm())
        return;

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    /*
     * Fast path for T8142 emulated GICv3 CPU interface: avoid redundant
     * HCR_EL2 reads, carrier checks, and unconditional ISB when neither timer
     * mask changed.  T8152 (and T8142 trap-all) takes the level-sensitive
     * hv_t8152_gic_timer_update() path below.
     */
    if (!hv_t8152_gic() && hv_gic_cpuif_active() && !hv_native_aic_windows_ready()) {
        bool tmr_changed = false;
        if (hv_timer_firing(mrs(CNTP_CTL_EL02))) {
            tmr_changed |= vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P);
            hv_gic_cpuif_timer_pend(true);
        } else {
            tmr_changed |= vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
            hv_gic_cpuif_clear_pending(HV_VGIC_TIMER_P_INTID);
        }
        if (hv_timer_firing(mrs(CNTV_CTL_EL02))) {
            tmr_changed |= vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_V);
            hv_gic_cpuif_timer_pend(false);
        } else {
            tmr_changed |= vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
            hv_gic_cpuif_clear_pending(HV_VGIC_TIMER_V_INTID);
        }
        if (tmr_changed)
            sysop("isb");
        hv_gic_cpuif_sync_vi();
        return;
    }
#endif
    u64 hcr = mrs(HCR_EL2);
    bool fiq_pending = false;
    bool tmr_changed = false;

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    if (!hv_native_aic_windows_ready())
#endif
        hv_windows_update_carrier_readiness(ctx);

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    if (hv_native_aic_windows_active() && hv_native_aic_windows_ready()) {
        hv_carrier_migrate_sgis_to_native();
        /* CONFIG is global, but HCR is per-CPU. Retire the startup carrier on
         * every AP at its first post-handoff EL2 entry.  An AP already between
         * carrier IAR and EOIR must retain TALL1 until the EOIR trap clears its
         * software-active state. */
        if (!PERCPU(carrier_irq_active) && ((hcr & HCR_IMO) || mrs(ICH_HCR_EL2) != 0)) {
            hv_native_aic_enter_cpu();
            hcr = mrs(HCR_EL2);
        }
        /*
         * Windows owns AIC directly, but Apple wires the architectural timers
         * to FIQ.  Coalesce an asserted timer, suppress its physical FIQ, and
         * assert HCR.VI.  The HAL then takes an ordinary IRQ and reads the AIC
         * EVENT hook, which returns the native Apple source value 2 or 3.
         */
        if (hv_soc_caps_get()->poll_timer_rearm) {
            if (PERCPU(timer_p_reflection_pending) &&
                mrs(CNTP_CVAL_EL02) != hv_timer_posted_cval[smp_id()][0]) {
                PERCPU(timer_p_reflection_pending) = false;
                PERCPU(timer_p_event_unread) = false;
                tmr_changed |= vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
            }
            if (PERCPU(timer_v_reflection_pending) &&
                mrs(CNTV_CVAL_EL02) != hv_timer_posted_cval[smp_id()][1]) {
                PERCPU(timer_v_reflection_pending) = false;
                PERCPU(timer_v_event_unread) = false;
                tmr_changed |= vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
            }
        }
        u64 cntp_ctl = mrs(CNTP_CTL_EL02);
        u64 cntv_ctl = mrs(CNTV_CTL_EL02);
        bool p_firing = hv_timer_firing(cntp_ctl) &&
                        (chip_id != T8103 || !(cntp_ctl & CNTx_CTL_IMASK));
        bool v_firing = hv_timer_firing(cntv_ctl) &&
                        (chip_id != T8103 || !(cntv_ctl & CNTx_CTL_IMASK));

        if (p_firing) {
            fiq_pending = true;
            tmr_changed |= vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P);
            if (!PERCPU(timer_p_reflection_pending)) {
                hv_timer_diag_note_fiq(true);
                PERCPU(timer_p_fiq_count)++;
                PERCPU(timer_p_reflection_pending) = true;
                PERCPU(timer_p_event_unread) = true;
                hv_timer_posted_cval[smp_id()][0] = mrs(CNTP_CVAL_EL02);
                HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_TIMER_FIQ, 0,
                                        PERCPU(timer_p_fiq_count));
            }
        } else if (!PERCPU(timer_p_reflection_pending)) {
            tmr_changed |= vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
            PERCPU(timer_p_event_unread) = false;
        } else {
            /* Keep the reflected source masked until EVENT or rearm. */
            tmr_changed |= vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P);
        }

        if (v_firing) {
            fiq_pending = true;
            tmr_changed |= vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_V);
            if (!PERCPU(timer_v_reflection_pending)) {
                hv_timer_diag_note_fiq(false);
                PERCPU(timer_v_fiq_count)++;
                PERCPU(timer_v_reflection_pending) = true;
                PERCPU(timer_v_event_unread) = true;
                hv_timer_posted_cval[smp_id()][1] = mrs(CNTV_CVAL_EL02);
                HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_TIMER_FIQ, 1,
                                        PERCPU(timer_v_fiq_count));
            }
        } else if (!PERCPU(timer_v_reflection_pending)) {
            tmr_changed |= vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
            PERCPU(timer_v_event_unread) = false;
        } else {
            /* Keep the reflected source masked until EVENT or rearm. */
            tmr_changed |= vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_V);
        }
    } else if (hv_native_aic_windows_active() && !hv_gic_cpuif_active()) {
        /*
         * Windows calibrates its architectural clock before InitializeIoUnit.
         * Prefer the already-live emulated GIC CPU interface below when Group
         * 1 is enabled: it owns the guest's PMR/IAR/EOI state and is the path
         * that carried the clock before the AIC3 HAL extension became active.
         * This fallback is only for a core that never brought that interface
         * up. Step 35 is the measured, narrow override for that interval;
         * stack readiness, PMR, and the single-active-token rule are still
         * enforced below.
         */
        PERCPU(timer_p_event_unread) = false;
        PERCPU(timer_v_event_unread) = false;

        /*
         * J813's exception hardening uses x18 as scratch at every trapped
         * timer write, so that write cannot establish carrier readiness. Once
         * LocalUnit has completed and the independent KPCR/exception-stack
         * validator succeeds, the BSP has the stronger proof we actually
         * need. Keep it latched until the IoUnit handoff.
         */
        if (hv_native_aic_carrier_local_ready() && smp_id() == boot_cpu_idx &&
            PERCPU(carrier_stack_ready))
            PERCPU(carrier_timer_ready) = true;

        /*
         * T8103 (ARMv8.4) does not implement ECV, so CNTHCTL_EL1TVT cannot
         * trap EL1 CNTV_* writes to call hv_timer_reflect_guest_rearm().
         * Latch carrier_timer_ready once KPCR/stacks and Group 1 are live.
         */
        if (chip_id == T8103 && PERCPU(carrier_stack_ready) && hv_vgic3_get_igrpen1())
            PERCPU(carrier_timer_ready) = true;

        if (!PERCPU(carrier_timer_ready) ||
            (!hv_vgic3_get_igrpen1() && !hv_native_aic_carrier_local_ready()) ||
            ((ctx == NULL || ctx->regs[18] == 0) &&
             !(chip_id == T8103 && PERCPU(carrier_delivery_proven)))) {
            vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P | VM_TMR_FIQ_ENA_ENA_V);
            PERCPU(timer_p_reflection_pending) = false;
            PERCPU(timer_v_reflection_pending) = false;
        } else {
            u64 cntp_ctl = mrs(CNTP_CTL_EL02);
            u64 cntv_ctl = mrs(CNTV_CTL_EL02);
            bool p_firing = hv_timer_firing(cntp_ctl) &&
                            (chip_id != T8103 || !(cntp_ctl & CNTx_CTL_IMASK));
            bool v_firing = hv_timer_firing(cntv_ctl) &&
                            (chip_id != T8103 || !(cntv_ctl & CNTx_CTL_IMASK));

            if (p_firing) {
                fiq_pending = true;
                vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P);
                if (!PERCPU(timer_p_reflection_pending) &&
                    !hv_carrier_intid_active(HV_GIC_TIMER_P_INTID)) {
                    PERCPU(timer_p_fiq_count)++;
                    PERCPU(timer_p_reflection_pending) = true;
                    virq_t pending = {
                        .vintid = HV_GIC_TIMER_P_INTID,
                        .priority = hv_vgic3_get_priority(HV_GIC_TIMER_P_INTID),
                        .pending = true,
                    };
                    virq_queue_push(&PERCPU(timer_queue), &pending);
                }
            } else {
                PERCPU(timer_p_reflection_pending) = false;
                vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
            }

            if (v_firing) {
                fiq_pending = true;
                vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_V);
                if (!PERCPU(timer_v_reflection_pending) &&
                    !hv_carrier_intid_active(HV_GIC_TIMER_V_INTID)) {
                    PERCPU(timer_v_fiq_count)++;
                    PERCPU(timer_v_reflection_pending) = true;
                    virq_t pending = {
                        .vintid = HV_GIC_TIMER_V_INTID,
                        .priority = hv_vgic3_get_priority(HV_GIC_TIMER_V_INTID),
                        .pending = true,
                    };
                    virq_queue_push(&PERCPU(timer_queue), &pending);
                }
            } else {
                PERCPU(timer_v_reflection_pending) = false;
                vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
            }
        }
    } else if (hv_gic_cpuif_active()) {
        /*
         * Unmodified Windows on T8142.
         *
         * The MADT and GTDT this platform publishes describe a GICv3, so NT
         * arms the architectural timer and then waits for GSIV 17 or 18 to
         * arrive through the interrupt controller.  Apple wires the timers to
         * a per-core FIQ instead, and this SoC never reaches the AIC handoff
         * that drives the native bridge: the CONFIG/EVENT hooks are
         * deliberately left unmapped during Mu/NVMe bring-up, so
         * windows_aic_phase never flips and hv_native_aic_mu_timer_active()
         * stays true for the whole of the guest's life.
         *
         * The consequence was measured: every expiry kept being reflected into
         * Mu's reserved real-AIC software IRQ, which nothing reads once Mu has
         * exited.  The HAL spins three seconds in clockint.c waiting for a
         * clock that cannot arrive, then bugchecks 0x5C with
         * STATUS_UNSUCCESSFUL.  This branch must therefore be tested before
         * the Mu one, not after it.
         *
         * Mask the Apple FIQ source and mark the matching GTDT PPI pending;
         * hv_gic_cpuif_sync_vi() raises HCR.VI and the guest acknowledges
         * through ICC_IAR1_EL1 exactly as it would on real GICv3 hardware.
         *
         * T8152 has no VM_TMR_FIQ_ENA gate and shares IMASK with the guest, so
         * it takes the level-sensitive route in hv_t8152_gic_timer_update().
         */
        if (hv_t8152_gic()) {
            hv_t8152_gic_timer_update(true);
            hv_t8152_gic_timer_update(false);
            if (hv_nv2_cpu_in_vel2())
                hv_nv2_l1_gic_refresh();
        } else {
            if (hv_timer_firing(mrs(CNTP_CTL_EL02))) {
                vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P);
                hv_gic_cpuif_timer_pend(true);
            } else {
                vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
                hv_gic_cpuif_clear_pending(HV_VGIC_TIMER_P_INTID);
            }

            if (hv_timer_firing(mrs(CNTV_CTL_EL02))) {
                vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_V);
                hv_gic_cpuif_timer_pend(false);
            } else {
                vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
                hv_gic_cpuif_clear_pending(HV_VGIC_TIMER_V_INTID);
            }
        }
    } else if (hv_native_aic_mu_timer_active()) {
        if (hv_nv2_cpu_in_vel2() || hv_nv2_was_disarmed()) {
            /*
             * Mu at virtual EL2 sees CurrentEL == EL2, so AppleAicV2Dxe takes
             * architectural timers via native FIQ instead of AIC software IRQs.
             * Reflect unmasked timer expiry as a Virtual FIQ (HCR_EL2.VF), but
             * only while Mu's own VBAR_EL2 is installed: Windows bootmgfw.efi
             * swaps VBAR_EL2 to its own table which has no Apple FIQ timer
             * handler and recurses if VF is asserted while it is active.
             */
            static u64 mu_vel2_vbar;
            static u64 mu_vel2_ttbr0;
            u64 cur_vbar = mrs(VBAR_EL12);
            u64 cur_ttbr0 = mrs(TTBR0_EL12);
            if (!mu_vel2_vbar && cur_vbar)
                mu_vel2_vbar = cur_vbar;
            if (!mu_vel2_ttbr0 && cur_vbar && cur_ttbr0)
                mu_vel2_ttbr0 = cur_ttbr0;

            u64 cpu = smp_id();
            bool p_fire = false, v_fire = false;
            if (cpu_features->apple_sysregs_unlocked) {
                u64 pctl = mrs(CNTP_CTL_EL02);
                u64 vctl = mrs(CNTV_CTL_EL02);
                bool p_firing = hv_timer_firing(pctl);
                bool v_firing = hv_timer_firing(vctl);
                p_fire = p_firing && !(pctl & CNTx_CTL_IMASK);
                v_fire = v_firing && !(vctl & CNTx_CTL_IMASK);
                if (p_firing)
                    vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P);
                else
                    vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
                if (v_firing)
                    vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_V);
                else
                    vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
                sysop("isb");
            } else if (cpu < MAX_CPUS) {
                p_fire = hv_t8152_gic_timer_gate_eval(true);
                v_fire = hv_t8152_gic_timer_gate_eval(false);
            }
            bool allow_vf = (cur_vbar == mu_vel2_vbar && cur_ttbr0 == mu_vel2_ttbr0);
            u64 want = (allow_vf && (p_fire || v_fire)) ? (hcr | HCR_VF) : (hcr & ~HCR_VF);
            if (want != hcr)
                hv_write_hcr(want);
            return;
        }
        /*
         * Mu's native FIQ exception return corrupts its exception frame on
         * J414s.  Keep FIQ at EL2 and post the timer through Mu's reserved
         * real-AIC software IRQ ABI instead.  Ordinary device IRQs remain
         * physical AIC pass-through and no GIC state is exposed.
         */
        if (hv_timer_firing(mrs(CNTP_CTL_EL02))) {
            fiq_pending = true;
            vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P);
            if (!PERCPU(timer_p_reflection_pending)) {
                PERCPU(timer_p_fiq_count)++;
                PERCPU(timer_p_reflection_pending) = true;
                hv_timer_swirq_set(true, smp_id(), true);
                HV_GUEST_DIAG_INC(timer_reflect);
                HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_TIMER_FIQ, 0,
                                        PERCPU(timer_p_fiq_count));
            }
        } else if (!PERCPU(timer_p_reflection_pending)) {
            vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
        }

        if (hv_timer_firing(mrs(CNTV_CTL_EL02))) {
            fiq_pending = true;
            vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_V);
            if (!PERCPU(timer_v_reflection_pending)) {
                PERCPU(timer_v_fiq_count)++;
                PERCPU(timer_v_reflection_pending) = true;
                hv_timer_swirq_set(false, smp_id(), true);
                HV_GUEST_DIAG_INC(timer_reflect);
                HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_TIMER_FIQ, 1,
                                        PERCPU(timer_v_fiq_count));
            }
        } else if (!PERCPU(timer_v_reflection_pending)) {
            vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
        }
    } else {
        /*
         * No route owns the guest timers yet: Mu has not configured AIC2, or
         * TimerDxe's final ENABLE write has not been seen.  HCR_EL2.FMO sends
         * an asserted timer to EL2 whatever the guest's PSTATE.F says, and
         * nothing here can deliver it, so leaving it unmasked re-takes the same
         * FIQ on every return: a permanent EL2 FIQ storm that freezes the guest
         * mid-instruction-stream.  This is the inferred, not observed, cause of
         * the first T8152 M2 run's stop: its serial ended mid line after
         * TimerDxe armed CNTP (10 ms period).  Hold it.  On
         * T8152 the hold is the guest-visible IMASK (no Apple VM timer FIQ
         * gate); the guest's EL1 CNTP accesses trap (hv_init()), so its next
         * control write still reaches hv_timer_reflect_guest_rearm() and
         * latches readiness.  Never unmask here: that is the guest's choice.
         */
        if (hv_timer_firing(mrs(CNTP_CTL_EL02)) && !(mrs(CNTP_CTL_EL02) & CNTx_CTL_IMASK)) {
            vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P);
            HV_GUEST_DIAG_INC(timer_unrouted_mask);
        }
        if (hv_timer_firing(mrs(CNTV_CTL_EL02)) && !(mrs(CNTV_CTL_EL02) & CNTx_CTL_IMASK)) {
            vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_V);
            HV_GUEST_DIAG_INC(timer_unrouted_mask);
        }
    }
#else
    if (hv_timer_firing(mrs(CNTP_CTL_EL02))) {
        fiq_pending = true;
        vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_P);

        // TODO: proper injection
#ifdef ENABLE_VGIC_MODULE
        if (hv_vgic3_get_free_lr() != -1) {
            hv_vgic3_inject_irq(17,                        // vintid
                                hv_vgic3_get_priority(17), // priority
                                false,                     // active
                                true,                      // pending
                                false,                     // hw_status
                                0                          // hw_irq
            );
        } else {
            virq_t pending = {
                .vintid = 17,
                .priority = 0x20,
                .active = false,
                .pending = true,
                .hw_status = false,
                .hw_irq = 0,
            };
            virq_queue_push(&PERCPU(timer_queue), &pending);
        }
#endif
    } else {
        vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
    }

    if (hv_timer_firing(mrs(CNTV_CTL_EL02))) {
        fiq_pending = true;
        vm_tmr_fiq_clr(VM_TMR_FIQ_ENA_ENA_V);

        // TODO: proper injection
#ifdef ENABLE_VGIC_MODULE
        if (hv_vgic3_get_free_lr() != -1) {
            hv_vgic3_inject_irq(18,                        // vintid
                                hv_vgic3_get_priority(18), // priority
                                false,                     // active
                                true,                      // pending
                                false,                     // hw_status
                                0                          // hw_irq
            );
        } else {
            virq_t pending = {
                .vintid = 18,
                .priority = 0x20,
                .active = false,
                .pending = true,
                .hw_status = false,
                .hw_irq = 0,
            };
            virq_queue_push(&PERCPU(timer_queue), &pending);
        }
#endif
    } else {
        vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
    }
#endif

    fiq_pending |= (PERCPU(ipi_pending) & HV_GUEST_IPI_OUTSTANDING) || PERCPU(pmc_pending);
#if defined(ENABLE_NATIVE_AIC_PASSTHROUGH) && defined(ENABLE_VGIC_MODULE)
    (void)fiq_pending;
#endif

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    if (!hv_native_aic_windows_ready() || tmr_changed)
        sysop("isb");
#else
    (void)tmr_changed;
    sysop("isb");
#endif
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    bool carrier_pending = hv_carrier_irq_pending();
    if (carrier_pending && !PERCPU(carrier_vi_logged)) {
        hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_VI, ctx ? ctx->elr : 0,
                                   ctx ? ctx->spsr : 0);
        PERCPU(carrier_vi_logged) = true;
    }
    hcr = mrs(HCR_EL2);
    if (hv_native_aic_windows_ready()) {
        /*
         * One policy owner decides the complete Windows-ready IRQ route.
         * In particular, it retains passthrough while a real AIC source is
         * awaiting EVENT acceptance even when an IPI or timer is also pending.
         */
        hv_native_aic_doorbell_sync();
    } else if (carrier_pending) {
        if (!(hcr & HCR_VI))
            hv_native_aic_apply_hcr_route(HV_NATIVE_AIC_HCR_STARTUP_PENDING);
    } else if (hv_gic_cpuif_active()) {
        /*
         * The emulated CPU interface is the sole owner of HCR.VI while it is
         * live.  Without this the unconditional clear below would strip the
         * line on the very next EL2 exit -- the guest would be interrupted
         * only if it happened to be at EL1 with IRQs unmasked at that instant,
         * which is exactly the race that makes a lost tick look like a hang.
         */
        hv_gic_cpuif_sync_vi();
    } else if (hcr & HCR_VI) {
        hv_native_aic_apply_hcr_route(HV_NATIVE_AIC_HCR_CLEAR_VI);
    }
#elif !defined(ENABLE_VGIC_MODULE)
    if ((hcr & HCR_VF) && !fiq_pending) {
        hv_write_hcr(hcr & ~HCR_VF);
    } else if (!(hcr & HCR_VF) && fiq_pending) {
        hv_write_hcr(hcr | HCR_VF);
    }
#endif
    /* Returning with a virtual IRQ/FIQ asserted: an injection the guest will take. */
    if (mrs(HCR_EL2) & (HCR_VI | HCR_VF))
        HV_GUEST_DIAG_INC(virq_exit);
}

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
bool hv_native_aic_event_replay(u64 *event)
{
    u32 cpu = smp_id();

    if (!hv_native_aic_windows_ready() || event == NULL || !native_irq_rearm_replay_valid[cpu])
        return false;

    /*
     * This token was already consumed from the physical EVENT aperture and is
     * therefore older than any still-asserted hardware source. Pop it before
     * the caller performs hv_pa_rw(), preserving exact controller ordering.
     */
    *event = native_irq_rearm_replay_event[cpu];
    native_irq_rearm_replay_event[cpu] = 0;
    native_irq_rearm_replay_valid[cpu] = false;
    native_irq_rearm_replay_count[cpu]++;
    PERCPU(native_doorbell_posted) = false;
    HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_EVENT_REAL, *event, 1);
    hv_native_aic_doorbell_sync();
    return true;
}

bool hv_native_aic_event_read(u64 raw_event, u64 *event)
{
    u32 type = FIELD_GET(AIC_EVENT_TYPE, raw_event);
    u32 die = FIELD_GET(AIC_EVENT_DIE, raw_event);
    u32 irq = FIELD_GET(AIC_EVENT_NUM, raw_event);
    u32 flat_irq = die * aic->max_irq + irq;
    u32 ipi_event_token;
    bool reserved = type == AIC_EVENT_TYPE_HW && hv_timer_swirq_is_reserved(flat_irq);

    if (!hv_native_aic_windows_ready() || event == NULL)
        return false;

    native_event_read_count[smp_id()]++;

    if (raw_event != 0 && !reserved) {
        HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_EVENT_REAL, raw_event,
                                native_irq_rearm_deferred[smp_id()]);
        /*
         * A real native AIC source won arbitration ahead of the synthetic
         * wakeup.  Reading EVENT has now auto-masked that level source, so it
         * is finally safe to restore IMO for a queued synthetic wake. This is
         * the immediate runtime path that clears deferred handoff state.  A
         * A later quiescence observation releases a source that deasserted;
         * if ISR stays asserted, the bounded capture/replay fallback retains
         * this exact ownership before restoring a synthetic wake.
         */
        native_irq_rearm_deferred[smp_id()] = false;
        native_irq_rearm_start_time[smp_id()] = 0;
        hv_native_aic_doorbell_sync();
        return false;
    }

    /*
     * A reserved Mu timer reflector can race the ExitBootServices/Windows
     * CONFIG transition on another CPU and remain latched after the bulk
     * SW_CLEAR. These implementation-private IRQ numbers must never escape
     * to the Windows controller: HalBeginSystemInterrupt treats the unknown
     * line as a fatal controller result (0x5c/0x203). Consume the stale token
     * before returning a pending processor-local source, or a spurious EVENT.
     */
    if (reserved) {
        native_irq_rearm_deferred[smp_id()] = false;
        native_irq_rearm_start_time[smp_id()] = 0;
        aic_set_sw(flat_irq, false);
        aic_set_mask(flat_irq, true);
        hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_EVENT_RESERVED, flat_irq, raw_event);
    }

    PERCPU(native_doorbell_posted) = false;

    /*
     * Fast IPIs are FIQ-class and are consumed by m1n1 for its own EL2
     * coordination.  Guest-originated sends are tagged by ipi_queued; reflect
     * only those arrivals as the architectural AIC IPI EVENT expected by the
     * native Windows controller callback.  This is an AIC EVENT/IRQ delivery,
     * not a vGIC list-register injection.
     */
    if (hv_guest_ipi_begin_delivery(&ipi_event_token)) {
        hv_timer_diag_note_ipi_bypass();
        *event = FIELD_PREP(AIC_EVENT_DIE, ipi_event_token) |
                 FIELD_PREP(AIC_EVENT_TYPE, AIC_EVENT_TYPE_IPI) | AIC_EVENT_IPI_OTHER;
        /* Windows uses the virtual timer in the proven QEMU AIC path. */
    } else if (PERCPU(timer_v_event_unread)) {
        *event = 3;
        PERCPU(timer_v_event_unread) = false;
        hv_timer_diag_note_event(false);
    } else if (PERCPU(timer_p_event_unread)) {
        *event = 2;
        PERCPU(timer_p_event_unread) = false;
        hv_timer_diag_note_event(true);
    } else {
        *event = 0;
    }

    if (*event != 0)
        HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_EVENT, raw_event, *event);

    hv_native_aic_doorbell_sync();
    return true;
}

/*
 * A guest timer write is the reliable completion signal for a reflected tick.
 * Merely polling ISTATUS in hv_update_fiq() is racy: immediately after an MSR
 * write the old asserted status can still be observed, and if EL1 then returns
 * without another trap the reflector remains suppressed forever.  Rearm the
 * physical source at the trapped write itself.  hv_update_fiq() runs on the
 * same exception exit and will suppress/post it again if the new deadline is
 * already expired.
 */
void hv_timer_reflect_guest_rearm(bool physical, bool control_write, u64 value,
                                         bool guest_cpu_ready)
{
    sysop("isb");

    hv_timer_diag_note_rearm(physical);

    if (hv_t8152_gic_timer_guest_write(physical, control_write))
        return;

    if (!hv_native_aic_windows_active()) {
        /*
         * TimerDxe first writes CTL to disable/mask the timer, then registers
         * all callbacks, and only at the end writes ENABLE=1 with IMASK clear.
         * That final control write is the proof that native FIQ can be released.
         */
        if (control_write && (value & HV_TIMER_CTL_ENABLE) && !(value & HV_TIMER_CTL_IMASK)) {
            hv_native_aic_timer_ready();
        }
        if (hv_nv2_cpu_in_vel2() || hv_nv2_was_disarmed()) {
            if (control_write)
                hv_t8152_gic_timer_clear_held(physical);
            return;
        }
        if (hv_native_aic_mu_timer_active()) {
            if (physical) {
                if (PERCPU(timer_p_reflection_pending))
                    HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_TIMER_REARM, 0, value);
                PERCPU(timer_p_reflection_pending) = false;
                hv_timer_swirq_set(true, smp_id(), false);
                vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
            } else {
                if (PERCPU(timer_v_reflection_pending))
                    HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_TIMER_REARM, 1, value);
                PERCPU(timer_v_reflection_pending) = false;
                hv_timer_swirq_set(false, smp_id(), false);
                vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
            }
        }
        return;
    }

    if (!hv_native_aic_windows_ready()) {
        /*
         * Readiness is CPU-local.  A BSP timer write must never arm a newly
         * entered AP: Windows has not installed that AP's KPCR/x18 yet, and an
         * early carrier tick would crash in KfRaiseIrql at x18 + 0x38.
         */
        /*
         * A timer write alone is too early on a Windows AP.  The AP bootstrap
         * programs its timer before installing the KPCR in x18; delivering an
         * LR in that interval enters KfRaiseIrql with x18 == 0 and bugchecks at
         * [x18 + 0x38].  Only arm this CPU's carrier after a trapped write also
         * proves that Windows has established its per-CPU kernel context.
         */
        /*
         * Keep the compatibility clock on the BSP.  Windows AP startup can
         * transiently populate x18 while programming its timer and then clear
         * it again before the first local tick.  SGIs still bring every AP
         * online through the carrier; local timer delivery begins only after
         * the native AIC handoff.
         */
        /*
         * Readiness is a one-way proof until the native handoff. Windows may
         * use x18 as scratch on a later trapped timer write; clearing an
         * already-proven BSP here removes the only clock source before IoUnit.
         * hv_windows_update_carrier_readiness() still validates the live x18,
         * KPCR and exception stacks before each actual carrier delivery.
         */
        PERCPU(carrier_timer_ready) |= guest_cpu_ready && smp_id() == boot_cpu_idx;
        PERCPU(timer_p_event_unread) = false;
        PERCPU(timer_v_event_unread) = false;
        if (physical) {
            PERCPU(timer_p_reflection_pending) = false;
            vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
        } else {
            PERCPU(timer_v_reflection_pending) = false;
            vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
        }
        hv_native_aic_apply_hcr_route(HV_NATIVE_AIC_HCR_CLEAR_VI);
        return;
    }

    if (physical) {
        if (PERCPU(timer_p_reflection_pending))
            HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_TIMER_REARM, 0, value);
        PERCPU(timer_p_reflection_pending) = false;
        PERCPU(timer_p_event_unread) = false;
        vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
    } else {
        if (PERCPU(timer_v_reflection_pending))
            HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_TIMER_REARM, 1, value);
        PERCPU(timer_v_reflection_pending) = false;
        PERCPU(timer_v_event_unread) = false;
        vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
    }
    hv_native_aic_doorbell_sync();
}

/*
 * HCR.VI is subject to PSTATE.I but not to the interrupt-controller priority
 * threshold Windows maintains through the HAL SetPriority callback.  If the
 * HAL destructively reads a synthetic timer EVENT while its cached GTDT line
 * is priority-blocked, it returns spurious and asks us to repost the SAME live
 * reflection generation after IRQL drops.  A timer write remains the only
 * completion edge, so a stale request after rearm cannot invent a new tick.
 */
u64 hv_timer_reflect_guest_repost(bool physical)
{
    unsigned int source = hv_timer_diag_source(physical);
    struct hv_native_aic_timer_diag *diag = &native_aic_timer_diag[smp_id()];
    bool pending =
        physical ? PERCPU(timer_p_reflection_pending) : PERCPU(timer_v_reflection_pending);
    bool unread = physical ? PERCPU(timer_p_event_unread) : PERCPU(timer_v_event_unread);

    if (!hv_native_aic_windows_ready() || !pending) {
        diag->repost_stale_count[source]++;
        return HV_TIMER_REFLECT_REPOST_STALE;
    }
    if (unread) {
        diag->repost_already_unread_count[source]++;
        return HV_TIMER_REFLECT_REPOST_ALREADY_UNREAD;
    }

    if (physical)
        PERCPU(timer_p_event_unread) = true;
    else
        PERCPU(timer_v_event_unread) = true;
    diag->repost_count[source]++;
    hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_TIMER_REPOST, source,
                               diag->repost_count[source]);
    hv_native_aic_doorbell_sync();
    return HV_TIMER_REFLECT_REPOSTED;
}
#endif

/*
 * Where each guest CPU is, once a second (see guest_diag.h).  The counters are
 * owner-written and read here without a lock; the snapshot is refreshed on every
 * exit by hv_get_context(), so it is at most one exit old when printed.
 */
struct hv_guest_diag hv_guest_diag[MAX_CPUS];
struct hv_vuart_diag hv_vuart_diag;
static struct hv_guest_diag hv_guest_diag_last[MAX_CPUS];
static u64 hv_vuart_diag_full_printed;
static u64 hv_vuart_diag_recover_printed;

static void hv_guest_diag_snapshot(struct exc_info *ctx)
{
    struct hv_guest_diag *d = &hv_guest_diag[ctx->cpu_id];

    u64 n = ++d->exits;
    d->elr = ctx->elr;
    d->spsr = ctx->spsr;
    /* Refresh the 8 diagnostic sysregs every 256 exits; reported only at 1 Hz. */
    if ((n & 0xff) != 1)
        return;
    /* _EL12: under E2H the plain _EL1 names reach this EL2's own registers. */
    d->elr_el1 = mrs(ELR_EL12);
    d->esr_el1 = mrs(ESR_EL12);
    d->cntp_ctl = mrs(CNTP_CTL_EL02);
    d->cntp_cval = mrs(CNTP_CVAL_EL02);
    d->cntv_ctl = mrs(CNTV_CTL_EL02);
    d->cntv_cval = mrs(CNTV_CVAL_EL02);
    d->cntvoff = mrs(CNTVOFF_EL2);
    d->cntpct = mrs(CNTPCT_EL0);
}

static void hv_guest_diag_note_sync(struct exc_info *ctx, u32 ec)
{
    struct hv_guest_diag *d = &hv_guest_diag[ctx->cpu_id];

    switch (ec) {
        case ESR_EC_MSR:
            d->sysreg++;
            break;
        case ESR_EC_IMPDEF:
            if (ctx->afsr1 == 0x1c00000)
                d->smc++;
            else
                d->sysreg++;
            break;
        case ESR_EC_WFI:
            d->wfx++;
            break;
        case ESR_EC_HVC:
            d->hvc++;
            break;
        case ESR_EC_SMC:
            d->smc++;
            break;
        case ESR_EC_DABORT_LOWER: {
            /* HPFAR_EL2.FIPA, bits [47:4], holds IPA[55:12] of a stage-2 fault. */
            u64 ipa = (((mrs(HPFAR_EL2) >> 4) & GENMASK(43, 0)) << 12) | (ctx->far & 0xfff);

            d->dabort++;
            if (hv_fb_shadow_contains(ipa))
                d->dabort_fb++;
            hv_soc_sleep_note_trap(ctx->elr, ipa);
            break;
        }
        default:
            d->other_sync++;
            break;
    }
}

/* A FIQ taken while a guest timer is asserted and unmasked: the storm signature. */
static void hv_guest_diag_note_fiq(void)
{
    struct hv_guest_diag *d = &hv_guest_diag[smp_id()];
    u64 p = mrs(CNTP_CTL_EL02) & 7, v = mrs(CNTV_CTL_EL02) & 7;
    const u64 asserted = CNTx_CTL_ISTATUS | CNTx_CTL_ENABLE;

    d->fiq++;
    if (p == asserted || v == asserted)
        d->fiq_guest_timer++;
}

static const char *hv_guest_diag_route(void)
{
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    if (!hv_native_aic_active())
        return "none";
    if (hv_native_aic_windows_ready())
        return "win";
    if (hv_gic_cpuif_active())
        return "gic";
    if (hv_native_aic_windows_active())
        return "win-carrier";
    if (hv_native_aic_mu_timer_active())
        return "mu";
    if (hv_native_aic_mu_aic_ready())
        return "wait-timer";
    return "wait-aic";
#else
    return "vgic";
#endif
}

static const char *hv_guest_diag_mode(u64 spsr)
{
    switch (spsr & 0xf) {
        case 0x0:
            return "EL0t";
        case 0x4:
            return "EL1t";
        case 0x5:
            return "EL1h";
        default:
            return "EL?";
    }
}

#define HV_GDIAG_DELTA(f) (cur.f - last->f)

/* "+1.250ms" (compare value ahead of the counter: due in), "-75000.000ms" (behind), "never". */
static void hv_gdiag_due(char *buf, size_t n, u64 cval, u64 now, u64 freq_ms)
{
    if (cval == ~0UL) {
        snprintf(buf, n, "never");
        return;
    }
    s64 d = (s64)(cval - now);
    u64 mag = d >= 0 ? (u64)d : (u64)-d;
    snprintf(buf, n, "%c%lu.%03lums", d >= 0 ? '+' : '-', mag / freq_ms,
             (mag % freq_ms) * 1000 / freq_ms);
}

/*
 * T8152, second line per reported vCPU: the timers as the guest sees them, the
 * carrier's IMASK holds, the emulated PMCCNTR, and (OS phase) the CPU interface.
 *   v= / p=   CNTV / CNTP CTL, then CVAL minus the guest's counter (CNTPCT - CNTVOFF for
 *             CNTV; CNTPCT for CNTP), as of this CPU's last exit
 *   held=VP   1 where the carrier holds that timer's IMASK (gicv3_timer_gate())
 *   pmc=N/Tus emulated PMCCNTR reads in the last second / advance of the value read
 *   en=       GICR_ISENABLER0 of this CPU's redistributor
 *   pmr= rpr= g1=  ICC_PMR_EL1, running priority, ICC_IGRPEN1_EL1
 *   ack= raise=    acknowledges / not-pending->pending edges in the last second
 *   pend= act=     lowest pending / active INTID now (-1: none)
 */
static void hv_t8152_gdiag_line(int cpu, const struct hv_guest_diag *cur,
                                const struct hv_guest_diag *last, u64 freq_ms)
{
    static u32 last_ack[MAX_CPUS];
    static u64 last_raise[MAX_CPUS];
    char v[24], p[24];

    hv_gdiag_due(v, sizeof(v), cur->cntv_cval, cur->cntpct - cur->cntvoff, freq_ms);
    hv_gdiag_due(p, sizeof(p), cur->cntp_cval, cur->cntpct, freq_ms);
    u64 pmc_us = (cur->pmc_last - last->pmc_last) * 1000 / freq_ms;

    if (!hv_t8152_gic_owned()) {
        printf("HV: g%d t: v=%lx %s p=%lx %s pmc=%lu/%luus\n", cpu, cur->cntv_ctl, v,
               cur->cntp_ctl, p, cur->pmc_reads - last->pmc_reads, pmc_us);
        return;
    }

    const struct gicv3_cpuif *c = &t8152_cpuif[cpu];
    u32 ack = gic_cpuif_ack_count[cpu];
    u64 raise = __atomic_load_n(&t8152_raise_count[cpu], __ATOMIC_RELAXED);
#ifdef ENABLE_VGIC_MODULE
    u32 en = hv_vgic3_redist_enabled0(cpu);
#else
    u32 en = 0;
#endif

    printf("HV: g%d t: v=%lx %s p=%lx %s held=%d%d pmc=%lu/%luus | en=0x%x pmr=0x%x rpr=0x%x "
           "g1=%d ack=%u raise=%lu pend=%d act=%d\n",
           cpu, cur->cntv_ctl, v, cur->cntp_ctl, p, t8152_cpuif_aux[cpu].timer_held[1],
           t8152_cpuif_aux[cpu].timer_held[0], cur->pmc_reads - last->pmc_reads, pmc_us, en,
           c->pmr, gicv3_cpuif_running_priority(c), c->igrpen1, ack - last_ack[cpu],
           raise - last_raise[cpu], hv_t8152_first_set(c->pending),
           hv_t8152_first_set(c->active));
    last_ack[cpu] = ack;
    last_raise[cpu] = raise;
}

/* The four INTIDs with the largest delta of `now` against `prev`, then prev := now. */
static void hv_t8152_top4(const char *what, const u32 *now, u32 *prev)
{
    u32 id[4] = {0}, n[4] = {0};
    u32 total = 0;

    for (u32 intid = 0; intid < GICV3_CPUIF_NR_INTID; intid++) {
        u32 cur = __atomic_load_n(&now[intid], __ATOMIC_RELAXED);
        u32 d = cur - prev[intid];

        prev[intid] = cur;
        total += d;
        for (int slot = 0; slot < 4 && d; slot++) {
            if (d <= n[slot])
                continue;
            for (int k = 3; k > slot; k--) {
                id[k] = id[k - 1];
                n[k] = n[k - 1];
            }
            id[slot] = intid;
            n[slot] = d;
            break;
        }
    }
    printf(" %s=%u", what, total);
    for (int slot = 0; slot < 4 && n[slot]; slot++)
        printf("%s%u:%u", slot ? "," : "[", id[slot], n[slot]);
    if (n[0])
        printf("]");
}

/*
 * T8152, one global line a second: interrupts raised and acknowledged per INTID
 * (all CPUs, top four), SPIs enabled at the emulated distributor, and PSCI calls by
 * function number.  Silent when nothing changed.
 */
static void hv_t8152_gdiag_global(void)
{
    static u32 last_raise[GICV3_CPUIF_NR_INTID];
    static u32 last_ack[GICV3_CPUIF_NR_INTID];
    static u32 last_psci[HV_PSCI_CALL_SLOTS];
    static u32 last_spis = ~0u;
    bool psci_changed = false;

    for (int i = 0; i < HV_PSCI_CALL_SLOTS; i++)
        psci_changed |= __atomic_load_n(&hv_psci_calls[i], __ATOMIC_RELAXED) != last_psci[i];

    u32 spi[4] = {0};
#ifdef ENABLE_VGIC_MODULE
    u32 spis = hv_vgic3_dist_enabled_spis(spi, 4);
#else
    u32 spis = 0;
#endif
    if (!hv_t8152_gic_owned() && !psci_changed)
        return;

    printf("HV: gic/s:");
    if (hv_t8152_gic_owned()) {
        hv_t8152_top4("raise", t8152_raise_by_intid, last_raise);
        hv_t8152_top4("ack", t8152_ack_by_intid, last_ack);
        printf(" spi-en=%u", spis);
        for (u32 i = 0; i < spis && i < 4; i++)
            printf("%s%u", i ? "," : "[", spi[i]);
        if (spis)
            printf("%s]", spis > 4 ? ",..." : "");
        if (spis != last_spis)
            printf("(changed)");
        last_spis = spis;
    }
    printf(" psci:");
    for (int i = 0; i < HV_PSCI_CALL_SLOTS; i++) {
        u32 now = __atomic_load_n(&hv_psci_calls[i], __ATOMIC_RELAXED);
        if (now != last_psci[i])
            printf(" %x=%u", i, now - last_psci[i]);
        last_psci[i] = now;
    }
    printf("\n");
}

void hv_guest_diag_report(void)
{
    u64 freq_ms = mrs(CNTFRQ_EL0) / 1000;
    const char *route = hv_guest_diag_route();

    if (!freq_ms)
        freq_ms = 1;

    u64 full_edges = __atomic_load_n(&hv_vuart_diag.full_edges, __ATOMIC_RELAXED);
    if (full_edges != hv_vuart_diag_full_printed) {
        hv_vuart_diag_full_printed = full_edges;
        printf("HV: vuart: TX full (guest reads TXBE=0) for %lu ms now; %lu full edge(s) so far\n",
               (mrs(CNTPCT_EL0) - hv_vuart_diag.full_at) / freq_ms, full_edges);
    }
    u64 recover_edges = __atomic_load_n(&hv_vuart_diag.recover_edges, __ATOMIC_RELAXED);
    if (recover_edges != hv_vuart_diag_recover_printed) {
        hv_vuart_diag_recover_printed = recover_edges;
        printf("HV: vuart: TX has space again %lu ms ago, after %lu ms full\n",
               (mrs(CNTPCT_EL0) - hv_vuart_diag.recover_at) / freq_ms,
               (hv_vuart_diag.recover_at - hv_vuart_diag.full_at) / freq_ms);
    }

    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        struct hv_guest_diag cur = hv_guest_diag[cpu];
        struct hv_guest_diag *last = &hv_guest_diag_last[cpu];

        /* Only a CPU that took an exit since the last report has been in the guest. */
        if (cur.exits == last->exits && cur.irq == last->irq)
            continue;

        char daif[5] = {
            (cur.spsr & BIT(9)) ? 'D' : '-',
            (cur.spsr & BIT(8)) ? 'A' : '-',
            (cur.spsr & BIT(7)) ? 'I' : '-',
            (cur.spsr & BIT(6)) ? 'F' : '-',
            0,
        };
        s64 late = (s64)(cur.cntpct - cur.cntp_cval);

        printf("HV: g%d %s pc=0x%lx%s %s %s elr1=0x%lx esr1=0x%lx | ex=%lu sr=%lu da=%lu fb=%lu "
               "vu=%lu/%lu tx=%lu full=%lu wfx=%lu hvc=%lu smc=%lu o=%lu fiq=%lu gt=%lu irq=%lu "
               "refl=%lu hold=%lu vi=%lu | cntp=%lx %s=%lums cntv=%lx\n",
               cpu, route, cur.elr, cur.elr == last->elr ? "(same)" : "",
               hv_guest_diag_mode(cur.spsr), daif, cur.elr_el1, cur.esr_el1, HV_GDIAG_DELTA(exits),
               HV_GDIAG_DELTA(sysreg), HV_GDIAG_DELTA(dabort), HV_GDIAG_DELTA(dabort_fb),
               HV_GDIAG_DELTA(vuart_rd), HV_GDIAG_DELTA(vuart_wr), HV_GDIAG_DELTA(vuart_tx),
               HV_GDIAG_DELTA(vuart_txfull), HV_GDIAG_DELTA(wfx), HV_GDIAG_DELTA(hvc),
               HV_GDIAG_DELTA(smc), HV_GDIAG_DELTA(other_sync) + HV_GDIAG_DELTA(serror),
               HV_GDIAG_DELTA(fiq), HV_GDIAG_DELTA(fiq_guest_timer), HV_GDIAG_DELTA(irq),
               HV_GDIAG_DELTA(timer_reflect), HV_GDIAG_DELTA(timer_unrouted_mask),
               HV_GDIAG_DELTA(virq_exit), cur.cntp_ctl, late >= 0 ? "late" : "due",
               (u64)(late >= 0 ? late : -late) / freq_ms, cur.cntv_ctl);
        if (hv_t8152_gic())
            hv_t8152_gdiag_line(cpu, &cur, last, freq_ms);
        *last = cur;
    }
    if (hv_t8152_gic())
        hv_t8152_gdiag_global();
}

#undef HV_GDIAG_DELTA

static void hv_get_context(struct exc_info *ctx)
{
    ctx->spsr = hv_get_spsr();
    ctx->elr = hv_get_elr();
    ctx->esr = hv_get_esr();
    ctx->far = hv_get_far();
    ctx->afsr1 = hv_get_afsr1();
    ctx->sp[0] = mrs(SP_EL0);
    ctx->sp[1] = mrs(SP_EL1);
    ctx->sp[2] = (u64)ctx;
    ctx->cpu_id = smp_id();
    ctx->mpidr = mrs(MPIDR_EL1);

    sysop("isb");
    hv_guest_diag_snapshot(ctx);
}

/*
 * True while another CPU is inside hv_rendezvous() waiting for this one.
 *
 * This is consulted from the hottest paths in the hypervisor, so it must stay
 * exactly one acquire load and nothing else.
 */
static inline bool hv_rendezvous_requested(void)
{
    return __atomic_load_n(&hv_rendezvous_pending, __ATOMIC_ACQUIRE) != 0;
}

/*
 * EXHAUSTIVE list of return-to-guest paths in this file that never call
 * hv_exc_entry(), and therefore hold this CPU's hv_cpus_in_guest bit for their
 * whole duration -- they are invisible to hv_rendezvous() by construction:
 *
 *   hv_exc_sync()  the `if (handled)` fast path -- breadcrumbs '#' then 's'.
 *                  Handled below by taking the full round trip when a
 *                  rendezvous is outstanding (added in 575ca6c9).
 *   hv_exc_fiq()   the non-interruptible-CPU fast path (the `smp_id() !=
 *                  interruptible_cpu` early return).  Handled by falling
 *                  through to the slow path when a rendezvous is outstanding.
 *                  Note it re-arms with hv_secondary_tick_interval
 *                  (one second under ECV), so a CPU that hides here will not
 *                  re-enter EL2 on its own inside any sane rendezvous budget.
 *   hv_exc_irq()   FIVE separate returns, and under ENABLE_VGIC_MODULE the
 *                  function never calls hv_exc_entry() on ANY path:
 *                    - native-AIC, carrier IAR still outstanding (clears
 *                      IMO|VI and returns)
 *                    - native-AIC, general (hv_native_aic_enter_cpu() and
 *                      return)
 *                    - stale startup timer-reflector SW IRQ discard
 *                    - maintenance-IRQ / list-register drain
 *                    - the implicit return after the vGIC injection tail
 *                  None of them emitted a breadcrumb before this change, so a
 *                  CPU looping in here was indistinguishable from a CPU taking
 *                  no traps at all.  Native-AIC diagnostics in these paths
 *                  must remain binary trace writes: a console line at UART
 *                  speeds is milliseconds -- far past the old ~0.3-1 ms
 *                  rendezvous budget, with FIQs masked the whole time.
 *
 * (hv_exc_serr() and hv_exc_sync()'s slow path always take the round trip.)
 *
 * hv_exc_irq() cannot simply call hv_exc_entry()/hv_exc_exit(): hv_exc_exit()
 * republishes SPSR/ELR/SP and re-runs hv_update_fiq(), which would add another
 * exception/return cycle to the real-IRQ handoff. The native update path now
 * uses the centralized, deferred-dominant routing helper, but the direct
 * return remains important: it lets EL1 execute its one destructive EVENT read
 * before any later HCR synchronization.
 *
 * So do only what the rendezvous actually needs, and touch nothing else: leave
 * the in-guest set, park on bhl until the requesting CPU is finished, rejoin.
 * The bit is cleared BEFORE bhl is taken -- the same ordering hv_exc_entry()
 * relies on, and the reason a waiter is released while this CPU queues on the
 * lock rather than deadlocking against it.
 *
 * The cost of not using the full round trip is that this CPU does not pick up
 * the new CNTVOFF_EL2/stolen_time here.  That self-corrects at its next real
 * hv_exc_exit(); a transient timebase skew is a far smaller problem than the
 * one being fixed.
 */
static void hv_rendezvous_quiesce(void)
{
    __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(smp_id()), __ATOMIC_ACQUIRE);
    u64 lock_started = hv_host_counter();
    hv_windows_trial_lock_wait();
    spin_lock(&bhl);
    hv_el2_lock_acquired(lock_started);
    hv_el2_lock_released();
    spin_unlock(&bhl);
    hv_maybe_exit();
    __atomic_or_fetch(&hv_cpus_in_guest, BIT(smp_id()), __ATOMIC_ACQUIRE);
}

static void hv_exc_entry(void)
{
    // Enable SErrors in the HV, but only if not already pending
    if (!(mrs(ISR_EL1) & 0x100))
        sysop("msr daifclr, 4");

    __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(smp_id()), __ATOMIC_ACQUIRE);
    u64 lock_started = hv_host_counter();
    hv_windows_trial_lock_wait();
    spin_lock(&bhl);
    hv_el2_lock_acquired(lock_started);
    hv_wdt_breadcrumb('X');
    exc_entry_time = hv_host_counter();
    /* disable PMU counters in the hypervisor */
    if (cpu_features->apple_sysregs_unlocked) {
        u64 pmcr0 = mrs(SYS_IMP_APL_PMCR0);
        PERCPU(exc_entry_pmcr0_cnt) = pmcr0 & PMCR0_CNT_MASK;
        msr(SYS_IMP_APL_PMCR0, pmcr0 & ~PMCR0_CNT_MASK);
    }
}

static void hv_exc_exit(struct exc_info *ctx)
{
    hv_wdt_breadcrumb('x');
    hv_windows_update_carrier_readiness(ctx);
    hv_update_fiq(ctx);
    /* reenable PMU counters */
    if (cpu_features->apple_sysregs_unlocked)
        reg_set(SYS_IMP_APL_PMCR0, PERCPU(exc_entry_pmcr0_cnt));
    /*
     * Under FEAT_NV2, Virtual EL2 (L1) must observe CNTVOFF_EL2 == 0 so its
     * CNTVCT_EL0 matches CNTPCT_EL0 and hv_nv2_l1_gic_refresh(), while L2's
     * CNTVOFF_EL2 is managed by hv_nv2_timers_enter()/exit(). Writing
     * stolen_time here skewed L1's CNTVCT_EL0 behind L2's timers, causing
     * Hyper-V to treat expired L2 virtual timer PPIs as not-yet-expired and
     * storm ICC_DIR until CNTVCT caught up.
     */
    if (!hv_nv2_cpu_armed())
        msr(CNTVOFF_EL2, stolen_time);
    hv_el2_lock_released();
    spin_unlock(&bhl);
    hv_maybe_exit();
    __atomic_or_fetch(&hv_cpus_in_guest, BIT(smp_id()), __ATOMIC_ACQUIRE);

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    if (hv_windows_guest_compat_enabled() && chip_id == T8142 && hv_native_aic_mu_timer_active() &&
        !(ctx->sp[0] & 0xffffffff00000000ULL) && (ctx->sp[1] & 0xffffffff00000000ULL)) {
        u64 truncated_sp = ctx->sp[0];
        ctx->sp[0] |= ctx->sp[1] & 0xffffffff00000000ULL;

        if (!t8142_sp_el0_repair_logged[smp_id()]) {
            t8142_sp_el0_repair_logged[smp_id()] = true;
            printf("HV: T8142: repaired truncated Mu SP_EL0 %#lx -> %#lx on CPU %u\n", truncated_sp,
                   ctx->sp[0], smp_id());
        }
    }
#endif

    hv_set_spsr(ctx->spsr);
    hv_set_elr(ctx->elr);
    msr(SP_EL0, ctx->sp[0]);
    msr(SP_EL1, ctx->sp[1]);
}

/*
 * The guest has nothing to run on this CPU: wait at EL2 for a physical wakeup, bounded by
 * hv_arm_wfi_wake().  Shared by a trapped guest WFI and a PSCI CPU_SUSPEND (hv_psci.c), which
 * both reach it from the unlocked fast path in hv_exc_sync() with the whole guest register set
 * in the exception frame.
 */
void hv_guest_idle_wait(void)
{
    hv_el2_cause(HV_EL2_WFI);

    /*
     * Service the MTP IOP's mailbox here: still off the big hypervisor lock,
     * but deliberately *outside* the "about to go idle" test below.  That
     * test is skipped whenever a virtual interrupt is pending, which is
     * exactly the situation where the guest is busy or wedged -- measured on
     * J813 with a stuck HCR_VI, the idle block stopped running entirely (the
     * framebuffer fell to the 1 Hz tick's 64 lines/s), and a drain placed
     * inside it would have starved precisely when the IOP most needed
     * servicing.  Internally rate-limited, single-servicer, bounded, silent;
     * hv_tick() keeps a 1 Hz floor.
     */

    /*
     * Wait only when there is nothing to return to the guest with.  A pending
     * virtual interrupt is not a wakeup event for EL2 -- the guest can reach
     * WFI with interrupts masked and its only pending work injected by m1n1 --
     * so waiting on one would stall until the next physical tick.
     */
    hv_windows_mtp_poll();
    /* I1: the T8152 MTP keyboard, the same way (1 ms floor, one servicer, no SPI driven here). */
    hv_input_idle_poll();
    if (hv_nv2_cpu_in_vm() && (hv_nv2_child_check_timers_fiq() || hv_nv2_l1_has_pending_irq()))
        return;
    if (hv_nv2_cpu_armed() && !hv_nv2_cpu_in_vm() && hv_nv2_l1_has_pending_irq())
        return;
    if (mrs(ISR_EL1) == 0 && !(mrs(HCR_EL2) & (HCR_VI | HCR_VF))) {
        /*
         * Bound the wait.  A virtual interrupt does not end a WFI executed at
         * EL2, so without this an idle secondary sleeps until its own tick --
         * one hertz -- and every timed wait in the guest stretches to match.
         * See HV_WFI_WAKE_RATE.
         */
        /*
         * This core is about to go idle and we are not holding the big
         * hypervisor lock here, which makes it the right place to move the
         * guest's framebuffer to the panel. Doing it from hv_tick() instead --
         * a whole frame, under the lock -- cut guest interrupt throughput by
         * more than an order of magnitude.
         */
        if (chip_id == T8152) {
            /* G6-S: a flip in flight first (interrupt-aware bands), else the shadow sweep (which
             * stands down while flips own the panel and also stops on a pending interrupt). */
            if (!hv_scanout_work_idle())
                hv_fb_convert_idle();
        } else {
            hv_fb_convert_idle();
        }
        /* Unlocked idle path, same as the slice above: this is where most of
         * the change detection actually happens, because an idle guest exits
         * here constantly and a busy one does not need watching as closely. */
        hv_arm_wfi_wake();
        if (hv_nv2_cpu_in_vm())
            hv_nv2_child_sync_tick();
        /* Before the idle mark, so sampling never widens the idle window. */
        hv_soc_sleep_sample();
        /* The SoC slept in there: the guest looks around before it waits again. */
        if (hv_s2r_idle())
            return;
        /* Quiet for hv_soc_sleep_query() only for the wait itself. */
        __atomic_or_fetch(&hv_cpus_idle_el2, BIT(smp_id()), __ATOMIC_RELEASE);
        /* AURASLP's own wait, but where a deep sleep gathers the cores: that one is bounded. */
        if (hv_sleep_is_prepared() && chip_id != T8152 && !hv_s2r_gathers())
            hv_sleep_idle_standby();
        else
            cpu_wfi_stateless();
        __atomic_and_fetch(&hv_cpus_idle_el2, ~BIT(smp_id()), __ATOMIC_RELEASE);
        hv_s2r_cpu_waited();
    }
}

/*
 * Deep-retention guest idle wait for PSCI CPU_SUSPEND StateType == 1 on M1-M3
 * cores where CYC_OVRD is unlocked. Uses WFI_MODE=3 with full FP/SIMD
 * save/restore, NV2 timer sync, and standby-aware wake timer arming.
 */
void hv_guest_deep_idle_wait(void)
{
    hv_el2_cause(HV_EL2_WFI);
    hv_windows_mtp_poll();
    hv_input_idle_poll();
    if (hv_nv2_cpu_in_vm() && (hv_nv2_child_check_timers_fiq() || hv_nv2_l1_has_pending_irq()))
        return;
    if (hv_nv2_cpu_armed() && !hv_nv2_cpu_in_vm() && hv_nv2_l1_has_pending_irq())
        return;
    if (mrs(ISR_EL1) == 0 && !(mrs(HCR_EL2) & (HCR_VI | HCR_VF)) &&
        __atomic_load_n(&hv_rendezvous_pending, __ATOMIC_ACQUIRE) == 0) {
        hv_fb_convert_idle();
        hv_deep_wfi_guest();
    }
}

/*
 * Perform a guest WFI at EL2.  See the HCR_EL2.TWI comment in hv_init() for why
 * this CPU cannot be trusted to run the instruction itself: it can return with
 * the general-purpose register file cleared, and the guest keeps live values in
 * it across the wait.  Here the whole guest register set is already in the
 * exception frame and _hv_return reloads it, so the loss cannot reach EL1.
 */
static bool hv_handle_wfx(struct exc_info *ctx)
{
    /* ISS[1:0] "TI": 0b00 WFI, 0b01 WFE, 0b10 WFIT, 0b11 WFET. */
    if (FIELD_GET(ESR_ISS, ctx->esr) & 1) {
        /*
         * Only T8152 sets HCR_EL2.TWE (see hv_init()).  WFE and WFET may complete at any
         * time (Arm ARM, wait for event), so finish it at once without sleeping: the guest
         * loops and re-checks.  Elsewhere TWE is clear and this is never reached.
         */
        return chip_id == T8152;
    }

    wfi_trap_count[smp_id()]++;
    if (!wfi_trap_logged) {
        wfi_trap_logged = true;
        printf("HV: first guest WFI held at EL2 on CPU %u, guest pc 0x%lx\n", smp_id(), ctx->elr);
    }
    hv_guest_idle_wait();

    /*
     * Deliberately no hv_wdt_pet() here.  The watchdog timestamp is global, so
     * an idling CPU petting it would hide a genuine hang on another one -- and
     * hv_start_secondary() is already known to stall intermittently on the
     * first CPU_ON.  The boot CPU's tick keeps the watchdog fed.
     */
    return true;
}

void hv_exc_sync(struct exc_info *ctx)
{
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    hv_native_aic_exception_entry();
#endif
    hv_wdt_breadcrumb('S');

    /*
     * T8142 HVC ultra-fast path: bypass hv_get_context() (9 MRS + ISB),
     * VBAR tracking, and redundant ELR/SPSR/SP writebacks for the two hottest
     * Windows traps:
     *   1. Redirected EL0/EL1 sync vector pass-through (syscalls & page faults,
     *      500k+/s): replays SUB SP, SP, #imm12 directly on SP_EL1 with zero
     *      hv_update_fiq() since no timer or GIC state changed.
     *   2. Rewritten GICv3/PMU site HVCs (ICC_IAR1/EOIR1/SGI1R/PMR, 200k+/s):
     *      dispatches directly with ctx->elr and runs the lightweight GIC
     *      hv_update_fiq(NULL).
     * Falls through to the full path whenever a rendezvous is pending, on an
     * actual UNDEF (ESR_EL12 == 0x02000000), or on any unrecognized opcode.
     */
    if (hv_absent_pmuv3() && hv_windows_guest_compat_enabled() && !hv_rendezvous_requested()) {
        u64 esr = hv_get_esr();
        u64 ec = FIELD_GET(ESR_EC, esr);
        if (ec == ESR_EC_HVC) {
            u32 imm = esr & 0xffff;
            if ((hv_undef_trap_vector_insn(imm) & 0xffc003ffU) == 0xd10003ffU) {
                u64 esr12 = mrs(ESR_EL12);
                if (esr12 != 0x02000000 && FIELD_GET(ESR_EC, esr12) != ESR_EC_MSR &&
                    (hv_get_spsr() & 1)) {
                    u64 vec_va = hv_get_elr() - sizeof(u32);
                    msr(SP_EL1, mrs(SP_EL1) - ((hv_undef_trap_vector_insn(imm) >> 10) & 0xfff));
                    hv_windows_trial_note_trap(esr, vec_va, 0, hv_get_spsr());
                    hv_el2_cause(HV_EL2_VEC);
                    if ((vec_va & 0x7ff) == 0x400)
                        el0_sync_pass_cpu[smp_id()]++;
                    else
                        el1_sync_pass_cpu[smp_id()]++;
                    hv_wdt_breadcrumb('s');
                    return;
                }
            } else if (hv_undef_trap_site_insn(imm) && hv_gic_cpuif_active()) {
                ctx->elr = hv_get_elr();
                hv_windows_trial_note_trap(esr, ctx->elr, 0, hv_get_spsr());
                if (hv_handle_t8142_pmu_site(ctx, imm)) {
                    hv_update_fiq(NULL);
                    hv_wdt_breadcrumb('s');
                    return;
                }
            }
        } else if (ec == ESR_EC_MSR && (esr & ESR_ISS_MSR_DIR)) {
            /* Ultra-fast MSR read path for CNTPCT_EL0 (QueryPerformanceCounter)
             * and lockless per-CPU cached CTR_EL0 (cache flush/JIT loops). */
            u64 reg = esr & (ESR_ISS_MSR_OP0 | ESR_ISS_MSR_OP2 | ESR_ISS_MSR_OP1 |
                             ESR_ISS_MSR_CRn | ESR_ISS_MSR_CRm);
            u64 rt = FIELD_GET(ESR_ISS_MSR_Rt, esr);
            if (reg == SYSREG_ISS(sys_reg(3, 3, 14, 0, 1)) && hv_nv2_fast_cntpct_allowed()) {
                if (rt < 31)
                    ctx->regs[rt] = get_ticks();
                hv_set_elr(hv_get_elr() + sizeof(u32));
                hv_el2_cause(HV_EL2_SYNC);
                hv_wdt_breadcrumb('s');
                return;
            }
            u64 ctr_val = 0;
            if (reg == SYSREG_ISS(sys_reg(3, 3, 0, 0, 1)) && hv_nv2_fast_ctr_read(&ctr_val)) {
                if (rt < 31)
                    ctx->regs[rt] = ctr_val;
                hv_set_elr(hv_get_elr() + sizeof(u32));
                hv_el2_cause(HV_EL2_SYNC);
                hv_wdt_breadcrumb('s');
                return;
            }
        }
    }

    /*
     * Unified NV2 / trap-all GICv3 ultra-fast MSR path (T6031 & T8142):
     *   1. L1 ICC_* CPU interface accesses (PMR/IAR1/EOIR1/DIR/SGI1R/etc.):
     *      handled directly without 9-MRS hv_get_context(), without SP/SPSR
     *      writeback, and without duplicate hv_update_fiq() refresh/sync_vi.
     *   2. L2 CTR_EL0 reads under HCR_TID2 (lockless per-CPU cache on T6031).
     */
    if (!hv_rendezvous_requested() && (hv_t8152_gic_owned() || hv_nv2_cpu_in_vm())) {
        u64 esr = hv_get_esr();
        if (FIELD_GET(ESR_EC, esr) == ESR_EC_MSR) {
            u64 reg = esr & (ESR_ISS_MSR_OP0 | ESR_ISS_MSR_OP2 | ESR_ISS_MSR_OP1 |
                             ESR_ISS_MSR_CRn | ESR_ISS_MSR_CRm);
            u64 rt = FIELD_GET(ESR_ISS_MSR_Rt, esr);
            bool is_read = (esr & ESR_ISS_MSR_DIR) != 0;
            if (hv_nv2_cpu_in_vm()) {
                u64 ctr_val = 0;
                if (is_read && reg == SYSREG_ISS(sys_reg(3, 3, 0, 0, 1)) &&
                    hv_nv2_fast_ctr_read(&ctr_val)) {
                    if (rt < 31)
                        ctx->regs[rt] = ctr_val;
                    hv_set_elr(hv_get_elr() + sizeof(u32));
                    hv_el2_cause(HV_EL2_SYNC);
                    hv_wdt_breadcrumb('s');
                    return;
                }
            } else if (hv_t8152_gic_owned()) {
                ctx->regs[31] = 0;
                if (hv_handle_t8152_gic_cpuif(reg, is_read, rt, ctx->regs)) {
                    hv_set_elr(hv_get_elr() + sizeof(u32));
                    hv_wdt_breadcrumb('s');
                    return;
                }
            }
        }
    }

    hv_get_context(ctx);
    hv_fatal_note_trap(HV_FATAL_TRAP_SYNC, ctx->esr, ctx->elr, ctx->spsr, ctx->far);
    hv_windows_trial_note_trap(ctx->esr, ctx->elr, ctx->far, ctx->spsr);

    /*
     * Keep the absent-register redirect current from here rather than only
     * from the host tick.  A guest installs its vectors and then touches an
     * absent register within microseconds -- the NT kernel reads PMCCNTR_EL0
     * almost immediately after taking over -- so a once-per-second check loses
     * that race and the first fault reaches a handler with no answer for it,
     * which is fatal.  Synchronous traps are frequent enough (ID-register
     * reads, PSCI, our own trampoline) to close the gap; the tick stays as a
     * backstop for stretches with no traps at all.
     */
    hv_track_t8142_undef_vector(ctx);

    if (hv_nv2_cpu_in_vm()) {
        u64 l1_ipa = 0;
        enum hv_nv2_child_res nres = hv_nv2_handle_child_sync(ctx, &l1_ipa);
        if (nres == HV_NV2_RESUME_NOADV || nres == HV_NV2_RESUME_ADV) {
            if (nres == HV_NV2_RESUME_ADV) {
                ctx->elr += 4;
                hv_set_elr(ctx->elr);
            }
            if (hv_nv2_cpu_in_vm() &&
                (hv_nv2_l1_has_pending_irq() || hv_nv2_child_check_timers_fiq()))
                hv_nv2_child_exit_async(ctx, 1);
            if (hv_rendezvous_requested()) {
                hv_exc_entry();
                hv_exc_exit(ctx);
                return;
            }
            hv_update_fiq(ctx);
            hv_wdt_breadcrumb('s');
            return;
        }
        if (nres == HV_NV2_EMULATE_L0) {
            hv_exc_entry();
            hv_wdt_breadcrumb('D');
            bool emul_ok = hv_handle_dabort_ipa(ctx, l1_ipa);
            if (emul_ok) {
                hv_wdt_breadcrumb('+');
                ctx->elr += 4;
            } else {
                hv_wdt_breadcrumb('-');
                hv_exc_proxy(ctx, START_EXCEPTION_LOWER, EXC_SYNC, NULL);
            }
            hv_exc_exit(ctx);
            if (emul_ok && hv_nv2_cpu_in_vm() &&
                (hv_nv2_l1_has_pending_irq() || hv_nv2_child_check_timers_fiq())) {
                hv_nv2_child_exit_async(ctx, 1);
                hv_update_fiq(ctx);
            }
            hv_wdt_breadcrumb('s');
            return;
        }
    }

    bool handled = false;
    u32 ec = FIELD_GET(ESR_EC, ctx->esr);

    hv_guest_diag_note_sync(ctx, ec);

    switch (ec) {
        case ESR_EC_IABORT_LOWER:
            if (hv_nv2_cpu_in_vel2() && hv_sw_vel2_handle_iabt(ctx)) {
                if (hv_rendezvous_requested()) {
                    hv_exc_entry();
                    hv_exc_exit(ctx);
                    return;
                }
                hv_update_fiq(ctx);
                hv_wdt_breadcrumb('s');
                return;
            }
            break;
        case ESR_EC_DABORT_LOWER: {
            bool adv = false;
            if (hv_sw_vel2_active() && !hv_nv2_cpu_in_vm() && hv_sw_vel2_handle_dabt(ctx, &adv)) {
                if (adv) {
                    ctx->elr += 4;
                    hv_set_elr(ctx->elr);
                }
                if (hv_rendezvous_requested()) {
                    hv_exc_entry();
                    hv_exc_exit(ctx);
                    return;
                }
                hv_update_fiq(ctx);
                hv_wdt_breadcrumb('s');
                return;
            }
            break;
        }
        case 0x1a: /* ESR_EC_ERET (FEAT_NV2 Virtual EL2 ERET trap) */
            if (hv_nv2_cpu_in_vel2() && hv_nv2_handle_l1_eret(ctx)) {
                if (hv_rendezvous_requested()) {
                    hv_exc_entry();
                    hv_exc_exit(ctx);
                    return;
                }
                hv_update_fiq(ctx);
                hv_wdt_breadcrumb('s');
                return;
            }
            break;
        case ESR_EC_MSR:
            hv_wdt_breadcrumb('m');
            handled = hv_handle_msr_unlocked(ctx, FIELD_GET(ESR_ISS, ctx->esr));
            break;
        case ESR_EC_WFI:
            hv_wdt_breadcrumb('w');
            handled = hv_handle_wfx(ctx);
            break;
        //
        // for Blizzard/Avalanche and later - we need to explicitly check for SMC EC to handle SMCs
        //
        case ESR_EC_SMC:
            hv_wdt_breadcrumb('s');
            handled = hv_handle_smc(ctx);
            break;
        case ESR_EC_HVC:
            /*
             * Mu uses an architectural HVC to forward EL1 system-register
             * instructions that T8142 reports as undefined.  Keep the call
             * ABI shared with the existing SMC/IMPDEF service dispatcher;
             * hv_handle_smc() validates the magic before claiming the trap.
             */
            hv_wdt_breadcrumb('h');
            /*
             * The redirected T8142 undefined-instruction vector arrives here
             * too; it carries its own immediate so it cannot be mistaken for a
             * "NTSRG" forwarding call.
             */
            /* The guarded N1 read shares exc_guard and requires the HV lock
             * and pending-aware SError unmask performed by hv_exc_entry(). */
            if (FIELD_GET(ESR_ISS, ctx->esr) == 0 &&
                (ctx->regs[0] == HV_WINDOWS_N1_READ_CALL ||
                 ctx->regs[0] == HV_WINDOWS_N1_RELINK_CALL ||
                 ctx->regs[0] == HV_WINDOWS_N1_TLBI_CALL ||
                 ctx->regs[0] == HV_WINDOWS_ISP_TLBI_CALL ||
                 ctx->regs[0] == HV_WINDOWS_AVD_TLBI_CALL ||
                 ctx->regs[0] == HV_WINDOWS_AVE_TLBI_CALL ||
                 ctx->regs[0] == HV_WINDOWS_ANE_TLBI_CALL ||
                 ctx->regs[0] == HV_WINDOWS_J804_MEDIA_CAPS_CALL ||
                 ctx->regs[0] == HV_WINDOWS_J804_SEP_XART_CALL ||
                 ctx->regs[0] == AURA_WIN_SECBOOT_HVC_CALL ||
                 ctx->regs[0] == AURA_WIN_RTC_HVC_CALL))
                break;
            /*
             * One of aura's own traps that cannot be served stands for a guest instruction nobody
             * runs: it must stop here, not come back from the PSCI handler as an unknown call.
             */
            if (hv_absent_pmuv3() && hv_windows_guest_compat_enabled() &&
                hv_undef_trap_is_ours(FIELD_GET(ESR_ISS, ctx->esr) & 0xffff)) {
                handled = hv_handle_t8142_undef_trampoline(ctx);
                break;
            }
            handled = hv_sw_vel2_handle_hvc(ctx) || hv_handle_t8142_undef_trampoline(ctx) ||
                      hv_handle_aura_call(ctx) || hv_nv2_handle_l1_hvc(ctx) ||
                      (!hv_nv2_cpu_armed() && hv_handle_smc(ctx));
            break;
        case ESR_EC_IMPDEF:
            hv_wdt_breadcrumb('a');
            if (ctx->afsr1 == 0x1c00000) {
                /**
                 * m1n1_windows change: add SMC handling support.
                 *
                 * right now the only reason a guest OS would fire an SMC is due to
                 * requesting a PSCI service.
                 */
                handled = hv_handle_smc(ctx);
                break;
            }
            switch (FIELD_GET(ESR_ISS, ctx->esr)) {
                case ESR_ISS_IMPDEF_MSR:
                    handled = hv_handle_msr_unlocked(ctx, ctx->afsr1);
                    break;
            }
            break;
    }

    if (handled) {
        hv_wdt_breadcrumb('#');
        /*
         * Trapped MRS/MSR/IMPDEF instructions leave ELR_EL2 pointing at the
         * faulting instruction, so those handlers must advance by one A64
         * instruction. HVC is different: the architecture records the
         * preferred return address (the instruction after HVC) in ELR_EL2.
         * Advancing it again skips the caller's first return instruction. In
         * Mu's ArmHvcLib that instruction restores the saved argument pointer,
         * so the double advance turned its following store into a write through
         * stale x9 (observed as FAR 0x02000010 on J813).
         */
        if (ec != ESR_EC_HVC)
            ctx->elr += 4;
        hv_set_elr(ctx->elr);
        if (hv_nv2_cpu_in_vm() &&
            (ec == ESR_EC_WFI || ec == ESR_EC_SMC ||
             (ec == ESR_EC_IMPDEF && ctx->afsr1 == 0x1c00000)) &&
            (hv_nv2_child_check_timers_fiq() || hv_nv2_l1_has_pending_irq())) {
            hv_nv2_child_exit_async(ctx, 1);
            hv_set_elr(ctx->elr);
        }
        /*
         * Republish the rest of the return state, not just ELR.
         *
         * Guest x0-x30 reach the guest through the exception frame, so a
         * handler that writes ctx->regs[] works on this path without help.  SP
         * and SPSR do not: they are written back only by hv_exc_exit(), which
         * this path exists to skip.  Anything a handler put in ctx->sp[] or
         * ctx->spsr was therefore dropped on the floor -- silently, and only on
         * the path taken in the common case.
         *
         * That cost two hardware debugging cycles on the T8142 EL0 vector
         * redirect: replaying NT's "sub sp, sp, #0x370" left the guest 0x370
         * above its own frame and it ran off the kernel stack into the guard
         * page (bugcheck 0x50), and unwinding an emulated EL0 fault returned to
         * user code at EL1h instead of EL0 (bugcheck 0x2B).
         *
         * These are the values hv_get_context() read on entry, so for every
         * handler that does not touch them this is a write-back of what is
         * already there -- three system-register writes against a trap that
         * already cost hundreds of cycles.
         */
        hv_set_spsr(ctx->spsr);
        msr(SP_EL0, ctx->sp[0]);
        msr(SP_EL1, ctx->sp[1]);
        if (hv_nv2_cpu_in_vm() &&
            (hv_nv2_l1_has_pending_irq() || hv_nv2_child_check_timers_fiq())) {
            hv_nv2_child_exit_async(ctx, 1);
            hv_set_elr(ctx->elr);
        }
        /*
         * This return path is invisible to hv_rendezvous(): hv_cpus_in_guest is
         * cleared only by hv_exc_entry() below, which we are about to skip.  A
         * CPU servicing Apple IMPDEF MSR traps back to back therefore stays
         * marked "in guest" indefinitely and any other core's rendezvous spins
         * out -- measured repeatedly on the J414s, at first always naming CPU 0,
         * which carries the pure-AIC software timer reflection and so takes
         * those traps continuously.  Both arms of the `handled` switch are
         * implicated: a later capture caught CPU 5 stuck here on the plain
         * ESR_EC_MSR arm (breadcrumbs `sSm#sSm#`), not just ESR_EC_IMPDEF.
         *
         * Take the slow round trip only while a rendezvous is outstanding.
         * hv_exc_entry() clears the bit BEFORE it blocks on bhl, so the waiting
         * CPU is released immediately and we then queue on the lock exactly
         * like a CPU that arrived via the FIQ slow path.  When no rendezvous is
         * pending this costs one acquire load and the fast path is unchanged.
         *
         * Check before hv_update_fiq(): hv_exc_exit() runs it for us, and the
         * slow path below already relies on that single call, so this keeps the
         * two paths byte-for-byte equivalent in what they do to FIQ state
         * instead of running the level maintenance twice.
         */
        if (hv_rendezvous_requested()) {
            hv_exc_entry();
            hv_exc_exit(ctx);
            return;
        }
        hv_maybe_exit();
        hv_update_fiq(ctx);
        hv_wdt_breadcrumb('s');
        return;
    }

    hv_exc_entry();

    switch (ec) {
        case ESR_EC_HVC:
            handled =
                FIELD_GET(ESR_ISS, ctx->esr) == 0 &&
                (hv_windows_n1_census_hvc(ctx->regs) || hv_windows_n1_relink_hvc(ctx->regs) ||
                 hv_windows_n1_tlbi_hvc(ctx->regs) || hv_isp_j804_tlbi_hvc(ctx->regs) ||
                 hv_avd_j804_tlbi_hvc(ctx->regs) || hv_ave_j804_tlbi_hvc(ctx->regs) ||
                 hv_ane_j804_tlbi_hvc(ctx->regs) || hv_borealis_j804_media_caps_hvc(ctx->regs) ||
                 hv_borealis_j804_disp_tlbi_hvc(ctx->regs) || hv_sep_j804_xart_hvc(ctx->regs) ||
                 hv_windows_secboot_hvc(ctx->regs) || hv_windows_rtc_hvc(ctx->regs));
            break;
        case ESR_EC_DABORT_LOWER:
            hv_wdt_breadcrumb('D');
            handled = hv_handle_dabort(ctx);
            break;
        case ESR_EC_MSR:
            hv_wdt_breadcrumb('M');
            handled = hv_handle_msr(ctx, FIELD_GET(ESR_ISS, ctx->esr));
            break;
        case ESR_EC_IMPDEF:
            hv_wdt_breadcrumb('A');
            switch (FIELD_GET(ESR_ISS, ctx->esr)) {
                case ESR_ISS_IMPDEF_MSR:
                    handled = hv_handle_msr(ctx, ctx->afsr1);
                    break;
            }
            break;
    }

    if (handled) {
        hv_wdt_breadcrumb('+');
        /* HVC already records the following instruction, just as on the
         * unlocked return path above. Preserve Mu's argument-pointer pop. */
        if (ec != ESR_EC_HVC)
            ctx->elr += 4;
    } else {
        hv_wdt_breadcrumb('-');
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
        if (ec == ESR_EC_BRK)
            hv_native_aic_trace_context(HV_NATIVE_AIC_TRACE_BRK, ctx);
#endif
        // VM code can forward a nested SError exception here
        if (FIELD_GET(ESR_EC, ctx->esr) == ESR_EC_SERROR)
            hv_exc_proxy(ctx, START_EXCEPTION_LOWER, EXC_SERROR, NULL);
        else
            hv_exc_proxy(ctx, START_EXCEPTION_LOWER, EXC_SYNC, NULL);
    }

    hv_exc_exit(ctx);
    hv_wdt_breadcrumb('s');
}

void hv_exc_irq(struct exc_info *ctx)
{
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    hv_native_aic_exception_entry();
#endif
    /*
     * Breadcrumb every entry.  Under ENABLE_VGIC_MODULE this vector used to
     * emit nothing at all on any path, which made a CPU spinning in here
     * indistinguishable from a CPU taking no traps whatsoever -- and both leave
     * hv_cpus_in_guest set, so both look identical to hv_rendezvous().  That
     * ambiguity is precisely what could not be resolved from the J414s capture
     * where CPU 6's trail was frozen at `57*89+xs`.  One breadcrumb per entry
     * makes the next capture decisive: a trail ending in 'I', or alternating
     * with 'I', means the CPU was in this vector rather than out in the guest.
     */
    hv_wdt_breadcrumb('I');
    HV_GUEST_DIAG_INC(irq);
    /*
     * Record the exit here, outside the #ifdef below, so the shipped ENABLE_VGIC_MODULE build
     * records it too.  That path never calls hv_get_context(): read ELR/SPSR directly.  An IRQ
     * has no syndrome and no fault address, so ESR and FAR are recorded as 0.
     */
    hv_fatal_note_trap(HV_FATAL_TRAP_IRQ, 0, mrs(ELR_EL2), mrs(SPSR_EL2), 0);

    /*
     * Answer an outstanding rendezvous before touching any AIC, carrier or HCR
     * state.  Every exit from this function returns to the guest without
     * hv_exc_entry() (see hv_rendezvous_quiesce() for the full enumeration and
     * for why the full round trip is not safe here). Diagnostics on those
     * paths must not touch UART: console output outlasts any sane rendezvous
     * budget with FIQs masked the whole time.
     *
     * Doing it at the top, before any mutation, is what makes this safe: no
     * native-AIC handshake state has been read or written yet, and the physical
     * source is still level-asserted and untouched, so the vector simply
     * resumes normally once the requesting CPU releases bhl.
     */
    if (hv_rendezvous_requested())
        hv_rendezvous_quiesce();

    hv_windows_update_carrier_readiness(ctx);
#ifdef ENABLE_VGIC_MODULE
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    /*
     * AIC2 CONFIG is enabled on the last processor to finish the deferred HAL
     * handoff.  Other processors may still have their per-CPU HCR.IMO set.
     * Do not acknowledge their pending AIC EVENT at EL2: clear IMO and return,
     * allowing the still-pending physical IRQ to be taken again by Windows EL1.
     */
    /*
     * ...unless this core is running the emulated GICv3 CPU interface, in which
     * case m1n1 owns the line and must acknowledge it here.
     *
     * The native handoff below deliberately returns *without* reading EVENT and
     * clears HCR.IMO, so that a guest with the Windows AIC HAL extension can
     * take the still-asserted physical IRQ at EL1 and read EVENT itself.  J813
     * has no such HAL extension: nothing at EL1 will ever read EVENT, so the
     * line stays asserted and unmasked forever and the device wedges.
     *
     * This test has to come first, because native_aic_active is latched for the
     * entire run on this machine -- hv_aic.c sets it the moment Mu's own AIC
     * CONFIG is observed live, long before Windows exists -- which made the
     * vGIC tail at the bottom of this function unreachable on T8142.
     * hv_gic_cpuif_active() is false until the guest enables Group 1, so Mu,
     * which does drive the AIC itself, keeps the native path unchanged.
     */
    if (hv_native_aic_active() && !hv_gic_cpuif_active()) {
        if (hv_native_aic_windows_ready() && PERCPU(carrier_irq_active)) {
            /*
             * The carrier IAR has already been returned to EL1.  Preserve the
             * software CPU-interface state and TALL1 until its EOIR trap, but
             * release this native physical IRQ to Windows by clearing IMO.
             * Calling hv_native_aic_enter_cpu() here would disable TALL1 and
             * strand carrier_irq_active permanently.
             */
            hv_native_aic_doorbell_sync();
            return;
        }
        hv_native_aic_enter_cpu();
        /*
         * The real native source remains level-asserted until Windows reads
         * AIC EVENT.  Restoring IMO here would take the same IRQ at EL2 again
         * before EL1 executes a single instruction.  Preserve all synthetic
         * pending state until the trapped AIC EVENT read proves that Windows
         * accepted and auto-masked the source.  Keep m1n1's private tick armed
         * so debugger/proxy polling continues while that handoff is pending.
         */
        if (hv_native_aic_windows_ready()) {
            native_irq_rearm_deferred[smp_id()] = true;
            native_irq_rearm_entry_epoch[smp_id()] = native_irq_entry_epoch[smp_id()];
            native_irq_rearm_start_time[smp_id()] = hv_guest_ipi_clock_now();
            native_irq_bounce_count[smp_id()]++;
            hv_arm_tick(false);
        }
        return;
    }
#endif
    //
    // windows-native-aic: under ENABLE_NATIVE_AIC_PASSTHROUGH, hv.c clears
    // HCR_EL2.IMO specifically so ordinary AIC-routed physical IRQs go straight to the
    // guest at EL1 -- this vector should not fire for them at all anymore. It is left
    // fully intact below (unreachable-in-theory, not deleted) because:
    //  (a) the GICv3 virtual-CPU-interface maintenance interrupt's routing relative to
    //      HCR_EL2.IMO on Apple Silicon specifically is UNVERIFIED here (see
    //      docs/windows-native-aic.md OQ-3) -- on textbook ARM systems it follows the
    //      same physical-IRQ routing controls as any other physical interrupt, which
    //      would mean it stops trapping to EL2 too, but this file's own existing
    //      `type == 0` heuristic below (with its own "?" in the original comment)
    //      shows even the author of this vector was not fully certain how Apple wires
    //      it through AIC; and
    //  (b) if that assumption is wrong, or anything else still forces physical-IRQ
    //      trapping, we must not silently do nothing here -- see the fail-closed
    //      fallback replacing the old AIC-IRQ-to-vGIC-injection tail, below.
    //
    u32 reason = aic_ack();
    u32 irq = FIELD_GET(AIC_EVENT_NUM, reason);
    int type = FIELD_GET(AIC_EVENT_TYPE, reason);

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    /*
     * AIC EVENT state can outlive a RAM chainload.  A timer-reflector SW IRQ
     * that was posted by the previous guest may therefore already be latched
     * when the new startup carrier begins.  It must not be translated into a
     * vGIC LR: unlike a real level interrupt, the startup guest has no native
     * AIC EOI path that can clear the SW-pending bit, so the same event would
     * be acknowledged and injected forever.
     */
    if ((!hv_native_aic_active() || hv_gic_cpuif_active()) && hv_timer_swirq_is_reserved(irq)) {
        aic_set_mask(irq, true);
        aic_set_sw(irq, false);
        hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_EVENT_RESERVED, irq, reason);
        return;
    }
#endif

    /*
     * L2 VM active under FEAT_NV2: hardware GICv3 maintenance IRQs (type == 0)
     * belong to L2's hardware LRs (handle stripped-HW deactivations silently,
     * else exit L2 to L1 for PPI 25); physical AIC device IRQs raise on L1's
     * software GICv3 CPUIF and exit L2 to L1's IRQ vector.
     */
    if (hv_nv2_cpu_in_vm()) {
        if (type == 0) {
            if (hv_nv2_handle_child_maint_irq())
                return;
            hv_nv2_child_exit_async(NULL, 1);
            hv_update_fiq(NULL);
            return;
        }
        if (type == AIC_EVENT_TYPE_HW) {
            u32 guest_irq;
            if (!hv_usb_enabled()) {
                guest_irq = hv_aic_alias_to_published(irq);
            } else if (!hv_aic_alias_lookup_physical(irq, &guest_irq)) {
                aic_set_mask(irq, true);
                t8152_unowned_irq(irq);
                return;
            } else {
                hv_usb_note_irq(irq);
            }
            if (!hv_vgic3_spi_enabled(guest_irq)) {
                aic_set_mask(irq, true);
                return;
            }
            hv_gic_cpuif_set_pending(guest_irq);
            hv_nv2_child_exit_async(NULL, 1);
            hv_update_fiq(NULL);
        }
        return;
    }

    /*
     * Trap-all software GICv3 CPU interface (T8152 and T8142 trap-all/NV2): a
     * device line the AIC routed to this CPU becomes pending on this CPU's
     * software interface; EVENT already acknowledged and auto-masked it, and
     * the guest's completion unmasks it (hv_handle_t8152_gic_cpuif).
     */
    if (hv_t8152_gic_owned()) {
        if (type == AIC_EVENT_TYPE_HW) {
            /*
             * D4 (launches with --windows-usb only, hv_usb_enabled): only a line the carrier
             * owns on the guest's behalf (an attached port's alias,
             * hv_aic_alias_lookup_physical) becomes a guest INTID.  Any other hardware line
             * stays masked (EVENT already auto-masked it; mask it again in case it was
             * unmasked elsewhere), is counted and logged once: identity injection would hand
             * the guest an unknown device's interrupt, or an INTID at or above 1020.
             * Launches without USB keep the D3-validated path unchanged: the line is pended
             * under hv_aic_alias_to_published() (its own number when not aliased).
             */
            u32 guest_irq;
            if (!hv_usb_enabled()) {
                guest_irq = hv_aic_alias_to_published(irq);
            } else if (!hv_aic_alias_lookup_physical(irq, &guest_irq)) {
                aic_set_mask(irq, true);
                t8152_unowned_irq(irq);
                return;
            } else {
                hv_usb_note_irq(irq);
            }
            if (!hv_vgic3_spi_enabled(guest_irq)) {
                aic_set_mask(irq, true);
                return;
            }
            hv_gic_cpuif_set_pending(guest_irq);
            if (!gic_cpuif_aic_logged[smp_id()]) {
                gic_cpuif_aic_logged[smp_id()] = true;
                printf("HV: T8152: AIC line %u -> INTID %u at EL2 on CPU %d (irouter=0x%lx)\n",
                       irq, guest_irq, (int)smp_id(), hv_vgic3_spi_route(guest_irq));
            }
        }
        return;
    }
    if (type == 0) { // maintenance IRQ?
        u64 misr = mrs(ICH_MISR_EL2);
        u64 eisr = mrs(ICH_EISR_EL2);
        if (misr != 0 && eisr != 0) {
            for (int lr = 0; lr < (int)hv_vgic3_num_lrs(); lr++) {
                if (eisr & BIT(lr)) {
                    u64 lr_val = hv_vgic3_read_lr(lr);
                    u64 intd = (lr_val >> ICH_LR_VIRTUAL_SHIFT) & ICH_LR_VIRTUAL_MASK;
                    hv_vgic3_write_lr(lr, 0);
                    //`intd` came out of a list register, so it is a guest
                    // INTID; aic_set_mask() wants the physical line, and only
                    // for a line m1n1 owns (hv_aic_alias_is_owned()).
                    if (intd > 31 && hv_aic_alias_is_owned(intd) && hv_vgic3_spi_enabled(intd))
                        aic_set_mask(hv_aic_alias_to_physical(intd), false);
                }
            }
        }

        //
        // windows-native-aic: timer_queue has no producer anymore under
        // ENABLE_NATIVE_AIC_PASSTHROUGH -- the Windows-ready timer FIQ reflector
        // (hv_update_fiq(), above) uses the per-CPU synthetic EVENT(2/3) bridge; it no
        // longer pushes onto this queue or injects a timer via list register. Mu's
        // pre-ExitBootServices path uses the separate reserved AIC software lines.
        // This drain is therefore a permanent no-op in that mode; left in place rather than
        // #ifndef'd out to minimize the diff and because it is harmless (an always-empty
        // pop loop). It stays fully live (and load-bearing) when
        // ENABLE_NATIVE_AIC_PASSTHROUGH is off, i.e. the original vGIC-distributor mode.
        //
        while (hv_vgic3_get_free_lr() != -1) {
            virq_t pending;
            if (!virq_queue_pop(&PERCPU(timer_queue), &pending))
                break;
            hv_vgic3_inject_irq(pending.vintid, pending.priority, pending.active, pending.pending,
                                pending.hw_status, pending.hw_irq);
        }
        //
        // windows-native-aic: sgi_queue still has a producer -- the pre-existing,
        // vestigial ICC_SGI1R_EL1 trap-and-emulate below (case SYSREG_ISS(ICC_SGI1R_EL1))
        // pushes onto it regardless of ENABLE_NATIVE_AIC_PASSTHROUGH. Whether this drain
        // point is still reachable to service it depends on the same maintenance-interrupt
        // routing question raised above; hv_exc_fiq()'s Fast-IPI-arrival handling also
        // drains it independently (see there), so this is not the only retry point.
        //
        while (hv_vgic3_get_free_lr() != -1) {
            virq_t pending;
            if (!hv_sgi_queue_pop(&pending))
                break;
            hv_vgic3_inject_irq(pending.vintid, pending.priority, pending.active, pending.pending,
                                pending.hw_status, pending.hw_irq);
        }
        while (hv_vgic3_get_free_lr() != -1) {
            virq_t pending;
            if (!virq_queue_pop(&PERCPU(irq_queue), &pending))
                break;
            hv_vgic3_inject_irq(pending.vintid, pending.priority, pending.active, pending.pending,
                                pending.hw_status, pending.hw_irq);
        }
        return;
    }

    /*
     * Everything below this point is guest-facing: list registers and the vGIC
     * distributor are indexed by guest INTID, not by AIC line.  Translate the
     * physical line once here.  This is the identity unless an alias covers it,
     * so every platform without one is byte-for-byte unchanged; see
     * hv_aic_alias.h for why J813's MTP line needs one.
     */
    u32 guest_irq = hv_aic_alias_to_published(irq);

    if (type == AIC_EVENT_TYPE_HW && !hv_vgic3_spi_enabled(guest_irq)) {
        aic_set_mask(irq, true);
        return;
    }

    /*
     * T8142 delivers through the software CPU interface, not through a list
     * register.  The guest's ICC_* accesses are trapped and emulated (see the
     * hv_gic_cpuif block above), so it never reads the hardware virtual CPU
     * interface and an LR would simply never be consumed.
     *
     * Marking the INTID pending is the whole handoff.  This runs on whichever
     * CPU the AIC chose; hv_gic_cpuif_set_pending() routes SPIs to the CPU
     * named in GICD_IROUTER<n>, and reading EVENT above already acknowledged
     * and auto-masked the physical source -- the guest's EOIR trap is what
     * unmasks it again.
     */
    if (hv_soft_gic_cpuif()) {
        /*
         * One line per core the first time a real device interrupt makes it to
         * EL2.  Without it, "the AIC never presented it" and "EL2 never took
         * it" are indistinguishable from outside -- both leave the line
         * unmasked and asserted, which is the state that cost a boot cycle to
         * tell apart by hand.  One-shot, because this is a hot vector.
         */
        if (!gic_cpuif_aic_logged[smp_id()]) {
            gic_cpuif_aic_logged[smp_id()] = true;
            printf("HV: soft GIC cpuif: AIC line %u -> INTID %u at EL2 on CPU %d "
                   "(hcr 0x%lx)\n",
                   irq, guest_irq, (int)smp_id(), mrs(HCR_EL2));
        }
        hv_gic_cpuif_set_pending(guest_irq);
        return;
    }

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    if (hv_native_aic_windows_active() && !hv_native_aic_windows_ready()) {
        virq_t pending = {
            .vintid = guest_irq,
            .priority = hv_vgic3_get_priority(guest_irq),
            .active = false,
            .pending = true,
            .hw_status = false,
            .hw_irq = 0,
        };
        virq_queue_push(&PERCPU(irq_queue), &pending);
        if ((ctx->regs[18] == 0 || !PERCPU(carrier_stack_ready)) &&
            !PERCPU(carrier_stack_defer_logged)) {
            /* Trace the physical line: this records a hardware event. */
            hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_DEFER, irq, ctx->regs[18]);
            PERCPU(carrier_stack_defer_logged) = true;
        }
    } else
#endif
        if (hv_vgic3_get_free_lr() != -1) {
        hv_vgic3_inject_irq(guest_irq,                        // vintid
                            hv_vgic3_get_priority(guest_irq), // priority
                            false,                            // active
                            true,                             // pending
                            false,                            // hw_status
                            0                                 // hw_irq
        );
    } else {
        virq_t pending = {
            .vintid = guest_irq,
            .priority = hv_vgic3_get_priority(guest_irq),
            .active = false,
            .pending = true,
            .hw_status = false,
            .hw_irq = 0,
        };
        virq_queue_push(&PERCPU(irq_queue), &pending);
    }
#else
    /* The 'I' breadcrumb is now emitted at function entry, for every build. */
    hv_get_context(ctx); /* the exit was recorded at entry, above */
    hv_exc_entry();
    hv_exc_proxy(ctx, START_EXCEPTION_LOWER, EXC_IRQ, NULL);
    hv_exc_exit(ctx);
    hv_wdt_breadcrumb('i');
#endif
}

void hv_exc_fiq(struct exc_info *ctx)
{
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    hv_native_aic_exception_entry();
#endif
    bool tick = false;

    hv_guest_diag_note_fiq();
    hv_windows_trial_watch();
    hv_maybe_exit();

    /*
     * L2 VM active under FEAT_NV2: check L1's multiplexed EL2 timer, L2's EL1
     * timers, and pending L1 SGIs/IRQs BEFORE touching Aura's host tick.
     */
    if (hv_nv2_cpu_in_vm()) {
        if (hv_fast_ipi() && !hv_rendezvous_requested() &&
            (mrs(SYS_IMP_APL_IPI_SR_EL1) & IPI_SR_PENDING)) {
            msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
            sysop("isb");
            hv_el2_cause(HV_EL2_IRQ);
        }
        bool maint_handled = false;
        bool maint_exit = hv_nv2_child_check_maint_fiq(&maint_handled);
        if (maint_exit || hv_nv2_child_check_timers_fiq() || hv_nv2_l1_has_pending_irq()) {
            hv_nv2_child_exit_async(NULL, 1);
            hv_update_fiq(NULL);
            /* If Aura's restored host tick is not due and no rendezvous/switch, return to L1. */
            if (!hv_mask_pending_tick()) {
                if (!hv_rendezvous_requested() && hv_want_cpu == -1 && !(mrs(ISR_EL1) & 0x40))
                    return;
            } else {
                tick = true;
                hv_el2_cause(HV_EL2_TICK);
            }
        } else if (maint_handled && !hv_mask_pending_tick() && !hv_rendezvous_requested() &&
                   hv_want_cpu == -1 && !(mrs(ISR_EL1) & 0x40)) {
            return;
        }
    }

    if (!tick && hv_mask_pending_tick()) {
        tick = true;
        hv_el2_cause(HV_EL2_TICK);
    }

    /*
     * On non-NV2 unlocked-CYC_OVRD SoCs (M1-M3), trap guest WFI lazily while
     * Modern Standby is prepared so every core enters WFI_MODE(3) retention in
     * hv_guest_idle_wait(), then restore native zero-trap WFI on resume.
     */
    if (tick && cpu_features->apple_sysregs_unlocked && !hv_soc_caps_get()->require_wfi_wfe_trap &&
        !hv_nv2_cpu_armed()) {
        u64 hcr = mrs(HCR_EL2);
        bool want_twi = hv_sleep_is_prepared();
        if (want_twi && !(hcr & HCR_TWI))
            hv_write_hcr(hcr | HCR_TWI);
        else if (!want_twi && (hcr & HCR_TWI))
            hv_write_hcr(hcr & ~HCR_TWI);
    }

    int interruptible_cpu = hv_pinned_cpu;
    if (interruptible_cpu == -1)
        interruptible_cpu = hv_tick_owner(); /* the boot CPU unless --windows-tick-cpu moved it */

    /*
     * Recover a guest-origin Fast-IPI tag even when its physical IPI latch was
     * already acknowledged by a racing FIQ.  Every FIQ is a safe owner-CPU
     * recovery point; the second exchange below closes the arrival window
     * around the physical acknowledge.
     */
    bool guest_ipi_taken = hv_guest_ipi_take_tag();
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    if (guest_ipi_taken)
        HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_IPI_FIQ, PERCPU(ipi_pending), 1);
    /*
     * The target FIQ is the only guaranteed EL2 entry for this Fast-IPI.
     * Post the native virtual-IRQ doorbell immediately after consuming a
     * post-CONFIG guest tag; an AP can mask FIQs as soon as it returns to
     * KiInitializeKernel, so deferring the CPU-local HCR.VI update to a later
     * timer/exception entry can strand an otherwise DELIVERABLE transaction.
     * hv_update_fiq() below remains the level-maintenance path and will keep
     * the same doorbell asserted until EVENT begins the transaction.
     */
    if (guest_ipi_taken && hv_native_aic_windows_ready())
        hv_native_aic_doorbell_sync();
    if (tick)
        hv_guest_ipi_retry_tick();
#endif

    /*
     * The fast path below is the second half of the same hole 575ca6c9 closed in
     * hv_exc_sync(): it returns straight to the guest without hv_exc_entry(), so
     * this CPU stays marked in-guest no matter how many FIQs it retires here.
     * It is worse than the sync one in two ways -- it emits no breadcrumb, and
     * it re-arms with hv_secondary_tick_interval, which is a full second under
     * ECV, so a CPU that hides here has no self-collection fallback at all.
     *
     * When a rendezvous is outstanding, do not take it: fall through to the slow
     * path, which is the existing, well-understood collection path and leaves an
     * 'F' in the trail.  That is deliberately preferred over bolting an
     * entry/exit pair on here -- it adds no new code path, avoids running
     * hv_update_fiq() twice, and the extra work is only ever paid while another
     * CPU is already stopped waiting for us.  Cost when idle: one acquire load.
     */
    /*
     * Fast-path GICv3 SGI Fast-IPI delivery on secondary CPUs without taking the
     * global big hypervisor lock: acknowledge the physical IPI edge, synchronize
     * with isb, then re-verify no rendezvous or hv_want_cpu arrived concurrently.
     */
    if (smp_id() != interruptible_cpu &&
        (hv_gic_cpuif_active() || hv_native_aic_windows_ready()) &&
        cpu_features->fast_ipi && hv_want_cpu == -1 && !hv_rendezvous_requested()) {
        if (mrs(SYS_IMP_APL_IPI_SR_EL1) & IPI_SR_PENDING) {
            msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
            sysop("isb");
            hv_el2_cause(HV_EL2_IRQ);
        }
    }

    if (smp_id() != interruptible_cpu && !(mrs(ISR_EL1) & 0x40) && hv_want_cpu == -1 &&
        !hv_rendezvous_requested()) {
        // Non-interruptible CPU and it was just a timer tick / GIC SGI (or spurious), so just update FIQs
        hv_get_context(ctx);
        hv_fatal_note_trap(HV_FATAL_TRAP_FIQ_FAST, ctx->esr, ctx->elr, ctx->spsr, ctx->far);
        hv_windows_trial_note_trap(ctx->esr, ctx->elr, ctx->far, ctx->spsr);
        hv_update_fiq(ctx);
        /* G6-S: one bounded band of a flip in flight, unlocked (two loads when there is none). */
        hv_scanout_work(HV_SCANOUT_FAST_ROWS);
        if (tick) {
            hv_arm_tick(true);
            hv_nv2_child_sync_tick();
        }
        return;
    }

    // Slow (single threaded) path
    hv_wdt_breadcrumb('F');
    hv_get_context(ctx);
    hv_fatal_note_trap(HV_FATAL_TRAP_FIQ, ctx->esr, ctx->elr, ctx->spsr, ctx->far);
    hv_windows_trial_note_trap(ctx->esr, ctx->elr, ctx->far, ctx->spsr);
    hv_windows_update_carrier_readiness(ctx);
    hv_exc_entry();

    // Only poll for HV events in the interruptible CPU
    if (tick) {
        if (smp_id() == interruptible_cpu) {
            hv_tick(ctx);
            hv_arm_tick(false);
        } else {
            hv_arm_tick(true);
        }
        hv_nv2_child_sync_tick();
    }

    if (mrs(CNTV_CTL_EL0) == (CNTx_CTL_ISTATUS | CNTx_CTL_ENABLE)) {
        msr(CNTV_CTL_EL0, CNTx_CTL_ISTATUS | CNTx_CTL_IMASK | CNTx_CTL_ENABLE);
        hv_exc_proxy(ctx, START_HV, HV_VTIMER, NULL);
    }

    //
    // windows-native-aic PMU-FIQ design decision (item 4, docs/windows-native-aic.md
    // "PMU / Fast-IPI FIQ handling"): fail-closed, unchanged from before this patch.
    // The physical PMU FIQ source is masked here (IACT + IMODE cleared) exactly as it
    // always was, and PERCPU(pmc_pending) is only ever exposed to the guest via the
    // pre-existing trapped MSR read of SYS_IMP_APL_PMCR0 (hv_handle_msr_unlocked(),
    // case SYSREG_ISS(SYS_IMP_APL_PMCR0)) -- nothing wakes the guest up to look at it;
    // there is no vGIC-injection or AIC-software-IRQ path for it either before or
    // after this patch. This is deliberate: the task scope for this transform is the
    // timer only, and inventing a new PMU-interrupt reflection here was explicitly out
    // of scope. Note cpu_regs.h:461 also defines PMCR0_IMODE_AIC (route the PMU
    // interrupt through AIC as an ordinary IRQ instead of FIQ) as an existing hardware
    // option nothing in this codebase currently requests -- switching the guest-PMU
    // emulation (hv_handle_msr_unlocked(), case SYSREG_ISS(SYS_PMCR_EL0)) to request
    // that mode instead of PMCR0_IMODE_FIQ could let PMU interrupts bypass EL2 entirely
    // under this patch's HCR_EL2.IMO=0, the same way ordinary peripheral IRQs do; flagged
    // as a future open question, not implemented here (unvalidated against whatever a
    // guest PMU driver expects).
    //
    if (cpu_features->apple_sysregs_unlocked) {
        u64 reg = mrs(SYS_IMP_APL_PMCR0);
        if ((reg & (PMCR0_IMODE_MASK | PMCR0_IACT)) == (PMCR0_IMODE_FIQ | PMCR0_IACT)) {
#ifdef DEBUG_PMU_IRQ
            printf("[FIQ] PMC IRQ, masking and delivering to the guest\n");
#endif
            reg_clr(SYS_IMP_APL_PMCR0, PMCR0_IACT | PMCR0_IMODE_MASK);
            PERCPU(pmc_pending) = true;
        }

        reg = mrs(SYS_IMP_APL_UPMCR0);
        if (FIELD_GET(UPMCR0_IMODE_T8020, reg) == UPMCR0_IMODE_FIQ &&
            (mrs(SYS_IMP_APL_UPMSR) & UPMSR_IACT)) {
            printf("[FIQ] UPMC IRQ, masking");
            reg_clr(SYS_IMP_APL_UPMCR0, UPMCR0_IMODE_T8020);
            hv_exc_proxy(ctx, START_EXCEPTION_LOWER, EXC_FIQ, NULL);
        }
    }

    /*
     * Apple's Fast IPI is FIQ-class and shared with m1n1's own rendezvous
     * mechanism. Guest IPI_RR writes are therefore trapped, tagged, and
     * relayed as physical Fast IPIs. The target acknowledges the physical
     * edge here, but that edge is only transport: after CONFIG handoff the
     * guest tag becomes a transactional synthetic AIC IPI EVENT driven by
     * HCR.VI. EVENT accept marks it INFLIGHT; the HAL's later IPI_SR write at
     * controller EOI commits it. A local-tick retry can re-emit an uncommitted
     * EVENT without consuming a newer DELIVERABLE generation.
     */
    u64 ipi_status = hv_fast_ipi() ? mrs(SYS_IMP_APL_IPI_SR_EL1) : 0;
    /*
     * T8152 without Fast IPI has no physical edge: every FIQ (the 1 kHz tick
     * included) is the delivery point, so drain the queues unconditionally.
     */
    if ((ipi_status & IPI_SR_PENDING) || (chip_id == T8152 && !hv_fast_ipi())) {
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
        HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_IPI_FIQ, ipi_status, PERCPU(ipi_queued));
#endif
        /*
         * Acknowledge the physical edge before consuming the guest tag.  If a
         * sender publishes a new tag while this FIQ is in flight, it either
         * re-raises IPI_SR after this acknowledge or is consumed by the
         * exchange below.  The previous consume-then-ack order could clear a
         * newly-arrived edge while stranding its tag forever.
         */
        if (ipi_status & IPI_SR_PENDING) {
            msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
            sysop("isb");
        }
#ifdef ENABLE_VGIC_MODULE
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
        if (!hv_native_aic_windows_active()) {
#endif
            while (hv_vgic3_get_free_lr() != -1) { // another CPU sent an IPI, check the sgi_queue
                virq_t pending;
                if (!hv_sgi_queue_pop(&pending))
                    break;
                hv_vgic3_inject_irq(pending.vintid, pending.priority, pending.active,
                                    pending.pending, pending.hw_status, pending.hw_irq);
            }
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
        }
#endif
#endif
        hv_guest_ipi_take_tag();
    }

    hv_maybe_switch_cpu(ctx, START_HV, HV_CPU_SWITCH, NULL);

    // Handles guest timers
    hv_exc_exit(ctx);
    hv_wdt_breadcrumb('f');
}

void hv_exc_serr(struct exc_info *ctx)
{
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    hv_native_aic_exception_entry();
#endif
    if (hv_nv2_cpu_in_vm()) {
        hv_nv2_child_exit_async(NULL, 3);
        hv_update_fiq(NULL);
        return;
    }
    hv_wdt_breadcrumb('E');
    HV_GUEST_DIAG_INC(serror);
    /*
     * T8152 (i0 session 2): keep the exit before this one; the note below overwrites it, and
     * it is what says whether the SError was pending when EL2 last returned to the guest.
     */
    struct hv_fatal_trap prev;
    hv_fatal_trap_snapshot(&prev);
    hv_get_context(ctx);
    hv_fatal_note_trap(HV_FATAL_TRAP_SERROR, ctx->esr, ctx->elr, ctx->spsr, ctx->far);
    hv_windows_trial_note_trap(ctx->esr, ctx->elr, ctx->far, ctx->spsr);
    hv_exc_entry();
    /*
     * G5b C-3: the console never waits for the host, except for this report: up to 2 s in all
     * for the device to take it (under bhl, as the proxy forward below has always been), so it
     * reaches the host ahead of the forward when the Mac is reading; after that it drops too.
     */
    if (chip_id == T8152) {
        iodev_console_must_deliver(2000);
        printf("HV: fatal: guest SError on cpu %d: host tick on cpu %d, boot CPU %d\n", smp_id(),
               hv_tick_owner(), boot_cpu_idx);
    }
    /* Standalone T8103 has no USB proxy host to answer hv_exc_proxy(). Acknowledge
     * transient non-recursive L2C access faults (e.g. unpowered MMIO probes during
     * Mu/Windows bringup) and reboot cleanly if an SError storm persists. */
    if (hv_standalone_mu_active() && chip_id == T8103 && cpu_features->apple_sysregs_unlocked) {
        static u32 standalone_serr_count;
        u64 sts = mrs(SYS_IMP_APL_L2C_ERR_STS);
        u64 adr = mrs(SYS_IMP_APL_L2C_ERR_ADR);
        u64 inf = mrs(SYS_IMP_APL_L2C_ERR_INF);
        msr(SYS_IMP_APL_L2C_ERR_STS, sts);
        sysop("dsb sy");
        sysop("isb");
        if ((sts & L2C_ERR_STS_ACCESS_FAULT) && !(sts & L2C_ERR_STS_RECURSIVE_FAULT) &&
            standalone_serr_count < 16) {
            standalone_serr_count++;
            printf("HV: standalone T8103 cleared transient SError #%u on cpu%d (ELR=0x%lx STS=0x%lx ADR=0x%lx INF=0x%lx)\n",
                   standalone_serr_count, smp_id(), ctx->elr, sts, adr, inf);
            hv_exc_exit(ctx);
            hv_wdt_breadcrumb('e');
            return;
        }
        hv_fb_shadow_ctl(HV_FB_SHADOW_CTL_PAUSE);
        fb_set_active(true);
        printf("\nHV: FATAL standalone T8103 SError #%u on cpu%d\n",
               standalone_serr_count, smp_id());
        printf("HV:   ELR=0x%lx ESR=0x%lx FAR=0x%lx SPSR=0x%lx\n",
               ctx->elr, ctx->esr, ctx->far, ctx->spsr);
        printf("HV:   L2C_ERR_STS=0x%lx ADR=0x%lx INF=0x%lx\n",
               sts, adr, inf);
        iodev_console_flush();
        hv_safe_reset("unrecoverable standalone guest SError");
    }
    /* Before the proxy: the host ends the session on a guest SError and reads nothing else. */
    hv_windows_guest_serror_report(ctx->regs, ctx->sp, ctx->esr, ctx->elr, ctx->spsr, ctx->far,
                                   ctx->afsr1, &prev, mrs(PAR_EL1));
    if (chip_id == T8152)
        iodev_console_must_deliver(0);
    hv_exc_proxy(ctx, START_EXCEPTION_LOWER, EXC_SERROR, NULL);
    hv_exc_exit(ctx);
    hv_wdt_breadcrumb('e');
}
