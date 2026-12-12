/* SPDX-License-Identifier: MIT */
/*
 * Internal shared declarations for the split Windows hypervisor exception
 * handlers: hv_exc.c, hv_exc_gic.c, hv_exc_undef.c, and hv_exc_sysreg.c.
 */

#ifndef HV_EXC_INTERNAL_H
#define HV_EXC_INTERNAL_H

#include "hv.h"
#include "adt.h"
#include "aic.h"
#include "aic_regs.h"
#include "assert.h"
#include "cpu_regs.h"
#include "exception.h"
#include "guest_diag.h"
#include "hv_aic_alias.h"
#include "hv_el2_acct.h"
#include "hv_fatal.h"
#include "hv_gic_cpuif.h"
#include "hv_platform.h"
#include "hv_usb.h"
#include "hv_vdev_spi.h"
#include "hv_input.h"
#include "hv_scanout.h"
#include "hv_vgic.h"
#include "mtp_handoff.h"
#include "smp.h"
#include "string.h"
#include "uart.h"
#include "uartproxy.h"
#include "utils.h"
#include "windows_n1.h"

#define TIME_ACCOUNTING
//
// m1n1_windows change: when the vGIC is running in the guest - timer interrupts by virtue of coming
// from the generic timer are still going to come as FIQs to EL2 - we'll need to divert those to the
// guest as *IRQs* (to prevent Windows from crashing as it treats FIQs as errors).
//
extern bool vgic_inited;
extern spinlock_t bhl;

#define PERCPU(x)      pcpu[mrs(TPIDR_EL2)].x
#define PERCPU_N(x, y) pcpu[x].y


/*
 * Guest Fast-IPI transport state.  DELIVERABLE is also used by the legacy
 * vGIC path, so these common state bits must remain available when native AIC
 * passthrough is compiled out.
 *
 * Under native AIC, the physical Fast-IPI latch is only a wake edge; it is
 * not proof that Windows reached KiIpiServiceRoutine. EVENT accept moves a
 * generation to INFLIGHT, and the HAL's controller EOI writes IPI_SR_EL1 to
 * commit it. DELIVERABLE may coexist with INFLIGHT when a newer send arrives.
 */
#define HV_GUEST_IPI_DELIVERABLE      BIT(0)
#define HV_GUEST_IPI_INFLIGHT         BIT(1)
#define HV_GUEST_IPI_RETRY_ARMED      BIT(2)
#define HV_GUEST_IPI_GENERATION       GENMASK(9, 3)
#define HV_GUEST_IPI_INFLIGHT_CARRIER BIT(10)
#define HV_GUEST_IPI_EVENT_TOKEN      GENMASK(10, 3)
#define HV_GUEST_IPI_RETRY_COUNT      GENMASK(14, 11)
#define HV_GUEST_IPI_START_TIME       GENMASK(30, 15)
#define HV_GUEST_IPI_QUEUED_CARRIER   BIT(31)
#define HV_GUEST_IPI_OUTSTANDING      (HV_GUEST_IPI_DELIVERABLE | HV_GUEST_IPI_INFLIGHT)
#define HV_GUEST_IPI_RETRY_COUNT_MAX  MASK(4)
#define HV_GUEST_IPI_CLOCK_SHIFT      18
#define HV_GUEST_IPI_CLOCK_MASK       MASK(16)

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
//
/*
 * windows-native-aic timer reflector state.
 *
 * These two ranges are Mu-only compatibility lines.  Before ExitBootServices,
 * Mu's AppleAic driver receives timer ticks through AIC_SW_SET on one reserved
 * line per local CNTP/CNTV source.  The lines are also cleared during phase
 * transitions and stale EVENT reads so that a Mu token cannot escape into the
 * Windows HAL.
 *
 * They are deliberately NOT the Windows-ready timer transport.  Once Windows
 * owns AIC2, hv_update_fiq() keeps FMO set, masks the physical timer FIQ, and
 * raises a per-CPU HCR.IMO|HCR.VI doorbell.  The AIC EVENT hook then supplies
 * the processor-local source value 2 (CNTP) or 3 (CNTV).  Windows-ready code
 * does not call aic_set_sw() and does not depend on an AIC2 target register.
 *
 * A J414s live AIC2 target/SW_SET sweep did not produce a usable per-CPU
 * mapping: the target nibble is opaque routing metadata, not an OS CPU selector.
 * Do not add aic_set_affinity() or guessed AIC2 target programming here without
 * new hardware evidence.  Keep the ranges because Mu and the transition
 * cleanup still need stable, implementation-private line numbers.
 */
//
/*
 * Slots per bank are a guest ABI, not this build's CPU count.  Mu's AppleAicDxe
 * reserves AIC_TIMER_REFLECT_CPU_SLOTS = 24 per bank (AppleAicLib.h): it unmasks
 * [N - 48, N - 24) for CNTP and [N - 24, N) for CNTV and classifies its EVENT reads
 * by the same ranges (its comment: keep in sync with MAX_CPUS).  This tree's
 * MAX_CPUS is 32 (since 1a0e3685, M3 Ultra), so sizing the block by MAX_CPUS moved
 * every line down by 8 per bank: CPU 6's CNTP tick landed on N - 58, a line Mu
 * never unmasks, and its CNTV tick on N - 26, inside Mu's CNTP range.  Keep the two
 * sides on one number.
 */
#define HV_TIMER_REFLECT_SLOTS         24
#define HV_TIMER_SWIRQ_BASE            (aic->nr_irq - (2 * HV_TIMER_REFLECT_SLOTS))
#define HV_TIMER_SWIRQ_COUNT           (2 * HV_TIMER_REFLECT_SLOTS)
#define HV_TIMER_P_SWIRQ(cpu)          (HV_TIMER_SWIRQ_BASE + (cpu))
#define HV_TIMER_V_SWIRQ(cpu)          (HV_TIMER_SWIRQ_BASE + HV_TIMER_REFLECT_SLOTS + (cpu))
#define HV_TIMER_REFLECT_CALL_MAGIC    0x4e54414943ULL /* "NTAIC" */
#define HV_SYSREG_ASSIST_CALL_MAGIC    0x4e54535247ULL /* "NTSRG" */
#define HV_TIMER_REFLECT_CALL_REPOST_P 0x100
#define HV_TIMER_REFLECT_CALL_REPOST_V 0x101
/*
 * The AIC3 handover.  AIC2 announces "Windows owns the controller now" by
 * writing CONFIG |= ENABLE, which hv_aic.c watches for; AIC3 has no global
 * CONFIG register at all, so the HAL extension says so explicitly instead.
 */
#define HV_TIMER_REFLECT_CALL_CONTROLLER_READY 0x102
/*
 * Step reporting from the HAL extension, step code in x2.
 *
 * Its gNtasiTrace[] can only be read by walking the loaded-module list to find
 * the image, and that list does not exist during HAL init phase 0 -- exactly
 * where a failure to register lands.  Measured on J813: a boot that bugchecked
 * 0x5C there reported the extension "is not loaded", which was the reader
 * failing on an empty list rather than a fact about the extension.  This needs
 * no symbols and works at any stage.
 */
#define HV_TIMER_REFLECT_CALL_PROGRESS         0x103
#define NTASI_STEP_LOCAL_UNIT_READY            35
#define HV_TIMER_REFLECT_REPOST_STALE          0
#define HV_TIMER_REFLECT_REPOSTED              1
#define HV_TIMER_REFLECT_REPOST_ALREADY_UNREAD 2
#define HV_TIMER_REFLECT_READY_IGNORED         0
#define HV_TIMER_REFLECT_READY_ACCEPTED        1
#define HV_TIMER_REFLECT_READY_ALREADY         2
#define HV_TIMER_CTL_ENABLE                    BIT(0)
#define HV_TIMER_CTL_IMASK                     BIT(1)
/*
 * Timer IDs published by the Windows GTDT.  T8142 uses its emulated GICv3
 * compatibility numbers (17/18) matching T8142FamilyPkg.dsc.inc; native-AIC
 * CSRT targets (T6020/J414s, T6031/J516c) publish the architected Arm GIC
 * PPIs (30/27) matching HalExtAppleInterruptController's
 * NTASI_GIC_GTDT_VIRTUAL_LINE == 27.
 */
#define HV_GIC_TIMER_P_INTID hv_gic_timer_p_intid()
#define HV_GIC_TIMER_V_INTID hv_gic_timer_v_intid()

/*
 * Windows ARM64 uses KPCR+0x24d8 (KPRCB.PanicStackBase) for synchronous
 * kernel exceptions and KPCR+0x24e0 (KPRCB.InterruptStackBase) in
 * KxSwitchStackAndPlayInterrupt. During AP startup TPIDR_EL1 becomes non-zero
 * before both stacks are guaranteed writable. Treating TPIDR_EL1 alone as
 * proof that the AP can receive a carrier SGI lets Windows take an exception
 * or interrupt on an uninitialised stack; the resulting nested trap corrupts
 * the PRCB and is later reported as CRITICAL_STRUCTURE_CORRUPTION (0x109).
 *
 * Keep this offset next to the carrier workaround rather than pretending it
 * is architectural.  The checks are read-only and fail closed: both ends of
 * the space consumed by KiKernelStackException must translate writable before
 * m1n1 observes x18 or drains an SGI to the AP.
 */
#define HV_WINDOWS_PANIC_STACK_SLOT_OFFSET     0x24d8
#define HV_WINDOWS_INTERRUPT_STACK_SLOT_OFFSET 0x24e0
#define HV_WINDOWS_PANIC_STACK_RESERVE         0x700
#endif

struct hv_pcpu_data {
    u32 ipi_queued;
    u32 ipi_pending;
    u32 pmc_pending;
    u64 pmc_irq_mode;
    u64 exc_entry_pmcr0_cnt;
    u64 mdscr;
    u64 guest_pmuserenr;
#ifdef ENABLE_VGIC_MODULE
    /* ICC_PMR_EL1 has no hardware backing on Apple cores. */
    u64 vgic_pmr;
    virq_queue_t irq_queue;
    virq_queue_t sgi_queue;
    virq_queue_t timer_queue;
    /* One pending bit per architectural SGI INTID (0..15). */
    u32 sgi_queued_mask;
    u32 sgi_coalesced;
#endif
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    //
    // windows-native-aic timer-FIQ reflector state, one instance per physical timer
    // source (P = CNTP, the non-secure EL1 physical timer; V = CNTV, the virtual
    // timer), per CPU. Only ever read/written by the owning core's own EL2 code (in
    // hv_update_fiq(), called from that core's own FIQ/sync/SError exit paths), same
    // as ipi_pending/pmc_pending above, so plain (non-atomic) read-modify-write is
    // sufficient -- there is no cross-core writer.
    //
    // *_fiq_count is a monotonic reflection-generation counter.  It increments
    // only when EL2 first observes and masks a source while no reflection is
    // pending; repeated observations of the same asserted timer condition are
    // intentionally coalesced and are not counted as separate guest events.
    // It is diagnostic state, not a delivered tick count.
    //
    // *_reflection_pending is true from the moment EL2 masks a new source until
    // the guest's timer-write completion edge.  EVENT consumption clears only
    // *_event_unread; it does not re-enable the physical source.  This keeps a
    // still-asserted timer from retrapping FIQ before Windows has programmed its
    // next deadline.  In Mu phase the same state gates redundant AIC_SW_SET;
    // Windows-ready phase uses the synthetic EVENT bridge instead.
    //
    u64 timer_p_fiq_count;
    u64 timer_v_fiq_count;
    bool timer_p_reflection_pending;
    bool timer_v_reflection_pending;
    bool timer_p_event_unread;
    bool timer_v_event_unread;
    bool native_doorbell_posted;
    bool carrier_timer_ready;
    bool carrier_stack_defer_logged;
    bool carrier_stack_ready;
    bool carrier_vi_logged;
    bool carrier_irq_active;
    /*
     * Set once this CPU has completed a full carrier IAR->EOI cycle.
     * That proves VBAR, KPCR, stack switching and PMR discipline all work.
     * After it, the exception-stack gate must not veto delivery: Windows
     * parks PanicStackBase/InterruptStackBase at 0 while a dispatch is in
     * flight -- which is exactly when an AP self-requests its software
     * interrupt via ICC_SGI1R_EL1. Re-checking the slots then deadlocks the
     * AP forever: NT will not restore them until the interrupt it is waiting
     * for is delivered. Observed on J414s CPU 4 (first Avalanche core),
     * 2026-07-27. This closes a carrier-progress hole; it is distinct from
     * the later NT scheduler 0xA caused by an invalid HAL LocalUnitId.
     */
    bool carrier_delivery_proven;
    u32 carrier_active_intid;
    u32 carrier_iar_count;
    u32 carrier_eoi_count;
    /*
     * Monotonic, read-only diagnostic counters for the guest Fast-IPI path.
     * Keep these at the tail so the established offsets of ipi_queued,
     * ipi_pending, native_doorbell_posted and the carrier counters do not
     * change. The 0x800-byte aligned structure has exactly 16 tail bytes.
     */
    u32 guest_ipi_send_count;
    u32 guest_ipi_tag_take_count;
    u32 guest_ipi_event_emit_count;
    u32 guest_ipi_commit_count;
#endif
} ALIGNED(64);

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
static_assert(sizeof(struct hv_pcpu_data) == 0x800, "native-AIC pcpu debug ABI changed");
#endif


extern struct hv_pcpu_data pcpu[MAX_CPUS];
extern u64 hv_rendezvous_pending;

/*
 * GTDT NonSecurePL1TimerGSIV / VirtualTimerGSIV as published by
 * T8142FamilyPkg/AcpiTables/GTDT.aslc (PcdArmArchTimerIntrNum /
 * PcdArmArchTimerVirtIntrNum).  The numbers are arbitrary -- Apple has no GIC
 * and wires the timers to FIQ -- but they are what the guest connected its
 * clock ISR to, so they are what has to be acknowledged back to it.
 */
#define HV_VGIC_TIMER_P_INTID hv_gic_timer_p_intid()
#define HV_VGIC_TIMER_V_INTID hv_gic_timer_v_intid()


/*
 * Guest INTID space modelled by the software CPU interface: SGIs, PPIs and the
 * whole architectural SPI range, i.e. everything below the 1020..1023 special
 * block.  hv_aic_alias.c is what keeps physical AIC lines inside it.
 */
#define HV_GIC_MAX_INTID   1020
#define HV_GIC_INTID_WORDS ((HV_GIC_MAX_INTID + 31) / 32)


struct hv_gic_cpuif {
    u64 pmr;
    u64 bpr1;
    u64 igrpen0;
    u64 igrpen1;
    u64 ctlr;
    /*
     * Pending/active bitmaps, indexed by guest INTID.
     *
     * This was a single word covering the banked 0..31 range for as long as the
     * only producer was the architectural timer, whose GTDT GSIVs are both PPIs.
     * J813's built-in keyboard and trackpad are the first device that has to be
     * delivered through this interface, and their published GSIV is an SPI, so
     * an out-of-range INTID can no longer simply be refused.
     *
     * There is still no distributor model here, and none is needed: on this
     * machine the AIC *is* the distributor.  It owns masking and it decides
     * which CPU a line targets, handing the event to that CPU's EVENT register.
     * hv_exc_irq() therefore marks the INTID pending on exactly the interface
     * the hardware already selected.  What these arrays add is the ability to
     * represent that selection at all.
     */
    u32 pending[HV_GIC_INTID_WORDS];
    u32 active[HV_GIC_INTID_WORDS];
    /* Non-zero word summaries of pending[] and active[] (HV_GIC_INTID_WORDS == 32). */
    u32 pending_words;
    u32 active_words;
    /*
     * Firmware residue.  Mu's TimerDxe drives the virtual timer and leaves its
     * last deadline expired when it exits, so an already-asserted CNTx sits
     * there waiting the instant delivery becomes possible.  Handing that to the
     * guest as its first interrupt is worse than dropping it: the OS has
     * enabled its CPU interface but not yet connected the clock ISR, so nothing
     * acknowledges the INTID, it stays active forever, and every genuine tick
     * after it is blocked by that active bit.  That is exactly what happened --
     * one INTID 18 delivered the moment ICC_IGRPEN1_EL1 went to 1, then silence
     * and the same three-second HAL timeout.
     *
     * So the expired deadline inherited at that moment is recorded and refused
     * until the guest programs a different one.  Nothing is written to guest
     * state to achieve this; it is purely an observation about whose deadline
     * is being reported.
     */
    u64 stale_cval_p;
    u64 stale_cval_v;
    /*
     * Running priority: the priority of the interrupt currently being serviced,
     * or 0xff when idle.  Kept alongside pmr because both gate delivery.
     */
    u64 running;
    bool stale_p;
    bool stale_v;
    bool valid;
};


#define GIC_SPURIOUS_INTID 1023

#define HV_T8142_UNDEF_HVC_IMM  0x4d31
#define HV_T8142_UNDEF_HVC_INSN (0xd4000002U | (HV_T8142_UNDEF_HVC_IMM << 5))


#define HV_T8142_SITE_HVC_IMM_BASE  0x4e00
#define HV_T8142_SITE_HVC_INSN(idx) (0xd4000002U | ((HV_T8142_SITE_HVC_IMM_BASE + (u32)(idx)) << 5))


#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
/*
 * Locked Apple system registers cannot service the timer reflection path.
 * Use the architectural timer mask unless this CPU exposes the legacy bank.
 */
static inline bool vm_tmr_fiq_set(u64 bits)
{
    if (cpu_features->apple_sysregs_unlocked) {
        u64 v = mrs(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2);
        if ((v & bits) == bits)
            return false;
        msr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, v | bits);
        return true;
    }

    bool changed = false;
    if (bits & VM_TMR_FIQ_ENA_ENA_P) {
        u64 v = mrs(CNTP_CTL_EL02);
        if (v & CNTx_CTL_IMASK) {
            msr(CNTP_CTL_EL02, v & ~CNTx_CTL_IMASK);
            changed = true;
        }
    }
    if (bits & VM_TMR_FIQ_ENA_ENA_V) {
        u64 v = mrs(CNTV_CTL_EL02);
        if (v & CNTx_CTL_IMASK) {
            msr(CNTV_CTL_EL02, v & ~CNTx_CTL_IMASK);
            changed = true;
        }
    }
    return changed;
}

static inline bool vm_tmr_fiq_clr(u64 bits)
{
    if (cpu_features->apple_sysregs_unlocked) {
        u64 v = mrs(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2);
        if ((v & bits) == 0)
            return false;
        msr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, v & ~bits);
        return true;
    }

    bool changed = false;
    if (bits & VM_TMR_FIQ_ENA_ENA_P) {
        u64 v = mrs(CNTP_CTL_EL02);
        if (!(v & CNTx_CTL_IMASK)) {
            msr(CNTP_CTL_EL02, v | CNTx_CTL_IMASK);
            changed = true;
        }
    }
    if (bits & VM_TMR_FIQ_ENA_ENA_V) {
        u64 v = mrs(CNTV_CTL_EL02);
        if (!(v & CNTx_CTL_IMASK)) {
            msr(CNTV_CTL_EL02, v | CNTx_CTL_IMASK);
            changed = true;
        }
    }
    return changed;
}

static inline bool hv_timer_firing(u64 ctl)
{
    return (ctl & (CNTx_CTL_ISTATUS | CNTx_CTL_ENABLE)) == (CNTx_CTL_ISTATUS | CNTx_CTL_ENABLE);
}


extern u32 native_aic_last_progress[MAX_CPUS];
extern bool native_aic_local_unit_ready[MAX_CPUS];

void hv_native_aic_doorbell_sync(void);
bool hv_sgi_queue_push(int cpu, const virq_t *pending);
bool hv_guest_ipi_queue_pre_config_carrier(int cpu);
bool hv_guest_ipi_commit_delivery(void);
void hv_timer_reflect_guest_rearm(bool physical, bool control_write, u64 value,
                                  bool guest_cpu_ready);
u64 hv_timer_reflect_guest_repost(bool physical);
#endif

enum hv_carrier_queue {
    HV_CARRIER_QUEUE_NONE,
    HV_CARRIER_QUEUE_SGI,
    HV_CARRIER_QUEUE_TIMER,
    HV_CARRIER_QUEUE_IRQ,
};


/* Core exception helpers (hv_exc.c) */
void hv_el2_cause(u32 cause);
void hv_el2_site_cause(u32 insn);
enum hv_carrier_queue hv_carrier_select_pending(virq_t *selected);
u32 hv_carrier_do_iar1(void);
void hv_carrier_do_eoir1(u32 intid);
void hv_update_fiq(struct exc_info *ctx);

/* Emulated GICv3 CPU interface & vSPI routing (hv_exc_gic.c) */
extern struct hv_gic_cpuif gic_cpuif[MAX_CPUS];
extern bool gic_cpuif_aic_logged[MAX_CPUS];
extern u32 gic_cpuif_ack_count[MAX_CPUS];
extern u32 gic_cpuif_eoi_count[MAX_CPUS];
extern struct gicv3_cpuif t8152_cpuif[MAX_CPUS];

struct hv_t8152_cpuif_aux {
    u64 stale_cval_p;
    u64 stale_cval_v;
    bool stale_p;
    bool stale_v;
    bool brought_up;
    bool unknown_logged;
    /* Index 0 CNTP, 1 CNTV: the carrier, not the guest, set that timer's IMASK (gicv3_timer_gate). */
    bool timer_held[2];
    bool timer_disabled_logged[2];
};

extern struct hv_t8152_cpuif_aux t8152_cpuif_aux[MAX_CPUS];
extern u32 t8152_raise_by_intid[GICV3_CPUIF_NR_INTID];
extern u32 t8152_ack_by_intid[GICV3_CPUIF_NR_INTID];
extern u64 t8152_raise_count[MAX_CPUS];

int hv_gic_bitmap_first_set(const u32 *map);
void t8152_unowned_irq(u32 irq);
int hv_t8152_first_set(const u32 *map);
bool hv_gic_cpuif_active(void);
void hv_gic_cpuif_set_pending(u32 intid);
void hv_gic_cpuif_timer_pend(bool physical);
void hv_gic_cpuif_clear_pending(u32 intid);
void hv_gic_cpuif_send_sgi(u64 val);
void hv_gic_cpuif_sync_vi(void);
bool hv_t8152_gic(void);
void hv_t8152_gic_restore_ich_only(void);
void hv_t8152_gic_reset_for_el1(void);
void hv_t8152_gic_raise(u64 cpu, u32 intid);
int hv_t8152_gic_route_hw_spi(u32 intid);
void hv_t8152_gic_timer_update(bool physical);
bool hv_t8152_gic_timer_gate_eval(bool physical);
void hv_t8152_gic_timer_clear_held(bool physical);
bool hv_t8152_gic_timer_guest_write(bool physical, bool control_write);
u64 hv_t8152_gic_timer_guest_read(bool physical, bool control, u64 value);
bool hv_handle_t8152_gic_cpuif(u64 reg, bool is_read, u64 rt, u64 regs[32]);
bool hv_handle_native_aic_carrier_cpuif(u64 reg, bool is_read, u64 rt, u64 regs[32], bool probe);
bool hv_handle_t8142_gic_cpuif(u64 reg, bool is_read, u64 rt, u64 regs[32], bool probe);

/* Absent-register UNDEF trampoline & diagnostics (hv_exc_undef.c) */
#define HV_T8142_MAX_UNDEF_VECTORS 64

struct hv_t8142_undef_vec {
    u64 vttbr;    /* L1 VTTBR_EL2 for L2 VMs (0 for L1/bare-metal) */
    u64 va;       /* vbar + slot */
    u64 pa;       /* where the redirect was actually written */
    u32 orig;     /* instruction displaced there, if redirected */
    bool refused; /* examined and left alone; orig is not meaningful */
    u8 published_ticks; /* ticks verified at stable pa (skip steady-state IC IALLUIS) */
};

extern struct hv_t8142_undef_vec t8142_undef_vec[HV_T8142_MAX_UNDEF_VECTORS];
extern u32 t8142_undef_vec_count;
extern u64 el0_sync_pass_cpu[MAX_CPUS];
extern u64 el1_sync_pass_cpu[MAX_CPUS];
extern u64 wfi_trap_count[MAX_CPUS];
extern bool wfi_trap_logged;

const char *hv_absent_pmu_chip(void);
bool hv_handle_t8142_pmu_site(struct exc_info *ctx, u32 imm);
bool hv_handle_t8142_undef_trampoline(struct exc_info *ctx);

/* System registers, software PMUv3, and SMC/Aura calls (hv_exc_sysreg.c) */
bool hv_handle_software_pmu(u64 reg, bool is_read, u64 rt, u64 regs[32]);
bool hv_handle_msr_unlocked(struct exc_info *ctx, u64 iss);
bool hv_handle_aura_call(struct exc_info *ctx);
bool hv_handle_smc(struct exc_info *ctx);
bool hv_handle_msr(struct exc_info *ctx, u64 iss);

#endif /* HV_EXC_INTERNAL_H */
