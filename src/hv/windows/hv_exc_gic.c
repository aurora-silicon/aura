/* SPDX-License-Identifier: MIT */

#include "hv_exc_internal.h"
#include "hv_sdxc_t6050.h"

/*
 * Unified software GICv3 CPU interface carrier, backed by hv_gic_cpuif.{h,c}
 * (struct gicv3_cpuif t8152_cpuif[MAX_CPUS]) and per-CPU auxiliary carrier
 * state (t8152_cpuif_aux[MAX_CPUS]).
 *
 * Two carrier modes share this single state machine while keeping their
 * hardware/firmware policy hooks distinct:
 *  - Trap-all mode (hv_t8152_gic()): T8152 (J804), FEAT_NV2 nested EL2, and
 *    standalone winmu= soft-GIC (with cooperative AicHal handoff via
 *    hv_t8152_gic_release()). Runs with ICH_HCR_EL2 = En | TC | TALL0 | TALL1
 *    (0x1c01), ICH_VMCR_EL2.VENG1, and HCR_EL2.IMO | HCR_EL2.FMO once globally
 *    claimed (t8152_gic_owned). Drives timer PPIs via level-sensitive
 *    hv_t8152_gic_timer_update() and refreshes vEL2 via hv_nv2_l1_gic_refresh().
 *  - Non-trap-all mode (hv_soft_gic_cpuif() && !hv_t8152_gic()): T8132, T8142,
 *    T6050, T6051 bare-metal EL1. Reached via pre-rewritten HVC sites and
 *    trapped ICC_* accesses. Remains per-CPU active (c->valid && c->igrpen1),
 *    preserves the pre-brought_up native-AIC carrier fallback, holds SPIs
 *    routed to CPUs not yet brought up in gic_spi_held[], and drives timers
 *    via hv_timer_firing() / hv_gic_cpuif_timer_pend().
 */

static bool gic_cpuif_acked[MAX_CPUS];
bool gic_cpuif_aic_logged[MAX_CPUS];
u32 gic_cpuif_ack_count[MAX_CPUS];
u64 gic_cpuif_clocked;

/* A core that got a tick of the guest's clock since gic_cpuif_clocked was last cleared. */
static void hv_gic_cpuif_note_clock(u64 cpu, u32 intid)
{
    if (intid == HV_VGIC_TIMER_V_INTID &&
        !(__atomic_load_n(&gic_cpuif_clocked, __ATOMIC_RELAXED) & BIT(cpu)))
        __atomic_fetch_or(&gic_cpuif_clocked, BIT(cpu), __ATOMIC_RELAXED);
}
u32 gic_cpuif_eoi_count[MAX_CPUS];

/*
 * Per-CPU software GICv3 CPU interface state and auxiliary carrier metadata.
 */
struct gicv3_cpuif t8152_cpuif[MAX_CPUS];
struct hv_t8152_cpuif_aux t8152_cpuif_aux[MAX_CPUS];
#ifndef RELEASE
/*
 * 1 Hz report counters (hv_t8152_gic_report).  Owner-written except the
 * per-INTID arrays and raise counts, which an SGI sender updates for its
 * target: those use relaxed atomics.  Read by the reporter without a lock.
 */
u32 t8152_raise_by_intid[GICV3_CPUIF_NR_INTID];
u32 t8152_ack_by_intid[GICV3_CPUIF_NR_INTID];
u64 t8152_raise_count[MAX_CPUS];
#endif

/* Lowest INTID set in a CPU-interface bitmap, or -1. */
int hv_t8152_first_set(const u32 *map)
{
    for (u32 word = 0; word < GICV3_CPUIF_WORDS; word++) {
        u32 bits = __atomic_load_n(&map[word], __ATOMIC_RELAXED);
        if (bits)
            return (int)(word * 32 + __builtin_ctz(bits));
    }
    return -1;
}

static bool t8152_gic_claimed;
static bool t8152_gic_owned;
static bool t8152_gic_el1_reset_pending[MAX_CPUS];
static bool t8152_mu_icc_logged[MAX_CPUS];
#define HV_T8152_MASKED_HW_IRQ_MAX   4096u
#define HV_T8152_MASKED_HW_IRQ_WORDS (HV_T8152_MASKED_HW_IRQ_MAX / 32u)
static u32 t8152_masked_hw_irqs[HV_T8152_MASKED_HW_IRQ_WORDS];
static bool t8152_masked_hw_irqs_drained;

void hv_t8152_gic_record_masked_hw_irq(u32 irq)
{
    if (irq < HV_T8152_MASKED_HW_IRQ_MAX)
        __atomic_fetch_or(&t8152_masked_hw_irqs[irq / 32u], BIT(irq % 32u), __ATOMIC_SEQ_CST);
}

void hv_t8152_gic_clear_masked_hw_irq(u32 irq)
{
    if (irq >= HV_T8152_MASKED_HW_IRQ_MAX)
        return;
    u32 mask = BIT(irq % 32u);
    if (__atomic_load_n(&t8152_masked_hw_irqs[irq / 32u], __ATOMIC_ACQUIRE) & mask)
        __atomic_fetch_and(&t8152_masked_hw_irqs[irq / 32u], ~mask, __ATOMIC_SEQ_CST);
}

static bool hv_t8152_gic_take_masked_hw_irq(u32 irq)
{
    if (irq >= HV_T8152_MASKED_HW_IRQ_MAX)
        return false;
    u32 mask = BIT(irq % 32u);
    return (__atomic_fetch_and(&t8152_masked_hw_irqs[irq / 32u], ~mask, __ATOMIC_SEQ_CST) & mask) !=
           0;
}

/*
 * Mask an unenabled physical AIC line during trap-all mode and record it for
 * unmasking on AicHal handoff (needed on S4 resume where connected drivers do
 * not re-run IoConnectInterruptEx).
 *
 * Mask first, then record with SEQ_CST ordering, then re-check whether handoff
 * has already drained t8152_masked_hw_irqs[]: if release finished draining
 * before our record landed, atomically claim the bit back and unmask the line
 * so it cannot be left permanently masked.
 */
void hv_t8152_gic_mask_and_record_hw_irq(u32 irq)
{
    aic_set_mask(irq, true);
    if (irq >= HV_T8152_MASKED_HW_IRQ_MAX)
        return;
    hv_t8152_gic_record_masked_hw_irq(irq);
    if (!hv_t8152_gic_owned() &&
        __atomic_load_n(&t8152_masked_hw_irqs_drained, __ATOMIC_SEQ_CST) &&
        hv_t8152_gic_take_masked_hw_irq(irq))
        aic_set_mask(irq, false);
}

#define HV_T8152_ICH_HCR_TRAPALL 0x1c01 /* ICH_HCR_EL2 En | TC | TALL0 | TALL1 (IHI 0069) */
#define HV_T8152_ICH_VMCR_VENG1  BIT(1)

bool hv_t8152_gic(void)
{
    const struct hv_soc_caps *caps = hv_soc_caps_get();
    return caps->soft_gic_trapall || (caps->supports_nv2 && hv_windows_soft_gic_trapall_enabled());
}

/*
 * Another CPU won the claim but has not published t8152_gic_owned yet: wait
 * for it, so that no CPU ever falls back to a Mu-phase (ICH_HCR_EL2 0) or
 * T8142 startup-carrier (0x1001) setup once the GIC is claimed.  The window is
 * a few instructions long; no WFE (B6).
 */
static void hv_t8152_gic_wait_owned(void)
{
    /* A cooperative AicHal release can also end the claim while an AP waits. */
    while (__atomic_load_n(&t8152_gic_claimed, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&t8152_gic_owned, __ATOMIC_ACQUIRE))
        ;
}

bool hv_t8152_gic_owned(void)
{
    return hv_t8152_gic() && __atomic_load_n(&t8152_gic_owned, __ATOMIC_ACQUIRE);
}

static u8 hv_t8152_gic_priority(void *opaque, u32 intid)
{
    /* The guest's own GICR/GICD_IPRIORITYR value for that PE's bank. */
    return hv_vgic3_get_priority_cpu((int)(uintptr_t)opaque, intid);
}

/* The measured trap-all configuration on this CPU. */
static void hv_t8152_gic_route_cpu(void)
{
    msr(ICH_VMCR_EL2, HV_T8152_ICH_VMCR_VENG1);
    msr(ICH_HCR_EL2, HV_T8152_ICH_HCR_TRAPALL);
    sysop("isb");
    u64 hcr = mrs(HCR_EL2);
    u64 want = (hcr | HCR_IMO | HCR_FMO) & ~HCR_VF;
    if (want != hcr)
        hv_write_hcr(want);
}

void hv_t8152_gic_restore_ich_only(void)
{
    if (!hv_t8152_gic_owned())
        return;
    msr(ICH_VMCR_EL2, HV_T8152_ICH_VMCR_VENG1);
    msr(ICH_HCR_EL2, HV_T8152_ICH_HCR_TRAPALL);
}

void hv_t8152_gic_reset_for_el1(void)
{
    u64 cpu = smp_id();
    if (cpu < MAX_CPUS) {
        if (t8152_cpuif_aux[cpu].timer_held[0]) {
            t8152_cpuif_aux[cpu].timer_held[0] = false;
            reg_clr(CNTP_CTL_EL02, CNTx_CTL_IMASK);
        }
        if (t8152_cpuif_aux[cpu].timer_held[1]) {
            t8152_cpuif_aux[cpu].timer_held[1] = false;
            reg_clr(CNTV_CTL_EL02, CNTx_CTL_IMASK);
        }
    }
    if (!hv_t8152_gic_owned()) {
        msr(ICH_HCR_EL2, 0);
        u64 hcr = mrs(HCR_EL2);
        u64 want = hcr & ~(HCR_IMO | HCR_VI | HCR_VF);
        if (want != hcr)
            hv_write_hcr(want);
        sysop("isb");
        if (cpu < MAX_CPUS)
            __atomic_store_n(&t8152_gic_el1_reset_pending[cpu], false, __ATOMIC_RELEASE);
    }
}

void hv_t8152_gic_drain_el1_reset(void)
{
    u64 cpu = smp_id();

    if (cpu >= MAX_CPUS ||
        !__atomic_load_n(&t8152_gic_el1_reset_pending[cpu], __ATOMIC_ACQUIRE))
        return;
    hv_t8152_gic_reset_for_el1();
}

/*
 * ARM GICv3 (IHI 0069): SPI active state lives in the shared distributor, so
 * any PE writing ICC_DIR_EL1, ICC_EOIR1_EL1 (EOImode=0), or deactivating a
 * hardware-mapped ICH_LR may deactivate an SPI originally acknowledged on a
 * different PE (standard under Hyper-V / FEAT_NV2 vCPU routing).
 */
static bool hv_t8152_gic_deactivate_spi_global(u32 intid)
{
    if (intid < 32 || intid >= GICV3_CPUIF_NR_INTID)
        return false;
    bool was_active = false;
    u16 nframes = hv_vgic3_num_cpus();
    for (u16 frame = 0; frame < nframes; frame++) {
        int i = hv_vgic3_cpu_for_frame(frame);
        if (i < 0 || i >= MAX_CPUS)
            continue;
        if (gicv3_cpuif_deactivate(&t8152_cpuif[i], intid))
            was_active = true;
        gicv3_cpuif_clear_pending(&t8152_cpuif[i], intid);
    }
    if (was_active) {
        if (hv_aic_alias_is_owned(intid) && hv_vgic3_spi_enabled(intid)) {
            aic_set_mask(hv_aic_alias_to_physical(intid), false);
            hv_t6050_pcie_msi_set_mask(intid, false);
        }
    }
    return was_active;
}

bool hv_t8152_gic_deactivate_hw(u32 intid)
{
    u64 cpu = smp_id();
    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS)
        return false;
    if (intid >= 32)
        return hv_t8152_gic_deactivate_spi_global(intid);
    return gicv3_cpuif_deactivate(&t8152_cpuif[cpu], intid);
}

bool hv_t8152_gic_ppi_enabled_pub(u64 cpu, u32 intid)
{
    return intid < 32 && (hv_vgic3_redist_enabled0((int)cpu) & BIT(intid)) != 0;
}

bool hv_t8152_gic_ppi_active_pub(u64 cpu, u32 intid)
{
    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS || intid >= 32)
        return false;
    return gicv3_cpuif_is_active(&t8152_cpuif[cpu], intid);
}

void hv_t8152_gic_set_ppi_level(u32 intid, bool asserted)
{
    u64 cpu = smp_id();
    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS || intid >= 32)
        return;
    if (asserted && hv_t8152_gic_ppi_enabled_pub(cpu, intid))
        gicv3_cpuif_set_pending(&t8152_cpuif[cpu], intid);
    else
        gicv3_cpuif_clear_pending(&t8152_cpuif[cpu], intid);
}

bool hv_t8152_gic_has_deliverable(void)
{
    u64 cpu = smp_id();
    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS)
        return false;
    return gicv3_cpuif_deliverable(&t8152_cpuif[cpu], hv_t8152_gic_priority,
                                   (void *)(uintptr_t)cpu) >= 0;
}

void hv_t8152_gic_timer_guest_write_pub(bool physical, bool control_write)
{
    (void)hv_t8152_gic_timer_guest_write(physical, control_write);
    if (cpu_features->apple_sysregs_unlocked) {
        if (physical)
            vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_P);
        else
            vm_tmr_fiq_set(VM_TMR_FIQ_ENA_ENA_V);
        sysop("isb");
    }
}

u64 hv_t8152_gic_timer_guest_read_pub(bool physical, bool control, u64 value)
{
    return hv_t8152_gic_timer_guest_read(physical, control, value);
}

void hv_t8152_gic_claim(const char *why)
{
    bool expected = false;

    if (!hv_t8152_gic() || __atomic_load_n(&t8152_gic_owned, __ATOMIC_ACQUIRE))
        return;
    if (!__atomic_compare_exchange_n(&t8152_gic_claimed, &expected, true, false, __ATOMIC_ACQ_REL,
                                     __ATOMIC_ACQUIRE)) {
        hv_t8152_gic_wait_owned();
        return;
    }

    /* Only the boot vCPU runs the guest before this point; the others are parked. */
    for (u32 cpu = 0; cpu < MAX_CPUS; cpu++)
        gicv3_cpuif_reset(&t8152_cpuif[cpu]);
    memset(t8152_cpuif_aux, 0, sizeof(t8152_cpuif_aux));
    memset(t8152_gic_el1_reset_pending, 0, sizeof(t8152_gic_el1_reset_pending));
    memset(t8152_masked_hw_irqs, 0, sizeof(t8152_masked_hw_irqs));
    __atomic_store_n(&t8152_masked_hw_irqs_drained, false, __ATOMIC_RELEASE);
    __atomic_store_n(&t8152_gic_owned, true, __ATOMIC_RELEASE);
    hv_t8152_gic_route_cpu();
    printf("HV: T8152: guest OS owns the emulated GICv3 (%s) on CPU %d; ICC_* trapped "
           "(ICH_HCR_EL2 0x%x), delivery by HCR_EL2.VI\n",
           why, (int)smp_id(), HV_T8152_ICH_HCR_TRAPALL);
}

/*
 * Cooperative handoff from bare-metal EL1 trap-all software GICv3 back to
 * native AicHal (standalone winmu= on M1-M4 Pro/Max/A18 Pro when installed
 * Windows loads HalExtAppleInterruptController.dll).  Only called when
 * !soft_gic_trapall && !hv_windows_nested_el2_enabled().
 *
 * Pre-publish phase (before windows_aic_enabled = true): retire trap-all
 * ownership, migrate pending SGIs, fold pending/active owned SPIs into
 * t8152_masked_hw_irqs[], wipe t8152_cpuif, and reset the calling CPU.
 * Remote AP kicks and physical AIC unmasks are deferred to
 * hv_t8152_gic_release_post_publish() so no woken AP or newly-unmasked IRQ
 * can observe t8152_gic_owned == false && windows_aic_enabled == false.
 */
void hv_t8152_gic_release(void)
{
    u16 nframes = hv_vgic3_num_cpus();

    __atomic_store_n(&t8152_gic_owned, false, __ATOMIC_SEQ_CST);

    for (u16 frame = 0; frame < nframes; frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS)
            continue;
        if (__atomic_load_n(&t8152_cpuif[cpu].pending[0], __ATOMIC_ACQUIRE) & 0xffffu) {
            PERCPU_N(cpu, ipi_pending) |= HV_GUEST_IPI_DELIVERABLE | HV_GUEST_IPI_QUEUED_CARRIER;
        }
        for (u32 word = 1; word < GICV3_CPUIF_WORDS; word++) {
            u32 bits = __atomic_load_n(&t8152_cpuif[cpu].pending[word], __ATOMIC_SEQ_CST) |
                       __atomic_load_n(&t8152_cpuif[cpu].active[word], __ATOMIC_ACQUIRE);
            while (bits) {
                u32 intid = word * 32u + (u32)__builtin_ctz(bits);
                bits &= bits - 1;
                if (hv_aic_alias_is_owned(intid) && hv_vgic3_spi_enabled(intid))
                    hv_t8152_gic_record_masked_hw_irq(hv_aic_alias_to_physical(intid));
            }
        }
    }
    /* Claim initialized every slot, including CPUs without a live frame.
     * Reset would mark them valid again and allow the software interface
     * to clear a native VI. Only the owning CPU can release timer_held. */
    memset(t8152_cpuif, 0, sizeof(t8152_cpuif));
    for (u32 cpu = 0; cpu < MAX_CPUS; cpu++) {
        struct hv_t8152_cpuif_aux *aux = &t8152_cpuif_aux[cpu];
        __atomic_store_n(&aux->brought_up, false, __ATOMIC_SEQ_CST);
        aux->stale_p = aux->stale_v = false;
        aux->stale_cval_p = aux->stale_cval_v = 0;
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    hv_windows_disable_soft_gic_trapall();
    __atomic_store_n(&t8152_gic_claimed, false, __ATOMIC_RELEASE);
    hv_t8152_gic_reset_for_el1();
}

/*
 * Post-publish phase of cooperative trap-all release, called from
 * hv_native_aic_windows_controller_ready() AFTER windows_aic_enabled = true
 * and hv_timer_reflect_enable().  Now online APs waking from hv_kick_cpu()
 * and physical AIC lines unmasked below always enter the Windows-ready
 * native-AIC path rather than the pre-ready startup-carrier branch.
 */
void hv_t8152_gic_release_post_publish(void)
{
    u32 self = (u32)smp_id();

    for (u32 cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu == self)
            continue;
        __atomic_store_n(&t8152_gic_el1_reset_pending[cpu], true, __ATOMIC_RELEASE);
        if (__atomic_load_n(&hv_started_cpus[cpu], __ATOMIC_ACQUIRE))
            hv_kick_cpu(cpu);
    }

    /* Publish drained before exchanging the bitmap so any concurrent AP in
     * hv_t8152_gic_mask_and_record_hw_irq() whose record lands after our
     * exchange observes drained == true (SEQ_CST Dekker pair) and unmasks. */
    __atomic_store_n(&t8152_masked_hw_irqs_drained, true, __ATOMIC_SEQ_CST);

    /* Unmask physical AIC IRQs that fired and were auto-masked while the guest
     * was in the pre-AicHal trap-all window (and were not explicitly masked by
     * guest AIC MASK_SET writes, e.g. AicHal InitializeIoUnit on cold boot). */
    for (u32 word = 0; word < HV_T8152_MASKED_HW_IRQ_WORDS; word++) {
        u32 bits = __atomic_exchange_n(&t8152_masked_hw_irqs[word], 0u, __ATOMIC_SEQ_CST);
        while (bits) {
            u32 irq = word * 32u + (u32)__builtin_ctz(bits);
            bits &= bits - 1;
            aic_set_mask(irq, false);
        }
    }
}

bool hv_t8152_gic_enter_cpu(bool os_phase)
{
    if (!hv_t8152_gic())
        return false;
    if (os_phase)
        hv_t8152_gic_claim("Mu ExitBootServices");
    hv_t8152_gic_wait_owned();
    if (!hv_t8152_gic_owned())
        return false;
    hv_t8152_gic_route_cpu();
    return true;
}

/* PSCI CPU_ON of a guest CPU: its CPU interface starts from reset, its pending SGIs stay. */
void hv_t8152_gic_cpu_start(void)
{
    u64 cpu = smp_id();

    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS)
        return;
    gicv3_cpuif_power_on(&t8152_cpuif[cpu]);
    t8152_cpuif_aux[cpu].brought_up = false;
    t8152_cpuif_aux[cpu].stale_p = false;
    t8152_cpuif_aux[cpu].stale_v = false;
    t8152_cpuif_aux[cpu].timer_held[0] = false;
    t8152_cpuif_aux[cpu].timer_held[1] = false;
}

/* The highest INTID this CPU has acknowledged and not completed (a device's before an IPI's). */
int hv_gic_cpuif_active_intid(void)
{
    u64 cpu = smp_id();

    if (cpu < MAX_CPUS)
        for (int intid = GICV3_CPUIF_NR_INTID - 1; intid >= 0; intid--)
            if (gicv3_cpuif_is_active(&t8152_cpuif[cpu], (u32)intid))
                return intid;
    return -1;
}

/*
 * True once the guest drives the emulated software GICv3 CPU interface on this
 * core: globally from claim in trap-all mode, or per-CPU once ICC_IGRPEN1_EL1
 * is enabled in non-trap-all mode.
 */
bool hv_gic_cpuif_active(void)
{
    if (hv_t8152_gic())
        return hv_t8152_gic_owned();

    if (!hv_soft_gic_cpuif())
        return false;

    u64 cpu = smp_id();
    if (cpu >= MAX_CPUS)
        return false;

    struct gicv3_cpuif *c = &t8152_cpuif[cpu];
    return c->valid && c->igrpen1;
}

/*
 * Drive HCR_EL2.VI (and routing bits) from the software GICv3 CPU interface.
 *
 * Trap-all forces HCR_IMO | HCR_FMO and clears HCR_VF.
 * Non-trap-all asserts HCR_IMO only while c->valid && c->igrpen1 != 0 and
 * never touches HCR_FMO or HCR_VF.
 */
void hv_gic_cpuif_sync_vi(void)
{
    u64 cpu = smp_id();
    if (cpu >= MAX_CPUS)
        return;

    bool trapall = hv_t8152_gic();
    if (trapall) {
        if (!hv_t8152_gic_owned())
            return;
    } else if (!hv_soft_gic_cpuif() || !t8152_cpuif[cpu].valid) {
        return;
    }

    struct gicv3_cpuif *c = &t8152_cpuif[cpu];
    u64 hcr = mrs(HCR_EL2);
    int selected = gicv3_cpuif_deliverable(c, hv_t8152_gic_priority, (void *)(uintptr_t)cpu);
    u64 want;
    if (trapall)
        want = (hcr | HCR_IMO | HCR_FMO) & ~HCR_VF;
    else
        want = c->igrpen1 ? (hcr | HCR_IMO) : hcr;
    want = selected >= 0 ? (want | HCR_VI) : (want & ~HCR_VI);
    if (want == hcr)
        return;

    if ((want & HCR_VI) && !t8152_cpuif_aux[cpu].vi_logged) {
        t8152_cpuif_aux[cpu].vi_logged = true;
        printf("HV: %s: raising virtual IRQ %d on CPU %d at guest pc 0x%lx spsr 0x%lx "
               "pmr 0x%x prio 0x%x\n",
               hv_soc_caps_get()->name, selected, (int)cpu, mrs(ELR_EL2), mrs(SPSR_EL2), c->pmr,
               hv_t8152_gic_priority((void *)(uintptr_t)cpu, (u32)selected));
    }
    hv_write_hcr(want);
}

/* Mark INTID pending on CPU's interface; count a not-pending -> pending edge for the report. */
void hv_t8152_gic_raise(u64 cpu, u32 intid)
{
    if (intid >= GICV3_CPUIF_NR_INTID)
        return;
#ifndef RELEASE
    if (!gicv3_cpuif_is_pending(&t8152_cpuif[cpu], intid)) {
        __atomic_fetch_add(&t8152_raise_by_intid[intid], 1, __ATOMIC_RELAXED);
        __atomic_fetch_add(&t8152_raise_count[cpu], 1, __ATOMIC_RELAXED);
    }
#endif
    gicv3_cpuif_set_pending(&t8152_cpuif[cpu], intid);
}

#define HV_GIC_IROUTER_IRM      BIT(31)
#define HV_GIC_IROUTER_AFF_MASK 0x000000ff00ffffffULL

/*
 * The CPU of `candidates` (bit i: CPU i, whose MPIDR is mpidr[i]) that a GICD_IROUTER<n> value
 * names: IRM=1 prefers `self`, an affinity match selects the matching PE, and an unmatched route
 * falls back to the boot CPU (if a candidate) or `self`.
 */
static int hv_gic_spi_route_match(u64 route, u64 self, const u64 *mpidr, u64 candidates)
{
    int fallback =
        (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS && (candidates & BIT(boot_cpu_idx)))
            ? boot_cpu_idx
            : (int)self;
    if (route & HV_GIC_IROUTER_IRM) {
        if (self < MAX_CPUS && (candidates & BIT(self)))
            return (int)self;
        return fallback;
    }
    u64 want = route & HV_GIC_IROUTER_AFF_MASK;
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if ((candidates & BIT(cpu)) && (mpidr[cpu] & HV_GIC_IROUTER_AFF_MASK) == want)
            return cpu;
    }
    return fallback;
}

/*
 * Choose the target CPU for an SPI given a snapshot of GICD_IROUTER<n>.
 * AIC2/3 have no per-line CPU affinity register (aic_set_affinity() is AIC1
 * only), so a hardware SPI can reach EL2 on any core.  Only online CPUs are
 * candidates.
 */
static int hv_gic_spi_target_for_route(u64 route, u64 self)
{
    u64 mpidr[MAX_CPUS] = {0};
    u64 candidates = 0;

    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS)
            continue;
        if ((u64)cpu != self && cpu != boot_cpu_idx && !smp_is_alive(cpu))
            continue;
        mpidr[cpu] = smp_get_mpidr(cpu);
        candidates |= BIT(cpu);
    }
    return hv_gic_spi_route_match(route, self, mpidr, candidates);
}

bool hv_t8152_gic_set_pending_checked(u32 intid)
{
    u64 self = smp_id();

    if (!hv_t8152_gic_owned() || self >= MAX_CPUS)
        return false;
    if (intid >= 32) {
        u64 route = hv_vgic3_spi_route(intid);
        int target = hv_gic_spi_target_for_route(route, self);
        for (int tries = 0; tries < 2; tries++) {
            hv_t8152_gic_raise((u64)target, intid);
            /* Dekker pair with GICD_ICENABLER / GICD_IROUTER / release SEQ_CST updates. */
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            if (!__atomic_load_n(&t8152_gic_owned, __ATOMIC_SEQ_CST)) {
                gicv3_cpuif_clear_pending(&t8152_cpuif[target], intid);
                return false;
            }
            if (!hv_vgic3_spi_enabled(intid)) {
                gicv3_cpuif_clear_pending(&t8152_cpuif[target], intid);
                if (hv_aic_alias_is_owned(intid))
                    aic_set_mask(hv_aic_alias_to_physical(intid), true);
                if ((u64)target == self)
                    hv_gic_cpuif_sync_vi();
                else
                    hv_kick_cpu(target);
                return true;
            }
            u64 route2 = hv_vgic3_spi_route(intid);
            if (route2 == route)
                break;
            int next = hv_gic_spi_target_for_route(route2, self);
            route = route2;
            if (next == target)
                break;
            bool taken = gicv3_cpuif_take_pending(&t8152_cpuif[target], intid);
            if ((u64)target != self)
                hv_kick_cpu(target);
            if (!taken)
                return true;
            target = next;
        }
        if ((u64)target != self)
            hv_kick_cpu(target);
        else
            hv_gic_cpuif_sync_vi();
        return true;
    }
    hv_t8152_gic_raise(self, intid);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (!__atomic_load_n(&t8152_gic_owned, __ATOMIC_SEQ_CST)) {
        gicv3_cpuif_clear_pending(&t8152_cpuif[self], intid);
        return false;
    }
    hv_gic_cpuif_sync_vi();
    return true;
}

static void hv_t8152_gic_set_pending(u32 intid)
{
    (void)hv_t8152_gic_set_pending_checked(intid);
}

/*
 * SPIs whose GICD_IROUTER<n> names a CPU that has not enabled its interface yet
 * (non-trap-all mode).  A GIC keeps such an interrupt pending in the distributor
 * until that CPU is there (Arm IHI 0069).  Giving it to a running CPU instead
 * hands Windows a vector it connected on another processor, bug check 0x12.
 */
static u32 gic_spi_held[GICV3_CPUIF_WORDS];

static bool hv_gic_spi_unhold(u32 intid)
{
    u32 bit = (u32)BIT(intid % 32);

    return (__atomic_fetch_and(&gic_spi_held[intid / 32], ~bit, __ATOMIC_SEQ_CST) & bit) != 0;
}

/* The CPU to pend an SPI on under this route, or -1 while the one it names is not up. */
static int hv_gic_spi_target(u64 route, int self)
{
    u64 mpidr[MAX_CPUS] = {0};
    u64 present = 0;

    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS)
            continue;
        mpidr[cpu] = smp_get_mpidr(cpu);
        present |= BIT(cpu);
    }

    /* A route that names no CPU of this machine keeps going to the boot CPU. */
    int cpu = hv_gic_spi_route_match(route, self, mpidr, present);
    if (!__atomic_load_n(&t8152_cpuif_aux[cpu].brought_up, __ATOMIC_SEQ_CST))
        return -1;
    /* The boot CPU never sets the spin-table alive flag (see hv_gic_cpuif_send_sgi). */
    return cpu == self || cpu == boot_cpu_idx || smp_is_alive(cpu) ? cpu : -1;
}

static void hv_gic_spi_notify(int cpu, int self)
{
    if (cpu == self)
        hv_gic_cpuif_sync_vi();
    else if (cpu >= 0)
        hv_kick_cpu(cpu);
}

/*
 * Pend a hardware SPI on the CPU its route names, or hold it for that CPU.  The re-check pairs
 * with the SEQ_CST updates of GICD_ICENABLER, GICD_IROUTER and t8152_cpuif_aux[].brought_up:
 * whoever comes second sees the other and moves or withdraws the interrupt.
 */
static void hv_gic_spi_pend(u32 intid)
{
    int self = smp_id();

    while (true) {
        int target = hv_gic_spi_target(hv_vgic3_spi_route(intid), self);

        if (target >= 0)
            gicv3_cpuif_set_pending(&t8152_cpuif[target], intid);
        else
            __atomic_fetch_or(&gic_spi_held[intid / 32], (u32)BIT(intid % 32), __ATOMIC_SEQ_CST);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);

        bool enabled = hv_vgic3_spi_enabled(intid);
        if (enabled && hv_gic_spi_target(hv_vgic3_spi_route(intid), self) == target) {
            hv_gic_spi_notify(target, self);
            return;
        }

        bool taken = target >= 0 ? gicv3_cpuif_take_pending(&t8152_cpuif[target], intid)
                                 : hv_gic_spi_unhold(intid);
        hv_gic_spi_notify(target, self);
        if (!enabled && hv_aic_alias_is_owned(intid))
            aic_set_mask(hv_aic_alias_to_physical(intid), true);
        if (!enabled || !taken)
            return;
    }
}

/* This CPU has just enabled its interface: deliver what waited for it. */
static void hv_gic_spi_release_held(void)
{
    int self = smp_id();

    for (u32 word = 0; word < GICV3_CPUIF_WORDS; word++) {
        u32 bits = __atomic_load_n(&gic_spi_held[word], __ATOMIC_SEQ_CST);
        while (bits) {
            u32 intid = word * 32 + (u32)__builtin_ctz(bits);
            bits &= bits - 1;
            int target = hv_gic_spi_target(hv_vgic3_spi_route(intid), self);
            if (target < 0 || !hv_gic_spi_unhold(intid))
                continue;
            printf("HV: soft GIC cpuif: SPI %u waited for CPU %d\n", intid, target);
            hv_gic_spi_pend(intid);
        }
    }
}

void hv_gic_cpuif_set_pending(u32 intid)
{
    if (hv_t8152_gic()) {
        hv_t8152_gic_set_pending(intid);
        return;
    }

    u64 self = smp_id();
    if (!hv_soft_gic_cpuif() || self >= MAX_CPUS || intid >= GICV3_CPUIF_NR_INTID)
        return;

    if (intid >= 32) {
        hv_gic_spi_pend(intid);
        return;
    }

    struct gicv3_cpuif *c = &t8152_cpuif[self];
    if (!c->valid)
        return;

    /*
     * One line the first time a tick is held off by an unacknowledged
     * predecessor.  If this ever prints, the guest took an interrupt it never
     * completed and the clock has stopped for good.
     */
    if (gicv3_cpuif_is_active(c, intid) && !t8152_cpuif_aux[self].blocked_logged) {
        t8152_cpuif_aux[self].blocked_logged = true;
        printf("HV: %s: INTID %u still active on CPU %d; further ticks are "
               "blocked until the guest completes it\n",
               hv_soc_caps_get()->name, intid, (int)self);
    }

    gicv3_cpuif_set_pending(c, intid);
    hv_gic_cpuif_sync_vi();
}

/*
 * Withdraw any already-pending software copy of an SPI after GICD_ICENABLER
 * disables it.  Without this, an SPI latched on a target CPU while masked by
 * ICC_PMR_EL1 can still be acknowledged after the OS disables the line and
 * disconnects its per-CPU handler (Windows bugcheck 0x12).
 */
void hv_gic_spi_disable(u32 intid)
{
    u64 self = smp_id();

    if (intid < 32 || intid >= GICV3_CPUIF_NR_INTID || self >= MAX_CPUS)
        return;
    /* The enable bit is clear: look for the pending copy only after that (Dekker). */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);

    bool trapall = hv_t8152_gic();
    if (trapall ? !hv_t8152_gic_owned() : !hv_soft_gic_cpuif())
        return;

    if (!trapall)
        hv_gic_spi_unhold(intid);
    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS || (!trapall && !t8152_cpuif[cpu].valid))
            continue;
        if (!gicv3_cpuif_is_pending(&t8152_cpuif[cpu], intid))
            continue;
        if (!gicv3_cpuif_take_pending(&t8152_cpuif[cpu], intid))
            continue;
        if ((u64)cpu == self)
            hv_gic_cpuif_sync_vi();
        else if (cpu == boot_cpu_idx || smp_is_alive(cpu))
            hv_kick_cpu(cpu);
    }
}

/*
 * Migrate an already-pending (and inactive) hardware SPI when GICD_IROUTER<n>
 * moves its affinity to another CPU.
 */
void hv_gic_spi_reroute(u32 intid)
{
    u64 self = smp_id();

    if (intid < 32 || intid >= GICV3_CPUIF_NR_INTID || self >= MAX_CPUS ||
        !hv_vgic3_spi_enabled(intid))
        return;
    /* As in hv_gic_spi_disable(), after the route's store. */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);

    bool trapall = hv_t8152_gic();
    if (trapall ? !hv_t8152_gic_owned() : !hv_soft_gic_cpuif())
        return;

    int target = trapall ? hv_gic_spi_target_for_route(hv_vgic3_spi_route(intid), self)
                         : hv_gic_spi_target(hv_vgic3_spi_route(intid), (int)self);
    bool active = false;
    bool moved = trapall ? false : hv_gic_spi_unhold(intid);

    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS || (!trapall && !t8152_cpuif[cpu].valid))
            continue;
        if (gicv3_cpuif_is_active(&t8152_cpuif[cpu], intid))
            active = true;
    }
    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS || cpu == target || (!trapall && !t8152_cpuif[cpu].valid))
            continue;
        if (!gicv3_cpuif_is_pending(&t8152_cpuif[cpu], intid))
            continue;
        if (gicv3_cpuif_take_pending(&t8152_cpuif[cpu], intid))
            moved = true;
        if ((u64)cpu == self)
            hv_gic_cpuif_sync_vi();
        else if (cpu == boot_cpu_idx || smp_is_alive(cpu))
            hv_kick_cpu(cpu);
    }
    if (moved && !active && hv_vgic3_spi_enabled(intid))
        hv_gic_cpuif_set_pending(intid);
}

void hv_gic_cpuif_clear_pending(u32 intid)
{
    u64 self = smp_id();
    if (!hv_soft_gic_cpuif() || self >= MAX_CPUS || intid >= GICV3_CPUIF_NR_INTID)
        return;

    struct gicv3_cpuif *c = &t8152_cpuif[self];
    if (!c->valid)
        return;

    gicv3_cpuif_clear_pending(c, intid);
}

/*
 * ICC_SGI1R_EL1: decode the target list via gicv3_sgi1r_intid/targets(), mark
 * the SGI pending on every eligible target, and sync self or kick remote CPUs.
 */
void hv_gic_cpuif_send_sgi(u64 val)
{
    u32 intid = gicv3_sgi1r_intid(val);
    int self = smp_id();
    bool trapall = hv_t8152_gic();

    /* Use the same frame-to-physical-CPU map as the architectural SGI path.
     * A secondary count excludes the BSP and cannot bound sparse CPU IDs. */
    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS)
            continue;
        if (!gicv3_sgi1r_targets(val, smp_get_mpidr(cpu), cpu == self))
            continue;
        /*
         * smp_is_alive() means "came up through the spin table", which the boot
         * CPU never does -- its flag is always clear.  Testing it alone
         * therefore dropped every IPI aimed at the boot processor.
         */
        if (cpu != self && cpu != boot_cpu_idx && !smp_is_alive(cpu))
            continue;

        struct gicv3_cpuif *c = &t8152_cpuif[cpu];
        if (!trapall && !c->valid)
            continue;

        if (trapall)
            hv_t8152_gic_raise((u64)cpu, intid);
        else
            gicv3_cpuif_set_pending(c, intid);

        if (cpu == self)
            hv_gic_cpuif_sync_vi();
        else
            hv_kick_cpu(cpu);
    }
}

/* Whether the guest has that PPI on at its redistributor; also yes while that is not known. */
static bool hv_gic_cpuif_ppi_on(u64 cpu, u32 intid)
{
    u32 enabled = hv_vgic3_redist_enabled0((int)cpu); /* 0: not known */

    return intid < 32 && (enabled == 0 || (enabled & BIT(intid)) != 0);
}

/* Pend a timer PPI unless the deadline is the one inherited from firmware. */
static void hv_t8152_gic_timer_pend(bool physical, u32 intid)
{
    u64 cpu = smp_id();

    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS)
        return;

    bool *stale = physical ? &t8152_cpuif_aux[cpu].stale_p : &t8152_cpuif_aux[cpu].stale_v;
    if (*stale) {
        u64 armed = physical ? mrs(CNTP_CVAL_EL02) : mrs(CNTV_CVAL_EL02);
        u64 residue =
            physical ? t8152_cpuif_aux[cpu].stale_cval_p : t8152_cpuif_aux[cpu].stale_cval_v;
        if (armed == residue)
            return;
        *stale = false;
    }
    hv_t8152_gic_set_pending(intid);
}

/* The guest's GICR_ISENABLER0 bit for an SGI/PPI on this CPU's redistributor. */
static bool hv_t8152_gic_ppi_enabled(u64 cpu, u32 intid)
{
    return intid < 32 && (hv_vgic3_redist_enabled0((int)cpu) & BIT(intid)) != 0;
}

bool hv_t8152_gic_timer_gate_eval(bool physical)
{
    u64 cpu = smp_id();
    if (cpu >= MAX_CPUS)
        return false;
    unsigned int t = physical ? 0 : 1;
    u64 ctl = physical ? mrs(CNTP_CTL_EL02) : mrs(CNTV_CTL_EL02);
    bool *held = &t8152_cpuif_aux[cpu].timer_held[t];
    struct gicv3_timer_gate g = gicv3_timer_gate(ctl, *held);

    if (g.set_imask) {
        if (physical)
            reg_set(SYS_CNTP_CTL_EL02, CNTx_CTL_IMASK);
        else
            reg_set(SYS_CNTV_CTL_EL02, CNTx_CTL_IMASK);
        sysop("isb");
    } else if (g.clear_imask) {
        if (physical)
            reg_clr(SYS_CNTP_CTL_EL02, CNTx_CTL_IMASK);
        else
            reg_clr(SYS_CNTV_CTL_EL02, CNTx_CTL_IMASK);
        sysop("isb");
    }
    *held = g.held;
    return g.asserted;
}

void hv_t8152_gic_timer_clear_held(bool physical)
{
    u64 cpu = smp_id();
    if (cpu < MAX_CPUS)
        t8152_cpuif_aux[cpu].timer_held[physical ? 0 : 1] = false;
}

/*
 * Trap-all OS phase: drive timer PPI from the timer's real level-sensitive output.
 */
void hv_t8152_gic_timer_update(bool physical)
{
    u64 cpu = smp_id();

    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS)
        return;

    u32 intid = physical ? HV_VGIC_TIMER_P_INTID : HV_VGIC_TIMER_V_INTID;
    if (hv_nv2_cpu_in_vel2()) {
        u32 hyp_intid = physical ? 26 : 28;
        if (hv_nv2_cpu_has_vm_state() || hv_t8152_gic_ppi_enabled(cpu, hyp_intid))
            intid = hyp_intid;
    }

    unsigned int t = physical ? 0 : 1;
    u64 ctl = physical ? mrs(CNTP_CTL_EL02) : mrs(CNTV_CTL_EL02);
    bool asserted;

    if (cpu_features->apple_sysregs_unlocked) {
        /*
         * Cores with unlocked Apple per-timer FIQ gates (VM_TMR_FIQ_ENA_EL2)
         * can silence the physical wire without touching guest IMASK.
         */
        u64 bit = physical ? VM_TMR_FIQ_ENA_ENA_P : VM_TMR_FIQ_ENA_ENA_V;
        bool firing = hv_timer_firing(ctl);
        if (firing) {
            if (vm_tmr_fiq_clr(bit))
                sysop("isb");
        } else {
            if (vm_tmr_fiq_set(bit))
                sysop("isb");
        }
        asserted = firing && !(ctl & CNTx_CTL_IMASK);
    } else {
        bool *held = &t8152_cpuif_aux[cpu].timer_held[t];
        struct gicv3_timer_gate g = gicv3_timer_gate(ctl, *held);

        if (g.set_imask) {
            if (physical)
                reg_set(SYS_CNTP_CTL_EL02, CNTx_CTL_IMASK);
            else
                reg_set(SYS_CNTV_CTL_EL02, CNTx_CTL_IMASK);
            sysop("isb");
        } else if (g.clear_imask) {
            if (physical)
                reg_clr(SYS_CNTP_CTL_EL02, CNTx_CTL_IMASK);
            else
                reg_clr(SYS_CNTV_CTL_EL02, CNTx_CTL_IMASK);
            sysop("isb");
        }
        *held = g.held;
        asserted = g.asserted;
    }

    if (asserted) {
        if (hv_t8152_gic_ppi_enabled(cpu, intid)) {
            hv_t8152_gic_timer_pend(physical, intid);
            return;
        }
        if (!t8152_cpuif_aux[cpu].timer_disabled_logged[t]) {
            t8152_cpuif_aux[cpu].timer_disabled_logged[t] = true;
            printf("HV: T8152: timer INTID %u asserted on CPU %d while disabled at its "
                   "redistributor; not signalled until the guest enables it\n",
                   intid, (int)cpu);
        }
    }
    gicv3_cpuif_clear_pending(&t8152_cpuif[cpu], intid);
}

bool hv_t8152_gic_timer_guest_write(bool physical, bool control_write)
{
    u64 cpu = smp_id();

    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS)
        return false;
    if (control_write)
        t8152_cpuif_aux[cpu].timer_held[physical ? 0 : 1] = false;
    return true;
}

u64 hv_t8152_gic_timer_guest_read(bool physical, bool control, u64 value)
{
    u64 cpu = smp_id();

    if (control && (hv_t8152_gic_owned() || hv_nv2_cpu_in_vel2() || hv_nv2_was_disarmed()) &&
        cpu < MAX_CPUS && t8152_cpuif_aux[cpu].timer_held[physical ? 0 : 1])
        value &= ~(u64)CNTx_CTL_IMASK;
    return value;
}

/*
 * Pend an architectural timer, unless the deadline being reported is the one
 * inherited from firmware rather than one the guest asked for.
 */
void hv_gic_cpuif_timer_pend(bool physical)
{
    if (hv_t8152_gic()) {
        hv_t8152_gic_timer_pend(physical, physical ? HV_VGIC_TIMER_P_INTID : HV_VGIC_TIMER_V_INTID);
        return;
    }

    u64 cpu = smp_id();
    if (!hv_soft_gic_cpuif() || cpu >= MAX_CPUS || !t8152_cpuif[cpu].valid)
        return;

    struct hv_t8152_cpuif_aux *aux = &t8152_cpuif_aux[cpu];
    bool *stale = physical ? &aux->stale_p : &aux->stale_v;

    if (*stale) {
        u64 armed = physical ? mrs(CNTP_CVAL_EL02) : mrs(CNTV_CVAL_EL02);
        u64 residue = physical ? aux->stale_cval_p : aux->stale_cval_v;

        if (armed == residue)
            return;

        *stale = false;
    }

    /*
     * A PPI the guest has off at its redistributor is not delivered.  Windows never uses the
     * physical timer, so once this one is active nothing completes it, and it blocks every tick
     * after it.  The write that turns it on traps, and hv_update_fiq() asks again on that exit.
     */
    if (physical && !hv_gic_cpuif_ppi_on(cpu, HV_VGIC_TIMER_P_INTID))
        return;

    hv_gic_cpuif_set_pending(physical ? HV_VGIC_TIMER_P_INTID : HV_VGIC_TIMER_V_INTID);
}

/*
 * Whether @cval, what CNTP_CVAL_EL02 of @cpu holds, is still the one inherited from firmware, by
 * which hv_gic_cpuif_timer_pend() knows it.  A guest's own value ends that, as it does there: a
 * later one that happens to be the same is the guest's.  From a core that holds @cpu.
 */
bool hv_gic_cpuif_timer_inherited(int cpu, u64 cval)
{
    if (cpu < 0 || cpu >= MAX_CPUS)
        return false;

    struct hv_t8152_cpuif_aux *aux = &t8152_cpuif_aux[cpu];
    if (cval != aux->stale_cval_p)
        aux->stale_p = false;
    return aux->stale_p;
}

/*
 * Whether this core's guest still gets the interrupt of that timer, which has fired.  Not for
 * the deadline inherited from firmware, which hv_gic_cpuif_timer_pend() drops: a guest that
 * never programs the timer leaves it enabled and expired for good.  And not while the guest has
 * the timer's PPI off.
 */
bool hv_gic_cpuif_timer_reaches_guest(bool physical)
{
    u32 intid = physical ? HV_VGIC_TIMER_P_INTID : HV_VGIC_TIMER_V_INTID;
    u64 cpu = smp_id();

    if (cpu >= MAX_CPUS)
        return true;
    if (hv_t8152_gic()) {
        if (!hv_t8152_gic_owned())
            return true;
    } else if (!hv_soft_gic_cpuif() || !t8152_cpuif[cpu].valid) {
        return true;
    }

    const struct hv_t8152_cpuif_aux *aux = &t8152_cpuif_aux[cpu];
    bool stale = physical ? aux->stale_p : aux->stale_v;
    u64 residue = physical ? aux->stale_cval_p : aux->stale_cval_v;
    if (stale && (physical ? mrs(CNTP_CVAL_EL02) : mrs(CNTV_CVAL_EL02)) == residue)
        return false;
    return hv_gic_cpuif_ppi_on(cpu, intid);
}

/*
 * Shared ICC_* register emulation for both trap-all and non-trap-all software
 * GICv3 CPU interface modes.
 */
static bool hv_soft_gic_access_common(u64 cpu, u32 crn, u32 crm, u32 op2, u32 key, bool is_read,
                                      u64 rt, u64 regs[32], bool trapall)
{
    struct gicv3_cpuif *c = &t8152_cpuif[cpu];
    struct hv_t8152_cpuif_aux *aux = &t8152_cpuif_aux[cpu];
    struct gicv3_cpuif_effect fx;
    u64 value = is_read ? 0 : regs[rt];

    if (!gicv3_cpuif_access(c, hv_t8152_gic_priority, (void *)(uintptr_t)cpu, key, is_read, &value,
                            &fx)) {
        if (!trapall)
            return false;
        /* An ICC_* encoding outside the model (none is allocated in CRm 8-12 today): RAZ/WI. */
        if (!aux->unknown_logged) {
            aux->unknown_logged = true;
            printf("HV: T8152: ICC_* S3_0_C%u_C%u_%u %s on CPU %d is RAZ/WI\n", crn, crm, op2,
                   is_read ? "read" : "write", (int)cpu);
        }
        value = 0;
        fx.acknowledged = fx.deactivated = -1;
        fx.sgi1r = fx.igrpen1_enabled = false;
    }
    if (is_read)
        regs[rt] = value;

    /* Keep transition diagnostics and fallback gates coherent in non-trap-all mode. */
    if (!trapall && !is_read && key == GICV3_ICC_IGRPEN1)
        hv_vgic3_set_igrpen1(c->igrpen1 ? 1 : 0);

    if (fx.acknowledged >= 0) {
        gic_cpuif_ack_count[cpu]++;
        hv_gic_cpuif_note_clock(cpu, (u32)fx.acknowledged);
#ifndef RELEASE
        if (trapall && fx.acknowledged < GICV3_CPUIF_NR_INTID)
            __atomic_fetch_add(&t8152_ack_by_intid[fx.acknowledged], 1, __ATOMIC_RELAXED);
#endif
        if (!gic_cpuif_acked[cpu]) {
            gic_cpuif_acked[cpu] = true;
            printf("HV: %s: guest acknowledged emulated INTID %d on CPU %d from pc 0x%lx "
                   "spsr 0x%lx\n",
                   hv_soc_caps_get()->name, fx.acknowledged, (int)cpu, mrs(ELR_EL2), mrs(SPSR_EL2));
        }
    }

    if (fx.deactivated >= 0) {
        u32 intid = (u32)fx.deactivated;

        gic_cpuif_eoi_count[cpu]++;
        if (!aux->eoi_logged) {
            aux->eoi_logged = true;
            printf("HV: %s: guest completed emulated INTID %u on CPU %d\n", hv_soc_caps_get()->name,
                   intid, (int)cpu);
        }
        /*
         * A PPI's level comes from the timer; an SPI's level lives in the AIC,
         * whose EVENT read auto-masked the line, so completing it clears
         * software active/pending state globally and unmasks the line again
         * (only a line aura owns: hv_aic_alias_is_owned()).
         */
        if (intid >= 32) {
            u16 nframes = hv_vgic3_num_cpus();
            for (u16 frame = 0; frame < nframes; frame++) {
                int i = hv_vgic3_cpu_for_frame(frame);
                if (i < 0 || i >= MAX_CPUS)
                    continue;
                gicv3_cpuif_deactivate(&t8152_cpuif[i], intid);
                gicv3_cpuif_clear_pending(&t8152_cpuif[i], intid);
            }
            if (hv_aic_alias_is_owned(intid) && hv_vgic3_spi_enabled(intid)) {
                aic_set_mask(hv_aic_alias_to_physical(intid), false);
                hv_t6050_pcie_msi_set_mask(intid, false);
            }
        } else if (!trapall) {
            if (intid == HV_VGIC_TIMER_P_INTID && !hv_timer_firing(mrs(CNTP_CTL_EL02)))
                gicv3_cpuif_clear_pending(c, intid);
            else if (intid == HV_VGIC_TIMER_V_INTID && !hv_timer_firing(mrs(CNTV_CTL_EL02)))
                gicv3_cpuif_clear_pending(c, intid);
        }
    } else if (!is_read &&
               ((key == GICV3_ICC_DIR && c->eoimode) || (key == GICV3_ICC_EOIR1 && !c->eoimode))) {
        /* Cross-PE SPI deactivation (acknowledged on another PE). */
        u32 intid = (u32)(value & 0xffffff);
        if (intid >= 32 && hv_t8152_gic_deactivate_spi_global(intid))
            gic_cpuif_eoi_count[cpu]++;
    }

    if (fx.igrpen1_enabled && !__atomic_load_n(&aux->brought_up, __ATOMIC_ACQUIRE)) {
        if (trapall) {
            aux->brought_up = true;
            /*
             * Firmware residue: an expired Mu timer deadline must not become the
             * OS's first tick.  Device SPIs already pending stay pending: their
             * AIC lines are masked until the guest completes them.
             */
            gicv3_cpuif_clear_pending(c, HV_VGIC_TIMER_P_INTID);
            gicv3_cpuif_clear_pending(c, HV_VGIC_TIMER_V_INTID);
            if (hv_nv2_cpu_in_vel2()) {
                gicv3_cpuif_clear_pending(c, 26);
                gicv3_cpuif_clear_pending(c, 28);
            }
            u64 pctl = mrs(CNTP_CTL_EL02);
            u64 vctl = mrs(CNTV_CTL_EL02);
            aux->stale_p = (pctl & CNTx_CTL_ISTATUS) != 0;
            aux->stale_v = (vctl & CNTx_CTL_ISTATUS) != 0;
            aux->stale_cval_p = mrs(CNTP_CVAL_EL02);
            aux->stale_cval_v = mrs(CNTV_CVAL_EL02);
            printf("HV: %s: guest enabled emulated GIC group 1 on CPU %d (inherited timer "
                   "expiry p=%d v=%d)\n",
                   hv_soc_caps_get()->name, (int)cpu, aux->stale_p, aux->stale_v);
        } else {
            /*
             * The OS is initializing this CPU interface.  Anything pending or
             * active here predates it and belongs to firmware, so clear IRQ
             * state (preserving PMR/BPR1/CTLR/IGRPEN1), take HCR_IMO, record
             * expired firmware deadlines, then publish brought_up before
             * releasing any held SPIs.
             */
            gicv3_cpuif_clear_irq_state(c);
            hv_write_hcr(mrs(HCR_EL2) | HCR_IMO);
            u64 pctl = mrs(CNTP_CTL_EL02);
            u64 vctl = mrs(CNTV_CTL_EL02);
            aux->stale_p = (pctl & CNTx_CTL_ISTATUS) != 0;
            aux->stale_v = (vctl & CNTx_CTL_ISTATUS) != 0;
            aux->stale_cval_p = mrs(CNTP_CVAL_EL02);
            aux->stale_cval_v = mrs(CNTV_CVAL_EL02);

            printf("HV: %s: guest enabled emulated GIC group 1 on CPU %d; "
                   "timer PPIs %d/%d deliverable (inherited expiry p=%d v=%d)\n",
                   hv_soc_caps_get()->name, (int)cpu, HV_VGIC_TIMER_P_INTID, HV_VGIC_TIMER_V_INTID,
                   aux->stale_p, aux->stale_v);

            /* From here on other CPUs may pend SPIs here; before, the reset lost them. */
            __atomic_store_n(&t8152_cpuif_aux[cpu].brought_up, true, __ATOMIC_SEQ_CST);
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            hv_gic_spi_release_held();
        }
    }

    if (fx.sgi1r)
        hv_gic_cpuif_send_sgi(fx.sgi1r_value);

    /* Pure state reads (PMR, RPR, BPR, CTLR, HPPIR, etc.) never alter pending/VI. */
    if (is_read && key != GICV3_ICC_IAR1)
        return true;

    if (trapall) {
        /*
         * Only timer/maintenance PPI deactivation or Group 1 enable can
         * re-assert a level-sensitive timer or vGIC maintenance PPI;
         * PMR/IAR1/SGI/SPI EOI only need hv_gic_cpuif_sync_vi().
         */
        bool ppi_deact = (fx.deactivated >= 16 && fx.deactivated < 32);
        if (ppi_deact || fx.igrpen1_enabled) {
            if (fx.deactivated == (s32)HV_VGIC_TIMER_P_INTID || fx.deactivated == 26 ||
                fx.igrpen1_enabled)
                hv_t8152_gic_timer_update(true);
            if (fx.deactivated == (s32)HV_VGIC_TIMER_V_INTID || fx.deactivated == 28 ||
                fx.igrpen1_enabled)
                hv_t8152_gic_timer_update(false);
            if (hv_nv2_cpu_in_vel2())
                hv_nv2_l1_gic_refresh();
        }
    }

    /* PMR, EOI, IGRPEN1, SGI and ack can change what may be signalled. */
    hv_gic_cpuif_sync_vi();
    return true;
}

/*
 * One trapped ICC_* access on T8152 / trap-all GICv3.  Every ICC_* encoding (op0 3, op1 0, CRn
 * 12, CRm 8-12, and ICC_PMR_EL1; Arm DDI 0487 system-register encodings) is
 * answered here and never reaches the proxy.  Other CRn 12 registers (VBAR_EL1,
 * RVBAR/RMR_EL1, ISR_EL1, DISR_EL1) are not GIC registers and are left to the
 * normal paths.
 */
bool hv_handle_t8152_gic_cpuif(u64 reg, bool is_read, u64 rt, u64 regs[32])
{
    if (!hv_t8152_gic())
        return false;

    u32 op0 = FIELD_GET(ESR_ISS_MSR_OP0, reg);
    u32 op1 = FIELD_GET(ESR_ISS_MSR_OP1, reg);
    u32 crn = FIELD_GET(ESR_ISS_MSR_CRn, reg);
    u32 crm = FIELD_GET(ESR_ISS_MSR_CRm, reg);
    u32 op2 = FIELD_GET(ESR_ISS_MSR_OP2, reg);
    u32 key = GICV3_CPUIF_REG(crn, crm, op2);
    u64 cpu = smp_id();

    bool icc = key == GICV3_ICC_PMR || (crn == 12 && crm >= 8 && crm <= 12);
    if (op0 != 3 || op1 != 0 || !icc || cpu >= MAX_CPUS)
        return false;

    hv_el2_cause(HV_EL2_IRQ);

    /*
     * Not owned yet: the Mu phase (ICH_HCR_EL2 0, HCR_EL2.IMO clear, FMO set).
     * An SGI-register write trapped through HCR_EL2.FMO from firmware must not
     * hand the GIC to the OS model.
     */
    if (!hv_t8152_gic_owned()) {
        bool ack = key == GICV3_ICC_IAR0 || key == GICV3_ICC_IAR1 || key == GICV3_ICC_NMIAR1 ||
                   key == GICV3_ICC_HPPIR0 || key == GICV3_ICC_HPPIR1;
        if (is_read)
            regs[rt] = ack ? GIC_SPURIOUS_INTID : 0;
        if (!t8152_mu_icc_logged[cpu]) {
            t8152_mu_icc_logged[cpu] = true;
            printf("HV: T8152: ICC_* S3_0_C%u_C%u_%u %s on CPU %d before the OS owns the GIC; "
                   "ignored\n",
                   crn, crm, op2, is_read ? "read" : "write", (int)cpu);
        }
        return true;
    }

    return hv_soft_gic_access_common(cpu, crn, crm, op2, key, is_read, rt, regs, true);
}

bool hv_handle_t8142_gic_cpuif(u64 reg, bool is_read, u64 rt, u64 regs[32], bool probe)
{
    /* Trap-all GICv3 CPUIF uses hv_handle_t8152_gic_cpuif(). */
    if (!hv_soft_gic_cpuif() || hv_t8152_gic())
        return false;

    u32 op0 = FIELD_GET(ESR_ISS_MSR_OP0, reg);
    u32 op1 = FIELD_GET(ESR_ISS_MSR_OP1, reg);
    u32 crn = FIELD_GET(ESR_ISS_MSR_CRn, reg);
    u32 crm = FIELD_GET(ESR_ISS_MSR_CRm, reg);
    u32 op2 = FIELD_GET(ESR_ISS_MSR_OP2, reg);
    u32 key = GICV3_CPUIF_REG(crn, crm, op2);

    if (op0 != 3 || op1 != 0 || !gicv3_cpuif_is_reg(key))
        return false;

    if (probe)
        return true;

    u64 cpu = smp_id();
    if (cpu >= MAX_CPUS)
        return false;

    if (hv_handle_native_aic_carrier_cpuif(reg, is_read, rt, regs, false))
        return true;

    return hv_soft_gic_access_common(cpu, crn, crm, op2, key, is_read, rt, regs, false);
}

/*
 * Route the short native-AIC startup compatibility window through one CPU-
 * interface owner, regardless of how the guest access reached EL2.
 */
bool hv_handle_native_aic_carrier_cpuif(u64 reg, bool is_read, u64 rt, u64 regs[32], bool probe)
{
    if (probe || !hv_native_aic_windows_active())
        return false;

    /* CONFIG is global, but each AP retires TALL1 locally. Drain an IAR
     * already returned to that AP without acknowledging another interrupt. */
    bool ready = hv_native_aic_windows_ready();
    if (ready) {
        if (reg != SYSREG_ISS(ICC_IAR1_EL1) && reg != SYSREG_ISS(ICC_BPR1_EL1) &&
            reg != SYSREG_ISS(ICC_EOIR1_EL1))
            return false;
        if (!PERCPU(carrier_irq_active) && !(mrs(ICH_HCR_EL2) & BIT(12)))
            return false;
    }

    /*
     * Do not split one architectural CPU interface between two state machines.
     * Once the standalone model has seen Group 1 enabled, it already owns PMR,
     * IAR, EOI, and HCR.VI. Always let ICC_IGRPEN1_EL1 reach the standalone
     * model so the first enable establishes that ownership.
     */
    u64 cpu = smp_id();
    if (reg == SYSREG_ISS(ICC_IGRPEN1_EL1) || (cpu < MAX_CPUS && t8152_cpuif_aux[cpu].brought_up))
        return false;

    switch (reg) {
        case SYSREG_ISS(ICC_PMR_EL1):
            if (is_read)
                regs[rt] = PERCPU(vgic_pmr);
            else
                PERCPU(vgic_pmr) = regs[rt];
            return true;

        case SYSREG_ISS(ICC_IAR1_EL1):
            if (is_read) {
                if (ready || (!PERCPU(carrier_stack_ready) && !PERCPU(carrier_delivery_proven))) {
                    regs[rt] = 0x3ff;
                } else {
                    regs[rt] = hv_carrier_do_iar1();
                }
                if (regs[rt] != 0x3ff) {
                    u32 count = ++PERCPU(carrier_iar_count);
                    if (count <= 8)
                        hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_IAR,
                                                   regs[rt] | ((u64)count << 32), regs[18]);
                }
            }
            return true;

        case SYSREG_ISS(ICC_BPR1_EL1):
            if (is_read)
                regs[rt] = 0;
            hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_SYSREG,
                                       1 | (is_read ? 0 : BIT(32)), regs[rt]);
            return true;

        case SYSREG_ISS(ICC_EOIR1_EL1):
            if (is_read) {
                regs[rt] = 0;
            } else {
                hv_carrier_do_eoir1(regs[rt] & ICH_LR_VIRTUAL_MASK);
                u32 count = ++PERCPU(carrier_eoi_count);
                if (count <= 8)
                    hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_EOI,
                                               regs[rt] & ICH_LR_VIRTUAL_MASK, count);
            }
            return true;

        default:
            return false;
    }
}
