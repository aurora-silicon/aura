/* SPDX-License-Identifier: MIT */

#include "hv_exc_internal.h"

/*
 * The GIC CPU interface, which this SoC also does not have.
 *
 * Apple silicon implements no GICv3 at all, so the ICC_* system registers do
 * not decode and an access from EL1 is an undefined instruction -- the same
 * failure as the absent PMU bank, in a different register file.  It reaches us
 * the same way and is fixed by the same mechanism.
 *
 * This exists because m1n1 hands the guest an emulated GICv3 distributor and
 * redistributors (hv_vgic.c) so the kernel can classify its interrupt
 * controller.  Having accepted that classification, the kernel then programs
 * the CPU interface, and Windows takes an unhandled STATUS_ILLEGAL_INSTRUCTION
 * on the first write -- measured as bugcheck 0x1E at `msr ICC_IGRPEN1_EL1, x8`.
 *
 * WHAT IS AND IS NOT REAL HERE.  The configuration registers are genuinely
 * emulated: they hold the value the guest wrote and give it back.  The
 * acknowledge/complete registers are NOT an interrupt delivery path.  IAR1 and
 * HPPIR1 return the spurious INTID 1023, which is the truthful answer for an
 * interface that never has an interrupt pending, because interrupts arrive
 * through the native-AIC bridge instead (hv_exc.c, hv_update_fiq()) and never
 * through this file.  Do not read the presence of these cases as GIC delivery
 * working; they let initialization complete and nothing more.
 */

static bool hv_gic_bitmap_test(const u32 *map, u32 intid)
{
    return (__atomic_load_n(&map[intid / 32], __ATOMIC_ACQUIRE) & BIT(intid % 32)) != 0;
}

/* Lowest INTID set in the map, or -1 when it is empty.  Diagnostics only. */
int hv_gic_bitmap_first_set(const u32 *map)
{
    for (u32 word = 0; word < HV_GIC_INTID_WORDS; word++) {
        u32 bits = __atomic_load_n(&map[word], __ATOMIC_ACQUIRE);
        if (bits)
            return (int)((word * 32) + __builtin_ctz(bits));
    }

    return -1;
}


struct hv_gic_cpuif gic_cpuif[MAX_CPUS];
static bool gic_cpuif_acked[MAX_CPUS];
static bool gic_cpuif_blocked_logged[MAX_CPUS];
static bool gic_cpuif_eoi_logged[MAX_CPUS];
static bool gic_cpuif_brought_up[MAX_CPUS];
static bool gic_cpuif_vi_logged[MAX_CPUS];
bool gic_cpuif_aic_logged[MAX_CPUS];

/*
 * T8152: hardware lines that reached EL2 without an owned alias (hv_exc_irq).  Each is masked;
 * the first occurrence of each line is logged, and the total is in the USB report.
 */
#define T8152_UNOWNED_LINES 4096
static u32 t8152_unowned_seen[T8152_UNOWNED_LINES / 32];
static u64 t8152_unowned_count;

void t8152_unowned_irq(u32 irq)
{
    __atomic_fetch_add(&t8152_unowned_count, 1, __ATOMIC_RELAXED);
    if (irq >= T8152_UNOWNED_LINES)
        return;
    u32 bit = BIT(irq % 32);
    if (__atomic_fetch_or(&t8152_unowned_seen[irq / 32], bit, __ATOMIC_RELAXED) & bit)
        return;
    printf("HV: T8152: AIC line %u reached EL2 on CPU %d with no owned alias; masked, not "
           "delivered\n",
           irq, (int)smp_id());
}

u64 hv_t8152_unowned_irqs(void)
{
    return __atomic_load_n(&t8152_unowned_count, __ATOMIC_RELAXED);
}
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
 * T8152 (J804): the software GICv3 CPU interface of hv_gic_cpuif.c, fed by
 * direct ICC_* traps.
 *
 * Phase 3 measurement (f) on the M6, every core type and the boot CPU:
 *  - with ICH_HCR_EL2 = 0 and HCR_EL2.IMO clear, ICC_IAR1_EL1 and
 *    ICC_IGRPEN1_EL1 are UNDEFINED at EL1 (ESR_EL1 0x2000000): with IMO clear
 *    the Group 1 registers are the physical CPU interface, and this SoC has
 *    none (ID_AA64PFR0_EL1.GIC = 0);
 *  - with ICH_HCR_EL2 = En | TC | TALL0 | TALL1 (0x1c01), ICH_VMCR_EL2.VENG1 and
 *    HCR_EL2.IMO/FMO set, every measured ICC_* access (PMR, CTLR, IAR1,
 *    IGRPEN1) traps to EL2 with EC 0x18 and ICC_SRE_EL1 does not.
 * So once the guest OS owns the emulated GIC, every vCPU runs in exactly that
 * second configuration and EL2 answers every ICC_* register from
 * struct gicv3_cpuif.  Per IHI 0069 the trap set is TALL1: IAR1, EOIR1,
 * HPPIR1, BPR1, AP1Rn, IGRPEN1; TALL0: their Group 0 twins and IGRPEN0; TC:
 * CTLR, PMR, RPR, DIR; and with IMO and FMO set the SGI generation registers
 * (SGI1R, ASGI1R, SGI0R) trap as well.  Only PMR, CTLR, IAR1 and IGRPEN1 of
 * those were in the measurement; the rest are trapped by the same bits.
 *
 * Delivery is HCR_EL2.VI, not list registers.  With TALL1 every acknowledge
 * and EOI traps, so the hardware virtual CPU interface never sees one: a list
 * register would hold state only this model can retire, and an LR left pending
 * with En = 1 would keep a virtual IRQ asserted that no guest read can clear.
 * The configuration in which the hardware would retire LRs by itself (IMO set,
 * no TALL1) was never measured on T8152 -- the only measured untrapped Group 1
 * access UNDEFs -- and LR delivery was already unreliable on the Apple cores of
 * J414s (hv_aic.c).  HCR_EL2.VI is architectural (Arm ARM, HCR_EL2.VI: a
 * virtual IRQ is pending while VI = 1 and IMO = 1) and needs nothing from the
 * GIC.  The list registers stay zero, so ICH_HCR_EL2.En = 1 signals nothing on
 * its own (no maintenance interrupt is enabled either).
 *
 * The Mu phase keeps the measured "mu" configuration (ICH_HCR_EL2 0, IMO
 * clear) because Mu takes its own AIC interrupts natively: the J804 FD is an
 * AIC build (AIC_BUILD = TRUE, AppleAicDxe, no ArmGicDxe) and never executes an
 * ICC_* instruction.  The guest OS takes the GIC at Mu's ExitBootServices
 * (AppleAicDxe clears AIC CONFIG, observed by hv_aic.c) or, if that write is
 * not seen, at the first guest write to the emulated distributor or a
 * redistributor (an OS initialising the GIC: IHI 0069 requires the
 * redistributor to be woken through GICR_WAKER before its CPU interface is
 * used).  From then on traps stay on for the rest of the guest's life.
 */
struct gicv3_cpuif t8152_cpuif[MAX_CPUS];
struct hv_t8152_cpuif_aux t8152_cpuif_aux[MAX_CPUS];
/*
 * 1 Hz report counters (hv_t8152_gic_report).  Owner-written except the
 * per-INTID arrays and raise counts, which an SGI sender updates for its
 * target: those use relaxed atomics.  Read by the reporter without a lock.
 */
u32 t8152_raise_by_intid[GICV3_CPUIF_NR_INTID];
u32 t8152_ack_by_intid[GICV3_CPUIF_NR_INTID];
u64 t8152_raise_count[MAX_CPUS];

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
static bool t8152_mu_icc_logged[MAX_CPUS];

#define HV_T8152_ICH_HCR_TRAPALL 0x1c01 /* ICH_HCR_EL2 En | TC | TALL0 | TALL1 (IHI 0069) */
#define HV_T8152_ICH_VMCR_VENG1  BIT(1)

bool hv_t8152_gic(void)
{
    return (chip_id == T8152 && hv_soft_gic_cpuif()) ||
           (hv_soc_caps_get()->supports_nv2 && hv_windows_soft_gic_trapall_enabled());
}

/*
 * Another CPU won the claim but has not published t8152_gic_owned yet: wait
 * for it, so that no CPU ever falls back to a Mu-phase (ICH_HCR_EL2 0) or
 * T8142 startup-carrier (0x1001) setup once the GIC is claimed.  The window is
 * a few instructions long; no WFE (B6).
 */
static void hv_t8152_gic_wait_owned(void)
{
    if (!__atomic_load_n(&t8152_gic_claimed, __ATOMIC_ACQUIRE))
        return;
    while (!__atomic_load_n(&t8152_gic_owned, __ATOMIC_ACQUIRE))
        ;
}

bool hv_t8152_gic_owned(void)
{
    return hv_t8152_gic() && __atomic_load_n(&t8152_gic_owned, __ATOMIC_ACQUIRE);
}

static u8 hv_t8152_gic_priority(void *opaque, u32 intid)
{
#ifdef ENABLE_VGIC_MODULE
    /* The guest's own GICR/GICD_IPRIORITYR value for that PE's bank. */
    return hv_vgic3_get_priority_cpu((int)(uintptr_t)opaque, intid);
#else
    (void)opaque;
    (void)intid;
    return 0;
#endif
}

/* The measured trap-all configuration on this CPU (see above). */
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

void hv_t8152_gic_route_cpu_pub(void)
{
    if (hv_t8152_gic_owned())
        hv_t8152_gic_route_cpu();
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
        u64 want = hcr & ~(HCR_IMO | HCR_VF);
        if (want != hcr)
            hv_write_hcr(want);
        sysop("isb");
    }
}

static void hv_t8152_vspi_reapply(u32 intid);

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
        if (hv_aic_alias_is_owned(intid) && hv_vgic3_spi_enabled(intid))
            aic_set_mask(hv_aic_alias_to_physical(intid), false);
        if (vdev_spi_is_virtual(intid))
            hv_t8152_vspi_reapply(intid);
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
#ifdef ENABLE_VGIC_MODULE
    return intid < 32 && (hv_vgic3_redist_enabled0((int)cpu) & BIT(intid)) != 0;
#else
    (void)cpu;
    (void)intid;
    return true;
#endif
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
    __atomic_store_n(&t8152_gic_owned, true, __ATOMIC_RELEASE);
    hv_t8152_gic_route_cpu();
    printf("HV: T8152: guest OS owns the emulated GICv3 (%s) on CPU %d; ICC_* trapped "
           "(ICH_HCR_EL2 0x%x), delivery by HCR_EL2.VI\n",
           why, (int)smp_id(), HV_T8152_ICH_HCR_TRAPALL);
    /* D1: a carrier-emulated SPI asserted during the Mu phase is delivered now if enabled. */
    hv_t8152_vspi_refresh();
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

static void hv_t8152_gic_sync_vi(void)
{
    u64 cpu = smp_id();

    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS)
        return;

    u64 hcr = mrs(HCR_EL2);
    int selected = gicv3_cpuif_deliverable(&t8152_cpuif[cpu], hv_t8152_gic_priority,
                                           (void *)(uintptr_t)cpu);
    u64 want = (hcr | HCR_IMO | HCR_FMO) & ~HCR_VF;
    want = selected >= 0 ? (want | HCR_VI) : (want & ~HCR_VI);
    if (want == hcr)
        return;

    if ((want & HCR_VI) && !gic_cpuif_vi_logged[cpu]) {
        gic_cpuif_vi_logged[cpu] = true;
        printf("HV: T8152: raising virtual IRQ %d on CPU %d at guest pc 0x%lx spsr 0x%lx "
               "pmr 0x%x\n",
               selected, (int)cpu, mrs(ELR_EL2), mrs(SPSR_EL2), t8152_cpuif[cpu].pmr);
    }
    hv_write_hcr(want);
}

/* Mark INTID pending on CPU's interface; count a not-pending -> pending edge for the report. */
void hv_t8152_gic_raise(u64 cpu, u32 intid)
{
    if (intid >= GICV3_CPUIF_NR_INTID)
        return;
    if (!gicv3_cpuif_is_pending(&t8152_cpuif[cpu], intid)) {
        __atomic_fetch_add(&t8152_raise_by_intid[intid], 1, __ATOMIC_RELAXED);
        __atomic_fetch_add(&t8152_raise_count[cpu], 1, __ATOMIC_RELAXED);
    }
    gicv3_cpuif_set_pending(&t8152_cpuif[cpu], intid);
}

/*
 * Choose the target CPU for an SPI given a snapshot of GICD_IROUTER<n>.
 * AIC2/3 have no per-line CPU affinity register (aic_set_affinity() is AIC1
 * only), so a hardware SPI can reach EL2 on any core.  Only online CPUs with
 * a usable CPU interface are candidates; an unmatched route falls back to the
 * boot CPU (if a candidate) or `self`, matching vdev_spi_route().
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
    int fallback = (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS &&
                    (candidates & BIT(boot_cpu_idx)))
                       ? boot_cpu_idx
                       : (int)self;
    int target = vdev_spi_route(route, (int)self, fallback, mpidr, candidates, MAX_CPUS);
    return (target >= 0 && target < MAX_CPUS) ? target : (int)self;
}

static void hv_t8152_gic_set_pending(u32 intid)
{
    u64 self = smp_id();

    if (!hv_t8152_gic_owned() || self >= MAX_CPUS)
        return;
    if (intid >= 32) {
        u64 route = hv_vgic3_spi_route(intid);
        int target = hv_gic_spi_target_for_route(route, self);
        for (int tries = 0; tries < 2; tries++) {
            hv_t8152_gic_raise((u64)target, intid);
            /* Dekker pair with GICD_ICENABLER / GICD_IROUTER SEQ_CST updates. */
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            if (!hv_vgic3_spi_enabled(intid)) {
                gicv3_cpuif_clear_pending(&t8152_cpuif[target], intid);
                if (hv_aic_alias_is_owned(intid))
                    aic_set_mask(hv_aic_alias_to_physical(intid), true);
                if ((u64)target == self)
                    hv_t8152_gic_sync_vi();
                else
                    hv_kick_cpu(target);
                return;
            }
            u64 route2 = hv_vgic3_spi_route(intid);
            if (route2 == route)
                break;
            int next = hv_gic_spi_target_for_route(route2, self);
            route = route2;
            if (next == target)
                break;
            gicv3_cpuif_clear_pending(&t8152_cpuif[target], intid);
            if ((u64)target != self)
                hv_kick_cpu(target);
            target = next;
        }
        if ((u64)target != self)
            hv_kick_cpu(target);
        else
            hv_t8152_gic_sync_vi();
        return;
    }
    hv_t8152_gic_raise(self, intid);
    hv_t8152_gic_sync_vi();
}

/* Pend a timer PPI unless the deadline is the one inherited from firmware (as T8142). */
static void hv_t8152_gic_timer_pend(bool physical, u32 intid)
{
    u64 cpu = smp_id();

    if (!hv_t8152_gic_owned() || cpu >= MAX_CPUS)
        return;

    bool *stale = physical ? &t8152_cpuif_aux[cpu].stale_p : &t8152_cpuif_aux[cpu].stale_v;
    if (*stale) {
        u64 armed = physical ? mrs(CNTP_CVAL_EL02) : mrs(CNTV_CVAL_EL02);
        u64 residue = physical ? t8152_cpuif_aux[cpu].stale_cval_p
                               : t8152_cpuif_aux[cpu].stale_cval_v;
        if (armed == residue)
            return;
        *stale = false;
    }
    hv_t8152_gic_set_pending(intid);
}

/* The guest's GICR_ISENABLER0 bit for an SGI/PPI on this CPU's redistributor. */
static bool hv_t8152_gic_ppi_enabled(u64 cpu, u32 intid)
{
#ifdef ENABLE_VGIC_MODULE
    return intid < 32 && (hv_vgic3_redist_enabled0((int)cpu) & BIT(intid)) != 0;
#else
    (void)cpu;
    (void)intid;
    return true;
#endif
}

/*
 * T8152, guest OS phase: drive timer PPI 17 / 18 from the timer's real output, as a
 * level-sensitive input.  Runs on every EL2 exit (hv_update_fiq()).
 *
 * M3 run 2 (2026-11-17): the guest wrote CNTV_CTL_EL0 = ENABLE | IMASK before it
 * programmed CVAL, and the carrier had left the firmware's long-expired CVAL in place,
 * so CNTV_CTL read 7 for 200 s.  The old route asked hv_timer_firing(), which ignores
 * IMASK, so INTID 18 was pended on every exit from the moment the guest configured
 * the PPI, re-pended after every EOI, and never cleared: ~8.4k interrupts/s on the
 * boot CPU, ELR_EL1 the same in every sample, no forward progress.  On real hardware
 * IMASK = 1 keeps the timer's interrupt deasserted.
 *
 * Here the level is ENABLE && ISTATUS && !guest-IMASK (gicv3_timer_gate(), which also
 * tells the carrier's own silencing IMASK from the guest's), and the PPI is pending
 * exactly while that level is high and the guest has enabled the PPI at its
 * redistributor.  A low or disabled line clears the pending state, so a tick whose
 * CVAL the ISR already moved forward is not delivered a second time after EOI.
 * hv_update_fiq() ends with hv_gic_cpuif_sync_vi(), which drops HCR_EL2.VI when
 * nothing is left to signal.
 */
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

/*
 * A trapped guest CNTP access on T8152 once the OS owns the GIC (CNTV is not trapped
 * there).  A control write replaces whatever IMASK the carrier held, and the next
 * hv_update_fiq() re-evaluates the level, so nothing else is done here: the Mu-phase
 * reflection handshake in hv_timer_reflect_guest_rearm() would clear the guest's
 * own IMASK.  A control read does not show the carrier's hold.
 */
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

    if (control && (hv_t8152_gic_owned() || hv_nv2_cpu_in_vel2() || hv_nv2_was_disarmed()) && cpu < MAX_CPUS &&
        t8152_cpuif_aux[cpu].timer_held[physical ? 0 : 1])
        value &= ~(u64)CNTx_CTL_IMASK;
    return value;
}

/* ICC_SGI1R_EL1: mark the SGI pending on every target, kick the other CPUs. */
static void hv_t8152_gic_send_sgi(u64 val)
{
    u32 intid = gicv3_sgi1r_intid(val);
    int self = smp_id();

    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS)
            continue;
        if (!gicv3_sgi1r_targets(val, smp_get_mpidr(cpu), cpu == self))
            continue;
        /* The boot CPU never sets the spin-table alive flag (see hv_gic_cpuif_send_sgi). */
        if (cpu != self && cpu != boot_cpu_idx && !smp_is_alive(cpu))
            continue;
        hv_t8152_gic_raise(cpu, intid);
        if (cpu != self)
            hv_kick_cpu(cpu);
    }
}

/*
 * D1: shared peripheral interrupts of devices the carrier emulates (hv_vdev_spi.h; the AHCI
 * disk's 990 and, I0, the input device's 991).  No AIC line is behind them: the device model
 * reports its line level and the interrupt is pending on exactly one CPU interface while that
 * level is high and the guest has enabled it at the distributor (Arm IHI 0069,
 * level-sensitive interrupts).
 *  - routing: GICD_IROUTER<n> (vdev_spi_route: IRM 1 = the CPU whose access changed the
 *    level, else the CPU with that affinity, else the boot CPU);
 *  - one state machine (vdev_spi_plan): raising it on the routing target clears any pending
 *    copy on the other interfaces, and while it is active on one CPU it is pending nowhere
 *    else, so an IRM = 1 re-apply from another CPU cannot run the ISR twice;
 *  - level low: the pending state is cleared on every CPU interface (active state stays);
 *  - deactivation (the EOI path below) clears the pending bit as for every SPI and then
 *    re-applies the level, so a line still high is delivered again;
 *  - before the guest OS owns the GIC (Mu phase) the level is only remembered: Mu's AHCI
 *    driver polls.  hv_t8152_gic_claim() and every distributor write re-apply it.
 * The model's MMIO hook runs under bhl, the EOI path does not: t8152_vspi_lock orders
 * both.  It is a leaf lock (nothing here takes another).
 * Every entry point returns at once unless the INTID's own device is configured
 * (hv_t8152_vspi_live: 990 needs the AHCI flag, 991 the input flag), so a T8152 launch
 * without either runs exactly the pre-D1 GIC code, and an AHCI-only launch runs exactly the
 * D1 code (991 never becomes live).
 */
static DECLARE_SPINLOCK(t8152_vspi_lock);
static u32 t8152_vspi_level[GICV3_CPUIF_WORDS];

static bool hv_t8152_vspi_live(u32 intid)
{
    u32 devices = (hv_ahci_enabled() ? VDEV_SPI_DEV_AHCI : 0) |
                  (hv_input_enabled() ? VDEV_SPI_DEV_INPUT : 0) |
                  (hv_scanout_enabled() ? VDEV_SPI_DEV_SCANOUT : 0);
    return vdev_spi_live(intid, devices);
}

static void hv_t8152_vspi_apply(u32 intid)
{
    u64 self = smp_id();
    bool level = t8152_vspi_level[intid / 32] & BIT(intid % 32);
    bool pend = vdev_spi_should_pend(level, hv_vgic3_spi_enabled(intid));
    u64 pending = 0, active = 0;
    int target = -1;

    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (gicv3_cpuif_is_pending(&t8152_cpuif[cpu], intid))
            pending |= BIT(cpu);
        if (gicv3_cpuif_is_active(&t8152_cpuif[cpu], intid))
            active |= BIT(cpu);
    }
    if (pend && !active) {
        u64 mpidr[MAX_CPUS] = {0};
        u64 candidates = 0;
        for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
            int cpu = hv_vgic3_cpu_for_frame(frame);
            if (cpu < 0 || cpu >= MAX_CPUS)
                continue;
            mpidr[cpu] = smp_get_mpidr(cpu);
            candidates |= BIT(cpu);
        }
        target = vdev_spi_route(hv_vgic3_spi_route(intid), (int)self, boot_cpu_idx, mpidr,
                                candidates, MAX_CPUS);
    }

    /* One pending copy at most, none while active anywhere (hv_vdev_spi.h). */
    struct vdev_spi_plan plan = vdev_spi_plan(pend, target, pending, active);
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (!(plan.clear & BIT(cpu)))
            continue;
        gicv3_cpuif_clear_pending(&t8152_cpuif[cpu], intid);
        if ((u64)cpu != self)
            hv_kick_cpu(cpu);
    }
    if (plan.raise >= 0) {
        hv_t8152_gic_raise((u64)plan.raise, intid);
        if ((u64)plan.raise != self)
            hv_kick_cpu(plan.raise);
    }
    hv_t8152_gic_sync_vi();
}

void hv_t8152_gic_spi_level(u32 intid, bool level)
{
    if (!hv_t8152_vspi_live(intid) || !hv_t8152_gic() || intid >= GICV3_CPUIF_NR_INTID)
        return;
    spin_lock(&t8152_vspi_lock);
    if (level)
        t8152_vspi_level[intid / 32] |= BIT(intid % 32);
    else
        t8152_vspi_level[intid / 32] &= ~(u32)BIT(intid % 32);
    if (hv_t8152_gic_owned() && smp_id() < MAX_CPUS)
        hv_t8152_vspi_apply(intid);
    spin_unlock(&t8152_vspi_lock);
}

/* Re-apply every carrier-emulated SPI's level: a GICD write, the claim, or its deactivation. */
static void hv_t8152_vspi_reapply(u32 intid)
{
    /* Without its device's configure flag the SPI does not exist: the pre-D1 path, untouched. */
    if (!hv_t8152_vspi_live(intid) || !hv_t8152_gic_owned() || smp_id() >= MAX_CPUS)
        return;
    spin_lock(&t8152_vspi_lock);
    hv_t8152_vspi_apply(intid);
    spin_unlock(&t8152_vspi_lock);
}

void hv_t8152_vspi_refresh(void)
{
    for (int i = 0; i < VDEV_SPI_COUNT; i++)
        hv_t8152_vspi_reapply(vdev_spi_intids[i]);
}

/*
 * One trapped ICC_* access on T8152.  Every ICC_* encoding (op0 3, op1 0, CRn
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
     * There the Group 1 registers UNDEF at EL1 (measurement (f)) and only the
     * SGI generation registers can trap, because IHI 0069 traps EL1 writes to
     * ICC_SGI0R/SGI1R/ASGI1R_EL1 whenever HCR_EL2.IMO or FMO is 1.  Such a
     * write from firmware or a boot application must not hand the GIC to the
     * OS model: that would set IMO and take Mu's AIC interrupts away from it.
     * So it is ignored (no SGI is generated; Mu is an AIC build and has no GIC
     * SGIs to send), reads return 0 or the spurious INTID, and the GIC is
     * claimed only by the OS-phase hooks (ExitBootServices, a guest write to
     * the emulated distributor or a redistributor).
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

    struct gicv3_cpuif *c = &t8152_cpuif[cpu];
    struct gicv3_cpuif_effect fx;
    u64 value = is_read ? 0 : regs[rt];

    if (!gicv3_cpuif_access(c, hv_t8152_gic_priority, (void *)(uintptr_t)cpu, key, is_read, &value,
                            &fx)) {
        /* An ICC_* encoding outside the model (none is allocated in CRm 8-12 today): RAZ/WI. */
        if (!t8152_cpuif_aux[cpu].unknown_logged) {
            t8152_cpuif_aux[cpu].unknown_logged = true;
            printf("HV: T8152: ICC_* S3_0_C%u_C%u_%u %s on CPU %d is RAZ/WI\n", crn, crm, op2,
                   is_read ? "read" : "write", (int)cpu);
        }
        value = 0;
        fx.acknowledged = fx.deactivated = -1;
        fx.sgi1r = fx.igrpen1_enabled = false;
    }
    if (is_read)
        regs[rt] = value;

    if (fx.acknowledged >= 0) {
        gic_cpuif_ack_count[cpu]++;
        if (fx.acknowledged < GICV3_CPUIF_NR_INTID)
            __atomic_fetch_add(&t8152_ack_by_intid[fx.acknowledged], 1, __ATOMIC_RELAXED);
        if (!gic_cpuif_acked[cpu]) {
            gic_cpuif_acked[cpu] = true;
            printf("HV: T8152: guest acknowledged emulated INTID %d on CPU %d from pc 0x%lx\n",
                   fx.acknowledged, (int)cpu, mrs(ELR_EL2));
        }
    }

    if (fx.deactivated >= 0) {
        u32 intid = (u32)fx.deactivated;

        gic_cpuif_eoi_count[cpu]++;
        /*
         * As on T8142: a PPI's level comes from the timer and is re-asserted by
         * hv_update_fiq() while CNTx_CTL.ISTATUS holds; an SPI's level lives in
         * the AIC, whose EVENT read auto-masked the line, so completing it
         * clears software active/pending state globally and unmasks the line
         * again (only a line aura owns: hv_aic_alias_is_owned()).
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
            if (hv_aic_alias_is_owned(intid) && hv_vgic3_spi_enabled(intid))
                aic_set_mask(hv_aic_alias_to_physical(intid), false);
            /* D1: a carrier-emulated SPI still asserted is pending again (level-sensitive). */
            if (vdev_spi_is_virtual(intid))
                hv_t8152_vspi_reapply(intid);
        }
    } else if (!is_read && (key == GICV3_ICC_DIR || (key == GICV3_ICC_EOIR1 && !c->eoimode))) {
        /* Cross-PE SPI deactivation (acknowledged on another PE). */
        u32 intid = (u32)(value & 0xffffff);
        if (intid >= 32 && hv_t8152_gic_deactivate_spi_global(intid))
            gic_cpuif_eoi_count[cpu]++;
    }

    if (fx.igrpen1_enabled && !t8152_cpuif_aux[cpu].brought_up) {
        t8152_cpuif_aux[cpu].brought_up = true;
        /*
         * Firmware residue: an expired Mu timer deadline must not become the
         * OS's first tick (see stale_cval_* in struct hv_gic_cpuif).  Device
         * SPIs already pending stay pending: their AIC lines are masked until
         * the guest completes them.
         */
        gicv3_cpuif_clear_pending(c, HV_VGIC_TIMER_P_INTID);
        gicv3_cpuif_clear_pending(c, HV_VGIC_TIMER_V_INTID);
        if (hv_nv2_cpu_in_vel2()) {
            gicv3_cpuif_clear_pending(c, 26);
            gicv3_cpuif_clear_pending(c, 28);
        }
        u64 pctl = mrs(CNTP_CTL_EL02);
        u64 vctl = mrs(CNTV_CTL_EL02);
        t8152_cpuif_aux[cpu].stale_p = (pctl & CNTx_CTL_ISTATUS) != 0;
        t8152_cpuif_aux[cpu].stale_v = (vctl & CNTx_CTL_ISTATUS) != 0;
        t8152_cpuif_aux[cpu].stale_cval_p = mrs(CNTP_CVAL_EL02);
        t8152_cpuif_aux[cpu].stale_cval_v = mrs(CNTV_CVAL_EL02);
        printf("HV: T8152: guest enabled emulated GIC group 1 on CPU %d (inherited timer "
               "expiry p=%d v=%d)\n",
               (int)cpu, t8152_cpuif_aux[cpu].stale_p, t8152_cpuif_aux[cpu].stale_v);
    }

    if (fx.sgi1r)
        hv_t8152_gic_send_sgi(fx.sgi1r_value);

    /* Pure state reads (PMR, RPR, BPR, CTLR, HPPIR, etc.) never alter pending/VI. */
    if (is_read && key != GICV3_ICC_IAR1)
        return true;

    /*
     * Only timer/maintenance PPI deactivation or Group 1 enable can re-assert a
     * level-sensitive timer or vGIC maintenance PPI; PMR/IAR1/SGI/SPI EOI only
     * need hv_t8152_gic_sync_vi().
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

    /* PMR, EOI, IGRPEN1, SGI and ack can change what may be signalled. */
    hv_t8152_gic_sync_vi();
    return true;
}

static struct hv_gic_cpuif *hv_gic_cpuif_this(void)
{
    if (!hv_soft_gic_cpuif())
        return NULL;

    u64 cpu = smp_id();
    if (cpu >= MAX_CPUS)
        return NULL;

    return &gic_cpuif[cpu];
}

/*
 * True once the guest has enabled Group 1 on this core's CPU interface.  That
 * write is the unambiguous "an OS is driving the emulated GICv3" signal: Mu is
 * an AIC build and never touches ICC_IGRPEN1_EL1, and it is the instruction NT
 * used to die on before the interface existed at all.
 */
/* The highest INTID this CPU has acknowledged and not completed (a device's before an IPI's). */
int hv_gic_cpuif_active_intid(void)
{
    u64 cpu = smp_id();

    if (cpu < MAX_CPUS)
        for (int intid = HV_GIC_MAX_INTID - 1; intid >= 0; intid--)
            if (hv_t8152_gic() ? gicv3_cpuif_is_active(&t8152_cpuif[cpu], (u32)intid)
                               : hv_gic_bitmap_test(gic_cpuif[cpu].active, (u32)intid))
                return intid;
    return -1;
}

bool hv_gic_cpuif_active(void)
{
    /* Trap-all GICv3 CPUIF: live from the moment the guest OS owns the GIC. */
    if (hv_t8152_gic())
        return hv_t8152_gic_owned();

    struct hv_gic_cpuif *s = hv_gic_cpuif_this();

    return s != NULL && s->valid && s->igrpen1 != 0;
}

/*
 * Drive the virtual IRQ line from the software pending/active state.
 *
 * HCR.VI is only signalled while HCR.IMO is set, so enabling delivery also
 * takes ownership of physical IRQ routing on this core.  That is safe in the
 * window this path serves: Mu cleared AIC2 CONFIG on its way out and the guest
 * has not enabled it, so no physical IRQ is asserted.  IMO is left set once
 * raised -- flapping it underneath a guest that is mid-handler would lose the
 * very interrupt we are trying to deliver.
 *
 * Priority is deliberately not modelled.  HCR.VI bypasses the CPU interface's
 * priority filter, and with a single producer there is nothing to arbitrate;
 * PMR and BPR1 are stored so reads are honest, not because they gate anything.
 */
static u8 hv_gic_cpuif_priority(u32 intid)
{
#ifdef ENABLE_VGIC_MODULE
    /*
     * The guest's own GICR_IPRIORITYR state, as recorded by the vGIC carrier's
     * redistributor hooks.  Using anything else would invent a priority the OS
     * never chose and then filter against it.
     */
    return hv_vgic3_get_priority(intid);
#else
    (void)intid;
    return 0;
#endif
}

/*
 * The highest-priority interrupt this CPU interface may signal right now, or
 * -1 if none.
 *
 * GICv3 signals an interrupt only when its priority is strictly higher --
 * numerically lower -- than both ICC_PMR_EL1 and the running priority.  That
 * filter is not a refinement here, it is load-bearing: Windows implements IRQL
 * with ICC_PMR_EL1 rather than PSTATE.I, so an emulated interface that ignores
 * the mask delivers interrupts inside regions the OS believes cannot be
 * interrupted.  Measured: with the mask ignored, the first tick arrived during
 * HAL initialization and NT bugchecked 0x2B, PANIC_STACK_SWITCH, immediately --
 * no sampler reading fell between acknowledgement and the bugcheck.
 *
 * PMR resets to 0, which masks everything.  That is also why nothing can be
 * delivered before the guest has configured its own interface.
 */
static inline void hv_gic_pending_set(struct hv_gic_cpuif *s, u32 intid)
{
    u32 w = intid / 32;
    __atomic_fetch_or(&s->pending[w], (u32)BIT(intid % 32), __ATOMIC_SEQ_CST);
    __atomic_fetch_or(&s->pending_words, (u32)BIT(w), __ATOMIC_SEQ_CST);
}

/* False if it was not pending any more: that CPU acknowledged it, or somebody withdrew it. */
static inline bool hv_gic_pending_clear(struct hv_gic_cpuif *s, u32 intid)
{
    u32 w = intid / 32, bit = (u32)BIT(intid % 32);
    u32 before = __atomic_fetch_and(&s->pending[w], ~bit, __ATOMIC_SEQ_CST);
    if ((before & ~bit) == 0) {
        __atomic_fetch_and(&s->pending_words, ~(u32)BIT(w), __ATOMIC_SEQ_CST);
        /* Dekker re-check against concurrent remote SGI pending_set on word w. */
        if (__atomic_load_n(&s->pending[w], __ATOMIC_SEQ_CST) != 0)
            __atomic_fetch_or(&s->pending_words, (u32)BIT(w), __ATOMIC_RELEASE);
    }
    return before & bit;
}

static inline void hv_gic_active_set(struct hv_gic_cpuif *s, u32 intid)
{
    u32 w = intid / 32;
    __atomic_fetch_or(&s->active[w], (u32)BIT(intid % 32), __ATOMIC_RELEASE);
    s->active_words |= (u32)BIT(w);
}

static inline void hv_gic_active_clear(struct hv_gic_cpuif *s, u32 intid)
{
    u32 w = intid / 32;
    u32 after = __atomic_and_fetch(&s->active[w], ~(u32)BIT(intid % 32), __ATOMIC_RELEASE);
    if (after == 0)
        s->active_words &= ~(u32)BIT(w);
}

static inline u8 hv_gic_cpuif_recompute_running(struct hv_gic_cpuif *s)
{
    u32 aw = s->active_words;
    if (!aw)
        return 0xff;
    u8 running = 0xff;
    while (aw) {
        u32 w = __builtin_ctz(aw);
        aw &= ~((u32)BIT(w));
        u32 bits = __atomic_load_n(&s->active[w], __ATOMIC_ACQUIRE);
        while (bits) {
            u32 idx = __builtin_ctz(bits);
            bits &= ~((u32)BIT(idx));
            u8 prio = hv_gic_cpuif_priority((w * 32) + idx);
            if (prio < running)
                running = prio;
        }
    }
    return running;
}

static int hv_gic_cpuif_select(struct hv_gic_cpuif *s)
{
    if (!s->igrpen1)
        return -1;

    u32 words = __atomic_load_n(&s->pending_words, __ATOMIC_ACQUIRE);
    if (!words)
        return -1;

    int best = -1;
    u32 best_prio = 0x100;

    while (words) {
        u32 word = __builtin_ctz(words);
        words &= ~((u32)BIT(word));

        u32 candidates = __atomic_load_n(&s->pending[word], __ATOMIC_ACQUIRE) &
                         ~__atomic_load_n(&s->active[word], __ATOMIC_ACQUIRE);

        while (candidates) {
            u32 index = __builtin_ctz(candidates);
            candidates &= ~((u32)BIT(index));

            u32 intid = (word * 32) + index;
            u32 prio = hv_gic_cpuif_priority(intid);
            if (prio >= s->pmr || prio >= s->running)
                continue;

            if (best < 0 || prio < best_prio) {
                best = (int)intid;
                best_prio = prio;
            }
        }
    }

    return best;
}

void hv_gic_cpuif_sync_vi(void)
{
    if (hv_t8152_gic()) {
        hv_t8152_gic_sync_vi();
        return;
    }

    struct hv_gic_cpuif *s = hv_gic_cpuif_this();
    if (s == NULL || !s->valid)
        return;

    u64 hcr = mrs(HCR_EL2);
    int selected = hv_gic_cpuif_select(s);

    /*
     * Assert IMO for as long as this interface is live, not merely while
     * something is already pending.
     *
     * Both directions of delivery need it: HCR.VI can only signal a virtual
     * interrupt to EL1 while IMO is set, and a physical AIC IRQ can only reach
     * hv_exc_irq() while IMO is set.  Tying it to "something is pending" works
     * for the timer, whose FIQ arrives by another route and creates the pending
     * state first, but it is a chicken-and-egg for a device: the physical IRQ
     * that would make it pending is exactly what IMO gates.
     *
     * This runs from hv_update_fiq() on every EL2 exit, so it is also what
     * makes the route self-healing -- measured on hardware, a core that took
     * IMO at its ICC_IGRPEN1_EL1 write was later observed back at the pristine
     * base HCR with IMO clear, and a one-shot assert had no way to recover.
     */
    bool live = s->igrpen1 != 0;
    u64 want = live ? (hcr | HCR_IMO) : hcr;
    want = (selected >= 0) ? (want | HCR_VI) : (want & ~HCR_VI);

    if (want == hcr)
        return;

    /*
     * One line the first time this core actually asserts the virtual IRQ line,
     * with the guest context it is about to interrupt.  Which instruction NT is
     * on, and whether it had interrupts unmasked there, is the difference
     * between "the tick was never delivered" and "the tick was delivered
     * somewhere NT could not survive it" -- and those two have opposite fixes.
     */
    if ((want & HCR_VI) && !gic_cpuif_vi_logged[smp_id()]) {
        gic_cpuif_vi_logged[smp_id()] = true;
        printf("HV: T8142: raising virtual IRQ %d on CPU %d at guest pc 0x%lx "
               "spsr 0x%lx pmr 0x%lx prio 0x%x\n",
               selected, (int)smp_id(), mrs(ELR_EL2), mrs(SPSR_EL2), s->pmr,
               hv_gic_cpuif_priority((u32)selected));
    }

    hv_write_hcr(want);
}

/*
 * SPIs whose GICD_IROUTER<n> names a CPU that has not enabled its interface yet.  A GIC keeps
 * such an interrupt pending in the distributor until that CPU is there (Arm IHI 0069).  Giving it
 * to a running CPU instead hands Windows a vector it connected on another processor, bug check
 * 0x12.  That is every resume from hibernation: the image's distributor state is back, routes
 * included, while the boot CPU still runs alone.  AIC EVENT has masked the line, so it stays
 * quiet meanwhile.
 */
static u32 gic_spi_held[HV_GIC_INTID_WORDS];

static bool hv_gic_spi_unhold(u32 intid)
{
    u32 bit = (u32)BIT(intid % 32);

    return __atomic_fetch_and(&gic_spi_held[intid / 32], ~bit, __ATOMIC_SEQ_CST) & bit;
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
    int cpu = vdev_spi_route(route, self, boot_cpu_idx, mpidr, present, MAX_CPUS);
    if (cpu < 0)
        cpu = self;
    if (!__atomic_load_n(&gic_cpuif_brought_up[cpu], __ATOMIC_SEQ_CST))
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
 * with the SEQ_CST updates of GICD_ICENABLER, GICD_IROUTER and gic_cpuif_brought_up: whoever
 * comes second sees the other and moves or withdraws the interrupt.
 */
static void hv_gic_spi_pend(u32 intid)
{
    int self = smp_id();

    while (true) {
        int target = hv_gic_spi_target(hv_vgic3_spi_route(intid), self);

        if (target >= 0)
            hv_gic_pending_set(&gic_cpuif[target], intid);
        else
            __atomic_fetch_or(&gic_spi_held[intid / 32], (u32)BIT(intid % 32), __ATOMIC_SEQ_CST);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);

        bool enabled = hv_vgic3_spi_enabled(intid);
        if (enabled && hv_gic_spi_target(hv_vgic3_spi_route(intid), self) == target) {
            hv_gic_spi_notify(target, self);
            return;
        }

        bool taken = target >= 0 ? hv_gic_pending_clear(&gic_cpuif[target], intid)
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

    for (u32 word = 0; word < HV_GIC_INTID_WORDS; word++) {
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
    struct hv_gic_cpuif *s = hv_gic_cpuif_this();
    if (s == NULL || self >= MAX_CPUS || intid >= HV_GIC_MAX_INTID)
        return;

    if (intid >= 32) {
        hv_gic_spi_pend(intid);
        return;
    }

    if (!s->valid)
        return;

    /*
     * One line the first time a tick is held off by an unacknowledged
     * predecessor.  If this ever prints, the guest took an interrupt it never
     * completed and the clock has stopped for good -- worth saying out loud
     * once rather than leaving it to be inferred from a silent timeout.
     */
    if (hv_gic_bitmap_test(s->active, intid) && !gic_cpuif_blocked_logged[smp_id()]) {
        gic_cpuif_blocked_logged[smp_id()] = true;
        printf("HV: T8142: INTID %u still active on CPU %d; further ticks are "
               "blocked until the guest completes it\n",
               intid, (int)smp_id());
    }

    hv_gic_pending_set(s, intid);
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

    if (intid < 32 || self >= MAX_CPUS)
        return;
    /* The enable bit is clear: look for the pending copy only after that (Dekker). */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);

    if (hv_t8152_gic_owned()) {
        if (intid >= GICV3_CPUIF_NR_INTID)
            return;
        for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
            int cpu = hv_vgic3_cpu_for_frame(frame);
            if (cpu < 0 || cpu >= MAX_CPUS)
                continue;
            if (!gicv3_cpuif_is_pending(&t8152_cpuif[cpu], intid))
                continue;
            gicv3_cpuif_clear_pending(&t8152_cpuif[cpu], intid);
            if ((u64)cpu == self)
                hv_t8152_gic_sync_vi();
            else if (cpu == boot_cpu_idx || smp_is_alive(cpu))
                hv_kick_cpu(cpu);
        }
        return;
    }

    if (!hv_soft_gic_cpuif() || intid >= HV_GIC_MAX_INTID)
        return;

    hv_gic_spi_unhold(intid);
    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS || !gic_cpuif[cpu].valid)
            continue;
        if (!hv_gic_bitmap_test(gic_cpuif[cpu].pending, intid))
            continue;
        hv_gic_pending_clear(&gic_cpuif[cpu], intid);
        if ((u64)cpu == self)
            hv_gic_cpuif_sync_vi();
        else if (cpu == boot_cpu_idx || smp_is_alive(cpu))
            hv_kick_cpu(cpu);
    }
}

/*
 * Migrate an already-pending (and inactive) hardware SPI when GICD_IROUTER<n>
 * moves its affinity to another CPU.  Virtual SPIs are handled by
 * hv_t8152_vspi_refresh().
 */
void hv_gic_spi_reroute(u32 intid)
{
    u64 self = smp_id();

    if (intid < 32 || self >= MAX_CPUS || vdev_spi_is_virtual(intid) ||
        !hv_vgic3_spi_enabled(intid))
        return;
    /* As in hv_gic_spi_disable(), after the route's store. */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);

    if (hv_t8152_gic_owned()) {
        if (intid >= GICV3_CPUIF_NR_INTID)
            return;
        int target = hv_gic_spi_target_for_route(hv_vgic3_spi_route(intid), self);
        bool active = false;
        bool moved = false;

        for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
            int cpu = hv_vgic3_cpu_for_frame(frame);
            if (cpu < 0 || cpu >= MAX_CPUS)
                continue;
            if (gicv3_cpuif_is_active(&t8152_cpuif[cpu], intid))
                active = true;
        }
        for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
            int cpu = hv_vgic3_cpu_for_frame(frame);
            if (cpu < 0 || cpu >= MAX_CPUS || cpu == target)
                continue;
            if (!gicv3_cpuif_is_pending(&t8152_cpuif[cpu], intid))
                continue;
            gicv3_cpuif_clear_pending(&t8152_cpuif[cpu], intid);
            moved = true;
            if ((u64)cpu == self)
                hv_t8152_gic_sync_vi();
            else if (cpu == boot_cpu_idx || smp_is_alive(cpu))
                hv_kick_cpu(cpu);
        }
        if (moved && !active && hv_vgic3_spi_enabled(intid))
            hv_t8152_gic_set_pending(intid);
        return;
    }

    if (!hv_soft_gic_cpuif() || intid >= HV_GIC_MAX_INTID)
        return;

    int target = hv_gic_spi_target(hv_vgic3_spi_route(intid), (int)self);
    bool active = false;
    bool moved = hv_gic_spi_unhold(intid);

    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS || !gic_cpuif[cpu].valid)
            continue;
        if (hv_gic_bitmap_test(gic_cpuif[cpu].active, intid))
            active = true;
    }
    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0 || cpu >= MAX_CPUS || cpu == target || !gic_cpuif[cpu].valid)
            continue;
        if (!hv_gic_bitmap_test(gic_cpuif[cpu].pending, intid))
            continue;
        if (hv_gic_pending_clear(&gic_cpuif[cpu], intid))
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
    struct hv_gic_cpuif *s = hv_gic_cpuif_this();
    if (s == NULL || !s->valid || intid >= HV_GIC_MAX_INTID)
        return;

    if (hv_gic_bitmap_test(s->pending, intid))
        hv_gic_pending_clear(s, intid);
}

/*
 * ICC_SGI1R_EL1.  There is no distributor to forward this to, so it is decoded
 * and delivered here: each target gets the INTID marked pending on its own
 * software CPU interface, then a physical kick so it enters EL2 and re-evaluates
 * HCR.VI for itself.  Without the kick a core already running in the guest would
 * not notice the new pending state until its next unrelated trap, which for an
 * idle core is never.
 */
void hv_gic_cpuif_send_sgi(u64 val)
{
    u32 intid = (val >> 24) & 0xf;
    bool irm = (val >> 40) & 1;
    u64 aff1 = (val >> 16) & 0xff;
    u64 aff2 = (val >> 32) & 0xff;
    u64 aff3 = (val >> 48) & 0xff;
    u64 rs = (val >> 44) & 0xf;
    u16 targets = val & 0xffff;
    int self = smp_id();
    /* Use the same frame-to-physical-CPU map as the architectural SGI path.
     * A secondary count excludes the BSP and cannot bound sparse CPU IDs. */
    for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
        int cpu = hv_vgic3_cpu_for_frame(frame);
        if (cpu < 0)
            continue;
        if (irm) {
            /* Routing mode 1 is "everyone but me". */
            if (cpu == self)
                continue;
        } else {
            u64 mpidr = smp_get_mpidr(cpu);
            u64 aff0 = mpidr & 0xff;

            if (((mpidr >> 8) & 0xff) != aff1 || ((mpidr >> 16) & 0xff) != aff2 ||
                ((mpidr >> 32) & 0xff) != aff3)
                continue;
            if ((aff0 >> 4) != rs || !(targets & (1u << (aff0 & 0xf))))
                continue;
        }

        /*
         * smp_is_alive() means "came up through the spin table", which the boot
         * CPU never does -- its flag is always clear.  Testing it alone
         * therefore dropped every IPI aimed at the boot processor.
         *
         * That is not a lost tick, it is a hang: measured with Windows running
         * nine cores, where seven sat inside an IPI handler with active=0x1
         * forever while the initiator spun waiting for a rendezvous the boot
         * CPU was never told to join.  hv_vgic.c already words this test as
         * "cpu == boot_cpu_idx || smp_is_alive(cpu)" for the same reason.
         */
        if (cpu != self && cpu != boot_cpu_idx && !smp_is_alive(cpu))
            continue;

        struct hv_gic_cpuif *t = &gic_cpuif[cpu];
        if (!t->valid)
            continue;

        hv_gic_pending_set(t, intid);

        if (cpu == self)
            hv_gic_cpuif_sync_vi();
        else
            hv_kick_cpu(cpu);
    }
}

/* Whether the guest has that PPI on at its redistributor; also yes while that is not known. */
static bool hv_gic_cpuif_ppi_on(u64 cpu, u32 intid)
{
#ifdef ENABLE_VGIC_MODULE
    u32 enabled = hv_vgic3_redist_enabled0((int)cpu); /* 0: not known */

    return intid < 32 && (enabled == 0 || (enabled & BIT(intid)) != 0);
#else
    (void)cpu;
    return intid < 32;
#endif
}

/*
 * Pend an architectural timer, unless the deadline being reported is the one
 * inherited from firmware rather than one the guest asked for.  See the
 * stale_cval_* fields for why that distinction is load-bearing.
 */
void hv_gic_cpuif_timer_pend(bool physical)
{
    if (hv_t8152_gic()) {
        hv_t8152_gic_timer_pend(physical,
                                physical ? HV_VGIC_TIMER_P_INTID : HV_VGIC_TIMER_V_INTID);
        return;
    }

    struct hv_gic_cpuif *s = hv_gic_cpuif_this();
    if (s == NULL || !s->valid)
        return;

    bool *stale = physical ? &s->stale_p : &s->stale_v;

    if (*stale) {
        u64 armed = physical ? mrs(CNTP_CVAL_EL02) : mrs(CNTV_CVAL_EL02);
        u64 residue = physical ? s->stale_cval_p : s->stale_cval_v;

        if (armed == residue)
            return;

        *stale = false;
    }

    /*
     * A PPI the guest has off at its redistributor is not delivered.  Windows never uses the
     * physical timer, so once this one is active nothing completes it, and it blocks every tick
     * after it.  The write that turns it on traps, and hv_update_fiq() asks again on that exit.
     */
    if (physical && !hv_gic_cpuif_ppi_on(smp_id(), HV_VGIC_TIMER_P_INTID))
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
    bool aux = hv_t8152_gic();

    if (cpu < 0 || cpu >= MAX_CPUS)
        return false;

    bool *stale = aux ? &t8152_cpuif_aux[cpu].stale_p : &gic_cpuif[cpu].stale_p;

    if (cval != (aux ? t8152_cpuif_aux[cpu].stale_cval_p : gic_cpuif[cpu].stale_cval_p))
        *stale = false;
    return *stale;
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
    bool stale;
    u64 residue;

    if (cpu >= MAX_CPUS)
        return true;
    if (hv_t8152_gic()) {
        const struct hv_t8152_cpuif_aux *aux = &t8152_cpuif_aux[cpu];

        if (!hv_t8152_gic_owned())
            return true;
        stale = physical ? aux->stale_p : aux->stale_v;
        residue = physical ? aux->stale_cval_p : aux->stale_cval_v;
    } else {
        const struct hv_gic_cpuif *s = hv_gic_cpuif_this();

        if (s == NULL || !s->valid)
            return true;
        stale = physical ? s->stale_p : s->stale_v;
        residue = physical ? s->stale_cval_p : s->stale_cval_v;
    }
    if (stale && (physical ? mrs(CNTP_CVAL_EL02) : mrs(CNTV_CVAL_EL02)) == residue)
        return false;
    return hv_gic_cpuif_ppi_on(cpu, intid);
}

/*
 * Route the short native-AIC startup compatibility window through one CPU-
 * interface owner, regardless of how the guest access reached EL2.
 *
 * On T8142 the architectural ICC_* register file is absent at EL1.  The image
 * scanner therefore replaces those accesses with indexed HVC sites before the
 * guest executes them.  Those HVCs normally feed the standalone emulated-GIC
 * CPU interface below.  During the native-AIC startup window, however, HCR.VI
 * is driven from the carrier queues and their IAR/EOI state must be consumed by
 * that same owner.  Letting a rewritten ICC_IAR1_EL1 read fall through to the
 * standalone model returns 0x3ff even while the carrier has a pending timer;
 * the guest takes the IRQ, sees it as spurious, and never reaches IoUnit.
 *
 * The ordinary trapped-MSR path uses this helper too.  That keeps direct
 * TALL1 traps and pre-rewritten HVC sites semantically identical instead of
 * leaving two subtly different copies of the carrier protocol.
 */
bool hv_handle_native_aic_carrier_cpuif(u64 reg, bool is_read, u64 rt, u64 regs[32],
                                               bool probe)
{
#if defined(ENABLE_VGIC_MODULE) && defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
    if (probe || !hv_native_aic_windows_active() || hv_native_aic_windows_ready())
        return false;

    /*
     * Do not split one architectural CPU interface between two state
     * machines. Once the standalone T8142 model has seen Group 1 enabled, it
     * already owns PMR, IAR, EOI, and HCR.VI. The J813 step-35 trace proved
     * that diverting only IAR/EOI to this carrier delivered INTID 18 once but
     * never observed its completion, ending in HAL_INITIALIZATION_FAILED.
     *
     * Always let the Group-1 access itself reach the standalone model so the
     * first enable establishes that ownership. Keep the software carrier only
     * as a fallback for a core that never brought up the compatibility GIC.
     */
    u64 cpu = smp_id();
    if (reg == SYSREG_ISS(ICC_IGRPEN1_EL1) || (cpu < MAX_CPUS && gic_cpuif_brought_up[cpu]))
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
                if (!PERCPU(carrier_stack_ready) && !PERCPU(carrier_delivery_proven)) {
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

        case SYSREG_ISS(ICC_IGRPEN1_EL1):
            if (is_read)
                regs[rt] = hv_vgic3_get_igrpen1();
            else
                hv_vgic3_set_igrpen1(regs[rt]);
            hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_SYSREG, is_read ? 0 : BIT(32),
                                       regs[rt]);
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
#else
    (void)reg;
    (void)is_read;
    (void)rt;
    (void)regs;
    (void)probe;
    return false;
#endif
}

bool hv_handle_t8142_gic_cpuif(u64 reg, bool is_read, u64 rt, u64 regs[32], bool probe)
{
    /* Trap-all GICv3 CPUIF uses hv_handle_t8152_gic_cpuif(). */
    if (!hv_soft_gic_cpuif() || hv_t8152_gic())
        return false;

    u64 cpu = smp_id();
    if (cpu >= MAX_CPUS)
        return false;

    if (hv_handle_native_aic_carrier_cpuif(reg, is_read, rt, regs, probe))
        return true;

    struct hv_gic_cpuif *s = &gic_cpuif[cpu];

    if (!s->valid) {
        /* Architectural reset values, so a read before any write is not a lie. */
        s->pmr = 0;
        s->bpr1 = 0;
        s->igrpen0 = 0;
        s->igrpen1 = 0;
        s->ctlr = 0;
        memset(s->pending, 0, sizeof(s->pending));
        memset(s->active, 0, sizeof(s->active));
        s->pending_words = 0;
        s->active_words = 0;
        s->running = 0xff;
        s->valid = true;
    }

    switch (reg) {
        case SYSREG_ISS(ICC_PMR_EL1):
            if (is_read) {
                regs[rt] = s->pmr;
            } else if (!probe) {
                s->pmr = regs[rt] & 0xff;
                /* Lowering IRQL unmasks: re-evaluate before returning. */
                hv_gic_cpuif_sync_vi();
            }
            break;

        case SYSREG_ISS(ICC_BPR1_EL1):
            if (is_read)
                regs[rt] = s->bpr1;
            else if (!probe)
                s->bpr1 = regs[rt] & 0x7;
            break;

        case SYSREG_ISS(ICC_IGRPEN0_EL1):
            if (is_read)
                regs[rt] = s->igrpen0;
            else if (!probe)
                s->igrpen0 = regs[rt] & 1;
            break;

        case SYSREG_ISS(ICC_IGRPEN1_EL1):
            if (is_read) {
                regs[rt] = s->igrpen1;
            } else if (!probe) {
                u64 was = s->igrpen1;
                s->igrpen1 = regs[rt] & 1;
#ifdef ENABLE_VGIC_MODULE
                /* Keep transition diagnostics and fallback gates coherent. */
                hv_vgic3_set_igrpen1(s->igrpen1);
#endif
                /*
                 * Only the first enable is treated as bring-up.  An OS may
                 * toggle Group 1 around a critical section, and re-running the
                 * reset below on such a toggle would discard an interrupt the
                 * guest had already acknowledged but not yet completed.
                 */
                if (s->igrpen1 && !was && !gic_cpuif_brought_up[cpu]) {
                    /*
                     * The OS is initializing this CPU interface.  Anything
                     * pending or active here predates it and belongs to
                     * firmware, so start from the architectural reset state and
                     * record the expired deadlines that must not be mistaken
                     * for the guest's own.
                     */
                    memset(s->pending, 0, sizeof(s->pending));
                    memset(s->active, 0, sizeof(s->active));
                    s->pending_words = 0;
                    s->active_words = 0;
                    __atomic_thread_fence(__ATOMIC_RELEASE);
                    s->running = 0xff;

                    /*
                     * Take ownership of physical IRQ routing on this core.
                     *
                     * Both halves of delivery need it: a physical AIC IRQ only
                     * reaches hv_exc_irq() while HCR.IMO is set, and HCR.VI is
                     * only signalled to the guest while it is set.  Until now
                     * sync_vi() raised it as a side effect of the first pending
                     * timer tick, which is too late for a device -- the AIC
                     * would deliver to EL1, where an OS driving an emulated
                     * GICv3 cannot acknowledge it and the level would never
                     * drop.
                     *
                     * This is the safe moment: the guest has just enabled its
                     * CPU interface, Mu is gone, and the AIC master enable is
                     * still off until the first GICD_ISENABLER for an SPI
                     * (hv_vgic_arm_device_delivery()), so no physical interrupt
                     * can be asserted while the route changes underneath it.
                     */
                    hv_write_hcr(mrs(HCR_EL2) | HCR_IMO);
                    u64 pctl = mrs(CNTP_CTL_EL02);
                    u64 vctl = mrs(CNTV_CTL_EL02);
                    s->stale_p = (pctl & CNTx_CTL_ISTATUS) != 0;
                    s->stale_v = (vctl & CNTx_CTL_ISTATUS) != 0;
                    s->stale_cval_p = mrs(CNTP_CVAL_EL02);
                    s->stale_cval_v = mrs(CNTV_CVAL_EL02);

                    printf("HV: T8142: guest enabled emulated GIC group 1 on CPU %d; "
                           "timer PPIs %d/%d deliverable (inherited expiry p=%d v=%d)\n",
                           (int)cpu, HV_VGIC_TIMER_P_INTID, HV_VGIC_TIMER_V_INTID, s->stale_p,
                           s->stale_v);

                    /* From here on other CPUs may pend SPIs here; before, the reset lost them. */
                    __atomic_store_n(&gic_cpuif_brought_up[cpu], true, __ATOMIC_SEQ_CST);
                    __atomic_thread_fence(__ATOMIC_SEQ_CST);
                    hv_gic_spi_release_held();
                }
            }
            break;

        case SYSREG_ISS(ICC_SRE_EL1):
            /*
             * System-register access is the only interface we present; there
             * is no MMIO CPU interface to fall back to.  SRE is therefore
             * RAO/WI, which is exactly how a GICv3 with no memory-mapped
             * interface behaves.
             */
            if (is_read)
                regs[rt] = ICC_SRE_SRE | ICC_SRE_DFB | ICC_SRE_DIB;
            break;

        case SYSREG_ISS(ICC_CTLR_EL1):
            if (is_read) {
                /*
                 * Report 5 priority bits and 16-bit INTIDs, and leave ExtRange
                 * clear -- the kernel tests that bit before using extended
                 * INTIDs, and the emulated distributor does not implement them.
                 */
                regs[rt] = (4UL << 8);
            } else if (!probe) {
                s->ctlr = regs[rt];
            }
            break;

        case SYSREG_ISS(ICC_IAR1_EL1): {
            if (!is_read)
                break;

            int selected = hv_gic_cpuif_select(s);
            if (selected < 0) {
                regs[rt] = GIC_SPURIOUS_INTID;
                break;
            }
            u32 intid = (u32)selected;

            /*
             * Lowest INTID wins.  With one producer this is not a priority
             * decision, it is just a deterministic order; see the note on
             * hv_gic_cpuif_sync_vi() about priority not being modelled.
             *
             * A probe must not acknowledge: the pre-emptive image scan runs
             * this decoder over every word of the guest's text to decide what
             * to redirect, and consuming an interrupt while asking would drop
             * it on the floor before the guest ever ran.
             */
            if (!probe) {
                hv_gic_pending_clear(s, intid);
                hv_gic_active_set(s, intid);
                s->running = hv_gic_cpuif_priority(intid);
                gic_cpuif_ack_count[cpu]++;
                hv_gic_cpuif_note_clock(cpu, intid);
                hv_gic_cpuif_sync_vi();
                /*
                 * First acknowledgement per core only.  The clock ticks
                 * forever once it works; logging every one is what turned a
                 * previous diagnostic into an 885k-line flood that stalled the
                 * boot it was meant to observe.
                 */
                if (!gic_cpuif_acked[cpu]) {
                    gic_cpuif_acked[cpu] = true;
                    printf("HV: T8142: guest acknowledged emulated INTID %u on CPU %d "
                           "from pc 0x%lx spsr 0x%lx\n",
                           intid, (int)cpu, mrs(ELR_EL2), mrs(SPSR_EL2));
                }
            }
            regs[rt] = intid;
            break;
        }

        case SYSREG_ISS(ICC_HPPIR1_EL1): {
            /* Same selection as IAR1, without acknowledging it. */
            if (!is_read)
                break;

            int selected = hv_gic_cpuif_select(s);
            regs[rt] = (selected >= 0) ? (u64)selected : GIC_SPURIOUS_INTID;
            break;
        }

        case SYSREG_ISS(ICC_RPR_EL1):
            /* Idle priority while nothing is active, otherwise the one value
             * a single-producer interface can honestly report. */
            if (is_read)
                regs[rt] = s->running;
            break;

        case SYSREG_ISS(ICC_EOIR1_EL1):
        case SYSREG_ISS(ICC_DIR_EL1): {
            if (is_read)
                break;

            u32 intid = regs[rt] & 0xffffff;
            if (intid < HV_GIC_MAX_INTID && !probe) {
                hv_gic_active_clear(s, intid);
                s->running = hv_gic_cpuif_recompute_running(s);
                gic_cpuif_eoi_count[cpu]++;
                if (!gic_cpuif_eoi_logged[cpu]) {
                    gic_cpuif_eoi_logged[cpu] = true;
                    printf("HV: T8142: guest completed emulated INTID %u on CPU %d\n", intid,
                           (int)cpu);
                }
                /*
                 * PPIs deliberately keep their pending bit.  The GTDT declares
                 * both timer GSIVs level-triggered, and the guest's own re-arm
                 * is what drops the level -- hv_update_fiq() stops re-asserting
                 * once CNTx_CTL.ISTATUS clears.  Dropping it here instead would
                 * lose a tick whose deadline had already passed again.
                 *
                 * An SPI is the opposite case, because its level lives in real
                 * hardware rather than in this model.  Reading AIC EVENT both
                 * acknowledged and auto-masked the source, so completion has to
                 * clear the software pending bit and unmask the physical line
                 * again.  If the device is still asserting, the AIC raises a
                 * fresh event immediately and hv_exc_irq() marks it pending
                 * once more; leaving the bit set instead would re-signal an
                 * interrupt the hardware never repeated.
                 */
                if (intid >= 32) {
                    hv_gic_pending_clear(s, intid);
                    /*
                     * Only re-arm a line m1n1 owns.  A purely virtual SPI has
                     * no AIC line behind it, and unmasking the same-numbered
                     * real one is how an unowned device ends up asserting at
                     * a CPU with no handler -- see hv_aic_alias_is_owned().
                     */
                    if (hv_aic_alias_is_owned(intid) && hv_vgic3_spi_enabled(intid))
                        aic_set_mask(hv_aic_alias_to_physical(intid), false);
                } else if (intid == HV_VGIC_TIMER_P_INTID &&
                           !hv_timer_firing(mrs(CNTP_CTL_EL02))) {
                    hv_gic_pending_clear(s, intid);
                } else if (intid == HV_VGIC_TIMER_V_INTID &&
                           !hv_timer_firing(mrs(CNTV_CTL_EL02))) {
                    hv_gic_pending_clear(s, intid);
                }
                hv_gic_cpuif_sync_vi();
            }
            break;
        }

        case SYSREG_ISS(ICC_SGI1R_EL1):
            if (!is_read && !probe)
                hv_gic_cpuif_send_sgi(regs[rt]);
            break;

        default:
            return false;
    }

    return true;
}
