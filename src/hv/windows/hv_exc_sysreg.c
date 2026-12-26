/* SPDX-License-Identifier: MIT */

#include "hv_exc_internal.h"
#include "hv_psci_suspend.h"
#include "hv_s2r.h"
#include "hv_s2r_soc.h"
#include "hv_sleep.h"
#include "hv_soc_sleep.h"
#include "usb.h"

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
static bool t8142_sysreg_assist_logged;
#endif

#define SYSREG_MAP_IF(sr, to, available)                                                           \
    case SYSREG_ISS(sr):                                                                           \
        if (!(available))                                                                          \
            return false;                                                                          \
        if (is_read)                                                                               \
            regs[rt] = _mrs(sr_tkn(to));                                                           \
        else                                                                                       \
            _msr(sr_tkn(to), regs[rt]);                                                            \
        return true;

#define SYSREG_MAP(sr, to)                                                                         \
    case SYSREG_ISS(sr):                                                                           \
        if (is_read)                                                                               \
            regs[rt] = _mrs(sr_tkn(to));                                                           \
        else                                                                                       \
            _msr(sr_tkn(to), regs[rt]);                                                            \
        return true;

#define SYSREG_PASS(sr)                                                                            \
    case SYSREG_ISS(sr):                                                                           \
        if (is_read)                                                                               \
            regs[rt] = _mrs(sr_tkn(sr));                                                           \
        else                                                                                       \
            _msr(sr_tkn(sr), regs[rt]);                                                            \
        return true;

#define SYSREG_APPLE_MAP(sr, to)                                                                   \
    case SYSREG_ISS(sr):                                                                           \
        if (!(cpu_features->apple_sysregs_unlocked))                                               \
            return false;                                                                          \
        if (is_read)                                                                               \
            regs[rt] = _mrs(sr_tkn(to));                                                           \
        else                                                                                       \
            _msr(sr_tkn(to), regs[rt]);                                                            \
        return true;

#define SYSREG_APPLE_PASS(sr)                                                                      \
    case SYSREG_ISS(sr):                                                                           \
        if (!(cpu_features->apple_sysregs_unlocked))                                               \
            return false;                                                                          \
        if (is_read)                                                                               \
            regs[rt] = _mrs(sr_tkn(sr));                                                           \
        else                                                                                       \
            _msr(sr_tkn(sr), regs[rt]);                                                            \
        return true;

/*
 * Identical to SYSREG_PASS, except that `clr` is cleared from the
 * value handed to the guest.  For ID registers whose hardware answer is
 * architecturally correct but advertises a feature the guest must not reach.
 */
#define SYSREG_PASS_CLR(sr, clr)                                                                   \
    case SYSREG_ISS(sr):                                                                           \
        if (is_read)                                                                               \
            regs[rt] = _mrs(sr_tkn(sr)) & ~((u64)(clr));                                           \
        else                                                                                       \
            _msr(sr_tkn(sr), regs[rt]);                                                            \
        return true;

/* ID_AA64DFR0_EL1.PMUVer, bits [11:8]. */
#define ID_AA64DFR0_PMUVER_MASK (0xfUL << 8)

/*
 * Some CPUs lock or remove the Apple implementation-defined PMC register bank.
 * Accessing it from EL2 can abort, so the Apple-to-architectural redirect below
 * is restricted to CPUs whose feature table exposes the bank.  Windows preboot only requires a
 * monotonic cycle source plus well-defined PMU control registers.  Present a
 * deliberately counter-free PMUv3 view and consume writes in software.  This
 * is equivalent to the instruction-level compatibility contract previously
 * proven with patched binaries, but keeps every Microsoft image untouched.
 */
static u64 hv_sw_pmcr[MAX_CPUS];

bool hv_handle_software_pmu(u64 reg, bool is_read, u64 rt, u64 regs[32])
{
    if (cpu_features->apple_sysregs_unlocked && !hv_windows_nested_el2_enabled())
        return false;

    u32 op0 = FIELD_GET(ESR_ISS_MSR_OP0, reg);
    u32 op1 = FIELD_GET(ESR_ISS_MSR_OP1, reg);
    u32 crn = FIELD_GET(ESR_ISS_MSR_CRn, reg);
    u32 crm = FIELD_GET(ESR_ISS_MSR_CRm, reg);

    if (reg == SYSREG_ISS(SYS_PMCCNTR_EL0)) {
        if (is_read) {
            struct hv_guest_diag *d = &hv_guest_diag[smp_id()];

            regs[rt] = hv_host_counter();
            d->pmc_reads++;
            d->pmc_last = regs[rt];
        }
        return true;
    }

    if (reg == SYSREG_ISS(SYS_PMCR_EL0)) {
        u64 cpu = smp_id();
        /*
         * When FEAT_NV2 nested virtualization is enabled, Windows Hyper-V
         * (hvaa64.exe) requires PMCR_EL0.N >= 2 event counters. Keep LC=1
         * and N=2 while preserving guest-writable enable/divider bits.
         */
        u64 base = hv_windows_nested_el2_enabled() ? ((2ULL << 11) | BIT(6)) : 0ULL;
        if (is_read) {
            regs[rt] = base | (cpu < MAX_CPUS ? hv_sw_pmcr[cpu] : 0ULL);
        } else if (cpu < MAX_CPUS) {
            hv_sw_pmcr[cpu] = regs[rt] & (BIT(0) | BIT(3) | BIT(4) | BIT(5) | BIT(6));
        }
        return true;
    }

    /* Architectural PMUv3 control/event/interrupt registers: RAZ/WI. */
    if (op0 == 3 &&
        ((op1 == 3 && crn == 9 && crm >= 12 && crm <= 14) ||
         (op1 == 3 && crn == 14 && crm >= 8 && crm <= 15) ||
         (op1 == 0 && crn == 9 && crm == 14))) {
        if (is_read)
            regs[rt] = 0;
        return true;
    }

    return false;
}

/*
 * Guest TLBI traps by kind, for the one line hv_start() prints at guest exit;
 * see docs/windows-tlbi-trap-count.md.  Diagnostic only: the unlocked MSR
 * handler calls the counter first, with the trap's encoding by value, and then
 * dispatches exactly as before, so the OS-to-IS rewrite below is unchanged.
 *
 * Each record has one writer, its CPU, and its own 64-byte line, as in
 * struct hv_el2_acct.  The boot CPU only reads them, once, after the join.
 */
struct hv_tlbi_traps {
    u64 os;    /* the four forms the rewrite handles: VMALLE1OS, VAE1OS, ASIDE1OS, RVAE1OS */
    u64 is;    /* EL1 inner-shareable: op1 0, CRn 8, CRm 3 or the range forms' CRm 2 */
    u64 other; /* every other TLBI or TLBI nXS encoding (op0 1, CRn 8 or 9) */
} ALIGNED(64);

static struct hv_tlbi_traps hv_tlbi_traps[MAX_CPUS];

static inline void hv_count_tlbi_trap(u64 reg)
{
    u64 crn = FIELD_GET(ESR_ISS_MSR_CRn, reg);

    if (FIELD_GET(ESR_ISS_MSR_OP0, reg) != 1 || (crn != 8 && crn != 9))
        return;

    u32 cpu = smp_id();

    if (cpu >= MAX_CPUS)
        return;

    struct hv_tlbi_traps *t = &hv_tlbi_traps[cpu];
    u64 *kind;

    switch (reg) {
        case SYSREG_ISS(sys_reg(1, 0, 8, 1, 0)): /* VMALLE1OS */
        case SYSREG_ISS(sys_reg(1, 0, 8, 1, 1)): /* VAE1OS */
        case SYSREG_ISS(sys_reg(1, 0, 8, 1, 2)): /* ASIDE1OS */
        case SYSREG_ISS(sys_reg(1, 0, 8, 5, 1)): /* RVAE1OS */
            kind = &t->os;
            break;
        default: {
            u64 crm = FIELD_GET(ESR_ISS_MSR_CRm, reg);

            if (crn == 8 && FIELD_GET(ESR_ISS_MSR_OP1, reg) == 0 && (crm == 2 || crm == 3))
                kind = &t->is;
            else
                kind = &t->other;
        }
    }

    /* Single writer: a relaxed store keeps the boot CPU's later load untorn. */
    __atomic_store_n(kind, *kind + 1, __ATOMIC_RELAXED);
}

void hv_report_tlbi_traps(void)
{
    static bool reported;
    u64 os = 0, is = 0, other = 0;

    if (reported)
        return;
    reported = true;

    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        os += __atomic_load_n(&hv_tlbi_traps[cpu].os, __ATOMIC_RELAXED);
        is += __atomic_load_n(&hv_tlbi_traps[cpu].is, __ATOMIC_RELAXED);
        other += __atomic_load_n(&hv_tlbi_traps[cpu].other, __ATOMIC_RELAXED);
    }

    printf("HV TLBI TRAPS os=%lu is=%lu other=%lu\n", os, is, other);
}

/* ID_AA64PFR0_EL1.EL0 and .EL1 both 0b0001: no AArch32 at EL0 or EL1 (Arm ARM). */
static bool hv_aarch64_only(void)
{
    u64 pfr0 = _mrs(sr_tkn(ID_AA64PFR0_EL1));

    return (pfr0 & 0xf) == 1 && ((pfr0 >> 4) & 0xf) == 1;
}

/*
 * Lock-free direct (Aff1, Aff0) -> physical CPU index lookup table for Apple
 * Fast-IPI dispatch (SYS_IMP_APL_IPI_RR_LOCAL_EL1 / GLOBAL_EL1).
 *
 * Populated in cached .bss once SMP bringup completes (hv_init() and
 * hv_start_session()) so guest IPIs execute in hv_handle_msr_unlocked()
 * without acquiring the global bhl spinlock or scanning MAX_CPUS entries in
 * uncached .bss.smp_shared spin_table[].
 *
 * Aff1 (MPIDR[15:8]) encodes cluster (bits [2:0]) and die (bits [6:3]: bit 3
 * on M1-M3 Ultra, bit 4 on M5 Ultra). 64 x 16 covers Aff1 0..63 and up to 16
 * cores/cluster across M1-M6 single- and multi-die SoCs. Any unmapped,
 * out-of-range, or colliding target returns -1 so the trap falls through
 * cleanly to locked hv_handle_msr().
 */
#define HV_IPI_MAX_AFF1      64u
#define HV_IPI_MAX_AFF0      16u
#define HV_IPI_MAP_EMPTY     ((s8) - 1)
#define HV_IPI_MAP_COLLISION ((s8) - 2)

_Static_assert(MAX_CPUS <= 64, "u64 hv_ipi_valid_mask requires MAX_CPUS <= 64");

static s8 hv_ipi_cpu_map[HV_IPI_MAX_AFF1][HV_IPI_MAX_AFF0];
static u32 hv_ipi_cpu_mpidr[MAX_CPUS];
static u64 hv_ipi_valid_mask;
static bool hv_ipi_map_ready;

void hv_ipi_map_init(void)
{
    __atomic_store_n(&hv_ipi_map_ready, false, __ATOMIC_RELEASE);
    memset(hv_ipi_cpu_map, (int)(u8)HV_IPI_MAP_EMPTY, sizeof(hv_ipi_cpu_map));
    memset(hv_ipi_cpu_mpidr, 0, sizeof(hv_ipi_cpu_mpidr));
    hv_ipi_valid_mask = 0;

    for (int i = 0; i < MAX_CPUS; i++) {
        /*
         * Include boot_cpu_idx explicitly: on non-T8152 SoCs the boot CPU
         * never comes up through the spin table, so smp_is_alive() is false
         * for it even though its MPIDR is valid.
         */
        if (i != boot_cpu_idx && !smp_is_alive(i))
            continue;

        u32 mpidr = (u32)(smp_get_mpidr(i) & 0xffffffu);
        u32 aff0 = mpidr & 0xffu;
        u32 aff1 = (mpidr >> 8) & 0xffu;

        hv_ipi_cpu_mpidr[i] = mpidr;
        hv_ipi_valid_mask |= BIT(i);
        if (aff1 < HV_IPI_MAX_AFF1 && aff0 < HV_IPI_MAX_AFF0) {
            if (hv_ipi_cpu_map[aff1][aff0] == HV_IPI_MAP_EMPTY)
                hv_ipi_cpu_map[aff1][aff0] = (s8)i;
            else
                hv_ipi_cpu_map[aff1][aff0] = HV_IPI_MAP_COLLISION;
        }
    }

    __atomic_store_n(&hv_ipi_map_ready, true, __ATOMIC_RELEASE);
}

bool hv_ipi_kick_fast(int cpu)
{
    if (cpu < 0 || cpu >= MAX_CPUS || !hv_fast_ipi() || hv_soc_caps_get()->allows_no_fast_ipi ||
        !__atomic_load_n(&hv_ipi_map_ready, __ATOMIC_ACQUIRE))
        return false;
    if (!(hv_ipi_valid_mask & BIT(cpu)))
        return false;

    u32 mpidr = hv_ipi_cpu_mpidr[cpu];
    sysop("dsb ishst");
    msr(SYS_IMP_APL_IPI_RR_GLOBAL_EL1, (mpidr & 0xffu) | ((mpidr & 0xff00u) << 8));
    return true;
}

static int hv_ipi_lookup_target(bool global, u64 reg_val)
{
    if (!__atomic_load_n(&hv_ipi_map_ready, __ATOMIC_ACQUIRE))
        return -1;

    u32 aff0 = (u32)(reg_val & 0xffu);
    u32 aff1;
    u32 expected_mpidr;

    if (global) {
        aff1 = (u32)((reg_val >> 16) & 0xffu);
        expected_mpidr = (aff1 << 8) | aff0;
    } else {
        u32 self_mpidr = (u32)(mrs(MPIDR_EL1) & 0xffff00u);
        aff1 = (self_mpidr >> 8) & 0xffu;
        expected_mpidr = self_mpidr | aff0;
    }

    if (aff1 >= HV_IPI_MAX_AFF1 || aff0 >= HV_IPI_MAX_AFF0)
        return -1;

    int cpu = hv_ipi_cpu_map[aff1][aff0];
    if (cpu < 0 || cpu >= MAX_CPUS || !(hv_ipi_valid_mask & BIT(cpu)))
        return -1;

    if (global) {
        if ((hv_ipi_cpu_mpidr[cpu] & 0xffffu) != expected_mpidr)
            return -1;
    } else {
        if (hv_ipi_cpu_mpidr[cpu] != expected_mpidr)
            return -1;
    }

    return cpu;
}

static bool hv_ipi_dispatch(int target, bool global, u64 reg_val)
{
    hv_el2_cause(HV_EL2_IRQ);
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    __atomic_fetch_add(&pcpu[target].guest_ipi_send_count, 1, __ATOMIC_RELAXED);
    HV_NATIVE_AIC_HOT_TRACE(HV_NATIVE_AIC_TRACE_IPI_SEND, target, reg_val);
    if (hv_guest_ipi_queue_pre_config_carrier(target))
        return true;
#endif
    __atomic_store_n(&pcpu[target].ipi_queued, true, __ATOMIC_RELEASE);
    /*
     * The target can take and clear the physical Fast-IPI as soon as the
     * system-register write is sent.  Ensure the guest-origin tag store (and
     * all prior guest stores to inner-shareable memory) are visible to the
     * target before ringing the doorbell; otherwise the target may observe the
     * FIQ before this cache line and discard the Windows IPI as an EL2-only
     * rendezvous.
     */
    if (hv_fast_ipi()) {
        sysop("dsb ishst");
        if (global)
            msr(SYS_IMP_APL_IPI_RR_GLOBAL_EL1, reg_val);
        else
            msr(SYS_IMP_APL_IPI_RR_LOCAL_EL1, reg_val);
    } else {
        sysop("dsb sy");
        hv_kick_cpu(target);
    }
    return true;
}

bool hv_handle_msr_unlocked(struct exc_info *ctx, u64 iss)
{
    u64 reg = iss & (ESR_ISS_MSR_OP0 | ESR_ISS_MSR_OP2 | ESR_ISS_MSR_OP1 | ESR_ISS_MSR_CRn |
                     ESR_ISS_MSR_CRm);
    u64 rt = FIELD_GET(ESR_ISS_MSR_Rt, iss);
    bool is_read = iss & ESR_ISS_MSR_DIR;

    u64 *regs = ctx->regs;

    regs[31] = 0;

    hv_count_tlbi_trap(reg);

    if (hv_handle_software_pmu(reg, is_read, rt, regs))
        return true;

    /* Trap-all GICv3 CPU interface (T8152 and T8142 nested/soft-trapall). */
    if (hv_handle_t8152_gic_cpuif(reg, is_read, rt, regs))
        return true;

    /* FEAT_NV2 Virtual EL2 sysregs, TLBIs, ATs, ID regs, ICH_*, CNTHP/V. */
    if (FIELD_GET(ESR_EC, ctx->esr) == ESR_EC_MSR && hv_nv2_handle_l1_sysreg(ctx, ctx->esr))
        return true;

    /* Keep non-VM EL1 children (winload/hvloader) consistent with NV2 ID regs
     * and service HFGWTR_EL2 VBAR_EL1/SCTLR_EL1 vector-tracking traps. */
    if (hv_nv2_cpu_armed()) {
        if (is_read && reg == SYSREG_ISS(sys_reg(3, 1, 0, 0, 0))) {
            if (rt < 31)
                regs[rt] = hv_nv2_read_ccsidr_pub(false);
            return true;
        }
        if (reg == SYSREG_ISS(sys_reg(3, 2, 0, 0, 0))) {
            if (is_read) {
                if (rt < 31)
                    regs[rt] = hv_nv2_read_csselr_pub();
            } else {
                hv_nv2_write_csselr_pub(rt < 31 ? regs[rt] : 0);
            }
            return true;
        }
        if (!is_read && reg == SYSREG_ISS(sys_reg(3, 0, 12, 0, 0))) {
            msr(VBAR_EL12, rt < 31 ? regs[rt] : 0);
            sysop("isb");
            hv_track_t8142_undef_vector(ctx);
            return true;
        }
        if (!is_read && reg == SYSREG_ISS(sys_reg(3, 0, 1, 0, 0))) {
            msr(SCTLR_EL12, rt < 31 ? regs[rt] : 0);
            sysop("isb");
            hv_track_t8142_undef_vector(ctx);
            return true;
        }
        if (is_read &&
            FIELD_GET(ESR_ISS_MSR_OP0, reg) == 3 &&
            FIELD_GET(ESR_ISS_MSR_OP1, reg) == 0 &&
            FIELD_GET(ESR_ISS_MSR_CRn, reg) == 0 &&
            FIELD_GET(ESR_ISS_MSR_CRm, reg) >= 1 &&
            FIELD_GET(ESR_ISS_MSR_CRm, reg) <= 7) {
            if (rt < 31)
                regs[rt] = hv_nv2_idreg((unsigned)FIELD_GET(ESR_ISS_MSR_CRm, reg),
                                        (unsigned)FIELD_GET(ESR_ISS_MSR_OP2, reg));
            return true;
        }
    }

    /*
     * Direct TALL1 traps and pre-rewritten HVC sites must reach the same
     * T8142 CPU-interface owner. Otherwise a direct EOIR can complete a
     * different state machine from the IAR that supplied its INTID.
     */
    if (hv_handle_t8142_gic_cpuif(reg, is_read, rt, regs, false))
        return true;

    if (hv_handle_native_aic_carrier_cpuif(reg, is_read, rt, regs, false))
        return true;

    switch (reg) {
        SYSREG_APPLE_PASS(SYS_IMP_APL_CORE_NRG_ACC_DAT);
        SYSREG_APPLE_PASS(SYS_IMP_APL_CORE_SRM_NRG_ACC_DAT);
        case SYSREG_ISS(sys_reg(3, 3, 14, 0, 1)): /* CNTPCT_EL0 */
            if (!is_read || !hv_soc_caps_get()->trap_el1_cntpct)
                return false;
            /* Raw alias ticks run at 24 MHz, while CNTFRQ and physical timer
             * compare values use 1 GHz. Share the qualified host scale/epoch. */
            regs[rt] = get_ticks();
            return true;
        case SYSREG_ISS(sys_reg(3, 3, 14, 0, 2)): /* CNTVCT_EL0 */
            if (!is_read)
                return false;
            regs[rt] = get_ticks() - mrs(CNTVOFF_EL2);
            return true;
            /* Architectural timer, for ECV */
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
#define SYSREG_MAP_REFLECT(sr, to, physical, control)                                              \
    case SYSREG_ISS(sr):                                                                           \
        if (is_read) {                                                                             \
            regs[rt] = hv_t8152_gic_timer_guest_read(physical, control, _mrs(sr_tkn(to)));         \
        } else {                                                                                   \
            _msr(sr_tkn(to), regs[rt]);                                                            \
            hv_timer_reflect_guest_rearm(physical, control, regs[rt], regs[18] != 0);              \
        }                                                                                          \
        return true;

            SYSREG_MAP_REFLECT(SYS_CNTV_CTL_EL0, SYS_CNTV_CTL_EL02, false, true)
            SYSREG_MAP_REFLECT(SYS_CNTV_CVAL_EL0, SYS_CNTV_CVAL_EL02, false, false)
            SYSREG_MAP_REFLECT(SYS_CNTV_TVAL_EL0, SYS_CNTV_TVAL_EL02, false, false)
            SYSREG_MAP_REFLECT(SYS_CNTP_CTL_EL0, SYS_CNTP_CTL_EL02, true, true)
        case SYSREG_ISS(SYS_CNTP_CVAL_EL0): /* as the others, less hv_timer_skew */
            if (is_read) {
                regs[rt] = hv_s2r_soc_shift(
                    hv_t8152_gic_timer_guest_read(true, false, mrs(CNTP_CVAL_EL02)), hv_timer_skew);
            } else {
                msr(CNTP_CVAL_EL02, hv_s2r_soc_shift(regs[rt], -hv_timer_skew));
                hv_timer_reflect_guest_rearm(true, false, regs[rt], regs[18] != 0);
            }
            return true;
            SYSREG_MAP_REFLECT(SYS_CNTP_TVAL_EL0, SYS_CNTP_TVAL_EL02, true, false)
#undef SYSREG_MAP_REFLECT
#else
            SYSREG_MAP(SYS_CNTV_CTL_EL0, SYS_CNTV_CTL_EL02)
            SYSREG_MAP(SYS_CNTV_CVAL_EL0, SYS_CNTV_CVAL_EL02)
            SYSREG_MAP(SYS_CNTV_TVAL_EL0, SYS_CNTV_TVAL_EL02)
            SYSREG_MAP(SYS_CNTP_CTL_EL0, SYS_CNTP_CTL_EL02)
            SYSREG_MAP(SYS_CNTP_CVAL_EL0, SYS_CNTP_CVAL_EL02)
            SYSREG_MAP(SYS_CNTP_TVAL_EL0, SYS_CNTP_TVAL_EL02)
#endif
            /* Spammy stuff seen on t600x p-cores */
            /* These are PMU/PMC registers */
            SYSREG_APPLE_PASS(sys_reg(3, 2, 15, 12, 0));
            SYSREG_APPLE_PASS(sys_reg(3, 2, 15, 13, 0));
            SYSREG_APPLE_PASS(sys_reg(3, 2, 15, 14, 0));
            SYSREG_APPLE_PASS(sys_reg(3, 2, 15, 15, 0));
            SYSREG_APPLE_PASS(sys_reg(3, 1, 15, 7, 0));
            SYSREG_APPLE_PASS(sys_reg(3, 1, 15, 8, 0));
            SYSREG_APPLE_PASS(sys_reg(3, 1, 15, 9, 0));
            SYSREG_APPLE_PASS(sys_reg(3, 1, 15, 10, 0));
            /* Noisy traps */
            SYSREG_APPLE_PASS(SYS_IMP_APL_HID4)
            SYSREG_APPLE_PASS(SYS_IMP_APL_EHID4)
            /* We don't normally trap these, but if we do, they're noisy */
            SYSREG_APPLE_PASS(SYS_IMP_APL_GXF_STATUS_EL1)
            SYSREG_PASS(SYS_IMP_APL_CNTVCT_ALIAS_EL0)
            SYSREG_APPLE_PASS(SYS_IMP_APL_TPIDR_GL1)
            SYSREG_APPLE_MAP(SYS_IMP_APL_SPSR_GL1, SYS_IMP_APL_SPSR_GL12)
            SYSREG_APPLE_MAP(SYS_IMP_APL_ASPSR_GL1, SYS_IMP_APL_ASPSR_GL12)
            SYSREG_APPLE_MAP(SYS_IMP_APL_ELR_GL1, SYS_IMP_APL_ELR_GL12)
            SYSREG_APPLE_MAP(SYS_IMP_APL_ESR_GL1, SYS_IMP_APL_ESR_GL12)
            SYSREG_APPLE_MAP(SYS_IMP_APL_SPRR_PERM_EL1, SYS_IMP_APL_SPRR_PERM_EL12)
            SYSREG_APPLE_MAP(SYS_IMP_APL_APCTL_EL1, SYS_IMP_APL_APCTL_EL12)
            SYSREG_APPLE_MAP(SYS_IMP_APL_AMX_CTL_EL1, SYS_IMP_APL_AMX_CTL_EL12)
            /* FIXME:Might be wrong */
            SYSREG_APPLE_PASS(SYS_IMP_APL_AMX_STATE_T)
            /* pass through PMU handling */
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMCR1)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMCR2)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMCR3)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMCR4)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMESR0)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMESR1)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMSR)
#ifndef DEBUG_PMU_IRQ
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC0)
#endif
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC1)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC2)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC3)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC4)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC5)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC6)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC7)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC8)
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC9)

            // spammy ntoskrnl regs
            SYSREG_APPLE_PASS(SYS_IMP_APL_L2C_ERR_STS)

            SYSREG_PASS(sys_reg(2, 0, 0, 1, 4))
            SYSREG_PASS(sys_reg(2, 0, 0, 1, 5))
            SYSREG_PASS(sys_reg(2, 0, 0, 1, 6))
            SYSREG_PASS(sys_reg(2, 0, 0, 1, 7))

            SYSREG_PASS(sys_reg(2, 0, 0, 2, 4))
            SYSREG_PASS(sys_reg(2, 0, 0, 2, 5))
            SYSREG_PASS(sys_reg(2, 0, 0, 2, 6))
            SYSREG_PASS(sys_reg(2, 0, 0, 2, 7))

            SYSREG_PASS(sys_reg(2, 0, 0, 3, 4))
            SYSREG_PASS(sys_reg(2, 0, 0, 3, 5))
            SYSREG_PASS(sys_reg(2, 0, 0, 3, 6))
            SYSREG_PASS(sys_reg(2, 0, 0, 3, 7))

            SYSREG_PASS(sys_reg(2, 0, 0, 4, 4))
            SYSREG_PASS(sys_reg(2, 0, 0, 4, 5))

            SYSREG_PASS(sys_reg(2, 0, 0, 5, 4))
            SYSREG_PASS(sys_reg(2, 0, 0, 5, 5))

            // these seem debugging related but looks like windbg/m1n1 debugger still works
            SYSREG_PASS(sys_reg(2, 0, 0, 0, 4))
            SYSREG_PASS(sys_reg(2, 0, 0, 0, 5))
            SYSREG_PASS(sys_reg(2, 0, 0, 0, 6))
            SYSREG_PASS(sys_reg(2, 0, 0, 0, 7))
            SYSREG_PASS(sys_reg(2, 0, 1, 1, 4))

#ifdef ENABLE_VGIC_MODULE
        /* Apple cores need these software GICv3 CPU-interface registers. */
        case SYSREG_ISS(ICC_SRE_EL1):
            if (is_read)
                regs[rt] = ICC_SRE_SRE;
            return true;
        case SYSREG_ISS(ICC_PMR_EL1):
            if (is_read)
                regs[rt] = PERCPU(vgic_pmr);
            else
                PERCPU(vgic_pmr) = regs[rt];
            return true;
        case SYSREG_ISS(ICC_CTLR_EL1):
        case SYSREG_ISS(ICC_IGRPEN0_EL1):
            if (is_read)
                regs[rt] = 0;
            return true;
#endif

#if defined(ENABLE_VGIC_MODULE) && !defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
        case SYSREG_ISS(ICC_IAR1_EL1):
            if (is_read)
                regs[rt] = hv_vgic3_do_iar1();
            return true;
        case SYSREG_ISS(ICC_IGRPEN1_EL1):
            if (is_read)
                regs[rt] = hv_vgic3_get_igrpen1();
            else
                hv_vgic3_set_igrpen1(regs[rt]);
            return true;
        case SYSREG_ISS(ICC_BPR1_EL1):
            if (is_read)
                regs[rt] = 0;
            return true;
        case SYSREG_ISS(ICC_EOIR1_EL1):
            if (is_read) {
                regs[rt] = 0;
            } else {
                u32 eoi_intid = (u32)(regs[rt] & GENMASK(23, 0));

                hv_vgic3_do_eoir1(regs[rt]);
                /*
                 * regs[rt] is a guest-written register: unbounded, and a
                 * guest INTID rather than a physical line.  Passing it
                 * straight to aic_set_mask() was an arbitrary MMIO write --
                 * that function derives `die = irq / max_irq` on a signed
                 * int, so a large or negative value walks the address
                 * outside the AIC aperture and bus-errors.  Mask the INTID
                 * field, translate it, and only touch a line we own.
                 */
                if (eoi_intid >= 32 && hv_aic_alias_is_owned(eoi_intid) &&
                    hv_vgic3_spi_enabled(eoi_intid))
                    aic_set_mask(hv_aic_alias_to_physical(eoi_intid), false);
            }
            return true;
#endif

#if defined(ENABLE_VGIC_MODULE) && defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
        /*
         * The Apple cores implement the GIC virtualization registers at EL2 but
         * not a directly usable ICC_* interface at EL1.  During Windows' short
         * startup-carrier phase, ICH_HCR_EL2.TALL1 routes these accesses here so
         * they do not become illegal instructions.  No LR receives an interrupt;
         * this is register compatibility only, until Windows enables AIC2.
         */
        case SYSREG_ISS(ICC_IAR1_EL1):
            if (is_read) {
                if (hv_native_aic_windows_active() && !hv_native_aic_windows_ready() &&
                    !PERCPU(carrier_stack_ready) && !PERCPU(carrier_delivery_proven)) {
                    /*
                     * Before the BSP's KPCR and exception stacks are proven,
                     * fail closed. After that proof, x18 is not a valid gate:
                     * Windows' hardened vector saves and clears it before the
                     * trapped ICC_IAR1_EL1 read, then restores it on return.
                     */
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
            if (is_read) {
                regs[rt] = hv_vgic3_get_igrpen1();
            } else {
                hv_vgic3_set_igrpen1(regs[rt]);
            }
            hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_SYSREG, is_read ? 0 : BIT(32),
                                       regs[rt]);
            return true;
        case SYSREG_ISS(ICC_BPR1_EL1):
            if (is_read) {
                regs[rt] = 0;
            }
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
#endif

#ifdef ENABLE_VGIC_MODULE
        //
        // windows-native-aic: this trap-and-emulate is kept exactly as-is (it's a
        // synchronous sysreg trap, unrelated to HCR_EL2.IMO/FMO physical-interrupt
        // routing, so nothing about this patch disables it), but it is now VESTIGIAL
        // for a genuinely-native-AIC guest. Windows' AppleAic-equivalent HAL extension
        // is expected to generate IPIs via AIC's own mechanism instead (see the Fast-IPI
        // design decision comment in hv_exc_fiq(), item 4 / docs/windows-native-aic.md),
        // never touching this GICv3 CPU-interface sysreg. Left in place because it is
        // harmless (only fires if the guest actually executes this instruction) and
        // removing it isn't necessary to satisfy this patch's scope.
        //
        /* m1n1_windows change - emulate SGIs */
        case SYSREG_ISS(ICC_SGI1R_EL1):
            if (is_read) {
                regs[rt] = 0;
            } else {
                u64 sgir_value = regs[rt];
                u32 aff1, aff2, aff3;
                u32 aff0_targets;
                int virq, irm, rs;

                rs = (sgir_value >> ICH_SGI_RS_SHIFT) & ICH_SGI_RS_MASK;
                irm = (sgir_value >> ICH_SGI_IRQMODE_SHIFT) & ICH_SGI_IRQMODE_MASK;
                virq = (sgir_value >> ICH_SGI_IRQ_SHIFT) & ICH_SGI_IRQ_MASK;
                aff1 = ICH_SGI_AFF1(sgir_value);
                aff2 = ICH_SGI_AFF2(sgir_value);
                aff3 = ICH_SGI_AFF3(sgir_value);
                aff0_targets = sgir_value & ICH_SGI_TARGETLIST_MASK;

                /*
                 * GICR frames are dense but Apple's physical CPU IDs are not:
                 * J414s exposes frames 0..9 for CPU IDs 0..6,8,9,10.  Iterate
                 * the exact frame map so SGIs never target absent CPU7 or omit
                 * physical CPU10.
                 */
                for (u16 frame = 0; frame < hv_vgic3_num_cpus(); frame++) {
                    int cpu = hv_vgic3_cpu_for_frame(frame);
                    if (cpu < 0)
                        continue;
                    if (irm == ICH_SGI_TARGET_OTHERS) {
                        if (smp_id() == cpu)
                            continue;
                    } else if (irm == ICH_SGI_TARGET_LIST) {
                        if (aff0_targets == 0)
                            return false;
                        u64 mpidr = smp_get_mpidr(cpu);

                        if (MPIDR_AFF3(mpidr) != aff3)
                            continue;
                        if (MPIDR_AFF2(mpidr) != aff2)
                            continue;
                        if (MPIDR_AFF1(mpidr) != aff1)
                            continue;
                        //
                        // ICC_SGI1R_EL1: TargetList bit n addresses the PE with
                        // Aff0 = (RS * 16) + n. rs was decoded above but never
                        // applied, so any SGI with RS != 0 matched the wrong
                        // cores (BIT(aff0) against an un-shifted 16-bit list).
                        //
                        if ((int)(MPIDR_AFF0(mpidr) >> 4) != rs)
                            continue;
                        if (!(aff0_targets & BIT(MPIDR_AFF0(mpidr) & 0xf)))
                            continue;
                    } else {
                        return false;
                    }
                    virq_t pending = {
                        .vintid = virq,
                        .priority = hv_vgic3_get_priority_cpu(cpu, virq),
                        .active = false,
                        .pending = true,
                        .hw_status = false,
                        .hw_irq = 0,
                    };
                    if (hv_sgi_queue_push(cpu, &pending))
                        hv_kick_cpu(cpu);
                }
            }
            return true;
#endif
        /* m1n1_windows change - Trap the ARM standard PMU regs */
        case SYSREG_ISS(SYS_PMCR_EL0):
            if (is_read) {
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 calculated = 0;
                u64 pmi_mask = PMCR0_IMODE_MASK;
                //
                // Are PMIs enabled? (affects bit 0 of PMCR equivalently)
                //
                if ((pmcr0_value & pmi_mask) == (PMCR0_IMODE_FIQ)) {
                    calculated |= PMCR_E;
                }
                //
                // Bits 5:1 are 0 for now,  bits 6 and 7 are on always (long events always on)
                // and bit 9 is checked by PMCR0[20] (since it deals with freeze/overflow)
                //
                if ((pmcr0_value & BIT(20)) != 0) {
                    calculated |= PMCR_FZO;
                }
                calculated |= ((BIT(6)) | (BIT(7)));
                printf("HV PMUv3 Redirect: mrs x%ld, PMCR_EL0 = 0x%lx\n", rt, calculated);
                regs[rt] = calculated;
            } else {
                //
                // Bits [63:10] will have writes discarded (mostly ARM spec, bit 32 due to lack of
                // support)
                //
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                int cycle_reset_requested = 0;
                //
                // Bit 9 (stop count on overflow) writes affect bit 20 of APL_PMCR0
                //
                if ((regs[rt] & BIT(9)) != 0) {
                    pmcr0_value |= BIT(20);
                } else {
                    pmcr0_value &= ~(BIT(20));
                }

                //
                // Writes to bits [6:3] unsupported since no way of expressing either with Apple
                // PMUs.
                //
                // Writing bit 2 (cycle counter reset) implies setting PMC0 to 0, so check if that's
                // the case.
                //
                if ((regs[rt] & PMCR_C) != 0) {
                    cycle_reset_requested = 1;
                }
                //
                // Bit 1 is the same as bit 2 but for event counters, unimplemented for now.
                //
                // Bit 0 controls whether event counters are enabled globally, if this is being set,
                // the closest thing on Apple platforms is the IRQ mode so set that if bit 0 is
                // requested.
                //
                if ((regs[rt] & PMCR_E) != 0) {
                    pmcr0_value &= ~(PMCR0_IMODE_MASK);
                    pmcr0_value |= PMCR0_IMODE_FIQ;
                } else {
                    pmcr0_value &= ~(PMCR0_IMODE_MASK);
                    pmcr0_value |= PMCR0_IMODE_OFF;
                }
                sysop("isb");
                if (cycle_reset_requested == 1) {
                    pmcr0_value &= ~(BIT(12));
                    pmcr0_value &= ~(BIT(0));
                }
                msr(SYS_IMP_APL_PMCR0, pmcr0_value);
                sysop("isb");
                if (cycle_reset_requested == 1) {
                    sysop("isb");
                    msr(SYS_IMP_APL_PMC0, 0);
                    sysop("isb");
                    pmcr0_value |= BIT(12);
                    pmcr0_value |= BIT(0);
                    sysop("isb");
                    msr(SYS_IMP_APL_PMCR0, pmcr0_value);
                    sysop("isb");
                }
                printf("HV PMUv3 Redirect (OK): msr PMCR_EL0, x%ld = 0x%lx\n", rt, regs[rt]);
            }
            return true;
            SYSREG_APPLE_MAP(SYS_PMCCNTR_EL0, SYS_IMP_APL_PMC0)
        case SYSREG_ISS(SYS_PMCCFILTR_EL0):
            if (is_read) {
                u64 pmcr1_value = mrs(SYS_IMP_APL_PMCR1);
                u64 calculated_value = 0;
                //
                // If EL0/EL1 counting is disabled, set bit 30 of PMCCFILTR to 1.
                // (This is backwards from how I would've done it but okay I suppose...)
                //
                if ((pmcr1_value & BIT(8)) == 0) {
                    calculated_value |= BIT(30);
                }
                if ((pmcr1_value & BIT(16)) == 0) {
                    calculated_value |= BIT(31);
                }
                //
                // EL2 counting always happens as far as is known, so bit 27 is always set to 1
                // (bit set to 1 in this case means disable filtering...not sure why it's
                // backwards.)
                //
                calculated_value |= BIT(27);
                printf("HV PMUv3 Redirect: mrs x%ld, PMCCFILTR_EL0 = 0x%lx\n", rt,
                       calculated_value);
                regs[rt] = calculated_value;
            } else {
                u64 pmcr1_value = mrs(SYS_IMP_APL_PMCR1);
                //
                // If we're being asked to disable counting cycles for a given EL, set the
                // appropriate bit for PMCR1 respectively.
                //
                if ((regs[rt] & PMCCFILTR_P) == 0) {
                    pmcr1_value |= BIT(16);
                } else {
                    pmcr1_value &= ~(BIT(16));
                }
                if ((regs[rt] & PMCCFILTR_U) == 0) {
                    pmcr1_value |= BIT(8);
                } else {
                    pmcr1_value &= ~(BIT(8));
                }
                sysop("isb");
                msr(SYS_IMP_APL_PMCR1, pmcr1_value);
                sysop("isb");
                printf("HV PMUv3 Redirect (OK): msr PMCCFILTR_EL0, x%ld = 0x%lx\n", rt, regs[rt]);
            }
            return true;
        case SYSREG_ISS(SYS_PMCEID0_EL0):
            //
            // Unimplemented for now, return 0 for a read, discard writes.
            //
            if (is_read) {
                regs[rt] = 0;
                printf("HV PMUv3 Redirect: mrs x%ld, PMCEID0_EL0 = 0x%lx\n", rt, regs[rt]);
            } else {
                //
                // Do nothing here.
                //
                printf("HV PMUv3 Redirect (skipped write): msr PMCEID0_EL0, x%ld = 0x%lx\n", rt,
                       regs[rt]);
            }
            return true;
        case SYSREG_ISS(SYS_PMCEID1_EL0):
            //
            // Unimplemented for now, return 0 for a read, discard writes.
            //
            if (is_read) {
                regs[rt] = 0;
                printf("HV PMUv3 Redirect: mrs x%ld, PMCEID1_EL0 = 0x%lx\n", rt, regs[rt]);
            } else {
                printf("HV PMUv3 Redirect (skipped write): msr PMCEID1_EL0, x%ld = 0x%lx\n", rt,
                       regs[rt]);
            }
            return true;
        case SYSREG_ISS(SYS_PMCNTENCLR_EL0):
            if (is_read) {
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 calculated_value = 0;
                //
                // check what perf counters are enabled in PMCR0, and reflect that in the returned
                // PMCNTENCLR/PMCNTENSET value
                //
                if ((pmcr0_value & BIT(0)) != 0) {
                    calculated_value |= BIT(31);
                }
                printf("HV PMUv3 Redirect: mrs x%ld, PMCNTENCLR_EL0 = 0x%lx\n", rt,
                       calculated_value);
                regs[rt] = calculated_value;
            } else {
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 counters_disable_mask = GENMASK(31, 0);
                //
                // check if any counters are being requested to be disabled (cycle counter only for
                // now) and deal with those here.
                //
                if ((regs[rt] & counters_disable_mask) != 0) {
                    if ((regs[rt] & BIT(31)) != 0) {
                        pmcr0_value &= ~(BIT(0));
                    }
                    sysop("isb");
                    msr(SYS_IMP_APL_PMCR0, pmcr0_value);
                    sysop("isb");
                    printf("HV PMUv3 Redirect (OK): msr PMCNTENCLR_EL0, x%ld = 0x%lx\n", rt,
                           regs[rt]);
                }
            }
            return true;
        case SYSREG_ISS(SYS_PMCNTENSET_EL0):
            if (is_read) {
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 calculated_value = 0;
                //
                // check what perf counters are enabled in PMCR0, and reflect that in the returned
                // PMCNTENCLR/PMCNTENSET value
                //
                if ((pmcr0_value & BIT(0)) != 0) {
                    calculated_value |= BIT(31);
                }
                printf("HV PMUv3 Redirect: mrs x%ld, PMCNTENSET_EL0 = 0x%lx\n", rt,
                       calculated_value);
                regs[rt] = calculated_value;
            } else {
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 counters_enable_mask = GENMASK(31, 0);
                //
                // check if any counters are being requested to be disabled (cycle counter only for
                // now) and deal with those here.
                //
                if ((regs[rt] & counters_enable_mask) != 0) {
                    if ((regs[rt] & BIT(31)) != 0) {
                        pmcr0_value |= BIT(0);
                    }
                    sysop("isb");
                    msr(SYS_IMP_APL_PMCR0, pmcr0_value);
                    sysop("isb");
                    printf("HV PMUv3 Redirect (OK): msr PMCNTENSET_EL0, x%ld = 0x%lx\n", rt,
                           regs[rt]);
                }
            }
            return true;
            SYSREG_APPLE_MAP(SYS_PMEVCNTR0_EL0, SYS_IMP_APL_PMC2)
        // case SYSREG_ISS(SYS_PMEVTYPER0_EL0):
        //     if(is_read) {
        //         printf("mrs(PMEVTYPER0_EL0)\n");
        //         regs[rt] = 0;
        //         int value = mrs(SYS_IMP_APL_PMCR1);
        //         if(value & GENMASK(23, 16)) {
        //             regs[rt] |= BIT(31); //privileged bit
        //         }
        //         if(value & GENMASK(15, 8)) {
        //             regs[rt] |= BIT(30); //user filter bit
        //         }
        //         regs[rt] |= (mrs(SYS_IMP_APL_PMESR0) & GENMASK(7, 0));
        //     }
        //     else {
        //         int val = mrs(SYS_IMP_APL_PMCR1);
        //         int event = mrs(SYS_IMP_APL_PMESR0) & GENMASK(7, 0);
        //         if(regs[rt] & PMEVTYPER_P) {
        //             printf("msr(PMEVTYPER0_EL0, 0x%08lx): enabling el1 counting of event\n",
        //             regs[rt]); val |= BIT(16);
        //         }
        //         if(regs[rt] & GENMASK(7, 0)) {
        //             printf("msr(PMEVTYPER0_EL0, 0x%08lx): setting event\n", regs[rt]);
        //             event |= regs[rt] & GENMASK(7, 0);
        //             msr(SYS_IMP_APL_PMESR0, event);
        //         }
        //         msr(SYS_IMP_APL_PMCR1, val);
        //     }
        //     return true;
        case SYSREG_ISS(SYS_PMINTENCLR_EL1):
            if (is_read) {
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 calculated_value = 0;
                //
                // As before, cycle counter only for now. (bit 12 = PMI enabled for cycle counter)
                //
                if ((pmcr0_value & BIT(12)) != 0) {
                    calculated_value |= BIT(31);
                }
                printf("HV PMUv3 Redirect: mrs x%ld, PMINTENCLR_EL1 = 0x%lx\n", rt,
                       calculated_value);
                regs[rt] = calculated_value;
            } else {
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 counter_irqs_disabled_mask = GENMASK(31, 0);
                //
                // Cycle counter only for now (bits 19:12 control all PMIs for the PMUs)
                //
                if ((regs[rt] & counter_irqs_disabled_mask) != 0) {
                    if ((regs[rt] & (BIT(31))) != 0) {
                        pmcr0_value &= ~(BIT(12));
                    }
                    sysop("isb");
                    msr(SYS_IMP_APL_PMCR0, pmcr0_value);
                    sysop("isb");
                    printf("HV PMUv3 Redirect (OK): msr PMINTENCLR_EL1, x%ld = 0x%lx\n", rt,
                           regs[rt]);
                }
            }
            return true;
        case SYSREG_ISS(SYS_PMINTENSET_EL1):
            if (is_read) {
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 calculated_value = 0;
                //
                // As before, cycle counter only for now. (bit 12 = PMI enabled for cycle counter)
                //
                if ((pmcr0_value & BIT(12)) != 0) {
                    calculated_value |= BIT(31);
                }
                printf("HV PMUv3 Redirect: mrs x%ld, PMINTENSET_EL1 = 0x%lx\n", rt,
                       calculated_value);
                regs[rt] = calculated_value;
            } else {
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 counter_irqs_enabled_mask = GENMASK(31, 0);
                //
                // Cycle counter only for now (bits 19:12 control all PMIs for the PMUs)
                //
                if ((regs[rt] & counter_irqs_enabled_mask) != 0) {
                    if ((regs[rt] & BIT(31)) != 0) {
                        pmcr0_value |= BIT(12);
                    }
                    sysop("isb");
                    msr(SYS_IMP_APL_PMCR0, pmcr0_value);
                    sysop("isb");
                    printf("HV PMUv3 Redirect (OK): msr PMINTENSET_EL1, x%ld = 0x%lx\n", rt,
                           regs[rt]);
                }
            }
            return true;
        case SYSREG_ISS(SYS_PMMIR_EL1):
            //
            // return 0 for now, discard writes.
            //
            if (is_read) {
                regs[rt] = 0;
                printf("HV PMUv3 Redirect: mrs x%ld, PMMIR_EL1 = 0x%lx\n", rt, regs[rt]);
            } else {
                printf("HV PMUv3 Redirect (skipped write): msr PMMIR_EL1, x%ld = 0x%lx\n", rt,
                       regs[rt]);
            }
            return true;
        case SYSREG_ISS(SYS_PMOVSCLR_EL0):
            if (is_read) {
                //
                // Read the state of the PMSR register to see if a PMU has overflowed.
                // Cycle counter only for now.
                //
                u64 pmsr_value = mrs(SYS_IMP_APL_PMSR);
                u64 calculated_value = 0;
                u64 pmu_overflowed_mask = GENMASK(9, 0);
                if ((pmsr_value & pmu_overflowed_mask) != 0) {
                    //
                    // bit 0 is for PMC 0
                    //
                    if ((pmsr_value & BIT(0)) != 0) {
                        calculated_value |= BIT(31);
                    }
                }
                printf("HV PMUv3 Redirect: mrs x%ld, PMOVSCLR_EL0 = 0x%lx\n", rt, calculated_value);
                regs[rt] = calculated_value;
            } else {
                //
                // To clear the overflow bit requires a reset of the PMC (to clear PMSR)
                // so we need to disable the counter and re-enable it with the bit set to 0.
                //
                u64 pmcr0_value = mrs(SYS_IMP_APL_PMCR0);
                u64 counter_overflow_mask = GENMASK(31, 0);
                if ((regs[rt] & counter_overflow_mask) != 0) {
                    if ((regs[rt] & BIT(31)) != 0) {
                        pmcr0_value &= ~(BIT(12));
                        pmcr0_value &= ~(BIT(0));
                        sysop("isb");
                        msr(SYS_IMP_APL_PMCR0, pmcr0_value);
                        sysop("isb");
                        sysop("isb");
                        msr(SYS_IMP_APL_PMC0, 0);
                        sysop("isb");
                        pmcr0_value |= BIT(12);
                        pmcr0_value |= BIT(0);
                        sysop("isb");
                        msr(SYS_IMP_APL_PMCR0, pmcr0_value);
                        sysop("isb");
                    }
                    printf("HV PMUv3 Redirect (OK): msr PMOVSCLR_EL0, x%ld = 0x%lx\n", rt,
                           regs[rt]);
                }
            }
            return true;
        case SYSREG_ISS(SYS_PMOVSSET_EL0):
            if (is_read) {
                //
                // Read the state of the PMSR register to see if a PMU has overflowed.
                // Cycle counter only for now.
                //
                u64 pmsr_value = mrs(SYS_IMP_APL_PMSR);
                u64 calculated_value = 0;
                u64 pmu_overflowed_mask = GENMASK(9, 0);
                if ((pmsr_value & pmu_overflowed_mask) != 0) {
                    //
                    // bit 0 is for PMC 0
                    //
                    if ((pmsr_value & BIT(0)) != 0) {
                        calculated_value |= BIT(31);
                    }
                }
                printf("HV PMUv3 Redirect: mrs x%ld, PMOVSSET_EL0 = 0x%lx\n", rt, calculated_value);
                regs[rt] = calculated_value;
            } else {
                //
                // For now, don't set the overflow bit. If this needs to change, reuse the code from
                // before.
                //
            }
            return true;
        case SYSREG_ISS(SYS_PMSELR_EL0):
            // for now hardcode to set the cycle counter, this will very likely need to change
            if (is_read) {
                regs[rt] = 31;
                printf("HV PMUv3 Redirect: mrs x%ld, PMSELR_EL0 = 0x%lx\n", rt, regs[rt]);
            } else {
                printf("HV PMUv3 Redirect (skipped write): msr PMSELR_EL0, x%ld = 0x%lx\n", rt,
                       regs[rt]);
            }
            return true;
        // SYSREG_APPLE_MAP(SYS_PMSWINC_EL0, SYS_IMP_APL_PMC3)
        case SYSREG_ISS(SYS_PMUSERENR_EL0):
            if (is_read) {
                regs[rt] = PERCPU(guest_pmuserenr);
                printf("HV PMUv3 Redirect: mrs x%ld, PMUSERENR_EL0 = 0x%lx\n", rt, regs[rt]);
            } else {
                PERCPU(guest_pmuserenr) = regs[rt] & ~PMUSERENR_RESERVED;
                printf("HV PMUv3 Redirect (OK): msr PMUSERENR_EL0, x%ld = 0x%lx\n", rt,
                       PERCPU(guest_pmuserenr));
            }
            return true;
#ifdef ENABLE_VGIC_MODULE
            //
            // m1n1_windows change: since we're now going to be setting HCR_EL2.TID3 (to avoid
            // maintaining a fork of ArmGicDxe in the Mu UEFI port) we need to pass through all the
            // other registers except ID_AA64PFR0_EL1 (because that register needs to have the bit
            // OR'ed in that tells UEFI that we support the GICv3 sysreg interface) Note that this
            // only applies if the vGIC is being used, these registers should not be trapped
            // otherwise.
            //
            // windows-native-aic: HCR_EL2.TID3 stays set unconditionally in this mode too
            // (hv.c) and this pass-through/OR-in behavior is left unchanged. The GICv3 CPU
            // interface (ICH_*/ICC_*) is still enabled per-core even though the Windows-ready
            // timer no longer uses it for delivery (see hv_update_fiq(), which now reflects via
            // the synthetic EVENT(2/3) bridge) -- whatever UEFI/HAL logic probes
            // ID_AA64PFR0_EL1.GIC before the native AIC HAL extension takes over may still
            // rely on seeing this bit set. Whether Windows' own timer/HAL bring-up path
            // actually reads this field at all under a fully AIC-native design (as opposed
            // to the originally-planned GIC-PPI-for-the-timer hybrid this bit was added
            // for) is unconfirmed; left as-is rather than guessed at, see
            // docs/windows-native-aic.md.
            //
            SYSREG_PASS(ID_AA64PFR1_EL1)
            //
            // T8142 reports ID_AA64DFR0_EL1.PMUVer == 0b1111, the architectural
            // encoding for "IMPLEMENTATION DEFINED performance monitors supported,
            // PMUv3 NOT supported" (measured on J813: 0x000000f010305f0a).  The
            // hardware is telling the truth; the danger is that 0b1111 is non-zero.
            // A guest that tests PMUVer for non-zero rather than for the PMUv3
            // range concludes PMUv3 exists and issues e.g. MRS Xt, PMCCNTR_EL0 --
            // a register this core does not implement, so the core raises an EL1
            // undefined instruction (ESR 0x02000000).  Linux special-cases 0b1111
            // for exactly this reason; the Windows boot manager does not, and dies.
            //
            // EL2 cannot rescue that access.  The register is absent, so UNDEF is
            // taken to EL1 before MDCR_EL2 can classify it -- there is no EL2 trap
            // to extend.  The firmware assist in Mu's ArmExceptionLib only works
            // while UEFI owns VBAR_EL1; once bootmgfw.efi installs its own vectors
            // the same instruction lands in a handler that cannot emulate it and
            // the boot hangs silently with no serial output and a blank panel.
            //
            // So do not advertise a PMU the guest must not touch: report PMUVer 0,
            // "not implemented".  This is a truthful description of the PMUv3
            // interface available to a guest here, and it keeps every Microsoft
            // image untouched.  The IMP-DEF bank stays private to EL2 either way.
            //
            SYSREG_PASS_CLR(ID_AA64DFR0_EL1, ID_AA64DFR0_PMUVER_MASK)
            SYSREG_PASS(ID_AA64DFR1_EL1)
            SYSREG_PASS(ID_AA64ISAR0_EL1)
            SYSREG_PASS(ID_AA64ISAR1_EL1)
            SYSREG_PASS(SYS_ID_AA64MMFR0_EL1)
            SYSREG_PASS(SYS_ID_AA64MMFR1_EL1)
            SYSREG_PASS(ID_AA64AFR0_EL1)
            SYSREG_PASS(ID_AA64AFR1_EL1)
            //
            // The remainder of the AArch64 ID group 3 space.  TID3 traps all of it,
            // and anything not answered here falls through to hv_exc_proxy(), which
            // costs several serial round trips per instruction: the exception is
            // shipped to the proxy client, which issues its own remote mrs to read
            // the register and then logs the access.  Windows reads these constantly
            // during per-CPU bring-up and driver init, so leaving them unhandled
            // dominates boot time.  ID_AA64MMFR2_EL1 and ID_AA64ISAR2_EL1 were both
            // observed taking that path on ten-CPU boots.
            //
            SYSREG_PASS(ID_AA64PFR2_EL1)
            SYSREG_PASS(ID_AA64ZFR0_EL1)
            SYSREG_PASS(ID_AA64SMFR0_EL1)
            SYSREG_PASS(ID_AA64ISAR2_EL1)
            SYSREG_PASS(ID_AA64ISAR3_EL1)
            SYSREG_PASS(SYS_ID_AA64MMFR2_EL1)
            SYSREG_PASS(SYS_ID_AA64MMFR3_EL1)
            SYSREG_PASS(SYS_ID_AA64MMFR4_EL1)
        case SYSREG_ISS(ID_AA64PFR0_EL1):
            if (is_read) {
                //
                // need to OR in bit 24 to the register.
                // the (1 << 24) here makes the guest see that the MSR is reporting the GICv3 sysreg
                // interface
                //
                // T8152: this is reported from the first read, also during the Mu phase, when
                // the guest runs ICH_HCR_EL2 0 with HCR_EL2.IMO clear and ICC_IAR1_EL1 /
                // ICC_IGRPEN1_EL1 UNDEF at EL1 (measurement (f)) without EL2 seeing it.  The value
                // is not switched at the OS-phase claim because an ID register must not change
                // under a running guest.  Assumed, not verified: no pre-ExitBootServices client
                // (Mu's AIC FD, bootmgfw.efi, winload.efi) executes a Group 1 ICC_* instruction.
                //
                regs[rt] = _mrs(sr_tkn(ID_AA64PFR0_EL1)) | (1 << 24);
            } else {
                //
                // this register is architecturally RO, nothing should *ever* be attempting to write
                // this.
                //
            }
            //
            // Return here rather than falling through to hv_exc_proxy().  The
            // proxy services a trapped read by issuing its own remote mrs over
            // the serial link and overwriting regs[rt], which both discarded
            // the GIC bit this case exists to set and cost several serial round
            // trips per instruction.  ID_AA64PFR0_EL1 is roughly four fifths of
            // all ID-register traffic during Windows' per-CPU bring-up, so this
            // is where the boot time went.
            //
            return true;
#endif
        // SYSREG_APPLE_MAP(SYS_PMXEVCNTR_EL0, SYS_IMP_APL_PMC2)
        // case SYSREG_ISS(SYS_PMXEVTYPER_EL0):
        //     if(is_read) {
        //         printf("mrs(PMXEVTYPER_EL0)\n");
        //         regs[rt] = 0;
        //         int value = mrs(SYS_IMP_APL_PMCR1);
        //         if(value & GENMASK(23, 16)) {
        //             regs[rt] |= BIT(31); //privileged bit
        //         }
        //         if(value & GENMASK(15, 8)) {
        //             regs[rt] |= BIT(30); //user filter bit
        //         }
        //         regs[rt] |= (mrs(SYS_IMP_APL_PMESR0) & GENMASK(7, 0));
        //     }
        //     else {
        //         int val = mrs(SYS_IMP_APL_PMCR1);
        //         int event = mrs(SYS_IMP_APL_PMESR0) & GENMASK(7, 0);
        //         if(regs[rt] & PMEVTYPER_P) {
        //             printf("msr(PMEVTYPER0_EL0, 0x%08lx): enabling el1 counting of event\n",
        //             regs[rt]); val |= BIT(16);
        //         }
        //         if(regs[rt] & GENMASK(7, 0)) {
        //             printf("msr(PMEVTYPER0_EL0, 0x%08lx): setting event\n", regs[rt]);
        //             event |= regs[rt] & GENMASK(7, 0);
        //             msr(SYS_IMP_APL_PMESR0, event);
        //         }
        //         msr(SYS_IMP_APL_PMCR1, val);
        //     }
        //     return true;

        /*
         * Outer-shareable TLBI operations trap on Apple M2 even though the
         * guest legitimately selects them from its architectural feature
         * view.  Re-executing the trapped OS encoding at EL2 takes a nested
         * undefined exception.  Inner-shareable maintenance has the required
         * scope for this single-socket system and is implemented by the CPU,
         * so translate each OS operation to its IS counterpart.
         */
        case SYSREG_ISS(sys_reg(1, 0, 8, 1, 0)): // VMALLE1OS -> VMALLE1IS
            /* VMALLE1* is operandless and must encode Xt as XZR. */
            if (is_read)
                return false;
            sysop("tlbi vmalle1is");
            return true;
            SYSREG_MAP(sys_reg(1, 0, 8, 1, 1), sys_reg(1, 0, 8, 3, 1)) // VAE1OS -> VAE1IS
            SYSREG_MAP(sys_reg(1, 0, 8, 1, 2), sys_reg(1, 0, 8, 3, 2)) // ASIDE1OS -> ASIDE1IS
            SYSREG_MAP(sys_reg(1, 0, 8, 5, 1), sys_reg(1, 0, 8, 2, 1)) // RVAE1OS -> RVAE1IS

        case SYSREG_ISS(SYS_ACTLR_EL1):
            if (!cpu_features->actlr_el2 && !cpu_features->apple_sysregs_unlocked &&
                !hv_soc_caps_get()->force_arch_actlr_el12)
                return false;
            if (is_read)
                regs[rt] = hv_guest_actlr_read();
            else
                hv_guest_actlr_write_sync(regs[rt]);
            return true;

        case SYSREG_ISS(SYS_IMP_APL_IPI_SR_EL1):
            if (is_read) {
                regs[rt] = (PERCPU(ipi_pending) & HV_GUEST_IPI_OUTSTANDING) ? IPI_SR_PENDING : 0;
            } else if (regs[rt] & IPI_SR_PENDING) {
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
                if (hv_native_aic_windows_active()) {
                    /*
                     * The native HAL writes IPI_SR from its controller EOI.
                     * That is the first point at which NT has resolved vector
                     * E01 and run the IPI service path, so it is the commit
                     * boundary for exactly one INFLIGHT generation.  An init
                     * or deinit write with no INFLIGHT transaction is benign
                     * and must not discard a queued DELIVERABLE generation --
                     * including during the pre-CONFIG Windows carrier phase.
                     */
                    hv_guest_ipi_commit_delivery();
                    hv_native_aic_doorbell_sync();
                } else
#endif
                {
                    /* Preserve the original physical-register semantics. */
                    PERCPU(ipi_pending) = 0;
                }
            }
            return true;

        /* the hypervisor needs this one for breakpoints and single-stepping */
        case SYSREG_ISS(SYS_MDSCR_EL1):
            if (is_read)
                regs[rt] = PERCPU(mdscr);
            else
                PERCPU(mdscr) = regs[rt];
            return true;

        /* shadow the interrupt mode and state flag */
        case SYSREG_ISS(SYS_IMP_APL_PMCR0):
            if (!cpu_features->apple_sysregs_unlocked)
                return false;
            if (is_read) {
                u64 val = (mrs(SYS_IMP_APL_PMCR0) & ~PMCR0_IMODE_MASK) | PERCPU(pmc_irq_mode);
                regs[rt] = val | (PERCPU(pmc_pending) ? PMCR0_IACT : 0);
            } else {
                PERCPU(pmc_pending) = !!(regs[rt] & PMCR0_IACT);
                PERCPU(pmc_irq_mode) = regs[rt] & PMCR0_IMODE_MASK;
                msr(SYS_IMP_APL_PMCR0, regs[rt]);
            }
            return true;

        /*
         * Handle this one here because m1n1/Linux (will) use it for explicit cpuidle.
         * We can pass it through; going into deep sleep doesn't break the HV since we
         * don't do any wfis that assume otherwise in m1n1. However, don't het macOS
         * disable WFI ret (when going into systemwide sleep), since that breaks things.
         */
        case SYSREG_ISS(SYS_IMP_APL_CYC_OVRD):
            if (!cpu_features->apple_sysregs_unlocked)
                return false;
            if (is_read) {
                regs[rt] = mrs(SYS_IMP_APL_CYC_OVRD);
            } else {
                u64 value = regs[rt];

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
                if (value & (CYC_OVRD_DISABLE_WFI_RET | CYC_OVRD_FIQ_MODE_MASK))
                    hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_WFI_POLICY, value, ctx->elr);
                /*
                 * Keep the native-AIC invariant installed at guest entry.
                 * Apple Fast-IPI/timer FIQ stays live with FIQ mode zero, WFI
                 * uses clock-gate-only mode 2, and architectural register
                 * retention remains enabled. Consume dangerous writes here;
                 * forwarding one to the proxy would perform the rejected
                 * physical sysreg write and could lose Windows' x18/KPCR.
                 */
                value &=
                    ~(CYC_OVRD_DISABLE_WFI_RET | CYC_OVRD_FIQ_MODE_MASK | CYC_OVRD_WFI_MODE_MASK);
                value |= CYC_OVRD_WFI_MODE(2);
#else
                if (value & (CYC_OVRD_DISABLE_WFI_RET | CYC_OVRD_FIQ_MODE_MASK))
                    return false;
#endif
                msr(SYS_IMP_APL_CYC_OVRD, value);
                sysop("isb");
            }
            return true;
            /* clang-format off */
        /* IPI handling */
        case SYSREG_ISS(SYS_IMP_APL_IPI_CR_EL1):
            if (hv_fast_ipi()) {
                if (is_read)
                    regs[rt] = mrs(SYS_IMP_APL_IPI_CR_EL1);
                else
                    msr(SYS_IMP_APL_IPI_CR_EL1, regs[rt]);
                return true;
            }
            /* Polling path without Fast IPI: no deferred-IPI countdown; reads 0, writes ignored. */
            if (hv_soc_caps_get()->allows_no_fast_ipi) {
                if (is_read)
                    regs[rt] = 0;
                return true;
            }
            return false;
        case SYSREG_ISS(SYS_IMP_APL_IPI_RR_LOCAL_EL1):
        case SYSREG_ISS(SYS_IMP_APL_IPI_RR_GLOBAL_EL1): {
            if (is_read || !(hv_fast_ipi() || hv_soc_caps_get()->allows_no_fast_ipi))
                return false;
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
            /*
             * During the brief pre-CONFIG startup-carrier window, serialize
             * with the locked AIC CONFIG handoff (which runs under bhl and
             * migrates queued carrier SGIs into native EVENTs) by falling
             * through to hv_handle_msr().  Once hv_native_aic_windows_ready()
             * is true (monotonically set for the rest of the boot), every IPI
             * takes the lock-free fastpath.
             */
            if (hv_native_aic_windows_active() && !hv_native_aic_windows_ready())
                return false;
#endif
            bool global = (reg == SYSREG_ISS(SYS_IMP_APL_IPI_RR_GLOBAL_EL1));
            int target = hv_ipi_lookup_target(global, regs[rt]);
            if (target < 0)
                return false;
            return hv_ipi_dispatch(target, global, regs[rt]);
        }
        /* M1RACLES reg, handle here due to silly 12.0 "mitigation" */
        case SYSREG_ISS(sys_reg(3, 5, 15, 10, 1)):
            if (is_read)
                regs[rt] = 0;
            return true;
    }

    /*
     * The rest of the ID group 3 space.  HCR_EL2.TID3 traps reads of
     * every op0 3, op1 0, CRn 0, CRm 1-7 encoding (Arm ARM, HCR_EL2.TID3).  The
     * AArch64 ID registers are answered above (ID_AA64PFR0_EL1 with GIC = 1, the
     * system-register CPU interface hv_handle_t8152_gic_cpuif() emulates; the
     * hardware reads 0 there, measurement (f)).  What is left is the AArch32 ID
     * block (CRm 1-3) and unallocated encodings, which read as zero;
     * ID_AA64FPFR0_EL1 (CRm 4, op2 7) reads 0 too (no FP8 features advertised).
     * The AArch32 ID registers are UNKNOWN on an implementation without AArch32
     * at any Exception level (Arm ARM, ID_PFR0_EL1 and the other AArch32 ID
     * registers), so 0 is a permitted value -- but only on such a core.  The
     * core says so itself, whatever the SoC: ID_AA64PFR0_EL1.EL0 [3:0]
     * and .EL1 [7:4] must both read 0b0001, "AArch64 only" (Arm ARM,
     * ID_AA64PFR0_EL1).  Otherwise these reads keep the old path (the proxy).
     * EL2 never executes one of these encodings itself.
     */
    if (is_read && hv_aarch64_only() &&
        FIELD_GET(ESR_ISS_MSR_OP0, reg) == 3 &&
        FIELD_GET(ESR_ISS_MSR_OP1, reg) == 0 && FIELD_GET(ESR_ISS_MSR_CRn, reg) == 0 &&
        FIELD_GET(ESR_ISS_MSR_CRm, reg) >= 1 && FIELD_GET(ESR_ISS_MSR_CRm, reg) <= 7) {
        regs[rt] = 0;
        return true;
    }
    return false;
}

bool hv_handle_aura_call(struct exc_info *ctx) {
    if (ctx->regs[0] == HV_FB_SHADOW_CTL_MAGIC) {
        ctx->regs[0] = hv_fb_shadow_ctl(ctx->regs[1]);
        return true;
    }
    if (ctx->regs[0] == HV_SLEEP_CTL_MAGIC) {
        if (ctx->regs[1] == HV_SLEEP_CTL_ENTER_IDLE)
            hv_el2_cause(HV_EL2_WFI);
        ctx->regs[0] = hv_sleep_ctl(ctx->regs[1]);
        return true;
    }
    if (ctx->regs[0] == HV_USB_PROXY_CTL_MAGIC) {
        ctx->regs[0] = usb_proxy_ctl_request(ctx->regs[1]);
        return true;
    }
    if (ctx->regs[0] == HV_STANDBY_CTL_MAGIC) {
        ctx->regs[0] = hv_standby_ctl(ctx->regs[1]);
        /* The ops that take x2. */
        if (ctx->regs[1] == HV_STANDBY_CTL_SOC_SMC_BUFFER)
            ctx->regs[0] = hv_s2r_soc_smc_buffer(ctx->regs[2]);
        if (ctx->regs[1] == HV_STANDBY_CTL_SOC_MTP_AP_POWER)
            ctx->regs[0] = hv_windows_mtp_ap_power(ctx->regs[2]);
        if (ctx->regs[1] == HV_STANDBY_CTL_LIMIT_MODE)
            ctx->regs[0] = hv_s2r_limit_mode(ctx->regs[2]);
        /* The two ops with more than x0 to say; the others leave x1 and x2 as they were. */
        if (ctx->regs[1] == HV_STANDBY_CTL_SOC_WAKE_RECORD) {
            ctx->regs[1] = hv_s2r_soc_wake_raw();
        } else if (ctx->regs[1] == HV_STANDBY_CTL_SOC_SLEEP_QUERY) {
            struct hv_soc_sleep_answer a = hv_soc_sleep_query();
            ctx->regs[0] = a.reasons;
            ctx->regs[1] = a.coprocs;
            ctx->regs[2] = a.vcpus;
        }
        return true;
    }
    if (ctx->regs[0] == HV_DEEP_WFI_MAGIC) {
        if (ctx->regs[1] == HV_DEEP_WFI_ENTER && hv_soc_caps_get()->supports_deep_wfi_cap &&
            cpu_features->apple_sysregs_unlocked) {
            if (mrs(ISR_EL1) == 0 && !(mrs(HCR_EL2) & (HCR_VI | HCR_VF)) &&
                __atomic_load_n(&hv_rendezvous_pending, __ATOMIC_ACQUIRE) == 0) {
                hv_el2_cause(HV_EL2_WFI);
                hv_deep_wfi_guest();
            }
            ctx->regs[0] = 1;
        } else {
            ctx->regs[0] = 0;
        }
        return true;
    }
    if (ctx->regs[0] == HV_NV2_CTL_MAGIC) {
        if (ctx->regs[1] == HV_NV2_CTL_OP_QUERY) {
            ctx->regs[0] = HV_NV2_CTL_ACK;
            ctx->regs[1] = hv_nv2_query_caps();
            return true;
        }
        if (ctx->regs[1] == HV_NV2_CTL_OP_DISARM) {
            bool ok = hv_nv2_cpu_disarm();
            ctx->regs[0] = HV_NV2_CTL_ACK;
            ctx->regs[1] = ok ? 0 : 1;
            return true;
        }
    }
    if (ctx->regs[0] == HV_CSM_CTL_MAGIC) {
        if (ctx->regs[1] == HV_CSM_CTL_OP_QUERY) {
            u64 cpus = 1, xfer_base = 0;
            u64 caps = hv_csm_query_caps(&cpus, &xfer_base);
            ctx->regs[0] = HV_CSM_CTL_ACK;
            ctx->regs[1] = caps;
            ctx->regs[2] = cpus;
            ctx->regs[3] = xfer_base;
            return true;
        }
        if (ctx->regs[1] == HV_CSM_CTL_OP_SET_TSO) {
            u64 caps = 0;
            bool ok = hv_csm_set_tso(ctx->regs[2] != 0, &caps);
            ctx->regs[0] = HV_CSM_CTL_ACK;
            ctx->regs[1] = ok ? 0 : 1;
            ctx->regs[2] = caps;
            return true;
        }
        if (ctx->regs[1] == HV_CSM_CTL_OP_PREPARE) {
            u64 caps = 0;
            bool ok = hv_csm_prepare(ctx->regs[2], &caps);
            ctx->regs[0] = HV_CSM_CTL_ACK;
            ctx->regs[1] = ok ? 0 : 1;
            ctx->regs[2] = caps;
            return true;
        }
        if (ctx->regs[1] == HV_CSM_CTL_OP_ENUM_CPUS) {
            u64 mpidr = 0, meta = 0;
            bool ok = hv_psci_get_cpu_info((unsigned int)ctx->regs[2], &mpidr, &meta);
            ctx->regs[0] = HV_CSM_CTL_ACK;
            ctx->regs[1] = ok ? 0 : 1;
            ctx->regs[2] = mpidr;
            ctx->regs[3] = meta;
            return true;
        }
    }
    if (ctx->regs[0] == HV_SYSREG_ASSIST_CALL_MAGIC && hv_absent_pmuv3()) {
        u64 output = 0;
        bool handled = hv_handle_t8142_sysreg_assist((u32)ctx->regs[1], ctx->regs[2],
                                                     &output);
        if (handled && !t8142_sysreg_assist_logged) {
            printf("HV: %s: handled forwarded EL1 sysreg instruction 0x%08x at EL2\n",
                   hv_absent_pmu_chip(), (u32)ctx->regs[1]);
            t8142_sysreg_assist_logged = true;
        }
        ctx->regs[0] = handled;
        ctx->regs[1] = output;
        return true;
    }
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    if (ctx->regs[0] == HV_TIMER_REFLECT_CALL_MAGIC &&
        (ctx->regs[1] == 17 || ctx->regs[1] == 18)) {
        hv_timer_reflect_guest_rearm(ctx->regs[1] == 17, false, 0, true);
        return true;
    }
    if (ctx->regs[0] == HV_TIMER_REFLECT_CALL_MAGIC &&
        (ctx->regs[1] == HV_TIMER_REFLECT_CALL_REPOST_P ||
         ctx->regs[1] == HV_TIMER_REFLECT_CALL_REPOST_V)) {
        ctx->regs[0] = hv_timer_reflect_guest_repost(
            ctx->regs[1] == HV_TIMER_REFLECT_CALL_REPOST_P);
        return true;
    }
    if (ctx->regs[0] == HV_TIMER_REFLECT_CALL_MAGIC &&
        ctx->regs[1] == HV_TIMER_REFLECT_CALL_PROGRESS) {
        u32 cpu = smp_id();
        u32 step = (u32)ctx->regs[2];

        if (cpu < MAX_CPUS) {
            native_aic_last_progress[cpu] = step;
            if (step == NTASI_STEP_LOCAL_UNIT_READY)
                native_aic_local_unit_ready[cpu] = true;
        }
        printf("HV: ntasi-step: %ld (CPU %d, phase active=%d ready=%d)\n",
               ctx->regs[2], smp_id(), hv_native_aic_windows_active(),
               hv_native_aic_windows_ready());
        ctx->regs[0] = 0;
        return true;
    }
    if (ctx->regs[0] == HV_TIMER_REFLECT_CALL_MAGIC &&
        ctx->regs[1] == HV_TIMER_REFLECT_CALL_CONTROLLER_READY) {
        u32 cpu = smp_id();

        /*
         * Only meaningful once Mu has handed off at ExitBootServices; before
         * that windows_aic_phase is false and this is reported as ignored
         * rather than silently accepted.
         */
        if (cpu < MAX_CPUS && !hv_native_aic_windows_ready() &&
            native_aic_local_unit_ready[cpu] &&
            native_aic_last_progress[cpu] == NTASI_STEP_LOCAL_UNIT_READY) {
            /*
             * The v5 AIC3 HAL emits this same leaf at two readiness boundaries.
             * At step 35 Windows still calls ICC_IAR1_EL1; moving the timer to
             * native EVENT here creates a permanent spurious-IAR interrupt
             * loop. A later call, after step 23 (IOUNIT_ENTER), falls through
             * and performs the real one-shot handoff.
             */
            ctx->regs[0] = HV_TIMER_REFLECT_READY_ACCEPTED;
            return true;
        }
        if (hv_native_aic_windows_controller_ready("HAL extension SMC"))
            ctx->regs[0] = HV_TIMER_REFLECT_READY_ACCEPTED;
        else if (hv_native_aic_windows_ready())
            ctx->regs[0] = HV_TIMER_REFLECT_READY_ALREADY;
        else
            ctx->regs[0] = HV_TIMER_REFLECT_READY_IGNORED;
        return true;
    }
    if (ctx->regs[0] == 0x46514943 || ctx->regs[0] == 0x46514948 || ctx->regs[0] == 0x46514953) {
        /* Optional native FIQ-HAL SMCs ("FIQC"/"FIQH"/"FIQS"): unsupported on
         * reflection builds; return NOT_SUPPORTED silently without flooding CDC. */
        ctx->regs[0] = (u64)-1;
        return true;
    }
#endif
    return false;
}

bool hv_handle_smc(struct exc_info *ctx) {
    if (hv_handle_aura_call(ctx))
        return true;
    /* CPU_SUSPEND is the guest's idle path: logging each call would flood the console. */
    if (!hv_psci_is_cpu_suspend(ctx->regs[0]))
        printf("PSCI SMC DEBUG: handling PSCI request 0x%lx\n", ctx->regs[0]);
    bool handled_smc = hv_handle_psci_smc(ctx);
    return handled_smc;
}

bool hv_handle_msr(struct exc_info *ctx, u64 iss)
{
    u64 reg = iss & (ESR_ISS_MSR_OP0 | ESR_ISS_MSR_OP2 | ESR_ISS_MSR_OP1 | ESR_ISS_MSR_CRn |
                     ESR_ISS_MSR_CRm);
    u64 rt = FIELD_GET(ESR_ISS_MSR_Rt, iss);
    bool is_read = iss & ESR_ISS_MSR_DIR;

    u64 *regs = ctx->regs;

    regs[31] = 0;

    switch (reg) {
        /* clang-format on */
        case SYSREG_ISS(SYS_IMP_APL_IPI_RR_LOCAL_EL1):
        case SYSREG_ISS(SYS_IMP_APL_IPI_RR_GLOBAL_EL1): {
            /* Locked fallback for unmapped or out-of-range targets not in hv_ipi_cpu_map[]. */
            if (is_read || !(hv_fast_ipi() || hv_soc_caps_get()->allows_no_fast_ipi))
                return false;
            bool global = (reg == SYSREG_ISS(SYS_IMP_APL_IPI_RR_GLOBAL_EL1));
            u64 mpidr = global ? ((regs[rt] & 0xff) | ((regs[rt] & 0xff0000) >> 8))
                               : ((regs[rt] & 0xff) | (mrs(MPIDR_EL1) & 0xffff00));
            for (int i = 0; i < MAX_CPUS; i++) {
                if (i != boot_cpu_idx && !smp_is_alive(i))
                    continue;
                u64 cmp = global ? (smp_get_mpidr(i) & 0xffff) : smp_get_mpidr(i);
                if (mpidr == cmp)
                    return hv_ipi_dispatch(i, global, regs[rt]);
            }
            return false;
        }
#ifdef DEBUG_PMU_IRQ
        case SYSREG_ISS(SYS_IMP_APL_PMC0):
            if (!cpu_features->apple_sysregs_unlocked)
                return false;
            if (is_read) {
                regs[rt] = mrs(SYS_IMP_APL_PMC0);
            } else {
                msr(SYS_IMP_APL_PMC0, regs[rt]);
                printf("msr(SYS_IMP_APL_PMC0, 0x%04lx_%08lx)\n", regs[rt] >> 32,
                       regs[rt] & 0xFFFFFFFF);
            }
            return true;
#endif
    }

    return false;
}
