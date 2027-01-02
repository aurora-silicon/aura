/* SPDX-License-Identifier: MIT */

#include "hv_csm_display.h"
#include "hv_exc_internal.h"
#include "hv_psci_suspend.h"
#include "hv_s2r_soc.h"
#include "hv_sleep.h"
#include "usb.h"

static bool t8142_sysreg_assist_logged;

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
            regs[rt] = hv_host_counter();
#ifndef RELEASE
            struct hv_guest_diag *d = &hv_guest_diag[smp_id()];
            d->pmc_reads++;
            d->pmc_last = regs[rt];
#endif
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
#ifndef RELEASE
struct hv_tlbi_traps {
    u64 os;    /* the four forms the rewrite handles: VMALLE1OS, VAE1OS, ASIDE1OS, RVAE1OS */
    u64 is;    /* EL1 inner-shareable: op1 0, CRn 8, CRm 3 or the range forms' CRm 2 */
    u64 other; /* every other TLBI or TLBI nXS encoding (op0 1, CRn 8 or 9) */
} ALIGNED(64);

static struct hv_tlbi_traps hv_tlbi_traps[MAX_CPUS];
#endif

static inline void hv_count_tlbi_trap(u64 reg)
{
#ifndef RELEASE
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
#else
    (void)reg;
#endif
}

void hv_report_tlbi_traps(void)
{
#ifndef RELEASE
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
#endif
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
    __atomic_fetch_add(&pcpu[target].guest_ipi_send_count, 1, __ATOMIC_RELAXED);
    if (hv_guest_ipi_queue_pre_config_carrier(target))
        return true;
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

static void hv_apple_pmc0_reset(u64 pmcr0_value)
{
    pmcr0_value &= ~(BIT(12) | BIT(0));
    sysop("isb");
    msr(SYS_IMP_APL_PMCR0, pmcr0_value);
    sysop("isb");
    msr(SYS_IMP_APL_PMC0, 0);
    sysop("isb");
    pmcr0_value |= BIT(12) | BIT(0);
    msr(SYS_IMP_APL_PMCR0, pmcr0_value);
    sysop("isb");
}

static void hv_apple_pmcr0_bit31_rw(u64 pmcr0_bit, bool set_on_write, bool is_read, u64 rt,
                                    u64 regs[32])
{
    u64 pmcr0 = mrs(SYS_IMP_APL_PMCR0);

    if (is_read) {
        regs[rt] = (pmcr0 & pmcr0_bit) ? BIT(31) : 0;
        return;
    }
    if (regs[rt] & GENMASK(31, 0)) {
        if (regs[rt] & BIT(31)) {
            if (set_on_write)
                pmcr0 |= pmcr0_bit;
            else
                pmcr0 &= ~pmcr0_bit;
        }
        sysop("isb");
        msr(SYS_IMP_APL_PMCR0, pmcr0);
        sysop("isb");
    }
}

/*
 * Redirect architectural PMUv3 traps onto Apple's unlocked IMPDEF PMC bank
 * (M1-M3 bare metal; locked/NV2 targets are handled earlier by
 * hv_handle_software_pmu()).
 */
static bool hv_handle_apple_pmuv3(u64 reg, bool is_read, u64 rt, u64 regs[32])
{
    switch (reg) {
        case SYSREG_ISS(SYS_PMCR_EL0):
            if (is_read) {
                u64 pmcr0 = mrs(SYS_IMP_APL_PMCR0);
                u64 calculated = BIT(6) | BIT(7);
                if ((pmcr0 & PMCR0_IMODE_MASK) == PMCR0_IMODE_FIQ)
                    calculated |= PMCR_E;
                if (pmcr0 & BIT(20))
                    calculated |= PMCR_FZO;
                hv_dbg_printf("HV PMUv3 Redirect: mrs x%ld, PMCR_EL0 = 0x%lx\n", rt, calculated);
                regs[rt] = calculated;
            } else {
                u64 pmcr0 = mrs(SYS_IMP_APL_PMCR0);
                if (regs[rt] & BIT(9))
                    pmcr0 |= BIT(20);
                else
                    pmcr0 &= ~BIT(20);
                pmcr0 &= ~PMCR0_IMODE_MASK;
                pmcr0 |= (regs[rt] & PMCR_E) ? PMCR0_IMODE_FIQ : PMCR0_IMODE_OFF;
                if (regs[rt] & PMCR_C) {
                    hv_apple_pmc0_reset(pmcr0);
                } else {
                    sysop("isb");
                    msr(SYS_IMP_APL_PMCR0, pmcr0);
                    sysop("isb");
                }
                hv_dbg_printf("HV PMUv3 Redirect (OK): msr PMCR_EL0, x%ld = 0x%lx\n", rt, regs[rt]);
            }
            return true;
            SYSREG_APPLE_MAP(SYS_PMCCNTR_EL0, SYS_IMP_APL_PMC0)
        case SYSREG_ISS(SYS_PMCCFILTR_EL0):
            if (is_read) {
                u64 pmcr1 = mrs(SYS_IMP_APL_PMCR1);
                u64 calculated = BIT(27);
                if (!(pmcr1 & BIT(8)))
                    calculated |= BIT(30);
                if (!(pmcr1 & BIT(16)))
                    calculated |= BIT(31);
                hv_dbg_printf("HV PMUv3 Redirect: mrs x%ld, PMCCFILTR_EL0 = 0x%lx\n", rt,
                              calculated);
                regs[rt] = calculated;
            } else {
                u64 pmcr1 = mrs(SYS_IMP_APL_PMCR1);
                if (!(regs[rt] & PMCCFILTR_P))
                    pmcr1 |= BIT(16);
                else
                    pmcr1 &= ~BIT(16);
                if (!(regs[rt] & PMCCFILTR_U))
                    pmcr1 |= BIT(8);
                else
                    pmcr1 &= ~BIT(8);
                sysop("isb");
                msr(SYS_IMP_APL_PMCR1, pmcr1);
                sysop("isb");
                hv_dbg_printf("HV PMUv3 Redirect (OK): msr PMCCFILTR_EL0, x%ld = 0x%lx\n", rt,
                              regs[rt]);
            }
            return true;
        case SYSREG_ISS(SYS_PMCEID0_EL0):
        case SYSREG_ISS(SYS_PMCEID1_EL0):
        case SYSREG_ISS(SYS_PMMIR_EL1):
            if (is_read)
                regs[rt] = 0;
            return true;
        case SYSREG_ISS(SYS_PMCNTENCLR_EL0):
        case SYSREG_ISS(SYS_PMCNTENSET_EL0):
            hv_apple_pmcr0_bit31_rw(BIT(0), reg == SYSREG_ISS(SYS_PMCNTENSET_EL0), is_read, rt,
                                    regs);
            return true;
            SYSREG_APPLE_MAP(SYS_PMEVCNTR0_EL0, SYS_IMP_APL_PMC2)
        case SYSREG_ISS(SYS_PMINTENCLR_EL1):
        case SYSREG_ISS(SYS_PMINTENSET_EL1):
            hv_apple_pmcr0_bit31_rw(BIT(12), reg == SYSREG_ISS(SYS_PMINTENSET_EL1), is_read, rt,
                                    regs);
            return true;
        case SYSREG_ISS(SYS_PMOVSCLR_EL0):
        case SYSREG_ISS(SYS_PMOVSSET_EL0):
            if (is_read) {
                regs[rt] = (mrs(SYS_IMP_APL_PMSR) & BIT(0)) ? BIT(31) : 0;
            } else if (reg == SYSREG_ISS(SYS_PMOVSCLR_EL0) && (regs[rt] & BIT(31))) {
                hv_apple_pmc0_reset(mrs(SYS_IMP_APL_PMCR0));
            }
            return true;
        case SYSREG_ISS(SYS_PMSELR_EL0):
            if (is_read)
                regs[rt] = 31;
            return true;
        case SYSREG_ISS(SYS_PMUSERENR_EL0):
            if (is_read)
                regs[rt] = PERCPU(guest_pmuserenr);
            else
                PERCPU(guest_pmuserenr) = regs[rt] & ~PMUSERENR_RESERVED;
            return true;
        default:
            return false;
    }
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

    /* Service HFGWTR_EL2 VBAR_EL1/SCTLR_EL1 vector-tracking traps (both NV2
     * and standalone absent-PMUv3 guests). */
    if (hv_nv2_cpu_armed() ||
        (hv_standalone_mu_active() && hv_absent_pmuv3() && hv_windows_guest_compat_enabled())) {
        if (!is_read && reg == SYSREG_ISS(sys_reg(3, 0, 12, 0, 0))) {
            msr(VBAR_EL12, rt < 31 ? regs[rt] : 0);
            sysop("isb");
            if (hv_nv2_cpu_armed())
                hv_track_t8142_undef_vector(ctx);
            else
                hv_recheck_t8142_undef_vector(ctx);
            return true;
        }
        if (!is_read && reg == SYSREG_ISS(sys_reg(3, 0, 1, 0, 0))) {
            msr(SCTLR_EL12, rt < 31 ? regs[rt] : 0);
            sysop("isb");
            if (hv_nv2_cpu_armed())
                hv_track_t8142_undef_vector(ctx);
            else
                hv_recheck_t8142_undef_vector(ctx);
            return true;
        }
    }

    /* Keep non-VM EL1 children (winload/hvloader) consistent with NV2 ID regs. */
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
            SYSREG_APPLE_PASS(SYS_IMP_APL_PMC0)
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
        case SYSREG_ISS(ICC_IGRPEN1_EL1):
            if (is_read)
                regs[rt] = hv_vgic3_get_igrpen1();
            else
                hv_vgic3_set_igrpen1(regs[rt]);
            hv_native_aic_trace_record(HV_NATIVE_AIC_TRACE_CARRIER_SYSREG, is_read ? 0 : BIT(32),
                                       regs[rt]);
            return true;
        /* Emulate SGIs */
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
            /*
             * HCR_EL2.TID3 traps all AArch64 ID registers: pass through every
             * register except ID_AA64DFR0_EL1 (mask PMUVer=0) and
             * ID_AA64PFR0_EL1 (advertise GICv3 sysreg interface bit 24).
             */
            SYSREG_PASS(ID_AA64PFR1_EL1)
            SYSREG_PASS_CLR(ID_AA64DFR0_EL1, ID_AA64DFR0_PMUVER_MASK)
            SYSREG_PASS(ID_AA64DFR1_EL1)
            SYSREG_PASS(ID_AA64ISAR0_EL1)
            SYSREG_PASS(ID_AA64ISAR1_EL1)
            SYSREG_PASS(SYS_ID_AA64MMFR0_EL1)
            SYSREG_PASS(SYS_ID_AA64MMFR1_EL1)
            SYSREG_PASS(ID_AA64AFR0_EL1)
            SYSREG_PASS(ID_AA64AFR1_EL1)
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
                regs[rt] = _mrs(sr_tkn(ID_AA64PFR0_EL1)) | (1 << 24);
            }
            return true;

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
                } else {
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

    if (hv_handle_apple_pmuv3(reg, is_read, rt, regs))
        return true;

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
        if (ctx->regs[1] == HV_FB_SHADOW_CTL_QUERY_ADT) {
            u64 pa = 0, size = 0, window = 0;
            bool ok = hv_adt_el2_info(&pa, &size, &window);
            ctx->regs[0] = HV_AURA_CAP_VALID | (ok ? 1ULL : 0ULL);
            ctx->regs[1] = pa;
            ctx->regs[2] = size;
            ctx->regs[3] = window;
            return true;
        }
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
        /* The op with more than x0 to say; the others leave x1 and x2 as they were. */
        if (ctx->regs[1] == HV_STANDBY_CTL_SOC_WAKE_RECORD) {
            ctx->regs[1] = hv_s2r_soc_wake_raw();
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
#ifdef AURA_CSM_SMC
        if (ctx->regs[1] == HV_CSM_CTL_OP_POWER && hv_csm_power_prepared()) {
            hv_csm_power_read(&ctx->regs[1]);
            ctx->regs[0] = HV_CSM_CTL_ACK;
            return true;
        }
        if (ctx->regs[1] == HV_CSM_CTL_OP_POWER_CLOSE && hv_csm_power_close()) {
            ctx->regs[0] = HV_CSM_CTL_ACK;
            return true;
        }
#endif
        if (ctx->regs[1] == HV_CSM_CTL_OP_DISPLAY_INIT ||
            ctx->regs[1] == HV_CSM_CTL_OP_DISPLAY_PRESENT) {
            bool is_hvc_imm0 = FIELD_GET(ESR_EC, ctx->esr) == ESR_EC_HVC &&
                               FIELD_GET(ESR_ISS, ctx->esr) == 0;
            return hv_csm_display_unlocked_call(is_hvc_imm0, ctx->regs);
        }
        if (ctx->regs[1] == HV_CSM_CTL_OP_DISPLAY_STATS) {
            u64 x1 = 0, x2 = 0, x3 = 0;
            hv_csm_display_stats(&x1, &x2, &x3);
            ctx->regs[0] = HV_CSM_CTL_ACK;
            ctx->regs[1] = x1;
            ctx->regs[2] = x2;
            ctx->regs[3] = x3;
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
    if (ctx->regs[0] == HV_TIMER_REFLECT_CALL_MAGIC) {
        u64 p_intid = hv_gic_timer_p_intid();
        u64 v_intid = hv_gic_timer_v_intid();
        /*
         * Mu's AppleAicV2Dxe always completes reflected timers using its logical
         * IDs 17 (physical) / 18 (virtual) across all SoC families, while newer
         * callers may pass the GTDT PPI returned by hv_gic_timer_{p,v}_intid()
         * (30/27 on M1-M3, 17/18 on M4-M6). All valid timer IDs are < 0x100,
         * disjoint from the 0x100+ REPOST/CONTROLLER_READY/PROGRESS opcodes.
         */
        bool is_p = (ctx->regs[1] == p_intid || ctx->regs[1] == 17);
        bool is_v = (ctx->regs[1] == v_intid || ctx->regs[1] == 18);
        if (is_p || is_v) {
            hv_timer_reflect_guest_rearm(is_p, false, 0, true);
            return true;
        }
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
        if (step == NTASI_STEP_IOUNIT_ENTER) {
            __atomic_store_n(&native_aic_iounit_entered, true, __ATOMIC_RELEASE);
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
            !__atomic_load_n(&native_aic_iounit_entered, __ATOMIC_ACQUIRE) &&
            native_aic_local_unit_ready[cpu] &&
            native_aic_last_progress[cpu] == NTASI_STEP_LOCAL_UNIT_READY) {
            /*
             * Both the deployed v5 AIC3 HAL (on cold boot and S4 resume) and
             * current AicHal (on S4 resume, where Context->Initialized is
             * already TRUE) emit CONTROLLER_READY at step 35 before
             * InitializeIoUnit runs. At step 35 Windows still calls
             * ICC_IAR1_EL1; moving the timer to native EVENT here creates a
             * permanent spurious-IAR interrupt loop. Record the deferred
             * readiness here: on cold boot InitializeIoUnit completes its
             * MASK_SET sweep and emits CONFIG enable / CONTROLLER_READY before
             * returning; on S4 resume InitializeIoUnit returns early without
             * another CONTROLLER_READY, and hv_native_aic_complete_deferred_s4_handoff()
             * completes handoff on the BSP right before the first PSCI CPU_ON
             * (or first post-IoUnit EVENT read on a 1-CPU boot).
             */
            __atomic_store_n(&native_aic_ready_deferred_step35[cpu], true, __ATOMIC_RELEASE);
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
    return false;
}

bool hv_handle_smc(struct exc_info *ctx)
{
    if (hv_handle_aura_call(ctx))
        return true;
#ifndef RELEASE
    /* CPU_SUSPEND is the guest's idle path: logging each call would flood the console. */
    if (!hv_psci_is_cpu_suspend(ctx->regs[0]))
        printf("PSCI SMC DEBUG: handling PSCI request 0x%lx\n", ctx->regs[0]);
#endif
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
    }

    return false;
}
