/* SPDX-License-Identifier: MIT */

#include "hv_nv2.h"
#include "arm_cpu_regs.h"
#include "cpu_regs.h"
#include "hv.h"
#include "hv_dart_gen3_tlbi.h"
#include "hv_gic_cpuif.h"
#include "hv_platform.h"
#include "hv_secboot.h"
#include "hv_sep_j804.h"
#include "hv_shadow_s2.h"
#include "hv_sw_vel2.h"
#include "hv_undef_trap.h"
#include "hv_vgic.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "string.h"
#include "utils.h"
#include "windows_n1.h"

/*
 * VNCR / AVNCR page offsets (ARM FEAT_NV2 + Apple T8140/T8142 verified in src/nv2.c).
 */
#define V_VTTBR      0x020
#define V_VTCR       0x040
#define V_VMPIDR     0x050
#define V_CNTVOFF    0x060
#define V_HCR        0x078
#define V_HSTR       0x080
#define V_VPIDR      0x088
#define V_TPIDR      0x090
#define V_HCRX       0x0a0
#define V_VNCR       0x0b0
#define V_CPACR      0x100
#define V_CONTEXTIDR 0x108
#define V_SCTLR      0x110
#define V_ACTLR      0x118
#define V_TCR        0x120
#define V_AFSR0      0x128
#define V_AFSR1      0x130
#define V_ESR        0x138
#define V_MAIR       0x140
#define V_AMAIR      0x148
#define V_MDSCR      0x158
#define V_SPSR       0x160
#define V_CNTV_CVAL  0x168
#define V_CNTV_CTL   0x170
#define V_CNTP_CVAL  0x178
#define V_CNTP_CTL   0x180
#define V_HFGRTR     0x1b8
#define V_HFGWTR     0x1c0
#define V_HFGITR     0x1c8
#define V_HDFGRTR    0x1d0
#define V_HDFGWTR    0x1d8
#define V_SMCR       0x1f0
#define V_TTBR0      0x200
#define V_TTBR1      0x210
#define V_FAR        0x220
#define V_ELR        0x230
#define V_SP_EL1     0x240
#define V_VBAR       0x250
#define V_ICH_LR0    0x400
#define V_ICH_AP0R0  0x480
#define V_ICH_AP1R0  0x4a0
#define V_ICH_HCR    0x4c0
#define V_ICH_VMCR   0x4c8

#define A_VM_TMR_FIQ_ENA 0x408

#define VN(c, off) ((c)->vncr[(off) / 8])
#define AV(c, off) ((c)->avncr[(off) / 8])

#define NV2_VNCR_EL2  sys_reg(3, 4, 2, 2, 0)
#define NV2_AVNCR_EL2 sys_reg(3, 4, 15, 10, 7)

#define NV2_SPSR_EL12    sys_reg(3, 5, 4, 0, 0)
#define NV2_ELR_EL12     sys_reg(3, 5, 4, 0, 1)
#define NV2_SCTLR_EL12   sys_reg(3, 5, 1, 0, 0)
#define NV2_CPACR_EL12   sys_reg(3, 5, 1, 0, 2)
#define NV2_TTBR0_EL12   sys_reg(3, 5, 2, 0, 0)
#define NV2_TTBR1_EL12   sys_reg(3, 5, 2, 0, 1)
#define NV2_TCR_EL12     sys_reg(3, 5, 2, 0, 2)
#define NV2_AFSR0_EL12   sys_reg(3, 5, 5, 1, 0)
#define NV2_AFSR1_EL12   sys_reg(3, 5, 5, 1, 1)
#define NV2_ESR_EL12     sys_reg(3, 5, 5, 2, 0)
#define NV2_FAR_EL12     sys_reg(3, 5, 6, 0, 0)
#define NV2_MAIR_EL12    sys_reg(3, 5, 10, 2, 0)
#define NV2_AMAIR_EL12   sys_reg(3, 5, 10, 3, 0)
#define NV2_VBAR_EL12    sys_reg(3, 5, 12, 0, 0)
#define NV2_CTXIDR_EL12  sys_reg(3, 5, 13, 0, 1)
#define NV2_CNTKCTL_EL12 sys_reg(3, 5, 14, 1, 0)
#define NV2_CNTP_TVAL02  sys_reg(3, 5, 14, 2, 0)
#define NV2_CNTP_CTL02   sys_reg(3, 5, 14, 2, 1)
#define NV2_CNTP_CVAL02  sys_reg(3, 5, 14, 2, 2)
#define NV2_CNTV_TVAL02  sys_reg(3, 5, 14, 3, 0)
#define NV2_CNTV_CTL02   sys_reg(3, 5, 14, 3, 1)
#define NV2_CNTV_CVAL02    sys_reg(3, 5, 14, 3, 2)
#define NV2_CNTHP_CVAL_EL2 sys_reg(3, 4, 14, 2, 2)
#define NV2_HPFAR_EL2    sys_reg(3, 4, 6, 0, 4)
#define NV2_ICH_HCR      sys_reg(3, 4, 12, 11, 0)
#define NV2_ICH_VTR      sys_reg(3, 4, 12, 11, 1)
#define NV2_ICH_MISR     sys_reg(3, 4, 12, 11, 2)
#define NV2_ICH_EISR     sys_reg(3, 4, 12, 11, 3)
#define NV2_ICH_ELRSR    sys_reg(3, 4, 12, 11, 5)
#define NV2_ICH_VMCR     sys_reg(3, 4, 12, 11, 7)
#define NV2_ICH_AP0R0    sys_reg(3, 4, 12, 8, 0)
#define NV2_ICH_AP1R0    sys_reg(3, 4, 12, 9, 0)

#define HFGITR_VMALLE1_ALL (BIT(18) | BIT(28) | BIT(42))
#define HFGITR_TLBI_EL1_ALL GENMASK(47, 18)
#define HFGRTR_CCSIDR_EL1  BIT(9)
#define HFGRTR_CSSELR_EL1  BIT(13)
#define HFGWTR_CSSELR_EL1  BIT(13)
#define HFGWTR_SCTLR_EL1   BIT(29)
#define HFGWTR_VBAR_EL1    BIT(38)
#define CPTR_GUEST_MASK    (CPTR_E2H_FPEN | CPTR_E2H_SMEN | (3UL << 16) | BIT(28) | BIT(30) | BIT(31))

/* Guest PPIs exposed in MADT/GTDT (platform-specific EL1 timer PPIs + standard EL2/vGIC PPIs). */
#define NV2_PPI_TIMER_P     hv_gic_timer_p_intid()
#define NV2_PPI_TIMER_V     hv_gic_timer_v_intid()
#define NV2_PPI_VGIC_MAINT  25U
#define NV2_PPI_TIMER_HYP_P 26U
#define NV2_PPI_TIMER_HYP_V 28U

/* HCR_EL2 bits forwarded from L1's V_HCR when running a Stage-2 L2 VM. */
#define NV2_CHILD_HCR_PASS                                                                         \
    (HCR_SWIO | HCR_PTW | HCR_VF | HCR_VI | HCR_VSE | HCR_FB | HCR_BSU | HCR_DC | HCR_TWI |        \
     HCR_TWE | HCR_TID0 | HCR_TID1 | HCR_TID2 | HCR_TID3 | HCR_TSC | HCR_TIDCP | HCR_TACR |        \
     HCR_TSW | HCR_TPCP | HCR_TPU | HCR_TTLB | HCR_TVM | HCR_TDZ | HCR_HCD | HCR_TRVM | HCR_CD |   \
     HCR_ID | HCR_TERR | HCR_TLOR | HCR_APK | HCR_API | HCR_FIEN | HCR_FWB | HCR_TID4 |            \
     HCR_TICAB | HCR_TOCU | HCR_EnSCXT | HCR_TTLBIS | HCR_TTLBOS | HCR_ATA | HCR_DCT | HCR_TID5)

#define NV2_BANK_WORDS (0x260 / 8)
#define NV2_MAX_LRS    8

struct hv_nv2_cpu {
    u64 *vncr;
    u64 *avncr;
    bool armed;
    bool child;
    bool vm;
    bool has_vm_state;

    /* L0 host state saved while running L1 / restored on child exit. */
    u64 l1_hcr;
    u64 l1_vttbr;
    u64 l1_vtcr;
    u64 l1_hfgrtr, l1_hfgwtr, l1_hfgitr, l1_hdfgrtr, l1_hdfgwtr, l1_hcrx, l1_cptr, l1_cnthctl;

    /* Saved Aura host tick CNTHP_EL2 while L2 runs. */
    u64 saved_host_cval;
    u64 saved_host_ctl;

    /* L1's EL2 timers (stored on hardware CNTP/CNTV_EL02 while L1 runs). */
    u64 l1_tmr[4]; /* P_CTL, P_CVAL, V_CTL, V_CVAL */
    u64 l1_vmtmr;  /* Saved SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2 on unlocked-sysreg cores */

    /* L1's EL1 register file swapped while a child runs. */
    u64 parent[NV2_BANK_WORDS];
    u64 parent_sp1;
    u64 parent_cntkctl;

    /* Trapped EL2 sysregs held for L1. */
    u64 cnthctl, mdcr, hacr, actlr, hpfar, sre, cntkctl12;
    u64 vdisr, mpam2, mpamhcr, hafgrtr;
    u64 spsr32[4];
    u64 vtcr_nonvhe;
    u64 vcptr_nonvhe;

    /* Stripped ICH_LR_HW tracking for active L2 hardware list registers. */
    u32 lr_loaded_mask;
    u32 lr_hw_mask;
    u32 lr_eoi_hidden_mask;
    u16 lr_hw_pintid[NV2_MAX_LRS];
    u64 ich_hcr_masked;

    /* Cached hardware values of slowly-changing EL2 control registers (skip no-op MSRs). */
    u64 host_midr, host_mpidr;
    u64 hw_cptr, hw_vpidr, hw_vmpidr, hw_hstr, hw_mdcr;
    u64 hw_hfgrtr, hw_hfgwtr, hw_hfgitr, hw_hdfgrtr, hw_hdfgwtr, hw_hcrx;

    /* Synthetic carrier IMASK hold for L2 timers while PPI 17/18 is active/disabled in L1 GIC. */
    bool l2_p_held;
    bool l2_v_held;

    /* Active shadow S2 context for current L2 VM. */
    u64 child_hw_vttbr;
    u64 child_hw_vtcr;

    /* Per-CPU capture state for L1's virtualized CTR_EL0 on first TID2 miss. */
    bool ctr_pending;
    u32 ctr_rt;
    u64 ctr_vttbr;
    u64 ctr_elr;

    /* Per-CPU lockless cache for L2 CTR_EL0 fast path. */
    bool cached_ctr_valid;
    u64 cached_ctr_vttbr;
    u64 cached_ctr_val;

    /* Virtual CSSELR_EL1 shadowed so hardware CSSELR_EL1 never selects an absent cache. */
    u64 vcsselr;
    bool vcsselr_valid;

    /* Counters for 1 Hz report. */
    u64 n_eret, n_sysreg, n_entry, n_exit;
    u64 n_s2_map, n_s2_emul, n_s2_inject, n_tlbi, n_maint_hw, n_unknown;
    u64 last_unknown;
    u64 top_key;
    u64 top_cnt;
    u64 cur_key;
    u64 cur_cnt;
    u32 trace_budget;
} ALIGNED(64);

static struct hv_nv2_cpu hv_nv2_cpus[MAX_CPUS];

/*
 * Per-VM cache of L1's virtualized CTR_EL0 (S3_3_C0_C0_1).
 * Hyper-V sets HCR_EL2.TID2=1 for child partitions; Linux's ftrace_init() and
 * caches_clean_inval_pou() read CTR_EL0 ~200,000 times during boot. We forward
 * the first read per VTTBR to L1, capture the exact value L1 returns on ERET,
 * and serve subsequent reads directly in L0.
 */
#define NV2_CTR_CACHE_SIZE 16U
struct hv_nv2_ctr_ent {
    bool valid;
    u64 vttbr;
    u64 val;
};
static DECLARE_SPINLOCK(nv2_ctr_lock);
static struct hv_nv2_ctr_ent hv_nv2_ctr_cache[NV2_CTR_CACHE_SIZE];
static u32 hv_nv2_ctr_next;

static bool hv_nv2_ctr_lookup(u64 vttbr, u64 *val_out)
{
    u64 key = vttbr & ~1ULL;
    bool hit = false;
    spin_lock(&nv2_ctr_lock);
    for (u32 i = 0; i < NV2_CTR_CACHE_SIZE; i++) {
        if (hv_nv2_ctr_cache[i].valid && hv_nv2_ctr_cache[i].vttbr == key) {
            *val_out = hv_nv2_ctr_cache[i].val;
            hit = true;
            break;
        }
    }
    spin_unlock(&nv2_ctr_lock);
    return hit;
}

static void hv_nv2_ctr_store(u64 vttbr, u64 val)
{
    u64 key = vttbr & ~1ULL;
    bool added = false;
    spin_lock(&nv2_ctr_lock);
    for (u32 i = 0; i < NV2_CTR_CACHE_SIZE; i++) {
        if (hv_nv2_ctr_cache[i].valid && hv_nv2_ctr_cache[i].vttbr == key) {
            hv_nv2_ctr_cache[i].val = val;
            spin_unlock(&nv2_ctr_lock);
            return;
        }
    }
    u32 idx = hv_nv2_ctr_next++ % NV2_CTR_CACHE_SIZE;
    hv_nv2_ctr_cache[idx].valid = true;
    hv_nv2_ctr_cache[idx].vttbr = key;
    hv_nv2_ctr_cache[idx].val = val;
    added = true;
    spin_unlock(&nv2_ctr_lock);
    if (added)
        printf("HV NV2: cached virtual CTR_EL0=0x%lx for vttbr=0x%lx\n", val, key);
}
static u8 *hv_nv2_pages[MAX_CPUS];
static int hv_nv2_ich_lrs = 8;
static bool hv_nv2_capable;
static bool hv_nv2_disarmed;
static u64 hv_nv2_armed_mask;
extern u64 hv_cpus_in_guest;

static inline struct hv_nv2_cpu *hv_nv2_this(void)
{
    return &hv_nv2_cpus[smp_id()];
}

static bool hv_nv2_has_hcx(void)
{
    return FIELD_GET(ID_AA64MMFR1_HCX, mrs(SYS_ID_AA64MMFR1_EL1)) != 0;
}

static bool hv_nv2_has_hw_nv2(void)
{
    return FIELD_GET(ID_AA64MMFR2_NV, mrs(SYS_ID_AA64MMFR2_EL1)) >= 2;
}

static bool hv_nv2_has_fgt(void)
{
    return FIELD_GET(ID_AA64MMFR0_FGT, mrs(SYS_ID_AA64MMFR0_EL1)) != 0;
}

static bool hv_nv2_has_tlbirange(void)
{
    return FIELD_GET(GENMASK(59, 56), mrs(ID_AA64ISAR0_EL1)) >= 2;
}

void hv_nv2_init(void)
{
    if (!hv_windows_nested_el2_enabled())
        return;

    hv_nv2_ich_lrs = (int)((mrs(NV2_ICH_VTR) & 0x1f) + 1);
    if (hv_nv2_ich_lrs > NV2_MAX_LRS)
        hv_nv2_ich_lrs = NV2_MAX_LRS;

    for (int i = 0; i < MAX_CPUS; i++) {
        if (hv_nv2_pages[i])
            continue;
        hv_nv2_pages[i] = memalign(SZ_16K, SZ_16K);
        if (!hv_nv2_pages[i])
            panic("HV NV2: no memory for CPU %d VNCR pages\n", i);
        memset(hv_nv2_pages[i], 0, SZ_16K);
    }

    if (!hv_nv2_has_hw_nv2())
        hv_sw_vel2_init();

    /* Shadow Stage-2 pool (48 MiB) is allocated lazily on first L2 VM entry. */
    hv_nv2_capable = true;
    hv_nv2_disarmed = false;
    __atomic_store_n(&hv_nv2_armed_mask, 0, __ATOMIC_RELEASE);
    printf("HV NV2: initialized mode=%s (LRs=%d, fgt=%d, ID_AA64MMFR2=0x%lx, ID_AA64MMFR4=0x%lx)\n",
           hv_nv2_has_hw_nv2() ? "hw-NV2" : "sw-vEL2", hv_nv2_ich_lrs, (int)hv_nv2_has_fgt(),
           mrs(SYS_ID_AA64MMFR2_EL1), mrs(SYS_ID_AA64MMFR4_EL1));
}

static void hv_nv2_ich_lr_write(int i, u64 v);

void hv_nv2_cpu_arm(void)
{
    if (!hv_windows_nested_el2_enabled())
        return;

    int cpu = smp_id();
    if (cpu < 0 || cpu >= MAX_CPUS || !hv_nv2_pages[cpu])
        panic("HV NV2: CPU %d has no VNCR pages\n", cpu);

    struct hv_nv2_cpu *c = &hv_nv2_cpus[cpu];
    memset(c, 0, sizeof(*c));
    memset(hv_nv2_pages[cpu], 0, SZ_16K);

    u64 vncr = (u64)hv_nv2_pages[cpu];
    u64 avncr = vncr + SZ_4K;
    c->vncr = (u64 *)vncr;
    c->avncr = (u64 *)avncr;

    /*
     * Start L1 in standard non-VHE EL2 reset state (HCR_RW, E2H=0) so Mu and
     * winload.efi see architectural bare-metal EL2 reset semantics before
     * Hyper-V (hvaa64.exe) switches to VHE (E2H=1).
     */
    VN(c, V_HCR) = HCR_RW;
    c->sre = 0xf; /* ICC_SRE_EL2: SRE | DFB | DIB | Enable */
    c->cnthctl = CNTHCTL_EL1PTEN | CNTHCTL_EL1PCTEN;
    c->mdcr = 2; /* MDCR_EL2.HPMN resets to PMCR_EL0.N (2) */
    c->vcptr_nonvhe = 0x33ff & ~BIT(10); /* FP enabled at EL2 reset */

    /* Ensure EL0/EL1 FP/SIMD is enabled in real CPTR_EL2 and CPACR_EL12. */
    u64 cptr = mrs(SYS_CPTR_EL2) | CPTR_E2H_FPEN;
    msr(SYS_CPTR_EL2, cptr);
    msr(NV2_CPACR_EL12, CPTR_E2H_FPEN);

    /* Ensure fine-grained trap registers don't carry stale bits (FEAT_FGT only). */
    bool has_hw_nv2 = hv_nv2_has_hw_nv2();
    bool has_fgt = hv_nv2_has_fgt();
    u64 hfg = 0;
    if (FIELD_GET(ID_AA64PFR1_SME, mrs(SYS_ID_AA64PFR1_EL1)))
        hfg |= HFGxTR_nSMPRI_EL1 | HFGxTR_nTPIDR2_EL0;
    u64 hfgr = hfg;
    u64 hfgw = hfg;
    if (hv_absent_pmuv3()) {
        hfgw |= HFGWTR_SCTLR_EL1 | HFGWTR_VBAR_EL1;
    } else if (has_fgt) {
        /*
         * Apple Silicon raises an EL1 EC=0x18 fault on mrs CCSIDR_EL1 when
         * hardware CSSELR_EL1 selects an absent cache (e.g. L2 I-cache on a
         * unified L2), taking priority over HFGRTR_EL2/HCR_TID2. Trap
         * CSSELR_EL1 writes via FGT so hardware CSSELR_EL1 always points at a
         * valid cache, and serve CCSIDR_EL1/CSSELR_EL1 cleanly from EL2.
         */
        hfgr |= HFGRTR_CCSIDR_EL1 | HFGRTR_CSSELR_EL1;
        hfgw |= HFGWTR_CSSELR_EL1;
    }
    if (has_fgt) {
        msr(SYS_HFGRTR_EL2, hfgr);
        msr(SYS_HFGWTR_EL2, hfgw);
        msr(SYS_HFGITR_EL2, HFGITR_VMALLE1_ALL);
        msr(SYS_HDFGRTR_EL2, 0);
        msr(SYS_HDFGWTR_EL2, 0);
    }
    if (hv_nv2_has_hcx())
        msr(SYS_HCRX_EL2, 0);

    c->l1_hfgrtr = hfgr;
    c->l1_hfgwtr = hfgw;
    c->l1_hfgitr = has_fgt ? HFGITR_VMALLE1_ALL : 0;
    c->l1_hdfgrtr = 0;
    c->l1_hdfgwtr = 0;
    c->l1_hcrx = 0;
    c->l1_cptr = cptr;
    c->l1_cnthctl = mrs(CNTHCTL_EL2);
    c->l1_vttbr = mrs(VTTBR_EL2);
    c->l1_vtcr = mrs(VTCR_EL2);

    c->host_midr = mrs(MIDR_EL1);
    c->host_mpidr = mrs(MPIDR_EL1);
    VN(c, V_VPIDR) = c->host_midr;
    VN(c, V_VMPIDR) = c->host_mpidr;
    msr(VPIDR_EL2, c->host_midr);
    msr(VMPIDR_EL2, c->host_mpidr);
    msr(HSTR_EL2, 0);
    c->hw_vpidr = c->host_midr;
    c->hw_vmpidr = c->host_mpidr;
    c->hw_cptr = cptr;
    c->hw_hstr = 0;
    c->hw_mdcr = mrs(MDCR_EL2);
    c->hw_hfgrtr = hfgr;
    c->hw_hfgwtr = hfgw;
    c->hw_hfgitr = c->l1_hfgitr;
    c->hw_hdfgrtr = 0;
    c->hw_hdfgwtr = 0;
    c->hw_hcrx = 0;
    for (int i = 0; i < hv_nv2_ich_lrs; i++)
        hv_nv2_ich_lr_write(i, 0);
    /* Clear stale iBoot timer state and CNTVOFF so L1 Virtual EL2 starts in
     * architectural EL2 timebase (CNTVCT_EL0 == CNTPCT_EL0). Also reset
     * stolen_time on BSP so secondary CPUs that enter non-NV2 EL1 (e.g.
     * hypervisorlaunchtype off) never diverge from CPU 0's CNTVOFF_EL2=0. */
    if (cpu == boot_cpu_idx)
        hv_reset_stolen_time();
    else
        msr(CNTVOFF_EL2, 0);
    msr(NV2_CNTP_CTL02, 0);
    msr(NV2_CNTV_CTL02, 0);
    if (has_hw_nv2) {
        msr(NV2_VNCR_EL2, vncr);
        msr(NV2_AVNCR_EL2, avncr);
    }

    u64 hcr;
    if (has_hw_nv2) {
        hcr = (mrs(HCR_EL2) & ~(HCR_TGE | HCR_TTLB)) | HCR_NV | HCR_NV1 | HCR_NV2 | HCR_AT |
              HCR_TID3 | HCR_TWI;
    } else {
        /*
         * Software Virtual-EL2 (non-FEAT_NV2 ARMv8.4): do not set RES0 NV bits.
         * Set HCR_TID3 for ID-reg virtualization and HCR_TTLB when FEAT_FGT is
         * absent so L1 EL1-form TLBIs trap cleanly to hv_nv2_tlbi().
         */
        hcr = (mrs(HCR_EL2) & ~HCR_TGE) | HCR_TID3 | (has_fgt ? 0ULL : HCR_TTLB);
    }
    c->l1_hcr = hcr;
    hv_write_hcr(hcr);
    sysop("isb");

    c->armed = true;
    __atomic_fetch_or(&hv_nv2_armed_mask, BIT(cpu), __ATOMIC_RELEASE);
    if (!has_hw_nv2)
        hv_sw_vel2_cpu_arm(cpu);
    hv_refresh_cntpct_fastpath_cpu();
    printf("HV NV2: armed CPU %d at virtual EL2 (%s, vncr=0x%lx hcr=0x%lx)\n",
           cpu, has_hw_nv2 ? "hw" : "sw", vncr, hcr);
}

bool hv_nv2_was_disarmed(void)
{
    return hv_nv2_disarmed;
}

u64 hv_nv2_query_caps(void)
{
    u64 caps = 0;
    if (hv_nv2_capable)
        caps |= HV_NV2_CTL_CAP_SUPPORTED;
    if (hv_nv2_cpu_armed())
        caps |= HV_NV2_CTL_CAP_ARMED;
    return caps;
}

bool hv_nv2_cpu_disarm(void)
{
    int cpu = smp_id();
    if (cpu < 0 || cpu >= MAX_CPUS || cpu != boot_cpu_idx)
        return false;

    struct hv_nv2_cpu *c = &hv_nv2_cpus[cpu];
    if (!c->armed)
        return true;
    if (c->child || __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE) != BIT(boot_cpu_idx))
        return false;

    u64 hcr = mrs(HCR_EL2) & ~(HCR_NV | HCR_NV1 | HCR_NV2 | HCR_AT | HCR_TID2 | HCR_TTLB |
                               HCR_VF | HCR_IMO);
    if (cpu_features->apple_sysregs_unlocked && !hv_soc_caps_get()->require_wfi_trap)
        hcr &= ~HCR_TWI;
    hv_write_hcr(hcr);
    if (hv_nv2_has_hw_nv2()) {
        msr(NV2_VNCR_EL2, 0);
        msr(NV2_AVNCR_EL2, 0);
    } else {
        hv_sw_vel2_disarm();
    }
    if (hv_nv2_has_fgt()) {
        u64 hfg = 0;
        if (FIELD_GET(ID_AA64PFR1_SME, mrs(SYS_ID_AA64PFR1_EL1)))
            hfg |= HFGxTR_nSMPRI_EL1 | HFGxTR_nTPIDR2_EL0;
        msr(SYS_HFGRTR_EL2, hfg);
        msr(SYS_HFGWTR_EL2, hfg);
        msr(SYS_HFGITR_EL2, 0);
        msr(SYS_HDFGRTR_EL2, 0);
        msr(SYS_HDFGWTR_EL2, 0);
    }
    if (hv_nv2_has_hcx())
        msr(SYS_HCRX_EL2, 0);
    sysop("tlbi vmalle1");
    sysop("dsb sy");
    sysop("isb");

    c->armed = false;
    __atomic_fetch_and(&hv_nv2_armed_mask, ~BIT(cpu), __ATOMIC_RELEASE);
    hv_nv2_disarmed = true;
    hv_windows_disable_nested_el2();
    hv_t8152_gic_reset_for_el1();
    if (!(mrs(NV2_CNTV_CTL02) & CNTx_CTL_ENABLE)) {
        msr(NV2_CNTV_CVAL02, ~0ULL);
        msr(NV2_CNTV_CTL02, 0);
    }
    hv_refresh_pmccntr_fastpath();
    hv_reset_stolen_time();
    printf("HV NV2: disarmed by firmware on CPU %d (dropping to EL1, hcr=0x%lx)\n", cpu, hcr);
    return true;
}

static inline void hv_nv2_sync_nv1(struct hv_nv2_cpu *c)
{
    if (!c->armed || c->child || !hv_nv2_has_hw_nv2())
        return;
    bool want_nv1 = !(VN(c, V_HCR) & HCR_E2H);
    u64 hcr = mrs(HCR_EL2);
    u64 target = want_nv1 ? (hcr | HCR_NV1) : (hcr & ~HCR_NV1);
    if (target != hcr) {
        hv_write_hcr(target);
        c->l1_hcr = target;
        sysop("isb");
    }
}

bool hv_nv2_cpu_armed(void)
{
    u64 cpu = smp_id();
    return cpu < MAX_CPUS && hv_nv2_cpus[cpu].armed;
}

bool hv_nv2_any_armed(void)
{
    return __atomic_load_n(&hv_nv2_armed_mask, __ATOMIC_ACQUIRE) != 0;
}

bool hv_nv2_cpu_in_child(void)
{
    u64 cpu = smp_id();
    return cpu < MAX_CPUS && hv_nv2_cpus[cpu].armed && hv_nv2_cpus[cpu].child;
}

bool hv_nv2_cpu_in_vm(void)
{
    u64 cpu = smp_id();
    return cpu < MAX_CPUS && hv_nv2_cpus[cpu].armed && hv_nv2_cpus[cpu].child &&
           hv_nv2_cpus[cpu].vm;
}

bool hv_nv2_cpu_in_vel2(void)
{
    u64 cpu = smp_id();
    return cpu < MAX_CPUS && hv_nv2_cpus[cpu].armed && !hv_nv2_cpus[cpu].child;
}

bool hv_nv2_cpu_has_vm_state(void)
{
    u64 cpu = smp_id();
    return cpu < MAX_CPUS && hv_nv2_cpus[cpu].armed && hv_nv2_cpus[cpu].has_vm_state;
}

u64 hv_nv2_current_vttbr(void)
{
    u64 cpu = smp_id();
    if (cpu >= MAX_CPUS)
        return 0;
    struct hv_nv2_cpu *c = &hv_nv2_cpus[cpu];
    return (c->armed && c->child && c->vm) ? VN(c, V_VTTBR) : 0;
}

/* ---------------------------------------------------------------------- */
/* EL1 register file swap */

#define NV2_BANK(OP)                                                                               \
    OP(NV2_CPACR_EL12, V_CPACR)                                                                    \
    OP(NV2_CTXIDR_EL12, V_CONTEXTIDR)                                                              \
    OP(NV2_TCR_EL12, V_TCR)                                                                        \
    OP(NV2_AFSR0_EL12, V_AFSR0)                                                                    \
    OP(NV2_AFSR1_EL12, V_AFSR1)                                                                    \
    OP(NV2_ESR_EL12, V_ESR)                                                                        \
    OP(NV2_MAIR_EL12, V_MAIR)                                                                      \
    OP(NV2_AMAIR_EL12, V_AMAIR)                                                                    \
    OP(SYS_MDSCR_EL1, V_MDSCR)                                                                     \
    OP(NV2_SPSR_EL12, V_SPSR)                                                                      \
    OP(NV2_TTBR0_EL12, V_TTBR0)                                                                    \
    OP(NV2_TTBR1_EL12, V_TTBR1)                                                                    \
    OP(NV2_FAR_EL12, V_FAR)                                                                        \
    OP(NV2_ELR_EL12, V_ELR)                                                                        \
    OP(NV2_VBAR_EL12, V_VBAR)

static void hv_nv2_bank_save(u64 *b)
{
#define SAVE(reg, off) b[(off) / 8] = _mrs(sr_tkn(reg));
    NV2_BANK(SAVE)
#undef SAVE
    b[V_SCTLR / 8] = mrs(NV2_SCTLR_EL12);
}

static void hv_nv2_bank_load(const u64 *b)
{
    /* At EL2 (HCR_E2H=1) EL12 translation is inactive until ERET; callers synchronize with ISB. */
#define LOAD(reg, off) _msr(sr_tkn(reg), b[(off) / 8]);
    NV2_BANK(LOAD)
#undef LOAD
    msr(NV2_SCTLR_EL12, b[V_SCTLR / 8]);
}

/* ---------------------------------------------------------------------- */
/* Nested GICv3 List Registers & Maintenance */

static u64 hv_nv2_ich_lr_read(int i)
{
    switch (i) {
        case 0: return mrs(sys_reg(3, 4, 12, 12, 0));
        case 1: return mrs(sys_reg(3, 4, 12, 12, 1));
        case 2: return mrs(sys_reg(3, 4, 12, 12, 2));
        case 3: return mrs(sys_reg(3, 4, 12, 12, 3));
        case 4: return mrs(sys_reg(3, 4, 12, 12, 4));
        case 5: return mrs(sys_reg(3, 4, 12, 12, 5));
        case 6: return mrs(sys_reg(3, 4, 12, 12, 6));
        default: return mrs(sys_reg(3, 4, 12, 12, 7));
    }
}

static void hv_nv2_ich_lr_write(int i, u64 v)
{
    switch (i) {
        case 0: msr(sys_reg(3, 4, 12, 12, 0), v); break;
        case 1: msr(sys_reg(3, 4, 12, 12, 1), v); break;
        case 2: msr(sys_reg(3, 4, 12, 12, 2), v); break;
        case 3: msr(sys_reg(3, 4, 12, 12, 3), v); break;
        case 4: msr(sys_reg(3, 4, 12, 12, 4), v); break;
        case 5: msr(sys_reg(3, 4, 12, 12, 5), v); break;
        case 6: msr(sys_reg(3, 4, 12, 12, 6), v); break;
        default: msr(sys_reg(3, 4, 12, 12, 7), v); break;
    }
}

/* Compute ICH_MISR/EISR/ELRSR from L1's VNCR list registers (IHI 0069). */
static u64 hv_nv2_gic_status(struct hv_nv2_cpu *c, unsigned op2)
{
    u64 empty = 0, eoi = 0;
    unsigned valid = 0;
    bool pending = false;

    for (int i = 0; i < hv_nv2_ich_lrs; i++) {
        u64 lr = c->vncr[V_ICH_LR0 / 8 + i];
        unsigned state = (unsigned)(lr >> 62);
        bool eoi_event = !state && !(lr & BIT(61)) && (lr & BIT(41));
        if (!state && !eoi_event)
            empty |= BIT(i);
        if (eoi_event)
            eoi |= BIT(i);
        valid += !!state;
        pending |= !!(state & 1);
    }
    if (op2 == 5)
        return empty;
    if (op2 == 3)
        return eoi;

    u64 hcr = VN(c, V_ICH_HCR), vmcr = VN(c, V_ICH_VMCR);
    u64 misr = !!eoi;
    if ((hcr & BIT(1)) && valid <= 1)
        misr |= BIT(1);
    if ((hcr & BIT(2)) && (hcr & GENMASK(31, 27)))
        misr |= BIT(2);
    if ((hcr & BIT(3)) && !pending)
        misr |= BIT(3);
    for (unsigned group = 0; group < 2; group++) {
        unsigned bit = 4 + 2 * group + !(vmcr & BIT(group));
        if (hcr & BIT(bit))
            misr |= BIT(bit);
    }
    return misr;
}

static void hv_nv2_gic_enter(struct hv_nv2_cpu *c)
{
    u64 cpu = smp_id();
    bool maint_can_fire = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_VGIC_MAINT) &&
                          !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_VGIC_MAINT);

    c->lr_loaded_mask = 0;
    c->lr_hw_mask = 0;
    c->lr_eoi_hidden_mask = 0;
    for (int i = 0; i < hv_nv2_ich_lrs; i++) {
        u64 lr = c->vncr[V_ICH_LR0 / 8 + i];
        if (!lr)
            continue;
        if ((lr & BIT(61)) && (lr >> 62)) {
            /*
             * Strip ICH_LR_HW (Apple Silicon has no physical GIC distributor
             * connected to hardware LRs) and set EOI maintenance instead so L0
             * immediately deactivates pINTID on L1's software GIC / AIC when
             * L2 writes ICC_EOIR1_EL1.
             */
            c->lr_hw_mask |= (u32)BIT(i);
            c->lr_hw_pintid[i] = (u16)((lr >> 32) & 0x3ff);
            lr &= ~(BIT(61) | GENMASK(41, 32));
            lr |= BIT(41); /* EOI */
        } else if (!maint_can_fire && !(lr >> 62) && !(lr & BIT(61)) && (lr & BIT(41))) {
            /* Hide already-completed non-HW EOI LRs while PPI 25 cannot fire. */
            c->lr_eoi_hidden_mask |= (u32)BIT(i);
            continue;
        }
        hv_nv2_ich_lr_write(i, lr);
        c->lr_loaded_mask |= (u32)BIT(i);
    }
    msr(NV2_ICH_AP0R0, VN(c, V_ICH_AP0R0));
    msr(NV2_ICH_AP1R0, VN(c, V_ICH_AP1R0));
    msr(NV2_ICH_VMCR, VN(c, V_ICH_VMCR));

    u64 vhcr_ich = VN(c, V_ICH_HCR);
    c->ich_hcr_masked = 0;
    if (!maint_can_fire) {
        c->ich_hcr_masked = vhcr_ich & GENMASK(7, 1);
        vhcr_ich &= ~GENMASK(7, 1);
    }
    msr(NV2_ICH_HCR, vhcr_ich);
}

static void hv_nv2_gic_exit(struct hv_nv2_cpu *c)
{
    VN(c, V_ICH_HCR) = mrs(NV2_ICH_HCR) | c->ich_hcr_masked;
    c->ich_hcr_masked = 0;
    msr(NV2_ICH_HCR, 0);
    sysop("isb");

    u32 mask = c->lr_loaded_mask;
    while (mask) {
        int i = __builtin_ctz(mask);
        mask &= ~(1u << i);
        u64 lr = hv_nv2_ich_lr_read(i);
        if (c->lr_hw_mask & BIT(i)) {
            unsigned state = (unsigned)(lr >> 62);
            if (state == 0) {
                hv_t8152_gic_deactivate_hw(c->lr_hw_pintid[i]);
                lr = 0;
            } else {
                lr &= ~GENMASK(41, 32);
                lr |= BIT(61) | (((u64)c->lr_hw_pintid[i]) << 32);
            }
        }
        c->vncr[V_ICH_LR0 / 8 + i] = lr;
        hv_nv2_ich_lr_write(i, 0);
    }
    c->lr_loaded_mask = 0;
    c->lr_hw_mask = 0;
    c->lr_eoi_hidden_mask = 0;

    VN(c, V_ICH_AP0R0) = mrs(NV2_ICH_AP0R0);
    VN(c, V_ICH_AP1R0) = mrs(NV2_ICH_AP1R0);
    VN(c, V_ICH_VMCR) = mrs(NV2_ICH_VMCR);

    /* Restore L0 trap-all ICH registers (child_exit restores HCR_EL2 + ISB right after). */
    hv_t8152_gic_restore_ich_only();
}

static void hv_nv2_release_l2_timer_hold(struct hv_nv2_cpu *c, u32 pintid)
{
    u64 cpu = smp_id();
    if (pintid == NV2_PPI_TIMER_V) {
        if (c->l2_v_held && hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_V)) {
            c->l2_v_held = false;
            reg_clr(NV2_CNTV_CTL02, CNTx_CTL_IMASK);
            if (!(c->cnthctl & CNTHCTL_EL1TVT))
                reg_clr(CNTHCTL_EL2, CNTHCTL_EL1TVT);
        } else if (cpu_features->apple_sysregs_unlocked &&
                   hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_V)) {
            reg_set(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, VM_TMR_FIQ_ENA_ENA_V);
        }
        sysop("isb");
        u64 vctl = mrs(NV2_CNTV_CTL02);
        bool v_firing = (vctl & (CNTx_CTL_ENABLE | CNTx_CTL_IMASK | CNTx_CTL_ISTATUS)) ==
                        (CNTx_CTL_ENABLE | CNTx_CTL_ISTATUS);
        hv_t8152_gic_set_ppi_level(NV2_PPI_TIMER_V, v_firing);
    } else if (pintid == NV2_PPI_TIMER_P) {
        if (c->l2_p_held && hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_P)) {
            c->l2_p_held = false;
            reg_clr(NV2_CNTP_CTL02, CNTx_CTL_IMASK);
        } else if (cpu_features->apple_sysregs_unlocked &&
                   hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_P)) {
            reg_set(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, VM_TMR_FIQ_ENA_ENA_P);
        }
        sysop("isb");
        u64 pctl = mrs(NV2_CNTP_CTL02);
        bool p_firing = (pctl & (CNTx_CTL_ENABLE | CNTx_CTL_IMASK | CNTx_CTL_ISTATUS)) ==
                        (CNTx_CTL_ENABLE | CNTx_CTL_ISTATUS);
        hv_t8152_gic_set_ppi_level(NV2_PPI_TIMER_P, p_firing);
    }
}

bool hv_nv2_handle_child_maint_irq(void)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child || !c->vm)
        return false;

    u64 eisr = mrs(NV2_ICH_EISR);
    bool handled_hw = false;
    for (int i = 0; i < hv_nv2_ich_lrs; i++) {
        if ((eisr & BIT(i)) && (c->lr_hw_mask & BIT(i))) {
            u16 pintid = c->lr_hw_pintid[i];
            hv_nv2_ich_lr_write(i, 0);
            c->vncr[V_ICH_LR0 / 8 + i] = 0;
            c->lr_hw_mask &= ~(u32)BIT(i);
            c->lr_loaded_mask &= ~(u32)BIT(i);
            hv_t8152_gic_deactivate_hw(pintid);
            hv_nv2_release_l2_timer_hold(c, pintid);
            c->n_maint_hw++;
            handled_hw = true;
        }
    }
    if (handled_hw)
        sysop("isb");

    /* If no L1-requested maintenance reason remains, resume L2 directly. */
    return mrs(NV2_ICH_MISR) == 0;
}

bool hv_nv2_child_check_maint_fiq(bool *handled_out)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child || !c->vm)
        return false;
    if (!c->lr_loaded_mask && !(VN(c, V_ICH_HCR) & GENMASK(7, 1)))
        return false;
    if (mrs(NV2_ICH_MISR) == 0)
        return false;
    bool all_done = hv_nv2_handle_child_maint_irq();
    if (handled_out)
        *handled_out = true;
    return !all_done;
}

/* ---------------------------------------------------------------------- */
/* Nested Timers (multiplexing L1 EL2 timers with L2 EL1 timers + Aura tick) */

static void hv_nv2_timers_enter(struct hv_nv2_cpu *c)
{
    u64 cpu = smp_id();

    /* Strip carrier IMASK holds when snapshotting L1's architectural EL2 timers. */
    c->l1_tmr[0] = hv_t8152_gic_timer_guest_read_pub(true, true, mrs(NV2_CNTP_CTL02));
    c->l1_tmr[1] = mrs(NV2_CNTP_CVAL02);
    c->l1_tmr[2] = hv_t8152_gic_timer_guest_read_pub(false, true, mrs(NV2_CNTV_CTL02));
    c->l1_tmr[3] = mrs(NV2_CNTV_CVAL02);
    hv_t8152_gic_timer_guest_write_pub(true, true);
    hv_t8152_gic_timer_guest_write_pub(false, true);
    msr(NV2_CNTP_CTL02, 0);
    msr(NV2_CNTV_CTL02, 0);

    /*
     * Preserve Aura's own host tick on SYS_CNTHP_EL2 (T8142) / CNTP_EL0 while
     * ensuring L1's earlier deliverable EL2 timer deadline preempts L2 on time.
     */
    c->saved_host_cval = hv_host_timer_read_cval();
    c->saved_host_ctl = hv_host_timer_read_ctl();

    bool p_on = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_HYP_P) &&
                !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_HYP_P) &&
                ((c->l1_tmr[0] & 3) == 1);
    bool v_on = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_HYP_V) &&
                !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_HYP_V) &&
                ((c->l1_tmr[2] & 3) == 1);
    if (p_on || v_on) {
        u64 l1_at = p_on ? c->l1_tmr[1] : c->l1_tmr[3];
        if (p_on && v_on && c->l1_tmr[3] < l1_at)
            l1_at = c->l1_tmr[3];
        bool host_on = (c->saved_host_ctl & 3) == 1;
        if (!host_on || l1_at < c->saved_host_cval) {
            hv_host_timer_write_cval(l1_at);
            hv_host_timer_write_ctl(CNTx_CTL_ENABLE);
        }
    }

    /*
     * Load L2's CNTVOFF and virtual/physical timers from VNCR.
     *
     * On real ARM GICv3, an already-active or disabled PPI (e.g., PPI 18 while
     * L1 has injected it into L2 via an ICH_LR with HW=1) does NOT re-interrupt
     * EL2 until deactivated. On Apple Silicon (!apple_sysregs_unlocked), EL1
     * timers assert level-triggered physical FIQ directly to EL2 whenever
     * ENABLE=1 && IMASK=0 && ISTATUS=1, so we hold synthetic IMASK=1 on
     * hardware CTL02 until L2 EOIs the LR (or updates CTL), trapping CNTV_* via
     * CNTHCTL_EL2.EL1TVT only during the brief hold window to hide the bit.
     */
    bool l2_p_can_fire = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_P) &&
                         !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_P);
    bool l2_v_can_fire = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_V) &&
                         !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_V);
    u64 l2_pctl = VN(c, V_CNTP_CTL) & 3;
    u64 l2_vctl = VN(c, V_CNTV_CTL) & 3;
    c->l2_p_held = false;
    c->l2_v_held = false;

    if (!cpu_features->apple_sysregs_unlocked) {
        if (l2_pctl == CNTx_CTL_ENABLE && !l2_p_can_fire) {
            l2_pctl |= CNTx_CTL_IMASK;
            c->l2_p_held = true;
        }
        if (l2_vctl == CNTx_CTL_ENABLE && !l2_v_can_fire) {
            l2_vctl |= CNTx_CTL_IMASK;
            c->l2_v_held = true;
        }
    }

    msr(CNTVOFF_EL2, VN(c, V_CNTVOFF));
    msr(NV2_CNTP_CVAL02, VN(c, V_CNTP_CVAL));
    msr(NV2_CNTV_CVAL02, VN(c, V_CNTV_CVAL));
    msr(NV2_CNTP_CTL02, l2_pctl);
    msr(NV2_CNTV_CTL02, l2_vctl);

    /*
     * Unmask Apple VM timer FIQ gate on cores with unlocked Apple sysregs;
     * gate solely on GIC PPI enable/active state (not current CTL enable) so
     * untrapped L2 timer writes can still fire FIQ on expiry.
     * On M4/M5/M6 (!apple_sysregs_unlocked), L2's CTL02 IMASK gates FIQ.
     */
    if (cpu_features->apple_sysregs_unlocked) {
        u64 vmtmr = mrs(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2);
        c->l1_vmtmr = vmtmr;
        if (l2_p_can_fire)
            vmtmr |= VM_TMR_FIQ_ENA_ENA_P;
        else
            vmtmr &= ~VM_TMR_FIQ_ENA_ENA_P;
        if (l2_v_can_fire)
            vmtmr |= VM_TMR_FIQ_ENA_ENA_V;
        else
            vmtmr &= ~VM_TMR_FIQ_ENA_ENA_V;
        msr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, vmtmr);
    }

    /*
     * Keep EL1PCTEN/EL1PTEN clear on cores that must trap EL1 physical counter/timer
     * accesses (T8142: native EL1 CNTPCT is frozen; L0 serves it on the fast path).
     * On cores with native EL1 counter/timer access (T6031), propagate L1's
     * EL1PCTEN/EL1PTEN trap policy directly to hardware CNTHCTL_EL2.
     */
    const struct hv_soc_caps *caps = hv_soc_caps_get();
    u64 hctl = c->l1_cnthctl & ~(CNTHCTL_EL1TVT | CNTHCTL_EL1TVCT);
    hctl |= c->cnthctl & (CNTHCTL_EL1TVT | CNTHCTL_EL1TVCT);
    if (!caps->trap_el1_cntpct) {
        hctl &= ~CNTHCTL_EL1PCTEN;
        hctl |= c->cnthctl & CNTHCTL_EL1PCTEN;
    }
    if (!caps->trap_el1_cntp_timer) {
        hctl &= ~CNTHCTL_EL1PTEN;
        hctl |= c->cnthctl & CNTHCTL_EL1PTEN;
    }
    if (c->l2_v_held)
        hctl |= CNTHCTL_EL1TVT;
    msr(CNTHCTL_EL2, hctl);
    sysop("isb");
}

static void hv_nv2_timers_exit(struct hv_nv2_cpu *c)
{
    u64 pctl = mrs(NV2_CNTP_CTL02);
    u64 vctl = mrs(NV2_CNTV_CTL02);
    if (c->l2_p_held) {
        pctl &= ~(u64)CNTx_CTL_IMASK;
        c->l2_p_held = false;
    }
    if (c->l2_v_held) {
        vctl &= ~(u64)CNTx_CTL_IMASK;
        c->l2_v_held = false;
    }
    VN(c, V_CNTP_CVAL) = mrs(NV2_CNTP_CVAL02);
    VN(c, V_CNTV_CVAL) = mrs(NV2_CNTV_CVAL02);
    VN(c, V_CNTP_CTL) = pctl;
    VN(c, V_CNTV_CTL) = vctl;
    msr(NV2_CNTP_CTL02, 0);
    msr(NV2_CNTV_CTL02, 0);

    /* Restore Aura's host tick deadline. */
    hv_host_timer_write_cval(c->saved_host_cval);
    hv_host_timer_write_ctl(c->saved_host_ctl);

    /* Restore L1's CNTVOFF=0 and EL2 physical/virtual timers. */
    msr(CNTVOFF_EL2, 0);
    msr(NV2_CNTP_CVAL02, c->l1_tmr[1]);
    msr(NV2_CNTV_CVAL02, c->l1_tmr[3]);
    msr(NV2_CNTP_CTL02, c->l1_tmr[0] & 3);
    msr(NV2_CNTV_CTL02, c->l1_tmr[2] & 3);
    msr(CNTHCTL_EL2, c->l1_cnthctl);
    if (cpu_features->apple_sysregs_unlocked)
        msr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, c->l1_vmtmr);
    sysop("isb");
}

bool hv_nv2_child_check_timers_fiq(void)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child || !c->vm)
        return false;

    u64 cpu = smp_id();
    bool l1_p_armed = ((c->l1_tmr[0] & 3) == 1);
    bool l1_v_armed = ((c->l1_tmr[2] & 3) == 1);
    bool l1_p_due = false;
    bool l1_v_due = false;
    if (l1_p_armed || l1_v_armed) {
        u64 now = hv_host_counter();
        if (l1_p_armed && now >= c->l1_tmr[1])
            l1_p_due = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_HYP_P) &&
                       !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_HYP_P);
        if (l1_v_armed && now >= c->l1_tmr[3])
            l1_v_due = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_HYP_V) &&
                       !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_HYP_V);
    }

    u64 l2_pctl = mrs(NV2_CNTP_CTL02);
    u64 l2_vctl = mrs(NV2_CNTV_CTL02);
    bool l2_p_raw = (l2_pctl & (CNTx_CTL_ENABLE | CNTx_CTL_ISTATUS)) ==
                    (CNTx_CTL_ENABLE | CNTx_CTL_ISTATUS);
    bool l2_v_raw = (l2_vctl & (CNTx_CTL_ENABLE | CNTx_CTL_ISTATUS)) ==
                    (CNTx_CTL_ENABLE | CNTx_CTL_ISTATUS);

    if (cpu_features->apple_sysregs_unlocked) {
        if (l2_p_raw)
            reg_clr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, VM_TMR_FIQ_ENA_ENA_P);
        if (l2_v_raw)
            reg_clr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, VM_TMR_FIQ_ENA_ENA_V);
        if (l2_p_raw || l2_v_raw)
            sysop("isb");
    }

    bool l2_p_can_fire = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_P) &&
                         !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_P);
    bool l2_v_can_fire = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_V) &&
                         !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_V);

    if (!cpu_features->apple_sysregs_unlocked) {
        if (l2_p_raw && !(l2_pctl & CNTx_CTL_IMASK) && !l2_p_can_fire) {
            c->l2_p_held = true;
            reg_set(NV2_CNTP_CTL02, CNTx_CTL_IMASK);
            sysop("isb");
        }
        if (l2_v_raw && !(l2_vctl & CNTx_CTL_IMASK) && !l2_v_can_fire) {
            c->l2_v_held = true;
            reg_set(NV2_CNTV_CTL02, CNTx_CTL_IMASK);
            reg_set(CNTHCTL_EL2, CNTHCTL_EL1TVT);
            sysop("isb");
        }
    }

    bool l2_p_firing = l2_p_raw && !(l2_pctl & CNTx_CTL_IMASK) && l2_p_can_fire;
    bool l2_v_firing = l2_v_raw && !(l2_vctl & CNTx_CTL_IMASK) && l2_v_can_fire;

    return l1_p_due || l1_v_due || l2_p_firing || l2_v_firing;
}

void hv_nv2_child_sync_tick(void)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child || !c->vm)
        return;

    c->saved_host_cval = hv_host_timer_read_cval();
    c->saved_host_ctl = hv_host_timer_read_ctl();

    u64 cpu = smp_id();
    bool p_on = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_HYP_P) &&
                !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_HYP_P) &&
                ((c->l1_tmr[0] & 3) == 1);
    bool v_on = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_HYP_V) &&
                !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_HYP_V) &&
                ((c->l1_tmr[2] & 3) == 1);
    if (p_on || v_on) {
        u64 l1_at = p_on ? c->l1_tmr[1] : c->l1_tmr[3];
        if (p_on && v_on && c->l1_tmr[3] < l1_at)
            l1_at = c->l1_tmr[3];
        bool host_on = (c->saved_host_ctl & 3) == 1;
        if (!host_on || l1_at < c->saved_host_cval) {
            hv_host_timer_write_cval(l1_at);
            hv_host_timer_write_ctl(CNTx_CTL_ENABLE);
            sysop("isb");
        }
    }
}

bool hv_nv2_l1_has_pending_irq(void)
{
    return hv_t8152_gic_has_deliverable();
}

bool hv_nv2_fast_cntpct_allowed(void)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child)
        return true;
    if (c->vm)
        return (c->cnthctl & CNTHCTL_EL1PCTEN) != 0;
    return false;
}

bool hv_nv2_fast_ctr_read(u64 *val_out)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child || !c->vm)
        return false;
    if (!(VN(c, V_HCR) & HCR_TID2))
        return false;
    u64 key = VN(c, V_VTTBR) & ~1ULL;
    if (c->cached_ctr_valid && c->cached_ctr_vttbr == key) {
        *val_out = c->cached_ctr_val;
        return true;
    }
    u64 val = 0;
    if (hv_nv2_ctr_lookup(key, &val)) {
        c->cached_ctr_vttbr = key;
        c->cached_ctr_val = val;
        c->cached_ctr_valid = true;
        *val_out = val;
        return true;
    }
    return false;
}

void hv_nv2_l1_gic_refresh(void)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || c->child)
        return;
    hv_nv2_sync_nv1(c);

    /* PPI 25: vGIC maintenance interrupt computed from VNCR LRs/HCR/VMCR. */
    bool maint = ((VN(c, V_ICH_HCR) & 1) != 0) && (hv_nv2_gic_status(c, 2) != 0);
    hv_t8152_gic_set_ppi_level(NV2_PPI_VGIC_MAINT, maint);

    /* L2 virtual/physical timers preserved in VNCR while L1 runs -> PPI 18/17. */
    if (c->has_vm_state) {
        u64 now = hv_host_counter();
        u64 vctl = VN(c, V_CNTV_CTL);
        bool v_assert = false;
        if (vctl & CNTx_CTL_ENABLE) {
            bool expired = (now - VN(c, V_CNTVOFF)) >= VN(c, V_CNTV_CVAL);
            if (expired) {
                vctl |= CNTx_CTL_ISTATUS;
                VN(c, V_CNTV_CTL) = vctl;
                v_assert = !(vctl & CNTx_CTL_IMASK);
            } else if (vctl & CNTx_CTL_ISTATUS) {
                vctl &= ~CNTx_CTL_ISTATUS;
                VN(c, V_CNTV_CTL) = vctl;
            }
        }
        hv_t8152_gic_set_ppi_level(NV2_PPI_TIMER_V, v_assert);

        u64 pctl = VN(c, V_CNTP_CTL);
        bool p_assert = false;
        if (pctl & CNTx_CTL_ENABLE) {
            bool expired = now >= VN(c, V_CNTP_CVAL);
            if (expired) {
                pctl |= CNTx_CTL_ISTATUS;
                VN(c, V_CNTP_CTL) = pctl;
                p_assert = !(pctl & CNTx_CTL_IMASK);
            } else if (pctl & CNTx_CTL_ISTATUS) {
                pctl &= ~CNTx_CTL_ISTATUS;
                VN(c, V_CNTP_CTL) = pctl;
            }
        }
        hv_t8152_gic_set_ppi_level(NV2_PPI_TIMER_P, p_assert);
    }
}

/* ---------------------------------------------------------------------- */
/* Child Entry and Exit */

static u64 hv_nv2_entry_pstate(u64 from_spsr)
{
    u64 pstate = (from_spsr & (GENMASK(31, 28) | SPSR_DIT | SPSR_PAN)) | 0x3c5;
    u64 sctlr = mrs(NV2_SCTLR_EL12);
    if (!(sctlr & SCTLR_SPAN))
        pstate |= SPSR_PAN;
    if (sctlr & SCTLR_DSSBS)
        pstate |= SPSR_SSBS;
    else
        pstate &= ~SPSR_SSBS;
    return pstate;
}

static inline void hv_nv2_sync_ctx(struct exc_info *ctx)
{
    if (!ctx)
        return;
    ctx->elr = mrs(ELR_EL2);
    ctx->spsr = mrs(SPSR_EL2);
    ctx->sp[0] = mrs(SP_EL0);
    ctx->sp[1] = mrs(SP_EL1);
}

static bool hv_nv2_child_enter(struct hv_nv2_cpu *c, struct exc_info *ctx, u64 spsr, u64 elr)
{
    u64 vhcr = VN(c, V_HCR);
    bool vm = (vhcr & HCR_VM) != 0;

    if (c->ctr_pending) {
        if (vm && ctx && (VN(c, V_VTTBR) & ~1ULL) == c->ctr_vttbr &&
            elr == c->ctr_elr + 4 && c->ctr_rt < 31) {
            hv_nv2_ctr_store(c->ctr_vttbr, ctx->regs[c->ctr_rt]);
        }
        c->ctr_pending = false;
    }

    /*
     * ARMv8 architecture (HCR_EL2.IMO=1): transitioning from EL2 (where
     * PSTATE.I=1 masks IRQs) into Lower EL (L2 VM) immediately unmasks physical
     * IRQs routed to EL2. If L1 already has a deliverable IRQ (e.g., an SGI 5
     * or timer PPI that arrived while L1 had PSTATE.I=1 just before ERET), do
     * not swallow HCR_VI and enter L2 — reflect an immediate Lower-EL IRQ back
     * to L1's VBAR_EL2 + 0x480 so synchronous Hyper-V IPIs are never starved.
     */
    if (vm && (vhcr & HCR_IMO)) {
        u64 cpu = smp_id();
        if ((mrs(NV2_CNTP_CTL02) & 7) == 5 &&
            hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_HYP_P) &&
            !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_HYP_P))
            hv_t8152_gic_set_ppi_level(NV2_PPI_TIMER_HYP_P, true);
        if ((mrs(NV2_CNTV_CTL02) & 7) == 5 &&
            hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_HYP_V) &&
            !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_HYP_V))
            hv_t8152_gic_set_ppi_level(NV2_PPI_TIMER_HYP_V, true);
        hv_nv2_l1_gic_refresh();
        if (hv_nv2_l1_has_pending_irq()) {
            msr(NV2_ELR_EL12, elr);
            msr(NV2_SPSR_EL12, spsr);
            msr(ELR_EL2, mrs(NV2_VBAR_EL12) + 0x480);
            msr(SPSR_EL2, hv_nv2_entry_pstate(spsr));
            sysop("isb");
            hv_nv2_sync_ctx(ctx);
            return true;
        }
    }

    c->l1_hcr = mrs(HCR_EL2) & ~(HCR_VI | HCR_VF);

    hv_nv2_bank_save(c->parent);
    c->parent_sp1 = mrs(SP_EL1);
    c->parent_cntkctl = mrs(NV2_CNTKCTL_EL12);

    hv_nv2_bank_load(c->vncr);
    msr(SP_EL1, VN(c, V_SP_EL1));
    msr(NV2_CNTKCTL_EL12, c->cntkctl12);

#define NV2_WRITE_IF(field, reg, val)                                                              \
    do {                                                                                           \
        u64 _nv2_v = (val);                                                                        \
        if (c->field != _nv2_v) {                                                                  \
            _msr(sr_tkn(reg), _nv2_v);                                                             \
            c->field = _nv2_v;                                                                     \
        }                                                                                          \
    } while (0)

    /* Apply L1's CPTR_EL2 as the child's trap control (keep FP enabled for EL2). */
    if (vm) {
        u64 vcptr = (vhcr & HCR_E2H) ? c->parent[V_CPACR / 8] : CPTR_E2H_FPEN;
        NV2_WRITE_IF(hw_cptr, SYS_CPTR_EL2, (vcptr & CPTR_GUEST_MASK) | CPTR_E2H_FPEN);
    }

    if (hv_nv2_has_fgt())
        NV2_WRITE_IF(hw_hfgitr, SYS_HFGITR_EL2, vm ? VN(c, V_HFGITR) : 0);

    u64 chcr;
    if (vm) {
        u64 hw_vttbr = 0, hw_vtcr = 0;
        hv_shadow_s2_get(VN(c, V_VTTBR), VN(c, V_VTCR), &hw_vttbr, &hw_vtcr);
        c->child_hw_vttbr = hw_vttbr;
        c->child_hw_vtcr = hw_vtcr;

        msr(VTTBR_EL2, hw_vttbr);
        msr(VTCR_EL2, hw_vtcr);
        NV2_WRITE_IF(hw_vpidr, VPIDR_EL2, VN(c, V_VPIDR) ? VN(c, V_VPIDR) : c->host_midr);
        NV2_WRITE_IF(hw_vmpidr, VMPIDR_EL2, VN(c, V_VMPIDR) ? VN(c, V_VMPIDR) : c->host_mpidr);
        NV2_WRITE_IF(hw_hstr, HSTR_EL2, VN(c, V_HSTR));
        NV2_WRITE_IF(hw_mdcr, MDCR_EL2, c->mdcr | MDCR_EL2_TPM | MDCR_EL2_TPMCR);
        if (hv_nv2_has_fgt()) {
            NV2_WRITE_IF(hw_hfgrtr, SYS_HFGRTR_EL2, VN(c, V_HFGRTR) | c->l1_hfgrtr);
            NV2_WRITE_IF(hw_hfgwtr, SYS_HFGWTR_EL2, VN(c, V_HFGWTR) | c->l1_hfgwtr);
            NV2_WRITE_IF(hw_hdfgrtr, SYS_HDFGRTR_EL2, VN(c, V_HDFGRTR));
            NV2_WRITE_IF(hw_hdfgwtr, SYS_HDFGWTR_EL2, VN(c, V_HDFGWTR));
        }
        if (hv_nv2_has_hcx())
            NV2_WRITE_IF(hw_hcrx, SYS_HCRX_EL2, VN(c, V_HCRX));

        hv_nv2_timers_enter(c);
        hv_nv2_gic_enter(c);
        c->has_vm_state = true;
        if (hv_nv2_has_fgt())
            c->l1_hfgitr = HFGITR_TLBI_EL1_ALL;

        /*
         * L2 VM hardware HCR_EL2: always keep L0's mandatory controls
         * (VM, IMO, FMO, AMO, TEA, TSC, TWI, TID3, RW, E2H) and
         * drop NV/NV2/AT/TGE/VI/VF so L2 runs as real EL1 under Shadow S2
         * and hardware GICv3 LRs. Preserve L1's API and APK bits through
         * NV2_CHILD_HCR_PASS instead of forcing them on behind L1's back.
         */
        chcr = (vhcr & NV2_CHILD_HCR_PASS) |
               HCR_VM | HCR_IMO | HCR_FMO | HCR_AMO | HCR_TEA | HCR_TSC |
               HCR_TWI | HCR_TID3 | HCR_RW | HCR_E2H;
    } else {
        /*
         * Non-VM EL1 drop (e.g. winload.efi with hypervisorlaunchtype off):
         * keep Aura's L0 Stage-2 and GICv3 trap-all active, drop NV/NV2/AT/TTLB.
         * Both Virtual EL2 and the non-VM EL1 child share VMID 0 / ASID 0 in
         * the hardware EL1&0 regime, so flush local EL1&0 TLBs across the swap.
         */
        if (!hv_nv2_has_hw_nv2())
            hv_sw_vel2_enter_nonvm_child();
        chcr = (c->l1_hcr & ~(HCR_NV | HCR_NV1 | HCR_NV2 | HCR_AT | HCR_TGE | HCR_TTLB)) | HCR_RW;
        __asm__ volatile("tlbi vmalle1" ::: "memory");
        sysop("dsb nsh");
    }

    hv_write_hcr(chcr);
    msr(SPSR_EL2, spsr);
    msr(ELR_EL2, elr);
    sysop("isb");

    c->child = true;
    c->vm = vm;
    c->n_entry++;
    hv_refresh_cntpct_fastpath_cpu();
    hv_nv2_sync_ctx(ctx);
    return true;
}

static void hv_nv2_child_exit(struct hv_nv2_cpu *c, struct exc_info *ctx, int kind, u64 esr,
                              bool override_hpfar, u64 hpfar_val)
{
    u64 elr = mrs(ELR_EL2);
    u64 spsr = mrs(SPSR_EL2);
    u64 far = kind ? 0 : mrs(FAR_EL2);

    if (c->hw_cptr != c->l1_cptr) {
        msr(SYS_CPTR_EL2, c->l1_cptr);
        c->hw_cptr = c->l1_cptr;
        sysop("isb");
    }

    if (c->vm) {
        if (!kind)
            c->hpfar = override_hpfar ? hpfar_val : mrs(NV2_HPFAR_EL2);

        hv_nv2_gic_exit(c);
        hv_nv2_timers_exit(c);

        msr(VTTBR_EL2, c->l1_vttbr);
        msr(VTCR_EL2, c->l1_vtcr);
        NV2_WRITE_IF(hw_vpidr, VPIDR_EL2, c->host_midr);
        NV2_WRITE_IF(hw_vmpidr, VMPIDR_EL2, c->host_mpidr);
        NV2_WRITE_IF(hw_hstr, HSTR_EL2, 0);
        NV2_WRITE_IF(hw_mdcr, MDCR_EL2, MDCR_EL2_TPM | MDCR_EL2_TPMCR);
        if (hv_nv2_has_fgt()) {
            NV2_WRITE_IF(hw_hfgrtr, SYS_HFGRTR_EL2, c->l1_hfgrtr);
            NV2_WRITE_IF(hw_hfgwtr, SYS_HFGWTR_EL2, c->l1_hfgwtr);
            NV2_WRITE_IF(hw_hdfgrtr, SYS_HDFGRTR_EL2, c->l1_hdfgrtr);
            NV2_WRITE_IF(hw_hdfgwtr, SYS_HDFGWTR_EL2, c->l1_hdfgwtr);
        }
        if (hv_nv2_has_hcx())
            NV2_WRITE_IF(hw_hcrx, SYS_HCRX_EL2, c->l1_hcrx);
    }

    bool was_vm = c->vm;
    hv_nv2_bank_save(c->vncr);
    VN(c, V_SP_EL1) = mrs(SP_EL1);
    c->cntkctl12 = mrs(NV2_CNTKCTL_EL12);

    hv_nv2_bank_load(c->parent);
    if (!was_vm) {
        if (!hv_nv2_has_hw_nv2())
            hv_sw_vel2_exit_nonvm_child(c->l1_vttbr);
        __asm__ volatile("tlbi vmalle1" ::: "memory");
        sysop("dsb nsh");
    }
    msr(SP_EL1, c->parent_sp1);
    msr(NV2_CNTKCTL_EL12, c->parent_cntkctl);

    if (hv_nv2_has_fgt())
        NV2_WRITE_IF(hw_hfgitr, SYS_HFGITR_EL2, c->l1_hfgitr);
    hv_write_hcr(c->l1_hcr);

    msr(NV2_ELR_EL12, elr);
    msr(NV2_SPSR_EL12, spsr);
    if (!kind) {
        msr(NV2_ESR_EL12, esr);
        msr(NV2_FAR_EL12, far);
    }

    msr(ELR_EL2, mrs(NV2_VBAR_EL12) + 0x400 + (u64)kind * 0x80);
    msr(SPSR_EL2, hv_nv2_entry_pstate(spsr));
    sysop("isb");

    c->child = false;
    c->vm = false;
    c->n_exit++;
    hv_refresh_cntpct_fastpath_cpu();
    hv_nv2_sync_ctx(ctx);
}
#undef NV2_WRITE_IF

void hv_nv2_child_exit_async(struct exc_info *ctx, int kind)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child || !c->vm)
        return;
    hv_nv2_child_exit(c, ctx, kind, 0, false, 0);
}

/* ---------------------------------------------------------------------- */
/* Synchronous exceptions from a running child */

static bool hv_nv2_translate_l2_va_to_ipa(struct hv_nv2_cpu *c, u64 va, u64 *ipa_out);

enum hv_nv2_child_res hv_nv2_handle_child_sync(struct exc_info *ctx, u64 *l1_ipa_out)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child)
        return HV_NV2_NOT_HANDLED;

    u64 esr = ctx->esr;
    u32 ec = (u32)(esr >> 26);
    u64 vhcr = VN(c, V_HCR);

    if (!c->vm) {
        /* Standalone EL1 child (hypervisorlaunchtype off): Aura handles everything. */
        return HV_NV2_NOT_HANDLED;
    }

    switch (ec) {
        case ESR_EC_DABORT_LOWER:
        case ESR_EC_IABORT_LOWER: {
            bool is_iabt = (ec == ESR_EC_IABORT_LOWER);
            u32 fsc = (u32)(esr & 0x3f);
            bool is_s2_fault = (fsc >= 0x04 && fsc <= 0x0f);
            if (!is_s2_fault) {
                hv_nv2_child_exit(c, ctx, 0, esr, false, 0);
                return HV_NV2_RESUME_NOADV;
            }

            bool is_s1ptw = (esr & BIT(7)) != 0;
            bool is_cm = !is_iabt && ((esr & BIT(8)) != 0);
            bool is_perm = (fsc >= 0x0c && fsc <= 0x0f);
            /*
             * ARM ARM DDI 0487: cache maintenance data aborts (CM=1) always set
             * WnR=1 even for read-only ops (DC CVAC/CVAU/CVAP). On translation
             * or AF faults, populate Shadow S2 with read check only; if the op
             * truly needs write permission (DC IVAC/ZVA), hardware will re-trap
             * as a real Stage-2 permission fault against the installed RO leaf.
             */
            bool is_write = !is_iabt && ((esr & ESR_ISS_DABORT_WnR) != 0) && !(is_cm && !is_perm);
            bool is_exec = is_iabt && !is_s1ptw;
            bool is_el0 = (ctx->spsr & 0xc) == 0;
            u64 l2_ipa;
            if (is_perm && !is_s1ptw) {
                /*
                 * ARM ARM DDI 0487: HPFAR_EL2 is UNKNOWN on Stage-2 permission
                 * faults unless S1PTW=1. Translate FAR_EL2 via L2's Stage-1 to
                 * recover the exact faulting L2 IPA.
                 */
                if (!hv_nv2_translate_l2_va_to_ipa(c, ctx->far, &l2_ipa))
                    l2_ipa = (((mrs(NV2_HPFAR_EL2) >> 4) & GENMASK(43, 0)) << 12) |
                             (ctx->far & 0xfffULL);
            } else {
                l2_ipa = (((mrs(NV2_HPFAR_EL2) >> 4) & GENMASK(43, 0)) << 12) |
                         (is_s1ptw ? 0ULL : (ctx->far & 0xfffULL));
            }
            u64 l1_ipa = 0;
            u32 l1_fsc = 0;

            enum hv_s2_fault_res res = hv_shadow_s2_handle_fault(
                VN(c, V_VTTBR), VN(c, V_VTCR), l2_ipa, is_write, is_exec, is_el0, &l1_ipa,
                &l1_fsc);

            if (res == HV_S2_MAPPED) {
                c->n_s2_map++;
                return HV_NV2_RESUME_NOADV;
            }
            if (res == HV_S2_EMULATE_L0) {
                c->n_s2_emul++;
                if (l1_ipa_out)
                    *l1_ipa_out = l1_ipa;
                return HV_NV2_EMULATE_L0;
            }
            if (res == HV_S2_INJECT_L1) {
                c->n_s2_inject++;
                u64 l1_esr = (esr & ~0x3fULL) | (l1_fsc & 0x3fULL);
                u64 l1_hpfar = (l2_ipa >> 12) << 4;
                hv_nv2_child_exit(c, ctx, 0, l1_esr, true, l1_hpfar);
                return HV_NV2_RESUME_NOADV;
            }

            /* HV_S2_UNMAPPED_L0 */
            static u32 unmap_log;
            if (unmap_log++ < 16)
                printf("HV NV2[c%d]: L2 IPA 0x%lx -> L1 IPA 0x%lx UNMAPPED in L0 "
                       "(elr=0x%lx far=0x%lx esr=0x%lx)\n",
                       smp_id(), l2_ipa, l1_ipa, ctx->elr, ctx->far, esr);
            /* Inject an L3 translation fault to L1 if L0 doesn't back it. */
            u64 l1_esr = (esr & ~0x3fULL) | 0x07ULL;
            hv_nv2_child_exit(c, ctx, 0, l1_esr, true, (l2_ipa >> 12) << 4);
            return HV_NV2_RESUME_NOADV;
        }

        case ESR_EC_HVC: {
            u32 imm = (u32)(esr & 0xffff);
            /* Aura's own absent-PMU trampoline / vendor HVCs stay in L0. */
            if (hv_undef_trap_is_ours(imm))
                return HV_NV2_NOT_HANDLED;
            if (imm == 0 && (ctx->regs[0] == HV_FB_SHADOW_CTL_MAGIC ||
                             ctx->regs[0] == HV_STANDBY_CTL_MAGIC ||
                             ctx->regs[0] == HV_SLEEP_CTL_MAGIC ||
                             ctx->regs[0] == HV_USB_PROXY_CTL_MAGIC ||
                             ctx->regs[0] == HV_DEEP_WFI_MAGIC ||
                             ctx->regs[0] == HV_NV2_CTL_MAGIC ||
                             ctx->regs[0] == HV_WINDOWS_N1_READ_CALL ||
                             ctx->regs[0] == HV_WINDOWS_N1_RELINK_CALL ||
                             ctx->regs[0] == HV_WINDOWS_N1_TLBI_CALL ||
                             ctx->regs[0] == HV_WINDOWS_ISP_TLBI_CALL ||
                             ctx->regs[0] == HV_WINDOWS_AVD_TLBI_CALL ||
                             ctx->regs[0] == HV_WINDOWS_AVE_TLBI_CALL ||
                             ctx->regs[0] == HV_WINDOWS_J804_DISP_TLBI_CALL ||
                             ctx->regs[0] == HV_WINDOWS_ANE_TLBI_CALL ||
                             ctx->regs[0] == HV_WINDOWS_J804_MEDIA_CAPS_CALL ||
                             ctx->regs[0] == HV_WINDOWS_J804_SEP_XART_CALL ||
                             ctx->regs[0] == AURA_WIN_SECBOOT_HVC_CALL ||
                             ctx->regs[0] == AURA_WIN_RTC_HVC_CALL))
                return HV_NV2_NOT_HANDLED;
            /* Hyper-V HVC #1 / guest PSCI HVC #0 -> hand to L1 (hvaa64.exe). */
            hv_nv2_child_exit(c, ctx, 0, esr, false, 0);
            return HV_NV2_RESUME_NOADV;
        }

        case ESR_EC_SMC:
            if (vhcr & HCR_TSC) {
                hv_nv2_child_exit(c, ctx, 0, esr, false, 0);
                return HV_NV2_RESUME_NOADV;
            }
            return HV_NV2_NOT_HANDLED;

        case ESR_EC_WFI: {
            bool is_wfe = (esr & 1) != 0;
            if (is_wfe ? (vhcr & HCR_TWE) : (vhcr & HCR_TWI)) {
                hv_nv2_child_exit(c, ctx, 0, esr, false, 0);
                return HV_NV2_RESUME_NOADV;
            }
            /* L1 did not trap WFI; let Aura's safe EL2 WFI hold handle it. */
            return HV_NV2_NOT_HANDLED;
        }

        case ESR_EC_MSR: {
            u64 reg = esr & (ESR_ISS_MSR_OP0 | ESR_ISS_MSR_OP2 | ESR_ISS_MSR_OP1 |
                             ESR_ISS_MSR_CRn | ESR_ISS_MSR_CRm);
            u64 rt = FIELD_GET(ESR_ISS_MSR_Rt, esr);
            bool is_read = (esr & ESR_ISS_MSR_DIR) != 0;
            u32 op0 = FIELD_GET(ESR_ISS_MSR_OP0, esr);
            u32 op1 = FIELD_GET(ESR_ISS_MSR_OP1, esr);
            u32 crn = FIELD_GET(ESR_ISS_MSR_CRn, esr);
            u32 crm = FIELD_GET(ESR_ISS_MSR_CRm, esr);
            u32 op2 = FIELD_GET(ESR_ISS_MSR_OP2, esr);

            /* T8142 CNTPCT_EL0 fast path when L1 permitted physical counter access. */
            if (is_read && reg == SYSREG_ISS(sys_reg(3, 3, 14, 0, 1)) &&
                (c->cnthctl & CNTHCTL_EL1PCTEN)) {
                if (rt < 31)
                    ctx->regs[rt] = get_ticks();
                return HV_NV2_RESUME_ADV;
            }

            /* T8142 CNTP_*_EL0 when L1 permitted EL1 physical timer access. */
            if (op0 == 3 && op1 == 3 && crn == 14 && crm == 2 &&
                (c->cnthctl & CNTHCTL_EL1PTEN)) {
                u64 val = rt < 31 ? ctx->regs[rt] : 0;
                u64 cpu = smp_id();
                bool can_fire_p = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_P) &&
                                  !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_P);
                if (op2 == 0) {
                    if (is_read) val = mrs(NV2_CNTP_TVAL02);
                    else msr(NV2_CNTP_TVAL02, val);
                } else if (op2 == 1) {
                    if (is_read) {
                        val = mrs(NV2_CNTP_CTL02);
                        if (c->l2_p_held)
                            val &= ~(u64)CNTx_CTL_IMASK;
                    } else {
                        if (!cpu_features->apple_sysregs_unlocked &&
                            (val & 3) == CNTx_CTL_ENABLE && !can_fire_p) {
                            c->l2_p_held = true;
                            val |= CNTx_CTL_IMASK;
                        } else {
                            c->l2_p_held = false;
                        }
                        msr(NV2_CNTP_CTL02, val);
                    }
                } else if (op2 == 2) {
                    if (is_read) val = mrs(NV2_CNTP_CVAL02);
                    else msr(NV2_CNTP_CVAL02, val);
                } else {
                    goto exit_to_l1;
                }
                if (is_read && rt < 31)
                    ctx->regs[rt] = val;
                if (!is_read && cpu_features->apple_sysregs_unlocked) {
                    u64 ctl = mrs(NV2_CNTP_CTL02);
                    if (can_fire_p && (ctl & 3) == 1)
                        reg_set(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, VM_TMR_FIQ_ENA_ENA_P);
                    else
                        reg_clr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, VM_TMR_FIQ_ENA_ENA_P);
                }
                sysop("isb");
                return HV_NV2_RESUME_ADV;
            }

            /*
             * L2 CNTV_*_EL0 trap caused by our temporary CNTHCTL_EL1TVT hold
             * while PPI 18 is active/disabled in L1's GIC.
             */
            if (op0 == 3 && op1 == 3 && crn == 14 && crm == 3 &&
                !(c->cnthctl & CNTHCTL_EL1TVT)) {
                u64 val = rt < 31 ? ctx->regs[rt] : 0;
                if (op2 == 0) {
                    if (is_read) val = mrs(NV2_CNTV_TVAL02);
                    else msr(NV2_CNTV_TVAL02, val);
                } else if (op2 == 1) {
                    if (is_read) {
                        val = mrs(NV2_CNTV_CTL02);
                        if (c->l2_v_held)
                            val &= ~(u64)CNTx_CTL_IMASK;
                    } else {
                        u64 cpu = smp_id();
                        bool can_fire_v = hv_t8152_gic_ppi_enabled_pub(cpu, NV2_PPI_TIMER_V) &&
                                          !hv_t8152_gic_ppi_active_pub(cpu, NV2_PPI_TIMER_V);
                        if (!cpu_features->apple_sysregs_unlocked &&
                            (val & 3) == CNTx_CTL_ENABLE && !can_fire_v) {
                            c->l2_v_held = true;
                            val |= CNTx_CTL_IMASK;
                        } else {
                            c->l2_v_held = false;
                            reg_clr(CNTHCTL_EL2, CNTHCTL_EL1TVT);
                        }
                        msr(NV2_CNTV_CTL02, val);
                    }
                } else if (op2 == 2) {
                    if (is_read) val = mrs(NV2_CNTV_CVAL02);
                    else msr(NV2_CNTV_CVAL02, val);
                } else {
                    goto exit_to_l1;
                }
                if (is_read && rt < 31)
                    ctx->regs[rt] = val;
                sysop("isb");
                return HV_NV2_RESUME_ADV;
            }

            /* Group-3 ID registers: forward to L1 if L1 set TID3, else answer here. */
            if (is_read && op0 == 3 && op1 == 0 && crn == 0 && crm >= 1 && crm <= 7) {
                if (vhcr & HCR_TID3) {
                    hv_nv2_child_exit(c, ctx, 0, esr, false, 0);
                    return HV_NV2_RESUME_NOADV;
                }
                if (rt < 31)
                    ctx->regs[rt] = hv_nv2_idreg(crm, op2);
                return HV_NV2_RESUME_ADV;
            }

            /* Safe CCSIDR_EL1 read when L1 did not request TID2/HFGRTR_CCSIDR_EL1. */
            if (is_read && reg == SYSREG_ISS(sys_reg(3, 1, 0, 0, 0)) &&
                !(VN(c, V_HFGRTR) & HFGRTR_CCSIDR_EL1) && !(vhcr & HCR_TID2)) {
                if (rt < 31)
                    ctx->regs[rt] = hv_nv2_read_ccsidr_pub(false);
                return HV_NV2_RESUME_ADV;
            }

            /* Safe CSSELR_EL1 access when L1 did not request TID2/HFG*TR_CSSELR_EL1. */
            if (reg == SYSREG_ISS(sys_reg(3, 2, 0, 0, 0)) && !(vhcr & HCR_TID2) &&
                !(is_read ? (VN(c, V_HFGRTR) & HFGRTR_CSSELR_EL1)
                          : (VN(c, V_HFGWTR) & HFGWTR_CSSELR_EL1))) {
                if (is_read) {
                    if (rt < 31)
                        ctx->regs[rt] = hv_nv2_read_csselr_pub();
                } else {
                    hv_nv2_write_csselr_pub(rt < 31 ? ctx->regs[rt] : 0);
                }
                return HV_NV2_RESUME_ADV;
            }

            /* Per-VM cached CTR_EL0 fast path when L1 traps TID2. */
            if (is_read && reg == SYSREG_ISS(sys_reg(3, 3, 0, 0, 1)) && (vhcr & HCR_TID2)) {
                u64 ctr_val = 0;
                if (hv_nv2_ctr_lookup(VN(c, V_VTTBR), &ctr_val)) {
                    if (rt < 31)
                        ctx->regs[rt] = ctr_val;
                    return HV_NV2_RESUME_ADV;
                }
                if (rt < 31) {
                    c->ctr_pending = true;
                    c->ctr_rt = (u32)rt;
                    c->ctr_vttbr = VN(c, V_VTTBR) & ~1ULL;
                    c->ctr_elr = ctx->elr;
                }
                goto exit_to_l1;
            }

            /* Absent-PMUv3 vector-tracking FGT traps on VBAR_EL1 / SCTLR_EL1 writes. */
            if (!is_read && reg == SYSREG_ISS(sys_reg(3, 0, 12, 0, 0)) &&
                !(VN(c, V_HFGWTR) & HFGWTR_VBAR_EL1)) {
                msr(NV2_VBAR_EL12, rt < 31 ? ctx->regs[rt] : 0);
                sysop("isb");
                hv_track_t8142_undef_vector(ctx);
                return HV_NV2_RESUME_ADV;
            }
            if (!is_read && reg == SYSREG_ISS(sys_reg(3, 0, 1, 0, 0)) &&
                !(VN(c, V_HFGWTR) & HFGWTR_SCTLR_EL1) && !(vhcr & HCR_TVM)) {
                msr(NV2_SCTLR_EL12, rt < 31 ? ctx->regs[rt] : 0);
                sysop("isb");
                hv_track_t8142_undef_vector(ctx);
                return HV_NV2_RESUME_ADV;
            }

            /* Absent PMUv3 traps: keep in L0 if L1 did not ask to trap PMU. */
            if (op0 == 3 &&
                ((crn == 9 && crm >= 12 && crm <= 14) ||
                 (op1 == 3 && crn == 14 && crm >= 8 && crm <= 15)) &&
                !(c->mdcr & (MDCR_EL2_TPM | MDCR_EL2_TPMCR))) {
                return HV_NV2_NOT_HANDLED;
            }

exit_to_l1:
            /* Any other MSR/MRS trap in L2 (ICC_SGI1R, TVM, FGT, etc.) belongs to L1. */
            hv_nv2_child_exit(c, ctx, 0, esr, false, 0);
            return HV_NV2_RESUME_NOADV;
        }

        case ESR_EC_IMPDEF:
            if (ctx->afsr1 == 0x1c00000) {
                if (vhcr & HCR_TSC) {
                    /*
                     * On M1 (T8103, Firestorm/Icestorm), trapped SMC #0 arrives as
                     * Apple IMPDEF (EC=0x3f, AFSR1=0x1c00000) instead of architectural
                     * ESR_EC_SMC (EC=0x17). Synthesize architectural EC=0x17 for L1.
                     */
                    u64 l1_esr = ((u64)ESR_EC_SMC << 26) | BIT(25);
                    hv_nv2_child_exit(c, ctx, 0, l1_esr, false, 0);
                    return HV_NV2_RESUME_NOADV;
                }
                return HV_NV2_NOT_HANDLED;
            }
            if (FIELD_GET(ESR_ISS, esr) == ESR_ISS_IMPDEF_MSR &&
                (c->mdcr & (MDCR_EL2_TPM | MDCR_EL2_TPMCR))) {
                u32 op0 = FIELD_GET(ESR_ISS_MSR_OP0, ctx->afsr1);
                u32 op1 = FIELD_GET(ESR_ISS_MSR_OP1, ctx->afsr1);
                u32 crn = FIELD_GET(ESR_ISS_MSR_CRn, ctx->afsr1);
                u32 crm = FIELD_GET(ESR_ISS_MSR_CRm, ctx->afsr1);
                if (op0 == 3 &&
                    ((op1 == 3 && crn == 9 && crm >= 12 && crm <= 14) ||
                     (op1 == 3 && crn == 14 && crm >= 8 && crm <= 15) ||
                     (op1 == 0 && crn == 9 && crm == 14))) {
                    u64 l1_esr = ((u64)ESR_EC_MSR << 26) | BIT(25) | (ctx->afsr1 & 0x1ffffffULL);
                    hv_nv2_child_exit(c, ctx, 0, l1_esr, false, 0);
                    return HV_NV2_RESUME_NOADV;
                }
            }
            return HV_NV2_NOT_HANDLED;

        default:
            /* Everything else from L2 VM (FP/SVE/debug/SYS/etc.) belongs to L1. */
            hv_nv2_child_exit(c, ctx, 0, esr, false, 0);
            return HV_NV2_RESUME_NOADV;
    }
}

/* ---------------------------------------------------------------------- */
/* L1 Virtual EL2: ERET, TLBI, AT, ID regs, and EL2/EL12/EL02 sysregs */

bool hv_nv2_handle_l1_eret(struct exc_info *ctx)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || c->child)
        return false;
    hv_nv2_sync_nv1(c);

    u64 spsr = mrs(NV2_SPSR_EL12);
    u64 elr = mrs(NV2_ELR_EL12);
    u64 vhcr = VN(c, V_HCR);
    unsigned m = (unsigned)(spsr & 0x1f);

    c->n_eret++;
    if (m & 0x10) {
        printf("HV NV2[c%d]: unsupported AArch32 ERET spsr=0x%lx elr=0x%lx\n",
               smp_id(), spsr, elr);
        return false;
    }

    switch (m) {
        case 0x0: /* EL0t */
            if ((vhcr & (HCR_TGE | HCR_E2H)) == (HCR_TGE | HCR_E2H))
                break; /* L1's own VHE userspace */
            return hv_nv2_child_enter(c, ctx, spsr, elr);
        case 0x8: /* EL2t */
        case 0x9: /* EL2h */
            spsr -= 4;
            break;
        case 0x4: /* EL1t */
        case 0x5: /* EL1h */
            return hv_nv2_child_enter(c, ctx, spsr, elr);
        default:
            printf("HV NV2[c%d]: bad ERET mode 0x%x spsr=0x%lx elr=0x%lx\n",
                   smp_id(), m, spsr, elr);
            return false;
    }

    ctx->spsr = spsr;
    ctx->elr = elr;
    msr(SPSR_EL2, spsr);
    msr(ELR_EL2, elr);
    return true;
}

bool hv_nv2_handle_l1_hvc(struct exc_info *ctx)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed)
        return false;

    if (c->child) {
        /*
         * Non-VM EL1 child (e.g. bootmgfw.efi/winload.efi after dropping from
         * Virtual EL2 -> EL1) calling back up to its EL2 stub via HVC.
         */
        if (!c->vm && !(VN(c, V_HCR) & HCR_HCD)) {
            hv_nv2_child_exit(c, ctx, 0, ctx->esr, false, 0);
            return true;
        }
        return false;
    }

    /* Inject self-HVC into L1's current-EL EL2 vector. */
    u64 elr = ctx->elr;
    u64 spsr = ctx->spsr;
    u64 vspsr = (spsr & ~0xfULL) | ((spsr & 1) ? 0x9ULL : 0x8ULL);
    msr(NV2_ELR_EL12, elr);
    msr(NV2_SPSR_EL12, vspsr);
    msr(NV2_ESR_EL12, ctx->esr);
    ctx->elr = mrs(NV2_VBAR_EL12) + ((spsr & 1) ? 0x200ULL : 0x0ULL);
    ctx->spsr = hv_nv2_entry_pstate(spsr);
    msr(ELR_EL2, ctx->elr);
    msr(SPSR_EL2, ctx->spsr);
    return true;
}

#define TLBI1(crm, op2)                                                                            \
    case (crm) * 8 + (op2):                                                                        \
        __asm__ volatile("sys #0, c8, c" #crm ", #" #op2 ", %0" ::"r"(val) : "memory");            \
        return true;

static bool hv_nv2_tlbi_el1(unsigned crm, unsigned op2, u64 val)
{
    switch (crm * 8 + op2) {
        TLBI1(1, 0) TLBI1(1, 1) TLBI1(1, 2) TLBI1(1, 3) TLBI1(1, 5) TLBI1(1, 7)
        TLBI1(2, 1) TLBI1(2, 3) TLBI1(2, 5) TLBI1(2, 7)
        TLBI1(3, 0) TLBI1(3, 1) TLBI1(3, 2) TLBI1(3, 3) TLBI1(3, 5) TLBI1(3, 7)
        TLBI1(5, 1) TLBI1(5, 3) TLBI1(5, 5) TLBI1(5, 7)
        TLBI1(6, 1) TLBI1(6, 3) TLBI1(6, 5) TLBI1(6, 7)
        TLBI1(7, 0) TLBI1(7, 1) TLBI1(7, 2) TLBI1(7, 3) TLBI1(7, 5) TLBI1(7, 7)
        default:
            return false;
    }
}
#undef TLBI1

static bool hv_nv2_tlbi(struct hv_nv2_cpu *c, unsigned op1, unsigned crm, unsigned op2, u64 val)
{
    c->n_tlbi++;

    /* L1's own EL2/EL2&0 regime (*E2 forms, or EL1 VMALLE1 with L1 TGE=1). */
    bool is_e2 = (op1 == 4) && (crm == 3 || crm == 7 || crm == 1 || crm == 2 || crm == 5 || crm == 6) &&
                 (op2 == 0 || op2 == 1 || op2 == 5);
    if (is_e2) {
        bool is_range = (crm == 2 || crm == 5 || crm == 6);
        /* Map *E2 onto real EL1&0 (L1's active translation regime). */
        if (op2 == 0) {
            /* ALLE2 / ALLE2IS / ALLE2OS -> VMALLE1IS */
            __asm__ volatile("tlbi vmalle1is" ::: "memory");
        } else if (op2 == 1) {
            if (is_range && hv_nv2_has_tlbirange())
                __asm__ volatile("sys #0, c8, c2, #1, %0" ::"r"(val) : "memory"); /* rvae1is */
            else if (is_range)
                __asm__ volatile("tlbi vmalle1is" ::: "memory");
            else
                __asm__ volatile("tlbi vae1is, %0" ::"r"(val) : "memory");
        } else {
            if (is_range && hv_nv2_has_tlbirange())
                __asm__ volatile("sys #0, c8, c2, #5, %0" ::"r"(val) : "memory"); /* rvale1is */
            else if (is_range)
                __asm__ volatile("tlbi vmalle1is" ::: "memory");
            else
                __asm__ volatile("tlbi vale1is, %0" ::"r"(val) : "memory");
        }
        sysop("dsb ish");
        return true;
    }

    if (op1 == 0 && (VN(c, V_HCR) & HCR_TGE)) {
        bool ok = hv_nv2_tlbi_el1(crm, op2, val);
        sysop("dsb ish");
        return ok;
    }

    /* Stage-2 IPAS2* / RIPAS2* invalidations (op1=4, CRm=0 or CRm=4). */
    if (op1 == 4 && (crm == 0 || crm == 4)) {
        if (hv_nv2_has_fgt() && c->l1_hfgitr != HFGITR_TLBI_EL1_ALL) {
            c->l1_hfgitr = HFGITR_TLBI_EL1_ALL;
            c->hw_hfgitr = c->l1_hfgitr;
            msr(SYS_HFGITR_EL2, c->l1_hfgitr);
        }
        /*
         * Arm ARM decode (RIPAS2 range = (NUM+1) << (5*SCALE+1) granules; the OS range forms
         * CRm=4 op2=3/7 included) and an exact shadow invalidation at any size.
         */
        u64 base = 0, pages = 0;
        if (hv_shadow_s2_decode_ipa_tlbi(crm, op2, val, &base, &pages)) {
            hv_shadow_s2_inv_ipa_range(VN(c, V_VTTBR), base, pages);
            return true;
        }
        u64 l2_ipa = (val & GENMASK(35, 0)) << 12;
        hv_shadow_s2_inv_ipa_range(VN(c, V_VTTBR), l2_ipa, 1);
        return true;
    }

    /* VMALLS12E1* (op1=4, op2=6) -> flush Shadow S2 + HW TLBs for this L1 VTTBR. */
    if (op1 == 4 && op2 == 6) {
        hv_shadow_s2_inv_vm(VN(c, V_VTTBR));
        return true;
    }

    /* ALLE1* (op1=4, op2=4) -> flush all Shadow S2 roots + HW TLBs. */
    if (op1 == 4 && op2 == 4) {
        hv_shadow_s2_inv_all();
        return true;
    }

    /* EL1-form TLBI targeting L2's VMID (op1=0 with TGE=0). */
    if (op1 == 0) {
        u64 hw_vttbr = 0;
        if (hv_shadow_s2_lookup_hw_vttbr(VN(c, V_VTTBR), &hw_vttbr)) {
            u64 saved = mrs(VTTBR_EL2);
            msr(VTTBR_EL2, hw_vttbr);
            sysop("isb");
            bool ok = hv_nv2_tlbi_el1(crm, op2, val);
            sysop("dsb ish");
            msr(VTTBR_EL2, saved);
            sysop("isb");
            return ok;
        }
        /* No shadow root yet -> nothing cached for this VMID. */
        return true;
    }

    return false;
}

#define AT_OP(name) __asm__ volatile("at " name ", %0" ::"r"(va) : "memory")

static void hv_nv2_at_exec(unsigned op, u64 va)
{
    switch (op) {
        case 0: AT_OP("s1e1r"); break;
        case 1: AT_OP("s1e1w"); break;
        case 2: AT_OP("s1e0r"); break;
        case 3: AT_OP("s1e0w"); break;
        case 8: AT_OP("s1e1rp"); break;
        case 9: AT_OP("s1e1wp"); break;
        default: break;
    }
}
#undef AT_OP

static bool hv_nv2_walk_s1_sw(u64 l1_vttbr, u64 l1_vtcr, u64 sctlr, u64 tcr, u64 ttbr0, u64 ttbr1,
                              u64 mair, u64 va, bool write, bool is_el0, u64 *ipa_out,
                              u64 *attr_out, u32 *sh_out, u32 *s1_fsc_out);

static void hv_nv2_at(struct hv_nv2_cpu *c, unsigned op, bool own, u64 va)
{
    if (own) {
        hv_nv2_at_exec(op, va);
        sysop("isb");
        return;
    }

    /* Translate using L2's Stage-1 from VNCR, then software-walk L1 S2 if S12*. */
    bool want_s2 = (op >= 4 && op <= 7);
    unsigned s1_op = want_s2 ? (op - 4) : op;
    bool is_write = (s1_op & 1) != 0;
    bool is_el0 = (s1_op == 2 || s1_op == 3);

    /*
     * When L1 Stage-2 is enabled (HCR_VM=1), L2's Stage-1 page tables live in
     * L2 IPA space (which may differ from L1 IPA for non-root VMs like WSL2).
     * Walk L2 Stage-1 in software through L1 Stage-2 so AT works identically
     * for both identity-mapped and remapped L2 VMs even when Shadow S2 is empty.
     */
    if (VN(c, V_HCR) & HCR_VM) {
        u64 l2_ipa = 0, attr = 0;
        u32 sh = 0, s1_fsc = 0x04;
        if (!hv_nv2_walk_s1_sw(VN(c, V_VTTBR), VN(c, V_VTCR), VN(c, V_SCTLR), VN(c, V_TCR),
                               VN(c, V_TTBR0), VN(c, V_TTBR1), VN(c, V_MAIR), va, is_write, is_el0,
                               &l2_ipa, &attr, &sh, &s1_fsc)) {
            msr(PAR_EL1, 1ULL | (((u64)(s1_fsc & 0x3f)) << 1));
            return;
        }
        u64 par;
        if (want_s2) {
            par = hv_shadow_s2_walk_for_at(VN(c, V_VTTBR), VN(c, V_VTCR), l2_ipa, is_write);
            if (!(par & 1ULL) && ((par >> 56) == 0xffULL)) {
                par = (par & ~GENMASK(63, 56)) | (attr << 56);
            }
        } else {
            par = (attr << 56) | (((u64)sh) << 7) | (l2_ipa & GENMASK(47, 12));
        }
        msr(PAR_EL1, par);
        return;
    }

    u64 sctlr = mrs(NV2_SCTLR_EL12), tcr = mrs(NV2_TCR_EL12);
    u64 t0 = mrs(NV2_TTBR0_EL12), t1 = mrs(NV2_TTBR1_EL12), mair = mrs(NV2_MAIR_EL12);

    msr(NV2_SCTLR_EL12, 0);
    sysop("isb");
    msr(NV2_TCR_EL12, VN(c, V_TCR));
    msr(NV2_TTBR0_EL12, VN(c, V_TTBR0));
    msr(NV2_TTBR1_EL12, VN(c, V_TTBR1));
    msr(NV2_MAIR_EL12, VN(c, V_MAIR));
    msr(NV2_SCTLR_EL12, VN(c, V_SCTLR));
    sysop("isb");

    hv_nv2_at_exec(s1_op, va);
    sysop("isb");
    u64 par = mrs(PAR_EL1);

    msr(NV2_SCTLR_EL12, 0);
    sysop("isb");
    msr(NV2_TCR_EL12, tcr);
    msr(NV2_TTBR0_EL12, t0);
    msr(NV2_TTBR1_EL12, t1);
    msr(NV2_MAIR_EL12, mair);
    msr(NV2_SCTLR_EL12, sctlr);
    sysop("isb");

    msr(PAR_EL1, par);
}

#define IDR(crm, op2)                                                                              \
    case (crm) * 8 + (op2):                                                                        \
        return mrs(sys_reg(3, 0, 0, crm, op2));

static u64 hv_nv2_idreg_hw(unsigned crm, unsigned op2)
{
    switch (crm * 8 + op2) {
        IDR(1, 0) IDR(1, 1) IDR(1, 2) IDR(1, 3) IDR(1, 4) IDR(1, 5) IDR(1, 6) IDR(1, 7)
        IDR(2, 0) IDR(2, 1) IDR(2, 2) IDR(2, 3) IDR(2, 4) IDR(2, 5) IDR(2, 6) IDR(2, 7)
        IDR(3, 0) IDR(3, 1) IDR(3, 2) IDR(3, 3) IDR(3, 4) IDR(3, 5) IDR(3, 6) IDR(3, 7)
        IDR(4, 0) IDR(4, 1) IDR(4, 2) IDR(4, 3) IDR(4, 4) IDR(4, 5) IDR(4, 6) IDR(4, 7)
        IDR(5, 0) IDR(5, 1) IDR(5, 2) IDR(5, 3) IDR(5, 4) IDR(5, 5) IDR(5, 6) IDR(5, 7)
        IDR(6, 0) IDR(6, 1) IDR(6, 2) IDR(6, 3) IDR(6, 4) IDR(6, 5) IDR(6, 6) IDR(6, 7)
        IDR(7, 0) IDR(7, 1) IDR(7, 2) IDR(7, 3) IDR(7, 4) IDR(7, 5) IDR(7, 6) IDR(7, 7)
        default:
            return 0;
    }
}
#undef IDR

static bool hv_nv2_walk_s1_sw(u64 l1_vttbr, u64 l1_vtcr, u64 sctlr, u64 tcr, u64 ttbr0, u64 ttbr1,
                              u64 mair, u64 va, bool write, bool is_el0, u64 *ipa_out,
                              u64 *attr_out, u32 *sh_out, u32 *s1_fsc_out)
{
    if (!(sctlr & SCTLR_M)) {
        if (ipa_out)
            *ipa_out = va;
        if (attr_out)
            *attr_out = 0x00ULL; /* Device-nGnRnE when Stage-1 MMU is off */
        if (sh_out)
            *sh_out = 0;
        return true;
    }

    bool upper = (va & BIT(55)) != 0;
    u32 tsz, page_shift, stride;
    u64 ttbr;

    if (upper) {
        if (tcr & BIT(23)) {
            if (s1_fsc_out)
                *s1_fsc_out = 0x04;
            return false;
        }
        tsz = (u32)((tcr >> 16) & 0x3f);
        u32 tg1 = (u32)((tcr >> 30) & 3);
        if (tg1 == 2) { page_shift = 12; stride = 9; }
        else if (tg1 == 1) { page_shift = 14; stride = 11; }
        else if (tg1 == 3) { page_shift = 16; stride = 13; }
        else {
            if (s1_fsc_out)
                *s1_fsc_out = 0x04;
            return false;
        }
        ttbr = ttbr1;
    } else {
        if (tcr & BIT(7)) {
            if (s1_fsc_out)
                *s1_fsc_out = 0x04;
            return false;
        }
        tsz = (u32)(tcr & 0x3f);
        u32 tg0 = (u32)((tcr >> 14) & 3);
        if (tg0 == 0) { page_shift = 12; stride = 9; }
        else if (tg0 == 2) { page_shift = 14; stride = 11; }
        else if (tg0 == 1) { page_shift = 16; stride = 13; }
        else {
            if (s1_fsc_out)
                *s1_fsc_out = 0x04;
            return false;
        }
        ttbr = ttbr0;
    }

    if (tsz < 16 || tsz > 39) {
        if (s1_fsc_out)
            *s1_fsc_out = 0x04;
        return false;
    }
    u32 va_bits = 64 - tsz;
    if (va_bits <= page_shift) {
        if (s1_fsc_out)
            *s1_fsc_out = 0x04;
        return false;
    }
    if (va_bits < 56) {
        u64 top_mask = GENMASK(55, va_bits);
        if ((va & top_mask) != (upper ? top_mask : 0ULL)) {
            if (s1_fsc_out)
                *s1_fsc_out = 0x04;
            return false;
        }
    }

    int levels = (int)((va_bits - page_shift + stride - 1) / stride);
    int start_level = 4 - levels;
    if (start_level < 0 || start_level > 3) {
        if (s1_fsc_out)
            *s1_fsc_out = 0x04;
        return false;
    }

    u32 top_bits = va_bits - (page_shift + (u32)(3 - start_level) * stride);
    u64 table_ipa = ttbr & GENMASK(47, 1);
    table_ipa &= ~((1ULL << (top_bits + 3)) - 1ULL);
    bool apt_no_el0 = false;
    bool apt_ro = false;

    for (int level = start_level; level <= 3; level++) {
        u32 shift = page_shift + (u32)(3 - level) * stride;
        u64 idx = (va >> shift) & MASK(level == start_level ? top_bits : stride);
        u64 ent_ipa = table_ipa + idx * sizeof(u64);
        u64 ent_pa = 0;
        if (!hv_shadow_s2_translate_ipa(l1_vttbr, l1_vtcr, ent_ipa, false, &ent_pa) ||
            !hv_pt_is_ram(ent_pa)) {
            if (s1_fsc_out)
                *s1_fsc_out = (u32)(0x04 + level);
            return false;
        }

        u64 desc = *(const volatile u64 *)ent_pa;
        if (!(desc & 1ULL)) {
            if (s1_fsc_out)
                *s1_fsc_out = (u32)(0x04 + level);
            return false;
        }
        if (level < 3 && (desc & 2ULL)) {
            u32 apt = (u32)((desc >> 61) & 3);
            if (apt & 1)
                apt_no_el0 = true;
            if (apt & 2)
                apt_ro = true;
            table_ipa = desc & GENMASK(47, page_shift);
            continue;
        }
        if (level == 3 && !(desc & 2ULL)) {
            if (s1_fsc_out)
                *s1_fsc_out = 0x07;
            return false;
        }

        u32 ap = (u32)((desc >> 6) & 3);
        bool ro = apt_ro || ((ap & 2) != 0);
        bool el0_ok = !apt_no_el0 && ((ap & 1) != 0);
        if ((is_el0 && !el0_ok) || (write && ro)) {
            if (s1_fsc_out)
                *s1_fsc_out = (u32)(0x0c + level);
            return false;
        }

        u64 block_size = 1ULL << shift;
        if (ipa_out)
            *ipa_out = (desc & GENMASK(47, shift)) | (va & (block_size - 1ULL));
        if (attr_out) {
            u32 attr_idx = (u32)((desc >> 2) & 7);
            *attr_out = (mair >> (attr_idx * 8)) & 0xffULL;
        }
        if (sh_out)
            *sh_out = (u32)((desc >> 8) & 3);
        return true;
    }
    if (s1_fsc_out)
        *s1_fsc_out = 0x07;
    return false;
}

static bool hv_nv2_translate_l2_va_to_ipa(struct hv_nv2_cpu *c, u64 va, u64 *ipa_out)
{
    /* Fast path: hardware AT S1E1R (Stage-1 only, returns L2 IPA directly). */
    u64 par = 0;
    u64 fast_ipa = hv_translate_el(va, true, false, 1, &par);
    if (!(par & PAR_F)) {
        *ipa_out = fast_ipa;
        return true;
    }
    return hv_nv2_walk_s1_sw(VN(c, V_VTTBR), VN(c, V_VTCR), mrs(NV2_SCTLR_EL12), mrs(NV2_TCR_EL12),
                             mrs(NV2_TTBR0_EL12), mrs(NV2_TTBR1_EL12), mrs(NV2_MAIR_EL12), va,
                             false, false, ipa_out, NULL, NULL, NULL);
}

bool hv_nv2_translate_l2_va_sw(u64 va, bool s1_only, bool write, int el, u64 *out)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child || !c->vm)
        return false;
    u64 l2_ipa = 0;
    if (!hv_nv2_walk_s1_sw(VN(c, V_VTTBR), VN(c, V_VTCR), mrs(NV2_SCTLR_EL12), mrs(NV2_TCR_EL12),
                           mrs(NV2_TTBR0_EL12), mrs(NV2_TTBR1_EL12), mrs(NV2_MAIR_EL12), va, write,
                           el == 0, &l2_ipa, NULL, NULL, NULL))
        return false;
    if (s1_only) {
        if (out)
            *out = l2_ipa;
        return true;
    }
    return hv_shadow_s2_translate_ipa(VN(c, V_VTTBR), VN(c, V_VTCR), l2_ipa, write, out);
}

u64 hv_nv2_translate_l2_va(u64 va, bool write)
{
    u64 pa = 0;
    return hv_nv2_translate_l2_va_sw(va, false, write, 1, &pa) ? pa : 0;
}

u64 hv_nv2_translate_l2_insn_sw(u64 va, bool is_el0)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || !c->child || !c->vm)
        return 0;

    u64 vttbr = VN(c, V_VTTBR);
    u64 vtcr = VN(c, V_VTCR);
    u64 sctlr = mrs(NV2_SCTLR_EL12);
    u64 tcr = mrs(NV2_TCR_EL12);
    u64 ttbr0 = mrs(NV2_TTBR0_EL12);
    u64 ttbr1 = mrs(NV2_TTBR1_EL12);
    u64 mair = mrs(NV2_MAIR_EL12);

    /*
     * Instruction-fetch translation for an instruction the CPU just executed:
     * permit Execute-Only Stage-2 mappings (is_exec=true) and retry briefly
     * in case another core is mid-BBM on a Stage-1 or Stage-2 entry.
     */
    for (u32 tries = 0; tries < 64; tries++) {
        u64 l2_ipa = 0;
        if (hv_nv2_walk_s1_sw(vttbr, vtcr, sctlr, tcr, ttbr0, ttbr1, mair, va, false, is_el0,
                              &l2_ipa, NULL, NULL, NULL) ||
            (is_el0 && hv_nv2_walk_s1_sw(vttbr, vtcr, sctlr, tcr, ttbr0, ttbr1, mair, va, false,
                                         false, &l2_ipa, NULL, NULL, NULL))) {
            u64 pa = 0;
            if (hv_shadow_s2_translate_ipa_ex(vttbr, vtcr, l2_ipa, false, true, is_el0, &pa) ||
                hv_shadow_s2_translate_ipa_ex(vttbr, vtcr, l2_ipa, false, false, false, &pa))
                return pa;
        }
        sysop("dsb ish");
        __asm__ volatile("yield" ::: "memory");
    }
    return 0;
}

u64 hv_nv2_read_csselr_pub(void)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    return c->vcsselr_valid ? c->vcsselr : mrs(CSSELR_EL1);
}

void hv_nv2_write_csselr_pub(u64 val)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    u64 clidr = mrs(CLIDR_EL1);
    unsigned lvl = (unsigned)((val >> 1) & 7ULL);
    bool ind = (val & 1ULL) != 0;
    unsigned ctype = (lvl < 7) ? (unsigned)((clidr >> (lvl * 3)) & 7ULL) : 0;
    u64 hw_val = val;

    if (ctype == 4 && ind)
        hw_val = val & ~1ULL;
    else if (ctype == 0 || (ctype == 1 && !ind) || (ctype == 2 && ind))
        hw_val = 0;

    c->vcsselr = val;
    c->vcsselr_valid = true;
    msr(CSSELR_EL1, hw_val);
    sysop("isb");
}

u64 hv_nv2_read_ccsidr_pub(bool faulted)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    u64 csselr = c->vcsselr_valid ? c->vcsselr : mrs(CSSELR_EL1);
    u64 clidr = mrs(CLIDR_EL1);
    unsigned lvl = (unsigned)((csselr >> 1) & 7ULL);
    bool ind = (csselr & 1ULL) != 0;
    unsigned ctype = (lvl < 7) ? (unsigned)((clidr >> (lvl * 3)) & 7ULL) : 0;

    /*
     * Apple Silicon (M3/M5) faults to CurrentEL with EC=0x18 if CCSIDR_EL1 is
     * read with CSSELR_EL1 selecting an unimplemented cache (e.g., L2 I-cache
     * on a unified L2, which Windows Hyper-V probes unconditionally). Return
     * the unified cache's CCSIDR_EL1 for InD=1 on unified levels, or 0 otherwise.
     */
    if (ctype == 0 || (ctype == 1 && !ind) || (ctype == 2 && ind))
        return 0;
    if (ctype == 4 && ind) {
        u64 saved = mrs(CSSELR_EL1);
        u64 want = csselr & ~1ULL;
        if (saved != want) {
            msr(CSSELR_EL1, want);
            sysop("isb");
        }
        u64 v = mrs(CCSIDR_EL1);
        if (saved != want) {
            msr(CSSELR_EL1, saved);
            sysop("isb");
        }
        return v;
    }
    if (faulted)
        return 0;
    return mrs(CCSIDR_EL1);
}

u64 hv_nv2_idreg(unsigned crm, unsigned op2)
{
    /* AArch32 ID registers (CRm 1..3): zero on AArch64-only cores. */
    if (crm <= 3)
        return 0;

    u64 v = hv_nv2_idreg_hw(crm, op2);

    if (crm == 4 && op2 == 0) {
        /*
         * ID_AA64PFR0_EL1: advertise GICv3 sysreg CPU interface and AArch64 EL3
         * (PSCI SMC monitor; required by Windows hvloader.dll), clear MPAM.
         * Clamp RASv2 (>1) to 1 for NV2 guests.
         */
        v |= (1ULL << 24);
        if (!((v >> 12) & 0xfULL))
            v |= (1ULL << 12);
        v &= ~(0xfULL << 40);
        if (((v >> 28) & 0xfULL) > 1ULL)
            v = (v & ~(0xfULL << 28)) | (1ULL << 28);
    } else if (crm == 4 && op2 == 1) {
        /* ID_AA64PFR1_EL1: hide MTE/MTEX/PFAR (not virtualized in NV2). */
        v &= ~(GENMASK(11, 8) | GENMASK(43, 40) | GENMASK(55, 52) | GENMASK(63, 60));
    } else if (crm == 4 && op2 == 2) {
        /* ID_AA64PFR2_EL1: hide MTE_PERM/MTE_FAR/FPMR (not virtualized in NV2). */
        v = 0;
    } else if (crm == 5 && op2 == 0) {
        /*
         * ID_AA64DFR0_EL1: advertise minimal PMUv3 (required by Windows
         * hvloader.dll; backed by Aura's software PMUv3 emulator with N=2
         * counters), clear SPE, clamp DebugVer > 0xa (v8.8).
         */
        v = (v & ~GENMASK(11, 8)) | (1ULL << 8);
        v &= ~(0xfULL << 32);
        if ((v & 0xfULL) > 0xaULL)
            v = (v & ~0xfULL) | 0xaULL;
    } else if (crm == 6 && op2 == 1) {
        /*
         * ID_AA64ISAR1_EL1: hide Pointer Authentication (APA/API/GPA/GPI) in
         * nested EL2. Hyper-V leaves V_HCR.{API,APK}=0 on Apple IMPDEF PAC
         * (API!=0, APA=0) and Apple M5's locked PAC diversifiers are not
         * accessible across cold S4 resumes; hiding PAC keeps L1 and L2 in
         * sync while preserving Hyper-V, VBS and HVCI.
         */
        v &= ~(GENMASK(11, 4) | GENMASK(31, 24));
    } else if (crm == 6 && op2 == 2) {
        /* ID_AA64ISAR2_EL1: hide QARMA3/PAC_frac/ConstPACField. */
        v &= ~(GENMASK(15, 8) | GENMASK(27, 24) | GENMASK(63, 60));
    } else if (crm == 6 && op2 == 3) {
        /* ID_AA64ISAR3_EL1: hide FEAT_PAuth_LR (PACM). */
        v &= ~GENMASK(15, 12);
    } else if (crm == 7 && op2 == 0) {
        /* ID_AA64MMFR0_EL1: clamp FGT2 (>1) to FGT (1) since NV2 virtualizes FGT1 only. */
        if (((v >> 56) & 0xfULL) > 1ULL)
            v = (v & ~(0xfULL << 56)) | (1ULL << 56);
    } else if (crm == 7 && op2 == 2) {
        /* ID_AA64MMFR2_EL1: hide FEAT_NV/NV2 from L1 (no L3 nested-nested). */
        v &= ~(0xfULL << 24);
    } else if (crm == 7 && op2 == 3) {
        /* ID_AA64MMFR3_EL1: hide TCR2/SCTLR2/AIE/ANERR/ADERR (not virtualized in NV2). */
        v = 0;
    } else if (crm == 7 && op2 == 4) {
        /* ID_AA64MMFR4_EL1: clear NV_frac (no L3), allow both E2H=0 & E2H=1. */
        v &= ~(GENMASK(27, 24) | GENMASK(23, 20));
    }
    return v;
}

static u64 hv_nv2_tval(struct hv_nv2_cpu *c, bool virt, bool read, u64 value)
{
    u64 now = hv_host_counter() - (virt ? VN(c, V_CNTVOFF) : 0);
    u64 *cval = &c->vncr[(virt ? V_CNTV_CVAL : V_CNTP_CVAL) / 8];
    if (read)
        return (u32)(*cval - now);
    *cval = now + (s64)(s32)value;
    return 0;
}

#define KEY(op0, op1, crn, crm, op2)                                                               \
    (((u64)(op0) << 20) | ((u64)(op2) << 17) | ((u64)(op1) << 14) | ((u64)(crn) << 10) |           \
     ((u64)(crm) << 1))

bool hv_nv2_handle_l1_sysreg(struct exc_info *ctx, u64 esr)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || c->child)
        return false;
    hv_nv2_sync_nv1(c);

    u64 key = esr & ESR_ISS & ~(ESR_ISS_MSR_Rt | ESR_ISS_MSR_DIR);
    unsigned rt = (unsigned)((esr >> 5) & 31);
    bool read = (esr & 1) != 0;
    u64 value = rt == 31 ? 0 : ctx->regs[rt];
    unsigned op0 = (unsigned)((esr >> 20) & 3);
    unsigned op1 = (unsigned)((esr >> 14) & 7);
    unsigned crn = (unsigned)((esr >> 10) & 15);
    unsigned crm = (unsigned)((esr >> 1) & 15);
    unsigned op2 = (unsigned)((esr >> 17) & 7);
    u64 *slot = NULL;
    bool e2h = (VN(c, V_HCR) & HCR_E2H) != 0;

    if (op0 == 1) {
        if (read)
            return false;
        if (crn == 8 || crn == 9) {
            if (!hv_nv2_tlbi(c, op1, crm, op2, value))
                return false;
            c->n_sysreg++;
            sysop("isb");
            return true;
        }
        if (crn == 7 && (crm == 8 || crm == 9)) {
            bool tge = (VN(c, V_HCR) & HCR_TGE) != 0;
            if (op1 == 0 && crm == 8 && op2 <= 3)
                hv_nv2_at(c, op2, tge, value);
            else if (op1 == 0 && crm == 9 && op2 <= 1)
                hv_nv2_at(c, 8 + op2, tge, value);
            else if (op1 == 4 && crm == 8 && op2 <= 1)
                hv_nv2_at(c, op2, true, value);
            else if (op1 == 4 && crm == 8 && op2 >= 4)
                hv_nv2_at(c, op2, false, value);
            else
                return false;
            c->n_sysreg++;
            sysop("isb");
            return true;
        }
        return false;
    }

    if (read && key == KEY(3, 1, 0, 0, 0)) { /* CCSIDR_EL1 */
        value = hv_nv2_read_ccsidr_pub(false);
        goto done;
    }
    if (key == KEY(3, 2, 0, 0, 0)) { /* CSSELR_EL1 */
        if (read)
            value = hv_nv2_read_csselr_pub();
        else
            hv_nv2_write_csselr_pub(value);
        goto done;
    }

    if (op0 == 3 && op1 == 0 && crn == 0 && crm >= 1 && crm <= 7) {
        if (!read)
            return false;
        value = hv_nv2_idreg(crm, op2);
        goto done;
    }

    /* Under non-VHE (HCR_NV1=1), CNTKCTL_EL1 traps because it is not VNCR-mapped. */
    if (!e2h && key == KEY(3, 0, 14, 1, 0)) {
        slot = &c->cntkctl12;
        goto do_slot;
    }

    /*
     * HFGWTR_VBAR_EL1 / HFGWTR_SCTLR_EL1 traps (on absent-PMUv3 cores) fire
     * before HCR_NV1 VNCR redirection: redirect to VNCR under non-VHE or apply
     * directly and arm the absent-PMUv3 vector trampoline immediately under VHE.
     */
    if (!read && key == KEY(3, 0, 12, 0, 0)) { /* VBAR_EL1 */
        if (e2h) {
            msr(NV2_VBAR_EL12, value);
            sysop("isb");
            hv_track_t8142_undef_vector(ctx);
        } else {
            VN(c, V_VBAR) = value;
        }
        goto done;
    }
    if (!read && key == KEY(3, 0, 1, 0, 0)) { /* SCTLR_EL1 */
        if (e2h) {
            msr(NV2_SCTLR_EL12, value);
            sysop("isb");
            hv_track_t8142_undef_vector(ctx);
        } else {
            VN(c, V_SCTLR) = value;
        }
        goto done;
    }

    /* Only claim EL2 (op1=4) and EL12/EL02 (op1=5) system registers here. */
    if (op0 != 3 || (op1 != 4 && op1 != 5))
        return false;

    switch (key) {
        /* EL2 regime registers -> hardware EL12 registers */
        case KEY(3, 4, 1, 0, 0): /* SCTLR_EL2 */
            if (read) {
                value = mrs(NV2_SCTLR_EL12);
            } else {
                msr(NV2_SCTLR_EL12, value);
                if (!hv_nv2_has_hw_nv2() && (value & SCTLR_M)) {
                    sysop("isb");
                    hv_sw_vel2_note_vbar(mrs(NV2_VBAR_EL12));
                }
            }
            break;

        case KEY(3, 4, 1, 1, 2): /* CPTR_EL2 */
            if (!e2h) {
                if (read) {
                    value = c->vcptr_nonvhe;
                } else {
                    c->vcptr_nonvhe = value;
                    u64 cpacr = mrs(NV2_CPACR_EL12) & ~CPTR_E2H_FPEN;
                    if (!(value & BIT(10))) /* TFP == 0 -> FP enabled */
                        cpacr |= CPTR_E2H_FPEN;
                    msr(NV2_CPACR_EL12, cpacr);
                }
            } else {
                if (read) value = mrs(NV2_CPACR_EL12);
                else msr(NV2_CPACR_EL12, value);
            }
            break;

        case KEY(3, 4, 2, 0, 0): /* TTBR0_EL2 */
            if (read) value = mrs(NV2_TTBR0_EL12);
            else msr(NV2_TTBR0_EL12, value);
            break;

        case KEY(3, 4, 2, 0, 1): /* TTBR1_EL2 */
            if (read) value = mrs(NV2_TTBR1_EL12);
            else msr(NV2_TTBR1_EL12, value);
            break;

        case KEY(3, 4, 2, 0, 2): /* TCR_EL2 */
            if (!e2h) {
                if (read) {
                    value = c->vtcr_nonvhe;
                } else {
                    c->vtcr_nonvhe = value;
                    /*
                     * Translate non-VHE TCR_EL2 (PS in [18:16], TBI in [20],
                     * HA/HD in [22:21], single TTBR0) to hardware TCR_EL1
                     * (IPS in [34:32], TBI0 in [37], HA/HD in [40:39],
                     * EPD1=1, TG1=4KB).
                     */
                    u64 ps = (value >> 16) & 7ULL;
                    u64 tcr1 = (value & GENMASK(15, 0)) |
                               (ps << 32) | BIT(23) | (2ULL << 30) |
                               ((value & BIT(20)) ? BIT(37) : 0) |
                               ((value & BIT(21)) ? BIT(39) : 0) |
                               ((value & BIT(22)) ? BIT(40) : 0);
                    msr(NV2_TCR_EL12, tcr1);
                }
            } else {
                if (read) value = mrs(NV2_TCR_EL12);
                else msr(NV2_TCR_EL12, value);
            }
            break;

        case KEY(3, 4, 4, 0, 0): /* SPSR_EL2 */
            if (read) value = mrs(NV2_SPSR_EL12);
            else msr(NV2_SPSR_EL12, value);
            break;

        case KEY(3, 4, 4, 0, 1): /* ELR_EL2 */
            if (read) value = mrs(NV2_ELR_EL12);
            else msr(NV2_ELR_EL12, value);
            break;

        case KEY(3, 4, 5, 1, 0): /* AFSR0_EL2 */
            if (read) value = mrs(NV2_AFSR0_EL12);
            else msr(NV2_AFSR0_EL12, value);
            break;

        case KEY(3, 4, 5, 1, 1): /* AFSR1_EL2 */
            if (read) value = mrs(NV2_AFSR1_EL12);
            else msr(NV2_AFSR1_EL12, value);
            break;

        case KEY(3, 4, 5, 2, 0): /* ESR_EL2 */
            if (read) value = mrs(NV2_ESR_EL12);
            else msr(NV2_ESR_EL12, value);
            break;

        case KEY(3, 4, 6, 0, 0): /* FAR_EL2 */
            if (read) value = mrs(NV2_FAR_EL12);
            else msr(NV2_FAR_EL12, value);
            break;

        case KEY(3, 4, 10, 2, 0): /* MAIR_EL2 */
            if (read) value = mrs(NV2_MAIR_EL12);
            else msr(NV2_MAIR_EL12, value);
            break;

        case KEY(3, 4, 10, 3, 0): /* AMAIR_EL2 */
            if (read) value = mrs(NV2_AMAIR_EL12);
            else msr(NV2_AMAIR_EL12, value);
            break;

        case KEY(3, 4, 12, 0, 0): /* VBAR_EL2 */
            if (read) {
                value = mrs(NV2_VBAR_EL12);
            } else {
                msr(NV2_VBAR_EL12, value);
                sysop("isb");
                hv_track_t8142_undef_vector(ctx);
                if (!hv_nv2_has_hw_nv2())
                    hv_sw_vel2_note_vbar(value);
            }
            break;

        case KEY(3, 4, 13, 0, 1): /* CONTEXTIDR_EL2 */
            if (read) value = mrs(NV2_CTXIDR_EL12);
            else msr(NV2_CTXIDR_EL12, value);
            break;

        /* L1 EL2 hypervisor timers (CNTHP_EL2 / CNTHV_EL2) -> hardware EL02 timers */
        case KEY(3, 4, 14, 2, 0): /* CNTHP_TVAL_EL2 */
            if (read) {
                value = mrs(NV2_CNTP_TVAL02);
            } else {
                msr(NV2_CNTP_TVAL02, value);
                hv_t8152_gic_timer_guest_write_pub(true, false);
            }
            break;
        case KEY(3, 4, 14, 2, 1): /* CNTHP_CTL_EL2 */
            if (read) {
                value = hv_t8152_gic_timer_guest_read_pub(true, true, mrs(NV2_CNTP_CTL02));
            } else {
                msr(NV2_CNTP_CTL02, value);
                hv_t8152_gic_timer_guest_write_pub(true, true);
            }
            break;
        case KEY(3, 4, 14, 2, 2): /* CNTHP_CVAL_EL2 */
            if (read) {
                value = mrs(NV2_CNTP_CVAL02);
            } else {
                msr(NV2_CNTP_CVAL02, value);
                hv_t8152_gic_timer_guest_write_pub(true, false);
            }
            break;
        case KEY(3, 4, 14, 3, 0): /* CNTHV_TVAL_EL2 */
            if (read) {
                value = mrs(NV2_CNTV_TVAL02);
            } else {
                msr(NV2_CNTV_TVAL02, value);
                hv_t8152_gic_timer_guest_write_pub(false, false);
            }
            break;
        case KEY(3, 4, 14, 3, 1): /* CNTHV_CTL_EL2 */
            if (read) {
                value = hv_t8152_gic_timer_guest_read_pub(false, true, mrs(NV2_CNTV_CTL02));
            } else {
                msr(NV2_CNTV_CTL02, value);
                hv_t8152_gic_timer_guest_write_pub(false, true);
            }
            break;
        case KEY(3, 4, 14, 3, 2): /* CNTHV_CVAL_EL2 */
            if (read) {
                value = mrs(NV2_CNTV_CVAL02);
            } else {
                msr(NV2_CNTV_CVAL02, value);
                hv_t8152_gic_timer_guest_write_pub(false, false);
            }
            break;

        case KEY(3, 4, 14, 1, 0): { /* CNTHCTL_EL2 */
            const u64 shared = BIT(17) | GENMASK(9, 0);
            if (read) {
                value = (c->cnthctl & ~shared) | (mrs(NV2_CNTKCTL_EL12) & shared);
            } else {
                c->cnthctl = value;
                hv_refresh_cntpct_fastpath_cpu();
                if (e2h)
                    msr(NV2_CNTKCTL_EL12, value & shared);
            }
            break;
        }

        /* Trapped EL12/EL02 child views */
        case KEY(3, 5, 14, 1, 0): /* CNTKCTL_EL12 */
            slot = &c->cntkctl12;
            break;
        case KEY(3, 5, 14, 2, 0): /* CNTP_TVAL_EL02 */
            value = hv_nv2_tval(c, false, read, value);
            if (!read) {
                hv_nv2_l1_gic_refresh();
                hv_gic_cpuif_sync_vi();
            }
            break;
        case KEY(3, 5, 14, 2, 1): /* CNTP_CTL_EL02 */
            if (read) {
                u64 ctl = VN(c, V_CNTP_CTL) & 3ULL;
                if ((ctl & CNTx_CTL_ENABLE) && hv_host_counter() >= VN(c, V_CNTP_CVAL))
                    ctl |= CNTx_CTL_ISTATUS;
                VN(c, V_CNTP_CTL) = ctl;
                value = ctl;
            } else {
                VN(c, V_CNTP_CTL) = value & 3ULL;
                hv_nv2_l1_gic_refresh();
                hv_gic_cpuif_sync_vi();
            }
            break;
        case KEY(3, 5, 14, 2, 2): /* CNTP_CVAL_EL02 */
            if (read) {
                value = VN(c, V_CNTP_CVAL);
            } else {
                VN(c, V_CNTP_CVAL) = value;
                hv_nv2_l1_gic_refresh();
                hv_gic_cpuif_sync_vi();
            }
            break;
        case KEY(3, 5, 14, 3, 0): /* CNTV_TVAL_EL02 */
            value = hv_nv2_tval(c, true, read, value);
            if (!read) {
                hv_nv2_l1_gic_refresh();
                hv_gic_cpuif_sync_vi();
            }
            break;
        case KEY(3, 5, 14, 3, 1): /* CNTV_CTL_EL02 */
            if (read) {
                u64 ctl = VN(c, V_CNTV_CTL) & 3ULL;
                if ((ctl & CNTx_CTL_ENABLE) &&
                    (hv_host_counter() - VN(c, V_CNTVOFF)) >= VN(c, V_CNTV_CVAL))
                    ctl |= CNTx_CTL_ISTATUS;
                VN(c, V_CNTV_CTL) = ctl;
                value = ctl;
            } else {
                VN(c, V_CNTV_CTL) = value & 3ULL;
                hv_nv2_l1_gic_refresh();
                hv_gic_cpuif_sync_vi();
            }
            break;
        case KEY(3, 5, 14, 3, 2): /* CNTV_CVAL_EL02 */
            if (read) {
                value = VN(c, V_CNTV_CVAL);
            } else {
                VN(c, V_CNTV_CVAL) = value;
                hv_nv2_l1_gic_refresh();
                hv_gic_cpuif_sync_vi();
            }
            break;

        /* VNCR-backed EL2 / EL12 registers (accessed via HVC #0x5631 in sw-vEL2) */
        case KEY(3, 4, 1, 1, 0): /* HCR_EL2 */
            if (read) {
                value = VN(c, V_HCR);
            } else {
                u64 old_hcr = VN(c, V_HCR);
                VN(c, V_HCR) = value;
                if (((old_hcr ^ value) & HCR_E2H) && !hv_nv2_has_hw_nv2())
                    hv_sw_vel2_set_cpu_e2h(smp_id(), (value & HCR_E2H) != 0);
            }
            break;
        case KEY(3, 4, 0, 0, 0): slot = &VN(c, V_VPIDR); break;     /* VPIDR_EL2 */
        case KEY(3, 4, 0, 0, 5): slot = &VN(c, V_VMPIDR); break;    /* VMPIDR_EL2 */
        case KEY(3, 4, 1, 1, 3): slot = &VN(c, V_HSTR); break;      /* HSTR_EL2 */
        case KEY(3, 4, 1, 1, 4): slot = &VN(c, V_HFGRTR); break;    /* HFGRTR_EL2 */
        case KEY(3, 4, 1, 1, 5): slot = &VN(c, V_HFGWTR); break;    /* HFGWTR_EL2 */
        case KEY(3, 4, 1, 1, 6): slot = &VN(c, V_HFGITR); break;    /* HFGITR_EL2 */
        case KEY(3, 4, 1, 2, 2): slot = &VN(c, V_HCRX); break;      /* HCRX_EL2 */
        case KEY(3, 4, 2, 1, 0): slot = &VN(c, V_VTTBR); break;     /* VTTBR_EL2 */
        case KEY(3, 4, 2, 1, 2): slot = &VN(c, V_VTCR); break;      /* VTCR_EL2 */
        case KEY(3, 4, 2, 2, 0): slot = &VN(c, V_VNCR); break;      /* VNCR_EL2 */
        case KEY(3, 4, 3, 1, 4): slot = &VN(c, V_HDFGRTR); break;   /* HDFGRTR_EL2 */
        case KEY(3, 4, 3, 1, 5): slot = &VN(c, V_HDFGWTR); break;   /* HDFGWTR_EL2 */
        case KEY(3, 4, 4, 1, 0): slot = &VN(c, V_SP_EL1); break;    /* SP_EL1 */
        case KEY(3, 4, 13, 0, 2): slot = &VN(c, V_TPIDR); break;    /* TPIDR_EL2 */
        case KEY(3, 4, 14, 0, 3): /* CNTVOFF_EL2 */
            if (read) {
                value = VN(c, V_CNTVOFF);
            } else {
                VN(c, V_CNTVOFF) = value;
                hv_nv2_l1_gic_refresh();
                hv_gic_cpuif_sync_vi();
            }
            break;
        case KEY(3, 4, 12, 8, 0): slot = &VN(c, V_ICH_AP0R0); break; /* ICH_AP0R0_EL2 */
        case KEY(3, 4, 12, 9, 0): slot = &VN(c, V_ICH_AP1R0); break; /* ICH_AP1R0_EL2 */
        case KEY(3, 4, 12, 11, 0): /* ICH_HCR_EL2 */
            if (read) {
                value = VN(c, V_ICH_HCR);
            } else {
                VN(c, V_ICH_HCR) = value;
                hv_nv2_l1_gic_refresh();
                hv_gic_cpuif_sync_vi();
            }
            break;
        case KEY(3, 4, 12, 11, 7): /* ICH_VMCR_EL2 */
            if (read) {
                value = VN(c, V_ICH_VMCR);
            } else {
                VN(c, V_ICH_VMCR) = value;
                hv_nv2_l1_gic_refresh();
                hv_gic_cpuif_sync_vi();
            }
            break;
        case KEY(3, 4, 12, 12, 0):
        case KEY(3, 4, 12, 12, 1):
        case KEY(3, 4, 12, 12, 2):
        case KEY(3, 4, 12, 12, 3):
        case KEY(3, 4, 12, 12, 4):
        case KEY(3, 4, 12, 12, 5):
        case KEY(3, 4, 12, 12, 6):
        case KEY(3, 4, 12, 12, 7): /* ICH_LR0..7_EL2 */
            if ((int)op2 < hv_nv2_ich_lrs) {
                if (read) {
                    value = c->vncr[V_ICH_LR0 / 8 + op2];
                } else {
                    c->vncr[V_ICH_LR0 / 8 + op2] = value;
                    hv_nv2_l1_gic_refresh();
                    hv_gic_cpuif_sync_vi();
                }
            } else {
                value = 0;
            }
            break;

        /* VNCR-backed *_EL12 child state registers */
        case KEY(3, 5, 1, 0, 0): slot = &VN(c, V_SCTLR); break;      /* SCTLR_EL12 */
        case KEY(3, 5, 1, 0, 2): slot = &VN(c, V_CPACR); break;      /* CPACR_EL12 */
        case KEY(3, 5, 2, 0, 0): slot = &VN(c, V_TTBR0); break;      /* TTBR0_EL12 */
        case KEY(3, 5, 2, 0, 1): slot = &VN(c, V_TTBR1); break;      /* TTBR1_EL12 */
        case KEY(3, 5, 2, 0, 2): slot = &VN(c, V_TCR); break;        /* TCR_EL12 */
        case KEY(3, 5, 4, 0, 0): slot = &VN(c, V_SPSR); break;       /* SPSR_EL12 */
        case KEY(3, 5, 4, 0, 1): slot = &VN(c, V_ELR); break;        /* ELR_EL12 */
        case KEY(3, 5, 5, 1, 0): slot = &VN(c, V_AFSR0); break;      /* AFSR0_EL12 */
        case KEY(3, 5, 5, 1, 1): slot = &VN(c, V_AFSR1); break;      /* AFSR1_EL12 */
        case KEY(3, 5, 5, 2, 0): slot = &VN(c, V_ESR); break;        /* ESR_EL12 */
        case KEY(3, 5, 6, 0, 0): slot = &VN(c, V_FAR); break;        /* FAR_EL12 */
        case KEY(3, 5, 10, 2, 0): slot = &VN(c, V_MAIR); break;      /* MAIR_EL12 */
        case KEY(3, 5, 10, 3, 0): slot = &VN(c, V_AMAIR); break;     /* AMAIR_EL12 */
        case KEY(3, 5, 12, 0, 0): slot = &VN(c, V_VBAR); break;      /* VBAR_EL12 */
        case KEY(3, 5, 13, 0, 1): slot = &VN(c, V_CONTEXTIDR); break; /* CONTEXTIDR_EL12 */

        /* Shadowed EL2 registers */
        case KEY(3, 4, 1, 0, 1): slot = &c->actlr; break;      /* ACTLR_EL2 */
        case KEY(3, 4, 1, 1, 1): slot = &c->mdcr; break;       /* MDCR_EL2 */
        case KEY(3, 4, 1, 1, 7): slot = &c->hacr; break;       /* HACR_EL2 */
        case KEY(3, 4, 3, 1, 6): slot = &c->hafgrtr; break;    /* HAFGRTR_EL2 */
        case KEY(3, 4, 4, 3, 0):
        case KEY(3, 4, 4, 3, 1):
        case KEY(3, 4, 4, 3, 2):
        case KEY(3, 4, 4, 3, 3):
            slot = &c->spsr32[op2];
            break;
        case KEY(3, 4, 6, 0, 4): slot = &c->hpfar; break;      /* HPFAR_EL2 */
        case KEY(3, 4, 10, 4, 0): slot = &c->mpamhcr; break;   /* MPAMHCR_EL2 */
        case KEY(3, 4, 10, 5, 0): slot = &c->mpam2; break;     /* MPAM2_EL2 */
        case KEY(3, 4, 12, 0, 1): value = 0; break;            /* RVBAR_EL2 */
        case KEY(3, 4, 12, 1, 1): slot = &c->vdisr; break;     /* VDISR_EL2 */
        case KEY(3, 4, 12, 9, 5): slot = &c->sre; break;       /* ICC_SRE_EL2 */
        case KEY(3, 4, 12, 11, 1):                             /* ICH_VTR_EL2 */
            if (!read)
                return false;
            value = mrs(NV2_ICH_VTR);
            break;
        case KEY(3, 4, 12, 11, 2):                             /* ICH_MISR_EL2 */
        case KEY(3, 4, 12, 11, 3):                             /* ICH_EISR_EL2 */
        case KEY(3, 4, 12, 11, 5):                             /* ICH_ELRSR_EL2 */
            if (!read)
                return false;
            value = hv_nv2_gic_status(c, op2);
            break;

        default:
            /* Any other EL2/EL12 register (e.g., ZCR/PMSCR/TFSR/ICH_LR8..15): RAZ/WI + log. */
            c->n_unknown++;
            c->last_unknown = key | ((u64)read << 63);
            if (c->n_unknown <= 16)
                printf("HV NV2[c%d]: RAZ/WI %s S%u_%u_C%u_C%u_%u at elr=0x%lx\n",
                       smp_id(), read ? "mrs" : "msr", op0, op1, crn, crm, op2, ctx->elr);
            value = 0;
            break;
    }

do_slot:
    if (slot) {
        if (read)
            value = *slot;
        else
            *slot = value;
    }

done:
    if (read && rt < 31)
        ctx->regs[rt] = value;
    c->n_sysreg++;
    if (!read)
        sysop("isb");
    return true;
}

/*
 * Software Virtual-EL2 handler for NV1-redirected op1=0 *_EL1 registers
 * (HVC #0x5632). When this CPU is in non-VHE (E2H=0), accesses target VNCR
 * (L2's EL1 state) so L1's own physical EL1 state is never clobbered; when
 * this CPU is in VHE (E2H=1), accesses target L1's own hardware EL12 state
 * and track VBAR_EL1 updates for Current-EL vector SPSR promotion.
 */
bool hv_nv2_handle_l1_nv1_sysreg(struct exc_info *ctx, u64 esr)
{
    struct hv_nv2_cpu *c = hv_nv2_this();
    if (!c->armed || c->child)
        return false;

    u64 key = esr & ESR_ISS & ~(ESR_ISS_MSR_Rt | ESR_ISS_MSR_DIR);
    unsigned rt = (unsigned)((esr >> 5) & 31);
    bool read = (esr & 1) != 0;
    u64 value = rt == 31 ? 0 : ctx->regs[rt];
    bool e2h = (VN(c, V_HCR) & HCR_E2H) != 0;

    if (!e2h) {
        u64 *slot = NULL;
        switch (key) {
            case KEY(3, 0, 1, 0, 0): slot = &VN(c, V_SCTLR); break;
            case KEY(3, 0, 1, 0, 1): slot = &VN(c, V_ACTLR); break;
            case KEY(3, 0, 1, 0, 2): slot = &VN(c, V_CPACR); break;
            case KEY(3, 0, 2, 0, 0): slot = &VN(c, V_TTBR0); break;
            case KEY(3, 0, 2, 0, 1): slot = &VN(c, V_TTBR1); break;
            case KEY(3, 0, 2, 0, 2): slot = &VN(c, V_TCR); break;
            case KEY(3, 0, 4, 0, 0): slot = &VN(c, V_SPSR); break;
            case KEY(3, 0, 4, 0, 1): slot = &VN(c, V_ELR); break;
            case KEY(3, 0, 5, 1, 0): slot = &VN(c, V_AFSR0); break;
            case KEY(3, 0, 5, 1, 1): slot = &VN(c, V_AFSR1); break;
            case KEY(3, 0, 5, 2, 0): slot = &VN(c, V_ESR); break;
            case KEY(3, 0, 6, 0, 0): slot = &VN(c, V_FAR); break;
            case KEY(3, 0, 10, 2, 0): slot = &VN(c, V_MAIR); break;
            case KEY(3, 0, 10, 3, 0): slot = &VN(c, V_AMAIR); break;
            case KEY(3, 0, 12, 0, 0): slot = &VN(c, V_VBAR); break;
            case KEY(3, 0, 13, 0, 1): slot = &VN(c, V_CONTEXTIDR); break;
            case KEY(3, 0, 14, 1, 0): slot = &c->cntkctl12; break;
            default:
                return false;
        }
        if (read)
            value = *slot;
        else
            *slot = value;
    } else {
        switch (key) {
            case KEY(3, 0, 1, 0, 0):
                if (read) value = mrs(NV2_SCTLR_EL12);
                else {
                    msr(NV2_SCTLR_EL12, value);
                    if (value & SCTLR_M) {
                        sysop("isb");
                        hv_sw_vel2_note_vbar(mrs(NV2_VBAR_EL12));
                    }
                }
                break;
            case KEY(3, 0, 1, 0, 1):
                if (read) value = mrs(ACTLR_EL1);
                else msr(ACTLR_EL1, value);
                break;
            case KEY(3, 0, 1, 0, 2):
                if (read) value = mrs(NV2_CPACR_EL12);
                else msr(NV2_CPACR_EL12, value);
                break;
            case KEY(3, 0, 2, 0, 0):
                if (read) value = mrs(NV2_TTBR0_EL12);
                else msr(NV2_TTBR0_EL12, value);
                break;
            case KEY(3, 0, 2, 0, 1):
                if (read) value = mrs(NV2_TTBR1_EL12);
                else msr(NV2_TTBR1_EL12, value);
                break;
            case KEY(3, 0, 2, 0, 2):
                if (read) value = mrs(NV2_TCR_EL12);
                else msr(NV2_TCR_EL12, value);
                break;
            case KEY(3, 0, 4, 0, 0):
                if (read) value = mrs(NV2_SPSR_EL12);
                else msr(NV2_SPSR_EL12, value);
                break;
            case KEY(3, 0, 4, 0, 1):
                if (read) value = mrs(NV2_ELR_EL12);
                else msr(NV2_ELR_EL12, value);
                break;
            case KEY(3, 0, 5, 1, 0):
                if (read) value = mrs(NV2_AFSR0_EL12);
                else msr(NV2_AFSR0_EL12, value);
                break;
            case KEY(3, 0, 5, 1, 1):
                if (read) value = mrs(NV2_AFSR1_EL12);
                else msr(NV2_AFSR1_EL12, value);
                break;
            case KEY(3, 0, 5, 2, 0):
                if (read) value = mrs(NV2_ESR_EL12);
                else msr(NV2_ESR_EL12, value);
                break;
            case KEY(3, 0, 6, 0, 0):
                if (read) value = mrs(NV2_FAR_EL12);
                else msr(NV2_FAR_EL12, value);
                break;
            case KEY(3, 0, 10, 2, 0):
                if (read) value = mrs(NV2_MAIR_EL12);
                else msr(NV2_MAIR_EL12, value);
                break;
            case KEY(3, 0, 10, 3, 0):
                if (read) value = mrs(NV2_AMAIR_EL12);
                else msr(NV2_AMAIR_EL12, value);
                break;
            case KEY(3, 0, 12, 0, 0):
                if (read) {
                    value = mrs(NV2_VBAR_EL12);
                } else {
                    msr(NV2_VBAR_EL12, value);
                    sysop("isb");
                    hv_sw_vel2_note_vbar(value);
                }
                break;
            case KEY(3, 0, 13, 0, 1):
                if (read) value = mrs(NV2_CTXIDR_EL12);
                else msr(NV2_CTXIDR_EL12, value);
                break;
            case KEY(3, 0, 14, 1, 0):
                if (read) value = mrs(NV2_CNTKCTL_EL12);
                else msr(NV2_CNTKCTL_EL12, value);
                break;
            default:
                return false;
        }
    }

    if (read && rt < 31)
        ctx->regs[rt] = value;
    c->n_sysreg++;
    if (!read)
        sysop("isb");
    return true;
}

void hv_nv2_report(void)
{
#ifndef RELEASE
    if (!hv_windows_nested_el2_enabled())
        return;

    static u64 next_report;
    u64 now = hv_host_counter();
    if (now < next_report)
        return;
    next_report = now + mrs(CNTFRQ_EL0);

    static u64 last_entry, last_map, last_emul, last_inject, last_sysreg, last_tlbi, last_maint;
    u64 entry = 0, exit_n = 0, map = 0, emul = 0, inject = 0, sysreg = 0, tlbi = 0, maint = 0, unk = 0;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!hv_nv2_cpus[i].armed)
            continue;
        entry += hv_nv2_cpus[i].n_entry;
        exit_n += hv_nv2_cpus[i].n_exit;
        map += hv_nv2_cpus[i].n_s2_map;
        emul += hv_nv2_cpus[i].n_s2_emul;
        inject += hv_nv2_cpus[i].n_s2_inject;
        sysreg += hv_nv2_cpus[i].n_sysreg;
        tlbi += hv_nv2_cpus[i].n_tlbi;
        maint += hv_nv2_cpus[i].n_maint_hw;
        unk += hv_nv2_cpus[i].n_unknown;
    }

    if (entry != last_entry || map != last_map || emul != last_emul || inject != last_inject ||
        sysreg != last_sysreg || tlbi != last_tlbi || maint != last_maint) {
        u64 used = 0, total = 0, flushes = 0, roots = 0;
        hv_shadow_s2_stats(&used, &total, &flushes, &roots);
        if (hv_sw_vel2_active()) {
            u64 sw_sh = 0, sw_tr = 0, sw_ia = 0, sw_da = 0, sw_hvc = 0, sw_fl = 0;
            hv_sw_vel2_stats(&sw_sh, &sw_tr, &sw_ia, &sw_da, &sw_hvc, &sw_fl);
            printf("HV NV2: l2_ent=%lu(+%lu) exit=%lu s2_map=%lu(+%lu) emul=%lu(+%lu) "
                   "inj=%lu(+%lu) sys=%lu(+%lu) tlbi=%lu(+%lu) hw_eoi=%lu(+%lu) unk=%lu "
                   "s2pool=%lu/%lu roots=%lu flush=%lu | sw sh=%lu tr=%lu ia=%lu da=%lu hvc=%lu fl=%lu\n",
                   entry, entry - last_entry, exit_n, map, map - last_map, emul, emul - last_emul,
                   inject, inject - last_inject, sysreg, sysreg - last_sysreg, tlbi, tlbi - last_tlbi,
                   maint, maint - last_maint, unk, used, total, roots, flushes,
                   sw_sh, sw_tr, sw_ia, sw_da, sw_hvc, sw_fl);
        } else {
            printf("HV NV2: l2_ent=%lu(+%lu) exit=%lu s2_map=%lu(+%lu) emul=%lu(+%lu) "
                   "inj=%lu(+%lu) sys=%lu(+%lu) tlbi=%lu(+%lu) hw_eoi=%lu(+%lu) unk=%lu "
                   "s2pool=%lu/%lu roots=%lu flush=%lu\n",
                   entry, entry - last_entry, exit_n, map, map - last_map, emul, emul - last_emul,
                   inject, inject - last_inject, sysreg, sysreg - last_sysreg, tlbi, tlbi - last_tlbi,
                   maint, maint - last_maint, unk, used, total, roots, flushes);
        }
        last_entry = entry;
        last_map = map;
        last_emul = emul;
        last_inject = inject;
        last_sysreg = sysreg;
        last_tlbi = tlbi;
        last_maint = maint;
    }
#endif
}
