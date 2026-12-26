/* SPDX-License-Identifier: MIT */
/*
 * The register half of a transparent S2R for the Windows guest: see hv_vcpu_snapshot.h for what
 * is saved and the ways it could go wrong.  Everything here runs on the core it is about, at
 * EL2, with interrupts masked.
 */

#include "hv_vcpu_snapshot.h"
#include "cpu_regs.h"
#include "hv.h"
#include "hv_nv2.h"
#include "hv_platform.h"
#include "string.h"
#include "utils.h"

#define SNAP_ID_AA64PFR2  sys_reg(3, 0, 0, 4, 2)
#define SNAP_ID_AA64ISAR1 sys_reg(3, 0, 0, 6, 1)
#define SNAP_ID_AA64ISAR2 sys_reg(3, 0, 0, 6, 2)
#define SNAP_ID_AA64MMFR3 sys_reg(3, 0, 0, 7, 3)
#define SNAP_SVCR         sys_reg(3, 3, 4, 2, 2)
#define SNAP_OSLAR_EL1    sys_reg(2, 0, 1, 0, 4)
#define SNAP_OSLSR_EL1    sys_reg(2, 0, 1, 1, 4)
#define SNAP_OSLSR_OSLK   BIT(1)

#define SNAP_DAIF_ALL (0xfUL << 6)

static void snap_read_ids(struct hv_vcpu_ids *id)
{
    id->pfr0 = mrs(ID_AA64PFR0_EL1);
    id->pfr1 = mrs(SYS_ID_AA64PFR1_EL1);
    id->pfr2 = mrs(SNAP_ID_AA64PFR2);
    id->isar1 = mrs(SNAP_ID_AA64ISAR1);
    id->isar2 = mrs(SNAP_ID_AA64ISAR2);
    id->mmfr0 = mrs(SYS_ID_AA64MMFR0_EL1);
    id->mmfr1 = mrs(SYS_ID_AA64MMFR1_EL1);
    id->mmfr3 = mrs(SNAP_ID_AA64MMFR3);
    id->dfr0 = mrs(ID_AA64DFR0_EL1);
    id->cptr_el2 = mrs(SYS_CPTR_EL2);
    /* As everywhere else in the carrier: the gate is only used on unlocked parts. */
    id->vm_tmr = cpu_features->apple_sysregs_unlocked;
    id->cnt_rdir = cpu_features->counter_redirect || hv_soc_caps_get()->disable_counter_redirect;
}

/* A register name takes its number at compile time, so each pair has its own case. */
#define SNAP_DBG_PAIRS(X)                                                                          \
    X(0) X(1) X(2) X(3) X(4) X(5) X(6) X(7) X(8) X(9) X(10) X(11) X(12) X(13) X(14) X(15)

static void snap_debug_save(struct hv_vcpu_snapshot *s)
{
#define X(n)                                                                                       \
    if (n < s->brps) {                                                                             \
        s->dbgbvr[n] = mrs(sys_reg(2, 0, 0, n, 4));                                                \
        s->dbgbcr[n] = mrs(sys_reg(2, 0, 0, n, 5));                                                \
    }                                                                                              \
    if (n < s->wrps) {                                                                             \
        s->dbgwvr[n] = mrs(sys_reg(2, 0, 0, n, 6));                                                \
        s->dbgwcr[n] = mrs(sys_reg(2, 0, 0, n, 7));                                                \
    }
    SNAP_DBG_PAIRS(X)
#undef X
}

/* The value before the control, so a pair is never armed on the wrong address. */
static void snap_debug_write(const struct hv_vcpu_snapshot *s, bool clear)
{
#define X(n)                                                                                       \
    if (n < s->brps) {                                                                             \
        msr(sys_reg(2, 0, 0, n, 5), 0);                                                            \
        msr(sys_reg(2, 0, 0, n, 4), clear ? 0 : s->dbgbvr[n]);                                     \
        msr(sys_reg(2, 0, 0, n, 5), clear ? 0 : s->dbgbcr[n]);                                     \
    }                                                                                              \
    if (n < s->wrps) {                                                                             \
        msr(sys_reg(2, 0, 0, n, 7), 0);                                                            \
        msr(sys_reg(2, 0, 0, n, 6), clear ? 0 : s->dbgwvr[n]);                                     \
        msr(sys_reg(2, 0, 0, n, 7), clear ? 0 : s->dbgwcr[n]);                                     \
    }
    SNAP_DBG_PAIRS(X)
#undef X
}

/* aura's C never touches these registers (-mgeneral-regs-only), so nothing here clobbers. */
static void snap_simd_save(struct hv_vcpu_snapshot *s)
{
    s->fpcr = mrs(FPCR);
    s->fpsr = mrs(FPSR);
    __asm__ volatile(".arch_extension fp\n\t"
                     "stp q0,  q1,  [%0, #(0*16)]\n\t"
                     "stp q2,  q3,  [%0, #(2*16)]\n\t"
                     "stp q4,  q5,  [%0, #(4*16)]\n\t"
                     "stp q6,  q7,  [%0, #(6*16)]\n\t"
                     "stp q8,  q9,  [%0, #(8*16)]\n\t"
                     "stp q10, q11, [%0, #(10*16)]\n\t"
                     "stp q12, q13, [%0, #(12*16)]\n\t"
                     "stp q14, q15, [%0, #(14*16)]\n\t"
                     "stp q16, q17, [%0, #(16*16)]\n\t"
                     "stp q18, q19, [%0, #(18*16)]\n\t"
                     "stp q20, q21, [%0, #(20*16)]\n\t"
                     "stp q22, q23, [%0, #(22*16)]\n\t"
                     "stp q24, q25, [%0, #(24*16)]\n\t"
                     "stp q26, q27, [%0, #(26*16)]\n\t"
                     "stp q28, q29, [%0, #(28*16)]\n\t"
                     "stp q30, q31, [%0, #(30*16)]\n\t"
                     :
                     : "r"(s->simd)
                     : "memory");
}

static void snap_simd_restore(const struct hv_vcpu_snapshot *s)
{
    __asm__ volatile(".arch_extension fp\n\t"
                     "ldp q0,  q1,  [%0, #(0*16)]\n\t"
                     "ldp q2,  q3,  [%0, #(2*16)]\n\t"
                     "ldp q4,  q5,  [%0, #(4*16)]\n\t"
                     "ldp q6,  q7,  [%0, #(6*16)]\n\t"
                     "ldp q8,  q9,  [%0, #(8*16)]\n\t"
                     "ldp q10, q11, [%0, #(10*16)]\n\t"
                     "ldp q12, q13, [%0, #(12*16)]\n\t"
                     "ldp q14, q15, [%0, #(14*16)]\n\t"
                     "ldp q16, q17, [%0, #(16*16)]\n\t"
                     "ldp q18, q19, [%0, #(18*16)]\n\t"
                     "ldp q20, q21, [%0, #(20*16)]\n\t"
                     "ldp q22, q23, [%0, #(22*16)]\n\t"
                     "ldp q24, q25, [%0, #(24*16)]\n\t"
                     "ldp q26, q27, [%0, #(26*16)]\n\t"
                     "ldp q28, q29, [%0, #(28*16)]\n\t"
                     "ldp q30, q31, [%0, #(30*16)]\n\t"
                     :
                     : "r"(s->simd)
                     : "memory");
    msr(FPCR, s->fpcr);
    msr(FPSR, s->fpsr);
}

static void snap_simd_clobber(void)
{
    static const u64 zero[2] ALIGNED(16) = {0, 0};

#define X(n) __asm__ volatile(".arch_extension fp\n\tldr q" #n ", [%0]" : : "r"(zero) : "memory");
    /* clang-format off */
    SNAP_DBG_PAIRS(X)
    X(16) X(17) X(18) X(19) X(20) X(21) X(22) X(23)
    X(24) X(25) X(26) X(27) X(28) X(29) X(30) X(31)
#undef X
    msr(FPCR, 0);
    msr(FPSR, 0);
    /* clang-format on */
}

enum hv_vcpu_refusal hv_vcpu_snapshot_save(struct hv_vcpu_snapshot *s)
{
    struct hv_vcpu_ids id;

    s->valid = 0;
    snap_read_ids(&id);
    s->has = hv_vcpu_features(&id);
    s->brps = hv_vcpu_num_brps(&id);
    s->wrps = hv_vcpu_num_wrps(&id);

    u64 svcr = (s->has & HV_VCPU_HAS_SME) ? mrs(SNAP_SVCR) : 0;
    enum hv_vcpu_refusal no =
        hv_vcpu_refusal(s->has, hv_nv2_cpu_armed() || hv_nv2_cpu_in_vm() || hv_nv2_cpu_in_vel2(),
                        svcr, (mrs(DAIF) & SNAP_DAIF_ALL) == SNAP_DAIF_ALL);
    if (no != HV_VCPU_OK)
        return no;

#define X(name, op0, op1, crn, crm, op2, needs, bits)                                              \
    s->reg[HV_VCPU_REG_##name] = (s->has & (needs)) ? mrs(sys_reg(op0, op1, crn, crm, op2)) : 0;
    HV_VCPU_GUEST_REGS(X)
    HV_VCPU_HOST_REGS(X)
#undef X
    snap_debug_save(s);
    s->actlr = hv_guest_actlr_read();
    s->oslk = mrs(SNAP_OSLSR_EL1) & SNAP_OSLSR_OSLK;
    s->hcr = mrs(HCR_EL2);
    snap_simd_save(s);
    s->valid = 1;
    return HV_VCPU_OK;
}

/* Failure modes 4, 6 and 8.  Returns -1 for a snapshot that must not be used. */
int hv_vcpu_snapshot_restore_guest(struct hv_vcpu_snapshot *s)
{
    if (!s->valid)
        return -1;
    s->valid = 0;

    snap_simd_restore(s);
    snap_debug_write(s, false);
    hv_guest_actlr_write(s->actlr);
#define X(name, op0, op1, crn, crm, op2, needs, bits)                                              \
    if (s->has & (needs))                                                                          \
        msr(sys_reg(op0, op1, crn, crm, op2), s->reg[HV_VCPU_REG_##name]);
    HV_VCPU_GUEST_REGS(X)
#undef X
    msr(SNAP_OSLAR_EL1, s->oslk ? 1 : 0);
    sysop("isb");
    /* This core's entries for the guest (VTTBR_EL2 is the guest's own here), both stages. */
    sysop("dsb nshst");
    sysop("tlbi vmalls12e1");
    sysop("dsb nsh");
    sysop("isb");
    return 0;
}

/* Failure mode 9: only after a real loss.  The caller has put EL2's own translation back. */
int hv_vcpu_snapshot_restore_host(const struct hv_vcpu_snapshot *s)
{
    if (!s->valid)
        return -1;
#define X(name, op0, op1, crn, crm, op2, needs, bits)                                              \
    if (s->has & (needs))                                                                          \
        msr(sys_reg(op0, op1, crn, crm, op2), s->reg[HV_VCPU_REG_##name]);
    HV_VCPU_HOST_REGS(X)
#undef X
    hv_write_hcr(s->hcr);
    sysop("isb");
    return 0;
}

/*
 * What a power loss does to the guest's registers, without one: all of them to 0, SCTLR first
 * so that no translation is attempted on the rest.  ACTLR_EL1 and the OS lock stay as they are:
 * their reset values are the part's own, and both only go through one write in the restore.
 */
static void snap_clobber_guest(const struct hv_vcpu_snapshot *s)
{
    msr(SYS_SCTLR_EL12, 0);
    sysop("isb");
    msr(CNTV_CTL_EL02, 0);
    msr(CNTP_CTL_EL02, 0);
#define X(name, op0, op1, crn, crm, op2, needs, bits)                                              \
    if (s->has & (needs))                                                                          \
        msr(sys_reg(op0, op1, crn, crm, op2), 0);
    HV_VCPU_GUEST_REGS(X)
#undef X
    snap_debug_write(s, true);
    snap_simd_clobber();
    sysop("isb");
}

/* The host's that only act on the levels below: EL2 runs on without them. */
static bool snap_host_quiet(enum hv_vcpu_reg reg)
{
    switch (reg) {
        case HV_VCPU_REG_VPIDR_EL2:
        case HV_VCPU_REG_VMPIDR_EL2:
        case HV_VCPU_REG_HSTR_EL2:
        case HV_VCPU_REG_HFGRTR_EL2:
        case HV_VCPU_REG_HFGWTR_EL2:
        case HV_VCPU_REG_HFGITR_EL2:
        case HV_VCPU_REG_HDFGRTR_EL2:
        case HV_VCPU_REG_HDFGWTR_EL2:
        case HV_VCPU_REG_VSESR_EL2:
            return true;
        default:
            return false;
    }
}

void hv_vcpu_snapshot_clobber(const struct hv_vcpu_snapshot *s)
{
    snap_clobber_guest(s);
#define X(name, op0, op1, crn, crm, op2, needs, bits)                                              \
    if ((s->has & (needs)) && snap_host_quiet(HV_VCPU_REG_##name))                                 \
        msr(sys_reg(op0, op1, crn, crm, op2), 0);
    HV_VCPU_HOST_REGS(X)
#undef X
    sysop("isb");
}

enum hv_vcpu_refusal hv_vcpu_snapshot_rehearse(struct hv_vcpu_snapshot *s,
                                               struct hv_vcpu_snapshot *after, int *diff)
{
    enum hv_vcpu_refusal no = hv_vcpu_snapshot_save(s);

    *diff = -1;
    if (no != HV_VCPU_OK)
        return no;
    snap_clobber_guest(s);
    hv_vcpu_snapshot_restore_guest(s);
    /* The second save cannot refuse: nothing it checks has changed. */
    no = hv_vcpu_snapshot_save(after);
    if (no == HV_VCPU_OK)
        *diff = hv_vcpu_snapshot_diff(s, after);
    return no;
}
