/* SPDX-License-Identifier: MIT */
/*
 * Everything a guest core keeps in registers, saved and put back by EL2.
 *
 * S2R for the Windows guest is transparent: when every core waits at EL2 (a trapped WFI or a
 * PSCI CPU_SUSPEND, hv_guest_idle_wait()), aura saves the cores, puts the SoC to sleep,
 * rebuilds itself on the wake, puts the cores back and returns to the guest as if the wait had
 * only been long.  PSCI allows it: a CPU_SUSPEND may return SUCCESS with the caller's context
 * intact.  So Windows needs no new idle state, no re-entry address and no change in Mu.
 *
 * The general registers, SP_ELx, ELR_EL2 and SPSR_EL2 are in the exception frame already; this
 * is the rest.
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. A register left out is silent corruption, found long after by a crash somewhere else.
 *     The table follows the list of registers KVM switches for a guest, plus the few the
 *     platform adds.  State that the table does not cover but could hold live data (the SME
 *     streaming or ZA state, SVE registers, a nested guest) refuses the snapshot instead.
 *  2. With HCR_EL2.E2H set, a plain _EL1 name at EL2 is EL2's own register.  The guest's are
 *     read through _EL12/_EL02, and only registers without a redirected form use _EL1.
 *  3. A register the core does not have is UNDEFINED, at EL2, and fatal.  Every optional one
 *     names the ID field (and the EL2 trap control) it depends on, read once per save.
 *  4. Order matters on the way back: the translation registers before SCTLR, a timer's compare
 *     value before its control (or it fires on the old one), the counter offset before both,
 *     the debug registers before MDSCR.  The table is in restore order; a clobber walks it
 *     backwards.
 *  5. Some bits move by themselves (a timer's ISTATUS).  They are masked in the compare and
 *     never mistaken for a lost register.
 *  6. An incomplete or stale snapshot must not be restored.  `valid` is set last, checked and
 *     cleared by the restore, and the set of registers is the one the save recorded, not one
 *     probed again after a reset.
 *  7. Between a clobber and the restore nothing may run the guest, take an interrupt or use the
 *     SIMD registers: interrupts stay masked, aura is built with general registers only, and
 *     the window has no call out of hv_vcpu_snapshot.c.
 *  8. Guest translations made or speculated while its registers were wrong must not survive:
 *     the restore drops this core's guest TLB entries.
 *  9. The host registers (HCR_EL2 and the rest of this core's hypervisor set-up) are lost in
 *     the same sleep.  They are saved here too, but a rehearsal never clobbers or rewrites
 *     them: aura runs on them.  EL2's own translation registers are not here at all; the MMU
 *     code owns those.
 * 10. A rehearsal proves the table's save, restore and order.  It cannot prove that nothing is
 *     missing from the table, as it only clobbers what the table names.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_VCPU_SNAPSHOT_H
#define HV_VCPU_SNAPSHOT_H

/* What a table entry needs before it may be touched (failure mode 3). */
#define HV_VCPU_HAS_BASE     (1ULL << 0)
#define HV_VCPU_HAS_PAUTH    (1ULL << 1)
#define HV_VCPU_HAS_CSV2     (1ULL << 2)
#define HV_VCPU_HAS_TCR2     (1ULL << 3)
#define HV_VCPU_HAS_SCTLR2   (1ULL << 4)
#define HV_VCPU_HAS_S1PIE    (1ULL << 5)
#define HV_VCPU_HAS_S1POE    (1ULL << 6)
#define HV_VCPU_HAS_MTE      (1ULL << 7)
#define HV_VCPU_HAS_GCS      (1ULL << 8)
#define HV_VCPU_HAS_FPMR     (1ULL << 9)
#define HV_VCPU_HAS_TPIDR2   (1ULL << 10)
#define HV_VCPU_HAS_SME      (1ULL << 11) /* and CPTR_EL2 lets EL2 read it */
#define HV_VCPU_HAS_RAS      (1ULL << 12)
#define HV_VCPU_HAS_FGT      (1ULL << 13)
#define HV_VCPU_HAS_FGT2     (1ULL << 14)
#define HV_VCPU_HAS_HCX      (1ULL << 15)
#define HV_VCPU_HAS_VM_TMR   (1ULL << 16) /* Apple's guest timer FIQ gate */
#define HV_VCPU_HAS_CNT_RDIR (1ULL << 17) /* Apple's counter redirection, when aura uses it */
#define HV_VCPU_HAS_SVE      (1ULL << 18) /* refused, not saved */
#define HV_VCPU_HAS_FP       (1ULL << 19) /* CPTR_EL2 lets EL2 read the SIMD registers */

/* The raw ID and control values the set above comes from. */
struct hv_vcpu_ids {
    unsigned long long pfr0, pfr1, pfr2, isar1, isar2, mmfr0, mmfr1, mmfr3, dfr0;
    unsigned long long cptr_el2;
    int vm_tmr, cnt_rdir;
};

static inline unsigned int hv_vcpu_id_field(unsigned long long reg, unsigned int shift)
{
    return (unsigned int)(reg >> shift) & 0xf;
}

static inline unsigned long long hv_vcpu_features(const struct hv_vcpu_ids *id)
{
    unsigned long long has = HV_VCPU_HAS_BASE;
    unsigned int adv_simd = hv_vcpu_id_field(id->pfr0, 20);

    if (hv_vcpu_id_field(id->isar1, 4) || hv_vcpu_id_field(id->isar1, 8) ||
        hv_vcpu_id_field(id->isar1, 24) || hv_vcpu_id_field(id->isar1, 28) ||
        hv_vcpu_id_field(id->isar2, 8) || hv_vcpu_id_field(id->isar2, 12))
        has |= HV_VCPU_HAS_PAUTH;
    /* FEAT_CSV2_2, or FEAT_CSV2_1p2 in the fractional field */
    if (hv_vcpu_id_field(id->pfr0, 56) >= 2 ||
        (hv_vcpu_id_field(id->pfr0, 56) == 1 && hv_vcpu_id_field(id->pfr1, 32) >= 2))
        has |= HV_VCPU_HAS_CSV2;
    if (hv_vcpu_id_field(id->mmfr3, 0))
        has |= HV_VCPU_HAS_TCR2;
    if (hv_vcpu_id_field(id->mmfr3, 4))
        has |= HV_VCPU_HAS_SCTLR2;
    if (hv_vcpu_id_field(id->mmfr3, 8))
        has |= HV_VCPU_HAS_S1PIE;
    if (hv_vcpu_id_field(id->mmfr3, 16))
        has |= HV_VCPU_HAS_S1POE;
    if (hv_vcpu_id_field(id->pfr1, 8) >= 2)
        has |= HV_VCPU_HAS_MTE;
    if (hv_vcpu_id_field(id->pfr1, 44))
        has |= HV_VCPU_HAS_GCS;
    if (hv_vcpu_id_field(id->pfr2, 32))
        has |= HV_VCPU_HAS_FPMR;
    if (hv_vcpu_id_field(id->pfr1, 24)) {
        has |= HV_VCPU_HAS_TPIDR2;
        /* CPTR_EL2.SMEN (E2H layout): with bit 0 clear EL2 traps, and so does the guest; with it
         * set the guest can have live state, so it must be looked at. */
        if ((id->cptr_el2 >> 24) & 1)
            has |= HV_VCPU_HAS_SME;
    }
    if (hv_vcpu_id_field(id->pfr0, 28))
        has |= HV_VCPU_HAS_RAS;
    if (hv_vcpu_id_field(id->pfr0, 32) && ((id->cptr_el2 >> 16) & 3))
        has |= HV_VCPU_HAS_SVE;
    if (hv_vcpu_id_field(id->mmfr0, 56))
        has |= HV_VCPU_HAS_FGT;
    if (hv_vcpu_id_field(id->mmfr0, 56) >= 2)
        has |= HV_VCPU_HAS_FGT2;
    if (hv_vcpu_id_field(id->mmfr1, 40))
        has |= HV_VCPU_HAS_HCX;
    if (adv_simd != 0xf && ((id->cptr_el2 >> 20) & 3) == 3)
        has |= HV_VCPU_HAS_FP;
    if (id->vm_tmr)
        has |= HV_VCPU_HAS_VM_TMR;
    if (id->cnt_rdir)
        has |= HV_VCPU_HAS_CNT_RDIR;
    return has;
}

/* Breakpoint and watchpoint register pairs this core has. */
static inline unsigned int hv_vcpu_num_brps(const struct hv_vcpu_ids *id)
{
    return hv_vcpu_id_field(id->dfr0, 12) + 1;
}
static inline unsigned int hv_vcpu_num_wrps(const struct hv_vcpu_ids *id)
{
    return hv_vcpu_id_field(id->dfr0, 20) + 1;
}

/*
 * X(name, op0, op1, CRn, CRm, op2, needs, bits compared), in restore order (failure mode 4).
 * Guest: lost with the guest's context, clobbered by a rehearsal.
 */
#define HV_VCPU_ALL_BITS   (~0ULL)
#define HV_VCPU_TIMER_BITS (~4ULL) /* ISTATUS moves with the counter (failure mode 5) */

#define HV_VCPU_GUEST_REGS(X)                                                                      \
    X(SP_EL0, 3, 0, 4, 1, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                   \
    X(SP_EL1, 3, 4, 4, 1, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                   \
    X(ELR_EL12, 3, 5, 4, 0, 1, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                 \
    X(SPSR_EL12, 3, 5, 4, 0, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                \
    X(TPIDR_EL0, 3, 3, 13, 0, 2, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(TPIDRRO_EL0, 3, 3, 13, 0, 3, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                             \
    X(TPIDR_EL1, 3, 0, 13, 0, 4, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(TPIDR2_EL0, 3, 3, 13, 0, 5, HV_VCPU_HAS_TPIDR2, HV_VCPU_ALL_BITS)                            \
    X(SCXTNUM_EL0, 3, 3, 13, 0, 7, HV_VCPU_HAS_CSV2, HV_VCPU_ALL_BITS)                             \
    X(SCXTNUM_EL12, 3, 5, 13, 0, 7, HV_VCPU_HAS_CSV2, HV_VCPU_ALL_BITS)                            \
    X(CONTEXTIDR_EL12, 3, 5, 13, 0, 1, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                         \
    X(CSSELR_EL1, 3, 2, 0, 0, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(PAR_EL1, 3, 0, 7, 4, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                  \
    X(ESR_EL12, 3, 5, 5, 2, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                 \
    X(AFSR0_EL12, 3, 5, 5, 1, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(AFSR1_EL12, 3, 5, 5, 1, 1, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(FAR_EL12, 3, 5, 6, 0, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                 \
    X(VBAR_EL12, 3, 5, 12, 0, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(CPACR_EL12, 3, 5, 1, 0, 2, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(SMCR_EL12, 3, 5, 1, 2, 6, HV_VCPU_HAS_SME, HV_VCPU_ALL_BITS)                                 \
    X(SMPRI_EL1, 3, 0, 1, 2, 4, HV_VCPU_HAS_SME, HV_VCPU_ALL_BITS)                                 \
    X(FPMR, 3, 3, 4, 4, 2, HV_VCPU_HAS_FPMR, HV_VCPU_ALL_BITS)                                     \
    X(RGSR_EL1, 3, 0, 1, 0, 5, HV_VCPU_HAS_MTE, HV_VCPU_ALL_BITS)                                  \
    X(GCR_EL1, 3, 0, 1, 0, 6, HV_VCPU_HAS_MTE, HV_VCPU_ALL_BITS)                                   \
    X(TFSR_EL12, 3, 5, 5, 6, 0, HV_VCPU_HAS_MTE, HV_VCPU_ALL_BITS)                                 \
    X(TFSRE0_EL1, 3, 0, 5, 6, 1, HV_VCPU_HAS_MTE, HV_VCPU_ALL_BITS)                                \
    X(GCSPR_EL0, 3, 3, 2, 5, 1, HV_VCPU_HAS_GCS, HV_VCPU_ALL_BITS)                                 \
    X(GCSPR_EL12, 3, 5, 2, 5, 1, HV_VCPU_HAS_GCS, HV_VCPU_ALL_BITS)                                \
    X(GCSCRE0_EL1, 3, 0, 2, 5, 2, HV_VCPU_HAS_GCS, HV_VCPU_ALL_BITS)                               \
    X(GCSCR_EL12, 3, 5, 2, 5, 0, HV_VCPU_HAS_GCS, HV_VCPU_ALL_BITS)                                \
    X(APIAKEYLO_EL1, 3, 0, 2, 1, 0, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(APIAKEYHI_EL1, 3, 0, 2, 1, 1, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(APIBKEYLO_EL1, 3, 0, 2, 1, 2, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(APIBKEYHI_EL1, 3, 0, 2, 1, 3, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(APDAKEYLO_EL1, 3, 0, 2, 2, 0, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(APDAKEYHI_EL1, 3, 0, 2, 2, 1, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(APDBKEYLO_EL1, 3, 0, 2, 2, 2, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(APDBKEYHI_EL1, 3, 0, 2, 2, 3, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(APGAKEYLO_EL1, 3, 0, 2, 3, 0, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(APGAKEYHI_EL1, 3, 0, 2, 3, 1, HV_VCPU_HAS_PAUTH, HV_VCPU_ALL_BITS)                           \
    X(OSDLR_EL1, 2, 0, 1, 3, 4, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                \
    X(MDSCR_EL1, 2, 0, 0, 2, 2, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                \
    X(MAIR_EL12, 3, 5, 10, 2, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(AMAIR_EL12, 3, 5, 10, 3, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                              \
    X(PIRE0_EL12, 3, 5, 10, 2, 2, HV_VCPU_HAS_S1PIE, HV_VCPU_ALL_BITS)                             \
    X(PIR_EL12, 3, 5, 10, 2, 3, HV_VCPU_HAS_S1PIE, HV_VCPU_ALL_BITS)                               \
    X(POR_EL0, 3, 3, 10, 2, 4, HV_VCPU_HAS_S1POE, HV_VCPU_ALL_BITS)                                \
    X(POR_EL12, 3, 5, 10, 2, 4, HV_VCPU_HAS_S1POE, HV_VCPU_ALL_BITS)                               \
    X(TCR2_EL12, 3, 5, 2, 0, 3, HV_VCPU_HAS_TCR2, HV_VCPU_ALL_BITS)                                \
    X(TCR_EL12, 3, 5, 2, 0, 2, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                 \
    X(TTBR0_EL12, 3, 5, 2, 0, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(TTBR1_EL12, 3, 5, 2, 0, 1, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(SCTLR2_EL12, 3, 5, 1, 0, 3, HV_VCPU_HAS_SCTLR2, HV_VCPU_ALL_BITS)                            \
    X(SCTLR_EL12, 3, 5, 1, 0, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(CNTKCTL_EL12, 3, 5, 14, 1, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                            \
    X(CNTVOFF_EL2, 3, 4, 14, 0, 3, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                             \
    X(CNTV_CVAL_EL02, 3, 5, 14, 3, 2, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                          \
    X(CNTV_CTL_EL02, 3, 5, 14, 3, 1, HV_VCPU_HAS_BASE, HV_VCPU_TIMER_BITS)                         \
    X(CNTP_CVAL_EL02, 3, 5, 14, 2, 2, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                          \
    X(CNTP_CTL_EL02, 3, 5, 14, 2, 1, HV_VCPU_HAS_BASE, HV_VCPU_TIMER_BITS)

/*
 * Host: this core's hypervisor set-up (failure mode 9).  Put back on a real wake only, traps
 * before HCR_EL2, which is written through hv_write_hcr() and so is not in the table.
 */
#define HV_VCPU_HOST_REGS(X)                                                                       \
    X(ACTLR_EL2, 3, 4, 1, 0, 1, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                \
    X(TPIDR_EL2, 3, 4, 13, 0, 2, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(VPIDR_EL2, 3, 4, 0, 0, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                \
    X(VMPIDR_EL2, 3, 4, 0, 0, 5, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                               \
    X(CPTR_EL2, 3, 4, 1, 1, 2, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                 \
    X(HSTR_EL2, 3, 4, 1, 1, 3, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                 \
    X(MDCR_EL2, 3, 4, 1, 1, 1, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                 \
    X(HCRX_EL2, 3, 4, 1, 2, 2, HV_VCPU_HAS_HCX, HV_VCPU_ALL_BITS)                                  \
    X(HFGRTR_EL2, 3, 4, 1, 1, 4, HV_VCPU_HAS_FGT, HV_VCPU_ALL_BITS)                                \
    X(HFGWTR_EL2, 3, 4, 1, 1, 5, HV_VCPU_HAS_FGT, HV_VCPU_ALL_BITS)                                \
    X(HFGITR_EL2, 3, 4, 1, 1, 6, HV_VCPU_HAS_FGT, HV_VCPU_ALL_BITS)                                \
    X(HDFGRTR_EL2, 3, 4, 3, 1, 4, HV_VCPU_HAS_FGT, HV_VCPU_ALL_BITS)                               \
    X(HDFGWTR_EL2, 3, 4, 3, 1, 5, HV_VCPU_HAS_FGT, HV_VCPU_ALL_BITS)                               \
    X(HFGRTR2_EL2, 3, 4, 3, 1, 2, HV_VCPU_HAS_FGT2, HV_VCPU_ALL_BITS)                              \
    X(HFGWTR2_EL2, 3, 4, 3, 1, 3, HV_VCPU_HAS_FGT2, HV_VCPU_ALL_BITS)                              \
    X(HFGITR2_EL2, 3, 4, 3, 1, 7, HV_VCPU_HAS_FGT2, HV_VCPU_ALL_BITS)                              \
    X(HDFGRTR2_EL2, 3, 4, 3, 1, 0, HV_VCPU_HAS_FGT2, HV_VCPU_ALL_BITS)                             \
    X(HDFGWTR2_EL2, 3, 4, 3, 1, 1, HV_VCPU_HAS_FGT2, HV_VCPU_ALL_BITS)                             \
    X(VTCR_EL2, 3, 4, 2, 1, 2, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                 \
    X(VTTBR_EL2, 3, 4, 2, 1, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)                                \
    X(VSESR_EL2, 3, 4, 5, 2, 3, HV_VCPU_HAS_RAS, HV_VCPU_ALL_BITS)                                 \
    X(VDISR_EL2, 3, 4, 12, 1, 1, HV_VCPU_HAS_RAS, HV_VCPU_ALL_BITS)                                \
    X(VM_TMR_FIQ_ENA_EL2, 3, 5, 15, 1, 3, HV_VCPU_HAS_VM_TMR, HV_VCPU_ALL_BITS)                    \
    X(AGTCNTRDIR_EL1, 3, 1, 15, 1, 5, HV_VCPU_HAS_CNT_RDIR, HV_VCPU_ALL_BITS)                      \
    X(AGTCNTRDIR_EL12, 3, 4, 15, 14, 6, HV_VCPU_HAS_CNT_RDIR, HV_VCPU_ALL_BITS)                    \
    X(CNTHCTL_EL2, 3, 4, 14, 1, 0, HV_VCPU_HAS_BASE, HV_VCPU_ALL_BITS)

enum hv_vcpu_reg {
#define X(name, op0, op1, crn, crm, op2, needs, bits) HV_VCPU_REG_##name,
    HV_VCPU_GUEST_REGS(X) HV_VCPU_GUEST_REG_COUNT,
    HV_VCPU_HOST_FIRST = HV_VCPU_GUEST_REG_COUNT - 1, /* the host's numbers follow on */
    HV_VCPU_HOST_REGS(X) HV_VCPU_REG_COUNT,
#undef X
};

#define HV_VCPU_MAX_DBG 16

enum hv_vcpu_refusal {
    HV_VCPU_OK = 0,
    HV_VCPU_REFUSE_NESTED,    /* a nested guest's or virtual EL2's state is not covered */
    HV_VCPU_REFUSE_SVE,       /* SVE registers may hold live data */
    HV_VCPU_REFUSE_STREAMING, /* SME streaming mode or ZA is on */
    HV_VCPU_REFUSE_FP,        /* EL2 may not read the SIMD registers */
    HV_VCPU_REFUSE_IRQS_ON,   /* interrupts are not masked */
};

struct hv_vcpu_snapshot {
    unsigned long long reg[HV_VCPU_REG_COUNT];
    unsigned long long dbgbvr[HV_VCPU_MAX_DBG], dbgbcr[HV_VCPU_MAX_DBG];
    unsigned long long dbgwvr[HV_VCPU_MAX_DBG], dbgwcr[HV_VCPU_MAX_DBG];
    unsigned long long has;   /* the features the save used (failure mode 6) */
    unsigned long long hcr;   /* host */
    unsigned long long actlr; /* guest, through hv_guest_actlr_*() */
    unsigned long long oslk;  /* the guest's OS lock */
    unsigned long long fpcr, fpsr;
    unsigned int brps, wrps;
    unsigned int valid;
    unsigned char simd[32 * 16] __attribute__((aligned(16)));
};

/* Failure mode 1.  svcr is only meaningful with HV_VCPU_HAS_SME. */
static inline enum hv_vcpu_refusal hv_vcpu_refusal(unsigned long long has, int nested,
                                                   unsigned long long svcr, int irqs_masked)
{
    if (!irqs_masked)
        return HV_VCPU_REFUSE_IRQS_ON;
    if (nested)
        return HV_VCPU_REFUSE_NESTED;
    if (has & HV_VCPU_HAS_SVE)
        return HV_VCPU_REFUSE_SVE;
    if ((has & HV_VCPU_HAS_SME) && (svcr & 3))
        return HV_VCPU_REFUSE_STREAMING;
    if (!(has & HV_VCPU_HAS_FP))
        return HV_VCPU_REFUSE_FP;
    return HV_VCPU_OK;
}

/* Index of the first difference found, or -1.  Past the table: the parts it does not list. */
enum hv_vcpu_diff {
    HV_VCPU_DIFF_DEBUG = HV_VCPU_REG_COUNT,
    HV_VCPU_DIFF_ACTLR,
    HV_VCPU_DIFF_OSLK,
    HV_VCPU_DIFF_FP,
    HV_VCPU_DIFF_HCR,
    HV_VCPU_DIFF_SHAPE, /* not the same set of registers */
};

static inline unsigned long long hv_vcpu_reg_bits(unsigned int i)
{
    static const unsigned long long bits[] = {
#define X(name, op0, op1, crn, crm, op2, needs, bits) bits,
        HV_VCPU_GUEST_REGS(X) HV_VCPU_HOST_REGS(X)
#undef X
    };
    return i < HV_VCPU_REG_COUNT ? bits[i] : 0;
}

static inline const char *hv_vcpu_reg_name(int i)
{
    static const char *const names[] = {
#define X(name, op0, op1, crn, crm, op2, needs, bits) #name,
        HV_VCPU_GUEST_REGS(X) HV_VCPU_HOST_REGS(X)
#undef X
            "debug registers",
        "ACTLR_EL1",
        "OS lock",
        "SIMD registers",
        "HCR_EL2",
        "feature set",
    };
    return i >= 0 && i <= HV_VCPU_DIFF_SHAPE ? names[i] : "nothing";
}

static inline int hv_vcpu_snapshot_diff(const struct hv_vcpu_snapshot *a,
                                        const struct hv_vcpu_snapshot *b)
{
    if (a->has != b->has || a->brps != b->brps || a->wrps != b->wrps)
        return HV_VCPU_DIFF_SHAPE;
    for (unsigned int i = 0; i < HV_VCPU_REG_COUNT; i++)
        if ((a->reg[i] ^ b->reg[i]) & hv_vcpu_reg_bits(i))
            return (int)i;
    for (unsigned int i = 0; i < HV_VCPU_MAX_DBG; i++)
        if ((i < a->brps && (a->dbgbvr[i] != b->dbgbvr[i] || a->dbgbcr[i] != b->dbgbcr[i])) ||
            (i < a->wrps && (a->dbgwvr[i] != b->dbgwvr[i] || a->dbgwcr[i] != b->dbgwcr[i])))
            return HV_VCPU_DIFF_DEBUG;
    if (a->actlr != b->actlr)
        return HV_VCPU_DIFF_ACTLR;
    if (a->oslk != b->oslk)
        return HV_VCPU_DIFF_OSLK;
    if (a->fpcr != b->fpcr || a->fpsr != b->fpsr)
        return HV_VCPU_DIFF_FP;
    for (unsigned int i = 0; i < sizeof(a->simd); i++)
        if (a->simd[i] != b->simd[i])
            return HV_VCPU_DIFF_FP;
    if (a->hcr != b->hcr)
        return HV_VCPU_DIFF_HCR;
    return -1;
}

/* hv_vcpu_snapshot.c, at EL2, on the core itself, with interrupts masked */
enum hv_vcpu_refusal hv_vcpu_snapshot_save(struct hv_vcpu_snapshot *s);
int hv_vcpu_snapshot_restore_guest(struct hv_vcpu_snapshot *s);
int hv_vcpu_snapshot_restore_host(const struct hv_vcpu_snapshot *s);
/* Overwrites what restore_guest() puts back, and the host's registers EL2 can run without. */
void hv_vcpu_snapshot_clobber(const struct hv_vcpu_snapshot *s);
/* Save, clobber, restore, save again and compare; -1 if all came back, else what did not. */
enum hv_vcpu_refusal hv_vcpu_snapshot_rehearse(struct hv_vcpu_snapshot *s,
                                               struct hv_vcpu_snapshot *after, int *diff);

#endif
