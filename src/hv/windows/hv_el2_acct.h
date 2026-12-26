/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_EL2_ACCT_H
#define HV_WINDOWS_EL2_ACCT_H

/*
 * Causes for the per-CPU EL2 time accounting in hv_exc.c; see
 * docs/windows-el2-accounting.md.  Plain defines because hv_asm.S passes each
 * vector's default cause to hv_el2_enter() before the C handler runs.
 */
#define HV_EL2_TICK   0 /* host CNTHP FIQ: periodic tick or WFI wake expiry */
#define HV_EL2_IRQ    1 /* IRQ vector, guest timer/IPI FIQ, ICC_* sites */
#define HV_EL2_ABS    2 /* other absent-register emulation (PMCCNTR, ...) */
#define HV_EL2_VEC    3 /* guest exception passed through a redirected vector */
#define HV_EL2_SYNC   4 /* every other synchronous trap, and SError */
#define HV_EL2_WFI    5 /* guest WFI held at EL2 */
#define HV_EL2_LOCK   6 /* waiting for bhl; never a stay's own cause */
#define HV_EL2_CAUSES 7

/*
 * Zero-spill assembly sysreg fastpath enable bits in hv_sysreg_fastpath_flags
 * (shared between hv.c and hv_asm.S).
 */
#define HV_FASTPATH_APPLE_PMC0_BIT  0 /* IMPDEF PMCCNTR_EL0 -> SYS_IMP_APL_PMC0 (unlocked) */
#define HV_FASTPATH_ARCH_IDREGS_BIT 1 /* ESR_EC_MSR ID_AA64{PFR0,DFR0,MMFR0}_EL1 (non-NV2) */
#define HV_FASTPATH_SW_PMCCNTR_BIT  2 /* ESR_EC_MSR PMCCNTR_EL0 -> get_ticks() (locked) */
#define HV_FASTPATH_CNTP_RO_BIT     3 /* ESR_EC_MSR CNTP_{TVAL,CVAL}_EL0 reads (non-NV2) */
#define HV_FASTPATH_CNTVCT_BIT      4 /* ESR_EC_MSR CNTVCT_EL0 -> get_ticks()-CNTVOFF (non-NV2) */
#define HV_FASTPATH_TICKS_ALIAS_BIT 5 /* get_ticks() uses scaled CNTVCT_ALIAS_EL0 + offset */

/* Per-CPU mode in hv_cntpct_fastpath_cpu[cpu] for trapped CNTPCT_EL0 reads. */
#define HV_CNTPCT_FASTPATH_OFF    0
#define HV_CNTPCT_FASTPATH_DIRECT 1 /* mrs CNTPCT_EL0 */
#define HV_CNTPCT_FASTPATH_ALIAS  2 /* scaled CNTVCT_ALIAS_EL0 + timer_windows_offset */

#endif
