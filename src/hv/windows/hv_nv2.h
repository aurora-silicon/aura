/* SPDX-License-Identifier: MIT */

#ifndef HV_NV2_H
#define HV_NV2_H

#include "exception.h"
#include "types.h"

/*
 * Windows HV FEAT_NV2 nested virtualization support (Apple M5 / T8142).
 *
 * Runs Mu, winload.efi, hvloader.dll, and Windows Hyper-V (hvaa64.exe) at
 * virtual EL2 (physical EL1 with HCR_EL2.NV|NV2), and runs Hyper-V's Root
 * Partition and WSL2 Linux VMs as L2 guests under a 4 KiB Shadow Stage-2 MMU
 * and hardware GICv3 List Registers.
 */

/* Result of handling an exception while an L2/EL1 child is running. */
enum hv_nv2_child_res {
    HV_NV2_NOT_HANDLED = 0,  /* Let Aura's standard EL1 handler run */
    HV_NV2_RESUME_NOADV = 1, /* Handled; return to child/L1 without advancing ELR */
    HV_NV2_RESUME_ADV = 2,   /* Handled; advance ELR by 4 and return */
    HV_NV2_EMULATE_L0 = 3,   /* L2 accessed an L0-trapped IPA (l1_ipa_out set) */
};

/* Global init in hv_init() (allocates per-CPU VNCR/AVNCR pages + shadow S2 pool). */
void hv_nv2_init(void);

/* Per-CPU arming right before entering guest on BSP and secondary APs. */
void hv_nv2_cpu_arm(void);

/* Firmware-requested disarm on BSP before OS launch (drops Virtual EL2 -> EL1). */
bool hv_nv2_cpu_disarm(void);
bool hv_nv2_was_disarmed(void);
u64 hv_nv2_query_caps(void);

/* State queries for current CPU / global NV2 arm state. */
bool hv_nv2_cpu_armed(void);
bool hv_nv2_any_armed(void);
bool hv_nv2_cpu_in_child(void);
bool hv_nv2_cpu_in_vm(void);
bool hv_nv2_cpu_in_vel2(void);
bool hv_nv2_cpu_has_vm_state(void);
u64 hv_nv2_current_vttbr(void);

/* Synchronous exception hooks called from hv_exc_sync(). */
enum hv_nv2_child_res hv_nv2_handle_child_sync(struct exc_info *ctx, u64 *l1_ipa_out);
bool hv_nv2_handle_l1_eret(struct exc_info *ctx);
bool hv_nv2_handle_l1_sysreg(struct exc_info *ctx, u64 esr);
bool hv_nv2_handle_l1_nv1_sysreg(struct exc_info *ctx, u64 esr);
bool hv_nv2_handle_l1_hvc(struct exc_info *ctx);

/*
 * Asynchronous exit helpers called from hv_exc_irq() / hv_exc_fiq() / hv_exc_serr().
 * kind: 1 = IRQ, 2 = FIQ, 3 = SError.
 */
void hv_nv2_child_exit_async(struct exc_info *ctx, int kind);

/*
 * Handle a hardware GICv3 maintenance IRQ (type == 0) while a Stage-2 VM child
 * is running. Returns true if it was purely a stripped-HW LR deactivation and
 * L2 can resume directly; false if L1 must be notified (PPI 25).
 */
bool hv_nv2_handle_child_maint_irq(void);
bool hv_nv2_child_check_maint_fiq(bool *handled_out);

/*
 * Check if L1's own EL2 timer deadline or L2's CNTV/CNTP timer is firing
 * while a VM child is running (called from hv_exc_fiq()).
 * Returns true if L2 must exit to L1 with an IRQ (kind = 1).
 */
bool hv_nv2_child_check_timers_fiq(void);

/*
 * After Aura re-arms its own host tick (hv_arm_tick / hv_arm_wfi_wake) while
 * an L2 VM is active, update saved_host_cval and keep the earlier of Aura's
 * host deadline and L1's EL2 timer deadline programmed on SYS_CNTHP_EL2.
 */
void hv_nv2_child_sync_tick(void);

/*
 * Check if an L1 interrupt (PPI/SPI/SGI) is deliverable on this CPU's
 * software GICv3 CPU interface (used to decide whether a child must exit on
 * FIQ/IPI/WFI wake).
 */
bool hv_nv2_l1_has_pending_irq(void);

/*
 * Refresh level-sensitive L1 virtual PPIs (PPI 25 vGIC maintenance, PPI 17/18
 * L2 timers saved in VNCR) on this CPU's software GICv3 CPU interface.
 */
void hv_nv2_l1_gic_refresh(void);

/* Fast-path helpers for top-of-hv_exc_sync() (no hv_get_context / lock). */
bool hv_nv2_fast_cntpct_allowed(void);
bool hv_nv2_fast_ctr_read(u64 *val_out);

/*
 * Compute L1's virtual GICv3 maintenance / timer PPI status and report stats
 * once per second alongside hv_report_t8142_el2_acct().
 */
void hv_nv2_report(void);

/* Read sanitized Group-3 ID register (CRm 1..7) for virtual EL2 / L2. */
u64 hv_nv2_idreg(unsigned crm, unsigned op2);
/* Safe CCSIDR_EL1 / CSSELR_EL1 helpers avoiding Apple Silicon absent-cache EL1 faults. */
u64 hv_nv2_read_ccsidr_pub(bool faulted);
u64 hv_nv2_read_csselr_pub(void);
void hv_nv2_write_csselr_pub(u64 val);
/* Software L2 VA -> IPA/PA walk via L2 Stage-1 + L1 Stage-2 + L0 Stage-2 (flush-proof). */
bool hv_nv2_translate_l2_va_sw(u64 va, bool s1_only, bool write, int el, u64 *out);
u64 hv_nv2_translate_l2_va(u64 va, bool write);
u64 hv_nv2_translate_l2_insn_sw(u64 va, bool is_el0);

/* External hooks implemented in hv_exc.c for trap-all GICv3 CPU interface. */
void hv_t8152_gic_restore_ich_only(void);
void hv_t8152_gic_reset_for_el1(void);
bool hv_t8152_gic_deactivate_hw(u32 intid);
void hv_t8152_gic_set_ppi_level(u32 intid, bool asserted);
void hv_gic_cpuif_sync_vi(void);
bool hv_t8152_gic_has_deliverable(void);
bool hv_t8152_gic_ppi_enabled_pub(u64 cpu, u32 intid);
bool hv_t8152_gic_ppi_active_pub(u64 cpu, u32 intid);
void hv_t8152_gic_timer_guest_write_pub(bool physical, bool control_write);
u64 hv_t8152_gic_timer_guest_read_pub(bool physical, bool control, u64 value);

#endif
