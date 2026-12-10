/* SPDX-License-Identifier: MIT */

#ifndef HV_SW_VEL2_H
#define HV_SW_VEL2_H

#include "exception.h"
#include "hv.h"
#include "types.h"

/*
 * Software Virtual-EL2 (FEAT_NV2 emulation) for ARMv8.4 Apple Silicon SoCs
 * without hardware FEAT_NV2 (e.g., M1 / T8103).
 *
 * Keeps L1 guest RAM marked RW+XN in L0 Stage-2 and lazily shadows sensitive
 * 16 KiB L1 code pages into an EL2 shadow pool where EL2-sensitive instructions
 * (CurrentEL, ERET, EL2 / EL12 / EL02 sysregs, SP_EL1, AT, non-VHE NV1 EL1, and
 * Current-EL VBAR entry points) are rewritten to MOVZ #8 or HVC #0x5630..0x5633.
 * L2 VMs run under 4 KiB Shadow Stage-2 (hv_shadow_s2.c) directly on orig_pa
 * with zero rewriting and native M1 execution speed.
 */

#define SW_VEL2_HVC_IMM_ERET   0x5630U
#define SW_VEL2_HVC_IMM_SYSREG 0x5631U
#define SW_VEL2_HVC_IMM_NV1    0x5632U
#define SW_VEL2_HVC_IMM_VBAR   0x5633U

void hv_sw_vel2_init(void);
void hv_sw_vel2_cpu_arm(int cpu);
void hv_sw_vel2_disarm(void);
bool hv_sw_vel2_active(void);

/* Track per-CPU V_HCR.E2H transitions (flushes shadow pages on global 0 <-> nonzero). */
void hv_sw_vel2_set_cpu_e2h(int cpu, bool e2h);

/* Track L1 active VBAR changes (virtual address in L1's current Stage-1 regime). */
void hv_sw_vel2_note_vbar(u64 vbar_va);

/* Switch L0 Stage-2 root across non-VM EL1 child drops (V_HCR.VM=0, VMID 255). */
void hv_sw_vel2_enter_nonvm_child(void);
void hv_sw_vel2_exit_nonvm_child(u64 l1_vttbr);

/* Stage-2 fault & HVC trap handlers for L1 Virtual EL2. */
bool hv_sw_vel2_handle_iabt(struct exc_info *ctx);
bool hv_sw_vel2_handle_dabt(struct exc_info *ctx, bool *advance_elr_out);
bool hv_sw_vel2_handle_hvc(struct exc_info *ctx);

/*
 * Resolve true backing RAM PA & writability for hv_shadow_s2.c so L2 VMs always
 * see untouched orig_pa with RW permissions (never shadow exec_pa or clean RO+X).
 * When is_write is true and l1_ipa is tracked by SW-vEL2, evicts the L1 shadow.
 */
void hv_sw_vel2_resolve_l0_ram(u64 l1_ipa, bool is_write, struct hv_pt_hw_info *l0);

void hv_sw_vel2_stats(u64 *shadows_out, u64 *tracked_out, u64 *iabt_out, u64 *dabt_out,
                      u64 *hvc_out, u64 *flushes_out);

#endif /* HV_SW_VEL2_H */
