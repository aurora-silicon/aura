/* SPDX-License-Identifier: MIT */

#ifndef TPM_GUEST_H
#define TPM_GUEST_H

#include "../build/build_cfg.h"

#include "types.h"

/*
 * TPM_GUEST (EAC-SEP phase P1, docs/tpm-guest.md): aura's Stage 2 stays resident at EL2 and runs
 * the next stage (U-Boot, then GRUB and Linux) as a FEAT_NV2 guest at virtual EL2 under a stage 2
 * of its own, and offers it a TPM 2.0 on the TCG TIS memory-mapped interface. Development builds
 * only (TPM_GUEST=1, which needs CHAINLOADING=1); a build without it carries none of this.
 *
 * Nothing in the files every build compiles calls into here: the hooks are linker wraps
 * (--wrap=..., Makefile) of kboot_prepare_dt, kboot_boot, mmu_shutdown, the allocator, the console
 * and the reset paths, so the default image stays byte-for-byte what it was.
 */

#ifndef TPM_GUEST_TIS_BASE
/* No device in any J413/J473 ADT (26.6.2, 27.2, 27.2.1, 27.3) nor in the T8112 Linux DT; inside
 * the 0x2_0000_0000 + 2 GiB device window U-Boot maps for T8112. Checked again at boot against
 * this Mac's ADT (tpmg_tis_window_free). */
#define TPM_GUEST_TIS_BASE 0x250000000UL
#endif
#define TPMG_TIS_SIZE 0x5000UL /* five 4 KiB localities; only locality 0 serves the guest */

#ifdef TPM_GUEST

/* Set once the boot CPU has entered the guest. */
extern volatile bool tpmg_live;
/* HCR_EL2 bits nv2_enter_os adds for the guest (TPMG_SAMPLE: FMO, for aura's sampling timer). */
extern u64 tpmg_guest_hcr_extra;
/* TPMG_SAMPLE: CNTPCT deadline nv2_enter_os arms aura's EL2 timer with (once), or 0. */
extern u64 tpmg_guest_timer_cval;

/* SCTLR_EL1 with only its RES1 bits: MMU, caches and alignment checks off, as out of reset. */
#define TPMG_SCTLR_EL1_MMU_OFF 0x30d00800UL

/* Called from nv2.c's trap handler */
bool tpmg_s2_abort(u64 *regs, bool instruction);
bool tpmg_psci_smc(u64 *regs);
bool tpmg_handle_wfi(void);
/* nv2.c: a synchronous exception for the OS at its virtual EL2 vector */
void nv2_inject_guest(u64 esr, u64 far);
/* nv2.c: the EL2 state of a guest entry (smoke runs, TPMG_SMOKE) */
void nv2_tpmg_el2_setup(void);
/* nv2_asm.S: run EL1 code at virtual EL2 until it issues hvc #1 (ctx layout there) */
void nv2_probe_call(u64 *ctx);
void nv2_probe_ret(void);

/* tpm_guest_asm.S: the smoke-run guest (TPMG_SMOKE), copied into guest RAM to run */
extern char tpmg_smoke_stub_start[], tpmg_smoke_stub_entry[], tpmg_smoke_stub_end[];

/* tpm_guest_asm.S */
extern char tpmg_vectors[];
void tpmg_switch_stack(u64 sp, void (*fn)(int), int arg) __attribute__((noreturn));

#endif

#endif
