/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "gl2_ftpm_abi.h"

#define GEXIT .long 0x00201400

/*
 * Self-contained position-independent GL2 entry stub.
 * Mapped in SPRR slot 0 (G:RX, N:--) at offset 0x0000 of the carveout.
 * All data/state/ro/mailbox/stack addresses are derived PC-relatively from
 * gl2_ftpm_code_base so the monitor works at any kernel virtual address.
 *
 * Security invariants enforced in assembly:
 *  - Interrupts (DAIF) are masked immediately on every GL2 entry.
 *  - Per-CPU 16 KiB GL2 stacks are assigned strictly from hardware MPIDR_EL1
 *    affinity inside GL2 (never trusting caller-supplied stack pointers).
 *  - SPRR_CONFIG_EL1 (LOCK_CONFIG | LOCK_KERNEL_PERM) is unconditionally
 *    locked on setup.
 *  - Full callee-saved register state (x19..x30) and GL1 exception registers
 *    are saved on the GL2 stack with the frame pointer in TPIDR_GL1 so any
 *    unexpected abort cleanly releases an owned spinlock, restores caller
 *    state, scrubs x1..x18, and returns -EFAULT via gexit.
 */
.section .entry, "ax"
.balign 0x4000

.globl gl2_ftpm_code_base
gl2_ftpm_code_base:

/*
 * Offset 0x0000: Per-CPU GL2 initialization entry (safe for boot and S2R wake).
 * Ignores caller-supplied registers; resolves CPU slot from hardware MPIDR_EL1.
 */
.globl gl2_ftpm_setup
gl2_ftpm_setup:
	msr	daifset, #0xf

	/* Verify hardware Guarded Mode (GL2) */
	mrs	x9, s3_6_c15_c8_0	/* GXF_STATUS_EL1 */
	tbz	x9, #0, .Lsetup_eperm

	adrp	x9, gl2_ftpm_code_base
	add	x12, x9, #GL2_FTPM_STATE_OFF

	/* Verify STATE magic */
	ldr	w10, [x12, #GL2_STATE_OFF_MAGIC]
	movz	x11, #(GL2_FTPM_STATE_MAGIC & 0xffff)
	movk	x11, #(GL2_FTPM_STATE_MAGIC >> 16), lsl #16
	cmp	w10, w11
	b.ne	.Lsetup_eio

	/* Read masked hardware MPIDR_EL1 affinity (Aff3|Aff2|Aff1|Aff0) */
	mrs	x10, mpidr_el1
	movz	x11, #0xffff
	movk	x11, #0x00ff, lsl #16
	movk	x11, #0x00ff, lsl #32
	and	x10, x10, x11

	/* Acquire st->cpu_table_lock */
	add	x13, x12, #GL2_STATE_OFF_CPU_LOCK
	mov	w14, #1
1:	ldaxr	w15, [x13]
	cbnz	w15, 2f
	stxr	w15, w14, [x13]
	cbnz	w15, 1b
	b	3f
2:	wfe
	b	1b
3:
	/* Scan st->cpu_mpidr[0..31] for matching MPIDR or first empty slot */
	add	x14, x12, #GL2_STATE_OFF_CPU_MPIDR
	mov	x15, #0			/* index i */
	mov	x16, #-1		/* first empty slot */
	mov	x17, #-1		/* matched slot */
4:	cmp	x15, #GL2_FTPM_MAX_CPUS
	b.hs	6f
	ldr	x18, [x14, x15, lsl #3]
	cmp	x18, x10
	b.eq	5f
	cmn	x18, #1			/* empty == 0xffffffffffffffff */
	b.ne	7f
	cmn	x16, #1
	b.ne	7f
	mov	x16, x15
	b	7f
5:	mov	x17, x15
	b	6f
7:	add	x15, x15, #1
	b	4b
6:
	cmn	x17, #1
	b.ne	8f
	/* Not pre-registered: claim first empty slot */
	cmn	x16, #1
	b.eq	.Lsetup_erange_unlock
	mov	x17, x16
	str	x10, [x14, x17, lsl #3]
8:
	/* Release st->cpu_table_lock */
	stlr	wzr, [x13]
	sev

	/* Compute private per-CPU 16 KiB stack top: base + STACKS_OFF + (slot+1)*16KiB */
	movz	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	movk	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	add	x10, x9, x10
	add	x17, x17, #1
	add	x10, x10, x17, lsl #GL2_FTPM_CPU_STACK_SHIFT
	mov	sp, x10

	/* Clear abort frame pointer */
	msr	s3_6_c15_c10_1, xzr	/* TPIDR_GL1 */

	/* Point VBAR_GL1, GXF_ABORT_EL1, and GXF_ENTER_EL1 at fixed GL2 handlers */
	add	x10, x9, #GL2_FTPM_VECTORS_OFF
	msr	s3_6_c15_c10_2, x10	/* VBAR_GL1 */
	add	x10, x9, #GL2_FTPM_ABORT_OFF
	msr	s3_6_c15_c8_2, x10	/* GXF_ABORT_EL1 */
	add	x10, x9, #GL2_FTPM_ENTRY_OFF
	msr	s3_6_c15_c8_1, x10	/* GXF_ENTER_EL1 */

	/* Unconditionally lock SPRR_CONFIG + KERNEL_PERM while keeping USER_PERM unlocked */
	mrs	x10, s3_6_c15_c1_0	/* SPRR_CONFIG_EL1 */
	orr	x10, x10, #0x2		/* LOCK_CONFIG (bit 1) */
	orr	x10, x10, #0x20		/* LOCK_KERNEL_PERM (bit 5) */
	msr	s3_6_c15_c1_0, x10
	isb

	mov	x0, #0
	b	.Lscrub_gexit

.Lsetup_erange_unlock:
	stlr	wzr, [x13]
	sev
	mov	x0, #-34		/* -ERANGE */
	b	.Lscrub_gexit

.Lsetup_eperm:
	mov	x0, #-1			/* -EPERM */
	b	.Lscrub_gexit

.Lsetup_eio:
	mov	x0, #-5			/* -EIO */
	b	.Lscrub_gexit

/*
 * Offset 0x0200: Fixed GL2 opcode switchboard (sole GXF_ENTER_EL1 target).
 *   x0 = opcode (GL2_FTPM_OP_*)
 *   x1 = arg0
 *   x2 = arg1
 *   x3 = arg2
 * Returns int64_t status/length in x0; scrubs scratch registers on gexit.
 */
.org GL2_FTPM_ENTRY_OFF
.globl gl2_ftpm_entry
gl2_ftpm_entry:
	cmp	x0, #GL2_PPL_OP_INFO
	b.hs	gl2_ppl_fast_entry

	msr	daifset, #0xf

	sub	sp, sp, #144
	stp	x19, x20, [sp, #0x00]
	stp	x21, x22, [sp, #0x10]
	stp	x23, x24, [sp, #0x20]
	stp	x25, x26, [sp, #0x30]
	stp	x27, x28, [sp, #0x40]
	stp	x29, x30, [sp, #0x50]

	/* Preserve GL1 exception context on GL2 stack so abort recovery works cleanly */
	mrs	x9,  s3_6_c15_c10_3	/* SPSR_GL1 */
	mrs	x10, s3_6_c15_c10_4	/* ASPSR_GL1 */
	mrs	x11, s3_6_c15_c10_5	/* ESR_GL1 */
	mrs	x12, s3_6_c15_c10_6	/* ELR_GL1 */
	mrs	x13, s3_6_c15_c10_7	/* FAR_GL1 */
	stp	x9,  x10, [sp, #0x60]
	stp	x11, x12, [sp, #0x70]
	stp	x13, xzr, [sp, #0x80]

	/* Record active frame pointer in TPIDR_GL1 for abort unwinding */
	mov	x9, sp
	msr	s3_6_c15_c10_1, x9	/* TPIDR_GL1 */

	/* Enable Data Independent Timing (PSTATE.DIT) when supported; gexit restores caller PSTATE */
	mrs	x9, id_aa64pfr0_el1
	ubfx	x9, x9, #48, #4
	cbz	x9, 1f
	mov	x9, #(1 << 24)
	msr	s3_3_c4_c2_5, x9	/* DIT */
1:
	isb

	/* Compute 1-based CPU slot from GL2 stack address */
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	movk	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	add	x10, x9, x10
	mov	x11, sp
	sub	x11, x11, x10
	lsr	x5, x11, #GL2_FTPM_CPU_STACK_SHIFT
	add	x5, x5, #1

	/* Shift args: (base_va, op, arg0, arg1, arg2, cpu_slot_1based, &out_x1) */
	add	x6, sp, #0x88
	mov	x4, x3
	mov	x3, x2
	mov	x2, x1
	mov	x1, x0
	mov	x0, x9

	bl	gl2_ftpm_dispatch

	/* Disarm abort frame pointer before restoring context */
	msr	s3_6_c15_c10_1, xzr	/* TPIDR_GL1 */
	isb

.Lrestore_and_exit:
	ldp	x9,  x10, [sp, #0x60]
	ldp	x11, x12, [sp, #0x70]
	ldp	x13, x1,  [sp, #0x80]	/* x13 = FAR_GL1, x1 = out_x1 (0 for fTPM/abort) */
	msr	s3_6_c15_c10_3, x9	/* SPSR_GL1 */
	msr	s3_6_c15_c10_4, x10	/* ASPSR_GL1 */
	msr	s3_6_c15_c10_5, x11	/* ESR_GL1 */
	msr	s3_6_c15_c10_6, x12	/* ELR_GL1 */
	msr	s3_6_c15_c10_7, x13	/* FAR_GL1 */

	ldp	x19, x20, [sp, #0x00]
	ldp	x21, x22, [sp, #0x10]
	ldp	x23, x24, [sp, #0x20]
	ldp	x25, x26, [sp, #0x30]
	ldp	x27, x28, [sp, #0x40]
	ldp	x29, x30, [sp, #0x50]
	add	sp, sp, #144
	b	.Lscrub_x2_gexit

.Lscrub_gexit:
	mov	x1, xzr
.Lscrub_x2_gexit:
	mov	x2, xzr
	mov	x3, xzr
	mov	x4, xzr
	mov	x5, xzr
	mov	x6, xzr
	mov	x7, xzr
	mov	x8, xzr
	mov	x9, xzr
	mov	x10, xzr
	mov	x11, xzr
	mov	x12, xzr
	mov	x13, xzr
	mov	x14, xzr
	mov	x15, xzr
	mov	x16, xzr
	mov	x17, xzr
	mov	x18, xzr
	isb
	GEXIT

/*
 * Offset 0x0400: Safe GL2 abort handler and VBAR_GL1 exception forwarder.
 *  - Active GL2 call abort (TPIDR_GL1 != 0): owner-scoped lock release,
 *    restore callee-saved & GL1 exception context, return -EFAULT.
 *  - Guarded-mode fault without frame (ASPSR_GL1.GUARDED == 1): halt.
 *  - Normal-EL2/EL0 exception routed to VBAR_GL1 (ASPSR_GL1.GUARDED == 0):
 *    record diagnostic telemetry in ro and transparently forward to the
 *    matching Linux VBAR_EL1 + vec_off vector via GEXIT with ELR/SPSR/ESR/FAR
 *    intact and x0..x30 completely preserved.
 */
.org GL2_FTPM_ABORT_OFF
.globl gl2_ftpm_abort
gl2_ftpm_abort:
	msr	daifset, #0xf
	stp	x9, x10, [sp, #-16]!
	mov	x10, #0x200		/* default EL2h sync offset */

gl2_ftpm_vec_common:
	msr	daifset, #0xf
	mrs	x9, s3_6_c15_c10_1	/* TPIDR_GL1 */
	cbz	x9, .Labort_bare
	msr	s3_6_c15_c10_1, xzr
	isb
	mov	sp, x9

	/* Release st->lock and wipe scratch buffers ONLY if owned by this CPU slot */
	adrp	x0, gl2_ftpm_code_base
	movz	x11, #(GL2_FTPM_STACKS_OFF & 0xffff)
	movk	x11, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	add	x11, x0, x11
	sub	x1, x9, x11
	lsr	x1, x1, #GL2_FTPM_CPU_STACK_SHIFT
	add	x1, x1, #1		/* this CPU's 1-based slot */

	bl	gl2_ftpm_abort_cleanup

	str	xzr, [sp, #0x88]	/* clear out_x1 on abort */
	mov	x0, #-14		/* -EFAULT */
	b	.Lrestore_and_exit

.Labort_bare:
	str	x11, [sp, #-16]!
	mrs	x11, s3_6_c15_c10_4	/* ASPSR_GL1 */
	tbnz	x11, #0, .Labort_halt	/* fault inside GL2 -> halt */

	/* Record diagnostic telemetry in RO view */
	adrp	x9, gl2_ftpm_code_base
	add	x9, x9, #GL2_FTPM_RO_OFF
	mrs	x11, s3_6_c15_c10_5	/* ESR_GL1 */
	str	x11, [x9, #GL2_RO_OFF_TRAP_ESR]
	mrs	x11, s3_6_c15_c10_6	/* ELR_GL1 */
	str	x11, [x9, #GL2_RO_OFF_TRAP_ELR]
	ldr	x11, [x9, #GL2_RO_OFF_TRAP_CNT]
	add	x11, x11, #1
	str	x11, [x9, #GL2_RO_OFF_TRAP_CNT]

	/* Copy hardware exception state from GL1 regs to EL1(VHE EL2) regs */
	mrs	x11, s3_6_c15_c10_6	/* ELR_GL1 -> ELR_EL1 */
	msr	elr_el1, x11
	mrs	x11, s3_6_c15_c10_3	/* SPSR_GL1 -> SPSR_EL1 */
	msr	spsr_el1, x11
	mrs	x11, s3_6_c15_c10_5	/* ESR_GL1 -> ESR_EL1 */
	msr	esr_el1, x11
	mrs	x11, s3_6_c15_c10_7	/* FAR_GL1 -> FAR_EL1 */
	msr	far_el1, x11

	/* Target Linux VBAR_EL1 + vec_off (x10) in normal EL2h with DAIF masked */
	mrs	x11, vbar_el1
	add	x11, x11, x10
	msr	s3_6_c15_c10_6, x11	/* ELR_GL1 = Linux vector */
	msr	s3_6_c15_c10_4, xzr	/* ASPSR_GL1 = 0 (normal EL2) */
	mrs	x9, currentel
	mov	x11, #0x3c1		/* DAIF | SPx */
	orr	x11, x11, x9		/* CurrentEL | DAIF | SPx (0x3c9) */
	mrs	x9, sctlr_el1
	tbnz	x9, #23, 1f		/* SPAN == 1 -> leave PAN=0 */
	orr	x11, x11, #(1 << 22)	/* SPAN == 0 -> set PSTATE.PAN=1 */
1:
	msr	s3_6_c15_c10_3, x11	/* SPSR_GL1 */

	ldr	x11, [sp], #16
	ldp	x9, x10, [sp], #16
	isb
	GEXIT

.Labort_halt:
	wfe
	b	.Labort_halt

/*
 * Offset 0x0600: Pre-OS direct call entry for U-Boot EFI_TCG2_PROTOCOL.
 * Permanently refuses (-EPERM) once SPRR_CONFIG_EL1 is non-zero (OS boot).
 * Calling convention: int64_t fn(uint64_t op, uint64_t arg0, uint64_t arg1, uint64_t arg2)
 */
.org GL2_FTPM_PREOS_OFF
.globl gl2_ftpm_preos_entry
gl2_ftpm_preos_entry:
	cmp	x0, #GL2_PPL_OP_INFO
	b.hs	.Lpreos_eperm
	mrs	x9, s3_6_c15_c1_0	/* SPRR_CONFIG_EL1 */
	cbnz	x9, .Lpreos_eperm

	/* Switch to private pre-OS stack (slot 0 top) while preserving caller SP & x19..x30 */
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	movk	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	add	x10, x9, x10
	add	x10, x10, #GL2_FTPM_CPU_STACK_SIZE

	mov	x11, sp
	mov	sp, x10
	sub	sp, sp, #144
	stp	x19, x20, [sp, #0x00]
	stp	x21, x22, [sp, #0x10]
	stp	x23, x24, [sp, #0x20]
	stp	x25, x26, [sp, #0x30]
	stp	x27, x28, [sp, #0x40]
	stp	x29, x30, [sp, #0x50]
	stp	x11, x18, [sp, #0x60]	/* preserve caller SP and platform reg x18 (U-Boot gd) */
	stp	xzr, xzr, [sp, #0x70]

	/* (base_va, op, arg0, arg1, arg2, cpu_slot=1, &out_x1) */
	add	x6, sp, #0x70
	mov	x5, #1
	mov	x4, x3
	mov	x3, x2
	mov	x2, x1
	mov	x1, x0
	mov	x0, x9
	bl	gl2_ftpm_dispatch

	ldp	x11, x18, [sp, #0x60]
	ldp	x29, x30, [sp, #0x50]
	ldp	x27, x28, [sp, #0x40]
	ldp	x25, x26, [sp, #0x30]
	ldp	x23, x24, [sp, #0x20]
	ldp	x21, x22, [sp, #0x10]
	ldp	x19, x20, [sp, #0x00]
	mov	sp, x11
	ret

.Lpreos_eperm:
	mov	x0, #-1
	ret

/*
 * Offset 0x0800: 2 KiB-aligned GL2 vector table for VBAR_GL1.
 * Each of the 16 vectors preserves caller registers and passes its exact
 * vector offset (0x000..0x780) in x10 so normal-EL2/EL0 exceptions forward
 * 1-to-1 to Linux's VBAR_EL1 + vec_off.
 */
.macro gl2_vec off
	.balign 0x80
	msr	daifset, #0xf
	stp	x9, x10, [sp, #-16]!
	mov	x10, #\off
	b	gl2_ftpm_vec_common
.endm

.org GL2_FTPM_VECTORS_OFF
.globl gl2_ftpm_vectors
gl2_ftpm_vectors:
	gl2_vec 0x000
	gl2_vec 0x080
	gl2_vec 0x100
	gl2_vec 0x180
	gl2_vec 0x200
	gl2_vec 0x280
	gl2_vec 0x300
	gl2_vec 0x380
	gl2_vec 0x400
	gl2_vec 0x480
	gl2_vec 0x500
	gl2_vec 0x580
	gl2_vec 0x600
	gl2_vec 0x680
	gl2_vec 0x700
	gl2_vec 0x780

/*
 * Fast-path GL2 entry for Open-PPL opcodes (op >= GL2_PPL_OP_INFO).
 *
 * Uses the exact same 144-byte stack frame layout as gl2_ftpm_entry so
 * gl2_ftpm_abort -> .Lrestore_and_exit unwinds seamlessly on any faulting
 * caller VA, while skipping PSTATE.DIT toggling, ESR/FAR save-restore,
 * normal-path MSR *_GL1 rewrites (untouched when no abort occurs), and
 * redundant pre-GEXIT ISB barriers.
 */
.section .text, "ax"
.balign 16
.globl gl2_ppl_fast_entry
gl2_ppl_fast_entry:
	msr	daifset, #0xf

	sub	sp, sp, #144
	stp	x19, x20, [sp, #0x00]
	stp	x21, x22, [sp, #0x10]
	stp	x23, x24, [sp, #0x20]
	stp	x25, x26, [sp, #0x30]
	stp	x27, x28, [sp, #0x40]
	stp	x29, x30, [sp, #0x50]

	/* Save return context solely for abort recovery via .Lrestore_and_exit */
	mrs	x9,  s3_6_c15_c10_3	/* SPSR_GL1 */
	mrs	x10, s3_6_c15_c10_4	/* ASPSR_GL1 */
	mrs	x12, s3_6_c15_c10_6	/* ELR_GL1 */
	stp	x9,  x10, [sp, #0x60]
	stp	xzr, x12, [sp, #0x70]
	stp	xzr, xzr, [sp, #0x80]

	mov	x9, sp
	msr	s3_6_c15_c10_1, x9	/* TPIDR_GL1 = active abort frame */

	/* Compute 1-based CPU slot from hardware-assigned GL2 stack address */
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	movk	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	add	x10, x9, x10
	mov	x11, sp
	sub	x11, x11, x10
	lsr	x5, x11, #GL2_FTPM_CPU_STACK_SHIFT
	add	x5, x5, #1

	/* (base_va, op, arg0, arg1, arg2, cpu_slot_1based, &out_x1) */
	add	x6, sp, #0x88
	mov	x4, x3
	mov	x3, x2
	mov	x2, x1
	mov	x1, x0
	mov	x0, x9

	bl	gl2_ppl_entry_dispatch

	/* Disarm abort frame pointer; GEXIT synchronizes context on return */
	msr	s3_6_c15_c10_1, xzr	/* TPIDR_GL1 */

	ldr	x1, [sp, #0x88]		/* out_x1 */
	ldp	x19, x20, [sp, #0x00]
	ldp	x21, x22, [sp, #0x10]
	ldp	x23, x24, [sp, #0x20]
	ldp	x25, x26, [sp, #0x30]
	ldp	x27, x28, [sp, #0x40]
	ldp	x29, x30, [sp, #0x50]
	add	sp, sp, #144

	mov	x2, xzr
	mov	x3, xzr
	mov	x4, xzr
	mov	x5, xzr
	mov	x6, xzr
	mov	x7, xzr
	mov	x8, xzr
	mov	x9, xzr
	mov	x10, xzr
	mov	x11, xzr
	mov	x12, xzr
	mov	x13, xzr
	mov	x14, xzr
	mov	x15, xzr
	mov	x16, xzr
	mov	x17, xzr
	mov	x18, xzr
	GEXIT
