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

	/* Shift args: (base_va, op, arg0, arg1, arg2, cpu_slot_1based) */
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
	ldp	x13, x14, [sp, #0x80]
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

.Lscrub_gexit:
	mov	x1, xzr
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
 * Offset 0x0400: Safe GL2 abort handler with owner-scoped spinlock release
 * and full callee-saved register / GL1 exception context restoration.
 */
.org GL2_FTPM_ABORT_OFF
.globl gl2_ftpm_abort
gl2_ftpm_abort:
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

	mov	x0, #-14		/* -EFAULT */
	b	.Lrestore_and_exit

.Labort_bare:
	/*
	 * No active GL2 entry frame: ELR_GL1/SPSR_GL1 describe a fault inside
	 * GL2 itself, so gexit would return into a GL2 N:-- code page in
	 * normal EL2. Halt here instead.
	 */
	wfe
	b	.Labort_bare

/*
 * Offset 0x0800: 2 KiB-aligned GL2 vector table for VBAR_GL1.
 */
.org GL2_FTPM_VECTORS_OFF
.globl gl2_ftpm_vectors
gl2_ftpm_vectors:
	.rept 16
	b	gl2_ftpm_abort
	.balign 0x80
	.endr
