/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "gl2_ftpm_abi.h"

#define GEXIT .long 0x00201400

/*
 * Self-contained position-independent GL2 entry stub.
 * Mapped in SPRR slot 0 (G:RX, N:--) at offset 0x0000 of the carveout.
 * All data/state/ro/mailbox/stack addresses are derived PC-relatively from
 * gl2_ftpm_code_base so the monitor works at any kernel virtual address.
 */
.section .entry, "ax"
.balign 0x4000

.globl gl2_ftpm_code_base
gl2_ftpm_code_base:

/*
 * Offset 0x0000: One-shot per-CPU GL2 initialization entry.
 *   x0 = per-CPU GL2 stack top inside [CODE + STACKS_OFF, CODE + TOTAL_SIZE]
 *   x1 = if nonzero, lock SPRR_CONFIG (LOCK_CONFIG | LOCK_KERNEL_PERM)
 */
.globl gl2_ftpm_setup
gl2_ftpm_setup:
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	movk	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	add	x10, x9, x10
	movz	x11, #(GL2_FTPM_TOTAL_SIZE >> 16), lsl #16
	movk	x11, #(GL2_FTPM_TOTAL_SIZE & 0xffff)
	add	x11, x9, x11
	cmp	x0, x10
	b.lo	.Lsetup_bad
	cmp	x0, x11
	b.hi	.Lsetup_bad
	tst	x0, #0xf
	b.ne	.Lsetup_bad

	mov	sp, x0

	/* Point VBAR_GL1, GXF_ABORT_EL1, and GXF_ENTER_EL1 at fixed GL2 handlers */
	add	x10, x9, #GL2_FTPM_VECTORS_OFF
	msr	s3_6_c15_c10_2, x10	/* VBAR_GL1 */
	add	x10, x9, #GL2_FTPM_ABORT_OFF
	msr	s3_6_c15_c8_2, x10	/* GXF_ABORT_EL1 */
	add	x10, x9, #GL2_FTPM_ENTRY_OFF
	msr	s3_6_c15_c8_1, x10	/* GXF_ENTER_EL1 */

	/* Optionally lock SPRR_CONFIG + KERNEL_PERM while keeping USER_PERM unlocked */
	cbz	x1, 1f
	mrs	x10, s3_6_c15_c1_0	/* SPRR_CONFIG_EL1 */
	orr	x10, x10, #0x2		/* LOCK_CONFIG (bit 1) */
	orr	x10, x10, #0x20		/* LOCK_KERNEL_PERM (bit 5) */
	msr	s3_6_c15_c1_0, x10
1:
	isb
	mov	x0, #0
	mov	x9, xzr
	mov	x10, xzr
	mov	x11, xzr
	GEXIT

.Lsetup_bad:
	mov	x0, #-22		/* -EINVAL */
	mov	x9, xzr
	mov	x10, xzr
	mov	x11, xzr
	GEXIT

/*
 * Offset 0x0080: Fixed GL2 opcode switchboard (sole GXF_ENTER_EL1 target).
 *   x0 = opcode (GL2_FTPM_OP_*)
 *   x1 = arg0
 *   x2 = arg1
 *   x3 = arg2
 * Returns int64_t status/length in x0; scrubs scratch registers on gexit.
 */
.org GL2_FTPM_ENTRY_OFF
.globl gl2_ftpm_entry
gl2_ftpm_entry:
	stp	x29, x30, [sp, #-16]!
	stp	x25, x26, [sp, #-16]!
	stp	x23, x24, [sp, #-16]!
	stp	x21, x22, [sp, #-16]!
	stp	x19, x20, [sp, #-16]!

	/* Preserve GL1 exception context across C execution */
	mrs	x20, s3_6_c15_c10_3	/* SPSR_GL1 */
	mrs	x21, s3_6_c15_c10_4	/* ASPSR_GL1 */
	mrs	x22, s3_6_c15_c10_5	/* ESR_GL1 */
	mrs	x23, s3_6_c15_c10_6	/* ELR_GL1 */
	mrs	x24, s3_6_c15_c10_7	/* FAR_GL1 */

	/* Shift args: (base_va, op, arg0, arg1, arg2) */
	mov	x4, x3
	mov	x3, x2
	mov	x2, x1
	mov	x1, x0
	adrp	x0, gl2_ftpm_code_base

	bl	gl2_ftpm_dispatch

	msr	s3_6_c15_c10_3, x20	/* SPSR_GL1 */
	msr	s3_6_c15_c10_4, x21	/* ASPSR_GL1 */
	msr	s3_6_c15_c10_5, x22	/* ESR_GL1 */
	msr	s3_6_c15_c10_6, x23	/* ELR_GL1 */
	msr	s3_6_c15_c10_7, x24	/* FAR_GL1 */

	ldp	x19, x20, [sp], #16
	ldp	x21, x22, [sp], #16
	ldp	x23, x24, [sp], #16
	ldp	x25, x26, [sp], #16
	ldp	x29, x30, [sp], #16

	/* Scrub caller-saved scratch registers before returning to normal EL2 */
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
 * Offset 0x0100: Safe GL2 abort handler.
 */
.org GL2_FTPM_ABORT_OFF
.globl gl2_ftpm_abort
gl2_ftpm_abort:
	mov	x0, #-14		/* -EFAULT */
	isb
	GEXIT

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
