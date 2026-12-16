/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "gl2_ftpm_abi.h"

#define GEXIT .long 0x00201400

#ifdef GL2_PTMON_BLOB
/*
 * What gl2_ftpm_entry keeps on the GL2 stack for the length of a call:
 * x19-x30, GL1 exception context, saved caller (TTBR0_EL1, TCR_EL1), and
 * the live-frame sentinel. An exception inside the monitor overwrites GL1
 * context, so the abort stub unwinds to this frame and restores caller
 * TTBR0_EL1 and TCR_EL1 before returning -EFAULT.
 *
 * Layout from sp at entry to gl2_ftpm_dispatch (total = 160 bytes):
 *   [sp +  0] FAR_GL1          [sp +  8] GL2_FRAME_LIVE
 *   [sp + 16] caller_ttbr0     [sp + 24] caller_tcr
 *   [sp + 32] ESR_GL1          [sp + 40] ELR_GL1
 *   [sp + 48] SPSR_GL1         [sp + 56] ASPSR_GL1
 *   [sp + 64..159] x19..x30
 */
#define GL2_FRAME_SIZE			160
#define GL2_FRAME_LIVE			0x474c3246	/* "GL2F" */

/* Fixed offsets inside struct gl2_pt_state (verified by _Static_assert in C) */
#define GL2_PT_OFF_MON_TTBR0		0x10
#define GL2_PT_OFF_MON_TCR_CLR		0x18
#define GL2_PT_OFF_MON_TCR_SET		0x20
#define GL2_PT_OFF_SETUP_CPU_MASK	0x28
#else
/*
 * What gl2_ftpm_entry keeps on the GL2 stack for the length of a call: x19-x30
 * and the GL1 exception context of the genter. An exception taken inside the
 * monitor overwrites that context, and the abort stub returns from this copy.
 */
#define GL2_FRAME_SIZE	144
#define GL2_FRAME_LIVE	0x474c3246	/* "GL2F" */
#endif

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
 *   x0 = top of this CPU's GL2 stack slot: a multiple of
 *        GL2_FTPM_CPU_STACK_SIZE inside (CODE + STACKS_OFF, CODE + TOTAL_SIZE]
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
	/* A top at the bottom of STACKS would put the stack in MAILBOX. */
	cmp	x0, x10
	b.ls	.Lsetup_bad
	cmp	x0, x11
	b.hi	.Lsetup_bad
	/* The abort stub finds the slot, so the frame, by rounding sp up. */
	tst	x0, #(GL2_FTPM_CPU_STACK_SIZE - 1)
	b.ne	.Lsetup_bad

	mov	sp, x0

#ifdef GL2_PTMON_BLOB
	/* Register cpu_id = ((sp - stacks_base) >> 12) - 1 in pt->setup_cpu_mask */
	sub	x12, x0, x10
	lsr	x12, x12, #12
	sub	x12, x12, #1
	mov	w13, #1
	lsl	w13, w13, w12
	movz	x14, #(GL2_PT_STATE_OFF >> 16), lsl #16
	movk	x14, #(GL2_PT_STATE_OFF & 0xffff)
	add	x14, x9, x14
	add	x14, x14, #GL2_PT_OFF_SETUP_CPU_MASK
.Lsetup_reg_loop:
	ldaxr	w15, [x14]
	orr	w15, w15, w13
	stlxr	w12, w15, [x14]
	cbnz	w12, .Lsetup_reg_loop
#endif

	/* Point VBAR_GL1, GXF_ABORT_EL1, and GXF_ENTER_EL1 at fixed GL2 handlers */
	add	x10, x9, #GL2_FTPM_VECTORS_OFF
	msr	s3_6_c15_c10_2, x10	/* VBAR_GL1 */
	add	x10, x9, #GL2_FTPM_ABORT_OFF
	msr	s3_6_c15_c8_2, x10	/* GXF_ABORT_EL1 */
	add	x10, x9, #GL2_FTPM_ENTRY_OFF
	msr	s3_6_c15_c8_1, x10	/* GXF_ENTER_EL1 */

#ifdef GL2_PTMON_BLOB
	/*
	 * Optionally lock SPRR_CONFIG:
	 *   x1 == 0: unlocked
	 *   x1 == 1: LOCK_CONFIG (bit 2) | LOCK_KERNEL_PERM (bit 5) [fTPM compat]
	 *   x1 >= 2: LOCK_CONFIG (bit 2) | LOCK_USER_PERM (bit 4) | LOCK_KERNEL_PERM (bit 5)
	 */
	cbz	x1, 1f
	mrs	x10, s3_6_c15_c1_0	/* SPRR_CONFIG_EL1 */
	orr	x10, x10, #0x4		/* LOCK_CONFIG (bit 2, sticky) */
	orr	x10, x10, #0x20		/* LOCK_KERNEL_PERM (bit 5) */
	cmp	x1, #2
	b.lo	2f
	orr	x10, x10, #0x10		/* LOCK_USER_PERM (bit 4) */
2:
	msr	s3_6_c15_c1_0, x10
1:
	isb
	mov	x0, #0
	mov	x9, xzr
	mov	x10, xzr
	mov	x11, xzr
	mov	x12, xzr
	mov	x13, xzr
	mov	x14, xzr
	mov	x15, xzr
#else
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
#endif
	GEXIT

.Lsetup_bad:
	mov	x0, #-22		/* -EINVAL */
	mov	x9, xzr
	mov	x10, xzr
	mov	x11, xzr
	GEXIT

#ifdef GL2_PTMON_BLOB
/*
 * Offset 0x0100: Fixed GL2 opcode switchboard (sole GXF_ENTER_EL1 target).
 *   x0 = opcode (GL2_FTPM_OP_* / GL2_PT_OP_*)
 *   x1..x5 = arg0..arg4
 * Returns int64_t status in x0 and uint64_t aux value in x1; scrubs x2-x18.
 */
.org GL2_FTPM_ENTRY_OFF
.globl gl2_ftpm_entry
gl2_ftpm_entry:
	b	.Lgl2_entry_body

/*
 * Offset 0x0200: GL2 abort handler, also the target of every GL2 vector.
 * Unwinds to the entry frame, rolls back any in-progress adopt and releases
 * per-CPU/state locks, restores original caller TTBR0_EL1 & TCR_EL1, and
 * returns -EFAULT (x0 = -14, x1 = 0).
 */
.org GL2_FTPM_ABORT_OFF
.globl gl2_ftpm_abort
gl2_ftpm_abort:
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	movk	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	add	x10, x9, x10
	movz	x11, #(GL2_FTPM_TOTAL_SIZE >> 16), lsl #16
	movk	x11, #(GL2_FTPM_TOTAL_SIZE & 0xffff)
	add	x11, x9, x11
	mov	x12, sp
	cmp	x12, x10
	b.ls	.Labort_dead
	cmp	x12, x11
	b.hi	.Labort_dead
	add	x12, x12, #(GL2_FTPM_CPU_STACK_SIZE - 1)
	and	x12, x12, #~(GL2_FTPM_CPU_STACK_SIZE - 1)
	sub	x12, x12, #GL2_FRAME_SIZE
	mov	sp, x12
	ldr	x13, [sp, #8]
	movz	x14, #(GL2_FRAME_LIVE >> 16), lsl #16
	movk	x14, #(GL2_FRAME_LIVE & 0xffff)
	cmp	x13, x14
	b.ne	.Labort_dead

	mov	x0, x9
	bl	gl2_ftpm_abort_cleanup
	mov	x0, #-14		/* -EFAULT */
	mov	x1, xzr
	b	.Lgl2_return

.Labort_dead:
	b	.Labort_dead

/*
 * Full entry prologue and exit epilogue (sits in [0x0270, 0x0800) before the
 * 2 KiB-aligned vector table).
 */
.Lgl2_entry_body:
	/*
	 * Mask all asynchronous exceptions (D, A, I, F) immediately on GL2
	 * entry so SError or Debug cannot interrupt the prologue/epilogue
	 * outside GL2_FRAME_LIVE. GEXIT restores caller PSTATE from SPSR_GL1.
	 */
	msr	daifset, #0xf

	stp	x29, x30, [sp, #-16]!
	stp	x27, x28, [sp, #-16]!
	stp	x25, x26, [sp, #-16]!
	stp	x23, x24, [sp, #-16]!
	stp	x21, x22, [sp, #-16]!
	stp	x19, x20, [sp, #-16]!

	/* Preserve GL1 exception context and caller TTBR0_EL1 / TCR_EL1 */
	mrs	x20, s3_6_c15_c10_3	/* SPSR_GL1 */
	mrs	x21, s3_6_c15_c10_4	/* ASPSR_GL1 */
	mrs	x22, s3_6_c15_c10_5	/* ESR_GL1 */
	mrs	x23, s3_6_c15_c10_6	/* ELR_GL1 */
	mrs	x24, s3_6_c15_c10_7	/* FAR_GL1 */
	mrs	x26, ttbr0_el1
	mrs	x27, tcr_el1
	stp	x20, x21, [sp, #-16]!
	stp	x22, x23, [sp, #-16]!
	stp	x26, x27, [sp, #-16]!	/* [sp + 16] after next push = caller_ttbr0 */
	movz	x25, #(GL2_FRAME_LIVE >> 16), lsl #16
	movk	x25, #(GL2_FRAME_LIVE & 0xffff)
	stp	x24, x25, [sp, #-16]!	/* last: the frame is whole from here */

	/*
	 * Switch TTBR0_EL1 to the monitor's own immutable physical/frame-table
	 * tables (when configured in STATE). No TLBI needed: entries are nG=1
	 * under reserved mon_asid with SPRR G:RW, N:--.
	 */
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_PT_STATE_OFF >> 16), lsl #16
	movk	x10, #(GL2_PT_STATE_OFF & 0xffff)
	add	x10, x9, x10
	ldr	x11, [x10, #GL2_PT_OFF_MON_TTBR0]
	cbz	x11, .Lmon_ttbr0_skip
	ldr	x12, [x10, #GL2_PT_OFF_MON_TCR_CLR]
	ldr	x13, [x10, #GL2_PT_OFF_MON_TCR_SET]
	bic	x14, x27, x12
	orr	x14, x14, x13
	cmp	x14, x27
	b.eq	.Lmon_tcr_same
	/*
	 * Break-before-make when caller TCR_EL1 differs from mon_tcr:
	 * disable TTBR0 walks (EPD0=1), install mon_ttbr0, install mon_tcr,
	 * and flush local EL2&0 TLB if any non-EPD0 geometry bit changed.
	 */
	eor	x15, x14, x27
	orr	x12, x27, #0x80
	msr	tcr_el1, x12
	isb
	msr	ttbr0_el1, x11
	isb
	msr	tcr_el1, x14
	isb
	bic	x15, x15, #0x80
	cbz	x15, .Lmon_ttbr0_skip
	dsb	nsh
	tlbi	alle2
	dsb	nsh
	isb
	b	.Lmon_ttbr0_skip
.Lmon_tcr_same:
	msr	ttbr0_el1, x11
	isb
.Lmon_ttbr0_skip:

	/* Shift args: (base, op, arg0, arg1, arg2, arg3, arg4, &caller_ttbr0) */
	add	x7, sp, #16
	mov	x6, x5
	mov	x5, x4
	mov	x4, x3
	mov	x3, x2
	mov	x2, x1
	mov	x1, x0
	mov	x0, x9

	bl	gl2_ftpm_dispatch

.Lgl2_return:
	str	xzr, [sp, #8]		/* the frame is no longer live */
	ldp	x24, x25, [sp], #16	/* FAR_GL1, live */
	ldp	x26, x27, [sp], #16	/* caller_ttbr0 (may be updated by SWITCH_USER_ROOT), caller_tcr */

	/* Restore caller TCR_EL1 and TTBR0_EL1 if monitor TTBR0 is configured */
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_PT_STATE_OFF >> 16), lsl #16
	movk	x10, #(GL2_PT_STATE_OFF & 0xffff)
	add	x10, x9, x10
	ldr	x11, [x10, #GL2_PT_OFF_MON_TTBR0]
	cbz	x11, .Lmon_ttbr0_restored
	mrs	x12, tcr_el1
	cmp	x12, x27
	b.eq	.Lmon_tcr_restored
	/*
	 * Break-before-make restoring caller TCR_EL1 and TTBR0_EL1:
	 * set EPD0=1, install caller TTBR0_EL1, install caller TCR_EL1,
	 * and flush local EL2&0 TLB if TG0/T0SZ/A1 changed.
	 */
	eor	x15, x12, x27
	orr	x13, x12, #0x80
	msr	tcr_el1, x13
	isb
	msr	ttbr0_el1, x26
	isb
	msr	tcr_el1, x27
	isb
	bic	x15, x15, #0x80
	cbz	x15, .Lmon_ttbr0_restored
	dsb	nsh
	tlbi	alle2
	dsb	nsh
	isb
	b	.Lmon_ttbr0_restored
.Lmon_tcr_restored:
	msr	ttbr0_el1, x26
.Lmon_ttbr0_restored:

	ldp	x22, x23, [sp], #16
	ldp	x20, x21, [sp], #16
	msr	s3_6_c15_c10_3, x20	/* SPSR_GL1 */
	msr	s3_6_c15_c10_4, x21	/* ASPSR_GL1 */
	msr	s3_6_c15_c10_5, x22	/* ESR_GL1 */
	msr	s3_6_c15_c10_6, x23	/* ELR_GL1 */
	msr	s3_6_c15_c10_7, x24	/* FAR_GL1 */

	ldp	x19, x20, [sp], #16
	ldp	x21, x22, [sp], #16
	ldp	x23, x24, [sp], #16
	ldp	x25, x26, [sp], #16
	ldp	x27, x28, [sp], #16
	ldp	x29, x30, [sp], #16

	/* Scrub caller-saved scratch registers (x0=rc, x1=aux returned by dispatch) */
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
 * Offset 0x0500: Bootloader reset-vector GL2 entry for secondary CPU start
 * and deep-sleep wake (never reachable from an armed kernel: GXF_ENTER_EL1
 * is switched to GL2_FTPM_ENTRY_OFF and locked before GEXIT).
 *
 * Entered via genter from gl2_ptmon_reset_trampoline with:
 *   x0 = cpu_id (0..GL2_FTPM_MAX_CPUS - 1)
 *   MMU on (TTBR1 = kernel_root_pa, TTBR0 = mon_ttbr0), SPRR locked (all),
 *   GXF_CONFIG_EL1 = EN.
 */
.org GL2_FTPM_RESET_OFF
.globl gl2_ftpm_reset_entry
gl2_ftpm_reset_entry:
	cmp	x0, #GL2_FTPM_MAX_CPUS
	b.hs	.Lreset_dead
	mov	x20, x0
	adrp	x19, gl2_ftpm_code_base

	/* Set SP to top of this CPU's 4 KiB GL2 stack slot */
	movz	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	movk	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	add	x10, x19, x10
	add	x11, x20, #1
	lsl	x11, x11, #12
	add	sp, x10, x11

	/* Register cpu_id in pt->setup_cpu_mask */
	mov	w13, #1
	lsl	w13, w13, w20
	movz	x14, #(GL2_PT_STATE_OFF >> 16), lsl #16
	movk	x14, #(GL2_PT_STATE_OFF & 0xffff)
	add	x14, x19, x14
	add	x14, x14, #GL2_PT_OFF_SETUP_CPU_MASK
.Lreset_reg_loop:
	ldaxr	w15, [x14]
	orr	w15, w15, w13
	stlxr	w12, w15, [x14]
	cbnz	w12, .Lreset_reg_loop

	/* Allocate 64-byte struct gl2_pt_cpu_start_req on stack and validate */
	sub	sp, sp, #64
	mov	x0, x19
	mov	x1, x20
	mov	x2, sp
	bl	gl2_ftpm_reset_dispatch
	cbnz	x0, .Lreset_dead

	/* Install validated kernel start state, leave mon_ttbr0, GEXIT to entry_va */
	ldp	x1, x2, [sp, #0]	/* kernel_root_pa, tcr_el1 */
	ldp	x3, x4, [sp, #16]	/* mair_el1, sctlr_el1 */
	ldp	x5, x6, [sp, #32]	/* vbar_el1, entry_va */
	ldr	x0, [sp, #48]		/* context_arg -> x0 for kernel entry */
	add	sp, sp, #64

	msr	vttbr_el2, xzr
	msr	ttbr0_el1, xzr
	msr	ttbr1_el1, x1
	msr	mair_el1, x3
	msr	tcr_el1, x2
	msr	vbar_el1, x5
	msr	sctlr_el1, x4
	msr	s3_6_c15_c10_6, x6	/* ELR_GL1 = req.entry_va */
	mov	x9, #0x3c9		/* EL2h, DAIF masked */
	msr	s3_6_c15_c10_3, x9	/* SPSR_GL1 */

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
	mov	x19, xzr
	mov	x20, xzr
	mov	x21, xzr
	mov	x22, xzr
	mov	x23, xzr
	mov	x24, xzr
	mov	x25, xzr
	mov	x26, xzr
	mov	x27, xzr
	mov	x28, xzr
	mov	x29, xzr
	mov	x30, xzr
	isb
	GEXIT

.Lreset_dead:
	wfe
	b	.Lreset_dead
#else /* !GL2_PTMON_BLOB: fTPM-only monitor */
/*
 * Offset 0x0100: Fixed GL2 opcode switchboard (sole GXF_ENTER_EL1 target).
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
	stp	x27, x28, [sp, #-16]!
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
	stp	x20, x21, [sp, #-16]!
	stp	x22, x23, [sp, #-16]!
	movz	x25, #(GL2_FRAME_LIVE >> 16), lsl #16
	movk	x25, #(GL2_FRAME_LIVE & 0xffff)
	stp	x24, x25, [sp, #-16]!	/* last: the frame is whole from here */

	/* Shift args: (base_va, op, arg0, arg1, arg2) */
	mov	x4, x3
	mov	x3, x2
	mov	x2, x1
	mov	x1, x0
	adrp	x0, gl2_ftpm_code_base

	bl	gl2_ftpm_dispatch

.Lgl2_return:
	str	xzr, [sp, #8]		/* the frame is no longer live */
	ldp	x24, x25, [sp], #16
	ldp	x22, x23, [sp], #16
	ldp	x20, x21, [sp], #16
	msr	s3_6_c15_c10_3, x20	/* SPSR_GL1 */
	msr	s3_6_c15_c10_4, x21	/* ASPSR_GL1 */
	msr	s3_6_c15_c10_5, x22	/* ESR_GL1 */
	msr	s3_6_c15_c10_6, x23	/* ELR_GL1 */
	msr	s3_6_c15_c10_7, x24	/* FAR_GL1 */

	ldp	x19, x20, [sp], #16
	ldp	x21, x22, [sp], #16
	ldp	x23, x24, [sp], #16
	ldp	x25, x26, [sp], #16
	ldp	x27, x28, [sp], #16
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
 * Offset 0x0200: GL2 abort handler, also the target of every GL2 vector.
 *
 * ELR_GL1 and SPSR_GL1 now describe the exception, not the genter, so a bare
 * gexit would return into the monitor and take the same exception again.
 * Unwind to the frame gl2_ftpm_entry saved instead, release the state lock if
 * this call holds it, and return -EFAULT to the caller. Without a whole frame
 * for this CPU there is nothing to return to: stop here.
 */
.org GL2_FTPM_ABORT_OFF
.globl gl2_ftpm_abort
gl2_ftpm_abort:
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	movk	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	add	x10, x9, x10
	movz	x11, #(GL2_FTPM_TOTAL_SIZE >> 16), lsl #16
	movk	x11, #(GL2_FTPM_TOTAL_SIZE & 0xffff)
	add	x11, x9, x11
	mov	x12, sp
	cmp	x12, x10
	b.ls	.Labort_dead
	cmp	x12, x11
	b.hi	.Labort_dead
	add	x12, x12, #(GL2_FTPM_CPU_STACK_SIZE - 1)
	and	x12, x12, #~(GL2_FTPM_CPU_STACK_SIZE - 1)
	sub	x12, x12, #GL2_FRAME_SIZE
	mov	sp, x12
	ldr	x13, [sp, #8]
	movz	x14, #(GL2_FRAME_LIVE >> 16), lsl #16
	movk	x14, #(GL2_FRAME_LIVE & 0xffff)
	cmp	x13, x14
	b.ne	.Labort_dead

	mov	x0, x9
	bl	gl2_ftpm_abort_cleanup
	mov	x0, #-14		/* -EFAULT */
	b	.Lgl2_return

.Labort_dead:
	b	.Labort_dead
#endif /* GL2_PTMON_BLOB */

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
