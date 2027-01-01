/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "gl2_ftpm_abi.h"
#ifdef GL2_PTMON_BLOB
#include "gl2_ptmon_abi.h"
#endif

#define GEXIT .long 0x00201400

#ifdef GL2_PTMON_BLOB
/*
 * What gl2_ftpm_entry keeps on the GL2 stack for the length of a call:
 * x19-x30, original (op, arg0, arg1) + entry breadcrumb, GL1 return context
 * (ELR/SPSR/ASPSR), saved caller (TTBR0_EL1, TCR_EL1, TTBR1_EL1), per-call
 * metadata (cpu_id, mon_switched), and the live-frame sentinel.
 * An exception inside the monitor overwrites GL1 context, so the abort stub
 * records the crash record in RO_VIEW, unwinds to this frame, and restores
 * GL1 return context plus caller TTBR0/TCR/TTBR1 before returning -EFAULT.
 *
 * Layout from sp at entry to gl2_ftpm_dispatch (total = 208 bytes):
 *   [sp +   0] diag_cpu_ptr     [sp +   8] GL2_FRAME_LIVE
 *   [sp +  16] caller_ttbr0     [sp +  24] caller_tcr
 *   [sp +  32] caller_ttbr1     [sp +  40] (cpu_id << 32) | mon_switched
 *   [sp +  48] reserved (0)     [sp +  56] ELR_GL1
 *   [sp +  64] SPSR_GL1         [sp +  72] ASPSR_GL1
 *   [sp +  80] orig_op          [sp +  88] orig_arg0
 *   [sp +  96] orig_arg1        [sp + 104] entry_breadcrumb
 *   [sp + 112..207] x19..x30
 */
#define GL2_FRAME_SIZE			208
#define GL2_FRAME_LIVE			0x474c3246	/* "GL2F" */
/*
 * Bitmask of opcodes in 0x0100..0x011F that never access mon_ttbr0 (frame table
 * or RAM linear map): 0x0100 VERSION, 0x0101 GET_CAPS, 0x0102 SET_LAYOUT,
 * 0x010B PARK, 0x010E SET_SCTLR, 0x010F SET_MAIR, 0x0110 SET_HCR,
 * 0x0119 SET_USER_PERM, 0x011C GET_STATS, 0x011D GET_LAST_ERR.
 * In addition, 0x0112 ENTER_GUEST_CTX (x1 == 0) and 0x0113 LEAVE_GUEST_CTX
 * ((x1 & 1) == 0), plus fTPM ops (< 0x0100), never access mon_ttbr0.
 */
#define GL2_PT_NO_MON_TTBR0_MASK_LO	0xC807
#define GL2_PT_NO_MON_TTBR0_MASK_HI	0x3201

/* Fixed offsets inside struct gl2_pt_state (verified by _Static_assert in C) */
#define GL2_PT_OFF_MON_TTBR0		0x10
#define GL2_PT_OFF_MON_TCR_CLR		0x18
#define GL2_PT_OFF_MON_TCR_SET		0x20
#define GL2_PT_OFF_SETUP_CPU_MASK	0x28
#define GL2_PT_OFF_PANIC_ENTRY_VA	0x48
#define GL2_PT_OFF_PANIC_ARG		0x50
#define GL2_PT_OFF_HOST_HCR_EL2		0x78
#define GL2_PT_OFF_HOST_VBAR_EL1	0x88

/* Fixed offsets inside struct gl2_pt_diag_view / gl2_pt_cpu_diag */
#define GL2_DIAG_OFF_CPUS		64
#define GL2_DIAG_CPU_OFF_ENTERED	304
#define GL2_DIAG_CPU_OFF_COMPLETED	312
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
.section .entry.head, "ax"
.balign 0x4000

.globl gl2_ftpm_code_base
gl2_ftpm_code_base:

/*
 * Offset 0x0000: One-shot per-CPU GL2 initialization entry.
 *   x0 = ptmon only: top of this CPU's GL2 stack slot, a multiple of
 *        GL2_FTPM_CPU_STACK_SIZE inside (CODE + STACKS_OFF, CODE + TOTAL_SIZE]
 *   x1 = if nonzero, lock SPRR_CONFIG (LOCK_CONFIG | LOCK_KERNEL_PERM)
 */
.globl gl2_ftpm_setup
gl2_ftpm_setup:
#ifndef GL2_PTMON_BLOB
	msr	daifset, #0xf
#endif
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	movk	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	add	x10, x9, x10
#ifdef GL2_PTMON_BLOB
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

	/* Register the slot immediately below the stack top in pt->setup_cpu_mask */
	sub	x12, x0, x10
	lsr	x12, x12, #GL2_FTPM_CPU_STACK_SHIFT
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
#else
	/*
	 * The standalone fTPM has no Linux CPU-ID dependency. Claim a private
	 * stack by Aff3:Aff2:Aff1:Aff0, including on multi-die systems. Slots
	 * start at zero and are never recycled. Repeated setup therefore finds
	 * the same slot before the first empty entry, even after sleep.
	 */
	mrs	x12, mpidr_el1
	and	x13, x12, #0xffffff
	ubfx	x12, x12, #32, #8
	orr	x12, x13, x12, lsl #32
	orr	x12, x12, #(1 << 31)	/* occupied, even for affinity zero */
	add	x11, x9, #GL2_FTPM_STATE_OFF
	add	x11, x11, #GL2_FTPM_CPU_MAP_OFF
	mov	x13, #0
.Lslot_retry:
	ldaxr	x14, [x11]
	cmp	x14, x12
	b.eq	.Lslot_found
	cbnz	x14, .Lslot_next
	stlxr	w14, x12, [x11]
	cbnz	w14, .Lslot_retry
	b	.Lslot_found
.Lslot_next:
	add	x11, x11, #8
	add	x13, x13, #1
	cmp	x13, #GL2_FTPM_MAX_CPUS
	b.lo	.Lslot_retry
	clrex
	mov	x0, #-34		/* -ERANGE */
	b	.Lslot_exit
.Lslot_found:
	clrex
	add	x13, x13, #1
	add	x10, x10, x13, lsl #GL2_FTPM_CPU_STACK_SHIFT
	mov	sp, x10
#endif

	/* Point VBAR_GL1, GXF_ABORT_EL1, and GXF_ENTER_EL1 at fixed GL2 handlers */
	add	x10, x9, #GL2_FTPM_VECTORS_OFF
	msr	s3_6_c15_c10_2, x10	/* VBAR_GL1 */
	mrs	x11, s3_6_c15_c1_2	/* GXF_CONFIG_EL1 */
	tbnz	x11, #5, 3f		/* LOCK_STICKY already active */
	add	x10, x9, #GL2_FTPM_ABORT_OFF
	msr	s3_6_c15_c8_2, x10	/* GXF_ABORT_EL1 */
	add	x10, x9, #GL2_FTPM_ENTRY_OFF
	msr	s3_6_c15_c8_1, x10	/* GXF_ENTER_EL1 */
3:

	/*
	 * Optionally lock SPRR_CONFIG:
	 *   x1 == 0: unlocked
	 *   x1 == 1: LOCK_CONFIG (bit 2) | LOCK_KERNEL_PERM (bit 5) [fTPM compat]
	 *   x1 >= 2: also lock user permissions in the ptmon image
	 */
	cbz	x1, 1f
	mrs	x10, s3_6_c15_c1_0	/* SPRR_CONFIG_EL1 */
	orr	x10, x10, #0x4		/* LOCK_CONFIG (bit 2, sticky) */
	orr	x10, x10, #0x20		/* LOCK_KERNEL_PERM (bit 5) */
#ifdef GL2_PTMON_BLOB
	cmp	x1, #2
	b.lo	2f
	orr	x10, x10, #0x10		/* LOCK_USER_PERM (bit 4) */
2:
#endif
	msr	s3_6_c15_c1_0, x10
1:
	isb
	mov	x0, #0
#ifndef GL2_PTMON_BLOB
.Lslot_exit:
#endif
	mov	x9, xzr
	mov	x10, xzr
	mov	x11, xzr
	mov	x12, xzr
	mov	x13, xzr
	mov	x14, xzr
	mov	x15, xzr
	GEXIT

#ifdef GL2_PTMON_BLOB
.Lsetup_bad:
	mov	x0, #-22		/* -EINVAL */
	mov	x9, xzr
	mov	x10, xzr
	mov	x11, xzr
	GEXIT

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
 * Hardware ARMv8 FEAT_SHA256 multi-block compressor (248 B, fits in 0x0104..0x0200).
 * void gl2_hib_sha256_hw_blocks(uint32_t state[8], const uint8_t *data,
 *                               uint64_t blocks, const uint32_t k[64],
 *                               uint64_t advance_stride, void *simd_save)
 * Preserves q0..q9 in per-CPU simd_save (160 B + active flag at +168) so
 * gl2_ftpm_abort_cleanup() can restore caller SIMD and scrub v0..v9 on abort.
 */
.arch_extension sha2
.globl gl2_hib_sha256_hw_blocks
.globl gl2_hib_sha256_simd_restore
gl2_hib_sha256_hw_blocks:
	cbz	x2, 9f
	stp	q0, q1, [x5, #0]
	stp	q2, q3, [x5, #32]
	stp	q4, q5, [x5, #64]
	stp	q6, q7, [x5, #96]
	stp	q8, q9, [x5, #128]
	str	x5, [x5, #168]
	ld1	{v0.4s, v1.4s}, [x0]
1:
	ld1	{v4.16b, v5.16b, v6.16b, v7.16b}, [x1]
	add	x1, x1, x4
	rev32	v4.16b, v4.16b
	rev32	v5.16b, v5.16b
	rev32	v6.16b, v6.16b
	rev32	v7.16b, v7.16b
	mov	v2.16b, v0.16b
	mov	v3.16b, v1.16b
	mov	x7, x3
	mov	w6, #4
2:
	ld1	{v8.4s}, [x7], #16
	add	v8.4s, v8.4s, v4.4s
	mov	v9.16b, v2.16b
	sha256h	q2, q3, v8.4s
	sha256h2 q3, q9, v8.4s
	sha256su0 v4.4s, v5.4s
	sha256su1 v4.4s, v6.4s, v7.4s
	ld1	{v8.4s}, [x7], #16
	add	v8.4s, v8.4s, v5.4s
	mov	v9.16b, v2.16b
	sha256h	q2, q3, v8.4s
	sha256h2 q3, q9, v8.4s
	sha256su0 v5.4s, v6.4s
	sha256su1 v5.4s, v7.4s, v4.4s
	ld1	{v8.4s}, [x7], #16
	add	v8.4s, v8.4s, v6.4s
	mov	v9.16b, v2.16b
	sha256h	q2, q3, v8.4s
	sha256h2 q3, q9, v8.4s
	sha256su0 v6.4s, v7.4s
	sha256su1 v6.4s, v4.4s, v5.4s
	ld1	{v8.4s}, [x7], #16
	add	v8.4s, v8.4s, v7.4s
	mov	v9.16b, v2.16b
	sha256h	q2, q3, v8.4s
	sha256h2 q3, q9, v8.4s
	sha256su0 v7.4s, v4.4s
	sha256su1 v7.4s, v5.4s, v6.4s
	subs	w6, w6, #1
	b.ne	2b
	add	v0.4s, v0.4s, v2.4s
	add	v1.4s, v1.4s, v3.4s
	subs	x2, x2, #1
	b.ne	1b
	st1	{v0.4s, v1.4s}, [x0]
	b	8f
gl2_hib_sha256_simd_restore:
	mov	x5, x0
8:
	ldp	q0, q1, [x5, #0]
	ldp	q2, q3, [x5, #32]
	ldp	q4, q5, [x5, #64]
	ldp	q6, q7, [x5, #96]
	ldp	q8, q9, [x5, #128]
	str	xzr, [x5, #168]
9:
	ret
.arch_extension nosha2

/*
 * Offset 0x0200: Direct GXF_ABORT_EL1 entry stub. Tags vector_slot as
 * GL2_PT_VEC_GXF_ABORT (0x10) and branches to the shared abort handler in .text.
 */
.org GL2_FTPM_ABORT_OFF
.globl gl2_ftpm_abort
gl2_ftpm_abort:
	mov	x15, #GL2_PT_VEC_GXF_ABORT
	b	.Lgl2_abort_common

/*
 * Fast 64-byte unrolled 16 KiB PBE page copy (48 B, fits in 0x0208..0x0500
 * alongside the reset-entry body). Zero stack, caller-saved GPRs only.
 */
.globl gl2_hib_copy_page_64
gl2_hib_copy_page_64:
	mov	w2, #(GL2_PT_PAGE_SIZE / 64)
1:
	ldp	x3, x4, [x1], #16
	ldp	x5, x6, [x1], #16
	ldp	x7, x8, [x1], #16
	ldp	x9, x10, [x1], #16
	stp	x3, x4, [x0], #16
	stp	x5, x6, [x0], #16
	stp	x7, x8, [x0], #16
	stp	x9, x10, [x0], #16
	subs	w2, w2, #1
	b.ne	1b
	ret

gl2_ptmon_reset_body:
.Lgl2_reset_body:
	msr	daifset, #0xf
	adrp	x19, gl2_ftpm_code_base

	/* Arm GL2 exception vectors immediately upon entering GL2 */
	add	x10, x19, #GL2_FTPM_VECTORS_OFF
	msr	s3_6_c15_c10_2, x10	/* VBAR_GL1 */
	mrs	x11, s3_6_c15_c1_2	/* GXF_CONFIG_EL1 */
	tbnz	x11, #5, 1f		/* LOCK_STICKY already active */
	add	x10, x19, #GL2_FTPM_ABORT_OFF
	msr	s3_6_c15_c8_2, x10	/* GXF_ABORT_EL1 */
1:
	isb

	mov	x20, x0
	cmp	x0, #GL2_FTPM_MAX_CPUS
	b.hs	.Lreset_dead

	/* Record IN_GL2 milestone and MPIDR in diag->cpu_reset[cpu_slot] */
	movz	x16, #((GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF + GL2_PT_DIAG_RESET_OFF) >> 16), lsl #16
	movk	x16, #((GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF + GL2_PT_DIAG_RESET_OFF) & 0xffff)
	add	x16, x19, x16
	add	x16, x16, x20, lsl #4
	mrs	x10, mpidr_el1
	str	x10, [x16, #8]
	mov	x10, #GL2_PT_RESET_ST_IN_GL2
	stlr	x10, [x16]

	/* Set SP to top of this CPU's 4 KiB GL2 stack slot */
	movz	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	movk	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	add	x10, x19, x10
	add	x11, x20, #1
	lsl	x11, x11, #GL2_FTPM_CPU_STACK_SHIFT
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

	/* Record ARMED milestone in diag->cpu_reset[cpu_slot] */
	movz	x16, #((GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF + GL2_PT_DIAG_RESET_OFF) >> 16), lsl #16
	movk	x16, #((GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF + GL2_PT_DIAG_RESET_OFF) & 0xffff)
	add	x16, x19, x16
	add	x16, x16, x20, lsl #4
	mov	x10, #GL2_PT_RESET_ST_ARMED
	stlr	x10, [x16]

	/* Install validated kernel start state (EPD0=1 before clearing TTBR0), GEXIT to entry_va */
	ldp	x1, x2, [sp, #0]	/* kernel_root_pa, tcr_el1 */
	ldp	x3, x4, [sp, #16]	/* mair_el1, sctlr_el1 */
	ldp	x5, x6, [sp, #32]	/* vbar_el1, entry_va */
	ldr	x0, [sp, #48]		/* context_arg -> x0 for kernel entry */
	add	sp, sp, #64

	msr	vttbr_el2, xzr
	msr	tcr_el1, x2		/* req.tcr_el1 has EPD0=1 */
	isb
	msr	ttbr0_el1, xzr
	msr	ttbr1_el1, x1
	msr	mair_el1, x3
	msr	vbar_el1, x5
	msr	sctlr_el1, x4
	msr	s3_6_c15_c10_6, x6	/* ELR_GL1 = req.entry_va */
	mov	x9, #0x3c9		/* EL2h, DAIF masked */
	msr	s3_6_c15_c10_3, x9	/* SPSR_GL1 */
	msr	s3_6_c15_c10_4, xzr	/* ASPSR_GL1 = normal world (G=0) */

	mov	x1, xzr
	b	.Labort_fatal_scrub_x2

.Lreset_dead:
	/* Record secondary/wake reset-entry failure into cpu_reset[slot] & RO_VIEW crash record */
	mrs	x21, mpidr_el1
	cmp	x20, #GL2_FTPM_MAX_CPUS
	b.hs	.Lreset_dead_skip_slot
	movz	x16, #((GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF + GL2_PT_DIAG_RESET_OFF) >> 16), lsl #16
	movk	x16, #((GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF + GL2_PT_DIAG_RESET_OFF) & 0xffff)
	add	x16, x19, x16
	add	x16, x16, x20, lsl #4
	str	x21, [x16, #8]
	mov	x10, #(GL2_PT_RESET_ST_FAILED | GL2_PT_RESET_ST_IN_GL2 | (GL2_PT_ABORT_RESET_FAIL << GL2_PT_RESET_REASON_SHIFT))
	mov	w11, w0
	orr	x10, x10, x11, lsl #GL2_PT_RESET_DETAIL_SHIFT
	stlr	x10, [x16]
.Lreset_dead_skip_slot:
	movz	x16, #((GL2_FTPM_RO_OFF + GL2_PT_CRASH_RO_OFF) >> 16), lsl #16
	movk	x16, #((GL2_FTPM_RO_OFF + GL2_PT_CRASH_RO_OFF) & 0xffff)
	add	x16, x19, x16
	ldr	x10, [x16, #0x08]
	add	x10, x10, #1
	str	x10, [x16, #0x08]
	mov	w10, #GL2_PT_CRASH_VERSION
	str	w10, [x16, #0x04]
	cmp	x20, #GL2_FTPM_MAX_CPUS
	b.lo	1f
	mvn	w18, wzr
	b	2f
1:
	mov	w18, w20
2:
	str	w18, [x16, #0x10]	/* cpu_slot */
	mov	w10, #GL2_PT_ABORT_RESET_FAIL
	str	w10, [x16, #0x14]	/* check_failed */
	mov	w10, #GL2_PT_VEC_RESET_FAIL
	str	w10, [x16, #0x18]	/* vector_slot */
	mov	w10, #GL2_PT_CRASH_F_FROM_GUARDED
	str	w10, [x16, #0x1C]	/* flags */
	str	x0, [x16, #0x20]	/* op = reset_dispatch rc (or bad cpu_id) */
	str	x21, [x16, #0x28]	/* arg0 = MPIDR_EL1 */
	str	x20, [x16, #0x30]	/* arg1 = cpu_slot */
	mrs	x10, s3_6_c15_c10_5
	str	x10, [x16, #0x38]	/* ESR_GL1 */
	mrs	x10, s3_6_c15_c10_6
	str	x10, [x16, #0x40]	/* ELR_GL1 */
	mrs	x10, s3_6_c15_c10_7
	str	x10, [x16, #0x48]	/* FAR_GL1 */
	mrs	x10, s3_6_c15_c10_3
	str	x10, [x16, #0x50]	/* SPSR_GL1 */
	mrs	x10, s3_6_c15_c10_4
	str	x10, [x16, #0x58]	/* ASPSR_GL1 */
	mov	x10, sp
	str	x10, [x16, #0x60]	/* sp_at_abort */
	str	xzr, [x16, #0x68]
	str	xzr, [x16, #0x70]
	mrs	x10, tcr_el1
	str	x10, [x16, #0x78]	/* tcr_at_abort */
	movz	w10, #(GL2_PT_CRASH_MAGIC >> 16), lsl #16
	movk	w10, #(GL2_PT_CRASH_MAGIC & 0xffff)
	stlr	w10, [x16]
	dsb	ishst
.Lreset_halt:
	wfe
	b	.Lreset_halt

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
.section .entry.reset, "ax"
.globl gl2_ftpm_reset_entry
gl2_ftpm_reset_entry:
	b	.Lgl2_reset_body

gl2_ptmon_abort_fatal:
.Labort_fatal:
	/*
	 * Non-intact frame (GXF_ABORT_EL1 from EL2/EL0, prologue/epilogue fault,
	 * or bad SP): redirect via GEXIT to the kernel's registered panic entry
	 * in EL2h (preserving kernel SP_EL2 and SP_EL0=current) with
	 * x0 = &crash_record (RO_VIEW VA) and x1 = panic_arg.
	 */
	movz	x10, #(GL2_PT_STATE_OFF >> 16), lsl #16
	movk	x10, #(GL2_PT_STATE_OFF & 0xffff)
	add	x10, x9, x10
	ldr	x14, [x10, #GL2_PT_OFF_PANIC_ENTRY_VA]
	cbz	x14, .Labort_halt
	ldr	x13, [x10, #GL2_PT_OFF_PANIC_ARG]
	orr	w11, w11, #GL2_PT_CRASH_F_PANIC_REDIRECT
	str	w11, [x16, #0x1C]
	dsb	ishst

	/* Restore host HCR_EL2 and VBAR_EL1 if captured (safe if abort occurred in guest ctx) */
	ldr	x15, [x10, #GL2_PT_OFF_HOST_HCR_EL2]
	cbz	x15, 1f
	msr	hcr_el2, x15
1:
	ldr	x15, [x10, #GL2_PT_OFF_HOST_VBAR_EL1]
	cbz	x15, 2f
	msr	vbar_el1, x15
2:

	msr	s3_6_c15_c10_6, x14	/* ELR_GL1 = panic_entry_va */
	mov	x15, #0x3c9		/* EL2h, DAIF masked */
	msr	s3_6_c15_c10_3, x15	/* SPSR_GL1 */
	msr	s3_6_c15_c10_4, xzr	/* ASPSR_GL1 = normal world (G=0) */
	mov	x0, x16			/* x0 = RO_VIEW VA of crash record */
	mov	x1, x13			/* x1 = kernel panic_arg */
.Labort_fatal_scrub_x2:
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
	b	.Labort_fatal_tail

.Labort_halt:
	wfe
	b	.Labort_halt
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
	msr	daifset, #0xf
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
 * Offset 0x0600: Pre-OS direct call entry for boot firmware (e.g. U-Boot
 * EFI_TCG2_PROTOCOL). Permanently refuses (-EPERM) once SPRR_CONFIG_EL1 is
 * non-zero (OS boot) and permits only PING, SUBMIT_TPM2, and INFO.
 * Masks DAIF across the call and restores the caller's DAIF before returning.
 * See src/gl2_ftpm_abi.h and src/gl2_ptmon_abi.md for the full calling contract
 * and fault semantics (boot CPU only, single caller, contiguous normal
 * cacheable carveout mapping, no fault recovery on st->lock).
 *
 * Calling convention:
 *   int64_t fn(uint64_t op, uint64_t arg0, uint64_t arg1, uint64_t arg2)
 */
.section .entry.preos, "ax"
.globl gl2_ftpm_preos_entry
gl2_ftpm_preos_entry:
	cmp	x0, #GL2_FTPM_OP_INFO
	b.hi	.Lpreos_eperm
	mrs	x9, s3_6_c15_c1_0	/* SPRR_CONFIG_EL1 */
	cbnz	x9, .Lpreos_eperm

	mrs	x12, daif
	msr	daifset, #0xf

	/* Switch to private pre-OS stack (slot 0 top) preserving SP, x18, x19..x30 */
	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	movk	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	add	x10, x9, x10
	add	x10, x10, #GL2_FTPM_CPU_STACK_SIZE

	mov	x11, sp
	mov	sp, x10
	sub	sp, sp, #128
	stp	x19, x20, [sp, #0x00]
	stp	x21, x22, [sp, #0x10]
	stp	x23, x24, [sp, #0x20]
	stp	x25, x26, [sp, #0x30]
	stp	x27, x28, [sp, #0x40]
	stp	x29, x30, [sp, #0x50]
	stp	x11, x18, [sp, #0x60]	/* preserve caller SP and platform reg x18 */
	stp	x12, xzr, [sp, #0x70]	/* preserve caller DAIF */

	/* (base_va, op, arg0) */
	mov	x2, x1
	mov	x1, x0
	mov	x0, x9
	bl	gl2_ftpm_preos_dispatch

.Lpreos_restore:
	ldr	x12, [sp, #0x70]
	ldp	x11, x18, [sp, #0x60]
	ldp	x29, x30, [sp, #0x50]
	ldp	x27, x28, [sp, #0x40]
	ldp	x25, x26, [sp, #0x30]
	ldp	x23, x24, [sp, #0x20]
	ldp	x21, x22, [sp, #0x10]
	ldp	x19, x20, [sp, #0x00]
	mov	sp, x11
	msr	daif, x12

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
	ret

.Lpreos_eperm:
	mov	x0, #-1
	ret

/*
 * Offset 0x1000: Stage-2-only write-once AK derivation stub.
 * Requires SPRR_CONFIG_EL1 == 0 and non-NULL 32-byte seed in x0.
 */
.section .entry.akinit, "ax"
.globl gl2_ftpm_ak_init_entry
gl2_ftpm_ak_init_entry:
	cbz	x0, .Lpreos_eperm
	mrs	x9, s3_6_c15_c1_0	/* SPRR_CONFIG_EL1 */
	cbnz	x9, .Lpreos_eperm

	mrs	x12, daif
	msr	daifset, #0xf

	adrp	x9, gl2_ftpm_code_base
	movz	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	movk	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	add	x10, x9, x10
	add	x10, x10, #GL2_FTPM_CPU_STACK_SIZE

	mov	x11, sp
	mov	sp, x10
	sub	sp, sp, #128
	stp	x19, x20, [sp, #0x00]
	stp	x21, x22, [sp, #0x10]
	stp	x23, x24, [sp, #0x20]
	stp	x25, x26, [sp, #0x30]
	stp	x27, x28, [sp, #0x40]
	stp	x29, x30, [sp, #0x50]
	stp	x11, x18, [sp, #0x60]
	stp	x12, xzr, [sp, #0x70]

	/* (base_va, seed_ptr) */
	mov	x1, x0
	mov	x0, x9
	bl	gl2_ftpm_ak_init_dispatch
	b	.Lpreos_restore

.section .entry.preos, "ax"

#ifdef GL2_PTMON_BLOB
gl2_ptmon_return_epilogue:
.Lgl2_return:
	/* Complete per-CPU liveness breadcrumb in RO_VIEW (2 instructions) */
	cbz	x19, 1f
	str	x20, [x19, #GL2_DIAG_CPU_OFF_COMPLETED]
1:
	str	xzr, [sp, #8]		/* the frame is no longer live */

	/* Restore caller TCR_EL1 / TTBR1_EL1 / TTBR0_EL1 only when switched */
	cbz	x22, .Lmon_ttbr0_restored
	ldp	x26, x27, [sp, #16]	/* caller_ttbr0, caller_tcr (may be updated) */
	ldr	x28, [sp, #32]		/* caller_ttbr1 (may be updated by SWITCH_USER_ROOT) */
	mrs	x12, tcr_el1
	eor	x15, x12, x27
	bic	x15, x15, #0x80		/* non-EPD0 geometry difference */
	tbnz	x27, #22, .Lmon_exit_slow
	cmp	x12, x27
	b.ne	.Lmon_exit_slow
	msr	ttbr0_el1, x26
	b	.Lmon_ttbr0_restored	/* final isb before GEXIT synchronizes TTBR0 */

.Lmon_exit_slow:
	/*
	 * BBM exit (A1 == 0 with TCR change, or A1 == 1): set EPD0=1 so
	 * mon_ttbr0 cannot be walked under caller ASID or caller TTBR0 under
	 * mon_asid, flush local TLB only if non-EPD0 geometry changed, restore
	 * TTBR1_EL1 (when A1 == 1) and TTBR0_EL1, then restore caller TCR_EL1.
	 */
	orr	x13, x12, #0x80
	msr	tcr_el1, x13
	isb
	cbz	x15, 1f
	dsb	nsh
	tlbi	alle2
	dsb	nsh
	isb
1:
	tbz	x27, #22, 2f
	msr	ttbr1_el1, x28
2:
	msr	ttbr0_el1, x26
	cmp	x13, x27
	b.eq	.Lmon_ttbr0_restored	/* final isb before GEXIT synchronizes TTBR1/0 */
	isb				/* ensure TTBR1/0 visible before clearing EPD0 */
	msr	tcr_el1, x27
.Lmon_ttbr0_restored:

	/*
	 * Normal calls never modify ELR_GL1/SPSR_GL1/ASPSR_GL1; abort recovery
	 * restores them explicitly in .Labort_efault_return before jumping here.
	 */
	ldp	x19, x20, [sp, #112]
	ldp	x21, x22, [sp, #128]
	ldp	x23, x24, [sp, #144]
	ldp	x25, x26, [sp, #160]
	ldp	x27, x28, [sp, #176]
	ldp	x29, x30, [sp, #192]
	add	sp, sp, #GL2_FRAME_SIZE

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
#endif

/*
 * Offset 0x0800: 2 KiB-aligned GL2 vector table for VBAR_GL1.
 * The remaining 120 bytes in each 128-byte slot are linker-checked caves
 * (.text.vcave0 .. .text.vcave15) inside the same 128 KiB RX CODE window.
 */
#ifdef GL2_PTMON_BLOB
	.macro gl2_vec slot
	.section .entry.vec\slot, "ax"
	.if \slot == 0
	.globl gl2_ftpm_vectors
gl2_ftpm_vectors:
	.endif
	mov	x15, #\slot
	b	.Lgl2_abort_common
	.endm
#else
	.macro gl2_vec slot
	.section .entry.vec\slot, "ax"
	.if \slot == 0
	.globl gl2_ftpm_vectors
gl2_ftpm_vectors:
	.endif
	b	gl2_ftpm_abort
	.endm
#endif
	gl2_vec 0
	gl2_vec 1
	gl2_vec 2
	gl2_vec 3
	gl2_vec 4
	gl2_vec 5
	gl2_vec 6
	gl2_vec 7
	gl2_vec 8
	gl2_vec 9
	gl2_vec 10
	gl2_vec 11
	gl2_vec 12
	gl2_vec 13
	gl2_vec 14
	gl2_vec 15

#ifdef GL2_PTMON_BLOB
/*
 * Monitor entry prologue, exit epilogue, register-only crash recorder, and
 * non-silent abort/reset recovery live in .text (starts at 0x1000 inside the
 * same 64 KiB CODE slot) so fixed .entry offsets never collide.
 */
.section .text, "ax"

.Lgl2_entry_body:
	/*
	 * Mask all asynchronous exceptions (D, A, I, F) immediately on GL2
	 * entry so SError or Debug cannot interrupt the prologue/epilogue
	 * outside GL2_FRAME_LIVE. GEXIT restores caller PSTATE from SPSR_GL1.
	 */
	msr	daifset, #0xf

	/* Single SP adjust + independent stores (no 13-deep pre-index chain) */
	sub	sp, sp, #GL2_FRAME_SIZE
	stp	x19, x20, [sp, #112]
	stp	x21, x22, [sp, #128]
	stp	x23, x24, [sp, #144]
	stp	x25, x26, [sp, #160]
	stp	x27, x28, [sp, #176]
	stp	x29, x30, [sp, #192]

	/* Record original (op, arg0, arg1) on frame for abort crash diagnostics */
	stp	x0, x1, [sp, #80]
	stp	x2, xzr, [sp, #96]

	/*
	 * Save GL1 return context (ELR/SPSR/ASPSR) on the frame so an exception
	 * inside GL2 can unwind and return -EFAULT. Normal returns never modify
	 * these registers and skip restoring them on .Lgl2_return.
	 */
	mrs	x23, s3_6_c15_c10_6	/* ELR_GL1 */
	mrs	x24, s3_6_c15_c10_3	/* SPSR_GL1 */
	mrs	x25, s3_6_c15_c10_4	/* ASPSR_GL1 */
	stp	xzr, x23, [sp, #48]
	stp	x24, x25, [sp, #64]

	adrp	x9, gl2_ftpm_code_base

	/*
	 * Derive cpu_id once (kept in x21, passed to C in caller_ctx[3][63:32])
	 * and write the per-CPU RO_VIEW liveness breadcrumb. Keep diag_cpu_ptr
	 * in callee-saved x19 and breadcrumb in callee-saved x20 (also stored
	 * on the frame for abort unwind) so .Lgl2_return completes the
	 * breadcrumb in 2 instructions without recomputing cpu_id.
	 */
	add	x10, x9, #(GL2_FTPM_STACKS_OFF >> 12), lsl #12
	add	x11, sp, #GL2_FRAME_SIZE
	sub	x21, x11, x10
	lsr	x21, x21, #GL2_FTPM_CPU_STACK_SHIFT
	sub	x21, x21, #1
	mov	x19, xzr
	mov	x20, xzr
	cmp	x21, #GL2_FTPM_MAX_CPUS
	b.lo	1f
	mov	x21, #GL2_FTPM_MAX_CPUS
	b	.Lbc_enter_skip
1:
	add	x19, x9, #((GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF) >> 12), lsl #12
	add	x19, x19, #GL2_DIAG_OFF_CPUS
	lsl	x14, x21, #8
	add	x14, x14, x21, lsl #6	/* cpu_id * 320 */
	add	x19, x19, x14
	ldr	x20, [x19, #GL2_DIAG_CPU_OFF_ENTERED]
	lsr	x20, x20, #16
	add	x20, x20, #1
	lsl	x20, x20, #16
	bfxil	x20, x0, #0, #16
	str	x20, [x19, #GL2_DIAG_CPU_OFF_ENTERED]
	str	x20, [sp, #104]
.Lbc_enter_skip:

	/*
	 * Lean path: skip TTBR0_EL1 -> mon_ttbr0 switch (and avoid reading
	 * TTBR0/TCR/TTBR1) for operations that only touch upper-half monitor
	 * memory and system registers (e.g. ENTER_GUEST_CTX(s2=0),
	 * LEAVE_GUEST_CTX(!UNPIN_S2), SET_SCTLR, SET_HCR, SET_USER_PERM,
	 * VERSION, GET_CAPS, read-only fTPM). SUBMIT_TPM2 and EXPORT_NV may
	 * abort an active hibernation snapshot and unpin snap_pages via
	 * frame_table_va, so they switch to mon_ttbr0.
	 */
	cmp	x0, #GL2_FTPM_OP_SUBMIT_TPM2
	b.eq	.Lmon_ttbr0_needed
	cmp	x0, #GL2_FTPM_OP_EXPORT_NV
	b.eq	.Lmon_ttbr0_needed
	cmp	x0, #GL2_PT_OP_BASE
	b.lo	.Lmon_ttbr0_not_needed
	sub	x10, x0, #GL2_PT_OP_BASE
	cmp	x10, #32
	b.hs	.Lmon_ttbr0_needed
	movz	x11, #GL2_PT_NO_MON_TTBR0_MASK_LO
	movk	x11, #GL2_PT_NO_MON_TTBR0_MASK_HI, lsl #16
	lsr	x11, x11, x10
	tbnz	x11, #0, .Lmon_ttbr0_not_needed
	cmp	x10, #(GL2_PT_OP_ENTER_GUEST_CTX - GL2_PT_OP_BASE)
	b.ne	1f
	cbz	x1, .Lmon_ttbr0_not_needed
	b	.Lmon_ttbr0_needed
1:
	cmp	x10, #(GL2_PT_OP_LEAVE_GUEST_CTX - GL2_PT_OP_BASE)
	b.ne	.Lmon_ttbr0_needed
	tbz	x1, #0, .Lmon_ttbr0_not_needed

.Lmon_ttbr0_needed:
	add	x10, x9, #(GL2_PT_STATE_OFF >> 12), lsl #12
	add	x10, x10, #(GL2_PT_STATE_OFF & 0xfff)
	ldr	x11, [x10, #GL2_PT_OFF_MON_TTBR0]
	cbz	x11, .Lmon_ttbr0_not_needed

	mrs	x26, ttbr0_el1
	mrs	x27, tcr_el1
	mrs	x28, ttbr1_el1
	mov	x22, #1			/* mon_switched = 1 */
	lsl	x12, x21, #32
	orr	x12, x12, #1
	stp	x26, x27, [sp, #16]
	stp	x28, x12, [sp, #32]
	movz	x25, #(GL2_FRAME_LIVE >> 16), lsl #16
	movk	x25, #(GL2_FRAME_LIVE & 0xffff)
	stp	x19, x25, [sp, #0]	/* publish live frame before touching TTBR0/TCR */

	/*
	 * Switch TTBR0_EL1 to the monitor's own immutable physical/frame-table
	 * tables. Preserve TCR_EL1.A1 so both A1=0 (ASID in TTBR0_EL1) and A1=1
	 * (ASID in TTBR1_EL1, stock Linux) isolate monitor translations under
	 * reserved mon_asid with nG=1 and SPRR G:RW, N:-- without flushing TLBs
	 * when lower-half geometry matches 16 KiB / T0SZ=16.
	 */
	ldr	x12, [x10, #GL2_PT_OFF_MON_TCR_CLR]
	ldr	x13, [x10, #GL2_PT_OFF_MON_TCR_SET]
	bic	x14, x27, x12		/* mon_tcr (preserves caller A1) */
	orr	x14, x14, x13
	eor	x15, x14, x27
	bic	x15, x15, #0x80		/* non-EPD0 geometry difference */
	tbnz	x27, #22, .Lmon_enter_slow
	cmp	x14, x27
	b.ne	.Lmon_enter_slow
	msr	ttbr0_el1, x11
	isb
	b	.Lmon_ttbr0_skip

.Lmon_enter_slow:
	/*
	 * BBM entry (A1 == 0 with TCR change, or A1 == 1): disable TTBR0 walks
	 * (EPD0=1) first so neither (user_pgd, mon_asid) nor (mon_ttbr0,
	 * user_asid) can ever be walked into the TLB, run local TLBI only if a
	 * non-EPD0 geometry bit changed, switch TTBR1.ASID -> mon_asid (when
	 * A1 == 1) and TTBR0 -> mon_ttbr0, then install mon_tcr (EPD0=0).
	 */
	tbnz	x27, #7, 1f
	orr	x12, x27, #0x80
	msr	tcr_el1, x12
	isb
1:
	cbz	x15, 2f
	dsb	nsh
	tlbi	alle2
	dsb	nsh
	isb
2:
	tbz	x27, #22, 3f
	lsr	x12, x11, #48
	mov	x13, x28
	bfi	x13, x12, #48, #16	/* (mon_asid << 48) | caller_ttbr1[47:0] */
	msr	ttbr1_el1, x13
3:
	msr	ttbr0_el1, x11
	isb
	msr	tcr_el1, x14
	isb
	b	.Lmon_ttbr0_skip

.Lmon_ttbr0_not_needed:
	mov	x22, xzr		/* mon_switched = 0 */
	lsl	x12, x21, #32
	stp	xzr, xzr, [sp, #16]
	stp	xzr, x12, [sp, #32]
	movz	x25, #(GL2_FRAME_LIVE >> 16), lsl #16
	movk	x25, #(GL2_FRAME_LIVE & 0xffff)
	stp	x19, x25, [sp, #0]	/* publish live frame */

.Lmon_ttbr0_skip:

	/* Shift args: (base, op, arg0, arg1, arg2, arg3, arg4, &caller_ctx[0]) */
	add	x7, sp, #16
	mov	x6, x5
	mov	x5, x4
	mov	x4, x3
	mov	x3, x2
	mov	x2, x1
	mov	x1, x0
	mov	x0, x9

	bl	gl2_ftpm_dispatch
	b	.Lgl2_return

/*
 * Shared GL2 abort/exception handler (registers only until stack is proven).
 * Input: x15 = vector_slot (0..15 from VBAR_GL1, 0x10 from GXF_ABORT_EL1).
 *
 * 1. Classifies SP and live-frame sentinel using registers only.
 * 2. Writes full struct gl2_pt_crash_record into RO_VIEW + GL2_PT_CRASH_RO_OFF.
 * 3. If the entry frame is intact: unwinds stack, runs gl2_ftpm_abort_cleanup,
 *    and returns -EFAULT via .Lgl2_return.
 * 4. If the entry frame is NOT intact (e.g. GXF_ABORT_EL1 from EL2/EL0 or
 *    corrupted stack): redirects via gexit to pt->panic_entry_va in EL2h with
 *    x0 = &crash_record and x1 = pt->panic_arg when registered, else halts
 *    with the crash record published in RO_VIEW.
 */
.Lgl2_abort_common:
	msr	daifset, #0xf
	adrp	x9, gl2_ftpm_code_base
	movz	x16, #((GL2_FTPM_RO_OFF + GL2_PT_CRASH_RO_OFF) >> 16), lsl #16
	movk	x16, #((GL2_FTPM_RO_OFF + GL2_PT_CRASH_RO_OFF) & 0xffff)
	add	x16, x9, x16		/* x16 = &crash_record in RO_VIEW */

	movz	x10, #(GL2_FTPM_STACKS_OFF >> 16), lsl #16
	movk	x10, #(GL2_FTPM_STACKS_OFF & 0xffff)
	add	x10, x9, x10		/* x10 = STACKS_BASE */
	movz	x11, #(GL2_FTPM_TOTAL_SIZE >> 16), lsl #16
	movk	x11, #(GL2_FTPM_TOTAL_SIZE & 0xffff)
	add	x11, x9, x11		/* x11 = STACKS_END */
	mov	x12, sp			/* x12 = original sp_at_abort */

	cmp	x12, x10
	b.ls	.Labort_sp_below
	cmp	x12, x11
	b.hi	.Labort_sp_above

	/* SP is inside (STACKS_BASE, STACKS_END]: derive slot & candidate frame */
	add	x13, x12, #(GL2_FTPM_CPU_STACK_SIZE - 1)
	and	x13, x13, #~(GL2_FTPM_CPU_STACK_SIZE - 1)
	sub	x18, x13, x10
	lsr	x18, x18, #GL2_FTPM_CPU_STACK_SHIFT
	sub	x18, x18, #1		/* w18 = cpu_slot (0..31) */
	sub	x13, x13, #GL2_FRAME_SIZE /* x13 = aligned frame base */
	ldr	x14, [x13, #8]
	movz	x10, #(GL2_FRAME_LIVE >> 16), lsl #16
	movk	x10, #(GL2_FRAME_LIVE & 0xffff)
	cmp	x14, x10
	b.ne	.Labort_no_frame
	mov	w17, #GL2_PT_ABORT_OK_EFAULT
	b	.Labort_record

.Labort_sp_below:
	mov	w17, #GL2_PT_ABORT_SP_BELOW
	b	.Labort_sp_oob

.Labort_sp_above:
	mov	w17, #GL2_PT_ABORT_SP_ABOVE
.Labort_sp_oob:
	mvn	w18, wzr
	mov	x13, xzr
	b	.Labort_record

.Labort_no_frame:
	mov	w17, #GL2_PT_ABORT_NO_LIVE_FRAME

.Labort_record:
	ldr	x10, [x16, #0x08]	/* seq */
	add	x10, x10, #1
	str	x10, [x16, #0x08]
	mov	w10, #GL2_PT_CRASH_VERSION
	str	w10, [x16, #0x04]
	stp	w18, w17, [x16, #0x10]	/* cpu_slot, check_failed */
	str	w15, [x16, #0x18]	/* vector_slot */

	cbnz	w17, .Labort_rec_raw_args
	/* Frame is intact at x13: record original call op/arg0/arg1 and caller ELR/SPSR */
	ldp	x10, x11, [x13, #80]
	stp	x10, x11, [x16, #0x20]	/* orig_op, orig_arg0 */
	ldr	x10, [x13, #96]
	str	x10, [x16, #0x30]	/* orig_arg1 */
	ldp	x10, x11, [x13, #56]
	stp	x10, x11, [x16, #0x68]	/* orig_elr_gl1, orig_spsr_gl1 */
	mov	w11, #GL2_PT_CRASH_F_INTACT_FRAME
	b	.Labort_rec_sysregs

.Labort_rec_raw_args:
	stp	x0, x1, [x16, #0x20]
	str	x2, [x16, #0x30]
	stp	xzr, xzr, [x16, #0x68]
	mov	w11, wzr

.Labort_rec_sysregs:
	mrs	x10, s3_6_c15_c10_5	/* ESR_GL1 */
	str	x10, [x16, #0x38]
	mrs	x10, s3_6_c15_c10_6	/* ELR_GL1 */
	str	x10, [x16, #0x40]
	mrs	x10, s3_6_c15_c10_7	/* FAR_GL1 */
	str	x10, [x16, #0x48]
	mrs	x10, s3_6_c15_c10_3	/* SPSR_GL1 */
	str	x10, [x16, #0x50]
	mrs	x10, s3_6_c15_c10_4	/* ASPSR_GL1 */
	str	x10, [x16, #0x58]
	tbz	x10, #0, 1f
	orr	w11, w11, #GL2_PT_CRASH_F_FROM_GUARDED
1:
	str	x12, [x16, #0x60]	/* sp_at_abort */
	mrs	x10, tcr_el1
	str	x10, [x16, #0x78]	/* tcr_at_abort */
	str	w11, [x16, #0x1C]	/* flags */
	movz	w10, #(GL2_PT_CRASH_MAGIC >> 16), lsl #16
	movk	w10, #(GL2_PT_CRASH_MAGIC & 0xffff)
	stlr	w10, [x16]		/* publish magic with release semantics */
	dsb	ishst

	cbnz	w17, .Labort_fatal

	/* Intact entry frame: unwind, clean up locks, restore GL1 return state, return -EFAULT */
	mov	sp, x13
	mov	x0, x9
	bl	gl2_ftpm_abort_cleanup
	/* Restore GL1 return registers overwritten by the abort exception */
	ldr	x10, [sp, #56]
	ldp	x11, x12, [sp, #64]
	msr	s3_6_c15_c10_6, x10	/* ELR_GL1 */
	msr	s3_6_c15_c10_3, x11	/* SPSR_GL1 */
	msr	s3_6_c15_c10_4, x12	/* ASPSR_GL1 */
	/* Reload return-epilogue state from frame (faulting C may have clobbered callee-saved regs) */
	ldr	x19, [sp, #0]		/* diag_cpu_ptr */
	ldr	x20, [sp, #104]		/* breadcrumb */
	ldr	x22, [sp, #40]
	and	x22, x22, #1		/* mon_switched */
	mov	x0, #-14		/* -EFAULT */
	mov	x1, xzr
	b	.Lgl2_return

.Labort_fatal_tail:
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
#endif
