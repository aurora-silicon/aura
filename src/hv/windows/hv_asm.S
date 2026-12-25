/* spDx-License-Identifier: MIT */

#include "exception.h"
#include "hv_el2_acct.h"

.align 11
.globl _hv_vectors_start
_hv_vectors_start:

    /* EL2 with SP_EL0 */
    mov x9, '0'
    b cpu_reset
    .align 7
    mov x9, '1'
    b exc_unk
    .align 7
    mov x9, '2'
    b exc_unk
    .align 7
    mov x9, '3'
    b exc_unk
    .align 7

    /* EL2 with SP_EL2 */
    b _v_sp0_sync
    .align 7
    b _v_sp0_irq
    .align 7
    b _v_sp0_fiq
    .align 7
    b _v_sp0_serr
    .align 7

    /* EL1/0 64-bit */
    b _v_hv_sync
    .align 7
    b _v_hv_irq
    .align 7
    b _v_hv_fiq
    .align 7
    b _v_hv_serr
    .align 7

    /* EL1/0 32-bit */
    mov x9, 'p'
    b exc_unk
    .align 7
    mov x9, 'q'
    b exc_unk
    .align 7
    mov x9, 'r'
    b exc_unk
    .align 7
    mov x9, 's'
    b exc_unk
    .align 7

.globl _hv_entry
.type _hv_entry, @function
_hv_entry:
    stp x28, x29, [sp, #-16]!
    stp x26, x27, [sp, #-16]!
    stp x24, x25, [sp, #-16]!
    stp x22, x23, [sp, #-16]!
    stp x20, x21, [sp, #-16]!
    stp x18, x19, [sp, #-16]!
    stp x16, x17, [sp, #-16]!
    stp x14, x15, [sp, #-16]!
    stp x12, x13, [sp, #-16]!
    stp x10, x11, [sp, #-16]!
    stp x8, x9, [sp, #-16]!
    stp x6, x7, [sp, #-16]!
    stp x4, x5, [sp, #-16]!
    stp x2, x3, [sp, #-16]!
    stp x0, x1, [sp, #-16]!

    dsb sy
    isb

    mov x0, sp
    ret

.globl _hv_return
.type _hv_return, @function
_hv_return:
    /*
     * T8152: record ELR/SPSR/ISR_EL1 of this return after a fence (hv_fatal.h).  The guest
     * registers are reloaded from the frame below, so the call may clobber them; sp is the
     * 16-byte aligned frame.  Other chips return at once from the C side.
     */
    bl hv_fatal_note_return
    ldp x0, x1, [sp], #16
    ldp x2, x3, [sp], #16
    ldp x4, x5, [sp], #16
    ldp x6, x7, [sp], #16
    ldp x8, x9, [sp], #16
    ldp x10, x11, [sp], #16
    ldp x12, x13, [sp], #16
    ldp x14, x15, [sp], #16
    ldp x16, x17, [sp], #16
    ldp x18, x19, [sp], #16
    ldp x20, x21, [sp], #16
    ldp x22, x23, [sp], #16
    ldp x24, x25, [sp], #16
    ldp x26, x27, [sp], #16
    ldp x28, x29, [sp], #16
    ldr x30, [sp], #16

    add sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)

    eret

/*
 * Every lower-EL vector brackets its C handler with hv_el2_enter(<default
 * cause>) and hv_el2_exit() for the per-CPU EL2 time accounting in hv_exc.c.
 * x19 carries the frame pointer across hv_el2_enter(): it is callee-saved,
 * and the guest's x19 is already in the frame, reloaded by _hv_return.
 */
.extern hv_rendezvous_pending
.extern hv_pmccntr_fastpath_enabled

.globl _v_hv_sync
.type _v_hv_sync, @function
_v_hv_sync:
    msr pan, #0
    /*
     * FEAT_NV2 fast-path ERET gate: when L1 at virtual EL2 executes a plain
     * ERET (ESR_EL2 == 0x6a000000) returning to itself (EL2t/EL2h -> EL1t/EL1h)
     * or its own VHE userspace (EL0t with vHCR.{E2H,TGE}), complete in
     * registers without spilling the full exception frame. Child/L2 entries
     * fall through to hv_exc_sync -> hv_nv2_handle_l1_eret.
     * Non-NV2 boots never produce EC 0x1a, so cost is one MRS + CMP + B.NE.
     */
    stp x0, x1, [sp, #-16]!
    mrs x0, esr_el2
    mov x1, #0x6a000000
    cmp x0, x1
    b.ne 1f
    mrs x0, S3_5_C4_C0_0            // SPSR_EL12
    tst x0, #0x10                   // AArch32 target: slow path
    b.ne 9f
    and x1, x0, #0xf
    cbz x1, 2f                      // EL0t
    cmp x1, #8                      // EL2t/EL2h: local return
    b.lo 9f
    cmp x1, #9
    b.hi 9f
    sub x0, x0, #4
    b 3f
2:  mrs x1, S3_4_C2_C2_0            // VNCR_EL2
    ldr x1, [x1, #0x78]             // V_HCR
    tbz x1, #27, 9f                 // TGE
    tbz x1, #34, 9f                 // E2H
3:  msr spsr_el2, x0
    mrs x0, S3_5_C4_C0_1            // ELR_EL12
    msr elr_el2, x0
    ldp x0, x1, [sp], #16
    eret

    /*
     * T6031 non-NV2 read-only sysreg fast path:
     *   - MRS Xt, PMCCNTR_EL0 (HACR_EL2[56] IMPDEF MSR, AFSR1 ISS = 0x30e41b)
     *     mapped directly to SYS_IMP_APL_PMC0 (S3_2_C15_C0_0).
     *   - MRS Xt, ID_AA64MMFR0_EL1 (HCR_EL2.TID3 MSR, ESR = 0x6030000f)
     *     passed through directly.
     * Completes in registers without spilling x4-x30, DSB+ISB, hv_get_context,
     * or hv_update_fiq. Falls back to the slow path whenever hv_rendezvous_pending
     * is non-zero so cross-CPU rendezvous never waits.
     */
1:  bic x0, x0, #0x02000000         // ignore ESR.IL (bit 25)
    eor x1, x0, #0xfc000000         // ESR_EC_IMPDEF (0x3f << 26)
    cmp x1, #0x20                   // ESR_ISS_IMPDEF_MSR
    b.eq .Lfast_impdef_msr
    bic x1, x0, #0x3e0              // mask Rt [9:5]
    eor x1, x1, #0x60000000         // ESR_EC_MSR (0x18 << 26)
    eor x1, x1, #0x00300000         // op0 = 3
    cmp x1, #0x000f                 // op1=0, op2=0, CRn=0, CRm=7, DIR=1 (ID_AA64MMFR0_EL1)
    b.ne 9f
    adrp x1, hv_pmccntr_fastpath_enabled
    ldr x1, [x1, :lo12:hv_pmccntr_fastpath_enabled]
    cbz x1, 9f
    adrp x1, hv_rendezvous_pending
    ldr x1, [x1, :lo12:hv_rendezvous_pending]
    cbnz x1, 9f
    stp x2, x3, [sp, #-16]!
    ubfx x0, x0, #5, #5             // Rt = (ESR >> 5) & 0x1f
    mrs x1, id_aa64mmfr0_el1
    b .Lfast_sr_write_rt_go

.Lfast_impdef_msr:
    adrp x1, hv_pmccntr_fastpath_enabled
    ldr x1, [x1, :lo12:hv_pmccntr_fastpath_enabled]
    cbz x1, 9f
    adrp x1, hv_rendezvous_pending
    ldr x1, [x1, :lo12:hv_rendezvous_pending]
    cbnz x1, 9f
    mrs x0, afsr1_el2
    and x1, x0, #0x3fffff           // ISS [21:0]
    bic x1, x1, #0x3e0              // mask Rt [9:5]
    eor x1, x1, #0x00300000         // op0 = 3
    eor x1, x1, #0x0000c000         // op1 = 3
    eor x1, x1, #0x00002000         // CRn[3] = 1 (CRn = 9)
    cmp x1, #0x041b                 // CRn[0]=1, CRm=13 (0x1a), DIR=1 (MRS PMCCNTR_EL0)
    b.ne 9f
    stp x2, x3, [sp, #-16]!
    ubfx x0, x0, #5, #5             // Rt = (AFSR1 >> 5) & 0x1f
    mrs x1, S3_2_C15_C0_0           // SYS_IMP_APL_PMC0

.Lfast_sr_write_rt_go:
    adr x2, .Lfast_sr_write_rt
    add x2, x2, x0, lsl #3
    br x2
.Lfast_sr_write_rt:
    str x1, [sp, #16]
    b .Lfast_sr_done
    str x1, [sp, #24]
    b .Lfast_sr_done
    str x1, [sp, #0]
    b .Lfast_sr_done
    str x1, [sp, #8]
    b .Lfast_sr_done
    mov x4, x1
    b .Lfast_sr_done
    mov x5, x1
    b .Lfast_sr_done
    mov x6, x1
    b .Lfast_sr_done
    mov x7, x1
    b .Lfast_sr_done
    mov x8, x1
    b .Lfast_sr_done
    mov x9, x1
    b .Lfast_sr_done
    mov x10, x1
    b .Lfast_sr_done
    mov x11, x1
    b .Lfast_sr_done
    mov x12, x1
    b .Lfast_sr_done
    mov x13, x1
    b .Lfast_sr_done
    mov x14, x1
    b .Lfast_sr_done
    mov x15, x1
    b .Lfast_sr_done
    mov x16, x1
    b .Lfast_sr_done
    mov x17, x1
    b .Lfast_sr_done
    mov x18, x1
    b .Lfast_sr_done
    mov x19, x1
    b .Lfast_sr_done
    mov x20, x1
    b .Lfast_sr_done
    mov x21, x1
    b .Lfast_sr_done
    mov x22, x1
    b .Lfast_sr_done
    mov x23, x1
    b .Lfast_sr_done
    mov x24, x1
    b .Lfast_sr_done
    mov x25, x1
    b .Lfast_sr_done
    mov x26, x1
    b .Lfast_sr_done
    mov x27, x1
    b .Lfast_sr_done
    mov x28, x1
    b .Lfast_sr_done
    mov x29, x1
    b .Lfast_sr_done
    mov x30, x1
    b .Lfast_sr_done
    nop
    b .Lfast_sr_done

.Lfast_sr_done:
    mrs x0, elr_el2
    add x0, x0, #4
    msr elr_el2, x0
    ldp x2, x3, [sp], #16
    ldp x0, x1, [sp], #16
    eret

9:  ldp x0, x1, [sp], #16
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    mov x19, x0
    mov x0, #HV_EL2_SYNC
    bl hv_el2_enter
    mov x0, x19
    bl hv_exc_sync
    bl hv_el2_exit

    b _hv_return

.globl _v_hv_irq
.type _v_hv_irq, @function
_v_hv_irq:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    mov x19, x0
    mov x0, #HV_EL2_IRQ
    bl hv_el2_enter
    mov x0, x19
    bl hv_exc_irq
    bl hv_el2_exit

    b _hv_return

.globl _v_hv_fiq
.type _v_hv_fiq, @function
_v_hv_fiq:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    mov x19, x0
    mov x0, #HV_EL2_IRQ
    bl hv_el2_enter
    mov x0, x19
    bl hv_exc_fiq
    bl hv_el2_exit

    b _hv_return

.globl _v_hv_serr
.type _v_hv_serr, @function
_v_hv_serr:
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _hv_entry
    mov x19, x0
    mov x0, #HV_EL2_SYNC
    bl hv_el2_enter
    mov x0, x19
    bl hv_exc_serr
    bl hv_el2_exit

    b _hv_return

.extern hv_saved_sp

.globl hv_enter_guest
.type hv_enter_guest, @function
hv_enter_guest:
    stp x29, x30, [sp, #-16]!
    stp x27, x28, [sp, #-16]!
    stp x25, x26, [sp, #-16]!
    stp x23, x24, [sp, #-16]!
    stp x21, x22, [sp, #-16]!
    stp x19, x20, [sp, #-16]!
    str x18, [sp, #-16]!

    mrs x7, tpidr_el2
    ldr x6, =hv_saved_sp
    mov x5, sp
    str x5, [x6, x7, LSL #3]

    mrs x5, daif
    mov x6, #5
    orr x5, x5, x6 // EL1h
    msr spsr_el2, x5

    msr elr_el2, x4
    mov x5, #0
    msr sp_el0, x5
    msr sp_el1, x5

    eret

/*
 * void hv_enter_guest_on_stack(u64 x0, u64 x1, u64 x2, u64 x3, void *entry, void *stack_top)
 *
 * hv_enter_guest() on another stack, which then also becomes SP_EL2 for every guest
 * exception on this CPU.  T8142 secondaries use it to leave production's uncached SMP
 * stack (docs/windows-secondary-el2-stack.md).  SP moves only with DAIF fully masked,
 * and DAIF is restored before hv_enter_guest() reads it for the guest's PSTATE.  The old
 * SP stays in x19: hv_enter_guest() saves x19 in the frame hv_exit_guest() reloads, so
 * the return lands here with x19 intact and SP moves back the same way.
 */
.globl hv_enter_guest_on_stack
.type hv_enter_guest_on_stack, @function
hv_enter_guest_on_stack:
    stp x29, x30, [sp, #-16]!
    stp x19, x20, [sp, #-16]!
    mov x19, sp
    mrs x6, daif
    msr daifset, #0xf
    mov sp, x5
    msr daif, x6
    bl hv_enter_guest
    mrs x6, daif
    msr daifset, #0xf
    mov sp, x19
    msr daif, x6
    ldp x19, x20, [sp], #16
    ldp x29, x30, [sp], #16
    ret

.globl hv_exit_guest
.type hv_exit_guest, @function
hv_exit_guest:
    mrs x7, tpidr_el2
    ldr x6, =hv_saved_sp
    ldr x5, [x6, x7, LSL #3]
    mov sp, x5

    ldr x18, [sp], #16
    ldp x19, x20, [sp], #16
    ldp x21, x22, [sp], #16
    ldp x23, x24, [sp], #16
    ldp x25, x26, [sp], #16
    ldp x27, x28, [sp], #16
    ldp x29, x30, [sp], #16

    ret

/*
 * u64 hv_s2r_ctx_call(u64 *sp, u64 (*fn)(void *arg), void *arg)
 * void hv_s2r_ctx_resume(u64 *sp)
 *
 * hv_s2r_cpu.c: a core's way back to this point after it has lost its registers.  Everything
 * the caller expects kept is on the stack, below it only fn()'s frames.
 */
.globl hv_s2r_ctx_call
.type hv_s2r_ctx_call, @function
hv_s2r_ctx_call:
    stp x29, x30, [sp, #-16]!
    stp x27, x28, [sp, #-16]!
    stp x25, x26, [sp, #-16]!
    stp x23, x24, [sp, #-16]!
    stp x21, x22, [sp, #-16]!
    stp x19, x20, [sp, #-16]!
    str x18, [sp, #-16]!
    mov x9, sp
    str x9, [x0]
    mov x0, x2
    blr x1
.Lhv_s2r_ctx_back:
    ldr x18, [sp], #16
    ldp x19, x20, [sp], #16
    ldp x21, x22, [sp], #16
    ldp x23, x24, [sp], #16
    ldp x25, x26, [sp], #16
    ldp x27, x28, [sp], #16
    ldp x29, x30, [sp], #16
    ret

.globl hv_s2r_ctx_resume
.type hv_s2r_ctx_resume, @function
hv_s2r_ctx_resume:
    ldr x9, [x0]
    mov sp, x9
    mov x0, #1
    b .Lhv_s2r_ctx_back

/*
 * void hv_s2r_reenter(u64 sctlr, void *stack, void (*fn)(void))
 *
 * hv_s2r_cpu.c: from here fn() finds a core as the reset path hands it over: @sctlr has the MMU
 * and the data cache off, and nothing of the old stack is read again.  Does not return.
 */
.globl hv_s2r_reenter
.type hv_s2r_reenter, @function
hv_s2r_reenter:
    dsb sy
    msr SCTLR_EL1, x0       /* EL2's own, as HCR_EL2.E2H is set */
    isb
    mov sp, x1
    mov x29, xzr
    mov x30, xzr
    br x2
