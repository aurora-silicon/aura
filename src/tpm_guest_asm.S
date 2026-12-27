/* SPDX-License-Identifier: MIT */

#include "../build/build_cfg.h"

#include "exception.h"

/*
 * TPM_GUEST: aura's EL2 vector table while the guest runs (tpm_guest.c). Exceptions aura takes at
 * EL2 itself go where they always go (exception_asm.S). Those from the guest go through the NV2
 * ERET gate (_v_lower_sync, nv2_asm.S) and then to tpm_guest.c, which hands them to nv2.c and
 * keeps the rest away from exc_sync's stop-and-report path: a fault the monitor does not handle
 * becomes the guest's own, never the Mac's. Not the reset vector: RVBAR stays _vectors_start.
 */

.globl tpmg_exc_lower_sync
.globl tpmg_exc_lower_irq
.globl tpmg_exc_lower_fiq
.globl tpmg_exc_lower_serr
.globl tpmg_exc_cur_sync
.globl tpmg_exc_cur_serr

.section .text.tpmg_vectors, "ax"

.align 11
.globl tpmg_vectors
tpmg_vectors:
    /* Current EL with SP0: aura runs EL2h, so none of these is expected */
    b _v_sp0_sync
    .align 7
    b _v_sp0_irq
    .align 7
    b _v_sp0_fiq
    .align 7
    b _v_sp0_serr
    .align 7
    /* Current EL with SPx: aura's own (faults are noted for the crumbs first) */
    b _v_tpmg_cur_sync
    .align 7
    b _v_sp0_irq
    .align 7
    b _v_sp0_fiq
    .align 7
    b _v_tpmg_cur_serr
    .align 7
    /* Lower EL, AArch64: the guest */
    b _v_lower_sync
    .align 7
    b _v_tpmg_lower_irq
    .align 7
    b _v_tpmg_lower_fiq
    .align 7
    b _v_tpmg_lower_serr
    .align 7
    /* Lower EL, AArch32: never enabled (HCR_EL2.RW) */
    b _v_tpmg_lower_sync
    .align 7
    b _v_tpmg_lower_irq
    .align 7
    b _v_tpmg_lower_fiq
    .align 7
    b _v_tpmg_lower_serr
    .align 7

.macro tpmg_entry handler
    msr pan, #0
    sub sp, sp, #(SIZEOF_EXC_INFO - 32 * 8)
    str x30, [sp, #-16]!
    bl _exc_entry
    bl \handler
    b _exc_return
.endm

.globl _v_tpmg_lower_sync
.type _v_tpmg_lower_sync, @function
_v_tpmg_lower_sync:
    tpmg_entry tpmg_exc_lower_sync

.type _v_tpmg_lower_irq, @function
_v_tpmg_lower_irq:
    tpmg_entry tpmg_exc_lower_irq

.type _v_tpmg_lower_fiq, @function
_v_tpmg_lower_fiq:
    tpmg_entry tpmg_exc_lower_fiq

.type _v_tpmg_lower_serr, @function
_v_tpmg_lower_serr:
    tpmg_entry tpmg_exc_lower_serr

.type _v_tpmg_cur_sync, @function
_v_tpmg_cur_sync:
    tpmg_entry tpmg_exc_cur_sync

.type _v_tpmg_cur_serr, @function
_v_tpmg_cur_serr:
    tpmg_entry tpmg_exc_cur_serr

/* tpmg_switch_stack(sp, fn, arg): run fn(arg) on another stack; fn does not return. */
.text
.globl tpmg_switch_stack
.type tpmg_switch_stack, @function
tpmg_switch_stack:
    mov sp, x0
    mov x0, x2
    br x1

.globl tpmg_wfi_el2
.type tpmg_wfi_el2, @function
tpmg_wfi_el2:
    stp x29, x30, [sp, #-128]!
    mov x29, sp
    stp x19, x20, [sp, #16]
    stp x21, x22, [sp, #32]
    stp x23, x24, [sp, #48]
    stp x25, x26, [sp, #64]
    stp x27, x28, [sp, #80]
    stp x18, x1,  [sp, #96]
    mrs x2, elr_el2
    mrs x3, spsr_el2
    stp x2, x3,   [sp, #112]
    msr hcr_el2, x0
    isb
    dsb sy
    wfi
    isb
    ldp x2, x3,   [sp, #112]
    msr elr_el2, x2
    msr spsr_el2, x3
    ldp x18, x1,  [sp, #96]
    msr hcr_el2, x1
    isb
    ldp x19, x20, [sp, #16]
    ldp x21, x22, [sp, #32]
    ldp x23, x24, [sp, #48]
    ldp x25, x26, [sp, #64]
    ldp x27, x28, [sp, #80]
    ldp x29, x30, [sp], #128
    ret

#ifdef TPMG_SMOKE
/*
 * The smoke-run guest (tpm_guest.c, TPMG_SMOKE). Position independent: aura copies
 * [tpmg_smoke_stub_start, tpmg_smoke_stub_end) to a 128 KiB buffer in guest RAM (16 KiB aligned)
 * and enters tpmg_smoke_stub_entry at virtual EL2 with x0 = the buffer; its first 2 KiB are the
 * vectors. Parameters at +0x7f00: a device register to read, the TIS window or 0. A 4K-granule
 * table at +0x8000 (1 GiB blocks), a 16K-granule one at +0x10000 (32 MiB blocks); the stack ends
 * at +0x20000. Every step sets x27 = its number and x28 = where to resume if it faults (aura turns
 * the guest's MMU off and resumes there, see smoke_recover), and ends with hvc #0x100+n, x0-x3
 * holding what it read. The vectors report with hvc #0x1fe. The last step (a BRK) ends the run.
 */
.section .text.tpmg_smoke, "ax"
.align 11
.globl tpmg_smoke_stub_start
tpmg_smoke_stub_start:
.rept 16
    mrs x0, esr_el1
    mrs x1, elr_el1
    mrs x2, far_el1
    mrs x3, spsr_el1
    hvc #0x1fe
    b .
    .align 7
.endr

.macro step n
    mov x27, #\n
    adr x28, .Lafter\n
.endm

.macro done n
    hvc #(0x100 + \n)
.Lafter\n:
.endm

/* An MMU-on attempt (a 4K level-0 table at +0x9000 points at the level-1 one): the registers by their EL2 (trapped) or EL1 (native) names, a load with the
 * MMU on, then off again. */
.macro mmu_try n, tcr, tbl, sfx
    step \n
    tlbi vmalle1
    dsb sy
    isb
    mov x0, #0xff00
    msr mair_\sfx, x0
    ldr x0, =\tcr
    msr tcr_\sfx, x0
    add x0, x19, #\tbl
    msr ttbr0_\sfx, x0
    isb
    mrs x0, sctlr_\sfx
    orr x0, x0, #1
    orr x0, x0, #(1 << 2)
    orr x0, x0, #(1 << 12)
    bic x0, x0, #(1 << 1)
    bic x0, x0, #(1 << 19)
    msr sctlr_\sfx, x0
    isb
    ldr x1, [sp, #-8]
    mrs x2, sctlr_\sfx
    mrs x0, tcr_\sfx
    bic x2, x2, #1
    bic x2, x2, #(1 << 2)
    msr sctlr_\sfx, x2
    isb
    tlbi vmalle1
    dsb sy
    isb
    done \n
.endm

.globl tpmg_smoke_stub_entry
tpmg_smoke_stub_entry:
    mov x19, x0
    ldr x20, [x19, #0x7f00]
    ldr x21, [x19, #0x7f08]
    step 1 /* CurrentEL (FEAT_NV: reads EL2) */
    mrs x0, CurrentEL
    done 1
    step 2 /* SCTLR_EL2 read-modify-write, I-cache on (save_boot_params) */
    mrs x0, sctlr_el2
    orr x0, x0, #(1 << 12)
    msr sctlr_el2, x0
    isb
    mrs x0, sctlr_el2
    done 2
    step 3
    ic iallu
    dsb sy
    isb
    done 3
    step 4 /* HCR_EL2 (NV2: from the VNCR page), U-Boot's E2H test */
    mrs x0, hcr_el2
    done 4
    step 5 /* its vectors (start.S E2H path) */
    msr vbar_el1, x19
    isb
    mrs x0, vbar_el1
    done 5
    step 6 /* CPACR_EL1 FP on, one FP instruction */
    mov x0, #(3 << 20)
    msr cpacr_el1, x0
    isb
    fmov d0, x19
    fmov x0, d0
    done 6
    step 7
    msr daifclr, #4
    mrs x0, daif
    done 7
    step 8
    mrs x0, midr_el1
    mrs x1, mpidr_el1
    done 8
    step 9 /* ID registers (HCR.TID3) */
    mrs x0, id_aa64mmfr0_el1
    mrs x1, id_aa64pfr0_el1
    mrs x2, S3_0_C0_C7_4 /* ID_AA64MMFR4_EL1 */
    done 9
    step 10
    mrs x0, cntfrq_el0
    mrs x1, cntpct_el0
    mov x3, #1000
1:  subs x3, x3, #1
    b.ne 1b
    mrs x2, cntpct_el0
    done 10
    step 11
    tlbi alle2
    dsb sy
    isb
    tlbi vmalle1
    dsb sy
    isb
    done 11
    step 12
    mov x0, sp
    dc civac, x0
    dc cisw, xzr
    dsb sy
    done 12
    step 13 /* the tables: 4K (1 GiB blocks) and 16K (32 MiB blocks); device below 0x8_0000_0000 */
    add x4, x19, #0x8000
    mov x5, #0
2:  lsl x6, x5, #30
    cmp x5, #32
    b.hs 3f
    ldr x7, =0x0060000000000401
    b 4f
3:  ldr x7, =0x705
4:  orr x6, x6, x7
    str x6, [x4, x5, lsl #3]
    add x5, x5, #1
    cmp x5, #512
    b.lo 2b
    add x4, x19, #0x10000
    mov x5, #0
5:  lsl x6, x5, #25
    cmp x5, #1024
    b.hs 6f
    ldr x7, =0x0060000000000401
    b 7f
6:  ldr x7, =0x705
7:  orr x6, x6, x7
    str x6, [x4, x5, lsl #3]
    add x5, x5, #1
    cmp x5, #2048
    b.lo 5b
    add x4, x19, #0x9000
    add x6, x19, #0x8000
    orr x6, x6, #3 /* table descriptor */
    str x6, [x4]
    mov x5, #1
10: str xzr, [x4, x5, lsl #3]
    add x5, x5, #1
    cmp x5, #512
    b.lo 10b
    dsb sy
    add x4, x19, #0x8000
    ldr x0, [x4, #8 * 32]
    add x4, x19, #0x10000
    ldr x1, [x4, #8 * 1024]
    done 13
    /* 14: U-Boot's own TCR at an effective EL1 (ips 1, 36-bit VA, TG1 4K), by the EL2 names */
    mmu_try 14, 0x18080351C, 0x8000, el2
    /* 15: the S1 smoke's TCR (IPS 40 bits, TG1 0, T0SZ 25) */
    mmu_try 15, 0x200803519, 0x8000, el2
    /* 16: 15 with a valid TG1 (4K) */
    mmu_try 16, 0x280803519, 0x8000, el2
    /* 17: 15 with IPS 36 bits (the implemented PA size) */
    mmu_try 17, 0x100803519, 0x8000, el2
    /* 18: 14 by the EL1 names: the hardware registers directly, no trap */
    mmu_try 18, 0x18080351C, 0x8000, el1
    /* 19: 16K granule, 36-bit VA, as Linux and XNU run */
    mmu_try 19, 0x14080B51C, 0x10000, el2
    /* 20: 18 with HCR_EL2.NV|NV2 cleared by aura (hvc #0x1f0/0x1f1): a plain EL1 guest */
    hvc #0x1f0
    mmu_try 20, 0x18080351C, 0x8000, el1
    hvc #0x1f1
    /* 21: 18 under aura's identity stage 2 (hvc #0x1f2/0x1f3: HCR_EL2.VM on/off) */
    hvc #0x1f2
    mmu_try 21, 0x18080351C, 0x8000, el1
    hvc #0x1f3
    /* 22: 4K with a 48-bit VA (T0SZ 16): the walk starts at level 0 (table at +0x9000) */
    mmu_try 22, 0x180803510, 0x9000, el1
    /* 23: 18 with NV|NV2 cleared AND under the stage 2 */
    hvc #0x1f0
    hvc #0x1f2
    mmu_try 23, 0x18080351C, 0x8000, el1
    hvc #0x1f3
    hvc #0x1f1
    /* 24: the 16K configuration (19), left on for 25-27 (which a fault here skips) */
    mov x27, #24
    adr x28, .Lafter27
    tlbi vmalle1
    dsb sy
    isb
    mov x0, #0xff00
    msr mair_el2, x0
    ldr x0, =0x14080B51C
    msr tcr_el2, x0
    add x0, x19, #0x10000
    msr ttbr0_el2, x0
    isb
    mrs x0, sctlr_el2
    orr x0, x0, #1
    orr x0, x0, #(1 << 2)
    orr x0, x0, #(1 << 12)
    bic x0, x0, #(1 << 1)
    bic x0, x0, #(1 << 19)
    msr sctlr_el2, x0
    isb
    mrs x0, sctlr_el2
    hvc #0x118
    mov x27, #25 /* memory with the MMU on */
    sub sp, sp, #16
    str x19, [sp]
    ldr x1, [sp]
    add sp, sp, #16
    mov x0, sp
    dc civac, x0
    dsb sy
    hvc #0x119
    mov x27, #26 /* a device register */
    ldr w0, [x20]
    hvc #0x11a
    mov x27, #27 /* the TIS window (stage 2 on only) */
    mov x0, #-1
    mov x1, #-1
    cbz x21, 8f
    ldr w0, [x21, #0xf00]
    ldrb w1, [x21]
8:  done 27
    step 28 /* MMU off */
    mrs x0, sctlr_el2
    bic x0, x0, #1
    bic x0, x0, #(1 << 2)
    msr sctlr_el2, x0
    isb
    tlbi vmalle1
    dsb sy
    isb
    done 28
    step 29 /* its EL1 physical timer (enabled, masked) and CNTHCTL_EL2 */
    mrs x1, cntpct_el0
    add x1, x1, #0x100000
    msr cntp_cval_el0, x1
    mov x0, #3
    msr cntp_ctl_el0, x0
    isb
    mrs x0, cntp_ctl_el0
    msr cntp_ctl_el0, xzr
    mrs x1, cnthctl_el2
    done 29
    step 30 /* PSCI_VERSION over SMC (HCR.TSC) */
    mov x0, #0x84000000
    smc #0
    done 30
    step 31 /* an ERET to its own EL2h (the NV ERET gate) */
    adr x0, 9f
    msr elr_el1, x0
    mov x0, #0x3c9
    msr spsr_el1, x0
    eret
9:  mrs x0, CurrentEL
    done 31
    /* 32: an exception into its own vectors (BRK, EC 0x3c): the end */
    mov x27, #32
    mov x28, #0
    brk #0x5a
    b .
.ltorg
.globl tpmg_smoke_stub_end
tpmg_smoke_stub_end:
#endif
