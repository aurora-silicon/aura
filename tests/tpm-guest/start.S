/* SPDX-License-Identifier: MIT */
.section .text.boot,"ax"
.global _start
_start:
    msr daifset, #15
    ldr x0, =0x42000000
    mov sp, x0
    mrs x0, CurrentEL
    bl check_guest
    /* QEMU Arm semihosting SYS_EXIT_EXTENDED, status from check_guest. */
    mov x1, #0x20000
    add x1, x1, #0x26
    stp x1, x0, [sp, #-16]!
    mov x1, sp
    mov x0, #0x20
    hlt #0xf000
1:  wfe
    b 1b
