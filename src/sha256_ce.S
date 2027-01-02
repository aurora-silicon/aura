/* SPDX-License-Identifier: MIT */
/*
 * ARMv8 Cryptography Extension (FEAT_SHA256) SHA-256 block compression and
 * runtime feature/FP-trap probe.
 *
 * Uses only caller-saved general-purpose (x0-x5) and SIMD/FP (v0-v7, v16-v21)
 * registers, never touching callee-saved v8-v15 or FPSR/FPCR. Safe to call
 * from both -mgeneral-regs-only / softfloat code and AAPCS64 FP_OBJECTS.
 */

.arch armv8-a+crypto

.section .rodata.aura_sha256_k, "a"
.balign 16
.Lsha256_k:
    .word 0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5
    .word 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5
    .word 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3
    .word 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174
    .word 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc
    .word 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da
    .word 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7
    .word 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967
    .word 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13
    .word 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85
    .word 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3
    .word 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070
    .word 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5
    .word 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3
    .word 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208
    .word 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2

/*
 * int aura_sha256_hw_ready(void)
 *
 * Returns 1 when FEAT_SHA256 is present (ID_AA64ISAR0_EL1.SHA2 >= 1) and
 * FP/SIMD execution is not trapped at the current exception level, else 0.
 * Read-only: never modifies CPACR_EL1, CPTR_EL2, or CPTR_EL3.
 */
.section .text.aura_sha256_hw_ready, "ax"
.globl aura_sha256_hw_ready
.type aura_sha256_hw_ready, @function
aura_sha256_hw_ready:
    mrs     x0, id_aa64isar0_el1
    ubfx    x0, x0, #12, #4
    cbz     x0, .Lhw_no

    mrs     x1, CurrentEL
    lsr     x1, x1, #2
    cmp     x1, #2
    b.eq    .Lhw_el2
    cmp     x1, #1
    b.eq    .Lhw_el1
    cmp     x1, #3
    b.ne    .Lhw_no

    mrs     x0, cptr_el3
    tbnz    x0, #10, .Lhw_no        /* CPTR_EL3.TFP == 1 traps FP/SIMD */
    b       .Lhw_yes

.Lhw_el2:
    mrs     x1, hcr_el2
    mrs     x0, cptr_el2
    tbz     x1, #34, .Lhw_el2_noe2h /* HCR_EL2.E2H == 0 uses TFP (bit 10) */
    tbz     x0, #20, .Lhw_no        /* E2H: CPTR_EL2.FPEN[0] == 0 traps EL2 */
    b       .Lhw_yes

.Lhw_el2_noe2h:
    tbnz    x0, #10, .Lhw_no        /* non-E2H: CPTR_EL2.TFP == 1 traps EL2 */
    b       .Lhw_yes

.Lhw_el1:
    mrs     x0, cpacr_el1
    tbz     x0, #20, .Lhw_no        /* CPACR_EL1.FPEN[0] == 0 traps EL1 */

.Lhw_yes:
    mov     w0, #1
    ret

.Lhw_no:
    mov     w0, #0
    ret

/* Four rounds with message schedule update for the next 16-round window. */
.macro sha256_quad_sched w0, w1, w2, w3, rk
    add     v20.4s, \w0\().4s, \rk\().4s
    mov     v21.16b, v0.16b
    sha256h q0, q1, v20.4s
    sha256h2 q1, q21, v20.4s
    sha256su0 \w0\().4s, \w1\().4s
    sha256su1 \w0\().4s, \w2\().4s, \w3\().4s
.endm

/* Four final rounds (48..63) without message schedule update. */
.macro sha256_quad_final w0, rk
    add     v20.4s, \w0\().4s, \rk\().4s
    mov     v21.16b, v0.16b
    sha256h q0, q1, v20.4s
    sha256h2 q1, q21, v20.4s
.endm

/*
 * void aura_sha256_blocks_ce(u32 state[8], const u8 *data, size_t blocks)
 *
 * Compresses `blocks` consecutive 64-byte big-endian message blocks into the
 * host-endian 8-word SHA-256 state. `data` may have arbitrary alignment.
 */
.section .text.aura_sha256_blocks_ce, "ax"
.globl aura_sha256_blocks_ce
.type aura_sha256_blocks_ce, @function
aura_sha256_blocks_ce:
    cbz     x2, .Lce_done

    adrp    x4, .Lsha256_k
    add     x4, x4, :lo12:.Lsha256_k
    ld1     {v0.4s, v1.4s}, [x0]

.Lce_block:
    /* .16b loads require only byte alignment under SCTLR.A = 1. */
    ld1     {v4.16b, v5.16b, v6.16b, v7.16b}, [x1], #64
    rev32   v4.16b, v4.16b
    rev32   v5.16b, v5.16b
    rev32   v6.16b, v6.16b
    rev32   v7.16b, v7.16b

    mov     v2.16b, v0.16b
    mov     v3.16b, v1.16b
    mov     x3, x4
    mov     w5, #3

    /* Rounds 0..47: 3 iterations of 16 rounds with schedule expansion. */
.Lce_rounds:
    ld1     {v16.4s, v17.4s, v18.4s, v19.4s}, [x3], #64
    sha256_quad_sched v4, v5, v6, v7, v16
    sha256_quad_sched v5, v6, v7, v4, v17
    sha256_quad_sched v6, v7, v4, v5, v18
    sha256_quad_sched v7, v4, v5, v6, v19
    subs    w5, w5, #1
    b.ne    .Lce_rounds

    /* Rounds 48..63: final 16 rounds, no further schedule needed. */
    ld1     {v16.4s, v17.4s, v18.4s, v19.4s}, [x3]
    sha256_quad_final v4, v16
    sha256_quad_final v5, v17
    sha256_quad_final v6, v18
    sha256_quad_final v7, v19

    add     v0.4s, v0.4s, v2.4s
    add     v1.4s, v1.4s, v3.4s

    subs    x2, x2, #1
    b.ne    .Lce_block

    st1     {v0.4s, v1.4s}, [x0]
.Lce_done:
    ret
