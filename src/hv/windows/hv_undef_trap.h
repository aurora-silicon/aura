/* SPDX-License-Identifier: MIT */

#ifndef HV_UNDEF_TRAP_H
#define HV_UNDEF_TRAP_H

#include "../../types.h"

/*
 * The HVCs aura plants in guest code on a chip without the PMUv3 bank and the GIC CPU interface
 * registers (hv_exc_undef.c): one in place of each access to such a register, one in place of the
 * first instruction of a synchronous exception vector.
 *
 * The immediate names the instruction it replaced, so the HVC can be served wherever the guest
 * moves the code to, and by any instance of aura. The second matters for hibernation: the image
 * holds the guest's code as this instance patched it, and the instance that serves it after the
 * resume has never seen that code. The values below are therefore a format stored on disk: do not
 * give one a new meaning.
 *
 *   0x4d31            table-backed vector branch: the displaced word is in
 *                     t8142_undef_vec[] of the instance that wrote it
 *   0x4e00 .. 0x7fff  reserved: older instances put an index into a table of their own here
 *   0x8000 .. 0xa9ff  a register access: register << 6 | read << 5 | Rt
 *   0xaa00 .. 0xbfff  a short forward B in a vector: 0xaa00 + word offset
 *   0xc000 .. 0xffff  a vector's first instruction: form << 12 | operand
 */
#define HV_UNDEF_TRAP_IMM_TABLE  0x4d31
#define HV_UNDEF_TRAP_IMM_OLD    0x4e00
#define HV_UNDEF_TRAP_IMM_SITE   0x8000
#define HV_UNDEF_TRAP_IMM_BRANCH 0xaa00
#define HV_UNDEF_TRAP_IMM_VECTOR 0xc000

#define HV_UNDEF_TRAP_HVC(imm) (0xd4000002U | ((u32)(imm) << 5))

/* The op0 = 3 register groups an access can name: op1, CRn, first CRm, CRms, first index. */
static const struct {
    u8 op1, crn, crm, count, first;
} hv_undef_trap_group[] = {
    {0, 12, 8, 8, 104}, /* ICC_*_EL1: first, a guest uses them on every interrupt */
    {0, 4, 6, 1, 96},   /* ICC_PMR_EL1 */
    {3, 9, 12, 3, 0},   /* PMCR_EL0 .. PMOVSSET_EL0 */
    {3, 14, 8, 8, 24},  /* PMEVCNTR<n>_EL0, PMEVTYPER<n>_EL0, PMCCFILTR_EL0 */
    {0, 9, 14, 1, 88},  /* PMINTENSET_EL1, PMINTENCLR_EL1, PMMIR_EL1 */
};
#define HV_UNDEF_TRAP_GROUPS (sizeof(hv_undef_trap_group) / sizeof(hv_undef_trap_group[0]))

/* A vector's first instruction. The operand of each form is 12 bits. */
enum hv_undef_trap_form {
    HV_UNDEF_TRAP_FIXED = 0,  /* an index into hv_undef_trap_fixed[] */
    HV_UNDEF_TRAP_SUB_SP = 1, /* SUB SP, SP, #imm12 */
    HV_UNDEF_TRAP_ADD_SP = 2, /* ADD SP, SP, #imm12 */
    HV_UNDEF_TRAP_MRS = 3,    /* MRS Xt: index into hv_undef_trap_mrs[] << 5 | Rt */
};

static const u32 hv_undef_trap_fixed[] = {
    0xd503201fU, /* NOP */
    0xd503241fU, /* BTI */
    0xd503245fU, /* BTI c */
    0xd503249fU, /* BTI j */
    0xd50324dfU, /* BTI jc */
    0xd50040bfU, /* MSR SPSel, #0 */
    0xd518421fU, /* MSR SPSel, XZR */
    0xd50041bfU, /* MSR SPSel, #1 */
};

static const u32 hv_undef_trap_mrs[] = {
    0xd5384020U, /* ELR_EL1 */
    0xd5384000U, /* SPSR_EL1 */
    0xd5385200U, /* ESR_EL1 */
    0xd5384100U, /* SP_EL0 */
};

/* An HVC immediate only aura uses, whether or not this instance can still serve it. */
static inline bool hv_undef_trap_is_ours(u32 imm)
{
    return imm == HV_UNDEF_TRAP_IMM_TABLE || (imm >= HV_UNDEF_TRAP_IMM_OLD && imm <= 0xffff);
}

/* The HVC in place of an MRS or MSR, 0 if no immediate names that register. */
static inline u32 hv_undef_trap_encode_site(u32 insn)
{
    if ((insn & 0xffd80000U) != 0xd5180000U) /* MRS or MSR (register), op0 = 3 */
        return 0;

    u32 op1 = (insn >> 16) & 7, crn = (insn >> 12) & 0xf, crm = (insn >> 8) & 0xf;

    for (u32 i = 0; i < HV_UNDEF_TRAP_GROUPS; i++) {
        if (hv_undef_trap_group[i].op1 != op1 || hv_undef_trap_group[i].crn != crn ||
            crm < hv_undef_trap_group[i].crm ||
            crm >= (u32)hv_undef_trap_group[i].crm + hv_undef_trap_group[i].count)
            continue;
        u32 reg = hv_undef_trap_group[i].first + ((crm - hv_undef_trap_group[i].crm) << 3) +
                  ((insn >> 5) & 7);
        return HV_UNDEF_TRAP_HVC(HV_UNDEF_TRAP_IMM_SITE | reg << 6 | ((insn >> 21) & 1) << 5 |
                                 (insn & 0x1f));
    }
    return 0;
}

/* The MRS or MSR an immediate stands for, 0 if it stands for none. */
static inline u32 hv_undef_trap_site_insn(u32 imm)
{
    if (imm < HV_UNDEF_TRAP_IMM_SITE || imm >= HV_UNDEF_TRAP_IMM_BRANCH)
        return 0;

    u32 reg = (imm >> 6) & 0xff;

    for (u32 i = 0; i < HV_UNDEF_TRAP_GROUPS; i++) {
        u32 first = hv_undef_trap_group[i].first;

        if (reg < first || reg >= first + ((u32)hv_undef_trap_group[i].count << 3))
            continue;
        return 0xd5180000U | ((imm >> 5) & 1) << 21 | (u32)hv_undef_trap_group[i].op1 << 16 |
               (u32)hv_undef_trap_group[i].crn << 12 |
               (hv_undef_trap_group[i].crm + ((reg - first) >> 3)) << 8 | (reg & 7) << 5 |
               (imm & 0x1f);
    }
    return 0;
}

/* The HVC in place of a vector's first instruction, 0 if the instruction does not fit in one. */
static inline u32 hv_undef_trap_encode_vector(u32 insn)
{
    u32 form, operand;

    /* Register IDs end at 167, leaving 0x1600 immediates for branches.
     * Keep the relative offset so moving a vector preserves its target.
     * Negative and longer displacements still need a table entry. */
    if ((insn & 0xfc000000U) == 0x14000000U) {
        u32 words = insn & 0x03ffffffU;
        if (words < HV_UNDEF_TRAP_IMM_VECTOR - HV_UNDEF_TRAP_IMM_BRANCH)
            return HV_UNDEF_TRAP_HVC(HV_UNDEF_TRAP_IMM_BRANCH + words);
        return 0;
    }

    if ((insn & 0xffc003ffU) == 0xd10003ffU || (insn & 0xffc003ffU) == 0x910003ffU) {
        form = (insn >> 30) & 1 ? HV_UNDEF_TRAP_SUB_SP : HV_UNDEF_TRAP_ADD_SP;
        operand = (insn >> 10) & 0xfff;
        return HV_UNDEF_TRAP_HVC(HV_UNDEF_TRAP_IMM_VECTOR | form << 12 | operand);
    }
    for (u32 i = 0; i < sizeof(hv_undef_trap_fixed) / sizeof(u32); i++)
        if (insn == hv_undef_trap_fixed[i])
            return HV_UNDEF_TRAP_HVC(HV_UNDEF_TRAP_IMM_VECTOR | HV_UNDEF_TRAP_FIXED << 12 | i);
    for (u32 i = 0; i < sizeof(hv_undef_trap_mrs) / sizeof(u32); i++)
        if ((insn & ~0x1fU) == hv_undef_trap_mrs[i])
            return HV_UNDEF_TRAP_HVC(HV_UNDEF_TRAP_IMM_VECTOR | HV_UNDEF_TRAP_MRS << 12 | i << 5 |
                                     (insn & 0x1f));
    return 0;
}

/* The vector instruction an immediate stands for, 0 if it stands for none. */
static inline u32 hv_undef_trap_vector_insn(u32 imm)
{
    if (imm >= HV_UNDEF_TRAP_IMM_BRANCH && imm < HV_UNDEF_TRAP_IMM_VECTOR)
        return 0x14000000U | (imm - HV_UNDEF_TRAP_IMM_BRANCH);
    if (imm < HV_UNDEF_TRAP_IMM_VECTOR || imm > 0xffff)
        return 0;

    u32 operand = imm & 0xfff;

    switch ((imm >> 12) & 3) {
        case HV_UNDEF_TRAP_SUB_SP:
            return 0xd10003ffU | operand << 10;
        case HV_UNDEF_TRAP_ADD_SP:
            return 0x910003ffU | operand << 10;
        case HV_UNDEF_TRAP_MRS:
            if (operand >> 5 >= sizeof(hv_undef_trap_mrs) / sizeof(u32))
                return 0;
            return hv_undef_trap_mrs[operand >> 5] | (operand & 0x1f);
        default:
            if (operand >= sizeof(hv_undef_trap_fixed) / sizeof(u32))
                return 0;
            return hv_undef_trap_fixed[operand];
    }
}

/* The immediate of an HVC instruction word, 0 for any other word. */
static inline u32 hv_undef_trap_hvc_imm(u32 word)
{
    return (word & 0xffe0001fU) == 0xd4000002U ? (word >> 5) & 0xffff : 0;
}

#endif
