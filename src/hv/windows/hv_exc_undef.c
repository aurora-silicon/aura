/* SPDX-License-Identifier: MIT */

#include "hv_exc_internal.h"

/*
 * Chip tag for the absent-PMUv3 recovery's console lines.  The recovery started on T8142
 * and keeps its "HV: T8142: ..." lines there byte for byte; on T8152 the same lines say
 * T8152, so a J804 log never claims to come from J813.
 */
const char *hv_absent_pmu_chip(void)
{
    const char *name = hv_soc_caps_get()->name;
    if (!name || !strcmp(name, "generic"))
        return "T8142";
    return name;
}

/*
 * Stage-1 + stage-2 translate for the absent-PMUv3 recovery, which reads and writes guest
 * text through EL2's own mapping of the result.  On T8152 the result must also lie inside
 * the guest RAM window with `len` bytes to spare: the only other things stage 2 maps there
 * are device pages (the AIC, Device-nGnRnE), and an EL2 read of one of those is not a
 * harmless probe -- reading AIC EVENT acknowledges an interrupt.  The image sweep and the
 * module walk probe guest VAs they have only guessed at, so this is not hypothetical.
 * Other chips keep the plain translation they had.
 */
static u64 hv_absent_pmu_translate(u64 va, bool w, u64 len)
{
    u64 pa;

    /*
     * Walk a TTBR1 (kernel) VA with EL1 permissions whatever EL the guest was in
     * when the tick interrupted it; user VAs keep the trapped EL's regime.
     */
    if ((hv_absent_pmuv3() || hv_nv2_cpu_in_vm()) && (va & BIT(55)))
        pa = hv_translate_el(va, false, w, 1, NULL);
    else
        pa = hv_translate(va, false, w, NULL);

    if (!pa && hv_nv2_cpu_in_vm())
        pa = hv_nv2_translate_l2_va(va, w);

    if (pa && (!hv_pt_is_ram(pa) || (len > 1 && !hv_pt_is_ram(pa + len - 1))))
        return 0;

    return pa;
}

/*
 * T8142 reports accesses to its absent architectural PMUv3 register bank as
 * an EL1 undefined instruction instead of producing an MDCR_EL2 sysreg trap.
 * Mu's exception vector therefore forwards the raw architectural system-
 * register instruction through one generic HVC.  Decode the instruction here
 * and feed it into the same EL2 PMU backend used for real ESR_EC_MSR traps.
 * No PMU policy or Microsoft-image rewriting lives in firmware.
 */
/*
 * `probe` asks only "would we service this instruction", and must not change
 * anything while asking.  The image scan tests every word in the guest's text
 * through this path, so a probe that took the write case would push a zero into
 * emulated state hundreds of times before the guest ran at all.  Probing forces
 * the read case: it answers the same membership question because that is
 * decided by the register, not the direction.
 */
static bool hv_t8142_sysreg_assist_impl(u32 instruction, u64 input, u64 *output, bool probe)
{
    bool is_read;

    switch (instruction & 0xffe00000U) {
        case 0xd5200000U: /* MRS Xt, system-register */
            is_read = true;
            break;
        case 0xd5000000U: /* MSR system-register, Xt */
            is_read = false;
            break;
        default:
            return false;
    }

    u64 reg = (((u64)(instruction >> 19) & 0x3) << ESR_ISS_MSR_OP0_SHIFT) |
              (((u64)(instruction >> 5) & 0x7) << ESR_ISS_MSR_OP2_SHIFT) |
              (((u64)(instruction >> 16) & 0x7) << ESR_ISS_MSR_OP1_SHIFT) |
              (((u64)(instruction >> 12) & 0xf) << ESR_ISS_MSR_CRn_SHIFT) |
              (((u64)(instruction >> 8) & 0xf) << ESR_ISS_MSR_CRm_SHIFT);
    u64 rt = instruction & 0x1f;
    u64 regs[32] = {0};

    if (probe)
        is_read = true;

    regs[rt] = input;
    /*
     * Both absent register files go through here, so the pre-emptive image
     * scan's "is this something we can service" predicate and the HVC handler
     * that later services it are the same decision by construction.
     */
    if (!hv_handle_software_pmu(reg, is_read, rt, regs) &&
        !hv_handle_t8142_gic_cpuif(reg, is_read, rt, regs, probe))
        return false;

    if (output)
        *output = regs[rt];
    return true;
}

bool hv_handle_t8142_sysreg_assist(u32 instruction, u64 input, u64 *output)
{
    /* Preserve the software PMU's timer scale and epoch without constructing
     * generic scratch for this exact read. GIC carrier paths still need the
     * generic zeroed register array, including non-destination registers. */
    if (hv_absent_pmuv3() && !cpu_features->apple_sysregs_unlocked &&
        (instruction & 0xffffffe0U) == 0xd53b9d00U) { /* MRS Xt, PMCCNTR_EL0 */
        u64 value = hv_host_counter();
        if (output)
            *output = value;
        return true;
    }
    return hv_t8142_sysreg_assist_impl(instruction, input, output, false);
}

/* Same decoder, asked without consequences -- see hv_t8142_sysreg_assist_impl. */
static bool hv_t8142_insn_is_absent_reg(u32 instruction)
{
    return hv_t8142_sysreg_assist_impl(instruction, 0, NULL, true);
}

/*
 * Recover a guest wedged on an access to a system register T8142 does not
 * implement.
 *
 * T8142 has no architectural PMUv3 bank at all -- PMCR_EL0 and friends do not
 * decode, measured from EL2 where nothing is trapping.  An access from EL1 is
 * therefore an undefined instruction delivered straight to EL1, and EL2 gets
 * no say: UNDEF is taken before MDCR_EL2.TPM can classify the access, so the
 * trap we would need never happens.  The firmware-side assist in Mu's
 * ArmExceptionLib covers this only while UEFI still owns VBAR_EL1.
 *
 * The Windows boot manager installs its own vectors and then runs an ungated
 * PMUv3 init.  Its undefined-instruction vector captures ELR/SPSR/ESR and
 * parks on a branch-to-self, which is a silent hang: no console output, no
 * firmware fault dump, nothing on the panel.
 *
 * So recover after the fact.  A guest PC sitting on a branch-to-self is
 * provably wedged -- that is the gate, and it is exact rather than heuristic.
 * The faulting access is then emulated with the same backend the HVC path
 * uses, and the guest's exception entry is unwound: resume at the instruction
 * after the access, with the PSTATE the guest had before it faulted.
 *
 * This is safe here specifically because the vector entry is reached directly
 * from the exception with no prologue, so it clobbers only x1/x2/x3 while
 * capturing the fault state; the faulting instruction's destination register
 * is untouched.  A guest whose handler saved and reused more state than that
 * could not be resumed this way.
 */
/*
 * AArch64 synchronous "current EL" vector slots.  Which one a fault uses
 * depends on the stack pointer the guest is running on, i.e. PSTATE.SP: EL1t
 * (SP_EL0) takes the 0x000 slot, EL1h (SP_ELx) takes 0x200.  This is not
 * academic here -- the Windows boot manager runs EL1h and the NT kernel runs
 * EL1t, so a redirect that assumed either one alone would silently do nothing
 * for the other.
 */
#define HV_VECTOR_SYNC_CURRENT_SP0 0x000
#define HV_VECTOR_SYNC_CURRENT_SPX 0x200
#define HV_VECTOR_SYNC_SLOT(spsr)                                                                  \
    (((spsr) & 1) ? HV_VECTOR_SYNC_CURRENT_SPX : HV_VECTOR_SYNC_CURRENT_SP0)
/*
 * Synchronous exceptions taken *from* EL0, which use a different slot entirely:
 * the "lower EL, AArch64" quarter of the table.  This is the only vector an
 * undefined instruction executed by a user-mode process can reach, so it is the
 * only place EL2 can intercept one -- nothing a process executes can trap to
 * EL2 directly (HVC is UNDEFINED at EL0), which rules out the instruction-site
 * replacement used for kernel images.
 */
#define HV_VECTOR_SYNC_LOWER_A64 0x400
/*
 * What aura writes in place of a displaced instruction is an HVC whose immediate names that
 * instruction (hv_undef_trap.h).
 *
 * Addressing a replaced access by location does not survive the guest moving the code: Windows
 * relocates driver text after load -- import optimisation copies it into pool pages -- so a copy
 * holds a perfectly good HVC of ours at a VA we never patched and a PA we never wrote. An index
 * into a table of ours does survive that, but not hibernation: the image brings the patched code
 * back under an aura that starts with an empty table, where the same index is no register or a
 * different one, and a vector without a record has lost its first instruction.
 *
 * So nothing in guest memory may need state of this instance to be served. The one exception is a
 * vector with an out-of-range branch (hv_t8142_vector_trap). The immediates do not collide with Mu's
 * forwarding calls, which are identified by a magic in a register (HV_SYSREG_ASSIST_CALL_MAGIC).
 */

/*
 * Every vector we have redirected, not just the most recent one.
 *
 * A guest moves between vector tables constantly -- the boot manager calls back
 * into UEFI boot services, which run under the firmware's own VBAR, so the two
 * alternate many times a second.  Redirecting only the table in use at the last
 * observation means the other one is unprotected exactly when the guest returns
 * to it, which reintroduces the hang it was meant to prevent.  The tables are
 * independent memory, so simply keep them all redirected.
 */
static DECLARE_SPINLOCK(t8142_vec_lock);
struct hv_t8142_undef_vec t8142_undef_vec[HV_T8142_MAX_UNDEF_VECTORS];
u32 t8142_undef_vec_count;

/*
 * Several virtual EL2 CPUs can take UNDEF on the same register access before
 * any of them reaches the vector. The first handler can replace the access
 * with a NOP (e.g. PMINTENCLR_EL1 during Hyper-V shutdown). A later handler
 * must still emulate the instruction its CPU fetched, using that CPU's Rt.
 *
 * Writers hold t8142_scan_lock. Publish immutable entries before modifying
 * guest text. A reader that sees the replacement can then find its original
 * without acquiring the scanner lock from the exception path.
 */
struct hv_vel2_patch {
    u64 va, pa;
    u32 original, replacement;
};
static struct hv_vel2_patch vel2_patches[128];
static u32 vel2_patch_count;

static u32 hv_vel2_fault_insn(u64 va, u64 pa, u32 word)
{
    /* Pair the instruction load with the publisher's store barrier below. */
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    u32 count = __atomic_load_n(&vel2_patch_count, __ATOMIC_ACQUIRE);
    while (count) {
        const struct hv_vel2_patch *p = &vel2_patches[--count];
        if (p->pa == pa && p->va == va)
            return p->replacement == word ? p->original : word;
    }
    return word;
}

/*
 * Emulate the undefined-instruction fault the guest is currently sitting in.
 *
 * Reads the guest's pending fault state via the _EL12 aliases (under E2H the
 * plain _EL1 names would read m1n1's own registers), emulates the faulting
 * system-register access with the same backend the HVC path uses, and unwinds
 * the guest's exception entry so it resumes after the access with the PSTATE
 * it had before faulting.
 */
static bool hv_emulate_t8142_pending_undef(struct exc_info *ctx, bool from_vector, u32 *insn_out,
                                           u64 *pc_out)
{
    if (!hv_windows_guest_compat_enabled())
        return false;

    u64 esr12 = mrs(ESR_EL12);
    /* EC 0 is UNDEF. The IL bit may be clear, so 0x02000000 is not the only encoding. */
    if (FIELD_GET(ESR_EC, esr12) != ESR_EC_UNKNOWN) {
        /*
         * Apple M5 (T8142) delivers EC=0x18 directly to EL1 when CCSIDR_EL1
         * (S3_1_C0_C0_0) is read with CSSELR_EL1 selecting an absent cache
         * level (e.g., L2 I-cache on unified L2). Emulate safely here.
         */
        if (hv_nv2_cpu_armed() && FIELD_GET(ESR_EC, esr12) == ESR_EC_MSR &&
            (esr12 & (ESR_ISS_MSR_OP0 | ESR_ISS_MSR_OP2 | ESR_ISS_MSR_OP1 |
                      ESR_ISS_MSR_CRn | ESR_ISS_MSR_CRm | ESR_ISS_MSR_DIR)) ==
                (SYSREG_ISS(sys_reg(3, 1, 0, 0, 0)) | ESR_ISS_MSR_DIR)) {
            u64 rt = FIELD_GET(ESR_ISS_MSR_Rt, esr12);
            u64 fault_pc = mrs(ELR_EL12);
            if (rt < 31)
                ctx->regs[rt] = hv_nv2_read_ccsidr_pub(true);
            ctx->elr = fault_pc + 4;
            u64 spsr = mrs(SPSR_EL12);
            if (hv_nv2_cpu_in_vel2() && !(spsr & 0x10) && ((spsr & 0xf) == 8 || (spsr & 0xf) == 9))
                spsr -= 4;
            ctx->spsr = spsr;
            if (insn_out)
                *insn_out = 0xd5390000U | (u32)rt;
            if (pc_out)
                *pc_out = fault_pc;
            return true;
        }
        return false;
    }

    u64 fault_pc = mrs(ELR_EL12);
    u64 spsr = mrs(SPSR_EL12);
    bool from_el0 = (spsr & 0x1f) == 0;
    u64 insn_pa;
    if (from_el0 && (fault_pc & BIT(55)))
        return false;
    if (hv_absent_pmuv3() && from_el0) {
        if (fault_pc & 3)
            return false;
        insn_pa = hv_translate_el(fault_pc, false, false, 0, NULL);
        if (insn_pa && (!hv_pt_is_ram(insn_pa) || !hv_pt_is_ram(insn_pa + 3)))
            insn_pa = 0;
    } else {
        insn_pa = hv_absent_pmu_translate(fault_pc, false, 4);
    }
    if (!insn_pa && hv_nv2_cpu_in_vm())
        insn_pa = hv_nv2_translate_l2_insn_sw(fault_pc, from_el0);
    if (!insn_pa) {
        static u32 fail_log;
        if (fail_log < 8) {
            fail_log++;
            printf("HV: %s[c%d]: UNDEF translate failed pc=0x%lx spsr=0x%lx ttbr0=0x%lx "
                   "ttbr1=0x%lx tcr=0x%lx vm=%d\n",
                   hv_absent_pmu_chip(), smp_id(), fault_pc, mrs(SPSR_EL12), mrs(TTBR0_EL12),
                   mrs(TTBR1_EL12), mrs(TCR_EL12), (int)hv_nv2_cpu_in_vm());
        }
        return false;
    }

    u32 insn = read32(insn_pa);
    if (from_vector && hv_nv2_cpu_in_vel2() && !(spsr & 0x10) && (spsr & 0xc))
        insn = hv_vel2_fault_insn(fault_pc, insn_pa, insn);

    /*
     * Never emulate EL1-privileged sysregs (or any MSR write) on behalf of an
     * EL0 fault; restrict EL0 to EL0-accessible MRS (op0=3, op1=3, e.g. PMU
     * counter reads such as PMCCNTR_EL0).
     */
    if (from_el0 && (insn & 0xffff0000U) != 0xd53b0000U)
        return false;

    u64 rt = insn & 0x1f;
    u64 out = 0;

    if (!hv_handle_t8142_sysreg_assist(insn, rt < 31 ? ctx->regs[rt] : 0, &out))
        return false;

    if (((insn & 0xffe00000U) == 0xd5200000U) && rt < 31) /* MRS Xt, sysreg */
        ctx->regs[rt] = out;

    ctx->elr = fault_pc + 4;
    /*
     * Unwinding to the pre-fault PSTATE is what returns an EL0 fault to EL0
     * rather than into the guest's handler.  It reaches the CPU through
     * hv_exc_sync()'s write-back, deliberately not from here: hv_translate()
     * picks AT S12E1R vs S12E0R off SPSR_EL2, and hv_exc_exit() resolves kernel
     * addresses before it republishes SPSR.  Changing the register early makes
     * those kernel translations run as EL0 and fail.
     */
    if (hv_nv2_cpu_in_vel2() && !(spsr & 0x10) && ((spsr & 0xf) == 8 || (spsr & 0xf) == 9))
        spsr -= 4;
    ctx->spsr = spsr;

    if (insn_out)
        *insn_out = insn;
    if (pc_out)
        *pc_out = fault_pc;
    return true;
}

/*
 * Point the guest's undefined-instruction vector at EL2.
 *
 * Recovering a wedged guest from the host tick proves the mechanism but runs at
 * the tick rate: the Windows boot manager's cycle-counter calibration loop
 * takes three PMCCNTR_EL0 reads per iteration, so at one recovery per tick it
 * makes no useful progress.  Overwriting the first instruction of the guest's
 * synchronous vector with an HVC turns every subsequent undefined-instruction
 * fault into a direct EL2 trap: emulate, return, no parking and no tick
 * dependency.
 *
 * It also removes the register damage the recovery path has to tolerate.  The
 * guest's vector captures ELR/SPSR/ESR into x1/x2/x3 before halting; trapping
 * on the vector's first instruction means that capture never runs, so the
 * guest's registers reach us untouched.
 */
/*
 * Reproduce the instruction our redirect displaced from a vector's first slot.
 *
 * Restoring the original and letting the guest re-run its own vector is not
 * viable: it leaves the vector unredirected until the next tick, and an absent
 * register touched inside that window reaches a handler with no answer for it.
 * The NT kernel does not survive that -- it keeps its KPCR in SP_EL1 while
 * running EL1t and recovers it in the vector's first instruction, so a fault
 * that slips through leaves x18 holding garbage and every access through it
 * aborts, recursively.
 *
 * So never unpatch: emulate the displaced instruction and continue into the
 * rest of the guest's own vector. Only instructions handled here may be
 * displaced in the first place -- see hv_can_displace_vector_insn().
 *
 * With `perform` false this only reports whether the instruction is one we can
 * reproduce, so the same decoder gates patching and performs the replay and
 * the two can never disagree.
 */
static bool hv_replay_vector_insn(struct exc_info *ctx, u64 vec_va, u32 insn, bool perform)
{
    u64 rt = insn & 0x1f;
    u64 val;

    /* NOP / BTI hints -- common landing-pad openers in Linux/UEFI vectors. */
    if (insn == 0xd503201fU || (insn & 0xffffff3fU) == 0xd503241fU) {
        if (perform)
            ctx->elr = vec_va + sizeof(u32);
        return true;
    }

    /* MSR SPSel, #0 / MSR SPSel, XZR -- switch to SP_EL0. */
    if (insn == 0xd50040bfU || insn == 0xd518421fU) {
        if (perform) {
            ctx->spsr &= ~1ULL;
            ctx->elr = vec_va + sizeof(u32);
        }
        return true;
    }

    /* MSR SPSel, #1 -- Hyper-V's EL2t sync vector switches to SP_EL2. */
    if (insn == 0xd50041bfU) {
        if (perform) {
            ctx->spsr |= 1ULL;
            ctx->elr = vec_va + sizeof(u32);
        }
        return true;
    }

    /* ADD SP, SP, #imm12 (unshifted) */
    if ((insn & 0xffc003ffU) == 0x910003ffU) {
        if (perform) {
            u64 imm12 = (insn >> 10) & 0xfff;
            ctx->sp[ctx->spsr & 1] += imm12;
            ctx->elr = vec_va + sizeof(u32);
        }
        return true;
    }

    /* B #imm26 -- vector slots commonly just branch to the real handler. */
    if ((insn & 0xfc000000U) == 0x14000000U) {
        if (perform) {
            s64 off = ((s64)((u64)(insn & 0x03ffffffU) << 38)) >> 36;
            ctx->elr = vec_va + off;
        }
        return true;
    }

    /*
     * SUB SP, SP, #imm12 (unshifted) -- a vector that opens by reserving its
     * own frame.  NT's lower-EL slots all begin "sub sp, sp, #0x370".
     *
     * Which stack that adjusts is not a guess: an exception entry always sets
     * PSTATE.SP, so the vector runs at EL1h and SP is SP_EL1.  Read it off the
     * guest's own PSTATE anyway rather than assuming, so this stays correct if
     * it is ever reached from a mode where it is not.
     */
    if ((insn & 0xffc003ffU) == 0xd10003ffU) {
        if (perform) {
            u64 imm12 = (insn >> 10) & 0xfff;

            /* Both return paths republish ctx->sp[]; see hv_exc_sync(). */
            ctx->sp[ctx->spsr & 1] -= imm12;
            ctx->elr = vec_va + sizeof(u32);
        }
        return true;
    }

    /* MRS Xt, <one of the exception-state registers a vector prologue reads> */
    switch (insn & ~0x1fU) {
        case 0xd5384020U: /* ELR_EL1  */
        case 0xd5384000U: /* SPSR_EL1 */
        case 0xd5385200U: /* ESR_EL1  */
        case 0xd5384100U: /* SP_EL0   */
            break;
        default:
            return false;
    }

    if (!perform) /* validation only; ctx is not available */
        return true;

    switch (insn & ~0x1fU) {
        case 0xd5384020U:
            val = mrs(ELR_EL12);
            break;
        case 0xd5384000U:
            val = mrs(SPSR_EL12);
            break;
        case 0xd5385200U:
            val = mrs(ESR_EL12);
            break;
        default:
            /*
             * SP_EL0, and it must be sp[0].  This encoding was labelled SP_EL1
             * here and replayed from sp[1], which is a different register:
             * 0xd5384100 is op1=0 (SP_EL0), while SP_EL1 is op1=4, 0xd53c4100 --
             * and EL1 cannot name SP_EL1 with MRS at all.
             *
             * The mistake was not cosmetic.  NT's synchronous EL1t vector opens
             * "mrs x18, sp_el0 / and sp, x18, #~0xf": it recovers the
             * interrupted kernel stack and immediately installs it.  Replaying
             * sp[1] handed it SP_EL1 instead, so the kernel resumed on a stack
             * that was never one, faulted through it recursively and reached
             * PANIC_STACK_SWITCH.  That is the bugcheck 0x2B which was recorded
             * against redirecting this slot at all, and it was this line.
             */
            val = ctx->sp[0];
            break;
    }

    if (rt < 31)
        ctx->regs[rt] = val;
    ctx->elr = vec_va + sizeof(u32);
    return true;
}

static bool hv_can_displace_vector_insn(u32 insn)
{
    return hv_replay_vector_insn(NULL, 0, insn, false);
}

/* What goes in place of a displaced vector instruction. Only out-of-range branches need a record. */
static u32 hv_t8142_vector_trap(u32 orig)
{
    u32 trap = hv_undef_trap_encode_vector(orig);

    return trap ? trap : HV_UNDEF_TRAP_HVC(HV_UNDEF_TRAP_IMM_TABLE);
}

/*
 * The instruction a vector's trap stands for, 0 if the word is not one of ours or if only the
 * instance of aura that wrote it could tell. Called with t8142_vec_lock held.
 */
static u32 hv_t8142_vector_displaced(u32 word, u64 pa)
{
    u32 imm = hv_undef_trap_hvc_imm(word);

    if (imm != HV_UNDEF_TRAP_IMM_TABLE)
        return hv_undef_trap_vector_insn(imm);
    for (u32 i = 0; i < t8142_undef_vec_count; i++)
        if (!t8142_undef_vec[i].refused && t8142_undef_vec[i].pa == pa)
            return t8142_undef_vec[i].orig;
    return 0;
}

/*
 * Publish an instruction written into guest memory to the guest's fetch path.
 *
 * "The word is at the right physical address" and "the guest executes it" are
 * different claims, and the gap between them is not theoretical here: a
 * redirect was observed sitting correctly at its physical address, re-read
 * from EL2 on every tick for eighty seconds, while the guest kept executing
 * the instruction it had replaced.
 *
 * So clean *and invalidate* to the point of coherency rather than only
 * cleaning to the point of unification.  A clean alone publishes our store but
 * leaves any copy the guest already holds from loading its image intact, and
 * that copy is what the fetch returns.  The DSB after the instruction-cache
 * invalidate is equally required: without it the ISB may retire before the
 * invalidate has been observed.
 */
/* Automatic guest mutation requires the explicit experimental boot profile. */
static void hv_write_guest_insn(u64 pa, u32 insn)
{
    if (!hv_windows_guest_compat_enabled())
        return;

    write32(pa, insn);
    sysop("dsb ish");
    dc_civac(pa);
    sysop("dsb ish");
    ic_ialluis();
    sysop("dsb ish");
    sysop("isb");
}

static bool hv_patch_undef_vector_in(u64 vbar, u64 slot)
{
    if (!hv_windows_guest_compat_enabled())
        return false;

    if (!vbar)
        return false;

    u64 va = vbar + slot;
    u64 vttbr = hv_nv2_current_vttbr();

    spin_lock(&t8142_vec_lock);

    /*
     * A recorded redirect is not proof the guest still fetches it. NT rebuilds
     * its page tables, so the same vector VA can resolve to a new page that
     * still holds the original instruction. The periodic verify is too slow
     * for the first user-mode PMU read, which happens as soon as ntdll runs.
     * Re-read the live word and reinstall the trap if it is gone.
     */
    for (u32 i = 0; i < t8142_undef_vec_count; i++) {
        if (t8142_undef_vec[i].vttbr != vttbr || t8142_undef_vec[i].va != va)
            continue;
        if (t8142_undef_vec[i].refused) {
            spin_unlock(&t8142_vec_lock);
            return false;
        }

        u64 live_pa = hv_absent_pmu_translate(va, false, 4);
        u32 live = live_pa ? read32(live_pa) : 0;
        u32 orig = t8142_undef_vec[i].orig;
        u32 trap = hv_t8142_vector_trap(orig);
        if (live_pa && live == trap) {
            u64 old_pa = t8142_undef_vec[i].pa;
            if (!old_pa) {
                __atomic_store_n(&t8142_undef_vec[i].pa, live_pa, __ATOMIC_RELEASE);
                __atomic_store_n(&t8142_undef_vec[i].published_ticks, 0, __ATOMIC_RELEASE);
            }
            spin_unlock(&t8142_vec_lock);
            return true;
        }
        if (live_pa && live == orig) {
            u64 old_pa = t8142_undef_vec[i].pa;
            hv_write_guest_insn(live_pa, trap);
            if (read32(live_pa) != trap) {
                spin_unlock(&t8142_vec_lock);
                return false;
            }
            /* If live_pa != old_pa, leave .pa pointing at old_pa so
             * hv_verify_t8142_undef_vectors() restores old_pa cleanly. */
            if (!old_pa || old_pa == live_pa) {
                __atomic_store_n(&t8142_undef_vec[i].pa, live_pa, __ATOMIC_RELEASE);
                __atomic_store_n(&t8142_undef_vec[i].published_ticks, 0, __ATOMIC_RELEASE);
            }
            spin_unlock(&t8142_vec_lock);
            return true;
        }
        spin_unlock(&t8142_vec_lock);
        return false;
    }

    if (t8142_undef_vec_count >= HV_T8142_MAX_UNDEF_VECTORS) {
        spin_unlock(&t8142_vec_lock);
        return false;
    }

    /*
     * Translate for read, not for write, even though we are about to write.
     *
     * A write translation asks whether the *guest* may write the page, which is
     * the wrong question: a kernel's vector table sits in its read-only text
     * mapping, so AT S1E1W fails there and the redirect is silently skipped --
     * indistinguishable, from the log, from the redirect being installed and
     * not working.  We do not write through the guest's stage-1 mapping at all;
     * we resolve the address and store to the physical page through EL2's own,
     * where the guest's permissions do not apply.
     */
    u64 pa = hv_absent_pmu_translate(va, false, 4);
    if (!pa) {
        /*
         * Not necessarily an error: a guest may publish VBAR_EL1 before the
         * page is mapped.  Rate-limited because it is retried on every table
         * switch, and a boot manager alternates tables constantly.
         */
        static u64 untranslatable;

        if (untranslatable < 4 || (untranslatable % 4096) == 0)
            printf("HV: %s: guest undef vector 0x%lx not translatable (#%ld)\n",
                   hv_absent_pmu_chip(), va, untranslatable);
        untranslatable++;
        spin_unlock(&t8142_vec_lock);
        return false;
    }

    /*
     * A slot can already hold our trap: a second view of a page we patched, or the kernel of a
     * hibernation image, which was patched by the aura of the session that wrote it.
     */
    u32 orig = read32(pa);
    u32 displaced = hv_t8142_vector_displaced(orig, pa);
    bool adopted = displaced != 0;
    if (adopted)
        orig = displaced;

    /*
     * If this vector slot is just an unconditional branch to another vector we
     * already redirected (e.g. NT's KVASHADOW trampoline jumping to its main
     * EL1 vector table), leave this page untouched so VTL1 HVCI never flags a
     * late modification while exceptions still hit the redirected target.
     */
    if (!adopted && (orig & 0xfc000000U) == 0x14000000U) {
        s64 off = ((s64)((u64)(orig & 0x03ffffffU) << 38)) >> 36;
        u64 target_va = va + off;
        for (u32 i = 0; i < t8142_undef_vec_count; i++) {
            if (t8142_undef_vec[i].vttbr == vttbr && t8142_undef_vec[i].va == target_va &&
                !t8142_undef_vec[i].refused) {
                u32 idx = t8142_undef_vec_count;
                t8142_undef_vec[idx].vttbr = vttbr;
                t8142_undef_vec[idx].va = va;
                t8142_undef_vec[idx].refused = true;
                __atomic_store_n(&t8142_undef_vec_count, idx + 1, __ATOMIC_RELEASE);
                spin_unlock(&t8142_vec_lock);
                return false;
            }
        }
    }

    /*
     * Only displace an instruction we can reproduce exactly, since the redirect
     * is permanent and every fault through this vector -- not just the ones we
     * emulate -- has to continue into the guest's own handler correctly.
     */
    if (!hv_can_displace_vector_insn(orig)) {
        /*
         * Record the refusal rather than just reporting it.  This runs from the
         * synchronous-exception path, so a decision that is not remembered is
         * remade on every trap the guest takes -- a page-table walk, a guest
         * read and a console write each time.  Firmware's own vector is the
         * common case and it traps constantly, which is enough to bury the
         * machine: leaving this uncached cost ~885k identical console lines and
         * stalled the boot inside UEFI, before the boot manager was ever
         * reached.  Firmware needs no redirect anyway -- it services these
         * faults itself through the sysreg assist.
         */
        printf("HV: %s: leaving guest undef vector 0x%lx alone, cannot replay 0x%08x\n",
               hv_absent_pmu_chip(), va, orig);
        u32 idx = t8142_undef_vec_count;
        t8142_undef_vec[idx].vttbr = vttbr;
        t8142_undef_vec[idx].va = va;
        t8142_undef_vec[idx].refused = true;
        __atomic_store_n(&t8142_undef_vec_count, idx + 1, __ATOMIC_RELEASE);
        spin_unlock(&t8142_vec_lock);
        return false;
    }

    u32 idx = t8142_undef_vec_count;
    t8142_undef_vec[idx].vttbr = vttbr;
    t8142_undef_vec[idx].va = va;
    t8142_undef_vec[idx].pa = pa;
    t8142_undef_vec[idx].orig = orig;
    t8142_undef_vec[idx].refused = false;
    t8142_undef_vec[idx].published_ticks = 0;
    __atomic_store_n(&t8142_undef_vec_count, idx + 1, __ATOMIC_RELEASE);

    if (adopted) {
        spin_unlock(&t8142_vec_lock);
        hv_windows_trial_note_adopted();
        printf("HV: %s: guest undef vector 0x%lx (+0x%lx) at pa 0x%lx was redirected before "
               "(displaced 0x%08x)\n",
               hv_absent_pmu_chip(), va, slot, pa, orig);
        return true;
    }

    u32 trap = hv_t8142_vector_trap(orig);
    hv_write_guest_insn(pa, trap);

    /*
     * Read the write back.  "Logged as redirected" and "the guest executes our
     * HVC" are different claims, and conflating them cost a full debugging
     * cycle: the NT vector was reported redirected, then took 137 faults that
     * all reached its own handler.  Report the address actually written so a
     * translation that succeeds but resolves somewhere useless is visible.
     */
    u32 back = read32(pa);
    if (back != trap) {
        printf("HV: %s: guest undef vector 0x%lx write did not stick at pa 0x%lx "
               "(read back 0x%08x)\n",
               hv_absent_pmu_chip(), va, pa, back);
        __atomic_store_n(&t8142_undef_vec_count, idx, __ATOMIC_RELEASE);
        spin_unlock(&t8142_vec_lock);
        return false;
    }

    spin_unlock(&t8142_vec_lock);

    printf("HV: %s: guest undef vector 0x%lx (+0x%lx) redirected to EL2 at pa 0x%lx "
           "(displaced 0x%08x)\n",
           hv_absent_pmu_chip(), va, slot, pa, orig);
    return true;
}

static bool hv_patch_t8142_undef_vector(u64 slot)
{
    return hv_patch_undef_vector_in(mrs(VBAR_EL12), slot);
}

/*
 * Re-assert every redirect we believe we own.
 *
 * A redirect is a write into guest memory, and the guest can invalidate it
 * without touching VBAR_EL1: the NT kernel rebuilds its page tables during
 * early initialization, so the same vector VA can resolve to a different
 * physical page than the one we patched, and any guest may simply rewrite the
 * page.  Tracking keyed on the VBAR value alone cannot see either -- it sees an
 * address it has already handled and skips it, permanently.
 *
 * So re-translate and re-check each entry from the host tick.  This is bounded
 * by the table size, runs at the tick rate rather than per trap, and self-heals
 * regardless of which of those causes applied.
 */
void hv_verify_t8142_undef_vectors(void)
{
    if (!hv_windows_guest_compat_enabled())
        return;

    if (!hv_absent_pmuv3())
        return;

    if (hv_nv2_cpu_in_vel2() && hv_nv2_cpu_has_vm_state())
        return;

    if (!hv_soc_caps_get()->slow_primary_tick) {
        static u64 next_verify;
        u64 now = get_ticks();
        if (now < next_verify)
            return;
        next_verify = now + mrs(CNTFRQ_EL0);
    }

    u64 cur_vttbr = hv_nv2_current_vttbr();
    spin_lock(&t8142_vec_lock);
    for (u32 i = 0; i < t8142_undef_vec_count; i++) {
        if (t8142_undef_vec[i].refused || t8142_undef_vec[i].vttbr != cur_vttbr)
            continue;

        u64 va = t8142_undef_vec[i].va;
        u32 trap = hv_t8142_vector_trap(t8142_undef_vec[i].orig);
        u64 pa = hv_absent_pmu_translate(va, false, 4);
        if (!pa)
            continue; /* not mapped right now; nothing useful to do */

        /*
         * The VA moved to a different page.  Put the page we did patch back the
         * way we found it before adopting the new one, or our HVC stays in it
         * forever: the guest recycles that frame into pool or code, executes it,
         * and arrives here as a trampoline hit with no record -- which the
         * handler can only answer by skipping whatever instruction was there.
         * Eight of those per boot were reaching the guest before this.
         */
        if (t8142_undef_vec[i].pa && t8142_undef_vec[i].pa != pa) {
            u64 stale = t8142_undef_vec[i].pa;

            if (read32(stale) == trap) {
                hv_write_guest_insn(stale, t8142_undef_vec[i].orig);
                printf("HV: %s: redirect for 0x%lx moved pa 0x%lx -> 0x%lx, restored "
                       "0x%08x at the old page\n",
                       hv_absent_pmu_chip(), va, stale, pa, t8142_undef_vec[i].orig);
            }
            t8142_undef_vec[i].pa = 0;
            t8142_undef_vec[i].published_ticks = 0;
        }

        u32 cur = read32(pa);
        if (cur == trap) {
            if (t8142_undef_vec[i].pa == pa && t8142_undef_vec[i].published_ticks >= 3)
                continue;
            t8142_undef_vec[i].pa = pa;
            if (t8142_undef_vec[i].published_ticks < 3)
                t8142_undef_vec[i].published_ticks++;
            /*
             * Publish into guest I-cache until verified stable across three
             * ticks; avoid cross-core IC IALLUIS broadcast storms in steady state.
             */
            sysop("dsb ish");
            dc_civac(pa);
            sysop("dsb ish");
            ic_ialluis();
            sysop("dsb ish");
            sysop("isb");
            continue;
        }

        /* Another of our traps: the page now holds a vector that was redirected before. */
        u32 displaced = hv_t8142_vector_displaced(cur, pa);
        if (displaced) {
            t8142_undef_vec[i].pa = pa;
            t8142_undef_vec[i].orig = displaced;
            t8142_undef_vec[i].published_ticks = 0;
            continue;
        }

        /*
         * The redirect is gone.  Whatever is there now is what a fault would
         * run, so it -- not the instruction we displaced originally -- is what
         * has to be replayable and recorded.
         */
        if (!hv_can_displace_vector_insn(cur)) {
            printf("HV: %s: redirect at 0x%lx lost, and 0x%08x cannot be replayed; "
                   "dropping it\n",
                   hv_absent_pmu_chip(), va, cur);
            t8142_undef_vec[i] = t8142_undef_vec[--t8142_undef_vec_count];
            i--;
            continue;
        }

        trap = hv_t8142_vector_trap(cur);
        hv_write_guest_insn(pa, trap);
        if (read32(pa) != trap)
            continue;

        t8142_undef_vec[i].pa = pa;
        t8142_undef_vec[i].orig = cur;
        t8142_undef_vec[i].published_ticks = 0;
        printf("HV: %s: redirect at 0x%lx reinstated at pa 0x%lx (displaced 0x%08x)\n",
               hv_absent_pmu_chip(), va, pa, cur);
    }
    spin_unlock(&t8142_vec_lock);
}

/*
 * Redirect the offending access itself rather than the vector that catches it.
 *
 * Patching the vector is indirect: it depends on the guest's vector being
 * replaceable, on the displaced instruction being reproducible, and on the
 * guest actually fetching our write -- and the NT kernel defeated the last of
 * those, executing its original vector for eighty seconds while the redirect
 * sat verified at the right physical address.  Replacing the absent-register
 * access itself removes all three dependencies: there is no exception, no
 * vector, no displaced prologue to replay, and nothing to unwind.
 *
 * The cost is that each site has to fault once to be found, which the tick
 * recovery already does.  Guests touch a small fixed set of these.
 */
static DECLARE_SPINLOCK(t8142_scan_lock);
/* For the log only: replaced accesses, and how many of them write x19-x28. */
static u32 t8142_pmu_site_count;
static u32 t8142_pmu_site_callee_saved;

static bool hv_t8142_pmu_inline_replacement(u32 insn, u32 *repl_out)
{
    if (!hv_absent_pmuv3() || cpu_features->apple_sysregs_unlocked)
        return false;

    u32 op = insn & 0xffe00000U;
    if (op != 0xd5200000U && op != 0xd5000000U)
        return false;

    bool is_read = (op == 0xd5200000U);
    u32 op0 = (insn >> 19) & 0x3U;
    u32 op1 = (insn >> 16) & 0x7U;
    u32 crn = (insn >> 12) & 0xfU;
    u32 crm = (insn >> 8) & 0xfU;
    u32 op2 = (insn >> 5) & 0x7U;
    u32 rt = insn & 0x1fU;

    if (op0 != 3U)
        return false;

    /* PMCCNTR_EL0: MRS -> MRS CNTVCT_EL0 (1 GHz advancing counter); MSR -> NOP. */
    if (op1 == 3U && crn == 9U && crm == 13U && op2 == 0U) {
        *repl_out = is_read ? (rt < 31U ? (0xd53be040U | rt) : 0xd503201fU) : 0xd503201fU;
        return true;
    }

    /* PMCR_EL0 is stateful (hv_sw_pmcr + N=2/LC=1 under NV2) and must trap. */
    if (op1 == 3U && crn == 9U && crm == 12U && op2 == 0U)
        return false;

    /* All other architectural PMUv3 regs are RAZ/WI in hv_handle_software_pmu(). */
    if ((op1 == 3U && crn == 9U && crm >= 12U && crm <= 14U) ||
        (op1 == 3U && crn == 14U && crm >= 8U && crm <= 15U) ||
        (op1 == 0U && crn == 9U && crm == 14U)) {
        *repl_out = is_read ? (rt < 31U ? (0xd2800000U | rt) : 0xd503201fU) : 0xd503201fU;
        return true;
    }

    return false;
}

static bool hv_patch_t8142_pmu_site_locked(u64 va, u32 insn, bool verbose)
{
    if (!hv_windows_guest_compat_enabled())
        return false;

    u64 pa = hv_absent_pmu_translate(va, false, 4);
    if (!pa)
        return false;

    /* Only replace the exact instruction we decoded; anything else is not ours. */
    if (read32(pa) != insn)
        return false;

    /*
     * Zero-trap inline replacement for T8142 PMCCNTR_EL0 and RAZ/WI PMUv3
     * accesses: rewrites directly to MRS CNTVCT_EL0, MOV Xd, #0, or NOP so
     * Windows, Hyper-V (hvaa64.exe), and VTL1 avoid millions of EL2 traps.
     */
    u32 replacement;
    bool inlined = hv_t8142_pmu_inline_replacement(insn, &replacement);
    if (!inlined) {
        replacement = hv_undef_trap_encode_site(insn);
        if (!replacement)
            return false;
    }

    if (hv_nv2_cpu_in_vel2()) {
        u32 n = __atomic_load_n(&vel2_patch_count, __ATOMIC_RELAXED);
        /* If full, keep emulating through the vector without rewriting the site. */
        if (n == ARRAY_SIZE(vel2_patches))
            return false;
        vel2_patches[n] = (struct hv_vel2_patch){va, pa, insn, replacement};
        __atomic_store_n(&vel2_patch_count, n + 1, __ATOMIC_RELEASE);
        /* The count must also be visible before the following plain code store. */
        __atomic_thread_fence(__ATOMIC_RELEASE);
    }
    hv_write_guest_insn(pa, replacement);
    if (read32(pa) != replacement)
        return false;
    if (inlined)
        return true;

    t8142_pmu_site_count++;
    if ((insn & 0x1f) >= 19 && (insn & 0x1f) <= 28)
        t8142_pmu_site_callee_saved++;

    if (verbose)
        printf("HV: %s: absent-register site 0x%lx (0x%08x) redirected to EL2 at pa 0x%lx\n",
               hv_absent_pmu_chip(), va, insn, pa);
    return true;
}

static bool hv_patch_t8142_pmu_site_quiet(u64 va, u32 insn, bool verbose)
{
    spin_lock(&t8142_scan_lock);
    bool ok = hv_patch_t8142_pmu_site_locked(va, insn, verbose);
    spin_unlock(&t8142_scan_lock);
    return ok;
}

static bool hv_patch_t8142_pmu_site(u64 va, u32 insn)
{
    return hv_patch_t8142_pmu_site_quiet(va, insn, true);
}

/*
 * Replace every absent-register access in a guest image before any of them runs.
 *
 * Discovering these lazily, one fault at a time, cannot work for the NT kernel:
 * its undefined-instruction path ends in a bugcheck (bl; brk #0xf000; b .), so
 * the first access to reach it is already fatal.  Recovering the guest from
 * that park does not help either -- the kernel's own handler has run by then
 * and overwritten the interrupted registers, so resuming past the faulting
 * instruction lands in code whose live state is gone.  That is precisely how
 * the first emulated PMCCNTR_EL0 read was immediately followed by a write
 * through a destroyed base register.
 *
 * The only intervention that survives is one that happens before the first
 * execution.  Walk back from a known address inside the image to its PE
 * header, then replace the accesses in its executable sections.  The predicate
 * is the emulator itself, so a site can never be replaced by something the HVC
 * handler would then refuse.
 */
#define HV_PE_MAX_BACK_PAGES  16384
#define HV_PE_SECTION_EXECUTE 0x20000000

static bool hv_read_guest32(u64 va, u32 *out)
{
    u64 pa = hv_absent_pmu_translate(va, false, 4);

    if (!pa)
        return false;
    *out = read32(pa);
    return true;
}

static bool hv_read_guest64(u64 va, u64 *out)
{
    u32 lo, hi;

    if (!hv_read_guest32(va, &lo) || !hv_read_guest32(va + 4, &hi))
        return false;
    *out = ((u64)hi << 32) | lo;
    return true;
}

static u64 hv_find_guest_pe_base(u64 va)
{
    u64 page = va & ~0xfffUL;

    for (u32 i = 0; i < HV_PE_MAX_BACK_PAGES; i++, page -= 0x1000) {
        u32 mz, lfanew, sig;

        /*
         * Each iteration is a stage-1 walk plus a guest read, and the miss case
         * runs all 16384 of them.  That case became reachable once individual
         * driver images started being scanned on first fault, so pet the
         * watchdog rather than rely on the walk staying short.
         */
        if ((i & 0xff) == 0)
            hv_wdt_pet();

        if (!hv_read_guest32(page, &mz) || (mz & 0xffff) != 0x5a4d) /* 'MZ' */
            continue;
        if (!hv_read_guest32(page + 0x3c, &lfanew) || lfanew < 0x40 || lfanew > 0x1000)
            continue;
        if (!hv_read_guest32(page + lfanew, &sig) || sig != 0x00004550) /* 'PE\0\0' */
            continue;
        return page;
    }

    return 0;
}

/*
 * Base of the kernel image we scanned, kept so the bugcheck reporter below can
 * find a global inside it. Guarded by t8142_kernel_words and locked once
 * ntoskrnl PE exports (KiBugCheckData + PsLoadedModuleList) resolve, so a
 * large (>1M-word) boot driver cannot overwrite ntoskrnl's base during sweep.
 */
static u64 t8142_kernel_base;
static u32 t8142_kernel_words;
static u64 t8142_nt_resolved_base;
static bool hv_nt_try_resolve_base(u64 base);

/*
 * Decode an AArch64 PC-relative literal load.
 *
 * Needed because the scan rewrites instructions in place, and a *data* word
 * that happens to decode as an absent-register access is indistinguishable
 * from a real one when read in isolation.  Rewriting such a word does not
 * redirect anything -- nothing executes it -- it silently replaces a constant
 * the image will later load with the HVC encoding.
 *
 * This was checked offline for ntoskrnl when the scan only covered the kernel:
 * zero of 535 candidates collided with a literal.  Sweeping 110 images extends
 * the same rewrite to code that has had no such check, so the check moves here.
 */
static bool hv_insn_is_literal_load(u32 insn, u64 pc, u64 *target, u32 *size)
{
    u32 bytes;

    switch (insn & 0xff000000) {
        case 0x18000000:
            bytes = 4;
            break; /* LDR   Wt, label      */
        case 0x58000000:
            bytes = 8;
            break; /* LDR   Xt, label      */
        case 0x98000000:
            bytes = 4;
            break; /* LDRSW Xt, label      */
        case 0x1c000000:
            bytes = 4;
            break; /* LDR   St, label      */
        case 0x5c000000:
            bytes = 8;
            break; /* LDR   Dt, label      */
        case 0x9c000000:
            bytes = 16;
            break; /* LDR   Qt, label      */
        default:
            return false;
    }

    s32 imm19 = (s32)((insn >> 5) & 0x7ffff);
    if (imm19 & 0x40000)
        imm19 |= ~0x7ffff; /* sign extend */

    *target = pc + ((s64)imm19 * 4);
    *size = bytes;
    return true;
}

#define HV_PE_MAX_SECTION_CANDIDATES 1024

static u64 scan_cand_va[HV_PE_MAX_SECTION_CANDIDATES];
static u32 scan_cand_insn[HV_PE_MAX_SECTION_CANDIDATES];
static bool scan_cand_is_data[HV_PE_MAX_SECTION_CANDIDATES];

static void hv_scan_guest_image_absent_regs(u64 va_in_image)
{
    if (!hv_windows_guest_compat_enabled())
        return;

    u64 base = hv_find_guest_pe_base(va_in_image);
    if (!base)
        return;

    spin_lock(&t8142_scan_lock);

    static u64 scanned[512];
    static u32 scanned_count;

    if (!t8142_kernel_base)
        t8142_kernel_base = base;

    for (u32 i = 0; i < scanned_count; i++) {
        if (scanned[i] == base) {
            spin_unlock(&t8142_scan_lock);
            return;
        }
    }

    if (scanned_count >= ARRAY_SIZE(scanned)) {
        static bool full_logged;

        if (!full_logged) {
            full_logged = true;
            printf("HV: %s: image scan table full at %d images; further images rely on the "
                   "vector redirect\n",
                   hv_absent_pmu_chip(), (int)scanned_count);
        }
        spin_unlock(&t8142_scan_lock);
        return;
    }
    scanned[scanned_count++] = base;

    u32 lfanew, coff, opt;
    if (!hv_read_guest32(base + 0x3c, &lfanew)) {
        spin_unlock(&t8142_scan_lock);
        return;
    }

    u64 nt = base + lfanew;
    if (!hv_read_guest32(nt + 4, &coff) || !hv_read_guest32(nt + 20, &opt)) {
        spin_unlock(&t8142_scan_lock);
        return;
    }

    u32 nsec = (coff >> 16) & 0xffff;
    u64 sechdr = nt + 24 + (opt & 0xffff);
    u32 words = 0, patched = 0, literals = 0, overflow = 0, cand_count = 0;

    for (u32 s = 0; s < nsec && s < 64; s++) {
        u64 h = sechdr + s * 40;
        u32 vsz, rva, chars;

        if (!hv_read_guest32(h + 8, &vsz) || !hv_read_guest32(h + 12, &rva) ||
            !hv_read_guest32(h + 36, &chars))
            continue;
        if (!(chars & HV_PE_SECTION_EXECUTE) || !vsz)
            continue;

        u64 v = (base + rva) & ~3UL;
        u64 end = base + rva + vsz;

        while (v < end) {
            u64 page_end = (v | 0xfffUL) + 1;
            if (page_end > end)
                page_end = end;

            /* Several thousand pages with the guest stopped; do not let the
             * watchdog conclude the hypervisor has hung. */
            hv_wdt_pet();

            u64 pa = hv_absent_pmu_translate(v, false, page_end - v);
            if (!pa) {
                v = page_end;
                continue;
            }

            for (; v + 3 < page_end; v += 4, pa += 4) {
                u32 insn = read32(pa);

                words++;
                if (!hv_t8142_insn_is_absent_reg(insn))
                    continue;
                if (cand_count < HV_PE_MAX_SECTION_CANDIDATES) {
                    scan_cand_va[cand_count] = v;
                    scan_cand_insn[cand_count] = insn;
                    scan_cand_is_data[cand_count] = false;
                    cand_count++;
                } else {
                    overflow++;
                }
            }
            v = page_end;
        }

        if (!cand_count)
            continue;

        /*
         * Second pass, paid only by sections that actually contain candidates
         * -- which is a handful of images out of the hundred-odd swept.  Any
         * candidate that some instruction loads as a constant is data, not
         * code, and must be left alone.
         */
        v = (base + rva) & ~3UL;
        while (v < end) {
            u64 page_end = (v | 0xfffUL) + 1;
            if (page_end > end)
                page_end = end;

            hv_wdt_pet();

            u64 pa = hv_absent_pmu_translate(v, false, page_end - v);
            if (!pa) {
                v = page_end;
                continue;
            }

            for (; v + 3 < page_end; v += 4, pa += 4) {
                u64 target;
                u32 bytes;

                if (!hv_insn_is_literal_load(read32(pa), v, &target, &bytes))
                    continue;

                for (u32 i = 0; i < cand_count; i++) {
                    if (scan_cand_va[i] >= target && scan_cand_va[i] < target + bytes) {
                        scan_cand_is_data[i] = true;
                    }
                }
            }
            v = page_end;
        }

        for (u32 i = 0; i < cand_count; i++) {
            if (scan_cand_is_data[i]) {
                literals++;
                continue;
            }
            if (hv_patch_t8142_pmu_site_locked(scan_cand_va[i], scan_cand_insn[i], false))
                patched++;
        }
        cand_count = 0;
    }

    if (!t8142_nt_resolved_base && words > 1000000 && words > t8142_kernel_words) {
        t8142_kernel_base = base;
        t8142_kernel_words = words;
    }

    u32 total_sites = t8142_pmu_site_count, rt_callee_saved = t8142_pmu_site_callee_saved;
    spin_unlock(&t8142_scan_lock);

    if (literals || overflow)
        printf("HV: %s: image at 0x%lx: %ld candidate(s) left alone as literal data, "
               "%ld unchecked past the cap\n",
               hv_absent_pmu_chip(), base, (u64)literals, (u64)overflow);

    printf("HV: %s: image at 0x%lx: scanned %ld words, redirected %ld absent-register "
           "accesses (%ld sites total)\n",
           hv_absent_pmu_chip(), base, (u64)words, (u64)patched, (u64)total_sites);
    printf("HV: %s: absent-register sites writing x19-x28: %u of %ld\n", hv_absent_pmu_chip(),
           rt_callee_saved, (u64)total_sites);
    if (!t8142_nt_resolved_base && words > 1000000)
        hv_nt_try_resolve_base(base);
}

/*
 * The guest executed our HVC where an absent-register access used to be.  No
 * exception was taken, so there is no pending fault state to consult -- the
 * immediate names the instruction to emulate, and ELR_EL2 already points past
 * it.
 */
bool hv_handle_t8142_pmu_site(struct exc_info *ctx, u32 imm)
{
    if (!hv_windows_guest_compat_enabled())
        return false;

    u32 insn = hv_undef_trap_site_insn(imm);
    if (!insn)
        return false;

    u64 site = ctx->elr - sizeof(u32);
    u64 rt = insn & 0x1f;
    u64 out = 0;

    if (!hv_handle_t8142_sysreg_assist(insn, rt < 31 ? ctx->regs[rt] : 0, &out))
        return false;

    if (((insn & 0xffe00000U) == 0xd5200000U) && rt < 31) /* MRS Xt, sysreg */
        ctx->regs[rt] = out;
    hv_el2_site_cause(insn);
    hv_windows_trial_note_site(insn, out);

    static u64 site_emulated;
    static u32 callee_saved_emulated;

    /*
     * An MRS into x19-x28 makes m1n1 the writer of a register the ABI says
     * the callee must preserve.  That is the exact shape of the old
     * bugcheck 0xA, so print those in full rather than under the throttle
     * that hid them: the aggregate scan says only 58 of ~581 sites can do
     * it, and how many of those ever execute is the open question.
     */
    if (((insn & 0xffe00000U) == 0xd5200000U) && rt >= 19 && rt <= 28) {
        if (callee_saved_emulated < 64)
            printf("HV: %s: CALLEE-SAVED WRITE x%ld = 0x%lx at 0x%lx (insn 0x%08x)\n",
                   hv_absent_pmu_chip(), rt, out, site, insn);
        callee_saved_emulated++;
    } else {
        if (__atomic_load_n(&site_emulated, __ATOMIC_RELAXED) >= 8)
            return true;
        /*
         * The first few only.  The old every-4096th line was a console write
         * (console_lock, then USB) from this unlocked path on whichever guest
         * CPU crossed the multiple, ~35 lines a second on boot 143 and up to
         * ~110, some inside an ICC_IAR1 acknowledge.  Its counter was a plain
         * global written by all ten CPUs on every emulation, so it also
         * bounced a cache line per site and printed 10,708 duplicate numbers.
         * The per-CPU rate is in the 1 Hz "HV: el2" line (abs, irq).
         */
        u64 n = __atomic_fetch_add(&site_emulated, 1, __ATOMIC_RELAXED);
        if (n < 8)
            printf("HV: %s: site emulated 0x%08x at 0x%lx (#%ld)\n", hv_absent_pmu_chip(), insn,
                   site, n);
    }
    return true;
}

/*
 * Traffic through the lower-EL synchronous vector.
 *
 * Redirecting +0x400 catches user-mode absent-register accesses, but it also
 * puts an EL2 round trip on every syscall and every user page fault, which is
 * the entire cost of the mechanism.  The two counts are what says whether that
 * is affordable, so keep them apart: `emul` is work only EL2 can do, `pass` is
 * pure overhead paid to see it.
 */
#ifndef RELEASE
u64 el0_sync_pass_cpu[MAX_CPUS];
u64 el1_sync_pass_cpu[MAX_CPUS];
#endif
static u64 el0_sync_emul;
static u64 el1_sync_emul;

/*
 * Service the redirected vector.  The guest took an undefined-instruction
 * exception and its vector's first instruction is now our HVC, so the pending
 * fault state is intact and no guest register has been disturbed.
 */
bool hv_handle_t8142_undef_trampoline(struct exc_info *ctx)
{
    if (!hv_windows_guest_compat_enabled())
        return false;

    if (!hv_absent_pmuv3())
        return false;
    u32 imm = ctx->esr & 0xffff;

    /*
     * A replaced access site names itself in the immediate, so it is
     * unambiguous, needs no fault state, and works wherever the guest has moved
     * the code to.
     */
    if (hv_undef_trap_site_insn(imm))
        return hv_handle_t8142_pmu_site(ctx, imm);

    /* Only table-backed branches need a record from the instance that wrote them. */
    u32 orig = hv_undef_trap_vector_insn(imm);
    if (!orig && imm != HV_UNDEF_TRAP_IMM_TABLE)
        return false;

    u32 insn = 0;
    u64 fault_pc = 0;
    /* PSTATE.M of the state that faulted; 0b0000 is EL0t, i.e. user mode. */
    bool from_el0 = (mrs(SPSR_EL12) & 0xf) == 0;

    if (hv_emulate_t8142_pending_undef(ctx, true, &insn, &fault_pc)) {
        /*
         * Rate-limited: this is the hot path once a guest spins on an absent
         * register, so log enough to prove it is being serviced and to show
         * the rate, without drowning the console.
         */
        static u64 emulated;

        hv_el2_site_cause(insn);
        if (from_el0) {
            el0_sync_emul++;
            /*
             * Always log the first few user-mode ones unrated: each is a
             * process that would otherwise have died on its own startup code,
             * and the addresses say which image it came out of.
             */
            if (el0_sync_emul <= 8)
                printf("HV: %s: EL0 emulated 0x%08x at user pc 0x%lx (#%ld)\n",
                       hv_absent_pmu_chip(), insn, fault_pc, el0_sync_emul);
        } else {
            el1_sync_emul++;
            /*
             * An EL1 one means the pre-emptive image scan did not cover this
             * address -- a module that loaded after the sweep.  Say where, so a
             * recurring miss can be traced back to an image rather than just
             * absorbed silently by the vector.
             */
            if (el1_sync_emul <= 8)
                printf("HV: %s: EL1 emulated 0x%08x at unscanned pc 0x%lx (#%ld)\n",
                       hv_absent_pmu_chip(), insn, fault_pc, el1_sync_emul);
        }

        /*
         * Patch L1 hypervisor (hvaa64.exe) absent-PMU and ICC_* sites on first
         * hit so subsequent VM-exits/entries execute inline (NOP/MOV/CNTVCT) or
         * via direct HVC instead of taking hardware UNDEF vector round-trips.
         * Also inline-patch RAZ/WI PMUv3 sites hit during MMU-off L2 boot (e.g.
         * Linux __cpu_setup's MSR PMUSERENR_EL0, xzr on CPU0 while UEFI's VBAR
         * is active) so secondary CPUs starting via PSCI CPU_ON with VBAR_EL1=0
         * never take an unhandled UNDEF to 0x200.
         */
        if (!from_el0 && hv_t8142_insn_is_absent_reg(insn)) {
            if (hv_nv2_cpu_in_vel2() && fault_pc >= 0xf00000000000ULL) {
                hv_patch_t8142_pmu_site_quiet(fault_pc, insn, false);
            } else if (hv_nv2_cpu_in_vm() && !(mrs(SCTLR_EL12) & SCTLR_M)) {
                u32 repl = 0;
                if (hv_t8142_pmu_inline_replacement(insn, &repl))
                    hv_patch_t8142_pmu_site_quiet(fault_pc, insn, false);
            }
        }

        u64 em = __atomic_fetch_add(&emulated, 1, __ATOMIC_RELAXED);
        if (em < 8)
            printf("HV: %s: trampoline emulated 0x%08x at 0x%lx (#%ld)\n", hv_absent_pmu_chip(),
                   insn, fault_pc, em);
        return true;
    }

    /*
     * Not an absent-register fault -- one of the guest's own exceptions
     * arriving through a vector we redirected.  Reproduce the instruction we
     * displaced and fall into the rest of the guest's handler, leaving the
     * redirect in place so the next absent-register access is still caught.
     *
     * ELR_EL2 holds the address after our HVC, so the vector being serviced is
     * the word before it.
     */
    u64 vec_va = ctx->elr - sizeof(u32);
    u64 cur_vttbr = hv_nv2_current_vttbr();
    u32 vec_count = __atomic_load_n(&t8142_undef_vec_count, __ATOMIC_ACQUIRE);

    for (u32 i = 0; !orig && i < vec_count; i++) {
        if (t8142_undef_vec[i].vttbr == cur_vttbr && t8142_undef_vec[i].va == vec_va &&
            !t8142_undef_vec[i].refused) {
            orig = t8142_undef_vec[i].orig;
            break;
        }
    }

    if (orig && hv_replay_vector_insn(ctx, vec_va, orig, true)) {
        hv_el2_cause(HV_EL2_VEC);
#ifndef RELEASE
        if (from_el0)
            el0_sync_pass_cpu[smp_id()]++;
        else
            el1_sync_pass_cpu[smp_id()]++;
#endif
        return true;
    }

    /*
     * A B that another instance of aura displaced, or code that kept our trap after the vector
     * moved. Where it went is not known, and stepping past it would run whatever follows: leave
     * it unhandled, which stops the guest and records the address.
     */
    return false;
}

/*
 * Report the guest's bugcheck code once it has stopped making progress.
 *
 * A bugchecked NT kernel is silent: it writes nothing to the console we have,
 * and its halt path is an infinite call to a branch-to-self stub, so from EL2
 * it is indistinguishable from any other wedge.  The stop code is the one piece
 * of information that says *why*, and the kernel has already written it to
 * KiBugCheckData before halting -- five words holding the code and its four
 * parameters.
 *
 * The offset is specific to the kernel build under test, recovered from its own
 * KeBugCheckEx prologue (adrp x8, #0xdbb000 / add x19, x8, #0x9a0 / stp x8, x23,
 * [x19]).  Wrong-but-mapped on another build, so this stays a diagnostic and
 * nothing depends on the value.
 */
/*
 * Resolve KiBugCheckData and PsLoadedModuleList dynamically from ntoskrnl.exe's
 * PE export directory instead of hardcoding single-build RVAs. When an export
 * cannot be resolved (e.g., export directory not mapped yet), callers receive 0
 * and skip rather than reading arbitrary guest memory at a stale offset.
 */
static u64 t8142_nt_kibugcheckdata_rva;
static u64 t8142_nt_psloadedmodulelist_rva;

static bool hv_read_guest16(u64 va, u16 *out)
{
    if (va & 1)
        return false;
    u64 pa = hv_absent_pmu_translate(va, false, 2);
    if (!pa)
        return false;
    *out = read16(pa);
    return true;
}

static bool hv_read_guest_cstr(u64 va, char *buf, size_t cap)
{
    if (!cap)
        return false;
    for (size_t i = 0; i + 1 < cap; i++) {
        u64 pa = hv_absent_pmu_translate(va + i, false, 1);
        if (!pa)
            return false;
        char c = (char)read8(pa);
        buf[i] = c;
        if (!c)
            return true;
    }
    buf[cap - 1] = 0;
    return true;
}

static u64 hv_nt_find_export_rva(u64 base, const char *target)
{
    u32 mz = 0, lfanew = 0, sig = 0, exp_rva = 0, exp_sz = 0;
    u16 opt_magic = 0;

    if (!base || !hv_read_guest32(base, &mz) || (mz & 0xffff) != 0x5a4d)
        return 0;
    if (!hv_read_guest32(base + 0x3c, &lfanew) || lfanew < 0x40 || lfanew > 0x1000)
        return 0;
    u64 nt = base + lfanew;
    if (!hv_read_guest32(nt, &sig) || sig != 0x00004550)
        return 0;
    if (!hv_read_guest16(nt + 24, &opt_magic) || opt_magic != 0x20b)
        return 0;
    if (!hv_read_guest32(nt + 24 + 112, &exp_rva) || !hv_read_guest32(nt + 24 + 116, &exp_sz) ||
        !exp_rva || exp_sz < 40)
        return 0;

    u64 ed = base + exp_rva;
    u32 n_funcs = 0, n_names = 0, funcs_rva = 0, names_rva = 0, ords_rva = 0;
    if (!hv_read_guest32(ed + 20, &n_funcs) || !hv_read_guest32(ed + 24, &n_names) ||
        !hv_read_guest32(ed + 28, &funcs_rva) || !hv_read_guest32(ed + 32, &names_rva) ||
        !hv_read_guest32(ed + 36, &ords_rva) || !n_funcs || !n_names || n_names > 32768 ||
        !funcs_rva || !names_rva || !ords_rva)
        return 0;

    /* Binary search on the sorted PE export name table. */
    u32 lo = 0, hi = n_names;
    char namebuf[64];
    while (lo < hi) {
        u32 mid = lo + (hi - lo) / 2;
        u32 nrva = 0;
        if (!hv_read_guest32(base + names_rva + (u64)mid * 4, &nrva) ||
            !hv_read_guest_cstr(base + nrva, namebuf, sizeof(namebuf)))
            break;
        int cmp = strcmp(namebuf, target);
        if (cmp == 0) {
            u16 ord = 0;
            u32 frva = 0;
            if (hv_read_guest16(base + ords_rva + (u64)mid * 2, &ord) && ord < n_funcs &&
                hv_read_guest32(base + funcs_rva + (u64)ord * 4, &frva))
                return frva;
            return 0;
        }
        if (cmp < 0)
            lo = mid + 1;
        else
            hi = mid;
    }
    return 0;
}

static bool hv_nt_try_resolve_base(u64 base)
{
    if (!base || t8142_nt_resolved_base)
        return t8142_nt_resolved_base != 0;
    u64 kbc = hv_nt_find_export_rva(base, "KiBugCheckData");
    u64 psl = hv_nt_find_export_rva(base, "PsLoadedModuleList");
    if (!kbc || !psl)
        return false;
    t8142_kernel_base = base;
    t8142_nt_resolved_base = base;
    t8142_nt_kibugcheckdata_rva = kbc;
    t8142_nt_psloadedmodulelist_rva = psl;
    printf("HV: %s: resolved ntoskrnl exports (base 0x%lx): KiBugCheckData=+0x%lx "
           "PsLoadedModuleList=+0x%lx\n",
           hv_absent_pmu_chip(), base, kbc, psl);
    return true;
}

static void hv_nt_resolve_exports(void)
{
    hv_nt_try_resolve_base(t8142_kernel_base);
}

static u64 hv_nt_kibugcheckdata_rva(void)
{
    hv_nt_resolve_exports();
    return t8142_nt_kibugcheckdata_rva;
}

static u64 hv_nt_psloadedmodulelist_rva(void)
{
    hv_nt_resolve_exports();
    return t8142_nt_psloadedmodulelist_rva;
}

/*
 * EPROCESS field offsets for the kernel under test, taken from its own exported
 * accessors: PsGetProcessId is `ldr x0, [x0, #0x1c0]` and
 * PsGetProcessImageFileName is `add x0, x0, #0x328`.  Build-specific, and only
 * ever used to annotate a bugcheck that already happened.
 */
#define HV_NT_EPROCESS_PID_OFF    0x1c0
#define HV_NT_EPROCESS_NAME_OFF   0x328
#define HV_NT_EPROCESS_STATUS_OFF 0x614 /* PsGetProcessExitStatus: ldr w0, [x0, #0x614] */

/*
 * Walk from the guest's KPCR to the name of the process currently on the CPU.
 * Recovered from this kernel's own accessors:
 *
 *   KeGetCurrentThread          ldr x0, [x18, #0x988]   KPCR    -> KTHREAD
 *   PsGetCurrentProcess         ldr x0, [x8,  #0xb0]    KTHREAD -> EPROCESS
 *   PsGetProcessImageFileName   add x0, x0,   #0x328    EPROCESS-> ImageFileName
 *
 * x18 is the KPCR on Windows ARM64, but only while the CPU is in kernel mode --
 * in user mode it is the TEB, so the caller must check the sampled EL first.
 */
#define HV_NT_KPCR_CURRENT_THREAD_OFF 0x988
#define HV_NT_KTHREAD_PROCESS_OFF     0xb0

/*
 * Guest WFIs held at EL2 -- see hv_handle_wfx().  A per-CPU count says whether
 * every core reached the idle loop and how hard it is idling, which is the
 * difference between "this core is waiting" and "this core is gone".
 */
u64 wfi_trap_count[MAX_CPUS];
bool wfi_trap_logged;

static void hv_report_t8142_wfi_traps(void)
{
#ifndef RELEASE
    printf("HV: %s: guest WFIs held at EL2:", hv_absent_pmu_chip());
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu > 0 && !smp_is_alive(cpu))
            continue;
        printf(" cpu%d=%ld", cpu, wfi_trap_count[cpu]);
    }
    printf("\n");
#endif
}

static void hv_report_t8142_el0_vector(void)
{
#ifndef RELEASE
    u64 el0_pass = 0;
    u64 el1_pass = 0;
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        el0_pass += el0_sync_pass_cpu[cpu];
        el1_pass += el1_sync_pass_cpu[cpu];
    }

    if (!el0_pass && !el0_sync_emul && !el1_pass && !el1_sync_emul)
        return;

    printf("HV: %s: redirected sync vectors: EL0 %ld emulated / %ld passed, "
           "EL1 %ld emulated / %ld passed\n",
           hv_absent_pmu_chip(), el0_sync_emul, el0_pass, el1_sync_emul, el1_pass);
#endif
}

/*
 * Bugcheck 0xEF (CRITICAL_PROCESS_DIED) passes the EPROCESS of the process that
 * died as its first parameter.  Which one it is separates "Windows is broken"
 * from "one component is missing", so resolve it here rather than leaving a
 * bare pointer in the log.
 */
/*
 * Name every process seen running, once each.
 *
 * A guest that stalls without bugchecking says nothing about how far user mode
 * actually got, and "WinPE is idle" and "WinPE is idle inside wpeinit" are
 * completely different problems.  Sampling the current process on the tick and
 * printing only names not seen before turns the stall into a trace of what ran:
 * smss, csrss, wininit, winpeshl, wpeinit, setup.  Where the list stops is the
 * thing that did not finish.
 */
static void hv_report_t8142_current_process(struct exc_info *ctx)
{
#ifndef RELEASE
    static char seen[24][16];
    static u32 seen_count;

    if (!hv_absent_pmuv3() || !t8142_kernel_base)
        return;

    /* x18 is only the KPCR in kernel mode; in user mode it is the TEB. */
    if ((ctx->spsr & 0xf) == 0)
        return;

    u64 kpcr = ctx->regs[18];
    u64 thread, process;

    if (kpcr < 0xffff000000000000UL)
        return;
    if (!hv_read_guest64(kpcr + HV_NT_KPCR_CURRENT_THREAD_OFF, &thread) ||
        thread < 0xffff000000000000UL)
        return;
    if (!hv_read_guest64(thread + HV_NT_KTHREAD_PROCESS_OFF, &process) ||
        process < 0xffff000000000000UL)
        return;

    if (process > UINT64_MAX - HV_NT_EPROCESS_NAME_OFF - 16)
        return;

    char name[16] = {0};
    for (int i = 0; i < 15; i++) {
        u64 pa = hv_absent_pmu_translate(process + HV_NT_EPROCESS_NAME_OFF + i, false, 1);
        if (!pa)
            return;
        char c = (char)read8(pa);
        if (c < 0x20 || c > 0x7e)
            break;
        name[i] = c;
    }
    if (!name[0])
        return;

    u64 pid = 0;
    for (int i = 0; i < 8; i++) {
        u64 pa = hv_absent_pmu_translate(process + HV_NT_EPROCESS_PID_OFF + i, false, 1);
        if (!pa)
            return;
        pid |= (u64)read8(pa) << (i * 8);
    }

    for (u32 i = 0; i < seen_count; i++) {
        u32 j = 0;
        while (j < 15 && seen[i][j] == name[j] && name[j])
            j++;
        if (seen[i][j] == name[j])
            return; /* already reported */
    }
    if (seen_count >= ARRAY_SIZE(seen))
        return;

    for (u32 j = 0; j < 16; j++)
        seen[seen_count][j] = name[j];
    seen_count++;

    printf("HV: %s: guest process now running: \"%s\" (pid %ld, EPROCESS 0x%lx)\n",
           hv_absent_pmu_chip(), name, pid, process);
#else
    (void)ctx;
#endif
}

static void hv_report_t8142_dead_process(u64 code, u64 param1)
{
    if (code != 0xef || !param1)
        return;

    u64 pa = hv_absent_pmu_translate(param1, false, HV_NT_EPROCESS_STATUS_OFF + 4);
    if (!pa)
        return;

    char name[16] = {0};
    for (int i = 0; i < 15; i++) {
        char c = (char)read8(pa + HV_NT_EPROCESS_NAME_OFF + i);
        if (c < 0x20 || c > 0x7e)
            break;
        name[i] = c;
    }

    printf("HV: %s:   dead process: pid %ld \"%s\" exit status 0x%08x (EPROCESS 0x%lx)\n",
           hv_absent_pmu_chip(), read64(pa + HV_NT_EPROCESS_PID_OFF), name,
           read32(pa + HV_NT_EPROCESS_STATUS_OFF), param1);
}

static void hv_report_t8142_bugcheck(struct exc_info *ctx)
{
    static u64 prev_pc;
    static u32 stuck;
    static bool reported;

    /* KiBugCheckData is resolved dynamically from ntoskrnl's PE export table. */
    if (reported || !t8142_kernel_base)
        return;

    if (ctx->elr != prev_pc) {
        prev_pc = ctx->elr;
        stuck = 0;
        return;
    }
    if (++stuck < 3) /* a few ticks at the same PC, not a momentary sample */
        return;

    u64 kbc_rva = hv_nt_kibugcheckdata_rva();
    if (!kbc_rva)
        return;

    u64 pa = hv_absent_pmu_translate(t8142_kernel_base + kbc_rva, false, 40);
    if (!pa)
        return;

    u64 code = read64(pa);
    if (!code) /* halted somewhere that is not a bugcheck */
        return;

    printf("HV: %s: guest bugcheck 0x%lx (%lx, %lx, %lx, %lx) at pc 0x%lx (rva 0x%lx)\n",
           hv_absent_pmu_chip(), code, read64(pa + 8), read64(pa + 16), read64(pa + 24),
           read64(pa + 32), ctx->elr, ctx->elr - t8142_kernel_base);
    hv_report_t8142_dead_process(code, read64(pa + 8));
    reported = true;
    hv_fb_shadow_ctl(HV_FB_SHADOW_CTL_RESUME);
}

bool hv_recover_t8142_sysreg_undef(struct exc_info *ctx)
{
    if (!hv_windows_guest_compat_enabled())
        return false;

    hv_report_t8142_bugcheck(ctx);

    u32 insn = 0;
    u64 fault_pc = 0;

    if (!hv_absent_pmuv3())
        return false;

    /*
     * The wedge this recovers is an EL1 handler spinning on itself; a tick that
     * interrupted guest EL0 cannot be looking at one.  Skip before translating
     * anything so a stale ESR_EL12 plus a user-mode branch-to-self never looks
     * like a wedge.
     */
    if (!(FIELD_GET(SPSR_M, ctx->spsr) >> 2))
        return false;

    /*
     * Gate on the guest being demonstrably stuck, not merely on it being
     * inside an exception: ESR_EL12 still reads the last fault long after a
     * handler has dealt with it, so acting on that alone would corrupt a
     * healthy guest.  A PC sitting on a branch-to-self is exact.
     */
    u64 pc_pa = hv_absent_pmu_translate(ctx->elr, false, 4);
    if (!pc_pa || read32(pc_pa) != 0x14000000) /* B .   (branch to self) */
        return false;

    if (!hv_emulate_t8142_pending_undef(ctx, false, &insn, &fault_pc))
        return false;

    printf("HV: %s: recovered guest from undefined sysreg access 0x%08x at 0x%lx\n",
           hv_absent_pmu_chip(), insn, fault_pc);

    /*
     * Replace the access that faulted, so this site never reaches the guest's
     * vector again.  This is the direct fix; the vector redirect below is the
     * general one, and on a guest where it does not take effect this is what
     * makes progress.
     */
    hv_patch_t8142_pmu_site(fault_pc, insn);

    /*
     * Patch the rest of whatever image that site lives in, too.
     *
     * The pre-emptive scan only covers the image the guest's vectors belong to,
     * which for NT is ntoskrnl and nothing else.  A boot driver carrying its own
     * absent-register access therefore arrives here unpatched, and fixing the
     * single faulting instruction leaves every other one in that module waiting
     * to do the same again -- each costing a recovery the guest may not survive.
     *
     * Doing it here rather than in the patcher is deliberate: this path only
     * runs for a site the scan had not already replaced, so the expensive walk
     * back to the PE header is paid once per module and never on the hot path.
     * The scanner dedupes by image base, so a repeat is harmless.
     */
    if (fault_pc >= 0xffff000000000000UL)
        hv_scan_guest_image_absent_regs(fault_pc);

    /*
     * Only reachable when the guest wedged before we had its vector, so take
     * this chance to redirect it and make the tick-rate path unnecessary from
     * here on.  Use the PSTATE the guest faulted in, not its current one: the
     * exception put it on the handler's stack, which may not be the stack the
     * faulting code was using.
     */
    hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_SLOT(mrs(SPSR_EL12)));
    return true;
}

/*
 * Keep the redirect pointed at whatever vector the guest is currently using.
 *
 * A guest that faults in a loop rather than halting never trips the wedge
 * detector, so waiting for a hang is not enough: the NT kernel installs its own
 * vectors and then spins on PMCCNTR_EL0, faulting continuously without ever
 * parking.  Re-evaluating each tick also covers the guest switching tables or
 * stacks, which happens at every handoff -- firmware to boot manager to kernel.
 */
/*
 * Scan every image the NT kernel has loaded, not just the one its vectors live
 * in.
 *
 * The pre-emptive scan is keyed off VBAR, so it covers ntoskrnl and nothing
 * else.  A boot driver carrying its own absent-register access is therefore
 * still live, and on this SoC that is fatal rather than recoverable: measured
 * as bugcheck 0x1E reporting instruction 0xd53b9d0b -- "mrs x11, PMCCNTR_EL0"
 * -- at an address far below the ntoskrnl base.  There is no way to intercept
 * it after the fact, because an absent-register UNDEF is delivered straight to
 * EL1 and the one place it could have been caught, the guest's own vector,
 * cannot be touched without causing 0x2B (see hv_track_t8142_undef_vector).
 *
 * So enumerate the images instead.  PsLoadedModuleList is an exported symbol
 * whose RVA is read out of the very ntoskrnl this platform boots, the same way
 * KiBugCheckData's was -- and reading both from the export directory
 * reproduced the KiBugCheckData value already in use here, which is what
 * makes the method trustworthy rather than a guess.
 *
 * The RVA is still specific to one kernel build, so it is not taken on faith:
 * the first entry of that list is always ntoskrnl itself, and the walk is
 * abandoned unless its DllBase is the kernel base already established
 * independently.  A different build fails that check and simply gets no module
 * scanning, rather than having arbitrary guest memory interpreted as a list.
 */
#define HV_NT_LDR_DLLBASE 0x30
#define HV_NT_MAX_MODULES 256

/*
 * Find the other images the boot loader placed in kernel space, by looking for
 * them rather than by asking the kernel.
 *
 * Asking was tried first and cannot work this early: PsLoadedModuleList reads
 * as an empty list -- Flink 0 -- at the point the fault happens, because NT
 * populates it well after HAL initialization.  The module that faults is
 * already resident and already executing by then, so any list-based scheme is
 * structurally too late for it.
 *
 * Windows images are 64K-aligned in kernel space, so a stride of that size over
 * the region around the kernel finds every one of them.  Each candidate must
 * present MZ, a sane e_lfanew and PE\0\0 before it is scanned, and the scanner
 * only rewrites words inside executable sections, so a stale header left in
 * memory costs a few reads and changes nothing.  Unmapped probes simply fail to
 * translate.
 *
 * This is deliberately independent of any kernel build: no symbol, no RVA, no
 * structure layout.  The measured driver sat about 110MB below the kernel base,
 * hence a radius rather than a scan upward only.
 */
#define HV_PE_SWEEP_RADIUS (512UL << 20)
#define HV_PE_SWEEP_STEP   0x10000UL

static void hv_sweep_guest_images(u64 anchor)
{
    if (!hv_windows_guest_compat_enabled())
        return;

    u64 lo = (anchor - HV_PE_SWEEP_RADIUS) & ~(HV_PE_SWEEP_STEP - 1);
    u64 hi = anchor + HV_PE_SWEEP_RADIUS;
    u32 probes = 0, found = 0;

    for (u64 page = lo; page < hi; page += HV_PE_SWEEP_STEP, probes++) {
        u32 mz, lfanew, sig;

        if ((probes & 0xff) == 0)
            hv_wdt_pet();

        if (!hv_read_guest32(page, &mz) || (mz & 0xffff) != 0x5a4d)
            continue;
        if (!hv_read_guest32(page + 0x3c, &lfanew) || lfanew < 0x40 || lfanew > 0x1000)
            continue;
        if (!hv_read_guest32(page + lfanew, &sig) || sig != 0x00004550)
            continue;

        found++;
        hv_scan_guest_image_absent_regs(page);
    }

    printf("HV: %s: swept 0x%lx..0x%lx for guest images, found %u\n", hv_absent_pmu_chip(), lo, hi,
           found);
}

static void hv_scan_guest_modules(void)
{
    if (!hv_windows_guest_compat_enabled())
        return;

    if (!hv_absent_pmuv3() || !t8142_kernel_base)
        return;

    if (!hv_soc_caps_get()->slow_primary_tick) {
        static u64 next_scan;
        u64 now = get_ticks();
        if (now < next_scan)
            return;
        next_scan = now + mrs(CNTFRQ_EL0);
    }

    /* Walk every tick during early boot (first 60 ticks), then every 15 ticks
     * in steady state so bhl housekeeping doesn't stall loaded cores every 1 s. */
    static u32 scan_ticks;
    scan_ticks++;
    if (scan_ticks > 60 && (scan_ticks % 15) != 0)
        return;

    u64 psl_rva = hv_nt_psloadedmodulelist_rva();
    if (!psl_rva)
        return;

    u64 head = t8142_kernel_base + psl_rva;
    u64 entry;
    static bool reported;

    if (!hv_read_guest64(head, &entry) || !entry || entry == head) {
        if (!reported) {
            reported = true;
            printf("HV: %s: module list head 0x%lx unreadable or empty "
                   "(flink 0x%lx)\n",
                   hv_absent_pmu_chip(), head, entry);
        }
        return;
    }

    u64 first_base;
    if (!hv_read_guest64(entry + HV_NT_LDR_DLLBASE, &first_base) ||
        first_base != t8142_kernel_base) {
        if (!reported) {
            reported = true;
            printf("HV: %s: module list at 0x%lx rejected: first entry 0x%lx "
                   "DllBase 0x%lx != kernel 0x%lx\n",
                   hv_absent_pmu_chip(), head, entry, first_base, t8142_kernel_base);
        }
        return; /* not the list we think it is -- do nothing */
    }

    if (!reported) {
        reported = true;
        printf("HV: %s: walking guest module list at 0x%lx\n", hv_absent_pmu_chip(), head);
    }

    for (u32 i = 0; i < HV_NT_MAX_MODULES && entry && entry != head; i++) {
        u64 base;

        hv_wdt_pet();

        if (!hv_read_guest64(entry + HV_NT_LDR_DLLBASE, &base))
            break;
        if (base >= 0xffff000000000000UL)
            hv_scan_guest_image_absent_regs(base);
        if (!hv_read_guest64(entry, &entry)) /* InLoadOrderLinks.Flink */
            break;
    }
}

/*
 * Report emulated interrupt traffic, but only when it changes.
 *
 * The per-CPU one-shot lines answer "did this ever work"; they cannot answer
 * "is it still working", and that is the question that separates a regression
 * in this delivery path from the guest waiting on a device m1n1 does not yet
 * bridge.  A guest spinning on a lock looks identical either way from the
 * outside.
 *
 * Printing only on change keeps a healthy system quiet -- and quiet is itself
 * the signal, because a clock that has stopped stops moving these counters.
 */
/*
 * Look for a bugcheck without needing the sampled CPU to be the one that took
 * it.
 *
 * hv_report_t8142_bugcheck() requires the tick to land on a core parked at the
 * same PC three times running.  That was fine while the guest was
 * single-threaded, and is useless now: with two cores healthy and ticking at
 * 1kHz, a bugcheck on any of the other seven never satisfies it.  KiBugCheckData
 * is global, so read it directly instead.
 */
static bool t8142_bugcheck_seen;

static void hv_bugstack_ensure_modules(void);
static const char *hv_bugstack_lookup(u64 value, u64 *offset);

/*
 * The exit record has room for two of a bug check's four parameters. Take the ones that say where
 * it happened, by the documented meaning of the code; any other code keeps its first two.
 */
static void hv_bugcheck_place(u64 code, u64 p1, u64 p2, u64 p3, u64 p4, u64 *where, u64 *what)
{
    u32 operation = ~0u;

    switch (code) {
        case 0x0a: /* IRQL_NOT_LESS_OR_EQUAL: the address, the instruction */
        case 0xd1: /* DRIVER_IRQL_NOT_LESS_OR_EQUAL */
            *where = p4;
            *what = p1;
            break;
        case 0x50: /* PAGE_FAULT_IN_NONPAGED_AREA: the address, the instruction */
            *where = p3;
            *what = p1;
            break;
        case 0x1e: /* KMODE_EXCEPTION_NOT_HANDLED: the exception, the instruction */
        case 0x3b: /* SYSTEM_SERVICE_EXCEPTION */
        case 0x7e: /* SYSTEM_THREAD_EXCEPTION_NOT_HANDLED */
            *where = p2;
            *what = p1;
            break;
        case 0x1aa: /* EXCEPTION_ON_INVALID_STACK: P4 is the exception record */
            *where = p4;
            *what = p1;
            break;
        case 0x10e: /* VIDEO_MEMORY_MANAGEMENT_INTERNAL */
            if (p1 != 0xb)
                break;
            /* a paging operation the display driver refused: its arguments, its status */
            if (p2 >= 0xffff000000000000UL && !(p2 & 3))
                hv_read_guest32(p2 + 28, &operation); /* DXGKARG_BUILDPAGINGBUFFER.Operation */
            *where = p1 << 40 | (u32)p3;
            *what = operation;
            break;
    }
}

void hv_check_t8142_bugcheck(void)
{
    static bool reported;

    /* No undef trap may have named the kernel yet: find it from the guest's vectors. */
    if (hv_absent_pmuv3() && !reported && !t8142_kernel_base) {
        u64 vbar = mrs(VBAR_EL12);
        if (vbar >= 0xffff000000000000UL)
            t8142_kernel_base = hv_find_guest_pe_base(vbar);
    }
    /*
     * SoCs with hardware PMUv3 do not run the absent-PMU image scan, so nothing else names the
     * kernel there.  Keep a base only if it exports KiBugCheckData, and bound the walk: a miss
     * visits every candidate page.
     */
    if (!hv_absent_pmuv3() && !reported && !t8142_kernel_base) {
        static u32 tries;
        u64 vbar = mrs(VBAR_EL12);
        if (vbar >= 0xffff000000000000UL && tries < 16) {
            tries++;
            hv_nt_try_resolve_base(hv_find_guest_pe_base(vbar));
        }
    }
    if (reported || !t8142_kernel_base)
        return;

    u64 kbc_rva = hv_nt_kibugcheckdata_rva();
    if (!kbc_rva)
        return;

    u64 pa = hv_absent_pmu_translate(t8142_kernel_base + kbc_rva, false, 40);
    if (!pa)
        return;

    u64 code = read64(pa);
    if (!code)
        return;

    reported = true;
    u64 p1 = read64(pa + 8), p2 = read64(pa + 16), p3 = read64(pa + 24), p4 = read64(pa + 32);
    u64 where = p1, what = p2;
    hv_bugcheck_place(code, p1, p2, p3, p4, &where, &what);
    hv_windows_exit_bugcheck(code, where, what);
    hv_fb_shadow_ctl(HV_FB_SHADOW_CTL_RESUME);
    printf("HV: %s: guest bugcheck 0x%lx (%lx, %lx, %lx, %lx) seen on tick\n", hv_absent_pmu_chip(),
           code, p1, p2, p3, p4);
    hv_bugstack_ensure_modules();
    u32 fault_insn = 0;
    bool have_insn = p2 >= 0xffff000000000000UL && !(p2 & 3) && hv_read_guest32(p2, &fault_insn);
    u64 mod_off = 0;
    const char *mod_name = hv_bugstack_lookup(p2, &mod_off);
    char b1[160], b2[160], b3[160];
    snprintf(b1, sizeof(b1), "BC=0x%lx P1=%lx P2=%lx P3=%lx P4=%lx", code, p1, p2, p3, p4);
    snprintf(b2, sizeof(b2), "P4=%lx MOD=%s+0x%lx INSN=%08x(%d)", p4, mod_name ? mod_name : "?",
             mod_name ? mod_off : 0, fault_insn, have_insn ? 1 : 0);
    snprintf(b3, sizeof(b3), "K=%lx PSL=+0x%lx KBC=+0x%lx SITES=%u VBAR=%lx", t8142_kernel_base,
             hv_nt_psloadedmodulelist_rva(), kbc_rva, t8142_pmu_site_count, mrs(VBAR_EL12));
    if (code == 0x1aa) {
        /*
         * 0x1AA EXCEPTION_ON_INVALID_STACK: P2 is the stack-limit type, not a PC.
         * P3 is the CONTEXT being unwound, P4 is the EXCEPTION_RECORD. ARM64
         * CONTEXT: Lr at +0xf8, Sp at +0x100, Pc at +0x108. EXCEPTION_RECORD64:
         * code +0, address +0x10, info0 +0x20, info1 +0x28.
         */
        u32 exc_code = 0, exc_info_n = 0, exc_insn = 0;
        u64 exc_addr = 0, exc_p0 = 0, exc_p1 = 0;
        u64 cx_pc = 0, cx_sp = 0, cx_lr = 0;
        u64 rec0 = 0, rec1 = 0, rec2 = 0, ctx0 = 0;
        bool have_exc_insn = false;
        bool p4_ok = p4 >= 0xffff000000000000UL && p4 <= UINT64_MAX - 0x30ULL && !(p4 & 3);
        bool p3_ok = p3 >= 0xffff000000000000UL && p3 <= UINT64_MAX - 0x110ULL && !(p3 & 3);
        if (p4_ok) {
            hv_read_guest64(p4 + 0x00, &rec0);
            exc_code = (u32)rec0;
            hv_read_guest64(p4 + 0x08, &rec1);
            hv_read_guest64(p4 + 0x10, &rec2);
            exc_addr = rec2;
            hv_read_guest32(p4 + 0x18, &exc_info_n);
            hv_read_guest64(p4 + 0x20, &exc_p0);
            hv_read_guest64(p4 + 0x28, &exc_p1);
        }
        if (p3_ok) {
            hv_read_guest64(p3 + 0x00, &ctx0);
            hv_read_guest64(p3 + 0xf8, &cx_lr);
            hv_read_guest64(p3 + 0x100, &cx_sp);
            hv_read_guest64(p3 + 0x108, &cx_pc);
        }
        if (exc_addr >= 0xffff000000000000UL && !(exc_addr & 3))
            have_exc_insn = hv_read_guest32(exc_addr, &exc_insn);
        else if (cx_pc >= 0xffff000000000000UL && !(cx_pc & 3))
            have_exc_insn = hv_read_guest32(cx_pc, &exc_insn);
        u64 addr_off = 0, pc_off = 0;
        const char *addr_mod = hv_bugstack_lookup(exc_addr, &addr_off);
        const char *pc_mod = hv_bugstack_lookup(cx_pc, &pc_off);
        u64 vbar = mrs(VBAR_EL12);
        u32 el0vec = 0;
        if (vbar <= UINT64_MAX - 0x400)
            hv_read_guest32(vbar + 0x400, &el0vec);
        printf("HV: %s: 0x1aa p4=0x%lx rec=%lx/%lx/%lx ctx0=%lx el0vec=0x%08x\n",
               hv_absent_pmu_chip(), p4, rec0, rec1, rec2, ctx0, el0vec);
        printf("HV: %s: 0x1aa exception 0x%x at 0x%lx %s+0x%lx insn=0x%08x(%d) info=%u p0=0x%lx p1=0x%lx\n",
               hv_absent_pmu_chip(), exc_code, exc_addr, addr_mod ? addr_mod : "?",
               addr_mod ? addr_off : 0, exc_insn, have_exc_insn ? 1 : 0, exc_info_n, exc_p0, exc_p1);
        printf("HV: %s: 0x1aa context pc=0x%lx %s+0x%lx sp=0x%lx lr=0x%lx\n",
               hv_absent_pmu_chip(), cx_pc, pc_mod ? pc_mod : "?", pc_mod ? pc_off : 0, cx_sp,
               cx_lr);
        snprintf(b2, sizeof(b2), "EXC=0x%x ADDR=%lx INSN=%08x EL0V=%08x P4=%lx", exc_code, exc_addr,
                 exc_insn, el0vec, p4);
        snprintf(b3, sizeof(b3), "CXPC=%lx CXSP=%lx CXLR=%lx REC2=%lx CTX0=%lx", cx_pc, cx_sp, cx_lr,
                 rec2, ctx0);
    }
    hv_fb_draw_bugcheck_banner(b1, b2, b3);
    if (hv_native_aic_windows_active()) {
        u32 cpu = smp_id();
        u64 hcr = mrs(HCR_EL2);
        u8 pmr = (mrs(ICH_VMCR_EL2) >> 24) & 0xff;
        virq_t pending = {.vintid = 0x3ff, .priority = 0xff};
        enum hv_carrier_queue queue = hv_carrier_select_pending(&pending);

        printf("HV: native-aic: carrier-gate cpu=%u local=%d timer=%d "
               "stack=%d proven=%d active=%d igrpen1=%d pmr=0x%x "
               "queue=%d intid=%u prio=0x%x fiq=%lu/%lu refl=%d/%d "
               "VI=%d\n",
               cpu, native_aic_local_unit_ready[cpu], PERCPU(carrier_timer_ready),
               PERCPU(carrier_stack_ready), PERCPU(carrier_delivery_proven),
               PERCPU(carrier_irq_active), !!hv_vgic3_get_igrpen1(), pmr, queue, pending.vintid,
               pending.priority, (unsigned long)PERCPU(timer_p_fiq_count),
               (unsigned long)PERCPU(timer_v_fiq_count), PERCPU(timer_p_reflection_pending),
               PERCPU(timer_v_reflection_pending), !!(hcr & HCR_VI));
        hv_native_aic_trace_dump();
    }
    hv_report_t8142_dead_process(code, read64(pa + 8));
    hv_report_t8142_wfi_traps();
    hv_report_t8142_el0_vector();
    __atomic_store_n(&t8142_bugcheck_seen, true, __ATOMIC_RELEASE);
}

/*
 * Name who called into a bugcheck.
 *
 * Windows writes no crash dump on this platform, so once KiBugCheckData is set
 * this is the only record of the call chain. Each CPU, on its first host tick
 * in EL1 after the bugcheck was seen, prints its PC and LR and every value on
 * its kernel stack that falls inside a loaded kernel image, as module+offset.
 * The bugchecking CPU's dump includes the exception trap frame (faulting PC
 * and LR) and its callers; the other CPUs show where they were frozen. Reads
 * only guest memory; the module table is built once from PsLoadedModuleList
 * under the same kernel-base check as the image scanner.
 */
#define HV_NT_LDR_SIZEOFIMAGE 0x40
#define HV_NT_LDR_BASEDLLNAME 0x58 /* UNICODE_STRING: Length u16, Buffer at +8 */
#define HV_BUGSTACK_MODULES   192
#define HV_BUGSTACK_BYTES     0x4000
#define HV_BUGSTACK_HITS      80

static struct {
    u64 base;
    u32 size;
    char name[24];
} bugstack_mod[HV_BUGSTACK_MODULES];
static u32 bugstack_mod_count;
static u32 bugstack_mod_state; /* 0 not built, 1 building, 2 ready */
static u64 bugstack_done_mask;

static void hv_bugstack_build_modules(void)
{
    u64 psl_rva = hv_nt_psloadedmodulelist_rva();
    if (!psl_rva)
        return;

    u64 head = t8142_kernel_base + psl_rva;
    u64 entry, first_base;
    u32 n = 0;

    if (!hv_read_guest64(head, &entry) || !entry || entry == head ||
        !hv_read_guest64(entry + HV_NT_LDR_DLLBASE, &first_base) ||
        first_base != t8142_kernel_base)
        return; /* not the list we think it is: no names, raw values only */

    for (u32 i = 0; i < HV_NT_MAX_MODULES && n < HV_BUGSTACK_MODULES && entry && entry != head;
         i++) {
        u64 base, buffer;
        u32 size, name_len;

        hv_wdt_pet();
        if (!hv_read_guest64(entry + HV_NT_LDR_DLLBASE, &base) ||
            !hv_read_guest32(entry + HV_NT_LDR_SIZEOFIMAGE, &size) ||
            !hv_read_guest32(entry + HV_NT_LDR_BASEDLLNAME, &name_len) ||
            !hv_read_guest64(entry + HV_NT_LDR_BASEDLLNAME + 8, &buffer))
            break;
        if (base >= 0xffff000000000000UL && size) {
            u32 chars = (name_len & 0xffff) / 2;

            bugstack_mod[n].base = base;
            bugstack_mod[n].size = size;
            memset(bugstack_mod[n].name, 0, sizeof(bugstack_mod[n].name));
            for (u32 c = 0; c < chars && c < sizeof(bugstack_mod[n].name) - 1; c++) {
                u32 pair;

                if (!hv_read_guest32((buffer + 2 * c) & ~3UL, &pair))
                    break;
                u16 wc = (u16)(((buffer + 2 * c) & 2) ? (pair >> 16) : pair);
                bugstack_mod[n].name[c] = (wc >= 0x20 && wc < 0x7f) ? (char)wc : '?';
            }
            n++;
        }
        if (!hv_read_guest64(entry, &entry)) /* InLoadOrderLinks.Flink */
            break;
    }
    bugstack_mod_count = n;
}

static const char *hv_bugstack_lookup(u64 value, u64 *offset)
{
    for (u32 i = 0; i < bugstack_mod_count; i++) {
        if (value >= bugstack_mod[i].base && value - bugstack_mod[i].base < bugstack_mod[i].size) {
            *offset = value - bugstack_mod[i].base;
            return bugstack_mod[i].name;
        }
    }
    return NULL;
}

static bool hv_bugstack_ensure_modules_ready(void)
{
    u32 state = 0;
    if (__atomic_compare_exchange_n(&bugstack_mod_state, &state, 1, false, __ATOMIC_ACQ_REL,
                                    __ATOMIC_ACQUIRE)) {
        hv_bugstack_build_modules();
        __atomic_store_n(&bugstack_mod_state, 2, __ATOMIC_RELEASE);
        printf("HV: bugstack: %u kernel modules named\n", bugstack_mod_count);
        return true;
    }
    return state == 2;
}

static void hv_bugstack_ensure_modules(void)
{
    hv_bugstack_ensure_modules_ready();
}

void hv_dump_t8142_bugcheck_stack(struct exc_info *ctx)
{
    u32 cpu = smp_id(), hits = 0;
    u32 mode = ctx->spsr & 0xf;
    u64 off, sp, x18;
    const char *name;

    if (!__atomic_load_n(&t8142_bugcheck_seen, __ATOMIC_ACQUIRE) || cpu >= 64 ||
        (__atomic_load_n(&bugstack_done_mask, __ATOMIC_ACQUIRE) & BIT(cpu)))
        return;
    if (mode != 4 && mode != 5) /* EL1t / EL1h only: user stacks name nothing */
        return;

    if (!hv_bugstack_ensure_modules_ready())
        return; /* another CPU is still building the table; dump on a later tick */
    if (__atomic_fetch_or(&bugstack_done_mask, BIT(cpu), __ATOMIC_ACQ_REL) & BIT(cpu))
        return;

    sp = mode == 5 ? ctx->sp[1] : ctx->sp[0];
    x18 = ctx->regs[18];
    name = hv_bugstack_lookup(ctx->elr, &off);
    printf("HV: bugstack cpu=%u pc=0x%lx %s+0x%lx sp=0x%lx x18=0x%lx\n", cpu, ctx->elr,
           name ? name : "?", name ? off : 0, sp, x18);
    name = hv_bugstack_lookup(ctx->regs[30], &off);
    printf("HV: bugstack cpu=%u lr=0x%lx %s+0x%lx\n", cpu, ctx->regs[30], name ? name : "?",
           name ? off : 0);

    for (u64 at = sp & ~7UL; at < sp + HV_BUGSTACK_BYTES && hits < HV_BUGSTACK_HITS;) {
        u64 pa = hv_translate(at, false, false, NULL);
        u64 page_end = (at | 0xfffUL) + 1;

        hv_wdt_pet();
        if (!pa)
            break; /* end of the mapped stack */
        for (; at < page_end && at < sp + HV_BUGSTACK_BYTES && hits < HV_BUGSTACK_HITS;
             at += 8, pa += 8) {
            u64 value = read64(pa);

            name = hv_bugstack_lookup(value, &off);
            if (!name)
                continue;
            printf("HV: bugstack cpu=%u sp+0x%04lx %s+0x%lx\n", cpu, at - sp, name, off);
            hits++;
        }
    }
    printf("HV: bugstack cpu=%u end (%u hits)\n", cpu, hits);
}

void hv_report_t8142_gic_activity(void)
{
#ifndef RELEASE
    static u32 last_ack[MAX_CPUS];
    static u32 last_eoi[MAX_CPUS];
    static u64 report_next;
    bool changed = false;

    if (!hv_soft_gic_cpuif() && !hv_t8152_gic())
        return;

    /*
     * On SoCs whose primary tick is not already rate-limited to 1 Hz
     * (slow_primary_tick == false), cap emulated GIC reporting to 1 Hz so a
     * fast host tick cannot flood the console.
     */
    if (!hv_soc_caps_get()->slow_primary_tick) {
        u64 now = get_ticks();
        if (now < report_next)
            return;
        report_next = now + mrs(CNTFRQ_EL0);
    }

    hv_report_t8142_wfi_traps();
    hv_report_t8142_el0_vector();

    for (u32 cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (gic_cpuif_ack_count[cpu] != last_ack[cpu] ||
            gic_cpuif_eoi_count[cpu] != last_eoi[cpu]) {
            changed = true;
            break;
        }
    }

    if (!changed)
        return;

    printf("HV: %s: emulated IRQ traffic (ack/eoi):", hv_soc_caps_get()->name);
    for (u32 cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (!gic_cpuif_ack_count[cpu] && !gic_cpuif_eoi_count[cpu])
            continue;
        printf(" cpu%d=%u/%u", (int)cpu, gic_cpuif_ack_count[cpu], gic_cpuif_eoi_count[cpu]);
        /*
         * A core whose acknowledge count runs one ahead of its completions is
         * sitting inside a handler it never finished, which also makes it deaf
         * to everything after -- the active bit blocks further delivery.  Say
         * which interrupt, because "stuck in the clock" and "stuck in an IPI"
         * point at completely different faults.
         */
        int stuck = hv_t8152_first_set(t8152_cpuif[cpu].active);
        if (stuck >= 0)
            printf("(act=%d)", stuck);
        last_ack[cpu] = gic_cpuif_ack_count[cpu];
        last_eoi[cpu] = gic_cpuif_eoi_count[cpu];
    }
    printf("\n");
#endif
}

void hv_scan_t8142_guest_modules(void)
{
    hv_scan_guest_modules();
}

void hv_report_t8142_process(struct exc_info *ctx)
{
    hv_report_t8142_current_process(ctx);
}

/*
 * NT links several vector tables a few pages apart and moves each CPU to one of them seconds
 * after boot. Each forwards its EL1 entries to the main table with a B. Redirect their EL0
 * entries together with the main table's: PatchGuard takes its reference copy in between, and a
 * table changed later is a CRITICAL_STRUCTURE_CORRUPTION (0x109) minutes afterwards.
 */
#define NT_VECTOR_TABLE_SIZE    0x800UL
#define NT_VECTOR_VARIANT_REACH 0x10000UL

static void hv_patch_nt_vector_variants(u64 vbar)
{
    for (u64 table = vbar - NT_VECTOR_VARIANT_REACH; table < vbar + NT_VECTOR_VARIANT_REACH;
         table += NT_VECTOR_TABLE_SIZE) {
        u32 entry = 0, lower = 0;

        if (table == vbar || !hv_read_guest32(table, &entry) ||
            (entry & 0xfc000000U) != 0x14000000U ||
            table + (((s64)((u64)(entry & 0x03ffffffU) << 38)) >> 36) != vbar)
            continue;
        if (hv_read_guest32(table + HV_VECTOR_SYNC_LOWER_A64, &lower) &&
            hv_can_displace_vector_insn(lower))
            hv_patch_undef_vector_in(table, HV_VECTOR_SYNC_LOWER_A64);
    }
}

void hv_recheck_t8142_undef_vector(struct exc_info *ctx)
{
    hv_track_t8142_undef_vector(ctx);

    if (!hv_windows_guest_compat_enabled() || !hv_absent_pmuv3())
        return;

    u64 vbar = mrs(VBAR_EL12);
    if (!vbar)
        return;

    u64 live_pa = hv_absent_pmu_translate(vbar, false, 4);
    if (!live_pa)
        return;

    /* Cache PE/non-PE classification per-CPU for (vttbr, vbar) to avoid repeated PE walks. */
    static u64 recheck_vbar[MAX_CPUS];
    static u64 recheck_vttbr[MAX_CPUS];
    static u64 recheck_pa[MAX_CPUS];
    static bool recheck_is_nt[MAX_CPUS];
    static bool recheck_ok[MAX_CPUS];
    u64 cur_vttbr = hv_nv2_current_vttbr();
    u32 cpu = smp_id();
    bool same_vbar = cpu < MAX_CPUS && recheck_vbar[cpu] == vbar && recheck_vttbr[cpu] == cur_vttbr;
    if (same_vbar && recheck_ok[cpu] && recheck_pa[cpu] == live_pa && !recheck_is_nt[cpu])
        return;

    bool ok = true;
    bool is_nt = false;
    if (hv_nv2_cpu_in_vel2() || vbar < 0xffff000000000000UL) {
        ok &= hv_patch_undef_vector_in(vbar, HV_VECTOR_SYNC_CURRENT_SP0);
        ok &= hv_patch_undef_vector_in(vbar, HV_VECTOR_SYNC_CURRENT_SPX);
    } else {
        if (same_vbar) {
            is_nt = recheck_is_nt[cpu];
        } else {
            u64 pe_base = hv_find_guest_pe_base(vbar);
            u32 arm64_magic = 0;
            bool is_linux = pe_base && hv_read_guest32(pe_base + 0x38, &arm64_magic) &&
                            arm64_magic == 0x644d5241U;
            is_nt = pe_base && !is_linux;
        }
        ok &= hv_patch_undef_vector_in(vbar, HV_VECTOR_SYNC_CURRENT_SP0);
        if (is_nt) {
            if (chip_id == T8132)
                ok &= hv_patch_undef_vector_in(vbar, HV_VECTOR_SYNC_CURRENT_SPX);
            ok &= hv_patch_undef_vector_in(vbar, HV_VECTOR_SYNC_LOWER_A64);
            hv_patch_nt_vector_variants(vbar);
        } else {
            ok &= hv_patch_undef_vector_in(vbar, HV_VECTOR_SYNC_CURRENT_SPX);
            ok &= hv_patch_undef_vector_in(vbar, HV_VECTOR_SYNC_LOWER_A64);
        }
    }

    if (cpu < MAX_CPUS) {
        recheck_vbar[cpu] = vbar;
        recheck_vttbr[cpu] = cur_vttbr;
        recheck_pa[cpu] = live_pa;
        recheck_is_nt[cpu] = is_nt;
        recheck_ok[cpu] = ok;
    }
}

void hv_track_t8142_undef_vector(struct exc_info *ctx)
{
    if (!hv_windows_guest_compat_enabled())
        return;

    UNUSED(ctx);

    if (!hv_absent_pmuv3())
        return;

    /*
     * This runs on every synchronous exception from the guest, so the common
     * case -- the guest is using the same vector table it used last time -- has
     * to cost a register read and a compare, nothing more.  Anything that walks
     * page tables or touches guest memory per trap is far too expensive to sit
     * here; that is a measured statement, not a precaution.
     */
    static u64 last_vbar[MAX_CPUS];
    static u64 last_vttbr[MAX_CPUS];
    static bool last_vbar_valid[MAX_CPUS];
    static DECLARE_SPINLOCK(t8142_vbar_track_lock);
    static struct {
        u64 vttbr;
        u64 vbar;
    } tracked_vbars[64];
    static u32 tracked_vbar_count;
    u64 cpu = smp_id();
    u64 vbar = mrs(VBAR_EL12);
    u64 cur_vttbr = hv_nv2_current_vttbr();

    if (cpu < MAX_CPUS && last_vbar_valid[cpu] && vbar == last_vbar[cpu] &&
        cur_vttbr == last_vttbr[cpu])
        return;

    /*
     * Under FEAT_NV2 nested virtualization, CPUs constantly alternate between
     * L1 (hvaa64.exe) and L2 (VTL0/VTL1/WSL2) vector tables. Fast-hit any
     * (vttbr, vbar) already processed so we never re-run hv_find_guest_pe_base()
     * (which walks up to 16 MiB backwards) on VM-entry/VM-exit transitions.
     */
    u32 n_tracked = __atomic_load_n(&tracked_vbar_count, __ATOMIC_ACQUIRE);
    for (u32 i = 0; i < n_tracked; i++) {
        if (tracked_vbars[i].vttbr == cur_vttbr && tracked_vbars[i].vbar == vbar) {
            if (cpu < MAX_CPUS) {
                last_vbar[cpu] = vbar;
                last_vttbr[cpu] = cur_vttbr;
                last_vbar_valid[cpu] = true;
            }
            return;
        }
    }

    if (!vbar || !hv_absent_pmu_translate(vbar, false, 4))
        return;

    /*
     * At Virtual EL2 (Mu / winload / hvaa64.exe), only redirect current-EL
     * sync vectors (+0x000/+0x200) and never touch +0x400 (L2 VM-exit vector)
     * or misidentify hvaa64.exe as t8142_kernel_base.
     */
    if (hv_nv2_cpu_in_vel2()) {
        hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_CURRENT_SP0);
        hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_CURRENT_SPX);
    } else if (vbar >= 0xffff000000000000UL) {
        u64 pe_base = hv_find_guest_pe_base(vbar);
        u32 arm64_magic = 0;
        bool is_linux = pe_base && hv_read_guest32(pe_base + 0x38, &arm64_magic) &&
                        arm64_magic == 0x644d5241U; /* "ARM\x64" Linux Image header */
        if (pe_base && !is_linux) {
            hv_scan_guest_image_absent_regs(vbar);

            static DECLARE_SPINLOCK(t8142_sweep_lock);
            static u64 swept_bases[4];
            static u32 swept_count;
            bool do_sweep = false;

            spin_lock(&t8142_sweep_lock);
            bool already = false;
            for (u32 i = 0; i < swept_count; i++)
                if (swept_bases[i] == pe_base)
                    already = true;
            if (!already && swept_count < ARRAY_SIZE(swept_bases)) {
                swept_bases[swept_count++] = pe_base;
                do_sweep = true;
            }
            spin_unlock(&t8142_sweep_lock);

            if (do_sweep) {
                hv_sweep_guest_images(pe_base);
                hv_scan_guest_modules();
            }

            hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_CURRENT_SP0);
            /* T8132 standalone NT takes absent-PMUv3 UNDEF traps on EL1h (+0x200) before image sweep. */
            if (chip_id == T8132)
                hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_CURRENT_SPX);
            hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_LOWER_A64);
            hv_patch_nt_vector_variants(vbar);
        } else {
            /* Non-Windows EL1 kernel (e.g. WSL2 Linux): redirect EL1t, EL1h, and EL0 sync slots. */
            hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_CURRENT_SP0);
            hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_CURRENT_SPX);
            hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_LOWER_A64);
        }
    } else {
        /*
         * Redirect both synchronous "current EL" slots, not just the one matching
         * the guest's PSTATE right now: which slot a future fault uses depends on
         * the stack mode it faults in, which we cannot know ahead of time.  The NT
         * kernel runs EL1t and the boot manager EL1h, and either can take the
         * fault we are here to intercept.
         */
        hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_CURRENT_SP0);
        hv_patch_t8142_undef_vector(HV_VECTOR_SYNC_CURRENT_SPX);
    }

    spin_lock(&t8142_vbar_track_lock);
    bool seen = false;
    for (u32 i = 0; i < tracked_vbar_count; i++) {
        if (tracked_vbars[i].vttbr == cur_vttbr && tracked_vbars[i].vbar == vbar) {
            seen = true;
            break;
        }
    }
    if (!seen && tracked_vbar_count < ARRAY_SIZE(tracked_vbars)) {
        u32 idx = tracked_vbar_count;
        tracked_vbars[idx].vttbr = cur_vttbr;
        tracked_vbars[idx].vbar = vbar;
        __atomic_store_n(&tracked_vbar_count, idx + 1, __ATOMIC_RELEASE);
    }
    spin_unlock(&t8142_vbar_track_lock);

    if (cpu < MAX_CPUS) {
        last_vbar[cpu] = vbar;
        last_vttbr[cpu] = cur_vttbr;
        last_vbar_valid[cpu] = true;
    }
}
