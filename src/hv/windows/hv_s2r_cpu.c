/* SPDX-License-Identifier: MIT */
/* Guest cores through the way back of a power loss: see hv_s2r_cpu.h. */

#include "hv_s2r_cpu.h"
#include "cpu_regs.h"
#include "hv.h"
#include "hv_exc_internal.h"
#include "hv_exit_record.h"
#include "hv_s2r.h"
#include "hv_s2r_soc.h"
#include "hv_s2r_test.h"
#include "hv_soc_sleep.h"
#include "hv_vcpu_snapshot.h"
#include "hv_vgic.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#include "windows_compat.h"

#define S2R_CPU_WAKE_STACK SZ_16K

#define S2R_CPU_ANSWER_US 10000
#define S2R_CPU_GATHER_US 2000
#define S2R_CPU_HELD_US   10000
#define S2R_CPU_BACK_US   100000
#define S2R_CPU_DOWN_US   10000
#define S2R_CPU_SETTLE_US 300 /* the Linux driver's, from the last stop bit to the next step */

#define S2R_TIMER_MASKED BIT(1)

#define UPMCR0_IMODE (7ULL << 16)

struct s2r_el2 {
#define X(name, bits) u64 v_##name;
    HV_S2R_EL2_REGS(X)
#undef X
    u64 ich_hcr;
    u64 lr[8];
};

struct s2r_cpu {
    /* Read with the MMU off (failure mode 5). */
    u64 mair, tcr, ttbr0, ttbr1, sctlr;
    u64 sp; /* hv_s2r_ctx_call() */

    u32 state;   /* enum hv_s2r_cpu_state */
    u32 order;   /* enum hv_s2r_cpu_order */
    u32 go;      /* put everything back now (failure mode 14) */
    u32 hold;    /* stay at EL2 once back, until the boot core clears it (failure mode 13) */
    u32 stirred; /* an interrupt came while it was held (failure mode 17) */
    u32 refusal;
    u32 resets;           /* how often it came through s2r_cpu_wake() since the request */
    int diff;             /* what did not come back: a snapshot index, or */
    const char *el2_diff; /* the name of an EL2 register */
    u64 was, is;

    u8 *wake_stack;
    /* The boot core's only: run first on its wake, with the MMU off (hv_s2r_soc.h, 10). */
    void (*early)(void *arg);
    void *early_arg;
    struct s2r_el2 el2, el2_after;
    struct hv_vcpu_snapshot guest, guest_after;
} ALIGNED(128);

/* hv_asm.S: call fn(arg) with everything needed to come back to this point kept on the stack and
 * its address in *sp.  Returns what fn returns, or 1 when hv_s2r_ctx_resume(sp) brings it back. */
u64 hv_s2r_ctx_call(u64 *sp, u64 (*fn)(void *arg), void *arg);
void hv_s2r_ctx_resume(u64 *sp) __attribute__((noreturn));
/* The MMU off, onto another stack and into fn(). */
void hv_s2r_reenter(u64 sctlr, void *stack, void (*fn)(void)) __attribute__((noreturn));

extern u64 hv_cpus_in_guest;
extern u64 hv_cpus_idle_el2;
extern u64 hv_rendezvous_pending;
void hv_gic_cpuif_sync_vi(void);

#define S2R_ISR_IRQ BIT(7)

static struct s2r_cpu *s2r_cpus[MAX_CPUS];
static struct s2r_cpu *s2r_boot; /* winsleep=5: the boot core's, apart from the others' */
static bool s2r_cpu_on;
static bool s2r_cpu_armed; /* s2r_cpu_on was set once: a later false is a stop */

/* The boot core's; the epoch's end, on any core, reads and clears the counts for its one line. */
static int s2r_cpu_last = -1;
static u64 s2r_cpu_due;
static u64 s2r_cpu_ok_mask, s2r_cpu_seen, s2r_cpu_not_mask;
static u32 s2r_cpu_ok, s2r_cpu_unanswered, s2r_cpu_refused, s2r_cpu_last_refusal;
static u32 s2r_cpu_up; /* looks with none of the wanted cores at rest */

/* The freeze.  `others` is every started core but the boot core, 0 if there is no freeze. */
static u64 s2r_freeze_others;
static bool s2r_freeze_ok;
static u32 s2r_freezes, s2r_freeze_undone;
static u32 s2r_freeze_not[HV_S2R_FREEZE_VERDICTS];
static u32 s2r_freeze_awake[MAX_CPUS]; /* how often each of them was why */

/* Not per epoch: for the marks of the attempts and the tick's record (hv_s2r_test.h). */
static u32 s2r_attempts, s2r_all_undone, s2r_all_freezes;
static u32 s2r_all_not[HV_S2R_FREEZE_VERDICTS];

/* The attempt under way, or the last one. */
#define S2R_TRY_NONE 0xf
#define S2R_TRY_MANY 0xe
static struct {
    int core;
    bool held;
} s2r_try = {.core = S2R_TRY_NONE};

/* The context and an uncached wake stack: read with the MMU off (failure mode 5). */
static struct s2r_cpu *s2r_cpu_alloc(void)
{
    struct s2r_cpu *c = memalign(__alignof__(*c), sizeof(*c));
    u8 *stack = memalign(SZ_16K, S2R_CPU_WAKE_STACK);

    if (!c || !stack) {
        free(c);
        free(stack);
        return NULL;
    }
    memset(c, 0, sizeof(*c));
    memset(stack, 0, S2R_CPU_WAKE_STACK);
    mmu_map_uncached((u64)stack, S2R_CPU_WAKE_STACK);
    mmu_flush_own_tlb();
    dc_civac_range(stack, S2R_CPU_WAKE_STACK);
    sysop("dsb sy");
    c->wake_stack = stack;
    return c;
}

void hv_s2r_cpu_init(int freeze)
{
    int n = 0;
    u64 others = 0;
    bool all = true;

    if (chip_id != T8142)
        return;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (i == boot_cpu_idx || !smp_is_alive(i))
            continue;

        struct s2r_cpu *c = s2r_cpu_alloc();

        if (!c) {
            printf("HV: s2r: no memory to save CPU %d\n", i);
            all = false;
            break;
        }
        __atomic_store_n(&s2r_cpus[i], c, __ATOMIC_RELEASE);
        others |= BIT(i);
        n++;
    }
    if (!n)
        return;
    if (freeze && all)
        s2r_freeze_others = others;
    s2r_cpu_armed = true;
    __atomic_store_n(&s2r_cpu_on, true, __ATOMIC_RELEASE);
    printf("HV: s2r: %d cores go through a wake one at a time during standby%s\n", n,
           s2r_freeze_others ? ", then together" : "");
}

void hv_s2r_cpu_limit(int cycle, int freeze)
{
    if (!freeze)
        s2r_freeze_others = 0;
    if (!cycle)
        __atomic_store_n(&s2r_cpu_on, false, __ATOMIC_RELEASE);
}

unsigned long long hv_s2r_cpu_cores(void)
{
    u64 cores = 0;

    for (int i = 0; i < MAX_CPUS; i++)
        if (s2r_cpus[i])
            cores |= BIT(i);
    return cores;
}

int hv_s2r_cpu_passed(unsigned int step)
{
    u64 cores = hv_s2r_cpu_cores();

    if (step == HV_S2R_TEST_CYCLE)
        return s2r_cpu_ok_mask == cores && s2r_cpu_ok >= 2 * (u32)__builtin_popcountll(cores);
    return step == HV_S2R_TEST_WHOLE && s2r_freezes >= 5;
}

int hv_s2r_cpu_stopped(void)
{
    return s2r_cpu_armed && !__atomic_load_n(&s2r_cpu_on, __ATOMIC_ACQUIRE);
}

void hv_s2r_cpu_test_record(unsigned long *esr, unsigned long *addr)
{
    *esr = (u64)min(s2r_all_undone, 15U) << 28 | ((u64)s2r_cpu_last & 0xf) << 24 |
           (u64)(s2r_attempts & 0xfff) << 12 | (s2r_cpu_seen & 0x3ff);
    *addr = (u64)min(s2r_all_freezes, 255U) << 24 | (u64)hv_s2r_freeze_not_byte(s2r_all_not) << 32;
}

/* From hv.c, for the record of an SError on this CPU. */
void hv_s2r_cpu_fault(struct hv_exit_s2r_serror *s)
{
    int core = s2r_try.core == S2R_TRY_MANY ? smp_id() : s2r_try.core;
    struct s2r_cpu *c = core < MAX_CPUS ? s2r_cpus[core] : NULL;

    s->core = (u32)s2r_try.core;
    s->attempts = s2r_attempts;
    s->held = s2r_try.held;
    if (c) {
        s->order = __atomic_load_n(&c->order, __ATOMIC_RELAXED);
        s->state = __atomic_load_n(&c->state, __ATOMIC_RELAXED);
        s->resets = __atomic_load_n(&c->resets, __ATOMIC_RELAXED);
    }
}

static void s2r_attempt_begin(int core)
{
    s2r_attempts++;
    s2r_try.held = false;
    s2r_try.core = core;
}

/* ---- the core that is held ---- */

static void s2r_el2_save(struct s2r_el2 *r)
{
/* mrs() and msr() from the inside: here `name` is already the list that sys_reg() makes. */
#define X(name, bits) r->v_##name = _mrs(sr_tkn(name));
    HV_S2R_EL2_REGS(X)
#undef X
    r->ich_hcr = mrs(ICH_HCR_EL2);
    for (u32 i = 0; i < hv_vgic3_num_lrs() && i < ARRAY_SIZE(r->lr); i++)
        r->lr[i] = hv_vgic3_read_lr(i);
}

static void s2r_el2_restore(const struct s2r_el2 *r)
{
#define X(name, bits) _msr(sr_tkn(name), r->v_##name);
    HV_S2R_EL2_REGS(X)
#undef X
    for (u32 i = 0; i < hv_vgic3_num_lrs() && i < ARRAY_SIZE(r->lr); i++)
        hv_vgic3_write_lr(i, r->lr[i]);
    msr(ICH_HCR_EL2, r->ich_hcr);
    sysop("isb");
}

/* What a power loss takes of them, but for EL2's vectors and the parts' own registers. */
static void s2r_el2_clobber(void)
{
    msr(ICH_HCR_EL2, 0);
    for (u32 i = 0; i < hv_vgic3_num_lrs(); i++)
        hv_vgic3_write_lr(i, 0);
    msr(ICH_VMCR_EL2, 0);
    msr(ICH_AP0R0_EL2, 0);
    msr(ICH_AP1R0_EL2, 0);
    msr(CNTP_CTL_EL0, S2R_TIMER_MASKED);
    msr(CNTV_CTL_EL0, S2R_TIMER_MASKED);
    msr(CNTP_CVAL_EL0, 0);
    msr(CNTV_CVAL_EL0, 0);
    msr(ESR_EL2, 0);
    msr(FAR_EL2, 0);
    msr(HPFAR_EL2, 0);
    msr(ELR_EL2, 0);
    msr(SPSR_EL2, 0);
    sysop("isb");
}

/* Failure mode 7, the hypervisor's half. */
static const char *s2r_el2_diff(struct s2r_cpu *c)
{
    const struct s2r_el2 *a = &c->el2, *b = &c->el2_after;

#define X(name, bits)                                                                              \
    if ((a->v_##name ^ b->v_##name) & (bits)) {                                                    \
        c->was = a->v_##name;                                                                      \
        c->is = b->v_##name;                                                                       \
        return #name;                                                                              \
    }
    HV_S2R_EL2_REGS(X)
#undef X
    for (u32 i = 0; i < ARRAY_SIZE(a->lr); i++) {
        if (a->lr[i] != b->lr[i]) {
            c->was = a->lr[i];
            c->is = b->lr[i];
            return "an ICH_LR";
        }
    }
    if (a->ich_hcr != b->ich_hcr) {
        c->was = a->ich_hcr;
        c->is = b->ich_hcr;
        return "ICH_HCR_EL2";
    }
    return NULL;
}

static void s2r_cpu_stop_all(void)
{
    __atomic_store_n(&s2r_cpu_on, false, __ATOMIC_RELEASE);
}

static void s2r_cpu_set(struct s2r_cpu *c, u32 state)
{
    __atomic_store_n(&c->state, state, __ATOMIC_RELEASE);
}

/*
 * Failure mode 1: only from a sleep past its last refusal.  In the order of the Linux driver's core
 * power-down on this SoC: the stop request, the core's own interrupt sources quiet (a pending one
 * ends the WFI, masked or not), the power-down enables.  Not debug's hold: hv_s2r_soc.h, 27.
 */
static void __attribute__((noreturn)) s2r_cpu_off(struct s2r_cpu *c)
{
    smp_cycle_stop_self(smp_id());

    msr(CNTP_CTL_EL0, S2R_TIMER_MASKED);
    msr(CNTV_CTL_EL0, S2R_TIMER_MASKED);
    reg_set(SYS_IMP_APL_C1_6_EL1, C1_6_POWER_DOWN);
    msr(SYS_CNTP_CTL_EL02, S2R_TIMER_MASKED);
    msr(SYS_CNTV_CTL_EL02, S2R_TIMER_MASKED);
    msr(SYS_IMP_APL_PMCR0, 0);
    reg_clr(SYS_IMP_APL_UPMCR0, UPMCR0_IMODE);
    sysop("isb");
    reg_set(SYS_IMP_APL_DEEP_SLEEP_EL1, DEEP_SLEEP_ENABLE);
    s2r_cpu_set(c, HV_S2R_CPU_DOWN);
    /* The line that holds mair..sp, written since it was cleaned. */
    dc_civac_range(c, sizeof(*c));
    sysop("dsb sy");

    while (1) {
        cpu_wfi_stateless(); /* a WFI that does return can have lost the registers */
        msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    }
}

/* Everything a power loss takes, without one, and into the way back. */
static void __attribute__((noreturn)) s2r_cpu_reenter(struct s2r_cpu *c)
{
    hv_vcpu_snapshot_clobber(&c->guest);
    s2r_el2_clobber();
    hv_s2r_reenter(mrs(SCTLR_EL1) & ~(u64)(SCTLR_M | SCTLR_C), c->wake_stack + S2R_CPU_WAKE_STACK,
                   smp_cycle_wake);
}

/* On the core's own stack, below the kept context.  Returns only to run on. */
static u64 s2r_cpu_held(void *arg)
{
    struct s2r_cpu *c = arg;
    u64 sp = (u64)__builtin_frame_address(0) & ~(u64)15;
    u32 order;

    /* Failure modes 5 and 6.  `state` comes after, so that HELD means all of this is done. */
    dc_civac_range((void *)sp, hv_secondary_stack_top(smp_id()) - sp);
    dc_civac_range(c, sizeof(*c));
    sysop("dsb sy");
    s2r_cpu_set(c, HV_S2R_CPU_HELD);

    while ((order = __atomic_load_n(&c->order, __ATOMIC_ACQUIRE)) == HV_S2R_CPU_WAIT) {
        /* Failure mode 17.  Not any FIQ: aura's own tick falls due here too. */
        if ((mrs(ISR_EL1) & S2R_ISR_IRQ) || (mrs(SYS_IMP_APL_IPI_SR_EL1) & IPI_SR_PENDING))
            __atomic_store_n(&c->stirred, 1, __ATOMIC_RELAXED);
        sysop("yield");
    }
    if (order == HV_S2R_CPU_GO_OFF)
        s2r_cpu_off(c);
    if (order == HV_S2R_CPU_REENTER)
        s2r_cpu_reenter(c);
    return 0;
}

/*
 * Failure mode 15.  What is at c->sp went with the first return, so there is nothing to go back to:
 * the core stays here, on its wake stack.
 */
static void __attribute__((noreturn)) s2r_cpu_twice(struct s2r_cpu *c)
{
    int cpu = smp_id();

    s2r_cpu_stop_all();
    hv_windows_s2r_fail(cpu, hv_s2r_test_fail_word(HV_S2R_FAIL_TWICE, c->state & 0xff), BIT(cpu), 0,
                        true);
    while (1)
        sysop("wfe");
}

/*
 * Through smp_cycle_wake(), from the reset vector or s2r_cpu_reenter(): EL2 with exceptions set up,
 * the MMU off, on the wake stack.  EL2's translation as it was, then back onto the core's own
 * stack.
 */
static void s2r_cpu_wake(void *arg)
{
    struct s2r_cpu *c = arg;

    msr(DAIF, 0xf << 6);
    msr(MAIR_EL1, c->mair);
    msr(TCR_EL1, c->tcr);
    msr(TTBR0_EL1, c->ttbr0);
    msr(TTBR1_EL1, c->ttbr1);
    if (supports_pan())
        msr(PAN, 0);
    sysop("isb");
    sysop("dsb sy");
    sysop("tlbi alle2");
    sysop("dsb nsh");
    sysop("isb");
    msr(SCTLR_EL1, c->sctlr);
    sysop("isb");
    if (__atomic_fetch_add(&c->resets, 1, __ATOMIC_ACQ_REL))
        s2r_cpu_twice(c);
    hv_s2r_ctx_resume(&c->sp);
}

/* Back on the core's own stack, with EL2's translation on and nothing else. */
static void s2r_cpu_put_back(struct s2r_cpu *c)
{
    s2r_cpu_set(c, HV_S2R_CPU_MMU_ON);
    while (!__atomic_load_n(&c->go, __ATOMIC_ACQUIRE)) /* failure mode 14 */
        sysop("yield");

    hv_vcpu_snapshot_restore_host(&c->guest);
    s2r_el2_restore(&c->el2);
    hv_vcpu_snapshot_restore_guest(&c->guest);

    /* Failure mode 7. */
    s2r_el2_save(&c->el2_after);
    c->el2_diff = s2r_el2_diff(c);
    c->diff = HV_VCPU_DIFF_SHAPE;
    if (hv_vcpu_snapshot_save(&c->guest_after) == HV_VCPU_OK)
        c->diff = hv_vcpu_snapshot_diff(&c->guest, &c->guest_after);
}

static void s2r_cpu_cycle(struct s2r_cpu *c)
{
    u32 want = HV_S2R_CPU_REQUEST;

    /* Failure mode 2. */
    if (!__atomic_compare_exchange_n(&c->state, &want, HV_S2R_CPU_SAVING, false, __ATOMIC_ACQ_REL,
                                     __ATOMIC_RELAXED))
        return;

    c->refusal = hv_vcpu_snapshot_save(&c->guest);
    if (c->refusal != HV_VCPU_OK) {
        s2r_cpu_set(c, HV_S2R_CPU_REFUSED);
        return;
    }
    s2r_el2_save(&c->el2);
    c->mair = mrs(MAIR_EL1); /* EL2's own, as HCR_EL2.E2H is set */
    c->tcr = mrs(TCR_EL1);
    c->ttbr0 = mrs(TTBR0_EL1);
    c->ttbr1 = mrs(TTBR1_EL1);
    c->sctlr = mrs(SCTLR_EL1);

    /* Marked idle in EL2 while saved, off and held, so that hv_soc_sleep_query() does not count
     * this core as HV_SOC_SLEEP_VCPU_AWAKE. */
    __atomic_or_fetch(&hv_cpus_idle_el2, BIT(smp_id()), __ATOMIC_RELEASE);
    c->el2_diff = NULL;
    c->diff = -1;
    if (hv_s2r_ctx_call(&c->sp, s2r_cpu_held, c))
        s2r_cpu_put_back(c);
    s2r_cpu_set(c, HV_S2R_CPU_AWAKE);
    while (__atomic_load_n(&c->hold, __ATOMIC_ACQUIRE)) /* failure mode 13 */
        sysop("yield");
    __atomic_and_fetch(&hv_cpus_idle_el2, ~BIT(smp_id()), __ATOMIC_RELEASE);
    smp_send_ipi(smp_id()); /* failure mode 8 */
}

/* Failure mode 16. */
void hv_s2r_cpu_waited(void)
{
    int me = smp_id();
    struct s2r_cpu *c = s2r_cpus[me];

    if (!c || me == boot_cpu_idx || !__atomic_load_n(&s2r_cpu_on, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&c->state, __ATOMIC_ACQUIRE) != HV_S2R_CPU_REQUEST)
        return;

    /* The kick, then what may have come with it: an interrupt that another core sends the guest
     * is marked before its kick, so it shows here or kicks again. */
    msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    sysop("isb");
    hv_gic_cpuif_sync_vi();
    if (mrs(ISR_EL1) || (mrs(HCR_EL2) & (HCR_VI | HCR_VF)) ||
        __atomic_load_n(&hv_rendezvous_pending, __ATOMIC_ACQUIRE)) {
        smp_send_ipi(me); /* the kick that was taken here */
        return;
    }
    s2r_cpu_cycle(c);
}

/* ---- the boot core's own power loss, in a sleep of the SoC (winsleep=5) ---- */

extern u8 _stack_bot[];

int hv_s2r_cpu_boot_init(void)
{
    if (chip_id != T8142 || s2r_boot)
        return s2r_boot ? 0 : -1;
    s2r_boot = s2r_cpu_alloc();
    return s2r_boot ? 0 : -1;
}

/* As s2r_cpu_wake(), after the sleep's own first steps. */
static void s2r_boot_wake(void *arg)
{
    struct s2r_cpu *c = arg;

    msr(DAIF, 0xf << 6);
    if (c->early)
        c->early(c->early_arg); /* returns only if the sleep is the one that was armed */
    s2r_cpu_wake(c);
}

int hv_s2r_cpu_boot_arm(void)
{
    struct s2r_cpu *c = s2r_boot;

    return c && smp_cycle_arm_boot(c->wake_stack + S2R_CPU_WAKE_STACK, s2r_boot_wake, c);
}

/* Failure mode 5: the frames the wake returns to, and the context, from here up. */
void hv_s2r_cpu_boot_clean(void)
{
    u64 sp = (u64)__builtin_frame_address(0) & ~(u64)15;

    dc_civac_range((void *)sp, (u64)_stack_bot - sp);
    dc_civac_range(s2r_boot, sizeof(*s2r_boot));
    sysop("dsb sy");
}

/* ---- the other cores in that sleep, from the boot core ---- */

static void s2r_cpu_tell(u64 cores, enum hv_s2r_cpu_order order)
{
    for (int i = 0; i < MAX_CPUS; i++)
        if ((cores & BIT(i)) && s2r_cpus[i])
            __atomic_store_n(&s2r_cpus[i]->order, order, __ATOMIC_RELEASE);
}

unsigned long long hv_s2r_cpu_off(unsigned long long cores)
{
    u64 timeout = timeout_calculate(S2R_CPU_DOWN_US);
    u64 off = 0;

    for (int i = 0; i < MAX_CPUS; i++)
        if ((cores & BIT(i)) && s2r_cpus[i])
            s2r_cpus[i]->go = 0; /* the order below publishes it */
    s2r_cpu_tell(cores, HV_S2R_CPU_GO_OFF);
    for (int i = 0; i < MAX_CPUS; i++)
        while ((cores & BIT(i)) && s2r_cpus[i] &&
               __atomic_load_n(&s2r_cpus[i]->state, __ATOMIC_ACQUIRE) != HV_S2R_CPU_DOWN &&
               !timeout_expired(timeout))
            ;
    udelay(S2R_CPU_SETTLE_US);
    for (int i = 0; i < MAX_CPUS; i++)
        if ((cores & BIT(i)) && smp_cycle_pmgr_off(i))
            off |= BIT(i);
    return off;
}

unsigned long long hv_s2r_cpu_stirred(unsigned long long cores)
{
    u64 stirred = 0;

    for (int i = 0; i < MAX_CPUS; i++)
        if ((cores & BIT(i)) && s2r_cpus[i] &&
            __atomic_load_n(&s2r_cpus[i]->stirred, __ATOMIC_RELAXED))
            stirred |= BIT(i);
    return stirred;
}

void hv_s2r_cpu_start(unsigned long long cores)
{
    smp_cycle_start(cores);
}

/* A saved core's timers, for a counter that moved by @add (hv_s2r_soc.h, 13). */
static void s2r_cpu_shift(int cpu, struct s2r_cpu *c, u64 add)
{
    unsigned long long *phys = &c->guest.reg[HV_VCPU_REG_CNTP_CVAL_EL02];

    c->el2.v_CNTP_CVAL_EL0 = hv_s2r_soc_shift(c->el2.v_CNTP_CVAL_EL0, add);
    c->el2.v_CNTV_CVAL_EL0 = hv_s2r_soc_shift(c->el2.v_CNTV_CVAL_EL0, add);
    /* Firmware's expired one is known by its value; moved, it would pass for the guest's
     * (hv_s2r_soc.h, 29). */
    if (!hv_gic_cpuif_timer_inherited(cpu, *phys))
        *phys = hv_s2r_soc_shift(*phys, add);
    /* An offset, not a deadline: it wraps, as stolen_time does (hv_add_time()). */
    c->guest.reg[HV_VCPU_REG_CNTVOFF_EL2] += add;
    dc_cvac_range(c, sizeof(*c));
}

void hv_s2r_cpu_shift_saved(unsigned long long cores, unsigned long long add)
{
    if (!add)
        return;
    for (int i = 0; i < MAX_CPUS; i++)
        if ((cores & BIT(i)) && s2r_cpus[i])
            s2r_cpu_shift(i, s2r_cpus[i], add);
    if (s2r_boot)
        s2r_cpu_shift(boot_cpu_idx, s2r_boot, add);
    sysop("dsb sy");
}

/*
 * Failure mode 7.  Whether everything the core compared came back.  What did not goes on record
 * first; a core that is not the same must not run the guest again.
 */
static bool s2r_cpu_same(int cpu, const struct s2r_cpu *c)
{
    if (!c->el2_diff && c->diff < 0)
        return true;

    bool host = c->el2_diff, guest = !host && c->diff < HV_VCPU_REG_COUNT;
    u64 was = guest ? c->guest.reg[c->diff] : host ? c->was : 0;
    u64 is = guest ? c->guest_after.reg[c->diff] : host ? c->is : 0;

    s2r_cpu_stop_all();
    hv_windows_s2r_fail(cpu,
                        hv_s2r_test_fail_word(HV_S2R_FAIL_DIFFERS, host ? 0xffff : (u32)c->diff),
                        was, is, true);
    printf("HV: s2r: way back FAILED on CPU %d: %s was 0x%lx, came back 0x%lx; it stays at EL2\n",
           cpu, host ? c->el2_diff : hv_vcpu_reg_name(c->diff), was, is);
    return false;
}

/*
 * As s2r_cpu_cycle(), on the boot core: down(arg) runs on the saved context and does not
 * return once it committed; the reset comes back through early(arg), and up(arg) runs with the
 * MMU on, before anything of the guest's or EL2's is put back.
 */
enum hv_s2r_cpu_boot hv_s2r_cpu_boot_cycle(u64 (*down)(void *arg), void (*early)(void *arg),
                                           void (*up)(void *arg), void *arg)
{
    struct s2r_cpu *c = s2r_boot;

    if (!c)
        return HV_S2R_CPU_BOOT_REFUSED;
    c->refusal = hv_vcpu_snapshot_save(&c->guest);
    if (c->refusal != HV_VCPU_OK)
        return HV_S2R_CPU_BOOT_REFUSED;
    s2r_el2_save(&c->el2);
    c->mair = mrs(MAIR_EL1);
    c->tcr = mrs(TCR_EL1);
    c->ttbr0 = mrs(TTBR0_EL1);
    c->ttbr1 = mrs(TTBR1_EL1);
    c->sctlr = mrs(SCTLR_EL1);
    c->early = early;
    c->early_arg = arg;
    c->resets = 0;
    s2r_cpu_set(c, HV_S2R_CPU_DOWN);

    bool slept = hv_s2r_ctx_call(&c->sp, down, arg);

    smp_cycle_disarm_boot();
    if (slept) {
        s2r_cpu_set(c, HV_S2R_CPU_MMU_ON);
        up(arg);
        hv_vcpu_snapshot_restore_host(&c->guest);
    }
    s2r_el2_restore(&c->el2);
    hv_vcpu_snapshot_restore_guest(&c->guest);

    s2r_el2_save(&c->el2_after);
    c->el2_diff = s2r_el2_diff(c);
    c->diff = HV_VCPU_DIFF_SHAPE;
    if (hv_vcpu_snapshot_save(&c->guest_after) == HV_VCPU_OK)
        c->diff = hv_vcpu_snapshot_diff(&c->guest, &c->guest_after);
    s2r_cpu_set(c, HV_S2R_CPU_IDLE);
    /* Also when a step refused.  The host tick that ends a session for another core is this one's,
     * so there is nobody to wait for. */
    if (!s2r_cpu_same(smp_id(), c))
        reboot();
    return slept ? HV_S2R_CPU_BOOT_WHOLE : HV_S2R_CPU_BOOT_NOT_DOWN;
}

/* ---- the boot core ---- */

static bool s2r_cpu_wait(struct s2r_cpu *c, bool (*done)(u32 state), u32 us)
{
    u64 timeout = timeout_calculate(us);

    while (!done(__atomic_load_n(&c->state, __ATOMIC_ACQUIRE)))
        if (timeout_expired(timeout))
            return done(__atomic_load_n(&c->state, __ATOMIC_ACQUIRE));
    return true;
}

static bool s2r_cpu_answered(u32 state)
{
    return state != HV_S2R_CPU_REQUEST;
}

static bool s2r_cpu_held_or_settled(u32 state)
{
    return state == HV_S2R_CPU_HELD || hv_s2r_cpu_settled(state);
}

static bool s2r_cpu_settled(u32 state)
{
    return hv_s2r_cpu_settled(state);
}

/* Whether the core came the way it was told to, @resets times through s2r_cpu_wake(), and whole. */
static bool s2r_cpu_whole(int cpu, struct s2r_cpu *c, u32 resets)
{
    if (c->resets != resets) {
        s2r_cpu_stop_all();
        hv_windows_s2r_fail(
            cpu,
            hv_s2r_test_fail_word(HV_S2R_FAIL_NO_WAKE, (c->state & 0xff) | (c->resets & 0xff) << 8),
            resets, c->resets, true);
        printf("HV: s2r: CPU %d came back %u times through its wake, not %u; stopped\n", cpu,
               c->resets, resets);
        return false;
    }
    return s2r_cpu_same(cpu, c);
}

/* Ask one core to stop at EL2.  The way back is in place before it can see the request. */
static bool s2r_cpu_ask(int cpu)
{
    struct s2r_cpu *c = s2r_cpus[cpu];

    if (!smp_cycle_arm(cpu, c->wake_stack + S2R_CPU_WAKE_STACK, s2r_cpu_wake, c))
        return false;
    c->order = HV_S2R_CPU_WAIT;
    c->go = 1;
    c->hold = 1;
    c->resets = 0;
    c->stirred = 0;
    s2r_cpu_set(c, HV_S2R_CPU_REQUEST);
    hv_kick_cpu(cpu);
    return true;
}

/*
 * Whether the core asked waits for an order (failure mode 3).  Also true for one that is late, so
 * its state says whether it is held.  If not, it is as it was before the request.
 */
static bool s2r_cpu_going(int cpu)
{
    struct s2r_cpu *c = s2r_cpus[cpu];

    if (!s2r_cpu_wait(c, s2r_cpu_answered, S2R_CPU_ANSWER_US)) {
        u32 asked = HV_S2R_CPU_REQUEST;

        /* Failure mode 2; if the swap fails the core has just answered. */
        if (__atomic_compare_exchange_n(&c->state, &asked, HV_S2R_CPU_IDLE, false, __ATOMIC_ACQ_REL,
                                        __ATOMIC_ACQUIRE)) {
            smp_cycle_disarm(cpu);
            s2r_cpu_unanswered++;
            s2r_cpu_not_mask |= BIT(cpu);
            return false;
        }
    }

    s2r_cpu_wait(c, s2r_cpu_held_or_settled, S2R_CPU_HELD_US);
    if (__atomic_load_n(&c->state, __ATOMIC_ACQUIRE) != HV_S2R_CPU_REFUSED)
        return true;
    s2r_cpu_refused++;
    s2r_cpu_not_mask |= BIT(cpu);
    s2r_cpu_last_refusal = c->refusal;
    smp_cycle_disarm(cpu);
    s2r_cpu_set(c, HV_S2R_CPU_IDLE);
    return false;
}

/* The core has its order, or was started after a sleep. */
static bool s2r_cpu_back(int cpu, bool slept)
{
    struct s2r_cpu *c = s2r_cpus[cpu];

    if (s2r_cpu_wait(c, s2r_cpu_settled, S2R_CPU_BACK_US))
        return true;

    /* Failure mode 4. */
    s2r_cpu_stop_all();

    bool off = smp_cycle_pmgr_off(cpu);

    hv_windows_s2r_fail(cpu,
                        hv_s2r_test_fail_word(HV_S2R_FAIL_LOST,
                                              (c->state & 0xff) | (u32)slept << 8 | (u32)off << 9),
                        BIT(cpu), 0, true);
    printf("HV: s2r: CPU %d did not come back%s (state %u, power %s); the guest has lost it\n", cpu,
           slept ? " from a sleep" : "", c->state, off ? "off" : "on");
    return false;
}

/* Failure modes 7 and 13: let go of a core that is whole, and only of that. */
static void s2r_cpu_release(int cpu)
{
    __atomic_store_n(&s2r_cpus[cpu]->hold, 0, __ATOMIC_RELEASE);
}

static void s2r_cpu_done(int cpu)
{
    smp_cycle_disarm(cpu);
    s2r_cpu_set(s2r_cpus[cpu], HV_S2R_CPU_IDLE);
}

static void s2r_cpu_turn(int cpu)
{
    struct s2r_cpu *c = s2r_cpus[cpu];
    u64 mhz = mrs(CNTFRQ_EL0) / 1000000;
    const u32 step = HV_S2R_TEST_CYCLE;

    s2r_attempt_begin(cpu);
    hv_windows_s2r_mark(step, cpu, BIT(cpu), s2r_attempts);

    u64 start = hv_host_counter();

    if (!s2r_cpu_ask(cpu) || !s2r_cpu_going(cpu)) {
        hv_windows_s2r_mark_end();
        return;
    }
    s2r_try.held = true;
    hv_windows_s2r_phase(step, HV_S2R_PHASE_START);

    u64 told = hv_host_counter();

    s2r_cpu_tell(BIT(cpu), HV_S2R_CPU_REENTER);
    if (!s2r_cpu_back(cpu, false)) {
        hv_windows_s2r_mark_end();
        return;
    }

    u64 back = hv_host_counter();

    hv_windows_s2r_phase(step, HV_S2R_PHASE_COMPARE);

    bool whole = s2r_cpu_whole(cpu, c, 1);

    if (whole) {
        s2r_cpu_release(cpu);
        s2r_cpu_done(cpu);
    }
    hv_windows_s2r_mark_end();
    if (!whole)
        return;
    s2r_cpu_ok++;
    s2r_cpu_ok_mask |= BIT(cpu);
    if (!(s2r_cpu_seen & BIT(cpu))) {
        s2r_cpu_seen |= BIT(cpu);
        printf(
            "HV: s2r: CPU %d came back whole through its wake (held in %lu us, back in %lu us)\n",
            cpu, (told - start) / mhz, (back - told) / mhz);
    }
}

/* ---- all of them together ---- */

static void s2r_freeze(u64 cores)
{
    const u32 step = HV_S2R_TEST_WHOLE;
    /* winsleep=5, in a standby of the guest's: the SoC may sleep from here. */
    const bool soc = s2r_boot && !hv_s2r_test_now();
    u64 mhz = mrs(CNTFRQ_EL0) / 1000000;

    s2r_attempt_begin(S2R_TRY_MANY);
    hv_windows_s2r_mark(step, 0xf, cores, s2r_attempts);

    u64 start = hv_host_counter();
    u64 asked = 0, answered = 0, held = 0, back = 0, whole = 0;

    for (int i = 0; i < MAX_CPUS; i++) {
        if (!(cores & BIT(i)))
            continue;
        if (!s2r_cpu_ask(i))
            break;
        asked |= BIT(i);
    }
    hv_windows_s2r_phase(step, HV_S2R_PHASE_HELD);
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!(asked & BIT(i)) || !s2r_cpu_going(i))
            continue;
        answered |= BIT(i);
        if (__atomic_load_n(&s2r_cpus[i]->state, __ATOMIC_ACQUIRE) == HV_S2R_CPU_HELD)
            held |= BIT(i);
    }

    bool frozen = held == cores;
    bool slept = false;
    enum hv_s2r_cpu_order order = HV_S2R_CPU_RUN_ON;
    u64 at = hv_host_counter();

    s2r_try.held = frozen;
    if (frozen) {
        hv_windows_s2r_phase(step, HV_S2R_PHASE_HOLD);
        if (soc)
            slept = hv_s2r_soc_try(cores, s2r_freeze_ok);
        /* Once is proof enough where a sleep is what the cores are held for. */
        if (!soc || !s2r_freeze_ok)
            order = HV_S2R_CPU_REENTER;
    }

    if (slept)
        hv_windows_s2r_phase(HV_S2R_STEP_SOC, HV_S2R_SOC_PHASE_WAIT);
    else
        hv_windows_s2r_phase(step, HV_S2R_PHASE_START);

    u64 told = hv_host_counter();

    /* Failure mode 3; after a sleep, 14: they had their order in it. */
    if (slept) {
        for (int i = 0; i < MAX_CPUS; i++)
            if (answered & BIT(i))
                __atomic_store_n(&s2r_cpus[i]->go, 1, __ATOMIC_RELEASE);
    } else {
        s2r_cpu_tell(answered, order);
    }
    for (int i = 0; i < MAX_CPUS; i++)
        if ((answered & BIT(i)) && s2r_cpu_back(i, slept))
            back |= BIT(i);

    u64 end = hv_host_counter();

    hv_windows_s2r_phase(step, HV_S2R_PHASE_COMPARE);
    for (int i = 0; i < MAX_CPUS; i++)
        if ((back & BIT(i)) &&
            s2r_cpu_whole(i, s2r_cpus[i], slept || order == HV_S2R_CPU_REENTER ? 1 : 0))
            whole |= BIT(i);
    for (int i = 0; i < MAX_CPUS; i++)
        if (whole & BIT(i))
            s2r_cpu_release(i);
    for (int i = 0; i < MAX_CPUS; i++)
        if (whole & BIT(i))
            s2r_cpu_done(i);
    hv_windows_s2r_mark_end();

    bool good = whole == answered;

    if (slept)
        hv_s2r_soc_cpus_back(good); /* hv_s2r_soc.h, 12 */
    if (!good) {
        s2r_cpu_stop_all();
        hv_windows_s2r_fail(
            0xf, hv_s2r_test_fail_word(HV_S2R_FAIL_FREEZE, (held & 0x3ff) | (back & 0x3ff) << 10),
            cores, back, true);
        printf("HV: s2r: freeze FAILED: wanted cpus 0x%lx, held 0x%lx, back 0x%lx, whole 0x%lx; "
               "stopped\n",
               cores, held, back, whole);
        return;
    }
    if (!frozen) {
        s2r_freeze_undone++;
        s2r_all_undone++;
        return;
    }
    s2r_freezes++;
    s2r_all_freezes++;
    if (s2r_freeze_ok)
        return;
    s2r_freeze_ok = true;
    printf("HV: s2r: cpus 0x%lx were held together and came back whole through their wake (held in "
           "%lu us, back in %lu us)\n",
           cores, (at - start) / mhz, (end - told) / mhz);
}

/*
 * A guest that is not quite idle has a core up here and there for some microseconds, and the one
 * that wakes the boot core is often still up when that waits again.  So the boot core, which has
 * nothing else to do, gives them a moment to come together.
 */
static u64 s2r_gather(u64 others)
{
    u64 until = hv_host_counter() + mrs(CNTFRQ_EL0) / 1000000 * S2R_CPU_GATHER_US;

    for (;;) {
        u64 idle = __atomic_load_n(&hv_cpus_idle_el2, __ATOMIC_ACQUIRE);

        if (!(others & ~idle) || mrs(ISR_EL1) || hv_host_counter() >= until)
            return idle;
        sysop("yield");
    }
}

/* step: the test's, or HV_S2R_TEST_NONE in a standby of the guest's. */
static void s2r_freeze_try(enum hv_s2r_test_step step, u64 proven)
{
    u64 others = s2r_freeze_others;
    u64 idle = s2r_gather(others);
    u64 now = hv_host_counter();
    struct hv_s2r_freeze_state s = {
        .others = others,
        .proven = step ? proven : proven & s2r_cpu_seen, /* the test has its own order */
        .in_guest = __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE),
        .idle = idle,
        .deadline = hv_soc_sleep_nearest_deadline(others | BIT(boot_cpu_idx)),
        .now = now,
        .freq = mrs(CNTFRQ_EL0),
        .pending = mrs(ISR_EL1) != 0,
    };

    if (step && s.deadline < ~0ULL >> 1)
        s.deadline += s.freq / 1000 * (HV_S2R_FREEZE_HEADROOM_MS - HV_S2R_TEST_HEADROOM_MS);

    enum hv_s2r_freeze_verdict verdict = hv_s2r_freeze_decide(&s);

    if (verdict != HV_S2R_FREEZE_OK) {
        s2r_freeze_not[verdict]++;
        s2r_all_not[verdict]++;
        for (int i = 0; i < MAX_CPUS && verdict == HV_S2R_FREEZE_AWAKE; i++)
            if (others & ~idle & BIT(i))
                s2r_freeze_awake[i]++;
        s2r_cpu_due = now + s.freq / 100; /* the moment may come soon */
        return;
    }

    /* With the freeze proven, only for a sleep that nothing speaks against (hv_s2r_soc.h, 4). */
    if (!step && s2r_boot && s2r_freeze_ok && !hv_s2r_soc_due(others))
        return;
    s2r_freeze(others);
}

void hv_s2r_cpu_idle(int standby, unsigned long long proven)
{
    if (!__atomic_load_n(&s2r_cpu_on, __ATOMIC_ACQUIRE))
        return;

    int me = smp_id();

    if (me != boot_cpu_idx) {
        struct s2r_cpu *c = s2r_cpus[me];

        if (c && __atomic_load_n(&c->state, __ATOMIC_ACQUIRE) == HV_S2R_CPU_REQUEST)
            s2r_cpu_cycle(c);
        return;
    }

    u64 now = hv_host_counter();

    if (!standby || now < s2r_cpu_due)
        return;

    enum hv_s2r_test_step step = hv_s2r_test_now();

    if (step == HV_S2R_TEST_REHEARSE)
        return;
    /* The test's desktop has less time to spare than a standby. */
    s2r_cpu_due = now + mrs(CNTFRQ_EL0) / (step ? 4 : 1);

    if (step ? step == HV_S2R_TEST_WHOLE
             : s2r_freeze_others && !(s2r_freeze_others & ~s2r_cpu_seen)) {
        s2r_freeze_try(step, proven);
        return;
    }

    /* Failure mode 18. */
    u64 wanted = proven & hv_s2r_cpu_wanted(hv_s2r_cpu_cores(), s2r_cpu_seen);
    u64 idle = wanted & s2r_gather(wanted) & __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE);
    int cpu = hv_s2r_cpu_next(idle, s2r_cpu_last);

    if (cpu < 0) {
        s2r_cpu_up++;
        s2r_cpu_due = now + mrs(CNTFRQ_EL0) / 100;
        return;
    }
    s2r_cpu_last = cpu;
    s2r_cpu_turn(cpu);
}

void hv_s2r_cpu_epoch_end(struct hv_s2r_report *r)
{
    r->cycled = s2r_cpu_ok_mask;
    r->cycle_stopped = s2r_cpu_armed && !__atomic_load_n(&s2r_cpu_on, __ATOMIC_RELAXED);
    r->freezes = s2r_freezes;
    if (!s2r_cpu_seen && !s2r_cpu_unanswered && !s2r_cpu_refused && !s2r_cpu_up)
        return;
    printf("HV: s2r: epoch wakes ok %u on cpus 0x%lx, no answer %u, refused %u (last reason "
           "%u), both on cpus 0x%lx, none at rest %u, still to do 0x%lx%s\n",
           s2r_cpu_ok, s2r_cpu_ok_mask, s2r_cpu_unanswered, s2r_cpu_refused, s2r_cpu_last_refusal,
           s2r_cpu_not_mask, s2r_cpu_up, (u64)hv_s2r_cpu_cores() & ~s2r_cpu_seen,
           __atomic_load_n(&s2r_cpu_on, __ATOMIC_RELAXED) ? "" : ", stopped by a failure");
    if (s2r_freeze_others)
        printf("HV: s2r: epoch freezes ok %u, undone %u; not taken: unproven %u, not in guest %u, "
               "awake %u, timer %u, interrupt %u\n",
               s2r_freezes, s2r_freeze_undone, s2r_freeze_not[HV_S2R_FREEZE_NOT_PROVEN],
               s2r_freeze_not[HV_S2R_FREEZE_NOT_GUEST], s2r_freeze_not[HV_S2R_FREEZE_AWAKE],
               s2r_freeze_not[HV_S2R_FREEZE_TIMER], s2r_freeze_not[HV_S2R_FREEZE_PENDING]);
    if (s2r_freeze_not[HV_S2R_FREEZE_AWAKE]) {
        printf("HV: s2r: epoch cores awake:");
        for (int i = 0; i < MAX_CPUS; i++)
            if (s2r_freeze_awake[i])
                printf(" cpu%d %u", i, s2r_freeze_awake[i]);
        printf("\n");
    }
    s2r_cpu_ok = s2r_cpu_unanswered = s2r_cpu_refused = s2r_cpu_up = 0;
    s2r_cpu_ok_mask = s2r_cpu_not_mask = 0;
    s2r_freezes = s2r_freeze_undone = 0;
    memset(s2r_freeze_not, 0, sizeof(s2r_freeze_not));
    memset(s2r_freeze_awake, 0, sizeof(s2r_freeze_awake));
}
