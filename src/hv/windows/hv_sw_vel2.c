/* SPDX-License-Identifier: MIT */

#include "hv_sw_vel2.h"
#include "arm_cpu_regs.h"
#include "cpu_regs.h"
#include "hv_nv2.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "string.h"
#include "utils.h"

#define SW_VEL2_PAGE_SHIFT 14U
#define SW_VEL2_PAGE_SIZE  (1ULL << SW_VEL2_PAGE_SHIFT) /* 16 KiB L0 Stage-2 granule */
#define SW_VEL2_PAGE_MASK  (SW_VEL2_PAGE_SIZE - 1ULL)

#define SW_VEL2_MAX_SHADOW_PAGES 512U  /* 8 MiB pool for sensitive L1 code pages */
#define SW_VEL2_HASH_SIZE        4096U /* open-addressed hash table (tracks up to 3072 pages) */
#define SW_VEL2_MAX_TRACKED      3072U /* 48 MiB of simultaneous L1 code */

#define SW_VEL2_HVC_INSN(imm) (0xd4000002U | (((u32)(imm)) << 5))
#define SW_VEL2_INSN_ERET     SW_VEL2_HVC_INSN(SW_VEL2_HVC_IMM_ERET)
#define SW_VEL2_INSN_SYSREG   SW_VEL2_HVC_INSN(SW_VEL2_HVC_IMM_SYSREG)
#define SW_VEL2_INSN_NV1      SW_VEL2_HVC_INSN(SW_VEL2_HVC_IMM_NV1)
#define SW_VEL2_INSN_VBAR     SW_VEL2_HVC_INSN(SW_VEL2_HVC_IMM_VBAR)

#define NV2_SPSR_EL12   sys_reg(3, 5, 4, 0, 0)
#define NV2_ELR_EL12    sys_reg(3, 5, 4, 0, 1)
#define NV2_SCTLR_EL12  sys_reg(3, 5, 1, 0, 0)
#define NV2_ESR_EL12    sys_reg(3, 5, 5, 2, 0)
#define NV2_FAR_EL12    sys_reg(3, 5, 6, 0, 0)
#define NV2_VBAR_EL12   sys_reg(3, 5, 12, 0, 0)
#define NV2_TPIDR_EL1   sys_reg(3, 0, 13, 0, 4)

struct sw_vel2_entry {
    u64 ipa_page;
    u64 orig_pa;
    u64 exec_pa;
    u16 pool_idx;
    u8 vbar_mask;    /* bit k => 2 KiB-aligned VBAR table at offset k * 0x800 */
    u8 patch_sub;    /* bit s => 4 KiB sub-page s contains rewritten instructions */
    bool has_non_e2h;
};

static DECLARE_SPINLOCK(sw_vel2_lock);
static bool sw_vel2_initialized;
static bool sw_vel2_armed;
static bool sw_vel2_nonvm_used;
static u64 sw_vel2_l1_vttbr;
static u64 sw_vel2_nonvm_vttbr;
static u64 sw_vel2_non_e2h_mask;

static u8 *sw_vel2_pool;
static u16 *sw_vel2_free_stack;
static u32 sw_vel2_free_top;
static u32 sw_vel2_tracked_count;
static struct sw_vel2_entry *sw_vel2_hash;

static u64 sw_stat_iabt;
static u64 sw_stat_dabt;
static u64 sw_stat_hvc_eret;
static u64 sw_stat_hvc_sysreg;
static u64 sw_stat_hvc_nv1;
static u64 sw_stat_hvc_vbar;
static u64 sw_stat_flushes;

extern uint64_t ram_base;

/* ---------------------------------------------------------------------- */
/* Cache & TLB helpers */

static void sw_vel2_sync_icache_range(u64 addr, u64 size)
{
    u64 p = addr & ~63ULL;
    u64 end = addr + size;
    for (; p < end; p += 64)
        __asm__ volatile("dc cvau, %0" ::"r"(p) : "memory");
    sysop("dsb ish");
    p = addr & ~63ULL;
    for (; p < end; p += 64)
        __asm__ volatile("ic ivau, %0" ::"r"(p) : "memory");
    sysop("dsb ish");
    sysop("isb");
}

static inline void sw_vel2_tlbi_vttbr(u64 target_vttbr)
{
    u64 cur = mrs(VTTBR_EL2);
    sysop("dsb ishst");
    if (cur == target_vttbr) {
        sysop("tlbi vmalls12e1is");
    } else {
        msr(VTTBR_EL2, target_vttbr);
        sysop("isb");
        sysop("tlbi vmalls12e1is");
        sysop("dsb ish");
        msr(VTTBR_EL2, cur);
    }
    sysop("dsb ish");
    sysop("isb");
}

static inline void sw_vel2_tlbi_l1_and_nonvm(bool clear_nonvm_used)
{
    sw_vel2_tlbi_vttbr(sw_vel2_l1_vttbr);
    if (sw_vel2_nonvm_vttbr && __atomic_load_n(&sw_vel2_nonvm_used, __ATOMIC_ACQUIRE)) {
        sw_vel2_tlbi_vttbr(sw_vel2_nonvm_vttbr);
        if (clear_nonvm_used)
            __atomic_store_n(&sw_vel2_nonvm_used, false, __ATOMIC_RELEASE);
    }
}

/* ---------------------------------------------------------------------- */
/* Hash table & pool helpers (caller holds sw_vel2_lock) */

static inline u32 sw_vel2_hash_idx(u64 ipa_page)
{
    u64 k = ipa_page >> SW_VEL2_PAGE_SHIFT;
    k ^= k >> 16;
    k *= 0x9e3779b97f4a7c15ULL;
    return (u32)((k >> 52) & (SW_VEL2_HASH_SIZE - 1U));
}

static struct sw_vel2_entry *sw_vel2_find_locked(u64 ipa_page)
{
    u32 idx = sw_vel2_hash_idx(ipa_page);
    for (u32 step = 0; step < SW_VEL2_HASH_SIZE; step++) {
        struct sw_vel2_entry *e = &sw_vel2_hash[(idx + step) & (SW_VEL2_HASH_SIZE - 1U)];
        if (e->ipa_page == ipa_page)
            return e;
        if (e->ipa_page == 0)
            return NULL;
    }
    return NULL;
}

static struct sw_vel2_entry *sw_vel2_insert_locked(u64 ipa_page)
{
    u32 idx = sw_vel2_hash_idx(ipa_page);
    for (u32 step = 0; step < SW_VEL2_HASH_SIZE; step++) {
        struct sw_vel2_entry *e = &sw_vel2_hash[(idx + step) & (SW_VEL2_HASH_SIZE - 1U)];
        if (e->ipa_page == ipa_page)
            return e;
        if (e->ipa_page == 0) {
            memset(e, 0, sizeof(*e));
            e->ipa_page = ipa_page;
            sw_vel2_tracked_count++;
            return e;
        }
    }
    return NULL;
}

/* Remove an entry from open-addressed hash table using backward-shift deletion. */
static void sw_vel2_delete_locked(struct sw_vel2_entry *target)
{
    u32 hole = (u32)(target - sw_vel2_hash);
    if (target->exec_pa) {
        sw_vel2_free_stack[sw_vel2_free_top++] = target->pool_idx;
        target->exec_pa = 0;
    }
    target->ipa_page = 0;
    sw_vel2_tracked_count--;

    u32 cur = (hole + 1U) & (SW_VEL2_HASH_SIZE - 1U);
    while (sw_vel2_hash[cur].ipa_page != 0) {
        u32 home = sw_vel2_hash_idx(sw_vel2_hash[cur].ipa_page);
        u32 dist_cur = (cur - home) & (SW_VEL2_HASH_SIZE - 1U);
        u32 dist_hole = (hole - home) & (SW_VEL2_HASH_SIZE - 1U);
        if (dist_hole < dist_cur) {
            sw_vel2_hash[hole] = sw_vel2_hash[cur];
            sw_vel2_hash[cur].ipa_page = 0;
            hole = cur;
        }
        cur = (cur + 1U) & (SW_VEL2_HASH_SIZE - 1U);
    }
}

static bool sw_vel2_alloc_page_locked(u64 *pa_out, u16 *idx_out)
{
    if (!sw_vel2_pool || sw_vel2_free_top == 0)
        return false;
    u16 idx = sw_vel2_free_stack[--sw_vel2_free_top];
    *idx_out = idx;
    *pa_out = (u64)(sw_vel2_pool + (size_t)idx * SW_VEL2_PAGE_SIZE);
    return true;
}

static void sw_vel2_flush_all_locked(bool restore_xn)
{
    for (u32 i = 0; i < SW_VEL2_HASH_SIZE; i++) {
        struct sw_vel2_entry *e = &sw_vel2_hash[i];
        if (!e->ipa_page)
            continue;
        if (sw_vel2_nonvm_vttbr)
            hv_pt_nonvm_set_page_ro(e->ipa_page, false, false);
        hv_pt_remap_page_attrs(e->ipa_page, e->orig_pa, true, true, !restore_xn, false);
        e->ipa_page = 0;
        e->exec_pa = 0;
    }
    sw_vel2_tracked_count = 0;
    sw_vel2_free_top = SW_VEL2_MAX_SHADOW_PAGES;
    for (u32 i = 0; i < SW_VEL2_MAX_SHADOW_PAGES; i++)
        sw_vel2_free_stack[i] = (u16)(SW_VEL2_MAX_SHADOW_PAGES - 1U - i);
    sw_stat_flushes++;
    sw_vel2_tlbi_l1_and_nonvm(true);
}

static void sw_vel2_evict_entry_locked(struct sw_vel2_entry *e, bool flush_tlb)
{
    u64 ipa = e->ipa_page;
    u64 orig = e->orig_pa;
    sw_vel2_delete_locked(e);
    if (sw_vel2_nonvm_vttbr)
        hv_pt_nonvm_set_page_ro(ipa, false, false);
    hv_pt_remap_page_attrs(ipa, orig, true, true, false, false);
    if (flush_tlb)
        sw_vel2_tlbi_l1_and_nonvm(false);
}

/* ---------------------------------------------------------------------- */
/* Instruction classifier & synthetic ESR builder */

static bool sw_vel2_is_nv1_el1_reg(u32 op1, u32 crn, u32 crm, u32 op2)
{
    if (op1 != 0)
        return false;
    switch ((crn << 7) | (crm << 3) | op2) {
        case (1 << 7) | (0 << 3) | 0:  /* SCTLR_EL1 */
        case (1 << 7) | (0 << 3) | 1:  /* ACTLR_EL1 */
        case (1 << 7) | (0 << 3) | 2:  /* CPACR_EL1 */
        case (2 << 7) | (0 << 3) | 0:  /* TTBR0_EL1 */
        case (2 << 7) | (0 << 3) | 1:  /* TTBR1_EL1 */
        case (2 << 7) | (0 << 3) | 2:  /* TCR_EL1 */
        case (4 << 7) | (0 << 3) | 0:  /* SPSR_EL1 */
        case (4 << 7) | (0 << 3) | 1:  /* ELR_EL1 */
        case (5 << 7) | (1 << 3) | 0:  /* AFSR0_EL1 */
        case (5 << 7) | (1 << 3) | 1:  /* AFSR1_EL1 */
        case (5 << 7) | (2 << 3) | 0:  /* ESR_EL1 */
        case (6 << 7) | (0 << 3) | 0:  /* FAR_EL1 */
        case (10 << 7) | (2 << 3) | 0: /* MAIR_EL1 */
        case (10 << 7) | (3 << 3) | 0: /* AMAIR_EL1 */
        case (12 << 7) | (0 << 3) | 0: /* VBAR_EL1 */
        case (13 << 7) | (0 << 3) | 1: /* CONTEXTIDR_EL1 */
        case (14 << 7) | (1 << 3) | 0: /* CNTKCTL_EL1 */
            return true;
        default:
            return false;
    }
}

/*
 * Return true if `insn` must be rewritten in L1's executable shadow page,
 * storing the replacement instruction into *out_insn.
 */
static bool sw_vel2_classify_insn(u32 insn, bool trap_nv1_el1, u32 *out_insn)
{
    /* ERET / ERETAA / ERETAB */
    if (insn == 0xd69f03e0U || insn == 0xd69f0bffU || insn == 0xd69f0fffU) {
        *out_insn = SW_VEL2_INSN_ERET;
        return true;
    }

    if ((insn & 0xffc00000U) != 0xd5000000U)
        return false;

    bool is_read = (insn & BIT(21)) != 0;
    u32 op0 = (insn >> 19) & 3U;
    u32 op1 = (insn >> 16) & 7U;
    u32 crn = (insn >> 12) & 15U;
    u32 crm = (insn >> 8) & 15U;
    u32 op2 = (insn >> 5) & 7U;
    u32 rt = insn & 31U;

    if (op0 == 1) {
        /* SYS / SYSL */
        if (op1 == 4) {
            /* EL2 / Stage-12 / IPAS2 TLBI and AT *E2* / *S12* */
            *out_insn = SW_VEL2_INSN_SYSREG;
            return true;
        }
        if (op1 == 0 && crn == 7 && (crm == 8 || crm == 9)) {
            /* AT S1E1* / S1E0* (trapped by HCR_AT under FEAT_NV2) */
            *out_insn = SW_VEL2_INSN_SYSREG;
            return true;
        }
        return false;
    }

    if (op0 != 3)
        return false;

    /* MRS Xd, CurrentEL -> MOVZ Xd, #8 (zero traps!) */
    if (is_read && op1 == 0 && crn == 4 && crm == 2 && op2 == 2) {
        *out_insn = 0xd2800100U | rt;
        return true;
    }

    /* All EL2 (op1=4, including SP_EL1 = S3_4_C4_C1_0) and EL12/EL02 (op1=5) system registers */
    if (op1 == 4 || op1 == 5) {
        *out_insn = SW_VEL2_INSN_SYSREG;
        return true;
    }

    /*
     * Apple Silicon absent-cache CCSIDR_EL1 protection without FEAT_FGT:
     * trap CCSIDR_EL1 reads and CSSELR_EL1 R/W directly into hv_nv2_handle_l1_sysreg.
     */
    if ((is_read && op1 == 1 && crn == 0 && crm == 0 && op2 == 0) ||
        (op1 == 2 && crn == 0 && crm == 0 && op2 == 0)) {
        *out_insn = SW_VEL2_INSN_SYSREG;
        return true;
    }

    /* Always track MSR VBAR_EL1 (VHE alias for VBAR_EL2) to hook Current-EL vectors */
    if (!is_read && op1 == 0 && crn == 12 && crm == 0 && op2 == 0) {
        *out_insn = SW_VEL2_INSN_NV1;
        return true;
    }

    /* While any armed CPU is still in non-VHE (E2H=0), trap NV1-redirected *_EL1 regs */
    if (trap_nv1_el1 && sw_vel2_is_nv1_el1_reg(op1, crn, crm, op2)) {
        *out_insn = SW_VEL2_INSN_NV1;
        return true;
    }

    return false;
}

static u64 sw_vel2_insn_to_msr_esr(u32 insn)
{
    u64 dir = (insn >> 21) & 1ULL;
    u64 op0 = (insn >> 19) & 3ULL;
    u64 op1 = (insn >> 16) & 7ULL;
    u64 crn = (insn >> 12) & 15ULL;
    u64 crm = (insn >> 8) & 15ULL;
    u64 op2 = (insn >> 5) & 7ULL;
    u64 rt = insn & 31ULL;

    return ((u64)ESR_EC_MSR << 26) | BIT(25) | (op0 << 20) | (op2 << 17) | (op1 << 14) |
           (crn << 10) | (rt << 5) | (crm << 1) | dir;
}

static u8 sw_vel2_patch_vbar_slots(u32 *dst, u8 vbar_mask)
{
    u8 sub = 0;
    for (u32 k = 0; k < 8; k++) {
        if (!(vbar_mask & (1U << k)))
            continue;
        u32 base_off = k * 0x800U;
        /* Patch the 8 Current-EL vector entries (+0x000..+0x380); leave Lower-EL (+0x400..+0x780) untouched. */
        for (u32 slot = 0; slot < 8; slot++) {
            u32 byte_off = base_off + slot * 0x80U;
            dst[byte_off / 4] = SW_VEL2_INSN_VBAR;
            sub |= (u8)(1U << (byte_off >> 12));
        }
    }
    return sub;
}

/* ---------------------------------------------------------------------- */
/* Lifecycle */

void hv_sw_vel2_init(void)
{
    spin_lock(&sw_vel2_lock);
    if (sw_vel2_initialized) {
        spin_unlock(&sw_vel2_lock);
        return;
    }

    sw_vel2_pool = memalign(SW_VEL2_PAGE_SIZE, (size_t)SW_VEL2_MAX_SHADOW_PAGES * SW_VEL2_PAGE_SIZE);
    sw_vel2_hash = calloc(SW_VEL2_HASH_SIZE, sizeof(*sw_vel2_hash));
    sw_vel2_free_stack = calloc(SW_VEL2_MAX_SHADOW_PAGES, sizeof(*sw_vel2_free_stack));
    if (!sw_vel2_pool || !sw_vel2_hash || !sw_vel2_free_stack)
        panic("HV SW-VEL2: failed to allocate %u KiB shadow code pool\n",
              (SW_VEL2_MAX_SHADOW_PAGES * 16U));

    sw_vel2_tracked_count = 0;
    sw_vel2_free_top = SW_VEL2_MAX_SHADOW_PAGES;
    for (u32 i = 0; i < SW_VEL2_MAX_SHADOW_PAGES; i++)
        sw_vel2_free_stack[i] = (u16)(SW_VEL2_MAX_SHADOW_PAGES - 1U - i);

    sw_vel2_non_e2h_mask = 0;
    sw_vel2_armed = false;
    sw_vel2_nonvm_used = false;
    sw_vel2_l1_vttbr = 0;
    sw_vel2_nonvm_vttbr = 0;
    sw_vel2_initialized = true;
    spin_unlock(&sw_vel2_lock);

    printf("HV SW-VEL2: initialized software Virtual-EL2 pool (%u x 16 KiB = %u KiB)\n",
           SW_VEL2_MAX_SHADOW_PAGES, (SW_VEL2_MAX_SHADOW_PAGES * 16U));
}

void hv_sw_vel2_cpu_arm(int cpu)
{
    if (cpu < 0 || cpu >= MAX_CPUS)
        return;

    spin_lock(&sw_vel2_lock);
    bool first = !sw_vel2_armed;
    bool had_non_e2h = (sw_vel2_non_e2h_mask != 0);

    sw_vel2_non_e2h_mask |= BIT(cpu); /* newly armed CPU resets with V_HCR.E2H = 0 */

    if (first) {
        sw_vel2_l1_vttbr = mrs(VTTBR_EL2);
        sw_vel2_nonvm_vttbr = hv_pt_build_nonvm_vttbr();
        sw_vel2_nonvm_used = false;
        sw_vel2_armed = true;
        hv_pt_set_ram_xn(true);
    } else if (!had_non_e2h) {
        /* A secondary CPU entered E2H=0 while all online CPUs were E2H=1: re-enable NV1 traps. */
        sw_vel2_flush_all_locked(true);
    }
    spin_unlock(&sw_vel2_lock);

    if (first)
        printf("HV SW-VEL2: armed L0 Stage-2 RAM XN=1 shadowing on CPU %d (nonvm_vttbr=0x%lx)\n",
               cpu, sw_vel2_nonvm_vttbr);
}

void hv_sw_vel2_disarm(void)
{
    spin_lock(&sw_vel2_lock);
    if (!sw_vel2_armed) {
        spin_unlock(&sw_vel2_lock);
        return;
    }
    sw_vel2_flush_all_locked(false);
    hv_pt_set_ram_xn(false);
    sw_vel2_armed = false;
    sw_vel2_nonvm_used = false;
    sw_vel2_non_e2h_mask = 0;
    spin_unlock(&sw_vel2_lock);

    printf("HV SW-VEL2: disarmed (L0 Stage-2 RAM restored to RWX)\n");
}

bool hv_sw_vel2_active(void)
{
    return __atomic_load_n(&sw_vel2_armed, __ATOMIC_ACQUIRE);
}

void hv_sw_vel2_set_cpu_e2h(int cpu, bool e2h)
{
    if (cpu < 0 || cpu >= MAX_CPUS || !__atomic_load_n(&sw_vel2_armed, __ATOMIC_ACQUIRE))
        return;

    spin_lock(&sw_vel2_lock);
    if (!sw_vel2_armed) {
        spin_unlock(&sw_vel2_lock);
        return;
    }
    bool was_non_e2h = (sw_vel2_non_e2h_mask != 0);
    if (e2h)
        sw_vel2_non_e2h_mask &= ~BIT(cpu);
    else
        sw_vel2_non_e2h_mask |= BIT(cpu);
    bool is_non_e2h = (sw_vel2_non_e2h_mask != 0);

    if (was_non_e2h != is_non_e2h) {
        sw_vel2_flush_all_locked(true);
        printf("HV SW-VEL2: global E2H transition (non_e2h_mask=0x%lx), flushed shadow cache\n",
               sw_vel2_non_e2h_mask);
    }
    spin_unlock(&sw_vel2_lock);
}

void hv_sw_vel2_enter_nonvm_child(void)
{
    if (!__atomic_load_n(&sw_vel2_armed, __ATOMIC_ACQUIRE) || !sw_vel2_nonvm_vttbr)
        return;
    __atomic_store_n(&sw_vel2_nonvm_used, true, __ATOMIC_RELEASE);
    msr(VTTBR_EL2, sw_vel2_nonvm_vttbr);
    sysop("isb");
}

void hv_sw_vel2_exit_nonvm_child(u64 l1_vttbr)
{
    if (!__atomic_load_n(&sw_vel2_armed, __ATOMIC_ACQUIRE) || !sw_vel2_nonvm_vttbr)
        return;
    msr(VTTBR_EL2, l1_vttbr);
    sysop("isb");
}

/* ---------------------------------------------------------------------- */
/* VBAR tracking */

void hv_sw_vel2_note_vbar(u64 vbar_va)
{
    if (!hv_sw_vel2_active() || !vbar_va)
        return;

    u64 par = 0;
    u64 vbar_ipa = hv_translate_el(vbar_va, true, false, 1, &par);
    if ((mrs(NV2_SCTLR_EL12) & SCTLR_M) && (par & PAR_F))
        return;

    u64 ipa_page = vbar_ipa & ~SW_VEL2_PAGE_MASK;
    u8 bit = (u8)(1U << ((vbar_ipa & SW_VEL2_PAGE_MASK) >> 11));

    spin_lock(&sw_vel2_lock);
    if (sw_vel2_armed) {
        struct sw_vel2_entry *e = sw_vel2_find_locked(ipa_page);
        if (e && !(e->vbar_mask & bit)) {
            /*
             * This 16 KiB page was already mapped RO+X or shadowed without this
             * VBAR slot hooked: evict it back to RW+XN so the very first vector
             * fetch re-shadows it with HVC #0x5633 Current-EL hooks.
             */
            sw_vel2_evict_entry_locked(e, true);
        }
    }
    spin_unlock(&sw_vel2_lock);
}

/* ---------------------------------------------------------------------- */
/* Stage-1 -> original PA lookup (never reads through shadow exec_pa!) */

static bool sw_vel2_va_to_l1_ipa(u64 va, bool is_write, u64 el, u64 *ipa_out)
{
    if (!(mrs(NV2_SCTLR_EL12) & SCTLR_M)) {
        *ipa_out = va;
        return true;
    }
    u64 par = 0;
    u64 ipa = hv_translate_el(va, true, is_write, el, &par);
    if (par & PAR_F)
        return false;
    *ipa_out = ipa;
    return true;
}

static bool sw_vel2_ipa_to_orig_pa(u64 ipa, u64 *orig_pa_out)
{
    u64 ipa_page = ipa & ~SW_VEL2_PAGE_MASK;
    u64 off = ipa & SW_VEL2_PAGE_MASK;

    spin_lock(&sw_vel2_lock);
    struct sw_vel2_entry *e = sw_vel2_find_locked(ipa_page);
    if (e) {
        *orig_pa_out = e->orig_pa | off;
        spin_unlock(&sw_vel2_lock);
        return true;
    }
    spin_unlock(&sw_vel2_lock);

    struct hv_pt_hw_info info;
    if (hv_pt_lookup_hw(ipa, &info)) {
        *orig_pa_out = info.pa;
        return true;
    }
    return false;
}

/* ---------------------------------------------------------------------- */
/* L2 Shadow S2 integration */

void hv_sw_vel2_resolve_l0_ram(u64 l1_ipa, bool is_write, struct hv_pt_hw_info *l0)
{
    if (!__atomic_load_n(&sw_vel2_armed, __ATOMIC_ACQUIRE) || !l0 || !l0->is_hw)
        return;

    u64 ipa_page = l1_ipa & ~SW_VEL2_PAGE_MASK;
    u64 off = l1_ipa & SW_VEL2_PAGE_MASK;

    spin_lock(&sw_vel2_lock);
    struct sw_vel2_entry *e = sw_vel2_find_locked(ipa_page);
    if (e) {
        l0->pa = e->orig_pa | off;
        l0->writable = true;
        if (is_write)
            sw_vel2_evict_entry_locked(e, true);
    }
    spin_unlock(&sw_vel2_lock);
}

/* ---------------------------------------------------------------------- */
/* Stage-2 Instruction Abort (lazy code scan & shadow) */

bool hv_sw_vel2_handle_iabt(struct exc_info *ctx)
{
    if (!hv_sw_vel2_active() || hv_nv2_cpu_in_child())
        return false;

    u64 esr = ctx->esr;
    u32 fsc = (u32)(esr & 0x3fU);
    if (fsc < 0x04U || fsc > 0x0fU)
        return false;

    bool is_s1ptw = (esr & BIT(7)) != 0;
    if (is_s1ptw)
        return false;

    u64 el = (ctx->spsr & 0xcULL) ? 1ULL : 0ULL;
    u64 ipa = 0;
    if (!sw_vel2_va_to_l1_ipa(ctx->far, false, el, &ipa)) {
        /* Fallback to HPFAR_EL2 only on non-permission Stage-2 faults. */
        if (fsc >= 0x0cU)
            return false;
        ipa = (((mrs(HPFAR_EL2) >> 4) & GENMASK(43, 0)) << 12) | (ctx->far & 0xfffULL);
    }

    u64 ipa_page = ipa & ~SW_VEL2_PAGE_MASK;

    /* Determine whether this fetch hits L1's active VBAR table ([vbar, vbar + 0x800)). */
    u64 vbar_va = mrs(NV2_VBAR_EL12);
    u8 want_vbar_mask = 0;
    if (vbar_va) {
        if ((ctx->far & ~0x7ffULL) == (vbar_va & ~0x7ffULL)) {
            u64 vbar_ipa = (ipa & ~0x7ffULL);
            want_vbar_mask |= (u8)(1U << ((vbar_ipa & SW_VEL2_PAGE_MASK) >> 11));
        } else {
            u64 vbar_ipa = 0;
            if (sw_vel2_va_to_l1_ipa(vbar_va, false, 1, &vbar_ipa) &&
                (vbar_ipa & ~SW_VEL2_PAGE_MASK) == ipa_page) {
                want_vbar_mask |= (u8)(1U << ((vbar_ipa & SW_VEL2_PAGE_MASK) >> 11));
            }
        }
    }

    spin_lock(&sw_vel2_lock);
    if (!sw_vel2_armed) {
        spin_unlock(&sw_vel2_lock);
        return false;
    }

    sw_stat_iabt++;

    bool trap_nv1 = (sw_vel2_non_e2h_mask != 0);
    struct sw_vel2_entry *existing = sw_vel2_find_locked(ipa_page);
    if (existing) {
        /* Check if another CPU already made this page executable with everything we need. */
        if ((existing->vbar_mask & want_vbar_mask) == want_vbar_mask &&
            (!trap_nv1 || existing->has_non_e2h)) {
            spin_unlock(&sw_vel2_lock);
            return true;
        }
        /* Need to add a newly discovered VBAR hook or non-E2H rewrites on this page. */
        want_vbar_mask |= existing->vbar_mask;
        sw_vel2_evict_entry_locked(existing, false);
    }

    struct hv_pt_hw_info info;
    if (!hv_pt_lookup_hw(ipa_page, &info) || info.pa < ram_base || info.memattr != 0xfU) {
        spin_unlock(&sw_vel2_lock);
        return false;
    }
    u64 orig_pa = info.pa & ~SW_VEL2_PAGE_MASK;

    /* Scan the 16 KiB page once for sensitive instructions. */
    const u32 *src = (const u32 *)orig_pa;
    bool sensitive = (want_vbar_mask != 0);
    if (!sensitive) {
        for (u32 i = 0; i < SW_VEL2_PAGE_SIZE / 4; i++) {
            u32 dummy;
            if (sw_vel2_classify_insn(src[i], trap_nv1, &dummy)) {
                sensitive = true;
                break;
            }
        }
    }

    /* Flush cache if table or shadow pool is full. */
    if (sw_vel2_tracked_count >= SW_VEL2_MAX_TRACKED ||
        (sensitive && sw_vel2_free_top == 0)) {
        sw_vel2_flush_all_locked(true);
    }

    struct sw_vel2_entry *e = sw_vel2_insert_locked(ipa_page);
    if (!e) {
        spin_unlock(&sw_vel2_lock);
        return false;
    }
    e->orig_pa = orig_pa;
    e->vbar_mask = want_vbar_mask;
    e->has_non_e2h = trap_nv1;

    if (!sensitive) {
        e->exec_pa = 0;
        e->patch_sub = 0;
        if (sw_vel2_nonvm_vttbr)
            hv_pt_nonvm_set_page_ro(ipa_page, true, false);
        if (hv_pt_remap_page_attrs(ipa_page, orig_pa, true, false, true, false) < 0) {
            if (sw_vel2_nonvm_vttbr)
                hv_pt_nonvm_set_page_ro(ipa_page, false, false);
            sw_vel2_delete_locked(e);
            spin_unlock(&sw_vel2_lock);
            return false;
        }
        sw_vel2_tlbi_l1_and_nonvm(false);
        spin_unlock(&sw_vel2_lock);
        return true;
    }

    u64 exec_pa = 0;
    u16 pool_idx = 0;
    if (!sw_vel2_alloc_page_locked(&exec_pa, &pool_idx)) {
        sw_vel2_delete_locked(e);
        spin_unlock(&sw_vel2_lock);
        return false;
    }

    u32 *dst = (u32 *)exec_pa;
    u8 patch_sub = 0;
    for (u32 i = 0; i < SW_VEL2_PAGE_SIZE / 4; i++) {
        u32 orig = src[i];
        u32 repl;
        if (sw_vel2_classify_insn(orig, trap_nv1, &repl)) {
            dst[i] = repl;
            patch_sub |= (u8)(1U << ((i * 4U) >> 12));
        } else {
            dst[i] = orig;
        }
    }
    if (want_vbar_mask)
        patch_sub |= sw_vel2_patch_vbar_slots(dst, want_vbar_mask);

    sw_vel2_sync_icache_range(exec_pa, SW_VEL2_PAGE_SIZE);

    e->exec_pa = exec_pa;
    e->pool_idx = pool_idx;
    e->patch_sub = patch_sub;

    /* Map shadowed code page RO+X (literal pools & S1PTW run at native speed). */
    if (sw_vel2_nonvm_vttbr)
        hv_pt_nonvm_set_page_ro(ipa_page, true, false);
    if (hv_pt_remap_page_attrs(ipa_page, exec_pa, true, false, true, false) < 0) {
        if (sw_vel2_nonvm_vttbr)
            hv_pt_nonvm_set_page_ro(ipa_page, false, false);
        sw_vel2_delete_locked(e);
        spin_unlock(&sw_vel2_lock);
        return false;
    }
    sw_vel2_tlbi_l1_and_nonvm(false);

    spin_unlock(&sw_vel2_lock);
    return true;
}

/* ---------------------------------------------------------------------- */
/* Stage-2 Data Write Abort on RO+X / shadowed L1 code page */

bool hv_sw_vel2_handle_dabt(struct exc_info *ctx, bool *advance_elr_out)
{
    if (advance_elr_out)
        *advance_elr_out = false;
    if (!hv_sw_vel2_active() || hv_nv2_cpu_in_vm())
        return false;

    bool in_nonvm = !hv_nv2_cpu_in_vel2();

    u64 esr = ctx->esr;
    u32 fsc = (u32)(esr & 0x3fU);
    if (fsc < 0x0cU || fsc > 0x0fU)
        return false;
    if (!(esr & ESR_ISS_DABORT_WnR))
        return false;

    u64 el = (ctx->spsr & 0xcULL) ? 1ULL : 0ULL;
    u64 data_ipa = 0;
    if (!sw_vel2_va_to_l1_ipa(ctx->far, true, el, &data_ipa)) {
        if (!sw_vel2_va_to_l1_ipa(ctx->far, false, el, &data_ipa))
            return false;
    }
    u64 data_page = data_ipa & ~SW_VEL2_PAGE_MASK;
    u64 data_off = data_ipa & SW_VEL2_PAGE_MASK;

    u64 pc_ipa = 0;
    bool have_pc_ipa = !in_nonvm && sw_vel2_va_to_l1_ipa(ctx->elr, false, el, &pc_ipa);
    bool same_page = have_pc_ipa && ((pc_ipa & ~SW_VEL2_PAGE_MASK) == data_page);

    spin_lock(&sw_vel2_lock);
    if (!sw_vel2_armed) {
        spin_unlock(&sw_vel2_lock);
        return false;
    }

    struct sw_vel2_entry *e = sw_vel2_find_locked(data_page);
    if (!e) {
        /* Another CPU may already have evicted this page: verify PTE. */
        if (in_nonvm) {
            if (hv_pt_nonvm_is_writable(data_page)) {
                spin_unlock(&sw_vel2_lock);
                return true;
            }
            spin_unlock(&sw_vel2_lock);
            return false;
        }
        u64 pte = 0;
        bool is_l2 = false;
        if (hv_pt_get_hw_leaf(data_page, &pte, &is_l2) && ((pte >> 6) & 3ULL) == 3ULL) {
            spin_unlock(&sw_vel2_lock);
            return true; /* retry against now-writable page */
        }
        spin_unlock(&sw_vel2_lock);
        return false;
    }

    sw_stat_dabt++;

    if (in_nonvm || !same_page) {
        /*
         * Bulk write / loader / pool reuse from another page, OR any write from
         * a non-VM EL1 child (whose VMID 255 restores this page to RWX so retry
         * completes natively without livelock even on same-page stores).
         */
        sw_vel2_evict_entry_locked(e, true);
        spin_unlock(&sw_vel2_lock);
        return true;
    }

    /*
     * Same-page store (instruction in 16 KiB page P writing to data in the
     * SAME 16 KiB page P): cannot flip P to XN=1 or retrying would livelock
     * fetching the store itself. Emulate the store directly to orig_pa and
     * mirror/re-classify any modified aligned words into exec_pa.
     */
    u64 orig_pa = e->orig_pa;
    u64 exec_pa = e->exec_pa;
    bool trap_nv1 = e->has_non_e2h;
    u8 vbar_mask = e->vbar_mask;
    u64 pc_orig_pa = orig_pa | (pc_ipa & SW_VEL2_PAGE_MASK);
    u32 insn = read32(pc_orig_pa);
    spin_unlock(&sw_vel2_lock);

    /* Cache maintenance instruction (CM=1): clean/inval directly on orig_pa/exec_pa. */
    if (esr & BIT(8)) {
        u64 line_orig = (orig_pa | data_off) & ~63ULL;
        __asm__ volatile("dc civac, %0" ::"r"(line_orig) : "memory");
        if (exec_pa) {
            u64 line_exec = (exec_pa | data_off) & ~63ULL;
            __asm__ volatile("dc civac, %0" ::"r"(line_exec) : "memory");
        }
        sysop("dsb ish");
        if (advance_elr_out)
            *advance_elr_out = true;
        return true;
    }

    u64 bytes = 0;
    if (!hv_emulate_store_pa(ctx, insn, ctx->far, orig_pa | data_off, &bytes)) {
        printf("HV SW-VEL2: unhandled same-page store insn=0x%08x elr=0x%lx far=0x%lx ipa=0x%lx\n",
               insn, ctx->elr, ctx->far, data_ipa);
        return false;
    }

    /* Keep shadow exec_pa coherent with the newly written bytes in orig_pa. */
    if (exec_pa && bytes > 0) {
        spin_lock(&sw_vel2_lock);
        struct sw_vel2_entry *e2 = sw_vel2_find_locked(data_page);
        if (e2 && e2->exec_pa == exec_pa) {
            u64 wstart = data_off & ~3ULL;
            u64 wend = ALIGN_UP(data_off + bytes, 4ULL);
            if (wend > SW_VEL2_PAGE_SIZE)
                wend = SW_VEL2_PAGE_SIZE;
            for (u64 off = wstart; off < wend; off += 4) {
                u32 word = read32(orig_pa + off);
                u32 repl = word;
                if (sw_vel2_classify_insn(word, trap_nv1, &repl)) {
                    write32(exec_pa + off, repl);
                    e2->patch_sub |= (u8)(1U << (off >> 12));
                } else {
                    write32(exec_pa + off, word);
                }
            }
            if (vbar_mask)
                sw_vel2_patch_vbar_slots((u32 *)exec_pa, vbar_mask);
            sw_vel2_sync_icache_range(exec_pa + wstart, wend - wstart);
        }
        spin_unlock(&sw_vel2_lock);
    } else if (!exec_pa && bytes > 0) {
        /* Clean RO+X page was written on same page: check if a sensitive opcode was just written! */
        u64 wstart = data_off & ~3ULL;
        u64 wend = ALIGN_UP(data_off + bytes, 4ULL);
        if (wend > SW_VEL2_PAGE_SIZE)
            wend = SW_VEL2_PAGE_SIZE;
        bool became_sensitive = false;
        for (u64 off = wstart; off < wend; off += 4) {
            u32 dummy;
            if (sw_vel2_classify_insn(read32(orig_pa + off), trap_nv1, &dummy)) {
                became_sensitive = true;
                break;
            }
        }
        if (became_sensitive) {
            spin_lock(&sw_vel2_lock);
            struct sw_vel2_entry *e2 = sw_vel2_find_locked(data_page);
            if (e2)
                sw_vel2_evict_entry_locked(e2, true);
            spin_unlock(&sw_vel2_lock);
        }
    }

    if (advance_elr_out)
        *advance_elr_out = true;
    return true;
}

/* ---------------------------------------------------------------------- */
/* Current-EL VBAR entry handler (HVC #0x5633): SPSR promotion + 1st insn */

static inline u64 sw_vel2_get_active_sp(const struct exc_info *ctx)
{
    return (ctx->spsr & 1ULL) ? ctx->sp[1] : ctx->sp[0];
}

static inline void sw_vel2_set_active_sp(struct exc_info *ctx, u64 val)
{
    if (ctx->spsr & 1ULL)
        ctx->sp[1] = val;
    else
        ctx->sp[0] = val;
}

static bool sw_vel2_guest_write64(u64 va, u64 val)
{
    u64 ipa = 0;
    if (!sw_vel2_va_to_l1_ipa(va, true, 1, &ipa))
        return false;
    u64 pa = 0;
    if (!sw_vel2_ipa_to_orig_pa(ipa, &pa))
        return false;
    write64(pa, val);
    return true;
}

static bool sw_vel2_emulate_vbar_first_insn(struct exc_info *ctx, u64 slot_va, u32 insn)
{
    /* NOP */
    if (insn == 0xd503201fU)
        return true;

    /* B imm26 / BL imm26 */
    if ((insn & 0x7c000000U) == 0x14000000U) {
        s64 imm26 = ((s32)(insn << 6)) >> 6;
        if (insn & BIT(31))
            ctx->regs[30] = slot_va + 4;
        ctx->elr = slot_va + (u64)(imm26 << 2);
        return true;
    }

    /* MSR SPSel, #imm (immediate PSTATE) */
    if ((insn & 0xfffff0ffU) == 0xd50040bfU) {
        u64 imm = (insn >> 8) & 1ULL;
        ctx->spsr = (ctx->spsr & ~1ULL) | imm;
        return true;
    }

    /* MSR DAIFSet #imm / DAIFClr #imm */
    if ((insn & 0xfffff0ffU) == 0xd50340dfU) {
        u64 imm = (insn >> 8) & 0xfULL;
        ctx->spsr |= (imm << 6);
        return true;
    }
    if ((insn & 0xfffff0ffU) == 0xd50340ffU) {
        u64 imm = (insn >> 8) & 0xfULL;
        ctx->spsr &= ~(imm << 6);
        return true;
    }

    /* MSR PAN, #imm */
    if ((insn & 0xfffff0ffU) == 0xd500409fU) {
        u64 imm = (insn >> 8) & 1ULL;
        ctx->spsr = (ctx->spsr & ~SPSR_PAN) | (imm ? SPSR_PAN : 0ULL);
        return true;
    }

    /* MSR SPSel, Xt (register form: used by Mu ArmExceptionLib!) */
    if ((insn & 0xffffffe0U) == 0xd5184200U) {
        u32 rt = insn & 31U;
        u64 val = (rt == 31U) ? 0ULL : ctx->regs[rt];
        ctx->spsr = (ctx->spsr & ~1ULL) | (val & 1ULL);
        return true;
    }

    /* ADD / SUB (immediate, 64-bit, non-flag-setting): includes SUB SP, SP, #imm */
    if ((insn & 0xbf800000U) == 0x91000000U) {
        bool is_sub = (insn & BIT(30)) != 0;
        u64 imm12 = (insn >> 10) & 0xfffULL;
        if (insn & BIT(22))
            imm12 <<= 12;
        u32 rn = (insn >> 5) & 31U;
        u32 rd = insn & 31U;
        u64 src = (rn == 31U) ? sw_vel2_get_active_sp(ctx) : ctx->regs[rn];
        u64 res = is_sub ? (src - imm12) : (src + imm12);
        if (rd == 31U)
            sw_vel2_set_active_sp(ctx, res);
        else
            ctx->regs[rd] = res;
        return true;
    }

    /* STP Xt1, Xt2, [SP/Xn, #imm7]{!} (64-bit pre-index, signed-offset, post-index) */
    if ((insn & 0xfe400000U) == 0xa8000000U) {
        u32 mode = (insn >> 23) & 3U; /* 1=post, 2=signed, 3=pre */
        if (mode >= 1 && mode <= 3) {
            s64 imm7 = (((s32)((insn >> 15) & 0x7fU)) << 25) >> 25;
            s64 off = imm7 * 8;
            u32 rt2 = (insn >> 10) & 31U;
            u32 rn = (insn >> 5) & 31U;
            u32 rt = insn & 31U;
            u64 base = (rn == 31U) ? sw_vel2_get_active_sp(ctx) : ctx->regs[rn];
            u64 addr = (mode == 1) ? base : (u64)((s64)base + off);
            u64 v1 = (rt == 31U) ? 0ULL : ctx->regs[rt];
            u64 v2 = (rt2 == 31U) ? 0ULL : ctx->regs[rt2];
            if (!sw_vel2_guest_write64(addr, v1) || !sw_vel2_guest_write64(addr + 8, v2))
                return false;
            if (mode == 1 || mode == 3) {
                u64 new_base = (u64)((s64)base + off);
                if (rn == 31U)
                    sw_vel2_set_active_sp(ctx, new_base);
                else
                    ctx->regs[rn] = new_base;
            }
            return true;
        }
    }

    /* STR Xt, [SP/Xn, #uimm12] (64-bit unsigned offset) */
    if ((insn & 0xffc00000U) == 0xf9000000U) {
        u64 off = ((u64)((insn >> 10) & 0xfffU)) * 8ULL;
        u32 rn = (insn >> 5) & 31U;
        u32 rt = insn & 31U;
        u64 base = (rn == 31U) ? sw_vel2_get_active_sp(ctx) : ctx->regs[rn];
        u64 val = (rt == 31U) ? 0ULL : ctx->regs[rt];
        return sw_vel2_guest_write64(base + off, val);
    }

    /* STR Xt, [SP/Xn, #imm9]! / [SP/Xn], #imm9 (64-bit pre/post-index) */
    if ((insn & 0xffe00400U) == 0xf8000400U) {
        s64 imm9 = (((s32)((insn >> 12) & 0x1ffU)) << 23) >> 23;
        bool pre = (insn & BIT(11)) != 0;
        u32 rn = (insn >> 5) & 31U;
        u32 rt = insn & 31U;
        u64 base = (rn == 31U) ? sw_vel2_get_active_sp(ctx) : ctx->regs[rn];
        u64 addr = pre ? (u64)((s64)base + imm9) : base;
        u64 val = (rt == 31U) ? 0ULL : ctx->regs[rt];
        if (!sw_vel2_guest_write64(addr, val))
            return false;
        u64 new_base = (u64)((s64)base + imm9);
        if (rn == 31U)
            sw_vel2_set_active_sp(ctx, new_base);
        else
            ctx->regs[rn] = new_base;
        return true;
    }

    /* MOV Xd, Xm (ORR Xd, XZR, Xm) */
    if ((insn & 0xffe0ffe0U) == 0xaa0003e0U) {
        u32 rm = (insn >> 16) & 31U;
        u32 rd = insn & 31U;
        if (rd < 31U)
            ctx->regs[rd] = (rm == 31U) ? 0ULL : ctx->regs[rm];
        return true;
    }

    /* MOVZ Xd, #imm16, LSL #(hw*16) */
    if ((insn & 0xff800000U) == 0xd2800000U) {
        u32 hw = (insn >> 21) & 3U;
        u64 imm16 = (insn >> 5) & 0xffffULL;
        u32 rd = insn & 31U;
        if (rd < 31U)
            ctx->regs[rd] = imm16 << (hw * 16U);
        return true;
    }

    /* ADR / ADRP */
    if ((insn & 0x1f000000U) == 0x10000000U) {
        bool is_adrp = (insn & BIT(31)) != 0;
        s64 immhi = (((s32)((insn >> 5) & 0x7ffffU)) << 13) >> 13;
        u64 immlo = (insn >> 29) & 3ULL;
        s64 imm = (immhi << 2) | (s64)immlo;
        u32 rd = insn & 31U;
        u64 base = is_adrp ? (slot_va & ~0xfffULL) : slot_va;
        if (rd < 31U)
            ctx->regs[rd] = base + (u64)(is_adrp ? (imm << 12) : imm);
        return true;
    }

    /* MRS / MSR at vector entry */
    if ((insn & 0xffc00000U) == 0xd5000000U && (((insn >> 19) & 3U) == 3U)) {
        u64 synth_esr = sw_vel2_insn_to_msr_esr(insn);
        u32 op1 = (insn >> 16) & 7U;
        u32 crn = (insn >> 12) & 15U;
        u32 crm = (insn >> 8) & 15U;
        u32 op2 = (insn >> 5) & 7U;
        u32 rt = insn & 31U;
        bool is_read = (insn & BIT(21)) != 0;

        if (op1 == 4 || op1 == 5)
            return hv_nv2_handle_l1_sysreg(ctx, synth_esr);
        if (sw_vel2_is_nv1_el1_reg(op1, crn, crm, op2))
            return hv_nv2_handle_l1_nv1_sysreg(ctx, synth_esr);
        if (op1 == 0 && crn == 13 && crm == 0 && op2 == 4) { /* TPIDR_EL1 */
            if (is_read) {
                if (rt < 31U)
                    ctx->regs[rt] = mrs(NV2_TPIDR_EL1);
            } else {
                msr(NV2_TPIDR_EL1, rt < 31U ? ctx->regs[rt] : 0ULL);
            }
            return true;
        }
        if (op1 == 3 && crn == 13 && crm == 0 && op2 == 2) { /* TPIDR_EL0 */
            if (is_read) {
                if (rt < 31U)
                    ctx->regs[rt] = mrs(TPIDR_EL0);
            } else {
                msr(TPIDR_EL0, rt < 31U ? ctx->regs[rt] : 0ULL);
            }
            return true;
        }
    }

    return false;
}

static bool sw_vel2_handle_vbar_hvc(struct exc_info *ctx)
{
    sw_stat_hvc_vbar++;

    /* Promote hardware EL1t/EL1h SPSR (0x4/0x5) to architectural EL2t/EL2h (0x8/0x9). */
    u64 spsr1 = mrs(NV2_SPSR_EL12);
    if (!(spsr1 & 0x10ULL) && ((spsr1 & 0xfULL) == 4ULL || (spsr1 & 0xfULL) == 5ULL)) {
        msr(NV2_SPSR_EL12, spsr1 + 4ULL);
        sysop("isb");
    }

    /* Diagnostic: log any UNDEF sync exception taken inside L1 Virtual EL2! */
    u64 slot_va = ctx->elr - 4ULL;
    if ((slot_va & 0x1ffULL) == 0ULL) {
        u64 esr1 = mrs(NV2_ESR_EL12);
        if ((esr1 >> 26) == 0ULL) {
            static u32 undef_log;
            if (undef_log++ < 16) {
                u64 elr1 = mrs(NV2_ELR_EL12);
                u64 elr1_ipa = 0, elr1_pa = 0;
                u32 bad_insn = 0;
                if (sw_vel2_va_to_l1_ipa(elr1, false, 1, &elr1_ipa) &&
                    sw_vel2_ipa_to_orig_pa(elr1_ipa, &elr1_pa))
                    bad_insn = read32(elr1_pa);
                printf("HV SW-VEL2[c%d]: L1 UNDEF sync! elr1=0x%lx insn=0x%08x esr1=0x%lx spsr1=0x%lx slot=0x%lx\n",
                       smp_id(), elr1, bad_insn, esr1, mrs(NV2_SPSR_EL12), slot_va);
            }
        }
    }

    u64 slot_ipa = 0, slot_pa = 0;
    if (!sw_vel2_va_to_l1_ipa(slot_va, false, 1, &slot_ipa) ||
        !sw_vel2_ipa_to_orig_pa(slot_ipa, &slot_pa)) {
        printf("HV SW-VEL2[c%d]: failed to resolve VBAR slot VA 0x%lx\n", smp_id(), slot_va);
        return false;
    }

    u32 orig_insn = read32(slot_pa);
    if (!sw_vel2_emulate_vbar_first_insn(ctx, slot_va, orig_insn)) {
        printf("HV SW-VEL2[c%d]: unhandled VBAR first insn 0x%08x at slot 0x%lx (spsr=0x%lx)\n",
               smp_id(), orig_insn, slot_va, ctx->spsr);
        return false;
    }
    return true;
}

/* ---------------------------------------------------------------------- */
/* HVC trap dispatcher (#0x5630..#0x5633) */

bool hv_sw_vel2_handle_hvc(struct exc_info *ctx)
{
    if (!hv_nv2_cpu_in_vel2() || !hv_sw_vel2_active())
        return false;

    u32 imm = (u32)(ctx->esr & 0xffffU);
    if (imm < SW_VEL2_HVC_IMM_ERET || imm > SW_VEL2_HVC_IMM_VBAR)
        return false;

    switch (imm) {
        case SW_VEL2_HVC_IMM_ERET:
            sw_stat_hvc_eret++;
            return hv_nv2_handle_l1_eret(ctx);

        case SW_VEL2_HVC_IMM_SYSREG:
        case SW_VEL2_HVC_IMM_NV1: {
            u64 insn_va = ctx->elr - 4ULL;
            u64 insn_ipa = 0, orig_pa = 0;
            u64 el = (ctx->spsr & 0xcULL) ? 1ULL : 0ULL;
            if (!sw_vel2_va_to_l1_ipa(insn_va, false, el, &insn_ipa) ||
                !sw_vel2_ipa_to_orig_pa(insn_ipa, &orig_pa)) {
                printf("HV SW-VEL2[c%d]: failed to fetch orig insn at VA 0x%lx\n",
                       smp_id(), insn_va);
                return false;
            }
            u32 orig_insn = read32(orig_pa);
            u64 synth_esr = sw_vel2_insn_to_msr_esr(orig_insn);
            if (imm == SW_VEL2_HVC_IMM_SYSREG) {
                sw_stat_hvc_sysreg++;
                return hv_nv2_handle_l1_sysreg(ctx, synth_esr);
            }
            sw_stat_hvc_nv1++;
            return hv_nv2_handle_l1_nv1_sysreg(ctx, synth_esr);
        }

        case SW_VEL2_HVC_IMM_VBAR:
            return sw_vel2_handle_vbar_hvc(ctx);

        default:
            return false;
    }
}

void hv_sw_vel2_stats(u64 *shadows_out, u64 *tracked_out, u64 *iabt_out, u64 *dabt_out,
                      u64 *hvc_out, u64 *flushes_out)
{
    if (shadows_out)
        *shadows_out = SW_VEL2_MAX_SHADOW_PAGES - sw_vel2_free_top;
    if (tracked_out)
        *tracked_out = sw_vel2_tracked_count;
    if (iabt_out)
        *iabt_out = sw_stat_iabt;
    if (dabt_out)
        *dabt_out = sw_stat_dabt;
    if (hvc_out)
        *hvc_out = sw_stat_hvc_eret + sw_stat_hvc_sysreg + sw_stat_hvc_nv1 + sw_stat_hvc_vbar;
    if (flushes_out)
        *flushes_out = sw_stat_flushes;
}
