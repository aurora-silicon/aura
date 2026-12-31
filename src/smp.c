/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "smp.h"
#include "adt.h"
#include "aic.h"
#include "aic_regs.h"
#include "chainload.h"
#include "cpu_regs.h"
#include "ctxr_exec.h"
#include "dockchannel_uart.h"
#ifdef GL2_PTMON
#include "gl2_ftpm_loader.h"
#endif
#include "iodev.h"
#include "malloc.h"
#include "memory.h"
#include "pcie.h"
#include "pmgr.h"
#include "soc.h"
#include "string.h"
#include "types.h"
#include "utils.h"
#include "wdt.h"
#include "xnuboot.h"

#define CPU_START_OFF_S5L8960X 0x30000
#define CPU_START_OFF_S8000    0xd4000
#define CPU_START_OFF_T8103    0x54000
#define CPU_START_OFF_T8112    0x34000
#define CPU_START_OFF_T6020    0x28000
#define CPU_START_OFF_T6031    0x88000

#define CPU_REG_CORE    GENMASK(7, 0)
#define CPU_REG_CLUSTER GENMASK(10, 8)
#define CPU_REG_DIE     GENMASK(14, 11)

#define SMP_MPIDR_MATCH_AFF01 BIT(SMP_MPIDR_MATCH_AFF01_BIT)

/*
 * State a core reads with its MMU off or uncached (start.S, the spin table, the S2R mailbox):
 * its own 16 KiB pages, mapped uncached (memory.c), in .bss and not in the file. Everything here
 * starts as zero (_start_c clears .bss) except what smp_shared_init() sets.
 */
#define SMP_SHARED __attribute__((section(".bss.smp_shared")))

#define RVBAR_LOCK BIT(0)
#define RVBAR_ADDR GENMASK(47, 12)
/*
 * A7 to M3: the address a write leaves in a running core's register. Above it, that core
 * reads back state bits (44, 48 and 52 on a running T8112 secondary), not address.
 */
#define RVBAR_ADDR_UNLOCKED GENMASK(43, 12)

struct spin_table {
    u64 mpidr;
    u64 flag;
    u64 target;
    u64 args[4];
    u64 retval;
};

void *_reset_stack SMP_SHARED;
void *_reset_stack_el1 SMP_SHARED;

#define DUMMY_STACK_SIZE 0x1000
#if defined(ESP_STAGE2) && defined(PACK_LOGS)
/* cpu_reset loads these tops directly into SP if the per-CPU lookup misses.
 * Packed images have a different layout. Do not rely on incidental padding. */
#define RESET_STACK_ALIGN ALIGNED(16)
#else
#define RESET_STACK_ALIGN
#endif
u8 dummy_stack[DUMMY_STACK_SIZE] RESET_STACK_ALIGN;     // Highest EL
u8 dummy_stack_el1[DUMMY_STACK_SIZE] RESET_STACK_ALIGN; // EL1 stack if EL3 exists

#if defined(ESP_STAGE2) && defined(PACK_LOGS)
_Static_assert(__alignof__(dummy_stack) >= 16 && sizeof(dummy_stack) % 16 == 0,
               "unaligned reset stack top");
_Static_assert(__alignof__(dummy_stack_el1) >= 16 && sizeof(dummy_stack_el1) % 16 == 0,
               "unaligned EL1 reset stack top");
#endif

#ifdef SMP_HEAP_STACKS
/*
 * Stage 1 is the boot object iBoot loads, and its raw image runs to the end of .bss (STACKBOT),
 * so every byte of .bss is part of what iBoot places. The 2.25 MiB of secondary stacks took the
 * image from the 1.5 MiB of m1n1 v1.6 to over 4 MiB. Stage 1 never hands its stacks to an OS, so
 * it takes them from the heap as m1n1 v1.6 did. The pointers are shared like smp_reset_stacks: a
 * T8152 core reads its own in cpu_reset with the MMU off.
 */
u8 *secondary_stacks[SECONDARY_STACKS] SMP_SHARED;
u8 *secondary_stacks_el3[MAX_EL3_CPUS] SMP_SHARED;

static int smp_alloc_stacks(void)
{
    for (int i = 0; i < SECONDARY_STACKS; i++) {
        if (!secondary_stacks[i])
            secondary_stacks[i] = memalign(SZ_16K, SECONDARY_STACK_SIZE);
        if (!secondary_stacks[i])
            return -1;
    }
    for (int i = 0; has_el3() && i < MAX_EL3_CPUS; i++) {
        if (!secondary_stacks_el3[i])
            secondary_stacks_el3[i] = memalign(SZ_16K, SECONDARY_STACK_SIZE);
        if (!secondary_stacks_el3[i])
            return -1;
    }
    return 0;
}
#else
/* Not cleared at the start, see .bss.secondary_stacks in the linker scripts */
#define STACK_BSS __attribute__((section(".bss.secondary_stacks")))
u8 secondary_stacks[SECONDARY_STACKS][SECONDARY_STACK_SIZE] STACK_BSS ALIGNED(0x4000);
u8 secondary_stacks_el3[MAX_EL3_CPUS][SECONDARY_STACK_SIZE] STACK_BSS ALIGNED(0x4000);

static int smp_alloc_stacks(void)
{
    return 0;
}
#endif

static bool wfe_mode SMP_SHARED;

static int target_cpu SMP_SHARED;
static int cpu_nodes[MAX_CPUS];
static struct spin_table spin_table_image[MAX_CPUS] SMP_SHARED;
/* T8142 moves it out of the boot object (smp_t8142_block_init) */
static struct spin_table *spin_table SMP_SHARED;

struct cpu_info {
    bool valid;
    u8 die;
    u8 cluster;
    u8 core;
    u32 reg;
    u64 impl_reg;
    u32 start_mask;
};

static bool smp_initialized = false;
static u64 cpu_start_base;
static struct cpu_info cpu_info[MAX_CPUS];

static struct {
    bool pending;
    bool deep_sleep;
    u64 flag;
} cpu_stop_state[MAX_CPUS];

u64 smp_started_mask;
u64 smp_start_fail_mask;

static int t8152_cpu_index(u64 mpidr)
{
    u32 core = mpidr & 0xff;
    u32 cluster = (mpidr >> 8) & 0xff;

    if (cluster > 1 || core >= 6)
        return -1;
    return cluster * 6 + core;
}

int smp_secondary_prepare(void)
{
    int cpu = t8152_cpu_index(mrs(MPIDR_EL1));

    if (cpu < 0 || !in_el2())
        return -1;
    msr(TPIDR_EL2, cpu);
    return cpu;
}

// Used from start.S to find the correct stack after the first entry
struct smp_reset_stack {
    u64 mpidr;
    u64 stack;
};

struct smp_reset_stack smp_reset_stacks[MAX_CPUS] SMP_SHARED;

extern u8 _vectors_start[0];

/*
 * macOS 27.0 iBoot locks CTRR_D over the whole boot object for the T8142 secondaries: they may
 * run aura's code there, but every store of theirs into it faults, with the MMU on or off. Their
 * stacks and the spin table live in one heap block above it instead, uncached like
 * the SMP_SHARED pages, and kboot keeps that block from the OS (smp_secondary_block()).
 */
static u8 *t8142_block SMP_SHARED;
static size_t t8142_block_size;

/*
 * A CPU's secondary stack is its place among the CPUs present, in cpu-id order, not its cpu-id:
 * T6050 Ultra numbers its 30 CPUs 0 to 34 (18 per die), and a stack per cpu-id would add 2 MiB
 * to every image's .bss. Shared like smp_reset_stacks: a secondary reads its own with the MMU off.
 */
static u8 stack_slot[MAX_CPUS] SMP_SHARED;

static u8 *cpu_stack(int index)
{
    return secondary_stacks[stack_slot[index]];
}

/* In cpu-id order. Not for T8152: smp_init_t8152() sets the slots its cpu_reset assumes. */
static void smp_assign_stacks(void)
{
    int slot = 0;

    for (int i = 0; i < MAX_CPUS; i++) {
        if (!cpu_nodes[i])
            continue;
        if (slot == SECONDARY_STACKS) {
            printf("cpu-id %d has no stack: more than %d CPUs\n", i, SECONDARY_STACKS);
            cpu_nodes[i] = 0;
            continue;
        }
        stack_slot[i] = slot++;
    }
}

static u64 secondary_stack_top(int index)
{
    if (t8142_block)
        return (u64)t8142_block + (u64)(index + 1) * SECONDARY_STACK_SIZE;
    return (u64)cpu_stack(index) + SECONDARY_STACK_SIZE;
}

u8 *smp_secondary_stack(int index)
{
    return (u8 *)(secondary_stack_top(index) - SECONDARY_STACK_SIZE);
}

bool smp_secondary_block(u64 *base, u64 *size)
{
    if (!t8142_block)
        return false;
    *base = (u64)t8142_block;
    *size = t8142_block_size;
    return true;
}

static int smp_t8142_block_init(int cpus)
{
    size_t stacks = (size_t)cpus * SECONDARY_STACK_SIZE;
    size_t size = ALIGN_UP(stacks + sizeof(spin_table_image), SZ_16K);
    u8 *block = memalign(SZ_16K, size);

    if (!block)
        return -1;
    memset(block, 0, size);
    memcpy(block + stacks, spin_table_image, sizeof(spin_table_image));
    dc_civac_range(block, size);
    mmu_map_uncached((u64)block, size);
    t8142_block_size = size;
    t8142_block = block;
    spin_table = (struct spin_table *)(block + stacks);
    sysop("dsb sy");
    printf("SMP: T8142 secondary stacks and spin table at [%p, %p)\n", block, block + size);
    return 0;
}

extern u8 _stack_bot[0];
extern char _stack_top[], _data_start[], _bss_end[];
int boot_cpu_idx SMP_SHARED;
u64 boot_cpu_mpidr SMP_SHARED;
static u64 installed_relay SMP_SHARED;

/*
 * The SMP_SHARED values that do not start as zero. _start_c calls this right after it clears
 * .bss, before anything reads them: no boot CPU yet, the spin table in this image (T8142 moves it
 * later), and no reset stack entry (an MPIDR of zero is a real core's, ~0 is none).
 */
void smp_shared_init(void)
{
    boot_cpu_idx = -1;
    spin_table = spin_table_image;
    for (int i = 0; i < MAX_CPUS; i++)
        smp_reset_stacks[i].mpidr = ~0ULL;
}

/* Absolute reset-vector relay: ldr x16, 1f; br x16; 1: .quad target */
#define SMP_VENEER_LDR 0x58000050u
#define SMP_VENEER_BR  0xd61f0200u

static bool smp_veneer_matches(u64 locked, u64 target)
{
    return read64(locked + 8) == target && read32(locked + 4) == SMP_VENEER_BR &&
           read32(locked) == SMP_VENEER_LDR;
}

/* Write the absolute relay over the 16 bytes at a locked RVBAR and read it back. */
static int smp_write_veneer(u64 locked, u64 target)
{
    u64 page = ALIGN_DOWN(locked, get_page_size());
    if (mmu_active())
        mmu_add_mapping(page, page, get_page_size(), MAIR_IDX_NORMAL, PERM_RW);
    write64(locked + 8, target);
    write32(locked + 4, SMP_VENEER_BR);
    write32(locked, SMP_VENEER_LDR);
    dc_cvac_range((void *)locked, 16);
    sysop("dsb sy");
    ic_ivau_range((void *)locked, 16);
    sysop("dsb sy");
    sysop("isb");
    if (mmu_active())
        mmu_add_mapping(page, page, get_page_size(), MAIR_IDX_NORMAL, PERM_RX);
    if (!smp_veneer_matches(locked, target)) {
        printf("SMP: RVBAR veneer read-back failed at 0x%lx\n", locked);
        return -1;
    }
    installed_relay = locked;
    printf("SMP: installed RVBAR veneer at 0x%lx -> 0x%lx\n", locked, target);
    return 0;
}

static bool smp_old_vector_owned(u64 locked)
{
    u64 ro_start, ro_end;
    u64 inherited_top = cur_boot_args.top_of_kernel_data;
    u64 image_start = (u64)_base;
    u64 image_end = (u64)_end;
    int ro_status = memory_fw_ro_range(&ro_start, &ro_end);

    /* With no firmware RO range known, the inherited top alone bounds the search. */
    if (!ro_status)
        ro_start = UINT64_MAX;
    if (ro_status < 0 || !cur_boot_args.mem_size ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size ||
        locked < cur_boot_args.phys_base ||
        locked >= cur_boot_args.phys_base + cur_boot_args.mem_size || locked >= ro_start ||
        locked >= inherited_top || (locked >= image_start && locked < image_end))
        return false;

    /*
     * A retired aura image has the same four vector slot tags, followed by either the
     * immutable load header at CHAINLOAD_HDR_OFFSET (a stage that ran overwrote its own
     * _stack_bot STACKBOT marker with its first stack frame) or, for older images without
     * a load header, a bare STACKBOT tail.
     */
    u64 limit = min(ro_start, inherited_top);
    limit = min(limit, locked + min((u64)16 * SZ_1M, UINT64_MAX - locked));
    if (image_start > locked)
        limit = min(limit, image_start);
    if (limit - locked < 0x200 + sizeof("STACKBOT") - 1)
        return false;
    for (u64 off = 0; off <= 0x180; off += 0x80) {
        if (read32(locked + off) != read32((u64)_vectors_start + off))
            return false;
    }
    if (limit - locked >= CHAINLOAD_HDR_OFFSET + CHAINLOAD_HDR_SIZE &&
        read64(locked + CHAINLOAD_HDR_OFFSET) == CHAINLOAD_HDR_MAGIC &&
        read32(locked + CHAINLOAD_HDR_OFFSET + 8) == CHAINLOAD_HDR_VERSION)
        return true;
    for (u64 p = locked + 0x200; p <= limit - (sizeof("STACKBOT") - 1); p += 8) {
        if (!memcmp((const void *)p, "STACKBOT", sizeof("STACKBOT") - 1))
            return true;
    }
    return false;
}

extern u64 relocated_from;

/* Where a core whose RVBAR is locked to the pre-move base enters (start.S) */
static u64 old_vectors_start(void)
{
    return relocated_from ? relocated_from + ((u64)_vectors_start - (u64)_base) : 0;
}

#if defined(CHAINLOADING) && !defined(ESP_STAGE2)
/* A Stage 1 runs where iBoot loaded it: its cores reset into it or its boot object's header. */
#define smp_forward_rvbar(locked, target) (-1)
#else
/*
 * A stage 1 that is not aura can place this image far above the base iBoot locked the cores'
 * RVBAR to, its own: the table there is not a retired aura image, and this image can be out of a
 * branch's reach. That stage has handed over and nothing else runs from its base, so forward it
 * with the absolute veneer, once, where only that stage can be: RAM below this image and below
 * the inherited top, outside the firmware RO range and outside an armed CTRR range (a store
 * there faults), at EL2. Every later core finds the veneer and writes nothing.
 */
static int smp_forward_rvbar(u64 locked, u64 target)
{
    u64 ram = cur_boot_args.phys_base, ram_size = cur_boot_args.mem_size;
    u64 ro_start = UINT64_MAX, ro_end, start, end;

    if (installed_relay)
        return installed_relay == locked && smp_veneer_matches(locked, target) ? 0 : -1;
    int ro_status = memory_fw_ro_range(&ro_start, &ro_end);
    if (!in_el2() || ro_status < 0 || !ram_size || ram > UINT64_MAX - ram_size || locked < ram ||
        locked >= ram + ram_size || locked >= cur_boot_args.top_of_kernel_data ||
        locked >= (u64)_base || (ro_status > 0 && locked + 16 > ro_start)) {
        printf("SMP: RVBAR 0x%lx is not an earlier stage's base below this image\n", locked);
        return -1;
    }
    if ((ctxr_range(CTRR_RANGE_C, &start, &end) && locked < end && locked + 16 > start) ||
        (ctxr_range(CTRR_RANGE_D, &start, &end) && locked < end && locked + 16 > start)) {
        printf("SMP: RVBAR 0x%lx is in an armed CTRR range\n", locked);
        return -1;
    }
    printf("SMP: RVBAR 0x%lx: forwarding an earlier stage's base\n", locked);
    return smp_write_veneer(locked, target);
}
#endif

/* AArch64 B has a signed 26-bit displacement in units of four bytes. */
static bool smp_rvbar_branch(int64_t distance, u32 *branch)
{
    if ((distance & 3) || distance < -0x8000000 || distance > 0x7fffffc)
        return false;
    *branch = 0x14000000 | ((distance / 4) & 0x03ffffff);
    return true;
}

static int smp_relay_locked_rvbar(u64 locked, bool allow_unverified_forward)
{
    u64 target = (u64)_vectors_start;

    if (installed_relay && installed_relay != locked)
        return -1;

    /*
     * iBoot locked RVBAR somewhere else. Forward it with a branch when it is the boot object's
     * Mach-O header (an iBoot that does not take the vector from the object's kcev locks the
     * load base), or the vector table of an earlier aura image.
     */
    int64_t distance = (int64_t)target - (int64_t)locked;
    u32 branch;
    if (!smp_rvbar_branch(distance, &branch)) {
        if (!allow_unverified_forward && !smp_old_vector_owned(locked))
            return -1;
        return smp_forward_rvbar(locked, target);
    }

    /* The boot object's header starts with MH_MAGIC_64, 64K below the raw image. */
    bool header = allow_unverified_forward && distance == 0x10000;
    /* An earlier stage at this base may have forwarded the header already. */
    if (installed_relay == locked || (header && read32(locked) == branch))
        return read32(locked) == branch ? 0 : smp_forward_rvbar(locked, target);
    if (!(header && read32(locked) == 0xfeedfacf) && !smp_old_vector_owned(locked)) {
        printf("SMP: RVBAR 0x%lx is neither the boot object header nor a retired image vector\n",
               locked);
        /* At the header's place iBoot loaded this image itself: no earlier stage ran there. */
        return (header || !allow_unverified_forward) ? -1 : smp_forward_rvbar(locked, target);
    }
    u64 page = ALIGN_DOWN(locked, get_page_size());
    if (mmu_active())
        mmu_add_mapping(page, page, get_page_size(), MAIR_IDX_NORMAL, PERM_RW);
    write32(locked, branch);
    dc_cvac_range((void *)locked, sizeof(branch));
    sysop("dsb sy");
    ic_ivau_range((void *)locked, sizeof(branch));
    sysop("dsb sy");
    sysop("isb");
    if (mmu_active())
        mmu_add_mapping(page, page, get_page_size(), MAIR_IDX_NORMAL, PERM_RX);

    if (read32(locked) != branch) {
        printf("SMP: RVBAR relay read-back failed at 0x%lx\n", locked);
        return -1;
    }
    installed_relay = locked;
    printf("SMP: installed RVBAR relay at 0x%lx -> 0x%lx (0x%x)\n", locked, target, branch);
    return 0;
}

static int smp_prepare_rvbar(const struct cpu_info *cpu)
{
    u64 rvbar = read64(cpu->impl_reg);
    u64 locked = rvbar & RVBAR_ADDR;
    u64 target = (u64)_vectors_start;

    /* A7 to M3: RVBAR is not locked, and smp_start_cpu() sets it. */
    if (locked == target || cpu_features->apple_sysregs_unlocked)
        return 0;
    /* A stage that moved above the chainloaded image keeps entry at its old base. */
    if (relocated_from && locked == old_vectors_start())
        return 0;
    if (!(rvbar & RVBAR_LOCK)) {
        printf("SMP: RVBAR 0x%lx differs from vector 0x%lx; refusing start\n", locked, target);
        return -1;
    }

    return smp_relay_locked_rvbar(locked, true);
}

/* T8152 does not expose T8140's CTRR aperture. Admit only an earlier
 * Aura image in inherited RAM, below the active image and its heap. */
static bool smp_old_vector_owned_t8152(u64 locked)
{
    u64 low = cur_boot_args.phys_base, size = cur_boot_args.mem_size;
    u64 top = cur_boot_args.top_of_kernel_data;
    /*
     * Some T8152 Mach-O boot objects (e.g. J804) are loaded above top_of_kernel_data, so the
     * vector iBoot locked RVBAR to lies there; bound it by this image instead while keeping the
     * vector and image marker checks below.
     */
    if (locked >= top && locked < (u64)_base && (u64)_base <= low + size)
        top = (u64)_base;
    if (!size || low > UINT64_MAX - size || top > low + size || locked < low || locked >= top ||
        locked >= (u64)_base)
        return false;
    u64 limit = min(top, (u64)_base);
    limit = min(limit, locked + min((u64)16 * SZ_1M, UINT64_MAX - locked));
    if (limit - locked < 0x200 + sizeof("STACKBOT") - 1)
        return false;
    for (u64 off = 0; off <= 0x180; off += 0x80) {
        if (read32(locked + off) != read32((u64)_vectors_start + off) &&
            !(off == 0 && read32(locked) == SMP_VENEER_LDR && read32(locked + 4) == SMP_VENEER_BR))
            return false;
    }
    if (limit - locked >= CHAINLOAD_HDR_OFFSET + CHAINLOAD_HDR_SIZE &&
        read64(locked + CHAINLOAD_HDR_OFFSET) == CHAINLOAD_HDR_MAGIC &&
        read32(locked + CHAINLOAD_HDR_OFFSET + 8) == CHAINLOAD_HDR_VERSION)
        return true;
    for (u64 p = locked + 0x200; p <= limit - (sizeof("STACKBOT") - 1); p += 8)
        if (!memcmp((const void *)p, "STACKBOT", sizeof("STACKBOT") - 1))
            return true;
    return false;
}

static int smp_prepare_rvbar_t8152(const struct cpu_info *cpu)
{
    u64 rvbar = read64(cpu->impl_reg);
    u64 locked = rvbar & RVBAR_ADDR;
    u64 target = (u64)_vectors_start;
    if (chip_id != T8152 || !(rvbar & RVBAR_LOCK))
        return -1;
    if (locked == target)
        return 0;
    if (installed_relay == locked)
        return read64(locked + 8) == target && read32(locked) == SMP_VENEER_LDR &&
                       read32(locked + 4) == SMP_VENEER_BR
                   ? 0
                   : -1;
    if (!smp_old_vector_owned_t8152(locked)) {
        printf("SMP: RVBAR 0x%lx is not a verified earlier image vector\n", locked);
        return -1;
    }
    return smp_write_veneer(locked, target);
}

/* The locked reset vector rewritten to reach this image, or 0. */
u64 smp_rvbar_relay(void)
{
    return installed_relay;
}

/* Whether a core whose RVBAR iBoot locked at @locked resets into this image. */
static bool smp_rvbar_reaches_here(u64 locked)
{
    u64 target = (u64)_vectors_start;
    int64_t distance = (int64_t)target - (int64_t)locked;

    if (locked == target || locked == installed_relay)
        return true;
    if (relocated_from && locked == old_vectors_start())
        return true;
    /* A branch here an earlier stage left, or smp_prepare_rvbar() accepted. */
    u32 branch;
    return smp_rvbar_branch(distance, &branch) && read32(locked) == branch;
}

/*
 * A7 to M3: nothing locks RVBAR, and smp_start_cpu() already pointed each secondary's here.
 * Point the boot core's here too, so that a reset after a system sleep comes back through
 * this image on every core, as it does where iBoot locked RVBAR. Whether the value outlives
 * a SoC sleep is the SoC's own matter: the OS only sleeps where that was tested.
 */
static char smp_s2r_why_buf[96];

/* Why the last smp_resets_return_here() said no, for the OS's device tree. */
const char *smp_s2r_why(void)
{
    return smp_s2r_why_buf[0] ? smp_s2r_why_buf : "RVBAR does not return here";
}

static bool smp_point_rvbar_here(void)
{
    u64 target = (u64)_vectors_start;

    if (target & ~RVBAR_ADDR_UNLOCKED) {
        snprintf(smp_s2r_why_buf, sizeof(smp_s2r_why_buf),
                 "vectors at 0x%lx are outside RVBAR's address field", target);
        printf("SMP: %s\n", smp_s2r_why_buf);
        return false;
    }

    for (int i = 0; i < MAX_CPUS; i++) {
        const struct cpu_info *cpu = &cpu_info[i];

        if (!cpu->valid)
            continue;
        if (i != boot_cpu_idx && !smp_is_alive(i))
            continue;
        u64 rvbar = read64(cpu->impl_reg);
        /*
         * A core's own lock bit is set even where iBoot leaves the rest unlocked (a running
         * boot core, as smp_start_secondaries() already allows). A store to a locked RVBAR
         * takes an SError (T8122), so never write one: accept it if it already resets into this
         * image, or (in builds that reserve smp_rvbar_relay() for the OS) install a reset-vector
         * relay over a verified retired aura image at the locked base.
         */
        if (rvbar & RVBAR_LOCK) {
            u64 locked = rvbar & RVBAR_ADDR_UNLOCKED;
            if (smp_rvbar_reaches_here(locked))
                continue;
#if !defined(CHAINLOADING) || defined(ESP_STAGE2)
            if (!smp_relay_locked_rvbar(locked, false))
                continue;
#endif
            snprintf(smp_s2r_why_buf, sizeof(smp_s2r_why_buf), "CPU %d RVBAR is locked at 0x%lx", i,
                     locked);
            printf("SMP: %s\n", smp_s2r_why_buf);
            return false;
        }
        if ((rvbar & RVBAR_ADDR_UNLOCKED) != target)
            write64(cpu->impl_reg, target);
        rvbar = read64(cpu->impl_reg);
        if ((rvbar & RVBAR_ADDR_UNLOCKED) != target) {
            snprintf(smp_s2r_why_buf, sizeof(smp_s2r_why_buf),
                     "CPU %d RVBAR reads 0x%lx after writing 0x%lx", i, rvbar, target);
            printf("SMP: %s\n", smp_s2r_why_buf);
            return false;
        }
    }
    return true;
}

/*
 * Whether a reset brings the cores back into this image. From M4 on (A18 Pro too), iBoot locks
 * every core's RVBAR to the same address, the boot core's too, and smp_prepare_rvbar() checked a
 * running secondary's before starting it. An OS started on the boot core alone suspends with that
 * core only, so it gets the same check and relay. On A7 to M3 RVBAR isn't locked: the OS can point
 * it anywhere, so it is pointed here.
 */
bool smp_resets_return_here(void)
{
    if (boot_cpu_idx < 0)
        return false;
    if (cpu_features->apple_sysregs_unlocked)
        return smp_point_rvbar_here();
    int i;
    for (i = 0; i < MAX_CPUS; i++)
        if (i != boot_cpu_idx && cpu_info[i].valid && smp_is_alive(i))
            break;
    /* With no secondary running, the boot core's own RVBAR, through the relay it would get. */
    const struct cpu_info *cpu = &cpu_info[i < MAX_CPUS ? i : boot_cpu_idx];
    if (i == MAX_CPUS &&
        (!cpu->valid || chip_id == T8142 || chip_id == T8152 || smp_prepare_rvbar(cpu)))
        return false;
    u64 rvbar = read64(cpu->impl_reg);
    return (rvbar & RVBAR_LOCK) && smp_rvbar_reaches_here(rvbar & RVBAR_ADDR);
}

/* Test only the locks. A bad locked entry must not qualify for the seal path. */
bool smp_all_rvbars_locked(void)
{
    if (!smp_initialized || boot_cpu_idx < 0)
        return false;

    int found = 0;
    for (int i = 0; i < MAX_CPUS; i++) {
        const struct cpu_info *cpu = &cpu_info[i];
        if (!cpu->valid)
            continue;
        if (!(read64(cpu->impl_reg) & RVBAR_LOCK))
            return false;
        found++;
    }
    return found > 0;
}

#ifdef GL2_PTMON
/*
 * The loader runs at EL2. RAM can contain unmapped carveouts and a stack guard.
 * RVBAR is 4 KiB aligned, so even the 16-byte veneer fits in one translation.
 */
static bool smp_rvbar_readable(u64 addr)
{
    u64 saved = mrs(PAR_EL1);
    asm volatile("at s1e2r, %0\n\tisb" : : "r"(addr) : "memory");
    u64 par = mrs(PAR_EL1);
    msr(PAR_EL1, saved);
    return (par & (PAR_F | PAR_PA)) == addr;
}

/* Recheck the actual bytes even at installed_relay and the pre-relocation vectors. */
bool smp_verify_locked_reset_entries(u64 ram_base, u64 ram_size)
{
    u64 field = cpu_features->apple_sysregs_unlocked ? RVBAR_ADDR_UNLOCKED : RVBAR_ADDR;
    u64 target = (u64)_vectors_start;

    for (int i = 0; i < MAX_CPUS; i++) {
        if (!cpu_info[i].valid)
            continue;
        u64 rvbar = read64(cpu_info[i].impl_reg);
        u64 addr = rvbar & field;
        const char *why = "does not reach this image";

        if (!(rvbar & RVBAR_LOCK)) {
            why = "is unlocked";
        } else if (ram_size < 16 || ram_size > UINT64_MAX - ram_base || addr < ram_base ||
                   addr - ram_base > ram_size - 16) {
            why = "is outside RAM";
        } else if (addr == target && addr >= (u64)_base && addr < (u64)_end) {
            continue;
        } else if (!smp_rvbar_readable(addr)) {
            why = "is unmapped";
        } else {
            u32 first = read32(addr), branch;
            if (smp_rvbar_branch((int64_t)target - (int64_t)addr, &branch) && first == branch)
                continue;
            if (first == SMP_VENEER_LDR && smp_veneer_matches(addr, target))
                continue;
        }
        printf("GL2-PTMon: CPU %d RVBAR 0x%lx %s; using fTPM-only monitor\n", i, addr, why);
        return false;
    }
    return true;
}
#endif

/*
 * Where earlier boot stages leave a core's RVBAR unlocked, a monitor can stand in for the lock
 * by keeping the OS from mapping the register writable. That only helps if every core already
 * resets into this image: each valid core must be running (so its register can be read and was
 * pointed here), and smp_resets_return_here() must accept or repoint them all.
 */
bool smp_reset_vectors_sealable(void)
{
    if (!smp_initialized || boot_cpu_idx < 0)
        return false;

    int found = 0;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!cpu_info[i].valid)
            continue;
        if (i != boot_cpu_idx && !smp_is_alive(i))
            return false;
        found++;
    }
    if (!found || !smp_resets_return_here())
        return false;
    /* smp_resets_return_here() can stop at one core. A seal has to hold for each. */
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!cpu_info[i].valid)
            continue;
        u64 rvbar = read64(cpu_info[i].impl_reg);
        u64 addr = rvbar & RVBAR_ADDR_UNLOCKED;
        if (rvbar & RVBAR_LOCK ? !smp_rvbar_reaches_here(addr) : addr != (u64)_vectors_start)
            return false;
    }
    return true;
}

/*
 * Each valid core's RVBAR address and the value it holds now, limited to @mask (the lock bit
 * and the vector address). Returns the count, or -1 if there are more than @max.
 */
int smp_reset_vector_regs(u64 *regs, u64 *vals, u64 *mask, int max)
{
    int n = 0;

    *mask = RVBAR_ADDR | RVBAR_LOCK;
    for (int i = 0; i < MAX_CPUS; i++) {
        const struct cpu_info *cpu = &cpu_info[i];
        if (!cpu->valid)
            continue;
        if (n >= max)
            return -1;
        regs[n] = cpu->impl_reg;
        vals[n++] = read64(cpu->impl_reg) & *mask;
    }
    return n;
}

/*
 * The addresses outside this image that a core with a locked RVBAR enters at: a relay this image
 * or an earlier stage wrote, or the vector table at the base this image moved from. Whoever can
 * write the code there decides where a reset goes, so a monitor has to own those pages. Distinct
 * addresses, up to @max. Returns the count, or -1 if there are more.
 */
int smp_locked_reset_entries(u64 *addrs, int max)
{
    u64 field = cpu_features->apple_sysregs_unlocked ? RVBAR_ADDR_UNLOCKED : RVBAR_ADDR;
    int n = 0;

    for (int i = 0; i < MAX_CPUS; i++) {
        const struct cpu_info *cpu = &cpu_info[i];
        if (!cpu->valid)
            continue;
        u64 rvbar = read64(cpu->impl_reg);
        u64 addr = rvbar & field;
        if (!(rvbar & RVBAR_LOCK) || (addr >= (u64)_base && addr < (u64)_end))
            continue;
        int j;
        for (j = 0; j < n; j++)
            if (addrs[j] == addr)
                break;
        if (j < n)
            continue;
        if (n >= max)
            return -1;
        addrs[n++] = addr;
    }
    return n;
}

/*
 * An OS at EL2 powers cores off and suspends itself, and the locked RVBAR brings every
 * core back here. A secondary needs only its spin table entry, which still holds the
 * OS's release target. The boot core takes resume_pa. Linux reads this layout in
 * drivers/soc/apple/t8140-sleep.c.
 */
#define AURA_S2R_MAGIC 0x3152325341525541ULL /* "AURAS2R1" */

struct aura_s2r_mailbox {
    u64 magic;      /* aura, before the OS starts */
    u64 boot_mpidr; /* aura: the only core that may take resume_pa */
    u64 resume_pa;  /* OS, cleaned to PoC before it sleeps; aura clears it */
    u64 resumes;    /* aura: resume_pa taken this many times */
};

static struct aura_s2r_mailbox s2r_mailbox SMP_SHARED ALIGNED(64);

/* Returns the mailbox's physical address: aura's mapping is the identity. */
u64 smp_s2r_publish(void)
{
    s2r_mailbox.magic = AURA_S2R_MAGIC;
    s2r_mailbox.boot_mpidr = mrs(MPIDR_EL1) & 0xFFFFFF;
    s2r_mailbox.resume_pa = 0;
    s2r_mailbox.resumes = 0;
    dc_cvac_range(&s2r_mailbox, sizeof(s2r_mailbox));
    dc_cvac_range((void *)_base, _rodata_end - (char *)_base);
    dc_cvac_range((void *)_data_start, _bss_end - _data_start);
    sysop("dsb sy");
    return (u64)&s2r_mailbox;
}

/* Once it is, the OS owns the UART and the display: reset paths must not print. */
bool smp_s2r_published(void)
{
    return s2r_mailbox.magic == AURA_S2R_MAGIC;
}

/* The bring-up below takes well under a second at boot; Linux's default watchdog period. */
#define S2R_PCIE_WDT_SECONDS 30

/*
 * Where the PCIe complex's setup is this image's alone (pcie_needs_sleep_reinit()), the sleep
 * took it: set it up again before the OS runs. Nobody drains the console now and a full FIFO
 * holds the core, so the console goes first. The step runs only under a watchdog: the OS's, if
 * it left one armed (Linux's T8103 sleep does, from its commit to the wake), or one borrowed for
 * the step and put back after. Without either, or if the complex doesn't come back, the SoC is
 * in no state the OS knows: reboot rather than resume into it.
 */
static void smp_s2r_pcie_reinit(void)
{
    struct wdt_guard guard;

    if (!pcie_needs_sleep_reinit())
        return;

    for (iodev_id_t id = 0; id < IODEV_NUM; id++)
        iodev_set_usage(id, iodev_get_usage(id) & ~USAGE_CONSOLE);

    if (wdt_s2r_guard_enter(&guard, S2R_PCIE_WDT_SECONDS))
        reboot();
    int ret = 0;
    if (chip_id == T6020 || chip_id == T6021) {
        /*
         * After SLP_S2R, power-gate /arm-io/apcie domains in reverse ADT order before
         * pcie_reinit_after_sleep() brings them back up cleanly. Skip /arm-io/ans here:
         * Linux's nvme-apple driver handles ANS2 reset and cold start on resume.
         */
        pmgr_adt_power_off_reverse("/arm-io/apcie");
        udelay(2000);
    } else {
        ret = pmgr_adt_power_enable("/arm-io/ans");
    }
    if (!ret)
        ret = pcie_reinit_after_sleep();
    if (ret)
        reboot();
    wdt_s2r_guard_exit(&guard);
}

/* The EL2 handoff state the OS gets back on S2R wake, with the MMU and caches off. */
#define S2R_OS_HCR (HCR_API | HCR_APK | HCR_E2H | HCR_RW)

/*
 * The boot core back from a sleep, with the OS live: nothing here may rerun the boot
 * flow. The OS gets EL2h with the MMU and caches off and interrupts masked, as at
 * first entry, and init_cpu() has redone the per-core setup. The watchdog is the
 * OS's: it armed it, and it stops it.
 */
void smp_s2r_return_to_os(void)
{
    u64 entry = s2r_mailbox.resume_pa;

    /* exception_initialize() left everything masked; the OS expects it so. */
    msr(DAIF, 0xf << 6);

#ifdef GL2_PTMON
    if (gl2_ptmon_is_enabled()) {
        if ((mrs(MPIDR_EL1) & 0xFFFFFF) != (boot_cpu_mpidr & 0xFFFFFF))
            gl2_ptmon_reset_fail_and_park(5 /* GL2_PT_ABORT_RESET_BAD_MPIDR */,
                                          0, boot_cpu_mpidr & 0xFFFFFF);
        dockchannel_uart_try_puts("aura: S2R wake (ptmon), resuming the OS");
        smp_s2r_pcie_reinit();
        if ((chip_id == T6020 || chip_id == T6021) && cpu_features->apple_sysregs_unlocked) {
            u64 target = (u64)_vectors_start;
            for (int i = 0; i < MAX_CPUS; i++) {
                const struct cpu_info *cpu = &cpu_info[i];
                if (i == boot_cpu_idx || !cpu->valid)
                    continue;
                if (!(read64(cpu->impl_reg) & RVBAR_LOCK))
                    write64(cpu->impl_reg, target);
            }
            sysop("dsb sy");
        }
        gl2_ptmon_reset_wait_and_enter(boot_cpu_idx, true);
    }
#endif

    /* A reset the OS didn't arm: reboot rather than guess what state it's in. */
    bool armed = entry && (mrs(MPIDR_EL1) & 0xFFFFFF) == s2r_mailbox.boot_mpidr;
    /*
     * One line on the always-on DockChannel only: USB and the display are the OS's. Only
     * if it fits: with nobody draining the FIFO (a T6040, whose OS keeps the DockChannel
     * off), a waiting write held the boot core here until the SMC watchdog reset the SoC.
     */
    dockchannel_uart_try_puts(armed ? "aura: S2R wake, resuming the OS"
                                    : "aura: S2R reset not armed, rebooting");
    if (!armed)
        reboot();

    smp_s2r_pcie_reinit();

    /*
     * On T6020 and T6021, SLP_S2R resets secondary RVBARs to their power-on defaults
     * while leaving cpu->impl_reg accessible at wake: point them back at _vectors_start
     * before the OS brings secondary CPUs online again. Do not touch secondary
     * cpu->impl_reg on other unlocked-RVBAR SoCs (e.g. T8103/T8112/T8122): Linux
     * power-gates the non-boot CPU cluster(s) during SLP_S2R commit and only
     * powers them back on in its wake path after smp_s2r_return_to_os(), so
     * reading a power-gated cluster's impl_reg faults/hangs the bus.
     */
    if ((chip_id == T6020 || chip_id == T6021) && cpu_features->apple_sysregs_unlocked) {
        u64 target = (u64)_vectors_start;
        for (int i = 0; i < MAX_CPUS; i++) {
            const struct cpu_info *cpu = &cpu_info[i];
            if (i == boot_cpu_idx || !cpu->valid)
                continue;
            if (!(read64(cpu->impl_reg) & RVBAR_LOCK))
                write64(cpu->impl_reg, target);
        }
        sysop("dsb sy");
    }

    s2r_mailbox.resume_pa = 0;
    s2r_mailbox.resumes++;
    sysop("dsb sy");

    /* Restore MMU+caches-off and clean EL2 handoff state (API|APK|E2H|RW) for the OS. */
    if (in_el2()) {
        msr(SCTLR_EL2, mrs(SCTLR_EL2) & ~(SCTLR_M | SCTLR_C | SCTLR_I));
        msr(HCR_EL2, S2R_OS_HCR);
    } else {
        msr(SCTLR_EL1, mrs(SCTLR_EL1) & ~(SCTLR_M | SCTLR_C | SCTLR_I));
    }
    sysop("isb");

    ((void (*)(void))entry)();
    reboot();
}

/* Separate from the callback slots: these remain usable with the MMU off. */
struct kernel_park_slot {
    u64 release, ready, sctlr;
    u8 padding[128 - 3 * sizeof(u64)];
} ALIGNED(128);
static struct kernel_park_slot kernel_park[MAX_CPUS] SMP_SHARED;

void smp_kernel_park_wait(struct kernel_park_slot *slot) __attribute__((noreturn));

void smp_secondary_entry(void)
{
    u64 mpidr = mrs(MPIDR_EL1) & 0xFFFFFF;
    u64 aff01_tag = (mpidr & 0xFFFF) | SMP_MPIDR_MATCH_AFF01;
    int index = chip_id == T8152 ? smp_id() : target_cpu;

    /*
     * On T8152 S2R wake, secondaries parked for Linux via smp_park_for_kernel()
     * have spin_table[].target cleared while Linux holds their wake address in
     * kernel_park[].release (which expects EL2h with MMU/caches off). Re-enter
     * the MMU-off wait loop directly instead of enabling aura's MMU and spinning
     * forever on spin_table[].target.
     */
    if (smp_s2r_published() && index >= 0 && index < MAX_CPUS && kernel_park[index].ready == 1) {
        msr(DAIF, 0xf << 6);
        if (in_el2()) {
            msr(SCTLR_EL2, mrs(SCTLR_EL2) & ~(SCTLR_M | SCTLR_C | SCTLR_I));
            msr(HCR_EL2, S2R_OS_HCR);
        } else {
            msr(SCTLR_EL1, mrs(SCTLR_EL1) & ~(SCTLR_M | SCTLR_C | SCTLR_I));
        }
        sysop("isb");
        smp_kernel_park_wait(&kernel_park[index]);
    }

    if (chip_id == T8152)
        mmu_init_secondary_local();

    // target_cpu identifies us during the sequential start handshake, but may
    // be stale on an RVBAR re-entry after deep wfi or during parallel bring-up
    for (int i = 0; i < MAX_CPUS; i++) {
        if (smp_reset_stacks[i].mpidr == mpidr || smp_reset_stacks[i].mpidr == aff01_tag) {
            index = i;
            break;
        }
    }

    if (index < 0 || index >= MAX_CPUS) {
        while (1)
            sysop("wfe");
    }

    /* On T8142 the table is read-only here (CTRR_D); smp_init() published this entry. */
    u64 stack = secondary_stack_top(index);
    if (smp_reset_stacks[index].stack != stack)
        smp_reset_stacks[index].stack = stack;
    if (smp_reset_stacks[index].mpidr != mpidr)
        smp_reset_stacks[index].mpidr = mpidr;
    sysop("dsb sy");

    struct spin_table *me = &spin_table[index];

    if (in_el2())
        msr(TPIDR_EL2, index);
    else
        msr(TPIDR_EL1, index);

    me->mpidr = mpidr;

    sysop("dmb sy");
    me->flag++;
    sysop("dmb sy");
    u64 target;
    if (chip_id != T8152 && !cpu_features->fast_ipi)
        aic_write(AIC_IPI_MASK_SET, AIC_IPI_SELF); // we only use the "other" IPI

    while (1) {
        while (!(target = me->target)) {
#ifdef GL2_PTMON
            if (gl2_ptmon_is_enabled())
                gl2_ptmon_reset_wait_and_enter(index, false);
#endif
            if (wfe_mode) {
                sysop("wfe");
            } else {
                deep_wfi();

                if (cpu_features->fast_ipi) {
                    msr(SYS_IMP_APL_IPI_SR_EL1, 1);
                } else {
                    aic_ack(); // Actually read IPI reason
                    aic_write(AIC_IPI_ACK, AIC_IPI_OTHER);
                    aic_write(AIC_IPI_MASK_CLR, AIC_IPI_OTHER);
                }
            }
            sysop("isb");
        }
        sysop("dmb sy");
        me->flag++;
        sysop("dmb sy");
        me->retval = ((u64 (*)(u64 a, u64 b, u64 c, u64 d))target)(me->args[0], me->args[1],
                                                                   me->args[2], me->args[3]);
        sysop("dmb sy");
        me->target = 0;
        sysop("dmb sy");
    }
}

void smp_secondary_prep_el3(void)
{
    msr(TPIDR_EL3, target_cpu);
    return;
}

/*
 * A pmgr1,t6031 describes physical banks in "clusters": first bit in the high
 * half, number of cores in the low half. Every die has its own start registers
 * with the same banks. Fused cores leave holes, so use the bank and core from
 * reg, never CPU order.
 */
static bool smp_decode_cpu_banks(int pmgr, int cpus, u32 dies)
{
    u32 count, len;
    const u32 *clusters = adt_getprop(adt, pmgr, "clusters", &len);
    if (!clusters || !len || len % sizeof(*clusters))
        return false;
    u32 banks = len / sizeof(*clusters);
    if (banks > FIELD_GET(CPU_REG_CLUSTER, CPU_REG_CLUSTER) + 1)
        return false;
    /* Whether a multi-die count covers one die or all of them is not known */
    if (dies == 1 && (ADT_GETPROP(adt, cpus, "cpu-cluster-count", &count) < 0 || count != banks))
        return false;

    u32 next = 0;
    for (u32 i = 0; i < banks; i++) {
        u32 first = clusters[i] >> 16, cores = clusters[i] & 0xffff;
        if (first != next || !cores || cores > 32 - next)
            return false;
        next += cores;
    }

    u32 used[FIELD_GET(CPU_REG_DIE, CPU_REG_DIE) + 1] = {0};
    for (int i = 0; i < MAX_CPUS; i++) {
        struct cpu_info *cpu = &cpu_info[i];
        if (!cpu->valid)
            continue;
        if (cpu->cluster >= banks)
            return false;
        u32 bank = clusters[cpu->cluster];
        if (cpu->core >= (bank & 0xffff))
            return false;
        cpu->start_mask = BIT((bank >> 16) + cpu->core);
        if (used[cpu->die] & cpu->start_mask)
            return false;
        used[cpu->die] |= cpu->start_mask;
    }
    return true;
}

static bool smp_init_cpu_start_bits(int arm_io, int pmgr, int cpus)
{
    /* The controller selects the layout even if the parent binding is absent. */
    bool banked = adt_is_compatible_at(adt, pmgr, "pmgr1,t6031", 0);
    bool check_dies = banked || adt_is_compatible_at(adt, arm_io, "arm-io,t6031", 0);

    /* J575D shares the bus and omits die-count. Check the CPU dies even then. */
    u32 dies = 0;
    for (int i = 0; i < MAX_CPUS; i++) {
        struct cpu_info *cpu = &cpu_info[i];
        if (!cpu->valid)
            continue;

        u32 die = FIELD_GET(CPU_REG_DIE, cpu->reg);
        u32 len;
        const u32 *id = adt_getprop(adt, cpu_nodes[i], "die-id", &len);
        if (check_dies) {
            /* Compare all 32 bits with the four-bit field before caching the die. */
            if (id && (len != sizeof(*id) || *id != die))
                return false;
            dies |= BIT(die);
        }
        /* T6050 Ultra encodes die 1 at bit 12 of reg. Prefer its explicit die-id. */
        cpu->die = id && len == sizeof(*id) ? *id : die;
    }
    if (!check_dies)
        return true;
    if (!dies || (dies & (dies + 1)))
        return false;
    if (adt_getprop(adt, arm_io, "die-count", NULL)) {
        u32 count;
        if (ADT_GETPROP(adt, arm_io, "die-count", &count) < 0 ||
            count > FIELD_GET(CPU_REG_DIE, CPU_REG_DIE) + 1 || dies != MASK(count))
            return false;
    }
    /* A fallback compatible cannot establish the layout. The old stride aliases P cores. */
    if (banked && smp_decode_cpu_banks(pmgr, cpus, dies))
        return true;
    if (dies == 1)
        return false;

    /* Better some cores with the wrong bit, as before, than only the boot core */
    printf("SMP: the PMGR clusters do not describe the banks of each die, using the old packing\n");
    for (int i = 0; i < MAX_CPUS; i++)
        cpu_info[i].start_mask = 0;
    return true;
}

static u32 cpu_start_bit(int index, const struct cpu_info *cpu)
{
    if (cpu->start_mask)
        return cpu->start_mask;

    /*
     * T8132 and T8142 have six E cores followed by four P cores, not four-core
     * banks, and their global PMGR start/stop mask uses the dense ADT CPU index
     * (docs/t8142-smp.md for T8142). With six E cores in cluster 0 and four P
     * cores in cluster 1, 4 * cluster + core aliases P0/P1 onto E4/E5 and never
     * reaches bits 8 and 9.
     */
    if (chip_id == T8132 || chip_id == T8142)
        return BIT(index);

    /* T6050 has three six-core clusters; XNU's stop bits are 6 * cluster + core (MEAS). */
    return BIT((chip_id == T6050 ? 6 : 4) * cpu->cluster + cpu->core);
}

static bool t8142_prepare_reset_vector(u64 rvbar)
{
    u64 vector = rvbar & RVBAR_ADDR;

    if (vector == (u64)_vectors_start)
        return true;

    /*
     * Resident images can lock RVBAR at the load base or old header padding.
     * The Mach-O header has already been consumed; reset needs executable
     * code here. Only patch this image's header, never live code or arbitrary
     * firmware memory. The relay disappears on the next reboot.
     */
    if ((vector & 0x3fff) || vector < (u64)_base || vector >= (u64)_vectors_start) {
        printf("Unsupported T8142 reset vector 0x%lx\n", vector);
        return false;
    }

    u32 branch = 0x14000000 | (((u64)_vectors_start - vector) >> 2);
    if (read32(vector) == branch)
        return true;

    if (vector == (u64)_base && read32(vector) != 0xfeedfacf)
        return false;

    mmu_add_mapping(vector, vector, 0x4000, MAIR_IDX_NORMAL, PERM_RWX);
    write32(vector, branch);
    dc_cvac_range((void *)vector, sizeof(branch));
#ifdef ESP_STAGE2
    sysop("dsb sy");
#endif
    ic_ivau_range((void *)vector, sizeof(branch));
    sysop("dsb sy");
    sysop("isb");
    mmu_add_mapping(vector, vector, 0x4000, MAIR_IDX_NORMAL, PERM_RX_EL0);
    return read32(vector) == branch;
}

static int smp_start_cpu(int index, const struct cpu_info *cpu)
{
    int i;

    if (index < 0 || index >= MAX_CPUS)
        return -1;

    if (has_el3() && index >= MAX_EL3_CPUS)
        return -1;

    if (spin_table[index].flag)
        return 0;

    if (chip_id == T8142) {
        if (!t8142_prepare_reset_vector(read64(cpu->impl_reg)))
            return -1;
    } else if (smp_prepare_rvbar(cpu)) {
        return -1;
    }

    printf("Starting CPU %d (%d:%d:%d)... ", index, cpu->die, cpu->cluster, cpu->core);

    memset(&spin_table[index], 0, sizeof(struct spin_table));

    target_cpu = index;
    if (has_el3()) {
        _reset_stack = secondary_stacks_el3[index] + SECONDARY_STACK_SIZE; // EL3
        _reset_stack_el1 = (void *)secondary_stack_top(index);             // EL1
    } else
        _reset_stack = (void *)secondary_stack_top(index);

    sysop("dsb sy");

    if (cpu_features->apple_sysregs_unlocked) {
        // This also clears RVBAR_LOCK, so that HV can set RVBAR later when the core is running
        write64(cpu->impl_reg, (u64)_vectors_start);
    }

    u64 start_base = cpu_start_base + cpu->die * pmgr_die_stride();

    // Some kind of system level startup/status bit
    // Without this, IRQs don't work
    write32(start_base + 0x4, cpu_start_bit(index, cpu));

    // Actually start the core
    write32(start_base + 0x8 + 4 * cpu->cluster, 1u << cpu->core);

    for (i = 0; i < 20000; i++) {
        sysop("dmb ld");
        if (spin_table[index].flag)
            break;
        udelay(5);
    }

    if (i >= 20000) {
        printf("Failed!\n");
    } else {
        sysop("dmb ld");
        printf("  Started, MPIDR 0x%lx.\n", spin_table[index].mpidr);
    }

    _reset_stack = dummy_stack + DUMMY_STACK_SIZE;
    _reset_stack_el1 = dummy_stack_el1 + DUMMY_STACK_SIZE;
    return i >= 20000 ? -1 : 0;
}

static int smp_stop_cpu(int index, const struct cpu_info *cpu, bool deep_sleep)
{
    int i;

    if (index < 0 || index >= MAX_CPUS)
        return -1;

    if (!spin_table[index].flag)
        return 0;

    if (!cpu_stop_state[index].pending) {
        /* smp_call1() refuses with the MMU off: refuse before the PMGR stop write. */
        if (!mmu_coherent()) {
            printf("SMP: not stopping CPU %d with the MMU off\n", index);
            return -1;
        }
        /* Do not overwrite an in-flight call. Give it a chance to complete
         * before publishing the PMGR stop request. */
        if (spin_table[index].target && smp_wait(index, NULL)) {
            printf("SMP: CPU %d still has a pending call\n", index);
            return -1;
        }

        printf("Stopping CPU %d (%d:%d:%d)... ", index, cpu->die, cpu->cluster, cpu->core);
        u64 start_base = cpu_start_base + cpu->die * pmgr_die_stride();
        cpu_stop_state[index].flag = spin_table[index].flag;
        cpu_stop_state[index].deep_sleep = deep_sleep;
        cpu_stop_state[index].pending = true;

        // Request CPU stop before the CPU enters its sleep routine.
        write32(start_base + 0x0, cpu_start_bit(index, cpu));
        int ret = smp_call1(index, cpu_sleep, deep_sleep);
        if (ret && ret != SMP_TIMEOUT) {
            cpu_stop_state[index].pending = false;
            printf("SMP: CPU %d rejected the stop request\n", index);
            return ret;
        }
    }

    /* A timed-out acknowledgement leaves the stop request queued. On retry,
     * observe that request rather than dispatching over it or clearing it. */
    for (i = 0; i < 50; i++) {
        sysop("dmb ld");
        if (spin_table[index].flag != cpu_stop_state[index].flag)
            break;
        udelay(1000);
    }
    if (i >= 50) {
        printf("SMP: CPU %d has not acknowledged the stop request\n", index);
        return SMP_TIMEOUT;
    }
    deep_sleep = cpu_stop_state[index].deep_sleep;

    // If going into deep sleep, powering off the last core in a cluster kills our register
    // access, so just wait a bit.
    if (deep_sleep) {
        udelay(10000);
        printf("  Presumed stopped.\n");
        memset(&spin_table[index], 0, sizeof(struct spin_table));
        cpu_stop_state[index].pending = false;
        return 0;
    }

    // Check that it actually shut down
    for (i = 0; i < 50; i++) {
        sysop("dmb ld");
        if (!(read64(cpu->impl_reg + 0x100) & 0xff))
            break;
        udelay(1000);
    }

    if (i >= 50) {
        printf("Failed!\n");
        return -1;
    } else {
        printf("  Stopped.\n");

        memset(&spin_table[index], 0, sizeof(struct spin_table));
        cpu_stop_state[index].pending = false;
    }
    return 0;
}

static int smp_init_t8152(void)
{
    if (smp_initialized)
        return 0;

    int path[8];
    int pmgr = adt_path_offset_trace(adt, "/arm-io/pmgr-child", path);
    int cpus = adt_path_offset(adt, "/cpus");
    if (!in_el2() || pmgr < 0 || cpus < 0 || !adt_is_compatible(adt, pmgr, "pmgr2,t8152"))
        return -1;

    u32 len;
    const u16 *maps = adt_getprop(adt, pmgr, "reg-maps", &len);
    if (!maps || len % 4)
        return -1;
    int reg_index = -1;
    for (u32 i = 0; i < len / 2; i += 2) {
        if (maps[i + 1] != 0x128)
            continue;
        if (reg_index >= 0)
            return -1;
        reg_index = maps[i];
    }
    u64 base, size;
    if (reg_index < 0 || adt_get_reg(adt, path, "reg", reg_index, &base, &size) || size < 0x4010 ||
        base != 0x300730000ULL)
        return -1;

    u64 present = 0;
    int node = cpus;
    ADT_FOREACH_CHILD(adt, node)
    {
        u32 id, reg;
        u64 impl[2];
        if (ADT_GETPROP(adt, node, "cpu-id", &id) != sizeof(id) || id >= 12 ||
            (present & BIT(id)) || ADT_GETPROP(adt, node, "reg", &reg) != sizeof(reg) ||
            ADT_GETPROP_ARRAY(adt, node, "cpu-impl-reg", impl) != sizeof(impl) ||
            t8152_cpu_index(reg) != (int)id || impl[1] < 8 || (impl[0] & 7))
            return -1;
        present |= BIT(id);
        cpu_nodes[id] = node;
        cpu_info[id] = (struct cpu_info){
            .valid = true,
            .die = 0,
            .cluster = (reg >> 8) & 0xff,
            .core = reg & 0xff,
            .reg = reg,
            .impl_reg = impl[0],
        };
    }
    int boot_cpu = t8152_cpu_index(mrs(MPIDR_EL1));
    /* iBoot leaves out the cores a smaller part does not have. The others keep their numbers. */
    if (boot_cpu < 0 || !(present & BIT(boot_cpu)))
        return -1;
    /* cpu_reset picks the stack by cpu-id (start.S), also when a lower one is absent. */
    for (int i = 0; i < 12; i++)
        stack_slot[i] = i;

    boot_cpu_idx = boot_cpu;
    boot_cpu_mpidr = mrs(MPIDR_EL1);
    msr(TPIDR_EL2, boot_cpu_idx);
    spin_table[boot_cpu_idx].mpidr = boot_cpu_mpidr & 0xffffff;
    spin_table[boot_cpu_idx].flag = 1;
    cpu_start_base = base + 0x4000;
    wfe_mode = true;
    smp_initialized = true;
    printf("SMP: T8152, CPUs 0x%lx, boot CPU %d, WFE/SEV dispatch\n", present, boot_cpu_idx);
    return 0;
}

int smp_init(void)
{
    if (smp_alloc_stacks() < 0) {
        printf("SMP: could not allocate the secondary stacks\n");
        return -1;
    }

    if (chip_id == T8152)
        return smp_init_t8152();

    if (smp_initialized)
        return 0;

    int pmgr_path[8];
    u64 pmgr_reg;
    u64 cpu_start_off;

    int pmgr = pmgr_adt_path_offset_trace(adt, pmgr_path);
    if (pmgr < 0) {
        printf("Error getting %s node\n", pmgr_name);
        return -1;
    }
    if (adt_get_reg(adt, pmgr_path, "reg", 0, &pmgr_reg, NULL) < 0) {
        printf("Error getting %s regs\n", pmgr_name);
        return -1;
    }

    int arm_io_node;
    if ((arm_io_node = adt_path_offset(adt, "/arm-io")) < 0) {
        printf("Error getting /arm-io node\n");
        return -1;
    }

    int cpus_node = adt_path_offset(adt, "/cpus");
    if (cpus_node < 0) {
        printf("Error getting /cpus node\n");
        return -1;
    }

    memset(cpu_nodes, 0, sizeof(cpu_nodes));
    memset(cpu_info, 0, sizeof(cpu_info));

    switch (chip_id) {
        case S5L8960X:
        case T7000:
        case T7001:
            cpu_start_off = CPU_START_OFF_S5L8960X;
            break;
        case S8000:
        case S8001:
        case S8003:
        case T8010:
        case T8011:
        case T8012:
        case T8015:
            cpu_start_off = CPU_START_OFF_S8000;
            break;
        case T8103:
        case T6000:
        case T6001:
        case T6002:
            cpu_start_off = CPU_START_OFF_T8103;
            break;
        case T8112:
        case T8122:
        case T8132:
        case T8140:
        case T8142:
            cpu_start_off = CPU_START_OFF_T8112;
            break;
        case T6020:
        case T6021:
        case T6022:
            cpu_start_off = CPU_START_OFF_T6020;
            break;
        case T6030:
            cpu_start_off = CPU_START_OFF_T8112;
            break;
        case T6031:
        case T6032:
        case T6034:
        case T6040:
        case T6041:
        case T6050:
        case T6051:
            cpu_start_off = CPU_START_OFF_T6031;
            break;
        default:
            printf("CPU start offset is unknown for this SoC!\n");
            return -1;
    }

    int node = cpus_node;
    ADT_FOREACH_CHILD(adt, node)
    {
        u32 cpu_id;

        if (ADT_GETPROP(adt, node, "cpu-id", &cpu_id) < 0)
            if (ADT_GETPROP(adt, node, "reg", &cpu_id) < 0)
                continue;

        if (cpu_id >= MAX_CPUS) {
            printf("cpu-id %d exceeds max CPU count %d: increase MAX_CPUS\n", cpu_id, MAX_CPUS);
            continue;
        }

        cpu_nodes[cpu_id] = node;
    }
    smp_assign_stacks();

    int running_cpu = -1;
    for (int i = 0; i < MAX_CPUS; i++) {
        int cpu_node = cpu_nodes[i];
        if (!cpu_node)
            continue;
        const char *state = adt_getprop(adt, cpu_node, "state", NULL);
        if (state && !strcmp(state, "running")) {
            if (running_cpu >= 0) {
                printf("SMP: multiple running CPUs in ADT\n");
                return -1;
            }
            running_cpu = i;
        }
    }
    if (running_cpu < 0) {
        printf("SMP: no running CPU in ADT\n");
        return -1;
    }
    if (boot_cpu_idx >= 0 && boot_cpu_idx != running_cpu)
        return -1;
    if (boot_cpu_idx == -1) {
        boot_cpu_idx = running_cpu;
        boot_cpu_mpidr = mrs(MPIDR_EL1);
        if (in_el2())
            msr(TPIDR_EL2, boot_cpu_idx);
        else
            msr(TPIDR_EL1, boot_cpu_idx);
    }

    if (chip_id == T8142 && !t8142_block) {
        int cpus = 0;
        for (int i = 0; i < MAX_CPUS; i++)
            if (cpu_nodes[i])
                cpus = i + 1;
        if (smp_t8142_block_init(cpus) < 0) {
            printf("SMP: could not allocate the T8142 secondary block\n");
            return -1;
        }
    }

    spin_table[boot_cpu_idx].mpidr = mrs(MPIDR_EL1) & 0xFFFFFF;
    smp_reset_stacks[boot_cpu_idx].stack = (u64)_stack_bot;
    smp_reset_stacks[boot_cpu_idx].mpidr = spin_table[boot_cpu_idx].mpidr;
    sysop("dsb sy");

    for (int i = 0; i < MAX_CPUS; i++) {
        int cpu_node = cpu_nodes[i];

        if (!cpu_node)
            continue;

        u32 reg;
        u64 cpu_impl_reg[2];
        if (ADT_GETPROP(adt, cpu_node, "reg", &reg) < 0)
            continue;
        if (ADT_GETPROP_ARRAY(adt, cpu_node, "cpu-impl-reg", cpu_impl_reg) < 0) {
            u32 reg_len;
            const u64 *regs = adt_getprop(adt, arm_io_node, "reg", &reg_len);
            if (!regs)
                continue;
            u32 index = 2 * i + 2;
            if (reg_len < index)
                continue;
            memcpy(cpu_impl_reg, &regs[index], 16);
        }

        cpu_info[i].valid = true;
        cpu_info[i].core = FIELD_GET(CPU_REG_CORE, reg);
        cpu_info[i].cluster = FIELD_GET(CPU_REG_CLUSTER, reg);
        cpu_info[i].reg = reg;
        cpu_info[i].impl_reg = cpu_impl_reg[0];

        /* Publish a permanent stack before the first reset, including late entries. */
        if (chip_id == T8142 && i != boot_cpu_idx) {
            /* ADT reg omits Aff2, which is 1 on the M5 performance cluster. */
            smp_reset_stacks[i].mpidr = (reg & 0xFFFFFF) | (cpu_info[i].cluster ? BIT(16) : 0);
            smp_reset_stacks[i].stack = secondary_stack_top(i);
        }
    }

    /* Both start and stop require smp_initialized. Reject the entire map before either. */
    if (!smp_init_cpu_start_bits(arm_io_node, pmgr, cpus_node)) {
        printf("SMP: invalid PMGR CPU start bits\n");
        return -1;
    }

    if (chip_id == T8142)
        wfe_mode = true;
    sysop("dsb sy");

    cpu_start_base = pmgr_reg + cpu_start_off;
    smp_initialized = true;

    return 0;
}

static void smp_start_t8152(void)
{
    if (!smp_initialized || smp_start_fail_mask)
        return;

    extern u8 _smp_shared_start[], _smp_shared_end[];
    dc_cvac_range((void *)_base, _rodata_end - (char *)_base);
    dc_cvac_range(&chip_id, sizeof(chip_id));
    dc_cvac_range(&cpu_features, sizeof(cpu_features));
    dc_cvac_range(_smp_shared_start, _smp_shared_end - _smp_shared_start);
    mmu_publish_secondary();

    u64 kicked = 0;
    for (int i = 0; i < 12; i++) {
        const struct cpu_info *cpu = &cpu_info[i];
        if (i == boot_cpu_idx || !cpu->valid || spin_table[i].flag)
            continue;
        u64 rvbar = read64(cpu->impl_reg);
        if ((rvbar & RVBAR_LOCK) && (rvbar & RVBAR_ADDR) != (u64)_vectors_start &&
            smp_prepare_rvbar_t8152(cpu)) {
            smp_start_fail_mask |= BIT(i);
            break;
        }
        dc_civac_range(smp_secondary_stack(i), SECONDARY_STACK_SIZE);
        if (!(rvbar & RVBAR_LOCK))
            write64(cpu->impl_reg, (u64)_vectors_start);
        sysop("dsb sy");
        /* Setting the start bits leaves the cores already released running. */
        set32(cpu_start_base + 4, BIT(i));
        set32(cpu_start_base + 8 + 4 * cpu->cluster, BIT(cpu->core));
        kicked |= BIT(i);
    }
    if (kicked) {
        sysop("dsb sy");
        sysop("sev");
        for (unsigned int waited = 0; waited < 100000; waited++) {
            sysop("dmb sy");
            u64 pending = 0;
            for (int i = 0; i < 12; i++) {
                if ((kicked & BIT(i)) && !spin_table[i].flag)
                    pending |= BIT(i);
            }
            if (!pending)
                break;
            udelay(10);
        }
        sysop("dmb sy");
        for (int i = 0; i < 12; i++) {
            if (!(kicked & BIT(i)))
                continue;
            if (spin_table[i].flag)
                smp_started_mask |= BIT(i);
            else
                smp_start_fail_mask |= BIT(i);
        }
    }
    printf("SMP: T8152 started 0x%lx failed 0x%lx\n", smp_started_mask, smp_start_fail_mask);
}

static bool smp_can_start_parallel(void)
{
    if (has_el3() || boot_cpu_idx < 0 || boot_cpu_idx >= MAX_CPUS || !cpu_info[boot_cpu_idx].valid)
        return false;

    if ((boot_cpu_mpidr & 0xffff) != (cpu_info[boot_cpu_idx].reg & 0xffff))
        return false;

    for (int i = 0; i < MAX_CPUS; i++) {
        if (!cpu_info[i].valid)
            continue;
        if (cpu_info[i].reg & ~0xffffu)
            return false;
        for (int j = i + 1; j < MAX_CPUS; j++) {
            if (cpu_info[j].valid && (cpu_info[i].reg & 0xffff) == (cpu_info[j].reg & 0xffff))
                return false;
        }
    }
    return true;
}

int smp_start_secondaries(void)
{
    if (chip_id == T8152) {
        smp_start_t8152();
        return smp_start_fail_mask ? -1 : 0;
    }
    printf("Starting secondary CPUs...\n");

    if (!smp_initialized)
        return -1;

    if (cpu_features->unsafe_wfi)
        smp_set_wfe_mode(true);

    if (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS && cpu_info[boot_cpu_idx].valid) {
        const struct cpu_info *boot = &cpu_info[boot_cpu_idx];
        if (chip_id != T8142 && smp_prepare_rvbar(boot)) {
            printf("SMP: boot CPU RVBAR check failed\n");
            return -1;
        }
        // Check if already locked
        if (!FIELD_GET(RVBAR_LOCK, read64(boot->impl_reg))) {
            // Unlocked, write _vectors_start into boot CPU's rvbar
            write64(boot->impl_reg, (u64)_vectors_start);
            sysop("dmb sy");
        }
    }

    bool failed = false;
    if (!smp_can_start_parallel()) {
        for (int i = 0; i < MAX_CPUS; i++) {
            struct cpu_info *cpu = &cpu_info[i];

            /*
             * A CPU is expected when the ADT lists it. iBoot removes the node of a core fused off
             * on a binned part, so those never reach this loop. A listed core aura cannot describe
             * (no reg, or no cpu-impl-reg and no /arm-io reg slot for it) cannot be started, and
             * counts as missing on every chip.
             */
            if (!cpu->valid) {
                if (cpu_nodes[i]) {
                    printf("SMP: ADT CPU %d has no valid implementation register\n", i);
                    failed = true;
                }
                continue;
            }

            if (i == boot_cpu_idx)
                continue;

            if (smp_start_cpu(i, cpu))
                failed = true;
        }
        return failed ? -1 : 0;
    }

    _Static_assert(MAX_CPUS <= 64, "kicked bitmask");
    u64 kicked = 0;
    for (int i = 0; i < MAX_CPUS; i++) {
        const struct cpu_info *cpu = &cpu_info[i];

        if (!cpu->valid) {
            if (cpu_nodes[i]) {
                printf("SMP: ADT CPU %d has no valid implementation register\n", i);
                failed = true;
            }
            continue;
        }

        if (i == boot_cpu_idx || spin_table[i].flag)
            continue;

        if (chip_id == T8142) {
            if (!t8142_prepare_reset_vector(read64(cpu->impl_reg))) {
                failed = true;
                continue;
            }
        } else if (smp_prepare_rvbar(cpu)) {
            failed = true;
            continue;
        }

        memset(&spin_table[i], 0, sizeof(struct spin_table));

        /*
         * Publish each core's private reset stack keyed by its ADT Aff1:Aff0 before releasing any
         * secondary so start.S and smp_secondary_entry() never share _reset_stack or target_cpu.
         * Keep an existing exact 24-bit entry (T8142 CTRR_D read-only table or restart).
         */
        u64 stack = secondary_stack_top(i);
        if (chip_id != T8142 &&
            (smp_reset_stacks[i].stack != stack || (smp_reset_stacks[i].mpidr & ~0xffffffULL) ||
             (smp_reset_stacks[i].mpidr & 0xffff) != (cpu->reg & 0xffff))) {
            smp_reset_stacks[i].stack = stack;
            smp_reset_stacks[i].mpidr = (u64)(cpu->reg & 0xffff) | SMP_MPIDR_MATCH_AFF01;
        }
        kicked |= BIT(i);
    }

    if (kicked) {
        target_cpu = -1;
        _reset_stack = dummy_stack + DUMMY_STACK_SIZE;
        _reset_stack_el1 = dummy_stack_el1 + DUMMY_STACK_SIZE;
        sysop("dsb sy");

        for (int i = 0; i < MAX_CPUS; i++) {
            if (!(kicked & BIT(i)))
                continue;
            const struct cpu_info *cpu = &cpu_info[i];
            if (cpu_features->apple_sysregs_unlocked) {
                // This also clears RVBAR_LOCK, so that HV can set RVBAR later when running
                write64(cpu->impl_reg, (u64)_vectors_start);
            }
            u64 start_base = cpu_start_base + cpu->die * pmgr_die_stride();
            write32(start_base + 0x4, cpu_start_bit(i, cpu));
            write32(start_base + 0x8 + 4 * cpu->cluster, 1u << cpu->core);
        }
        sysop("dsb sy");

        for (int waited = 0; waited < 20000; waited++) {
            sysop("dmb ld");
            u64 pending = 0;
            for (int i = 0; i < MAX_CPUS; i++) {
                if ((kicked & BIT(i)) && !spin_table[i].flag)
                    pending |= BIT(i);
            }
            if (!pending)
                break;
            udelay(5);
        }
        sysop("dmb ld");

        for (int i = 0; i < MAX_CPUS; i++) {
            if (!(kicked & BIT(i)))
                continue;
            const struct cpu_info *cpu = &cpu_info[i];
            printf("Starting CPU %d (%d:%d:%d)... ", i, cpu->die, cpu->cluster, cpu->core);
            if (!spin_table[i].flag) {
                printf("Failed!\n");
                failed = true;
            } else {
                printf("  Started, MPIDR 0x%lx.\n", spin_table[i].mpidr);
            }
        }
    }

    return failed ? -1 : 0;
}

int smp_stop_secondaries(bool deep_sleep)
{
    if (chip_id == T8152) {
        printf("SMP: T8152 power-off is not supported; reset the target\n");
        return -1;
    }
    printf("Stopping secondary CPUs...\n");

    if (!smp_initialized)
        return -1;

    smp_set_wfe_mode(true);

    int ret = 0;
    for (int i = 0; i < MAX_CPUS; i++) {
        struct cpu_info *cpu = &cpu_info[i];

        if (!cpu->valid || i == boot_cpu_idx)
            continue;

        if (smp_stop_cpu(i, cpu, deep_sleep))
            ret = -1;
    }
    return ret;
}

void smp_send_ipi(int cpu)
{
    if (chip_id == T8152) {
        sysop("dsb sy");
        sysop("sev");
        return;
    }
    if (cpu >= MAX_CPUS)
        return;

    u64 mpidr = spin_table[cpu].mpidr;
    if (cpu_features->fast_ipi) {
        msr(SYS_IMP_APL_IPI_RR_GLOBAL_EL1, (mpidr & 0xff) | ((mpidr & 0xff00) << 8));
    } else {
        aic_write(AIC_IPI_SEND, AIC_IPI_SEND_CPU(cpu));
    }
}

int smp_call4(int cpu, void *func, u64 arg0, u64 arg1, u64 arg2, u64 arg3)
{
    /* Keep peers idle while this CPU's MMU is off (see P_MMU_DISABLE in proxy.c). */
    if (cpu < 0 || cpu >= MAX_CPUS || cpu == boot_cpu_idx || !func || !mmu_coherent())
        return -1;

    struct spin_table *target = &spin_table[cpu];
    if (!target->flag || target->target)
        return -1;

    u64 flag = target->flag;
    target->args[0] = arg0;
    target->args[1] = arg1;
    target->args[2] = arg2;
    target->args[3] = arg3;
    sysop("dmb sy");
    target->target = (u64)func;
    sysop("dsb sy");

    if (wfe_mode)
        sysop("sev");
    else
        smp_send_ipi(cpu);

    u64 started = get_ticks();
    while (target->flag == flag) {
        sysop("dmb sy");
        if (ticks_to_msecs(get_ticks() - started) >= 1000) {
            printf("SMP: CPU %d did not acknowledge call\n", cpu);
            return SMP_TIMEOUT;
        }
    }
    return 0;
}

int smp_wait_timed(int cpu, u64 *retval, u32 timeout_ms)
{
    if (cpu < 0 || cpu >= MAX_CPUS || !retval || !spin_table[cpu].flag)
        return -1;

    struct spin_table *target = &spin_table[cpu];
    u64 started = get_ticks();
    while (target->target) {
        sysop("dmb sy");
        if (ticks_to_msecs(get_ticks() - started) >= timeout_ms) {
            /* A call that completed by the deadline is complete. */
            sysop("dmb sy");
            if (!target->target)
                break;
            printf("SMP: CPU %d call did not complete\n", cpu);
            return SMP_TIMEOUT;
        }
    }

    /* Read the result after seeing the call complete, not before. */
    sysop("dmb sy");
    *retval = target->retval;
    return 0;
}

int smp_wait(int cpu, u64 *retval)
{
    u64 ignored;
    return smp_wait_timed(cpu, retval ? retval : &ignored, 300000);
}

int smp_call_sync0(int cpu, void *func)
{
    /*
     * These setup callbacks contain no device waits. Give slow completion a conservative
     * margin after the ACK window, without inheriting the general wait's five-minute bound.
     */
    const u32 join_ms = 5000;
    u64 ignored;
    int dispatched = smp_call4(cpu, func, 0, 0, 0, 0);
    /* A busy slot can still contain an older callback, so join it too. */
    int joined = smp_wait_timed(cpu, &ignored, join_ms);
    if (joined)
        return joined;
    /* A missed ACK is harmless only after observing actual completion. */
    return dispatched == SMP_TIMEOUT ? 0 : dispatched;
}

bool smp_has_pending_calls(void)
{
    sysop("dmb sy");
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (spin_table[cpu].target)
            return true;
    }
    sysop("dmb sy");
    return false;
}

void smp_set_wfe_mode(bool new_mode)
{
    if (cpu_features->unsafe_wfi && !new_mode) {
        printf("SMP: this CPU family requires WFE mode\n");
        return;
    }
    if (chip_id == T8152 && !new_mode)
        return;
    /* T8142 secondaries remain in the architectural WFE/SEV dispatch loop. */
    if (chip_id == T8142) {
        wfe_mode = true;
        sysop("dsb sy");
        sysop("sev");
        return;
    }

    wfe_mode = new_mode;
    sysop("dsb sy");

    for (int cpu = 0; cpu < MAX_CPUS; cpu++)
        if (cpu != boot_cpu_idx && smp_is_alive(cpu))
            smp_send_ipi(cpu);

    sysop("sev");
}

bool smp_is_alive(int cpu)
{
    if (cpu < 0 || cpu >= MAX_CPUS)
        return false;

    return spin_table[cpu].flag;
}

uint64_t smp_get_mpidr(int cpu)
{
    if (cpu < 0 || cpu >= MAX_CPUS)
        return 0;

    return spin_table[cpu].mpidr;
}

u64 smp_get_release_addr(int cpu)
{
    if (cpu < 0 || cpu >= MAX_CPUS)
        return 0;

    struct spin_table *target = &spin_table[cpu];

    target->args[0] = 0;
    target->args[1] = 0;
    target->args[2] = 0;
    target->args[3] = 0;
    return (u64)&target->target;
}

u64 smp_get_kernel_release_addr(int cpu)
{
    if (cpu < 0 || cpu >= MAX_CPUS || chip_id != T8152)
        return 0;
    return (u64)&kernel_park[cpu].release;
}

int smp_call_all_sync0_timed(void *func, bool run_on_boot, u32 timeout_ms, u64 *retvals,
                             int *errors)
{
    if (!func)
        return -1;

    if (retvals)
        memset(retvals, 0, sizeof(*retvals) * MAX_CPUS);
    if (errors)
        memset(errors, 0, sizeof(*errors) * MAX_CPUS);

    /* 0 = skipped, 1 = dispatched, 2 = busy (join only), 3 = rejected */
    u8 state[MAX_CPUS] = {0};
    bool coherent = mmu_coherent();
    bool any_dispatched = false;
    bool any_to_join = false;
    int ret = 0;

    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu == boot_cpu_idx || !spin_table[cpu].flag)
            continue;
        if (!coherent) {
            state[cpu] = 3;
            if (errors)
                errors[cpu] = -1;
            if (!ret)
                ret = -1;
            continue;
        }
        struct spin_table *target = &spin_table[cpu];
        if (target->target) {
            /* Busy slot: never overwrite; join it just like smp_call_sync0(). */
            state[cpu] = 2;
            any_to_join = true;
            continue;
        }
        target->args[0] = 0;
        target->args[1] = 0;
        target->args[2] = 0;
        target->args[3] = 0;
        sysop("dmb sy");
        target->target = (u64)func;
        state[cpu] = 1;
        any_dispatched = true;
        any_to_join = true;
    }

    if (any_dispatched) {
        sysop("dsb sy");
        if (wfe_mode) {
            sysop("sev");
        } else {
            for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
                if (state[cpu] == 1)
                    smp_send_ipi(cpu);
            }
        }
    }

    if (run_on_boot) {
        if (retvals) {
            u64 boot_ret = ((u64 (*)(void))func)();
            if (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS)
                retvals[boot_cpu_idx] = boot_ret;
        } else {
            ((void (*)(void))func)();
        }
    }

    if (any_to_join) {
        u64 started = get_ticks();
        while (1) {
            bool pending = false;
            sysop("dmb sy");
            for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
                if ((state[cpu] == 1 || state[cpu] == 2) && spin_table[cpu].target)
                    pending = true;
            }
            if (!pending)
                break;
            if (ticks_to_msecs(get_ticks() - started) >= timeout_ms)
                break;
        }
        /* Final observation after deadline: a call that completed by the deadline is complete. */
        sysop("dmb sy");
        for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
            if (state[cpu] != 1 && state[cpu] != 2)
                continue;
            struct spin_table *target = &spin_table[cpu];
            int err;
            if (target->target) {
                printf("SMP: CPU %d call did not complete\n", cpu);
                err = SMP_TIMEOUT;
            } else if (state[cpu] == 2) {
                err = -1;
            } else {
                /* The call may have completed just now: read its results only after seeing that. */
                sysop("dmb ld");
                if (retvals)
                    retvals[cpu] = target->retval;
                err = 0;
            }
            if (errors)
                errors[cpu] = err;
            if (err == SMP_TIMEOUT)
                ret = SMP_TIMEOUT;
            else if (err && !ret)
                ret = err;
        }
    }

    return ret;
}

int smp_call_all_sync0(void *func, int *errors)
{
    return smp_call_all_sync0_timed(func, true, SMP_SETUP_JOIN_MS, NULL, errors);
}

int smp_park_for_kernel(void)
{
    extern void smp_kernel_park(void);
    if (chip_id != T8152 || !mmu_coherent() || smp_has_pending_calls())
        return -1;

    _Static_assert(MAX_CPUS <= 64, "parked bitmask");
    u64 self_mpidr = mrs(MPIDR_EL1) & 0xffffff;
    u64 parked = 0;

    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (!smp_is_alive(cpu) || smp_get_mpidr(cpu) == self_mpidr)
            continue;
        struct kernel_park_slot *slot = &kernel_park[cpu];
        struct spin_table *target = &spin_table[cpu];
        memset(slot, 0, sizeof(*slot));
        dc_civac_range(slot, sizeof(*slot));
        target->args[0] = (u64)slot;
        target->args[1] = 0;
        target->args[2] = 0;
        target->args[3] = 0;
        parked |= BIT(cpu);
    }

    if (parked) {
        /*
         * One barrier for every core: finish cleaning the zeroed slots, and publish the arguments,
         * before any core can start and write its slot with the MMU off.
         */
        sysop("dsb sy");
        for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
            /* The callback deliberately never returns; wait for its MMU-off ACK below. */
            if (parked & BIT(cpu))
                spin_table[cpu].target = (u64)smp_kernel_park;
        }
        sysop("dsb sy");
        sysop("sev");

        u64 deadline = timeout_calculate(3000000);
        u64 pending = parked;
        do {
            /* Drop our cached copies and wait for that once per pass, not once per core. */
            for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
                if (pending & BIT(cpu))
                    dc_civac_range(&kernel_park[cpu], sizeof(kernel_park[cpu]));
            }
            sysop("dsb sy");
            for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
                if ((pending & BIT(cpu)) && kernel_park[cpu].ready)
                    pending &= ~BIT(cpu);
            }
            if (!pending)
                break;
        } while (!timeout_expired(deadline));

        for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
            if (parked & BIT(cpu))
                dc_civac_range(&kernel_park[cpu], sizeof(kernel_park[cpu]));
        }
        sysop("dsb sy");

        bool failed = false;
        for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
            if (!(parked & BIT(cpu)))
                continue;
            struct kernel_park_slot *slot = &kernel_park[cpu];
            u64 ready = slot->ready;
            /* A core can report at the deadline: read sctlr only after seeing ready. */
            sysop("dmb ld");
            if (ready != 1 || (slot->sctlr & 0x1005)) {
                failed = true;
                continue;
            }
            /* This is now a kernel park, no longer a pending Aura callback. */
            spin_table[cpu].target = 0;
            printf("SMP: CPU %d parked for Linux with MMU/cache off\n", cpu);
        }
        if (failed)
            return -1;
    }

    sysop("dsb sy");
    return 0;
}

/*
 * ADT reg omits MPIDR Aff2, the core class. Above cluster 0 it is 1 (the performance cluster of
 * an E/P chip, as on T8142). A boot core with a non-zero Aff2 gives it to every core of its own
 * cluster-type (T6050's M cores: 4).
 */
static u64 smp_guest_mpidr(int i)
{
    const struct cpu_info *cpu = &cpu_info[i];
    u64 aff2 = cpu->cluster ? 1 : 0, boot_aff2 = (boot_cpu_mpidr >> 16) & 0xff;
    u32 len = 0, boot_len = 0;

    if (boot_aff2 && boot_cpu_idx >= 0) {
        const char *type = adt_getprop(adt, cpu_nodes[i], "cluster-type", &len);
        const char *boot = adt_getprop(adt, cpu_nodes[boot_cpu_idx], "cluster-type", &boot_len);
        if (type && boot && len && boot_len && type[0] == boot[0])
            aff2 = boot_aff2;
    }
    /* Preserve Aff0, Aff1, and die bits from ADT reg (bit 11 on M1/M2 Ultra, bit 12 on T6050). */
    return (u64)(cpu->reg & 0xffff) | (aff2 << 16);
}

/*
 * The stock-SPTM guest's reset contract. A7 to M3 leave RVBAR writable on a powered-off secondary
 * core (and writing it clears RVBAR_LOCK, as smp_start_cpu() does); the ordinary SMP path writes
 * it only in smp_start_cpu() just before releasing a core, whereas here the guest performs
 * CPUSTART itself. Publish this image's vector now and read it back. A running core's locked RVBAR
 * is never written (a store to a running locked core takes an SError on T8122); on M4+,
 * smp_prepare_rvbar() checks or installs the locked-RVBAR relay.
 */
static int smp_prepare_guest_rvbar(const struct cpu_info *cpu)
{
    u64 target = (u64)_vectors_start;
    u64 rvbar = read64(cpu->impl_reg);

    if (!cpu_features->apple_sysregs_unlocked)
        return smp_prepare_rvbar(cpu);
    if ((rvbar & RVBAR_ADDR_UNLOCKED) == target && !(rvbar & RVBAR_LOCK))
        return 0;
    if ((rvbar & RVBAR_LOCK) && (read64(cpu->impl_reg + 0x100) & 0xff))
        return (rvbar & RVBAR_ADDR_UNLOCKED) == target ? 0 : -1;
    if (target & ~RVBAR_ADDR_UNLOCKED)
        return -1;
    write64(cpu->impl_reg, target);
    sysop("dsb sy");
    rvbar = read64(cpu->impl_reg);
    return !(rvbar & RVBAR_LOCK) && (rvbar & RVBAR_ADDR_UNLOCKED) == target ? 0 : -1;
}

/*
 * Under the virtualized SPTM every core enters the guest through a hardware reset, as natively:
 * XNU starts a core with PMGR CPUSTART, and a core that power-gates in idle or sleep comes back
 * the same way, at its iBoot-locked RVBAR, which must reach aura (sptm_virt_cpu_reset). So nothing
 * is started here: publish each core's reset stack by MPIDR (cpu_reset finds it with the MMU
 * off), make sure its RVBAR lands in aura, and clean the image to DRAM for MMU-off readers.
 */
int smp_prepare_guest_resets(void)
{
    int ready = 0;

    if (!smp_initialized)
        return -1;

    for (int i = 0; i < MAX_CPUS; i++) {
        struct cpu_info *cpu = &cpu_info[i];
        if (!cpu->valid)
            continue;
        u64 mpidr = smp_guest_mpidr(i);
        u64 rvbar = read64(cpu->impl_reg);
        int rc = 0;

        if (i == boot_cpu_idx) {
            if (smp_reset_stacks[i].mpidr != mpidr)
                printf("SMP-guest: boot cpu%d MPIDR 0x%lx, ADT-derived 0x%lx\n", i,
                       smp_reset_stacks[i].mpidr, mpidr);
        } else {
            if (!cpu_stack(i)) {
                printf("SMP-guest: cpu%d has no reset stack\n", i);
                continue;
            }
            smp_reset_stacks[i].mpidr = mpidr;
            smp_reset_stacks[i].stack = (u64)cpu_stack(i) + SECONDARY_STACK_SIZE;
            rc = smp_prepare_guest_rvbar(cpu);
            rvbar = read64(cpu->impl_reg);
        }
        /* A secondary must be powered off here: XNU's CPUSTART only resets a core that is
         * off, and one left running (an earlier stage's park loop) never reaches SPTM. */
        u64 state = read64(cpu->impl_reg + 0x100) & 0xff;
        printf("SMP-guest: cpu%d mpidr 0x%06lx rvbar 0x%lx%s -> %s, core state 0x%lx%s\n", i,
               smp_reset_stacks[i].mpidr, rvbar & RVBAR_ADDR, (rvbar & RVBAR_LOCK) ? " locked" : "",
               rc ? "UNREACHABLE (no relay)" : "aura", state,
               (i != boot_cpu_idx && state) ? " (RUNNING!)" : "");
        if (!rc)
            ready++;
    }

    /* Text/rodata, then data+bss. Not the stacks: the boot stack has an unmapped guard
     * page at _stack_top (a clean over [_base, _end) faults there), and no other core
     * reads another's stack. */
    dc_cvac_range((void *)_base, _rodata_end - (char *)_base);
    dc_cvac_range((void *)_data_start, _bss_end - _data_start);
    mmu_publish_secondary();
    sysop("dsb sy");
    return ready;
}

int smp_index_for_mpidr(u64 mpidr)
{
    mpidr &= 0xffffff;
    for (int i = 0; i < MAX_CPUS; i++)
        if (smp_reset_stacks[i].mpidr == mpidr && smp_reset_stacks[i].stack &&
            (i == boot_cpu_idx || cpu_info[i].valid))
            return i;
    return -1;
}

bool smp_cpu_valid(int cpu)
{
    return cpu >= 0 && cpu < MAX_CPUS && cpu_info[cpu].valid;
}

/* The memory a core's reset path writes with the MMU off: invalidate any line a previous
 * (cacheable) life of this core left in the cluster cache before it turns its MMU on. */
void smp_reset_stack_range(int cpu, u64 *base, u64 *size)
{
    if (cpu == boot_cpu_idx) {
        *base = (u64)_stack_top;
        *size = (u64)_stack_bot - (u64)_stack_top;
    } else {
        *base = (u64)cpu_stack(cpu);
        *size = cpu_stack(cpu) ? SECONDARY_STACK_SIZE : 0;
    }
}
