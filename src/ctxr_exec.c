/* SPDX-License-Identifier: MIT */

#include "ctxr_exec.h"
#include "cpu_regs.h"
#include "exception.h"
#include "fb.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#include "../build/execute_window.h" /* execute_window_expected(), data/execute-window.json */

/*
 * A boot object with no __TEXT_BOOT_EXEC (kcbz 0) runs without SPTM, but iBoot
 * leaves CTXR windows armed and locked on the secondary CPUs. At EL2 they can
 * then execute only inside those windows, so the OS has to run in one.
 */

bool ctxr_range(enum ctxr_range range, u64 *start, u64 *end)
{
    u64 lower = 0, upper = 0;
    int exc_before = exc_count;

    /* Only EL2 can see them. Not every chip has them, and reading one there faults. */
    if (!in_el2())
        return false;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    __asm__ volatile("" ::: "memory");
    switch (range) {
        case CTXR_RANGE_A:
            lower = mrs(SYS_IMP_APL_CTXR_A_LWR_EL1);
            upper = mrs(SYS_IMP_APL_CTXR_A_UPR_EL1);
            break;
        case CTXR_RANGE_B:
            lower = mrs(SYS_IMP_APL_CTXR_B_LWR_EL1);
            upper = mrs(SYS_IMP_APL_CTXR_B_UPR_EL1);
            break;
        case CTXR_RANGE_C:
            lower = mrs(SYS_IMP_APL_CTXR_C_LWR_EL1);
            upper = mrs(SYS_IMP_APL_CTXR_C_UPR_EL1);
            break;
        case CTXR_RANGE_D:
            lower = mrs(SYS_IMP_APL_CTXR_D_LWR_EL1);
            upper = mrs(SYS_IMP_APL_CTXR_D_UPR_EL1);
            break;
        case CTRR_RANGE_C:
            lower = mrs(SYS_IMP_APL_CTRR_C_LWR_EL1);
            upper = mrs(SYS_IMP_APL_CTRR_C_UPR_EL1);
            break;
        case CTRR_RANGE_D:
            lower = mrs(SYS_IMP_APL_CTRR_D_LWR_EL1);
            upper = mrs(SYS_IMP_APL_CTRR_D_UPR_EL1);
            break;
    }
    __asm__ volatile("" ::: "memory");
    exc_guard = GUARD_OFF;

    if (exc_count != exc_before || !lower || upper < lower || upper + SZ_4K < upper)
        return false;

    /*
     * A raw Stage 1 boot on T8140 leaves CTXR_A-D bounds populated (CTXR_D over the raw image)
     * while locking ACC_CTXR_*_CTL_EL2 at 0xc000000000000000 (lock bits [63:62] only, zero policy
     * bits), so secondaries are not confined. Treat a CTXR window with no policy bits set as
     * unarmed; if reading the CTL register itself faults after valid bounds were read, fail safe
     * as armed.
     */
    if (range != CTRR_RANGE_C && range != CTRR_RANGE_D) {
        const u64 acc_ctxr_ctl_lock_mask = 0xc000000000000000ULL;
        u64 ctl = 1;
        int ctl_exc = exc_count;

        exc_guard = GUARD_MARK | GUARD_SILENT;
        __asm__ volatile("" ::: "memory");
        switch (range) {
            case CTXR_RANGE_A:
                ctl = mrs(SYS_IMP_APL_ACC_CTXR_A_CTL_EL2);
                break;
            case CTXR_RANGE_B:
                ctl = mrs(SYS_IMP_APL_ACC_CTXR_B_CTL_EL2);
                break;
            case CTXR_RANGE_C:
                ctl = mrs(SYS_IMP_APL_ACC_CTXR_C_CTL_EL2);
                break;
            case CTXR_RANGE_D:
                ctl = mrs(SYS_IMP_APL_ACC_CTXR_D_CTL_EL2);
                break;
            case CTRR_RANGE_C:
            case CTRR_RANGE_D:
                break;
        }
        __asm__ volatile("" ::: "memory");
        exc_guard = GUARD_OFF;

        if (exc_count == ctl_exc && !(ctl & ~acc_ctxr_ctl_lock_mask))
            return false;
    }

    *start = lower;
    *end = upper + SZ_4K;
    return true;
}

static const u32 probe_insns[] = {
    0xd2800020, /* mov x0, #1 */
    0xd65f03c0, /* ret */
};

/*
 * A secondary that took the probe gets this long to answer, far more than two instructions
 * or a fault take. smp_call4() has already given it 1000 ms to take it.
 */
#define CTXR_PROBE_TIMEOUT_MS 500

/* The CPU still holding an unanswered probe, or -1. */
static int probe_stuck_cpu = -1;

/*
 * Nothing answered, so the question stays open for a later call. Say so once, and
 * what CTXR_D reads, since an OS started now runs outside any window on this CPU.
 */
static bool unprobed_warned;

static void ctxr_exec_warn_unprobed(const char *why)
{
    if (unprobed_warned)
        return;
    unprobed_warned = true;

    u64 lower, upper;

    if (ctxr_range(CTXR_RANGE_D, &lower, &upper))
        printf("CTXR exec: WARNING: %s, but CTXR_D is armed at [0x%lx, 0x%lx): the OS will run "
               "outside it, on this CPU only\n",
               why, lower, upper);
    else
        printf("CTXR exec: %s and CTXR_D is not armed: treating the machine as not confined\n",
               why);
}

/*
 * Whether the secondaries can execute only inside CTXR_D. The answer is the same on every chip:
 * any Mac whose iBoot entered a kcbz-0 boot object may leave the windows armed (first seen on
 * T8140, then T8142), whereas M1 to M3 and observed T8140 raw Stage 1 boots are not confined.
 *
 * An armed CTXR_D (bounds with policy bits enabled in ACC_CTXR_D_CTL_EL2, or an unreadable CTL
 * after valid bounds) is the answer itself, assuming the boot cluster's ACC_CTXR_*_CTL_EL2
 * represents the effective policy on the secondaries. It is read first, under an exception guard,
 * because a probe outside an armed window is exactly what can hang: a T6050 secondary that fetches
 * outside CTXR_D hangs instead of faulting. Only when CTXR_D is unarmed (including T8140 raw
 * Stage 1, which populates bounds with lock-only CTL) or its bounds are unreadable (M1 to M3 fault
 * on the read) is a secondary asked to run code outside the boot object.
 */
static const char *ctxr_exec_problem(void);

bool ctxr_exec_confined(void)
{
    static int confined = -1;
    u64 lower, upper;

    if (confined >= 0)
        return confined;

    int cpu;
    for (cpu = 0; cpu < MAX_CPUS; cpu++)
        if (cpu != boot_cpu_idx && smp_is_alive(cpu))
            break;

    if (ctxr_range(CTXR_RANGE_D, &lower, &upper)) {
        /*
         * The boot core runs outside CTXR_D now, but a reset brings it back like a secondary
         * (an S2R wake). With no secondary running and no window for the OS, the OS still
         * starts, outside the window, on the boot CPU alone.
         */
        if (cpu == MAX_CPUS && ctxr_exec_problem()) {
            ctxr_exec_warn_unprobed("no secondary is running");
            return false;
        }
        printf("CTXR exec: CTXR_D is armed at [0x%lx, 0x%lx): secondaries are confined at EL2%s\n",
               lower, upper,
               cpu == MAX_CPUS ? "; with no secondary running, the boot core's reset is too" : "");
        confined = 1;
        return true;
    }

    if (cpu == MAX_CPUS) {
        ctxr_exec_warn_unprobed("no secondary is running to probe");
        return false;
    }

    u32 *probe = memalign(SZ_16K, SZ_16K);
    if (!probe) {
        ctxr_exec_warn_unprobed("no memory to probe a secondary");
        return false;
    }
    memcpy(probe, probe_insns, sizeof(probe_insns));
    dc_cvau_range(probe, sizeof(probe_insns));
#ifdef ESP_STAGE2
    sysop("dsb ish");
#endif
    ic_ivau_range(probe, sizeof(probe_insns));
    sysop("dsb ish");
    sysop("isb");

    u64 ret = 0;
    exc_last_esr = 0;
    exc_guard = GUARD_RETURN | GUARD_SILENT;
    int err = smp_call1(cpu, probe, 0);
    if (!err)
        err = smp_wait_timed(cpu, &ret, CTXR_PROBE_TIMEOUT_MS);
    exc_guard = GUARD_OFF;

    if (err) {
        /* Not asked again: that could wait out the same timeout and lose another page. */
        confined = 0;
        /* The secondary may still run the probe later, so its page is not freed. */
        if (err == SMP_TIMEOUT) {
            /*
             * The call is still in the CPU's slot, and kboot never hands off with a call
             * pending, so the OS can't start this boot. ctxr_exec_os_may_start() stops it
             * before any device is handed over.
             */
            probe_stuck_cpu = cpu;
            fb_set_active(true);
            printf("\nCTXR exec: CPU %d did not take or did not answer the probe, and still holds "
                   "it.\n"
                   "  Not starting the OS.\n"
                   "  Hold the power button to shut down, then hold it again to choose another\n"
                   "  system.\n",
                   cpu);
            return false;
        }
        /*
         * A probe that was never sent says nothing about confinement. Treating it as confined
         * would refuse to boot a Mac that may have no window at all (M1 to M3), while booting
         * outside the window at worst leaves the confined secondaries offline.
         */
        printf("CTXR exec: CPU %d did not run the probe (%d); treating the secondaries as "
               "not confined\n",
               cpu, err);
        return false;
    }
    free(probe);

    confined = ret != 1;
    if (confined)
        printf("CTXR exec: CPU %d could not run the heap probe (ESR 0x%lx): secondaries are "
               "confined at EL2\n",
               cpu, exc_last_esr);
    return confined;
}

/*
 * The installer, the payload assembler and aurora-secboot choose a padded or an unpadded Stage 1
 * from data/execute-window.json before aura runs. The probe is the hardware's answer, so check the
 * file against it, once a boot. A confined chip the file leaves out is enrolled unpadded and can't
 * start an OS; a listed chip that is not confined is expected only under a raw or a proxy-only
 * boot object.
 */
static void ctxr_exec_check_expected(bool confined)
{
    static bool checked;
    bool expected = execute_window_expected(chip_id);

    if (checked)
        return;
    checked = true;
    if (confined && !expected)
        printf("CTXR exec: WARNING: chip 0x%x is confined but not in data/execute-window.json\n",
               chip_id);
    else if (!confined && expected)
        printf("CTXR exec: chip 0x%x is in data/execute-window.json but not confined\n", chip_id);
}

bool ctxr_exec_expected(void)
{
    return execute_window_expected(chip_id);
}

/*
 * aurora-installer pads the boot object of every chip that boots this way: 16 MiB
 * of __TEXT_EXEC for aura, then a 2 MiB aligned region of 128 MiB.
 *
 * The OS gets that region and no more, whatever the object armed. The part of
 * CTXR_D below it holds the device tree, the trust cache and this image with the
 * reset vector the secondaries are locked to. Any of CTXR_D above it stays reserved:
 * the OS does not pool it for code, and EL0 cannot execute there.
 */
#define CTXR_EXEC_AURA_SLOT   ((u64)16 * SZ_1M)
#define CTXR_EXEC_ALIGN       ((u64)2 * SZ_1M)
#define CTXR_EXEC_WINDOW_SIZE ((u64)128 * SZ_1M)

/*
 * A fixed window, for an OS that hibernates (kboot's hib=1).
 *
 * iBoot loads the boot object somewhere else on every boot. It draws a slide in 16 KiB steps and
 * keeps the object's physical address congruent to its virtual one modulo 32 MiB. The object's
 * first virtual address, 0xfffffe0007004000 in tools/macho_boot_object.py, is 0x1004000 into its
 * 32 MiB block, so what iBoot places for the object (device tree, trust cache, then the object)
 * starts at least 0x1004000 above the 32 MiB aligned start of RAM, and the object itself at most
 * 0x1ffc000 above that. The window above aura's slot moves with the object, and with the window
 * the kernel a loader places in it: an image saved on one boot would then not be where the next
 * boot's secondaries can execute.
 *
 * The fixed window is the part of CTXR_D every placement arms above aura's slot: from past the
 * slot of the highest placement to where CTXR_D ends in the lowest one. How far CTXR_D reaches
 * above aura's base is the object's own size, the same on every boot of one object, so the fixed
 * window is the same on every boot of it. Each boot checks the fixed window as the window above
 * aura's slot is checked. One that doesn't fit gets that window instead, and kboot then refuses
 * the hibernation layout.
 */
#define CTXR_EXEC_SLIDE_ALIGN   ((u64)SZ_32M)
#define CTXR_EXEC_OBJECT_VA_OFF ((u64)0x1004000) /* 0xfffffe0007004000 modulo 32 MiB */
#define CTXR_EXEC_OBJECT_IMAGE  ((u64)0x10000)   /* the raw image, 64 KiB into the object */
#define CTXR_EXEC_SLIDE_SPAN    ((u64)SZ_32M - SZ_16K)
#define CTXR_EXEC_FIXED_MIN     ((u64)64 * SZ_1M)

static bool window_checked;
static const char *window_problem;
static u64 window_base, window_size;
static bool fixed_requested, window_fixed;

static bool ranges_overlap(u64 start_a, u64 end_a, u64 start_b, u64 end_b)
{
    return start_a < end_b && end_a > start_b;
}

/*
 * Whether [start, end) holds something kboot keeps from the OS: the firmware RO range
 * where the chip sets one, the windows A to C, or what the secondaries can't write.
 */
static bool ctxr_exec_holds_ro_range(u64 start, u64 end)
{
    /* Windows A to C, then CTRR_C and CTRR_D, which kboot reads only with locked sysregs. */
    static const enum ctxr_range ranges[] = {CTXR_RANGE_A, CTXR_RANGE_B, CTXR_RANGE_C, CTRR_RANGE_C,
                                             CTRR_RANGE_D};
    size_t count = cpu_features->apple_sysregs_unlocked ? 3 : ARRAY_SIZE(ranges);
    u64 ro_start, ro_end;
    int status = memory_fw_ro_range(&ro_start, &ro_end);

    if (status < 0 || (status && ranges_overlap(ro_start, ro_end, start, end)))
        return true;
    for (size_t i = 0; i < count; i++)
        if (ctxr_range(ranges[i], &ro_start, &ro_end) &&
            ranges_overlap(ro_start, ro_end, start, end))
            return true;
    return false;
}

/* Why [start, end) can't be the OS window under CTXR_D [lower, armed_end), or NULL. */
static const char *ctxr_exec_window_unusable(u64 lower, u64 armed_end, u64 start, u64 end)
{
    if ((u64)_base < lower || (u64)_end > start || (u64)_base + CTXR_EXEC_AURA_SLOT > start)
        return "aura is not inside CTXR_D and its slot";
    if (armed_end < end)
        return "this Stage 1 did not arm a large enough window";
    if (ctxr_exec_holds_ro_range(start, end))
        return "a read-only firmware range is inside it";
    /* A chainloaded image ends with SEPFW and boot_args, so this also clears its payload. */
    if (boot_args_addr < end && boot_args_addr + SZ_16K > start)
        return "boot_args is inside it";
    /* The heap holds the device tree and the initrd the OS is about to read. */
    if (cur_boot_args.top_of_kernel_data < end)
        return "the heap starts inside it";
    return NULL;
}

/* This object's fixed window, or why it has none. Changes nothing. */
static const char *ctxr_exec_fixed_window(u64 armed_end, u64 *start, u64 *end)
{
    u64 ram = cur_boot_args.phys_base;
    u64 lo = ALIGN_UP(ram, CTXR_EXEC_SLIDE_ALIGN);
    u64 lowest = lo + CTXR_EXEC_OBJECT_VA_OFF + CTXR_EXEC_OBJECT_IMAGE;
    u64 highest = lowest + CTXR_EXEC_SLIDE_SPAN;
    u64 base = (u64)_base;

    if (!ram || lo < ram || highest < lo)
        return "the start of RAM is not known";
    if (armed_end <= base)
        return "CTXR_D ends below aura";
    /* Where iBoot put the object this boot, which the fixed window has to allow for: say it. */
    printf("CTXR exec: aura at 0x%lx = 0x%lx + 0x%lx, iBoot places it at +0x%lx to +0x%lx%s\n",
           base, lo, base - lo, lowest - lo, highest - lo,
           base < lowest || base > highest ? " (this boot is outside that)" : "");

    u64 s = ALIGN_UP(highest + CTXR_EXEC_AURA_SLOT, CTXR_EXEC_ALIGN);
    u64 e = ALIGN_DOWN(lowest + (armed_end - base), CTXR_EXEC_ALIGN);

    if (e > s + CTXR_EXEC_WINDOW_SIZE)
        e = s + CTXR_EXEC_WINDOW_SIZE;
    if (e < s + CTXR_EXEC_FIXED_MIN)
        return "the object is too small for a window every placement arms";
    *start = s;
    *end = e;
    return NULL;
}

/* Returns why there is no window to use, or NULL having set it. */
static const char *ctxr_exec_find_window(u64 *base, u64 *size)
{
    u64 lower = 0, armed_end = 0;
    u64 start = ALIGN_UP((u64)_base + CTXR_EXEC_AURA_SLOT, CTXR_EXEC_ALIGN);
    u64 end = start + CTXR_EXEC_WINDOW_SIZE;
    const char *why;

    if (ctxr_range(CTXR_RANGE_D, &lower, &armed_end))
        armed_end = ALIGN_DOWN(armed_end, SZ_16K);
    printf("CTXR exec: armed [0x%lx, 0x%lx)\n", lower, armed_end);
    if (armed_end <= lower)
        return "CTXR_D reads as empty";
    if (fixed_requested) {
        u64 fixed_start = 0, fixed_end = 0;

        why = ctxr_exec_fixed_window(armed_end, &fixed_start, &fixed_end);
        if (!why)
            why = ctxr_exec_window_unusable(lower, armed_end, fixed_start, fixed_end);
        if (why) {
            printf("CTXR exec: no fixed window (%s): the OS gets the one above aura\n", why);
        } else {
            window_fixed = true;
            start = fixed_start;
            end = fixed_end;
        }
    }
    why = ctxr_exec_window_unusable(lower, armed_end, start, end);
    if (why)
        return why;

    printf("CTXR exec: %s [0x%lx, 0x%lx); 0x%lx armed bytes above it stay reserved\n",
           window_fixed ? "fixed OS window" : "OS window", start, end, armed_end - end);
    *base = start;
    *size = end - start;
    return NULL;
}

/* Decided once a boot. Returns why there is no window to use, or NULL. */
static const char *ctxr_exec_problem(void)
{
    if (!window_checked) {
        window_checked = true;
        window_problem = ctxr_exec_find_window(&window_base, &window_size);
    }
    return window_problem;
}

bool ctxr_exec_window(u64 *base, u64 *size)
{
    if (!ctxr_exec_confined() || ctxr_exec_problem())
        return false;
    if (base)
        *base = window_base;
    if (size)
        *size = window_size;
    return true;
}

bool ctxr_exec_request_fixed_window(bool on)
{
    if (window_checked)
        return false;
    fixed_requested = on;
    return true;
}

bool ctxr_exec_window_is_fixed(void)
{
    return ctxr_exec_window(NULL, NULL) && window_fixed;
}

bool ctxr_exec_max_kernel_span(u64 *span)
{
    u64 lower = 0, armed_end = 0;

    *span = UINT64_MAX;
    if (!ctxr_range(CTXR_RANGE_D, &lower, &armed_end))
        return true;
    armed_end = ALIGN_DOWN(armed_end, SZ_16K);
    if (armed_end <= lower)
        return false;

    u64 start = ALIGN_UP((u64)_base + CTXR_EXEC_AURA_SLOT, CTXR_EXEC_ALIGN);
    u64 end = start + CTXR_EXEC_WINDOW_SIZE;
    if (fixed_requested) {
        u64 fixed_start = 0, fixed_end = 0;

        if (!ctxr_exec_fixed_window(armed_end, &fixed_start, &fixed_end) &&
            !ctxr_exec_window_unusable(lower, armed_end, fixed_start, fixed_end)) {
            start = fixed_start;
            end = fixed_end;
        }
    }
    if (ctxr_exec_window_unusable(lower, armed_end, start, end))
        return false;
    *span = end - start;
    return true;
}

bool ctxr_exec_os_may_start(void)
{
    bool confined = ctxr_exec_confined();

    /* ctxr_exec_confined() said why on the panel. */
    if (probe_stuck_cpu >= 0)
        return false;
    ctxr_exec_check_expected(confined);
    if (!confined || !ctxr_exec_problem())
        return true;

    /* Shown on the panel: this is where a user without a USB host ends up. */
    fb_set_active(true);
    printf("\nCTXR exec: the secondary CPUs can only run code in a window, and there is none for\n"
           "the OS: %s.\n"
           "  Not starting the OS. Enroll Stage 1 again through the Recovery step of the Aurora\n"
           "  installer, then boot this system again.\n"
           "  Hold the power button to shut down, then hold it again to choose another system.\n",
           ctxr_exec_problem());
    return false;
}
