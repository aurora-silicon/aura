/* SPDX-License-Identifier: MIT */

#include <assert.h>
#include <stdarg.h>

#include "utils.h"
#include "cpu_regs.h"
#include "iodev.h"
#include "smp.h"
#include "sptm_virt.h"
#include "types.h"
#include "vsprintf.h"
#include "wdt.h"
#if defined(AURA_WINDOWS) && defined(ESP_STAGE2)
#include "hv/windows/hv_logstrip.h"
#endif
#include "xnuboot.h"
#ifdef AURA_WINDOWS
#include "hv/windows/hv.h"
#include "hv/windows/hv_ahci_nvme.h"
#include "hv/windows/hv_exit_record.h"
#include "hv/windows/hv_gpu.h"
#include "hv/windows/hv_usb.h"
#include "nvme.h"
#endif

bool is_mac;

static char ascii(char s)
{
    if (s < 0x20)
        return '.';
    if (s > 0x7E)
        return '.';
    return s;
}

void hexdump(const void *d, size_t len)
{
    u8 *data;
    size_t i, off;
    data = (u8 *)d;
    for (off = 0; off < len; off += 16) {
        printf("%08lx  ", off);
        for (i = 0; i < 16; i++) {
            if ((i + off) >= len)
                printf("   ");
            else
                printf("%02x ", data[off + i]);
        }

        printf(" ");
        for (i = 0; i < 16; i++) {
            if ((i + off) >= len)
                printf(" ");
            else
                printf("%c", ascii(data[off + i]));
        }
        printf("\n");
    }
}

void regdump(u64 addr, size_t len)
{
    u64 i, off;
    for (off = 0; off < len; off += 32) {
        printf("%016lx  ", addr + off);
        for (i = 0; i < 32; i += 4) {
            printf("%08x ", read32(addr + off + i));
        }
        printf("\n");
    }
}

int snprintf(char *buffer, size_t size, const char *fmt, ...)
{
    va_list args;
    int i;

    va_start(args, fmt);
    i = vsnprintf(buffer, size, fmt, args);
    va_end(args);
    return i;
}

int debug_printf(const char *fmt, ...)
{
    va_list args;
    char buffer[512];
    static bool line_start = true;
    int prefix = 0, i;
    /* Each line carries the time since power-on, from the architectural counter. */
    if (line_start) {
        u64 freq = mrs(CNTFRQ_EL0);
        u64 us = freq ? mrs(CNTPCT_EL0) / (freq / 1000000) : 0;
        prefix = snprintf(buffer, sizeof(buffer), "[%3lu.%06lu] ", (unsigned long)(us / 1000000),
                          (unsigned long)(us % 1000000));
    }
    va_start(args, fmt);
#ifdef PACK_LOGS
    char message[LOG_CAP];
    fmt = log_format(fmt, &args, message);
#endif
    i = vsnprintf(buffer + prefix, sizeof(buffer) - prefix, fmt, args);
    va_end(args);
    i = min(i + prefix, (int)(sizeof(buffer) - 1));
    line_start = i > 0 && buffer[i - 1] == '\n';
    iodev_console_write(buffer, i);
    return i - prefix;
}

void __assert_fail(const char *assertion, const char *file, unsigned int line, const char *function)
{
    printf("Assertion failed: '%s' on %s:%d:%s\n", assertion, file, line, function);
    flush_and_reboot();
}

#ifdef AURA_WINDOWS
bool timer_windows_ready;
u64 timer_windows_offset;

/* Run once on the boot CPU before entering any guest. Probe with a bounded
 * iteration count: the clock being qualified cannot provide its own timeout. */
bool timer_prepare_windows(void)
{
    if (chip_id != T8142)
        return true;
    if (__atomic_load_n(&timer_windows_ready, __ATOMIC_ACQUIRE))
        return true;
    u64 frequency = mrs(CNTFRQ_EL0);
    if (frequency != 1000000000) {
        printf("timer: reject frequency freq=%lu expected=1000000000\n", frequency);
        return false;
    }
    /* Serialize every calibration read. On T8142 the plain read loop can
     * exhaust the iteration cap in less than the required millisecond. */
    sysop("isb");
    u64 first = mrs(CNTPCT_EL0);
    sysop("isb");
    u64 alias_first = mrs(SYS_IMP_APL_CNTVCT_ALIAS_EL0);
    sysop("isb");
    u64 after = mrs(CNTPCT_EL0);
    if (after < first || after - first > 10000) {
        printf("timer: reject first-bracket freq=%lu raw=%lu..%lu alias=%lu width=%lu\n", frequency,
               first, after, alias_first, after - first);
        return false;
    }
    u64 start = first + (after - first) / 2;
    u64 now = after;
    unsigned i;
    for (i = 0; i < 1000000; i++) {
        sysop("isb");
        now = mrs(CNTPCT_EL0);
        if (now < after) {
            printf("timer: reject poll-backward freq=%lu start=%lu now=%lu iteration=%u\n",
                   frequency, after, now, i);
            return false;
        }
        if (now - after >= 1000000)
            break;
    }
    if (i == 1000000) {
        printf("timer: reject iteration-limit freq=%lu start=%lu now=%lu elapsed=%lu "
               "required=1000000 iterations=%u\n",
               frequency, after, now, now - after, i);
        return false;
    }
    sysop("isb");
    first = mrs(CNTPCT_EL0);
    sysop("isb");
    u64 alias_last = mrs(SYS_IMP_APL_CNTVCT_ALIAS_EL0);
    sysop("isb");
    after = mrs(CNTPCT_EL0);
    if (after < first || after - first > 10000 || alias_last < alias_first) {
        printf("timer: reject last-bracket freq=%lu raw=%lu..%lu width=%lu "
               "alias=%lu..%lu iterations=%u\n",
               frequency, first, after, after - first, alias_first, alias_last, i);
        return false;
    }
    u64 elapsed = first + (after - first) / 2 - start;
    u64 alias_elapsed = timer_scale_alias(alias_last - alias_first);
    u64 error = elapsed > alias_elapsed ? elapsed - alias_elapsed : alias_elapsed - elapsed;
    if (error > elapsed / 100 + 20000) {
        printf("timer: reject rate freq=%lu elapsed=%lu alias_delta=%lu scaled=%lu "
               "error=%lu tolerance=%lu iterations=%u\n",
               frequency, elapsed, alias_last - alias_first, alias_elapsed, error,
               elapsed / 100 + 20000, i);
        return false;
    }
    /* Anchor to the upper bracket, not an assumed power-on epoch. The first
     * alias read is no earlier than this observed architectural counter. */
    timer_windows_offset = after - timer_scale_alias(alias_last);
    __atomic_store_n(&timer_windows_ready, true, __ATOMIC_RELEASE);
    return true;
}

#endif

void udelay(u32 d)
{
    u64 delay = ((u64)d) * mrs(CNTFRQ_EL0) / 1000000;
    u64 val = get_ticks();
    while ((get_ticks() - val) < delay)
        ;
    sysop("isb");
}

u64 ticks_to_msecs(u64 ticks)
{
    // NOTE: only accurate if freq is even kHz
    return ticks / (mrs(CNTFRQ_EL0) / 1000);
}

u64 ticks_to_usecs(u64 ticks)
{
    // NOTE: only accurate if freq is even MHz
    return ticks / (mrs(CNTFRQ_EL0) / 1000000);
}

u64 timeout_calculate(u32 usec)
{
    u64 delay = ((u64)usec) * mrs(CNTFRQ_EL0) / 1000000;
    return get_ticks() + delay;
}

bool timeout_expired(u64 timeout)
{
    bool expired = get_ticks() > timeout;
    sysop("isb");
    return expired;
}

#ifdef AURA_WINDOWS
static int guest_restart_cpu = -1;

void reboot_set_guest_restart(void)
{
    __atomic_store_n(&guest_restart_cpu, smp_id(), __ATOMIC_RELEASE);
}

static bool guest_restart_here(void)
{
    return __atomic_load_n(&guest_restart_cpu, __ATOMIC_ACQUIRE) == smp_id();
}
#endif

void flush_and_reboot(void)
{
#ifdef SPTM_VIRT
    /* With macOS running under aura a reset loses the evidence: park this CPU instead, and let
     * the rest of the system keep going. */
    if (sptm_virt_guest_live) {
        printf("aura: guest live -- NOT rebooting; cpu%d parked (MPIDR 0x%lx)\n", smp_id(),
               mrs(MPIDR_EL1));
        iodev_console_flush();
        while (1)
            sysop("wfe");
    }
#endif
#ifdef AURA_WINDOWS
    /*
     * The Windows personality's one reset path (PLAN 0.5): panic(), assert,
     * unhandled EL2 exceptions and hv_safe_reset() all end here.  A WD1 reset
     * must never follow writes NVMe has not committed, so shut aura's NVMe
     * session down first (a no-op without one); if that fails, or this is
     * re-entered (a panic inside the shutdown, a second CPU), park instead.
     */
    if (!guest_restart_here())
        hv_windows_exit_fault(HV_EXIT_RESET, (u64)__builtin_return_address(0), 0, 0, 0);
    static int entered;
    if (__atomic_fetch_add(&entered, 1, __ATOMIC_ACQ_REL)) {
        /*
         * A fault on the CPU that is restarting Windows, inside this very path: the guest closed
         * its disks before it asked, so finish the restart. Touch nothing else first.
         */
        if (guest_restart_here())
            wdt_reboot_retry();
        printf("reset re-entered; parking this CPU\n");
        goto park;
    }
    /* D4: an attached xHCI must not keep DMA-ing into guest RAM through a live DART. */
    hv_usb_emergency_stop();
    /* G1: no guest access reaches the GPU from here on (the GPU itself is not touched). */
    hv_gpu_emergency_stop();
#if defined(ESP_STAGE2)
    printf("reset: USB and GPU stopped; closing NVMe\n");
    hv_fb_logstrip_refresh();
#endif
    /*
     * D5: with the AHCI disk on the internal NVMe, its backend closes here: a bounded wait for
     * the controller lock, then the normal shutdown, or CC.SHN directly.  Without the backend
     * this is nvme_shutdown() as before.  Reset only once the controller confirmed it.
     */
    if (!hv_ahci_nvme_reset_close() && !guest_restart_here()) {
        printf("NVMe shutdown not confirmed: not resetting. Parking. Holding power to exit is a "
               "hard reset: the NVMe writes of this session may be lost or reordered, so restore "
               "the Windows partition from the image or check it (chkdsk from WinPE) before the "
               "next read-write session\n");
        goto park;
    }
    /* A guest that drove ANS itself (J514s): its controller, not an aura session, holds the cache. */
    if (!hv_guest_nvme_reset_close()) {
        if (guest_restart_here())
            printf("Guest NVMe controller shutdown not confirmed: parking until the restart's "
                   "backstop watchdog resets the Mac. The guest's last writes may be lost\n");
        else
            printf("Guest NVMe controller shutdown not confirmed: not resetting. Parking. Holding "
                   "power to exit is a hard reset: the guest's last writes may be lost\n");
        goto park;
    }
#if defined(ESP_STAGE2)
    printf("reset: NVMe closed; resetting\n");
    /* Hold fatal reasons on the panel only after USB, GPU, and NVMe DMA are stopped. */
    hv_fb_logstrip_fatal(hv_windows_trial_running() ? 0 : 60);
#endif
#endif
    iodev_console_flush();
#ifdef AURA_WINDOWS
    if (guest_restart_here())
        wdt_reboot_retry();
#endif
    reboot();
#ifdef AURA_WINDOWS
park:
    iodev_console_flush();
#if defined(ESP_STAGE2)
    hv_logstrip_force();
    hv_fb_logstrip_refresh();
#endif
    while (1)
        sysop("wfe");
#endif
}

void spin_init(spinlock_t *lock)
{
    lock->lock = -1;
    lock->count = 0;
}

void spin_lock(spinlock_t *lock)
{
    s64 tmp;
    s64 me = smp_id();
    if (__atomic_load_n(&lock->lock, __ATOMIC_ACQUIRE) == me) {
        lock->count++;
        return;
    }

#ifdef AURA_WINDOWS
    /*
     * T8152 carrier: wait without WFE. The hypervisor lock is taken while a guest's
     * SIMD/FP registers are live in hardware, a timer-woken WFI wipes them there
     * (Phase 3 measurement (a)), and a WFE that really sleeps is not measured yet.
     * Re-reading the lock is always a correct wait (Arm ARM: WFE is only a hint).
     */
    u64 no_wfe = chip_id == T8152;
#else
    u64 no_wfe = 0;
#endif

    __asm__ volatile("1:\n"
                     "mov\t%0, -1\n"
                     "2:\n"
                     "\tldaxr\t%0, %1\n"
                     "\tcmn\t%0, 1\n"
                     "\tbeq\t3f\n"
                     "\tldxr\t%0, %1\n"
                     "\tcmn\t%0, 1\n"
                     "\tbeq\t2b\n"
                     "\tcbnz\t%3, 1b\n"
                     "\twfe\n"
                     "\tb\t1b\n"
                     "3:"
                     "\tstxr\t%w0, %2, %1\n"
                     "\tcbnz\t%w0, 2b\n"
                     : "=&r"(tmp), "+m"(lock->lock)
                     : "r"(me), "r"(no_wfe)
                     : "cc", "memory");

    assert(__atomic_load_n(&lock->lock, __ATOMIC_RELAXED) == me);
    lock->count++;
}

void spin_unlock(spinlock_t *lock)
{
    s64 me = smp_id();
    assert(__atomic_load_n(&lock->lock, __ATOMIC_RELAXED) == me);
    assert(lock->count > 0);
    if (!--lock->count)
        __atomic_store_n(&lock->lock, -1L, __ATOMIC_RELEASE);
}

bool is_heap(void *addr)
{
    u64 p = (u64)addr;
    u64 top_of_kernel_data = (u64)cur_boot_args.top_of_kernel_data;
    u64 top_of_ram = cur_boot_args.mem_size + cur_boot_args.phys_base;

    return p > top_of_kernel_data && p < top_of_ram;
}

bool supports_arch_retention(void)
{
    return mrs(AIDR_EL1) & AIDR_EL1_ARCH_RETENTION;
}

/*
 * Whether aura programs SPRR on this core: when its feature set says so and, in an SPTM_VIRT build,
 * on every core that reports GXF. The virtualized SPTM needs aura's own GL2 (SPRR and GXF), which
 * iBoot leaves writable for a kcbz=0 boot object, whatever the core's other features.
 */
bool mmu_uses_sprr(void)
{
#ifdef SPTM_VIRT
    if (mrs(AIDR_EL1) & AIDR_EL1_GXF)
        return true;
#endif
    return cpu_features->mmu_sprr;
}

bool supports_gxf(void)
{
    return (mrs(AIDR_EL1) & AIDR_EL1_GXF) && mmu_uses_sprr();
}

bool supports_pan(void)
{
    return (mrs(ID_AA64MMFR1_EL1) >> 20) & 0xf;
}

// TODO: update mapping?
u64 top_of_memory_alloc(size_t size)
{
    static bool guard_page_inserted = false;
    cur_boot_args.mem_size -= ALIGN_UP(size, SZ_16K);
    u64 ret = cur_boot_args.phys_base + cur_boot_args.mem_size;

    if (!guard_page_inserted) {
        cur_boot_args.mem_size -= SZ_16K;
        guard_page_inserted = true;
    } else {
        // If the guard page was already there, move it down and allocate
        // above it -- this is accomplished by simply shifting the allocated
        // region by one page up.
        ret += SZ_16K;
    }

    return ret;
}

extern void _deep_wfi_helper(void);
void deep_wfi(void)
{
    u64 cyc_ovrd;
    const bool apple_sysregs_unlocked = cpu_features->apple_sysregs_unlocked;

    if (!supports_arch_retention()) {
        // A7 - A11 does not support state retention across deep WFI
        // i.e. CPU always ends up at rvbar after deep WFI
        sysop("wfi");
        return;
    }

    if (apple_sysregs_unlocked) {
        cyc_ovrd = mrs(SYS_IMP_APL_CYC_OVRD);
        msr(SYS_IMP_APL_CYC_OVRD, cyc_ovrd | CYC_OVRD_WFI_MODE(3));
    }

    _deep_wfi_helper();

    if (apple_sysregs_unlocked)
        msr(SYS_IMP_APL_CYC_OVRD, cyc_ovrd);
}

void cpu_sleep(bool deep)
{
    if (deep) {
        switch (cpu_features->sleep_mode) {
            case SLEEP_GLOBAL:
                reg_mask(SYS_IMP_APL_ACC_OVRD, ACC_OVRD_DIS_L2_FLUSH_ACC_SLEEP_MASK,
                         ACC_OVRD_PWR_DN_SRM(3) | ACC_OVRD_DIS_L2_FLUSH_ACC_SLEEP(2) |
                             ACC_OVRD_TRAIN_DOWN_LINK(3) | ACC_OVRD_POWER_DOWN_CPM(3) |
                             ACC_OVRD_DISABLE_PIO_ON_WFI_CPU | ACC_OVRD_DEEP_SLEEP);
                break;

            case SLEEP_LEGACY:
                reg_set(SYS_IMP_APL_ACC_CFG, ACC_CFG_DEEP_SLEEP);
                break;

            default:
                break;
        }
    } else {
        if (cpu_features->apple_sysregs_unlocked) {
            reg_mask(SYS_IMP_APL_CYC_OVRD, CYC_OVRD_FIQ_MODE_MASK | CYC_OVRD_IRQ_MODE_MASK,
                     CYC_OVRD_FIQ_MODE(2) | CYC_OVRD_IRQ_MODE(2));
        }
    }

    if (cpu_features->apple_sysregs_unlocked) {
        // disable wfi retention mode to allow deepest sleep states
        reg_mask(SYS_IMP_APL_CYC_OVRD, CYC_OVRD_WFI_MODE_MASK,
                 CYC_OVRD_WFI_MODE(3) | CYC_OVRD_DISABLE_WFI_RET);
    }

    // enter deep sleep
    while (1) {
        sysop("isb");
        sysop("wfi");
    }
}
