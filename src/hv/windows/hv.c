/* SPDX-License-Identifier: MIT */

#include "hv.h"
#include "adt.h"
#include "aic.h"
#include "assert.h"
#include "cpu_regs.h"
#include "cpufreq.h"
#include "ctxr_exec.h"
#include "dapf.h"
#include "display.h"
#include "exception.h"
#include "fb_capture.h"
#include "guest_diag.h"
#include "gxf.h"
#include "hv_ctxr.h"
#include "hv_fatal.h"
#include "hv_scanout.h"
#include "malloc.h"
#include "memory.h"
#include "mtp_handoff.h"
#include "nvme.h"
#include "pcie.h"
#include "serial_capture.h"
#include "smp.h"
#include "string.h"
#include "tick_deadline.h"
#include "usb.h"
#include "utils.h"
#include "xnuboot.h"

/* hv_vuart.c: guest serial bytes the secondary CDC could not take (the G5b status block). */
extern u64 vuart_tx_overruns;

#define HV_TICK_RATE              5000
#define HV_WINDOWS_IDLE_TICK_RATE 100
#define HV_SLOW_TICK_RATE         1
/*
 * How often a CPU parked in the EL2 guest-WFI wait re-checks for work.
 *
 * This exists because holding the guest's WFI at EL2 (T8142 has no writable
 * CYC_OVRD, so the wait cannot be left to the guest) changes what can wake the
 * core.  At EL1 a *virtual* interrupt ends a WFI; at EL2 it does not, and the
 * only thing left is a physical one -- which for an idle secondary means its
 * own tick, at HV_SLOW_TICK_RATE.  One hertz.
 *
 * Windows drives its scheduler off a 64 Hz timer, so every timed wait in the
 * guest was being stretched by up to a second.  Measured: idle cores waking
 * ~5.5 times a second, and WinPE progressing at 90 syscalls a second when the
 * same boot had earlier averaged 2200.  It booted, just far too slowly to
 * finish.
 *
 * 1 kHz puts the wakeup floor an order of magnitude below anything Windows asks
 * for.  The cost is bounded and small: this wait is entered from the `handled`
 * fast path in hv_exc_sync(), which does not take the big hypervisor lock, so
 * nine idle cores re-checking at 1 kHz contend with nothing.
 */
#define HV_WFI_WAKE_RATE 250

DECLARE_SPINLOCK(bhl);

void hv_enter_guest(u64 x0, u64 x1, u64 x2, u64 x3, void *entry);
void hv_exit_guest(void) __attribute__((noreturn));

extern char _hv_vectors_start[0];

u64 hv_tick_interval;
u64 hv_secondary_tick_interval;
u64 hv_wfi_wake_interval;

/* A WFI wake uses CNTHP too, but must not reset or impersonate its periodic deadline. */
static struct hv_tick_deadline hv_periodic_deadlines[MAX_CPUS];

int hv_pinned_cpu;
int hv_want_cpu;

/*
 * SError A/B (windows-m6/SERROR-INVESTIGATION.md).  Every T8152 SError so far (one at EL2,
 * three forwarded from the guest) was on the boot CPU, which is also the only CPU that runs
 * hv_tick() (the converter band, the CDC proxy link, the vUART, the tick's guest walks).
 * hv_tick_cpu_req moves that work to another CPU while that CPU is in the guest, so the next
 * SErrors say whether they follow the tick or stay on the boot CPU.  Unlike hv_pin_cpu() it
 * does not restrict which CPU may enter the proxy (hv_exc_proxy() is unchanged: any CPU's
 * exception still reaches the host), and hv_start() does not reset it.  -1, the default, is
 * the boot CPU: the carrier then behaves as before.
 */
static int hv_tick_cpu_req = -1;
static int hv_tick_cpu_last = -1; /* under bhl: the CPU of the last hv_tick() */

static bool hv_has_ecv;
static bool hv_should_exit[MAX_CPUS];
bool hv_started_cpus[MAX_CPUS];
u64 hv_cpus_in_guest;

/* The common clock uses the qualified T8142 alias in architectural timer
 * units, including the epoch used by the physical timer comparators. */
u64 hv_host_counter(void)
{
    return get_ticks();
}

/*
 * Set for the duration of hv_rendezvous().  hv_cpus_in_guest is cleared ONLY by
 * hv_exc_entry(), and hv_exc_sync()'s fast path -- the one that handles an
 * Apple IMPDEF MSR trap and returns straight to the guest -- deliberately skips
 * it.  A CPU taking those traps back to back therefore stays marked "in guest"
 * no matter how many it services, and a rendezvous requested by any other core
 * can never complete.  Measured on the J414s: CPU 0 runs the pure-AIC software
 * timer reflection, its breadcrumbs read `Sa#sSa#s` (two full fast-path turns,
 * no slow-path entry) while every other CPU ends in `F`, and the HV panics with
 * "Failed to rendezvous, missing CPUs: 0x1".  The fast path consults this flag
 * so it can take the slow round trip exactly when one is outstanding.
 */
u64 hv_rendezvous_pending;
u64 hv_pmccntr_fastpath_enabled;
u64 hv_saved_sp[MAX_CPUS];

struct hv_secondary_info_t {
    uint64_t hcr;
    uint64_t hacr;
    uint64_t vtcr, vttbr;
    uint64_t mdcr;
    uint64_t mdscr;
    uint64_t amx_ctl;
    uint64_t apvmkeylo, apvmkeyhi, apsts;
    uint64_t actlr_el2;
    uint64_t actlr_el1;
    uint64_t cnthctl;
    uint64_t sprr_config;
    uint64_t gxf_config;
    uint64_t agt_cnt_rdir_el1;
    uint64_t agt_cnt_rdir_el12;
};

static struct hv_secondary_info_t hv_secondary_info;
static u64 hv_secondary_regs[MAX_CPUS][4];

/*
 * Windows ARM64 owns x18 as its KPCR alias while Apple's host ABI reserves x18.
 * m1n1's exception assembly therefore preserves the guest register verbatim.
 * The remaining Apple-specific requirement is the CPU retention policy: mode 2
 * is the clock-gate-only WFI mode, and CYC_OVRD_DISABLE_WFI_RET must be clear.
 * That bit survives some secondary stop/start chains and, when set, hardware can
 * return from WFI with most of the guest register file lost. Enforce both parts
 * of the policy on every CPU before Windows runs.
 */
static void hv_configure_guest_wfi_mode(void)
{
    if (!cpu_features->apple_sysregs_unlocked)
        return;

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    const u64 mode = 2;
#else
    const u64 mode = 0;
#endif
    reg_mask(SYS_IMP_APL_CYC_OVRD, CYC_OVRD_WFI_MODE_MASK | CYC_OVRD_DISABLE_WFI_RET,
             CYC_OVRD_WFI_MODE(mode));
    sysop("isb");

    u64 value = mrs(SYS_IMP_APL_CYC_OVRD);
    printf("HV: guest WFI mode %lu retention %s on CPU %d (CYC_OVRD=0x%lx)\n",
           FIELD_GET(CYC_OVRD_WFI_MODE_MASK, value),
           value & CYC_OVRD_DISABLE_WFI_RET ? "disabled" : "enabled", smp_id(), value);
}

static bool hv_shutdown_failed;
static bool hv_windows_initialized;
static bool hv_windows_ready;
static bool hv_windows_entered;
static int hv_windows_exit_reason;
static bool hv_setup_pending[MAX_CPUS];
static u64 hv_windows_flags;
/* Explicit J813 E boot state; 0 keeps the firmware handoff state untouched. */
static u32 hv_windows_ecpu_state;
static u32 hv_windows_ecpu_khz;
static bool hv_windows_ecpu_attempted;

/*
 * Cross-CPU kicks.  The carrier was written for SoCs whose cpu_features
 * advertise Apple Fast IPIs.  T8152's features_m6 does not (not yet qualified
 * for aura, Phase 3 measurement (c)), and aura's smp_send_ipi() there is only
 * SEV, which does not interrupt a CPU that is running a guest.  So on T8152:
 *
 *  - by default the carrier polls: every guest CPU has a 1 kHz EL2 tick
 *    (hv_secondary_tick_interval, set in hv_init()) and the guest-WFI wait
 *    already wakes at HV_WFI_WAKE_RATE; each FIQ drains queued guest IPIs
 *    and vSGIs (hv_exc_fiq()).  IPI latency is at most about 1 ms;
 *  - with HV_WINDOWS_T8152_FAST_IPI (the launcher sets it only once (c)
 *    passed), the carrier sends real Fast IPIs itself.  cpu_features is left
 *    alone, so aura's own exception.c PMCR0 paths do not change.
 */
static bool hv_t8152_fast_ipi;
static bool hv_t8152_wfi;

/*
 * Carrier idle (trapped guest WFI, PSCI CPU_SUSPEND) never runs a real WFI at
 * EL2 on T8152: cpu_wfi_stateless() busy-polls for a pending interrupt instead
 * (as M1 did).  Phase 3 measurement (a) found WFI_WIPES (a timer-woken WFI
 * clears GPRs, NZCV and SIMD on every core type), so hv_windows_configure()
 * refuses HV_WINDOWS_T8152_WFI and this stays false.  The other WFI sites do
 * not apply on T8152: aura's dispatch loop is WFE-only there (smp.c wfe_mode,
 * smp_set_wfe_mode() cannot clear it), and a guest WFI always traps (TWI).
 */
bool hv_t8152_native_wfi(void)
{
    return hv_t8152_wfi;
}

/*
 * The guest's ACTLR_EL1, read and written from EL2. T8152 uses only the architectural
 * ACTLR_EL12 (hv_t8152_guest_actlr_*): there a write to the implementation-defined alias
 * is UNDEFINED at EL2 on every core type (Phase 3 measurement (h)). Other chips keep the
 * per-part choice they always had.
 */
u64 hv_guest_actlr_read(void)
{
    if (chip_id == T8152)
        return hv_t8152_guest_actlr_read();
    if (cpu_features->actlr_el2)
        return mrs(SYS_ACTLR_EL12);
    return mrs(SYS_IMP_APL_ACTLR_EL12);
}

void hv_guest_actlr_write(u64 value)
{
    if (chip_id == T8152) {
        hv_t8152_guest_actlr_write(value);
        return;
    }
    if (cpu_features->actlr_el2)
        msr(SYS_ACTLR_EL12, value);
    else
        msr(SYS_IMP_APL_ACTLR_EL12, value);
}

/*
 * The software GIC CPU interface (trapped ICC_* accesses, no list registers).
 * T8142 uses its own model (hv_handle_t8142_gic_cpuif).  T8152 always uses
 * one: Phase 3 measurement (f) found ICC_IAR1_EL1 and ICC_IGRPEN1_EL1 UNDEFINED
 * at EL1 in the carrier's own configuration and every ICC_* access but
 * ICC_SRE_EL1 trapping to EL2 under trap-all, on every core type, so the
 * hardware CPU interface path ("carrier") is not an option there
 * (hv_t8152_gic_claim in hv_exc.c).  hv_windows_configure() refuses a T8152
 * configuration that does not ask for it, so an older launcher cannot believe
 * it chose otherwise.
 */
bool hv_soft_gic_cpuif(void)
{
    return chip_id == T8142 || chip_id == T8152;
}

bool hv_fast_ipi(void)
{
    return cpu_features->fast_ipi || hv_t8152_fast_ipi;
}

void hv_kick_cpu(int cpu)
{
    if (chip_id == T8152 && hv_t8152_fast_ipi && cpu >= 0 && cpu < MAX_CPUS) {
        u64 mpidr = smp_get_mpidr(cpu);
        sysop("dsb sy");
        msr(SYS_IMP_APL_IPI_RR_GLOBAL_EL1, (mpidr & 0xff) | ((mpidr & 0xff00) << 8));
        return;
    }
    smp_send_ipi(cpu);
}

/*
 * Carrier resets (HV panic, unhandled guest exception, watchdog bark) name
 * their reason here and end in flush_and_reboot(), which under AURA_WINDOWS
 * is the personality's single reset path: the generic panic(), assert and
 * unhandled-EL2-exception paths reach it too.  A watchdog (WD1) reset must
 * never follow writes that NVMe has not committed, so:
 *
 *  - the guest never owns ANS here: on T8152 the stage-2 denylist keeps ANS
 *    and SART out of the guest (a future milestone that passes them through
 *    must make flush_and_reboot() shut the guest's controller down first);
 *  - flush_and_reboot() shuts aura's own NVMe session, if any, down first;
 *  - if that fails, or it is re-entered, the CPU parks instead.  A park
 *    loses nothing that a reset would not; it needs a power-button hold.
 *
 * PSCI SYSTEM_RESET does not come here: it returns 2 to the host proxy
 * (hv_windows_system_exit()), whose launcher then runs nvme_shutdown and
 * reboot (proxyclient/aura/windows.py windows_system_reset()).
 */
void hv_safe_reset(const char *why)
{
    printf("HV: reset requested: %s (NVMe shutdown first, else park)\n", why);
    flush_and_reboot();
}

static bool hv_windows_soft_gic_auto;

int hv_windows_configure(u64 flags)
{
    if (hv_windows_initialized ||
        ((hv_windows_flags & HV_WINDOWS_CPUFREQ) && !(flags & HV_WINDOWS_CPUFREQ)) ||
        flags & ~(HV_WINDOWS_GUEST_COMPAT | HV_WINDOWS_FB_SHADOW | HV_WINDOWS_SERIAL_CAPTURE |
                  HV_WINDOWS_SERIAL_CDC | HV_WINDOWS_MTP | HV_WINDOWS_CPUFREQ | HV_WINDOWS_TSO |
                  HV_WINDOWS_NESTED_EL2 | HV_WINDOWS_SOFT_GIC_TRAPALL |
                  HV_WINDOWS_T8152_FAST_IPI | HV_WINDOWS_T8152_SOFT_GIC | HV_WINDOWS_T8152_WFI |
                  HV_WINDOWS_T8152_AHCI |
                  HV_WINDOWS_T8152_USB | HV_WINDOWS_T8152_INPUT | HV_WINDOWS_T8152_SCANOUT))
        return -1;
    if ((flags & (HV_WINDOWS_NESTED_EL2 | HV_WINDOWS_SOFT_GIC_TRAPALL)) && chip_id != T8142)
        return -1;
    bool soft_gic_auto = false;
    if ((flags & HV_WINDOWS_NESTED_EL2) && !(flags & HV_WINDOWS_SOFT_GIC_TRAPALL)) {
        flags |= HV_WINDOWS_SOFT_GIC_TRAPALL;
        soft_gic_auto = true;
    }
    if ((flags & (HV_WINDOWS_T8152_FAST_IPI | HV_WINDOWS_T8152_SOFT_GIC | HV_WINDOWS_T8152_WFI |
                  HV_WINDOWS_T8152_AHCI | HV_WINDOWS_T8152_USB | HV_WINDOWS_T8152_INPUT |
                  HV_WINDOWS_T8152_SCANOUT)) &&
        chip_id != T8152)
        return -1;
    /* D1: the AHCI disk's SPI is delivered only by the software GIC CPU interface. */
    if ((flags & HV_WINDOWS_T8152_AHCI) && !(flags & HV_WINDOWS_T8152_SOFT_GIC))
        return -1;
    /* D4: the USB line too, and only on J804 (the port table is J804's). */
    if ((flags & HV_WINDOWS_T8152_USB) &&
        (!(flags & HV_WINDOWS_T8152_SOFT_GIC) || board_id != 0x22))
        return -1;
    /* I0: the input SPI too, J804 only (Mu's INP0 is a J804 table). */
    if ((flags & HV_WINDOWS_T8152_INPUT) &&
        (!(flags & HV_WINDOWS_T8152_SOFT_GIC) || board_id != 0x22))
        return -1;
    /* G6-S: its SPI needs the software GIC, its frames the BGRA shadow; J804 only (Mu's GPU0). */
    if ((flags & HV_WINDOWS_T8152_SCANOUT) &&
        (!(flags & HV_WINDOWS_T8152_SOFT_GIC) || !(flags & HV_WINDOWS_FB_SHADOW) ||
         board_id != 0x22))
        return -1;
    if (chip_id == T8152 && !(flags & HV_WINDOWS_T8152_SOFT_GIC)) {
        printf("HV: T8152: the hardware GIC CPU interface path is refused (measurement (f): "
               "GIC_CPUIF_UNDEF); use --windows-gic-cpuif software\n");
        return -1;
    }
    if (flags & HV_WINDOWS_T8152_WFI) {
        /*
         * Measurement (a) on J804: a timer-woken WFI clears the GPRs, NZCV and the SIMD
         * registers on E, P and M cores (WFI_WIPES).  cpu_wfi_stateless() saves only
         * x18-x30 around it, and the guest's SIMD/FP registers are live in hardware while
         * the carrier waits, so this mode would corrupt the guest.  Idle polls instead.
         */
        printf("HV: T8152: real WFI at EL2 refused: WFI does not preserve state on T8152 "
               "(measurement (a): WFI_WIPES); use --windows-wfi poll\n");
        return -1;
    }
    if ((flags & HV_WINDOWS_SERIAL_CDC) &&
        ((flags & HV_WINDOWS_SERIAL_CAPTURE) || uartproxy_iodev < IODEV_USB0 ||
         uartproxy_iodev >= IODEV_USB0 + USB_IODEV_COUNT))
        return -1;
    if ((flags & HV_WINDOWS_GUEST_COMPAT) && !hv_absent_pmuv3())
        return -1;
    if ((flags & HV_WINDOWS_CPUFREQ) &&
        !((chip_id == T8142 && board_id == 0x24) || (chip_id == T6031 && board_id == 0x46)))
        return -1;
    if ((flags & HV_WINDOWS_MTP) &&
        !((chip_id == T8142 && board_id == 0x24) || (chip_id == T6031 && board_id == 0x46)))
        return -1;
    if ((flags & HV_WINDOWS_SERIAL_CAPTURE) && !hv_windows_serial_available())
        return -1;
    hv_windows_flags = flags;
    hv_windows_soft_gic_auto = soft_gic_auto;
    hv_t8152_fast_ipi = flags & HV_WINDOWS_T8152_FAST_IPI;
    hv_t8152_wfi = flags & HV_WINDOWS_T8152_WFI;
    if (flags & HV_WINDOWS_T8152_AHCI)
        hv_ahci_enable();
    if (flags & HV_WINDOWS_T8152_USB)
        hv_usb_enable();
    if (flags & HV_WINDOWS_T8152_INPUT)
        hv_input_enable();
    if (flags & HV_WINDOWS_T8152_SCANOUT)
        hv_scanout_enable();
    return 0;
}

int hv_windows_configure_ecpu(u64 state, u64 khz)
{
    /* One request per resident, before initialization, bound to the ADT table entry. */
    if (hv_windows_initialized || hv_windows_ecpu_state || chip_id != T8142 || board_id != 0x24 ||
        state > 31 || !khz || khz != cpufreq_t8142_ecpu_khz(state))
        return -1;
    hv_windows_ecpu_state = state;
    hv_windows_ecpu_khz = khz;
    return 0;
}

/*
 * T8142 and T8152 both lack the architectural PMUv3 register bank.  An EL1 access is an
 * undefined instruction taken straight to EL1 (ESR_EL1 0x02000000): MDCR_EL2.TPM never sees
 * it.  Measured on T8152 in M3 run 1 (2026-11-16): bootmgr's "mrs x9, PMCCNTR_EL0" (0xd53b9d09)
 * faulted that way (ESR_EL1 0x02000000) with MDCR_EL2 0x60 set.  Everything that recovers those accesses keys on
 * this, so the two chips cannot drift apart.
 */
bool hv_absent_pmuv3(void)
{
    return chip_id == T8142 || chip_id == T8152;
}

bool hv_windows_guest_compat_enabled(void)
{
    return (hv_windows_flags & HV_WINDOWS_GUEST_COMPAT) != 0;
}

bool hv_windows_serial_capture_enabled(void)
{
    return (hv_windows_flags & HV_WINDOWS_SERIAL_CAPTURE) != 0;
}

bool hv_windows_serial_cdc_enabled(void)
{
    return (hv_windows_flags & HV_WINDOWS_SERIAL_CDC) != 0;
}

bool hv_windows_mtp_enabled(void)
{
    return (hv_windows_flags & HV_WINDOWS_MTP) != 0;
}

bool hv_windows_cpufreq_owned(void)
{
    // Configuration cannot be changed after initialization. Keep ownership
    // through debug pauses and terminal drain; a fresh resident releases it.
    // An explicit E boot state closes host requests too, so nothing undoes it.
    return (hv_windows_flags & HV_WINDOWS_CPUFREQ) != 0 || hv_windows_ecpu_state != 0;
}

bool hv_windows_tso_enabled(void)
{
    return (hv_windows_flags & HV_WINDOWS_TSO) != 0;
}

bool hv_windows_nested_el2_enabled(void)
{
    return (hv_windows_flags & HV_WINDOWS_NESTED_EL2) != 0;
}

void hv_windows_disable_nested_el2(void)
{
    hv_windows_flags &= ~HV_WINDOWS_NESTED_EL2;
    if (hv_windows_soft_gic_auto) {
        hv_windows_flags &= ~HV_WINDOWS_SOFT_GIC_TRAPALL;
        hv_windows_soft_gic_auto = false;
    }
}

bool hv_windows_soft_gic_trapall_enabled(void)
{
    return (hv_windows_flags & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0;
}

bool hv_windows_guest_entered(void)
{
    return hv_windows_entered;
}

bool hv_windows_can_prepare_device(void)
{
    return hv_windows_ready && !hv_windows_entered && !hv_shutdown_failed;
}

void hv_windows_quarantine(void)
{
    hv_windows_ready = false;
    printf("HV: device handoff failed; reload Aura before guest entry\n");
}

static int hv_join_cpus(void)
{
    int ret = 0;
    spin_lock(&bhl);
    for (int i = 0; i < MAX_CPUS; i++)
        __atomic_store_n(&hv_should_exit[i], true, __ATOMIC_RELEASE);
    spin_unlock(&bhl);

    if (hv_wdt_stop()) {
        printf("HV: watchdog CPU did not stop; returning to proxy\n");
        ret = -1;
    }

    for (int i = 0; i < MAX_CPUS; i++) {
        if (i == boot_cpu_idx)
            continue;
        spin_lock(&bhl);
        bool started = hv_started_cpus[i] || hv_setup_pending[i];
        spin_unlock(&bhl);
        if (!started)
            continue;
        printf("HV: Waiting for CPU %d to exit\n", i);
        if (smp_wait(i, NULL)) {
            printf("HV: CPU %d did not exit; returning to proxy\n", i);
            ret = -1;
        } else {
            spin_lock(&bhl);
            hv_started_cpus[i] = false;
            hv_setup_pending[i] = false;
            spin_unlock(&bhl);
        }
    }
    hv_shutdown_failed = ret != 0;
    return ret;
}

struct hv_ctxr_desc {
    enum ctxr_range kind;
    const char *name;
};

static const struct hv_ctxr_desc hv_ctxr_all[] = {
    {CTXR_RANGE_A, "CTXR_A"}, {CTXR_RANGE_B, "CTXR_B"}, {CTXR_RANGE_C, "CTXR_C"},
    {CTXR_RANGE_D, "CTXR_D"}, {CTRR_RANGE_C, "CTRR_C"}, {CTRR_RANGE_D, "CTRR_D"},
};

static bool hv_ctxr_d_enforced;

/* Runs on a secondary CPU (MMU off) to read its actual CTXR_D_CTL_EL1 state:
 * iBoot leaves the boot CPU's CTXR_D_CTL_EL1 zero even when secondaries are
 * confined, and leaves non-zero CTXR_D_LWR/UPR bounds in RAW mode even when
 * secondary enforcement is off. */
static u64 hv_secondary_read_ctxr_d_ctl(void)
{
    u64 ctl = 0;
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    ctl = mrs(SYS_IMP_APL_CTXR_D_CTL_EL1);
    exc_guard = saved;
    if (exc_count != before)
        return 0;
    return ctl;
}

#define ACTLR_EL1_EnTSO BIT(1)

static void hv_windows_enable_tso(void)
{
    if (!hv_windows_tso_enabled())
        return;

    u64 aidr = mrs(AIDR_EL1);
    if (!(aidr & AIDR_EL1_TSO)) {
        printf("HV: TSO requested but AIDR_EL1=0x%lx lacks TSO bit\n", aidr);
        return;
    }

    u64 before = cpu_features->actlr_el2 ? mrs(SYS_ACTLR_EL12) : mrs(SYS_IMP_APL_ACTLR_EL12);
    u64 target = before | ACTLR_EL1_EnTSO;

    if (target != before) {
        if (cpu_features->actlr_el2)
            msr(SYS_ACTLR_EL12, target);
        else
            msr(SYS_IMP_APL_ACTLR_EL12, target);
        sysop("dsb sy");
        sysop("isb");
    }

    u64 after = cpu_features->actlr_el2 ? mrs(SYS_ACTLR_EL12) : mrs(SYS_IMP_APL_ACTLR_EL12);
    if (after & ACTLR_EL1_EnTSO) {
        printf("HV: TSO enabled (AIDR_EL1=0x%lx ACTLR_EL12=0x%lx -> 0x%lx)\n", aidr, before, after);
    } else {
        printf("HV: WARNING: TSO bit did not stick (AIDR_EL1=0x%lx ACTLR_EL12=0x%lx -> 0x%lx); "
               "enroll a kcbz=0 Mach-O Stage 1 to unlock ACTLR_EL1\n",
               aidr, before, after);
    }
}

static void hv_windows_log_boot_ctxr(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(hv_ctxr_all); i++) {
        u64 lo = 0, hi = 0;
        if (!ctxr_range(hv_ctxr_all[i].kind, &lo, &hi))
            continue;
        printf("HV: %s bounds [0x%lx, 0x%lx)\n", hv_ctxr_all[i].name, lo, hi);
    }

    if (chip_id == T8142 || chip_id == T6030 || chip_id == T6031 || chip_id == T6032 ||
        chip_id == T6034) {
        u64 aidr = mrs(AIDR_EL1);
        u64 actlr_el2 = mrs(ACTLR_EL2);
        u64 actlr_el12 =
            cpu_features->actlr_el2 ? mrs(SYS_ACTLR_EL12) : mrs(SYS_IMP_APL_ACTLR_EL12);
        u64 hacr = 0;
        int before = exc_count;
        enum exc_guard_t saved = exc_guard;
        exc_guard = GUARD_MARK | GUARD_SILENT;
        hacr = mrs(HACR_EL2);
        exc_guard = saved;
        if (exc_count == before)
            printf("HV: chip 0x%x boot sysregs: AIDR_EL1=0x%lx(TSO=%d) ACTLR_EL2=0x%lx "
                   "ACTLR_EL12=0x%lx(EnTSO=%d) HACR_EL2=0x%lx\n",
                   chip_id, aidr, (int)!!(aidr & AIDR_EL1_TSO), actlr_el2, actlr_el12,
                   (int)!!(actlr_el12 & ACTLR_EL1_EnTSO), hacr);
        else
            printf("HV: chip 0x%x boot sysregs: AIDR_EL1=0x%lx(TSO=%d) ACTLR_EL2=0x%lx "
                   "ACTLR_EL12=0x%lx(EnTSO=%d) HACR_EL2=<locked>\n",
                   chip_id, aidr, (int)!!(aidr & AIDR_EL1_TSO), actlr_el2, actlr_el12,
                   (int)!!(actlr_el12 & ACTLR_EL1_EnTSO));
    }
}

extern char _data_start[], _bss_end[];

/*
 * Check whether CTRR_D locks EL2 writable data/bss and whether CTXR_D
 * confinement is active on secondaries (kcbz=0 Mach-O vs RAW Stage 1).
 *
 * When CTXR_D covers _base (kcbz=0 Mach-O), check code confinement before
 * issuing any secondary call so an unpadded Stage 1 fails cleanly without
 * risking a secondary fault or hang on out-of-window fetches. When CTXR_D
 * excludes _base (RAW Stage 1, where iBoot leaves [ADT, _base) in CTXR_D),
 * read CTXR_D_CTL_EL1 on a running secondary and check the active rule bits.
 */
static bool hv_windows_check_el2_ctxr(void)
{
    u64 ctrr_d_lo = 0, ctrr_d_hi = 0;
    if (ctxr_range(CTRR_RANGE_D, &ctrr_d_lo, &ctrr_d_hi) &&
        !hv_ctxr_el2_data_writable((u64)_data_start, (u64)_bss_end, true, ctrr_d_lo, ctrr_d_hi)) {
        printf("HV: CTRR_D [0x%lx, 0x%lx) covers EL2 writable data/bss [0x%lx, 0x%lx); "
               "secondary stores will fault -- run 'bputil -nc' in 1TR Recovery and re-enroll\n",
               ctrr_d_lo, ctrr_d_hi, (u64)_data_start, (u64)_bss_end);
        return false;
    }

    u64 ctxr_d_lo = 0, ctxr_d_hi = 0;
    bool has_ctxr_d = ctxr_range(CTXR_RANGE_D, &ctxr_d_lo, &ctxr_d_hi);
    hv_ctxr_d_enforced = false;

    if (!has_ctxr_d)
        return true;

    int probe_cpu = -1;
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu != boot_cpu_idx && smp_is_alive(cpu)) {
            probe_cpu = cpu;
            break;
        }
    }

    bool base_in_ctxr_d = hv_ctxr_addr_in_range((u64)_base, true, ctxr_d_lo, ctxr_d_hi);
    if (base_in_ctxr_d) {
        hv_ctxr_d_enforced = true;
        if (!hv_ctxr_el2_code_confined((u64)_base, (u64)_rodata_end, true, ctxr_d_lo, ctxr_d_hi)) {
            printf("HV: EL2 code [0x%lx, 0x%lx) lies outside enforced CTXR_D [0x%lx, 0x%lx); "
                   "enroll a Stage 1 Mach-O with >=16 MiB __TEXT_EXEC\n",
                   (u64)_base, (u64)_rodata_end, ctxr_d_lo, ctxr_d_hi);
            return false;
        }
        if (probe_cpu >= 0) {
            u64 sec_ctl = 0;
            int rc = smp_call4(probe_cpu, hv_secondary_read_ctxr_d_ctl, 0, 0, 0, 0);
            if (!rc)
                rc = smp_wait_timed(probe_cpu, &sec_ctl, 1000);
            if (!rc)
                printf("HV: secondary CPU %d CTXR_D_CTL_EL1=0x%lx (enforced)\n", probe_cpu,
                       sec_ctl);
            else
                printf("HV: secondary CPU %d CTXR_D_CTL_EL1 query failed (%d)\n", probe_cpu, rc);
        }
        if ((u64)_end > ctxr_d_hi)
            printf("HV: note: EL2 image data/bss end 0x%lx extends past CTXR_D 0x%lx (code fits)\n",
                   (u64)_end, ctxr_d_hi);
        return true;
    }

    if (probe_cpu < 0)
        return true;

    u64 sec_ctl = 0;
    int rc = smp_call4(probe_cpu, hv_secondary_read_ctxr_d_ctl, 0, 0, 0, 0);
    if (!rc)
        rc = smp_wait_timed(probe_cpu, &sec_ctl, 1000);
    if (rc) {
        printf("HV: secondary CPU %d CTXR_D_CTL_EL1 query failed (%d)\n", probe_cpu, rc);
        return false;
    }

    hv_ctxr_d_enforced = hv_ctxr_d_is_enforced((u64)_base, true, ctxr_d_lo, ctxr_d_hi, sec_ctl);
    printf("HV: secondary CPU %d CTXR_D_CTL_EL1=0x%lx (%s)\n", probe_cpu, sec_ctl,
           hv_ctxr_d_enforced ? "enforced" : "unconfined");

    if (!hv_ctxr_el2_code_confined((u64)_base, (u64)_rodata_end, hv_ctxr_d_enforced, ctxr_d_lo,
                                   ctxr_d_hi)) {
        printf("HV: EL2 code [0x%lx, 0x%lx) lies outside enforced CTXR_D [0x%lx, 0x%lx); "
               "enroll a Stage 1 Mach-O with >=16 MiB __TEXT_EXEC\n",
               (u64)_base, (u64)_rodata_end, ctxr_d_lo, ctxr_d_hi);
        return false;
    }
    return true;
}

/*
 * Verify the Windows EL1/EL0 guest RAM window stays strictly clear of armed
 * CTRR_C..D (secondary read-only ranges) and, when CTXR_D is enforced, clear
 * of CTXR_A..D (where EL1/EL0 instruction fetches trap with ESR 0x8200000c).
 */
static bool hv_windows_check_guest_ctxr(const struct boot_args *gba)
{
    if (!gba || !gba->mem_size || gba->phys_base > UINT64_MAX - gba->mem_size) {
        printf("HV: invalid guest boot_args RAM bounds\n");
        return false;
    }
    for (size_t i = 0; i < ARRAY_SIZE(hv_ctxr_all); i++) {
        bool is_ctrr = hv_ctxr_all[i].kind == CTRR_RANGE_C || hv_ctxr_all[i].kind == CTRR_RANGE_D;
        if (!is_ctrr && !hv_ctxr_d_enforced)
            continue;
        u64 lo = 0, hi = 0;
        bool armed = ctxr_range(hv_ctxr_all[i].kind, &lo, &hi);
        if (!hv_ctxr_guest_ram_clear(gba->phys_base, gba->mem_size, armed, lo, hi)) {
            printf("HV: guest RAM [0x%lx, 0x%lx) overlaps %s [0x%lx, 0x%lx); "
                   "refusing guest entry\n",
                   gba->phys_base, gba->phys_base + gba->mem_size, hv_ctxr_all[i].name, lo, hi);
            return false;
        }
    }
    return true;
}

static bool handle_zero_page_read(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    if (write || addr >= 0x1000)
        return false;
    /*
     * Windows GetSystemFirmwareTable('ACPI', 'FACS', ...) maps physical
     * address 0 via MmMapIoSpace when HW-reduced ARM64 FADT sets
     * FIRMWARE_CTRL = 0 and probes the 4-byte signature. Return zero on reads
     * in page 0 (never matching "FACS") while continuing to trap writes and
     * higher offsets so NULL-PA bugs still surface.
     */
    static u32 logged = 0;
    if (logged < 4) {
        logged++;
        printf("HV: RAZ read at IPA 0x%lx (ELR=0x%lx, width=%d)\n", addr, ctx->elr, 1 << width);
    }
    memset(val, 0, 1UL << width);
    return true;
}

int hv_init(void)
{
    /*
     * The J804 proxy path never initializes the AIC (aura-pr70 238a4432 does
     * the same in sptm_virt_enter()).  T8152 has no qualified Fast IPI yet;
     * it polls instead (see hv_kick_cpu()).
     */
    if (chip_id == T8152 && !aic)
        aic_init();
    if (!is_mac || !aic || !(cpu_features->fast_ipi || chip_id == T8152)) {
        printf("HV: this CPU/interrupt controller lacks the Windows backend prerequisites\n");
        return -1;
    }
    if (chip_id == T8152 && hv_t8152_preflight() < 0)
        return -1;
    if (hv_shutdown_failed && hv_join_cpus())
        return -1;
    /* Device and guest state is single-session; reload Aura before another boot. */
    if (hv_windows_initialized) {
        printf("HV: reload the Windows personality before another session\n");
        return -1;
    }
    if (!timer_prepare_windows()) {
        printf("HV: T8142 counter frequency/rate qualification failed\n");
        return -1;
    }
    hv_windows_initialized = true;
    /* Peripheral handoffs are selected explicitly by the Windows profile. */

    pcie_shutdown();
#if defined(ENABLE_NATIVE_AIC_PASSTHROUGH) && defined(ENABLE_J414S_WINDOWS_USB_HOST_HANDOFF)
    /*
     * The internal PHY host signal does not control connector VBUS.  Put each
     * unused J414s CD3217/TPS6598x policy controller into its source-preferred
     * dual-role configuration while its IRQs are still masked.  The exact
     * proxy-selected controller remains untouched.
     */
    if (platform_is_j414s())
        usb_hpm_handoff_host(uartproxy_iodev);
#endif
    // Make sure we wake up DCP if we put it to sleep, just quiesce it to match ADT
    if (display_is_external && display_start_dcp() >= 0)
        display_shutdown(DCP_QUIESCED);
    // On T8142 and T6031, cleanly stop any non-proxy USB CDC gadget and park
    // its DWC3 reset+clamped on DUMMY in host USB2 state before restoring HPM
    // IRQs and handing control to Mu/Windows.
    if (chip_id == T8142 || chip_id == T6031 || chip_id == T6034)
        usb_release_non_proxy_for_guest(uartproxy_iodev);
    // On T6031 (J516c), iBoot leaves dart-aop's DAPF uninitialized; program it
    // from ADT dapf-instance-0 before handing control to Mu/Windows.
    if (chip_id == T6031 && adt_path_offset(adt, "/arm-io/dart-aop") >= 0) {
        if (dapf_init("/arm-io/dart-aop", 1) < 0)
            printf("HV: T6031: warning: dapf_init(/arm-io/dart-aop) failed\n");
    }
    // On T6031 (J516c), iBoot leaves multi-encoder dart-ave0/dart-ave1 DAPF
    // filters uninitialized; program each preloaded encoder's DAPF from ADT
    // before handing control to Mu/Windows.
    if (chip_id == T6031) {
        static const char *const ave_nodes[] = { "/arm-io/ave0", "/arm-io/ave1" };
        static const char *const ave_darts[] = { "/arm-io/dart-ave0", "/arm-io/dart-ave1" };
        for (size_t i = 0; i < 2; i++) {
            int anode = adt_path_offset(adt, ave_nodes[i]);
            u32 preloaded = 0;
            if (anode < 0 || !ADT_GETPROP(adt, anode, "pre-loaded", &preloaded) || !preloaded)
                continue;
            if (adt_path_offset(adt, ave_darts[i]) >= 0 && dapf_init(ave_darts[i], 3) < 0)
                printf("HV: T6031: warning: dapf_init(%s) failed\n", ave_darts[i]);
        }
    }
    // reenable hpm interrupts for the guest for unused iodevs.  Not on T8152:
    // USB is withheld from the guest there, and nothing may write to the
    // USB-C port controllers.
    if (chip_id != T8152)
        usb_hpm_restore_irqs(0);
    hv_windows_log_boot_ctxr();
    if (smp_start_secondaries() < 0)
        return -1;
    if (!hv_windows_check_el2_ctxr()) {
        hv_windows_quarantine();
        return -1;
    }
    smp_set_wfe_mode(true);
    hv_wdt_init();

    hv_pt_init();
    hv_nv2_init();
    if (hv_map_hook(0, handle_zero_page_read, 0x4000) < 0) {
        printf("HV: failed to map Windows zero-page probe hook\n");
        return -1;
    }

    // Configure hypervisor defaults

    //
    // UNKNOWN: do we need to bring TGE back? might have misunderstood why it was there at the
    // start. leaving it off for now.
    //
#ifndef ENABLE_VGIC_MODULE
    hv_write_hcr(HCR_API | // Allow PAuth instructions
                 HCR_APK | // Allow PAuth key registers
                 HCR_TEA | // Trap external aborts
                 HCR_RW |  // AArch64 guest
                 HCR_TSC | // Trap SMC exceptions (only writable on Blizzard/Avalanche cores as the
                           // previous generations used a chicken bit for this.)
                 HCR_AMO | // Trap SError exceptions
                 HCR_IMO | // Trap IRQ exceptions (for now)
                 HCR_FMO | // Trap FIQ exceptions (effectively required for now)
                 HCR_VM);  // Enable stage 2 translation
#elif defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
    //
    // windows-native-aic transform -- primary HCR_EL2 site (secondary cores inherit
    // this exact value verbatim, see hv_secondary_info.hcr below and
    // hv_init_secondary()). See docs/windows-native-aic.md for the full design.
    //
    // Mu and Windows both drive the physical AIC directly, so ordinary IRQs never
    // route through EL2 and no virtual GIC is exposed.  FMO starts set while Mu's
    // VBAR is still zero.  FMO remains set throughout: before ExitBootServices,
    // Mu receives timer ticks through reserved native-AIC software lines; after
    // ExitBootServices, Windows receives a per-CPU HCR.VI doorbell and AIC
    // EVENT(2/3).  No vGIC state is exposed for the Windows-ready timer path.
    //
    // HCR_EL2.FMO stays set: the Apple timer is FIQ-only (there is no IRQ-mode timer
    // delivery on this hardware) and physical FIQs must keep trapping to EL2, because
    // Windows bugchecks (0x2B/0x3D) if a raw FIQ is ever delivered to EL1. m1n1
    // intercepts the timer FIQ, masks the physical source, and reflects it through
    // the Windows-ready synthetic AIC EVENT(2/3) bridge.  A guest timer write is the
    // completion/re-arm edge; the Mu-only reserved software lines are not used for
    // steady-state Windows delivery.
    //
    // HCR_EL2.TID3 is kept: it is unrelated to IRQ/FIQ routing. It still lets m1n1 OR
    // in the "GICv3 CPU interface present" bit on a trapped ID_AA64PFR0_EL1 read
    // (hv_exc.c, SYSREG_ISS(ID_AA64PFR0_EL1) case) for whatever UEFI/HAL GIC probing
    // logic may still run before/alongside the native AIC HAL extension; the vGIC
    // virtual CPU interface itself (ICH_*) is left enabled per-core (see
    // hv_vgicv3_enable_virtual_interrupts() calls below and in hv_init_secondary())
    // but is no longer used for timer delivery, only for the pre-existing, vestigial
    // ICC_SGI1R_EL1 SGI-emulation path -- see docs/windows-native-aic.md.
    //
    hv_write_hcr(HCR_API |  // Allow PAuth instructions
                 HCR_APK |  // Allow PAuth key registers
                 HCR_TEA |  // Trap external aborts
                 HCR_RW |   // AArch64 guest
                 HCR_TSC |  // Trap SMC exceptions (only writable on Blizzard/Avalanche cores as the
                            // previous generations used a chicken bit for this.)
                 HCR_TID3 | // Trap ID group 3 registers (AA64 PFR, MMFR, ISAR, AFR ID registers) -
                            // required to support the vanilla ArmGicDxe UEFI driver.
                 HCR_AMO |  // Trap SError exceptions
                 HCR_FMO |  // Hold timer FIQ until Mu's AIC and timer handlers are ready.
                 HCR_VM);   // Enable stage 2 translation
#else
    hv_write_hcr(HCR_API |  // Allow PAuth instructions
                 HCR_APK |  // Allow PAuth key registers
                 HCR_TEA |  // Trap external aborts
                 HCR_RW |   // AArch64 guest
                 HCR_TSC |  // Trap SMC exceptions (only writable on Blizzard/Avalanche cores as the
                            // previous generations used a chicken bit for this.)
                 HCR_TID3 | // Trap ID group 3 registers (AA64 PFR, MMFR, ISAR, AFR ID registers) -
                            // required to support the vanilla ArmGicDxe UEFI driver.
                 HCR_AMO |  // Trap SError exceptions
                 HCR_IMO |  // Trap IRQ exceptions (for now)
                 HCR_FMO |  // Trap FIQ exceptions (effectively required for now)
                 HCR_VM);   // Enable stage 2 translation
#endif

    /*
     * Hold the guest's WFI at EL2 when the CPU retention policy cannot be set.
     *
     * hv_configure_guest_wfi_mode() below is the normal way to keep the
     * register file across WFI, but it early-returns whenever CYC_OVRD is
     * absent, and on T8142 that register takes an undefined instruction
     * exception on write.  A guest that idles on such a core can return from
     * WFI with its general-purpose registers cleared.
     *
     * That is not survivable for Windows.  ntoskrnl's idle path keeps the PRCB
     * idle-nesting counter address live in x26 across the bare `wfi` inside
     * HalProcessorIdle() and dereferences it in the very next instruction after
     * the call returns, so a cleared x26 is a read of address 0 at
     * DISPATCH_LEVEL -- bugcheck 0xA, reproduced at ntoskrnl RVA 0x2c3d8c on
     * every J813 boot that gets that far.
     *
     * Trapping the instruction moves the wait to EL2, where _hv_entry has
     * already spilled x0-x30 to the exception frame and _hv_return reloads all
     * of them.  Whatever the hardware does to the register file is then
     * invisible to the guest.  Cores that can set the retention policy keep
     * running WFI natively; this costs them nothing.
     */
    if (!cpu_features->apple_sysregs_unlocked || chip_id == T8152) {
        hv_write_hcr(mrs(HCR_EL2) | HCR_TWI);
        printf("HV: trapping guest WFI (no CYC_OVRD on this CPU, HCR_EL2=0x%lx)\n", mrs(HCR_EL2));
    }
    if (chip_id == T8152 && !(mrs(HCR_EL2) & HCR_TWI)) {
        printf("HV: T8152: HCR_EL2.TWI did not stick; refusing\n");
        return -1;
    }
    /*
     * T8152 also traps guest WFE (TWE).  Part A (wfi_regs) showed a sleeping WFI wipes the
     * GPRs, NZCV and SIMD, but its WFE rows used SEVL first and never slept, so nothing yet
     * shows that a WFE that really sleeps keeps the guest's state.  A trapped WFE completes
     * at once (hv_handle_wfx()); the guest re-checks its condition, which the architecture
     * already requires of any WFE loop.  Costs only trap time in guest spin-waits.
     */
    if (chip_id == T8152) {
        hv_write_hcr(mrs(HCR_EL2) | HCR_TWE);
        if (!(mrs(HCR_EL2) & HCR_TWE)) {
            printf("HV: T8152: HCR_EL2.TWE did not stick; refusing\n");
            return -1;
        }
    }

    if (chip_id == T8142 || chip_id == T8152) {
        /*
         * T8142 does not provide the older Apple PMC register bank used by
         * the imported architectural-PMU redirect.  Keep every architectural
         * PMUv3 access at EL2 and advertise no directly owned counters; the
         * synchronous handler supplies the small, deterministic interface
         * needed by unmodified Mu and Windows binaries.
         */
        u64 mdcr = mrs(MDCR_EL2);
        mdcr &= ~(MDCR_EL2_HPMN | MDCR_EL2_HPME);
        mdcr |= MDCR_EL2_TPMCR | MDCR_EL2_TPM;
        msr(MDCR_EL2, mdcr);
        sysop("isb");
        printf("HV: %s: architectural PMUv3 trapped to synthetic EL2 backend (MDCR=0x%lx)\n",
               chip_id == T8152 ? "T8152" : "T8142", mdcr);
    }

    // No guest vectors initially
    msr(VBAR_EL12, 0);

    // Trap Apple IMPDEF PMUv3 accesses (bit 56) and, on Fast-IPI targets,
    // trap EL1 IPI_RR/IPI_SR/IPI_CR accesses (bit 16 = HACR_TRAP_IPI) so EL2
    // can tag guest-originated Fast-IPIs before the target core takes the FIQ.
    // The generic Python HV.init() path sets hacr.TRAP_IPI=1, whereas
    // boot_windows.py returns early to preserve C-owned HCR/HACR policy.
    printf("DEBUG: setting up HACR\n");
    if (cpu_features->apple_sysregs_unlocked) {
        uint64_t hacr_val = mrs(HACR_EL2) | BIT(56);
        if (cpu_features->fast_ipi)
            hacr_val |= BIT(16);
        msr(HACR_EL2, hacr_val);
    }

    //
    // m1n1_windows change: initialize PSCI.
    //
    printf("DEBUG: setting up PSCI\n");
    hv_psci_init();
#ifdef ENABLE_VGIC_MODULE
#ifndef ENABLE_NATIVE_AIC_PASSTHROUGH
    //
    // m1n1_windows change: set up the vGIC
    //

    //
    hv_vgicv3_init();
    init_vgic_irq_queues();
#endif
#endif

    // Compute tick interval
    hv_tick_interval = mrs(CNTFRQ_EL0) / HV_TICK_RATE;
    hv_wfi_wake_interval = mrs(CNTFRQ_EL0) / HV_WFI_WAKE_RATE;

    printf("HV: Host tick timer: %s\n", chip_id == T8142 ? "CNTHP_EL2" : "CNTP_EL0");

    hv_has_ecv = mrs(ID_AA64MMFR0_EL1) & (0xfULL << 60);

    if (chip_id == T8142 && hv_has_ecv) {
        /*
         * T8142 reports ECV in ID_AA64MMFR0_EL1, but CNTPOFF_EL2 is not
         * implemented.  Enabling the ECV aliases consequently leaves Mu's
         * first CNTPCT_EL0 delay loop unable to observe forward progress.
         * Use the architectural direct-counter path until the T8142 offset
         * mechanism is understood and can be enabled safely.
         */
        printf("HV: T8142: ECV advertised without CNTPOFF_EL2; using direct-counter fallback\n");
        hv_has_ecv = false;
    }

    if (chip_id == T8152 && hv_has_ecv) {
        /*
         * Not measured on T8152 yet (Phase 3 measurement (e): is CNTPOFF_EL2
         * implemented?).  Until it is, take the same direct-counter path as
         * T8142 rather than one that stalled Mu's first delay loop there.
         */
        printf("HV: T8152: ECV not yet qualified; using the direct-counter fallback\n");
        hv_has_ecv = false;
    }

    if (hv_has_ecv) {
        printf("HV: ECV enabled\n");
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
        /*
         * Native-AIC timer reflection relies on EL1 CNTP_{CTL,CVAL,TVAL}_EL0
         * accesses trapping to EL2 (SYSREG_MAP_REFLECT ->
         * hv_timer_reflect_guest_rearm()) so m1n1 observes TimerDxe's final
         * unmasked ENABLE write (latching mu_timer_ready) and every subsequent
         * Mu/Windows deadline rearm. Keep EL1PCTEN set so CNTPCT_EL0 reads run
         * natively, and explicitly clear EL1PTEN so an iBoot-inherited bit
         * cannot bypass reflection. Under VHE (E2H=1), EL2's own host tick
         * accesses CNTHP_EL2 via CNTP_EL0 and is unaffected by EL1PTEN.
         */
        msr(CNTHCTL_EL2, CNTHCTL_EL1NVVCT | CNTHCTL_EL1NVPCT | CNTHCTL_EL1TVT | CNTHCTL_EL1PCTEN);
#else
        // VHE uses the EL1 physical-timer view for the host tick.  Do not
        // depend on EL1PTEN being inherited from iBoot across a soft reboot.
        reg_set(CNTHCTL_EL2, CNTHCTL_EL1NVVCT | CNTHCTL_EL1NVPCT | CNTHCTL_EL1TVT |
                                 CNTHCTL_EL1PTEN | CNTHCTL_EL1PCTEN);
#endif
        hv_secondary_tick_interval = mrs(CNTFRQ_EL0) / HV_SLOW_TICK_RATE;
    } else {
        printf("HV: No ECV supported\n");
        // Enable the physical timer for EL1.
        if (chip_id == T8142) {
            /*
             * The native EL1 CNTPCT view is frozen on T8142.  Keep physical
             * timer programming available, but trap physical-counter reads so
             * hv_exc can return the advancing EL2 architectural counter.
             */
            /*
             * Trap both the physical counter and the EL1 physical-timer
             * programming interface on T8142.  Leaving EL1PTEN set lets Mu's
             * TimerDxe arm CNTP_CTL_EL0 without passing through
             * hv_timer_reflect_guest_rearm().  m1n1 then never observes the
             * final unmasked ENABLE write, mu_timer_ready remains false, and
             * the first expired CNTP interrupt becomes a permanent EL2 FIQ
             * storm before Mu can execute its next instruction.
             *
             * The trapped CNTP_{CTL,CVAL,TVAL}_EL0 cases below map to the EL02
             * bank and complete the native-AIC software-IRQ handshake; the
             * trapped CNTPCT_EL0 case supplies the advancing Apple counter
             * alias.  No EL1 physical-timer permission is needed here.
             */
            msr(CNTHCTL_EL2, 0);
            printf("HV: T8142: trapping EL1 CNTP timer and counter accesses for reflection\n");
        } else if (chip_id == T8152) {
            /*
             * Same reason as T8142 above, without the counter half: the EL1
             * counter view advances on T8152 (Mu's delay loops ran on it in the
             * first M2 run), so EL1PCTEN stays set and only EL1PTEN is cleared.
             * Under HCR_EL2.E2H=1 that bit traps EL0/EL1 CNTP_CTL/CVAL/TVAL
             * (Arm ARM, CNTHCTL_EL2).  With it set, the first M2 run's TimerDxe
             * armed CNTP untrapped, mu_timer_ready never latched ("waiting for
             * timer handler on CPU 6" with no "Mu timer handler ready"), and the
             * guest's serial stopped mid line after that (10 ms timer period; an
             * EL2 FIQ storm is the inferred cause, not observed).  The trapped
             * accesses go to the EL02 bank through SYSREG_MAP_REFLECT in
             * hv_handle_msr_unlocked().
             */
            msr(CNTHCTL_EL2, CNTHCTL_EL1PCTEN);
            printf("HV: T8152: trapping EL1 CNTP timer accesses for reflection\n");
        } else {
            msr(CNTHCTL_EL2, CNTHCTL_EL1PTEN | CNTHCTL_EL1PCTEN);
        }

        /*
         * T8142 secondaries get the one-second liveness tick that every user
         * of this interval assumes (HV_WFI_WAKE_RATE, the Fast-IPI retry and
         * rendezvous comments, the tick-deadline design and its replay).
         *
         * Copying hv_tick_interval here captured HV_TICK_RATE, because
         * hv_start() lowers only the primary to HV_SLOW_TICK_RATE afterwards.
         * The first held guest WFI arms CNTHP on a secondary and every expiry
         * re-arms it, so each non-boot CPU took a host FIQ every 200 us, busy
         * or idle -- 5000 EL2 entries a second where the boot CPU took one.
         * A held WFI still wakes within HV_WFI_WAKE_RATE.
         */
        hv_secondary_tick_interval =
            chip_id == T8142 ? mrs(CNTFRQ_EL0) / HV_SLOW_TICK_RATE : hv_tick_interval;
    }

    if (chip_id == T8152 && !hv_fast_ipi()) {
        /* Polling IPI path: every guest CPU re-enters EL2 at least once a millisecond. */
        u64 poll = mrs(CNTFRQ_EL0) / HV_WFI_WAKE_RATE;
        if (hv_secondary_tick_interval > poll)
            hv_secondary_tick_interval = poll;
        printf("HV: T8152: no Fast IPI; polling guest IPIs at %u Hz on every CPU\n",
               HV_WFI_WAKE_RATE);
    } else if (chip_id == T8152) {
        printf("HV: T8152: kicking guest CPUs with Fast IPIs (measured, launcher opted in)\n");
    }

    hv_configure_guest_wfi_mode();

    sysop("dsb ishst");
    sysop("tlbi alle1is");
    sysop("dsb ish");
    sysop("isb");
    if (!hv_windows_mtp_prepare()) {
        hv_windows_quarantine();
        return -1;
    }
    hv_windows_ready = true;
    return 0;
}

static void hv_set_gxf_vbar(void)
{
    msr(SYS_IMP_APL_VBAR_GL1, _hv_vectors_start);
}

/*
 * Guest framebuffer shadow (J813).
 *
 * iBoot hands this panel over as 30bpp X2R10G10B10: still four bytes per pixel,
 * but ten bits per channel, B at [11:2], G at [21:12], R at [31:22]. Mu reports
 * that faithfully as a PixelBitMask mode (SimpleFbDxe.c), and Windows'
 * BasicDisplay drives only 32-bit BGRA -- so it declines the framebuffer and the
 * installer runs with nowhere to draw.
 *
 * m1n1 solves this on J414s inside display_configure(), by asking the DCP to
 * scan the surface out as BGRA. That path hangs on T8142, whose DCP is
 * iop,ascwrap-v6 (see the comment in src/display.c), so instead of changing what
 * the hardware scans out we change what the guest writes into: the guest gets a
 * real BGRA buffer and we repack it into the scanout from the tick.
 *
 * This is the same conversion Mu does in SimpleFbEncodePixel for its own Blt
 * calls. Mu's copy stops mattering at ExitBootServices, when Windows takes the
 * framebuffer over and writes it directly.
 *
 * The shadow comes from m1n1's heap, which sits in the hole between the guest's
 * RAM-LOW and RAM-HIGH windows: memory the guest will never allocate, but that
 * hv_map_hw() can hand it at its own address.
 */
static u32 *hv_fb_shadow;
/*
 * Where the converter reads the shadow: its write-back alias when there is one (see
 * hv_fb_convert_slice() and docs/windows-fb-cached-read.md), else the Normal-NC identity mapping.
 */
static const u32 *hv_fb_source;
static bool hv_fb_source_cached;
static u32 *hv_fb_scanout;
static u32 hv_fb_stride_px;
static u32 hv_fb_height;
static u64 hv_fb_cursor; /* lines converted since start; the line is cursor % height */
static u32 hv_fb_lines;
static u64 hv_fb_report_next;
static u64 hv_fb_epoch; /* when pass 0 of the paced idle conversion was due */

/* Per-CPU cost of the conversion, one writer each, summed once a second by hv_fb_report(). */
struct hv_fb_cost {
    u64 maint; /* clean+invalidate of the band, host counter units */
    u64 copy;  /* reading, converting and writing it */
    u64 lines;
    u64 paced; /* idle steps declined because the next pass was not due */
} ALIGNED(64);
static struct hv_fb_cost hv_fb_cost[MAX_CPUS];

/*
 * The heap's write-back alias of a heap address. memory.c maps all of RAM a second time at
 * PA | REGION_RW_EL0 (Normal, write-back; m1n1 writes its page tables through it), and
 * hv_fb_init() remaps only the identity range of the shadow to Normal-NC, so this alias exists
 * already. NULL if the address cannot carry the alias bit.
 */
static const u32 *hv_fb_cached_alias(const u32 *p)
{
    u64 a = (u64)p;

    if (a & (REGION_RWX_EL0 | REGION_RW_EL0 | REGION_RX_EL1))
        return NULL;
    return (const u32 *)(a | REGION_RW_EL0);
}

/*
 * Start-up proof that the cached read is coherent here; docs/windows-fb-cached-read.md.
 *
 * Everything rests on "after dc civac and a DSB, a write-back read returns what a non-cacheable
 * write put in DRAM, on any core, whatever another core still holds". Apple cores can turn DC
 * by-VA operations into no-ops with a chicken bit we cannot read on T8142, and nobody can see
 * the panel, so the machine has to show it before the converter relies on it.
 */
#define HV_FB_SELFTEST_BYTES SZ_1M
#define HV_FB_SELFTEST_NOTE  48

enum hv_fb_selftest_op { HV_FB_ST_WRITE, HV_FB_ST_HOLD, HV_FB_ST_PEEK, HV_FB_ST_CHECK };

struct hv_fb_selftest {
    volatile u32 *nc;       /* the region through the shadow's Normal-NC identity mapping */
    const volatile u32 *wb; /* the same region through the write-back alias */
    u32 words;
    bool ok;   /* every call so far ran and returned; after the first failure none is made */
    bool hung; /* a secondary may still run a call later: it could write the region */
};

/* One step on the calling CPU: words that differ from (pattern ^ index) after it. */
static u64 hv_fb_selftest_step(u64 job, u64 op, u64 pattern)
{
    struct hv_fb_selftest *t = (struct hv_fb_selftest *)job;
    u64 bad = 0;

    if (op == HV_FB_ST_WRITE) {
        for (u32 i = 0; i < t->words; i++)
            t->nc[i] = (u32)pattern ^ i;
        sysop("dsb sy");
        return 0;
    }
    if (op == HV_FB_ST_CHECK) {
        dc_civac_range((void *)t->wb, (size_t)t->words * sizeof(u32));
        sysop("dsb sy");
    }
    for (u32 i = 0; i < t->words; i++)
        bad += t->wb[i] != ((u32)pattern ^ i);
    return op == HV_FB_ST_HOLD ? 0 : bad;
}

/* Runs on a secondary: MMU on for the test. Returns 1 if it was on already (it then stays on). */
static u64 hv_fb_selftest_mmu_on(void)
{
    sysop("isb");
    if (mrs(SCTLR_EL1) & SCTLR_M)
        return 1;
    mmu_init_secondary_local();
    return 0;
}

/* fn on a secondary, two seconds at most; any failure ends the test (no further calls). */
static u64 hv_fb_selftest_remote(struct hv_fb_selftest *t, int cpu, void *fn, u64 a0, u64 a1,
                                 u64 a2)
{
    u64 ret = ~0UL;

    if (!t->ok)
        return ~0UL;
    int rc = smp_call4(cpu, fn, a0, a1, a2, 0);
    if (!rc)
        rc = smp_wait_timed(cpu, &ret, 2000);
    if (rc) {
        t->ok = false;
        t->hung |= rc == SMP_TIMEOUT;
        return ~0UL;
    }
    return ret;
}

static u64 hv_fb_selftest_on(struct hv_fb_selftest *t, int cpu, enum hv_fb_selftest_op op,
                             u32 pattern)
{
    if (cpu == smp_id())
        return t->ok ? hv_fb_selftest_step((u64)t, op, pattern) : ~0UL;
    return hv_fb_selftest_remote(t, cpu, hv_fb_selftest_step, (u64)t, op, pattern);
}

static u64 hv_fb_selftest_mpidr(int cpu)
{
    return cpu == smp_id() ? mrs(MPIDR_EL1) & 0xffffff : smp_get_mpidr(cpu);
}

static char hv_fb_selftest_class(int cpu)
{
    u64 mpidr = hv_fb_selftest_mpidr(cpu);

    return mpidr & MPIDR_CORE_TYPE_P ? 'p' : mpidr & MPIDR_CORE_TYPE_M ? 'm' : 'e';
}

/*
 * One cross-core case: X reads the lines into its caches, Z writes new data through NC, Y checks,
 * then X checks. Only the two clean+invalidate reads must be exact; the reads before them say
 * whether a stale line was there to catch. The note names the case "<holder><checker>" by class.
 */
static bool hv_fb_selftest_cross(struct hv_fb_selftest *t, int x, int z, int y, u32 seed,
                                 char *note)
{
    int boot = smp_id();
    u64 base = hv_fb_selftest_on(t, boot, HV_FB_ST_WRITE, seed);
    base |= hv_fb_selftest_on(t, boot, HV_FB_ST_CHECK, seed);
    hv_fb_selftest_on(t, x, HV_FB_ST_HOLD, seed);
    hv_fb_selftest_on(t, z, HV_FB_ST_WRITE, seed ^ 0x5a5a5a5a);
    u64 y_peek = hv_fb_selftest_on(t, y, HV_FB_ST_PEEK, seed ^ 0x5a5a5a5a);
    u64 y_bad = hv_fb_selftest_on(t, y, HV_FB_ST_CHECK, seed ^ 0x5a5a5a5a);
    u64 x_peek = hv_fb_selftest_on(t, x, HV_FB_ST_PEEK, seed ^ 0x5a5a5a5a);
    u64 x_bad = hv_fb_selftest_on(t, x, HV_FB_ST_CHECK, seed ^ 0x5a5a5a5a);

    if (!t->ok)
        return false;
    snprintf(note, HV_FB_SELFTEST_NOTE, "%c%c checker %s/%lu holder %s/%lu",
             hv_fb_selftest_class(x), hv_fb_selftest_class(y), y_peek ? "stale" : "fresh", y_bad,
             x_peek ? "stale" : "fresh", x_bad);
    return !base && !y_bad && !x_bad;
}

/*
 * Two non-boot CPUs of the boot CPU's cluster and two of another; false if they do not exist.
 * CPUs already handed to the guest (or being started for it) are not ours to call.
 */
static bool hv_fb_selftest_cpus(int same[2], int other[2])
{
    u64 cluster = (hv_fb_selftest_mpidr(smp_id()) >> 8) & 0xffff;
    int ns = 0, no = 0;

    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu == smp_id() || !smp_is_alive(cpu) || hv_started_cpus[cpu] || hv_setup_pending[cpu])
            continue;
        if (((smp_get_mpidr(cpu) >> 8) & 0xffff) == cluster) {
            if (ns < 2)
                same[ns++] = cpu;
        } else if (no < 2) {
            other[no++] = cpu;
        }
    }
    return ns == 2 && no == 2;
}

/*
 * Returns false only when a secondary hung (guest entry must then be refused: it may still write
 * the region). Otherwise it decides hv_fb_source_cached and prints one line; the region is zero
 * again either way.
 */
static bool hv_fb_selftest(void)
{
    struct hv_fb_selftest t = {
        .nc = hv_fb_shadow,
        .wb = hv_fb_source,
        .words = HV_FB_SELFTEST_BYTES / sizeof(u32),
        .ok = true,
    };
    int same[2] = {-1, -1}, other[2] = {-1, -1};
    char same_note[24] = "-", c1[HV_FB_SELFTEST_NOTE] = "-", c2[HV_FB_SELFTEST_NOTE] = "-";
    char c3[HV_FB_SELFTEST_NOTE] = "-";
    const char *failed = NULL;
    int boot = smp_id();
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    u64 t0 = hv_host_counter();

    if ((u64)hv_fb_stride_px * hv_fb_height * sizeof(u32) < HV_FB_SELFTEST_BYTES) {
        failed = "shadow smaller than the test region";
        goto verdict;
    }
    if (!hv_fb_selftest_cpus(same, other)) {
        failed = "fewer than two free non-boot CPUs in each of two clusters";
        goto verdict;
    }

    exc_guard = GUARD_MARK | GUARD_SILENT;

    /* Same core: the boot CPU caches A, B is written NC, maintenance must bring B. */
    u64 base = hv_fb_selftest_on(&t, boot, HV_FB_ST_WRITE, 0x13572468);
    base |= hv_fb_selftest_on(&t, boot, HV_FB_ST_CHECK, 0x13572468);
    hv_fb_selftest_on(&t, boot, HV_FB_ST_HOLD, 0x13572468);
    hv_fb_selftest_on(&t, boot, HV_FB_ST_WRITE, 0x24681357);
    u64 peek = hv_fb_selftest_on(&t, boot, HV_FB_ST_PEEK, 0x24681357);
    u64 bad = hv_fb_selftest_on(&t, boot, HV_FB_ST_CHECK, 0x24681357);
    snprintf(same_note, sizeof(same_note), "%s/%lu", peek ? "stale" : "fresh", bad);
    if (base || bad)
        failed = "same core";

    /* The participating secondaries need their MMU on to use the alias; restored afterwards. */
    int parts[4] = {same[0], same[1], other[0], other[1]};
    bool was_on[4] = {0};
    int up = 0; /* parts[0..up) answered */
    while (up < 4 && !failed) {
        u64 r = hv_fb_selftest_remote(&t, parts[up], hv_fb_selftest_mmu_on, 0, 0, 0);
        if (!t.ok)
            failed = "secondary MMU start";
        else
            was_on[up++] = r == 1;
    }
    /* Lines held on the other cluster, checked here; held here, checked there; same cluster. */
    if (!failed && !hv_fb_selftest_cross(&t, other[0], same[0], boot, 0x0badcafe, c1))
        failed = t.ok ? "cross-cluster, held there" : "secondary call";
    if (!failed && !hv_fb_selftest_cross(&t, same[0], other[0], other[1], 0x600df00d, c2))
        failed = t.ok ? "cross-cluster, held here" : "secondary call";
    if (!failed && !hv_fb_selftest_cross(&t, same[0], other[0], same[1], 0x7e57ab1e, c3))
        failed = t.ok ? "same cluster" : "secondary call";

    /* Zero again through NC and drop every cached copy, whatever the verdict. */
    for (u32 i = 0; i < t.words; i++)
        t.nc[i] = 0;
    sysop("dsb sy");
    dc_civac_range((void *)t.wb, HV_FB_SELFTEST_BYTES);
    sysop("dsb sy");
    /* Every CPU brought up goes back to MMU-off, even after a failed case. */
    for (int i = 0; i < up && !t.hung; i++) {
        if (was_on[i])
            continue;
        t.ok = true;
        hv_fb_selftest_remote(&t, parts[i], mmu_disable, 0, 0, 0); /* also flushes it by set/way */
        if (!t.ok && !failed)
            failed = "secondary MMU stop";
    }
    if (!failed && exc_count != before)
        failed = "exception"; /* a skipped load or maintenance op: trust nothing the test did */
    exc_guard = saved;
    if (failed) /* maintenance by VA may be a no-op: flush this CPU by set/way */
        dcsw_op_all(DCSW_OP_DCCISW);

verdict:;
    u64 us = (hv_host_counter() - t0) * 1000000 / (mrs(CNTFRQ_EL0) ? mrs(CNTFRQ_EL0) : 1);
    if (failed) {
        hv_fb_source = hv_fb_shadow;
        hv_fb_source_cached = false;
    }
    printf("HV: fb cached-read self-test: %s%s%s in %lu us, %u KiB (same %s; %s; %s; %s)%s\n",
           failed ? "FAIL (" : "PASS", failed ? failed : "", failed ? ")" : "", us,
           (u32)(HV_FB_SELFTEST_BYTES / 1024), same_note, c1, c2, c3,
           failed ? " -- reading the shadow non-cacheable" : "");
    return !t.hung;
}

static bool hv_fb_init(struct boot_args *gba)
{
    if (!(hv_windows_flags & HV_WINDOWS_FB_SHADOW))
        return true;

    /* Accept only the live X2R10G10B10 scanout; never reinterpret guessed memory. */
    if (!gba || (cur_boot_args.video.depth & 0xff) != 30 ||
        gba->video.base != cur_boot_args.video.base ||
        gba->video.stride != cur_boot_args.video.stride ||
        gba->video.width != cur_boot_args.video.width ||
        gba->video.height != cur_boot_args.video.height || (gba->video.depth & 0xff) != 30 ||
        !gba->video.base || !gba->video.width || !gba->video.height || gba->video.width > 16384 ||
        gba->video.height > 16384 || gba->video.stride < gba->video.width * 4 ||
        gba->video.stride > 65536 || (gba->video.stride & 3)) {
        printf("HV: unsupported framebuffer layout for BGRA conversion\n");
        return false;
    }

    u64 size = ALIGN_UP((u64)gba->video.stride * gba->video.height, SZ_16K);
    hv_fb_shadow = memalign(SZ_16K, size);
    if (!hv_fb_shadow) {
        printf("HV: cannot allocate BGRA shadow\n");
        return false;
    }
    dc_civac_range(hv_fb_shadow, size);
    sysop("dsb sy");
    mmu_add_mapping((u64)hv_fb_shadow, (u64)hv_fb_shadow, size, MAIR_IDX_NORMAL_NC, PERM_RW);
    memset(hv_fb_shadow, 0, size);
    if (hv_t8152_allow((u64)hv_fb_shadow, (u64)hv_fb_shadow, size, false, "BGRA shadow") < 0 ||
        hv_map_hw((u64)hv_fb_shadow, (u64)hv_fb_shadow, size) < 0) {
        printf("HV: cannot map BGRA shadow; guest entry refused\n");
        /* Keep the allocation reserved: its host mapping is now non-cacheable. */
        hv_fb_shadow = NULL;
        return false;
    }

    hv_fb_scanout = (u32 *)gba->video.base;
    hv_fb_stride_px = gba->video.stride / 4;
    hv_fb_height = gba->video.height;
    hv_fb_source = hv_fb_cached_alias(hv_fb_shadow);
    hv_fb_source_cached = hv_fb_source != NULL;
    if (!hv_fb_source_cached)
        hv_fb_source = hv_fb_shadow;
    /* Before the guest can touch the shadow: prove the cached read, or fall back to NC. */
    if (hv_fb_source_cached && !hv_fb_selftest()) {
        printf("HV: a secondary did not answer the framebuffer self-test; guest entry refused\n");
        hv_fb_shadow = NULL;
        return false;
    }
    hv_fb_epoch = hv_host_counter();
    gba->video.base = (u64)hv_fb_shadow;
    gba->video.depth = (gba->video.depth & ~0xffUL) | 32;
    fb_capture_set_shadow((u64)hv_fb_shadow, gba->video.width, gba->video.height,
                          gba->video.stride);
    /* G6-S: the flip path's panel (a no-op unless the scanout service is attached). */
    hv_scanout_set_panel((u64)hv_fb_shadow, hv_fb_scanout, gba->video.width, gba->video.height,
                         gba->video.stride);
    printf("HV: BGRA shadow %p -> X2R10G10B10 scanout %p (%ux%u), read %s\n", hv_fb_shadow,
           hv_fb_scanout, hv_fb_stride_px, hv_fb_height,
           hv_fb_source_cached ? "write-back alias" : "non-cacheable");
    return true;
}

/*
 * Convert `lines` scanlines, continuing from wherever the previous caller
 * stopped.
 *
 * Deliberately not a whole frame. This first ran as one full pass from
 * hv_tick(), which executes with the big hypervisor lock held -- 17 MB of
 * non-cached read plus write, once a second, stalling every other core's EL2
 * entry. Measured cost: guest interrupt throughput fell from bursts of ~120 per
 * tick to a flat 2-3, and the installer's spinner visibly crawled.
 *
 * The callers that matter are cores about to park in WFI, which get here on the
 * fast path in hv_exc_sync() *without* taking that lock, so the work lands on
 * cores that were going to idle anyway. hv_tick() still contributes a slice so a
 * guest that never idles keeps refreshing. The cursor is shared and advanced
 * atomically, so several cores just take different bands.
 */
static u32 hv_fb_paused;

u64 hv_fb_shadow_ctl(u64 action)
{
    u32 prev = __atomic_load_n(&hv_fb_paused, __ATOMIC_RELAXED);

    if (action == HV_FB_SHADOW_CTL_PAUSE) {
        if (__atomic_exchange_n(&hv_fb_paused, 1, __ATOMIC_RELAXED) == 0) {
            printf("HV: fb shadow conversion paused (DCP direct scanout active)\n");
            if (chip_id == T6031) {
                u64 slow = mrs(CNTFRQ_EL0) / HV_WINDOWS_IDLE_TICK_RATE;
                __atomic_store_n(&hv_tick_interval, slow, __ATOMIC_RELEASE);
                printf("HV: T6031: primary host tick lowered to %u Hz\n",
                       HV_WINDOWS_IDLE_TICK_RATE);
            }
        }
    } else if (action == HV_FB_SHADOW_CTL_RESUME) {
        if (__atomic_exchange_n(&hv_fb_paused, 0, __ATOMIC_RELAXED) != 0) {
            if (chip_id == T6031) {
                __atomic_store_n(&hv_tick_interval, mrs(CNTFRQ_EL0) / HV_TICK_RATE,
                                 __ATOMIC_RELEASE);
            }
            printf("HV: fb shadow conversion resumed\n");
        }
    } else if (action == HV_FB_SHADOW_CTL_QUERY_CAPS) {
        u64 caps = HV_AURA_CAP_VALID;
        if (chip_id == T6031 && cpu_features->apple_sysregs_unlocked)
            caps |= HV_AURA_CAP_DEEP_WFI;
        return caps;
    }
    return prev;
}

void hv_fb_convert_slice(u32 lines)
{
    /* G6-S: while flips own the panel the scanout holds frames, not the shadow. */
    if (!hv_fb_shadow || __atomic_load_n(&hv_fb_paused, __ATOMIC_RELAXED) ||
        hv_scanout_owns_panel())
        return;

    struct hv_fb_cost *cost = &hv_fb_cost[smp_id()];
    u64 t0 = hv_host_counter();
    u32 start = __atomic_fetch_add(&hv_fb_cursor, lines, __ATOMIC_RELAXED) % hv_fb_height;
    u32 end = start + lines;
    if (end > hv_fb_height)
        end = hv_fb_height;

    /*
     * Read through the write-back alias, but never from a line cached before the guest's latest
     * writes: an earlier pass, or a speculative fill through any write-back alias, can hold one.
     * Clean+invalidate the band to the point of coherency first -- clean, not just invalidate,
     * because a guest that maps the buffer write-back may hold dirty lines of it -- and let the
     * maintenance complete before the first load. EL2 never writes the shadow, so this changes
     * nothing the guest can see. Boot 146 paid ~130 us per scanline reading the NC mapping.
     */
    if (hv_fb_source_cached) {
        dc_civac_range((void *)(hv_fb_source + (size_t)start * hv_fb_stride_px),
                       (size_t)(end - start) * hv_fb_stride_px * sizeof(u32));
        sysop("dsb sy");
    }
    u64 t1 = hv_host_counter();

    /* T8152: record the band, fencing before and after it (hv_fatal.h): an SError pending from
     * earlier work is taken before the record opens, and one from these scanout stores while
     * it still says "in progress". */
    hv_fatal_fb_begin(start, end);
    for (u32 y = start; y < end; y++) {
        const u32 *src = hv_fb_source + (size_t)y * hv_fb_stride_px;
        u32 *dst = hv_fb_scanout + (size_t)y * hv_fb_stride_px;
        u32 x = 0;

        for (; x + 1 < hv_fb_stride_px; x += 2) {
            u64 pair = *(const u64 *)(src + x);
            u64 b = (pair & 0x000000ff000000ffULL) << 2;
            u64 g = ((pair >> 8) & 0x000000ff000000ffULL) << 12;
            u64 r = ((pair >> 16) & 0x000000ff000000ffULL) << 22;
            *(u64 *)(dst + x) = b | g | r;
        }
        if (x < hv_fb_stride_px) {
            u32 p = src[x];
            dst[x] = ((p & 0xff) << 2) | (((p >> 8) & 0xff) << 12) | (((p >> 16) & 0xff) << 22);
        }
    }
    hv_fatal_fb_end();

    u64 t2 = hv_host_counter();
    __atomic_store_n(&cost->maint, cost->maint + (t1 - t0), __ATOMIC_RELAXED);
    __atomic_store_n(&cost->copy, cost->copy + (t2 - t1), __ATOMIC_RELAXED);
    __atomic_store_n(&cost->lines, cost->lines + (end - start), __ATOMIC_RELAXED);
    __atomic_fetch_add(&hv_fb_lines, end - start, __ATOMIC_RELAXED);
}

/*
 * Pace the idle conversion at HV_FB_IDLE_FPS full passes a second. Pass N may start once
 * hv_fb_epoch + N periods has come; a schedule more than a period late is moved to now, so a busy
 * stretch is never made up by a burst of back-to-back passes. Cheap reads made a slice short
 * enough that, unpaced, idle cores would convert hundreds of frames a second for nothing.
 */
static bool hv_fb_idle_due(void)
{
    u64 period = mrs(CNTFRQ_EL0) / HV_FB_IDLE_FPS;
    u64 now = hv_host_counter();
    u64 pass = __atomic_load_n(&hv_fb_cursor, __ATOMIC_RELAXED) / hv_fb_height;
    u64 due = __atomic_load_n(&hv_fb_epoch, __ATOMIC_RELAXED) + pass * period;

    if (!period)
        return true;
    if ((s64)(now - due) < 0) {
        struct hv_fb_cost *cost = &hv_fb_cost[smp_id()];
        __atomic_store_n(&cost->paced, cost->paced + 1, __ATOMIC_RELAXED);
        return false;
    }
    if (now - due > period)
        __atomic_store_n(&hv_fb_epoch, now - pass * period, __ATOMIC_RELAXED);
    return true;
}

/*
 * The idle slice of a held guest WFI, in short steps that stop at the first pending physical
 * interrupt.  One 160-line call measured ~21 ms on boot 144, during which the core did not look
 * at its interrupts; now it notices one within a step and the WFI that follows returns at once.
 * With nothing pending the whole slice is converted, as before.
 */
void hv_fb_convert_idle(void)
{
    if (!hv_fb_shadow || __atomic_load_n(&hv_fb_paused, __ATOMIC_RELAXED))
        return;

    for (u32 done = 0; done < HV_FB_SLICE_IDLE; done += HV_FB_SLICE_STEP) {
        if (mrs(ISR_EL1) || !hv_fb_idle_due())
            return;
        hv_fb_convert_slice(HV_FB_SLICE_STEP);
    }
}

/*
 * Refresh rate actually achieved, once a second.
 *
 * Worth carrying: what limits this is how often the engines run, not the memory
 * system, and that is not something you can read off the source.  The slice
 * sizes in hv.h are derived from this number.
 */
void hv_fb_report(void)
{
    u64 now = get_ticks();
    if (now < hv_fb_report_next)
        return;
    hv_fb_report_next = now + mrs(CNTFRQ_EL0);

    if (hv_fb_shadow) {
        u32 lines = __atomic_exchange_n(&hv_fb_lines, 0, __ATOMIC_RELAXED);
        printf("HV: fb: %u lines/s = %u.%02u fps\n", lines, lines / hv_fb_height,
               (lines * 100 / hv_fb_height) % 100);

        /* Where a converted line's time went, summed over CPUs, since the previous report. */
        static u64 last_maint, last_copy, last_lines, last_paced;
        u64 maint = 0, copy = 0, done = 0, paced = 0;
        for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
            maint += __atomic_load_n(&hv_fb_cost[cpu].maint, __ATOMIC_RELAXED);
            copy += __atomic_load_n(&hv_fb_cost[cpu].copy, __ATOMIC_RELAXED);
            done += __atomic_load_n(&hv_fb_cost[cpu].lines, __ATOMIC_RELAXED);
            paced += __atomic_load_n(&hv_fb_cost[cpu].paced, __ATOMIC_RELAXED);
        }
        u64 dm = maint - last_maint, dc = copy - last_copy, dl = done - last_lines;
        u64 freq = mrs(CNTFRQ_EL0) ? mrs(CNTFRQ_EL0) : 1;
        printf("HV: fb cost: read=%s lines=%lu maint_us=%lu copy_us=%lu ns_per_line=%lu paced=%lu\n",
               hv_fb_source_cached ? "wb" : "nc", dl, dm * 1000000 / freq, dc * 1000000 / freq,
               dl ? (dm + dc) / dl * 1000000000 / freq : 0, paced - last_paced);
        last_maint = maint;
        last_copy = copy;
        last_lines = done;
        last_paced = paced;
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
        /* Same 1 Hz budget; silent until Windows owns the AIC. */
        hv_native_aic_delivery_report();
#endif
    }
    /* One line per guest CPU that ran since the last report (guest_diag.h). */
    hv_guest_diag_report();
    /* D1: AHCI disk counters, at most every 10 s and only when they moved. */
    hv_ahci_report();
    /* D4: USB status and DART exceptions, one line per change. */
    hv_usb_report();
    /* I0: host-feed counters, one line when they moved. */
    hv_input_report();
    /* G6-S: vblank and flip rates, one line when the driver is active. */
    hv_scanout_report();
}

bool hv_fb_shadow_contains(u64 pa)
{
    if (!hv_fb_shadow)
        return false;
    u64 base = (u64)hv_fb_shadow;
    return pa >= base && pa - base < (u64)hv_fb_stride_px * 4 * hv_fb_height;
}

/* Apply the explicit E boot state once, before any device handoff of guest entry. */
static bool hv_windows_apply_ecpu(void)
{
    if ((hv_windows_flags & HV_WINDOWS_CPUFREQ) && chip_id == T6031 && board_id == 0x46) {
        if (hv_windows_ecpu_attempted)
            return false;
        hv_windows_ecpu_attempted = true;
        if (cpufreq_t6031_windows_boot()) {
            printf("HV: T6031 boot cpufreq not applied; reset before another session\n");
            return false;
        }
        return true;
    }
    if (!hv_windows_ecpu_state)
        return true;
    if (hv_windows_ecpu_attempted)
        return false;
    hv_windows_ecpu_attempted = true;
    if (cpufreq_t8142_ecpu_khz(hv_windows_ecpu_state) != hv_windows_ecpu_khz ||
        cpufreq_t8142_raise_ecpu(hv_windows_ecpu_state)) {
        printf("HV: E boot state %u not applied; reset before another session\n",
               hv_windows_ecpu_state);
        return false;
    }
    printf("HV: E cluster at command state %u (%u kHz table entry), P cluster unchanged\n",
           hv_windows_ecpu_state, hv_windows_ecpu_khz);
    return true;
}

/*
 * T8152: hand the guest its EL1 virtual timer disabled (CNTV_CTL_EL0 = 0) with a compare
 * value that never matches (CNTV_CVAL_EL0 = ~0).
 *
 * The CVAL half is from M3 run 2: the guest wrote CNTV_CTL = ENABLE | IMASK before it
 * programmed CVAL, so the firmware's expired CVAL made ISTATUS 1 at once (cntv=7 for 200 s; see hv_t8152_gic_timer_update() for the
 * interrupt storm that followed).  CVAL is UNKNOWN at reset architecturally, so no guest may
 * rely on the old value, and ~0 cannot be reached by the counter.
 *
 * exception_initialize() leaves it ENABLE|IMASK on every CPU, with CVAL long expired, so
 * ISTATUS is set.  T8152 has no VM_TMR_FIQ_ENA, so the carrier gates timers with the guest's
 * own IMASK (vm_tmr_fiq_set/clr); in the Mu phase hv_timer_firing() does not look at IMASK
 * (the OS phase does: gicv3_timer_gate()).  Mu never
 * programs CNTV (its TimerDxe is the physical timer).  M3 run 1 measured at the Mu shell
 * ~126k/s each of SMC, data aborts, sysreg traps and timer reflections (~380k exits/s) with
 * cntv=7.  The inferred loop: every NTAIC completion cleared IMASK and the next exit reflected
 * the same expired CNTV again (EVENT abort + trapped CNTP_CTL read + SMC).  With ENABLE clear
 * the timer is never "firing" and nothing is reflected; that this removes the loop is
 * confirmed only when run 2's g6 samples show it.  The
 * architecture leaves CNTV_CTL.ENABLE UNKNOWN at reset, so no guest may rely on the old
 * value; a guest that wants the virtual timer programs it.  PSCI CPU_OFF already parks a
 * core with the same write (hv_psci.c).  T8142 keeps its old state.
 */
static void hv_t8152_quiesce_guest_vtimer(bool primary)
{
    if (chip_id != T8152)
        return;
    u64 was = mrs(SYS_CNTV_CTL_EL02);
    u64 was_cval = mrs(SYS_CNTV_CVAL_EL02);
    msr(SYS_CNTV_CTL_EL02, 0);
    msr(SYS_CNTV_CVAL_EL02, ~0UL);
    sysop("isb");
    if (primary)
        printf("HV: T8152: guest CNTV_CTL 0x%lx -> 0, CVAL 0x%lx -> ~0 at entry (no stray "
               "virtual timer)\n",
               was, was_cval);
}

static int hv_start_session(void *entry, u64 regs[4]);

/*
 * D4: every way out of a guest session -- a PSCI SYSTEM_OFF/RESET return, a join failure, a
 * refusal before entry -- passes here, so an attached USB controller is always halted and its
 * DART streams taken down before the proxy (or the next owner) sees the machine.  G1 likewise
 * turns GPU forwarding off.  The reset path (flush_and_reboot) has its own lock-free stops.
 */
int hv_start(void *entry, u64 regs[4])
{
    int ret = hv_start_session(entry, regs);
    const char *why = ret == 1 ? "guest SYSTEM_OFF" :
                      ret == 2 ? "guest SYSTEM_RESET" :
                                 "guest session failed or refused";
    hv_usb_teardown(why);
    /* G1: GPU forwarding off and firmware regions unmapped; the GPU itself is left running. */
    hv_gpu_teardown(why);
    /* D5: an NVMe-backed disk closes with the controller shutdown before the proxy runs again. */
    hv_ahci_session_end(ret);
    return ret;
}

static int hv_start_session(void *entry, u64 regs[4])
{
    if (boot_cpu_idx == -1) {
        printf("Boot CPU has not been found, can't start hypervisor\n");
        return -1;
    }

    if (hv_shutdown_failed || !hv_windows_ready || hv_windows_entered) {
        printf("HV: Windows session is not ready\n");
        return -1;
    }

    if (!hv_windows_apply_ecpu()) {
        hv_windows_quarantine();
        return -1;
    }

    /*
     * regs[0] is the guest's boot_args pointer, written by the proxyclient just
     * before this call and not yet read by anything. Last chance to redirect the
     * framebuffer before the guest sees it.
     */
    hv_windows_entered = true;
    if (!hv_windows_check_guest_ctxr((const struct boot_args *)regs[0]) ||
        !hv_windows_mtp_map_guest() || !hv_fb_init((struct boot_args *)regs[0])) {
        hv_windows_mtp_stop();
        hv_windows_quarantine();
        return -1;
    }

    memset(hv_should_exit, 0, sizeof(hv_should_exit));
    memset(hv_started_cpus, 0, sizeof(hv_started_cpus));

    hv_started_cpus[boot_cpu_idx] = true;

    msr(VBAR_EL1, _hv_vectors_start);

    if (gxf_enabled())
        gl2_call(hv_set_gxf_vbar, 0, 0, 0, 0);

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    /*
     * Windows needs the GICD/GICR MMIO records advertised by Mu only while it
     * classifies the startup controller.  Initialize those register hooks after
     * the host's broad mappings are complete, but leave HCR.IMO clear and never
     * enable ICH/LRs: this is a topology carrier, not an interrupt-delivery path.
     */
#ifdef ENABLE_VGIC_MODULE
    /*
     * The carrier was deferred on T8142 because an earlier implementation reset
     * the machine before Mu executed its first instruction, and the deferral was
     * written to last only "after firmware and bootmgfw handoff are
     * independently proven".  Both are now proven: firmware reaches
     * ExitBootServices and the boot manager hands off to a kernel that runs.
     *
     * Keeping it deferred is no longer neutral.  Mu advertises GICD and GICR
     * records in its MADT unconditionally, so with no carrier the kernel
     * classifies its startup controller by reading GICD_PIDR2 at dist_base +
     * 0xFFE8 and takes an unmapped-IPA fault on a region nothing backs.  This is
     * still only a topology carrier: HCR.IMO stays clear and no list registers
     * are enabled, so it answers the classification and delivers nothing.
     */
    printf("HV: windows-native-aic: initializing virtual IRQ queues\n");
    hv_vgicv3_init();
    printf("HV: windows-native-aic: vGIC MMIO carrier ready\n");
    init_vgic_irq_queues();
    printf("HV: windows-native-aic: virtual IRQ queues ready\n");
    /*
     * T6031 atc-phy2 axi2af lives at PA 0xF00000000 (+0x8000), shadowed by the
     * 64 KiB vGIC startup-carrier distributor hook at IPA 0xF00000000..0xF00010000.
     * Alias its 32 KiB register window to the adjacent unused IPA 0xF00100000
     * when Port 2 is guest-owned (not carrying the Aura USB proxy) so guest
     * AppleTypeC can apply tunable_ATC0AXI2AF without colliding with GICD.
     */
    if ((chip_id == T6031 || chip_id == T6034) && uartproxy_iodev != (IODEV_USB0 + 2)) {
        if (hv_map_hw(0xF00100000ULL, 0xF00000000ULL, 0x8000ULL) < 0)
            printf("HV: WARNING: failed to alias T6031 atc-phy2 axi2af at 0xF00100000\n");
    }
#endif

    /*
     * Same reasoning as the hooks below: the host's broad mappings are done, so
     * a mapping added here survives into the guest instead of being overwritten
     * by a later pt_update.
     */

    /*
     * Host MMIO mappings are complete before hv_start(), so these hooks persist.
     *
     * T8142 used to skip this and defer the hooks "during Mu/NVMe bring-up",
     * because there was no CSRT and therefore no way for Windows to drive the
     * AIC itself -- installing the hooks would have handed interrupts to an
     * EL1 that could not service them.  T8142FamilyPkg now publishes a real
     * AIC3 CSRT and the HAL extension binds to it, so the reason is gone and
     * this SoC takes the same path as every other one.
     */
    hv_native_aic_transition_init();
#endif

    //
    // windows-native-aic: this is the "secondary CPU path" half of the HCR_EL2 update
    // in hv_init() above.  APs started by Windows apply the current pure-AIC phase
    // policy in hv_init_secondary() rather than inheriting a stale Mu-era FIQ state.
    //
    hv_secondary_info.hcr = mrs(HCR_EL2);
    if (cpu_features->apple_sysregs_unlocked)
        hv_secondary_info.hacr = mrs(HACR_EL2);
    hv_secondary_info.vtcr = mrs(VTCR_EL2);
    hv_secondary_info.vttbr = mrs(VTTBR_EL2);
    hv_secondary_info.mdcr = mrs(MDCR_EL2);
    hv_secondary_info.mdscr = mrs(MDSCR_EL1);
    if (!cpu_features->apple_sysregs_unlocked) {
        printf("HV: skipping unavailable AMX/AP-key state\n");
        hv_secondary_info.amx_ctl = 0;
        hv_secondary_info.apvmkeylo = 0;
        hv_secondary_info.apvmkeyhi = 0;
        hv_secondary_info.apsts = 0;
    } else {
        hv_secondary_info.amx_ctl = mrs(SYS_IMP_APL_AMX_CTL_EL2);
        hv_secondary_info.apvmkeylo = mrs(SYS_IMP_APL_APVMKEYLO_EL2);
        hv_secondary_info.apvmkeyhi = mrs(SYS_IMP_APL_APVMKEYHI_EL2);
        hv_secondary_info.apsts = mrs(SYS_IMP_APL_APSTS_EL12);
    }
    hv_windows_enable_tso();

    hv_secondary_info.actlr_el2 = mrs(ACTLR_EL2);
    hv_secondary_info.actlr_el1 = hv_guest_actlr_read();
    hv_secondary_info.cnthctl = mrs(CNTHCTL_EL2);
    if (!cpu_features->apple_sysregs_unlocked) {
        printf("HV: skipping unavailable SPRR/GXF state\n");
        hv_secondary_info.sprr_config = 0;
        hv_secondary_info.gxf_config = 0;
    } else {
        hv_secondary_info.sprr_config = mrs(SYS_IMP_APL_SPRR_CONFIG_EL1);
        if (hv_secondary_info.sprr_config & SPRR_CONFIG_EN)
            hv_secondary_info.gxf_config = mrs(SYS_IMP_APL_GXF_CONFIG_EL1);
    }

#if defined(ENABLE_VGIC_MODULE) && !defined(ENABLE_NATIVE_AIC_PASSTHROUGH)
    hv_vgicv3_enable_virtual_interrupts();
    hv_vgicv3_init_list_registers();
#endif

    if (chip_id == T8142 && cpu_features->counter_redirect) {
        /*
         * The J813 launcher supplies Mu as a raw FD, so run_guest.py does not
         * apply its Mach-O counter-redirect setup.  T8142 still needs the
         * architectural counter redirect disabled here.  M3-class chips (such
         * as T6031) advertise CNTFRQ_EL0 = 1 GHz and run with AGTCNTRDIR = 0
         * from chickens.c so CNTPCT/CNTP match CNTFRQ_EL0; setting
         * AGTCNTRDIR_DISABLE on M3 drops the counter to 24 MHz (41.67x slower
         * than CNTFRQ_EL0).
         */
        msr(SYS_IMP_APL_AGTCNTRDIR_EL1, AGTCNTRDIR_DISABLE | AGTCNTRDIR_EL0_TRAP_CTL);
        msr(SYS_IMP_APL_AGTCNTRDIR_EL12, AGTCNTRDIR_DISABLE | AGTCNTRDIR_EL0_TRAP_CTL);
        sysop("isb");
        msr(CNTHCTL_EL2, hv_secondary_info.cnthctl);
        sysop("isb");
        printf("HV: chip 0x%x: architectural counter redirect selected for raw Mu guest\n",
               chip_id);
    }

    if (cpu_features->counter_redirect) {
        hv_secondary_info.agt_cnt_rdir_el1 = mrs(SYS_IMP_APL_AGTCNTRDIR_EL1);
        hv_secondary_info.agt_cnt_rdir_el12 = mrs(SYS_IMP_APL_AGTCNTRDIR_EL12);
    }

    printf("HV: Timer state CNTHCTL_EL2=0x%lx HCR_EL2=0x%lx\n", mrs(CNTHCTL_EL2), mrs(HCR_EL2));
    if (chip_id == T8142) {
        hv_tick_interval = mrs(CNTFRQ_EL0) / HV_SLOW_TICK_RATE;
        /*
         * The installed USB-proxy path can leave uart0 clock-gated on J813, so
         * hv_tick() suppresses virtual-UART/AIC polling until Mu's TimerDxe
         * readiness edge. The remaining tick body is safe and load-bearing:
         * it services the USB proxy and gives EL2 a bounded rendezvous point
         * even when firmware spins without taking another exception.
         */
        printf("HV: T8142: arming safe primary EL2 liveness tick\n");
        hv_arm_tick(false);
    } else {
        printf("HV: Arming primary host tick\n");
        hv_arm_tick(false);
    }
    hv_pinned_cpu = -1;
    hv_want_cpu = -1;
    hv_cpus_in_guest = BIT(smp_id());

    u64 adt_base;
    if (chip_id == T8103 || chip_id == T8112)
        adt_base = ADT_EL2_36_BIT;
    else
        adt_base = ADT_EL2_42_BIT;

    // map the address of the (EL2) ADT to a fixed location so EL1 can patch it.
    // Not on T8152: that would be aura's unfiltered live ADT (QSPI, NVRAM, i2c,
    // audio, AOP, ADMAC nodes included).  The J804 Mu reads only its own copy of
    // the filtered guest ADT (PcdAdtPointer, from boot_args), never this alias.
    u64 adt_size = ALIGN_UP(cur_boot_args.devtree_size, SZ_16K);
    int adt_mapped = 0;
    if (chip_id != T8152)
        adt_mapped = hv_map_hw(adt_base, (u64)adt, adt_size);
    if (adt_mapped < 0) {
        printf("HV: cannot map the Mu ADT alias\n");
        hv_windows_mtp_stop();
        hv_windows_quarantine();
        return -1;
    }

    /* T8152: last check of everything the guest can reach, then enter. */
    if (chip_id == T8152 && (hv_t8152_verify((u64)entry, regs[0], hv_secondary_info.hcr,
                                             hv_windows_flags & HV_WINDOWS_FB_SHADOW) < 0 ||
                             hv_ahci_verify() < 0 || hv_input_verify() < 0 ||
                             hv_scanout_verify() < 0)) {
        msr(CNTP_CTL_EL0, 0); /* the primary host tick armed above */
        hv_cpus_in_guest = 0;
        hv_windows_mtp_stop();
        hv_windows_quarantine();
        return -1;
    }

    /*
     * TEE ACPI Profile 4.6.3 requires a TPM's Error, Cancel and Start bits to
     * be clear when firmware hands control to the OS. No-op unless a CRB was
     * mapped, so this is unconditional rather than gated on a flag nobody
     * would remember to set.
     */

    hv_t8152_quiesce_guest_vtimer(true);
    /* D1: from here the disk store is RUNNING until a PSCI exit seals it. */
    hv_ahci_guest_entered();
    /* I0: from here the host feed is parsed on the tick (state only until the driver enables). */
    hv_input_guest_entered();
    /* G6-S: the vblank clock starts at entry. */
    hv_scanout_guest_entered();
    /* The EL2 fatal report (hv_fatal.h) speaks only while a T8152 guest is entered. */
    hv_fatal_armed = chip_id == T8152;
    if (chip_id == T6031 && hv_tick_cpu_req == -1 && boot_cpu_idx != 3 && smp_is_alive(3)) {
        hv_tick_cpu_req = 3;
        printf("HV: T6031: offloading host tick to E-core CPU 3 once online (boot CPU %d)\n",
               boot_cpu_idx);
    }
    hv_tick_cpu_last = -1;
    if (hv_tick_cpu_req >= 0 && hv_tick_cpu_req != boot_cpu_idx)
        printf("HV: host tick: CPU %d while it is in the guest, the boot CPU %d until then and "
               "whenever it is not\n",
               hv_tick_cpu_req, boot_cpu_idx);
    else
        printf("HV: host tick: the boot CPU %d\n", boot_cpu_idx);
    printf("HV: Entering guest at %p (x0=0x%lx)\n", entry, regs[0]);
    /* G5b: the once-a-minute status (GPU SUM) counts guest-run time from here. */
    hv_status_guest_entered(mrs(CNTPCT_EL0), mrs(CNTFRQ_EL0));
    hv_nv2_cpu_arm();
    hv_pmccntr_fastpath_enabled =
        (chip_id == T6031 && cpu_features->apple_sysregs_unlocked && !hv_nv2_cpu_armed()) ? 1 : 0;
    hv_enter_guest(regs[0], regs[1], regs[2], regs[3], entry);
    hv_pmccntr_fastpath_enabled = 0;

    __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(smp_id()), __ATOMIC_ACQUIRE);
    spin_lock(&bhl);

    hv_started_cpus[boot_cpu_idx] = false;
    spin_unlock(&bhl);
    int result = hv_join_cpus();
    if (!result) {
        if (!hv_windows_mtp_stop()) {
            hv_windows_quarantine();
            result = -1;
        }
        hv_windows_serial_finish();
        /* G5b C-3: one of the few lines that may wait for the host, at most 2 s (no bhl here). */
        iodev_console_must_deliver(2000);
        printf("HV: All CPUs exited\n");
        iodev_console_must_deliver(0);
    }
    /* Once, drained or not; see docs/windows-tlbi-trap-count.md. */
    hv_report_tlbi_traps();
    int status = result ? result : __atomic_load_n(&hv_windows_exit_reason, __ATOMIC_ACQUIRE);
    hv_fatal_armed = false;
    hv_ahci_guest_exited(status);
    hv_input_guest_exited(status);
    hv_scanout_guest_exited(status);
    return status;
}

static void hv_init_secondary(struct hv_secondary_info_t *info, u64 arm_nv2)
{
    if (cpu_features->apple_sysregs_unlocked)
        gxf_init();

    msr(VBAR_EL1, _hv_vectors_start);

    //
    // windows-native-aic: secondary-CPU HCR_EL2 site. info->hcr is the value hv_init()
    // computed on the boot CPU (see the primary HCR_EL2 comment there) captured by
    // hv_start() above; this core gets the identical IMO-clear/FMO-set configuration,
    // not a re-derived one, so there is nothing native-AIC-specific to add here beyond
    // this note.
    //
    hv_write_hcr(info->hcr);
    if (chip_id == T8152 && (mrs(HCR_EL2) & (HCR_TWI | HCR_TWE)) != (HCR_TWI | HCR_TWE))
        hv_safe_reset("T8152 secondary without HCR_EL2.TWI/TWE");
    if (cpu_features->apple_sysregs_unlocked)
        msr(HACR_EL2, info->hacr);
    msr(VTCR_EL2, info->vtcr);
    msr(VTTBR_EL2, info->vttbr);
    msr(MDCR_EL2, info->mdcr);
    msr(MDSCR_EL1, info->mdscr);
    if (cpu_features->apple_sysregs_unlocked) {
        msr(SYS_IMP_APL_AMX_CTL_EL2, info->amx_ctl);
        msr(SYS_IMP_APL_APVMKEYLO_EL2, info->apvmkeylo);
        msr(SYS_IMP_APL_APVMKEYHI_EL2, info->apvmkeyhi);
        msr(SYS_IMP_APL_APSTS_EL12, info->apsts);
    }
    msr(ACTLR_EL2, info->actlr_el2);
    hv_guest_actlr_write(info->actlr_el1);
    if (cpu_features->apple_sysregs_unlocked) {
        msr(SYS_IMP_APL_SPRR_CONFIG_EL1, info->sprr_config);
        if (info->sprr_config & SPRR_CONFIG_EN)
            msr(SYS_IMP_APL_GXF_CONFIG_EL1, info->gxf_config);
    }

    hv_t8152_quiesce_guest_vtimer(false);

#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    /* T8152: a CPU started by the guest OS gets a CPU interface fresh from reset. */
    hv_t8152_gic_cpu_start();
    /* APs started by Windows inherit the post-EBS FIQ bridge policy. */
    hv_native_aic_enter_cpu();
#elif defined(ENABLE_VGIC_MODULE)
    hv_vgicv3_enable_virtual_interrupts();
    hv_vgicv3_init_list_registers();
#endif

    hv_configure_guest_wfi_mode();

    // For M3 and up, CNTHCTL_EL2 must be written after the counter redirection
    if (cpu_features->counter_redirect) {
        msr(SYS_IMP_APL_AGTCNTRDIR_EL1, info->agt_cnt_rdir_el1);
        msr(SYS_IMP_APL_AGTCNTRDIR_EL12, info->agt_cnt_rdir_el12);
    }
    sysop("isb");
    msr(CNTHCTL_EL2, info->cnthctl);

    if (gxf_enabled())
        gl2_call(hv_set_gxf_vbar, 0, 0, 0, 0);

    if (chip_id == T8142)
        printf("HV: T8142: deferring secondary EL2 host tick during Mu/NVMe bring-up\n");
    else
        hv_arm_tick(true);
    if (arm_nv2)
        hv_nv2_cpu_arm();
}

/*
 * Cached EL2 stacks for T8142 secondaries; see docs/windows-secondary-el2-stack.md.
 *
 * Production keeps these cores' own stacks in the SMP block that smp_t8142_block_init() maps
 * with mmu_map_uncached(), i.e. Device-nGnRnE, because a core with its MMU off shares it.
 * hv_enter_guest() erets with SP_EL2 on whatever stack it runs on, so a secondary used to
 * take every guest exception -- frame, C handlers, restore -- through device memory: 20-27 us
 * per EL2 entry on boot 144 against 0.3-0.5 us on the boot CPU.  Give each one a cached stack
 * for the guest's lifetime instead.  Heap, never .bss/.data: iBoot can lock CTRR over the boot
 * object so that a secondary's stores into the image fault.
 */
#define HV_SECONDARY_STACK_SIZE SECONDARY_STACK_SIZE

static u8 *hv_secondary_stacks[MAX_CPUS];

void hv_enter_guest_on_stack(u64 x0, u64 x1, u64 x2, u64 x3, void *entry, void *stack_top);

/* Boot CPU, before the secondary's first guest entry.  On failure the CPU keeps today's stack. */
static void hv_prepare_secondary_stack(int cpu)
{
    u64 smp_base, smp_size;

    if (hv_secondary_stacks[cpu] || !smp_secondary_block(&smp_base, &smp_size))
        return;

    u8 *stack = memalign(SZ_16K, HV_SECONDARY_STACK_SIZE);
    u64 start = (u64)stack, end = start + HV_SECONDARY_STACK_SIZE;
    bool ctrr_overlap = false;
    static const enum ctxr_range ro_ranges[] = {CTRR_RANGE_C, CTRR_RANGE_D};
    for (size_t i = 0; stack && i < ARRAY_SIZE(ro_ranges); i++) {
        u64 lo = 0, hi = 0;
        if (ctxr_range(ro_ranges[i], &lo, &hi) && hv_ctxr_ranges_overlap(start, end, lo, hi))
            ctrr_overlap = true;
    }
    if (!stack || ctrr_overlap || (start < (u64)_end && end > (u64)_base) ||
        (start < smp_base + smp_size && end > smp_base)) {
        printf("HV: CPU %d keeps its uncached SMP stack (no usable heap stack)\n", cpu);
        return;
    }
    memset(stack, 0, HV_SECONDARY_STACK_SIZE);
    /* Nothing stale at the point of coherency for a core that has had its caches off. */
    dc_civac_range(stack, HV_SECONDARY_STACK_SIZE);
    sysop("dsb sy");
    hv_secondary_stacks[cpu] = stack;
}

static void hv_enter_secondary(void *entry, u64 regs[4])
{
    u8 *stack = hv_secondary_stacks[smp_id()];

    if (stack) {
        /*
         * The trampoline moves SP with DAIF fully masked and restores DAIF before
         * hv_enter_guest() reads it, so the guest's first PSTATE is unchanged.
         * hv_exit_guest() comes back through it, and it puts SP back on this frame before
         * we return to the SMP wait loop.
         */
        hv_enter_guest_on_stack(regs[0], regs[1], regs[2], regs[3], entry,
                                stack + HV_SECONDARY_STACK_SIZE);
    } else {
        hv_enter_guest(regs[0], regs[1], regs[2], regs[3], entry);
    }

    spin_lock(&bhl);

    printf("HV: Exiting from CPU %d\n", smp_id());

    __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(smp_id()), __ATOMIC_ACQUIRE);

    hv_started_cpus[smp_id()] = false;
    spin_unlock(&bhl);

    /* PSCI CPU_OFF: this core is back in aura's spin table, ready for CPU_ON. */
    hv_psci_cpu_parked(smp_id());
}

int hv_start_secondary(int cpu, void *entry, u64 regs[4])
{
    if (cpu < 0 || cpu >= MAX_CPUS || cpu == boot_cpu_idx || !regs || hv_shutdown_failed)
        return -1;

    printf("HV: Initializing secondary %d\n", cpu);
    iodev_console_flush();

    /*
     * A core that the guest turned off with PSCI CPU_OFF may still be on its
     * way out of hv_enter_secondary(); join that call before the next one.
     */
    u64 ignored;
    if (smp_wait_timed(cpu, &ignored, 1000) == SMP_TIMEOUT)
        return SMP_TIMEOUT;

    hv_setup_pending[cpu] = true;
    int ret = mmu_init_secondary(cpu);
    if (ret)
        goto setup_failed;
    iodev_console_flush();
    ret = smp_call4(cpu, hv_init_secondary, (u64)&hv_secondary_info,
                    (u64)hv_nv2_cpu_in_vel2(), 0, 0);
    if (!ret)
        ret = smp_wait(cpu, NULL);
    if (ret)
        goto setup_failed;
    hv_setup_pending[cpu] = false;
    iodev_console_flush();

    hv_prepare_secondary_stack(cpu);
    printf("HV: Entering guest secondary %d at %p (EL2 stack %p)\n", cpu, entry,
           hv_secondary_stacks[cpu] ? hv_secondary_stacks[cpu] + HV_SECONDARY_STACK_SIZE
                                    : smp_secondary_stack(cpu) + SECONDARY_STACK_SIZE);
    memcpy(hv_secondary_regs[cpu], regs, sizeof(hv_secondary_regs[cpu]));
    hv_started_cpus[cpu] = true;
    __atomic_or_fetch(&hv_cpus_in_guest, BIT(cpu), __ATOMIC_ACQUIRE);

    iodev_console_flush();
    /* An acknowledgement timeout can still have a late guest entry. Retain
     * the guest CPU state so exit waits for it instead of declaring it gone. */
    ret = smp_call4(cpu, hv_enter_secondary, (u64)entry, (u64)hv_secondary_regs[cpu], 0, 0);
    if (ret == SMP_TIMEOUT)
        hv_shutdown_failed = true;
    else if (ret) {
        hv_started_cpus[cpu] = false;
        __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(cpu), __ATOMIC_ACQUIRE);
    }
    return ret;

setup_failed:
    if (ret == SMP_TIMEOUT)
        hv_shutdown_failed = true;
    else
        hv_setup_pending[cpu] = false;
    return ret;
}

/* May also run while the exception proxy holds bhl. Do not acquire it here.
 * Failure wins over every voluntary exit, including a racing SYSTEM_OFF. */
static void hv_windows_request_exit(int reason)
{
    if (reason < 0) {
        __atomic_store_n(&hv_windows_exit_reason, reason, __ATOMIC_RELEASE);
    } else {
        int expected = 0;
        __atomic_compare_exchange_n(&hv_windows_exit_reason, &expected, reason, false,
                                    __ATOMIC_RELEASE, __ATOMIC_RELAXED);
    }
    for (int cpu = 0; cpu < MAX_CPUS; cpu++)
        __atomic_store_n(&hv_should_exit[cpu], true, __ATOMIC_RELEASE);
}

/* Request first, then let the exception proxy rendezvous/unlock/exit.
 * The boot CPU also observes this flag and performs the normal join path. */
void hv_windows_abort_guest(void)
{
    hv_windows_request_exit(-1);
}

/* Called from the unlocked synchronous SMC path. End the virtual machine;
 * the physical host remains in the proxy for an explicit subsequent boot. */
void hv_windows_system_exit(bool reset)
{
    hv_windows_request_exit(reset ? 2 : 1);
    __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(smp_id()), __ATOMIC_ACQUIRE);
    printf("HV: Windows requested SYSTEM_%s; draining guest CPUs\n", reset ? "RESET" : "OFF");
    hv_exit_guest();
}

void hv_exit_cpu(int cpu)
{
    if (cpu == -1)
        cpu = smp_id();

    printf("HV: Requesting exit of CPU#%d from the guest\n", cpu);
    if (cpu >= 0 && cpu < MAX_CPUS)
        __atomic_store_n(&hv_should_exit[cpu], true, __ATOMIC_RELEASE);
}

/*
 * Rendezvous budget.
 *
 * The old budget was 1,000,000 iterations of a bare acquire load.  That is not
 * a duration: once every other CPU is parked on bhl the line stays clean in
 * this CPU's cache and the loop retires in a couple of cycles per iteration,
 * so the real budget was somewhere around 0.3-1 ms.  Nothing about the system
 * guarantees a collection inside that window:
 *
 *  - The only lever on a CPU that is running guest code is the IPI, and on
 *    this SoC that is an Apple Fast IPI delivered as an FIQ.  It is latched in
 *    IPI_SR_EL1 so it cannot be lost, but it is not taken while the target is
 *    already at EL2 (exception entry masks DAIF and hv_exc_entry() only clears
 *    the SError bit).  Every microsecond the target spends inside EL2 is a
 *    microsecond the requester spends spinning.
 *  - Several EL2 entries return to the guest without ever calling
 *    hv_exc_entry(), so they hold the CPU's hv_cpus_in_guest bit for their
 *    whole duration -- and some of them printf() to the console, which at UART
 *    speeds is milliseconds per line.  See the enumeration above
 *    hv_rendezvous_quiesce() in hv_exc.c.
 *  - The self-collection fallback cannot help: hv_exc_fiq()'s fast path re-arms
 *    a non-interruptible CPU with hv_secondary_tick_interval, which is one full
 *    second when ECV is available (HV_SLOW_TICK_RATE in this file).  That is
 *    three orders of magnitude past the old budget.
 *
 * So make the budget an actual duration, re-arm the IPI at a fixed cadence
 * inside it rather than exactly once, and -- most importantly -- do not kill
 * the machine when it expires.
 *
 * Measured on the J414s: roughly half of all Windows boots were lost to "HV:
 * Failed to rendezvous".  Before 575ca6c9 it always named CPU 0; afterwards it
 * named a different CPU each time (0x40/CPU 6 in one capture, whose breadcrumb
 * trail `57*89+xs` shows it had *completed* a slow-path MMIO emulation and
 * returned to the guest).  The rendezvous is a time-coherence measure for the
 * proxy -- it exists so every CPU re-enters the guest with the same
 * CNTVOFF_EL2/stolen_time -- not a safety property.  A CPU that misses one
 * picks up the current stolen_time at its next real hv_exc_exit() anyway.
 * Trading a transient timebase skew on one core against destroying the boot is
 * not a close call.
 *
 * Escalate only on evidence of a genuine hang: a CPU that is wedged (a stalled
 * MMIO access, a core that never took the FIQ) will miss every rendezvous, so
 * count consecutive misses and panic once the count is unambiguous.  That is
 * ~1.3s of accumulated stall, which no transient can produce.
 */
#define HV_RENDEZVOUS_TIMEOUT_US    20000
#define HV_RENDEZVOUS_IPI_PERIOD_US 250
#define HV_RENDEZVOUS_MAX_MISSES    64

/*
 * Every hv_rendezvous() caller holds bhl (_hv_exc_proxy(), and hv_switch_cpu()
 * from the proxy request handler, which runs inside uartproxy_run()), so this
 * needs no atomics.
 */
static u32 hv_rendezvous_misses;

static u64 hv_usecs_to_ticks(u32 usecs)
{
    return (mrs(CNTFRQ_EL0) * (u64)usecs) / 1000000;
}

void hv_rendezvous(void)
{
    if (!__atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE))
        return;

    /*
     * Publish BEFORE the IPIs.  A CPU already inside one of the fast paths will
     * not take the IPI until it next opens an FIQ window, and if it is
     * servicing a dense stream of IMPDEF MSR traps that window may never come.
     * The flag lets that CPU notice the rendezvous from inside the fast path
     * itself rather than depending on interrupt delivery.
     */
    __atomic_store_n(&hv_rendezvous_pending, 1, __ATOMIC_RELEASE);

    u64 ipi_period = hv_usecs_to_ticks(HV_RENDEZVOUS_IPI_PERIOD_US);
    u64 now = hv_host_counter();
    u64 deadline = now + hv_usecs_to_ticks(HV_RENDEZVOUS_TIMEOUT_US);
    u64 next_ipi = now; /* fire the first round immediately */
    u64 missing;

    for (;;) {
        missing = __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE);
        if (!missing) {
            __atomic_store_n(&hv_rendezvous_pending, 0, __ATOMIC_RELEASE);
            hv_rendezvous_misses = 0;
            return;
        }

        now = hv_host_counter();

        if ((s64)(now - next_ipi) >= 0) {
            /*
             * Re-IPI on a cadence, not just once.  A CPU that was at EL2 with
             * FIQs masked when the first IPI landed does take it on its next
             * eret, so the retry is usually redundant -- but it costs nothing
             * here and it is the only recovery if an edge is ever dropped.
             * Poke only the CPUs still marked in-guest: one that has already
             * left is parked on bhl or legitimately back in the guest, and a
             * spurious IPI there is a cost paid by the guest.
             */
            for (int i = 0; i < MAX_CPUS; i++) {
                if (i != smp_id() && hv_started_cpus[i] && (missing & BIT(i))) {
                    hv_kick_cpu(i);
                }
            }
            next_ipi = now + ipi_period;
        }

        if ((s64)(now - deadline) >= 0)
            break;
    }

    __atomic_store_n(&hv_rendezvous_pending, 0, __ATOMIC_RELEASE);

    if (++hv_rendezvous_misses >= HV_RENDEZVOUS_MAX_MISSES)
        hv_panic("HV: %u consecutive failed rendezvous, missing CPUs: 0x%lx (current: %d)\n",
                 hv_rendezvous_misses, missing, smp_id());

    /*
     * Loud, but not fatal.  The missing CPU keeps running the guest with a
     * stale CNTVOFF_EL2 until its next hv_exc_exit(); the proxy transaction we
     * are about to run proceeds without it.
     */
    printf("HV: rendezvous incomplete after %d us (miss %u of %d), missing CPUs: 0x%lx "
           "(current: %d); continuing\n",
           HV_RENDEZVOUS_TIMEOUT_US, hv_rendezvous_misses, HV_RENDEZVOUS_MAX_MISSES, missing,
           smp_id());
}

bool hv_switch_cpu(int cpu)
{
    if (cpu > MAX_CPUS || cpu < 0 || !hv_started_cpus[cpu]) {
        printf("HV: CPU #%d is inactive or invalid\n", cpu);
        return false;
    }
    printf("HV: switching to CPU #%d\n", cpu);
    hv_want_cpu = cpu;
    hv_rendezvous();
    return true;
}

void hv_pin_cpu(int cpu)
{
    hv_pinned_cpu = cpu;
}

int hv_windows_set_tick_cpu(s64 cpu)
{
    if (hv_windows_entered) {
        printf("HV: host tick CPU: refused, the guest session has already started\n");
        return -1;
    }
    if (cpu == -1) {
        hv_tick_cpu_req = -1;
        return 0;
    }
    if (cpu < 0 || cpu >= MAX_CPUS || boot_cpu_idx == -1 ||
        (cpu != boot_cpu_idx && !smp_is_alive(cpu))) {
        printf("HV: host tick CPU: refused, CPU %ld is not a live CPU\n", (long)cpu);
        return -1;
    }
    hv_tick_cpu_req = (int)cpu;
    printf("HV: host tick CPU %d requested (boot CPU %d)\n", hv_tick_cpu_req, boot_cpu_idx);
    return 0;
}

/*
 * The CPU that runs hv_tick() now: the requested one while it is in the guest, else the boot
 * CPU (before the guest OS starts it, after a PSCI CPU_OFF, and by default).  Read on every FIQ;
 * the handover is self-correcting because each CPU re-arms its own timer by what this returns
 * (hv_exc_fiq(): tick rate on the owner, the secondary interval elsewhere).
 */
int hv_tick_owner(void)
{
    int cpu = __atomic_load_n(&hv_tick_cpu_req, __ATOMIC_RELAXED);

    if (cpu < 0 || cpu >= MAX_CPUS || cpu == boot_cpu_idx ||
        !__atomic_load_n(&hv_started_cpus[cpu], __ATOMIC_ACQUIRE))
        return boot_cpu_idx;
    return cpu;
}

void hv_write_hcr(u64 val)
{
    val = hv_t8152_hcr_filter(val);
    if (gxf_enabled() && !in_gl12())
        gl2_call(hv_write_hcr, val, 0, 0, 0);
    else
        msr(HCR_EL2, val);
}

u64 hv_get_spsr(void)
{
    if (in_gl12())
        return mrs(SYS_IMP_APL_SPSR_GL1);
    else
        return mrs(SPSR_EL2);
}

void hv_set_spsr(u64 val)
{
    if (in_gl12())
        return msr(SYS_IMP_APL_SPSR_GL1, val);
    else
        return msr(SPSR_EL2, val);
}

u64 hv_get_esr(void)
{
    if (in_gl12())
        return mrs(SYS_IMP_APL_ESR_GL1);
    else
        return mrs(ESR_EL2);
}

u64 hv_get_far(void)
{
    if (in_gl12())
        return mrs(SYS_IMP_APL_FAR_GL1);
    else
        return mrs(FAR_EL2);
}

u64 hv_get_afsr1(void)
{
    if (in_gl12())
        return mrs(SYS_IMP_APL_AFSR1_GL1);
    else
        return mrs(AFSR1_EL2);
}

u64 hv_get_elr(void)
{
    if (in_gl12())
        return mrs(SYS_IMP_APL_ELR_GL1);
    else
        return mrs(ELR_EL2);
}

void hv_set_elr(u64 val)
{
    if (in_gl12())
        return msr(SYS_IMP_APL_ELR_GL1, val);
    else
        return msr(ELR_EL2, val);
}

/*
 * Bound a guest-WFI wait held at EL2; see HV_WFI_WAKE_RATE.
 *
 * Uses the same timer as the host tick. The per-CPU periodic deadline remains
 * independent of this short wake: an early expiry services pending interrupts
 * and fast host I/O, while full housekeeping waits for its genuine deadline.
 * Arm the earlier deadline so repeated WFI wakes cannot postpone housekeeping.
 */
void hv_arm_wfi_wake(void)
{
    if (chip_id == T8142) {
        int primary = hv_pinned_cpu == -1 ? boot_cpu_idx : hv_pinned_cpu;
        u64 interval = smp_id() == primary ? hv_tick_interval : hv_secondary_tick_interval;
        u64 now = hv_host_counter();
        struct hv_tick_deadline *state = &hv_periodic_deadlines[smp_id()];
        hv_tick_deadline_init(state, now, interval);
        msr(SYS_CNTHP_TVAL_EL2, hv_tick_deadline_delay(state, now, hv_wfi_wake_interval));
        msr(SYS_CNTHP_CTL_EL2, CNTx_CTL_ENABLE);
    } else {
        msr(CNTP_TVAL_EL0, hv_wfi_wake_interval);
        msr(CNTP_CTL_EL0, CNTx_CTL_ENABLE);
    }
}

void hv_arm_tick(bool secondary)
{
    u64 primary_interval = __atomic_load_n(&hv_tick_interval, __ATOMIC_ACQUIRE);
    u64 interval = secondary ? hv_secondary_tick_interval : primary_interval;

    /*
     * T8142 faults on direct CNTP_*_EL0 accesses from the VHE host context.
     * Keep CNTP_*_EL02 exclusively for the guest and use the EL2 physical
     * timer for m1n1's own periodic tick on this generation.
     */
    if (chip_id == T8142) {
        int primary = hv_pinned_cpu == -1 ? boot_cpu_idx : hv_pinned_cpu;
        bool is_secondary = smp_id() != primary;
        interval = is_secondary ? hv_secondary_tick_interval : primary_interval;
        u64 now = hv_host_counter();
        struct hv_tick_deadline *state = &hv_periodic_deadlines[smp_id()];
        hv_tick_deadline_init(state, now, interval);
        /* Secondary ticks provide liveness only; primary completion is in hv_tick(). */
        if (is_secondary)
            hv_tick_deadline_complete(state, now);
        msr(SYS_CNTHP_TVAL_EL2, hv_tick_deadline_delay(state, now, interval));
        msr(SYS_CNTHP_CTL_EL2, CNTx_CTL_ENABLE);
    } else {
        msr(CNTP_TVAL_EL0, interval);
        msr(CNTP_CTL_EL0, CNTx_CTL_ENABLE);
    }
}

bool hv_mask_pending_tick(void)
{
    u64 ctl = chip_id == T8142 ? mrs(SYS_CNTHP_CTL_EL2) : mrs(CNTP_CTL_EL0);

    if (ctl != (CNTx_CTL_ISTATUS | CNTx_CTL_ENABLE))
        return false;

    ctl = CNTx_CTL_ISTATUS | CNTx_CTL_IMASK | CNTx_CTL_ENABLE;
    if (chip_id == T8142)
        msr(SYS_CNTHP_CTL_EL2, ctl);
    else
        msr(CNTP_CTL_EL0, ctl);
    /* Synchronize the IMASK write so ISR_EL1.F reflects the cleared timer FIQ immediately. */
    sysop("isb");

    return true;
}

void hv_maybe_exit(void)
{
    if (__atomic_load_n(&hv_should_exit[smp_id()], __ATOMIC_ACQUIRE)) {
        hv_exit_guest();
    }
}

#ifdef ENABLE_GUEST_PC_SAMPLER
/*
 * See ENABLE_GUEST_PC_SAMPLER in config.h.  Driven from the EL2 host tick, so
 * it reports guest progress even when the guest has stopped producing output
 * of its own -- which is the normal state once an EFI application takes the
 * console.
 *
 * The per-sample PC delta is the useful part: a guest making progress moves by
 * large and irregular amounts, while one wedged in a spin loop stays inside a
 * span of a few dozen bytes.  SPSR and VBAR_EL1 then say which kind of stall
 * it is:
 *   - VBAR_EL1 moving off the firmware's vector table proves the guest has
 *     installed its own exception handlers, so firmware-side assists no longer
 *     see the guest's traps at all.
 *   - SPSR.I separates a guest sitting with interrupts masked (typically
 *     inside an exception handler) from one spinning with them enabled
 *     (typically waiting on an interrupt that is never delivered).
 */
static void hv_sample_guest_pc(struct exc_info *ctx)
{
    static u32 ticks;
    static u64 seq;
    static u64 prev_pc;

    /*
     * The host tick rate is chip-dependent -- T8142 deliberately runs the
     * primary tick at HV_SLOW_TICK_RATE, not HV_TICK_RATE -- so derive the
     * reporting interval from the interval actually armed.  Keying off the
     * compile-time constant instead silently stretches the report period by
     * the ratio between the two rates.
     */
    u32 per_report = 1;
    if (hv_tick_interval)
        per_report = (u32)(mrs(CNTFRQ_EL0) / hv_tick_interval);
    if (per_report < 1)
        per_report = 1;

    if (++ticks < per_report)
        return;
    ticks = 0;

    u64 pc = ctx->elr;
    s64 delta = (s64)(pc - prev_pc);

    u64 n = seq++;

    printf("HV: guest[%ld] pc=0x%lx d=%s0x%lx spsr=0x%lx EL%ld%s vbar_el1=0x%lx "
           "sp_el1=0x%lx lr=0x%lx\n",
           n, pc, delta < 0 ? "-" : "+", delta < 0 ? (u64)-delta : (u64)delta, ctx->spsr,
           (ctx->spsr >> 2) & 3, (ctx->spsr & BIT(7)) ? " I-masked" : "", mrs(VBAR_EL12),
           ctx->sp[1], ctx->regs[30]);

    /*
     * The guest's own EL1 fault state.  A guest stopped inside its exception
     * path leaves the triage registers standing, and the ESR exception class
     * names the failure outright rather than leaving it to inference.
     *
     * These MUST use the _EL12 aliases.  m1n1 runs at EL2 with HCR_EL2.E2H
     * set, and under E2H the plain _EL1 register names are redirected to their
     * _EL2 counterparts when named from EL2 -- so mrs(ESR_EL1) here would
     * silently report ESR_EL2, i.e. m1n1's own last trap, not the guest's
     * fault.  Same reason hv.c writes the guest's vectors via VBAR_EL12.
     *
     * x1/x2/x3 are printed alongside because a guest fault-capture stub has
     * typically just read ELR/SPSR/ESR into them, so they corroborate the
     * sysregs independently.
     */
    printf("HV: guest[%ld]   el1 esr=0x%lx ec=0x%lx elr=0x%lx far=0x%lx spsr_el1=0x%lx "
           "x1=0x%lx x2=0x%lx x3=0x%lx\n",
           n, mrs(ESR_EL12), (mrs(ESR_EL12) >> 26) & 0x3f, mrs(ELR_EL12), mrs(FAR_EL12),
           mrs(SPSR_EL12), ctx->regs[1], ctx->regs[2], ctx->regs[3]);

    /*
     * For an undefined instruction, the opcode itself is the whole story: it
     * names the register the hardware refused.  Fetch it rather than inferring
     * from where the guest stopped.
     */
    if (mrs(ESR_EL12) == 0x02000000) {
        u64 fault_pa = hv_translate(mrs(ELR_EL12), false, false, NULL);
        if (fault_pa)
            printf("HV: guest[%ld]   undef insn 0x%08x at 0x%lx\n", n, read32(fault_pa),
                   mrs(ELR_EL12));
    }

    prev_pc = pc;
}
#endif

static void hv_tick_host_io(struct exc_info *ctx)
{
    iodev_handle_events(uartproxy_iodev);
    if (iodev_can_read(uartproxy_iodev)) {
        printf("HV: User interrupt\n");
        iodev_console_flush();
        if (hv_pinned_cpu == -1 || hv_pinned_cpu == smp_id())
            hv_exc_proxy(ctx, START_HV, HV_USER_INTERRUPT, NULL);
    }
#ifdef ENABLE_NATIVE_AIC_PASSTHROUGH
    /* Preserve the existing Mu/Windows readiness condition on every I/O service. */
    if (chip_id != T8142 || hv_native_aic_mu_timer_active() || hv_native_aic_windows_active())
#endif
        hv_vuart_poll();
}

/*
 * G5b C-3: the once-a-minute status block (hv_status.h), from the tick owner under bhl.  Every
 * value is a counter some other path keeps; this only reads them (relaxed, no device access, no
 * lock beyond the bhl it already holds) and prints through the console, which never waits.
 */
static void hv_status_tick(void)
{
    static u64 last_exits[HV_STATUS_CPUS];
    u64 guest_s, now = mrs(CNTPCT_EL0), freq = mrs(CNTFRQ_EL0);
    if (!hv_status_due(now, freq, &guest_s))
        return;
    struct hv_status_snapshot s = {
        .guest_s = guest_s,
        .soc_s = freq ? now / freq : 0,
        .tick_cpu = smp_id(),
        .boot_cpu = boot_cpu_idx,
        .ahci_commands = hv_ahci_commands(),
        .vuart_overruns = __atomic_load_n(&vuart_tx_overruns, __ATOMIC_RELAXED),
    };
    for (int cpu = 0; cpu < HV_STATUS_CPUS; cpu++) {
        u64 n = cpu < MAX_CPUS ? __atomic_load_n(&hv_guest_diag[cpu].exits, __ATOMIC_RELAXED) : 0;
        bool live = cpu < MAX_CPUS && __atomic_load_n(&hv_started_cpus[cpu], __ATOMIC_RELAXED);
        s.exits[cpu] = live ? n - last_exits[cpu] : ~0UL;
        last_exits[cpu] = n;
    }
    hv_input_counts(&s.input_ok, &s.input_bad);
    struct iodev_console_stats con;
    iodev_console_stats(uartproxy_iodev, &con);
    s.con_dropped = con.dropped;
    s.con_stalls = con.stalls;
    s.con_longest_stall_us = con.longest_stall_us;
    s.con_stalled_now_us = con.stalled_now_us;
    s.con_longest_call_us = con.longest_call_us;
    hv_status_print(&s);
}

void hv_tick(struct exc_info *ctx)
{
    struct hv_tick_deadline *state = &hv_periodic_deadlines[smp_id()];
    if (chip_id == T8142) {
        u64 now = hv_host_counter();
        hv_tick_deadline_init(state, now, hv_tick_interval);
        if (!hv_tick_deadline_due(state, now)) {
            /* A short WFI expiry still services host I/O, not the full scan/report path. */
            hv_windows_serial_flush();
            hv_tick_host_io(ctx);
            return;
        }
    }
    /*
     * T8152: each stage below is announced with hv_fatal_stage(), which fences first
     * (dsb sy; isb), so an SError a stage caused is taken at the next boundary with that
     * stage still recorded for the fatal report.  D3 run 1's SError could not be placed
     * between the converter and the translations that followed it; this is what tells them
     * apart next time.  A no-op on other chips.
     */
    hv_wdt_pet();
    if (smp_id() != hv_tick_cpu_last) {
        /* SError A/B: the arm is in the log, with the time of each handover. */
        printf("HV: host tick now on CPU %d (requested %d, boot CPU %d)\n", smp_id(),
               hv_tick_cpu_req, boot_cpu_idx);
        hv_tick_cpu_last = smp_id();
    }
    hv_windows_serial_flush();
    hv_fatal_stage(HV_FATAL_STAGE_FB);
    /* G6-S: the vblank clock (5 kHz: edges land within 200 us) and a floor band of a flip. */
    hv_scanout_tick();
    /*
     * A floor, not the main path: this runs with the big hypervisor lock held,
     * so it converts only a band. Idle cores parking in WFI do the bulk of the
     * work, unlocked. See hv_fb_convert_slice().
     */
    hv_fb_convert_slice(HV_FB_SLICE_TICK);
    hv_fatal_stage(HV_FATAL_STAGE_REPORT);
    /* Same budget rationale as the slice above: bounded work on an exit that
     * was happening anyway. One tile row is 40 tiles of 64x64 on this panel. */
    hv_fb_report();
    /* G5b: once a minute of guest run, on the tick owner only (this function). */
    hv_status_tick();
#ifdef ENABLE_GUEST_PC_SAMPLER
    hv_sample_guest_pc(ctx);
#endif
    /*
     * The host tick is the only place EL2 regains control from a guest that
     * has wedged itself, so it is where an absent-system-register hang has to
     * be unwedged.  Costs one guest-PC read per tick when nothing is stuck.
     */
    hv_fatal_stage(HV_FATAL_STAGE_TRACK);
    hv_track_t8142_undef_vector(ctx);
    /*
     * A redirect can be invalidated without VBAR_EL1 ever changing -- a guest
     * that rebuilds its page tables can leave the vector VA resolving to a
     * different physical page than the one we patched -- and tracking keyed on
     * VBAR alone cannot see that.  Re-assert the redirects here, where the cost
     * is per tick rather than per trap.
     */
    hv_fatal_stage(HV_FATAL_STAGE_VERIFY);
    hv_verify_t8142_undef_vectors();
    hv_fatal_stage(HV_FATAL_STAGE_MODULES);
    hv_scan_t8142_guest_modules();
    hv_fatal_stage(HV_FATAL_STAGE_PROCESS);
    hv_report_t8142_process(ctx);
    hv_report_t8142_gic_activity();
    hv_report_t8142_el2_acct();
    hv_nv2_report();
    /* Bounded, non-allocating mailbox fallback for a guest that never idles.
     * The primary servicer runs in the unlocked WFI path. */
    hv_fatal_stage(HV_FATAL_STAGE_MTP);
    hv_windows_mtp_poll();
    hv_windows_mtp_report();
    hv_fatal_stage(HV_FATAL_STAGE_BUGCHECK);
    hv_check_t8142_bugcheck();
    hv_dump_t8142_bugcheck_stack(ctx);
    hv_fatal_stage(HV_FATAL_STAGE_RECOVER);
    hv_recover_t8142_sysreg_undef(ctx);
    hv_fatal_stage(HV_FATAL_STAGE_IO);
    hv_tick_host_io(ctx);
    /*
     * I0: the host feed, right after the vUART poll has taken the CDC events: at most
     * HV_INPUT_RX_BUDGET bytes per tick, then the held-key watchdog.  No-op unless attached.
     * I1: first the MTP keyboard's service (1 ms floor; the WFI path does the same).
     */
    hv_input_poll();
    hv_fatal_stage(HV_FATAL_STAGE_DONE);
    if (chip_id == T8142)
        hv_tick_deadline_complete(state, hv_host_counter());
}
