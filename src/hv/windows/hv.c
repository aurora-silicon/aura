/* SPDX-License-Identifier: MIT */

#include "hv.h"
#include "hv_csm_display.h"
#include "adt.h"
#include "aic.h"
#include "assert.h"
#include "boot_options.h"
#include "cpu_regs.h"
#include "cpufreq.h"
#include "ctxr_exec.h"
#include "dapf.h"
#include "display.h"
#include "exception.h"
#include "fb.h"
#include "firmware.h"
#include "guest_diag.h"
#include "gxf.h"
#include "heapblock.h"
#include "hv_aic_alias.h"
#include "hv_audio_j813.h"
#include "hv_ctxr.h"
#include "hv_dart_gen3_tlbi.h"
#include "hv_el2_acct.h"
#include "hv_exit_record.h"
#include "hv_hib_layout.h"
#include "hv_sdxc_t6050.h"
#include "hv_logstrip.h"
#include "hv_pcie_t6030.h"
#include "hv_platform.h"
#include "hv_s2r.h"
#include "hv_s2r_cpu.h"
#include "hv_s2r_mtp.h"
#include "hv_s2r_soc.h"
#include "hv_s2r_test.h"
#include "hv_secboot.h"
#include "hv_sep_j804.h"
#include "hv_sleep.h"
#include "hv_soc_sleep.h"
#include "hv_sw_vel2.h"
#include "hv_trial.h"
#include "windows_n1.h"
#include "malloc.h"
#include "mcc.h"
#include "memory.h"
#include "mtp_handoff.h"
#include "nvme.h"
#include "pcie.h"
#include "pmgr.h"
#include "pmu_counter.h"
#include "serial_capture.h"
#include "smc.h"
#include "smp.h"
#include "string.h"
#include "tick_deadline.h"
#include "tinf/tinf.h"
#include "tps6598x.h"
#include "usb.h"
#include "utils.h"
#include "wdt.h"
#include "windows_gpu_fw.h"
#include "windows_n1.h"
#include "xnuboot.h"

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

/*
 * The same bound while the guest is in a Modern Standby epoch (HV_STANDBY_CTL_ENTER).  Only
 * advertised where a guest timer or device interrupt is a physical FIQ/IRQ that ends the EL2 wait
 * by itself (hv_standby_wake_supported()), so this wake paces only the idle-path polling: the MTP
 * mailbox (hv_windows_mtp_poll()) and the shadow FB band.  At 25 Hz a key or touchpad event still
 * reaches the guest within 40 ms.
 */
#define HV_STANDBY_WFI_WAKE_RATE           25
#define HV_STANDBY_SECONDARY_WFI_WAKE_RATE 1

DECLARE_SPINLOCK(bhl);

void hv_enter_guest(u64 x0, u64 x1, u64 x2, u64 x3, void *entry);
void hv_exit_guest(void) __attribute__((noreturn));

extern char _hv_vectors_start[0];

u64 hv_tick_interval;
u64 hv_secondary_tick_interval;
u64 hv_wfi_wake_interval; /* written under hv_standby_lock at run time; read it atomically */
static DECLARE_SPINLOCK(hv_standby_lock);
static u32 hv_standby_active;  /* the guest's epoch, HV_STANDBY_CTL_ENTER to EXIT */
static u64 hv_standby_left_at; /* the wakes so far when the guest last left standby */
static u32 hv_standby_entries;
static u32 hv_standby_clients; /* who asks for the slow pacing (HV_STANDBY_CLIENT_*) */
static u64 hv_standby_saved_tick_interval;
static bool hv_standby_tick_lowered;

/* A WFI wake uses CNTHP too, but must not reset or impersonate its periodic deadline. */
static struct hv_tick_deadline hv_periodic_deadlines[MAX_CPUS];
/* Preserves the original full housekeeping tick deadline on non-CNTHP hosts while
 * fast display polling temporarily shortens CNTP_TVAL_EL0. */
static struct hv_tick_deadline hv_disp_deadline;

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
extern u64 hv_windows_flags;

u64 hv_windows_active_tick_rate(void)
{
    const struct hv_soc_caps *caps = hv_soc_caps_get();
    if (caps->allows_no_fast_ipi && !hv_fast_ipi())
        return HV_WFI_WAKE_RATE;
    if (caps->lower_tick_when_fb_paused && hv_has_ecv && hv_fast_ipi())
        return (hv_windows_flags & HV_WINDOWS_FB_SHADOW) ? HV_WFI_WAKE_RATE
                                                         : HV_WINDOWS_IDLE_TICK_RATE;
    return HV_TICK_RATE;
}
static bool hv_should_exit[MAX_CPUS];
bool hv_started_cpus[MAX_CPUS];
u64 hv_cpus_in_guest;
/* Cores waiting at EL2 for the guest (hv_guest_idle_wait()), read by hv_soc_sleep_query(). */
u64 hv_cpus_idle_el2;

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
u64 hv_sysreg_fastpath_flags;
u8 hv_cntpct_fastpath_cpu[MAX_CPUS];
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

    const u64 mode = 2;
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
bool hv_setup_pending[MAX_CPUS];
u64 hv_windows_flags;
/* Explicit J813 E boot state; 0 keeps the firmware handoff state untouched. */
static u32 hv_windows_ecpu_state;
static u32 hv_windows_ecpu_khz;
static bool hv_windows_ecpu_attempted;

/*
 * The guest's ACTLR_EL1, read and written from EL2. SoCs with
 * force_arch_actlr_el12 use only architectural ACTLR_EL12 and skip no-op
 * writes; other chips keep the per-part choice.
 */
u64 hv_guest_actlr_read(void)
{
    if (hv_soc_caps_get()->force_arch_actlr_el12 || cpu_features->actlr_el2)
        return mrs(SYS_ACTLR_EL12);
    return mrs(SYS_IMP_APL_ACTLR_EL12);
}

void hv_guest_actlr_write(u64 value)
{
    if (hv_soc_caps_get()->force_arch_actlr_el12) {
        if (mrs(SYS_ACTLR_EL12) != value)
            msr(SYS_ACTLR_EL12, value);
        return;
    }
    if (cpu_features->actlr_el2)
        msr(SYS_ACTLR_EL12, value);
    else
        msr(SYS_IMP_APL_ACTLR_EL12, value);
}

void hv_guest_actlr_write_sync(u64 value)
{
    hv_guest_actlr_write(value);
    __atomic_store_n(&hv_secondary_info.actlr_el1, value, __ATOMIC_RELEASE);
}

/* The software GIC CPU interface (trapped ICC_* accesses, no list registers). */
bool hv_soft_gic_cpuif(void)
{
    return hv_soc_caps_get()->soft_gic_cpuif;
}

bool hv_fast_ipi(void)
{
    return cpu_features->fast_ipi;
}

void hv_kick_cpu(int cpu)
{
    if (hv_ipi_kick_fast(cpu))
        return;
    smp_send_ipi(cpu);
}

/*
 * Carrier resets (HV panic, unhandled guest exception, watchdog bark) name
 * their reason here and end in flush_and_reboot(), which under AURA_WINDOWS
 * is the personality's single reset path: the generic panic(), assert and
 * unhandled-EL2-exception paths reach it too.  A watchdog (WD1) reset must
 * never follow writes that NVMe has not committed, so:
 *
 *  - on T8152 the stage-2 denylist keeps ANS and SART out of the guest;
 *  - where the guest does own ANS (J514s and J613 map all of /arm-io, hv_soc_caps
 *    guest_owns_ans), flush_and_reboot() shuts that controller down through
 *    CC.SHN once the guest has been entered (hv_guest_nvme_reset_close());
 *    other boards that map all of /arm-io do not set the flag yet;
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
    hv_windows_exit_fault(HV_EXIT_RESET, (u64)__builtin_return_address(0), 0, 0, 0);
    if (hv_standalone_mu_active()) {
        hv_csm_display_restore_gop();
        hv_fb_shadow_ctl(HV_FB_SHADOW_CTL_PAUSE);
        fb_set_active(true);
        printf("\nHV: SAFE RESET on cpu%d: %s\n", smp_id(), why);
        printf("HV:   EL2  ELR=0x%lx ESR=0x%lx FAR=0x%lx\n",
               mrs(ELR_EL2), mrs(ESR_EL2), mrs(FAR_EL2));
        printf("HV:   EL12 ELR=0x%lx ESR=0x%lx FAR=0x%lx\n",
               mrs(ELR_EL12), mrs(ESR_EL12), mrs(FAR_EL12));
        if (cpu_features->apple_sysregs_unlocked) {
            printf("HV:   L2C_ERR_STS=0x%lx ADR=0x%lx INF=0x%lx\n",
                   mrs(SYS_IMP_APL_L2C_ERR_STS), mrs(SYS_IMP_APL_L2C_ERR_ADR),
                   mrs(SYS_IMP_APL_L2C_ERR_INF));
        }
        /* Nobody reads the screen of an unattended trial, and its watchdog is running. */
        if (!hv_windows_trial_running()) {
            printf("HV: pausing 10s before reset...\n");
            iodev_console_flush();
            mdelay(10000);
        }
    } else {
        printf("HV: reset requested: %s (NVMe shutdown first, else park)\n", why);
    }
    flush_and_reboot();
}

int hv_windows_configure(u64 flags)
{
    const struct hv_soc_caps *caps = hv_soc_caps_get();

    if (hv_windows_initialized ||
        ((hv_windows_flags & HV_WINDOWS_CPUFREQ) && !(flags & HV_WINDOWS_CPUFREQ)) ||
        flags & ~(HV_WINDOWS_GUEST_COMPAT | HV_WINDOWS_FB_SHADOW | HV_WINDOWS_SERIAL_CAPTURE |
                  HV_WINDOWS_SERIAL_CDC | HV_WINDOWS_MTP | HV_WINDOWS_CPUFREQ | HV_WINDOWS_TSO |
                  HV_WINDOWS_NESTED_EL2 | HV_WINDOWS_SOFT_GIC_TRAPALL))
        return -1;
    if ((flags & (HV_WINDOWS_NESTED_EL2 | HV_WINDOWS_SOFT_GIC_TRAPALL)) && !caps->supports_nv2)
        return -1;
    if ((flags & HV_WINDOWS_NESTED_EL2) && !(flags & HV_WINDOWS_SOFT_GIC_TRAPALL))
        flags |= HV_WINDOWS_SOFT_GIC_TRAPALL;
    if ((flags & HV_WINDOWS_SERIAL_CDC) &&
        ((flags & HV_WINDOWS_SERIAL_CAPTURE) || uartproxy_iodev < IODEV_USB0 ||
         uartproxy_iodev >= IODEV_USB0 + USB_IODEV_COUNT))
        return -1;
    if ((flags & HV_WINDOWS_GUEST_COMPAT) && !hv_absent_pmuv3())
        return -1;
    if ((flags & HV_WINDOWS_CPUFREQ) && !caps->supports_cpufreq_hvc)
        return -1;
    if ((flags & HV_WINDOWS_MTP) && !caps->supports_mtp_handoff)
        return -1;
    if ((flags & HV_WINDOWS_SERIAL_CAPTURE) && !hv_windows_serial_available())
        return -1;
    hv_windows_flags = flags;
    return 0;
}

int hv_windows_configure_ecpu(u64 state, u64 khz)
{
    /* One request per resident, before initialization, bound to the ADT table entry. */
    if (hv_windows_initialized || hv_windows_ecpu_state ||
        !hv_soc_caps_get()->supports_t8142_ecpu_cfg ||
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
    return hv_soc_caps_get()->absent_pmuv3;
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

static bool hv_apcie_msi_params(int node, u32 *shared_out, u32 *msiaddr_off_out)
{
    if (adt_is_compatible(adt, node, "apcie,t8103") ||
        adt_is_compatible(adt, node, "apcie,t6000") ||
        adt_is_compatible(adt, node, "apcie,t8112")) {
        *shared_out = 6;
        *msiaddr_off_out = 0x168;
        return true;
    }
    if (adt_is_compatible(adt, node, "apcie,t6020") ||
        adt_is_compatible(adt, node, "apcie,t6031")) {
        *shared_out = 8;
        *msiaddr_off_out = 0x16c;
        return true;
    }
    if (adt_is_compatible(adt, node, "apcie,t8122") ||
        adt_is_compatible(adt, node, "apcie,t6030") ||
        adt_is_compatible(adt, node, "apcie,t8132") ||
        adt_is_compatible(adt, node, "apcie,t6040") ||
        adt_is_compatible(adt, node, "apcie,t6041") ||
        adt_is_compatible(adt, node, "apcie,t8140")) {
        *shared_out = 7;
        *msiaddr_off_out = 0x16c;
        return true;
    }
    if (adt_is_compatible(adt, node, "apcie,t6050") ||
        adt_is_compatible(adt, node, "apcie,t6051")) {
        *shared_out = 16;
        *msiaddr_off_out = 0x16c;
        return true;
    }
    /* Cleanly skip apcie,t8142, apcie,t8152, and any unrecognized controller. */
    return false;
}

void hv_windows_disable_nested_el2(void)
{
    hv_windows_flags &= ~(HV_WINDOWS_NESTED_EL2 | HV_WINDOWS_SOFT_GIC_TRAPALL);

    /*
     * When FEAT_NV2 GICv2m arms apcie/apcie0 PORT_MSIADDR (+0x168 on M1/M2
     * base, +0x16c on M2 Pro/Max and M3+) to 0xfffff040 (GICv2m MSI_SETSPI_NS)
     * and AuroraBios disarms Virtualization back to bare-metal EL1, restore
     * 0xfffff000 so HalExtAppleInterruptController's native AIC V2m bank
     * receives PCIe MSIs.
     *
     * Derive controller path, shared register count, per-port reg stride
     * ((reg_count - shared) / #ports), and MSIADDR offset from the live ADT,
     * requiring active PMGR power and an existing pci-bridge<n> child before
     * any exception-guarded MMIO access.
     */
    if (adt) {
        const char *apcie_path = "/arm-io/apcie";
        int path[8];
        int node = adt_path_offset_trace(adt, apcie_path, path);
        if (node < 0) {
            apcie_path = "/arm-io/apcie0";
            node = adt_path_offset_trace(adt, apcie_path, path);
        }

        u32 shared = 0, msiaddr_off = 0, nports = 0, reg_len = 0;
        if (node >= 0 && hv_apcie_msi_params(node, &shared, &msiaddr_off) &&
            ADT_GETPROP(adt, node, "#ports", &nports) >= 0 && nports && nports <= 8 &&
            adt_getprop(adt, node, "reg", &reg_len) && reg_len % 16 == 0) {
            u32 reg_count = reg_len / 16;
            if (reg_count >= shared + 3 * nports && (reg_count - shared) % nports == 0 &&
                pmgr_adt_is_powered(apcie_path) == 1) {
                u32 per_port = (reg_count - shared) / nports;
                u32 max_ports = (reg_count - shared) / per_port;
                u32 port_count = nports < max_ports ? nports : max_ports;
                for (u32 i = 0; i < port_count; i++) {
                    char bridge[64];
                    snprintf(bridge, sizeof(bridge), "%s/pci-bridge%u", apcie_path, i);
                    if (adt_path_offset(adt, bridge) < 0)
                        continue;
                    u64 pbase = 0, psize = 0;
                    if (adt_get_reg(adt, path, "reg", (int)(shared + i * per_port), &pbase,
                                    &psize) != 0 ||
                        !pbase || psize < 0x200)
                        continue;
                    int before = exc_count;
                    exc_guard = GUARD_MARK | GUARD_SILENT;
                    u32 msicfg = read32(pbase + 0x124);
                    u32 msiaddr = (msicfg & 1u) ? read32(pbase + msiaddr_off) : 0;
                    bool restored = false;
                    if (exc_count == before && (msicfg & 1u) != 0 && msiaddr == 0xfffff040u) {
                        write32(pbase + msiaddr_off, 0xfffff000u);
                        sysop("dsb sy");
                        restored = (exc_count == before);
                    }
                    exc_guard = GUARD_OFF;
                    if (restored)
                        printf("HV: restored %s port%u MSIADDR (+0x%x) to 0xfffff000 for EL1 AIC\n",
                               apcie_path, i, msiaddr_off);
                }
            }
        }
    }

    if (chip_id == T8103)
        hv_vgic3_set_it_lines(20u);
}

void hv_refresh_cntpct_fastpath_cpu(void)
{
    u32 cpu = smp_id();
    if (cpu >= MAX_CPUS)
        return;

    const struct hv_soc_caps *caps = hv_soc_caps_get();
    u8 mode = HV_CNTPCT_FASTPATH_OFF;
    if (caps->supports_sysreg_fastpath && caps->trap_el1_cntpct && hv_nv2_fast_cntpct_allowed()) {
        mode = __atomic_load_n(&timer_windows_ready, __ATOMIC_ACQUIRE) ? HV_CNTPCT_FASTPATH_ALIAS
                                                                       : HV_CNTPCT_FASTPATH_DIRECT;
    }
    __atomic_store_n(&hv_cntpct_fastpath_cpu[cpu], mode, __ATOMIC_RELEASE);
}

void hv_refresh_pmccntr_fastpath(void)
{
    const struct hv_soc_caps *caps = hv_soc_caps_get();
    u64 flags = 0;

    /*
     * Where aura redirects the guest's vectors to answer the absent PMUv3 registers, these reads
     * have to reach hv_exc_sync(): they are how hv_track_t8142_undef_vector() sees a new vector
     * table in time.  The NT kernel installs its vectors and reads PMCCNTR_EL0 microseconds later;
     * answered in assembly, the ID register reads in between go unseen, the once-per-second tick is
     * too late, and Windows stops before any driver starts.
     */
    bool tracks_vectors = hv_absent_pmuv3() && hv_windows_guest_compat_enabled();

    if (caps->supports_sysreg_fastpath && !hv_nv2_cpu_armed() && !tracks_vectors) {
        flags |= BIT(HV_FASTPATH_CNTVCT_BIT) | BIT(HV_FASTPATH_CNTP_RO_BIT);
        flags |= BIT(HV_FASTPATH_ARCH_IDREGS_BIT);
        if (cpu_features->apple_sysregs_unlocked)
            flags |= BIT(HV_FASTPATH_APPLE_PMC0_BIT);
        else
            flags |= BIT(HV_FASTPATH_SW_PMCCNTR_BIT);
        if (__atomic_load_n(&timer_windows_ready, __ATOMIC_ACQUIRE))
            flags |= BIT(HV_FASTPATH_TICKS_ALIAS_BIT);
    }

    __atomic_store_n(&hv_sysreg_fastpath_flags, flags, __ATOMIC_RELEASE);
    hv_refresh_cntpct_fastpath_cpu();
}

bool hv_windows_soft_gic_trapall_enabled(void)
{
    return (__atomic_load_n(&hv_windows_flags, __ATOMIC_ACQUIRE) & HV_WINDOWS_SOFT_GIC_TRAPALL) !=
           0;
}

void hv_windows_disable_soft_gic_trapall(void)
{
    __atomic_fetch_and(&hv_windows_flags, ~(u64)HV_WINDOWS_SOFT_GIC_TRAPALL, __ATOMIC_RELEASE);
}

static bool hv_windows_hib_requested;
/* The framebuffer's fixed slot; 0 if this boot has no hibernation (hv_hib_layout.h). */
static u64 hv_windows_hib_fb;
static int hv_windows_exit_once;

bool hv_guest_nvme_reset_close(void)
{
    /*
     * Before guest entry the guest has written nothing: an early carrier failure resets.
     * Any guest that owns ANS (guest_owns_ans or winhib=1) gets an explicit CC.SHN shutdown.
     */
    bool owns = hv_soc_caps_get()->guest_owns_ans || hv_windows_hib_requested;
    if (!owns || !hv_windows_entered)
        return true;
    return nvme_guest_controller_shutdown();
}

bool hv_nvme_shutdown_for_guest(void)
{
    if (!hv_soc_caps_get()->nvme_quiesce_for_guest)
        return nvme_shutdown();

    nvme_quiesce_for_next = true;
    nvme_request_normal_shutdown();
    bool ok = nvme_shutdown();
    nvme_quiesce_for_next = false;
    return ok;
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

    /* Single overall 30 s budget across all secondary CPUs (not 30 s * CPUs). */
    u64 deadline = timeout_calculate(30 * USEC_PER_SEC);
    u64 freq = mrs(CNTFRQ_EL0);
    for (int i = 0; i < MAX_CPUS; i++) {
        if (i == boot_cpu_idx)
            continue;
        spin_lock(&bhl);
        bool started = hv_started_cpus[i] || hv_setup_pending[i];
        spin_unlock(&bhl);
        if (!started)
            continue;
        printf("HV: Waiting for CPU %d to exit\n", i);
#ifdef ESP_STAGE2
        hv_fb_logstrip_refresh();
#endif
        /* Kick again (see hv_windows_request_exit()); bounded by the shared 30 s deadline. */
        hv_kick_cpu(i);
        u64 now = mrs(CNTPCT_EL0);
        u32 rem_ms = 1;
        if (now < deadline && freq) {
            u64 rem = ((deadline - now) * 1000ULL) / freq;
            rem_ms = rem > 30000ULL ? 30000U : (rem ? (u32)rem : 1U);
        }
        u64 ignored;
        if (smp_wait_timed(i, &ignored, rem_ms)) {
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

    u64 before = hv_guest_actlr_read();
    u64 target = before | ACTLR_EL1_EnTSO;

    if (target != before) {
        hv_guest_actlr_write(target);
        sysop("dsb sy");
        sysop("isb");
    }

    u64 after = hv_guest_actlr_read();
    if (after & ACTLR_EL1_EnTSO) {
        printf("HV: TSO enabled (AIDR_EL1=0x%lx ACTLR_EL12=0x%lx -> 0x%lx)\n", aidr, before, after);
    } else {
        printf("HV: WARNING: TSO bit did not stick (AIDR_EL1=0x%lx ACTLR_EL12=0x%lx -> 0x%lx); "
               "enroll a kcbz=0 Mach-O Stage 1 to unlock ACTLR_EL1\n",
               aidr, before, after);
    }
}

extern unsigned int psci_num_cores;

u64 hv_csm_query_caps(u64 *cpu_count_out, u64 *xfer_base_out)
{
    u64 caps = 0;
    u64 aidr = mrs(AIDR_EL1);
    u64 actlr = hv_guest_actlr_read();
    u64 xfer_base = hv_xfer_doorbell_base();

    if (aidr & AIDR_EL1_TSO)
        caps |= HV_CSM_CTL_CAP_TSO_SUP;
    if (actlr & ACTLR_EL1_EnTSO)
        caps |= HV_CSM_CTL_CAP_TSO_ACTIVE;
    if (hv_nv2_cpu_armed())
        caps |= HV_CSM_CTL_CAP_NV2_ARMED;
    if (xfer_base)
        caps |= HV_CSM_CTL_CAP_XFER_READY;
#ifdef AURA_CSM_SMC
    if (hv_csm_power_available())
        caps |= HV_CSM_CTL_CAP_POWER;
#endif
    if (hv_standalone_mu_active() && hv_csm_display_available())
        caps |= HV_CSM_CTL_CAP_PROMOTION_120 | hv_csm_display_query_caps();

    if (cpu_count_out)
        *cpu_count_out = psci_num_cores ? psci_num_cores : 1;
    if (xfer_base_out)
        *xfer_base_out = xfer_base;
    return caps;
}

static u64 hv_csm_saved_cnthctl;
static bool hv_csm_cnthctl_saved;

bool hv_csm_prepared(void)
{
    return hv_csm_cnthctl_saved;
}

static u64 standalone_guest_ram_base;
static u64 standalone_guest_ram_top;
static bool hv_windows_carveout_overlaps(u64 phys_base, u64 mem_size, u64 lo, u64 hi);

bool hv_standalone_guest_ram_fast_valid(u64 pa, u64 size)
{
    if (!size || pa > UINT64_MAX - size)
        return false;
    u64 end = pa + size;
    u64 lo = __atomic_load_n(&standalone_guest_ram_base, __ATOMIC_ACQUIRE);
    u64 hi = __atomic_load_n(&standalone_guest_ram_top, __ATOMIC_ACQUIRE);
    if (!lo || hi <= lo || pa < lo || end > hi)
        return false;
    u64 img_lo = (u64)_base;
    u64 img_hi = (u64)_end;
    if (pa < img_hi && img_lo < end)
        return false;
    return true;
}

bool hv_standalone_guest_ram_valid(u64 pa, u64 size)
{
    if (!hv_standalone_guest_ram_fast_valid(pa, size))
        return false;
    u64 end = pa + size;
    if (hv_windows_carveout_overlaps(cur_boot_args.phys_base, cur_boot_args.mem_size, pa, end))
        return false;
    if (!hv_windows_check_range_ctxr(pa, size))
        return false;
    return true;
}

bool hv_csm_display_prepared(void)
{
    if (!hv_standalone_mu_active() || !hv_csm_cnthctl_saved)
        return false;
    if (boot_cpu_idx < 0 || smp_id() != boot_cpu_idx)
        return false;
    return true;
}

#ifdef AURA_CSM_SMC
bool hv_csm_power_prepared(void)
{
    return hv_csm_cnthctl_saved && hv_csm_power_available();
}

bool hv_csm_power_prepared_cached(void)
{
    return hv_csm_cnthctl_saved && hv_csm_power_probed();
}
#endif

bool hv_csm_set_tso(bool enable, u64 *caps_out)
{
    u64 aidr = mrs(AIDR_EL1);
    bool ok = false;

    if (!enable) {
        u64 before = hv_guest_actlr_read();
        u64 target = before & ~ACTLR_EL1_EnTSO;
        if (target != before) {
            hv_guest_actlr_write(target);
            sysop("dsb sy");
            sysop("isb");
        }
        hv_windows_flags &= ~HV_WINDOWS_TSO;
        hv_secondary_info.actlr_el1 = hv_guest_actlr_read();
#ifdef AURA_CSM_SMC
        hv_csm_power_close();
#endif
        if (hv_csm_cnthctl_saved) {
            msr(CNTHCTL_EL2, hv_csm_saved_cnthctl);
            sysop("isb");
            hv_secondary_info.cnthctl = hv_csm_saved_cnthctl;
            hv_csm_cnthctl_saved = false;
        }
        ok = (hv_secondary_info.actlr_el1 & ACTLR_EL1_EnTSO) == 0;
    } else if (aidr & AIDR_EL1_TSO) {
        u64 before = hv_guest_actlr_read();
        u64 target = before | ACTLR_EL1_EnTSO;
        if (target != before) {
            hv_guest_actlr_write(target);
            sysop("dsb sy");
            sysop("isb");
        }
        u64 after = hv_guest_actlr_read();
        hv_secondary_info.actlr_el1 = after;
        if (after & ACTLR_EL1_EnTSO) {
            hv_windows_flags |= HV_WINDOWS_TSO;
            ok = true;
        }
        printf("HV CSM: TSO %s (AIDR_EL1=0x%lx ACTLR=0x%lx -> 0x%lx)\n",
               ok ? "ENABLED" : "FAILED", aidr, before, after);
    }

    if (caps_out)
        *caps_out = hv_csm_query_caps(NULL, NULL);
    return ok;
}

bool hv_csm_prepare(u64 flags, u64 *caps_out)
{
    bool ok = true;

    if ((flags & HV_CSM_CTL_PREP_DISARM_NV2) && hv_nv2_cpu_armed()) {
        if (!hv_nv2_cpu_disarm())
            ok = false;
        hv_secondary_info.hcr = mrs(HCR_EL2);
    }
    if (flags & HV_CSM_CTL_PREP_WANT_TSO) {
        if (!hv_csm_set_tso(true, NULL)) {
            /* Graceful: still return live caps if silicon lacks TSO or ACTLR is locked. */
            printf("HV CSM: proceeding without hardware TSO (software barrier fallback)\n");
        }
    }
    /* Untrap CNTPCT_EL0 in EL1 during CSM mode so guest RDTSC/timer reads run in
     * 1 native cycle with zero EL2 traps (and propagate to secondary P-cores). */
    u64 cnthctl_before = mrs(CNTHCTL_EL2);
    if (!hv_csm_cnthctl_saved) {
        hv_csm_saved_cnthctl = cnthctl_before;
        hv_csm_cnthctl_saved = true;
    }
    if (!(cnthctl_before & CNTHCTL_EL1PCTEN)) {
        msr(CNTHCTL_EL2, cnthctl_before | CNTHCTL_EL1PCTEN);
        sysop("isb");
        u64 cnthctl_after = mrs(CNTHCTL_EL2);
        hv_secondary_info.cnthctl = cnthctl_after;
        printf("HV CSM: CNTPCT_EL0 untrapped (CNTHCTL=0x%lx -> 0x%lx)\n",
               cnthctl_before, cnthctl_after);
    }
    if (caps_out)
        *caps_out = hv_csm_query_caps(NULL, NULL);
    return ok;
}

static void hv_windows_log_boot_ctxr(void)
{
#ifndef RELEASE
    for (size_t i = 0; i < ARRAY_SIZE(hv_ctxr_all); i++) {
        u64 lo = 0, hi = 0;
        if (!ctxr_range(hv_ctxr_all[i].kind, &lo, &hi))
            continue;
        printf("HV: %s bounds [0x%lx, 0x%lx)\n", hv_ctxr_all[i].name, lo, hi);
    }

    if (hv_soc_caps_get()->log_tso_boot_sysregs) {
        u64 aidr = mrs(AIDR_EL1);
        u64 actlr_el2 = mrs(ACTLR_EL2);
        u64 actlr_el12 = hv_guest_actlr_read();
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
#endif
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
bool hv_windows_check_range_ctxr(u64 base, u64 size)
{
    if (!size || base > UINT64_MAX - size)
        return false;
    for (size_t i = 0; i < ARRAY_SIZE(hv_ctxr_all); i++) {
        bool is_ctrr = hv_ctxr_all[i].kind == CTRR_RANGE_C || hv_ctxr_all[i].kind == CTRR_RANGE_D;
        if (!is_ctrr && !hv_ctxr_d_enforced)
            continue;
        u64 lo = 0, hi = 0;
        bool armed = ctxr_range(hv_ctxr_all[i].kind, &lo, &hi);
        if (!hv_ctxr_guest_ram_clear(base, size, armed, lo, hi)) {
            printf("HV: range [0x%lx, 0x%lx) overlaps %s [0x%lx, 0x%lx)\n", base, base + size,
                   hv_ctxr_all[i].name, lo, hi);
            return false;
        }
    }
    return true;
}

static bool hv_windows_check_guest_ctxr(const struct boot_args *gba)
{
    if (!gba || !gba->mem_size || gba->phys_base > UINT64_MAX - gba->mem_size) {
        printf("HV: invalid guest boot_args RAM bounds\n");
        return false;
    }
    return hv_windows_check_range_ctxr(gba->phys_base, gba->mem_size);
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

static void hv_t8103_prepare_board(bool standalone);

static void hv_trap_smc_chicken(void)
{
    if (!cpu_features->apple_sysregs_unlocked || !hv_soc_caps_get()->smc_trap_chicken)
        return;
    if (is_ecore())
        reg_set(SYS_IMP_APL_EHID20, EHID20_TRAP_SMC);
    else
        reg_set(SYS_IMP_APL_HID1, HID1_TRAP_SMC);
    sysop("isb");
}

/* Where the session is, for its exit record: a host tick stage, then the exit note's step. */
static u8 hv_exit_where;

static void hv_exit_step(u8 step)
{
    hv_exit_where = step;
    pmu_set_win_note(step);
}

/* A standalone start only: a tethered host sees where hv_init() stops. */
static void hv_start_step(u8 step)
{
    if (hv_standalone_mu_active())
        hv_exit_step(step);
}
static void hv_rtc_reset_hook(void);

int hv_init(void)
{
    const struct hv_soc_caps *caps = hv_soc_caps_get();

    /*
     * The J804 proxy path never initializes the AIC (aura-pr70 238a4432 does
     * the same in sptm_virt_enter()).  T8152 has no qualified Fast IPI yet;
     * it polls instead (see hv_kick_cpu()).
     */
    if (caps->allows_no_fast_ipi && !aic)
        aic_init();
    if (!is_mac || !aic || !(cpu_features->fast_ipi || caps->allows_no_fast_ipi)) {
        printf("HV: this CPU/interrupt controller lacks the Windows backend prerequisites\n");
        return -1;
    }
    if (hv_shutdown_failed && hv_join_cpus())
        return -1;
    /* Device and guest state is single-session; reload Aura before another boot. */
    if (hv_windows_initialized) {
        printf("HV: reload the Windows personality before another session\n");
        return -1;
    }
    if (!timer_prepare_windows()) {
        printf("HV: %s: counter frequency/rate qualification failed\n", caps->name);
        return -1;
    }
    hv_windows_initialized = true;
    /* Peripheral handoffs are selected explicitly by the Windows profile. */

    hv_start_step(PMU_WIN_START_BUSES);
    if (chip_id == T8103)
        hv_t8103_prepare_board(hv_standalone_mu_active());

    /*
     * SoCs with nvme_quiesce_for_guest (T8132/T8140/T8142/T6050/T6051/T8152): Mu's
     * AppleNANDStorageDxe wakes ANS as iBoot hands it over. An earlier aura stage that read its
     * ESP (Stage 1 before a host chainload) powered ANS off; start it again and quiesce it for
     * Mu. T6040/T6041 keep nvme_quiesce_for_guest false because nvme_post_m4_keeps_live() keeps
     * ANS running across stages on M4 Pro/Max without powering it off (and RTKit quiesce times
     * out there). A failure is reported here and Mu reports its own storage bring-up.
     */
    if (caps->nvme_quiesce_for_guest && nvme_prepare_wake_handoff())
        printf("HV: %s: ANS could not be prepared for Mu's WAKE path; Mu may find no disk\n",
               caps->name);

    if (chip_id != T8103 && !(chip_id == T8132 && hv_standalone_mu_active()))
        pcie_shutdown();
    // Make sure we wake up DCP if we put it to sleep, just quiesce it to match ADT
    if (display_is_external && display_start_dcp() >= 0)
        display_shutdown(DCP_QUIESCED);
    // On tethered boots, cleanly stop any non-proxy USB CDC gadget and park
    // its DWC3 reset+clamped on DUMMY in host USB2 state before restoring HPM
    // IRQs and handing control to Mu/Windows. Standalone winmu= boots defer
    // all-port USB release until all fallible setup succeeds at the point of
    // no return in hv_boot_windows_mu_standalone(), keeping USB recovery intact
    // on early failure.
    if (caps->release_non_proxy_usb && !hv_standalone_mu_active())
        usb_release_non_proxy_for_guest(uartproxy_iodev);
    // On T6031 (J516c), iBoot leaves dart-aop's DAPF uninitialized; program it
    // from ADT dapf-instance-0 before handing control to Mu/Windows.
    if (caps->init_t6031_dapf && adt_path_offset(adt, "/arm-io/dart-aop") >= 0) {
        if (dapf_init("/arm-io/dart-aop", 1) < 0)
            printf("HV: %s: warning: dapf_init(/arm-io/dart-aop) failed\n", caps->name);
    }
    // On T6031 (J516c), iBoot leaves multi-encoder dart-ave0/dart-ave1 DAPF
    // filters uninitialized; program each preloaded encoder's DAPF from ADT
    // before handing control to Mu/Windows.
    if (caps->init_t6031_dapf) {
        static const char *const ave_nodes[] = { "/arm-io/ave0", "/arm-io/ave1" };
        static const char *const ave_darts[] = { "/arm-io/dart-ave0", "/arm-io/dart-ave1" };
        for (size_t i = 0; i < 2; i++) {
            int anode = adt_path_offset(adt, ave_nodes[i]);
            u32 preloaded = 0;
            if (anode < 0 || !ADT_GETPROP(adt, anode, "pre-loaded", &preloaded) || !preloaded)
                continue;
            if (adt_path_offset(adt, ave_darts[i]) >= 0 && dapf_init(ave_darts[i], 3) < 0)
                printf("HV: %s: warning: dapf_init(%s) failed\n", caps->name, ave_darts[i]);
        }
    }
    // Re-enable HPM interrupts for the guest on tethered platforms where USB-C is handed off.
    // Standalone winmu= boots restore HPM IRQs at the point of no return after all-port release.
    if (caps->restore_hpm_irqs && !hv_standalone_mu_active())
        usb_hpm_restore_irqs(caps->restore_proxy_hpm_irqs);
    hv_windows_log_boot_ctxr();
    hv_sleep_init();
    /* Both the USB launcher and standalone Mu can resume a Windows image.
     * Drivers compare this boot tag across all SoCs even when standby is disabled. */
    hv_s2r_soc_tag_init();
    hv_start_step(PMU_WIN_START_CPUS);
    if (smp_start_secondaries() < 0)
        return -1;
    hv_ipi_map_init();
    if (!hv_windows_check_el2_ctxr()) {
        hv_windows_quarantine();
        return -1;
    }
    smp_set_wfe_mode(true);
    hv_wdt_init();

    hv_pt_init();
    hv_rtc_reset_hook();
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
    // (hv_exc_sysreg.c, SYSREG_ISS(ID_AA64PFR0_EL1) case) for whatever UEFI/HAL GIC
    // probing logic may still run before/alongside the native AIC HAL extension.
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
    hv_trap_smc_chicken();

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
    if (!cpu_features->apple_sysregs_unlocked || caps->require_wfi_trap) {
        hv_write_hcr(mrs(HCR_EL2) | HCR_TWI);
        printf("HV: trapping guest WFI (no CYC_OVRD on this CPU, HCR_EL2=0x%lx)\n", mrs(HCR_EL2));
    }
    if (caps->require_wfi_trap && !(mrs(HCR_EL2) & HCR_TWI)) {
        printf("HV: %s: HCR_EL2.TWI did not stick; refusing\n", caps->name);
        return -1;
    }
    if (caps->require_wfe_trap) {
        hv_write_hcr(mrs(HCR_EL2) | HCR_TWE);
        if (!(mrs(HCR_EL2) & HCR_TWE)) {
            printf("HV: %s: HCR_EL2.TWE did not stick; refusing\n", caps->name);
            return -1;
        }
    }

    if (caps->absent_pmuv3) {
        u64 mdcr = mrs(MDCR_EL2);
        mdcr &= ~(MDCR_EL2_HPMN | MDCR_EL2_HPME);
        mdcr |= MDCR_EL2_TPMCR | MDCR_EL2_TPM;
        msr(MDCR_EL2, mdcr);
        sysop("isb");
        printf("HV: %s: architectural PMUv3 trapped to synthetic EL2 backend (MDCR=0x%lx)\n",
               caps->name, mdcr);
    }

    // No guest vectors initially
    msr(VBAR_EL12, 0);

    // Trap Apple IMPDEF PMUv3 accesses (bit 56) and, on Fast-IPI targets,
    // trap EL1 IPI_RR/IPI_SR/IPI_CR accesses (bit 16 = HACR_TRAP_IPI) so EL2
    // can tag guest-originated Fast-IPIs before the target core takes the FIQ.
    // The generic Python HV.init() path sets hacr.TRAP_IPI=1, whereas
    // boot_windows.py returns early to preserve C-owned HCR/HACR policy.
    hv_dbg_printf("DEBUG: setting up HACR\n");
    if (cpu_features->apple_sysregs_unlocked) {
        uint64_t hacr_val = mrs(HACR_EL2) | BIT(56);
        if (cpu_features->fast_ipi)
            hacr_val |= BIT(16);
        msr(HACR_EL2, hacr_val);
    }

    //
    // m1n1_windows change: initialize PSCI.
    //
    hv_dbg_printf("DEBUG: setting up PSCI\n");
    hv_psci_init();

    // Compute tick interval
    hv_tick_interval = mrs(CNTFRQ_EL0) / HV_TICK_RATE;
    hv_wfi_wake_interval = mrs(CNTFRQ_EL0) / HV_WFI_WAKE_RATE;

    printf("HV: Host tick timer: %s\n", hv_host_timer_name());

    hv_has_ecv = mrs(ID_AA64MMFR0_EL1) & (0xfULL << 60);

    if (caps->ecv_broken && hv_has_ecv) {
        printf("HV: %s: ECV disabled; using direct-counter fallback\n", caps->name);
        hv_has_ecv = false;
    }

    if (hv_has_ecv) {
        printf("HV: ECV enabled\n");
        msr(CNTHCTL_EL2, CNTHCTL_EL1NVVCT | CNTHCTL_EL1NVPCT | CNTHCTL_EL1TVT | CNTHCTL_EL1PCTEN);
        hv_secondary_tick_interval = mrs(CNTFRQ_EL0) / HV_SLOW_TICK_RATE;
    } else {
        printf("HV: No ECV supported\n");
        if (caps->trap_el1_cntpct && caps->trap_el1_cntp_timer) {
            msr(CNTHCTL_EL2, 0);
            printf("HV: %s: trapping EL1 CNTP timer and counter accesses for reflection\n",
                   caps->name);
        } else if (caps->trap_el1_cntp_timer) {
            msr(CNTHCTL_EL2, CNTHCTL_EL1PCTEN);
            printf("HV: %s: trapping EL1 CNTP timer accesses for reflection\n", caps->name);
        } else {
            msr(CNTHCTL_EL2, CNTHCTL_EL1PTEN | CNTHCTL_EL1PCTEN);
        }

        if (caps->lower_tick_when_fb_paused && caps->poll_timer_rearm &&
            !(hv_windows_flags & HV_WINDOWS_FB_SHADOW)) {
            hv_tick_interval = mrs(CNTFRQ_EL0) / HV_WFI_WAKE_RATE;
            hv_secondary_tick_interval = hv_tick_interval;
            printf("HV: %s: native FB active; host tick lowered to %u Hz\n",
                   caps->name, HV_WFI_WAKE_RATE);
        } else {
            hv_secondary_tick_interval =
                caps->slow_primary_tick ? mrs(CNTFRQ_EL0) / HV_SLOW_TICK_RATE : hv_tick_interval;
        }
    }

    if (caps->allows_no_fast_ipi && !hv_fast_ipi()) {
        /*
         * Polling IPI path: no hardware Fast IPI is qualified on this SoC yet,
         * so cap both primary and secondary host ticks at HV_WFI_WAKE_RATE
         * (250 Hz) instead of burning 5000 Hz ticks while keeping IPI polling
         * responsive; lower_tick_when_fb_paused lowers the primary tick further
         * to HV_WINDOWS_IDLE_TICK_RATE (100 Hz) once direct scanout takes over.
         */
        u64 poll = mrs(CNTFRQ_EL0) / HV_WFI_WAKE_RATE;
        if (hv_tick_interval < poll)
            hv_tick_interval = poll;
        hv_secondary_tick_interval = poll;
        printf("HV: %s: no Fast IPI; polling guest IPIs at %u Hz on every CPU\n",
               caps->name, HV_WFI_WAKE_RATE);
    } else if (caps->allows_no_fast_ipi) {
        printf("HV: %s: kicking guest CPUs with Fast IPIs (measured, launcher opted in)\n",
               caps->name);
    }

    hv_configure_guest_wfi_mode();
    hv_dart_gen3_tlbi_init();
    hv_windows_mtp_init();

    sysop("dsb ishst");
    sysop("tlbi alle1is");
    sysop("dsb ish");
    sysop("isb");
    if (!hv_windows_mtp_prepare()) {
        if (hv_standalone_mu_active() && chip_id == T8132 && hv_windows_mtp_disable()) {
            printf("HV: T8132 standalone MTP handoff unavailable; continuing with aura,windows-mtp-disabled=1\n");
            hv_windows_flags &= ~HV_WINDOWS_MTP;
        } else {
            hv_windows_quarantine();
            return -1;
        }
    }
    hv_windows_ready = true;
    return 0;
}

static void hv_set_gxf_vbar(void)
{
    msr(SYS_IMP_APL_VBAR_GL1, _hv_vectors_start);
}


/* Apply the explicit E boot state once, before any device handoff of guest entry. */
static bool hv_windows_apply_ecpu(void)
{
    if (hv_soc_caps_get()->t6000_boot_pstate && !hv_windows_ecpu_attempted) {
        hv_windows_ecpu_attempted = true;
        if (cpufreq_t6000_windows_boot())
            printf("HV: T6000 P-cluster boot state not applied\n");
    }
    if ((hv_windows_flags & HV_WINDOWS_CPUFREQ) && hv_soc_caps_get()->supports_t6031_boot_dvfs) {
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
    if (!hv_soc_caps_get()->quiesce_guest_vtimer)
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

int hv_start(void *entry, u64 regs[4])
{
    int ret = hv_start_session(entry, regs);
#ifdef AURA_CSM_SMC
    hv_csm_power_close();
#endif
    const char *why = ret == 1 ? "guest SYSTEM_OFF" :
                      ret == 2 ? "guest SYSTEM_RESET" :
                                 "guest session failed or refused";
    hv_sdxc_t6050_teardown(why);
    hv_tbt_t6050_teardown();
    return ret;
}

static bool standalone_mu_active;

bool hv_standalone_mu_active(void)
{
    return standalone_mu_active;
}

static u64 standalone_uart_base;
#define STANDALONE_UART_RING 65536
static char standalone_uart_ring[STANDALONE_UART_RING];
static u32 standalone_uart_total;

static bool handle_standalone_uart(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    UNUSED(width);
    u64 off = addr - standalone_uart_base;
    if (!write) {
        *val = (off == 0x10) ? 0x6 : 0; /* UTRSTAT: TXBE | TXE */
        return true;
    }
    if (off == 0x20) { /* UTXH */
        u8 c = (u8)(*val & 0xff);
        u32 idx = __atomic_fetch_add(&standalone_uart_total, 1, __ATOMIC_RELAXED);
        __atomic_store_n(&standalone_uart_ring[idx % STANDALONE_UART_RING], (char)c,
                         __ATOMIC_RELAXED);
    }
    return true;
}

bool hv_standalone_uart_try_fast_access(struct exc_info *ctx, u64 esr, u64 ipa)
{
    u64 base = __atomic_load_n(&standalone_uart_base, __ATOMIC_ACQUIRE);
    if (!base || (ipa & ~0xfffULL) != (base & ~0xfffULL))
        return false;
    if ((FIELD_GET(ESR_ISS_DABORT_DFSC, esr) & 0x3c) != 0x04)
        return false;
    if (!(esr & ESR_ISS_DABORT_ISV) ||
        (esr & (ESR_ISS_DABORT_S1PTR | ESR_ISS_DABORT_CM | ESR_ISS_DABORT_EA | ESR_ISS_DABORT_FnV)))
        return false;

    u64 off = ipa - base;
    bool is_write = (esr & ESR_ISS_DABORT_WnR) != 0;
    u32 srt = FIELD_GET(ESR_ISS_DABORT_SRT, esr);
    if (!is_write) {
        if (off != 0x10)
            return false;
        if (srt < 31)
            ctx->regs[srt] = 0x6; /* UTRSTAT: TXBE | TXE */
        return true;
    }
    if (off != 0x20)
        return false;
    u8 c = (srt < 31) ? (u8)(ctx->regs[srt] & 0xff) : 0;
    u32 idx = __atomic_fetch_add(&standalone_uart_total, 1, __ATOMIC_RELAXED);
    __atomic_store_n(&standalone_uart_ring[idx % STANDALONE_UART_RING], (char)c, __ATOMIC_RELAXED);
    return true;
}

u32 hv_standalone_uart_tail(void (*emit)(void *ctx, u8 c), void *ctx)
{
    u32 total = __atomic_load_n(&standalone_uart_total, __ATOMIC_ACQUIRE);
    if (!emit || !total)
        return total;
    u32 avail = total < STANDALONE_UART_RING ? total : STANDALONE_UART_RING;
    u32 len = avail < 4096U ? avail : 4096U;
    u32 start = total - len;
    for (u32 i = 0; i < len; i++) {
        u8 c = (u8)__atomic_load_n(&standalone_uart_ring[(start + i) % STANDALONE_UART_RING],
                                   __ATOMIC_RELAXED);
        emit(ctx, c);
    }
    return total;
}

static bool hv_t8103_hpm_match(char *hpm_path, void *skip_idx_ptr)
{
    int skip_idx = skip_idx_ptr ? *(int *)skip_idx_ptr : -1;
    if (skip_idx >= 0) {
        size_t len = strlen(hpm_path);
        if (len >= 4 && !memcmp(hpm_path + len - 4, "hpm", 3)) {
            int idx = hpm_path[len - 1] - '0';
            if (idx == skip_idx)
                return false;
        }
    }
    return true;
}

static int hv_t8103_hpm_wake_one(char *hpm_path, tps6598x_dev_t *tps, void *unused)
{
    (void)unused;
    if (tps6598x_powerup(tps) < 0)
        printf("HV: %s HPM %s: SSPS 0 (powerup) failed\n", hv_soc_caps_get()->name, hpm_path);
    else
        printf("HV: %s HPM %s: awake in S0 active state (VBUS sourcing enabled)\n",
               hv_soc_caps_get()->name, hpm_path);
    return HPM_ACTION_CONTINUE;
}

/*
 * A standalone boot has no host to prepare the board, and the ESP path never runs usb_init().
 * Power the built-in keyboard/trackpad SPI controller and wake every USB-C port controller from
 * iBoot's sleep into S0, so the ports source VBUS for the guest. A part that is missing or does
 * not answer is logged and skipped.
 */
static void hv_standalone_prepare_board(void)
{
    const struct hv_soc_caps *caps = hv_soc_caps_get();

    if (!caps->standalone_board_prep)
        return;
    if (adt_path_offset(adt, "/arm-io/spi3") >= 0 && pmgr_adt_power_enable("/arm-io/spi3") < 0)
        printf("HV: %s: /arm-io/spi3 not powered; no built-in keyboard or trackpad\n", caps->name);
    if (tps6598x_foreach_hpm(hv_t8103_hpm_match, hv_t8103_hpm_wake_one, NULL) != HPM_FOREACH_MATCH)
        printf("HV: %s: no USB-C port controller to wake\n", caps->name);
}

static bool t8103_board_prepared = false;

static void hv_t8103_prepare_board(bool standalone)
{
    if (t8103_board_prepared)
        return;
    t8103_board_prepared = true;

    cpufreq_init();
    pmgr_adt_power_enable("/arm-io/uart0");
    pmgr_adt_power_enable("/arm-io/gpio");
    /* Power on BCM4378 Wi-Fi/BT radio rail via SMC (/amfm function-reg_on -> gP0d).
     * smc_adt_function_set() calls smc_shutdown() before returning so Windows
     * AppleSmcGpio cleanly starts its own RTKit session. */
    smc_adt_function_set("/amfm", "function-reg_on", 1, 100);
    if (pcie_init() == 0) {
        /* Bring up T8103 pci-bridge0 (BCM4378 Wi-Fi/BT): RC run, REFCLK, PERST# GPIO, LTSSM, RID2SID. */
        u64 rc_base = 0x680000000ULL;
        u64 port0 = 0x681000000ULL;
        u64 phy_lane = 0x680084000ULL;
        u64 gpio_base = 0x23c100000ULL;
        u32 perst_pin = 0x98;
        u32 clkreq_pin = 0x96;
        int br = adt_path_offset(adt, "/arm-io/apcie/pci-bridge0");
        if (br >= 0) {
            u32 fp[4];
            if (adt_getprop_copy(adt, br, "function-perst", fp, sizeof(fp)) == sizeof(fp))
                perst_pin = fp[2];
            if (adt_getprop_copy(adt, br, "function-clkreq", fp, sizeof(fp)) == sizeof(fp))
                clkreq_pin = fp[2];
        }
        if (!(read32(rc_base + 0x58) & BIT(0))) {
            set32(rc_base + 0x50, BIT(0));
            poll32(rc_base + 0x58, BIT(0), BIT(0), 250000);
        }
        u64 perst_reg = gpio_base + 4ULL * perst_pin;
        u64 clkreq_reg = gpio_base + 4ULL * clkreq_pin;
        /* Mux CLKREQ0# (pin 150) to PERIPH1 with input buffer enabled (t8103.dtsi pcie_pins). */
        mask32(clkreq_reg, 0x26f, 0x220);
        set32(port0 + 0x800, BIT(0) | BIT(8)); /* PORT_APPCLK_EN | PORT_APPCLK_CGDIS */
        mask32(perst_reg, 0x27f, 0x202);       /* Assert PERST# GPIO low */
        udelay(1000);
        set32(phy_lane + 0x4, BIT(15));        /* PHY_LANE_CTL_CFGACC */
        set32(phy_lane + 0x0, BIT(0));         /* REFCLK0REQ */
        poll32(phy_lane + 0x0, BIT(2), BIT(2), 50000);
        set32(phy_lane + 0x0, BIT(1));         /* REFCLK1REQ */
        poll32(phy_lane + 0x0, BIT(3), BIT(3), 50000);
        clear32(phy_lane + 0x4, BIT(15));
        set32(phy_lane + 0x0, BIT(9) | BIT(10)); /* REFCLKEN */
        set32(port0 + 0x810, BIT(0) | BIT(8));   /* PORT_REFCLK_EN | PORT_REFCLK_CGDIS */
        udelay(1000);
        set32(port0 + 0x814, BIT(0));          /* PORT_PERST_OFF */
        mask32(perst_reg, 0x27f, 0x203);       /* Deassert PERST# GPIO high */
        mdelay(110);
        poll32(port0 + 0x804, BIT(0), BIT(0), 250000); /* PORT_STATUS_READY */
        write32(port0 + 0x080, BIT(0));        /* PORT_LTSSMCTL_START */
        int link_err = poll32(port0 + 0x208, BIT(0), BIT(0), 500000);
        /* Map RID -> SID for Wi-Fi (01:00.0 -> SID 0), BT (01:00.1 -> SID 1), RP (00:00.0 -> SID 0). */
        write32(port0 + 0x828 + 0, BIT(31) | (0u << 16) | (1u << 8) | 0u);
        write32(port0 + 0x828 + 4, BIT(31) | (1u << 16) | (1u << 8) | 1u);
        write32(port0 + 0x828 + 8, BIT(31) | (0u << 16) | 0u);
        /* Arm apcie0 port0 hardware MSI doorbell (0xfffff040 for GICv2m under nested EL2,
         * 0xfffff000 for native AIC1 [704, 736) bare-metal EL1). */
        u32 msi_addr = hv_windows_nested_el2_enabled() ? 0xfffff040u : 0xfffff000u;
        write32(port0 + 0x168, msi_addr);       /* PORT_MSIADDR */
        write32(port0 + 0x128, 0u);             /* PORT_MSIBASE (vector 0 -> AIC1 704) */
        write32(port0 + 0x124, (5u << 4) | 1u); /* PORT_MSICFG: ilog2(32)<<4 | PORT_MSICFG_EN */
        /* Put pcie0_dart_0 (0x681008000, dart,t8020) into hardware bypass for all 16
         * streams so BCM4378 Wi-Fi/BT can DMA directly to coherent physical RAM. */
        u64 dart_base = 0x681008000ULL;
        u32 cfg = read32(dart_base + 0x60);
        if (!(cfg & BIT(15))) {
            for (u32 sid = 0; sid < 16; sid++)
                write32(dart_base + 0x100 + 4 * sid, BIT(8) | BIT(12));
            write32(dart_base + 0xfc, 0xffff);
            write32(dart_base + 0x34, 0xffff);
            write32(dart_base + 0x20, BIT(20));
            sysop("dsb sy");
        }
        u32 rp_id = read32(0x690000000ULL);
        u32 ep0_id = 0xffffffff;
        if (link_err == 0) {
            u32 bus_val = (read32(0x690000018ULL) & 0xff000000u) | 0x00010100u;
            write32(0x690000018ULL, bus_val);
            sysop("dsb sy");
            ep0_id = read32(0x690100000ULL);
        }
        printf("HV: T8103 pcie0 link=%s sts=0x%x rp=0x%08x ep0=0x%08x\n",
               link_err == 0 ? "UP" : "DOWN", read32(port0 + 0x208), rp_id, ep0_id);
    } else {
        printf("HV: T8103 pcie_init() FAILED\n");
    }
    pmgr_adt_power_enable("/arm-io/nub-gpio");
    pmgr_adt_power_enable("/arm-io/spi3");
    pmgr_adt_power_enable("/arm-io/fpwm");
    pmgr_adt_power_enable("/arm-io/i2c0");

    /* Wake CD3217 USB-C PD controllers into S0 active DRP state so guest ports
     * source 5V VBUS to unpowered USB devices/hubs. In proxy mode, skip the
     * active USB CDC proxy port so the host link stays untouched. */
    int skip_idx = -1;
    if (!standalone && uartproxy_iodev >= IODEV_USB0 &&
        uartproxy_iodev < IODEV_USB0 + USB_IODEV_COUNT)
        skip_idx = (int)(uartproxy_iodev - IODEV_USB0);
    tps6598x_foreach_hpm(hv_t8103_hpm_match, hv_t8103_hpm_wake_one, &skip_idx);
}

#define SMC_KEY_MBSE  0x4d425345U /* MBSE */
#define SMC_MBSE_OFFW 0x6f666677U /* offw */
#define SMC_MBSE_OFF1 0x6f666631U /* off1 */
#define SMC_MBSE_REST 0x72657374U /* rest */
#define SMC_MBSE_PHRA 0x70687261U /* phra */

/*
 * The watchdog that bounds a restart and a power-off. Outside the NVMe close every step is short
 * (2 s SMC waits).
 * The close of a session aura itself owns is not: 12 s for the controller lock, 30 s for the flush,
 * 2 s for the queues and up to 10 s of CC.SHN, then up to 10 s for a guest's own controller. A
 * reset in the middle of it would drop the writes it waits for, so it gets a budget of its own.
 */
#define HV_WINDOWS_RESTART_BACKSTOP_S 20
#define HV_WINDOWS_RESTART_NVME_S     90

static void hv_windows_standalone_power_off(void)
{
#ifdef AURA_CSM_SMC
    hv_csm_power_close();
#endif
    /* Windows blanks the display before SYSTEM_OFF, which can leave hv_sleep_prepared
     * active (SLC off, s2idle_aon_auto set on NUB_SPMI0). Restore before NVMe/SMC/PMU. */
    if (hv_sleep_is_prepared())
        hv_sleep_ctl(HV_SLEEP_CTL_RESUME);
    /* PSCI SYSTEM_OFF: power off like Linux macsmc-reboot (MBSE = offw, PMU shutdown flag,
     * then MBSE = off1). Fall back to clearing the PMU flag and rebooting if SMC declines.
     * hv_windows_standalone_end() armed the watchdog for the NVMe close. */
    hv_exit_step(PMU_WIN_OFF);
    bool own_down = nvme_shutdown();
    bool guest_down = hv_guest_nvme_reset_close();
    bool nvme_down = own_down && guest_down;
    /* flush_and_reboot() tries a close that failed once more. */
    wdt_arm_backstop(nvme_down ? HV_WINDOWS_RESTART_BACKSTOP_S : HV_WINDOWS_RESTART_NVME_S);
    if (!nvme_down) {
        hv_exit_step(PMU_WIN_OFF_NVME);
        printf("HV: standalone power-off skipped: NVMe close not confirmed\n");
        return;
    }
    /* Adopt the SMC session the guest's SMC driver left running, with bounded 2 s waits. */
    smc_dev_t *smc = smc_init_adopt_timed(2 * USEC_PER_SEC);
    if (!smc) {
        hv_exit_step(PMU_WIN_OFF_NO_SMC);
        printf("HV: standalone power-off skipped: SMC unavailable\n");
        return;
    }
    if (smc_write_u32(smc, SMC_KEY_MBSE, SMC_MBSE_OFFW))
        printf("HV: standalone power-off: MBSE = offw failed\n");
    if (pmu_prepare_shutdown(true))
        printf("HV: standalone power-off: PMU shutdown flag unavailable, may restart\n");
    iodev_console_flush();
#ifdef ESP_STAGE2
    hv_fb_logstrip_refresh();
#endif
    hv_exit_step(PMU_WIN_OFF1);
    if (smc_write_u32(smc, SMC_KEY_MBSE, SMC_MBSE_OFF1)) {
        printf("HV: standalone power-off: MBSE = off1 failed\n");
    } else {
        /* Give SMC up to 2 s to cut rails before assuming power-off did not take. */
        mdelay(2000);
    }
    hv_exit_step(PMU_WIN_OFF_FAILED);
    printf("HV: standalone power-off: still running after off1, clearing PMU flag and restarting\n");
    pmu_prepare_shutdown(false);
    /* The SMC must stay awake for the reset that follows, see hv_windows_standalone_restart(). */
    smc_detach(smc);
}

/*
 * PSCI SYSTEM_RESET, in the order of Linux's macsmc-reboot and apple_wdt: MBSE = rest, the PMU
 * flags, then, with the disk closed, MBSE = phra, which makes the SMC restart the Mac; the
 * watchdog (flush_and_reboot()) only if it does not. The SMC's RTKit session is never shut down on
 * this path: on the simple-reconfig machines the watchdog's bark goes through the SMC, and one
 * put to sleep first left the Mac neither running nor restarted, with a black panel (J815).
 *
 * Windows has closed its disks before this call, so from the first line a watchdog bounds the
 * rest, and a fault here goes on to the reset instead of parking. The one exception is a guest
 * that drives ANS itself (J514s): MBSE = phra waits for its controller's shutdown. Without it,
 * flush_and_reboot() parks with the same warning as before, until the backstop resets the Mac.
 */
static void hv_windows_standalone_restart(void)
{
#ifdef AURA_CSM_SMC
    hv_csm_power_close();
#endif
    int armed = wdt_arm_backstop(HV_WINDOWS_RESTART_BACKSTOP_S);
    reboot_set_guest_restart();
    hv_exit_step(PMU_WIN_RESET);
    printf("HV: standalone restart: watchdog %s\n",
           armed > 0 ? "armed" : armed == 0 ? "armed, not read back" : "not available");

    if (hv_sleep_is_prepared())
        hv_sleep_ctl(HV_SLEEP_CTL_RESUME);
    pmu_prepare_shutdown(false);
    smc_dev_t *smc = smc_init_adopt_timed(2 * USEC_PER_SEC);
    if (!smc)
        printf("HV: standalone restart: SMC unavailable\n");
    else if (smc_write_u32(smc, SMC_KEY_MBSE, SMC_MBSE_REST))
        printf("HV: standalone restart: MBSE = rest failed\n");

    /* A guest that drives ANS itself (J514s): no MBSE = phra before its controller's CC.SHN. */
    wdt_arm_backstop(HV_WINDOWS_RESTART_NVME_S);
    bool guest_nvme_down = hv_guest_nvme_reset_close();
    bool own_nvme_down = nvme_shutdown();
    bool nvme_down = own_nvme_down && guest_nvme_down;
    hv_exit_step(nvme_down ? PMU_WIN_NVME_CLOSED : PMU_WIN_NVME_OPEN);
    /* flush_and_reboot() tries a close of aura's own session that failed once more. */
    wdt_arm_backstop(own_nvme_down ? HV_WINDOWS_RESTART_BACKSTOP_S : HV_WINDOWS_RESTART_NVME_S);

    if (smc && guest_nvme_down) {
        hv_exit_step(PMU_WIN_PHRA);
        if (smc_write_u32(smc, SMC_KEY_MBSE, SMC_MBSE_PHRA))
            printf("HV: standalone restart: MBSE = phra failed\n");
        else
            mdelay(1000);
        smc_detach(smc);
    }
    hv_exit_step(PMU_WIN_WDT);
}

/* A bounded trial (hv_trial.h). The tick owner steps it, the CPU that ends the session stops it. */
static u32 hv_windows_trial_seconds, hv_windows_trial_sleep_s = HV_TRIAL_SLEEP_S;
static struct hv_trial hv_windows_trial;

void hv_windows_set_trial(u32 seconds, u32 sleep_seconds)
{
    hv_windows_trial_seconds = seconds;
    hv_windows_trial_sleep_s = sleep_seconds;
}

/* Right before the guest: true if the watchdog stays on. */
static bool hv_windows_trial_start(void)
{
    if (!hv_windows_trial_seconds)
        return false;
    if (!aura_trial_enabled()) {
        printf("HV: wintrial ignored: not a trial boot\n");
        return false;
    }
    int armed = wdt_arm_backstop(HV_TRIAL_WDT_S);
    if (armed < 0) {
        printf("HV: wintrial ignored: no watchdog to arm\n");
        return false;
    }
    if (armed)
        pmu_win_note_flags(PMU_WIN_FLAG_TRIAL);
    hv_trial_begin(&hv_windows_trial, mrs(CNTPCT_EL0), mrs(CNTFRQ_EL0), hv_windows_trial_seconds);
    printf("HV: trial: this Windows session ends in a restart after %u s at the latest, one sleep "
           "of the SoC after %u s%s\n",
           hv_windows_trial_seconds, hv_windows_trial_sleep_s,
           armed ? "" : " (watchdog not read back)");
    hv_s2r_test_start(mrs(CNTPCT_EL0), mrs(CNTFRQ_EL0));
    return true;
}

bool hv_windows_trial_running(void)
{
    return hv_windows_trial.active;
}

/* The exit record (hv_exit_record.h). A fault is written once and nothing replaces it. */
static u32 hv_exit_faulted;
/* A standby step's attempt is under way: its mark must outlive what the other CPUs see of it. */
static u32 hv_exit_marked;

static void hv_windows_exit_record(const struct hv_exit_record *r)
{
    u8 raw[HV_EXIT_RECORD_LEN];
    if (!hv_exit_kind_is_fault(r->kind) &&
        (__atomic_load_n(&hv_exit_faulted, __ATOMIC_ACQUIRE) ||
         (r->kind != HV_EXIT_S2R && __atomic_load_n(&hv_exit_marked, __ATOMIC_ACQUIRE))))
        return;
    hv_exit_record_encode(r, raw);
    pmu_set_win_detail(0, raw, sizeof(raw));
}

/* The L2's error registers, which not every SoC lets EL2 read. A write would clear the error. */
static bool hv_windows_l2c_err_read(u64 *sts, u64 *adr)
{
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    sysop("isb");
    *sts = mrs(SYS_IMP_APL_L2C_ERR_STS);
    *adr = mrs(SYS_IMP_APL_L2C_ERR_ADR);
    sysop("isb");
    exc_guard = saved;
    if (exc_count == before)
        return true;
    *sts = *adr = 0;
    return false;
}

/*
 * The rest of an SError's record. Reading the L2's error registers can fault, so the record is in
 * the PMU by now; their values stay as they are.
 */
static void hv_windows_exit_serror(struct hv_exit_record *r)
{
    u64 elr = mrs(ELR_EL2), spsr = mrs(SPSR_EL2), esr = mrs(ESR_EL2), far = mrs(FAR_EL2);
    struct hv_exit_s2r_serror s = {.results = hv_s2r_test_results()};
    u8 raw[HV_EXIT_RECORD_LEN];

    s.l2c = hv_windows_l2c_err_read(&s.l2c_sts, &s.l2c_adr);
    msr(ELR_EL2, elr);
    msr(SPSR_EL2, spsr);
    msr(ESR_EL2, esr);
    msr(FAR_EL2, far);

    hv_s2r_cpu_fault(&s);
    if (!(r->esr & HV_EXIT_SERROR_ISS) && (s.attempts || hv_s2r_test_started())) {
        r->kind = HV_EXIT_S2R_SERROR;
        r->esr = hv_exit_s2r_serror_word(&s);
        r->addr = s.l2c_adr;
        r->spsr &= ~(u64)hv_exit_s2r_passed(~0u / 3);
    } else if (!r->addr) {
        r->addr = s.l2c_adr;
    }
    hv_exit_record_encode(r, raw);
    pmu_set_win_detail(0, raw, sizeof(raw));
}

void hv_windows_exit_fault(u8 kind, u64 pc, u64 esr, u64 addr, u64 spsr)
{
    if (!standalone_mu_active || !hv_windows_entered ||
        __atomic_exchange_n(&hv_exit_faulted, 1, __ATOMIC_ACQ_REL))
        return;
    bool own = kind != HV_EXIT_GUEST_SYNC && kind != HV_EXIT_GUEST_SERROR;
    struct hv_exit_record r = {
        .kind = kind,
        .cpu = smp_id(),
        .where = hv_exit_where,
        .pc = own ? pc - (u64)_base : pc,
        .esr = esr,
        .addr = addr,
        .spsr = spsr | hv_exit_s2r_passed(hv_s2r_test_results()),
    };
    hv_windows_exit_record(&r);
    pmu_set_win_note(own ? PMU_WIN_OWN_FAULT : PMU_WIN_GUEST_FAULT);
    if (hv_windows_trial.active) {
        __atomic_store_n(&hv_windows_trial.ending, true, __ATOMIC_RELEASE);
        wdt_arm_backstop(HV_TRIAL_FAULT_S);
    }
    if (kind == HV_EXIT_GUEST_SERROR || kind == HV_EXIT_OWN_SERROR)
        hv_windows_exit_serror(&r);
}

void hv_windows_exit_bugcheck(u64 code, u64 where, u64 what)
{
    if (!standalone_mu_active || !hv_windows_entered ||
        __atomic_exchange_n(&hv_exit_faulted, 1, __ATOMIC_ACQ_REL))
        return;
    hv_windows_exit_record(&(struct hv_exit_record){.kind = HV_EXIT_BUGCHECK,
                                                    .cpu = smp_id(),
                                                    .where = hv_exit_where,
                                                    .pc = where,
                                                    .esr = code,
                                                    .addr = what,
                                                    .spsr = (u64)hv_gic_cpuif_active_intid()});
}

/* A trial's own observers: each CPU's last trap, the time of the last host tick. */
static struct {
    u64 esr, elr, addr, spsr;
} hv_trial_trap[MAX_CPUS];
static u64 hv_trial_last_tick;
static u32 hv_trial_adopted, hv_trial_seen;

void hv_windows_trial_note_adopted(void)
{
    __atomic_fetch_add(&hv_trial_adopted, 1, __ATOMIC_RELAXED);
    __atomic_store_n(&hv_trial_seen, 0, __ATOMIC_RELAXED);
}

void hv_windows_trial_note_site(u32 insn, u64 out)
{
    if (!hv_windows_trial.active)
        return;
    u32 bit = hv_exit_seen_bit(insn, out);
    if ((__atomic_load_n(&hv_trial_seen, __ATOMIC_RELAXED) & bit) != bit)
        __atomic_fetch_or(&hv_trial_seen, bit, __ATOMIC_RELAXED);
}

void hv_windows_trial_note_trap(u64 esr, u64 elr, u64 far, u64 spsr)
{
    if (!hv_windows_trial.active)
        return;
    int cpu = smp_id();
    hv_trial_trap[cpu].esr = esr;
    hv_trial_trap[cpu].elr = elr;
    hv_trial_trap[cpu].addr = hv_exit_abort_ipa(esr, far, mrs(HPFAR_EL2));
    hv_trial_trap[cpu].spsr = spsr;
}

static void hv_windows_trial_stuck(u8 kind, int cpu)
{
    static u32 once;
    if (cpu < 0 || cpu >= MAX_CPUS || __atomic_exchange_n(&once, 1, __ATOMIC_ACQ_REL))
        return;
    struct hv_exit_record r = {
        .kind = kind,
        .cpu = cpu,
        .where = hv_exit_where,
        .pc = hv_trial_trap[cpu].elr,
        .esr = hv_trial_trap[cpu].esr,
        .addr = hv_trial_trap[cpu].addr ? hv_trial_trap[cpu].addr : hv_wdt_breadcrumbs_read(cpu),
        .spsr = hv_trial_trap[cpu].spsr,
    };
    hv_windows_exit_record(&r);
}

static bool hv_windows_trial_observing(void)
{
    return hv_windows_trial.active && !__atomic_load_n(&hv_windows_trial.ending, __ATOMIC_ACQUIRE);
}

/* hv_s2r_test.h: the boot core's attempts, in any standby of a trial. */
void hv_windows_s2r_mark(u32 step, int cpu, u64 cores, u32 attempt)
{
    if (!hv_windows_trial_observing())
        return;
    hv_exit_where = hv_s2r_test_where(step, HV_S2R_PHASE_ASK);
    __atomic_store_n(&hv_exit_marked, 1, __ATOMIC_RELEASE);
    hv_windows_exit_record(&(struct hv_exit_record){
        .kind = HV_EXIT_S2R, .cpu = cpu, .where = hv_exit_where, .pc = cores, .esr = attempt});
}

bool hv_windows_s2r_where(u32 step, u32 phase, u8 *where)
{
    if (!__atomic_load_n(&hv_exit_marked, __ATOMIC_ACQUIRE))
        return false;
    *where = hv_exit_where = hv_s2r_test_where(step, phase);
    return !__atomic_load_n(&hv_exit_faulted, __ATOMIC_ACQUIRE);
}

void hv_windows_s2r_phase(u32 step, u32 phase)
{
    u8 where;

    if (hv_windows_s2r_where(step, phase, &where))
        pmu_set_win_detail(1, &where, 1);
}

void hv_windows_trial_slept(u64 moved)
{
    if (__atomic_load_n(&hv_trial_last_tick, __ATOMIC_ACQUIRE))
        __atomic_store_n(&hv_trial_last_tick, mrs(CNTPCT_EL0), __ATOMIC_RELEASE);
    /* No other core runs the guest or a tick yet. */
    hv_trial_slept(&hv_windows_trial, moved, mrs(CNTFRQ_EL0));
}

u32 hv_windows_trial_sleep_limit(void)
{
    return hv_windows_trial.active ? hv_windows_trial_sleep_s : 0;
}

void hv_windows_s2r_mark_end(void)
{
    __atomic_store_n(&hv_exit_marked, 0, __ATOMIC_RELEASE);
}

/* The guest misses a core: for the next host tick, which ends the session. */
static bool hv_windows_core_lost;

void hv_windows_s2r_fail(int cpu, u32 word, u64 was, u64 is, bool lost)
{
    if (hv_windows_trial.active ? !hv_windows_trial_observing() : !lost || !standalone_mu_active)
        return;
    if (!__atomic_exchange_n(&hv_exit_faulted, 1, __ATOMIC_ACQ_REL))
        hv_windows_exit_record(&(struct hv_exit_record){.kind = HV_EXIT_S2R_FAIL,
                                                        .cpu = cpu,
                                                        .where = hv_exit_where,
                                                        .pc = was,
                                                        .esr = word,
                                                        .addr = is});
    if (lost && hv_windows_trial.active)
        __atomic_store_n(&hv_windows_trial.deadline, 0, __ATOMIC_RELEASE);
    else if (lost)
        __atomic_store_n(&hv_windows_core_lost, true, __ATOMIC_RELEASE);
}

void hv_windows_trial_lock_wait(void)
{
    if (!hv_windows_trial_observing())
        return;
    u64 limit = mrs(CNTPCT_EL0) + HV_TRIAL_STUCK_S * mrs(CNTFRQ_EL0);
    s64 owner = __atomic_load_n(&bhl.lock, __ATOMIC_ACQUIRE), first = owner;
    if (owner == smp_id())
        return;
    while (owner != -1 && mrs(CNTPCT_EL0) < limit)
        owner = __atomic_load_n(&bhl.lock, __ATOMIC_ACQUIRE);
    /* The same holder at both ends: a lock that only stays busy has many. */
    if (owner != -1 && owner == first)
        hv_windows_trial_stuck(HV_EXIT_LOCK, owner);
}

void hv_windows_trial_watch(void)
{
    u64 last = __atomic_load_n(&hv_trial_last_tick, __ATOMIC_ACQUIRE);
    if (!last || !hv_windows_trial_observing())
        return;
    u64 now = mrs(CNTPCT_EL0);
    if (now > last && now - last > HV_TRIAL_STUCK_S * mrs(CNTFRQ_EL0))
        hv_windows_trial_stuck(HV_EXIT_NO_TICK, hv_tick_owner());
}

/*
 * CPUs in the guest look after the host tick when they trap. Until the guest has started one -- and
 * a resume from hibernation is that long on the boot CPU alone -- a CPU of aura's spin table does.
 */
static int hv_trial_watcher = -1;
static bool hv_trial_watcher_stop;

static void hv_windows_trial_watcher(void)
{
    while (!__atomic_load_n(&hv_trial_watcher_stop, __ATOMIC_ACQUIRE) &&
           hv_windows_trial_observing()) {
        hv_windows_trial_watch();
        mdelay(100);
    }
}

static void hv_windows_trial_watcher_start(void)
{
    int cpu = MAX_CPUS - 1;
    if (!hv_windows_trial_observing())
        return;
    while (cpu >= 0 && (cpu == boot_cpu_idx || !smp_is_alive(cpu)))
        cpu--;
    if (cpu < 0 || mmu_init_secondary(cpu))
        return;
    __atomic_store_n(&hv_trial_last_tick, mrs(CNTPCT_EL0), __ATOMIC_RELEASE);
    __atomic_store_n(&hv_trial_watcher_stop, false, __ATOMIC_RELEASE);
    if (!smp_call0(cpu, hv_windows_trial_watcher))
        hv_trial_watcher = cpu;
}

/* Before a CPU gets other work: true if it was the watcher, whose MMU is on already. */
static bool hv_windows_trial_watcher_end(int cpu)
{
    if (cpu < 0 || cpu != hv_trial_watcher)
        return false;
    __atomic_store_n(&hv_trial_watcher_stop, true, __ATOMIC_RELEASE);
    hv_trial_watcher = -1;
    return true;
}

/* An hv_tick() stage boundary (HV_EXIT_STAGE_*), which a trial also writes to the exit record. */
static void hv_tick_stage(u8 stage)
{
    hv_exit_where = stage;
    if (hv_windows_trial_observing() && !__atomic_load_n(&hv_exit_faulted, __ATOMIC_ACQUIRE))
        pmu_set_win_detail(1, &hv_exit_where, 1);
}

/* PSCI SYSTEM_RESET (2) restarts, SYSTEM_OFF (1) powers off (restarting if that fails). */
static void __attribute__((noreturn)) hv_windows_standalone_end(int status)
{
    /* Windows has closed its disks: from the first line, a step that hangs or faults ends in a
     * reset, not in a Mac that stays on with a black panel. */
    wdt_arm_backstop(HV_WINDOWS_RESTART_NVME_S);
    reboot_set_guest_restart();
    /* Windows blanks the display before SYSTEM_OFF / SYSTEM_RESET, which can trigger
     * HV_SLEEP_CTL_PREPARE (turning SLC off and setting s2idle_aon_auto on NUB_SPMI0).
     * Always restore hardware sleep state before NVMe/SMC/PMU shutdown or reboot runs. */
    if (hv_sleep_is_prepared())
        hv_sleep_ctl(HV_SLEEP_CTL_RESUME);
    hv_csm_display_restore_gop();
#ifdef ESP_STAGE2
    hv_logstrip_clean_exit();
#endif
    if (status == 2) {
        printf("\nHV: STANDALONE SYSTEM_RESET (ret=%d)\n", status);
        hv_windows_standalone_restart();
    } else if (hv_windows_trial.active) {
        /* Nobody is there to turn the Mac on again: everything but the power-off itself. */
        printf("\nHV: STANDALONE SYSTEM_OFF in a trial: restarting instead\n");
        pmu_win_note_flags(PMU_WIN_FLAG_TRIAL_OFF);
        hv_windows_standalone_restart();
    } else {
        printf("\nHV: STANDALONE SYSTEM_OFF (ret=%d)\n", status);
        hv_windows_standalone_power_off();
    }
    flush_and_reboot();
    while (1)
        sysop("wfe");
}

bool hv_windows_rtc_hvc(u64 *regs)
{
    if (!regs || regs[0] != AURA_WIN_RTC_HVC_CALL)
        return false;

    u64 op = regs[1];
    u64 epoch_arg = regs[2];

    regs[0] = AURA_WIN_RTC_HVC_ACK;
    regs[1] = 0;
    regs[2] = 0;
    regs[3] = 0;

    if (op == AURA_RTC_HVC_OP_GET) {
        u64 epoch = 0;
        if (pmu_read_rtc_epoch(&epoch) < 0) {
            regs[1] = (u64)-1;
            return true;
        }
        regs[2] = epoch;
        return true;
    }

    if (op == AURA_RTC_HVC_OP_SET) {
        if (pmu_write_rtc_epoch(epoch_arg) < 0)
            regs[1] = (u64)-1;
        return true;
    }

    regs[1] = (u64)-22;
    return true;
}

#define HV_AFE_RESET_NODE     "/arm-io/dockchannel-mtp/mtp-transport/multi-touch"
#define HV_AFE_SMC_TIMEOUT_US (300 * 1000)

static bool hv_windows_afe_reset_get(struct smc_adt_function *fn)
{
    return smc_adt_function_get(HV_AFE_RESET_NODE, "function-afe-reset", fn) == 0;
}

static bool hv_windows_afe_reset_offered(void)
{
    struct smc_adt_function fn;
    return hv_windows_afe_reset_get(&fn);
}

bool hv_windows_afe_reset_hvc(u64 *regs)
{
    if (!regs || regs[0] != AURA_WIN_AFE_RESET_HVC_CALL)
        return false;

    u64 assert_reset = regs[1];
    struct smc_adt_function fn;

    regs[0] = AURA_WIN_AFE_RESET_HVC_ACK;
    regs[1] = (u64)-19;
    regs[2] = 0;
    regs[3] = 0;

    if (!hv_standalone_mu_active() || !hv_windows_afe_reset_get(&fn))
        return true;
    if (assert_reset > 1) {
        regs[1] = (u64)-22;
        return true;
    }

    /* The firmware runs no SMC driver, so this opens a session and leaves the SMC quiesced again,
     * as at guest entry. If a session is live after all, use it and leave it running. Either call
     * may adopt or open a session, so ask the handle which it was. */
    smc_dev_t *smc = smc_init_timed(HV_AFE_SMC_TIMEOUT_US);
    if (!smc)
        smc = smc_init_adopt_timed(HV_AFE_SMC_TIMEOUT_US);
    if (!smc) {
        regs[1] = (u64)-5;
        return true;
    }
    smc_set_timeout(smc, HV_AFE_SMC_TIMEOUT_US);
    /* The function's level is logical: 1 asserts the reset. */
    int ret = smc_adt_function_write(smc, &fn, assert_reset);
    if (smc_is_adopted(smc))
        smc_detach(smc);
    else
        smc_shutdown_timed(smc, HV_AFE_SMC_TIMEOUT_US);
    if (ret)
        printf("HV: trackpad AFE reset %s failed: %d\n", assert_reset ? "assert" : "release", ret);
    regs[1] = ret ? (u64)-5 : 0;
    return true;
}

/*
 * ACPI 6.5 Time and Alarm Device (ACPI000E) EL2 MMIO backend at HV_RTC_BASE (0xF70044000).
 *   +0x00 RTCL (R/W): read -> "RTC1"; write 1 = latch PMU RTC into W0..W3; write 2 = commit W0..W3
 *   +0x04 RTW0 (R/W): ACPI _GRT/_SRT bytes 0..3  (Year u16, Month u8, Day u8)
 *   +0x08 RTW1 (R/W): ACPI _GRT/_SRT bytes 4..7  (Hour u8, Minute u8, Second u8, Valid u8)
 *   +0x0C RTW2 (R/W): ACPI _GRT/_SRT bytes 8..11 (Milliseconds u16, TimeZone s16)
 *   +0x10 RTW3 (R/W): ACPI _GRT/_SRT bytes 12..15 (Daylight u8, Pad u8[3])
 *   +0x14 RTST (RO):  0 = last _SRT commit succeeded, 0xFFFFFFFF = failed
 */
#define HV_RTC_MAGIC      0x31435452U /* "RTC1" */
#define HV_RTC_CMD_LATCH  1U
#define HV_RTC_CMD_COMMIT 2U
#define HV_RTC_TZ_UNSPEC  2047

static bool hv_rtc_hooked;
static u32 hv_rtc_w[4];
static u32 hv_rtc_stat;
static s16 hv_rtc_tz;
static u8 hv_rtc_dst;
static DECLARE_SPINLOCK(hv_rtc_lock);

static bool hv_rtc_is_leap(u32 y)
{
    return ((y % 4u) == 0u && (y % 100u) != 0u) || ((y % 400u) == 0u);
}

static u8 hv_rtc_days_in_month(u32 y, u32 m)
{
    static const u8 days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (m < 1u || m > 12u)
        return 0;
    return (m == 2u && hv_rtc_is_leap(y)) ? 29 : days[m - 1u];
}

static void hv_rtc_epoch_to_ymd(u64 epoch, u16 *y, u8 *m, u8 *d, u8 *hr, u8 *mn, u8 *sc)
{
    u64 days = epoch / 86400ULL;
    u64 rem = epoch % 86400ULL;
    s64 z = (s64)days + 719468LL;
    s64 era = (z >= 0 ? z : z - 146096LL) / 146097LL;
    u64 doe = (u64)(z - era * 146097LL);
    u64 yoe = (doe - doe / 1460ULL + doe / 36524ULL - doe / 146096ULL) / 365ULL;
    s64 yr = (s64)yoe + era * 400LL;
    u64 doy = doe - (365ULL * yoe + yoe / 4ULL - yoe / 100ULL);
    u64 mp = (5ULL * doy + 2ULL) / 153ULL;
    u64 day = doy - (153ULL * mp + 2ULL) / 5ULL + 1ULL;
    u64 mon = mp < 10ULL ? mp + 3ULL : mp - 9ULL;
    if (mon <= 2ULL)
        yr += 1LL;
    *y = (u16)yr;
    *m = (u8)mon;
    *d = (u8)day;
    *hr = (u8)(rem / 3600ULL);
    *mn = (u8)((rem % 3600ULL) / 60ULL);
    *sc = (u8)(rem % 60ULL);
}

static int hv_rtc_ymd_to_epoch(u16 y, u8 m, u8 d, u8 hr, u8 mn, u8 sc, u64 *out_epoch)
{
    if (y < 2020u || y > 2099u || m < 1u || m > 12u || d < 1u || d > hv_rtc_days_in_month(y, m) ||
        hr > 23u || mn > 59u || sc > 59u)
        return -1;
    s64 yr = (s64)y - (m <= 2u ? 1LL : 0LL);
    s64 era = (yr >= 0 ? yr : yr - 399LL) / 400LL;
    u64 yoe = (u64)(yr - era * 400LL);
    u64 doy = (153ULL * (m > 2u ? (u64)(m - 3u) : (u64)(m + 9u)) + 2ULL) / 5ULL + d - 1ULL;
    u64 doe = yoe * 365ULL + yoe / 4ULL - yoe / 100ULL + doy;
    s64 days = era * 146097LL + (s64)doe - 719468LL;
    if (days < 0)
        return -1;
    *out_epoch = (u64)days * 86400ULL + (u64)hr * 3600ULL + (u64)mn * 60ULL + (u64)sc;
    return 0;
}

static bool hv_rtc_mmio(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);

    if (addr < HV_RTC_BASE || addr >= HV_RTC_BASE + HV_RTC_SIZE) {
        if (!write) {
            val[0] = 0;
            if (width > 3)
                val[1] = 0;
        }
        return true;
    }
    if (write && width != 2)
        return true;

    u64 off = addr - HV_RTC_BASE;

    spin_lock(&hv_rtc_lock);
    if (!write) {
        u32 out = 0;
        switch (off) {
            case 0x00:
                out = HV_RTC_MAGIC;
                break;
            case 0x04:
                out = hv_rtc_w[0];
                break;
            case 0x08:
                out = hv_rtc_w[1];
                break;
            case 0x0c:
                out = hv_rtc_w[2];
                break;
            case 0x10:
                out = hv_rtc_w[3];
                break;
            case 0x14:
                out = hv_rtc_stat;
                break;
            default:
                out = 0;
                break;
        }
        val[0] = out;
        if (width > 3)
            val[1] = 0;
    } else {
        u32 v = (u32)val[0];
        switch (off) {
            case 0x04:
                hv_rtc_w[0] = v;
                break;
            case 0x08:
                hv_rtc_w[1] = v;
                break;
            case 0x0c:
                hv_rtc_w[2] = v;
                break;
            case 0x10:
                hv_rtc_w[3] = v;
                break;
            case 0x00:
                if (v == HV_RTC_CMD_LATCH) {
                    u64 utc_epoch = 0;
                    if (pmu_read_rtc_epoch(&utc_epoch) == 0) {
                        s64 local_epoch = (s64)utc_epoch;
                        if (hv_rtc_tz != HV_RTC_TZ_UNSPEC)
                            local_epoch -= (s64)hv_rtc_tz * 60LL;
                        else if (hv_rtc_dst & 0x02u)
                            local_epoch += 3600LL;
                        if (local_epoch >= 0) {
                            u16 y;
                            u8 m, d, hr, mn, sc;
                            hv_rtc_epoch_to_ymd((u64)local_epoch, &y, &m, &d, &hr, &mn, &sc);
                            hv_rtc_w[0] = (u32)y | ((u32)m << 16) | ((u32)d << 24);
                            hv_rtc_w[1] = (u32)hr | ((u32)mn << 8) | ((u32)sc << 16) | (1u << 24);
                            hv_rtc_w[2] = ((u32)(u16)hv_rtc_tz << 16);
                            hv_rtc_w[3] = (u32)hv_rtc_dst;
                        } else {
                            hv_rtc_w[0] = hv_rtc_w[1] = hv_rtc_w[2] = hv_rtc_w[3] = 0;
                        }
                    } else {
                        hv_rtc_w[0] = hv_rtc_w[1] = hv_rtc_w[2] = hv_rtc_w[3] = 0;
                    }
                } else if (v == HV_RTC_CMD_COMMIT) {
                    u16 y = (u16)(hv_rtc_w[0] & 0xffffu);
                    u8 m = (u8)((hv_rtc_w[0] >> 16) & 0xffu);
                    u8 d = (u8)((hv_rtc_w[0] >> 24) & 0xffu);
                    u8 hr = (u8)(hv_rtc_w[1] & 0xffu);
                    u8 mn = (u8)((hv_rtc_w[1] >> 8) & 0xffu);
                    u8 sc = (u8)((hv_rtc_w[1] >> 16) & 0xffu);
                    s16 tz = (s16)(hv_rtc_w[2] >> 16);
                    u8 dst = (u8)(hv_rtc_w[3] & 0xffu);
                    u64 local_epoch = 0;
                    bool tz_ok = (tz == HV_RTC_TZ_UNSPEC) || (tz >= -1440 && tz <= 1440);
                    bool dst_ok = (dst & (u8)~0x03u) == 0u;
                    if (tz_ok && dst_ok &&
                        hv_rtc_ymd_to_epoch(y, m, d, hr, mn, sc, &local_epoch) == 0) {
                        s64 utc_epoch = (s64)local_epoch;
                        if (tz != HV_RTC_TZ_UNSPEC)
                            utc_epoch += (s64)tz * 60LL;
                        else if (dst & 0x02u)
                            utc_epoch -= 3600LL;
                        if (utc_epoch >= 0 && pmu_write_rtc_epoch((u64)utc_epoch) == 0) {
                            hv_rtc_tz = tz;
                            hv_rtc_dst = dst;
                            hv_rtc_stat = 0;
                        } else {
                            hv_rtc_stat = 0xffffffffU;
                        }
                    } else {
                        hv_rtc_stat = 0xffffffffU;
                    }
                }
                break;
            default:
                break;
        }
    }
    spin_unlock(&hv_rtc_lock);
    return true;
}

static void hv_rtc_reset_hook(void)
{
    spin_lock(&hv_rtc_lock);
    hv_rtc_hooked = false;
    spin_unlock(&hv_rtc_lock);
}

static bool hv_rtc_overlaps_ram(u64 ram_base, u64 ram_size)
{
    if (!ram_size)
        return false;
    u64 ram_top = ram_size > ~0ULL - ram_base ? ~0ULL : ram_base + ram_size;
    return HV_RTC_BASE < ram_top && ram_base < HV_RTC_BASE + HV_RTC_SIZE;
}

static bool hv_rtc_ensure_hooked(u64 ram_base, u64 ram_size)
{
    if (hv_rtc_overlaps_ram(ram_base, ram_size))
        return false;
    if (pmu_rtc_init() < 0)
        return false;

    spin_lock(&hv_rtc_lock);
    if (!hv_rtc_hooked) {
        if (hv_map_hook(HV_RTC_BASE, hv_rtc_mmio, HV_RTC_SIZE) == 0)
            hv_rtc_hooked = true;
        else
            printf("HV: RTC: failed to hook ACPI000E MMIO page 0x%lx\n", HV_RTC_BASE);
    }
    bool hooked = hv_rtc_hooked;
    spin_unlock(&hv_rtc_lock);
    return hooked;
}

void hv_rtc_guest_entered(void)
{
    (void)hv_rtc_ensure_hooked(cur_boot_args.phys_base, cur_boot_args.mem_size);
}

#define HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY "aura,windows-unified-display-v1"

/*
 * Sleep contract with Mu (all supported M-series chips). HV_WINDOWS_PSCI_SUSPEND_PROPERTY is
 * always published: this aura answers PSCI CPU_SUSPEND (hv_psci_suspend_cpu()), so firmware may
 * describe _LPI states that use it. HV_WINDOWS_S0IX_PROPERTY is published only for winsleep=
 * (hv_s2r.h): Mu then sets the FADT LOW_POWER_S0_IDLE_CAPABLE flag and Windows offers Modern
 * Standby. Without it Windows has no sleep state, as before.
 */
#define HV_WINDOWS_PSCI_SUSPEND_PROPERTY "aura,windows-psci-suspend-v1"
#define HV_WINDOWS_S0IX_PROPERTY         "aura,windows-s0ix-v1"

/*
 * Windows hibernation (S4), T8142, opt-in with winhib=1.  Three things change on such a boot:
 *
 *  - guest RAM and the framebuffer get addresses that are the same on every boot
 *    (hv_hib_layout.h) instead of ones that follow aura's heap, so the memory map and the
 *    framebuffer Windows saved in the image are the ones it finds at resume.  If aura's heap ever
 *    reaches that far, the boot says so and is an ordinary one, without the property below:
 *    winresume then sees a different map and discards the image rather than restoring it;
 *  - HV_WINDOWS_HIBER_WRITE_PROPERTY tells Mu's NAND driver to let the Windows NTFS volume be
 *    written through the firmware Block I/O, which winresume needs to mark the image used.
 *    Without it every later boot resumes the same image again;
 *  - SYSTEM_OFF and every reset shut the guest's NVMe controller down first
 *    (hv_guest_nvme_reset_close()), so the image Windows just wrote is on the media.
 *
 * Without winhib=1 none of this happens and the guest layout is unchanged.
 */
#define HV_WINDOWS_HIBER_WRITE_PROPERTY "aura,windows-hiber-write-v1"

void hv_windows_set_hib(bool on)
{
    hv_windows_hib_requested = on;
}

/* The fixed framebuffer address of a session that may hibernate, 0 on any other boot. */
u64 hv_windows_hib_fb_slot(u64 size)
{
    return size <= HV_WINDOWS_HIB_FB_SLOT ? hv_windows_hib_fb : 0;
}
#define HV_J313_GPU_REGION_COUNT            7
#define HV_J313_GPU_TEXT_SIZE               0x50000ULL
#define HV_J313_GPU_DATA_SIZE               0x9C000ULL
#define HV_J313_GPU_DATA_RO_SIZE            0x8000ULL
#define HV_J313_GPU_UNIFIED_MAX             0x1000000ULL

struct hv_j313_gpu_regions {
    u64 base[HV_J313_GPU_REGION_COUNT];
    u64 size[HV_J313_GPU_REGION_COUNT];
};

static bool hv_j313_overlaps_mcc_carveout(u64 base, u64 size)
{
    if (!size || base > UINT64_MAX - size)
        return true;
    for (size_t i = 0; i < mcc_carveout_count; i++) {
        u64 cb = mcc_carveouts[i].base;
        u64 cs = mcc_carveouts[i].size;
        if (cs && (cb > UINT64_MAX - cs || (base < cb + cs && cb < base + size)))
            return true;
    }
    return false;
}

/*
 * T8103 laptop check (J313 13" MacBook Air and J293 13" MacBook Pro): both carry an
 * internal panel backlight and built-in SPI3 keyboard/trackpad, whereas headless J274
 * (Mac mini) has neither and J456/J457 (iMac) lack SPI3.
 */
static bool hv_t8103_laptop_panel(void)
{
    if (chip_id != T8103 || !adt)
        return false;
    return adt_path_offset(adt, "/arm-io/backlight") >= 0 &&
           adt_path_offset(adt, "/arm-io/spi3") >= 0;
}

/*
 * Validate T8103 laptop (J313/J293, G13G macOS 27.2/27.3) preloaded iBoot
 * GPU firmware and UAT carveouts before injecting the unified display marker
 * or mapping high-DRAM UAT carveouts into Stage-2 for standalone Mu boots.
 * Region order mirrors AURA6031 / AURA8101:
 *   0 gfx-handoff, 1 gpu-region, 2 gfx-shared-region, 3 gfx-shared-l2-region,
 *   4 gfx-text (__TEXT 0x50000), 5 gfx-data (__DATA 0x9c000),
 *   6 gfx-data-shared-ro (__DATA_SHARED_RO 0x8000).
 */
static bool hv_windows_j313_gpu_handoff(u64 mem_top, struct hv_j313_gpu_regions *out)
{
    static const char *const sgx_names[HV_J313_GPU_REGION_COUNT] = {
        "gfx-handoff",   "gpu-region", "gfx-shared-region", "gfx-shared-l2-region",
        NULL, /* 4: gfx-text from /arm-io/gfx-asc segment-ranges[0] */
        "gfx-data",      "gfx-data-shared-ro",
    };
    static const u64 min_size[HV_J313_GPU_REGION_COUNT] = {
        0x648, 0x400, 0x40000, SZ_16K, HV_J313_GPU_TEXT_SIZE, HV_J313_GPU_DATA_SIZE,
        HV_J313_GPU_DATA_RO_SIZE,
    };
    static const bool exact_size[HV_J313_GPU_REGION_COUNT] = {
        false, false, false, false, true, true, true,
    };
    static const char seg_layout[] = "__TEXT;__DATA;__DATA_SHARED_RO";

    if (!out || !hv_t8103_laptop_panel())
        return false;
    memset(out, 0, sizeof(*out));

    const struct fw_version_info *fw = firmware_gfx_version(T8103);
    if (!fw || (fw->version != V27_2 && fw->version != V27_3)) {
        printf("HV: J313 GPU: g13g 27.2/27.3 firmware not identified; withholding unified handoff\n");
        return false;
    }

    int sgx = adt_path_offset(adt, "/arm-io/sgx");
    int asc = adt_path_offset(adt, "/arm-io/gfx-asc");
    int nub = adt_path_offset(adt, "/arm-io/gfx-asc/iop-gfx-nub");
    if (sgx < 0 || asc < 0 || nub < 0 || !adt_is_compatible(adt, sgx, "gpu,t8103") ||
        adt_path_offset(adt, "/arm-io/dcp") < 0 || adt_path_offset(adt, "/arm-io/disp0") < 0) {
        printf("HV: J313 GPU: required GPU/display ADT nodes missing; withholding unified handoff\n");
        return false;
    }

    u32 seg_len = 0, nub_len = 0, names_len = 0, preloaded = 0;
    const struct adt_segment_ranges *seg = adt_getprop(adt, asc, "segment-ranges", &seg_len);
    const void *nub_seg = adt_getprop(adt, nub, "segment-ranges", &nub_len);
    const char *seg_names = adt_getprop(adt, asc, "segment-names", &names_len);
    if (!seg || seg_len != 3 * sizeof(*seg) || !nub_seg || nub_len != seg_len ||
        memcmp(seg, nub_seg, seg_len) || !seg_names || names_len < sizeof(seg_layout) ||
        memcmp(seg_names, seg_layout, sizeof(seg_layout)) ||
        ADT_GETPROP(adt, nub, "pre-loaded", &preloaded) != sizeof(preloaded) || preloaded != 1) {
        printf("HV: J313 GPU: invalid g13g 27.2 segment layout; withholding unified handoff\n");
        return false;
    }

    struct adt_segment_ranges s[3];
    memcpy(s, seg, sizeof(s));
    for (int i = 0; i < 3; i++) {
        if (!s[i].phys || s[i].phys != s[i].remap || !s[i].size || (s[i].size & (SZ_16K - 1))) {
            printf("HV: J313 GPU: segment %d malformed; withholding unified handoff\n", i);
            return false;
        }
    }

    u64 rw_size = 0;
    if (ADT_GETPROP(adt, sgx, "gfx-data-shared-rw-size", &rw_size) == sizeof(rw_size) && rw_size) {
        printf("HV: J313 GPU: unexpected gfx-data-shared-rw (0x%lx); withholding unified handoff\n",
               rw_size);
        return false;
    }

    if (!ram_base || !mem_size_actual || ram_base + mem_size_actual < ram_base)
        return false;
    u64 dram_lo = ram_base;
    u64 dram_hi = ram_base + mem_size_actual;

    for (int i = 0; i < HV_J313_GPU_REGION_COUNT; i++) {
        u64 base = 0, size = 0;
        if (i == 4) {
            base = s[0].phys;
            size = s[0].size;
        } else {
            char prop[40];
            snprintf(prop, sizeof(prop), "%s-base", sgx_names[i]);
            if (ADT_GETPROP(adt, sgx, prop, &base) != sizeof(base))
                return false;
            snprintf(prop, sizeof(prop), "%s-size", sgx_names[i]);
            if (ADT_GETPROP(adt, sgx, prop, &size) != sizeof(size))
                return false;
        }

        if (i == 5 && (base != s[1].phys || size != s[1].size))
            return false;
        if (i == 6 && (base != s[2].phys || size != s[2].size ||
                       s[2].phys != s[1].phys + s[1].size))
            return false;

        if (!size || ((base | size) & (SZ_16K - 1)) || base + size < base || base < dram_lo ||
            base + size > dram_hi || size < min_size[i] ||
            (exact_size[i] && size != min_size[i]) ||
            (!exact_size[i] && size > HV_J313_GPU_UNIFIED_MAX) ||
            (base < mem_top && cur_boot_args.phys_base < base + size) ||
            hv_j313_overlaps_mcc_carveout(base, size)) {
            printf("HV: J313 GPU: region %d (0x%lx+0x%lx) rejected; withholding unified handoff\n",
                   i, base, size);
            return false;
        }

        for (int j = 0; j < i; j++) {
            if (base < out->base[j] + out->size[j] && out->base[j] < base + size) {
                printf("HV: J313 GPU: regions %d and %d overlap; withholding unified handoff\n", j,
                       i);
                return false;
            }
        }
        out->base[i] = base;
        out->size[i] = size;
    }

    return true;
}

/*
 * Allowlist ONLY hardware-off-limits /chosen/carveout-memory-map entries
 * (matching Mu's mHardwareReservedCarveouts[] and Aura's mcc.c / kboot_mte.c):
 *   - region-id-2:   MCC TrustZone TZ1 carveout
 *   - region-id-4:   MCC TrustZone TZ0 carveout
 *   - region-id-218: Hardware MTE2 tag storage at the top of region-id-24
 *
 * Real macOS ADTs also list dozens of XNU/iBoot/Exclave software sub-regions
 * inside region-id-24 (e.g. region-id-45, 46..166, 167, 186, 195, 248, 353).
 * Under Aura (as under Linux kboot.c), those interior region-id-24 entries are
 * ordinary usable OS RAM and must never trim guest RAM or reject winhib=1.
 */
static bool hv_carveout_entry_applicable(const struct adt_property *prop, u64 phys_base,
                                         u64 mem_size, u64 *start_out, u64 *end_out)
{
    if (!prop)
        return false;
    if (strcmp(prop->name, "region-id-2") != 0 && strcmp(prop->name, "region-id-4") != 0 &&
        strcmp(prop->name, "region-id-218") != 0)
        return false;

    u64 r[2];
    if (prop->size != sizeof(r))
        return false;
    memcpy(r, prop->value, sizeof(r));
    if (!r[1] || r[0] > UINT64_MAX - r[1])
        return false;

    u64 orig_top = phys_base <= UINT64_MAX - mem_size ? phys_base + mem_size : UINT64_MAX;
    u64 r_end = r[0] + r[1];
    if ((r[0] == phys_base && r[1] == mem_size) || (r[0] <= phys_base && r_end >= orig_top))
        return false;

    *start_out = r[0];
    *end_out = r_end;
    return true;
}

static bool hv_windows_carveout_overlaps(u64 phys_base, u64 mem_size, u64 lo, u64 hi)
{
    if (lo >= hi)
        return false;

    for (size_t i = 0; i < mcc_carveout_count; i++) {
        u64 cb = mcc_carveouts[i].base;
        u64 cs = mcc_carveouts[i].size;
        if (!cs || cb > UINT64_MAX - cs)
            continue;
        if (cb < hi && cb + cs > lo)
            return true;
    }

    if (!adt)
        return false;

    int cnode = adt_path_offset(adt, "/chosen/carveout-memory-map");
    if (cnode < 0)
        return false;

    ADT_FOREACH_PROPERTY(adt, cnode, prop)
    {
        u64 r_start, r_end;
        if (!hv_carveout_entry_applicable(prop, phys_base, mem_size, &r_start, &r_end))
            continue;
        if (r_start < hi && r_end > lo)
            return true;
    }
    return false;
}

struct __attribute__((packed)) nwh2_v2_desc {
    u32 signature;
    u16 version;
    u16 struct_size;
    u32 flags;
    u16 sid;
    u16 page_shift;
    u64 rsv_base;
    u64 rsv_size;
    u64 guest_top;
    u64 phys_top;
    u64 dart_base;
    u64 l1_phys;
    u64 msi_l2_phys;
    u64 desc_phys;
    u32 l1_crc;
    u32 msi_l2_crc;
    u32 desc_crc;
    u32 reserved;
};
_Static_assert(sizeof(struct nwh2_v2_desc) == 96, "NWH2 v2 descriptor size");

static inline u64 nwh2_encode_pte(u64 pa)
{
    return (0xfffULL << 40) | (((pa >> 14) & 0x3fffffffULL) << 10) | 1ULL;
}

static void hv_t8132_gpio_set_output(u64 gpio0, u32 pin, bool high)
{
    u64 addr = gpio0 + 4ULL * pin;
    u32 v = (read32(addr) & ~0xfU) | (1U << 1) | (high ? 1U : 0U);
    write32(addr, v);
}

/*
 * Standalone T8132 (J713/J715/J773g) apcie port 0 (BCM4388/BCM4387 Wi-Fi/BT)
 * bring-up and NWH2 ABI v2 wireless DART handoff, mirroring
 * proxyclient/aura/windows_pcie_t6031.py. Non-fatal on any failure.
 */
static void hv_t8132_power_wireless_rail(void)
{
    struct smc_adt_function reg_on;
    if (smc_adt_function_get("/amfm", "function-reg_on", &reg_on) != 0)
        return;
    smc_dev_t *smc = smc_init_adopt_timed(1500000);
    if (!smc)
        return;
    /* Power-cycle the BCM4388 radio rail so Bluetooth always starts cold even on warm reboots. */
    if (smc_adt_function_write(smc, &reg_on, 0) == 0)
        mdelay(50);
    int smc_rc = smc_adt_function_write(smc, &reg_on, 1);
    smc_shutdown(smc);
    if (smc_rc == 0)
        mdelay(100);
}

static bool hv_t8132_overlaps_adt_map(const char *path, u64 base, u64 size)
{
    int node = adt_path_offset(adt, path);
    /* Fail closed if the ADT memory/carveout map is missing or bounds overflow. */
    if (node < 0 || !size || base > UINT64_MAX - size ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size)
        return true;
    u64 end = base + size;
    u64 orig_mem_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    ADT_FOREACH_PROPERTY(adt, node, prop)
    {
        u64 r[2];
        if (prop->size != sizeof(r))
            continue;
        memcpy(r, prop->value, sizeof(r));
        if (!r[1] || r[0] == UINT64_MAX)
            continue;
        if (r[0] > UINT64_MAX - r[1])
            return true;
        if (r[0] <= cur_boot_args.phys_base && r[0] + r[1] >= orig_mem_top)
            continue;
        if (base < r[0] + r[1] && r[0] < end)
            return true;
    }
    return false;
}

/* Mu reads these flags before probing the NWH2 descriptor above guest RAM.
 * The standalone virtual MSI frame is active even if wireless setup fails. */
#define HV_T8132_PCIE_PROPERTY "aura,windows-pcie-v1"
#define HV_T8132_PCIE_STANDALONE BIT(0)
#define HV_T8132_PCIE_NWH2_READY BIT(1)

/* The indexed ADT functions walk the resident tree. All guest insertions are
 * inside /chosen, so its offset is stable, but its properties have moved.
 * Find the reserved word in the final guest copy without moving other records. */
static u32 *hv_t8132_guest_pcie_flags(void *guest_adt, size_t size)
{
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0 || (size_t)chosen > size || size - chosen < sizeof(struct adt_node_hdr))
        return NULL;

    u8 *buf = guest_adt;
    const struct adt_node_hdr *node = (const void *)(buf + chosen);
    size_t off = (size_t)chosen + sizeof(*node);
    for (u32 i = 0; i < node->property_count; i++) {
        if (size - off < sizeof(struct adt_property))
            return NULL;
        struct adt_property *prop = (void *)(buf + off);
        size_t bytes = ALIGN_UP(prop->size & 0x00ffffffu, 4u);
        off += sizeof(*prop);
        if (bytes > size - off)
            return NULL;
        if (!memcmp(prop->name, HV_T8132_PCIE_PROPERTY, sizeof(HV_T8132_PCIE_PROPERTY)))
            return prop->size == sizeof(u32) ? (u32 *)prop->value : NULL;
        off += bytes;
    }
    return NULL;
}

static void hv_t8132_prepare_wireless_pcie(u64 mem_top, u64 dram_top, u32 *pcie_flags)
{
    int apcie_path[8], gpio_path[8], dart_path[8];
    int apcie_node = adt_path_offset_trace(adt, "/arm-io/apcie", apcie_path);
    int gpio_node = adt_path_offset_trace(adt, "/arm-io/gpio0", gpio_path);
    int dart_node = adt_path_offset_trace(adt, "/arm-io/dart-apcie0", dart_path);
    int br_node = adt_path_offset(adt, "/arm-io/apcie/pci-bridge0");
    if (apcie_node < 0 || gpio_node < 0 || dart_node < 0 || br_node < 0)
        goto early_shutdown;

    if (!adt_is_compatible(adt, apcie_node, "apcie,t8132") ||
        !adt_is_compatible(adt, dart_node, "dart,t8110"))
        goto early_shutdown;

    u64 ecam = 0, ecam_size = 0;
    u64 port0_base = 0, port0_base_size = 0;
    u64 port0_phy = 0, port0_phy_size = 0;
    u64 gpio0 = 0, gpio0_size = 0;
    u64 dart0_base = 0, dart0_size = 0;
    if (adt_get_reg(adt, apcie_path, "reg", 0, &ecam, &ecam_size) < 0 ||
        adt_get_reg(adt, apcie_path, "reg", 7, &port0_base, &port0_base_size) < 0 ||
        adt_get_reg(adt, apcie_path, "reg", 9, &port0_phy, &port0_phy_size) < 0 ||
        adt_get_reg(adt, gpio_path, "reg", 0, &gpio0, &gpio0_size) < 0 ||
        adt_get_reg(adt, dart_path, "reg", 0, &dart0_base, &dart0_size) < 0 ||
        !ecam || !port0_base || !port0_phy || !gpio0 || dart0_base != 0x490000000ULL ||
        ecam_size < (1ULL << 20) + 0x2000ULL || port0_base_size < 0x4000ULL ||
        port0_phy_size < 0x10ULL || gpio0_size < 4ULL || dart0_size < SZ_16K) {
        printf("HV: T8132 wireless: invalid or undersized ADT register range; skipping\n");
        goto early_shutdown;
    }

    u32 fp[4];
    if (adt_getprop_copy(adt, br_node, "function-perst", fp, sizeof(fp)) != sizeof(fp)) {
        printf("HV: T8132 wireless: pci-bridge0 missing function-perst; skipping\n");
        goto early_shutdown;
    }
    u32 perst_pin = fp[2];
    if ((u64)perst_pin >= gpio0_size / 4ULL) {
        printf("HV: T8132 wireless: perst_pin %u out of gpio0 bounds (size 0x%lx); skipping\n",
               perst_pin, gpio0_size);
        goto early_shutdown;
    }

    const u64 rsv_size = 0x10000ULL;
    if (cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size) {
        printf("HV: T8132 wireless: boot_args RAM range overflow; skipping\n");
        goto early_shutdown;
    }
    u64 usable_top = dram_top;
    u64 ram_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    if (ram_top < usable_top)
        usable_top = ram_top;
    if (mem_top > UINT64_MAX - rsv_size) {
        printf("HV: T8132 wireless: mem_top overflow; skipping\n");
        goto early_shutdown;
    }
    u64 rsv_base = (mem_top + rsv_size) & ~0x3fffULL;
    if (rsv_base > UINT64_MAX - rsv_size || usable_top <= rsv_size ||
        rsv_base < mem_top + SZ_16K || rsv_base > usable_top - rsv_size ||
        rsv_base > (1ULL << 42) - rsv_size || (rsv_base & (SZ_16K - 1))) {
        printf("HV: T8132 wireless: NWH2 window 0x%lx+0x%lx out of bounds (mem_top=0x%lx usable_top=0x%lx)\n",
               rsv_base, rsv_size, mem_top, usable_top);
        goto early_shutdown;
    }
    u64 fb_base = cur_boot_args.video.base;
    u64 fb_size = (u64)cur_boot_args.video.stride * (u64)cur_boot_args.video.height;
    if (fb_base && fb_size) {
        if (fb_base > UINT64_MAX - fb_size || fb_base + fb_size > UINT64_MAX - (SZ_16K - 1)) {
            printf("HV: T8132 wireless: framebuffer 0x%lx+0x%lx overflows\n", fb_base, fb_size);
            goto early_shutdown;
        }
        u64 fb_lo = ALIGN_DOWN(fb_base, SZ_16K);
        u64 fb_hi = ALIGN_UP(fb_base + fb_size, SZ_16K);
        if (rsv_base < fb_hi && rsv_base + rsv_size > fb_lo) {
            printf("HV: T8132 wireless: NWH2 window 0x%lx+0x%lx overlaps framebuffer [0x%lx, 0x%lx)\n",
                   rsv_base, rsv_size, fb_lo, fb_hi);
            goto early_shutdown;
        }
    }
    if (hv_j313_overlaps_mcc_carveout(rsv_base, rsv_size) ||
        hv_t8132_overlaps_adt_map("/chosen/carveout-memory-map", rsv_base, rsv_size) ||
        hv_t8132_overlaps_adt_map("/chosen/memory-map", rsv_base, rsv_size) ||
        !hv_windows_check_range_ctxr(rsv_base, rsv_size)) {
        printf("HV: T8132 wireless: NWH2 window 0x%lx+0x%lx overlaps reserved/CTXR memory\n",
               rsv_base, rsv_size);
        goto early_shutdown;
    }

    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    bool port_reset_released = false, mapped = false, dart_written = false, port_cfg_written = false;

    if (pcie_init() != 0) {
        printf("HV: T8132 wireless: pcie_init() failed; skipping\n");
        goto early_shutdown;
    }

    before = exc_count;
    exc_guard = GUARD_SKIP | GUARD_SILENT;

    port_reset_released = true;
    hv_t8132_gpio_set_output(gpio0, perst_pin, false);
    mdelay(1);
    set32(port0_base + 0x82c, 1); /* APCIE_T602X_PORT_RESET_DIS */
    hv_t8132_gpio_set_output(gpio0, perst_pin, true);
    mdelay(110);
    if (exc_count != before)
        goto fail;
    set32(port0_phy + 0x0, BIT(30)); /* REFCLKCGEN */
    write32(port0_base + 0x80, 1);   /* LTSSMCTL_START */
    if (poll32(port0_base + 0x208, 1, 1, 500000) < 0 || exc_count != before) {
        printf("HV: T8132 wireless: port0 LTSSM failed\n");
        goto fail;
    }

    u32 bus_val = (read32(ecam + 0x18) & 0xff000000U) | (1U << 16) | (1U << 8);
    write32(ecam + 0x18, bus_val);
    sysop("dsb sy");
    u32 ep0_id = read32(ecam + (1ULL << 20));
    u32 ep1_id = read32(ecam + (1ULL << 20) + (1ULL << 12));
    if (exc_count != before)
        goto fail;
    if (!((ep0_id == 0x443414e4U && ep1_id == 0x5f7214e4U) ||
          (ep0_id == 0x443314e4U && ep1_id == 0x5f7114e4U))) {
        printf("HV: T8132 wireless: unexpected PCIe endpoints fn0=0x%08x fn1=0x%08x\n",
               ep0_id, ep1_id);
        goto fail;
    }

    if ((read32(dart0_base + 0x200) & 1U) || (read32(dart0_base + 0x080) & BIT(31)) ||
        (read32(dart0_base + 0x1404) & 1U) || (read32(dart0_base + 0xc00) & 2U) ||
        exc_count != before) {
        printf("HV: T8132 wireless: dart-apcie0 not idle/clean\n");
        goto fail;
    }
    exc_guard = saved;

    if (hv_map_hw(rsv_base, rsv_base, rsv_size) < 0) {
        printf("HV: T8132 wireless: failed to map NWH2 window 0x%lx+0x%lx\n", rsv_base, rsv_size);
        goto fail;
    }
    mapped = true;

    u64 l1_phys = rsv_base + 0x0000ULL;
    u64 msi_l2_phys = rsv_base + 0x4000ULL;
    u64 desc_phys = rsv_base + 0xc000ULL;

    memset((void *)rsv_base, 0, rsv_size);
    ((u64 *)l1_phys)[127] = nwh2_encode_pte(msi_l2_phys);
    ((u64 *)msi_l2_phys)[2047] = nwh2_encode_pte(0xffffc000ULL);

    struct nwh2_v2_desc desc = {
        .signature = 0x3248574eU, /* NWH2 */
        .version = 2,
        .struct_size = sizeof(struct nwh2_v2_desc),
        .flags = 1,
        .sid = 1,
        .page_shift = 14,
        .rsv_base = rsv_base,
        .rsv_size = rsv_size,
        .guest_top = mem_top,
        .phys_top = dram_top,
        .dart_base = dart0_base,
        .l1_phys = l1_phys,
        .msi_l2_phys = msi_l2_phys,
        .desc_phys = desc_phys,
        .l1_crc = tinf_crc32((const void *)l1_phys, SZ_16K),
        .msi_l2_crc = tinf_crc32((const void *)msi_l2_phys, SZ_16K),
        .desc_crc = 0,
        .reserved = 0,
    };
    desc.desc_crc = tinf_crc32(&desc, sizeof(desc));
    memcpy((void *)desc_phys, &desc, sizeof(desc));
    dc_civac_range((void *)rsv_base, rsv_size);
    sysop("dsb sy");

    u32 ttbr_val = 1U | (u32)(((l1_phys >> 14) & 0xfffffffULL) << 2);
    before = exc_count;
    exc_guard = GUARD_SKIP | GUARD_SILENT;
    dart_written = true;
    write32(dart0_base + 0x1004, 0);
    write32(dart0_base + 0x1404, 0);
    write32(dart0_base + 0xc00, 1U << 1);
    write32(dart0_base + 0x1404, ttbr_val);
    write32(dart0_base + 0x1004, 1);
    write32(dart0_base + 0x80, 0x101);
    if (poll32(dart0_base + 0x80, BIT(31), 0, 100000) < 0 || exc_count != before) {
        printf("HV: T8132 wireless: dart-apcie0 TLB flush failed\n");
        goto fail;
    }

    port_cfg_written = true;
    write32(port0_base + 0x3000, 0x80010100U); /* VALID | SID=1 | RID=01:00.0 */
    write32(port0_base + 0x3004, 0x80010101U); /* VALID | SID=1 | RID=01:00.1 */

    u32 msi_addr = (hv_windows_nested_el2_enabled() || hv_standalone_mu_active()) ? 0xfffff040U
                                                                                  : 0xfffff000U;
    write32(port0_base + 0x16c, msi_addr);
    write32(port0_base + 0x170, 0);
    for (u32 vec = 0; vec < 32; vec++)
        write32(port0_base + 0x3800 + 4U * vec, 0x80000000U | vec);
    for (u32 vec = 0; vec < 16; vec++)
        write32(port0_base + 0x3800 + 4U * (160U + vec), 0x80000000U | vec);
    write32(port0_base + 0x124, 1);
    write32(port0_base + 0x100, 0xc0000U); /* W1C MSI_ERR | MSI_BAD_DATA */
    sysop("dsb sy");
    if (exc_count != before)
        goto fail;
    exc_guard = saved;

    *pcie_flags |= HV_T8132_PCIE_NWH2_READY;
    dc_civac_range(pcie_flags, sizeof(*pcie_flags));
    sysop("dsb sy");

    printf("HV: T8132: wireless PCIe + NWH2 v2 ready @ 0x%lx+0x%lx (ep0=0x%08x ep1=0x%08x dart0=0x%lx crc=0x%08x)\n",
           rsv_base, rsv_size, ep0_id, ep1_id, dart0_base, desc.desc_crc);
    return;

fail:
    exc_guard = GUARD_SKIP | GUARD_SILENT;
    if (port_cfg_written) {
        write32(port0_base + 0x124, 0);
        write32(port0_base + 0x3000, 0);
        write32(port0_base + 0x3004, 0);
        sysop("dsb sy");
    }
    if (port_reset_released) {
        hv_t8132_gpio_set_output(gpio0, perst_pin, false);
        clear32(port0_phy + 0x0, BIT(30)); /* REFCLKCGEN */
        clear32(port0_base + 0x82c, 1);    /* APCIE_T602X_PORT_RESET_DIS */
        sysop("dsb sy");
    }
    if (dart_written) {
        write32(dart0_base + 0x1004, 0);
        write32(dart0_base + 0x1404, 0);
        write32(dart0_base + 0xc20, 1U << 1);
        write32(dart0_base + 0x80, 0x101);
        poll32(dart0_base + 0x80, BIT(31), 0, 100000);
    }
    exc_guard = saved;
    if (mapped) {
        memset((void *)rsv_base, 0, rsv_size);
        dc_civac_range((void *)rsv_base, rsv_size);
        sysop("dsb sy");
        hv_unmap(rsv_base, rsv_size);
    }
early_shutdown:
    pcie_shutdown();
}

/*
 * On T8132 standalone boots, ApplePmp.sys reads and allocates vacant L1 slots
 * in /arm-io/dart-pmp's firmware-owned DART_T8110 root table, which can sit
 * in an upper iBoot carveout above mem_top. Dynamically identity-map only that
 * 16 KiB root page when it is live, above mem_top, inside DRAM, and clear of
 * MCC TZ carveouts, MTE2 tag storage (region-id-218), and CTXR/CTRR.
 */
static void hv_t8132_map_dart_pmp_root(u64 mem_top)
{
    int dart_path[8];
    int dart_node = adt_path_offset_trace(adt, "/arm-io/dart-pmp", dart_path);
    if (dart_node < 0 || !adt_is_compatible(adt, dart_node, "dart,t8110"))
        return;

    u32 sid = 0;
    int mapper_node = adt_path_offset(adt, "/arm-io/dart-pmp/mapper-pmp");
    if (mapper_node >= 0 && ADT_GETPROP(adt, mapper_node, "reg", &sid) != sizeof(sid)) {
        printf("HV: T8132 dart-pmp: malformed mapper-pmp reg; skipping\n");
        return;
    }

    u64 dart_base = 0, dart_size = 0;
    if (sid >= 256 || adt_get_reg(adt, dart_path, "reg", 0, &dart_base, &dart_size) < 0 ||
        !dart_base || dart_size < 0x1400ULL + 4ULL * ((u64)sid + 1ULL)) {
        printf("HV: T8132 dart-pmp: invalid reg/sid (sid=%u size=0x%lx); skipping\n", sid,
               dart_size);
        return;
    }
    if (pmgr_adt_is_powered("/arm-io/dart-pmp") == 0) {
        printf("HV: T8132 dart-pmp: powered off; skipping\n");
        return;
    }

    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    u32 tcr = read32(dart_base + 0x1000ULL + 4ULL * sid);
    u32 ttbr = read32(dart_base + 0x1400ULL + 4ULL * sid);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    if (exc_count != before) {
        printf("HV: T8132 dart-pmp: MMIO read faulted; skipping\n");
        return;
    }
    if (!(tcr & BIT(0)) || !(ttbr & BIT(0)))
        return;

    u64 root = (u64)FIELD_GET(GENMASK(29, 2), ttbr) << 14;
    if (root < mem_top)
        return;
    if (!ram_base || !mem_size_actual || mem_size_actual > UINT64_MAX - ram_base ||
        root > UINT64_MAX - SZ_16K) {
        printf("HV: T8132 dart-pmp: invalid DRAM bounds for root 0x%lx; skipping\n", root);
        return;
    }
    u64 dram_top = ALIGN_DOWN(ram_base + mem_size_actual, SZ_16K);
    if (root < ram_base || root + SZ_16K > dram_top || root + SZ_16K > (1ULL << 42)) {
        printf("HV: T8132 dart-pmp: root 0x%lx outside DRAM [0x%lx, 0x%lx); skipping\n", root,
               ram_base, dram_top);
        return;
    }
    if (hv_j313_overlaps_mcc_carveout(root, SZ_16K) ||
        hv_windows_carveout_overlaps(cur_boot_args.phys_base, cur_boot_args.mem_size, root,
                                     root + SZ_16K) ||
        !hv_windows_check_range_ctxr(root, SZ_16K)) {
        printf("HV: T8132 dart-pmp: root 0x%lx overlaps reserved/CTXR memory; skipping\n", root);
        return;
    }
    if (hv_map_hw(root, root, SZ_16K) < 0) {
        printf("HV: T8132 dart-pmp: failed to map root 0x%lx+0x4000\n", root);
        return;
    }
    printf("HV: T8132: mapped dart-pmp SID %u root table 0x%lx+0x4000\n", sid, root);
}

static bool hv_t8132_trim_standalone_layout(u64 orig_mem_top, u64 *guest_phys_base_io,
                                            u64 *mem_top_io)
{
    if (chip_id != T8132)
        return true;

    u64 guest_phys_base = *guest_phys_base_io;
    u64 mem_top = *mem_top_io;
    u64 ram_mid = cur_boot_args.phys_base + (cur_boot_args.mem_size / 2);

    int cnode = adt_path_offset(adt, "/chosen/carveout-memory-map");
    if (cnode >= 0) {
        ADT_FOREACH_PROPERTY(adt, cnode, prop)
        {
            u64 r[2];
            if (prop->size != sizeof(r))
                continue;
            memcpy(r, prop->value, sizeof(r));
            if (!r[1] || r[0] == UINT64_MAX)
                continue;
            if (r[0] > UINT64_MAX - r[1]) {
                printf("HV: standalone carveout '%s' overflows [0x%lx, +0x%lx)\n", prop->name, r[0],
                       r[1]);
                return false;
            }
            if (r[0] == cur_boot_args.phys_base && r[1] == cur_boot_args.mem_size)
                continue;
            u64 r_end = r[0] + r[1];
            if (r[0] <= cur_boot_args.phys_base && r_end >= orig_mem_top)
                continue;
            if (r_end <= guest_phys_base || r[0] >= mem_top)
                continue;
            if (r[0] < ram_mid && r_end <= ram_mid) {
                if (r_end > UINT64_MAX - ((16UL << 20) - 1))
                    return false;
                guest_phys_base = ALIGN_UP(r_end, 16UL << 20);
            } else if (r[0] < mem_top) {
                printf("HV: T8132: trimming mem_top 0x%lx -> 0x%lx (carveout %s)\n", mem_top,
                       ALIGN_DOWN(r[0], SZ_16K), prop->name);
                mem_top = ALIGN_DOWN(r[0], SZ_16K);
            }
        }
    }
    for (size_t i = 0; i < mcc_carveout_count; i++) {
        u64 cb = mcc_carveouts[i].base;
        u64 cs = mcc_carveouts[i].size;
        if (!cs)
            continue;
        if (cb > UINT64_MAX - cs) {
            printf("HV: standalone mcc carveout %zu overflows [0x%lx, +0x%lx)\n", i, cb, cs);
            return false;
        }
        u64 c_end = cb + cs;
        if (c_end <= guest_phys_base || cb >= mem_top)
            continue;
        if (cb < ram_mid && c_end <= ram_mid) {
            if (c_end > UINT64_MAX - ((16UL << 20) - 1))
                return false;
            guest_phys_base = ALIGN_UP(c_end, 16UL << 20);
        } else if (cb < mem_top) {
            printf("HV: T8132: trimming mem_top 0x%lx -> 0x%lx (mcc carveout %zu)\n", mem_top,
                   ALIGN_DOWN(cb, SZ_16K), i);
            mem_top = ALIGN_DOWN(cb, SZ_16K);
        }
    }
    /* Keep guest_adt/mu_base/guest_ba/nvstore_pa clear of live T8132 MTP DMA pool. */
    if (hv_windows_mtp_active() && guest_phys_base < MTP_T8132_STAGE_END)
        guest_phys_base = ALIGN_UP(MTP_T8132_STAGE_END, 16UL << 20);
    /*
     * Reserve the top 128 KiB of uncarved usable DRAM (64 KiB guard +
     * 64 KiB NWH2 v2 window at guest_top + 64 KiB) before any cursor,
     * RTC, or secboot layout checks so nothing overlaps the NWH2 window.
     */
    if (mem_top > guest_phys_base && mem_top - guest_phys_base > 0x20000ULL)
        mem_top = ALIGN_DOWN(mem_top - 0x20000ULL, SZ_16K);

    *guest_phys_base_io = guest_phys_base;
    *mem_top_io = mem_top;
    return true;
}

static bool hv_t8132_publish_chosen_props(void *guest_adt, size_t *guest_adt_size, size_t adt_cap)
{
    u32 pcie = HV_T8132_PCIE_STANDALONE;
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0 || adt_getprop(adt, chosen, HV_T8132_PCIE_PROPERTY, NULL) ||
        !hv_windows_adt_set_or_insert(guest_adt, guest_adt_size, adt_cap, "/chosen",
                                      HV_T8132_PCIE_PROPERTY, &pcie, sizeof(pcie))) {
        printf("HV: failed to publish the T8132 interrupt mode\n");
        return false;
    }
    /*
     * Publish MTP admission state based on whether MTP handoff succeeded.
     * Omit aura,windows-usb-disabled so Mu leaves XHC0/XHC1 enabled from ADT.
     */
    u32 mtp_disabled = (hv_windows_mtp_enabled() && hv_windows_mtp_active()) ? 0 : 1;
    if (!hv_windows_adt_set_or_insert(guest_adt, guest_adt_size, adt_cap, "/chosen",
                                      "aura,windows-mtp-disabled", &mtp_disabled,
                                      sizeof(mtp_disabled)))
        printf("HV: standalone failed to insert /chosen/aura,windows-mtp-disabled\n");
    else
        printf("HV: standalone MTP policy: %s\n", mtp_disabled ? "withheld" : "admitted");
    printf("HV: standalone USB policy: admitted\n");
    return true;
}

static void hv_t8132_finish_standalone_setup(void *guest_adt, size_t guest_adt_size, u64 mem_top)
{
    if (ram_base && mem_size_actual && mem_size_actual <= UINT64_MAX - ram_base) {
        u64 dram_top = ALIGN_DOWN(ram_base + mem_size_actual, SZ_16K);
        u32 *pcie = hv_t8132_guest_pcie_flags(guest_adt, guest_adt_size);
        if (dram_top > mem_top && pcie && *pcie == HV_T8132_PCIE_STANDALONE)
            hv_t8132_prepare_wireless_pcie(mem_top, dram_top, pcie);
        else
            pcie_shutdown();
    } else {
        pcie_shutdown();
    }
    hv_t8132_map_dart_pmp_root(mem_top);
}

static void hv_t8132_standalone_cleanup(void)
{
    pcie_shutdown();
}

/*
 * Trim [guest_phys_base, mem_top) clear of hardware-off-limits carveouts
 * (mcc_carveouts[] and allowlisted /chosen/carveout-memory-map entries:
 * region-id-2/4/218) at both window boundaries on all SoCs:
 *   - Bottom boundary: advance guest_phys_base past any hardware carveout
 *     overlapping the initial Aura->Mu boot placement window.
 *   - Top boundary: pull mem_top below any hardware carveout overlapping the
 *     top 128 MiB guard band (e.g. MTE2 tag storage region-id-218 or TZ).
 *
 * Bounded fixed-point iteration ensures property order in the ADT cannot leave
 * a newly exposed adjacent hardware carveout untrimmed.
 */
static void hv_windows_trim_carveouts(u64 phys_base, u64 mem_size, u64 boot_span,
                                      u64 *guest_phys_base_io, u64 *mem_top_io)
{
    const u64 top_guard = 128UL << 20;
    const u64 align_16m = 16UL << 20;
    int cnode = adt ? adt_path_offset(adt, "/chosen/carveout-memory-map") : -1;

    if (cnode < 0 && !mcc_carveout_count)
        return;

    u64 orig_top = phys_base <= UINT64_MAX - mem_size ? phys_base + mem_size : UINT64_MAX;
    u64 guest_phys_base = *guest_phys_base_io;
    u64 mem_top = *mem_top_io;

    for (unsigned iter = 0; iter < 64 && guest_phys_base < mem_top; iter++) {
        bool changed = false;

        for (size_t i = 0; i < mcc_carveout_count && guest_phys_base < mem_top; i++) {
            u64 cb = mcc_carveouts[i].base;
            u64 cs = mcc_carveouts[i].size;
            if (!cs || cb > UINT64_MAX - cs)
                continue;
            u64 ce = cb + cs;
            if ((cb == phys_base && cs == mem_size) || (cb <= phys_base && ce >= orig_top))
                continue;
            if (ce <= guest_phys_base || cb >= mem_top)
                continue;

            u64 boot_end = guest_phys_base <= UINT64_MAX - boot_span ? guest_phys_base + boot_span
                                                                     : UINT64_MAX;
            u64 top_floor = mem_top > top_guard ? mem_top - top_guard : 0;

            if (cb < boot_end && ce > guest_phys_base) {
                if (ce > UINT64_MAX - (align_16m - 1)) {
                    guest_phys_base = mem_top;
                } else {
                    u64 next_base = ALIGN_UP(ce, align_16m);
                    if (next_base > guest_phys_base)
                        guest_phys_base = next_base;
                }
                changed = true;
            } else if (cb < mem_top && ce > top_floor) {
                u64 next_top = ALIGN_DOWN(cb, SZ_16K);
                if (next_top < mem_top) {
                    mem_top = next_top;
                    changed = true;
                }
            }
        }

        if (cnode >= 0 && guest_phys_base < mem_top) {
            ADT_FOREACH_PROPERTY(adt, cnode, prop)
            {
                u64 r_start, r_end;
                if (!hv_carveout_entry_applicable(prop, phys_base, mem_size, &r_start, &r_end))
                    continue;
                if (r_end <= guest_phys_base || r_start >= mem_top)
                    continue;

                u64 boot_end = guest_phys_base <= UINT64_MAX - boot_span
                                   ? guest_phys_base + boot_span
                                   : UINT64_MAX;
                u64 top_floor = mem_top > top_guard ? mem_top - top_guard : 0;

                if (r_start < boot_end && r_end > guest_phys_base) {
                    if (r_end > UINT64_MAX - (align_16m - 1)) {
                        guest_phys_base = mem_top;
                    } else {
                        u64 next_base = ALIGN_UP(r_end, align_16m);
                        if (next_base > guest_phys_base)
                            guest_phys_base = next_base;
                    }
                    changed = true;
                } else if (r_start < mem_top && r_end > top_floor) {
                    u64 next_top = ALIGN_DOWN(r_start, SZ_16K);
                    if (next_top < mem_top) {
                        mem_top = next_top;
                        changed = true;
                    }
                }
                if (guest_phys_base >= mem_top)
                    break;
            }
        }
        if (!changed)
            break;
    }

    *guest_phys_base_io = guest_phys_base;
    *mem_top_io = mem_top;
}

/* How far aura's heap may still grow once a standalone boot has started hv_init(). */
#define HV_STANDALONE_HEAP_RESERVE (64UL << 20)

static bool hv_standalone_check_mtp_headroom(u64 mtp_stage)
{
    u64 hw = heapblock_high_water();
    if (hw > UINT64_MAX - HV_STANDALONE_HEAP_RESERVE ||
        hw + HV_STANDALONE_HEAP_RESERVE > mtp_stage) {
        printf("HV: standalone heap end 0x%lx is too close to the MTP staging pages at 0x%lx\n", hw,
               mtp_stage);
        return false;
    }
    return true;
}

static int hv_standalone_map_hw_range(u64 pa, u64 size)
{
    if (!size || pa > UINT64_MAX - size || ((pa | size) & 3ULL))
        return -1;
    u64 rem = pa & (SZ_16K - 1);
    u64 head = rem ? min(SZ_16K - rem, size) : 0;
    if (head && hv_map_sw(pa, pa, head) < 0)
        return -1;
    pa += head;
    size -= head;
    u64 body = ALIGN_DOWN(size, SZ_16K);
    if (body && hv_map_hw(pa, pa, body) < 0)
        return -1;
    if (size > body && hv_map_sw(pa + body, pa + body, size - body) < 0)
        return -1;
    return 0;
}

/* Read an optional u32 ADT cell-count property; absent keeps *out, malformed length fails. */
static bool hv_adt_read_cells(int node, const char *name, u32 *out)
{
    u32 len = 0;
    const void *p = adt_getprop(adt, node, name, &len);
    if (!p)
        return true;
    if (len != sizeof(*out))
        return false;
    memcpy(out, p, sizeof(*out));
    return true;
}

/*
 * Map only declared /arm-io ranges (honoring ADT cell sizes, clipping [0, SZ_16K) to preserve
 * the zero-page hook, and strictly bounded by mmio_ceiling) plus RAM-LOW [ram_base, phys_base)
 * in its own hv_standalone_map_hw_range() call so hv_vm.c's CTRR L3-page boundary rule triggers.
 * Unpopulated fabric holes stay unmapped in Stage 2 so speculative or stray accesses take a
 * clean Stage-2 fault instead of an imprecise L2C SError.
 */
static bool hv_standalone_map_low(void)
{
    int node = adt_path_offset(adt, "/arm-io");
    u32 len = 0, ac = 2, sc = 2, pac = 2;
    if (node < 0)
        return false;
    if (!hv_adt_read_cells(node, "#address-cells", &ac) ||
        !hv_adt_read_cells(node, "#size-cells", &sc) ||
        !hv_adt_read_cells(0, "#address-cells", &pac))
        return false;
    const u8 *r = adt_getprop(adt, node, "ranges", &len);
    if (!r || !len || !ac || !pac || !sc || ac > 2 || pac > 2 || sc > 2)
        return false;
    u32 ent = 4U * (ac + pac + sc);
    if ((len % ent) != 0)
        return false;
    u64 mmio_ceiling = ram_base ? ram_base : cur_boot_args.phys_base;
    u32 mapped = 0;
    for (u32 i = 0; i < len; i += ent) {
        u64 pa = 0, size = 0;
        memcpy(&pa, r + i + 4U * ac, 4U * pac);
        memcpy(&size, r + i + 4U * (ac + pac), 4U * sc);
        if (!size)
            continue;
        if (pa > UINT64_MAX - size || pa + size > mmio_ceiling) {
            printf("HV: /arm-io MMIO 0x%lx+0x%lx exceeds ceiling 0x%lx\n", pa, size, mmio_ceiling);
            return false;
        }
        /* Keep the zero-page read hook at [0, SZ_16K) intact. */
        if (pa < SZ_16K) {
            if (pa + size <= SZ_16K)
                continue;
            size -= SZ_16K - pa;
            pa = SZ_16K;
        }
        printf("HV: standalone MMIO range [0x%lx, 0x%lx)\n", pa, pa + size);
        if (hv_standalone_map_hw_range(pa, size) < 0) {
            printf("HV: failed to map MMIO range [0x%lx, 0x%lx)\n", pa, pa + size);
            return false;
        }
        mapped++;
    }
    if (!mapped) {
        printf("HV: standalone: no /arm-io ranges to map\n");
        return false;
    }
    if (ram_base && cur_boot_args.phys_base > ram_base) {
        if (hv_standalone_map_hw_range(ram_base, cur_boot_args.phys_base - ram_base) < 0) {
            printf("HV: failed to map RAM-LOW [0x%lx, 0x%lx)\n", ram_base, cur_boot_args.phys_base);
            return false;
        }
        printf("HV: standalone RAM-LOW [0x%lx, 0x%lx) mapped\n", ram_base, cur_boot_args.phys_base);
    }
    return true;
}

/*
 * Map RAM-HIGH [ALIGN_DOWN(orig_mem_top, SZ_16K), phys_top) (iBoot's GPU/display firmware
 * buffers above region-id-24) and unmap all MCC TZ carveouts plus hardware MTE2 tag storage
 * (region-id-218) fail-closed so trimmed MTE storage is never mapped RW back into Stage 2.
 */
static bool hv_standalone_map_high_ram(u64 orig_mem_top)
{
    if (ram_base && mem_size_actual) {
        if (mem_size_actual > UINT64_MAX - ram_base) {
            printf("HV: invalid DRAM bounds 0x%lx+0x%lx\n", ram_base, mem_size_actual);
            return false;
        }
        u64 top_start = ALIGN_DOWN(orig_mem_top, SZ_16K);
        u64 top_end = ALIGN_DOWN(ram_base + mem_size_actual, SZ_16K);
        if (top_end > top_start && hv_map_hw(top_start, top_start, top_end - top_start) < 0) {
            printf("HV: failed to map RAM-HIGH [0x%lx, 0x%lx)\n", top_start, top_end);
            return false;
        }
    }
    for (size_t i = 0; i < mcc_carveout_count; i++) {
        u64 cb = mcc_carveouts[i].base;
        u64 cs = mcc_carveouts[i].size;
        if (!cs)
            continue;
        if (cb > UINT64_MAX - cs) {
            printf("HV: invalid MCC carveout 0x%lx+0x%lx\n", cb, cs);
            return false;
        }
        u64 ustart = ALIGN_DOWN(cb, SZ_16K);
        u64 uend = ALIGN_UP(cb + cs, SZ_16K);
        if (uend <= ustart) {
            printf("HV: invalid MCC carveout alignment 0x%lx+0x%lx\n", cb, cs);
            return false;
        }
        if (hv_unmap(ustart, uend - ustart) < 0) {
            printf("HV: failed to unmap MCC carveout [0x%lx, 0x%lx)\n", ustart, uend);
            return false;
        }
    }
    if (adt) {
        int cnode = adt_path_offset(adt, "/chosen/carveout-memory-map");
        if (cnode >= 0) {
            u32 len = 0;
            const void *prop = adt_getprop(adt, cnode, "region-id-218", &len);
            if (prop) {
                u64 r[2];
                if (len != sizeof(r)) {
                    printf("HV: malformed region-id-218 length %u\n", len);
                    return false;
                }
                memcpy(r, prop, sizeof(r));
                if (r[1]) {
                    if (r[0] > UINT64_MAX - r[1]) {
                        printf("HV: invalid MTE carveout 0x%lx+0x%lx\n", r[0], r[1]);
                        return false;
                    }
                    u64 ustart = ALIGN_DOWN(r[0], SZ_16K);
                    u64 uend = ALIGN_UP(r[0] + r[1], SZ_16K);
                    if (uend <= ustart) {
                        printf("HV: invalid MTE carveout alignment 0x%lx+0x%lx\n", r[0], r[1]);
                        return false;
                    }
                    if (hv_unmap(ustart, uend - ustart) < 0) {
                        printf("HV: failed to unmap MTE carveout [0x%lx, 0x%lx)\n", ustart, uend);
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

static void hv_t6050_standalone_map_sgx_regions(const void *guest_adt, u64 guest_phys_base,
                                                u64 mem_top)
{
    if (chip_id != T6050 || board_id != 0x08)
        return;

    int gchosen = adt_path_offset(guest_adt, "/chosen");
    u32 uval = 0;
    if (gchosen < 0 ||
        ADT_GETPROP(guest_adt, gchosen, HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY, &uval) !=
            sizeof(uval) ||
        uval != 1)
        return;

    u64 mapped_ram_top = mem_top;
    if (ram_base && mem_size_actual && mem_size_actual <= UINT64_MAX - ram_base) {
        u64 phys_top = ALIGN_DOWN(ram_base + mem_size_actual, SZ_16K);
        if (phys_top > mapped_ram_top)
            mapped_ram_top = phys_top;
    }

    static const char *const sgx_regions[] = {
        "gfx-handoff", "gpu-region", "gfx-shared-region", "gfx-shared-l2-region",
        "gfx-data",    "gfx1-data",
    };
    int sgx = adt_path_offset(adt, "/arm-io/sgx");
    if (sgx < 0)
        return;

    for (size_t i = 0; i < ARRAY_SIZE(sgx_regions); i++) {
        char pname[40];
        u64 rbase = 0, rsize = 0;
        snprintf(pname, sizeof(pname), "%s-base", sgx_regions[i]);
        if (ADT_GETPROP(adt, sgx, pname, &rbase) != sizeof(rbase))
            continue;
        snprintf(pname, sizeof(pname), "%s-size", sgx_regions[i]);
        if (ADT_GETPROP(adt, sgx, pname, &rsize) != sizeof(rsize) || !rsize)
            continue;
        if (((rbase | rsize) & (SZ_16K - 1)) || rbase + rsize < rbase ||
            rbase + rsize > (1ULL << 42))
            continue;
        if (rbase < guest_phys_base || rbase + rsize > mapped_ram_top) {
            if (hv_map_hw(rbase, rbase, rsize) < 0)
                printf("HV: T6050 GPU: failed to map %s 0x%lx+0x%lx\n", sgx_regions[i], rbase,
                       rsize);
        }
    }
}

int hv_boot_windows_mu_standalone(void *mu_image, size_t mu_size)
{
    if (!mu_image || !mu_size) {
        printf("HV: standalone Mu image is empty\n");
        return -1;
    }

    standalone_mu_active = true;

    /*
     * Keep the boot watchdog and USB device mode intact until all fallible
     * initialization and Stage-2 setup succeed so any early error returns
     * cleanly to normal payload failure handling.
     */
    if (chip_id == T8103) {
        hv_t8103_prepare_board(true);

        /* Switch T8103 DCP directly to native 32-bit BGRA so Windows scans out directly
         * without 30bpp software shadow conversion. */
        if ((cur_boot_args.video.depth & 0xff) == 30) {
            if (display_configure(NULL) > 0) {
                mdelay(50);
                display_shutdown(DCP_QUIESCED);
                printf("HV: T8103 switched DCP to native 32bpp BGRA (%lux%lu)\n",
                       cur_boot_args.video.width, cur_boot_args.video.height);
            } else {
                display_shutdown(DCP_QUIESCED);
                printf("HV: T8103 native 32bpp modeset unavailable, keeping 30bpp shadow\n");
            }
        }
    }

    hv_standalone_prepare_board();
    if (chip_id == T8132)
        hv_t8132_power_wireless_rail();

    const struct hv_soc_caps *caps = hv_soc_caps_get();
    u64 flags = caps->standalone_no_tso ? 0 : HV_WINDOWS_TSO;
    if ((cur_boot_args.video.depth & 0xff) == 30)
        flags |= HV_WINDOWS_FB_SHADOW;
    if (caps->standalone_cpufreq_init)
        flags |= HV_WINDOWS_CPUFREQ;
    if (caps->supports_nv2 && !caps->soft_gic_cpuif && !caps->soft_gic_trapall)
        flags |= HV_WINDOWS_SOFT_GIC_TRAPALL;
    if ((caps->standalone_guest_compat || chip_id == T8132) && hv_absent_pmuv3())
        flags |= HV_WINDOWS_GUEST_COMPAT;
    if (caps->standalone_nested_el2 && caps->supports_nv2)
        flags |= HV_WINDOWS_NESTED_EL2;
    u64 mtp_stage = 0, mtp_stage_size = 0;
    bool mtp_below_guest = false;
    if (caps->standalone_mtp &&
        hv_windows_mtp_reservation(&mtp_stage, &mtp_stage_size, &mtp_below_guest)) {
        /* hv_init() lets the MTP write there; later allocations come out of this reserve. */
        if (!hv_standalone_check_mtp_headroom(mtp_stage)) {
            standalone_mu_active = false;
            return -1;
        }
        hv_windows_mtp_clear_stale_dart();
        flags |= HV_WINDOWS_MTP;
    }
    if (chip_id == T8132 && caps->supports_mtp_handoff && adt_path_offset(adt, "/arm-io/mtp") >= 0)
        flags |= HV_WINDOWS_MTP;

    bool t6030_pcie_powered = false;
    bool t6030_pcie_handed_off = false;
    if (chip_id == T6030) {
        if (hv_pcie_t6030_power_rails() == 0)
            t6030_pcie_powered = true;
        else
            printf("HV: T6030 standalone PCIe power-on failed; continuing without PCIe\n");
    }

    if (hv_windows_configure(flags) < 0) {
        printf("HV: standalone hv_windows_configure(0x%lx) failed\n", flags);
        standalone_mu_active = false;
        return -1;
    }

    if (hv_windows_secboot_attach_sep() < 0) {
        printf("HV: standalone secboot SEP attach failed\n");
        standalone_mu_active = false;
        return -1;
    }

    if (hv_init() < 0) {
        printf("HV: standalone hv_init() failed\n");
        if (chip_id == T8132)
            hv_t8132_standalone_cleanup();
        standalone_mu_active = false;
        return -1;
    }

    hv_start_step(PMU_WIN_START_MMIO);
    /*
     * Identity-map MMIO below DRAM first: hooks and service pages set up on top of it must come
     * after it (a later hv_map_hw() replaces them), and the Stage-2 tables it allocates then sit
     * below the guest RAM window computed next.
     */
    if (caps->standalone_launcher_map) {
        if (!hv_standalone_map_low())
            goto fail;
    } else if (hv_map_hw(0x4000, 0x4000, cur_boot_args.phys_base - 0x4000) < 0) {
        printf("HV: failed to map MMIO [0x4000, 0x%lx)\n", cur_boot_args.phys_base);
        goto fail;
    }
    if (chip_id == T6050) {
        /* Map only the ISP WDT window (avoiding isp-exclave-s-proxy at
         * 0x5c1800000..0x5c28b0000). */
        if (hv_map_hw(0x5c3b50000ULL, 0x5c3b50000ULL, 0x8000ULL) < 0) {
            printf("HV: T6050 standalone failed to map ISP WDT\n");
            goto fail;
        }
    }
    if (chip_id == T8103) {
        /* Apple T8103 apcie rejects Device-nGnRnE writes to PCIe BAR space with L2C
         * ACCESS_FAULT (INF=1). Map [0x6a0000000, 0x700000000) as Stage-2 Device-nGnRE
         * so guest Normal-NC (PAGE_WRITECOMBINE) BAR mappings combine to exact Device-nGnRE. */
        if (hv_map_hw_ngnre(0x6a0000000ULL, 0x6a0000000ULL, 0x60000000ULL) < 0) {
            printf("HV: failed to map T8103 PCIe BAR space as Device-nGnRE\n");
            goto fail;
        }
    }
    u8 n1_desc[HV_WINDOWS_N1_DESCRIPTOR_SIZE];
    bool n1_ok = false;
    if (caps->standalone_n1) {
        int n1_rc = hv_windows_n1_acquire(n1_desc, sizeof(n1_desc));
        if (n1_rc == 0) {
            n1_ok = true;
            printf("HV: standalone N1 handoff acquired\n");
        } else if (n1_rc == -2) {
            printf("HV: standalone N1 handoff could not prove drain (rc=%d); quarantining\n",
                   n1_rc);
            goto fail;
        } else {
            printf("HV: standalone N1 handoff skipped (rc=%d)\n", n1_rc);
        }
    }
#ifdef WINDOWS_AUDIO
    hv_start_step(PMU_WIN_START_AUDIO);
    /* J813 AOP audio (hv_audio_j813.c): DMA arena, dart-aop streams and handoff for AppleAopAudio. */
    if (hv_audio_j813_prepare() < 0)
        printf("HV: standalone audio setup failed (non-fatal)\n");
#endif
#ifdef WINDOWS_TOUCHID
    hv_start_step(PMU_WIN_START_TOUCHID);
    /* Touch ID (hv_sep_j804.c): SEP mailbox/GPIO aliases, RO handoff, and dart-sep SID 0 arena. */
    if (hv_sep_j804_board_supported() && hv_sep_j804_prepare() < 0)
        printf("HV: standalone Touch ID setup failed (non-fatal)\n");
#endif

    hv_start_step(PMU_WIN_START_LAYOUT);
    /*
     * Isolate Aura's own code/data/heap (including hv_fb_shadow, secondary EL2
     * stacks, and Stage-2 page tables) strictly below the guest RAM window,
     * mirroring proxyclient/aura/hv/__init__.py.
     */
    if (cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size) {
        printf("HV: standalone boot_args RAM range overflows\n");
        goto fail;
    }
    u64 orig_mem_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    u64 mem_top = orig_mem_top;
    u64 phys_top = (ram_base && mem_size_actual && ram_base <= UINT64_MAX - mem_size_actual)
                       ? (ram_base + mem_size_actual)
                       : 0;
    if (chip_id == T6030 && t6030_pcie_powered && phys_top) {
        if (hv_pcie_t6030_handoff(orig_mem_top, phys_top) == 0)
            t6030_pcie_handed_off = true;
        else
            printf("HV: T6030 standalone PCIe handoff failed; continuing without PCIe\n");
    }
    u64 hw = heapblock_high_water();
    if (hw > UINT64_MAX - HV_STANDALONE_HEAP_RESERVE) {
        printf("HV: standalone heap reserve overflows\n");
        goto fail;
    }
    u64 heap_end = hw + HV_STANDALONE_HEAP_RESERVE;
    u64 guest_phys_base = heap_end;
    if ((flags & HV_WINDOWS_MTP) && mtp_stage > UINT64_MAX - mtp_stage_size)
        goto fail;
    if ((flags & HV_WINDOWS_MTP) && mtp_below_guest) {
        /* The staging pages are aura's: its heap ends below, guest RAM starts above them. */
        if (guest_phys_base > mtp_stage) {
            printf("HV: standalone heap end 0x%lx is past the MTP staging pages at 0x%lx\n",
                   guest_phys_base, mtp_stage);
            goto fail;
        }
        if (guest_phys_base < mtp_stage + mtp_stage_size)
            guest_phys_base = mtp_stage + mtp_stage_size;
    }
    if (guest_phys_base > UINT64_MAX - ((16UL << 20) - 1))
        goto fail;
    guest_phys_base = ALIGN_UP(guest_phys_base, 16UL << 20);
    size_t adt_cap = ALIGN_UP((u64)cur_boot_args.devtree_size + SZ_16K, SZ_16K);
    /*
     * Align the FD slot up to 2 MiB (and at least standalone_mu_slot_min_mb) so
     * platforms whose .fd omits trailing empty blocks never place guest_ba or
     * nvstore_pa inside Mu's FD allocation or straddling FdTop.
     */
    const u64 mu_slot_align = 2UL << 20;
    if (mu_size > UINT64_MAX - (mu_slot_align - 1)) {
        printf("HV: standalone Mu image size 0x%lx overflows\n", (unsigned long)mu_size);
        goto fail;
    }
    u64 mu_slot = ALIGN_UP((u64)mu_size, mu_slot_align);
    u64 min_mu_slot = (u64)caps->standalone_mu_slot_min_mb << 20;
    if (mu_slot < min_mu_slot)
        mu_slot = ALIGN_UP(min_mu_slot, mu_slot_align);
    u64 fixed_overhead = (16UL << 20) + (64UL << 10) + ALIGN_UP(sizeof(struct boot_args), SZ_16K) +
                         ALIGN_UP(AURA_AUTHVARS_STORE_SIZE, SZ_16K);
    if (mu_slot > UINT64_MAX - fixed_overhead ||
        adt_cap > UINT64_MAX - (fixed_overhead + mu_slot) ||
        HV_WINDOWS_HIB_ADT_CAP > UINT64_MAX - (fixed_overhead + mu_slot)) {
        printf("HV: standalone boot span overflows\n");
        goto fail;
    }
    u64 boot_span = fixed_overhead + adt_cap + mu_slot;
    u64 raw_guest_base = guest_phys_base;
    u64 raw_mem_top = mem_top;
    /*
     * Trim [guest_phys_base, mem_top) clear of /chosen/carveout-memory-map
     * regions on all SoCs so neither Mu's PrePi stack nor Aura's initial Mu
     * placement touches firmware-reserved RAM (e.g. MTE tag storage or TZ).
     */
    hv_windows_trim_carveouts(cur_boot_args.phys_base, cur_boot_args.mem_size, boot_span,
                              &guest_phys_base, &mem_top);
    if (!hv_t8132_trim_standalone_layout(orig_mem_top, &guest_phys_base, &mem_top))
        goto fail;
    if (guest_phys_base != raw_guest_base || mem_top != raw_mem_top)
        printf("HV: trimmed guest RAM for /chosen/carveout-memory-map: "
               "[0x%lx, 0x%lx) -> [0x%lx, 0x%lx)\n",
               raw_guest_base, raw_mem_top, guest_phys_base, mem_top);
    hv_windows_hib_fb = 0;
    if (hv_windows_hib_requested) {
        u64 hib_span = fixed_overhead + HV_WINDOWS_HIB_ADT_CAP + mu_slot;
        struct hv_hib_layout l = hv_hib_layout(ram_base, mtp_stage, mtp_stage_size, hib_span);
        u64 fb_size = (flags & HV_WINDOWS_FB_SHADOW)
                          ? hv_hib_fb_size(cur_boot_args.video.stride, cur_boot_args.video.height)
                          : 0;
        /* guest_phys_base is past aura's heap and any reserved range below it. */
        if (guest_phys_base <= l.fb_slot && heap_end <= l.heap_limit &&
            l.fb_slot >= cur_boot_args.phys_base && l.guest_base < mem_top &&
            l.guest_base <= UINT64_MAX - hib_span && hib_span < mem_top - l.guest_base &&
            adt_cap <= HV_WINDOWS_HIB_ADT_CAP && fb_size <= HV_WINDOWS_HIB_FB_SLOT &&
            !hv_windows_carveout_overlaps(cur_boot_args.phys_base, cur_boot_args.mem_size,
                                          l.fb_slot, l.guest_base + hib_span)) {
            guest_phys_base = l.guest_base;
            hv_windows_hib_fb = l.fb_slot;
            adt_cap = HV_WINDOWS_HIB_ADT_CAP;
        } else {
            printf("HV: winhib: no hibernation on this boot (heap end 0x%lx, limit 0x%lx, "
                   "framebuffer slot 0x%lx, framebuffer size 0x%lx, device tree 0x%lx)\n",
                   heap_end, l.heap_limit, l.fb_slot, fb_size, adt_cap);
        }
        printf("HV: winhib: guest RAM [0x%lx, 0x%lx), RAM [0x%lx, +0x%lx)\n", guest_phys_base,
               mem_top, cur_boot_args.phys_base, cur_boot_args.mem_size);
    }
    size_t guest_adt_size = cur_boot_args.devtree_size;
    u64 active_span = fixed_overhead + adt_cap + mu_slot;
    if (guest_phys_base >= mem_top || active_span >= mem_top - guest_phys_base) {
        printf("HV: standalone guest RAM window [0x%lx, 0x%lx) too small\n", guest_phys_base,
               mem_top);
        goto fail;
    }
    u64 cursor = guest_phys_base + (16UL << 20);
    void *guest_adt = (void *)cursor;
    cursor += adt_cap;
    cursor = ALIGN_UP(cursor, 64UL << 10);
    void *mu_base = (void *)cursor;
    cursor += mu_slot;
    struct boot_args *guest_ba = (struct boot_args *)cursor;
    cursor += ALIGN_UP(sizeof(*guest_ba), SZ_16K);
    u64 nvstore_pa = 0;
    u32 nvstore_size = 0;
    bool has_nvstore = hv_windows_secboot_has_nvstore(&nvstore_size, NULL);
    if (has_nvstore || hv_windows_hib_requested) {
        u32 reserve_size = has_nvstore ? nvstore_size : AURA_AUTHVARS_STORE_SIZE;
        cursor = ALIGN_UP(cursor, SZ_16K);
        if (reserve_size > AURA_AUTHVARS_STORE_SIZE &&
            ALIGN_UP((u64)reserve_size, SZ_16K) >= mem_top - cursor) {
            printf("HV: standalone nvstore reservation exceeds guest RAM\n");
            goto fail;
        }
        nvstore_pa = has_nvstore ? cursor : 0;
        cursor += ALIGN_UP((u64)reserve_size, SZ_16K);
    }

    if (guest_phys_base >= mem_top || cursor >= mem_top) {
        printf("HV: standalone guest RAM window [0x%lx, 0x%lx) too small\n", guest_phys_base,
               mem_top);
        goto fail;
    }
    if ((flags & HV_WINDOWS_MTP) && mtp_stage_size && mtp_stage < cursor &&
        guest_phys_base < mtp_stage + mtp_stage_size) {
        printf("HV: standalone guest payload [0x%lx, 0x%lx) overlaps MTP pool [0x%lx, 0x%lx)\n",
               guest_phys_base, cursor, mtp_stage, mtp_stage + mtp_stage_size);
        goto fail;
    }

    memset(guest_adt, 0, adt_cap);
    memcpy(guest_adt, adt, cur_boot_args.devtree_size);
    bool gpu_fw_required =
        (chip_id == T8142 || chip_id == T6050 || chip_id == T6051 || chip_id == T8152);
    bool gpu_fw_ok = false;
    if (gpu_fw_required) {
        struct windows_gpu_fw gpu_fw;
        if (hv_windows_gpu_fw_measure(&gpu_fw)) {
            gpu_fw_ok =
                hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                             HV_WINDOWS_GPU_FW_PROPERTY, &gpu_fw, sizeof(gpu_fw));
            if (!gpu_fw_ok)
                printf("HV: standalone failed to insert /chosen/%s\n", HV_WINDOWS_GPU_FW_PROPERTY);
        }
    }
    bool unified_disp_ok = !gpu_fw_required || gpu_fw_ok;
    if (chip_id == T6030)
        unified_disp_ok = adt_path_offset(adt, "/arm-io/sgx") >= 0 &&
                          adt_path_offset(adt, "/arm-io/gfx-asc") >= 0 &&
                          adt_path_offset(adt, "/arm-io/dcp") >= 0 &&
                          adt_path_offset(adt, "/arm-io/disp0") >= 0;
    if ((caps->standalone_unified_display || chip_id == T8152) && unified_disp_ok) {
        u32 one = 1;
        if (!hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                          HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY, &one, sizeof(one))) {
            printf("HV: standalone failed to insert /chosen/%s\n",
                   HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY);
        }
    }
    if (caps->standalone_cpufreq_marker) {
        u32 one = 1;
        if (!hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                          "aura,windows-cpufreq-v1", &one, sizeof(one))) {
            printf("HV: standalone failed to insert /chosen/aura,windows-cpufreq-v1\n");
        }
    }
    if (chip_id == T6030 && board_id == 0x04) {
        u32 one = 1;
        if (!hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                          "aura,windows-usb-j514s-v1", &one, sizeof(one))) {
            printf("HV: standalone failed to insert /chosen/aura,windows-usb-j514s-v1\n");
        }
    }
    {
        u32 one = 1;
        if (chip_id == T8132 &&
            !hv_t8132_publish_chosen_props(guest_adt, &guest_adt_size, adt_cap))
            goto fail;
        if (!hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                          HV_WINDOWS_PSCI_SUSPEND_PROPERTY, &one, sizeof(one)))
            printf("HV: standalone failed to insert /chosen/%s\n",
                   HV_WINDOWS_PSCI_SUSPEND_PROPERTY);
        if (hv_s2r_standby_wanted()) {
            if (hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                             HV_WINDOWS_S0IX_PROPERTY, &one, sizeof(one)))
                printf("HV: Modern Standby offered to the guest (winsleep)\n");
            else
                printf("HV: standalone failed to insert /chosen/%s\n", HV_WINDOWS_S0IX_PROPERTY);
        }
        if (hv_windows_hib_fb) {
            if (hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                             HV_WINDOWS_HIBER_WRITE_PROPERTY, &one, sizeof(one)))
                printf("HV: Windows hibernation writes allowed (winhib=1)\n");
            else
                printf("HV: standalone failed to insert /chosen/%s\n",
                       HV_WINDOWS_HIBER_WRITE_PROPERTY);
        }
        if (pmu_rtc_init() == 0) {
            u64 boot_epoch = 0;
            if (pmu_read_rtc_epoch(&boot_epoch) == 0) {
                if (!hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                                  "aura,boot-epoch", &boot_epoch,
                                                  sizeof(boot_epoch)))
                    printf("HV: standalone failed to insert /chosen/aura,boot-epoch\n");
                else
                    printf("HV: PMU RTC epoch %lu handed off to guest\n",
                           (unsigned long)boot_epoch);
            }
            if (!hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                              "aura,rtc-hvc-v1", &one, sizeof(one)))
                printf("HV: standalone failed to insert /chosen/aura,rtc-hvc-v1\n");
            if (hv_rtc_ensure_hooked(guest_phys_base, mem_top - guest_phys_base)) {
                if (!hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                                  "aura,rtc-tad-v1", &one, sizeof(one)))
                    printf("HV: standalone failed to insert /chosen/aura,rtc-tad-v1\n");
            }
        }
    }
    if (hv_windows_afe_reset_offered()) {
        u32 one = 1;
        if (!hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                          "aura,mtp-afe-reset-hvc-v1", &one, sizeof(one)))
            printf("HV: standalone failed to insert /chosen/aura,mtp-afe-reset-hvc-v1\n");
    }
    if (chip_id == T8142) {
        hv_soc_sleep_init();
        hv_s2r_init();
    }
    if (n1_ok && !hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                               "aura,windows-n1-v1", n1_desc, sizeof(n1_desc)))
        printf("HV: standalone failed to insert /chosen/aura,windows-n1-v1; no N1\n");
    if (caps->standalone_mtp) {
        /*
         * 1 on a Mac without an MTP: Mu takes an absent property for a handoff and would publish
         * MTP0 with nothing behind. A handoff that failed has already ended the boot in hv_init().
         */
        u32 mtp_disabled = (flags & HV_WINDOWS_MTP) ? 0U : 1U;
        if (!hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                          "aura,windows-mtp-disabled", &mtp_disabled,
                                          sizeof(mtp_disabled))) {
            printf("HV: standalone failed to insert /chosen/aura,windows-mtp-disabled\n");
            goto fail;
        }
    }
    struct hv_j313_gpu_regions j313_gpu;
    bool j313_gpu_handoff = false;
    if (hv_t8103_laptop_panel() &&
        hv_windows_j313_gpu_handoff(mem_top, &j313_gpu)) {
        u32 unified_val = 1;
        if (hv_windows_adt_set_or_insert(guest_adt, &guest_adt_size, adt_cap, "/chosen",
                                         HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY, &unified_val,
                                         sizeof(unified_val))) {
            j313_gpu_handoff = true;
            printf("HV: J313 g13g 27.2 unified GPU+Display marker injected into guest ADT\n");
        } else {
            printf("HV: standalone failed to insert /chosen/%s\n",
                   HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY);
        }
    }
    if (hv_windows_secboot_prepare(guest_adt, &guest_adt_size, adt_cap, mu_image, mu_size,
                                   guest_phys_base, mem_top - guest_phys_base, nvstore_pa) < 0) {
        printf("HV: standalone secboot handoff preparation failed\n");
        goto fail;
    }
    memcpy(mu_base, mu_image, mu_size);
    if (mu_slot > mu_size)
        memset((u8 *)mu_base + mu_size, 0, mu_slot - mu_size);

    *guest_ba = cur_boot_args;
    guest_ba->phys_base = guest_phys_base;
    guest_ba->virt_base = cur_boot_args.virt_base + (guest_phys_base - cur_boot_args.phys_base);
    guest_ba->mem_size = mem_top - guest_phys_base;
    guest_ba->devtree = (void *)((u64)guest_adt - guest_ba->phys_base + guest_ba->virt_base);
    guest_ba->devtree_size = guest_adt_size;
    guest_ba->top_of_kernel_data = ALIGN_UP(cursor, SZ_16K);

    dc_civac_range(guest_adt, adt_cap);
    dc_civac_range(mu_base, mu_slot);
    dc_civac_range(guest_ba, ALIGN_UP(sizeof(*guest_ba), SZ_16K));
    sysop("dsb sy");
    ic_ialluis();
    sysop("dsb ish");
    sysop("isb");

    hv_start_step(PMU_WIN_START_RAM);
    if (hv_map_hw(guest_phys_base, guest_phys_base, guest_ba->mem_size) < 0) {
        printf("HV: failed to map guest RAM [0x%lx, +0x%lx)\n", guest_phys_base, guest_ba->mem_size);
        goto fail;
    }
    __atomic_store_n(&standalone_guest_ram_base, guest_phys_base, __ATOMIC_RELEASE);
    __atomic_store_n(&standalone_guest_ram_top, mem_top, __ATOMIC_RELEASE);
    if (j313_gpu_handoff) {
        /* Map any validated iBoot GPU FW/UAT carveouts sitting outside [0x4000, phys_base)
         * (specifically the four top-of-RAM UAT regions above mem_top) into Stage-2. */
        for (int i = 0; i < HV_J313_GPU_REGION_COUNT; i++) {
            u64 rbase = j313_gpu.base[i];
            u64 rsize = j313_gpu.size[i];
            if (rbase >= cur_boot_args.phys_base) {
                if (hv_map_hw(rbase, rbase, rsize) < 0) {
                    printf("HV: failed to map J313 GPU carveout %d [0x%lx, +0x%lx)\n", i, rbase,
                           rsize);
                    goto fail;
                }
            }
        }
        printf("HV: J313 g13g 27.2 GPU carveouts mapped (text=0x%lx data=0x%lx ro=0x%lx "
               "handoff=0x%lx ttbat=0x%lx pt=0x%lx l2=0x%lx)\n",
               j313_gpu.base[4], j313_gpu.base[5], j313_gpu.base[6], j313_gpu.base[0],
               j313_gpu.base[1], j313_gpu.base[2], j313_gpu.base[3]);
    }
    if (!(flags & HV_WINDOWS_FB_SHADOW) && cur_boot_args.video.base &&
        cur_boot_args.video.stride && cur_boot_args.video.height) {
        u64 fb_base = ALIGN_DOWN(cur_boot_args.video.base, SZ_16K);
        u64 fb_end = ALIGN_UP(cur_boot_args.video.base +
                                  (u64)cur_boot_args.video.stride * cur_boot_args.video.height,
                              SZ_16K);
        if (fb_base < guest_phys_base || fb_end > mem_top) {
            if (hv_map_hw(fb_base, fb_base, fb_end - fb_base) < 0) {
                printf("HV: failed to map framebuffer [0x%lx, 0x%lx)\n", fb_base, fb_end);
                goto fail;
            }
        }
    }
    if (caps->standalone_launcher_map && !hv_standalone_map_high_ram(orig_mem_top))
        goto fail;
    hv_t6050_standalone_map_sgx_regions(guest_adt, guest_phys_base, mem_top);
    if (chip_id == T8132)
        hv_t8132_finish_standalone_setup(guest_adt, guest_adt_size, mem_top);

    /* Native 32bpp BGRA needs no 250 Hz shadow conversion tick: use 100 Hz for housekeeping. */
    hv_tick_interval = mrs(CNTFRQ_EL0) / ((flags & HV_WINDOWS_FB_SHADOW) ? 250 : 100);
    if (!(hv_soc_caps_get()->allows_no_fast_ipi && !hv_fast_ipi()))
        hv_secondary_tick_interval = mrs(CNTFRQ_EL0) / HV_SLOW_TICK_RATE;

    __atomic_store_n(&standalone_uart_total, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&standalone_uart_base, 0, __ATOMIC_RELEASE);
    {
        int uart_path[8];
        u64 uart_base = 0;
        if (adt_path_offset_trace(adt, "/arm-io/uart0", uart_path) > 0 &&
            adt_get_reg(adt, uart_path, "reg", 0, &uart_base, NULL) == 0 && uart_base) {
            __atomic_store_n(&standalone_uart_base, uart_base, __ATOMIC_RELEASE);
            hv_map_hook(uart_base, handle_standalone_uart, SZ_16K);
            printf("HV: standalone UART0 capture hooked at 0x%lx\n", uart_base);
        }
    }

    sysop("dsb ishst");
    sysop("tlbi vmalls12e1is");
    sysop("dsb ish");
    sysop("isb");

    /*
     * Point of no return: all fallible setup has succeeded. Release all USB-C
     * ports (including USB0) for Mu/Windows host ownership, restore HPM IRQs,
     * and disarm Aura's boot watchdog right before entering the guest.
     * Any return from hv_start() reboots cleanly rather than returning to
     * ordinary payload failure handling without USB or watchdog recovery.
     */
    if (caps->release_non_proxy_usb)
        usb_release_non_proxy_for_guest(IODEV_MAX);
    if (caps->restore_hpm_irqs)
        usb_hpm_restore_irqs(caps->restore_proxy_hpm_irqs);

    wdt_disarm_boot();
    if (!hv_windows_trial_start())
        wdt_disable();

    u64 regs[4] = {(u64)guest_ba, 0, 0, 0};
    printf("HV: standalone Windows Aura booting Mu at %p (guest RAM [0x%lx, 0x%lx), boot_args=%p, "
           "size=0x%lx)\n",
           mu_base, guest_phys_base, mem_top, guest_ba, mu_size);
#ifdef ESP_STAGE2
    if (!caps->standalone_hide_logstrip)
        hv_logstrip_start();
#endif
    hv_windows_exit_record(&(struct hv_exit_record){.kind = HV_EXIT_START, .cpu = smp_id()});
    hv_exit_step(PMU_WIN_RUNNING);
    int ret = hv_start(mu_base, regs);
    hv_csm_display_restore_gop();
    if (ret == 1 || ret == 2)
        hv_windows_standalone_end(ret);
    hv_fb_shadow_ctl(HV_FB_SHADOW_CTL_PAUSE);
    fb_set_active(true);
    printf("\nHV: STANDALONE EXIT ret=%d win_active=%d win_ready=%d uart_bytes=%u\n",
           ret, hv_native_aic_windows_active(), hv_native_aic_windows_ready(),
           standalone_uart_total);
    printf("--- MU SERIAL TAIL ---\n");
    u32 len = standalone_uart_total < 1800 ? standalone_uart_total : 1800;
    u32 start = standalone_uart_total - len;
    for (u32 i = 0; i < len; i++) {
        char c = standalone_uart_ring[(start + i) % STANDALONE_UART_RING];
        if (c == '\r')
            continue;
        if (c == '\n' || (c >= 0x20 && c <= 0x7e))
            printf("%c", c);
    }
    printf("\n--- REBOOTING IN 3s (ret=%d) ---\n", ret);
    if (chip_id == T8132)
        hv_t8132_standalone_cleanup();
    iodev_console_flush();
    mdelay(3000);
    flush_and_reboot();
    return ret;

fail:
    if (t6030_pcie_handed_off)
        hv_pcie_t6030_teardown();
    /*
     * As in hv_start_session(): hv_init() may have started the MTP, which writes to its staging
     * pages, and Stage 2 may be half built. Stop the MTP, quarantine the session against any
     * later guest entry, and clear standalone/hibernation state.
     */
    if (chip_id == T8132)
        hv_t8132_standalone_cleanup();
    hv_windows_mtp_stop();
    hv_windows_quarantine();
    hv_windows_hib_fb = 0;
    standalone_mu_active = false;
    return -1;
}

static u64 adt_el2_pa;
static u64 adt_el2_size;
static u64 adt_el2_window_size;

static int hv_map_el2_adt_alias(const struct hv_soc_caps *caps)
{
    adt_el2_pa = 0;
    adt_el2_size = 0;
    adt_el2_window_size = 0;

    if (!caps->map_el2_adt_alias)
        return 0;

    u64 devtree_size = cur_boot_args.devtree_size;
    if (!adt || !devtree_size || devtree_size > UINT64_MAX - (SZ_16K - 1)) {
        printf("HV: invalid devtree_size 0x%lx for EL2 ADT alias\n", (unsigned long)devtree_size);
        return -1;
    }

    u64 adt_base = caps->adt_36bit_va ? ADT_EL2_36_BIT : ADT_EL2_42_BIT;
    u64 adt_size = ALIGN_UP(devtree_size, SZ_16K);
    if (hv_map_hw(adt_base, (u64)adt, adt_size) < 0) {
        printf("HV: cannot map the Mu ADT alias\n");
        return -1;
    }

    u64 backed = adt_size;
    /*
     * Back what legacy drivers map past the end of the tree (up to ADT_EL2_WINDOW_SIZE).
     * Windows cleans the cache of every page of a dropped mapping once it tracks 2 GiB
     * of them, read or not, and an unmapped page is fatal. Larger ADTs (> ADT_EL2_WINDOW_SIZE)
     * are already backed across their full ALIGN_UP(devtree_size, SZ_16K) span.
     */
    if (adt_size < ADT_EL2_WINDOW_SIZE) {
        void *filler = memalign(SZ_16K, SZ_16K);
        if (filler) {
            memset(filler, 0, SZ_16K);
            dc_civac_range(filler, SZ_16K);
            sysop("dsb sy");
        }
        for (u64 off = adt_size; off < ADT_EL2_WINDOW_SIZE; off += SZ_16K) {
            if (!filler || hv_map_hw(adt_base + off, (u64)filler, SZ_16K) < 0) {
                printf("HV: ADT alias ends at 0x%lx, short of the drivers' window\n", off);
                break;
            }
            backed = off + SZ_16K;
        }
    }

    adt_el2_pa = adt_base;
    adt_el2_size = adt_size;
    adt_el2_window_size = backed;
    return 0;
}

bool hv_adt_el2_info(u64 *pa_out, u64 *size_out, u64 *window_out)
{
    if (!adt_el2_pa || !adt_el2_size) {
        if (pa_out)
            *pa_out = 0;
        if (size_out)
            *size_out = 0;
        if (window_out)
            *window_out = 0;
        return false;
    }
    if (pa_out)
        *pa_out = adt_el2_pa;
    if (size_out)
        *size_out = adt_el2_size;
    if (window_out)
        *window_out = adt_el2_window_size;
    return true;
}

/*
 * What a session ended with.  A CPU or the MTP handoff that did not stop in time is an error to a
 * host, which must not start another guest.  A standalone boot starts none: there the guest's own
 * SYSTEM_OFF (1) or SYSTEM_RESET (2) stands, or a shutdown would end as a restart.
 */
static int hv_session_status(int result, int exit_reason, bool standalone)
{
    if (standalone && (exit_reason == 1 || exit_reason == 2))
        return exit_reason;
    return result ? result : exit_reason;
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
    __atomic_store_n(&hv_windows_exit_once, 0, __ATOMIC_RELEASE);
    if (!hv_windows_check_guest_ctxr((const struct boot_args *)regs[0]) ||
        !hv_windows_mtp_map_guest() || !hv_fb_init((struct boot_args *)regs[0])) {
        hv_windows_mtp_stop();
        hv_windows_quarantine();
        return -1;
    }

    memset(hv_should_exit, 0, sizeof(hv_should_exit));
    memset(hv_started_cpus, 0, sizeof(hv_started_cpus));

    hv_started_cpus[boot_cpu_idx] = true;
    hv_ipi_map_init();

    msr(VBAR_EL1, _hv_vectors_start);

    if (gxf_enabled())
        gl2_call(hv_set_gxf_vbar, 0, 0, 0, 0);

    /*
     * Windows needs the GICD/GICR MMIO records advertised by Mu only while it
     * classifies the startup controller.  Initialize those register hooks after
     * the host's broad mappings are complete, but leave HCR.IMO clear and never
     * enable ICH/LRs: this is a topology carrier, not an interrupt-delivery path.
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
    if (hv_soc_caps_get()->alias_port2_axi2af) {
        if (hv_map_hw(0xF00100000ULL, 0xF00000000ULL, 0x8000ULL) < 0)
            printf("HV: WARNING: failed to alias atc-phy2 axi2af at 0xF00100000\n");
    }

    hv_native_aic_transition_init();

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

    const struct hv_soc_caps *caps = hv_soc_caps_get();

    if (caps->disable_counter_redirect && cpu_features->counter_redirect) {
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
    if (caps->slow_primary_tick) {
        hv_tick_interval = mrs(CNTFRQ_EL0) / HV_SLOW_TICK_RATE;
        printf("HV: %s: arming safe primary EL2 liveness tick\n", caps->name);
    } else if (caps->lower_tick_when_fb_paused && hv_has_ecv && hv_fast_ipi()) {
        u64 rate = hv_windows_active_tick_rate();
        hv_tick_interval = mrs(CNTFRQ_EL0) / rate;
        printf("HV: %s: ECV + Fast-IPI active; primary host tick set to %lu Hz\n",
               caps->name, rate);
    } else {
        printf("HV: Arming primary host tick\n");
    }
    hv_pinned_cpu = -1;
    hv_want_cpu = -1;
    hv_cpus_in_guest = BIT(smp_id());

    if (hv_map_el2_adt_alias(caps) < 0) {
        hv_windows_mtp_stop();
        hv_windows_quarantine();
        return -1;
    }

    if (chip_id == T8103) {
        /* Apple T8103 apcie rejects Device-nGnRnE accesses to PCIe BAR space with L2C
         * ACCESS_FAULT (INF=1). Ensure [0x6a0000000, 0x700000000) is mapped Stage-2
         * Device-nGnRE on both proxy and standalone boots. */
        if (hv_map_hw_ngnre(0x6a0000000ULL, 0x6a0000000ULL, 0x60000000ULL) < 0) {
            printf("HV: failed to map T8103 PCIe BAR space as Device-nGnRE\n");
            hv_windows_mtp_stop();
            hv_windows_quarantine();
            return -1;
        }
    }

#ifdef WINDOWS_AUDIO
    /*
     * AOP audio on a host-launched boot (hv_audio_j813.c): the RO handoff page and the AOP DART
     * DMA arena for AppleAopAudio, on top of the host's mappings, as the standalone boot does.
     * Its buffers come from Aura's heap, below guest RAM. J8MEDCAP reports it to the driver
     * only once it is ready. Not fatal.
     */
    if (!hv_standalone_mu_active() && hv_audio_j813_prepare() < 0)
        printf("HV: %s: audio setup failed (non-fatal)\n", caps->name);
#endif

#ifdef WINDOWS_TOUCHID
    /*
     * Touch ID on a host-launched boot (hv_sep_j804.c): snapshot xART if secboot attach did not
     * already do so, then map the RO handoff, 4 MiB NC DMA arena, dart-sep SID 0, and
     * mailbox/GPIO aliases on top of the host's mappings, as the standalone boot does. Not fatal.
     */
    if (!hv_standalone_mu_active() && hv_sep_j804_board_supported()) {
        if (!hv_sep_j804_xart_snapshotted()) {
            bool started_here = !nvme_session_live();
            if (!started_here || nvme_init()) {
                if (hv_sep_j804_snapshot_xart_nvme() < 0)
                    printf("HV: Touch ID xART snapshot unavailable (non-fatal)\n");
                if (started_here)
                    (void)hv_nvme_shutdown_for_guest();
            } else {
                printf("HV: NVMe init failed during Touch ID xART snapshot (non-fatal)\n");
            }
        }
        if (hv_sep_j804_prepare() < 0)
            printf("HV: Touch ID setup failed (non-fatal)\n");
    }
#endif

    if (chip_id == T6050 && board_id == 0x08) {
        const struct boot_args *gba = (const struct boot_args *)regs[0];
        if (gba && gba->mem_size > 0 &&
            hv_sdxc_t6050_prepare(gba->phys_base, gba->mem_size) < 0)
            printf("HV: T6050: SDXC setup failed (non-fatal)\n");
        if (hv_tbt_t6050_prepare() < 0)
            printf("HV: T6050: TBT1 apciec1 ECAM hook failed (non-fatal)\n");
    }

    hv_windows_secboot_guest_enter((const struct boot_args *)regs[0]);

    hv_t8152_quiesce_guest_vtimer(true);
    /* ACPI000E Time & Alarm Device MMIO backend backed by primary SPMI PMU RTC. */
    hv_rtc_guest_entered();
    if (caps->preferred_tick_cpu >= 0 && hv_tick_cpu_req == -1 &&
        boot_cpu_idx != caps->preferred_tick_cpu && smp_is_alive(caps->preferred_tick_cpu)) {
        hv_tick_cpu_req = caps->preferred_tick_cpu;
        printf("HV: %s: offloading host tick to E-core CPU %d once online (boot CPU %d)\n",
               caps->name, hv_tick_cpu_req, boot_cpu_idx);
    }
    hv_tick_cpu_last = -1;
    if (hv_tick_cpu_req >= 0 && hv_tick_cpu_req != boot_cpu_idx)
        printf("HV: host tick: CPU %d while it is in the guest, the boot CPU %d until then and "
               "whenever it is not\n",
               hv_tick_cpu_req, boot_cpu_idx);
    else
        printf("HV: host tick: the boot CPU %d\n", boot_cpu_idx);
    printf("HV: Entering guest at %p (x0=0x%lx)\n", entry, regs[0]);
    hv_nv2_cpu_arm();
    if (!hv_nv2_cpu_armed() && hv_standalone_mu_active() && chip_id == T8132 && hv_absent_pmuv3() &&
        hv_windows_guest_compat_enabled() && FIELD_GET(ID_AA64MMFR0_FGT, mrs(ID_AA64MMFR0_EL1))) {
        msr(SYS_HFGWTR_EL2, mrs(SYS_HFGWTR_EL2) | BIT(29) | BIT(38)); /* SCTLR_EL1 | VBAR_EL1 */
        sysop("isb");
    }
    hv_refresh_pmccntr_fastpath();
    hv_windows_trial_watcher_start();
    if (hv_standalone_mu_active()) {
        if (cpu_features->apple_sysregs_unlocked) {
            u64 sts = mrs(SYS_IMP_APL_L2C_ERR_STS);
            if (sts & (L2C_ERR_STS_ACCESS_FAULT | L2C_ERR_STS_RECURSIVE_FAULT))
                msr(SYS_IMP_APL_L2C_ERR_STS, sts);
        }
        fb_set_active(false);
    }
    /*
     * Arm the primary host tick immediately before guest entry (after all ADT,
     * SPMI/RTC, NV2, and console printf setup) so a >200 us EL2h setup step
     * cannot fire the 5 kHz tick in EL2h and get permanently masked by
     * exc_fiq() ("PHYS timer IRQ, masking") before ERET.
     */
    hv_arm_tick(false);
    sysop("isb");
    hv_sync_cntvoff();
    hv_enter_guest(regs[0], regs[1], regs[2], regs[3], entry);
    __atomic_store_n(&hv_sysreg_fastpath_flags, 0, __ATOMIC_RELEASE);
    memset(hv_cntpct_fastpath_cpu, 0, sizeof(hv_cntpct_fastpath_cpu));

    __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(smp_id()), __ATOMIC_ACQUIRE);
    spin_lock(&bhl);

    hv_started_cpus[boot_cpu_idx] = false;
    spin_unlock(&bhl);
    hv_windows_trial_watcher_end(hv_trial_watcher);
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
    return hv_session_status(result, __atomic_load_n(&hv_windows_exit_reason, __ATOMIC_ACQUIRE),
                             standalone_mu_active);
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
    hv_trap_smc_chicken();
    if (hv_soc_caps_get()->require_wfi_trap && !(mrs(HCR_EL2) & HCR_TWI))
        hv_safe_reset("secondary without HCR_EL2.TWI");
    if (hv_soc_caps_get()->require_wfe_trap && !(mrs(HCR_EL2) & HCR_TWE))
        hv_safe_reset("secondary without HCR_EL2.TWE");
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
    hv_guest_actlr_write(__atomic_load_n(&info->actlr_el1, __ATOMIC_ACQUIRE));
    if (cpu_features->apple_sysregs_unlocked) {
        msr(SYS_IMP_APL_SPRR_CONFIG_EL1, info->sprr_config);
        if (info->sprr_config & SPRR_CONFIG_EN)
            msr(SYS_IMP_APL_GXF_CONFIG_EL1, info->gxf_config);
    }

    hv_t8152_quiesce_guest_vtimer(false);

    /* T8152: a CPU started by the guest OS gets a CPU interface fresh from reset. */
    hv_t8152_gic_cpu_start();
    /* APs started by Windows inherit the post-EBS FIQ bridge policy. */
    hv_native_aic_enter_cpu();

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

    if (hv_standalone_mu_active() && cpu_features->apple_sysregs_unlocked) {
        u64 sts = mrs(SYS_IMP_APL_L2C_ERR_STS);
        if (sts & (L2C_ERR_STS_ACCESS_FAULT | L2C_ERR_STS_RECURSIVE_FAULT))
            msr(SYS_IMP_APL_L2C_ERR_STS, sts);
        sysop("isb");
    }

    if (hv_soc_caps_get()->defer_secondary_tick)
        printf("HV: %s: deferring secondary EL2 host tick during Mu/NVMe bring-up\n",
               hv_soc_caps_get()->name);
    if (arm_nv2)
        hv_nv2_cpu_arm();
    else if (hv_sw_vel2_active())
        hv_sw_vel2_enter_nonvm_child();
    if (!hv_nv2_cpu_armed() && hv_standalone_mu_active() && chip_id == T8132 && hv_absent_pmuv3() &&
        hv_windows_guest_compat_enabled() && FIELD_GET(ID_AA64MMFR0_FGT, mrs(ID_AA64MMFR0_EL1))) {
        msr(SYS_HFGWTR_EL2, mrs(SYS_HFGWTR_EL2) | BIT(29) | BIT(38)); /* SCTLR_EL1 | VBAR_EL1 */
        sysop("isb");
    }
    hv_refresh_cntpct_fastpath_cpu();
    hv_sync_cntvoff();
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

/* Where a secondary's EL2 stack in the guest begins. */
u64 hv_secondary_stack_top(int cpu)
{
    return hv_secondary_stacks[cpu] ? (u64)hv_secondary_stacks[cpu] + HV_SECONDARY_STACK_SIZE
                                    : (u64)smp_secondary_stack(cpu) + SECONDARY_STACK_SIZE;
}

static void hv_enter_secondary(void *entry, u64 regs[4])
{
    u8 *stack = hv_secondary_stacks[smp_id()];

    if (!hv_soc_caps_get()->defer_secondary_tick) {
        hv_arm_tick(true);
        sysop("isb");
    }

    hv_sync_cntvoff();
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
    bool watcher = hv_windows_trial_watcher_end(cpu);
    u64 ignored;
    if (smp_wait_timed(cpu, &ignored, 1000) == SMP_TIMEOUT)
        return SMP_TIMEOUT;

    hv_setup_pending[cpu] = true;
    int ret = watcher ? 0 : mmu_init_secondary(cpu);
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
           (void *)hv_secondary_stack_top(cpu));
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
    /*
     * A flag alone is not enough: a CPU only sees it on its next EL2 entry.  With
     * defer_secondary_tick (T8142) secondaries have no host tick, and a guest that is
     * shutting down parks its other cores with their timers off, so such a core may
     * never enter EL2 again; the boot CPU parked that way never returns from
     * hv_enter_guest().  The kick is a Fast IPI (FIQ), and hv_exc_fiq() checks the
     * flag first.  It is latched, so a CPU that is at EL2 now takes it on its eret.
     */
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu != smp_id() && __atomic_load_n(&hv_started_cpus[cpu], __ATOMIC_ACQUIRE))
            hv_kick_cpu(cpu);
    }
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
    if (__atomic_exchange_n(&hv_windows_exit_once, 1, __ATOMIC_ACQ_REL) != 0) {
        __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(smp_id()), __ATOMIC_ACQ_REL);
        hv_exit_guest();
    }
    /* From here on the exit path's own watchdog bounds what is left. */
    __atomic_store_n(&hv_windows_trial.ending, true, __ATOMIC_RELEASE);
    if (hv_windows_trial.active)
        wdt_arm_backstop(HV_TRIAL_EXIT_S);
    /* No idle core starts a sleep from here on. And no PMU note with the sleep state armed: the
     * PMU's SPMI bus may be off. */
    hv_s2r_soc_disarm();
    if (hv_sleep_is_prepared())
        hv_sleep_ctl(HV_SLEEP_CTL_RESUME);
    /* First of all: an exit that stops while the guest CPUs are collected is not a guest that
     * never asked for one. */
    if (standalone_mu_active) {
        struct hv_exit_record r = {
            .kind = HV_EXIT_CALL, .cpu = smp_id(), .where = hv_exit_where, .pc = hv_get_elr()};
        /* The console of a guest that ran is not saved: this is what is left of the test. */
        if (hv_s2r_test_record(&r.esr, &r.addr))
            r.spsr = hv_s2r_test_rehearsed();
        hv_windows_exit_record(&r);
        hv_exit_step(reset ? PMU_WIN_RESET_CALL : PMU_WIN_OFF_CALL);
    }
    hv_windows_request_exit(reset ? 2 : 1);
    __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(smp_id()), __ATOMIC_ACQUIRE);
#ifdef ESP_STAGE2
    /* Keep the strip on the panel from here to the reset: a stall names its step. */
    if (!(hv_standalone_mu_active() && hv_soc_caps_get()->standalone_hide_logstrip))
        hv_logstrip_force();
#endif
    printf("HV: Windows requested SYSTEM_%s on CPU %d; draining guest CPUs\n",
           reset ? "RESET" : "OFF", smp_id());
#ifdef ESP_STAGE2
    if (!(hv_standalone_mu_active() && hv_soc_caps_get()->standalone_hide_logstrip))
        hv_fb_logstrip_refresh();
#endif
    hv_exit_guest();
}

static void hv_standby_enter(void);
static void hv_standby_leave(void);

/* The epochs of the test of the standby steps (hv_s2r_test.h), which the guest takes no part in. */
static void hv_windows_s2r_test_tick(void)
{
    switch (hv_s2r_test_poll(mrs(CNTPCT_EL0), mrs(CNTFRQ_EL0))) {
        case HV_S2R_TEST_OPEN:
            hv_standby_enter();
            break;
        case HV_S2R_TEST_CLOSE:
            hv_standby_leave();
            hv_s2r_test_closed();
            break;
        case HV_S2R_TEST_NOTHING:
            break;
    }
}

/*
 * The guest is ended as by a SYSTEM_RESET it did not ask for. If its CPUs cannot be collected, or
 * an exit it did ask for is stuck, nothing re-arms the watchdog any more and that one resets the
 * Mac.
 */
static void hv_windows_end_guest(u8 flags, const char *why)
{
    if (__atomic_exchange_n(&hv_windows_exit_once, 1, __ATOMIC_ACQ_REL) != 0)
        return;
    wdt_arm_backstop(HV_TRIAL_WDT_S);
    hv_s2r_soc_disarm();
    pmu_win_note_flags(flags);
    hv_exit_step(PMU_WIN_RESET_CALL);
    printf("HV: %s, ending the Windows session\n", why);
    hv_windows_request_exit(2);
}

/* From the host tick, under bhl. */
static void hv_windows_trial_tick(struct exc_info *ctx)
{
    if (__atomic_load_n(&hv_windows_core_lost, __ATOMIC_ACQUIRE))
        hv_windows_end_guest(0, "a core did not come back from a standby step");
    if (hv_windows_trial_observing()) {
        __atomic_store_n(&hv_trial_last_tick, mrs(CNTPCT_EL0), __ATOMIC_RELEASE);
        struct hv_exit_record r = {
            .kind = HV_EXIT_TICK,
            .cpu = smp_id(),
            .pc = ctx->elr,
            .esr = (u64)(u16)__atomic_load_n(&hv_trial_adopted, __ATOMIC_RELAXED) << 16 |
                   __atomic_load_n(&hv_trial_seen, __ATOMIC_RELAXED),
            .addr = hv_trial_trap[smp_id()].elr,
            .spsr = ctx->spsr};
        struct hv_exit_slept slept;

        if (hv_s2r_test_record(&r.esr, &r.addr)) {
            r.kind = HV_EXIT_S2R_TICK;
        } else if (hv_s2r_soc_slept(&slept)) {
            slept.standby = __atomic_load_n(&hv_standby_active, __ATOMIC_ACQUIRE);
            slept.left = __atomic_load_n(&hv_standby_left_at, __ATOMIC_ACQUIRE) == slept.wakes;
            hv_exit_slept_encode(&slept, &r.esr, &r.addr);
        }
        hv_windows_exit_record(&r);
        hv_windows_s2r_test_tick();
    }
    switch (hv_trial_step(&hv_windows_trial, mrs(CNTPCT_EL0), mrs(CNTFRQ_EL0))) {
        case HV_TRIAL_FEED:
            wdt_arm_backstop(HV_TRIAL_WDT_S);
            break;
        case HV_TRIAL_DEADLINE:
            hv_windows_end_guest(PMU_WIN_FLAG_DEADLINE, "trial: deadline reached");
            break;
        case HV_TRIAL_NOTHING:
            break;
    }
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
    const struct hv_soc_caps *caps = hv_soc_caps_get();
    if (caps->require_wfi_trap)
        val = (val | HCR_TWI | HCR_PTW) & ~HCR_FWB;
    if (caps->require_wfe_trap)
        val |= HCR_TWE;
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
    u64 wake = __atomic_load_n(&hv_wfi_wake_interval, __ATOMIC_RELAXED);
    int primary = hv_pinned_cpu == -1 ? hv_tick_owner() : hv_pinned_cpu;
    /* Not where the idle cores themselves are what a deeper sleep waits for (hv_s2r.h). */
    if (hv_sleep_is_prepared() && !hv_s2r_standby_wanted() && smp_id() != primary) {
        u64 slow = mrs(CNTFRQ_EL0) / HV_STANDBY_SECONDARY_WFI_WAKE_RATE;
        if (slow > wake)
            wake = slow;
    }
    if (smp_id() == boot_cpu_idx) {
        u32 disp_hz = hv_csm_display_poll_hz();
        if (disp_hz) {
            u64 disp_interval = mrs(CNTFRQ_EL0) / disp_hz;
            if (disp_interval && disp_interval < wake)
                wake = disp_interval;
        }
    }

    if (hv_host_timer_uses_cnthp()) {
        u64 interval = smp_id() == primary ? __atomic_load_n(&hv_tick_interval, __ATOMIC_ACQUIRE)
                                           : hv_secondary_tick_interval;
        u64 now = hv_host_counter();
        struct hv_tick_deadline *state = &hv_periodic_deadlines[smp_id()];
        hv_tick_deadline_init(state, now, interval);
        hv_host_timer_write_tval(hv_tick_deadline_delay(state, now, wake));
        hv_host_timer_write_ctl(CNTx_CTL_ENABLE);
    } else {
        /* Never postpone an earlier armed host tick (e.g. T8152's 5 kHz scanout tick
         * on the tick-owner CPU, where hv_tick_interval < hv_wfi_wake_interval).
         * Unconditionally writing hv_wfi_wake_interval (1 ms) on every guest WFI
         * starved hv_tick() -> hv_scanout_tick() to ~0.5-1 Hz whenever the tick CPU
         * took short WFIs (< 1 ms), dropping guest vblank/scanout delivery to ~0.5 FPS. */
        u64 ctl = mrs(CNTP_CTL_EL0);
        s64 rem = (s64)(s32)mrs(CNTP_TVAL_EL0);
        bool armed = (ctl & CNTx_CTL_ENABLE) && !(ctl & CNTx_CTL_IMASK);
        if (smp_id() == boot_cpu_idx && (hv_csm_display_poll_hz() > 0U || hv_disp_deadline.valid)) {
            u64 now = hv_host_counter();
            if (!hv_disp_deadline.valid && armed && rem > 0) {
                hv_disp_deadline.next = now + (u64)rem;
                hv_disp_deadline.interval = __atomic_load_n(&hv_tick_interval, __ATOMIC_ACQUIRE);
                hv_disp_deadline.valid = true;
            }
            if (hv_disp_deadline.valid)
                wake = hv_tick_deadline_delay(&hv_disp_deadline, now, wake);
        }
        if (!armed || rem > (s64)wake) {
            hv_host_timer_write_tval(wake);
            hv_host_timer_write_ctl(CNTx_CTL_ENABLE);
        }
    }
}

/*
 * The guest's Modern Standby epoch.  Offered only where guest timers are the real EL02 timers and
 * cross-CPU kicks are Fast IPIs: there the WFI wake delivers no timer or IPI, it only paces the
 * idle-path polling.  The polling-IPI carrier (no Fast IPI, hv_kick_cpu()) and nested EL2 depend
 * on the full rate and never advertise it.
 */
bool hv_standby_wake_supported(void)
{
    return hv_soc_caps_get()->supports_standby_wake && hv_fast_ipi() &&
           !hv_windows_nested_el2_enabled();
}

static void hv_standby_apply_enter_locked(u64 standby_interval)
{
    u64 cur_tick = __atomic_load_n(&hv_tick_interval, __ATOMIC_ACQUIRE);

    __atomic_store_n(&hv_wfi_wake_interval, standby_interval, __ATOMIC_RELEASE);
    if (!hv_soc_caps_get()->slow_primary_tick && cur_tick < standby_interval) {
        hv_standby_saved_tick_interval = cur_tick;
        hv_standby_tick_lowered = true;
        __atomic_store_n(&hv_tick_interval, standby_interval, __ATOMIC_RELEASE);
    }
}

static void hv_standby_apply_exit_locked(u64 active_interval)
{
    __atomic_store_n(&hv_wfi_wake_interval, active_interval, __ATOMIC_RELEASE);
    if (hv_standby_tick_lowered) {
        __atomic_store_n(&hv_tick_interval, hv_standby_saved_tick_interval, __ATOMIC_RELEASE);
        hv_standby_tick_lowered = false;
    }
}

/*
 * The slow pacing has two users: the guest's epoch (below) and a display-off sleep state
 * (hv_sleep.c), which is no epoch: it neither shows in HV_STANDBY_CTL_QUERY nor lets the SoC sleep.
 */
void hv_standby_pacing_enter(u32 client)
{
    u64 cntfrq = mrs(CNTFRQ_EL0);

    spin_lock(&hv_standby_lock);
    u32 prev = hv_standby_clients;
    hv_standby_clients |= client;
    if (!prev && hv_standby_clients)
        hv_standby_apply_enter_locked(cntfrq / HV_STANDBY_WFI_WAKE_RATE);
    spin_unlock(&hv_standby_lock);
}

void hv_standby_pacing_exit(u32 client)
{
    u64 cntfrq = mrs(CNTFRQ_EL0);

    spin_lock(&hv_standby_lock);
    u32 prev = hv_standby_clients;
    hv_standby_clients &= ~client;
    if (prev && !hv_standby_clients)
        hv_standby_apply_exit_locked(cntfrq / HV_WFI_WAKE_RATE);
    spin_unlock(&hv_standby_lock);
}

static void hv_standby_enter(void)
{
    if (__atomic_exchange_n(&hv_standby_active, 1, __ATOMIC_ACQ_REL) != 0)
        return;
    __atomic_add_fetch(&hv_standby_entries, 1, __ATOMIC_RELAXED);
    hv_standby_pacing_enter(HV_STANDBY_CLIENT_STBY);
    printf("HV: standby epoch entered (guest WFI wake %u Hz)\n", HV_STANDBY_WFI_WAKE_RATE);
}

static void hv_standby_leave(void)
{
    if (__atomic_exchange_n(&hv_standby_active, 0, __ATOMIC_ACQ_REL) == 0)
        return;
    hv_standby_pacing_exit(HV_STANDBY_CLIENT_STBY);
    printf("HV: standby epoch left\n");
    hv_soc_sleep_epoch_end();
    hv_s2r_epoch_end();
    __atomic_store_n(&hv_standby_left_at, hv_s2r_soc_generation() & HV_S2R_SOC_GEN_COUNT,
                     __ATOMIC_RELEASE);
}

/* HV_STANDBY_CTL_*: see hv.h.  Reached from hv_handle_aura_call() on the unlocked fast path. */
u64 hv_standby_ctl(u64 op)
{
    if (op == HV_STANDBY_CTL_QUERY)
        return (u64)__atomic_load_n(&hv_standby_active, __ATOMIC_ACQUIRE) |
               ((u64)__atomic_load_n(&hv_standby_entries, __ATOMIC_RELAXED) << 32);
    if (op == HV_STANDBY_CTL_ENTER) {
        if (!hv_standby_wake_supported() || hv_s2r_test_armed())
            return 0;
        hv_standby_enter();
        return 1;
    }
    if (op == HV_STANDBY_CTL_SOC_ALLOW)
        return __atomic_load_n(&hv_standby_active, __ATOMIC_ACQUIRE) ? hv_s2r_soc_allow(1) : 0;
    if (op == HV_STANDBY_CTL_SOC_REVOKE)
        return hv_s2r_soc_allow(0);
    if (op == HV_STANDBY_CTL_SOC_GENERATION)
        return hv_s2r_soc_generation();
    if (op == HV_STANDBY_CTL_SOC_DETAIL)
        return hv_s2r_soc_detail();
    if (op == HV_STANDBY_CTL_SOC_WAKE_RECORD)
        return hv_s2r_soc_wake_record();
    if (op == HV_STANDBY_CTL_EXIT) {
        /* First: no sleep of the SoC once the guest started to wake its devices. */
        hv_s2r_soc_allow(0);
        /* And the MTP's AP on, if the guest idled it and never took it back (hv_s2r_mtp.h, 3). */
        hv_windows_mtp_ap_power(HV_S2R_MTP_WANT_ON);
        /* Never refused, so the full rate always comes back. */
        if (!hv_s2r_test_armed())
            hv_standby_leave();
        /* 1, or with winsleep=2 and up the last finished epoch (hv_s2r.h, failure mode 8). */
        return hv_s2r_exit_word();
    }
    return 0;
}

void hv_arm_display_poll(void)
{
    if (smp_id() != boot_cpu_idx)
        return;
    u32 disp_hz = hv_csm_display_poll_hz();
    if (!disp_hz)
        return;
    u64 want = mrs(CNTFRQ_EL0) / disp_hz;
    if (!want)
        want = 1;

    if (hv_host_timer_uses_cnthp()) {
        int primary = hv_pinned_cpu == -1 ? boot_cpu_idx : hv_pinned_cpu;
        u64 interval = (smp_id() == primary) ? __atomic_load_n(&hv_tick_interval, __ATOMIC_ACQUIRE)
                                             : hv_secondary_tick_interval;
        u64 now = hv_host_counter();
        struct hv_tick_deadline *state = &hv_periodic_deadlines[smp_id()];
        hv_tick_deadline_init(state, now, interval);
        u64 ctl = hv_host_timer_read_ctl();
        s64 rem = (s64)(s32)mrs(SYS_CNTHP_TVAL_EL2);
        bool armed = (ctl & CNTx_CTL_ENABLE) && !(ctl & CNTx_CTL_IMASK);
        if (armed && rem <= 0)
            return;
        u64 delay = hv_tick_deadline_delay(state, now, want);
        if (!armed || (u64)rem > delay) {
            hv_host_timer_write_tval(delay);
            hv_host_timer_write_ctl(CNTx_CTL_ENABLE);
        }
    } else {
        u64 now = hv_host_counter();
        u64 primary_interval = __atomic_load_n(&hv_tick_interval, __ATOMIC_ACQUIRE);
        u64 ctl = mrs(CNTP_CTL_EL0);
        s64 rem = (s64)(s32)mrs(CNTP_TVAL_EL0);
        bool armed = (ctl & CNTx_CTL_ENABLE) && !(ctl & CNTx_CTL_IMASK);

        /* Never push an already-due timer forward. */
        if (armed && rem <= 0)
            return;

        /* Capture the pending full housekeeping deadline before shortening CNTP. */
        if (!hv_disp_deadline.valid) {
            hv_disp_deadline.next = armed ? (now + (u64)rem) : (now + primary_interval);
            hv_disp_deadline.interval = primary_interval;
            hv_disp_deadline.valid = true;
        }

        /* Never push an already-due housekeeping tick forward. */
        if (hv_tick_deadline_due(&hv_disp_deadline, now)) {
            if (!armed || rem > 1) {
                hv_host_timer_write_tval(1);
                hv_host_timer_write_ctl(CNTx_CTL_ENABLE);
            }
            return;
        }

        u64 delay = hv_tick_deadline_delay(&hv_disp_deadline, now, want);
        /* Only shorten CNTP when the display poll deadline is strictly earlier. */
        if (!armed || (u64)rem > delay) {
            hv_host_timer_write_tval(delay);
            hv_host_timer_write_ctl(CNTx_CTL_ENABLE);
        }
    }
}

bool hv_display_tick_fast_only(void)
{
    if (hv_host_timer_uses_cnthp()) {
        struct hv_tick_deadline *state = &hv_periodic_deadlines[smp_id()];
        return state->valid && !hv_tick_deadline_due(state, hv_host_counter());
    }
    return hv_disp_deadline.valid && !hv_tick_deadline_due(&hv_disp_deadline, hv_host_counter());
}

void hv_arm_tick(bool secondary)
{
    u64 primary_interval = __atomic_load_n(&hv_tick_interval, __ATOMIC_ACQUIRE);
    u64 interval = secondary ? hv_secondary_tick_interval : primary_interval;
    u32 disp_hz = (smp_id() == boot_cpu_idx) ? hv_csm_display_poll_hz() : 0U;

    if (hv_host_timer_uses_cnthp()) {
        int primary = hv_pinned_cpu == -1 ? boot_cpu_idx : hv_pinned_cpu;
        bool is_secondary = smp_id() != primary;
        interval = is_secondary ? hv_secondary_tick_interval : primary_interval;
        u64 now = hv_host_counter();
        struct hv_tick_deadline *state = &hv_periodic_deadlines[smp_id()];
        hv_tick_deadline_init(state, now, interval);
        if (is_secondary)
            hv_tick_deadline_complete(state, now);
        u64 delay_cap = interval;
        if (!is_secondary && hv_soc_caps_get()->slow_primary_tick && hv_fb_shadow_active()) {
            u64 fb_interval = mrs(CNTFRQ_EL0) / 15;
            if (fb_interval && fb_interval < delay_cap)
                delay_cap = fb_interval;
        }
        if (disp_hz) {
            u64 disp_interval = mrs(CNTFRQ_EL0) / disp_hz;
            if (disp_interval && disp_interval < delay_cap)
                delay_cap = disp_interval;
        }
        hv_host_timer_write_tval(hv_tick_deadline_delay(state, now, delay_cap));
        hv_host_timer_write_ctl(CNTx_CTL_ENABLE);
    } else {
        if (smp_id() == boot_cpu_idx && (disp_hz || hv_disp_deadline.valid)) {
            u64 now = hv_host_counter();
            hv_tick_deadline_init(&hv_disp_deadline, now, interval);
            u64 limit = interval;
            if (disp_hz) {
                u64 disp_interval = mrs(CNTFRQ_EL0) / disp_hz;
                if (disp_interval && disp_interval < limit)
                    limit = disp_interval;
            }
            interval = hv_tick_deadline_delay(&hv_disp_deadline, now, limit);
        }
        hv_host_timer_write_tval(interval);
        hv_host_timer_write_ctl(CNTx_CTL_ENABLE);
    }
}

bool hv_mask_pending_tick(void)
{
    u64 ctl = hv_host_timer_read_ctl();

    if (ctl != (CNTx_CTL_ISTATUS | CNTx_CTL_ENABLE))
        return false;

    ctl = CNTx_CTL_ISTATUS | CNTx_CTL_IMASK | CNTx_CTL_ENABLE;
    hv_host_timer_write_ctl(ctl);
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

static void hv_tick_host_io(struct exc_info *ctx)
{
    if (hv_standalone_mu_active())
        return;
    usb_proxy_ctl_service(uartproxy_iodev);
    iodev_handle_events(uartproxy_iodev);
    if (iodev_can_read(uartproxy_iodev)) {
        printf("HV: User interrupt\n");
        iodev_console_flush();
        if (hv_pinned_cpu == -1 || hv_pinned_cpu == smp_id())
            hv_exc_proxy(ctx, START_HV, HV_USER_INTERRUPT, NULL);
    }
    /* Preserve the existing Mu/Windows readiness condition on every I/O service. */
    if (!hv_host_timer_uses_cnthp() || hv_native_aic_mu_timer_active() ||
        hv_native_aic_windows_active())
        hv_vuart_poll();
}

void hv_tick(struct exc_info *ctx)
{
    struct hv_tick_deadline *state = &hv_periodic_deadlines[smp_id()];
    if (hv_host_timer_uses_cnthp()) {
        u64 now = hv_host_counter();
        hv_tick_deadline_init(state, now, hv_tick_interval);
        if (!hv_tick_deadline_due(state, now)) {
            /* A short WFI/FB expiry still refreshes the shadow and services host I/O,
             * not the full 1 Hz scan/report housekeeping path. */
            if (hv_soc_caps_get()->slow_primary_tick && hv_fb_shadow_active())
                hv_fb_convert_tick();
            hv_windows_serial_flush();
            hv_tick_host_io(ctx);
            return;
        }
    }
    hv_wdt_pet();
    hv_windows_trial_tick(ctx);
    if (smp_id() != hv_tick_cpu_last) {
        printf("HV: host tick now on CPU %d (requested %d, boot CPU %d)\n", smp_id(),
               hv_tick_cpu_req, boot_cpu_idx);
        hv_tick_cpu_last = smp_id();
    }
    hv_windows_serial_flush();
    hv_tick_stage(HV_EXIT_STAGE_FB);
    /*
     * A floor, not the main path: this runs with the big hypervisor lock held,
     * so it converts only a paced band. Idle cores parking in WFI do the bulk
     * of the work, unlocked. See hv_fb_convert_tick().
     */
    hv_fb_convert_tick();
    hv_tick_stage(HV_EXIT_STAGE_REPORT);
    /* Same budget rationale as the slice above: bounded work on an exit that
     * was happening anyway. One tile row is 40 tiles of 64x64 on this panel. */
    /* In a standby epoch once in ten ticks: the lines keep the lock, and the log is a ring. */
    static u32 standby_ticks;
    bool report =
        !__atomic_load_n(&hv_standby_active, __ATOMIC_RELAXED) || ++standby_ticks % 10 == 0;

    if (report)
        hv_fb_report();
    /*
     * The host tick is the only place EL2 regains control from a guest that
     * has wedged itself, so it is where an absent-system-register hang has to
     * be unwedged.  Costs one guest-PC read per tick when nothing is stuck.
     */
    hv_tick_stage(HV_EXIT_STAGE_TRACK);
    hv_track_t8142_undef_vector(ctx);
    /*
     * A redirect can be invalidated without VBAR_EL1 ever changing -- a guest
     * that rebuilds its page tables can leave the vector VA resolving to a
     * different physical page than the one we patched -- and tracking keyed on
     * VBAR alone cannot see that.  Re-assert the redirects here, where the cost
     * is per tick rather than per trap.
     */
    hv_tick_stage(HV_EXIT_STAGE_VERIFY);
    hv_verify_t8142_undef_vectors();
    hv_tick_stage(HV_EXIT_STAGE_MODULES);
    hv_scan_t8142_guest_modules();
    hv_tick_stage(HV_EXIT_STAGE_PROCESS);
    hv_report_t8142_process(ctx);
    if (report) {
        hv_report_t8142_gic_activity();
        hv_report_t8142_el2_acct();
    }
    hv_nv2_report();
    /* Bounded, non-allocating mailbox fallback for a guest that never idles.
     * The primary servicer runs in the unlocked WFI path. */
    hv_tick_stage(HV_EXIT_STAGE_MTP);
    hv_windows_mtp_poll();
    hv_windows_mtp_report();
    hv_tick_stage(HV_EXIT_STAGE_BUGCHECK);
    hv_check_t8142_bugcheck();
    hv_dump_t8142_bugcheck_stack(ctx);
    hv_tick_stage(HV_EXIT_STAGE_RECOVER);
    hv_recover_t8142_sysreg_undef(ctx);
    hv_tick_stage(HV_EXIT_STAGE_IO);
    hv_tick_host_io(ctx);
    hv_tick_stage(HV_EXIT_STAGE_DONE);
    if (hv_host_timer_uses_cnthp())
        hv_tick_deadline_complete(state, hv_host_counter());
    else if (smp_id() == boot_cpu_idx)
        hv_disp_deadline.valid = false;
}
