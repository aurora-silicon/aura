/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef HV_WINDOWS_PLATFORM_H
#define HV_WINDOWS_PLATFORM_H

#include "cpu_regs.h"
#include "types.h"
#include "utils.h"
#include "windows_regs.h"

#ifndef SYS_CNTHP_CVAL_EL2
#define SYS_CNTHP_CVAL_EL2 sys_reg(3, 4, 14, 2, 2)
#endif

/*
 * Declarative Windows HV capability table per Apple Silicon SoC/board.
 *
 * Keeps chip_id / board_id policy out of hv.c, hv_nv2.c, hv_psci.c, and
 * hv_exc.c: callers query semantic capabilities from hv_soc_caps_get()
 * instead of scattering ad-hoc SoC branches.
 */
struct hv_soc_caps {
    u32 chip_id;
    u32 board_id; /* 0 = chip default (matches any board not matched more specifically) */
    const char *name;

    /* Host-tick timer & counter policy */
    bool uses_cnthp_el2;            /* Host tick uses CNTHP_EL2 instead of CNTP_EL0 */
    bool ecv_broken;                /* Force direct-counter fallback even if ECV advertised */
    bool trap_el1_cntpct;           /* Clear EL1PCTEN in CNTHCTL_EL2 (reflect CNTPCT_EL0) */
    bool trap_el1_cntp_timer;       /* Clear EL1PTEN in CNTHCTL_EL2 (reflect CNTP_*_EL0) */
    bool disable_counter_redirect;  /* Disable AGTCNTRDIR for raw Mu guest */
    bool slow_primary_tick;         /* Lower primary tick to HV_SLOW_TICK_RATE */
    bool defer_secondary_tick;      /* Defer secondary EL2 host tick during Mu bring-up */
    bool lower_tick_when_fb_paused; /* Lower primary tick to HV_WINDOWS_IDLE_TICK_RATE on DCP */
    bool quiesce_guest_vtimer;      /* Clear CNTV_CTL_EL02 / CNTV_CVAL_EL02 = ~0 on entry */

    /* CPU & interrupt architecture */
    bool absent_pmuv3;              /* Architectural PMUv3 absent/UNDEF at EL1 */
    bool soft_gic_cpuif;            /* Uses trapped software GIC CPU interface */
    bool soft_gic_trapall;          /* Always uses trap-all ICH_HCR_EL2 software GIC CPUIF */
    bool smc_trap_chicken;          /* HCR_EL2.TSC is inert: trap SMC via HID1/EHID20 */
    bool poll_timer_rearm;          /* No ECV: detect guest timer rearm by a changed CVAL */
    u32 gic_timer_p_ppi;            /* GTDT Non-Secure EL1 physical timer PPI (0 -> 30) */
    u32 gic_timer_v_ppi;            /* GTDT EL1 virtual timer PPI (0 -> 27) */
    bool force_arch_actlr_el12;     /* Must use architectural ACTLR_EL12 (never IMPDEF alias) */
    bool require_wfi_trap;          /* Require HCR_EL2.TWI + HCR_PTW and clear HCR_FWB */
    bool require_wfe_trap;          /* Require HCR_EL2.TWE (only if sleeping WFE is unsafe) */
    bool wfi_wipes_state;           /* Hardware WFI wipes GPR/SIMD state (never run raw WFI) */
    bool allows_no_fast_ipi;        /* May run without hardware Fast IPI (polling fallback) */
    bool supports_nv2;              /* Supports nested EL2 / NV2 */
    bool supports_cpufreq_hvc;      /* Supports Windows CPUFreq HVC/boot profile */
    bool standalone_cpufreq_init;   /* Standalone Mu boot enables HV_WINDOWS_CPUFREQ */
    bool standalone_cpufreq_marker; /* Standalone Mu sets /chosen/aura,windows-cpufreq-v1 */
    bool supports_t6031_boot_dvfs;  /* Applies cpufreq_t6031_windows_boot() */
    bool t6000_boot_pstate;         /* Applies cpufreq_t6000_windows_boot() */
    bool supports_t8142_ecpu_cfg;   /* Supports hv_windows_configure_ecpu() */
    bool supports_mtp_handoff;      /* Supports Windows MTP handoff */
    bool supports_deep_wfi_cap;     /* Advertises HV_AURA_CAP_DEEP_WFI */
    bool supports_standby_wake;     /* Advertises HV_AURA_CAP_STANDBY_WAKE (real timers + Fast IPI) */
    bool supports_soc_sleep_query;  /* Advertises HV_AURA_CAP_SOC_SLEEP_QUERY (AURASTBY op 3) */
    bool supports_sysreg_fastpath;  /* Assembly zero-spill sysreg fastpath in _v_hv_sync */

    /* Platform & peripheral handoff */
    bool log_tso_boot_sysregs;      /* Log AIDR/ACTLR/HACR TSO bits at boot */
    bool release_non_proxy_usb;     /* Park non-proxy DWC3 controllers before guest entry */
    bool guest_owns_ans;            /* The guest drives ANS/NVMe itself: CC.SHN it before reset */
    bool nvme_quiesce_for_guest;    /* Quiesce/prepare ANS (do not power off) for guest WAKE path */
    bool restore_hpm_irqs;          /* Re-enable USB-C HPM IRQs for guest */
    bool restore_proxy_hpm_irqs;    /* Also restore proxy port's HPM IRQs (shared with AppleTypeC) */
    bool hide_notch;                /* Give the guest only the rows below the camera notch */
    bool standalone_board_prep;     /* Standalone boot: power spi3 (if present), wake USB-C HPMs */
    bool standalone_launcher_map;   /* Standalone boot: map /arm-io, RAM-LOW, RAM-HIGH less MCC */
    bool standalone_no_tso;         /* Standalone boot: leave hardware TSO off */
    bool standalone_guest_compat;   /* Standalone boot: set HV_WINDOWS_GUEST_COMPAT */
    bool standalone_mtp;            /* Standalone boot: enable MTP handoff and publish marker */
    bool standalone_n1;             /* Standalone boot: acquire N1 radio handoff */
    bool standalone_unified_display; /* Standalone boot: publish unified GPU+panel marker */
    bool standalone_hide_logstrip; /* Standalone boot: hide AURA HV LOG on normal boot/clean exit */
    bool standalone_nested_el2;    /* Standalone boot: enable HV_WINDOWS_NESTED_EL2 */
    u32 standalone_mu_slot_min_mb; /* Standalone boot: minimum Mu FD slot reservation in MiB */
    bool map_el2_adt_alias;         /* Map EL2 ADT alias for Mu */
    bool adt_36bit_va;              /* Use 36-bit ADT alias VA (T8103/T8112) */
    bool init_t6031_dapf;           /* Program dart-aop and preloaded dart-ave0/1 DAPFs */
    bool alias_port2_axi2af;        /* Alias atc-phy2 axi2af 0xF00000000 -> 0xF00100000 */
    bool vuart_no_physical_uart;    /* vUART never touches physical uart0 or AIC */
    int preferred_tick_cpu;         /* Default host-tick offload CPU, or -1 */
};

const struct hv_soc_caps *hv_soc_caps_lookup(u32 soc_chip_id, u32 soc_board_id);
const struct hv_soc_caps *hv_soc_caps_get(void);

static inline bool hv_host_timer_uses_cnthp(void)
{
    return hv_soc_caps_get()->uses_cnthp_el2;
}

static inline const char *hv_host_timer_name(void)
{
    return hv_host_timer_uses_cnthp() ? "CNTHP_EL2" : "CNTP_EL0";
}

static inline u64 hv_host_timer_read_ctl(void)
{
    return hv_host_timer_uses_cnthp() ? mrs(SYS_CNTHP_CTL_EL2) : mrs(CNTP_CTL_EL0);
}

static inline void hv_host_timer_write_ctl(u64 val)
{
    if (hv_host_timer_uses_cnthp())
        msr(SYS_CNTHP_CTL_EL2, val);
    else
        msr(CNTP_CTL_EL0, val);
}

static inline void hv_host_timer_write_tval(u64 val)
{
    if (hv_host_timer_uses_cnthp())
        msr(SYS_CNTHP_TVAL_EL2, val);
    else
        msr(CNTP_TVAL_EL0, val);
}

static inline u64 hv_host_timer_read_cval(void)
{
    return hv_host_timer_uses_cnthp() ? mrs(SYS_CNTHP_CVAL_EL2) : mrs(CNTP_CVAL_EL0);
}

static inline void hv_host_timer_write_cval(u64 val)
{
    if (hv_host_timer_uses_cnthp())
        msr(SYS_CNTHP_CVAL_EL2, val);
    else
        msr(CNTP_CVAL_EL0, val);
}

static inline u32 hv_gic_timer_p_intid(void)
{
    u32 ppi = hv_soc_caps_get()->gic_timer_p_ppi;
    return ppi ? ppi : 30u;
}

static inline u32 hv_gic_timer_v_intid(void)
{
    u32 ppi = hv_soc_caps_get()->gic_timer_v_ppi;
    return ppi ? ppi : 27u;
}

#endif /* HV_WINDOWS_PLATFORM_H */
