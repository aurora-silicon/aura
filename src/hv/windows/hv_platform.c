/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "hv_platform.h"
#include "soc.h"
#include "utils.h"

/*
 * Board-specific entries precede chip-wide (board_id == 0) defaults.
 * Any unlisted Apple Silicon SoC falls back to hv_soc_caps_default.
 */
static const struct hv_soc_caps hv_soc_caps_table[] = {
    {
        /* J813 (Mac17,3 / T8142 M5) */
        .chip_id = T8142,
        .board_id = 0x24,
        .guest_owns_ans = true,
        .name = "T8142",
        .uses_cnthp_el2 = true,
        .ecv_broken = true,
        .trap_el1_cntpct = true,
        .trap_el1_cntp_timer = true,
        .disable_counter_redirect = true,
        .slow_primary_tick = true,
        .defer_secondary_tick = true,
        .absent_pmuv3 = true,
        .soft_gic_cpuif = true,
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_t8142_ecpu_cfg = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .supports_soc_sleep_query = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* J815 (Mac17,4 / T8142 M5, 15-inch MacBook Air) */
        .chip_id = T8142,
        .board_id = 0x26,
        .guest_owns_ans = true,
        .name = "T8142",
        .uses_cnthp_el2 = true,
        .ecv_broken = true,
        .trap_el1_cntpct = true,
        .trap_el1_cntp_timer = true,
        .disable_counter_redirect = true,
        .slow_primary_tick = true,
        .defer_secondary_tick = true,
        .absent_pmuv3 = true,
        .soft_gic_cpuif = true,
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_t8142_ecpu_cfg = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .supports_soc_sleep_query = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * Generic T8142 fallback; mtp_boards[] decides which of them (J704) get the MTP handoff.
         *
         * This mode does not isolate macOS, on any T8142 board: proxyclient maps all of /arm-io
         * into the guest, the internal NVMe (ANS) and the DARTs included.  The guest can read and
         * write the whole disk, the macOS container too, and DMA wherever a DART it programs
         * lets it.  flush_and_reboot() shuts down aura's own NVMe session only, not the
         * controller the guest drives.
         */
        .chip_id = T8142,
        .board_id = 0,
        .guest_owns_ans = true,
        .name = "T8142",
        .uses_cnthp_el2 = true,
        .ecv_broken = true,
        .trap_el1_cntpct = true,
        .trap_el1_cntp_timer = true,
        .disable_counter_redirect = true,
        .slow_primary_tick = true,
        .defer_secondary_tick = true,
        .absent_pmuv3 = true,
        .soft_gic_cpuif = true,
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_t8142_ecpu_cfg = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .supports_soc_sleep_query = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* J516c (Mac15,9 / T6031 M3 Max) */
        .chip_id = T6031,
        .board_id = 0x46,
        .name = "T6031",
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_t6031_boot_dvfs = true,
        .supports_mtp_handoff = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .init_t6031_dapf = true,
        .alias_port2_axi2af = true,
        .preferred_tick_cpu = 3,
    },
    {
        /* Generic T6031 fallback (J514c 14" M3 Max 16c) */
        .chip_id = T6031,
        .board_id = 0,
        .name = "T6031",
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_t6031_boot_dvfs = true,
        .supports_mtp_handoff = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .init_t6031_dapf = true,
        .alias_port2_axi2af = true,
        .preferred_tick_cpu = 3,
    },
    {
        /* T6034 (M3 Max 14-core variant: J514m 14" / J516m 16") */
        .chip_id = T6034,
        .board_id = 0,
        .name = "T6034",
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_t6031_boot_dvfs = true,
        .supports_mtp_handoff = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .init_t6031_dapf = true,
        .alias_port2_axi2af = true,
        .preferred_tick_cpu = 3,
    },
    {
        /*
         * J514s (Mac15,6 / T6030 M3 Pro 14"). Not an isolating mode: every /arm-io device is
         * the guest's, ANS and every DART included (proxyclient maps them as HW), so the guest
         * can read and write the whole internal disk, macOS's container included, and DMA
         * anywhere its DARTs reach. The reset path shuts its NVMe controller down
         * (guest_owns_ans) so a reset never drops writes it was told were committed.
         */
        .chip_id = T6030,
        .board_id = 0x04,
        .name = "T6030",
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = true,
        .supports_t6031_boot_dvfs = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .restore_proxy_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .init_t6031_dapf = true,
        .alias_port2_axi2af = true,
        .preferred_tick_cpu = 3,
    },
    {
        /* Generic T6030 fallback (J516s 16" M3 Pro) */
        .chip_id = T6030,
        .board_id = 0,
        .name = "T6030",
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = true,
        .supports_t6031_boot_dvfs = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .restore_proxy_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .init_t6031_dapf = true,
        .alias_port2_axi2af = true,
        .preferred_tick_cpu = 3,
    },
    {
        .chip_id = T6032,
        .board_id = 0,
        .name = "T6032",
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .log_tso_boot_sysregs = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * J613 (Mac15,12 / T8122 M3 MacBook Air 13"). Not an isolating mode, as J514s: the
         * guest reaches the whole internal disk, so the reset path shuts its NVMe controller
         * down (guest_owns_ans). Nested EL2, the sysreg fastpath and the DAPF setup stay off
         * until each has run on the machine.
         */
        .chip_id = T8122,
        .board_id = 0x30,
        .name = "T8122",
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_mtp_handoff = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .hide_notch = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * Generic T8122 (M3) fallback (J615 15" Air, J504 14" MBP, J433/J434 iMac).
         * hide_notch is safe for non-notched iMacs because hv_fb_hidden_rows() also
         * requires /product/partially-occluded-display in the live ADT.
         */
        .chip_id = T8122,
        .board_id = 0,
        .name = "T8122",
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_mtp_handoff = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .hide_notch = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* J804 (T8152) */
        .chip_id = T8152,
        .board_id = 0x22,
        .name = "T8152",
        .ecv_broken = true,
        .trap_el1_cntp_timer = true,
        .quiesce_guest_vtimer = true,
        .absent_pmuv3 = true,
        .soft_gic_cpuif = true,
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .force_arch_actlr_el12 = true,
        .require_wfi_wfe_trap = true,
        .allows_no_fast_ipi = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = true,
        .release_non_proxy_usb = true,
        .supports_t8152_vdevs = true,
        .supports_j804_board_vdevs = true,
        .arm_hv_fatal = true,
        .needs_t8152_preflight = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* Generic T8152 fallback */
        .chip_id = T8152,
        .board_id = 0,
        .name = "T8152",
        .ecv_broken = true,
        .trap_el1_cntp_timer = true,
        .quiesce_guest_vtimer = true,
        .absent_pmuv3 = true,
        .soft_gic_cpuif = true,
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .force_arch_actlr_el12 = true,
        .require_wfi_wfe_trap = true,
        .allows_no_fast_ipi = true,
        .supports_nv2 = true,
        .supports_t8152_vdevs = true,
        .arm_hv_fatal = true,
        .needs_t8152_preflight = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* J316s (MacBookPro18,1 / T6000 M1 Pro, board-id 0x0a). */
        .chip_id = T6000,
        .board_id = 0x0a,
        .name = "T6000",
        .lower_tick_when_fb_paused = true,
        .trap_el1_cntp_timer = true,
        .smc_trap_chicken = true,
        .poll_timer_rearm = true,
        .t6000_boot_pstate = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .standalone_board_prep = true,
        .map_el2_adt_alias = true,
        .adt_36bit_va = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* Generic T6000 (M1 Pro, 36-bit VA). */
        .chip_id = T6000,
        .board_id = 0,
        .name = "T6000",
        .lower_tick_when_fb_paused = true,
        .trap_el1_cntp_timer = true,
        .smc_trap_chicken = true,
        .poll_timer_rearm = true,
        .t6000_boot_pstate = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .standalone_board_prep = true,
        .map_el2_adt_alias = true,
        .adt_36bit_va = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * T6001 (M1 Max). Same Firestorm/Icestorm cores and caps as generic
         * T6000, except adt_36bit_va: tested with the ADT at the 42-bit alias.
         */
        .chip_id = T6001,
        .board_id = 0,
        .name = "T6001",
        .lower_tick_when_fb_paused = true,
        .trap_el1_cntp_timer = true,
        .smc_trap_chicken = true,
        .poll_timer_rearm = true,
        .t6000_boot_pstate = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .standalone_board_prep = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* J313 (MacBookAir10,1 / T8103 M1, board-id 0x26, 36-bit VA) */
        .chip_id = T8103,
        .board_id = 0x26,
        .name = "T8103",
        .lower_tick_when_fb_paused = true,
        .trap_el1_cntp_timer = true,
        .quiesce_guest_vtimer = true,
        .supports_nv2 = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .adt_36bit_va = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* T8103 (M1, 36-bit VA) */
        .chip_id = T8103,
        .board_id = 0,
        .name = "T8103",
        .lower_tick_when_fb_paused = true,
        .trap_el1_cntp_timer = true,
        .quiesce_guest_vtimer = true,
        .supports_nv2 = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .adt_36bit_va = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* T8112 (M2, 36-bit VA) */
        .chip_id = T8112,
        .board_id = 0,
        .name = "T8112",
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .adt_36bit_va = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* T6020 (M2 Pro) */
        .chip_id = T6020,
        .board_id = 0,
        .name = "T6020",
        .lower_tick_when_fb_paused = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* T6021 (M2 Max) */
        .chip_id = T6021,
        .board_id = 0,
        .name = "T6021",
        .lower_tick_when_fb_paused = true,
        .supports_deep_wfi_cap = true,
        .supports_standby_wake = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * J713 (Mac16,12 / T8132 M4 MacBook Air 13", board-id 0x2c).
         * Starts with architectural CNTP_EL0/PMUv3/ECV/GIC-CPUIF defaults (like M3);
         * any M5-style timer/PMU/ECV/soft-GIC caps are deferred to first live boot.
         * supports_deep_wfi_cap stays false on M4+ because CYC_OVRD is locked
         * (apple_sysregs_unlocked == false; M4-M5 use EL2 WFI + AURASLP).
         */
        .chip_id = T8132,
        .board_id = 0x2c,
        .name = "T8132",
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* J773g (Mac16,10 / T8132 M4 Mac mini, board-id 0x2a, desktop: no internal MTP) */
        .chip_id = T8132,
        .board_id = 0x2a,
        .name = "T8132",
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = false,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * Generic T8132 (M4) fallback; mtp_boards[] selects supported laptop boards
         * (J713, J715, J604). Timer/PMU/ECV/soft-GIC workarounds deferred to live boot.
         */
        .chip_id = T8132,
        .board_id = 0,
        .name = "T8132",
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * J616s (Mac16,7 / T6040 M4 Pro MacBook Pro 16", board-id 0x06).
         * Starts with architectural CNTP_EL0/PMUv3/ECV/GIC-CPUIF defaults (like M3);
         * any M5-style timer/PMU/ECV/soft-GIC caps are deferred to first live boot.
         */
        .chip_id = T6040,
        .board_id = 0x06,
        .name = "T6040",
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * Generic T6040 (M4 Pro) fallback; mtp_boards[] selects supported laptop boards
         * (J614s, J616s). Timer/PMU/ECV/soft-GIC workarounds deferred to live boot.
         */
        .chip_id = T6040,
        .board_id = 0,
        .name = "T6040",
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * J616c (Mac16,5 / T6041 M4 Max MacBook Pro 16", board-id 0x06).
         * Starts with architectural CNTP_EL0/PMUv3/ECV/GIC-CPUIF defaults (like M3);
         * any M5-style timer/PMU/ECV/soft-GIC caps are deferred to first live boot.
         */
        .chip_id = T6041,
        .board_id = 0x06,
        .name = "T6041",
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /*
         * Generic T6041 (M4 Max) fallback; mtp_boards[] selects supported laptop boards
         * (J614c, J616c). Timer/PMU/ECV/soft-GIC workarounds deferred to live boot.
         */
        .chip_id = T6041,
        .board_id = 0,
        .name = "T6041",
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .guest_owns_ans = true,
        .lower_tick_when_fb_paused = true,
        .supports_nv2 = true,
        .supports_cpufreq_hvc = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .supports_sysreg_fastpath = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* T8140 (A18 Pro) */
        .chip_id = T8140,
        .board_id = 0,
        .name = "T8140",
        .supports_standby_wake = true,
        .log_tso_boot_sysregs = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* J714s (Mac17,9 / T6050 M5 Pro 14") */
        .chip_id = T6050,
        .board_id = 0x08,
        .name = "T6050",
        .uses_cnthp_el2 = true,
        .ecv_broken = true,
        .trap_el1_cntpct = true,
        .trap_el1_cntp_timer = true,
        .disable_counter_redirect = true,
        .slow_primary_tick = true,
        .defer_secondary_tick = true,
        .absent_pmuv3 = true,
        .soft_gic_cpuif = true,
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .supports_nv2 = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
    {
        /* Generic T6050 (M5 Pro / Max) fallback; mtp_boards[] selects supported boards. */
        .chip_id = T6050,
        .board_id = 0,
        .name = "T6050",
        .uses_cnthp_el2 = true,
        .ecv_broken = true,
        .trap_el1_cntpct = true,
        .trap_el1_cntp_timer = true,
        .disable_counter_redirect = true,
        .slow_primary_tick = true,
        .defer_secondary_tick = true,
        .absent_pmuv3 = true,
        .soft_gic_cpuif = true,
        .gic_timer_p_ppi = 17,
        .gic_timer_v_ppi = 18,
        .supports_nv2 = true,
        .supports_mtp_handoff = true,
        .supports_standby_wake = true,
        .log_tso_boot_sysregs = true,
        .release_non_proxy_usb = true,
        .restore_hpm_irqs = true,
        .map_el2_adt_alias = true,
        .preferred_tick_cpu = -1,
    },
};

static const struct hv_soc_caps hv_soc_caps_default = {
    .chip_id = 0,
    .board_id = 0,
    .name = "generic",
    .restore_hpm_irqs = true,
    .map_el2_adt_alias = true,
    .preferred_tick_cpu = -1,
};

const struct hv_soc_caps *hv_soc_caps_lookup(u32 soc_chip_id, u32 soc_board_id)
{
    const struct hv_soc_caps *chip_fallback = NULL;

    for (size_t i = 0; i < ARRAY_SIZE(hv_soc_caps_table); i++) {
        const struct hv_soc_caps *c = &hv_soc_caps_table[i];
        if (c->chip_id != soc_chip_id)
            continue;
        if (c->board_id && c->board_id == soc_board_id)
            return c;
        if (!c->board_id && !chip_fallback)
            chip_fallback = c;
    }

    return chip_fallback ? chip_fallback : &hv_soc_caps_default;
}

const struct hv_soc_caps *hv_soc_caps_get(void)
{
    return hv_soc_caps_lookup(chip_id, board_id);
}
