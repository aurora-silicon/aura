/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Unified M1-M6 Apple Silicon SoC deep-sleep, cluster power-gating, MCC/SLC
 * standby control, and AURASLP vendor HVC backend for the Windows hypervisor.
 */

#include "hv_sleep.h"

#ifndef HV_SLEEP_HOST_TEST
#include "cpu_regs.h"
#include "hv.h"
#include "hv_exc_internal.h"
#include "hv_platform.h"
#include "hv_s2r.h"
#include "mcc.h"
#include "memory.h"
#include "soc.h"
#include "utils.h"

extern void _deep_wfi_helper(void);
#endif

#define HV_SLEEP_PWRGATE_EN     BIT(31)
#define HV_SLEEP_DCS_PWR_GATE   BIT(12)
#define HV_SLEEP_PS_AUTO_ENABLE BIT(28)
#define HV_SLEEP_PS_AUTO_STATE  GENMASK(27, 24)
#define HV_SLEEP_PS_MIN_STATE   GENMASK(19, 16)
#define HV_SLEEP_PS_BUSY        BIT(11)
#define HV_SLEEP_PS_DEV_DISABLE BIT(10)
#define HV_SLEEP_PS_FLAGS       GENMASK(9, 8)
#define HV_SLEEP_PS_ACTUAL      GENMASK(7, 4)
#define HV_SLEEP_PS_TARGET      GENMASK(3, 0)
#define HV_SLEEP_PS_TIMEOUT_US  5000U
#define HV_SLEEP_SLC_TIMEOUT_US 100000U

/* T6031 (M3 Max) 3-cluster CPM boot-init registers (Linux sleep-t6031.h / sleep-t6030.h) */
#define T6031_CPM_CLUSTER_COUNT 3U
#define T6031_CPM_WINDOW_SIZE   0xc000ULL
#define T6031_CPM_CNT0          0x8000ULL
#define T6031_CPM_CNT1          0x8008ULL
#define T6031_CPM_CTL           0x8080ULL
#define T6031_CPM_ENA           0x40f8ULL
#define T6031_CPM_B63_0         0x8400ULL
#define T6031_CPM_B63_1         0x8408ULL
#define T6031_CPM_B63_2         0x0270ULL
#define T6031_CPM_B63_3         0x0250ULL
#define T6031_CPM_TABLE         0x4018ULL
#define T6031_CPM_TABLE_STRIDE  0x10ULL
#define T6031_CPM_CFG           0x4180ULL
#define T6031_CPM_CFG_ON        3ULL
#define T6031_CPM_B63           BIT(63)
#define T6031_CPM_CTL_DEFAULT   0xa800000000000000ULL

/* MCC/SLC ways-off register offsets (T8142) */
#define HV_MCC_ALLOC_DISABLE    0x82cULL
#define HV_MCC_CACHE_WAYS       0x2800ULL
#define HV_MCC_CACHE_POWER      0x2804ULL
#define HV_MCC_CACHE_FLUSH      0x2844ULL
#define HV_MCC_CACHE_WAYS_MASK  0x1fU
#define HV_MCC_CACHE_FLUSH_BUSY 1U

/* MCC/SLC retained multicast register offsets (T6031, T6030, T8122, T8132) */
#define HV_MCC_RET_CTRL        0x1c00ULL
#define HV_MCC_RET_STATUS      0x1c04ULL
#define HV_MCC_RET_MCAST_CTRL  0x1c1c00ULL
#define HV_MCC_RET_STATUS_MASK 0x3ff0U

#define HV_SLEEP_SLC_MAX_PLANES 32

static const struct hv_sleep_soc_desc hv_sleep_soc_table[] = {
    {
        .chip_id = T8103,
        .name = "T8103",
        .sleep_arch = HV_SLEEP_ARCH_CYC_OVRD,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x23d2c4000ULL,
        .wdt_pa = 0x23d2b0000ULL,
        .wake_pa = 0x23d004000ULL,
        .ps_pa = 0x23b700000ULL,
        .ps_aon_pa = 0x23d280000ULL,
        .sram_keep_off = 0x0,
        .sram_keep_size = 0x80000,
    },
    {
        .chip_id = T6000,
        .name = "T6000",
        .sleep_arch = HV_SLEEP_ARCH_CYC_OVRD,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x2925c4000ULL,
        .wdt_pa = 0x2922b0000ULL,
        .wake_pa = 0x292004000ULL,
        .ps_pa = 0x28e080000ULL,
        .ps_aon_pa = 0x292280000ULL,
        .sram_keep_off = 0x0,
        .sram_keep_size = 0x100000,
    },
    {
        .chip_id = T6001,
        .name = "T6001",
        .sleep_arch = HV_SLEEP_ARCH_CYC_OVRD,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x2925c4000ULL,
        .wdt_pa = 0x2922b0000ULL,
        .wake_pa = 0x292004000ULL,
        .ps_pa = 0x28e080000ULL,
        .ps_aon_pa = 0x292280000ULL,
        .sram_keep_off = 0x0,
        .sram_keep_size = 0x100000,
    },
    {
        .chip_id = T8112,
        .name = "T8112",
        .sleep_arch = HV_SLEEP_ARCH_CYC_OVRD,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x23d2d4000ULL,
        .wdt_pa = 0x23d2b0000ULL,
        .wake_pa = 0x23d004000ULL,
        .ps_pa = 0x23b700000ULL,
        .ps_aon_pa = 0x23d280000ULL,
        .sram_keep_off = 0x2f000,
        .sram_keep_size = 0x46000,
    },
    {
        .chip_id = T6020,
        .name = "T6020",
        .sleep_arch = HV_SLEEP_ARCH_CYC_OVRD,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x29e5c4000ULL,
        .wdt_pa = 0x29e2c4000ULL,
        .wake_pa = 0x29e004000ULL,
        .ps_pa = 0x28e080000ULL,
        .ps_aon_pa = 0x29e280000ULL,
        .sram_keep_off = 0x58000,
        .sram_keep_size = 0xa4000,
    },
    {
        .chip_id = T6021,
        .name = "T6021",
        .sleep_arch = HV_SLEEP_ARCH_CYC_OVRD,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x29e5c4000ULL,
        .wdt_pa = 0x29e2c4000ULL,
        .wake_pa = 0x29e004000ULL,
        .ps_pa = 0x28e080000ULL,
        .ps_aon_pa = 0x29e280000ULL,
        .sram_keep_off = 0x58000,
        .sram_keep_size = 0xa4000,
    },
    {
        .chip_id = T8122,
        .name = "T8122",
        .sleep_arch = HV_SLEEP_ARCH_CYC_DEEP_EL1,
        .slc_mode = HV_SLC_RETAINED_MCAST,
        .slc_base = 0x220000000ULL,
        .slc_amcc_stride = 0x2000000ULL,
        .slc_plane_stride = 0x40000ULL,
        .slc_amcc_count = 2,
        .slc_planes_per_amcc = 2,
        .slc_status_on = 0x2100,
        .commit_pa = 0x2e42d4000ULL,
        .wdt_pa = 0x2e42b0000ULL,
        .wake_pa = 0x2e4004000ULL,
        .ps_pa = 0x2d0700000ULL,
        .ps_aon_pa = 0x2e4280000ULL,
        .sram_keep_off = 0x36000,
        .sram_keep_size = 0x47000,
    },
    {
        .chip_id = T6030,
        .name = "T6030",
        .sleep_arch = HV_SLEEP_ARCH_CYC_DEEP_EL1,
        .cluster_pwrgate_addrs = {0x350724000ULL, 0x350724060ULL},
        .cluster_pwrgate_count = 2,
        .cpm_pwrgate_addrs = {0x3507240c0ULL, 0x3507240c8ULL},
        .cpm_pwrgate_count = 2,
        .slc_mode = HV_SLC_RETAINED_MCAST,
        .slc_base = 0x220000000ULL,
        .slc_amcc_stride = 0x2000000ULL,
        .slc_plane_stride = 0x40000ULL,
        .slc_amcc_count = 2,
        .slc_planes_per_amcc = 3,
        .slc_status_on = 0x2100,
        .dcs_base = 0x220400000ULL,
        .dcs_amcc_stride = 0x2000000ULL,
        .dcs_ch_stride = 0x200000ULL,
        .dcs_reg_off = 0x18,
        .dcs_amcc_count = 2,
        .dcs_ch_per_amcc = 6,
        /* Exclude DEBUG_GATED (0x0), NUB_SPI0 (0x88), NUB_OCLA (0x90), NUB_FABRIC (0xa0),
         * NUB_SRAM (0xa8), DEBUG_SWITCH (0xb0), and ATC*_USB* (0xb8..0xf0) in live-S0 standby. */
        .s2idle_aon_auto = {0x58, 0x60, 0x68, 0x70, 0x78, 0x98},
        .s2idle_aon_auto_count = 6,
        .commit_pa = 0x3642d4000ULL,
        .wdt_pa = 0x3642b0000ULL,
        .wake_pa = 0x364004000ULL,
        .ps_pa = 0x350700000ULL,
        .ps_aon_pa = 0x364280000ULL,
        .sram_keep_off = 0x3a000,
        .sram_keep_size = 0x66000,
    },
    {
        .chip_id = T6031,
        .name = "T6031",
        .sleep_arch = HV_SLEEP_ARCH_CYC_DEEP_EL1,
        .cluster_pwrgate_addrs = {0x292828000ULL, 0x292828040ULL},
        .cluster_pwrgate_count = 2,
        .cpm_pwrgate_addrs = {0x292828100ULL, 0x292828108ULL, 0x292828110ULL},
        .cpm_pwrgate_count = 3,
        .slc_mode = HV_SLC_RETAINED_MCAST,
        .slc_base = 0x220000000ULL,
        .slc_amcc_stride = 0x2000000ULL,
        .slc_plane_stride = 0x40000ULL,
        .slc_amcc_count = 8,
        .slc_planes_per_amcc = 4,
        .slc_status_on = 0x18c0,
        .dcs_base = 0x220200000ULL,
        .dcs_amcc_stride = 0x2000000ULL,
        .dcs_ch_stride = 0x200000ULL,
        .dcs_reg_off = 0x20,
        .dcs_amcc_count = 8,
        .dcs_ch_per_amcc = 4,
        /* Exclude NUB_AON (0x90), NUB_FABRIC (0x110), NUB_SRAM (0x120), DEBUG_SWITCH (0x130)
         * in live-S0 standby to match T8142 no_ps safety while PMP remains live. */
        .s2idle_aon_auto = {0x58, 0x60, 0x68, 0x70, 0x78, 0x80, 0x98, 0xc8, 0xf0, 0xf8, 0x100,
                            0x108},
        .s2idle_aon_auto_count = 12,
        .commit_pa = 0x2a05c4000ULL,
        .wdt_pa = 0x2a02d4000ULL,
        .wake_pa = 0x2a0004000ULL,
        .ps_pa = 0x292280000ULL,
        .ps1_pa = 0x292800000ULL,
        .ps_aon_pa = 0x2a0280000ULL,
        .sram_keep_off = 0x58000,
        .sram_keep_size = 0xa2000,
    },
    {
        /* Harvested T6031 die (14-core M3 Max: J514m/J516m): 6 active AMCCs / 24 DCS channels
         * (AMCC6-7 and DCS24-31 are fused off per ADT / Linux t6034.dtsi). */
        .chip_id = T6034,
        .name = "T6034",
        .sleep_arch = HV_SLEEP_ARCH_CYC_DEEP_EL1,
        .cluster_pwrgate_addrs = {0x292828000ULL, 0x292828040ULL},
        .cluster_pwrgate_count = 2,
        .cpm_pwrgate_addrs = {0x292828100ULL, 0x292828108ULL, 0x292828110ULL},
        .cpm_pwrgate_count = 3,
        .slc_mode = HV_SLC_RETAINED_MCAST,
        .slc_base = 0x220000000ULL,
        .slc_amcc_stride = 0x2000000ULL,
        .slc_plane_stride = 0x40000ULL,
        .slc_amcc_count = 6,
        .slc_planes_per_amcc = 4,
        .slc_status_on = 0x18c0,
        .dcs_base = 0x220200000ULL,
        .dcs_amcc_stride = 0x2000000ULL,
        .dcs_ch_stride = 0x200000ULL,
        .dcs_reg_off = 0x20,
        .dcs_amcc_count = 6,
        .dcs_ch_per_amcc = 4,
        .s2idle_aon_auto = {0x58, 0x60, 0x68, 0x70, 0x78, 0x80, 0x98, 0xc8, 0xf0, 0xf8, 0x100,
                            0x108},
        .s2idle_aon_auto_count = 12,
        .commit_pa = 0x2a05c4000ULL,
        .wdt_pa = 0x2a02d4000ULL,
        .wake_pa = 0x2a0004000ULL,
        .ps_pa = 0x292280000ULL,
        .ps1_pa = 0x292800000ULL,
        .ps_aon_pa = 0x2a0280000ULL,
        .sram_keep_off = 0x58000,
        .sram_keep_size = 0xa2000,
    },
    {
        .chip_id = T8132,
        .name = "T8132",
        .sleep_arch = HV_SLEEP_ARCH_DEEP_EL2,
        .cluster_pwrgate_addrs = {0x380724000ULL, 0x380724060ULL},
        .cluster_pwrgate_count = 2,
        .cpm_pwrgate_addrs = {0x3807240a0ULL, 0x3807240a8ULL},
        .cpm_pwrgate_count = 2,
        .slc_mode = HV_SLC_RETAINED_MCAST,
        .slc_base = 0x220000000ULL,
        .slc_amcc_stride = 0x2000000ULL,
        .slc_plane_stride = 0x40000ULL,
        .slc_amcc_count = 2,
        .slc_planes_per_amcc = 2,
        .slc_status_on = 0x2100,
        .s2idle_aon_auto = {0x0, 0x58, 0x60, 0x68, 0x70, 0xa0, 0xa8},
        .s2idle_aon_auto_count = 7,
        .commit_pa = 0x3882d4000ULL,
        .wdt_pa = 0x3882b0000ULL,
        .wake_pa = 0x388004000ULL,
        .ps_pa = 0x380700000ULL,
        .ps_aon_pa = 0x388280000ULL,
        .sram_keep_off = 0x3c000,
        .sram_keep_size = 0x68000,
    },
    {
        /* Cluster power-gate slots match T6041 (src/kboot.c: T6040/T6041 0x50282c040). */
        .chip_id = T6040,
        .name = "T6040",
        .sleep_arch = HV_SLEEP_ARCH_DEEP_EL2,
        .cluster_pwrgate_addrs = {0x50282c000ULL, 0x50282c040ULL},
        .cluster_pwrgate_count = 2,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x508904000ULL,
        .wdt_pa = 0x50836c000ULL,
        .wake_pa = 0x508004000ULL,
        .ps_pa = 0x502800000ULL,
        .ps_aon_pa = 0x508304000ULL,
        .sram_keep_off = 0x61000,
        .sram_keep_size = 0x7d000,
    },
    {
        .chip_id = T6041,
        .name = "T6041",
        .sleep_arch = HV_SLEEP_ARCH_DEEP_EL2,
        .cluster_pwrgate_addrs = {0x50282c000ULL, 0x50282c040ULL},
        .cluster_pwrgate_count = 2,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x508904000ULL,
        .wdt_pa = 0x50836c000ULL,
        .wake_pa = 0x508004000ULL,
        .ps_pa = 0x502280000ULL,
        .ps_aon_pa = 0x508304000ULL,
        .sram_keep_off = 0x61000,
        .sram_keep_size = 0x7d000,
    },
    {
        /* CPM power gates from Linux t8140_sleep_soc (pwrgate 0x300724000 + 0x60/0x68). */
        .chip_id = T8140,
        .name = "T8140",
        .sleep_arch = HV_SLEEP_ARCH_DEEP_EL2,
        .cluster_pwrgate_addrs = {0x300724000ULL, 0x300724040ULL},
        .cluster_pwrgate_count = 2,
        .cpm_pwrgate_addrs = {0x300724060ULL, 0x300724068ULL},
        .cpm_pwrgate_count = 2,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x3082d4000ULL,
        .wdt_pa = 0x3082b0000ULL,
        .wake_pa = 0x308004000ULL,
        .ps_pa = 0x300700000ULL,
        .ps_aon_pa = 0x308280000ULL,
        .sram_keep_off = 0x3c000,
        .sram_keep_size = 0x5c000,
    },
    {
        .chip_id = T8142,
        .name = "T8142",
        .sleep_arch = HV_SLEEP_ARCH_M5_C1_6_EL2,
        .cluster_pwrgate_addrs = {0x380724000ULL, 0x380724060ULL},
        .cluster_pwrgate_count = 2,
        .cpm_pwrgate_addrs = {0x3807240a0ULL, 0x3807240a8ULL},
        .cpm_pwrgate_count = 2,
        .slc_mode = HV_SLC_WAYS_OFF,
        .slc_base = 0x220000000ULL,
        .slc_amcc_stride = 0,
        .slc_plane_stride = 0x40000ULL,
        .slc_amcc_count = 1,
        .slc_planes_per_amcc = 4,
        .slc_status_on = 0,
        .dcs_base = 0x221000000ULL,
        .dcs_amcc_stride = 0,
        .dcs_ch_stride = 0x200000ULL,
        .dcs_reg_off = 0x24,
        .dcs_amcc_count = 1,
        .dcs_ch_per_amcc = 8,
        /* Strictly excludes all T8142 no_ps AON domains (0x0 NUB_AON, 0x80 NUB_OCLA) and
         * live-S0 AON/USB domains (0x88 NUB_AON_NOGATE, 0x98 NUB_DOCK_CH, 0xa0 NUB_AWL,
         * 0xc8..0xe0 ATC0/1_USB*). */
        .s2idle_aon_auto = {0x58, 0x60, 0x68, 0x70, 0x78, 0xa8},
        .s2idle_aon_auto_count = 6,
        .commit_pa = 0x3882d4000ULL,
        .wdt_pa = 0x3882b0000ULL,
        .wake_pa = 0x388004000ULL,
        .ps_pa = 0x380700000ULL,
        .ps_aon_pa = 0x388280000ULL,
        .sram_keep_off = 0,
        .sram_keep_size = 0,
    },
    {
        /* 3-cluster CPM power gates from Linux sleep-t6050.h (0x28062c000 + 0x120/128/130). */
        .chip_id = T6050,
        .name = "T6050",
        .sleep_arch = HV_SLEEP_ARCH_M5_C1_6_EL2,
        .cluster_pwrgate_addrs = {0x28062c000ULL, 0x28062c0c0ULL},
        .cluster_pwrgate_count = 2,
        .cpm_pwrgate_addrs = {0x28062c120ULL, 0x28062c128ULL, 0x28062c130ULL},
        .cpm_pwrgate_count = 3,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x288f04000ULL,
        .wdt_pa = 0x28836c000ULL,
        .wake_pa = 0x288004000ULL,
        .ps_pa = 0x280600000ULL,
        .ps_aon_pa = 0x288300000ULL,
        .sram_keep_off = 0x0,
        .sram_keep_size = 0x9b000,
    },
    {
        /* Single-die M5 Max Sotra C: shares T6050's Sotra PMGR/pwrgate/sleep bases. */
        .chip_id = T6051,
        .name = "T6051",
        .sleep_arch = HV_SLEEP_ARCH_M5_C1_6_EL2,
        .cluster_pwrgate_addrs = {0x28062c000ULL, 0x28062c0c0ULL},
        .cluster_pwrgate_count = 2,
        .cpm_pwrgate_addrs = {0x28062c120ULL, 0x28062c128ULL, 0x28062c130ULL},
        .cpm_pwrgate_count = 3,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x288f04000ULL,
        .wdt_pa = 0x28836c000ULL,
        .wake_pa = 0x288004000ULL,
        .ps_pa = 0x280600000ULL,
        .ps_aon_pa = 0x288300000ULL,
        .sram_keep_off = 0x0,
        .sram_keep_size = 0x9b000,
    },
    {
        .chip_id = T8152,
        .name = "T8152",
        .sleep_arch = HV_SLEEP_ARCH_M5_C1_6_EL2,
        .cluster_pwrgate_addrs = {0x300724000ULL, 0x300724060ULL},
        .cluster_pwrgate_count = 2,
        .slc_mode = HV_SLC_NONE,
        .commit_pa = 0x3082d0800ULL,
        .wdt_pa = 0x3082b0000ULL,
        .wake_pa = 0x308004000ULL,
        .ps_pa = 0x300700000ULL,
        .ps_aon_pa = 0x308280000ULL,
        .sram_keep_off = 0x3a000,
        .sram_keep_size = 0x79000,
    },
    /*
     * Dual-die Ultra chips (T6002, T6022, T6032) stay disabled here until Die 1
     * CPM/SLC/DCS bases and multi-die power-gating sequencing are verified.
     */
};

/*
 * T6031 3-cluster CPM boot initialization tables (macOS 27.2 / Linux sleep-t6030.h &
 * sleep-t6031.h).
 */
static const u64 t6031_cpm_bases[T6031_CPM_CLUSTER_COUNT] = {
    0x210e40000ULL, /* cpm-e */
    0x211e40000ULL, /* cpm-p0 */
    0x212e40000ULL, /* cpm-p1 */
};
static const u16 t6031_cpm_table[] = {
    0x8a0f, 0x800f, 0x8c0f, 0x9c0f, 0x9e0f, 0x810f, 0xb90f, 0xbe0f, 0xbf0f, 0xd40f, 0x980f,
};
static const u32 t6031_cpm_cfg[] = {0, 0, 0xffffffffU, 0, 0, 0, 0x6665, 0};

/*
 * T8142 (M5) PMGR boot AUTO_ENABLE tables (derived from XNU J813 boot trace g01 /
 * Linux sleep.c, filtered strictly to passive low-speed peripheral & bus domains safe
 * to auto-gate continuously during Windows S0/S0ix).
 * Strictly excludes:
 * - all T8142 no_ps words (DCS0..7, PCPM_SRAM, SBR, PMS, PMGR_SOC_OCLA, PIOGW, AF*,
 *   AMCC, SIO, FPWM1, TRACE_FAB, DPTX_PHY, ISP_*, DISP_SMB*, NUB_AON, NUB_OCLA,
 *   NUB_FABRIC, NUB_SRAM, DEBUG_SWITCH),
 * - live-S0 coprocessor & active subsystem domains that Linux only auto-gates during
 *   full S3 commit and undoes on wake: PMS_AWL (0x138), PMC (0x140), PMS_C1PPT (0x170),
 *   SOC_RC (0x178), SOC_DPE (0x180), DISP_SYS (0x290), DISPEXT1_SYS (0x2b8),
 *   ATC0/1_COMMON (0x2c8/0x2d0), APCIE_GP (0x2f0), ANS (0x300), DISPEXT0_SYS (0x308),
 *   SIO_CPU (0x328), DISPEXT1_FE (0x3a8), APCIE_ST (0x410), DISPEXT0_FE (0x418),
 *   ST0_AUS5_AON (0x578), PMP (0x598), PMS_SRAM (0x5a0), NUB_AON_NOGATE (0x88),
 *   NUB_DOCK_CH (0x98), NUB_AWL (0xa0), and ATC0/1_USB* (0xc8..0xe0).
 * Auto-gating those in S0/S0ix causes PMS_SRAM data loss, Centauri N1 PCIe BAR
 * 0xBADC0DE2 faults, and Cycle-2 DCP S2R RTKit timeouts.
 */
static const u32 t8142_ps_boot_auto[] = {
    0x118, 0x120, 0x348, 0x350, 0x358, 0x360, 0x368, 0x390, 0x398, 0x3a0, 0x430,
    0x438, 0x440, 0x448, 0x450, 0x458, 0x460, 0x468, 0x470, 0x478, 0x480, 0x488,
};
static const u32 t8142_ps_aon_boot_auto[] = {
    0x58, 0x60, 0x68, 0x70, 0x78, 0xa8,
};

/*
 * T6030 (M3 Pro) PMGR boot AUTO_ENABLE tables (Linux sleep-t6030.h & sleep-t6030-ps.h,
 * filtered to the same passive peripheral & bus domains as T6031 safe in live S0/S0ix).
 * Strictly excludes live-S0 PMP/PMS/SIO/NUB/PCIe/display/NVMe domains (PMS_C1PPT 0x160,
 * SOC_DPE 0x170, SIO 0x1b8, DISP_SYS 0x1c0, SIO_CPU 0x1d0, DISP_FE 0x258, DPTX_PHY 0x408,
 * PMP 0x4c8, PMS_SRAM 0x4d0, APCIE_GP 0x500, ANS 0x510, APCIE_ST 0x568, SEP 0xc00,
 * DEBUG_GATED 0x0, NUB_SPI0 0x88, NUB_OCLA 0x90, NUB_FABRIC 0xa0, NUB_SRAM 0xa8,
 * DEBUG_SWITCH 0xb0, ATC*_USB* 0xb8..0xf0).
 */
static const u32 t6030_ps_boot_auto[] = {
    0x110, 0x118, 0x120, 0x238, 0x240, 0x248, 0x250, 0x298,
    0x2a0, 0x2a8, 0x2b0, 0x2b8, 0x2c0, 0x2c8, 0x2d0,
};
static const u32 t6030_ps_aon_boot_auto[] = {
    0x058, 0x060, 0x068, 0x070, 0x078, 0x098,
};

/*
 * T6031 (M3 Max) PMGR boot AUTO_ENABLE tables (Linux sleep-t6031-tables.h:718-759,
 * filtered to passive peripheral & bus domains safe in live S0/S0ix).
 * Strictly excludes live-S0 PMP/PMS/SIO/NUB/PCIe domains (APCIE_GP 0x108,
 * APCIE_GE 0x110, APCIE_ST 0x118, SOC_DPE 0x120, PMS_C1PPT 0x128, PMP 0x550,
 * PMS_SRAM 0x560, SIO 0x1f8, SIO_CPU 0x210, NUB_AON 0x090, NUB_FABRIC 0x110,
 * NUB_SRAM 0x120, DEBUG_SWITCH 0x130): PMS_SRAM loses __DATA if auto-gated without
 * a full PMP RTKit sleep/save/restore cycle, wedging ApplePmp DCS DVFS floors, and
 * APCIE_* domains own live Wi-Fi/BT/SDHost PCIe links.
 */
static const u32 t6031_ps0_boot_auto[] = {
    0x278, 0x280, 0x288, 0x290, 0x2e0, 0x2e8, 0x2f0, 0x2f8, 0x300, 0x308, 0x310, 0x318,
};
static const u32 t6031_ps1_boot_auto[] = {
    0x100,
    0x108,
    0x160,
};
static const u32 t6031_ps_aon_boot_auto[] = {
    0x058, 0x060, 0x068, 0x070, 0x078, 0x080, 0x098, 0x0c8, 0x0f0, 0x0f8, 0x100, 0x108,
};

static DECLARE_SPINLOCK(hv_sleep_lock);
static bool hv_sleep_prepared;
static bool hv_sleep_cluster_pwrgate_applied;
static bool hv_sleep_cpm_active;
static u32 hv_sleep_cpm_set_mask;
static u32 hv_sleep_cpm_saved[HV_SLEEP_MAX_CPM_GATES];
static u32 hv_sleep_aon_auto_mask;
static u32 hv_sleep_aon_auto_saved[HV_SLEEP_MAX_S2IDLE_WORDS];
static bool hv_sleep_slc_was_off;
static u64 hv_sleep_slc_diag;
static u32 hv_sleep_slc_saved_ways;
static u32 hv_sleep_slc_saved_alloc_dis[HV_SLEEP_SLC_MAX_PLANES];
static u32 hv_sleep_prepare_entries;
static u32 hv_sleep_slc_off_cycles;
static u32 hv_sleep_deep_entries;
static u32 hv_sleep_wfi3_entries;
static u64 hv_sleep_total_ticks;

#ifdef HV_SLEEP_HOST_TEST
static void hv_sleep_reset_for_test(void)
{
    hv_sleep_lock = (spinlock_t)SPINLOCK_INIT;
    hv_sleep_prepared = false;
    hv_sleep_cluster_pwrgate_applied = false;
    hv_sleep_cpm_active = false;
    hv_sleep_cpm_set_mask = 0;
    memset(hv_sleep_cpm_saved, 0, sizeof(hv_sleep_cpm_saved));
    hv_sleep_aon_auto_mask = 0;
    memset(hv_sleep_aon_auto_saved, 0, sizeof(hv_sleep_aon_auto_saved));
    hv_sleep_slc_was_off = false;
    hv_sleep_slc_diag = 0;
    hv_sleep_slc_saved_ways = 0;
    memset(hv_sleep_slc_saved_alloc_dis, 0, sizeof(hv_sleep_slc_saved_alloc_dis));
    hv_sleep_prepare_entries = 0;
    hv_sleep_slc_off_cycles = 0;
    hv_sleep_deep_entries = 0;
    hv_sleep_wfi3_entries = 0;
    hv_sleep_total_ticks = 0;
}
#endif

const struct hv_sleep_soc_desc *hv_sleep_soc_desc_lookup(u32 soc_chip_id)
{
    for (size_t i = 0; i < ARRAY_SIZE(hv_sleep_soc_table); i++) {
        if (hv_sleep_soc_table[i].chip_id == soc_chip_id)
            return &hv_sleep_soc_table[i];
    }
    return NULL;
}

const struct hv_sleep_soc_desc *hv_sleep_soc_desc_get(void)
{
    return hv_sleep_soc_desc_lookup(chip_id);
}

bool hv_sleep_supported(void)
{
    return hv_soc_caps_get()->supports_standby_wake && hv_fast_ipi() &&
           hv_sleep_soc_desc_get() != NULL;
}

bool hv_sleep_is_prepared(void)
{
    return __atomic_load_n(&hv_sleep_prepared, __ATOMIC_ACQUIRE);
}

static bool hv_sleep_mmio_mapped(u64 pa)
{
#ifndef HV_SLEEP_HOST_TEST
    return mmu_probe_attr(pa) >= 0;
#elif defined(HV_SLEEP_HOST_MMIO_MAPPED)
    return HV_SLEEP_HOST_MMIO_MAPPED(pa);
#else
    UNUSED(pa);
    return true;
#endif
}

static u64 hv_sleep_deadline_ticks(u32 timeout_us)
{
    u64 freq = mrs(CNTFRQ_EL0);
    if (!freq)
        freq = 24000000ULL;
    return get_ticks() + ((u64)timeout_us * freq) / 1000000ULL;
}

static bool hv_sleep_timed_out(u64 deadline)
{
    return (s64)(get_ticks() - deadline) >= 0;
}

static bool hv_sleep_poll_u32_eq(u64 addr, u32 mask, u32 expected, u32 timeout_us)
{
    u64 deadline = hv_sleep_deadline_ticks(timeout_us);
    for (;;) {
        if ((read32(addr) & mask) == expected)
            return true;
        if (hv_sleep_timed_out(deadline))
            return (read32(addr) & mask) == expected;
        udelay(10);
    }
}

static bool hv_sleep_poll_ways_power(u64 pwr_addr, u32 ways, u32 timeout_us)
{
    u64 deadline = hv_sleep_deadline_ticks(timeout_us);
    for (;;) {
        u32 v = read32(pwr_addr);
        if (((v >> 24) & 0x7fU) == ways && ((v >> 8) & 0x7fU) == ways)
            return true;
        if (hv_sleep_timed_out(deadline)) {
            v = read32(pwr_addr);
            return ((v >> 24) & 0x7fU) == ways && ((v >> 8) & 0x7fU) == ways;
        }
        udelay(10);
    }
}

static bool hv_sleep_ps_set_auto(u64 reg)
{
    if (!hv_sleep_mmio_mapped(reg))
        return false;

    u32 v = read32(reg);
    if ((v & HV_SLEEP_PS_AUTO_ENABLE) || !FIELD_GET(HV_SLEEP_PS_TARGET, v) ||
        !FIELD_GET(HV_SLEEP_PS_ACTUAL, v))
        return false;

    u32 clean = v & ~(u32)(HV_SLEEP_PS_FLAGS | HV_SLEEP_PS_BUSY);
    write32(reg, clean);
    (void)read32(reg);
    write32(reg, clean | (u32)HV_SLEEP_PS_AUTO_ENABLE);
    return true;
}

static void hv_sleep_ps_restore(u64 reg, u32 saved)
{
    u32 keep = (saved & ~(HV_SLEEP_PS_AUTO_ENABLE | HV_SLEEP_PS_AUTO_STATE | HV_SLEEP_PS_BUSY |
                          HV_SLEEP_PS_DEV_DISABLE | HV_SLEEP_PS_FLAGS | HV_SLEEP_PS_ACTUAL)) |
               (read32(reg) & HV_SLEEP_PS_AUTO_STATE);
    u32 target = (u32)FIELD_GET(HV_SLEEP_PS_TARGET, saved);

    if ((saved & HV_SLEEP_PS_AUTO_ENABLE) && !FIELD_GET(HV_SLEEP_PS_ACTUAL, saved)) {
        write32(reg, keep | HV_SLEEP_PS_AUTO_ENABLE);
        return;
    }

    write32(reg, keep);
    hv_sleep_poll_u32_eq(reg, HV_SLEEP_PS_ACTUAL, (u32)FIELD_PREP(HV_SLEEP_PS_ACTUAL, target),
                         HV_SLEEP_PS_TIMEOUT_US);
    if (saved & HV_SLEEP_PS_AUTO_ENABLE)
        write32(reg, keep | HV_SLEEP_PS_AUTO_ENABLE);
}

static bool hv_sleep_ensure_device_window(u64 base, size_t size)
{
#ifndef HV_SLEEP_HOST_TEST
    bool all_mapped = true;
    for (u64 off = 0; off < size; off += SZ_16K) {
        if (mmu_probe_attr(base + off) < 0) {
            all_mapped = false;
            break;
        }
    }
    if (!all_mapped) {
        mmu_add_mapping(base, base, size, MAIR_IDX_DEVICE_nGnRE, PERM_RW_EL0);
        mmu_flush_own_tlb();
        for (u64 off = 0; off < size; off += SZ_16K) {
            if (mmu_probe_attr(base + off) < 0)
                return false;
        }
    }
#else
    UNUSED(base);
    UNUSED(size);
#endif
    return true;
}

/*
 * Initialize T6030 (2-cluster: E, P) or T6031 (3-cluster: E, P0, P1) CPM blocks
 * at boot so hardware cluster power-gating works in idle and Modern Standby
 * (matching Linux sleep-t6030.h:t6030_cpm_init() / sleep-t6031.h:t6031_cpm_boot_init()).
 */
static void hv_sleep_t603x_cpm_boot_init(u32 chip, u32 cluster_count)
{
    u32 inited = 0;

    if (cluster_count > T6031_CPM_CLUSTER_COUNT)
        cluster_count = T6031_CPM_CLUSTER_COUNT;

    for (u32 c = 0; c < cluster_count; c++) {
        u64 base = t6031_cpm_bases[c];
        if (!hv_sleep_ensure_device_window(base, T6031_CPM_WINDOW_SIZE))
            continue;

        write64(base + T6031_CPM_CNT0, 0);
        write64(base + T6031_CPM_CNT1, 0);
        if (chip == T6030) {
            u64 ctl = read64(base + T6031_CPM_CTL);
            write64(base + T6031_CPM_CTL, ctl ? ctl : T6031_CPM_CTL_DEFAULT);
        } else {
            write64(base + T6031_CPM_CTL, T6031_CPM_CTL_DEFAULT);
        }
        write64(base + T6031_CPM_B63_0, read64(base + T6031_CPM_B63_0) | T6031_CPM_B63);
        write64(base + T6031_CPM_B63_1, read64(base + T6031_CPM_B63_1) | T6031_CPM_B63);
        write64(base + T6031_CPM_B63_2, read64(base + T6031_CPM_B63_2) | T6031_CPM_B63);
        write64(base + T6031_CPM_B63_3, read64(base + T6031_CPM_B63_3) | T6031_CPM_B63);
        write64(base + T6031_CPM_ENA, 1);
        for (size_t i = 0; i < ARRAY_SIZE(t6031_cpm_table); i++)
            write64(base + T6031_CPM_TABLE + T6031_CPM_TABLE_STRIDE * i, t6031_cpm_table[i]);
        for (size_t i = 0; i < ARRAY_SIZE(t6031_cpm_cfg); i++)
            write64(base + T6031_CPM_CFG + 8ULL * i, t6031_cpm_cfg[i]);
        write64(base + T6031_CPM_CFG, T6031_CPM_CFG_ON);
        inited++;
    }
    if (inited)
        sysop("dsb sy");
#ifndef HV_SLEEP_HOST_TEST
    printf("HV sleep: T%x CPM boot init applied (%u/%u clusters)\n", chip, inited, cluster_count);
#else
    UNUSED(inited);
#endif
}

/*
 * Enable per-channel DCS dynamic power gating (BIT(12)) at boot while preserving
 * all other firmware-configured bits.
 */
static void hv_sleep_dcs_pg_init(const struct hv_sleep_soc_desc *desc)
{
    if (!desc->dcs_base || !desc->dcs_amcc_count || !desc->dcs_ch_per_amcc)
        return;

    u32 total = (u32)desc->dcs_amcc_count * (u32)desc->dcs_ch_per_amcc;
    u32 enabled = 0;
#ifndef HV_SLEEP_HOST_TEST
    u64 probe_base = 0, probe_stride = 0;
    int probe_planes = 0;
    bool use_mcc_info = (desc->dcs_amcc_count > 1) &&
                        (mcc_plane_info(0, &probe_base, &probe_stride, &probe_planes) == 0);
#endif

    for (u8 a = 0; a < desc->dcs_amcc_count; a++) {
        u64 dcs_amcc_base = desc->dcs_base + (u64)a * desc->dcs_amcc_stride;
#ifndef HV_SLEEP_HOST_TEST
        if (use_mcc_info) {
            u64 amcc_base = 0;
            if (mcc_plane_info(a, &amcc_base, &probe_stride, &probe_planes) < 0)
                continue;
            dcs_amcc_base = amcc_base + (desc->dcs_base - desc->slc_base);
        }
#endif
        for (u8 ch = 0; ch < desc->dcs_ch_per_amcc; ch++) {
            u64 pa = dcs_amcc_base + (u64)ch * desc->dcs_ch_stride + desc->dcs_reg_off;
            if (!hv_sleep_mmio_mapped(pa))
                continue;
            u32 val = read32(pa);
            if (val == 0 || val == ~0U)
                continue;
            if (!(val & (u32)HV_SLEEP_DCS_PWR_GATE)) {
                write32(pa, val | (u32)HV_SLEEP_DCS_PWR_GATE);
                val = read32(pa);
            }
            if (val & (u32)HV_SLEEP_DCS_PWR_GATE)
                enabled++;
        }
    }
    sysop("dsb sy");
#ifndef HV_SLEEP_HOST_TEST
    printf("HV sleep: %s DCS dynamic PG enabled on %u/%u channels\n", desc->name, enabled, total);
#else
    UNUSED(enabled);
    UNUSED(total);
#endif
}

/*
 * Put verified boot-active PMGR domains on AUTO_ENABLE (BIT(28)) before guest/PMP
 * startup. Never forces off any domain and strictly excludes all no_ps registers.
 */
static void hv_sleep_pmgr_boot_auto_init(const struct hv_sleep_soc_desc *desc)
{
    u32 count = 0;

    if (desc->chip_id == T8142) {
        if (desc->ps_pa) {
            for (size_t i = 0; i < ARRAY_SIZE(t8142_ps_boot_auto); i++)
                if (hv_sleep_ps_set_auto(desc->ps_pa + t8142_ps_boot_auto[i]))
                    count++;
        }
        if (desc->ps_aon_pa) {
            for (size_t i = 0; i < ARRAY_SIZE(t8142_ps_aon_boot_auto); i++)
                if (hv_sleep_ps_set_auto(desc->ps_aon_pa + t8142_ps_aon_boot_auto[i]))
                    count++;
        }
    } else if (desc->chip_id == T6030) {
        if (desc->ps_pa) {
            for (size_t i = 0; i < ARRAY_SIZE(t6030_ps_boot_auto); i++)
                if (hv_sleep_ps_set_auto(desc->ps_pa + t6030_ps_boot_auto[i]))
                    count++;
        }
        if (desc->ps_aon_pa) {
            for (size_t i = 0; i < ARRAY_SIZE(t6030_ps_aon_boot_auto); i++)
                if (hv_sleep_ps_set_auto(desc->ps_aon_pa + t6030_ps_aon_boot_auto[i]))
                    count++;
        }
    } else if (desc->chip_id == T6031 || desc->chip_id == T6034) {
        if (desc->ps_pa) {
            for (size_t i = 0; i < ARRAY_SIZE(t6031_ps0_boot_auto); i++)
                if (hv_sleep_ps_set_auto(desc->ps_pa + t6031_ps0_boot_auto[i]))
                    count++;
        }
        if (desc->ps1_pa) {
            for (size_t i = 0; i < ARRAY_SIZE(t6031_ps1_boot_auto); i++)
                if (hv_sleep_ps_set_auto(desc->ps1_pa + t6031_ps1_boot_auto[i]))
                    count++;
        }
        if (desc->ps_aon_pa) {
            for (size_t i = 0; i < ARRAY_SIZE(t6031_ps_aon_boot_auto); i++)
                if (hv_sleep_ps_set_auto(desc->ps_aon_pa + t6031_ps_aon_boot_auto[i]))
                    count++;
        }
    } else {
        return;
    }

    if (count)
        sysop("dsb sy");
#ifndef HV_SLEEP_HOST_TEST
    printf("HV sleep: %s PMGR boot_auto=%u\n", desc->name, count);
#else
    UNUSED(count);
#endif
}

/*
 * Enable CPU cluster power gates, CPM boot init, DCS dynamic power gating, and
 * safe PMGR AUTO_ENABLE at HV startup before secondary CPUs enter the guest.
 */
void hv_sleep_init(void)
{
    const struct hv_sleep_soc_desc *desc = hv_sleep_soc_desc_lookup(chip_id);

    if (!desc || desc->chip_id != chip_id)
        return;

    bool applied = false;
    for (u8 i = 0; i < desc->cluster_pwrgate_count && i < HV_SLEEP_MAX_CLUSTER_GATES; i++) {
        u64 pa = desc->cluster_pwrgate_addrs[i];
        if (!pa || !hv_sleep_mmio_mapped(pa))
            continue;
        u32 before = read32(pa);
        write32(pa, before | (u32)HV_SLEEP_PWRGATE_EN);
        sysop("dsb sy");
        u32 after = read32(pa);
        applied = true;
#ifndef HV_SLEEP_HOST_TEST
        printf("HV sleep: %s cluster pwrgate[%u] @ 0x%lx: 0x%08x -> 0x%08x\n", desc->name, i, pa,
               before, after);
#else
        UNUSED(after);
#endif
    }

    if (applied)
        __atomic_store_n(&hv_sleep_cluster_pwrgate_applied, true, __ATOMIC_RELEASE);

    if (desc->chip_id == T6030)
        hv_sleep_t603x_cpm_boot_init(T6030, 2);
    else if (desc->chip_id == T6031 || desc->chip_id == T6034)
        hv_sleep_t603x_cpm_boot_init(desc->chip_id, T6031_CPM_CLUSTER_COUNT);

    hv_sleep_dcs_pg_init(desc);
    hv_sleep_pmgr_boot_auto_init(desc);

    /*
     * On M3/M4 retained-multicast SLC SoCs (T8122, T6030, T6031, T6034, T8132), iBoot
     * leaves the AMCC SLC planes disabled at handoff. Enable the cache before
     * secondary CPUs enter the guest (matching Linux kboot) so Windows gets SLC
     * performance and standby can cleanly power-cycle all planes.
     */
    if (desc->slc_mode == HV_SLC_RETAINED_MCAST) {
        int rc = mcc_enable_cache();
#ifndef HV_SLEEP_HOST_TEST
        printf("HV sleep: %s SLC boot enable rc=%d\n", desc->name, rc);
#else
        UNUSED(rc);
#endif
    }
}

static void hv_sleep_slc_ways_off_locked(const struct hv_sleep_soc_desc *desc)
{
    u32 nr_planes = (u32)desc->slc_planes_per_amcc;
    if (!desc->slc_base || !nr_planes || nr_planes > HV_SLEEP_SLC_MAX_PLANES)
        return;

    u32 ways = read32(desc->slc_base + HV_MCC_CACHE_WAYS) & HV_MCC_CACHE_WAYS_MASK;
    if (ways == 0) {
        hv_sleep_slc_diag = 0x100000000ULL | read32(desc->slc_base + HV_MCC_CACHE_WAYS);
        return;
    }

    for (u32 p = 0; p < nr_planes; p++) {
        u64 pbase = desc->slc_base + (u64)p * desc->slc_plane_stride;
        hv_sleep_slc_saved_alloc_dis[p] = read32(pbase + HV_MCC_ALLOC_DISABLE);
    }

    for (u32 p = 0; p < nr_planes; p++) {
        u64 pbase = desc->slc_base + (u64)p * desc->slc_plane_stride;
        write32(pbase + HV_MCC_ALLOC_DISABLE, 1);
        write32(pbase + HV_MCC_CACHE_FLUSH, 1);
    }
    sysop("dsb sy");

    for (u32 p = 0; p < nr_planes; p++) {
        u64 pbase = desc->slc_base + (u64)p * desc->slc_plane_stride;
        if (!hv_sleep_poll_u32_eq(pbase + HV_MCC_CACHE_FLUSH, HV_MCC_CACHE_FLUSH_BUSY, 0,
                                  HV_SLEEP_SLC_TIMEOUT_US)) {
            hv_sleep_slc_diag =
                0x8100000000000000ULL | ((u64)p << 32) | read32(pbase + HV_MCC_CACHE_FLUSH);
            for (u32 r = 0; r < nr_planes; r++) {
                u64 rbase = desc->slc_base + (u64)r * desc->slc_plane_stride;
                write32(rbase + HV_MCC_ALLOC_DISABLE, hv_sleep_slc_saved_alloc_dis[r]);
            }
            sysop("dsb sy");
            return;
        }
    }

    for (u32 p = 0; p < nr_planes; p++) {
        u64 pbase = desc->slc_base + (u64)p * desc->slc_plane_stride;
        write32(pbase + HV_MCC_CACHE_WAYS, 0);
    }
    sysop("dsb sy");

    for (u32 p = 0; p < nr_planes; p++) {
        u64 pbase = desc->slc_base + (u64)p * desc->slc_plane_stride;
        if (!hv_sleep_poll_ways_power(pbase + HV_MCC_CACHE_POWER, 0, HV_SLEEP_SLC_TIMEOUT_US)) {
            hv_sleep_slc_diag =
                0x8200000000000000ULL | ((u64)p << 32) | read32(pbase + HV_MCC_CACHE_POWER);
            for (u32 r = 0; r < nr_planes; r++) {
                u64 rbase = desc->slc_base + (u64)r * desc->slc_plane_stride;
                write32(rbase + HV_MCC_CACHE_WAYS, ways);
            }
            sysop("dsb sy");
            for (u32 r = 0; r < nr_planes; r++) {
                u64 rbase = desc->slc_base + (u64)r * desc->slc_plane_stride;
                hv_sleep_poll_ways_power(rbase + HV_MCC_CACHE_POWER, ways, HV_SLEEP_SLC_TIMEOUT_US);
            }
            for (u32 r = 0; r < nr_planes; r++) {
                u64 rbase = desc->slc_base + (u64)r * desc->slc_plane_stride;
                write32(rbase + HV_MCC_ALLOC_DISABLE, hv_sleep_slc_saved_alloc_dis[r]);
            }
            sysop("dsb sy");
            return;
        }
    }

    hv_sleep_slc_saved_ways = ways;
    hv_sleep_slc_was_off = true;
    __atomic_fetch_add(&hv_sleep_slc_off_cycles, 1, __ATOMIC_RELAXED);
}

static void hv_sleep_slc_ways_on_locked(const struct hv_sleep_soc_desc *desc)
{
    u32 nr_planes = (u32)desc->slc_planes_per_amcc;
    u32 ways = hv_sleep_slc_saved_ways;

    if (!desc->slc_base || !nr_planes || nr_planes > HV_SLEEP_SLC_MAX_PLANES)
        return;

    for (u32 p = 0; p < nr_planes; p++) {
        u64 pbase = desc->slc_base + (u64)p * desc->slc_plane_stride;
        write32(pbase + HV_MCC_CACHE_WAYS, ways);
    }
    sysop("dsb sy");

    /* One that does not come up stays out of use, as in Linux: it only makes things faster */
    for (u32 p = 0; p < nr_planes; p++) {
        u64 pbase = desc->slc_base + (u64)p * desc->slc_plane_stride;
        if (!hv_sleep_poll_ways_power(pbase + HV_MCC_CACHE_POWER, ways, HV_SLEEP_SLC_TIMEOUT_US)) {
            hv_sleep_slc_diag =
                0x8300000000000000ULL | ((u64)p << 32) | read32(pbase + HV_MCC_CACHE_POWER);
            return;
        }
    }

    for (u32 p = 0; p < nr_planes; p++) {
        u64 pbase = desc->slc_base + (u64)p * desc->slc_plane_stride;
        write32(pbase + HV_MCC_ALLOC_DISABLE, hv_sleep_slc_saved_alloc_dis[p]);
    }
    sysop("dsb sy");
}

static void hv_sleep_slc_mcast_off_locked(const struct hv_sleep_soc_desc *desc)
{
    if (!desc->slc_base || !desc->slc_amcc_count || !desc->slc_planes_per_amcc)
        return;

    /* Verify all planes report ON status before issuing multicast disable. */
    for (u8 a = 0; a < desc->slc_amcc_count; a++) {
        u64 amcc = desc->slc_base + (u64)a * desc->slc_amcc_stride;
        for (u8 p = 0; p < desc->slc_planes_per_amcc; p++) {
            u64 pl = amcc + (u64)p * desc->slc_plane_stride;
            u32 status = read32(pl + HV_MCC_RET_STATUS);
            if ((status & HV_MCC_RET_STATUS_MASK) != desc->slc_status_on) {
                hv_sleep_slc_diag = ((u64)read32(pl + HV_MCC_RET_CTRL) << 32) | status;
                return;
            }
        }
    }

    for (u8 a = 0; a < desc->slc_amcc_count; a++) {
        u64 amcc = desc->slc_base + (u64)a * desc->slc_amcc_stride;
        write32(amcc + HV_MCC_RET_MCAST_CTRL, 0);
    }
    sysop("dsb sy");

    for (u8 a = 0; a < desc->slc_amcc_count; a++) {
        u64 amcc = desc->slc_base + (u64)a * desc->slc_amcc_stride;
        for (u8 p = 0; p < desc->slc_planes_per_amcc; p++) {
            u64 pl = amcc + (u64)p * desc->slc_plane_stride;
            if (!hv_sleep_poll_u32_eq(pl + HV_MCC_RET_STATUS, ~0U, 0, HV_SLEEP_SLC_TIMEOUT_US)) {
                hv_sleep_slc_diag = 0x8000000000000000ULL | ((u64)a << 40) | ((u64)p << 32) |
                                    read32(pl + HV_MCC_RET_STATUS);
                for (u8 ra = 0; ra < desc->slc_amcc_count; ra++) {
                    u64 ramcc = desc->slc_base + (u64)ra * desc->slc_amcc_stride;
                    write32(ramcc + HV_MCC_RET_MCAST_CTRL, 1);
                }
                sysop("dsb sy");
                for (u8 ra = 0; ra < desc->slc_amcc_count; ra++) {
                    u64 ramcc = desc->slc_base + (u64)ra * desc->slc_amcc_stride;
                    for (u8 rp = 0; rp < desc->slc_planes_per_amcc; rp++) {
                        u64 rpl = ramcc + (u64)rp * desc->slc_plane_stride;
                        hv_sleep_poll_u32_eq(rpl + HV_MCC_RET_STATUS, HV_MCC_RET_STATUS_MASK,
                                             desc->slc_status_on, HV_SLEEP_SLC_TIMEOUT_US);
                    }
                }
                return;
            }
        }
    }

    hv_sleep_slc_was_off = true;
    __atomic_fetch_add(&hv_sleep_slc_off_cycles, 1, __ATOMIC_RELAXED);
}

static void hv_sleep_slc_mcast_on_locked(const struct hv_sleep_soc_desc *desc)
{
    if (!desc->slc_base || !desc->slc_amcc_count || !desc->slc_planes_per_amcc)
        return;

    for (u8 a = 0; a < desc->slc_amcc_count; a++) {
        u64 amcc = desc->slc_base + (u64)a * desc->slc_amcc_stride;
        write32(amcc + HV_MCC_RET_MCAST_CTRL, 1);
    }
    sysop("dsb sy");

    for (u8 a = 0; a < desc->slc_amcc_count; a++) {
        u64 amcc = desc->slc_base + (u64)a * desc->slc_amcc_stride;
        for (u8 p = 0; p < desc->slc_planes_per_amcc; p++) {
            u64 pl = amcc + (u64)p * desc->slc_plane_stride;
            hv_sleep_poll_u32_eq(pl + HV_MCC_RET_STATUS, HV_MCC_RET_STATUS_MASK,
                                 desc->slc_status_on, HV_SLEEP_SLC_TIMEOUT_US);
        }
    }
}

#ifndef HV_SLEEP_HOST_TEST
/*
 * Guest deep-retention idle on M1-M3 (WFI_MODE=3 with CYC_OVRD_DISABLE_WFI_RET
 * clear). _hv_entry already preserves guest x0-x30/SP/ELR/SPSR, _deep_wfi_helper
 * preserves EL2 x18-x30 across WFI, and this wrapper preserves guest FP/SIMD
 * (q0-q31, FPCR, FPSR) and arms the standby-aware EL2 wake timer.
 */
void hv_deep_wfi_guest(void)
{
    if (hv_nv2_cpu_in_vm() && (hv_nv2_child_check_timers_fiq() || hv_nv2_l1_has_pending_irq()))
        return;
    if (hv_nv2_cpu_armed() && !hv_nv2_cpu_in_vm() && hv_nv2_l1_has_pending_irq())
        return;

    u64 cptr = mrs(SYS_CPTR_EL2);
    bool enable_fp = (cptr & CPTR_E2H_FPEN) != CPTR_E2H_FPEN;
    if (enable_fp) {
        msr(SYS_CPTR_EL2, cptr | CPTR_E2H_FPEN);
        sysop("isb");
    }

    u64 fpcr = mrs(FPCR);
    u64 fpsr = mrs(FPSR);
    __uint128_t qregs[32];
    /* clang-format off */
    __asm__ volatile(
        ".arch_extension fp\n\t"
        "stp q0,  q1,  [%0, #(0*16)]\n\t"
        "stp q2,  q3,  [%0, #(2*16)]\n\t"
        "stp q4,  q5,  [%0, #(4*16)]\n\t"
        "stp q6,  q7,  [%0, #(6*16)]\n\t"
        "stp q8,  q9,  [%0, #(8*16)]\n\t"
        "stp q10, q11, [%0, #(10*16)]\n\t"
        "stp q12, q13, [%0, #(12*16)]\n\t"
        "stp q14, q15, [%0, #(14*16)]\n\t"
        "stp q16, q17, [%0, #(16*16)]\n\t"
        "stp q18, q19, [%0, #(18*16)]\n\t"
        "stp q20, q21, [%0, #(20*16)]\n\t"
        "stp q22, q23, [%0, #(22*16)]\n\t"
        "stp q24, q25, [%0, #(24*16)]\n\t"
        "stp q26, q27, [%0, #(26*16)]\n\t"
        "stp q28, q29, [%0, #(28*16)]\n\t"
        "stp q30, q31, [%0, #(30*16)]\n\t"
        :
        : "r"(qregs)
        : "memory");
    /* clang-format on */

    u64 cyc = mrs(SYS_IMP_APL_CYC_OVRD);
    u64 deep_cyc =
        (cyc & ~(CYC_OVRD_WFI_MODE_MASK | CYC_OVRD_DISABLE_WFI_RET)) | CYC_OVRD_WFI_MODE(3);
    msr(SYS_IMP_APL_CYC_OVRD, deep_cyc);
    sysop("dsb sy");
    sysop("isb");

    if (mrs(ISR_EL1) == 0 && !(mrs(HCR_EL2) & (HCR_VI | HCR_VF)) &&
        __atomic_load_n(&hv_rendezvous_pending, __ATOMIC_ACQUIRE) == 0) {
        hv_arm_wfi_wake();
        if (hv_nv2_cpu_in_vm())
            hv_nv2_child_sync_tick();
        if (mrs(ISR_EL1) == 0 && __atomic_load_n(&hv_rendezvous_pending, __ATOMIC_ACQUIRE) == 0)
            _deep_wfi_helper();
    }

    msr(SYS_IMP_APL_CYC_OVRD, cyc);
    sysop("isb");

    /* clang-format off */
    __asm__ volatile(
        ".arch_extension fp\n\t"
        "ldp q0,  q1,  [%0, #(0*16)]\n\t"
        "ldp q2,  q3,  [%0, #(2*16)]\n\t"
        "ldp q4,  q5,  [%0, #(4*16)]\n\t"
        "ldp q6,  q7,  [%0, #(6*16)]\n\t"
        "ldp q8,  q9,  [%0, #(8*16)]\n\t"
        "ldp q10, q11, [%0, #(10*16)]\n\t"
        "ldp q12, q13, [%0, #(12*16)]\n\t"
        "ldp q14, q15, [%0, #(14*16)]\n\t"
        "ldp q16, q17, [%0, #(16*16)]\n\t"
        "ldp q18, q19, [%0, #(18*16)]\n\t"
        "ldp q20, q21, [%0, #(20*16)]\n\t"
        "ldp q22, q23, [%0, #(22*16)]\n\t"
        "ldp q24, q25, [%0, #(24*16)]\n\t"
        "ldp q26, q27, [%0, #(26*16)]\n\t"
        "ldp q28, q29, [%0, #(28*16)]\n\t"
        "ldp q30, q31, [%0, #(30*16)]\n\t"
        :
        : "r"(qregs)
        : "memory");
    /* clang-format on */
    msr(FPCR, fpcr);
    msr(FPSR, fpsr);

    if (enable_fp) {
        msr(SYS_CPTR_EL2, cptr);
        sysop("isb");
    }
}

/*
 * Deep EL2 WFI on M4/M5 where CYC_OVRD is locked and hardware power-gates idle
 * cores in WFI. Preserves guest FP/SIMD state (q0-q31, FPCR, FPSR) around
 * _deep_wfi_helper() and arms the standby wake timer. Never runs on T8152.
 */
void hv_el2_wfi_fp_safe(void)
{
    if (hv_soc_caps_get()->wfi_wipes_state)
        return;
    if (hv_nv2_cpu_in_vm() && (hv_nv2_child_check_timers_fiq() || hv_nv2_l1_has_pending_irq()))
        return;
    if (hv_nv2_cpu_armed() && !hv_nv2_cpu_in_vm() && hv_nv2_l1_has_pending_irq())
        return;

    u64 cptr = mrs(SYS_CPTR_EL2);
    bool enable_fp = (cptr & CPTR_E2H_FPEN) != CPTR_E2H_FPEN;
    if (enable_fp) {
        msr(SYS_CPTR_EL2, cptr | CPTR_E2H_FPEN);
        sysop("isb");
    }

    u64 fpcr = mrs(FPCR);
    u64 fpsr = mrs(FPSR);
    __uint128_t qregs[32];
    /* clang-format off */
    __asm__ volatile(
        ".arch_extension fp\n\t"
        "stp q0,  q1,  [%0, #(0*16)]\n\t"
        "stp q2,  q3,  [%0, #(2*16)]\n\t"
        "stp q4,  q5,  [%0, #(4*16)]\n\t"
        "stp q6,  q7,  [%0, #(6*16)]\n\t"
        "stp q8,  q9,  [%0, #(8*16)]\n\t"
        "stp q10, q11, [%0, #(10*16)]\n\t"
        "stp q12, q13, [%0, #(12*16)]\n\t"
        "stp q14, q15, [%0, #(14*16)]\n\t"
        "stp q16, q17, [%0, #(16*16)]\n\t"
        "stp q18, q19, [%0, #(18*16)]\n\t"
        "stp q20, q21, [%0, #(20*16)]\n\t"
        "stp q22, q23, [%0, #(22*16)]\n\t"
        "stp q24, q25, [%0, #(24*16)]\n\t"
        "stp q26, q27, [%0, #(26*16)]\n\t"
        "stp q28, q29, [%0, #(28*16)]\n\t"
        "stp q30, q31, [%0, #(30*16)]\n\t"
        :
        : "r"(qregs)
        : "memory");
    /* clang-format on */

    sysop("dsb sy");
    sysop("isb");

    if (mrs(ISR_EL1) == 0 && !(mrs(HCR_EL2) & (HCR_VI | HCR_VF)) &&
        __atomic_load_n(&hv_rendezvous_pending, __ATOMIC_ACQUIRE) == 0) {
        hv_arm_wfi_wake();
        if (hv_nv2_cpu_in_vm())
            hv_nv2_child_sync_tick();
        if (mrs(ISR_EL1) == 0 && __atomic_load_n(&hv_rendezvous_pending, __ATOMIC_ACQUIRE) == 0)
            _deep_wfi_helper();
    }

    /* clang-format off */
    __asm__ volatile(
        ".arch_extension fp\n\t"
        "ldp q0,  q1,  [%0, #(0*16)]\n\t"
        "ldp q2,  q3,  [%0, #(2*16)]\n\t"
        "ldp q4,  q5,  [%0, #(4*16)]\n\t"
        "ldp q6,  q7,  [%0, #(6*16)]\n\t"
        "ldp q8,  q9,  [%0, #(8*16)]\n\t"
        "ldp q10, q11, [%0, #(10*16)]\n\t"
        "ldp q12, q13, [%0, #(12*16)]\n\t"
        "ldp q14, q15, [%0, #(14*16)]\n\t"
        "ldp q16, q17, [%0, #(16*16)]\n\t"
        "ldp q18, q19, [%0, #(18*16)]\n\t"
        "ldp q20, q21, [%0, #(20*16)]\n\t"
        "ldp q22, q23, [%0, #(22*16)]\n\t"
        "ldp q24, q25, [%0, #(24*16)]\n\t"
        "ldp q26, q27, [%0, #(26*16)]\n\t"
        "ldp q28, q29, [%0, #(28*16)]\n\t"
        "ldp q30, q31, [%0, #(30*16)]\n\t"
        :
        : "r"(qregs)
        : "memory");
    /* clang-format on */
    msr(FPCR, fpcr);
    msr(FPSR, fpsr);

    if (enable_fp) {
        msr(SYS_CPTR_EL2, cptr);
        sysop("isb");
    }
}
#endif

static u64 hv_sleep_query(void)
{
    const struct hv_sleep_soc_desc *desc = hv_sleep_soc_desc_get();
    u64 out = 0;

    if (__atomic_load_n(&hv_sleep_prepared, __ATOMIC_ACQUIRE))
        out |= BIT(0);
    if (__atomic_load_n(&hv_sleep_cluster_pwrgate_applied, __ATOMIC_ACQUIRE))
        out |= BIT(1);
    if (__atomic_load_n(&hv_sleep_cpm_active, __ATOMIC_ACQUIRE))
        out |= BIT(2);
    if (desc && desc->slc_mode != HV_SLC_NONE)
        out |= BIT(3);
    if (desc)
        out |= ((u64)desc->sleep_arch & 0xfULL) << 4;

    out |= ((u64)__atomic_load_n(&hv_sleep_deep_entries, __ATOMIC_RELAXED) & 0xffffffULL) << 8;
    out |= ((u64)__atomic_load_n(&hv_sleep_slc_off_cycles, __ATOMIC_RELAXED) & 0xffffffULL) << 32;
    out |= ((u64)__atomic_load_n(&hv_sleep_prepare_entries, __ATOMIC_RELAXED) & 0xffULL) << 56;
    return out;
}

static u64 hv_sleep_prepare(void)
{
    if (!hv_sleep_supported())
        return 0;

    const struct hv_sleep_soc_desc *desc = hv_sleep_soc_desc_get();
    if (!desc || desc->chip_id != chip_id)
        return 0;

    spin_lock(&hv_sleep_lock);
    if (hv_sleep_prepared) {
        spin_unlock(&hv_sleep_lock);
        return 1;
    }

    hv_standby_pacing_enter(HV_STANDBY_CLIENT_SLEEP);

    hv_sleep_cpm_set_mask = 0;
    bool cpm_any = false;
    for (u8 i = 0; i < desc->cpm_pwrgate_count && i < HV_SLEEP_MAX_CPM_GATES; i++) {
        u64 pa = desc->cpm_pwrgate_addrs[i];
        if (!pa || !hv_sleep_mmio_mapped(pa))
            continue;
        u32 val = read32(pa);
        if (!(val & (u32)HV_SLEEP_PWRGATE_EN)) {
            hv_sleep_cpm_saved[i] = val;
            write32(pa, val | (u32)HV_SLEEP_PWRGATE_EN);
            hv_sleep_cpm_set_mask |= (u32)BIT(i);
        }
        cpm_any = true;
    }
    if (hv_sleep_cpm_set_mask)
        sysop("dsb sy");
    __atomic_store_n(&hv_sleep_cpm_active, cpm_any, __ATOMIC_RELEASE);

    hv_sleep_aon_auto_mask = 0;
    if (desc->ps_aon_pa && desc->s2idle_aon_auto_count) {
        for (u8 i = 0; i < desc->s2idle_aon_auto_count && i < HV_SLEEP_MAX_S2IDLE_WORDS; i++) {
            u64 reg = desc->ps_aon_pa + desc->s2idle_aon_auto[i];
            if (!hv_sleep_mmio_mapped(reg))
                continue;
            u32 val = read32(reg);
            if (!FIELD_GET(HV_SLEEP_PS_AUTO_STATE, val) || (val & HV_SLEEP_PS_AUTO_ENABLE))
                continue;
            hv_sleep_aon_auto_saved[i] = val;
            write32(reg, (val & ~(u32)(HV_SLEEP_PS_FLAGS | HV_SLEEP_PS_BUSY)) |
                             (u32)HV_SLEEP_PS_AUTO_ENABLE);
            hv_sleep_aon_auto_mask |= (u32)BIT(i);
        }
        if (hv_sleep_aon_auto_mask)
            sysop("dsb sy");
    }

    /* Do NOT force-lower active PMGR domains or write PMP-owned perf-soc/DCS
     * registers directly from HV_AURASLP_PREPARE while Windows remains live in
     * S0: unlike Linux syscore_suspend(), peer Windows drivers (ApplePmp, PCIe,
     * Wi-Fi, DCP) remain active concurrently, so direct PMGR force-off triggers
     * SErrors (EC=0x2f) and direct perf-soc/DCS writes break ApplePmp DVFS
     * floor confirmation post-wake. Non-destructive hardware auto-gating (boot
     * DCS PG, boot PMGR AUTO_ENABLE, s2idle_aon_auto, CPM pwrgate, WFI_MODE=3,
     * and SLC off) stays active cleanly while ApplePmp quiesces DVFS floors. */
    hv_sleep_slc_was_off = false;
    hv_sleep_slc_diag = 0;
    if (desc->slc_mode == HV_SLC_WAYS_OFF)
        hv_sleep_slc_ways_off_locked(desc);
    else if (desc->slc_mode == HV_SLC_RETAINED_MCAST)
        hv_sleep_slc_mcast_off_locked(desc);

    u32 prep_n = __atomic_add_fetch(&hv_sleep_prepare_entries, 1, __ATOMIC_RELAXED);
    u32 cpm_mask = hv_sleep_cpm_set_mask;
    u32 aon_mask = hv_sleep_aon_auto_mask;
    bool slc_off = hv_sleep_slc_was_off;
    u64 slc_diag = hv_sleep_slc_diag;
    __atomic_store_n(&hv_sleep_prepared, true, __ATOMIC_RELEASE);
    spin_unlock(&hv_sleep_lock);
#ifndef HV_SLEEP_HOST_TEST
    printf("HV sleep: %s prepare #%u (cpm=0x%x aon=0x%x slc_off=%u diag=0x%lx)\n", desc->name,
           prep_n, cpm_mask, aon_mask, slc_off ? 1U : 0U, slc_diag);
#else
    UNUSED(prep_n);
    UNUSED(cpm_mask);
    UNUSED(aon_mask);
    UNUSED(slc_off);
    UNUSED(slc_diag);
#endif
    return 1;
}

static u64 hv_sleep_enter_idle(void)
{
    if (!__atomic_load_n(&hv_sleep_prepared, __ATOMIC_ACQUIRE) || mrs(ISR_EL1) != 0 ||
        (mrs(HCR_EL2) & (HCR_VI | HCR_VF)) != 0 ||
        __atomic_load_n(&hv_rendezvous_pending, __ATOMIC_ACQUIRE) != 0 ||
        hv_soc_caps_get()->wfi_wipes_state || !hv_soc_caps_get()->supports_standby_wake)
        return 0;

    u64 t0 = mrs(CNTVCT_EL0);
    if (cpu_features->apple_sysregs_unlocked) {
#ifdef HV_SLEEP_HOST_TEST
        hv_sleep_host_deep_wfi_hook();
#else
        hv_deep_wfi_guest();
#endif
    } else if (!hv_soc_caps_get()->wfi_wipes_state) {
#ifdef HV_SLEEP_HOST_TEST
        hv_sleep_host_el2_wfi_hook();
#else
        /* A deep sleep gathers the cores in the common wait (hv_s2r.h, 14). */
        if (hv_s2r_gathers())
            hv_guest_idle_wait();
        else
            hv_el2_wfi_fp_safe();
#endif
    } else {
        return 0;
    }

    u64 dt = mrs(CNTVCT_EL0) - t0;
    __atomic_fetch_add(&hv_sleep_total_ticks, dt, __ATOMIC_RELAXED);
    __atomic_fetch_add(&hv_sleep_deep_entries, 1, __ATOMIC_RELAXED);
    return 1;
}

/*
 * Standby idle path for any core entering hv_guest_idle_wait() while
 * hv_sleep_prepared is active (all cores, not just PlatformState-1).
 */
void hv_sleep_idle_standby(void)
{
    if (hv_soc_caps_get()->wfi_wipes_state || !hv_soc_caps_get()->supports_standby_wake)
        return;

    u64 t0 = mrs(CNTVCT_EL0);
    if (cpu_features->apple_sysregs_unlocked) {
#ifdef HV_SLEEP_HOST_TEST
        hv_sleep_host_deep_wfi_hook();
#else
        hv_deep_wfi_guest();
#endif
    } else {
#ifdef HV_SLEEP_HOST_TEST
        hv_sleep_host_el2_wfi_hook();
#else
        hv_el2_wfi_fp_safe();
#endif
    }

    u64 dt = mrs(CNTVCT_EL0) - t0;
    __atomic_fetch_add(&hv_sleep_total_ticks, dt, __ATOMIC_RELAXED);
    __atomic_fetch_add(&hv_sleep_wfi3_entries, 1, __ATOMIC_RELAXED);
}

/* @keep_slc: the cache stays off, for a sleep of the SoC right after */
static u64 hv_sleep_resume_from(bool keep_slc)
{
    const struct hv_sleep_soc_desc *desc = hv_sleep_soc_desc_get();

    spin_lock(&hv_sleep_lock);
    if (!hv_sleep_prepared) {
        spin_unlock(&hv_sleep_lock);
        return 1;
    }

    __atomic_store_n(&hv_sleep_prepared, false, __ATOMIC_RELEASE);

    if (desc && hv_sleep_slc_was_off && !keep_slc) {
        if (desc->slc_mode == HV_SLC_WAYS_OFF)
            hv_sleep_slc_ways_on_locked(desc);
        else if (desc->slc_mode == HV_SLC_RETAINED_MCAST)
            hv_sleep_slc_mcast_on_locked(desc);
        hv_sleep_slc_was_off = false;
    }

    if (desc && desc->ps_aon_pa && hv_sleep_aon_auto_mask) {
        for (int i = (int)desc->s2idle_aon_auto_count - 1; i >= 0; i--) {
            if (i >= HV_SLEEP_MAX_S2IDLE_WORDS || !(hv_sleep_aon_auto_mask & BIT(i)))
                continue;
            hv_sleep_ps_restore(desc->ps_aon_pa + desc->s2idle_aon_auto[i],
                                hv_sleep_aon_auto_saved[i]);
        }
        hv_sleep_aon_auto_mask = 0;
    }
    sysop("dsb sy");

    if (desc && hv_sleep_cpm_set_mask) {
        for (int i = (int)desc->cpm_pwrgate_count - 1; i >= 0; i--) {
            if (i >= HV_SLEEP_MAX_CPM_GATES || !(hv_sleep_cpm_set_mask & BIT(i)))
                continue;
            u64 pa = desc->cpm_pwrgate_addrs[i];
            if (pa && hv_sleep_mmio_mapped(pa))
                write32(pa, hv_sleep_cpm_saved[i]);
        }
        sysop("dsb sy");
        hv_sleep_cpm_set_mask = 0;
    }
    __atomic_store_n(&hv_sleep_cpm_active, false, __ATOMIC_RELEASE);

    hv_standby_pacing_exit(HV_STANDBY_CLIENT_SLEEP);
    u32 prep_n = __atomic_load_n(&hv_sleep_prepare_entries, __ATOMIC_RELAXED);
    u32 deep_n = __atomic_load_n(&hv_sleep_deep_entries, __ATOMIC_RELAXED);
    u32 wfi3_n = __atomic_load_n(&hv_sleep_wfi3_entries, __ATOMIC_RELAXED);
    u32 slc_n = __atomic_load_n(&hv_sleep_slc_off_cycles, __ATOMIC_RELAXED);
    u64 ticks = __atomic_load_n(&hv_sleep_total_ticks, __ATOMIC_RELAXED);
    spin_unlock(&hv_sleep_lock);
#ifndef HV_SLEEP_HOST_TEST
    printf("HV sleep: %s resume #%u (deep=%u wfi3=%u slc_off_cycles=%u ticks=%lu)\n",
           desc ? desc->name : "unknown", prep_n, deep_n, wfi3_n, slc_n, ticks);
#else
    UNUSED(prep_n);
    UNUSED(deep_n);
    UNUSED(wfi3_n);
    UNUSED(slc_n);
    UNUSED(ticks);
#endif
    return 1;
}

static u64 hv_sleep_resume(void)
{
    return hv_sleep_resume_from(false);
}

u64 hv_sleep_ctl(u64 op)
{
    switch (op) {
        case HV_SLEEP_CTL_QUERY:
            return hv_sleep_query();
        case HV_SLEEP_CTL_PREPARE:
            return hv_sleep_prepare();
        case HV_SLEEP_CTL_ENTER_IDLE:
            return hv_sleep_enter_idle();
        case HV_SLEEP_CTL_RESUME:
            return hv_sleep_resume();
        case HV_SLEEP_CTL_STATS:
            return __atomic_load_n(&hv_sleep_total_ticks, __ATOMIC_RELAXED);
        default:
            return 0;
    }
}

/*
 * Around a sleep of the whole SoC (hv_s2r_soc.c), with every other core held.  What AURASLP
 * changed in the CPM and AON words goes back first, and is asked for again after.
 *
 * The SLC loses its power in that sleep.  As the Linux driver (drivers/soc/apple/mcc.c), it is
 * written back and its ways are off before the first step, and it gets the ways and the
 * allocation back after the wake, before any other core runs: its registers read 0 by then, so
 * nothing later would know them.  @slc_off is false if it did not go off: no sleep then, what it
 * holds would be lost.  Every return is followed by hv_sleep_post_s2r().
 */
bool hv_sleep_pre_s2r(bool *slc_off)
{
    const struct hv_sleep_soc_desc *desc = hv_sleep_soc_desc_get();
    bool was_prepared = hv_sleep_is_prepared();

    *slc_off = false;
    if (was_prepared)
        hv_sleep_resume_from(true);
    if (!desc || desc->slc_mode != HV_SLC_WAYS_OFF || !desc->slc_base)
        return was_prepared;

    spin_lock(&hv_sleep_lock);
    if (!hv_sleep_slc_was_off)
        hv_sleep_slc_ways_off_locked(desc);
    *slc_off = !(read32(desc->slc_base + HV_MCC_CACHE_WAYS) & HV_MCC_CACHE_WAYS_MASK);
    spin_unlock(&hv_sleep_lock);
    return was_prepared;
}

void hv_sleep_post_s2r(bool was_prepared)
{
    const struct hv_sleep_soc_desc *desc = hv_sleep_soc_desc_get();

    spin_lock(&hv_sleep_lock);
    if (desc && desc->slc_mode == HV_SLC_WAYS_OFF && hv_sleep_slc_was_off) {
        u32 lost = read32(desc->slc_base + HV_MCC_ALLOC_DISABLE);

        hv_sleep_slc_ways_on_locked(desc);
        hv_sleep_slc_was_off = false;
#ifndef HV_SLEEP_HOST_TEST
        printf("HV sleep: SLC back: ways 0x%x power 0x%x alloc_dis 0x%x (was 0x%x) diag 0x%lx\n",
               read32(desc->slc_base + HV_MCC_CACHE_WAYS),
               read32(desc->slc_base + HV_MCC_CACHE_POWER),
               read32(desc->slc_base + HV_MCC_ALLOC_DISABLE), lost, hv_sleep_slc_diag);
#else
        UNUSED(lost);
#endif
    }
    spin_unlock(&hv_sleep_lock);
    if (was_prepared)
        hv_sleep_prepare();
}
