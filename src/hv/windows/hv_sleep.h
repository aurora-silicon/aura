/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef HV_WINDOWS_SLEEP_H
#define HV_WINDOWS_SLEEP_H

#ifndef HV_SLEEP_HOST_TEST
#include "types.h"
#endif

/*
 * Vendor HVC for unified M1-M6 SoC deep sleep and standby coordination ("AURASLP\0").
 *
 * x0 = HV_SLEEP_CTL_MAGIC
 * x1 = HV_SLEEP_CTL_* op
 *
 * QUERY (0) returns packed u64:
 *   bit[0]     = prepared
 *   bit[1]     = cluster_pwrgate_applied
 *   bit[2]     = cpm_gate_active
 *   bit[3]     = slc_supported
 *   bits[7:4]  = soc_sleep_tier (enum hv_sleep_arch)
 *   bits[31:8] = deep_entries (24-bit)
 *   bits[55:32]= slc_off_cycles (24-bit)
 *   bits[63:56]= prepare_entries (8-bit)
 */
#define HV_SLEEP_CTL_MAGIC      0x41555241534C5000ULL /* "AURASLP\0" */
#define HV_SLEEP_CTL_QUERY      0ULL
#define HV_SLEEP_CTL_PREPARE    1ULL
#define HV_SLEEP_CTL_ENTER_IDLE 2ULL
#define HV_SLEEP_CTL_RESUME     3ULL
#define HV_SLEEP_CTL_STATS      4ULL

#define HV_SLEEP_MAX_CLUSTER_GATES 4
#define HV_SLEEP_MAX_CPM_GATES     4
#define HV_SLEEP_MAX_S2IDLE_WORDS  16

enum hv_sleep_arch {
    HV_SLEEP_ARCH_NONE = 0,
    HV_SLEEP_ARCH_CYC_OVRD = 1,     /* M1-M2: unlocked CYC_OVRD WFI_MODE=3 */
    HV_SLEEP_ARCH_CYC_DEEP_EL1 = 2, /* M3: unlocked CYC_OVRD deep retention */
    HV_SLEEP_ARCH_DEEP_EL2 = 3,     /* M4 / A18: locked CYC_OVRD, EL2 WFI */
    HV_SLEEP_ARCH_M5_C1_6_EL2 = 4,  /* M5 / M6: locked CYC_OVRD, EL2 WFI / cluster gates */
};

enum hv_slc_mode {
    HV_SLC_NONE = 0,
    HV_SLC_WAYS_OFF = 1,
    HV_SLC_RETAINED_MCAST = 2,
};

struct hv_sleep_soc_desc {
    u32 chip_id;
    const char *name;
    enum hv_sleep_arch sleep_arch;

    /* Boot-time CPU cluster power gates (BIT(31) = CLUSTER_PWRGATE_EN) */
    u64 cluster_pwrgate_addrs[HV_SLEEP_MAX_CLUSTER_GATES];
    u8 cluster_pwrgate_count;

    /* Standby CPM power gates (BIT(31) = PWRGATE_ON) */
    u64 cpm_pwrgate_addrs[HV_SLEEP_MAX_CPM_GATES];
    u8 cpm_pwrgate_count;

    /* MCC / System-Level Cache standby power-down geometry */
    enum hv_slc_mode slc_mode;
    u64 slc_base;
    u64 slc_amcc_stride;
    u64 slc_plane_stride;
    u8 slc_amcc_count;
    u8 slc_planes_per_amcc;
    u32 slc_status_on;

    /* Boot-time DCS dynamic power-gating (BIT(12)) geometry */
    u64 dcs_base;
    u64 dcs_amcc_stride;
    u64 dcs_ch_stride;
    u32 dcs_reg_off;
    u8 dcs_amcc_count;
    u8 dcs_ch_per_amcc;

    /* Verified s2idle PMGR AON auto-enable offsets (no_ps excluded) */
    u32 s2idle_aon_auto[HV_SLEEP_MAX_S2IDLE_WORDS];
    u8 s2idle_aon_auto_count;
    u8 ps_boot_auto_count;
    u8 ps1_boot_auto_count;
    u8 ps_aon_boot_auto_count;

    /* PMGR PS / AON auto-gating bases */
    u64 ps_pa;
    u64 ps1_pa;
    u64 ps_aon_pa;

    /* Boot-time PMGR AUTO_ENABLE offset tables */
    const u32 *ps_boot_auto;
    const u32 *ps1_boot_auto;
    const u32 *ps_aon_boot_auto;
};

const struct hv_sleep_soc_desc *hv_sleep_soc_desc_lookup(u32 soc_chip_id);
const struct hv_sleep_soc_desc *hv_sleep_soc_desc_get(void);
bool hv_sleep_supported(void);
bool hv_sleep_is_prepared(void);
void hv_sleep_init(void);
u64 hv_sleep_ctl(u64 op);
void hv_deep_wfi_guest(void);
void hv_el2_wfi_fp_safe(void);
void hv_sleep_idle_standby(void);
bool hv_sleep_pre_s2r(bool *slc_off);
void hv_sleep_post_s2r(bool was_prepared);

#endif /* HV_WINDOWS_SLEEP_H */
