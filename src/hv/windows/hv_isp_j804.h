/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_ISP_J804_H
#define HV_ISP_J804_H

#include "types.h"

struct exc_info;

/*
 * J804 (T8152, board_id 0x22) FaceTime HD Camera (AppleIsp, ACPI\AURA8190 /
 * NTAS0090) EL2 Stage-2 pass-through, shared page hooks, RO handoff page,
 * and Gen3 DART whole-SID / exact-range TLBI HVC.
 */
#define HV_ISP_HANDOFF_BASE    0xF7000C000UL
#define HV_ISP_HANDOFF_SIZE    0x4000UL
#define HV_ISP_MBOX_ALIAS_BASE 0xF70010000UL
#define HV_ISP_MBOX_ALIAS_SIZE 0x4000UL

#define J804_ISP_HANDOFF_MAGIC   0x5349384AU /* "J8IS" */
#define J804_ISP_HANDOFF_VERSION 1U

#define J804_ISP_FLAG_PMP_RUNNING (1U << 0)
#define J804_ISP_FLAG_DATA_MAPPED (1U << 1)

/*
 * Gen3 DART TLBI HVC for dart-isp0..2 (0x200000580):
 *   x0 = HV_WINDOWS_ISP_TLBI_CALL
 *   x1 = mode (0 = whole SID 0, 1 = exact range [first_iova..last_iova])
 *   x2 = first_iova (16 KiB aligned, used when mode == 1)
 *   x3 = last_iova  (inclusive 16 KiB aligned page, used when mode == 1)
 * Returns:
 *   x0 = HV_WINDOWS_ISP_TLBI_ACK
 *   x1 = 0 on success, negative error otherwise
 */
#define HV_WINDOWS_ISP_TLBI_CALL 0x495350544C420001ULL
#define HV_WINDOWS_ISP_TLBI_ACK  0x495350544C424F4BULL

struct j804_isp_dapf_win {
    u64 start;
    u64 end;
    u32 r20;
    u32 pad;
};

struct j804_isp_handoff {
    u32 magic;
    u32 version;
    u32 flags;
    u32 platform_id;
    u64 text_phys;
    u64 text_iova;
    u64 text_size;
    u64 data_phys;
    u64 data_iova;
    u64 data_size;
    u32 lpdprx_fuses[3];
    u32 dapf_count;
    struct j804_isp_dapf_win dapf[12];
};

int hv_isp_j804_prepare(void);
bool hv_isp_j804_ready(void);
bool hv_isp_j804_mbox_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);
bool hv_isp_j804_tlbi_hvc(u64 regs[4]);

#endif
