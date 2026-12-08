/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_AVD_J804_H
#define HV_AVD_J804_H

#include "types.h"

#define HV_AVD_HANDOFF_BASE 0xF70040000UL
#define HV_AVD_HANDOFF_SIZE 0x4000UL

#define J804_AVD_HANDOFF_MAGIC   0x4456384AU /* "J8VD" */
#define J804_AVD_HANDOFF_VERSION 1U

#define J804_AVD_FLAG_DIRECT_HOST (1U << 0)

#define HV_WINDOWS_AVD_TLBI_CALL 0x415644544C420001ULL /* "AVDTLB\0\1" */
#define HV_WINDOWS_AVD_TLBI_ACK  0x415644544C424F4BULL /* "AVDTLBOK" */

struct j804_avd_handoff {
    u32 magic;
    u32 version;
    u32 chip_id;
    u32 flags;
    u64 psd_pa;
    u64 dart_pa;
    u32 dart_size;
    u32 reserved0;
    u64 ctrl_pa;
    u32 ctrl_size;
    u32 reserved1;
    u64 wrapctrl_pa;
    u32 wrapctrl_size;
    u32 reserved2;
    u64 piodma_pa;
    u32 piodma_size;
    u32 reserved3;
    u64 dma_base;
    u64 dma_size;
    u64 tlbi_hvc_call;
} PACKED;

int hv_avd_j804_prepare(void);
bool hv_avd_j804_ready(void);
bool hv_avd_j804_tlbi_hvc(u64 regs[4]);

#endif
