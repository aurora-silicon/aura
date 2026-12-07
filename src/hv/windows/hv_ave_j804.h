/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_AVE_J804_H
#define HV_AVE_J804_H

#include "types.h"

#define HV_AVE_HANDOFF_BASE 0xF7003C000UL
#define HV_AVE_HANDOFF_SIZE 0x4000UL

#define J804_AVE_HANDOFF_MAGIC   0x4556384AU /* "J8VE" */
#define J804_AVE_HANDOFF_VERSION 1U

#define HV_WINDOWS_AVE_TLBI_CALL 0x415645544C420001ULL /* "AVETLB\0\1" */
#define HV_WINDOWS_AVE_TLBI_ACK  0x415645544C424F4BULL /* "AVETLBOK" */

struct j804_ave_handoff {
    u32 magic;
    u32 version;
    u32 chip_id;
    u32 flags;
    u64 text_phys;
    u64 text_iova;
    u32 text_size;
    u32 text_crc32;
    u64 data_phys;
    u64 data_iova;
    u32 data_size;
    u32 reserved0;
    u64 psd_pa;
    u64 dart_pa;
    u64 mbox_pa;
    u64 coproc_pa;
    u32 coproc_size;
    u32 reserved1;
    u64 codec_pa;
    u64 tlbi_hvc_call;
} PACKED;

int hv_ave_j804_prepare(void);
bool hv_ave_j804_ready(void);
bool hv_ave_j804_tlbi_hvc(u64 regs[4]);

#endif
