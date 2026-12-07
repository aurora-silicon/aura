/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_ANE_J804_H
#define HV_ANE_J804_H

#include "types.h"

/* Read-only handoff page mapped to guest at IPA 0xF7002C000 (16 KiB). */
#define HV_ANE_HANDOFF_BASE 0xF7002C000UL
#define HV_ANE_HANDOFF_SIZE 0x4000UL

/* Synthetic 16 KiB IPA page aliasing /arm-io/ane post-office mailbox #12 (0x316020C00). */
#define HV_ANE_MBOX_ALIAS_BASE 0xF70034000UL
#define HV_ANE_MBOX_ALIAS_SIZE 0x4000UL

#define J804_ANE_HANDOFF_MAGIC   0x454E384Au /* "J8NE" */
#define J804_ANE_HANDOFF_VERSION 1u

#define HV_WINDOWS_ANE_TLBI_CALL 0x414E45544C420001ULL /* "ANETLB\0\1" */
#define HV_WINDOWS_ANE_TLBI_ACK  0x414E45544C424F4BULL /* "ANETLBOK" */

struct j804_ane_dapf_entry {
    u64 start;
    u64 end;
} PACKED;

struct j804_ane_handoff {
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
    u32 ane_type;
    u64 engine_pa;
    u64 mbox_alias_pa;
    u64 psd_pa;
    u64 pmgr0_pa;
    u64 pmgr_sub_pa;
    u64 tlbi_hvc_call;
    u32 dapf_count;
    u32 reserved;
    struct j804_ane_dapf_entry dapf[5];
} PACKED;

int hv_ane_j804_prepare(void);
bool hv_ane_j804_ready(void);
bool hv_ane_j804_tlbi_hvc(u64 regs[4]);

#endif
