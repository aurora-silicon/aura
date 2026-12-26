/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_MTP_T8152_H
#define HV_MTP_T8152_H

#include "types.h"

/*
 * Unified ADT-driven SCM-over-RTKit handoff for ASCWrap-v8 MTP controllers
 * (dispatched from mtp_handoff.c when /arm-io/mtp is compatible with
 * "iop,ascwrap-v8"). Hands the live TX/RX/WAKE rings and 1 MiB FW staging
 * window directly to Windows AppleMtpHid.sys (ACPI\NTAS0050).
 */
bool hv_mtp_t8152_unified_prepare(u64 area_base);
bool hv_mtp_t8152_unified_map_guest(void);
bool hv_mtp_t8152_unified_stop(void);
void hv_mtp_t8152_unified_poll(void);
bool hv_mtp_t8152_unified_failed(void);

#endif /* HV_MTP_T8152_H */
