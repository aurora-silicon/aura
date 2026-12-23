/* SPDX-License-Identifier: MIT */

#ifndef TPM_GUEST_LOG_H
#define TPM_GUEST_LOG_H

#include "types.h"

/*
 * The TCG PC Client crypto-agile event log aura starts and U-Boot's TCG2 code continues
 * (TCG PC Client Platform Firmware Profile, sections 10.2 and 10.4): a TCG_PCR_EVENT holding the
 * Spec ID event, then TCG_PCR_EVENT2 records. aura logs one bank, SHA-256, which must be the only
 * bank the TPM has active: U-Boot's tcg2_log_parse() refuses a log whose banks differ from the
 * TPM's. The rest of the buffer stays zero, which ends the log for U-Boot and Linux.
 */

#define TPMG_EV_NO_ACTION                   0x00000003
#define TPMG_EV_S_CRTM_CONTENTS             0x00000007
#define TPMG_EV_PLATFORM_CONFIG_FLAGS       0x0000000A
#define TPMG_EV_EFI_PLATFORM_FIRMWARE_BLOB2 0x8000000A

struct tpmg_log {
    u8 *buf;
    u32 size;
    u32 pos;
};

/* Zero the buffer and write the Spec ID event. 0, or -1 if the buffer is too small. */
int tpmg_log_init(struct tpmg_log *l, void *buf, u32 size);
/* An event with a SHA-256 digest of the caller's choosing. 0, or -1 if it does not fit. */
int tpmg_log_event(struct tpmg_log *l, u32 pcr, u32 type, const u8 digest[32], const void *data,
                   u32 len);
/* EV_NO_ACTION "StartupLocality": TPM2_Startup ran at this locality (PCR0 starts 00..0n). */
int tpmg_log_startup_locality(struct tpmg_log *l, u8 locality);
/* EV_EFI_PLATFORM_FIRMWARE_BLOB2: a described image at [base, base + length). */
int tpmg_log_blob2(struct tpmg_log *l, u32 pcr, const u8 digest[32], const char *desc, u64 base,
                   u64 length);

#endif
