/* SPDX-License-Identifier: MIT */

#ifndef TPM_GUEST_BACKEND_H
#define TPM_GUEST_BACKEND_H

#include "types.h"

/*
 * What the TPM_GUEST monitor needs from a TPM: the small interface tpm_guest.c is written
 * against. Two implementations:
 *
 * - src/tpm_guest_stub.c (no TPM_ENGINE_LIB): a TIS FIFO front end that reports a DID/VID and
 *   accepts commands, behind a "TPM" that answers every command with TPM_RC_FAILURE. It proves
 *   the trap path (U-Boot and Linux find and talk to a TPM 2.0 on TIS) and nothing else.
 * - src/tpm_guest_engine.c (TPM_ENGINE_LIB=<path>/libtpmengine.a): adapts the freestanding TCG
 *   reference TPM + TIS adapter (include/tpm_engine.h, include/tpm_tis.h).
 *
 * The monitor serialises every call (one lock around them): back ends need not be re-entrant.
 */

/* Power the TPM on and run TPM2_Startup(CLEAR) for the platform. seed: 32 bytes the monitor took
 * from the SEP's RNG before the hand-off (the back end's entropy root). *startup_locality is the
 * locality the startup ran at (3: PCR0 starts at 00..03 and the log gets a StartupLocality
 * event), or 0 if the back end did no startup (the guest's own firmware sends it). 0 on
 * success. */
int tpmg_backend_init(const u8 seed[32], u8 *startup_locality);

/* Extend a PCR's SHA-256 bank at the monitor's locality. 0 on success. */
int tpmg_backend_extend(unsigned pcr, const u8 digest[32]);

/* Execute a raw TPM 2.0 command at the given locality (for EL2 monitor attestation). 0 on success.
 */
int tpmg_backend_exec(u8 locality, const u8 *cmd, size_t cmd_len, u8 *rsp, size_t rsp_cap,
                      size_t *rsp_len);

/* The TIS window, offset 0 to 0x4fff (five 4 KiB localities); size 1, 2, 4 or 8 bytes. Only
 * locality 0 is the guest's: tpm_guest.c filters the rest before it calls these. */
u64 tpmg_backend_tis_read(u32 off, unsigned size);
void tpmg_backend_tis_write(u32 off, unsigned size, u64 val);

/* Pin one EL2-owned transient/persistent TPM handle so Locality-0 guest commands cannot reference,
 * use, save, or flush it. 0 clears protection. */
void tpmg_backend_protect_handle(u32 handle);

/* A short name for logs ("stub" or "tcg-ref"). */
const char *tpmg_backend_name(void);

#endif
