/* SPDX-License-Identifier: MIT */
/*
 * Aurora EL2 attestation monitor v1 (contract: aurora-platform#89).
 *
 * Implements:
 * - Challenge binding: d = SHA-256("Aurora/EL2/AK-Binding/v1\0" || N || K || P)
 *   where K = SHA-256(91-byte P-256 AK SPKI DER) and P = SHA-256(13 SHA-256 PCRs).
 * - SMCCC64 vendor hypervisor fast calls (owner 6, 0xc600a710..0xc600a713):
 *     0xc600a710 INFO
 *     0xc600a711 BEGIN
 *     0xc600a712 READ
 *     0xc600a713 CLOSE
 * - Single-transaction, nonblocking, 16 KiB coherent bounce page ("AAT1") state
 *   machine with 30 s expiry, boot/key/PCR state-change invalidation, exact
 *   three-part bundle framing, and explicit zeroing on close/expiry/error.
 */

#ifndef ATTEST_MONITOR_H
#define ATTEST_MONITOR_H

#ifdef ATTEST_MONITOR_HOST
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
#ifndef AURA_XTEXT
#define AURA_XTEXT
#endif
#else
#include "types.h"
#endif

/* Agreed SMCCC64 vendor hypervisor fast call IDs (aurora-platform#89). */
#define ATTEST_SMC_INFO  0xc600a710UL
#define ATTEST_SMC_BEGIN 0xc600a711UL
#define ATTEST_SMC_READ  0xc600a712UL
#define ATTEST_SMC_CLOSE 0xc600a713UL

/* Protocol version and fixed framing bounds. */
#define ATTEST_ABI_VERSION    1U
#define ATTEST_PAGE_SIZE      16384U
#define ATTEST_HDR_LEN        64U
#define ATTEST_CHUNK_MAX      (ATTEST_PAGE_SIZE - ATTEST_HDR_LEN)
#define ATTEST_MAGIC          0x31544141U /* ASCII "AAT1" LE */
#define ATTEST_NONCE_LEN      32U
#define ATTEST_AK_SPKI_LEN    91U
#define ATTEST_PCR_COUNT      13U
#define ATTEST_SHA256_LEN     32U
#define ATTEST_TPMS_MAX       512U
#define ATTEST_SIG_MAX        72U
#define ATTEST_DEVICE_MAX     65536U
#define ATTEST_BUNDLE_HDR_LEN 12U
#define ATTEST_BUNDLE_MIN     (ATTEST_BUNDLE_HDR_LEN + 3U)
#define ATTEST_BUNDLE_MAX                                                                          \
    (ATTEST_BUNDLE_HDR_LEN + ATTEST_TPMS_MAX + ATTEST_SIG_MAX + ATTEST_DEVICE_MAX)

#define ATTEST_TIMEOUT_SECS 30ULL

/* Signed 64-bit SMCCC return codes (aurora-platform#89). */
#define ATTEST_ST_OK            0LL
#define ATTEST_ST_UNKNOWN_CALL  (-1LL)
#define ATTEST_ST_BAD_ARGS      (-2LL)
#define ATTEST_ST_PREREQ        (-3LL)
#define ATTEST_ST_BUSY          (-4LL)
#define ATTEST_ST_PENDING       (-5LL)
#define ATTEST_ST_UNKNOWN_TX    (-6LL)
#define ATTEST_ST_STATE_CHANGED (-7LL)
#define ATTEST_ST_TOO_LARGE     (-8LL)
#define ATTEST_ST_INTERNAL      (-9LL)

/* Consistent snapshot of EL2 boot, AK, and PCR state. */
struct attest_state_snapshot {
    u64 boot_epoch;
    u64 key_gen;
    u64 pcr_gen;
    bool prereqs_met;
};

/*
 * Monitor backend operations.
 *
 * The backend owns the nonexportable AK, PCR bank, and exclusive SEP
 * attestation path. It computes d = attest_compute_binding_d(...) from its
 * own AK SPKI and PCR values and returns the packed 3-part bundle.
 */
struct attest_monitor_ops {
    u64 (*now_ticks)(void *ctx);
    void (*get_state)(void *ctx, struct attest_state_snapshot *out);
    s64 (*begin_collect)(void *ctx, u64 tx_id, const u8 nonce[ATTEST_NONCE_LEN],
                         const struct attest_state_snapshot *snap);
    s64 (*poll_collect)(void *ctx, u64 tx_id, u8 *bundle_out, u32 bundle_cap, u32 *bundle_len_out);
    void (*close_tx)(void *ctx, u64 tx_id);
};

struct attest_monitor {
    u64 bounce_ipa;
    u8 *bounce; /* EL2 VA mapping of the agreed 16 KiB guest bounce page */
    u64 timeout_ticks;
    const struct attest_monitor_ops *ops;
    void *ops_ctx;

    u64 next_tx_id;
    bool tx_active;
    bool tx_ready;
    u64 tx_id;
    u64 tx_start_ticks;
    struct attest_state_snapshot tx_snap;
    u8 tx_nonce[ATTEST_NONCE_LEN];
    u32 tx_bundle_len;
    u32 tx_expected_off;
    u8 tx_bundle[ATTEST_BUNDLE_MAX];
};

/* Explicit compiler-barrier wipe (cannot be dead-store eliminated). */
void attest_memzero_explicit(void *ptr, size_t len);

/*
 * Computes the v1 binding digest (aurora-platform#89):
 *   K = SHA-256(ak_spki_der[91])
 *   P = SHA-256(pcrs[0..12] concatenated)
 *   d = SHA-256("Aurora/EL2/AK-Binding/v1\0" || nonce[32] || K[32] || P[32])
 */
int attest_compute_binding_d(const u8 nonce[ATTEST_NONCE_LEN],
                             const u8 ak_spki_der[ATTEST_AK_SPKI_LEN],
                             const u8 pcrs[ATTEST_PCR_COUNT][ATTEST_SHA256_LEN],
                             u8 ak_hash_out[ATTEST_SHA256_LEN], u8 composite_out[ATTEST_SHA256_LEN],
                             u8 d_out[ATTEST_SHA256_LEN]);

/* Validates exact 3-part bundle framing [u32 tpms][u32 sig][u32 dev][bytes...]. */
int attest_monitor_validate_bundle(const u8 *buf, u32 total_len);

/* Packs the 3-part bundle with strict v1 length bounds. */
int attest_monitor_pack_bundle(const u8 *tpms, u32 tpms_len, const u8 *sig, u32 sig_len,
                               const u8 *device, u32 device_len, u8 *out, u32 out_cap,
                               u32 *out_len);

/* Initializes a monitor instance bound to one agreed 16 KiB bounce page. */
int attest_monitor_init(struct attest_monitor *mon, u64 bounce_ipa, u8 *bounce_va, u64 cntfrq_hz,
                        u64 initial_tx_seed, const struct attest_monitor_ops *ops, void *ops_ctx);

/*
 * Dispatches one SMCCC64 attestation register frame (regs[0..7]).
 * Returns true if regs[0] is in 0xc600a710..0xc600a713, false otherwise.
 */
bool attest_monitor_call(struct attest_monitor *mon, u64 regs[8]);

#endif
