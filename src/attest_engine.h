/* SPDX-License-Identifier: MIT */
/*
 * EL2 attestation execution engine for aurora-platform#89:
 *   - TPM 2.0 Locality-3 marshaller/parser:
 *       * TPM2_CreatePrimary (non-exportable restricted P-256 ECDSA AK) -> 91-byte DER SPKI
 *       * TPM2_PCR_Read (exact 13-PCR #89 selection in two <=8-PCR calls with updateCounter pin)
 *       * TPM2_Quote (qualifyingData = N, selection = 00000001000b03ff5e00,
 *         verified against N and P, producing raw TPMS_ATTEST + TPMT_SIGNATURE)
 *   - EL2-originated SEP SKS oska(9,2) request builder & reply parser:
 *       * Canonical key-sorted DER SET OF SEQUENCE {o="oska", rk=<DER>, salt=d, skg=2, skt=9}
 *       * Strictly places 32-byte d in "salt" (never SKS "d"), wrapped in SKS V1 PERFORM_OP image
 *         with 16-byte truncated SHA-256 header digest, client ID, keybag handle, and envelope v2.
 *   - End-to-end #89 bundle assembler (12-byte header + TPMS_ATTEST + TPMT_SIGNATURE +
 * device_cert).
 *
 * Pure freestanding C (zero heap allocations, tiny stack frames < 1 KiB).
 */

#ifndef ATTEST_ENGINE_H
#define ATTEST_ENGINE_H

#include "attest_monitor.h"

#define ATTEST_TPM_LOCALITY_EL2  3U
#define ATTEST_TPM_RH_ENDORSE    0x4000000bU
#define ATTEST_TPM_ALG_SHA256    0x000bU
#define ATTEST_TPM_ALG_NULL      0x0010U
#define ATTEST_TPM_ALG_ECDSA     0x0018U
#define ATTEST_TPM_ALG_ECC       0x0023U
#define ATTEST_TPM_ECC_NIST_P256 0x0003U
#define ATTEST_TPM_CMD_MAX       1024U
#define ATTEST_TPM_RSP_MAX       1024U

/* Executes one raw TPM 2.0 command at Locality 3 inside EL2. Returns 0 on transport success. */
typedef int (*attest_tpm_exec_fn)(void *ctx, u8 locality, const u8 *cmd, size_t cmd_len,
                                  u8 *rsp_out, size_t rsp_cap, size_t *rsp_len_out);

/*
 * Executes one EL2-originated SEP SKS PERFORM_OP request (already framed in ool_in) and writes
 * the hardware-signed device attestation DER reply into dev_cert_out. Returns 0 on success.
 */
typedef int (*attest_sep_oska_exec_fn)(void *ctx, const u8 *ool_in, size_t ool_len,
                                       u8 *dev_cert_out, size_t dev_cert_cap,
                                       size_t *dev_cert_len_out);

struct attest_engine_ops {
    attest_tpm_exec_fn tpm_exec;
    attest_sep_oska_exec_fn sep_oska_exec;
    /* Optional monotonic boot microsecond clock for SKS V1 request headers (0 if NULL). */
    u64 (*now_us)(void *ctx);
};

struct attest_engine {
    bool ak_ready;
    u32 ak_handle;
    u8 ak_spki[ATTEST_AK_SPKI_LEN];
    u8 ak_hash[32];

    /* EL2-owned SKS identity keybag handle + ref-key blob for oska(9,2). */
    bool sep_ready;
    u32 sks_keybag_handle;
    u32 sks_envelope_ver;
    const u8 *el2_refkey;
    size_t el2_refkey_len;

    /* Optional caller-supplied EL2 scratch buffer for SKS OOL framing (avoids carving bundle_out).
     */
    u8 *ool_scratch;
    size_t ool_scratch_cap;

    const struct attest_engine_ops *ops;
    void *ops_ctx;
};

/* Encodes an uncompressed P-256 (x, y) point into exact 91-byte DER SubjectPublicKeyInfo. */
int attest_engine_build_p256_spki(const u8 *x, size_t x_len, const u8 *y, size_t y_len,
                                  u8 spki_out[ATTEST_AK_SPKI_LEN]);

/*
 * Initializes the EL2 attestation engine. If create_ak is true, issues TPM2_CreatePrimary
 * at Locality 3 to provision a non-exportable restricted P-256 ECDSA AK inside EL2.
 */
int attest_engine_init(struct attest_engine *eng, const struct attest_engine_ops *ops,
                       void *ops_ctx, bool create_ak);

/*
 * Configures the EL2-owned SKS keybag handle and ref-key record used for EL2-originated
 * oska(9,2) device proofs.
 */
void attest_engine_set_sep_key(struct attest_engine *eng, u32 keybag_handle, const u8 *refkey,
                               size_t refkey_len);

/*
 * Reads the 13 #89 SHA-256 PCRs (0..7, 9..12, 14) at Locality 3, enforcing an unchanged
 * pcrUpdateCounter across the two TPM2_PCR_Read calls.
 */
int attest_engine_read_pcrs(struct attest_engine *eng, u8 pcrs_out[ATTEST_PCR_COUNT][32]);

/*
 * Issues TPM2_Quote at Locality 3 with qualifyingData = nonce and #89 PCR selection,
 * verifies extraData == nonce and pcrDigest == expected_pcr_digest, and extracts raw
 * TPMS_ATTEST (no TPM2B prefix) + TPMT_SIGNATURE.
 */
int attest_engine_quote(struct attest_engine *eng, const u8 nonce[ATTEST_NONCE_LEN],
                        const u8 expected_pcr_digest[32], u8 *tpms_out, u32 tpms_cap,
                        u32 *tpms_len_out, u8 *sig_out, u32 sig_cap, u32 *sig_len_out);

struct attest_engine_tx {
    u8 tpms[ATTEST_TPMS_MAX];
    u8 sig[ATTEST_SIG_MAX];
    u32 tpms_len;
    u32 sig_len;
};

/*
 * Builds a canonical key-sorted SKS V1 PERFORM_OP OOL image for ephemeral EL2 ref-key creation
 * ("o"="oc", "bc"=9, "kt"=5 for envelope v2 Variant5 or "kt"=4 for envelope v3 Sepos13) matching
 * drivers/soc/apple/refkey.rs.
 */
int attest_engine_build_create_refkey_ool(u32 keybag_handle, u32 envelope_ver, u8 *ool_out,
                                          size_t ool_cap, size_t *ool_len_out);

/* Same as attest_engine_build_create_refkey_ool(), stamped with eng->ops->now_us(). */
int attest_engine_build_create_refkey_ool_for_eng(struct attest_engine *eng, u32 keybag_handle,
                                                  u32 envelope_ver, u8 *ool_out, size_t ool_cap,
                                                  size_t *ool_len_out);

/*
 * Validates an asynchronously provisioned DER SET ref-key in refkey_buf and arms eng->sep_ready.
 * Wipes refkey_buf and fails closed on any error.
 */
int attest_engine_finish_provision_refkey(struct attest_engine *eng, u32 keybag_handle,
                                          u32 envelope_ver, u8 *refkey_buf, size_t refkey_cap,
                                          size_t rk_len);

/*
 * Provisions an EL2-owned ephemeral SEP ref-key via sep_oska_exec() into caller-supplied EL2 RAM
 * (refkey_buf), validates that the returned blob is a single canonical DER SET (0x31), and arms
 * eng->sep_ready on success. Fails closed and wipes refkey_buf on any error.
 */
int attest_engine_provision_refkey(struct attest_engine *eng, u32 keybag_handle, u32 envelope_ver,
                                   u8 *refkey_buf, size_t refkey_cap);

/*
 * Builds a canonical key-sorted SKS V1 PERFORM_OP OOL image for oska(DAK=9, gen=2) matching
 * drivers/soc/apple/{image,der,refkey}.rs:
 *   - 16-byte truncated SHA-256 header digest over hdr[0x10..0x48] || body
 *   - body: variant(0), SKS_CLIENT_ID ("LINUXSKS"), keybag_handle, envelope(2), DER blob + pad
 *   - DER SET OF SEQUENCE sorted by key: "o"="oska", "rk"=<raw DER refkey>, "salt"=d, "skg"=2,
 *     "skt"=9 (strictly placing 32-byte d in "salt", never SKS "d").
 */
int attest_engine_build_oska_dak_ool(u32 keybag_handle, const u8 *refkey, size_t refkey_len,
                                     const u8 binding_d[32], u8 *ool_out, size_t ool_cap,
                                     size_t *ool_len_out);

/*
 * Parses an SKS PERFORM_OP outbound response image (header_size + body: i32 op_status + u32 len +
 * DER attestation blob). Returns 0 if op_status == 0 and the DER blob is non-empty and in-bounds.
 */
int attest_engine_parse_sks_reply(const u8 *img, size_t img_len, const u8 **blob_out,
                                  size_t *blob_len_out);

/*
 * Non-blocking #89 steps:
 *   - prepare_oska(): reads 13 PCRs, computes d, runs TPM2_Quote into tx_out, and builds the
 *     EL2 oska(9,2) OOL image into ool_out without touching SEP.
 *   - finish_bundle(): packs and validates the 3-part bundle once SEP returns dev_cert.
 */
s64 attest_engine_prepare_oska(struct attest_engine *eng, const u8 nonce[ATTEST_NONCE_LEN],
                               struct attest_engine_tx *tx_out, u8 *ool_out, size_t ool_cap,
                               size_t *ool_len_out);
s64 attest_engine_finish_bundle(const struct attest_engine_tx *tx, const u8 *dev_cert,
                                size_t dev_len, u8 *bundle_out, u32 bundle_cap,
                                u32 *bundle_len_out);

/*
 * Executes one complete #89 bound attestation transaction:
 *   1. Reads 13 PCRs -> computes composite P and binding d = H(D || N || K || P).
 *   2. Quotes with AK over N and verifies extraData == N and pcrDigest == P.
 *   3. Issues EL2-originated SEP SKS oska(9,2) with salt = d.
 *   4. Packs and self-validates the #89 bundle (len1 || len2 || len3 || tpms || sig || dev_cert).
 */
s64 attest_engine_run(struct attest_engine *eng, const u8 nonce[ATTEST_NONCE_LEN], u8 *bundle_out,
                      u32 bundle_cap, u32 *bundle_len_out);

#endif
