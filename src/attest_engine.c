/* SPDX-License-Identifier: MIT */
/*
 * EL2 attestation execution engine for aurora-platform#89:
 * TPM 2.0 Locality-3 AK/PCR/Quote marshaller + EL2-originated SEP oska(9,2) builder.
 */

#include "attest_engine.h"
#include "attest_sep_gate.h"

#ifdef ATTEST_MONITOR_HOST
#include <string.h>
#else
#include "string.h"
#endif

#ifdef ATTEST_USE_AURA_SHA256
void aura_sha256(const void *data, size_t size, u8 digest[32]);
#else
#include "sha256.h"
#endif

static void eng_sha256(const void *data, size_t len, u8 out[32])
{
#ifdef ATTEST_USE_AURA_SHA256
    aura_sha256(data, len, out);
#else
    sha256(data, (u64)len, out);
#endif
}

static void wr_be16(u8 *p, u16 v)
{
    p[0] = (u8)(v >> 8);
    p[1] = (u8)v;
}

static void wr_be32(u8 *p, u32 v)
{
    p[0] = (u8)(v >> 24);
    p[1] = (u8)(v >> 16);
    p[2] = (u8)(v >> 8);
    p[3] = (u8)v;
}

static u16 rd_be16(const u8 *p)
{
    return ((u16)p[0] << 8) | (u16)p[1];
}

static u32 rd_be32(const u8 *p)
{
    return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | (u32)p[3];
}

static u32 rd_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static void wr_le32(u8 *p, u32 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
    p[2] = (u8)((v >> 16) & 0xffU);
    p[3] = (u8)((v >> 24) & 0xffU);
}

static void wr_le64(u8 *p, u64 v)
{
    wr_le32(p, (u32)(v & 0xffffffffULL));
    wr_le32(p + 4, (u32)(v >> 32));
}

/* Exact 27-byte ASN.1 DER SubjectPublicKeyInfo prefix for NIST P-256 uncompressed point. */
static const u8 p256_spki_prefix[27] = {
    0x30, 0x59, 0x30, 0x13, 0x06, 0x07, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x02, 0x01, 0x06,
    0x08, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x03, 0x01, 0x07, 0x03, 0x42, 0x00, 0x04,
};

/* Exact #89 TPML_PCR_SELECTION: count=1, alg=SHA256(0x000b), size=3, bits 0..7,9..12,14. */
static const u8 pcr_select_89[10] = {0x00, 0x00, 0x00, 0x01, 0x00, 0x0b, 0x03, 0xff, 0x5e, 0x00};

/* Empty PWAP authorization session (9 bytes). */
static const u8 pwap_empty[9] = {0x40, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00};

int attest_engine_build_p256_spki(const u8 *x, size_t x_len, const u8 *y, size_t y_len,
                                  u8 spki_out[ATTEST_AK_SPKI_LEN])
{
    if (!x || !y || !spki_out || x_len == 0 || x_len > 32 || y_len == 0 || y_len > 32)
        return -1;
    memcpy(spki_out, p256_spki_prefix, sizeof(p256_spki_prefix));
    memset(spki_out + 27, 0, 64);
    memcpy(spki_out + 27 + (32 - x_len), x, x_len);
    memcpy(spki_out + 59 + (32 - y_len), y, y_len);
    return 0;
}

/* Parses TPM2_CreatePrimary outPublic (TPM2B_PUBLIC) and builds the 91-byte DER SPKI. */
static int parse_ecc_p256_public(const u8 *pub, size_t len, u8 spki_out[ATTEST_AK_SPKI_LEN])
{
    size_t pos = 0;
    if (len < 10)
        return -1;
    u16 type = rd_be16(pub + pos);
    pos += 2;
    u16 name_alg = rd_be16(pub + pos);
    pos += 2;
    pos += 4; /* objectAttributes */
    if (type != ATTEST_TPM_ALG_ECC || name_alg != ATTEST_TPM_ALG_SHA256)
        return -1;
    if (pos + 2 > len)
        return -1;
    u16 auth_len = rd_be16(pub + pos);
    pos += 2;
    if (auth_len > len - pos)
        return -1;
    pos += auth_len;

    /* TPMS_ECC_PARMS: symmetric(alg=NULL=2B), scheme(ECDSA=2B + hashAlg=2B), curve(2B), kdf(2B). */
    if (pos + 10 > len)
        return -1;
    u16 sym = rd_be16(pub + pos);
    pos += 2;
    if (sym != ATTEST_TPM_ALG_NULL)
        return -1;
    u16 scheme = rd_be16(pub + pos);
    pos += 2;
    if (scheme != ATTEST_TPM_ALG_ECDSA)
        return -1;
    u16 scheme_hash = rd_be16(pub + pos);
    pos += 2;
    if (scheme_hash != ATTEST_TPM_ALG_SHA256)
        return -1;
    u16 curve = rd_be16(pub + pos);
    pos += 2;
    if (curve != ATTEST_TPM_ECC_NIST_P256)
        return -1;
    u16 kdf = rd_be16(pub + pos);
    pos += 2;
    if (kdf != ATTEST_TPM_ALG_NULL)
        return -1;

    /* TPMS_ECC_POINT: TPM2B x || TPM2B y. */
    if (pos + 2 > len)
        return -1;
    u16 x_len = rd_be16(pub + pos);
    pos += 2;
    if (x_len == 0 || x_len > 32 || x_len > len - pos)
        return -1;
    const u8 *x_ptr = pub + pos;
    pos += x_len;

    if (pos + 2 > len)
        return -1;
    u16 y_len = rd_be16(pub + pos);
    pos += 2;
    if (y_len == 0 || y_len > 32 || y_len > len - pos)
        return -1;
    const u8 *y_ptr = pub + pos;
    pos += y_len;
    if (pos != len)
        return -1;

    return attest_engine_build_p256_spki(x_ptr, x_len, y_ptr, y_len, spki_out);
}

static int tpm2_create_ak(struct attest_engine *eng)
{
    u8 cmd[128];
    u8 rsp[512];
    size_t pos = 0;

    /* Header (10 B) + primaryHandle (4 B) + authSize (4 B) + PWAP (9 B). */
    wr_be16(cmd + pos, 0x8002U); /* TPM_ST_SESSIONS */
    pos += 2;
    pos += 4;                        /* commandSize filled at end */
    wr_be32(cmd + pos, 0x00000131U); /* TPM_CC_CreatePrimary */
    pos += 4;
    wr_be32(cmd + pos, ATTEST_TPM_RH_ENDORSE);
    pos += 4;
    wr_be32(cmd + pos, sizeof(pwap_empty));
    pos += 4;
    memcpy(cmd + pos, pwap_empty, sizeof(pwap_empty));
    pos += sizeof(pwap_empty);

    /* inSensitive (TPM2B_SENSITIVE_CREATE: 4 zero bytes). */
    wr_be16(cmd + pos, 4U);
    pos += 2;
    wr_be16(cmd + pos, 0U); /* userAuth */
    pos += 2;
    wr_be16(cmd + pos, 0U); /* data */
    pos += 2;

    /* inPublic (TPM2B_PUBLIC: 24-byte non-exportable restricted P-256 ECDSA AK). */
    wr_be16(cmd + pos, 24U);
    pos += 2;
    wr_be16(cmd + pos, ATTEST_TPM_ALG_ECC);
    pos += 2;
    wr_be16(cmd + pos, ATTEST_TPM_ALG_SHA256);
    pos += 2;
    /* fixedTPM|fixedParent|sensitiveDataOrigin|userWithAuth|restricted|sign */
    wr_be32(cmd + pos, 0x00050072U);
    pos += 4;
    wr_be16(cmd + pos, 0U); /* authPolicy */
    pos += 2;
    wr_be16(cmd + pos, ATTEST_TPM_ALG_NULL); /* symmetric */
    pos += 2;
    wr_be16(cmd + pos, ATTEST_TPM_ALG_ECDSA); /* scheme */
    pos += 2;
    wr_be16(cmd + pos, ATTEST_TPM_ALG_SHA256); /* scheme hashAlg */
    pos += 2;
    wr_be16(cmd + pos, ATTEST_TPM_ECC_NIST_P256);
    pos += 2;
    wr_be16(cmd + pos, ATTEST_TPM_ALG_NULL); /* kdf */
    pos += 2;
    wr_be16(cmd + pos, 0U); /* unique.x */
    pos += 2;
    wr_be16(cmd + pos, 0U); /* unique.y */
    pos += 2;

    /* outsideInfo (empty) + creationPCR (count = 0). */
    wr_be16(cmd + pos, 0U);
    pos += 2;
    wr_be32(cmd + pos, 0U);
    pos += 4;
    wr_be32(cmd + 2, (u32)pos);

    size_t rsp_len = 0;
    if (eng->ops->tpm_exec(eng->ops_ctx, ATTEST_TPM_LOCALITY_EL2, cmd, pos, rsp, sizeof(rsp),
                           &rsp_len) != 0)
        return -1;
    /* Header(10) + objectHandle(4) + parameterSize(4) + outPublic.size(2). */
    if (rsp_len < 20 || rd_be32(rsp + 6) != 0)
        return -1;
    u32 handle = rd_be32(rsp + 10);
    u32 param_sz = rd_be32(rsp + 14);
    if (param_sz > rsp_len - 18 || param_sz < 2)
        return -1;
    u16 pub_len = rd_be16(rsp + 18);
    if (pub_len == 0 || (size_t)pub_len > param_sz - 2)
        return -1;
    if (parse_ecc_p256_public(rsp + 20, pub_len, eng->ak_spki) != 0)
        return -1;

    eng->ak_handle = handle;
    eng_sha256(eng->ak_spki, ATTEST_AK_SPKI_LEN, eng->ak_hash);
    eng->ak_ready = true;
    return 0;
}

int attest_engine_init(struct attest_engine *eng, const struct attest_engine_ops *ops,
                       void *ops_ctx, bool create_ak)
{
    if (!eng || !ops || !ops->tpm_exec)
        return -1;
    memset(eng, 0, sizeof(*eng));
    eng->ops = ops;
    eng->ops_ctx = ops_ctx;
    if (create_ak && tpm2_create_ak(eng) != 0)
        return -1;
    return 0;
}

void attest_engine_set_sep_key(struct attest_engine *eng, u32 keybag_handle, const u8 *refkey,
                               size_t refkey_len)
{
    if (!eng)
        return;
    if (!refkey || refkey_len == 0 || refkey_len > 2048) {
        eng->sep_ready = false;
        eng->el2_refkey = NULL;
        eng->el2_refkey_len = 0;
        return;
    }
    eng->sks_keybag_handle = keybag_handle;
    eng->el2_refkey = refkey;
    eng->el2_refkey_len = refkey_len;
    eng->sep_ready = (eng->ops && eng->ops->sep_oska_exec != NULL);
}

static int tpm2_pcr_read_batch(struct attest_engine *eng, u8 mask0, u8 mask1, u8 mask2,
                               u32 want_count, u32 *counter_out, u8 out_digests[][32])
{
    u8 cmd[20];
    u8 rsp[400];

    wr_be16(cmd + 0, 0x8001U); /* TPM_ST_NO_SESSIONS */
    wr_be32(cmd + 2, sizeof(cmd));
    wr_be32(cmd + 6, 0x0000017eU); /* TPM_CC_PCR_Read */
    wr_be32(cmd + 10, 1U);         /* count = 1 */
    wr_be16(cmd + 14, ATTEST_TPM_ALG_SHA256);
    cmd[16] = 3U;
    cmd[17] = mask0;
    cmd[18] = mask1;
    cmd[19] = mask2;

    size_t rsp_len = 0;
    if (eng->ops->tpm_exec(eng->ops_ctx, ATTEST_TPM_LOCALITY_EL2, cmd, sizeof(cmd), rsp,
                           sizeof(rsp), &rsp_len) != 0)
        return -1;
    /* Header(10) + updateCounter(4) + pcrSelectionOut(10) + digestCount(4). */
    if (rsp_len < 28 || rd_be32(rsp + 6) != 0)
        return -1;
    *counter_out = rd_be32(rsp + 10);
    if (rd_be32(rsp + 14) != 1U || rd_be16(rsp + 18) != ATTEST_TPM_ALG_SHA256 || rsp[20] != 3U ||
        rsp[21] != mask0 || rsp[22] != mask1 || rsp[23] != mask2)
        return -1;
    u32 dcount = rd_be32(rsp + 24);
    if (dcount != want_count)
        return -1;

    size_t pos = 28;
    for (u32 i = 0; i < want_count; i++) {
        if (pos + 34 > rsp_len)
            return -1;
        if (rd_be16(rsp + pos) != 32U)
            return -1;
        pos += 2;
        memcpy(out_digests[i], rsp + pos, 32);
        pos += 32;
    }
    return pos == rsp_len ? 0 : -1;
}

int attest_engine_read_pcrs(struct attest_engine *eng, u8 pcrs_out[ATTEST_PCR_COUNT][32])
{
    if (!eng || !eng->ops || !eng->ops->tpm_exec || !pcrs_out)
        return -1;

    u32 cnt1 = 0, cnt2 = 0;
    /* Batch 1: PCRs 0..7 (8 digests). Batch 2: PCRs 9, 10, 11, 12, 14 (5 digests). */
    if (tpm2_pcr_read_batch(eng, 0xffU, 0x00U, 0x00U, 8U, &cnt1, &pcrs_out[0]) != 0)
        return -1;
    if (tpm2_pcr_read_batch(eng, 0x00U, 0x5eU, 0x00U, 5U, &cnt2, &pcrs_out[8]) != 0)
        return -1;
    if (cnt1 != cnt2)
        return -1;
    return 0;
}

/* Validates TPMS_ATTEST wire structure against nonce N, #89 PCR selection, and composite P. */
static bool verify_tpms_attest(const u8 *msg, u32 len, const u8 nonce[ATTEST_NONCE_LEN],
                               const u8 expected_pcr_digest[32])
{
    u32 pos = 0;
    if (len < 10 || rd_be32(msg + 0) != 0xff544347U || rd_be16(msg + 4) != 0x8018U)
        return false;
    pos = 6;

    /* qualifiedSigner (TPM2B_NAME) */
    if (pos + 2 > len)
        return false;
    u16 qlen = rd_be16(msg + pos);
    pos += 2;
    if (qlen > len - pos)
        return false;
    pos += qlen;

    /* extraData == N (32 bytes) */
    if (pos + 2 > len)
        return false;
    u16 elen = rd_be16(msg + pos);
    pos += 2;
    if (elen != ATTEST_NONCE_LEN || elen > len - pos)
        return false;
    if (memcmp(msg + pos, nonce, ATTEST_NONCE_LEN) != 0)
        return false;
    pos += elen;

    /* clockInfo (17 B) + firmwareVersion (8 B) = 25 B */
    if (25U > len - pos)
        return false;
    pos += 25U;

    /* pcrSelect (exact 10-byte #89 selection) */
    if (sizeof(pcr_select_89) > len - pos ||
        memcmp(msg + pos, pcr_select_89, sizeof(pcr_select_89)) != 0)
        return false;
    pos += sizeof(pcr_select_89);

    /* pcrDigest == P (32 bytes), exact end of TPMS_ATTEST */
    if (pos + 34U != len || rd_be16(msg + pos) != 32U)
        return false;
    pos += 2;
    return memcmp(msg + pos, expected_pcr_digest, 32) == 0;
}

int attest_engine_quote(struct attest_engine *eng, const u8 nonce[ATTEST_NONCE_LEN],
                        const u8 expected_pcr_digest[32], u8 *tpms_out, u32 tpms_cap,
                        u32 *tpms_len_out, u8 *sig_out, u32 sig_cap, u32 *sig_len_out)
{
    if (!eng || !eng->ak_ready || !eng->ops || !eng->ops->tpm_exec || !nonce ||
        !expected_pcr_digest || !tpms_out || !tpms_len_out || !sig_out || !sig_len_out)
        return -1;

    u8 cmd[96];
    u8 rsp[ATTEST_TPM_RSP_MAX];
    size_t pos = 0;

    wr_be16(cmd + pos, 0x8002U); /* TPM_ST_SESSIONS */
    pos += 2;
    pos += 4;                        /* commandSize filled at end */
    wr_be32(cmd + pos, 0x00000158U); /* TPM_CC_Quote */
    pos += 4;
    wr_be32(cmd + pos, eng->ak_handle);
    pos += 4;
    wr_be32(cmd + pos, sizeof(pwap_empty));
    pos += 4;
    memcpy(cmd + pos, pwap_empty, sizeof(pwap_empty));
    pos += sizeof(pwap_empty);

    /* qualifyingData (TPM2B_DATA: 32 bytes = N). */
    wr_be16(cmd + pos, ATTEST_NONCE_LEN);
    pos += 2;
    memcpy(cmd + pos, nonce, ATTEST_NONCE_LEN);
    pos += ATTEST_NONCE_LEN;

    /* inScheme = TPM_ALG_NULL (uses AK's restricted ECDSA-SHA256 scheme). */
    wr_be16(cmd + pos, ATTEST_TPM_ALG_NULL);
    pos += 2;

    /* PCRselect = exact #89 selection (10 bytes). */
    memcpy(cmd + pos, pcr_select_89, sizeof(pcr_select_89));
    pos += sizeof(pcr_select_89);
    wr_be32(cmd + 2, (u32)pos);

    /*
     * Freestanding TPM2 implementations may return TPM_RC_RETRY (0x922) as a
     * 10-byte TPM_ST_NO_SESSIONS response on the first TPM2_Quote after boot.
     * Retry only that exact 10-byte response with the identical command buffer,
     * nonce, PCR selection, and EL2 locality, capped at 5 total submissions.
     */
    size_t rsp_len = 0;
    for (unsigned attempt = 0; attempt < 5; ++attempt) {
        rsp_len = 0;
        if (eng->ops->tpm_exec(eng->ops_ctx, ATTEST_TPM_LOCALITY_EL2, cmd, pos, rsp, sizeof(rsp),
                               &rsp_len) != 0)
            return -1;
        if (rsp_len != 10 || rd_be16(rsp) != 0x8001U || rd_be32(rsp + 2) != 10 ||
            rd_be32(rsp + 6) != 0x922U)
            break;
    }
    /* Header(10) + parameterSize(4) + quoted.size(2). */
    if (rsp_len < 16 || rd_be16(rsp) != 0x8002U || rd_be32(rsp + 2) != rsp_len ||
        rd_be32(rsp + 6) != 0)
        return -1;
    u32 param_sz = rd_be32(rsp + 10);
    if (param_sz > rsp_len - 14 || param_sz < 10)
        return -1;

    const u8 *p = rsp + 14;
    u32 rem = param_sz;
    u16 quoted_len = rd_be16(p);
    p += 2;
    rem -= 2;
    if (quoted_len == 0 || quoted_len > ATTEST_TPMS_MAX || quoted_len > tpms_cap ||
        quoted_len > rem)
        return -1;
    if (!verify_tpms_attest(p, quoted_len, nonce, expected_pcr_digest))
        return -1;
    memcpy(tpms_out, p, quoted_len);
    *tpms_len_out = quoted_len;
    p += quoted_len;
    rem -= quoted_len;

    /* Parse TPMT_SIGNATURE: sigAlg(0x0018) || hashAlg(0x000b) || TPM2B r || TPM2B s. */
    if (rem < 8)
        return -1;
    if (rd_be16(p) != ATTEST_TPM_ALG_ECDSA || rd_be16(p + 2) != ATTEST_TPM_ALG_SHA256)
        return -1;
    u16 r_len = rd_be16(p + 4);
    if (r_len == 0 || r_len > 32 || (u32)(6 + r_len + 2) > rem)
        return -1;
    u16 s_len = rd_be16(p + 6 + r_len);
    if (s_len == 0 || s_len > 32)
        return -1;
    u32 sig_total = 4U + 2U + (u32)r_len + 2U + (u32)s_len;
    if (sig_total != rem || sig_total > ATTEST_SIG_MAX || sig_total > sig_cap)
        return -1;
    memcpy(sig_out, p, sig_total);
    *sig_len_out = sig_total;
    return 0;
}

/* ---- Canonical DER encoder helpers for SKS oska(9,2) ---- */

static size_t der_len_bytes(size_t n)
{
    if (n < 0x80U)
        return 1;
    if (n <= 0xffU)
        return 2;
    return 3;
}

static size_t der_wr_len(u8 *p, size_t n)
{
    if (n < 0x80U) {
        p[0] = (u8)n;
        return 1;
    }
    if (n <= 0xffU) {
        p[0] = 0x81;
        p[1] = (u8)n;
        return 2;
    }
    p[0] = 0x82;
    p[1] = (u8)(n >> 8);
    p[2] = (u8)(n & 0xffU);
    return 3;
}

static size_t der_wr_tlv(u8 *p, u8 tag, const u8 *val, size_t vlen)
{
    size_t pos = 0;
    p[pos++] = tag;
    pos += der_wr_len(p + pos, vlen);
    if (vlen)
        memcpy(p + pos, val, vlen);
    return pos + vlen;
}

static size_t der_wr_kv_pair(u8 *p, const char *key, u8 vtag, const u8 *val, size_t vlen)
{
    size_t klen = strlen(key);
    size_t inner = (1 + der_len_bytes(klen) + klen) + (1 + der_len_bytes(vlen) + vlen);
    size_t pos = 0;
    p[pos++] = 0x30; /* SEQUENCE */
    pos += der_wr_len(p + pos, inner);
    pos += der_wr_tlv(p + pos, 0x0c, (const u8 *)key, klen); /* UTF8String key */
    pos += der_wr_tlv(p + pos, vtag, val, vlen);
    return pos;
}

/* Writes SEQUENCE { UTF8String(key), raw_der_value } (used for "rk" RefKeyValue::Der). */
static size_t der_wr_kv_der(u8 *p, const char *key, const u8 *raw_der, size_t der_len)
{
    size_t klen = strlen(key);
    size_t inner = (1 + der_len_bytes(klen) + klen) + der_len;
    size_t pos = 0;
    p[pos++] = 0x30; /* SEQUENCE */
    pos += der_wr_len(p + pos, inner);
    pos += der_wr_tlv(p + pos, 0x0c, (const u8 *)key, klen);
    memcpy(p + pos, raw_der, der_len);
    return pos + der_len;
}

/* Minimal DER single-TLV framing check for a raw ref-key record passed to "rk". */
static bool der_single_tlv_exact(const u8 *buf, size_t len)
{
    if (!buf || len < 2 || (buf[0] & 0x1fU) == 0x1fU)
        return false;
    size_t pos = 1;
    u8 b = buf[pos++];
    size_t vlen = 0;
    if ((b & 0x80U) == 0) {
        vlen = b;
    } else {
        u8 nb = b & 0x7fU;
        if (nb == 0 || nb > 3 || pos + nb > len || buf[pos] == 0)
            return false;
        for (u8 i = 0; i < nb; i++)
            vlen = (vlen << 8) | buf[pos++];
        if (vlen < 128)
            return false;
    }
    return pos + vlen == len;
}

#define ATTEST_SKS_CLIENT_ID       0x4c494e5558534b53ULL /* "LINUXSKS" */
#define ATTEST_SKS_REFKEY_ENVELOPE 2U
#define ATTEST_SKS_HDR_DIGEST_FROM 0x14U /* 4 + 0x10 (OFF_VERSION) */
#define ATTEST_SKS_HDR_TS_OFF      0x18U /* 4 + 0x14 (OFF_TIMESTAMP) */
#define ATTEST_SKS_HDR_TRAILER_OFF 0x4cU /* 4 + 0x48 (OFF_TRAILER) */
#define ATTEST_SKS_HDR_DIGEST_HEAD (ATTEST_SKS_HDR_TRAILER_OFF - ATTEST_SKS_HDR_DIGEST_FROM)

static int sks_seal_perform_op_ool(u32 keybag_handle, u32 envelope_ver, u64 timestamp_us,
                                   size_t der_total, u8 *ool_out, size_t ool_total,
                                   size_t *ool_len_out)
{
    wr_le32(ool_out + 0, ATTEST_SKS_IMAGE_HEADER_SIZE);
    wr_le32(ool_out + ATTEST_SKS_IMAGE_OFF_VERSION, 1U);
    wr_le64(ool_out + ATTEST_SKS_HDR_TS_OFF, timestamp_us);
    u8 *body = ool_out + ATTEST_SKS_IMAGE_HEADER_WIRE;
    wr_le32(body + 0, 0U); /* variant */
    wr_le64(body + 4, ATTEST_SKS_CLIENT_ID);
    wr_le32(body + 12, keybag_handle);
    wr_le32(body + 16, envelope_ver);
    wr_le32(body + 20, (u32)der_total);

    /* Compute V1 SKS image digest: first 16 bytes of SHA-256(hdr[0x10..0x48] || body) in-place
     * by temporarily shifting the 56-byte head across the 8-byte zero trailer (zero extra RAM). */
    u8 hdr_digest[32];
    memmove(ool_out + ATTEST_SKS_HDR_DIGEST_FROM + 8, ool_out + ATTEST_SKS_HDR_DIGEST_FROM,
            ATTEST_SKS_HDR_DIGEST_HEAD);
    eng_sha256(ool_out + ATTEST_SKS_HDR_DIGEST_FROM + 8,
               ool_total - (ATTEST_SKS_HDR_DIGEST_FROM + 8), hdr_digest);
    memmove(ool_out + ATTEST_SKS_HDR_DIGEST_FROM, ool_out + ATTEST_SKS_HDR_DIGEST_FROM + 8,
            ATTEST_SKS_HDR_DIGEST_HEAD);
    memset(ool_out + ATTEST_SKS_HDR_TRAILER_OFF, 0, 8);
    memcpy(ool_out + 4, hdr_digest, 16);

    *ool_len_out = ool_total;
    return 0;
}

static int build_create_refkey_ool_ts(u32 keybag_handle, u32 envelope_ver, u64 timestamp_us,
                                      u8 *ool_out, size_t ool_cap, size_t *ool_len_out)
{
    if (!ool_out || !ool_len_out || (envelope_ver != 2U && envelope_ver != 3U))
        return -1;

    static const u8 op_oc[2] = {'o', 'c'};
    static const u8 val_bc[1] = {9U};
    u8 val_kt[1] = {(u8)(envelope_ver == 3U ? 4U : 5U)};

    /* Canonical lexicographical order matching drivers/soc/apple/refkey.rs: "bc", "kt", "o". */
    const size_t set_inner = 9U + 9U + 9U;
    const size_t der_total = 2U + set_inner;
    const size_t pad = ((size_t)0 - der_total) & 3U;
    const size_t ool_total =
        ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN + der_total + pad;
    if (ool_total > ool_cap)
        return -1;

    memset(ool_out, 0, ool_total);
    u8 *der = ool_out + ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN;
    size_t pos = 0;
    der[pos++] = 0x31; /* SET */
    pos += der_wr_len(der + pos, set_inner);
    pos += der_wr_kv_pair(der + pos, "bc", 0x02, val_bc, sizeof(val_bc));
    pos += der_wr_kv_pair(der + pos, "kt", 0x02, val_kt, sizeof(val_kt));
    pos += der_wr_kv_pair(der + pos, "o", 0x0c, op_oc, sizeof(op_oc));
    if (pos != der_total)
        return -1;

    return sks_seal_perform_op_ool(keybag_handle, envelope_ver, timestamp_us, der_total, ool_out,
                                   ool_total, ool_len_out);
}

int attest_engine_build_create_refkey_ool(u32 keybag_handle, u32 envelope_ver, u8 *ool_out,
                                          size_t ool_cap, size_t *ool_len_out)
{
    return build_create_refkey_ool_ts(keybag_handle, envelope_ver, 0ULL, ool_out, ool_cap,
                                      ool_len_out);
}

int attest_engine_build_create_refkey_ool_for_eng(struct attest_engine *eng, u32 keybag_handle,
                                                  u32 envelope_ver, u8 *ool_out, size_t ool_cap,
                                                  size_t *ool_len_out)
{
    u64 ts_us = (eng && eng->ops && eng->ops->now_us) ? eng->ops->now_us(eng->ops_ctx) : 0ULL;
    return build_create_refkey_ool_ts(keybag_handle, envelope_ver, ts_us, ool_out, ool_cap,
                                      ool_len_out);
}

int attest_engine_finish_provision_refkey(struct attest_engine *eng, u32 keybag_handle,
                                          u32 envelope_ver, u8 *refkey_buf, size_t refkey_cap,
                                          size_t rk_len)
{
    if (!eng || !refkey_buf || refkey_cap < 2U)
        return -1;
    size_t cap = refkey_cap > 2048U ? 2048U : refkey_cap;
    if (rk_len < 2U || rk_len > cap || refkey_buf[0] != 0x31U ||
        !der_single_tlv_exact(refkey_buf, rk_len)) {
        attest_memzero_explicit(refkey_buf, refkey_cap);
        return -1;
    }
    eng->sks_envelope_ver = envelope_ver;
    attest_engine_set_sep_key(eng, keybag_handle, refkey_buf, rk_len);
    return 0;
}

int attest_engine_provision_refkey(struct attest_engine *eng, u32 keybag_handle, u32 envelope_ver,
                                   u8 *refkey_buf, size_t refkey_cap)
{
    if (!eng || !eng->ops || !eng->ops->sep_oska_exec || !refkey_buf || refkey_cap < 2U)
        return -1;

    u8 ool[160];
    size_t ool_len = 0;
    if (attest_engine_build_create_refkey_ool_for_eng(eng, keybag_handle, envelope_ver, ool,
                                                      sizeof(ool), &ool_len) != 0)
        return -1;

    size_t cap = refkey_cap > 2048U ? 2048U : refkey_cap;
    size_t rk_len = 0;
    int rc = eng->ops->sep_oska_exec(eng->ops_ctx, ool, ool_len, refkey_buf, cap, &rk_len);
    attest_memzero_explicit(ool, sizeof(ool));
    if (rc != 0) {
        attest_memzero_explicit(refkey_buf, refkey_cap);
        return -1;
    }

    return attest_engine_finish_provision_refkey(eng, keybag_handle, envelope_ver, refkey_buf,
                                                 refkey_cap, rk_len);
}

static int build_oska_dak_ool_env(u32 keybag_handle, u32 envelope_ver, u64 timestamp_us,
                                  const u8 *refkey, size_t refkey_len, const u8 binding_d[32],
                                  u8 *ool_out, size_t ool_cap, size_t *ool_len_out)
{
    if (!refkey || refkey_len < 2 || refkey_len > 2048 ||
        !der_single_tlv_exact(refkey, refkey_len) || !binding_d || !ool_out || !ool_len_out)
        return -1;
    if (envelope_ver == 0)
        envelope_ver = ATTEST_SKS_REFKEY_ENVELOPE;

    /* Compute exact inner DER length for keys in strict lexicographical order matching
     * drivers/soc/apple/{der,refkey}.rs: "o", "rk" (raw DER), "salt", "skg", "skt". */
    static const u8 op_oska[4] = {'o', 's', 'k', 'a'};
    static const u8 val_skg[1] = {2U}; /* committed system-key generation */
    static const u8 val_skt[1] = {ATTEST_SEP_SYSKEY_DAK};

    size_t o_pair = 1 + 1 + (1 + 1 + 1) + (1 + 1 + 4); /* 11 B */
    size_t rk_inner = (1 + 1 + 2) + refkey_len;        /* UTF8("rk") + raw DER */
    size_t rk_pair = 1 + der_len_bytes(rk_inner) + rk_inner;
    size_t salt_pair = 1 + 1 + (1 + 1 + 4) + (1 + 1 + 32); /* 42 B */
    size_t skg_pair = 1 + 1 + (1 + 1 + 3) + (1 + 1 + 1);   /* 10 B */
    size_t skt_pair = 1 + 1 + (1 + 1 + 3) + (1 + 1 + 1);   /* 10 B */
    size_t set_inner = o_pair + rk_pair + salt_pair + skg_pair + skt_pair;
    size_t der_total = 1 + der_len_bytes(set_inner) + set_inner;
    size_t pad = ((size_t)0 - der_total) & 3U;
    size_t ool_total =
        ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN + der_total + pad;
    if (ool_total > ool_cap)
        return -1;

    memset(ool_out, 0, ool_total);
    u8 *der = ool_out + ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN;
    size_t pos = 0;
    der[pos++] = 0x31; /* SET */
    pos += der_wr_len(der + pos, set_inner);
    pos += der_wr_kv_pair(der + pos, "o", 0x0c, op_oska, sizeof(op_oska));
    pos += der_wr_kv_der(der + pos, "rk", refkey, refkey_len);
    pos += der_wr_kv_pair(der + pos, "salt", 0x04, binding_d, 32);
    pos += der_wr_kv_pair(der + pos, "skg", 0x02, val_skg, sizeof(val_skg));
    pos += der_wr_kv_pair(der + pos, "skt", 0x02, val_skt, sizeof(val_skt));
    if (pos != der_total)
        return -1;

    return sks_seal_perform_op_ool(keybag_handle, envelope_ver, timestamp_us, der_total, ool_out,
                                   ool_total, ool_len_out);
}

int attest_engine_build_oska_dak_ool(u32 keybag_handle, const u8 *refkey, size_t refkey_len,
                                     const u8 binding_d[32], u8 *ool_out, size_t ool_cap,
                                     size_t *ool_len_out)
{
    return build_oska_dak_ool_env(keybag_handle, ATTEST_SKS_REFKEY_ENVELOPE, 0ULL, refkey,
                                  refkey_len, binding_d, ool_out, ool_cap, ool_len_out);
}

int attest_engine_parse_sks_reply(const u8 *img, size_t img_len, const u8 **blob_out,
                                  size_t *blob_len_out)
{
    if (!img || !blob_out || !blob_len_out || img_len < 4)
        return -1;
    u32 hdr_sz = rd_le32(img + 0);
    if (hdr_sz < 0x14U || hdr_sz > img_len - 4)
        return -1;
    size_t body_off = 4U + (size_t)hdr_sz;
    if (img_len - body_off < 8U)
        return -1;
    const u8 *body = img + body_off;
    size_t body_len = img_len - body_off;
    u32 op_status = rd_le32(body + 0);
    if (op_status != 0)
        return -1;
    u32 blen = rd_le32(body + 4);
    if (blen == 0 || blen > ATTEST_DEVICE_MAX || (size_t)blen > body_len - 8U)
        return -1;
    *blob_out = body + 8;
    *blob_len_out = blen;
    return 0;
}

s64 attest_engine_prepare_oska(struct attest_engine *eng, const u8 nonce[ATTEST_NONCE_LEN],
                               struct attest_engine_tx *tx_out, u8 *ool_out, size_t ool_cap,
                               size_t *ool_len_out)
{
    if (!eng || !nonce || !tx_out || !ool_out || !ool_len_out)
        return ATTEST_ST_BAD_ARGS;
    if (!eng->ak_ready || !eng->sep_ready || !eng->ops || !eng->ops->tpm_exec)
        return ATTEST_ST_PREREQ;

    u8 pcrs[ATTEST_PCR_COUNT][32];
    if (attest_engine_read_pcrs(eng, pcrs) != 0)
        return ATTEST_ST_INTERNAL;

    u8 pcr_composite[32], binding_d[32];
    if (attest_compute_binding_d(nonce, eng->ak_spki, pcrs, NULL, pcr_composite, binding_d) != 0)
        return ATTEST_ST_INTERNAL;

    tx_out->tpms_len = 0;
    tx_out->sig_len = 0;
    if (attest_engine_quote(eng, nonce, pcr_composite, tx_out->tpms, sizeof(tx_out->tpms),
                            &tx_out->tpms_len, tx_out->sig, sizeof(tx_out->sig),
                            &tx_out->sig_len) != 0)
        return ATTEST_ST_INTERNAL;

    u64 ts_us = eng->ops->now_us ? eng->ops->now_us(eng->ops_ctx) : 0ULL;
    if (build_oska_dak_ool_env(eng->sks_keybag_handle, eng->sks_envelope_ver, ts_us,
                               eng->el2_refkey, eng->el2_refkey_len, binding_d, ool_out, ool_cap,
                               ool_len_out) != 0) {
        attest_memzero_explicit(tx_out, sizeof(*tx_out));
        return ATTEST_ST_INTERNAL;
    }
    return ATTEST_ST_OK;
}

s64 attest_engine_finish_bundle(const struct attest_engine_tx *tx, const u8 *dev_cert,
                                size_t dev_len, u8 *bundle_out, u32 bundle_cap,
                                u32 *bundle_len_out)
{
    if (!tx || !dev_cert || !bundle_out || !bundle_len_out)
        return ATTEST_ST_BAD_ARGS;
    if (dev_len == 0 || dev_len > ATTEST_DEVICE_MAX)
        return ATTEST_ST_INTERNAL;

    u32 prefix_len = ATTEST_BUNDLE_HDR_LEN + tx->tpms_len + tx->sig_len;
    u64 total = (u64)prefix_len + dev_len;
    if (total > ATTEST_BUNDLE_MAX || total > (u64)bundle_cap)
        return ATTEST_ST_TOO_LARGE;

    wr_le32(bundle_out + 0, tx->tpms_len);
    wr_le32(bundle_out + 4, tx->sig_len);
    wr_le32(bundle_out + 8, (u32)dev_len);
    memcpy(bundle_out + ATTEST_BUNDLE_HDR_LEN, tx->tpms, tx->tpms_len);
    memcpy(bundle_out + ATTEST_BUNDLE_HDR_LEN + tx->tpms_len, tx->sig, tx->sig_len);
    if (bundle_out + prefix_len != dev_cert)
        memmove(bundle_out + prefix_len, dev_cert, dev_len);

    if (attest_monitor_validate_bundle(bundle_out, (u32)total) != 0) {
        attest_memzero_explicit(bundle_out, (size_t)total);
        return ATTEST_ST_INTERNAL;
    }
    *bundle_len_out = (u32)total;
    return ATTEST_ST_OK;
}

s64 attest_engine_run(struct attest_engine *eng, const u8 nonce[ATTEST_NONCE_LEN], u8 *bundle_out,
                      u32 bundle_cap, u32 *bundle_len_out)
{
    if (!eng || !nonce || !bundle_out || !bundle_len_out)
        return ATTEST_ST_BAD_ARGS;
    if (!eng->ak_ready || !eng->sep_ready || !eng->ops || !eng->ops->tpm_exec ||
        !eng->ops->sep_oska_exec)
        return ATTEST_ST_PREREQ;
    if (bundle_cap < ATTEST_BUNDLE_HDR_LEN + ATTEST_TPMS_MAX + ATTEST_SIG_MAX + 64U)
        return ATTEST_ST_TOO_LARGE;

    u8 pcrs[ATTEST_PCR_COUNT][32];
    if (attest_engine_read_pcrs(eng, pcrs) != 0)
        return ATTEST_ST_INTERNAL;

    u8 pcr_composite[32], binding_d[32];
    if (attest_compute_binding_d(nonce, eng->ak_spki, pcrs, NULL, pcr_composite, binding_d) != 0)
        return ATTEST_ST_INTERNAL;

    u8 tpms[ATTEST_TPMS_MAX];
    u8 sig[ATTEST_SIG_MAX];
    u32 tpms_len = 0, sig_len = 0;
    if (attest_engine_quote(eng, nonce, pcr_composite, tpms, sizeof(tpms), &tpms_len, sig,
                            sizeof(sig), &sig_len) != 0)
        return ATTEST_ST_INTERNAL;

    u32 prefix_len = ATTEST_BUNDLE_HDR_LEN + tpms_len + sig_len;
    if (prefix_len >= bundle_cap)
        return ATTEST_ST_TOO_LARGE;
    u32 dev_cap = bundle_cap - prefix_len;
    if (dev_cap > ATTEST_DEVICE_MAX)
        dev_cap = ATTEST_DEVICE_MAX;

    /* Use caller-supplied EL2 scratch buffer (e.g. sep_shadow) when present; otherwise stage
     * the SKS oska(9,2) OOL request in the tail of bundle_out without overlapping device_cert. */
    u8 *ool_buf;
    size_t ool_cap;
    u32 safe_dev_cap = dev_cap;
    if (eng->ool_scratch && eng->ool_scratch_cap >= 2304U) {
        ool_buf = eng->ool_scratch;
        ool_cap = eng->ool_scratch_cap;
    } else {
        const u32 fallback_cap = 2304U;
        if (prefix_len + fallback_cap >= bundle_cap)
            return ATTEST_ST_TOO_LARGE;
        ool_buf = bundle_out + bundle_cap - fallback_cap;
        ool_cap = fallback_cap;
        u32 avail = (u32)(ool_buf - (bundle_out + prefix_len));
        if (safe_dev_cap > avail)
            safe_dev_cap = avail;
    }

    size_t ool_len = 0;
    u64 ts_us = eng->ops->now_us ? eng->ops->now_us(eng->ops_ctx) : 0ULL;
    if (build_oska_dak_ool_env(eng->sks_keybag_handle, eng->sks_envelope_ver, ts_us,
                               eng->el2_refkey, eng->el2_refkey_len, binding_d, ool_buf, ool_cap,
                               &ool_len) != 0)
        return ATTEST_ST_INTERNAL;

    size_t dev_len = 0;
    int sep_rc = eng->ops->sep_oska_exec(eng->ops_ctx, ool_buf, ool_len, bundle_out + prefix_len,
                                         safe_dev_cap, &dev_len);
    attest_memzero_explicit(ool_buf, ool_len);
    if (sep_rc != 0 || dev_len == 0 || dev_len > ATTEST_DEVICE_MAX)
        return ATTEST_ST_INTERNAL;

    wr_le32(bundle_out + 0, tpms_len);
    wr_le32(bundle_out + 4, sig_len);
    wr_le32(bundle_out + 8, (u32)dev_len);
    memcpy(bundle_out + ATTEST_BUNDLE_HDR_LEN, tpms, tpms_len);
    memcpy(bundle_out + ATTEST_BUNDLE_HDR_LEN + tpms_len, sig, sig_len);

    u32 total = prefix_len + (u32)dev_len;
    if (attest_monitor_validate_bundle(bundle_out, total) != 0) {
        attest_memzero_explicit(bundle_out, total);
        return ATTEST_ST_INTERNAL;
    }
    *bundle_len_out = total;
    return ATTEST_ST_OK;
}
