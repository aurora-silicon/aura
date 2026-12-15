/* SPDX-License-Identifier: MIT */
/*
 * Host unit tests for the Aurora EL2 attestation monitor v1 (src/attest_monitor.c)
 * and the EL2 SEP mediation gate (src/attest_sep_gate.c) under ASan + UBSan.
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "attest_monitor.h"
#include "attest_sep_gate.h"
#include "sha256.h"

static void hex_to_bytes(const char *hex, u8 *out, size_t len)
{
    assert(strlen(hex) == len * 2);
    for (size_t i = 0; i < len; i++) {
        unsigned int byte = 0;
        assert(sscanf(hex + 2 * i, "%2x", &byte) == 1);
        out[i] = (u8)byte;
    }
}

static u16 rd_le16(const u8 *p)
{
    return (u16)p[0] | ((u16)p[1] << 8);
}

static u32 rd_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static u64 rd_le64(const u8 *p)
{
    return (u64)rd_le32(p) | ((u64)rd_le32(p + 4) << 32);
}

static void wr_le16(u8 *p, u16 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
}

static void wr_le32(u8 *p, u32 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
    p[2] = (u8)((v >> 16) & 0xffU);
    p[3] = (u8)((v >> 24) & 0xffU);
}

static void test_binding_vector_89(void)
{
    static const char *spki_hex =
        "3059301306072a8648ce3d020106082a8648ce3d030107034200046b17d1f2e12c4247f8bce6e563a440f27703"
        "7d812deb33a0f4a13945d898c2964fe342e2fe1a7f9b8ee7eb4a7c0f9e162bce33576b315ececbb6406837bf51"
        "f5";
    static const char *want_ak_hex =
        "5cd252fb0ce8932436faf8ccd1040981b89ee4ad6b9fe9e2a2b7e71aacb27cd3";
    static const char *want_comp_hex =
        "f99ae5bd8afc876798109bd03603b945ebd34002f8e4ebfbbad77d835968158e";
    static const char *want_d_hex =
        "4a3b83272c965a453d6ead56aac7297ba6b2b124c188be326dafa76a0168b0ef";

    static const u8 pcr_indices[ATTEST_PCR_COUNT] = {0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 14};

    u8 nonce[ATTEST_NONCE_LEN];
    for (u32 i = 0; i < ATTEST_NONCE_LEN; i++)
        nonce[i] = (u8)i;

    u8 spki[ATTEST_AK_SPKI_LEN];
    hex_to_bytes(spki_hex, spki, sizeof(spki));

    u8 pcrs[ATTEST_PCR_COUNT][ATTEST_SHA256_LEN];
    for (u32 i = 0; i < ATTEST_PCR_COUNT; i++)
        memset(pcrs[i], pcr_indices[i], ATTEST_SHA256_LEN);

    u8 got_ak[32], got_comp[32], got_d[32];
    u8 want_ak[32], want_comp[32], want_d[32];
    hex_to_bytes(want_ak_hex, want_ak, 32);
    hex_to_bytes(want_comp_hex, want_comp, 32);
    hex_to_bytes(want_d_hex, want_d, 32);

    assert(attest_compute_binding_d(nonce, spki, pcrs, got_ak, got_comp, got_d) == 0);
    assert(memcmp(got_ak, want_ak, 32) == 0);
    assert(memcmp(got_comp, want_comp, 32) == 0);
    assert(memcmp(got_d, want_d, 32) == 0);

    u8 bad_spki[ATTEST_AK_SPKI_LEN];
    memcpy(bad_spki, spki, sizeof(spki));
    bad_spki[26] = 0x02;
    assert(attest_compute_binding_d(nonce, bad_spki, pcrs, NULL, NULL, got_d) == -1);
    bad_spki[26] = 0x04;
    bad_spki[0] = 0x31;
    assert(attest_compute_binding_d(nonce, bad_spki, pcrs, NULL, NULL, got_d) == -1);
}

struct mock_backend {
    u64 ticks;
    struct attest_state_snapshot state;
    u32 pending_left;
    bool bump_pcr_during_poll;
    s64 force_poll_status;
    u32 force_oversized_len;
    u32 tpms_len;
    u32 sig_len;
    u32 dev_len;
    u8 last_nonce[ATTEST_NONCE_LEN];
    u64 last_tx_id;
    u32 close_count;
    u64 last_closed_tx;
};

static u64 mock_now(void *ctx)
{
    return ((struct mock_backend *)ctx)->ticks;
}

static void mock_get_state(void *ctx, struct attest_state_snapshot *out)
{
    *out = ((struct mock_backend *)ctx)->state;
}

static s64 mock_begin(void *ctx, u64 tx_id, const u8 nonce[ATTEST_NONCE_LEN],
                      const struct attest_state_snapshot *snap)
{
    struct mock_backend *b = ctx;
    (void)snap;
    b->last_tx_id = tx_id;
    memcpy(b->last_nonce, nonce, ATTEST_NONCE_LEN);
    return ATTEST_ST_OK;
}

static s64 mock_poll(void *ctx, u64 tx_id, u8 *bundle_out, u32 bundle_cap, u32 *bundle_len_out)
{
    struct mock_backend *b = ctx;
    assert(tx_id == b->last_tx_id);
    if (b->pending_left > 0) {
        b->pending_left--;
        return ATTEST_ST_PENDING;
    }
    if (b->force_poll_status != ATTEST_ST_OK)
        return b->force_poll_status;
    if (b->force_oversized_len) {
        *bundle_len_out = b->force_oversized_len;
        return ATTEST_ST_OK;
    }

    u8 *tpms = malloc(b->tpms_len);
    u8 *sig = malloc(b->sig_len);
    u8 *dev = malloc(b->dev_len);
    assert(tpms && sig && dev);
    for (u32 i = 0; i < b->tpms_len; i++)
        tpms[i] = (u8)(0xa0U + (i & 0x1fU));
    for (u32 i = 0; i < b->sig_len; i++)
        sig[i] = (u8)(0x50U + (i & 0x1fU));
    for (u32 i = 0; i < b->dev_len; i++)
        dev[i] = (u8)((i * 37U + 11U) & 0xffU);

    int rc = attest_monitor_pack_bundle(tpms, b->tpms_len, sig, b->sig_len, dev, b->dev_len,
                                        bundle_out, bundle_cap, bundle_len_out);
    free(tpms);
    free(sig);
    free(dev);
    assert(rc == 0);
    if (b->bump_pcr_during_poll) {
        b->bump_pcr_during_poll = false;
        b->state.pcr_gen++;
    }
    return ATTEST_ST_OK;
}

static void mock_close(void *ctx, u64 tx_id)
{
    struct mock_backend *b = ctx;
    b->close_count++;
    b->last_closed_tx = tx_id;
}

static const struct attest_monitor_ops mock_ops = {
    .now_ticks = mock_now,
    .get_state = mock_get_state,
    .begin_collect = mock_begin,
    .poll_collect = mock_poll,
    .close_tx = mock_close,
};

static void prep_begin_page(u8 *bounce, const u8 nonce[32])
{
    memset(bounce, 0, ATTEST_PAGE_SIZE);
    wr_le32(bounce + 0, ATTEST_MAGIC);
    wr_le16(bounce + 4, ATTEST_ABI_VERSION);
    wr_le16(bounce + 6, ATTEST_HDR_LEN);
    memcpy(bounce + 32, nonce, 32);
}

static void test_smccc_lifecycle_and_errors(void)
{
    const u64 ipa = 0x900000000ULL;
    const u64 freq = 24000000ULL;
    u8 *bounce = calloc(1, ATTEST_PAGE_SIZE);
    struct attest_monitor *mon = calloc(1, sizeof(*mon));
    assert(bounce && mon);

    struct mock_backend be = {
        .ticks = 1000,
        .state = {.boot_epoch = 1, .key_gen = 7, .pcr_gen = 3, .prereqs_met = true},
        .pending_left = 2,
        .tpms_len = 128,
        .sig_len = 68,
        .dev_len = 40000,
    };

    assert(attest_monitor_init(mon, ipa + 4096, bounce, freq, 0x100, &mock_ops, &be) == -1);
    assert(attest_monitor_init(mon, ipa, bounce, freq, 0x100, &mock_ops, &be) == 0);

    u64 regs[8] = {0x84000000UL, 0, 0, 0, 0, 0, 0, 0};
    assert(!attest_monitor_call(mon, regs));

    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_INFO;
    regs[1] = 1;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_BAD_ARGS && regs[1] == 0);

    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_INFO;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_OK);
    assert(regs[1] == 1 && regs[2] == 16384 && regs[3] == 66132);

    u8 nonce[32];
    for (u32 i = 0; i < 32; i++)
        nonce[i] = (u8)i;

    u8 zero_nonce[32] = {0};
    prep_begin_page(bounce, zero_nonce);
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_BAD_ARGS);

    prep_begin_page(bounce, nonce);
    bounce[ATTEST_HDR_LEN + 500] = 0x01;
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_BAD_ARGS);

    be.state.prereqs_met = false;
    prep_begin_page(bounce, nonce);
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_PREREQ);
    be.state.prereqs_met = true;

    prep_begin_page(bounce, nonce);
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_OK);
    u64 tx_id = regs[1];
    assert(tx_id == 0x101);

    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_BUSY);

    for (int p = 0; p < 2; p++) {
        memset(regs, 0, sizeof(regs));
        regs[0] = ATTEST_SMC_READ;
        regs[1] = ipa;
        regs[2] = tx_id;
        regs[3] = 0;
        assert(attest_monitor_call(mon, regs));
        assert((s64)regs[0] == ATTEST_ST_PENDING);
    }

    u32 want_total = ATTEST_BUNDLE_HDR_LEN + be.tpms_len + be.sig_len + be.dev_len;
    u8 *assembled = calloc(1, ATTEST_BUNDLE_MAX);
    assert(assembled);
    u32 off = 0, chunks = 0;
    while (off < want_total) {
        memset(bounce, 0xee, ATTEST_PAGE_SIZE);
        memset(regs, 0, sizeof(regs));
        regs[0] = ATTEST_SMC_READ;
        regs[1] = ipa;
        regs[2] = tx_id;
        regs[3] = off;
        assert(attest_monitor_call(mon, regs));
        assert((s64)regs[0] == ATTEST_ST_OK);
        assert(regs[1] == want_total);
        u32 chunk = (u32)regs[2];
        assert(chunk > 0 && chunk <= ATTEST_CHUNK_MAX);
        assert(rd_le32(bounce + 0) == ATTEST_MAGIC);
        assert(rd_le16(bounce + 4) == ATTEST_ABI_VERSION);
        assert(rd_le16(bounce + 6) == ATTEST_HDR_LEN);
        assert(rd_le64(bounce + 8) == tx_id);
        assert(rd_le32(bounce + 16) == want_total);
        assert(rd_le32(bounce + 20) == off);
        assert(rd_le32(bounce + 24) == chunk);
        assert(rd_le32(bounce + 28) == 0);
        assert(memcmp(bounce + 32, nonce, 32) == 0);
        for (u32 z = chunk; z < ATTEST_CHUNK_MAX; z++)
            assert(bounce[ATTEST_HDR_LEN + z] == 0);
        memcpy(assembled + off, bounce + ATTEST_HDR_LEN, chunk);
        off += chunk;
        chunks++;
    }
    assert(chunks == 3);
    assert(attest_monitor_validate_bundle(assembled, want_total) == 0);

    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_READ;
    regs[1] = ipa;
    regs[2] = tx_id;
    regs[3] = want_total;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_BAD_ARGS);

    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_CLOSE;
    regs[1] = tx_id;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_OK);
    assert(be.close_count == 1 && be.last_closed_tx == tx_id);
    for (u32 i = 0; i < want_total; i++)
        assert(mon->tx_bundle[i] == 0);

    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_CLOSE;
    regs[1] = tx_id;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_UNKNOWN_TX);

    /* Expiry >= 30s. */
    prep_begin_page(bounce, nonce);
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    assert(attest_monitor_call(mon, regs));
    u64 tx2 = regs[1];
    be.ticks += ATTEST_TIMEOUT_SECS * freq;
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_READ;
    regs[1] = ipa;
    regs[2] = tx2;
    regs[3] = 0;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_UNKNOWN_TX);
    assert(be.close_count == 2);

    /* PCR generation change triggers STATE_CHANGED. */
    prep_begin_page(bounce, nonce);
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    assert(attest_monitor_call(mon, regs));
    u64 tx3 = regs[1];
    be.state.pcr_gen++;
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_READ;
    regs[1] = ipa;
    regs[2] = tx3;
    regs[3] = 0;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_STATE_CHANGED);
    assert(be.close_count == 3);

    /* PCR generation change mid-poll_collect() MUST also trigger STATE_CHANGED. */
    be.bump_pcr_during_poll = true;
    prep_begin_page(bounce, nonce);
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    assert(attest_monitor_call(mon, regs));
    u64 tx3b = regs[1];
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_READ;
    regs[1] = ipa;
    regs[2] = tx3b;
    regs[3] = 0;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_STATE_CHANGED);
    assert(be.close_count == 4);

    /* Oversized bundle -> TOO_LARGE. */
    be.force_oversized_len = ATTEST_BUNDLE_MAX + 1;
    prep_begin_page(bounce, nonce);
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    assert(attest_monitor_call(mon, regs));
    u64 tx4 = regs[1];
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_READ;
    regs[1] = ipa;
    regs[2] = tx4;
    regs[3] = 0;
    assert(attest_monitor_call(mon, regs));
    assert((s64)regs[0] == ATTEST_ST_TOO_LARGE);
    assert(be.close_count == 5);

    free(assembled);
    free(mon);
    free(bounce);
}

static size_t build_sks_perform_img(const u8 *der, size_t der_len, u8 *out, size_t cap)
{
    size_t pad = ((size_t)0 - der_len) & 3U;
    size_t total = ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN + der_len + pad;
    assert(total <= cap);
    memset(out, 0, total);
    wr_le32(out + 0, ATTEST_SKS_IMAGE_HEADER_SIZE);
    wr_le32(out + 4 + 0x10, 1);
    u8 *body = out + ATTEST_SKS_IMAGE_HEADER_WIRE;
    wr_le32(body + 20, (u32)der_len);
    memcpy(body + ATTEST_SKS_PERFORM_FIXED_LEN, der, der_len);
    return total;
}

static size_t build_der_dict(const char *op, bool has_skt, u32 skt, bool has_skg, u32 skg, u8 *out)
{
    u8 items[256];
    size_t pos = 0;

    if (op) {
        size_t oplen = strlen(op);
        size_t seq_len = (2 + 1) + (2 + oplen);
        items[pos++] = 0x30;
        items[pos++] = (u8)seq_len;
        items[pos++] = 0x0c;
        items[pos++] = 1;
        items[pos++] = 'o';
        items[pos++] = 0x0c;
        items[pos++] = (u8)oplen;
        memcpy(items + pos, op, oplen);
        pos += oplen;
    }
    if (has_skg) {
        items[pos++] = 0x30;
        items[pos++] = 8;
        items[pos++] = 0x0c;
        items[pos++] = 3;
        memcpy(items + pos, "skg", 3);
        pos += 3;
        items[pos++] = 0x02;
        items[pos++] = 1;
        items[pos++] = (u8)skg;
    }
    if (has_skt) {
        items[pos++] = 0x30;
        items[pos++] = 8;
        items[pos++] = 0x0c;
        items[pos++] = 3;
        memcpy(items + pos, "skt", 3);
        pos += 3;
        items[pos++] = 0x02;
        items[pos++] = 1;
        items[pos++] = (u8)skt;
    }

    assert(pos < 128);
    out[0] = 0x31;
    out[1] = (u8)pos;
    memcpy(out + 2, items, pos);
    return pos + 2;
}

struct mock_guest_mem {
    u64 base_iova;
    u8 buf[4096];
    size_t size;
};

static bool mock_read_guest(void *ctx, u64 iova, u8 *dst, size_t len)
{
    struct mock_guest_mem *gm = ctx;
    if (iova < gm->base_iova)
        return false;
    u64 off = iova - gm->base_iova;
    if (off > gm->size || len > gm->size - off)
        return false;
    memcpy(dst, gm->buf + off, len);
    return true;
}

static u64 make_ctl_msg(u8 ty, u8 param, u32 data)
{
    return (u64)ATTEST_SEP_EP_CONTROL | ((u64)ty << 16) | ((u64)param << 24) | ((u64)data << 32);
}

static u64 make_sks_msg(u8 selector, u8 seq, u16 len)
{
    return (u64)ATTEST_SEP_EP_SKS_DEFAULT | ((u64)selector << 8) | ((u64)seq << 16) |
           ((u64)len << 48);
}

static void test_sep_mediation_gate(void)
{
    struct mock_guest_mem gm = {.base_iova = 0x20000000ULL, .size = sizeof(gm.buf)};
    u8 shadow[4096];
    struct attest_sep_gate gate;

    /* Protect BOTH aura resident image and 16 MiB EL2 carve-out. */
    attest_sep_gate_init(&gate, 0x800000000ULL, 0x00400000ULL, 0x7f000000ULL, shadow,
                         sizeof(shadow), mock_read_guest, &gm);
    assert(attest_sep_gate_add_priv_range(&gate, 0x8f0000000ULL, 0x01000000ULL) == 0);
    assert(attest_sep_gate_add_priv_range(&gate, 0x900000000ULL, 0x4000ULL) == -1);

    assert(attest_sep_gate_dart_pa_allowed(&gate, 0x810000000ULL, 0x4000ULL));
    assert(attest_sep_gate_dart_pa_allowed(&gate, 0x800400000ULL, 0x4000ULL));
    assert(attest_sep_gate_dart_pa_allowed(&gate, 0x8efffc000ULL, 0x4000ULL));
    assert(!attest_sep_gate_dart_pa_allowed(&gate, 0x800000000ULL, 0x4000ULL));
    assert(!attest_sep_gate_dart_pa_allowed(&gate, 0x8f0000000ULL, 0x4000ULL));
    assert(!attest_sep_gate_dart_pa_allowed(&gate, 0x8efffe000ULL, 0x4000ULL));
    assert(!attest_sep_gate_dart_pa_allowed(&gate, 0xfffffffffffff000ULL, 0x4000ULL));
    assert(!attest_sep_gate_dart_pa_allowed(&gate, 0x810000000ULL, 0));

    u64 msg =
        make_ctl_msg(ATTEST_SEP_CTL_IN_ADDR, ATTEST_SEP_EP_SKS_DEFAULT, (u32)(gm.base_iova >> 12));
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_ALLOW);
    assert((msg >> 32) == (0x7f000000ULL >> 12));
    assert(gate.guest_sks_in_iova == gm.base_iova);

    msg = make_ctl_msg(ATTEST_SEP_CTL_IN_SIZE, ATTEST_SEP_EP_SKS_DEFAULT, 8192);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_ALLOW);
    assert((msg >> 32) == 4096);

    u64 sbio_msg = 0x08ULL | (0x01ULL << 16) | (0x1234ULL << 32);
    u64 sbio_orig = sbio_msg;
    assert(attest_sep_gate_mbox_send(&gate, &sbio_msg) == ATTEST_SEP_ALLOW);
    assert(sbio_msg == sbio_orig);

    u8 der[256];
    size_t dlen = build_der_dict("oska", true, ATTEST_SEP_SYSKEY_DAK, true, 2, der);
    size_t ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 1, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_DENY_DAK_ATTEST);
    assert(gate.blocked_dak_attest == 1);
    for (size_t i = 0; i < sizeof(shadow); i++)
        assert(shadow[i] == 0);

    dlen = build_der_dict("osko", true, ATTEST_SEP_SYSKEY_DAK, true, 3, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 2, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_DENY_SYSKEY_MUTATE);
    assert(gate.blocked_syskey_mutate == 1);

    /* Direct guest osks, non-UIK oska (SIK/OIK/SDAK), EP_BOOT, and bad SKS hdr_ver blocked. */
    dlen = build_der_dict("osks", true, ATTEST_SEP_SYSKEY_DAK, true, 2, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 2, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_DENY_SYSKEY_MUTATE);

    for (u32 k = 0; k < 3; k++) {
        static const u32 blocked_skts[3] = {ATTEST_SEP_SYSKEY_SIK, ATTEST_SEP_SYSKEY_OIK,
                                            ATTEST_SEP_SYSKEY_SDAK};
        dlen = build_der_dict("oska", true, blocked_skts[k], true, 2, der);
        ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
        msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 2, (u16)ilen);
        assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_DENY_DAK_ATTEST);
    }

    u64 boot_msg = (u64)ATTEST_SEP_EP_BOOT | (0x01ULL << 16);
    assert(attest_sep_gate_mbox_send(&gate, &boot_msg) == ATTEST_SEP_DENY_BOOT_EP);

    dlen = build_der_dict("osgn", false, 0, false, 0, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    wr_le32(gm.buf + ATTEST_SKS_IMAGE_OFF_VERSION, 99);
    assert(attest_sep_gate_inspect_sks_ool(gm.buf, ilen, &gate.policy) ==
           ATTEST_SEP_DENY_MALFORMED);

    dlen = build_der_dict("oska", true, ATTEST_SEP_SYSKEY_UIK, true, 2, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 3, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_ALLOW);
    u8 orig_shadow_byte = shadow[ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN];
    memset(gm.buf, 0xff, ilen);
    assert(shadow[ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN] == orig_shadow_byte);

    dlen = build_der_dict("oskgp", true, ATTEST_SEP_SYSKEY_DAK, true, 2, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 4, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_ALLOW);

    dlen = build_der_dict("oskc2", true, ATTEST_SEP_SYSKEY_DAK, true, 2, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 5, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_ALLOW);

    dlen = build_der_dict("osgn", false, 0, false, 0, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 6, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_ALLOW);
    assert(gate.allowed_sks_ops == 4);

    /* Malformed / smuggled DER cases fail closed. */
    dlen = build_der_dict("oska", false, 0, true, 2, der);
    assert(attest_sep_gate_inspect_der(der, dlen, &gate.policy) == ATTEST_SEP_DENY_MALFORMED);

    dlen = build_der_dict(NULL, true, ATTEST_SEP_SYSKEY_UIK, true, 2, der);
    assert(attest_sep_gate_inspect_der(der, dlen, &gate.policy) == ATTEST_SEP_DENY_MALFORMED);

    static const u8 indef_der[] = {0x31, 0x80, 0x30, 0x05, 0x0c, 0x01, 'o', 0x00, 0x00};
    assert(attest_sep_gate_inspect_der(indef_der, sizeof(indef_der), &gate.policy) ==
           ATTEST_SEP_DENY_MALFORMED);

    static const u8 nonmin_der[] = {0x31, 0x81, 0x0b, 0x30, 0x09, 0x0c, 0x01,
                                    'o',  0x0c, 0x04, 'o',  's',  'g',  'n'};
    assert(attest_sep_gate_inspect_der(nonmin_der, sizeof(nonmin_der), &gate.policy) ==
           ATTEST_SEP_DENY_MALFORMED);

    static const u8 dup_op_der[] = {
        0x31, 0x16, 0x30, 0x09, 0x0c, 0x01, 'o',  0x0c, 0x04, 'o', 's', 'g',
        'n',  0x30, 0x09, 0x0c, 0x01, 'o',  0x0c, 0x04, 'o',  's', 'k', 'a',
    };
    assert(attest_sep_gate_inspect_der(dup_op_der, sizeof(dup_op_der), &gate.policy) ==
           ATTEST_SEP_DENY_MALFORMED);

    dlen = build_der_dict("osgn", false, 0, false, 0, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    if (((size_t)0 - dlen) & 3U) {
        gm.buf[ilen - 1] = 0x55;
        assert(attest_sep_gate_inspect_sks_ool(gm.buf, ilen, &gate.policy) ==
               ATTEST_SEP_DENY_MALFORMED);
    }
}

int main(void)
{
    test_binding_vector_89();
    test_smccc_lifecycle_and_errors();
    test_sep_mediation_gate();
    printf("attest_monitor_host: all tests passed\n");
    return 0;
}
