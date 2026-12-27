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

#include "attest_dart_guard.h"
#include "attest_dma_guard.h"
#include "attest_engine.h"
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

    /* Direct guest oskc2/oskc for non-UIK (DAK/SIK/OIK/SDAK) and raw oa/osc MUST be blocked. */
    dlen = build_der_dict("oskc2", true, ATTEST_SEP_SYSKEY_DAK, true, 2, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 5, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_DENY_DAK_ATTEST);

    dlen = build_der_dict("oskc", true, ATTEST_SEP_SYSKEY_DAK, true, 2, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 5, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_DENY_DAK_ATTEST);

    dlen = build_der_dict("oa", false, 0, false, 0, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 5, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_DENY_DAK_ATTEST);

    dlen = build_der_dict("osc", false, 0, false, 0, der);
    ilen = build_sks_perform_img(der, dlen, gm.buf, sizeof(gm.buf));
    msg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 5, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &msg) == ATTEST_SEP_DENY_DAK_ATTEST);

    /* UIK oskc2 remains allowed while non-UIK oskc2 is blocked. */
    dlen = build_der_dict("oskc2", true, ATTEST_SEP_SYSKEY_UIK, true, 2, der);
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

    /* High fabric alias preservation (e.g. M4 0x100_0000_0000) when shadow_iova is 36-bit. */
    struct attest_sep_gate m4_gate;
    attest_sep_gate_init(&m4_gate, 0x800000000ULL, 0x400000ULL, DART_G_SHADOW_IOVA, shadow,
                         sizeof(shadow), mock_read_guest, &gm);
    m4_gate.shadow_out_iova = DART_G_SHADOW_OUT_IOVA;
    m4_gate.shadow_out_cap = 16384;
    u64 m4_in = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_IN_ADDR << 16) |
                ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x10000200000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&m4_gate, &m4_in) == ATTEST_SEP_ALLOW);
    assert((m4_in >> 32) == (0x1003fffc000ULL >> 12));

    /* Guest cannot spoof EL2 reserved control tags (0xa0..0xaf) or SKS seqs (0x10..0x1f). */
    u64 bad_tag = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_EL2_CTL_TAG_BASE << 8) |
                  ((u64)ATTEST_SEP_CTL_OUT_SIZE << 16) | ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) |
                  (4096ULL << 32);
    assert(attest_sep_gate_mbox_send(&m4_gate, &bad_tag) == ATTEST_SEP_DENY_BOUNDS);

    u64 bad_seq = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, ATTEST_SEP_EL2_SEQ_BASE, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &bad_seq) == ATTEST_SEP_DENY_BOUNDS);

    /* Guest cannot register OUT_ADDR aliasing EL2 shadow_iova or shadow_out_iova. */
    u64 alias_out = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_OUT_ADDR << 16) |
                    ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x1003fff8000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&m4_gate, &alias_out) == ATTEST_SEP_DENY_BOUNDS);
    u64 alias_in = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_OUT_ADDR << 16) |
                   ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x1003fffc000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&m4_gate, &alias_in) == ATTEST_SEP_DENY_BOUNDS);
}

/* ---- EL2 SEP live channel + guest RX FIFO demux tests ---- */

struct mock_sep_hw {
    u64 cur_out_iova;
    u32 cur_out_size;
    struct attest_sep_msg rx[32];
    u32 rx_head, rx_count;
    u64 tx_log[16];
    u32 tx_count;
    u64 send_latched0;
    bool inject_sks_err;
    bool drop_sks_reply;
    bool inject_interleaved;
    bool reply_as_refkey;
    bool inject_bad_refkey;
    u8 *shadow_out_buf;
};

static void mock_sep_hw_push_rx(struct mock_sep_hw *h, u64 m0, u64 m1)
{
    assert(h->rx_count < 32);
    u32 idx = (h->rx_head + h->rx_count) & 31U;
    h->rx[idx].msg0 = m0;
    h->rx[idx].msg1 = m1;
    h->rx_count++;
}

static u32 mock_sep_hw_read32(void *ctx, u32 off)
{
    struct mock_sep_hw *h = ctx;
    if (off == ATTEST_SEP_MBOX_A2I_CTRL)
        return 0; /* never full */
    if (off == ATTEST_SEP_MBOX_I2A_CTRL)
        return h->rx_count == 0 ? ATTEST_SEP_MBOX_CTRL_EMPTY : 0U;
    return 0;
}

static u64 mock_sep_hw_read64(void *ctx, u32 off)
{
    struct mock_sep_hw *h = ctx;
    if (off == ATTEST_SEP_MBOX_I2A_RECV0) {
        assert(h->rx_count > 0);
        return h->rx[h->rx_head].msg0;
    }
    if (off == ATTEST_SEP_MBOX_I2A_RECV1) {
        assert(h->rx_count > 0);
        u64 m1 = h->rx[h->rx_head].msg1;
        h->rx_head = (h->rx_head + 1U) & 31U;
        h->rx_count--;
        return m1;
    }
    return 0;
}

static void mock_sep_hw_write64(void *ctx, u32 off, u64 val)
{
    struct mock_sep_hw *h = ctx;
    if (off == ATTEST_SEP_MBOX_A2I_SEND0) {
        h->send_latched0 = val;
        return;
    }
    if (off != ATTEST_SEP_MBOX_A2I_SEND1)
        return;

    u64 m0 = h->send_latched0;
    if (h->tx_count < 16)
        h->tx_log[h->tx_count++] = m0;

    u8 ep = (u8)(m0 & 0xffU);
    u8 tag = (u8)((m0 >> 8) & 0xffU);
    u8 ty = (u8)((m0 >> 16) & 0xffU);
    u8 param = (u8)((m0 >> 24) & 0xffU);
    u32 data = (u32)(m0 >> 32);

    if (ep == ATTEST_SEP_EP_CONTROL && param == ATTEST_SEP_EP_SKS_DEFAULT) {
        if (ty == ATTEST_SEP_CTL_OUT_SIZE)
            h->cur_out_size = data;
        else if (ty == ATTEST_SEP_CTL_OUT_ADDR)
            h->cur_out_iova = (u64)data << 12;
        u64 ack =
            (u64)ATTEST_SEP_EP_CONTROL | ((u64)tag << 8) | ((u64)ATTEST_SEP_CTL_REPLY_TYPE << 16);
        mock_sep_hw_push_rx(h, ack, 0);
        return;
    }

    if (ep == ATTEST_SEP_EP_SKS_DEFAULT && tag == ATTEST_SKS_OP_PERFORM_OP) {
        if (h->inject_interleaved) {
            /* Interleaved Touch ID (EP_SBIO=0x08) and HWRNG (EP_CONTROL tag 0xe7) replies. */
            mock_sep_hw_push_rx(h, 0x0000123400010008ULL, 0xaaaa5555ULL);
            mock_sep_hw_push_rx(h, 0xdeadbeef0001e700ULL, 0x11223344ULL);
        }
        if (h->drop_sks_reply)
            return;

        /* Write a valid SKS reply image into EL2 shadow_out_buf (verify M4 fabric alias!). */
        assert(h->cur_out_iova == 0x1003fff8000ULL);
        u32 payload_len = h->reply_as_refkey ? 6U : 16U;
        u32 rsp_len = ATTEST_SKS_IMAGE_HEADER_WIRE + 8U + payload_len;
        memset(h->shadow_out_buf, 0, rsp_len);
        h->shadow_out_buf[0] = ATTEST_SKS_IMAGE_HEADER_SIZE;
        h->shadow_out_buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 4] = (u8)payload_len;
        if (h->reply_as_refkey) {
            h->shadow_out_buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 8] =
                h->inject_bad_refkey ? 0x30U : 0x31U;
            h->shadow_out_buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 9] = 0x04U;
            h->shadow_out_buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 10] = 0x05U;
            h->shadow_out_buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 11] = 0x00U;
            h->shadow_out_buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 12] = 0x05U;
            h->shadow_out_buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 13] = 0x00U;
        } else {
            h->shadow_out_buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 8] = 0x30U;
            h->shadow_out_buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 9] = 0x0eU;
            memset(h->shadow_out_buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 10, 0x7c, 14);
        }

        u8 status = h->inject_sks_err ? 5U : 0U;
        u64 rsp0 = (u64)ATTEST_SEP_EP_SKS_DEFAULT |
                   ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) | ((u64)ty << 16) |
                   ((u64)status << 24) | ((u64)rsp_len << 48);
        mock_sep_hw_push_rx(h, rsp0, 0);
    }
}

static void test_sep_el2_channel_and_demux(void)
{
    struct mock_guest_mem *gm = calloc(1, sizeof(*gm));
    u8 *sh_in = calloc(1, 16384);
    u8 *sh_out = calloc(1, 16384);
    u8 *ool = calloc(1, 4096);
    assert(gm && sh_in && sh_out && ool);
    gm->base_iova = 0x10000200000ULL;
    gm->size = sizeof(gm->buf);

    struct attest_sep_gate gate;
    attest_sep_gate_init(&gate, 0x800000000ULL, 0x400000ULL, DART_G_SHADOW_IOVA, sh_in, 16384,
                         mock_read_guest, gm);
    gate.shadow_out_iova = DART_G_SHADOW_OUT_IOVA;
    gate.shadow_out_buf = sh_out;
    gate.shadow_out_cap = 16384;

    /* Guest registers M4-aliased SKS inbound + outbound OOL buffers. */
    u64 m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_IN_SIZE << 16) |
            ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (16384ULL << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_IN_ADDR << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x10000200000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_OUT_SIZE << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (8192ULL << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_OUT_ADDR << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x10000240000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);

    struct mock_sep_hw hw;
    memset(&hw, 0, sizeof(hw));
    hw.cur_out_iova = 0x10000240000ULL;
    hw.cur_out_size = 8192U;
    hw.shadow_out_buf = sh_out;
    hw.inject_interleaved = true;

    static const struct attest_sep_hw_ops hw_ops = {
        .read32 = mock_sep_hw_read32,
        .read64 = mock_sep_hw_read64,
        .write64 = mock_sep_hw_write64,
        .max_polls = 64,
    };

    static const u8 refkey[6] = {0x30, 0x04, 0x05, 0x00, 0x05, 0x00};
    u8 binding_d[32];
    memset(binding_d, 0x42, sizeof(binding_d));
    size_t ool_len = 0;
    assert(attest_engine_build_oska_dak_ool(0x1001U, refkey, sizeof(refkey), binding_d, ool, 4096,
                                            &ool_len) == 0);

    /* 1. Full EL2 oska(9,2) exchange with interleaved Touch ID & HWRNG replies. */
    u8 dev_out[256];
    size_t dev_len = 0;
    assert(attest_sep_channel_oska_exec(&gate, &hw_ops, &hw, ool, ool_len, dev_out, sizeof(dev_out),
                                        &dev_len) == 0);
    assert(dev_len == 16 && dev_out[0] == 0x30 && dev_out[1] == 0x0e && gate.el2_oska_calls == 1);
    /* Linux outbound OOL registration must be restored and EL2 shadows zeroed. */
    assert(hw.cur_out_iova == 0x10000240000ULL && hw.cur_out_size == 8192U);
    for (size_t i = 0; i < 256; i++)
        assert(sh_in[i] == 0 && sh_out[i] == 0);

    /* Guest must see EMPTY==0 and drain both interleaved replies in exact FIFO order. */
    assert(gate.guest_rx_count == 2);
    u64 v[2] = {0, 0};
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_CTRL, v, 2, &hw_ops, &hw));
    assert((v[0] & ATTEST_SEP_MBOX_CTRL_EMPTY) == 0);
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, v, 3, &hw_ops, &hw));
    assert(v[0] == 0x0000123400010008ULL && gate.guest_rx_count == 2); /* peek does not pop */
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV1, v, 3, &hw_ops, &hw));
    assert(v[0] == 0xaaaa5555ULL && gate.guest_rx_count == 1);
    /* Drain 2nd buffered reply via 16-byte ldp at I2A_RECV0. */
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, v, 4, &hw_ops, &hw));
    assert(v[0] == 0xdeadbeef0001e700ULL && v[1] == 0x11223344ULL && gate.guest_rx_count == 0);
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_CTRL, v, 2, &hw_ops, &hw));
    assert((v[0] & ATTEST_SEP_MBOX_CTRL_EMPTY) != 0);

    /* 2. Refusal while a guest SKS op is in flight, then success after guest drains its reply. */
    gate.guest_sks_in_flight = 1;
    assert(attest_sep_channel_oska_exec(&gate, &hw_ops, &hw, ool, ool_len, dev_out, sizeof(dev_out),
                                        &dev_len) == -1);
    mock_sep_hw_push_rx(&hw,
                        (u64)ATTEST_SEP_EP_SKS_DEFAULT |
                            ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) |
                            (0x60ULL << 16),
                        0);
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, v, 4, &hw_ops, &hw));
    assert(gate.guest_sks_in_flight == 0);

    /* 3. Non-zero SEP status and timeout still restore Linux OUT_ADDR/OUT_SIZE and wipe shadows. */
    hw.inject_interleaved = false;
    hw.inject_sks_err = true;
    assert(attest_sep_channel_oska_exec(&gate, &hw_ops, &hw, ool, ool_len, dev_out, sizeof(dev_out),
                                        &dev_len) == -1);
    assert(hw.cur_out_iova == 0x10000240000ULL && hw.cur_out_size == 8192U);
    assert(sh_in[0] == 0 && sh_out[0] == 0);

    hw.inject_sks_err = false;
    hw.drop_sks_reply = true;
    assert(attest_sep_channel_oska_exec(&gate, &hw_ops, &hw, ool, ool_len, dev_out, sizeof(dev_out),
                                        &dev_len) == -1);
    assert(hw.cur_out_iova == 0x10000240000ULL && hw.cur_out_size == 8192U);

    free(ool);
    free(sh_out);
    free(sh_in);
    free(gm);
}

/* ---- T8110 DART shadow page-table & DMA containment guard tests (P3) ---- */

#define FAKE_DART_REGS_SZ 0x4000U
#define FAKE_GUEST_L1_PA  0x820000000ULL
#define FAKE_GUEST_L2A_PA 0x820004000ULL
#define FAKE_GUEST_L2B_PA 0x820008000ULL
#define FAKE_GUEST_L1B_PA 0x82000c000ULL
#define FAKE_GUEST_L2C_PA 0x820010000ULL
#define FAKE_SAFE_DATA_PA 0x820100000ULL
#define FAKE_EL2_AK_PA    0x800004000ULL
#define FAKE_SHADOW_L1_PA   0x8f0010000ULL
#define FAKE_SHADOW_L1_B_PA 0x8f0014000ULL
#define FAKE_SHADOW_L2_0    0x8f0020000ULL
#define FAKE_SHADOW_L2_1    0x8f0024000ULL
#define FAKE_SHADOW_L2_2    0x8f0028000ULL
#define FAKE_SHADOW_L2_B0   0x8f002c000ULL
#define FAKE_SHADOW_L2_B1   0x8f0030000ULL
#define FAKE_SHADOW_L2_B2   0x8f0034000ULL
#define FAKE_SHADOW_BUF     0x8f0040000ULL

struct fake_dart_env {
    u32 regs[FAKE_DART_REGS_SZ / 4U];
    u64 guest_l1[DART_G_PTE_COUNT];
    u64 guest_l2a[DART_G_PTE_COUNT];
    u64 guest_l2b[DART_G_PTE_COUNT];
    u64 guest_l1b[DART_G_PTE_COUNT];
    u64 guest_l2c[DART_G_PTE_COUNT];
    u32 cleans;
    u32 tlb_flushes;
    u32 bypass_logs;
    u32 last_bypass_sid;
    u32 last_bypass_val;
    u32 ttbr_writes;
    u32 clean_seq;
    u32 last_clean_seq;
    u32 last_ttbr_seq;
    u32 last_tlb_seq;
    u32 seq;
    bool forbid_live_clean;
    const u64 *live_pages[5];
    u32 n_live_pages;
};

static u64 test_mk_pte(u64 pa, u64 flags)
{
    return (((pa >> DART_G_PG_SHIFT) & 0x3fffffffULL) << 10) | flags;
}

static u32 test_mk_ttbr(u64 pa)
{
    return (u32)(((pa >> DART_G_PG_SHIFT) & 0x0fffffffULL) << 2) | DART_G_TTBR_VALID;
}

static bool fake_dart_pa_safe(void *ctx, u64 pa, u64 size)
{
    (void)ctx;
    if (size == 0 || pa > UINT64_MAX - size)
        return false;
    /* Block EL2 image [0x800000000, 0x800400000) and EL2 carve-out [0x8f0000000, 0x8f1000000). */
    u64 end = pa + size;
    if (end > 0x800000000ULL && pa < 0x800400000ULL)
        return false;
    if (end > 0x8f0000000ULL && pa < 0x8f1000000ULL)
        return false;
    return pa >= 0x820000000ULL && end <= 0x8e0000000ULL;
}

static bool fake_dart_read_page(void *ctx, u64 pa, u64 dst[DART_G_PTE_COUNT])
{
    struct fake_dart_env *e = ctx;
    if (pa == FAKE_GUEST_L1_PA)
        memcpy(dst, e->guest_l1, DART_G_PG_SIZE);
    else if (pa == FAKE_GUEST_L2A_PA)
        memcpy(dst, e->guest_l2a, DART_G_PG_SIZE);
    else if (pa == FAKE_GUEST_L2B_PA)
        memcpy(dst, e->guest_l2b, DART_G_PG_SIZE);
    else if (pa == FAKE_GUEST_L1B_PA)
        memcpy(dst, e->guest_l1b, DART_G_PG_SIZE);
    else if (pa == FAKE_GUEST_L2C_PA)
        memcpy(dst, e->guest_l2c, DART_G_PG_SIZE);
    else
        return false;
    return true;
}

static u32 fake_dart_hw_read32(void *ctx, u32 off)
{
    struct fake_dart_env *e = ctx;
    assert(off < FAKE_DART_REGS_SZ && (off & 3U) == 0);
    return e->regs[off / 4U];
}

static void fake_dart_hw_write32(void *ctx, u32 off, u32 val)
{
    struct fake_dart_env *e = ctx;
    assert(off < FAKE_DART_REGS_SZ && (off & 3U) == 0);
    e->regs[off / 4U] = val;
    e->seq++;
    if (off == DART_G_TTBR_BASE) {
        e->ttbr_writes++;
        e->last_ttbr_seq = e->seq;
    }
    if (off == DART_G_TLB_CMD) {
        e->tlb_flushes++;
        e->last_tlb_seq = e->seq;
    }
}

static void fake_dart_clean_pt(void *ctx, const void *va, size_t len)
{
    struct fake_dart_env *e = ctx;
    assert(len == DART_G_PG_SIZE);
    if (e->forbid_live_clean) {
        for (u32 i = 0; i < e->n_live_pages; i++)
            assert(va != e->live_pages[i]);
    }
    e->cleans++;
    e->seq++;
    e->last_clean_seq = e->seq;
}

static void fake_dart_log_bypass(void *ctx, u32 sid, u32 wval)
{
    struct fake_dart_env *e = ctx;
    e->bypass_logs++;
    e->last_bypass_sid = sid;
    e->last_bypass_val = wval;
}

static void test_dart_sep_shadow_guard(void)
{
    static const struct dart_guard_ops ops = {
        .pa_safe = fake_dart_pa_safe,
        .read_page = fake_dart_read_page,
        .hw_read32 = fake_dart_hw_read32,
        .hw_write32 = fake_dart_hw_write32,
        .clean_pt = fake_dart_clean_pt,
        .log_bypass = fake_dart_log_bypass,
    };

    struct fake_dart_env *env = calloc(1, sizeof(*env));
    struct attest_dart_guard *g = calloc(1, sizeof(*g));
    u64 *sl1 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *sl2_0 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *sl2_1 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *sl2_2 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *sl1_b = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *sl2_b0 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *sl2_b1 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *sl2_b2 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *scratch = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *scratch_l2 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    assert(env && g && sl1 && sl2_0 && sl2_1 && sl2_2 && sl1_b && sl2_b0 && sl2_b1 && sl2_b2 &&
           scratch && scratch_l2);

    u64 *sl2_vas_a[3] = {sl2_0, sl2_1, sl2_2};
    u64 sl2_pas_a[3] = {FAKE_SHADOW_L2_0, FAKE_SHADOW_L2_1, FAKE_SHADOW_L2_2};
    u64 *sl2_vas_b[3] = {sl2_b0, sl2_b1, sl2_b2};
    u64 sl2_pas_b[3] = {FAKE_SHADOW_L2_B0, FAKE_SHADOW_L2_B1, FAKE_SHADOW_L2_B2};
    struct attest_dart_shadow_cfg banks[2] = {
        {sl1, FAKE_SHADOW_L1_PA, sl2_vas_a, sl2_pas_a, 3},
        {sl1_b, FAKE_SHADOW_L1_B_PA, sl2_vas_b, sl2_pas_b, 3},
    };

    /* Pre-seed boot-time TTBR[0] + PARAMS2 with BYPASS advertised in hardware. */
    env->regs[DART_G_PARAMS2 / 4U] = DART_G_PARAMS2_BYPASS | 0x10U;
    env->guest_l1[0] = test_mk_pte(FAKE_GUEST_L2A_PA, DART_G_PTE_VALID);
    env->guest_l2a[0x80] = test_mk_pte(FAKE_SAFE_DATA_PA, DART_G_PTE_LEAF_FLAGS);
    env->regs[DART_G_TTBR_BASE / 4U] = test_mk_ttbr(FAKE_GUEST_L1_PA);

    assert(attest_dart_guard_init(g, true, 0, banks, DART_G_SHADOW_IOVA, FAKE_SHADOW_BUF, scratch,
                                  scratch_l2, &ops, env) == 0);
    assert(g->active_bank == 0 && env->regs[DART_G_TTBR_BASE / 4U] == test_mk_ttbr(FAKE_SHADOW_L1_PA));
    assert(env->last_clean_seq < env->last_ttbr_seq && env->last_ttbr_seq < env->last_tlb_seq);

    /* Next sync (set_shadow_out) must build strictly in bank 1 without touching live bank 0. */
    env->forbid_live_clean = true;
    env->live_pages[0] = sl1;
    env->live_pages[1] = sl2_0;
    env->live_pages[2] = sl2_1;
    env->live_pages[3] = sl2_2;
    env->n_live_pages = 4;
    assert(attest_dart_guard_set_shadow_out(g, DART_G_SHADOW_OUT_IOVA,
                                            FAKE_SHADOW_BUF + 0x4000ULL) == 0);
    env->forbid_live_clean = false;

    /* Init + shadow_out pin both EL2 slots, switch HW to bank 1 (shadow_l1_b), flush TLB. */
    assert(g->active_bank == 1 && env->regs[DART_G_TTBR_BASE / 4U] == test_mk_ttbr(FAKE_SHADOW_L1_B_PA));
    assert(env->last_clean_seq < env->last_ttbr_seq && env->last_ttbr_seq < env->last_tlb_seq);
    assert(env->tlb_flushes == 2);
    assert(attest_dart_guard_translate(g, 0x00200000ULL) == FAKE_SAFE_DATA_PA);
    assert(attest_dart_guard_translate(g, 0x10000200000ULL) == FAKE_SAFE_DATA_PA);
    /* Reserved shadow_iova + shadow_out_iova are pinned in active bank's l2[0], refused to guest. */
    u32 sh_l1_idx = (u32)((DART_G_SHADOW_IOVA >> DART_G_L1_SHIFT) & 0x7ffU);
    u32 sh_l2_idx = (u32)((DART_G_SHADOW_IOVA >> DART_G_PG_SHIFT) & 0x7ffU);
    u32 sh_out_l2_idx = (u32)((DART_G_SHADOW_OUT_IOVA >> DART_G_PG_SHIFT) & 0x7ffU);
    const struct attest_dart_shadow_bank *ab = &g->banks[g->active_bank];
    assert(ab->l1[sh_l1_idx] == test_mk_pte(ab->l2_pa[0], DART_G_PTE_VALID));
    assert(ab->l2[0][sh_l2_idx] == test_mk_pte(FAKE_SHADOW_BUF, DART_G_PTE_LEAF_FLAGS));
    assert(ab->l2[0][sh_out_l2_idx] == test_mk_pte(FAKE_SHADOW_BUF + 0x4000ULL, DART_G_PTE_LEAF_FLAGS));
    assert(attest_dart_guard_translate(g, DART_G_SHADOW_IOVA) == 0);
    assert(attest_dart_guard_translate(g, DART_G_SHADOW_OUT_IOVA) == 0);

    /* PARAMS2 readback clears BYPASS bit while keeping other feature bits. */
    u64 v = 0;
    assert(attest_dart_guard_mmio(g, DART_G_PARAMS2, &v, false, 2));
    assert(v == 0x10U);

    /* Guest TTBR[0] readback returns virtual guest_l1_pa, NEVER EL2's shadow root PA. */
    assert(attest_dart_guard_mmio(g, DART_G_TTBR_BASE, &v, false, 2));
    assert(v == test_mk_ttbr(FAKE_GUEST_L1_PA));

    /* TCR bypass (DART/DAPF/combo), 4-level walk, and remap on ANY dart-sep stream refused. */
    u32 bad_tcrs[] = {DART_G_TCR_BYPASS_DART, DART_G_TCR_BYPASS_DART | DART_G_TCR_TRANSLATE,
                      DART_G_TCR_BYPASS_DAPF, DART_G_TCR_FOUR_LEVEL | DART_G_TCR_TRANSLATE,
                      DART_G_TCR_REMAP_EN | DART_G_TCR_TRANSLATE};
    for (size_t i = 0; i < sizeof(bad_tcrs) / sizeof(bad_tcrs[0]); i++) {
        v = bad_tcrs[i];
        assert(attest_dart_guard_mmio(g, DART_G_TCR_BASE, &v, true, 2));
        assert(env->regs[DART_G_TCR_BASE / 4U] == 0);
    }
    /* Remap on high sibling SID=200 is ALSO refused (covers all 256 T8110 streams). */
    v = DART_G_TCR_REMAP_EN | DART_G_TCR_TRANSLATE;
    assert(attest_dart_guard_mmio(g, DART_G_TCR_BASE + 4U * 200U, &v, true, 2));
    assert(env->regs[(DART_G_TCR_BASE + 4U * 200U) / 4U] == 0);
    assert(g->blocked_bypass == 3 && g->blocked_remap == 2 && env->bypass_logs == 3);

    /* Plain translate enable succeeds. */
    v = DART_G_TCR_TRANSLATE;
    assert(attest_dart_guard_mmio(g, DART_G_TCR_BASE, &v, true, 2));
    assert(env->regs[DART_G_TCR_BASE / 4U] == DART_G_TCR_TRANSLATE);

    /* PROTECT/UNPROTECT/PROTECT_LOCK/DIAG_LOCK and sub-32b/unaligned writes refused. */
    u32 prot_offs[] = {0x200U, 0x204U, 0x208U, 0x210U};
    for (size_t i = 0; i < sizeof(prot_offs) / sizeof(prot_offs[0]); i++) {
        v = 1;
        assert(attest_dart_guard_mmio(g, prot_offs[i], &v, true, 2));
        assert(env->regs[prot_offs[i] / 4U] == 0);
    }
    v = DART_G_TCR_BYPASS_DART;
    assert(attest_dart_guard_mmio(g, DART_G_TCR_BASE, &v, true, 0));
    assert(attest_dart_guard_mmio(g, DART_G_TCR_BASE + 1U, &v, true, 2));

    /* Unsafe TTBR pointing into EL2 RAM refused. */
    v = test_mk_ttbr(FAKE_EL2_AK_PA);
    assert(attest_dart_guard_mmio(g, DART_G_TTBR_BASE, &v, true, 2));
    assert(env->regs[DART_G_TTBR_BASE / 4U] == test_mk_ttbr(FAKE_SHADOW_L1_B_PA));

    /* Guest plants: safe PTE + EL2 AK_priv PTE + hostile hijacks on both shadow IOVA slots. */
    env->guest_l1[sh_l1_idx] = test_mk_pte(FAKE_GUEST_L2B_PA, DART_G_PTE_VALID);
    env->guest_l2a[0x81] = test_mk_pte(FAKE_EL2_AK_PA, DART_G_PTE_LEAF_FLAGS);
    env->guest_l2b[sh_l2_idx] = test_mk_pte(FAKE_SAFE_DATA_PA, DART_G_PTE_LEAF_FLAGS);
    env->guest_l2b[sh_out_l2_idx] = test_mk_pte(FAKE_SAFE_DATA_PA, DART_G_PTE_LEAF_FLAGS);
    env->guest_l2b[0] = test_mk_pte(FAKE_SAFE_DATA_PA, DART_G_PTE_LEAF_FLAGS);

    /* TTBR write switches back to bank 0 without touching live bank 1. */
    env->forbid_live_clean = true;
    env->live_pages[0] = sl1_b;
    env->live_pages[1] = sl2_b0;
    env->live_pages[2] = sl2_b1;
    env->live_pages[3] = sl2_b2;
    env->n_live_pages = 4;
    v = test_mk_ttbr(FAKE_GUEST_L1_PA);
    assert(attest_dart_guard_mmio(g, DART_G_TTBR_BASE, &v, true, 2));
    env->forbid_live_clean = false;
    assert(g->active_bank == 0 && env->regs[DART_G_TTBR_BASE / 4U] == test_mk_ttbr(FAKE_SHADOW_L1_PA));
    assert(g->stripped_ptes == 3);
    /* Safe mappings survive; EL2 AK_priv stripped; both shadow IOVAs stay pinned to EL2 buffers. */
    ab = &g->banks[g->active_bank];
    assert(attest_dart_guard_translate(g, 0x00200000ULL) == FAKE_SAFE_DATA_PA);
    assert(attest_dart_guard_translate(g, 0x00204000ULL) == 0);
    assert(attest_dart_guard_translate(g, (u64)sh_l1_idx << DART_G_L1_SHIFT) == FAKE_SAFE_DATA_PA);
    assert(ab->l2[0][sh_l2_idx] == test_mk_pte(FAKE_SHADOW_BUF, DART_G_PTE_LEAF_FLAGS));
    assert(ab->l2[0][sh_out_l2_idx] == test_mk_pte(FAKE_SHADOW_BUF + 0x4000ULL, DART_G_PTE_LEAF_FLAGS));
    assert(attest_dart_guard_translate(g, DART_G_SHADOW_IOVA) == 0);
    assert(attest_dart_guard_translate(g, DART_G_SHADOW_OUT_IOVA) == 0);

    /* Non-SEP stream SID=20: clean table accepted, then L2 mutates to EL2 PA -> TLB_CMD kills it.
     */
    env->guest_l1b[0] = test_mk_pte(FAKE_GUEST_L2C_PA, DART_G_PTE_VALID);
    env->guest_l2c[0] = test_mk_pte(FAKE_SAFE_DATA_PA, DART_G_PTE_LEAF_FLAGS);
    v = test_mk_ttbr(FAKE_GUEST_L1B_PA);
    assert(attest_dart_guard_mmio(g, DART_G_TTBR_BASE + 4U * 20U, &v, true, 2));
    assert(env->regs[(DART_G_TTBR_BASE + 4U * 20U) / 4U] == test_mk_ttbr(FAKE_GUEST_L1B_PA));

    /* Guest now mutates guest_l2c[1] to target EL2 AK_priv and issues TLB_CMD flush. */
    env->guest_l2c[1] = test_mk_pte(FAKE_EL2_AK_PA, DART_G_PTE_LEAF_FLAGS);
    v = (DART_G_TLB_CMD_OP_ALL << DART_G_TLB_CMD_OP_SHIFT);
    assert(attest_dart_guard_mmio(g, DART_G_TLB_CMD, &v, true, 2));
    assert(env->regs[(DART_G_TTBR_BASE + 4U * 20U) / 4U] == 0);
    assert(!g->guest_ttbr_valid[20]);
    /* TLB_CMD flipped sep_sid to bank 1 after cleaning, and then flushed TLB. */
    assert(g->active_bank == 1 && env->last_clean_seq < env->last_ttbr_seq &&
           env->last_ttbr_seq < env->last_tlb_seq);

    /* Non-SEP T8110 DART: lazy boot-time HW TTBR adoption on SID=255 + >32 L2 entries (>1 GiB) +
     * CTC_FLUSH (0x600) catches mutated boot-inherited table! */
    struct attest_dart_guard *ng = calloc(1, sizeof(*ng));
    assert(ng);
    memset(env, 0, sizeof(*env));
    env->regs[DART_G_PARAMS4 / 4U] = 256U;
    for (u32 k = 0; k < 40U; k++)
        env->guest_l1b[k] = test_mk_pte(FAKE_GUEST_L2C_PA, DART_G_PTE_VALID);
    env->guest_l2c[0] = test_mk_pte(FAKE_SAFE_DATA_PA, DART_G_PTE_LEAF_FLAGS);
    env->guest_l2c[1] = 0;
    /* Pre-seed HW TTBR[255] as if iBoot left it active before guard init (zero init reads). */
    env->regs[(DART_G_TTBR_BASE + 4U * 255U) / 4U] = test_mk_ttbr(FAKE_GUEST_L1B_PA);
    assert(attest_dart_guard_init(ng, false, 0, NULL, 0, 0, scratch, scratch_l2, &ops, env) == 0);
    assert(!ng->synced_hw);
    /* Clean 40-L2-entry (>1 GiB) table survives CTC_FLUSH after lazy HW adoption. */
    v = 1U;
    assert(attest_dart_guard_mmio(ng, DART_G_CTC_FLUSH, &v, true, 2));
    assert(ng->synced_hw && ng->guest_ttbr_valid[255]);
    assert(env->regs[(DART_G_TTBR_BASE + 4U * 255U) / 4U] == test_mk_ttbr(FAKE_GUEST_L1B_PA));
    /* Now mutate boot-inherited L2 to hit EL2 AK_priv -> CTC_FLUSH kills TTBR[255]! */
    env->guest_l2c[1] = test_mk_pte(FAKE_EL2_AK_PA, DART_G_PTE_LEAF_FLAGS);
    v = 1U;
    assert(attest_dart_guard_mmio(ng, DART_G_CTC_FLUSH, &v, true, 2));
    assert(env->regs[(DART_G_TTBR_BASE + 4U * 255U) / 4U] == 0 && !ng->guest_ttbr_valid[255]);

    /* Verify bypass logging reports Thunderbolt PCIe stream IDs 253 and 255. */
    v = DART_G_TCR_BYPASS_DART;
    assert(attest_dart_guard_mmio(ng, DART_G_TCR_BASE + 4U * 253U, &v, true, 2));
    assert(ng->blocked_bypass == 1 && env->bypass_logs == 1 && env->last_bypass_sid == 253 &&
           env->last_bypass_val == DART_G_TCR_BYPASS_DART &&
           env->regs[(DART_G_TCR_BASE + 4U * 253U) / 4U] == 0);
    v = DART_G_TCR_BYPASS_DAPF | DART_G_TCR_TRANSLATE;
    assert(attest_dart_guard_mmio(ng, DART_G_TCR_BASE + 4U * 255U, &v, true, 2));
    assert(ng->blocked_bypass == 2 && env->bypass_logs == 2 && env->last_bypass_sid == 255 &&
           env->last_bypass_val == (DART_G_TCR_BYPASS_DAPF | DART_G_TCR_TRANSLATE) &&
           env->regs[(DART_G_TCR_BASE + 4U * 255U) / 4U] == 0);

    free(ng);
    free(scratch_l2);
    free(scratch);
    free(sl2_b2);
    free(sl2_b1);
    free(sl2_b0);
    free(sl1_b);
    free(sl2_2);
    free(sl2_1);
    free(sl2_0);
    free(sl1);
    free(g);
    free(env);
}

/* ---- T8020/T6000 DART, SART v0/v2/v3/v4, and GPU UAT guard tests ---- */

struct fake_uat_env {
    u64 ttbat[DART_G_PTE_COUNT];
    u64 shared_root[DART_G_PTE_COUNT * 2]; /* 32 KiB: page 0 L1 root, page 1 FW subtable */
    u64 shared_l2[DART_G_PTE_COUNT];
    u64 l1[DART_G_PTE_COUNT];
    u64 l2[DART_G_PTE_COUNT];
    u64 l3[DART_G_PTE_COUNT];
};

static bool fake_uat_read_page(void *ctx, u64 pa, u64 dst[DART_G_PTE_COUNT])
{
    struct fake_uat_env *e = ctx;
    if (pa == FAKE_GUEST_L1_PA)
        memcpy(dst, e->l1, DART_G_PG_SIZE);
    else if (pa == FAKE_GUEST_L2A_PA)
        memcpy(dst, e->l2, DART_G_PG_SIZE);
    else if (pa == FAKE_GUEST_L2B_PA)
        memcpy(dst, e->l3, DART_G_PG_SIZE);
    else
        return false;
    return true;
}

static u64 fake_uat_read64_ttbat(void *ctx, u32 off)
{
    struct fake_uat_env *e = ctx;
    return e->ttbat[off / 8U];
}

static void fake_uat_write64_ttbat(void *ctx, u32 off, u64 val)
{
    struct fake_uat_env *e = ctx;
    e->ttbat[off / 8U] = val;
}

static u64 fake_uat_read64_root(void *ctx, u32 off)
{
    struct fake_uat_env *e = ctx;
    return e->shared_root[off / 8U];
}

static void fake_uat_write64_root(void *ctx, u32 off, u64 val)
{
    struct fake_uat_env *e = ctx;
    e->shared_root[off / 8U] = val;
}

static u64 fake_uat_read64_l2(void *ctx, u32 off)
{
    struct fake_uat_env *e = ctx;
    return e->shared_l2[off / 8U];
}

static void fake_uat_write64_l2(void *ctx, u32 off, u64 val)
{
    struct fake_uat_env *e = ctx;
    e->shared_l2[off / 8U] = val;
}

static void test_platform_dma_guards(void)
{
    static const struct dart_guard_ops dops = {
        .pa_safe = fake_dart_pa_safe,
        .read_page = fake_dart_read_page,
        .hw_read32 = fake_dart_hw_read32,
        .hw_write32 = fake_dart_hw_write32,
        .clean_pt = fake_dart_clean_pt,
    };

    /* 1. T8020/T6000 DART guard (M1 family): block bypass, CONFIG, unsafe TTBR, L2 mutation. */
    struct fake_dart_env *env = calloc(1, sizeof(*env));
    struct attest_dart_t8020_guard *tg = calloc(1, sizeof(*tg));
    u64 *scratch = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *scratch_l2 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    assert(env && tg && scratch && scratch_l2);
    assert(attest_dart_t8020_guard_init(tg, true, scratch, scratch_l2, &dops, env) == 0);

    u64 v = DART_T8020_G_TCR_BYPASS_DART;
    assert(attest_dart_t8020_guard_mmio(tg, DART_T8020_G_TCR_BASE, &v, true, 2));
    assert(env->regs[DART_T8020_G_TCR_BASE / 4U] == 0 && tg->blocked_bypass == 1);
    v = 0;
    assert(attest_dart_t8020_guard_mmio(tg, DART_T8020_G_CONFIG, &v, true, 2));
    assert(tg->blocked_config == 1);

    env->guest_l1[0] = test_mk_pte(FAKE_GUEST_L2A_PA, DART_G_PTE_VALID);
    env->guest_l2a[0] = test_mk_pte(FAKE_SAFE_DATA_PA, DART_G_PTE_LEAF_FLAGS);
    u32 t8020_ttbr = DART_T8020_G_TTBR_VALID | (u32)(FAKE_GUEST_L1_PA >> 12);
    v = t8020_ttbr;
    assert(attest_dart_t8020_guard_mmio(tg, DART_T8020_G_TTBR_BASE, &v, true, 2));
    assert(env->regs[DART_T8020_G_TTBR_BASE / 4U] == t8020_ttbr);

    /* Mutate guest_l2a[1] to target EL2 AK_priv -> STREAM_COMMAND invalidate disables TTBR! */
    env->guest_l2a[1] = test_mk_pte(FAKE_EL2_AK_PA, DART_G_PTE_LEAF_FLAGS);
    v = DART_T8020_G_STREAM_CMD_INVAL;
    assert(attest_dart_t8020_guard_mmio(tg, DART_T8020_G_STREAM_CMD, &v, true, 2));
    assert(env->regs[DART_T8020_G_TTBR_BASE / 4U] == 0 && tg->blocked_bad_ttbr == 1);

    /* 2. SARTv3 & SARTv4 guard (NVMe ANS2): allow safe window, block EL2 overlap & live resize. */
    memset(env, 0, sizeof(*env));
    struct attest_sart_guard sg;
    assert(attest_sart_guard_init(&sg, 3, &dops, env) == 0);
    assert(!sg.synced_hw); /* lazy adoption: zero MMIO reads at init! */

    /* Program safe SARTv3 slot 0: [0x820100000, +64 KiB) with flags=0xff -> ALLOWED. */
    v = FAKE_SAFE_DATA_PA >> 12;
    assert(attest_sart_guard_mmio(&sg, 0x40U, &v, true, 2));
    v = 0x10000U >> 12;
    assert(attest_sart_guard_mmio(&sg, 0x80U, &v, true, 2));
    v = 0xffU;
    assert(attest_sart_guard_mmio(&sg, 0x00U, &v, true, 2));
    assert(env->regs[0] == 0xffU && sg.blocked_unsafe == 0);

    /* Attempt to retarget LIVE slot 0 PADDR to EL2 AK_priv -> REFUSED before HW write! */
    v = FAKE_EL2_AK_PA >> 12;
    assert(attest_sart_guard_mmio(&sg, 0x40U, &v, true, 2));
    assert(env->regs[0x40U / 4U] == (u32)(FAKE_SAFE_DATA_PA >> 12) && sg.blocked_unsafe == 1);

    /* Attempt to expand LIVE slot 0 SIZE into EL2 carve-out [0x8f0000000) -> REFUSED! */
    v = 0x100000000ULL >> 12;
    assert(attest_sart_guard_mmio(&sg, 0x80U, &v, true, 2));
    assert(env->regs[0x80U / 4U] == (0x10000U >> 12) && sg.blocked_unsafe == 2);

    /* SARTv4 slot 23 (beyond v3's 16 slots): unsafe range targeting EL2 refused! */
    memset(env, 0, sizeof(*env));
    assert(attest_sart_guard_init(&sg, 4, &dops, env) == 0);
    v = FAKE_EL2_AK_PA >> 12;
    assert(attest_sart_guard_mmio(&sg, 0x60U + 4U * 23U, &v, true, 2));
    v = 0x4000U >> 12;
    assert(attest_sart_guard_mmio(&sg, 0xc0U + 4U * 23U, &v, true, 2));
    v = 0xffU;
    assert(attest_sart_guard_mmio(&sg, 4U * 23U, &v, true, 2));
    assert(env->regs[23] == 0 && sg.blocked_unsafe == 1);

    /* 3. GPU UAT guard (TTBAT + shared L1 root): allow safe 3-level tree, block EL2 leaf/block. */
    struct fake_uat_env *uenv = calloc(1, sizeof(*uenv));
    u64 *us0 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *us1 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    u64 *us2 = calloc(DART_G_PTE_COUNT, sizeof(u64));
    assert(uenv && us0 && us1 && us2);

    static const struct uat_guard_ops uops_ttbat = {
        .pa_safe = fake_dart_pa_safe,
        .read_page = fake_uat_read_page,
        .hw_read64 = fake_uat_read64_ttbat,
        .hw_write64 = fake_uat_write64_ttbat,
    };
    static const struct uat_guard_ops uops_root = {
        .pa_safe = fake_dart_pa_safe,
        .read_page = fake_uat_read_page,
        .hw_read64 = fake_uat_read64_root,
        .hw_write64 = fake_uat_write64_root,
    };
    static const struct uat_guard_ops uops_l2 = {
        .pa_safe = fake_dart_pa_safe,
        .read_page = fake_uat_read_page,
        .hw_read64 = fake_uat_read64_l2,
        .hw_write64 = fake_uat_write64_l2,
    };

    struct attest_uat_guard ug_ttbat, ug_root, ug_l2;
    assert(attest_uat_guard_init(&ug_ttbat, ATTEST_UAT_TTBAT, DART_G_PG_SIZE, us0, us1, us2,
                                 &uops_ttbat, uenv) == 0);
    assert(attest_uat_guard_init(&ug_root, ATTEST_UAT_L1_ROOT, 2U * DART_G_PG_SIZE, us0, us1, us2,
                                 &uops_root, uenv) == 0);
    assert(attest_uat_guard_init(&ug_l2, ATTEST_UAT_L2_TABLE, DART_G_PG_SIZE, us0, us1, us2,
                                 &uops_l2, uenv) == 0);

    uenv->l1[0] = FAKE_GUEST_L2A_PA | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;
    uenv->l2[0] = FAKE_GUEST_L2B_PA | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;
    uenv->l3[0] = FAKE_SAFE_DATA_PA | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;

    /* Valid 3-level GPU VM context written to TTBAT[0].ttb0 -> ALLOWED. */
    v = FAKE_GUEST_L1_PA | UAT_G_DESC_VALID;
    assert(attest_uat_guard_mmio(&ug_ttbat, 0, &v, true, 3));
    assert(uenv->ttbat[0] == v && ug_ttbat.audited_writes == 1);

    /* G15/G16/G17 shared L2 table: safe L3 table pointer -> ALLOWED. */
    v = FAKE_GUEST_L2B_PA | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;
    assert(attest_uat_guard_mmio(&ug_l2, 0, &v, true, 3));
    assert(uenv->shared_l2[0] == v && ug_l2.audited_writes == 1);

    /* Multi-page gfx-shared-region (0x40000 on G16): reads of FW subtable page +0x4000 pass,
     * writes to FW subtable page +0x4000 are REFUSED fail-closed! */
    uenv->shared_root[DART_G_PTE_COUNT] = 0x123456789abcdef0ULL;
    v = 0;
    assert(attest_uat_guard_mmio(&ug_root, DART_G_PG_SIZE, &v, false, 3));
    assert(v == 0x123456789abcdef0ULL);
    v = FAKE_SAFE_DATA_PA | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;
    assert(attest_uat_guard_mmio(&ug_root, DART_G_PG_SIZE, &v, true, 3));
    assert(uenv->shared_root[DART_G_PTE_COUNT] == 0x123456789abcdef0ULL &&
           ug_root.blocked_unsafe == 1);

    /* Plant EL2 AK_priv leaf in L3 -> TTBAT, L1 root, AND shared L2 writes ALL REFUSED! */
    uenv->l3[1] = FAKE_EL2_AK_PA | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;
    v = FAKE_GUEST_L1_PA | UAT_G_DESC_VALID;
    assert(attest_uat_guard_mmio(&ug_ttbat, 16, &v, true, 3));
    assert(uenv->ttbat[2] == 0 && ug_ttbat.blocked_unsafe == 1);

    v = FAKE_GUEST_L2A_PA | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;
    assert(attest_uat_guard_mmio(&ug_root, 16, &v, true, 3));
    assert(uenv->shared_root[2] == 0 && ug_root.blocked_unsafe == 2);

    v = FAKE_GUEST_L2B_PA | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;
    assert(attest_uat_guard_mmio(&ug_l2, 8, &v, true, 3));
    assert(uenv->shared_l2[1] == 0 && ug_l2.blocked_unsafe == 1);

    /* Sub-64-bit write to TTBAT -> REFUSED fail-closed! */
    v = FAKE_GUEST_L1_PA | UAT_G_DESC_VALID;
    assert(attest_uat_guard_mmio(&ug_ttbat, 0, &v, true, 2));
    assert(ug_ttbat.blocked_malformed == 1);

    /* 4. M4+ 4-level T8110 DART (L0->L1->L2) + 4-level dart-sep shadow + UAT multi-width ops. */
    {
        /* 4a. Non-SEP 4-level T8110 DART: L0 -> L1 -> L2 -> leaf PA (with bits 38..39 masked). */
        struct fake_dart_env *e4 = calloc(1, sizeof(*e4));
        struct attest_dart_guard *g4 = calloc(1, sizeof(*g4));
        u64 *s3 = calloc(DART_G_PTE_COUNT, sizeof(u64));
        assert(e4 && g4 && s3);
        e4->regs[DART_G_PARAMS4 / 4U] = 16U;
        assert(attest_dart_guard_init(g4, false, 0, NULL, 0, 0, scratch, scratch_l2, &dops, e4) ==
               0);
        /* Without scratch_l3, TCR_FOUR_LEVEL is refused fail-closed. */
        v = DART_G_TCR_TRANSLATE | DART_G_TCR_FOUR_LEVEL;
        assert(attest_dart_guard_mmio(g4, DART_G_TCR_BASE, &v, true, 2));
        assert(e4->regs[DART_G_TCR_BASE / 4U] == 0 && g4->blocked_bad_ttbr == 1);

        /* With scratch_l3, TCR_FOUR_LEVEL is accepted and L0->L1->L2 is audited. */
        attest_dart_guard_set_scratch_l3(g4, s3);
        v = DART_G_TCR_TRANSLATE | DART_G_TCR_FOUR_LEVEL;
        assert(attest_dart_guard_mmio(g4, DART_G_TCR_BASE, &v, true, 2));
        assert(e4->regs[DART_G_TCR_BASE / 4U] == v && g4->guest_four_level[0]);

        /* L0=guest_l1[0x10] -> L1=guest_l1b[0] -> L2=guest_l2a[0] -> FAKE_SAFE_DATA_PA (+ bit38).
         */
        e4->guest_l1[0x10] = test_mk_pte(FAKE_GUEST_L1B_PA, DART_G_PTE_VALID);
        e4->guest_l1b[0] = test_mk_pte(FAKE_GUEST_L2A_PA, DART_G_PTE_VALID);
        e4->guest_l2a[0] = test_mk_pte(FAKE_SAFE_DATA_PA, DART_G_PTE_LEAF_FLAGS) | (1ULL << 38);
        v = test_mk_ttbr(FAKE_GUEST_L1_PA);
        assert(attest_dart_guard_mmio(g4, DART_G_TTBR_BASE, &v, true, 2));
        assert(e4->regs[DART_G_TTBR_BASE / 4U] == v && g4->guest_ttbr_valid[0]);

        /* Mutate leaf to EL2 AK_priv -> OP_SID flush kills SID 0 TTBR. */
        e4->guest_l2a[1] = test_mk_pte(FAKE_EL2_AK_PA, DART_G_PTE_LEAF_FLAGS);
        v = (DART_G_TLB_CMD_OP_SID << DART_G_TLB_CMD_OP_SHIFT) | 0U;
        assert(attest_dart_guard_mmio(g4, DART_G_TLB_CMD, &v, true, 2));
        assert(e4->regs[DART_G_TTBR_BASE / 4U] == 0 && !g4->guest_ttbr_valid[0]);

        /* 4b. 4-level dart-sep double-buffered shadow L0 -> L1 -> L2 with BIT(40) L0 slot 0x10. */
        memset(e4, 0, sizeof(*e4));
        struct attest_dart_guard *sg4 = calloc(1, sizeof(*sg4));
        u64 *sl0 = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl1 = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl1_aux = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl2_0 = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl2_1 = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl2_2 = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl0_b = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl1_b = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl1_aux_b = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl2_b0 = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl2_b1 = calloc(DART_G_PTE_COUNT, sizeof(u64));
        u64 *sl2_b2 = calloc(DART_G_PTE_COUNT, sizeof(u64));
        assert(sg4 && sl0 && sl1 && sl1_aux && sl2_0 && sl2_1 && sl2_2 && sl0_b && sl1_b &&
               sl1_aux_b && sl2_b0 && sl2_b1 && sl2_b2);
        u64 *sl2_vas_a[3] = {sl2_0, sl2_1, sl2_2};
        u64 sl2_pas_a[3] = {FAKE_SHADOW_L2_0, FAKE_SHADOW_L2_1, FAKE_SHADOW_L2_2};
        u64 *sl2_vas_b[3] = {sl2_b0, sl2_b1, sl2_b2};
        u64 sl2_pas_b[3] = {FAKE_SHADOW_L2_B0, FAKE_SHADOW_L2_B1, FAKE_SHADOW_L2_B2};
        struct attest_dart_shadow_cfg banks4[2] = {
            {sl1, FAKE_SHADOW_L1_PA, sl2_vas_a, sl2_pas_a, 3},
            {sl1_b, FAKE_SHADOW_L1_B_PA, sl2_vas_b, sl2_pas_b, 3},
        };
        struct attest_dart_shadow_l0_cfg l0_banks4[2] = {
            {sl0, FAKE_SHADOW_L1_PA + 0x40000ULL, sl1_aux, FAKE_SHADOW_L1_PA + 0x44000ULL},
            {sl0_b, FAKE_SHADOW_L1_PA + 0x48000ULL, sl1_aux_b, FAKE_SHADOW_L1_PA + 0x4c000ULL},
        };
        assert(attest_dart_guard_init(sg4, true, 0, banks4, DART_G_SHADOW_IOVA, FAKE_SHADOW_BUF,
                                      scratch, scratch_l2, &dops, e4) == 0);
        attest_dart_guard_set_scratch_l3(sg4, s3);
        assert(attest_dart_guard_set_shadow_l0(sg4, l0_banks4, 0x10U) == 0);
        assert(attest_dart_guard_set_shadow_out(sg4, DART_G_SHADOW_OUT_IOVA,
                                                FAKE_SHADOW_BUF + 0x4000ULL) == 0);
        /* Switch sep_sid to 4-level mode via TCR write -> HW TTBR switches to active bank's l0. */
        v = DART_G_TCR_TRANSLATE | DART_G_TCR_FOUR_LEVEL;
        assert(attest_dart_guard_mmio(sg4, DART_G_TCR_BASE, &v, true, 2));
        assert(sg4->guest_four_level[0]);
        assert(e4->regs[DART_G_TTBR_BASE / 4U] ==
               test_mk_ttbr(sg4->banks[sg4->active_bank].l0_pa));

        /* Install guest 4-level root: L0[0x10] -> L1=guest_l1b -> L2=guest_l2a (safe + EL2 AK). */
        u32 prev_bank = sg4->active_bank;
        e4->guest_l1[0x10] = test_mk_pte(FAKE_GUEST_L1B_PA, DART_G_PTE_VALID);
        e4->guest_l1b[0] = test_mk_pte(FAKE_GUEST_L2A_PA, DART_G_PTE_VALID);
        e4->guest_l2a[1] = test_mk_pte(FAKE_SAFE_DATA_PA, DART_G_PTE_LEAF_FLAGS);
        e4->guest_l2a[2] = test_mk_pte(FAKE_EL2_AK_PA, DART_G_PTE_LEAF_FLAGS);
        v = test_mk_ttbr(FAKE_GUEST_L1_PA);
        assert(attest_dart_guard_mmio(sg4, DART_G_TTBR_BASE, &v, true, 2));
        assert(sg4->active_bank == (prev_bank ^ 1U));
        assert(e4->regs[DART_G_TTBR_BASE / 4U] ==
               test_mk_ttbr(sg4->banks[sg4->active_bank].l0_pa));
        /* Safe BIT(40) IOVA resolves; EL2 AK stripped; both EL2 shadow slots refused to guest. */
        assert(attest_dart_guard_translate(sg4, 0x10000004000ULL) == FAKE_SAFE_DATA_PA);
        assert(attest_dart_guard_translate(sg4, 0x10000008000ULL) == 0);
        assert(attest_dart_guard_translate(sg4, 0x1003fffc000ULL) == 0);
        assert(attest_dart_guard_translate(sg4, 0x1003fff8000ULL) == 0);
        const struct attest_dart_shadow_bank *ab4 = &sg4->banks[sg4->active_bank];
        assert(ab4->l2[0][(DART_G_SHADOW_IOVA >> DART_G_PG_SHIFT) & 0x7ffU] ==
               test_mk_pte(FAKE_SHADOW_BUF, DART_G_PTE_LEAF_FLAGS));
        assert(ab4->l2[0][(DART_G_SHADOW_OUT_IOVA >> DART_G_PG_SHIFT) & 0x7ffU] ==
               test_mk_pte(FAKE_SHADOW_BUF + 0x4000ULL, DART_G_PTE_LEAF_FLAGS));

        /* 4c. GPU UAT multi-width reads (1/2/4/16/32B) and atomic STP/DC-ZVA writes (16B/64B). */
        u64 rpair[4] = {0, 0, 0, 0};
        uenv->ttbat[0] = 0x1122334455667788ULL;
        uenv->ttbat[1] = 0x99aabbccddeeff00ULL;
        assert(attest_uat_guard_mmio(&ug_ttbat, 0, rpair, false, 4));
        assert(rpair[0] == 0x1122334455667788ULL && rpair[1] == 0x99aabbccddeeff00ULL);
        u64 rnarrow = 0;
        assert(attest_uat_guard_mmio(&ug_ttbat, 2, &rnarrow, false, 1));
        assert(rnarrow == 0x5566ULL);
        assert(attest_uat_guard_mmio(&ug_ttbat, 4, &rnarrow, false, 2));
        assert(rnarrow == 0x11223344ULL);

        /* Atomic 16B STP where word 0 is valid and word 1 targets EL2 -> neither word commits! */
        u64 bad_stp[2] = {FAKE_GUEST_L1_PA | UAT_G_DESC_VALID, FAKE_EL2_AK_PA | UAT_G_DESC_VALID};
        uenv->l3[0] = FAKE_SAFE_DATA_PA | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;
        uenv->ttbat[4] = 0xdeadbeefULL;
        uenv->ttbat[5] = 0xcafebabeULL;
        assert(attest_uat_guard_mmio(&ug_ttbat, 32, bad_stp, true, 4));
        assert(uenv->ttbat[4] == 0xdeadbeefULL && uenv->ttbat[5] == 0xcafebabeULL);

        /* Safe 64B DC ZVA zeroing 8 consecutive TTBAT words succeeds atomically. */
        u64 zeros[8] = {0};
        assert(attest_uat_guard_mmio(&ug_ttbat, 64, zeros, true, 6));
        for (u32 k = 8; k < 16; k++)
            assert(uenv->ttbat[k] == 0);

        free(sl2_b2);
        free(sl2_b1);
        free(sl2_b0);
        free(sl1_aux_b);
        free(sl1_b);
        free(sl0_b);
        free(sl2_2);
        free(sl2_1);
        free(sl2_0);
        free(sl1_aux);
        free(sl1);
        free(sl0);
        free(sg4);
        free(s3);
        free(g4);
        free(e4);
    }

    free(us2);
    free(us1);
    free(us0);
    free(uenv);
    free(scratch_l2);
    free(scratch);
    free(tg);
    free(env);
}

/* ---- EL2 Attestation Engine (#89 TPM2 AK/PCR/Quote + SEP oska(9,2)) tests ---- */

struct fake_tpm_sep_env {
    u8 pcrs[ATTEST_PCR_COUNT][32];
    u32 pcr_counter;
    bool bump_pcr_mid_read;
    /* TPM2_Quote retry/error injection knobs */
    u32 quote_calls;
    u32 quote_retry_remaining;
    bool quote_inject_error;
    u16 quote_err_tag;
    u32 quote_err_hdr_len;
    size_t quote_err_wire_len;
    u32 quote_err_rc;
    int quote_fail_transport_on_call;
    bool quote_corrupt_ok_hdr_len;
    u8 first_quote_cmd[96];
    size_t first_quote_cmd_len;
    u8 last_sep_ool[4096];
    size_t last_sep_ool_len;
    u8 captured_binding_d[32];
};

static void wr_be16_t(u8 *p, u16 v)
{
    p[0] = (u8)(v >> 8);
    p[1] = (u8)v;
}

static void wr_be32_t(u8 *p, u32 v)
{
    p[0] = (u8)(v >> 24);
    p[1] = (u8)(v >> 16);
    p[2] = (u8)(v >> 8);
    p[3] = (u8)v;
}

static u32 rd_be32_t(const u8 *p)
{
    return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | (u32)p[3];
}

static int mock_tpm_exec(void *ctx, u8 locality, const u8 *cmd, size_t cmd_len, u8 *rsp,
                         size_t rsp_cap, size_t *rsp_len)
{
    struct fake_tpm_sep_env *e = ctx;
    assert(locality == ATTEST_TPM_LOCALITY_EL2 && cmd_len >= 10);
    u32 cc = rd_be32_t(cmd + 6);

    if (cc == 0x00000131U) {
        /* TPM2_CreatePrimary -> return #89 vector.json P-256 generator (G_x, G_y). */
        static const u8 gx[32] = {0x6b, 0x17, 0xd1, 0xf2, 0xe1, 0x2c, 0x42, 0x47, 0xf8, 0xbc, 0xe6,
                                  0xe5, 0x63, 0xa4, 0x40, 0xf2, 0x77, 0x03, 0x7d, 0x81, 0x2d, 0xeb,
                                  0x33, 0xa0, 0xf4, 0xa1, 0x39, 0x45, 0xd8, 0x98, 0xc2, 0x96};
        static const u8 gy[32] = {0x4f, 0xe3, 0x42, 0xe2, 0xfe, 0x1a, 0x7f, 0x9b, 0x8e, 0xe7, 0xeb,
                                  0x4a, 0x7c, 0x0f, 0x9e, 0x16, 0x2b, 0xce, 0x33, 0x57, 0x6b, 0x31,
                                  0x5e, 0xce, 0xcb, 0xb6, 0x40, 0x68, 0x37, 0xbf, 0x51, 0xf5};
        u8 pub[96];
        size_t p = 0;
        wr_be16_t(pub + p, ATTEST_TPM_ALG_ECC);
        p += 2;
        wr_be16_t(pub + p, ATTEST_TPM_ALG_SHA256);
        p += 2;
        wr_be32_t(pub + p, 0x00050072U);
        p += 4;
        wr_be16_t(pub + p, 0);
        p += 2;
        wr_be16_t(pub + p, ATTEST_TPM_ALG_NULL);
        p += 2;
        wr_be16_t(pub + p, ATTEST_TPM_ALG_ECDSA);
        p += 2;
        wr_be16_t(pub + p, ATTEST_TPM_ALG_SHA256);
        p += 2;
        wr_be16_t(pub + p, ATTEST_TPM_ECC_NIST_P256);
        p += 2;
        wr_be16_t(pub + p, ATTEST_TPM_ALG_NULL);
        p += 2;
        wr_be16_t(pub + p, 32);
        p += 2;
        memcpy(pub + p, gx, 32);
        p += 32;
        wr_be16_t(pub + p, 32);
        p += 2;
        memcpy(pub + p, gy, 32);
        p += 32;

        size_t pos = 0;
        wr_be16_t(rsp + pos, 0x8002U);
        pos += 2;
        pos += 4;
        wr_be32_t(rsp + pos, 0);
        pos += 4;
        wr_be32_t(rsp + pos, 0x80000001U); /* handle */
        pos += 4;
        wr_be32_t(rsp + pos, (u32)(2 + p));
        pos += 4;
        wr_be16_t(rsp + pos, (u16)p);
        pos += 2;
        memcpy(rsp + pos, pub, p);
        pos += p;
        wr_be32_t(rsp + 2, e->quote_corrupt_ok_hdr_len ? (u32)(pos + 4) : (u32)pos);
        assert(pos <= rsp_cap);
        *rsp_len = pos;
        return 0;
    }

    if (cc == 0x0000017eU) {
        /* TPM2_PCR_Read: mask0=0xff -> 8 digests [0..7]; mask1=0x5e -> 5 digests [8..12]. */
        u8 m0 = cmd[17], m1 = cmd[18], m2 = cmd[19];
        u32 start = (m0 == 0xffU) ? 0U : 8U;
        u32 count = (m0 == 0xffU) ? 8U : 5U;
        if (m1 == 0x5eU && e->bump_pcr_mid_read)
            e->pcr_counter++;
        size_t pos = 0;
        wr_be16_t(rsp + pos, 0x8001U);
        pos += 2;
        pos += 4;
        wr_be32_t(rsp + pos, 0);
        pos += 4;
        wr_be32_t(rsp + pos, e->pcr_counter);
        pos += 4;
        wr_be32_t(rsp + pos, 1U);
        pos += 4;
        wr_be16_t(rsp + pos, ATTEST_TPM_ALG_SHA256);
        pos += 2;
        rsp[pos++] = 3U;
        rsp[pos++] = m0;
        rsp[pos++] = m1;
        rsp[pos++] = m2;
        wr_be32_t(rsp + pos, count);
        pos += 4;
        for (u32 i = 0; i < count; i++) {
            wr_be16_t(rsp + pos, 32U);
            pos += 2;
            memcpy(rsp + pos, e->pcrs[start + i], 32);
            pos += 32;
        }
        wr_be32_t(rsp + 2, e->quote_corrupt_ok_hdr_len ? (u32)(pos + 4) : (u32)pos);
        assert(pos <= rsp_cap);
        *rsp_len = pos;
        return 0;
    }

    if (cc == 0x00000158U) {
        e->quote_calls++;
        if (e->quote_calls == 1) {
            assert(cmd_len <= sizeof(e->first_quote_cmd));
            memcpy(e->first_quote_cmd, cmd, cmd_len);
            e->first_quote_cmd_len = cmd_len;
        } else {
            /* Every retry must resubmit the exact byte-identical command buffer. */
            assert(cmd_len == e->first_quote_cmd_len);
            assert(memcmp(cmd, e->first_quote_cmd, cmd_len) == 0);
        }

        if (e->quote_fail_transport_on_call > 0 &&
            (int)e->quote_calls == e->quote_fail_transport_on_call)
            return -1;

        if (e->quote_inject_error) {
            size_t wlen = e->quote_err_wire_len;
            assert(wlen >= 10 && wlen <= rsp_cap);
            memset(rsp, 0, wlen);
            wr_be16_t(rsp, e->quote_err_tag);
            wr_be32_t(rsp + 2, e->quote_err_hdr_len);
            wr_be32_t(rsp + 6, e->quote_err_rc);
            *rsp_len = wlen;
            return 0;
        }

        if (e->quote_retry_remaining > 0) {
            e->quote_retry_remaining--;
            wr_be16_t(rsp, 0x8001U);
            wr_be32_t(rsp + 2, 10U);
            wr_be32_t(rsp + 6, 0x922U);
            *rsp_len = 10U;
            return 0;
        }

        /* TPM2_Quote: build exact TPMS_ATTEST (extraData=N, pcrSelect=#89, pcrDigest=P) + sig. */
        const u8 *nonce = cmd + 10 + 4 + 4 + 9 + 2;
        u8 comp[32];
        sha256(e->pcrs, sizeof(e->pcrs), comp);

        u8 tpms[256];
        size_t t = 0;
        wr_be32_t(tpms + t, 0xff544347U);
        t += 4;
        wr_be16_t(tpms + t, 0x8018U);
        t += 2;
        wr_be16_t(tpms + t, 4U);
        t += 2;
        memset(tpms + t, 0xaa, 4);
        t += 4;
        wr_be16_t(tpms + t, 32U);
        t += 2;
        memcpy(tpms + t, nonce, 32);
        t += 32;
        memset(tpms + t, 0x11, 25); /* clockInfo + firmwareVersion */
        t += 25;
        static const u8 sel[10] = {0, 0, 0, 1, 0, 0x0b, 3, 0xff, 0x5e, 0};
        memcpy(tpms + t, sel, sizeof(sel));
        t += sizeof(sel);
        wr_be16_t(tpms + t, 32U);
        t += 2;
        memcpy(tpms + t, comp, 32);
        t += 32;

        u8 sig[72];
        size_t s = 0;
        wr_be16_t(sig + s, ATTEST_TPM_ALG_ECDSA);
        s += 2;
        wr_be16_t(sig + s, ATTEST_TPM_ALG_SHA256);
        s += 2;
        wr_be16_t(sig + s, 32U);
        s += 2;
        memset(sig + s, 0x22, 32);
        s += 32;
        wr_be16_t(sig + s, 32U);
        s += 2;
        memset(sig + s, 0x33, 32);
        s += 32;

        size_t pos = 0;
        wr_be16_t(rsp + pos, 0x8002U);
        pos += 2;
        pos += 4;
        wr_be32_t(rsp + pos, 0);
        pos += 4;
        wr_be32_t(rsp + pos, (u32)(2 + t + s));
        pos += 4;
        wr_be16_t(rsp + pos, (u16)t);
        pos += 2;
        memcpy(rsp + pos, tpms, t);
        pos += t;
        memcpy(rsp + pos, sig, s);
        pos += s;
        wr_be32_t(rsp + 2, e->quote_corrupt_ok_hdr_len ? (u32)(pos + 4) : (u32)pos);
        assert(pos <= rsp_cap);
        *rsp_len = pos;
        return 0;
    }

    return -1;
}

static int mock_sep_oska_exec(void *ctx, const u8 *ool_in, size_t ool_len, u8 *dev_out,
                              size_t dev_cap, size_t *dev_len_out)
{
    struct fake_tpm_sep_env *e = ctx;
    assert(ool_len <= sizeof(e->last_sep_ool));
    memcpy(e->last_sep_ool, ool_in, ool_len);
    e->last_sep_ool_len = ool_len;

    /* Self-check against our guest SEP gate: MUST parse cleanly as canonical oska(DAK=9)! */
    struct attest_sep_policy pol = {
        .blocked_oska_skt_mask = ~(1U << ATTEST_SEP_SYSKEY_UIK),
        .block_syskey_mutate = true,
        .block_boot_ep = true,
    };
    assert(attest_sep_gate_inspect_sks_ool(ool_in, ool_len, &pol) == ATTEST_SEP_DENY_DAK_ATTEST);

    /* Verify V1 SKS header digest matches SHA-256(ool[0x14..0x4c] || ool[0x54..ool_len])[:16]! */
    assert(ool_len >= ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN);
    u8 *digest_in = malloc(ool_len);
    assert(digest_in);
    memcpy(digest_in, ool_in + 0x14, 0x38);
    memcpy(digest_in + 0x38, ool_in + 0x54, ool_len - 0x54);
    u8 want_hdr_hash[32];
    sha256(digest_in, (u64)(0x38 + (ool_len - 0x54)), want_hdr_hash);
    free(digest_in);
    assert(memcmp(ool_in + 4, want_hdr_hash, 16) == 0);

    /* Verify body framing: variant=0, SKS_CLIENT_ID="LINUXSKS", keybag=0x1001, envelope=2. */
    const u8 *body = ool_in + ATTEST_SKS_IMAGE_HEADER_WIRE;
    const u8 client_id_le[8] = {'S', 'K', 'S', 'X', 'U', 'N', 'I', 'L'};
    assert(body[0] == 0 && body[1] == 0 && body[2] == 0 && body[3] == 0);
    assert(memcmp(body + 4, client_id_le, 8) == 0);
    assert(body[12] == 0x01 && body[13] == 0x10 && body[14] == 0 && body[15] == 0);
    assert(body[16] == 2 && body[17] == 0 && body[18] == 0 && body[19] == 0);

    /* Verify canonical key order: "o" < "rk" < "salt" < "skg" < "skt" (no "k" or "d"). */
    const u8 mk_o[3] = {0x0c, 0x01, 'o'};
    const u8 mk_rk[4] = {0x0c, 0x02, 'r', 'k'};
    const u8 mk_salt[8] = {0x0c, 0x04, 's', 'a', 'l', 't', 0x04, 0x20};
    const u8 mk_skg[5] = {0x0c, 0x03, 's', 'k', 'g'};
    const u8 mk_skt[5] = {0x0c, 0x03, 's', 'k', 't'};
    size_t pos_o = 0, pos_rk = 0, pos_salt = 0, pos_skg = 0, pos_skt = 0;
    for (size_t i = ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN; i < ool_len; i++) {
        if (!pos_o && i + sizeof(mk_o) <= ool_len && memcmp(ool_in + i, mk_o, sizeof(mk_o)) == 0)
            pos_o = i;
        if (!pos_rk && i + sizeof(mk_rk) <= ool_len &&
            memcmp(ool_in + i, mk_rk, sizeof(mk_rk)) == 0)
            pos_rk = i;
        if (!pos_salt && i + sizeof(mk_salt) + 32 <= ool_len &&
            memcmp(ool_in + i, mk_salt, sizeof(mk_salt)) == 0) {
            pos_salt = i;
            memcpy(e->captured_binding_d, ool_in + i + sizeof(mk_salt), 32);
        }
        if (!pos_skg && i + sizeof(mk_skg) <= ool_len &&
            memcmp(ool_in + i, mk_skg, sizeof(mk_skg)) == 0)
            pos_skg = i;
        if (!pos_skt && i + sizeof(mk_skt) <= ool_len &&
            memcmp(ool_in + i, mk_skt, sizeof(mk_skt)) == 0)
            pos_skt = i;
    }
    assert(pos_o > 0 && pos_o < pos_rk && pos_rk < pos_salt && pos_salt < pos_skg &&
           pos_skg < pos_skt);

    assert(dev_cap >= 128);
    dev_out[0] = 0x30;
    dev_out[1] = 0x7e;
    memset(dev_out + 2, 0x5a, 126);
    *dev_len_out = 128;
    return 0;
}

static void test_attest_engine_e2e_89(void)
{
    static const u32 idxs[ATTEST_PCR_COUNT] = {0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 14};
    struct fake_tpm_sep_env env;
    memset(&env, 0, sizeof(env));
    env.pcr_counter = 42;
    for (u32 i = 0; i < ATTEST_PCR_COUNT; i++)
        memset(env.pcrs[i], (int)idxs[i], 32);

    static const struct attest_engine_ops ops = {
        .tpm_exec = mock_tpm_exec,
        .sep_oska_exec = mock_sep_oska_exec,
    };

    struct attest_engine eng;
    assert(attest_engine_init(&eng, &ops, &env, true) == 0);
    assert(eng.ak_ready && eng.ak_handle == 0x80000001U);

    /* Verify AK SPKI & ak_hash match #89 vector.json byte-for-byte! */
    u8 want_ak_hash[32], want_d[32];
    hex_to_bytes("5cd252fb0ce8932436faf8ccd1040981b89ee4ad6b9fe9e2a2b7e71aacb27cd3", want_ak_hash,
                 32);
    hex_to_bytes("4a3b83272c965a453d6ead56aac7297ba6b2b124c188be326dafa76a0168b0ef", want_d, 32);
    assert(memcmp(eng.ak_hash, want_ak_hash, 32) == 0);

    /* Before SEP refkey is provisioned, engine fails closed with PREREQ (-3). */
    u8 nonce[32];
    for (u32 i = 0; i < 32; i++)
        nonce[i] = (u8)i;
    u8 *bundle = calloc(1, ATTEST_BUNDLE_MAX);
    u8 *scratch = calloc(1, ATTEST_PAGE_SIZE);
    assert(bundle && scratch);
    u32 blen = 0;
    assert(attest_engine_run(&eng, nonce, bundle, ATTEST_BUNDLE_MAX, &blen) == ATTEST_ST_PREREQ);

    /* Provision EL2 DER refkey + scratch and run full #89 end-to-end attestation! */
    static const u8 refkey[6] = {0x30, 0x04, 0x05, 0x00, 0x05, 0x00};
    eng.ool_scratch = scratch;
    eng.ool_scratch_cap = ATTEST_PAGE_SIZE;
    attest_engine_set_sep_key(&eng, 0x1001U, refkey, sizeof(refkey));
    assert(attest_engine_run(&eng, nonce, bundle, ATTEST_BUNDLE_MAX, &blen) == ATTEST_ST_OK);
    assert(attest_monitor_validate_bundle(bundle, blen) == 0);
    /* Verify SEP oska(9,2) received exact #89 vector.json binding digest d in "salt"! */
    assert(memcmp(env.captured_binding_d, want_d, 32) == 0);
    /* Verify EL2 OOL scratch was wiped after SEP call. */
    for (size_t i = 0; i < env.last_sep_ool_len; i++)
        assert(scratch[i] == 0);

    /* Non-DER refkey must fail closed in attest_engine_build_oska_dak_ool(). */
    static const u8 bad_rk[4] = {0xff, 0x01, 0x02, 0x03};
    size_t bad_len = 0;
    assert(attest_engine_build_oska_dak_ool(0x1001U, bad_rk, sizeof(bad_rk), want_d, scratch,
                                            ATTEST_PAGE_SIZE, &bad_len) != 0);

    /* Verify SKS reply image parser (positive + non-zero op_status + truncated). */
    u8 sks_rsp[0x54 + 8 + 4];
    memset(sks_rsp, 0, sizeof(sks_rsp));
    sks_rsp[0] = 0x50;
    sks_rsp[0x54 + 4] = 4;
    sks_rsp[0x54 + 8] = 0x30;
    sks_rsp[0x54 + 9] = 0x02;
    sks_rsp[0x54 + 10] = 0x05;
    sks_rsp[0x54 + 11] = 0x00;
    const u8 *parsed_blob = NULL;
    size_t parsed_len = 0;
    assert(attest_engine_parse_sks_reply(sks_rsp, sizeof(sks_rsp), &parsed_blob, &parsed_len) == 0);
    assert(parsed_len == 4 && parsed_blob[0] == 0x30);
    sks_rsp[0x54] = 1; /* non-zero op_status rejected */
    assert(attest_engine_parse_sks_reply(sks_rsp, sizeof(sks_rsp), &parsed_blob, &parsed_len) != 0);
    sks_rsp[0x54] = 0;
    sks_rsp[0x54 + 4] = 5; /* exceeds buffer length rejected */
    assert(attest_engine_parse_sks_reply(sks_rsp, sizeof(sks_rsp), &parsed_blob, &parsed_len) != 0);

    /* Mid-PCR-read counter bump fails closed with INTERNAL (-9). */
    env.bump_pcr_mid_read = true;
    assert(attest_engine_run(&eng, nonce, bundle, ATTEST_BUNDLE_MAX, &blen) == ATTEST_ST_INTERNAL);
    env.bump_pcr_mid_read = false;

    /* TPM_RC_RETRY (0x922) handling in attest_engine_quote(): bounded, exact, byte-identical. */
    u8 pcr_comp[32];
    sha256(env.pcrs, sizeof(env.pcrs), pcr_comp);
    u8 tpms_buf[ATTEST_TPMS_MAX];
    u8 sig_buf[ATTEST_SIG_MAX];
    u32 tpms_len = 0, sig_len = 0;

    /* 1. Normal path: 0 retries -> single submission. */
    env.quote_calls = 0;
    env.quote_retry_remaining = 0;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == 0);
    assert(env.quote_calls == 1);

    /* 2. Single TPM_RC_RETRY -> succeeds on 2nd byte-identical submission. */
    env.quote_calls = 0;
    env.quote_retry_remaining = 1;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == 0);
    assert(env.quote_calls == 2 && env.quote_retry_remaining == 0);

    /* 3. Maximum 4 retries -> succeeds on 5th byte-identical submission. */
    env.quote_calls = 0;
    env.quote_retry_remaining = 4;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == 0);
    assert(env.quote_calls == 5 && env.quote_retry_remaining == 0);

    /* 4. Exhaustion: 5 retries -> fails closed after exactly 5 submissions. */
    env.quote_calls = 0;
    env.quote_retry_remaining = 5;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == -1);
    assert(env.quote_calls == 5 && env.quote_retry_remaining == 0);

    /* 5. Non-RETRY TPM error (TPM_RC_FAILURE 0x101) -> stops immediately after 1 call. */
    env.quote_calls = 0;
    env.quote_inject_error = true;
    env.quote_err_tag = 0x8001U;
    env.quote_err_hdr_len = 10U;
    env.quote_err_wire_len = 10U;
    env.quote_err_rc = 0x101U;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == -1);
    assert(env.quote_calls == 1);

    /* 6. Wrong tag (0x8002) with rc=0x922 -> not retried, stops after 1 call. */
    env.quote_calls = 0;
    env.quote_err_tag = 0x8002U;
    env.quote_err_rc = 0x922U;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == -1);
    assert(env.quote_calls == 1);

    /* 7. Inconsistent header responseSize (12 != 10) with rc=0x922 -> not retried. */
    env.quote_calls = 0;
    env.quote_err_tag = 0x8001U;
    env.quote_err_hdr_len = 12U;
    env.quote_err_wire_len = 10U;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == -1);
    assert(env.quote_calls == 1);

    /* 8. Trailing bytes (wire_len=12 != 10) with rc=0x922 -> not retried. */
    env.quote_calls = 0;
    env.quote_err_hdr_len = 10U;
    env.quote_err_wire_len = 12U;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == -1);
    assert(env.quote_calls == 1);
    env.quote_inject_error = false;

    /* 9. Transport failure on 1st call and after 1 retry -> stops immediately. */
    env.quote_calls = 0;
    env.quote_retry_remaining = 3;
    env.quote_fail_transport_on_call = 1;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == -1);
    assert(env.quote_calls == 1);

    env.quote_calls = 0;
    env.quote_retry_remaining = 3;
    env.quote_fail_transport_on_call = 2;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == -1);
    assert(env.quote_calls == 2);
    env.quote_fail_transport_on_call = 0;
    env.quote_retry_remaining = 0;

    /* 10. Success response with mismatched header responseSize -> rejected fail-closed. */
    env.quote_calls = 0;
    env.quote_corrupt_ok_hdr_len = true;
    assert(attest_engine_quote(&eng, nonce, pcr_comp, tpms_buf, sizeof(tpms_buf), &tpms_len,
                               sig_buf, sizeof(sig_buf), &sig_len) == -1);
    assert(env.quote_calls == 1);
    env.quote_corrupt_ok_hdr_len = false;

    free(scratch);
    free(bundle);
}

struct mock_live_sep_ctx {
    struct attest_sep_gate *gate;
    struct mock_sep_hw *hw;
    const struct attest_sep_hw_ops *hw_ops;
    struct fake_tpm_sep_env *tpm_env;
};

static int mock_live_tpm_exec(void *ctx, u8 locality, const u8 *cmd, size_t cmd_len, u8 *rsp_out,
                              size_t rsp_cap, size_t *rsp_len_out)
{
    struct mock_live_sep_ctx *c = ctx;
    return mock_tpm_exec(c->tpm_env, locality, cmd, cmd_len, rsp_out, rsp_cap, rsp_len_out);
}

static int mock_live_sep_exec(void *ctx, const u8 *ool_in, size_t ool_len, u8 *dev_out,
                              size_t dev_cap, size_t *dev_len_out)
{
    struct mock_live_sep_ctx *c = ctx;
    /* Inspect whether EL2 sent "oc" or "oska" to switch mock SEP reply framing cleanly. */
    const u8 mk_oc[6] = {0x0c, 0x01, 'o', 0x0c, 0x02, 'o'};
    bool is_oc = false;
    for (size_t i = ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN;
         i + sizeof(mk_oc) + 1 <= ool_len; i++) {
        if (memcmp(ool_in + i, mk_oc, sizeof(mk_oc)) == 0 && ool_in[i + sizeof(mk_oc)] == 'c')
            is_oc = true;
    }
    c->hw->reply_as_refkey = is_oc;
    return attest_sep_channel_oska_exec(c->gate, c->hw_ops, c->hw, ool_in, ool_len, dev_out,
                                        dev_cap, dev_len_out);
}

static void test_sep_el2_refkey_provision_and_attest(void)
{
    /* 1. Verify canonical SKS V1 "oc" OOL builder for Variant5 (env=2 -> kt=5) & Sepos13 (env=3 ->
     * kt=4). */
    u8 ool[160];
    size_t ool_len = 0;
    assert(attest_engine_build_create_refkey_ool(0x1001U, 2U, ool, sizeof(ool), &ool_len) == 0);
    assert(ool_len == ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN + 32U);
    /* Verify V1 16-byte truncated SHA-256 header digest over hdr[0x10..0x48] || body. */
    u8 preimage[160];
    memcpy(preimage, ool + 0x14, 0x38);
    memcpy(preimage + 0x38, ool + 0x54, ool_len - 0x54);
    u8 digest[32];
    sha256(preimage, 0x38 + (ool_len - 0x54), digest);
    assert(memcmp(ool + 4, digest, 16) == 0);
    /* Verify canonical DER SET { bc=9, kt=5, o="oc" } exact bytes. */
    static const u8 want_v5[29] = {
        0x31, 0x1b, 0x30, 0x07, 0x0c, 0x02, 'b',  'c',  0x02, 0x01, 0x09, 0x30, 0x07, 0x0c, 0x02,
        'k',  't',  0x02, 0x01, 0x05, 0x30, 0x07, 0x0c, 0x01, 'o',  0x0c, 0x02, 'o',  'c',
    };
    assert(memcmp(ool + ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN, want_v5,
                  sizeof(want_v5)) == 0);

    /* Sepos13 (env=3 -> kt=4). */
    assert(attest_engine_build_create_refkey_ool(0xfffcU, 3U, ool, sizeof(ool), &ool_len) == 0);
    assert(ool[ATTEST_SKS_IMAGE_HEADER_WIRE + 16] == 3U);
    assert(ool[ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN + 19] == 4U);

    /* Reject unsupported envelopes and undersized buffer. */
    assert(attest_engine_build_create_refkey_ool(0x1001U, 0U, ool, sizeof(ool), &ool_len) != 0);
    assert(attest_engine_build_create_refkey_ool(0x1001U, 1U, ool, sizeof(ool), &ool_len) != 0);
    assert(attest_engine_build_create_refkey_ool(0x1001U, 4U, ool, sizeof(ool), &ool_len) != 0);
    assert(attest_engine_build_create_refkey_ool(0x1001U, 2U, ool, 100U, &ool_len) != 0);

    /* 2. Passive keybag/envelope latch from allowed guest PERFORM_OP + live EL2 refkey provision ->
     * attest_engine_run() over attest_sep_channel_oska_exec(). */
    struct mock_guest_mem *gm = calloc(1, sizeof(*gm));
    u8 *sh_in = calloc(1, 16384);
    u8 *sh_out = calloc(1, 16384);
    u8 *bundle = calloc(1, ATTEST_BUNDLE_MAX);
    assert(gm && sh_in && sh_out && bundle);
    gm->base_iova = 0x10000200000ULL;
    gm->size = sizeof(gm->buf);

    struct attest_sep_gate gate;
    attest_sep_gate_init(&gate, 0x800000000ULL, 0x400000ULL, DART_G_SHADOW_IOVA, sh_in, 16384,
                         mock_read_guest, gm);
    gate.shadow_out_iova = DART_G_SHADOW_OUT_IOVA;
    gate.shadow_out_buf = sh_out;
    gate.shadow_out_cap = 16384;

    u64 m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_IN_SIZE << 16) |
            ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (16384ULL << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_IN_ADDR << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x10000200000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_OUT_SIZE << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (8192ULL << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_OUT_ADDR << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x10000240000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);

    /* Guest sends an allowed SKS PERFORM_OP ("osgn") with keybag_handle=0x1001, envelope=2. */
    assert(!gate.guest_sks_bag_seen);
    u8 guest_der[128];
    size_t dlen = build_der_dict("osgn", false, 0, false, 0, guest_der);
    size_t ilen = build_sks_perform_img(guest_der, dlen, gm->buf, sizeof(gm->buf));
    gm->buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 12] = 0x01;
    gm->buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 13] = 0x10;
    gm->buf[ATTEST_SKS_IMAGE_HEADER_WIRE + 16] = 2U;
    u64 gmsg = make_sks_msg(ATTEST_SKS_OP_PERFORM_OP, 0x60U, (u16)ilen);
    assert(attest_sep_gate_mbox_send(&gate, &gmsg) == ATTEST_SEP_ALLOW);
    assert(gate.guest_sks_bag_seen && !gate.guest_sks_designated_seen &&
           gate.guest_sks_keybag_handle == 0x1001U && gate.guest_sks_envelope_ver == 2U);

    /* Subsequent guest CHANGE_LOCK_STATE(0x04) unlock of permanent designated handle (-1000)
     * upgrades EL2's latched keybag handle to the permanent unlocked designated bag. */
    memset(gm->buf, 0, 128);
    wr_le32(gm->buf + 0, ATTEST_SKS_IMAGE_HEADER_SIZE);
    wr_le32(gm->buf + ATTEST_SKS_IMAGE_OFF_VERSION, 1U);
    wr_le32(gm->buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 12, (u32)(-1000));
    wr_le32(gm->buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 16, ATTEST_SKS_LOCK_STATE_UNLOCKED);
    u64 umsg = make_sks_msg(ATTEST_SKS_OP_CHANGE_LOCK_STATE, 0x61U, 128);
    assert(attest_sep_gate_mbox_send(&gate, &umsg) == ATTEST_SEP_ALLOW);
    assert(gate.guest_sks_designated_seen && (int32_t)gate.guest_sks_keybag_handle == -1000 &&
           gate.guest_sks_envelope_ver == 2U);

    /* Guest drains both SKS replies so guest_sks_in_flight returns to 0. */
    struct mock_sep_hw hw;
    memset(&hw, 0, sizeof(hw));
    hw.cur_out_iova = 0x10000240000ULL;
    hw.cur_out_size = 8192U;
    hw.shadow_out_buf = sh_out;
    static const struct attest_sep_hw_ops hw_ops = {
        .read32 = mock_sep_hw_read32,
        .read64 = mock_sep_hw_read64,
        .write64 = mock_sep_hw_write64,
        .max_polls = 64,
    };
    mock_sep_hw_push_rx(&hw,
                        (u64)ATTEST_SEP_EP_SKS_DEFAULT |
                            ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) |
                            (0x60ULL << 16),
                        0);
    mock_sep_hw_push_rx(&hw,
                        (u64)ATTEST_SEP_EP_SKS_DEFAULT |
                            ((u64)(ATTEST_SKS_OP_CHANGE_LOCK_STATE | ATTEST_SKS_REPLY_BIT) << 8) |
                            (0x61ULL << 16),
                        0);
    u64 rxv[2] = {0, 0};
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, rxv, 4, &hw_ops, &hw));
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, rxv, 4, &hw_ops, &hw));
    assert(gate.guest_sks_in_flight == 0);

    static const u32 idxs[ATTEST_PCR_COUNT] = {0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 14};
    struct fake_tpm_sep_env tpm_env;
    memset(&tpm_env, 0, sizeof(tpm_env));
    tpm_env.pcr_counter = 7;
    for (u32 i = 0; i < ATTEST_PCR_COUNT; i++)
        memset(tpm_env.pcrs[i], (int)idxs[i], 32);

    struct mock_live_sep_ctx lctx = {
        .gate = &gate,
        .hw = &hw,
        .hw_ops = &hw_ops,
        .tpm_env = &tpm_env,
    };
    static const struct attest_engine_ops lops = {
        .tpm_exec = mock_live_tpm_exec,
        .sep_oska_exec = mock_live_sep_exec,
    };
    struct attest_engine eng;
    assert(attest_engine_init(&eng, &lops, &lctx, true) == 0);
    assert(!eng.sep_ready);

    /* Non-SET (0x30) ref-key reply fails closed and wipes EL2 refkey_buf. */
    u8 el2_rk[64];
    memset(el2_rk, 0xaa, sizeof(el2_rk));
    hw.inject_bad_refkey = true;
    assert(attest_engine_provision_refkey(&eng, gate.guest_sks_keybag_handle,
                                          gate.guest_sks_envelope_ver, el2_rk,
                                          sizeof(el2_rk)) != 0);
    assert(!eng.sep_ready);
    for (size_t i = 0; i < sizeof(el2_rk); i++)
        assert(el2_rk[i] == 0);
    hw.inject_bad_refkey = false;

    /* Valid DER SET ref-key reply provisions EL2 ref-key and enables full #89 attest_engine_run().
     */
    hw.inject_interleaved = true;
    assert(attest_engine_provision_refkey(&eng, gate.guest_sks_keybag_handle,
                                          gate.guest_sks_envelope_ver, el2_rk,
                                          sizeof(el2_rk)) == 0);
    assert(eng.sep_ready && eng.el2_refkey == el2_rk && eng.el2_refkey_len == 6U &&
           eng.sks_envelope_ver == 2U);
    assert(gate.guest_rx_count == 2); /* interleaved Touch ID + HWRNG preserved */

    u8 nonce[32];
    for (u32 i = 0; i < 32; i++)
        nonce[i] = (u8)i;
    u32 blen = 0;
    assert(attest_engine_run(&eng, nonce, bundle, ATTEST_BUNDLE_MAX, &blen) == ATTEST_ST_OK);
    assert(attest_monitor_validate_bundle(bundle, blen) == 0);
    assert(hw.cur_out_iova == 0x10000240000ULL && hw.cur_out_size == 8192U);
    assert(gate.guest_rx_count == 4);

    free(bundle);
    free(sh_out);
    free(sh_in);
    free(gm);
}

static void test_sep_designate_and_nonwedging_denial(void)
{
    struct mock_guest_mem *gctx = calloc(1, sizeof(*gctx));
    u8 *sh_in = calloc(1, 0x4000);
    assert(gctx && sh_in);

    gctx->base_iova = 0x10000100000ULL;
    gctx->size = sizeof(gctx->buf);
    u8 *gm = gctx->buf;

    struct attest_sep_gate gate;
    attest_sep_gate_init(&gate, 0x800000000ULL, 0x400000ULL, 0, sh_in, 0x4000, mock_read_guest,
                         gctx);
    gate.shadow_iova = 0x7fc00000ULL;

    u64 m = (u64)ATTEST_SEP_EP_CONTROL | (0x10ULL << 8) | ((u64)ATTEST_SEP_CTL_IN_SIZE << 16) |
            ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (0x4000ULL << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | (0x11ULL << 8) | ((u64)ATTEST_SEP_CTL_IN_ADDR << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((gctx->base_iova >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);

    /* 1. Passive observation of DESIGNATE_KEYBAG (0x0d) on Variant5 (variant=5 -> env=2). */
    memset(gm, 0, 256);
    gm[0] = ATTEST_SKS_IMAGE_HEADER_SIZE;
    gm[ATTEST_SKS_IMAGE_OFF_VERSION] = 1;
    u8 *body = gm + ATTEST_SKS_IMAGE_HEADER_WIRE;
    body[0] = 5;  /* Variant5 designate variant */
    body[12] = 7; /* source_handle = 7 */
    u32 neg1000 = (u32)(-1000);
    body[16] = (u8)(neg1000 & 0xffU);
    body[17] = (u8)((neg1000 >> 8) & 0xffU);
    body[18] = (u8)((neg1000 >> 16) & 0xffU);
    body[19] = (u8)((neg1000 >> 24) & 0xffU);
    size_t dlen = ATTEST_SKS_IMAGE_HEADER_WIRE + 24U;
    m = (u64)ATTEST_SEP_EP_SKS_DEFAULT | ((u64)ATTEST_SKS_OP_DESIGNATE_KEYBAG << 8) |
        (0x62ULL << 16) | ((u64)dlen << 48);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    assert(gate.guest_sks_designated_seen);
    assert((int32_t)gate.guest_sks_keybag_handle == -1000);
    assert(gate.guest_sks_source_handle == 7U);
    assert(gate.guest_sks_envelope_ver == 2U);

    /* 2. Denied guest oskc2(DAK) pushes a synthetic -13 (0xf3) SKS reply into guest_rx. */
    static const u8 dak_oskc2_der[] = {
        0x31, 0x20, 0x30, 0x0a, 0x0c, 0x01, 'o', 0x0c, 0x05, 'o',  's',  'k',
        'c',  '2',  0x30, 0x08, 0x0c, 0x03, 's', 'k',  'g',  0x02, 0x01, 0x02,
        0x30, 0x08, 0x0c, 0x03, 's',  'k',  't', 0x02, 0x01, 0x09,
    };
    memset(gm, 0, 256);
    gm[0] = ATTEST_SKS_IMAGE_HEADER_SIZE;
    gm[ATTEST_SKS_IMAGE_OFF_VERSION] = 1;
    body[16] = 2;
    body[20] = (u8)sizeof(dak_oskc2_der);
    memcpy(body + 24, dak_oskc2_der, sizeof(dak_oskc2_der));
    size_t pad = ((size_t)0 - sizeof(dak_oskc2_der)) & 3U;
    size_t olen = ATTEST_SKS_IMAGE_HEADER_WIRE + 24U + sizeof(dak_oskc2_der) + pad;
    m = (u64)ATTEST_SEP_EP_SKS_DEFAULT | ((u64)ATTEST_SKS_OP_PERFORM_OP << 8) | (0x63ULL << 16) |
        ((u64)olen << 48);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_DENY_DAK_ATTEST);
    assert(gate.guest_rx_count == 1);

    struct mock_sep_hw hw;
    memset(&hw, 0, sizeof(hw));
    static const struct attest_sep_hw_ops hw_ops = {
        .read32 = mock_sep_hw_read32,
        .read64 = mock_sep_hw_read64,
        .write64 = mock_sep_hw_write64,
    };
    u64 ctrl = 0;
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_CTRL, &ctrl, 2, &hw_ops, &hw));
    assert((ctrl & ATTEST_SEP_MBOX_CTRL_EMPTY) == 0);
    u64 rxv[2] = {0, 0};
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, rxv, 4, &hw_ops, &hw));
    assert((rxv[0] & 0xffU) == ATTEST_SEP_EP_SKS_DEFAULT);
    assert(((rxv[0] >> 8) & 0xffU) == (ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT));
    assert(((rxv[0] >> 16) & 0xffU) == 0x63U);
    assert(((rxv[0] >> 24) & 0xffU) == ATTEST_SKS_STATUS_EACCES);
    assert(((rxv[0] >> 48) & 0xffffU) == 0U);
    assert(gate.guest_rx_count == 0);

    free(sh_in);
    free(gctx);
}

static bool mock_write_guest_buf(void *ctx, u64 guest_iova, const u8 *src, size_t len)
{
    struct mock_guest_mem *gm = ctx;
    if (guest_iova < gm->base_iova || guest_iova - gm->base_iova > gm->size ||
        len > gm->size - (guest_iova - gm->base_iova))
        return false;
    memcpy(gm->buf + (guest_iova - gm->base_iova), src, len);
    return true;
}

struct mock_clock_hw {
    struct mock_sep_hw base;
    u64 ticks;
    u32 empty_polls_left;
    u32 ctl_writes;
    u64 delayed_m0;
    u64 delayed_m1;
};

static u64 mock_clock_now(void *ctx)
{
    struct mock_clock_hw *c = ctx;
    return c->ticks;
}

static u32 mock_clock_read32(void *ctx, u32 off)
{
    struct mock_clock_hw *c = ctx;
    if (off == ATTEST_SEP_MBOX_I2A_CTRL && c->empty_polls_left > 0) {
        c->empty_polls_left--;
        c->ticks += 10;
        if (c->empty_polls_left == 0 && c->delayed_m0 != 0) {
            mock_sep_hw_push_rx(&c->base, c->delayed_m0, c->delayed_m1);
            c->delayed_m0 = 0;
        }
        return ATTEST_SEP_MBOX_CTRL_EMPTY;
    }
    return mock_sep_hw_read32(&c->base, off);
}

static u64 mock_clock_read64(void *ctx, u32 off)
{
    struct mock_clock_hw *c = ctx;
    return mock_sep_hw_read64(&c->base, off);
}

static void mock_clock_write64(void *ctx, u32 off, u64 val)
{
    struct mock_clock_hw *c = ctx;
    if (off == ATTEST_SEP_MBOX_A2I_SEND0 && (val & 0xffU) == ATTEST_SEP_EP_CONTROL)
        c->ctl_writes++;
    mock_sep_hw_write64(&c->base, off, val);
}

static void test_sep_permanent_shadow_out_and_clock_timeout(void)
{
    struct mock_guest_mem *gm = calloc(1, sizeof(*gm));
    u8 *sh_in = calloc(1, 0x4000);
    u8 *sh_out = calloc(1, 0x4000);
    u8 *ool = calloc(1, 4096);
    assert(gm && sh_in && sh_out && ool);

    gm->base_iova = 0x10000201000ULL;
    gm->size = sizeof(gm->buf);

    struct attest_sep_gate gate;
    attest_sep_gate_init(&gate, 0x800000000ULL, 0x400000ULL, 0, sh_in, 0x4000, mock_read_guest, gm);
    gate.shadow_iova = DART_G_SHADOW_IOVA;
    gate.shadow_out_iova = DART_G_SHADOW_OUT_IOVA;
    gate.shadow_out_buf = sh_out;
    gate.shadow_out_cap = 0x4000;
    gate.write_guest = mock_write_guest_buf;

    /* 1. Boot-time EP_CONTROL registration redirects BOTH IN_ADDR and OUT_ADDR permanently. */
    u64 m = (u64)ATTEST_SEP_EP_CONTROL | (0x01ULL << 8) | ((u64)ATTEST_SEP_CTL_IN_SIZE << 16) |
            ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (0x8000ULL << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    assert((m >> 32) == 0x4000ULL);
    m = (u64)ATTEST_SEP_EP_CONTROL | (0x02ULL << 8) | ((u64)ATTEST_SEP_CTL_IN_ADDR << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x10000200000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    assert((m >> 32) == ((0x10000000000ULL | DART_G_SHADOW_IOVA) >> 12));

    m = (u64)ATTEST_SEP_EP_CONTROL | (0x03ULL << 8) | ((u64)ATTEST_SEP_CTL_OUT_SIZE << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (0x4000ULL << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    assert((m >> 32) == 0x4000ULL);
    m = (u64)ATTEST_SEP_EP_CONTROL | (0x04ULL << 8) | ((u64)ATTEST_SEP_CTL_OUT_ADDR << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x10000201000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    assert((m >> 32) == ((0x10000000000ULL | DART_G_SHADOW_OUT_IOVA) >> 12));
    assert(gate.shadow_out_redirected);

    /* 2. Guest SKS reply copied from shadow_out_buf into guest_sks_out_iova on I2A_RECV1 & wiped.
     */
    struct mock_clock_hw chw;
    memset(&chw, 0, sizeof(chw));
    chw.base.shadow_out_buf = sh_out;
    chw.base.reply_as_refkey = true;
    chw.base.cur_out_iova = 0x10000000000ULL | DART_G_SHADOW_OUT_IOVA;
    chw.base.cur_out_size = 0x4000;
    struct attest_sep_hw_ops hw_ops = {
        .read32 = mock_clock_read32,
        .read64 = mock_clock_read64,
        .write64 = mock_clock_write64,
        .now_ticks = mock_clock_now,
        .timeout_ticks = 5000ULL,
        .max_polls = 4U, /* deliberately tiny so wall clock must supersede max_polls */
    };

    memset(sh_out, 0, 128);
    for (size_t i = 0; i < 96; i++)
        sh_out[i] = (u8)(0xa0U + i);
    u64 guest_sks_rsp = (u64)ATTEST_SEP_EP_SKS_DEFAULT |
                        ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) |
                        (0x61ULL << 16) | (96ULL << 48);
    mock_sep_hw_push_rx(&chw.base, guest_sks_rsp, 0ULL);
    gate.guest_sks_in_flight = 1;

    u64 v[2] = {0, 0};
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, v, 3, &hw_ops, &chw));
    assert(v[0] == guest_sks_rsp && gate.guest_sks_in_flight == 1);
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV1, v, 3, &hw_ops, &chw));
    assert(gate.guest_sks_in_flight == 0);
    for (size_t i = 0; i < 96; i++) {
        assert(gm->buf[i] == (u8)(0xa0U + i));
        assert(sh_out[i] == 0);
    }

    /* 3. EL2 SKS call sends ZERO EP_CONTROL messages and waits 20 empty polls (> max_polls=4)
     * via now_ticks before draining the reply from shadow_out_buf. */
    size_t ool_len = 0;
    assert(attest_engine_build_create_refkey_ool((u32)(-1000), 2U, ool, 4096, &ool_len) == 0);
    chw.base.drop_sks_reply = false;
    chw.empty_polls_left = 20; /* 20 * 10 = 200 ticks < 5000 timeout, > max_polls=4 */
    chw.delayed_m0 = 0;
    u8 dev_out[128];
    size_t dev_len = 0;
    assert(attest_sep_channel_oska_exec(&gate, &hw_ops, &chw, ool, ool_len, dev_out,
                                        sizeof(dev_out), &dev_len) == 0);
    assert(chw.ctl_writes == 0 && chw.empty_polls_left == 0);
    assert(dev_len == 6 && dev_out[0] == 0x31);

    /* 4. Clock-based wait succeeds after 20 empty polls (> max_polls=4) and times out past 5000. */
    chw.base.drop_sks_reply = true;
    chw.empty_polls_left = 600; /* 600 * 10 = 6000 > timeout_ticks (5000) */
    assert(attest_sep_channel_oska_exec(&gate, &hw_ops, &chw, ool, ool_len, dev_out,
                                        sizeof(dev_out), &dev_len) == -1);
    assert(gate.last_el2_err == 3U && chw.ctl_writes == 0);

    free(ool);
    free(sh_out);
    free(sh_in);
    free(gm);
}

/* ---- Non-blocking EL2 SEP state machine, busy/scratch & cancel tests ---- */

struct async_sep_hw {
    struct attest_sep_msg tx[16];
    u32 tx_n;
    struct attest_sep_msg rx[16];
    u32 rx_head;
    u32 rx_count;
    u8 *shadow_out_buf;
    u64 ticks;
};

static u32 async_hw_read32(void *ctx, u32 off)
{
    struct async_sep_hw *h = ctx;
    if (off == ATTEST_SEP_MBOX_A2I_CTRL)
        return 0;
    if (off == ATTEST_SEP_MBOX_I2A_CTRL)
        return h->rx_count ? 0 : ATTEST_SEP_MBOX_CTRL_EMPTY;
    return 0;
}

static u64 async_hw_read64(void *ctx, u32 off)
{
    struct async_sep_hw *h = ctx;
    if (off == ATTEST_SEP_MBOX_I2A_RECV0)
        return h->rx_count ? h->rx[h->rx_head].msg0 : 0;
    if (off == ATTEST_SEP_MBOX_I2A_RECV1) {
        if (!h->rx_count)
            return 0;
        u64 m1 = h->rx[h->rx_head].msg1;
        h->rx_head = (h->rx_head + 1U) & 15U;
        h->rx_count--;
        return m1;
    }
    return 0;
}

static void async_hw_write64(void *ctx, u32 off, u64 val)
{
    struct async_sep_hw *h = ctx;
    if (off == ATTEST_SEP_MBOX_A2I_SEND0 && h->tx_n < 16)
        h->tx[h->tx_n].msg0 = val;
    else if (off == ATTEST_SEP_MBOX_A2I_SEND1 && h->tx_n < 16) {
        h->tx[h->tx_n].msg1 = val;
        h->tx_n++;
    }
}

static u64 async_hw_now(void *ctx)
{
    return ((struct async_sep_hw *)ctx)->ticks;
}

static void async_hw_push_rx(struct async_sep_hw *h, u64 m0, u64 m1)
{
    u32 tail = (h->rx_head + h->rx_count) & 15U;
    h->rx[tail].msg0 = m0;
    h->rx[tail].msg1 = m1;
    h->rx_count++;
}

static void async_write_fake_sks_reply(u8 *dst, const u8 *payload, size_t len)
{
    memset(dst, 0, 0x100);
    wr_le32(dst + 0, 0x50U);
    wr_le32(dst + 0x54, 0U);
    wr_le32(dst + 0x58, (u32)len);
    memcpy(dst + 0x5c, payload, len);
}

static void test_sep_async_busy_hold_and_cancel(void)
{
    struct mock_guest_mem *gm = calloc(1, sizeof(*gm));
    u8 *sh_in = calloc(1, 0x4000);
    u8 *sh_out = calloc(1, 0x4000);
    u8 *ool = calloc(1, 0x1000);
    u8 *bundle = calloc(1, ATTEST_BUNDLE_MAX);
    assert(gm && sh_in && sh_out && ool && bundle);
    gm->base_iova = 0x10000200000ULL;
    gm->size = sizeof(gm->buf);

    struct attest_sep_gate gate;
    attest_sep_gate_init(&gate, 0x800000000ULL, 0x400000ULL, DART_G_SHADOW_IOVA, sh_in, 0x4000,
                         mock_read_guest, gm);
    gate.shadow_out_iova = DART_G_SHADOW_OUT_IOVA;
    gate.shadow_out_buf = sh_out;
    gate.shadow_out_cap = 0x4000;
    gate.shadow_out_redirected = true;
    gate.write_guest = mock_write_guest_buf;

    u64 m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_IN_ADDR << 16) |
            ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x10000200000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_IN_SIZE << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (4096ULL << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_OUT_ADDR << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x10000240000ULL >> 12) << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);
    m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_OUT_SIZE << 16) |
        ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (8192ULL << 32);
    assert(attest_sep_gate_mbox_send(&gate, &m) == ATTEST_SEP_ALLOW);

    struct async_sep_hw hw;
    memset(&hw, 0, sizeof(hw));
    hw.shadow_out_buf = sh_out;
    static const struct attest_sep_hw_ops hw_ops = {
        .read32 = async_hw_read32,
        .read64 = async_hw_read64,
        .write64 = async_hw_write64,
        .now_ticks = async_hw_now,
        .timeout_ticks = 1000,
    };

    /* Blocker 1: guest SKS in flight -> BUSY and sh_in untouched byte-for-byte. */
    memset(sh_in, 0x5a, 256);
    gate.guest_sks_in_flight = 1;
    static const u8 refkey[6] = {0x31, 0x04, 0x05, 0x00, 0x05, 0x00};
    u8 binding_d[32];
    memset(binding_d, 0x33, sizeof(binding_d));
    size_t ool_len = 0;
    assert(attest_engine_build_oska_dak_ool(0x1001U, refkey, sizeof(refkey), binding_d, ool, 4096,
                                            &ool_len) == 0);
    u8 dev_out[128];
    memset(dev_out, 0xee, sizeof(dev_out));
    assert(attest_sep_channel_is_busy(&gate));
    assert(attest_sep_channel_start(&gate, &hw_ops, &hw, ool, ool_len, dev_out, sizeof(dev_out)) ==
           ATTEST_ST_BUSY);
    for (size_t i = 0; i < 256; i++)
        assert(sh_in[i] == 0x5a);
    gate.guest_sks_in_flight = 0;

    /* Blocker 3: non-blocking start -> PENDING, guest SKS held, EL2 reply hidden from Linux,
     * interleaved Touch ID reply delivered to Linux, held guest SKS flushed after completion. */
    assert(attest_sep_channel_start(&gate, &hw_ops, &hw, ool, ool_len, dev_out, sizeof(dev_out)) ==
           ATTEST_ST_PENDING);
    assert(hw.tx_n == 1 && gate.el2_req_state == ATTEST_SEP_REQ_WAIT_SKS);
    u8 el2_seq = (u8)((hw.tx[0].msg0 >> 16) & 0xffU);
    assert((el2_seq & 0xf0U) == ATTEST_SEP_EL2_SEQ_BASE);

    /* Guest submits a benign UIK SKS op while EL2 waits -> held in guest_sks_q, not sent to HW. */
    static const u8 uik_der[] = {
        0x31, 0x1f, 0x30, 0x09, 0x0c, 0x01, 'o', 0x0c, 0x04, 'o',  's',
        'k',  'a',  0x30, 0x08, 0x0c, 0x03, 's', 'k',  'g',  0x02, 0x01,
        0x02, 0x30, 0x08, 0x0c, 0x03, 's',  'k', 't',  0x02, 0x01, 0x02,
    };
    memset(gm->buf, 0, sizeof(gm->buf));
    wr_le32(gm->buf + 0, ATTEST_SKS_IMAGE_HEADER_SIZE);
    wr_le32(gm->buf + ATTEST_SKS_IMAGE_OFF_VERSION, 1);
    wr_le32(gm->buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 20, sizeof(uik_der));
    memcpy(gm->buf + ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN, uik_der,
           sizeof(uik_der));
    u32 pad = ((u32)0 - (u32)sizeof(uik_der)) & 3U;
    u16 uik_len =
        (u16)(ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN + sizeof(uik_der) + pad);
    u64 guest_sks_m0 = (u64)ATTEST_SEP_EP_SKS_DEFAULT | ((u64)ATTEST_SKS_OP_PERFORM_OP << 8) |
                       (0x60ULL << 16) | ((u64)uik_len << 48);
    bool held = false;
    assert(attest_sep_gate_mbox_commit(&gate, guest_sks_m0, 0, &hw_ops, &hw, &held) ==
           ATTEST_SEP_ALLOW);
    assert(held && gate.guest_sks_q_count == 1 && hw.tx_n == 1);

    /* Still no reply -> poll returns PENDING. */
    size_t out_len = 0;
    assert(attest_sep_channel_poll(&gate, &hw_ops, &hw, &out_len) == ATTEST_ST_PENDING);

    /* Interleaved guest Touch ID reply + EL2 reply arrive in HW FIFO; guest reads mbox_recv. */
    static const u8 fake_dev[16] = {0x30, 0x0e, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14};
    async_write_fake_sks_reply(sh_out, fake_dev, sizeof(fake_dev));
    u64 touch_m0 = 0x0000123400010008ULL;
    u64 el2_rsp0 = (u64)ATTEST_SEP_EP_SKS_DEFAULT |
                   ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) |
                   ((u64)el2_seq << 16) | (0x100ULL << 48);
    async_hw_push_rx(&hw, touch_m0, 0xaaaa5555ULL);
    async_hw_push_rx(&hw, el2_rsp0, 0);

    /* Guest receives ONLY touch_m0; EL2 reply is intercepted and hidden from Linux. */
    u64 rv[2] = {0, 0};
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, rv, 4, &hw_ops, &hw));
    assert(rv[0] == touch_m0 && rv[1] == 0xaaaa5555ULL && gate.guest_rx_count == 0);
    assert(gate.el2_req_state == ATTEST_SEP_REQ_DONE);

    /* Poll collects exact DER blob, resets to IDLE, and flushes held guest UIK SKS op to HW! */
    assert(attest_sep_channel_poll(&gate, &hw_ops, &hw, &out_len) == ATTEST_ST_OK);
    assert(out_len == sizeof(fake_dev) && memcmp(dev_out, fake_dev, sizeof(fake_dev)) == 0);
    assert(gate.guest_sks_q_count == 0 && gate.guest_sks_in_flight == 1 && hw.tx_n == 2);
    assert(hw.tx[1].msg0 == guest_sks_m0);

    /* Drain guest SKS reply so channel is idle again. */
    u64 gsks_rsp0 = (u64)ATTEST_SEP_EP_SKS_DEFAULT |
                    ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) |
                    (0x60ULL << 16);
    async_hw_push_rx(&hw, gsks_rsp0, 0);
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, rv, 4, &hw_ops, &hw));
    assert(gate.guest_sks_in_flight == 0);

    /* Guest SKS op committed in ATTEST_SEP_REQ_DONE (before READ/CLOSE poll) must go straight to
     * HW instead of stalling indefinitely if the attestation client stops polling. */
    memset(dev_out, 0xdd, sizeof(dev_out));
    assert(attest_sep_channel_start(&gate, &hw_ops, &hw, ool, ool_len, dev_out, sizeof(dev_out)) ==
           ATTEST_ST_PENDING);
    assert(hw.tx_n == 3);
    u8 el2_seq_done = (u8)((hw.tx[2].msg0 >> 16) & 0xffU);
    async_write_fake_sks_reply(sh_out, fake_dev, sizeof(fake_dev));
    u64 done_rsp0 = (u64)ATTEST_SEP_EP_SKS_DEFAULT |
                    ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) |
                    ((u64)el2_seq_done << 16) | (0x100ULL << 48);
    async_hw_push_rx(&hw, done_rsp0, 0);
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_CTRL, rv, 2, &hw_ops, &hw));
    assert(gate.el2_req_state == ATTEST_SEP_REQ_DONE);
    assert(gate.guest_sks_q_count == 0 && gate.guest_sks_in_flight == 0);

    held = true;
    assert(attest_sep_gate_mbox_commit(&gate, guest_sks_m0, 0, &hw_ops, &hw, &held) ==
           ATTEST_SEP_ALLOW);
    assert(!held && gate.guest_sks_q_count == 0 && gate.guest_sks_in_flight == 1);
    assert(hw.tx_n == 4 && hw.tx[3].msg0 == guest_sks_m0);

    assert(attest_sep_channel_poll(&gate, &hw_ops, &hw, &out_len) == ATTEST_ST_OK);
    assert(out_len == sizeof(fake_dev) && memcmp(dev_out, fake_dev, sizeof(fake_dev)) == 0);
    assert(gate.el2_req_state == ATTEST_SEP_REQ_IDLE);

    async_hw_push_rx(&hw, gsks_rsp0, 0);
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_RECV0, rv, 4, &hw_ops, &hw));
    assert(gate.guest_sks_in_flight == 0);

    /* Cancel on CLOSE: late EL2 reply is dropped silently and caller dev_out stays untouched. */
    memset(dev_out, 0xcc, sizeof(dev_out));
    assert(attest_sep_channel_start(&gate, &hw_ops, &hw, ool, ool_len, dev_out, sizeof(dev_out)) ==
           ATTEST_ST_PENDING);
    assert(hw.tx_n == 5);
    u8 el2_seq2 = (u8)((hw.tx[4].msg0 >> 16) & 0xffU);
    attest_sep_channel_cancel(&gate, &hw_ops, &hw);
    assert(gate.el2_req_cancelled && attest_sep_channel_is_busy(&gate));
    /* Queue a guest SKS op while cancelled EL2 reply is still in flight. */
    assert(attest_sep_gate_mbox_commit(&gate, guest_sks_m0, 0, &hw_ops, &hw, &held) ==
           ATTEST_SEP_ALLOW);
    assert(held && gate.guest_sks_q_count == 1);
    /* Late EL2 reply arrives: dropped cleanly, Linux sees EMPTY, dev_out stays 0xcc, guest flushed.
     */
    async_write_fake_sks_reply(sh_out, fake_dev, sizeof(fake_dev));
    u64 late_rsp0 = (u64)ATTEST_SEP_EP_SKS_DEFAULT |
                    ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) |
                    ((u64)el2_seq2 << 16) | (0x100ULL << 48);
    async_hw_push_rx(&hw, late_rsp0, 0);
    assert(attest_sep_gate_mbox_recv(&gate, ATTEST_SEP_MBOX_I2A_CTRL, rv, 2, &hw_ops, &hw));
    assert((rv[0] & ATTEST_SEP_MBOX_CTRL_EMPTY) != 0);
    assert(gate.el2_req_state == ATTEST_SEP_REQ_IDLE && !gate.el2_req_cancelled);
    for (size_t i = 0; i < sizeof(dev_out); i++)
        assert(dev_out[i] == 0xcc);
    assert(gate.guest_sks_q_count == 0 && gate.guest_sks_in_flight == 1 && hw.tx_n == 6);

    /* Non-blocking attest_engine_prepare_oska / finish_bundle + finish_provision_refkey. */
    static const u32 idxs[ATTEST_PCR_COUNT] = {0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 14};
    struct fake_tpm_sep_env tpm_env;
    memset(&tpm_env, 0, sizeof(tpm_env));
    tpm_env.pcr_counter = 11;
    for (u32 i = 0; i < ATTEST_PCR_COUNT; i++)
        memset(tpm_env.pcrs[i], (int)idxs[i], 32);
    static const struct attest_engine_ops eops = {
        .tpm_exec = mock_live_tpm_exec,
        .sep_oska_exec = NULL,
    };
    struct mock_live_sep_ctx lctx = {.tpm_env = &tpm_env};
    struct attest_engine eng;
    assert(attest_engine_init(&eng, &eops, &lctx, true) == 0);
    u8 rk_buf[64];
    memcpy(rk_buf, refkey, sizeof(refkey));
    assert(attest_engine_finish_provision_refkey(&eng, 0x1001U, 2U, rk_buf, sizeof(rk_buf),
                                                 sizeof(refkey)) == 0);
    eng.sep_ready = true;
    struct attest_engine_tx tx;
    u8 nonce[32];
    memset(nonce, 0x11, sizeof(nonce));
    size_t prep_len = 0;
    assert(attest_engine_prepare_oska(&eng, nonce, &tx, ool, 4096, &prep_len) == ATTEST_ST_OK);
    u32 blen = 0;
    assert(attest_engine_finish_bundle(&tx, fake_dev, sizeof(fake_dev), bundle, ATTEST_BUNDLE_MAX,
                                       &blen) == ATTEST_ST_OK);
    assert(attest_monitor_validate_bundle(bundle, blen) == 0);

    free(bundle);
    free(ool);
    free(sh_out);
    free(sh_in);
    free(gm);
}

int main(void)
{
    test_binding_vector_89();
    test_smccc_lifecycle_and_errors();
    test_sep_mediation_gate();
    test_sep_el2_channel_and_demux();
    test_sep_el2_refkey_provision_and_attest();
    test_sep_designate_and_nonwedging_denial();
    test_sep_permanent_shadow_out_and_clock_timeout();
    test_sep_async_busy_hold_and_cancel();
    test_dart_sep_shadow_guard();
    test_platform_dma_guards();
    test_attest_engine_e2e_89();
    printf("attest_monitor_host: all tests passed\n");
    return 0;
}
