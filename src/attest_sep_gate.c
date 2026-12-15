/* SPDX-License-Identifier: MIT */
/*
 * EL2 SEP mediation gate implementation (aurora-platform#89 exclusive origin).
 *
 * Pure freestanding C (zero heap allocations, bounded non-recursive DER parser)
 * so the exact same code runs in EL2, in the QEMU EL2 fixture, and under host
 * ASan/UBSan tests.
 */

#include "attest_sep_gate.h"
#include "attest_monitor.h"

#ifdef ATTEST_MONITOR_HOST
#include <string.h>
#else
#include "string.h"
#endif

#define DER_TAG_INTEGER 0x02U
#define DER_TAG_UTF8    0x0cU
#define DER_TAG_SEQ     0x30U
#define DER_TAG_SET     0x31U

#define SKS_MAX_DER_ENTRIES 64U

static u32 sep_get_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static bool der_next_tlv(const u8 *buf, size_t end, size_t *pos, u8 *tag_out, const u8 **val_out,
                         size_t *val_len_out)
{
    size_t i = *pos;
    if (i + 2 > end)
        return false;

    u8 tag = buf[i++];
    if ((tag & 0x1fU) == 0x1fU)
        return false;

    u8 lb = buf[i++];
    size_t len = 0;
    if ((lb & 0x80U) == 0) {
        len = lb;
    } else {
        u8 nbytes = lb & 0x7fU;
        if (nbytes == 0 || nbytes > 3)
            return false;
        if (i + nbytes > end)
            return false;
        if (buf[i] == 0x00)
            return false;
        for (u8 k = 0; k < nbytes; k++)
            len = (len << 8) | buf[i++];
        if (len < 128)
            return false;
    }

    if (len > end - i)
        return false;

    *tag_out = tag;
    *val_out = buf + i;
    *val_len_out = len;
    *pos = i + len;
    return true;
}

static bool der_parse_u32(const u8 *val, size_t len, u32 *out)
{
    if (len == 0 || len > 5)
        return false;
    if (val[0] & 0x80U)
        return false;
    if (len > 1 && val[0] == 0x00 && (val[1] & 0x80U) == 0)
        return false;
    if (len == 5 && val[0] != 0x00)
        return false;

    u32 acc = 0;
    for (size_t i = 0; i < len; i++)
        acc = (acc << 8) | val[i];
    *out = acc;
    return true;
}

AURA_XTEXT enum attest_sep_verdict attest_sep_gate_inspect_der(const u8 *der, size_t len,
                                                               const struct attest_sep_policy *pol)
{
    if (!der || !pol || len < 2)
        return ATTEST_SEP_DENY_MALFORMED;

    size_t pos = 0;
    u8 root_tag = 0;
    const u8 *set_val = NULL;
    size_t set_len = 0;

    if (!der_next_tlv(der, len, &pos, &root_tag, &set_val, &set_len))
        return ATTEST_SEP_DENY_MALFORMED;
    if (root_tag != DER_TAG_SET || pos != len || set_len == 0)
        return ATTEST_SEP_DENY_MALFORMED;

    bool seen_op = false;
    bool op_is_oska = false;
    bool op_is_osko = false;
    bool seen_skt = false;
    u32 skt_val = 0;
    bool seen_skg = false;

    size_t sp = 0;
    u32 entries = 0;
    while (sp < set_len) {
        if (++entries > SKS_MAX_DER_ENTRIES)
            return ATTEST_SEP_DENY_MALFORMED;

        u8 seq_tag = 0;
        const u8 *seq_val = NULL;
        size_t seq_len = 0;
        if (!der_next_tlv(set_val, set_len, &sp, &seq_tag, &seq_val, &seq_len) ||
            seq_tag != DER_TAG_SEQ)
            return ATTEST_SEP_DENY_MALFORMED;

        size_t ep = 0;
        u8 key_tag = 0, val_tag = 0;
        const u8 *key_bytes = NULL, *val_bytes = NULL;
        size_t key_len = 0, val_len = 0;

        if (!der_next_tlv(seq_val, seq_len, &ep, &key_tag, &key_bytes, &key_len) ||
            key_tag != DER_TAG_UTF8 || key_len == 0)
            return ATTEST_SEP_DENY_MALFORMED;
        if (!der_next_tlv(seq_val, seq_len, &ep, &val_tag, &val_bytes, &val_len))
            return ATTEST_SEP_DENY_MALFORMED;
        if (ep != seq_len)
            return ATTEST_SEP_DENY_MALFORMED;

        if (key_len == 1 && key_bytes[0] == 'o') {
            if (seen_op || val_tag != DER_TAG_UTF8 || val_len == 0)
                return ATTEST_SEP_DENY_MALFORMED;
            seen_op = true;
            if (val_len == 4 && memcmp(val_bytes, "oska", 4) == 0)
                op_is_oska = true;
            else if (val_len == 4 &&
                     (memcmp(val_bytes, "osko", 4) == 0 || memcmp(val_bytes, "osks", 4) == 0))
                op_is_osko = true;
        } else if (key_len == 3 && memcmp(key_bytes, "skt", 3) == 0) {
            if (seen_skt || val_tag != DER_TAG_INTEGER ||
                !der_parse_u32(val_bytes, val_len, &skt_val))
                return ATTEST_SEP_DENY_MALFORMED;
            seen_skt = true;
        } else if (key_len == 3 && memcmp(key_bytes, "skg", 3) == 0) {
            u32 skg_tmp = 0;
            if (seen_skg || val_tag != DER_TAG_INTEGER ||
                !der_parse_u32(val_bytes, val_len, &skg_tmp))
                return ATTEST_SEP_DENY_MALFORMED;
            seen_skg = true;
        }
    }

    if (!seen_op)
        return ATTEST_SEP_DENY_MALFORMED;

    if (op_is_osko && pol->block_syskey_mutate)
        return ATTEST_SEP_DENY_SYSKEY_MUTATE;

    if (op_is_oska) {
        if (!seen_skt)
            return ATTEST_SEP_DENY_MALFORMED;
        if (skt_val >= 32 || (pol->blocked_oska_skt_mask & (1U << skt_val)) != 0)
            return ATTEST_SEP_DENY_DAK_ATTEST;
    }

    return ATTEST_SEP_ALLOW;
}

AURA_XTEXT enum attest_sep_verdict
attest_sep_gate_inspect_sks_ool(const u8 *img, size_t len, const struct attest_sep_policy *pol)
{
    if (!img || !pol)
        return ATTEST_SEP_DENY_MALFORMED;

    size_t min_len = ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN;
    if (len < min_len)
        return ATTEST_SEP_DENY_MALFORMED;

    u32 hdr_size = sep_get_le32(img + 0);
    if (hdr_size != ATTEST_SKS_IMAGE_HEADER_SIZE)
        return ATTEST_SEP_DENY_MALFORMED;

    u32 hdr_ver = sep_get_le32(img + ATTEST_SKS_IMAGE_OFF_VERSION);
    if (hdr_ver != 1U && hdr_ver != 2U)
        return ATTEST_SEP_DENY_MALFORMED;

    const u8 *body = img + ATTEST_SKS_IMAGE_HEADER_WIRE;
    u32 der_len = sep_get_le32(body + 20);
    if (der_len < 2 || der_len > len - min_len)
        return ATTEST_SEP_DENY_MALFORMED;

    size_t pad = ((size_t)0 - (size_t)der_len) & 3U;
    if (min_len + (size_t)der_len + pad != len)
        return ATTEST_SEP_DENY_MALFORMED;

    for (size_t k = 0; k < pad; k++) {
        if (body[ATTEST_SKS_PERFORM_FIXED_LEN + der_len + k] != 0)
            return ATTEST_SEP_DENY_MALFORMED;
    }

    return attest_sep_gate_inspect_der(body + ATTEST_SKS_PERFORM_FIXED_LEN, der_len, pol);
}

AURA_XTEXT int attest_sep_gate_add_priv_range(struct attest_sep_gate *gate, u64 base, u64 size)
{
    if (!gate || size == 0 || base > UINT64_MAX - size)
        return -1;
    if (gate->n_priv >= ATTEST_SEP_MAX_PRIV_RANGES)
        return -1;
    gate->priv[gate->n_priv].base = base;
    gate->priv[gate->n_priv].size = size;
    gate->n_priv++;
    return 0;
}

AURA_XTEXT void attest_sep_gate_init(struct attest_sep_gate *gate, u64 el2_priv_base,
                                     u64 el2_priv_size, u64 shadow_iova, u8 *shadow_buf,
                                     u32 shadow_cap, attest_sep_read_guest_fn read_guest,
                                     void *read_ctx)
{
    memset(gate, 0, sizeof(*gate));
    gate->sks_ep = ATTEST_SEP_EP_SKS_DEFAULT;
    /* Allow direct guest oska only for UIK(2); block SIK/OIK/DAK/SDAK and unknown skt. */
    gate->policy.blocked_oska_skt_mask = ~(1U << ATTEST_SEP_SYSKEY_UIK);
    gate->policy.block_syskey_mutate = true;
    gate->policy.block_boot_ep = true;
    if (el2_priv_size != 0)
        attest_sep_gate_add_priv_range(gate, el2_priv_base, el2_priv_size);
    gate->shadow_iova = shadow_iova;
    gate->shadow_buf = shadow_buf;
    gate->shadow_cap = shadow_cap;
    gate->read_guest = read_guest;
    gate->read_ctx = read_ctx;
}

AURA_XTEXT enum attest_sep_verdict attest_sep_gate_mbox_send(struct attest_sep_gate *gate,
                                                             u64 *msg0_inout)
{
    if (!gate || !msg0_inout)
        return ATTEST_SEP_DENY_MALFORMED;

    u64 msg0 = *msg0_inout;
    u8 ep = (u8)(msg0 & 0xffU);
    u8 selector = (u8)((msg0 >> 8) & 0xffU);
    u8 ty = (u8)((msg0 >> 16) & 0xffU);
    u8 param = (u8)((msg0 >> 24) & 0xffU);
    u32 data = (u32)(msg0 >> 32);

    /* Track guest SKS inbound OOL registration and redirect SEP to EL2 shadow IOVA when set. */
    if (ep == ATTEST_SEP_EP_CONTROL && param == gate->sks_ep) {
        if (ty == ATTEST_SEP_CTL_IN_ADDR) {
            gate->guest_sks_in_iova = (u64)data << 12;
            if (gate->shadow_iova != 0) {
                if ((gate->shadow_iova & 0xfffULL) != 0 ||
                    (gate->shadow_iova >> 12) > 0xffffffffULL)
                    return ATTEST_SEP_DENY_BOUNDS;
                /* Preserve Apple Silicon fabric alias bits (>= bit 36, e.g. 0x100_0000_0000 on
                 * M4) from the guest window when shadow_iova is a low 36-bit DART DVA. */
                u64 wire_shadow = gate->shadow_iova;
                if ((wire_shadow & ~((1ULL << 36) - 1ULL)) == 0)
                    wire_shadow |= gate->guest_sks_in_iova & ~((1ULL << 36) - 1ULL);
                u64 shadow_field = wire_shadow >> 12;
                *msg0_inout = (msg0 & 0xffffffffULL) | (shadow_field << 32);
            }
            return ATTEST_SEP_ALLOW;
        }
        if (ty == ATTEST_SEP_CTL_IN_SIZE) {
            gate->guest_sks_in_size = data;
            if (gate->shadow_iova != 0 && data > gate->shadow_cap)
                *msg0_inout = (msg0 & 0xffffffffULL) | ((u64)gate->shadow_cap << 32);
            return ATTEST_SEP_ALLOW;
        }
        return ATTEST_SEP_ALLOW;
    }

    if (ep == ATTEST_SEP_EP_BOOT && gate->policy.block_boot_ep) {
        gate->blocked_malformed++;
        return ATTEST_SEP_DENY_BOOT_EP;
    }

    if (ep != gate->sks_ep)
        return ATTEST_SEP_ALLOW;

    u32 image_len = (u32)((msg0 >> 48) & 0xffffU);
    if (!gate->shadow_buf || !gate->read_guest) {
        gate->blocked_malformed++;
        return ATTEST_SEP_DENY_BOUNDS;
    }
    if (image_len == 0 || image_len > gate->shadow_cap || image_len > gate->guest_sks_in_size ||
        gate->guest_sks_in_iova == 0) {
        gate->blocked_malformed++;
        return ATTEST_SEP_DENY_BOUNDS;
    }

    if (!gate->read_guest(gate->read_ctx, gate->guest_sks_in_iova, gate->shadow_buf, image_len)) {
        attest_memzero_explicit(gate->shadow_buf, gate->shadow_cap);
        gate->blocked_malformed++;
        return ATTEST_SEP_DENY_BOUNDS;
    }
    if (image_len < gate->shadow_cap)
        memset(gate->shadow_buf + image_len, 0, gate->shadow_cap - image_len);

    if (selector == ATTEST_SKS_OP_PERFORM_OP) {
        enum attest_sep_verdict v =
            attest_sep_gate_inspect_sks_ool(gate->shadow_buf, image_len, &gate->policy);
        if (v != ATTEST_SEP_ALLOW) {
            attest_memzero_explicit(gate->shadow_buf, gate->shadow_cap);
            if (v == ATTEST_SEP_DENY_DAK_ATTEST)
                gate->blocked_dak_attest++;
            else if (v == ATTEST_SEP_DENY_SYSKEY_MUTATE)
                gate->blocked_syskey_mutate++;
            else
                gate->blocked_malformed++;
            return v;
        }
    }

    gate->allowed_sks_ops++;
    return ATTEST_SEP_ALLOW;
}

AURA_XTEXT bool attest_sep_gate_dart_pa_allowed(const struct attest_sep_gate *gate, u64 pa,
                                                u64 size)
{
    if (!gate || size == 0)
        return false;
    if (pa > UINT64_MAX - size)
        return false;

    u64 req_end = pa + size;
    for (u32 i = 0; i < gate->n_priv; i++) {
        u64 pbase = gate->priv[i].base;
        u64 psize = gate->priv[i].size;
        if (psize == 0)
            continue;
        if (pbase > UINT64_MAX - psize)
            return false;
        u64 pend = pbase + psize;
        if (req_end > pbase && pa < pend)
            return false;
    }
    return true;
}
