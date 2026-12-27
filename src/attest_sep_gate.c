/* SPDX-License-Identifier: MIT */
/*
 * EL2 SEP mediation gate implementation (aurora-platform#89 exclusive origin).
 *
 * Pure freestanding C (zero heap allocations, bounded non-recursive DER parser)
 * so the exact same code runs in EL2, in the QEMU EL2 fixture, and under host
 * ASan/UBSan tests.
 */

#include "attest_sep_gate.h"
#include "attest_engine.h"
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
    u32 v;
    memcpy(&v, p, sizeof(v));
    return v;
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

enum attest_sep_verdict attest_sep_gate_inspect_der(const u8 *der, size_t len,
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
    bool op_is_raw_attest = false;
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
            if (val_len == 4 && val_bytes[0] == 'o' && val_bytes[1] == 's' && val_bytes[2] == 'k') {
                if (val_bytes[3] == 'a' || val_bytes[3] == 'c')
                    op_is_oska = true;
                else if (val_bytes[3] == 'o' || val_bytes[3] == 's')
                    op_is_osko = true;
            } else if (val_len == 5 && val_bytes[0] == 'o' && val_bytes[1] == 's' &&
                       val_bytes[2] == 'k' && val_bytes[3] == 'c' && val_bytes[4] == '2') {
                op_is_oska = true;
            } else if ((val_len == 2 && val_bytes[0] == 'o' && val_bytes[1] == 'a') ||
                       (val_len == 3 && val_bytes[0] == 'o' && val_bytes[1] == 's' &&
                        val_bytes[2] == 'c')) {
                op_is_raw_attest = true;
            }
        } else if (key_len == 3 && key_bytes[0] == 's' && key_bytes[1] == 'k') {
            u32 tmp = 0;
            if (key_bytes[2] == 't') {
                if (seen_skt || val_tag != DER_TAG_INTEGER ||
                    !der_parse_u32(val_bytes, val_len, &skt_val))
                    return ATTEST_SEP_DENY_MALFORMED;
                seen_skt = true;
            } else if (key_bytes[2] == 'g') {
                if (seen_skg || val_tag != DER_TAG_INTEGER ||
                    !der_parse_u32(val_bytes, val_len, &tmp))
                    return ATTEST_SEP_DENY_MALFORMED;
                seen_skg = true;
            }
        }
    }

    if (!seen_op)
        return ATTEST_SEP_DENY_MALFORMED;

    if (op_is_osko && pol->block_syskey_mutate)
        return ATTEST_SEP_DENY_SYSKEY_MUTATE;

    if (op_is_raw_attest && pol->blocked_oska_skt_mask != 0)
        return ATTEST_SEP_DENY_DAK_ATTEST;

    if (op_is_oska) {
        if (!seen_skt)
            return ATTEST_SEP_DENY_MALFORMED;
        if (skt_val >= 32 || (pol->blocked_oska_skt_mask & (1U << skt_val)) != 0)
            return ATTEST_SEP_DENY_DAK_ATTEST;
    }

    return ATTEST_SEP_ALLOW;
}

enum attest_sep_verdict attest_sep_gate_inspect_sks_ool(const u8 *img, size_t len,
                                                        const struct attest_sep_policy *pol)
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

int attest_sep_gate_add_priv_range(struct attest_sep_gate *gate, u64 base, u64 size)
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

void attest_sep_gate_init(struct attest_sep_gate *gate, u64 el2_priv_base, u64 el2_priv_size,
                          u64 shadow_iova, u8 *shadow_buf, u32 shadow_cap,
                          attest_sep_read_guest_fn read_guest, void *read_ctx)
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

static bool sep_iova_aliases_el2_shadow(const struct attest_sep_gate *gate, u64 iova, u64 size)
{
    u64 low = iova & ((1ULL << 36) - 1ULL);
    u64 span = size ? size : 0x4000ULL;
    if (low > ((1ULL << 36) - 1ULL) - span)
        return true;
    u64 end = low + span;
    if (gate->shadow_iova != 0) {
        u64 s = gate->shadow_iova & ((1ULL << 36) - 1ULL);
        u64 e = s + (gate->shadow_cap ? (u64)gate->shadow_cap : 0x4000ULL);
        if (end > s && low < e)
            return true;
    }
    if (gate->shadow_out_iova != 0) {
        u64 s = gate->shadow_out_iova & ((1ULL << 36) - 1ULL);
        u64 e = s + (gate->shadow_out_cap ? (u64)gate->shadow_out_cap : 0x4000ULL);
        if (end > s && low < e)
            return true;
    }
    return false;
}

static bool sep_guest_rx_push(struct attest_sep_gate *gate, u64 msg0, u64 msg1)
{
    if (gate->guest_rx_count >= ATTEST_SEP_GUEST_RX_CAP)
        return false;
    u8 tail = (u8)((gate->guest_rx_head + gate->guest_rx_count) & (ATTEST_SEP_GUEST_RX_CAP - 1U));
    gate->guest_rx[tail].msg0 = msg0;
    gate->guest_rx[tail].msg1 = msg1;
    gate->guest_rx_count++;
    return true;
}

/* Push a synthetic SKS error reply (status = -13, response_size = 0) so the guest
 * completes a refused EP_SKS call cleanly without wedging its SKS endpoint. */
static void sep_push_sks_denial(struct attest_sep_gate *gate, u8 selector, u8 seq)
{
    u64 rsp0 = (u64)gate->sks_ep | ((u64)(selector | ATTEST_SKS_REPLY_BIT) << 8) |
               ((u64)seq << 16) | ((u64)ATTEST_SKS_STATUS_EACCES << 24);
    (void)sep_guest_rx_push(gate, rsp0, 0ULL);
}

static u64 sep_wire_shadow_iova(u64 shadow_iova, u64 guest_ref_iova)
{
    u64 wire = shadow_iova;
    if ((wire & ~((1ULL << 36) - 1ULL)) == 0)
        wire |= guest_ref_iova & ~((1ULL << 36) - 1ULL);
    return wire;
}

enum attest_sep_verdict attest_sep_gate_mbox_send(struct attest_sep_gate *gate, u64 *msg0_inout)
{
    if (!gate || !msg0_inout)
        return ATTEST_SEP_DENY_MALFORMED;

    u64 msg0 = *msg0_inout;
    u8 ep = (u8)(msg0 & 0xffU);
    u8 selector = (u8)((msg0 >> 8) & 0xffU);
    u8 ty = (u8)((msg0 >> 16) & 0xffU);
    u8 param = (u8)((msg0 >> 24) & 0xffU);
    u32 data = (u32)(msg0 >> 32);

    /* Reserve EL2 control tag window (0xa0..0xaf) so guest replies cannot alias EL2 control ops. */
    if (ep == ATTEST_SEP_EP_CONTROL && (selector & 0xf0U) == ATTEST_SEP_EL2_CTL_TAG_BASE) {
        gate->blocked_malformed++;
        return ATTEST_SEP_DENY_BOUNDS;
    }

    /* Track guest SKS OOL registration and redirect SEP inbound to EL2 shadow IOVA when set. */
    if (ep == ATTEST_SEP_EP_CONTROL && param == gate->sks_ep) {
        if (ty == ATTEST_SEP_CTL_IN_ADDR) {
            u64 in_iova = (u64)data << 12;
            if (sep_iova_aliases_el2_shadow(gate, in_iova, gate->guest_sks_in_size)) {
                gate->blocked_malformed++;
                return ATTEST_SEP_DENY_BOUNDS;
            }
            gate->guest_sks_in_iova = in_iova;
            if (gate->shadow_iova != 0) {
                if ((gate->shadow_iova & 0xfffULL) != 0 ||
                    (gate->shadow_iova >> 12) > 0xffffffffULL)
                    return ATTEST_SEP_DENY_BOUNDS;
                u64 wire_shadow = sep_wire_shadow_iova(gate->shadow_iova, gate->guest_sks_in_iova);
                *msg0_inout = (msg0 & 0xffffffffULL) | ((wire_shadow >> 12) << 32);
            }
            return ATTEST_SEP_ALLOW;
        }
        if (ty == ATTEST_SEP_CTL_IN_SIZE) {
            if (gate->guest_sks_in_iova != 0 &&
                sep_iova_aliases_el2_shadow(gate, gate->guest_sks_in_iova, data)) {
                gate->blocked_malformed++;
                return ATTEST_SEP_DENY_BOUNDS;
            }
            gate->guest_sks_in_size = data;
            if (gate->shadow_iova != 0 && data > gate->shadow_cap)
                *msg0_inout = (msg0 & 0xffffffffULL) | ((u64)gate->shadow_cap << 32);
            return ATTEST_SEP_ALLOW;
        }
        if (ty == ATTEST_SEP_CTL_OUT_ADDR) {
            u64 out_iova = (u64)data << 12;
            if (sep_iova_aliases_el2_shadow(gate, out_iova, gate->guest_sks_out_size)) {
                gate->blocked_malformed++;
                return ATTEST_SEP_DENY_BOUNDS;
            }
            gate->guest_sks_out_iova = out_iova;
            if (gate->shadow_out_iova != 0 && gate->shadow_out_buf != NULL &&
                gate->shadow_out_cap != 0 && gate->write_guest != NULL) {
                if ((gate->shadow_out_iova & 0xfffULL) != 0 ||
                    (gate->shadow_out_iova >> 12) > 0xffffffffULL)
                    return ATTEST_SEP_DENY_BOUNDS;
                u64 wire_out =
                    sep_wire_shadow_iova(gate->shadow_out_iova, gate->guest_sks_out_iova);
                *msg0_inout = (msg0 & 0xffffffffULL) | ((wire_out >> 12) << 32);
                gate->shadow_out_redirected = true;
            }
            return ATTEST_SEP_ALLOW;
        }
        if (ty == ATTEST_SEP_CTL_OUT_SIZE) {
            if (gate->guest_sks_out_iova != 0 &&
                sep_iova_aliases_el2_shadow(gate, gate->guest_sks_out_iova, data)) {
                gate->blocked_malformed++;
                return ATTEST_SEP_DENY_BOUNDS;
            }
            gate->guest_sks_out_size = data;
            if (gate->shadow_out_iova != 0 && gate->shadow_out_cap != 0 &&
                gate->write_guest != NULL && data > gate->shadow_out_cap)
                *msg0_inout = (msg0 & 0xffffffffULL) | ((u64)gate->shadow_out_cap << 32);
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

    /* Reserve EL2 SKS sequence range (0x10..0x1f); Linux uses 0x60..0x7f. */
    if ((ty & 0xf0U) == ATTEST_SEP_EL2_SEQ_BASE) {
        gate->blocked_malformed++;
        sep_push_sks_denial(gate, selector, ty);
        return ATTEST_SEP_DENY_BOUNDS;
    }

    u32 image_len = (u32)((msg0 >> 48) & 0xffffU);
    if (!gate->shadow_buf || !gate->read_guest) {
        gate->blocked_malformed++;
        sep_push_sks_denial(gate, selector, ty);
        return ATTEST_SEP_DENY_BOUNDS;
    }
    if (image_len == 0 || image_len > gate->shadow_cap || image_len > gate->guest_sks_in_size ||
        gate->guest_sks_in_iova == 0) {
        gate->blocked_malformed++;
        sep_push_sks_denial(gate, selector, ty);
        return ATTEST_SEP_DENY_BOUNDS;
    }

    if (!gate->read_guest(gate->read_ctx, gate->guest_sks_in_iova, gate->shadow_buf, image_len)) {
        attest_memzero_explicit(gate->shadow_buf, gate->shadow_cap);
        gate->blocked_malformed++;
        sep_push_sks_denial(gate, selector, ty);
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
            sep_push_sks_denial(gate, selector, ty);
            return v;
        }
        if (!gate->guest_sks_designated_seen && !gate->guest_sks_bag_seen) {
            u32 env = sep_get_le32(gate->shadow_buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 16);
            if (env == 2U || env == 3U) {
                gate->guest_sks_keybag_handle =
                    sep_get_le32(gate->shadow_buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 12);
                gate->guest_sks_envelope_ver = env;
                gate->guest_sks_bag_seen = true;
            }
        }
    } else if (selector == ATTEST_SKS_OP_DESIGNATE_KEYBAG &&
               image_len >= ATTEST_SKS_IMAGE_HEADER_WIRE + 20U) {
        /*
         * Passively observe DESIGNATE_KEYBAG (0x0d): body is u32 variant, u64 client_id,
         * i32 source_handle, i32 special_handle (<= -10, e.g. -1000). On Variant5 (variant != 0),
         * DESIGNATE_KEYBAG carries the bag secret and unlocks special_handle for the boot.
         */
        u32 hdr_sz = sep_get_le32(gate->shadow_buf + 0);
        u32 hdr_ver = sep_get_le32(gate->shadow_buf + ATTEST_SKS_IMAGE_OFF_VERSION);
        if (hdr_sz == ATTEST_SKS_IMAGE_HEADER_SIZE && (hdr_ver == 1U || hdr_ver == 2U)) {
            u32 variant = sep_get_le32(gate->shadow_buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 0);
            int32_t src_handle =
                (int32_t)sep_get_le32(gate->shadow_buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 12);
            int32_t special =
                (int32_t)sep_get_le32(gate->shadow_buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 16);
            if (special <= ATTEST_SKS_DESIGNATE_HANDLE_MAX) {
                gate->guest_sks_keybag_handle = (u32)special;
                if (src_handle > 0)
                    gate->guest_sks_source_handle = (u32)src_handle;
                gate->guest_sks_envelope_ver = (variant == 0U) ? 3U : 2U;
                gate->guest_sks_bag_seen = true;
                gate->guest_sks_designated_seen = true;
            }
        }
    } else if ((selector == ATTEST_SKS_OP_CHANGE_LOCK_STATE ||
                selector == ATTEST_SKS_OP_DEVICE_STATE_TRANS) &&
               image_len >= ATTEST_SKS_IMAGE_HEADER_WIRE + 20U) {
        /*
         * Passively observe when Linux unlocks a permanent designated special keybag handle
         * (handle <= -10, e.g. -1000 for the identity bag): unlike temporary LOAD_KEYBAG
         * handles unloaded after each ioctl, the designated handle remains loaded and unlocked
         * across the boot so EL2 can create and use its own ephemeral ref-key under it.
         */
        u32 hdr_sz = sep_get_le32(gate->shadow_buf + 0);
        u32 hdr_ver = sep_get_le32(gate->shadow_buf + ATTEST_SKS_IMAGE_OFF_VERSION);
        if (hdr_sz == ATTEST_SKS_IMAGE_HEADER_SIZE && (hdr_ver == 1U || hdr_ver == 2U)) {
            int32_t handle =
                (int32_t)sep_get_le32(gate->shadow_buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 12);
            u32 state = sep_get_le32(gate->shadow_buf + ATTEST_SKS_IMAGE_HEADER_WIRE + 16);
            if (handle <= ATTEST_SKS_DESIGNATE_HANDLE_MAX &&
                state == ATTEST_SKS_LOCK_STATE_UNLOCKED) {
                gate->guest_sks_keybag_handle = (u32)handle;
                gate->guest_sks_envelope_ver =
                    (selector == ATTEST_SKS_OP_DEVICE_STATE_TRANS) ? 3U : 2U;
                gate->guest_sks_bag_seen = true;
                gate->guest_sks_designated_seen = true;
            } else if (handle > 0 && state == ATTEST_SKS_LOCK_STATE_UNLOCKED) {
                gate->guest_sks_source_handle = (u32)handle;
            }
        }
    }

    gate->allowed_sks_ops++;
    gate->guest_sks_in_flight++;
    return ATTEST_SEP_ALLOW;
}

static void sep_deliver_guest_sks_out(struct attest_sep_gate *gate,
                                      const struct attest_sep_hw_ops *hw, void *hw_ctx, u64 msg0)
{
    if (!gate->shadow_out_redirected || !gate->shadow_out_buf || !gate->write_guest)
        return;
    u8 ep = (u8)(msg0 & 0xffU);
    u8 sel = (u8)((msg0 >> 8) & 0xffU);
    if (ep != gate->sks_ep || (sel & ATTEST_SKS_REPLY_BIT) == 0)
        return;
    u32 rsp_len = (u32)((msg0 >> 48) & 0xffffU);
    if (rsp_len == 0)
        return;
    if (hw->inval_buf)
        hw->inval_buf(hw_ctx, gate->shadow_out_buf, gate->shadow_out_cap);
    if (rsp_len <= gate->shadow_out_cap && rsp_len <= gate->guest_sks_out_size &&
        gate->guest_sks_out_iova != 0)
        (void)gate->write_guest(gate->read_ctx, gate->guest_sks_out_iova, gate->shadow_out_buf,
                                rsp_len);
    attest_memzero_explicit(gate->shadow_out_buf, gate->shadow_out_cap);
    if (hw->clean_buf)
        hw->clean_buf(hw_ctx, gate->shadow_out_buf, gate->shadow_out_cap);
}

static void sep_observe_guest_rx(struct attest_sep_gate *gate, u64 msg0)
{
    u8 ep = (u8)(msg0 & 0xffU);
    u8 sel = (u8)((msg0 >> 8) & 0xffU);
    if (ep == gate->sks_ep && (sel & ATTEST_SKS_REPLY_BIT) != 0 && gate->guest_sks_in_flight > 0)
        gate->guest_sks_in_flight--;
}

static bool sep_msg_is_el2_reply(const struct attest_sep_gate *gate, u64 m0)
{
    u8 ep = (u8)(m0 & 0xffU);
    u8 sel = (u8)((m0 >> 8) & 0xffU);
    u8 ty = (u8)((m0 >> 16) & 0xffU);
    if (ep == ATTEST_SEP_EP_CONTROL && (sel & 0xf0U) == ATTEST_SEP_EL2_CTL_TAG_BASE &&
        ty == ATTEST_SEP_CTL_REPLY_TYPE)
        return true;
    if (ep == gate->sks_ep && (sel & ATTEST_SKS_REPLY_BIT) != 0 &&
        (ty & 0xf0U) == ATTEST_SEP_EL2_SEQ_BASE)
        return true;
    return false;
}

static bool sep_msg_touches_sks_buf(const struct attest_sep_gate *gate, u64 m0)
{
    u8 ep = (u8)(m0 & 0xffU);
    u8 ty = (u8)((m0 >> 16) & 0xffU);
    u8 param = (u8)((m0 >> 24) & 0xffU);
    if (ep == gate->sks_ep)
        return true;
    if (ep == ATTEST_SEP_EP_CONTROL && param == gate->sks_ep &&
        (ty == ATTEST_SEP_CTL_IN_ADDR || ty == ATTEST_SEP_CTL_OUT_ADDR ||
         ty == ATTEST_SEP_CTL_IN_SIZE || ty == ATTEST_SEP_CTL_OUT_SIZE))
        return true;
    return false;
}

static bool sep_guest_sks_q_push(struct attest_sep_gate *gate, u64 msg0, u64 msg1)
{
    if (gate->guest_sks_q_count >= ATTEST_SEP_GUEST_SKS_Q_CAP)
        return false;
    u8 tail = (u8)((gate->guest_sks_q_head + gate->guest_sks_q_count) &
                   (ATTEST_SEP_GUEST_SKS_Q_CAP - 1U));
    gate->guest_sks_q[tail].msg0 = msg0;
    gate->guest_sks_q[tail].msg1 = msg1;
    gate->guest_sks_q_count++;
    return true;
}

static void sep_el2_wipe_shadows(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                                 void *hw_ctx)
{
    if (gate->shadow_buf && gate->shadow_cap) {
        attest_memzero_explicit(gate->shadow_buf, gate->shadow_cap);
        if (hw && hw->clean_buf)
            hw->clean_buf(hw_ctx, gate->shadow_buf, gate->shadow_cap);
    }
    if (gate->shadow_out_buf && gate->shadow_out_cap) {
        attest_memzero_explicit(gate->shadow_out_buf, gate->shadow_out_cap);
        if (hw && hw->clean_buf)
            hw->clean_buf(hw_ctx, gate->shadow_out_buf, gate->shadow_out_cap);
    }
}

static bool sep_hw_send_try(const struct attest_sep_hw_ops *hw, void *hw_ctx, u64 msg0, u64 msg1)
{
    if (!hw || !hw->read32 || !hw->write64)
        return false;
    if ((hw->read32(hw_ctx, ATTEST_SEP_MBOX_A2I_CTRL) & ATTEST_SEP_MBOX_CTRL_FULL) != 0)
        return false;
    hw->write64(hw_ctx, ATTEST_SEP_MBOX_A2I_SEND0, msg0);
    hw->write64(hw_ctx, ATTEST_SEP_MBOX_A2I_SEND1, msg1);
    return true;
}

static void sep_el2_finish(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                           void *hw_ctx, s64 rc)
{
    sep_el2_wipe_shadows(gate, hw, hw_ctx);
    gate->el2_req_out_buf = NULL;
    gate->el2_req_out_cap = 0;
    gate->el2_req_ool_len = 0;
    gate->el2_req_rc = rc;
    if (gate->el2_req_cancelled) {
        gate->el2_req_state = ATTEST_SEP_REQ_IDLE;
        gate->el2_req_cancelled = false;
        gate->el2_req_switched_out = false;
    } else {
        gate->el2_req_state = ATTEST_SEP_REQ_DONE;
    }
}

static bool sep_el2_send_ctl(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                             void *hw_ctx, u8 ty, u32 data, enum attest_sep_req_state next_state)
{
    u8 tag = (u8)(ATTEST_SEP_EL2_CTL_TAG_BASE |
                  (gate->el2_ctl_tag_next++ & ATTEST_SEP_EL2_CTL_TAG_MASK));
    u64 m = (u64)ATTEST_SEP_EP_CONTROL | ((u64)tag << 8) | ((u64)ty << 16) |
            ((u64)gate->sks_ep << 24) | ((u64)data << 32);
    if (!sep_hw_send_try(hw, hw_ctx, m, 0))
        return false;
    gate->el2_req_state = next_state;
    gate->el2_req_want_mask = 0x00ffffffULL;
    gate->el2_req_want_val =
        (u64)ATTEST_SEP_EP_CONTROL | ((u64)tag << 8) | ((u64)ATTEST_SEP_CTL_REPLY_TYPE << 16);
    return true;
}

static bool sep_el2_send_sks(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                             void *hw_ctx)
{
    u8 seq = (u8)(ATTEST_SEP_EL2_SEQ_BASE | (gate->el2_seq_next++ & ATTEST_SEP_EL2_SEQ_MASK));
    u64 req0 = (u64)gate->sks_ep | ((u64)ATTEST_SKS_OP_PERFORM_OP << 8) | ((u64)seq << 16) |
               ((u64)gate->el2_req_ool_len << 48);
    if (!sep_hw_send_try(hw, hw_ctx, req0, 0))
        return false;
    gate->el2_req_state = ATTEST_SEP_REQ_WAIT_SKS;
    gate->el2_req_want_mask = 0x00ffffffULL;
    gate->el2_req_want_val = (u64)gate->sks_ep |
                             ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) |
                             ((u64)seq << 16);
    return true;
}

static void sep_el2_start_restore(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                                  void *hw_ctx, s64 pending_rc)
{
    gate->el2_req_rc = pending_rc;
    if (!gate->el2_req_switched_out || (gate->guest_sks_out_iova & 0xfffULL) != 0 ||
        (gate->guest_sks_out_iova >> 12) > 0xffffffffULL || gate->guest_sks_out_size == 0) {
        gate->el2_req_switched_out = false;
        sep_el2_finish(gate, hw, hw_ctx, pending_rc);
        return;
    }
    if (!sep_el2_send_ctl(gate, hw, hw_ctx, ATTEST_SEP_CTL_OUT_SIZE, gate->guest_sks_out_size,
                          ATTEST_SEP_REQ_RESTORE_OUT_SIZE)) {
        gate->el2_req_switched_out = false;
        sep_el2_finish(gate, hw, hw_ctx, pending_rc);
    }
}

static void sep_el2_handle_reply(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                                 void *hw_ctx, u64 m0)
{
    if (gate->el2_req_state == ATTEST_SEP_REQ_IDLE || gate->el2_req_state == ATTEST_SEP_REQ_DONE)
        return;
    if ((m0 & gate->el2_req_want_mask) != gate->el2_req_want_val)
        return;

    switch (gate->el2_req_state) {
        case ATTEST_SEP_REQ_CTL_OUT_SIZE: {
            if (gate->el2_req_cancelled) {
                sep_el2_start_restore(gate, hw, hw_ctx, ATTEST_ST_INTERNAL);
                return;
            }
            u64 wire = sep_wire_shadow_iova(gate->shadow_out_iova, gate->guest_sks_out_iova);
            if ((wire & 0xfffULL) != 0 || (wire >> 12) > 0xffffffffULL ||
                !sep_el2_send_ctl(gate, hw, hw_ctx, ATTEST_SEP_CTL_OUT_ADDR, (u32)(wire >> 12),
                                  ATTEST_SEP_REQ_CTL_OUT_ADDR)) {
                gate->last_el2_err = 1;
                sep_el2_start_restore(gate, hw, hw_ctx, ATTEST_ST_INTERNAL);
            }
            return;
        }
        case ATTEST_SEP_REQ_CTL_OUT_ADDR:
            if (gate->el2_req_cancelled) {
                sep_el2_start_restore(gate, hw, hw_ctx, ATTEST_ST_INTERNAL);
                return;
            }
            if (!sep_el2_send_sks(gate, hw, hw_ctx)) {
                gate->last_el2_err = 2;
                sep_el2_start_restore(gate, hw, hw_ctx, ATTEST_ST_INTERNAL);
            }
            return;
        case ATTEST_SEP_REQ_WAIT_SKS: {
            s64 res = ATTEST_ST_INTERNAL;
            if (hw->inval_buf && gate->shadow_out_buf && gate->shadow_out_cap)
                hw->inval_buf(hw_ctx, gate->shadow_out_buf, gate->shadow_out_cap);
            if (!gate->el2_req_cancelled) {
                u8 status = (u8)((m0 >> 24) & 0xffU);
                u32 rsp_len = (u32)((m0 >> 48) & 0xffffU);
                gate->last_el2_status = status;
                if (status != 0) {
                    gate->last_el2_err = 4;
                } else if (rsp_len < ATTEST_SKS_IMAGE_HEADER_WIRE ||
                           rsp_len > gate->shadow_out_cap) {
                    gate->last_el2_err = 5;
                } else {
                    const u8 *der = NULL;
                    size_t der_len = 0;
                    if (gate->el2_req_out_buf &&
                        attest_engine_parse_sks_reply(gate->shadow_out_buf, rsp_len, &der,
                                                      &der_len) == 0 &&
                        der_len <= gate->el2_req_out_cap) {
                        memcpy(gate->el2_req_out_buf, der, der_len);
                        gate->el2_req_out_len = der_len;
                        gate->el2_oska_calls++;
                        res = ATTEST_ST_OK;
                    } else {
                        gate->last_el2_err = 6;
                    }
                }
            }
            /* Always wipe shadows immediately before restoring Linux's OUT registration. */
            sep_el2_wipe_shadows(gate, hw, hw_ctx);
            gate->el2_req_out_buf = NULL;
            gate->el2_req_out_cap = 0;
            sep_el2_start_restore(gate, hw, hw_ctx, res);
            return;
        }
        case ATTEST_SEP_REQ_RESTORE_OUT_SIZE:
            if (!sep_el2_send_ctl(gate, hw, hw_ctx, ATTEST_SEP_CTL_OUT_ADDR,
                                  (u32)(gate->guest_sks_out_iova >> 12),
                                  ATTEST_SEP_REQ_RESTORE_OUT_ADDR)) {
                gate->el2_req_switched_out = false;
                sep_el2_finish(gate, hw, hw_ctx, gate->el2_req_rc);
            }
            return;
        case ATTEST_SEP_REQ_RESTORE_OUT_ADDR:
            gate->el2_req_switched_out = false;
            sep_el2_finish(gate, hw, hw_ctx, gate->el2_req_rc);
            return;
        default:
            return;
    }
}

static void sep_flush_held_guest_sks(struct attest_sep_gate *gate,
                                     const struct attest_sep_hw_ops *hw, void *hw_ctx)
{
    if (!hw || !hw->read32 || !hw->write64)
        return;
    if (gate->el2_req_state != ATTEST_SEP_REQ_IDLE && gate->el2_req_state != ATTEST_SEP_REQ_DONE)
        return;

    while (gate->guest_sks_q_count > 0) {
        struct attest_sep_msg *head = &gate->guest_sks_q[gate->guest_sks_q_head];
        u8 ep = (u8)(head->msg0 & 0xffU);
        if (ep == gate->sks_ep && gate->guest_sks_in_flight > 0)
            break;
        if ((hw->read32(hw_ctx, ATTEST_SEP_MBOX_A2I_CTRL) & ATTEST_SEP_MBOX_CTRL_FULL) != 0)
            break;

        u64 m0 = head->msg0;
        u64 m1 = head->msg1;
        gate->guest_sks_q_head =
            (u8)((gate->guest_sks_q_head + 1U) & (ATTEST_SEP_GUEST_SKS_Q_CAP - 1U));
        gate->guest_sks_q_count--;

        enum attest_sep_verdict v = attest_sep_gate_mbox_send(gate, &m0);
        if (v == ATTEST_SEP_ALLOW) {
            if (ep == gate->sks_ep && hw->clean_buf && gate->shadow_buf)
                hw->clean_buf(hw_ctx, gate->shadow_buf, gate->shadow_cap);
            hw->write64(hw_ctx, ATTEST_SEP_MBOX_A2I_SEND0, m0);
            hw->write64(hw_ctx, ATTEST_SEP_MBOX_A2I_SEND1, m1);
            if (ep == gate->sks_ep)
                break;
        }
    }
}

static void sep_hw_pump_rx(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                           void *hw_ctx)
{
    if (!gate || !hw || !hw->read32 || !hw->read64)
        return;

    for (u32 iter = 0; iter < 64U; iter++) {
        if ((hw->read32(hw_ctx, ATTEST_SEP_MBOX_I2A_CTRL) & ATTEST_SEP_MBOX_CTRL_EMPTY) != 0)
            break;

        if (gate->guest_rx_count >= ATTEST_SEP_GUEST_RX_CAP) {
            u64 peek0 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV0);
            if (!sep_msg_is_el2_reply(gate, peek0))
                break;
            (void)hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV1);
            sep_el2_handle_reply(gate, hw, hw_ctx, peek0);
            continue;
        }

        u64 m0 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV0);
        u64 m1 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV1);
        if (sep_msg_is_el2_reply(gate, m0)) {
            /* EL2-namespace replies (including late replies after CLOSE) never reach Linux. */
            sep_el2_handle_reply(gate, hw, hw_ctx, m0);
            continue;
        }
        if (gate->el2_req_state == ATTEST_SEP_REQ_IDLE ||
            gate->el2_req_state == ATTEST_SEP_REQ_DONE)
            sep_deliver_guest_sks_out(gate, hw, hw_ctx, m0);
        (void)sep_guest_rx_push(gate, m0, m1);
    }

    if (gate->el2_req_state != ATTEST_SEP_REQ_IDLE && gate->el2_req_state != ATTEST_SEP_REQ_DONE &&
        hw->now_ticks && hw->timeout_ticks != 0 &&
        (hw->now_ticks(hw_ctx) - gate->el2_req_start_ticks) >= hw->timeout_ticks) {
        gate->last_el2_err = 3;
        gate->el2_req_switched_out = false;
        sep_el2_finish(gate, hw, hw_ctx, ATTEST_ST_INTERNAL);
    }

    sep_flush_held_guest_sks(gate, hw, hw_ctx);
}

bool attest_sep_gate_mbox_recv(struct attest_sep_gate *gate, u32 off, u64 *val, int width,
                               const struct attest_sep_hw_ops *hw, void *hw_ctx)
{
    if (!gate || !val || !hw || !hw->read32 || !hw->read64)
        return false;

    sep_hw_pump_rx(gate, hw, hw_ctx);

    if (off == ATTEST_SEP_MBOX_I2A_CTRL && width == 2) {
        u32 ctrl = hw->read32(hw_ctx, ATTEST_SEP_MBOX_I2A_CTRL);
        if (gate->guest_rx_count > 0)
            ctrl &= ~ATTEST_SEP_MBOX_CTRL_EMPTY;
        *val = ctrl;
        return true;
    }

    if (off == ATTEST_SEP_MBOX_I2A_RECV0 && width == 3) {
        if (gate->guest_rx_count > 0) {
            *val = gate->guest_rx[gate->guest_rx_head].msg0;
            return true;
        }
        u64 m0 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV0);
        if (sep_msg_is_el2_reply(gate, m0)) {
            (void)hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV1);
            sep_el2_handle_reply(gate, hw, hw_ctx, m0);
            *val = 0;
            return true;
        }
        gate->last_hw_rx_msg0 = m0;
        gate->last_hw_rx_valid = true;
        *val = m0;
        return true;
    }

    if (off == ATTEST_SEP_MBOX_I2A_RECV1 && width == 3) {
        if (gate->guest_rx_count > 0) {
            u64 m0 = gate->guest_rx[gate->guest_rx_head].msg0;
            u64 m1 = gate->guest_rx[gate->guest_rx_head].msg1;
            gate->guest_rx_head = (u8)((gate->guest_rx_head + 1U) & (ATTEST_SEP_GUEST_RX_CAP - 1U));
            gate->guest_rx_count--;
            sep_observe_guest_rx(gate, m0);
            if (gate->guest_sks_in_flight == 0)
                sep_flush_held_guest_sks(gate, hw, hw_ctx);
            *val = m1;
            return true;
        }
        u64 m1 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV1);
        if (gate->last_hw_rx_valid) {
            sep_deliver_guest_sks_out(gate, hw, hw_ctx, gate->last_hw_rx_msg0);
            sep_observe_guest_rx(gate, gate->last_hw_rx_msg0);
            if (gate->guest_sks_in_flight == 0)
                sep_flush_held_guest_sks(gate, hw, hw_ctx);
            gate->last_hw_rx_valid = false;
        }
        *val = m1;
        return true;
    }

    if (off == ATTEST_SEP_MBOX_I2A_RECV0 && width == 4) {
        if (gate->guest_rx_count > 0) {
            u64 m0 = gate->guest_rx[gate->guest_rx_head].msg0;
            u64 m1 = gate->guest_rx[gate->guest_rx_head].msg1;
            gate->guest_rx_head = (u8)((gate->guest_rx_head + 1U) & (ATTEST_SEP_GUEST_RX_CAP - 1U));
            gate->guest_rx_count--;
            sep_observe_guest_rx(gate, m0);
            if (gate->guest_sks_in_flight == 0)
                sep_flush_held_guest_sks(gate, hw, hw_ctx);
            val[0] = m0;
            val[1] = m1;
            return true;
        }
        u64 m0 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV0);
        u64 m1 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV1);
        if (sep_msg_is_el2_reply(gate, m0)) {
            sep_el2_handle_reply(gate, hw, hw_ctx, m0);
            val[0] = 0;
            val[1] = 0;
            return true;
        }
        sep_deliver_guest_sks_out(gate, hw, hw_ctx, m0);
        sep_observe_guest_rx(gate, m0);
        if (gate->guest_sks_in_flight == 0)
            sep_flush_held_guest_sks(gate, hw, hw_ctx);
        val[0] = m0;
        val[1] = m1;
        return true;
    }

    return false;
}

enum attest_sep_verdict attest_sep_gate_mbox_commit(struct attest_sep_gate *gate, u64 msg0,
                                                    u64 msg1, const struct attest_sep_hw_ops *hw,
                                                    void *hw_ctx, bool *held_out)
{
    if (held_out)
        *held_out = false;
    if (!gate || !hw || !hw->read32 || !hw->read64 || !hw->write64)
        return ATTEST_SEP_DENY_MALFORMED;

    sep_hw_pump_rx(gate, hw, hw_ctx);

    u8 ep = (u8)(msg0 & 0xffU);
    u8 selector = (u8)((msg0 >> 8) & 0xffU);
    u8 ty = (u8)((msg0 >> 16) & 0xffU);
    if (sep_msg_touches_sks_buf(gate, msg0) &&
        ((gate->el2_req_state != ATTEST_SEP_REQ_IDLE &&
          gate->el2_req_state != ATTEST_SEP_REQ_DONE) ||
         gate->guest_sks_q_count > 0 ||
         (ep == gate->sks_ep && gate->guest_sks_in_flight > 0))) {
        if (!sep_guest_sks_q_push(gate, msg0, msg1)) {
            gate->blocked_malformed++;
            if (ep == gate->sks_ep)
                sep_push_sks_denial(gate, selector, ty);
            return ATTEST_SEP_DENY_BOUNDS;
        }
        if (held_out)
            *held_out = true;
        return ATTEST_SEP_ALLOW;
    }

    enum attest_sep_verdict v = attest_sep_gate_mbox_send(gate, &msg0);
    if (v == ATTEST_SEP_ALLOW) {
        if (ep == gate->sks_ep && hw->clean_buf && gate->shadow_buf)
            hw->clean_buf(hw_ctx, gate->shadow_buf, gate->shadow_cap);
        hw->write64(hw_ctx, ATTEST_SEP_MBOX_A2I_SEND0, msg0);
        hw->write64(hw_ctx, ATTEST_SEP_MBOX_A2I_SEND1, msg1);
    }
    return v;
}

bool attest_sep_channel_is_busy(const struct attest_sep_gate *gate)
{
    return !gate || gate->guest_sks_in_flight != 0 || gate->guest_sks_q_count != 0 ||
           gate->el2_req_state != ATTEST_SEP_REQ_IDLE ||
           gate->guest_rx_count > ATTEST_SEP_GUEST_RX_CAP / 2U;
}

void attest_sep_channel_pump(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                             void *hw_ctx)
{
    sep_hw_pump_rx(gate, hw, hw_ctx);
}

s64 attest_sep_channel_start(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                             void *hw_ctx, const u8 *ool_in, size_t ool_len, u8 *out_buf,
                             size_t out_cap)
{
    if (!gate || !hw || !hw->read32 || !hw->read64 || !hw->write64 || !ool_in || !out_buf ||
        out_cap == 0)
        return ATTEST_ST_INTERNAL;

    sep_hw_pump_rx(gate, hw, hw_ctx);
    if (attest_sep_channel_is_busy(gate))
        return ATTEST_ST_BUSY;

    if (!gate->shadow_buf || !gate->shadow_out_buf || gate->shadow_iova == 0 ||
        gate->shadow_out_iova == 0 || gate->shadow_cap == 0 || gate->shadow_out_cap == 0 ||
        gate->guest_sks_in_iova == 0 || gate->guest_sks_out_iova == 0 ||
        gate->guest_sks_out_size == 0)
        return ATTEST_ST_PREREQ;
    if (ool_len < ATTEST_SKS_IMAGE_HEADER_WIRE || ool_len > gate->shadow_cap || ool_len > 0xffffU)
        return ATTEST_ST_INTERNAL;

    memcpy(gate->shadow_buf, ool_in, ool_len);
    if (ool_len < gate->shadow_cap)
        memset(gate->shadow_buf + ool_len, 0, gate->shadow_cap - ool_len);
    memset(gate->shadow_out_buf, 0, gate->shadow_out_cap);
    if (hw->clean_buf) {
        hw->clean_buf(hw_ctx, gate->shadow_buf, gate->shadow_cap);
        hw->clean_buf(hw_ctx, gate->shadow_out_buf, gate->shadow_out_cap);
    }

    gate->last_el2_err = 0;
    gate->last_el2_status = 0;
    gate->el2_req_cancelled = false;
    gate->el2_req_switched_out = false;
    gate->el2_req_start_ticks = hw->now_ticks ? hw->now_ticks(hw_ctx) : 0ULL;
    gate->el2_req_ool_len = ool_len;
    gate->el2_req_out_buf = out_buf;
    gate->el2_req_out_cap = out_cap;
    gate->el2_req_out_len = 0;
    gate->el2_req_rc = ATTEST_ST_INTERNAL;

    if (!gate->shadow_out_redirected) {
        if (!sep_el2_send_ctl(gate, hw, hw_ctx, ATTEST_SEP_CTL_OUT_SIZE, gate->shadow_out_cap,
                              ATTEST_SEP_REQ_CTL_OUT_SIZE)) {
            gate->last_el2_err = 1;
            sep_el2_wipe_shadows(gate, hw, hw_ctx);
            gate->el2_req_out_buf = NULL;
            gate->el2_req_out_cap = 0;
            gate->el2_req_state = ATTEST_SEP_REQ_IDLE;
            return ATTEST_ST_BUSY;
        }
        gate->el2_req_switched_out = true;
    } else if (!sep_el2_send_sks(gate, hw, hw_ctx)) {
        gate->last_el2_err = 2;
        sep_el2_wipe_shadows(gate, hw, hw_ctx);
        gate->el2_req_out_buf = NULL;
        gate->el2_req_out_cap = 0;
        gate->el2_req_state = ATTEST_SEP_REQ_IDLE;
        return ATTEST_ST_BUSY;
    }

    return ATTEST_ST_PENDING;
}

s64 attest_sep_channel_poll(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                            void *hw_ctx, size_t *out_len_out)
{
    if (!gate || !hw)
        return ATTEST_ST_INTERNAL;

    sep_hw_pump_rx(gate, hw, hw_ctx);
    if (gate->el2_req_state == ATTEST_SEP_REQ_IDLE)
        return ATTEST_ST_INTERNAL;
    if (gate->el2_req_state != ATTEST_SEP_REQ_DONE)
        return ATTEST_ST_PENDING;

    s64 rc = gate->el2_req_rc;
    if (out_len_out)
        *out_len_out = gate->el2_req_out_len;
    gate->el2_req_state = ATTEST_SEP_REQ_IDLE;
    gate->el2_req_out_buf = NULL;
    gate->el2_req_out_cap = 0;
    gate->el2_req_out_len = 0;
    gate->el2_req_ool_len = 0;
    sep_flush_held_guest_sks(gate, hw, hw_ctx);
    return rc;
}

void attest_sep_channel_cancel(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                               void *hw_ctx)
{
    if (!gate)
        return;
    if (hw)
        sep_hw_pump_rx(gate, hw, hw_ctx);

    gate->el2_req_out_buf = NULL;
    gate->el2_req_out_cap = 0;
    gate->el2_req_out_len = 0;

    if (gate->el2_req_state == ATTEST_SEP_REQ_IDLE || gate->el2_req_state == ATTEST_SEP_REQ_DONE) {
        gate->el2_req_state = ATTEST_SEP_REQ_IDLE;
        gate->el2_req_cancelled = false;
        gate->el2_req_switched_out = false;
        if (hw) {
            sep_el2_wipe_shadows(gate, hw, hw_ctx);
            sep_flush_held_guest_sks(gate, hw, hw_ctx);
        }
        return;
    }

    gate->el2_req_cancelled = true;
}

static bool sep_hw_send(const struct attest_sep_hw_ops *hw, void *hw_ctx, u64 msg0, u64 msg1)
{
    bool use_clock = (hw->now_ticks != NULL && hw->timeout_ticks != 0);
    u64 start = use_clock ? hw->now_ticks(hw_ctx) : 0;
    u32 limit = hw->max_polls ? hw->max_polls : 100000U;
    for (u32 i = 0; use_clock || i < limit; i++) {
        if ((hw->read32(hw_ctx, ATTEST_SEP_MBOX_A2I_CTRL) & ATTEST_SEP_MBOX_CTRL_FULL) == 0) {
            hw->write64(hw_ctx, ATTEST_SEP_MBOX_A2I_SEND0, msg0);
            hw->write64(hw_ctx, ATTEST_SEP_MBOX_A2I_SEND1, msg1);
            return true;
        }
        if (use_clock && (hw->now_ticks(hw_ctx) - start) >= hw->timeout_ticks)
            break;
    }
    return false;
}

/* Polls HW I2A FIFO for a message matching (msg0 & mask) == want, buffering non-matches. */
static bool sep_hw_wait_reply(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                              void *hw_ctx, u64 mask, u64 want, u64 *msg0_out)
{
    bool use_clock = (hw->now_ticks != NULL && hw->timeout_ticks != 0);
    u64 start = use_clock ? hw->now_ticks(hw_ctx) : 0;
    u32 limit = hw->max_polls ? hw->max_polls : 100000U;
    for (u32 i = 0; use_clock || i < limit; i++) {
        if ((hw->read32(hw_ctx, ATTEST_SEP_MBOX_I2A_CTRL) & ATTEST_SEP_MBOX_CTRL_EMPTY) != 0) {
            if (use_clock && (hw->now_ticks(hw_ctx) - start) >= hw->timeout_ticks)
                break;
            continue;
        }
        /* Stop popping HW FIFO if guest_rx has no room for a potential non-matching reply. */
        if (gate->guest_rx_count >= ATTEST_SEP_GUEST_RX_CAP) {
            u64 peek0 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV0);
            if ((peek0 & mask) != want)
                return false;
            (void)hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV1);
            *msg0_out = peek0;
            return true;
        }
        u64 m0 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV0);
        u64 m1 = hw->read64(hw_ctx, ATTEST_SEP_MBOX_I2A_RECV1);
        if ((m0 & mask) == want) {
            *msg0_out = m0;
            return true;
        }
        if (!sep_guest_rx_push(gate, m0, m1))
            return false;
        if (use_clock && (hw->now_ticks(hw_ctx) - start) >= hw->timeout_ticks)
            break;
    }
    return false;
}

static bool sep_hw_set_sks_out(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                               void *hw_ctx, u64 out_iova, u32 out_size)
{
    if ((out_iova & 0xfffULL) != 0 || (out_iova >> 12) > 0xffffffffULL || out_size == 0)
        return false;

    u8 tag_sz = (u8)(ATTEST_SEP_EL2_CTL_TAG_BASE |
                     (gate->el2_ctl_tag_next++ & ATTEST_SEP_EL2_CTL_TAG_MASK));
    u64 m_sz = (u64)ATTEST_SEP_EP_CONTROL | ((u64)tag_sz << 8) |
               ((u64)ATTEST_SEP_CTL_OUT_SIZE << 16) | ((u64)gate->sks_ep << 24) |
               ((u64)out_size << 32);
    u64 want_sz =
        (u64)ATTEST_SEP_EP_CONTROL | ((u64)tag_sz << 8) | ((u64)ATTEST_SEP_CTL_REPLY_TYPE << 16);
    u64 ack = 0;
    if (!sep_hw_send(hw, hw_ctx, m_sz, 0) ||
        !sep_hw_wait_reply(gate, hw, hw_ctx, 0x00ffffffULL, want_sz, &ack))
        return false;

    u8 tag_ad = (u8)(ATTEST_SEP_EL2_CTL_TAG_BASE |
                     (gate->el2_ctl_tag_next++ & ATTEST_SEP_EL2_CTL_TAG_MASK));
    u64 m_ad = (u64)ATTEST_SEP_EP_CONTROL | ((u64)tag_ad << 8) |
               ((u64)ATTEST_SEP_CTL_OUT_ADDR << 16) | ((u64)gate->sks_ep << 24) |
               ((out_iova >> 12) << 32);
    u64 want_ad =
        (u64)ATTEST_SEP_EP_CONTROL | ((u64)tag_ad << 8) | ((u64)ATTEST_SEP_CTL_REPLY_TYPE << 16);
    return sep_hw_send(hw, hw_ctx, m_ad, 0) &&
           sep_hw_wait_reply(gate, hw, hw_ctx, 0x00ffffffULL, want_ad, &ack);
}

int attest_sep_channel_oska_exec(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                                 void *hw_ctx, const u8 *ool_in, size_t ool_len, u8 *dev_out,
                                 size_t dev_cap, size_t *dev_len_out)
{
    if (!gate || !hw || !hw->read32 || !hw->read64 || !hw->write64 || !ool_in || !dev_out ||
        !dev_len_out)
        return -1;

    /* Require fully registered guest SKS endpoints, EL2 shadows, idle guest SKS, and RX headroom.
     */
    if (gate->el2_req_state != ATTEST_SEP_REQ_IDLE || !gate->shadow_buf || !gate->shadow_out_buf ||
        gate->shadow_iova == 0 || gate->shadow_out_iova == 0 || gate->shadow_cap == 0 ||
        gate->shadow_out_cap == 0 || gate->guest_sks_in_iova == 0 ||
        gate->guest_sks_out_iova == 0 || gate->guest_sks_out_size == 0 ||
        gate->guest_sks_in_flight != 0 || gate->guest_rx_count > ATTEST_SEP_GUEST_RX_CAP / 2U)
        return -1;
    if (ool_len < ATTEST_SKS_IMAGE_HEADER_WIRE || ool_len > gate->shadow_cap || ool_len > 0xffffU)
        return -1;

    memcpy(gate->shadow_buf, ool_in, ool_len);
    if (ool_len < gate->shadow_cap)
        memset(gate->shadow_buf + ool_len, 0, gate->shadow_cap - ool_len);
    memset(gate->shadow_out_buf, 0, gate->shadow_out_cap);
    if (hw->clean_buf) {
        hw->clean_buf(hw_ctx, gate->shadow_buf, gate->shadow_cap);
        hw->clean_buf(hw_ctx, gate->shadow_out_buf, gate->shadow_out_cap);
    }

    int rc = -1;
    gate->last_el2_err = 0;
    gate->last_el2_status = 0;
    bool switched_out = false;
    if (!gate->shadow_out_redirected) {
        u64 shadow_out_wire = sep_wire_shadow_iova(gate->shadow_out_iova, gate->guest_sks_out_iova);
        switched_out = sep_hw_set_sks_out(gate, hw, hw_ctx, shadow_out_wire, gate->shadow_out_cap);
        if (!switched_out) {
            gate->last_el2_err = 1;
            goto cleanup;
        }
    }

    u8 seq = (u8)(ATTEST_SEP_EL2_SEQ_BASE | (gate->el2_seq_next++ & ATTEST_SEP_EL2_SEQ_MASK));
    u64 req0 = (u64)gate->sks_ep | ((u64)ATTEST_SKS_OP_PERFORM_OP << 8) | ((u64)seq << 16) |
               ((u64)ool_len << 48);
    u64 want0 = (u64)gate->sks_ep | ((u64)(ATTEST_SKS_OP_PERFORM_OP | ATTEST_SKS_REPLY_BIT) << 8) |
                ((u64)seq << 16);
    u64 rsp0 = 0;

    if (!sep_hw_send(hw, hw_ctx, req0, 0)) {
        gate->last_el2_err = 2;
        goto cleanup;
    }
    if (!sep_hw_wait_reply(gate, hw, hw_ctx, 0x00ffffffULL, want0, &rsp0)) {
        gate->last_el2_err = 3;
        goto cleanup;
    }
    u8 status = (u8)((rsp0 >> 24) & 0xffU);
    u32 rsp_len = (u32)((rsp0 >> 48) & 0xffffU);
    gate->last_el2_status = status;
    if (hw->inval_buf)
        hw->inval_buf(hw_ctx, gate->shadow_out_buf, gate->shadow_out_cap);
    if (status != 0) {
        gate->last_el2_err = 4;
    } else if (rsp_len < ATTEST_SKS_IMAGE_HEADER_WIRE || rsp_len > gate->shadow_out_cap) {
        gate->last_el2_err = 5;
    } else {
        const u8 *der = NULL;
        size_t der_len = 0;
        if (attest_engine_parse_sks_reply(gate->shadow_out_buf, rsp_len, &der, &der_len) == 0 &&
            der_len <= dev_cap) {
            memcpy(dev_out, der, der_len);
            *dev_len_out = der_len;
            gate->el2_oska_calls++;
            rc = 0;
        } else {
            gate->last_el2_err = 6;
        }
    }

cleanup:
    /* Restore Linux's EP_SKS outbound OOL registration if dynamically switched, and wipe shadows.
     */
    if (switched_out)
        (void)sep_hw_set_sks_out(gate, hw, hw_ctx, gate->guest_sks_out_iova,
                                 gate->guest_sks_out_size);
    attest_memzero_explicit(gate->shadow_buf, gate->shadow_cap);
    attest_memzero_explicit(gate->shadow_out_buf, gate->shadow_out_cap);
    if (hw->clean_buf) {
        hw->clean_buf(hw_ctx, gate->shadow_buf, gate->shadow_cap);
        hw->clean_buf(hw_ctx, gate->shadow_out_buf, gate->shadow_out_cap);
    }
    return rc;
}

bool attest_sep_gate_dart_pa_allowed(const struct attest_sep_gate *gate, u64 pa, u64 size)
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
