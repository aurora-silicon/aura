/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_NV_LOAD_H__
#define __GL2_FTPM_NV_LOAD_H__

/*
 * Freestanding Stage 2 cold-boot validator and decryptor for UID1-sealed fTPM
 * persistent-handle NV state (<ESP_UUID>;aurora/gl2-ftpm-nv.bin, 1120 B).
 * Shared between src/gl2_ftpm_loader.c and host unit tests.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <string.h>

#include "gl2_ftpm_abi.h"
#include "gl2_ftpm_sha256.h"
#include "gl2_ptmon_abi.h"

static __attribute__((noinline)) void gl2_ftpm_nv_wipe(void *p, size_t n)
{
	volatile uint8_t *v = (volatile uint8_t *)p;

	while (n--)
		*v++ = 0U;
}

static inline bool gl2_ftpm_nv_ct_eq(const void *a, const void *b, size_t n)
{
	const uint8_t *pa = (const uint8_t *)a;
	const uint8_t *pb = (const uint8_t *)b;
	uint8_t diff = 0U;

	for (size_t i = 0U; i < n; i++)
		diff |= (uint8_t)(pa[i] ^ pb[i]);
	return diff == 0U;
}

static inline void gl2_ftpm_nv_xor_stream(const uint8_t enc_key[32],
					  const uint8_t *in, uint8_t *out,
					  uint32_t len)
{
	uint8_t ctr_buf[4];
	uint8_t ks[32];
	uint32_t blk = 0U;
	uint32_t off = 0U;

	while (off < len) {
		uint32_t take = (len - off) < 32U ? (len - off) : 32U;

		ftpm_put_be32(ctr_buf, blk++);
		ftpm_hmac_sha256(enc_key, ctr_buf, 4U, ks);
		for (uint32_t i = 0U; i < take; i++)
			out[off + i] = (uint8_t)(in[off + i] ^ ks[i]);
		off += take;
	}
	gl2_ftpm_nv_wipe(ks, sizeof(ks));
}

static inline bool gl2_ftpm_nv_slot_valid(const struct gl2_ftpm_persist *slot,
					  uint32_t idx, bool expect_used)
{
	if (!expect_used) {
		const uint8_t *raw = (const uint8_t *)slot;
		uint8_t acc = 0U;

		for (size_t i = 0U; i < sizeof(*slot); i++)
			acc |= raw[i];
		return acc == 0U;
	}
	if (slot->used != 1U ||
	    slot->handle != GL2_FTPM_PERSIST_BASE + idx ||
	    (slot->pad[0] | slot->pad[1] | slot->pad[2]) != 0U)
		return false;

	const struct gl2_ftpm_obj *o = &slot->obj;

	if (o->pub_len < 14U || o->pub_len > GL2_FTPM_PUB_MAX ||
	    o->secret_len > GL2_FTPM_SECRET_MAX ||
	    o->auth_len > GL2_FTPM_AUTH_MAX ||
	    o->kind == 0U || o->kind > 5U)
		return false;
	if (ftpm_get_be16(o->pub + 2U) != 0x000BU) /* TPM2_ALG_SHA256 */
		return false;
	uint16_t ap_len = ftpm_get_be16(o->pub + 8U);

	if ((ap_len != 0U && ap_len != 32U) || (uint32_t)(10U + ap_len) > o->pub_len)
		return false;
	/* Primary SRK derives from SK at use (secret_len == 0); child objects carry secret */
	return (o->kind == 1U) ? (o->secret_len == 0U) : (o->secret_len != 0U);
}

static inline bool gl2_ftpm_nv_uuid_nonzero(const uint8_t u[16])
{
	uint8_t acc = 0U;

	for (size_t i = 0U; i < 16U; i++)
		acc |= u[i];
	return acc != 0U;
}

static inline int gl2_ftpm_nv_try_load(struct gl2_ftpm_state *st,
				       uint32_t eff_mode,
				       bool xart_attached,
				       uint64_t live_xart_kind1_rev,
				       const uint8_t os_uuid[16],
				       bool sep_refused,
				       const void *raw_blob,
				       size_t raw_len)
{
	if (!st)
		return -22;

	st->nv_seq = 0ULL;
	st->hw_root_flags &= ~GL2_FTPM_HW_FLAG_XART_READY;
	if (os_uuid)
		memcpy(st->os_uuid, os_uuid, 16U);
	else
		memset(st->os_uuid, 0, 16U);

	bool full_uid1 = (eff_mode == GL2_PT_MODE_FULL) &&
			 ((st->hw_root_flags & GL2_FTPM_HW_FLAG_UID1_LOCKED) != 0U);
	bool uuid_ok = gl2_ftpm_nv_uuid_nonzero(st->os_uuid);
	bool xart_ok = xart_attached && !sep_refused &&
		       live_xart_kind1_rev != 0ULL &&
		       live_xart_kind1_rev != UINT64_MAX;

	st->sep_rev_floor = xart_ok ? live_xart_kind1_rev : 0ULL;
	if (full_uid1 && uuid_ok && xart_ok)
		st->hw_root_flags |= GL2_FTPM_HW_FLAG_XART_READY;

	if (!raw_blob || raw_len == 0U)
		return 0;
	if (!full_uid1 || !uuid_ok)
		return -95;
	if (!xart_ok)
		return -13;
	if (raw_len != GL2_FTPM_NV_BLOB_SIZE)
		return -22;

	const uint8_t *raw = (const uint8_t *)raw_blob;
	struct {
		struct {
			uint32_t magic;
			uint32_t version;
			uint32_t flags;
			uint32_t persist_bitmap;
			uint64_t nv_seq;
			uint64_t sep_xart_rev_floor;
			uint8_t os_uuid[16];
			uint8_t iv[16];
		} hdr;
		uint8_t mac_key[32];
		uint8_t exp_tag[32];
		uint8_t enc_in[30];
		uint8_t enc_key[32];
		struct gl2_ftpm_persist cand[GL2_FTPM_MAX_PERSIST];
	} ws;
	int rc = -22;

	_Static_assert(sizeof(ws.hdr) == offsetof(struct gl2_ftpm_nv_blob, ciphertext),
		       "nv blob header prefix layout");
	memcpy(&ws.hdr, raw, sizeof(ws.hdr));

	if (ws.hdr.magic != GL2_FTPM_NV_MAGIC ||
	    ws.hdr.version != GL2_FTPM_NV_VERSION ||
	    ws.hdr.flags != GL2_FTPM_NV_FLAG_FULL_UID1 ||
	    (ws.hdr.persist_bitmap & ~0xFU) != 0U)
		goto out;

	ftpm_hmac_sha256(st->hw_root_key, "NV-MAC-FULL-v1", 14U, ws.mac_key);
	ftpm_hmac_sha256(ws.mac_key, raw, offsetof(struct gl2_ftpm_nv_blob, tag),
			 ws.exp_tag);
	if (!gl2_ftpm_nv_ct_eq(raw + offsetof(struct gl2_ftpm_nv_blob, tag),
			       ws.exp_tag, 32U) ||
	    !gl2_ftpm_nv_ct_eq(ws.hdr.os_uuid, st->os_uuid, 16U) ||
	    ws.hdr.sep_xart_rev_floor != live_xart_kind1_rev ||
	    ws.hdr.nv_seq == 0ULL || ws.hdr.nv_seq == UINT64_MAX) {
		rc = -13;
		goto out;
	}

	memcpy(ws.enc_in, "NV-ENC-FULL-v1", 14U);
	memcpy(ws.enc_in + 14U, ws.hdr.iv, 16U);
	ftpm_hmac_sha256(st->hw_root_key, ws.enc_in, sizeof(ws.enc_in), ws.enc_key);
	gl2_ftpm_nv_xor_stream(ws.enc_key,
			       raw + offsetof(struct gl2_ftpm_nv_blob, ciphertext),
			       (uint8_t *)ws.cand, sizeof(ws.cand));

	for (uint32_t i = 0U; i < GL2_FTPM_MAX_PERSIST; i++) {
		bool used = (ws.hdr.persist_bitmap & (1U << i)) != 0U;

		if (!gl2_ftpm_nv_slot_valid(&ws.cand[i], i, used)) {
			rc = -22;
			goto out;
		}
	}

	memcpy(st->persist, ws.cand, sizeof(ws.cand));
	st->nv_seq = ws.hdr.nv_seq;
	st->sep_rev_floor = ws.hdr.sep_xart_rev_floor;
	rc = 1; /* loaded and verified */

out:
	gl2_ftpm_nv_wipe(&ws, sizeof(ws));
	return rc;
}

#endif /* __GL2_FTPM_NV_LOAD_H__ */
