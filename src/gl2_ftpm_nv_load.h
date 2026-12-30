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

#include "gl2_ftpm_abi.h"
#include "gl2_ftpm_sha256.h"
#include "gl2_ptmon_abi.h"

static inline void gl2_ftpm_nv_wipe(void *p, size_t n)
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
	    slot->pad[0] != 0U || slot->pad[1] != 0U || slot->pad[2] != 0U)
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
	if (o->kind == 1U) {
		if (o->secret_len != 0U)
			return false;
	} else if (o->secret_len == 0U) {
		return false;
	}
	return true;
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
	for (size_t i = 0U; i < 16U; i++)
		st->os_uuid[i] = os_uuid ? os_uuid[i] : 0U;

	bool full_uid1 = (eff_mode == GL2_PT_MODE_FULL) &&
			 ((st->hw_root_flags & GL2_FTPM_HW_FLAG_UID1_LOCKED) != 0U);
	bool uuid_ok = gl2_ftpm_nv_uuid_nonzero(st->os_uuid);
	bool xart_ok = xart_attached && !sep_refused &&
		       live_xart_kind1_rev != UINT64_MAX;

	st->sep_rev_floor = xart_ok ? live_xart_kind1_rev : 0ULL;
	if (full_uid1 && uuid_ok && xart_ok)
		st->hw_root_flags |= GL2_FTPM_HW_FLAG_XART_READY;

	if (!raw_blob || raw_len == 0U)
		return 0;
	if (!full_uid1 || !uuid_ok)
		return -95;
	if (!xart_ok || live_xart_kind1_rev == 0ULL)
		return -13;
	if (raw_len != GL2_FTPM_NV_BLOB_SIZE)
		return -22;

	struct gl2_ftpm_nv_blob blob;
	const uint8_t *src = (const uint8_t *)raw_blob;
	uint8_t *dst = (uint8_t *)&blob;

	for (size_t i = 0U; i < sizeof(blob); i++)
		dst[i] = src[i];

	int rc = -22;
	uint8_t mac_key[32];
	uint8_t exp_tag[32];
	uint8_t enc_in[30] = {
		'N', 'V', '-', 'E', 'N', 'C', '-', 'F', 'U', 'L', 'L', '-', 'v', '1'
	};
	uint8_t enc_key[32];
	struct gl2_ftpm_persist cand[GL2_FTPM_MAX_PERSIST];

	if (blob.magic != GL2_FTPM_NV_MAGIC ||
	    blob.version != GL2_FTPM_NV_VERSION ||
	    blob.flags != GL2_FTPM_NV_FLAG_FULL_UID1 ||
	    (blob.persist_bitmap & ~0xFU) != 0U)
		goto out;

	ftpm_hmac_sha256(st->hw_root_key, "NV-MAC-FULL-v1", 14U, mac_key);
	ftpm_hmac_sha256(mac_key, &blob, offsetof(struct gl2_ftpm_nv_blob, tag),
			 exp_tag);
	if (!gl2_ftpm_nv_ct_eq(blob.tag, exp_tag, 32U) ||
	    !gl2_ftpm_nv_ct_eq(blob.os_uuid, st->os_uuid, 16U) ||
	    blob.sep_xart_rev_floor != live_xart_kind1_rev ||
	    blob.nv_seq == 0ULL || blob.nv_seq == UINT64_MAX) {
		rc = -13;
		goto out;
	}

	for (size_t i = 0U; i < 16U; i++)
		enc_in[14U + i] = blob.iv[i];
	ftpm_hmac_sha256(st->hw_root_key, enc_in, sizeof(enc_in), enc_key);
	gl2_ftpm_nv_xor_stream(enc_key, blob.ciphertext, (uint8_t *)cand,
			       sizeof(cand));

	for (uint32_t i = 0U; i < GL2_FTPM_MAX_PERSIST; i++) {
		bool used = (blob.persist_bitmap & (1U << i)) != 0U;

		if (!gl2_ftpm_nv_slot_valid(&cand[i], i, used)) {
			rc = -22;
			goto out;
		}
	}

	for (size_t i = 0U; i < sizeof(cand); i++)
		((uint8_t *)st->persist)[i] = ((const uint8_t *)cand)[i];
	st->nv_seq = blob.nv_seq;
	if (blob.sep_xart_rev_floor > st->sep_rev_floor)
		st->sep_rev_floor = blob.sep_xart_rev_floor;
	rc = 1; /* loaded and verified */

out:
	gl2_ftpm_nv_wipe(&blob, sizeof(blob));
	gl2_ftpm_nv_wipe(cand, sizeof(cand));
	gl2_ftpm_nv_wipe(mac_key, sizeof(mac_key));
	gl2_ftpm_nv_wipe(exp_tag, sizeof(exp_tag));
	gl2_ftpm_nv_wipe(enc_in, sizeof(enc_in));
	gl2_ftpm_nv_wipe(enc_key, sizeof(enc_key));
	return rc;
}

#endif /* __GL2_FTPM_NV_LOAD_H__ */
