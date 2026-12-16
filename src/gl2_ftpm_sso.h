/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Full TPM 2.0 SSO & Persistent Storage Hierarchy for GL2 fTPM.
 *
 * Implements TCG TPM 2.0 Part 3 wire-compatible:
 *  - Object hierarchy: CreatePrimary (0x131), Create (0x153), Load (0x157),
 *    Sign (0x15D, strictly refusing AK 0x80000000), Unseal (0x15E),
 *    EvictControl (0x120), ReadPublic (extended), FlushContext (extended)
 *  - Policy sessions: StartAuthSession (0x176), PolicyPCR (0x17F),
 *    PolicyGetDigest (0x189)
 *  - NV storage: NV_DefineSpace (0x12A), NV_Write (0x137), NV_Read (0x14E),
 *    NV_ReadPublic (0x169), NV_UndefineSpace (0x122)
 *  - Reboot persistence: GL2_FTPM_OP_EXPORT_NVRAM / GL2_FTPM_OP_IMPORT_NVRAM
 *    AEAD-wrapped under a 32-byte wrap key sealed by Apple SEP sealedHashesBound.
 */
#ifndef __GL2_FTPM_SSO_H__
#define __GL2_FTPM_SSO_H__

#include <stddef.h>
#include <stdint.h>

#include "gl2_ftpm_abi.h"
#include "gl2_ftpm_sha256.h"
#include "gl2_ftpm_p256.h"

/* Additional TPM 2.0 command codes */
#define TPM2_CC_EVICT_CONTROL		0x00000120U
#define TPM2_CC_NV_UNDEFINE_SPACE	0x00000122U
#define TPM2_CC_NV_DEFINE_SPACE		0x0000012AU
#define TPM2_CC_CREATE_PRIMARY		0x00000131U
#define TPM2_CC_NV_WRITE		0x00000137U
#define TPM2_CC_NV_READ			0x0000014EU
#define TPM2_CC_CREATE			0x00000153U
#define TPM2_CC_LOAD			0x00000157U
#define TPM2_CC_SIGN			0x0000015DU
#define TPM2_CC_UNSEAL			0x0000015EU
#define TPM2_CC_CONTEXT_LOAD		0x00000161U
#define TPM2_CC_CONTEXT_SAVE		0x00000162U
#define TPM2_CC_NV_READ_PUBLIC		0x00000169U
#define TPM2_CC_START_AUTH_SESSION	0x00000176U
#define TPM2_CC_POLICY_PCR		0x0000017FU
#define TPM2_CC_POLICY_GET_DIGEST	0x00000189U

/* Additional TPM 2.0 constants */
#define TPM2_ALG_AES			0x0006U
#define TPM2_ALG_KEYEDHASH		0x0008U
#define TPM2_ALG_CFB			0x0043U

#define TPM2_RH_OWNER			0x40000001U
#define TPM2_RH_NULL			0x40000007U
#define TPM2_RS_PW			0x40000009U
#define TPM2_RH_ENDORSEMENT		0x4000000BU
#define TPM2_RH_PLATFORM		0x4000000CU

#define TPM2_ST_CREATION		0x8021U

#define TPM2_RC_INTEGRITY		0x0000009FU
#define TPM2_RC_SIZE			0x00000095U
#define TPM2_RC_ATTRIBUTES		0x00000082U
#define TPM2_RC_TYPE			0x0000008AU
#define TPM2_RC_AUTH_FAIL		0x0000098EU
#define TPM2_RC_POLICY_FAIL		0x0000099DU
#define TPM2_RC_NV_DEFINED		0x0000014CU
#define TPM2_RC_NV_UNINITIALIZED	0x0000014AU
#define TPM2_RC_NV_RANGE		0x00000146U
#define TPM2_RC_OBJECT_MEMORY		0x00000902U
#define TPM2_RC_SESSION_MEMORY		0x00000903U
#define TPM2_RC_REFERENCE_H0		0x00000910U
#define TPM2_RC_NV_SPACE		0x0000014BU

#define TPMA_OBJ_FIXED_TPM		(1U << 1)
#define TPMA_OBJ_FIXED_PARENT		(1U << 4)
#define TPMA_OBJ_SENSITIVE_ORIGIN	(1U << 5)
#define TPMA_OBJ_USER_WITH_AUTH		(1U << 6)
#define TPMA_OBJ_RESTRICTED		(1U << 16)
#define TPMA_OBJ_DECRYPT		(1U << 17)
#define TPMA_OBJ_SIGN			(1U << 18)

#define TPM2_SE_POLICY			0x01U
#define TPM2_SE_TRIAL			0x03U

#define GL2_PRIV_BLOB_MAGIC		0x47325052U /* "G2PR" */

struct gl2_ftpm_priv_plain {
	uint32_t magic;
	uint16_t type;
	uint16_t secret_len;
	uint16_t auth_len;
	uint16_t pad;
	uint8_t auth_value[32];
	uint8_t priv[32];
	uint8_t secret[GL2_FTPM_OBJ_SECRET_MAX];
};

static struct gl2_ftpm_obj *ftpm_find_obj(struct gl2_ftpm_state *st, uint32_t handle)
{
	if (!handle || handle == GL2_FTPM_AK_HANDLE)
		return NULL;
	for (uint32_t i = 0; i < GL2_FTPM_MAX_OBJECTS; i++) {
		if (st->objects[i].handle == handle)
			return &st->objects[i];
	}
	return NULL;
}

static struct gl2_ftpm_obj *ftpm_alloc_obj(struct gl2_ftpm_state *st)
{
	for (uint32_t i = 0; i < GL2_FTPM_MAX_OBJECTS; i++) {
		if (st->objects[i].handle == 0)
			return &st->objects[i];
	}
	return NULL;
}

static uint32_t ftpm_next_transient_handle(struct gl2_ftpm_state *st)
{
	for (uint32_t tries = 0; tries < 256; tries++) {
		st->next_transient_seq = (st->next_transient_seq % 254U) + 1U;
		uint32_t h = 0x80000000U + st->next_transient_seq;
		if (!ftpm_find_obj(st, h))
			return h;
	}
	return 0;
}

static struct gl2_ftpm_session *ftpm_find_session(struct gl2_ftpm_state *st, uint32_t handle)
{
	for (uint32_t i = 0; i < GL2_FTPM_MAX_SESSIONS; i++) {
		if (st->sessions[i].active && st->sessions[i].handle == handle)
			return &st->sessions[i];
	}
	return NULL;
}

static struct gl2_ftpm_nv *ftpm_find_nv(struct gl2_ftpm_state *st, uint32_t handle)
{
	if (!handle)
		return NULL;
	for (uint32_t i = 0; i < GL2_FTPM_MAX_NV; i++) {
		if (st->nv[i].handle == handle)
			return &st->nv[i];
	}
	return NULL;
}

static void ftpm_compute_name(const uint8_t *pub, size_t pub_len, uint8_t name_out[34])
{
	name_out[0] = 0x00;
	name_out[1] = 0x0b; /* TPM2_ALG_SHA256 */
	ftpm_sha256_once(pub, pub_len, name_out + 2);
}

static void ftpm_ctr_xor(const uint8_t key[32], const uint8_t nonce[16],
			 uint8_t *buf, size_t len)
{
	uint8_t ctr_in[20];
	uint8_t ks[32];
	uint32_t blk = 0;
	size_t off = 0;

	ftpm_memcpy(ctr_in, nonce, 16);
	while (off < len) {
		ftpm_put_be32(ctr_in + 16, blk++);
		ftpm_hmac_sha256(key, ctr_in, sizeof(ctr_in), ks);
		size_t chunk = (len - off < 32) ? (len - off) : 32;
		for (size_t i = 0; i < chunk; i++)
			buf[off + i] ^= ks[i];
		off += chunk;
	}
	ftpm_zero(ks, sizeof(ks));
	ftpm_zero(ctr_in, sizeof(ctr_in));
}

static void ftpm_aead_tag(const uint8_t key[32], const uint8_t nonce[16],
			  const uint8_t *aad, size_t aad_len,
			  const uint8_t *ct, size_t ct_len,
			  uint8_t mac_out[32])
{
	uint8_t mkey[32];
	struct ftpm_sha256_ctx ctx;
	uint8_t ipad[64], opad[64], inner[32];

	ftpm_hmac_sha256(key, (const uint8_t *)"GL2-AEAD-MAC-V1", 15, mkey);
	ftpm_memset(ipad, 0x36, 64);
	ftpm_memset(opad, 0x5c, 64);
	for (size_t i = 0; i < 32; i++) {
		ipad[i] ^= mkey[i];
		opad[i] ^= mkey[i];
	}
	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, ipad, 64);
	ftpm_sha256_update(&ctx, nonce, 16);
	if (aad && aad_len)
		ftpm_sha256_update(&ctx, aad, aad_len);
	if (ct && ct_len)
		ftpm_sha256_update(&ctx, ct, ct_len);
	ftpm_sha256_final(&ctx, inner);

	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, opad, 64);
	ftpm_sha256_update(&ctx, inner, 32);
	ftpm_sha256_final(&ctx, mac_out);

	ftpm_zero(mkey, sizeof(mkey));
	ftpm_zero(ipad, sizeof(ipad));
	ftpm_zero(opad, sizeof(opad));
	ftpm_zero(inner, sizeof(inner));
}

/* Parse & verify a single TPMS_AUTH_COMMAND (password or PolicyPCR session). */
static uint32_t ftpm_verify_auth(struct gl2_ftpm_state *st,
				 uint16_t tag, const uint8_t *cmd,
				 uint32_t cmd_len, uint32_t *pos_io,
				 const uint8_t *exp_auth, uint16_t exp_auth_len,
				 const uint8_t exp_policy[32],
				 int allow_user_auth)
{
	uint32_t pos = *pos_io;

	if (tag != TPM2_ST_SESSIONS)
		return TPM2_RC_AUTH_FAIL;
	if (pos + 4 > cmd_len)
		return TPM2_RC_COMMAND_SIZE;

	uint32_t auth_sz = ftpm_get_be32(cmd + pos);
	pos += 4;
	if (auth_sz < 9 || auth_sz > cmd_len - pos)
		return TPM2_RC_COMMAND_SIZE;

	uint32_t aend = pos + auth_sz;
	uint32_t sh = ftpm_get_be32(cmd + pos);
	pos += 4;
	if (pos + 2 > aend)
		return TPM2_RC_COMMAND_SIZE;
	uint16_t nonce_len = ftpm_get_be16(cmd + pos);
	pos += 2;
	if (pos + nonce_len + 3 > aend)
		return TPM2_RC_COMMAND_SIZE;
	pos += nonce_len;
	uint8_t sattrs = cmd[pos++];
	uint16_t hmac_len = ftpm_get_be16(cmd + pos);
	pos += 2;
	if (pos + hmac_len > aend)
		return TPM2_RC_COMMAND_SIZE;
	const uint8_t *pw = cmd + pos;

	*pos_io = aend;

	int has_policy = exp_policy && !ftpm_is_all_zero(exp_policy, 32);

	if (sh == TPM2_RS_PW) {
		if (has_policy && !allow_user_auth)
			return TPM2_RC_POLICY_FAIL;
		if (exp_auth_len == 0 && hmac_len == 0)
			return TPM2_RC_SUCCESS;
		if (hmac_len != exp_auth_len || !exp_auth)
			return TPM2_RC_AUTH_FAIL;
		if (!ftpm_ct_eq(pw, exp_auth, exp_auth_len))
			return TPM2_RC_AUTH_FAIL;
		return TPM2_RC_SUCCESS;
	}

	struct gl2_ftpm_session *sess = ftpm_find_session(st, sh);
	if (!sess)
		return TPM2_RC_HANDLE;
	if (sess->type != TPM2_SE_POLICY)
		return TPM2_RC_POLICY_FAIL;
	if (!has_policy)
		return TPM2_RC_POLICY_FAIL;

	int ok = ftpm_ct_eq(sess->digest, exp_policy, 32);
	if (!(sattrs & 1U)) { /* continueSession == 0 -> auto-flush */
		ftpm_zero(sess, sizeof(*sess));
	}
	return ok ? TPM2_RC_SUCCESS : TPM2_RC_POLICY_FAIL;
}

static size_t ftpm_encode_ecc_public(uint32_t attrs, const uint8_t auth_policy[32],
				     int is_storage, const uint8_t pub_x[32],
				     const uint8_t pub_y[32], uint8_t out[GL2_FTPM_OBJ_PUB_MAX])
{
	size_t p = 0;
	int has_pol = !ftpm_is_all_zero(auth_policy, 32);

	ftpm_put_be16(out + p, TPM2_ALG_ECC); p += 2;
	ftpm_put_be16(out + p, TPM2_ALG_SHA256); p += 2;
	ftpm_put_be32(out + p, attrs); p += 4;
	if (has_pol) {
		ftpm_put_be16(out + p, 32); p += 2;
		ftpm_memcpy(out + p, auth_policy, 32); p += 32;
	} else {
		ftpm_put_be16(out + p, 0); p += 2;
	}
	if (is_storage) {
		/* symmetric: AES-128-CFB; scheme: NULL */
		ftpm_put_be16(out + p, TPM2_ALG_AES); p += 2;
		ftpm_put_be16(out + p, 128); p += 2;
		ftpm_put_be16(out + p, TPM2_ALG_CFB); p += 2;
		ftpm_put_be16(out + p, TPM2_ALG_NULL); p += 2;
	} else {
		/* symmetric: NULL; scheme: ECDSA-SHA256 */
		ftpm_put_be16(out + p, TPM2_ALG_NULL); p += 2;
		ftpm_put_be16(out + p, TPM2_ALG_ECDSA); p += 2;
		ftpm_put_be16(out + p, TPM2_ALG_SHA256); p += 2;
	}
	ftpm_put_be16(out + p, TPM2_ECC_NIST_P256); p += 2;
	ftpm_put_be16(out + p, TPM2_ALG_NULL); p += 2; /* kdf */
	ftpm_put_be16(out + p, 32); p += 2;
	ftpm_memcpy(out + p, pub_x, 32); p += 32;
	ftpm_put_be16(out + p, 32); p += 2;
	ftpm_memcpy(out + p, pub_y, 32); p += 32;
	return p;
}

static size_t ftpm_encode_keyedhash_public(uint32_t attrs, const uint8_t auth_policy[32],
					   const uint8_t unique[32],
					   uint8_t out[GL2_FTPM_OBJ_PUB_MAX])
{
	size_t p = 0;
	int has_pol = !ftpm_is_all_zero(auth_policy, 32);

	ftpm_put_be16(out + p, TPM2_ALG_KEYEDHASH); p += 2;
	ftpm_put_be16(out + p, TPM2_ALG_SHA256); p += 2;
	ftpm_put_be32(out + p, attrs); p += 4;
	if (has_pol) {
		ftpm_put_be16(out + p, 32); p += 2;
		ftpm_memcpy(out + p, auth_policy, 32); p += 32;
	} else {
		ftpm_put_be16(out + p, 0); p += 2;
	}
	ftpm_put_be16(out + p, TPM2_ALG_NULL); p += 2; /* scheme */
	ftpm_put_be16(out + p, 32); p += 2;
	ftpm_memcpy(out + p, unique, 32); p += 32;
	return p;
}

static int ftpm_parse_in_sensitive(const uint8_t *cmd, uint32_t cmd_len, uint32_t *pos_io,
				   uint8_t auth_out[32], uint16_t *auth_len_out,
				   uint8_t data_out[GL2_FTPM_OBJ_SECRET_MAX],
				   uint16_t *data_len_out)
{
	uint32_t pos = *pos_io;

	if (pos + 2 > cmd_len)
		return -1;
	uint16_t sens_sz = ftpm_get_be16(cmd + pos);
	pos += 2;
	if (pos + sens_sz > cmd_len)
		return -1;
	uint32_t send = pos + sens_sz;

	ftpm_memset(auth_out, 0, 32);
	*auth_len_out = 0;
	if (data_out)
		ftpm_memset(data_out, 0, GL2_FTPM_OBJ_SECRET_MAX);
	if (data_len_out)
		*data_len_out = 0;

	if (sens_sz >= 4) {
		uint16_t alen = ftpm_get_be16(cmd + pos);
		pos += 2;
		if (alen > 32 || pos + alen + 2 > send)
			return -1;
		ftpm_memcpy(auth_out, cmd + pos, alen);
		*auth_len_out = alen;
		pos += alen;

		uint16_t dlen = ftpm_get_be16(cmd + pos);
		pos += 2;
		if (dlen > GL2_FTPM_OBJ_SECRET_MAX || pos + dlen > send)
			return -1;
		if (data_out && dlen)
			ftpm_memcpy(data_out, cmd + pos, dlen);
		if (data_len_out)
			*data_len_out = dlen;
	}
	*pos_io = send;
	return 0;
}

static int ftpm_parse_in_public(const uint8_t *cmd, uint32_t cmd_len, uint32_t *pos_io,
				uint16_t *type_out, uint32_t *attrs_out,
				uint8_t policy_out[32], const uint8_t **raw_out,
				uint16_t *raw_len_out)
{
	uint32_t pos = *pos_io;

	if (pos + 2 > cmd_len)
		return -1;
	uint16_t psz = ftpm_get_be16(cmd + pos);
	pos += 2;
	if (psz < 10 || pos + psz > cmd_len)
		return -1;
	const uint8_t *pub = cmd + pos;
	uint16_t type = ftpm_get_be16(pub + 0);
	uint16_t nalg = ftpm_get_be16(pub + 2);
	uint32_t attrs = ftpm_get_be32(pub + 4);
	uint16_t pol_len = ftpm_get_be16(pub + 8);

	if (nalg != TPM2_ALG_SHA256)
		return -1;
	if (pol_len != 0 && pol_len != 32)
		return -1;
	if (10U + pol_len > psz)
		return -1;

	ftpm_memset(policy_out, 0, 32);
	if (pol_len == 32)
		ftpm_memcpy(policy_out, pub + 10, 32);

	*type_out = type;
	*attrs_out = attrs;
	if (raw_out)
		*raw_out = pub;
	if (raw_len_out)
		*raw_len_out = psz;
	*pos_io = pos + psz;
	return 0;
}

static int ftpm_tpm2_create_primary(struct gl2_ftpm_state *st, uint16_t tag,
				    const uint8_t *cmd, uint32_t cmd_len,
				    uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t hierarchy = ftpm_get_be32(cmd + pos);
	pos += 4;
	if (hierarchy != TPM2_RH_OWNER && hierarchy != TPM2_RH_NULL &&
	    hierarchy != TPM2_RH_ENDORSEMENT)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos, NULL, 0, NULL, 1);
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);

	uint8_t user_auth[32];
	uint16_t user_auth_len = 0;
	if (ftpm_parse_in_sensitive(cmd, cmd_len, &pos, user_auth, &user_auth_len, NULL, NULL) != 0)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);

	uint16_t type = 0, raw_len = 0;
	uint32_t attrs = 0;
	uint8_t policy[32];
	const uint8_t *raw_pub = NULL;
	if (ftpm_parse_in_public(cmd, cmd_len, &pos, &type, &attrs, policy, &raw_pub, &raw_len) != 0)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	if (type != TPM2_ALG_ECC)
		return ftpm_tpm2_err(resp, TPM2_RC_TYPE);

	struct gl2_ftpm_obj *obj = ftpm_alloc_obj(st);
	if (!obj)
		return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);
	uint32_t handle = ftpm_next_transient_handle(st);
	if (!handle)
		return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);

	/* Deterministic P-256 primary seed under RH_OWNER/ENDORSEMENT; ephemeral under RH_NULL */
	uint8_t seed[32];
	if (hierarchy == TPM2_RH_NULL) {
		ftpm_drbg_bytes(st, seed, 32);
	} else {
		struct ftpm_sha256_ctx ctx;
		uint8_t hbuf[4];
		ftpm_put_be32(hbuf, hierarchy);
		ftpm_sha256_init(&ctx);
		ftpm_sha256_update(&ctx, (const uint8_t *)"GL2-PRIMARY-V1", 14);
		ftpm_sha256_update(&ctx, st->sk, 32);
		ftpm_sha256_update(&ctx, hbuf, 4);
		ftpm_sha256_update(&ctx, raw_pub, raw_len);
		ftpm_sha256_final(&ctx, seed);
	}

	ftpm_memset(obj, 0, sizeof(*obj));
	if (ftpm_p256_keygen(seed, obj->priv, obj->pub_x, obj->pub_y) != 0) {
		ftpm_zero(seed, sizeof(seed));
		ftpm_zero(obj, sizeof(*obj));
		return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);
	}
	ftpm_zero(seed, sizeof(seed));

	int is_storage = (attrs & (TPMA_OBJ_DECRYPT | TPMA_OBJ_RESTRICTED)) ==
			 (TPMA_OBJ_DECRYPT | TPMA_OBJ_RESTRICTED);
	obj->handle = handle;
	obj->parent_handle = hierarchy;
	obj->type = TPM2_ALG_ECC;
	obj->attrs = attrs | TPMA_OBJ_FIXED_TPM | TPMA_OBJ_FIXED_PARENT | TPMA_OBJ_SENSITIVE_ORIGIN;
	obj->auth_len = user_auth_len;
	ftpm_memcpy(obj->auth_value, user_auth, user_auth_len);
	ftpm_memcpy(obj->auth_policy, policy, 32);
	obj->pub_len = (uint16_t)ftpm_encode_ecc_public(obj->attrs, obj->auth_policy,
							is_storage, obj->pub_x, obj->pub_y,
							obj->pub_blob);
	ftpm_compute_name(obj->pub_blob, obj->pub_len, obj->name);
	ftpm_zero(user_auth, sizeof(user_auth));

	/* Build TPM2_CreatePrimary response */
	uint32_t out = 10;
	ftpm_put_be32(resp + out, handle); out += 4;
	uint32_t ps_pos = out; out += 4;
	uint32_t pstart = out;

	/* outPublic */
	ftpm_put_be16(resp + out, obj->pub_len); out += 2;
	ftpm_memcpy(resp + out, obj->pub_blob, obj->pub_len); out += obj->pub_len;
	/* creationData (minimal valid empty) */
	ftpm_put_be16(resp + out, 0); out += 2;
	/* creationHash (SHA-256 of outPublic) */
	ftpm_put_be16(resp + out, 32); out += 2;
	ftpm_sha256_once(obj->pub_blob, obj->pub_len, resp + out); out += 32;
	/* creationTicket (TPMT_TK_CREATION) */
	ftpm_put_be16(resp + out, TPM2_ST_CREATION); out += 2;
	ftpm_put_be32(resp + out, hierarchy); out += 4;
	ftpm_put_be16(resp + out, 0); out += 2;
	/* name */
	ftpm_put_be16(resp + out, 34); out += 2;
	ftpm_memcpy(resp + out, obj->name, 34); out += 34;

	ftpm_put_be32(resp + ps_pos, out - pstart);
	ftpm_memset(resp + out, 0, 5); out += 5;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static void ftpm_derive_child_wrap_key(const struct gl2_ftpm_state *st,
				       const struct gl2_ftpm_obj *parent,
				       const uint8_t child_name[34],
				       uint8_t key_out[32])
{
	struct ftpm_sha256_ctx ctx;

	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, (const uint8_t *)"GL2-CHILD-WRAP-V1", 17);
	ftpm_sha256_update(&ctx, st->sk, 32);
	ftpm_sha256_update(&ctx, parent->priv, 32);
	ftpm_sha256_update(&ctx, parent->name, 34);
	ftpm_sha256_update(&ctx, child_name, 34);
	ftpm_sha256_final(&ctx, key_out);
}

static int ftpm_tpm2_create(struct gl2_ftpm_state *st, uint16_t tag,
			    const uint8_t *cmd, uint32_t cmd_len,
			    uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t parent_h = ftpm_get_be32(cmd + pos);
	pos += 4;

	struct gl2_ftpm_obj *parent = ftpm_find_obj(st, parent_h);
	if (!parent)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	if ((parent->attrs & (TPMA_OBJ_DECRYPT | TPMA_OBJ_RESTRICTED)) !=
	    (TPMA_OBJ_DECRYPT | TPMA_OBJ_RESTRICTED))
		return ftpm_tpm2_err(resp, TPM2_RC_ATTRIBUTES);

	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos,
					parent->auth_value, parent->auth_len,
					parent->auth_policy,
					!!(parent->attrs & TPMA_OBJ_USER_WITH_AUTH));
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);

	struct gl2_ftpm_priv_plain plain;
	ftpm_memset(&plain, 0, sizeof(plain));
	plain.magic = GL2_PRIV_BLOB_MAGIC;

	if (ftpm_parse_in_sensitive(cmd, cmd_len, &pos, plain.auth_value, &plain.auth_len,
				    plain.secret, &plain.secret_len) != 0)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);

	uint16_t type = 0;
	uint32_t attrs = 0;
	uint8_t policy[32];
	if (ftpm_parse_in_public(cmd, cmd_len, &pos, &type, &attrs, policy, NULL, NULL) != 0) {
		ftpm_zero(&plain, sizeof(plain));
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	}
	if (type != TPM2_ALG_ECC && type != TPM2_ALG_KEYEDHASH) {
		ftpm_zero(&plain, sizeof(plain));
		return ftpm_tpm2_err(resp, TPM2_RC_TYPE);
	}

	uint8_t out_pub[GL2_FTPM_OBJ_PUB_MAX];
	uint16_t out_pub_len = 0;
	uint8_t child_name[34];

	plain.type = type;
	if (type == TPM2_ALG_ECC) {
		uint8_t seed[32], pub_x[32], pub_y[32];
		ftpm_drbg_bytes(st, seed, 32);
		if (ftpm_p256_keygen(seed, plain.priv, pub_x, pub_y) != 0) {
			ftpm_zero(seed, sizeof(seed));
			ftpm_zero(&plain, sizeof(plain));
			return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);
		}
		ftpm_zero(seed, sizeof(seed));
		/* Never allow Locality-0 Create to forge restricted signing AKs */
		attrs &= ~TPMA_OBJ_RESTRICTED;
		attrs |= TPMA_OBJ_FIXED_TPM | TPMA_OBJ_FIXED_PARENT | TPMA_OBJ_SENSITIVE_ORIGIN;
		out_pub_len = (uint16_t)ftpm_encode_ecc_public(attrs, policy, 0,
							       pub_x, pub_y, out_pub);
	} else {
		uint8_t uniq[32];
		ftpm_drbg_bytes(st, uniq, 32);
		attrs &= ~(TPMA_OBJ_RESTRICTED | TPMA_OBJ_DECRYPT | TPMA_OBJ_SIGN);
		attrs |= TPMA_OBJ_FIXED_TPM | TPMA_OBJ_FIXED_PARENT;
		out_pub_len = (uint16_t)ftpm_encode_keyedhash_public(attrs, policy, uniq, out_pub);
	}
	ftpm_compute_name(out_pub, out_pub_len, child_name);

	/* Wrap private blob: nonce(16) || mac(32) || ciphertext(sizeof(plain)) */
	uint8_t wrap_key[32], nonce[16], mac[32];
	uint8_t ct[sizeof(plain)];
	ftpm_derive_child_wrap_key(st, parent, child_name, wrap_key);
	ftpm_drbg_bytes(st, nonce, 16);
	ftpm_memcpy(ct, &plain, sizeof(plain));
	ftpm_ctr_xor(wrap_key, nonce, ct, sizeof(ct));
	ftpm_aead_tag(wrap_key, nonce, out_pub, out_pub_len, ct, sizeof(ct), mac);
	ftpm_zero(wrap_key, sizeof(wrap_key));
	ftpm_zero(&plain, sizeof(plain));

	uint16_t priv_len = (uint16_t)(16U + 32U + sizeof(ct));
	uint32_t out = 10;
	uint32_t ps_pos = out; out += 4;
	uint32_t pstart = out;

	/* outPrivate */
	ftpm_put_be16(resp + out, priv_len); out += 2;
	ftpm_memcpy(resp + out, nonce, 16); out += 16;
	ftpm_memcpy(resp + out, mac, 32); out += 32;
	ftpm_memcpy(resp + out, ct, sizeof(ct)); out += (uint32_t)sizeof(ct);
	/* outPublic */
	ftpm_put_be16(resp + out, out_pub_len); out += 2;
	ftpm_memcpy(resp + out, out_pub, out_pub_len); out += out_pub_len;
	/* creationData, creationHash, creationTicket */
	ftpm_put_be16(resp + out, 0); out += 2;
	ftpm_put_be16(resp + out, 32); out += 2;
	ftpm_sha256_once(out_pub, out_pub_len, resp + out); out += 32;
	ftpm_put_be16(resp + out, TPM2_ST_CREATION); out += 2;
	ftpm_put_be32(resp + out, TPM2_RH_NULL); out += 4;
	ftpm_put_be16(resp + out, 0); out += 2;

	ftpm_put_be32(resp + ps_pos, out - pstart);
	ftpm_memset(resp + out, 0, 5); out += 5;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static int ftpm_tpm2_load(struct gl2_ftpm_state *st, uint16_t tag,
			  const uint8_t *cmd, uint32_t cmd_len,
			  uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t parent_h = ftpm_get_be32(cmd + pos);
	pos += 4;

	struct gl2_ftpm_obj *parent = ftpm_find_obj(st, parent_h);
	if (!parent)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos,
					parent->auth_value, parent->auth_len,
					parent->auth_policy,
					!!(parent->attrs & TPMA_OBJ_USER_WITH_AUTH));
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);

	if (pos + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint16_t priv_len = ftpm_get_be16(cmd + pos);
	pos += 2;
	if (priv_len != 16U + 32U + sizeof(struct gl2_ftpm_priv_plain) ||
	    pos + priv_len > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);
	const uint8_t *in_priv = cmd + pos;
	pos += priv_len;

	uint16_t type = 0, raw_len = 0;
	uint32_t attrs = 0;
	uint8_t policy[32];
	const uint8_t *raw_pub = NULL;
	if (ftpm_parse_in_public(cmd, cmd_len, &pos, &type, &attrs, policy, &raw_pub, &raw_len) != 0 ||
	    raw_len > GL2_FTPM_OBJ_PUB_MAX)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	uint8_t child_name[34], wrap_key[32], expected_mac[32];
	ftpm_compute_name(raw_pub, raw_len, child_name);
	ftpm_derive_child_wrap_key(st, parent, child_name, wrap_key);
	ftpm_aead_tag(wrap_key, in_priv, raw_pub, raw_len,
		      in_priv + 48, sizeof(struct gl2_ftpm_priv_plain), expected_mac);
	if (!ftpm_ct_eq(in_priv + 16, expected_mac, 32)) {
		ftpm_zero(wrap_key, sizeof(wrap_key));
		return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);
	}

	struct gl2_ftpm_priv_plain plain;
	ftpm_memcpy(&plain, in_priv + 48, sizeof(plain));
	ftpm_ctr_xor(wrap_key, in_priv, (uint8_t *)&plain, sizeof(plain));
	ftpm_zero(wrap_key, sizeof(wrap_key));

	if (plain.magic != GL2_PRIV_BLOB_MAGIC || plain.type != type ||
	    plain.auth_len > 32 || plain.secret_len > GL2_FTPM_OBJ_SECRET_MAX) {
		ftpm_zero(&plain, sizeof(plain));
		return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);
	}

	struct gl2_ftpm_obj *obj = ftpm_alloc_obj(st);
	if (!obj) {
		ftpm_zero(&plain, sizeof(plain));
		return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);
	}
	uint32_t handle = ftpm_next_transient_handle(st);
	if (!handle) {
		ftpm_zero(&plain, sizeof(plain));
		return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);
	}

	ftpm_memset(obj, 0, sizeof(*obj));
	obj->handle = handle;
	obj->parent_handle = parent_h;
	obj->type = type;
	obj->attrs = attrs;
	obj->pub_len = raw_len;
	obj->auth_len = plain.auth_len;
	obj->secret_len = plain.secret_len;
	ftpm_memcpy(obj->auth_policy, policy, 32);
	ftpm_memcpy(obj->auth_value, plain.auth_value, plain.auth_len);
	ftpm_memcpy(obj->priv, plain.priv, 32);
	ftpm_memcpy(obj->secret, plain.secret, plain.secret_len);
	ftpm_memcpy(obj->name, child_name, 34);
	ftpm_memcpy(obj->pub_blob, raw_pub, raw_len);
	if (type == TPM2_ALG_ECC && raw_len >= 68) {
		ftpm_memcpy(obj->pub_x, raw_pub + raw_len - 66, 32);
		ftpm_memcpy(obj->pub_y, raw_pub + raw_len - 32, 32);
	}
	ftpm_zero(&plain, sizeof(plain));

	uint32_t out = 10;
	ftpm_put_be32(resp + out, handle); out += 4;
	ftpm_put_be32(resp + out, 36); out += 4; /* parameterSize = 2 + 34 */
	ftpm_put_be16(resp + out, 34); out += 2;
	ftpm_memcpy(resp + out, obj->name, 34); out += 34;
	ftpm_memset(resp + out, 0, 5); out += 5;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static int ftpm_tpm2_sign(struct gl2_ftpm_state *st, uint16_t tag,
			  const uint8_t *cmd, uint32_t cmd_len,
			  uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t handle = ftpm_get_be32(cmd + pos);
	pos += 4;

	/* Hard invariant: GL2 AK 0x80000000 can NEVER sign arbitrary Locality-0 digests */
	if (handle == GL2_FTPM_AK_HANDLE)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, handle);
	if (!obj)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	if (obj->type != TPM2_ALG_ECC || !(obj->attrs & TPMA_OBJ_SIGN) ||
	    (obj->attrs & TPMA_OBJ_RESTRICTED))
		return ftpm_tpm2_err(resp, TPM2_RC_ATTRIBUTES);

	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos,
					obj->auth_value, obj->auth_len,
					obj->auth_policy,
					!!(obj->attrs & TPMA_OBJ_USER_WITH_AUTH));
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);

	if (pos + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint16_t dlen = ftpm_get_be16(cmd + pos);
	pos += 2;
	if (dlen != 32 || pos + 32 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	const uint8_t *digest = cmd + pos;

	uint8_t extra[32], sig_r[32], sig_s[32];
	ftpm_drbg_bytes(st, extra, 32);
	int rc = ftpm_p256_ecdsa_sign(obj->priv, digest, extra, sig_r, sig_s);
	ftpm_zero(extra, sizeof(extra));
	if (rc != 0)
		return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);

	uint32_t out = 10;
	uint32_t ps_pos = out; out += 4;
	uint32_t pstart = out;
	/* TPMT_SIGNATURE: ECDSA + SHA256 + R(32) + S(32) */
	ftpm_put_be16(resp + out, TPM2_ALG_ECDSA); out += 2;
	ftpm_put_be16(resp + out, TPM2_ALG_SHA256); out += 2;
	ftpm_put_be16(resp + out, 32); out += 2;
	ftpm_memcpy(resp + out, sig_r, 32); out += 32;
	ftpm_put_be16(resp + out, 32); out += 2;
	ftpm_memcpy(resp + out, sig_s, 32); out += 32;
	ftpm_put_be32(resp + ps_pos, out - pstart);
	ftpm_memset(resp + out, 0, 5); out += 5;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static int ftpm_tpm2_unseal(struct gl2_ftpm_state *st, uint16_t tag,
			    const uint8_t *cmd, uint32_t cmd_len,
			    uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t handle = ftpm_get_be32(cmd + pos);
	pos += 4;

	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, handle);
	if (!obj)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	if (obj->type != TPM2_ALG_KEYEDHASH)
		return ftpm_tpm2_err(resp, TPM2_RC_TYPE);

	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos,
					obj->auth_value, obj->auth_len,
					obj->auth_policy,
					!!(obj->attrs & TPMA_OBJ_USER_WITH_AUTH));
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);

	uint32_t out = 10;
	ftpm_put_be32(resp + out, (uint32_t)(2U + obj->secret_len)); out += 4;
	ftpm_put_be16(resp + out, obj->secret_len); out += 2;
	ftpm_memcpy(resp + out, obj->secret, obj->secret_len); out += obj->secret_len;
	ftpm_memset(resp + out, 0, 5); out += 5;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static int ftpm_tpm2_evict_control(struct gl2_ftpm_state *st, uint16_t tag,
				   const uint8_t *cmd, uint32_t cmd_len,
				   uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 8 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t auth_h = ftpm_get_be32(cmd + pos); pos += 4;
	uint32_t obj_h = ftpm_get_be32(cmd + pos); pos += 4;

	if (auth_h != TPM2_RH_OWNER && auth_h != TPM2_RH_PLATFORM)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	if (obj_h == GL2_FTPM_AK_HANDLE)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos, NULL, 0, NULL, 1);
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);
	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t pers_h = ftpm_get_be32(cmd + pos);

	if ((pers_h & 0xFF000000U) != 0x81000000U)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, obj_h);
	if (!obj)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	if ((obj_h & 0xFF000000U) == 0x81000000U) {
		/* Evict existing persistent object */
		ftpm_zero(obj, sizeof(*obj));
	} else {
		/* Persist transient object at pers_h */
		if (ftpm_find_obj(st, pers_h))
			return ftpm_tpm2_err(resp, TPM2_RC_NV_DEFINED);
		struct gl2_ftpm_obj *dst = ftpm_alloc_obj(st);
		if (!dst)
			return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);
		ftpm_memcpy(dst, obj, sizeof(*dst));
		dst->handle = pers_h;
	}
	st->nvram_gen++;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, 19);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	ftpm_put_be32(resp + 10, 0);
	ftpm_memset(resp + 14, 0, 5);
	return 19;
}

static int ftpm_tpm2_start_auth_session(struct gl2_ftpm_state *st,
					const uint8_t *cmd, uint32_t cmd_len,
					uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 10 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	pos += 8; /* tpmKey, bind */
	uint16_t nc_len = ftpm_get_be16(cmd + pos); pos += 2;
	if (pos + nc_len + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	pos += nc_len;
	uint16_t salt_len = ftpm_get_be16(cmd + pos); pos += 2;
	if (pos + salt_len + 5 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	pos += salt_len;
	uint8_t stype = cmd[pos++];
	if (stype != TPM2_SE_POLICY && stype != TPM2_SE_TRIAL)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	uint16_t sym = ftpm_get_be16(cmd + pos); pos += 2;
	if (sym != TPM2_ALG_NULL) {
		if (pos + 4 > cmd_len)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		pos += 4;
	}
	if (pos + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint16_t ahash = ftpm_get_be16(cmd + pos);
	if (ahash != TPM2_ALG_SHA256)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	struct gl2_ftpm_session *sess = NULL;
	uint32_t idx = 0;
	for (uint32_t i = 0; i < GL2_FTPM_MAX_SESSIONS; i++) {
		if (!st->sessions[i].active) {
			sess = &st->sessions[i];
			idx = i;
			break;
		}
	}
	if (!sess)
		return ftpm_tpm2_err(resp, TPM2_RC_SESSION_MEMORY);

	ftpm_memset(sess, 0, sizeof(*sess));
	sess->active = 1;
	sess->type = stype;
	sess->handle = 0x03000000U + idx;
	ftpm_drbg_bytes(st, sess->nonce_tpm, 32);

	uint32_t out = 10;
	ftpm_put_be32(resp + out, sess->handle); out += 4;
	ftpm_put_be16(resp + out, 32); out += 2;
	ftpm_memcpy(resp + out, sess->nonce_tpm, 32); out += 32;

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static int ftpm_tpm2_policy_pcr(struct gl2_ftpm_state *st,
				const uint8_t *cmd, uint32_t cmd_len,
				uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 6 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t sh = ftpm_get_be32(cmd + pos); pos += 4;
	struct gl2_ftpm_session *sess = ftpm_find_session(st, sh);
	if (!sess)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint16_t exp_dlen = ftpm_get_be16(cmd + pos); pos += 2;
	if ((exp_dlen != 0 && exp_dlen != 32) || pos + exp_dlen + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	const uint8_t *exp_digest = (exp_dlen == 32) ? (cmd + pos) : NULL;
	pos += exp_dlen;

	uint32_t sel_start = pos;
	uint32_t cnt = ftpm_get_be32(cmd + pos); pos += 4;
	if (cnt == 0 || cnt > 4)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	uint8_t pcr_mask[3] = { 0, 0, 0 };
	for (uint32_t i = 0; i < cnt; i++) {
		if (pos + 3 > cmd_len)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		uint16_t alg = ftpm_get_be16(cmd + pos);
		uint8_t sz = cmd[pos + 2];
		pos += 3;
		if (pos + sz > cmd_len)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		if (alg == TPM2_ALG_SHA256) {
			for (uint8_t b = 0; b < sz && b < 3; b++)
				pcr_mask[b] |= cmd[pos + b];
		}
		pos += sz;
	}
	uint32_t sel_len = pos - sel_start;

	/* Compute live SHA-256 over selected PCRs in ascending index order */
	struct ftpm_sha256_ctx ctx;
	uint8_t live_pcr_digest[32];
	ftpm_sha256_init(&ctx);
	for (uint32_t p = 0; p < GL2_FTPM_PCR_COUNT; p++) {
		if (pcr_mask[p >> 3] & (1U << (p & 7)))
			ftpm_sha256_update(&ctx, st->pcrs[p], 32);
	}
	ftpm_sha256_final(&ctx, live_pcr_digest);

	const uint8_t *used_digest = live_pcr_digest;
	if (exp_digest) {
		if (sess->type == TPM2_SE_TRIAL)
			used_digest = exp_digest;
		else if (!ftpm_ct_eq(exp_digest, live_pcr_digest, 32))
			return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	}

	/* TCG Part 3 PolicyPCR: digest = SHA256(oldDigest || CC_PolicyPCR || TPML_PCR_SELECTION || pcrDigest) */
	uint8_t cc_be[4];
	ftpm_put_be32(cc_be, TPM2_CC_POLICY_PCR);
	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, sess->digest, 32);
	ftpm_sha256_update(&ctx, cc_be, 4);
	ftpm_sha256_update(&ctx, cmd + sel_start, sel_len);
	ftpm_sha256_update(&ctx, used_digest, 32);
	ftpm_sha256_final(&ctx, sess->digest);

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, 10);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return 10;
}

static int ftpm_tpm2_policy_get_digest(struct gl2_ftpm_state *st,
				       const uint8_t *cmd, uint32_t cmd_len,
				       uint8_t *resp)
{
	if (cmd_len < 14)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t sh = ftpm_get_be32(cmd + 10);
	struct gl2_ftpm_session *sess = ftpm_find_session(st, sh);
	if (!sess)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint32_t out = 10;
	ftpm_put_be16(resp + out, 32); out += 2;
	ftpm_memcpy(resp + out, sess->digest, 32); out += 32;

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static int ftpm_tpm2_nv_define(struct gl2_ftpm_state *st, uint16_t tag,
			       const uint8_t *cmd, uint32_t cmd_len,
			       uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t auth_h = ftpm_get_be32(cmd + pos); pos += 4;
	if (auth_h != TPM2_RH_OWNER && auth_h != TPM2_RH_PLATFORM)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos, NULL, 0, NULL, 1);
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);

	if (pos + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint16_t alen = ftpm_get_be16(cmd + pos); pos += 2;
	if (alen > 32 || pos + alen + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	const uint8_t *nv_auth = cmd + pos; pos += alen;

	uint16_t psz = ftpm_get_be16(cmd + pos); pos += 2;
	if (psz < 14 || pos + psz > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	const uint8_t *pub = cmd + pos;
	uint32_t nv_idx = ftpm_get_be32(pub + 0);
	uint16_t nalg = ftpm_get_be16(pub + 4);
	uint32_t nv_attrs = ftpm_get_be32(pub + 6);
	uint16_t pol_len = ftpm_get_be16(pub + 10);
	if ((nv_idx & 0xFF000000U) != 0x01000000U || nalg != TPM2_ALG_SHA256)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	if ((pol_len != 0 && pol_len != 32) || 12U + pol_len + 2U > psz)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	uint16_t dsz = ftpm_get_be16(pub + 12 + pol_len);
	if (dsz == 0 || dsz > GL2_FTPM_NV_MAX_DATA)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	if (ftpm_find_nv(st, nv_idx))
		return ftpm_tpm2_err(resp, TPM2_RC_NV_DEFINED);

	struct gl2_ftpm_nv *nv = NULL;
	for (uint32_t i = 0; i < GL2_FTPM_MAX_NV; i++) {
		if (st->nv[i].handle == 0) {
			nv = &st->nv[i];
			break;
		}
	}
	if (!nv)
		return ftpm_tpm2_err(resp, TPM2_RC_NV_SPACE);

	ftpm_memset(nv, 0, sizeof(*nv));
	nv->handle = nv_idx;
	nv->attrs = nv_attrs;
	nv->data_size = dsz;
	nv->auth_len = alen;
	if (alen)
		ftpm_memcpy(nv->auth_value, nv_auth, alen);
	if (pol_len == 32)
		ftpm_memcpy(nv->auth_policy, pub + 12, 32);
	st->nvram_gen++;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, 19);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	ftpm_put_be32(resp + 10, 0);
	ftpm_memset(resp + 14, 0, 5);
	return 19;
}

static int ftpm_tpm2_nv_write(struct gl2_ftpm_state *st, uint16_t tag,
			      const uint8_t *cmd, uint32_t cmd_len,
			      uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 8 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	pos += 4; /* authHandle */
	uint32_t nv_idx = ftpm_get_be32(cmd + pos); pos += 4;
	struct gl2_ftpm_nv *nv = ftpm_find_nv(st, nv_idx);
	if (!nv)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos,
					nv->auth_value, nv->auth_len,
					nv->auth_policy, 1);
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);

	if (pos + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint16_t dlen = ftpm_get_be16(cmd + pos); pos += 2;
	if (pos + dlen + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	const uint8_t *data = cmd + pos; pos += dlen;
	uint16_t off = ftpm_get_be16(cmd + pos);

	if ((uint32_t)off + (uint32_t)dlen > nv->data_size)
		return ftpm_tpm2_err(resp, TPM2_RC_NV_RANGE);
	ftpm_memcpy(nv->data + off, data, dlen);
	nv->written = 1;
	nv->attrs |= (1U << 29); /* TPMA_NV_WRITTEN */
	st->nvram_gen++;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, 19);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	ftpm_put_be32(resp + 10, 0);
	ftpm_memset(resp + 14, 0, 5);
	return 19;
}

static int ftpm_tpm2_nv_read(struct gl2_ftpm_state *st, uint16_t tag,
			     const uint8_t *cmd, uint32_t cmd_len,
			     uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 8 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	pos += 4; /* authHandle */
	uint32_t nv_idx = ftpm_get_be32(cmd + pos); pos += 4;
	struct gl2_ftpm_nv *nv = ftpm_find_nv(st, nv_idx);
	if (!nv)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	if (!nv->written)
		return ftpm_tpm2_err(resp, TPM2_RC_NV_UNINITIALIZED);

	/* Policy-only NV read enforced if auth_policy is set and TPMA_NV_AUTHREAD(18) is clear */
	int allow_pw = !!(nv->attrs & ((1U << 18) | (1U << 17))) ||
		       ftpm_is_all_zero(nv->auth_policy, 32);
	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos,
					nv->auth_value, nv->auth_len,
					nv->auth_policy, allow_pw);
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);

	if (pos + 4 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint16_t sz = ftpm_get_be16(cmd + pos); pos += 2;
	uint16_t off = ftpm_get_be16(cmd + pos);
	if ((uint32_t)off + (uint32_t)sz > nv->data_size)
		return ftpm_tpm2_err(resp, TPM2_RC_NV_RANGE);

	uint32_t out = 10;
	ftpm_put_be32(resp + out, (uint32_t)(2U + sz)); out += 4;
	ftpm_put_be16(resp + out, sz); out += 2;
	ftpm_memcpy(resp + out, nv->data + off, sz); out += sz;
	ftpm_memset(resp + out, 0, 5); out += 5;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static int ftpm_tpm2_nv_read_public(struct gl2_ftpm_state *st,
				    const uint8_t *cmd, uint32_t cmd_len,
				    uint8_t *resp)
{
	if (cmd_len < 14)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t nv_idx = ftpm_get_be32(cmd + 10);
	struct gl2_ftpm_nv *nv = ftpm_find_nv(st, nv_idx);
	if (!nv)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint8_t pub[64];
	uint16_t plen = 0;
	int has_pol = !ftpm_is_all_zero(nv->auth_policy, 32);
	ftpm_put_be32(pub + plen, nv->handle); plen += 4;
	ftpm_put_be16(pub + plen, TPM2_ALG_SHA256); plen += 2;
	ftpm_put_be32(pub + plen, nv->attrs); plen += 4;
	if (has_pol) {
		ftpm_put_be16(pub + plen, 32); plen += 2;
		ftpm_memcpy(pub + plen, nv->auth_policy, 32); plen += 32;
	} else {
		ftpm_put_be16(pub + plen, 0); plen += 2;
	}
	ftpm_put_be16(pub + plen, nv->data_size); plen += 2;

	uint8_t nv_name[34];
	ftpm_compute_name(pub, plen, nv_name);

	uint32_t out = 10;
	ftpm_put_be16(resp + out, plen); out += 2;
	ftpm_memcpy(resp + out, pub, plen); out += plen;
	ftpm_put_be16(resp + out, 34); out += 2;
	ftpm_memcpy(resp + out, nv_name, 34); out += 34;

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static int ftpm_tpm2_nv_undefine(struct gl2_ftpm_state *st, uint16_t tag,
				 const uint8_t *cmd, uint32_t cmd_len,
				 uint8_t *resp)
{
	uint32_t pos = 10;

	if (pos + 8 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t auth_h = ftpm_get_be32(cmd + pos); pos += 4;
	uint32_t nv_idx = ftpm_get_be32(cmd + pos); pos += 4;
	if (auth_h != TPM2_RH_OWNER && auth_h != TPM2_RH_PLATFORM)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	struct gl2_ftpm_nv *nv = ftpm_find_nv(st, nv_idx);
	if (!nv)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint32_t arc = ftpm_verify_auth(st, tag, cmd, cmd_len, &pos, NULL, 0, NULL, 1);
	if (arc != TPM2_RC_SUCCESS)
		return ftpm_tpm2_err(resp, arc);

	ftpm_zero(nv, sizeof(*nv));
	st->nvram_gen++;

	ftpm_put_be16(resp + 0, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, 19);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	ftpm_put_be32(resp + 10, 0);
	ftpm_memset(resp + 14, 0, 5);
	return 19;
}

/*
 * TPM2_ContextSave (0x0162) & TPM2_ContextLoad (0x0161):
 * Required by Linux /dev/tpmrm0 (tpm2-space.c) to virtualize transient
 * objects and policy sessions across userspace clients. Context blobs are
 * AEAD-protected under a boot-ephemeral key derived from st->sk inside GL2.
 */
#define GL2_CTX_MAGIC_OBJ		0x4732434FU /* "G2CO" */
#define GL2_CTX_MAGIC_SESS		0x47324353U /* "G2CS" */

static void ftpm_derive_ctx_key(const struct gl2_ftpm_state *st, uint8_t key_out[32])
{
	ftpm_hmac_sha256(st->sk, (const uint8_t *)"GL2-TPM2-CTX-V1", 15, key_out);
}

static int ftpm_tpm2_context_save(struct gl2_ftpm_state *st,
				  const uint8_t *cmd, uint32_t cmd_len,
				  uint8_t *resp)
{
	if (cmd_len < 14)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
	uint32_t handle = ftpm_get_be32(cmd + 10);

	/* Protect GL2-resident AK from ContextSave/eviction */
	if (handle == GL2_FTPM_AK_HANDLE)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint32_t saved_h = 0, hierarchy = TPM2_RH_NULL;
	uint8_t plain[4 + sizeof(struct gl2_ftpm_obj)];
	uint32_t plain_len = 0;

	if ((handle & 0xFF000000U) == 0x80000000U) {
		struct gl2_ftpm_obj *obj = ftpm_find_obj(st, handle);
		if (!obj)
			return ftpm_tpm2_err(resp, TPM2_RC_REFERENCE_H0);
		saved_h = 0x80000000U;
		hierarchy = obj->parent_handle ? obj->parent_handle : TPM2_RH_OWNER;
		ftpm_put_be32(plain, GL2_CTX_MAGIC_OBJ);
		ftpm_memcpy(plain + 4, obj, sizeof(*obj));
		plain_len = (uint32_t)(4U + sizeof(*obj));
	} else if ((handle & 0xFF000000U) == 0x03000000U ||
		   (handle & 0xFF000000U) == 0x02000000U) {
		struct gl2_ftpm_session *sess = ftpm_find_session(st, handle);
		if (!sess)
			return ftpm_tpm2_err(resp, TPM2_RC_REFERENCE_H0);
		saved_h = sess->handle;
		hierarchy = TPM2_RH_NULL;
		ftpm_put_be32(plain, GL2_CTX_MAGIC_SESS);
		ftpm_memcpy(plain + 4, sess, sizeof(*sess));
		plain_len = (uint32_t)(4U + sizeof(*sess));
	} else {
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	}

	uint8_t ctx_key[32], nonce[16], mac[32];
	uint64_t seq = ++st->drbg_counter;
	uint8_t hdr18[18];
	uint16_t blob_sz = (uint16_t)(16U + 32U + plain_len);

	ftpm_put_be64(hdr18 + 0, seq);
	ftpm_put_be32(hdr18 + 8, saved_h);
	ftpm_put_be32(hdr18 + 12, hierarchy);
	ftpm_put_be16(hdr18 + 16, blob_sz);

	ftpm_derive_ctx_key(st, ctx_key);
	ftpm_drbg_bytes(st, nonce, 16);
	ftpm_ctr_xor(ctx_key, nonce, plain, plain_len);
	ftpm_aead_tag(ctx_key, nonce, hdr18, sizeof(hdr18), plain, plain_len, mac);
	ftpm_zero(ctx_key, sizeof(ctx_key));

	uint32_t out = 10;
	ftpm_memcpy(resp + out, hdr18, sizeof(hdr18)); out += 18;
	ftpm_memcpy(resp + out, nonce, 16); out += 16;
	ftpm_memcpy(resp + out, mac, 32); out += 32;
	ftpm_memcpy(resp + out, plain, plain_len); out += plain_len;
	ftpm_zero(plain, plain_len);

	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

static int ftpm_tpm2_context_load(struct gl2_ftpm_state *st,
				  const uint8_t *cmd, uint32_t cmd_len,
				  uint8_t *resp)
{
	if (cmd_len < 10U + 18U + 48U)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	const uint8_t *hdr18 = cmd + 10;
	uint32_t saved_h = ftpm_get_be32(hdr18 + 8);
	uint16_t blob_sz = ftpm_get_be16(hdr18 + 16);
	if (blob_sz < 48U + 4U || 10U + 18U + (uint32_t)blob_sz > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);

	uint32_t plain_len = (uint32_t)blob_sz - 48U;
	if (plain_len > 4U + sizeof(struct gl2_ftpm_obj))
		return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);

	const uint8_t *nonce = hdr18 + 18;
	const uint8_t *mac = nonce + 16;
	const uint8_t *ct = mac + 32;

	uint8_t ctx_key[32], exp_mac[32];
	ftpm_derive_ctx_key(st, ctx_key);
	ftpm_aead_tag(ctx_key, nonce, hdr18, 18, ct, plain_len, exp_mac);
	if (!ftpm_ct_eq(mac, exp_mac, 32)) {
		ftpm_zero(ctx_key, sizeof(ctx_key));
		return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);
	}

	uint8_t plain[4 + sizeof(struct gl2_ftpm_obj)];
	ftpm_memcpy(plain, ct, plain_len);
	ftpm_ctr_xor(ctx_key, nonce, plain, plain_len);
	ftpm_zero(ctx_key, sizeof(ctx_key));

	uint32_t magic = ftpm_get_be32(plain);
	uint32_t loaded_h = 0;

	if (magic == GL2_CTX_MAGIC_OBJ && saved_h == 0x80000000U &&
	    plain_len == 4U + sizeof(struct gl2_ftpm_obj)) {
		struct gl2_ftpm_obj *dst = ftpm_alloc_obj(st);
		if (!dst) {
			ftpm_zero(plain, plain_len);
			return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);
		}
		loaded_h = ftpm_next_transient_handle(st);
		if (!loaded_h) {
			ftpm_zero(plain, plain_len);
			return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);
		}
		ftpm_memcpy(dst, plain + 4, sizeof(*dst));
		dst->handle = loaded_h;
	} else if (magic == GL2_CTX_MAGIC_SESS &&
		   (saved_h & 0xFF000000U) == 0x03000000U &&
		   plain_len == 4U + sizeof(struct gl2_ftpm_session)) {
		uint32_t idx = saved_h & 0xFFU;
		if (idx >= GL2_FTPM_MAX_SESSIONS) {
			ftpm_zero(plain, plain_len);
			return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);
		}
		ftpm_memcpy(&st->sessions[idx], plain + 4, sizeof(struct gl2_ftpm_session));
		st->sessions[idx].active = 1;
		st->sessions[idx].handle = saved_h;
		loaded_h = saved_h;
	} else {
		ftpm_zero(plain, plain_len);
		return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);
	}
	ftpm_zero(plain, plain_len);

	uint32_t out = 10;
	ftpm_put_be32(resp + out, loaded_h); out += 4;
	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, out);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)out;
}

/*
 * GL2_FTPM_OP_EXPORT_NVRAM (op 7):
 *   cmd_buf[0..32] = 32-byte wrap key (derived/unsealed via Apple SEP sealedHashesBound=0x100)
 *   Outputs AEAD-protected snapshot of all persistent 0x81xxxxxx objects + NV indices.
 */
struct gl2_nvram_hdr {
	uint32_t magic;		/* GL2_FTPM_NVRAM_MAGIC */
	uint32_t version;	/* 1 */
	uint32_t num_objs;
	uint32_t num_nv;
	uint32_t plain_len;
	uint32_t reserved;
	uint8_t nonce[16];
	uint8_t mac[32];
};

static int64_t ftpm_op_export_nvram(struct gl2_ftpm_state *st,
				    struct gl2_ftpm_mailbox *mbox)
{
	uint8_t wrap_key[32];
	uint8_t *out = st->scratch_resp;
	struct gl2_nvram_hdr hdr;
	uint32_t p = (uint32_t)sizeof(hdr);
	uint32_t n_obj = 0, n_nv = 0;

	ftpm_memcpy(wrap_key, mbox->cmd_buf, 32);
	if (ftpm_is_all_zero(wrap_key, 32))
		return -22;

	/* Serialize all persistent 0x81xxxxxx objects */
	for (uint32_t i = 0; i < GL2_FTPM_MAX_OBJECTS; i++) {
		if ((st->objects[i].handle & 0xFF000000U) != 0x81000000U)
			continue;
		if (p + sizeof(struct gl2_ftpm_obj) > GL2_FTPM_MAX_TPM_BUF) {
			ftpm_zero(wrap_key, sizeof(wrap_key));
			return -28; /* -ENOSPC */
		}
		ftpm_memcpy(out + p, &st->objects[i], sizeof(struct gl2_ftpm_obj));
		p += (uint32_t)sizeof(struct gl2_ftpm_obj);
		n_obj++;
	}

	/* Serialize all defined NV indices (compact: header + exact data_size bytes) */
	for (uint32_t i = 0; i < GL2_FTPM_MAX_NV; i++) {
		if (!st->nv[i].handle)
			continue;
		size_t nv_hdr_sz = offsetof(struct gl2_ftpm_nv, data);
		size_t rec_sz = nv_hdr_sz + st->nv[i].data_size;
		if (p + rec_sz > GL2_FTPM_MAX_TPM_BUF) {
			ftpm_zero(wrap_key, sizeof(wrap_key));
			return -28;
		}
		ftpm_memcpy(out + p, &st->nv[i], rec_sz);
		p += (uint32_t)rec_sz;
		n_nv++;
	}

	uint32_t plain_len = p - (uint32_t)sizeof(hdr);
	ftpm_memset(&hdr, 0, sizeof(hdr));
	hdr.magic = GL2_FTPM_NVRAM_MAGIC;
	hdr.version = 1U;
	hdr.num_objs = n_obj;
	hdr.num_nv = n_nv;
	hdr.plain_len = plain_len;
	ftpm_drbg_bytes(st, hdr.nonce, 16);

	if (plain_len)
		ftpm_ctr_xor(wrap_key, hdr.nonce, out + sizeof(hdr), plain_len);
	ftpm_aead_tag(wrap_key, hdr.nonce, (const uint8_t *)&hdr,
		      offsetof(struct gl2_nvram_hdr, nonce),
		      out + sizeof(hdr), plain_len, hdr.mac);
	ftpm_memcpy(out, &hdr, sizeof(hdr));
	ftpm_memcpy(mbox->resp_buf, out, p);
	mbox->resp_len = p;

	ftpm_zero(wrap_key, sizeof(wrap_key));
	ftpm_zero(out, p);
	return (int64_t)p;
}

static int64_t ftpm_op_import_nvram(struct gl2_ftpm_state *st,
				    struct gl2_ftpm_mailbox *mbox,
				    uint64_t blob_len)
{
	if (blob_len < sizeof(struct gl2_nvram_hdr) ||
	    32ULL + blob_len > GL2_FTPM_MAX_TPM_BUF)
		return -22;

	uint8_t wrap_key[32];
	uint8_t *buf = st->scratch_cmd;
	ftpm_memcpy(wrap_key, mbox->cmd_buf, 32);
	if (ftpm_is_all_zero(wrap_key, 32))
		return -22;
	ftpm_memcpy(buf, mbox->cmd_buf + 32, (size_t)blob_len);

	struct gl2_nvram_hdr hdr;
	ftpm_memcpy(&hdr, buf, sizeof(hdr));
	if (hdr.magic != GL2_FTPM_NVRAM_MAGIC || hdr.version != 1U ||
	    sizeof(hdr) + hdr.plain_len != blob_len ||
	    hdr.num_objs > GL2_FTPM_MAX_OBJECTS || hdr.num_nv > GL2_FTPM_MAX_NV) {
		ftpm_zero(wrap_key, sizeof(wrap_key));
		ftpm_zero(buf, (size_t)blob_len);
		return -22;
	}

	uint8_t exp_mac[32];
	ftpm_aead_tag(wrap_key, hdr.nonce, (const uint8_t *)&hdr,
		      offsetof(struct gl2_nvram_hdr, nonce),
		      buf + sizeof(hdr), hdr.plain_len, exp_mac);
	if (!ftpm_ct_eq(hdr.mac, exp_mac, 32)) {
		ftpm_zero(wrap_key, sizeof(wrap_key));
		ftpm_zero(buf, (size_t)blob_len);
		return -1; /* -EPERM: tampered or wrong SEP-sealed wrap key */
	}

	if (hdr.plain_len)
		ftpm_ctr_xor(wrap_key, hdr.nonce, buf + sizeof(hdr), hdr.plain_len);
	ftpm_zero(wrap_key, sizeof(wrap_key));

	/* Validate serialized layout before mutating STATE */
	uint32_t off = (uint32_t)sizeof(hdr);
	if ((uint64_t)hdr.num_objs * sizeof(struct gl2_ftpm_obj) > hdr.plain_len) {
		ftpm_zero(buf, (size_t)blob_len);
		return -22;
	}
	uint32_t nv_off = off + hdr.num_objs * (uint32_t)sizeof(struct gl2_ftpm_obj);
	uint32_t scan = nv_off;
	for (uint32_t i = 0; i < hdr.num_nv; i++) {
		size_t nh = offsetof(struct gl2_ftpm_nv, data);
		if (scan + nh > blob_len) {
			ftpm_zero(buf, (size_t)blob_len);
			return -22;
		}
		struct gl2_ftpm_nv tmp_nv;
		ftpm_memcpy(&tmp_nv, buf + scan, nh);
		if (tmp_nv.data_size == 0 || tmp_nv.data_size > GL2_FTPM_NV_MAX_DATA ||
		    scan + nh + tmp_nv.data_size > blob_len) {
			ftpm_zero(buf, (size_t)blob_len);
			return -22;
		}
		scan += (uint32_t)(nh + tmp_nv.data_size);
	}
	if (scan != blob_len) {
		ftpm_zero(buf, (size_t)blob_len);
		return -22;
	}

	/* Atomically restore persistent objects and NV indices */
	for (uint32_t i = 0; i < GL2_FTPM_MAX_OBJECTS; i++) {
		if ((st->objects[i].handle & 0xFF000000U) == 0x81000000U)
			ftpm_zero(&st->objects[i], sizeof(st->objects[i]));
	}
	ftpm_zero(st->nv, sizeof(st->nv));

	for (uint32_t i = 0; i < hdr.num_objs; i++) {
		struct gl2_ftpm_obj *dst = ftpm_alloc_obj(st);
		if (!dst)
			break;
		ftpm_memcpy(dst, buf + off + i * sizeof(struct gl2_ftpm_obj),
			    sizeof(struct gl2_ftpm_obj));
	}
	scan = nv_off;
	for (uint32_t i = 0; i < hdr.num_nv; i++) {
		size_t nh = offsetof(struct gl2_ftpm_nv, data);
		ftpm_memcpy(&st->nv[i], buf + scan, nh);
		ftpm_memcpy(st->nv[i].data, buf + scan + nh, st->nv[i].data_size);
		scan += (uint32_t)(nh + st->nv[i].data_size);
	}
	st->nvram_gen++;
	ftpm_zero(buf, (size_t)blob_len);
	return (int64_t)(hdr.num_objs + hdr.num_nv);
}

#endif /* __GL2_FTPM_SSO_H__ */
