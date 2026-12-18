/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_SSO_H__
#define __GL2_FTPM_SSO_H__
#define TPM2_CC_CREATE_PRIMARY		0x00000131U
#define TPM2_CC_CREATE			0x00000153U
#define TPM2_CC_LOAD			0x00000157U
#define TPM2_CC_SIGN			0x0000015DU
#define TPM2_CC_UNSEAL			0x0000015EU
#define TPM2_CC_CONTEXT_LOAD		0x00000161U
#define TPM2_CC_CONTEXT_SAVE		0x00000162U
#define TPM2_CC_START_AUTH_SESSION	0x00000176U
#define TPM2_CC_POLICY_PCR		0x0000017FU
#define TPM2_CC_POLICY_GET_DIGEST	0x00000189U

/* The AK and all durable handle ranges are outside the object pool. */
#define TPM2_ALG_AES			0x0006U
#define TPM2_ALG_KEYEDHASH		0x0008U
#define TPM2_ALG_CFB			0x0043U

#define TPM2_RH_OWNER			0x40000001U
#define TPM2_RH_NULL			0x40000007U
#define TPM2_RS_PW			0x40000009U
#define TPM2_ST_CREATION		0x8021U

#define TPM2_RC_INTEGRITY		0x0000009FU
#define TPM2_RC_SIZE			0x00000095U
#define TPM2_RC_ATTRIBUTES		0x00000082U
#define TPM2_RC_AUTH_FAIL		0x0000098EU
#define TPM2_RC_POLICY_FAIL		0x0000099DU
#define TPM2_RC_OBJECT_MEMORY		0x00000902U
#define TPM2_RC_SESSION_MEMORY		0x00000903U
#define TPM2_RC_REFERENCE_H0		0x00000910U
#define TPMA_OBJ_FIXED_TPM		(1U << 1)
#define TPMA_OBJ_FIXED_PARENT		(1U << 4)
#define TPMA_OBJ_SENSITIVE_ORIGIN	(1U << 5)
#define TPMA_OBJ_USER_WITH_AUTH		(1U << 6)
#define TPMA_OBJ_RESTRICTED		(1U << 16)
#define TPMA_OBJ_DECRYPT		(1U << 17)
#define TPMA_OBJ_SIGN			(1U << 18)

#define TPM2_SE_POLICY			0x01U
#define TPM2_SE_TRIAL			0x03U
#define TPM2_RC_PCR_CHANGED		0x128U
#define TPM2_POLICY_BASE		0x03000000U
/* GetCapability reports saved sessions under the HMAC handle type. */
#define TPM2_SAVED_BASE		0x02000000U
#define TPM2_OBJECT_BASE		(GL2_FTPM_AK_HANDLE + 1U)
#define TPMA_OBJ_NO_DA			(1U << 10)
#define FTPM_FIXED			(TPMA_OBJ_FIXED_TPM | TPMA_OBJ_FIXED_PARENT)
#define FTPM_ECC_ATTRS			(FTPM_FIXED | TPMA_OBJ_SENSITIVE_ORIGIN | TPMA_OBJ_USER_WITH_AUTH)
#define FTPM_PRIMARY			(FTPM_ECC_ATTRS | TPMA_OBJ_RESTRICTED | TPMA_OBJ_DECRYPT)
#define FTPM_SIGNING			(FTPM_ECC_ATTRS | TPMA_OBJ_SIGN)

static void ftpm_xor_stream(const uint8_t enc_key[32], const uint8_t *in,
			    uint8_t *out, uint32_t len);

static struct gl2_ftpm_obj *ftpm_find_obj(struct gl2_ftpm_state *st, uint32_t h)
{
	uint32_t i = h - TPM2_OBJECT_BASE;

	return i < GL2_FTPM_MAX_OBJECTS && st->objects[i].pub_len ? &st->objects[i] : NULL;
}

static struct gl2_ftpm_session *ftpm_find_session(struct gl2_ftpm_state *st, uint32_t h)
{
	uint32_t i = h - TPM2_POLICY_BASE;

	return i < GL2_FTPM_MAX_SESSIONS && st->sessions[i].type ? &st->sessions[i] : NULL;
}

static int ftpm_reply(uint8_t *resp, uint32_t end, uint32_t parameters, uint8_t attrs)
{
	if (parameters) {
		ftpm_put_be32(resp + parameters - 4, end - parameters);
		ftpm_memset(resp + end, 0, 5);
		resp[end + 2] = attrs;
		end += 5;
	}
	ftpm_put_be16(resp, parameters ? TPM2_ST_SESSIONS : TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, end);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)end;
}

/* All inputs below refer to the single locked, private snapshot. */
struct ftpm_reader {
	const uint8_t *p;
	uint32_t left;
};

static const uint8_t *ftpm_take_2b(struct ftpm_reader *r, uint16_t *size)
{
	if (r->left < 2)
		return NULL;
	uint16_t n = ftpm_get_be16(r->p);
	if (n > r->left - 2)
		return NULL;
	const uint8_t *data = r->p + 2;

	r->p += 2 + n;
	r->left -= 2 + n;
	*size = n;
	return data;
}

/* Exactly one empty password for the owner, primary or unrestricted signer. */
static int ftpm_empty_pw(struct ftpm_reader *r)
{
	if (r->left < 13 || ftpm_get_be32(r->p) != 9 ||
	    ftpm_get_be32(r->p + 4) != TPM2_RS_PW || ftpm_get_be16(r->p + 8) ||
	    r->p[10] > 1 || ftpm_get_be16(r->p + 11))
		return 0;
	r->p += 13;
	r->left -= 13;
	return 1;
}

static void ftpm_compute_name(const uint8_t *pub, size_t pub_len, uint8_t name_out[34])
{
	name_out[0] = 0x00;
	name_out[1] = 0x0b; /* TPM2_ALG_SHA256 */
	ftpm_sha256_once(pub, pub_len, name_out + 2);
}

/* Only these complete, fixed-size public templates can be reconstructed. */
static const uint8_t ftpm_storage_params[] = {
	0, TPM2_ALG_AES, 0, 128, 0, TPM2_ALG_CFB, 0, TPM2_ALG_NULL,
	0, TPM2_ECC_NIST_P256, 0, TPM2_ALG_NULL,
};

static const uint8_t ftpm_sign_params[] = {
	0, TPM2_ALG_NULL, 0, TPM2_ALG_ECDSA, 0, TPM2_ALG_SHA256,
	0, TPM2_ECC_NIST_P256, 0, TPM2_ALG_NULL,
};

/* Check both the template (empty unique) and the populated public area. */
static uint32_t ftpm_template(const uint8_t *pub, uint16_t len, int populated)
{
	if (len < 10 || ftpm_get_be16(pub + 2) != TPM2_ALG_SHA256)
		return 0;
	uint32_t attrs = ftpm_get_be32(pub + 4) & ~TPMA_OBJ_NO_DA;
	if (attrs == FTPM_FIXED) {
		if (len != (populated ? 78 : 46) ||
		    ftpm_get_be16(pub) != TPM2_ALG_KEYEDHASH ||
		    ftpm_get_be16(pub + 8) != 32 || ftpm_is_all_zero(pub + 10, 32) ||
		    ftpm_get_be16(pub + 42) != TPM2_ALG_NULL ||
		    ftpm_get_be16(pub + 44) != (populated ? 32 : 0))
			return 0;
		return attrs;
	}
	if ((attrs != FTPM_PRIMARY && attrs != FTPM_SIGNING) ||
	    ftpm_get_be16(pub) != TPM2_ALG_ECC || ftpm_get_be16(pub + 8))
		return 0;
	const uint8_t *params = attrs == FTPM_PRIMARY ? ftpm_storage_params : ftpm_sign_params;
	uint32_t n = attrs == FTPM_PRIMARY ? sizeof(ftpm_storage_params) : sizeof(ftpm_sign_params);
	uint32_t coord = populated ? 32 : 0;
	if (len != 14 + n + 2 * coord || !ftpm_ct_eq(pub + 10, params, n) ||
	    ftpm_get_be16(pub + 10 + n) != coord ||
	    ftpm_get_be16(pub + 12 + n + coord) != coord)
		return 0;
	return attrs;
}

static uint32_t ftpm_kind(const struct gl2_ftpm_obj *obj)
{
	if (!obj || obj->pub_len > sizeof(obj->pub) || obj->secret_len > sizeof(obj->secret))
		return 0;
	uint32_t kind = ftpm_template(obj->pub, obj->pub_len, 1);
	if ((kind == FTPM_PRIMARY && obj->secret_len) ||
	    (kind == FTPM_SIGNING && obj->secret_len != 32) ||
	    (kind == FTPM_FIXED && !obj->secret_len))
		return 0;
	return kind;
}

static void ftpm_qualified_name(const struct gl2_ftpm_obj *obj, uint8_t qn[34])
{
	uint8_t input[68];
	uint32_t len = ftpm_template(obj->pub, obj->pub_len, 1) == FTPM_PRIMARY ? 4 : 34;

	ftpm_memcpy(input, obj->parent_qn, len);
	ftpm_compute_name(obj->pub, obj->pub_len, input + len);
	ftpm_compute_name(input, len + 34, qn);
}

/*
 * Fixed octet format: two lengths, public, sensitive, parent qualified name.
 * Context and child use distinct domains. Authenticate the context header,
 * fresh nonce and ciphertext before decrypting. No imported native structs.
 */
#define FTPM_RECORD_LEN (2U + 90U + GL2_FTPM_SECRET_MAX + 34U)
#define FTPM_WRAPPED_LEN (16U + FTPM_RECORD_LEN + 32U)
#define FTPM_CTX_HEADER 18U
_Static_assert(sizeof(struct gl2_ftpm_obj) == FTPM_RECORD_LEN, "object must be padding-free");
_Static_assert(FTPM_WRAPPED_LEN + 512 < GL2_FTPM_MAX_TPM_BUF, "object reply too large");

static void ftpm_record_key(struct gl2_ftpm_state *st, uint8_t purpose, uint8_t context,
			    const uint8_t *nonce, uint8_t key[32])
{
	uint8_t label[24] = { 'G', 'L', '2', 'O', 'B', '1', purpose, context };

	ftpm_memcpy(label + 8, nonce, 16);
	ftpm_hmac_sha256(st->sk, label, sizeof(label), key);
}

static void ftpm_wrap(struct gl2_ftpm_state *st, const struct gl2_ftpm_obj *obj,
		      uint8_t *out, uint32_t header)
{
	uint8_t key[32];
	uint8_t *nonce = out + header;

	ftpm_drbg_bytes(st, nonce, 16);
	ftpm_record_key(st, 'E', header, nonce, key);
	ftpm_xor_stream(key, (const uint8_t *)obj, nonce + 16, FTPM_RECORD_LEN);
	ftpm_record_key(st, 'M', header, nonce, key);
	ftpm_hmac_sha256(key, out, header + 16 + FTPM_RECORD_LEN, nonce + 16 + FTPM_RECORD_LEN);
	ftpm_zero(key, sizeof(key));
}

static int ftpm_unwrap(struct gl2_ftpm_state *st, struct gl2_ftpm_obj *obj,
		       const uint8_t *in, uint32_t header)
{
	uint8_t key[32], mac[32];
	const uint8_t *nonce = in + header;

	ftpm_record_key(st, 'M', header, nonce, key);
	ftpm_hmac_sha256(key, in, header + 16 + FTPM_RECORD_LEN, mac);
	int ok = ftpm_ct_eq(mac, nonce + 16 + FTPM_RECORD_LEN, 32);
	if (ok) {
		ftpm_record_key(st, 'E', header, nonce, key);
		ftpm_xor_stream(key, nonce + 16, (uint8_t *)obj, FTPM_RECORD_LEN);
		ok = ftpm_kind(obj) != 0;
	}
	ftpm_zero(key, sizeof(key));
	ftpm_zero(mac, sizeof(mac));
	return ok;
}

static int ftpm_install(struct gl2_ftpm_state *st, const struct gl2_ftpm_obj *obj,
			uint8_t *resp)
{
	for (uint32_t i = 0; i < GL2_FTPM_MAX_OBJECTS; i++) {
		if (!st->objects[i].pub_len) {
			ftpm_memcpy(&st->objects[i], obj, sizeof(*obj));
			ftpm_put_be32(resp + 10, TPM2_OBJECT_BASE + i);
			return 1;
		}
	}
	return 0;
}

static int ftpm_object_public(struct gl2_ftpm_state *st, uint32_t h, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, h);
	if (!ftpm_kind(obj))
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	uint32_t pos = 12 + obj->pub_len;
	ftpm_put_be16(resp + 10, obj->pub_len);
	ftpm_memcpy(resp + 12, obj->pub, obj->pub_len);
	ftpm_put_be16(resp + pos, 34);
	ftpm_compute_name(obj->pub, obj->pub_len, resp + pos + 2);
	ftpm_put_be16(resp + pos + 36, 34);
	ftpm_qualified_name(obj, resp + pos + 38);
	return ftpm_reply(resp, pos + 72, 0, 0);
}

/* Empty creationPCR and outsideInfo, locality zero. */
static uint32_t ftpm_creation(struct gl2_ftpm_state *st, const struct gl2_ftpm_obj *obj,
			      const struct gl2_ftpm_obj *parent, uint8_t *out)
{
	uint32_t n = parent ? 34 : 4;
	uint8_t *data = out + 2;

	ftpm_memset(data, 0, 15 + 2 * n);
	data[6] = 1;
	ftpm_put_be16(data + 7, parent ? TPM2_ALG_SHA256 : TPM2_ALG_NULL);
	ftpm_put_be16(data + 9, n);
	if (parent)
		ftpm_compute_name(parent->pub, parent->pub_len, data + 11);
	else
		ftpm_put_be32(data + 11, TPM2_RH_OWNER);
	ftpm_put_be16(data + 11 + n, n);
	ftpm_memcpy(data + 13 + n, obj->parent_qn, n);
	uint32_t len = 15 + 2 * n;
	ftpm_put_be16(out, len);
	ftpm_put_be16(data + len, 32);
	ftpm_sha256_once(data, len, data + len + 2);
	uint8_t *ticket = data + len + 34;
	ftpm_put_be16(ticket, TPM2_ST_CREATION);
	ftpm_put_be32(ticket + 2, TPM2_RH_OWNER);
	ftpm_put_be16(ticket + 6, 32);
	uint8_t proof[32], input[66];
	ftpm_hmac_sha256(st->sk, "GL2-CREATION-1", 14, proof);
	ftpm_memcpy(input, data + len + 2, 32);
	ftpm_compute_name(obj->pub, obj->pub_len, input + 32);
	ftpm_hmac_sha256(proof, input, sizeof(input), ticket + 8);
	ftpm_zero(proof, sizeof(proof));
	return 2 + len + 34 + 40;
}

static __attribute__((noinline)) int
ftpm_create_object(struct gl2_ftpm_state *st, struct gl2_ftpm_obj *obj,
		   const struct gl2_ftpm_obj *parent, struct ftpm_reader r, uint8_t *resp)
{
	uint16_t sn, pn;
	const uint8_t *sensitive = ftpm_take_2b(&r, &sn);
	const uint8_t *pub = ftpm_take_2b(&r, &pn);

	if (!sensitive || sn < 4 || ftpm_get_be16(sensitive) ||
	    ftpm_get_be16(sensitive + 2) != sn - 4 || sn - 4U > sizeof(obj->secret) ||
	    !pub || r.left != 6 || !ftpm_is_all_zero(r.p, 6))
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	uint32_t kind = ftpm_template(pub, pn, 0);
	if (!kind || (parent ? kind == FTPM_PRIMARY : kind != FTPM_PRIMARY) ||
	    (kind == FTPM_FIXED ? sn == 4 : sn != 4))
		return ftpm_tpm2_err(resp, TPM2_RC_ATTRIBUTES);

	ftpm_memcpy(obj->pub, pub, pn);
	if (kind == FTPM_FIXED) {
		obj->secret_len = sn - 4;
		ftpm_memcpy(obj->secret, sensitive + 4, obj->secret_len);
		ftpm_put_be16(obj->pub + pn - 2, 32);
		uint8_t seed[32];
		ftpm_drbg_bytes(st, seed, 32);
		ftpm_hmac_sha256(seed, obj->secret, obj->secret_len, obj->pub + pn);
		ftpm_zero(seed, sizeof(seed));
		obj->pub_len = pn + 32;
	} else {
		uint8_t seed[32];
		if (parent)
			ftpm_drbg_bytes(st, seed, 32);
		else {
			uint8_t label[8] = { 'S', 'R', 'K', '1' };
			ftpm_memcpy(label + 4, pub + 4, 4);
			ftpm_hmac_sha256(st->sk, label, sizeof(label), seed);
		}
		ftpm_put_be16(obj->pub + pn - 4, 32);
		ftpm_put_be16(obj->pub + pn + 30, 32);
		int rc = ftpm_p256_keygen(seed, obj->secret, obj->pub + pn - 2,
					   obj->pub + pn + 32);
		ftpm_zero(seed, sizeof(seed));
		if (rc)
			return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);
		obj->pub_len = pn + 64;
		if (parent)
			obj->secret_len = 32;
		else
			ftpm_zero(obj->secret, sizeof(obj->secret));
	}

	uint32_t pos = parent ? 14 : 18;
	if (parent) {
		ftpm_qualified_name(parent, obj->parent_qn);
		ftpm_put_be16(resp + pos, FTPM_WRAPPED_LEN);
		ftpm_wrap(st, obj, resp + pos + 2, 0);
		pos += 2 + FTPM_WRAPPED_LEN;
	} else {
		ftpm_put_be32(obj->parent_qn, TPM2_RH_OWNER);
		if (!ftpm_install(st, obj, resp))
			return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);
	}
	ftpm_put_be16(resp + pos, obj->pub_len);
	ftpm_memcpy(resp + pos + 2, obj->pub, obj->pub_len);
	pos += 2 + obj->pub_len;
	pos += ftpm_creation(st, obj, parent, resp + pos);
	if (!parent) {
		ftpm_put_be16(resp + pos, 34);
		ftpm_compute_name(obj->pub, obj->pub_len, resp + pos + 2);
		pos += 36;
	}
	return ftpm_reply(resp, pos, parent ? 14 : 18, 1);
}

static int ftpm_load_child(struct gl2_ftpm_state *st, struct gl2_ftpm_obj *obj,
			   const struct gl2_ftpm_obj *parent, struct ftpm_reader r,
			   uint8_t *resp)
{
	uint16_t priv_len, pub_len;
	const uint8_t *priv = ftpm_take_2b(&r, &priv_len);
	const uint8_t *pub = ftpm_take_2b(&r, &pub_len);
	uint8_t qn[34];

	if (!priv || priv_len != FTPM_WRAPPED_LEN || !pub || r.left)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	ftpm_qualified_name(parent, qn);
	if (!ftpm_unwrap(st, obj, priv, 0) || ftpm_kind(obj) == FTPM_PRIMARY ||
	    !ftpm_ct_eq(qn, obj->parent_qn, 34) || pub_len != obj->pub_len ||
	    !ftpm_ct_eq(pub, obj->pub, pub_len))
		return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);
	if (!ftpm_install(st, obj, resp))
		return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);
	ftpm_put_be16(resp + 18, 34);
	ftpm_compute_name(pub, pub_len, resp + 20);
	return ftpm_reply(resp, 54, 18, 1);
}

static __attribute__((noinline)) int
ftpm_create_load(struct gl2_ftpm_state *st, uint32_t cc, uint32_t handle,
		 struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_obj *parent = ftpm_find_obj(st, handle);
	if (cc == TPM2_CC_CREATE_PRIMARY ? handle != TPM2_RH_OWNER :
	    ftpm_kind(parent) != FTPM_PRIMARY)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	if (!ftpm_empty_pw(&r))
		return ftpm_tpm2_err(resp, TPM2_RC_AUTH_FAIL);

	struct gl2_ftpm_obj obj;
	ftpm_memset(&obj, 0, sizeof(obj));
	int rc = cc == TPM2_CC_LOAD ? ftpm_load_child(st, &obj, parent, r, resp) :
		 ftpm_create_object(st, &obj, parent, r, resp);
	ftpm_zero(&obj, sizeof(obj));
	return rc;
}

/* Only unrestricted child keys can sign. There is no path to the AK. */
static __attribute__((noinline)) int
ftpm_tpm2_sign(struct gl2_ftpm_state *st, uint32_t handle, struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, handle);
	if (ftpm_kind(obj) != FTPM_SIGNING)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	if (!ftpm_empty_pw(&r))
		return ftpm_tpm2_err(resp, TPM2_RC_AUTH_FAIL);
	uint16_t size;
	const uint8_t *digest = ftpm_take_2b(&r, &size);
	if (!digest || size != 32 || r.left < 10 ||
	    !((r.left == 10 && ftpm_get_be16(r.p) == TPM2_ALG_NULL) ||
	      (r.left == 12 && ftpm_get_be16(r.p) == TPM2_ALG_ECDSA &&
	       ftpm_get_be16(r.p + 2) == TPM2_ALG_SHA256)))
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	const uint8_t *ticket = r.p + r.left - 8;
	if (ftpm_get_be16(ticket) != 0x8024 || ftpm_get_be32(ticket + 2) != TPM2_RH_NULL ||
	    ftpm_get_be16(ticket + 6))
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	uint8_t hedge[32];
	ftpm_drbg_bytes(st, hedge, 32);
	int rc = ftpm_p256_ecdsa_sign(obj->secret, digest, hedge, resp + 20, resp + 54);
	ftpm_zero(hedge, sizeof(hedge));
	if (rc)
		return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);
	ftpm_put_be16(resp + 14, TPM2_ALG_ECDSA);
	ftpm_put_be16(resp + 16, TPM2_ALG_SHA256);
	ftpm_put_be16(resp + 18, 32);
	ftpm_put_be16(resp + 52, 32);
	return ftpm_reply(resp, 86, 14, 1);
}

static int ftpm_start_session(struct gl2_ftpm_state *st, const uint8_t *cmd,
			      uint32_t len, uint8_t *resp)
{
	if (len < 27 || ftpm_get_be32(cmd + 10) != TPM2_RH_NULL ||
	    ftpm_get_be32(cmd + 14) != TPM2_RH_NULL)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	uint16_t n = ftpm_get_be16(cmd + 18);
	if (n < 16 || n > 32 || len != 27U + n)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	const uint8_t *p = cmd + 20 + n;
	if (ftpm_get_be16(p) || (p[2] != TPM2_SE_POLICY && p[2] != TPM2_SE_TRIAL) ||
	    ftpm_get_be16(p + 3) != TPM2_ALG_NULL || ftpm_get_be16(p + 5) != TPM2_ALG_SHA256)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	for (uint32_t i = 0; i < GL2_FTPM_MAX_SESSIONS; i++) {
		struct gl2_ftpm_session *s = &st->sessions[i];
		if (s->type)
			continue;
		ftpm_zero(s, sizeof(*s));
		s->type = p[2];
		s->nonce_len = n;
		ftpm_put_be32(resp + 10, TPM2_POLICY_BASE + i);
		ftpm_put_be16(resp + 14, n);
		ftpm_drbg_bytes(st, resp + 16, n);
		return ftpm_reply(resp, 16 + n, 0, 0);
	}
	return ftpm_tpm2_err(resp, TPM2_RC_SESSION_MEMORY);
}

static int ftpm_stale(const struct gl2_ftpm_session *s, const struct gl2_ftpm_ro_view *ro)
{
	return s->bound && (s->stale || s->pcr_gen != ro->pcr_gen);
}

static int ftpm_policy(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
		       uint32_t cc, uint32_t h, struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_session *sess = ftpm_find_session(st, h);
	if (!sess || sess->saved)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	if (cc == TPM2_CC_POLICY_GET_DIGEST) {
		if (r.left)
			return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
		ftpm_put_be16(resp + 10, 32);
		ftpm_memcpy(resp + 12, sess->digest, 32);
		return ftpm_reply(resp, 44, 0, 0);
	}
	if (ftpm_stale(sess, ro))
		return ftpm_tpm2_err(resp, TPM2_RC_PCR_CHANGED);
	uint16_t n;
	const uint8_t *exp_digest = ftpm_take_2b(&r, &n);
	if (!exp_digest || (n && n != 32) || r.left != 10 ||
	    ftpm_get_be32(r.p) != 1 || ftpm_get_be16(r.p + 4) != TPM2_ALG_SHA256 ||
	    r.p[6] != 3 || ftpm_is_all_zero(r.p + 7, 3))
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	const uint8_t *pcr_mask = r.p + 7;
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
	if (n) {
		if (sess->type == TPM2_SE_TRIAL)
			used_digest = exp_digest;
		else if (!ftpm_ct_eq(exp_digest, live_pcr_digest, 32))
			return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	}

	/* Hash the marshaled selection before the raw digest (TCG Part 3). */
	uint8_t cc_be[4];
	ftpm_put_be32(cc_be, TPM2_CC_POLICY_PCR);
	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, sess->digest, 32);
	ftpm_sha256_update(&ctx, cc_be, 4);
	ftpm_sha256_update(&ctx, r.p, r.left);
	ftpm_sha256_update(&ctx, used_digest, 32);
	ftpm_sha256_final(&ctx, sess->digest);
	sess->bound = 1;
	sess->pcr_gen = ro->pcr_gen;
	return ftpm_reply(resp, 10, 0, 0);
}

static int ftpm_tpm2_unseal(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
			    uint32_t handle, struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, handle);
	if (ftpm_kind(obj) != FTPM_FIXED)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	if (r.left < 13 || ftpm_get_be32(r.p) != r.left - 4)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	struct gl2_ftpm_session *s = ftpm_find_session(st, ftpm_get_be32(r.p + 4));
	if (!s || s->saved || s->type != TPM2_SE_POLICY || !s->bound)
		return ftpm_tpm2_err(resp, TPM2_RC_POLICY_FAIL);
	if (ftpm_stale(s, ro))
		return ftpm_tpm2_err(resp, TPM2_RC_PCR_CHANGED);
	uint16_t n = ftpm_get_be16(r.p + 8);
	if (n > 32 || (n && n < 16) || r.left != 13U + n ||
	    r.p[10 + n] > 1 || ftpm_get_be16(r.p + 11 + n))
		return ftpm_tpm2_err(resp, TPM2_RC_AUTH_FAIL);
	if (!ftpm_ct_eq(s->digest, obj->pub + 10, 32))
		return ftpm_tpm2_err(resp, TPM2_RC_POLICY_FAIL);

	uint8_t cont = r.p[10 + n];
	uint32_t end = 16 + obj->secret_len;
	ftpm_put_be16(resp + 14, obj->secret_len);
	ftpm_memcpy(resp + 16, obj->secret, obj->secret_len);
	ftpm_put_be32(resp + 10, end - 14);
	ftpm_put_be16(resp + end, s->nonce_len);
	ftpm_drbg_bytes(st, resp + end + 2, s->nonce_len);
	end += 2 + s->nonce_len;
	resp[end++] = cont;
	ftpm_put_be16(resp + end, 0);
	if (!cont) {
		ftpm_zero(s, sizeof(*s));
	} else {
		/* A policy authorizes one command. Keep only the session itself. */
		ftpm_zero(s->digest, sizeof(s->digest));
		s->bound = 0;
		s->stale = 0;
		s->pcr_gen = 0;
	}
	ftpm_put_be16(resp, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, end + 2);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return end + 2;
}

/*
 * Saved sessions stay allocated. The caller gets a one-use authenticated
 * reference, never a serialized policy digest or PCR generation. Object
 * contexts can be reloaded repeatedly but confer no policy authorization.
 */
static void ftpm_session_mac(struct gl2_ftpm_state *st, const uint8_t *header, uint8_t mac[32])
{
	uint8_t key[32];
	ftpm_hmac_sha256(st->sk, "GL2-SESSION-1", 13, key);
	ftpm_hmac_sha256(key, header, FTPM_CTX_HEADER, mac);
	ftpm_zero(key, sizeof(key));
}

static int ftpm_context_save(struct gl2_ftpm_state *st, uint32_t h, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, h);
	struct gl2_ftpm_session *s = ftpm_find_session(st, h);
	uint8_t *ctx = resp + 10;
	uint32_t size = s ? 32 : FTPM_WRAPPED_LEN;

	if (!ftpm_kind(obj) && (!s || s->saved))
		return ftpm_tpm2_err(resp, TPM2_RC_REFERENCE_H0);
	if (st->context_seq == UINT64_MAX)
		return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);
	ftpm_put_be64(ctx, ++st->context_seq);
	ftpm_put_be32(ctx + 8, s ? h : 0x80000000U);
	ftpm_put_be32(ctx + 12, s ? TPM2_RH_NULL : TPM2_RH_OWNER);
	ftpm_put_be16(ctx + 16, size);
	if (s) {
		s->saved = st->context_seq;
		ftpm_session_mac(st, ctx, ctx + FTPM_CTX_HEADER);
	} else {
		ftpm_wrap(st, obj, ctx, FTPM_CTX_HEADER);
	}
	return ftpm_reply(resp, 10 + FTPM_CTX_HEADER + size, 0, 0);
}

static __attribute__((noinline)) int
ftpm_context_load(struct gl2_ftpm_state *st, const uint8_t *ctx, uint32_t len, uint8_t *resp)
{
	if (len < FTPM_CTX_HEADER || ftpm_get_be16(ctx + 16) != len - FTPM_CTX_HEADER)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	uint32_t h = ftpm_get_be32(ctx + 8);
	uint32_t hierarchy = ftpm_get_be32(ctx + 12);
	if (h == 0x80000000U && hierarchy == TPM2_RH_OWNER &&
	    len == FTPM_CTX_HEADER + FTPM_WRAPPED_LEN) {
		struct gl2_ftpm_obj obj;
		int ok = ftpm_unwrap(st, &obj, ctx, FTPM_CTX_HEADER);
		int installed = ok && ftpm_install(st, &obj, resp);
		ftpm_zero(&obj, sizeof(obj));
		if (!installed)
			return ftpm_tpm2_err(resp, ok ? TPM2_RC_OBJECT_MEMORY : TPM2_RC_INTEGRITY);
	} else {
		struct gl2_ftpm_session *s = ftpm_find_session(st, h);
		uint8_t mac[32], seq[8];
		if (!s || !s->saved || hierarchy != TPM2_RH_NULL || len != FTPM_CTX_HEADER + 32)
			return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
		ftpm_put_be64(seq, s->saved);
		ftpm_session_mac(st, ctx, mac);
		int valid = ftpm_ct_eq(mac, ctx + FTPM_CTX_HEADER, 32) & ftpm_ct_eq(seq, ctx, 8);
		ftpm_zero(mac, sizeof(mac));
		if (!valid)
			return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);
		s->saved = 0;
		ftpm_put_be32(resp + 10, h);
	}
	return ftpm_reply(resp, 14, 0, 0);
}

static int ftpm_flush(struct gl2_ftpm_state *st, uint32_t h, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, h);
	struct gl2_ftpm_session *s = ftpm_find_session(st, h);

	/* A saved session may be flushed by the handle GetCapability lists. */
	if (!s && (h & 0xff000000U) == TPM2_SAVED_BASE) {
		s = ftpm_find_session(st, h - TPM2_SAVED_BASE + TPM2_POLICY_BASE);
		if (s && !s->saved)
			s = NULL;
	}
	if (obj)
		ftpm_zero(obj, sizeof(*obj));
	else if (s)
		ftpm_zero(s, sizeof(*s));
	else
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	return ftpm_reply(resp, 10, 0, 0);
}
#endif
