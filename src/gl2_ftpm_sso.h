/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_SSO_H__
#define __GL2_FTPM_SSO_H__

/* TPM 2.0 command codes implemented in the SSO layer */
#define TPM2_CC_EVICT_CONTROL		0x00000120U
#define TPM2_CC_CREATE_PRIMARY		0x00000131U
#define TPM2_CC_CERTIFY			0x00000148U
#define TPM2_CC_OBJECT_CHANGE_AUTH	0x00000150U
#define TPM2_CC_CREATE			0x00000153U
#define TPM2_CC_ECDH_ZGEN		0x00000154U
#define TPM2_CC_HMAC			0x00000155U
#define TPM2_CC_LOAD			0x00000157U
#define TPM2_CC_SIGN			0x0000015DU
#define TPM2_CC_UNSEAL			0x0000015EU
#define TPM2_CC_CONTEXT_LOAD		0x00000161U
#define TPM2_CC_CONTEXT_SAVE		0x00000162U
#define TPM2_CC_ECDH_KEYGEN		0x00000163U
#define TPM2_CC_POLICY_AUTH_VALUE	0x0000016BU
#define TPM2_CC_POLICY_COMMAND_CODE	0x0000016CU
#define TPM2_CC_POLICY_OR		0x00000171U
#define TPM2_CC_START_AUTH_SESSION	0x00000176U
#define TPM2_CC_VERIFY_SIGNATURE	0x00000177U
#define TPM2_CC_GET_TEST_RESULT		0x0000017CU
#define TPM2_CC_HASH			0x0000017DU
#define TPM2_CC_POLICY_PCR		0x0000017FU
#define TPM2_CC_POLICY_GET_DIGEST	0x00000189U
#define TPM2_CC_POLICY_PASSWORD		0x0000018CU

/* Algorithms, handles, structure tags, response codes */
#define TPM2_ALG_AES			0x0006U
#define TPM2_ALG_KEYEDHASH		0x0008U
#define TPM2_ALG_ECDH			0x0019U
#define TPM2_ALG_CFB			0x0043U

#define TPM2_RH_OWNER			0x40000001U
#define TPM2_RH_NULL			0x40000007U
#define TPM2_RS_PW			0x40000009U

#define TPM2_ST_ATTEST_CERTIFY		0x8017U
#define TPM2_ST_CREATION		0x8021U
#define TPM2_ST_VERIFIED		0x8022U
#define TPM2_ST_HASHCHECK		0x8024U

#define TPM2_RC_INTEGRITY		0x0000009FU
#define TPM2_RC_SIZE			0x00000095U
#define TPM2_RC_ATTRIBUTES		0x00000082U
#define TPM2_RC_SIGNATURE		0x000001DBU
#define TPM2_RC_PCR_CHANGED		0x00000128U
#define TPM2_RC_POLICY_CC		0x00000144U
#define TPM2_RC_NV_SPACE		0x0000014BU
#define TPM2_RC_NV_DEFINED		0x0000014CU
#define TPM2_RC_OBJECT_MEMORY		0x00000902U
#define TPM2_RC_SESSION_MEMORY		0x00000903U
#define TPM2_RC_REFERENCE_H0		0x00000910U
#define TPM2_RC_AUTH_FAIL		0x0000098EU
#define TPM2_RC_POLICY_FAIL		0x0000099DU

#define TPMA_OBJ_FIXED_TPM		(1U << 1)
#define TPMA_OBJ_FIXED_PARENT		(1U << 4)
#define TPMA_OBJ_SENSITIVE_ORIGIN	(1U << 5)
#define TPMA_OBJ_USER_WITH_AUTH		(1U << 6)
#define TPMA_OBJ_NO_DA			(1U << 10)
#define TPMA_OBJ_RESTRICTED		(1U << 16)
#define TPMA_OBJ_DECRYPT		(1U << 17)
#define TPMA_OBJ_SIGN			(1U << 18)

#define TPM2_SE_HMAC			0x00U
#define TPM2_SE_POLICY			0x01U
#define TPM2_SE_TRIAL			0x03U

/* Stored session types (0 = free slot) */
#define FTPM_SESS_HMAC			1U
#define FTPM_SESS_POLICY		2U
#define FTPM_SESS_TRIAL			3U

/* Policy session state bits in gl2_ftpm_session.bound */
#define FTPM_POL_PCR			(1U << 0)
#define FTPM_POL_AUTH_VALUE		(1U << 1)
#define FTPM_POL_PASSWORD		(1U << 2)
#define FTPM_POL_ACTIVE			(1U << 3)

/* Stored object kinds in gl2_ftpm_obj.kind */
#define FTPM_KIND_NONE			0U
#define FTPM_KIND_PRIMARY		1U
#define FTPM_KIND_SIGNING		2U
#define FTPM_KIND_ECDH			3U
#define FTPM_KIND_SEALED		4U
#define FTPM_KIND_HMAC			5U

#define TPM2_HMAC_BASE			0x02000000U
#define TPM2_SAVED_BASE			0x02000000U
#define TPM2_POLICY_BASE		0x03000000U
#define TPM2_OBJECT_BASE		(GL2_FTPM_AK_HANDLE + 1U)

#define FTPM_FIXED			(TPMA_OBJ_FIXED_TPM | TPMA_OBJ_FIXED_PARENT)
#define FTPM_ECC_ATTRS			(FTPM_FIXED | TPMA_OBJ_SENSITIVE_ORIGIN | TPMA_OBJ_USER_WITH_AUTH)
#define FTPM_PRIMARY			(FTPM_ECC_ATTRS | TPMA_OBJ_RESTRICTED | TPMA_OBJ_DECRYPT)
#define FTPM_SIGNING			(FTPM_ECC_ATTRS | TPMA_OBJ_SIGN)

#ifdef GL2_FTPM_HOST_TEST
static const uint8_t ftpm_sign_params[] = {
	0, TPM2_ALG_NULL, 0, TPM2_ALG_ECDSA, 0, TPM2_ALG_SHA256,
	0, TPM2_ECC_NIST_P256, 0, TPM2_ALG_NULL,
};
#endif

static void ftpm_xor_stream(const uint8_t enc_key[32], const uint8_t *in,
			    uint8_t *out, uint32_t len);
static uint64_t ftpm_clock_ms(const struct gl2_ftpm_state *st);

struct ftpm_reader {
	const uint8_t *p;
	uint32_t left;
};

struct ftpm_pub_info {
	uint8_t kind;
	uint32_t attrs;
	uint16_t policy_len;
	const uint8_t *policy;
	uint16_t unique_off;
	uint16_t ecc_x_off;
	uint16_t ecc_y_off;
};

struct ftpm_auth_req {
	uint32_t handle;
	const uint8_t *nonce_caller;
	uint16_t nonce_len;
	uint8_t attrs;
	const uint8_t *hmac;
	uint16_t hmac_len;
	struct gl2_ftpm_session *sess;
	uint8_t want_resp_hmac;
	uint8_t auth_val[GL2_FTPM_AUTH_MAX];
	uint8_t auth_len;
};

static struct gl2_ftpm_obj *ftpm_find_transient_obj(struct gl2_ftpm_state *st, uint32_t h)
{
	uint32_t i = h - TPM2_OBJECT_BASE;

	return i < GL2_FTPM_MAX_OBJECTS && st->objects[i].pub_len ? &st->objects[i] : NULL;
}

static struct gl2_ftpm_persist *ftpm_find_persist(struct gl2_ftpm_state *st, uint32_t h)
{
	uint32_t i = h - GL2_FTPM_PERSIST_BASE;

	if (i >= GL2_FTPM_MAX_PERSIST)
		return NULL;
	return (st->persist[i].used && st->persist[i].handle == h) ? &st->persist[i] : NULL;
}

static struct gl2_ftpm_obj *ftpm_find_obj(struct gl2_ftpm_state *st, uint32_t h)
{
	if ((h & 0xff000000U) == GL2_FTPM_PERSIST_BASE) {
		struct gl2_ftpm_persist *p = ftpm_find_persist(st, h);

		return p && p->obj.pub_len ? &p->obj : NULL;
	}
	return ftpm_find_transient_obj(st, h);
}

static struct gl2_ftpm_session *ftpm_find_session(struct gl2_ftpm_state *st, uint32_t h)
{
	uint32_t base = h & 0xff000000U;
	uint32_t i = h & 0x00ffffffU;

	if (i >= GL2_FTPM_MAX_SESSIONS)
		return NULL;
	struct gl2_ftpm_session *s = &st->sessions[i];

	if (base == TPM2_HMAC_BASE)
		return s->type == FTPM_SESS_HMAC ? s : NULL;
	if (base == TPM2_POLICY_BASE)
		return (s->type == FTPM_SESS_POLICY || s->type == FTPM_SESS_TRIAL) ? s : NULL;
	return NULL;
}

static uint32_t ftpm_session_live_handle(const struct gl2_ftpm_state *st, uint32_t idx)
{
	return (st->sessions[idx].type == FTPM_SESS_HMAC ?
		TPM2_HMAC_BASE : TPM2_POLICY_BASE) + idx;
}

static GL2_VCAVE(1) int ftpm_reply_nosess(uint8_t *resp, uint32_t end)
{
	ftpm_put_be16(resp, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, end);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)end;
}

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

static int ftpm_pad_be32(const uint8_t *in, uint16_t len, uint8_t out[32])
{
	if (!in || len == 0 || len > 32)
		return 0;
	ftpm_memset(out, 0, 32 - len);
	ftpm_memcpy(out + (32 - len), in, len);
	return 1;
}

static GL2_VCAVE(12) void ftpm_compute_name(const uint8_t *pub, size_t pub_len, uint8_t name_out[34])
{
	name_out[0] = 0x00;
	name_out[1] = 0x0b; /* TPM2_ALG_SHA256 */
	ftpm_sha256_once(pub, pub_len, name_out + 2);
}

static const uint8_t ftpm_storage_params[] = {
	0, TPM2_ALG_AES, 0, 128, 0, TPM2_ALG_CFB, 0, TPM2_ALG_NULL,
	0, TPM2_ECC_NIST_P256, 0, TPM2_ALG_NULL,
};

/* Parse and strictly validate a TPMT_PUBLIC template (populated=0) or object (populated=1). */
static int ftpm_parse_pub(const uint8_t *pub, uint16_t len, int populated,
			  struct ftpm_pub_info *out)
{
	if (!pub || len < 12 || ftpm_get_be16(pub + 2) != TPM2_ALG_SHA256)
		return 0;

	uint16_t type = ftpm_get_be16(pub);
	uint32_t raw_attrs = ftpm_get_be32(pub + 4);
	/*
	 * Note: GL2 fTPM has no persistent dictionary-attack lockout counter,
	 * so TPMA_OBJ_NO_DA is accepted for template compatibility without
	 * rate-limiting failed password guesses; callers requiring brute-force
	 * resistance must use high-entropy auth values or PCR/policy binding.
	 */
	uint32_t attrs = raw_attrs & ~TPMA_OBJ_NO_DA;
	uint16_t ap_len = ftpm_get_be16(pub + 8);

	if ((ap_len != 0 && ap_len != 32) || (uint32_t)(10U + ap_len) > len)
		return 0;

	uint32_t pos = 10U + ap_len;
	uint8_t kind = FTPM_KIND_NONE;
	uint16_t unique_off = 0, ecc_x_off = 0, ecc_y_off = 0;

	if (!(attrs & TPMA_OBJ_USER_WITH_AUTH) &&
	    (ap_len != 32 || ftpm_is_all_zero(pub + 10, 32)))
		return 0;

	if (type == TPM2_ALG_KEYEDHASH) {
		uint32_t base = attrs & ~(TPMA_OBJ_USER_WITH_AUTH | TPMA_OBJ_SENSITIVE_ORIGIN);

		if (base == FTPM_FIXED && !(attrs & TPMA_OBJ_SENSITIVE_ORIGIN)) {
			if (pos + 4U > len || ftpm_get_be16(pub + pos) != TPM2_ALG_NULL)
				return 0;
			pos += 2;
			kind = FTPM_KIND_SEALED;
		} else if (base == (FTPM_FIXED | TPMA_OBJ_SIGN)) {
			if (pos + 6U > len ||
			    ftpm_get_be16(pub + pos) != TPM2_ALG_HMAC ||
			    ftpm_get_be16(pub + pos + 2) != TPM2_ALG_SHA256)
				return 0;
			pos += 4;
			kind = FTPM_KIND_HMAC;
		} else {
			return 0;
		}
		unique_off = (uint16_t)pos;
		uint16_t ulen = populated ? 32 : 0;

		if (len != pos + 2U + ulen || ftpm_get_be16(pub + pos) != ulen)
			return 0;
	} else if (type == TPM2_ALG_ECC) {
		uint32_t base = attrs & ~TPMA_OBJ_USER_WITH_AUTH;
		uint16_t coord = populated ? 32 : 0;

		if (attrs == FTPM_PRIMARY) {
			if (ap_len != 0 || pos + sizeof(ftpm_storage_params) + 4U + 2U * coord != len)
				return 0;
			if (!ftpm_ct_eq(pub + pos, ftpm_storage_params, sizeof(ftpm_storage_params)))
				return 0;
			pos += (uint32_t)sizeof(ftpm_storage_params);
			kind = FTPM_KIND_PRIMARY;
		} else if (base == (FTPM_FIXED | TPMA_OBJ_SENSITIVE_ORIGIN | TPMA_OBJ_SIGN) ||
			   base == (FTPM_FIXED | TPMA_OBJ_SENSITIVE_ORIGIN | TPMA_OBJ_DECRYPT)) {
			uint16_t want_scheme = (base & TPMA_OBJ_SIGN) ?
					       TPM2_ALG_ECDSA : TPM2_ALG_ECDH;

			if (pos + 4U > len || ftpm_get_be16(pub + pos) != TPM2_ALG_NULL)
				return 0;
			pos += 2;
			uint16_t scheme = ftpm_get_be16(pub + pos);

			pos += 2;
			if (scheme == want_scheme) {
				if (pos + 2U > len ||
				    ftpm_get_be16(pub + pos) != TPM2_ALG_SHA256)
					return 0;
				pos += 2;
			} else if (scheme != TPM2_ALG_NULL) {
				return 0;
			}
			kind = (base & TPMA_OBJ_SIGN) ? FTPM_KIND_SIGNING : FTPM_KIND_ECDH;
			if (pos + 8U + 2U * coord != len ||
			    ftpm_get_be16(pub + pos) != TPM2_ECC_NIST_P256 ||
			    ftpm_get_be16(pub + pos + 2) != TPM2_ALG_NULL)
				return 0;
			pos += 4;
		} else {
			return 0;
		}
		unique_off = (uint16_t)pos;
		if (ftpm_get_be16(pub + pos) != coord ||
		    ftpm_get_be16(pub + pos + 2U + coord) != coord)
			return 0;
		ecc_x_off = (uint16_t)(pos + 2U);
		ecc_y_off = (uint16_t)(pos + 4U + coord);
	} else {
		return 0;
	}

	out->kind = kind;
	out->attrs = attrs;
	out->policy_len = ap_len;
	out->policy = ap_len ? (pub + 10) : NULL;
	out->unique_off = unique_off;
	out->ecc_x_off = ecc_x_off;
	out->ecc_y_off = ecc_y_off;
	return kind;
}

static uint8_t ftpm_kind(const struct gl2_ftpm_obj *obj)
{
	struct ftpm_pub_info info;

	if (!obj || obj->pub_len > sizeof(obj->pub) ||
	    obj->secret_len > sizeof(obj->secret) ||
	    obj->auth_len > sizeof(obj->auth))
		return FTPM_KIND_NONE;
	if (!ftpm_parse_pub(obj->pub, obj->pub_len, 1, &info) || info.kind != obj->kind)
		return FTPM_KIND_NONE;
	if ((info.kind == FTPM_KIND_PRIMARY && obj->secret_len != 0) ||
	    ((info.kind == FTPM_KIND_SIGNING || info.kind == FTPM_KIND_ECDH) &&
	     obj->secret_len != 32) ||
	    ((info.kind == FTPM_KIND_SEALED || info.kind == FTPM_KIND_HMAC) &&
	     obj->secret_len == 0))
		return FTPM_KIND_NONE;
	return info.kind;
}

static GL2_VCAVE(15) void ftpm_qualified_name(const struct gl2_ftpm_obj *obj, uint8_t qn[34])
{
	uint8_t input[68];
	uint32_t len = obj->kind == FTPM_KIND_PRIMARY ? 4 : 34;

	ftpm_memcpy(input, obj->parent_qn, len);
	ftpm_compute_name(obj->pub, obj->pub_len, input + len);
	ftpm_compute_name(input, len + 34, qn);
}

/*
 * Fixed octet format: header(4) + pub(128) + secret(48) + auth(32) + parent_qn(34) = 246 B.
 * Context and child blobs use distinct key domains derived from per-boot SK.
 */
#define FTPM_RECORD_LEN (4U + GL2_FTPM_PUB_MAX + GL2_FTPM_SECRET_MAX + GL2_FTPM_AUTH_MAX + 34U)
#define FTPM_WRAPPED_LEN (16U + FTPM_RECORD_LEN + 32U)
#define FTPM_CTX_HEADER 18U
_Static_assert(sizeof(struct gl2_ftpm_obj) == FTPM_RECORD_LEN, "object must be padding-free");
_Static_assert(FTPM_WRAPPED_LEN + 512 < GL2_FTPM_MAX_TPM_BUF, "object reply too large");

static void ftpm_record_key(struct gl2_ftpm_state *st, uint8_t purpose, uint8_t context,
			    const uint8_t *nonce, uint8_t key[32])
{
	uint8_t label[24] = { 'G', 'L', '2', 'O', 'B', '2', purpose, context };

	ftpm_memcpy(label + 8, nonce, 16);
	ftpm_hmac_sha256(st->sk, label, sizeof(label), key);
}

static void ftpm_wrap(struct gl2_ftpm_state *st, const struct gl2_ftpm_obj *obj,
		      uint8_t *out, uint32_t header)
{
	uint8_t key[32];
	uint8_t *nonce = out + header;

	ftpm_drbg_bytes(st, nonce, 16);
	ftpm_record_key(st, 'E', (uint8_t)header, nonce, key);
	ftpm_xor_stream(key, (const uint8_t *)obj, nonce + 16, FTPM_RECORD_LEN);
	ftpm_record_key(st, 'M', (uint8_t)header, nonce, key);
	ftpm_hmac_sha256(key, out, header + 16 + FTPM_RECORD_LEN, nonce + 16 + FTPM_RECORD_LEN);
	ftpm_zero(key, sizeof(key));
}

static int ftpm_unwrap(struct gl2_ftpm_state *st, struct gl2_ftpm_obj *obj,
		       const uint8_t *in, uint32_t header)
{
	uint8_t key[32], mac[32];
	const uint8_t *nonce = in + header;

	ftpm_record_key(st, 'M', (uint8_t)header, nonce, key);
	ftpm_hmac_sha256(key, in, header + 16 + FTPM_RECORD_LEN, mac);
	int ok = ftpm_ct_eq(mac, nonce + 16 + FTPM_RECORD_LEN, 32);

	if (ok) {
		ftpm_record_key(st, 'E', (uint8_t)header, nonce, key);
		ftpm_xor_stream(key, nonce + 16, (uint8_t *)obj, FTPM_RECORD_LEN);
		ok = ftpm_kind(obj) != FTPM_KIND_NONE;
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

/* Compute cpHash = SHA-256(be32(cc) || name0 [|| name1] || params). */
static void ftpm_compute_cphash(uint32_t cc,
				const uint8_t *name0, uint32_t name0_len,
				const uint8_t *name1, uint32_t name1_len,
				const uint8_t *params, uint32_t params_len,
				uint8_t out[32])
{
	struct ftpm_sha256_ctx ctx;
	uint8_t cc_be[4];

	ftpm_put_be32(cc_be, cc);
	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, cc_be, 4);
	if (name0_len)
		ftpm_sha256_update(&ctx, name0, name0_len);
	if (name1_len)
		ftpm_sha256_update(&ctx, name1, name1_len);
	if (params_len)
		ftpm_sha256_update(&ctx, params, params_len);
	ftpm_sha256_final(&ctx, out);
}

/* Compute session auth HMAC over (hash || nonceNewer || nonceOlder || attrs). */
static void ftpm_session_auth_hmac(const uint8_t *auth_val, uint8_t auth_len,
				   const uint8_t hash[32],
				   const uint8_t *nonce_newer, uint16_t newer_len,
				   const uint8_t *nonce_older, uint16_t older_len,
				   uint8_t attrs, uint8_t out[32])
{
	uint8_t msg[32 + 32 + 32 + 1];
	uint32_t pos = 0;

	ftpm_memcpy(msg + pos, hash, 32);
	pos += 32;
	ftpm_memcpy(msg + pos, nonce_newer, newer_len);
	pos += newer_len;
	ftpm_memcpy(msg + pos, nonce_older, older_len);
	pos += older_len;
	msg[pos++] = attrs;
	ftpm_hmac_sha256_var(auth_val, auth_len, msg, pos, out);
	ftpm_zero(msg, sizeof(msg));
}

static int ftpm_stale(const struct gl2_ftpm_session *s, const struct gl2_ftpm_ro_view *ro)
{
	return (s->bound & FTPM_POL_PCR) && (s->stale || s->pcr_gen != ro->pcr_gen);
}

/* Parse one TPMS_AUTH_COMMAND entry from auth-area reader. */
static int ftpm_parse_one_auth(struct ftpm_reader *ar, struct ftpm_auth_req *req)
{
	ftpm_memset(req, 0, sizeof(*req));
	if (ar->left < 9)
		return 0;
	req->handle = ftpm_get_be32(ar->p);
	ar->p += 4;
	ar->left -= 4;
	req->nonce_caller = ftpm_take_2b(ar, &req->nonce_len);
	if (!req->nonce_caller || req->nonce_len > 32 || ar->left < 3)
		return 0;
	req->attrs = *ar->p++;
	ar->left--;
	req->hmac = ftpm_take_2b(ar, &req->hmac_len);
	if (!req->hmac || req->hmac_len > 32)
		return 0;
	/* Only continueSession (bit 0) is supported. */
	if (req->attrs > 1)
		return 0;
	return 1;
}

static __attribute__((noinline)) void
ftpm_ticket_mac(const struct gl2_ftpm_state *st, const char *label, size_t label_len,
		const void *data, size_t data_len, uint8_t out[32])
{
	uint8_t proof[32];

	ftpm_hmac_sha256(st->sk, label, label_len, proof);
	ftpm_hmac_sha256(proof, data, data_len, out);
	ftpm_zero(proof, sizeof(proof));
}

static GL2_VCAVE(16) uint32_t
ftpm_put_2b(uint8_t *dst, const void *src, uint16_t len)
{
	ftpm_put_be16(dst, len);
	if (len)
		ftpm_memcpy(dst + 2, src, len);
	return 2U + len;
}

static GL2_VCAVE(5) uint32_t
ftpm_put_name(uint8_t *dst, const uint8_t *pub, size_t pub_len)
{
	ftpm_put_be16(dst, 34);
	ftpm_compute_name(pub, pub_len, dst + 2);
	return 36U;
}

static __attribute__((noinline)) uint32_t
ftpm_put_attest_hdr(const struct gl2_ftpm_state *st, uint8_t *t, uint16_t type,
		    const uint8_t signer_name[34], const uint8_t *extra, uint16_t extra_len)
{
	uint32_t pos = 0;

	ftpm_put_be32(t + pos, TPM2_GENERATED_VALUE); pos += 4;
	ftpm_put_be16(t + pos, type); pos += 2;
	pos += ftpm_put_2b(t + pos, signer_name, 34);
	pos += ftpm_put_2b(t + pos, extra, extra_len);
	ftpm_put_be64(t + pos, ftpm_clock_ms(st)); pos += 8;
	ftpm_memset(t + pos, 0, 9); pos += 9;
	ftpm_put_be64(t + pos, 0x0001000000000002ULL); pos += 8;
	return pos;
}

static GL2_VCAVE(6) uint32_t
ftpm_put_ecc_point(uint8_t *dst, const uint8_t x[32], const uint8_t y[32])
{
	ftpm_put_be16(dst, 68);
	ftpm_put_2b(dst + 2, x, 32);
	ftpm_put_2b(dst + 36, y, 32);
	return 70;
}

static __attribute__((noinline)) int
ftpm_sign_ecdsa_out(struct gl2_ftpm_state *st, const uint8_t priv[32],
		    const uint8_t digest[32], uint8_t *dst)
{
	uint8_t hedge[32];

	ftpm_drbg_bytes(st, hedge, 32);
	int rc = ftpm_p256_ecdsa_sign(priv, digest, hedge, dst + 6, dst + 40);

	ftpm_zero(hedge, sizeof(hedge));
	if (rc)
		return rc;
	ftpm_put_be16(dst, TPM2_ALG_ECDSA);
	ftpm_put_be16(dst + 2, TPM2_ALG_SHA256);
	ftpm_put_be16(dst + 4, 32);
	ftpm_put_be16(dst + 38, 32);
	return 0;
}

static int ftpm_consume_ecdsa_scheme(struct ftpm_reader *r)
{
	if (r->left < 2)
		return 0;
	uint16_t scheme = ftpm_get_be16(r->p);

	if (scheme == TPM2_ALG_NULL) {
		r->p += 2;
		r->left -= 2;
		return 1;
	}
	if (scheme == TPM2_ALG_ECDSA && r->left >= 4 &&
	    ftpm_get_be16(r->p + 2) == TPM2_ALG_SHA256) {
		r->p += 4;
		r->left -= 4;
		return 1;
	}
	return 0;
}

/*
 * Verify one parsed TPMS_AUTH_COMMAND against an entity (owner, AK, or loaded
 * object). Returns TPM2_RC_SUCCESS (0) or a TPM2_RC_* error code.
 */
static __attribute__((noinline)) uint32_t
ftpm_verify_auth(struct gl2_ftpm_state *st,
		 const struct gl2_ftpm_ro_view *ro,
		 struct ftpm_auth_req *req,
		 uint32_t cc,
		 const uint8_t cphash[32],
		 const struct gl2_ftpm_obj *obj,
		 int require_cc)
{
	struct ftpm_pub_info info;
	int user_with_auth = 1;
	const uint8_t *exp_auth = NULL;
	uint8_t exp_auth_len = 0;

	if (obj) {
		if (!ftpm_parse_pub(obj->pub, obj->pub_len, 1, &info))
			return TPM2_RC_HANDLE;
		user_with_auth = !!(info.attrs & TPMA_OBJ_USER_WITH_AUTH);
		exp_auth = obj->auth;
		exp_auth_len = obj->auth_len;
	}
	req->auth_len = exp_auth_len;
	if (exp_auth_len)
		ftpm_memcpy(req->auth_val, exp_auth, exp_auth_len);

	int check_pw = 0, check_hmac = 0;

	if (req->handle == TPM2_RS_PW) {
		if (!user_with_auth)
			return TPM2_RC_POLICY_FAIL;
		if (req->nonce_len != 0)
			return TPM2_RC_AUTH_FAIL;
		req->sess = NULL;
		req->want_resp_hmac = 0;
		check_pw = 1;
	} else {
		struct gl2_ftpm_session *s = ftpm_find_session(st, req->handle);

		if (!s || s->saved)
			return (req->handle & 0xff000000U) == TPM2_POLICY_BASE ?
			       TPM2_RC_POLICY_FAIL : TPM2_RC_HANDLE;
		if (req->nonce_len && req->nonce_len < 16)
			return TPM2_RC_AUTH_FAIL;
		req->sess = s;

		if (s->type == FTPM_SESS_HMAC) {
			if (!user_with_auth)
				return TPM2_RC_AUTH_FAIL;
			check_hmac = 1;
		} else {
			if (s->type != FTPM_SESS_POLICY || !(s->bound & FTPM_POL_ACTIVE))
				return TPM2_RC_POLICY_FAIL;
			if (ftpm_stale(s, ro))
				return TPM2_RC_PCR_CHANGED;
			if (!obj || info.policy_len != 32 ||
			    !ftpm_ct_eq(s->digest, info.policy, 32))
				return TPM2_RC_POLICY_FAIL;
			if (require_cc && !s->cmd_code)
				return TPM2_RC_POLICY_FAIL;
			if (s->cmd_code && s->cmd_code != cc)
				return TPM2_RC_POLICY_CC;
			if (s->bound & FTPM_POL_PASSWORD) {
				req->want_resp_hmac = 0;
				check_pw = 1;
			} else if (s->bound & FTPM_POL_AUTH_VALUE) {
				check_hmac = 1;
			} else {
				if (req->hmac_len != 0)
					return TPM2_RC_AUTH_FAIL;
				req->want_resp_hmac = 0;
			}
		}
	}

	if (check_pw) {
		if (req->hmac_len != exp_auth_len ||
		    (exp_auth_len && !ftpm_ct_eq(req->hmac, exp_auth, exp_auth_len)))
			return TPM2_RC_AUTH_FAIL;
	} else if (check_hmac) {
		if (req->hmac_len != 32)
			return TPM2_RC_AUTH_FAIL;
		uint8_t expected[32];

		ftpm_session_auth_hmac(exp_auth, exp_auth_len, cphash,
				       req->nonce_caller, req->nonce_len,
				       req->sess->nonce_tpm, req->sess->nonce_len,
				       req->attrs, expected);
		int ok = ftpm_ct_eq(expected, req->hmac, 32);

		ftpm_zero(expected, sizeof(expected));
		if (!ok)
			return TPM2_RC_AUTH_FAIL;
		req->want_resp_hmac = 1;
	}
	return TPM2_RC_SUCCESS;
}

static int ftpm_split_auth_area(struct ftpm_reader *r, struct ftpm_reader *auth_r)
{
	if (r->left < 4)
		return 0;
	uint32_t auth_sz = ftpm_get_be32(r->p);

	r->p += 4;
	r->left -= 4;
	if (auth_sz < 9 || auth_sz > r->left)
		return 0;
	auth_r->p = r->p;
	auth_r->left = auth_sz;
	r->p += auth_sz;
	r->left -= auth_sz;
	return 1;
}

static __attribute__((noinline)) uint32_t
ftpm_auth_single(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
		 uint32_t cc, const struct gl2_ftpm_obj *obj,
		 const uint8_t *name1, int no_params,
		 struct ftpm_reader *r, struct ftpm_auth_req *auth)
{
	struct ftpm_reader ar;
	uint8_t hname[34], cphash[32];
	uint32_t hname_len;

	if (!ftpm_split_auth_area(r, &ar))
		return no_params ? TPM2_RC_SIZE : TPM2_RC_AUTH_FAIL;
	if (no_params && r->left != 0)
		return TPM2_RC_SIZE;
	if (!ftpm_parse_one_auth(&ar, auth) || ar.left)
		return TPM2_RC_AUTH_FAIL;
	if (obj) {
		ftpm_compute_name(obj->pub, obj->pub_len, hname);
		hname_len = 34;
	} else {
		ftpm_put_be32(hname, TPM2_RH_OWNER);
		hname_len = 4;
	}
	ftpm_compute_cphash(cc, hname, hname_len, name1, name1 ? 34 : 0,
			    r->p, r->left, cphash);
	return ftpm_verify_auth(st, ro, auth, cc, cphash, obj,
				cc == TPM2_CC_OBJECT_CHANGE_AUTH);
}

static __attribute__((noinline)) int
ftpm_get_ecc_pub(struct gl2_ftpm_state *st, uint32_t handle, int allow_ak,
		 int allow_sign, const uint8_t **pub_x, const uint8_t **pub_y,
		 uint8_t *name_out)
{
	if (allow_ak && handle == GL2_FTPM_AK_HANDLE) {
		*pub_x = st->ak_pub_x;
		*pub_y = st->ak_pub_y;
		if (name_out)
			ftpm_memcpy(name_out, st->ak_name, 34);
		return 1;
	}
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, handle);
	struct ftpm_pub_info info;

	if (!obj || !ftpm_kind(obj) ||
	    (obj->kind != FTPM_KIND_ECDH && obj->kind != FTPM_KIND_PRIMARY &&
	     !(allow_sign && obj->kind == FTPM_KIND_SIGNING)) ||
	    !ftpm_parse_pub(obj->pub, obj->pub_len, 1, &info))
		return 0;
	*pub_x = obj->pub + info.ecc_x_off;
	*pub_y = obj->pub + info.ecc_y_off;
	if (name_out)
		ftpm_compute_name(obj->pub, obj->pub_len, name_out);
	return 1;
}

/* Finalize a ST_SESSIONS reply with 1 or 2 TPMS_AUTH_RESPONSE blocks. */
static int ftpm_finish_sess_reply(struct gl2_ftpm_state *st, uint8_t *resp,
				  uint32_t cc, uint32_t param_start, uint32_t param_end,
				  struct ftpm_auth_req *a0, struct ftpm_auth_req *a1)
{
	uint32_t param_len = param_end - param_start;
	uint8_t rphash[32];
	int need_rphash = (a0 && a0->want_resp_hmac) || (a1 && a1->want_resp_hmac);

	ftpm_put_be32(resp + param_start - 4, param_len);
	if (need_rphash) {
		struct ftpm_sha256_ctx ctx;
		uint8_t hdr[8];

		ftpm_put_be32(hdr, TPM2_RC_SUCCESS);
		ftpm_put_be32(hdr + 4, cc);
		ftpm_sha256_init(&ctx);
		ftpm_sha256_update(&ctx, hdr, 8);
		if (param_len)
			ftpm_sha256_update(&ctx, resp + param_start, param_len);
		ftpm_sha256_final(&ctx, rphash);
	}

	uint32_t pos = param_end;
	struct ftpm_auth_req *list[2] = { a0, a1 };

	for (int i = 0; i < 2; i++) {
		struct ftpm_auth_req *a = list[i];

		if (!a)
			continue;
		if (!a->sess) {
			/* TPM2_RS_PW response */
			ftpm_memset(resp + pos, 0, 5);
			resp[pos + 2] = a->attrs;
			pos += 5;
			ftpm_zero(a->auth_val, sizeof(a->auth_val));
			continue;
		}
		struct gl2_ftpm_session *s = a->sess;
		uint8_t new_nonce[32];
		uint8_t nlen = s->nonce_len;

		ftpm_drbg_bytes(st, new_nonce, nlen);
		pos += ftpm_put_2b(resp + pos, new_nonce, nlen);
		resp[pos++] = a->attrs;
		if (a->want_resp_hmac) {
			ftpm_put_be16(resp + pos, 32);
			ftpm_session_auth_hmac(a->auth_val, a->auth_len, rphash,
					       new_nonce, nlen,
					       a->nonce_caller, a->nonce_len,
					       a->attrs, resp + pos + 2);
			pos += 34;
		} else {
			ftpm_put_be16(resp + pos, 0);
			pos += 2;
		}
		if (!a->attrs) {
			ftpm_zero(s, sizeof(*s));
		} else {
			ftpm_memcpy(s->nonce_tpm, new_nonce, nlen);
			if (s->type == FTPM_SESS_POLICY) {
				/* A policy authorizes one command; reset digest/flags. */
				ftpm_zero(s->digest, sizeof(s->digest));
				s->bound = 0;
				s->stale = 0;
				s->pcr_gen = 0;
				s->cmd_code = 0;
			}
		}
		ftpm_zero(new_nonce, sizeof(new_nonce));
		ftpm_zero(a->auth_val, sizeof(a->auth_val));
	}

	if (need_rphash)
		ftpm_zero(rphash, sizeof(rphash));

	ftpm_put_be16(resp, TPM2_ST_SESSIONS);
	ftpm_put_be32(resp + 2, pos);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)pos;
}

static int ftpm_object_public(struct gl2_ftpm_state *st, uint32_t h, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, h);

	if (!ftpm_kind(obj))
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	uint32_t pos = 10;

	pos += ftpm_put_2b(resp + pos, obj->pub, obj->pub_len);
	pos += ftpm_put_name(resp + pos, obj->pub, obj->pub_len);
	ftpm_put_be16(resp + pos, 34);
	ftpm_qualified_name(obj, resp + pos + 2);
	return ftpm_reply_nosess(resp, pos + 36);
}

static __attribute__((noinline)) uint32_t
ftpm_put_ticket(struct gl2_ftpm_state *st, uint8_t *out, uint16_t tag,
		uint32_t hier, const char *label, uint32_t label_len,
		const uint8_t *in, uint32_t in_len)
{
	ftpm_put_be16(out, tag);
	ftpm_put_be32(out + 2, hier);
	if (!label) {
		ftpm_put_be16(out + 6, 0);
		return 8;
	}
	ftpm_put_be16(out + 6, 32);
	ftpm_ticket_mac(st, label, label_len, in, in_len, out + 8);
	return 40;
}

static __attribute__((noinline)) int
ftpm_take_be32_pair(struct ftpm_reader *r, uint8_t a[32], uint8_t b[32])
{
	uint16_t al, bl;
	const uint8_t *ap = ftpm_take_2b(r, &al);
	const uint8_t *bp = ftpm_take_2b(r, &bl);

	return ap && bp && r->left == 0 &&
	       ftpm_pad_be32(ap, al, a) && ftpm_pad_be32(bp, bl, b);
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
	uint8_t input[66];

	ftpm_memcpy(input, data + len + 2, 32);
	ftpm_compute_name(obj->pub, obj->pub_len, input + 32);
	return 2 + len + 34 +
	       ftpm_put_ticket(st, data + len + 34, TPM2_ST_CREATION,
			       TPM2_RH_OWNER, "GL2-CREATION-1", 14,
			       input, sizeof(input));
}

static int
ftpm_create_object(struct gl2_ftpm_state *st, struct gl2_ftpm_obj *obj,
		   const struct gl2_ftpm_obj *parent, struct ftpm_reader r,
		   struct ftpm_auth_req *auth, uint32_t cc, uint8_t *resp)
{
	uint16_t sn, pn;
	const uint8_t *sensitive = ftpm_take_2b(&r, &sn);
	const uint8_t *pub = ftpm_take_2b(&r, &pn);
	uint32_t erc = TPM2_RC_SIZE;

	if (!sensitive || !pub || r.left != 6 || !ftpm_is_all_zero(r.p, 6))
		goto err;

	struct ftpm_reader sr = { sensitive, sn };
	uint16_t uauth_len, data_len;
	const uint8_t *uauth_ptr = ftpm_take_2b(&sr, &uauth_len);
	const uint8_t *data_ptr = ftpm_take_2b(&sr, &data_len);

	if (!uauth_ptr || !data_ptr || sr.left ||
	    uauth_len > GL2_FTPM_AUTH_MAX || data_len > GL2_FTPM_SECRET_MAX)
		goto err;

	struct ftpm_pub_info info;

	if (!ftpm_parse_pub(pub, pn, 0, &info) ||
	    (parent ? (info.kind == FTPM_KIND_PRIMARY) : (info.kind != FTPM_KIND_PRIMARY))) {
		erc = TPM2_RC_ATTRIBUTES;
		goto err;
	}

	int keyed = info.kind == FTPM_KIND_SEALED || info.kind == FTPM_KIND_HMAC;
	int need_data = info.kind == FTPM_KIND_SEALED ||
			(info.kind == FTPM_KIND_HMAC && !(info.attrs & TPMA_OBJ_SENSITIVE_ORIGIN));

	if (need_data ? (data_len == 0) : (data_len != 0)) {
		erc = TPM2_RC_ATTRIBUTES;
		goto err;
	}

	uint32_t out_pub_len = (uint32_t)pn + (keyed ? 32U : 64U);

	if (out_pub_len > GL2_FTPM_PUB_MAX)
		goto err;

	obj->kind = info.kind;
	obj->auth_len = (uint8_t)uauth_len;
	if (uauth_len)
		ftpm_memcpy(obj->auth, uauth_ptr, uauth_len);
	ftpm_memcpy(obj->pub, pub, pn);
	obj->pub_len = (uint8_t)out_pub_len;

	uint8_t seed[32];
	int rc = 0;

	if (parent) {
		ftpm_drbg_bytes(st, seed, 32);
	} else {
		uint8_t label[8] = { 'S', 'R', 'K', '1' };

		ftpm_memcpy(label + 4, pub + 4, 4);
		ftpm_hmac_sha256(st->sk, label, sizeof(label), seed);
	}

	if (keyed) {
		if (data_len) {
			obj->secret_len = (uint8_t)data_len;
			ftpm_memcpy(obj->secret, data_ptr, data_len);
		} else {
			obj->secret_len = 32;
			ftpm_drbg_bytes(st, obj->secret, 32);
		}
		ftpm_put_be16(obj->pub + info.unique_off, 32);
		ftpm_hmac_sha256(seed, obj->secret, obj->secret_len,
				 obj->pub + info.unique_off + 2);
	} else {
		ftpm_put_be16(obj->pub + info.unique_off, 32);
		ftpm_put_be16(obj->pub + info.unique_off + 34, 32);
		rc = ftpm_p256_keygen(seed, obj->secret,
				      obj->pub + info.unique_off + 2,
				      obj->pub + info.unique_off + 36);
		if (parent)
			obj->secret_len = 32;
		else
			ftpm_zero(obj->secret, sizeof(obj->secret));
	}
	ftpm_zero(seed, sizeof(seed));
	if (rc) {
		erc = TPM2_RC_FAILURE;
		goto err;
	}

	uint32_t param_start = parent ? 14U : 18U;
	uint32_t pos = param_start;

	if (parent) {
		ftpm_qualified_name(parent, obj->parent_qn);
		ftpm_put_be16(resp + pos, FTPM_WRAPPED_LEN);
		ftpm_wrap(st, obj, resp + pos + 2, 0);
		pos += 2 + FTPM_WRAPPED_LEN;
	} else {
		ftpm_put_be32(obj->parent_qn, TPM2_RH_OWNER);
		if (!ftpm_install(st, obj, resp)) {
			erc = TPM2_RC_OBJECT_MEMORY;
			goto err;
		}
	}
	pos += ftpm_put_2b(resp + pos, obj->pub, obj->pub_len);
	pos += ftpm_creation(st, obj, parent, resp + pos);
	if (!parent)
		pos += ftpm_put_name(resp + pos, obj->pub, obj->pub_len);
	return ftpm_finish_sess_reply(st, resp, cc, param_start, pos, auth, NULL);
err:
	return ftpm_tpm2_err(resp, erc);
}

static int ftpm_load_child(struct gl2_ftpm_state *st, struct gl2_ftpm_obj *obj,
			   const struct gl2_ftpm_obj *parent, struct ftpm_reader r,
			   struct ftpm_auth_req *auth, uint8_t *resp)
{
	uint16_t priv_len, pub_len;
	const uint8_t *priv = ftpm_take_2b(&r, &priv_len);
	const uint8_t *pub = ftpm_take_2b(&r, &pub_len);
	uint8_t qn[34];

	if (!priv || priv_len != FTPM_WRAPPED_LEN || !pub || r.left)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	ftpm_qualified_name(parent, qn);
	if (!ftpm_unwrap(st, obj, priv, 0) || ftpm_kind(obj) == FTPM_KIND_PRIMARY ||
	    !ftpm_ct_eq(qn, obj->parent_qn, 34) || pub_len != obj->pub_len ||
	    !ftpm_ct_eq(pub, obj->pub, pub_len))
		return ftpm_tpm2_err(resp, TPM2_RC_INTEGRITY);
	if (!ftpm_install(st, obj, resp))
		return ftpm_tpm2_err(resp, TPM2_RC_OBJECT_MEMORY);
	ftpm_put_name(resp + 18, pub, pub_len);
	return ftpm_finish_sess_reply(st, resp, TPM2_CC_LOAD, 18, 54, auth, NULL);
}

static inline struct gl2_ftpm_obj *ftpm_scratch_obj(struct gl2_ftpm_state *st)
{
	_Static_assert(2048U + sizeof(struct gl2_ftpm_obj) <= sizeof(st->scratch_resp),
		       "scratch_resp object workspace overlap");
	return (struct gl2_ftpm_obj *)(void *)(st->scratch_resp + 2048U);
}

static GL2_CLANG_SINGLE int
ftpm_create_load(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
		 uint32_t cc, uint32_t handle, struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_obj *parent = ftpm_find_obj(st, handle);

	if (cc == TPM2_CC_CREATE_PRIMARY ? handle != TPM2_RH_OWNER :
	    ftpm_kind(parent) != FTPM_KIND_PRIMARY)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	struct ftpm_auth_req auth;
	uint32_t arc = ftpm_auth_single(st, ro, cc, parent, NULL, 0, &r, &auth);

	if (arc)
		return ftpm_tpm2_err(resp, arc);

	struct gl2_ftpm_obj *obj = ftpm_scratch_obj(st);

	ftpm_memset(obj, 0, sizeof(*obj));
	int rc = cc == TPM2_CC_LOAD ?
		 ftpm_load_child(st, obj, parent, r, &auth, resp) :
		 ftpm_create_object(st, obj, parent, r, &auth, cc, resp);
	ftpm_zero(obj, sizeof(*obj));
	return rc;
}

static __attribute__((noinline)) uint32_t
ftpm_auth_obj(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
	      uint32_t cc, uint32_t handle, uint8_t want_kind, int no_params,
	      struct ftpm_reader *r, struct ftpm_auth_req *auth,
	      struct gl2_ftpm_obj **obj_out)
{
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, handle);

	if (ftpm_kind(obj) != want_kind)
		return TPM2_RC_HANDLE;
	*obj_out = obj;
	return ftpm_auth_single(st, ro, cc, obj, NULL, no_params, r, auth);
}

/* Only unrestricted child keys can sign. There is no path to the AK. */
static GL2_CLANG_SINGLE int
ftpm_tpm2_sign(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
	       uint32_t handle, struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj;
	struct ftpm_auth_req auth;
	uint32_t arc = ftpm_auth_obj(st, ro, TPM2_CC_SIGN, handle,
				     FTPM_KIND_SIGNING, 0, &r, &auth, &obj);

	if (arc)
		return ftpm_tpm2_err(resp, arc);

	uint16_t size;
	const uint8_t *digest = ftpm_take_2b(&r, &size);

	if (!digest || size != 32 || !ftpm_consume_ecdsa_scheme(&r) ||
	    r.left < 8 || ftpm_get_be16(r.p) != TPM2_ST_HASHCHECK)
		goto err_val;
	uint32_t tk_hier = ftpm_get_be32(r.p + 2);

	r.p += 6;
	r.left -= 6;
	uint16_t tk_dlen;
	const uint8_t *tk_dig = ftpm_take_2b(&r, &tk_dlen);

	if (!tk_dig || r.left != 0)
		goto err_val;
	if (tk_hier == TPM2_RH_NULL) {
		if (tk_dlen != 0)
			goto err_val;
	} else if (tk_hier == TPM2_RH_OWNER) {
		if (tk_dlen != 32)
			goto err_val;
		uint8_t exp[32];

		ftpm_ticket_mac(st, "GL2-HASHCHK-1", 13, digest, 32, exp);
		int ok = ftpm_ct_eq(exp, tk_dig, 32);

		ftpm_zero(exp, sizeof(exp));
		if (!ok)
			goto err_val;
	} else {
		goto err_val;
	}

	if (ftpm_sign_ecdsa_out(st, obj->secret, digest, resp + 14))
		return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);
	return ftpm_finish_sess_reply(st, resp, TPM2_CC_SIGN, 14, 86, &auth, NULL);
err_val:
	return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
}

static int
ftpm_tpm2_hmac(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
	       uint32_t handle, struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj;
	struct ftpm_auth_req auth;
	uint32_t arc = ftpm_auth_obj(st, ro, TPM2_CC_HMAC, handle,
				     FTPM_KIND_HMAC, 0, &r, &auth, &obj);

	if (arc)
		return ftpm_tpm2_err(resp, arc);

	uint16_t blen;
	const uint8_t *buf = ftpm_take_2b(&r, &blen);

	if (!buf || r.left != 2)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	uint16_t alg = ftpm_get_be16(r.p);

	if (alg != TPM2_ALG_NULL && alg != TPM2_ALG_SHA256)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	ftpm_put_be16(resp + 14, 32);
	ftpm_hmac_sha256_var(obj->secret, obj->secret_len, buf, blen, resp + 16);
	return ftpm_finish_sess_reply(st, resp, TPM2_CC_HMAC, 14, 48, &auth, NULL);
}

static GL2_CLANG_SINGLE int
ftpm_tpm2_ecdh_keygen(struct gl2_ftpm_state *st, uint32_t handle,
		      struct ftpm_reader r, uint8_t *resp)
{
	if (r.left != 0)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	const uint8_t *px, *py;

	if (!ftpm_get_ecc_pub(st, handle, 0, 0, &px, &py, NULL))
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint8_t w[4][32], pub_x[32], pub_y[32];

	ftpm_drbg_bytes(st, w[0], 32);
	int rc = ftpm_p256_keygen(w[0], w[1], pub_x, pub_y);

	if (!rc)
		rc = ftpm_p256_ecdh(w[1], px, py, w[2], w[3]);
	if (rc) {
		ftpm_zero(w, sizeof(w));
		return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);
	}

	uint32_t pos = 10;

	pos += ftpm_put_ecc_point(resp + pos, w[2], w[3]);
	pos += ftpm_put_ecc_point(resp + pos, pub_x, pub_y);
	ftpm_zero(w, sizeof(w));
	return ftpm_reply_nosess(resp, pos);
}

static GL2_CLANG_SINGLE int
ftpm_tpm2_ecdh_zgen(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
		    uint32_t handle, struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj;
	struct ftpm_auth_req auth;
	uint32_t arc = ftpm_auth_obj(st, ro, TPM2_CC_ECDH_ZGEN, handle,
				     FTPM_KIND_ECDH, 0, &r, &auth, &obj);

	if (arc)
		return ftpm_tpm2_err(resp, arc);

	uint16_t pt_len;
	const uint8_t *pt = ftpm_take_2b(&r, &pt_len);

	if (!pt || r.left != 0)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);

	struct ftpm_reader pr = { pt, pt_len };
	uint8_t px[32], py[32];

	if (!ftpm_take_be32_pair(&pr, px, py))
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	uint8_t z[2][32];
	int rc = ftpm_p256_ecdh(obj->secret, px, py, z[0], z[1]);

	if (rc) {
		ftpm_zero(z, sizeof(z));
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	}

	uint32_t pos = 14 + ftpm_put_ecc_point(resp + 14, z[0], z[1]);

	ftpm_zero(z, sizeof(z));
	return ftpm_finish_sess_reply(st, resp, TPM2_CC_ECDH_ZGEN, 14, pos, &auth, NULL);
}

static GL2_CLANG_SINGLE int
ftpm_tpm2_object_change_auth(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
			     uint32_t obj_h, uint32_t parent_h, struct ftpm_reader r,
			     uint8_t *resp)
{
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, obj_h);
	struct gl2_ftpm_obj *parent = ftpm_find_obj(st, parent_h);

	if (!ftpm_kind(obj) || obj->kind == FTPM_KIND_PRIMARY ||
	    ftpm_kind(parent) != FTPM_KIND_PRIMARY)
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint8_t pqn[34], pname[34];

	ftpm_qualified_name(parent, pqn);
	if (!ftpm_ct_eq(pqn, obj->parent_qn, 34))
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	struct ftpm_auth_req auth;

	ftpm_compute_name(parent->pub, parent->pub_len, pname);
	uint32_t arc = ftpm_auth_single(st, ro, TPM2_CC_OBJECT_CHANGE_AUTH,
					obj, pname, 0, &r, &auth);
	if (arc)
		return ftpm_tpm2_err(resp, arc);

	uint16_t new_len;
	const uint8_t *new_auth = ftpm_take_2b(&r, &new_len);

	if (!new_auth || new_len > GL2_FTPM_AUTH_MAX || r.left != 0)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);

	uint8_t saved_auth[GL2_FTPM_AUTH_MAX];
	uint8_t saved_len = obj->auth_len;

	ftpm_memcpy(saved_auth, obj->auth, sizeof(saved_auth));
	ftpm_zero(obj->auth, sizeof(obj->auth));
	obj->auth_len = (uint8_t)new_len;
	if (new_len)
		ftpm_memcpy(obj->auth, new_auth, new_len);

	ftpm_put_be16(resp + 14, FTPM_WRAPPED_LEN);
	ftpm_wrap(st, obj, resp + 16, 0);

	ftpm_memcpy(obj->auth, saved_auth, sizeof(saved_auth));
	obj->auth_len = saved_len;
	ftpm_zero(saved_auth, sizeof(saved_auth));
	return ftpm_finish_sess_reply(st, resp, TPM2_CC_OBJECT_CHANGE_AUTH,
				      14, 16 + FTPM_WRAPPED_LEN, &auth, NULL);
}

static __attribute__((noinline)) uint32_t
ftpm_certify_prep(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
		  struct gl2_ftpm_obj *obj, struct gl2_ftpm_obj *signer,
		  int use_ak, struct ftpm_reader r,
		  struct ftpm_auth_req *auth_obj,
		  struct ftpm_auth_req *auth_sign,
		  uint8_t *resp, uint32_t *pos_out, uint8_t digest_out[32])
{
	struct ftpm_reader ar;
	uint8_t oname[34], sname[34];
	uint32_t erc;

	if (!ftpm_split_auth_area(&r, &ar) ||
	    !ftpm_parse_one_auth(&ar, auth_obj) ||
	    !ftpm_parse_one_auth(&ar, auth_sign) || ar.left)
		return TPM2_RC_AUTH_FAIL;

	ftpm_compute_name(obj->pub, obj->pub_len, oname);
	if (use_ak)
		ftpm_memcpy(sname, st->ak_name, 34);
	else
		ftpm_compute_name(signer->pub, signer->pub_len, sname);

	ftpm_compute_cphash(TPM2_CC_CERTIFY, oname, 34, sname, 34,
			    r.p, r.left, digest_out);

	if ((erc = ftpm_verify_auth(st, ro, auth_obj, TPM2_CC_CERTIFY, digest_out, obj, 1)) ||
	    (erc = ftpm_verify_auth(st, ro, auth_sign, TPM2_CC_CERTIFY, digest_out, signer, 0)))
		return erc;
	if (auth_obj->sess && auth_obj->sess == auth_sign->sess)
		return (auth_obj->sess->type == FTPM_SESS_POLICY) ?
		       TPM2_RC_POLICY_FAIL : TPM2_RC_AUTH_FAIL;

	uint16_t qlen;
	const uint8_t *qdata = ftpm_take_2b(&r, &qlen);

	if (!qdata || qlen > 64)
		return TPM2_RC_SIZE;
	if (!ftpm_consume_ecdsa_scheme(&r) || r.left != 0)
		return TPM2_RC_VALUE;

	/* Marshal TPMS_ATTEST directly into resp + 16 */
	uint8_t *t = resp + 16;

	if (!use_ak)
		ftpm_qualified_name(signer, sname);
	uint32_t tpos = ftpm_put_attest_hdr(st, t, TPM2_ST_ATTEST_CERTIFY,
					    sname, qdata, qlen);
	/* TPMS_CERTIFY_INFO: name (TPM2B_NAME) + qualifiedName (TPM2B_NAME) */
	tpos += ftpm_put_2b(t + tpos, oname, 34);
	ftpm_qualified_name(obj, sname);
	tpos += ftpm_put_2b(t + tpos, sname, 34);

	ftpm_put_be16(resp + 14, (uint16_t)tpos);
	*pos_out = 16 + tpos;
	ftpm_sha256_once(t, tpos, digest_out);
	return 0;
}

/*
 * Certify a loaded SSO object under either the resident AK (0x80000000) or a
 * loaded signing key. Produces a domain-separated TPM2_ST_ATTEST_CERTIFY
 * (0x8017) TPMS_ATTEST structure signed with ECDSA-P256-SHA256.
 */
static GL2_CLANG_SINGLE int
ftpm_tpm2_certify(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
		  uint32_t obj_h, uint32_t sign_h, struct ftpm_reader r,
		  uint8_t *resp)
{
	struct gl2_ftpm_obj *obj = ftpm_find_obj(st, obj_h);
	struct gl2_ftpm_obj *signer = NULL;
	int use_ak = (sign_h == GL2_FTPM_AK_HANDLE);
	uint32_t erc = TPM2_RC_HANDLE;

	if (!ftpm_kind(obj))
		goto err;
	if (!use_ak) {
		signer = ftpm_find_obj(st, sign_h);
		if (ftpm_kind(signer) != FTPM_KIND_SIGNING)
			goto err;
	}

	struct ftpm_auth_req auth_obj, auth_sign;
	uint8_t digest[32];
	uint32_t pos = 0;

	erc = ftpm_certify_prep(st, ro, obj, signer, use_ak, r,
				&auth_obj, &auth_sign, resp, &pos, digest);
	if (erc)
		goto err;

	int rc = ftpm_sign_ecdsa_out(st, use_ak ? st->ak_priv : signer->secret,
				     digest, resp + pos);
	ftpm_zero(digest, sizeof(digest));
	if (rc) {
		erc = TPM2_RC_FAILURE;
		goto err;
	}
	pos += 72;

	return ftpm_finish_sess_reply(st, resp, TPM2_CC_CERTIFY, 14, pos,
				      &auth_obj, &auth_sign);
err:
	return ftpm_tpm2_err(resp, erc);
}

static int
ftpm_tpm2_hash(struct gl2_ftpm_state *st, struct ftpm_reader r, uint8_t *resp)
{
	uint16_t dlen;
	const uint8_t *data = ftpm_take_2b(&r, &dlen);

	if (!data || r.left != 6)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	uint16_t alg = ftpm_get_be16(r.p);
	uint32_t hier = ftpm_get_be32(r.p + 2);

	if (alg != TPM2_ALG_SHA256 || (hier != TPM2_RH_NULL && hier != TPM2_RH_OWNER))
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	uint8_t digest[32];

	ftpm_sha256_once(data, dlen, digest);
	uint32_t pos = 10 + ftpm_put_2b(resp + 10, digest, 32);
	int valid_tk = hier == TPM2_RH_OWNER &&
		       !(dlen >= 4 && ftpm_get_be32(data) == TPM2_GENERATED_VALUE);

	pos += ftpm_put_ticket(st, resp + pos, TPM2_ST_HASHCHECK,
			       valid_tk ? TPM2_RH_OWNER : TPM2_RH_NULL,
			       valid_tk ? "GL2-HASHCHK-1" : NULL, 13,
			       digest, 32);
	return ftpm_reply_nosess(resp, pos);
}

static GL2_CLANG_SINGLE int
ftpm_tpm2_verify_sig(struct gl2_ftpm_state *st, uint32_t handle,
		     struct ftpm_reader r, uint8_t *resp)
{
	const uint8_t *pub_x, *pub_y;
	uint8_t key_name[34];

	if (!ftpm_get_ecc_pub(st, handle, 1, 1, &pub_x, &pub_y, key_name))
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);

	uint16_t dlen;
	const uint8_t *digest = ftpm_take_2b(&r, &dlen);

	if (!digest || dlen != 32 || r.left < 4)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	if (ftpm_get_be16(r.p) != TPM2_ALG_ECDSA ||
	    ftpm_get_be16(r.p + 2) != TPM2_ALG_SHA256)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);
	r.p += 4;
	r.left -= 4;

	uint8_t rb[32], sb[32];

	if (!ftpm_take_be32_pair(&r, rb, sb) ||
	    ftpm_p256_ecdsa_verify(pub_x, pub_y, digest, rb, sb) != 0)
		return ftpm_tpm2_err(resp, TPM2_RC_SIGNATURE);

	uint8_t input[66];

	ftpm_memcpy(input, digest, 32);
	ftpm_memcpy(input + 32, key_name, 34);
	return ftpm_reply_nosess(resp,
				 10 + ftpm_put_ticket(st, resp + 10,
						      TPM2_ST_VERIFIED,
						      TPM2_RH_OWNER,
						      "GL2-VERIFIED-1", 14,
						      input, sizeof(input)));
}

static int ftpm_start_session(struct gl2_ftpm_state *st, const uint8_t *cmd,
			      uint32_t len, uint8_t *resp)
{
	uint32_t erc = TPM2_RC_HANDLE;

	if (len < 27 || ftpm_get_be32(cmd + 10) != TPM2_RH_NULL ||
	    ftpm_get_be32(cmd + 14) != TPM2_RH_NULL)
		goto err;
	uint16_t n = ftpm_get_be16(cmd + 18);

	if (n < 16 || n > 32 || len != 27U + n) {
		erc = TPM2_RC_SIZE;
		goto err;
	}
	const uint8_t *p = cmd + 20 + n;
	uint8_t stype = p[2] == TPM2_SE_HMAC ? FTPM_SESS_HMAC :
			p[2] == TPM2_SE_POLICY ? FTPM_SESS_POLICY :
			p[2] == TPM2_SE_TRIAL ? FTPM_SESS_TRIAL : 0;

	if (!stype || ftpm_get_be16(p) ||
	    ftpm_get_be16(p + 3) != TPM2_ALG_NULL ||
	    ftpm_get_be16(p + 5) != TPM2_ALG_SHA256) {
		erc = TPM2_RC_VALUE;
		goto err;
	}

	for (uint32_t i = 0; i < GL2_FTPM_MAX_SESSIONS; i++) {
		struct gl2_ftpm_session *s = &st->sessions[i];

		if (s->type)
			continue;
		ftpm_zero(s, sizeof(*s));
		s->type = stype;
		s->nonce_len = (uint8_t)n;
		ftpm_drbg_bytes(st, s->nonce_tpm, n);
		ftpm_put_be32(resp + 10, ftpm_session_live_handle(st, i));
		return ftpm_reply_nosess(resp, 14 + ftpm_put_2b(resp + 14, s->nonce_tpm, n));
	}
	erc = TPM2_RC_SESSION_MEMORY;
err:
	return ftpm_tpm2_err(resp, erc);
}

static GL2_VCAVE(4) void
ftpm_hash_pcrs_raw(const struct gl2_ftpm_state *st, uint32_t mask,
		   uint8_t out[32])
{
	struct ftpm_sha256_ctx ctx;

	ftpm_sha256_init(&ctx);
	for (uint32_t p = 0; p < GL2_FTPM_PCR_COUNT; p++) {
		if (mask & (1U << p))
			ftpm_sha256_update(&ctx, st->pcrs[p], 32);
	}
	ftpm_sha256_final(&ctx, out);
}

static __attribute__((noinline)) void
ftpm_policy_extend(struct gl2_ftpm_session *sess, uint32_t cc,
		   const uint8_t *d1, uint32_t l1,
		   const uint8_t *d2, uint32_t l2)
{
	struct ftpm_sha256_ctx ctx;
	uint8_t cc_be[4];

	ftpm_put_be32(cc_be, cc);
	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, sess->digest, 32);
	ftpm_sha256_update(&ctx, cc_be, 4);
	if (l1)
		ftpm_sha256_update(&ctx, d1, l1);
	if (l2)
		ftpm_sha256_update(&ctx, d2, l2);
	ftpm_sha256_final(&ctx, sess->digest);
}

static int
ftpm_policy(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
	    uint32_t cc, uint32_t h, struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_session *sess = ftpm_find_session(st, h);
	uint32_t erc = TPM2_RC_VALUE;

	if (!sess || sess->saved ||
	    (sess->type != FTPM_SESS_POLICY && sess->type != FTPM_SESS_TRIAL)) {
		erc = TPM2_RC_HANDLE;
		goto err;
	}

	if (cc == TPM2_CC_POLICY_GET_DIGEST) {
		if (r.left) {
			erc = TPM2_RC_SIZE;
			goto err;
		}
		return ftpm_reply_nosess(resp, 10 + ftpm_put_2b(resp + 10, sess->digest, 32));
	}
	if (ftpm_stale(sess, ro)) {
		erc = TPM2_RC_PCR_CHANGED;
		goto err;
	}

	if (cc == TPM2_CC_POLICY_AUTH_VALUE || cc == TPM2_CC_POLICY_PASSWORD) {
		if (r.left) {
			erc = TPM2_RC_SIZE;
			goto err;
		}
		/* Per TCG Part 3 s23.18, PolicyPassword extends with CC_PolicyAuthValue. */
		ftpm_policy_extend(sess, TPM2_CC_POLICY_AUTH_VALUE, NULL, 0, NULL, 0);
		sess->bound = (uint8_t)((sess->bound & ~(FTPM_POL_AUTH_VALUE | FTPM_POL_PASSWORD)) |
					(cc == TPM2_CC_POLICY_AUTH_VALUE ?
					 FTPM_POL_AUTH_VALUE : FTPM_POL_PASSWORD));
	} else if (cc == TPM2_CC_POLICY_COMMAND_CODE) {
		if (r.left != 4) {
			erc = TPM2_RC_SIZE;
			goto err;
		}
		uint32_t code = ftpm_get_be32(r.p);

		if (sess->cmd_code && sess->cmd_code != code) {
			erc = TPM2_RC_POLICY_CC;
			goto err;
		}
		sess->cmd_code = code;
		ftpm_policy_extend(sess, TPM2_CC_POLICY_COMMAND_CODE, r.p, 4, NULL, 0);
	} else if (cc == TPM2_CC_POLICY_OR) {
		if (r.left < 4) {
			erc = TPM2_RC_SIZE;
			goto err;
		}
		uint32_t cnt = ftpm_get_be32(r.p);

		r.p += 4;
		r.left -= 4;
		if (cnt < 2 || cnt > 8)
			goto err;

		/* TCG Part 3 s23.8: policyDigest = H(0^32 || CC_PolicyOR || d[0..cnt-1]) */
		struct ftpm_sha256_ctx ctx;
		uint8_t hdr[36];
		int matched = 0;

		ftpm_memset(hdr, 0, 32);
		ftpm_put_be32(hdr + 32, TPM2_CC_POLICY_OR);
		ftpm_sha256_init(&ctx);
		ftpm_sha256_update(&ctx, hdr, sizeof(hdr));
		for (uint32_t i = 0; i < cnt; i++) {
			uint16_t dl;
			const uint8_t *d = ftpm_take_2b(&r, &dl);

			if (!d || dl != 32)
				goto err;
			if (ftpm_ct_eq(sess->digest, d, 32))
				matched = 1;
			ftpm_sha256_update(&ctx, d, 32);
		}
		if (r.left != 0) {
			erc = TPM2_RC_SIZE;
			goto err;
		}
		if (sess->type != FTPM_SESS_TRIAL && !matched)
			goto err;
		ftpm_sha256_final(&ctx, sess->digest);
	} else {
		/* TPM2_CC_POLICY_PCR */
		uint16_t n;
		const uint8_t *exp_digest = ftpm_take_2b(&r, &n);

		if (!exp_digest || (n && n != 32) || r.left != 10 ||
		    ftpm_get_be32(r.p) != 1 || ftpm_get_be16(r.p + 4) != TPM2_ALG_SHA256 ||
		    r.p[6] != 3 || ftpm_is_all_zero(r.p + 7, 3))
			goto err;
		const uint8_t *pcr_mask = r.p + 7;
		uint32_t mask_bits = (uint32_t)pcr_mask[0] |
				     ((uint32_t)pcr_mask[1] << 8) |
				     ((uint32_t)pcr_mask[2] << 16);
		uint8_t live_pcr_digest[32];

		ftpm_hash_pcrs_raw(st, mask_bits, live_pcr_digest);

		const uint8_t *used_digest = live_pcr_digest;

		if (n) {
			if (sess->type == FTPM_SESS_TRIAL)
				used_digest = exp_digest;
			else if (!ftpm_ct_eq(exp_digest, live_pcr_digest, 32))
				goto err;
		}

		ftpm_policy_extend(sess, TPM2_CC_POLICY_PCR, r.p, r.left, used_digest, 32);
		sess->bound |= FTPM_POL_PCR;
		sess->pcr_gen = ro->pcr_gen;
	}
	sess->bound |= FTPM_POL_ACTIVE;
	return ftpm_reply_nosess(resp, 10);
err:
	return ftpm_tpm2_err(resp, erc);
}

static int
ftpm_tpm2_unseal(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
		 uint32_t handle, struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_obj *obj;
	struct ftpm_auth_req auth;
	uint32_t arc = ftpm_auth_obj(st, ro, TPM2_CC_UNSEAL, handle,
				     FTPM_KIND_SEALED, 1, &r, &auth, &obj);

	if (arc)
		return ftpm_tpm2_err(resp, arc);

	uint32_t end = 14 + ftpm_put_2b(resp + 14, obj->secret, obj->secret_len);

	return ftpm_finish_sess_reply(st, resp, TPM2_CC_UNSEAL, 14, end, &auth, NULL);
}

/*
 * Saved sessions stay allocated. The caller gets a one-use authenticated
 * reference, never a serialized policy digest or PCR generation. Object
 * contexts can be reloaded repeatedly but confer no policy authorization.
 */
static GL2_VCAVE(7) void ftpm_session_mac(struct gl2_ftpm_state *st, const uint8_t *header, uint8_t mac[32])
{
	ftpm_ticket_mac(st, "GL2-SESSION-1", 13, header, FTPM_CTX_HEADER, mac);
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
	return ftpm_reply_nosess(resp, 10 + FTPM_CTX_HEADER + size);
}

static GL2_CLANG_SINGLE int
ftpm_context_load(struct gl2_ftpm_state *st, const uint8_t *ctx, uint32_t len, uint8_t *resp)
{
	if (len < FTPM_CTX_HEADER || ftpm_get_be16(ctx + 16) != len - FTPM_CTX_HEADER)
		return ftpm_tpm2_err(resp, TPM2_RC_SIZE);
	uint32_t h = ftpm_get_be32(ctx + 8);
	uint32_t hierarchy = ftpm_get_be32(ctx + 12);

	if (h == 0x80000000U && hierarchy == TPM2_RH_OWNER &&
	    len == FTPM_CTX_HEADER + FTPM_WRAPPED_LEN) {
		struct gl2_ftpm_obj *obj = ftpm_scratch_obj(st);
		int ok = ftpm_unwrap(st, obj, ctx, FTPM_CTX_HEADER);
		int installed = ok && ftpm_install(st, obj, resp);

		ftpm_zero(obj, sizeof(*obj));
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
	return ftpm_reply_nosess(resp, 14);
}

static int
ftpm_tpm2_evict_control(struct gl2_ftpm_state *st, const struct gl2_ftpm_ro_view *ro,
			uint32_t auth_h, uint32_t obj_h,
			struct ftpm_reader r, uint8_t *resp)
{
	struct gl2_ftpm_obj *src_obj = ftpm_find_obj(st, obj_h);
	uint32_t erc = TPM2_RC_HANDLE;

	if (auth_h != TPM2_RH_OWNER || !ftpm_kind(src_obj))
		goto err;

	uint8_t obj_name[34];

	ftpm_compute_name(src_obj->pub, src_obj->pub_len, obj_name);
	struct ftpm_auth_req auth;

	erc = ftpm_auth_single(st, ro, TPM2_CC_EVICT_CONTROL, NULL,
			       obj_name, 0, &r, &auth);
	if (erc)
		goto err;
	if (r.left != 4) {
		erc = TPM2_RC_SIZE;
		goto err;
	}

	uint32_t ph = ftpm_get_be32(r.p);

	if (ph < GL2_FTPM_PERSIST_BASE ||
	    ph >= GL2_FTPM_PERSIST_BASE + GL2_FTPM_MAX_PERSIST) {
		erc = TPM2_RC_HANDLE;
		goto err;
	}

	struct gl2_ftpm_persist *slot = &st->persist[ph - GL2_FTPM_PERSIST_BASE];

	if ((obj_h & 0xff000000U) == GL2_FTPM_PERSIST_BASE) {
		if (obj_h != ph || !slot->used || slot->handle != ph) {
			erc = TPM2_RC_HANDLE;
			goto err;
		}
		ftpm_zero(slot, sizeof(*slot));
	} else {
		if (slot->used) {
			erc = TPM2_RC_NV_DEFINED;
			goto err;
		}
		slot->handle = ph;
		slot->used = 1U;
		ftpm_memcpy(&slot->obj, src_obj, sizeof(slot->obj));
	}

	return ftpm_finish_sess_reply(st, resp, TPM2_CC_EVICT_CONTROL, 14, 14, &auth, NULL);
err:
	return ftpm_tpm2_err(resp, erc);
}

static int ftpm_flush(struct gl2_ftpm_state *st, uint32_t h, uint8_t *resp)
{
	/* FlushContext only operates on transient objects (0x80xxxxxx) and sessions. */
	struct gl2_ftpm_obj *obj = ftpm_find_transient_obj(st, h);
	struct gl2_ftpm_session *s = ftpm_find_session(st, h);

	/* A saved policy session may also be flushed by the 0x02 handle GetCapability lists. */
	if (!s && (h & 0xff000000U) == TPM2_SAVED_BASE) {
		uint32_t idx = h & 0x00ffffffU;

		if (idx < GL2_FTPM_MAX_SESSIONS && st->sessions[idx].type &&
		    st->sessions[idx].saved)
			s = &st->sessions[idx];
	}
	if (obj)
		ftpm_zero(obj, sizeof(*obj));
	else if (s)
		ftpm_zero(s, sizeof(*s));
	else
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	return ftpm_reply_nosess(resp, 10);
}

#endif
