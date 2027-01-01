// SPDX-License-Identifier: GPL-2.0-only
/* Use the same client against the host mailbox or the Linux resource manager. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <tss2/tss2_esys.h>

#ifdef GL2_TEST_DEVICE
#include <tss2/tss2_tctildr.h>
#else
extern size_t test_submit(const uint8_t *cmd, size_t n, uint8_t *reply);
static uint8_t reply[4096];
static size_t pending;

static TSS2_RC transmit(TSS2_TCTI_CONTEXT *ctx, size_t n, const uint8_t *cmd)
{
	(void)ctx;
	assert(!pending && n <= sizeof(reply));
	pending = test_submit(cmd, n, reply);
	return TSS2_RC_SUCCESS;
}

static TSS2_RC receive(TSS2_TCTI_CONTEXT *ctx, size_t *n, uint8_t *buf, int32_t timeout)
{
	(void)ctx;
	(void)timeout;
	assert(pending);
	if (buf) {
		assert(*n >= pending);
		memcpy(buf, reply, pending);
	}
	*n = pending;
	if (buf)
		pending = 0;
	return TSS2_RC_SUCCESS;
}

#endif

#define NONE ESYS_TR_NONE
#define PW ESYS_TR_PASSWORD, NONE, NONE
#define CHECK(call) do { \
		TSS2_RC rc = (call); \
		if (rc) \
			fprintf(stderr, "%s returned %#x\n", #call, rc); \
		assert(!rc); \
	} while (0)

static ESYS_TR start_pcr_policy(ESYS_CONTEXT *ctx, TPM2_SE type)
{
	ESYS_TR session;
	TPMT_SYM_DEF sym = { .algorithm = TPM2_ALG_NULL };
	TPML_PCR_SELECTION sel = {
		.count = 1,
		.pcrSelections = {{ .hash = TPM2_ALG_SHA256, .sizeofSelect = 3,
				     .pcrSelect = {0x81, 0, 0} }},
	};
	TPM2B_DIGEST live = {0};

	CHECK(Esys_StartAuthSession(ctx, NONE, NONE, NONE, NONE, NONE, NULL, type,
				    &sym, TPM2_ALG_SHA256, &session));
	CHECK(Esys_PolicyPCR(ctx, session, NONE, NONE, NONE, &live, &sel));
	return session;
}

static ESYS_TR start_hmac_session(ESYS_CONTEXT *ctx)
{
	ESYS_TR session;
	TPMT_SYM_DEF sym = { .algorithm = TPM2_ALG_NULL };

	CHECK(Esys_StartAuthSession(ctx, NONE, NONE, NONE, NONE, NONE, NULL,
				    TPM2_SE_HMAC, &sym, TPM2_ALG_SHA256, &session));
	return session;
}

static void exercise_capabilities(ESYS_CONTEXT *ctx)
{
	TPM2B_MAX_BUFFER *test_data = NULL;
	TPM2_RC test_rc = 1;

	CHECK(Esys_GetTestResult(ctx, NONE, NONE, NONE, &test_data, &test_rc));
	assert(test_rc == TPM2_RC_SUCCESS && test_data->size == 0);
	Esys_Free(test_data);

	TPMI_YES_NO more = 0;
	TPMS_CAPABILITY_DATA *cap = NULL;

	CHECK(Esys_GetCapability(ctx, NONE, NONE, NONE, TPM2_CAP_COMMANDS,
				 0, 64, &more, &cap));
	assert(cap->data.command.count == 32);
	Esys_Free(cap);

	CHECK(Esys_GetCapability(ctx, NONE, NONE, NONE, TPM2_CAP_ECC_CURVES,
				 0, 8, &more, &cap));
	assert(cap->data.eccCurves.count == 1 &&
	       cap->data.eccCurves.eccCurves[0] == TPM2_ECC_NIST_P256);
	Esys_Free(cap);
}

static void exercise_sso_signing_certify(ESYS_CONTEXT *ctx, ESYS_TR primary,
					 int use_resident_ak)
{
	TPM2B_SENSITIVE_CREATE sens = { .sensitive = {
		.userAuth = { .size = 10, .buffer = "sso-pin-01" },
	} };
	TPM2B_DATA outside = {0};
	TPML_PCR_SELECTION sel = {0};
	TPM2B_PUBLIC tmpl = { .publicArea = {
		.type = TPM2_ALG_ECC,
		.nameAlg = TPM2_ALG_SHA256,
		.objectAttributes = TPMA_OBJECT_FIXEDTPM | TPMA_OBJECT_FIXEDPARENT |
			TPMA_OBJECT_SENSITIVEDATAORIGIN | TPMA_OBJECT_USERWITHAUTH |
			TPMA_OBJECT_SIGN_ENCRYPT,
		.parameters.eccDetail = {
			.symmetric.algorithm = TPM2_ALG_NULL,
			.scheme = { .scheme = TPM2_ALG_ECDSA,
				    .details.ecdsa.hashAlg = TPM2_ALG_SHA256 },
			.curveID = TPM2_ECC_NIST_P256,
			.kdf.scheme = TPM2_ALG_NULL,
		},
	} };
	TPM2B_PRIVATE *priv = NULL;
	TPM2B_PUBLIC *pub = NULL;
	ESYS_TR sign_key = NONE;

	CHECK(Esys_Create(ctx, primary, PW, &sens, &tmpl, &outside, &sel,
			  &priv, &pub, NULL, NULL, NULL));
	CHECK(Esys_Load(ctx, primary, PW, priv, pub, &sign_key));
	Esys_Free(priv);
	Esys_Free(pub);

	/* Wrong PIN must fail before setting the right auth on sign_key */
	TPM2B_AUTH bad_pin = { .size = 9, .buffer = "wrong-pin" };
	TPM2B_MAX_BUFFER msg = { .size = 19, .buffer = "sso-oidc-token-2026" };
	TPM2B_DIGEST *hash_out = NULL;
	TPMT_TK_HASHCHECK *hash_tk = NULL;

	CHECK(Esys_Hash(ctx, NONE, NONE, NONE, &msg, TPM2_ALG_SHA256,
			ESYS_TR_RH_OWNER, &hash_out, &hash_tk));
	assert(hash_out->size == 32 && hash_tk->tag == TPM2_ST_HASHCHECK);

	TPMT_SIG_SCHEME null_scheme = { .scheme = TPM2_ALG_NULL };
	TPMT_SIGNATURE *sig = NULL;

	CHECK(Esys_TR_SetAuth(ctx, sign_key, &bad_pin));
	assert(Esys_Sign(ctx, sign_key, PW, hash_out, &null_scheme, hash_tk, &sig) != 0);

	/* Set real PIN and sign via an unsalted TPM2_SE_HMAC session */
	CHECK(Esys_TR_SetAuth(ctx, sign_key, &sens.sensitive.userAuth));
	ESYS_TR hmac_sess = start_hmac_session(ctx);

	CHECK(Esys_Sign(ctx, sign_key, hmac_sess, NONE, NONE,
			hash_out, &null_scheme, hash_tk, &sig));
	assert(sig->sigAlg == TPM2_ALG_ECDSA &&
	       sig->signature.ecdsa.signatureR.size == 32 &&
	       sig->signature.ecdsa.signatureS.size == 32);

	/* Verify the ECDSA signature in-TPM */
	TPMT_TK_VERIFIED *ver_tk = NULL;

	CHECK(Esys_VerifySignature(ctx, sign_key, NONE, NONE, NONE,
				   hash_out, sig, &ver_tk));
	assert(ver_tk->tag == TPM2_ST_VERIFIED);
	Esys_Free(ver_tk);

	/* Tampered signature must fail VerifySignature */
	sig->signature.ecdsa.signatureS.buffer[0] ^= 1;
	assert(Esys_VerifySignature(ctx, sign_key, NONE, NONE, NONE,
				    hash_out, sig, &ver_tk) != 0);
	Esys_Free(sig);
	Esys_Free(hash_out);
	Esys_Free(hash_tk);

	/* Certify the SSO signing key under a loaded signing key (works on both
	 * /dev/tpmrm0 and /dev/tpm0).
	 */
	TPM2B_SENSITIVE_CREATE cert_sens = {0};
	ESYS_TR cert_key = NONE;

	CHECK(Esys_Create(ctx, primary, PW, &cert_sens, &tmpl, &outside, &sel,
			  &priv, &pub, NULL, NULL, NULL));
	CHECK(Esys_Load(ctx, primary, PW, priv, pub, &cert_key));
	Esys_Free(priv);
	Esys_Free(pub);

	TPM2B_DATA qdata = { .size = 16, .buffer = "idp-nonce-m4-sso" };
	TPM2B_ATTEST *cert_info = NULL;
	TPMT_SIGNATURE *cert_sig = NULL;

	/* Duplicate HMAC session handle across objectHandle and signHandle must
	 * fail closed without wiping or corrupting hmac_sess.
	 */
	assert(Esys_Certify(ctx, sign_key, cert_key, hmac_sess, hmac_sess, NONE,
			    &qdata, &null_scheme, &cert_info, &cert_sig) != 0);

	CHECK(Esys_Certify(ctx, sign_key, cert_key, hmac_sess, ESYS_TR_PASSWORD, NONE,
			   &qdata, &null_scheme, &cert_info, &cert_sig));
	assert(cert_info->size > 140 &&
	       cert_info->attestationData[4] == 0x80 &&
	       cert_info->attestationData[5] == 0x17); /* TPM2_ST_ATTEST_CERTIFY */

	TPM2B_MAX_BUFFER att_buf = { .size = cert_info->size };

	memcpy(att_buf.buffer, cert_info->attestationData, cert_info->size);
	CHECK(Esys_Hash(ctx, NONE, NONE, NONE, &att_buf, TPM2_ALG_SHA256,
			ESYS_TR_RH_NULL, &hash_out, &hash_tk));
	CHECK(Esys_VerifySignature(ctx, cert_key, NONE, NONE, NONE,
				   hash_out, cert_sig, &ver_tk));
	assert(ver_tk->tag == TPM2_ST_VERIFIED);

	Esys_Free(ver_tk);
	Esys_Free(hash_out);
	Esys_Free(hash_tk);
	Esys_Free(cert_info);
	Esys_Free(cert_sig);
	CHECK(Esys_FlushContext(ctx, cert_key));

	/* Policy-session Certify checks:
	 * 1. objectHandle policy session without PolicyCommandCode must fail (TPM2_RC_POLICY_FAIL).
	 * 2. objectHandle policy session WITH PolicyCommandCode(TPM2_CC_Certify) succeeds, while
	 *    signHandle may use a PCR-only policy session (signHandle is exempt).
	 * 3. Reusing the exact same policy session handle for both handles must fail.
	 */
	{
		ESYS_TR t_nocc = start_pcr_policy(ctx, TPM2_SE_TRIAL);
		ESYS_TR t_cc = start_pcr_policy(ctx, TPM2_SE_TRIAL);
		TPM2B_DIGEST *d_nocc = NULL, *d_cc = NULL;

		CHECK(Esys_PolicyGetDigest(ctx, t_nocc, NONE, NONE, NONE, &d_nocc));
		CHECK(Esys_FlushContext(ctx, t_nocc));
		CHECK(Esys_PolicyCommandCode(ctx, t_cc, NONE, NONE, NONE, TPM2_CC_Certify));
		CHECK(Esys_PolicyGetDigest(ctx, t_cc, NONE, NONE, NONE, &d_cc));
		CHECK(Esys_FlushContext(ctx, t_cc));

		TPM2B_PUBLIC pub_nocc = tmpl, pub_cc = tmpl;
		TPM2B_SENSITIVE_CREATE empty_sens = {0};
		ESYS_TR obj_nocc = NONE, obj_cc = NONE;

		pub_nocc.publicArea.authPolicy = *d_nocc;
		pub_cc.publicArea.authPolicy = *d_cc;
		Esys_Free(d_nocc);
		Esys_Free(d_cc);

		CHECK(Esys_Create(ctx, primary, PW, &empty_sens, &pub_nocc, &outside, &sel,
				  &priv, &pub, NULL, NULL, NULL));
		CHECK(Esys_Load(ctx, primary, PW, priv, pub, &obj_nocc));
		Esys_Free(priv);
		Esys_Free(pub);

		CHECK(Esys_Create(ctx, primary, PW, &empty_sens, &pub_cc, &outside, &sel,
				  &priv, &pub, NULL, NULL, NULL));
		CHECK(Esys_Load(ctx, primary, PW, priv, pub, &obj_cc));
		Esys_Free(priv);
		Esys_Free(pub);

		ESYS_TR ps_obj_nocc = start_pcr_policy(ctx, TPM2_SE_POLICY);

		assert(Esys_Certify(ctx, obj_nocc, sign_key, ps_obj_nocc,
				    ESYS_TR_PASSWORD, NONE, &qdata, &null_scheme,
				    &cert_info, &cert_sig) != 0);
		CHECK(Esys_FlushContext(ctx, ps_obj_nocc));

		ESYS_TR ps_same = start_pcr_policy(ctx, TPM2_SE_POLICY);

		CHECK(Esys_PolicyCommandCode(ctx, ps_same, NONE, NONE, NONE, TPM2_CC_Certify));
		assert(Esys_Certify(ctx, obj_cc, obj_cc, ps_same, ps_same, NONE,
				    &qdata, &null_scheme, &cert_info, &cert_sig) != 0);

		ESYS_TR ps_signer = start_pcr_policy(ctx, TPM2_SE_POLICY);

		CHECK(Esys_Certify(ctx, obj_cc, obj_nocc, ps_same, ps_signer, NONE,
				   &qdata, &null_scheme, &cert_info, &cert_sig));
		Esys_Free(cert_info);
		Esys_Free(cert_sig);
		CHECK(Esys_FlushContext(ctx, ps_same));
		CHECK(Esys_FlushContext(ctx, ps_signer));
		CHECK(Esys_FlushContext(ctx, obj_nocc));
		CHECK(Esys_FlushContext(ctx, obj_cc));
	}

	/* On direct transport (host harness or /dev/tpm0), also certify under the
	 * resident GL2 AK (0x80000000); Linux's /dev/tpmrm0 virtualizes transient
	 * handles and rejects pre-existing 0x80xxxxxx handles.
	 */
	if (use_resident_ak) {
		ESYS_TR ak = NONE;

		CHECK(Esys_TR_FromTPMPublic(ctx, 0x80000000U, NONE, NONE, NONE, &ak));
		CHECK(Esys_Certify(ctx, sign_key, ak, hmac_sess, ESYS_TR_PASSWORD, NONE,
				   &qdata, &null_scheme, &cert_info, &cert_sig));
		assert(cert_info->size > 140 &&
		       cert_info->attestationData[4] == 0x80 &&
		       cert_info->attestationData[5] == 0x17);

		att_buf.size = cert_info->size;
		memcpy(att_buf.buffer, cert_info->attestationData, cert_info->size);
		CHECK(Esys_Hash(ctx, NONE, NONE, NONE, &att_buf, TPM2_ALG_SHA256,
				ESYS_TR_RH_NULL, &hash_out, &hash_tk));
		CHECK(Esys_VerifySignature(ctx, ak, NONE, NONE, NONE,
					   hash_out, cert_sig, &ver_tk));
		assert(ver_tk->tag == TPM2_ST_VERIFIED);

		Esys_Free(ver_tk);
		Esys_Free(hash_out);
		Esys_Free(hash_tk);
		Esys_Free(cert_info);
		Esys_Free(cert_sig);
		CHECK(Esys_TR_Close(ctx, &ak));
	}

	CHECK(Esys_FlushContext(ctx, hmac_sess));
	CHECK(Esys_FlushContext(ctx, sign_key));
}

static void exercise_sso_ecdh_and_hmac(ESYS_CONTEXT *ctx, ESYS_TR primary)
{
	TPM2B_SENSITIVE_CREATE sens = { .sensitive = {
		.userAuth = { .size = 8, .buffer = "ecdh-pin" },
	} };
	TPM2B_DATA outside = {0};
	TPML_PCR_SELECTION sel = {0};
	TPM2B_PUBLIC ecdh_tmpl = { .publicArea = {
		.type = TPM2_ALG_ECC,
		.nameAlg = TPM2_ALG_SHA256,
		.objectAttributes = TPMA_OBJECT_FIXEDTPM | TPMA_OBJECT_FIXEDPARENT |
			TPMA_OBJECT_SENSITIVEDATAORIGIN | TPMA_OBJECT_USERWITHAUTH |
			TPMA_OBJECT_DECRYPT,
		.parameters.eccDetail = {
			.symmetric.algorithm = TPM2_ALG_NULL,
			.scheme = { .scheme = TPM2_ALG_ECDH,
				    .details.ecdh.hashAlg = TPM2_ALG_SHA256 },
			.curveID = TPM2_ECC_NIST_P256,
			.kdf.scheme = TPM2_ALG_NULL,
		},
	} };
	TPM2B_PRIVATE *priv = NULL;
	TPM2B_PUBLIC *pub = NULL;
	ESYS_TR ecdh_key = NONE;

	CHECK(Esys_Create(ctx, primary, PW, &sens, &ecdh_tmpl, &outside, &sel,
			  &priv, &pub, NULL, NULL, NULL));
	CHECK(Esys_Load(ctx, primary, PW, priv, pub, &ecdh_key));
	Esys_Free(priv);
	Esys_Free(pub);

	TPM2B_ECC_POINT *z1 = NULL, *eph_pub = NULL, *z2 = NULL;

	CHECK(Esys_ECDH_KeyGen(ctx, ecdh_key, NONE, NONE, NONE, &z1, &eph_pub));
	CHECK(Esys_TR_SetAuth(ctx, ecdh_key, &sens.sensitive.userAuth));
	CHECK(Esys_ECDH_ZGen(ctx, ecdh_key, PW, eph_pub, &z2));
	assert(z1->point.x.size == 32 && z2->point.x.size == 32 &&
	       memcmp(z1->point.x.buffer, z2->point.x.buffer, 32) == 0 &&
	       memcmp(z1->point.y.buffer, z2->point.y.buffer, 32) == 0);
	Esys_Free(z1);
	Esys_Free(eph_pub);
	Esys_Free(z2);
	CHECK(Esys_FlushContext(ctx, ecdh_key));

	/* KEYEDHASH HMAC-SHA256 key generated inside GL2 */
	TPM2B_SENSITIVE_CREATE hsens = { .sensitive = {
		.userAuth = { .size = 8, .buffer = "hmac-pin" },
	} };
	TPM2B_PUBLIC hmac_tmpl = { .publicArea = {
		.type = TPM2_ALG_KEYEDHASH,
		.nameAlg = TPM2_ALG_SHA256,
		.objectAttributes = TPMA_OBJECT_FIXEDTPM | TPMA_OBJECT_FIXEDPARENT |
			TPMA_OBJECT_SENSITIVEDATAORIGIN | TPMA_OBJECT_USERWITHAUTH |
			TPMA_OBJECT_SIGN_ENCRYPT,
		.parameters.keyedHashDetail.scheme = {
			.scheme = TPM2_ALG_HMAC,
			.details.hmac.hashAlg = TPM2_ALG_SHA256,
		},
	} };
	ESYS_TR hmac_key = NONE;

	CHECK(Esys_Create(ctx, primary, PW, &hsens, &hmac_tmpl, &outside, &sel,
			  &priv, &pub, NULL, NULL, NULL));
	CHECK(Esys_Load(ctx, primary, PW, priv, pub, &hmac_key));
	Esys_Free(priv);
	Esys_Free(pub);

	CHECK(Esys_TR_SetAuth(ctx, hmac_key, &hsens.sensitive.userAuth));
	TPM2B_MAX_BUFFER data = { .size = 15, .buffer = "fido2-hmac-salt" };
	TPM2B_DIGEST *mac1 = NULL, *mac2 = NULL;
	ESYS_TR hsess = start_hmac_session(ctx);

	CHECK(Esys_HMAC(ctx, hmac_key, hsess, NONE, NONE, &data, TPM2_ALG_SHA256, &mac1));
	CHECK(Esys_HMAC(ctx, hmac_key, PW, &data, TPM2_ALG_SHA256, &mac2));
	assert(mac1->size == 32 && mac2->size == 32 &&
	       memcmp(mac1->buffer, mac2->buffer, 32) == 0);
	Esys_Free(mac1);
	Esys_Free(mac2);
	CHECK(Esys_FlushContext(ctx, hsess));
	CHECK(Esys_FlushContext(ctx, hmac_key));
}

static void exercise_sso_composite_policy_and_reauth(ESYS_CONTEXT *ctx, ESYS_TR primary)
{
	/* Build 2-branch PolicyOR:
	 *   Branch A: PolicyPCR(0,7) + PolicyAuthValue + PolicyCommandCode(UNSEAL)
	 *   Branch B: PolicyPCR(0,7) + PolicyCommandCode(SIGN)  (unreachable for Unseal)
	 */
	ESYS_TR t1 = start_pcr_policy(ctx, TPM2_SE_TRIAL);
	TPM2B_DIGEST *d1 = NULL, *d2 = NULL, *dor = NULL;

	CHECK(Esys_PolicyAuthValue(ctx, t1, NONE, NONE, NONE));
	CHECK(Esys_PolicyCommandCode(ctx, t1, NONE, NONE, NONE, TPM2_CC_Unseal));
	CHECK(Esys_PolicyGetDigest(ctx, t1, NONE, NONE, NONE, &d1));
	CHECK(Esys_FlushContext(ctx, t1));

	ESYS_TR t2 = start_pcr_policy(ctx, TPM2_SE_TRIAL);

	CHECK(Esys_PolicyCommandCode(ctx, t2, NONE, NONE, NONE, TPM2_CC_Sign));
	CHECK(Esys_PolicyGetDigest(ctx, t2, NONE, NONE, NONE, &d2));
	CHECK(Esys_FlushContext(ctx, t2));

	TPML_DIGEST branches = { .count = 2, .digests = { *d1, *d2 } };
	ESYS_TR tor = start_pcr_policy(ctx, TPM2_SE_TRIAL);

	CHECK(Esys_PolicyOR(ctx, tor, NONE, NONE, NONE, &branches));
	CHECK(Esys_PolicyGetDigest(ctx, tor, NONE, NONE, NONE, &dor));
	CHECK(Esys_FlushContext(ctx, tor));
	Esys_Free(d1);
	Esys_Free(d2);

	TPM2B_SENSITIVE_CREATE sens = { .sensitive = {
		.userAuth = { .size = 8, .buffer = "init-pin" },
		.data = { .size = 32 },
	} };
	memset(sens.sensitive.data.buffer, 0x5a, 32);
	TPM2B_DATA outside = {0};
	TPML_PCR_SELECTION sel = {0};
	TPM2B_PUBLIC sealed = { .publicArea = {
		.type = TPM2_ALG_KEYEDHASH,
		.nameAlg = TPM2_ALG_SHA256,
		.objectAttributes = TPMA_OBJECT_FIXEDTPM | TPMA_OBJECT_FIXEDPARENT |
			TPMA_OBJECT_USERWITHAUTH,
		.authPolicy = *dor,
		.parameters.keyedHashDetail.scheme.scheme = TPM2_ALG_NULL,
	} };
	Esys_Free(dor);

	TPM2B_PRIVATE *priv = NULL, *new_priv = NULL;
	TPM2B_PUBLIC *pub = NULL;
	ESYS_TR child = NONE;

	CHECK(Esys_Create(ctx, primary, PW, &sens, &sealed, &outside, &sel,
			  &priv, &pub, NULL, NULL, NULL));
	CHECK(Esys_Load(ctx, primary, PW, priv, pub, &child));
	Esys_Free(priv);

	/* Rotate PIN using Esys_ObjectChangeAuth and reload with the new private blob */
	TPM2B_AUTH new_pin = { .size = 11, .buffer = "rotated-pin" };

	CHECK(Esys_TR_SetAuth(ctx, child, &sens.sensitive.userAuth));
	CHECK(Esys_ObjectChangeAuth(ctx, child, primary, PW, &new_pin, &new_priv));
	CHECK(Esys_FlushContext(ctx, child));

	CHECK(Esys_Load(ctx, primary, PW, new_priv, pub, &child));
	Esys_Free(new_priv);
	Esys_Free(pub);

	/* Unseal with composite PolicyPCR + PolicyPassword + PolicyCommandCode + PolicyOR */
	ESYS_TR ps = start_pcr_policy(ctx, TPM2_SE_POLICY);

	CHECK(Esys_PolicyPassword(ctx, ps, NONE, NONE, NONE));
	CHECK(Esys_PolicyCommandCode(ctx, ps, NONE, NONE, NONE, TPM2_CC_Unseal));
	CHECK(Esys_PolicyOR(ctx, ps, NONE, NONE, NONE, &branches));

	/* Old PIN must fail */
	TPM2B_SENSITIVE_DATA *out = NULL;

	CHECK(Esys_TR_SetAuth(ctx, child, &sens.sensitive.userAuth));
	assert(Esys_Unseal(ctx, child, ps, NONE, NONE, &out) != 0);

	/* New rotated PIN succeeds */
	CHECK(Esys_TR_SetAuth(ctx, child, &new_pin));
	CHECK(Esys_Unseal(ctx, child, ps, NONE, NONE, &out));
	assert(out->size == 32 && memcmp(out->buffer, sens.sensitive.data.buffer, 32) == 0);
	Esys_Free(out);
	CHECK(Esys_FlushContext(ctx, ps));

	/* Unseal with PolicyAuthValue (HMAC-authenticated policy session) */
	ESYS_TR ps2 = start_pcr_policy(ctx, TPM2_SE_POLICY);

	CHECK(Esys_PolicyAuthValue(ctx, ps2, NONE, NONE, NONE));
	CHECK(Esys_PolicyCommandCode(ctx, ps2, NONE, NONE, NONE, TPM2_CC_Unseal));
	CHECK(Esys_PolicyOR(ctx, ps2, NONE, NONE, NONE, &branches));
	CHECK(Esys_Unseal(ctx, child, ps2, NONE, NONE, &out));
	assert(out->size == 32 && memcmp(out->buffer, sens.sensitive.data.buffer, 32) == 0);
	Esys_Free(out);
	CHECK(Esys_FlushContext(ctx, ps2));
	CHECK(Esys_FlushContext(ctx, child));

	/* Policy-authorized ObjectChangeAuth requires PolicyCommandCode(TPM2_CC_ObjectChangeAuth) */
	{
		ESYS_TR t_nocc = start_pcr_policy(ctx, TPM2_SE_TRIAL);
		ESYS_TR t_cc = start_pcr_policy(ctx, TPM2_SE_TRIAL);
		TPM2B_DIGEST *d_nocc = NULL, *d_cc = NULL;

		CHECK(Esys_PolicyGetDigest(ctx, t_nocc, NONE, NONE, NONE, &d_nocc));
		CHECK(Esys_FlushContext(ctx, t_nocc));
		CHECK(Esys_PolicyCommandCode(ctx, t_cc, NONE, NONE, NONE,
					     TPM2_CC_ObjectChangeAuth));
		CHECK(Esys_PolicyGetDigest(ctx, t_cc, NONE, NONE, NONE, &d_cc));
		CHECK(Esys_FlushContext(ctx, t_cc));

		TPM2B_PUBLIC s_nocc = sealed, s_cc = sealed;
		ESYS_TR c_nocc = NONE, c_cc = NONE;

		s_nocc.publicArea.authPolicy = *d_nocc;
		s_cc.publicArea.authPolicy = *d_cc;
		Esys_Free(d_nocc);
		Esys_Free(d_cc);

		CHECK(Esys_Create(ctx, primary, PW, &sens, &s_nocc, &outside, &sel,
				  &priv, &pub, NULL, NULL, NULL));
		CHECK(Esys_Load(ctx, primary, PW, priv, pub, &c_nocc));
		Esys_Free(priv);
		Esys_Free(pub);

		CHECK(Esys_Create(ctx, primary, PW, &sens, &s_cc, &outside, &sel,
				  &priv, &pub, NULL, NULL, NULL));
		CHECK(Esys_Load(ctx, primary, PW, priv, pub, &c_cc));
		Esys_Free(priv);
		Esys_Free(pub);

		ESYS_TR ps_nocc = start_pcr_policy(ctx, TPM2_SE_POLICY);

		assert(Esys_ObjectChangeAuth(ctx, c_nocc, primary, ps_nocc, NONE, NONE,
					     &new_pin, &new_priv) != 0);
		CHECK(Esys_FlushContext(ctx, ps_nocc));

		ESYS_TR ps_cc = start_pcr_policy(ctx, TPM2_SE_POLICY);

		CHECK(Esys_PolicyCommandCode(ctx, ps_cc, NONE, NONE, NONE,
					     TPM2_CC_ObjectChangeAuth));
		CHECK(Esys_ObjectChangeAuth(ctx, c_cc, primary, ps_cc, NONE, NONE,
					    &new_pin, &new_priv));
		Esys_Free(new_priv);
		CHECK(Esys_FlushContext(ctx, ps_cc));
		CHECK(Esys_FlushContext(ctx, c_nocc));
		CHECK(Esys_FlushContext(ctx, c_cc));
	}
}

static void exercise_esys(TSS2_TCTI_CONTEXT *transport, int use_resident_ak)
{
	ESYS_CONTEXT *ctx = NULL;
	ESYS_TR primary, child;
	TPM2B_SENSITIVE_CREATE sensitive = {0};
	TPM2B_DATA outside = {0};
	TPML_PCR_SELECTION selection = {0};
	TPM2B_PUBLIC pub = { .publicArea = {
		.type = TPM2_ALG_ECC,
		.nameAlg = TPM2_ALG_SHA256,
		.objectAttributes = TPMA_OBJECT_FIXEDTPM | TPMA_OBJECT_FIXEDPARENT |
			TPMA_OBJECT_SENSITIVEDATAORIGIN | TPMA_OBJECT_USERWITHAUTH |
			TPMA_OBJECT_RESTRICTED | TPMA_OBJECT_DECRYPT,
		.parameters.eccDetail = {
			.symmetric = { .algorithm = TPM2_ALG_AES, .keyBits.aes = 128,
				       .mode.aes = TPM2_ALG_CFB },
			.scheme.scheme = TPM2_ALG_NULL,
			.curveID = TPM2_ECC_NIST_P256,
			.kdf.scheme = TPM2_ALG_NULL,
		},
	} };

	CHECK(Esys_Initialize(&ctx, transport, NULL));
	exercise_capabilities(ctx);

	CHECK(Esys_CreatePrimary(ctx, ESYS_TR_RH_OWNER, PW, &sensitive, &pub, &outside,
				 &selection, &primary, NULL, NULL, NULL, NULL));

	/* Baseline PolicyPCR-only seal/unseal */
	ESYS_TR trial = start_pcr_policy(ctx, TPM2_SE_TRIAL);
	TPM2B_DIGEST *digest = NULL;

	CHECK(Esys_PolicyGetDigest(ctx, trial, NONE, NONE, NONE, &digest));
	CHECK(Esys_FlushContext(ctx, trial));
	TPM2B_PUBLIC sealed = { .publicArea = {
		.type = TPM2_ALG_KEYEDHASH,
		.nameAlg = TPM2_ALG_SHA256,
		.objectAttributes = TPMA_OBJECT_FIXEDTPM | TPMA_OBJECT_FIXEDPARENT,
		.authPolicy = *digest,
		.parameters.keyedHashDetail.scheme.scheme = TPM2_ALG_NULL,
	} };
	Esys_Free(digest);
	sensitive.sensitive.data.size = 32;
	memset(sensitive.sensitive.data.buffer, 0xa5, 32);
	TPM2B_PRIVATE *priv = NULL;
	TPM2B_PUBLIC *out = NULL;

	CHECK(Esys_Create(ctx, primary, PW, &sensitive, &sealed, &outside, &selection,
			  &priv, &out, NULL, NULL, NULL));
	CHECK(Esys_Load(ctx, primary, PW, priv, out, &child));
	Esys_Free(priv);
	Esys_Free(out);
	CHECK(Esys_ReadPublic(ctx, child, NONE, NONE, NONE, NULL, NULL, NULL));
	ESYS_TR session = start_pcr_policy(ctx, TPM2_SE_POLICY);
	TPM2B_SENSITIVE_DATA *data = NULL;

	CHECK(Esys_Unseal(ctx, child, session, NONE, NONE, &data));
	assert(data->size == 32 && !memcmp(data->buffer, sensitive.sensitive.data.buffer, 32));
	Esys_Free(data);
	CHECK(Esys_FlushContext(ctx, session));
	CHECK(Esys_FlushContext(ctx, child));

	/* Full HW SSO ESAPI suite */
	exercise_sso_signing_certify(ctx, primary, use_resident_ak);
	exercise_sso_ecdh_and_hmac(ctx, primary);
	exercise_sso_composite_policy_and_reauth(ctx, primary);

	CHECK(Esys_FlushContext(ctx, primary));
	Esys_Finalize(&ctx);
	fprintf(stderr, "TPM2-TSS ESAPI full HW SSO suite passed (31 commands)\n");
}

#ifdef GL2_TEST_DEVICE
int main(int argc, char **argv)
{
	TSS2_TCTI_CONTEXT *transport = NULL;
	const char *tcti = (argc > 1 && argv[1][0]) ? argv[1] : "device:/dev/tpmrm0";
	int use_resident_ak = strstr(tcti, "tpmrm") == NULL;

	CHECK(Tss2_TctiLdr_Initialize(tcti, &transport));
	exercise_esys(transport, use_resident_ak);
	Tss2_TctiLdr_Finalize(&transport);
	return 0;
}
#else
void test_esys(void)
{
	TSS2_TCTI_CONTEXT_COMMON_V2 transport = {
		.v1 = { .version = 2, .transmit = transmit, .receive = receive },
	};

	exercise_esys((TSS2_TCTI_CONTEXT *)&transport, 1);
}
#endif
