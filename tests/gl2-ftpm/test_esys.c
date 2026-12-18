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

static ESYS_TR policy(ESYS_CONTEXT *ctx, TPM2_SE type)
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

static void exercise_esys(TSS2_TCTI_CONTEXT *transport)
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
	CHECK(Esys_CreatePrimary(ctx, ESYS_TR_RH_OWNER, PW, &sensitive, &pub, &outside,
				 &selection, &primary, NULL, NULL, NULL, NULL));
	ESYS_TR trial = policy(ctx, TPM2_SE_TRIAL);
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
	ESYS_TR session = policy(ctx, TPM2_SE_POLICY);
	TPM2B_SENSITIVE_DATA *data = NULL;
	CHECK(Esys_Unseal(ctx, child, session, NONE, NONE, &data));
	assert(data->size == 32 && !memcmp(data->buffer, sensitive.sensitive.data.buffer, 32));
	Esys_Free(data);
	CHECK(Esys_FlushContext(ctx, session));
	CHECK(Esys_FlushContext(ctx, child));
	CHECK(Esys_FlushContext(ctx, primary));
	Esys_Finalize(&ctx);
	fprintf(stderr, "TPM2-TSS ESAPI policy unseal passed\n");
}

#ifdef GL2_TEST_DEVICE
int main(void)
{
	TSS2_TCTI_CONTEXT *transport = NULL;

	CHECK(Tss2_TctiLdr_Initialize("device:/dev/tpmrm0", &transport));
	exercise_esys(transport);
	Tss2_TctiLdr_Finalize(&transport);
	return 0;
}
#else
void test_esys(void)
{
	TSS2_TCTI_CONTEXT_COMMON_V2 transport = {
		.v1 = { .version = 2, .transmit = transmit, .receive = receive },
	};

	exercise_esys((TSS2_TCTI_CONTEXT *)&transport);
}
#endif
