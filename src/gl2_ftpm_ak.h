/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_AK_H__
#define __GL2_FTPM_AK_H__

#include <string.h>
#include "gl2_ftpm_abi.h"
#include "gl2_ftpm_p256.h"

#define TPM2_ALG_SHA256			0x000BU
#define TPM2_ALG_SHA384			0x000CU
#define TPM2_ALG_SHA512			0x000DU
#define TPM2_ALG_NULL			0x0010U
#define TPM2_ALG_ECDSA			0x0018U
#define TPM2_ALG_ECC			0x0023U
#define TPM2_ECC_NIST_P256		0x0003U

/* TPMA_OBJECT for restricted signing P-256 AK: fixedTPM|fixedParent|sensitiveDataOrigin|userWithAuth|restricted|sign */
#define TPM2_AK_OBJECT_ATTRS		0x00050072U

/*
 * Build exact TCG TPMT_PUBLIC (88 bytes) for the GL2 non-exportable restricted
 * NIST P-256 ECDSA AK at handle 0x80000000.
 */
static inline size_t ftpm_encode_ak_public(const struct gl2_ftpm_state *st, uint8_t out[96])
{
	size_t pos = 0;

	ftpm_put_be16(out + pos, TPM2_ALG_ECC);		pos += 2;
	ftpm_put_be16(out + pos, TPM2_ALG_SHA256);	pos += 2;
	ftpm_put_be32(out + pos, TPM2_AK_OBJECT_ATTRS);	pos += 4;
	ftpm_put_be16(out + pos, 0);			pos += 2; /* authPolicy len */
	/* TPMS_ECC_PARMS */
	ftpm_put_be16(out + pos, TPM2_ALG_NULL);	pos += 2; /* symmetric */
	ftpm_put_be16(out + pos, TPM2_ALG_ECDSA);	pos += 2; /* scheme */
	ftpm_put_be16(out + pos, TPM2_ALG_SHA256);	pos += 2; /* scheme.hashAlg */
	ftpm_put_be16(out + pos, TPM2_ECC_NIST_P256);	pos += 2; /* curveID */
	ftpm_put_be16(out + pos, TPM2_ALG_NULL);	pos += 2; /* kdf */
	/* TPMS_ECC_POINT */
	ftpm_put_be16(out + pos, 32);			pos += 2;
	memcpy(out + pos, st->ak_pub_x, 32);	pos += 32;
	ftpm_put_be16(out + pos, 32);			pos += 2;
	memcpy(out + pos, st->ak_pub_y, 32);	pos += 32;
	return pos; /* 88 bytes */
}

static inline int ftpm_init_ak(struct gl2_ftpm_state *st, struct gl2_ftpm_ro_view *ro,
			       const uint8_t seed[32])
{
	uint8_t pub[96];

	if (ftpm_p256_keygen(seed, st->ak_priv, st->ak_pub_x, st->ak_pub_y))
		return -1;
	ftpm_p256_encode_spki(st->ak_pub_x, st->ak_pub_y, st->ak_spki);
	ftpm_sha256_once(st->ak_spki, GL2_FTPM_AK_SPKI_LEN, st->ak_hash);
	size_t len = ftpm_encode_ak_public(st, pub);
	ftpm_put_be16(st->ak_name, TPM2_ALG_SHA256);
	ftpm_sha256_once(pub, len, st->ak_name + 2);

	memcpy(ro->ak_id, st->ak_hash, sizeof(ro->ak_id));
	return 0;
}

#endif
