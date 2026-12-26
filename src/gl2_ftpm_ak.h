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
	/* ECC/SHA256, TPM2_AK_OBJECT_ATTRS, empty authPolicy, NULL/ECDSA-SHA256/P256/NULL */
	static const uint8_t ak_pub_hdr[20] = {
		0x00, 0x23, 0x00, 0x0b, 0x00, 0x05, 0x00, 0x72,
		0x00, 0x00, 0x00, 0x10, 0x00, 0x18, 0x00, 0x0b,
		0x00, 0x03, 0x00, 0x10,
	};

	memcpy(out, ak_pub_hdr, sizeof(ak_pub_hdr));
	ftpm_put_be16(out + 20, 32);
	memcpy(out + 22, st->ak_pub_x, 32);
	ftpm_put_be16(out + 54, 32);
	memcpy(out + 56, st->ak_pub_y, 32);
	return 88;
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
