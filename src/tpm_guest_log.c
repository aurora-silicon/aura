/* SPDX-License-Identifier: MIT */

#include <string.h>

#include "tpm_guest_log.h"

#define TPM_ALG_SHA256 0x000B

static void put32(u8 *p, u32 v)
{
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
    p[3] = v >> 24;
}

static void put16(u8 *p, u16 v)
{
    p[0] = v;
    p[1] = v >> 8;
}

static void put64(u8 *p, u64 v)
{
    put32(p, v);
    put32(p + 4, v >> 32);
}

int tpmg_log_init(struct tpmg_log *l, void *buf, u32 size)
{
    /* TCG_PCR_EVENT: pcr, type, SHA-1 digest (zero), size, then the Spec ID event: signature,
     * platformClass, versions (0, 2, errata 2), uintnSize 2 (64-bit), one algorithm, no vendor
     * info. 28 + 4 * 1 + 1 bytes, the size U-Boot's tcg2_log_parse() insists on. */
    const u32 ev_size = 28 + 4 + 1;
    const u32 total = 32 + ev_size;

    l->buf = buf;
    l->size = size;
    l->pos = 0;
    if (!buf || size < total)
        return -1;
    memset(buf, 0, size);
    u8 *p = l->buf;
    put32(p, 0);
    put32(p + 4, TPMG_EV_NO_ACTION);
    put32(p + 28, ev_size);
    u8 *ev = p + 32;
    memcpy(ev, "Spec ID Event03", 16);
    put32(ev + 16, 0); /* platformClass: client */
    ev[20] = 0;        /* specVersionMinor */
    ev[21] = 2;        /* specVersionMajor */
    ev[22] = 2;        /* specErrata */
    ev[23] = 2;        /* uintnSize: UINT64 */
    put32(ev + 24, 1);
    put16(ev + 28, TPM_ALG_SHA256);
    put16(ev + 30, 32);
    ev[32] = 0; /* vendorInfoSize */
    l->pos = total;
    return 0;
}

int tpmg_log_event(struct tpmg_log *l, u32 pcr, u32 type, const u8 digest[32], const void *data,
                   u32 len)
{
    /* TCG_PCR_EVENT2: pcr, type, TPML_DIGEST_VALUES { count 1, { alg, digest } }, size, data */
    const u32 need = 4 + 4 + 4 + 2 + 32 + 4 + len;
    /* Keep a zero type word behind the last event: it ends the log. */
    if (!l->buf || len > l->size || l->pos + need + 8 > l->size)
        return -1;
    u8 *p = l->buf + l->pos;
    put32(p, pcr);
    put32(p + 4, type);
    put32(p + 8, 1);
    put16(p + 12, TPM_ALG_SHA256);
    if (digest)
        memcpy(p + 14, digest, 32);
    else
        memset(p + 14, 0, 32);
    put32(p + 46, len);
    if (len)
        memcpy(p + 50, data, len);
    l->pos += need;
    return 0;
}

int tpmg_log_startup_locality(struct tpmg_log *l, u8 locality)
{
    u8 ev[17];
    memcpy(ev, "StartupLocality", 16);
    ev[16] = locality;
    return tpmg_log_event(l, 0, TPMG_EV_NO_ACTION, NULL, ev, sizeof(ev));
}

int tpmg_log_blob2(struct tpmg_log *l, u32 pcr, const u8 digest[32], const char *desc, u64 base,
                   u64 length)
{
    /* UEFI_PLATFORM_FIRMWARE_BLOB2: u8 descriptionSize, description, u64 base, u64 length */
    u8 ev[1 + 64 + 16];
    size_t dlen = strlen(desc);
    if (dlen > 64)
        dlen = 64;
    ev[0] = dlen;
    memcpy(ev + 1, desc, dlen);
    put64(ev + 1 + dlen, base);
    put64(ev + 9 + dlen, length);
    return tpmg_log_event(l, pcr, TPMG_EV_EFI_PLATFORM_FIRMWARE_BLOB2, digest, ev, 17 + dlen);
}
