/* SPDX-License-Identifier: MIT */
/*
 * Aurora EL2 attestation monitor v1 implementation (aurora-platform#89).
 *
 * Pure freestanding C (no heap allocations, stack frames well below 2048 B)
 * so the exact same translation unit runs in EL2, in the QEMU EL2 component
 * fixture, and under host ASan/UBSan.
 */

#include "attest_monitor.h"

#ifdef ATTEST_USE_AURA_SHA256
extern void aura_sha256(const void *data, size_t size, u8 digest[32]);
#define attest_sha256(data, len, out) aura_sha256((data), (size_t)(len), (out))
#else
#include "sha256.h"
#define attest_sha256(data, len, out) sha256((data), (u64)(len), (out))
#endif

#ifdef ATTEST_MONITOR_HOST
#include <string.h>
static inline void attest_barrier(void)
{
}
#else
#include "string.h"
static inline void attest_barrier(void)
{
    __asm__ volatile("dsb ish" ::: "memory");
}
#endif

/* "Aurora/EL2/AK-Binding/v1\0" (25 bytes including trailing NUL). */
static const u8 attest_domain_v1[25] = {
    'A', 'u', 'r', 'o', 'r', 'a', '/', 'E', 'L', '2', '/', 'A',  'K',
    '-', 'B', 'i', 'n', 'd', 'i', 'n', 'g', '/', 'v', '1', 0x00,
};

/*
 * Exact 26-byte DER prefix of a 91-byte P-256 SubjectPublicKeyInfo:
 *   SEQUENCE (0x59)
 *     SEQUENCE (0x13)
 *       OID 1.2.840.10045.2.1 (id-ecPublicKey)
 *       OID 1.2.840.10045.3.1.7 (prime256v1)
 *     BIT STRING (0x42, 0 unused bits, uncompressed point tag 0x04)
 */
static const u8 p256_spki_prefix[26] = {
    0x30, 0x59, 0x30, 0x13, 0x06, 0x07, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x02, 0x01,
    0x06, 0x08, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x03, 0x01, 0x07, 0x03, 0x42, 0x00,
};

static u16 get_le16(const u8 *p)
{
    return (u16)p[0] | ((u16)p[1] << 8);
}

static u32 get_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static u64 get_le64(const u8 *p)
{
    return (u64)get_le32(p) | ((u64)get_le32(p + 4) << 32);
}

static void put_le16(u8 *p, u16 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
}

static void put_le32(u8 *p, u32 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
    p[2] = (u8)((v >> 16) & 0xffU);
    p[3] = (u8)((v >> 24) & 0xffU);
}

static void put_le64(u8 *p, u64 v)
{
    put_le32(p, (u32)(v & 0xffffffffUL));
    put_le32(p + 4, (u32)(v >> 32));
}

AURA_XTEXT void attest_memzero_explicit(void *ptr, size_t len)
{
    volatile u8 *p = (volatile u8 *)ptr;
    for (size_t i = 0; i < len; i++)
        p[i] = 0;
}

static bool bytes_all_zero(const u8 *p, size_t len)
{
    u8 acc = 0;
    for (size_t i = 0; i < len; i++)
        acc |= p[i];
    return acc == 0;
}

static bool unused_regs_zero(const u64 regs[8], int first_unused)
{
    for (int i = first_unused; i < 8; i++) {
        if (regs[i] != 0)
            return false;
    }
    return true;
}

AURA_XTEXT int attest_compute_binding_d(const u8 nonce[ATTEST_NONCE_LEN],
                                        const u8 ak_spki_der[ATTEST_AK_SPKI_LEN],
                                        const u8 pcrs[ATTEST_PCR_COUNT][ATTEST_SHA256_LEN],
                                        u8 ak_hash_out[ATTEST_SHA256_LEN],
                                        u8 composite_out[ATTEST_SHA256_LEN],
                                        u8 d_out[ATTEST_SHA256_LEN])
{
    if (!nonce || !ak_spki_der || !pcrs || !d_out)
        return -1;

    /* Enforce exact P-256 uncompressed SubjectPublicKeyInfo framing. */
    if (memcmp(ak_spki_der, p256_spki_prefix, sizeof(p256_spki_prefix)) != 0 ||
        ak_spki_der[26] != 0x04)
        return -1;

    u8 ak_hash[ATTEST_SHA256_LEN];
    u8 composite[ATTEST_SHA256_LEN];
    u8 pcr_concat[ATTEST_PCR_COUNT * ATTEST_SHA256_LEN];
    u8 preimage[sizeof(attest_domain_v1) + ATTEST_NONCE_LEN + ATTEST_SHA256_LEN +
                ATTEST_SHA256_LEN];

    attest_sha256(ak_spki_der, ATTEST_AK_SPKI_LEN, ak_hash);

    for (u32 i = 0; i < ATTEST_PCR_COUNT; i++)
        memcpy(pcr_concat + i * ATTEST_SHA256_LEN, pcrs[i], ATTEST_SHA256_LEN);
    attest_sha256(pcr_concat, sizeof(pcr_concat), composite);

    memcpy(preimage, attest_domain_v1, sizeof(attest_domain_v1));
    memcpy(preimage + 25, nonce, ATTEST_NONCE_LEN);
    memcpy(preimage + 57, ak_hash, ATTEST_SHA256_LEN);
    memcpy(preimage + 89, composite, ATTEST_SHA256_LEN);
    attest_sha256(preimage, sizeof(preimage), d_out);

    if (ak_hash_out)
        memcpy(ak_hash_out, ak_hash, ATTEST_SHA256_LEN);
    if (composite_out)
        memcpy(composite_out, composite, ATTEST_SHA256_LEN);

    attest_memzero_explicit(pcr_concat, sizeof(pcr_concat));
    attest_memzero_explicit(preimage, sizeof(preimage));
    return 0;
}

AURA_XTEXT int attest_monitor_validate_bundle(const u8 *buf, u32 total_len)
{
    if (!buf || total_len < ATTEST_BUNDLE_MIN || total_len > ATTEST_BUNDLE_MAX)
        return -1;

    u32 tpms_len = get_le32(buf + 0);
    u32 sig_len = get_le32(buf + 4);
    u32 dev_len = get_le32(buf + 8);

    if (tpms_len < 1 || tpms_len > ATTEST_TPMS_MAX)
        return -1;
    if (sig_len < 1 || sig_len > ATTEST_SIG_MAX)
        return -1;
    if (dev_len < 1 || dev_len > ATTEST_DEVICE_MAX)
        return -1;

    u64 sum = (u64)ATTEST_BUNDLE_HDR_LEN + tpms_len + sig_len + dev_len;
    if (sum != (u64)total_len)
        return -1;

    return 0;
}

AURA_XTEXT int attest_monitor_pack_bundle(const u8 *tpms, u32 tpms_len, const u8 *sig, u32 sig_len,
                                          const u8 *device, u32 device_len, u8 *out, u32 out_cap,
                                          u32 *out_len)
{
    if (!tpms || !sig || !device || !out || !out_len)
        return -1;
    if (tpms_len < 1 || tpms_len > ATTEST_TPMS_MAX)
        return -1;
    if (sig_len < 1 || sig_len > ATTEST_SIG_MAX)
        return -1;
    if (device_len < 1 || device_len > ATTEST_DEVICE_MAX)
        return -1;

    u64 total = (u64)ATTEST_BUNDLE_HDR_LEN + tpms_len + sig_len + device_len;
    if (total > ATTEST_BUNDLE_MAX || total > (u64)out_cap)
        return -1;

    put_le32(out + 0, tpms_len);
    put_le32(out + 4, sig_len);
    put_le32(out + 8, device_len);
    memcpy(out + ATTEST_BUNDLE_HDR_LEN, tpms, tpms_len);
    memcpy(out + ATTEST_BUNDLE_HDR_LEN + tpms_len, sig, sig_len);
    memcpy(out + ATTEST_BUNDLE_HDR_LEN + tpms_len + sig_len, device, device_len);

    *out_len = (u32)total;
    return 0;
}

static void tx_clear(struct attest_monitor *mon, bool notify_backend)
{
    u64 old_id = mon->tx_id;
    bool was_active = mon->tx_active;

    mon->tx_active = false;
    mon->tx_ready = false;
    mon->tx_id = 0;
    mon->tx_start_ticks = 0;
    mon->tx_bundle_len = 0;
    mon->tx_expected_off = 0;
    memset(&mon->tx_snap, 0, sizeof(mon->tx_snap));
    attest_memzero_explicit(mon->tx_nonce, sizeof(mon->tx_nonce));
    attest_memzero_explicit(mon->tx_bundle, sizeof(mon->tx_bundle));

    if (notify_backend && was_active && mon->ops && mon->ops->close_tx)
        mon->ops->close_tx(mon->ops_ctx, old_id);
}

static bool tx_expired(const struct attest_monitor *mon, u64 now)
{
    if (!mon->tx_active)
        return false;
    return (now - mon->tx_start_ticks) >= mon->timeout_ticks;
}

static u64 alloc_tx_id(struct attest_monitor *mon)
{
    u64 id = ++mon->next_tx_id;
    if (id == 0)
        id = ++mon->next_tx_id;
    return id;
}

AURA_XTEXT int attest_monitor_init(struct attest_monitor *mon, u64 bounce_ipa, u8 *bounce_va,
                                   u64 cntfrq_hz, u64 initial_tx_seed,
                                   const struct attest_monitor_ops *ops, void *ops_ctx)
{
    if (!mon || !bounce_va || !ops || !ops->now_ticks || !ops->get_state || !ops->begin_collect ||
        !ops->poll_collect)
        return -1;
    if ((bounce_ipa & (ATTEST_PAGE_SIZE - 1)) != 0 || cntfrq_hz == 0)
        return -1;
    if (cntfrq_hz > UINT64_MAX / ATTEST_TIMEOUT_SECS)
        return -1;

    memset(mon, 0, sizeof(*mon));
    mon->bounce_ipa = bounce_ipa;
    mon->bounce = bounce_va;
    mon->timeout_ticks = cntfrq_hz * ATTEST_TIMEOUT_SECS;
    mon->ops = ops;
    mon->ops_ctx = ops_ctx;
    mon->next_tx_id = initial_tx_seed;
    return 0;
}

static s64 handle_info(struct attest_monitor *mon, u64 regs[8])
{
    (void)mon;
    if (!unused_regs_zero(regs, 1))
        return ATTEST_ST_BAD_ARGS;

    regs[1] = ATTEST_ABI_VERSION;
    regs[2] = ATTEST_PAGE_SIZE;
    regs[3] = ATTEST_BUNDLE_MAX;
    return ATTEST_ST_OK;
}

static s64 handle_begin(struct attest_monitor *mon, u64 regs[8])
{
    if (!unused_regs_zero(regs, 2))
        return ATTEST_ST_BAD_ARGS;

    u64 ipa = regs[1];
    if (ipa != mon->bounce_ipa || (ipa & (ATTEST_PAGE_SIZE - 1)) != 0)
        return ATTEST_ST_BAD_ARGS;

    u64 now = mon->ops->now_ticks(mon->ops_ctx);
    if (mon->tx_active) {
        if (tx_expired(mon, now))
            tx_clear(mon, true);
        else
            return ATTEST_ST_BUSY;
    }

    struct attest_state_snapshot snap;
    memset(&snap, 0, sizeof(snap));
    mon->ops->get_state(mon->ops_ctx, &snap);
    if (!snap.prereqs_met)
        return ATTEST_ST_PREREQ;

    /* Snapshot header once from coherent bounce page and enforce BEGIN invariants. */
    attest_barrier();
    u8 hdr[ATTEST_HDR_LEN];
    memcpy(hdr, mon->bounce, ATTEST_HDR_LEN);

    if (get_le32(hdr + 0) != ATTEST_MAGIC || get_le16(hdr + 4) != ATTEST_ABI_VERSION ||
        get_le16(hdr + 6) != ATTEST_HDR_LEN || get_le64(hdr + 8) != 0 || get_le32(hdr + 16) != 0 ||
        get_le32(hdr + 20) != 0 || get_le32(hdr + 24) != 0 || get_le32(hdr + 28) != 0)
        return ATTEST_ST_BAD_ARGS;

    /* Reject an all-zero challenge N and any non-zero data bytes on BEGIN. */
    if (bytes_all_zero(hdr + 32, ATTEST_NONCE_LEN))
        return ATTEST_ST_BAD_ARGS;
    if (!bytes_all_zero(mon->bounce + ATTEST_HDR_LEN, ATTEST_CHUNK_MAX))
        return ATTEST_ST_BAD_ARGS;

    u64 id = alloc_tx_id(mon);
    s64 st = mon->ops->begin_collect(mon->ops_ctx, id, hdr + 32, &snap);
    if (st != ATTEST_ST_OK) {
        attest_memzero_explicit(hdr, sizeof(hdr));
        return st;
    }

    mon->tx_active = true;
    mon->tx_ready = false;
    mon->tx_id = id;
    mon->tx_start_ticks = now;
    mon->tx_snap = snap;
    memcpy(mon->tx_nonce, hdr + 32, ATTEST_NONCE_LEN);
    mon->tx_bundle_len = 0;
    mon->tx_expected_off = 0;
    attest_memzero_explicit(hdr, sizeof(hdr));

    regs[1] = id;
    return ATTEST_ST_OK;
}

static s64 handle_read(struct attest_monitor *mon, u64 regs[8])
{
    if (!unused_regs_zero(regs, 4))
        return ATTEST_ST_BAD_ARGS;

    u64 ipa = regs[1];
    u64 id = regs[2];
    u64 off64 = regs[3];

    if (ipa != mon->bounce_ipa || (ipa & (ATTEST_PAGE_SIZE - 1)) != 0)
        return ATTEST_ST_BAD_ARGS;
    if (!mon->tx_active || id == 0 || id != mon->tx_id)
        return ATTEST_ST_UNKNOWN_TX;

    u64 now = mon->ops->now_ticks(mon->ops_ctx);
    if (tx_expired(mon, now)) {
        tx_clear(mon, true);
        return ATTEST_ST_UNKNOWN_TX;
    }

    struct attest_state_snapshot cur;
    memset(&cur, 0, sizeof(cur));
    mon->ops->get_state(mon->ops_ctx, &cur);
    if (!cur.prereqs_met || cur.boot_epoch != mon->tx_snap.boot_epoch ||
        cur.key_gen != mon->tx_snap.key_gen || cur.pcr_gen != mon->tx_snap.pcr_gen) {
        tx_clear(mon, true);
        return ATTEST_ST_STATE_CHANGED;
    }

    if (!mon->tx_ready) {
        if (off64 != 0)
            return ATTEST_ST_BAD_ARGS;

        u32 total = 0;
        s64 st =
            mon->ops->poll_collect(mon->ops_ctx, id, mon->tx_bundle, ATTEST_BUNDLE_MAX, &total);
        if (st == ATTEST_ST_PENDING)
            return ATTEST_ST_PENDING;
        if (st != ATTEST_ST_OK) {
            tx_clear(mon, true);
            return st;
        }
        if (total > ATTEST_BUNDLE_MAX) {
            tx_clear(mon, true);
            return ATTEST_ST_TOO_LARGE;
        }
        if (attest_monitor_validate_bundle(mon->tx_bundle, total) != 0) {
            tx_clear(mon, true);
            return ATTEST_ST_INTERNAL;
        }
        /* Re-verify boot/key/PCR state immediately after poll_collect() completes. */
        memset(&cur, 0, sizeof(cur));
        mon->ops->get_state(mon->ops_ctx, &cur);
        if (!cur.prereqs_met || cur.boot_epoch != mon->tx_snap.boot_epoch ||
            cur.key_gen != mon->tx_snap.key_gen || cur.pcr_gen != mon->tx_snap.pcr_gen) {
            tx_clear(mon, true);
            return ATTEST_ST_STATE_CHANGED;
        }
        mon->tx_bundle_len = total;
        mon->tx_expected_off = 0;
        mon->tx_ready = true;
    }

    /* Sequential cursor enforcement: no gaps, overlaps, or past-end reads. */
    if (off64 != (u64)mon->tx_expected_off || off64 >= (u64)mon->tx_bundle_len)
        return ATTEST_ST_BAD_ARGS;

    u32 off = (u32)off64;
    u32 remain = mon->tx_bundle_len - off;
    u32 chunk = remain < ATTEST_CHUNK_MAX ? remain : ATTEST_CHUNK_MAX;

    /* Overwrite the entire 16 KiB bounce page atomically (header + chunk + zeros). */
    u8 *p = mon->bounce;
    put_le32(p + 0, ATTEST_MAGIC);
    put_le16(p + 4, ATTEST_ABI_VERSION);
    put_le16(p + 6, ATTEST_HDR_LEN);
    put_le64(p + 8, mon->tx_id);
    put_le32(p + 16, mon->tx_bundle_len);
    put_le32(p + 20, off);
    put_le32(p + 24, chunk);
    put_le32(p + 28, 0);
    memcpy(p + 32, mon->tx_nonce, ATTEST_NONCE_LEN);
    memcpy(p + ATTEST_HDR_LEN, mon->tx_bundle + off, chunk);
    if (chunk < ATTEST_CHUNK_MAX)
        memset(p + ATTEST_HDR_LEN + chunk, 0, ATTEST_CHUNK_MAX - chunk);
    attest_barrier();

    mon->tx_expected_off = off + chunk;
    regs[1] = mon->tx_bundle_len;
    regs[2] = chunk;
    return ATTEST_ST_OK;
}

static s64 handle_close(struct attest_monitor *mon, u64 regs[8])
{
    if (!unused_regs_zero(regs, 2))
        return ATTEST_ST_BAD_ARGS;

    u64 id = regs[1];
    if (!mon->tx_active || id == 0 || id != mon->tx_id)
        return ATTEST_ST_UNKNOWN_TX;

    u64 now = mon->ops->now_ticks(mon->ops_ctx);
    bool expired = tx_expired(mon, now);
    tx_clear(mon, true);

    return expired ? ATTEST_ST_UNKNOWN_TX : ATTEST_ST_OK;
}

AURA_XTEXT bool attest_monitor_call(struct attest_monitor *mon, u64 regs[8])
{
    if (!mon || !regs)
        return false;

    u64 fid = regs[0];
    s64 st;

    switch (fid) {
        case ATTEST_SMC_INFO:
            st = handle_info(mon, regs);
            if (st != ATTEST_ST_OK)
                regs[1] = regs[2] = regs[3] = 0;
            break;
        case ATTEST_SMC_BEGIN:
            st = handle_begin(mon, regs);
            if (st != ATTEST_ST_OK)
                regs[1] = 0;
            regs[2] = regs[3] = 0;
            break;
        case ATTEST_SMC_READ:
            st = handle_read(mon, regs);
            if (st != ATTEST_ST_OK)
                regs[1] = regs[2] = 0;
            regs[3] = 0;
            break;
        case ATTEST_SMC_CLOSE:
            st = handle_close(mon, regs);
            regs[1] = regs[2] = regs[3] = 0;
            break;
        default:
            return false;
    }

    regs[0] = (u64)st;
    return true;
}
