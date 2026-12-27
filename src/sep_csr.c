/* SPDX-License-Identifier: MIT */

/*
 * Stage 2 SEP Configuration Seal Register (CSR) measured boot & handoff.
 *
 * Builds the binary AURMBL01 event log, encodes SKS EP 0x12 op 0x1a / sub_op 0x12
 * (sealed_hashes_set) V1 OOL requests, optionally attaches SEP and ratchet-locks
 * the canonical Aurora slot before OS handoff, and exports /chosen/aurora,sep-handoff
 * plus separate no-map reservations for the five DMA buffers and the event log.
 */

#ifndef SEP_CSR_HOST
#include "../build/build_cfg.h"
#endif

#include "sep_csr.h"
#include "sep_xarm.h"

#ifdef SEP_CSR_HOST
#include <stdio.h>
#include <string.h>
#else
#include "adt.h"
#include "asc.h"
#include "dart.h"
#include "memory.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#endif

#include "libfdt/libfdt.h"

extern void aura_sha256(const void *data, size_t size, u8 digest[SEP_CSR_SHA256_LEN]);

/* Canonical Aurora Measured Boot Slot UUID: UUIDv5(DNS, "aurora.silicon.measured-boot.v1") */
const u8 sep_csr_slot_uuid[SEP_CSR_SLOT_UUID_LEN] = {
    0xeb, 0xf9, 0x55, 0xd9, 0xc5, 0x65, 0x5d, 0x26, 0xa5, 0x9b, 0xab, 0xed, 0xaa, 0xfd, 0xcc, 0x7f,
};

#ifdef SEP_CSR_HOST
#define TP_SEND(tp, m0, m1)     ((tp)->send_msg((tp)->ctx, (m0), (m1)))
#define TP_RECV(tp, m0, m1, to) ((tp)->recv_msg((tp)->ctx, (m0), (m1), (to)))
#define TP_NOW_US(tp)           ((tp)->now_us ? (tp)->now_us((tp)->ctx) : 0ULL)
#define TP_DMA_TO(tp, a, n)                                                                        \
    do {                                                                                           \
        if ((tp)->dma_to_dev)                                                                      \
            (tp)->dma_to_dev((tp)->ctx, (a), (n));                                                 \
    } while (0)
#define TP_DMA_FROM(tp, a, n)                                                                      \
    do {                                                                                           \
        if ((tp)->dma_from_dev)                                                                    \
            (tp)->dma_from_dev((tp)->ctx, (a), (n));                                               \
    } while (0)
#define TP_XARM(tp, h, m0, m1) ((tp)->xarm_service ? (tp)->xarm_service((tp), (h), (m0), (m1)) : -1)
#define TP_XARM_READY(tp, h)   ((tp)->xarm_ready ? (tp)->xarm_ready((tp), (h)) : 0)
#else
static int asc_tp_send(void *ctx, u64 msg0, u32 msg1);
static int asc_tp_recv(void *ctx, u64 *msg0, u32 *msg1, u32 timeout_us);
#define TP_SEND(tp, m0, m1)     asc_tp_send((tp)->ctx, (m0), (m1))
#define TP_RECV(tp, m0, m1, to) asc_tp_recv((tp)->ctx, (m0), (m1), (to))
#define TP_NOW_US(tp)           ticks_to_usecs(get_ticks())
#define TP_DMA_TO(tp, a, n)     dc_cvac_range((a), (n))
#define TP_DMA_FROM(tp, a, n)   dc_civac_range((a), (n))
#define TP_XARM(tp, h, m0, m1)  sep_xarm_service((tp), (h), (m0), (m1))
#define TP_XARM_READY(tp, h)    sep_xarm_release_query((tp), (h))
#endif

static const u8 mbl_domain_prefix[14] = "AURORA-MBL-V1";

/* ---- Endianness helpers (strict-alignment safe) ---- */

#ifdef SEP_CSR_HOST
static __attribute__((noinline)) void put_le32(u8 *p, u32 v)
{
    for (int i = 0; i < 4; i++, v >>= 8)
        p[i] = (u8)v;
}

static __attribute__((noinline)) void put_le64(u8 *p, u64 v)
{
    put_le32(p, (u32)v);
    put_le32(p + 4, (u32)(v >> 32));
}

static __attribute__((noinline)) u32 get_le32(const u8 *p)
{
    u32 v = 0;
    for (int i = 3; i >= 0; i--)
        v = (v << 8) | p[i];
    return v;
}
#endif

static inline void put_le32_aligned(u8 *p, u32 v)
{
#ifdef SEP_CSR_HOST
    put_le32(p, v);
#else
    *(u32 *)(void *)p = v;
#endif
}

static inline void put_le64_aligned(u8 *p, u64 v)
{
#ifdef SEP_CSR_HOST
    put_le64(p, v);
#else
    *(u64 *)(void *)p = v;
#endif
}

static __attribute__((noinline)) u64 get_be64(const u8 *p)
{
    u64 v = 0;
    for (int i = 0; i < 8; i++)
        v = (v << 8) | p[i];
    return v;
}

#ifdef SEP_CSR_HOST
static __attribute__((noinline)) void put_be32(u8 *p, u32 v)
{
    for (int i = 3; i >= 0; i--, v >>= 8)
        p[i] = (u8)v;
}

static __attribute__((noinline)) void put_be64(u8 *p, u64 v)
{
    put_be32(p, (u32)(v >> 32));
    put_be32(p + 4, (u32)v);
}
#else
static __attribute__((noinline)) void put_be64(u8 *p, u64 v)
{
    for (int i = 7; i >= 0; i--, v >>= 8)
        p[i] = (u8)v;
}
#endif

/* ---- Standalone FIPS 180-4 SHA-384 (low stack, streaming) ---- */

static const u64 sha512_k[80] = {
    0x428a2f98d728ae22ULL, 0x7137449123ef65cdULL, 0xb5c0fbcfec4d3b2fULL, 0xe9b5dba58189dbbcULL,
    0x3956c25bf348b538ULL, 0x59f111f1b605d019ULL, 0x923f82a4af194f9bULL, 0xab1c5ed5da6d8118ULL,
    0xd807aa98a3030242ULL, 0x12835b0145706fbeULL, 0x243185be4ee4b28cULL, 0x550c7dc3d5ffb4e2ULL,
    0x72be5d74f27b896fULL, 0x80deb1fe3b1696b1ULL, 0x9bdc06a725c71235ULL, 0xc19bf174cf692694ULL,
    0xe49b69c19ef14ad2ULL, 0xefbe4786384f25e3ULL, 0x0fc19dc68b8cd5b5ULL, 0x240ca1cc77ac9c65ULL,
    0x2de92c6f592b0275ULL, 0x4a7484aa6ea6e483ULL, 0x5cb0a9dcbd41fbd4ULL, 0x76f988da831153b5ULL,
    0x983e5152ee66dfabULL, 0xa831c66d2db43210ULL, 0xb00327c898fb213fULL, 0xbf597fc7beef0ee4ULL,
    0xc6e00bf33da88fc2ULL, 0xd5a79147930aa725ULL, 0x06ca6351e003826fULL, 0x142929670a0e6e70ULL,
    0x27b70a8546d22ffcULL, 0x2e1b21385c26c926ULL, 0x4d2c6dfc5ac42aedULL, 0x53380d139d95b3dfULL,
    0x650a73548baf63deULL, 0x766a0abb3c77b2a8ULL, 0x81c2c92e47edaee6ULL, 0x92722c851482353bULL,
    0xa2bfe8a14cf10364ULL, 0xa81a664bbc423001ULL, 0xc24b8b70d0f89791ULL, 0xc76c51a30654be30ULL,
    0xd192e819d6ef5218ULL, 0xd69906245565a910ULL, 0xf40e35855771202aULL, 0x106aa07032bbd1b8ULL,
    0x19a4c116b8d2d0c8ULL, 0x1e376c085141ab53ULL, 0x2748774cdf8eeb99ULL, 0x34b0bcb5e19b48a8ULL,
    0x391c0cb3c5c95a63ULL, 0x4ed8aa4ae3418acbULL, 0x5b9cca4f7763e373ULL, 0x682e6ff3d6b2b8a3ULL,
    0x748f82ee5defb2fcULL, 0x78a5636f43172f60ULL, 0x84c87814a1f0ab72ULL, 0x8cc702081a6439ecULL,
    0x90befffa23631e28ULL, 0xa4506cebde82bde9ULL, 0xbef9a3f7b2c67915ULL, 0xc67178f2e372532bULL,
    0xca273eceea26619cULL, 0xd186b8c721c0c207ULL, 0xeada7dd6cde0eb1eULL, 0xf57d4f7fee6ed178ULL,
    0x06f067aa72176fbaULL, 0x0a637dc5a2c898a6ULL, 0x113f9804bef90daeULL, 0x1b710b35131c471bULL,
    0x28db77f523047d84ULL, 0x32caab7b40c72493ULL, 0x3c9ebe0a15c9bebcULL, 0x431d67c49c100d4cULL,
    0x4cc5d4becb3e42b6ULL, 0x597f299cfc657e2aULL, 0x5fcb6fab3ad6faecULL, 0x6c44198c4a475817ULL,
};

static inline u64 ror64(u64 x, unsigned int n)
{
    return (x >> n) | (x << (64u - n));
}

static void sha384_compress(u64 h[8], const u8 block[128])
{
    u64 w[16];
    u64 a = h[0], b = h[1], c = h[2], d = h[3];
    u64 e = h[4], f = h[5], g = h[6], k = h[7];

    for (unsigned int i = 0; i < 80; i++) {
        u64 wi;
        if (i < 16) {
            wi = w[i] = get_be64(block + 8u * i);
        } else {
            u64 s0 = ror64(w[(i + 1u) & 15u], 1) ^ ror64(w[(i + 1u) & 15u], 8) ^
                     (w[(i + 1u) & 15u] >> 7);
            u64 s1 = ror64(w[(i + 14u) & 15u], 19) ^ ror64(w[(i + 14u) & 15u], 61) ^
                     (w[(i + 14u) & 15u] >> 6);
            wi = w[i & 15u] + s0 + w[(i + 9u) & 15u] + s1;
            w[i & 15u] = wi;
        }
        u64 s1e = ror64(e, 14) ^ ror64(e, 18) ^ ror64(e, 41);
        u64 ch = (e & f) ^ (~e & g);
        u64 t1 = k + s1e + ch + sha512_k[i] + wi;
        u64 s0a = ror64(a, 28) ^ ror64(a, 34) ^ ror64(a, 39);
        u64 maj = (a & b) ^ (a & c) ^ (b & c);
        u64 t2 = s0a + maj;

        k = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }

    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
    h[5] += f;
    h[6] += g;
    h[7] += k;
}

static const u64 sha384_iv[8] = {
    0xcbbb9d5dc1059ed8ULL, 0x629a292a367cd507ULL, 0x9159015a3070dd17ULL, 0x152fecd8f70e5939ULL,
    0x67332667ffc00b31ULL, 0x8eb44a8768581511ULL, 0xdb0c2e0d64f98fa7ULL, 0x47b5481dbefa4fa4ULL,
};

#ifdef SEP_CSR_HOST
SEP_CSR_EXPORT void sep_sha384_init(struct sep_sha384_ctx *ctx)
{
    memcpy(ctx->h, sha384_iv, sizeof(sha384_iv));
    ctx->total_lo = 0;
    ctx->total_hi = 0;
    ctx->buf_len = 0;
}

SEP_CSR_EXPORT void sep_sha384_update(struct sep_sha384_ctx *ctx, const void *data, size_t len)
{
    const u8 *p = data;
    u64 prev = ctx->total_lo;
    ctx->total_lo += (u64)len;
    if (ctx->total_lo < prev)
        ctx->total_hi++;
    while (len) {
        size_t take = 128u - ctx->buf_len;
        if (take > len)
            take = len;
        memcpy(ctx->buf + ctx->buf_len, p, take);
        ctx->buf_len += take;
        p += take;
        len -= take;
        if (ctx->buf_len == 128u) {
            sha384_compress(ctx->h, ctx->buf);
            ctx->buf_len = 0;
        }
    }
}

SEP_CSR_EXPORT void sep_sha384_final(struct sep_sha384_ctx *ctx, u8 out[SEP_CSR_DIGEST_LEN])
{
    u64 bits_hi = (ctx->total_hi << 3) | (ctx->total_lo >> 61);
    u64 bits_lo = ctx->total_lo << 3;

    ctx->buf[ctx->buf_len++] = 0x80u;
    if (ctx->buf_len > 112u) {
        memset(ctx->buf + ctx->buf_len, 0, 128u - ctx->buf_len);
        sha384_compress(ctx->h, ctx->buf);
        ctx->buf_len = 0;
    }
    memset(ctx->buf + ctx->buf_len, 0, 112u - ctx->buf_len);
    put_be64(ctx->buf + 112u, bits_hi);
    put_be64(ctx->buf + 120u, bits_lo);
    sha384_compress(ctx->h, ctx->buf);

    for (unsigned int i = 0; i < 6; i++)
        put_be64(out + 8u * i, ctx->h[i]);
    ctx->buf_len = 0;
}

SEP_CSR_EXPORT void sep_sha384(const void *data, size_t len, u8 out[SEP_CSR_DIGEST_LEN])
{
    struct sep_sha384_ctx ctx;
    sep_sha384_init(&ctx);
    if (len)
        sep_sha384_update(&ctx, data, len);
    sep_sha384_final(&ctx, out);
}
#else
static void sep_sha384(const void *data, size_t len, u8 out[SEP_CSR_DIGEST_LEN])
{
    u64 h[8];
    memcpy(h, sha384_iv, sizeof(sha384_iv));

    const u8 *p = data;
    size_t rem = len;
    while (rem >= 128u) {
        sha384_compress(h, p);
        p += 128u;
        rem -= 128u;
    }

    u8 tail[128];
    memset(tail, 0, sizeof(tail));
    if (rem)
        memcpy(tail, p, rem);
    tail[rem] = 0x80u;
    if (rem >= 112u) {
        sha384_compress(h, tail);
        memset(tail, 0, sizeof(tail));
    }
    put_be64(tail + 112u, (u64)len >> 61);
    put_be64(tail + 120u, (u64)len << 3);
    sha384_compress(h, tail);

    for (unsigned int i = 0; i < 6; i++)
        put_be64(out + 8u * i, h[i]);
}
#endif

/* ---- AURMBL01 event log construction ---- */

static struct sep_csr_log g_csr_log;
#ifdef SEP_CSR_HOST
static bool g_csr_log_inited;
#endif

#ifdef SEP_CSR_HOST
static bool valid_component_label(const char *s, size_t *out_len)
{
    if (!s || !s[0])
        return false;
    size_t n = 0;
    while (s[n]) {
        unsigned char c = (unsigned char)s[n];
        if (c < 0x20u || c > 0x7eu || n >= 63u)
            return false;
        n++;
    }
    if (out_len)
        *out_len = n;
    return true;
}

static bool valid_slot_flags(u32 flags)
{
    return flags == SEP_CSR_FLAG_NONE || flags == SEP_CSR_FLAG_RACHET_LOCK;
}
#endif

#ifdef SEP_CSR_HOST
SEP_CSR_EXPORT void sep_csr_log_init(struct sep_csr_log *log)
{
    if (!log)
        return;
    memset(log, 0, sizeof(*log));
    memcpy(log->slot_uuid, sep_csr_slot_uuid, SEP_CSR_SLOT_UUID_LEN);
}
#endif

SEP_CSR_EXPORT int sep_csr_entry_digest(const struct aurora_mbl_entry *entry,
                                        u8 out[SEP_CSR_DIGEST_LEN])
{
#ifdef SEP_CSR_HOST
    if (!entry || !out)
        return -1;

    size_t comp_len = 0;
    while (comp_len < sizeof(entry->component) && entry->component[comp_len] != '\0') {
        if ((unsigned char)entry->component[comp_len] > 0x7fu)
            return -1;
        comp_len++;
    }
    if (!comp_len || comp_len >= sizeof(entry->component))
        return -1;
    for (size_t i = comp_len; i < sizeof(entry->component); i++) {
        if (entry->component[i] != '\0')
            return -1;
    }
#else
    size_t comp_len = strlen(entry->component);
#endif

    u8 pre[sizeof(mbl_domain_prefix) + 8u + sizeof(entry->component) + SEP_CSR_DIGEST_LEN];
    size_t pos = 0;
    memcpy(pre, mbl_domain_prefix, sizeof(mbl_domain_prefix));
    pos += sizeof(mbl_domain_prefix);
#ifdef SEP_CSR_HOST
    put_le32(pre + pos, entry->event_type);
    put_le32(pre + pos + 4u, entry->verdict);
#else
    /* Little-endian AArch64 event_type and verdict are contiguous (_Static_assert). */
    memcpy(pre + pos, &entry->event_type, 8u);
#endif
    pos += 8u;
    memcpy(pre + pos, entry->component, comp_len + 1u);
    pos += comp_len + 1u;
    memcpy(pre + pos, entry->component_sha384, SEP_CSR_DIGEST_LEN);
    pos += SEP_CSR_DIGEST_LEN;
    sep_sha384(pre, pos, out);
    return 0;
}

static int record_failure(struct sep_csr_log *log)
{
    if (log)
        log->record_failed = true;
    return -1;
}

SEP_CSR_EXPORT int sep_csr_record_digest_to(struct sep_csr_log *log, u32 event_type, u32 verdict,
                                            const char *component, size_t data_len,
                                            const u8 component_sha384[SEP_CSR_DIGEST_LEN])
{
    size_t comp_len;
#ifdef SEP_CSR_HOST
    if (!log || log->record_failed || !component_sha384 || log->finalized ||
        log->count >= AURORA_MBL_MAX_ENTRIES || data_len > UINT32_MAX ||
        !valid_component_label(component, &comp_len))
        return record_failure(log);
#else
    if (log->finalized || log->count >= AURORA_MBL_MAX_ENTRIES || !component ||
        !(comp_len = strlen(component)) || comp_len >= 64u)
        return record_failure(log);
#endif

    /* An appraisal by component name must select exactly one event. */
    for (u32 i = 0; i < log->count; i++)
        if (!strcmp(log->entries[i].component, component))
            return record_failure(log);

    struct aurora_mbl_entry *e = &log->entries[log->count];
    memset(e, 0, sizeof(*e));
    e->seq = log->count;
    e->event_type = event_type;
    e->verdict = verdict;
    e->data_len = data_len;
    memcpy(e->component_sha384, component_sha384, SEP_CSR_DIGEST_LEN);
    memcpy(e->component, component, comp_len);
    log->count++;
    return 0;
}

SEP_CSR_EXPORT int sep_csr_record_to(struct sep_csr_log *log, u32 event_type, u32 verdict,
                                     const char *component, const void *data, size_t len)
{
#ifdef SEP_CSR_HOST
    if (!log || log->record_failed || (!data && len) || len > UINT32_MAX)
        return record_failure(log);
#else
    if (log->record_failed || (!data && len) || len > UINT32_MAX)
        return record_failure(log);
#endif

    u8 digest[SEP_CSR_DIGEST_LEN];
    sep_sha384(data ? data : "", len, digest);
    return sep_csr_record_digest_to(log, event_type, verdict, component, len, digest);
}

SEP_CSR_EXPORT int sep_csr_finalize_log(struct sep_csr_log *log, u32 slot_flags, void *out_buf,
                                        size_t out_cap, size_t *out_len)
{
#ifdef SEP_CSR_HOST
    if (!log || log->record_failed || log->count == 0 || log->count > AURORA_MBL_MAX_ENTRIES ||
        !valid_slot_flags(slot_flags))
        return -1;
#endif

    size_t total_bytes = AURORA_MBL_HEADER_SIZE + (size_t)log->count * AURORA_MBL_ENTRY_SIZE;
    if (out_buf && out_cap < total_bytes)
        return -1;

    u8 evs[AURORA_MBL_MAX_ENTRIES * SEP_CSR_DIGEST_LEN];
    for (u32 i = 0; i < log->count; i++) {
        if (log->entries[i].seq != i ||
            sep_csr_entry_digest(&log->entries[i], evs + (size_t)i * SEP_CSR_DIGEST_LEN))
            return -1;
    }
    sep_sha384(evs, (size_t)log->count * SEP_CSR_DIGEST_LEN, log->final_digest);
    log->slot_flags = slot_flags;
    log->finalized = true;

    if (out_buf) {
        u8 *p = out_buf;
#ifdef SEP_CSR_HOST
        memcpy(p, AURORA_MBL_MAGIC_STR, 8);
        put_le32(p + 8, AURORA_MBL_VERSION);
        put_le32(p + 12, log->count);
        put_le32(p + 16, log->slot_flags);
        put_le32(p + 20, (u32)total_bytes);
        memcpy(p + 24, log->slot_uuid, SEP_CSR_SLOT_UUID_LEN);
        memcpy(p + 40, log->final_digest, SEP_CSR_DIGEST_LEN);

        p += AURORA_MBL_HEADER_SIZE;
        for (u32 i = 0; i < log->count; i++) {
            const struct aurora_mbl_entry *e = &log->entries[i];
            put_le32(p + 0, e->seq);
            put_le32(p + 4, e->event_type);
            put_le32(p + 8, e->verdict);
            put_le32(p + 12, e->data_len);
            memcpy(p + 16, e->component_sha384, SEP_CSR_DIGEST_LEN);
            memcpy(p + 64, e->component, sizeof(e->component));
            p += AURORA_MBL_ENTRY_SIZE;
        }
#else
        /* Little-endian AArch64 structs match wire layout (_Static_assert). */
        struct aurora_mbl_header *hdr = out_buf;
        memcpy(hdr->magic, AURORA_MBL_MAGIC_STR, 8);
        hdr->version = AURORA_MBL_VERSION;
        hdr->count = log->count;
        hdr->slot_flags = log->slot_flags;
        hdr->total_bytes = (u32)total_bytes;
        memcpy(hdr->slot_uuid, sep_csr_slot_uuid, SEP_CSR_SLOT_UUID_LEN);
        memcpy(hdr->final_digest, log->final_digest, SEP_CSR_DIGEST_LEN);
        memcpy(p + AURORA_MBL_HEADER_SIZE, log->entries,
               (size_t)log->count * AURORA_MBL_ENTRY_SIZE);
#endif
    }

    if (out_len)
        *out_len = total_bytes;
    return 0;
}

#ifdef SEP_CSR_HOST
static void ensure_global_log(void)
{
    if (!g_csr_log_inited) {
        sep_csr_log_init(&g_csr_log);
        g_csr_log_inited = true;
    }
}

void sep_csr_reset(void)
{
    sep_csr_log_init(&g_csr_log);
    g_csr_log_inited = true;
}

const struct sep_csr_log *sep_csr_get_log(void)
{
    ensure_global_log();
    return &g_csr_log;
}

u32 sep_csr_count(void)
{
    return g_csr_log_inited ? g_csr_log.count : 0;
}
#else
static inline void ensure_global_log(void)
{
}

static inline u32 sep_csr_count(void)
{
    return g_csr_log.count;
}
#endif

void sep_csr_record_failed(void)
{
    ensure_global_log();
    g_csr_log.record_failed = true;
}

u32 sep_csr_event_type_for_component(const char *component)
{
    static const char tbl[] = "\x01"
                              "stage1-info\0"
                              "\x01"
                              "stage1\0"
                              "\x02"
                              "stage2\0"
                              "\x02"
                              "next-stage\0"
                              "\x02"
                              "payloads\0"
                              "\x03"
                              "u-boot\0"
                              "\x03"
                              "uboot\0"
                              "\x04"
                              "dtb\0"
                              "\x04"
                              "esp-dtb\0"
                              "\x06"
                              "esp-initramfs\0"
                              "\x06"
                              "initramfs\0"
                              "\x06"
                              "initrd\0"
                              "\x07"
                              "cmdline\0"
                              "\x07"
                              "bootargs\0"
                              "\x08"
                              "secboot-policy\0"
                              "\x09"
                              "uki\0";
    if (!component)
        return AURORA_MBL_EVENT_KERNEL;
    for (const char *p = tbl; *p;) {
        u8 type = (u8)*p++;
        if (!strcmp(component, p))
            return type;
        p += strlen(p) + 1;
    }
    return AURORA_MBL_EVENT_KERNEL;
}

int sep_csr_record(u32 event_type, u32 verdict, const char *component, const void *data, size_t len)
{
    ensure_global_log();
    return sep_csr_record_to(&g_csr_log, event_type, verdict, component, data, len);
}

/* ---- SKS EP 0x12 / op 0x1a / sub_op 0x12 (sealed_hashes_set) encoders ---- */

SEP_CSR_EXPORT int sep_csr_build_der(const u8 uuid[SEP_CSR_SLOT_UUID_LEN], u32 flags,
                                     const u8 *digest, size_t digest_len, u8 *out, size_t out_cap,
                                     size_t *out_len)
{
#ifdef SEP_CSR_HOST
    if (!uuid || !out || digest_len > SEP_CSR_DIGEST_LEN || (digest_len && !digest))
        return -1;

    /* Minimal big-endian positive DER INTEGER (flags) */
    u8 be[4];
    put_be32(be, flags);
    size_t i = 0;
    while (i < 3u && !be[i])
        i++;
    size_t lead = (be[i] & 0x80u) ? 1u : 0u;
    size_t int_len = (4u - i) + lead;
    /* Inner length is at most 18 + 7 + 50 = 75 < 128, so short-form DER length always applies. */
    size_t inner_len = 2u + SEP_CSR_SLOT_UUID_LEN + 2u + int_len + 2u + digest_len;
    if (out_cap < 2u + inner_len)
        return -1;
#else
    (void)out_cap;
    /* Stage 2 only passes flags in {0, 2, 3}, always a 1-byte DER INTEGER. */
    size_t inner_len = 2u + SEP_CSR_SLOT_UUID_LEN + 3u + 2u + digest_len;
#endif

    size_t pos = 0;
    out[pos++] = 0x30u;
    out[pos++] = (u8)inner_len;
    out[pos++] = 0x04u;
    out[pos++] = SEP_CSR_SLOT_UUID_LEN;
    memcpy(out + pos, uuid, SEP_CSR_SLOT_UUID_LEN);
    pos += SEP_CSR_SLOT_UUID_LEN;
    out[pos++] = 0x02u;
#ifdef SEP_CSR_HOST
    out[pos++] = (u8)int_len;
    if (lead)
        out[pos++] = 0x00u;
    memcpy(out + pos, be + i, 4u - i);
    pos += 4u - i;
#else
    out[pos++] = 1u;
    out[pos++] = (u8)flags;
#endif
    out[pos++] = 0x04u;
    out[pos++] = (u8)digest_len;
    if (digest_len) {
        memcpy(out + pos, digest, digest_len);
        pos += digest_len;
    }

    if (out_len)
        *out_len = pos;
    return 0;
}

SEP_CSR_EXPORT int sep_csr_build_sks_image(u64 timestamp_us, const u8 *der, size_t der_len, u8 *out,
                                           size_t out_cap, size_t *out_len)
{
#ifdef SEP_CSR_HOST
    if (!der || !der_len || !out || der_len > SEP_CSR_MAX_DER_LEN)
        return -1;
#endif

    size_t body_len = (0x18u + der_len + 3u) & ~(size_t)3u;
    size_t total_len = SEP_CSR_V1_HEADER_WIRE + body_len;
#ifdef SEP_CSR_HOST
    if (total_len > SEP_CSR_MAX_IMAGE_LEN || out_cap < total_len)
        return -1;
#else
    (void)out_cap;
#endif

    memset(out, 0, total_len);
    put_le32_aligned(out, SEP_CSR_V1_HEADER_SIZE);

    u8 *hdr = out + 4u;
    put_le32_aligned(hdr + 0x10u, 1u);
    put_le64_aligned(hdr + 0x14u, timestamp_us);

    u8 *body = out + SEP_CSR_V1_HEADER_WIRE;
    put_le64_aligned(body + 0x04u, SEP_CSR_SKS_CLIENT_ID);
    put_le32_aligned(body + 0x0cu, SEP_CSR_SKS_SUBOP_SET_HASH);
    put_le32_aligned(body + 0x10u, (u32)SEP_CSR_SKS_BAG_NONE);
    put_le32_aligned(body + 0x14u, (u32)der_len);
    memcpy(body + 0x18u, der, der_len);

    /* V1 MAC: truncated SHA-256 (16 bytes) over hdr[0x10..0x48] || body (excluding hdr[0x48..0x50])
     */
    const size_t hdr_span = SEP_CSR_V1_DIGEST_END - SEP_CSR_V1_DIGEST_START;
    u8 mac_in[SEP_CSR_MAX_IMAGE_LEN];
    u8 mac[SEP_CSR_SHA256_LEN];
    memcpy(mac_in, hdr + SEP_CSR_V1_DIGEST_START, hdr_span);
    memcpy(mac_in + hdr_span, body, body_len);
    aura_sha256(mac_in, hdr_span + body_len, mac);
    memcpy(hdr, mac, 16u);

    if (out_len)
        *out_len = total_len;
    return 0;
}

SEP_CSR_EXPORT u8 sep_csr_sks_seq_wire(u32 counter)
{
    return (u8)(0x60u | ((u8)counter & (u8)~0x60u));
}

SEP_CSR_EXPORT u64 sep_csr_encode_mbox(u8 seq, u16 image_len)
{
    return (u64)SEP_CSR_EP_SKS | ((u64)SEP_CSR_SKS_OP_GENERIC << 8) | ((u64)seq << 16) |
           ((u64)image_len << 48);
}

SEP_CSR_EXPORT int sep_csr_parse_sks_response(const u8 *resp, size_t resp_len, s32 *sks_status)
{
#ifdef SEP_CSR_HOST
    if (!resp || !sks_status || resp_len < 4u)
        return -1;
#else
    if (resp_len < 4u)
        return -1;
#endif
#ifdef SEP_CSR_HOST
    u32 hdr_size = get_le32(resp);
#else
    u32 hdr_size = *(const u32 *)(const void *)resp;
#endif
    if (hdr_size < 0x14u || hdr_size > resp_len - 4u)
        return -1;
    size_t body_off = 4u + (size_t)hdr_size;
    if (resp_len - body_off < 4u)
        return -1;
#ifdef SEP_CSR_HOST
    *sks_status = (s32)get_le32(resp + body_off);
#else
    u32 raw;
    memcpy(&raw, resp + body_off, sizeof(raw));
    *sks_status = (s32)raw;
#endif
    return 0;
}

/* ---- SEP shmem table & mailbox attach / ratchet-lock helpers ---- */

static inline size_t align_up_sz(size_t v, size_t a)
{
    return (v + a - 1u) & ~(a - 1u);
}

SEP_CSR_EXPORT int sep_csr_build_shmem(void *buf, size_t capacity, const char first_fourcc[4],
                                       const void *opla, size_t opla_len, const void *ipis,
                                       size_t ipis_len)
{
    const size_t payload_base = 0x4000u;
    const size_t payload_align = 0x4000u;
    const size_t cinp_min_size = 0x8000u;

#ifdef SEP_CSR_HOST
    if (!buf || !first_fourcc || !opla || !opla_len || !ipis || !ipis_len)
        return -1;
#endif
    if (opla_len > capacity || ipis_len > capacity)
        return -1;

    size_t cinp_off = payload_base;
    size_t cinp_size = cinp_min_size;
    size_t opla_off = cinp_off + cinp_size;
    size_t opla_size = align_up_sz(opla_len + 4u, payload_align);
    size_t ipis_off = opla_off + opla_size;
    size_t ipis_size = align_up_sz(ipis_len + 4u, payload_align);
    if (ipis_off + ipis_size > capacity)
        return -1;

    u8 *p = buf;
    memset(p, 0, capacity);

    /* Payloads first */
    put_le32_aligned(p + cinp_off, 1u);
    p[cinp_off + 4u] = 0u;

    put_le32_aligned(p + opla_off, (u32)opla_len);
    memcpy(p + opla_off + 4u, opla, opla_len);

    put_le32_aligned(p + ipis_off, (u32)ipis_len);
    memcpy(p + ipis_off + 4u, ipis, ipis_len);

    /* 16-byte directory entries at base (fourcc[4], u32 size, u64 offset) */
    const u32 sizes[4] = {(u32)cinp_size, (u32)opla_size, (u32)ipis_size, 0};
    static const char tail_cc[] = "OPLAIPISllun";
    u64 cur = payload_base;
    for (size_t i = 0; i < 4; i++) {
        memcpy(p + i * 16u, i ? tail_cc + (i - 1u) * 4u : first_fourcc, 4u);
        put_le32_aligned(p + i * 16u + 4u, sizes[i]);
        put_le64_aligned(p + i * 16u + 8u, i < 3 ? cur : 0ULL);
        cur += sizes[i];
    }

    return 0;
}

SEP_CSR_EXPORT u64 sep_csr_encode_shmem_reg(u64 iova, u32 size)
{
    return (u64)SEP_CSR_EP_SHMEM | (((u64)size >> 12) << 16) | ((iova >> 12) << 32);
}

static bool has_discovered_ep(const struct sep_csr_handoff *h, u8 ep_id)
{
    return memchr(h->discovered_endpoints, ep_id, h->discovered_endpoint_count) != NULL;
}

static int handle_async_msg(const struct sep_csr_transport *tp, struct sep_csr_handoff *h, u64 msg0,
                            u32 msg1)
{
    u8 ep = (u8)msg0;
    u8 ty = (u8)(msg0 >> 16);
    u8 param = (u8)(msg0 >> 24);
    if (ep == SEP_CSR_EP_XARM)
        return TP_XARM(tp, h, msg0, msg1);
    if (ep != SEP_CSR_EP_DISCOVER ||
        (ty != SEP_CSR_DISCOVER_DESCRIPTOR && ty != SEP_CSR_DISCOVER_CONFIG))
        return 0;

    /* Linux replays both descriptors and configs in arrival order, including repeats. */
    if (h->discovered_message_count >= SEP_CSR_MAX_MESSAGES ||
        h->discovered_endpoint_count > SEP_CSR_MAX_ENDPOINTS)
        return -1;
    h->discovered_messages[h->discovered_message_count++] = msg0;
    if (!has_discovered_ep(h, param)) {
        if (h->discovered_endpoint_count >= SEP_CSR_MAX_ENDPOINTS)
            return -1;
        h->discovered_endpoints[h->discovered_endpoint_count++] = param;
    }
    return 0;
}

static int wait_for_endpoint(const struct sep_csr_transport *tp, struct sep_csr_handoff *h,
                             u8 endpoint, u32 timeout_us)
{
    u64 start = TP_NOW_US(tp);
    for (unsigned int i = 0; i < 256; i++) {
        if (has_discovered_ep(h, endpoint))
            return 0;
        u64 elapsed = TP_NOW_US(tp) - start;
        u64 msg0;
        u32 msg1;
        if (elapsed >= timeout_us || TP_RECV(tp, &msg0, &msg1, timeout_us - elapsed) ||
            handle_async_msg(tp, h, msg0, msg1))
            return -1;
    }
    return -1;
}

/*
 * Start a cold SEP: the boot loader left its firmware image in memory but did not start it (no
 * sepfw-booted in the ADT). Same sequence as Linux on such a SEP (drivers/soc/apple/sep.rs,
 * attach_m1 and on_boot): TZ0 on the boot endpoint, its two acknowledgements, then the image
 * address (IMG4) and the shared-memory table (SET_SHMEM), then the IMG4 acknowledgement. Nothing
 * can undo TZ0, so every argument is checked before it is sent; after it, any message out of
 * order, a timeout or a failed send fails closed and the caller stops the boot.
 */
/*
 * Cold means the firmware left the SEP image in memory and said nothing about starting it: no
 * sepfw-booted property at all (any value, even 0, counts as possibly running) and a non-empty
 * SEPFW range. Decided from this boot's ADT, never from a chip list.
 */
SEP_CSR_EXPORT bool sep_csr_sep_is_cold(bool has_sepfw_booted, int sepfw_len, const u64 sepfw[2])
{
    return !has_sepfw_booted && sepfw_len == (int)(2 * sizeof(u64)) && sepfw && sepfw[0] &&
           sepfw[1] && sepfw[0] <= UINT64_MAX - sepfw[1];
}

SEP_CSR_EXPORT int sep_csr_cold_boot(const struct sep_csr_transport *tp, struct sep_csr_handoff *h)
{
#ifdef SEP_CSR_HOST
    if (!tp || !tp->send_msg || !tp->recv_msg || !tp->now_us || !h)
        return -1;
#endif
    const u64 fw = h->cold_fw_iova, shm = h->shmem_iova;
    const u32 budget = h->boot_timeout_us;
    if (!fw || !shm || !budget || h->flags || ((fw | shm) & 0xfffu) || (fw >> 12) > 0xffffffffULL ||
        (shm >> 12) > 0xffffffffULL)
        return -1;

    const u64 tz0 = (u64)SEP_CSR_EP_BOOT | ((u64)SEP_CSR_BOOT_TZ0 << 16);
    const u64 img4 = (u64)SEP_CSR_EP_BOOT | ((u64)SEP_CSR_BOOT_IMG4 << 16) | ((fw >> 12) << 32);
    const u64 set_shmem =
        (u64)SEP_CSR_EP_SHMEM | ((u64)SEP_CSR_SET_SHMEM << 16) | ((shm >> 12) << 32);

    u64 start = TP_NOW_US(tp);
    if (TP_SEND(tp, tz0, 0) != 0)
        return -1;
    bool handed = false;
    for (unsigned int i = 0; i < 256; i++) {
        u64 elapsed = TP_NOW_US(tp) - start;
        u64 msg0;
        u32 msg1;
        if (elapsed >= budget || TP_RECV(tp, &msg0, &msg1, budget - (u32)elapsed))
            return -1;
        /* Other endpoints are handled as Linux does (discovery is kept, the rest ignored). */
        if ((u8)msg0 != SEP_CSR_EP_BOOT) {
            if (handle_async_msg(tp, h, msg0, msg1))
                return -1;
            continue;
        }
        switch ((u8)(msg0 >> 16)) {
            case SEP_CSR_BOOT_TZ0_ACK1:
                if (handed)
                    return -1;
                break;
            case SEP_CSR_BOOT_TZ0_ACK2:
                if (handed)
                    return -1;
                if (TP_SEND(tp, img4, 0) != 0)
                    return -1;
                /* From here the SEP may hold the table address even if the next send fails. */
                h->flags |= SEP_HANDOFF_FLAG_SHMEM_LIVE;
                if (TP_SEND(tp, set_shmem, 0) != 0)
                    return -1;
                handed = true;
                break;
            case SEP_CSR_BOOT_IMG4_ACK:
                return handed ? 0 : -1;
            default:
                return -1;
        }
    }
    return -1;
}

/* Same property and default as Linux (apple,sep-boot-timeout-ms, 5 s). */
SEP_CSR_EXPORT u32 sep_csr_boot_timeout_us(const void *dt, int sep_node)
{
    int len;
    const fdt32_t *ms = fdt_getprop(dt, sep_node, "apple,sep-boot-timeout-ms", &len);
    u32 v = ms && len == 4 ? fdt32_ld(ms) : 0;
    return v && v <= 60000 ? v * 1000u : SEP_CSR_BOOT_TIMEOUT_US;
}

SEP_CSR_EXPORT int sep_csr_register_shmem(const struct sep_csr_transport *tp,
                                          struct sep_csr_handoff *h)
{
#ifdef SEP_CSR_HOST
    if (!tp || !tp->send_msg || !tp->recv_msg || !tp->now_us || !h || !h->shmem_size)
        return -1;
    if ((h->shmem_iova & 0xfffu) || (h->shmem_size & 0xfffu) || (h->shmem_size >> 12) > 0xffu ||
        (h->shmem_iova >> 12) > 0xffffffffULL)
        return -1;
#endif

    if (h->cold_fw_iova) {
        /* The cold handshake hands over the table itself; discovery starts after it. */
        if (sep_csr_cold_boot(tp, h))
            return -1;
    } else {
        u64 reg = sep_csr_encode_shmem_reg(h->shmem_iova, h->shmem_size);
        if (TP_SEND(tp, reg, 0) != 0)
            return -1;
        h->flags |= SEP_HANDOFF_FLAG_SHMEM_LIVE;
    }

    if (wait_for_endpoint(tp, h, SEP_CSR_EP_XARM, h->boot_timeout_us)) {
        printf("SEP CSR: xARM discovery failed (budget %u ms)\n", h->boot_timeout_us / 1000u);
        return -1;
    }
    return 0;
}

static int send_control_op(const struct sep_csr_transport *tp, struct sep_csr_handoff *h, u8 ty,
                           u8 param, u32 data, u8 *tag_counter)
{
    u8 tag = (*tag_counter)++;
#ifdef SEP_CSR_HOST
    if (tag == 0 || tag >= 0x7fu) {
        tag = 1u;
        *tag_counter = 2u;
    }
#endif

    u64 msg0 = (u64)SEP_CSR_EP_CONTROL | ((u64)tag << 8) | ((u64)ty << 16) | ((u64)param << 24) |
               ((u64)data << 32);
    if (TP_SEND(tp, msg0, 0) != 0)
        return -1;

    for (unsigned int tries = 0; tries < 64u; tries++) {
        u64 r0 = 0;
        u32 r1 = 0;
        if (TP_RECV(tp, &r0, &r1, 2000000u) != 0)
            return -1;
        u8 rep = (u8)(r0 & 0xffu);
        u8 rtag = (u8)((r0 >> 8) & 0xffu);
        u8 rty = (u8)((r0 >> 16) & 0xffu);
        if (rep == SEP_CSR_EP_CONTROL && rty == 0x01u && rtag == tag)
            return 0;
        if (handle_async_msg(tp, h, r0, r1))
            return -1;
    }
    return -1;
}

SEP_CSR_EXPORT int sep_csr_register_ool(const struct sep_csr_transport *tp,
                                        struct sep_csr_handoff *h, u8 endpoint, u64 in_iova,
                                        u32 in_size, u64 out_iova, u32 out_size, u8 *tag_counter)
{
#ifdef SEP_CSR_HOST
    if (!tp || !tp->send_msg || !tp->recv_msg || !h || !tag_counter ||
        ((in_iova | out_iova) & 0xfffu) || (in_iova >> 44) || (out_iova >> 44))
        return -1;
#endif
    const u8 ops[4] = {0x04u, 0x02u, 0x05u, 0x03u};
    const u32 args[4] = {in_size, (u32)(in_iova >> 12), out_size, (u32)(out_iova >> 12)};
    for (size_t i = 0; i < 4; i++) {
        if (send_control_op(tp, h, ops[i], endpoint, args[i], tag_counter))
            return -1;
    }
    return 0;
}

SEP_CSR_EXPORT int sep_csr_send_sealed_hash(const struct sep_csr_transport *tp,
                                            struct sep_csr_handoff *h, void *sks_in_buf,
                                            void *sks_out_buf, const u8 uuid[SEP_CSR_SLOT_UUID_LEN],
                                            u32 flags, const u8 *digest, size_t digest_len)
{
#ifdef SEP_CSR_HOST
    if (!tp || !tp->send_msg || !tp->recv_msg || !h || !sks_in_buf || !sks_out_buf)
        return -1;

    /* 0x02 is only an intermediate extension, never a final slot state. */
    if (!valid_slot_flags(flags) && flags != SEP_CSR_FLAG_RACHET)
        return -1;
#endif
    u8 der[SEP_CSR_MAX_DER_LEN];
    size_t der_len = 0;
    if (sep_csr_build_der(uuid, flags, digest, digest_len, der, sizeof(der), &der_len) != 0)
        return -1;

    size_t img_len = 0;
    u64 ts_us = TP_NOW_US(tp);
#ifdef SEP_CSR_HOST
    size_t in_cap =
        (h->sks_size && h->sks_size < SEP_CSR_MAX_IMAGE_LEN) ? h->sks_size : SEP_CSR_MAX_IMAGE_LEN;
    size_t out_cap = SEP_HANDOFF_SKS_OUT_DECLARED;
    if (h->sks_size && h->sks_size < out_cap)
        out_cap = h->sks_size;
    size_t clear_len = out_cap < 256u ? out_cap : 256u;
#else
    const size_t in_cap = SEP_CSR_MAX_IMAGE_LEN;
    const size_t out_cap = SEP_HANDOFF_SKS_OUT_DECLARED;
    const size_t clear_len = 256u;
#endif
    if (sep_csr_build_sks_image(ts_us, der, der_len, sks_in_buf, in_cap, &img_len) != 0)
        return -1;
    /* Flush the cleared header before SEP writes its reply to the same cache lines. */
    memset(sks_out_buf, 0, clear_len);
    TP_DMA_TO(tp, sks_in_buf, img_len);
    TP_DMA_TO(tp, sks_out_buf, clear_len);

    u8 seq_wire = sep_csr_sks_seq_wire(h->sks_seq);
    h->sks_seq++;
    u64 req_msg = sep_csr_encode_mbox(seq_wire, (u16)img_len);
    if (TP_SEND(tp, req_msg, 0) != 0)
        return -1;

    for (unsigned int tries = 0; tries < 64u; tries++) {
        u64 r0 = 0;
        u32 r1 = 0;
        if (TP_RECV(tp, &r0, &r1, 5000000u) != 0)
            return -1;
        u8 rep = (u8)(r0 & 0xffu);
        if (rep != SEP_CSR_EP_SKS) {
            if (handle_async_msg(tp, h, r0, r1))
                return -1;
            continue;
        }
        u8 sel_raw = (u8)((r0 >> 8) & 0xffu);
        u8 rseq = (u8)((r0 >> 16) & 0xffu);
        s8 mbox_status = (s8)((r0 >> 24) & 0xffu);
        u16 resp_size = (u16)(r0 >> 48);

        if ((sel_raw & SEP_CSR_SKS_REPLY_BIT) == 0 ||
            (sel_raw & ~SEP_CSR_SKS_REPLY_BIT) != SEP_CSR_SKS_OP_GENERIC || rseq != seq_wire)
            continue;
        if (mbox_status != 0 || !resp_size || resp_size > out_cap)
            return -1;
        TP_DMA_FROM(tp, sks_out_buf, resp_size);
        s32 sks_status;
        if (sep_csr_parse_sks_response(sks_out_buf, resp_size, &sks_status) || sks_status)
            return -1;
        return 0;
    }
    return -1;
}

SEP_CSR_EXPORT int sep_csr_ratchet_and_lock(const struct sep_csr_transport *tp,
                                            struct sep_csr_handoff *h,
                                            const struct sep_csr_log *log, void *sks_in_buf,
                                            void *sks_out_buf, u32 target_flags)
{
#ifdef SEP_CSR_HOST
    if (!tp || !h || !log || log->record_failed || !log->finalized || log->count == 0 ||
        log->count > AURORA_MBL_MAX_ENTRIES || !valid_slot_flags(target_flags) ||
        target_flags != log->slot_flags)
        return -1;
#endif

    u32 n = target_flags ? log->count : 1u;
    const u8 *slot_uuid =
#ifdef SEP_CSR_HOST
        log->slot_uuid;
#else
        sep_csr_slot_uuid;
#endif
    for (u32 i = 0; i < n; i++) {
        u8 ev_digest[SEP_CSR_DIGEST_LEN];
        const u8 *dig = log->final_digest;
        u32 f = SEP_CSR_FLAG_NONE;
        if (target_flags) {
            if (sep_csr_entry_digest(&log->entries[i], ev_digest))
                return -1;
            dig = ev_digest;
            f = (i + 1u == n) ? SEP_CSR_FLAG_RACHET_LOCK : SEP_CSR_FLAG_RACHET;
        }
        if (sep_csr_send_sealed_hash(tp, h, sks_in_buf, sks_out_buf, slot_uuid, f, dig,
                                     SEP_CSR_DIGEST_LEN))
            return -1;
    }

    h->flags |= SEP_HANDOFF_FLAG_CSR_LOCKED;
    memcpy(h->csr_slot_uuid, slot_uuid, SEP_CSR_SLOT_UUID_LEN);
    h->csr_slot_flags = target_flags;
    memcpy(h->csr_digest, log->final_digest, SEP_CSR_DIGEST_LEN);
    return 0;
}

/*
 * Everything before the lock: the SEP gets its shared memory, reads xART and offers its key store.
 * No measurement goes in, so the event log may still grow until sep_csr_ratchet_and_lock().
 */
SEP_CSR_EXPORT int sep_csr_attach(const struct sep_csr_transport *tp, struct sep_csr_handoff *h)
{
    /* Probe D2: xARM reads xART before SEP advertises SKS, about 1.77 s later. */
#ifdef SEP_CSR_HOST
    if (!tp || !tp->xarm_service || !h || h->flags || h->discovered_endpoint_count ||
        h->discovered_message_count)
        return -1;
#endif

    u8 tag = 1;
    if (sep_csr_register_shmem(tp, h) ||
        sep_csr_register_ool(tp, h, SEP_CSR_EP_XARM, h->xarm_in_iova, h->xarm_size,
                             h->xarm_out_iova, h->xarm_size, &tag))
        return -1;
    h->flags |= SEP_HANDOFF_FLAG_XARM_OOL_LIVE;
    /* Like Linux, answer the protected-data query only once the SEP can read our replies. */
    if (TP_XARM_READY(tp, h) || wait_for_endpoint(tp, h, SEP_CSR_EP_SKS, 5000000) ||
        sep_csr_register_ool(tp, h, SEP_CSR_EP_SKS, h->sks_in_iova, h->sks_size, h->sks_out_iova,
                             SEP_HANDOFF_SKS_OUT_DECLARED, &tag))
        return -1;
    h->flags |= SEP_HANDOFF_FLAG_SKS_OOL_LIVE;
    return 0;
}

SEP_CSR_EXPORT int sep_csr_attach_and_lock(const struct sep_csr_transport *tp,
                                           struct sep_csr_handoff *h, const struct sep_csr_log *log,
                                           void *sks_in_buf, void *sks_out_buf)
{
#ifdef SEP_CSR_HOST
    if (!log || !log->finalized || !log->count || log->count > AURORA_MBL_MAX_ENTRIES ||
        log->record_failed || !valid_slot_flags(log->slot_flags) || !sks_in_buf || !sks_out_buf)
        return -1;
#endif
    if (sep_csr_attach(tp, h))
        return -1;
    return sep_csr_ratchet_and_lock(tp, h, log, sks_in_buf, sks_out_buf, log->slot_flags);
}

/* ---- Reserved-memory layout & FDT handoff export ---- */

SEP_CSR_EXPORT void sep_csr_layout_region(struct sep_csr_handoff *h, u64 region_pa, u64 iova_base,
                                          u32 shmem_size)
{
#ifdef SEP_CSR_HOST
    if (!h)
        return;
    memset(h, 0, sizeof(*h));
    if (!shmem_size)
        shmem_size = SEP_HANDOFF_SHMEM_SIZE_DEFAULT;
#else
    memset(h, 0, sizeof(*h));
#endif

    const u32 spans[5] = {
        (u32)align_up_sz(shmem_size, SZ_16K),
        SEP_HANDOFF_XARM_SIZE,
        SEP_HANDOFF_XARM_SIZE,
        SEP_HANDOFF_SKS_SIZE,
        SEP_HANDOFF_SKS_SIZE,
    };
    u64 off = 0, *pair = &h->shmem_pa;
    for (size_t i = 0; i < 5; i++) {
        *pair++ = region_pa + off;
        *pair++ = iova_base + off;
        off += spans[i];
    }
    *pair = region_pa + off; /* mbl_pa */

    h->boot_timeout_us = SEP_CSR_BOOT_TIMEOUT_US;
    h->version = SEP_HANDOFF_VERSION;
    h->region_pa = region_pa;
    h->region_size = off + SEP_HANDOFF_MBL_CAP;
    h->shmem_size = shmem_size;
    h->xarm_size = SEP_HANDOFF_XARM_SIZE;
    h->sks_size = SEP_HANDOFF_SKS_SIZE;
    memcpy(h->csr_slot_uuid, sep_csr_slot_uuid, SEP_CSR_SLOT_UUID_LEN);
}

static int ensure_reserved_memory_node(void *dt)
{
    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (resv >= 0)
        return resv;

    resv = fdt_add_subnode(dt, 0, "reserved-memory");
    if (resv < 0)
        return resv;
    if (fdt_setprop_u32(dt, resv, "#address-cells", 2) ||
        fdt_setprop_u32(dt, resv, "#size-cells", 2) || fdt_setprop_empty(dt, resv, "ranges"))
        return -1;
    return resv;
}

static int sep_node_offset(const void *dt)
{
    int aliases = fdt_path_offset(dt, "/aliases");
    int len;
    const char *path = aliases < 0 ? NULL : fdt_getprop(dt, aliases, "sep", &len);
    if (!path)
        return fdt_node_offset_by_compatible(dt, -1, "apple,sep");
    if (len < 2 || path[0] != '/' || memchr(path, 0, len) != path + len - 1)
        return -1;
    return fdt_path_offset(dt, path);
}

static const fdt64_t *sep_or_dart_prop(const void *dt, int sep, int dart, const char *name,
                                       int want_len, bool *bad)
{
    int len;
    const fdt64_t *p = fdt_getprop(dt, sep, name, &len);
    if (!p && dart >= 0)
        p = fdt_getprop(dt, dart, name, &len);
    if (p && len != want_len)
        *bad = true;
    return p;
}

static int dma_window_span(const void *dt, u64 *base, u64 *offset, u64 bytes);

SEP_CSR_EXPORT int sep_csr_dma_window(const void *dt, u64 *base, u64 *offset)
{
#ifdef SEP_CSR_HOST
    if (!dt || !base || !offset)
        return -1;
#endif
    return dma_window_span(dt, base, offset, SEP_HANDOFF_TOTAL_SIZE - SEP_HANDOFF_MBL_CAP);
}

/* The handoff window, checked to hold `bytes` from its base. */
static int dma_window_span(const void *dt, u64 *base, u64 *offset, u64 bytes)
{
    int sep = sep_node_offset(dt);
    if (sep < 0)
        return -1;
    int len;
    const fdt32_t *refs = fdt_getprop(dt, sep, "iommus", &len);
    int dart = refs && len >= 8 ? fdt_node_offset_by_phandle(dt, fdt32_ld(refs)) : -1;
    bool bad = false;
    const fdt64_t *range = sep_or_dart_prop(dt, sep, dart, "apple,dma-range", 16, &bad);
    const fdt64_t *off = sep_or_dart_prop(dt, sep, dart, "apple,dma-offset", 8, &bad);
    if (bad)
        return -1;

    /* Linux adds dma-offset at the DART only. SEP and iommu-addresses use bus IOVAs. */
    *offset = off ? get_be64((const u8 *)off) : 0;
    /*
     * No declared window: the first-generation DARTs (apple,t8103-dart and apple,t6000-dart, the
     * M1-family SEP DARTs) take plain 32-bit IOVAs, as Linux maps them with a 32-bit DMA mask, so
     * the window is one 16 KiB page above 0 up to 4 GiB. Later DARTs keep the BIT(40) default.
     */
    bool v1 = dart >= 0 && (!fdt_node_check_compatible(dt, dart, "apple,t8103-dart") ||
                            !fdt_node_check_compatible(dt, dart, "apple,t6000-dart"));
    u64 rlen;
    if (range) {
        *base = get_be64((const u8 *)range);
        rlen = get_be64((const u8 *)(range + 1));
    } else if (v1) {
        *base = SEP_HANDOFF_NO_WINDOW_IOVA_BASE;
        rlen = SEP_HANDOFF_NO_WINDOW_IOVA_END - SEP_HANDOFF_NO_WINDOW_IOVA_BASE;
    } else {
        *base = SEP_HANDOFF_DEFAULT_IOVA_BASE;
        rlen = UINT64_MAX;
    }
    if (!bytes || bytes > (1ULL << 44) || !*base || ((*base | *offset) & (SZ_16K - 1)) ||
        *base > (1ULL << 44) - bytes || *offset > UINT64_MAX - *base - bytes)
        return -1;
    if (rlen < bytes || (range && rlen > UINT64_MAX - *base - *offset))
        return -1;
    return 0;
}

/* The SEP node's memory-region entry named sepfw: the firmware image the boot loader left. */
static int cold_fw_node(const void *dt, int sep)
{
    int nlen, rlen;
    const char *names = fdt_getprop(dt, sep, "memory-region-names", &nlen);
    const fdt32_t *refs = fdt_getprop(dt, sep, "memory-region", &rlen);
    if (!names || !refs || nlen <= 0 || rlen <= 0 || rlen % 4 || names[nlen - 1])
        return -1;
    int idx = 0;
    for (const char *p = names; p < names + nlen; p += strlen(p) + 1, idx++) {
        if (strcmp(p, "sepfw"))
            continue;
        if (idx >= rlen / 4)
            return -1;
        return fdt_node_offset_by_phandle(dt, fdt32_ld(&refs[idx]));
    }
    return -1;
}

SEP_CSR_EXPORT int sep_csr_cold_fw_region(const void *dt, u64 *pa, u64 *size)
{
#ifdef SEP_CSR_HOST
    if (!dt || !pa || !size)
        return -1;
#endif
    int sep = sep_node_offset(dt);
    int fw = sep < 0 ? -1 : cold_fw_node(dt, sep);
    int parent = fw < 0 ? -1 : fdt_parent_offset(dt, fw);
    int len;
    const fdt64_t *reg = fw < 0 ? NULL : fdt_getprop(dt, fw, "reg", &len);
    if (parent < 0 || !reg || len != 16 || fdt_address_cells(dt, parent) != 2 ||
        fdt_size_cells(dt, parent) != 2)
        return -1;
    *pa = get_be64((const u8 *)reg);
    *size = get_be64((const u8 *)(reg + 1));
    if (!*pa || !*size || (*pa & (SZ_16K - 1)) || *size > (1ULL << 32) ||
        *pa > UINT64_MAX - align_up_sz(*size, SZ_16K))
        return -1;
    return 0;
}

/* The firmware image goes right after the handoff buffers in the SEP's DMA window. */
SEP_CSR_EXPORT int sep_csr_cold_fw_iova(const void *dt, u64 fw_size, u64 *iova)
{
#ifdef SEP_CSR_HOST
    if (!dt || !iova)
        return -1;
#endif
    const u64 handoff = SEP_HANDOFF_TOTAL_SIZE - SEP_HANDOFF_MBL_CAP;
    u64 base, offset;
    if (!fw_size || fw_size > (1ULL << 32) ||
        dma_window_span(dt, &base, &offset, handoff + align_up_sz(fw_size, SZ_16K)))
        return -1;
    *iova = base + handoff;
    return 0;
}

/* Tell Linux the SEP still reads the firmware image at this IOVA, so the DART keeps it mapped. */
SEP_CSR_EXPORT int sep_csr_reserve_cold_fw(void *dt, u64 iova, u64 size)
{
    int sep = sep_node_offset(dt);
    if (sep < 0 || !iova || !size)
        return -1;
    u32 device = fdt_get_phandle(dt, sep);
    if (!device &&
        (fdt_generate_phandle(dt, &device) || fdt_setprop_u32(dt, sep, "phandle", device)))
        return -1;
    sep = fdt_node_offset_by_phandle(dt, device);
    int fw = sep < 0 ? -1 : cold_fw_node(dt, sep);
    if (fw < 0)
        return -1;
    u64 mapped = align_up_sz(size, SZ_16K);
    fdt32_t iommu[] = {cpu_to_fdt32(device), cpu_to_fdt32(iova >> 32), cpu_to_fdt32(iova),
                       cpu_to_fdt32(mapped >> 32), cpu_to_fdt32(mapped)};
    return fdt_setprop(dt, fw, "iommu-addresses", iommu, sizeof(iommu)) ? -1 : 0;
}

static int add_nomap_resv(void *dt, int parent, const char *tag, u64 pa, u64 size)
{
    char name[48];
    snprintf(name, sizeof(name), "aurora-sep-%s@%llx", tag, (unsigned long long)pa);
    int node = fdt_add_subnode(dt, parent, name);
    fdt64_t reg[] = {cpu_to_fdt64(pa), cpu_to_fdt64(size)};
    if (node < 0 || fdt_setprop(dt, node, "reg", reg, sizeof(reg)) ||
        fdt_setprop_empty(dt, node, "no-map"))
        return -1;
    return node;
}

static int reserve_buffers(void *dt, const struct sep_csr_handoff *h)
{
    static const char names[] = "shmem\0xarm-in\0xarm-out\0sks-in\0sks-out\0mbl\0";
    const u32 sizes[6] = {h->shmem_size, h->xarm_size, h->xarm_size,
                          h->sks_size,   h->sks_size,  SEP_HANDOFF_MBL_CAP};
#ifdef SEP_CSR_HOST
    const u64 pas[6] = {h->shmem_pa,  h->xarm_in_pa, h->xarm_out_pa,
                        h->sks_in_pa, h->sks_out_pa, h->mbl_pa};
    const u64 iovas[6] = {h->shmem_iova,  h->xarm_in_iova, h->xarm_out_iova,
                          h->sks_in_iova, h->sks_out_iova, 0};
#endif
    int sep = sep_node_offset(dt);
    if (sep < 0)
        return -1;
    u32 device = fdt_get_phandle(dt, sep);
    if (!device &&
        (fdt_generate_phandle(dt, &device) || fdt_setprop_u32(dt, sep, "phandle", device)))
        return -1;

    int parent = ensure_reserved_memory_node(dt);
    if (parent < 0 || fdt_address_cells(dt, parent) != 2 || fdt_size_cells(dt, parent) != 2)
        return -1;
    u64 pa = h->region_pa, iova = h->shmem_iova;
    fdt32_t regions[5];
    const char *bname = names;
    for (size_t i = 0; i < 6; i++, bname += strlen(bname) + 1) {
        bool dma = i < 5;
#ifdef SEP_CSR_HOST
        if (pas[i] != pa || iovas[i] != (dma ? iova : 0))
            return -1;
#endif
        int node = add_nomap_resv(dt, parent, bname, pa, sizes[i]);
        if (node < 0)
            return -1;
        if (dma) {
            fdt32_t iommu[] = {cpu_to_fdt32(device), cpu_to_fdt32(iova >> 32), cpu_to_fdt32(iova),
                               0, cpu_to_fdt32(sizes[i])};
            u32 phandle;
            if (fdt_generate_phandle(dt, &phandle) ||
                fdt_setprop_u32(dt, node, "phandle", phandle) ||
                fdt_setprop(dt, node, "iommu-addresses", iommu, sizeof(iommu)))
                return -1;
            regions[i] = cpu_to_fdt32(phandle);
        }
        pa += sizes[i];
        iova += sizes[i];
    }

    /* Subnode insertions may have moved SEP. Keep the firmware reference first if present. */
    sep = fdt_node_offset_by_phandle(dt, device);
    if (sep < 0)
        return -1;
    int len;
    bool named = fdt_getprop(dt, sep, "memory-region-names", NULL) != NULL;
    if (fdt_getprop(dt, sep, "memory-region", &len) && len % 4)
        return -1;
    if (fdt_appendprop(dt, sep, "memory-region", regions, sizeof(regions)))
        return -1;
    if (named) {
        bname = names;
        for (size_t i = 0; i < 5; i++, bname += strlen(bname) + 1)
            if (fdt_appendprop_string(dt, sep, "memory-region-names", bname))
                return -1;
    }
    return 0;
}

SEP_CSR_EXPORT int sep_csr_export_fdt(void *dt, const struct sep_csr_handoff *h)
{
#ifdef SEP_CSR_HOST
    if (!dt || !h || h->version != SEP_HANDOFF_VERSION || h->flags != SEP_HANDOFF_LIVE_FLAGS ||
        !valid_slot_flags(h->csr_slot_flags) || !h->sks_seq ||
        memcmp(h->csr_slot_uuid, sep_csr_slot_uuid, SEP_CSR_SLOT_UUID_LEN) ||
        h->discovered_endpoint_count > SEP_CSR_MAX_ENDPOINTS ||
        !has_discovered_ep(h, SEP_CSR_EP_XARM) || !has_discovered_ep(h, SEP_CSR_EP_SKS) ||
        !h->discovered_message_count || h->discovered_message_count > SEP_CSR_MAX_MESSAGES ||
        h->mbl_size < AURORA_MBL_HEADER_SIZE + AURORA_MBL_ENTRY_SIZE ||
        h->mbl_size > SEP_HANDOFF_MBL_CAP)
        return -1;

    u64 base, offset;
    if (sep_csr_dma_window(dt, &base, &offset) || h->shmem_iova != base || !h->region_pa ||
        (h->region_pa & (SZ_16K - 1)) || h->region_pa > UINT64_MAX - SEP_HANDOFF_TOTAL_SIZE ||
        (h->shmem_size != SEP_HANDOFF_SHMEM_SIZE_DEFAULT &&
         h->shmem_size != SEP_HANDOFF_SHMEM_SIZE_M1) ||
        h->xarm_size != SEP_HANDOFF_XARM_SIZE || h->sks_size != SEP_HANDOFF_SKS_SIZE)
        return -1;
#else
    if (h->flags != SEP_HANDOFF_LIVE_FLAGS || !h->sks_seq || !h->discovered_message_count)
        return -1;
#endif
    if (reserve_buffers(dt, h))
        return -1;

    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        return -1;
    int node = fdt_add_subnode(dt, chosen, "aurora,sep-handoff");
    if (node < 0)
        return -1;
    fdt64_t messages[SEP_CSR_MAX_MESSAGES];
    for (u32 i = 0; i < h->discovered_message_count; i++)
        messages[i] = cpu_to_fdt64(h->discovered_messages[i]);

    static const char u64_names[] = "shmem-pa\0shmem-iova\0xarm-in-pa\0xarm-in-iova\0"
                                    "xarm-out-pa\0xarm-out-iova\0sks-in-pa\0sks-in-iova\0"
                                    "sks-out-pa\0sks-out-iova\0mbl-pa\0";
    static const char u32_names[] = "version\0flags\0shmem-size\0xarm-size\0sks-size\0"
                                    "sks-seq\0mbl-size\0csr-slot-flags\0";
    const u64 *u64s = &h->shmem_pa;
    for (const char *p = u64_names; *p; p += strlen(p) + 1) {
        if (fdt_setprop_u64(dt, node, p, *u64s++))
            return -1;
    }
    const u32 *u32s = &h->version;
    for (const char *p = u32_names; *p; p += strlen(p) + 1) {
        if (fdt_setprop_u32(dt, node, p, *u32s++))
            return -1;
    }
    if (fdt_setprop(dt, node, "discovered-endpoints", h->discovered_endpoints,
                    (int)h->discovered_endpoint_count) ||
        fdt_setprop(dt, node, "discovered-messages", messages,
                    h->discovered_message_count * sizeof(*messages)) ||
        fdt_setprop(dt, node, "csr-slot-uuid", h->csr_slot_uuid, SEP_CSR_SLOT_UUID_LEN) ||
        fdt_setprop(dt, node, "csr-digest", h->csr_digest, SEP_CSR_DIGEST_LEN))
        return -1;

    return 0;
}

/*
 * Records the xART requests Stage 2 answered for this boot under /chosen/aurora,sep-csr-xarm, so
 * a boot where the SEP was refused something can be told apart from one where it was not.
 */
SEP_CSR_EXPORT int sep_csr_export_xarm_log(void *dt, const struct sep_xarm_ctx *xc)
{
#ifdef SEP_CSR_HOST
    if (!dt || !xc)
        return -1;
#endif
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        return -1;
    int node = fdt_add_subnode(dt, chosen, "aurora,sep-csr-xarm");
    if (node < 0)
        return -1;
    u32 n = xc->log_count < SEP_XARM_LOG_MAX ? xc->log_count : SEP_XARM_LOG_MAX;
    if (fdt_setprop_u32(dt, node, "requests", xc->log_count) ||
        fdt_setprop_u32(dt, node, "refused", xc->refused) || fdt_setprop(dt, node, "log", NULL, 0))
        return -1;
    for (u32 i = 0; i < n; i++) {
        if (fdt_appendprop_u64(dt, node, "log", xc->log[i][0]) ||
            fdt_appendprop_u64(dt, node, "log", xc->log[i][1]))
            return -1;
    }
    return 0;
}

/*
 * Reserves the SEP DART's page tables, then reads the OS identity the SEP asks for over xARM.
 * The reservations move every node stored after /reserved-memory, and creating /reserved-memory
 * moves all of the root's children, so /chosen is looked up only once they are in place.
 */
SEP_CSR_EXPORT int sep_csr_reserve_dart_read_uuid(void *dt, const u64 *pages, size_t count,
                                                  struct sep_xarm_ctx *xc)
{
#ifdef SEP_CSR_HOST
    if (!dt || (count && !pages) || !xc)
        return -1;
#endif
    if (count) {
        int parent = ensure_reserved_memory_node(dt);
        if (parent < 0)
            return -1;
        for (size_t i = 0; i < count; i++) {
            if (add_nomap_resv(dt, parent, "dart", pages[i], SZ_16K) < 0)
                return -1;
        }
    }
    int ulen = 0;
    const char *uuid_str =
        fdt_getprop(dt, fdt_path_offset(dt, "/chosen"), "apfs-preboot-uuid", &ulen);
    xc->has_os_uuid = uuid_str && !sep_xarm_parse_uuid(uuid_str, ulen, xc->os_uuid);
    return 0;
}

/*
 * The SEP OS identity must be the one the kernel uses, or the enclave opens another anti-replay
 * lane and refuses that OS's catacombs. A kernel pinned with apple_sep.os_uuid_hi/lo has the same
 * identity mirrored to aurora/sep-os-identity on the Stage 1 ESP: one UUID, optionally ending in a
 * newline. No file (data NULL) keeps /chosen/apfs-preboot-uuid; anything else is malformed (-1).
 */
SEP_CSR_EXPORT int sep_csr_os_identity_file(const void *data, size_t size, u8 uuid[16], bool *found)
{
    const char *text = data;

    *found = false;
    if (!text)
        return 0;
    if (size && text[size - 1] == '\n')
        size--;
    if (size != 36 || sep_xarm_parse_uuid(text, (int)size, uuid))
        return -1;
    *found = true;
    return 0;
}

/* ---- Stage 2 bare-metal runtime attach & handoff ---- */

#if defined(ESP_STAGE2) && !defined(SEP_CSR_HOST)

static int asc_tp_send(void *ctx, u64 msg0, u32 msg1)
{
    asc_dev_t *asc = ctx;
    struct asc_message msg = {.msg0 = msg0, .msg1 = msg1};
    return asc_send(asc, &msg) ? 0 : -1;
}

static int asc_tp_recv(void *ctx, u64 *msg0, u32 *msg1, u32 timeout_us)
{
    asc_dev_t *asc = ctx;
    struct asc_message msg = {0};
    if (!asc_recv_timeout(asc, &msg, timeout_us))
        return -1;
    *msg0 = msg.msg0;
    *msg1 = msg.msg1;
    return 0;
}

static bool is_m1_sep(void)
{
    return chip_id == T8103 || chip_id == T6000 || chip_id == T6001 || chip_id == T6002;
}

static bool stage2_warm_sep_present(void)
{
    int sep_adt = adt_path_offset(adt, "/arm-io/sep");
    return sep_adt >= 0 && adt_getprop(adt, sep_adt, "sepfw-booted", NULL) != NULL;
}

/*
 * A cold SEP: the ADT has a SEP but no sepfw-booted at all, and reports the firmware image the boot
 * loader left in memory (/chosen/memory-map SEPFW). Decided by what the firmware did on this boot,
 * not by a chip list. A sepfw-booted of any value counts as running, so a SEP that might already
 * be running never gets TZ0.
 */
static bool stage2_cold_sep_loaded(u64 fw[2])
{
    int sep_adt = adt_path_offset(adt, "/arm-io/sep");
    int mmap = adt_path_offset(adt, "/chosen/memory-map");
    if (sep_adt < 0 || mmap < 0)
        return false;
    int len = adt_getprop_copy(adt, mmap, "SEPFW", fw, 2 * sizeof(u64));
    return sep_csr_sep_is_cold(adt_getprop(adt, sep_adt, "sepfw-booted", NULL) != NULL, len, fw);
}

/*
 * Set just before the first TZ0. The ADT cannot take a new sepfw-booted property, so a later
 * attempt by this same Stage 2 (a second kboot from the proxy after a failure) is refused here.
 * Chaining another Stage 2 after a cold start needs a reboot: it would see the SEP as cold.
 */
static bool stage2_cold_sep_started;

int rust_load_image(const char *spec, void **image, size_t *size, bool *proxy_request, char *trial,
                    size_t trial_capacity);
void rust_free_image(void *image, size_t size);

#ifdef GL2_PTMON
#define Stage2FtpmNvBlobSize 1120u
static u8 stage2_ftpm_nv_buf[Stage2FtpmNvBlobSize];
static struct sep_stage2_gl2_info stage2_gl2_info;
static dart_dev_t *stage2_sep_dart;
static u64 stage2_sks_hw_in_pa;

void sep_csr_stage2_wipe_nv_blob(void)
{
    volatile u8 *p = stage2_ftpm_nv_buf;
    for (size_t i = 0; i < sizeof(stage2_ftpm_nv_buf); i++)
        p[i] = 0;
    stage2_gl2_info.nv_blob_present = false;
}

const struct sep_stage2_gl2_info *sep_csr_stage2_gl2_info(const u8 **nv_blob_out,
                                                          size_t *nv_len_out)
{
    if (nv_blob_out)
        *nv_blob_out = stage2_gl2_info.nv_blob_present ? stage2_ftpm_nv_buf : NULL;
    if (nv_len_out)
        *nv_len_out = stage2_gl2_info.nv_blob_present ? sizeof(stage2_ftpm_nv_buf) : 0;
    return &stage2_gl2_info;
}

static void stage2_esp_try_load_ftpm_nv(const char *esp)
{
    char spec[64];
    void *data = NULL;
    size_t size = 0;

    sep_csr_stage2_wipe_nv_blob();
    if (!esp || snprintf(spec, sizeof(spec), "%s;aurora/gl2-ftpm-nv.bin", esp) >= (int)sizeof(spec))
        return;
    if (rust_load_image(spec, &data, &size, NULL, NULL, 0) || !data)
        return;
    if (size == sizeof(stage2_ftpm_nv_buf)) {
        memcpy(stage2_ftpm_nv_buf, data, sizeof(stage2_ftpm_nv_buf));
        stage2_gl2_info.nv_blob_present = true;
        printf("SEP CSR: staged fTPM NV blob from ESP (%zu B)\n", size);
    } else {
        printf("SEP CSR: ignoring malformed ESP fTPM NV blob (%zu B)\n", size);
    }
    volatile u8 *vp = data;
    for (size_t i = 0; i < size; i++)
        vp[i] = 0;
    rust_free_image(data, size);
}
#endif

/* The ESP is the one Stage 1 names in /chosen; Stage 2 has no Stage 1 config block of its own. */
static const char *stage2_esp(const void *dt)
{
    int len = 0;
    const char *esp =
        fdt_getprop(dt, fdt_path_offset(dt, "/chosen"), "aurora,efi-system-partition", &len);

    return esp && len == 37 && !esp[36] ? esp : NULL;
}

static int stage2_esp_os_identity(const char *esp, u8 uuid[16], bool *found)
{
    char spec[64];
    void *data = NULL;
    size_t size = 0;

    *found = false;
    if (!esp ||
        snprintf(spec, sizeof(spec), "%s;aurora/sep-os-identity", esp) >= (int)sizeof(spec)) {
        printf("SEP CSR: no Stage 1 ESP in /chosen; OS identity from apfs-preboot-uuid\n");
        return 0;
    }
    if (rust_load_image(spec, &data, &size, NULL, NULL, 0) || !data) {
        printf("SEP CSR: no ESP OS identity file; OS identity from apfs-preboot-uuid\n");
        return 0;
    }
    int ret = sep_csr_os_identity_file(data, size, uuid, found);
    rust_free_image(data, size);
    printf(ret ? "SEP CSR: ESP OS identity file is malformed\n"
               : "SEP CSR: OS identity from the ESP\n");
    return ret ? 1 : 0;
}

struct stage2_esp_os_identity_req {
    const char *esp;
    u8 uuid[16];
    bool found;
    int ret;
};

/*
 * Runs inside the xART loader's NVMe window: on M1-M3 Stage 2 powers NVMe only around that load
 * and shuts it down again, so a read before or after it cannot reach the ESP.
 */
static void stage2_esp_os_identity_while_up(void *arg)
{
    struct stage2_esp_os_identity_req *req = arg;
    req->ret = stage2_esp_os_identity(req->esp, req->uuid, &req->found);
#ifdef GL2_PTMON
    stage2_esp_try_load_ftpm_nv(req->esp);
#endif
}

/* What the SEP gets from the device trees, besides the OS identity. */
struct stage2_sep_inputs {
    u64 base, offset; /* DMA window */
    u32 sid;          /* DART stream */
    int opla_len, ipis_len;
    const void *opla, *ipis; /* iBoot's manifests */
};

/* The one SEP session of this stage. */
static struct {
    struct sep_csr_handoff h;
    struct sep_csr_transport tp;
    struct sep_xarm_store store;
    struct sep_xarm_ctx xarm;
    bool esp_os_uuid; /* the OS identity is the ESP's */
    u64 dart_pages[16];
    size_t dart_page_cnt;
} stage2_sep;

static int stage2_tree_dma(const void *dt, struct stage2_sep_inputs *in)
{
    int len = 0;
    const fdt32_t *iommus = fdt_getprop(dt, sep_node_offset(dt), "iommus", &len);
    if (!iommus || len < 8 || sep_csr_dma_window(dt, &in->base, &in->offset))
        return -1;
    in->sid = fdt32_ld(&iommus[1]);
    return 0;
}

static int stage2_tree_inputs(const void *dt, struct stage2_sep_inputs *in)
{
    if (stage2_tree_dma(dt, in))
        return -1;
    int sep = sep_node_offset(dt);
    in->opla = fdt_getprop(dt, sep, "local-policy-manifest", &in->opla_len);
    in->ipis = fdt_getprop(dt, sep, "iboot-manifest", &in->ipis_len);
    return in->opla && in->opla_len > 0 && in->ipis && in->ipis_len > 0 ? 0 : -1;
}

/*
 * Shared memory, DART and mailbox: everything up to the first message. Returns 1 if unavailable
 * before touching SEP/DART, 0 on success, -1 on fatal error.
 */
static int stage2_setup_sep(const struct stage2_sep_inputs *in, u64 fw_pa, u64 fw_size, u64 fw_iova)
{
    const struct sep_csr_handoff *h = &stage2_sep.h;

    if (sep_csr_build_shmem((void *)h->shmem_pa, h->shmem_size, is_m1_sep() ? "CNIP" : "CINP",
                            in->opla, (size_t)in->opla_len, in->ipis, (size_t)in->ipis_len))
        return 1;

    dart_dev_t *dart = dart_init_adt("/arm-io/dart-sep", 0, (int)in->sid, false);
    if (!dart)
        dart = dart_gen3_init_adt_cold("/arm-io/dart-sep", 0, (int)in->sid);
    if (!dart)
        return 1;
#ifdef GL2_PTMON
    stage2_sep_dart = dart;
#endif

    /* All five DMA buffers are 16 KiB-aligned and contiguous up to mbl_pa. */
    if (dart_map(dart, h->shmem_iova + in->offset, (void *)h->shmem_pa, h->mbl_pa - h->shmem_pa) ||
        (fw_iova &&
         dart_map(dart, fw_iova + in->offset, (void *)fw_pa, align_up_sz(fw_size, SZ_16K))) ||
        dart_collect_tables(dart, stage2_sep.dart_pages, ARRAY_SIZE(stage2_sep.dart_pages),
                            &stage2_sep.dart_page_cnt))
        return -1;

    memset((void *)h->xarm_out_pa, SEP_XARM_POISON_OUT, h->xarm_size);
    dc_cvac_range((void *)h->shmem_pa, h->shmem_size);
    dc_cvac_range((void *)h->xarm_out_pa, h->xarm_size);

    memset(&stage2_sep.xarm, 0, sizeof(stage2_sep.xarm));
    stage2_sep.xarm.store = &stage2_sep.store;
    stage2_sep.xarm.xarm_in = (void *)h->xarm_in_pa;
    stage2_sep.xarm.xarm_out = (void *)h->xarm_out_pa;
    stage2_sep.tp.xarm_ctx = &stage2_sep.xarm;
    stage2_sep.tp.ctx = asc_init("/arm-io/sep");
    return stage2_sep.tp.ctx ? 0 : -1;
}

/* Says how it went, and tells the tree what the SEP asked for: also when the boot stops here. */
static void stage2_report_sep(void *dt, const struct stage2_sep_inputs *in,
                              const struct sep_csr_log *log, int ret, bool cold)
{
    const struct sep_csr_handoff *h = &stage2_sep.h;
    const struct sep_xarm_ctx *xarm = &stage2_sep.xarm;

    if (!ret)
        printf("SEP CSR: locked flags=0x%x (%u ev, %u eps)\n", h->csr_slot_flags, log->count,
               h->discovered_endpoint_count);
    else if (cold)
        printf("SEP CSR: cold SEP start or attach failed, stopping (no retry this boot)\n");
    else
        printf("SEP CSR: warm SEP attach failed, stopping\n");
    if (xarm->refused)
        printf("SEP CSR: xART refused %u of %u\n", xarm->refused, xarm->log_count);
#ifdef GL2_PTMON
    if (xarm->has_os_uuid) {
        stage2_gl2_info.has_os_uuid = true;
        memcpy(stage2_gl2_info.os_uuid, xarm->os_uuid, sizeof(stage2_gl2_info.os_uuid));
    }
    stage2_gl2_info.xart_refused = xarm->refused != 0;
    if (!ret && (h->flags & SEP_HANDOFF_FLAG_SKS_OOL_LIVE)) {
        int dpath[8];
        u64 dpa = 0, dsz = 0;
        if (adt_path_offset_trace(adt, "/arm-io/dart-sep", dpath) >= 0 &&
            adt_get_reg(adt, dpath, "reg", 0, &dpa, &dsz) >= 0)
            stage2_gl2_info.sep_dart_pa = dpa;
        stage2_gl2_info.sks_ool_live = true;
        stage2_gl2_info.sks_stage_pa = h->sks_in_pa;
        stage2_gl2_info.sks_hw_in_pa = stage2_sks_hw_in_pa;
        stage2_gl2_info.sks_in_dart_iova = h->sks_in_iova + in->offset;
        stage2_gl2_info.sks_in_bus_iova = h->sks_in_iova;
    }
#else
    (void)in;
#endif
    if (sep_csr_export_xarm_log(dt, xarm))
        printf("SEP CSR: xART log not exported\n");
    /* Which identity the enclave got (never the value), so a row can tell the sources apart. */
    int xarm_node = fdt_path_offset(dt, "/chosen/aurora,sep-csr-xarm");
    if (xarm_node >= 0 && fdt_setprop_string(dt, xarm_node, "os-identity-source",
                                             stage2_sep.esp_os_uuid ? "esp"
                                             : xarm->has_os_uuid    ? "chosen"
                                                                    : "none"))
        printf("SEP CSR: OS identity source not exported\n");
}

/* Returns 1 if unavailable before touching SEP/DART, 0 on success, -1 on fatal error. */
static int stage2_try_attach_sep(void *dt, const struct stage2_sep_inputs *in,
                                 const struct sep_csr_log *log)
{
    struct sep_csr_handoff *h = &stage2_sep.h;

    /* Cold SEP: check the firmware image now, while the SEP can still be left to Linux. */
    u64 fw_pa = 0, fw_size = 0, fw_iova = 0;
    if (!stage2_warm_sep_present()) {
        if (stage2_cold_sep_started) {
            printf("SEP CSR: this Stage 2 already started the SEP; reboot first\n");
            return -1;
        }
        u64 adt_fw[2];
        if (!stage2_cold_sep_loaded(adt_fw) || sep_csr_cold_fw_region(dt, &fw_pa, &fw_size) ||
            fw_pa != adt_fw[0] || fw_size != adt_fw[1] ||
            sep_csr_cold_fw_iova(dt, fw_size, &fw_iova)) {
            printf("SEP CSR: cold SEP firmware region unusable, left to Linux\n");
            return 1;
        }
    }

    struct stage2_esp_os_identity_req esp_id = {.esp = stage2_esp(dt)};
    int xart_ret = sep_xarm_load_nvme(&stage2_sep.store, stage2_esp_os_identity_while_up, &esp_id);
    if (esp_id.ret) {
#ifdef GL2_PTMON
        sep_csr_stage2_wipe_nv_blob();
#endif
        if (!xart_ret)
            sep_xarm_free(&stage2_sep.store);
        return 1;
    }
#ifdef GL2_PTMON
    if (esp_id.found) {
        memcpy(stage2_gl2_info.os_uuid, esp_id.uuid, sizeof(stage2_gl2_info.os_uuid));
        stage2_gl2_info.has_os_uuid = true;
    } else {
        int ulen = 0;
        const char *uuid_str =
            fdt_getprop(dt, fdt_path_offset(dt, "/chosen"), "apfs-preboot-uuid", &ulen);
        if (uuid_str && !sep_xarm_parse_uuid(uuid_str, ulen, stage2_gl2_info.os_uuid))
            stage2_gl2_info.has_os_uuid = true;
    }
#endif
    if (xart_ret) {
        printf("SEP CSR: xART unavailable\n");
        return 1;
    }

#ifdef GL2_PTMON
    stage2_gl2_info.xart_attached = true;
    stage2_gl2_info.xart_kind1_rev = sep_xarm_kind1_revision(&stage2_sep.store);
#endif

    int ret = stage2_setup_sep(in, fw_pa, fw_size, fw_iova);
    if (ret)
        goto out;
    ret = -1;
    if (sep_csr_reserve_dart_read_uuid(dt, stage2_sep.dart_pages, stage2_sep.dart_page_cnt,
                                       &stage2_sep.xarm))
        goto out;
    stage2_sep.esp_os_uuid = esp_id.found;
    if (esp_id.found) {
        memcpy(stage2_sep.xarm.os_uuid, esp_id.uuid, sizeof(stage2_sep.xarm.os_uuid));
        stage2_sep.xarm.has_os_uuid = true;
    }

    h->boot_timeout_us = sep_csr_boot_timeout_us(dt, sep_node_offset(dt));
    if (fw_iova) {
        stage2_cold_sep_started = true;
        h->cold_fw_iova = fw_iova;
        printf("SEP CSR: cold SEP, starting it (firmware 0x%llx+0x%llx at IOVA 0x%llx)\n",
               (unsigned long long)fw_pa, (unsigned long long)fw_size, (unsigned long long)fw_iova);
    }
    ret = sep_csr_attach_and_lock(&stage2_sep.tp, h, log, (void *)h->sks_in_pa,
                                  (void *)h->sks_out_pa);
    if (!ret && fw_iova && sep_csr_reserve_cold_fw(dt, fw_iova, fw_size))
        ret = -1;
    stage2_report_sep(dt, in, log, ret, fw_iova != 0);
out:
    sep_xarm_free(&stage2_sep.store);
    return ret;
}
#endif

static bool prop_in(const void *dt, int node, const char *prop, const char *list)
{
    int len;
    const char *v = fdt_getprop(dt, node, prop, &len);
    if (!v)
        return false;
    for (const char *p = list; *p; p += strlen(p) + 1) {
        if (len == (int)strlen(p) + 1 && !memcmp(v, p, len))
            return true;
    }
    return false;
}

/*
 * Stage 2 attaches to the SEP only for a kernel that can take the session over.
 * The payload DT (shipped with the kernel series) declares this with
 * aurora,sep-handoff-version on the SEP node. Without it, behave like b21.x and
 * leave the SEP for the kernel's own attach: an older kernel that registers again
 * with an enclave Stage 2 already attached cannot open the key store.
 * The signal must not come from Stage 2 configuration: /chosen is not consulted.
 */
static bool payload_takes_sep_handoff(const void *dt)
{
    int sep = sep_node_offset(dt);
    int len;
    const fdt32_t *v = sep < 0 ? NULL : fdt_getprop(dt, sep, "aurora,sep-handoff-version", &len);
    return v && len == (int)sizeof(*v) && fdt32_to_cpu(*v) >= SEP_HANDOFF_VERSION;
}

static void stage2_attach_policy(const void *dt, int chosen, bool *required, u32 *flags)
{
    *required = fdt_getprop(dt, chosen, "aurora,sep-csr-required", NULL) != NULL;
    *flags = prop_in(dt, chosen, "aurora,sep-csr-attach", "ro\0once\0") ? SEP_CSR_FLAG_NONE
                                                                        : SEP_CSR_FLAG_RACHET_LOCK;
}

#if defined(ESP_STAGE2) && !defined(SEP_CSR_HOST)
static u64 stage2_region;

/* The session sep_csr_stage2_start() opened. stage2_sep is the secondary CPU's until the wait. */
static struct {
    bool started; /* the SEP or its DART was touched: this session or no boot */
    bool failed;
    int cpu; /* running stage2_attach_worker(), or -1 */
    u64 begin, ready;
    struct stage2_sep_inputs in;
    char esp[37];
} stage2_early = {.cpu = -1};

/* As dt_set_sep() publishes it for the kernel later. */
static const void *stage2_adt_manifest(const char *name, int *len)
{
    const u64 ram_end = ram_base + mem_size_actual;
    int node = adt_path_offset(adt, "/chosen/boot-object-manifests");
    u64 range[2];

    if (node < 0 || ADT_GETPROP_ARRAY(adt, node, name, range) != (int)sizeof(range) ||
        range[0] < ram_base || range[0] >= ram_end || !range[1] || range[1] > ram_end - range[0] ||
        range[1] > SEP_HANDOFF_SHMEM_SIZE_DEFAULT)
        return NULL;
    *len = (int)range[1];
    return (const void *)range[0];
}

/* As dt_set_chosen() publishes it for the kernel later. */
static bool stage2_adt_os_uuid(u8 uuid[16])
{
    static const u8 none[16];
    int node = adt_path_offset(adt, "/chosen");
    u32 len = 0;
    const void *prop = node < 0 ? NULL : adt_getprop(adt, node, "apfs-preboot-uuid", &len);

    if (node >= 0 && !prop)
        prop = adt_getprop(adt, node, "boot-uuid", &len);
    if (!prop)
        return false;
    if (len == 36 || len == 37)
        return !sep_xarm_parse_uuid(prop, (int)len, uuid);
    if (len != 16)
        return false;
    memcpy(uuid, prop, 16);
    return memcmp(uuid, none, 16) != 0;
}

static u64 stage2_attach_worker(void)
{
    int ret = sep_csr_attach(&stage2_sep.tp, &stage2_sep.h);

    stage2_early.ready = get_ticks();
    return ret ? 1 : 0;
}

/*
 * A T8152 SEP takes about 0.77 s to read its key store. It only needs its requests answered in
 * that time, from RAM, so a secondary CPU does that while this one reads and hashes the boot=
 * files. Nothing is sealed here: sep_csr_stage2_finish() writes and locks the log where it always
 * did, and refuses a session whose inputs are not those of the final device tree. Whatever is
 * missing here leaves the SEP alone, and the whole step to sep_csr_stage2_finish().
 */
void sep_csr_stage2_start(const void *fdt, const char *esp)
{
    struct stage2_sep_inputs *in = &stage2_early.in;
    struct sep_csr_handoff *h = &stage2_sep.h;
    u8 uuid[16];
    int cpu = 0;

    if (chip_id != T8152 || stage2_early.started || !esp || strlen(esp) != 36 ||
        !stage2_warm_sep_present() || !payload_takes_sep_handoff(fdt) || stage2_tree_dma(fdt, in))
        return;
    in->opla = stage2_adt_manifest("lpol", &in->opla_len);
    in->ipis = stage2_adt_manifest("ibot", &in->ipis_len);
    if (!in->opla || !in->ipis || smp_start_secondaries())
        return;
    while (cpu < MAX_CPUS && (cpu == boot_cpu_idx || !smp_is_alive(cpu)))
        cpu++;
    if (cpu == MAX_CPUS || stage2_esp_os_identity(esp, uuid, &stage2_sep.esp_os_uuid) ||
        (!stage2_sep.esp_os_uuid && !stage2_adt_os_uuid(uuid)) ||
        sep_xarm_load_default(&stage2_sep.store))
        return;

#ifdef GL2_PTMON
    stage2_sks_hw_in_pa = 0;
    stage2_sep_dart = NULL;
    memset(&stage2_gl2_info, 0, sizeof(stage2_gl2_info));
    stage2_esp_try_load_ftpm_nv(esp);
#endif

    stage2_region = top_of_memory_alloc(SEP_HANDOFF_TOTAL_SIZE);
#ifdef GL2_PTMON
    if (stage2_region)
        stage2_sks_hw_in_pa = top_of_memory_alloc(SEP_HANDOFF_SKS_SIZE);
#endif
    memset((void *)stage2_region, 0, SEP_HANDOFF_TOTAL_SIZE);
    sep_csr_layout_region(h, stage2_region, in->base, SEP_HANDOFF_SHMEM_SIZE_DEFAULT);
    dc_cvac_range((void *)h->region_pa, h->region_size);
    int ret = stage2_setup_sep(in, 0, 0, 0);
    if (ret > 0) {
#ifdef GL2_PTMON
        sep_csr_stage2_wipe_nv_blob();
#endif
        sep_xarm_free(&stage2_sep.store);
        return;
    }
    stage2_early.started = true;
#ifdef GL2_PTMON
    stage2_gl2_info.xart_attached = true;
    stage2_gl2_info.xart_kind1_rev = sep_xarm_kind1_revision(&stage2_sep.store);
    stage2_gl2_info.has_os_uuid = true;
    memcpy(stage2_gl2_info.os_uuid, uuid, sizeof(uuid));
#endif
    strcpy(stage2_early.esp, esp);
    memcpy(stage2_sep.xarm.os_uuid, uuid, sizeof(uuid));
    stage2_sep.xarm.has_os_uuid = true;
    h->boot_timeout_us = sep_csr_boot_timeout_us(fdt, sep_node_offset(fdt));
    /* What was cleaned above has to be in memory before another CPU tells the SEP. */
    sysop("dsb sy");
    stage2_early.begin = get_ticks();
    /* A call that was not acknowledged in time may still run: the wait finds out. */
    if (ret || smp_call0(cpu, stage2_attach_worker) == -1)
        stage2_early.failed = true;
    else
        stage2_early.cpu = cpu;
}

void sep_csr_stage2_wait(void)
{
    u64 failed = 1, begin = get_ticks();

    if (stage2_early.cpu < 0)
        return;
    /* Well above the sum of sep_csr_attach()'s own time-outs. */
    if (!smp_wait_timed(stage2_early.cpu, &failed, stage2_sep.h.boot_timeout_us / 1000 + 60000))
        printf("SEP CSR: early attach %s after %lu ms, waited %lu ms for it\n",
               failed ? "failed" : "done", ticks_to_msecs(stage2_early.ready - stage2_early.begin),
               ticks_to_msecs(get_ticks() - begin));
    stage2_early.failed = failed;
    stage2_early.cpu = -1;
}

/* Seals the session sep_csr_stage2_start() opened, if it is the one this tree describes. */
static int stage2_seal_early(void *dt, const struct stage2_sep_inputs *in,
                             const struct sep_csr_log *log)
{
    const struct stage2_sep_inputs *was = &stage2_early.in;
    struct sep_csr_handoff *h = &stage2_sep.h;
    const char *esp = stage2_esp(dt);
    struct sep_xarm_ctx tree = {0};
    int ret = -1;

    bool same = in->base == was->base && in->offset == was->offset && in->sid == was->sid &&
                in->opla_len == was->opla_len && !memcmp(in->opla, was->opla, was->opla_len) &&
                in->ipis_len == was->ipis_len && !memcmp(in->ipis, was->ipis, was->ipis_len) &&
                esp && !strcmp(esp, stage2_early.esp);
    if (sep_csr_reserve_dart_read_uuid(dt, stage2_sep.dart_pages, stage2_sep.dart_page_cnt, &tree))
        same = false;
    if (!stage2_sep.esp_os_uuid &&
        (!tree.has_os_uuid || memcmp(tree.os_uuid, stage2_sep.xarm.os_uuid, sizeof(tree.os_uuid))))
        same = false;
    if (!same) {
        printf("SEP CSR: this is not the device tree the SEP was started for\n");
#ifdef GL2_PTMON
        sep_csr_stage2_wipe_nv_blob();
        memset(&stage2_gl2_info, 0, sizeof(stage2_gl2_info));
#endif
    } else if (!stage2_early.failed)
        ret = sep_csr_ratchet_and_lock(&stage2_sep.tp, h, log, (void *)h->sks_in_pa,
                                       (void *)h->sks_out_pa, log->slot_flags);
    stage2_report_sep(dt, in, log, ret, false);
    sep_xarm_free(&stage2_sep.store);
    return ret;
}

void sep_csr_stage2_reserve(const void *dt)
{
    if (stage2_early.started)
        return;
    stage2_region = 0;
#ifdef GL2_PTMON
    stage2_sks_hw_in_pa = 0;
    stage2_sep_dart = NULL;
    memset(&stage2_gl2_info, 0, sizeof(stage2_gl2_info));
    sep_csr_stage2_wipe_nv_blob();
#endif
    u64 fw[2];
    if ((stage2_warm_sep_present() || stage2_cold_sep_loaded(fw)) && dt &&
        fdt_path_offset(dt, "/chosen") >= 0 && payload_takes_sep_handoff(dt)) {
        stage2_region = top_of_memory_alloc(SEP_HANDOFF_TOTAL_SIZE);
#ifdef GL2_PTMON
        if (stage2_region)
            stage2_sks_hw_in_pa = top_of_memory_alloc(SEP_HANDOFF_SKS_SIZE);
#endif
    }
}

#ifdef GL2_PTMON
int sep_csr_stage2_restore_sks_stage(void *dt, int dt_bufsize)
{
    if (!stage2_gl2_info.sks_ool_live || !stage2_sep_dart || !stage2_gl2_info.sks_hw_in_pa ||
        !stage2_gl2_info.sks_stage_pa)
        return -1;

    u64 hw_pa = stage2_gl2_info.sks_hw_in_pa;
    u64 stg_pa = stage2_gl2_info.sks_stage_pa;
    u64 dart_iova = stage2_gl2_info.sks_in_dart_iova;
    int rc = 0;

    dart_unmap(stage2_sep_dart, dart_iova, SEP_HANDOFF_SKS_SIZE);
    if (dart_has_failed(stage2_sep_dart) ||
        dart_map(stage2_sep_dart, dart_iova, (void *)stg_pa, SEP_HANDOFF_SKS_SIZE))
        rc = -1;

    if (!dt || dt_bufsize <= 0 || fdt_open_into(dt, dt, dt_bufsize))
        return -1;
    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (resv < 0)
        return -1;

    int sks_node = -1;
    bool sks_restored = false;
    for (int sub = fdt_first_subnode(dt, resv); sub >= 0; sub = fdt_next_subnode(dt, sub)) {
        int rlen = 0;
        const fdt64_t *reg = fdt_getprop(dt, sub, "reg", &rlen);
        if (!reg || rlen != 16 || get_be64((const u8 *)&reg[1]) != SEP_HANDOFF_SKS_SIZE ||
            fdt_getprop(dt, sub, "iommu-addresses", NULL) == NULL)
            continue;
        u64 pa = get_be64((const u8 *)&reg[0]);
        if (pa == hw_pa) {
            sks_node = sub;
            break;
        }
        if (pa == stg_pa)
            sks_restored = true;
    }
    if (sks_node >= 0) {
        fdt64_t stg_reg[2] = {cpu_to_fdt64(stg_pa), cpu_to_fdt64(SEP_HANDOFF_SKS_SIZE)};
        if (fdt_setprop(dt, sks_node, "reg", stg_reg, sizeof(stg_reg)))
            rc = -1;
    } else if (!sks_restored) {
        rc = -1;
    }

    char stage_name[48];
    snprintf(stage_name, sizeof(stage_name), "aurora-sep-sks-stage@%llx",
             (unsigned long long)stg_pa);
    int stage_node = fdt_subnode_offset(dt, resv, stage_name);
    if (stage_node >= 0 && fdt_del_node(dt, stage_node))
        rc = -1;
    if (fdt_pack(dt))
        rc = -1;
    return rc;
}

int sep_csr_stage2_remap_sks_hw_in(void *dt, int dt_bufsize)
{
    if (!dt || dt_bufsize <= 0 || !stage2_gl2_info.sks_ool_live || !stage2_sep_dart ||
        !stage2_gl2_info.sks_hw_in_pa || !stage2_gl2_info.sks_stage_pa)
        return -1;

    u64 hw_pa = stage2_gl2_info.sks_hw_in_pa;
    u64 stg_pa = stage2_gl2_info.sks_stage_pa;
    u64 dart_iova = stage2_gl2_info.sks_in_dart_iova;

    /* Validate and open the FDT before touching live SEP DART mappings. */
    if (fdt_open_into(dt, dt, dt_bufsize))
        return -1;
    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (resv < 0)
        goto err_pack;

    int sks_node = -1;
    for (int sub = fdt_first_subnode(dt, resv); sub >= 0; sub = fdt_next_subnode(dt, sub)) {
        int rlen = 0;
        const fdt64_t *reg = fdt_getprop(dt, sub, "reg", &rlen);
        if (reg && rlen == 16 && get_be64((const u8 *)&reg[0]) == stg_pa &&
            get_be64((const u8 *)&reg[1]) == SEP_HANDOFF_SKS_SIZE &&
            fdt_getprop(dt, sub, "iommu-addresses", NULL) != NULL) {
            sks_node = sub;
            break;
        }
    }
    if (sks_node < 0)
        goto err_pack;

    memset((void *)hw_pa, 0, SEP_HANDOFF_SKS_SIZE);
    dc_cvac_range((void *)hw_pa, SEP_HANDOFF_SKS_SIZE);

    dart_unmap(stage2_sep_dart, dart_iova, SEP_HANDOFF_SKS_SIZE);
    if (dart_has_failed(stage2_sep_dart) ||
        dart_map(stage2_sep_dart, dart_iova, (void *)hw_pa, SEP_HANDOFF_SKS_SIZE)) {
        dart_unmap(stage2_sep_dart, dart_iova, SEP_HANDOFF_SKS_SIZE);
        (void)dart_map(stage2_sep_dart, dart_iova, (void *)stg_pa, SEP_HANDOFF_SKS_SIZE);
        goto err_pack;
    }

    fdt64_t hw_reg[2] = {cpu_to_fdt64(hw_pa), cpu_to_fdt64(SEP_HANDOFF_SKS_SIZE)};
    if (fdt_setprop(dt, sks_node, "reg", hw_reg, sizeof(hw_reg)) ||
        add_nomap_resv(dt, resv, "sks-stage", stg_pa, SEP_HANDOFF_SKS_SIZE) < 0 ||
        fdt_pack(dt)) {
        (void)sep_csr_stage2_restore_sks_stage(dt, dt_bufsize);
        return -1;
    }
    return 0;

err_pack:
    (void)fdt_pack(dt);
    return -1;
}
#endif
#endif

int sep_csr_stage2_finish(void *dt)
{
    if (!dt)
        return -1;
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        return -1;

    /* A supplied DT cannot assert live state for this boot. */
    static const char stale_nodes[] = "aurora,sep-handoff\0aurora,sep-csr-xarm\0";
    for (const char *p = stale_nodes; *p; p += strlen(p) + 1) {
        int stale = fdt_subnode_offset(dt, chosen, p);
        if (stale >= 0 && fdt_del_node(dt, stale))
            return -1;
    }

    bool required;
    u32 flags;
    stage2_attach_policy(dt, chosen, &required, &flags);
#if defined(ESP_STAGE2) && !defined(SEP_CSR_HOST)
    /* Attached already: the SEP can no longer be left to the kernel. */
    required |= stage2_early.started;
#endif
    if (!payload_takes_sep_handoff(dt)) {
        printf("SEP CSR: payload DT has no SEP handoff support%s\n",
               required ? "" : "; SEP left to the kernel");
        return required ? -1 : 0;
    }
    if (g_csr_log.record_failed) {
        printf("SEP CSR: incomplete log\n");
        return -1;
    }
    if (!sep_csr_count()) {
        printf("SEP CSR: empty log\n");
        return required ? -1 : 0;
    }

#if defined(ESP_STAGE2) && !defined(SEP_CSR_HOST)
    struct sep_csr_handoff *h = &stage2_sep.h;
    struct stage2_sep_inputs in;
    if (!stage2_region || stage2_tree_inputs(dt, &in))
        return required ? -1 : 0;

    if (!stage2_early.started) {
        u32 size = is_m1_sep() ? SEP_HANDOFF_SHMEM_SIZE_M1 : SEP_HANDOFF_SHMEM_SIZE_DEFAULT;
        memset((void *)stage2_region, 0, SEP_HANDOFF_TOTAL_SIZE);
        sep_csr_layout_region(h, stage2_region, in.base, size);
    }
    size_t len;
    if (sep_csr_finalize_log(&g_csr_log, flags, (void *)h->mbl_pa, SEP_HANDOFF_MBL_CAP, &len))
        return -1;
    h->mbl_size = len;
    dc_cvac_range((void *)h->region_pa, h->region_size);

    /* Once we take ownership, Linux cannot safely retry a partial attach. */
    int ret = stage2_early.started ? stage2_seal_early(dt, &in, &g_csr_log)
                                   : stage2_try_attach_sep(dt, &in, &g_csr_log);
    if (ret > 0)
        return required ? -1 : 0;
    if (ret < 0)
        return -1;
    return sep_csr_export_fdt(dt, h);
#else
    return required ? -1 : 0;
#endif
}
