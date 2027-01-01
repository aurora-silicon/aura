/* SPDX-License-Identifier: MIT */

/*
 * Narrow, strictly read-only Stage 2 xARM (EP 0x13) provider for SEP CSR boot attach.
 *
 * Locates the iBootSystemContainer GPT partition on internal NVMe, resolves the sole
 * contiguous 6 MiB APFS xART gigalocker (.gl) extent, validates and snapshots live
 * records into RAM, and serves read-only xARM requests until EP_SKS is ready.
 * All write/delete opcodes are refused; NVMe is never written.
 */

#ifndef SEP_CSR_HOST
#include "../build/build_cfg.h"
#endif

#include "sep_xarm.h"

#ifdef SEP_CSR_HOST
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#else
#include "asc.h"
#include "heapblock.h"
#include "malloc.h"
#include "memory.h"
#include "nvme.h"
#include "string.h"
#include "utils.h"

#include "tinf/tinf.h"
#endif

#define APFS_ROOT_INFO_SIZE 40u
#define APFS_XART_ROLE      0x0100u
#define APFS_FS_UNENCRYPTED 1ULL
#define APFS_MOD            0xffffffffULL

#define GL_HEADER_SIZE 0x22u
#define GL_KEY_KIND    0x01u
#define GL_KEY_UUID    0x02u
#define GL_LENGTH      0x12u
#define GL_CRC         0x16u
#define GL_REVISION    0x1au

#define XARM_ROOT_READ_PREFIX 17u
#define XARM_READ_CHUNK_BLKS  256u

static const u8 zero_uuid[16];

#ifdef SEP_CSR_HOST
#define XARM_READ(fn, ctx, lba, buf, cnt) ((fn)((ctx), (lba), (buf), (cnt)))
#else
static int nvme_read_blks(u64 lba, void *buf, u32 cnt)
{
    return nvme_read_blocks(1, lba, buf, cnt) ? 0 : -1;
}
#define XARM_READ(fn, ctx, lba, buf, cnt)                                                          \
    ((void)(fn), (void)(ctx), nvme_read_blks((lba), (buf), (cnt)))
#endif

static inline u16 blk_le16(const u8 *b, size_t off)
{
    return *(const u16 *)(const void *)(b + off);
}

static inline u32 blk_le32(const u8 *b, size_t off)
{
    return *(const u32 *)(const void *)(b + off);
}

static inline u64 blk_le64(const u8 *b, size_t off)
{
    return *(const u64 *)(const void *)(b + off);
}

static __attribute__((noinline)) u32 unaligned_le32(const u8 *p)
{
    u32 v = 0;
    for (int i = 3; i >= 0; i--)
        v = (v << 8) | p[i];
    return v;
}

static __attribute__((noinline)) u64 unaligned_le64(const u8 *p)
{
    u64 v = 0;
    for (int i = 7; i >= 0; i--)
        v = (v << 8) | p[i];
    return v;
}

#define get_le16(p) blk_le16((p), 0)
#define get_le32(p) blk_le32((p), 0)
#define get_le64(p) blk_le64((p), 0)

static u32 crc32_ieee(const u8 *data, size_t len)
{
#ifndef SEP_CSR_HOST
    return tinf_crc32(data, (unsigned int)len);
#else
    u32 crc = 0xffffffffu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xedb88320u & (u32) - (s32)(crc & 1u));
    }
    return ~crc;
#endif
}

static __attribute__((noinline)) int hex_nibble(char c)
{
    if ((u8)(c - '0') <= 9u)
        return c - '0';
    u8 lo = (u8)((c | 0x20) - 'a');
    return lo <= 5u ? (int)(lo + 10u) : -1;
}

static __attribute__((noinline)) bool parse_uuid_raw(const char *text, int len, u8 out[16],
                                                     bool allow_zero)
{
    if (!text || len < 36 || (len > 36 && text[36] != '\0'))
        return false;
    u8 nz = 0;
    for (size_t i = 0, j = 0; i < 36;) {
        if (i < 24 && ((0x00842100u >> i) & 1u)) {
            if (text[i++] != '-')
                return false;
            continue;
        }
        int hi = hex_nibble(text[i++]), lo = hex_nibble(text[i++]);
        if (hi < 0 || lo < 0)
            return false;
        u8 b = (u8)((hi << 4) | lo);
        if (out)
            out[j] = b;
        nz |= b;
        j++;
    }
    return allow_zero || nz != 0;
}

int sep_xarm_parse_uuid(const char *text, int len, u8 out[16])
{
#ifdef SEP_CSR_HOST
    if (!out)
        return -1;
#endif
    return parse_uuid_raw(text, len, out, false) ? 0 : -1;
}

/* ---- Layer 1: GPT iBootSystemContainer lookup ---- */

static int find_isc_partition(sep_xarm_read_fn read_blocks, void *ctx, u8 *blk, u64 *first_lba,
                              u64 *blocks)
{
    if (XARM_READ(read_blocks, ctx, 1, blk, 1) || memcmp(blk, "EFI PART", 8))
        return -1;
    u32 hdr_size = get_le32(blk + 12);
    u64 part_lba = get_le64(blk + 72);
    u32 num_parts = get_le32(blk + 80);
    u32 entry_size = get_le32(blk + 84);
    if (hdr_size < 92 || !part_lba || !num_parts || num_parts > 128 || entry_size < 128 ||
        entry_size > SEP_XARM_BLOCK_SIZE || (SEP_XARM_BLOCK_SIZE % entry_size) != 0)
        return -1;

    static const char target[] = "iBootSystemContainer";
    u32 per_blk = SEP_XARM_BLOCK_SIZE / entry_size;
    for (u32 idx = 0, blk_i = 0; idx < num_parts; blk_i++) {
        if (XARM_READ(read_blocks, ctx, part_lba + blk_i, blk, 1))
            return -1;
        for (u32 slot = 0; slot < per_blk && idx < num_parts; slot++, idx++) {
            const u8 *e = blk + slot * entry_size;
            u64 lo = get_le64(e + 32), hi = get_le64(e + 40);
            if (!memcmp(e, zero_uuid, 16) || !lo || hi < lo)
                continue;
            size_t k = 0;
            while (k < sizeof(target) && get_le16(e + 56 + k * 2) == (u8)target[k])
                k++;
            if (k == sizeof(target)) {
                *first_lba = lo;
                *blocks = hi - lo + 1;
                return 0;
            }
        }
    }
    return -1;
}

/* ---- Layer 2: Narrow read-only APFS .gl extent locator ---- */

struct apfs_dev {
    sep_xarm_read_fn read_blocks;
    void *ctx;
    u64 part_lba;
    u64 blocks;
};

static int read_apfs_obj(const struct apfs_dev *dev, u64 paddr, u8 *out)
{
    if (paddr >= dev->blocks ||
        XARM_READ(dev->read_blocks, dev->ctx, dev->part_lba + paddr, out, 1))
        return -1;
    u64 s1 = 0, s2 = 0;
    for (size_t off = 8; off < SEP_XARM_BLOCK_SIZE; off += 4) {
        s1 += get_le32(out + off);
        s2 += s1;
    }
    s1 %= APFS_MOD;
    s2 %= APFS_MOD;
    u64 sum = s1 + s2;
    if (sum >= APFS_MOD)
        sum -= APFS_MOD;
    u64 c1 = sum ? APFS_MOD - sum : 0;
    sum = s1 + c1;
    if (sum >= APFS_MOD)
        sum -= APFS_MOD;
    u64 c2 = sum ? APFS_MOD - sum : 0;
    return get_le64(out) == ((c2 << 32) | c1) ? 0 : -1;
}

static int read_apfs_btree(const struct apfs_dev *dev, u64 paddr, u64 oid, bool fixed, u8 *out)
{
    if (read_apfs_obj(dev, paddr, out) || get_le64(out + 8) != oid || get_le16(out + 34) ||
        ((get_le16(out + 32) & 4u) != 0) != fixed || get_le32(out + 36) > 512u)
        return -1;
    return 0;
}

static bool valid_nxsb(const u8 *b, u64 blocks)
{
    return !memcmp(b + 32, "NXSB", 4) && get_le32(b + 36) == SEP_XARM_BLOCK_SIZE &&
           get_le64(b + 40) == blocks && !get_le64(b + 56) && get_le64(b + 64) == 2;
}

static bool valid_checkpoint(const u8 *sb, u64 sb_paddr, u64 desc_base, u64 desc_count)
{
    u64 index = get_le32(sb + 136), len = get_le32(sb + 140);
    return get_le64(sb + 112) == desc_base && get_le32(sb + 104) == desc_count &&
           index < desc_count && len >= 2 && len <= desc_count &&
           desc_base + ((index + len - 1) % desc_count) == sb_paddr;
}

static int node_entry(const u8 *node, u32 index, bool fixed, const u8 **key, size_t *klen,
                      const u8 **val, size_t *vlen)
{
    u16 flags = get_le16(node + 32);
    u32 count = get_le32(node + 36);
    size_t toc = 56u + (size_t)get_le16(node + 40);
    size_t key_start = toc + (size_t)get_le16(node + 42);
    size_t val_end = SEP_XARM_BLOCK_SIZE - ((flags & 1u) ? APFS_ROOT_INFO_SIZE : 0u);
    size_t stride = fixed ? 4u : 8u;
    if (key_start > val_end || toc + (size_t)count * stride > key_start)
        return -1;

    const u8 *it = node + toc + (size_t)index * stride;
    size_t ko = get_le16(it), kl = fixed ? 16u : get_le16(it + 2);
    size_t vo = get_le16(it + (fixed ? 2 : 4)), vl = fixed ? 16u : get_le16(it + 6);
    size_t avail = val_end - key_start;
    if (ko > avail || kl > avail - ko || vo > avail || vl > vo)
        return -1;
    *key = node + key_start + ko;
    *klen = kl;
    *val = node + val_end - vo;
    *vlen = vl;
    return 0;
}

static int omap_lookup(const struct apfs_dev *dev, u64 omap_paddr, u64 oid, u64 xid, u8 *tmp,
                       u64 *out_paddr)
{
    if (read_apfs_obj(dev, omap_paddr, tmp) || get_le64(tmp + 8) != omap_paddr)
        return -1;
    u64 tree_paddr = get_le64(tmp + 48);
    if (read_apfs_btree(dev, tree_paddr, tree_paddr, true, tmp))
        return -1;

    const u8 *best_v = NULL;
    u64 best_xid = 0;
    for (u32 i = 0, count = get_le32(tmp + 36); i < count; i++) {
        const u8 *k, *v;
        size_t kl, vl;
        if (node_entry(tmp, i, true, &k, &kl, &v, &vl))
            return -1;
        u64 kx = unaligned_le64(k + 8);
        if (unaligned_le64(k) == oid && kx <= xid && (!best_v || kx > best_xid)) {
            best_v = v;
            best_xid = kx;
        }
    }
    if (!best_v || (unaligned_le32(best_v) & 1u) ||
        unaligned_le32(best_v + 4) != SEP_XARM_BLOCK_SIZE)
        return -1;
    *out_paddr = unaligned_le64(best_v + 8);
    return 0;
}

static bool is_gigalocker_name(const u8 *name, size_t len)
{
    if (len != 3 && (len != 39 || !parse_uuid_raw((const char *)name, 36, NULL, true)))
        return false;
    return !memcmp(name + len - 3, ".gl", 3);
}

static int find_unique_rec(const u8 *root, u32 count, u64 want_key0, size_t min_kl, size_t min_vl,
                           const u8 **out_k, const u8 **out_v)
{
    bool found = false;
    for (u32 i = 0; i < count; i++) {
        const u8 *k, *v;
        size_t kl, vl;
        if (node_entry(root, i, false, &k, &kl, &v, &vl))
            return -1;
        if (kl >= 8 && unaligned_le64(k) == want_key0) {
            if (kl < min_kl || vl < min_vl || found)
                return -1;
            *out_k = k;
            *out_v = v;
            found = true;
        }
    }
    return found ? 0 : -1;
}

static int xart_extent(const struct apfs_dev *dev, const u8 *vol, u64 xid, u8 *root,
                       u64 *extent_blk)
{
    u64 root_oid = get_le64(vol + 136), root_paddr;
    if (!(get_le64(vol + 264) & APFS_FS_UNENCRYPTED) ||
        omap_lookup(dev, get_le64(vol + 128), root_oid, xid, root, &root_paddr) ||
        read_apfs_btree(dev, root_paddr, root_oid, false, root))
        return -1;

    u32 count = get_le32(root + 36);
    bool have_file = false;
    u64 gl_file = 0;
    for (u32 i = 0; i < count; i++) {
        const u8 *k, *v;
        size_t kl, vl;
        if (node_entry(root, i, false, &k, &kl, &v, &vl))
            return -1;
        if (kl < 12 || vl < 8 || unaligned_le64(k) != ((9ULL << 60) | 2ULL))
            continue;
        size_t nlen = unaligned_le32(k + 8) & 0x3ffu;
        if (!nlen || 12u + nlen > kl || k[12u + nlen - 1u] != 0)
            return -1;
        if (is_gigalocker_name(k + 12, nlen - 1u)) {
            if (have_file)
                return -1;
            gl_file = unaligned_le64(v);
            have_file = true;
        }
    }
    const u8 *k, *v;
    if (!have_file || find_unique_rec(root, count, (3ULL << 60) | gl_file, 8, 92, &k, &v))
        return -1;
    u64 priv_id = unaligned_le64(v + 8);
    if (find_unique_rec(root, count, (8ULL << 60) | priv_id, 16, 24, &k, &v) ||
        unaligned_le64(k + 8) || unaligned_le64(v) != SEP_XARM_STORE_SIZE || unaligned_le64(v + 16))
        return -1;
    u64 paddr = unaligned_le64(v + 8);
    const u64 store_blks = SEP_XARM_STORE_SIZE / SEP_XARM_BLOCK_SIZE;
    if (paddr > dev->blocks || store_blks > dev->blocks - paddr)
        return -1;
    *extent_blk = paddr;
    return 0;
}

static int locate_gl_extent(const struct apfs_dev *dev, u8 *bufs, u64 *extent_blk)
{
    u8 *tmp1 = bufs, *best = bufs + SEP_XARM_BLOCK_SIZE, *cand = bufs + 2u * SEP_XARM_BLOCK_SIZE;

    if (read_apfs_obj(dev, 0, tmp1))
        return -1;
    u64 blocks = get_le64(tmp1 + 40);
    if (!blocks || blocks > dev->blocks || !valid_nxsb(tmp1, blocks))
        return -1;
    struct apfs_dev cdev = *dev;
    cdev.blocks = blocks;

    u32 desc_raw = get_le32(tmp1 + 104);
    u64 desc_count = desc_raw, desc_base = get_le64(tmp1 + 112);
    if ((desc_raw & (1u << 31)) || !desc_count || desc_count > 1024 || desc_base > blocks ||
        desc_count > blocks - desc_base)
        return -1;

    bool have_best = false;
    u64 best_xid = 0;
    for (u64 p = desc_base; p < desc_base + desc_count; p++) {
        if (read_apfs_obj(&cdev, p, cand))
            continue;
        u64 xid = get_le64(cand + 16);
        if (valid_nxsb(cand, blocks) && valid_checkpoint(cand, p, desc_base, desc_count) &&
            (!have_best || xid > best_xid)) {
            u8 *swap = best;
            best = cand;
            cand = swap;
            best_xid = xid;
            have_best = true;
        }
    }
    if (!have_best)
        return -1;

    u64 omap = get_le64(best + 160), found_blk = 0;
    bool found = false;
    for (size_t i = 0; i < 100; i++) {
        u64 oid = get_le64(best + 184 + i * 8), vol_paddr;
        if (!oid)
            continue;
        if (omap_lookup(&cdev, omap, oid, best_xid, tmp1, &vol_paddr) ||
            read_apfs_obj(&cdev, vol_paddr, cand) || memcmp(cand + 32, "APSB", 4) ||
            get_le64(cand + 8) != oid || get_le64(cand + 16) > best_xid)
            return -1;
        if (get_le16(cand + 964) == APFS_XART_ROLE) {
            if (found || xart_extent(&cdev, cand, get_le64(cand + 16), tmp1, &found_blk))
                return -1;
            found = true;
        }
    }
    if (!found)
        return -1;
    *extent_blk = found_blk;
    return 0;
}

/* ---- Layer 3: Read-only gigalocker (.gl) in-RAM snapshot ---- */

static int find_record_idx(const struct sep_xarm_store *store, u8 kind, const u8 uuid[16])
{
    for (u32 i = 0; i < store->count; i++) {
        if (store->records[i].kind == kind && !memcmp(store->records[i].uuid, uuid, 16))
            return (int)i;
    }
    return -1;
}

static void *alloc_aligned_4k(size_t size)
{
#ifdef SEP_CSR_HOST
    void *p = NULL;
    return posix_memalign(&p, SEP_XARM_BLOCK_SIZE, size) == 0 ? p : NULL;
#else
    return memalign(SEP_XARM_BLOCK_SIZE, size);
#endif
}

void sep_xarm_free(struct sep_xarm_store *store)
{
#ifdef SEP_CSR_HOST
    if (!store)
        return;
#endif
    for (u32 i = 0; i < store->count; i++)
        free(store->records[i].data);
    memset(store, 0, sizeof(*store));
}

SEP_CSR_EXPORT int sep_xarm_load(sep_xarm_read_fn read_blocks, void *read_ctx,
                                 struct sep_xarm_store *store)
{
#ifdef SEP_CSR_HOST
    if (!read_blocks || !store)
        return -1;
#endif
    memset(store, 0, sizeof(*store));

    const u32 slot_blks = SEP_XARM_SLOT_SIZE / SEP_XARM_BLOCK_SIZE;
    const u32 chunk_slots = 28u; /* 28 * 9 = 252 <= NVME_MAX_READ_BLOCKS (256) */
    u8 *chunk = alloc_aligned_4k(chunk_slots * SEP_XARM_SLOT_SIZE);
    if (!chunk)
        return -1;

    struct apfs_dev dev = {.read_blocks = read_blocks, .ctx = read_ctx};
    u64 gl_blk = 0;
    if (find_isc_partition(read_blocks, read_ctx, chunk, &dev.part_lba, &dev.blocks) ||
        locate_gl_extent(&dev, chunk, &gl_blk))
        goto fail;

    const u64 gl_lba = dev.part_lba + gl_blk;
    for (u32 base_s = 0; base_s < SEP_XARM_MAX_SLOTS; base_s += chunk_slots) {
        u32 batch = SEP_XARM_MAX_SLOTS - base_s;
        if (batch > chunk_slots)
            batch = chunk_slots;
        if (XARM_READ(read_blocks, read_ctx, gl_lba + (u64)base_s * slot_blks, chunk,
                      batch * slot_blks))
            goto fail;
        for (u32 j = 0; j < batch; j++) {
            const u8 *raw = chunk + (size_t)j * SEP_XARM_SLOT_SIZE;
            u8 kind = raw[GL_KEY_KIND];
            const u8 *uuid = raw + GL_KEY_UUID;
            u32 len = unaligned_le32(raw + GL_LENGTH);
            u64 rev = unaligned_le64(raw + GL_REVISION);
            if (kind < 1 || kind > 4 || (kind <= 2 && memcmp(uuid, zero_uuid, 16)) || !len ||
                len > SEP_XARM_MAX_VALUE ||
                crc32_ieee(raw + GL_HEADER_SIZE, len) != unaligned_le32(raw + GL_CRC))
                continue;
            if (rev > store->max_revision)
                store->max_revision = rev;

            int idx = find_record_idx(store, kind, uuid);
            if (idx >= 0 && rev < store->records[idx].revision)
                continue;
            u8 *copy = malloc(len);
            if (!copy)
                goto fail;
            memcpy(copy, raw + GL_HEADER_SIZE, len);
            struct sep_xarm_record *r =
                idx >= 0 ? &store->records[idx] : &store->records[store->count++];
            if (idx >= 0)
                free(r->data);
            r->kind = kind;
            memcpy(r->uuid, uuid, 16);
            r->len = len;
            r->revision = rev;
            r->data = copy;
        }
    }
    if (find_record_idx(store, 1, zero_uuid) < 0 || find_record_idx(store, 2, zero_uuid) < 0)
        goto fail;
    free(chunk);
    return 0;

fail:
    free(chunk);
    sep_xarm_free(store);
    return -1;
}

u64 sep_xarm_kind1_revision(const struct sep_xarm_store *store)
{
    if (!store)
        return 0;
    int idx = find_record_idx(store, 1, zero_uuid);
    return idx >= 0 ? store->records[idx].revision : 0;
}

u64 sep_xarm_max_revision(const struct sep_xarm_store *store)
{
    return store ? store->max_revision : 0;
}

/* ---- Layer 4: Read-only EP_XARM (0x13) mailbox service ---- */

static bool ool_await_written(const struct sep_csr_transport *tp, void *buf, size_t len)
{
#ifdef SEP_CSR_HOST
    u64 start = tp->now_us ? tp->now_us(tp->ctx) : 0;
#else
    (void)tp;
#endif
    for (unsigned int tries = 0; tries < 200u; tries++) {
#ifdef SEP_CSR_HOST
        if (tp->dma_from_dev)
            tp->dma_from_dev(tp->ctx, buf, len);
#else
        dc_civac_range(buf, len);
#endif
        const u8 *p = buf;
        for (size_t i = 0; i < len; i++) {
            if (p[i] != SEP_XARM_POISON_OUT)
                return true;
        }
#ifdef SEP_CSR_HOST
        if (tp->now_us && tp->now_us(tp->ctx) - start >= 200000u)
            break;
#else
        udelay(1000);
#endif
    }
    return false;
}

static int xarm_reply(const struct sep_csr_transport *tp, struct sep_xarm_ctx *xc, u64 req,
                      u8 status, u16 reply_len, u8 reply_arg0)
{
    u8 tag = (u8)(req >> 8);
    u64 reply = (u64)SEP_CSR_EP_XARM | ((u64)tag << 8) | ((u64)status << 16) |
                ((u64)reply_len << 24) | ((u64)reply_arg0 << 40);
    if (xc->log_count < SEP_XARM_LOG_MAX) {
        xc->log[xc->log_count][0] = req;
        xc->log[xc->log_count][1] = reply;
    }
    xc->log_count++;
    if (status != SEP_XARM_STATUS_OK)
        xc->refused++;
#ifdef SEP_CSR_HOST
    return tp->send_msg(tp->ctx, reply, 0);
#else
    struct asc_message msg = {.msg0 = reply, .msg1 = 0};
    return asc_send(tp->ctx, &msg) ? 0 : -1;
#endif
}

/* Takes the request bytes out of the outbound buffer and poisons it for the next request. */
static bool xarm_take_request(const struct sep_csr_transport *tp, const struct sep_xarm_ctx *xc,
                              const struct sep_csr_handoff *h, u16 req_len, u8 uuid[16])
{
#ifdef SEP_CSR_HOST
    if (!xc->xarm_out)
        return false;
#endif
    if (req_len < 16u || req_len > h->xarm_size || !ool_await_written(tp, xc->xarm_out, req_len))
        return false;
    memcpy(uuid, xc->xarm_out, 16u);
    memset(xc->xarm_out, SEP_XARM_POISON_OUT, req_len);
#ifdef SEP_CSR_HOST
    if (tp->dma_to_dev)
        tp->dma_to_dev(tp->ctx, xc->xarm_out, req_len);
#else
    dc_cvac_range(xc->xarm_out, req_len);
#endif
    return true;
}

/*
 * Answers the SEP's xART requests the way Linux does in its read-only phase: reads come from the
 * snapshot, the protected-data query waits for the buffers, and deleting a record that is not in
 * the store succeeds. Writes, and deletes of stored records, are refused.
 */
int sep_xarm_service(const struct sep_csr_transport *tp, const struct sep_csr_handoff *h, u64 msg0,
                     u32 msg1)
{
    (void)msg1;
#ifdef SEP_CSR_HOST
    if (!tp || !tp->send_msg || !tp->xarm_ctx || !h)
        return -1;
#endif

    struct sep_xarm_ctx *xc = tp->xarm_ctx;
    u8 op = (u8)(msg0 >> 16), arg0 = (u8)(msg0 >> 40);
    u16 req_len = (u16)((msg0 >> 24) & 0xffffu);

    if (op >= SEP_XARM_OP_NOTIFY_FIRST && op <= SEP_XARM_OP_NOTIFY_LAST)
        return 0;

    bool live = (h->flags & SEP_HANDOFF_FLAG_XARM_OOL_LIVE)
#ifdef SEP_CSR_HOST
                && xc->xarm_in
#endif
        ;

    if (op == SEP_XARM_OP_QUERY_PROTECTED) {
        if (!live) {
            xc->query_deferred = true;
            xc->query_req = msg0;
            return 0;
        }
        return xarm_reply(tp, xc, msg0, SEP_XARM_STATUS_OK, 0, 1u);
    }
    if (!live)
        return xarm_reply(tp, xc, msg0, SEP_XARM_STATUS_FAILED, 0, 0);

    u8 status = SEP_XARM_STATUS_FAILED;
    u16 reply_len = 0;
    const u8 *src = NULL;
    size_t prefix = 0, src_len = 0;
    u8 uuid[16] = {0};

    if (op == SEP_XARM_OP_GET_OS_UUID) {
        if (!xc->has_os_uuid) {
            status = SEP_XARM_STATUS_UNAVAILABLE;
        } else {
            src = xc->os_uuid;
            src_len = 16u;
        }
    } else if (
#ifdef SEP_CSR_HOST
        xc->store &&
#endif
        (op == SEP_XARM_OP_ROOT_READ || op == SEP_XARM_OP_SESSION_READ ||
         op == SEP_XARM_OP_SESSION_DELETE)) {
        u8 kind = (u8)(1u + (arg0 & 1u));
        bool ok = true;
        if (op == SEP_XARM_OP_ROOT_READ) {
            prefix = XARM_ROOT_READ_PREFIX;
        } else {
            kind = (u8)(3u + (arg0 & 1u));
            ok = (op != SEP_XARM_OP_SESSION_READ || req_len == 16u) &&
                 xarm_take_request(tp, xc, h, req_len, uuid);
        }
        if (ok) {
            int idx = find_record_idx(xc->store, kind, uuid);
            if (idx < 0) {
                /* Nothing stored: an empty read, or a delete with nothing to do. */
                status = SEP_XARM_STATUS_OK;
            } else if (op != SEP_XARM_OP_SESSION_DELETE) {
                src = xc->store->records[idx].data;
                src_len = xc->store->records[idx].len;
            }
        }
    }

    if (src && prefix + src_len <= h->xarm_size) {
        memset(xc->xarm_in, 0, prefix);
        memcpy((u8 *)xc->xarm_in + prefix, src, src_len);
        size_t flush_len = prefix + src_len;
#ifdef SEP_CSR_HOST
        if (tp->dma_to_dev)
            tp->dma_to_dev(tp->ctx, xc->xarm_in, flush_len);
#else
        dc_cvac_range(xc->xarm_in, flush_len);
#endif
        reply_len = (op == SEP_XARM_OP_GET_OS_UUID) ? req_len : (u16)flush_len;
        status = SEP_XARM_STATUS_OK;
    }
    return xarm_reply(tp, xc, msg0, status, reply_len, 0);
}

/* Answers a protected-data query held back until the xARM buffers were registered. */
int sep_xarm_release_query(const struct sep_csr_transport *tp, const struct sep_csr_handoff *h)
{
#ifdef SEP_CSR_HOST
    if (!tp || !tp->send_msg || !tp->xarm_ctx || !h)
        return -1;
#endif
    (void)h;
    struct sep_xarm_ctx *xc = tp->xarm_ctx;
    if (!xc->query_deferred)
        return 0;
    xc->query_deferred = false;
    return xarm_reply(tp, xc, xc->query_req, SEP_XARM_STATUS_OK, 0, 1u);
}

int sep_xarm_load_nvme_with_ops(const struct sep_xarm_nvme_ops *ops, bool *keep_running,
                                u64 *retained_hi, struct sep_xarm_store *store)
{
    if (retained_hi)
        *retained_hi = 0;
    bool started_here = !*keep_running;
    if (started_here && !ops->init())
        return -1;
    u64 after_init = started_here && ops->high_water ? ops->high_water() : 0;
    if (ops->while_up)
        ops->while_up(ops->while_up_arg);
    int ret = ops->load(store);
    if (started_here) {
        /*
         * Post-M4 ANS cannot be powered off right before U-Boot/Linux: U-Boot
         * cannot cold-start a powered-off post-M4 ANS. Keeping keep_running
         * set leaves T8132/T604x/T814x/T6050 running for adoption and still
         * quiesces T8152 in nvme_shutdown(), while M1-M3 shut down cleanly.
         */
        if (ops->post_m4()) {
            *keep_running = true;
            if (retained_hi)
                *retained_hi = after_init;
        }
        if (!ops->shutdown()) {
            if (!ret)
                sep_xarm_free(store);
            return -1;
        }
    }
    return ret;
}

#if defined(ESP_STAGE2) && !defined(SEP_CSR_HOST)
static u64 sep_xarm_retained_hi;

static u64 sep_xarm_heap_high_water(void)
{
    return (u64)heapblock_high_water();
}

int sep_xarm_load_default(struct sep_xarm_store *store)
{
    return sep_xarm_load(NULL, NULL, store);
}

int sep_xarm_load_nvme(struct sep_xarm_store *store, void (*while_up)(void *arg), void *arg)
{
    const struct sep_xarm_nvme_ops ops = {
        .init = nvme_init,
        .shutdown = nvme_shutdown,
        .post_m4 = nvme_post_m4,
        .high_water = sep_xarm_heap_high_water,
        .load = sep_xarm_load_default,
        .while_up = while_up,
        .while_up_arg = arg,
    };
    return sep_xarm_load_nvme_with_ops(&ops, &nvme_keep_running_for_linux, &sep_xarm_retained_hi,
                                       store);
}

u64 sep_xarm_nvme_retained_hi(void)
{
    u64 hi = sep_xarm_retained_hi;
    sep_xarm_retained_hi = 0;
    return hi;
}
#endif
