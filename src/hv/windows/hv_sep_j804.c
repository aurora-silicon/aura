/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) Touch ID (AppleMesaBio / ACPI\NTAS00B0) EL2 support.
 *
 * Security & safety invariants:
 *   - Aura EL2 NEVER sends a message to the SEP mailbox (0x28A710080), preserving
 *     iBoot's one-shot warm registration for Windows.
 *   - dart-sep (0x288C80000) stays strictly EL2-owned and is NEVER reset or exposed
 *     to Windows. Only SID 0 is programmed (2-table-level walk, ias 36, TCR=1,
 *     ENABLE_STREAMS W1S bit 0). SID 1 (SEPFW) and SID 2 (esm exclave) are verified
 *     unchanged before and after setup.
 *   - SEPFW carveout is denied from Stage-2 guest access.
 *   - Shared NUB GPIO (0x3081F0000), AP GPIO (0x31A000000), and PMGR G0 (0x300700000)
 *     are NEVER mapped to Windows: only exact pin 37 (NUB, RW), pin 164 (AP, RO),
 *     ps_spi_p (0xD40, RW), and ps_spi2 (0x10C0, RW) are forwarded through an alias page.
 *   - iBootSystemContainer (nvme0n1p1) is NEVER exposed to AHCI. APFS Fletcher-64
 *     metadata lookup locates the sole contiguous 6 MiB .gl extent before AHCI's
 *     partition fence is armed, and registers a separate narrow NVMe xART fence.
 *     Writes default to OFF and require APFS single-owner/unsnapshotted validation
 *     plus explicit runtime arming (OP_ARM_WRITES) and immediate NVMe flush + normal
 *     CC.SHN shutdown.
 *   - Windows derives its own deterministic SEP OS identity UUID from
 *     /chosen/apfs-preboot-uuid (distinct from both macOS and Linux) and NEVER
 *     prints UUIDs, manifests, or xART payloads to the serial log.
 */

#include "hv_sep_j804.h"
#include "adt.h"
#include "cpu_regs.h"
#include "exception.h"
#include "hv.h"
#include "hv_ahci_nvme.h"
#include "hv_t8152.h"
#include "malloc.h"
#include "memory.h"
#include "mtp_dart_t8152.h"
#include "nvme.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

extern void aura_sha256(const void *data, size_t size, u8 digest[32]);

#define J804_BOARD_ID 0x22

#define J804_SEP_DART_BASE       0x288C80000UL
#define J804_SEP_DART_PROTECT    0x200UL
#define J804_SEP_DART_ENABLE     0xC00UL
#define J804_SEP_DART_TCR(sid)   (0x1000UL + 4UL * (sid))
#define J804_SEP_DART_TTBR(sid)  (0x1400UL + 4UL * (sid))
#define J804_SEP_DART_GEN3_ROUTE 0x4604UL
#define J804_SEP_DART_TLBI       0x200000880UL

#define J804_SEP_MBOX_PHYS 0x28A710080UL
#define J804_SEP_MBOX_SIZE 0x80UL

#define J804_SPI2_BASE 0x331108000UL
#define J804_SPI2_SIZE 0x4000UL

#define J804_NUB_GPIO_PIN37_PA 0x3081F0094UL /* 0x3081F0000 + 37 * 4 */
#define J804_AP_GPIO_PIN164_PA 0x31A000290UL /* 0x31A000000 + 164 * 4 */
#define J804_PMGR_PS_SPI_P_PA  0x300700D40UL
#define J804_PMGR_PS_SPI2_PA   0x3007010C0UL

#define APFS_BLOCK               4096U
#define APFS_ROOT_INFO_SIZE      40U
#define APFS_XART_ROLE           0x100U
#define APFS_GL_FILE_SIZE        0x600000ULL
#define APFS_GL_BLOCKS           (APFS_GL_FILE_SIZE / APFS_BLOCK) /* 1536 */
#define APFS_FS_UNENCRYPTED      1ULL
#define APFS_INODE_WAS_CLONED    0x10ULL
#define APFS_INODE_EVER_CLONED   0x400ULL
#define APFS_FLETCHER_MOD        0xFFFFFFFFULL

/* Apple iBootSystemContainer (iSC) GPT partition type GUID in on-disk LE order:
 * 69646961-6700-11aa-aa11-00306543ecac */
static const u8 isc_type_guid[16] = {
    0x61, 0x69, 0x64, 0x69, 0x00, 0x67, 0xaa, 0x11,
    0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
};

static bool sep_prepared;
static bool sep_warm_shmem_sent;
static u8 *sep_handoff_buf; /* 64 KiB RO handoff region */
static u8 *sep_arena_buf;   /* 4 MiB NC DMA arena */
static u8 *sep_xart_bounce; /* 4 KiB EL2-heap bounce for NVMe xART block I/O */

static bool xart_discovered;
static bool xart_write_ok;
static bool xart_writes_armed;
static u64 xart_gl_first_lba;
static u64 xart_gl_byte_off;

static u16 rd16(const u8 *p, u32 off)
{
    return (u16)p[off] | ((u16)p[off + 1] << 8);
}

static u32 rd32(const u8 *p, u32 off)
{
    return (u32)p[off] | ((u32)p[off + 1] << 8) | ((u32)p[off + 2] << 16) |
           ((u32)p[off + 3] << 24);
}

static u64 rd64(const u8 *p, u32 off)
{
    return (u64)rd32(p, off) | ((u64)rd32(p, off + 4) << 32);
}

static bool safe_read32(u64 pa, u32 *out)
{
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    u32 v = read32(pa);
    sysop("dsb sy");
    exc_guard = saved;
    if (exc_count != before)
        return false;
    *out = v;
    return true;
}

static inline void sep_gen3_tlbi_sid0(u32 route)
{
    u64 lo = (1ULL << 60) | ((u64)(route & 0xfU) << 56);
    u64 hi = 0;

    sysop("dsb st");
#ifdef HV_SEP_J804_HOST_TEST
    extern void host_sep_tlbi(u64 lo, u64 hi);
    host_sep_tlbi(lo, hi);
#else
    __asm__ volatile("stp %0, %1, [%2]\n\t"
                     "dsb ish\n\t"
                     ".inst 0xd50881bf\n\t" /* tlbi vale1os, xzr */
                     "dsb osh\n\t"
                     :
                     : "r"(lo), "r"(hi), "r"((uintptr_t)J804_SEP_DART_TLBI)
                     : "memory");
#endif
}

/* ---- APFS Fletcher-64 xART .gl extent locator -------------------------------------------- */

struct apfs_ctx {
    j804_sep_block_read_fn read_fn;
    void *opaque;
    u64 part_first_lba;
    u64 part_blocks;
    u8 *dma_blk; /* 4 KiB DMA-safe scratch */
};

static u64 apfs_checksum(const u8 *blk)
{
    u64 s1 = 0, s2 = 0;
    for (u32 off = 8; off < APFS_BLOCK; off += 4) {
        s1 = (s1 + (u64)rd32(blk, off)) % APFS_FLETCHER_MOD;
        s2 = (s2 + s1) % APFS_FLETCHER_MOD;
    }
    u64 c1 = (APFS_FLETCHER_MOD - (s1 + s2) % APFS_FLETCHER_MOD) % APFS_FLETCHER_MOD;
    u64 c2 = (APFS_FLETCHER_MOD - (s1 + c1) % APFS_FLETCHER_MOD) % APFS_FLETCHER_MOD;
    return (c2 << 32) | c1;
}

static bool apfs_read_obj(struct apfs_ctx *ctx, u64 container_blocks, u64 paddr, u8 out[APFS_BLOCK])
{
    if (paddr >= container_blocks || paddr >= ctx->part_blocks)
        return false;
    if (!ctx->read_fn(ctx->opaque, ctx->part_first_lba + paddr, 1, ctx->dma_blk))
        return false;
    if (rd64(ctx->dma_blk, 0) != apfs_checksum(ctx->dma_blk))
        return false;
    memcpy(out, ctx->dma_blk, APFS_BLOCK);
    return true;
}

static bool apfs_valid_checkpoint(struct apfs_ctx *ctx, u64 container_blocks, const u8 *sb,
                                  u64 sb_paddr, u64 desc_base, u64 desc_count, u8 *tmp1, u8 *tmp2)
{
    if (rd64(sb, 112) != desc_base || (u64)rd32(sb, 104) != desc_count)
        return false;
    u64 index = rd32(sb, 136);
    u64 len = rd32(sb, 140);
    if (index >= desc_count || len < 2 || len > desc_count)
        return false;
    u64 last = desc_base + (index + len - 1) % desc_count;
    if (last != sb_paddr)
        return false;
    u64 xid = rd64(sb, 16);
    for (u64 j = 0; j < len - 1; j++) {
        u64 paddr = desc_base + (index + j) % desc_count;
        if (!apfs_read_obj(ctx, container_blocks, paddr, tmp1))
            return false;
        if ((rd32(tmp1, 24) & 0xffffU) != 12U || rd64(tmp1, 16) != xid)
            return false;
        u32 flags = rd32(tmp1, 32);
        if ((flags & 1U) != (u32)(j == len - 2))
            return false;
        u32 count = rd32(tmp1, 36);
        if (count > (APFS_BLOCK - 40U) / 40U)
            return false;
        for (u32 i = 0; i < count; i++) {
            u32 at = 40U + i * 40U;
            if (rd32(tmp1, at + 8) != APFS_BLOCK)
                return false;
            if (!apfs_read_obj(ctx, container_blocks, rd64(tmp1, at + 32), tmp2))
                return false;
            if (rd64(tmp2, 8) != rd64(tmp1, at + 24) || rd64(tmp2, 16) != xid ||
                rd32(tmp2, 24) != rd32(tmp1, at))
                return false;
        }
    }
    return true;
}

static bool apfs_node_entry(const u8 *node, u32 index, bool fixed, const u8 **key_out,
                            u32 *klen_out, const u8 **val_out, u32 *vlen_out)
{
    if (rd16(node, 34) != 0)
        return false;
    u16 flags = rd16(node, 32);
    if (((flags & 4U) != 0) != fixed)
        return false;
    u32 count = rd32(node, 36);
    if (index >= count || count > 512U)
        return false;
    u32 toc = 56U + rd16(node, 40);
    u32 table_len = rd16(node, 42);
    u32 key_start = toc + table_len;
    u32 val_end = APFS_BLOCK - ((flags & 1U) ? APFS_ROOT_INFO_SIZE : 0U);
    u32 stride = fixed ? 4U : 8U;
    if (key_start > val_end || toc + count * stride > key_start)
        return false;
    u32 item = toc + index * stride;
    u32 ko, kl, vo, vl;
    if (fixed) {
        ko = rd16(node, item);
        kl = 16U;
        vo = rd16(node, item + 2);
        vl = 16U;
    } else {
        ko = rd16(node, item);
        kl = rd16(node, item + 2);
        vo = rd16(node, item + 4);
        vl = rd16(node, item + 6);
    }
    if (ko > val_end - key_start || kl > val_end - (key_start + ko))
        return false;
    if (vo > val_end || vo < vl || val_end - vo < key_start)
        return false;
    u32 ks = key_start + ko;
    u32 vs = val_end - vo;
    if (ks + kl > val_end || vs + vl > val_end)
        return false;
    *key_out = node + ks;
    *klen_out = kl;
    *val_out = node + vs;
    *vlen_out = vl;
    return true;
}

static bool apfs_omap_lookup(struct apfs_ctx *ctx, u64 container_blocks, u64 omap_paddr, u64 oid,
                             u64 xid, u64 *paddr_out, u8 *tmp1, u8 *tmp2)
{
    if (!apfs_read_obj(ctx, container_blocks, omap_paddr, tmp1))
        return false;
    if (rd64(tmp1, 8) != omap_paddr)
        return false;
    u64 tree_paddr = rd64(tmp1, 48);
    if (!apfs_read_obj(ctx, container_blocks, tree_paddr, tmp2))
        return false;
    if (rd64(tmp2, 8) != tree_paddr || rd16(tmp2, 34) != 0 || !(rd16(tmp2, 32) & 4U))
        return false;
    u32 count = rd32(tmp2, 36);
    bool have = false;
    u64 best_xid = 0, best_paddr = 0;
    u32 best_flags = 0, best_sz = 0;
    for (u32 i = 0; i < count; i++) {
        const u8 *k, *v;
        u32 kl, vl;
        if (!apfs_node_entry(tmp2, i, true, &k, &kl, &v, &vl))
            return false;
        u64 k_oid = rd64(k, 0);
        u64 k_xid = rd64(k, 8);
        if (k_oid == oid && k_xid <= xid && (!have || k_xid > best_xid)) {
            have = true;
            best_xid = k_xid;
            best_flags = rd32(v, 0);
            best_sz = rd32(v, 4);
            best_paddr = rd64(v, 8);
        }
    }
    if (!have || (best_flags & 1U) || best_sz != APFS_BLOCK)
        return false;
    *paddr_out = best_paddr;
    return true;
}

static bool is_hex_digit(u8 c)
{
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

static bool apfs_is_gl_name(const u8 *name, u32 len)
{
    if (len == 3 && name[0] == '.' && name[1] == 'g' && name[2] == 'l')
        return true;
    if (len != 39 || name[36] != '.' || name[37] != 'g' || name[38] != 'l')
        return false;
    for (u32 i = 0; i < 36; i++) {
        if (i == 8 || i == 13 || i == 18 || i == 23) {
            if (name[i] != '-')
                return false;
        } else if (!is_hex_digit(name[i])) {
            return false;
        }
    }
    return true;
}

static bool apfs_validate_write_ownership(struct apfs_ctx *ctx, u64 container_blocks,
                                          const u8 *vol, u64 xid, u64 private_id, u64 inode_flags,
                                          u64 physical, u8 *tmp)
{
    if (rd64(vol, 264) != APFS_FS_UNENCRYPTED || rd64(vol, 216) != 0 || rd64(vol, 160) != 0 ||
        rd64(vol, 168) != 0 || (inode_flags & (APFS_INODE_WAS_CLONED | APFS_INODE_EVER_CLONED)))
        return false;
    u64 tree_paddr = rd64(vol, 144);
    if (!apfs_read_obj(ctx, container_blocks, tree_paddr, tmp))
        return false;
    if (rd64(tmp, 8) != tree_paddr || rd64(tmp, 16) > xid || rd32(tmp, 24) != 0x40000002U ||
        rd32(tmp, 28) != 0x0fU || rd16(tmp, 32) != 3U || rd16(tmp, 34) != 0 ||
        rd32(tmp, 36) != 1U)
        return false;
    const u8 *k, *v;
    u32 kl, vl;
    if (!apfs_node_entry(tmp, 0, false, &k, &kl, &v, &vl))
        return false;
    if (kl != 8U || vl < 20U || rd64(k, 0) != ((2ULL << 60) | physical) ||
        rd64(v, 0) != ((1ULL << 60) | APFS_GL_BLOCKS) || rd64(v, 8) != private_id ||
        rd32(v, 16) != 1U)
        return false;
    return true;
}

static bool apfs_locate_xart(struct apfs_ctx *ctx, u64 *gl_paddr_out, bool *write_ok_out)
{
    u8 *base = malloc(APFS_BLOCK);
    u8 *best = malloc(APFS_BLOCK);
    u8 *cand = malloc(APFS_BLOCK);
    u8 *vol = malloc(APFS_BLOCK);
    u8 *root = malloc(APFS_BLOCK);
    u8 *tmp1 = malloc(APFS_BLOCK);
    u8 *tmp2 = malloc(APFS_BLOCK);
    bool ok = false;

    if (!base || !best || !cand || !vol || !root || !tmp1 || !tmp2)
        goto out;

    if (!apfs_read_obj(ctx, ctx->part_blocks, 0, base))
        goto out;
    if (memcmp(base + 32, "NXSB", 4) != 0 || rd32(base, 36) != APFS_BLOCK)
        goto out;
    u64 blocks = rd64(base, 40);
    if (!blocks || blocks > ctx->part_blocks || rd64(base, 56) != 0 || rd64(base, 64) != 2)
        goto out;
    u32 desc_count_raw = rd32(base, 104);
    if (desc_count_raw & (1U << 31))
        goto out;
    u64 desc_count = desc_count_raw;
    u64 desc_base = rd64(base, 112);
    if (!desc_count || desc_count > 1024 || desc_base + desc_count > blocks)
        goto out;

    bool have_best = false;
    u64 best_xid = 0;
    for (u64 p = desc_base; p < desc_base + desc_count; p++) {
        if (!apfs_read_obj(ctx, blocks, p, cand))
            continue;
        u64 cxid = rd64(cand, 16);
        if (memcmp(cand + 32, "NXSB", 4) == 0 && rd32(cand, 36) == APFS_BLOCK &&
            rd64(cand, 40) == blocks && rd64(cand, 56) == 0 && rd64(cand, 64) == 2 &&
            apfs_valid_checkpoint(ctx, blocks, cand, p, desc_base, desc_count, tmp1, tmp2) &&
            cxid > best_xid) {
            best_xid = cxid;
            memcpy(best, cand, APFS_BLOCK);
            have_best = true;
        }
    }
    if (!have_best)
        goto out;

    u64 xid = rd64(best, 16);
    u64 omap = rd64(best, 160);
    bool found_xart = false;
    u64 gl_paddr = 0;
    bool w_ok = false;

    for (u32 i = 0; i < 100U; i++) {
        u64 oid = rd64(best, 184U + i * 8U);
        if (!oid)
            continue;
        u64 vpaddr = 0;
        if (!apfs_omap_lookup(ctx, blocks, omap, oid, xid, &vpaddr, tmp1, tmp2))
            goto out;
        if (!apfs_read_obj(ctx, blocks, vpaddr, vol))
            goto out;
        if (memcmp(vol + 32, "APSB", 4) != 0 || rd64(vol, 8) != oid || rd64(vol, 16) > xid)
            goto out;
        if (rd16(vol, 964) != APFS_XART_ROLE)
            continue;
        if (found_xart)
            goto out; /* multiple xART volumes: fail closed */
        if (!(rd64(vol, 264) & APFS_FS_UNENCRYPTED))
            goto out;

        u64 vxid = rd64(vol, 16);
        u64 vomap = rd64(vol, 128);
        u64 root_oid = rd64(vol, 136);
        u64 root_paddr = 0;
        if (!apfs_omap_lookup(ctx, blocks, vomap, root_oid, vxid, &root_paddr, tmp1, tmp2))
            goto out;
        if (!apfs_read_obj(ctx, blocks, root_paddr, root))
            goto out;
        if (rd64(root, 8) != root_oid || rd64(root, 16) > vxid || rd16(root, 34) != 0 ||
            (rd16(root, 32) & 4U))
            goto out;

        u32 rcount = rd32(root, 36);
        bool have_file = false;
        u64 gl_file = 0;
        for (u32 j = 0; j < rcount; j++) {
            const u8 *k, *v;
            u32 kl, vl;
            if (!apfs_node_entry(root, j, false, &k, &kl, &v, &vl))
                goto out;
            if (kl < 12U || vl < 8U || rd64(k, 0) != ((9ULL << 60) | 2ULL))
                continue;
            u32 nlen = rd32(k, 8) & 0x3ffU;
            if (!nlen || 12U + nlen > kl || k[12U + nlen - 1U] != 0)
                goto out;
            if (apfs_is_gl_name(k + 12, nlen - 1U)) {
                if (have_file)
                    goto out;
                have_file = true;
                gl_file = rd64(v, 0);
            }
        }
        if (!have_file)
            goto out;

        bool have_inode = false;
        u64 priv_id = 0, inode_flags = 0;
        for (u32 j = 0; j < rcount; j++) {
            const u8 *k, *v;
            u32 kl, vl;
            if (!apfs_node_entry(root, j, false, &k, &kl, &v, &vl))
                goto out;
            if (kl >= 8U && rd64(k, 0) == ((3ULL << 60) | gl_file)) {
                if (vl < 92U || have_inode)
                    goto out;
                have_inode = true;
                priv_id = rd64(v, 8);
                inode_flags = rd64(v, 48);
            }
        }
        if (!have_inode)
            goto out;

        bool have_ext = false;
        u64 ext_paddr = 0;
        for (u32 j = 0; j < rcount; j++) {
            const u8 *k, *v;
            u32 kl, vl;
            if (!apfs_node_entry(root, j, false, &k, &kl, &v, &vl))
                goto out;
            if (kl < 16U || rd64(k, 0) != ((8ULL << 60) | priv_id))
                continue;
            if (vl < 24U || rd64(k, 8) != 0 || rd64(v, 0) != APFS_GL_FILE_SIZE || rd64(v, 16) != 0)
                goto out;
            u64 ep = rd64(v, 8);
            if (ep + APFS_GL_BLOCKS > blocks || have_ext)
                goto out;
            have_ext = true;
            ext_paddr = ep;
        }
        if (!have_ext)
            goto out;

        w_ok = apfs_validate_write_ownership(ctx, blocks, vol, vxid, priv_id, inode_flags,
                                             ext_paddr, tmp1);
        gl_paddr = ext_paddr;
        found_xart = true;
    }

    if (found_xart) {
        *gl_paddr_out = gl_paddr;
        *write_ok_out = w_ok;
        ok = true;
    }

out:
    free(tmp2);
    free(tmp1);
    free(root);
    free(vol);
    free(cand);
    free(best);
    free(base);
    return ok;
}

void hv_sep_j804_discover_xart_nvme(j804_sep_block_read_fn read_fn, void *opaque, u64 nsze,
                                    u8 *scratch_4k)
{
    xart_discovered = false;
    xart_write_ok = false;
    xart_writes_armed = false;
    xart_gl_first_lba = 0;
    xart_gl_byte_off = 0;

    if (chip_id != T8152 || board_id != J804_BOARD_ID || !read_fn || !scratch_4k || nsze < 34)
        return;

    /* Read primary GPT header at LBA 1. */
    if (!read_fn(opaque, 1, 1, scratch_4k))
        return;
    if (memcmp(scratch_4k, "EFI PART", 8) != 0)
        return;

    u64 ent_lba = rd64(scratch_4k, 0x48);
    u32 ent_count = rd32(scratch_4k, 0x50);
    u32 ent_size = rd32(scratch_4k, 0x54);
    if (ent_size < 128U || ent_size > APFS_BLOCK || (APFS_BLOCK % ent_size) != 0 ||
        !ent_count || ent_count > 128U || ent_lba < 2)
        return;

    u32 per_blk = APFS_BLOCK / ent_size;
    u32 nblks = (ent_count + per_blk - 1U) / per_blk;
    if (ent_lba + nblks > nsze)
        return;

    bool found_isc = false;
    u64 isc_first = 0, isc_last = 0;
    for (u32 b = 0; b < nblks && !found_isc; b++) {
        if (!read_fn(opaque, ent_lba + b, 1, scratch_4k))
            return;
        for (u32 i = 0; i < per_blk && b * per_blk + i < ent_count; i++) {
            const u8 *e = scratch_4k + i * ent_size;
            if (memcmp(e, isc_type_guid, 16) == 0) {
                isc_first = rd64(e, 0x20);
                isc_last = rd64(e, 0x28);
                if (isc_first > 0 && isc_last >= isc_first && isc_last < nsze)
                    found_isc = true;
                break;
            }
        }
    }
    if (!found_isc) {
        printf("HV: T8152 SEP: iSC partition not found in GPT\n");
        return;
    }

    struct apfs_ctx ctx = {
        .read_fn = read_fn,
        .opaque = opaque,
        .part_first_lba = isc_first,
        .part_blocks = isc_last - isc_first + 1,
        .dma_blk = scratch_4k,
    };

    u64 gl_paddr = 0;
    bool w_ok = false;
    if (!apfs_locate_xart(&ctx, &gl_paddr, &w_ok)) {
        printf("HV: T8152 SEP: APFS .gl xART extent not found or validation failed\n");
        return;
    }

    xart_gl_first_lba = isc_first + gl_paddr;
    xart_gl_byte_off = gl_paddr * APFS_BLOCK;
    xart_write_ok = w_ok;
    xart_discovered = true;

    /* Arm the narrow xART NVMe fence in READ-ONLY mode initially (writable=false). */
    nvme_set_xart_fence(1, xart_gl_first_lba, xart_gl_first_lba + APFS_GL_BLOCKS - 1, false);
    printf("HV: T8152 SEP: APFS .gl extent validated at iSC+0x%lx (1536 blocks, write_ok=%d, "
           "writes_armed=0)\n",
           xart_gl_byte_off, (int)xart_write_ok);
}

/* ---- Stage-2 hooks ----------------------------------------------------------------------- */

static u64 sep_mbox_recv_hi_latch;
static u64 sep_mbox_send_lo_latch;

static inline void sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi)
{
#ifdef HV_SEP_J804_HOST_TEST
    extern void host_sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi);
    host_sep_mbox_ldp(pa, lo, hi);
#else
    asm volatile("ldp %0, %1, [%2]" : "=r"(*lo), "=r"(*hi) : "r"(pa) : "memory");
#endif
}

static inline void sep_mbox_stp(u64 pa, u64 lo, u64 hi)
{
#ifdef HV_SEP_J804_HOST_TEST
    extern void host_sep_mbox_stp(u64 pa, u64 lo, u64 hi);
    host_sep_mbox_stp(pa, lo, hi);
#else
    asm volatile("stp %0, %1, [%2]" : : "r"(lo), "r"(hi), "r"(pa) : "memory");
#endif
}

static bool sep_mbox_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_MESA_MBOX_ALIAS_BASE;
    if (off >= J804_SEP_MBOX_SIZE) {
        if (!write)
            val[0] = 0;
        return true;
    }

    /* T8152 SEP uses the counted post-office FIFO, which transfers messages via
     * 128-bit LDP/STP at +0x00 (RX) and +0x10 (TX) and 32-bit status at +0x20.
     * Support native 128-bit (width==4), split 64-bit (width==3), and 32-bit (width==2). */
    if (width == 4 && !(off & 15)) {
        if (write) {
            if (off == 0x10UL && (val[0] & 0xFFULL) == 0xFEULL)
                sep_warm_shmem_sent = true;
            sep_mbox_stp(J804_SEP_MBOX_PHYS + off, val[0], val[1]);
        } else {
            u64 lo = 0, hi = 0;
            sep_mbox_ldp(J804_SEP_MBOX_PHYS + off, &lo, &hi);
            val[0] = lo;
            val[1] = hi;
        }
        return true;
    }

    if (width == 3 && !(off & 7)) {
        if (!write) {
            if (off == 0x00UL) {
                u64 lo = 0, hi = 0;
                sep_mbox_ldp(J804_SEP_MBOX_PHYS + 0x00UL, &lo, &hi);
                sep_mbox_recv_hi_latch = hi;
                val[0] = lo;
            } else if (off == 0x08UL) {
                val[0] = sep_mbox_recv_hi_latch;
            } else {
                val[0] = read64(J804_SEP_MBOX_PHYS + off);
            }
        } else {
            if (off == 0x10UL) {
                sep_mbox_send_lo_latch = val[0];
            } else if (off == 0x18UL) {
                if ((sep_mbox_send_lo_latch & 0xFFULL) == 0xFEULL)
                    sep_warm_shmem_sent = true;
                sep_mbox_stp(J804_SEP_MBOX_PHYS + 0x10UL, sep_mbox_send_lo_latch, val[0]);
            } else {
                write64(J804_SEP_MBOX_PHYS + off, val[0]);
            }
        }
        return true;
    }

    if (width == 2 && !(off & 3)) {
        if (write)
            write32(J804_SEP_MBOX_PHYS + off, (u32)val[0]);
        else
            val[0] = read32(J804_SEP_MBOX_PHYS + off);
        return true;
    }

    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool sep_spi2_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_SPI2_BASE;
    if (width != 2 || (off & 3) || off >= 0x200UL) {
        if (!write) {
            val[0] = 0;
            if (width > 3)
                val[1] = 0;
        }
        return true;
    }

    u64 pa = J804_SPI2_BASE + off;
    if (write) {
        write32(pa, (u32)val[0]);
    } else {
        u32 v = 0;
        val[0] = safe_read32(pa, &v) ? v : 0;
    }
    return true;
}

static bool sep_gpio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_MESA_GPIO_ALIAS_BASE;
    if (width != 2) {
        if (!write)
            val[0] = 0;
        return true;
    }

    u64 pa = 0;
    bool allow_write = false;
    switch (off) {
        case 0x00:
            pa = J804_NUB_GPIO_PIN37_PA;
            allow_write = true;
            break;
        case 0x04:
            pa = J804_AP_GPIO_PIN164_PA;
            allow_write = false;
            break;
        case 0x08:
            pa = J804_PMGR_PS_SPI_P_PA;
            allow_write = true;
            break;
        case 0x0C:
            pa = J804_PMGR_PS_SPI2_PA;
            allow_write = true;
            break;
        default:
            if (!write)
                val[0] = 0;
            return true;
    }

    if (write) {
        if (allow_write)
            write32(pa, (u32)val[0]);
    } else {
        u32 v = 0;
        if (safe_read32(pa, &v))
            val[0] = v;
        else
            val[0] = 0;
    }
    return true;
}

/* ---- dart-sep owned SID 0 setup (2-table-level ias=36 walk, TCR=1, ZERO reset) ----------- */

static int sep_map_dart_sid0(u64 arena_pa, u64 arena_size, struct j804_mesa_handoff *h)
{
    if (arena_size != HV_MESA_ARENA_SIZE || (arena_pa & (MTP_DART_PAGE - 1)))
        return -1;

    u32 protect = 0, enable = 0, s0_tcr = 0, s0_ttbr = 0;
    u32 s1_tcr = 0, s1_ttbr = 0, s2_tcr = 0, s2_ttbr = 0, route = 0;

    if (!safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_PROTECT, &protect) ||
        !safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_ENABLE, &enable) ||
        !safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TCR(0), &s0_tcr) ||
        !safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TTBR(0), &s0_ttbr) ||
        !safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TCR(1), &s1_tcr) ||
        !safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TTBR(1), &s1_ttbr) ||
        !safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TCR(2), &s2_tcr) ||
        !safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TTBR(2), &s2_ttbr) ||
        !safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_GEN3_ROUTE, &route)) {
        printf("HV: T8152 SEP: dart-sep register read faulted\n");
        return -1;
    }

    h->sid1_tcr_before = s1_tcr;
    h->sid1_ttbr_before = s1_ttbr;
    h->sid2_tcr_before = s2_tcr;
    h->sid2_ttbr_before = s2_ttbr;

    if (protect & 1U) {
        printf("HV: T8152 SEP: dart-sep is locked (protect=0x%x); refusing\n", protect);
        return -1;
    }
    if ((enable & 1U) || (s0_ttbr & 1U)) {
        printf("HV: T8152 SEP: dart-sep SID 0 already in use (enable=0x%x ttbr0=0x%x); refusing\n",
               enable, s0_ttbr);
        return -1;
    }

    /* Allocate 2-table-level page tables (L1 root + L2 leaf table, 16 KiB each).
     * Under TCR=1 (ias=36):
     *   L1 index = (dva >> 25) & 0x7ff  -> 0 for 0x100_0000_4000..0x100_0040_3FFF
     *   L2 index = (dva >> 14) & 0x7ff  -> 1..256 (page 0 left unmapped as null guard)
     */
    u64 *l1 = memalign(MTP_DART_PAGE, MTP_DART_PAGE);
    u64 *l2 = memalign(MTP_DART_PAGE, MTP_DART_PAGE);
    if (!l1 || !l2) {
        printf("HV: T8152 SEP: cannot allocate dart-sep L1/L2 tables\n");
        return -1;
    }
    memset(l1, 0, MTP_DART_PAGE);
    memset(l2, 0, MTP_DART_PAGE);

    u32 pages = (u32)(arena_size / MTP_DART_PAGE); /* 256 pages = 4 MiB */
    u32 start_idx = (u32)((HV_MESA_DVA_BASE >> 14) & (MTP_DART_ENTRIES - 1)); /* 1 */
    for (u32 i = 0; i < pages; i++)
        l2[start_idx + i] = mtp_dart_leaf_pte(arena_pa + (u64)i * MTP_DART_PAGE);
    l1[0] = mtp_dart_table_pte((u64)l2);

    dc_cvac_range(l2, MTP_DART_PAGE);
    dc_cvac_range(l1, MTP_DART_PAGE);
    sysop("dsb sy");

    u32 ttbr0_val = (u32)((((u64)l1 >> 14) << 2) | 1U);
    write32(J804_SEP_DART_BASE + J804_SEP_DART_TTBR(0), ttbr0_val);
    write32(J804_SEP_DART_BASE + J804_SEP_DART_TCR(0), 1U);
    sysop("dsb sy");

    sep_gen3_tlbi_sid0(route & 3U);

    /* W1S bit 0 only: never touches SID 1 or SID 2. */
    write32(J804_SEP_DART_BASE + J804_SEP_DART_ENABLE, 1U);
    sysop("dsb sy");

    u32 s0_tcr_a = 0, s0_ttbr_a = 0, en_a = 0;
    u32 s1_tcr_a = 0, s1_ttbr_a = 0, s2_tcr_a = 0, s2_ttbr_a = 0;
    (void)safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TCR(0), &s0_tcr_a);
    (void)safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TTBR(0), &s0_ttbr_a);
    (void)safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_ENABLE, &en_a);
    (void)safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TCR(1), &s1_tcr_a);
    (void)safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TTBR(1), &s1_ttbr_a);
    (void)safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TCR(2), &s2_tcr_a);
    (void)safe_read32(J804_SEP_DART_BASE + J804_SEP_DART_TTBR(2), &s2_ttbr_a);

    h->sid0_tcr_after = s0_tcr_a;
    h->sid0_ttbr_after = s0_ttbr_a;
    h->dart_enable_after = en_a;
    h->sid1_tcr_after = s1_tcr_a;
    h->sid1_ttbr_after = s1_ttbr_a;
    h->sid2_tcr_after = s2_tcr_a;
    h->sid2_ttbr_after = s2_ttbr_a;

    if (s1_tcr_a != s1_tcr || s1_ttbr_a != s1_ttbr || s2_tcr_a != s2_tcr ||
        s2_ttbr_a != s2_ttbr || !(en_a & 1U) || s0_ttbr_a != ttbr0_val) {
        printf("HV: T8152 SEP: dart-sep post-check failed (en=0x%x s0_ttbr=0x%x)\n", en_a,
               s0_ttbr_a);
        return -1;
    }

    printf("HV: T8152 SEP: dart-sep SID 0 mapped 4 MiB arena PA 0x%lx -> IOVA 0x%llx "
           "(TTBR0=0x%x, route=%u, SID1/SID2 unchanged)\n",
           arena_pa, (unsigned long long)HV_MESA_DVA_BASE, ttbr0_val, route & 3U);
    return 0;
}

/* ---- HVC interface for APFS-validated xART .gl block I/O --------------------------------- */

bool hv_sep_j804_xart_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_J804_SEP_XART_CALL)
        return false;

    u64 op = regs[1];
    u64 arg0 = regs[2];
    u64 arg1 = regs[3];

    regs[0] = HV_WINDOWS_J804_SEP_XART_ACK;
    regs[1] = 1; /* default: error */
    regs[2] = 0;
    regs[3] = 0;

    if (!sep_prepared || !sep_arena_buf || !sep_xart_bounce)
        return true;

    switch (op) {
        case HV_SEP_XART_OP_INFO: {
            u64 flags = 0;
            if (xart_discovered)
                flags |= 1ULL;
            if (xart_write_ok)
                flags |= 2ULL;
            if (xart_writes_armed)
                flags |= 4ULL;
            if (sep_warm_shmem_sent)
                flags |= 8ULL;
            regs[1] = 0;
            regs[2] = xart_discovered ? APFS_GL_BLOCKS : 0;
            regs[3] = flags;
            return true;
        }
        case HV_SEP_XART_OP_READ_BLOCK: {
            if (!xart_discovered || arg0 >= APFS_GL_BLOCKS)
                return true;
            if ((arg1 & (APFS_BLOCK - 1)) || arg1 + APFS_BLOCK > HV_MESA_ARENA_SIZE)
                return true;
            if (!hv_ahci_nvme_xart_read(xart_gl_first_lba + arg0, sep_xart_bounce))
                return true;
            memcpy(sep_arena_buf + arg1, sep_xart_bounce, APFS_BLOCK);
            sysop("dsb sy");
            regs[1] = 0;
            return true;
        }
        case HV_SEP_XART_OP_WRITE_BLOCK: {
            if (!xart_discovered || !xart_write_ok || !xart_writes_armed ||
                arg0 >= APFS_GL_BLOCKS)
                return true;
            if ((arg1 & (APFS_BLOCK - 1)) || arg1 + APFS_BLOCK > HV_MESA_ARENA_SIZE)
                return true;
            memcpy(sep_xart_bounce, sep_arena_buf + arg1, APFS_BLOCK);
            if (!hv_ahci_nvme_xart_write(xart_gl_first_lba + arg0, sep_xart_bounce))
                return true;
            regs[1] = 0;
            return true;
        }
        case HV_SEP_XART_OP_ARM_WRITES: {
            if (arg0 != HV_SEP_XART_ARM_MAGIC || !xart_discovered || !xart_write_ok ||
                hv_ahci_nvme_read_only())
                return true;
            nvme_xart_set_writable(true);
            xart_writes_armed = true;
            printf("HV: T8152 SEP: xART .gl writes ARMED (APFS single-owner extent verified)\n");
            regs[1] = 0;
            return true;
        }
        default:
            return true;
    }
}

bool hv_sep_j804_ready(void)
{
    return sep_prepared;
}

static bool derive_windows_os_uuid(u8 out[16])
{
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0)
        return false;
    u32 len = 0;
    const u8 *raw = adt_getprop(adt, chosen, "apfs-preboot-uuid", &len);
    if (!raw || len < 16)
        return false;

    /* Check non-zero. */
    bool nz = false;
    for (u32 i = 0; i < 16; i++)
        if (raw[i])
            nz = true;
    if (!nz)
        return false;

    /* Deterministic domain-separated SHA-256 -> Windows-isolated SEP OS identity.
     * Distinct from both macOS and Linux (/chosen/apfs-preboot-uuid). Never printed. */
    static const char domain[] = "aurora-windows-j804-sep-os-id-v1";
    u8 msg[sizeof(domain) - 1 + 16];
    u8 digest[32];
    memcpy(msg, domain, sizeof(domain) - 1);
    memcpy(msg + sizeof(domain) - 1, raw, 16);
    aura_sha256(msg, sizeof(msg), digest);
    memcpy(out, digest, 16);
    /* RFC 4122 v5 version/variant bits so it is a well-formed non-zero UUID. */
    out[6] = (u8)((out[6] & 0x0fU) | 0x50U);
    out[8] = (u8)((out[8] & 0x3fU) | 0x80U);
    memset(msg, 0, sizeof(msg));
    memset(digest, 0, sizeof(digest));
    return true;
}

int hv_sep_j804_prepare(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID || !hv_t8152_policy_armed())
        return 0;
    if (sep_prepared)
        return 0;

    int chosen = adt_path_offset(adt, "/chosen");
    int mmap_node = adt_path_offset(adt, "/chosen/memory-map");
    int man_node = adt_path_offset(adt, "/chosen/boot-object-manifests");
    if (chosen < 0 || mmap_node < 0 || man_node < 0) {
        printf("HV: T8152 SEP: missing /chosen nodes; skipping Touch ID\n");
        return 0;
    }

    u64 dram_base = 0, dram_size = 0;
    if (ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size)) {
        printf("HV: T8152 SEP: missing DRAM bounds; skipping Touch ID\n");
        return 0;
    }

    u64 sepfw[2] = {0, 0};
    if (ADT_GETPROP_ARRAY(adt, mmap_node, "SEPFW", sepfw) != sizeof(sepfw) || !sepfw[0] ||
        !sepfw[1] || sepfw[0] < dram_base || sepfw[0] > dram_base + dram_size ||
        sepfw[1] > dram_base + dram_size - sepfw[0]) {
        printf("HV: T8152 SEP: invalid SEPFW carveout; skipping Touch ID\n");
        return 0;
    }

    /* Deny SEPFW carveout from Windows Stage-2. */
    (void)hv_t8152_gpu_deny(sepfw[0], ALIGN_UP(sepfw[0] + sepfw[1], SZ_16K),
                            "SEP firmware carveout");

    u64 lpol[2] = {0, 0}, ibot[2] = {0, 0};
    if (ADT_GETPROP_ARRAY(adt, man_node, "lpol", lpol) != sizeof(lpol) || !lpol[0] || !lpol[1] ||
        lpol[1] > 0x7000 || lpol[0] < dram_base || lpol[0] > dram_base + dram_size ||
        lpol[1] > dram_base + dram_size - lpol[0]) {
        printf("HV: T8152 SEP: missing/invalid lpol manifest; skipping Touch ID\n");
        return 0;
    }
    if (ADT_GETPROP_ARRAY(adt, man_node, "ibot", ibot) != sizeof(ibot) || !ibot[0] || !ibot[1] ||
        ibot[1] > 0x7000 || ibot[0] < dram_base || ibot[0] > dram_base + dram_size ||
        ibot[1] > dram_base + dram_size - ibot[0]) {
        printf("HV: T8152 SEP: missing/invalid ibot manifest; skipping Touch ID\n");
        return 0;
    }

    sep_handoff_buf = memalign(SZ_16K, HV_MESA_HANDOFF_SIZE);
    sep_arena_buf = memalign(SZ_16K, HV_MESA_ARENA_SIZE);
    sep_xart_bounce = memalign(SZ_16K, APFS_BLOCK);
    if (!sep_handoff_buf || !sep_arena_buf || !sep_xart_bounce) {
        printf("HV: T8152 SEP: allocation failed; skipping Touch ID\n");
        return 0;
    }
    memset(sep_handoff_buf, 0, HV_MESA_HANDOFF_SIZE);
    memset(sep_xart_bounce, 0, APFS_BLOCK);

    dc_civac_range(sep_arena_buf, HV_MESA_ARENA_SIZE);
    sysop("dsb sy");
    mmu_add_mapping((u64)sep_arena_buf, (u64)sep_arena_buf, HV_MESA_ARENA_SIZE, MAIR_IDX_NORMAL_NC,
                    PERM_RW);
    memset(sep_arena_buf, 0, HV_MESA_ARENA_SIZE);
    sysop("dsb sy");

    struct j804_mesa_handoff *h = (struct j804_mesa_handoff *)sep_handoff_buf;
    h->magic = J804_MESA_HANDOFF_MAGIC;
    h->version = J804_MESA_HANDOFF_VERSION;
    h->sepfw_pa = sepfw[0];
    h->sepfw_size = sepfw[1];
    h->arena_ipa = HV_MESA_ARENA_IPA;
    h->arena_dva = HV_MESA_DVA_BASE;
    h->arena_size = HV_MESA_ARENA_SIZE;
    h->spi_clk_hz = 24000000U;

    /* Encode 4-char lowercase board tag from ADT /target-type (e.g. "J815AP" -> "j815"). */
    {
        u32 tlen = 0;
        const char *tt = adt_getprop(adt, 0, "target-type", &tlen);
        if (tt && tlen >= 4) {
            u32 tag = 0;
            bool ok = true;
            for (u32 i = 0; i < 4; i++) {
                char c = tt[i];
                if (c >= 'A' && c <= 'Z')
                    c = (char)(c - 'A' + 'a');
                if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9'))) {
                    ok = false;
                    break;
                }
                tag |= ((u32)(u8)c) << (8U * i);
            }
            if (ok)
                h->board_tag = tag;
        }
    }

    /* Copy lpol and ibot manifests into the 64 KiB RO handoff region. */
    u32 off = 0x1000U;
    memcpy(sep_handoff_buf + off, (const void *)lpol[0], lpol[1]);
    h->lpol_offset = off;
    h->lpol_size = (u32)lpol[1];
    h->flags |= J804_MESA_FLAG_LPOL_VALID;

    off = (u32)ALIGN_UP(off + lpol[1], 16U);
    memcpy(sep_handoff_buf + off, (const void *)ibot[0], ibot[1]);
    h->ibot_offset = off;
    h->ibot_size = (u32)ibot[1];
    h->flags |= J804_MESA_FLAG_IBOT_VALID;

    if (derive_windows_os_uuid(h->win_os_uuid))
        h->flags |= J804_MESA_FLAG_OS_UUID_VALID;

    if (xart_discovered) {
        h->flags |= J804_MESA_FLAG_XART_FOUND;
        h->xart_gl_blocks = (u32)APFS_GL_BLOCKS;
        h->xart_gl_byte_off = xart_gl_byte_off;
        if (xart_write_ok)
            h->flags |= J804_MESA_FLAG_XART_WRITE_OK;
    }

    if (sep_map_dart_sid0((u64)sep_arena_buf, HV_MESA_ARENA_SIZE, h) < 0) {
        printf("HV: T8152 SEP: dart-sep SID 0 setup failed; Touch ID disabled this boot\n");
        return 0;
    }
    h->flags |= J804_MESA_FLAG_DART_MAPPED;

    dc_civac_range(sep_handoff_buf, HV_MESA_HANDOFF_SIZE);
    sysop("dsb sy");
    if (hv_t8152_allow(HV_MESA_HANDOFF_BASE, (u64)sep_handoff_buf, HV_MESA_HANDOFF_SIZE, true,
                       "Borealis SEP handoff (NTAS00B0)") < 0 ||
        hv_map_hw_ro(HV_MESA_HANDOFF_BASE, (u64)sep_handoff_buf, HV_MESA_HANDOFF_SIZE) < 0) {
        printf("HV: T8152 SEP: failed to map RO handoff into stage 2\n");
        return -1;
    }

    if (hv_t8152_allow(HV_MESA_ARENA_IPA, (u64)sep_arena_buf, HV_MESA_ARENA_SIZE, false,
                       "Borealis SEP DMA arena (NTAS00B0)") < 0 ||
        hv_map_hw(HV_MESA_ARENA_IPA, (u64)sep_arena_buf, HV_MESA_ARENA_SIZE) < 0) {
        printf("HV: T8152 SEP: failed to map 4 MiB arena into stage 2\n");
        return -1;
    }

    if (hv_map_hook(J804_SPI2_BASE, sep_spi2_hook, J804_SPI2_SIZE) < 0 ||
        hv_map_hook(HV_MESA_MBOX_ALIAS_BASE, sep_mbox_hook, HV_MESA_MBOX_ALIAS_SIZE) < 0 ||
        hv_map_hook(HV_MESA_GPIO_ALIAS_BASE, sep_gpio_hook, HV_MESA_GPIO_ALIAS_SIZE) < 0) {
        printf("HV: T8152 SEP: failed to register Stage-2 hooks\n");
        return -1;
    }

    sep_prepared = true;
    printf("HV: T8152 SEP: Touch ID (NTAS00B0) ready (lpol=%u B, ibot=%u B, xart=%d, write_ok=%d)\n",
           h->lpol_size, h->ibot_size, (int)xart_discovered, (int)xart_write_ok);
    return 0;
}
