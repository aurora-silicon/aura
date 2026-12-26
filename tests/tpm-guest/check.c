/* SPDX-License-Identifier: MIT */
#include <string.h>

#include "attest_dart_guard.h"
#include "attest_dma_guard.h"
#include "attest_engine.h"
#include "attest_monitor.h"
#include "attest_sep_gate.h"
#include "tpm_guest_backend.h"
#include "tpm_guest_log.h"
#include "tpm_guest_vel2.h"

/* Static BSS fixtures so EL2 stack stays small under QEMU virt. */
static struct attest_monitor q_mon;
static struct attest_dart_guard q_dart_guard;
static u8 q_bounce[ATTEST_PAGE_SIZE] ALIGNED(ATTEST_PAGE_SIZE);
static u8 q_shadow[4096] ALIGNED(64);
static u8 q_guest_ool[4096] ALIGNED(64);
static u8 q_assembled[ATTEST_BUNDLE_MAX];
static u64 q_sl1[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);
static u64 q_sl2_0[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);
static u64 q_sl2_1[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);
static u64 q_sl1_b[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);
static u64 q_sl2_b0[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);
static u64 q_sl2_b1[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);
static u64 q_scratch[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);
static u64 q_gl1[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);
static u64 q_gl2[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);
static u32 q_dart_regs[0x4000U / 4U];
static u64 q_uat_ttbat[DART_G_PTE_COUNT] ALIGNED(DART_G_PG_SIZE);

static u64 q_uat_read64(void *ctx, u32 off)
{
    (void)ctx;
    return q_uat_ttbat[off / 8U];
}

static void q_uat_write64(void *ctx, u32 off, u64 val)
{
    (void)ctx;
    q_uat_ttbat[off / 8U] = val;
}

static bool q_dart_pa_safe(void *ctx, u64 pa, u64 size)
{
    (void)ctx;
    if (size == 0 || pa > UINT64_MAX - size)
        return false;
    u64 end = pa + size;
    if (end > 0x800000000ULL && pa < 0x800400000ULL)
        return false;
    if (end > 0x8f0000000ULL && pa < 0x8f1000000ULL)
        return false;
    return pa >= 0x820000000ULL && end <= 0x8e0000000ULL;
}

static bool q_dart_read_page(void *ctx, u64 pa, u64 dst[DART_G_PTE_COUNT])
{
    (void)ctx;
    if (pa == 0x820000000ULL)
        memcpy(dst, q_gl1, DART_G_PG_SIZE);
    else if (pa == 0x820004000ULL)
        memcpy(dst, q_gl2, DART_G_PG_SIZE);
    else
        return false;
    return true;
}

static u32 q_dart_hw_read32(void *ctx, u32 off)
{
    (void)ctx;
    return q_dart_regs[off / 4U];
}

static void q_dart_hw_write32(void *ctx, u32 off, u32 val)
{
    (void)ctx;
    q_dart_regs[off / 4U] = val;
}

static struct {
    u64 ticks;
    bool prereqs;
    u32 pending_left;
    u32 close_count;
} q_be;

static u64 q_now(void *ctx)
{
    (void)ctx;
    return q_be.ticks;
}

static void q_get_state(void *ctx, struct attest_state_snapshot *out)
{
    (void)ctx;
    out->boot_epoch = 1;
    out->key_gen = 1;
    out->pcr_gen = 2;
    out->prereqs_met = q_be.prereqs;
}

static s64 q_begin(void *ctx, u64 tx_id, const u8 nonce[ATTEST_NONCE_LEN],
                   const struct attest_state_snapshot *snap)
{
    (void)ctx;
    (void)tx_id;
    (void)nonce;
    (void)snap;
    return ATTEST_ST_OK;
}

static s64 q_poll(void *ctx, u64 tx_id, u8 *bundle_out, u32 bundle_cap, u32 *bundle_len_out)
{
    (void)ctx;
    (void)tx_id;
    if (q_be.pending_left) {
        q_be.pending_left--;
        return ATTEST_ST_PENDING;
    }
    static u8 tpms[64], sig[64], dev[20000];
    for (u32 i = 0; i < sizeof(tpms); i++)
        tpms[i] = (u8)(0xa0U + i);
    for (u32 i = 0; i < sizeof(sig); i++)
        sig[i] = (u8)(0x50U + i);
    for (u32 i = 0; i < sizeof(dev); i++)
        dev[i] = (u8)((i * 19U + 7U) & 0xffU);
    if (attest_monitor_pack_bundle(tpms, sizeof(tpms), sig, sizeof(sig), dev, sizeof(dev),
                                   bundle_out, bundle_cap, bundle_len_out))
        return ATTEST_ST_INTERNAL;
    return ATTEST_ST_OK;
}

static void q_close(void *ctx, u64 tx_id)
{
    (void)ctx;
    (void)tx_id;
    q_be.close_count++;
}

static const struct attest_monitor_ops q_ops = {
    .now_ticks = q_now,
    .get_state = q_get_state,
    .begin_collect = q_begin,
    .poll_collect = q_poll,
    .close_tx = q_close,
};

static bool q_read_guest(void *ctx, u64 iova, u8 *dst, size_t len)
{
    (void)ctx;
    if (iova != 0x20000000ULL || len > sizeof(q_guest_ool))
        return false;
    memcpy(dst, q_guest_ool, len);
    return true;
}

static void q_wr_le16(u8 *p, u16 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
}

static void q_wr_le32(u8 *p, u32 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
    p[2] = (u8)((v >> 16) & 0xffU);
    p[3] = (u8)((v >> 24) & 0xffU);
}

static int check_attest_in_el2(void)
{
    /* 1. Public aurora-platform#89 vector.json check at real EL2. */
    static const u8 spki[ATTEST_AK_SPKI_LEN] = {
        0x30, 0x59, 0x30, 0x13, 0x06, 0x07, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x02, 0x01,
        0x06, 0x08, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x03, 0x01, 0x07, 0x03, 0x42, 0x00,
        0x04, 0x6b, 0x17, 0xd1, 0xf2, 0xe1, 0x2c, 0x42, 0x47, 0xf8, 0xbc, 0xe6, 0xe5,
        0x63, 0xa4, 0x40, 0xf2, 0x77, 0x03, 0x7d, 0x81, 0x2d, 0xeb, 0x33, 0xa0, 0xf4,
        0xa1, 0x39, 0x45, 0xd8, 0x98, 0xc2, 0x96, 0x4f, 0xe3, 0x42, 0xe2, 0xfe, 0x1a,
        0x7f, 0x9b, 0x8e, 0xe7, 0xeb, 0x4a, 0x7c, 0x0f, 0x9e, 0x16, 0x2b, 0xce, 0x33,
        0x57, 0x6b, 0x31, 0x5e, 0xce, 0xcb, 0xb6, 0x40, 0x68, 0x37, 0xbf, 0x51, 0xf5,
    };
    static const u8 want_d[32] = {
        0x4a, 0x3b, 0x83, 0x27, 0x2c, 0x96, 0x5a, 0x45, 0x3d, 0x6e, 0xad,
        0x56, 0xaa, 0xc7, 0x29, 0x7b, 0xa6, 0xb2, 0xb1, 0x24, 0xc1, 0x88,
        0xbe, 0x32, 0x6d, 0xaf, 0xa7, 0x6a, 0x01, 0x68, 0xb0, 0xef,
    };
    static const u8 pcr_idx[ATTEST_PCR_COUNT] = {0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 14};
    u8 nonce[32], pcrs[ATTEST_PCR_COUNT][32], got_d[32];
    for (u32 i = 0; i < 32; i++)
        nonce[i] = (u8)i;
    for (u32 i = 0; i < ATTEST_PCR_COUNT; i++)
        memset(pcrs[i], pcr_idx[i], 32);
    if (attest_compute_binding_d(nonce, spki, pcrs, NULL, NULL, got_d) || memcmp(got_d, want_d, 32))
        return 10;

    /* 2. SMCCC64 v1 INFO -> fail-closed PREREQ -> BEGIN/PENDING/2-chunk READ/CLOSE. */
    u64 ipa = (u64)q_bounce;
    q_be.ticks = 100;
    q_be.prereqs = false;
    q_be.pending_left = 1;
    q_be.close_count = 0;
    if (attest_monitor_init(&q_mon, ipa, q_bounce, 24000000ULL, 10, &q_ops, NULL))
        return 11;

    u64 regs[8] = {ATTEST_SMC_INFO, 0, 0, 0, 0, 0, 0, 0};
    if (!attest_monitor_call(&q_mon, regs) || (s64)regs[0] != ATTEST_ST_OK || regs[1] != 1 ||
        regs[2] != ATTEST_PAGE_SIZE || regs[3] != ATTEST_BUNDLE_MAX)
        return 12;

    memset(q_bounce, 0, ATTEST_PAGE_SIZE);
    q_wr_le32(q_bounce + 0, ATTEST_MAGIC);
    q_wr_le16(q_bounce + 4, ATTEST_ABI_VERSION);
    q_wr_le16(q_bounce + 6, ATTEST_HDR_LEN);
    memcpy(q_bounce + 32, nonce, 32);

    /* Fail-closed when prereqs_met == false. */
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    if (!attest_monitor_call(&q_mon, regs) || (s64)regs[0] != ATTEST_ST_PREREQ)
        return 13;

    /* Enable synthetic prerequisites for transport check. */
    q_be.prereqs = true;
    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_BEGIN;
    regs[1] = ipa;
    if (!attest_monitor_call(&q_mon, regs) || (s64)regs[0] != ATTEST_ST_OK || regs[1] == 0)
        return 14;
    u64 tx = regs[1];

    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_READ;
    regs[1] = ipa;
    regs[2] = tx;
    regs[3] = 0;
    if (!attest_monitor_call(&q_mon, regs) || (s64)regs[0] != ATTEST_ST_PENDING)
        return 15;

    u32 off = 0, total = 0;
    do {
        memset(regs, 0, sizeof(regs));
        regs[0] = ATTEST_SMC_READ;
        regs[1] = ipa;
        regs[2] = tx;
        regs[3] = off;
        if (!attest_monitor_call(&q_mon, regs) || (s64)regs[0] != ATTEST_ST_OK)
            return 16;
        total = (u32)regs[1];
        u32 chunk = (u32)regs[2];
        if (!chunk || off + chunk > ATTEST_BUNDLE_MAX)
            return 17;
        memcpy(q_assembled + off, q_bounce + ATTEST_HDR_LEN, chunk);
        off += chunk;
    } while (off < total);

    if (attest_monitor_validate_bundle(q_assembled, total))
        return 18;

    memset(regs, 0, sizeof(regs));
    regs[0] = ATTEST_SMC_CLOSE;
    regs[1] = tx;
    if (!attest_monitor_call(&q_mon, regs) || (s64)regs[0] != ATTEST_ST_OK || q_be.close_count != 1)
        return 19;

    /* 3. SEP mediation gate: block guest oska(DAK=9) and protect EL2 ranges. */
    struct attest_sep_gate gate;
    attest_sep_gate_init(&gate, 0x800000000ULL, 0x400000ULL, 0x7f000000ULL, q_shadow,
                         sizeof(q_shadow), q_read_guest, NULL);
    if (attest_sep_gate_add_priv_range(&gate, 0x8f0000000ULL, 0x1000000ULL))
        return 20;
    if (attest_sep_gate_dart_pa_allowed(&gate, 0x800004000ULL, 0x4000ULL) ||
        attest_sep_gate_dart_pa_allowed(&gate, 0x8f0100000ULL, 0x4000ULL) ||
        !attest_sep_gate_dart_pa_allowed(&gate, 0x820000000ULL, 0x4000ULL))
        return 21;

    u64 ctl_addr = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_IN_ADDR << 16) |
                   ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | ((0x20000000ULL >> 12) << 32);
    u64 ctl_size = (u64)ATTEST_SEP_EP_CONTROL | ((u64)ATTEST_SEP_CTL_IN_SIZE << 16) |
                   ((u64)ATTEST_SEP_EP_SKS_DEFAULT << 24) | (4096ULL << 32);
    if (attest_sep_gate_mbox_send(&gate, &ctl_addr) != ATTEST_SEP_ALLOW ||
        (ctl_addr >> 32) != (0x7f000000ULL >> 12) ||
        attest_sep_gate_mbox_send(&gate, &ctl_size) != ATTEST_SEP_ALLOW)
        return 22;

    /* Canonical DER: SET { SEQ("o", "oska"), SEQ("skg", 2), SEQ("skt", 9) }. */
    static const u8 dak_der[] = {
        0x31, 0x1f, 0x30, 0x09, 0x0c, 0x01, 'o', 0x0c, 0x04, 'o',  's',
        'k',  'a',  0x30, 0x08, 0x0c, 0x03, 's', 'k',  'g',  0x02, 0x01,
        0x02, 0x30, 0x08, 0x0c, 0x03, 's',  'k', 't',  0x02, 0x01, 0x09,
    };
    memset(q_guest_ool, 0, sizeof(q_guest_ool));
    q_wr_le32(q_guest_ool + 0, ATTEST_SKS_IMAGE_HEADER_SIZE);
    q_wr_le32(q_guest_ool + ATTEST_SKS_IMAGE_OFF_VERSION, 1);
    q_wr_le32(q_guest_ool + ATTEST_SKS_IMAGE_HEADER_WIRE + 20, sizeof(dak_der));
    memcpy(q_guest_ool + ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN, dak_der,
           sizeof(dak_der));
    u32 pad = ((u32)0 - (u32)sizeof(dak_der)) & 3U;
    u16 ilen =
        (u16)(ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN + sizeof(dak_der) + pad);
    u64 sks_msg = (u64)ATTEST_SEP_EP_SKS_DEFAULT | ((u64)ATTEST_SKS_OP_PERFORM_OP << 8) |
                  ((u64)1 << 16) | ((u64)ilen << 48);
    if (attest_sep_gate_mbox_send(&gate, &sks_msg) != ATTEST_SEP_DENY_DAK_ATTEST)
        return 23;

    /* Change skt from DAK (9) to UIK (2) -> ALLOWED. */
    q_guest_ool[ATTEST_SKS_IMAGE_HEADER_WIRE + ATTEST_SKS_PERFORM_FIXED_LEN + sizeof(dak_der) - 1] =
        ATTEST_SEP_SYSKEY_UIK;
    if (attest_sep_gate_mbox_send(&gate, &sks_msg) != ATTEST_SEP_ALLOW)
        return 24;

    /* 4. T8110 dart-sep shadow guard: strip EL2 AK PTE, pin shadow_iova, block bypass/remap. */
    static const struct dart_guard_ops q_dops = {
        .pa_safe = q_dart_pa_safe,
        .read_page = q_dart_read_page,
        .hw_read32 = q_dart_hw_read32,
        .hw_write32 = q_dart_hw_write32,
        .clean_pt = NULL,
    };
    u64 *sl2_vas_a[2] = {q_sl2_0, q_sl2_1};
    u64 sl2_pas_a[2] = {0x8f0020000ULL, 0x8f0024000ULL};
    u64 *sl2_vas_b[2] = {q_sl2_b0, q_sl2_b1};
    u64 sl2_pas_b[2] = {0x8f0030000ULL, 0x8f0034000ULL};
    struct attest_dart_shadow_cfg banks[2] = {
        {q_sl1, 0x8f0010000ULL, sl2_vas_a, sl2_pas_a, 2},
        {q_sl1_b, 0x8f0014000ULL, sl2_vas_b, sl2_pas_b, 2},
    };
    if (attest_dart_guard_init(&q_dart_guard, true, 0, banks, DART_G_SHADOW_IOVA, 0x8f0040000ULL,
                               q_scratch, q_sl2_1, &q_dops, NULL) != 0)
        return 25;

    u64 dv = DART_G_TCR_BYPASS_DART;
    if (!attest_dart_guard_mmio(&q_dart_guard, DART_G_TCR_BASE, &dv, true, 2) ||
        q_dart_regs[DART_G_TCR_BASE / 4U] != 0 || q_dart_guard.blocked_bypass != 1)
        return 26;

    q_gl1[0] = (((0x820004000ULL >> 14) & 0x3fffffffULL) << 10) | DART_G_PTE_VALID;
    q_gl2[0] = (((0x820100000ULL >> 14) & 0x3fffffffULL) << 10) | DART_G_PTE_LEAF_FLAGS;
    q_gl2[1] = (((0x800004000ULL >> 14) & 0x3fffffffULL) << 10) | DART_G_PTE_LEAF_FLAGS;
    dv = (u32)(((0x820000000ULL >> 14) & 0x0fffffffULL) << 2) | DART_G_TTBR_VALID;
    if (!attest_dart_guard_mmio(&q_dart_guard, DART_G_TTBR_BASE, &dv, true, 2))
        return 27;
    if (q_dart_regs[DART_G_TTBR_BASE / 4U] != q_dart_guard.shadow_ttbr_val ||
        attest_dart_guard_translate(&q_dart_guard, 0x00000000ULL) != 0x820100000ULL ||
        attest_dart_guard_translate(&q_dart_guard, 0x00004000ULL) != 0 ||
        attest_dart_guard_translate(&q_dart_guard, DART_G_SHADOW_IOVA) != 0)
        return 28;

    /* 5. SARTv3 guard (NVMe) + GPU UAT guard + EL2 oska(9,2) canonical builder in EL2. */
    memset(q_dart_regs, 0, sizeof(q_dart_regs));
    struct attest_sart_guard q_sart;
    if (attest_sart_guard_init(&q_sart, 3, &q_dops, NULL) != 0)
        return 29;
    dv = 0x800004000ULL >> 12; /* EL2 AK_priv PA */
    attest_sart_guard_mmio(&q_sart, 0x40U, &dv, true, 2);
    dv = 0x4000U >> 12;
    attest_sart_guard_mmio(&q_sart, 0x80U, &dv, true, 2);
    dv = 0xffU;
    attest_sart_guard_mmio(&q_sart, 0x00U, &dv, true, 2);
    if (q_dart_regs[0] != 0 || q_sart.blocked_unsafe != 1)
        return 30;

    static const struct uat_guard_ops q_uops = {
        .pa_safe = q_dart_pa_safe,
        .read_page = q_dart_read_page,
        .hw_read64 = q_uat_read64,
        .hw_write64 = q_uat_write64,
    };
    struct attest_uat_guard q_uat;
    if (attest_uat_guard_init(&q_uat, ATTEST_UAT_TTBAT, DART_G_PG_SIZE, q_sl1, q_sl2_0, q_sl2_1,
                              &q_uops, NULL) != 0)
        return 31;
    q_gl1[0] = 0x820004000ULL | UAT_G_DESC_TABLE | UAT_G_DESC_VALID;
    q_gl2[0] = 0x800004000ULL | UAT_G_DESC_VALID; /* unsafe L2 block hitting EL2 */
    dv = 0x820000000ULL | UAT_G_DESC_VALID;
    attest_uat_guard_mmio(&q_uat, 0, &dv, true, 3);
    if (q_uat_ttbat[0] != 0 || q_uat.blocked_unsafe != 1)
        return 32;

    /* G15/G16/G17 shared-L2 guard blocks L3 table pointing into EL2; multi-page L1 root blocks
     * writes to firmware subtable pages (off >= 16 KiB). */
    struct attest_uat_guard q_uat_l2;
    if (attest_uat_guard_init(&q_uat_l2, ATTEST_UAT_L2_TABLE, DART_G_PG_SIZE, q_sl1, q_sl2_0,
                              q_sl2_1, &q_uops, NULL) != 0)
        return 34;
    dv = 0x800004000ULL | UAT_G_DESC_VALID;
    attest_uat_guard_mmio(&q_uat_l2, 0, &dv, true, 3);
    if (q_uat_ttbat[0] != 0 || q_uat_l2.blocked_unsafe != 1)
        return 35;

    static const u8 el2_rk[6] = {0x30, 0x04, 0x05, 0x00, 0x05, 0x00};
    size_t ool_len = 0;
    if (attest_engine_build_oska_dak_ool(0x1001U, el2_rk, sizeof(el2_rk), got_d, q_shadow,
                                         sizeof(q_shadow), &ool_len) != 0 ||
        attest_sep_gate_inspect_sks_ool(q_shadow, ool_len, &gate.policy) !=
            ATTEST_SEP_DENY_DAK_ATTEST)
        return 33;

    return 0;
}

/* Test the actual guest objects without the Apple SoC startup path. */
int check_guest(u64 current_el)
{
    static const u8 startup[] = {0x80, 1, 0, 0, 0, 12, 0, 0, 1, 0x44, 0, 0};
    static const u8 failure[] = {0x80, 1, 0, 0, 0, 10, 0, 0, 1, 1};
    static const u8 digest[32] = {0x42};
    struct tpmg_log log;
    u8 buffer[256], locality = 0xff;

    if (current_el != 8)
        return 1;
    if (tpmg_vel2_tcr(0x200803519ULL, true, 1) != 0x100803519ULL)
        return 2;
    if (tpmg_log_init(&log, buffer, sizeof(buffer)) || log.pos != 65 ||
        memcmp(buffer + 32, "Spec ID Event03", 16))
        return 3;
    if (tpmg_log_event(&log, 1, TPMG_EV_PLATFORM_CONFIG_FLAGS, digest, "dt", 2) || log.pos != 117 ||
        memcmp(buffer + 65 + 14, digest, sizeof(digest)))
        return 4;
    if (tpmg_backend_init(digest, &locality) || locality != 0)
        return 5;

    tpmg_backend_tis_write(0, 1, 2); /* request locality 0 */
    if (!(tpmg_backend_tis_read(0, 1) & 0x20))
        return 6;
    tpmg_backend_tis_write(0x18, 1, 0x40); /* commandReady */
    for (unsigned i = 0; i < sizeof(startup); i++)
        tpmg_backend_tis_write(0x24, 1, startup[i]);
    tpmg_backend_tis_write(0x18, 1, 0x20); /* tpmGo */
    for (unsigned i = 0; i < sizeof(failure); i++) {
        if (!(tpmg_backend_tis_read(0x18, 1) & 0x10) ||
            tpmg_backend_tis_read(0x24, 1) != failure[i])
            return 7;
    }
    if (tpmg_backend_tis_read(0x18, 1) & 0x10)
        return 8;

    int rc = check_attest_in_el2();
    if (rc)
        return rc;

    /* Require a success marker as well as a clean emulator exit. */
    const char *message = "EL2 guest checks passed\n";
    while (*message)
        *(volatile u32 *)0x09000000 = *message++; /* virt PL011 */
    return 0;
}
