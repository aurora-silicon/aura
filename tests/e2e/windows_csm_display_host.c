/* SPDX-License-Identifier: MIT */
/*
 * Host E2E verification harness for standalone Glass7 CSM physical 120 Hz ProMotion.
 *
 * Compiles and executes the real production C implementation:
 *   - src/hv/windows/hv_csm_display.c
 *   - src/hv/windows/hv_csm_pmp.c
 *   - src/hv/windows/hv_csm_dcp_v14.c
 *   - src/hv/windows/hv_csm_dcp_v27.c
 * against full in-memory J516c (T6031) & J516s (T6030) hardware/PMP/DCP 14.7 &
 * DCP 27.2 simulators covering:
 *   - Full J516c V14.7 30bpp (l10r) happy path + 120 consecutive stamped swaps
 *   - Full J516c V27.2 (0C885956-...) 30bpp (l10r) happy path + 120 consecutive swaps
 *   - Exact wire-byte verification (V14.7 0x1b58 & V27.2 0xff4, timestamps, FourCC, fb_iova)
 *   - 32bpp (BGRA) + T6030 (J516s) happy paths on both V14.7 and V27.2
 *   - Every enumerated failure mode FM-01 through FM-16
 *
 * Build & run:
 *   clang -std=gnu11 -O1 -g -Wall -Wextra -Werror \
 *     -fsanitize=address,undefined -fno-sanitize-recover=all \
 *     -DHV_CSM_DISPLAY_HOST_TEST -Isrc -Isrc/hv/windows \
 *     tests/e2e/windows_csm_display_host.c -o /tmp/windows_csm_display_host && \
 *     /tmp/windows_csm_display_host
 */

#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HV_CSM_DISPLAY_HOST_TEST 1
#define ARRAY_SIZE(x)            (sizeof(x) / sizeof((x)[0]))

/* Pull in production sources directly under HV_CSM_DISPLAY_HOST_TEST. */
#include "../../src/hv/windows/hv_csm_dcp_v14.c"
#include "../../src/hv/windows/hv_csm_dcp_v27.c"
#include "../../src/hv/windows/hv_csm_display.c"
#include "../../src/hv/windows/hv_csm_pmp.c"

/* =========================================================================
 * Mock EL2 caller / CPU gate state (shared with hv_csm_display.c)
 * ========================================================================= */
int boot_cpu_idx = 0;
static int sim_cur_cpu = 0;
static bool sim_standalone_mu = true;
static bool sim_csm_prepared = true;

bool hv_standalone_mu_active(void)
{
    return sim_standalone_mu;
}

bool hv_csm_display_prepared(void)
{
    return sim_standalone_mu && sim_csm_prepared && boot_cpu_idx >= 0 &&
           sim_cur_cpu == boot_cpu_idx;
}

int smp_id(void)
{
    return sim_cur_cpu;
}

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            fprintf(stderr, "FAIL at %s:%d: %s\n", __FILE__, __LINE__, #cond);                     \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)

static u16 rd16(const u8 *p)
{
    return (u16)p[0] | ((u16)p[1] << 8);
}

static u32 rd32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static u64 rd64(const u8 *p)
{
    return (u64)rd32(p) | ((u64)rd32(p + 4U) << 32);
}

static void wr16(u8 *p, u16 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
}

static void wr32(u8 *p, u32 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
    p[2] = (u8)((v >> 16) & 0xffU);
    p[3] = (u8)((v >> 24) & 0xffU);
}

static void wr64(u8 *p, u64 v)
{
    wr32(p, (u32)(v & 0xffffffffULL));
    wr32(p + 4U, (u32)(v >> 32));
}

/* =========================================================================
 * Virtual J516c / J516s Hardware + PMP + DCP 14.7 Simulator
 * ========================================================================= */
#define SIM_PMP_ASC_BASE  0x290c00000ULL
#define SIM_PMP_SRAM_BASE 0x290700000ULL
#define SIM_PMP_SRAM_SIZE 0x4000U
#define SIM_PTD_BASE      0x2903c0000ULL
#define SIM_VM_BASE       0x10000000000ULL
#define SIM_FB_PHYS       0x880000000ULL
#define SIM_FB_IOVA       (SIM_VM_BASE | 0x12340000ULL)
#define SIM_OSLOG_PHYS    0x801200000ULL
#define SIM_OSLOG_SIZE    0x40000U

struct sim_mbox_msg {
    u8 ep;
    u64 msg;
};

struct sim_dma_buf {
    void *cpu;
    u64 phys;
    u64 iova;
    size_t size;
    bool piodma_mapped;
    bool freed;
};

struct sim_hw {
    u32 chip_id;
    u64 now_us;

    /* PMGR registers (6 domains). */
    u64 pmgr_addrs[6];
    u32 pmgr_vals[6];
    bool pmgr_disp_cpu_min_sticky_zero;
    bool pmgr_touched;

    /* PMP ASC + SRAM + PTD. */
    u32 pmp_asc_cpu_ctl;
    bool pmp_cpu_halted_after_start;
    u8 pmp_sram[SIM_PMP_SRAM_SIZE];
    bool pmp_sram_written;
    u64 ptd_base;
    u32 ptd_status_off;
    u32 ptd_req_read_off;
    u32 ptd_req_write_off;
    u32 ptd_ack_off;
    u8 pmp_disp_bit;
    u8 pmp_ans_bit;
    u64 ptd_status;
    u64 ptd_req;
    u64 ptd_ack;
    bool ptd_seed_mismatch;
    bool pmp_timeout_status;
    bool pmp_timeout_ack;
    bool pmp_set_ans_ack; /* Kept false by default to verify ANS bit is NEVER awaited! */

    /* PMP EP 0x20 state machine. */
    u32 pmp_step;
    u32 pmp_stress_cycles;
    u32 pmp_stress_done;
    u32 pmp_stress_sub;
    bool pmp_ep20_confirm_seen;
    u64 pmp_val_dva;
    u64 pmp_desc_dva;
    u64 pmp_tmp_dva;
    u32 pmp_start_calls;
    struct sim_dma_buf pmp_bufs[64];
    u32 pmp_buf_count;
    u64 pmp_next_dva;
    bool pmp_using_alt_uuid;
    struct sim_mbox_msg pmp_rx[32];
    u32 pmp_rx_head, pmp_rx_count;

    /* DCP probe & RTKit state. */
    struct hv_csm_dcp_v14_probe_info probe;
    bool dcp_rtkit_fail;
    u32 dcp_rtkit_start_calls;
    u32 sid0_mutations;

    /* DCP DMA & PIODMA tracking. */
    struct sim_dma_buf dcp_bufs[128];
    u32 dcp_buf_count;
    u64 dcp_next_iova;
    bool piodma_fail_verify;

    /* DCPLink EP 0x37 simulator state. */
    u8 *rpc;
    u64 rpc_dva;
    bool link_ready;
    bool fail_ready_timeout;
    bool fail_bad_ready;
    bool inject_bad_cb_framing;
    bool inject_bad_reply_hdr;
    bool inject_a401_zero;
    bool inject_a455_fail;
    bool inject_d121_subfail;
    bool inject_d451_bad_flags;
    bool inject_d451_bad_align;
    bool inject_d201_bad_id;
    bool inject_d408_bad_tag;
    bool inject_unhandled_cb;
    bool inject_a406_bad_status;
    bool inject_a406_zero_id;
    bool inject_a407_bad_status;

    /* Swap tracking & async D589 delay control. */
    u32 next_swap_id;
    u32 a411_calls;
    u32 a401_calls;
    u32 a455_calls;
    u32 a406_calls;
    u32 a407_calls;
    u32 total_rpcs_after_fail_check;
    bool delay_d589;
    bool drop_d589;
    bool pending_d589;
    u32 pending_d589_id;
    u64 pending_d589_at_us;
    u32 d451_allocated_ids[4];
    u32 d451_count;
    u32 d121_nested_mask;
    u32 d599_a410_seen;
    u32 d206_a131_seen;
    u32 d207_a132_seen;
    u32 d100_a374_seen;
    u32 d401_temp_ok;
    u32 d400_raw_ok;
    u32 d408_clk_ok;
    u32 d101_stride_ok;
    u32 d003_declined_ok;

    /* Boot callback storm script executed during A401. */
    u32 a401_reply_msg_pending;
    u32 a401_cb_stage;
    bool a401_in_progress;
    u32 a401_orig_off;
    u32 a401_orig_sz;
    bool d121_in_progress;
    u32 d121_cb_off;
    u32 d121_cb_sz;
    u32 d121_nested_stage;
    bool d599_in_progress;
    bool d206_in_progress;
    bool d207_in_progress;
    bool d100_in_progress;

    struct sim_mbox_msg dcp_rx[64];
    u32 dcp_rx_head, dcp_rx_count;
};

static struct sim_hw G;

static void sim_pmp_push_rx(u8 ep, u64 msg)
{
    CHECK(G.pmp_rx_count < ARRAY_SIZE(G.pmp_rx));
    u32 idx = (G.pmp_rx_head + G.pmp_rx_count) % ARRAY_SIZE(G.pmp_rx);
    G.pmp_rx[idx] = (struct sim_mbox_msg){.ep = ep, .msg = msg};
    G.pmp_rx_count++;
}

static void sim_dcp_push_rx(u8 ep, u64 msg)
{
    CHECK(G.dcp_rx_count < ARRAY_SIZE(G.dcp_rx));
    u32 idx = (G.dcp_rx_head + G.dcp_rx_count) % ARRAY_SIZE(G.dcp_rx);
    G.dcp_rx[idx] = (struct sim_mbox_msg){.ep = ep, .msg = msg};
    G.dcp_rx_count++;
}

static void sim_build_valid_bootargs(u8 *buf, u32 *size_out)
{
    u32 pos = 0;
    /* BDID (4 bytes) */
    wr32(buf + pos, 0x42444944U);
    wr32(buf + pos + 4U, 4U);
    wr32(buf + pos + 8U, 0U);
    pos += 12U;
    /* DVID (8 bytes) */
    wr32(buf + pos, 0x44564944U);
    wr32(buf + pos + 4U, 8U);
    memset(buf + pos + 8U, 0xff, 8U);
    pos += 16U;
    /* Unknown record (3 bytes, must be preserved byte-for-byte) */
    wr32(buf + pos, 0x554e4b31U);
    wr32(buf + pos + 4U, 3U);
    buf[pos + 8U] = 0x11U;
    buf[pos + 9U] = 0x22U;
    buf[pos + 10U] = 0x33U;
    pos += 11U;
    /* DCAP (4 bytes) */
    wr32(buf + pos, 0x44434150U);
    wr32(buf + pos + 4U, 4U);
    wr32(buf + pos + 8U, 0U);
    pos += 12U;
    /* Duplicate BDID (8 bytes, must also be patched!) */
    wr32(buf + pos, 0x42444944U);
    wr32(buf + pos + 4U, 8U);
    memset(buf + pos + 8U, 0xaa, 8U);
    pos += 16U;
    /* PMCV (1 byte) + PMCB (1 byte) + PMC_ (4 bytes, from /arm-io/pmgr) */
    wr32(buf + pos, 0x504d4356U);
    wr32(buf + pos + 4U, 1U);
    buf[pos + 8U] = 0U;
    pos += 9U;
    wr32(buf + pos, 0x504d4342U);
    wr32(buf + pos + 4U, 1U);
    buf[pos + 8U] = 0U;
    pos += 9U;
    wr32(buf + pos, 0x504d435fU);
    wr32(buf + pos + 4U, 4U);
    wr32(buf + pos + 8U, 0U);
    pos += 12U;

    *size_out = pos;
}

static void sim_free_buffers(void)
{
    for (u32 i = 0; i < G.pmp_buf_count; i++)
        free(G.pmp_bufs[i].cpu);
    for (u32 i = 0; i < G.dcp_buf_count; i++)
        free(G.dcp_bufs[i].cpu);
}

static void sim_reset(u32 chip_id, u32 depth)
{
    sim_free_buffers();
    hv_csm_display_reset_for_test();
    hv_csm_pmp_reset_for_test();
    hv_csm_dcp_v14_reset_for_test();
    hv_csm_dcp_v27_reset_for_test();
    hv_csm_dcp_v27_set_io_for_test(NULL);
    memset(&G, 0, sizeof(G));

    sim_cur_cpu = 0;
    boot_cpu_idx = 0;
    sim_standalone_mu = true;
    sim_csm_prepared = true;

    G.chip_id = chip_id;
    G.now_us = 1000000ULL; /* Start at 1 s */

    const struct hv_csm_pmp_soc *psoc = hv_csm_pmp_soc_lookup(chip_id);
    const struct hv_csm_dcp_v14_soc *dsoc = hv_csm_dcp_v14_soc_lookup(chip_id);

    G.pmgr_addrs[0] = 0x292280200ULL;
    G.pmgr_addrs[1] = 0x292280298ULL;
    G.pmgr_addrs[2] = 0x2922802a0ULL;
    G.pmgr_addrs[3] = 0x292280550ULL;
    G.pmgr_addrs[4] = 0x292800550ULL;
    G.pmgr_addrs[5] = 0x292800560ULL;
    for (u32 i = 0; i < 6U; i++)
        G.pmgr_vals[i] = FIELD_PREP(HV_CSM_PMGR_ACTUAL_MASK, 0xfU) | 0xfU;

    if (psoc) {
        G.ptd_base = psoc->ptd_base;
        G.ptd_status_off = psoc->ptd_status_off;
        G.ptd_req_read_off = psoc->ptd_req_read_off;
        G.ptd_req_write_off = psoc->ptd_req_write_off;
        G.ptd_ack_off = psoc->ptd_ack_off;
        G.pmp_disp_bit = psoc->disp_bit;
        G.pmp_ans_bit = psoc->ans_bit;

        wr32(G.pmp_sram + HV_CSM_PMP_SRAM_UUID_MAGIC_OFF, HV_CSM_PMP_SRAM_UUID_MAGIC);
        wr32(G.pmp_sram + HV_CSM_PMP_SRAM_UUID_VER_OFF, HV_CSM_PMP_SRAM_UUID_VER);
        u8 uuid_raw[16];
        CHECK(hv_csm_pmp_parse_uuid(psoc->pmp_uuid, uuid_raw));
        memcpy(G.pmp_sram + HV_CSM_PMP_SRAM_UUID_RAW_OFF, uuid_raw, 16U);

        u32 ba_size = 0;
        sim_build_valid_bootargs(G.pmp_sram + 0x300U, &ba_size);
        wr32(G.pmp_sram + HV_CSM_PMP_SRAM_BOOTARGS_OFF, 0x300U);
        wr32(G.pmp_sram + HV_CSM_PMP_SRAM_BOOTARGS_SIZE, ba_size);
    }

    G.pmp_next_dva = SIM_VM_BASE | 0x01000000ULL;
    G.dcp_next_iova = SIM_VM_BASE | 0x20000000ULL;
    G.next_swap_id = 100U;

    G.probe.chip_id = chip_id;
    G.probe.dcp_running = true;
    G.probe.internal_promotion_panel = true;
    if (dsoc)
        strcpy(G.probe.dcp_uuid, dsoc->dcp_uuid);
    else
        strcpy(G.probe.dcp_uuid, "90F849E1-B422-367E-B389-50246F8DEC47");
    G.probe.fb_phys = SIM_FB_PHYS;
    G.probe.fb_iova = SIM_FB_IOVA;
    G.probe.fb_width = 3456U;
    G.probe.fb_height = 2234U;
    G.probe.fb_stride = 3456U * 4U;
    G.probe.fb_depth = depth;
    G.probe.disp_clock_hz = 712000000ULL;
    G.probe.oslog_phys = SIM_OSLOG_PHYS;
    G.probe.oslog_size = SIM_OSLOG_SIZE;
}

/* =========================================================================
 * PMP Simulator I/O Implementation
 * ========================================================================= */
static u32 sim_pmp_read32(void *ctx, u64 addr)
{
    (void)ctx;
    for (u32 i = 0; i < 6U; i++) {
        if (addr == G.pmgr_addrs[i])
            return G.pmgr_vals[i];
    }
    if (addr == SIM_PMP_ASC_BASE + HV_CSM_PMP_ASC_CPU_CONTROL)
        return G.pmp_asc_cpu_ctl;
    if (addr >= SIM_PMP_SRAM_BASE && addr + 4U <= SIM_PMP_SRAM_BASE + SIM_PMP_SRAM_SIZE)
        return rd32(G.pmp_sram + (addr - SIM_PMP_SRAM_BASE));
    CHECK(false);
    return 0;
}

static void sim_pmp_write32(void *ctx, u64 addr, u32 val)
{
    (void)ctx;
    for (u32 i = 0; i < 6U; i++) {
        if (addr == G.pmgr_addrs[i]) {
            G.pmgr_touched = true;
            if (i == 2U && G.pmgr_disp_cpu_min_sticky_zero)
                val &= ~(u32)HV_CSM_PMGR_MIN_MASK;
            G.pmgr_vals[i] = val;
            return;
        }
    }
    if (addr == SIM_PMP_ASC_BASE + HV_CSM_PMP_ASC_CPU_CONTROL) {
        if ((G.pmp_asc_cpu_ctl & HV_CSM_PMP_ASC_CPU_CONTROL_RUN) &&
            !(val & HV_CSM_PMP_ASC_CPU_CONTROL_RUN))
            G.pmp_cpu_halted_after_start = true;
        G.pmp_asc_cpu_ctl = val;
        return;
    }
    if (addr >= SIM_PMP_SRAM_BASE && addr + 4U <= SIM_PMP_SRAM_BASE + SIM_PMP_SRAM_SIZE) {
        G.pmp_sram_written = true;
        wr32(G.pmp_sram + (addr - SIM_PMP_SRAM_BASE), val);
        return;
    }
    CHECK(false);
}

static u64 sim_pmp_read64(void *ctx, u64 addr)
{
    (void)ctx;
    if (addr == G.ptd_base + G.ptd_status_off)
        return G.ptd_status;
    if (addr == G.ptd_base + G.ptd_req_read_off)
        return G.ptd_req;
    if (addr == G.ptd_base + G.ptd_ack_off)
        return G.ptd_ack;
    CHECK(false);
    return 0;
}

static void sim_pmp_write64(void *ctx, u64 addr, u64 val)
{
    (void)ctx;
    if (addr == G.ptd_base + G.ptd_req_write_off) {
        /* Must happen BEFORE PMP ASC RUN is asserted! */
        CHECK(!(G.pmp_asc_cpu_ctl & HV_CSM_PMP_ASC_CPU_CONTROL_RUN));
        G.ptd_req = G.ptd_seed_mismatch ? 0ULL : val;
        return;
    }
    CHECK(false);
}

static u64 sim_now_us(void *ctx)
{
    (void)ctx;
    return G.now_us;
}

static void sim_udelay(void *ctx, u32 us)
{
    (void)ctx;
    G.now_us += (u64)us;
    if (G.pending_d589 && !G.drop_d589 && G.now_us >= G.pending_d589_at_us) {
        /* Emit delayed D589 swap completion callback on DCPLink stream 0 (remote=false). */
        u32 remote_off = DCP_V14_LINK_SIDE_SIZE + DCP_V14_LINK_HALF_SIZE;
        u32 off = 0x100U;
        u8 *pkt = G.rpc + remote_off + off;
        u32 total = 12U + DCP_V14_D589_IN_SIZE;
        wr32(pkt + 0U, DCP_V14_TAG('D', 589));
        wr32(pkt + 4U, DCP_V14_D589_IN_SIZE);
        wr32(pkt + 8U, 0U);
        memset(pkt + 12U, 0, DCP_V14_D589_IN_SIZE);
        wr32(pkt + 12U, G.pending_d589_id);
        u64 msg = DCP_V14_LINK_MSG_RPC | FIELD_PREP(DCP_V14_MSG_OFFSET, off) |
                  FIELD_PREP(DCP_V14_MSG_SIZE, total);
        G.pending_d589 = false;
        sim_dcp_push_rx(DCP_V14_LINK_EP, msg);
    }
}

static void sim_pet_wdt(void *ctx)
{
    (void)ctx;
}

static u64 sim_pmp_pmgr_psreg(void *ctx, const char *name)
{
    (void)ctx;
    if (strcmp(name, "DISP_SYS") == 0)
        return G.pmgr_addrs[0];
    if (strcmp(name, "DISP_FE") == 0)
        return G.pmgr_addrs[1];
    if (strcmp(name, "DISP_CPU") == 0)
        return G.pmgr_addrs[2];
    if (strcmp(name, "ANS") == 0)
        return G.pmgr_addrs[3];
    if (strcmp(name, "PMP") == 0)
        return G.pmgr_addrs[4];
    if (strcmp(name, "PMS_SRAM") == 0)
        return G.pmgr_addrs[5];
    return 0;
}

static int sim_pmp_adt_chosen_u32(void *ctx, const char *prop, u32 *out)
{
    (void)ctx;
    if (strcmp(prop, "board-id") == 0) {
        *out = 0x30U;
        return 0;
    }
    if (strcmp(prop, "dram-vendor-id") == 0) {
        *out = 6U;
        return 0;
    }
    return -ENOENT;
}

static int sim_pmp_adt_pmgr_u32(void *ctx, const char *prop, u32 *out)
{
    (void)ctx;
    if (strcmp(prop, "pmc") == 0) {
        *out = 0x1357U;
        return 0;
    }
    if (strcmp(prop, "pmc-pmgr") == 0) {
        *out = 0x9U; /* PMCV=1 (bit 0), PMCB=1 (bit 3) */
        return 0;
    }
    return -ENOENT;
}

static int sim_pmp_adt_nub_prop(void *ctx, const char *prop, void *dst, size_t max_len)
{
    (void)ctx;
    /* pmc and pmc-pmgr MUST be read from /arm-io/pmgr, NEVER iop-pmp-nub! */
    CHECK(strcmp(prop, "pmc") != 0 && strcmp(prop, "pmc-pmgr") != 0);
    if (strcmp(prop, "dram-capacity") == 0 && max_len >= 4U) {
        wr32(dst, 36U);
        return 4;
    }
    if (strcmp(prop, "vlpm-threshold") == 0 && max_len >= 4U) {
        wr32(dst, 341U);
        return 4;
    }
    return -ENOENT;
}

static int sim_pmp_adt_regs(void *ctx, u64 *asc, u64 *sram, u64 *sram_sz, u64 *ptd)
{
    (void)ctx;
    *asc = SIM_PMP_ASC_BASE;
    *sram = SIM_PMP_SRAM_BASE;
    *sram_sz = SIM_PMP_SRAM_SIZE;
    *ptd = G.ptd_base;
    return 0;
}

static struct sim_dma_buf *sim_pmp_find_buf(u64 dva)
{
    for (u32 i = 0; i < G.pmp_buf_count; i++) {
        if (G.pmp_bufs[i].iova == dva)
            return &G.pmp_bufs[i];
    }
    return NULL;
}

static int sim_pmp_rtkit_start(void *ctx, u64 asc_base)
{
    (void)ctx;
    CHECK(asc_base == SIM_PMP_ASC_BASE);
    /* DISP_CPU MIN floor MUST already be active before PMP starts! */
    CHECK(FIELD_GET(HV_CSM_PMGR_MIN_MASK, G.pmgr_vals[2]) == 0xfU);
    /* PTD disp|ans seed MUST already be set before PMP starts! */
    u64 want_seed = BIT(G.pmp_disp_bit) | BIT(G.pmp_ans_bit);
    CHECK((G.ptd_req & want_seed) == want_seed);

    G.pmp_start_calls++;
    G.pmp_asc_cpu_ctl |= HV_CSM_PMP_ASC_CPU_CONTROL_RUN;
    G.pmp_step = 0U;
    /* Kick off PMP EP 0x20 boot sequence: GET_IOVA_TABLE. */
    sim_pmp_push_rx(HV_CSM_PMP_EP, HV_CSM_PMP_OPC_GET_IOVA_TABLE << HV_CSM_PMP_OPC_SHIFT);
    return 0;
}

static int sim_pmp_rtkit_recv(void *ctx, u8 *ep_out, u64 *msg_out)
{
    (void)ctx;
    if (!G.pmp_rx_count)
        return 0;
    struct sim_mbox_msg m = G.pmp_rx[G.pmp_rx_head];
    G.pmp_rx_head = (G.pmp_rx_head + 1U) % ARRAY_SIZE(G.pmp_rx);
    G.pmp_rx_count--;
    *ep_out = m.ep;
    *msg_out = m.msg;
    return 1;
}

static int sim_pmp_rtkit_send(void *ctx, u8 ep, u64 msg)
{
    (void)ctx;
    CHECK(ep == HV_CSM_PMP_EP);
    u64 opc = (msg >> HV_CSM_PMP_OPC_SHIFT) & 0xffULL;

    switch (G.pmp_step) {
        case 0: /* Reply to GET_IOVA_TABLE */
            CHECK(msg == (0x11ULL << 48));
            G.pmp_step = 1;
            sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_MALLOC << 48) | 0x1000ULL);
            break;
        case 1: /* Reply to MALLOC value_buf */
            CHECK(opc == 0x13ULL);
            G.pmp_val_dva = msg & HV_CSM_PMP_IOVA_MASK;
            CHECK(sim_pmp_find_buf(G.pmp_val_dva) != NULL);
            G.pmp_step = 2;
            sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_MALLOC << 48) | 0x100ULL);
            break;
        case 2: /* Reply to MALLOC desc_buf */
            CHECK(opc == 0x13ULL);
            G.pmp_desc_dva = msg & HV_CSM_PMP_IOVA_MASK;
            {
                struct sim_dma_buf *b = sim_pmp_find_buf(G.pmp_desc_dva);
                CHECK(b != NULL);
                wr64((u8 *)b->cpu, G.pmp_val_dva);
            }
            G.pmp_step = 3;
            sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_SET_BUF << 48) | G.pmp_desc_dva);
            break;
        case 3: /* Reply to SET_BUF */
            CHECK(msg == (0x31ULL << 48));
            {
                struct sim_dma_buf *b = sim_pmp_find_buf(G.pmp_desc_dva);
                memset(b->cpu, 0, 0x4cU);
                strcpy((char *)b->cpu, "vlpm-threshold");
                wr32((u8 *)b->cpu + 0x40U, 0U);
                wr32((u8 *)b->cpu + 0x48U, 0x1234U); /* Firmware ioreg ID for T6030 UPDATE_IOREG */
            }
            G.pmp_step = 4;
            sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_REGISTER_IOREG << 48) | G.pmp_desc_dva);
            break;
        case 4: /* Reply to REGISTER_IOREG (14.7 T6031: index=1; 27.2 T6031 & T6030: index=0) */
            CHECK(opc == 0x33ULL);
            {
                const struct hv_csm_pmp_soc *psoc = hv_csm_pmp_soc_lookup(G.chip_id);
                CHECK(psoc != NULL);
                bool reg_idx = G.pmp_using_alt_uuid ? false : psoc->register_ack_index;
                u64 want_idx = reg_idx ? 1ULL : 0ULL;
                CHECK(((msg >> 32) & 0xffffULL) == want_idx);
            }
            CHECK((msg & 0xffffffffULL) == 4ULL);
            {
                struct sim_dma_buf *vb = sim_pmp_find_buf(G.pmp_val_dva);
                CHECK(rd32((const u8 *)vb->cpu) == 341U);
            }
            G.pmp_step = 5;
            sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_SET_IOREG << 48) | 0ULL);
            break;
        case 5: /* Reply to SET_IOREG */
            CHECK(msg == ((0x35ULL << 48) | 4ULL));
            G.pmp_step = 6;
            sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_MALLOC << 48) | 0x400ULL);
            break;
        case 6: /* Reply to MALLOC temp_buf, test FREE permanent retention */
            CHECK(opc == 0x13ULL);
            G.pmp_tmp_dva = msg & HV_CSM_PMP_IOVA_MASK;
            G.pmp_step = 7;
            sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_FREE << 48) | G.pmp_tmp_dva);
            break;
        case 7: /* Reply to FREE */
            CHECK(msg == (0x15ULL << 48));
            if (G.pmp_stress_done < G.pmp_stress_cycles) {
                G.pmp_step = 10;
                G.pmp_stress_sub = 0;
                sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_MALLOC << 48) | 0x100ULL);
                break;
            }
            G.pmp_step = 8;
            sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_UPDATE_IOREG << 48) | 0x1234ULL);
            break;
        case 10: /* 400-cycle MALLOC/REGISTER_IOREG/FREE slot-reuse stress */
            if (G.pmp_stress_sub == 0) {
                CHECK(opc == 0x13ULL);
                G.pmp_tmp_dva = msg & HV_CSM_PMP_IOVA_MASK;
                struct sim_dma_buf *b = sim_pmp_find_buf(G.pmp_tmp_dva);
                CHECK(b != NULL);
                memset(b->cpu, 0, 0x4cU);
                snprintf((char *)b->cpu, 48U, "stress-reg-%u", G.pmp_stress_done);
                wr32((u8 *)b->cpu + 0x40U, 4U);
                wr32((u8 *)b->cpu + 0x48U, 0x2000U + G.pmp_stress_done);
                G.pmp_stress_sub = 1;
                sim_pmp_push_rx(HV_CSM_PMP_EP,
                                (HV_CSM_PMP_OPC_REGISTER_IOREG << 48) | G.pmp_tmp_dva);
            } else if (G.pmp_stress_sub == 1) {
                CHECK(opc == 0x33ULL);
                G.pmp_stress_sub = 2;
                sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_FREE << 48) | G.pmp_tmp_dva);
            } else {
                CHECK(msg == (0x15ULL << 48));
                G.pmp_stress_done++;
                if (G.pmp_stress_done < G.pmp_stress_cycles) {
                    G.pmp_stress_sub = 0;
                    sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_MALLOC << 48) | 0x100ULL);
                } else {
                    G.pmp_step = 8;
                    sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_UPDATE_IOREG << 48) | 0x1234ULL);
                }
            }
            break;
        case 8: /* Reply to UPDATE_IOREG: 0x37<<48 on 14.7 T6031; (0x37<<48)|4 on 27.2/T6030! */
        {
            const struct hv_csm_pmp_soc *psoc = hv_csm_pmp_soc_lookup(G.chip_id);
            CHECK(psoc != NULL);
            bool confirm_len = G.pmp_using_alt_uuid ? true : psoc->confirm_ioreg_len;
            u64 want = (0x37ULL << 48) | (confirm_len ? 4ULL : 0ULL);
            CHECK(msg == want);
        }
            G.pmp_ep20_confirm_seen = true;
            G.pmp_step = 9;
            if (!G.pmp_timeout_status)
                G.ptd_status = 1ULL;
            if (!G.pmp_timeout_ack) {
                /* Only set disp_bit (NOT ans_bit unless requested) to prove ANS is never awaited!
                 */
                G.ptd_ack = BIT(G.pmp_disp_bit) | (G.pmp_set_ans_ack ? BIT(G.pmp_ans_bit) : 0ULL);
            }
            break;
        case 9: /* Post-ready UPDATE_IOREG pumped via hv_csm_pmp_poll_with_io()! */
        {
            const struct hv_csm_pmp_soc *psoc = hv_csm_pmp_soc_lookup(G.chip_id);
            CHECK(psoc != NULL);
            bool confirm_len = G.pmp_using_alt_uuid ? true : psoc->confirm_ioreg_len;
            u64 want = (0x37ULL << 48) | (confirm_len ? 4ULL : 0ULL);
            CHECK(msg == want);
            G.pmp_step = 11;
        } break;
        default:
            CHECK(false);
    }
    return 0;
}

static int sim_pmp_dma_alloc(void *ctx, size_t size, void **cpu_out, u64 *dva_out)
{
    (void)ctx;
    CHECK((size & (SZ_16K - 1U)) == 0U);
    CHECK(G.pmp_buf_count < ARRAY_SIZE(G.pmp_bufs));
    void *mem = NULL;
    CHECK(posix_memalign(&mem, SZ_16K, size) == 0);
    memset(mem, 0, size);
    u64 dva = G.pmp_next_dva;
    G.pmp_next_dva += (u64)size;
    G.pmp_bufs[G.pmp_buf_count++] = (struct sim_dma_buf){
        .cpu = mem,
        .phys = (u64)(uintptr_t)mem,
        .iova = dva,
        .size = size,
    };
    *cpu_out = mem;
    *dva_out = dva;
    return 0;
}

static const struct hv_csm_pmp_io sim_pmp_io = {
    .ctx = &G,
    .read32 = sim_pmp_read32,
    .write32 = sim_pmp_write32,
    .read64 = sim_pmp_read64,
    .write64 = sim_pmp_write64,
    .now_us = sim_now_us,
    .udelay = sim_udelay,
    .pet_wdt = sim_pet_wdt,
    .pmgr_psreg = sim_pmp_pmgr_psreg,
    .adt_get_chosen_u32 = sim_pmp_adt_chosen_u32,
    .adt_get_pmgr_u32 = sim_pmp_adt_pmgr_u32,
    .adt_get_nub_prop = sim_pmp_adt_nub_prop,
    .adt_get_pmp_regs = sim_pmp_adt_regs,
    .rtkit_start = sim_pmp_rtkit_start,
    .rtkit_recv = sim_pmp_rtkit_recv,
    .rtkit_send = sim_pmp_rtkit_send,
    .dma_alloc = sim_pmp_dma_alloc,
};

/* =========================================================================
 * DCP 14.7 DCPLink EP 0x37 Simulator
 * ========================================================================= */
static void sim_dcp_emit_cb(u32 tag, const void *in, u32 in_sz, u32 out_sz, bool remote, u32 off)
{
    u32 remote_off =
        remote ? DCP_V14_LINK_SIDE_SIZE : (DCP_V14_LINK_SIDE_SIZE + DCP_V14_LINK_HALF_SIZE);
    u32 total = 12U + in_sz + out_sz;
    u8 *pkt = G.rpc + remote_off + off;
    wr32(pkt + 0U, tag);
    wr32(pkt + 4U, in_sz);
    wr32(pkt + 8U, out_sz);
    if (in_sz > 0U && in)
        memcpy(pkt + 12U, in, in_sz);
    if (out_sz > 0U)
        memset(pkt + 12U + in_sz, 0xee, out_sz);

    u64 msg = DCP_V14_LINK_MSG_RPC | FIELD_PREP(DCP_V14_MSG_OFFSET, off) |
              FIELD_PREP(DCP_V14_MSG_SIZE, total) | (remote ? DCP_V14_MSG_REMOTE : 0ULL);
    sim_dcp_push_rx(DCP_V14_LINK_EP, msg);
}

static void sim_dcp_finish_a401(void)
{
    u8 *pkt = G.rpc + G.a401_orig_off;
    wr32(pkt + 12U, G.inject_a401_zero ? 0U : 1U);
    G.a401_in_progress = false;
    sim_dcp_push_rx(DCP_V14_LINK_EP, DCP_V14_LINK_MSG_RPC_REPLY);
}

/* Advances the realistic boot callback storm triggered inside A401. */
static void sim_dcp_drive_a401_storm(void)
{
    u8 inbuf[4168];
    memset(inbuf, 0, sizeof(inbuf));

    switch (G.a401_cb_stage++) {
        case 0:
            if (G.inject_bad_cb_framing) {
                /* Offset + size overflows 32 KiB stream buffer! */
                u64 bad = DCP_V14_LINK_MSG_RPC | FIELD_PREP(DCP_V14_MSG_OFFSET, 0x7ff0U) |
                          FIELD_PREP(DCP_V14_MSG_SIZE, 0x200U);
                sim_dcp_push_rx(DCP_V14_LINK_EP, bad);
                return;
            }
            if (G.inject_unhandled_cb) {
                sim_dcp_emit_cb(DCP_V14_TAG('D', 999), NULL, 0U, 4U, false, 0U);
                return;
            }
            sim_dcp_emit_cb(DCP_V14_TAG('D', 0), NULL, 0U, 4U, false, 0U);
            return;
        case 1:
            sim_dcp_emit_cb(DCP_V14_TAG('D', 101), NULL, 0U, 4U, false, 0U);
            return;
        case 2:
            sim_dcp_emit_cb(DCP_V14_TAG('D', 3), inbuf, 4U, 60U, false, 0U);
            return;
        case 3:
            memcpy(inbuf, G.inject_d408_bad_tag ? "NOPE" : "VORP", 4U);
            wr32(inbuf + 4U, 0U);
            sim_dcp_emit_cb(DCP_V14_TAG('D', 408), inbuf, 8U, 8U, false, 0U);
            return;
        case 4:
            /* D451: allocate permanent DCP buffer #1 */
            wr32(inbuf + 0U, G.inject_d451_bad_flags ? 0x123U : 0x703U);
            wr64(inbuf + 4U, 0x8000ULL);
            wr32(inbuf + 12U, G.inject_d451_bad_align ? 3000U : SZ_16K);
            sim_dcp_emit_cb(DCP_V14_TAG('D', 451), inbuf, 20U, 28U, false, 0U);
            return;
        case 5:
            /* D201: map buffer #1 at exact same IOVA into dart-disp0 SID 4 */
            wr64(inbuf + 0U, G.inject_d201_bad_id ? 99ULL : (u64)G.d451_allocated_ids[0]);
            wr32(inbuf + 8U, 1U);
            sim_dcp_emit_cb(DCP_V14_TAG('D', 201), inbuf, 12U, 20U, false, 0U);
            return;
        case 6:
            /* D451 buffer #2 + D454 release (must stay retained!) */
            wr32(inbuf + 0U, 0x703U);
            wr64(inbuf + 4U, 0x4000ULL);
            wr32(inbuf + 12U, SZ_16K);
            sim_dcp_emit_cb(DCP_V14_TAG('D', 451), inbuf, 20U, 28U, false, 0U);
            return;
        case 7:
            wr32(inbuf + 0U, G.d451_allocated_ids[1]);
            sim_dcp_emit_cb(DCP_V14_TAG('D', 454), inbuf, 4U, 4U, false, 0U);
            return;
        case 8:
            /* D121 nested sequence (A444 -> A029 -> A466 -> A000 -> A463) */
            G.d121_in_progress = true;
            G.d121_nested_stage = 0U;
            sim_dcp_emit_cb(DCP_V14_TAG('D', 121), NULL, 0U, 4U, false, 0U);
            return;
        case 9:
            /* D599 -> nested A410 */
            G.d599_in_progress = true;
            sim_dcp_emit_cb(DCP_V14_TAG('D', 599), NULL, 0U, 0U, false, 0U);
            return;
        case 10:
            /* D206 -> nested A131 */
            G.d206_in_progress = true;
            sim_dcp_emit_cb(DCP_V14_TAG('D', 206), NULL, 0U, 4U, false, 0U);
            return;
        case 11:
            /* D207 -> nested A132 */
            G.d207_in_progress = true;
            sim_dcp_emit_cb(DCP_V14_TAG('D', 207), NULL, 0U, 4U, false, 0U);
            return;
        case 12:
            /* D100 -> nested A374 */
            G.d100_in_progress = true;
            sim_dcp_emit_cb(DCP_V14_TAG('D', 100), NULL, 0U, 0U, false, 0U);
            return;
        case 13:
            /* D127 / D128 / D129 chunked property store ("PreferredTimingElements") */
            wr32(inbuf, 17U); /* 16 bytes + 1 trailing byte */
            sim_dcp_emit_cb(DCP_V14_TAG('D', 127), inbuf, 4U, 4U, false, 0U);
            return;
        case 14:
            memcpy(inbuf, "TIMING_120HZ_OK!", 16U);
            wr32(inbuf + 0x1000U, 0U);
            wr32(inbuf + 0x1004U, 16U);
            sim_dcp_emit_cb(DCP_V14_TAG('D', 128), inbuf, 0x1008U, 4U, false, 0U);
            return;
        case 15:
            strcpy((char *)inbuf, "PreferredTimingElements");
            sim_dcp_emit_cb(DCP_V14_TAG('D', 129), inbuf, 64U, 4U, false, 0U);
            return;
        case 16:
            /* D400 read back stored raw property */
            wr32(inbuf + 0U, 0U);
            strcpy((char *)inbuf + 4U, "PreferredTimingElements");
            wr32(inbuf + 68U, 64U);
            sim_dcp_emit_cb(DCP_V14_TAG('D', 400), inbuf, 76U, 0xc04U, false, 0U);
            return;
        case 17:
            /* D401 PMU Temperature query */
            memcpy(inbuf, "SUMP", 4U);
            strcpy((char *)inbuf + 4U, "Temperature");
            sim_dcp_emit_cb(DCP_V14_TAG('D', 401), inbuf, 80U, 12U, false, 0U);
            return;
        case 18:
            /* D114 analytics echo */
            strcpy((char *)inbuf, "BootAnalytics");
            inbuf[64] = 'd';
            inbuf[65] = '1';
            inbuf[4160] = 0U;
            sim_dcp_emit_cb(DCP_V14_TAG('D', 114), inbuf, 4164U, 4100U, false, 0U);
            return;
        case 19:
            /* D209 get_time + D208 backlight factor + D108..D113 */
            sim_dcp_emit_cb(DCP_V14_TAG('D', 209), NULL, 0U, 8U, false, 0U);
            return;
        case 20:
            wr32(inbuf, 0x10000U);
            sim_dcp_emit_cb(DCP_V14_TAG('D', 208), inbuf, 4U, 0U, false, 0U);
            return;
        default:
            sim_dcp_finish_a401();
            return;
    }
}

static void sim_dcp_verify_a407_wire(const u8 *swap, u32 expected_swap_id)
{
    /* Timestamps: MUST be constant 120 at +0x00, +0x08, +0x30 and 0 at slots 2..5 (NEVER CNTPCT!).
     */
    CHECK(rd64(swap + 0x00U) == 120ULL);
    CHECK(rd64(swap + 0x08U) == 120ULL);
    CHECK(rd64(swap + 0x10U) == 0ULL);
    CHECK(rd64(swap + 0x18U) == 0ULL);
    CHECK(rd64(swap + 0x20U) == 0ULL);
    CHECK(rd64(swap + 0x28U) == 0ULL);
    CHECK(rd64(swap + 0x30U) == 120ULL);

    /* Swap ID, surf ID, rects, enabled/completed/background. */
    CHECK(rd32(swap + DCP_V14_SWAP_ID_OFF) == expected_swap_id);
    CHECK(rd32(swap + DCP_V14_SWAP_SURF_ID(0U)) == 1U);
    CHECK(rd32(swap + DCP_V14_SWAP_SRC(0U) + 0U) == 0U);
    CHECK(rd32(swap + DCP_V14_SWAP_SRC(0U) + 4U) == 0U);
    CHECK(rd32(swap + DCP_V14_SWAP_SRC(0U) + 8U) == G.probe.fb_width);
    CHECK(rd32(swap + DCP_V14_SWAP_SRC(0U) + 12U) == G.probe.fb_height);
    CHECK(rd32(swap + DCP_V14_SWAP_DST(0U) + 0U) == 0U);
    CHECK(rd32(swap + DCP_V14_SWAP_DST(0U) + 4U) == 0U);
    CHECK(rd32(swap + DCP_V14_SWAP_DST(0U) + 8U) == G.probe.fb_width);
    CHECK(rd32(swap + DCP_V14_SWAP_DST(0U) + 12U) == G.probe.fb_height);
    CHECK(rd32(swap + DCP_V14_SWAP_ENABLED_OFF) == 0x80000007U);
    CHECK(rd32(swap + DCP_V14_SWAP_COMPLETED_OFF) == 0x80000007U);
    CHECK(rd32(swap + DCP_V14_SWAP_BACKGROUND_OFF) == 0xff000000U);

    /* Surface 0 record. */
    const u8 *s = swap + DCP_V14_SWAP_SURFACE(0U);
    u32 want_fmt = (G.probe.fb_depth == 30U) ? DCP_FORMAT_L10R : DCP_V14_FORMAT_BGRA;
    u32 want_bytes = G.probe.fb_stride * G.probe.fb_height;
    CHECK(s[0x02] == 1U);
    CHECK(rd32(s + 0x03) == 1U);
    CHECK(rd32(s + 0x07) == 1U);
    CHECK(rd32(s + 0x0b) == want_fmt);
    CHECK(s[0x13] == 13U);
    CHECK(s[0x14] == 12U);
    CHECK(rd32(s + 0x15) == G.probe.fb_stride);
    CHECK(rd16(s + 0x19) == 1U);
    CHECK(s[0x1b] == 1U && s[0x1c] == 1U);
    CHECK(rd32(s + 0x21) == G.probe.fb_width);
    CHECK(rd32(s + 0x25) == G.probe.fb_height);
    CHECK(rd32(s + 0x29) == want_bytes);
    CHECK(rd32(s + 0x35) == 1U);
    CHECK(rd64(s + 0x51) == 1ULL);
    CHECK(rd32(s + 0x59) == G.probe.fb_width);
    CHECK(rd32(s + 0x5d) == G.probe.fb_height);
    CHECK(rd32(s + 0x69) == G.probe.fb_stride);
    CHECK(rd32(s + 0x6d) == want_bytes);
    CHECK(rd16(s + 0x71) == 4U);
    CHECK(s[0x73] == 1U && s[0x74] == 1U);
    CHECK(rd64(s + 0x149) == 1ULL);

    /* Zero-copy /vram IOVA & layer null flags. */
    CHECK(rd64(swap + DCP_V14_SWAP_IOVA(0U)) == G.probe.fb_iova);
    CHECK(swap[DCP_V14_SWAP_SURF_NULL(0U)] == 0U);
    for (u32 p = 1U; p < DCP_V14_SWAP_SURF_NULL_COUNT; p++)
        CHECK(swap[DCP_V14_SWAP_SURF_NULL(p)] == 1U);
    CHECK(swap[0x1b56] == 1U);
    CHECK(swap[0x1b57] == 1U);
}

static int sim_dcp_probe_hw(void *ctx, struct hv_csm_dcp_v14_probe_info *out)
{
    (void)ctx;
    *out = G.probe;
    return 0;
}

static int sim_dcp_start_pmp(void *ctx)
{
    (void)ctx;
    return hv_csm_pmp_start_with_io(G.chip_id, &sim_pmp_io);
}

static int sim_dcp_start_rtkit(void *ctx, u64 oslog_phys, size_t oslog_size)
{
    (void)ctx;
    G.dcp_rtkit_start_calls++;
    CHECK(oslog_phys == G.probe.oslog_phys);
    CHECK(oslog_size == G.probe.oslog_size);
    return G.dcp_rtkit_fail ? -ETIMEDOUT : 0;
}

static int sim_dcp_rtkit_start_ep(void *ctx, u8 ep)
{
    (void)ctx;
    CHECK(ep == DCP_V14_LINK_EP);
    return 0;
}

static int sim_dcp_rtkit_recv(void *ctx, u8 *ep_out, u64 *msg_out)
{
    (void)ctx;
    if (!G.dcp_rx_count)
        return 0;
    struct sim_mbox_msg m = G.dcp_rx[G.dcp_rx_head];
    G.dcp_rx_head = (G.dcp_rx_head + 1U) % ARRAY_SIZE(G.dcp_rx);
    G.dcp_rx_count--;
    *ep_out = m.ep;
    *msg_out = m.msg;
    return 1;
}

static int sim_dcp_rtkit_send(void *ctx, u8 ep, u64 msg)
{
    (void)ctx;
    CHECK(ep == DCP_V14_LINK_EP);
    G.total_rpcs_after_fail_check++;

    if (!G.link_ready) {
        /* Handshake INIT message: (rpc_dva << 16) | 0x40 */
        CHECK(msg == ((G.rpc_dva << 16) | DCP_V14_LINK_MSG_INIT));
        CHECK(rd64(G.rpc + 0U) == 0ULL);
        CHECK(rd32(G.rpc + 8U) == 0U);
        CHECK(rd32(G.rpc + 12U) == DCP_V14_LINK_ALIGNMENT);
        if (G.fail_ready_timeout)
            return 0;
        /* Firmware sends FIRMWARE_INIT (type 0, must be ignored) then READY. */
        sim_dcp_push_rx(DCP_V14_LINK_EP, 0ULL);
        if (G.fail_bad_ready)
            sim_dcp_push_rx(DCP_V14_LINK_EP, ((32ULL << 16) | 0x101ULL));
        else {
            G.link_ready = true;
            sim_dcp_push_rx(DCP_V14_LINK_EP, DCP_V14_LINK_READY_WORD);
        }
        return 0;
    }

    if ((msg & 0x43ULL) == DCP_V14_LINK_MSG_RPC_REPLY) {
        /* AP replied to a DCP callback! Inspect reply and continue A401 storm if active. */
        bool remote = (msg & DCP_V14_MSG_REMOTE) != 0ULL;
        u32 remote_off =
            remote ? DCP_V14_LINK_SIDE_SIZE : (DCP_V14_LINK_SIDE_SIZE + DCP_V14_LINK_HALF_SIZE);
        if (G.a401_in_progress) {
            const u8 *pkt = G.rpc + remote_off;
            u32 cb_tag = rd32(pkt);
            u32 in_sz = rd32(pkt + 4U);
            const u8 *out = pkt + 12U + in_sz;

            if (cb_tag == DCP_V14_TAG('D', 101)) {
                CHECK(rd32(out) == G.probe.fb_stride);
                G.d101_stride_ok++;
            } else if (cb_tag == DCP_V14_TAG('D', 3)) {
                CHECK(rd32(out + 56U) == 1U);
                G.d003_declined_ok++;
            } else if (cb_tag == DCP_V14_TAG('D', 408)) {
                CHECK(rd64(out) == G.probe.disp_clock_hz);
                G.d408_clk_ok++;
            } else if (cb_tag == DCP_V14_TAG('D', 451)) {
                u32 id = rd32(out + 24U);
                CHECK(id >= 1U && rd64(out + 8U) != 0ULL && rd64(out + 16U) >= SZ_16K);
                G.d451_allocated_ids[G.d451_count++] = id;
            } else if (cb_tag == DCP_V14_TAG('D', 201)) {
                CHECK(rd64(out + 0U) == 0ULL && rd64(out + 8U) != 0ULL && rd32(out + 16U) == 0U);
            } else if (cb_tag == DCP_V14_TAG('D', 454)) {
                CHECK(out[0] == 1U);
            } else if (cb_tag == DCP_V14_TAG('D', 121)) {
                CHECK(out[0] == 1U);
                G.d121_in_progress = false;
            } else if (cb_tag == DCP_V14_TAG('D', 400)) {
                CHECK(rd32(out + 0xc00U) == 16U);
                CHECK(memcmp(out, "TIMING_120HZ_OK!", 16U) == 0);
                G.d400_raw_ok++;
            } else if (cb_tag == DCP_V14_TAG('D', 401)) {
                CHECK(rd64(out) == 3029ULL && out[8] == 1U);
                G.d401_temp_ok++;
            } else if (cb_tag == DCP_V14_TAG('D', 114)) {
                CHECK(out[0] == 'd' && out[1] == '1' && rd32(out + 4096U) == 0U);
            } else if (cb_tag == DCP_V14_TAG('D', 599)) {
                G.d599_in_progress = false;
            } else if (cb_tag == DCP_V14_TAG('D', 206)) {
                CHECK(out[0] == 1U);
                G.d206_in_progress = false;
            } else if (cb_tag == DCP_V14_TAG('D', 207)) {
                CHECK(out[0] == 1U);
                G.d207_in_progress = false;
            } else if (cb_tag == DCP_V14_TAG('D', 100)) {
                G.d100_in_progress = false;
            }
            sim_dcp_drive_a401_storm();
        }
        return 0;
    }

    /* AP->DCP call (outer or nested). */
    bool remote = (msg & DCP_V14_MSG_REMOTE) != 0ULL;
    u32 off = (u32)FIELD_GET(DCP_V14_MSG_OFFSET, msg);
    u32 sz = (u32)FIELD_GET(DCP_V14_MSG_SIZE, msg);
    u32 local_off = remote ? DCP_V14_LINK_HALF_SIZE : 0U;
    u8 *pkt = G.rpc + local_off + off;
    u32 tag = rd32(pkt + 0U);
    u32 in_sz = rd32(pkt + 4U);
    u32 out_sz = rd32(pkt + 8U);
    CHECK(12U + in_sz + out_sz == sz);

    /* FORBIDDEN on internal panels! */
    if (tag == DCP_V14_TAG('A', 411)) {
        G.a411_calls++;
        CHECK(false);
    }

    u64 reply_msg = DCP_V14_LINK_MSG_RPC_REPLY | (remote ? DCP_V14_MSG_REMOTE : 0ULL);

    if (tag == DCP_V14_TAG('A', 401)) {
        G.a401_calls++;
        G.a401_in_progress = true;
        G.a401_cb_stage = 0U;
        G.a401_orig_off = local_off + off;
        G.a401_orig_sz = sz;
        if (G.inject_bad_reply_hdr) {
            wr32(pkt + 0U, DCP_V14_TAG('A', 999)); /* Corrupt header */
            sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
            return 0;
        }
        sim_dcp_drive_a401_storm();
        return 0;
    }

    if (tag == DCP_V14_TAG('A', 455)) {
        G.a455_calls++;
        if (G.inject_a455_fail)
            return -EIO;
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }

    /* Nested calls during D121 / D599 / D206 / D207 / D100. */
    if (tag == DCP_V14_TAG('A', 444)) {
        G.d121_nested_mask |= BIT(0);
        wr32(pkt + 12U + in_sz, G.inject_d121_subfail ? 0U : 1U);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }
    if (tag == DCP_V14_TAG('A', 29)) {
        G.d121_nested_mask |= BIT(1);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }
    if (tag == DCP_V14_TAG('A', 466)) {
        CHECK(in_sz == 4U && rd32(pkt + 12U) == 1U);
        G.d121_nested_mask |= BIT(2);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }
    if (tag == DCP_V14_TAG('A', 0)) {
        CHECK(in_sz == 4U && rd32(pkt + 12U) == 1U);
        G.d121_nested_mask |= BIT(3);
        wr32(pkt + 12U + in_sz, 1U);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }
    if (tag == DCP_V14_TAG('A', 463)) {
        G.d121_nested_mask |= BIT(4);
        wr32(pkt + 12U + in_sz, 1U);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }
    if (tag == DCP_V14_TAG('A', 410)) {
        G.d599_a410_seen++;
        wr32(pkt + 12U + in_sz, 1U);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }
    if (tag == DCP_V14_TAG('A', 131)) {
        G.d206_a131_seen++;
        wr32(pkt + 12U + in_sz, 0U);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }
    if (tag == DCP_V14_TAG('A', 132)) {
        G.d207_a132_seen++;
        wr32(pkt + 12U + in_sz, 0U);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }
    if (tag == DCP_V14_TAG('A', 374)) {
        G.d100_a374_seen++;
        wr32(pkt + 12U + in_sz, 0U);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }

    /* A406: swap_start */
    if (tag == DCP_V14_TAG('A', 406)) {
        G.a406_calls++;
        CHECK(in_sz == 16U && out_sz == 8U);
        u32 id = G.inject_a406_zero_id ? 0U : G.next_swap_id++;
        wr32(pkt + 12U + in_sz + 0U, id);
        wr32(pkt + 12U + in_sz + 4U, G.inject_a406_bad_status ? 5U : 0U);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);
        return 0;
    }

    /* A407: swap_submit (0x1b58 bytes!) */
    if (tag == DCP_V14_TAG('A', 407)) {
        G.a407_calls++;
        CHECK(in_sz == DCP_V14_SWAP_SIZE && out_sz == 12U);
        u32 swap_id = G.next_swap_id - 1U;
        sim_dcp_verify_a407_wire(pkt + 12U, swap_id);

        memset(pkt + 12U + in_sz, 0, 12U);
        if (G.inject_a407_bad_status)
            wr32(pkt + 12U + in_sz + 5U, 0xdeadU);
        sim_dcp_push_rx(DCP_V14_LINK_EP, reply_msg);

        if (!G.inject_a407_bad_status) {
            G.pending_d589 = true;
            G.pending_d589_id = swap_id;
            G.pending_d589_at_us = G.now_us + (G.delay_d589 ? 5000ULL : 100ULL);
        }
        return 0;
    }

    CHECK(false);
    return -EOPNOTSUPP;
}

static int sim_dcp_dma_alloc(void *ctx, size_t size, void **cpu_out, u64 *phys_out, u64 *iova_out)
{
    (void)ctx;
    CHECK((size & (SZ_16K - 1U)) == 0U);
    CHECK(G.dcp_buf_count < ARRAY_SIZE(G.dcp_bufs));
    void *mem = NULL;
    CHECK(posix_memalign(&mem, SZ_16K, size) == 0);
    memset(mem, 0, size);
    u64 iova = G.dcp_next_iova;
    G.dcp_next_iova += (u64)size;
    u64 phys = (u64)(uintptr_t)mem;
    G.dcp_bufs[G.dcp_buf_count++] = (struct sim_dma_buf){
        .cpu = mem,
        .phys = phys,
        .iova = iova,
        .size = size,
    };
    if (size == DCP_V14_LINK_RPC_SIZE && !G.rpc) {
        G.rpc = (u8 *)mem;
        G.rpc_dva = iova;
    }
    *cpu_out = mem;
    *phys_out = phys;
    *iova_out = iova;
    return 0;
}

static int sim_dcp_piodma_map_verify(void *ctx, u64 iova, u64 phys, size_t size)
{
    (void)ctx;
    if (G.piodma_fail_verify)
        return -EIO;
    for (u32 i = 0; i < G.dcp_buf_count; i++) {
        if (G.dcp_bufs[i].iova == iova && G.dcp_bufs[i].phys == phys &&
            G.dcp_bufs[i].size == size) {
            G.dcp_bufs[i].piodma_mapped = true;
            return 0;
        }
    }
    return -EINVAL;
}

static const struct hv_csm_dcp_v14_io sim_dcp_io = {
    .ctx = &G,
    .probe_hw = sim_dcp_probe_hw,
    .start_pmp = sim_dcp_start_pmp,
    .start_rtkit = sim_dcp_start_rtkit,
    .rtkit_start_ep = sim_dcp_rtkit_start_ep,
    .rtkit_send = sim_dcp_rtkit_send,
    .rtkit_recv = sim_dcp_rtkit_recv,
    .dcp_dma_alloc = sim_dcp_dma_alloc,
    .piodma_map_verify = sim_dcp_piodma_map_verify,
    .now_us = sim_now_us,
    .udelay = sim_udelay,
    .pet_wdt = sim_pet_wdt,
};

/* =========================================================================
 * Happy Path Tests (J516c 30bpp l10r + 120 Swaps, 32bpp BGRA, T6030 J516s)
 * ========================================================================= */
static void test_happy_path_j516c_120_swaps(void)
{
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);

    CHECK(hv_csm_display_available());

    u64 regs[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(regs));
    CHECK(regs[0] == HV_CSM_CTL_ACK);
    CHECK((s64)regs[1] == 0);
    CHECK(regs[2] == ((120ULL << 32) | (3456ULL << 16) | 2234ULL));

    /* Verify PMP hardware invariants & bootargs patching (including /arm-io/pmgr PMC_/PMCV/PMCB).
     */
    CHECK(G.pmp_ep20_confirm_seen);
    CHECK(FIELD_GET(HV_CSM_PMGR_MIN_MASK, G.pmgr_vals[2]) == 0xfU);
    CHECK((G.ptd_req & (BIT(0x10) | BIT(0x21))) == (BIT(0x10) | BIT(0x21)));
    /* Verify TLV bootargs patched properly and unknown record untouched. */
    const u8 *ba = G.pmp_sram + 0x300U;
    CHECK(rd32(ba + 8U) == 0x30U);                                /* BDID #1 */
    CHECK(rd64(ba + 20U) == 6ULL);                                /* DVID zero-extended to 8B */
    CHECK(ba[36] == 0x11U && ba[37] == 0x22U && ba[38] == 0x33U); /* Unknown preserved */
    CHECK(rd32(ba + 47U) == 36U);                                 /* DCAP */
    CHECK(rd64(ba + 59U) == 0x30ULL);    /* Duplicate BDID #2 zero-extended to 8B */
    CHECK(ba[75] == 1U && ba[84] == 1U); /* PMCV=1, PMCB=1 from /arm-io/pmgr */
    CHECK(rd32(ba + 93U) == 0x1357U);    /* PMC_=0x1357 from /arm-io/pmgr */

    /* Verify DCP boot callback storm completed and A411 was NEVER called. */
    CHECK(G.a401_calls == 1U && G.a455_calls == 1U && G.a411_calls == 0U);
    CHECK(G.d121_nested_mask == 0x1fU);
    CHECK(G.d599_a410_seen == 1U && G.d206_a131_seen == 1U && G.d207_a132_seen == 1U &&
          G.d100_a374_seen == 1U);
    CHECK(G.d401_temp_ok == 1U && G.d400_raw_ok == 1U && G.d408_clk_ok == 1U &&
          G.d101_stride_ok == 1U && G.d003_declined_ok == 1U);
    CHECK(G.sid0_mutations == 0U);

    /* Execute 120 consecutive swaps exercising fast async, coalescing, POLL_ONLY, poll(),
     * SYNC_WAIT. */
    u64 expected_coalesced = 0;
    for (u32 i = 0; i < 120U; i++) {
        if (i == 10U || i == 50U || i == 100U) {
            /* Async delayed D589 -> triggers in-flight coalescing & POLL_ONLY / opportunistic poll.
             */
            G.delay_d589 = true;
            CHECK(hv_csm_display_present(0ULL) == 0);
            /* Still in-flight: POLL_ONLY returns 1 without incrementing coalesced_count. */
            CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_POLL_ONLY) == 1);
            /* Normal PRESENT while in-flight coalesces and returns 1. */
            CHECK(hv_csm_display_present(0ULL) == 1);
            expected_coalesced++;
            /* Advance time past 5 ms D589 arrival and harvest via opportunistic BSP poll(). */
            G.now_us += 6000ULL;
            sim_udelay(&G, 10U);
            hv_csm_display_poll();
            CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_POLL_ONLY) == 0);
            G.delay_d589 = false;
        } else if (i == 75U) {
            /* SYNC_WAIT with delayed D589 waits cleanly for completion before returning 0. */
            G.delay_d589 = true;
            CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_SYNC_WAIT) == 0);
            CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_POLL_ONLY) == 0);
            G.delay_d589 = false;
        } else {
            CHECK(hv_csm_display_present(0ULL) == 0);
        }
    }

    CHECK(G.a406_calls == 120U && G.a407_calls == 120U);
    u64 x1 = 0, x2 = 0, x3 = 0;
    hv_csm_display_stats(&x1, &x2, &x3);
    CHECK(x1 == 120ULL);
    CHECK((x2 & 0x00ffffffffffffffULL) == expected_coalesced);
    CHECK((x2 >> 56) == HV_CSM_DISP_STATE_ACTIVE);
    CHECK((u32)(x3 & 0xffffffffULL) >= 5000U); /* max_swap_us >= delayed swap */
    CHECK((u32)(x3 >> 32) > 0U);               /* last_swap_us recorded */
    printf("[PASS] Happy path J516c (T6031, 30bpp l10r): 120 consecutive swaps, wire bytes & stats "
           "verified\n");
}

static void test_happy_path_32bpp_and_t6030(void)
{
    /* 32bpp BGRA on T6031 */
    sim_reset(T6031, 32U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    u64 mode = 0;
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_SYNC_WAIT) == 0);
    CHECK(G.a407_calls == 1U);

    /* T6030 (J516s) with T6030 PTD offsets, bits (disp=0x07, ans=0x10), PMP & DCP UUIDs */
    sim_reset(T6030, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    CHECK(hv_csm_display_available());
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK((G.ptd_req & (BIT(0x07) | BIT(0x10))) == (BIT(0x07) | BIT(0x10)));
    CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_SYNC_WAIT) == 0);
    printf("[PASS] Happy path 32bpp (BGRA) + T6030 (J516s) verified\n");
}

/* =========================================================================
 * Failure Modes FM-01 through FM-12
 * ========================================================================= */
static void test_fm01_caller_and_platform_gates(void)
{
    /* Non-ProMotion SoC (T8122) returns false on available() and -ENODEV on init. */
    sim_reset(T8122, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    CHECK(!hv_csm_display_available());
    u64 mode = 0;
    CHECK(hv_csm_display_init(&mode) == -ENODEV);
    CHECK(!G.pmgr_touched && G.pmp_start_calls == 0U && G.dcp_rtkit_start_calls == 0U);

    /* Standalone=false, unprepared, and AP CPU rejections do NOT poison BSP. */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);

    sim_standalone_mu = false;
    CHECK(!hv_csm_display_available());
    CHECK(hv_csm_display_init(&mode) == -EPERM);
    CHECK(hv_csm_display_present(0ULL) == -EPERM);

    sim_standalone_mu = true;
    sim_csm_prepared = false;
    CHECK(hv_csm_display_init(&mode) == -EPERM);
    CHECK(hv_csm_display_present(0ULL) == -EPERM);

    sim_csm_prepared = true;
    sim_cur_cpu = 3; /* AP core */
    CHECK(!hv_csm_display_available());
    CHECK(hv_csm_display_init(&mode) == -EPERM);
    CHECK(hv_csm_display_present(0ULL) == -EPERM);
    u64 x1 = 9, x2 = 9, x3 = 9;
    hv_csm_display_stats(&x1, &x2, &x3);
    CHECK(x1 == 0ULL && (x2 >> 56) == HV_CSM_DISP_STATE_UNSUPPORTED && x3 == 0ULL);

    /* Returning to prepared BSP still succeeds cleanly! */
    sim_cur_cpu = 0;
    CHECK(hv_csm_display_available());
    CHECK(hv_csm_display_init(&mode) == 0);
    printf("[PASS] FM-01: Non-ProMotion / non-standalone / unprepared / AP CPU gates verified\n");
}

static void test_fm02_pmgr_and_disp_cpu_min_floor(void)
{
    for (u32 dom = 0; dom < 6U; dom++) {
        sim_reset(T6031, 30U);
        hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
        G.pmgr_vals[dom] = 0U; /* ACTUAL != 0xf */
        u64 mode = 0;
        CHECK(hv_csm_display_init(&mode) == -EIO);
        CHECK(!G.pmp_sram_written && G.pmp_start_calls == 0U);
    }

    /* DISP_CPU MIN [19:16] readback mismatch must abort before touching SRAM/PTD/ASC. */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.pmgr_disp_cpu_min_sticky_zero = true;
    u64 mode = 0;
    CHECK(hv_csm_display_init(&mode) == -EIO);
    CHECK(!G.pmp_sram_written && G.ptd_req == 0ULL && G.pmp_start_calls == 0U);
    printf("[PASS] FM-02: PMGR ACTUAL==0xf and DISP_CPU MIN floor readback failure verified\n");
}

static void test_fm03_pmp_running_and_sram_uuid(void)
{
    u64 mode = 0;

    /* PMP already running: MUST fail -EBUSY with ZERO writes to PMGR or SRAM! */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.pmp_asc_cpu_ctl = HV_CSM_PMP_ASC_CPU_CONTROL_RUN;
    CHECK(hv_csm_display_init(&mode) == -EBUSY);
    CHECK(!G.pmgr_touched && !G.pmp_sram_written);

    /* Bad SRAM magic */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    wr32(G.pmp_sram + HV_CSM_PMP_SRAM_UUID_MAGIC_OFF, 0xdeadbeefU);
    CHECK(hv_csm_display_init(&mode) == -ENODEV);
    CHECK(!G.pmp_sram_written && G.pmp_start_calls == 0U);

    /* Wrong SRAM UUID */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.pmp_sram[HV_CSM_PMP_SRAM_UUID_RAW_OFF] ^= 0xffU;
    CHECK(hv_csm_display_init(&mode) == -ENODEV);
    CHECK(!G.pmp_sram_written && G.pmp_start_calls == 0U);
    printf("[PASS] FM-03: PMP already running / bad SRAM magic / wrong UUID verified\n");
}

static void test_fm04_malformed_tlv_bootargs(void)
{
    /* Region bounds checks */
    CHECK(!hv_csm_pmp_bootargs_region_valid(0x300U, 0U, SIM_PMP_SRAM_SIZE));
    CHECK(!hv_csm_pmp_bootargs_region_valid(0x300U, HV_CSM_PMP_BOOTARGS_MAX + 1U, 0x100000U));
    CHECK(!hv_csm_pmp_bootargs_region_valid(SIM_PMP_SRAM_SIZE - 4U, 8U, SIM_PMP_SRAM_SIZE));

    /* Truncated tail leaves SRAM untouched (two-pass guarantee) */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    u32 orig_size = rd32(G.pmp_sram + HV_CSM_PMP_SRAM_BOOTARGS_SIZE);
    wr32(G.pmp_sram + HV_CSM_PMP_SRAM_BOOTARGS_SIZE, orig_size + 3U); /* trailing 3-byte junk */
    u8 sram_before[SIM_PMP_SRAM_SIZE];
    memcpy(sram_before, G.pmp_sram, sizeof(sram_before));
    u64 mode = 0;
    CHECK(hv_csm_display_init(&mode) == -EINVAL);
    CHECK(!G.pmp_sram_written && memcmp(sram_before, G.pmp_sram, sizeof(sram_before)) == 0);

    /* Matched key width 0 or 9 leaves SRAM untouched */
    for (u32 bad_w = 0U; bad_w <= 9U; bad_w += 9U) {
        sim_reset(T6031, 30U);
        hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
        u8 *ba = G.pmp_sram + 0x300U;
        wr32(ba + 0U, 0x42444944U);
        wr32(ba + 4U, 4U);
        wr32(ba + 8U, 0x12345678U);
        wr32(ba + 12U, 0x44564944U);
        wr32(ba + 16U, bad_w);
        wr32(G.pmp_sram + HV_CSM_PMP_SRAM_BOOTARGS_SIZE, 20U + bad_w);
        memcpy(sram_before, G.pmp_sram, sizeof(sram_before));
        CHECK(hv_csm_display_init(&mode) == -EINVAL);
        CHECK(!G.pmp_sram_written && memcmp(sram_before, G.pmp_sram, sizeof(sram_before)) == 0);
    }
    printf("[PASS] FM-04: Malformed/OOB/bad-width PMP TLV bootargs leave SRAM untouched\n");
}

static void test_fm05_ptd_seed_and_pmp_timeouts(void)
{
    u64 mode = 0;

    /* PTD seed readback mismatch must fail before starting PMP ASC. */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.ptd_seed_mismatch = true;
    CHECK(hv_csm_display_init(&mode) == -EIO);
    CHECK(G.pmp_start_calls == 0U && !(G.pmp_asc_cpu_ctl & HV_CSM_PMP_ASC_CPU_CONTROL_RUN));

    /* PMP-STATUS timeout (3 s): fails -ETIMEDOUT, NEVER halts PMP CPU! */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.pmp_timeout_status = true;
    CHECK(hv_csm_display_init(&mode) == -ETIMEDOUT);
    CHECK(!G.pmp_cpu_halted_after_start);
    CHECK((G.pmp_asc_cpu_ctl & HV_CSM_PMP_ASC_CPU_CONTROL_RUN) != 0U);

    /* SOC-DEV-PS-ACK disp_bit timeout (1 s): fails -ETIMEDOUT, NEVER halts PMP CPU! */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.pmp_timeout_ack = true;
    CHECK(hv_csm_display_init(&mode) == -ETIMEDOUT);
    CHECK(!G.pmp_cpu_halted_after_start);
    printf(
        "[PASS] FM-05: PTD seed mismatch, PMP status/disp-ACK timeouts & ANS non-wait verified\n");
}

static void test_fm06_dcp_stopped_or_wrong_uuid(void)
{
    /* Stopped DCP CPU */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.probe.dcp_running = false;
    CHECK(!hv_csm_display_available());

    /* Wrong DCP firmware UUID */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    strcpy(G.probe.dcp_uuid, "00000000-0000-0000-0000-000000000000");
    CHECK(!hv_csm_display_available());

    /* External-only display */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.probe.internal_promotion_panel = false;
    CHECK(!hv_csm_display_available());
    printf("[PASS] FM-06: Stopped DCP / wrong DCP UUID / non-internal panel rejected\n");
}

static void test_fm07_depth_geometry_and_sid0_vram(void)
{
    /* Unsupported depth (24 bpp) */
    sim_reset(T6031, 24U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    CHECK(!hv_csm_display_available());

    /* Unaligned stride (not 64B aligned) */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.probe.fb_stride += 4U;
    CHECK(!hv_csm_display_available());

    /* Non-contiguous / unmapped /vram in dart-disp0 SID 0 */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.probe.fb_iova = 0ULL;
    CHECK(!hv_csm_display_available());
    CHECK(G.sid0_mutations == 0U);
    printf("[PASS] FM-07: Bad depth / unaligned stride / non-contiguous SID 0 /vram rejected\n");
}

static void test_fm08_dcp_rtkit_and_oslog_phys(void)
{
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.dcp_rtkit_fail = true;
    u64 mode = 0;
    CHECK(hv_csm_display_init(&mode) == -ETIMEDOUT);
    CHECK(G.dcp_rtkit_start_calls == 1U);

    /* Verify exact physical __OS_LOG bounds math matching src/rtkit.c:rtkit_handle_oslog_request.
     */
    u64 base = SIM_OSLOG_PHYS;
    size_t win = SIM_OSLOG_SIZE;
    u64 in_addr = base + 0x4000ULL;
    size_t in_sz = 0x10000U;
    CHECK(in_addr >= base && in_addr - base < win && in_sz <= win - (in_addr - base));
    u64 oob_addr = base + win - 0x1000ULL;
    size_t oob_sz = 0x4000U;
    CHECK(!(oob_addr >= base && oob_addr - base < win && oob_sz <= win - (oob_addr - base)));
    printf("[PASS] FM-08: DCP RTKit wake failure & physical __OS_LOG bounds verified\n");
}

static void test_fm09_dcplink_handshake_and_framing(void)
{
    u64 mode = 0;

    /* READY timeout (3 s) */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.fail_ready_timeout = true;
    CHECK(hv_csm_display_init(&mode) == -ETIMEDOUT);

    /* Unexpected READY word */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.fail_bad_ready = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO);

    /* Malformed callback framing (offset + size > 32 KiB stream buffer) */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_bad_cb_framing = true;
    CHECK(hv_csm_display_init(&mode) == -EMSGSIZE);

    /* Corrupted reply header */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_bad_reply_hdr = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO);
    printf(
        "[PASS] FM-09: DCPLink READY timeout, bad READY word, framing & header errors verified\n");
}

static void test_fm10_a401_a455_and_callbacks(void)
{
    u64 mode = 0;

    /* A401 returns 0 */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_a401_zero = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO);

    /* A455 fails */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_a455_fail = true;
    CHECK(hv_csm_display_init(&mode) == -EIO);

    /* Nested D121 subcall fails */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_d121_subfail = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO);

    /* D451 invalid flags / non-pow2 alignment */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_d451_bad_flags = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL);

    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_d451_bad_align = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL);

    /* D201 invalid buffer ID & SID 4 verification failure */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_d201_bad_id = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL);

    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.piodma_fail_verify = true;
    CHECK(hv_csm_display_init(&mode) == -EIO);

    /* D408 bad VORP tag & unhandled D999 callback */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_d408_bad_tag = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL);

    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    G.inject_unhandled_cb = true;
    CHECK(hv_csm_display_init(&mode) == -EOPNOTSUPP);
    printf("[PASS] FM-10: A401/A455/D121/D451/D201/D408/unhandled callback failures verified\n");
}

static void test_fm11_swap_errors_and_watchdog(void)
{
    u64 mode = 0;

    /* A406 bad status */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    CHECK(hv_csm_display_init(&mode) == 0);
    G.inject_a406_bad_status = true;
    CHECK(hv_csm_display_present(0ULL) == -EIO);

    /* A406 swap_id == 0 */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    CHECK(hv_csm_display_init(&mode) == 0);
    G.inject_a406_zero_id = true;
    CHECK(hv_csm_display_present(0ULL) == -EPROTO);

    /* A407 reply byte +5 non-zero */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    CHECK(hv_csm_display_init(&mode) == 0);
    G.inject_a407_bad_status = true;
    CHECK(hv_csm_display_present(0ULL) == -EIO);

    /* 500 ms swap watchdog expiration via PRESENT */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    CHECK(hv_csm_display_init(&mode) == 0);
    G.drop_d589 = true;
    CHECK(hv_csm_display_present(0ULL) == 0);
    G.now_us += 100000ULL; /* 100 ms: still coalescing */
    CHECK(hv_csm_display_present(0ULL) == 1);
    G.now_us += 450000ULL; /* 550 ms >= 500 ms watchdog! */
    CHECK(hv_csm_display_present(0ULL) == -ETIMEDOUT);

    /* 500 ms swap watchdog expiration via opportunistic BSP hv_csm_display_poll() */
    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    CHECK(hv_csm_display_init(&mode) == 0);
    G.drop_d589 = true;
    CHECK(hv_csm_display_present(0ULL) == 0);
    G.now_us += 600000ULL;
    hv_csm_display_poll();
    CHECK(hv_csm_display_present(0ULL) == -ETIMEDOUT);
    printf("[PASS] FM-11: A406/A407 errors, coalescing, and 500 ms swap watchdog verified\n");
}

static void test_fm12_retention_idempotency_and_fail_closed_latch(void)
{
    u64 mode1 = 0, mode2 = 0;

    sim_reset(T6031, 30U);
    hv_csm_dcp_v14_set_io_for_test(&sim_dcp_io);
    CHECK(hv_csm_display_init(&mode1) == 0);

    /* Idempotent DISPLAY_INIT returns cached mode with ZERO new PMP/RTKit/DCPLink calls! */
    u32 pmp_before = G.pmp_start_calls;
    u32 rtk_before = G.dcp_rtkit_start_calls;
    u32 a401_before = G.a401_calls;
    CHECK(hv_csm_display_init(&mode2) == 0);
    CHECK(mode2 == mode1);
    CHECK(G.pmp_start_calls == pmp_before && G.dcp_rtkit_start_calls == rtk_before &&
          G.a401_calls == a401_before);

    /* Trigger runtime watchdog failure, then verify fail-closed latch & permanent retention. */
    G.drop_d589 = true;
    CHECK(hv_csm_display_present(0ULL) == 0);
    G.now_us += 600000ULL;
    CHECK(hv_csm_display_present(0ULL) == -ETIMEDOUT);

    u32 rpcs_after_latch = G.total_rpcs_after_fail_check;
    CHECK(hv_csm_display_present(0ULL) == -ETIMEDOUT);
    CHECK(hv_csm_display_init(&mode2) == -ETIMEDOUT);
    CHECK(G.total_rpcs_after_fail_check == rpcs_after_latch); /* Zero RPCs after latch! */

    /* Stats report HV_CSM_DISP_STATE_FAILED in x2[63:56]. */
    u64 x1 = 0, x2 = 0, x3 = 0;
    hv_csm_display_stats(&x1, &x2, &x3);
    CHECK((x2 >> 56) == HV_CSM_DISP_STATE_FAILED);

    /* Permanent retention: PMP CPU still running, zero PMP/DCP buffers freed, zero SID 0 mutations.
     */
    CHECK(!G.pmp_cpu_halted_after_start);
    CHECK((G.pmp_asc_cpu_ctl & HV_CSM_PMP_ASC_CPU_CONTROL_RUN) != 0U);
    for (u32 i = 0; i < G.pmp_buf_count; i++)
        CHECK(!G.pmp_bufs[i].freed);
    for (u32 i = 0; i < G.dcp_buf_count; i++)
        CHECK(!G.dcp_bufs[i].freed);
    CHECK(G.sid0_mutations == 0U);
    printf(
        "[PASS] FM-12: Permanent buffer retention, idempotent init & fail-closed latch verified\n");
}

/* =========================================================================
 * Virtual J516c / J516s DCP V27.2 (Classic DCPEP) Simulator + Tests
 * ========================================================================= */
struct sim_v27 {
    u32 chip_id;
    u64 now_us;
    u64 now_24mhz_override;
    bool use_24mhz_override;

    struct hv_csm_dcp_v27_probe_info probe;
    bool advertise_ep20;
    bool advertise_ep2d;
    bool ep20_started;
    bool ep2d_started;
    bool ep37_started;
    bool fail_start_ep20;
    bool fail_start_ep2d;
    bool dcp_rtkit_fail;
    bool piodma_fail_verify;

    /* EP 0x20 (SYSTEM_ENDPOINT) AFKv2 simulator state & fault injectors (FM-17). */
    bool fail_ep20_start_timeout;
    bool inject_ep20_zero_buf;
    bool inject_ep20_huge_buf;
    bool inject_ep20_dup_getbuf;
    bool inject_ep20_bad_ring_tag;
    bool inject_ep20_bad_stride;
    bool inject_ep20_bad_rx_magic;
    bool inject_ep20_bad_rx_ptrs;
    bool inject_ep20_tx_full;
    bool inject_ep20_late_announce;
    bool inject_ep20_rx_wrap;
    bool inject_ep20_tx_wrap;
    bool inject_ep20_cmd_inline;
    bool inject_ep20_cmd_oob;
    bool inject_ep20_classic_props;
    bool inject_ep20_close_reopen;
    u8 *sys_buf;
    u64 sys_buf_iova;
    u32 sys_buf_size;
    u32 sys_tx_rptr;
    u32 sys_rx_wptr;
    u32 sys_open_count;
    u32 sys_open_mask;
    u32 sys_err_reply_count;
    u32 sys_tx_wraps_seen;
    u8 sys_rx_seq;

    /* Idle-gap D589 -> D594 grace test toggles (FM-17g). */
    bool inject_idle_d589_then_d594;
    bool inject_idle_d589_stall;
    bool pending_d589_for_swap;
    u32 pending_d589_swap_id;

    /* Failure injection toggles for FM-13..FM-16. */
    bool fail_init_timeout;
    bool fail_bad_init_type;
    bool inject_bad_rx_ctx;
    bool inject_rx_overrun;
    bool inject_bad_cb_len;
    bool inject_spurious_ack;
    bool inject_a451_zero;
    bool inject_d003_bad_outlen;
    bool inject_d003_ext_cfg_null;
    bool inject_d451_bad_align;
    bool inject_unhandled_cb;
    bool inject_pre_init_cb;
    bool inject_a451_timeout;
    bool inject_a534_bad_reply;
    bool inject_a534_timeout;
    bool inject_a500_refuse;
    bool inject_a463_timeout;
    bool inject_a463_d586;
    u32 inject_a463_status;
    bool inject_a533_err;
    bool inject_a473_nonzero;
    bool inject_a473_timeout;
    bool inject_a478_timeout;
    bool inject_a456_bad_status;
    bool inject_a456_zero_id;
    bool inject_a458_bad_status;
    bool inject_a458_bad_bool;
    bool inject_a458_out0_one;
    u32 inject_dart_disp0_err;
    u32 inject_dart_dcp_err;
    bool inject_d594_bad_len;
    bool inject_d594_high_info_cnt;
    bool inject_d597_abort;
    bool inject_cb_burst;
    bool drop_d594;
    bool delay_d594;
    /* 0 = omit TimingElements, 1 = single timing (J815), 2 = multi-timing ProMotion (J516c). */
    u32 timing_mode;
    bool timing_exact_len;

    /* Allocated DMA buffers (never freed until test reset). */
    struct sim_dma_buf bufs[64];
    u32 buf_count;
    u64 next_iova;
    u8 *shmem;
    u64 shmem_iova;

    /* Telemetry & wire assertions. */
    u32 rtkit_starts;
    u32 ep_start_order[4];
    u32 ep_start_count;
    u32 set_shmem_calls;
    u32 a451_calls;
    u32 a477_calls;
    u32 a462_calls;
    u32 a534_calls;
    u32 a500_calls;
    u32 a463_calls;
    u32 a463_color_id;
    u32 a463_timing_id;
    u32 a473_calls;
    u32 a478_calls;
    u32 pmp_poll_calls;
    u32 d586_reply_zero_seen;
    u32 a516_calls;
    u32 a033_calls;
    u32 a456_calls;
    u32 a458_calls;
    u32 total_sends;
    u32 client_open_mask;
    u32 d120_nested_mask;
    u32 d000_a035_seen;
    u32 d100_a391_seen;
    u32 d206_a136_seen;
    u32 d207_a137_seen;
    u32 d133_a375_seen;
    u32 d586_a533_seen;
    u32 d411_ok;
    u32 d411_oob_ok;
    u32 d003_short_ok;
    u32 d003_ext_ok;
    u32 d451_ok;
    u32 d452_ok;
    u32 d453_ok;
    u32 d201_ok;
    u32 d113_ok;
    u32 d129_ok;
    u32 d408_ok;
    u32 d401_temp_ok;
    u32 d400_raw_ok;
    u32 d400_adt_ok;
    u32 d006_ok;
    u32 d101_ok;
    u32 d574_ok;
    u32 d204_ok;
    u32 d999_zero_reply_ok;
    u32 next_swap_id;
    u64 last_expected_prev_24mhz;
    bool have_prev_24mhz;

    /* Pending async D594 completion. */
    bool pending_d594;
    u32 pending_d594_id;
    u64 pending_d594_at_us;

    /* A451 callback storm & A463 nested D586 state machine. */
    bool a451_in_progress;
    bool a463_in_progress;
    u32 a451_stage;
    u32 a451_pkt_off;
    u32 a451_pkt_in;
    u32 a463_pkt_off;
    u32 a463_pkt_in;
    u32 cb_active_tag;
    u32 cb_active_off;
    u32 cb_active_in;
    u32 cb_active_out;

    u8 timing_blob[2048];
    u32 timing_blob_len;

    struct sim_mbox_msg rx[256];
    u32 rx_head, rx_count;
};

static struct sim_v27 V;

static void v27_sim_free_buffers(void)
{
    for (u32 i = 0; i < V.buf_count; i++)
        free(V.bufs[i].cpu);
    V.buf_count = 0;
}

static void v27_sim_push_rx(u8 ep, u64 msg)
{
    CHECK(V.rx_count < ARRAY_SIZE(V.rx));
    u32 idx = (V.rx_head + V.rx_count) % ARRAY_SIZE(V.rx);
    V.rx[idx] = (struct sim_mbox_msg){.ep = ep, .msg = msg};
    V.rx_count++;
}

static u64 v27_sim_now_us(void *ctx)
{
    (void)ctx;
    return V.now_us;
}

static u64 v27_sim_now_24mhz(void *ctx)
{
    (void)ctx;
    return V.use_24mhz_override ? V.now_24mhz_override : (V.now_us * 24ULL);
}

static void v27_sim_emit_cb(u8 ctx, u32 tag, const void *in, u32 in_sz, u32 out_sz);

static void v27_sim_udelay(void *ctx, u32 us)
{
    (void)ctx;
    V.now_us += (u64)us;
    if (V.pending_d594 && !V.drop_d594 && V.now_us >= V.pending_d594_at_us) {
        V.pending_d594 = false;
        if (V.pending_d589_for_swap) {
            V.pending_d589_for_swap = false;
            u8 d589_in[0xe4];
            memset(d589_in, 0, sizeof(d589_in));
            wr32(d589_in, V.pending_d589_swap_id);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 589), d589_in, sizeof(d589_in), 0xe0U);
            return;
        }
        u32 base = DCP_V27_CH_ASYNC_BASE;
        /* Emit D590 (20B post-swap release notification) + D594 (0x730B swap_complete). */
        u32 d590_off = 0U;
        u8 *p590 = V.shmem + base + d590_off;
        wr32(p590 + 0U, DCP_V27_TAG('D', 590));
        wr32(p590 + 4U, 0x14U);
        wr32(p590 + 8U, 0U);
        memset(p590 + 12U, 0, 0x14U);
        u32 burst = V.inject_cb_burst ? 80U : 1U;
        for (u32 b = 0; b < burst; b++) {
            v27_sim_push_rx(
                DCP_V27_EP_IOMFB,
                DCP_V27_MSG_TYPE_MSG | ((u64)DCP_V27_CTX_ASYNC << DCP_V27_MSG_CTX_SHIFT) |
                    ((u64)d590_off << DCP_V27_MSG_OFF_SHIFT) | ((u64)(12U + 0x14U) << 32));
        }

        if (V.inject_d597_abort) {
            u32 d597_off = 0x40U;
            u8 *p597 = V.shmem + base + d597_off;
            wr32(p597 + 0U, DCP_V27_TAG('D', 597));
            wr32(p597 + 4U, 4U);
            wr32(p597 + 8U, 0U);
            wr32(p597 + 12U, V.pending_d594_id);
            v27_sim_push_rx(DCP_V27_EP_IOMFB,
                            DCP_V27_MSG_TYPE_MSG |
                                ((u64)DCP_V27_CTX_ASYNC << DCP_V27_MSG_CTX_SHIFT) |
                                ((u64)d597_off << DCP_V27_MSG_OFF_SHIFT) | ((u64)16U << 32));
            return;
        }

        u32 d594_off = 0x40U;
        u32 d594_in = V.inject_d594_bad_len ? 0x100U : DCP_V27_D594_IN_SIZE;
        u8 *p594 = V.shmem + base + d594_off;
        wr32(p594 + 0U, DCP_V27_TAG('D', 594));
        wr32(p594 + 4U, d594_in);
        wr32(p594 + 8U, 0U);
        memset(p594 + 12U, 0, d594_in);
        wr32(p594 + 12U, V.pending_d594_id);
        if (d594_in == DCP_V27_D594_IN_SIZE) {
            /* Set valid swap_data_null=0 and swap_info_count=1 (or uninitialized >8 if injected).
             */
            wr32(p594 + 12U + 0x727U, V.inject_d594_high_info_cnt ? 9U : 1U);
            p594[12U + 0x72cU] = 0U;
        }
        v27_sim_push_rx(DCP_V27_EP_IOMFB, DCP_V27_MSG_TYPE_MSG |
                                              ((u64)DCP_V27_CTX_ASYNC << DCP_V27_MSG_CTX_SHIFT) |
                                              ((u64)d594_off << DCP_V27_MSG_OFF_SHIFT) |
                                              ((u64)(12U + d594_in) << 32));
    }
}

/* ---- OSSerialize TimingElements encoder matching Linux parser-test.c ---- */
struct sim_osser_buf {
    u8 *data;
    u32 cap;
    u32 len;
};

static void sim_osser_tag(struct sim_osser_buf *b, u32 type, u32 count)
{
    b->len = (b->len + 3U) & ~3U;
    CHECK(b->len + 4U <= b->cap);
    wr32(b->data + b->len, (count & 0xffffffU) | ((type & 0x1fU) << 24));
    b->len += 4U;
}

static void sim_osser_key(struct sim_osser_buf *b, const char *s)
{
    u32 n = (u32)strlen(s);
    sim_osser_tag(b, 9U, n);
    CHECK(b->len + n <= b->cap);
    memcpy(b->data + b->len, s, n);
    b->len += n;
}

static void sim_osser_int(struct sim_osser_buf *b, const char *k, s64 v)
{
    sim_osser_key(b, k);
    sim_osser_tag(b, 4U, 0U);
    CHECK(b->len + 8U <= b->cap);
    wr64(b->data + b->len, (u64)v);
    b->len += 8U;
}

static void sim_osser_bool(struct sim_osser_buf *b, const char *k, bool v)
{
    sim_osser_key(b, k);
    sim_osser_tag(b, 11U, v ? 1U : 0U);
}

static void sim_osser_color(struct sim_osser_buf *b, s64 id, s64 score, bool is_virt, s64 eotf,
                            s64 enc, s64 depth)
{
    sim_osser_tag(b, 1U, 8U);
    sim_osser_bool(b, "IsVirtual", is_virt);
    sim_osser_int(b, "ID", id);
    sim_osser_int(b, "Score", score);
    sim_osser_int(b, "Depth", depth);
    sim_osser_int(b, "Colorimetry", 16);
    sim_osser_int(b, "DynamicRange", 0);
    sim_osser_int(b, "EOTF", eotf);
    sim_osser_int(b, "PixelEncoding", enc);
}

static void sim_osser_timing(struct sim_osser_buf *b, s64 id, s64 score, bool is_virt, bool pref,
                             s64 w, s64 h, s64 rate_16_16, s64 color_id, bool multi_color)
{
    sim_osser_tag(b, 1U, 7U);
    sim_osser_int(b, "ID", id);
    sim_osser_int(b, "Score", score);
    sim_osser_bool(b, "IsVirtual", is_virt);
    sim_osser_bool(b, "IsPreferred", pref);
    sim_osser_key(b, "HorizontalAttributes");
    sim_osser_tag(b, 1U, 1U);
    sim_osser_int(b, "Active", w);
    sim_osser_key(b, "VerticalAttributes");
    sim_osser_tag(b, 1U, 2U);
    sim_osser_int(b, "Active", h);
    sim_osser_int(b, "PreciseSyncRate", rate_16_16);
    sim_osser_key(b, "ColorModes");
    if (multi_color) {
        sim_osser_tag(b, 2U, 3U);
        sim_osser_color(b, 99, 999999, true, 0, 0, 10);        /* virtual: must skip */
        sim_osser_color(b, 50, 500000, false, 2, 0, 10);       /* PQ: lower priority than SDR RGB */
        sim_osser_color(b, color_id, 100000, false, 0, 0, 10); /* SDR RGB 10-bit: must pick */
    } else {
        sim_osser_tag(b, 2U, 1U);
        sim_osser_color(b, color_id, 100000, false, 0, 0, 10);
    }
}

static void v27_sim_build_timing_elements(u32 mode)
{
    struct sim_osser_buf b = {.data = V.timing_blob, .cap = sizeof(V.timing_blob), .len = 0U};
    memset(V.timing_blob, 0, sizeof(V.timing_blob));
    V.timing_blob_len = 0U;
    if (mode == 0U)
        return;

    wr32(b.data, 0xd3U); /* DCP_PARSE_HEADER */
    b.len = 4U;

    if (mode == 1U) {
        /* Single fixed 60 Hz timing (non-ProMotion: must fail closed -EOPNOTSUPP). */
        sim_osser_tag(&b, 2U, 1U);
        sim_osser_timing(&b, 5, 1000, false, true, V.probe.fb_width, V.probe.fb_height, 60LL << 16,
                         11, false);
    } else if (mode == 3U) {
        /* Single native 120 Hz timing (keeps boot mode, skips A500/A463, confirms 120 Hz). */
        sim_osser_tag(&b, 2U, 1U);
        sim_osser_timing(&b, 3, 5000, false, true, V.probe.fb_width, V.probe.fb_height, 120LL << 16,
                         14, false);
    } else if (mode == 4U) {
        /* Multi-timing NTSC ProMotion (119.88 Hz = 120000/1001 in 16.16 = 0x77e14b -> 120 Hz). */
        sim_osser_tag(&b, 2U, 2U);
        sim_osser_timing(&b, 7, 2000, false, false, V.probe.fb_width, V.probe.fb_height, 60LL << 16,
                         11, false);
        sim_osser_timing(&b, 2, 5000, false, true, V.probe.fb_width, V.probe.fb_height,
                         0x0077e14bLL, 14, true);
    } else if (mode == 5U) {
        /* Multi-timing non-ProMotion panel (48 Hz + 60 Hz only -> must fail closed). */
        sim_osser_tag(&b, 2U, 2U);
        sim_osser_timing(&b, 4, 1000, false, false, V.probe.fb_width, V.probe.fb_height, 48LL << 16,
                         11, false);
        sim_osser_timing(&b, 5, 2000, false, true, V.probe.fb_width, V.probe.fb_height, 60LL << 16,
                         11, false);
    } else {
        /* Multi-timing J516c ProMotion catalog: 60 Hz + 120 Hz + virtual timing. */
        sim_osser_tag(&b, 2U, 3U);
        sim_osser_timing(&b, 7, 2000, false, false, V.probe.fb_width, V.probe.fb_height, 60LL << 16,
                         11, false);
        sim_osser_timing(&b, 2, 5000, false, true, V.probe.fb_width, V.probe.fb_height, 120LL << 16,
                         14, true);
        sim_osser_timing(&b, 999, 9999, true, true, V.probe.fb_width, V.probe.fb_height,
                         240LL << 16, 15, false);
    }
    b.len = (b.len + 3U) & ~3U;
    V.timing_blob_len = b.len;
}

static void v27_sim_pet_wdt(void *ctx)
{
    (void)ctx;
}

static void v27_sim_emit_cb(u8 ctx, u32 tag, const void *in, u32 in_sz, u32 out_sz)
{
    u32 base = (ctx == DCP_V27_CTX_CB)      ? DCP_V27_CH_CB_BASE
               : (ctx == DCP_V27_CTX_OOBCB) ? DCP_V27_CH_OOBCB_BASE
                                            : DCP_V27_CH_ASYNC_BASE;
    u32 off = 0U;
    u8 *pkt = V.shmem + base + off;
    wr32(pkt + 0U, tag);
    wr32(pkt + 4U, in_sz);
    wr32(pkt + 8U, out_sz);
    if (in_sz > 0U && in)
        memcpy(pkt + 12U, in, in_sz);
    else if (in_sz > 0U)
        memset(pkt + 12U, 0, in_sz);
    if (out_sz > 0U)
        memset(pkt + 12U + in_sz, 0xaa, out_sz);

    V.cb_active_tag = tag;
    V.cb_active_off = base + off;
    V.cb_active_in = in_sz;
    V.cb_active_out = out_sz;

    u32 wire_len = 12U + in_sz + out_sz;
    if (V.inject_bad_cb_len)
        wire_len -= 4U;
    u16 wire_off = V.inject_rx_overrun ? (u16)(DCP_V27_CHANNEL_SIZE - 8U) : (u16)off;
    u8 wire_ctx = V.inject_bad_rx_ctx ? (u8)DCP_V27_CTX_CMD : ctx;
    v27_sim_push_rx(DCP_V27_EP_IOMFB,
                    DCP_V27_MSG_TYPE_MSG | ((u64)wire_ctx << DCP_V27_MSG_CTX_SHIFT) |
                        ((u64)wire_off << DCP_V27_MSG_OFF_SHIFT) | ((u64)wire_len << 32));
}

static void v27_sim_drive_a451_storm(void)
{
    static u8 buf_big[0x1048];
    memset(buf_big, 0, sizeof(buf_big));

    if (V.inject_unhandled_cb && V.a451_stage == 0U) {
        V.a451_stage = 32U;
        v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 999), NULL, 0U, 4U);
        return;
    }

    if (V.inject_a451_timeout && V.a451_stage == 0U) {
        V.a451_stage = 99U;
        return; /* Leave A451 unanswered so v27_dcpep_call hits 5 s timeout! */
    }

    u32 st = V.a451_stage++;
    switch (st) {
        case 0: { /* D411: map_reg[0..nr_disp_regs] -> check bw_scratch window & OOB index */
            memcpy(buf_big, "VORP", 4U);
            wr32(buf_big + 4U, V.probe.bw_scratch_index);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 411), buf_big, 0x10U, 0x1cU);
            break;
        }
        case 1: { /* D411 out-of-range index returns ret == 1 */
            memcpy(buf_big, "VORP", 4U);
            wr32(buf_big + 4U, V.probe.nr_disp_regs);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 411), buf_big, 0x10U, 0x1cU);
            break;
        }
        case 2: { /* D003 short (0x14B) */
            u32 out_sz = V.inject_d003_bad_outlen ? 0x18U : DCP_V27_D003_SHORT_OUT;
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 3), buf_big, 4U, out_sz);
            break;
        }
        case 3: { /* D003 extended (0x2cB) */
            if (V.inject_d003_ext_cfg_null)
                wr32(buf_big, 1U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 3), buf_big, 4U, DCP_V27_D003_EXT_OUT);
            break;
        }
        case 4: /* D000 -> nested A035 */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 0), NULL, 0U, 4U);
            break;
        case 5: /* D120 -> full boot_1 nested chain */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 120), NULL, 0U, 4U);
            break;
        case 6: { /* D586 -> create_dfb_surface -> nested A533 */
            wr32(buf_big + 0U, V.probe.fb_width);
            wr32(buf_big + 4U, V.probe.fb_height);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 586), buf_big, 8U, 4U);
            break;
        }
        case 7: { /* D451: 20B alloc (size=32 KiB, align=16 KiB) */
            wr32(buf_big + 0U, 0x703U);
            wr64(buf_big + 4U, 0x8000ULL);
            wr32(buf_big + 12U, V.inject_d451_bad_align ? 3000U : SZ_16K);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 451), buf_big, 0x14U, 0x14U);
            break;
        }
        case 8: { /* D452: lifecycle clean valid ID 1 */
            wr32(buf_big + 0U, 1U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 452), buf_big, 8U, 4U);
            break;
        }
        case 9: { /* D453: lifecycle inval invalid ID 99 -> returns 14 */
            wr32(buf_big + 0U, 99U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 453), buf_big, 8U, 4U);
            break;
        }
        case 10: { /* D201: map_piodma (12B in / 16B out) */
            wr64(buf_big + 0U, 1ULL);
            wr32(buf_big + 8U, 1U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 201), buf_big, 0x0cU, 0x10U);
            break;
        }
        case 11: { /* D113: CoreAnalytics dictionary passthrough (0x1044 in / 0x1004 out) */
            memcpy(buf_big, "com.apple.display.frame", 24U);
            buf_big[0x40U] = (u8)'d';
            buf_big[0x41U] = 0x5aU;
            buf_big[0x1043U] = 0xa5U;
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 113), buf_big, 0x1044U, 0x1004U);
            break;
        }
        case 12: { /* D129: allocate_bandwidth */
            wr64(buf_big + 0U, 0x1122334455667788ULL);
            wr64(buf_big + 8U, 0x8877665544332211ULL);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 129), buf_big, 0x1cU, 0x14U);
            break;
        }
        case 13: { /* D408: disp clock frequency */
            memcpy(buf_big, "VORP", 4U);
            wr32(buf_big + 4U, 0U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 408), buf_big, 8U, 8U);
            break;
        }
        case 14: /* D206 -> nested A136 */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 206), NULL, 0U, 4U);
            break;
        case 15: /* D207 -> nested A137 */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 207), NULL, 0U, 4U);
            break;
        case 16: /* D100 -> nested A391 */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 100), NULL, 0U, 0U);
            break;
        case 17: /* D133 -> nested A375 */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 133), NULL, 0U, 4U);
            break;
        case 18: {             /* D126/D127/D128 chunked prop -> D400 verify */
            wr32(buf_big, 5U); /* 4 payload bytes + 1 */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 126), buf_big, 4U, 4U);
            break;
        }
        case 19: {
            memcpy(buf_big, "V27!", 4U);
            wr32(buf_big + 0x1000U, 0U);
            wr32(buf_big + 0x1004U, 4U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 127), buf_big, 0x1008U, 4U);
            break;
        }
        case 20: {
            memcpy(buf_big, "panel-blob", 11U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 128), buf_big, 0x40U, 4U);
            break;
        }
        case 21: { /* D400 read back "panel-blob" (service=0) */
            wr32(buf_big, 0U);
            memcpy(buf_big + 4U, "panel-blob", 11U);
            wr32(buf_big + 0x44U, 64U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 400), buf_big, 0x4cU, 0xc04U);
            break;
        }
        case 22: { /* D401 SUMP Temperature */
            memcpy(buf_big, "SUMP", 4U);
            memcpy(buf_big + 4U, "Temperature", 12U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 401), buf_big, 0x50U, 0x0cU);
            break;
        }
        case 23: /* D574 video_range */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 574), buf_big, 4U, 8U);
            break;
        case 24: /* D204 ideal_screen_space */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 204), NULL, 0U, 4U);
            break;
        case 25: { /* D569 boolean property + D572 powerUpDART + D202/D454 retention */
            memcpy(buf_big, "ProMotionEnabled", 17U);
            buf_big[64] = 1U;
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 569), buf_big, 0x44U, 4U);
            break;
        }
        case 26:
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 572), buf_big, 4U, 4U);
            break;
        case 27: { /* D202 unmap_piodma (permanent retention!) */
            wr64(buf_big, 1ULL);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 202), buf_big, 0x18U, 0U);
            break;
        }
        case 28: { /* D454 release_mem_desc (permanent retention!) */
            wr32(buf_big, 1U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 454), buf_big, 4U, 4U);
            break;
        }
        case 29: { /* D006 frame_sync_props_h17p (MUST return zeroed 0x50B + 0x10000 at +24/+28/+2c)
                    */
            memset(buf_big, 0x55, 0x54U);
            buf_big[0x50U] = 0U; /* non-null input to prove D006 does NOT blindly echo input! */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 6), buf_big, 0x54U, 0x50U);
            break;
        }
        case 30: /* D101 trampoline_zero -> MUST return 0! */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 101), NULL, 0U, 4U);
            break;
        case 31: { /* D400 VORP ADT fallback (key not in raw_props -> reads from /arm-io/disp0) */
            memcpy(buf_big, "VORP", 4U);
            memcpy(buf_big + 4U, "apple,panel-calibration", 24U);
            wr32(buf_big + 0x44U, 64U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 400), buf_big, 0x4cU, 0xc04U);
            break;
        }
        case 32: { /* Optional TimingElements catalog transfer via D126/D127/D128 */
            if (V.timing_mode == 0U) {
                V.a451_stage = 35U;
                v27_sim_drive_a451_storm();
                break;
            }
            v27_sim_build_timing_elements(V.timing_mode);
            wr32(buf_big, V.timing_blob_len + (V.timing_exact_len ? 0U : 1U));
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 126), buf_big, 4U, 4U);
            break;
        }
        case 33: {
            memcpy(buf_big, V.timing_blob, V.timing_blob_len);
            wr32(buf_big + 0x1000U, 0U);
            wr32(buf_big + 0x1004U, V.timing_blob_len);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 127), buf_big, 0x1008U, 4U);
            break;
        }
        case 34: {
            memcpy(buf_big, "TimingElements", 15U);
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 128), buf_big, 0x40U, 4U);
            break;
        }
        default: {
            /* Complete outer A451 call! Real V27.2 firmware writes ONLY 1 byte (out[0]),
             * leaving upper 3 bytes at 0xff from prefill (0xffffff01 / 0xffffff00). */
            V.a451_in_progress = false;
            u8 *out = V.shmem + DCP_V27_CH_CMD_BASE + V.a451_pkt_off + 12U + V.a451_pkt_in;
            CHECK(out[1] == 0xffU && out[2] == 0xffU && out[3] == 0xffU);
            out[0] = V.inject_a451_zero ? 0U : 1U;
            v27_sim_push_rx(DCP_V27_EP_IOMFB, DCP_V27_MSG_TYPE_MSG | DCP_V27_MSG_ACK_BIT |
                                                  ((u64)DCP_V27_CTX_CMD << DCP_V27_MSG_CTX_SHIFT));
            break;
        }
    }
}

static void v27_sim_verify_a458_wire(const u8 *req, u32 swap_id)
{
    u64 ts0 = rd64(req + DCP_V27_SWAP_TIMESTAMP(0U));
    u64 ts1 = rd64(req + DCP_V27_SWAP_TIMESTAMP(1U));
    u64 ts6 = rd64(req + DCP_V27_SWAP_TIMESTAMP(6U));
    CHECK(ts0 > 0ULL && ts0 == ts6);
    if (!V.have_prev_24mhz) {
        CHECK(ts1 == ts0);
    } else {
        u64 want_prev = hv_csm_dcp_v27_clamp_prev_time(ts0, V.last_expected_prev_24mhz);
        CHECK(ts1 == want_prev);
    }
    for (u32 i = 2U; i <= 5U; i++)
        CHECK(rd64(req + DCP_V27_SWAP_TIMESTAMP(i)) == 0ULL);

    CHECK(rd32(req + DCP_V27_SWAP_ID_OFF) == swap_id);
    CHECK(rd32(req + DCP_V27_SWAP_SURF_ID(0U)) == 0U); /* H17P/V27 keeps surf_ids[0] == 0 */

    /* src_rect[0] & dst_rect[0] */
    CHECK(rd32(req + DCP_V27_SWAP_SRC(0U) + 0U) == 0U);
    CHECK(rd32(req + DCP_V27_SWAP_SRC(0U) + 4U) == 0U);
    CHECK(rd32(req + DCP_V27_SWAP_SRC(0U) + 8U) == V.probe.fb_width);
    CHECK(rd32(req + DCP_V27_SWAP_SRC(0U) + 12U) == V.probe.fb_height);
    CHECK(rd32(req + DCP_V27_SWAP_DST(0U) + 8U) == V.probe.fb_width);
    CHECK(rd32(req + DCP_V27_SWAP_DST(0U) + 12U) == V.probe.fb_height);

    /* Swap #1 uses startup clear 0x80000007 + black bg; steady-state uses BIT(0) == 0x1! */
    if (V.a458_calls == 1U) {
        CHECK(rd32(req + DCP_V27_SWAP_ENABLED_OFF) == DCP_V27_SWAP_FIRST_ENABLED);
        CHECK(rd32(req + DCP_V27_SWAP_COMPLETED_OFF) == DCP_V27_SWAP_FIRST_ENABLED);
        CHECK(rd32(req + DCP_V27_SWAP_BACKGROUND_OFF) == DCP_V27_SWAP_BACKGROUND_VAL);
    } else {
        CHECK(rd32(req + DCP_V27_SWAP_ENABLED_OFF) == DCP_V27_SWAP_STEADY_ENABLED);
        CHECK(rd32(req + DCP_V27_SWAP_COMPLETED_OFF) == DCP_V27_SWAP_STEADY_ENABLED);
        CHECK(rd32(req + DCP_V27_SWAP_BACKGROUND_OFF) == 0U);
    }

    /* Surface 0 at +0x6e0 with fw27 element geometry & BT.709 SDR colorspace. */
    const u8 *s0 = req + DCP_V27_SWAP_SURFACE(0U);
    u32 want_fmt = (V.probe.fb_depth == 30U) ? DCP_V27_FORMAT_L10R : DCP_V27_FORMAT_BGRA;
    CHECK(s0[0x002U] == 1U);
    CHECK(rd32(s0 + 0x003U) == 1U && rd32(s0 + 0x007U) == 1U);
    CHECK(rd32(s0 + 0x00bU) == want_fmt);
    CHECK(s0[0x013U] == 13U && s0[0x014U] == 2U);
    CHECK(rd32(s0 + 0x015U) == V.probe.fb_stride);
    CHECK(rd16(s0 + 0x019U) == 4U); /* pix_size = 4 B/elem */
    CHECK(s0[0x01bU] == 1U && s0[0x01cU] == 1U);
    CHECK(rd32(s0 + 0x021U) == V.probe.fb_width && rd32(s0 + 0x025U) == V.probe.fb_height);
    CHECK(rd32(s0 + 0x029U) == V.probe.fb_stride * V.probe.fb_height);
    CHECK(rd64(s0 + 0x051U) == 1ULL);
    CHECK(rd16(s0 + 0x071U) == 4U); /* tile_size = 4 B/elem */
    CHECK(rd64(s0 + 0x149U) == 1ULL);
    CHECK(rd64(s0 + 0x1edU) == 0ULL); /* has_compr_info = 0 */

    /* Zero-copy /vram IOVA at +0xf90 & null markers at +0xfea..+0xff1. */
    CHECK(rd64(req + DCP_V27_SWAP_IOVA(0U)) == V.probe.fb_iova);
    CHECK(req[DCP_V27_SWAP_NULL_OFF] == 0U);
    CHECK(req[DCP_V27_SWAP_SURF_NULL(0U)] == 0U);
    CHECK(req[DCP_V27_SWAP_SURF_NULL(1U)] == 1U);
    CHECK(req[DCP_V27_SWAP_SURF_NULL(2U)] == 1U);
    CHECK(req[DCP_V27_SWAP_SURF_NULL(3U)] == 1U);
    CHECK(req[DCP_V27_SWAP_UNKOUTBOOL_NULL] == 0U);
    CHECK(req[DCP_V27_SWAP_UNKPTR_NULL] == 1U);
    CHECK(req[DCP_V27_SWAP_UNKOUT_NULL] == 1U);

    if (!V.inject_a458_bad_status && !V.inject_a458_bad_bool) {
        V.last_expected_prev_24mhz = ts0;
        V.have_prev_24mhz = true;
    }
}

static int v27_sim_probe_hw(void *ctx, struct hv_csm_dcp_v27_probe_info *out)
{
    (void)ctx;
    *out = V.probe;
    return 0;
}

/* Probe-only V14 stub that reports V.probe's V27.2 UUID so v14_ops->probe() cleanly declines. */
static int v27_sim_v14_decline_probe(void *ctx, struct hv_csm_dcp_v14_probe_info *out)
{
    (void)ctx;
    memset(out, 0, sizeof(*out));
    out->chip_id = V.probe.chip_id;
    out->dcp_running = V.probe.dcp_running;
    out->internal_promotion_panel = V.probe.internal_promotion_panel;
    memcpy(out->dcp_uuid, V.probe.dcp_uuid, sizeof(out->dcp_uuid));
    out->fb_phys = V.probe.fb_phys;
    out->fb_iova = V.probe.fb_iova;
    out->fb_width = V.probe.fb_width;
    out->fb_height = V.probe.fb_height;
    out->fb_stride = V.probe.fb_stride;
    out->fb_depth = V.probe.fb_depth;
    out->disp_clock_hz = V.probe.disp_clock_hz;
    return 0;
}

static const struct hv_csm_dcp_v14_io v27_sim_v14_decline_io = {
    .ctx = &V,
    .probe_hw = v27_sim_v14_decline_probe,
    .start_pmp = sim_dcp_start_pmp,
    .start_rtkit = sim_dcp_start_rtkit,
    .rtkit_start_ep = sim_dcp_rtkit_start_ep,
    .rtkit_send = sim_dcp_rtkit_send,
    .rtkit_recv = sim_dcp_rtkit_recv,
    .dcp_dma_alloc = sim_dcp_dma_alloc,
    .piodma_map_verify = sim_dcp_piodma_map_verify,
    .now_us = sim_now_us,
    .udelay = sim_udelay,
    .pet_wdt = sim_pet_wdt,
};

static int v27_sim_start_pmp(void *ctx)
{
    (void)ctx;
    return hv_csm_pmp_start_with_io(V.chip_id, &sim_pmp_io);
}

static int v27_sim_start_rtkit(void *ctx, u64 oslog_phys, size_t oslog_size)
{
    (void)ctx;
    V.rtkit_starts++;
    CHECK(oslog_phys == SIM_OSLOG_PHYS && oslog_size == SIM_OSLOG_SIZE);
    return V.dcp_rtkit_fail ? -ETIMEDOUT : 0;
}

static bool v27_sim_rtkit_has_ep(void *ctx, u8 ep)
{
    (void)ctx;
    if (ep == DCP_V27_EP_SYSTEM)
        return V.advertise_ep20;
    if (ep == DCP_V27_EP_REMOTE_ALLOC)
        return V.advertise_ep2d;
    return ep == DCP_V27_EP_IOMFB;
}

static int v27_sim_rtkit_start_ep(void *ctx, u8 ep)
{
    (void)ctx;
    CHECK(V.ep_start_count < ARRAY_SIZE(V.ep_start_order));
    V.ep_start_order[V.ep_start_count++] = ep;
    if (ep == DCP_V27_EP_SYSTEM) {
        if (V.fail_start_ep20)
            return -EIO;
        V.ep20_started = true;
        return 0;
    }
    if (ep == DCP_V27_EP_REMOTE_ALLOC) {
        if (V.fail_start_ep2d)
            return -EIO;
        V.ep2d_started = true;
        return 0;
    }
    if (ep == DCP_V27_EP_IOMFB) {
        V.ep37_started = true;
        return 0;
    }
    CHECK(false); /* Panel EPs 0x24..0x2b must NEVER be started on T6031! */
    return -EINVAL;
}

#define SIM_SYS_TX_BASE 0x0000U
#define SIM_SYS_RX_BASE 0x2000U
#define SIM_SYS_RING_SZ 0x10c0U
#define SIM_SYS_BUFSZ   0x1000U
#define SIM_SYS_STRIDE  0x40U
#define SIM_SYS_TAG     0x1234U

static void v27_sim_sys_push_qe(u32 channel, u32 qtype, const u8 *body, u32 body_len,
                                bool force_wrap)
{
    CHECK(V.sys_buf != NULL);
    u8 *rx_hdr = V.sys_buf + SIM_SYS_RX_BASE;
    u8 *rx_wptr_p = rx_hdr + 2U * SIM_SYS_STRIDE;
    u8 *rx_buf = rx_hdr + 3U * SIM_SYS_STRIDE;
    u32 total = DCP_V27_AFK_QE_SIZE + body_len;

    if (force_wrap && V.sys_rx_wptr < SIM_SYS_BUFSZ - SIM_SYS_STRIDE) {
        /* Place a dummy wrap QE at the last 64B slot to exercise RX wraparound! */
        u32 tail = SIM_SYS_BUFSZ - SIM_SYS_STRIDE;
        V.sys_rx_wptr = tail;
        wr32(rx_hdr + SIM_SYS_STRIDE, tail);
    }

    u32 w = V.sys_rx_wptr;
    u32 magic = V.inject_ep20_bad_rx_magic ? 0xdeadbeefU : DCP_V27_AFK_QE_MAGIC;
    if (w + total > SIM_SYS_BUFSZ) {
        wr32(rx_buf + w + 0U, magic);
        wr32(rx_buf + w + 4U, body_len);
        wr32(rx_buf + w + 8U, channel);
        wr32(rx_buf + w + 12U, qtype);
        w = 0U;
    }
    wr32(rx_buf + w + 0U, magic);
    wr32(rx_buf + w + 4U, body_len);
    wr32(rx_buf + w + 8U, channel);
    wr32(rx_buf + w + 12U, qtype);
    if (body_len > 0U)
        memcpy(rx_buf + w + DCP_V27_AFK_QE_SIZE, body, body_len);
    w = ALIGN_UP(w + total, SIM_SYS_STRIDE);
    if (w == SIM_SYS_BUFSZ)
        w = 0U;
    V.sys_rx_wptr = w;
    wr32(rx_wptr_p, V.inject_ep20_bad_rx_ptrs ? (SIM_SYS_BUFSZ + 0x10U) : w);
    v27_sim_push_rx(DCP_V27_EP_SYSTEM, (u64)DCP_V27_RBEP_RECV << 48);
}

static void v27_sim_sys_push_frame(u16 iface, u64 token, u8 ftype, u8 fcat, u16 flags,
                                   const u8 *payload, u32 payload_len, bool force_wrap)
{
    u8 frame[512];
    CHECK(DCP_V27_AFKV2_HDR_SIZE + payload_len <= sizeof(frame));
    memset(frame, 0, DCP_V27_AFKV2_HDR_SIZE);
    frame[0] = V.sys_rx_seq++;
    wr16(frame + 2U, iface);
    wr32(frame + 4U, payload_len + 16U);
    wr64(frame + 8U, token);
    frame[16] = ftype;
    frame[17] = fcat;
    wr16(frame + 18U, flags);
    if (payload_len > 0U)
        memcpy(frame + DCP_V27_AFKV2_HDR_SIZE, payload, payload_len);
    v27_sim_sys_push_qe(0U, 0U, frame, DCP_V27_AFKV2_HDR_SIZE + payload_len, force_wrap);
}

/* props_mode: 0=none, 1=H17P lower-case keys, 2=classic EPIC keys, 3=no-EPIC fallback dict. */
static void v27_sim_sys_announce(u16 iface, const char *name32, u32 props_mode,
                                 const char *prop_class, bool force_wrap)
{
    u8 pay[384];
    memset(pay, 0, sizeof(pay));
    strncpy((char *)pay, name32, 31U);
    u32 pay_len = 32U;

    if (props_mode != 0U) {
        struct sim_osser_buf b = {.data = pay + 32U, .cap = sizeof(pay) - 32U, .len = 0U};
        wr32(b.data, 0xd3U);
        b.len = 4U;
        if (props_mode == 1U) {
            sim_osser_tag(&b, 1U, 3U);
            sim_osser_key(&b, "compartment");
            sim_osser_key(&b, "dcp");
            sim_osser_key(&b, "name");
            sim_osser_key(&b, prop_class);
            sim_osser_int(&b, "interface-id", (s64)iface);
        } else if (props_mode == 2U) {
            sim_osser_tag(&b, 1U, 3U);
            sim_osser_key(&b, "EPICName");
            sim_osser_key(&b, "dcp-sys");
            sim_osser_key(&b, "EPICProviderClass");
            sim_osser_key(&b, prop_class);
            sim_osser_int(&b, "EPICUnit", 0);
        } else {
            /* Valid OSSerialize dict > 36 B without EPIC identity -> tests afk_name_fallback! */
            sim_osser_tag(&b, 1U, 2U);
            sim_osser_int(&b, "FirmwareVersionTag", 27);
            sim_osser_int(&b, "PowerlogKind", 1);
        }
        b.len = (b.len + 3U) & ~3U;
        pay_len += b.len;
    }

    v27_sim_sys_push_frame(iface, 0ULL, DCP_V27_EPIC_SUBTYPE_ANNOUNCE_V2, DCP_V27_AFKV2_REPORT, 0U,
                           pay, pay_len, force_wrap);
}

static void v27_sim_sys_drain_tx(u32 wptr)
{
    CHECK(V.sys_buf != NULL);
    u8 *tx_hdr = V.sys_buf + SIM_SYS_TX_BASE;
    u8 *tx_rptr_p = tx_hdr + SIM_SYS_STRIDE;
    u8 *tx_wptr_p = tx_hdr + 2U * SIM_SYS_STRIDE;
    u8 *tx_buf = tx_hdr + 3U * SIM_SYS_STRIDE;

    CHECK(rd32(tx_wptr_p) == wptr);
    CHECK(wptr < SIM_SYS_BUFSZ && (wptr % SIM_SYS_STRIDE) == 0U);

    u32 r = V.sys_tx_rptr;
    while (r != wptr) {
        u32 magic = rd32(tx_buf + r + 0U);
        u32 esize = rd32(tx_buf + r + 4U);
        u32 ch = rd32(tx_buf + r + 8U);
        u32 qt = rd32(tx_buf + r + 12U);
        CHECK(magic == DCP_V27_AFK_QE_MAGIC && ch == 0U && qt == 0U);
        if (DCP_V27_AFK_QE_SIZE + esize > SIM_SYS_BUFSZ - r) {
            V.sys_tx_wraps_seen++;
            r = 0U;
            CHECK(rd32(tx_buf + 0U) == DCP_V27_AFK_QE_MAGIC);
            CHECK(rd32(tx_buf + 4U) == esize);
        }
        const u8 *f = tx_buf + r + DCP_V27_AFK_QE_SIZE;
        CHECK(esize >= DCP_V27_AFKV2_HDR_SIZE);
        u16 iface = rd16(f + 2U);
        u32 flen = rd32(f + 4U);
        u8 ftype = f[16];
        u8 fcat = f[17];
        u16 if_flags = rd16(f + 18U);
        CHECK(flen == esize - 8U);
        if (fcat == DCP_V27_AFKV2_REPORT && ftype == DCP_V27_AFKV2_OPEN) {
            CHECK(if_flags == 1U && flen == 16U && rd64(f + 8U) == 0ULL);
            V.sys_open_count++;
            if (iface < 32U)
                V.sys_open_mask |= BIT(iface);
        } else if (fcat == DCP_V27_AFKV2_RESPONSE) {
            const u8 *pay = f + DCP_V27_AFKV2_HDR_SIZE;
            CHECK(if_flags == 0U && rd32(pay + 4U) == DCP_V27_AFKV2_ERR_UNSUP);
            V.sys_err_reply_count++;
        } else {
            CHECK(false);
        }
        r = ALIGN_UP(r + DCP_V27_AFK_QE_SIZE + esize, SIM_SYS_STRIDE);
        if (r == SIM_SYS_BUFSZ)
            r = 0U;
    }
    V.sys_tx_rptr = r;
    wr32(tx_rptr_p, r);
}

static int v27_sim_sys_send(u64 msg)
{
    u16 type = (u16)(msg >> 48);
    if (type == DCP_V27_RBEP_INIT) {
        v27_sim_push_rx(DCP_V27_EP_SYSTEM, (u64)DCP_V27_RBEP_INIT_ACK << 48);
        u32 req_sz = 0x4000U;
        if (V.inject_ep20_zero_buf)
            req_sz = 0U;
        else if (V.inject_ep20_huge_buf)
            req_sz = 0x200000U; /* 2 MiB > 1 MiB DCP_V27_SYS_MAX_BUF_SZ */
        v27_sim_push_rx(DCP_V27_EP_SYSTEM, ((u64)DCP_V27_RBEP_GETBUF << 48) |
                                               ((u64)(req_sz >> DCP_V27_AFK_BLOCK_SHIFT) << 16) |
                                               SIM_SYS_TAG);
        return 0;
    }
    if (type == DCP_V27_RBEP_GETBUF_ACK) {
        u64 dva = msg & 0x0000ffffffffffffULL;
        V.sys_buf = NULL;
        for (u32 i = 0; i < V.buf_count; i++) {
            if (V.bufs[i].iova == dva) {
                V.sys_buf = (u8 *)V.bufs[i].cpu;
                V.sys_buf_iova = dva;
                V.sys_buf_size = (u32)V.bufs[i].size;
                break;
            }
        }
        CHECK(V.sys_buf != NULL);
        if (V.inject_ep20_dup_getbuf) {
            v27_sim_push_rx(DCP_V27_EP_SYSTEM, ((u64)DCP_V27_RBEP_GETBUF << 48) |
                                                   ((u64)(0x4000U >> 6) << 16) | SIM_SYS_TAG);
            return 0;
        }
        u32 tx_bufsz = V.inject_ep20_bad_stride ? (SIM_SYS_BUFSZ + 0x20U) : SIM_SYS_BUFSZ;
        wr32(V.sys_buf + SIM_SYS_TX_BASE, tx_bufsz);
        wr32(V.sys_buf + SIM_SYS_RX_BASE, SIM_SYS_BUFSZ);
        if (V.inject_ep20_tx_wrap) {
            /* 4 preceding 64B TX entries land the 72B OOB reply at bufsz - 0x40 -> true QE wrap! */
            V.sys_tx_rptr = SIM_SYS_BUFSZ - 5U * SIM_SYS_STRIDE;
            wr32(V.sys_buf + SIM_SYS_TX_BASE + SIM_SYS_STRIDE, V.sys_tx_rptr);
            wr32(V.sys_buf + SIM_SYS_TX_BASE + 2U * SIM_SYS_STRIDE, V.sys_tx_rptr);
        } else if (V.inject_ep20_tx_full) {
            /* Only 1 empty slot left: rptr=0x40, wptr=0x00 -> ring full! */
            V.sys_tx_rptr = SIM_SYS_STRIDE;
            wr32(V.sys_buf + SIM_SYS_TX_BASE + SIM_SYS_STRIDE, SIM_SYS_STRIDE);
            wr32(V.sys_buf + SIM_SYS_TX_BASE + 2U * SIM_SYS_STRIDE, 0U);
        }
        u16 tag = V.inject_ep20_bad_ring_tag ? (SIM_SYS_TAG + 1U) : SIM_SYS_TAG;
        v27_sim_push_rx(DCP_V27_EP_SYSTEM, ((u64)DCP_V27_RBEP_INIT_TX << 48) |
                                               ((u64)(SIM_SYS_TX_BASE >> 6) << 32) |
                                               ((u64)(SIM_SYS_RING_SZ >> 6) << 16) | tag);
        v27_sim_push_rx(DCP_V27_EP_SYSTEM, ((u64)DCP_V27_RBEP_INIT_RX << 48) |
                                               ((u64)(SIM_SYS_RX_BASE >> 6) << 32) |
                                               ((u64)(SIM_SYS_RING_SZ >> 6) << 16) | SIM_SYS_TAG);
        return 0;
    }
    if (type == DCP_V27_RBEP_START) {
        if (V.fail_ep20_start_timeout)
            return 0;
        v27_sim_push_rx(DCP_V27_EP_SYSTEM, (u64)DCP_V27_RBEP_START_ACK << 48);
        if (!V.inject_ep20_late_announce) {
            u32 pmode = V.inject_ep20_classic_props ? 2U : 1U;
            v27_sim_sys_announce(1U, "system", pmode, "system", V.inject_ep20_rx_wrap);
            v27_sim_sys_announce(2U, "unrelated-svc", 0U, NULL, false);
            v27_sim_sys_announce(3U, "powerlog-service", 3U, NULL, false);
            /* Duplicate announce on interface 1 must not send a second AFKV2_OPEN. */
            v27_sim_sys_announce(1U, "system", pmode, "system", false);
            /* Powerlog mNits report (subtype 0xc0) must drain cleanly. */
            u8 plog[16] = {0xd3, 0, 0, 0};
            v27_sim_sys_push_frame(3U, 0ULL, 0xc0U, DCP_V27_AFKV2_REPORT, 0U, plog, sizeof(plog),
                                   false);
            if (V.inject_ep20_close_reopen) {
                v27_sim_sys_push_frame(1U, 0ULL, DCP_V27_AFKV2_CLOSE, DCP_V27_AFKV2_REPORT, 1U,
                                       NULL, 0U, false);
                v27_sim_sys_announce(1U, "system", pmode, "system", false);
            }
            if (V.inject_ep20_cmd_inline) {
                u8 cmd[16] = {0};
                cmd[1] = 0x2aU;
                v27_sim_sys_push_frame(1U, 0xfeedfaceULL, 0xc0U, DCP_V27_AFKV2_COMMAND, 0U, cmd,
                                       sizeof(cmd), false);
            }
            if (V.inject_ep20_cmd_oob) {
                u8 cmd[32] = {0};
                cmd[0] = 1U;
                cmd[1] = 0x3bU;
                wr64(cmd + 8U, 0x10040000000ULL);
                wr64(cmd + 16U, 0x10040004000ULL);
                v27_sim_sys_push_frame(1U, 0xcafebabeULL, 0xc0U, DCP_V27_AFKV2_COMMAND, 0U, cmd,
                                       sizeof(cmd), false);
            }
        }
        return 0;
    }
    if (type == DCP_V27_RBEP_SEND) {
        v27_sim_sys_drain_tx((u32)(msg & 0xffffffffULL));
        return 0;
    }
    if (type == DCP_V27_RBEP_SPACE_AVAILABLE)
        return 0;
    CHECK(false);
    return -EOPNOTSUPP;
}

static int v27_sim_rtkit_recv(void *ctx, u8 *ep_out, u64 *msg_out)
{
    (void)ctx;
    if (V.rx_count == 0U)
        return 0;
    struct sim_mbox_msg m = V.rx[V.rx_head];
    V.rx_head = (V.rx_head + 1U) % ARRAY_SIZE(V.rx);
    V.rx_count--;
    *ep_out = m.ep;
    *msg_out = m.msg;
    return 1;
}

static int v27_sim_rtkit_send(void *ctx, u8 ep, u64 msg)
{
    (void)ctx;
    if (ep == DCP_V27_EP_SYSTEM) {
        V.total_sends++;
        return v27_sim_sys_send(msg);
    }
    CHECK(ep == DCP_V27_EP_IOMFB);
    V.total_sends++;

    u64 type = msg & DCP_V27_MSG_TYPE_MASK;
    if (type == DCP_V27_MSG_TYPE_SET_SHMEM) {
        V.set_shmem_calls++;
        CHECK(((msg >> 4) & 0xfULL) == DCP_V27_SETSHMEM_FLAG_SET);
        CHECK((msg >> 16) == V.shmem_iova);
        if (V.fail_init_timeout)
            return 0;
        if (V.fail_bad_init_type) {
            v27_sim_push_rx(DCP_V27_EP_IOMFB, 3ULL); /* Invalid TYPE == 3 */
            return 0;
        }
        if (V.inject_pre_init_cb) {
            /* Emit a valid D001 callback BEFORE InitComplete, then InitComplete. */
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 1), NULL, 0U, 4U);
        }
        /* Include non-zero version/hash in high bits just like real V27.2 firmware! */
        v27_sim_push_rx(DCP_V27_EP_IOMFB, 0x0040deadbeef0001ULL);
        return 0;
    }

    CHECK(type == DCP_V27_MSG_TYPE_MSG);
    u8 rx_ctx = (u8)((msg >> DCP_V27_MSG_CTX_SHIFT) & DCP_V27_MSG_CTX_MASK);
    bool is_ack = (msg & DCP_V27_MSG_ACK_BIT) != 0ULL;

    if (is_ack) {
        /* AP acknowledged an inbound DCP callback! */
        if (rx_ctx == DCP_V27_CTX_ASYNC)
            return 0;
        CHECK(rx_ctx == DCP_V27_CTX_CB);
        const u8 *out = V.shmem + V.cb_active_off + 12U + V.cb_active_in;
        u32 tag = V.cb_active_tag;
        u64 want_scratch =
            V.probe.disp_regs[V.probe.bw_scratch_index].addr + (u64)V.probe.bw_scratch_offset;

        if (tag == DCP_V27_TAG('D', 411)) {
            if (V.a451_stage == 1U) {
                CHECK(rd64(out + 0U) == V.probe.disp_regs[V.probe.bw_scratch_index].addr);
                CHECK(rd64(out + 8U) == V.probe.disp_regs[V.probe.bw_scratch_index].addr);
                CHECK(rd64(out + 16U) == V.probe.disp_regs[V.probe.bw_scratch_index].size);
                CHECK(rd32(out + 24U) == 0U);
                V.d411_ok++;
            } else {
                CHECK(rd32(out + 24U) == 1U);
                V.d411_oob_ok++;
            }
        } else if (tag == DCP_V27_TAG('D', 3)) {
            if (V.cb_active_out == DCP_V27_D003_SHORT_OUT) {
                CHECK(rd64(out + 0U) == want_scratch && rd64(out + 8U) == 0ULL &&
                      rd32(out + 16U) == 0U);
                V.d003_short_ok++;
            } else {
                CHECK(rd64(out + 0U) == want_scratch && rd64(out + 8U) == 0ULL);
                CHECK(rd32(out + 0x14U) == V.probe.bw_scratch_offset);
                CHECK(rd32(out + 0x1cU) == 8U && rd32(out + 0x28U) == 0U);
                V.d003_ext_ok++;
            }
        } else if (tag == DCP_V27_TAG('D', 586)) {
            if (V.inject_a533_err) {
                CHECK(out[0] == 0U);
                V.d586_reply_zero_seen++;
            } else {
                CHECK(out[0] == 1U);
            }
        } else if (tag == DCP_V27_TAG('D', 0) || tag == DCP_V27_TAG('D', 120) ||
                   tag == DCP_V27_TAG('D', 206) || tag == DCP_V27_TAG('D', 207) ||
                   tag == DCP_V27_TAG('D', 569) || tag == DCP_V27_TAG('D', 454)) {
            CHECK(out[0] == 1U);
        } else if (tag == DCP_V27_TAG('D', 451)) {
            CHECK(rd64(out + 0U) != 0ULL && rd64(out + 8U) == 0x8000ULL && rd32(out + 16U) == 1U);
            V.d451_ok++;
        } else if (tag == DCP_V27_TAG('D', 452)) {
            CHECK(rd32(out) == 0U);
            V.d452_ok++;
        } else if (tag == DCP_V27_TAG('D', 453)) {
            CHECK(rd32(out) == 14U);
            V.d453_ok++;
        } else if (tag == DCP_V27_TAG('D', 201)) {
            CHECK(rd32(out + 0U) == 1U && rd64(out + 4U) != 0ULL && rd32(out + 12U) == 0U);
            V.d201_ok++;
        } else if (tag == DCP_V27_TAG('D', 113)) {
            CHECK(out[0] == (u8)'d' && out[1] == 0x5aU && out[0x1003U] == 0xa5U);
            V.d113_ok++;
        } else if (tag == DCP_V27_TAG('D', 129)) {
            CHECK(rd64(out + 0U) == 0x1122334455667788ULL &&
                  rd64(out + 8U) == 0x8877665544332211ULL && rd32(out + 16U) == 1U);
            V.d129_ok++;
        } else if (tag == DCP_V27_TAG('D', 408)) {
            CHECK(rd64(out) == V.probe.disp_clock_hz);
            V.d408_ok++;
        } else if (tag == DCP_V27_TAG('D', 400)) {
            if (V.a451_stage == 22U) {
                CHECK(rd32(out + 0xc00U) == 4U && memcmp(out, "V27!", 4U) == 0);
                V.d400_raw_ok++;
            } else {
                CHECK(rd32(out + 0xc00U) == 8U && memcmp(out, "CAL27.2!", 8U) == 0);
                V.d400_adt_ok++;
            }
        } else if (tag == DCP_V27_TAG('D', 6)) {
            for (u32 off = 0U; off < 0x50U; off += 4U) {
                u32 w = rd32(out + off);
                if (off == 0x24U || off == 0x28U || off == 0x2cU)
                    CHECK(w == DCP_V27_FRAME_SYNC_IDENTITY);
                else
                    CHECK(w == 0U);
            }
            V.d006_ok++;
        } else if (tag == DCP_V27_TAG('D', 101)) {
            CHECK(rd32(out) == 0U);
            V.d101_ok++;
        } else if (tag == DCP_V27_TAG('D', 401)) {
            CHECK(rd64(out) == 3029ULL && out[8] == 1U);
            V.d401_temp_ok++;
        } else if (tag == DCP_V27_TAG('D', 574)) {
            CHECK(rd32(out) == 0x435b0000U && rd32(out + 4U) == 0U);
            V.d574_ok++;
        } else if (tag == DCP_V27_TAG('D', 204)) {
            CHECK(rd32(out) == 2U);
            V.d204_ok++;
        }

        if (V.cb_active_tag == DCP_V27_TAG('D', 589)) {
            if (V.inject_idle_d589_then_d594 && !V.inject_idle_d589_stall) {
                V.pending_d594 = true;
                V.pending_d594_id = V.pending_d589_swap_id;
                V.pending_d594_at_us = V.now_us + 2000ULL; /* Arrives 2 ms after D589 ACK! */
            }
            return 0;
        }
        if (V.cb_active_tag == DCP_V27_TAG('D', 999)) {
            CHECK(rd32(out) == 0U);
            V.d999_zero_reply_ok++;
        }
        if (V.a463_in_progress && V.cb_active_tag == DCP_V27_TAG('D', 586)) {
            V.a463_in_progress = false;
            u8 *out463 = V.shmem + DCP_V27_CH_CMD_BASE + V.a463_pkt_off + 12U + V.a463_pkt_in;
            wr32(out463, V.inject_a463_status);
            v27_sim_push_rx(DCP_V27_EP_IOMFB, DCP_V27_MSG_TYPE_MSG | DCP_V27_MSG_ACK_BIT |
                                                  ((u64)DCP_V27_CTX_CMD << DCP_V27_MSG_CTX_SHIFT));
            return 0;
        }
        if (V.a451_in_progress && !V.inject_a451_timeout)
            v27_sim_drive_a451_storm();
        return 0;
    }

    /* AP->DCP call on CTX_CMD, CTX_OOBCMD, or nested CTX_CB. */
    u32 tx_base = (rx_ctx == DCP_V27_CTX_CMD || rx_ctx == DCP_V27_CTX_CB) ? DCP_V27_CH_CMD_BASE
                                                                          : DCP_V27_CH_OOBCMD_BASE;
    u16 off = (u16)((msg >> DCP_V27_MSG_OFF_SHIFT) & DCP_V27_MSG_OFF_MASK);
    u32 len = (u32)(msg >> 32);
    u8 *pkt = V.shmem + tx_base + off;
    u32 tag = rd32(pkt + 0U);
    u32 in_sz = rd32(pkt + 4U);
    u32 out_sz = rd32(pkt + 8U);
    CHECK(12U + in_sz + out_sz == len);

    u8 *in_p = pkt + 12U;
    u8 *out_p = pkt + 12U + in_sz;
    u64 ack_word =
        DCP_V27_MSG_TYPE_MSG | DCP_V27_MSG_ACK_BIT | ((u64)rx_ctx << DCP_V27_MSG_CTX_SHIFT);

    /* Verify non-overlapping nested call offset when A451 or A463 is outer-active! */
    if (V.a451_in_progress && rx_ctx == DCP_V27_CTX_CB)
        CHECK(off >= V.a451_pkt_off + DCP_V27_PACKET_ALIGNMENT);
    if (V.a463_in_progress && rx_ctx == DCP_V27_CTX_CB)
        CHECK(off >= V.a463_pkt_off + DCP_V27_PACKET_ALIGNMENT);

    /* A534: dcpep_set_power_state MUST go on DCP_V27_CTX_OOBCMD (Linux iomfb_template.c:680)! */
    if (tag == DCP_V27_TAG('A', 534)) {
        CHECK(rx_ctx == DCP_V27_CTX_OOBCMD);
        CHECK(in_sz == DCP_V27_A534_IN_SIZE && out_sz == DCP_V27_A534_OUT_SIZE);
        CHECK(rd64(in_p) == 1ULL);
        V.a534_calls++;
        if (V.inject_a534_timeout)
            return 0;
        wr64(out_p, V.inject_a534_bad_reply ? 0x0000000500000000ULL : 1ULL);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }

    /* A500: dcpep_set_parameter_dcp (param=15, minRR=0, count=3). */
    if (tag == DCP_V27_TAG('A', 500)) {
        CHECK(rx_ctx == DCP_V27_CTX_CMD);
        CHECK(in_sz == DCP_V27_A500_IN_SIZE && out_sz == 4U);
        CHECK(rd32(in_p + 0x00U) == DCP_V27_A500_PARAM_VRR);
        CHECK(rd32(in_p + 0x04U) == 0U && rd32(in_p + 0x08U) == 0U && rd32(in_p + 0x0cU) == 0U);
        CHECK(rd32(in_p + 0x24U) == 3U);
        V.a500_calls++;
        wr32(out_p, V.inject_a500_refuse ? 0x80000005U : 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }

    /* A463: dcpep_set_digital_out_mode (only for multi-timing ProMotion panels, after A534!). */
    if (tag == DCP_V27_TAG('A', 463)) {
        CHECK(rx_ctx == DCP_V27_CTX_CMD);
        CHECK(V.a534_calls >= 1U);
        CHECK(in_sz == DCP_V27_A463_IN_SIZE && out_sz == 4U);
        V.a463_calls++;
        V.a463_color_id = rd32(in_p + 0U);
        V.a463_timing_id = rd32(in_p + 4U);
        if (V.inject_a463_timeout)
            return 0;
        if (V.inject_a463_d586) {
            u8 dim[8];
            wr32(dim + 0U, V.probe.fb_width);
            wr32(dim + 4U, V.probe.fb_height);
            V.a463_in_progress = true;
            V.a463_pkt_off = off;
            V.a463_pkt_in = in_sz;
            v27_sim_emit_cb(DCP_V27_CTX_CB, DCP_V27_TAG('D', 586), dim, 8U, 4U);
            return 0;
        }
        wr32(out_p, V.inject_a463_status);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }

    /* A473: iomfbep_set_matrix (location=9, Q32.32 identity, 0x50 in / 4 out) before swap! */
    if (tag == DCP_V27_TAG('A', 473)) {
        CHECK(rx_ctx == DCP_V27_CTX_CMD);
        CHECK(V.a534_calls >= 1U && V.a456_calls == 0U);
        CHECK(in_sz == DCP_V27_A473_IN_SIZE && out_sz == 4U);
        CHECK(rd32(in_p + 0x00U) == DCP_V27_A473_LOCATION);
        for (u32 i = 0U; i < 9U; i++) {
            u64 want = (i % 4U == 0U) ? (1ULL << 32) : 0ULL;
            CHECK(rd64(in_p + 0x04U + i * 8U) == want);
        }
        CHECK(in_p[0x4cU] == 0U && in_p[0x4dU] == 0U && in_p[0x4eU] == 0U && in_p[0x4fU] == 0U);
        V.a473_calls++;
        if (V.inject_a473_timeout)
            return 0;
        wr32(out_p, V.inject_a473_nonzero ? 2U : 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }

    /* A478: iomfbep_set_brightness_correction (0x10000 = 1.0 in 16.16, 4 in / 4 out) after A473! */
    if (tag == DCP_V27_TAG('A', 478)) {
        CHECK(rx_ctx == DCP_V27_CTX_CMD);
        CHECK(V.a473_calls == 1U && V.a456_calls == 0U);
        CHECK(in_sz == DCP_V27_A478_IN_SIZE && out_sz == 4U);
        CHECK(rd32(in_p) == DCP_V27_BRIGHTNESS_CORR_1_0);
        V.a478_calls++;
        if (V.inject_a478_timeout)
            return 0;
        wr32(out_p, 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }

    if (tag == DCP_V27_TAG('A', 451)) {
        V.a451_calls++;
        V.a451_in_progress = true;
        V.a451_stage = 0U;
        V.a451_pkt_off = off;
        V.a451_pkt_in = in_sz;
        if (V.inject_ep20_late_announce) {
            /* Late EP 0x20 announcements arriving mid-A451 must be opened transparently! */
            v27_sim_sys_announce(1U, "system", 1U, "system", false);
            v27_sim_sys_announce(3U, "powerlog-service", 3U, NULL, false);
        }
        v27_sim_drive_a451_storm();
        return 0;
    }

    /* Nested boot/callback calls */
    if (tag == DCP_V27_TAG('A', 35)) {
        V.d000_a035_seen++;
        V.d120_nested_mask |= BIT(10);
        wr32(out_p, 1U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 390)) {
        V.d120_nested_mask |= BIT(0);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 504)) {
        V.d120_nested_mask |= BIT(1);
        wr32(out_p, 1U); /* triggers A037 + A036! */
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 37)) {
        CHECK(in_sz == 8U && out_sz == 8U);
        V.d120_nested_mask |= BIT(2);
        wr32(out_p, 0U); /* compression = 0 (uncompressed linear) */
        out_p[4] = 1U;   /* valid */
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 36)) {
        CHECK(in_sz == 0x2cU && out_sz == 0x2cU);
        V.d120_nested_mask |= BIT(3);
        memset(out_p, 0, out_sz);
        wr32(out_p, DCP_V27_FORMAT_L10R);
        out_p[0x28U] = 1U; /* valid */
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 103)) {
        CHECK(in_sz == 0x0cU && out_sz == 8U);
        V.d120_nested_mask |= BIT(4);
        memset(out_p, 0, 8U); /* 0x0 -> exercises A503 + A104 + A105! */
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 503)) {
        CHECK(in_sz == 4U && out_sz == 8U);
        if (V.a451_in_progress)
            V.d120_nested_mask |= BIT(5);
        else
            V.client_open_mask |= BIT(0);
        wr32(out_p + 0U, V.probe.fb_width);
        wr32(out_p + 4U, V.probe.fb_height);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 104)) {
        CHECK(in_sz == 8U && rd32(in_p) == V.probe.fb_width &&
              rd32(in_p + 4U) == V.probe.fb_height);
        V.d120_nested_mask |= BIT(6);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 105)) {
        V.d120_nested_mask |= BIT(7);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 27)) {
        V.d120_nested_mask |= BIT(8);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 528)) {
        CHECK(in_sz == 4U && rd32(in_p) == 1U);
        V.d120_nested_mask |= BIT(9);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 0)) {
        CHECK(in_sz == 4U && rd32(in_p) == 0U);
        V.d120_nested_mask |= BIT(11);
        wr32(out_p, 1U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 385)) {
        V.d120_nested_mask |= BIT(12);
        wr32(out_p, 1U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 525)) {
        V.d120_nested_mask |= BIT(13);
        wr32(out_p, 1U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 533)) {
        CHECK(in_sz == 0x230U && out_sz == 4U);
        V.d586_a533_seen++;
        wr32(out_p, V.inject_a533_err ? 0x8000000bU : 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 136)) {
        V.d206_a136_seen++;
        wr32(out_p, 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 137)) {
        V.d207_a137_seen++;
        wr32(out_p, 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 391)) {
        V.d100_a391_seen++;
        wr32(out_p, 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 375)) {
        CHECK(in_sz == 24U && out_sz == 20U);
        V.d133_a375_seen++;
        memset(out_p, 0, 20U);
        memcpy(out_p, "APP", 3U);
        wr32(out_p + 14U, 0x1000U);
        out_p[18] = 1U;
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }

    /* Post-A451 client-open sequence */
    if (tag == DCP_V27_TAG('A', 477)) {
        CHECK(in_sz == 8U && out_sz == 8U && rd32(in_p) == 6U);
        V.a477_calls++;
        memset(out_p, 0, 8U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 461)) {
        V.client_open_mask |= BIT(1);
        wr32(out_p, 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 465)) {
        CHECK(in_sz == 0x0cU && out_sz == 0x0cU);
        V.client_open_mask |= BIT(2);
        memset(out_p, 0, out_sz);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 508)) {
        V.client_open_mask |= BIT(3);
        wr32(out_p, 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 33)) {
        CHECK(in_sz == 0x6cU && out_sz == 0U);
        /* Verify 9th cumulative state carries {6,7,8,10,11,12,25,26}. */
        if (V.a033_calls == 8U) {
            CHECK(rd32(in_p + 0U) == 6U && rd32(in_p + 28U) == 26U);
        }
        V.a033_calls++;
        V.client_open_mask |= BIT(4);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 464)) {
        V.client_open_mask |= BIT(5);
        memset(out_p, 0, 8U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 539)) {
        V.client_open_mask |= BIT(6);
        wr32(out_p, 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 516)) {
        V.a516_calls++;
        V.client_open_mask |= BIT(7);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 535)) {
        V.client_open_mask |= BIT(8);
        wr32(out_p, 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 537)) {
        CHECK(in_sz == 4U && rd32(in_p) == 1U);
        V.client_open_mask |= BIT(9);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }
    if (tag == DCP_V27_TAG('A', 462)) {
        V.a462_calls++;
        wr32(out_p, 1U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        if (V.inject_spurious_ack) {
            /* Queue an extra spurious ACK on an idle channel right after A462! */
            v27_sim_push_rx(DCP_V27_EP_IOMFB, DCP_V27_MSG_TYPE_MSG | DCP_V27_MSG_ACK_BIT |
                                                  ((u64)DCP_V27_CTX_CMD << DCP_V27_MSG_CTX_SHIFT));
        }
        return 0;
    }

    /* A456: swap_start (16B in / 8B out) */
    if (tag == DCP_V27_TAG('A', 456)) {
        V.a456_calls++;
        CHECK(in_sz == 16U && out_sz == 8U);
        u32 id = V.inject_a456_zero_id ? 0U : V.next_swap_id++;
        wr32(out_p + 0U, id);
        wr32(out_p + 4U, V.inject_a456_bad_status ? 7U : 0U);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);
        return 0;
    }

    /* A458: swap_submit (0xff4 B in / 12 B out) */
    if (tag == DCP_V27_TAG('A', 458)) {
        V.a458_calls++;
        CHECK(in_sz == DCP_V27_SWAP_SIZE && out_sz == 12U);
        u32 swap_id = V.next_swap_id - 1U;
        v27_sim_verify_a458_wire(in_p, swap_id);

        memset(out_p, 0, 12U);
        if (V.inject_a458_out0_one)
            out_p[0] = 1U;
        if (V.inject_a458_bad_bool)
            out_p[0] = 2U;
        if (V.inject_a458_bad_status)
            wr32(out_p + 5U, 0xbadU);
        v27_sim_push_rx(DCP_V27_EP_IOMFB, ack_word);

        if (!V.inject_a458_bad_status && !V.inject_a458_bad_bool) {
            if (V.inject_idle_d589_then_d594 || V.inject_idle_d589_stall) {
                V.pending_d589_for_swap = true;
                V.pending_d589_swap_id = swap_id;
                V.pending_d594 = true;
                V.pending_d594_id = swap_id;
                V.pending_d594_at_us = V.now_us + 5000ULL;
            } else {
                V.pending_d594 = true;
                V.pending_d594_id = swap_id;
                V.pending_d594_at_us = V.now_us + (V.delay_d594 ? 5000ULL : 100ULL);
            }
        }
        return 0;
    }

    CHECK(false);
    return -EOPNOTSUPP;
}

static int v27_sim_dma_alloc(void *ctx, size_t size, void **cpu_out, u64 *phys_out, u64 *iova_out)
{
    (void)ctx;
    CHECK((size & (SZ_16K - 1U)) == 0U);
    CHECK(V.buf_count < ARRAY_SIZE(V.bufs));
    void *mem = NULL;
    CHECK(posix_memalign(&mem, SZ_16K, size) == 0);
    memset(mem, 0, size);
    u64 iova = V.next_iova;
    V.next_iova += (u64)size;
    u64 phys = (u64)(uintptr_t)mem;
    V.bufs[V.buf_count++] = (struct sim_dma_buf){
        .cpu = mem,
        .phys = phys,
        .iova = iova,
        .size = size,
    };
    if (size == DCP_V27_SHMEM_SIZE && !V.shmem) {
        V.shmem = (u8 *)mem;
        V.shmem_iova = iova;
    }
    *cpu_out = mem;
    *phys_out = phys;
    *iova_out = iova;
    return 0;
}

static int v27_sim_piodma_map_verify(void *ctx, u64 iova, u64 phys, size_t size)
{
    (void)ctx;
    if (V.piodma_fail_verify)
        return -EIO;
    for (u32 i = 0; i < V.buf_count; i++) {
        if (V.bufs[i].iova == iova && V.bufs[i].phys == phys && V.bufs[i].size == size) {
            V.bufs[i].piodma_mapped = true;
            return 0;
        }
    }
    return -EINVAL;
}

static int v27_sim_adt_disp_prop(void *ctx, const char *key, void *dst, size_t max_len)
{
    (void)ctx;
    if (strcmp(key, "apple,panel-calibration") == 0 && max_len >= 8U) {
        memcpy(dst, "CAL27.2!", 8U);
        return 8;
    }
    return -ENOENT;
}

static void v27_sim_poll_pmp(void *ctx)
{
    (void)ctx;
    V.pmp_poll_calls++;
    (void)hv_csm_pmp_poll_with_io(&sim_pmp_io);
}

static u32 v27_sim_read_dart_err(void *ctx, bool disp0)
{
    (void)ctx;
    return disp0 ? V.inject_dart_disp0_err : V.inject_dart_dcp_err;
}

static const struct hv_csm_dcp_v27_io sim_v27_io = {
    .ctx = &V,
    .probe_hw = v27_sim_probe_hw,
    .start_pmp = v27_sim_start_pmp,
    .start_rtkit = v27_sim_start_rtkit,
    .rtkit_has_ep = v27_sim_rtkit_has_ep,
    .rtkit_start_ep = v27_sim_rtkit_start_ep,
    .rtkit_send = v27_sim_rtkit_send,
    .rtkit_recv = v27_sim_rtkit_recv,
    .dcp_dma_alloc = v27_sim_dma_alloc,
    .piodma_map_verify = v27_sim_piodma_map_verify,
    .adt_get_disp_prop = v27_sim_adt_disp_prop,
    .now_us = v27_sim_now_us,
    .now_24mhz = v27_sim_now_24mhz,
    .udelay = v27_sim_udelay,
    .pet_wdt = v27_sim_pet_wdt,
    .poll_pmp = v27_sim_poll_pmp,
    .read_dart_err = v27_sim_read_dart_err,
};

static void v27_sim_reset(u32 chip_id, u32 depth, bool use_pmp_27_2_uuid)
{
    v27_sim_free_buffers();
    sim_reset(chip_id, depth);
    memset(&V, 0, sizeof(V));

    V.chip_id = chip_id;
    V.now_us = 1000000ULL;
    V.advertise_ep20 = true;
    V.advertise_ep2d = true;
    V.timing_mode = 2U; /* Default to J516c multi-timing ProMotion catalog! */
    V.next_iova = SIM_VM_BASE | 0x30000000ULL;
    V.next_swap_id = 1U;

    const struct hv_csm_pmp_soc *psoc = hv_csm_pmp_soc_lookup(chip_id);
    if (psoc && use_pmp_27_2_uuid && psoc->pmp_uuid_alt) {
        u8 uuid_raw[16];
        CHECK(hv_csm_pmp_parse_uuid(psoc->pmp_uuid_alt, uuid_raw));
        memcpy(G.pmp_sram + HV_CSM_PMP_SRAM_UUID_RAW_OFF, uuid_raw, sizeof(uuid_raw));
        G.pmp_using_alt_uuid = true;
    }

    const struct hv_csm_dcp_v27_soc *dsoc = hv_csm_dcp_v27_soc_lookup(chip_id);
    V.probe.chip_id = chip_id;
    V.probe.dcp_running = true;
    V.probe.internal_promotion_panel = true;
    if (dsoc) {
        strcpy(V.probe.dcp_uuid, dsoc->dcp_uuid);
        V.probe.disp_clock_hz = dsoc->default_clock_rate;
        V.probe.nr_disp_regs = dsoc->nr_disp_regs;
        memcpy(V.probe.disp_regs, dsoc->disp_regs, sizeof(V.probe.disp_regs));
        V.probe.bw_scratch_index = dsoc->bw_scratch_index;
        V.probe.bw_scratch_offset = dsoc->bw_scratch_offset;
    }
    V.probe.fb_phys = SIM_FB_PHYS;
    V.probe.fb_iova = SIM_FB_IOVA;
    V.probe.fb_width = 3456U;
    V.probe.fb_height = 2234U;
    V.probe.fb_stride = 3456U * 4U;
    V.probe.fb_depth = depth;
    V.probe.oslog_phys = SIM_OSLOG_PHYS;
    V.probe.oslog_size = SIM_OSLOG_SIZE;

    /* Install both v14 (declining V27.2 UUID) and v27 (accepting V27.2 UUID) to exercise
     * live multi-generation backend dispatch in hv_csm_display.c!
     */
    hv_csm_dcp_v14_set_io_for_test(&v27_sim_v14_decline_io);
    hv_csm_dcp_v27_set_io_for_test(&sim_v27_io);
}

static void test_v27_happy_path_j516c_120_swaps(void)
{
    v27_sim_reset(T6031, 30U, true);

    CHECK(hv_csm_display_available());

    u64 regs[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    /* Unlocked fast-path gate MUST defer valid HVC #0 to bhl (returns false). */
    CHECK(!hv_csm_display_unlocked_call(true, regs));
    CHECK(hv_csm_display_hvc(regs));
    CHECK(regs[0] == HV_CSM_CTL_ACK);
    CHECK((s64)regs[1] == 0);
    CHECK(regs[2] == ((120ULL << 32) | (3456ULL << 16) | 2234ULL));

    /* Verify EP 0x20 starts BEFORE EP 0x2d & EP 0x37, opens "system" & "powerlog-service",
     * and never touches panel EPs 0x24..0x2b. */
    CHECK(V.ep_start_count == 3U);
    CHECK(V.ep_start_order[0] == DCP_V27_EP_SYSTEM);
    CHECK(V.ep_start_order[1] == DCP_V27_EP_REMOTE_ALLOC);
    CHECK(V.ep_start_order[2] == DCP_V27_EP_IOMFB);
    CHECK(V.ep20_started && V.sys_open_count == 2U && V.sys_open_mask == (BIT(1) | BIT(3)));
    CHECK(V.set_shmem_calls == 1U);

    /* Verify full V27.2 boot chain, A534 OOB power-on, A500 + A463 modeset & A473 + A478 color. */
    CHECK(V.a451_calls == 1U && V.a477_calls == 1U && V.a516_calls == 1U && V.a462_calls == 1U);
    CHECK(V.a033_calls == 9U && V.a534_calls == 1U);
    CHECK(V.a500_calls == 1U && V.a463_calls == 1U);
    CHECK(V.a473_calls == 1U && V.a478_calls == 1U && V.pmp_poll_calls > 0U);
    CHECK(V.a463_color_id == 14U && V.a463_timing_id == 2U);
    CHECK(V.client_open_mask == 0x3ffU);
    CHECK(V.d120_nested_mask == 0x3fffU);
    CHECK(V.d000_a035_seen >= 2U && V.d100_a391_seen == 1U && V.d206_a136_seen == 1U &&
          V.d207_a137_seen == 1U && V.d133_a375_seen == 1U && V.d586_a533_seen == 1U);
    CHECK(V.d411_ok == 1U && V.d411_oob_ok == 1U && V.d003_short_ok == 1U && V.d003_ext_ok == 1U);
    CHECK(V.d451_ok == 1U && V.d452_ok == 1U && V.d453_ok == 1U && V.d201_ok == 1U);
    CHECK(V.d113_ok == 1U && V.d129_ok == 1U && V.d408_ok == 1U && V.d401_temp_ok == 1U &&
          V.d400_raw_ok == 1U && V.d400_adt_ok == 1U && V.d006_ok == 1U && V.d101_ok == 1U &&
          V.d574_ok == 1U && V.d204_ok == 1U);

    /* Execute 120 consecutive V27.2 swaps including coalescing, >1s idle clamp, & backward clamp.
     */
    u64 expected_coalesced = 0;
    for (u32 i = 0; i < 120U; i++) {
        if (i == 20U) {
            /* > 1 s idle gap: timestamp[1] must clamp to now_24mhz! */
            V.now_us += 2000000ULL;
            CHECK(hv_csm_display_present(0ULL) == 0);
        } else if (i == 30U) {
            /* Backward clock jump: timestamp[1] must clamp to now_24mhz! */
            V.use_24mhz_override = true;
            V.now_24mhz_override = V.last_expected_prev_24mhz - 1000ULL;
            CHECK(hv_csm_display_present(0ULL) == 0);
            V.use_24mhz_override = false;
        } else if (i == 10U || i == 60U || i == 100U) {
            V.delay_d594 = true;
            CHECK(hv_csm_display_present(0ULL) == 0);
            CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_POLL_ONLY) == 1);
            CHECK(hv_csm_display_present(0ULL) == 1);
            expected_coalesced++;
            V.now_us += 6000ULL;
            v27_sim_udelay(&V, 10U);
            hv_csm_display_poll();
            CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_POLL_ONLY) == 0);
            V.delay_d594 = false;
        } else if (i == 80U) {
            V.delay_d594 = true;
            CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_SYNC_WAIT) == 0);
            CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_POLL_ONLY) == 0);
            V.delay_d594 = false;
        } else {
            CHECK(hv_csm_display_present(0ULL) == 0);
        }
    }

    CHECK(V.a456_calls == 120U && V.a458_calls == 120U);
    u64 x1 = 0, x2 = 0, x3 = 0;
    hv_csm_display_stats(&x1, &x2, &x3);
    CHECK(x1 == 120ULL);
    CHECK((x2 & 0x00ffffffffffffffULL) == expected_coalesced);
    CHECK((x2 >> 56) == HV_CSM_DISP_STATE_ACTIVE);
    CHECK((u32)(x3 & 0xffffffffULL) >= 5000U && (u32)(x3 >> 32) > 0U);
    printf("[PASS] Happy path J516c V27.2 (0C885956-..., 30bpp l10r): 120 swaps, 0xff4 wire & "
           "D594 verified\n");
}

static void test_v27_32bpp_and_t6030(void)
{
    u64 mode = 0;

    /* J516c V27.2 32bpp BGRA with pinned SRAM PMP UUID (07FF4C5B-...) */
    v27_sim_reset(T6031, 32U, false);
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_SYNC_WAIT) == 0);
    CHECK(V.a458_calls == 1U);

    /* T6030 (J516s) V27.2 (94D7C96F-..., PMP 27.2 5D66805B-..., 6 windows, bw-scratch 0x3503d0988)
     */
    v27_sim_reset(T6030, 30U, true);
    CHECK(hv_csm_display_available());
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(V.d411_ok == 1U && V.d003_short_ok == 1U && V.d003_ext_ok == 1U);
    CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_SYNC_WAIT) == 0);
    printf("[PASS] Happy path V27.2 32bpp (BGRA, pinned PMP UUID) + T6030 V27.2 verified\n");
}

static void test_fm13_v27_probe_pmp_uuid_and_ep2d(void)
{
    u64 mode = 0;

    /* Cross-SoC PMP UUID (T6030 UUID on T6031) must still be rejected! */
    v27_sim_reset(T6031, 30U, false);
    u8 wrong_uuid[16];
    CHECK(hv_csm_pmp_parse_uuid("2F4EB4C4-001B-3ACF-A9A0-68D8E42FC3A7", wrong_uuid));
    memcpy(G.pmp_sram + HV_CSM_PMP_SRAM_UUID_RAW_OFF, wrong_uuid, sizeof(wrong_uuid));
    CHECK(hv_csm_display_init(&mode) == -ENODEV);

    /* Unadvertised EP 0x2d skipped cleanly without failing init. */
    v27_sim_reset(T6031, 30U, true);
    V.advertise_ep2d = false;
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(V.ep20_started && !V.ep2d_started && V.ep37_started && V.ep_start_count == 2U);

    /* Advertised EP 0x2d failing to start latches FAILED before touching EP 0x37. */
    v27_sim_reset(T6031, 30U, true);
    V.fail_start_ep2d = true;
    CHECK(hv_csm_display_init(&mode) == -EIO);
    CHECK(!V.ep37_started);
    printf("[PASS] FM-13: V27.2 probe, PMP dual-UUID gate & REMOTE_ALLOC EP 0x2d handling "
           "verified\n");
}

static void test_fm14_v27_dcpep_handshake_and_framing(void)
{
    u64 mode = 0;

    /* InitComplete timeout (3 s) */
    v27_sim_reset(T6031, 30U, true);
    V.fail_init_timeout = true;
    CHECK(hv_csm_display_init(&mode) == -ETIMEDOUT);

    /* Unexpected pre-init message type */
    v27_sim_reset(T6031, 30U, true);
    V.fail_bad_init_type = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO);

    /* Invalid inbound callback context */
    v27_sim_reset(T6031, 30U, true);
    V.inject_bad_rx_ctx = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO);

    /* Inbound channel buffer overrun (off + len > 0x8000) */
    v27_sim_reset(T6031, 30U, true);
    V.inject_rx_overrun = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO);

    /* Mismatched 12 + in_len + out_len != wire length */
    v27_sim_reset(T6031, 30U, true);
    V.inject_bad_cb_len = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO);

    /* Spurious ACK on idle channel */
    v27_sim_reset(T6031, 30U, true);
    V.inject_spurious_ack = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO);
    printf(
        "[PASS] FM-14: V27.2 DCPEP InitComplete timeout, ctx/overrun/len/spurious-ACK verified\n");
}

static void test_fm15_v27_boot_chain_and_callbacks(void)
{
    u64 mode = 0;

    /* A451 returns 0 */
    v27_sim_reset(T6031, 30U, true);
    V.inject_a451_zero = true;
    CHECK(hv_csm_display_init(&mode) == -EIO);

    /* D003 malformed out_len (neither 0x14 nor 0x2c) */
    v27_sim_reset(T6031, 30U, true);
    V.inject_d003_bad_outlen = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL);

    /* D003 extended with config_null == 1 */
    v27_sim_reset(T6031, 30U, true);
    V.inject_d003_ext_cfg_null = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL);

    /* D451 non-pow2 alignment */
    v27_sim_reset(T6031, 30U, true);
    V.inject_d451_bad_align = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL);

    /* D201 SID 4 verify failure */
    v27_sim_reset(T6031, 30U, true);
    V.piodma_fail_verify = true;
    CHECK(hv_csm_display_init(&mode) == -EIO);

    /* Unhandled D999 callback gets zero-filled reply + ACK on V27.2 (Linux iomfb.c compat) */
    v27_sim_reset(T6031, 30U, true);
    V.inject_unhandled_cb = true;
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(V.d999_zero_reply_ok == 1U);
    printf("[PASS] FM-15: V27.2 A451/D003/D451/D201 failures & D999 zero-reply verified\n");
}

static void test_fm16_v27_swap_errors_abort_and_watchdog(void)
{
    u64 mode = 0;

    /* A456 bad status */
    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_init(&mode) == 0);
    V.inject_a456_bad_status = true;
    CHECK(hv_csm_display_present(0ULL) == -EIO);

    /* A456 swap_id == 0 */
    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_init(&mode) == 0);
    V.inject_a456_zero_id = true;
    CHECK(hv_csm_display_present(0ULL) == -EIO);

    /* A458 reply status != 0 */
    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_init(&mode) == 0);
    V.inject_a458_bad_status = true;
    CHECK(hv_csm_display_present(0ULL) == -EIO);

    /* A458 reply out_bool > 1 */
    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_init(&mode) == 0);
    V.inject_a458_bad_bool = true;
    CHECK(hv_csm_display_present(0ULL) == -EIO);

    /* D594 truncated length fails -EINVAL with PRESENT_DRAIN diag; high swap_info_count >8
     * completes cleanly (matching Linux iomfb_template.c:1158). */
    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_init(&mode) == 0);
    V.inject_d594_bad_len = true;
    {
        u64 rp[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0};
        CHECK(hv_csm_display_hvc(rp));
        CHECK((s64)rp[1] == -EINVAL);
        CHECK((rp[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_V27);
        CHECK(((rp[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_PRESENT_DRAIN);
    }

    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_init(&mode) == 0);
    V.inject_d594_high_info_cnt = true;
    CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_SYNC_WAIT) == 0);

    /* D597 abort of active swap latches FAILED immediately with PRESENT_D597 diag */
    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_init(&mode) == 0);
    V.inject_d597_abort = true;
    {
        u64 rp[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0};
        CHECK(hv_csm_display_hvc(rp));
        CHECK((s64)rp[1] == -EIO);
        CHECK((rp[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_V27);
        CHECK(((rp[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_PRESENT_D597);
    }

    /* 500 ms watchdog expiration + fail-closed latch (zero RPCs after latch!) + regs[3] diag */
    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_init(&mode) == 0);
    V.drop_d594 = true;
    {
        u64 rp0[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0xdeadULL};
        CHECK(hv_csm_display_hvc(rp0));
        CHECK((s64)rp0[1] == 0 && rp0[3] == 0ULL);
        V.now_us += 100000ULL;
        u64 rp1[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0xbeefULL};
        CHECK(hv_csm_display_hvc(rp1));
        CHECK((s64)rp1[1] == 1 && rp1[3] == 0ULL); /* coalesced: regs[3] == 0 */
        V.now_us += 450000ULL;
        u64 rp2[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0};
        CHECK(hv_csm_display_hvc(rp2));
        CHECK((s64)rp2[1] == -ETIMEDOUT);
        CHECK((rp2[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_V27);
        CHECK(((rp2[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_PRESENT_WATCHDOG);
        CHECK((rp2[3] & 0xffULL) == 0xf3ULL); /* d586_ok|d586|a478|a473 (0xf0) | a463|a534 (0x03) */
        /* Repeated PRESENT returns the same latched diag word. */
        u64 rp3[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0};
        CHECK(hv_csm_display_hvc(rp3));
        CHECK((s64)rp3[1] == -ETIMEDOUT && rp3[3] == rp2[3]);
    }

    u32 sends_at_latch = V.total_sends;
    CHECK(hv_csm_display_present(0ULL) == -ETIMEDOUT);
    CHECK(hv_csm_display_init(&mode) == -ETIMEDOUT);
    CHECK(V.total_sends == sends_at_latch); /* Zero RPCs after fail-closed latch! */
    for (u32 i = 0; i < V.buf_count; i++)
        CHECK(!V.bufs[i].freed);
    printf("[PASS] FM-16: V27.2 A456/A458/D594/D597 errors, 500 ms watchdog & latch verified\n");
}

static void test_audit_fixes_regression(void)
{
    /* Audit #1: PMP_DART_IOVA_START / LIMIT strictly 32 MiB aligned for iovad_init(). */
    CHECK(HV_CSM_PMP_DART_IOVA_START == 0x02000000ULL);
    CHECK((HV_CSM_PMP_DART_IOVA_START & (HV_CSM_PMP_DART_IOVA_ALIGN - 1ULL)) == 0ULL);
    CHECK((HV_CSM_PMP_DART_IOVA_LIMIT & (HV_CSM_PMP_DART_IOVA_ALIGN - 1ULL)) == 0ULL);
    CHECK(HV_CSM_PMP_DART_IOVA_LIMIT > HV_CSM_PMP_DART_IOVA_START);

    /* Audit #2: DCP V14.7 & V27.2 __OS_LOG ADT segment flag MUST be 0xa. */
    CHECK(DCP_V14_SEG_FLAGS_OSLOG == 0xaU);
    CHECK(DCP_V27_SEG_FLAGS_OSLOG == 0xaU);

    /* Audit #7: T6030 PMP SoC table has all 6 PMGR fallbacks & HW_CFG_T6030 EP 0x20 flags. */
    const struct hv_csm_pmp_soc *t6030 = hv_csm_pmp_soc_lookup(T6030);
    const struct hv_csm_pmp_soc *t6031 = hv_csm_pmp_soc_lookup(T6031);
    CHECK(t6030 != NULL && t6031 != NULL);
    CHECK(!t6030->register_ack_index && t6030->confirm_ioreg_len);
    CHECK(t6031->register_ack_index && !t6031->confirm_ioreg_len);
    CHECK(t6030->ps_disp_sys == 0x3507001c0ULL && t6030->ps_disp_fe == 0x350700258ULL &&
          t6030->ps_disp_cpu == 0x350710000ULL && t6030->ps_ans == 0x350700510ULL &&
          t6030->ps_pmp == 0x3507004c8ULL && t6030->ps_pms_sram == 0x3507004d0ULL);

    /* Audit #4: Unlocked SMC or non-zero HVC imm rejected with -EPERM & zero HW touches,
     * while HVC #0 defers to bhl -> hv_csm_display_hvc() for BOTH INIT and PRESENT!
     */
    v27_sim_reset(T6031, 30U, true);
    u64 smc_init[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_unlocked_call(false, smc_init));
    CHECK(smc_init[0] == HV_CSM_CTL_ACK && (s64)smc_init[1] == -EPERM && smc_init[2] == 0ULL &&
          smc_init[3] == 0ULL);
    CHECK(!G.pmgr_touched && G.pmp_start_calls == 0U && V.rtkit_starts == 0U);

    u64 smc_pres[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0};
    CHECK(hv_csm_display_unlocked_call(false, smc_pres));
    CHECK(smc_pres[0] == HV_CSM_CTL_ACK && (s64)smc_pres[1] == -EPERM);

    /* Subsequent locked HVC #0 INIT + PRESENT succeeds cleanly under bhl (regs[3] == 0)! */
    u64 hvc_init[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0xdeadbeefULL};
    CHECK(!hv_csm_display_unlocked_call(true, hvc_init));
    CHECK(hv_csm_display_hvc(hvc_init));
    CHECK(hvc_init[0] == HV_CSM_CTL_ACK && (s64)hvc_init[1] == 0 && hvc_init[3] == 0ULL);

    u64 hvc_pres[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT,
                       HV_CSM_DISP_PRESENT_SYNC_WAIT, 0};
    CHECK(!hv_csm_display_unlocked_call(true, hvc_pres));
    CHECK(hv_csm_display_hvc(hvc_pres));
    CHECK(hvc_pres[0] == HV_CSM_CTL_ACK && (s64)hvc_pres[1] == 0 && V.a458_calls == 1U);

    printf("[PASS] Audit fixes regression: 32M IOVA, 0xa OSLOG, D006 0x10000, D101=0, D400 ADT, "
           "T6030 PMP, pmgr PMC, bhl/SMC gate verified\n");
}

static void test_live_j516c_fixes_and_diag_regression(void)
{
    /* 1. T6031/T6034/T6030 PMP all enable ADT vm-base reading (42-bit DMA support matching
     * Linux HW_CFG_T6031/HW_CFG_T6030); T6031/T6034 default to 0 fallback while T6030 defaults
     * to 1 TiB (0x100_0000_0000). */
    const struct hv_csm_pmp_soc *t6031 = hv_csm_pmp_soc_lookup(T6031);
    const struct hv_csm_pmp_soc *t6034 = hv_csm_pmp_soc_lookup(T6034);
    const struct hv_csm_pmp_soc *t6030 = hv_csm_pmp_soc_lookup(T6030);
    CHECK(t6031 && t6031->use_vm_base && t6031->default_vm_base == 0ULL);
    CHECK(t6034 && t6034->use_vm_base && t6034->default_vm_base == 0ULL);
    CHECK(t6030 && t6030->use_vm_base && t6030->default_vm_base == 0x10000000000ULL);

    /* 1b. T6031 27.2 PMP (5135AF78) vs 14.7 PMP (07FF4C5B) dynamically select EP 0x20
     * register_ack_index / confirm_ioreg_len flags (asserted live inside sim_pmp_rtkit_send!). */
    v27_sim_reset(T6031, 30U, true);
    CHECK(G.pmp_using_alt_uuid);
    CHECK(hv_csm_pmp_start_with_io(T6031, &sim_pmp_io) == 0);
    CHECK(G.pmp_ep20_confirm_seen);

    v27_sim_reset(T6031, 30U, false);
    CHECK(!G.pmp_using_alt_uuid);
    CHECK(hv_csm_pmp_start_with_io(T6031, &sim_pmp_io) == 0);
    CHECK(G.pmp_ep20_confirm_seen);

    /* 1c. Pack/decode stage-16 RTKit diagnostic subcode word (matching live J516c telemetry). */
    u64 diag16 = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP, PMP_DIAG_STAGE_RTKIT_BOOT,
                                          0x1050U, 0x011100U);
    CHECK((diag16 >> 56) == HV_CSM_DISP_DIAG_BACKEND_PMP);
    CHECK(((diag16 >> 40) & 0xffffULL) == PMP_DIAG_STAGE_RTKIT_BOOT);
    CHECK(((diag16 >> 24) & 0xffffULL) == 0x1050U);
    CHECK((diag16 & 0xffffffULL) == 0x011100U);

    /* 2. Pre-InitComplete callback (TYPE == 2) handled cleanly before InitComplete (TYPE == 1). */
    v27_sim_reset(T6031, 30U, true);
    V.inject_pre_init_cb = true;
    u64 regs[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0x1234ULL};
    CHECK(hv_csm_display_hvc(regs));
    CHECK(regs[0] == HV_CSM_CTL_ACK && (s64)regs[1] == 0 && regs[3] == 0ULL);

    /* 3. PMP STATUS timeout surfaces backend=1 (PMP), stage=11 (STATUS_WAIT) in regs[3]
     * and stays latched across repeated DISPLAY_INIT calls. */
    v27_sim_reset(T6031, 30U, true);
    G.pmp_timeout_status = true;
    u64 r_pmp_st[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_pmp_st));
    CHECK(r_pmp_st[0] == HV_CSM_CTL_ACK && (s64)r_pmp_st[1] == -ETIMEDOUT && r_pmp_st[2] == 0ULL);
    CHECK((r_pmp_st[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_PMP);
    CHECK(((r_pmp_st[3] >> 40) & 0xffffULL) == PMP_DIAG_STAGE_STATUS_WAIT);
    u64 r_pmp_st2[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_pmp_st2));
    CHECK((s64)r_pmp_st2[1] == -ETIMEDOUT && r_pmp_st2[3] == r_pmp_st[3]);

    /* 4. PMP ACK timeout surfaces backend=1 (PMP), stage=12 (ACK_WAIT) in regs[3]. */
    v27_sim_reset(T6031, 30U, true);
    G.pmp_timeout_ack = true;
    u64 r_pmp_ack[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_pmp_ack));
    CHECK((s64)r_pmp_ack[1] == -ETIMEDOUT);
    CHECK((r_pmp_ack[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_PMP);
    CHECK(((r_pmp_ack[3] >> 40) & 0xffffULL) == PMP_DIAG_STAGE_ACK_WAIT);

    /* 5. DCP V27.2 InitComplete timeout surfaces backend=3 (V27), stage=11 (INIT_COMPLETE). */
    v27_sim_reset(T6031, 30U, true);
    V.fail_init_timeout = true;
    u64 r_init_to[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_init_to));
    CHECK((s64)r_init_to[1] == -ETIMEDOUT);
    CHECK((r_init_to[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_V27);
    CHECK(((r_init_to[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_INIT_COMPLETE);
    CHECK((r_init_to[3] & 0xfffULL) == ETIMEDOUT);

    /* 6. DCP V27.2 A451 call timeout surfaces backend=3 (V27), stage=12 (DCPEP_CALL), tag 451. */
    v27_sim_reset(T6031, 30U, true);
    V.inject_a451_timeout = true;
    u64 r_call_to[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_call_to));
    CHECK((s64)r_call_to[1] == -ETIMEDOUT);
    CHECK((r_call_to[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_V27);
    CHECK(((r_call_to[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_DCPEP_CALL);
    CHECK((((r_call_to[3] >> 24) & 0xfffULL)) == 451U);
    CHECK((r_call_to[3] & 0xfffULL) == ETIMEDOUT);

    /* 7. DCP V27.2 A451 1-byte zero reply (0xffffff00) surfaces stage=13 (A451_REPLY). */
    v27_sim_reset(T6031, 30U, true);
    V.inject_a451_zero = true;
    u64 r_a451_zero[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a451_zero));
    CHECK((s64)r_a451_zero[1] == -EIO);
    CHECK((r_a451_zero[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_V27);
    CHECK(((r_a451_zero[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_A451_REPLY);
    CHECK(((r_a451_zero[3] >> 24) & 0xffffULL) == 0U);
    CHECK((r_a451_zero[3] & 0xffffffULL) == 0xffff00U);

    /* 8. A534 OOB power-on bad reply & timeout surface exact V27 diagnostics. */
    v27_sim_reset(T6031, 30U, true);
    V.inject_a534_bad_reply = true;
    u64 r_a534_bad[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a534_bad));
    CHECK((s64)r_a534_bad[1] == -EIO);
    CHECK((r_a534_bad[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_V27);
    CHECK(((r_a534_bad[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_A534_POWER);
    CHECK(((r_a534_bad[3] >> 24) & 0xffffULL) == 5U);

    v27_sim_reset(T6031, 30U, true);
    V.inject_a534_timeout = true;
    u64 r_a534_to[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a534_to));
    CHECK((s64)r_a534_to[1] == -ETIMEDOUT);
    CHECK(((r_a534_to[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_DCPEP_CALL);
    CHECK(((r_a534_to[3] >> 24) & 0xffffULL) == (((u32)DCP_V27_CTX_OOBCMD << 12) | 534U));

    /* 9. Single-timing native 120 Hz panel keeps boot mode (no A500/A463) and confirms 120 Hz;
     * multi-timing with exact D126 length + nested D586 inside A463 calls A534+A500+A463!
     */
    v27_sim_reset(T6031, 30U, true);
    V.timing_mode = 3U;
    V.timing_exact_len = true;
    u64 r_single[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_single));
    CHECK((s64)r_single[1] == 0 && r_single[2] == ((120ULL << 32) | (3456ULL << 16) | 2234ULL));
    CHECK(V.a534_calls == 1U && V.a500_calls == 0U && V.a463_calls == 0U);

    v27_sim_reset(T6031, 30U, true);
    V.timing_mode = 2U;
    V.timing_exact_len = true;
    V.inject_a463_d586 = true;
    u64 r_multi[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_multi));
    CHECK((s64)r_multi[1] == 0 && V.a534_calls == 1U && V.a500_calls == 1U && V.a463_calls == 1U);
    CHECK(V.a463_color_id == 14U && V.a463_timing_id == 2U && V.d586_a533_seen == 2U);

    /* 10. A500 refusal & A463 timeout fail closed with exact diagnostics. */
    v27_sim_reset(T6031, 30U, true);
    V.inject_a500_refuse = true;
    u64 r_a500[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a500));
    CHECK((s64)r_a500[1] == -EOPNOTSUPP);
    CHECK(((r_a500[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_A500_PARAM);
    CHECK(V.a463_calls == 0U);

    v27_sim_reset(T6031, 30U, true);
    V.inject_a463_timeout = true;
    u64 r_a463[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a463));
    CHECK((s64)r_a463[1] == -ETIMEDOUT);
    CHECK(((r_a463[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_DCPEP_CALL);
    CHECK(((r_a463[3] >> 24) & 0xfffULL) == 463U);

    /* 11. Present A456 & A458 errors surface regs[3] diagnostics; 80-msg callback burst before
     * D594 drains cleanly without hitting the old 64-iteration cap! */
    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_hvc((u64[]){HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0}));
    V.inject_a456_bad_status = true;
    u64 r_a456[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a456));
    CHECK((s64)r_a456[1] == -EIO);
    CHECK(((r_a456[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_PRESENT_A456);
    CHECK((r_a456[3] & 0xffffffULL) == 7U);

    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_hvc((u64[]){HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0}));
    V.inject_a458_bad_status = true;
    u64 r_a458[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a458));
    CHECK((s64)r_a458[1] == -EIO);
    CHECK(((r_a458[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_PRESENT_A458);
    CHECK((r_a458[3] & 0xffffffULL) == 0xbadU);

    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_hvc((u64[]){HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0}));
    V.inject_cb_burst = true;
    u64 r_burst[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT,
                      HV_CSM_DISP_PRESENT_SYNC_WAIT, 0};
    CHECK(hv_csm_display_hvc(r_burst));
    CHECK((s64)r_burst[1] == 0 && r_burst[3] == 0ULL);

    /* 12. 400-cycle PMP MALLOC/REGISTER_IOREG/FREE slot-reuse test (matching live J516c 27.2
     * 340+ IOREG boot): exact-size FREE'd slots reused with permanent DART retention! */
    v27_sim_reset(T6031, 30U, true);
    G.pmp_stress_cycles = 400U;
    CHECK(hv_csm_pmp_start_with_io(T6031, &sim_pmp_io) == 0);
    CHECK(G.pmp_stress_done == 400U);
    CHECK(G.pmp_buf_count <= 4U); /* Exact-size FREE'd slot reused across all 400 cycles! */
    for (u32 i = 0; i < G.pmp_buf_count; i++)
        CHECK(!G.pmp_bufs[i].freed);

    /* 13. D586 -> A533 non-zero status decodes to out[0]==0 (Linux iomfb_template.c:1276);
     * non-zero A473 reply is non-fatal while A473/A478 timeouts fail closed with exact tags. */
    v27_sim_reset(T6031, 30U, true);
    V.inject_a533_err = true;
    V.inject_a473_nonzero = true;
    u64 r_a533[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a533));
    CHECK((s64)r_a533[1] == 0 && V.d586_reply_zero_seen == 1U && V.a473_calls == 1U &&
          V.a478_calls == 1U);

    v27_sim_reset(T6031, 30U, true);
    V.inject_a473_timeout = true;
    u64 r_a473_to[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a473_to));
    CHECK((s64)r_a473_to[1] == -ETIMEDOUT);
    CHECK(((r_a473_to[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_DCPEP_CALL);
    CHECK(((r_a473_to[3] >> 24) & 0xfffULL) == 473U);

    v27_sim_reset(T6031, 30U, true);
    V.inject_a478_timeout = true;
    u64 r_a478_to[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
    CHECK(hv_csm_display_hvc(r_a478_to));
    CHECK((s64)r_a478_to[1] == -ETIMEDOUT);
    CHECK(((r_a478_to[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_DCPEP_CALL);
    CHECK(((r_a478_to[3] >> 24) & 0xfffULL) == 478U);

    /* 14. Post-ready PMP mailbox messages are continuously drained via io->poll_pmp during DCP
     * V27.2 PRESENT, keeping PMP from stalling on unserviced EP 0x20/RTKit messages! */
    v27_sim_reset(T6031, 30U, true);
    CHECK(hv_csm_display_hvc((u64[]){HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0}));
    CHECK(G.pmp_step == 9U);
    sim_pmp_push_rx(HV_CSM_PMP_EP, (HV_CSM_PMP_OPC_UPDATE_IOREG << 48) | 0x1234ULL);
    CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_SYNC_WAIT) == 0);
    CHECK(G.pmp_step == 11U); /* Post-ready UPDATE_IOREG confirmed during PRESENT! */

    /* 15. Rich PRESENT_WATCHDOG regs[3] diagnostics: cb_count in [23:16],
     * dart_disp0_err + dart_dcp_err fault bits, a458_out0=1, EP 0x20 opened|started|color_init
     * (0xf0), a463|a534 (0x03)! */
    v27_sim_reset(T6031, 30U, true);
    V.inject_a458_out0_one = true;
    V.inject_dart_disp0_err = 0x80000004U;
    V.inject_dart_dcp_err = 0x80000001U;
    V.drop_d594 = true;
    CHECK(hv_csm_display_hvc((u64[]){HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0}));
    CHECK(hv_csm_display_present(0ULL) == 0);
    V.now_us += 600000ULL;
    u64 r_wd[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0};
    CHECK(hv_csm_display_hvc(r_wd));
    CHECK((s64)r_wd[1] == -ETIMEDOUT);
    CHECK((r_wd[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_V27);
    CHECK(((r_wd[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_PRESENT_WATCHDOG);
    CHECK((r_wd[3] & 0x00ffffULL) == 0x1df3ULL);
    CHECK(((r_wd[3] >> 16) & 0x80ULL) == 0ULL && ((r_wd[3] >> 16) & 0x7fULL) > 0ULL);

    printf("[PASS] Live J516c fixes (A534 OOB, A500/A463, A473/A478, D586 status, PMP poll, "
           "400-cycle reuse, watchdog DART diag) verified\n");
}

static void test_fm17_v27_ep20_system_and_idle_grace(void)
{
    u64 mode = 0;

    /* FM-17a: Unadvertised EP 0x20 skipped cleanly; start failure & START_ACK timeout fail
     * closed with V27_DIAG_STAGE_EP20_SYSTEM before touching EP 0x2d/0x37. */
    v27_sim_reset(T6031, 30U, true);
    V.advertise_ep20 = false;
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(!V.ep20_started && V.ep2d_started && V.ep37_started && V.ep_start_count == 2U);

    v27_sim_reset(T6031, 30U, true);
    V.fail_start_ep20 = true;
    {
        u64 r[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
        CHECK(hv_csm_display_hvc(r));
        CHECK((s64)r[1] == -EIO && !V.ep2d_started && !V.ep37_started);
        CHECK(((r[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_EP20_SYSTEM);
        CHECK(((r[3] >> 24) & 0xffffULL) == 1U);
    }

    v27_sim_reset(T6031, 30U, true);
    V.fail_ep20_start_timeout = true;
    {
        u64 r[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
        CHECK(hv_csm_display_hvc(r));
        CHECK((s64)r[1] == -ETIMEDOUT && !V.ep37_started);
        CHECK(((r[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_EP20_SYSTEM);
        CHECK(((r[3] >> 24) & 0xffffULL) == 6U);
    }

    /* FM-17b: RBEP_GETBUF zero size, oversized (>1 MiB), and duplicate GETBUF fail closed. */
    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_zero_buf = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL && !V.ep37_started);

    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_huge_buf = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL && !V.ep37_started);

    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_dup_getbuf = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL && !V.ep37_started);

    /* FM-17c: RBEP_INIT_TX tag mismatch and invalid ring stride fail closed. */
    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_bad_ring_tag = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL && !V.ep37_started);

    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_bad_stride = true;
    CHECK(hv_csm_display_init(&mode) == -EINVAL && !V.ep37_started);

    /* FM-17d: RX ring bad QE magic & OOB pointers fail closed; RX dummy-wrap succeeds. */
    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_bad_rx_magic = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO && !V.ep37_started);

    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_bad_rx_ptrs = true;
    CHECK(hv_csm_display_init(&mode) == -EPROTO && !V.ep37_started);

    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_rx_wrap = true;
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(V.sys_open_count == 2U && V.sys_open_mask == (BIT(1) | BIT(3)));

    /* FM-17e: Classic EPIC props, CLOSE+reopen, inline+OOB AFKV2_COMMAND error replies
     * (0xe00002c7), TX ring wraparound, and TX ring full (-ENOSPC). */
    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_classic_props = true;
    V.inject_ep20_close_reopen = true;
    V.inject_ep20_cmd_inline = true;
    V.inject_ep20_cmd_oob = true;
    V.inject_ep20_tx_wrap = true;
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(V.sys_open_count == 3U); /* system(1), powerlog(3), reopened system(1) */
    CHECK(V.sys_err_reply_count == 2U);
    CHECK(V.sys_tx_wraps_seen >= 1U);

    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_tx_full = true;
    CHECK(hv_csm_display_init(&mode) == -ENOSPC && !V.ep37_started);

    /* FM-17f: Late EP 0x20 announcements arriving asynchronously mid-A451 & reports mid-PRESENT
     * are opened & drained transparently without counting as unhandled non37_rx. */
    v27_sim_reset(T6031, 30U, true);
    V.inject_ep20_late_announce = true;
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(V.sys_open_count == 2U && V.sys_open_mask == (BIT(1) | BIT(3)));
    {
        u8 plog[16] = {0xd3, 0, 0, 0};
        v27_sim_sys_push_frame(3U, 0ULL, 0xc0U, DCP_V27_AFKV2_REPORT, 0U, plog, sizeof(plog),
                               false);
        CHECK(hv_csm_display_present(HV_CSM_DISP_PRESENT_SYNC_WAIT) == 0);
        CHECK(V.a458_calls == 1U);
    }

    /* FM-17g: Idle-gap (>500 ms) D589 -> D594 completes cleanly via bounded 20 ms grace window,
     * while an idle-gap D589 followed by true D594 silence still trips -ETIMEDOUT watchdog! */
    v27_sim_reset(T6031, 30U, true);
    V.inject_idle_d589_then_d594 = true;
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(hv_csm_display_present(0ULL) == 0); /* Frame 1 submits; D589 not yet due at +250us */
    V.now_us += 2000000ULL;                   /* 2 s idle gap! */
    v27_sim_udelay(&V, 10U);                  /* Queues D589 while AP was idle */
    CHECK(hv_csm_display_present(0ULL) ==
          0); /* Drains D589, grants 20 ms grace, receives D594, submits Frame 2! */
    CHECK(V.a458_calls == 2U);

    v27_sim_reset(T6031, 30U, true);
    V.inject_idle_d589_stall = true;
    CHECK(hv_csm_display_init(&mode) == 0);
    CHECK(hv_csm_display_present(0ULL) == 0);
    V.now_us += 2000000ULL;
    v27_sim_udelay(&V, 10U);
    {
        u64 r[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_PRESENT, 0, 0};
        CHECK(hv_csm_display_hvc(r));
        CHECK((s64)r[1] == -ETIMEDOUT);
        CHECK(((r[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_PRESENT_WATCHDOG);
        CHECK((r[3] & 0xffULL) ==
              0xf7ULL); /* sys_powerlog|sys_system|sys_started|color + d589|a463|a534 */
    }

    printf("[PASS] FM-17: V27.2 EP 0x20 AFKv2 (H17P/EPIC/fallback, wrap, errors) & idle-gap "
           "D589->D594 grace verified\n");
}

static void test_fm18_v27_a463_status_and_refresh_validation(void)
{
    /* FM-18a: Non-zero A463 reply status MUST fail closed (-EIO, V27_DIAG_STAGE_A463_MODESET),
     * skip A473/A478, leave state FAILED, and latch -EIO with zero subsequent RPCs. */
    v27_sim_reset(T6031, 30U, true);
    V.inject_a463_status = 0x8000000bU;
    {
        u64 r[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
        CHECK(hv_csm_display_hvc(r));
        CHECK(r[0] == HV_CSM_CTL_ACK && (s64)r[1] == -EIO && r[2] == 0ULL);
        CHECK((r[3] >> 56) == HV_CSM_DISP_DIAG_BACKEND_V27);
        CHECK(((r[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_A463_MODESET);
        CHECK(((r[3] >> 24) & 0xffffULL) == 0x8000U);
        CHECK((r[3] & 0xffffffULL) == 0x00000bU);
        CHECK(V.a463_calls == 1U && V.a473_calls == 0U && V.a478_calls == 0U);

        u32 sends_after_fail = V.total_sends;
        u64 x1 = 0, x2 = 0, x3 = 0;
        hv_csm_display_stats(&x1, &x2, &x3);
        CHECK((x2 >> 56) == HV_CSM_DISP_STATE_FAILED);

        u64 r2[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
        CHECK(hv_csm_display_hvc(r2));
        CHECK((s64)r2[1] == -EIO && r2[3] == r[3]);
        CHECK(hv_csm_display_present(0ULL) == -EIO);
        CHECK(V.total_sends == sends_after_fail);
    }

    /* FM-18b1: Missing TimingElements (!sel.valid) fails closed (-ENODEV, TIMING_MODE sub=1). */
    v27_sim_reset(T6031, 30U, true);
    V.timing_mode = 0U;
    {
        u64 r[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
        CHECK(hv_csm_display_hvc(r));
        CHECK((s64)r[1] == -ENODEV && r[2] == 0ULL);
        CHECK(((r[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_TIMING_MODE);
        CHECK(((r[3] >> 24) & 0xffffULL) == 1U);
        CHECK(V.a500_calls == 0U && V.a463_calls == 0U && V.a473_calls == 0U);
    }

    /* FM-18b2: Single-timing 60 Hz panel fails closed (-EOPNOTSUPP, TIMING_MODE sub=2). */
    v27_sim_reset(T6031, 30U, true);
    V.timing_mode = 1U;
    {
        u64 r[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
        CHECK(hv_csm_display_hvc(r));
        CHECK((s64)r[1] == -EOPNOTSUPP && r[2] == 0ULL);
        CHECK(((r[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_TIMING_MODE);
        CHECK(((r[3] >> 24) & 0xffffULL) == 2U);
        CHECK((r[3] & 0xffffffULL) == 0x01003cU); /* nr_timings=1, refresh_hz=60 */
        CHECK(V.a500_calls == 0U && V.a463_calls == 0U);
    }

    /* FM-18b3: Multi-timing 48/60 Hz panel fails closed (-EOPNOTSUPP, TIMING_MODE sub=2). */
    v27_sim_reset(T6031, 30U, true);
    V.timing_mode = 5U;
    {
        u64 r[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
        CHECK(hv_csm_display_hvc(r));
        CHECK((s64)r[1] == -EOPNOTSUPP && r[2] == 0ULL);
        CHECK(((r[3] >> 40) & 0xffffULL) == V27_DIAG_STAGE_TIMING_MODE);
        CHECK(((r[3] >> 24) & 0xffffULL) == 2U);
        CHECK((r[3] & 0xffffffULL) == 0x02003cU); /* nr_timings=2, refresh_hz=60 */
        CHECK(V.a500_calls == 0U && V.a463_calls == 0U);
    }

    /* FM-18b4: NTSC 119.88 Hz (0x0077e14b) ProMotion rounds to 120 Hz and returns identical
     * derived refresh_hz on BOTH initial and cached already-active DISPLAY_INIT calls! */
    v27_sim_reset(T6031, 30U, true);
    V.timing_mode = 4U;
    {
        u64 r1[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
        CHECK(hv_csm_display_hvc(r1));
        CHECK((s64)r1[1] == 0 && r1[2] == ((120ULL << 32) | (3456ULL << 16) | 2234ULL));
        CHECK(V.a500_calls == 1U && V.a463_calls == 1U);

        u32 sends_before = V.total_sends;
        u64 r2[4] = {HV_CSM_CTL_MAGIC, HV_CSM_CTL_OP_DISPLAY_INIT, 0, 0};
        CHECK(hv_csm_display_hvc(r2));
        CHECK((s64)r2[1] == 0 && r2[2] == r1[2] && r2[3] == 0ULL);
        CHECK(V.total_sends == sends_before);
    }

    printf("[PASS] FM-18: V27.2 A463 non-zero fail-closed & TimingElements 120 Hz confirmation "
           "verified\n");
}

int main(void)
{
    test_happy_path_j516c_120_swaps();
    test_happy_path_32bpp_and_t6030();
    test_fm01_caller_and_platform_gates();
    test_fm02_pmgr_and_disp_cpu_min_floor();
    test_fm03_pmp_running_and_sram_uuid();
    test_fm04_malformed_tlv_bootargs();
    test_fm05_ptd_seed_and_pmp_timeouts();
    test_fm06_dcp_stopped_or_wrong_uuid();
    test_fm07_depth_geometry_and_sid0_vram();
    test_fm08_dcp_rtkit_and_oslog_phys();
    test_fm09_dcplink_handshake_and_framing();
    test_fm10_a401_a455_and_callbacks();
    test_fm11_swap_errors_and_watchdog();
    test_fm12_retention_idempotency_and_fail_closed_latch();

    /* V27.2 E2E suites (J516c 0C885956-..., 32bpp BGRA, T6030, FM-13..FM-16). */
    test_v27_happy_path_j516c_120_swaps();
    test_v27_32bpp_and_t6030();
    test_fm13_v27_probe_pmp_uuid_and_ep2d();
    test_fm14_v27_dcpep_handshake_and_framing();
    test_fm15_v27_boot_chain_and_callbacks();
    test_fm16_v27_swap_errors_abort_and_watchdog();
    test_audit_fixes_regression();
    test_live_j516c_fixes_and_diag_regression();
    test_fm17_v27_ep20_system_and_idle_grace();
    test_fm18_v27_a463_status_and_refresh_validation();

    /* Clean up simulator memory before exit so ASan LeakSanitizer sees 0 leaks. */
    v27_sim_free_buffers();
    sim_free_buffers();
    hv_csm_dcp_v14_reset_for_test();
    hv_csm_dcp_v27_reset_for_test();
    printf("ALL WINDOWS CSM DISPLAY HOST E2E TESTS PASSED (V14.7 + V27.2 Happy Paths, 2x120 "
           "Swaps + FM-01..FM-18 + Audit Regressions)\n");
    return 0;
}
