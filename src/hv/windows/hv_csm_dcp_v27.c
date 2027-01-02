/* SPDX-License-Identifier: MIT */
/*
 * Apple M3 Pro/Max (T6031/T6034/T6030) DCP V27.2 backend for standalone CSM ProMotion 120 Hz.
 *
 * Implements classic DCPEP (EP 0x37, 0x100000 shmem, SetShmem/InitComplete, 6 x 32 KiB
 * channels) with V27.2 renumbered AP methods (A451/A477/client-open/A462, A456/A458 0xff4 B
 * swaps with 24 MHz continuous timestamps, D594 0x730 B completion, D003 bw-scratch, D411
 * disp-0..disp-N windows, D451 20 B alloc, D201 16 B same-IOVA PIODMA map), zero-copy /vram
 * SID 0 preservation, async 1-in-flight coalescing + 500 ms watchdog, permanent buffer
 * retention, and a strict fail-closed latch.
 */

#include "hv_csm_dcp_v27.h"
#include "hv_csm_pmp.h"

#ifndef HV_CSM_DISPLAY_HOST_TEST
#include "adt.h"
#include "asc.h"
#include "cpu_regs.h"
#include "dart.h"
#include "hv.h"
#include "iova.h"
#include "malloc.h"
#include "memory.h"
#include "rtkit.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"
#else
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#ifndef T6030
#define T6030 0x6030
#define T6031 0x6031
#define T6034 0x6034
#endif
#ifndef SZ_16K
#define SZ_16K 0x4000U
#endif
#ifndef ALIGN_UP
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#endif
#endif

#define DCP_V27_SID_DISP            0U
#define DCP_V27_SID_PIODMA          4U
#define DCP_V27_SID_DCP             5U
#define DCP_V27_ASC_CPU_CONTROL     0x44U
#define DCP_V27_ASC_CPU_CONTROL_RUN BIT(4)
#define DCP_V27_RTKIT_RETRIES       4U
#define DCP_V27_CLOCK_ID_BASE       256U
#define DCP_V27_IOVA_WINDOW_SIZE    (128ULL * 1024ULL * 1024ULL)
#define DCP_V27_DART_T8110_ERROR    0x100U

#define DCP_V27_MAX_BUFFERS     64U
#define DCP_V27_MAX_BUFFER_SIZE (32ULL * 1024ULL * 1024ULL)
#define DCP_V27_MAX_TOTAL_BYTES (64ULL * 1024ULL * 1024ULL)
#define DCP_V27_MAX_PROPS       128U
#define DCP_V27_MAX_RAW_PROPS   48U
#define DCP_V27_MAX_RAW_SIZE    (128U * 1024U)
#define DCP_V27_RAW_POOL_SIZE   (256U * 1024U)
#define DCP_V27_CB_SCRATCH_SIZE 0x2000U
#define DCP_V27_TX_REGIONS      4U
#define DCP_V27_DFB_REGION_CAP  (128ULL * 1024ULL * 1024ULL)
#define DCP_V27_DRAIN_MAX_ITERS 1024U
#define DCP_V27_SYS_MAX_BUF_SZ  (1024U * 1024U)
#define DCP_V27_SYS_MAX_OPENED  16U
#define DCP_V27_RBEP_DVA_MASK   0x0000ffffffffffffULL

/* Per-SoC qualified V27.2 DCP firmware descriptors (verified against Linux t6031/t6030-dcp.dtsi).
 */
static const struct hv_csm_dcp_v27_soc v27_soc_table[] = {
    {
        .chip_id = T6031,
        .name = "T6031",
        .dcp_uuid = "0C885956-0484-36CA-97D6-0255FA2D4F9E",
        .default_vm_base = 0x10000000000ULL,
        .default_clock_rate = 712000000ULL,
        .nr_disp_regs = 5U,
        .disp_regs =
            {
                {0x384000000ULL, 0x4000000ULL},
                {0x385320000ULL, 0x4000ULL},
                {0x385344000ULL, 0x4000ULL},
                {0x386800000ULL, 0x800000ULL},
                {0x2903d0000ULL, 0x4000ULL},
            },
        .bw_scratch_index = 4U,
        .bw_scratch_offset = 0x1208U,
    },
    {
        .chip_id = T6034,
        .name = "T6034",
        .dcp_uuid = "0C885956-0484-36CA-97D6-0255FA2D4F9E",
        .default_vm_base = 0x10000000000ULL,
        .default_clock_rate = 712000000ULL,
        .nr_disp_regs = 5U,
        .disp_regs =
            {
                {0x384000000ULL, 0x4000000ULL},
                {0x385320000ULL, 0x4000ULL},
                {0x385344000ULL, 0x4000ULL},
                {0x386800000ULL, 0x800000ULL},
                {0x2903d0000ULL, 0x4000ULL},
            },
        .bw_scratch_index = 4U,
        .bw_scratch_offset = 0x1208U,
    },
    {
        .chip_id = T6030,
        .name = "T6030",
        .dcp_uuid = "94D7C96F-63F6-3D8A-B208-B3D8E2D3621E",
        .default_vm_base = 0x10000000000ULL,
        .default_clock_rate = 712000000ULL,
        .nr_disp_regs = 6U,
        .disp_regs =
            {
                {0x28c000000ULL, 0x690000ULL},
                {0x28c800000ULL, 0x690000ULL},
                {0x28d320000ULL, 0x4000ULL},
                {0x28d344000ULL, 0x4000ULL},
                {0x28e800000ULL, 0x800000ULL},
                {0x3503d0000ULL, 0x4000ULL},
            },
        .bw_scratch_index = 5U,
        .bw_scratch_offset = 0x988U,
    },
};

struct dcp_v27_buffer {
    void *cpu;
    u64 phys;
    u64 iova;
    size_t size;
    bool piodma_mapped;
    bool retired;
};

struct dcp_v27_prop {
    u32 service;
    char key[64];
    u64 value;
};

struct dcp_v27_raw_prop {
    u32 service;
    char key[64];
    u32 data_off;
    u32 size;
};

struct dcp_v27_afk_ring {
    u8 *rptr;
    u8 *wptr;
    u8 *buf;
    u32 bufsz;
    u32 stride;
    bool ready;
};

static struct {
    bool probed;
    bool active;
    bool failed;
    int latched_err;
    u64 latched_diag;
    u64 hw_diag;
    u16 last_cb_num;
    u8 last_cb_ctx;
    u32 last_cb_in_sz;
    u32 cb_count;
    u32 d594_count;
    u32 d589_count;
    u32 d586_calls;
    bool d586_ok;
    u32 non37_rx_count;
    u32 last_call_tag;
    u8 last_a458_out0;
    bool a534_called;
    bool a463_called;
    u32 a463_status;
    bool a473_called;
    u32 a473_status;
    bool a478_called;
    u32 refresh_hz;

    const struct hv_csm_dcp_v27_soc *soc;
    const struct hv_csm_dcp_v27_io *io;
    struct hv_csm_dcp_v27_probe_info probe_info;

    /* Classic DCPEP 1 MiB shared memory (permanently retained). */
    u8 *shmem;
    u64 shmem_phys;
    u64 shmem_iova;

    /* SYSTEM_ENDPOINT (EP 0x20) AFKv2 transport state (permanently retained DMA buffer). */
    u8 *sys_buf;
    u64 sys_buf_phys;
    u64 sys_buf_iova;
    u32 sys_buf_size;
    u16 sys_buf_tag;
    struct dcp_v27_afk_ring sys_tx;
    struct dcp_v27_afk_ring sys_rx;
    u8 *sys_rx_scratch;
    u32 sys_rx_scratch_cap;
    u8 sys_qe_seq;
    u16 sys_last_rbep_type;
    bool sys_started;
    bool sys_system_opened;
    bool sys_powerlog_opened;
    u16 sys_opened_ifaces[DCP_V27_SYS_MAX_OPENED];
    u32 sys_opened_count;
    u32 sys_rx_count;

    /* Per-TX-region stacking cursors (non-overlapping across nested calls). */
    u32 tx_cursor[DCP_V27_TX_REGIONS];

    /* Active callback nesting stack (stores inbound origin context). */
    u8 cb_ctx_stack[DCP_V27_MAX_CALL_DEPTH];
    u32 cb_depth;

    /* Default framebuffer metadata reported during D120 boot chain. */
    u32 dfb_compression;
    bool dfb_compression_valid;
    u32 dfb_format;
    bool dfb_format_valid;

    /* Permanent D451/D201 buffer registry (never freed/unmapped). */
    struct dcp_v27_buffer buffers[DCP_V27_MAX_BUFFERS];
    u32 buffer_count;
    size_t buffer_bytes;

    /* Property store and chunked property reassembly (allocated once in init()). */
    struct dcp_v27_prop props[DCP_V27_MAX_PROPS];
    u32 prop_count;
    struct dcp_v27_raw_prop raw_props[DCP_V27_MAX_RAW_PROPS];
    u32 raw_count;
    u8 *raw_pool;
    u32 raw_pool_used;
    u8 *chunk_buf;
    bool chunk_active;
    u32 chunk_size;
    u32 chunk_offset;
    u8 *cb_out_scratch;

    /* Pre-encoded static surface records and swap wire buffer. */
    u8 surface[DCP_V27_SURFACE_SIZE];
    u8 cur_surface[DCP_V27_SURFACE_SIZE];
    u8 swap_buf[DCP_V27_SWAP_SIZE];
    bool surfaces_cleared;

    /* Multi-M-series slot assignment & XRGB alpha quirk. */
    u8 primary_slot;
    u8 cursor_slot;
    bool xrgb_is_alpha;

    /* Static display arenas mapped in dart-disp0 SID 0 + plane state. */
    struct hv_csm_display_arena arenas[HV_CSM_DISP_MAX_ARENAS];
    struct hv_csm_display_plane_cfg gop_primary;
    struct hv_csm_display_plane_cfg cur_primary;
    struct hv_csm_display_plane_cfg cur_cursor;
    bool hw_cursor_visible;
    bool submitted_cursor_visible;
    bool guest_arena_active;
    bool submitted_guest_arena;
    bool link_dead;
    bool restoring_gop;

    /* 4-state non-blocking async swap pipeline & 24 MHz pacing state. */
    enum hv_csm_dcp_swap_state swap_state;
    bool swap_inflight;
    bool pending_commit;
    u32 swap_tx_off;
    u32 swap_tx_in_len;
    u32 swap_tx_out_len;
    u64 swap_rpc_sent_us;
    u32 pending_swap_id;
    u32 early_d594_id;
    u64 pending_submit_24mhz;
    u32 inflight_swap_id;
    u64 swap_submit_us;
    u64 prev_submit_24mhz;
    u64 swaps_completed;
    u64 coalesced_count;
    u32 last_swap_us;
    u32 max_swap_us;
    u32 backlight_factor;

    /* Lockless atomic VSYNC_INFO & BSP poll-rate telemetry. */
    u64 vblank_seq;
    u64 last_d594_24mhz;
    u64 vsync_state_flags;
    u32 desired_poll_hz;
} v27_st;

static const struct hv_csm_dcp_v27_io *v27_get_io(void);

static inline u16 v27_get_le16(const u8 *p)
{
    return (u16)p[0] | ((u16)p[1] << 8);
}

static inline u32 v27_get_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static inline u64 v27_get_le64(const u8 *p)
{
    return (u64)v27_get_le32(p) | ((u64)v27_get_le32(p + 4U) << 32);
}

static inline void v27_put_le16(u8 *p, u16 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
}

static inline void v27_put_le32(u8 *p, u32 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
    p[2] = (u8)((v >> 16) & 0xffU);
    p[3] = (u8)((v >> 24) & 0xffU);
}

static inline void v27_put_le64(u8 *p, u64 v)
{
    v27_put_le32(p, (u32)(v & 0xffffffffULL));
    v27_put_le32(p + 4U, (u32)(v >> 32));
}

static inline bool v27_is_pow2(u32 v)
{
    return v != 0U && (v & (v - 1U)) == 0U;
}

static bool v27_has_nul(const u8 *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (buf[i] == 0U)
            return true;
    }
    return false;
}

static void v27_publish_vsync_state(void)
{
    u64 flags = HV_CSM_DISP_VSYNC_STATE_OFF;
    u32 hz = 0U;

    if (v27_st.failed) {
        flags = HV_CSM_DISP_VSYNC_STATE_FAILED;
    } else if (v27_st.active) {
        flags = HV_CSM_DISP_VSYNC_STATE_ACTIVE;
        if (v27_st.swap_state != HV_CSM_DCP_SWAP_IDLE) {
            flags |= HV_CSM_DISP_VSYNC_SWAP_INFLIGHT;
            hz = (v27_st.swap_state == HV_CSM_DCP_SWAP_INFLIGHT) ? 1000U : 4000U;
        }
        if (v27_st.pending_commit) {
            flags |= HV_CSM_DISP_VSYNC_PENDING;
            if (!hz)
                hz = 4000U;
        }
    } else if (v27_st.probed) {
        flags = HV_CSM_DISP_VSYNC_STATE_INIT;
    }

    __atomic_store_n(&v27_st.vsync_state_flags, flags, __ATOMIC_RELEASE);
    __atomic_store_n(&v27_st.desired_poll_hz, hz, __ATOMIC_RELEASE);
}

static int v27_restore_gop_sync(void);

static void v27_fail_ex(int err, bool recoverable)
{
    if (err >= 0)
        err = -EIO;
    bool can_restore = recoverable && !v27_st.restoring_gop && !v27_st.link_dead && v27_st.active &&
                       (v27_st.guest_arena_active || v27_st.hw_cursor_visible);
    if (!v27_st.failed) {
        v27_st.failed = true;
        v27_st.latched_err = err;
    }
    if (!recoverable)
        v27_st.link_dead = true;
    v27_st.active = false;
    v27_st.swap_inflight = false;
    v27_st.swap_state = HV_CSM_DCP_SWAP_IDLE;
    v27_st.pending_commit = false;
    v27_publish_vsync_state();

    if (can_restore)
        (void)v27_restore_gop_sync();
}

static void v27_fail(int err)
{
    v27_fail_ex(err, false);
}

static void v27_fail_recoverable(int err)
{
    v27_fail_ex(err, true);
}

enum v27_diag_stage {
    V27_DIAG_STAGE_PMP = 1,
    V27_DIAG_STAGE_SCRATCH = 2,
    V27_DIAG_STAGE_DART_DCP = 3,
    V27_DIAG_STAGE_DART_PIODMA = 4,
    V27_DIAG_STAGE_IOVA_SETUP = 5,
    V27_DIAG_STAGE_RTKIT_BOOT = 6,
    V27_DIAG_STAGE_EP2D = 7,
    V27_DIAG_STAGE_EP37 = 8,
    V27_DIAG_STAGE_SHMEM_ALLOC = 9,
    V27_DIAG_STAGE_SET_SHMEM = 10,
    V27_DIAG_STAGE_INIT_COMPLETE = 11,
    V27_DIAG_STAGE_DCPEP_CALL = 12,
    V27_DIAG_STAGE_A451_REPLY = 13,
    V27_DIAG_STAGE_DRAIN = 14,
    V27_DIAG_STAGE_A534_POWER = 15,
    V27_DIAG_STAGE_A500_PARAM = 16,
    V27_DIAG_STAGE_A463_MODESET = 17,
    V27_DIAG_STAGE_PRESENT_DRAIN = 18,
    V27_DIAG_STAGE_PRESENT_WATCHDOG = 19,
    V27_DIAG_STAGE_PRESENT_A456 = 20,
    V27_DIAG_STAGE_PRESENT_A458 = 21,
    V27_DIAG_STAGE_PRESENT_D597 = 22,
    V27_DIAG_STAGE_EP20_SYSTEM = 23,
    V27_DIAG_STAGE_TIMING_MODE = 24,
    V27_DIAG_STAGE_MAP_ARENA = 25,
};

static inline void v27_record_diag(u16 stage, u16 sub, u32 detail)
{
    if (!v27_st.latched_diag)
        v27_st.latched_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V27, stage, sub, detail);
}

static u16 v27_tag_num(u32 tag)
{
    u8 d2 = (u8)((tag >> 16) & 0xffU);
    u8 d1 = (u8)((tag >> 8) & 0xffU);
    u8 d0 = (u8)(tag & 0xffU);
    if (d2 >= (u8)'0' && d2 <= (u8)'9' && d1 >= (u8)'0' && d1 <= (u8)'9' && d0 >= (u8)'0' &&
        d0 <= (u8)'9')
        return (u16)((d2 - (u8)'0') * 100U + (d1 - (u8)'0') * 10U + (d0 - (u8)'0'));
    return (u16)(tag & 0xfffU);
}

static u64 v27_now_24mhz(void)
{
    u64 v = 0;
    if (v27_st.io->now_24mhz)
        v = v27_st.io->now_24mhz(v27_st.io->ctx);
    else if (v27_st.io->now_us)
        v = v27_st.io->now_us(v27_st.io->ctx) * 24ULL;
    return v ? v : 1ULL;
}

const struct hv_csm_dcp_v27_soc *hv_csm_dcp_v27_soc_lookup(u32 id)
{
    for (size_t i = 0; i < ARRAY_SIZE(v27_soc_table); i++) {
        if (v27_soc_table[i].chip_id == id)
            return &v27_soc_table[i];
    }
    return NULL;
}

u64 hv_csm_dcp_v27_clamp_prev_time(u64 now_24mhz, u64 prev_24mhz)
{
    if (!prev_24mhz || prev_24mhz > now_24mhz)
        return now_24mhz;
    /* Clamp delta to 8.0 ms @ 24 MHz (192000 ticks) to prevent 80 Hz ProMotion downshift. */
    if (now_24mhz - prev_24mhz > DCP_V27_PROMOTION_CLAMP_24MHZ)
        return now_24mhz - DCP_V27_PROMOTION_CLAMP_24MHZ;
    return prev_24mhz;
}

static void v27_put_rect(u8 *dst, const struct hv_csm_disp_rect *r)
{
    v27_put_le32(dst + 0U, r->x);
    v27_put_le32(dst + 4U, r->y);
    v27_put_le32(dst + 8U, r->w);
    v27_put_le32(dst + 12U, r->h);
}

static inline u32 v27_fmt_to_fourcc(u32 fmt)
{
    return (fmt == HV_CSM_DISP_FMT_L10R) ? DCP_V27_FORMAT_L10R : DCP_V27_FORMAT_BGRA;
}

bool hv_csm_dcp_v27_encode_surface_ex(u8 out[DCP_V27_SURFACE_SIZE], u32 stride, u32 width,
                                      u32 height, u32 fourcc, u8 colorspace, bool is_premultiplied)
{
    if (fourcc != DCP_V27_FORMAT_L10R && fourcc != DCP_V27_FORMAT_BGRA)
        return false;

    if (!out || !width || !height || width > 16384U || height > 16384U || (stride & 63U) != 0U ||
        stride < width * 4U)
        return false;

    u64 bytes64 = (u64)stride * (u64)height;
    if (bytes64 == 0ULL || bytes64 > 0xffffffffULL)
        return false;
    u32 bytes = (u32)bytes64;

    memset(out, 0, DCP_V27_SURFACE_SIZE);
    out[0x002U] = is_premultiplied ? 1U : 0U; /* is_premultiplied */
    v27_put_le32(out + 0x003U, 1U);           /* plane_cnt */
    v27_put_le32(out + 0x007U, 1U);           /* plane_cnt2 */
    v27_put_le32(out + 0x00bU, fourcc);
    out[0x013U] = 13U;        /* DCP_XFER_FUNC_SDR (sRGB) */
    out[0x014U] = colorspace; /* 2=BT.709 or 12=P3_D65 */
    v27_put_le32(out + 0x015U, stride);
    v27_put_le16(out + 0x019U, 4U); /* pix_size = 4 B/elem (fw27 element geometry) */
    out[0x01bU] = 1U;               /* pel_w */
    out[0x01cU] = 1U;               /* pel_h */
    v27_put_le32(out + 0x021U, width);
    v27_put_le32(out + 0x025U, height);
    v27_put_le32(out + 0x029U, bytes);
    v27_put_le64(out + 0x051U, 1ULL); /* has_comp */
    /* Plane 0 descriptor at +0x059 */
    v27_put_le32(out + 0x059U, width);
    v27_put_le32(out + 0x05dU, height);
    v27_put_le32(out + 0x069U, stride);
    v27_put_le32(out + 0x06dU, bytes);
    v27_put_le16(out + 0x071U, 4U);   /* tile_size = 4 B/elem */
    out[0x073U] = 1U;                 /* tile_w */
    out[0x074U] = 1U;                 /* tile_h */
    v27_put_le64(out + 0x149U, 1ULL); /* has_planes */
    /* has_compr_info at +0x1ed remains 0 for linear uncompressed surfaces. */
    return true;
}

bool hv_csm_dcp_v27_encode_surface(u8 out[DCP_V27_SURFACE_SIZE], u32 stride, u32 width, u32 height,
                                   u32 depth)
{
    u32 format;
    if (depth == 30U)
        format = DCP_V27_FORMAT_L10R;
    else if (depth == 32U)
        format = DCP_V27_FORMAT_BGRA;
    else
        return false;

    return hv_csm_dcp_v27_encode_surface_ex(out, stride, width, height, format,
                                            HV_CSM_DISP_CS_BT709, true);
}

void hv_csm_dcp_v27_encode_swap_ex(u8 out[DCP_V27_SWAP_SIZE], u32 swap_id, u8 primary_slot,
                                   u8 cursor_slot, const struct hv_csm_display_plane_cfg *pri,
                                   const u8 pri_surface[DCP_V27_SURFACE_SIZE],
                                   const struct hv_csm_display_plane_cfg *cur,
                                   const u8 cur_surface[DCP_V27_SURFACE_SIZE], bool include_cursor,
                                   u64 now_24mhz, u64 prev_24mhz, bool first_swap)
{
    u64 ts = now_24mhz ? now_24mhz : 1ULL;
    u64 prev_ts = hv_csm_dcp_v27_clamp_prev_time(ts, prev_24mhz);
    u32 enabled;

    if (primary_slot >= DCP_V27_SWAP_SURFACES)
        primary_slot = 0U;
    if (cursor_slot >= DCP_V27_SWAP_SURFACES || cursor_slot == primary_slot)
        cursor_slot = (primary_slot == 0U) ? 1U : 3U;

    if (first_swap) {
        u32 clear_mask = (primary_slot >= 2U) ? 0x0000000fU : 0x00000007U;
        enabled = DCP_V27_SWAP_SET_BACKGROUND | clear_mask | (1U << primary_slot);
    } else {
        enabled = (1U << primary_slot);
    }
    if (include_cursor)
        enabled |= (1U << cursor_slot);

    memset(out, 0, DCP_V27_SWAP_SIZE);

    /* V27.2 continuous 24 MHz timestamps at slots 0, 1, and 6 (+0x00, +0x08, +0x30). */
    v27_put_le64(out + DCP_V27_SWAP_TIMESTAMP(0U), ts);
    v27_put_le64(out + DCP_V27_SWAP_TIMESTAMP(1U), prev_ts);
    v27_put_le64(out + DCP_V27_SWAP_TIMESTAMP(6U), ts);

    v27_put_le32(out + DCP_V27_SWAP_ID_OFF, swap_id);
    /* surf_ids[0..3] remain 0 on H17P/V27. */

    v27_put_le32(out + DCP_V27_SWAP_ENABLED_OFF, enabled);
    v27_put_le32(out + DCP_V27_SWAP_COMPLETED_OFF, enabled);
    v27_put_le32(out + DCP_V27_SWAP_BACKGROUND_OFF, first_swap ? DCP_V27_SWAP_BACKGROUND_VAL : 0U);

    out[DCP_V27_SWAP_NULL_OFF] = 0U;
    for (u32 i = 0U; i < DCP_V27_SWAP_SURFACES; i++)
        out[DCP_V27_SWAP_SURF_NULL(i)] = 1U;

    if (pri && pri_surface) {
        v27_put_rect(out + DCP_V27_SWAP_SRC(primary_slot), &pri->src);
        v27_put_rect(out + DCP_V27_SWAP_DST(primary_slot), &pri->dst);
        memcpy(out + DCP_V27_SWAP_SURFACE(primary_slot), pri_surface, DCP_V27_SURFACE_SIZE);
        v27_put_le64(out + DCP_V27_SWAP_IOVA(primary_slot), pri->iova);
        out[DCP_V27_SWAP_SURF_NULL(primary_slot)] = 0U;
    }

    if (include_cursor && cur && cur->visible && cur_surface) {
        v27_put_rect(out + DCP_V27_SWAP_SRC(cursor_slot), &cur->src);
        v27_put_rect(out + DCP_V27_SWAP_DST(cursor_slot), &cur->dst);
        memcpy(out + DCP_V27_SWAP_SURFACE(cursor_slot), cur_surface, DCP_V27_SURFACE_SIZE);
        v27_put_le64(out + DCP_V27_SWAP_IOVA(cursor_slot), cur->iova);
        out[DCP_V27_SWAP_SURF_NULL(cursor_slot)] = 0U;
    }

    out[DCP_V27_SWAP_UNKOUTBOOL_NULL] = 0U;
    out[DCP_V27_SWAP_UNKPTR_NULL] = 1U;
    out[DCP_V27_SWAP_UNKOUT_NULL] = 1U;
}

void hv_csm_dcp_v27_encode_swap(u8 out[DCP_V27_SWAP_SIZE], u32 swap_id,
                                const u8 surface[DCP_V27_SURFACE_SIZE], u64 fb_iova, u32 width,
                                u32 height, u64 now_24mhz, u64 prev_24mhz, bool first_swap)
{
    struct hv_csm_display_plane_cfg pri = {
        .visible = true,
        .is_premultiplied = true,
        .iova = fb_iova,
        .surf_w = width,
        .surf_h = height,
        .src = {0U, 0U, width, height},
        .dst = {0U, 0U, width, height},
    };
    hv_csm_dcp_v27_encode_swap_ex(out, swap_id, 0U, 1U, &pri, surface, NULL, NULL, false, now_24mhz,
                                  prev_24mhz, first_swap);
}

/* ---- Classic DCPEP framing helpers ---- */

static inline u64 v27_msg_set_shmem(u64 dva)
{
    return DCP_V27_MSG_TYPE_SET_SHMEM | (DCP_V27_SETSHMEM_FLAG_SET << 4) | (dva << 16);
}

static inline u64 v27_msg_word(u8 ctx, bool ack, u16 off, u32 len)
{
    return DCP_V27_MSG_TYPE_MSG | (ack ? DCP_V27_MSG_ACK_BIT : 0ULL) |
           ((u64)(ctx & 0xfU) << DCP_V27_MSG_CTX_SHIFT) | ((u64)off << DCP_V27_MSG_OFF_SHIFT) |
           ((u64)len << DCP_V27_MSG_LEN_SHIFT);
}

static inline u64 v27_msg_ack(u8 ctx)
{
    return v27_msg_word(ctx, true, 0U, 0U);
}

static int v27_tx_region(u8 ctx, u32 *base_out)
{
    switch (ctx) {
        case DCP_V27_CTX_CB:
        case DCP_V27_CTX_CMD:
            *base_out = DCP_V27_CH_CMD_BASE;
            return 0;
        case DCP_V27_CTX_OOBCB:
        case DCP_V27_CTX_OOBCMD:
            *base_out = DCP_V27_CH_OOBCMD_BASE;
            return 1;
        case DCP_V27_CTX_ASYNC_CB:
            *base_out = DCP_V27_CH_ASYNC_CB_TX_BASE;
            return 2;
        case DCP_V27_CTX_OOBASYNC_CB:
            *base_out = DCP_V27_CH_OOBASYNC_TX_BASE;
            return 3;
        default:
            return -EINVAL;
    }
}

static int v27_rx_cb_base(u8 ctx, u32 *base_out)
{
    switch (ctx) {
        case DCP_V27_CTX_CB:
            *base_out = DCP_V27_CH_CB_BASE;
            return 0;
        case DCP_V27_CTX_OOBCB:
            *base_out = DCP_V27_CH_OOBCB_BASE;
            return 0;
        case DCP_V27_CTX_ASYNC:
        case DCP_V27_CTX_ASYNC_CB:
            *base_out = DCP_V27_CH_ASYNC_BASE;
            return 0;
        case DCP_V27_CTX_OOBASYNC:
        case DCP_V27_CTX_OOBASYNC_CB:
            *base_out = DCP_V27_CH_OOBASYNC_BASE;
            return 0;
        default:
            return -EPROTO;
    }
}

static u8 v27_active_call_ctx(void)
{
    if (v27_st.cb_depth == 0U)
        return DCP_V27_CTX_CMD;
    switch (v27_st.cb_ctx_stack[v27_st.cb_depth - 1U]) {
        case DCP_V27_CTX_CB:
            return DCP_V27_CTX_CB;
        case DCP_V27_CTX_OOBCB:
            return DCP_V27_CTX_OOBCB;
        case DCP_V27_CTX_ASYNC:
            return DCP_V27_CTX_ASYNC_CB;
        case DCP_V27_CTX_OOBASYNC:
            return DCP_V27_CTX_OOBASYNC_CB;
        default:
            return DCP_V27_CTX_CMD;
    }
}

static int v27_parse_cb_tag(u32 tag)
{
    u8 prefix = (u8)((tag >> 24) & 0xffU);
    u8 d2 = (u8)((tag >> 16) & 0xffU);
    u8 d1 = (u8)((tag >> 8) & 0xffU);
    u8 d0 = (u8)(tag & 0xffU);

    if (prefix != (u8)'D' || d2 < (u8)'0' || d2 > (u8)'9' || d1 < (u8)'0' || d1 > (u8)'9' ||
        d0 < (u8)'0' || d0 > (u8)'9')
        return -EINVAL;
    return (int)((d2 - (u8)'0') * 100U + (d1 - (u8)'0') * 10U + (d0 - (u8)'0'));
}

static struct dcp_v27_prop *v27_prop_lookup(u32 service, const u8 *key64, bool create, int *err_out)
{
    *err_out = 0;
    if (!v27_has_nul(key64, 64U)) {
        *err_out = -EINVAL;
        return NULL;
    }
    const char *key = (const char *)key64;
    for (u32 i = 0; i < v27_st.prop_count; i++) {
        if (v27_st.props[i].service == service && strcmp(v27_st.props[i].key, key) == 0)
            return &v27_st.props[i];
    }
    if (!create)
        return NULL;
    if (v27_st.prop_count >= DCP_V27_MAX_PROPS) {
        *err_out = -ENOSPC;
        return NULL;
    }
    struct dcp_v27_prop *p = &v27_st.props[v27_st.prop_count++];
    p->service = service;
    memcpy(p->key, key64, 64U);
    p->key[63] = '\0';
    p->value = 0;
    return p;
}

static int v27_raw_prop_store(u32 service, const u8 *key64, const u8 *data, u32 size)
{
    if (!v27_has_nul(key64, 64U) || size > DCP_V27_MAX_RAW_SIZE || !v27_st.raw_pool)
        return -EINVAL;
    const char *key = (const char *)key64;
    for (u32 i = 0; i < v27_st.raw_count; i++) {
        struct dcp_v27_raw_prop *r = &v27_st.raw_props[i];
        if (r->service == service && strcmp(r->key, key) == 0) {
            if (size <= r->size) {
                if (size > 0U)
                    memcpy(v27_st.raw_pool + r->data_off, data, size);
                r->size = size;
                return 0;
            }
            if (size > DCP_V27_RAW_POOL_SIZE - v27_st.raw_pool_used)
                return -ENOSPC;
            r->data_off = v27_st.raw_pool_used;
            if (size > 0U)
                memcpy(v27_st.raw_pool + r->data_off, data, size);
            v27_st.raw_pool_used += size;
            r->size = size;
            return 0;
        }
    }
    if (v27_st.raw_count >= DCP_V27_MAX_RAW_PROPS ||
        size > DCP_V27_RAW_POOL_SIZE - v27_st.raw_pool_used)
        return -ENOSPC;

    struct dcp_v27_raw_prop *r = &v27_st.raw_props[v27_st.raw_count++];
    r->service = service;
    memcpy(r->key, key64, 64U);
    r->key[63] = '\0';
    r->data_off = v27_st.raw_pool_used;
    if (size > 0U)
        memcpy(v27_st.raw_pool + r->data_off, data, size);
    v27_st.raw_pool_used += size;
    r->size = size;
    return 0;
}

/* ---- DFB allocation math (matching Linux iomfb-dfb.h for D586) ---- */

static unsigned int v27_fls64(u64 v)
{
    unsigned int bits = 0U;
    while (v) {
        v >>= 1;
        bits++;
    }
    return bits;
}

static u64 v27_roundup_pow2(u64 v)
{
    if (v <= 1ULL)
        return 1ULL;
    return 1ULL << v27_fls64(v - 1ULL);
}

static u64 v27_dfb_round_size(u64 size)
{
    unsigned int bits = v27_fls64(size);
    if (bits <= 24U)
        return size;
    u64 unit = 1ULL << (bits - 24U);
    u64 half = unit >> 1;
    u64 tail = size & (unit - 1ULL);
    size &= ~(unit - 1ULL);
    if (tail > half || (tail == half && (size & unit)))
        size += unit;
    return size;
}

static u64 v27_dfb_plane_size(u32 width, u32 height, u32 bpe, u32 compression)
{
    u64 tw = 16ULL, th = 16ULL;

    if (!compression) {
        u64 stride = ALIGN_UP((u64)width * bpe, 128ULL);
        return ALIGN_UP(v27_dfb_round_size(stride * height), (u64)SZ_16K);
    }
    if (compression == 2U && bpe > 4U) {
        th = 8ULL;
        if (bpe == 16U)
            tw = 8ULL;
    }
    u64 cols = ((u64)width + tw - 1ULL) / tw;
    u64 rows = ((u64)height + th - 1ULL) / th;
    if (compression == 3U) {
        u64 stride = tw * th * cols * bpe;
        u64 data = ALIGN_UP(rows * stride, 128ULL);
        return data + 8ULL * v27_roundup_pow2(cols) * v27_roundup_pow2(rows);
    }
    unsigned int order = v27_fls64(0x4000ULL / bpe) - 1U;
    u64 stride = ALIGN_UP((u64)width * bpe, (u64)bpe << (order / 2U));
    u64 aligned_h = ALIGN_UP((u64)height, 1ULL << ((order + 1U) / 2U));
    u64 data = ALIGN_UP(aligned_h * stride, 128ULL);
    return data + ALIGN_UP(2ULL * v27_roundup_pow2(cols) * v27_roundup_pow2(rows), 128ULL);
}

static int v27_dfb_format(u32 format, u32 compression, u32 *surf_fmt, u32 *bpe, bool *alpha_plane)
{
    *alpha_plane = false;
    switch (format) {
        case 0x62336138U:
            if (compression == 2U) {
                format = 0x77343061U;
                *bpe = 8U;
            } else {
                *bpe = 4U;
                *alpha_plane = true;
            }
            break;
        case 0x77343061U:
            *bpe = 8U;
            break;
        case 0x42475241U:
        case 0x77333072U:
        case 0x6c313072U:
            *bpe = 4U;
            break;
        default:
            return -EOPNOTSUPP;
    }
    *surf_fmt = format;
    return 0;
}

static int v27_dfb_allocation(u32 width, u32 height, u32 format, u32 compression, u32 *surf_fmt,
                              u32 *bpe_out, u32 *alloc_out)
{
    u32 bpe = 0U;
    bool alpha_plane = false;
    if (!width || !height || width > 16384U || height > 16384U)
        return -EINVAL;
    if (compression != 0U && compression != 2U && compression != 3U)
        return -EOPNOTSUPP;
    int ret = v27_dfb_format(format, compression, &format, &bpe, &alpha_plane);
    if (ret < 0)
        return ret;
    u64 size = v27_dfb_plane_size(width, height, bpe, compression);
    if (alpha_plane)
        size += v27_dfb_plane_size(width, height, 1U, compression);
    if (compression)
        size = ALIGN_UP(v27_dfb_round_size(size), (u64)SZ_16K);
    if (!size || size > 0xffffffffULL || size > DCP_V27_DFB_REGION_CAP)
        return -ENOSPC;
    *surf_fmt = format;
    *bpe_out = bpe;
    *alloc_out = (u32)size;
    return 0;
}

/* Forward declarations for re-entrant nested calls inside callbacks. */
static int v27_dcpep_call_ex(u32 tag, bool oob, u64 timeout_us, const void *in, u32 in_len,
                             void *out, u32 out_len);
static int v27_dcpep_call(u32 tag, const void *in, u32 in_len, void *out, u32 out_len);
static int v27_sys_handle_msg(u64 msg);

/* ---- V27.2 Callback Handlers ---- */

static int v27_cb_d003_rt_bandwidth(const u8 *in, u32 in_len, u8 *out, u32 out_len)
{
    if (in_len < 4U)
        return -EINVAL;

    u32 idx = v27_st.probe_info.bw_scratch_index;
    u32 off = v27_st.probe_info.bw_scratch_offset;
    if (idx >= v27_st.probe_info.nr_disp_regs)
        return -EINVAL;

    u64 win_base = v27_st.probe_info.disp_regs[idx].addr;
    u64 win_size = v27_st.probe_info.disp_regs[idx].size;
    if (!win_base || win_size < 8ULL || (off & 7U) != 0U || (u64)off > win_size - 8ULL)
        return -EINVAL;

    u64 scratch = win_base + (u64)off;
    u32 cfg_null = v27_get_le32(in);

    if (out_len == DCP_V27_D003_SHORT_OUT) {
        if (!(cfg_null & 1U)) {
            v27_put_le64(out + 0x00U, scratch);
            v27_put_le64(out + 0x08U, 0ULL);
        }
        v27_put_le32(out + 0x10U, 0U);
        return 0;
    }

    if (out_len == DCP_V27_D003_EXT_OUT) {
        if (cfg_null & 1U)
            return -EINVAL;
        v27_put_le64(out + 0x00U, scratch);
        v27_put_le64(out + 0x08U, 0ULL);
        v27_put_le32(out + 0x14U, off);
        v27_put_le32(out + 0x1cU, 8U);
        v27_put_le32(out + 0x28U, 0U);
        return 0;
    }

    return -EINVAL;
}

static int v27_cb_d411_map_reg(const u8 *in, u8 *out)
{
    u32 index = v27_get_le32(in + 4U);
    if (index >= v27_st.probe_info.nr_disp_regs) {
        v27_put_le32(out + 0x18U, 1U);
        return 0;
    }
    u64 addr = v27_st.probe_info.disp_regs[index].addr;
    u64 size = v27_st.probe_info.disp_regs[index].size;
    /* V27.2 internal DCP accesses disp-0..disp-N physically with dva == addr. */
    v27_put_le64(out + 0x00U, addr);
    v27_put_le64(out + 0x08U, addr);
    v27_put_le64(out + 0x10U, size);
    v27_put_le32(out + 0x18U, 0U);
    return 0;
}

static int v27_cb_d451_alloc(const u8 *in, u8 *out)
{
    u64 req_size = v27_get_le64(in + 0x04U);
    u32 alignment = v27_get_le32(in + 0x0cU);
    u8 dva_null = in[0x10U];
    u8 cap_null = in[0x11U];

    if (!req_size || req_size > DCP_V27_MAX_BUFFER_SIZE || alignment > SZ_16K ||
        (alignment && !v27_is_pow2(alignment)))
        return -EINVAL;

    size_t size = (size_t)ALIGN_UP(req_size, (u64)SZ_16K);
    if (v27_st.buffer_count >= DCP_V27_MAX_BUFFERS ||
        size > DCP_V27_MAX_TOTAL_BYTES - v27_st.buffer_bytes)
        return -ENOSPC;

    void *cpu = NULL;
    u64 phys = 0, iova = 0;
    int ret = v27_st.io->dcp_dma_alloc(v27_st.io->ctx, size, &cpu, &phys, &iova);
    if (ret < 0 || !cpu || !phys || !iova)
        return ret < 0 ? ret : -ENOMEM;

    if (alignment && (((phys | iova) & ((u64)alignment - 1ULL)) != 0ULL))
        return -EINVAL;

    memset(cpu, 0, size);
    if (v27_st.io->dma_clean)
        v27_st.io->dma_clean(v27_st.io->ctx, cpu, size);

    struct dcp_v27_buffer *buf = &v27_st.buffers[v27_st.buffer_count];
    *buf = (struct dcp_v27_buffer){
        .cpu = cpu,
        .phys = phys,
        .iova = iova,
        .size = size,
        .piodma_mapped = false,
        .retired = false,
    };
    v27_st.buffer_bytes += size;
    u32 id = ++v27_st.buffer_count; /* 1-based mem_desc_id */

    if (!dva_null)
        v27_put_le64(out + 0x00U, buf->iova);
    if (!cap_null)
        v27_put_le64(out + 0x08U, (u64)buf->size);
    v27_put_le32(out + 0x10U, id);
    return 0;
}

static int v27_cb_d201_map_piodma(const u8 *in, u8 *out)
{
    u64 id = v27_get_le64(in + 0x00U);

    if (!id || id > v27_st.buffer_count)
        return -EINVAL;

    struct dcp_v27_buffer *buf = &v27_st.buffers[id - 1U];
    if (buf->retired)
        return -EINVAL;

    if (!buf->piodma_mapped) {
        int ret = v27_st.io->piodma_map_verify(v27_st.io->ctx, buf->iova, buf->phys, buf->size);
        if (ret < 0)
            return ret;
        buf->piodma_mapped = true;
    }

    /* V27.2 16-byte layout: { u32 buffer, u64 dva, u32 unk }. */
    v27_put_le32(out + 0x00U, (u32)id);
    v27_put_le64(out + 0x04U, buf->iova);
    v27_put_le32(out + 0x0cU, 0U);
    return 0;
}

static __attribute__((noinline)) int v27_cb_d120_boot_1(u8 *out)
{
    u8 res4[4] = {0};
    u8 res8[8] = {0};
    u8 zero8[8] = {0};
    u8 zero4[4] = {0};
    u8 one4[4] = {1, 0, 0, 0};

    /* A390: set_create_dfb */
    int ret = v27_dcpep_call(DCP_V27_TAG('A', 390), NULL, 0U, NULL, 0U);
    if (ret < 0)
        return ret;

    /* A504: create_default_fb */
    ret = v27_dcpep_call(DCP_V27_TAG('A', 504), NULL, 0U, res4, sizeof(res4));
    if (ret < 0)
        return ret;

    if (res4[0] & 1U) {
        /* A037: get_dfb_compression_info (8 in / 8 out) */
        ret = v27_dcpep_call(DCP_V27_TAG('A', 37), zero8, sizeof(zero8), res8, sizeof(res8));
        if (ret < 0)
            return ret;
        v27_st.dfb_compression = v27_get_le32(res8);
        v27_st.dfb_compression_valid = (res8[4] & 1U) != 0U;

        /* A036: get_dfb_info (0x2c in / 0x2c out) */
        u8 info_in[0x2c] = {0};
        u8 info_out[0x2c] = {0};
        ret = v27_dcpep_call(DCP_V27_TAG('A', 36), info_in, sizeof(info_in), info_out,
                             sizeof(info_out));
        if (ret < 0)
            return ret;
        v27_st.dfb_format = v27_get_le32(info_out);
        v27_st.dfb_format_valid = (info_out[0x28U] & 1U) != 0U;
    }

    /* A103: get_dfb_layout (0x0c in / 8 out) */
    u8 layout_in[0x0c] = {0};
    ret = v27_dcpep_call(DCP_V27_TAG('A', 103), layout_in, sizeof(layout_in), res8, sizeof(res8));
    if (ret < 0)
        return ret;

    u32 dim_w = v27_get_le32(res8);
    u32 dim_h = v27_get_le32(res8 + 4U);
    if (!dim_w || !dim_h) {
        /* A503: get_dfb_state (4 in / 8 out) */
        ret = v27_dcpep_call(DCP_V27_TAG('A', 503), zero4, sizeof(zero4), res8, sizeof(res8));
        if (ret < 0)
            return ret;
        dim_w = v27_get_le32(res8);
        dim_h = v27_get_le32(res8 + 4U);
        if (dim_w > 16384U || dim_h > 16384U) {
            out[0] = 0U;
            return 0;
        }
        /* A104: set_dfb_dimensions (8 in / 0 out) */
        ret = v27_dcpep_call(DCP_V27_TAG('A', 104), res8, sizeof(res8), NULL, 0U);
        if (ret < 0)
            return ret;
        /* A105: commit_dfb_info (0 in / 0 out) */
        ret = v27_dcpep_call(DCP_V27_TAG('A', 105), NULL, 0U, NULL, 0U);
        if (ret < 0)
            return ret;
    }

    /* A027: setup_video_limits */
    ret = v27_dcpep_call(DCP_V27_TAG('A', 27), NULL, 0U, NULL, 0U);
    if (ret < 0)
        return ret;
    /* A528: flush_supports_power(1) */
    ret = v27_dcpep_call(DCP_V27_TAG('A', 528), one4, sizeof(one4), NULL, 0U);
    if (ret < 0)
        return ret;
    /* A035: dfb_query */
    ret = v27_dcpep_call(DCP_V27_TAG('A', 35), NULL, 0U, res4, sizeof(res4));
    if (ret < 0)
        return ret;
    /* A000: late_init_signal(0) (non-H17G passes 0) */
    ret = v27_dcpep_call(DCP_V27_TAG('A', 0), zero4, sizeof(zero4), res4, sizeof(res4));
    if (ret < 0)
        return ret;
    /* A385: dfb_ready_query */
    ret = v27_dcpep_call(DCP_V27_TAG('A', 385), NULL, 0U, res4, sizeof(res4));
    if (ret < 0)
        return ret;
    /* A525: set_display_refresh_properties */
    ret = v27_dcpep_call(DCP_V27_TAG('A', 525), NULL, 0U, res4, sizeof(res4));
    if (ret < 0)
        return ret;

    out[0] = 1U;
    return 0;
}

static __attribute__((noinline)) int v27_cb_d586_create_dfb_surface(const u8 *in, u8 *out)
{
    u32 w = v27_get_le32(in);
    u32 h = v27_get_le32(in + 4U);
    u32 fmt = 0U, bpe = 0U, alloc_sz = 0U;

    v27_st.d586_calls++;
    if (!v27_st.dfb_format_valid || !v27_st.dfb_compression_valid ||
        v27_dfb_allocation(w, h, v27_st.dfb_format, v27_st.dfb_compression, &fmt, &bpe, &alloc_sz) <
            0) {
        out[0] = 0U;
        return 0;
    }

    u8 req[0x230];
    memset(req, 0, sizeof(req));
    req[0x002U] = 1U;
    v27_put_le32(req + 0x00bU, fmt);
    v27_put_le16(req + 0x019U, (u16)bpe);
    req[0x01bU] = 1U;
    req[0x01cU] = 1U;
    v27_put_le32(req + 0x029U, alloc_sz);
    v27_put_le32(req + 0x035U, 5U);
    v27_put_le64(req + 0x051U, 1ULL);
    v27_put_le64(req + 0x149U, 1ULL);

    u8 res4[4] = {0};
    int ret = v27_dcpep_call(DCP_V27_TAG('A', 533), req, sizeof(req), res4, sizeof(res4));
    if (ret < 0)
        return ret;
    /* Linux iomfb_template.c:1276 (complete_dfb_surface): A533 returns a 32-bit status (0 == OK).
     */
    bool ok = (v27_get_le32(res4) == 0U);
    if (ok)
        v27_st.d586_ok = true;
    out[0] = ok ? 1U : 0U;
    return 0;
}

static void v27_complete_inflight_swap(u32 completed_id)
{
    if (completed_id != v27_st.inflight_swap_id)
        return;

    u64 now = v27_st.io->now_us(v27_st.io->ctx);
    u64 elapsed = (now >= v27_st.swap_submit_us) ? (now - v27_st.swap_submit_us) : 0ULL;
    u32 elapsed32 = (elapsed > 0xffffffffULL) ? 0xffffffffU : (u32)elapsed;

    v27_st.swap_inflight = false;
    v27_st.swap_state = HV_CSM_DCP_SWAP_IDLE;
    v27_st.early_d594_id = 0U;
    v27_st.swaps_completed++;
    v27_st.last_swap_us = elapsed32;
    if (elapsed32 > v27_st.max_swap_us)
        v27_st.max_swap_us = elapsed32;

    __atomic_store_n(&v27_st.vblank_seq, v27_st.swaps_completed, __ATOMIC_RELEASE);
    __atomic_store_n(&v27_st.last_d594_24mhz, v27_now_24mhz(), __ATOMIC_RELEASE);
    v27_publish_vsync_state();
}

static void v27_record_swap_complete(u32 completed_id)
{
    if (v27_st.swap_state == HV_CSM_DCP_SWAP_A458_SENT && completed_id == v27_st.inflight_swap_id) {
        v27_st.early_d594_id = completed_id;
        return;
    }
    if (v27_st.swap_state != HV_CSM_DCP_SWAP_INFLIGHT || completed_id != v27_st.inflight_swap_id)
        return;

    v27_complete_inflight_swap(completed_id);
}

static inline bool v27_sizes_at_least(u32 in_sz, u32 out_sz, u32 min_in, u32 min_out)
{
    return in_sz >= min_in && out_sz >= min_out;
}

static int v27_dispatch_callback(int cb_num, const u8 *in, u32 in_sz, u8 *out, u32 out_sz)
{
#define AT_LEAST(i, o) v27_sizes_at_least(in_sz, out_sz, (i), (o))

    switch (cb_num) {
        case 0: /* D000: nested A035 dfb_query -> out = 1 */
            if (!AT_LEAST(0U, 4U))
                return -EINVAL;
            {
                u8 res4[4] = {0};
                int ret = v27_dcpep_call(DCP_V27_TAG('A', 35), NULL, 0U, res4, sizeof(res4));
                if (ret < 0)
                    return ret;
                out[0] = 1U;
                return 0;
            }
        case 1: /* D001: true */
            if (!AT_LEAST(0U, 4U))
                return -EINVAL;
            out[0] = 1U;
            return 0;
        case 2: /* D002: nop */
            return 0;
        case 3: /* D003: RT bandwidth (short 0x14 or extended 0x2c) */
            return v27_cb_d003_rt_bandwidth(in, in_sz, out, out_sz);
        case 6: /* D006: frame_sync_props_h17p (zeroed 0x50B + 0x10000 identity scales) */
            if (!AT_LEAST(0x54U, 0x50U))
                return -EINVAL;
            v27_put_le32(out + 0x24U, DCP_V27_FRAME_SYNC_IDENTITY);
            v27_put_le32(out + 0x28U, DCP_V27_FRAME_SYNC_IDENTITY);
            v27_put_le32(out + 0x2cU, DCP_V27_FRAME_SYNC_IDENTITY);
            return 0;
        case 100: /* D100: nested A391 vi_set_temperature_hint */
        {
            u8 res4[4] = {0};
            return v27_dcpep_call(DCP_V27_TAG('A', 391), NULL, 0U, res4, sizeof(res4));
        }
        case 101: /* D101: trampoline_zero on V27.2 (iomfb_v27.c:899) */
            if (!AT_LEAST(0U, 4U))
                return -EINVAL;
            v27_put_le32(out, 0U);
            return 0;
        case 102: /* D102: set u32 prop */
        case 104: /* D104: set bool prop */
            if (!AT_LEAST(0x44U, 0U))
                return -EINVAL;
            {
                int err = 0;
                struct dcp_v27_prop *p = v27_prop_lookup(0U, in, true, &err);
                if (err < 0)
                    return err;
                p->value = (cb_num == 104) ? (u64)in[0x40U] : (u64)v27_get_le32(in + 0x40U);
                return 0;
            }
        case 106: /* D106: remove prop */
            if (!AT_LEAST(0x40U, 0U))
                return -EINVAL;
            {
                int err = 0;
                struct dcp_v27_prop *p = v27_prop_lookup(0U, in, false, &err);
                if (err < 0)
                    return err;
                if (p) {
                    *p = v27_st.props[--v27_st.prop_count];
                    memset(&v27_st.props[v27_st.prop_count], 0, sizeof(*p));
                }
                return 0;
            }
        case 107:
        case 108:
        case 109:
        case 110:
        case 111:
        case 112:
            if (!AT_LEAST(0U, 4U))
                return -EINVAL;
            out[0] = 1U;
            return 0;
        case 113: /* D113: CoreAnalytics dictionary passthrough (0x1044 in / 0x1004 out) */
            if (!AT_LEAST(0x1044U, 0x1004U))
                return -EINVAL;
            memcpy(out, in + 0x40U, 0x1004U);
            return 0;
        case 114: /* D114: get_tiling_state */
            if (!AT_LEAST(0x10U, 8U))
                return -EINVAL;
            {
                u32 param = v27_get_le32(in + 4U);
                u32 value = v27_get_le32(in + 8U);
                u8 value_null = in[12U];
                v27_put_le32(out + 0U, value);
                v27_put_le32(out + 4U, 0U);
                if (!value_null && (param == 1U || param == 11U)) {
                    v27_put_le32(out + 0U, 0U);
                    v27_put_le32(out + 4U, 1U);
                }
                return 0;
            }
        case 115: /* D115: set_tiling_state */
            if (!AT_LEAST(0x10U, 4U))
                return -EINVAL;
            return 0;
        case 116:
            return AT_LEAST(0x0cU, 0U) ? 0 : -EINVAL;
        case 117:
            return AT_LEAST(0x14U, 4U) ? 0 : -EINVAL;
        case 118:
            return AT_LEAST(0x3e88U, 4U) ? 0 : -EINVAL;
        case 119:
            return AT_LEAST(4U, 4U) ? 0 : -EINVAL;
        case 120: /* D120: start_hardware_boot */
            if (!AT_LEAST(0U, 4U))
                return -EINVAL;
            return v27_cb_d120_boot_1(out);
        case 121:
        case 122:
        case 123:
            return AT_LEAST(0U, 4U) ? 0 : -EINVAL;
        case 124: /* D124: read_edt_data */
            if (!AT_LEAST(0x64U, 0x24U))
                return -EINVAL;
            {
                u32 count = v27_get_le32(in + 0x40U);
                if (count > 8U)
                    return -EINVAL;
                memcpy(out, in + 0x44U, (size_t)count * 4U);
                return 0;
            }
        case 126: /* D126: prop_start */
            if (!AT_LEAST(4U, 4U))
                return -EINVAL;
            {
                u32 count = v27_get_le32(in);
                if (!v27_st.chunk_buf || v27_st.chunk_active || !count ||
                    count > DCP_V27_MAX_RAW_SIZE)
                    return -EINVAL;
                v27_st.chunk_active = true;
                v27_st.chunk_size = count;
                v27_st.chunk_offset = 0U;
                memset(v27_st.chunk_buf, 0, v27_st.chunk_size);
                out[0] = 1U;
                return 0;
            }
        case 127: /* D127: prop_chunk */
            if (!AT_LEAST(0x1008U, 4U))
                return -EINVAL;
            {
                u32 offset = v27_get_le32(in + 0x1000U);
                u32 count = v27_get_le32(in + 0x1004U);
                if (!v27_st.chunk_buf || !v27_st.chunk_active || offset != v27_st.chunk_offset ||
                    count > 4096U || offset > v27_st.chunk_size ||
                    count > v27_st.chunk_size - offset)
                    return -EINVAL;
                if (count > 0U)
                    memcpy(v27_st.chunk_buf + offset, in, count);
                v27_st.chunk_offset += count;
                out[0] = 1U;
                return 0;
            }
        case 128: /* D128: prop_end (accept exact or H17P +1 byte per Linux parser.c:343-347) */
            if (!AT_LEAST(0x40U, 4U))
                return -EINVAL;
            {
                bool len_ok =
                    v27_st.chunk_offset == v27_st.chunk_size ||
                    (v27_st.chunk_size > 0U && v27_st.chunk_offset == v27_st.chunk_size - 1U);
                if (!v27_st.chunk_buf || !v27_st.chunk_active || !len_ok || !v27_has_nul(in, 64U)) {
                    v27_st.chunk_active = false;
                    return -EINVAL;
                }
                int ret = v27_raw_prop_store(0U, in, v27_st.chunk_buf, v27_st.chunk_offset);
                v27_st.chunk_active = false;
                if (ret < 0)
                    return ret;
                out[0] = 1U;
                return 0;
            }
        case 129: /* D129: allocate_bandwidth */
            if (!AT_LEAST(0x1cU, 0x14U))
                return -EINVAL;
            memcpy(out, in, 16U);
            v27_put_le32(out + 16U, 1U);
            return 0;
        case 130: /* D130: update_external_counts (nop on eDP) */
            return AT_LEAST(8U, 0U) ? 0 : -EINVAL;
        case 131: /* D131: get_external_counts (0 on standalone internal) */
            return AT_LEAST(0x10U, 0x0cU) ? 0 : -EINVAL;
        case 132: /* D132: apply_suppression */
            return AT_LEAST(4U, 0U) ? 0 : -EINVAL;
        case 133: /* D133: display_identity -> nested A375 */
            if (!AT_LEAST(0U, 4U))
                return -EINVAL;
            {
                u8 req[24] = {0};
                u8 rep[20] = {0};
                v27_put_le32(req + 14U, 10U);
                int ret = v27_dcpep_call(DCP_V27_TAG('A', 375), req, sizeof(req), rep, sizeof(rep));
                if (ret < 0)
                    return ret;
                bool vendor_ok = (!rep[0] || (memcmp(rep, "APP", 3U) == 0 && rep[3] == 0U));
                u32 prod_id = v27_get_le32(rep + 14U);
                u32 is_x1 = ((rep[18] & 1U) && vendor_ok && ((prod_id >> 1) == 0x5721U)) ? 1U : 0U;
                v27_put_le32(out, is_x1);
                return 0;
            }
        case 201: /* D201: map_piodma (12 in / 16 out) */
            if (!AT_LEAST(0x0cU, 0x10U))
                return -EINVAL;
            return v27_cb_d201_map_piodma(in, out);
        case 202: /* D202: unmap_piodma (permanent retention: never unmap!) */
            if (!AT_LEAST(0x18U, 0U))
                return -EINVAL;
            return 0;
        case 204: /* D204: ideal_screen_space (2 = P3) */
            if (!AT_LEAST(0U, 4U))
                return -EINVAL;
            v27_put_le32(out, 2U);
            return 0;
        case 206: /* D206: match_pmu_service -> nested A136 */
        case 207: /* D207: match_backlight_service -> nested A137 */
            if (!AT_LEAST(0U, 4U))
                return -EINVAL;
            {
                u32 a_tag = (cb_num == 206) ? DCP_V27_TAG('A', 136) : DCP_V27_TAG('A', 137);
                u8 res4[4] = {0};
                int ret = v27_dcpep_call(a_tag, NULL, 0U, res4, sizeof(res4));
                if (ret < 0)
                    return ret;
                out[0] = 1U;
                return 0;
            }
        case 208: /* D208: backlight factor */
            if (!AT_LEAST(4U, 0U))
                return -EINVAL;
            v27_st.backlight_factor = v27_get_le32(in);
            return 0;
        case 209: /* D209: get_time (ms) */
            if (!AT_LEAST(0U, 8U))
                return -EINVAL;
            v27_put_le64(out, v27_st.io->now_us(v27_st.io->ctx) / 1000ULL);
            return 0;
        case 300: /* D300: pr_publish */
            return AT_LEAST(0x10U, 0U) ? 0 : -EINVAL;
        case 400: /* D400: get_data_prop (raw_props, then VORP ADT fallback per iomfb_v27.c:624) */
            if (!AT_LEAST(0x4cU, 0xc04U))
                return -EINVAL;
            {
                u32 service = v27_get_le32(in);
                u32 cap = v27_get_le32(in + 0x44U);
                if (cap > 0xc00U)
                    cap = 0xc00U;
                if (!v27_has_nul(in + 4U, 64U))
                    return 0;
                const char *key = (const char *)(in + 4U);
                bool found = false;
                for (u32 i = 0; i < v27_st.raw_count; i++) {
                    struct dcp_v27_raw_prop *r = &v27_st.raw_props[i];
                    if (r->service != service || strcmp(r->key, key) != 0)
                        continue;
                    if (r->size <= cap && v27_st.raw_pool) {
                        if (r->size > 0U)
                            memcpy(out, v27_st.raw_pool + r->data_off, r->size);
                        v27_put_le32(out + 0xc00U, r->size);
                    }
                    found = true;
                    break;
                }
                if (!found && memcmp(in, "VORP", 4U) == 0 && v27_st.io->adt_get_disp_prop) {
                    int n = v27_st.io->adt_get_disp_prop(v27_st.io->ctx, key, out, cap);
                    if (n > 0 && (u32)n <= cap)
                        v27_put_le32(out + 0xc00U, (u32)n);
                }
                return 0;
            }
        case 401: /* D401: get_uint_prop */
            if (!AT_LEAST(0x50U, 0x0cU))
                return -EINVAL;
            if (memcmp(in, "SUMP", 4U) == 0 &&
                strncmp((const char *)(in + 4U), "Temperature", 64U) == 0) {
                v27_put_le64(out, 3029ULL);
                out[8] = 1U;
                return 0;
            }
            {
                int err = 0;
                struct dcp_v27_prop *p = v27_prop_lookup(v27_get_le32(in), in + 4U, false, &err);
                if (err < 0)
                    return err;
                if (p) {
                    v27_put_le64(out, p->value);
                    out[8] = 1U;
                }
                return 0;
            }
        case 404:
        case 406:
            return AT_LEAST(0x48U, 0U) ? 0 : -EINVAL;
        case 408: /* D408: get_frequency */
            if (!AT_LEAST(8U, 8U))
                return -EINVAL;
            {
                u32 idx = v27_get_le32(in + 4U);
                v27_put_le64(out, idx == 0U ? v27_st.probe_info.disp_clock_hz : 0ULL);
                return 0;
            }
        case 411: /* D411: map_reg */
            if (!AT_LEAST(0x10U, 0x1cU))
                return -EINVAL;
            return v27_cb_d411_map_reg(in, out);
        case 413: /* D413: set raw prop with service */
            if (!AT_LEAST(0x1048U, 4U))
                return -EINVAL;
            if (!(in[0x1044U] & 1U)) {
                int ret = v27_raw_prop_store(v27_get_le32(in), in + 4U, in + 0x44U, 4096U);
                if (ret < 0)
                    return ret;
            }
            out[0] = 1U;
            return 0;
        case 414: /* D414: sr_set_property_int (u64) */
        case 415: /* D415: sr_set_property_u32 */
            if ((cb_num == 414 && !AT_LEAST(0x50U, 4U)) || (cb_num == 415 && !AT_LEAST(0x4cU, 4U)))
                return -EINVAL;
            {
                u32 width = (cb_num == 414) ? 8U : 4U;
                if (!(in[4U + 64U + width] & 1U)) {
                    int err = 0;
                    struct dcp_v27_prop *p = v27_prop_lookup(v27_get_le32(in), in + 4U, true, &err);
                    if (err < 0)
                        return err;
                    p->value =
                        (width == 8U) ? v27_get_le64(in + 0x44U) : (u64)v27_get_le32(in + 0x44U);
                }
                out[0] = 1U;
                return 0;
            }
        case 451: /* D451: allocate_buffer (20 in / 20 out) */
            if (!AT_LEAST(0x14U, 0x14U))
                return -EINVAL;
            return v27_cb_d451_alloc(in, out);
        case 452: /* D452: buffer_lifecycle (clean) */
        case 453: /* D453: buffer_lifecycle (inval) */
            if (!AT_LEAST(8U, 4U))
                return -EINVAL;
            {
                u32 id = v27_get_le32(in);
                if (!id || id > v27_st.buffer_count || v27_st.buffers[id - 1U].retired) {
                    v27_put_le32(out, 14U);
                    return 0;
                }
                struct dcp_v27_buffer *buf = &v27_st.buffers[id - 1U];
                if (cb_num == 452 && v27_st.io->dma_clean)
                    v27_st.io->dma_clean(v27_st.io->ctx, buf->cpu, buf->size);
                else if (cb_num == 453 && v27_st.io->dma_inval)
                    v27_st.io->dma_inval(v27_st.io->ctx, buf->cpu, buf->size);
                v27_put_le32(out, 0U);
                return 0;
            }
        case 454: /* D454: release_mem_desc (permanent retention: retire only!) */
            if (!AT_LEAST(4U, 4U))
                return -EINVAL;
            {
                u32 id = v27_get_le32(in);
                if (!id || id > v27_st.buffer_count || v27_st.buffers[id - 1U].retired)
                    return -EINVAL;
                v27_st.buffers[id - 1U].retired = true;
                out[0] = 1U;
                return 0;
            }
        case 552:
        case 561:
            if (!AT_LEAST(0x1044U, 4U))
                return -EINVAL;
            if (!(in[0x1040U] & 1U)) {
                int ret = v27_raw_prop_store(0U, in, in + 0x40U, 4096U);
                if (ret < 0)
                    return ret;
            }
            out[0] = 1U;
            return 0;
        case 563:
        case 565:
            if ((cb_num == 563 && !AT_LEAST(0x4cU, 4U)) || (cb_num == 565 && !AT_LEAST(0x48U, 4U)))
                return -EINVAL;
            {
                u32 width = (cb_num == 563) ? 8U : 4U;
                if (!(in[64U + width] & 1U)) {
                    int err = 0;
                    struct dcp_v27_prop *p = v27_prop_lookup(0U, in, true, &err);
                    if (err < 0)
                        return err;
                    p->value =
                        (width == 8U) ? v27_get_le64(in + 0x40U) : (u64)v27_get_le32(in + 0x40U);
                }
                out[0] = 1U;
                return 0;
            }
        case 567:
            if (!AT_LEAST(0x80U, 4U))
                return -EINVAL;
            {
                u32 cnt = 0U;
                while (cnt < 64U && in[64U + cnt] != 0U)
                    cnt++;
                int ret = v27_raw_prop_store(0U, in, in + 64U, cnt);
                if (ret < 0)
                    return ret;
                out[0] = 1U;
                return 0;
            }
        case 569: /* D569: set_boolean_property_v27 */
            if (!AT_LEAST(0x44U, 4U))
                return -EINVAL;
            {
                int err = 0;
                struct dcp_v27_prop *p = v27_prop_lookup(0U, in, true, &err);
                if (err < 0)
                    return err;
                p->value = (u64)(in[64U] & 1U);
                out[0] = 1U;
                return 0;
            }
        case 572: /* D572: powerUpDART */
            if (!AT_LEAST(4U, 4U))
                return -EINVAL;
            v27_put_le32(out, 0U);
            return 0;
        case 574: /* D574: video_range */
            if (!AT_LEAST(4U, 8U))
                return -EINVAL;
            v27_put_le32(out + 0U, 0x435b0000U);
            v27_put_le32(out + 4U, 0U);
            return 0;
        case 575: /* D575: hotplug */
            if (!AT_LEAST(0x58U, 0x4cU))
                return -EINVAL;
            if (!(in[0x54U] & 1U))
                memcpy(out, in + 8U, 0x4cU);
            return 0;
        case 576:
        case 583:
        case 598:
        case 599:
            return AT_LEAST(4U, 0U) ? 0 : -EINVAL;
        case 577:
            return AT_LEAST(8U, 0U) ? 0 : -EINVAL;
        case 578:
        case 580:
        case 581:
        case 584:
        case 587:
        case 592:
        case 603:
            return 0;
        case 579: /* D579: idle_fence_create -> 0 (not granted) */
            if (!AT_LEAST(4U, 4U))
                return -EINVAL;
            v27_put_le32(out, 0U);
            return 0;
        case 582:
        case 585:
            return AT_LEAST(0x0cU, 0U) ? 0 : -EINVAL;
        case 586: /* D586: create_dfb_surface */
            if (!AT_LEAST(8U, 4U))
                return -EINVAL;
            return v27_cb_d586_create_dfb_surface(in, out);
        case 588:
            return AT_LEAST(0x18U, 0U) ? 0 : -EINVAL;
        case 589: /* D589: swap_info */
            if (!AT_LEAST(0xe4U, 0xe0U))
                return -EINVAL;
            v27_st.d589_count++;
            if (!(in[0xe0U] & 1U))
                memcpy(out, in, 0xe0U);
            return 0;
        case 590: /* D590: 27.2 post-swap buffer release notification */
        case 596: /* D596: swap_complete_intent_gated */
            return AT_LEAST(0x14U, 0U) ? 0 : -EINVAL;
        case 594: /* D594: swap_complete (0x730 in / 0 out; matches Linux iomfb_template.c:1158) */
            if (in_sz < DCP_V27_D594_IN_SIZE || out_sz != 0U)
                return -EINVAL;
            v27_st.d594_count++;
            v27_record_swap_complete(v27_get_le32(in));
            return 0;
        case 597: /* D597: abort_swap_ap_gated */
            if (!AT_LEAST(4U, 0U))
                return -EINVAL;
            if ((v27_st.swap_state == HV_CSM_DCP_SWAP_INFLIGHT ||
                 v27_st.swap_state == HV_CSM_DCP_SWAP_A458_SENT) &&
                v27_get_le32(in) == v27_st.inflight_swap_id) {
                v27_record_diag(V27_DIAG_STAGE_PRESENT_D597,
                                (u16)(v27_st.inflight_swap_id & 0xffffU),
                                v27_get_le32(in) & 0xffffffU);
                return -EIO;
            }
            return 0;
        case 601:
        case 602:
            if (!AT_LEAST(0U, 4U))
                return -EINVAL;
            v27_put_le32(out, 0U);
            return 0;
        default:
            /* Match Linux iomfb.c (DCP_FIRMWARE_V_27_0) and hv_s2r_extoff_t8142.c:
             * answer unrecognized callbacks with zeroes so firmware keeps running. */
            return 0;
    }

#undef AT_LEAST
}

static int v27_handle_cb_msg(u8 ctx, u16 off, u32 len)
{
    u32 rx_base = 0U;
    if (v27_rx_cb_base(ctx, &rx_base) < 0)
        return -EPROTO;
    if (len < 12U || off >= DCP_V27_CHANNEL_SIZE || len > DCP_V27_CHANNEL_SIZE - (u32)off ||
        v27_st.cb_depth >= DCP_V27_MAX_CALL_DEPTH)
        return -EPROTO;

    u8 *pkt = v27_st.shmem + rx_base + off;
    if (v27_st.io->dma_inval)
        v27_st.io->dma_inval(v27_st.io->ctx, pkt, len);

    u32 tag = v27_get_le32(pkt);
    u32 in_sz = v27_get_le32(pkt + 4U);
    u32 out_sz = v27_get_le32(pkt + 8U);
    if (in_sz > len - 12U || out_sz != len - 12U - in_sz || out_sz > DCP_V27_CHANNEL_SIZE)
        return -EPROTO;

    int cb_num = v27_parse_cb_tag(tag);
    if (cb_num < 0)
        return -EPROTO;
    v27_st.last_cb_num = (u16)cb_num;
    v27_st.last_cb_ctx = ctx;
    v27_st.last_cb_in_sz = in_sz;
    v27_st.cb_count++;

    u8 small_out[256];
    u8 *out_buf = NULL;
    if (out_sz > 0U) {
        out_buf = (out_sz <= sizeof(small_out)) ? small_out : v27_st.cb_out_scratch;
        if (!out_buf || out_sz > DCP_V27_CB_SCRATCH_SIZE)
            return -ENOMEM;
        memset(out_buf, 0, out_sz);
    }

    v27_st.cb_ctx_stack[v27_st.cb_depth++] = ctx;
    int ret = v27_dispatch_callback(cb_num, pkt + 12U, in_sz, out_buf, out_sz);
    v27_st.cb_depth--;
    if (ret < 0)
        return ret;

    if (out_sz > 0U) {
        u8 *dst = pkt + 12U + in_sz;
        memcpy(dst, out_buf, out_sz);
        if (v27_st.io->dma_clean)
            v27_st.io->dma_clean(v27_st.io->ctx, dst, out_sz);
    }

    return v27_st.io->rtkit_send(v27_st.io->ctx, DCP_V27_EP_IOMFB, v27_msg_ack(ctx));
}

/*
 * Pump EP 0x37 inbound messages.
 * If @expect_ack is true, returns 1 when an ACK arrives for @expected_ack_ctx, 0 if idle,
 * or < 0 on protocol/transport error (latching FAILED).
 * If @expect_ack is false, any inbound ACK is unexpected and fails with -EPROTO.
 */
static int v27_pump_once(bool expect_ack, u8 expected_ack_ctx)
{
    u8 ep = 0U;
    u64 msg = 0ULL;
    int r = v27_st.io->rtkit_recv(v27_st.io->ctx, &ep, &msg);
    if (r < 0) {
        v27_fail(r);
        return r;
    }
    if (r == 0)
        return 0;
    if (ep == DCP_V27_EP_SYSTEM) {
        int sret = v27_sys_handle_msg(msg);
        if (sret < 0) {
            v27_fail(sret);
            return sret;
        }
        return 0;
    }
    if (ep != DCP_V27_EP_IOMFB) {
        v27_st.non37_rx_count++;
        return 0;
    }

    u64 type = msg & DCP_V27_MSG_TYPE_MASK;
    if (type != DCP_V27_MSG_TYPE_MSG) {
        v27_fail(-EPROTO);
        return -EPROTO;
    }

    u8 rx_ctx = (u8)((msg >> DCP_V27_MSG_CTX_SHIFT) & DCP_V27_MSG_CTX_MASK);
    bool is_ack = (msg & DCP_V27_MSG_ACK_BIT) != 0ULL;
    if (is_ack) {
        if (!expect_ack || rx_ctx != expected_ack_ctx) {
            v27_fail(-EPROTO);
            return -EPROTO;
        }
        return 1;
    }

    u16 off = (u16)((msg >> DCP_V27_MSG_OFF_SHIFT) & DCP_V27_MSG_OFF_MASK);
    u32 len = (u32)(msg >> DCP_V27_MSG_LEN_SHIFT);
    int ret = v27_handle_cb_msg(rx_ctx, off, len);
    if (ret < 0) {
        v27_fail(ret);
        return ret;
    }
    return 0;
}

static int v27_drain_all_callbacks(void)
{
    if (v27_st.io->poll_pmp)
        v27_st.io->poll_pmp(v27_st.io->ctx);
    for (u32 iter = 0; iter < DCP_V27_DRAIN_MAX_ITERS; iter++) {
        u8 ep = 0U;
        u64 msg = 0ULL;
        int r = v27_st.io->rtkit_recv(v27_st.io->ctx, &ep, &msg);
        if (r < 0) {
            if (v27_st.active)
                v27_record_diag(
                    V27_DIAG_STAGE_PRESENT_DRAIN,
                    (u16)(((u16)(v27_st.last_cb_ctx & 0xfU) << 12) | (v27_st.last_cb_num & 0xfffU)),
                    ((u32)(v27_st.cb_count & 0xfffU) << 12) | ((u32)(-r) & 0xfffU));
            v27_fail(r);
            return r;
        }
        if (r == 0)
            return 0;
        if (ep == DCP_V27_EP_SYSTEM) {
            int sret = v27_sys_handle_msg(msg);
            if (sret < 0) {
                v27_fail(sret);
                return sret;
            }
            continue;
        }
        if (ep != DCP_V27_EP_IOMFB) {
            v27_st.non37_rx_count++;
            continue;
        }
        if ((msg & DCP_V27_MSG_TYPE_MASK) != DCP_V27_MSG_TYPE_MSG ||
            (msg & DCP_V27_MSG_ACK_BIT) != 0ULL) {
            if (v27_st.active)
                v27_record_diag(
                    V27_DIAG_STAGE_PRESENT_DRAIN,
                    (u16)(((u16)(v27_st.last_cb_ctx & 0xfU) << 12) | (v27_st.last_cb_num & 0xfffU)),
                    ((u32)(v27_st.cb_count & 0xfffU) << 12) | (EPROTO & 0xfffU));
            v27_fail(-EPROTO);
            return -EPROTO;
        }
        u8 rx_ctx = (u8)((msg >> DCP_V27_MSG_CTX_SHIFT) & DCP_V27_MSG_CTX_MASK);
        u16 off = (u16)((msg >> DCP_V27_MSG_OFF_SHIFT) & DCP_V27_MSG_OFF_MASK);
        u32 len = (u32)(msg >> DCP_V27_MSG_LEN_SHIFT);
        int ret = v27_handle_cb_msg(rx_ctx, off, len);
        if (ret < 0) {
            if (v27_st.active)
                v27_record_diag(
                    V27_DIAG_STAGE_PRESENT_DRAIN,
                    (u16)(((u16)(v27_st.last_cb_ctx & 0xfU) << 12) | (v27_st.last_cb_num & 0xfffU)),
                    ((u32)(v27_st.last_cb_in_sz & 0xfffU) << 12) | ((u32)(-ret) & 0xfffU));
            v27_fail(ret);
            return ret;
        }
    }
    return 0;
}

static int v27_dcpep_call_ex(u32 tag, bool oob, u64 timeout_us, const void *in, u32 in_len,
                             void *out, u32 out_len)
{
    if (v27_st.failed)
        return v27_st.latched_err;
    if ((in_len > 0U && !in) || (out_len > 0U && !out))
        return -EINVAL;

    u8 ctx = (v27_st.cb_depth == 0U && oob) ? DCP_V27_CTX_OOBCMD : v27_active_call_ctx();
    u32 tx_base = 0U;
    int region = v27_tx_region(ctx, &tx_base);
    if (region < 0)
        return -EINVAL;

    u64 data_len64 = 12ULL + (u64)in_len + (u64)out_len;
    u64 stride64 = ALIGN_UP(data_len64, (u64)DCP_V27_PACKET_ALIGNMENT);
    u32 off = v27_st.tx_cursor[region];
    if (data_len64 > DCP_V27_CHANNEL_SIZE || stride64 > DCP_V27_CHANNEL_SIZE - off) {
        v27_fail(-ENOSPC);
        return -ENOSPC;
    }

    u32 data_len = (u32)data_len64;
    u32 stride = (u32)stride64;
    u8 *pkt = v27_st.shmem + tx_base + off;

    v27_put_le32(pkt + 0U, tag);
    v27_put_le32(pkt + 4U, in_len);
    v27_put_le32(pkt + 8U, out_len);
    if (in_len > 0U)
        memcpy(pkt + 12U, in, in_len);
    /* Prefill output with 0xff so unwritten firmware replies cannot masquerade as 0 (OK). */
    if (out_len > 0U)
        memset(pkt + 12U + in_len, 0xff, out_len);

    if (v27_st.io->dma_clean)
        v27_st.io->dma_clean(v27_st.io->ctx, pkt, data_len);

    v27_st.tx_cursor[region] = off + stride;
    v27_st.last_call_tag = tag;

    int ret = v27_st.io->rtkit_send(v27_st.io->ctx, DCP_V27_EP_IOMFB,
                                    v27_msg_word(ctx, false, (u16)off, data_len));
    if (ret < 0) {
        v27_st.tx_cursor[region] = off;
        v27_record_diag(V27_DIAG_STAGE_DCPEP_CALL,
                        (u16)(((u16)(ctx & 0xfU) << 12) | (v27_tag_num(tag) & 0xfffU)),
                        ((u32)(v27_st.last_cb_num & 0xfffU) << 12) | ((u32)(-ret) & 0xfffU));
        v27_fail(ret);
        return ret;
    }

    u64 t0 = v27_st.io->now_us(v27_st.io->ctx);
    for (;;) {
        int r = v27_pump_once(true, ctx);
        if (r < 0) {
            v27_st.tx_cursor[region] = off;
            v27_record_diag(V27_DIAG_STAGE_DCPEP_CALL,
                            (u16)(((u16)(ctx & 0xfU) << 12) | (v27_tag_num(tag) & 0xfffU)),
                            ((u32)(v27_st.last_cb_num & 0xfffU) << 12) | ((u32)(-r) & 0xfffU));
            return r;
        }
        if (r == 1) {
            if (out_len > 0U) {
                u8 *rep = pkt + 12U + in_len;
                if (v27_st.io->dma_inval)
                    v27_st.io->dma_inval(v27_st.io->ctx, rep, out_len);
                memcpy(out, rep, out_len);
            }
            v27_st.tx_cursor[region] = off;
            return 0;
        }
        if (v27_st.io->poll_pmp)
            v27_st.io->poll_pmp(v27_st.io->ctx);
        if (v27_st.io->pet_wdt)
            v27_st.io->pet_wdt(v27_st.io->ctx);
        if (v27_st.io->now_us(v27_st.io->ctx) - t0 >= timeout_us) {
            v27_st.tx_cursor[region] = off;
            v27_record_diag(V27_DIAG_STAGE_DCPEP_CALL,
                            (u16)(((u16)(ctx & 0xfU) << 12) | (v27_tag_num(tag) & 0xfffU)),
                            ((u32)(v27_st.last_cb_num & 0xfffU) << 12) | (ETIMEDOUT & 0xfffU));
            v27_fail(-ETIMEDOUT);
            return -ETIMEDOUT;
        }
        v27_st.io->udelay(v27_st.io->ctx, 50U);
    }
}

static int v27_dcpep_call(u32 tag, const void *in, u32 in_len, void *out, u32 out_len)
{
    return v27_dcpep_call_ex(tag, false, DCP_V27_CALL_TIMEOUT_US, in, in_len, out, out_len);
}

static int v27_dcpep_wait_init_complete(void)
{
    u64 t0 = v27_st.io->now_us(v27_st.io->ctx);
    u32 rx_count = 0U;
    u8 last_ep = 0U;
    u8 last_type = 0U;

    for (;;) {
        u8 ep = 0U;
        u64 msg = 0ULL;
        int r = v27_st.io->rtkit_recv(v27_st.io->ctx, &ep, &msg);
        if (r < 0) {
            v27_record_diag(V27_DIAG_STAGE_INIT_COMPLETE, (u16)(((u16)last_ep << 8) | last_type),
                            ((rx_count & 0xfffU) << 12) | ((u32)(-r) & 0xfffU));
            return r;
        }
        if (r == 1) {
            rx_count++;
            last_ep = ep;
            last_type = (u8)(msg & DCP_V27_MSG_TYPE_MASK);
            if (ep == DCP_V27_EP_SYSTEM) {
                int sret = v27_sys_handle_msg(msg);
                if (sret < 0)
                    return sret;
                continue;
            }
            if (ep == DCP_V27_EP_IOMFB) {
                u64 type = msg & DCP_V27_MSG_TYPE_MASK;
                if (type == DCP_V27_MSG_TYPE_INIT_DONE)
                    return 0;
                if (type == DCP_V27_MSG_TYPE_MSG && (msg & DCP_V27_MSG_ACK_BIT) == 0ULL) {
                    u8 rx_ctx = (u8)((msg >> DCP_V27_MSG_CTX_SHIFT) & DCP_V27_MSG_CTX_MASK);
                    u16 off = (u16)((msg >> DCP_V27_MSG_OFF_SHIFT) & DCP_V27_MSG_OFF_MASK);
                    u32 len = (u32)(msg >> DCP_V27_MSG_LEN_SHIFT);
                    int cb_ret = v27_handle_cb_msg(rx_ctx, off, len);
                    if (cb_ret < 0) {
                        v27_record_diag(V27_DIAG_STAGE_INIT_COMPLETE,
                                        (u16)(0x8000U | (v27_st.last_cb_num & 0x7fffU)),
                                        ((rx_count & 0xfffU) << 12) | ((u32)(-cb_ret) & 0xfffU));
                        return cb_ret;
                    }
                    continue;
                }
                v27_record_diag(V27_DIAG_STAGE_INIT_COMPLETE,
                                (u16)(((u16)last_ep << 8) | last_type),
                                ((rx_count & 0xfffU) << 12) | (EPROTO & 0xfffU));
                return -EPROTO;
            }
        }
        if (v27_st.io->poll_pmp)
            v27_st.io->poll_pmp(v27_st.io->ctx);
        if (v27_st.io->pet_wdt)
            v27_st.io->pet_wdt(v27_st.io->ctx);
        if (v27_st.io->now_us(v27_st.io->ctx) - t0 >= DCP_V27_INIT_TIMEOUT_US) {
            v27_record_diag(V27_DIAG_STAGE_INIT_COMPLETE, (u16)(((u16)last_ep << 8) | last_type),
                            ((rx_count & 0xfffU) << 12) | (ETIMEDOUT & 0xfffU));
            return -ETIMEDOUT;
        }
        v27_st.io->udelay(v27_st.io->ctx, 100U);
    }
}

static int v27_run_client_open_seq(void)
{
    static const u8 notify_clients[9][8] = {
        {0},
        {6},
        {6, 7},
        {6, 7, 8},
        {6, 7, 8, 10},
        {6, 7, 8, 10, 11},
        {6, 7, 8, 10, 11, 12},
        {6, 7, 8, 10, 11, 12, 25},
        {6, 7, 8, 10, 11, 12, 25, 26},
    };
    u8 zero4[4] = {0};
    u8 zero8[8] = {0};
    u8 one4[4] = {1, 0, 0, 0};
    u8 cfg415_in[0x0c] = {0};
    u8 cfg415_out[0x0c] = {0};
    u8 res4[4] = {0};
    u8 res8[8] = {0};
    int ret;

    /* Exact V27.2 client-open sequence from Linux iomfb_template.c (NEVER A463!):
     * A503 -> A461(0) -> A503 -> A465 -> A508(0) -> A033 x9 -> A464(0) ->
     * A539 -> A516 -> A535 -> A539 -> A537(1) -> A539 -> A462.
     */
    ret = v27_dcpep_call(DCP_V27_TAG('A', 503), zero4, sizeof(zero4), res8, sizeof(res8));
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 461), zero4, sizeof(zero4), res4, sizeof(res4));
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 503), zero4, sizeof(zero4), res8, sizeof(res8));
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 465), cfg415_in, sizeof(cfg415_in), cfg415_out,
                         sizeof(cfg415_out));
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 508), zero4, sizeof(zero4), res4, sizeof(res4));
    if (ret < 0)
        return ret;

    for (u32 step = 0U; step < 9U; step++) {
        u8 cfg033[0x6c];
        memset(cfg033, 0, sizeof(cfg033));
        for (u32 i = 0U; i < step; i++)
            v27_put_le32(cfg033 + i * 4U, notify_clients[step][i]);
        ret = v27_dcpep_call(DCP_V27_TAG('A', 33), cfg033, sizeof(cfg033), NULL, 0U);
        if (ret < 0)
            return ret;
    }

    ret = v27_dcpep_call(DCP_V27_TAG('A', 464), zero8, sizeof(zero8), res8, sizeof(res8));
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 539), NULL, 0U, res4, sizeof(res4));
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 516), NULL, 0U, NULL, 0U);
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 535), NULL, 0U, res4, sizeof(res4));
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 539), NULL, 0U, res4, sizeof(res4));
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 537), one4, sizeof(one4), NULL, 0U);
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 539), NULL, 0U, res4, sizeof(res4));
    if (ret < 0)
        return ret;
    ret = v27_dcpep_call(DCP_V27_TAG('A', 462), NULL, 0U, res4, sizeof(res4));
    return ret;
}

/* ---- Bounded zero-malloc OSSerialize TimingElements parser (Linux parser.c parity) ---- */

#define DCP_V27_OSSER_HEADER    0xd3U
#define DCP_V27_OSSER_DICT      1U
#define DCP_V27_OSSER_ARRAY     2U
#define DCP_V27_OSSER_INT64     4U
#define DCP_V27_OSSER_STRING    9U
#define DCP_V27_OSSER_BLOB      10U
#define DCP_V27_OSSER_BOOL      11U
#define DCP_V27_OSSER_MAX_DEPTH 16U

struct v27_osser {
    const u8 *blob;
    u32 len;
    u32 pos;
};

struct v27_selected_mode {
    u32 nr_timings;
    bool valid;
    u32 timing_mode_id;
    u32 color_mode_id;
    u32 precise_sync_rate;
    bool is_vrr;
};

static bool v27_osser_tag(struct v27_osser *c, u32 *type_out, u32 *size_out)
{
    if (c->pos > c->len || c->pos > 0xffffffffU - 3U)
        return false;
    u32 aligned = (c->pos + 3U) & ~3U;
    if (aligned > c->len || c->len - aligned < 4U)
        return false;
    u32 raw = v27_get_le32(c->blob + aligned);
    c->pos = aligned + 4U;
    if (((raw >> 29) & 3U) != 0U)
        return false;
    *size_out = raw & 0xffffffU;
    *type_out = (raw >> 24) & 0x1fU;
    return true;
}

static bool v27_osser_int64(struct v27_osser *c, s64 *out)
{
    u32 type = 0, sz = 0;
    if (!v27_osser_tag(c, &type, &sz) || type != DCP_V27_OSSER_INT64)
        return false;
    if (c->len - c->pos < 8U)
        return false;
    *out = (s64)v27_get_le64(c->blob + c->pos);
    c->pos += 8U;
    return true;
}

static bool v27_osser_bool(struct v27_osser *c, bool *out)
{
    u32 type = 0, sz = 0;
    if (!v27_osser_tag(c, &type, &sz) || type != DCP_V27_OSSER_BOOL)
        return false;
    *out = (sz != 0U);
    return true;
}

static bool v27_osser_key(struct v27_osser *c, char key[48])
{
    u32 type = 0, sz = 0;
    if (!v27_osser_tag(c, &type, &sz) || type != DCP_V27_OSSER_STRING || sz > c->len - c->pos)
        return false;
    u32 copy = (sz < 47U) ? sz : 47U;
    if (copy > 0U)
        memcpy(key, c->blob + c->pos, copy);
    key[copy] = '\0';
    c->pos += sz;
    return true;
}

static bool v27_osser_skip(struct v27_osser *c, u32 depth)
{
    if (depth >= DCP_V27_OSSER_MAX_DEPTH)
        return false;
    u32 type = 0, sz = 0;
    if (!v27_osser_tag(c, &type, &sz))
        return false;
    switch (type) {
        case DCP_V27_OSSER_DICT:
            if (sz > 0x7fffffU)
                return false;
            sz *= 2U;
            /* fallthrough */
        case DCP_V27_OSSER_ARRAY:
            for (u32 i = 0; i < sz; i++) {
                if (!v27_osser_skip(c, depth + 1U))
                    return false;
            }
            return true;
        case DCP_V27_OSSER_INT64:
            if (c->len - c->pos < 8U)
                return false;
            c->pos += 8U;
            return true;
        case DCP_V27_OSSER_STRING:
        case DCP_V27_OSSER_BLOB:
            if (sz > c->len - c->pos)
                return false;
            c->pos += sz;
            return true;
        case DCP_V27_OSSER_BOOL:
            return true;
        default:
            return false;
    }
}

static __attribute__((noinline)) bool v27_osser_parse_dim(struct v27_osser *c, s64 *active_out,
                                                          s64 *rate_out)
{
    u32 type = 0, n = 0;
    if (!v27_osser_tag(c, &type, &n) || type != DCP_V27_OSSER_DICT)
        return false;
    *active_out = -1;
    if (rate_out)
        *rate_out = -1;
    char key[48];
    for (u32 i = 0; i < n; i++) {
        if (!v27_osser_key(c, key))
            return false;
        if (strcmp(key, "Active") == 0) {
            if (!v27_osser_int64(c, active_out))
                return false;
        } else if (rate_out && strcmp(key, "PreciseSyncRate") == 0) {
            if (!v27_osser_int64(c, rate_out))
                return false;
        } else {
            if (!v27_osser_skip(c, 1U))
                return false;
        }
    }
    return true;
}

static __attribute__((noinline)) bool v27_osser_parse_colors(struct v27_osser *c,
                                                             s64 *best_color_id_out)
{
    u32 type = 0, arr_n = 0;
    if (!v27_osser_tag(c, &type, &arr_n) || type != DCP_V27_OSSER_ARRAY)
        return false;

    s64 sdr_rgb_score = -1, sdr_rgb_id = -1;
    s64 sdr_444_score = -1, sdr_444_id = -1;
    s64 sdr_score = -1, sdr_id = -1;
    s64 best_score = -1, best_id = -1;
    char key[48];

    for (u32 i = 0; i < arr_n; i++) {
        u32 dtype = 0, dn = 0;
        if (!v27_osser_tag(c, &dtype, &dn) || dtype != DCP_V27_OSSER_DICT)
            return false;

        /* Linux parser.c:770: ColorModes IsVirtual defaults to true! */
        bool is_virtual = true;
        s64 id = -1, score = -1, depth = -1, eotf = -1;
        s64 pix_enc = -1, colorimetry = -1, dyn_range = -1;

        for (u32 j = 0; j < dn; j++) {
            if (!v27_osser_key(c, key))
                return false;
            bool ok;
            if (strcmp(key, "IsVirtual") == 0)
                ok = v27_osser_bool(c, &is_virtual);
            else if (strcmp(key, "ID") == 0)
                ok = v27_osser_int64(c, &id);
            else if (strcmp(key, "Score") == 0)
                ok = v27_osser_int64(c, &score);
            else if (strcmp(key, "Depth") == 0)
                ok = v27_osser_int64(c, &depth);
            else if (strcmp(key, "EOTF") == 0)
                ok = v27_osser_int64(c, &eotf);
            else if (strcmp(key, "PixelEncoding") == 0)
                ok = v27_osser_int64(c, &pix_enc);
            else if (strcmp(key, "Colorimetry") == 0)
                ok = v27_osser_int64(c, &colorimetry);
            else if (strcmp(key, "DynamicRange") == 0)
                ok = v27_osser_int64(c, &dyn_range);
            else
                ok = v27_osser_skip(c, 2U);
            if (!ok)
                return false;
        }

        if (is_virtual || id < 0 || id > 0xffffffffLL || score < 0 || depth < 8 || depth > 12 ||
            eotf < 0 || eotf >= 4 || pix_enc < 0 || pix_enc >= 15 || colorimetry < 0 ||
            colorimetry >= 17 || dyn_range < 0 || dyn_range >= 2)
            continue;

        if (eotf == 0) { /* DCP_EOTF_SDR_GAMMA */
            if (pix_enc == 0 && depth <= 10 && score > sdr_rgb_score) {
                sdr_rgb_score = score;
                sdr_rgb_id = id;
            } else if (pix_enc == 3 && depth <= 10 && score > sdr_444_score) {
                /* DCP_COLOR_FORMAT_YCBCR444 == 3 */
                sdr_444_score = score;
                sdr_444_id = id;
            }
            if (score > sdr_score) {
                sdr_score = score;
                sdr_id = id;
            }
        }
        if (score > best_score) {
            best_score = score;
            best_id = id;
        }
    }

    if (sdr_rgb_score >= 0)
        *best_color_id_out = sdr_rgb_id;
    else if (sdr_444_score >= 0)
        *best_color_id_out = sdr_444_id;
    else if (sdr_score >= 0)
        *best_color_id_out = sdr_id;
    else
        *best_color_id_out = best_id;
    return true;
}

static __attribute__((noinline)) void v27_select_timing_mode(u32 fb_w, u32 fb_h,
                                                             struct v27_selected_mode *out)
{
    memset(out, 0, sizeof(*out));
    if (!v27_st.raw_pool)
        return;

    const u8 *blob = NULL;
    u32 blob_len = 0U;
    for (u32 i = 0; i < v27_st.raw_count; i++) {
        const struct dcp_v27_raw_prop *r = &v27_st.raw_props[i];
        if (r->service == 0U && strcmp(r->key, "TimingElements") == 0) {
            blob = v27_st.raw_pool + r->data_off;
            blob_len = r->size;
            break;
        }
    }
    if (!blob || blob_len < 8U || v27_get_le32(blob) != DCP_V27_OSSER_HEADER)
        return;

    struct v27_osser c = {.blob = blob, .len = blob_len, .pos = 4U};
    u32 arr_type = 0, arr_n = 0;
    if (!v27_osser_tag(&c, &arr_type, &arr_n) || arr_type != DCP_V27_OSSER_ARRAY || arr_n > 256U)
        return;

    bool best_exact = false;
    bool best_pref = false;
    s64 best_score = -1;
    char key[48];

    for (u32 i = 0; i < arr_n; i++) {
        u32 entry_pos = c.pos;
        u32 dtype = 0, dn = 0;
        bool ok = v27_osser_tag(&c, &dtype, &dn) && dtype == DCP_V27_OSSER_DICT;

        bool is_virtual = false;
        bool is_pref = false;
        s64 id = -1, score = -1, color_id = -1;
        s64 hw = -1, vh = -1, vrate = -1;
        s64 min_vrr = 0, max_vrr = 0;
        u32 vrr_seen = 0U;

        for (u32 j = 0; ok && j < dn; j++) {
            if (!v27_osser_key(&c, key)) {
                ok = false;
                break;
            }
            if (is_virtual)
                ok = v27_osser_skip(&c, 1U);
            else if (strcmp(key, "ID") == 0)
                ok = v27_osser_int64(&c, &id);
            else if (strcmp(key, "Score") == 0)
                ok = v27_osser_int64(&c, &score);
            else if (strcmp(key, "IsVirtual") == 0)
                ok = v27_osser_bool(&c, &is_virtual);
            else if (strcmp(key, "IsPreferred") == 0)
                ok = v27_osser_bool(&c, &is_pref);
            else if (strcmp(key, "HorizontalAttributes") == 0)
                ok = v27_osser_parse_dim(&c, &hw, NULL);
            else if (strcmp(key, "VerticalAttributes") == 0)
                ok = v27_osser_parse_dim(&c, &vh, &vrate);
            else if (strcmp(key, "MinimumVariableRefreshRate") == 0) {
                vrr_seen |= 1U;
                ok = v27_osser_int64(&c, &min_vrr);
            } else if (strcmp(key, "MaximumVariableRefreshRate") == 0) {
                vrr_seen |= 2U;
                ok = v27_osser_int64(&c, &max_vrr);
            } else if (strcmp(key, "ColorModes") == 0)
                ok = v27_osser_parse_colors(&c, &color_id);
            else
                ok = v27_osser_skip(&c, 1U);
        }

        if (!ok) {
            c.pos = entry_pos;
            if (!v27_osser_skip(&c, 0U))
                return;
            continue;
        }

        if (is_virtual || id < 0 || id > 0xffffffffLL || score < 0 || color_id < 0 || hw <= 0 ||
            vh <= 0 || vrate <= 0 || vrate > 0xffffffffLL)
            continue;

        out->nr_timings++;

        u32 rate = (u32)vrate;
        u32 nom120 = 120U << 16;
        bool promo_120 = (rate >= nom120 - nom120 / 500U && rate <= nom120 + nom120 / 500U);
        u32 lo = (vrr_seen == 3U && min_vrr >= 0 && min_vrr <= 0xffffffffLL) ? (u32)min_vrr : 0U;
        u32 hi = (vrr_seen == 3U && max_vrr >= 0 && max_vrr <= 0xffffffffLL) ? (u32)max_vrr : 0U;
        if (!lo && !hi && promo_120) {
            lo = 24U << 16;
            hi = rate;
        }
        bool is_vrr = (lo >= (1U << 16) && lo < hi && hi <= rate);
        bool exact = ((u32)hw == fb_w && (u32)vh == fb_h);

        bool better = !out->valid;
        if (!better) {
            if (exact != best_exact)
                better = exact;
            else if (rate != out->precise_sync_rate)
                better = rate > out->precise_sync_rate;
            else if (is_pref != best_pref)
                better = is_pref;
            else
                better = score > best_score;
        }
        if (better) {
            out->valid = true;
            out->timing_mode_id = (u32)id;
            out->color_mode_id = (u32)color_id;
            out->precise_sync_rate = rate;
            out->is_vrr = is_vrr;
            best_exact = exact;
            best_pref = is_pref;
            best_score = score;
        }
    }
}

static int v27_check_watchdog(void)
{
    if (v27_st.swap_state == HV_CSM_DCP_SWAP_IDLE)
        return 0;
    u64 now = v27_st.io->now_us(v27_st.io->ctx);
    if (v27_st.swap_state == HV_CSM_DCP_SWAP_A456_SENT ||
        v27_st.swap_state == HV_CSM_DCP_SWAP_A458_SENT) {
        if (now >= v27_st.swap_rpc_sent_us &&
            now - v27_st.swap_rpc_sent_us >= DCP_V27_SWAP_WATCHDOG_US) {
            u16 tag_num = (v27_st.swap_state == HV_CSM_DCP_SWAP_A456_SENT) ? 456U : 458U;
            v27_st.tx_cursor[0] = v27_st.swap_tx_off;
            v27_record_diag(V27_DIAG_STAGE_DCPEP_CALL,
                            (u16)(((u16)DCP_V27_CTX_CMD << 12) | (tag_num & 0xfffU)),
                            ((u32)(v27_st.last_cb_num & 0xfffU) << 12) | (ETIMEDOUT & 0xfffU));
            v27_fail(-ETIMEDOUT);
            return -ETIMEDOUT;
        }
        return 0;
    }
    if (now >= v27_st.swap_submit_us && now - v27_st.swap_submit_us >= DCP_V27_SWAP_WATCHDOG_US) {
        u32 disp_err =
            v27_st.io->read_dart_err ? v27_st.io->read_dart_err(v27_st.io->ctx, true) : 0U;
        u32 dcp_err =
            v27_st.io->read_dart_err ? v27_st.io->read_dart_err(v27_st.io->ctx, false) : 0U;
        u32 hi_byte =
            v27_st.a463_status ? (0x80U | (v27_st.a463_status & 0x7fU)) : (v27_st.cb_count & 0x7fU);
        u32 nib2 = ((disp_err & DCP_V27_DART_ERROR_FLAG) ? 8U : 0U) |
                   ((dcp_err & DCP_V27_DART_ERROR_FLAG) ? 4U : 0U) |
                   (v27_st.non37_rx_count ? 2U : 0U) | (u32)(v27_st.last_a458_out0 & 1U);
        u32 nib1 = (v27_st.sys_powerlog_opened ? 8U : 0U) | (v27_st.sys_system_opened ? 4U : 0U) |
                   (v27_st.sys_started ? 2U : 0U) |
                   ((v27_st.a473_called && v27_st.a478_called) ? 1U : 0U);
        u32 nib0 = (v27_st.d594_count ? 8U : 0U) | (v27_st.d589_count ? 4U : 0U) |
                   (v27_st.a463_called ? 2U : 0U) | (v27_st.a534_called ? 1U : 0U);
        u16 sub = (u16)(((u16)(v27_st.last_cb_ctx & 0xfU) << 12) | (v27_st.last_cb_num & 0xfffU));
        u32 detail = (hi_byte << 16) | ((v27_st.inflight_swap_id & 0xfU) << 12) | (nib2 << 8) |
                     (nib1 << 4) | nib0;
        v27_record_diag(V27_DIAG_STAGE_PRESENT_WATCHDOG, sub, detail);
        v27_fail(-ETIMEDOUT);
        return -ETIMEDOUT;
    }
    return 0;
}

static __attribute__((noinline)) int v27_apply_init_color_matrix(void)
{
    /* Linux apple_drv.c:671 + iomfb_template.c:4269-4334, 5622-5645:
     * Every power-on sets color_mgmt_changed = true so A473 (location 9, Q32.32 identity)
     * followed by A478 (0x10000 = 1.0 brightness correction) runs before the first swap.
     */
    u8 a473_in[DCP_V27_A473_IN_SIZE] = {0};
    u8 a473_out[4] = {0};
    v27_put_le32(a473_in + 0x00U, DCP_V27_A473_LOCATION);
    v27_put_le64(a473_in + 0x04U + 0U * 8U, 1ULL << 32);
    v27_put_le64(a473_in + 0x04U + 4U * 8U, 1ULL << 32);
    v27_put_le64(a473_in + 0x04U + 8U * 8U, 1ULL << 32);

    int ret = v27_dcpep_call_ex(DCP_V27_TAG('A', 473), false, DCP_V27_CALL_TIMEOUT_US, a473_in,
                                sizeof(a473_in), a473_out, sizeof(a473_out));
    if (ret < 0)
        return ret;
    v27_st.a473_called = true;
    v27_st.a473_status = v27_get_le32(a473_out);

    u8 a478_in[DCP_V27_A478_IN_SIZE] = {0};
    u8 a478_out[4] = {0};
    v27_put_le32(a478_in, DCP_V27_BRIGHTNESS_CORR_1_0);
    ret = v27_dcpep_call_ex(DCP_V27_TAG('A', 478), false, DCP_V27_CALL_TIMEOUT_US, a478_in,
                            sizeof(a478_in), a478_out, sizeof(a478_out));
    if (ret < 0)
        return ret;
    v27_st.a478_called = true;
    return 0;
}

/* ---- SYSTEM_ENDPOINT (EP 0x20) AFKv2 client (Linux systemep.c + afk.c parity) ---- */

static int v27_sys_tx_send(u16 iface, u64 token, u8 ftype, u8 fcat, u16 if_flags,
                           const void *payload, u32 payload_len)
{
    struct dcp_v27_afk_ring *tx = &v27_st.sys_tx;
    const struct hv_csm_dcp_v27_io *io = v27_st.io;

    if (!tx->ready || !iface || payload_len > DCP_V27_AFKV2_CMD_SIZE + DCP_V27_AFKV2_OOB_SIZE ||
        (payload_len > 0U && !payload))
        return -EINVAL;

    if (io->dma_inval)
        io->dma_inval(io->ctx, tx->rptr, tx->stride);
    u32 rptr = v27_get_le32(tx->rptr);
    u32 wptr = v27_get_le32(tx->wptr);
    if (!tx->stride || !tx->bufsz || rptr >= tx->bufsz || wptr >= tx->bufsz ||
        (rptr % tx->stride) != 0U || (wptr % tx->stride) != 0U)
        return -EPROTO;

    u32 total_epic_size = DCP_V27_AFKV2_HDR_SIZE + payload_len;
    u32 total_size = DCP_V27_AFK_QE_SIZE + total_epic_size;
    if (total_size >= tx->bufsz)
        return -EPROTO;

    /* Retain one empty slot per Linux afk_ring_tx_has_space(). */
    u32 avail = (rptr > wptr) ? (rptr - wptr) : (tx->bufsz - wptr + rptr);
    u32 needed = ALIGN_UP(total_size, tx->stride);
    u32 tail = tx->bufsz - wptr;
    if (total_size > tail)
        needed += tail;
    if (needed >= avail)
        return -ENOSPC;

    u8 *hdr = tx->buf + wptr;
    u8 *hdr2 = NULL;
    u32 data_off;

    if (wptr < rptr) {
        if (wptr + total_size > rptr)
            return -ENOSPC;
        data_off = wptr + DCP_V27_AFK_QE_SIZE;
    } else {
        if (wptr + DCP_V27_AFK_QE_SIZE > tx->bufsz)
            return -ENOSPC;
        if (wptr + total_size > tx->bufsz) {
            if (DCP_V27_AFK_QE_SIZE > rptr || DCP_V27_AFK_QE_SIZE + total_epic_size > rptr)
                return -ENOSPC;
            hdr2 = tx->buf;
            data_off = DCP_V27_AFK_QE_SIZE;
        } else {
            data_off = wptr + DCP_V27_AFK_QE_SIZE;
        }
    }

    v27_put_le32(hdr + 0U, DCP_V27_AFK_QE_MAGIC);
    v27_put_le32(hdr + 4U, total_epic_size);
    v27_put_le32(hdr + 8U, 0U);
    v27_put_le32(hdr + 12U, 0U);
    if (hdr2) {
        memcpy(hdr2, hdr, DCP_V27_AFK_QE_SIZE);
        if (io->dma_clean)
            io->dma_clean(io->ctx, hdr, DCP_V27_AFK_QE_SIZE);
    }

    u8 *frame = tx->buf + data_off;
    memset(frame, 0, DCP_V27_AFKV2_HDR_SIZE);
    frame[0] = v27_st.sys_qe_seq++;
    v27_put_le16(frame + 2U, iface);
    v27_put_le32(frame + 4U, payload_len + 16U);
    v27_put_le64(frame + 8U, token);
    frame[16] = ftype;
    frame[17] = fcat;
    v27_put_le16(frame + 18U, if_flags);
    if (payload_len > 0U)
        memcpy(frame + DCP_V27_AFKV2_HDR_SIZE, payload, payload_len);

    if (io->dma_clean)
        io->dma_clean(io->ctx, hdr2 ? hdr2 : hdr, total_size);

    u32 next_wptr = ALIGN_UP(data_off + total_epic_size, tx->stride);
    if (next_wptr == tx->bufsz)
        next_wptr = 0U;
    v27_put_le32(tx->wptr, next_wptr);
    if (io->dma_clean)
        io->dma_clean(io->ctx, tx->wptr, tx->stride);

    return io->rtkit_send(io->ctx, DCP_V27_EP_SYSTEM,
                          ((u64)DCP_V27_RBEP_SEND << 48) | (u64)next_wptr);
}

/*
 * Parse AFKv2 announce OSSerialize props matching Linux parser.c:parse_epic_service_init()
 * with h17p_keys=true and epic_unit_first=true:
 *   - Returns  1 if all 3 EPIC/H17P keys parsed (writes class into @class_out).
 *   - Returns  0 if valid OSSerialize but missing identity (triggers afk_name_fallback).
 *   - Returns -1 if OSSerialize blob is malformed (ignored cleanly per Linux afk.c:2134).
 */
static __attribute__((noinline)) int v27_sys_parse_announce_props(const u8 *props, u32 props_size,
                                                                  char class_out[48])
{
    if (props_size < 8U || v27_get_le32(props) != DCP_V27_OSSER_HEADER)
        return -1;

    struct v27_osser c = {.blob = props, .len = props_size, .pos = 4U};
    u32 dtype = 0U, dn = 0U;
    if (!v27_osser_tag(&c, &dtype, &dn) || dtype != DCP_V27_OSSER_DICT || dn > 256U)
        return -1;

    bool parsed_name = false;
    bool parsed_class = false;
    bool parsed_unit = false;
    bool explicit_unit = false;
    char key[48];
    char val[48];

    class_out[0] = '\0';
    for (u32 i = 0; i < dn; i++) {
        if (!v27_osser_key(&c, key))
            return -1;
        if (strcmp(key, "EPICName") == 0 || strcmp(key, "compartment") == 0) {
            if (!v27_osser_key(&c, val))
                return -1;
            parsed_name = true;
        } else if (strcmp(key, "EPICProviderClass") == 0 || strcmp(key, "name") == 0) {
            if (!v27_osser_key(&c, class_out))
                return -1;
            parsed_class = true;
        } else if (strcmp(key, "EPICUnit") == 0 ||
                   (!explicit_unit && strcmp(key, "interface-id") == 0)) {
            s64 unit = 0;
            if (!v27_osser_int64(&c, &unit))
                return -1;
            parsed_unit = true;
            if (strcmp(key, "EPICUnit") == 0)
                explicit_unit = true;
        } else {
            if (!v27_osser_skip(&c, 1U))
                return -1;
        }
    }

    return (parsed_name && parsed_class && parsed_unit) ? 1 : 0;
}

static __attribute__((noinline)) int v27_sys_handle_announce(u16 iface, const u8 *payload,
                                                             u32 payload_size)
{
    if (payload_size < 32U)
        return 0;

    char name[32];
    memcpy(name, payload, sizeof(name));
    name[sizeof(name) - 1U] = '\0';

    const char *svc_name = name;
    char epic_class[48];
    u32 props_size = payload_size - 32U;
    if (props_size > 36U) {
        int pr = v27_sys_parse_announce_props(payload + 32U, props_size, epic_class);
        if (pr < 0)
            return 0;
        if (pr > 0)
            svc_name = epic_class;
    }

    bool is_system = (strcmp(svc_name, "system") == 0);
    bool is_powerlog = (strcmp(svc_name, "powerlog-service") == 0);
    if (!is_system && !is_powerlog)
        return 0;

    for (u32 i = 0; i < v27_st.sys_opened_count; i++) {
        if (v27_st.sys_opened_ifaces[i] == iface)
            return 0;
    }

    int ret = v27_sys_tx_send(iface, 0ULL, DCP_V27_AFKV2_OPEN, DCP_V27_AFKV2_REPORT, 1U, NULL, 0U);
    if (ret < 0) {
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 7U,
                        ((u32)(iface & 0xfffU) << 12) | ((u32)(-ret) & 0xfffU));
        return ret;
    }

    if (v27_st.sys_opened_count < DCP_V27_SYS_MAX_OPENED)
        v27_st.sys_opened_ifaces[v27_st.sys_opened_count++] = iface;
    if (is_system)
        v27_st.sys_system_opened = true;
    if (is_powerlog)
        v27_st.sys_powerlog_opened = true;
    return 0;
}

static void v27_sys_retire_iface(u16 iface)
{
    for (u32 i = 0; i < v27_st.sys_opened_count; i++) {
        if (v27_st.sys_opened_ifaces[i] == iface) {
            v27_st.sys_opened_ifaces[i] = v27_st.sys_opened_ifaces[--v27_st.sys_opened_count];
            return;
        }
    }
}

static int v27_sys_rx_handle(u32 channel, u32 qtype, const u8 *data, u32 size)
{
    if (channel != 0U || qtype != 0U || size < DCP_V27_AFKV2_HDR_SIZE)
        return 0;

    u16 iface = v27_get_le16(data + 2U);
    u32 flen = v27_get_le32(data + 4U);
    u64 token = v27_get_le64(data + 8U);
    u8 ftype = data[16];
    u8 fcat = data[17];
    u16 if_flags = v27_get_le16(data + 18U);

    if (!iface || fcat > DCP_V27_AFKV2_RESPONSE || flen < 16U || flen != size - 8U)
        return 0;

    const u8 *payload = data + DCP_V27_AFKV2_HDR_SIZE;
    u32 payload_size = flen - 16U;

    if (fcat == DCP_V27_AFKV2_REPORT) {
        if (ftype == DCP_V27_EPIC_SUBTYPE_ANNOUNCE_V2)
            return v27_sys_handle_announce(iface, payload, payload_size);
        if ((ftype == DCP_V27_AFKV2_CLOSE && if_flags == 1U) ||
            (ftype == DCP_V27_AFKV2_CLOSED && token == 0ULL && (if_flags & 0xffU) == 1U &&
             payload_size == 1U && payload[0] == 0U))
            v27_sys_retire_iface(iface);
        return 0;
    }

    if (fcat == DCP_V27_AFKV2_COMMAND) {
        if (payload_size < DCP_V27_AFKV2_CMD_SIZE || (payload[0] & ~1U) != 0U ||
            v27_get_le16(payload + 2U) != 0U)
            return 0;
        bool oob = (payload[0] & 1U) != 0U;
        if (oob && payload_size < DCP_V27_AFKV2_CMD_SIZE + DCP_V27_AFKV2_OOB_SIZE)
            return 0;
        u8 rep[DCP_V27_AFKV2_CMD_SIZE + DCP_V27_AFKV2_OOB_SIZE];
        memset(rep, 0, sizeof(rep));
        rep[0] = oob ? 1U : 0U;
        rep[1] = payload[1];
        v27_put_le32(rep + 4U, DCP_V27_AFKV2_ERR_UNSUP);
        if (oob) {
            memcpy(rep + 8U, payload + 8U, 8U);
            memcpy(rep + 16U, payload + 16U, 8U);
        }
        return v27_sys_tx_send(iface, token, ftype, DCP_V27_AFKV2_RESPONSE, 0U, rep,
                               oob ? (DCP_V27_AFKV2_CMD_SIZE + DCP_V27_AFKV2_OOB_SIZE)
                                   : DCP_V27_AFKV2_CMD_SIZE);
    }

    return 0;
}

static int v27_sys_rx_drain(void)
{
    struct dcp_v27_afk_ring *rx = &v27_st.sys_rx;
    const struct hv_csm_dcp_v27_io *io = v27_st.io;

    if (!rx->ready || !v27_st.sys_rx_scratch)
        return 0;

    u32 budget = rx->stride ? (rx->bufsz / rx->stride) : 1U;
    for (u32 iter = 0; iter < budget; iter++) {
        if (io->dma_inval)
            io->dma_inval(io->ctx, rx->wptr, rx->stride);
        u32 rptr = v27_get_le32(rx->rptr);
        u32 wptr = v27_get_le32(rx->wptr);

        if (!rx->stride || rx->bufsz < DCP_V27_AFK_QE_SIZE ||
            rptr > rx->bufsz - DCP_V27_AFK_QE_SIZE || wptr >= rx->bufsz ||
            (rptr % rx->stride) != 0U || (wptr % rx->stride) != 0U) {
            v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 8U, (rptr & 0xfffU) | (EPROTO << 12));
            return -EPROTO;
        }
        if (rptr == wptr)
            return 0;

        if (io->dma_inval)
            io->dma_inval(io->ctx, rx->buf + rptr, DCP_V27_AFK_QE_SIZE);
        u32 magic = v27_get_le32(rx->buf + rptr);
        u32 size = v27_get_le32(rx->buf + rptr + 4U);
        if (magic != DCP_V27_AFK_QE_MAGIC) {
            v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 9U, magic & 0xffffffU);
            return -EPROTO;
        }

        /* Dummy tail queue entry signals wraparound to offset 0 (Linux afk.c:3192). */
        if (size > rx->bufsz - rptr - DCP_V27_AFK_QE_SIZE) {
            rptr = 0U;
            if (io->dma_inval)
                io->dma_inval(io->ctx, rx->buf, DCP_V27_AFK_QE_SIZE);
            magic = v27_get_le32(rx->buf);
            size = v27_get_le32(rx->buf + 4U);
            if (magic != DCP_V27_AFK_QE_MAGIC || size > rx->bufsz - DCP_V27_AFK_QE_SIZE) {
                v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 10U, size & 0xffffffU);
                return -EPROTO;
            }
        }

        if (size > v27_st.sys_rx_scratch_cap) {
            v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 10U, size & 0xffffffU);
            return -EPROTO;
        }

        u32 channel = v27_get_le32(rx->buf + rptr + 8U);
        u32 qtype = v27_get_le32(rx->buf + rptr + 12U);
        if (size > 0U) {
            if (io->dma_inval)
                io->dma_inval(io->ctx, rx->buf + rptr + DCP_V27_AFK_QE_SIZE, size);
            memcpy(v27_st.sys_rx_scratch, rx->buf + rptr + DCP_V27_AFK_QE_SIZE, size);
        }

        u32 next_rptr = ALIGN_UP(rptr + DCP_V27_AFK_QE_SIZE + size, rx->stride);
        if (next_rptr == rx->bufsz)
            next_rptr = 0U;
        v27_put_le32(rx->rptr, next_rptr);
        if (io->dma_clean)
            io->dma_clean(io->ctx, rx->rptr, rx->stride);

        v27_st.sys_rx_count++;
        int ret = v27_sys_rx_handle(channel, qtype, v27_st.sys_rx_scratch, size);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static int v27_sys_handle_getbuf(u64 msg)
{
    const struct hv_csm_dcp_v27_io *io = v27_st.io;
    u32 size = (u32)(((msg >> 16) & 0xffffULL) << DCP_V27_AFK_BLOCK_SHIFT);
    u16 tag = (u16)(msg & 0xffffULL);

    if (v27_st.sys_buf || !size || size > DCP_V27_SYS_MAX_BUF_SZ) {
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 4U,
                        (v27_st.sys_buf ? 0x800000U : 0U) | (size & 0x7fffffU));
        return -EINVAL;
    }

    size_t alloc_size = (size_t)ALIGN_UP((u64)size, (u64)SZ_16K);
    void *cpu = NULL;
    u64 phys = 0, iova = 0;
    int ret = io->dcp_dma_alloc(io->ctx, alloc_size, &cpu, &phys, &iova);
    if (ret < 0 || !cpu || !iova || (iova & ~DCP_V27_RBEP_DVA_MASK) != 0ULL) {
        int err = (ret < 0) ? ret : -ENOMEM;
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 4U, 0x400000U | ((u32)(-err) & 0xfffU));
        return err;
    }

    memset(cpu, 0, alloc_size);
    if (io->dma_clean)
        io->dma_clean(io->ctx, cpu, alloc_size);

    v27_st.sys_buf = (u8 *)cpu;
    v27_st.sys_buf_phys = phys;
    v27_st.sys_buf_iova = iova;
    v27_st.sys_buf_size = size;
    v27_st.sys_buf_tag = tag;

    u64 reply = ((u64)DCP_V27_RBEP_GETBUF_ACK << 48) | (iova & DCP_V27_RBEP_DVA_MASK);
    ret = io->rtkit_send(io->ctx, DCP_V27_EP_SYSTEM, reply);
    if (ret < 0)
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 4U, 0x200000U | ((u32)(-ret) & 0xfffU));
    return ret;
}

static int v27_sys_handle_init_ring(u64 msg, bool is_rx)
{
    const struct hv_csm_dcp_v27_io *io = v27_st.io;
    struct dcp_v27_afk_ring *ring = is_rx ? &v27_st.sys_rx : &v27_st.sys_tx;
    u32 base = (u32)(((msg >> 32) & 0xffffULL) << DCP_V27_AFK_BLOCK_SHIFT);
    u32 size = (u32)(((msg >> 16) & 0xffffULL) << DCP_V27_AFK_BLOCK_SHIFT);
    u16 tag = (u16)(msg & 0xffffULL);

    if (!v27_st.sys_buf || tag != v27_st.sys_buf_tag || ring->ready ||
        base >= v27_st.sys_buf_size || size < 4U || size > v27_st.sys_buf_size - base) {
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 5U,
                        (is_rx ? 0x800000U : 0U) | (size & 0x7fffffU));
        return -EINVAL;
    }

    u8 *hdr = v27_st.sys_buf + base;
    if (io->dma_inval)
        io->dma_inval(io->ctx, hdr, size);
    u32 bufsz = v27_get_le32(hdr);
    if (bufsz >= size) {
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 5U,
                        (is_rx ? 0x800000U : 0U) | 0x400000U | (bufsz & 0x3fffffU));
        return -EINVAL;
    }

    u32 header = size - bufsz;
    u32 stride = header / 3U;
    if ((header % 3U) != 0U || stride < DCP_V27_AFK_BLOCK_SIZE ||
        (stride % DCP_V27_AFK_BLOCK_SIZE) != 0U || !v27_is_pow2(stride) || bufsz < stride ||
        (bufsz % stride) != 0U) {
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 5U,
                        (is_rx ? 0x800000U : 0U) | 0x200000U | (stride & 0x1fffffU));
        return -EINVAL;
    }

    if (is_rx && bufsz > v27_st.sys_rx_scratch_cap) {
        u8 *scratch = calloc(1, bufsz);
        if (!scratch) {
            v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 5U, 0x100000U | ENOMEM);
            return -ENOMEM;
        }
        free(v27_st.sys_rx_scratch);
        v27_st.sys_rx_scratch = scratch;
        v27_st.sys_rx_scratch_cap = bufsz;
    }

    ring->rptr = hdr + stride;
    ring->wptr = hdr + 2U * stride;
    u32 init_rptr = v27_get_le32(ring->rptr);
    u32 init_wptr = v27_get_le32(ring->wptr);
    if (init_rptr >= bufsz || init_wptr >= bufsz || (init_rptr % stride) != 0U ||
        (init_wptr % stride) != 0U) {
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 5U,
                        (is_rx ? 0x800000U : 0U) | 0x040000U | (init_wptr & 0xffffU));
        return -EINVAL;
    }
    ring->buf = hdr + 3U * stride;
    ring->bufsz = bufsz;
    ring->stride = stride;
    ring->ready = true;

    if (v27_st.sys_tx.ready && v27_st.sys_rx.ready) {
        int ret = io->rtkit_send(io->ctx, DCP_V27_EP_SYSTEM, (u64)DCP_V27_RBEP_START << 48);
        if (ret < 0)
            v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 5U, 0x080000U | ((u32)(-ret) & 0xfffU));
        return ret;
    }

    return 0;
}

static int v27_sys_handle_msg(u64 msg)
{
    u16 type = (u16)(msg >> 48);
    v27_st.sys_last_rbep_type = type;

    switch (type) {
        case DCP_V27_RBEP_INIT_ACK:
        case DCP_V27_RBEP_SPACE_AVAILABLE:
        case DCP_V27_RBEP_SHUTDOWN_ACK:
            return 0;
        case DCP_V27_RBEP_GETBUF:
            return v27_sys_handle_getbuf(msg);
        case DCP_V27_RBEP_INIT_TX:
            return v27_sys_handle_init_ring(msg, false);
        case DCP_V27_RBEP_INIT_RX:
            return v27_sys_handle_init_ring(msg, true);
        case DCP_V27_RBEP_START_ACK:
            v27_st.sys_started = true;
            return v27_st.sys_rx.ready ? v27_sys_rx_drain() : 0;
        case DCP_V27_RBEP_RECV:
            return v27_sys_rx_drain();
        case DCP_V27_RBEP_WAIT_FOR_SPACE: {
            int ret = v27_sys_rx_drain();
            if (ret < 0)
                return ret;
            return v27_st.io->rtkit_send(v27_st.io->ctx, DCP_V27_EP_SYSTEM,
                                         (u64)DCP_V27_RBEP_SPACE_AVAILABLE << 48);
        }
        default:
            return 0;
    }
}

static int v27_sys_start(void)
{
    const struct hv_csm_dcp_v27_io *io = v27_st.io;

    int ret = io->rtkit_start_ep(io->ctx, DCP_V27_EP_SYSTEM);
    if (ret < 0) {
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 1U, (u32)(-ret) & 0xffffffU);
        return ret;
    }

    ret = io->rtkit_send(io->ctx, DCP_V27_EP_SYSTEM, (u64)DCP_V27_RBEP_INIT << 48);
    if (ret < 0) {
        v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 2U, (u32)(-ret) & 0xffffffU);
        return ret;
    }

    u64 t0 = io->now_us(io->ctx);
    while (!v27_st.sys_started) {
        u8 ep = 0U;
        u64 msg = 0ULL;
        int r = io->rtkit_recv(io->ctx, &ep, &msg);
        if (r < 0) {
            v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 3U, (u32)(-r) & 0xffffffU);
            return r;
        }
        if (r == 1) {
            if (ep == DCP_V27_EP_SYSTEM) {
                ret = v27_sys_handle_msg(msg);
                if (ret < 0)
                    return ret;
            } else {
                v27_st.non37_rx_count++;
            }
            continue;
        }
        if (io->poll_pmp)
            io->poll_pmp(io->ctx);
        if (io->pet_wdt)
            io->pet_wdt(io->ctx);
        if (io->now_us(io->ctx) - t0 >= DCP_V27_INIT_TIMEOUT_US) {
            u32 detail = (v27_st.sys_buf ? 0x10000U : 0U) | (v27_st.sys_tx.ready ? 0x20000U : 0U) |
                         (v27_st.sys_rx.ready ? 0x40000U : 0U) |
                         (((u32)v27_st.sys_last_rbep_type & 0xffU) << 8) | (ETIMEDOUT & 0xffU);
            v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 6U, detail);
            return -ETIMEDOUT;
        }
        io->udelay(io->ctx, 100U);
    }

    /*
     * Briefly pump EP 0x20 so initial "system" / "powerlog-service" announcements arriving right
     * behind RBEP_START_ACK are opened before EP 0x37 starts; any later announcements continue
     * to be serviced transparently inside all IOMFB RX loops.
     */
    u64 settle_t0 = io->now_us(io->ctx);
    while (!(v27_st.sys_system_opened && v27_st.sys_powerlog_opened) &&
           io->now_us(io->ctx) - settle_t0 < DCP_V27_SYS_SETTLE_US) {
        u8 ep = 0U;
        u64 msg = 0ULL;
        int r = io->rtkit_recv(io->ctx, &ep, &msg);
        if (r < 0) {
            v27_record_diag(V27_DIAG_STAGE_EP20_SYSTEM, 3U, (u32)(-r) & 0xffffffU);
            return r;
        }
        if (r == 1) {
            if (ep == DCP_V27_EP_SYSTEM) {
                ret = v27_sys_handle_msg(msg);
                if (ret < 0)
                    return ret;
            } else {
                v27_st.non37_rx_count++;
            }
            continue;
        }
        if (io->poll_pmp)
            io->poll_pmp(io->ctx);
        io->udelay(io->ctx, 100U);
    }

    return 0;
}

/* ---- hv_csm_display_ops implementation ---- */

static bool v27_probe(void)
{
    const struct hv_csm_dcp_v27_io *io = v27_get_io();
    if (!io || !io->probe_hw || !io->start_pmp || !io->start_rtkit || !io->rtkit_start_ep ||
        !io->rtkit_send || !io->rtkit_recv || !io->dcp_dma_alloc || !io->piodma_map_verify ||
        !io->now_us || !io->udelay)
        return false;

    struct hv_csm_dcp_v27_probe_info info;
    memset(&info, 0, sizeof(info));
    if (io->probe_hw(io->ctx, &info) < 0)
        return false;

    const struct hv_csm_dcp_v27_soc *soc = hv_csm_dcp_v27_soc_lookup(info.chip_id);
    if (!soc)
        return false;
    if (!info.dcp_running || !info.internal_promotion_panel)
        return false;
    if (strcmp(info.dcp_uuid, soc->dcp_uuid) != 0)
        return false;
    if (!info.fb_phys || !info.fb_iova || (info.fb_iova & 63ULL) != 0ULL)
        return false;
    if (info.fb_depth != 30U && info.fb_depth != 32U)
        return false;
    if (!hv_csm_dcp_v27_encode_surface(v27_st.surface, info.fb_stride, info.fb_width,
                                       info.fb_height, info.fb_depth))
        return false;

    /* Populate default disp-0..disp-N and bw-scratch from SoC table if probe left them empty. */
    if (!info.nr_disp_regs) {
        info.nr_disp_regs = soc->nr_disp_regs;
        memcpy(info.disp_regs, soc->disp_regs, sizeof(info.disp_regs));
        info.bw_scratch_index = soc->bw_scratch_index;
        info.bw_scratch_offset = soc->bw_scratch_offset;
    }
    if (info.nr_disp_regs > DCP_V27_MAX_DISP_REGS || info.bw_scratch_index >= info.nr_disp_regs)
        return false;
    u64 bw_win = info.disp_regs[info.bw_scratch_index].size;
    if (!info.disp_regs[info.bw_scratch_index].addr || bw_win < 8ULL ||
        (info.bw_scratch_offset & 7U) != 0U || (u64)info.bw_scratch_offset > bw_win - 8ULL)
        return false;

    if (!info.disp_clock_hz)
        info.disp_clock_hz = soc->default_clock_rate;

    v27_st.io = io;
    v27_st.soc = soc;
    v27_st.probe_info = info;
    hv_csm_display_soc_slots(info.chip_id, &v27_st.primary_slot, &v27_st.cursor_slot,
                             &v27_st.xrgb_is_alpha);
    v27_st.probed = true;
    v27_publish_vsync_state();
    return true;
}

static int v27_init(struct hv_csm_display_mode *mode_out)
{
    if (v27_st.failed)
        return v27_st.latched_err;
    if (!v27_st.probed && !v27_probe())
        return -ENODEV;
    if (v27_st.active) {
        if (mode_out) {
            mode_out->width = v27_st.probe_info.fb_width;
            mode_out->height = v27_st.probe_info.fb_height;
            mode_out->refresh_hz = v27_st.refresh_hz;
        }
        return 0;
    }

    const struct hv_csm_dcp_v27_io *io = v27_st.io;

    /* Allocate scratch buffers once at init (zero mallocs during PRESENT). */
    if (!v27_st.raw_pool)
        v27_st.raw_pool = calloc(1, DCP_V27_RAW_POOL_SIZE);
    if (!v27_st.chunk_buf)
        v27_st.chunk_buf = calloc(1, DCP_V27_MAX_RAW_SIZE);
    if (!v27_st.cb_out_scratch)
        v27_st.cb_out_scratch = calloc(1, DCP_V27_CB_SCRATCH_SIZE);
    if (!v27_st.raw_pool || !v27_st.chunk_buf || !v27_st.cb_out_scratch) {
        v27_record_diag(V27_DIAG_STAGE_SCRATCH, 0U, ENOMEM);
        v27_fail(-ENOMEM);
        return v27_st.latched_err;
    }

    /* 1. Start PMP (with T6031/T6034/T6030 14.7 & 27.2 dual-UUID acceptance). */
    int ret = io->start_pmp(io->ctx);
    if (ret < 0) {
        u64 pmp_diag = hv_csm_pmp_last_diag();
        if (pmp_diag)
            v27_st.latched_diag = pmp_diag;
        else
            v27_record_diag(V27_DIAG_STAGE_PMP, 0U, (u32)(-ret));
        v27_fail(ret);
        return v27_st.latched_err;
    }

    /* 2. Open dart-dcp SID 5 + dart-disp0 SID 4 and wake DCP RTKit with __OS_LOG carveout. */
    v27_st.hw_diag = 0;
    ret = io->start_rtkit(io->ctx, v27_st.probe_info.oslog_phys, v27_st.probe_info.oslog_size);
    if (ret < 0) {
        if (v27_st.hw_diag)
            v27_st.latched_diag = v27_st.hw_diag;
        else
            v27_record_diag(V27_DIAG_STAGE_RTKIT_BOOT, 0U, (u32)(-ret));
        v27_fail(ret);
        return v27_st.latched_err;
    }

    /* 3. Start SYSTEM_ENDPOINT (0x20, AFKv2) BEFORE REMOTE_ALLOC / IOMFB (Linux dcp.c:5459).
     * Without an opened "system" service on EP 0x20, V27.2 firmware idles the panel so no
     * vblank and no D594 swap completion ever arrives (Linux parser.c:2261, commit 1ef7a8e1).
     */
    if (io->rtkit_has_ep && io->rtkit_has_ep(io->ctx, DCP_V27_EP_SYSTEM)) {
        ret = v27_sys_start();
        if (ret < 0) {
            v27_fail(ret);
            return v27_st.latched_err;
        }
    }

    /* 4. Start REMOTE_ALLOC_ENDPOINT (0x2d) ONLY if advertised, before IOMFB EP 0x37. */
    if (io->rtkit_has_ep && io->rtkit_has_ep(io->ctx, DCP_V27_EP_REMOTE_ALLOC)) {
        ret = io->rtkit_start_ep(io->ctx, DCP_V27_EP_REMOTE_ALLOC);
        if (ret < 0) {
            v27_record_diag(V27_DIAG_STAGE_EP2D, 0U, (u32)(-ret));
            v27_fail(ret);
            return v27_st.latched_err;
        }
    }

    /* 5. Start classic DCPEP IOMFB endpoint (0x37). */
    ret = io->rtkit_start_ep(io->ctx, DCP_V27_EP_IOMFB);
    if (ret < 0) {
        v27_record_diag(V27_DIAG_STAGE_EP37, 0U, (u32)(-ret));
        v27_fail(ret);
        return v27_st.latched_err;
    }

    /* 5. Allocate permanently retained 1 MiB 16 KiB-aligned DCPEP shmem in dart-dcp SID 5. */
    void *shmem_cpu = NULL;
    ret = io->dcp_dma_alloc(io->ctx, DCP_V27_SHMEM_SIZE, &shmem_cpu, &v27_st.shmem_phys,
                            &v27_st.shmem_iova);
    if (ret < 0 || !shmem_cpu || !v27_st.shmem_iova || (v27_st.shmem_iova & (SZ_16K - 1U))) {
        int err = (ret < 0) ? ret : -ENOMEM;
        v27_record_diag(V27_DIAG_STAGE_SHMEM_ALLOC, 0U, (u32)(-err));
        v27_fail(err);
        return v27_st.latched_err;
    }
    v27_st.shmem = (u8 *)shmem_cpu;
    memset(v27_st.shmem, 0, DCP_V27_SHMEM_SIZE);
    if (io->dma_clean)
        io->dma_clean(io->ctx, v27_st.shmem, DCP_V27_SHMEM_SIZE);

    /* 6. Classic DCPEP SetShmem -> wait for InitComplete (TYPE == 1). */
    ret = io->rtkit_send(io->ctx, DCP_V27_EP_IOMFB, v27_msg_set_shmem(v27_st.shmem_iova));
    if (ret < 0) {
        v27_record_diag(V27_DIAG_STAGE_SET_SHMEM, 0U, (u32)(-ret));
        v27_fail(ret);
        return v27_st.latched_err;
    }
    ret = v27_dcpep_wait_init_complete();
    if (ret < 0) {
        v27_fail(ret);
        return v27_st.latched_err;
    }

    /* 7. V27.2 boot chain: A451 (start_signal) -> A477 (color_remap=6) -> client-open -> A462.
     * A451 writes a 1-byte boolean in byte 0 (leaving upper 0xff prefill bytes untouched).
     */
    u8 start_res[4] = {0};
    ret = v27_dcpep_call(DCP_V27_TAG('A', 451), NULL, 0U, start_res, sizeof(start_res));
    if (ret < 0)
        return v27_st.latched_err;
    if (start_res[0] != 1U) {
        v27_record_diag(V27_DIAG_STAGE_A451_REPLY, start_res[0],
                        v27_get_le32(start_res) & 0xffffffU);
        v27_fail(-EIO);
        return v27_st.latched_err;
    }

    u8 remap_in[8] = {0};
    u8 remap_out[8] = {0};
    v27_put_le32(remap_in, 6U);
    ret = v27_dcpep_call(DCP_V27_TAG('A', 477), remap_in, sizeof(remap_in), remap_out,
                         sizeof(remap_out));
    if (ret < 0)
        return v27_st.latched_err;

    ret = v27_run_client_open_seq();
    if (ret < 0)
        return v27_st.latched_err;

    /* 8. V27.2 initial pipe power-on (Linux iomfb_poweron_v27 -> dcp_set_power_state):
     * A534({ unklong = 1 }) MUST go on DCP_V27_CTX_OOBCMD (oob = true) and return le64 == 1.
     * Without A534(1), DCP accepts A456/A458 with status=0 but never scans out or sends D594.
     */
    u8 a534_in[DCP_V27_A534_IN_SIZE] = {0};
    u8 a534_out[DCP_V27_A534_OUT_SIZE] = {0};
    v27_put_le64(a534_in, 1ULL);
    ret = v27_dcpep_call_ex(DCP_V27_TAG('A', 534), true, DCP_V27_POWER_TIMEOUT_US, a534_in,
                            sizeof(a534_in), a534_out, sizeof(a534_out));
    if (ret < 0)
        return v27_st.latched_err;
    u64 a534_reply = v27_get_le64(a534_out);
    if (a534_reply != 1ULL) {
        v27_record_diag(V27_DIAG_STAGE_A534_POWER, (u16)((a534_reply >> 32) & 0xffffULL),
                        (u32)(a534_reply & 0xffffffULL));
        v27_fail(-EIO);
        return v27_st.latched_err;
    }
    v27_st.a534_called = true;

    ret = v27_drain_all_callbacks();
    if (ret < 0) {
        v27_record_diag(V27_DIAG_STAGE_DRAIN, v27_st.last_cb_num, (u32)(-ret));
        return v27_st.latched_err;
    }

    /* 9. Validate TimingElements confirms a ~120 Hz ProMotion mode, then run modeset for
     * multi-timing panels (Linux iomfb_modeset_v27: A500(15, {0,0,0}, 3) + A463(color, timing)).
     * Fail closed if TimingElements is missing, non-120 Hz, or A463 returns a non-zero status.
     */
    struct v27_selected_mode sel;
    v27_select_timing_mode(v27_st.probe_info.fb_width, v27_st.probe_info.fb_height, &sel);
    if (!sel.valid) {
        v27_record_diag(V27_DIAG_STAGE_TIMING_MODE, 1U, sel.nr_timings & 0xffffffU);
        v27_fail(-ENODEV);
        return v27_st.latched_err;
    }
    u32 refresh_hz = (u32)(((u64)sel.precise_sync_rate + 0x8000ULL) >> 16);
    if (refresh_hz < 119U || refresh_hz > 121U) {
        v27_record_diag(V27_DIAG_STAGE_TIMING_MODE, 2U,
                        ((sel.nr_timings & 0xffU) << 16) | (refresh_hz & 0xffffU));
        v27_fail(-EOPNOTSUPP);
        return v27_st.latched_err;
    }
    if (sel.nr_timings > 1U) {
        if (sel.is_vrr) {
            u8 a500_in[DCP_V27_A500_IN_SIZE] = {0};
            u8 a500_out[4] = {0};
            v27_put_le32(a500_in + 0x00U, DCP_V27_A500_PARAM_VRR);
            v27_put_le32(a500_in + 0x24U, 3U);
            ret = v27_dcpep_call_ex(DCP_V27_TAG('A', 500), false, DCP_V27_CALL_TIMEOUT_US, a500_in,
                                    sizeof(a500_in), a500_out, sizeof(a500_out));
            if (ret < 0)
                return v27_st.latched_err;
            u32 vrr_status = v27_get_le32(a500_out);
            if (vrr_status != 0U) {
                v27_record_diag(V27_DIAG_STAGE_A500_PARAM, (u16)((vrr_status >> 16) & 0xffffU),
                                vrr_status & 0xffffffU);
                v27_fail(-EOPNOTSUPP);
                return v27_st.latched_err;
            }
        }

        u8 a463_in[DCP_V27_A463_IN_SIZE] = {0};
        u8 a463_out[4] = {0};
        v27_put_le32(a463_in + 0U, sel.color_mode_id);
        v27_put_le32(a463_in + 4U, sel.timing_mode_id);
        ret = v27_dcpep_call_ex(DCP_V27_TAG('A', 463), false, DCP_V27_MODESET_TIMEOUT_US, a463_in,
                                sizeof(a463_in), a463_out, sizeof(a463_out));
        if (ret < 0)
            return v27_st.latched_err;
        v27_st.a463_called = true;
        v27_st.a463_status = v27_get_le32(a463_out);
        if (v27_st.a463_status != 0U) {
            v27_record_diag(V27_DIAG_STAGE_A463_MODESET,
                            (u16)((v27_st.a463_status >> 16) & 0xffffU),
                            v27_st.a463_status & 0xffffffU);
            v27_fail(-EIO);
            return v27_st.latched_err;
        }

        ret = v27_drain_all_callbacks();
        if (ret < 0) {
            v27_record_diag(V27_DIAG_STAGE_DRAIN, v27_st.last_cb_num, (u32)(-ret));
            return v27_st.latched_err;
        }
    }

    /* 10. V27.2 initial identity CTM (A473) + identity brightness correction (A478). */
    ret = v27_apply_init_color_matrix();
    if (ret < 0)
        return v27_st.latched_err;
    ret = v27_drain_all_callbacks();
    if (ret < 0) {
        v27_record_diag(V27_DIAG_STAGE_DRAIN, v27_st.last_cb_num, (u32)(-ret));
        return v27_st.latched_err;
    }

    v27_st.refresh_hz = refresh_hz;
    v27_st.active = true;
    v27_st.surfaces_cleared = false;
    v27_st.prev_submit_24mhz = 0ULL;
    v27_st.swap_state = HV_CSM_DCP_SWAP_IDLE;
    v27_st.swap_inflight = false;
    v27_st.pending_commit = false;
    v27_st.hw_cursor_visible = false;
    v27_st.submitted_cursor_visible = false;
    v27_st.guest_arena_active = false;
    v27_st.submitted_guest_arena = false;
    v27_st.link_dead = false;
    v27_st.restoring_gop = false;
    v27_st.gop_primary = (struct hv_csm_display_plane_cfg){
        .visible = true,
        .is_premultiplied = true,
        .format =
            (v27_st.probe_info.fb_depth == 30U) ? HV_CSM_DISP_FMT_L10R : HV_CSM_DISP_FMT_BGRA8888,
        .colorspace = HV_CSM_DISP_CS_BT709,
        .phys = v27_st.probe_info.fb_phys,
        .iova = v27_st.probe_info.fb_iova,
        .surf_w = v27_st.probe_info.fb_width,
        .surf_h = v27_st.probe_info.fb_height,
        .pitch = v27_st.probe_info.fb_stride,
        .src = {0U, 0U, v27_st.probe_info.fb_width, v27_st.probe_info.fb_height},
        .dst = {0U, 0U, v27_st.probe_info.fb_width, v27_st.probe_info.fb_height},
    };
    v27_st.cur_primary = v27_st.gop_primary;
    memset(&v27_st.cur_cursor, 0, sizeof(v27_st.cur_cursor));
    v27_publish_vsync_state();
    if (mode_out) {
        mode_out->width = v27_st.probe_info.fb_width;
        mode_out->height = v27_st.probe_info.fb_height;
        mode_out->refresh_hz = v27_st.refresh_hz;
    }
    return 0;
}

/* ---- 4-state non-blocking async swap state machine (0 udelay on fast path) ---- */

static int v27_async_send_a456(void)
{
    const u32 in_len = 16U;
    const u32 out_len = 8U;
    const u32 data_len = 12U + in_len + out_len;
    const u32 stride = (u32)ALIGN_UP((u64)data_len, (u64)DCP_V27_PACKET_ALIGNMENT);
    u32 off = v27_st.tx_cursor[0];

    if (stride > DCP_V27_CHANNEL_SIZE - off) {
        v27_fail_recoverable(-ENOSPC);
        return v27_st.latched_err;
    }

    u8 *pkt = v27_st.shmem + DCP_V27_CH_CMD_BASE + off;
    v27_put_le32(pkt + 0U, DCP_V27_TAG('A', 456));
    v27_put_le32(pkt + 4U, in_len);
    v27_put_le32(pkt + 8U, out_len);
    memset(pkt + 12U, 0, in_len);
    memset(pkt + 12U + in_len, 0xff, out_len);
    if (v27_st.io->dma_clean)
        v27_st.io->dma_clean(v27_st.io->ctx, pkt, data_len);

    v27_st.swap_tx_off = off;
    v27_st.swap_tx_in_len = in_len;
    v27_st.swap_tx_out_len = out_len;
    v27_st.tx_cursor[0] = off + stride;
    v27_st.last_call_tag = DCP_V27_TAG('A', 456);

    int ret = v27_st.io->rtkit_send(v27_st.io->ctx, DCP_V27_EP_IOMFB,
                                    v27_msg_word(DCP_V27_CTX_CMD, false, (u16)off, data_len));
    if (ret < 0) {
        v27_st.tx_cursor[0] = off;
        v27_record_diag(V27_DIAG_STAGE_DCPEP_CALL,
                        (u16)(((u16)DCP_V27_CTX_CMD << 12) | (456U & 0xfffU)),
                        ((u32)(v27_st.last_cb_num & 0xfffU) << 12) | ((u32)(-ret) & 0xfffU));
        v27_fail(ret);
        return v27_st.latched_err;
    }

    v27_st.swap_state = HV_CSM_DCP_SWAP_A456_SENT;
    v27_st.swap_rpc_sent_us = v27_st.io->now_us(v27_st.io->ctx);
    v27_publish_vsync_state();
    return 0;
}

static __attribute__((noinline)) int v27_async_send_a458(u32 swap_id)
{
    const struct hv_csm_display_plane_cfg *pri = &v27_st.cur_primary;
    const struct hv_csm_display_plane_cfg *cur = &v27_st.cur_cursor;

    if (!hv_csm_dcp_v27_encode_surface_ex(v27_st.surface, pri->pitch, pri->surf_w, pri->surf_h,
                                          v27_fmt_to_fourcc(pri->format), pri->colorspace,
                                          pri->is_premultiplied)) {
        v27_fail_recoverable(-EINVAL);
        return v27_st.latched_err;
    }

    bool include_cursor = cur->visible || v27_st.hw_cursor_visible;
    if (cur->visible) {
        if (!hv_csm_dcp_v27_encode_surface_ex(v27_st.cur_surface, cur->pitch, cur->surf_w,
                                              cur->surf_h, DCP_V27_FORMAT_BGRA, cur->colorspace,
                                              cur->is_premultiplied)) {
            v27_fail_recoverable(-EINVAL);
            return v27_st.latched_err;
        }
    }

    u64 ts_24mhz = v27_now_24mhz();
    hv_csm_dcp_v27_encode_swap_ex(v27_st.swap_buf, swap_id, v27_st.primary_slot, v27_st.cursor_slot,
                                  pri, v27_st.surface, cur,
                                  cur->visible ? v27_st.cur_surface : NULL, include_cursor,
                                  ts_24mhz, v27_st.prev_submit_24mhz, !v27_st.surfaces_cleared);

    const u32 in_len = DCP_V27_SWAP_SIZE;
    const u32 out_len = 12U;
    const u32 data_len = 12U + in_len + out_len;
    const u32 stride = (u32)ALIGN_UP((u64)data_len, (u64)DCP_V27_PACKET_ALIGNMENT);
    u32 off = v27_st.tx_cursor[0];

    if (stride > DCP_V27_CHANNEL_SIZE - off) {
        v27_fail_recoverable(-ENOSPC);
        return v27_st.latched_err;
    }

    u8 *pkt = v27_st.shmem + DCP_V27_CH_CMD_BASE + off;
    v27_put_le32(pkt + 0U, DCP_V27_TAG('A', 458));
    v27_put_le32(pkt + 4U, in_len);
    v27_put_le32(pkt + 8U, out_len);
    memcpy(pkt + 12U, v27_st.swap_buf, in_len);
    memset(pkt + 12U + in_len, 0xff, out_len);
    if (v27_st.io->dma_clean)
        v27_st.io->dma_clean(v27_st.io->ctx, pkt, data_len);

    v27_st.swap_tx_off = off;
    v27_st.swap_tx_in_len = in_len;
    v27_st.swap_tx_out_len = out_len;
    v27_st.tx_cursor[0] = off + stride;
    v27_st.last_call_tag = DCP_V27_TAG('A', 458);
    v27_st.pending_swap_id = swap_id;
    v27_st.inflight_swap_id = swap_id;
    v27_st.early_d594_id = 0U;
    v27_st.pending_submit_24mhz = ts_24mhz;
    v27_st.submitted_cursor_visible = cur->visible;
    v27_st.submitted_guest_arena = (pri->iova != v27_st.gop_primary.iova || cur->visible);

    int ret = v27_st.io->rtkit_send(v27_st.io->ctx, DCP_V27_EP_IOMFB,
                                    v27_msg_word(DCP_V27_CTX_CMD, false, (u16)off, data_len));
    if (ret < 0) {
        v27_st.tx_cursor[0] = off;
        v27_record_diag(V27_DIAG_STAGE_DCPEP_CALL,
                        (u16)(((u16)DCP_V27_CTX_CMD << 12) | (458U & 0xfffU)),
                        ((u32)(v27_st.last_cb_num & 0xfffU) << 12) | ((u32)(-ret) & 0xfffU));
        v27_fail(ret);
        return v27_st.latched_err;
    }

    v27_st.swap_state = HV_CSM_DCP_SWAP_A458_SENT;
    v27_st.swap_rpc_sent_us = v27_st.io->now_us(v27_st.io->ctx);
    v27_st.swap_submit_us = v27_st.swap_rpc_sent_us;
    v27_publish_vsync_state();
    return 0;
}

/* Non-blocking async progression (0 udelay): drains callbacks, advances A456->A458->INFLIGHT,
 * harvests D594 -> IDLE, and auto-kicks 1-deep pending_commit immediately on completion.
 */
static int v27_step_async(void)
{
    if (v27_st.failed)
        return v27_st.latched_err;
    if (!v27_st.active)
        return 0;
    if (v27_st.io->poll_pmp)
        v27_st.io->poll_pmp(v27_st.io->ctx);

    for (u32 iter = 0U; iter < DCP_V27_DRAIN_MAX_ITERS; iter++) {
        u8 ep = 0U;
        u64 msg = 0ULL;
        int r = v27_st.io->rtkit_recv(v27_st.io->ctx, &ep, &msg);
        if (r < 0) {
            v27_record_diag(
                V27_DIAG_STAGE_PRESENT_DRAIN,
                (u16)(((u16)(v27_st.last_cb_ctx & 0xfU) << 12) | (v27_st.last_cb_num & 0xfffU)),
                ((u32)(v27_st.cb_count & 0xfffU) << 12) | ((u32)(-r) & 0xfffU));
            v27_fail(r);
            return v27_st.latched_err;
        }
        if (r == 0)
            return 0;

        if (ep == DCP_V27_EP_SYSTEM) {
            int sret = v27_sys_handle_msg(msg);
            if (sret < 0) {
                v27_fail(sret);
                return v27_st.latched_err;
            }
            continue;
        }
        if (ep != DCP_V27_EP_IOMFB) {
            v27_st.non37_rx_count++;
            continue;
        }
        if ((msg & DCP_V27_MSG_TYPE_MASK) != DCP_V27_MSG_TYPE_MSG) {
            v27_record_diag(
                V27_DIAG_STAGE_PRESENT_DRAIN,
                (u16)(((u16)(v27_st.last_cb_ctx & 0xfU) << 12) | (v27_st.last_cb_num & 0xfffU)),
                ((u32)(v27_st.cb_count & 0xfffU) << 12) | (EPROTO & 0xfffU));
            v27_fail(-EPROTO);
            return v27_st.latched_err;
        }

        u8 rx_ctx = (u8)((msg >> DCP_V27_MSG_CTX_SHIFT) & DCP_V27_MSG_CTX_MASK);
        bool is_ack = (msg & DCP_V27_MSG_ACK_BIT) != 0ULL;

        if (is_ack) {
            if (rx_ctx != DCP_V27_CTX_CMD || (v27_st.swap_state != HV_CSM_DCP_SWAP_A456_SENT &&
                                              v27_st.swap_state != HV_CSM_DCP_SWAP_A458_SENT)) {
                v27_record_diag(
                    V27_DIAG_STAGE_PRESENT_DRAIN,
                    (u16)(((u16)(v27_st.last_cb_ctx & 0xfU) << 12) | (v27_st.last_cb_num & 0xfffU)),
                    ((u32)(v27_st.cb_count & 0xfffU) << 12) | (EPROTO & 0xfffU));
                v27_fail(-EPROTO);
                return v27_st.latched_err;
            }

            u8 *rep = v27_st.shmem + DCP_V27_CH_CMD_BASE + v27_st.swap_tx_off + 12U +
                      v27_st.swap_tx_in_len;
            u8 rep_copy[16] = {0};
            if (v27_st.io->dma_inval)
                v27_st.io->dma_inval(v27_st.io->ctx, rep, v27_st.swap_tx_out_len);
            memcpy(rep_copy, rep, v27_st.swap_tx_out_len);
            v27_st.tx_cursor[0] = v27_st.swap_tx_off;

            if (v27_st.swap_state == HV_CSM_DCP_SWAP_A456_SENT) {
                u32 swap_id = v27_get_le32(rep_copy + 0U);
                u32 start_status = v27_get_le32(rep_copy + 4U);
                if (start_status != 0U || swap_id == 0U) {
                    v27_record_diag(V27_DIAG_STAGE_PRESENT_A456, (u16)(swap_id & 0xffffU),
                                    start_status & 0xffffffU);
                    v27_fail_recoverable(-EIO);
                    return v27_st.latched_err;
                }
                int sret = v27_async_send_a458(swap_id);
                if (sret < 0)
                    return sret;
                continue;
            }

            /* HV_CSM_DCP_SWAP_A458_SENT */
            u32 submit_status = v27_get_le32(rep_copy + 5U);
            v27_st.last_a458_out0 = rep_copy[0];
            if (rep_copy[0] > 1U || submit_status != 0U) {
                v27_record_diag(V27_DIAG_STAGE_PRESENT_A458,
                                (u16)(((u16)rep_copy[0] << 8) | (v27_st.pending_swap_id & 0xffU)),
                                submit_status & 0xffffffU);
                v27_fail_recoverable(-EIO);
                return v27_st.latched_err;
            }

            v27_st.surfaces_cleared = true;
            v27_st.prev_submit_24mhz = v27_st.pending_submit_24mhz;
            v27_st.hw_cursor_visible = v27_st.submitted_cursor_visible;
            v27_st.guest_arena_active = v27_st.submitted_guest_arena;

            if (v27_st.early_d594_id == v27_st.pending_swap_id) {
                v27_complete_inflight_swap(v27_st.pending_swap_id);
                if (v27_st.swap_state == HV_CSM_DCP_SWAP_IDLE && v27_st.pending_commit) {
                    v27_st.pending_commit = false;
                    int kret = v27_async_send_a456();
                    if (kret < 0)
                        return kret;
                }
            } else {
                v27_st.swap_state = HV_CSM_DCP_SWAP_INFLIGHT;
                v27_st.swap_inflight = true;
                v27_publish_vsync_state();
            }
            continue;
        }

        u16 off = (u16)((msg >> DCP_V27_MSG_OFF_SHIFT) & DCP_V27_MSG_OFF_MASK);
        u32 len = (u32)(msg >> DCP_V27_MSG_LEN_SHIFT);
        int ret = v27_handle_cb_msg(rx_ctx, off, len);
        if (ret < 0) {
            v27_record_diag(
                V27_DIAG_STAGE_PRESENT_DRAIN,
                (u16)(((u16)(v27_st.last_cb_ctx & 0xfU) << 12) | (v27_st.last_cb_num & 0xfffU)),
                ((u32)(v27_st.last_cb_in_sz & 0xfffU) << 12) | ((u32)(-ret) & 0xfffU));
            v27_fail(ret);
            return v27_st.latched_err;
        }

        /* Auto-kick 1-deep pending_commit immediately after D594 ACK completes a swap. */
        if (v27_st.swap_state == HV_CSM_DCP_SWAP_IDLE && v27_st.pending_commit) {
            v27_st.pending_commit = false;
            int kret = v27_async_send_a456();
            if (kret < 0)
                return kret;
        }
    }
    return 0;
}

static int v27_drain_and_check_watchdog(void)
{
    u32 rx_before = v27_st.cb_count + v27_st.sys_rx_count;
    int ret = v27_step_async();
    if (ret < 0)
        return ret;

    /*
     * BUG FIX #1: Gate the 20 ms completion grace spin STRICTLY on an already-elapsed
     * >= 500 ms watchdog idle gap (FM-17g). Normal 8.33 ms flips NEVER spin 20 ms!
     */
    if (v27_st.swap_state == HV_CSM_DCP_SWAP_INFLIGHT &&
        (v27_st.cb_count + v27_st.sys_rx_count) != rx_before) {
        u64 now = v27_st.io->now_us(v27_st.io->ctx);
        if (now >= v27_st.swap_submit_us &&
            now - v27_st.swap_submit_us >= DCP_V27_SWAP_WATCHDOG_US) {
            u64 grace_t0 = now;
            while (v27_st.swap_state == HV_CSM_DCP_SWAP_INFLIGHT &&
                   v27_st.io->now_us(v27_st.io->ctx) - grace_t0 < DCP_V27_WATCHDOG_GRACE_US) {
                ret = v27_step_async();
                if (ret < 0)
                    return ret;
                if (v27_st.swap_state != HV_CSM_DCP_SWAP_INFLIGHT)
                    break;
                if (v27_st.io->pet_wdt)
                    v27_st.io->pet_wdt(v27_st.io->ctx);
                v27_st.io->udelay(v27_st.io->ctx, 50U);
            }
        }
    }

    return v27_check_watchdog();
}

static int v27_wait_sync_idle(void)
{
    while (v27_st.swap_state != HV_CSM_DCP_SWAP_IDLE || v27_st.pending_commit) {
        int ret = v27_step_async();
        if (ret < 0)
            return ret;
        if (v27_st.swap_state == HV_CSM_DCP_SWAP_IDLE && !v27_st.pending_commit)
            return 0;
        ret = v27_check_watchdog();
        if (ret < 0)
            return ret;
        if (v27_st.io->pet_wdt)
            v27_st.io->pet_wdt(v27_st.io->ctx);
        v27_st.io->udelay(v27_st.io->ctx, DCP_V27_SYNC_POLL_US);
    }
    return 0;
}

static int v27_present(u64 flags)
{
    if (v27_st.failed)
        return v27_st.latched_err;
    if (!v27_st.active)
        return -ENODEV;

    int ret = v27_drain_and_check_watchdog();
    if (ret < 0)
        return v27_st.latched_err;

    if (flags & HV_CSM_DISP_PRESENT_POLL_ONLY)
        return (v27_st.swap_state != HV_CSM_DCP_SWAP_IDLE || v27_st.pending_commit) ? 1 : 0;

    bool sync_wait = (flags & HV_CSM_DISP_PRESENT_SYNC_WAIT) != 0ULL;

    if (v27_st.swap_state != HV_CSM_DCP_SWAP_IDLE) {
        if (!sync_wait) {
            v27_st.coalesced_count++;
            return 1;
        }
        ret = v27_wait_sync_idle();
        if (ret < 0)
            return v27_st.latched_err;
    }

    ret = v27_async_send_a456();
    if (ret < 0)
        return v27_st.latched_err;

    /* Single non-blocking step (0 udelay!) so fast ACKs progress without spinning. */
    ret = v27_step_async();
    if (ret < 0)
        return v27_st.latched_err;

    if (sync_wait) {
        ret = v27_wait_sync_idle();
        if (ret < 0)
            return v27_st.latched_err;
    }

    return 0;
}

static int v27_map_arena(u32 arena_id, u32 flags, u64 phys_pa, u64 size_bytes, u64 *iova_out,
                         u64 *diag_out)
{
    if (v27_st.failed) {
        if (diag_out)
            *diag_out = v27_st.latched_diag;
        return v27_st.latched_err;
    }
    if (!v27_st.active)
        return -ENODEV;
    if (arena_id >= HV_CSM_DISP_MAX_ARENAS || flags != 0U)
        return -EINVAL;

    struct hv_csm_display_arena *slot = &v27_st.arenas[arena_id];
    if (slot->mapped) {
        if (slot->phys == phys_pa && slot->size == size_bytes) {
            if (iova_out)
                *iova_out = slot->iova;
            return 0;
        }
        return -EBUSY;
    }

    if (!v27_st.io || !v27_st.io->disp_map_arena)
        return -EOPNOTSUPP;

    u64 mapped_iova = 0ULL;
    int ret = v27_st.io->disp_map_arena(v27_st.io->ctx, arena_id, phys_pa, (size_t)size_bytes,
                                        &mapped_iova);
    if (ret < 0 || !mapped_iova || (mapped_iova & 63ULL) != 0ULL) {
        int err = (ret < 0) ? ret : -EIO;
        if (diag_out)
            *diag_out =
                hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V27, V27_DIAG_STAGE_MAP_ARENA,
                                         (u16)arena_id, (u32)(-err) & 0xffffffU);
        return err;
    }

    slot->mapped = true;
    slot->phys = phys_pa;
    slot->iova = mapped_iova;
    slot->size = size_bytes;
    if (iova_out)
        *iova_out = mapped_iova;
    return 0;
}

static int v27_commit(const struct hv_csm_display_commit_desc *desc, u64 *vblank_seq_out,
                      u64 *last_ts_out, u64 *diag_out)
{
    if (v27_st.failed) {
        if (vblank_seq_out)
            *vblank_seq_out = __atomic_load_n(&v27_st.vblank_seq, __ATOMIC_ACQUIRE);
        if (last_ts_out)
            *last_ts_out = __atomic_load_n(&v27_st.last_d594_24mhz, __ATOMIC_ACQUIRE);
        if (diag_out)
            *diag_out = v27_st.latched_diag;
        return v27_st.latched_err;
    }
    if (!v27_st.active)
        return -ENODEV;

    int ret = v27_drain_and_check_watchdog();
    if (ret < 0) {
        if (vblank_seq_out)
            *vblank_seq_out = __atomic_load_n(&v27_st.vblank_seq, __ATOMIC_ACQUIRE);
        if (diag_out)
            *diag_out = v27_st.latched_diag;
        return v27_st.latched_err;
    }

    struct hv_csm_display_plane_cfg next_pri;
    struct hv_csm_display_plane_cfg next_cur;
    struct hv_csm_display_clean_ops clean;
    int vret = hv_csm_display_validate_commit(
        desc, v27_st.probe_info.fb_width, v27_st.probe_info.fb_height, v27_st.arenas,
        &v27_st.gop_primary, &v27_st.cur_primary, &v27_st.cur_cursor, true, &next_pri, &next_cur,
        &clean);
    if (vret < 0) {
        if (vblank_seq_out)
            *vblank_seq_out = __atomic_load_n(&v27_st.vblank_seq, __ATOMIC_ACQUIRE);
        if (last_ts_out)
            *last_ts_out = __atomic_load_n(&v27_st.last_d594_24mhz, __ATOMIC_ACQUIRE);
        return vret;
    }

    if (desc->flags & HV_CSM_DISP_COMMIT_POLL_ONLY) {
        if (vblank_seq_out)
            *vblank_seq_out = __atomic_load_n(&v27_st.vblank_seq, __ATOMIC_ACQUIRE);
        if (last_ts_out)
            *last_ts_out = __atomic_load_n(&v27_st.last_d594_24mhz, __ATOMIC_ACQUIRE);
        return (v27_st.swap_state != HV_CSM_DCP_SWAP_IDLE || v27_st.pending_commit) ? 1 : 0;
    }

    if (clean.clean_pri && v27_st.io->dma_clean)
        v27_st.io->dma_clean(v27_st.io->ctx, (void *)(uintptr_t)clean.pri_phys, clean.pri_size);
    if (clean.clean_cur && v27_st.io->dma_clean)
        v27_st.io->dma_clean(v27_st.io->ctx, (void *)(uintptr_t)clean.cur_phys, clean.cur_size);

    v27_st.cur_primary = next_pri;
    v27_st.cur_cursor = next_cur;

    bool sync_wait = (desc->flags & HV_CSM_DISP_COMMIT_SYNC_WAIT) != 0U;
    int result = 0;

    if (v27_st.swap_state != HV_CSM_DCP_SWAP_IDLE) {
        v27_st.pending_commit = true;
        if (!sync_wait) {
            v27_st.coalesced_count++;
            v27_publish_vsync_state();
            result = 1;
        } else {
            v27_publish_vsync_state();
            ret = v27_wait_sync_idle();
            if (ret < 0) {
                if (diag_out)
                    *diag_out = v27_st.latched_diag;
                result = v27_st.latched_err;
            }
        }
    } else {
        v27_st.pending_commit = false;
        ret = v27_async_send_a456();
        if (ret < 0) {
            if (diag_out)
                *diag_out = v27_st.latched_diag;
            result = v27_st.latched_err;
        } else {
            ret = v27_step_async();
            if (ret < 0) {
                if (diag_out)
                    *diag_out = v27_st.latched_diag;
                result = v27_st.latched_err;
            } else if (sync_wait) {
                ret = v27_wait_sync_idle();
                if (ret < 0) {
                    if (diag_out)
                        *diag_out = v27_st.latched_diag;
                    result = v27_st.latched_err;
                }
            }
        }
    }

    if (vblank_seq_out)
        *vblank_seq_out = __atomic_load_n(&v27_st.vblank_seq, __ATOMIC_ACQUIRE);
    if (last_ts_out)
        *last_ts_out = __atomic_load_n(&v27_st.last_d594_24mhz, __ATOMIC_ACQUIRE);
    return result;
}

static int v27_get_caps(struct hv_csm_display_caps *out)
{
    if (!out || !v27_st.probed || v27_st.failed)
        return -ENODEV;

    u32 w = v27_st.probe_info.fb_width;
    u32 h = v27_st.probe_info.fb_height;
    u32 hz = v27_st.refresh_hz ? v27_st.refresh_hz : 120U;
    u32 caps = HV_CSM_DISP_CAP_BGRA8 | HV_CSM_DISP_CAP_CURSOR | HV_CSM_DISP_CAP_ASYNC_IRQ_DRIVEN |
               HV_CSM_DISP_CAP_V27;
    if (v27_st.xrgb_is_alpha)
        caps |= HV_CSM_DISP_CAP_XRGB_IS_ALPHA;

    out->panel_w = (u16)w;
    out->panel_h = (u16)h;
    out->notch_rows = (u16)hv_csm_display_calc_notch_rows(w, h);
    out->refresh_hz = (u16)hz;
    out->primary_slot = v27_st.primary_slot;
    out->cursor_slot = v27_st.cursor_slot;
    out->min_scale_q8 = HV_CSM_DISP_MIN_SCALE_Q8;
    out->max_scale_q8 = HV_CSM_DISP_MAX_SCALE_Q8;
    out->disp_caps = caps;
    return 0;
}

static void v27_vsync_info(struct hv_csm_display_vsync_info *out)
{
    if (!out)
        return;
    out->vblank_seq = __atomic_load_n(&v27_st.vblank_seq, __ATOMIC_ACQUIRE);
    out->last_d594_24mhz = __atomic_load_n(&v27_st.last_d594_24mhz, __ATOMIC_ACQUIRE);
    out->state_flags = __atomic_load_n(&v27_st.vsync_state_flags, __ATOMIC_ACQUIRE);
}

static void v27_poll(void)
{
    if (!v27_st.active || v27_st.failed)
        return;
    if (v27_step_async() < 0)
        return;
    (void)v27_check_watchdog();
}

static u32 v27_poll_hz(void)
{
    return __atomic_load_n(&v27_st.desired_poll_hz, __ATOMIC_ACQUIRE);
}

static void v27_stats(struct hv_csm_display_stats *out)
{
    if (!out)
        return;
    out->swaps_completed = v27_st.swaps_completed;
    out->coalesced_count = v27_st.coalesced_count;
    out->last_swap_us = v27_st.last_swap_us;
    out->max_swap_us = v27_st.max_swap_us;
    if (v27_st.failed)
        out->state = HV_CSM_DISP_STATE_FAILED;
    else if (v27_st.active)
        out->state = HV_CSM_DISP_STATE_ACTIVE;
    else if (v27_st.probed)
        out->state = HV_CSM_DISP_STATE_READY;
    else
        out->state = HV_CSM_DISP_STATE_UNPROBED;
}

static int v27_restore_gop_sync(void)
{
    if (v27_st.restoring_gop)
        return -EBUSY;
    if (!v27_st.shmem || v27_st.link_dead)
        return v27_st.latched_err ? v27_st.latched_err : -ENODEV;
    if (!v27_st.active && !v27_st.failed)
        return -ENODEV;
    if (!v27_st.guest_arena_active && !v27_st.hw_cursor_visible &&
        v27_st.swap_state == HV_CSM_DCP_SWAP_IDLE &&
        v27_st.cur_primary.iova == v27_st.gop_primary.iova && !v27_st.cur_cursor.visible)
        return 0;

    v27_st.restoring_gop = true;
    bool saved_failed = v27_st.failed;
    int saved_err = v27_st.latched_err;
    u64 saved_diag = v27_st.latched_diag;
    bool saved_active = v27_st.active;

    v27_st.failed = false;
    v27_st.active = true;
    v27_st.pending_commit = false;

    int ret = 0;
    if (v27_st.swap_state != HV_CSM_DCP_SWAP_IDLE)
        ret = v27_wait_sync_idle();

    if (ret == 0 &&
        (v27_st.guest_arena_active || v27_st.hw_cursor_visible ||
         v27_st.cur_primary.iova != v27_st.gop_primary.iova || v27_st.cur_cursor.visible)) {
        v27_st.cur_primary = v27_st.gop_primary;
        memset(&v27_st.cur_cursor, 0, sizeof(v27_st.cur_cursor));
        v27_st.cur_cursor.visible = false;
        v27_st.tx_cursor[0] = 0U;
        ret = v27_async_send_a456();
        if (ret == 0)
            ret = v27_wait_sync_idle();
    }

    if (ret == 0) {
        v27_st.guest_arena_active = false;
        v27_st.hw_cursor_visible = false;
    } else {
        v27_st.link_dead = true;
    }

    if (saved_failed) {
        v27_st.failed = true;
        v27_st.latched_err = saved_err;
        v27_st.latched_diag = saved_diag;
        v27_st.active = false;
    } else if (ret < 0) {
        v27_st.failed = true;
        v27_st.latched_err = ret;
        v27_st.active = false;
    } else {
        v27_st.active = saved_active;
    }

    v27_st.restoring_gop = false;
    v27_publish_vsync_state();
    return ret;
}

static int v27_restore_gop(void)
{
    return v27_restore_gop_sync();
}

static u64 v27_last_diag(void)
{
    return v27_st.latched_diag;
}

const struct hv_csm_display_ops hv_csm_dcp_v27_ops = {
    .name = "dcp-v27.2",
    .probe = v27_probe,
    .init = v27_init,
    .present = v27_present,
    .poll = v27_poll,
    .stats = v27_stats,
    .last_diag = v27_last_diag,
    .map_arena = v27_map_arena,
    .commit = v27_commit,
    .get_caps = v27_get_caps,
    .vsync_info = v27_vsync_info,
    .poll_hz = v27_poll_hz,
    .restore_gop = v27_restore_gop,
};

#ifndef HV_CSM_DISPLAY_HOST_TEST

struct v27_hw_ctx {
    const struct hv_csm_dcp_v27_soc *soc;
    dart_dev_t *dart_disp0;
    dart_dev_t *dart_dcp;
    dart_dev_t *dart_piodma;
    iova_domain_t *iovad;
    asc_dev_t *asc;
    rtkit_dev_t *rtk;
    u64 vm_base;
    u64 dart_disp_base;
    u64 dart_disp_size;
    u64 dart_dcp_base;
    u64 dart_dcp_size;
};

static struct v27_hw_ctx v27_hw;

struct v27_sid0_fb_walk {
    u64 fb_phys;
    u64 fb_size;
    bool started;
    bool contiguous;
    u64 first_iova;
    u64 expected_iova;
    u64 expected_phys;
    u64 matched_bytes;
};

static int v27_sid0_visit_fb(u64 iova, u64 paddr, void *opaque)
{
    struct v27_sid0_fb_walk *w = opaque;
    if (paddr < w->fb_phys || paddr >= w->fb_phys + w->fb_size)
        return 0;

    if (!w->started) {
        if (paddr != w->fb_phys) {
            w->contiguous = false;
            return 1;
        }
        w->started = true;
        w->first_iova = iova;
        w->expected_iova = iova + SZ_16K;
        w->expected_phys = paddr + SZ_16K;
        w->matched_bytes = SZ_16K;
        return (w->matched_bytes >= w->fb_size) ? 1 : 0;
    }

    if (iova != w->expected_iova || paddr != w->expected_phys) {
        w->contiguous = false;
        return 1;
    }

    w->expected_iova += SZ_16K;
    w->expected_phys += SZ_16K;
    w->matched_bytes += SZ_16K;
    return (w->matched_bytes >= w->fb_size) ? 1 : 0;
}

static u64 v27_adt_dart_vm_base(const char *path, u64 fallback)
{
    if (!adt)
        return fallback;
    int node = adt_path_offset(adt, path);
    if (node < 0)
        return fallback;
    u32 len = 0;
    const void *p = adt_getprop(adt, node, "vm-base", &len);
    if (!p)
        return fallback;
    if (len == sizeof(u64)) {
        u64 v = 0;
        memcpy(&v, p, sizeof(v));
        return v ? v : fallback;
    }
    if (len == sizeof(u32)) {
        u32 v = 0;
        memcpy(&v, p, sizeof(v));
        return v ? (u64)v : fallback;
    }
    return fallback;
}

static u64 v27_adt_disp_clock_hz(u64 fallback)
{
    if (!adt)
        return fallback;
    int disp0 = adt_path_offset(adt, "/arm-io/disp0");
    int arm_io = adt_path_offset(adt, "/arm-io");
    if (disp0 < 0 || arm_io < 0)
        return fallback;

    u32 id_len = 0, freq_len = 0;
    const u32 *ids = adt_getprop(adt, disp0, "clock-ids", &id_len);
    const u32 *freqs = adt_getprop(adt, arm_io, "clock-frequencies", &freq_len);
    if (!ids || id_len < 4U || !freqs || freq_len < 4U)
        return fallback;

    u32 id = 0;
    memcpy(&id, ids, sizeof(id));
    if (id < DCP_V27_CLOCK_ID_BASE || id - DCP_V27_CLOCK_ID_BASE >= freq_len / 4U)
        return fallback;

    u32 hz = 0;
    memcpy(&hz, &freqs[id - DCP_V27_CLOCK_ID_BASE], sizeof(hz));
    return hz ? (u64)hz : fallback;
}

static bool v27_adt_seg_name_is(const char *names, u32 names_len, u32 index, const char *want)
{
    u32 i = 0U;
    while (index--) {
        while (i < names_len && names[i] && names[i] != ';')
            i++;
        if (i >= names_len || names[i] != ';')
            return false;
        i++;
    }
    size_t n = strlen(want);
    return i + n <= names_len && memcmp(names + i, want, n) == 0 &&
           (i + n == names_len || names[i + n] == ';' || names[i + n] == '\0');
}

static void v27_adt_find_oslog(int nub, u64 *phys_out, size_t *size_out)
{
    *phys_out = 0;
    *size_out = 0;
    if (!adt || nub < 0)
        return;

    u32 seg_len = 0, names_len = 0;
    const struct adt_segment_ranges *segs = adt_getprop(adt, nub, "segment-ranges", &seg_len);
    const char *names = adt_getprop(adt, nub, "segment-names", &names_len);
    if (!segs || !seg_len || (seg_len % sizeof(*segs)) != 0U || !names)
        return;

    u32 count = seg_len / sizeof(*segs);
    for (u32 i = 0; i < count; i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &segs[i], sizeof(r));
        if (r.unk != DCP_V27_SEG_FLAGS_OSLOG)
            continue;
        if (!v27_adt_seg_name_is(names, names_len, i, "__OS_LOG") || r.remap != r.phys)
            continue;
        *phys_out = r.phys;
        *size_out = (size_t)ALIGN_UP((u64)r.size, SZ_16K);
        return;
    }
}

static int v27_hw_probe(void *ctx, struct hv_csm_dcp_v27_probe_info *out)
{
    struct v27_hw_ctx *hw = ctx;
    const struct hv_csm_dcp_v27_soc *soc = hv_csm_dcp_v27_soc_lookup(chip_id);
    if (!soc || !adt)
        return -ENODEV;
    hw->soc = soc;

    int disp0 = adt_path_offset(adt, "/arm-io/disp0");
    if (disp0 < 0)
        return -ENODEV;
    u32 ext_len = 0;
    const char *disp_type = adt_getprop(adt, disp0, "display-type", &ext_len);
    if (disp_type && ext_len >= sizeof("external") &&
        strncmp(disp_type, "external", sizeof("external") - 1U) == 0)
        return -ENODEV;

    int dcp_path[8];
    if (adt_path_offset_trace(adt, "/arm-io/dcp", dcp_path) < 0)
        return -ENODEV;
    u64 dcp_base = 0, dcp_size = 0;
    if (adt_get_reg(adt, dcp_path, "reg", 0, &dcp_base, &dcp_size) < 0 ||
        dcp_size < DCP_V27_ASC_CPU_CONTROL + 4U)
        return -ENODEV;
    bool running = (read32(dcp_base + DCP_V27_ASC_CPU_CONTROL) & DCP_V27_ASC_CPU_CONTROL_RUN) != 0U;

    int nub = adt_path_offset(adt, "/arm-io/dcp/iop-dcp-nub");
    if (nub < 0)
        return -ENODEV;
    u32 uuid_len = 0;
    const char *uuid = adt_getprop(adt, nub, "uuid", &uuid_len);
    if (!uuid || uuid_len == 0U || uuid_len >= sizeof(out->dcp_uuid))
        return -ENODEV;

    u32 depth = (u32)(cur_boot_args.video.depth & 0xffUL);
    u64 fb_phys = cur_boot_args.video.base;
    u32 fb_w = (u32)cur_boot_args.video.width;
    u32 fb_h = (u32)cur_boot_args.video.height;
    u32 fb_stride = (u32)cur_boot_args.video.stride;
    if (!fb_phys || !fb_w || !fb_h || fb_stride < fb_w * 4U || (fb_stride & 63U) != 0U ||
        (fb_phys & (SZ_16K - 1U)) != 0ULL)
        return -EINVAL;
    u64 fb_size = ALIGN_UP((u64)fb_stride * (u64)fb_h, SZ_16K);

    int dart_disp_path[8];
    if (adt_path_offset_trace(adt, "/arm-io/dart-disp0", dart_disp_path) < 0)
        return -ENODEV;
    u64 dart_disp_base = 0, dart_disp_size = 0;
    if (adt_get_reg(adt, dart_disp_path, "reg", 0, &dart_disp_base, &dart_disp_size) < 0)
        return -ENODEV;
    hw->dart_disp_base = dart_disp_base;
    hw->dart_disp_size = dart_disp_size;

    u64 dram_base = cur_boot_args.phys_base;
    u64 dram_size = cur_boot_args.mem_size;
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen >= 0) {
        u64 cb = 0, cs = 0;
        if (ADT_GETPROP(adt, chosen, "dram-base", &cb) >= 0 &&
            ADT_GETPROP(adt, chosen, "dram-size", &cs) >= 0 && cs && cb + cs > cb) {
            dram_base = cb;
            dram_size = cs;
        }
    }
    if (fb_phys >= dram_base && fb_phys + fb_size > dram_base + dram_size)
        dram_size = (fb_phys + fb_size) - dram_base;

    struct v27_sid0_fb_walk walk = {
        .fb_phys = fb_phys,
        .fb_size = fb_size,
        .contiguous = true,
    };
    int wret = dart_walk_locked_t8110(dart_disp_base, dart_disp_size, DCP_V27_SID_DISP, dram_base,
                                      dram_size, v27_sid0_visit_fb, &walk);
    if (wret < 0 || !walk.started || !walk.contiguous || walk.matched_bytes < fb_size)
        return -ENODEV;

    u64 vm_base = v27_adt_dart_vm_base("/arm-io/dart-disp0", soc->default_vm_base);
    hw->vm_base = vm_base;

    out->chip_id = chip_id;
    out->dcp_running = running;
    out->internal_promotion_panel = true;
    memcpy(out->dcp_uuid, uuid, uuid_len);
    out->dcp_uuid[uuid_len] = '\0';
    out->fb_phys = fb_phys;
    out->fb_iova = vm_base | walk.first_iova;
    out->fb_width = fb_w;
    out->fb_height = fb_h;
    out->fb_stride = fb_stride;
    out->fb_depth = depth;
    out->disp_clock_hz = v27_adt_disp_clock_hz(soc->default_clock_rate);
    v27_adt_find_oslog(nub, &out->oslog_phys, &out->oslog_size);

    /* Populate verified disp-0..disp-N and bw-scratch from SoC table; refresh from /arm-io/disp0
     * if ADT provides all expected windows cleanly.
     */
    out->nr_disp_regs = soc->nr_disp_regs;
    memcpy(out->disp_regs, soc->disp_regs, sizeof(out->disp_regs));
    out->bw_scratch_index = soc->bw_scratch_index;
    out->bw_scratch_offset = soc->bw_scratch_offset;

    int disp0_path[8];
    if (adt_path_offset_trace(adt, "/arm-io/disp0", disp0_path) >= 0) {
        struct hv_csm_dcp_v27_reg_window adt_regs[DCP_V27_MAX_DISP_REGS];
        bool all_ok = true;
        for (u32 i = 0; i < soc->nr_disp_regs; i++) {
            u64 a = 0, s = 0;
            if (adt_get_reg(adt, disp0_path, "reg", i, &a, &s) < 0 || !a || !s) {
                all_ok = false;
                break;
            }
            adt_regs[i].addr = a;
            adt_regs[i].size = s;
        }
        if (all_ok && adt_regs[soc->bw_scratch_index].size >= soc->bw_scratch_offset + 8ULL)
            memcpy(out->disp_regs, adt_regs, sizeof(adt_regs));
    }

    return 0;
}

static bool v27_find_shared_iova_window(dart_dev_t *dcp_dart, dart_dev_t *piodma_dart, u64 vm_base,
                                        u64 *raw_base_out)
{
    const u64 step = 32ULL * 1024ULL * 1024ULL;
    const u64 start = 0x20000000ULL;
    const u64 limit = 0x400000000ULL;

    for (u64 base = start; base + DCP_V27_IOVA_WINDOW_SIZE <= limit; base += step) {
        bool free_both = true;
        for (u64 off = 0; off < DCP_V27_IOVA_WINDOW_SIZE; off += SZ_16K) {
            u64 iova = vm_base | (base + off);
            if (dart_translate_silent(dcp_dart, iova) != NULL ||
                dart_translate_silent(piodma_dart, iova) != NULL) {
                free_both = false;
                break;
            }
        }
        if (free_both) {
            *raw_base_out = base;
            return true;
        }
    }
    return false;
}

static int v27_hw_start_pmp(void *ctx)
{
    (void)ctx;
    return hv_csm_pmp_start();
}

static int v27_hw_start_rtkit(void *ctx, u64 oslog_phys, size_t oslog_size)
{
    struct v27_hw_ctx *hw = ctx;

    int dart_dcp_path[8];
    if (adt && adt_path_offset_trace(adt, "/arm-io/dart-dcp", dart_dcp_path) >= 0) {
        u64 dcp_base = 0, dcp_size = 0;
        if (adt_get_reg(adt, dart_dcp_path, "reg", 0, &dcp_base, &dcp_size) == 0) {
            hw->dart_dcp_base = dcp_base;
            hw->dart_dcp_size = dcp_size;
        }
    }

    hw->dart_dcp = dart_init_adt_display("/arm-io/dart-dcp", 0, DCP_V27_SID_DCP);
    if (!hw->dart_dcp || dart_has_failed(hw->dart_dcp)) {
        v27_st.hw_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V27, V27_DIAG_STAGE_DART_DCP,
                                     hw->dart_dcp ? 2U : 1U, dart_get_t8110_diag(hw->dart_dcp));
        return -EIO;
    }

    hw->dart_piodma = dart_init_adt_display("/arm-io/dart-disp0", 0, DCP_V27_SID_PIODMA);
    if (!hw->dart_piodma || dart_has_failed(hw->dart_piodma)) {
        v27_st.hw_diag = hv_csm_display_pack_diag(
            HV_CSM_DISP_DIAG_BACKEND_V27, V27_DIAG_STAGE_DART_PIODMA, hw->dart_piodma ? 2U : 1U,
            dart_get_t8110_diag(hw->dart_piodma));
        return -EIO;
    }

    u64 dcp_vm_base =
        ALIGN_DOWN(v27_adt_dart_vm_base("/arm-io/dart-dcp", hw->soc->default_vm_base), (u64)SZ_32M);
    hw->vm_base = dcp_vm_base;

    u64 raw_base = 0;
    if (!v27_find_shared_iova_window(hw->dart_dcp, hw->dart_piodma, dcp_vm_base, &raw_base)) {
        v27_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V27,
                                                  V27_DIAG_STAGE_IOVA_SETUP, 1U, ENOSPC);
        return -ENOSPC;
    }

    hw->iovad =
        iovad_init(dcp_vm_base | raw_base, dcp_vm_base | (raw_base + DCP_V27_IOVA_WINDOW_SIZE));
    if (!hw->iovad) {
        v27_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V27,
                                                  V27_DIAG_STAGE_IOVA_SETUP, 2U, ENOMEM);
        return -ENOMEM;
    }

    hw->asc = asc_init("/arm-io/dcp");
    if (!hw->asc) {
        v27_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V27,
                                                  V27_DIAG_STAGE_IOVA_SETUP, 3U, EIO);
        return -EIO;
    }

    hw->rtk = rtkit_init("csm-dcp-v27", hw->asc, hw->dart_dcp, hw->iovad, NULL, false);
    if (!hw->rtk) {
        v27_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V27,
                                                  V27_DIAG_STAGE_IOVA_SETUP, 4U, EIO);
        return -EIO;
    }

    if (oslog_phys && oslog_size && !rtkit_set_oslog_phys(hw->rtk, oslog_phys, oslog_size)) {
        v27_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V27,
                                                  V27_DIAG_STAGE_IOVA_SETUP, 5U, EINVAL);
        return -EINVAL;
    }

    /* Drain stale messages left from iBoot before waking DCP RTKit (matches hv_s2r_extoff). */
    struct asc_message old;
    for (u32 i = 0; i < 64U && asc_recv(hw->asc, &old); i++)
        ;

    bool booted = false;
    for (u32 attempt = 0; attempt < DCP_V27_RTKIT_RETRIES; attempt++) {
        hv_wdt_pet();
        if (rtkit_boot_timed(hw->rtk, 3000000U)) {
            booted = true;
            break;
        }
        u16 sub = 0;
        u32 detail = 0;
        rtkit_get_boot_diag(hw->rtk, &sub, &detail);
        v27_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V27,
                                                  V27_DIAG_STAGE_RTKIT_BOOT, sub, detail);
        if (rtkit_is_crashed(hw->rtk))
            return -EIO;
        /* Only retry when firmware never sent HELLO and no buffers were granted. */
        if (!rtkit_no_hello(hw->rtk) || rtkit_has_owned_buffers(hw->rtk))
            break;
    }
    return booted ? 0 : -ETIMEDOUT;
}

static bool v27_hw_rtkit_has_ep(void *ctx, u8 ep)
{
    struct v27_hw_ctx *hw = ctx;
    return hw->rtk && rtkit_has_endpoint(hw->rtk, ep);
}

static int v27_hw_rtkit_start_ep(void *ctx, u8 ep)
{
    struct v27_hw_ctx *hw = ctx;
    if (!hw->rtk)
        return -EIO;
    return rtkit_start_ep(hw->rtk, ep) ? 0 : -EIO;
}

static int v27_hw_rtkit_send(void *ctx, u8 ep, u64 msg)
{
    struct v27_hw_ctx *hw = ctx;
    if (!hw->rtk)
        return -EIO;
    struct rtkit_message m = {.ep = ep, .msg = msg};
    return rtkit_send(hw->rtk, &m) ? 0 : -EIO;
}

static int v27_hw_rtkit_recv(void *ctx, u8 *ep_out, u64 *msg_out)
{
    struct v27_hw_ctx *hw = ctx;
    if (!hw->rtk)
        return -EIO;
    struct rtkit_message m = {0};
    int r = rtkit_recv(hw->rtk, &m);
    if (r == 1) {
        *ep_out = m.ep;
        *msg_out = m.msg;
    }
    return r;
}

static int v27_hw_dma_alloc(void *ctx, size_t size, void **cpu_out, u64 *phys_out, u64 *iova_out)
{
    struct v27_hw_ctx *hw = ctx;
    if (!hw->dart_dcp || !hw->iovad || !size)
        return -EINVAL;

    void *cpu = memalign(SZ_16K, size);
    if (!cpu)
        return -ENOMEM;

    u64 iova = iova_alloc(hw->iovad, size);
    if (!iova) {
        free(cpu);
        return -ENOSPC;
    }

    if (dart_map(hw->dart_dcp, iova, cpu, size) < 0)
        return -EIO;

    *cpu_out = cpu;
    *phys_out = (u64)(uintptr_t)cpu;
    *iova_out = iova;
    return 0;
}

static int v27_hw_piodma_map_verify(void *ctx, u64 iova, u64 phys, size_t size)
{
    struct v27_hw_ctx *hw = ctx;
    if (!hw->dart_piodma || !iova || !phys || !size || (size & (SZ_16K - 1U)))
        return -EINVAL;

    if (dart_map(hw->dart_piodma, iova, (void *)(uintptr_t)phys, size) < 0)
        return -EIO;

    void *verified = dart_translate_range(hw->dart_piodma, iova, size);
    if ((u64)(uintptr_t)verified != phys)
        return -EIO;
    return 0;
}

static void v27_hw_dma_clean(void *ctx, void *cpu, size_t size)
{
    (void)ctx;
    if (size > 0U)
        dc_cvac_range(cpu, size);
    sysop("dsb sy");
}

static void v27_hw_dma_inval(void *ctx, void *cpu, size_t size)
{
    (void)ctx;
    if (size > 0U)
        dc_civac_range(cpu, size);
    dma_rmb();
}

static int v27_hw_adt_disp_prop(void *ctx, const char *key, void *dst, size_t max_len)
{
    (void)ctx;
    if (!adt || !key || !dst || !max_len)
        return -EINVAL;
    static const char *const paths[] = {"/arm-io/disp0", "/arm-io/dcp"};
    for (size_t i = 0; i < ARRAY_SIZE(paths); i++) {
        int node = adt_path_offset(adt, paths[i]);
        if (node < 0)
            continue;
        u32 len = 0;
        const void *p = adt_getprop(adt, node, key, &len);
        if (!p || !len)
            continue;
        if ((size_t)len > max_len)
            return -ENOSPC;
        memcpy(dst, p, len);
        return (int)len;
    }
    return -ENOENT;
}

static u64 v27_hw_now_us(void *ctx)
{
    (void)ctx;
    u64 freq = mrs(CNTFRQ_EL0);
    if (!freq)
        return 0;
    u64 ticks = mrs(CNTPCT_EL0);
    return (ticks / freq) * 1000000ULL + ((ticks % freq) * 1000000ULL) / freq;
}

static u64 v27_hw_now_24mhz(void *ctx)
{
    (void)ctx;
    u64 freq = mrs(CNTFRQ_EL0);
    if (!freq)
        return 1ULL;
    u64 ticks = mrs(CNTPCT_EL0);
    if (freq == DCP_V27_TIMEBASE_HZ)
        return ticks ? ticks : 1ULL;
    u64 scaled =
        (ticks / freq) * DCP_V27_TIMEBASE_HZ + ((ticks % freq) * DCP_V27_TIMEBASE_HZ) / freq;
    return scaled ? scaled : 1ULL;
}

static void v27_hw_udelay(void *ctx, u32 us)
{
    (void)ctx;
    udelay(us);
}

static void v27_hw_pet_wdt(void *ctx)
{
    (void)ctx;
    hv_wdt_pet();
}

static void v27_hw_poll_pmp(void *ctx)
{
    (void)ctx;
    hv_csm_pmp_poll();
}

static u32 v27_hw_read_dart_err(void *ctx, bool disp0)
{
    struct v27_hw_ctx *hw = ctx;
    u64 base = disp0 ? hw->dart_disp_base : hw->dart_dcp_base;
    u64 size = disp0 ? hw->dart_disp_size : hw->dart_dcp_size;
    if (!base || size < DCP_V27_DART_T8110_ERROR + 4ULL)
        return 0U;
    return read32(base + DCP_V27_DART_T8110_ERROR);
}

static int v27_hw_disp_map_arena(void *ctx, u32 arena_id, u64 phys_pa, size_t size, u64 *iova_out)
{
    (void)arena_id;
    struct v27_hw_ctx *hw = ctx;
    if (!size || (size & (SZ_16K - 1U)) != 0U || (phys_pa & (SZ_16K - 1U)) != 0ULL)
        return -EINVAL;

    if (!hw->dart_disp0) {
        hw->dart_disp0 = dart_init_adt_display("/arm-io/dart-disp0", 0, DCP_V27_SID_DISP);
        if (!hw->dart_disp0 || dart_has_failed(hw->dart_disp0))
            return -EIO;
    }

    u64 vm_base = v27_adt_dart_vm_base("/arm-io/dart-disp0", hw->soc->default_vm_base);
    u64 aligned_size = ALIGN_UP((u64)size, (u64)SZ_32M);
    u64 fb_iova = v27_st.probe_info.fb_iova;
    u64 fb_size =
        ALIGN_UP((u64)v27_st.probe_info.fb_stride * (u64)v27_st.probe_info.fb_height, (u64)SZ_16K);
    u64 fb_end = fb_iova + fb_size;

    /* Start at L1 slot 8 (vm_base + 0x10000000) on T8110, or free slot above /vram on T8020. */
    u64 start_raw = 0x10000000ULL;
    u64 fb_raw = fb_iova & GENMASK(35, 0);
    u64 fb_raw_end = ALIGN_UP(fb_raw + fb_size, (u64)SZ_32M);
    if (!vm_base && fb_raw_end > 0ULL && fb_raw_end < start_raw)
        start_raw = fb_raw_end;

    u64 max_raw = vm_base ? 0x400000000ULL : 0x100000000ULL;
    u64 chosen_iova = 0ULL;
    for (u64 base = start_raw; base + aligned_size <= max_raw; base += (u64)SZ_32M) {
        u64 cand_lo = vm_base | base;
        u64 cand_hi = cand_lo + aligned_size;
        if (cand_lo < fb_end && fb_iova < cand_hi)
            continue;
        bool free_slot = true;
        for (u64 off = 0ULL; off < aligned_size; off += (u64)SZ_16K) {
            if (dart_translate_silent(hw->dart_disp0, cand_lo + off) != NULL) {
                free_slot = false;
                break;
            }
        }
        if (free_slot) {
            chosen_iova = cand_lo;
            break;
        }
    }
    if (!chosen_iova)
        return -ENOSPC;

    if (dart_map(hw->dart_disp0, chosen_iova, (void *)(uintptr_t)phys_pa, size) < 0)
        return -EIO;
    if (dart_translate_range(hw->dart_disp0, chosen_iova, size) != (void *)(uintptr_t)phys_pa)
        return -EIO;

    *iova_out = chosen_iova;
    return 0;
}

static const struct hv_csm_dcp_v27_io v27_hw_io = {
    .ctx = &v27_hw,
    .probe_hw = v27_hw_probe,
    .start_pmp = v27_hw_start_pmp,
    .start_rtkit = v27_hw_start_rtkit,
    .rtkit_has_ep = v27_hw_rtkit_has_ep,
    .rtkit_start_ep = v27_hw_rtkit_start_ep,
    .rtkit_send = v27_hw_rtkit_send,
    .rtkit_recv = v27_hw_rtkit_recv,
    .dcp_dma_alloc = v27_hw_dma_alloc,
    .piodma_map_verify = v27_hw_piodma_map_verify,
    .disp_map_arena = v27_hw_disp_map_arena,
    .dma_clean = v27_hw_dma_clean,
    .dma_inval = v27_hw_dma_inval,
    .adt_get_disp_prop = v27_hw_adt_disp_prop,
    .now_us = v27_hw_now_us,
    .now_24mhz = v27_hw_now_24mhz,
    .udelay = v27_hw_udelay,
    .pet_wdt = v27_hw_pet_wdt,
    .poll_pmp = v27_hw_poll_pmp,
    .read_dart_err = v27_hw_read_dart_err,
};

static const struct hv_csm_dcp_v27_io *v27_get_io(void)
{
    return &v27_hw_io;
}

#else

static const struct hv_csm_dcp_v27_io *v27_test_io;

static const struct hv_csm_dcp_v27_io *v27_get_io(void)
{
    return v27_test_io;
}

void hv_csm_dcp_v27_set_io_for_test(const struct hv_csm_dcp_v27_io *io)
{
    v27_test_io = io;
}

void hv_csm_dcp_v27_reset_for_test(void)
{
    free(v27_st.raw_pool);
    free(v27_st.chunk_buf);
    free(v27_st.cb_out_scratch);
    free(v27_st.sys_rx_scratch);
    memset(&v27_st, 0, sizeof(v27_st));
}

#endif
