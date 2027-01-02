/* SPDX-License-Identifier: MIT */
/*
 * M3 Pro / M3 Max (T6031, T6030, T6034) DCP 14.7 DCPLink & Stamped-Swap Backend
 * for standalone Glass7 CSM physical 120 Hz ProMotion.
 *
 * Key invariants:
 *   - Strict read-only probe: running DCP CPU, qualified 14.7 firmware UUID,
 *     internal ProMotion panel, depth 30 (l10r) or 32 (BGRA), and read-only
 *     walk of dart-disp0 SID 0 confirming full contiguous /vram IOVA coverage
 *     (zero SID 0 mutation, zero duplicate framebuffer).
 *   - Starts PMP first, wakes DCP RTKit with physical __OS_LOG carveout window,
 *     opens DCPLink EP 0x37 (0xc0000 RPC buf, version=64, INIT -> READY(64)),
 *     and executes A401 + A455 (NEVER A411 on internal panels).
 *   - Submits 0x1b58-byte A407 swaps with constant timestamp 120 at +0x00, +0x08,
 *     +0x30 (NEVER CNTPCT_EL0), fb_iova at +0xdb8, and 1-in-flight async pipeline
 *     with 500 ms watchdog, permanent buffer retention, and fail-closed latch.
 */

#include "hv_csm_dcp_v14.h"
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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef T6030
#define T6030 0x6030
#define T6031 0x6031
#define T6034 0x6034
#define T8122 0x8122
#endif
#ifndef SZ_16K
#define SZ_16K 0x4000U
#endif
#endif

#define DCP_V14_MAX_BUFFERS     64U
#define DCP_V14_MAX_BUFFER_SIZE (32U * 1024U * 1024U)
#define DCP_V14_MAX_TOTAL_BYTES (64U * 1024U * 1024U)
#define DCP_V14_MAX_PROPERTIES  128U
#define DCP_V14_MAX_RAW         48U
#define DCP_V14_MAX_RAW_SIZE    65536U
#define DCP_V14_MAX_RAW_BYTES   (256U * 1024U)
#define DCP_V14_MAX_CALLBACKS   8U
#define DCP_V14_MAX_EVENTS      32U
#define DCP_V14_RTKIT_RETRIES   4U

#define DCP_V14_MSG_REMOTE BIT(8)
#define DCP_V14_MSG_STREAM GENMASK(15, 10)
#define DCP_V14_MSG_OFFSET GENMASK(31, 16)
#define DCP_V14_MSG_SIZE   GENMASK(47, 32)
#define DCP_V14_MSG_VER    GENMASK(63, 48)
#define DCP_V14_REPLY_MASK 0xff3eULL

#define DCP_V14_ASC_CPU_CONTROL     0x44U
#define DCP_V14_ASC_CPU_CONTROL_RUN BIT(4)
#define DCP_V14_SEG_FLAGS_OSLOG     0xaU
#define DCP_V14_CLOCK_ID_BASE       256U
#define DCP_V14_SID_DCP             5
#define DCP_V14_SID_DISP            0
#define DCP_V14_SID_PIODMA          4
#define DCP_V14_IOVA_WINDOW_SIZE    (128ULL * 1024ULL * 1024ULL)

struct dcp_v14_rpc_hdr {
    u32 call;
    u32 input_size;
    u32 output_size;
};

struct dcp_v14_init_desc {
    u64 shared_dva;
    u32 flags;
    u32 version;
};

struct dcp_v14_buffer {
    void *cpu;
    u64 phys;
    u64 iova;
    size_t size;
    bool piodma_mapped;
    bool retired;
};

struct dcp_v14_prop {
    u32 service;
    char key[64];
    u64 value;
};

struct dcp_v14_raw_prop {
    u32 service;
    char key[64];
    u32 size;
    u32 data_off; /* offset in static raw_pool */
};

struct dcp_v14_call_slot {
    bool active;
    bool remote;
    u32 offset;
    u32 size;
    struct dcp_v14_rpc_hdr hdr;
};

struct dcp_v14_cb_slot {
    u64 message;
    u32 call;
    u32 offset; /* offset in rpc buffer to output payload */
    u32 output_size;
};

struct dcp_v14_event {
    bool is_reply;
    u64 message;
    u32 offset; /* offset in rpc buffer to packet header */
    u32 size;
    bool remote;
    u8 stream;
};

static const struct hv_csm_dcp_v14_soc dcp_v14_socs[] = {
    {
        .chip_id = T6031,
        .name = "T6031",
        .dcp_uuid = "F493F03E-CC40-3D89-9A08-5F259BA2B246",
        .default_vm_base = 0x10000000000ULL,
        .default_clock_rate = 712000000ULL,
    },
    {
        .chip_id = T6034,
        .name = "T6034",
        .dcp_uuid = "F493F03E-CC40-3D89-9A08-5F259BA2B246",
        .default_vm_base = 0x10000000000ULL,
        .default_clock_rate = 712000000ULL,
    },
    {
        .chip_id = T6030,
        .name = "T6030",
        .dcp_uuid = "DDF38191-93B3-324A-BC8F-643006F5AC82",
        .default_vm_base = 0x10000000000ULL,
        .default_clock_rate = 712000000ULL,
    },
};

/* Static runtime state (zero heap allocation on the 120 Hz PRESENT hot path). */
static struct {
    const struct hv_csm_dcp_v14_io *io;
    const struct hv_csm_dcp_v14_soc *soc;
    struct hv_csm_dcp_v14_probe_info probe_info;
    bool probed;
    bool active;
    bool failed;
    int latched_err;
    u64 latched_diag;
    u64 hw_diag;

    /* DCPLink EP 0x37 state. */
    u8 *rpc;
    u64 rpc_phys;
    u64 rpc_dva;
    bool link_enabled;
    struct dcp_v14_call_slot calls[2];
    struct dcp_v14_cb_slot callbacks[DCP_V14_MAX_CALLBACKS];
    u32 callback_count;
    u64 handling[DCP_V14_MAX_CALLBACKS];
    u32 callback_depth;

    /* Bounded FIFO of received DCPLink events (no malloc). */
    struct dcp_v14_event evq[DCP_V14_MAX_EVENTS];
    u32 ev_head;
    u32 ev_count;

    /* Permanent D451 / D201 DMA buffers. */
    struct dcp_v14_buffer buffers[DCP_V14_MAX_BUFFERS];
    u32 buffer_count;
    size_t buffer_bytes;

    /* Property & chunked-property store (allocated once in init; zero malloc on PRESENT). */
    struct dcp_v14_prop props[DCP_V14_MAX_PROPERTIES];
    u32 prop_count;
    struct dcp_v14_raw_prop raw_props[DCP_V14_MAX_RAW];
    u32 raw_count;
    u32 raw_pool_used;
    u8 *raw_pool;
    u8 *chunk_buf;
    u8 *cb_out_scratch;
    bool chunk_active;
    u32 chunk_size;
    u32 chunk_offset;

    /* Pre-encoded static surface & swap buffers (zero malloc on PRESENT). */
    u8 surface_record[DCP_V14_SURFACE_SIZE];
    u8 swap_record[DCP_V14_SWAP_SIZE];

    /* Async 1-in-flight swap pipeline & telemetry. */
    bool swap_inflight;
    u32 inflight_swap_id;
    u64 swap_submit_us;
    u64 swaps_completed;
    u64 coalesced_count;
    u32 last_swap_us;
    u32 max_swap_us;
    u32 backlight_factor;
} dcp_st;

static inline u32 dcp_get_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static inline u64 dcp_get_le64(const u8 *p)
{
    return (u64)dcp_get_le32(p) | ((u64)dcp_get_le32(p + 4U) << 32);
}

static inline void dcp_put_le16(u8 *p, u16 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
}

static inline void dcp_put_le32(u8 *p, u32 v)
{
    p[0] = (u8)(v & 0xffU);
    p[1] = (u8)((v >> 8) & 0xffU);
    p[2] = (u8)((v >> 16) & 0xffU);
    p[3] = (u8)((v >> 24) & 0xffU);
}

static inline void dcp_put_le64(u8 *p, u64 v)
{
    dcp_put_le32(p, (u32)(v & 0xffffffffULL));
    dcp_put_le32(p + 4U, (u32)(v >> 32));
}

static inline bool dcp_is_pow2(u32 v)
{
    return v != 0U && (v & (v - 1U)) == 0U;
}

static bool dcp_has_nul(const u8 *s, size_t max_len)
{
    for (size_t i = 0; i < max_len; i++) {
        if (s[i] == 0U)
            return true;
    }
    return false;
}

const struct hv_csm_dcp_v14_soc *hv_csm_dcp_v14_soc_lookup(u32 id)
{
    for (size_t i = 0; i < ARRAY_SIZE(dcp_v14_socs); i++) {
        if (dcp_v14_socs[i].chip_id == id)
            return &dcp_v14_socs[i];
    }
    return NULL;
}

bool hv_csm_dcp_v14_encode_surface(u8 s[DCP_V14_SURFACE_SIZE], u32 stride, u32 width, u32 height,
                                   u32 depth)
{
    if (!s || !width || !height || stride < width * 4U || (stride & 3U))
        return false;

    u32 fourcc;
    if (depth == 30U)
        fourcc = DCP_FORMAT_L10R;
    else if (depth == 32U)
        fourcc = DCP_V14_FORMAT_BGRA;
    else
        return false;

    u64 bytes64 = (u64)stride * (u64)height;
    if (bytes64 == 0ULL || bytes64 > 0xffffffffULL)
        return false;
    u32 bytes = (u32)bytes64;

    memset(s, 0, DCP_V14_SURFACE_SIZE);
    s[0x02] = 1U; /* opaque */
    dcp_put_le32(s + 0x03, 1U);
    dcp_put_le32(s + 0x07, 1U);
    dcp_put_le32(s + 0x0b, fourcc);
    s[0x13] = 13U;
    s[0x14] = 12U;
    dcp_put_le32(s + 0x15, stride);
    dcp_put_le16(s + 0x19, 1U);
    s[0x1b] = 1U;
    s[0x1c] = 1U;
    dcp_put_le32(s + 0x21, width);
    dcp_put_le32(s + 0x25, height);
    dcp_put_le32(s + 0x29, bytes);
    dcp_put_le32(s + 0x35, 1U);
    dcp_put_le64(s + 0x51, 1ULL);
    dcp_put_le32(s + 0x59, width);
    dcp_put_le32(s + 0x5d, height);
    dcp_put_le32(s + 0x69, stride);
    dcp_put_le32(s + 0x6d, bytes);
    dcp_put_le16(s + 0x71, 4U);
    s[0x73] = 1U;
    s[0x74] = 1U;
    dcp_put_le64(s + 0x149, 1ULL);
    return true;
}

static void dcp_put_rect(u8 *r, u32 x, u32 y, u32 w, u32 h)
{
    dcp_put_le32(r + 0U, x);
    dcp_put_le32(r + 4U, y);
    dcp_put_le32(r + 8U, w);
    dcp_put_le32(r + 12U, h);
}

void hv_csm_dcp_v14_encode_swap(u8 swap[DCP_V14_SWAP_SIZE], u32 swap_id,
                                const u8 surface[DCP_V14_SURFACE_SIZE], u64 fb_iova, u32 width,
                                u32 height)
{
    memset(swap, 0, DCP_V14_SWAP_SIZE);

    /* Constant 120 in timestamp slots 0, 1, 6 (NEVER CNTPCT_EL0!). */
    dcp_put_le64(swap + DCP_V14_SWAP_TIMESTAMP(0U), DCP_V14_SWAP_TIMESTAMP_VALUE);
    dcp_put_le64(swap + DCP_V14_SWAP_TIMESTAMP(1U), DCP_V14_SWAP_TIMESTAMP_VALUE);
    dcp_put_le64(swap + DCP_V14_SWAP_TIMESTAMP(6U), DCP_V14_SWAP_TIMESTAMP_VALUE);

    dcp_put_le32(swap + DCP_V14_SWAP_ID_OFF, swap_id);
    dcp_put_le32(swap + DCP_V14_SWAP_ENABLED_OFF, DCP_V14_SWAP_ENABLED_VAL);
    dcp_put_le32(swap + DCP_V14_SWAP_COMPLETED_OFF, DCP_V14_SWAP_COMPLETED_VAL);
    dcp_put_le32(swap + DCP_V14_SWAP_BACKGROUND_OFF, DCP_V14_SWAP_BACKGROUND_VAL);

    memset(swap + DCP_V14_SWAP_SURF_NULL(0U), 1, DCP_V14_SWAP_SURF_NULL_COUNT);
    swap[0x1b56] = 1U;
    swap[0x1b57] = 1U;

    if (surface) {
        memcpy(swap + DCP_V14_SWAP_SURFACE(0U), surface, DCP_V14_SURFACE_SIZE);
        dcp_put_le64(swap + DCP_V14_SWAP_IOVA(0U), fb_iova);
        dcp_put_le32(swap + DCP_V14_SWAP_SURF_ID(0U), 1U);
        dcp_put_rect(swap + DCP_V14_SWAP_SRC(0U), 0U, 0U, width, height);
        dcp_put_rect(swap + DCP_V14_SWAP_DST(0U), 0U, 0U, width, height);
        swap[DCP_V14_SWAP_SURF_NULL(0U)] = 0U;
    }
}

static void dcp_fail(int err)
{
    if (err >= 0)
        err = -EIO;
    if (!dcp_st.failed) {
        dcp_st.failed = true;
        dcp_st.latched_err = err;
    }
    dcp_st.ev_head = 0U;
    dcp_st.ev_count = 0U;
    dcp_st.swap_inflight = false;
}

static int dcp_stream_layout(u8 stream, bool remote, u32 *local_off, u32 *remote_off)
{
    if (stream >= DCP_V14_LINK_STREAMS_PER_SIDE)
        return -EINVAL;
    u32 stream_off = (u32)stream * DCP_V14_LINK_STREAM_SIZE;
    if (remote) {
        *local_off = DCP_V14_LINK_HALF_SIZE + stream_off;
        *remote_off = DCP_V14_LINK_SIDE_SIZE + stream_off;
    } else {
        *local_off = stream_off;
        *remote_off = DCP_V14_LINK_SIDE_SIZE + DCP_V14_LINK_HALF_SIZE + stream_off;
    }
    return 0;
}

static bool dcp_evq_push(const struct dcp_v14_event *ev)
{
    if (dcp_st.ev_count >= DCP_V14_MAX_EVENTS) {
        dcp_fail(-EOVERFLOW);
        return false;
    }
    u32 idx = (dcp_st.ev_head + dcp_st.ev_count) % DCP_V14_MAX_EVENTS;
    dcp_st.evq[idx] = *ev;
    dcp_st.ev_count++;
    return true;
}

static bool dcp_evq_pop(struct dcp_v14_event *out)
{
    if (!dcp_st.ev_count)
        return false;
    *out = dcp_st.evq[dcp_st.ev_head];
    dcp_st.ev_head = (dcp_st.ev_head + 1U) % DCP_V14_MAX_EVENTS;
    dcp_st.ev_count--;
    return true;
}

static void dcp_link_ingest_msg(u64 msg)
{
    if (dcp_st.failed || !dcp_st.link_enabled || !dcp_st.rpc) {
        dcp_fail(-EIO);
        return;
    }

    if ((msg & 3ULL) != DCP_V14_LINK_MSG_RPC) {
        dcp_fail(-EPROTO);
        return;
    }

    u8 stream = (u8)FIELD_GET(DCP_V14_MSG_STREAM, msg);
    bool remote = (msg & DCP_V14_MSG_REMOTE) != 0ULL;
    u32 local_off = 0, remote_off = 0;

    if (msg & BIT(6)) {
        /* Reply to the innermost active AP->DCP call. */
        int nested = dcp_st.calls[1].active ? 1 : 0;
        if (stream != 0U || !dcp_st.calls[nested].active || dcp_st.calls[nested].remote != remote ||
            dcp_stream_layout(0U, remote, &local_off, &remote_off) < 0) {
            dcp_fail(-EPROTO);
            return;
        }
        u32 pkt_off = local_off + dcp_st.calls[nested].offset;
        u32 pkt_sz = dcp_st.calls[nested].size;
        if (dcp_st.io->dma_inval)
            dcp_st.io->dma_inval(dcp_st.io->ctx, dcp_st.rpc + pkt_off, pkt_sz);

        u32 hdr_call = dcp_get_le32(dcp_st.rpc + pkt_off);
        u32 hdr_in = dcp_get_le32(dcp_st.rpc + pkt_off + 4U);
        u32 hdr_out = dcp_get_le32(dcp_st.rpc + pkt_off + 8U);
        if (hdr_call != dcp_st.calls[nested].hdr.call ||
            hdr_in != dcp_st.calls[nested].hdr.input_size ||
            hdr_out != dcp_st.calls[nested].hdr.output_size) {
            dcp_fail(-EPROTO);
            return;
        }

        dcp_st.calls[nested].active = false;
        struct dcp_v14_event ev = {
            .is_reply = true,
            .message = msg,
            .offset = pkt_off,
            .size = pkt_sz,
            .remote = remote,
            .stream = 0U,
        };
        (void)dcp_evq_push(&ev);
        return;
    }

    /* DCP->AP callback request. */
    if (dcp_st.callback_count >= DCP_V14_MAX_CALLBACKS ||
        dcp_stream_layout(stream, remote, &local_off, &remote_off) < 0) {
        dcp_fail(-EPROTO);
        return;
    }

    u32 offset = (u32)FIELD_GET(DCP_V14_MSG_OFFSET, msg);
    u32 total = (u32)FIELD_GET(DCP_V14_MSG_SIZE, msg);
    if (offset > DCP_V14_LINK_STREAM_SIZE || total > DCP_V14_LINK_STREAM_SIZE - offset ||
        total < 12U) {
        dcp_fail(-EMSGSIZE);
        return;
    }

    u32 pkt_off = remote_off + offset;
    if (dcp_st.io->dma_inval)
        dcp_st.io->dma_inval(dcp_st.io->ctx, dcp_st.rpc + pkt_off, total);

    u32 call = dcp_get_le32(dcp_st.rpc + pkt_off);
    u32 in_sz = dcp_get_le32(dcp_st.rpc + pkt_off + 4U);
    u32 out_sz = dcp_get_le32(dcp_st.rpc + pkt_off + 8U);
    if (in_sz > total - 12U || out_sz != total - 12U - in_sz || (call >> 24) != (u32)'D') {
        dcp_fail(-EPROTO);
        return;
    }

    dcp_st.callbacks[dcp_st.callback_count++] = (struct dcp_v14_cb_slot){
        .message = msg,
        .call = call,
        .offset = pkt_off + 12U + in_sz,
        .output_size = out_sz,
    };
    struct dcp_v14_event ev = {
        .is_reply = false,
        .message = msg,
        .offset = pkt_off,
        .size = total,
        .remote = remote,
        .stream = stream,
    };
    (void)dcp_evq_push(&ev);
}

static int dcp_rx_drain_wire(void)
{
    for (u32 i = 0; i < 64U; i++) {
        if (dcp_st.failed)
            return dcp_st.latched_err;
        u8 ep = 0;
        u64 msg = 0;
        int r = dcp_st.io->rtkit_recv(dcp_st.io->ctx, &ep, &msg);
        if (r < 0) {
            dcp_fail(r);
            return dcp_st.latched_err;
        }
        if (r == 0)
            return 0;
        if (ep != DCP_V14_LINK_EP)
            continue;
        dcp_link_ingest_msg(msg);
    }
    return dcp_st.failed ? dcp_st.latched_err : 0;
}

static int dcp_link_reply_callback(u64 message, const void *output, u32 size)
{
    if (!dcp_st.link_enabled || dcp_st.failed)
        return -EIO;

    u32 idx = dcp_st.callback_count;
    while (idx > 0U && dcp_st.callbacks[idx - 1U].message != message)
        idx--;
    if (idx == 0U || dcp_st.callbacks[idx - 1U].output_size != size) {
        dcp_fail(-EPROTO);
        return -EPROTO;
    }
    idx--;

    if (size > 0U) {
        u8 *dst = dcp_st.rpc + dcp_st.callbacks[idx].offset;
        memcpy(dst, output, size);
        if (dcp_st.io->dma_clean)
            dcp_st.io->dma_clean(dcp_st.io->ctx, dst, size);
    } else if (dcp_st.io->dma_clean) {
        dcp_st.io->dma_clean(dcp_st.io->ctx, dcp_st.rpc + dcp_st.callbacks[idx].offset, 0U);
    }

    u64 reply_word =
        (message & (DCP_V14_MSG_VER | DCP_V14_REPLY_MASK)) | DCP_V14_LINK_MSG_RPC_REPLY;
    int ret = dcp_st.io->rtkit_send(dcp_st.io->ctx, DCP_V14_LINK_EP, reply_word);
    if (ret < 0) {
        dcp_fail(ret);
        return ret;
    }

    dcp_st.callback_count--;
    for (u32 j = idx; j < dcp_st.callback_count; j++)
        dcp_st.callbacks[j] = dcp_st.callbacks[j + 1U];
    return 0;
}

/* Forward declaration for nested A* calls inside D* callbacks. */
static int dcp_link_call(u32 tag, const void *in, u32 in_size, void *out, u32 out_size);

static int dcp_simple_call(u32 tag, bool send_one, bool expect_reply, u32 expected_val)
{
    u8 one_buf[4];
    u8 res_buf[4] = {0};
    dcp_put_le32(one_buf, 1U);

    int ret = dcp_link_call(tag, send_one ? one_buf : NULL, send_one ? 4U : 0U,
                            expect_reply ? res_buf : NULL, expect_reply ? 4U : 0U);
    if (ret < 0)
        return ret;
    if (expect_reply && dcp_get_le32(res_buf) != expected_val)
        return -EPROTO;
    return 0;
}

static struct dcp_v14_prop *dcp_prop_lookup(u32 service, const u8 *key, bool create, int *err_out)
{
    *err_out = 0;
    if (!dcp_has_nul(key, 64U)) {
        *err_out = -EINVAL;
        return NULL;
    }
    for (u32 i = 0; i < dcp_st.prop_count; i++) {
        if (dcp_st.props[i].service == service &&
            strcmp(dcp_st.props[i].key, (const char *)key) == 0)
            return &dcp_st.props[i];
    }
    if (!create)
        return NULL;
    if (dcp_st.prop_count >= DCP_V14_MAX_PROPERTIES) {
        *err_out = -ENOSPC;
        return NULL;
    }
    struct dcp_v14_prop *p = &dcp_st.props[dcp_st.prop_count++];
    memset(p, 0, sizeof(*p));
    p->service = service;
    strncpy(p->key, (const char *)key, sizeof(p->key) - 1U);
    return p;
}

static int dcp_raw_prop_store(u32 service, const u8 *key, const void *data, u32 size)
{
    if (!dcp_st.raw_pool || !dcp_has_nul(key, 64U) || size > DCP_V14_MAX_RAW_SIZE)
        return -EINVAL;

    for (u32 i = 0; i < dcp_st.raw_count; i++) {
        if (dcp_st.raw_props[i].service == service &&
            strcmp(dcp_st.raw_props[i].key, (const char *)key) == 0) {
            if (size <= dcp_st.raw_props[i].size) {
                if (size > 0U)
                    memcpy(dcp_st.raw_pool + dcp_st.raw_props[i].data_off, data, size);
                dcp_st.raw_props[i].size = size;
                return 0;
            }
            if (size > DCP_V14_MAX_RAW_BYTES - dcp_st.raw_pool_used)
                return -ENOSPC;
            u32 off = dcp_st.raw_pool_used;
            if (size > 0U)
                memcpy(dcp_st.raw_pool + off, data, size);
            dcp_st.raw_pool_used += size;
            dcp_st.raw_props[i].data_off = off;
            dcp_st.raw_props[i].size = size;
            return 0;
        }
    }

    if (dcp_st.raw_count >= DCP_V14_MAX_RAW || size > DCP_V14_MAX_RAW_BYTES - dcp_st.raw_pool_used)
        return -ENOSPC;

    struct dcp_v14_raw_prop *r = &dcp_st.raw_props[dcp_st.raw_count++];
    memset(r, 0, sizeof(*r));
    r->service = service;
    strncpy(r->key, (const char *)key, sizeof(r->key) - 1U);
    r->data_off = dcp_st.raw_pool_used;
    r->size = size;
    if (size > 0U)
        memcpy(dcp_st.raw_pool + r->data_off, data, size);
    dcp_st.raw_pool_used += size;
    return 0;
}

static int dcp_cb_d451_alloc(const u8 *in, u8 *out)
{
    u32 flags = dcp_get_le32(in + 0U);
    u64 req_size = dcp_get_le64(in + 4U);
    u32 alignment = dcp_get_le32(in + 12U);

    if (flags != 0x703U || !dcp_is_pow2(alignment) || alignment > SZ_16K || in[16] || in[17] ||
        in[18])
        return -EINVAL;
    if (!req_size || req_size > DCP_V14_MAX_BUFFER_SIZE)
        return -EINVAL;

    size_t size = (size_t)((req_size + (SZ_16K - 1U)) & ~(u64)(SZ_16K - 1U));
    if (dcp_st.buffer_count >= DCP_V14_MAX_BUFFERS ||
        size > DCP_V14_MAX_TOTAL_BYTES - dcp_st.buffer_bytes)
        return -ENOSPC;

    void *cpu = NULL;
    u64 phys = 0, iova = 0;
    int ret = dcp_st.io->dcp_dma_alloc(dcp_st.io->ctx, size, &cpu, &phys, &iova);
    if (ret < 0 || !cpu || !phys || !iova)
        return ret < 0 ? ret : -ENOMEM;

    if (((phys | iova) & ((u64)alignment - 1ULL)) != 0ULL)
        return -EINVAL;

    memset(cpu, 0, size);
    if (dcp_st.io->dma_clean)
        dcp_st.io->dma_clean(dcp_st.io->ctx, cpu, size);

    struct dcp_v14_buffer *buf = &dcp_st.buffers[dcp_st.buffer_count];
    *buf = (struct dcp_v14_buffer){
        .cpu = cpu,
        .phys = phys,
        .iova = iova,
        .size = size,
        .piodma_mapped = false,
        .retired = false,
    };
    dcp_st.buffer_bytes += size;
    u32 id = ++dcp_st.buffer_count; /* 1-based ID */

    dcp_put_le64(out + 0U, buf->phys);
    dcp_put_le64(out + 8U, buf->iova);
    dcp_put_le64(out + 16U, (u64)buf->size);
    dcp_put_le32(out + 24U, id);
    return 0;
}

static int dcp_cb_d201_map_piodma(const u8 *in, u8 *out)
{
    u64 id = dcp_get_le64(in + 0U);
    u32 mode = dcp_get_le32(in + 8U);

    if (!id || id > dcp_st.buffer_count || mode != 1U)
        return -EINVAL;

    struct dcp_v14_buffer *buf = &dcp_st.buffers[id - 1U];
    if (buf->retired)
        return -EINVAL;

    if (!buf->piodma_mapped) {
        int ret = dcp_st.io->piodma_map_verify(dcp_st.io->ctx, buf->iova, buf->phys, buf->size);
        if (ret < 0)
            return ret;
        buf->piodma_mapped = true;
    }

    dcp_put_le64(out + 0U, 0ULL);
    dcp_put_le64(out + 8U, buf->iova);
    dcp_put_le32(out + 16U, 0U);
    return 0;
}

static void dcp_record_swap_complete(u32 completed_id)
{
    if (!dcp_st.swap_inflight || completed_id != dcp_st.inflight_swap_id)
        return;

    u64 now = dcp_st.io->now_us(dcp_st.io->ctx);
    u64 elapsed = (now >= dcp_st.swap_submit_us) ? (now - dcp_st.swap_submit_us) : 0ULL;
    u32 elapsed32 = (elapsed > 0xffffffffULL) ? 0xffffffffU : (u32)elapsed;

    dcp_st.swap_inflight = false;
    dcp_st.swaps_completed++;
    dcp_st.last_swap_us = elapsed32;
    if (elapsed32 > dcp_st.max_swap_us)
        dcp_st.max_swap_us = elapsed32;
}

static int dcp_dispatch_callback(u32 tag, const u8 *in, u32 in_size, u8 *out, u32 out_size)
{
#define SHAPE(i, o) (in_size == (i) && out_size == (o))

    if (tag == DCP_V14_TAG('D', 589) && SHAPE(DCP_V14_D589_IN_SIZE, 0U)) {
        dcp_record_swap_complete(dcp_get_le32(in));
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 208) && SHAPE(4U, 0U)) {
        dcp_st.backlight_factor = dcp_get_le32(in);
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 209) && SHAPE(0U, 8U)) {
        dcp_put_le64(out, dcp_st.io->now_us(dcp_st.io->ctx) / 1000ULL);
        return 0;
    }
    if ((tag == DCP_V14_TAG('D', 596) && SHAPE(0U, 4U)) ||
        (tag == DCP_V14_TAG('D', 582) && SHAPE(8U, 4U)))
        return 0;
    if ((tag == DCP_V14_TAG('D', 115) && SHAPE(16U, 8U)) ||
        (tag == DCP_V14_TAG('D', 116) && SHAPE(16U, 4U))) {
        if (in[12] > 1U)
            return -EINVAL;
        if (tag == DCP_V14_TAG('D', 115))
            out[4] = 1U;
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 114) && SHAPE(4164U, 4100U)) {
        if (!dcp_has_nul(in, 64U) || in[4160] > 1U || (!in[4160] && in[64] != (u8)'d'))
            return -EINVAL;
        if (!in[4160])
            memcpy(out, in + 64U, 4096U);
        dcp_put_le32(out + 4096U, 0U);
        return 0;
    }
    if ((tag == DCP_V14_TAG('D', 588) && SHAPE(8U, 0U)) ||
        (tag == DCP_V14_TAG('D', 598) && SHAPE(0U, 0U)))
        return 0;
    if (tag == DCP_V14_TAG('D', 599) && SHAPE(0U, 0U))
        return dcp_simple_call(DCP_V14_TAG('A', 410), false, true, 1U);
    if ((tag == DCP_V14_TAG('D', 108) || tag == DCP_V14_TAG('D', 109) ||
         tag == DCP_V14_TAG('D', 110) || tag == DCP_V14_TAG('D', 111) ||
         tag == DCP_V14_TAG('D', 112) || tag == DCP_V14_TAG('D', 113) ||
         tag == DCP_V14_TAG('D', 0) || tag == DCP_V14_TAG('D', 1)) &&
        SHAPE(0U, 4U)) {
        out[0] = 1U;
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 576) && SHAPE(88U, 76U)) {
        if (!(in[84] & 1U))
            memcpy(out, in + 8U, 76U);
        return 0;
    }
    if ((tag == DCP_V14_TAG('D', 577) && SHAPE(4U, 0U)) ||
        (tag == DCP_V14_TAG('D', 300) && SHAPE(16U, 0U)))
        return 0;
    if (tag == DCP_V14_TAG('D', 127) && SHAPE(4U, 4U)) {
        u32 count = dcp_get_le32(in);
        if (!dcp_st.chunk_buf || dcp_st.chunk_active || !count || count > DCP_V14_MAX_RAW_SIZE + 1U)
            return -EINVAL;
        dcp_st.chunk_active = true;
        dcp_st.chunk_size = count - 1U;
        dcp_st.chunk_offset = 0U;
        if (dcp_st.chunk_size > 0U)
            memset(dcp_st.chunk_buf, 0, dcp_st.chunk_size);
        out[0] = 1U;
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 128) && SHAPE(0x1008U, 4U)) {
        u32 offset = dcp_get_le32(in + 0x1000U);
        u32 count = dcp_get_le32(in + 0x1004U);
        if (!dcp_st.chunk_buf || !dcp_st.chunk_active || offset != dcp_st.chunk_offset ||
            count > 4096U || offset > dcp_st.chunk_size || count > dcp_st.chunk_size - offset)
            return -EINVAL;
        if (count > 0U)
            memcpy(dcp_st.chunk_buf + offset, in, count);
        dcp_st.chunk_offset += count;
        out[0] = 1U;
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 129) && SHAPE(64U, 4U)) {
        if (!dcp_st.chunk_buf || !dcp_st.chunk_active || dcp_st.chunk_offset != dcp_st.chunk_size ||
            !dcp_has_nul(in, 64U)) {
            dcp_st.chunk_active = false;
            return -EINVAL;
        }
        int ret = dcp_raw_prop_store(0U, in, dcp_st.chunk_buf, dcp_st.chunk_size);
        dcp_st.chunk_active = false;
        if (ret < 0)
            return ret;
        out[0] = 1U;
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 408) && SHAPE(8U, 8U)) {
        u32 idx = dcp_get_le32(in + 4U);
        if (memcmp(in, "VORP", 4U) != 0 || idx > 1U)
            return -EINVAL;
        dcp_put_le64(out, idx ? 0ULL : dcp_st.probe_info.disp_clock_hz);
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 125) && SHAPE(100U, 36U)) {
        u32 count = dcp_get_le32(in + 64U);
        if (count > 8U)
            return -EINVAL;
        memcpy(out, in + 68U, (size_t)count * 4U);
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 6) && SHAPE(60U, 56U)) {
        if (!(in[56] & 1U))
            memcpy(out, in, 56U);
        return 0;
    }
    if ((tag == DCP_V14_TAG('D', 122) || tag == DCP_V14_TAG('D', 123)) && SHAPE(0U, 4U))
        return 0;
    if (tag == DCP_V14_TAG('D', 121) && SHAPE(0U, 4U)) {
        static const struct {
            u32 tag;
            bool send_one;
            bool expect_reply;
            u32 expected;
        } seq[] = {
            {DCP_V14_TAG('A', 444), false, true, 1U}, {DCP_V14_TAG('A', 29), false, false, 0U},
            {DCP_V14_TAG('A', 466), true, false, 0U}, {DCP_V14_TAG('A', 0), true, true, 1U},
            {DCP_V14_TAG('A', 463), false, true, 1U},
        };
        for (size_t i = 0; i < ARRAY_SIZE(seq); i++) {
            int ret =
                dcp_simple_call(seq[i].tag, seq[i].send_one, seq[i].expect_reply, seq[i].expected);
            if (ret < 0)
                return ret;
        }
        out[0] = 1U;
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 101) && SHAPE(0U, 4U)) {
        dcp_put_le32(out, dcp_st.probe_info.fb_stride);
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 3) && SHAPE(4U, 60U)) {
        dcp_put_le32(out + 56U, 1U);
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 451) && SHAPE(20U, 28U))
        return dcp_cb_d451_alloc(in, out);
    if (tag == DCP_V14_TAG('D', 201) && SHAPE(12U, 20U))
        return dcp_cb_d201_map_piodma(in, out);
    if (tag == DCP_V14_TAG('D', 454) && SHAPE(4U, 4U)) {
        u32 id = dcp_get_le32(in);
        if (!id || id > dcp_st.buffer_count || dcp_st.buffers[id - 1U].retired)
            return -EINVAL;
        /* Permanent retention invariant: mark retired only, never free or unmap. */
        dcp_st.buffers[id - 1U].retired = true;
        out[0] = 1U;
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 400) && SHAPE(76U, 0xc04U)) {
        u32 service = dcp_get_le32(in);
        u32 count = dcp_get_le32(in + 68U);
        if (count > 0xc00U || (in[72] & 1U) || !dcp_has_nul(in + 4U, 64U))
            return -EINVAL;
        for (u32 i = 0; i < dcp_st.raw_count; i++) {
            struct dcp_v14_raw_prop *r = &dcp_st.raw_props[i];
            if (r->service != service || strcmp(r->key, (const char *)(in + 4U)) != 0)
                continue;
            if (r->size > count)
                return -ENOSPC;
            if (r->size > 0U && dcp_st.raw_pool)
                memcpy(out, dcp_st.raw_pool + r->data_off, r->size);
            dcp_put_le32(out + 0xc00U, r->size);
            break;
        }
        return 0;
    }
    if (tag == DCP_V14_TAG('D', 401) && SHAPE(80U, 12U)) {
        if (memcmp(in, "SUMP", 4U) == 0 &&
            strncmp((const char *)(in + 4U), "Temperature", 64U) == 0) {
            dcp_put_le64(out, 3029ULL);
            out[8] = 1U;
            return 0;
        }
        int err = 0;
        struct dcp_v14_prop *p = dcp_prop_lookup(dcp_get_le32(in), in + 4U, false, &err);
        if (err < 0)
            return err;
        if (p) {
            dcp_put_le64(out, p->value);
            out[8] = 1U;
        }
        return 0;
    }
    if ((tag == DCP_V14_TAG('D', 413) && SHAPE(4168U, 4U)) ||
        ((tag == DCP_V14_TAG('D', 552) || tag == DCP_V14_TAG('D', 561)) && SHAPE(4164U, 4U)) ||
        (tag == DCP_V14_TAG('D', 567) && SHAPE(128U, 4U))) {
        u32 key_off = (tag == DCP_V14_TAG('D', 413)) ? 4U : 0U;
        u32 service = key_off ? dcp_get_le32(in) : 0U;
        if (tag != DCP_V14_TAG('D', 567) && (in[key_off + 4160U] & 1U)) {
            out[0] = 1U;
            return 0;
        }
        u32 cnt = 4096U;
        if (tag == DCP_V14_TAG('D', 567)) {
            cnt = 0U;
            while (cnt < 64U && in[64U + cnt] != 0U)
                cnt++;
        }
        int ret = dcp_raw_prop_store(service, in + key_off, in + key_off + 64U, cnt);
        if (ret == 0)
            out[0] = 1U;
        return ret;
    }
    if ((tag == DCP_V14_TAG('D', 563) && SHAPE(76U, 4U)) ||
        (tag == DCP_V14_TAG('D', 565) && SHAPE(72U, 4U)) ||
        (tag == DCP_V14_TAG('D', 414) && SHAPE(80U, 4U)) ||
        (tag == DCP_V14_TAG('D', 415) && SHAPE(76U, 4U)) ||
        ((tag == DCP_V14_TAG('D', 102) || tag == DCP_V14_TAG('D', 104)) && SHAPE(68U, 0U))) {
        u32 key_off = (tag == DCP_V14_TAG('D', 414) || tag == DCP_V14_TAG('D', 415)) ? 4U : 0U;
        u32 service = key_off ? dcp_get_le32(in) : 0U;
        u32 width = (tag == DCP_V14_TAG('D', 563) || tag == DCP_V14_TAG('D', 414)) ? 8U : 4U;
        if (out_size && (in[key_off + 64U + width] & 1U)) {
            out[0] = 1U;
            return 0;
        }
        int err = 0;
        struct dcp_v14_prop *p = dcp_prop_lookup(service, in + key_off, true, &err);
        if (err < 0)
            return err;
        p->value = (width == 8U) ? dcp_get_le64(in + key_off + 64U)
                                 : (u64)dcp_get_le32(in + key_off + 64U);
        if (tag == DCP_V14_TAG('D', 104))
            p->value = (u64)in[64];
        if (out_size)
            out[0] = 1U;
        return 0;
    }
    if ((tag == DCP_V14_TAG('D', 402) && SHAPE(76U, 0U)) ||
        ((tag == DCP_V14_TAG('D', 404) || tag == DCP_V14_TAG('D', 406) ||
          tag == DCP_V14_TAG('D', 407)) &&
         SHAPE(72U, 0U)))
        return 0;
    if (tag == DCP_V14_TAG('D', 107) && SHAPE(64U, 0U)) {
        int err = 0;
        struct dcp_v14_prop *p = dcp_prop_lookup(0U, in, false, &err);
        if (err < 0)
            return err;
        if (p) {
            *p = dcp_st.props[--dcp_st.prop_count];
            memset(&dcp_st.props[dcp_st.prop_count], 0, sizeof(*p));
        }
        return 0;
    }
    if ((tag == DCP_V14_TAG('D', 206) || tag == DCP_V14_TAG('D', 207)) && SHAPE(0U, 4U)) {
        u32 a_tag = (tag == DCP_V14_TAG('D', 206)) ? DCP_V14_TAG('A', 131) : DCP_V14_TAG('A', 132);
        int ret = dcp_simple_call(a_tag, false, true, 0U);
        if (ret == 0)
            out[0] = 1U;
        return ret;
    }
    if (tag == DCP_V14_TAG('D', 100) && SHAPE(0U, 0U)) {
        u8 res[4] = {0};
        return dcp_link_call(DCP_V14_TAG('A', 374), NULL, 0U, res, sizeof(res));
    }

#undef SHAPE
    return -EOPNOTSUPP;
}

static int dcp_handle_cb_event(const struct dcp_v14_event *ev)
{
    if (ev->is_reply || ev->size < 12U || dcp_st.callback_depth >= DCP_V14_MAX_CALLBACKS) {
        dcp_fail(-EPROTO);
        return -EPROTO;
    }

    const u8 *pkt = dcp_st.rpc + ev->offset;
    u32 tag = dcp_get_le32(pkt);
    u32 in_sz = dcp_get_le32(pkt + 4U);
    u32 out_sz = dcp_get_le32(pkt + 8U);
    if (in_sz > ev->size - 12U || out_sz != ev->size - 12U - in_sz ||
        out_sz > DCP_V14_LINK_STREAM_SIZE) {
        dcp_fail(-EPROTO);
        return -EPROTO;
    }

    /*
     * Use stack buffer for small replies (re-entrant across nested callbacks)
     * and pre-allocated scratch only for oversized (>512 B) replies such as D114/D400.
     */
    u8 small_out[512];
    u8 *out_buf = (out_sz <= sizeof(small_out)) ? small_out : dcp_st.cb_out_scratch;
    if (!out_buf) {
        dcp_fail(-ENOMEM);
        return -ENOMEM;
    }
    if (out_sz > 0U)
        memset(out_buf, 0, out_sz);

    dcp_st.handling[dcp_st.callback_depth++] = ev->message;
    int ret = dcp_dispatch_callback(tag, pkt + 12U, in_sz, out_buf, out_sz);
    dcp_st.callback_depth--;
    if (ret < 0) {
        dcp_fail(ret);
        return ret;
    }

    return dcp_link_reply_callback(ev->message, out_buf, out_sz);
}

static int dcp_drain_callbacks(void)
{
    for (u32 iter = 0; iter < 64U; iter++) {
        int ret = dcp_rx_drain_wire();
        if (ret < 0)
            return ret;
        struct dcp_v14_event ev;
        if (!dcp_evq_pop(&ev))
            return 0;
        if (ev.is_reply) {
            dcp_fail(-EPROTO);
            return -EPROTO;
        }
        ret = dcp_handle_cb_event(&ev);
        if (ret < 0)
            return ret;
    }
    return 0;
}

static int dcp_link_call(u32 tag, const void *in, u32 in_size, void *out, u32 out_size)
{
    if (!dcp_st.link_enabled || dcp_st.failed)
        return dcp_st.failed ? dcp_st.latched_err : -EIO;

    bool nested = dcp_st.callback_depth > 0U;
    if (dcp_st.calls[nested ? 1 : 0].active || (nested && !dcp_st.callback_count) ||
        (!nested && dcp_st.callback_count)) {
        dcp_fail(-EBUSY);
        return -EBUSY;
    }

    bool remote = false;
    u32 offset = 0U;
    if (nested) {
        u64 parent = dcp_st.handling[dcp_st.callback_depth - 1U];
        if (FIELD_GET(DCP_V14_MSG_STREAM, parent) != 0ULL) {
            dcp_fail(-EOPNOTSUPP);
            return -EOPNOTSUPP;
        }
        remote = (parent & DCP_V14_MSG_REMOTE) != 0ULL;
        if (dcp_st.calls[0].active && dcp_st.calls[0].remote == remote) {
            u32 aligned = (dcp_st.calls[0].size + (DCP_V14_LINK_ALIGNMENT - 1U)) &
                          ~(DCP_V14_LINK_ALIGNMENT - 1U);
            offset = aligned;
        }
    }

    if (in_size > DCP_V14_LINK_STREAM_SIZE || out_size > DCP_V14_LINK_STREAM_SIZE ||
        in_size + out_size > DCP_V14_LINK_STREAM_SIZE - 12U) {
        dcp_fail(-EMSGSIZE);
        return -EMSGSIZE;
    }
    u32 total = 12U + in_size + out_size;
    if (offset > DCP_V14_LINK_STREAM_SIZE || total > DCP_V14_LINK_STREAM_SIZE - offset) {
        dcp_fail(-EMSGSIZE);
        return -EMSGSIZE;
    }

    u32 local_off = 0U, remote_off = 0U;
    if (dcp_stream_layout(0U, remote, &local_off, &remote_off) < 0) {
        dcp_fail(-EINVAL);
        return -EINVAL;
    }

    u8 *pkt = dcp_st.rpc + local_off + offset;
    dcp_put_le32(pkt + 0U, tag);
    dcp_put_le32(pkt + 4U, in_size);
    dcp_put_le32(pkt + 8U, out_size);
    if (in_size > 0U && in)
        memcpy(pkt + 12U, in, in_size);
    if (out_size > 0U)
        memset(pkt + 12U + in_size, 0, out_size);
    if (dcp_st.io->dma_clean)
        dcp_st.io->dma_clean(dcp_st.io->ctx, pkt, total);

    dcp_st.calls[nested ? 1 : 0] = (struct dcp_v14_call_slot){
        .active = true,
        .remote = remote,
        .offset = offset,
        .size = total,
        .hdr = {.call = tag, .input_size = in_size, .output_size = out_size},
    };

    u64 tx_msg = DCP_V14_LINK_MSG_RPC | FIELD_PREP(DCP_V14_MSG_OFFSET, offset) |
                 FIELD_PREP(DCP_V14_MSG_SIZE, total) | (remote ? DCP_V14_MSG_REMOTE : 0ULL);
    int ret = dcp_st.io->rtkit_send(dcp_st.io->ctx, DCP_V14_LINK_EP, tx_msg);
    if (ret < 0) {
        dcp_fail(ret);
        return ret;
    }

    u64 expected_reply = DCP_V14_LINK_MSG_RPC_REPLY | (remote ? DCP_V14_MSG_REMOTE : 0ULL);
    u64 t0 = dcp_st.io->now_us(dcp_st.io->ctx);
    for (;;) {
        ret = dcp_rx_drain_wire();
        if (ret < 0)
            return ret;

        struct dcp_v14_event ev;
        if (dcp_evq_pop(&ev)) {
            if (ev.is_reply) {
                if (ev.message != expected_reply || ev.size != total) {
                    dcp_fail(-EPROTO);
                    return -EPROTO;
                }
                if (out_size > 0U && out)
                    memcpy(out, dcp_st.rpc + ev.offset + 12U + in_size, out_size);
                return 0;
            }
            ret = dcp_handle_cb_event(&ev);
            if (ret < 0)
                return ret;
            continue;
        }

        if (dcp_st.io->pet_wdt)
            dcp_st.io->pet_wdt(dcp_st.io->ctx);
        if (dcp_st.io->now_us(dcp_st.io->ctx) - t0 >= DCP_V14_LINK_CALL_TIMEOUT_US) {
            dcp_fail(-ETIMEDOUT);
            return -ETIMEDOUT;
        }
        dcp_st.io->udelay(dcp_st.io->ctx, 50U);
    }
}

static int dcp_link_start(void)
{
    void *rpc_cpu = NULL;
    u64 rpc_phys = 0, rpc_dva = 0;

    int ret = dcp_st.io->dcp_dma_alloc(dcp_st.io->ctx, DCP_V14_LINK_RPC_SIZE, &rpc_cpu, &rpc_phys,
                                       &rpc_dva);
    if (ret < 0 || !rpc_cpu || !rpc_dva || (rpc_dva & ~0xffffffffffffULL))
        return ret < 0 ? ret : -ERANGE;

    dcp_st.rpc = (u8 *)rpc_cpu;
    dcp_st.rpc_phys = rpc_phys;
    dcp_st.rpc_dva = rpc_dva;

    memset(dcp_st.rpc, 0, DCP_V14_LINK_RPC_SIZE);
    dcp_put_le64(dcp_st.rpc + 0U, 0ULL);                    /* shared_dva */
    dcp_put_le32(dcp_st.rpc + 8U, 0U);                      /* flags */
    dcp_put_le32(dcp_st.rpc + 12U, DCP_V14_LINK_ALIGNMENT); /* version = 64 */
    if (dcp_st.io->dma_clean)
        dcp_st.io->dma_clean(dcp_st.io->ctx, dcp_st.rpc, DCP_V14_LINK_RPC_SIZE);

    ret = dcp_st.io->rtkit_start_ep(dcp_st.io->ctx, DCP_V14_LINK_EP);
    if (ret < 0)
        return ret;

    u64 init_msg = (rpc_dva << 16) | DCP_V14_LINK_MSG_INIT;
    ret = dcp_st.io->rtkit_send(dcp_st.io->ctx, DCP_V14_LINK_EP, init_msg);
    if (ret < 0)
        return ret;

    u64 t0 = dcp_st.io->now_us(dcp_st.io->ctx);
    for (;;) {
        u8 ep = 0;
        u64 msg = 0;
        int r = dcp_st.io->rtkit_recv(dcp_st.io->ctx, &ep, &msg);
        if (r < 0)
            return r;
        if (r == 1 && ep == DCP_V14_LINK_EP) {
            if ((msg & 3ULL) == DCP_V14_LINK_MSG_FW_INIT)
                continue;
            if (msg != DCP_V14_LINK_READY_WORD)
                return -EPROTO;
            dcp_st.link_enabled = true;
            return 0;
        }
        if (dcp_st.io->pet_wdt)
            dcp_st.io->pet_wdt(dcp_st.io->ctx);
        if (dcp_st.io->now_us(dcp_st.io->ctx) - t0 >= DCP_V14_LINK_READY_TIMEOUT_US)
            return -ETIMEDOUT;
        dcp_st.io->udelay(dcp_st.io->ctx, 100U);
    }
}

static bool dcp_probe_info_valid(const struct hv_csm_dcp_v14_probe_info *info,
                                 const struct hv_csm_dcp_v14_soc **soc_out)
{
    const struct hv_csm_dcp_v14_soc *soc = hv_csm_dcp_v14_soc_lookup(info->chip_id);
    if (!soc)
        return false;
    if (!info->dcp_running || !info->internal_promotion_panel)
        return false;
    if (strcmp(info->dcp_uuid, soc->dcp_uuid) != 0)
        return false;
    if (info->fb_depth != 30U && info->fb_depth != 32U)
        return false;
    if (!info->fb_phys || !info->fb_iova || !info->fb_width || !info->fb_height ||
        info->fb_width > 0xffffU || info->fb_height > 0xffffU ||
        info->fb_stride < info->fb_width * 4U || (info->fb_stride & 63U) != 0U)
        return false;
    if ((u64)info->fb_stride * (u64)info->fb_height > 0xffffffffULL)
        return false;

    *soc_out = soc;
    return true;
}

static const struct hv_csm_dcp_v14_io *dcp_get_io(void);

static bool dcp_v14_probe(void)
{
    const struct hv_csm_dcp_v14_io *io = dcp_get_io();
    if (!io || !io->probe_hw)
        return false;

    struct hv_csm_dcp_v14_probe_info info;
    memset(&info, 0, sizeof(info));
    if (io->probe_hw(io->ctx, &info) < 0)
        return false;

    const struct hv_csm_dcp_v14_soc *soc = NULL;
    if (!dcp_probe_info_valid(&info, &soc))
        return false;
    if (!info.disp_clock_hz)
        info.disp_clock_hz = soc->default_clock_rate;

    dcp_st.io = io;
    dcp_st.soc = soc;
    dcp_st.probe_info = info;
    dcp_st.probed = true;
    return true;
}

static int dcp_v14_init(struct hv_csm_display_mode *mode_out)
{
    if (dcp_st.active) {
        if (mode_out) {
            mode_out->width = dcp_st.probe_info.fb_width;
            mode_out->height = dcp_st.probe_info.fb_height;
            mode_out->refresh_hz = 120U;
        }
        return 0;
    }
    if (dcp_st.failed)
        return dcp_st.latched_err;
    if (!dcp_st.probed && !dcp_v14_probe())
        return -ENODEV;

    const struct hv_csm_dcp_v14_io *io = dcp_st.io;
    if (!io || !io->start_pmp || !io->start_rtkit || !io->rtkit_start_ep || !io->rtkit_send ||
        !io->rtkit_recv || !io->dcp_dma_alloc || !io->piodma_map_verify || !io->now_us ||
        !io->udelay)
        return -EINVAL;

    if (!hv_csm_dcp_v14_encode_surface(dcp_st.surface_record, dcp_st.probe_info.fb_stride,
                                       dcp_st.probe_info.fb_width, dcp_st.probe_info.fb_height,
                                       dcp_st.probe_info.fb_depth)) {
        dcp_fail(-EINVAL);
        return dcp_st.latched_err;
    }

    if (!dcp_st.raw_pool)
        dcp_st.raw_pool = calloc(1U, DCP_V14_MAX_RAW_BYTES);
    if (!dcp_st.chunk_buf)
        dcp_st.chunk_buf = calloc(1U, DCP_V14_MAX_RAW_SIZE);
    if (!dcp_st.cb_out_scratch)
        dcp_st.cb_out_scratch = calloc(1U, DCP_V14_LINK_STREAM_SIZE);
    if (!dcp_st.raw_pool || !dcp_st.chunk_buf || !dcp_st.cb_out_scratch) {
        dcp_fail(-ENOMEM);
        return dcp_st.latched_err;
    }

    /* 1. Start PMP (PMGR + DISP_CPU MIN floor + bootargs + PTD disp|ans seed + disp ACK). */
    int ret = io->start_pmp(io->ctx);
    if (ret < 0) {
        u64 pmp_diag = hv_csm_pmp_last_diag();
        dcp_st.latched_diag =
            pmp_diag ? pmp_diag
                     : hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 1U, 0U, (u32)(-ret));
        dcp_fail(ret);
        return dcp_st.latched_err;
    }

    /* 2. Open dart-dcp SID 5 & dart-disp0 SID 4 and wake DCP RTKit with __OS_LOG phys window. */
    dcp_st.hw_diag = 0;
    ret = io->start_rtkit(io->ctx, dcp_st.probe_info.oslog_phys, dcp_st.probe_info.oslog_size);
    if (ret < 0) {
        dcp_st.latched_diag =
            dcp_st.hw_diag
                ? dcp_st.hw_diag
                : hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 6U, 0U, (u32)(-ret));
        dcp_fail(ret);
        return dcp_st.latched_err;
    }

    /* 3. Start DCPLink EP 0x37 (0xc0000 RPC buf, version=64, INIT -> READY(64)). */
    ret = dcp_link_start();
    if (ret < 0) {
        dcp_st.latched_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 11U, 0U, (u32)(-ret));
        dcp_fail(ret);
        return dcp_st.latched_err;
    }

    /* 4. Execute A401 (start_signal) then A455 (first_client_open). NEVER call A411! */
    ret = dcp_simple_call(DCP_V14_TAG('A', 401), false, true, 1U);
    if (ret < 0) {
        dcp_st.latched_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 12U, 401U, (u32)(-ret));
        dcp_fail(ret);
        return dcp_st.latched_err;
    }
    ret = dcp_simple_call(DCP_V14_TAG('A', 455), false, false, 0U);
    if (ret < 0) {
        dcp_st.latched_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 12U, 455U, (u32)(-ret));
        dcp_fail(ret);
        return dcp_st.latched_err;
    }

    /* Drain any trailing boot callbacks cleanly. */
    ret = dcp_drain_callbacks();
    if (ret < 0) {
        dcp_st.latched_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 14U, 0U, (u32)(-ret));
        return ret;
    }

    dcp_st.active = true;
    if (mode_out) {
        mode_out->width = dcp_st.probe_info.fb_width;
        mode_out->height = dcp_st.probe_info.fb_height;
        mode_out->refresh_hz = 120U;
    }
    return 0;
}

static int dcp_check_watchdog(void)
{
    if (!dcp_st.swap_inflight)
        return 0;
    u64 now = dcp_st.io->now_us(dcp_st.io->ctx);
    if (now >= dcp_st.swap_submit_us && (now - dcp_st.swap_submit_us) >= DCP_V14_SWAP_WATCHDOG_US) {
        dcp_fail(-ETIMEDOUT);
        return -ETIMEDOUT;
    }
    return 0;
}

static int dcp_wait_inflight_bounded(u64 max_wait_us)
{
    u64 start = dcp_st.io->now_us(dcp_st.io->ctx);
    while (dcp_st.swap_inflight) {
        int ret = dcp_drain_callbacks();
        if (ret < 0)
            return ret;
        if (!dcp_st.swap_inflight)
            return 0;
        ret = dcp_check_watchdog();
        if (ret < 0)
            return ret;
        u64 now = dcp_st.io->now_us(dcp_st.io->ctx);
        if (now - start >= max_wait_us)
            return 0;
        if (dcp_st.io->pet_wdt)
            dcp_st.io->pet_wdt(dcp_st.io->ctx);
        dcp_st.io->udelay(dcp_st.io->ctx, 25U);
    }
    return 0;
}

static int dcp_v14_present(u64 flags)
{
    if (dcp_st.failed)
        return dcp_st.latched_err;
    if (!dcp_st.active)
        return -ENODEV;

    /* Always drain callbacks (D589, etc.) and enforce 500 ms swap watchdog first. */
    int ret = dcp_drain_callbacks();
    if (ret < 0)
        return ret;
    ret = dcp_check_watchdog();
    if (ret < 0)
        return ret;

    bool poll_only = (flags & HV_CSM_DISP_PRESENT_POLL_ONLY) != 0ULL;
    bool sync_wait = (flags & HV_CSM_DISP_PRESENT_SYNC_WAIT) != 0ULL;

    if (dcp_st.swap_inflight) {
        if (poll_only)
            return 1;
        if (sync_wait) {
            ret = dcp_wait_inflight_bounded(DCP_V14_SWAP_WATCHDOG_US);
            if (ret < 0)
                return ret;
            if (dcp_st.swap_inflight) {
                dcp_fail(-ETIMEDOUT);
                return -ETIMEDOUT;
            }
        } else {
            dcp_st.coalesced_count++;
            return 1;
        }
    }

    if (poll_only)
        return 0;

    /* A406: swap_start (16 zero bytes in, 8 bytes out: [swap_id, status]). */
    u8 a406_in[16] = {0};
    u8 a406_out[8] = {0};
    ret =
        dcp_link_call(DCP_V14_TAG('A', 406), a406_in, sizeof(a406_in), a406_out, sizeof(a406_out));
    if (ret < 0)
        return ret;

    u32 swap_id = dcp_get_le32(a406_out + 0U);
    u32 start_status = dcp_get_le32(a406_out + 4U);
    if (start_status != 0U || swap_id == 0U) {
        dcp_fail(start_status ? -EIO : -EPROTO);
        return dcp_st.latched_err;
    }

    /* A407: swap_submit (0x1b58 bytes in, 12 bytes out, status u32 at byte +5). */
    hv_csm_dcp_v14_encode_swap(dcp_st.swap_record, swap_id, dcp_st.surface_record,
                               dcp_st.probe_info.fb_iova, dcp_st.probe_info.fb_width,
                               dcp_st.probe_info.fb_height);

    dcp_st.swap_inflight = true;
    dcp_st.inflight_swap_id = swap_id;
    dcp_st.swap_submit_us = dcp_st.io->now_us(dcp_st.io->ctx);

    u8 a407_out[12] = {0};
    ret = dcp_link_call(DCP_V14_TAG('A', 407), dcp_st.swap_record, DCP_V14_SWAP_SIZE, a407_out,
                        sizeof(a407_out));
    if (ret < 0)
        return ret;

    if (dcp_get_le32(a407_out + 5U) != 0U) {
        dcp_fail(-EIO);
        return -EIO;
    }

    /* Brief ~250 us harvest poll (or full bounded wait if SYNC_WAIT). */
    if (dcp_st.swap_inflight) {
        ret = dcp_wait_inflight_bounded(sync_wait ? DCP_V14_SWAP_WATCHDOG_US
                                                  : DCP_V14_PRESENT_HARVEST_US);
        if (ret < 0)
            return ret;
        if (sync_wait && dcp_st.swap_inflight) {
            dcp_fail(-ETIMEDOUT);
            return -ETIMEDOUT;
        }
    }

    return 0;
}

static void dcp_v14_poll(void)
{
    if (!dcp_st.active || dcp_st.failed)
        return;
    if (dcp_drain_callbacks() < 0)
        return;
    (void)dcp_check_watchdog();
}

static void dcp_v14_stats(struct hv_csm_display_stats *out)
{
    if (!out)
        return;
    out->swaps_completed = dcp_st.swaps_completed;
    out->coalesced_count = dcp_st.coalesced_count;
    out->last_swap_us = dcp_st.last_swap_us;
    out->max_swap_us = dcp_st.max_swap_us;
    if (dcp_st.failed)
        out->state = HV_CSM_DISP_STATE_FAILED;
    else if (dcp_st.active)
        out->state = HV_CSM_DISP_STATE_ACTIVE;
    else if (dcp_st.probed)
        out->state = HV_CSM_DISP_STATE_READY;
    else
        out->state = HV_CSM_DISP_STATE_UNPROBED;
}

static u64 dcp_v14_last_diag(void)
{
    return dcp_st.latched_diag;
}

const struct hv_csm_display_ops hv_csm_dcp_v14_ops = {
    .name = "dcp-v14.7",
    .probe = dcp_v14_probe,
    .init = dcp_v14_init,
    .present = dcp_v14_present,
    .poll = dcp_v14_poll,
    .stats = dcp_v14_stats,
    .last_diag = dcp_v14_last_diag,
};

#ifndef HV_CSM_DISPLAY_HOST_TEST

struct dcp_hw_ctx {
    const struct hv_csm_dcp_v14_soc *soc;
    dart_dev_t *dart_dcp;
    dart_dev_t *dart_piodma;
    iova_domain_t *iovad;
    asc_dev_t *asc;
    rtkit_dev_t *rtk;
    u64 vm_base;
};

static struct dcp_hw_ctx dcp_hw;

struct sid0_fb_walk {
    u64 fb_phys;
    u64 fb_size;
    u64 first_iova;
    u64 expected_next_iova;
    u64 expected_next_phys;
    u64 matched_bytes;
    bool started;
    bool contiguous;
};

static int sid0_visit_fb(u64 iova, u64 paddr, void *opaque)
{
    struct sid0_fb_walk *w = opaque;
    if (paddr < w->fb_phys || paddr >= w->fb_phys + w->fb_size)
        return 0;

    if (!w->started) {
        if (paddr != w->fb_phys) {
            w->contiguous = false;
            return 1;
        }
        w->started = true;
        w->first_iova = iova;
        w->expected_next_iova = iova + SZ_16K;
        w->expected_next_phys = paddr + SZ_16K;
        w->matched_bytes = SZ_16K;
        if (w->matched_bytes >= w->fb_size)
            return 1;
        return 0;
    }

    if (iova != w->expected_next_iova || paddr != w->expected_next_phys) {
        w->contiguous = false;
        return 1;
    }
    w->expected_next_iova += SZ_16K;
    w->expected_next_phys += SZ_16K;
    w->matched_bytes += SZ_16K;
    if (w->matched_bytes >= w->fb_size)
        return 1;
    return 0;
}

static u64 dcp_adt_dart_vm_base(const char *path, u64 fallback)
{
    int node = adt ? adt_path_offset(adt, path) : -1;
    if (node < 0)
        return fallback;
    u32 len = 0;
    const void *p = adt_getprop(adt, node, "vm-base", &len);
    if (!p)
        return fallback;
    if (len == sizeof(u64)) {
        u64 v = 0;
        memcpy(&v, p, sizeof(v));
        return v;
    }
    if (len == sizeof(u32)) {
        u32 v = 0;
        memcpy(&v, p, sizeof(v));
        return (u64)v;
    }
    return fallback;
}

static u64 dcp_adt_disp_clock_hz(u64 fallback)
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
    if (id < DCP_V14_CLOCK_ID_BASE || id - DCP_V14_CLOCK_ID_BASE >= freq_len / 4U)
        return fallback;

    u32 hz = 0;
    memcpy(&hz, &freqs[id - DCP_V14_CLOCK_ID_BASE], sizeof(hz));
    return hz ? (u64)hz : fallback;
}

/* Name number @index in a ';'-separated ADT segment-names list. */
static bool dcp_adt_seg_name_is(const char *names, u32 names_len, u32 index, const char *want)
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

static void dcp_adt_find_oslog(int nub, u64 *phys_out, size_t *size_out)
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
        if (r.unk != DCP_V14_SEG_FLAGS_OSLOG)
            continue;
        if (!dcp_adt_seg_name_is(names, names_len, i, "__OS_LOG") || r.remap != r.phys)
            continue;
        *phys_out = r.phys;
        *size_out = (size_t)ALIGN_UP((u64)r.size, SZ_16K);
        return;
    }
}

static int dcp_hw_probe(void *ctx, struct hv_csm_dcp_v14_probe_info *out)
{
    struct dcp_hw_ctx *hw = ctx;
    const struct hv_csm_dcp_v14_soc *soc = hv_csm_dcp_v14_soc_lookup(chip_id);
    if (!soc || !adt)
        return -ENODEV;
    hw->soc = soc;

    /* Verify internal panel (/arm-io/disp0 present and not external). */
    int disp0 = adt_path_offset(adt, "/arm-io/disp0");
    if (disp0 < 0)
        return -ENODEV;
    u32 ext_len = 0;
    const char *disp_type = adt_getprop(adt, disp0, "display-type", &ext_len);
    if (disp_type && ext_len >= sizeof("external") &&
        strncmp(disp_type, "external", sizeof("external") - 1U) == 0)
        return -ENODEV;

    /* Verify running DCP CPU (read-only). */
    int dcp_path[8];
    if (adt_path_offset_trace(adt, "/arm-io/dcp", dcp_path) < 0)
        return -ENODEV;
    u64 dcp_base = 0, dcp_size = 0;
    if (adt_get_reg(adt, dcp_path, "reg", 0, &dcp_base, &dcp_size) < 0 ||
        dcp_size < DCP_V14_ASC_CPU_CONTROL + 4U)
        return -ENODEV;
    bool running = (read32(dcp_base + DCP_V14_ASC_CPU_CONTROL) & DCP_V14_ASC_CPU_CONTROL_RUN) != 0U;

    /* Read DCP firmware UUID and __OS_LOG physical segment from iop-dcp-nub. */
    int nub = adt_path_offset(adt, "/arm-io/dcp/iop-dcp-nub");
    if (nub < 0)
        return -ENODEV;
    u32 uuid_len = 0;
    const char *uuid = adt_getprop(adt, nub, "uuid", &uuid_len);
    if (!uuid || uuid_len == 0U || uuid_len >= sizeof(out->dcp_uuid))
        return -ENODEV;

    /* Check boot framebuffer geometry & depth (30 or 32). */
    u32 depth = (u32)(cur_boot_args.video.depth & 0xffUL);
    u64 fb_phys = cur_boot_args.video.base;
    u32 fb_w = (u32)cur_boot_args.video.width;
    u32 fb_h = (u32)cur_boot_args.video.height;
    u32 fb_stride = (u32)cur_boot_args.video.stride;
    if (!fb_phys || !fb_w || !fb_h || fb_stride < fb_w * 4U || (fb_phys & (SZ_16K - 1U)) != 0ULL)
        return -EINVAL;
    u64 fb_size = ALIGN_UP((u64)fb_stride * (u64)fb_h, SZ_16K);

    /* Read-only walk of dart-disp0 SID 0 confirming contiguous /vram IOVA coverage. */
    int dart_disp_path[8];
    if (adt_path_offset_trace(adt, "/arm-io/dart-disp0", dart_disp_path) < 0)
        return -ENODEV;
    u64 dart_disp_base = 0, dart_disp_size = 0;
    if (adt_get_reg(adt, dart_disp_path, "reg", 0, &dart_disp_base, &dart_disp_size) < 0)
        return -ENODEV;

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

    struct sid0_fb_walk walk = {
        .fb_phys = fb_phys,
        .fb_size = fb_size,
        .contiguous = true,
    };
    int wret = dart_walk_locked_t8110(dart_disp_base, dart_disp_size, DCP_V14_SID_DISP, dram_base,
                                      dram_size, sid0_visit_fb, &walk);
    if (wret < 0 || !walk.started || !walk.contiguous || walk.matched_bytes < fb_size)
        return -ENODEV;

    u64 vm_base = dcp_adt_dart_vm_base("/arm-io/dart-disp0", soc->default_vm_base);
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
    out->disp_clock_hz = dcp_adt_disp_clock_hz(soc->default_clock_rate);
    dcp_adt_find_oslog(nub, &out->oslog_phys, &out->oslog_size);
    return 0;
}

/* Find a contiguous 128 MiB IOVA window unmapped in BOTH dart-dcp SID 5 and dart-disp0 SID 4. */
static bool dcp_find_shared_iova_window(dart_dev_t *dcp_dart, dart_dev_t *piodma_dart, u64 vm_base,
                                        u64 *raw_base_out)
{
    const u64 step = 32ULL * 1024ULL * 1024ULL;
    const u64 start = 0x20000000ULL;
    const u64 limit = 0x400000000ULL; /* 16 GiB inside 36-bit two-table space */

    for (u64 base = start; base + DCP_V14_IOVA_WINDOW_SIZE <= limit; base += step) {
        bool free_both = true;
        for (u64 off = 0; off < DCP_V14_IOVA_WINDOW_SIZE; off += SZ_16K) {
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

static int dcp_hw_start_pmp(void *ctx)
{
    (void)ctx;
    return hv_csm_pmp_start();
}

static int dcp_hw_start_rtkit(void *ctx, u64 oslog_phys, size_t oslog_size)
{
    struct dcp_hw_ctx *hw = ctx;

    hw->dart_dcp = dart_init_adt_display("/arm-io/dart-dcp", 0, DCP_V14_SID_DCP);
    if (!hw->dart_dcp || dart_has_failed(hw->dart_dcp)) {
        dcp_st.hw_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 3U, hw->dart_dcp ? 2U : 1U,
                                     dart_get_t8110_diag(hw->dart_dcp));
        return -EIO;
    }

    hw->dart_piodma = dart_init_adt_display("/arm-io/dart-disp0", 0, DCP_V14_SID_PIODMA);
    if (!hw->dart_piodma || dart_has_failed(hw->dart_piodma)) {
        dcp_st.hw_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 4U, hw->dart_piodma ? 2U : 1U,
                                     dart_get_t8110_diag(hw->dart_piodma));
        return -EIO;
    }

    u64 dcp_vm_base = dcp_adt_dart_vm_base("/arm-io/dart-dcp", hw->soc->default_vm_base);
    hw->vm_base = dcp_vm_base;

    u64 raw_base = 0;
    if (!dcp_find_shared_iova_window(hw->dart_dcp, hw->dart_piodma, dcp_vm_base, &raw_base)) {
        dcp_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 5U, 1U, ENOSPC);
        return -ENOSPC;
    }

    hw->iovad =
        iovad_init(dcp_vm_base | raw_base, dcp_vm_base | (raw_base + DCP_V14_IOVA_WINDOW_SIZE));
    if (!hw->iovad) {
        dcp_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 5U, 2U, ENOMEM);
        return -ENOMEM;
    }

    hw->asc = asc_init("/arm-io/dcp");
    if (!hw->asc) {
        dcp_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 5U, 3U, EIO);
        return -EIO;
    }

    hw->rtk = rtkit_init("csm-dcp", hw->asc, hw->dart_dcp, hw->iovad, NULL, false);
    if (!hw->rtk) {
        dcp_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 5U, 4U, EIO);
        return -EIO;
    }

    if (oslog_phys && oslog_size && !rtkit_set_oslog_phys(hw->rtk, oslog_phys, oslog_size)) {
        dcp_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 5U, 5U, EINVAL);
        return -EINVAL;
    }

    /* Drain stale messages left from iBoot before waking DCP RTKit. */
    struct asc_message old;
    for (u32 i = 0; i < 64U && asc_recv(hw->asc, &old); i++)
        ;

    bool booted = false;
    for (u32 attempt = 0; attempt < DCP_V14_RTKIT_RETRIES; attempt++) {
        hv_wdt_pet();
        if (rtkit_boot_timed(hw->rtk, 3000000U)) {
            booted = true;
            break;
        }
        u16 sub = 0;
        u32 detail = 0;
        rtkit_get_boot_diag(hw->rtk, &sub, &detail);
        dcp_st.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_V14, 6U, sub, detail);
        if (rtkit_is_crashed(hw->rtk))
            return -EIO;
        if (!rtkit_no_hello(hw->rtk) || rtkit_has_owned_buffers(hw->rtk))
            break;
    }
    return booted ? 0 : -ETIMEDOUT;
}

static int dcp_hw_rtkit_start_ep(void *ctx, u8 ep)
{
    struct dcp_hw_ctx *hw = ctx;
    if (!hw->rtk)
        return -EIO;
    return rtkit_start_ep(hw->rtk, ep) ? 0 : -EIO;
}

static int dcp_hw_rtkit_send(void *ctx, u8 ep, u64 msg)
{
    struct dcp_hw_ctx *hw = ctx;
    if (!hw->rtk)
        return -EIO;
    struct rtkit_message m = {.ep = ep, .msg = msg};
    return rtkit_send(hw->rtk, &m) ? 0 : -EIO;
}

static int dcp_hw_rtkit_recv(void *ctx, u8 *ep_out, u64 *msg_out)
{
    struct dcp_hw_ctx *hw = ctx;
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

static int dcp_hw_dma_alloc(void *ctx, size_t size, void **cpu_out, u64 *phys_out, u64 *iova_out)
{
    struct dcp_hw_ctx *hw = ctx;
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

static int dcp_hw_piodma_map_verify(void *ctx, u64 iova, u64 phys, size_t size)
{
    struct dcp_hw_ctx *hw = ctx;
    if (!hw->dart_piodma || !iova || !phys || !size || (size & (SZ_16K - 1U)))
        return -EINVAL;

    if (dart_map(hw->dart_piodma, iova, (void *)(uintptr_t)phys, size) < 0)
        return -EIO;

    void *verified = dart_translate_range(hw->dart_piodma, iova, size);
    if ((u64)(uintptr_t)verified != phys)
        return -EIO;
    return 0;
}

static void dcp_hw_dma_clean(void *ctx, void *cpu, size_t size)
{
    (void)ctx;
    if (size > 0U)
        dc_cvac_range(cpu, size);
    sysop("dsb sy");
}

static void dcp_hw_dma_inval(void *ctx, void *cpu, size_t size)
{
    (void)ctx;
    if (size > 0U)
        dc_civac_range(cpu, size);
    dma_rmb();
}

static u64 dcp_hw_now_us(void *ctx)
{
    (void)ctx;
    u64 freq = mrs(CNTFRQ_EL0);
    if (!freq)
        return 0;
    u64 ticks = mrs(CNTPCT_EL0);
    return (ticks / freq) * 1000000ULL + ((ticks % freq) * 1000000ULL) / freq;
}

static void dcp_hw_udelay(void *ctx, u32 us)
{
    (void)ctx;
    udelay(us);
}

static void dcp_hw_pet_wdt(void *ctx)
{
    (void)ctx;
    hv_wdt_pet();
}

static const struct hv_csm_dcp_v14_io dcp_hw_io = {
    .ctx = &dcp_hw,
    .probe_hw = dcp_hw_probe,
    .start_pmp = dcp_hw_start_pmp,
    .start_rtkit = dcp_hw_start_rtkit,
    .rtkit_start_ep = dcp_hw_rtkit_start_ep,
    .rtkit_send = dcp_hw_rtkit_send,
    .rtkit_recv = dcp_hw_rtkit_recv,
    .dcp_dma_alloc = dcp_hw_dma_alloc,
    .piodma_map_verify = dcp_hw_piodma_map_verify,
    .dma_clean = dcp_hw_dma_clean,
    .dma_inval = dcp_hw_dma_inval,
    .now_us = dcp_hw_now_us,
    .udelay = dcp_hw_udelay,
    .pet_wdt = dcp_hw_pet_wdt,
};

static const struct hv_csm_dcp_v14_io *dcp_get_io(void)
{
    return &dcp_hw_io;
}

#else

static const struct hv_csm_dcp_v14_io *dcp_test_io;

static const struct hv_csm_dcp_v14_io *dcp_get_io(void)
{
    return dcp_test_io;
}

void hv_csm_dcp_v14_set_io_for_test(const struct hv_csm_dcp_v14_io *io)
{
    dcp_test_io = io;
}

void hv_csm_dcp_v14_reset_for_test(void)
{
    free(dcp_st.raw_pool);
    free(dcp_st.chunk_buf);
    free(dcp_st.cb_out_scratch);
    memset(&dcp_st, 0, sizeof(dcp_st));
}

#endif
