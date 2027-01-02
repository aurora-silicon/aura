/* SPDX-License-Identifier: MIT */

#ifndef HV_CSM_DCP_V14_H
#define HV_CSM_DCP_V14_H

#include "hv_csm_display.h"
#include "types.h"

/* DCPLink EP 0x37 wire constants (verified against Linux dcp-link.h / iomfb_v14_7_link.c). */
#define DCP_V14_LINK_EP               0x37U
#define DCP_V14_LINK_RPC_SIZE         0x0c0000U
#define DCP_V14_LINK_SIDE_SIZE        0x040000U
#define DCP_V14_LINK_HALF_SIZE        0x020000U
#define DCP_V14_LINK_STREAM_SIZE      0x008000U
#define DCP_V14_LINK_STREAMS_PER_SIDE 4U
#define DCP_V14_LINK_ALIGNMENT        64U
#define DCP_V14_LINK_MSG_FW_INIT      0ULL
#define DCP_V14_LINK_MSG_READY        1ULL
#define DCP_V14_LINK_MSG_RPC          2ULL
#define DCP_V14_LINK_MSG_INIT         0x40ULL
#define DCP_V14_LINK_MSG_RPC_REPLY    0x42ULL
#define DCP_V14_LINK_READY_WORD       ((64ULL << 16) | 0x101ULL)
#define DCP_V14_LINK_READY_TIMEOUT_US 3000000ULL /* 3 s */
#define DCP_V14_LINK_CALL_TIMEOUT_US  5000000ULL /* 5 s */
#define DCP_V14_SWAP_WATCHDOG_US      500000ULL  /* 500 ms */
#define DCP_V14_SYNC_POLL_US          2U         /* Tight 2 us SYNC_WAIT poll */
#define DCP_V14_TIMEBASE_HZ           24000000ULL

/* Tag encoding: DCP_V14_TAG('A', 407) -> 0x41343037 ("A407"). */
#define DCP_V14_TAG(prefix, num)                                                                   \
    (((u32)(u8)(prefix) << 24) | ((u32)(u8)('0' + (((num) / 100U) % 10U)) << 16) |                 \
     ((u32)(u8)('0' + (((num) / 10U) % 10U)) << 8) | (u32)(u8)('0' + ((num) % 10U)))

/* Swap wire layout (verified against Linux iomfb_v14_7_swap.h). */
#define DCP_V14_SWAP_SIZE            0x1b58U
#define DCP_V14_SURFACE_SIZE         0x22cU
#define DCP_V14_SWAP_TIMESTAMP(n)    ((n) * 8U)
#define DCP_V14_SWAP_TIMESTAMP_VALUE 120ULL
#define DCP_V14_SWAP_ID_OFF          0x98U
#define DCP_V14_SWAP_SURF_ID(p)      (0x9cU + (p) * 4U)
#define DCP_V14_SWAP_SRC(p)          (0xacU + (p) * 16U)
#define DCP_V14_SWAP_DST(p)          (0x10cU + (p) * 16U)
#define DCP_V14_SWAP_ENABLED_OFF     0x14cU
#define DCP_V14_SWAP_COMPLETED_OFF   0x150U
#define DCP_V14_SWAP_BACKGROUND_OFF  0x154U
#define DCP_V14_SWAP_SURFACE(p)      (0x508U + (p) * DCP_V14_SURFACE_SIZE)
#define DCP_V14_SWAP_IOVA(p)         (0xdb8U + (p) * 8U)
#define DCP_V14_SWAP_SURF_NULL(p)    (0x1b4bU + (p))
#define DCP_V14_SWAP_SURF_NULL_COUNT 10U

#define DCP_V14_SWAP_ENABLED_VAL    0x80000007U
#define DCP_V14_SWAP_COMPLETED_VAL  0x80000007U
#define DCP_V14_SWAP_BACKGROUND_VAL 0xff000000U

#define DCP_FORMAT_L10R     0x6c313072U /* 'l10r': 30bpp X2R10G10B10 */
#define DCP_V14_FORMAT_BGRA 0x42475241U /* 'BGRA': 32bpp ARGB8888 */

#define DCP_V14_D589_IN_SIZE 0x6f0U

/* Per-SoC DCP 14.7 descriptor. */
struct hv_csm_dcp_v14_soc {
    u32 chip_id;
    const char *name;
    const char *dcp_uuid;
    u64 default_vm_base;
    u64 default_clock_rate;
};

/* Framebuffer & probe facts gathered read-only from boot_args + ADT + dart-disp0 SID 0. */
struct hv_csm_dcp_v14_probe_info {
    u32 chip_id;
    bool dcp_running;
    bool internal_promotion_panel;
    char dcp_uuid[40];
    u64 fb_phys;
    u64 fb_iova; /* vm_base | raw_sid0_iova; 0 if non-contiguous / unmapped */
    u32 fb_width;
    u32 fb_height;
    u32 fb_stride;
    u32 fb_depth; /* 30 or 32 */
    u64 disp_clock_hz;
    u64 oslog_phys;
    size_t oslog_size;
};

/* Hardware I/O seam for DCP 14.7 (shared between production Aura and host E2E tests). */
struct hv_csm_dcp_v14_io {
    void *ctx;
    int (*probe_hw)(void *ctx, struct hv_csm_dcp_v14_probe_info *out);
    int (*start_pmp)(void *ctx);
    int (*start_rtkit)(void *ctx, u64 oslog_phys, size_t oslog_size);
    int (*rtkit_start_ep)(void *ctx, u8 ep);
    int (*rtkit_send)(void *ctx, u8 ep, u64 msg);
    /* Non-blocking poll for EP 0x37 msg: 1 got msg, 0 idle, < 0 error. */
    int (*rtkit_recv)(void *ctx, u8 *ep_out, u64 *msg_out);
    /* Permanently allocate a 16 KiB-aligned zeroed contiguous DMA buffer mapped in dart-dcp SID 5.
     */
    int (*dcp_dma_alloc)(void *ctx, size_t size, void **cpu_out, u64 *phys_out, u64 *iova_out);
    /* Map an existing physical buffer at the EXACT same IOVA in dart-disp0 SID 4 and verify it. */
    int (*piodma_map_verify)(void *ctx, u64 iova, u64 phys, size_t size);
    /* Map a guest RAM arena permanently into unused dart-disp0 SID 0 L1/L2 slots + 1x TLBI. */
    int (*disp_map_arena)(void *ctx, u32 arena_id, u64 phys_pa, size_t size, u64 *iova_out);
    void (*dma_clean)(void *ctx, void *cpu, size_t size);
    void (*dma_inval)(void *ctx, void *cpu, size_t size);
    u64 (*now_us)(void *ctx);
    /* Optional 24 MHz continuous timebase source; falls back to now_us * 24 when NULL. */
    u64 (*now_24mhz)(void *ctx);
    void (*udelay)(void *ctx, u32 us);
    void (*pet_wdt)(void *ctx);
};

/* Pure wire encoders (exported for E2E wire-byte verification). */
const struct hv_csm_dcp_v14_soc *hv_csm_dcp_v14_soc_lookup(u32 chip_id);
bool hv_csm_dcp_v14_encode_surface_ex(u8 out[DCP_V14_SURFACE_SIZE], u32 stride, u32 width,
                                      u32 height, u32 fourcc, u8 colorspace, bool is_premultiplied);
bool hv_csm_dcp_v14_encode_surface(u8 out[DCP_V14_SURFACE_SIZE], u32 stride, u32 width, u32 height,
                                   u32 depth);
void hv_csm_dcp_v14_encode_swap_ex(u8 out[DCP_V14_SWAP_SIZE], u32 swap_id, u8 primary_slot,
                                   u8 cursor_slot, const struct hv_csm_display_plane_cfg *pri,
                                   const u8 pri_surface[DCP_V14_SURFACE_SIZE],
                                   const struct hv_csm_display_plane_cfg *cur,
                                   const u8 cur_surface[DCP_V14_SURFACE_SIZE], bool include_cursor);
void hv_csm_dcp_v14_encode_swap(u8 out[DCP_V14_SWAP_SIZE], u32 swap_id,
                                const u8 surface[DCP_V14_SURFACE_SIZE], u64 fb_iova, u32 width,
                                u32 height);

/* Backend vtable registered in hv_csm_display.c. */
extern const struct hv_csm_display_ops hv_csm_dcp_v14_ops;

#ifdef HV_CSM_DISPLAY_HOST_TEST
void hv_csm_dcp_v14_set_io_for_test(const struct hv_csm_dcp_v14_io *io);
void hv_csm_dcp_v14_reset_for_test(void);
#endif

#endif
