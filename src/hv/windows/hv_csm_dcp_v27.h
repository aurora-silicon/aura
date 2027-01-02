/* SPDX-License-Identifier: MIT */

#ifndef HV_CSM_DCP_V27_H
#define HV_CSM_DCP_V27_H

#include "hv_csm_display.h"
#include "types.h"

/* RTKit application endpoints used by DCP V27.2 on T6031/T6034/T6030. */
#define DCP_V27_EP_SYSTEM       0x20U
#define DCP_V27_EP_REMOTE_ALLOC 0x2dU
#define DCP_V27_EP_IOMFB        0x37U

/* AFK RBEP 64-bit RTKit message types & AFKv2 frame constants (Linux afk.c / afkv2-codec.h). */
#define DCP_V27_RBEP_INIT            0x80U
#define DCP_V27_RBEP_RECV            0x85U
#define DCP_V27_RBEP_START_ACK       0x86U
#define DCP_V27_RBEP_GETBUF          0x89U
#define DCP_V27_RBEP_INIT_TX         0x8aU
#define DCP_V27_RBEP_INIT_RX         0x8bU
#define DCP_V27_RBEP_INIT_ACK        0xa0U
#define DCP_V27_RBEP_GETBUF_ACK      0xa1U
#define DCP_V27_RBEP_SEND            0xa2U
#define DCP_V27_RBEP_START           0xa3U
#define DCP_V27_RBEP_SPACE_AVAILABLE 0xa7U
#define DCP_V27_RBEP_WAIT_FOR_SPACE  0xa8U
#define DCP_V27_RBEP_SHUTDOWN_ACK    0xc1U

#define DCP_V27_AFK_BLOCK_SHIFT          6U
#define DCP_V27_AFK_BLOCK_SIZE           (1U << DCP_V27_AFK_BLOCK_SHIFT)
#define DCP_V27_AFK_QE_MAGIC             0x20504f49U /* ' POI' */
#define DCP_V27_AFK_QE_SIZE              16U
#define DCP_V27_AFKV2_HDR_SIZE           24U
#define DCP_V27_AFKV2_CMD_SIZE           8U
#define DCP_V27_AFKV2_OOB_SIZE           24U
#define DCP_V27_AFKV2_REPORT             0U
#define DCP_V27_AFKV2_COMMAND            1U
#define DCP_V27_AFKV2_RESPONSE           2U
#define DCP_V27_EPIC_SUBTYPE_ANNOUNCE_V2 0x11U
#define DCP_V27_AFKV2_OPEN               0x12U
#define DCP_V27_AFKV2_CLOSE              0x13U
#define DCP_V27_AFKV2_CLOSED             0x14U
#define DCP_V27_AFKV2_ERR_UNSUP          0xe00002c7U

/* Classic DCPEP shared memory and channel geometry (verified against Linux iomfb.c). */
#define DCP_V27_SHMEM_SIZE       0x100000U
#define DCP_V27_CHANNEL_SIZE     0x008000U
#define DCP_V27_PACKET_ALIGNMENT 0x40U
#define DCP_V27_MAX_CALL_DEPTH   8U
#define DCP_V27_MAX_DISP_REGS    6U

#define DCP_V27_CH_CMD_BASE         0x00000U
#define DCP_V27_CH_OOBCMD_BASE      0x08000U
#define DCP_V27_CH_ASYNC_CB_TX_BASE 0x20000U
#define DCP_V27_CH_OOBASYNC_TX_BASE 0x28000U
#define DCP_V27_CH_ASYNC_BASE       0x40000U
#define DCP_V27_CH_OOBASYNC_BASE    0x48000U
#define DCP_V27_CH_CB_BASE          0x60000U
#define DCP_V27_CH_OOBCB_BASE       0x68000U

/* Classic DCPEP 64-bit RTKit message word fields. */
#define DCP_V27_MSG_TYPE_MASK      0xfULL
#define DCP_V27_MSG_TYPE_SET_SHMEM 0ULL
#define DCP_V27_MSG_TYPE_INIT_DONE 1ULL
#define DCP_V27_MSG_TYPE_MSG       2ULL
#define DCP_V27_SETSHMEM_FLAG_SET  4ULL
#define DCP_V27_MSG_ACK_BIT        BIT(6)
#define DCP_V27_MSG_CTX_SHIFT      8U
#define DCP_V27_MSG_CTX_MASK       0xfULL
#define DCP_V27_MSG_OFF_SHIFT      16U
#define DCP_V27_MSG_OFF_MASK       0xffffULL
#define DCP_V27_MSG_LEN_SHIFT      32U

enum dcp_v27_ctx {
    DCP_V27_CTX_CB = 0,
    DCP_V27_CTX_ASYNC_CB = 1,
    DCP_V27_CTX_CMD = 2,
    DCP_V27_CTX_ASYNC = 3,
    DCP_V27_CTX_OOBCB = 4,
    DCP_V27_CTX_OOBASYNC_CB = 5,
    DCP_V27_CTX_OOBCMD = 6,
    DCP_V27_CTX_OOBASYNC = 7,
};

/* Bounded timeouts and timing constants. */
#define DCP_V27_INIT_TIMEOUT_US       3000000ULL  /* 3 s */
#define DCP_V27_CALL_TIMEOUT_US       5000000ULL  /* 5 s */
#define DCP_V27_MODESET_TIMEOUT_US    8500000ULL  /* 8.5 s (Linux iomfb_modeset) */
#define DCP_V27_POWER_TIMEOUT_US      10000000ULL /* 10 s (Linux iomfb_poweron) */
#define DCP_V27_SWAP_WATCHDOG_US      500000ULL   /* 500 ms */
#define DCP_V27_WATCHDOG_GRACE_US     20000ULL    /* 20 ms post-progress completion grace */
#define DCP_V27_SYS_SETTLE_US         5000ULL     /* 5 ms brief EP 0x20 announce settle */
#define DCP_V27_SYNC_POLL_US          2U          /* Tight 2 us SYNC_WAIT poll */
#define DCP_V27_TIMEBASE_HZ           24000000ULL
#define DCP_V27_PROMOTION_CLAMP_24MHZ 192000ULL /* 8.0 ms @ 24 MHz (prevents 80 Hz downshift) */

/* V27.2 power-on, modeset & color RPC wire sizes (verified against Linux iomfb_template.h /
 * iomfb.h). */
#define DCP_V27_A534_IN_SIZE        0x10U /* struct dcp_set_power_state_req_h17p */
#define DCP_V27_A534_OUT_SIZE       0x08U /* struct dcp_set_power_state_resp */
#define DCP_V27_A500_IN_SIZE        0x28U /* struct dcp_set_parameter_dcp */
#define DCP_V27_A500_PARAM_VRR      15U   /* fw27 adaptive-sync parameter ID */
#define DCP_V27_A463_IN_SIZE        0x08U /* struct dcp_set_digital_out_mode_req */
#define DCP_V27_A473_IN_SIZE        0x50U /* struct iomfb_set_matrix_req */
#define DCP_V27_A473_LOCATION       9U    /* post-blend CTM location */
#define DCP_V27_A478_IN_SIZE        0x04U /* u32 brightness correction (16.16) */
#define DCP_V27_BRIGHTNESS_CORR_1_0 0x10000U
#define DCP_V27_DART_ERROR_FLAG     0x80000000U

/* Tag encoding (LE u32 matches byte-reversed ASCII on the wire: "A458" -> '8','5','4','A'). */
#define DCP_V27_TAG(prefix, num)                                                                   \
    (((u32)(u8)(prefix) << 24) | ((u32)(u8)('0' + (((num) / 100U) % 10U)) << 16) |                 \
     ((u32)(u8)('0' + (((num) / 10U) % 10U)) << 8) | (u32)(u8)('0' + ((num) % 10U)))

/* V27.2 swap wire layout (verified against Linux iomfb_v27.h). */
#define DCP_V27_SWAP_SIZE            0xff4U
#define DCP_V27_SURFACE_SIZE         0x22cU
#define DCP_V27_SWAP_SURFACES        4U
#define DCP_V27_SWAP_TIMESTAMP(n)    ((n) * 8U)
#define DCP_V27_SWAP_ID_OFF          0x98U
#define DCP_V27_SWAP_SURF_ID(p)      (0x9cU + (p) * 4U)
#define DCP_V27_SWAP_SRC(p)          (0xacU + (p) * 16U)
#define DCP_V27_SWAP_DST(p)          (0x10cU + (p) * 16U)
#define DCP_V27_SWAP_ENABLED_OFF     0x14cU
#define DCP_V27_SWAP_COMPLETED_OFF   0x150U
#define DCP_V27_SWAP_BACKGROUND_OFF  0x154U
#define DCP_V27_SWAP_SURFACE(p)      (0x6e0U + (p) * DCP_V27_SURFACE_SIZE)
#define DCP_V27_SWAP_IOVA(p)         (0xf90U + (p) * 8U)
#define DCP_V27_SWAP_NULL_OFF        0xfeaU
#define DCP_V27_SWAP_SURF_NULL(p)    (0xfebU + (p))
#define DCP_V27_SWAP_UNKOUTBOOL_NULL 0xfefU
#define DCP_V27_SWAP_UNKPTR_NULL     0xff0U
#define DCP_V27_SWAP_UNKOUT_NULL     0xff1U

#define DCP_V27_SWAP_SET_BACKGROUND 0x80000000U
#define DCP_V27_SWAP_FIRST_ENABLED  0x80000007U
#define DCP_V27_SWAP_STEADY_ENABLED 0x00000001U
#define DCP_V27_SWAP_BACKGROUND_VAL 0xff000000U

#define DCP_V27_FORMAT_L10R 0x6c313072U /* 'l10r': 30bpp X2R10G10B10 */
#define DCP_V27_FORMAT_BGRA 0x42475241U /* 'BGRA': 32bpp ARGB8888 */

#define DCP_V27_D594_IN_SIZE        0x730U
#define DCP_V27_D003_SHORT_OUT      0x14U
#define DCP_V27_D003_EXT_OUT        0x2cU
#define DCP_V27_FRAME_SYNC_IDENTITY 0x10000U
#define DCP_V27_SEG_FLAGS_OSLOG     0xaU

struct hv_csm_dcp_v27_reg_window {
    u64 addr;
    u64 size;
};

/* Per-SoC DCP V27.2 descriptor (T6031/T6034 J516c/J514c/J516m/J514m, T6030 J516s/J514s). */
struct hv_csm_dcp_v27_soc {
    u32 chip_id;
    const char *name;
    const char *dcp_uuid;
    u64 default_vm_base;
    u64 default_clock_rate;
    u32 nr_disp_regs;
    struct hv_csm_dcp_v27_reg_window disp_regs[DCP_V27_MAX_DISP_REGS];
    u32 bw_scratch_index;
    u32 bw_scratch_offset;
};

/* Framebuffer & probe facts gathered read-only from boot_args + ADT + dart-disp0 SID 0. */
struct hv_csm_dcp_v27_probe_info {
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
    u32 nr_disp_regs;
    struct hv_csm_dcp_v27_reg_window disp_regs[DCP_V27_MAX_DISP_REGS];
    u32 bw_scratch_index;
    u32 bw_scratch_offset;
};

/* Hardware I/O seam for DCP V27.2 (shared between production Aura and host E2E tests). */
struct hv_csm_dcp_v27_io {
    void *ctx;
    int (*probe_hw)(void *ctx, struct hv_csm_dcp_v27_probe_info *out);
    int (*start_pmp)(void *ctx);
    int (*start_rtkit)(void *ctx, u64 oslog_phys, size_t oslog_size);
    /* Whether the DCP RTKit endpoint map advertised @ep (e.g. 0x2d REMOTE_ALLOC_ENDPOINT). */
    bool (*rtkit_has_ep)(void *ctx, u8 ep);
    int (*rtkit_start_ep)(void *ctx, u8 ep);
    int (*rtkit_send)(void *ctx, u8 ep, u64 msg);
    /* Non-blocking poll for EP 0x37 msg: 1 got msg, 0 idle, < 0 error. */
    int (*rtkit_recv)(void *ctx, u8 *ep_out, u64 *msg_out);
    /* Permanently allocate a 16 KiB-aligned zeroed contiguous DMA buffer in dart-dcp SID 5. */
    int (*dcp_dma_alloc)(void *ctx, size_t size, void **cpu_out, u64 *phys_out, u64 *iova_out);
    /* Map an existing physical buffer at the EXACT same IOVA in dart-disp0 SID 4 and verify it. */
    int (*piodma_map_verify)(void *ctx, u64 iova, u64 phys, size_t size);
    /* Map a guest RAM arena permanently into unused dart-disp0 SID 0 L1/L2 slots + 1x TLBI. */
    int (*disp_map_arena)(void *ctx, u32 arena_id, u64 phys_pa, size_t size, u64 *iova_out);
    void (*dma_clean)(void *ctx, void *cpu, size_t size);
    void (*dma_inval)(void *ctx, void *cpu, size_t size);
    /* Read an ADT property from /arm-io/disp0 (falling back to /arm-io/dcp) for D400 VORP. */
    int (*adt_get_disp_prop)(void *ctx, const char *key, void *dst, size_t max_len);
    u64 (*now_us)(void *ctx);
    /* Optional 24 MHz continuous timebase source; falls back to now_us * 24 when NULL. */
    u64 (*now_24mhz)(void *ctx);
    void (*udelay)(void *ctx, u32 us);
    void (*pet_wdt)(void *ctx);
    /* Optional non-blocking PMP RTKit mailbox pump (keeps PMP serviced after ready). */
    void (*poll_pmp)(void *ctx);
    /* Optional read-only DART_T8110_ERROR reader for watchdog diagnostics (disp0 vs dcp). */
    u32 (*read_dart_err)(void *ctx, bool disp0);
};

/* Pure wire encoders (exported for E2E wire-byte verification). */
const struct hv_csm_dcp_v27_soc *hv_csm_dcp_v27_soc_lookup(u32 chip_id);
u64 hv_csm_dcp_v27_clamp_prev_time(u64 now_24mhz, u64 prev_24mhz);
bool hv_csm_dcp_v27_encode_surface_ex(u8 out[DCP_V27_SURFACE_SIZE], u32 stride, u32 width,
                                      u32 height, u32 fourcc, u8 colorspace, bool is_premultiplied);
bool hv_csm_dcp_v27_encode_surface(u8 out[DCP_V27_SURFACE_SIZE], u32 stride, u32 width, u32 height,
                                   u32 depth);
void hv_csm_dcp_v27_encode_swap_ex(u8 out[DCP_V27_SWAP_SIZE], u32 swap_id, u8 primary_slot,
                                   u8 cursor_slot, const struct hv_csm_display_plane_cfg *pri,
                                   const u8 pri_surface[DCP_V27_SURFACE_SIZE],
                                   const struct hv_csm_display_plane_cfg *cur,
                                   const u8 cur_surface[DCP_V27_SURFACE_SIZE], bool include_cursor,
                                   u64 now_24mhz, u64 prev_24mhz, bool first_swap);
void hv_csm_dcp_v27_encode_swap(u8 out[DCP_V27_SWAP_SIZE], u32 swap_id,
                                const u8 surface[DCP_V27_SURFACE_SIZE], u64 fb_iova, u32 width,
                                u32 height, u64 now_24mhz, u64 prev_24mhz, bool first_swap);

/* Backend vtable registered in hv_csm_display.c. */
extern const struct hv_csm_display_ops hv_csm_dcp_v27_ops;

#ifdef HV_CSM_DISPLAY_HOST_TEST
void hv_csm_dcp_v27_set_io_for_test(const struct hv_csm_dcp_v27_io *io);
void hv_csm_dcp_v27_reset_for_test(void);
#endif

#endif
