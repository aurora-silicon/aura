/* SPDX-License-Identifier: MIT */

#ifndef HV_CSM_DISPLAY_H
#define HV_CSM_DISPLAY_H

#include "types.h"

#ifdef HV_CSM_DISPLAY_HOST_TEST
#include <errno.h>
#endif

#ifndef EPERM
#define EPERM 1
#endif
#ifndef ENOENT
#define ENOENT 2
#endif
#ifndef EIO
#define EIO 5
#endif
#ifndef ENOMEM
#define ENOMEM 12
#endif
#ifndef EBUSY
#define EBUSY 16
#endif
#ifndef ENODEV
#define ENODEV 19
#endif
#ifndef EINVAL
#define EINVAL 22
#endif
#ifndef ENOSPC
#define ENOSPC 28
#endif
#ifndef ERANGE
#define ERANGE 34
#endif
#ifndef EPROTO
#define EPROTO 71
#endif
#ifndef EOVERFLOW
#define EOVERFLOW 75
#endif
#ifndef EMSGSIZE
#define EMSGSIZE 90
#endif
#ifndef EOPNOTSUPP
#define EOPNOTSUPP 95
#endif
#ifndef ETIMEDOUT
#define ETIMEDOUT 110
#endif

/* Flags passed in x2 for HV_CSM_CTL_OP_DISPLAY_PRESENT (op 12). */
#define HV_CSM_DISP_PRESENT_POLL_ONLY BIT(0)
#define HV_CSM_DISP_PRESENT_SYNC_WAIT BIT(1)

/* Commit descriptor ABI for HV_CSM_CTL_OP_DISPLAY_COMMIT (op 15). */
#define HV_CSM_DISP_COMMIT_VERSION         1U
#define HV_CSM_DISP_COMMIT_PRIMARY_UPDATE  BIT(0)
#define HV_CSM_DISP_COMMIT_CURSOR_UPDATE   BIT(1)
#define HV_CSM_DISP_COMMIT_SYNC_WAIT       BIT(2)
#define HV_CSM_DISP_COMMIT_POLL_ONLY       BIT(3)
#define HV_CSM_DISP_COMMIT_CPU_DIRTY_CLEAN BIT(4)
#define HV_CSM_DISP_COMMIT_CURSOR_CLEAN    BIT(5)
#define HV_CSM_DISP_COMMIT_RESTORE_GOP     BIT(6)
#define HV_CSM_DISP_COMMIT_KNOWN_FLAGS                                                             \
    (HV_CSM_DISP_COMMIT_PRIMARY_UPDATE | HV_CSM_DISP_COMMIT_CURSOR_UPDATE |                        \
     HV_CSM_DISP_COMMIT_SYNC_WAIT | HV_CSM_DISP_COMMIT_POLL_ONLY |                                 \
     HV_CSM_DISP_COMMIT_CPU_DIRTY_CLEAN | HV_CSM_DISP_COMMIT_CURSOR_CLEAN |                        \
     HV_CSM_DISP_COMMIT_RESTORE_GOP)

#define HV_CSM_DISP_FMT_BGRA8888   0U
#define HV_CSM_DISP_FMT_L10R       1U
#define HV_CSM_DISP_CS_P3_D65      12U
#define HV_CSM_DISP_CS_BT709       2U
#define HV_CSM_DISP_ALPHA_STRAIGHT 0U
#define HV_CSM_DISP_ALPHA_PREMULT  1U

/* Static display arenas mapped once into dart-disp0 SID 0 via OP_DISPLAY_MAP_ARENA (op 14). */
#define HV_CSM_DISP_MAX_ARENAS     4U
#define HV_CSM_DISP_MAX_ARENA_SIZE (128ULL * 1024ULL * 1024ULL)

/* GET_CAPS (op 16) x3[63:32] disp_caps bits and Q8 scaling bounds. */
#define HV_CSM_DISP_CAP_BGRA8            BIT(0)
#define HV_CSM_DISP_CAP_CURSOR           BIT(1)
#define HV_CSM_DISP_CAP_XRGB_IS_ALPHA    BIT(2)
#define HV_CSM_DISP_CAP_ASYNC_IRQ_DRIVEN BIT(3)
#define HV_CSM_DISP_CAP_V14              BIT(4)
#define HV_CSM_DISP_CAP_V27              BIT(5)
#define HV_CSM_DISP_CAP_V27_3            BIT(6)
#define HV_CSM_DISP_MIN_SCALE_Q8         0x80U   /* 0.5x */
#define HV_CSM_DISP_MAX_SCALE_Q8         0x0400U /* 4.0x */

/* VSYNC_INFO (op 17) x3 state_flags layout:
 *   bits [3:0] = display state (0=OFF, 1=INIT, 2=ACTIVE, 3=FAILED/FALLBACK)
 *   BIT(4)     = swap_inflight (state != SWAP_IDLE)
 *   BIT(5)     = pending_commit
 */
#define HV_CSM_DISP_VSYNC_STATE_OFF     0ULL
#define HV_CSM_DISP_VSYNC_STATE_INIT    1ULL
#define HV_CSM_DISP_VSYNC_STATE_ACTIVE  2ULL
#define HV_CSM_DISP_VSYNC_STATE_FAILED  3ULL
#define HV_CSM_DISP_VSYNC_SWAP_INFLIGHT BIT(4)
#define HV_CSM_DISP_VSYNC_PENDING       BIT(5)

struct hv_csm_disp_rect {
    u32 x, y, w, h;
};

struct hv_csm_display_commit_desc {
    u32 version;
    u32 flags;
    u32 pri_arena_id;
    u32 pri_format;
    u64 pri_offset;
    u32 pri_surf_w;
    u32 pri_surf_h;
    u32 pri_pitch;
    u16 pri_colorspace;
    u16 pri_dirty_y0;
    u16 pri_dirty_y1;
    u16 pri_rsvd;
    struct hv_csm_disp_rect pri_src;
    struct hv_csm_disp_rect pri_dst;
    u32 cur_arena_id;
    u32 cur_offset;
    u16 cur_surf_w;
    u16 cur_surf_h;
    u16 cur_pitch;
    u8 cur_visible;
    u8 cur_alpha_mode;
    struct hv_csm_disp_rect cur_src;
    struct hv_csm_disp_rect cur_dst;
    u32 reserved;
};

_Static_assert(sizeof(struct hv_csm_display_commit_desc) == 128,
               "hv_csm_display_commit_desc must be 128 bytes");

/* State byte packed into x2[63:56] of HV_CSM_CTL_OP_DISPLAY_STATS (op 13). */
enum hv_csm_display_state {
    HV_CSM_DISP_STATE_UNPROBED = 0,
    HV_CSM_DISP_STATE_READY = 1,
    HV_CSM_DISP_STATE_ACTIVE = 2,
    HV_CSM_DISP_STATE_FAILED = 3,
    HV_CSM_DISP_STATE_UNSUPPORTED = 4,
};

/* Non-blocking 4-state async DCP swap pipeline. */
enum hv_csm_dcp_swap_state {
    HV_CSM_DCP_SWAP_IDLE = 0,
    HV_CSM_DCP_SWAP_A456_SENT = 1, /* A456 (v27) or A406 (v14) sent */
    HV_CSM_DCP_SWAP_A458_SENT = 2, /* A458 (v27) or A407 (v14) sent */
    HV_CSM_DCP_SWAP_INFLIGHT = 3,  /* Waiting for D594 (v27) or D589 (v14) */
};

struct hv_csm_display_mode {
    u32 width;
    u32 height;
    u32 refresh_hz;
};

struct hv_csm_display_stats {
    u64 swaps_completed;
    u64 coalesced_count;
    u32 last_swap_us;
    u32 max_swap_us;
    u8 state;
};

struct hv_csm_display_caps {
    u16 panel_w;
    u16 panel_h;
    u16 notch_rows;
    u16 refresh_hz;
    u8 primary_slot;
    u8 cursor_slot;
    u8 min_scale_q8;
    u16 max_scale_q8;
    u32 disp_caps;
};

struct hv_csm_display_vsync_info {
    u64 vblank_seq;
    u64 last_d594_24mhz;
    u64 state_flags;
};

struct hv_csm_display_arena {
    bool mapped;
    u64 phys;
    u64 iova;
    u64 size;
};

struct hv_csm_display_plane_cfg {
    bool visible;
    bool is_premultiplied;
    u32 format; /* HV_CSM_DISP_FMT_BGRA8888 or HV_CSM_DISP_FMT_L10R */
    u8 colorspace;
    u64 phys;
    u64 iova;
    u32 surf_w;
    u32 surf_h;
    u32 pitch;
    struct hv_csm_disp_rect src;
    struct hv_csm_disp_rect dst;
};

struct hv_csm_display_clean_ops {
    bool clean_pri;
    u64 pri_phys;
    size_t pri_size;
    bool clean_cur;
    u64 cur_phys;
    size_t cur_size;
};

/* Backend IDs packed into regs[3][63:56] of failed HV_CSM_CTL_OP_DISPLAY_* calls. */
#define HV_CSM_DISP_DIAG_BACKEND_CTL 0U
#define HV_CSM_DISP_DIAG_BACKEND_PMP 1U
#define HV_CSM_DISP_DIAG_BACKEND_V14 2U
#define HV_CSM_DISP_DIAG_BACKEND_V27 3U

/*
 * Pack compact 64-bit DISPLAY failure diagnostic for regs[3] (0 on success):
 *   [63:56] backend_id : 0=controller, 1=pmp, 2=dcp-v14, 3=dcp-v27
 *   [55:40] stage      : backend-specific failing stage
 *   [39:24] sub        : sub-stage / RTKit stage+flags / callback / opcode
 *   [23:0]  detail     : register/tag/errno detail
 */
static inline u64 hv_csm_display_pack_diag(u8 backend_id, u16 stage, u16 sub, u32 detail)
{
    return ((u64)backend_id << 56) | ((u64)stage << 40) | ((u64)sub << 24) |
           ((u64)detail & 0x00ffffffULL);
}

/*
 * Multi-M-series backend vtable for standalone CSM ProMotion display control.
 */
struct hv_csm_display_ops {
    const char *name;
    bool (*probe)(void);
    int (*init)(struct hv_csm_display_mode *mode_out);
    int (*present)(u64 flags);
    void (*poll)(void);
    void (*stats)(struct hv_csm_display_stats *out);
    u64 (*last_diag)(void);
    int (*map_arena)(u32 arena_id, u32 flags, u64 phys_pa, u64 size_bytes, u64 *iova_out,
                     u64 *diag_out);
    int (*commit)(const struct hv_csm_display_commit_desc *desc, u64 *vblank_seq_out,
                  u64 *last_ts_out, u64 *diag_out);
    int (*get_caps)(struct hv_csm_display_caps *out);
    void (*vsync_info)(struct hv_csm_display_vsync_info *out);
    u32 (*poll_hz)(void);
    int (*restore_gop)(void);
};

/* Pack ((u64)hz << 32) | ((u64)w << 16) | h for HV_CSM_CTL_OP_DISPLAY_INIT x2. */
static inline u64 hv_csm_display_pack_mode(u32 width, u32 height, u32 hz)
{
    return ((u64)(hz & 0xffffU) << 32) | ((u64)(width & 0xffffU) << 16) | (u64)(height & 0xffffU);
}

/* Universal Apple notebook notch height calculation (returns 0 on non-notched panels). */
static inline u32 hv_csm_display_calc_notch_rows(u32 panel_w, u32 panel_h)
{
    u32 below_16_10 = (panel_w / 16U) * 10U;
    if (panel_h > below_16_10 && (panel_h - below_16_10) >= 32U && (panel_h - below_16_10) <= 96U &&
        (((panel_h - below_16_10) & 1U) == 0U))
        return panel_h - below_16_10;
    return 0U;
}

/* Pack OP_DISPLAY_GET_CAPS x2 / x3 register words. */
static inline void hv_csm_display_pack_caps(const struct hv_csm_display_caps *caps, u64 *x2_out,
                                            u64 *x3_out)
{
    if (x2_out)
        *x2_out = ((u64)caps->panel_w << 48) | ((u64)caps->panel_h << 32) |
                  ((u64)caps->notch_rows << 16) | (u64)caps->refresh_hz;
    if (x3_out)
        *x3_out = ((u64)(caps->primary_slot & 0xfU)) | ((u64)(caps->cursor_slot & 0xfU) << 4) |
                  ((u64)caps->min_scale_q8 << 8) | ((u64)caps->max_scale_q8 << 16) |
                  ((u64)caps->disp_caps << 32);
}

/* Multi-M-series layer slot table (M1-M3: 0/1; M4-M6: 2/3) & XRGB_IS_ALPHA quirk. */
void hv_csm_display_soc_slots(u32 soc_id, u8 *primary_slot_out, u8 *cursor_slot_out,
                              bool *xrgb_is_alpha_out);

/* Hardware-qualification gate for zero-copy guest arena scanout & HW cursor (T6031). */
bool hv_csm_display_soc_zerocopy_qualified(u32 soc_id);
bool hv_csm_display_zerocopy_qualified(void);

/* Shared strict hardware crash guard validator for OP_DISPLAY_COMMIT (zero DCP mutation). */
int hv_csm_display_validate_commit(const struct hv_csm_display_commit_desc *desc, u32 panel_w,
                                   u32 panel_h,
                                   const struct hv_csm_display_arena arenas[HV_CSM_DISP_MAX_ARENAS],
                                   const struct hv_csm_display_plane_cfg *gop_pri,
                                   const struct hv_csm_display_plane_cfg *cur_pri,
                                   const struct hv_csm_display_plane_cfg *cur_cur,
                                   bool cursor_supported, struct hv_csm_display_plane_cfg *next_pri,
                                   struct hv_csm_display_plane_cfg *next_cur,
                                   struct hv_csm_display_clean_ops *clean_out);

bool hv_csm_display_available(void);
bool hv_csm_display_is_active(void);
u32 hv_csm_display_poll_hz(void);
u64 hv_csm_display_query_caps(void);
int hv_csm_display_init(u64 *mode_word_out);
int hv_csm_display_init_diag(u64 *mode_word_out, u64 *diag_out);
int hv_csm_display_present(u64 flags);
int hv_csm_display_present_diag(u64 flags, u64 *diag_out);
int hv_csm_display_map_arena_diag(u32 arena_id, u32 flags, u64 phys_pa, u64 size_bytes,
                                  u64 *iova_out, u64 *diag_out);
int hv_csm_display_commit_diag(const struct hv_csm_display_commit_desc *desc, u64 *vblank_seq_out,
                               u64 *last_ts_out, u64 *diag_out);
int hv_csm_display_get_caps(u64 arg_x2, u64 *x2_out, u64 *x3_out);
void hv_csm_display_vsync_info(u64 *x1_out, u64 *x2_out, u64 *x3_out);
void hv_csm_display_poll(void);
void hv_csm_display_stats(u64 *x1_out, u64 *x2_out, u64 *x3_out);
/* Best-effort synchronous firmware GOP framebuffer restore (for guest exit/abort/shutdown). */
void hv_csm_display_restore_gop(void);

/* Locked (bhl) HVC entry point for INIT (11), MAP_ARENA (14), and SYNC_WAIT PRESENT/COMMIT. */
bool hv_csm_display_hvc(u64 *regs);
/* Unlocked fast-path gate (ZERO bhl): async PRESENT/COMMIT under display_lock, lockless
 * STATS/GET_CAPS/VSYNC_INFO, -EPERM on non-HVC#0 mutating calls, false to defer to bhl. */
bool hv_csm_display_unlocked_call(bool is_hvc_imm0, u64 *regs);

#ifdef HV_CSM_DISPLAY_HOST_TEST
void hv_csm_display_reset_for_test(void);
void hv_csm_display_set_ram_validator_for_test(bool (*fn)(u64 pa, u64 size));
void hv_csm_display_set_chip_id_for_test(u32 id);
void hv_csm_display_set_zerocopy_override_for_test(int override);
#endif

#endif
