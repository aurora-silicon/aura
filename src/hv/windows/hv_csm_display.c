/* SPDX-License-Identifier: MIT */
/*
 * Multi-M-series standalone CSM ProMotion display controller.
 *
 * Dispatches HV_CSM_CTL_OP_DISPLAY_{INIT,PRESENT,STATS,MAP_ARENA,COMMIT,
 * GET_CAPS,VSYNC_INFO} through a per-generation backend vtable while enforcing
 * standalone Mu + CSM prepared + BSP caller gating on mutating ops, off-bhl
 * lightweight display_lock serialization for async fast-path ops, lockless
 * VSYNC_INFO reads, hardware-verified zero-copy SoC qualification, idempotent
 * initialization, and a permanent fail-closed latch (never latching fatal
 * failure on invalid guest descriptors).
 *
 * Failure & exit scanout semantics:
 *  - In GOP-only mode (OP_DISPLAY_PRESENT), a latched failure leaves the
 *    firmware GOP framebuffer intact on screen.
 *  - When a zero-copy guest arena or hardware cursor is active, standalone
 *    guest exit/abort/shutdown (hv_csm_display_restore_gop()) and recoverable
 *    DCP swap faults whose link remains intact trigger a single bounded
 *    best-effort synchronous restore back to the firmware GOP framebuffer.
 *  - If the DCP transport/link itself dies (e.g., watchdog timeout or framing
 *    fault) while a guest arena is active, DCP cannot accept a restore swap;
 *    EL2 latches failure immediately without hanging, and the last scanned
 *    guest arena remains on screen until reboot.
 */

#include "hv_csm_display.h"
#include "hv_csm_dcp_v14.h"
#include "hv_csm_dcp_v27.h"

#ifndef HV_CSM_DISPLAY_HOST_TEST
#include "hv.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#else
#include <errno.h>
#include <string.h>
bool hv_standalone_mu_active(void);
bool hv_csm_prepared(void);
bool hv_csm_display_prepared(void);
int smp_id(void);
extern int boot_cpu_idx;
#define HV_CSM_CTL_MAGIC                 0x4155524143534D43ULL
#define HV_CSM_CTL_ACK                   0x4155524143534D41ULL
#define HV_CSM_CTL_OP_DISPLAY_INIT       11ULL
#define HV_CSM_CTL_OP_DISPLAY_PRESENT    12ULL
#define HV_CSM_CTL_OP_DISPLAY_STATS      13ULL
#define HV_CSM_CTL_OP_DISPLAY_MAP_ARENA  14ULL
#define HV_CSM_CTL_OP_DISPLAY_COMMIT     15ULL
#define HV_CSM_CTL_OP_DISPLAY_GET_CAPS   16ULL
#define HV_CSM_CTL_OP_DISPLAY_VSYNC_INFO 17ULL
#define HV_CSM_CTL_CAP_DISPLAY_ZEROCOPY  BIT(8)
#define HV_CSM_CTL_CAP_DISPLAY_CURSOR    BIT(9)
#define HV_CSM_CTL_CAP_DISPLAY_ASYNC     BIT(10)
#ifndef SZ_16K
#define SZ_16K 0x4000U
#endif
#ifndef T8103
#define T8103 0x8103
#endif
#ifndef T8112
#define T8112 0x8112
#endif
#ifndef T8122
#define T8122 0x8122
#endif
#ifndef T8132
#define T8132 0x8132
#endif
#ifndef T8140
#define T8140 0x8140
#endif
#ifndef T8142
#define T8142 0x8142
#endif
#ifndef T8152
#define T8152 0x8152
#endif
#ifndef T6000
#define T6000 0x6000
#endif
#ifndef T6001
#define T6001 0x6001
#endif
#ifndef T6002
#define T6002 0x6002
#endif
#ifndef T6020
#define T6020 0x6020
#endif
#ifndef T6021
#define T6021 0x6021
#endif
#ifndef T6022
#define T6022 0x6022
#endif
#ifndef T6030
#define T6030 0x6030
#endif
#ifndef T6031
#define T6031 0x6031
#endif
#ifndef T6032
#define T6032 0x6032
#endif
#ifndef T6034
#define T6034 0x6034
#endif
#ifndef T6040
#define T6040 0x6040
#endif
#ifndef T6041
#define T6041 0x6041
#endif
#ifndef T6050
#define T6050 0x6050
#endif
#ifndef T6051
#define T6051 0x6051
#endif
#endif

static const struct hv_csm_display_ops *const display_backends[] = {
    &hv_csm_dcp_v14_ops,
    &hv_csm_dcp_v27_ops,
};

#ifndef HV_CSM_DISPLAY_HOST_TEST
static DECLARE_SPINLOCK(display_lock);
static bool display_lock_held;
static inline void display_lock_acquire(void)
{
    spin_lock(&display_lock);
    __atomic_store_n(&display_lock_held, true, __ATOMIC_RELEASE);
}
static inline void display_lock_release(void)
{
    __atomic_store_n(&display_lock_held, false, __ATOMIC_RELEASE);
    spin_unlock(&display_lock);
}
static inline bool display_lock_is_held(void)
{
    return __atomic_load_n(&display_lock_held, __ATOMIC_ACQUIRE);
}
#else
static bool (*test_ram_validator)(u64 pa, u64 size);
static u32 test_chip_id = T6031;
static int test_zerocopy_override = -1;
static inline void display_lock_acquire(void)
{
}
static inline void display_lock_release(void)
{
}
static inline bool display_lock_is_held(void)
{
    return false;
}
#endif

static const struct hv_csm_display_ops *active_ops;
static enum hv_csm_display_state display_state = HV_CSM_DISP_STATE_UNPROBED;
static u64 cached_mode_word;
static int latched_errno;
static u64 latched_diag;

void hv_csm_display_soc_slots(u32 soc_id, u8 *primary_slot_out, u8 *cursor_slot_out,
                              bool *xrgb_is_alpha_out)
{
    u8 primary = 0U;
    u8 cursor = 1U;
    bool xrgb_alpha = false;

    switch (soc_id) {
        case T8132:
        case T6040:
        case T8140:
        case T6050:
        case T6051:
        case T8152:
            primary = 2U;
            cursor = 3U;
            break;
        case T6041:
        case T8142: /* H17G */
            primary = 2U;
            cursor = 3U;
            xrgb_alpha = true;
            break;
        case T8103:
        case T6000:
        case T6001:
        case T6002:
        case T8112:
        case T6020:
        case T6021:
        case T6022:
        case T8122:
        case T6030:
        case T6031:
        case T6032:
        case T6034:
        default:
            primary = 0U;
            cursor = 1U;
            break;
    }

    if (primary_slot_out)
        *primary_slot_out = primary;
    if (cursor_slot_out)
        *cursor_slot_out = cursor;
    if (xrgb_is_alpha_out)
        *xrgb_is_alpha_out = xrgb_alpha;
}

bool hv_csm_display_soc_zerocopy_qualified(u32 soc_id)
{
    /* Only hardware-verified SoCs advertise direct zero-copy guest arena scanout & HW cursor
     * (where an unrecoverable transport fault can leave the panel on a guest arena). GOP-backed
     * 120 Hz ProMotion (CAP_PROMOTION_120) continues to work on all probed SoCs. */
    return soc_id == T6031;
}

bool hv_csm_display_zerocopy_qualified(void)
{
#ifndef HV_CSM_DISPLAY_HOST_TEST
    return hv_csm_display_soc_zerocopy_qualified(chip_id);
#else
    if (test_zerocopy_override >= 0)
        return test_zerocopy_override != 0;
    return hv_csm_display_soc_zerocopy_qualified(test_chip_id);
#endif
}

static bool rect_in_bounds(const struct hv_csm_disp_rect *r, u32 bound_w, u32 bound_h, u32 min_dim)
{
    if (r->w < min_dim || r->h < min_dim)
        return false;
    if (r->x > bound_w || r->w > bound_w - r->x)
        return false;
    if (r->y > bound_h || r->h > bound_h - r->y)
        return false;
    return true;
}

static bool rect_inside_rect(const struct hv_csm_disp_rect *inner,
                             const struct hv_csm_disp_rect *outer, u32 min_dim)
{
    if (inner->w < min_dim || inner->h < min_dim)
        return false;
    if (inner->x < outer->x || inner->y < outer->y)
        return false;
    u32 outer_r = outer->x + outer->w;
    u32 outer_b = outer->y + outer->h;
    if (inner->x > outer_r || inner->w > outer_r - inner->x)
        return false;
    if (inner->y > outer_b || inner->h > outer_b - inner->y)
        return false;
    return true;
}

static bool scale_ratio_valid(const struct hv_csm_disp_rect *src,
                              const struct hv_csm_disp_rect *dst)
{
    /* Hardware scaler bounds: 0.5x downscale .. 4.0x upscale in both axes. */
    if ((u64)src->w > (u64)dst->w * 2ULL || (u64)dst->w > (u64)src->w * 4ULL)
        return false;
    if ((u64)src->h > (u64)dst->h * 2ULL || (u64)dst->h > (u64)src->h * 4ULL)
        return false;
    return true;
}

int hv_csm_display_validate_commit(const struct hv_csm_display_commit_desc *desc, u32 panel_w,
                                   u32 panel_h,
                                   const struct hv_csm_display_arena arenas[HV_CSM_DISP_MAX_ARENAS],
                                   const struct hv_csm_display_plane_cfg *gop_pri,
                                   const struct hv_csm_display_plane_cfg *cur_pri,
                                   const struct hv_csm_display_plane_cfg *cur_cur,
                                   bool cursor_supported, struct hv_csm_display_plane_cfg *next_pri,
                                   struct hv_csm_display_plane_cfg *next_cur,
                                   struct hv_csm_display_clean_ops *clean_out)
{
    if (!desc || !arenas || !gop_pri || !cur_pri || !cur_cur || !next_pri || !next_cur ||
        !clean_out)
        return -EINVAL;

    memset(clean_out, 0, sizeof(*clean_out));

    if (desc->version != HV_CSM_DISP_COMMIT_VERSION)
        return -EINVAL;
    if ((desc->flags & ~HV_CSM_DISP_COMMIT_KNOWN_FLAGS) != 0U)
        return -EINVAL;
    if (desc->pri_rsvd != 0U || desc->reserved != 0U)
        return -EINVAL;

    bool poll_only = (desc->flags & HV_CSM_DISP_COMMIT_POLL_ONLY) != 0U;
    bool restore_gop = (desc->flags & HV_CSM_DISP_COMMIT_RESTORE_GOP) != 0U;
    bool pri_upd = (desc->flags & HV_CSM_DISP_COMMIT_PRIMARY_UPDATE) != 0U;
    bool cur_upd = (desc->flags & HV_CSM_DISP_COMMIT_CURSOR_UPDATE) != 0U;
    bool pri_clean = (desc->flags & HV_CSM_DISP_COMMIT_CPU_DIRTY_CLEAN) != 0U;
    bool cur_clean = (desc->flags & HV_CSM_DISP_COMMIT_CURSOR_CLEAN) != 0U;
    bool sync_wait = (desc->flags & HV_CSM_DISP_COMMIT_SYNC_WAIT) != 0U;

    if (poll_only) {
        if (restore_gop || pri_upd || cur_upd || pri_clean || cur_clean || sync_wait)
            return -EINVAL;
        *next_pri = *cur_pri;
        *next_cur = *cur_cur;
        return 0;
    }

    if (restore_gop) {
        if (pri_upd || cur_upd || pri_clean || cur_clean)
            return -EINVAL;
        *next_pri = *gop_pri;
        memset(next_cur, 0, sizeof(*next_cur));
        next_cur->visible = false;
        return 0;
    }

    *next_pri = *cur_pri;
    *next_cur = *cur_cur;

    if (pri_upd) {
        if (desc->pri_arena_id >= HV_CSM_DISP_MAX_ARENAS || !arenas[desc->pri_arena_id].mapped)
            return -EINVAL;
        if (desc->pri_format != HV_CSM_DISP_FMT_BGRA8888 &&
            desc->pri_format != HV_CSM_DISP_FMT_L10R)
            return -EINVAL;
        if (desc->pri_colorspace != 0U && desc->pri_colorspace != HV_CSM_DISP_CS_BT709 &&
            desc->pri_colorspace != HV_CSM_DISP_CS_P3_D65)
            return -EINVAL;
        if (desc->pri_surf_w < 32U || desc->pri_surf_h < 32U || desc->pri_surf_w > 16384U ||
            desc->pri_surf_h > 16384U)
            return -EINVAL;
        if ((desc->pri_pitch & 63U) != 0U || desc->pri_pitch < desc->pri_surf_w * 4U)
            return -EINVAL;

        u64 surf_bytes = (u64)desc->pri_pitch * (u64)desc->pri_surf_h;
        const struct hv_csm_display_arena *a = &arenas[desc->pri_arena_id];
        if (!surf_bytes || surf_bytes > 0xffffffffULL)
            return -EINVAL;
        if ((desc->pri_offset & 63ULL) != 0ULL || ((a->iova + desc->pri_offset) & 63ULL) != 0ULL)
            return -EINVAL;
        if (desc->pri_offset > a->size || surf_bytes > a->size - desc->pri_offset)
            return -EINVAL;

        if (!rect_in_bounds(&desc->pri_src, desc->pri_surf_w, desc->pri_surf_h, 1U))
            return -EINVAL;
        if (!rect_in_bounds(&desc->pri_dst, panel_w, panel_h, 32U))
            return -EINVAL;
        if (!scale_ratio_valid(&desc->pri_src, &desc->pri_dst))
            return -EINVAL;

        next_pri->visible = true;
        next_pri->is_premultiplied = true;
        next_pri->format = desc->pri_format;
        next_pri->colorspace =
            desc->pri_colorspace ? (u8)desc->pri_colorspace : (u8)HV_CSM_DISP_CS_P3_D65;
        next_pri->phys = a->phys + desc->pri_offset;
        next_pri->iova = a->iova + desc->pri_offset;
        next_pri->surf_w = desc->pri_surf_w;
        next_pri->surf_h = desc->pri_surf_h;
        next_pri->pitch = desc->pri_pitch;
        next_pri->src = desc->pri_src;
        next_pri->dst = desc->pri_dst;
    }

    if (cur_upd) {
        if (desc->cur_visible > 1U)
            return -EINVAL;
        if (desc->cur_visible == 0U) {
            memset(next_cur, 0, sizeof(*next_cur));
            next_cur->visible = false;
        } else {
            if (!cursor_supported)
                return -EOPNOTSUPP;
            if (desc->cur_alpha_mode != HV_CSM_DISP_ALPHA_STRAIGHT &&
                desc->cur_alpha_mode != HV_CSM_DISP_ALPHA_PREMULT)
                return -EINVAL;
            if (desc->cur_arena_id >= HV_CSM_DISP_MAX_ARENAS || !arenas[desc->cur_arena_id].mapped)
                return -EINVAL;
            if (desc->cur_surf_w < 32U || desc->cur_surf_h < 32U || desc->cur_surf_w > 16384U ||
                desc->cur_surf_h > 16384U)
                return -EINVAL;
            if ((desc->cur_pitch & 63U) != 0U || (u32)desc->cur_pitch < (u32)desc->cur_surf_w * 4U)
                return -EINVAL;

            u64 cur_bytes = (u64)desc->cur_pitch * (u64)desc->cur_surf_h;
            const struct hv_csm_display_arena *ca = &arenas[desc->cur_arena_id];
            if (!cur_bytes || cur_bytes > 0xffffffffULL)
                return -EINVAL;
            if ((desc->cur_offset & 63U) != 0U ||
                ((ca->iova + (u64)desc->cur_offset) & 63ULL) != 0ULL)
                return -EINVAL;
            if ((u64)desc->cur_offset > ca->size || cur_bytes > ca->size - (u64)desc->cur_offset)
                return -EINVAL;

            if (!rect_in_bounds(&desc->cur_src, desc->cur_surf_w, desc->cur_surf_h, 1U))
                return -EINVAL;
            if (!rect_inside_rect(&desc->cur_dst, &next_pri->dst, 32U))
                return -EINVAL;
            if (!scale_ratio_valid(&desc->cur_src, &desc->cur_dst))
                return -EINVAL;

            next_cur->visible = true;
            next_cur->is_premultiplied = (desc->cur_alpha_mode == HV_CSM_DISP_ALPHA_PREMULT);
            next_cur->format = HV_CSM_DISP_FMT_BGRA8888;
            next_cur->colorspace =
                next_pri->colorspace ? next_pri->colorspace : (u8)HV_CSM_DISP_CS_P3_D65;
            next_cur->phys = ca->phys + (u64)desc->cur_offset;
            next_cur->iova = ca->iova + (u64)desc->cur_offset;
            next_cur->surf_w = desc->cur_surf_w;
            next_cur->surf_h = desc->cur_surf_h;
            next_cur->pitch = desc->cur_pitch;
            next_cur->src = desc->cur_src;
            next_cur->dst = desc->cur_dst;
        }
    } else if (next_cur->visible) {
        /* If primary_dst moved/shrunk, ensure the active cursor stays strictly inside it. */
        if (!rect_inside_rect(&next_cur->dst, &next_pri->dst, 32U))
            return -EINVAL;
    }

    if (pri_clean) {
        if (desc->pri_dirty_y0 > desc->pri_dirty_y1 || (u32)desc->pri_dirty_y1 > next_pri->surf_h)
            return -EINVAL;
        if (desc->pri_dirty_y1 > desc->pri_dirty_y0) {
            clean_out->clean_pri = true;
            clean_out->pri_phys = next_pri->phys + (u64)desc->pri_dirty_y0 * (u64)next_pri->pitch;
            clean_out->pri_size =
                (size_t)((u64)(desc->pri_dirty_y1 - desc->pri_dirty_y0) * (u64)next_pri->pitch);
        }
    }

    if (cur_clean && next_cur->visible) {
        clean_out->clean_cur = true;
        clean_out->cur_phys = next_cur->phys;
        clean_out->cur_size = (size_t)((u64)next_cur->surf_h * (u64)next_cur->pitch);
    }

    return 0;
}

static bool display_validate_guest_ram(u64 pa, u64 size, bool fast_path)
{
    if (!pa || !size || pa > UINT64_MAX - size)
        return false;
#ifndef HV_CSM_DISPLAY_HOST_TEST
    return fast_path ? hv_standalone_guest_ram_fast_valid(pa, size)
                     : hv_standalone_guest_ram_valid(pa, size);
#else
    (void)fast_path;
    return test_ram_validator ? test_ram_validator(pa, size) : true;
#endif
}

static int display_read_commit_desc(u64 desc_pa, struct hv_csm_display_commit_desc *out)
{
    if (!out || !desc_pa || (desc_pa & 63ULL) != 0ULL)
        return -EINVAL;
    if (!display_validate_guest_ram(desc_pa, sizeof(*out), true))
        return -EINVAL;
    memcpy(out, (const void *)(uintptr_t)desc_pa, sizeof(*out));
    return 0;
}

static void display_latch_failure(int err, u64 diag)
{
    if (err >= 0)
        err = -EIO;
    if (__atomic_load_n(&display_state, __ATOMIC_ACQUIRE) != HV_CSM_DISP_STATE_FAILED) {
        latched_errno = err;
        latched_diag = diag;
        __atomic_store_n(&display_state, HV_CSM_DISP_STATE_FAILED, __ATOMIC_RELEASE);
    }
}

static bool backend_is_failed(const struct hv_csm_display_ops *ops)
{
    if (!ops || !ops->stats)
        return false;
    struct hv_csm_display_stats st = {0};
    ops->stats(&st);
    return st.state == HV_CSM_DISP_STATE_FAILED;
}

bool hv_csm_display_available(void)
{
    if (!hv_standalone_mu_active())
        return false;
    if (boot_cpu_idx < 0 || smp_id() != boot_cpu_idx)
        return false;

    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    if (cur != HV_CSM_DISP_STATE_UNPROBED)
        return cur == HV_CSM_DISP_STATE_READY || cur == HV_CSM_DISP_STATE_ACTIVE;

    for (size_t i = 0; i < ARRAY_SIZE(display_backends); i++) {
        const struct hv_csm_display_ops *ops = display_backends[i];
        if (ops && ops->probe && ops->probe()) {
            __atomic_store_n(&active_ops, ops, __ATOMIC_RELEASE);
            __atomic_store_n(&display_state, HV_CSM_DISP_STATE_READY, __ATOMIC_RELEASE);
            return true;
        }
    }

    __atomic_store_n(&active_ops, NULL, __ATOMIC_RELEASE);
    __atomic_store_n(&display_state, HV_CSM_DISP_STATE_UNSUPPORTED, __ATOMIC_RELEASE);
    return false;
}

bool hv_csm_display_is_active(void)
{
    return __atomic_load_n(&display_state, __ATOMIC_ACQUIRE) == HV_CSM_DISP_STATE_ACTIVE;
}

u32 hv_csm_display_poll_hz(void)
{
    if (__atomic_load_n(&display_state, __ATOMIC_ACQUIRE) != HV_CSM_DISP_STATE_ACTIVE)
        return 0U;
    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (!ops || !ops->poll_hz)
        return 0U;
    return ops->poll_hz();
}

u64 hv_csm_display_query_caps(void)
{
    if (!hv_csm_display_available())
        return 0ULL;
    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (!ops || !ops->get_caps)
        return 0ULL;
    struct hv_csm_display_caps caps = {0};
    if (ops->get_caps(&caps) < 0)
        return 0ULL;
    u64 bits = HV_CSM_CTL_CAP_DISPLAY_ASYNC;
    if (hv_csm_display_zerocopy_qualified()) {
        bits |= HV_CSM_CTL_CAP_DISPLAY_ZEROCOPY;
        if (caps.disp_caps & HV_CSM_DISP_CAP_CURSOR)
            bits |= HV_CSM_CTL_CAP_DISPLAY_CURSOR;
    }
    return bits;
}

int hv_csm_display_init_diag(u64 *mode_word_out, u64 *diag_out)
{
    if (mode_word_out)
        *mode_word_out = 0;
    if (diag_out)
        *diag_out = 0;

    if (!hv_csm_display_prepared()) {
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 1U, 0U, EPERM);
        return -EPERM;
    }

    display_lock_acquire();

    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    if (cur == HV_CSM_DISP_STATE_ACTIVE) {
        if (mode_word_out)
            *mode_word_out = cached_mode_word;
        display_lock_release();
        return 0;
    }

    if (cur == HV_CSM_DISP_STATE_FAILED) {
        if (diag_out)
            *diag_out = latched_diag;
        int err = latched_errno;
        display_lock_release();
        return err;
    }

    if (cur == HV_CSM_DISP_STATE_UNPROBED)
        (void)hv_csm_display_available();

    cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (cur != HV_CSM_DISP_STATE_READY || !ops || !ops->init) {
        if (diag_out)
            *diag_out =
                hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 2U, (u16)cur, ENODEV);
        display_lock_release();
        return -ENODEV;
    }

    struct hv_csm_display_mode mode = {0};
    int ret = ops->init(&mode);
    if (ret < 0) {
        u64 d = ops->last_diag ? ops->last_diag() : 0ULL;
        if (!d)
            d = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 3U, 0U, (u32)(-ret));
        display_latch_failure(ret, d);
        if (diag_out)
            *diag_out = latched_diag;
        int err = latched_errno;
        display_lock_release();
        return err;
    }

    if (!mode.width || !mode.height || !mode.refresh_hz || mode.width > 0xffffU ||
        mode.height > 0xffffU || mode.refresh_hz > 0xffffU) {
        display_latch_failure(-EIO, hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 4U,
                                                             (u16)(mode.refresh_hz & 0xffffU),
                                                             mode.width & 0xffffffU));
        if (diag_out)
            *diag_out = latched_diag;
        int err = latched_errno;
        display_lock_release();
        return err;
    }

    cached_mode_word = hv_csm_display_pack_mode(mode.width, mode.height, mode.refresh_hz);
    __atomic_store_n(&display_state, HV_CSM_DISP_STATE_ACTIVE, __ATOMIC_RELEASE);
    if (mode_word_out)
        *mode_word_out = cached_mode_word;
    display_lock_release();
    return 0;
}

int hv_csm_display_init(u64 *mode_word_out)
{
    return hv_csm_display_init_diag(mode_word_out, NULL);
}

int hv_csm_display_present_diag(u64 flags, u64 *diag_out)
{
    if (diag_out)
        *diag_out = 0;

    if (!hv_csm_display_prepared()) {
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 5U, 0U, EPERM);
        return -EPERM;
    }

    display_lock_acquire();

    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    if (cur == HV_CSM_DISP_STATE_FAILED) {
        if (diag_out)
            *diag_out = latched_diag;
        int err = latched_errno;
        display_lock_release();
        return err;
    }

    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (cur != HV_CSM_DISP_STATE_ACTIVE || !ops || !ops->present) {
        if (diag_out)
            *diag_out =
                hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 6U, (u16)cur, ENODEV);
        display_lock_release();
        return -ENODEV;
    }

    if (flags & ~(HV_CSM_DISP_PRESENT_POLL_ONLY | HV_CSM_DISP_PRESENT_SYNC_WAIT)) {
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 7U,
                                                 (u16)(flags & 0xffffU), EINVAL);
        display_lock_release();
        return -EINVAL;
    }

    int ret = ops->present(flags);
    if (ret < 0) {
        if (backend_is_failed(ops)) {
            u64 d = ops->last_diag ? ops->last_diag() : 0ULL;
            if (!d)
                d = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 8U, 0U, (u32)(-ret));
            display_latch_failure(ret, d);
            if (diag_out)
                *diag_out = latched_diag;
            int err = latched_errno;
            display_lock_release();
            return err;
        }
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 8U, 0U, (u32)(-ret));
        display_lock_release();
        return ret;
    }
    display_lock_release();
    return ret;
}

int hv_csm_display_present(u64 flags)
{
    return hv_csm_display_present_diag(flags, NULL);
}

int hv_csm_display_map_arena_diag(u32 arena_id, u32 flags, u64 phys_pa, u64 size_bytes,
                                  u64 *iova_out, u64 *diag_out)
{
    if (iova_out)
        *iova_out = 0;
    if (diag_out)
        *diag_out = 0;

    if (!hv_csm_display_prepared()) {
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 9U, 0U, EPERM);
        return -EPERM;
    }

    display_lock_acquire();

    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    if (cur == HV_CSM_DISP_STATE_FAILED) {
        if (diag_out)
            *diag_out = latched_diag;
        int err = latched_errno;
        display_lock_release();
        return err;
    }

    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (cur != HV_CSM_DISP_STATE_ACTIVE || !ops || !ops->map_arena) {
        if (diag_out)
            *diag_out =
                hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 10U, (u16)cur, ENODEV);
        display_lock_release();
        return -ENODEV;
    }

    if (!hv_csm_display_zerocopy_qualified()) {
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 10U, (u16)arena_id,
                                                 EOPNOTSUPP);
        display_lock_release();
        return -EOPNOTSUPP;
    }

    if (arena_id >= HV_CSM_DISP_MAX_ARENAS || flags != 0U || !size_bytes ||
        size_bytes > HV_CSM_DISP_MAX_ARENA_SIZE || (size_bytes & (SZ_16K - 1ULL)) != 0ULL ||
        !phys_pa || (phys_pa & (SZ_16K - 1ULL)) != 0ULL || phys_pa > UINT64_MAX - size_bytes ||
        !display_validate_guest_ram(phys_pa, size_bytes, false)) {
        if (diag_out)
            *diag_out =
                hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 11U, (u16)arena_id, EINVAL);
        display_lock_release();
        return -EINVAL;
    }

    u64 mapped_iova = 0ULL;
    u64 op_diag = 0ULL;
    int ret = ops->map_arena(arena_id, flags, phys_pa, size_bytes, &mapped_iova, &op_diag);
    if (ret < 0) {
        if (backend_is_failed(ops)) {
            u64 d = op_diag ? op_diag : (ops->last_diag ? ops->last_diag() : 0ULL);
            if (!d)
                d = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 12U, (u16)arena_id,
                                             (u32)(-ret));
            display_latch_failure(ret, d);
            if (diag_out)
                *diag_out = latched_diag;
            int err = latched_errno;
            display_lock_release();
            return err;
        }
        if (diag_out)
            *diag_out = op_diag ? op_diag
                                : hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 12U,
                                                           (u16)arena_id, (u32)(-ret));
        display_lock_release();
        return ret;
    }

    if (iova_out)
        *iova_out = mapped_iova;
    display_lock_release();
    return 0;
}

int hv_csm_display_commit_diag(const struct hv_csm_display_commit_desc *desc, u64 *vblank_seq_out,
                               u64 *last_ts_out, u64 *diag_out)
{
    if (vblank_seq_out)
        *vblank_seq_out = 0;
    if (last_ts_out)
        *last_ts_out = 0;
    if (diag_out)
        *diag_out = 0;

    if (!hv_csm_display_prepared()) {
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 13U, 0U, EPERM);
        return -EPERM;
    }
    if (!desc) {
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 14U, 0U, EINVAL);
        return -EINVAL;
    }

    display_lock_acquire();

    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);

    if (cur == HV_CSM_DISP_STATE_FAILED) {
        if ((desc->flags & HV_CSM_DISP_COMMIT_RESTORE_GOP) != 0U && ops && ops->restore_gop) {
            if (desc->version != HV_CSM_DISP_COMMIT_VERSION ||
                (desc->flags & ~HV_CSM_DISP_COMMIT_KNOWN_FLAGS) != 0U || desc->pri_rsvd != 0U ||
                desc->reserved != 0U ||
                (desc->flags &
                 (HV_CSM_DISP_COMMIT_PRIMARY_UPDATE | HV_CSM_DISP_COMMIT_CURSOR_UPDATE |
                  HV_CSM_DISP_COMMIT_CPU_DIRTY_CLEAN | HV_CSM_DISP_COMMIT_CURSOR_CLEAN |
                  HV_CSM_DISP_COMMIT_POLL_ONLY)) != 0U) {
                if (diag_out)
                    *diag_out =
                        hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 14U, 0U, EINVAL);
                display_lock_release();
                return -EINVAL;
            }
            int rret = ops->restore_gop();
            if (ops->vsync_info) {
                struct hv_csm_display_vsync_info vi = {0};
                ops->vsync_info(&vi);
                if (vblank_seq_out)
                    *vblank_seq_out = vi.vblank_seq;
                if (last_ts_out)
                    *last_ts_out = vi.last_d594_24mhz;
            }
            if (rret == 0) {
                display_lock_release();
                return 0;
            }
            if (diag_out)
                *diag_out = latched_diag;
            int err = latched_errno ? latched_errno : rret;
            display_lock_release();
            return err;
        }
        if (ops && ops->vsync_info) {
            struct hv_csm_display_vsync_info vi = {0};
            ops->vsync_info(&vi);
            if (vblank_seq_out)
                *vblank_seq_out = vi.vblank_seq;
        }
        if (diag_out)
            *diag_out = latched_diag;
        int err = latched_errno;
        display_lock_release();
        return err;
    }

    if (cur != HV_CSM_DISP_STATE_ACTIVE || !ops || !ops->commit) {
        if (diag_out)
            *diag_out =
                hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 15U, (u16)cur, ENODEV);
        display_lock_release();
        return -ENODEV;
    }

    if (!hv_csm_display_zerocopy_qualified() &&
        (desc->flags & (HV_CSM_DISP_COMMIT_PRIMARY_UPDATE | HV_CSM_DISP_COMMIT_CURSOR_UPDATE)) !=
            0U) {
        if (ops->vsync_info) {
            struct hv_csm_display_vsync_info vi = {0};
            ops->vsync_info(&vi);
            if (vblank_seq_out)
                *vblank_seq_out = vi.vblank_seq;
            if (last_ts_out)
                *last_ts_out = vi.last_d594_24mhz;
        }
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 15U,
                                                 (u16)(desc->flags & 0xffffU), EOPNOTSUPP);
        display_lock_release();
        return -EOPNOTSUPP;
    }

    u64 vseq = 0ULL, lts = 0ULL, op_diag = 0ULL;
    int ret = ops->commit(desc, &vseq, &lts, &op_diag);
    if (vblank_seq_out)
        *vblank_seq_out = vseq;
    if (last_ts_out)
        *last_ts_out = lts;

    if (ret < 0) {
        if (backend_is_failed(ops)) {
            u64 d = op_diag ? op_diag : (ops->last_diag ? ops->last_diag() : 0ULL);
            if (!d)
                d = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 16U, 0U, (u32)(-ret));
            display_latch_failure(ret, d);
            if (diag_out)
                *diag_out = latched_diag;
            int err = latched_errno;
            display_lock_release();
            return err;
        }
        /* Non-fatal validation error (-EINVAL) or v14 cursor fail-closed probe (-EOPNOTSUPP). */
        if (diag_out)
            *diag_out = op_diag ? op_diag
                                : hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 16U, 0U,
                                                           (u32)(-ret));
        display_lock_release();
        return ret;
    }

    display_lock_release();
    return ret;
}

int hv_csm_display_get_caps(u64 arg_x2, u64 *x2_out, u64 *x3_out)
{
    if (x2_out)
        *x2_out = 0;
    if (x3_out)
        *x3_out = 0;

    if (!hv_standalone_mu_active() || !hv_csm_prepared())
        return -EPERM;
    if (arg_x2 != 0ULL)
        return -EINVAL;

    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    if (cur == HV_CSM_DISP_STATE_UNPROBED && boot_cpu_idx >= 0 && smp_id() == boot_cpu_idx) {
        (void)hv_csm_display_available();
        cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    }

    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if ((cur != HV_CSM_DISP_STATE_READY && cur != HV_CSM_DISP_STATE_ACTIVE) || !ops ||
        !ops->get_caps)
        return -ENODEV;

    struct hv_csm_display_caps caps = {0};
    int ret = ops->get_caps(&caps);
    if (ret < 0)
        return ret;
    if (!hv_csm_display_zerocopy_qualified())
        caps.disp_caps &= ~HV_CSM_DISP_CAP_CURSOR;

    hv_csm_display_pack_caps(&caps, x2_out, x3_out);
    return 0;
}

/* Strictly lockless read callable from any vCPU (BSP or AP). */
void hv_csm_display_vsync_info(u64 *x1_out, u64 *x2_out, u64 *x3_out)
{
    if (x1_out)
        *x1_out = 0;
    if (x2_out)
        *x2_out = 0;
    if (x3_out)
        *x3_out = 0;

    if (!hv_standalone_mu_active() || !hv_csm_prepared())
        return;

    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);

    struct hv_csm_display_vsync_info vi = {0};
    if (ops && ops->vsync_info)
        ops->vsync_info(&vi);

    u64 state_bits;
    switch (cur) {
        case HV_CSM_DISP_STATE_READY:
            state_bits = HV_CSM_DISP_VSYNC_STATE_INIT;
            break;
        case HV_CSM_DISP_STATE_ACTIVE:
            state_bits = HV_CSM_DISP_VSYNC_STATE_ACTIVE;
            break;
        case HV_CSM_DISP_STATE_FAILED:
            state_bits = HV_CSM_DISP_VSYNC_STATE_FAILED;
            break;
        case HV_CSM_DISP_STATE_UNPROBED:
        case HV_CSM_DISP_STATE_UNSUPPORTED:
        default:
            state_bits = HV_CSM_DISP_VSYNC_STATE_OFF;
            break;
    }

    if ((vi.state_flags & 0xfULL) == HV_CSM_DISP_VSYNC_STATE_FAILED)
        state_bits = HV_CSM_DISP_VSYNC_STATE_FAILED;

    u64 flags = (vi.state_flags & ~0xfULL) | state_bits;
    if (state_bits != HV_CSM_DISP_VSYNC_STATE_ACTIVE)
        flags &= ~(HV_CSM_DISP_VSYNC_SWAP_INFLIGHT | HV_CSM_DISP_VSYNC_PENDING);

    if (x1_out)
        *x1_out = vi.vblank_seq;
    if (x2_out)
        *x2_out = vi.last_d594_24mhz;
    if (x3_out)
        *x3_out = flags;
}

void hv_csm_display_poll(void)
{
    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (__atomic_load_n(&display_state, __ATOMIC_ACQUIRE) != HV_CSM_DISP_STATE_ACTIVE || !ops ||
        !ops->poll)
        return;
    if (!hv_csm_display_prepared())
        return;

    display_lock_acquire();
    if (__atomic_load_n(&display_state, __ATOMIC_ACQUIRE) == HV_CSM_DISP_STATE_ACTIVE) {
        ops->poll();
        if (backend_is_failed(ops)) {
            u64 d = ops->last_diag ? ops->last_diag() : 0ULL;
            display_latch_failure(-ETIMEDOUT, d);
        }
    }
    display_lock_release();
}

void hv_csm_display_restore_gop(void)
{
    if (!hv_standalone_mu_active() || boot_cpu_idx < 0 || smp_id() != boot_cpu_idx)
        return;
    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    if ((cur != HV_CSM_DISP_STATE_ACTIVE && cur != HV_CSM_DISP_STATE_FAILED) || !ops ||
        !ops->restore_gop)
        return;
    /* Avoid recursive deadlock if EL2 panicked while already holding display_lock. */
    if (display_lock_is_held())
        return;

    display_lock_acquire();
    (void)ops->restore_gop();
    if (cur == HV_CSM_DISP_STATE_ACTIVE && backend_is_failed(ops)) {
        u64 d = ops->last_diag ? ops->last_diag() : 0ULL;
        display_latch_failure(-EIO, d);
    }
    display_lock_release();
}

/* Strictly read-only / atomic-safe for unlocked HV_CSM_CTL_OP_DISPLAY_STATS reads. */
void hv_csm_display_stats(u64 *x1_out, u64 *x2_out, u64 *x3_out)
{
    struct hv_csm_display_stats st = {0};
    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    u8 state = (u8)cur;

    if (!hv_csm_display_prepared()) {
        if (x1_out)
            *x1_out = 0;
        if (x2_out)
            *x2_out = ((u64)HV_CSM_DISP_STATE_UNSUPPORTED << 56);
        if (x3_out)
            *x3_out = 0;
        return;
    }

    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (ops && ops->stats) {
        ops->stats(&st);
        if (cur == HV_CSM_DISP_STATE_FAILED || st.state == HV_CSM_DISP_STATE_FAILED)
            state = HV_CSM_DISP_STATE_FAILED;
        else
            state = st.state;
    }

    if (x1_out)
        *x1_out = st.swaps_completed;
    if (x2_out)
        *x2_out = (st.coalesced_count & 0x00ffffffffffffffULL) | ((u64)state << 56);
    if (x3_out)
        *x3_out = (u64)st.max_swap_us | ((u64)st.last_swap_us << 32);
}

bool hv_csm_display_unlocked_call(bool is_hvc_imm0, u64 *regs)
{
    if (!regs || regs[0] != HV_CSM_CTL_MAGIC)
        return false;

    u64 op = regs[1];
    if (op < HV_CSM_CTL_OP_DISPLAY_INIT || op > HV_CSM_CTL_OP_DISPLAY_VSYNC_INFO)
        return false;

    /* Read-only / lockless ops run directly without bhl. */
    if (op == HV_CSM_CTL_OP_DISPLAY_STATS) {
        u64 x1 = 0, x2 = 0, x3 = 0;
        hv_csm_display_stats(&x1, &x2, &x3);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = x1;
        regs[2] = x2;
        regs[3] = x3;
        return true;
    }
    if (op == HV_CSM_CTL_OP_DISPLAY_GET_CAPS) {
        u64 x2 = 0, x3 = 0;
        int ret = hv_csm_display_get_caps(regs[2], &x2, &x3);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)ret;
        regs[2] = (ret == 0) ? x2 : 0ULL;
        regs[3] = (ret == 0) ? x3 : 0ULL;
        return true;
    }
    if (op == HV_CSM_CTL_OP_DISPLAY_VSYNC_INFO) {
        u64 x1 = 0, x2 = 0, x3 = 0;
        hv_csm_display_vsync_info(&x1, &x2, &x3);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = x1;
        regs[2] = x2;
        regs[3] = x3;
        return true;
    }

    /* Mutating ops require HVC #0; reject SMC or non-zero HVC immediate with zero HW touches. */
    if (!is_hvc_imm0) {
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)(-EPERM);
        regs[2] = 0;
        regs[3] = 0;
        return true;
    }

    /* INIT and MAP_ARENA defer to bhl via hv_exc_entry() -> hv_csm_display_hvc(). */
    if (op == HV_CSM_CTL_OP_DISPLAY_INIT || op == HV_CSM_CTL_OP_DISPLAY_MAP_ARENA)
        return false;

    /* Non-SYNC_WAIT PRESENT runs off bhl under lightweight display_lock. */
    if (op == HV_CSM_CTL_OP_DISPLAY_PRESENT) {
        if ((regs[2] & HV_CSM_DISP_PRESENT_SYNC_WAIT) != 0ULL)
            return false;
        u64 diag = 0;
        int ret = hv_csm_display_present_diag(regs[2], &diag);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)ret;
        regs[2] = 0;
        regs[3] = (ret < 0) ? diag : 0;
        return true;
    }

    /* Non-SYNC_WAIT COMMIT runs off bhl under lightweight display_lock. */
    if (op == HV_CSM_CTL_OP_DISPLAY_COMMIT) {
        if (!hv_csm_display_prepared()) {
            regs[0] = HV_CSM_CTL_ACK;
            regs[1] = (u64)(s64)(-EPERM);
            regs[2] = 0;
            regs[3] = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 13U, 0U, EPERM);
            return true;
        }
        struct hv_csm_display_commit_desc desc;
        if (display_read_commit_desc(regs[2], &desc) < 0) {
            u64 vseq = 0, dummy_ts = 0, dummy_flags = 0;
            hv_csm_display_vsync_info(&vseq, &dummy_ts, &dummy_flags);
            regs[0] = HV_CSM_CTL_ACK;
            regs[1] = (u64)(s64)(-EINVAL);
            regs[2] = vseq;
            regs[3] = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 14U, 0U, EINVAL);
            return true;
        }
        if ((desc.flags & HV_CSM_DISP_COMMIT_SYNC_WAIT) != 0U)
            return false;

        u64 vseq = 0, last_ts = 0, diag = 0;
        int ret = hv_csm_display_commit_diag(&desc, &vseq, &last_ts, &diag);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)ret;
        regs[2] = vseq;
        regs[3] = (ret < 0) ? diag : last_ts;
        return true;
    }

    return false;
}

bool hv_csm_display_hvc(u64 *regs)
{
    if (!regs || regs[0] != HV_CSM_CTL_MAGIC)
        return false;

    u64 op = regs[1];
    if (op == HV_CSM_CTL_OP_DISPLAY_INIT) {
        u64 mode_word = 0;
        u64 diag = 0;
        int ret = hv_csm_display_init_diag(&mode_word, &diag);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)ret;
        regs[2] = (ret == 0) ? mode_word : 0;
        regs[3] = (ret == 0) ? 0 : diag;
        return true;
    }

    if (op == HV_CSM_CTL_OP_DISPLAY_PRESENT) {
        u64 diag = 0;
        int ret = hv_csm_display_present_diag(regs[2], &diag);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)ret;
        regs[2] = 0;
        regs[3] = (ret < 0) ? diag : 0;
        return true;
    }

    if (op == HV_CSM_CTL_OP_DISPLAY_MAP_ARENA) {
        u32 arena_id = (u32)(regs[2] & 0xffffffffULL);
        u32 flags = (u32)(regs[2] >> 32);
        u64 mapped_iova = 0;
        u64 diag = 0;
        int ret =
            hv_csm_display_map_arena_diag(arena_id, flags, regs[3], regs[4], &mapped_iova, &diag);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)ret;
        regs[2] = (ret == 0) ? mapped_iova : 0;
        regs[3] = (ret == 0) ? 0 : diag;
        return true;
    }

    if (op == HV_CSM_CTL_OP_DISPLAY_COMMIT) {
        if (!hv_csm_display_prepared()) {
            regs[0] = HV_CSM_CTL_ACK;
            regs[1] = (u64)(s64)(-EPERM);
            regs[2] = 0;
            regs[3] = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 13U, 0U, EPERM);
            return true;
        }
        struct hv_csm_display_commit_desc desc;
        if (display_read_commit_desc(regs[2], &desc) < 0) {
            u64 vseq = 0, dummy_ts = 0, dummy_flags = 0;
            hv_csm_display_vsync_info(&vseq, &dummy_ts, &dummy_flags);
            regs[0] = HV_CSM_CTL_ACK;
            regs[1] = (u64)(s64)(-EINVAL);
            regs[2] = vseq;
            regs[3] = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 14U, 0U, EINVAL);
            return true;
        }
        u64 vseq = 0, last_ts = 0, diag = 0;
        int ret = hv_csm_display_commit_diag(&desc, &vseq, &last_ts, &diag);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)ret;
        regs[2] = vseq;
        regs[3] = (ret < 0) ? diag : last_ts;
        return true;
    }

    if (op == HV_CSM_CTL_OP_DISPLAY_GET_CAPS || op == HV_CSM_CTL_OP_DISPLAY_VSYNC_INFO ||
        op == HV_CSM_CTL_OP_DISPLAY_STATS)
        return hv_csm_display_unlocked_call(true, regs);

    return false;
}

#ifdef HV_CSM_DISPLAY_HOST_TEST
void hv_csm_display_set_ram_validator_for_test(bool (*fn)(u64 pa, u64 size))
{
    test_ram_validator = fn;
}

void hv_csm_display_set_chip_id_for_test(u32 id)
{
    test_chip_id = id;
}

void hv_csm_display_set_zerocopy_override_for_test(int override)
{
    test_zerocopy_override = override;
}

void hv_csm_display_reset_for_test(void)
{
    active_ops = NULL;
    display_state = HV_CSM_DISP_STATE_UNPROBED;
    cached_mode_word = 0;
    latched_errno = 0;
    latched_diag = 0;
    test_ram_validator = NULL;
    test_chip_id = T6031;
    test_zerocopy_override = -1;
}
#endif
