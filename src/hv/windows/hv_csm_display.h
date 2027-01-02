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

/* State byte packed into x2[63:56] of HV_CSM_CTL_OP_DISPLAY_STATS (op 13). */
enum hv_csm_display_state {
    HV_CSM_DISP_STATE_UNPROBED = 0,
    HV_CSM_DISP_STATE_READY = 1,
    HV_CSM_DISP_STATE_ACTIVE = 2,
    HV_CSM_DISP_STATE_FAILED = 3,
    HV_CSM_DISP_STATE_UNSUPPORTED = 4,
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

/* Backend IDs packed into regs[3][63:56] of failed HV_CSM_CTL_OP_DISPLAY_INIT calls. */
#define HV_CSM_DISP_DIAG_BACKEND_CTL 0U
#define HV_CSM_DISP_DIAG_BACKEND_PMP 1U
#define HV_CSM_DISP_DIAG_BACKEND_V14 2U
#define HV_CSM_DISP_DIAG_BACKEND_V27 3U

/*
 * Pack compact 64-bit DISPLAY_INIT failure diagnostic for regs[3] (0 on success):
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
 * M3 Pro/Max (DCP 14.7) is implemented in hv_csm_dcp_v14.c; M1/M2 Pro/Max
 * (v13.3) and M4 Pro/Max (v26.6) drop in as additional entries in the backend
 * registry in hv_csm_display.c.
 */
struct hv_csm_display_ops {
    const char *name;
    bool (*probe)(void);
    int (*init)(struct hv_csm_display_mode *mode_out);
    int (*present)(u64 flags);
    void (*poll)(void);
    void (*stats)(struct hv_csm_display_stats *out);
    u64 (*last_diag)(void);
};

/* Pack ((u64)hz << 32) | ((u64)w << 16) | h for HV_CSM_CTL_OP_DISPLAY_INIT x2. */
static inline u64 hv_csm_display_pack_mode(u32 width, u32 height, u32 hz)
{
    return ((u64)(hz & 0xffffU) << 32) | ((u64)(width & 0xffffU) << 16) | (u64)(height & 0xffffU);
}

bool hv_csm_display_available(void);
int hv_csm_display_init(u64 *mode_word_out);
int hv_csm_display_init_diag(u64 *mode_word_out, u64 *diag_out);
int hv_csm_display_present(u64 flags);
int hv_csm_display_present_diag(u64 flags, u64 *diag_out);
void hv_csm_display_poll(void);
void hv_csm_display_stats(u64 *x1_out, u64 *x2_out, u64 *x3_out);

/* Locked (bhl) HVC entry point for DISPLAY_INIT (op 11) and DISPLAY_PRESENT (op 12). */
bool hv_csm_display_hvc(u64 *regs);
/* Unlocked fast-path gate: returns false for HVC #0 (defer to bhl), else -EPERM and true. */
bool hv_csm_display_unlocked_call(bool is_hvc_imm0, u64 *regs);

#ifdef HV_CSM_DISPLAY_HOST_TEST
void hv_csm_display_reset_for_test(void);
#endif

#endif
