/* SPDX-License-Identifier: MIT */
/*
 * Multi-M-series standalone CSM ProMotion display controller.
 *
 * Dispatches HV_CSM_CTL_OP_DISPLAY_{INIT,PRESENT,STATS} through a per-generation
 * backend vtable while enforcing standalone Mu + CSM prepared + BSP caller
 * gating, idempotent initialization, and a permanent fail-closed latch that
 * leaves the active GOP framebuffer intact on any error.
 */

#include "hv_csm_display.h"
#include "hv_csm_dcp_v14.h"
#include "hv_csm_dcp_v27.h"

#ifndef HV_CSM_DISPLAY_HOST_TEST
#include "hv.h"
#include "smp.h"
#include "utils.h"
#else
#include <errno.h>
bool hv_standalone_mu_active(void);
bool hv_csm_display_prepared(void);
int smp_id(void);
extern int boot_cpu_idx;
#define HV_CSM_CTL_MAGIC              0x4155524143534D43ULL
#define HV_CSM_CTL_ACK                0x4155524143534D41ULL
#define HV_CSM_CTL_OP_DISPLAY_INIT    11ULL
#define HV_CSM_CTL_OP_DISPLAY_PRESENT 12ULL
#endif

static const struct hv_csm_display_ops *const display_backends[] = {
    &hv_csm_dcp_v14_ops,
    &hv_csm_dcp_v27_ops,
    /*
     * Drop-in backend slots for additional ProMotion generations:
     *   &hv_csm_dcp_v13_ops,  (M1/M2 Pro/Max DCP v13.3)
     *   &hv_csm_dcp_v26_ops,  (M4 Pro/Max DCP v26.6)
     */
};

static const struct hv_csm_display_ops *active_ops;
static enum hv_csm_display_state display_state = HV_CSM_DISP_STATE_UNPROBED;
static u64 cached_mode_word;
static int latched_errno;
static u64 latched_diag;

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

    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    if (cur == HV_CSM_DISP_STATE_ACTIVE) {
        if (mode_word_out)
            *mode_word_out = cached_mode_word;
        return 0;
    }

    if (cur == HV_CSM_DISP_STATE_FAILED) {
        if (diag_out)
            *diag_out = latched_diag;
        return latched_errno;
    }

    if (cur == HV_CSM_DISP_STATE_UNPROBED)
        (void)hv_csm_display_available();

    cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (cur != HV_CSM_DISP_STATE_READY || !ops || !ops->init) {
        if (diag_out)
            *diag_out =
                hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 2U, (u16)cur, ENODEV);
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
        return latched_errno;
    }

    if (!mode.width || !mode.height || !mode.refresh_hz || mode.width > 0xffffU ||
        mode.height > 0xffffU || mode.refresh_hz > 0xffffU) {
        display_latch_failure(-EIO, hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 4U,
                                                             (u16)(mode.refresh_hz & 0xffffU),
                                                             mode.width & 0xffffffU));
        if (diag_out)
            *diag_out = latched_diag;
        return latched_errno;
    }

    cached_mode_word = hv_csm_display_pack_mode(mode.width, mode.height, mode.refresh_hz);
    __atomic_store_n(&display_state, HV_CSM_DISP_STATE_ACTIVE, __ATOMIC_RELEASE);
    if (mode_word_out)
        *mode_word_out = cached_mode_word;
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

    enum hv_csm_display_state cur = __atomic_load_n(&display_state, __ATOMIC_ACQUIRE);
    if (cur == HV_CSM_DISP_STATE_FAILED) {
        if (diag_out)
            *diag_out = latched_diag;
        return latched_errno;
    }

    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (cur != HV_CSM_DISP_STATE_ACTIVE || !ops || !ops->present) {
        if (diag_out)
            *diag_out =
                hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 6U, (u16)cur, ENODEV);
        return -ENODEV;
    }

    if (flags & ~(HV_CSM_DISP_PRESENT_POLL_ONLY | HV_CSM_DISP_PRESENT_SYNC_WAIT)) {
        if (diag_out)
            *diag_out = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 7U,
                                                 (u16)(flags & 0xffffU), EINVAL);
        return -EINVAL;
    }

    int ret = ops->present(flags);
    if (ret < 0) {
        u64 d = ops->last_diag ? ops->last_diag() : 0ULL;
        if (!d)
            d = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_CTL, 8U, 0U, (u32)(-ret));
        display_latch_failure(ret, d);
        if (diag_out)
            *diag_out = latched_diag;
        return latched_errno;
    }
    return ret;
}

int hv_csm_display_present(u64 flags)
{
    return hv_csm_display_present_diag(flags, NULL);
}

void hv_csm_display_poll(void)
{
    const struct hv_csm_display_ops *ops = __atomic_load_n(&active_ops, __ATOMIC_ACQUIRE);
    if (__atomic_load_n(&display_state, __ATOMIC_ACQUIRE) != HV_CSM_DISP_STATE_ACTIVE || !ops ||
        !ops->poll)
        return;
    if (!hv_csm_display_prepared())
        return;

    ops->poll();

    if (ops->stats) {
        struct hv_csm_display_stats st = {0};
        ops->stats(&st);
        if (st.state == HV_CSM_DISP_STATE_FAILED) {
            u64 d = ops->last_diag ? ops->last_diag() : 0ULL;
            display_latch_failure(-ETIMEDOUT, d);
        }
    }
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
    if (!regs || regs[0] != HV_CSM_CTL_MAGIC ||
        (regs[1] != HV_CSM_CTL_OP_DISPLAY_INIT && regs[1] != HV_CSM_CTL_OP_DISPLAY_PRESENT))
        return false;

    /* Valid HVC #0 must run serialized under bhl via hv_exc_entry() -> hv_csm_display_hvc(). */
    if (is_hvc_imm0)
        return false;

    /* Unlocked SMC or non-zero HVC immediate is rejected with -EPERM and zero HW touches. */
    regs[0] = HV_CSM_CTL_ACK;
    regs[1] = (u64)(s64)(-EPERM);
    regs[2] = 0;
    regs[3] = 0;
    return true;
}

bool hv_csm_display_hvc(u64 *regs)
{
    if (!regs || regs[0] != HV_CSM_CTL_MAGIC)
        return false;

    if (regs[1] == HV_CSM_CTL_OP_DISPLAY_INIT) {
        u64 mode_word = 0;
        u64 diag = 0;
        int ret = hv_csm_display_init_diag(&mode_word, &diag);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)ret;
        regs[2] = (ret == 0) ? mode_word : 0;
        regs[3] = (ret == 0) ? 0 : diag;
        return true;
    }

    if (regs[1] == HV_CSM_CTL_OP_DISPLAY_PRESENT) {
        u64 diag = 0;
        int ret = hv_csm_display_present_diag(regs[2], &diag);
        regs[0] = HV_CSM_CTL_ACK;
        regs[1] = (u64)(s64)ret;
        regs[2] = 0;
        regs[3] = (ret < 0) ? diag : 0;
        return true;
    }

    return false;
}

#ifdef HV_CSM_DISPLAY_HOST_TEST
void hv_csm_display_reset_for_test(void)
{
    active_ops = NULL;
    display_state = HV_CSM_DISP_STATE_UNPROBED;
    cached_mode_word = 0;
    latched_errno = 0;
    latched_diag = 0;
}
#endif
