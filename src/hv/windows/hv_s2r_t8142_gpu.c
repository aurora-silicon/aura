/* SPDX-License-Identifier: MIT */
/*
 * T8142's GPU at a sleep of the SoC.  See hv_s2r_t8142_gpu.h for the order and for what can go
 * wrong here.  Words, order and register use are those of the Linux driver's stop at the commit
 * (drivers/gpu/drm/asahi/g17/sleep.c, GPL-2.0-only OR MIT).
 */

#include "hv_s2r_t8142_gpu.h"
#include "hv_s2r_t8142_ps.h"

#define GPU_PS_BUSY       PS_PARENT_MISSING /* bit 11 */
#define GPU_PS_FULL       0xfU
#define GPU_PS_TIMEOUT_US 50000

#define ASC_CPU_CONTROL      HV_S2R_ANS_CPU_CONTROL
#define ASC_CPU_STATUS       HV_S2R_ANS_CPU_STATUS
#define ASC_RUN              HV_S2R_ANS_CPU_CONTROL_RUN
#define ASC_STOP_SECOND      BIT32(5) /* 9 */
#define ASC_CPU_WINDOW_BYTES (ASC_CPU_STATUS + 4 - ASC_CPU_CONTROL)

const struct hv_s2r_t8142_window hv_s2r_t8142_gpu_windows[HV_S2R_T8142_GPU_ROLES] = {
    {"/arm-io/gfx-asc", 0, 0x582600000ULL, ASC_CPU_CONTROL, ASC_CPU_WINDOW_BYTES},
    {"/arm-io/gfx1-asc", 0, 0x582e00000ULL, ASC_CPU_CONTROL, ASC_CPU_WINDOW_BYTES},
};

/* 1, 3, 4, 12: full power, and no longer the hardware's to lower.  0 once it is. */
static int gpu_raise(const struct hv_s2r_t8142_io *io, uint32_t entry)
{
    wr(io, HV_S2R_T8142_GPU_PS,
       (entry & ~(PS_AUTO_ENABLE | GPU_PS_BUSY | PS_FLAGS | PS_ACTUAL_MASK)) | PS_TARGET);
    return wait_for(io, HV_S2R_T8142_GPU_PS, PS_ACTUAL_MASK, GPU_PS_FULL << 4, GPU_PS_TIMEOUT_US);
}

/* 8, 9 */
static void gpu_cpu_off(struct hv_s2r_ans *r, const struct hv_s2r_ans_io *asc)
{
    if (asc->faulted(asc->ctx)) {
        r->faulted = true;
        return;
    }
    r->status = asc->cpu_r32(asc->ctx, ASC_CPU_STATUS);
    asc->recv_enable(asc->ctx, false);
    if (!asc->faulted(asc->ctx)) {
        uint32_t ctrl = asc->cpu_r32(asc->ctx, ASC_CPU_CONTROL);
        asc->cpu_w32(asc->ctx, ASC_CPU_CONTROL, ctrl & ~ASC_RUN);
        ctrl = asc->cpu_r32(asc->ctx, ASC_CPU_CONTROL);
        asc->cpu_w32(asc->ctx, ASC_CPU_CONTROL, ctrl & ~ASC_STOP_SECOND);
        (void)asc->cpu_r32(asc->ctx, ASC_CPU_CONTROL);
    }
    r->faulted = asc->faulted(asc->ctx);
}

void hv_s2r_t8142_gpu_stop(struct hv_s2r_t8142_gpu *g, const struct hv_s2r_t8142_io *io,
                           const struct hv_s2r_ans_io *const asc[HV_S2R_T8142_GPU_ROLES])
{
    uint32_t val;

    *g = (struct hv_s2r_t8142_gpu){.ran = true};
    for (unsigned int i = 0; i < HV_S2R_T8142_GPU_ROLES; i++)
        g->role[i].stop_error = HV_S2R_ANS_STOP_NOT_CHECKED;

    g->entry = rd(io, HV_S2R_T8142_GPU_PS);
    if (!(g->entry & (PS_AUTO_ENABLE | PS_TARGET | PS_ACTUAL_MASK))) { /* 15 */
        g->lowered = g->entry;
        return;
    }
    g->raise_late = gpu_raise(io, g->entry) != 0;
    if (!g->raise_late) { /* 2 */
        /* 5, 6: both idle before either stops */
        for (unsigned int i = 0; i < HV_S2R_T8142_GPU_ROLES; i++) {
            uint32_t ctrl = asc[i]->cpu_r32(asc[i]->ctx, ASC_CPU_CONTROL);
            if (asc[i]->faulted(asc[i]->ctx) || !(ctrl & ASC_RUN)) {
                g->role[i].faulted = asc[i]->faulted(asc[i]->ctx);
                continue;
            }
            g->stopped |= BIT32(i);
            hv_s2r_ans_arm(&g->role[i]);
            hv_s2r_ans_idle(&g->role[i], asc[i]); /* 7: whatever it answers */
        }
        for (unsigned int i = 0; i < HV_S2R_T8142_GPU_ROLES; i++)
            if (g->stopped & BIT32(i))
                gpu_cpu_off(&g->role[i], asc[i]);
    }

    /* 11, 12: clear PS_AUTO_ENABLE first and read back before lowering PS_TARGET (Linux shim.c). */
    val = rd(io, HV_S2R_T8142_GPU_PS) & ~(GPU_PS_BUSY | PS_ACTUAL_MASK);
    if (val & PS_AUTO_ENABLE) {
        wr(io, HV_S2R_T8142_GPU_PS, val & ~(PS_AUTO_ENABLE | PS_FLAGS));
        val = rd(io, HV_S2R_T8142_GPU_PS) & ~(GPU_PS_BUSY | PS_ACTUAL_MASK);
    }
    wr(io, HV_S2R_T8142_GPU_PS, (val & ~(PS_AUTO_ENABLE | PS_FLAGS | PS_TARGET)) | PS_FLAGS);
    g->lower_late =
        wait_for(io, HV_S2R_T8142_GPU_PS, PS_ACTUAL_MASK | GPU_PS_BUSY, 0, GPU_PS_TIMEOUT_US) != 0;
    g->lowered = rd(io, HV_S2R_T8142_GPU_PS);
}
