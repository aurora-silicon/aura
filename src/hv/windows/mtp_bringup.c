/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * ADT-driven SCM-over-RTKit handoff state machine for ASCWrap-v8 MTP.
 * Pure protocol logic: all hardware accesses go through struct mtp_ops and
 * all register/DVA addresses come from struct mtp_hw_cfg.
 */

#include "mtp_bringup.h"

static void zero(void *p, size_t n)
{
    u8 *b = p;
    for (size_t i = 0; i < n; i++)
        b[i] = 0;
}

static u64 now(struct mtp_bringup *b)
{
    return b->ops->now_us(b->ops->ctx);
}

static int fail(struct mtp_bringup *b, int reason)
{
    b->state |= MTP_ST_FAILED;
    b->reason = (u8)reason;
    return reason;
}

static void reached(struct mtp_bringup *b, u8 st)
{
    b->state = st;
}

static bool scm_send_bounded(struct mtp_bringup *b, u64 msg, u32 timeout_ms)
{
    u64 deadline = now(b) + (u64)timeout_ms * 1000;
    for (;;) {
        if (b->ops->scm_send(b->ops->ctx, msg)) {
            b->scm_sends++;
            return true;
        }
        b->scm_busy++;
        if (now(b) >= deadline)
            return false;
    }
}

static int check_dart(struct mtp_bringup *b)
{
    b->ttbr = b->ops->read32(b->ops->ctx, b->cfg.dart_ttbr);
    b->tcr = b->ops->read32(b->ops->ctx, b->cfg.dart_tcr);
    if (!(b->ttbr & MTP_DART_TTBR_VALID) || (b->ttbr & ~(MTP_DART_TTBR_ADDR | MTP_DART_TTBR_VALID)))
        return MTP_E_TTBR;
    if (b->tcr != MTP_DART_TCR_TRANS)
        return MTP_E_TCR;
    b->root = (u64)(b->ttbr & MTP_DART_TTBR_ADDR) << 12;
    if (!b->ops->root_ok(b->ops->ctx, b->root))
        return MTP_E_ROOT;
    return MTP_E_NONE;
}

static int power_on(struct mtp_bringup *b)
{
    for (u32 i = 0; i < b->cfg.pmgr_count; i++) {
        u64 reg = b->cfg.pmgr_ps[i];
        u32 v = b->ops->read32(b->ops->ctx, reg);
        if ((v & MTP_PS_TARGET) != MTP_PS_ON) {
            b->ops->write32(b->ops->ctx, reg, (v & MTP_PS_KEEP) | MTP_PS_ON);
            b->pmgr_writes++;
        }
        u64 deadline = now(b) + (u64)MTP_T_PMGR_MS * 1000;
        while (MTP_PS_ACTUAL(b->ops->read32(b->ops->ctx, reg)) != MTP_PS_ON)
            if (now(b) >= deadline)
                return MTP_E_POWER;
    }
    return MTP_E_NONE;
}

/*
 * Check all MTP PMGR domains first so ASC_CPU_CONTROL is never read unpowered.
 * If every domain is already on, refuse before writing anything if RUN is set;
 * otherwise power domains on parent-first and still refuse if RUN reads set.
 */
static int power_and_run_rule(struct mtp_bringup *b)
{
    bool all_on = true;
    for (u32 i = 0; i < b->cfg.pmgr_count; i++) {
        b->ps_before[i] = b->ops->read32(b->ops->ctx, b->cfg.pmgr_ps[i]);
        if (MTP_PS_ACTUAL(b->ps_before[i]) != MTP_PS_ON)
            all_on = false;
    }
    b->run_read_powered = all_on;
    if (all_on) {
        b->asc_ctrl = b->ops->read32(b->ops->ctx, b->cfg.asc_cpu_ctrl);
        if (b->asc_ctrl & MTP_ASC_CPU_CTRL_RUN)
            return MTP_E_RUNNING;
    }
    int rc = power_on(b);
    if (rc)
        return rc;
    if (!all_on) {
        b->asc_ctrl = b->ops->read32(b->ops->ctx, b->cfg.asc_cpu_ctrl);
        if (b->asc_ctrl & MTP_ASC_CPU_CTRL_RUN)
            return MTP_E_RUNNING;
    }
    return MTP_E_NONE;
}

static int start_scm(struct mtp_bringup *b)
{
    mtp_ring_init(&b->tx, b->area + MTP_AREA_TX, MTP_RING_BYTES);
    mtp_ring_init(&b->rx, b->area + MTP_AREA_RX, MTP_RING_BYTES);
    mtp_ring_init(&b->wake, b->area + MTP_AREA_WAKE, MTP_WAKE_USED_BYTES);
    if (!scm_send_bounded(b, mtp_scm_msg(MTP_SCM_POWER, (u64)MTP_SCM_POWER_ON << 8), MTP_T_SEND_MS))
        return MTP_E_SCM_SEND;
    u64 deadline = now(b) + (u64)MTP_T_SCM_MS * 1000;
    while (!b->iop_ready) {
        if (b->ops->rtkit_service(b->ops->ctx, 4) < 0)
            return MTP_E_RTKIT;
        if (now(b) >= deadline)
            return MTP_E_SCM_TIMEOUT;
    }
    const u64 msgs[4] = {
        mtp_scm_msg(MTP_SCM_AP_FIFO, b->tx_dva),
        mtp_scm_msg(MTP_SCM_IOP_FIFO, b->rx_dva),
        mtp_scm_msg(MTP_SCM_WAKE_FIFO, b->wake_dva),
        mtp_scm_msg(MTP_SCM_AHT_READY, 0),
    };
    for (u32 i = 0; i < 4; i++)
        if (!scm_send_bounded(b, msgs[i], MTP_T_SEND_MS))
            return MTP_E_SCM_SEND;
    return MTP_E_NONE;
}

int mtp_bringup_handoff_scm(struct mtp_bringup *b, const struct mtp_ops *ops,
                            const struct mtp_hw_cfg *cfg, u64 area_pa, void *area)
{
    zero(b, sizeof(*b));
    if (!ops || !cfg || !cfg->asc_cpu_ctrl || !cfg->dart_tcr || !cfg->dart_ttbr || !cfg->dva_base ||
        !cfg->dva_window || cfg->pmgr_count == 0 || cfg->pmgr_count > MTP_MAX_PMGR_GATES)
        return fail(b, MTP_E_IDENTITY);

    b->ops = ops;
    b->cfg = *cfg;
    b->area_pa = area_pa;
    b->area = area;
    b->t_start = now(b);
    reached(b, MTP_ST_IDENTITY);

    int rc = power_and_run_rule(b);
    if (rc)
        return fail(b, rc);
    reached(b, MTP_ST_POWER);

    rc = check_dart(b);
    if (rc)
        return fail(b, rc);

    u64 tables[MTP_DART_MAX_TABLES];
    for (u32 i = 0; i < MTP_DART_MAX_TABLES; i++)
        tables[i] = b->area_pa + MTP_AREA_TABLES + i * MTP_DART_PAGE;
    mtp_dart_init(&b->dart, &b->ops->dart_mem, b->root, b->cfg.dva_base,
                  b->cfg.dva_base + b->cfg.dva_window, tables, MTP_DART_MAX_TABLES);

    const struct {
        u32 off, size;
        u64 *dva;
    } maps[] = {
        {MTP_AREA_TX, MTP_RING_BYTES, &b->tx_dva},
        {MTP_AREA_RX, MTP_RING_BYTES, &b->rx_dva},
        {MTP_AREA_WAKE, MTP_WAKE_BYTES, &b->wake_dva},
        {MTP_AREA_POOL, MTP_AREA_POOL_SIZE, &b->pool_dva},
    };
    for (u32 i = 0; i < 4u; i++) {
        if (mtp_dart_map(&b->dart, b->area_pa + maps[i].off, maps[i].size, maps[i].dva))
            return fail(b, MTP_E_MAP);
    }
    if (b->dart.next_dva > b->cfg.fw_dva)
        return fail(b, MTP_E_MAP);
    b->dart.next_dva = b->cfg.fw_dva;
    if (mtp_dart_map(&b->dart, b->area_pa + MTP_AREA_FW, MTP_UNIFIED_FW_SIZE, &b->fw_dva) ||
        b->fw_dva != b->cfg.fw_dva)
        return fail(b, MTP_E_MAP);
    b->ops->dart_sync(b->ops->ctx);

    for (u32 i = 0; i < 4u; i++) {
        for (u64 off = 0; off < maps[i].size; off += MTP_DART_PAGE) {
            u64 pa;
            if (!mtp_dart_lookup(&b->dart, *maps[i].dva + off, &pa) ||
                pa != b->area_pa + maps[i].off + off)
                return fail(b, MTP_E_MAP);
        }
    }
    for (u64 off = 0; off < MTP_UNIFIED_FW_SIZE; off += MTP_DART_PAGE) {
        u64 pa;
        if (!mtp_dart_lookup(&b->dart, b->fw_dva + off, &pa) ||
            pa != b->area_pa + MTP_AREA_FW + off)
            return fail(b, MTP_E_MAP);
    }
    reached(b, MTP_ST_DART);

    if (!ops->rtkit_start(ops->ctx, b->pool_dva, MTP_T_RTKIT_MS))
        return fail(b, MTP_E_RTKIT);
    reached(b, MTP_ST_RTKIT);

    rc = start_scm(b);
    if (rc)
        return fail(b, rc);
    reached(b, MTP_ST_SCM);
    return MTP_E_NONE;
}

void mtp_bringup_app_msg(struct mtp_bringup *b, u8 ep, u64 msg)
{
    if (ep != MTP_SCM_EP) {
        b->app_other++;
        return;
    }
    switch (msg & 0xff) {
        case MTP_SCM_IOP_READY:
            b->iop_ready = true;
            break;
        case MTP_SCM_IOP_DOORBELL:
            b->doorbells++;
            break;
        default:
            b->app_other++;
            break;
    }
}
