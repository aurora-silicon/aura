/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef MTP_BRINGUP_H
#define MTP_BRINGUP_H

#include "mtp_dart_t8152.h"
#include "mtp_scm.h"
#include "types.h"

/*
 * ADT-driven SCM-over-RTKit bring-up for ASCWrap-v8 MTP controllers.
 * Pure protocol state machine: every hardware access goes through struct mtp_ops,
 * and every register address / DVA base is provided via struct mtp_hw_cfg from
 * live ADT discovery (zero hardcoded board/SoC physical addresses).
 */

/* Reserved MTP staging area layout (8 MiB, 2 MiB aligned). */
#define MTP_AREA_SIZE       0x800000ull
#define MTP_AREA_ALIGN      0x200000ull
#define MTP_AREA_TABLES     0x010000u /* 16 DART table pages */
#define MTP_AREA_TX         0x100000u
#define MTP_AREA_RX         0x300000u
#define MTP_AREA_WAKE       0x500000u
#define MTP_AREA_POOL       0x504000u
#define MTP_AREA_POOL_SIZE  0x100000u
#define MTP_AREA_FW         0x700000u /* 1 MiB FW staging / telemetry window */
#define MTP_UNIFIED_FW_SIZE 0x100000u
#define MTP_AREA_RINGS_END  0x504000u /* [TX, RINGS_END) is Normal-NC device-written span */

/* Architectural register field masks (device-independent). */
#define MTP_ASC_CPU_CTRL_RUN 0x10u
#define MTP_DART_TCR_TRANS   9u
#define MTP_DART_TTBR_VALID  1u
#define MTP_DART_TTBR_ADDR   0x3ffffffcu   /* bits 29:2: root PA >> 12 */
#define MTP_DVA_WINDOW       0x10000000ull /* 256 MiB DVA allocation span */

/* PMGR power-state register fields. */
#define MTP_PS_TARGET    0xfu
#define MTP_PS_ACTUAL(v) (((v) >> 4) & 0xfu)
#define MTP_PS_ON        0xfu
#define MTP_PS_KEEP      (~(0x10000000u | 0x200u | 0x100u | 0xfu))

#define MTP_MAX_PMGR_GATES 32u

/* Bounds (ms). */
#define MTP_T_PMGR_MS  10u
#define MTP_T_RTKIT_MS 500u
#define MTP_T_SCM_MS   200u
#define MTP_T_SEND_MS  50u

enum mtp_state {
    MTP_ST_OFF = 0,
    MTP_ST_IDENTITY = 1,
    MTP_ST_POWER = 2,
    MTP_ST_DART = 3,
    MTP_ST_RTKIT = 4,
    MTP_ST_SCM = 5,
    MTP_ST_FAILED = 0x80,
};

enum mtp_reason {
    MTP_E_NONE = 0,
    MTP_E_IDENTITY = 1,
    MTP_E_AREA = 2,
    MTP_E_RUNNING = 3,
    MTP_E_TTBR = 4,
    MTP_E_TCR = 5,
    MTP_E_ROOT = 6,
    MTP_E_MAP = 7,
    MTP_E_POWER = 8,
    MTP_E_RTKIT = 9,
    MTP_E_SCM_SEND = 10,
    MTP_E_SCM_TIMEOUT = 11,
};

struct mtp_hw_cfg {
    u64 asc_cpu_ctrl;
    u64 dart_tcr;
    u64 dart_ttbr;
    u64 dva_base;
    u64 dva_window;
    u64 fw_dva;
    u32 pmgr_count;
    u64 pmgr_ps[MTP_MAX_PMGR_GATES];
};

struct mtp_ops {
    void *ctx;
    u64 (*now_us)(void *ctx);
    u32 (*read32)(void *ctx, u64 addr);
    void (*write32)(void *ctx, u64 addr, u32 value);
    struct mtp_dart_mem dart_mem;
    void (*dart_sync)(void *ctx);
    bool (*root_ok)(void *ctx, u64 root);
    bool (*rtkit_start)(void *ctx, u64 pool_dva, u32 timeout_ms);
    int (*rtkit_service)(void *ctx, int max);
    bool (*scm_send)(void *ctx, u64 msg);
};

struct mtp_bringup {
    const struct mtp_ops *ops;
    struct mtp_hw_cfg cfg;
    u64 area_pa;
    u8 *area;

    u8 state;
    u8 reason;
    u64 t_start;

    u32 asc_ctrl, ttbr, tcr;
    u64 root;
    struct mtp_dart dart;
    u64 tx_dva, rx_dva, wake_dva, pool_dva, fw_dva;
    u32 ps_before[MTP_MAX_PMGR_GATES];
    u32 pmgr_writes;
    bool run_read_powered;

    struct mtp_ring tx, rx, wake;
    bool iop_ready;
    u32 doorbells, app_other, scm_sends, scm_busy;
};

/*
 * Direct SCM-over-RTKit handoff: bring up PMGR + DART stream (mapping TX, RX,
 * WAKE, RTKit pool, and the 1 MiB firmware staging window at cfg->fw_dva) +
 * RTKit + SCM ring registration (0xfd..0xff) WITHOUT consuming any RX frames,
 * so Windows AppleMtpHid.sys owns the live SCM rings and mailbox directly.
 */
int mtp_bringup_handoff_scm(struct mtp_bringup *b, const struct mtp_ops *ops,
                            const struct mtp_hw_cfg *cfg, u64 area_pa, void *area);

/* RTKit app handler callback (invoked from inside ops->rtkit_service). */
void mtp_bringup_app_msg(struct mtp_bringup *b, u8 ep, u64 msg);

#endif /* MTP_BRINGUP_H */
