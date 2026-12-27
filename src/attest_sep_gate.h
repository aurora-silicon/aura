/* SPDX-License-Identifier: MIT */
/*
 * EL2 SEP mediation gate for exclusive monitor attestation origin.
 *
 * Enforces the exclusive-origin prerequisite of aurora-platform#89:
 * - Intercepts guest SEP ASC mailbox writes on the key-store endpoint (EP_SKS)
 *   before forwarding to hardware, snapshots guest OOL inbound bytes into an
 *   EL2-private shadow buffer (and redirects EP_CONTROL OOL registration to
 *   a monitor-owned shadow IOVA when configured), and parses SKS
 *   PERFORM_OPERATION (selector 0x22) DER SET OF SEQUENCE payloads fail-closed.
 * - Blocks direct guest oska/oskc/oskc2 for non-UIK keys (DAK/SIK/OIK/SDAK),
 *   raw oa/osc attestation, osko/osks system-key mutation, and malformed /
 *   non-canonical / duplicate-key DER, while passing through Touch ID, xART,
 *   FileVault, HWRNG, and non-DAK SKS operations (osgn, ock, ocmk, oska/oskc2
 *   for UIK, oskgp).
 * - Enforces dart-sep physical-address containment against EL2-private RAM
 *   (both aura's resident image and its EL2 carve-out).
 */

#ifndef ATTEST_SEP_GATE_H
#define ATTEST_SEP_GATE_H

#ifdef ATTEST_MONITOR_HOST
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
#ifndef AURA_XTEXT
#define AURA_XTEXT
#endif
#else
#include "types.h"
#endif

/* Public SEP wire constants matching Linux drivers/soc/apple/{proto,sks,image}.rs. */
#define ATTEST_SEP_EP_CONTROL            0x00U
#define ATTEST_SEP_EP_SKS_DEFAULT        0x12U
#define ATTEST_SEP_EP_BOOT               0xffU
#define ATTEST_SEP_CTL_REPLY_TYPE        0x01U
#define ATTEST_SEP_CTL_IN_ADDR           2U
#define ATTEST_SEP_CTL_OUT_ADDR          3U
#define ATTEST_SEP_CTL_IN_SIZE           4U
#define ATTEST_SEP_CTL_OUT_SIZE          5U
#define ATTEST_SKS_OP_CHANGE_LOCK_STATE  0x04U
#define ATTEST_SKS_OP_DESIGNATE_KEYBAG   0x0dU
#define ATTEST_SKS_OP_DEVICE_STATE_TRANS 0x18U
#define ATTEST_SKS_OP_PERFORM_OP         0x22U
#define ATTEST_SKS_LOCK_STATE_UNLOCKED   0U
#define ATTEST_SKS_DESIGNATE_HANDLE_MAX  (-10)
#define ATTEST_SKS_REPLY_BIT             0x80U
#define ATTEST_SKS_STATUS_EACCES         0xf3U /* -13 */
#define ATTEST_SKS_IMAGE_HEADER_SIZE     0x50U
#define ATTEST_SKS_IMAGE_HEADER_WIRE     0x54U
#define ATTEST_SKS_IMAGE_OFF_VERSION     0x14U /* 4-byte hdr_size + 0x10 version field */
#define ATTEST_SKS_PERFORM_FIXED_LEN     24U   /* u32 + u64 + i32 + u32 + u32 der_len */

/* Apple ASC mailbox register offsets and status bits (matching src/asc.c). */
#define ATTEST_SEP_MBOX_A2I_CTRL   0x110U
#define ATTEST_SEP_MBOX_I2A_CTRL   0x114U
#define ATTEST_SEP_MBOX_A2I_SEND0  0x800U
#define ATTEST_SEP_MBOX_A2I_SEND1  0x808U
#define ATTEST_SEP_MBOX_I2A_RECV0  0x830U
#define ATTEST_SEP_MBOX_I2A_RECV1  0x838U
#define ATTEST_SEP_MBOX_CTRL_FULL  (1U << 16)
#define ATTEST_SEP_MBOX_CTRL_EMPTY (1U << 17)

/* Disjoint EL2-private namespaces (Linux uses control tags 0x01..0x7e/0xe7, SKS seq 0x60..0x7f). */
#define ATTEST_SEP_EL2_CTL_TAG_BASE 0xa0U
#define ATTEST_SEP_EL2_CTL_TAG_MASK 0x0fU
#define ATTEST_SEP_EL2_SEQ_BASE     0x10U
#define ATTEST_SEP_EL2_SEQ_MASK     0x0fU
#define ATTEST_SEP_GUEST_RX_CAP    16U
#define ATTEST_SEP_GUEST_SKS_Q_CAP 4U

enum attest_sep_req_state {
    ATTEST_SEP_REQ_IDLE = 0,
    ATTEST_SEP_REQ_CTL_OUT_SIZE,
    ATTEST_SEP_REQ_CTL_OUT_ADDR,
    ATTEST_SEP_REQ_WAIT_SKS,
    ATTEST_SEP_REQ_RESTORE_OUT_SIZE,
    ATTEST_SEP_REQ_RESTORE_OUT_ADDR,
    ATTEST_SEP_REQ_DONE,
};

/* System key types (skt wire values). */
#define ATTEST_SEP_SYSKEY_SIK  1U
#define ATTEST_SEP_SYSKEY_UIK  2U
#define ATTEST_SEP_SYSKEY_OIK  6U
#define ATTEST_SEP_SYSKEY_DAK  9U
#define ATTEST_SEP_SYSKEY_SDAK 10U

#define ATTEST_SEP_MAX_PRIV_RANGES 2U

enum attest_sep_verdict {
    ATTEST_SEP_ALLOW = 0,
    ATTEST_SEP_DENY_DAK_ATTEST = 1,
    ATTEST_SEP_DENY_SYSKEY_MUTATE = 2,
    ATTEST_SEP_DENY_MALFORMED = 3,
    ATTEST_SEP_DENY_BOUNDS = 4,
    ATTEST_SEP_DENY_BOOT_EP = 5,
};

struct attest_sep_policy {
    /*
     * Bitmask of system-key types blocked from direct guest oska.
     * Default blocks everything except UIK(2) (specifically SIK/OIK/DAK/SDAK).
     */
    u32 blocked_oska_skt_mask;
    /* Block direct guest system-key mutation/seed ops (osko, osks). */
    bool block_syskey_mutate;
    /* Block direct guest writes to EP_BOOT (0xFF). */
    bool block_boot_ep;
};

struct attest_sep_priv_range {
    u64 base;
    u64 size;
};

/* Reads/writes len bytes between guest-mapped SKS OOL IOVA and EL2-private shadow memory. */
typedef bool (*attest_sep_read_guest_fn)(void *ctx, u64 guest_iova, u8 *dst, size_t len);
typedef bool (*attest_sep_write_guest_fn)(void *ctx, u64 guest_iova, const u8 *src, size_t len);

/* Hardware SEP ASC mailbox & DMA-cache callbacks for EL2-originated SKS calls. */
struct attest_sep_hw_ops {
    u32 (*read32)(void *ctx, u32 off);
    u64 (*read64)(void *ctx, u32 off);
    void (*write64)(void *ctx, u32 off, u64 val);
    void (*clean_buf)(void *ctx, const void *buf, size_t len);
    void (*inval_buf)(void *ctx, void *buf, size_t len);
    u64 (*now_ticks)(void *ctx);
    u64 timeout_ticks;
    u32 max_polls;
};

struct attest_sep_msg {
    u64 msg0;
    u64 msg1;
};

struct attest_sep_gate {
    u8 sks_ep;
    struct attest_sep_policy policy;

    /* EL2-private RAM regions forbidden to guest dart-sep mappings (image + carve-out). */
    struct attest_sep_priv_range priv[ATTEST_SEP_MAX_PRIV_RANGES];
    u32 n_priv;

    /* EL2-private shadow buffers for anti-TOCTOU SKS inbound/outbound DMA. */
    u64 shadow_iova;
    u8 *shadow_buf;
    u32 shadow_cap;
    u64 shadow_out_iova;
    u8 *shadow_out_buf;
    u32 shadow_out_cap;

    /* Guest-registered SKS OOL buffers (tracked via EP_CONTROL ty 2..5). */
    u64 guest_sks_in_iova;
    u32 guest_sks_in_size;
    u64 guest_sks_out_iova;
    u32 guest_sks_out_size;
    u32 guest_sks_in_flight;

    /* Passively observed designated keybag (0x0d/0x04/0x18) or fallback PERFORM_OP (0x22). */
    u32 guest_sks_keybag_handle;
    u32 guest_sks_source_handle;
    u32 guest_sks_envelope_ver;
    bool guest_sks_bag_seen;
    bool guest_sks_designated_seen;

    /* Interleaved guest RX FIFO ring populated while EL2 awaits its own SEP replies. */
    struct attest_sep_msg guest_rx[ATTEST_SEP_GUEST_RX_CAP];
    u8 guest_rx_head;
    u8 guest_rx_count;
    /* Guest SKS / SKS-control writes held back while an EL2 SEP request is active. */
    struct attest_sep_msg guest_sks_q[ATTEST_SEP_GUEST_SKS_Q_CAP];
    u8 guest_sks_q_head;
    u8 guest_sks_q_count;
    /* Non-blocking EL2 SEP request state machine. */
    enum attest_sep_req_state el2_req_state;
    bool el2_req_cancelled;
    bool el2_req_switched_out;
    u64 el2_req_want_mask;
    u64 el2_req_want_val;
    u64 el2_req_start_ticks;
    size_t el2_req_ool_len;
    u8 *el2_req_out_buf;
    size_t el2_req_out_cap;
    size_t el2_req_out_len;
    s64 el2_req_rc;
    u8 el2_ctl_tag_next;
    u8 el2_seq_next;
    bool shadow_out_redirected;
    u64 last_hw_rx_msg0;
    bool last_hw_rx_valid;

    attest_sep_read_guest_fn read_guest;
    attest_sep_write_guest_fn write_guest;
    void *read_ctx;

    /* Telemetry counters for auditability. */
    u64 allowed_sks_ops;
    u64 blocked_dak_attest;
    u64 blocked_syskey_mutate;
    u64 blocked_malformed;
    u64 el2_oska_calls;
    u8 last_el2_err;
    u8 last_el2_status;
};

/* Initializes a gate with default enforcing policy (blocks guest oska(DAK) and osko). */
void attest_sep_gate_init(struct attest_sep_gate *gate, u64 el2_priv_base, u64 el2_priv_size,
                          u64 shadow_iova, u8 *shadow_buf, u32 shadow_cap,
                          attest_sep_read_guest_fn read_guest, void *read_ctx);

/* Adds an additional EL2-private RAM range forbidden to guest dart-sep mappings. */
int attest_sep_gate_add_priv_range(struct attest_sep_gate *gate, u64 base, u64 size);

/* Inspects a single SKS PERFORM_OPERATION OOL request image fail-closed. */
enum attest_sep_verdict attest_sep_gate_inspect_sks_ool(const u8 *img, size_t len,
                                                        const struct attest_sep_policy *pol);

/* Inspects a standalone canonical DER SET OF SEQUENCE ref-key payload fail-closed. */
enum attest_sep_verdict attest_sep_gate_inspect_der(const u8 *der, size_t len,
                                                    const struct attest_sep_policy *pol);

/* Mediates one guest write to SEP ASC A2I_SEND0 (*msg0_inout). */
enum attest_sep_verdict attest_sep_gate_mbox_send(struct attest_sep_gate *gate, u64 *msg0_inout);

/*
 * Mediates guest reads of SEP ASC I2A_CTRL / I2A_RECV0 / I2A_RECV1 (including
 * 16-byte ldp at I2A_RECV0), draining any EL2-buffered guest_rx replies before
 * hardware and updating guest_sks_in_flight on SKS replies.
 */
bool attest_sep_gate_mbox_recv(struct attest_sep_gate *gate, u32 off, u64 *val, int width,
                               const struct attest_sep_hw_ops *hw, void *hw_ctx);

/*
 * Mediates guest writes to SEP ASC A2I_SEND0/SEND1 (atomically on SEND1 or stp):
 * drains HW RX first, holds back guest SKS/SKS-control requests while EL2 owns
 * the shadow buffers (or another guest SKS op is in flight), and otherwise checks
 * and commits directly to hardware.
 */
enum attest_sep_verdict attest_sep_gate_mbox_commit(struct attest_sep_gate *gate, u64 msg0,
                                                    u64 msg1, const struct attest_sep_hw_ops *hw,
                                                    void *hw_ctx, bool *held_out);

/*
 * Non-blocking EL2 SEP SKS channel API (aurora-platform#89):
 *   - is_busy(): true if guest SKS or an EL2 request is active/queued, or RX lacks headroom.
 *   - pump(): drains HW RX (routing EL2 replies into the state machine and never to Linux),
 *             enforces timeouts, and flushes held guest SKS requests when idle.
 *   - start(): copies ool_in into shadow_buf, sends the first frame without waiting, returns
 *              ATTEST_ST_PENDING, ATTEST_ST_BUSY, or ATTEST_ST_INTERNAL.
 *   - poll(): pumps RX and returns ATTEST_ST_PENDING, ATTEST_ST_OK, or ATTEST_ST_INTERNAL.
 *   - cancel(): detaches caller buffer; drops any late EL2 reply in pump() without exposing
 *               it to Linux.
 */
bool attest_sep_channel_is_busy(const struct attest_sep_gate *gate);
void attest_sep_channel_pump(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                             void *hw_ctx);
s64 attest_sep_channel_start(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                             void *hw_ctx, const u8 *ool_in, size_t ool_len, u8 *out_buf,
                             size_t out_cap);
s64 attest_sep_channel_poll(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                            void *hw_ctx, size_t *out_len_out);
void attest_sep_channel_cancel(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                               void *hw_ctx);

/*
 * Synchronous helper for host tests: executes an EL2-originated SKS
 * PERFORM_OPERATION (oska(9,2)) over the SEP ASC mailbox using EL2's private
 * shadow_iova / shadow_out_iova buffers, buffering any interleaved non-matching
 * guest replies into guest_rx and restoring Linux's EP_SKS outbound OOL
 * registration before returning.
 */
int attest_sep_channel_oska_exec(struct attest_sep_gate *gate, const struct attest_sep_hw_ops *hw,
                                 void *hw_ctx, const u8 *ool_in, size_t ool_len, u8 *dev_out,
                                 size_t dev_cap, size_t *dev_len_out);

/* Checks that [pa, pa + size) does not overlap any EL2-private RAM range (overflow-safe). */
bool attest_sep_gate_dart_pa_allowed(const struct attest_sep_gate *gate, u64 pa, u64 size);

#endif
