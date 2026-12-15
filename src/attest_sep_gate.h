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
 * - Blocks direct guest oska(DAK=9), osko system-key mutation, and malformed /
 *   non-canonical / duplicate-key DER, while passing through Touch ID, xART,
 *   FileVault, HWRNG, and non-DAK SKS operations (osgn, ock, ocmk, oska(UIK),
 *   oskgp, oskc2).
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
#ifndef AURA_XTEXT
#define AURA_XTEXT
#endif
#else
#include "types.h"
#endif

/* Public SEP wire constants matching Linux drivers/soc/apple/{proto,sks,image}.rs. */
#define ATTEST_SEP_EP_CONTROL        0x00U
#define ATTEST_SEP_EP_SKS_DEFAULT    0x12U
#define ATTEST_SEP_EP_BOOT           0xffU
#define ATTEST_SEP_CTL_IN_ADDR       2U
#define ATTEST_SEP_CTL_OUT_ADDR      3U
#define ATTEST_SEP_CTL_IN_SIZE       4U
#define ATTEST_SEP_CTL_OUT_SIZE      5U
#define ATTEST_SKS_OP_PERFORM_OP     0x22U
#define ATTEST_SKS_IMAGE_HEADER_SIZE 0x50U
#define ATTEST_SKS_IMAGE_HEADER_WIRE 0x54U
#define ATTEST_SKS_IMAGE_OFF_VERSION 0x14U /* 4-byte hdr_size + 0x10 version field */
#define ATTEST_SKS_PERFORM_FIXED_LEN 24U   /* u32 + u64 + i32 + u32 + u32 der_len */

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

/* Reads len bytes from guest-mapped SKS inbound IOVA into EL2-private dst. */
typedef bool (*attest_sep_read_guest_fn)(void *ctx, u64 guest_iova, u8 *dst, size_t len);

struct attest_sep_gate {
    u8 sks_ep;
    struct attest_sep_policy policy;

    /* EL2-private RAM regions forbidden to guest dart-sep mappings (image + carve-out). */
    struct attest_sep_priv_range priv[ATTEST_SEP_MAX_PRIV_RANGES];
    u32 n_priv;

    /* EL2-private shadow buffer for anti-TOCTOU SKS inbound inspection/DMA. */
    u64 shadow_iova;
    u8 *shadow_buf;
    u32 shadow_cap;

    /* Guest-registered SKS inbound OOL buffer (tracked via EP_CONTROL ty 2/4). */
    u64 guest_sks_in_iova;
    u32 guest_sks_in_size;

    attest_sep_read_guest_fn read_guest;
    void *read_ctx;

    /* Telemetry counters for auditability. */
    u64 allowed_sks_ops;
    u64 blocked_dak_attest;
    u64 blocked_syskey_mutate;
    u64 blocked_malformed;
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

/* Checks that [pa, pa + size) does not overlap any EL2-private RAM range (overflow-safe). */
bool attest_sep_gate_dart_pa_allowed(const struct attest_sep_gate *gate, u64 pa, u64 size);

#endif
