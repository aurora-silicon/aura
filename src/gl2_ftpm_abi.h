/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_ABI_H__
#define __GL2_FTPM_ABI_H__

/*
 * Shared ABI between Aura's resident GL2 fTPM monitor and the Linux
 * tpm_apple_gl2 driver.
 *
 * Contiguous 464 KiB (29 x 16 KiB) physical carveout, mapped by Linux into
 * one contiguous kernel VA window with per-region hardware SPRR permissions:
 *
 *   [0x00000, 0x20000)  CODE    128 KiB  SPRR slot 0  (G:RX, N:--)
 *   [0x20000, 0x40000)  STATE   128 KiB  SPRR slot 1  (G:RW, N:--)
 *   [0x40000, 0x50000)  RO_VIEW  64 KiB  SPRR slot 8  (G:RW, N:RO)
 *   [0x50000, 0x54000)  MAILBOX  16 KiB  SPRR slot 3  (G:RW, N:RW)
 *   [0x54000, 0x74000)  STACKS  128 KiB  SPRR slot 1  (G:RW, N:--)
 */

#ifdef __ASSEMBLER__
#define _GL2_U(x)	x
#else
#define _GL2_U(x)	x##U
#endif

#define GL2_FTPM_PAGE_SIZE	_GL2_U(0x4000)

#define GL2_FTPM_CODE_OFF	_GL2_U(0x00000)
#define GL2_FTPM_CODE_SIZE	_GL2_U(0x20000)
#define GL2_FTPM_STATE_OFF	_GL2_U(0x20000)
#define GL2_FTPM_STATE_SIZE	_GL2_U(0x20000)
#define GL2_PT_STATE_SUBOFF	_GL2_U(0x03000) /* sub-offset inside STATE for page-table monitor */
#define GL2_PT_STATE_OFF	(GL2_FTPM_STATE_OFF + GL2_PT_STATE_SUBOFF)
#define GL2_FTPM_RO_OFF		_GL2_U(0x40000)
#define GL2_FTPM_RO_SIZE	_GL2_U(0x10000)
#define GL2_FTPM_MBOX_OFF	_GL2_U(0x50000)
#define GL2_FTPM_MBOX_SIZE	_GL2_U(0x04000)
#define GL2_FTPM_STACKS_OFF	_GL2_U(0x54000)
#define GL2_FTPM_STACKS_SIZE	_GL2_U(0x20000)
#define GL2_FTPM_TOTAL_SIZE	_GL2_U(0x74000)

#define GL2_FTPM_MAX_CPUS	_GL2_U(32)
#define GL2_FTPM_CPU_STACK_SHIFT _GL2_U(12)
#define GL2_FTPM_CPU_STACK_SIZE	(_GL2_U(1) << GL2_FTPM_CPU_STACK_SHIFT)

/* Private array of affinity claims for the standalone fTPM setup stub. */
#define GL2_FTPM_CPU_MAP_OFF	_GL2_U(8)

/* Fixed entry points inside CODE (offsets from CODE base) */
#define GL2_FTPM_SETUP_OFF	_GL2_U(0x0000)
#define GL2_FTPM_ENTRY_OFF	_GL2_U(0x0100)
#define GL2_FTPM_ABORT_OFF	_GL2_U(0x0200)
#define GL2_FTPM_RESET_OFF	_GL2_U(0x0500)
/*
 * Pre-OS direct-call entry point (offset from CODE base).
 *
 * Discovery: advertised by a u32 "aurora,gl2-ftpm-preos-entry" property on the
 * /aura-gl2-ftpm DT node ("compatible = \"aurora,gl2-ftpm-v2\""). Older ABI v1
 * blobs omit this property and leave offset 0x0600 as zero padding, so callers
 * must check the property before branching to it. GL2_FTPM_ABI_VERSION stays 1.
 *
 * Calling contract:
 *   int64_t fn(uint64_t op, uint64_t arg0, uint64_t arg1, uint64_t arg2);
 *   - Permitted ops: GL2_FTPM_OP_PING (0), GL2_FTPM_OP_SUBMIT_TPM2 (1),
 *     GL2_FTPM_OP_INFO (2). All other ops return -1 (-EPERM).
 *   - Requires SPRR_CONFIG_EL1 == 0; once non-zero, returns -1 (-EPERM).
 *   - Boot CPU only, one caller at a time (no concurrent calls or re-entry).
 *   - MMU must be on with the entire 464 KiB carveout mapped as normal
 *     cacheable memory at contiguous VAs.
 *   - Masks DAIF for the duration of the call and restores caller DAIF on
 *     return; temporarily enables FP/SIMD for hardware SHA-256 via
 *     CPTR_EL2.TFP (non-VHE EL2, HCR_EL2.E2H == 0) or CPACR_EL1.FPEN (VHE /
 *     EL1) and restores both the trap control and q0..q9; preserves SP, x18,
 *     and x19..x30; scrubs x1..x17 on return.
 *   - Fault hazard: no GL2 abort frame is armed for pre-OS calls. If a call
 *     faults while holding st->lock (e.g. during SUBMIT_TPM2), the lock stays
 *     held and subsequent OS calls that acquire it will hang.
 */
#define GL2_FTPM_PREOS_OFF	_GL2_U(0x0600)
#define GL2_FTPM_VECTORS_OFF	_GL2_U(0x0800)
/* Stage-2-only write-once AK derivation stub (requires SPRR_CONFIG_EL1 == 0). */
#define GL2_FTPM_AKINIT_OFF	_GL2_U(0x1000)

/* Magics */
#define GL2_FTPM_STATE_MAGIC	0x474c3253U /* "GL2S" */
#define GL2_FTPM_RO_MAGIC	0x474c3252U /* "GL2R" */
#define GL2_FTPM_PING_MAGIC	0x474c3254U /* "GL2T" */
#define GL2_FTPM_BLOB_MAGIC	0x474c3242U /* "GL2B" */
#define GL2_FTPM_ABI_VERSION	1U

/* Attestation uses the existing v1 mailbox and its own wire version. */
#define GL2_FTPM_ATTEST_MAGIC   0x474c3241U /* "GL2A" */
#define GL2_FTPM_ATTEST_VERSION 1U
#define GL2_FTPM_AK_HANDLE      0x80000000U
#define GL2_FTPM_AK_SPKI_LEN    91U
#define GL2_FTPM_AK_NAME_LEN    34U
#define GL2_FTPM_ATTEST_TPMS_LEN 145U
#define GL2_FTPM_ATTEST_SIG_LEN 72U
#define GL2_FTPM_TCG_LOG_CAP    6144U

/* PCR and log limits */
#define GL2_FTPM_PCR_COUNT	24U
#define GL2_FTPM_SHA256_SIZE	32U
#define GL2_FTPM_MAX_EVENTS	64U
#define GL2_FTPM_EVENT_DESC_LEN	80U
#define GL2_FTPM_MAX_TPM_BUF	4096U
#define GL2_FTPM_MAX_SEAL_LEN	1024U

/* Fixed genter opcodes passed in x0 (0x0000..0x00FF reserved for fTPM;
 * 0x0100..0x01FF reserved for page-table monitor, see gl2_ptmon_abi.h) */
#define GL2_FTPM_OP_PING	0ULL
#define GL2_FTPM_OP_SUBMIT_TPM2	1ULL /* x1 = cmd_len */
#define GL2_FTPM_OP_INFO	2ULL
/* 3 was the retired private HMAC quote. */
#define GL2_FTPM_OP_SEAL	4ULL /* x1 = pcr_mask, x2 = plaintext_len; plaintext in cmd_buf */
#define GL2_FTPM_OP_UNSEAL	5ULL /* x1 = blob_len; sealed blob in cmd_buf */

#define GL2_FTPM_OP_ATTEST_QUOTE 6ULL /* x1 = 0, 32-byte challenge in cmd_buf */
#define GL2_FTPM_OP_EXPORT_NV 7ULL /* x1 = sep_xart_rev_floor -> resp_buf = struct gl2_ftpm_nv_blob (1120 B) */

/* UID1-sealed fTPM persistent-handle NV export/load wire constants (ABI v1.19) */
#define GL2_FTPM_NV_MAGIC	0x474c324eU /* "GL2N" */
#define GL2_FTPM_NV_VERSION	1U
#define GL2_FTPM_NV_FLAG_FULL_UID1 (1U << 0)
#define GL2_FTPM_NV_BLOB_SIZE	1120U

/* Event types */
#define GL2_FTPM_EV_AURA_CODE	1U
#define GL2_FTPM_EV_AURA_VER	2U
#define GL2_FTPM_EV_LINUX_FDT	3U
#define GL2_FTPM_EV_KERNEL_IMG	4U
#define GL2_FTPM_EV_BOOTARGS	5U
#define GL2_FTPM_EV_INITRD	6U
#define GL2_FTPM_EV_RUNTIME_EXT	7U
#define GL2_FTPM_EV_SECBOOT	8U

#ifndef __ASSEMBLER__

#include <stddef.h>
#include <stdint.h>

struct gl2_ftpm_event {
	uint32_t pcr_index;
	uint32_t event_type;
	uint64_t seq;
	uint8_t digest[GL2_FTPM_SHA256_SIZE];
	char desc[GL2_FTPM_EVENT_DESC_LEN];
};

/* Structured reply from GL2_FTPM_OP_ATTEST_QUOTE (exact aurora-platform#89 wire data). */
struct gl2_ftpm_attest_reply {
	uint32_t magic;
	uint32_t version;
	uint8_t binding_digest[GL2_FTPM_SHA256_SIZE];
	uint8_t ak_spki[GL2_FTPM_AK_SPKI_LEN];
	uint8_t tpms[GL2_FTPM_ATTEST_TPMS_LEN];
	uint8_t sig[GL2_FTPM_ATTEST_SIG_LEN];
};

/* Lives in RO_VIEW (G:RW, N:RO): readable by EL2 at native RAM speed, unwritable by EL2. */
struct gl2_ftpm_ro_view {
	uint32_t magic;
	uint32_t version;
	uint32_t pcr_count;
	uint32_t pcr_gen;
	uint32_t event_count;
	uint32_t boot_measured_mask;
	uint64_t cmd_count;
	uint64_t boot_epoch;
	uint8_t ak_id[GL2_FTPM_SHA256_SIZE]; /* SHA-256 of DER SPKI */
	uint8_t pcrs[GL2_FTPM_PCR_COUNT][GL2_FTPM_SHA256_SIZE];
	struct gl2_ftpm_event log[GL2_FTPM_MAX_EVENTS];

	/* End of the original v1 view. Zero magic means no extension. */
	uint32_t attest_magic;
	uint32_t attest_version;
	uint32_t tcg_log_len;
	uint8_t tcg_log[GL2_FTPM_TCG_LOG_CAP];
};

/* Private bookkeeping only. A zero public length or session type means free. */
#define GL2_FTPM_MAX_OBJECTS	4U
#define GL2_FTPM_MAX_PERSIST	4U
#define GL2_FTPM_PERSIST_BASE	0x81000000U
#define GL2_FTPM_MAX_SESSIONS	4U
#define GL2_FTPM_SECRET_MAX	48U
#define GL2_FTPM_AUTH_MAX	32U
#define GL2_FTPM_PUB_MAX	128U

/* Hardware-rooted secret availability flags in gl2_ftpm_state.hw_root_flags */
#define GL2_FTPM_HW_FLAG_SLOT1_LOCKED	(1U << 0)
#define GL2_FTPM_HW_FLAG_SLOT0_ACTIVE	(1U << 1)
#define GL2_FTPM_HW_FLAG_HMAC_ISOLATED	(1U << 2)
#define GL2_FTPM_HW_FLAG_UID1_LOCKED	(1U << 3)
#define GL2_FTPM_HW_FLAG_XART_READY	(1U << 4)

struct gl2_ftpm_obj {
	uint8_t pub_len;
	uint8_t secret_len;
	uint8_t auth_len;
	uint8_t kind;
	uint8_t pub[GL2_FTPM_PUB_MAX];
	uint8_t secret[GL2_FTPM_SECRET_MAX];
	uint8_t auth[GL2_FTPM_AUTH_MAX];
	uint8_t parent_qn[34];
};

struct gl2_ftpm_persist {
	uint32_t handle;
	uint8_t used;
	uint8_t pad[3];
	struct gl2_ftpm_obj obj;
};

struct gl2_ftpm_session {
	uint64_t saved; /* nonzero while a one-use context is outstanding */
	uint32_t pcr_gen;
	uint32_t cmd_code; /* 0 = unrestricted; otherwise required TPM2_CC_* */
	uint8_t type; /* 0 = free; 1 = HMAC, 2 = POLICY, 3 = TRIAL */
	uint8_t bound; /* policy/auth requirement flags */
	uint8_t stale;
	uint8_t nonce_len;
	uint8_t digest[32];
	uint8_t nonce_tpm[32];
};

/* Lives in STATE (G:RW, N:--): completely unreadable and unwritable by normal EL2. */
struct gl2_ftpm_state {
	uint32_t magic;
	uint32_t lock;
	uint64_t cpu_mpidr[GL2_FTPM_MAX_CPUS];
	uint32_t started;
	uint32_t shutdown;
	uint64_t drbg_counter;
	uint64_t boot_epoch;
	uint8_t sk[GL2_FTPM_SHA256_SIZE];
	uint8_t drbg_key[GL2_FTPM_SHA256_SIZE];
	uint8_t pcrs[GL2_FTPM_PCR_COUNT][GL2_FTPM_SHA256_SIZE];
	uint8_t scratch_cmd[GL2_FTPM_MAX_TPM_BUF];
	union {
		uint8_t scratch_resp[GL2_FTPM_MAX_TPM_BUF];
		struct gl2_ftpm_attest_reply attest;
	};
	uint8_t ak_priv[32];
	uint8_t ak_pub_x[32];
	uint8_t ak_pub_y[32];
	uint8_t ak_spki[GL2_FTPM_AK_SPKI_LEN];
	uint8_t ak_hash[GL2_FTPM_SHA256_SIZE];
	uint8_t ak_name[GL2_FTPM_AK_NAME_LEN];
	struct gl2_ftpm_obj objects[GL2_FTPM_MAX_OBJECTS];
	struct gl2_ftpm_session sessions[GL2_FTPM_MAX_SESSIONS];
	struct gl2_ftpm_persist persist[GL2_FTPM_MAX_PERSIST];
	uint64_t context_seq;
	uint64_t nv_seq;
	uint64_t sep_rev_floor;
	uint8_t os_uuid[16];
	uint32_t hw_root_flags;
	uint32_t hw_reserved;
	uint8_t hw_root_key[GL2_FTPM_SHA256_SIZE];
	uint8_t hib_key[GL2_FTPM_SHA256_SIZE];
	uint8_t attest_binding_digest[GL2_FTPM_SHA256_SIZE];
	uint8_t attest_digest_valid;
	uint8_t attest_pad[7];
};

/* Lives in MAILBOX (G:RW, N:RW): shared command/response bounce buffer. */
struct gl2_ftpm_mailbox {
	uint32_t req_seq;
	int32_t last_rc;
	uint32_t cmd_len;
	uint32_t resp_len;
	uint8_t cmd_buf[GL2_FTPM_MAX_TPM_BUF];
	uint8_t resp_buf[GL2_FTPM_MAX_TPM_BUF];
};

/* Both resident blobs and the loader must agree on the entire v1 window. */
_Static_assert(GL2_FTPM_CODE_OFF == 0 &&
	       GL2_FTPM_CODE_OFF + GL2_FTPM_CODE_SIZE == GL2_FTPM_STATE_OFF &&
	       GL2_FTPM_STATE_OFF + GL2_FTPM_STATE_SIZE == GL2_FTPM_RO_OFF &&
	       GL2_FTPM_RO_OFF + GL2_FTPM_RO_SIZE == GL2_FTPM_MBOX_OFF &&
	       GL2_FTPM_MBOX_OFF + GL2_FTPM_MBOX_SIZE == GL2_FTPM_STACKS_OFF &&
	       GL2_FTPM_STACKS_OFF + GL2_FTPM_STACKS_SIZE == GL2_FTPM_TOTAL_SIZE,
	       "GL2 carveout regions must be contiguous");
_Static_assert(GL2_FTPM_MAX_CPUS * GL2_FTPM_CPU_STACK_SIZE == GL2_FTPM_STACKS_SIZE &&
	       GL2_FTPM_STACKS_OFF % GL2_FTPM_CPU_STACK_SIZE == 0,
	       "GL2 stack slots must be aligned and fill STACKS");
_Static_assert(offsetof(struct gl2_ftpm_state, cpu_mpidr) == GL2_FTPM_CPU_MAP_OFF,
	       "fTPM CPU claims must match setup assembly");
_Static_assert(sizeof(struct gl2_ftpm_state) <= GL2_PT_STATE_SUBOFF,
	       "fTPM state overlaps page-table monitor state");
_Static_assert(offsetof(struct gl2_ftpm_ro_view, attest_magic) == 0x2348 &&
	       offsetof(struct gl2_ftpm_ro_view, tcg_log) == 0x2354 &&
	       sizeof(struct gl2_ftpm_ro_view) <= GL2_FTPM_PAGE_SIZE,
	       "preserve v1 RO layout and leave ptmon diagnostics untouched");
_Static_assert(sizeof(struct gl2_ftpm_attest_reply) == 348 &&
	       sizeof(struct gl2_ftpm_attest_reply) <= GL2_FTPM_MAX_TPM_BUF,
	       "attestation reply must fit the v1 mailbox");
_Static_assert(sizeof(struct gl2_ftpm_mailbox) <= GL2_FTPM_MBOX_SIZE,
	       "fTPM mailbox exceeds MAILBOX");

struct gl2_ftpm_sealed_hdr {
	uint32_t magic;
	uint32_t version;
	uint32_t pcr_mask;
	uint32_t data_len;
	uint8_t salt[16];
	uint8_t mac[GL2_FTPM_SHA256_SIZE];
};

struct gl2_ftpm_nv_blob {
	uint32_t magic;              /* +0x000: GL2_FTPM_NV_MAGIC */
	uint32_t version;            /* +0x004: 1 */
	uint32_t flags;              /* +0x008: GL2_FTPM_NV_FLAG_FULL_UID1 */
	uint32_t persist_bitmap;     /* +0x00c: bits 0..3 occupied mask */
	uint64_t nv_seq;             /* +0x010: monotonic fTPM EvictControl counter */
	uint64_t sep_xart_rev_floor; /* +0x018: SEP xART .gl verified revision at seal time */
	uint8_t  os_uuid[16];        /* +0x020: bound SEP OS identity UUID */
	uint8_t  iv[16];             /* +0x030: 16-byte DRBG IV */
	uint8_t  ciphertext[1024];   /* +0x040: encrypted struct gl2_ftpm_persist[4] */
	uint8_t  tag[32];            /* +0x440: HMAC-SHA256(nv_mac_key, bytes[0x000..0x440)) */
};
_Static_assert(sizeof(struct gl2_ftpm_nv_blob) == GL2_FTPM_NV_BLOB_SIZE, "nv blob size");
_Static_assert(sizeof(struct gl2_ftpm_persist) * GL2_FTPM_MAX_PERSIST == 1024U,
	       "persist array must match nv ciphertext size");

#endif /* !__ASSEMBLER__ */
#endif /* __GL2_FTPM_ABI_H__ */
