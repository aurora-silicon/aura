/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_ABI_H__
#define __GL2_FTPM_ABI_H__

/*
 * Shared ABI between Aura's resident GL2 fTPM monitor and the Linux
 * tpm_apple_gl2 + aurora-attest drivers.
 *
 * Contiguous 720 KiB (45 x 16 KiB) physical carveout, mapped by Linux into
 * one contiguous kernel VA window with per-region hardware SPRR permissions:
 *
 *   [0x00000, 0x10000)  CODE     64 KiB  SPRR slot 0  (G:RX, N:--)
 *   [0x10000, 0x20000)  STATE    64 KiB  SPRR slot 1  (G:RW, N:--)
 *   [0x20000, 0x30000)  RO_VIEW  64 KiB  SPRR slot 8  (G:RW, N:RO)
 *   [0x30000, 0x34000)  MAILBOX  16 KiB  SPRR slot 3  (G:RW, N:RW)
 *   [0x34000, 0xb4000)  STACKS  512 KiB  SPRR slot 1  (G:RW, N:--)
 *
 * Per-CPU GL2 stacks are 16 KiB each (32 x 16 KiB = 512 KiB) and are assigned
 * strictly inside GL2 from hardware MPIDR_EL1 affinity (never caller-supplied).
 * Current ABI v2 caps active CPUs at GL2_FTPM_MAX_CPUS (32); CPUs beyond 32
 * receive -ERANGE from gl2_ftpm_setup until a future ABI bump sizes the table
 * dynamically from the ADT.
 */

#ifdef __ASSEMBLER__
#define _GL2_U(x)	x
#else
#define _GL2_U(x)	x##U
#endif

#define GL2_FTPM_PAGE_SIZE	_GL2_U(0x4000)

#define GL2_FTPM_CODE_OFF	_GL2_U(0x00000)
#define GL2_FTPM_CODE_SIZE	_GL2_U(0x10000)
#define GL2_FTPM_STATE_OFF	_GL2_U(0x10000)
#define GL2_FTPM_STATE_SIZE	_GL2_U(0x10000)
#define GL2_FTPM_RO_OFF		_GL2_U(0x20000)
#define GL2_FTPM_RO_SIZE	_GL2_U(0x10000)
#define GL2_FTPM_MBOX_OFF	_GL2_U(0x30000)
#define GL2_FTPM_MBOX_SIZE	_GL2_U(0x04000)
#define GL2_FTPM_STACKS_OFF	_GL2_U(0x34000)
#define GL2_FTPM_STACKS_SIZE	_GL2_U(0x80000)
#define GL2_FTPM_TOTAL_SIZE	_GL2_U(0xb4000)

#define GL2_FTPM_MAX_CPUS	_GL2_U(32)
#define GL2_FTPM_CPU_STACK_SIZE	_GL2_U(0x4000) /* 16 KiB per CPU, 32 * 16 KiB = 512 KiB */
#define GL2_FTPM_CPU_STACK_SHIFT _GL2_U(14)

/* Fixed entry points inside CODE (offsets from CODE base) */
#define GL2_FTPM_SETUP_OFF	_GL2_U(0x0000)
#define GL2_FTPM_ENTRY_OFF	_GL2_U(0x0200)
#define GL2_FTPM_ABORT_OFF	_GL2_U(0x0400)
#define GL2_FTPM_VECTORS_OFF	_GL2_U(0x0800)

/* Offsets inside struct gl2_ftpm_state needed by gl2_ftpm_entry.S */
#define GL2_STATE_OFF_MAGIC		_GL2_U(0x00)
#define GL2_STATE_OFF_LOCK		_GL2_U(0x04)
#define GL2_STATE_OFF_CPU_LOCK		_GL2_U(0x0c)
#define GL2_STATE_OFF_CPU_MPIDR		_GL2_U(0x10)

/* Magics */
#define GL2_FTPM_STATE_MAGIC	0x474c3253U /* "GL2S" */
#define GL2_FTPM_RO_MAGIC	0x474c3252U /* "GL2R" */
#define GL2_FTPM_PING_MAGIC	0x474c3254U /* "GL2T" */
#define GL2_FTPM_BLOB_MAGIC	0x474c3242U /* "GL2B" */
#define GL2_FTPM_QUOTE_MAGIC	0x474c3251U /* "GL2Q" */
#define GL2_FTPM_ATTEST_MAGIC	0x474c3241U /* "GL2A" */
#define GL2_FTPM_ABI_VERSION	2U

/* Hardware-backed non-exportable NIST P-256 AK handle exposed to Locality 0 */
#define GL2_FTPM_AK_HANDLE	0x80000000U
#define GL2_FTPM_AK_SPKI_LEN	91U
#define GL2_FTPM_AK_NAME_LEN	34U
#define GL2_FTPM_ECDSA_SIG_LEN	64U

/* PCR and log limits */
#define GL2_FTPM_PCR_COUNT	24U
#define GL2_FTPM_SHA256_SIZE	32U
#define GL2_FTPM_MAX_EVENTS	64U
#define GL2_FTPM_EVENT_DESC_LEN	80U
#define GL2_FTPM_TCG_LOG_CAP	16384U
#define GL2_FTPM_MAX_TPM_BUF	4096U
#define GL2_FTPM_MAX_SEAL_LEN	1024U
#define GL2_FTPM_ATTEST_TPMS_MAX 512U
#define GL2_FTPM_ATTEST_SIG_MAX	72U

/* Fixed genter opcodes passed in x0 */
#define GL2_FTPM_OP_PING		0ULL
#define GL2_FTPM_OP_SUBMIT_TPM2		1ULL /* x1 = cmd_len */
#define GL2_FTPM_OP_INFO		2ULL
#define GL2_FTPM_OP_QUOTE		3ULL /* x1 = pcr_mask; 32B nonce in cmd_buf */
#define GL2_FTPM_OP_SEAL		4ULL /* x1 = pcr_mask, x2 = plaintext_len */
#define GL2_FTPM_OP_UNSEAL		5ULL /* x1 = blob_len */
#define GL2_FTPM_OP_ATTEST_QUOTE	6ULL /* x1 = flags (must be 0); 32B nonce in cmd_buf */

/* Event types */
#define GL2_FTPM_EV_AURA_CODE	1U
#define GL2_FTPM_EV_AURA_VER	2U
#define GL2_FTPM_EV_LINUX_FDT	3U
#define GL2_FTPM_EV_KERNEL_IMG	4U
#define GL2_FTPM_EV_BOOTARGS	5U
#define GL2_FTPM_EV_INITRD	6U
#define GL2_FTPM_EV_RUNTIME_EXT	7U
#define GL2_FTPM_EV_SECBOOT	8U
#define GL2_FTPM_EV_SEPARATOR	9U

/* Sentinel for an unassigned CPU slot in st->cpu_mpidr[] */
#define GL2_FTPM_MPIDR_EMPTY	0xffffffffffffffffULL

#ifndef __ASSEMBLER__

#include <stdint.h>

struct gl2_ftpm_event {
	uint32_t pcr_index;
	uint32_t event_type;
	uint64_t seq;
	uint8_t digest[GL2_FTPM_SHA256_SIZE];
	char desc[GL2_FTPM_EVENT_DESC_LEN];
};

/* Lives in RO_VIEW (G:RW, N:RO): readable by EL2 at native RAM speed, unwritable by EL2. */
struct gl2_ftpm_ro_view {
	uint32_t magic;
	uint32_t version;
	uint32_t pcr_count;
	uint32_t pcr_gen;
	uint32_t event_count;
	uint32_t boot_measured_mask;
	uint32_t secboot_enforcing;
	uint32_t tcg_log_len;
	uint64_t cmd_count;
	uint64_t boot_epoch;
	uint32_t ak_spki_len;
	uint32_t reserved0;
	uint8_t ak_spki[96]; /* 91-byte DER SubjectPublicKeyInfo for P-256 AK */
	uint8_t ak_id[GL2_FTPM_SHA256_SIZE]; /* SHA-256(ak_spki[0..91]) */
	uint8_t pcrs[GL2_FTPM_PCR_COUNT][GL2_FTPM_SHA256_SIZE];
	struct gl2_ftpm_event log[GL2_FTPM_MAX_EVENTS];
	uint8_t tcg_log[GL2_FTPM_TCG_LOG_CAP]; /* Standard TCG 2.0 Crypto-Agile event log */
};

/* Lives in STATE (G:RW, N:--): completely unreadable and unwritable by normal EL2. */
struct gl2_ftpm_state {
	uint32_t magic;			/* 0x00 */
	uint32_t lock;			/* 0x04: 0 = unlocked, 1..32 = owning CPU slot */
	uint32_t lock_pad;		/* 0x08 */
	uint32_t cpu_table_lock;	/* 0x0c */
	uint64_t cpu_mpidr[GL2_FTPM_MAX_CPUS]; /* 0x10..0x110 */
	uint32_t started;
	uint32_t shutdown;
	uint32_t reset_count;
	uint32_t restart_count;
	uint64_t drbg_counter;
	uint64_t boot_epoch;
	uint8_t ak_priv[32];		/* Non-exportable NIST P-256 private scalar */
	uint8_t ak_pub_x[32];
	uint8_t ak_pub_y[32];
	uint8_t ak_spki[GL2_FTPM_AK_SPKI_LEN];
	uint8_t ak_hash[GL2_FTPM_SHA256_SIZE];
	uint8_t ak_name[GL2_FTPM_AK_NAME_LEN]; /* TPM2B_NAME (0x000b || SHA256(TPMT_PUBLIC)) */
	uint8_t ak_pad[3];
	uint8_t sk[GL2_FTPM_SHA256_SIZE];
	uint8_t drbg_key[GL2_FTPM_SHA256_SIZE];
	uint8_t pcrs[GL2_FTPM_PCR_COUNT][GL2_FTPM_SHA256_SIZE];
	uint8_t scratch_cmd[GL2_FTPM_MAX_TPM_BUF];
	uint8_t scratch_resp[GL2_FTPM_MAX_TPM_BUF];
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

/* Remotely verifiable ECDSA P-256 GL2 quote (verified using ro->ak_spki). */
struct gl2_ftpm_quote {
	uint32_t magic;
	uint32_t version;
	uint32_t pcr_mask;
	uint32_t pcr_gen;
	uint64_t boot_epoch;
	uint8_t ak_id[GL2_FTPM_SHA256_SIZE];
	uint8_t nonce[GL2_FTPM_SHA256_SIZE];
	uint8_t pcr_digest[GL2_FTPM_SHA256_SIZE];
	uint8_t sig_r[32];
	uint8_t sig_s[32];
};

/* Structured reply from GL2_FTPM_OP_ATTEST_QUOTE (exact aurora-platform#89 wire data). */
struct gl2_ftpm_attest_reply {
	uint32_t magic;
	uint32_t version;
	uint32_t tpms_len;
	uint32_t sig_len;
	uint32_t ak_spki_len;
	uint32_t reserved;
	uint8_t binding_digest[GL2_FTPM_SHA256_SIZE]; /* d = H("AURORA-EL2-ATTEST-V1\0"||N||H(AK)||P) */
	uint8_t pcr_digest[GL2_FTPM_SHA256_SIZE];     /* P = H(PCR0..7,9..12,14) */
	uint8_t ak_spki[96];
	uint8_t tpms[GL2_FTPM_ATTEST_TPMS_MAX];
	uint8_t sig[GL2_FTPM_ATTEST_SIG_MAX];
};

struct gl2_ftpm_sealed_hdr {
	uint32_t magic;
	uint32_t version;
	uint32_t pcr_mask;
	uint32_t data_len;
	uint8_t salt[16];
	uint8_t mac[GL2_FTPM_SHA256_SIZE];
};

#endif /* !__ASSEMBLER__ */
#endif /* __GL2_FTPM_ABI_H__ */
