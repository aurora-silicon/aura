/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_ABI_H__
#define __GL2_FTPM_ABI_H__

/*
 * Shared ABI between Aura's resident GL2 fTPM monitor and the Linux
 * tpm_apple_gl2 driver.
 *
 * Contiguous 336 KiB (21 x 16 KiB) physical carveout, mapped by Linux into
 * one contiguous kernel VA window with per-region hardware SPRR permissions:
 *
 *   [0x00000, 0x10000)  CODE     64 KiB  SPRR slot 0  (G:RX, N:--)
 *   [0x10000, 0x20000)  STATE    64 KiB  SPRR slot 1  (G:RW, N:--)
 *   [0x20000, 0x30000)  RO_VIEW  64 KiB  SPRR slot 8  (G:RW, N:RO)
 *   [0x30000, 0x34000)  MAILBOX  16 KiB  SPRR slot 3  (G:RW, N:RW)
 *   [0x34000, 0x54000)  STACKS  128 KiB  SPRR slot 1  (G:RW, N:--)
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
#define GL2_PT_STATE_SUBOFF	_GL2_U(0x02800) /* sub-offset inside STATE for page-table monitor */
#define GL2_PT_STATE_OFF	(GL2_FTPM_STATE_OFF + GL2_PT_STATE_SUBOFF)
#define GL2_FTPM_RO_OFF		_GL2_U(0x20000)
#define GL2_FTPM_RO_SIZE	_GL2_U(0x10000)
#define GL2_FTPM_MBOX_OFF	_GL2_U(0x30000)
#define GL2_FTPM_MBOX_SIZE	_GL2_U(0x04000)
#define GL2_FTPM_STACKS_OFF	_GL2_U(0x34000)
#define GL2_FTPM_STACKS_SIZE	_GL2_U(0x20000)
#define GL2_FTPM_TOTAL_SIZE	_GL2_U(0x54000)

#define GL2_FTPM_MAX_CPUS	_GL2_U(32)
#define GL2_FTPM_CPU_STACK_SHIFT _GL2_U(12)
#define GL2_FTPM_CPU_STACK_SIZE	(_GL2_U(1) << GL2_FTPM_CPU_STACK_SHIFT)

/* Fixed entry points inside CODE (offsets from CODE base) */
#define GL2_FTPM_SETUP_OFF	_GL2_U(0x0000)
#define GL2_FTPM_ENTRY_OFF	_GL2_U(0x0100)
#define GL2_FTPM_ABORT_OFF	_GL2_U(0x0200)
#define GL2_FTPM_RESET_OFF	_GL2_U(0x0500)
#define GL2_FTPM_VECTORS_OFF	_GL2_U(0x0800)

/* Magics */
#define GL2_FTPM_STATE_MAGIC	0x474c3253U /* "GL2S" */
#define GL2_FTPM_RO_MAGIC	0x474c3252U /* "GL2R" */
#define GL2_FTPM_PING_MAGIC	0x474c3254U /* "GL2T" */
#define GL2_FTPM_BLOB_MAGIC	0x474c3242U /* "GL2B" */
#define GL2_FTPM_QUOTE_MAGIC	0x474c3251U /* "GL2Q" */
#define GL2_FTPM_ABI_VERSION	1U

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
#define GL2_FTPM_OP_QUOTE	3ULL /* x1 = pcr_mask; 32-byte nonce in cmd_buf */
#define GL2_FTPM_OP_SEAL	4ULL /* x1 = pcr_mask, x2 = plaintext_len; plaintext in cmd_buf */
#define GL2_FTPM_OP_UNSEAL	5ULL /* x1 = blob_len; sealed blob in cmd_buf */

/* Event types */
#define GL2_FTPM_EV_AURA_CODE	1U
#define GL2_FTPM_EV_AURA_VER	2U
#define GL2_FTPM_EV_LINUX_FDT	3U
#define GL2_FTPM_EV_KERNEL_IMG	4U
#define GL2_FTPM_EV_BOOTARGS	5U
#define GL2_FTPM_EV_INITRD	6U
#define GL2_FTPM_EV_RUNTIME_EXT	7U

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
	uint64_t cmd_count;
	uint64_t boot_epoch;
	uint8_t ak_id[GL2_FTPM_SHA256_SIZE];
	uint8_t pcrs[GL2_FTPM_PCR_COUNT][GL2_FTPM_SHA256_SIZE];
	struct gl2_ftpm_event log[GL2_FTPM_MAX_EVENTS];
};

/* Lives in STATE (G:RW, N:--): completely unreadable and unwritable by normal EL2. */
struct gl2_ftpm_state {
	uint32_t magic;
	uint32_t lock;
	uint32_t started;
	uint32_t shutdown;
	uint64_t drbg_counter;
	uint64_t boot_epoch;
	uint8_t ak[GL2_FTPM_SHA256_SIZE];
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
_Static_assert(sizeof(struct gl2_ftpm_state) <= GL2_PT_STATE_SUBOFF,
	       "fTPM state overlaps page-table monitor state");
_Static_assert(sizeof(struct gl2_ftpm_ro_view) <= GL2_FTPM_RO_SIZE,
	       "fTPM view exceeds RO_VIEW");
_Static_assert(sizeof(struct gl2_ftpm_mailbox) <= GL2_FTPM_MBOX_SIZE,
	       "fTPM mailbox exceeds MAILBOX");

struct gl2_ftpm_quote {
	uint32_t magic;
	uint32_t version;
	uint32_t pcr_mask;
	uint32_t pcr_gen;
	uint64_t boot_epoch;
	uint8_t ak_id[GL2_FTPM_SHA256_SIZE];
	uint8_t nonce[GL2_FTPM_SHA256_SIZE];
	uint8_t pcr_digest[GL2_FTPM_SHA256_SIZE];
	uint8_t mac[GL2_FTPM_SHA256_SIZE];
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
