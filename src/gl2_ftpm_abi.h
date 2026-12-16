/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_ABI_H__
#define __GL2_FTPM_ABI_H__

/*
 * Shared ABI between Aura's resident GL2 fTPM monitor and the Linux
 * tpm_apple_gl2 + aurora-attest drivers.
 *
 * Contiguous 720 KiB (45 x 16 KiB) core physical carveout (placed inside the
 * hardware-locked CTXR exec window on M4/M5 so secondary CPUs can fetch CODE),
 * plus a dynamically sized PPL metadata carveout (reg tuple 1, allocated in
 * general DRAM outside CTXR, no-map) mapped by Linux contiguously right after
 * STACKS inside one kernel VA window with per-region hardware SPRR permissions:
 *
 *   reg[0] (core, 720 KiB):
 *   [0x00000, 0x10000)   CODE       64 KiB  SPRR slot 0  (G:RX, N:--)
 *   [0x10000, 0x20000)   STATE      64 KiB  SPRR slot 1  (G:RW, N:--)
 *   [0x20000, 0x30000)   RO_VIEW    64 KiB  SPRR slot 8  (G:RW, N:RO)
 *   [0x30000, 0x34000)   MAILBOX    16 KiB  SPRR slot 3  (G:RW, N:RW)
 *   [0x34000, 0xb4000)   STACKS    512 KiB  SPRR slot 1  (G:RW, N:--)
 *
 *   reg[1] (ppl_meta, general DRAM, <= 128 MiB, mapped at base + 0xb4000):
 *   [0xb4000, +fte_size)           PPL_FTE     32-bit atomic frame entry (lock+type+WRC)
 *   [+fte_size, +l2_wrc_size)      PPL_L2_WRC  16-bit L2 (32 MiB) block refcount
 *
 * Together PPL_FTE + PPL_L2_WRC scale dynamically up to 512 GiB of physical
 * DRAM (~4 MiB on 16 GiB, ~12 MiB on 48 GiB, ~128 MiB on 512 GiB) without
 * consuming the CTXR executable window.
 *
 * Per-CPU GL2 stacks are 8 KiB each (64 x 8 KiB = 512 KiB) and are assigned
 * strictly inside GL2 from hardware MPIDR_EL1 affinity (never caller-supplied),
 * supporting up to 64 CPUs (M4 Max / Ultra / multi-die) inside the same 720 KiB
 * CTXR core carveout.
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
#define GL2_FTPM_CORE_SIZE	_GL2_U(0xb4000)   /* 720 KiB core (CTXR-resident) */
#define GL2_FTPM_TOTAL_SIZE	GL2_FTPM_CORE_SIZE

/*
 * Dynamically sized PPL metadata region (reg tuple 1, general DRAM outside
 * CTXR) mapped contiguously at base + GL2_PPL_TABLE_OFF as SPRR slot 1.
 */
#define GL2_PPL_TABLE_OFF	GL2_FTPM_CORE_SIZE
#define GL2_PPL_FTE_MAX_SIZE	_GL2_U(0x8000000) /* 128 MiB = 32M x uint32_t = 512 GiB */
#define GL2_PPL_L2_WRC_MAX_SIZE	_GL2_U(0x8000)    /* 32 KiB = 16384 x uint16_t = 512 GiB */
#define GL2_PPL_META_MAX_SIZE	_GL2_U(0x8008000) /* ~128 MiB max (FTE + L2_WRC) */
#define GL2_PPL_MAX_PAGES	_GL2_U(0x2000000) /* 32M x 16 KiB = 512 GiB */
#define GL2_PPL_L2_WRC_COUNT	_GL2_U(16384)     /* 512 GiB / 32 MiB L2 blocks */
#define GL2_PPL_L1_WRC_COUNT	_GL2_U(8)         /* 512 GiB / 64 GiB L1 blocks */

#define GL2_FTPM_MAX_CPUS	_GL2_U(64)
#define GL2_FTPM_CPU_STACK_SIZE	_GL2_U(0x2000) /* 8 KiB per CPU, 64 * 8 KiB = 512 KiB */
#define GL2_FTPM_CPU_STACK_SHIFT _GL2_U(13)

/* Fixed entry points inside CODE (offsets from CODE base) */
#define GL2_FTPM_SETUP_OFF	_GL2_U(0x0000)
#define GL2_FTPM_ENTRY_OFF	_GL2_U(0x0200)
#define GL2_FTPM_ABORT_OFF	_GL2_U(0x0400)
#define GL2_FTPM_PREOS_OFF	_GL2_U(0x0600)
#define GL2_FTPM_VECTORS_OFF	_GL2_U(0x0800)

/* Offsets inside struct gl2_ftpm_state needed by gl2_ftpm_entry.S */
#define GL2_STATE_OFF_MAGIC		_GL2_U(0x00)
#define GL2_STATE_OFF_LOCK		_GL2_U(0x04)
#define GL2_STATE_OFF_CPU_LOCK		_GL2_U(0x0c)
#define GL2_STATE_OFF_CPU_MPIDR		_GL2_U(0x10)

/* Offsets inside struct gl2_ftpm_ro_view needed by gl2_ftpm_entry.S */
#define GL2_RO_OFF_TRAP_CNT		_GL2_U(0x6400)
#define GL2_RO_OFF_TRAP_ESR		_GL2_U(0x6408)
#define GL2_RO_OFF_TRAP_ELR		_GL2_U(0x6410)

/* Magics */
#define GL2_FTPM_STATE_MAGIC	0x474c3253U /* "GL2S" */
#define GL2_FTPM_RO_MAGIC	0x474c3252U /* "GL2R" */
#define GL2_FTPM_PING_MAGIC	0x474c3254U /* "GL2T" */
#define GL2_FTPM_BLOB_MAGIC	0x474c3242U /* "GL2B" */
#define GL2_FTPM_QUOTE_MAGIC	0x474c3251U /* "GL2Q" */
#define GL2_FTPM_ATTEST_MAGIC	0x474c3241U /* "GL2A" */
#define GL2_FTPM_ABI_VERSION	3U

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
#define GL2_FTPM_OP_EXPORT_NVRAM	7ULL /* x1 = 0; 32B SEP wrap key in cmd_buf -> AEAD NVRAM blob */
#define GL2_FTPM_OP_IMPORT_NVRAM	8ULL /* x1 = blob_len; 32B wrap key + blob in cmd_buf */

/* Open-PPL (GL2 Page-Table & MMIO Monitor) opcodes passed in x0 */
#define GL2_PPL_OP_INFO			16ULL /* returns caps/flags in x0, counts in x1 */
#define GL2_PPL_OP_LOCK_GXF		17ULL /* x1 = mask to OR into GXF_CONFIG_EL1; x1_out = readback */
#define GL2_PPL_OP_LOCK_VMSA		18ULL /* x1 = mask to OR into VMSA_LOCK_EL1; x1_out = readback */
#define GL2_PPL_OP_SET_TTBR0		19ULL /* x1 = new TTBR0_EL1; x1_out = readback */
#define GL2_PPL_OP_WRITE_PTE		20ULL /* x1 = entry_va, x2 = new_val, x3 = level */
#define GL2_PPL_OP_CMPXCHG_PTE		21ULL /* x1 = entry_va, x2 = old_val, x3 = new_val; x1_out = prev */
#define GL2_PPL_OP_XCHG_PTE		22ULL /* x1 = entry_va, x2 = new_val; x1_out = prev */
#define GL2_PPL_OP_PT_PROMOTE		23ULL /* x1 = linear_va, x2 = linear_pte_va, x3 = pt_type */
#define GL2_PPL_OP_PT_DEMOTE		24ULL /* x1 = linear_va, x2 = linear_pte_va */
#define GL2_PPL_OP_REGISTER_MMIO	25ULL /* x1 = pa_base, x2 = size, x3 = kind | (flags << 16) */
#define GL2_PPL_OP_SET_ENFORCE		26ULL /* x1 = 1 (monotonic latch) */
#define GL2_PPL_OP_WRITE_HCR		27ULL /* x1 = new HCR_EL2 (must preserve HCR_E2H) */
#define GL2_PPL_OP_QUERY_PA		28ULL /* x1 = pa; returns GL2_PPL_TYPE_* or 0x100|kind */
#define GL2_PPL_OP_PROBE_REG		29ULL /* x1 = reg_id (0..6); x1_out = sysreg value */
#define GL2_PPL_OP_SET_TTBR1		30ULL /* x1 = new TTBR1_EL1 (ASID-only); x1_out = readback */
#define GL2_PPL_OP_CLEAR_VMSA		31ULL /* x1 = 0; clears VMSA_LOCK_EL1 if unlocked; x1_out = rb */
#define GL2_PPL_OP_WRITE_GXF		32ULL /* x1 = exact GXF_CONFIG_EL1 (bit0 must be 1); x1_out = rb */
#define GL2_PPL_OP_SET_TCR		33ULL /* x1 = clear_mask, x2 = set_val (TG0/T0SZ only); x1_out = rb */
#define GL2_PPL_OP_SET_SCTLR		34ULL /* x1 = clear_mask, x2 = set_val (EL0/TIDCP/PAC/MTE only); x1_out = rb */
#define GL2_PPL_OP_SWITCH_MM		35ULL /* x1 = reserved_ttbr0, x2 = new_ttbr0, x3 = tg0 or ~0ULL */
#define GL2_PPL_OP_DMA_CHECK_PA		36ULL /* x1 = pa, x2 = size; returns 0 or -EPERM */
#define GL2_PPL_OP_LOAD_STAGE2		37ULL /* x1 = vtcr_el2, x2 = vttbr_el2 */
#define GL2_PPL_OP_WRITE_HCRX		38ULL /* x1 = hcrx_el2 */
#define GL2_PPL_OP_WRITE_S2_PTE		39ULL /* x1 = entry_va, x2 = new_val, x3 = level */
#define GL2_PPL_OP_CMPXCHG_S2_PTE	40ULL /* x1 = entry_va | (level & 3), x2 = old, x3 = new; x1_out = prev */
#define GL2_PPL_OP_MMIO_WRITE32		41ULL /* x1 = mmio_va, x2 = val32, x3 = flags (0) */
#define GL2_PPL_OP_LOCK_MMIO_VA		42ULL /* x1 = mmio_va, x2 = pte_va -> SPRR Slot 8 (G:RW, N:RO) */
#define GL2_PPL_OP_S2_PT_DEMOTE		43ULL /* x1 = linear_va, x2 = linear_pte_va, x3 = level */
#define GL2_PPL_OP_WRITE_PTE_BATCH	44ULL /* x1 = req_va, x2 = count | (mode << 16), x3 = flags */

#define GL2_PPL_BATCH_MAX		128U  /* matches ARM64 16 KiB CONT_PTES */
#define GL2_PPL_BATCH_MODE_WRITE	0U    /* xchg(*entry_va, new_val) */
#define GL2_PPL_BATCH_MODE_MODIFY_PROT	1U    /* cmpxchg preserving HW AF/dirty */
#define GL2_PPL_BATCH_MODE_CLEAR	2U    /* xchg(*entry_va, 0), returns prev in new_val */

#define GL2_PPL_SWITCH_MM_KEEP_TG0	(~0ULL)

/* 4-bit physical page ownership types stored in PPL_TABLE */
#define GL2_PPL_TYPE_NORMAL		0U
#define GL2_PPL_TYPE_PT_L0		1U
#define GL2_PPL_TYPE_PT_L1		2U
#define GL2_PPL_TYPE_PT_L2		3U
#define GL2_PPL_TYPE_PT_L3_KERN		4U
#define GL2_PPL_TYPE_PT_L3		GL2_PPL_TYPE_PT_L3_KERN
#define GL2_PPL_TYPE_PT_L3_USER		5U
#define GL2_PPL_TYPE_PRIVATE		6U
#define GL2_PPL_TYPE_RO_VIEW		7U
#define GL2_PPL_TYPE_MAILBOX		8U
#define GL2_PPL_TYPE_S2_PT		9U
#define GL2_PPL_TYPE_PT_L0_USER		10U
#define GL2_PPL_TYPE_PT_L1_USER		11U
#define GL2_PPL_TYPE_PT_L2_USER		12U
#define GL2_PPL_TYPE_RESERVED		15U

/* TPM 2.0 SSO object, policy session, and NV storage limits (in STATE) */
#define GL2_FTPM_MAX_OBJECTS		16U
#define GL2_FTPM_MAX_SESSIONS		8U
#define GL2_FTPM_MAX_NV			8U
#define GL2_FTPM_NV_MAX_DATA		512U
#define GL2_FTPM_OBJ_PUB_MAX		128U
#define GL2_FTPM_OBJ_SECRET_MAX		128U
#define GL2_FTPM_NVRAM_MAGIC		0x474c324eU /* "GL2N" */

/* Protected MMIO classes & flags */
#define GL2_PPL_MAX_MMIO		96U
#define GL2_PPL_MMIO_KIND_DART		1U
#define GL2_PPL_MMIO_KIND_SART		2U
#define GL2_PPL_MMIO_KIND_SEP		3U
#define GL2_PPL_MMIO_KIND_GPU_UAT	4U
#define GL2_PPL_MMIO_FLAG_ALLOW_RO	(1U << 0)
#define GL2_PPL_MMIO_FLAG_DMA_GUARD	(1U << 1)
#define GL2_PPL_MMIO_FLAG_GL2_MEDIATED	(1U << 2) /* DART/SART Slot-8 N:RO + GL2 write mediation */
#define GL2_PPL_MMIO_FLAG_DART_T8110	(1U << 3) /* T8110/Gen2+ DART layout (TCR@0x1000, TTBR@0x1400) */
#define GL2_PPL_MMIO_FLAG_SART_V4	(1U << 3) /* SARTv4 layout (PADDR@0x60, SIZE@0xc0) */

/* Probe register IDs for GL2_PPL_OP_PROBE_REG */
#define GL2_PPL_REG_GXF_CONFIG		0ULL
#define GL2_PPL_REG_VMSA_LOCK		1ULL
#define GL2_PPL_REG_SPRR_CONFIG		2ULL
#define GL2_PPL_REG_TTBR0		3ULL
#define GL2_PPL_REG_TTBR1		4ULL
#define GL2_PPL_REG_HCR_EL2		5ULL
#define GL2_PPL_REG_SPR_LOCKDOWN	6ULL

/* GL2_PPL_OP_INFO feature/state flags returned in x0 */
#define GL2_PPL_CAP_PRESENT		(1ULL << 0)
#define GL2_PPL_CAP_ENFORCING		(1ULL << 1)
#define GL2_PPL_CAP_GXF_LOCKED		(1ULL << 2)
#define GL2_PPL_CAP_VMSA_LOCKED		(1ULL << 3)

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
	/* Open-PPL live telemetry (updated by GL2, read-only to EL2) */
	uint32_t ppl_enforcing;
	uint32_t ppl_pt_pages;
	uint32_t ppl_mmio_count;
	uint32_t ppl_gxf_locked;
	uint32_t ppl_vmsa_locked;
	uint32_t ppl_reserved0;
	uint64_t ppl_dram_base;
	uint64_t ppl_dram_size;
	uint64_t ppl_pte_writes;
	uint64_t ppl_pte_rejected;
	uint64_t ppl_gxf_config;
	uint64_t ppl_vmsa_lock;
	uint64_t ppl_trap_count;
	uint64_t ppl_last_trap_esr;
	uint64_t ppl_last_trap_elr;
	uint64_t ppl_mmio_writes;
	uint64_t ppl_mmio_rejected;
	uint64_t ppl_s2_pte_writes;
	uint64_t ppl_s2_pte_rejected;
	uint32_t ppl_s2_pt_pages;
	uint32_t ppl_mmio_locked_pages;
};

struct gl2_ppl_mmio_range {
	uint64_t base;
	uint64_t size;
	uint32_t kind;
	uint32_t flags;
};

struct gl2_ppl_pte_batch_entry {
	uint64_t entry_va;
	uint64_t new_val;
};

/*
 * Unified 32-bit per-16 KiB-page frame table entry in reg[1] (SPRR Slot 1):
 *   pin_lock: bit 0 = exclusive retype lock (PT_PROMOTE/PT_DEMOTE),
 *             bits [15:1] = shared pin count (+2 per concurrent PTE writer).
 *   type_wrc: bits [3:0] = GL2_PPL_TYPE_*,
 *             bits [15:4] = 12-bit zero-biased writable refcount
 *                           (0x000 = 1, 0x001..0xffd = 2..4094,
 *                            0xffe = 0, 0xfff = sticky saturated).
 * Zero-initialized memory represents { pin_lock = 0, NORMAL, wrc = 1 }.
 */
struct gl2_ppl_fte {
	uint16_t pin_lock;
	uint16_t type_wrc;
};

#define GL2_PPL_WRC_MAX_RAW	0xffdU
#define GL2_PPL_WRC_ZERO	0xffeU
#define GL2_PPL_WRC_SAT		0xfffU

struct gl2_ppl_cpu_slot {
	uint64_t pinned_idx_p1; /* 1-based FTE index shared-pinned (+2), 0 = none */
	uint64_t excl_idx_p1;   /* 1-based FTE index excl-locked (bit 0), 0 = none */
	uint64_t pte_writes;
	uint64_t mmio_writes;
	uint64_t pad[4];
} __attribute__((aligned(64)));

struct gl2_ppl_state {
	uint32_t kern_lock;		/* exclusive spinlock for rare kernel PT / retype ops */
	uint32_t kern_lock_owner;	/* 1-based CPU slot holding kern_lock (for abort recovery) */
	uint32_t enforcing;		/* 0 = bringup/audit, 1 = monotonic enforcing */
	uint32_t gxf_locked;
	uint32_t vmsa_locked;
	uint32_t mmio_count;
	uint32_t pt_pages;
	uint32_t s2_pt_pages;
	uint32_t mmio_locked_pages;
	uint32_t has_linear_va_offset;
	uint32_t linear_spine_pinned;
	uint64_t dram_base;
	uint64_t dram_size;
	uint64_t max_pages;
	uint64_t carveout_pa;
	uint64_t carveout_size;
	uint64_t meta_pa;
	uint64_t meta_size;
	uint64_t fte_size;
	uint64_t l2_wrc_off;
	uint64_t l2_wrc_size;
	uint64_t gxf_lock_val;
	uint64_t vmsa_lock_val;
	uint64_t linear_va_offset;
	uint64_t mmio_max_end;		/* highest registered MMIO end PA for O(1) reject */
	/* Immutable linear-map spine verified & pinned at SET_ENFORCE */
	uint64_t lin_l0_pa;
	uint64_t lin_l1_pa;
	uint64_t lin_l2_pa[GL2_PPL_L1_WRC_COUNT];
	uint16_t lin_l0_idx;
	uint16_t lin_l1_first;
	uint16_t lin_l1_last;
	uint16_t lin_l2_count;
	uint16_t lin_l2_first[GL2_PPL_L1_WRC_COUNT];
	uint16_t lin_l2_last[GL2_PPL_L1_WRC_COUNT];
	uint16_t l1_wrc[GL2_PPL_L1_WRC_COUNT];
	struct gl2_ppl_mmio_range mmio[GL2_PPL_MAX_MMIO];
	struct gl2_ppl_cpu_slot cpu[GL2_FTPM_MAX_CPUS];
};

struct gl2_ftpm_obj {
	uint32_t handle;
	uint32_t parent_handle;
	uint32_t attrs;
	uint16_t type;
	uint16_t pub_len;
	uint16_t secret_len;
	uint16_t auth_len;
	uint8_t auth_policy[GL2_FTPM_SHA256_SIZE];
	uint8_t auth_value[GL2_FTPM_SHA256_SIZE];
	uint8_t priv[32];
	uint8_t pub_x[32];
	uint8_t pub_y[32];
	uint8_t secret[GL2_FTPM_OBJ_SECRET_MAX];
	uint8_t name[GL2_FTPM_AK_NAME_LEN];
	uint8_t pad[2];
	uint8_t pub_blob[GL2_FTPM_OBJ_PUB_MAX];
};

struct gl2_ftpm_session {
	uint32_t handle;
	uint8_t active;
	uint8_t type; /* 0x01 = policy, 0x03 = trial */
	uint8_t pad[2];
	uint8_t digest[GL2_FTPM_SHA256_SIZE];
	uint8_t nonce_tpm[GL2_FTPM_SHA256_SIZE];
};

struct gl2_ftpm_nv {
	uint32_t handle;
	uint32_t attrs;
	uint16_t data_size;
	uint16_t auth_len;
	uint8_t written;
	uint8_t write_locked;
	uint8_t read_locked;
	uint8_t pad;
	uint8_t auth_policy[GL2_FTPM_SHA256_SIZE];
	uint8_t auth_value[GL2_FTPM_SHA256_SIZE];
	uint8_t data[GL2_FTPM_NV_MAX_DATA];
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
	struct gl2_ppl_state ppl;
	uint32_t next_transient_seq;
	uint32_t nvram_gen;
	struct gl2_ftpm_obj objects[GL2_FTPM_MAX_OBJECTS];
	struct gl2_ftpm_session sessions[GL2_FTPM_MAX_SESSIONS];
	struct gl2_ftpm_nv nv[GL2_FTPM_MAX_NV];
};

_Static_assert(sizeof(struct gl2_ftpm_state) <= GL2_FTPM_STATE_SIZE,
	       "struct gl2_ftpm_state exceeds GL2_FTPM_STATE_SIZE");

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
