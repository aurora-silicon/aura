/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Self-contained, freestanding, position-independent GL2 resident fTPM monitor.
 * Runs exclusively in Apple Silicon Guarded Level 2 (GL2) inside SPRR slot 0
 * (G:RX, N:--), accessing:
 *   - STATE   at base + 0x20000 (SPRR slot 1: G:RW, N:--)
 *   - RO_VIEW at base + 0x40000 (SPRR slot 8: G:RW, N:RO)
 *   - MAILBOX at base + 0x50000 (SPRR slot 3: G:RW, N:RW)
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gl2_ftpm_abi.h"
#include "gl2_ftpm_ak.h"
#ifdef GL2_PTMON_BLOB
#include "gl2_pt_core.h"
#include "gl2_pt_dma.h"
#include "gl2_pt_insn_scan.h"

_Static_assert(GL2_PT_STATE_SUBOFF + sizeof(struct gl2_pt_state) <= GL2_FTPM_STATE_SIZE,
	       "gl2_pt_state exceeds 128 KiB STATE region");
_Static_assert(sizeof(struct gl2_ftpm_ro_view) <= GL2_PT_DIAG_RO_OFF,
	       "gl2_ftpm_ro_view overlaps GL2_PT_DIAG_RO_OFF");
_Static_assert(GL2_PT_DIAG_RO_OFF + sizeof(struct gl2_pt_diag_view) <= GL2_FTPM_RO_SIZE,
	       "gl2_pt_diag_view exceeds 64 KiB RO_VIEW region");
_Static_assert(sizeof(struct gl2_pt_cpu_diag) == 320,
	       "gl2_pt_cpu_diag stride mismatch with ABI");
_Static_assert(offsetof(struct gl2_pt_diag_view, cpus) == 64 &&
	       offsetof(struct gl2_pt_cpu_diag, last_op_entered) == 304 &&
	       offsetof(struct gl2_pt_cpu_diag, last_op_completed) == 312 &&
	       offsetof(struct gl2_pt_diag_view, cpu_reset) == GL2_PT_DIAG_RESET_OFF &&
	       sizeof(struct gl2_pt_cpu_reset_diag) == 16 &&
	       offsetof(struct gl2_pt_diag_view, adopt_fail) == GL2_PT_DIAG_ADOPT_OFF &&
	       sizeof(struct gl2_pt_adopt_diag) == 64 &&
	       offsetof(struct gl2_pt_diag_view, uat_scan_fail) == GL2_PT_DIAG_UAT_SCAN_OFF &&
	       sizeof(struct gl2_pt_uat_scan_diag) == 48 &&
	       offsetof(struct gl2_pt_diag_view, uat_scan_log) == GL2_PT_DIAG_UAT_SCAN_LOG_OFF &&
	       sizeof(struct gl2_pt_uat_scan_entry) == 32 &&
	       sizeof(struct gl2_pt_uat_scan_log) == 336 &&
	       sizeof(struct gl2_pt_diag_view) == 11264,
	       "gl2_pt_diag_view offsets mismatch with entry assembly");
_Static_assert(GL2_PT_DIAG_RO_OFF + sizeof(struct gl2_pt_diag_view) <= GL2_PT_CRASH_RO_OFF &&
	       GL2_PT_CRASH_RO_OFF + sizeof(struct gl2_pt_crash_record) <= GL2_FTPM_RO_SIZE &&
	       sizeof(struct gl2_pt_crash_record) == GL2_PT_CRASH_RO_SIZE,
	       "gl2_pt_crash_record placement/size mismatch in RO_VIEW");
_Static_assert(GL2_PT_CRASH_RO_OFF + sizeof(struct gl2_pt_crash_record) <= GL2_PT_DMA_INV_RO_OFF &&
	       GL2_PT_DMA_INV_RO_OFF + sizeof(struct gl2_pt_dma_inv_view) <= GL2_FTPM_RO_SIZE &&
	       sizeof(struct gl2_pt_dma_inv_entry) == 24 &&
	       sizeof(struct gl2_pt_dma_inv_view) == GL2_PT_DMA_INV_RO_SIZE &&
	       GL2_PT_DMA_INV_MAX_ENTRIES == GL2_PT_MAX_DMA_MMIO,
	       "gl2_pt_dma_inv_view placement/size mismatch in RO_VIEW");
_Static_assert(GL2_DMA_INV_KIND_NONE == GL2_PT_DMA_MMIO_KIND_NONE &&
	       GL2_DMA_INV_KIND_DART == GL2_PT_DMA_MMIO_KIND_DART &&
	       GL2_DMA_INV_KIND_SART == GL2_PT_DMA_MMIO_KIND_SART &&
	       GL2_DMA_INV_KIND_NVMMU == GL2_PT_DMA_MMIO_KIND_NVMMU &&
	       GL2_DMA_INV_KIND_CPU_RESET == GL2_PT_DMA_MMIO_KIND_CPU_RESET &&
	       GL2_DMA_INV_S_SCANNING == GL2_DMA_MMIO_S_SCANNING &&
	       GL2_DMA_INV_S_READY == GL2_DMA_MMIO_S_READY &&
	       GL2_DMA_INV_S_UNMEDIATED == GL2_DMA_MMIO_S_UNMEDIATED &&
	       GL2_DMA_INV_S_HAS_CTC == GL2_DMA_MMIO_S_HAS_CTC &&
	       GL2_DMA_INV_S_BOOT_INV == GL2_DMA_MMIO_S_BOOT_INV &&
	       GL2_DMA_INV_S_MON_MAPPED == GL2_DMA_MMIO_S_MON_MAPPED &&
	       GL2_DMA_INV_S_SART_SNAP == GL2_DMA_MMIO_S_SART_SNAP &&
	       GL2_DMA_INV_S_PROBED == GL2_DMA_MMIO_S_PROBED &&
	       GL2_DMA_INV_S_DEFER_USB == GL2_DMA_MMIO_S_DEFER_USB &&
	       GL2_DMA_INV_S_ADOPTED == GL2_DMA_MMIO_S_ADOPTED &&
	       GL2_DMA_INV_S_FAULTED == GL2_DMA_MMIO_S_FAULTED &&
	       GL2_DMA_INV_S_RO_ONLY == GL2_DMA_MMIO_S_RO_ONLY,
	       "gl2_pt_dma_inv_view ABI constants mismatch internal DMA constants");
_Static_assert(GL2_PT_DMA_INV_RO_OFF + sizeof(struct gl2_pt_dma_inv_view) <= GL2_PT_DMA_LEAF_RO_OFF &&
	       GL2_PT_DMA_LEAF_RO_OFF + sizeof(struct gl2_pt_dma_leaf_view) <= GL2_FTPM_RO_SIZE &&
	       sizeof(struct gl2_pt_dma_leaf_entry) == 16 &&
	       sizeof(struct gl2_pt_dma_leaf_view) == GL2_PT_DMA_LEAF_RO_SIZE &&
	       GL2_PT_DMA_LEAF_MAX_ENTRIES == GL2_PT_MAX_DMA_LEAF_MMIO,
	       "gl2_pt_dma_leaf_view placement/size mismatch in RO_VIEW");
_Static_assert(offsetof(struct gl2_pt_crash_record, magic) == 0x00 &&
	       offsetof(struct gl2_pt_crash_record, version) == 0x04 &&
	       offsetof(struct gl2_pt_crash_record, seq) == 0x08 &&
	       offsetof(struct gl2_pt_crash_record, cpu_slot) == 0x10 &&
	       offsetof(struct gl2_pt_crash_record, check_failed) == 0x14 &&
	       offsetof(struct gl2_pt_crash_record, vector_slot) == 0x18 &&
	       offsetof(struct gl2_pt_crash_record, flags) == 0x1C &&
	       offsetof(struct gl2_pt_crash_record, op) == 0x20 &&
	       offsetof(struct gl2_pt_crash_record, arg0) == 0x28 &&
	       offsetof(struct gl2_pt_crash_record, arg1) == 0x30 &&
	       offsetof(struct gl2_pt_crash_record, esr_gl1) == 0x38 &&
	       offsetof(struct gl2_pt_crash_record, elr_gl1) == 0x40 &&
	       offsetof(struct gl2_pt_crash_record, far_gl1) == 0x48 &&
	       offsetof(struct gl2_pt_crash_record, spsr_gl1) == 0x50 &&
	       offsetof(struct gl2_pt_crash_record, aspsr_gl1) == 0x58 &&
	       offsetof(struct gl2_pt_crash_record, sp_at_abort) == 0x60 &&
	       offsetof(struct gl2_pt_crash_record, orig_elr_gl1) == 0x68 &&
	       offsetof(struct gl2_pt_crash_record, orig_spsr_gl1) == 0x70 &&
	       offsetof(struct gl2_pt_crash_record, tcr_at_abort) == 0x78,
	       "gl2_pt_crash_record field offsets mismatch with abort assembly");
_Static_assert(GL2_PT_MAX_CPUS == GL2_FTPM_MAX_CPUS,
	       "GL2_PT_MAX_CPUS must match GL2_FTPM_MAX_CPUS");
_Static_assert(sizeof(struct gl2_pt_cpu_start_req) == 64,
	       "gl2_pt_cpu_start_req size mismatch with reset entry assembly");
_Static_assert(offsetof(struct gl2_pt_cpu_start_req, kernel_root_pa) == 0 &&
	       offsetof(struct gl2_pt_cpu_start_req, tcr_el1) == 8 &&
	       offsetof(struct gl2_pt_cpu_start_req, mair_el1) == 16 &&
	       offsetof(struct gl2_pt_cpu_start_req, sctlr_el1) == 24 &&
	       offsetof(struct gl2_pt_cpu_start_req, vbar_el1) == 32 &&
	       offsetof(struct gl2_pt_cpu_start_req, entry_va) == 40 &&
	       offsetof(struct gl2_pt_cpu_start_req, context_arg) == 48,
	       "gl2_pt_cpu_start_req field offsets mismatch with reset entry assembly");

static __attribute__((noinline)) void
gl2_ftpm_sync_dma_inv_ex(const struct gl2_pt_state *pt, uintptr_t base,
			 uint64_t pa_base)
{
	struct gl2_pt_dma_inv_view *view =
		(struct gl2_pt_dma_inv_view *)(base + GL2_FTPM_RO_OFF +
					       GL2_PT_DMA_INV_RO_OFF);
	if (__atomic_load_n(&view->magic, __ATOMIC_ACQUIRE) != GL2_PT_DMA_INV_MAGIC)
		return;
	uint32_t cnt = __atomic_load_n(&pt->dma.mmio_count, __ATOMIC_ACQUIRE);

	if (cnt > GL2_PT_DMA_INV_MAX_ENTRIES)
		cnt = GL2_PT_DMA_INV_MAX_ENTRIES;
	if (cnt > view->count)
		cnt = view->count;
	for (uint32_t i = 0; i < cnt; i++) {
		if (pa_base && view->entries[i].pa_base != pa_base)
			continue;
		uint16_t st = __atomic_load_n(&pt->dma.mmio[i].state, __ATOMIC_ACQUIRE);
		uint8_t rsn = __atomic_load_n(&pt->dma.mmio[i].reason, __ATOMIC_ACQUIRE);

		if (!pa_base) {
			uint8_t pf = (uint8_t)(view->entries[i].probe_flags |
					       __atomic_load_n(&pt->dma.mmio_probe_flags[i],
							       __ATOMIC_ACQUIRE));

			__atomic_store_n(&view->entries[i].probe_flags, pf, __ATOMIC_RELAXED);
		}
		__atomic_store_n(&view->entries[i].reason, rsn, __ATOMIC_RELEASE);
		__atomic_store_n(&view->entries[i].state, st, __ATOMIC_RELEASE);
		if (pa_base)
			break;
	}
}

#define gl2_ftpm_sync_dma_inv(pt, base, pa) gl2_ftpm_sync_dma_inv_ex((pt), (base), (pa))
#define gl2_ftpm_sync_dma_inv_all(pt, base) gl2_ftpm_sync_dma_inv_ex((pt), (base), 0ULL)

static __attribute__((noinline)) void
gl2_ftpm_sync_dma_leaf(const struct gl2_pt_state *pt, uintptr_t base)
{
	struct gl2_pt_dma_leaf_view *view =
		(struct gl2_pt_dma_leaf_view *)(base + GL2_FTPM_RO_OFF +
						GL2_PT_DMA_LEAF_RO_OFF);
	if (__atomic_load_n(&view->magic, __ATOMIC_ACQUIRE) != GL2_PT_DMA_LEAF_MAGIC)
		return;
	uint32_t cnt = pt->dma.leaf_mmio_count;

	if (cnt > GL2_PT_DMA_LEAF_MAX_ENTRIES)
		cnt = GL2_PT_DMA_LEAF_MAX_ENTRIES;
	for (uint32_t i = 0; i < cnt; i++) {
		view->entries[i].pa_base = pt->dma.leaf_mmio[i].pa_base;
		view->entries[i].size = pt->dma.leaf_mmio[i].size;
	}
	__atomic_store_n(&view->count, cnt, __ATOMIC_RELEASE);
}
#endif

/* TPM 2.0 constants */
#define TPM2_ST_NO_SESSIONS		0x8001U
#define TPM2_ST_SESSIONS		0x8002U

#define TPM2_RC_SUCCESS			0x00000000U
#define TPM2_RC_HANDLE			0x0000008BU
#define TPM2_RC_VALUE			0x00000084U
#define TPM2_RC_FAILURE			0x00000101U
#define TPM2_RC_COMMAND_SIZE		0x00000142U
#define TPM2_RC_COMMAND_CODE		0x00000143U

#define TPM2_CC_CLEAR			0x00000126U
#define TPM2_CC_PCR_ALLOCATE		0x0000012BU
#define TPM2_CC_HIERARCHY_CHANGE_AUTH	0x00000129U
#define TPM2_CC_SELF_TEST		0x00000143U
#define TPM2_CC_STARTUP			0x00000144U
#define TPM2_CC_SHUTDOWN		0x00000145U
#define TPM2_CC_QUOTE			0x00000158U
#define TPM2_CC_FLUSH_CONTEXT		0x00000165U
#define TPM2_CC_READ_PUBLIC		0x00000173U
#define TPM2_CC_GET_CAPABILITY		0x0000017AU
#define TPM2_CC_GET_RANDOM		0x0000017BU
#define TPM2_CC_PCR_READ		0x0000017EU
#define TPM2_CC_PCR_EXTEND		0x00000182U

#define TPM2_CAP_ALGS			0x00000000U
#define TPM2_CAP_HANDLES		0x00000001U
#define TPM2_CAP_COMMANDS		0x00000002U
#define TPM2_CAP_PCRS			0x00000005U
#define TPM2_CAP_TPM_PROPERTIES		0x00000006U
#define TPM2_CAP_ECC_CURVES		0x00000008U

#define TPM2_ALG_SHA1			0x0004U
#define TPM2_ALG_HMAC			0x0005U
#define TPM2_GENERATED_VALUE		0xff544347U
#define TPM2_ST_ATTEST_QUOTE		0x8018U

#ifndef GL2_FTPM_HOST_TEST
/* Provide freestanding libcalls and reuse them directly inside the blob. */
#ifdef GL2_PTMON_BLOB
GL2_VCAVE(1) void *memcpy(void *dst, const void *src, size_t n)
#else
void *memcpy(void *dst, const void *src, size_t n)
#endif
{
	uint8_t *d = (uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;

	while (n--)
		*d++ = *s++;
	return dst;
}

#ifdef GL2_PTMON_BLOB
GL2_VCAVE(6) void *memset(void *dst, int c, size_t n)
#else
void *memset(void *dst, int c, size_t n)
#endif
{
	uint8_t *d = (uint8_t *)dst;

	while (n--)
		*d++ = (uint8_t)c;
	return dst;
}
#define ftpm_memcpy memcpy
#define ftpm_memset memset
#else
static void ftpm_memcpy(void *dst, const void *src, size_t n)
{
	uint8_t *d = (uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;

	while (n--)
		*d++ = *s++;
}

static void ftpm_memset(void *dst, uint8_t v, size_t n)
{
	uint8_t *d = (uint8_t *)dst;

	while (n--)
		*d++ = v;
}
#endif

static GL2_VCAVE(2) void ftpm_zero(volatile void *dst, size_t n)
{
	volatile uint8_t *d = (volatile uint8_t *)dst;

	while (n--)
		*d++ = 0;
}

static GL2_VCAVE(0) int ftpm_ct_eq(const uint8_t *a, const uint8_t *b, size_t n)
{
	uint8_t diff = 0;

	while (n--)
		diff |= (*a++ ^ *b++);
	return diff == 0;
}

static GL2_VCAVE(14) int ftpm_is_all_zero(const uint8_t *p, size_t n)
{
	uint8_t acc = 0;

	while (n--)
		acc |= *p++;
	return acc == 0;
}

static inline uint64_t ftpm_cntpct(void)
{
#ifdef GL2_FTPM_HOST_TEST
	static uint64_t fake_cnt = 1000;

	return ++fake_cnt;
#else
	uint64_t v;

	asm volatile("mrs %0, cntpct_el0" : "=r"(v));
	return v;
#endif
}

#ifdef GL2_FTPM_HOST_TEST
static uint64_t ftpm_host_gxf_status = 1ULL;
static uint64_t ftpm_host_sprr_config = 1ULL;
#endif

static inline uint64_t ftpm_gxf_status(void)
{
#ifdef GL2_FTPM_HOST_TEST
	return ftpm_host_gxf_status;
#else
	uint64_t v;

	asm volatile("mrs %0, s3_6_c15_c8_0" : "=r"(v));
	return v;
#endif
}

static inline uint64_t ftpm_sprr_config(void)
{
#ifdef GL2_FTPM_HOST_TEST
	return ftpm_host_sprr_config;
#else
	uint64_t v;

	asm volatile("mrs %0, s3_6_c15_c1_0" : "=r"(v));
	return v;
#endif
}

#ifdef GL2_PTMON_BLOB

#ifdef GL2_FTPM_HOST_TEST
static uint64_t ftpm_host_hcr_el2;
static inline uint64_t ftpm_sprr_perm_el0(void) { return 0; }
static inline uint64_t ftpm_sprr_perm_el1(void) { return 0; }
static inline uint64_t ftpm_sprr_umask0(void) { return 0; }
static inline uint64_t ftpm_hcr_el2(void) { return ftpm_host_hcr_el2; }
static inline uint64_t ftpm_hcrx_el2(void) { return 0; }
static inline uint64_t ftpm_hacr_el2(void) { return 0; }
static inline uint64_t ftpm_tcr_el1(void) { return 0; }
static inline uint64_t ftpm_sctlr_el1(void) { return 0; }
static inline uint64_t ftpm_mair_el1(void) { return 0; }
static inline uint64_t ftpm_vbar_el1(void) { return 0; }
static inline uint64_t ftpm_ttbr0_el1(void) { return 0; }
static inline uint64_t ftpm_ttbr1_el1(void) { return 0; }
static inline uint32_t ftpm_cpu_id(uintptr_t base) { (void)base; return 0; }
#else
static inline uint64_t ftpm_sprr_perm_el0(void)
{
	uint64_t v;

	asm volatile("mrs %0, s3_6_c15_c1_5" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_sprr_perm_el1(void)
{
	uint64_t v;

	asm volatile("mrs %0, s3_6_c15_c1_6" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_sprr_umask0(void)
{
	uint64_t v;

	asm volatile("mrs %0, s3_6_c15_c3_0" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_hcr_el2(void)
{
	uint64_t v;

	asm volatile("mrs %0, hcr_el2" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_hacr_el2(void)
{
	uint64_t v;

	asm volatile("mrs %0, s3_4_c1_c1_7" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_hcrx_el2(void)
{
	uint64_t mmfr1, v = 0;

	asm volatile("mrs %0, id_aa64mmfr1_el1" : "=r"(mmfr1));
	if (((mmfr1 >> 40) & 0xFULL) != 0)
		asm volatile("mrs %0, s3_4_c1_c2_2" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_tcr_el1(void)
{
	uint64_t v;

	asm volatile("mrs %0, tcr_el1" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_sctlr_el1(void)
{
	uint64_t v;

	asm volatile("mrs %0, sctlr_el1" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_mair_el1(void)
{
	uint64_t v;

	asm volatile("mrs %0, mair_el1" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_vbar_el1(void)
{
	uint64_t v;

	asm volatile("mrs %0, vbar_el1" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_ttbr0_el1(void)
{
	uint64_t v;

	asm volatile("mrs %0, ttbr0_el1" : "=r"(v));
	return v;
}

static inline uint64_t ftpm_ttbr1_el1(void)
{
	uint64_t v;

	asm volatile("mrs %0, ttbr1_el1" : "=r"(v));
	return v;
}

static inline uint32_t ftpm_cpu_id(uintptr_t base)
{
	uintptr_t sp;

	asm volatile("mov %0, sp" : "=r"(sp));
	sp = (sp + GL2_FTPM_CPU_STACK_SIZE - 1U) &
	     ~(uintptr_t)(GL2_FTPM_CPU_STACK_SIZE - 1U);
	uintptr_t stacks = base + GL2_FTPM_STACKS_OFF;

	if (sp <= stacks || sp > base + GL2_FTPM_TOTAL_SIZE)
		return GL2_FTPM_MAX_CPUS;
	return (uint32_t)((sp - stacks) / GL2_FTPM_CPU_STACK_SIZE) - 1U;
}
#endif
#endif /* GL2_PTMON_BLOB */

/*
 * What the calling CPU writes to the state lock: the top of its GL2 stack
 * slot, which no other CPU shares. The abort path uses it to tell whether the
 * call it is unwinding holds the lock.
 */
#ifdef GL2_FTPM_HOST_TEST
static inline uint32_t ftpm_cpu_token(void) { return 1; }
static inline void ftpm_spin_lock(volatile uint32_t *lock, uint32_t token) { *lock = token; }
static inline void ftpm_spin_unlock(volatile uint32_t *lock) { *lock = 0; }
#else
static GL2_VCAVE(6) uint32_t ftpm_cpu_token(void)
{
	uintptr_t sp;

	asm volatile("mov %0, sp" : "=r"(sp));
	sp = (sp + GL2_FTPM_CPU_STACK_SIZE - 1) &
	     ~(uintptr_t)(GL2_FTPM_CPU_STACK_SIZE - 1);
	return (uint32_t)sp | 1U;
}

static GL2_VCAVE(8) void ftpm_spin_lock(volatile uint32_t *lock, uint32_t token)
{
	uint32_t val, status;

	asm volatile(
		"1: ldaxr %w0, [%2]\n"
		"   cbnz  %w0, 2f\n"
		"   stxr  %w1, %w3, [%2]\n"
		"   cbnz  %w1, 1b\n"
		"   b     3f\n"
		"2: wfe\n"
		"   b     1b\n"
		"3:\n"
		: "=&r"(val), "=&r"(status)
		: "r"(lock), "r"(token)
		: "memory");
}

static GL2_VCAVE(12) void ftpm_spin_unlock(volatile uint32_t *lock)
{
	asm volatile("stlr wzr, [%0]\nsev\n" :: "r"(lock) : "memory");
}

#endif

static GL2_VCAVE(14) void ftpm_put_be64(uint8_t *p, uint64_t v)
{
	ftpm_put_be32(p, (uint32_t)(v >> 32));
	ftpm_put_be32(p + 4, (uint32_t)v);
}

static void ftpm_drbg_bytes(struct gl2_ftpm_state *st, uint8_t *out, size_t len)
{
	uint64_t input[2];
	uint8_t blk[32];

	while (len) {
		size_t take = len < 32 ? len : 32;

#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
		input[0] = ++st->drbg_counter;
		input[1] = ftpm_cntpct();
#else
		uint64_t ctr = ++st->drbg_counter;
		uint64_t t = ftpm_cntpct();
		uint8_t *ib = (uint8_t *)input;

		for (int i = 0; i < 8; i++) {
			ib[i] = (uint8_t)(ctr >> (8 * i));
			ib[8 + i] = (uint8_t)(t >> (8 * i));
		}
#endif
		ftpm_hmac_sha256(st->drbg_key, input, sizeof(input), blk);
		/* Forward secrecy: ratchet drbg_key on every block */
		ftpm_hmac_sha256(st->drbg_key, blk, sizeof(blk), st->drbg_key);

		ftpm_memcpy(out, blk, take);
		out += take;
		len -= take;
	}
	ftpm_zero(blk, sizeof(blk));
	ftpm_zero(input, sizeof(input));
}

static void ftpm_pcr_extend_locked(struct gl2_ftpm_state *st,
				   struct gl2_ftpm_ro_view *ro,
				   uint32_t idx, const uint8_t digest[32],
				   uint32_t ev_type, const char *desc)
{
	uint8_t buf[64];

	ftpm_memcpy(buf, st->pcrs[idx], 32);
	ftpm_memcpy(buf + 32, digest, 32);
	ftpm_sha256_once(buf, 64, st->pcrs[idx]);
	ftpm_memcpy(ro->pcrs[idx], st->pcrs[idx], 32);
	ro->pcr_gen++;
	/* A sticky bit also covers generation wrap and saved PCR-bound sessions. */
	for (uint32_t i = 0; i < GL2_FTPM_MAX_SESSIONS; i++)
		if (st->sessions[i].bound & 1U)
			st->sessions[i].stale = 1;

	if (ro->event_count < GL2_FTPM_MAX_EVENTS) {
		struct gl2_ftpm_event *ev = &ro->log[ro->event_count++];

		ev->pcr_index = idx;
		ev->event_type = ev_type;
		ev->seq = ro->pcr_gen;
		ftpm_memcpy(ev->digest, digest, 32);
		ftpm_memset(ev->desc, 0, sizeof(ev->desc));
		if (desc) {
			size_t i = 0;

			while (desc[i] && i + 1 < sizeof(ev->desc)) {
				ev->desc[i] = desc[i];
				i++;
			}
		}
	}
	ftpm_zero(buf, sizeof(buf));
}

static GL2_VCAVE(13) int ftpm_tpm2_err(uint8_t *resp, uint32_t rc)
{
	ftpm_put_be16(resp + 0, TPM2_ST_NO_SESSIONS);
	ftpm_put_be32(resp + 2, 10);
	ftpm_put_be32(resp + 6, rc);
	return 10;
}

static int ftpm_tpm2_selftest(uint8_t *resp)
{
	/* FIPS 180-4 SHA-256("abc") known-answer test */
	static const uint8_t abc[3] = { 'a', 'b', 'c' };
	static const uint8_t expected[32] = {
		0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea,
		0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
		0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c,
		0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad,
	};
	/* RFC 6979 P-256, SHA-256("abc"), test scalar 1, no hedge, low S. */
	static const uint8_t signature[64] = {
		0xde, 0xeb, 0x00, 0x97, 0xa6, 0xb2, 0x73, 0xed,
		0xa8, 0x18, 0x23, 0x51, 0xe3, 0x7e, 0x19, 0x2a,
		0x89, 0xfe, 0x85, 0x29, 0x5b, 0x46, 0x29, 0x3c,
		0x7f, 0x2e, 0xce, 0x0b, 0xf3, 0x68, 0x96, 0x4f,
		0x7f, 0x80, 0x0c, 0x69, 0x26, 0x41, 0x9d, 0x24,
		0x4c, 0xe2, 0x22, 0xf3, 0x12, 0x98, 0x25, 0xd4,
		0xeb, 0x19, 0x0f, 0x2d, 0xcd, 0xa7, 0xc5, 0x22,
		0x1a, 0x34, 0xda, 0x3c, 0xfe, 0x22, 0xa1, 0x6e,
	};
	uint8_t one[32];
	uint8_t actual[64];
	uint8_t out[32];

	ftpm_memset(one, 0, 31);
	one[31] = 1;
	ftpm_sha256_once(abc, 3, out);
	if (!ftpm_ct_eq(out, expected, 32) ||
	    ftpm_p256_ecdsa_sign(one, out, NULL, actual, actual + 32) ||
	    !ftpm_ct_eq(actual, signature, sizeof(actual)))
		return ftpm_tpm2_err(resp, TPM2_RC_FAILURE);

	return ftpm_tpm2_err(resp, TPM2_RC_SUCCESS);
}

static __attribute__((noinline)) int
ftpm_reply_opt_sess(uint8_t *resp, uint16_t tag, uint32_t pos, uint32_t zpad);

#include "gl2_ftpm_sso.h"

static const uint8_t ftpm_pcr_sel_hdr[10] = {
	0, 0, 0, 1, 0, TPM2_ALG_SHA256, 3, 0xFF, 0xFF, 0xFF,
};

static int
ftpm_tpm2_getcap(struct gl2_ftpm_state *st, const uint8_t *cmd,
		 uint32_t cmd_len, uint8_t *resp)
{
	/* Compact (cc - 0x100) | (attr_bits[28:25] << 8) encoding (64 B vs 128 B). */
	static const uint16_t cc_table[] = {
		(uint16_t)((TPM2_CC_EVICT_CONTROL - 0x100U) | (2U << 8)),
		(uint16_t)((TPM2_CC_CREATE_PRIMARY - 0x100U) | (1U << 8) | (8U << 8)),
		(uint16_t)(TPM2_CC_SELF_TEST - 0x100U),
		(uint16_t)(TPM2_CC_STARTUP - 0x100U),
		(uint16_t)(TPM2_CC_SHUTDOWN - 0x100U),
		(uint16_t)((TPM2_CC_CERTIFY - 0x100U) | (2U << 8)),
		(uint16_t)((TPM2_CC_OBJECT_CHANGE_AUTH - 0x100U) | (2U << 8)),
		(uint16_t)((TPM2_CC_CREATE - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_ECDH_ZGEN - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_HMAC - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_LOAD - 0x100U) | (1U << 8) | (8U << 8)),
		(uint16_t)((TPM2_CC_SIGN - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_UNSEAL - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_CONTEXT_LOAD - 0x100U) | (8U << 8)),
		(uint16_t)((TPM2_CC_CONTEXT_SAVE - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_ECDH_KEYGEN - 0x100U) | (1U << 8)),
		(uint16_t)(TPM2_CC_FLUSH_CONTEXT - 0x100U),
		(uint16_t)((TPM2_CC_POLICY_AUTH_VALUE - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_POLICY_COMMAND_CODE - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_POLICY_OR - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_READ_PUBLIC - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_START_AUTH_SESSION - 0x100U) | (2U << 8) | (8U << 8)),
		(uint16_t)((TPM2_CC_VERIFY_SIGNATURE - 0x100U) | (1U << 8)),
		(uint16_t)(TPM2_CC_GET_CAPABILITY - 0x100U),
		(uint16_t)(TPM2_CC_GET_RANDOM - 0x100U),
		(uint16_t)(TPM2_CC_GET_TEST_RESULT - 0x100U),
		(uint16_t)(TPM2_CC_HASH - 0x100U),
		(uint16_t)(TPM2_CC_PCR_READ - 0x100U),
		(uint16_t)((TPM2_CC_POLICY_PCR - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_PCR_EXTEND - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_POLICY_GET_DIGEST - 0x100U) | (1U << 8)),
		(uint16_t)((TPM2_CC_POLICY_PASSWORD - 0x100U) | (1U << 8)),
	};
	static const uint8_t pt_prop_off[] = {
		0x00U, 0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0x06U, 0x07U,
		0x0AU, 0x0BU, 0x0CU, 0x0DU, 0x0EU, 0x0FU, 0x10U, 0x11U,
		0x12U, 0x13U, 0x1EU, 0x1FU, 0x20U, 0x29U, 0x80U, 0x81U,
		0x84U, 0x86U, 0x87U, 0x89U,
	};
	static const uint16_t pt_val16[24] = {
		0xFFF0U, 0U, 159U, 349U, 2026U, 0xFFF1U, 0xFFF2U, 0xFFF3U,
		1U, 0xFFF4U, 2U, GL2_FTPM_MAX_TPM_BUF,
		GL2_FTPM_MAX_OBJECTS, GL2_FTPM_MAX_PERSIST,
		GL2_FTPM_MAX_SESSIONS, GL2_FTPM_MAX_SESSIONS,
		GL2_FTPM_PCR_COUNT, 3U, GL2_FTPM_MAX_TPM_BUF, GL2_FTPM_MAX_TPM_BUF,
		GL2_FTPM_SHA256_SIZE, sizeof(cc_table) / sizeof(cc_table[0]),
		0U, 7U,
	};
	static const uint32_t pt_hi[5] = {
		0x322E3000U, 0x41555241U, 0x474C3220U, 0x6654504DU, 0x00010000U,
	};

	if (cmd_len < 22)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint32_t cap = ftpm_get_be32(cmd + 10);
	uint32_t prop = ftpm_get_be32(cmd + 14);
	uint32_t max_cnt = ftpm_get_be32(cmd + 18);
	uint32_t pos = 10;
	uint8_t more = 0;

	resp[pos++] = 0; /* moreData placeholder */
	ftpm_put_be32(resp + pos, cap);
	pos += 4;
	uint32_t cnt_pos = pos;
	uint32_t n = 0;

	pos += 4;
	if (cap == TPM2_CAP_TPM_PROPERTIES) {
		size_t total = sizeof(pt_prop_off) / sizeof(pt_prop_off[0]);

		for (size_t i = 0; i < total; i++) {
			uint8_t enc = pt_prop_off[i];
			uint32_t pp = ((enc & 0x80U) ? 0x200U : 0x100U) + (enc & 0x7FU);

			if (pp < prop)
				continue;
			if (n >= max_cnt) {
				more = 1;
				break;
			}
			ftpm_put_be32(resp + pos, pp);
			pos += 4;
			uint16_t raw = (i < 24U) ? pt_val16[i] : 0U;
			uint32_t val = (raw >= 0xFFF0U) ? pt_hi[raw - 0xFFF0U] : raw;
			if (pp == 0x207U) {
#if defined(__clang__)
				#pragma clang loop unroll(disable)
#endif
				for (unsigned j = 0; j < GL2_FTPM_MAX_OBJECTS; j++)
					val += !st->objects[j].pub_len;
			} else if (pp == 0x209U) {
#if defined(__clang__)
				#pragma clang loop unroll(disable)
#endif
				for (unsigned j = 0; j < GL2_FTPM_MAX_PERSIST; j++)
					val += !st->persist[j].used;
			} else if (pp == 0x204U || pp == 0x206U) {
#if defined(__clang__)
				#pragma clang loop unroll(disable)
#endif
				for (unsigned j = 0; j < GL2_FTPM_MAX_SESSIONS; j++)
					val += !st->sessions[j].type;
			}
			ftpm_put_be32(resp + pos, val);
			pos += 4;
			n++;
		}
	} else if (cap == TPM2_CAP_HANDLES) {
		uint32_t base = prop & 0xff000000U;
		int persist = base == GL2_FTPM_PERSIST_BASE;
		int sessions = base == TPM2_SAVED_BASE || base == TPM2_POLICY_BASE;
		int saved = base == TPM2_POLICY_BASE;
		uint32_t count = persist ? GL2_FTPM_MAX_PERSIST :
				 sessions ? GL2_FTPM_MAX_SESSIONS :
				 base == GL2_FTPM_AK_HANDLE ? GL2_FTPM_MAX_OBJECTS + 1 : 0;

		for (uint32_t i = 0; i < count; i++) {
			uint32_t h = persist ? st->persist[i].handle : (base + i);

			if ((persist && !st->persist[i].used) || h < prop)
				continue;
			if (sessions) {
				if (!st->sessions[i].type || !st->sessions[i].saved != !saved)
					continue;
				h = saved ? (TPM2_SAVED_BASE + i) :
				    ftpm_session_live_handle(st, i);
			} else if (!persist && i && !st->objects[i - 1].pub_len) {
				continue;
			}
			if (n >= max_cnt) {
				more = 1;
				break;
			}
			ftpm_put_be32(resp + pos + 4 * n++, h);
		}
		pos += 4 * n;
	} else if (cap == TPM2_CAP_PCRS) {
		n = 1;
		ftpm_memcpy(resp + pos, ftpm_pcr_sel_hdr + 4, sizeof(ftpm_pcr_sel_hdr) - 4);
		pos += (uint32_t)sizeof(ftpm_pcr_sel_hdr) - 4U;
	} else if (cap == TPM2_CAP_COMMANDS) {
		size_t total = sizeof(cc_table) / sizeof(cc_table[0]);

		for (size_t i = 0; i < total; i++) {
			uint32_t cc = 0x100U | (cc_table[i] & 0xFFU);

			if (cc < prop)
				continue;
			if (n >= max_cnt) {
				more = 1;
				break;
			}
			ftpm_put_be32(resp + pos, cc | ((uint32_t)(cc_table[i] >> 8) << 25));
			pos += 4;
			n++;
		}
	} else if (cap == TPM2_CAP_ALGS) {
		static const struct {
			uint16_t alg;
			uint16_t props;
		} algs[] = {
			{ TPM2_ALG_HMAC, 0x0005U },      /* hash + signing */
			{ TPM2_ALG_AES, 0x0002U },       /* symmetric */
			{ TPM2_ALG_KEYEDHASH, 0x0008U }, /* object */
			{ TPM2_ALG_SHA256, 0x0004U },    /* hash */
			{ TPM2_ALG_ECDSA, 0x0101U },     /* asymmetric + signing */
			{ TPM2_ALG_ECDH, 0x0401U },      /* asymmetric + method */
			{ TPM2_ALG_ECC, 0x0009U },       /* asymmetric + object */
			{ TPM2_ALG_CFB, 0x0202U },       /* symmetric + encrypting */
		};
		size_t total = sizeof(algs) / sizeof(algs[0]);

		for (size_t i = 0; i < total; i++) {
			if (algs[i].alg < prop)
				continue;
			if (n >= max_cnt) {
				more = 1;
				break;
			}
			ftpm_put_be16(resp + pos, algs[i].alg);
			pos += 2;
			ftpm_put_be32(resp + pos, algs[i].props);
			pos += 4;
			n++;
		}
	} else if (cap == TPM2_CAP_ECC_CURVES &&
		   prop <= TPM2_ECC_NIST_P256 && max_cnt >= 1) {
		n = 1;
		ftpm_put_be16(resp + pos, TPM2_ECC_NIST_P256);
		pos += 2;
	}
	ftpm_put_be32(resp + cnt_pos, n);

	resp[10] = more;
	return ftpm_reply_nosess(resp, pos);
}

static int
ftpm_tpm2_read_public(struct gl2_ftpm_state *st, const uint8_t *cmd,
		      uint32_t cmd_len, uint8_t *resp)
{
	uint8_t pub[96];

	if (cmd_len < 14)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint32_t handle = ftpm_get_be32(cmd + 10);

	if (handle != GL2_FTPM_AK_HANDLE)
		return ftpm_object_public(st, handle, resp);

	size_t pub_len = ftpm_encode_ak_public(st, pub);
	uint32_t pos = 10;

	/* TPM2B_PUBLIC outPublic + TPM2B_NAME name + qualifiedName */
	pos += ftpm_put_2b(resp + pos, pub, (uint16_t)pub_len);
	pos += ftpm_put_2b(resp + pos, st->ak_name, GL2_FTPM_AK_NAME_LEN);
	pos += ftpm_put_2b(resp + pos, st->ak_name, GL2_FTPM_AK_NAME_LEN);
	return ftpm_reply_nosess(resp, pos);
}

static int
ftpm_tpm2_pcr_read(struct gl2_ftpm_state *st,
		   struct gl2_ftpm_ro_view *ro,
		   const uint8_t *cmd, uint32_t cmd_len,
		   uint8_t *resp)
{
	if (cmd_len < 14)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint32_t sel_cnt = ftpm_get_be32(cmd + 10);
	uint32_t in_pos = 14;
	uint8_t req_mask[3] = { 0, 0, 0 };

	if (sel_cnt > 16)
		return ftpm_tpm2_err(resp, TPM2_RC_VALUE);

	for (uint32_t i = 0; i < sel_cnt; i++) {
		if (in_pos + 3 > cmd_len)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		uint16_t alg = ftpm_get_be16(cmd + in_pos);
		uint8_t sz = cmd[in_pos + 2];

		in_pos += 3;
		if (in_pos + sz > cmd_len)
			return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
		if (alg == TPM2_ALG_SHA256) {
			for (uint8_t b = 0; b < sz && b < 3; b++)
				req_mask[b] |= cmd[in_pos + b];
		}
		in_pos += sz;
	}

	uint8_t out_mask[3] = { 0, 0, 0 };
	uint32_t dig_cnt = 0;
	uint32_t pos = 10;

	ftpm_put_be32(resp + pos, ro->pcr_gen);
	pos += 4;
	/* TPML_PCR_SELECTION */
	ftpm_memcpy(resp + pos, ftpm_pcr_sel_hdr, 7);
	pos += 7;
	uint32_t mask_pos = pos;
	pos += 3;

	/* TPML_DIGEST */
	uint32_t dig_cnt_pos = pos;
	pos += 4;

	for (uint32_t p = 0; p < GL2_FTPM_PCR_COUNT && dig_cnt < 8; p++) {
		if (!(req_mask[p >> 3] & (1U << (p & 7))))
			continue;
		out_mask[p >> 3] |= (uint8_t)(1U << (p & 7));
		pos += ftpm_put_2b(resp + pos, st->pcrs[p], GL2_FTPM_SHA256_SIZE);
		dig_cnt++;
	}

	resp[mask_pos + 0] = out_mask[0];
	resp[mask_pos + 1] = out_mask[1];
	resp[mask_pos + 2] = out_mask[2];
	ftpm_put_be32(resp + dig_cnt_pos, dig_cnt);
	return ftpm_reply_nosess(resp, pos);
}

static uint32_t ftpm_alg_digest_len(uint16_t alg)
{
	switch (alg) {
	case TPM2_ALG_SHA1:
		return 20;
	case TPM2_ALG_SHA256:
		return 32;
	case TPM2_ALG_SHA384:
		return 48;
	case TPM2_ALG_SHA512:
		return 64;
	default:
		return 0;
	}
}

static __attribute__((noinline)) int
ftpm_skip_opt_auth(uint16_t tag, const uint8_t *cmd, uint32_t cmd_len, uint32_t *pos)
{
	if (tag != TPM2_ST_SESSIONS)
		return 1;
	if (*pos + 4 > cmd_len)
		return 0;
	uint32_t auth_sz = ftpm_get_be32(cmd + *pos);

	*pos += 4;
	if (auth_sz > cmd_len - *pos)
		return 0;
	*pos += auth_sz;
	return 1;
}

static __attribute__((noinline)) int
ftpm_reply_opt_sess(uint8_t *resp, uint16_t tag, uint32_t pos, uint32_t zpad)
{
	if (tag != TPM2_ST_SESSIONS)
		return ftpm_reply_nosess(resp, pos);
	ftpm_memset(resp + pos, 0, zpad);
	pos += zpad;
	ftpm_put_be16(resp, tag);
	ftpm_put_be32(resp + 2, pos);
	ftpm_put_be32(resp + 6, TPM2_RC_SUCCESS);
	return (int)pos;
}

static GL2_CLANG_SINGLE int
ftpm_tpm2_pcr_extend(struct gl2_ftpm_state *st,
		     struct gl2_ftpm_ro_view *ro,
		     uint16_t tag, const uint8_t *cmd,
		     uint32_t cmd_len, uint8_t *resp)
{
	uint32_t pos = 10, erc = TPM2_RC_COMMAND_SIZE;

	if (cmd_len < 18)
		goto err;

	uint32_t handle = ftpm_get_be32(cmd + pos);
	pos += 4;
	if (handle >= GL2_FTPM_PCR_COUNT) {
		erc = TPM2_RC_VALUE;
		goto err;
	}
	if (!ftpm_skip_opt_auth(tag, cmd, cmd_len, &pos) || pos + 4 > cmd_len)
		goto err;

	uint32_t cnt = ftpm_get_be32(cmd + pos);
	pos += 4;
	if (cnt > 8) {
		erc = TPM2_RC_VALUE;
		goto err;
	}

	/* Check the whole digest list before any of it changes a PCR. */
	uint32_t list_pos = pos;

	for (int pass = 0; pass < 2; pass++) {
		pos = list_pos;
		for (uint32_t i = 0; i < cnt; i++) {
			if (pos + 2 > cmd_len)
				goto err;
			uint16_t alg = ftpm_get_be16(cmd + pos);
			uint32_t dlen = ftpm_alg_digest_len(alg);

			pos += 2;
			if (!dlen || pos + dlen > cmd_len) {
				erc = TPM2_RC_VALUE;
				goto err;
			}
			if (pass && alg == TPM2_ALG_SHA256)
				ftpm_pcr_extend_locked(st, ro, handle, cmd + pos,
						       GL2_FTPM_EV_RUNTIME_EXT,
						       "tpm2_pcr_extend");
			pos += dlen;
		}
	}

	return ftpm_reply_opt_sess(resp, tag, 10U, 9U);
err:
	return ftpm_tpm2_err(resp, erc);
}

static int
ftpm_tpm2_get_random(struct gl2_ftpm_state *st, uint16_t tag,
				const uint8_t *cmd, uint32_t cmd_len,
				uint8_t *resp)
{
	uint32_t pos = 10;

	if (!ftpm_skip_opt_auth(tag, cmd, cmd_len, &pos) || pos + 2 > cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint16_t req = ftpm_get_be16(cmd + pos);
	uint16_t n = req > 64 ? 64 : req;
	uint32_t out_pos = 10;

	if (tag == TPM2_ST_SESSIONS) {
		ftpm_put_be32(resp + out_pos, (uint32_t)(2 + n));
		out_pos += 4;
	}
	ftpm_put_be16(resp + out_pos, n);
	out_pos += 2;
	if (n)
		ftpm_drbg_bytes(st, resp + out_pos, n);
	return ftpm_reply_opt_sess(resp, tag, out_pos + n, 5U);
}

static __attribute__((noinline)) int
ftpm_process_tpm2_aux(struct gl2_ftpm_state *st, struct gl2_ftpm_ro_view *ro,
		      uint32_t cc, uint16_t tag, const uint8_t *cmd,
		      uint32_t size, uint8_t *resp)
{
	if (cc == TPM2_CC_PCR_EXTEND)
		return ftpm_tpm2_pcr_extend(st, ro, tag, cmd, size, resp);
	if (cc == TPM2_CC_CONTEXT_LOAD) {
		if (tag != TPM2_ST_NO_SESSIONS)
			goto err_size;
		return ftpm_context_load(st, cmd + 10, size - 10, resp);
	}
	if (cc == TPM2_CC_OBJECT_CHANGE_AUTH) {
		if (tag != TPM2_ST_SESSIONS || size < 22)
			goto err_size;
		struct ftpm_reader r = { cmd + 18, size - 18 };

		return ftpm_tpm2_object_change_auth(st, ro,
						    ftpm_get_be32(cmd + 10),
						    ftpm_get_be32(cmd + 14),
						    r, resp);
	}
	if (size < 14 || tag != (cc == TPM2_CC_ECDH_KEYGEN ?
				 TPM2_ST_NO_SESSIONS : TPM2_ST_SESSIONS))
		goto err_size;
	{
		struct ftpm_reader r = { cmd + 14, size - 14 };
		uint32_t h = ftpm_get_be32(cmd + 10);

		if (cc == TPM2_CC_ECDH_KEYGEN)
			return ftpm_tpm2_ecdh_keygen(st, h, r, resp);
		if (cc == TPM2_CC_ECDH_ZGEN)
			return ftpm_tpm2_ecdh_zgen(st, ro, h, r, resp);
		return ftpm_create_load(st, ro, cc, h, r, resp);
	}
err_size:
	return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
}

static __attribute__((noinline)) int ftpm_process_tpm2(struct gl2_ftpm_state *st,
			     struct gl2_ftpm_ro_view *ro,
			     const uint8_t *cmd, uint32_t cmd_len,
			     uint8_t *resp)
{
	if (cmd_len < 10 || cmd_len > GL2_FTPM_MAX_TPM_BUF)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	uint16_t tag = ftpm_get_be16(cmd + 0);
	uint32_t size = ftpm_get_be32(cmd + 2);
	uint32_t cc = ftpm_get_be32(cmd + 6);

	if ((tag != TPM2_ST_NO_SESSIONS && tag != TPM2_ST_SESSIONS) ||
	    size != cmd_len)
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);

	ro->cmd_count++;

	switch (cc) {
	case TPM2_CC_STARTUP:
		st->started = 1;
		st->shutdown = 0;
		return ftpm_reply_nosess(resp, 10);
	case TPM2_CC_SHUTDOWN:
		st->shutdown = 1;
		return ftpm_reply_nosess(resp, 10);
	case TPM2_CC_START_AUTH_SESSION:
		if (tag != TPM2_ST_NO_SESSIONS)
			goto err_size;
		return ftpm_start_session(st, cmd, size, resp);
	case TPM2_CC_CONTEXT_LOAD:
	case TPM2_CC_OBJECT_CHANGE_AUTH:
	case TPM2_CC_ECDH_KEYGEN:
	case TPM2_CC_ECDH_ZGEN:
	case TPM2_CC_PCR_EXTEND:
	case TPM2_CC_CREATE_PRIMARY:
	case TPM2_CC_CREATE:
	case TPM2_CC_LOAD:
		return ftpm_process_tpm2_aux(st, ro, cc, tag, cmd, size, resp);
	case TPM2_CC_GET_TEST_RESULT:
		if (tag != TPM2_ST_NO_SESSIONS || size != 10)
			goto err_size;
		ftpm_put_be16(resp + 10, 0);
		ftpm_put_be32(resp + 12, TPM2_RC_SUCCESS);
		return ftpm_reply_nosess(resp, 16);
	case TPM2_CC_HASH: {
		if (tag != TPM2_ST_NO_SESSIONS || size < 18)
			goto err_size;
		struct ftpm_reader r = { cmd + 10, size - 10 };

		return ftpm_tpm2_hash(st, r, resp);
	}
	case TPM2_CC_EVICT_CONTROL:
	case TPM2_CC_CERTIFY: {
		if (tag != TPM2_ST_SESSIONS || size < 22)
			goto err_size;
		struct ftpm_reader r = { cmd + 18, size - 18 };
		uint32_t h0 = ftpm_get_be32(cmd + 10);
		uint32_t h1 = ftpm_get_be32(cmd + 14);

		return cc == TPM2_CC_EVICT_CONTROL ?
		       ftpm_tpm2_evict_control(st, ro, h0, h1, r, resp) :
		       ftpm_tpm2_certify(st, ro, h0, h1, r, resp);
	}
	case TPM2_CC_CONTEXT_SAVE:
	case TPM2_CC_FLUSH_CONTEXT:
	case TPM2_CC_VERIFY_SIGNATURE:
	case TPM2_CC_POLICY_PCR:
	case TPM2_CC_POLICY_GET_DIGEST:
	case TPM2_CC_POLICY_AUTH_VALUE:
	case TPM2_CC_POLICY_PASSWORD:
	case TPM2_CC_POLICY_COMMAND_CODE:
	case TPM2_CC_POLICY_OR: {
		if (size < 14 || tag != TPM2_ST_NO_SESSIONS)
			goto err_size;
		struct ftpm_reader r = { cmd + 14, size - 14 };
		uint32_t h = ftpm_get_be32(cmd + 10);

		if (cc == TPM2_CC_CONTEXT_SAVE || cc == TPM2_CC_FLUSH_CONTEXT) {
			if (r.left)
				goto err_size;
			return cc == TPM2_CC_CONTEXT_SAVE ?
			       ftpm_context_save(st, h, resp) :
			       ftpm_flush(st, h, resp);
		}
		if (cc == TPM2_CC_VERIFY_SIGNATURE)
			return ftpm_tpm2_verify_sig(st, h, r, resp);
		return ftpm_policy(st, ro, cc, h, r, resp);
	}
	case TPM2_CC_SIGN:
	case TPM2_CC_HMAC:
	case TPM2_CC_UNSEAL: {
		if (size < 14 || tag != TPM2_ST_SESSIONS)
			goto err_size;
		struct ftpm_reader r = { cmd + 14, size - 14 };
		uint32_t h = ftpm_get_be32(cmd + 10);

		if (cc == TPM2_CC_SIGN)
			return ftpm_tpm2_sign(st, ro, h, r, resp);
		return cc == TPM2_CC_HMAC ?
		       ftpm_tpm2_hmac(st, ro, h, r, resp) :
		       ftpm_tpm2_unseal(st, ro, h, r, resp);
	}
	case TPM2_CC_READ_PUBLIC:
		return ftpm_tpm2_read_public(st, cmd, size, resp);
	case TPM2_CC_SELF_TEST:
		return ftpm_tpm2_selftest(resp);
	case TPM2_CC_GET_CAPABILITY:
		return ftpm_tpm2_getcap(st, cmd, size, resp);
	case TPM2_CC_PCR_READ:
		return ftpm_tpm2_pcr_read(st, ro, cmd, size, resp);
	case TPM2_CC_GET_RANDOM:
		return ftpm_tpm2_get_random(st, tag, cmd, size, resp);
	/* Only the dedicated attestation operation may sign with the AK. */
	case TPM2_CC_QUOTE:
	case TPM2_CC_HIERARCHY_CHANGE_AUTH:
		return ftpm_tpm2_err(resp, TPM2_RC_HANDLE);
	case TPM2_CC_PCR_ALLOCATE:
	case TPM2_CC_CLEAR:
	default:
		return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_CODE);
	}
err_size:
	return ftpm_tpm2_err(resp, TPM2_RC_COMMAND_SIZE);
}

#define ftpm_hash_selected_pcrs(st, mask, out) \
	ftpm_hash_pcrs_ex((st), (mask), 1, (out))

static uint64_t ftpm_clock_ms(const struct gl2_ftpm_state *st)
{
#ifdef GL2_FTPM_HOST_TEST
	uint64_t hz = 1000;
#else
	uint64_t hz;
	asm volatile("mrs %0, cntfrq_el0" : "=r"(hz));
#endif
	uint64_t ticks = ftpm_cntpct() - st->boot_epoch;
	return hz ? (ticks / hz) * 1000 + (ticks % hz) * 1000 / hz : 0;
}

/*
 * Exact aurora-platform#89 attestation quote inside GL2:
 *   1. Refuses all-zero 32-byte server challenge N or non-zero flags.
 *   2. Computes P = SHA-256(PCR[0..7, 9..12, 14]) (13 PCRs).
 *   3. Builds exact 145-byte TCG TPMS_ATTEST with qualifyingData = N and
 *      pcrSelect = 00000001000b03ff5e00.
 *   4. Signs SHA-256(TPMS_ATTEST) with non-exportable P-256 ak_priv into exact
 *      72-byte TCG TPMT_SIGNATURE.
 *   5. Computes d = SHA-256("Aurora/EL2/AK-Binding/v1\0" || N || H(AK_SPKI) || P).
 */
static GL2_CLANG_SINGLE int64_t
ftpm_op_attest_quote(struct gl2_ftpm_state *st,
		     struct gl2_ftpm_mailbox *mb, uint64_t flags)
{
	static const uint8_t pcr_select_89[10] = {
		0x00, 0x00, 0x00, 0x01, 0x00, 0x0b, 0x03, 0xff, 0x5e, 0x00,
	};
	static const char attest_domain_v1[] = "Aurora/EL2/AK-Binding/v1";
	struct {
		uint8_t nonce[32];
		uint8_t tpms_hash[32];
		uint8_t pcr_digest[32];
	} q;
	struct ftpm_sha256_ctx ctx;
	/* The v1 stacks are 4 KiB. Use the locked private response buffer. */
	struct gl2_ftpm_attest_reply *rep = &st->attest;

	if (flags != 0ULL)
		return -22; /* -EINVAL */

	/* Anti-TOCTOU copy of 32-byte server challenge N into GL2 stack */
	ftpm_memcpy(q.nonce, mb->cmd_buf, sizeof(q.nonce));
	if (ftpm_is_all_zero(q.nonce, sizeof(q.nonce)))
		return -22; /* -EINVAL */

	ftpm_memset(rep, 0, sizeof(*rep));
	rep->magic = GL2_FTPM_ATTEST_MAGIC;
	rep->version = GL2_FTPM_ATTEST_VERSION;
	ftpm_memcpy(rep->ak_spki, st->ak_spki, GL2_FTPM_AK_SPKI_LEN);

	/* Compute composite P = SHA-256(PCR[0] || ... || PCR[14]) over exact 13 #89 PCRs */
	ftpm_hash_pcrs_raw(st, 0x5EFFU, q.pcr_digest);

	/* Compute d = SHA-256("Aurora/EL2/AK-Binding/v1\0" || N || H(AK_SPKI) || P) */
	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, attest_domain_v1, sizeof(attest_domain_v1));
	ftpm_sha256_update(&ctx, q.nonce, sizeof(q.nonce));
	ftpm_sha256_update(&ctx, st->ak_hash, 32);
	ftpm_sha256_update(&ctx, q.pcr_digest, 32);
	ftpm_sha256_final(&ctx, rep->binding_digest);

	/* Build exact 145-byte TCG TPMS_ATTEST */
	uint8_t *t = rep->tpms;
	uint32_t pos = ftpm_put_attest_hdr(st, t, TPM2_ST_ATTEST_QUOTE,
					   st->ak_name, q.nonce, 32);

	/* attested.quote: TPMS_QUOTE_INFO */
	ftpm_memcpy(t + pos, pcr_select_89, sizeof(pcr_select_89));
	pos += (uint32_t)sizeof(pcr_select_89);
	ftpm_put_2b(t + pos, q.pcr_digest, 32);

	/* Sign SHA-256(TPMS_ATTEST) with ak_priv -> exact 72-byte TPMT_SIGNATURE */
	ftpm_sha256_once(rep->tpms, sizeof(rep->tpms), q.tpms_hash);
	int64_t rc = ftpm_sign_ecdsa_out(st, st->ak_priv, q.tpms_hash, rep->sig) ?
		     -5 : (int64_t)sizeof(*rep);
	if (rc > 0) {
		ftpm_memcpy(st->attest_binding_digest, rep->binding_digest,
			    GL2_FTPM_SHA256_SIZE);
		st->attest_digest_valid = 1U;
		ftpm_memcpy(mb->resp_buf, rep, sizeof(*rep));
		mb->resp_len = (uint32_t)sizeof(*rep);
	}
	ftpm_zero(&q, sizeof(q));
	return rc;
}

static void ftpm_derive_seal_keys(struct gl2_ftpm_state *st, uint32_t mask,
				  const uint8_t salt[16],
				  uint8_t enc_key[32], uint8_t mac_key[32])
{
	static const char d_enc[] = "Aurora/GL2-fTPM/SealEnc/v1";
	uint8_t pcr_hash[32];
	uint8_t in[sizeof(d_enc) + 4 + 16 + 32];

	ftpm_hash_selected_pcrs(st, mask, pcr_hash);

	ftpm_memcpy(in, d_enc, sizeof(d_enc));
	ftpm_put_be32(in + sizeof(d_enc), mask);
	ftpm_memcpy(in + sizeof(d_enc) + 4, salt, 16);
	ftpm_memcpy(in + sizeof(d_enc) + 20, pcr_hash, 32);
	ftpm_hmac_sha256(st->sk, in, sizeof(in), enc_key);

	in[20] = 'M';
	in[21] = 'a';
	in[22] = 'c';
	ftpm_hmac_sha256(st->sk, in, sizeof(in), mac_key);

	ftpm_zero(pcr_hash, sizeof(pcr_hash));
	ftpm_zero(in, sizeof(in));
}

static void ftpm_xor_stream(const uint8_t enc_key[32], const uint8_t *in,
			    uint8_t *out, uint32_t len)
{
	uint8_t ctr_buf[4];
	uint8_t ks[32];
	uint32_t blk = 0;
	uint32_t off = 0;

	while (off < len) {
		uint32_t take = (len - off) < 32 ? (len - off) : 32;

		ftpm_put_be32(ctr_buf, blk++);
		ftpm_hmac_sha256(enc_key, ctr_buf, 4, ks);
		for (uint32_t i = 0; i < take; i++)
			out[off + i] = in[off + i] ^ ks[i];
		off += take;
	}
	ftpm_zero(ks, sizeof(ks));
}

static GL2_CLANG_SINGLE int64_t ftpm_op_seal(struct gl2_ftpm_state *st,
						      struct gl2_ftpm_mailbox *mb,
						      uint32_t pcr_mask, uint64_t pt_len)
{
	struct gl2_ftpm_sealed_hdr *hdr = (struct gl2_ftpm_sealed_hdr *)st->scratch_resp;
	uint8_t keys[2][32];
	uint32_t mask = pcr_mask & ((1U << GL2_FTPM_PCR_COUNT) - 1U);

	if (pt_len == 0 || pt_len > GL2_FTPM_MAX_SEAL_LEN)
		return -22; /* -EINVAL */

	/* Anti-TOCTOU copy into GL2-private scratch_cmd */
	ftpm_memcpy(st->scratch_cmd, mb->cmd_buf, pt_len);

	ftpm_memset(hdr, 0, sizeof(*hdr));
	hdr->magic = GL2_FTPM_BLOB_MAGIC;
	hdr->version = GL2_FTPM_ABI_VERSION;
	hdr->pcr_mask = mask;
	hdr->data_len = pt_len;
	ftpm_drbg_bytes(st, hdr->salt, sizeof(hdr->salt));

	ftpm_derive_seal_keys(st, mask, hdr->salt, keys[0], keys[1]);
	ftpm_xor_stream(keys[0], st->scratch_cmd,
			st->scratch_resp + sizeof(*hdr), pt_len);

	/* Authenticate header fields (without mac) + ciphertext */
	uint32_t total = (uint32_t)sizeof(*hdr) + (uint32_t)pt_len;

	ftpm_hmac_sha256(keys[1], st->scratch_resp, total, hdr->mac);
	ftpm_memcpy(mb->resp_buf, st->scratch_resp, total);
	mb->resp_len = total;

	ftpm_zero(keys, sizeof(keys));
	return (int64_t)total;
}

static GL2_CLANG_SINGLE int64_t ftpm_op_unseal(struct gl2_ftpm_state *st,
							struct gl2_ftpm_mailbox *mb,
							uint64_t blob_len)
{
	struct gl2_ftpm_sealed_hdr *hdr = (struct gl2_ftpm_sealed_hdr *)st->scratch_cmd;
	uint8_t keys[4][32];

	if (blob_len <= sizeof(*hdr) ||
	    blob_len > sizeof(*hdr) + GL2_FTPM_MAX_SEAL_LEN)
		return -22; /* -EINVAL */

	ftpm_memcpy(st->scratch_cmd, mb->cmd_buf, blob_len);
	uint64_t data_len = hdr->data_len;

	if (hdr->magic != GL2_FTPM_BLOB_MAGIC ||
	    hdr->version != GL2_FTPM_ABI_VERSION ||
	    data_len == 0 ||
	    data_len > GL2_FTPM_MAX_SEAL_LEN ||
	    sizeof(*hdr) + data_len != blob_len)
		return -22;

	ftpm_memcpy(keys[3], hdr->mac, 32);
	ftpm_memset(hdr->mac, 0, 32);

	ftpm_derive_seal_keys(st, hdr->pcr_mask, hdr->salt, keys[0], keys[1]);
	ftpm_hmac_sha256(keys[1], st->scratch_cmd, blob_len, keys[2]);

	int64_t rc = -13; /* -EACCES: PCR policy mismatch or tampered blob */
	if (ftpm_ct_eq(keys[3], keys[2], 32)) {
		ftpm_xor_stream(keys[0], st->scratch_cmd + sizeof(*hdr),
				st->scratch_resp, (uint32_t)data_len);
		ftpm_memcpy(mb->resp_buf, st->scratch_resp, data_len);
		mb->resp_len = (uint32_t)data_len;
		rc = (int64_t)data_len;
	}
	ftpm_zero(keys, sizeof(keys));
	return rc;
}

static inline int64_t ftpm_op_info(const struct gl2_ftpm_ro_view *ro)
{
	return ((int64_t)ro->version << 48) |
	       ((int64_t)(ro->cmd_count & 0xFFFFFFULL) << 24) |
	       ((int64_t)(ro->pcr_gen & 0xFFFFULL) << 8) |
	       (int64_t)(ro->event_count & 0xFFULL);
}

static int64_t ftpm_op_submit_tpm2(struct gl2_ftpm_state *st,
				   struct gl2_ftpm_ro_view *ro,
				   struct gl2_ftpm_mailbox *mb,
				   uint32_t token, uint64_t arg0,
				   void *pt_opaque)
{
	uint32_t cmd_len = (uint32_t)arg0;
	int64_t ret;

	(void)pt_opaque;
	if (arg0 < 10 || arg0 > GL2_FTPM_MAX_TPM_BUF)
		return -22; /* -EINVAL */
	ftpm_spin_lock(&st->lock, token);
	ftpm_memcpy(st->scratch_cmd, mb->cmd_buf, cmd_len);
	int rlen = ftpm_process_tpm2(st, ro, st->scratch_cmd, cmd_len,
				     st->scratch_resp);
	if (rlen > 0 && rlen <= (int)GL2_FTPM_MAX_TPM_BUF) {
#ifdef GL2_PTMON_BLOB
		if (pt_opaque && ftpm_get_be32(st->scratch_cmd + 6) == TPM2_CC_EVICT_CONTROL &&
		    ftpm_get_be32(st->scratch_resp + 6) == TPM2_RC_SUCCESS)
			gl2_pt_hib_abort((struct gl2_pt_state *)pt_opaque);
#endif
		ftpm_memcpy(mb->resp_buf, st->scratch_resp, (size_t)rlen);
		mb->resp_len = (uint32_t)rlen;
		mb->req_seq++;
		mb->last_rc = 0;
		ret = rlen;
	} else {
		mb->last_rc = -5; /* -EIO */
		ret = -5;
	}
	ftpm_zero(st->scratch_cmd, cmd_len);
	/* Also discard partial results on error. Never use an unchecked length. */
	ftpm_zero(st->scratch_resp, sizeof(st->scratch_resp));
	ftpm_spin_unlock(&st->lock);
	return ret;
}

static inline __attribute__((unused)) bool ftpm_uuid_nonzero(const uint8_t u[16])
{
	return !ftpm_is_all_zero(u, 16);
}

static GL2_CLANG_SINGLE int64_t
ftpm_op_export_nv(struct gl2_ftpm_state *st, struct gl2_ftpm_mailbox *mb,
		  bool full_mode, uint64_t sep_xart_rev_floor,
		  uint64_t reserved_nz, uint32_t cpu_id,
		  uint64_t *pt_nv_seq, uint64_t *pt_sep_rev, void *pt_opaque)
{
	(void)cpu_id;
	(void)pt_opaque;
	if (reserved_nz != 0ULL)
		return -22; /* GL2_PT_ERR_INVAL */
#if !defined(GL2_PTMON_BLOB) && !defined(GL2_FTPM_HOST_TEST)
	(void)st;
	(void)mb;
	(void)full_mode;
	(void)sep_xart_rev_floor;
	(void)pt_nv_seq;
	(void)pt_sep_rev;
	return -95; /* GL2_PT_ERR_OPNOTSUPP */
#else
	uint8_t enc_in[30];
	uint8_t keys[2][32];
	const uint32_t req_flags = GL2_FTPM_HW_FLAG_UID1_LOCKED |
				   GL2_FTPM_HW_FLAG_XART_READY;

	if (!full_mode || (st->hw_root_flags & req_flags) != req_flags ||
	    !ftpm_uuid_nonzero(st->os_uuid))
		return -95; /* GL2_PT_ERR_OPNOTSUPP */
#ifdef GL2_PTMON_BLOB
	if (!pt_opaque ||
	    !(((struct gl2_pt_state *)pt_opaque)->dma.sep_flags &
	      GL2_SEP_F_MBOX_PRESENT))
		return -95; /* GL2_PT_ERR_OPNOTSUPP */
#endif
	if (sep_xart_rev_floor == 0ULL ||
	    sep_xart_rev_floor <= st->sep_rev_floor ||
	    sep_xart_rev_floor == UINT64_MAX ||
	    st->nv_seq == UINT64_MAX)
		return -13; /* GL2_PT_ERR_ACCES */
#ifdef GL2_PTMON_BLOB
	{
		int vrc = gl2_pt_dma_sep_xart_verify_floor(
			(struct gl2_pt_state *)pt_opaque, cpu_id,
			sep_xart_rev_floor);

		if (vrc != 0)
			return vrc;
	}
#endif

	struct gl2_ftpm_nv_blob *blob = (struct gl2_ftpm_nv_blob *)st->scratch_resp;
	uint32_t bmap = 0U;

	for (uint32_t i = 0; i < GL2_FTPM_MAX_PERSIST; i++) {
		if (st->persist[i].used)
			bmap |= (1U << i);
	}

	st->sep_rev_floor = sep_xart_rev_floor;
	st->nv_seq++;
	if (pt_nv_seq)
		__atomic_store_n(pt_nv_seq, st->nv_seq, __ATOMIC_RELEASE);
	if (pt_sep_rev)
		__atomic_store_n(pt_sep_rev, st->sep_rev_floor, __ATOMIC_RELEASE);

	ftpm_memset(blob, 0, sizeof(*blob));
	blob->magic = GL2_FTPM_NV_MAGIC;
	blob->version = GL2_FTPM_NV_VERSION;
	blob->flags = GL2_FTPM_NV_FLAG_FULL_UID1;
	blob->persist_bitmap = bmap;
	blob->nv_seq = st->nv_seq;
	blob->sep_xart_rev_floor = st->sep_rev_floor;
	ftpm_memcpy(blob->os_uuid, st->os_uuid, sizeof(blob->os_uuid));
	ftpm_drbg_bytes(st, blob->iv, sizeof(blob->iv));

	ftpm_memcpy(enc_in, "NV-ENC-FULL-v1", 14);
	ftpm_memcpy(enc_in + 14, blob->iv, 16);
	ftpm_hmac_sha256(st->hw_root_key, enc_in, sizeof(enc_in), keys[0]);
	ftpm_xor_stream(keys[0], (const uint8_t *)st->persist,
			blob->ciphertext, sizeof(blob->ciphertext));

	enc_in[3] = 'M';
	enc_in[4] = 'A';
	enc_in[5] = 'C';
	ftpm_hmac_sha256(st->hw_root_key, enc_in, 14, keys[1]);
	ftpm_hmac_sha256(keys[1], blob, offsetof(struct gl2_ftpm_nv_blob, tag),
			 blob->tag);

	ftpm_memcpy(mb->resp_buf, blob, GL2_FTPM_NV_BLOB_SIZE);
	mb->resp_len = GL2_FTPM_NV_BLOB_SIZE;

	ftpm_zero(keys, sizeof(keys));
	ftpm_zero(enc_in, sizeof(enc_in));
	return 0;
#endif
}

static GL2_CLANG_SINGLE int64_t
ftpm_dispatch_non_tpm2(struct gl2_ftpm_state *st, struct gl2_ftpm_mailbox *mb,
		       uint32_t token, uint64_t op, uint64_t arg0, uint64_t arg1,
		       uint64_t extra_nz, uint32_t cpu_id,
		       bool full_mode, uint64_t *pt_nv_seq, uint64_t *pt_sep_rev,
		       void *pt_opaque)
{
	int64_t ret;

	(void)pt_opaque;
	ftpm_spin_lock(&st->lock, token);
	if (op == GL2_FTPM_OP_ATTEST_QUOTE) {
		ret = ftpm_op_attest_quote(st, mb, arg0);
	} else if (op == GL2_FTPM_OP_SEAL) {
		ret = ftpm_op_seal(st, mb, (uint32_t)arg0, arg1);
	} else if (op == GL2_FTPM_OP_UNSEAL) {
		ret = ftpm_op_unseal(st, mb, arg0);
	} else {
#ifdef GL2_PTMON_BLOB
		if (pt_opaque)
			gl2_pt_hib_abort((struct gl2_pt_state *)pt_opaque);
#endif
		ret = ftpm_op_export_nv(st, mb, full_mode, arg0,
					arg1 | extra_nz, cpu_id,
					pt_nv_seq, pt_sep_rev, pt_opaque);
	}
	ftpm_zero(st->scratch_cmd, sizeof(st->scratch_cmd));
	ftpm_zero(st->scratch_resp, sizeof(st->scratch_resp));
	ftpm_spin_unlock(&st->lock);
	return ret;
}

static __attribute__((noinline)) int64_t
ftpm_dispatch_common(uintptr_t base, uint64_t op, uint64_t arg0, uint64_t arg1,
		     uint64_t extra_nz, uint32_t cpu_id,
		     bool full_mode, uint64_t *pt_nv_seq, uint64_t *pt_sep_rev,
		     void *pt_opaque)
{
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro = (struct gl2_ftpm_ro_view *)(base + GL2_FTPM_RO_OFF);
	struct gl2_ftpm_mailbox *mb = (struct gl2_ftpm_mailbox *)(base + GL2_FTPM_MBOX_OFF);
	uint32_t token = ftpm_cpu_token();

	if (st->magic != GL2_FTPM_STATE_MAGIC || ro->magic != GL2_FTPM_RO_MAGIC)
		return -5; /* -EIO */

	switch (op) {
	case GL2_FTPM_OP_PING:
		return (int64_t)GL2_FTPM_PING_MAGIC;
	case GL2_FTPM_OP_INFO:
		return ftpm_op_info(ro);
	case GL2_FTPM_OP_SUBMIT_TPM2:
		return ftpm_op_submit_tpm2(st, ro, mb, token, arg0, pt_opaque);
	case GL2_FTPM_OP_ATTEST_QUOTE:
	case GL2_FTPM_OP_SEAL:
	case GL2_FTPM_OP_UNSEAL:
	case GL2_FTPM_OP_EXPORT_NV:
		return ftpm_dispatch_non_tpm2(st, mb, token, op, arg0, arg1,
					      extra_nz, cpu_id,
					      full_mode, pt_nv_seq, pt_sep_rev,
					      pt_opaque);
	default:
		return -38; /* -ENOSYS */
	}
}

/*
 * Pre-OS direct-call dispatch (invoked only from gl2_ftpm_preos_entry at
 * GL2_FTPM_PREOS_OFF). Refuses unless SPRR_CONFIG_EL1 == 0 and permits only
 * PING, INFO, and SUBMIT_TPM2 (op <= GL2_FTPM_OP_INFO).
 */
int64_t gl2_ftpm_preos_dispatch(uintptr_t base, uint64_t op, uint64_t arg0);
int64_t gl2_ftpm_preos_dispatch(uintptr_t base, uint64_t op, uint64_t arg0)
{
	if (ftpm_sprr_config() != 0ULL || op > GL2_FTPM_OP_INFO)
		return -1; /* -EPERM */
	return ftpm_dispatch_common(base, op, arg0, 0ULL, 0ULL, 0U,
				    false, NULL, NULL, NULL);
}

/*
 * Stage-2-only write-once AK derivation helper invoked from
 * gl2_ftpm_ak_init_entry at GL2_FTPM_AKINIT_OFF so Stage 2 does not carry a
 * duplicate copy of NIST P-256 curve arithmetic.
 */
int64_t gl2_ftpm_ak_init_dispatch(uintptr_t base, const uint8_t *seed);
int64_t gl2_ftpm_ak_init_dispatch(uintptr_t base, const uint8_t *seed)
{
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro = (struct gl2_ftpm_ro_view *)(base + GL2_FTPM_RO_OFF);

	if (ftpm_sprr_config() != 0ULL || !seed)
		return -1;
	if (st->magic != GL2_FTPM_STATE_MAGIC || ro->magic != GL2_FTPM_RO_MAGIC)
		return -5;
	if (st->ak_spki[0] != 0U)
		return -1;
	return ftpm_init_ak(st, ro, seed);
}

#if defined(GL2_PTMON_BLOB) || defined(GL2_FTPM_HOST_TEST)
/*
 * Encrypt/decrypt persistent & volatile TPM SSO state (objects, persistent
 * handles, context_seq) into the HMAC-authenticated hibernation snapshot using
 * st->hib_key + a fresh 16-byte DRBG IV in GL2 private scratch. Volatile
 * sessions[] are scrubbed on restore because resuming boots have fresh PCRs.
 */
#define FTPM_HIB_RAW_OFF offsetof(struct gl2_ftpm_state, objects)
#define FTPM_HIB_BODY_LEN \
	(offsetof(struct gl2_ftpm_state, os_uuid) - FTPM_HIB_RAW_OFF)
#define FTPM_HIB_RAW_LEN \
	(offsetof(struct gl2_ftpm_state, hw_root_flags) - FTPM_HIB_RAW_OFF)
#define FTPM_HIB_EXT_LEN (16U + (uint32_t)FTPM_HIB_RAW_LEN)
_Static_assert(FTPM_HIB_RAW_LEN == FTPM_HIB_BODY_LEN + 16U,
	       "os_uuid must immediately follow encrypted fTPM body");
_Static_assert(FTPM_HIB_EXT_LEN <= GL2_FTPM_MAX_TPM_BUF,
	       "fTPM hibernation blob must fit private scratch buffer");

static __attribute__((noinline, unused)) bool
ftpm_hib_state_crypt_mode(struct gl2_ftpm_state *st, int mode)
{
	uint8_t label[40];
	uint8_t key[32];
	uint8_t *ext = st->scratch_resp;
	uint8_t *state = (uint8_t *)st + FTPM_HIB_RAW_OFF;
	bool ok = true;

	if (mode == 0)
		ftpm_drbg_bytes(st, ext, 16);
	ftpm_memcpy(label, "GL2HFTPM", 8);
	ftpm_memcpy(label + 8, ext, 16);
	ftpm_memcpy(label + 24, st->os_uuid, 16);
	ftpm_hmac_sha256(st->hib_key, label, sizeof(label), key);
	if (mode != 0) {
		ftpm_xor_stream(key, ext + 16, ext + 16, (uint32_t)FTPM_HIB_RAW_LEN);
		ok = ftpm_uuid_nonzero(st->os_uuid) &&
		     ftpm_ct_eq(ext + 16 + FTPM_HIB_BODY_LEN, st->os_uuid, 16) != 0;
#ifdef GL2_FTPM_HOST_TEST
		if (ok && mode == 2) {
			ftpm_memcpy(state, ext + 16, FTPM_HIB_BODY_LEN);
			ftpm_zero(st->sessions, sizeof(st->sessions));
		}
		if (!ok || mode == 2)
			ftpm_zero(ext, FTPM_HIB_EXT_LEN);
#else
		if (!ok)
			ftpm_zero(ext, FTPM_HIB_EXT_LEN);
#endif
	} else {
		ftpm_xor_stream(key, state, ext + 16, (uint32_t)FTPM_HIB_RAW_LEN);
	}
	ftpm_zero(label, sizeof(label));
	ftpm_zero(key, sizeof(key));
	return ok;
}

static inline bool ftpm_hib_state_crypt(struct gl2_ftpm_state *st, bool restore)
{
	return ftpm_hib_state_crypt_mode(st, restore ? 2 : 0);
}

#ifndef GL2_UNITY_HELPER
#define GL2_UNITY_HELPER
#endif
GL2_VCAVE(5) GL2_UNITY_HELPER bool gl2_ftpm_hib_ext_verify(void *ext_buf, uint32_t ext_len)
{
	if (!ext_buf || ext_len != FTPM_HIB_EXT_LEN)
		return false;
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(
		(uint8_t *)ext_buf - offsetof(struct gl2_ftpm_state, scratch_resp));
	return ftpm_hib_state_crypt_mode(st, 1);
}
#endif

#ifdef GL2_PTMON_BLOB
struct gl2_dispatch_ret {
	int64_t rc;
	uint64_t val;
};

static inline bool ftpm_sprr_el1_locked(void)
{
	/* EN (bit 0) | LOCK_CONFIG (bit 2) | LOCK_KERNEL_PERM (bit 5) */
	return (ftpm_sprr_config() & GL2_SPRR_CONFIG_EL1_LOCK_MASK) ==
	       GL2_SPRR_CONFIG_EL1_LOCK_MASK;
}

static inline bool ftpm_sprr_el0_locked(void)
{
	/* EN (bit 0) | LOCK_CONFIG (bit 2) | LOCK_USER_PERM (bit 4) | LOCK_KERNEL_PERM (bit 5) */
	return (ftpm_sprr_config() & GL2_SPRR_CONFIG_ALL_LOCK_MASK) ==
	       GL2_SPRR_CONFIG_ALL_LOCK_MASK;
}

static inline bool ftpm_vhe_enabled(void)
{
	/* HCR_EL2.E2H (bit 34): required for EL2&0 TLBI ALLE2IS and VHE sysregs */
	return (ftpm_hcr_el2() & (1ULL << 34)) != 0;
}

/*
 * Unconditional sticky GXF lock mask (0x29): EN (bit 0) | LOCK_EL2 (bit 3) |
 * LOCK_STICKY (bit 5). Once armed, traps both EL2 and subsequent GL2 writes to
 * GXF_ENTER_EL1, GXF_ABORT_EL1, and GXF_CONFIG_EL1 until core reset.
 */
#define GL2_PT_GXF_LOCK_MASK \
	(GL2_GXF_CONFIG_EN | GL2_GXF_CONFIG_LOCK_EL2 | GL2_GXF_CONFIG_LOCK_STICKY)

static bool ftpm_sticky_gxf_vectors_ok(uintptr_t base)
{
#ifdef GL2_FTPM_HOST_TEST
	(void)base;
	return true;
#else
	uint64_t cur_cfg, cur_enter, cur_abort;

	asm volatile("mrs %0, s3_6_c15_c1_2" : "=r"(cur_cfg));
	if (!(cur_cfg & GL2_GXF_CONFIG_LOCK_STICKY))
		return true;
	asm volatile("mrs %0, s3_6_c15_c8_1\n\tmrs %1, s3_6_c15_c8_2"
		     : "=r"(cur_enter), "=r"(cur_abort));
	return cur_enter == (uint64_t)(base + GL2_FTPM_ENTRY_OFF) &&
	       cur_abort == (uint64_t)(base + GL2_FTPM_ABORT_OFF);
#endif
}

static GL2_VCAVE(7) void ftpm_arm_gxf_hw(void *opaque)
{
#ifdef GL2_FTPM_HOST_TEST
	(void)opaque;
#else
	uintptr_t base = (uintptr_t)opaque;
	uint64_t vbar = (uint64_t)(base + GL2_FTPM_VECTORS_OFF);
	uint64_t abort_v = (uint64_t)(base + GL2_FTPM_ABORT_OFF);
	uint64_t enter_v = (uint64_t)(base + GL2_FTPM_ENTRY_OFF);
	uint64_t cur_cfg;

	asm volatile("msr s3_6_c15_c10_2, %0" :: "r"(vbar) : "memory");
	asm volatile("mrs %0, s3_6_c15_c1_2"  : "=r"(cur_cfg));
	if (!(cur_cfg & GL2_GXF_CONFIG_LOCK_STICKY)) {
		asm volatile("msr s3_6_c15_c8_2, %0"  :: "r"(abort_v) : "memory");
		asm volatile("msr s3_6_c15_c8_1, %0"  :: "r"(enter_v) : "memory");
		cur_cfg |= GL2_PT_GXF_LOCK_MASK;
		asm volatile("msr s3_6_c15_c1_2, %0\n\tisb" :: "r"(cur_cfg) : "memory");
	} else if (!ftpm_sticky_gxf_vectors_ok(base)) {
		for (;;)
			asm volatile("wfe" ::: "memory");
	}
#endif
}

#ifdef GL2_PTMON_UNITY
#define ftpm_scan_exec_page gl2_pt_scan_exec_page
#else
/* TU-local trampoline avoids emitting a cross-TU GOT entry under -fPIC */
static int ftpm_scan_exec_page(uint64_t pa, const void *page_va, void *opaque)
{
	return gl2_pt_scan_exec_page(pa, page_va, opaque);
}
#endif

static int64_t gl2_pt_dispatch_set_layout(struct gl2_ftpm_state *st,
					  struct gl2_pt_state *pt,
					  uint32_t token, uintptr_t code_base,
					  uint64_t layout_flags)
{
	if (!ftpm_sprr_el1_locked() || !ftpm_vhe_enabled())
		return GL2_PT_ERR_PERM;

	ftpm_spin_lock(&st->lock, token);
	int64_t rc = gl2_pt_set_layout_ex(pt, layout_flags, ftpm_sprr_perm_el1(),
					  (uint64_t)code_base);
	ftpm_spin_unlock(&st->lock);
	return rc;
}

static GL2_CLANG_SINGLE int64_t
gl2_pt_dispatch_adopt(struct gl2_ftpm_state *st,
		      struct gl2_pt_state *pt,
		      struct gl2_pt_diag_view *diag,
		      uint32_t token, uint32_t cpu_id,
		      uintptr_t code_base,
		      uint64_t root_pa, uint64_t flags,
		      uint64_t extra_nz)
{
	int64_t rc = extra_nz ? GL2_PT_ERR_INVAL :
		     (pt->mode == GL2_PT_MODE_REGS) ? GL2_PT_ERR_OPNOTSUPP :
		     (!ftpm_sprr_el1_locked() || !ftpm_vhe_enabled()) ?
		     GL2_PT_ERR_PERM : 0;

	if (rc < 0) {
		gl2_pt_record_adopt_precond_fail(pt, rc, root_pa);
		gl2_pt_diag_sync_adopt(pt, diag);
	} else {
		ftpm_spin_lock(&st->lock, token);
		rc = gl2_pt_activate_and_adopt(pt, cpu_id, root_pa, flags,
					       (uint64_t)code_base);
		if (rc < 0)
			gl2_pt_diag_sync_adopt(pt, diag);
		else {
			gl2_ftpm_sync_dma_inv_all(pt, code_base);
			gl2_ftpm_sync_dma_leaf(pt, code_base);
		}
		ftpm_spin_unlock(&st->lock);
	}
	gl2_pt_diag_record(diag, cpu_id, GL2_PT_OP_ADOPT, root_pa, flags, rc);
	return rc;
}

static GL2_CLANG_SINGLE int64_t
gl2_pt_dispatch_arm_cpu(struct gl2_pt_state *pt, uint32_t cpu_id,
			uint64_t arg0, uintptr_t base, uint64_t *caller_ctx)
{
	if (!ftpm_sticky_gxf_vectors_ok(base))
		return GL2_PT_ERR_PERM;
	bool mon_sw = (caller_ctx[3] & 1ULL) != 0;
	struct gl2_pt_arm_regs cur_regs = {
		.tcr_el1 = mon_sw ? caller_ctx[1] : ftpm_tcr_el1(),
		.sctlr_el1 = ftpm_sctlr_el1(),
		.mair_el1 = ftpm_mair_el1(),
		.hcr_el2 = ftpm_hcr_el2(),
		.hcrx_el2 = ftpm_hcrx_el2(),
		.hacr_el2 = ftpm_hacr_el2(),
		.vbar_el1 = ftpm_vbar_el1(),
		.ttbr0_el1 = mon_sw ? caller_ctx[0] : ftpm_ttbr0_el1(),
		.ttbr1_el1 = mon_sw ? caller_ctx[2] : ftpm_ttbr1_el1(),
		.sprr_perm_el1 = ftpm_sprr_perm_el1(),
		.sprr_perm_el0 = ftpm_sprr_perm_el0(),
		.sprr_umask0 = ftpm_sprr_umask0(),
		.sprr_el1_locked = ftpm_sprr_el1_locked() ? 1U : 0U,
		.sprr_el0_locked = ftpm_sprr_el0_locked() ? 1U : 0U,
	};

	return gl2_pt_arm_cpu(pt, cpu_id, arg0, &cur_regs,
			      ftpm_arm_gxf_hw, (void *)base);
}

static __attribute__((noinline)) int64_t
gl2_pt_dispatch_aux(struct gl2_ftpm_state *st, struct gl2_pt_state *pt,
		    uint32_t cpu_id, uint64_t op,
		    uint64_t arg0, uint64_t arg1, uint64_t arg2,
		    uint64_t arg3, uint64_t arg4, uintptr_t base,
		    uint64_t *caller_ctx, uint64_t *val_out)
{
	if (op == GL2_PT_OP_HIBERNATE_BEGIN) {
		int64_t rc;

		rc = gl2_pt_hib_begin(pt, cpu_id, arg0, arg1,
				      st->scratch_resp, FTPM_HIB_EXT_LEN,
				      val_out);
		ftpm_zero(st->scratch_resp, FTPM_HIB_EXT_LEN);
		return rc;
	}
	if (op == GL2_PT_OP_WRITE_BATCH)
		return gl2_pt_write_batch(pt, cpu_id, arg0, arg1, arg2, val_out);
	if (op == GL2_PT_OP_ARM_CPU)
		return gl2_pt_dispatch_arm_cpu(pt, cpu_id, arg0, base, caller_ctx);
	if (op == GL2_PT_OP_NVMMU_SET_TCB)
		return gl2_pt_dma_nvmmu_set_tcb(pt, cpu_id, arg0, arg1, arg2, arg3);
	if (!__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (arg4 != 0)
		return GL2_PT_ERR_INVAL;
	return gl2_pt_patch_exec(pt, cpu_id, arg0, arg1, arg2, arg3, val_out);
}

static __attribute__((noinline)) struct gl2_dispatch_ret
gl2_pt_dispatch_service(uintptr_t base,
						       struct gl2_ftpm_state *st,
						       struct gl2_pt_state *pt,
						       struct gl2_pt_diag_view *diag,
						       uint32_t cpu_id,
						       uint64_t op,
						       uint64_t arg0, uint64_t arg1,
						       uint64_t arg2, uint64_t arg3,
						       uint64_t arg4,
						       uint64_t *caller_ctx)
{
	enum {
		OP_F_FULL   = 1U << 3,
		OP_F_VHE    = 1U << 4,
		OP_F_ACTIVE = 1U << 5,
		OP_F_VALID  = 1U << 6,
		OP_F_MUT    = 1U << 7,
		OP_FULL_ACT = OP_F_VALID | OP_F_FULL | OP_F_VHE | OP_F_ACTIVE,
		OP_FULL_MUT = OP_FULL_ACT | OP_F_MUT,
		OP_VHE_ACT  = OP_F_VALID | OP_F_VHE | OP_F_ACTIVE,
	};
	static const uint8_t op_meta[0x59] = {
		[0x00] = OP_F_VALID | 5U,	/* VERSION */
		[0x01] = OP_F_VALID | 5U,	/* GET_CAPS */
		[0x02] = OP_F_VALID | 1U,	/* SET_LAYOUT */
		[0x03] = OP_F_VALID | 5U,	/* ADOPT (records diag on INVAL) */
		[0x04] = OP_FULL_MUT | 5U,	/* RETYPE */
		[0x05] = OP_FULL_MUT | 5U,	/* WRITE_ENTRY */
		[0x06] = OP_FULL_MUT | 5U,	/* WRITE_BATCH */
		[0x07] = OP_FULL_MUT | 5U,	/* XCHG_ENTRY */
		[0x08] = OP_FULL_MUT | 5U,	/* CMPXCHG_ENTRY */
		[0x09] = OP_VHE_ACT | 4U,	/* SWITCH_USER_ROOT */
		[0x0A] = OP_FULL_MUT | 5U,	/* APPROVE_EXEC */
		[0x0B] = OP_F_VALID | 0U,	/* PARK */
		[0x0C] = OP_VHE_ACT | 1U,	/* ARM_CPU */
		[0x0D] = OP_VHE_ACT | 1U,	/* SET_TCR */
		[0x0E] = OP_VHE_ACT | 1U,	/* SET_SCTLR */
		[0x0F] = OP_VHE_ACT | 1U,	/* SET_MAIR */
		[0x10] = OP_VHE_ACT | 1U,	/* SET_HCR */
		[0x11] = OP_VHE_ACT | 3U,	/* SET_STAGE2 */
		[0x12] = OP_VHE_ACT | 5U,	/* ENTER_GUEST_CTX */
		[0x13] = OP_VHE_ACT | 1U,	/* LEAVE_GUEST_CTX */
		[0x14] = OP_VHE_ACT | 5U,	/* STAGE2_TLBI */
		[0x15] = OP_VHE_ACT | 3U,	/* SET_CPU_START */
		[0x16] = OP_VHE_ACT | 1U,	/* PREPARE_SLEEP */
		[0x19] = OP_VHE_ACT | 1U,	/* SET_USER_PERM */
		[0x1A] = OP_FULL_MUT | 5U,	/* WRITE_RANGE */
		[0x1B] = OP_VHE_ACT | 2U,	/* AT_EXEC */
		[0x1C] = OP_F_VALID | 3U,	/* GET_STATS */
		[0x1D] = OP_F_VALID | 3U,	/* GET_LAST_ERR */
		[0x1E] = OP_F_VALID | OP_F_VHE | 2U,	/* SET_PANIC_ENTRY */
		[0x1F] = OP_F_VALID | OP_F_FULL | OP_F_VHE | 5U, /* PATCH_EXEC */
		[0x20] = OP_FULL_MUT | 3U,	/* DART_REGISTER_MMIO */
		[0x21] = OP_FULL_MUT | 3U,	/* DART_WRITE_MMIO32 */
		[0x22] = OP_FULL_MUT | 4U,	/* DART_WRITE_ENTRY */
		[0x23] = OP_FULL_MUT | 5U,	/* DART_CMPXCHG_ENTRY */
		[0x24] = OP_FULL_MUT | 5U,	/* DART_WRITE_RANGE */
		[0x30] = OP_FULL_MUT | 4U,	/* GPU_UAT_REGISTER */
		[0x31] = OP_FULL_MUT | 5U,	/* GPU_UAT_SET_TTB */
		[0x32] = OP_FULL_MUT | 4U,	/* GPU_UAT_WRITE_ENTRY */
		[0x33] = OP_FULL_MUT | 4U,	/* GPU_UAT_WRITE_RANGE */
		[0x34] = OP_FULL_MUT | 3U,	/* GPU_UAT_TLBI */
		[0x40] = OP_FULL_MUT | 3U,	/* SART_REGISTER_MMIO */
		[0x41] = OP_FULL_MUT | 3U,	/* SART_WRITE_MMIO32 */
		[0x42] = OP_FULL_ACT | 3U,	/* DMA_CHECK_PA */
		[0x43] = OP_FULL_MUT | 4U,	/* NVMMU_REGISTER_MMIO */
		[0x44] = OP_FULL_MUT | 4U,	/* NVMMU_CONFIG_QUEUE */
		[0x45] = OP_FULL_MUT | 4U,	/* NVMMU_SET_TCB */
		[0x46] = OP_FULL_MUT | 2U,	/* NVMMU_INVAL_TCB */
		[0x47] = OP_FULL_MUT | 2U,	/* NVMMU_RESET_CTRL */
		[0x50] = OP_F_VALID | OP_F_VHE | 3U,	/* SET_GUEST_VBAR */
		[0x51] = OP_F_VALID | 3U,	/* PRE_ADOPT_WRITE */
		[0x52] = OP_FULL_ACT | 2U,	/* HIBERNATE_BEGIN */
		[0x53] = OP_FULL_ACT | 2U,	/* HIBERNATE_HASH */
		[0x54] = OP_FULL_ACT | 2U,	/* HIBERNATE_FINALIZE */
		[0x55] = OP_FULL_ACT | 2U,	/* HIBERNATE_RESTORE */
		[0x56] = OP_FULL_ACT | 1U,	/* HIBERNATE_PARK */
		[0x57] = OP_FULL_MUT | 3U,	/* SEP_MBOX_SEND */
		[0x58] = OP_FULL_MUT | 2U,	/* SEP_MBOX_RECV */
	};
	struct gl2_dispatch_ret res = { GL2_PT_ERR_NOSYS, 0ULL };
	uint64_t idx = op - GL2_PT_OP_BASE;
	uint8_t meta = (idx < sizeof(op_meta)) ? op_meta[idx] : 0U;

	if (!(meta & OP_F_VALID))
		goto out_record;
	if ((meta & OP_F_FULL) && pt->mode == GL2_PT_MODE_REGS) {
		res.rc = GL2_PT_ERR_OPNOTSUPP;
		goto out_record;
	}
	if ((meta & OP_F_VHE) && !ftpm_vhe_enabled()) {
		res.rc = GL2_PT_ERR_PERM;
		goto out_record;
	}
	if ((meta & OP_F_ACTIVE) && !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE)) {
		res.rc = GL2_PT_ERR_NOSYS;
		goto out_record;
	}
	if ((meta & (OP_F_VHE | OP_F_ACTIVE)) == (OP_F_VHE | OP_F_ACTIVE) &&
	    cpu_id >= GL2_PT_MAX_CPUS) {
		res.rc = GL2_PT_ERR_INVAL;
		goto out_record;
	}
	if (meta & OP_F_MUT) {
		if (gl2_pt_cpu_is_parked_sleep(&pt->cpus[cpu_id])) {
			res.rc = GL2_PT_ERR_PERM;
			goto out_record;
		}
		if (op != GL2_PT_OP_WRITE_ENTRY && op != GL2_PT_OP_XCHG_ENTRY &&
		    __atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
			gl2_pt_hib_on_mutation(pt);
	}
	{
		uint64_t nz[6];

		nz[5] = 0ULL;
		nz[4] = arg4;
		nz[3] = arg3 | nz[4];
		nz[2] = arg2 | nz[3];
		nz[1] = arg1 | nz[2];
		nz[0] = arg0 | nz[1];
		if (nz[meta & 7U]) {
			res.rc = GL2_PT_ERR_INVAL;
			goto out_record;
		}
	}

	switch (op) {
	case GL2_PT_OP_VERSION: {
		bool hib_ok = (st->hw_root_flags & GL2_FTPM_HW_FLAG_UID1_LOCKED) != 0U &&
			      ftpm_uuid_nonzero(st->os_uuid);
		bool nv_ok = hib_ok &&
			     (st->hw_root_flags & GL2_FTPM_HW_FLAG_XART_READY) != 0U &&
			     (pt->dma.sep_flags & GL2_SEP_F_MBOX_PRESENT) != 0U;
		uint64_t hw_feat = GL2_PT_FEAT_EXEC_APPROVE |
				   (ftpm_sprr_el1_locked() ? GL2_PT_FEAT_LOCKED_EL1 : 0ULL) |
				   (ftpm_sprr_el0_locked() ? GL2_PT_FEAT_LOCKED_EL0 : 0ULL) |
				   (hib_ok ? GL2_PT_FEAT_HIBERNATE : 0ULL) |
				   (nv_ok ? GL2_PT_FEAT_FTPM_NV : 0ULL);

		res.rc = gl2_pt_version(pt, hw_feat, &res.val);
		break;
	}

	case GL2_PT_OP_GET_CAPS:
		if (arg0 == GL2_PT_CAP_HW_ROOT_FLAGS) {
			res.rc = GL2_PT_OK;
			res.val = (uint64_t)st->hw_root_flags;
		} else if (arg0 == GL2_PT_CAP_FTPM_NV_SEQ) {
			res.rc = GL2_PT_OK;
			res.val = __atomic_load_n(&st->nv_seq, __ATOMIC_ACQUIRE);
		} else if (arg0 == GL2_PT_CAP_SEP_REV_FLOOR) {
			res.rc = GL2_PT_OK;
			res.val = __atomic_load_n(&st->sep_rev_floor, __ATOMIC_ACQUIRE);
		} else {
			res.rc = gl2_pt_get_caps(pt, arg0, &res.val);
		}
		break;

	case GL2_PT_OP_GET_STATS:
		res.rc = gl2_pt_get_stats(pt, diag, cpu_id, arg0, arg1, arg2, &res.val);
		break;

	case GL2_PT_OP_GET_LAST_ERR:
		res.rc = gl2_pt_get_last_err(pt, diag, cpu_id, arg0, arg1, arg2, &res.val);
		break;

	case GL2_PT_OP_SET_PANIC_ENTRY:
		res.rc = gl2_pt_set_panic_entry(pt, cpu_id, arg0, arg1);
		break;

	case GL2_PT_OP_SET_GUEST_VBAR:
		res.rc = gl2_pt_set_guest_vbar(pt, cpu_id, arg0, arg1, arg2);
		break;

	case GL2_PT_OP_PRE_ADOPT_WRITE:
		res.rc = gl2_pt_pre_adopt_write(pt, cpu_id, arg0, arg1, arg2);
		break;

	case GL2_PT_OP_SET_LAYOUT:
		res.rc = gl2_pt_dispatch_set_layout(st, pt, ftpm_cpu_token(), base, arg0);
		break;

	case GL2_PT_OP_PARK:
		res.rc = gl2_pt_park(pt, cpu_id);
		break;

	case GL2_PT_OP_RETYPE:
		res.rc = gl2_pt_retype(pt, cpu_id, arg0, arg1, arg2, arg3);
		if (res.rc == GL2_PT_ERR_BUSY)
			res.val = gl2_pt_dma_busy_cause(pt, arg0 & ~GL2_PT_PAGE_MASK);
		break;

	case GL2_PT_OP_WRITE_ENTRY:
	case GL2_PT_OP_XCHG_ENTRY:
	case GL2_PT_OP_CMPXCHG_ENTRY: {
#ifdef GL2_PTMON_UNITY
		bool is_cas = (op == GL2_PT_OP_CMPXCHG_ENTRY);

		res.rc = gl2_pt_xchg_common(
			pt, cpu_id, arg0, arg1,
			is_cas ? arg2 : 0ULL,
			is_cas ? arg3 : arg2,
			is_cas ? arg4 : arg3,
			is_cas,
			(op == GL2_PT_OP_WRITE_ENTRY) ? NULL : &res.val);
#else
		if (op == GL2_PT_OP_WRITE_ENTRY)
			res.rc = gl2_pt_write_entry(pt, cpu_id, arg0, arg1, arg2, arg3);
		else if (op == GL2_PT_OP_XCHG_ENTRY)
			res.rc = gl2_pt_xchg_entry(pt, cpu_id, arg0, arg1, arg2, arg3, &res.val);
		else
			res.rc = gl2_pt_cmpxchg_entry(pt, cpu_id, arg0, arg1, arg2, arg3, arg4, &res.val);
#endif
		break;
	}

	case GL2_PT_OP_WRITE_BATCH:
	case GL2_PT_OP_ARM_CPU:
	case GL2_PT_OP_PATCH_EXEC:
	case GL2_PT_OP_NVMMU_SET_TCB:
		res.rc = gl2_pt_dispatch_aux(st, pt, cpu_id, op, arg0, arg1,
					     arg2, arg3, arg4, base, caller_ctx,
					     &res.val);
		break;

	case GL2_PT_OP_APPROVE_EXEC:
		res.rc = gl2_pt_approve_exec(pt, cpu_id, arg0, arg1, arg2,
					     ftpm_scan_exec_page, NULL, &res.val);
		break;

	case GL2_PT_OP_WRITE_RANGE:
		res.rc = gl2_pt_write_range(pt, cpu_id, arg0, arg1, arg2, arg3, arg4, &res.val);
		break;

	case GL2_PT_OP_HIBERNATE_BEGIN:
	case GL2_PT_OP_HIBERNATE_HASH:
	case GL2_PT_OP_HIBERNATE_FINALIZE:
	case GL2_PT_OP_HIBERNATE_RESTORE:
	case GL2_PT_OP_HIBERNATE_PARK:
		if (!(st->hw_root_flags & GL2_FTPM_HW_FLAG_UID1_LOCKED) ||
		    !ftpm_uuid_nonzero(st->os_uuid) ||
		    !__atomic_load_n(&pt->hib.mon_hib_ttbr1_ready, __ATOMIC_ACQUIRE)) {
			res.rc = GL2_PT_ERR_OPNOTSUPP;
			break;
		}
		if (op == GL2_PT_OP_HIBERNATE_PARK) {
			uint64_t ctx_arg = 0ULL;

			res.rc = gl2_pt_hib_park(pt, cpu_id, arg0, caller_ctx, &ctx_arg);
			gl2_pt_diag_record(diag, cpu_id, op, arg0, arg1, res.rc);
			if (res.rc == GL2_PT_OK)
				res.rc = (int64_t)ctx_arg;
			return res;
		}
		if (cpu_id != 0U) {
			res.rc = GL2_PT_ERR_INVAL;
			break;
		}
		ftpm_spin_lock(&st->lock, ftpm_cpu_token());
		pt->nv_seq_floor = st->nv_seq;
		pt->sep_rev_floor = st->sep_rev_floor;
		ftpm_memcpy(pt->hib.os_uuid, st->os_uuid, sizeof(st->os_uuid));
		if (op == GL2_PT_OP_HIBERNATE_BEGIN) {
			(void)ftpm_hib_state_crypt(st, false);
			res.rc = gl2_pt_dispatch_aux(st, pt, cpu_id, op, arg0,
						     arg1, 0ULL, 0ULL, 0ULL,
						     base, caller_ctx,
						     &res.val);
		} else if (op == GL2_PT_OP_HIBERNATE_HASH) {
			res.rc = gl2_pt_hib_hash(pt, cpu_id, arg0, arg1, &res.val);
		} else if (op == GL2_PT_OP_HIBERNATE_FINALIZE) {
			uint8_t nonce[16];

			ftpm_drbg_bytes(st, nonce, sizeof(nonce));
			res.rc = gl2_pt_hib_finalize(pt, cpu_id, arg0, arg1,
						     st->hib_key, nonce);
			ftpm_zero(nonce, sizeof(nonce));
		} else {
			uint32_t ext_len = 0U;
			uint64_t boot_nv_seq = st->nv_seq;
			uint64_t boot_sep_rev = st->sep_rev_floor;

			res.rc = gl2_pt_hib_restore(pt, cpu_id, arg0, arg1, st->hib_key,
						    caller_ctx, st->scratch_resp,
						    FTPM_HIB_EXT_LEN, &ext_len);
			if (res.rc == GL2_PT_OK) {
				ftpm_memcpy((uint8_t *)st + FTPM_HIB_RAW_OFF,
					    st->scratch_resp + 16, FTPM_HIB_BODY_LEN);
				ftpm_zero(st->sessions, sizeof(st->sessions));
				if (boot_nv_seq > st->nv_seq)
					st->nv_seq = boot_nv_seq;
				if (boot_sep_rev > st->sep_rev_floor)
					st->sep_rev_floor = boot_sep_rev;
				pt->nv_seq_floor = st->nv_seq;
				pt->sep_rev_floor = st->sep_rev_floor;
				st->attest_digest_valid = 0U;
				ftpm_zero(st->attest_binding_digest,
					  sizeof(st->attest_binding_digest));
				pt->dma.sep_xarm_wr_inflight = 0U;
				ftpm_zero(pt->dma.sep_ep_out,
					  sizeof(pt->dma.sep_ep_out));
				__atomic_store_n(&pt->dma.sep_sks_inflight, 0U,
						 __ATOMIC_RELEASE);
				gl2_ftpm_sync_dma_inv_all(pt, base);
				gl2_ftpm_sync_dma_leaf(pt, base);
			}
			ftpm_zero(st->scratch_resp, FTPM_HIB_EXT_LEN);
		}
		ftpm_spin_unlock(&st->lock);
		break;

	case GL2_PT_OP_SWITCH_USER_ROOT: {
		bool mon_sw = (caller_ctx[3] & 1ULL) != 0;

		res.rc = gl2_pt_switch_user_root_ctx(pt, cpu_id, arg0, arg1, arg2, arg3,
						     mon_sw ? &caller_ctx[0] : NULL,
						     mon_sw ? &caller_ctx[1] : NULL,
						     mon_sw ? &caller_ctx[2] : NULL);
		break;
	}

	case GL2_PT_OP_SET_TCR:
		res.rc = gl2_pt_set_tcr(pt, cpu_id, arg0,
					(caller_ctx[3] & 1ULL) ? &caller_ctx[1] : NULL);
		break;

	case GL2_PT_OP_SET_SCTLR:
		res.rc = gl2_pt_set_sctlr(pt, cpu_id, arg0);
		break;

	case GL2_PT_OP_SET_MAIR:
		res.rc = gl2_pt_set_mair(pt, cpu_id, arg0);
		break;

	case GL2_PT_OP_SET_HCR:
		res.rc = gl2_pt_set_hcr(pt, cpu_id, arg0);
		break;

	case GL2_PT_OP_SET_STAGE2:
		res.rc = gl2_pt_set_stage2(pt, cpu_id, arg0, arg1, arg2);
		break;

	case GL2_PT_OP_ENTER_GUEST_CTX:
		res.rc = gl2_pt_enter_guest_ctx(pt, cpu_id, arg0, arg1, arg2, arg3, arg4);
		break;

	case GL2_PT_OP_LEAVE_GUEST_CTX:
		res.rc = gl2_pt_leave_guest_ctx(pt, cpu_id, arg0);
		break;

	case GL2_PT_OP_STAGE2_TLBI:
		res.rc = gl2_pt_stage2_tlbi(pt, cpu_id, arg0, arg1, arg2, arg3, arg4);
		break;

	case GL2_PT_OP_SET_CPU_START:
		res.rc = gl2_pt_set_cpu_start(pt, cpu_id, arg0, arg1, arg2);
		break;

	case GL2_PT_OP_PREPARE_SLEEP: {
		bool mon_sw = (caller_ctx[3] & 1ULL) != 0;

		res.rc = gl2_pt_prepare_sleep_ex(
			pt, cpu_id, arg0,
			mon_sw ? &caller_ctx[0] : NULL,
			mon_sw ? &caller_ctx[1] : NULL,
			(const void *)(base + GL2_FTPM_STACKS_OFF +
				       (uintptr_t)cpu_id * GL2_FTPM_CPU_STACK_SIZE),
			GL2_FTPM_CPU_STACK_SIZE);
		break;
	}

	case GL2_PT_OP_SET_USER_PERM:
		res.rc = gl2_pt_set_user_perm(pt, cpu_id, arg0);
		break;

	case GL2_PT_OP_AT_EXEC:
		res.rc = gl2_pt_at_exec(pt, cpu_id, arg0, arg1, &res.val);
		break;

	case GL2_PT_OP_DART_REGISTER_MMIO:
	case GL2_PT_OP_SART_REGISTER_MMIO:
	case GL2_PT_OP_NVMMU_REGISTER_MMIO:
		if (op == GL2_PT_OP_DART_REGISTER_MMIO)
			res.rc = gl2_pt_dma_dart_register_mmio_ex(pt, cpu_id, arg0, arg1, arg2,
								  &res.val);
		else if (op == GL2_PT_OP_SART_REGISTER_MMIO)
			res.rc = gl2_pt_dma_sart_register_mmio_ex(pt, cpu_id, arg0, arg1, arg2,
								  &res.val);
		else
			res.rc = gl2_pt_dma_nvmmu_register_mmio_ex(pt, cpu_id, arg0, arg1, arg2,
								   arg3, &res.val);
		gl2_ftpm_sync_dma_inv(pt, base, arg0);
		break;

	case GL2_PT_OP_DART_WRITE_MMIO32:
		res.rc = gl2_pt_dma_dart_write_mmio32(pt, cpu_id, arg0, arg1, arg2);
		if (res.rc == GL2_PT_ERR_ACCES)
			gl2_ftpm_sync_dma_inv_all(pt, base);
		break;

	case GL2_PT_OP_DART_WRITE_ENTRY:
	case GL2_PT_OP_DART_CMPXCHG_ENTRY: {
#ifdef GL2_PTMON_UNITY
		bool is_cas = (op == GL2_PT_OP_DART_CMPXCHG_ENTRY);

		res.rc = gl2_dma_dart_entry_common(
			pt, cpu_id, arg0, arg1,
			is_cas ? arg2 : 0ULL,
			is_cas ? arg3 : arg2,
			is_cas ? arg4 : arg3,
			is_cas ? &res.val : NULL);
#else
		if (op == GL2_PT_OP_DART_WRITE_ENTRY)
			res.rc = gl2_pt_dma_dart_write_entry(pt, cpu_id, arg0, arg1, arg2, arg3);
		else
			res.rc = gl2_pt_dma_dart_cmpxchg_entry(pt, cpu_id, arg0, arg1, arg2, arg3,
							       arg4, &res.val);
#endif
		break;
	}

	case GL2_PT_OP_DART_WRITE_RANGE:
		res.rc = gl2_pt_dma_dart_write_range(pt, cpu_id, arg0, arg1, arg2, arg3,
						     arg4, &res.val);
		break;

	case GL2_PT_OP_SART_WRITE_MMIO32:
		res.rc = gl2_pt_dma_sart_write_mmio32(pt, cpu_id, arg0, arg1, arg2);
		break;

	case GL2_PT_OP_DMA_CHECK_PA:
		res.rc = gl2_pt_dma_check_pa(pt, arg0, arg1, arg2);
		break;

	case GL2_PT_OP_NVMMU_CONFIG_QUEUE:
		res.rc = gl2_pt_dma_nvmmu_config_queue(pt, cpu_id, arg0, arg1, arg2, arg3);
		break;

	case GL2_PT_OP_NVMMU_INVAL_TCB:
		res.rc = gl2_pt_dma_nvmmu_inval_tcb(pt, cpu_id, arg0, arg1, &res.val);
		break;

	case GL2_PT_OP_NVMMU_RESET_CTRL:
		res.rc = gl2_pt_dma_nvmmu_reset_ctrl(pt, cpu_id, arg0, arg1);
		break;

	case GL2_PT_OP_GPU_UAT_REGISTER:
		res.rc = gl2_pt_dma_uat_register(pt, cpu_id, arg0, arg1, arg2, arg3);
		break;

	case GL2_PT_OP_GPU_UAT_SET_TTB:
		res.rc = gl2_pt_dma_uat_set_ttb(pt, cpu_id, arg0, arg1, arg2, arg3, arg4);
		break;

	case GL2_PT_OP_GPU_UAT_WRITE_ENTRY: {
		bool queued = false;

		res.rc = gl2_pt_dma_uat_write_entry_ex(pt, cpu_id, arg0, arg1, arg2, arg3,
						       &queued);
		res.val = queued ? 1ULL : 0ULL;
		break;
	}

	case GL2_PT_OP_GPU_UAT_WRITE_RANGE:
		res.rc = gl2_pt_dma_uat_write_range(pt, cpu_id, arg0, arg1, arg2, arg3);
		break;

	case GL2_PT_OP_GPU_UAT_TLBI:
		res.rc = gl2_pt_dma_uat_tlbi(pt, cpu_id, arg0, arg1, arg2);
		if (res.rc < 0)
			gl2_pt_dma_uat_diag_sync(pt, cpu_id, diag);
		break;

	case GL2_PT_OP_SEP_MBOX_SEND:
		ftpm_spin_lock(&st->lock, ftpm_cpu_token());
#ifdef GL2_PTMON_UNITY
		res.rc = gl2_sep_mbox_xfer(pt, cpu_id, arg0, true, arg1, arg2,
					   st->attest_binding_digest,
					   &st->attest_digest_valid, NULL);
#else
		res.rc = gl2_pt_dma_sep_mbox_send(pt, cpu_id, arg0, arg1, arg2,
						  st->attest_binding_digest,
						  &st->attest_digest_valid);
#endif
		ftpm_spin_unlock(&st->lock);
		break;

	case GL2_PT_OP_SEP_MBOX_RECV:
#ifdef GL2_PTMON_UNITY
		res.rc = gl2_sep_mbox_xfer(pt, cpu_id, arg0, false, arg1, 0ULL,
					   NULL, NULL, &res.val);
#else
		res.rc = gl2_pt_dma_sep_mbox_recv(pt, cpu_id, arg0, arg1, &res.val);
#endif
		break;
	}

out_record:
	gl2_pt_diag_record(diag, cpu_id, op, arg0, arg1, res.rc);
	return res;
}

struct gl2_dispatch_ret gl2_ftpm_dispatch(uintptr_t base, uint64_t op,
					  uint64_t arg0, uint64_t arg1,
					  uint64_t arg2, uint64_t arg3,
					  uint64_t arg4,
					  uint64_t *caller_ctx)
{
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro = (struct gl2_ftpm_ro_view *)(base + GL2_FTPM_RO_OFF);
	struct gl2_ftpm_mailbox *mb = (struct gl2_ftpm_mailbox *)(base + GL2_FTPM_MBOX_OFF);
	struct gl2_pt_state *pt = (struct gl2_pt_state *)(base + GL2_PT_STATE_OFF);
	struct gl2_dispatch_ret res = { GL2_PT_ERR_NOSYS, 0ULL };

	/* Verify we are genuinely executing inside hardware Guarded Mode (GL2) */
	if (!(ftpm_gxf_status() & 1ULL)) {
		res.rc = GL2_PT_ERR_PERM;
		return res;
	}

	if (st->magic != GL2_FTPM_STATE_MAGIC || ro->magic != GL2_FTPM_RO_MAGIC) {
		res.rc = GL2_PT_ERR_IO;
		return res;
	}

	/* Page-table & register monitor service (opcode range 0x0100..0x01FF) */
	if (op >= GL2_PT_OP_BASE && op <= 0x01FFULL) {
		struct gl2_pt_diag_view *diag =
			(struct gl2_pt_diag_view *)(base + GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF);
		uint32_t cpu_id = (uint32_t)(caller_ctx[3] >> 32);

		if (op == GL2_PT_OP_ADOPT) {
			res.rc = gl2_pt_dispatch_adopt(st, pt, diag,
						       ftpm_cpu_token(), cpu_id,
						       base, arg0, arg1,
						       arg2 | arg3 | arg4);
			return res;
		}
		return gl2_pt_dispatch_service(base, st, pt, diag,
					       cpu_id, op,
					       arg0, arg1, arg2, arg3, arg4,
					       caller_ctx);
	}

	(void)mb;
	res.rc = ftpm_dispatch_common(base, op, arg0, arg1,
				      arg2 | arg3 | arg4,
				      caller_ctx ? (uint32_t)(caller_ctx[3] >> 32) : 0U,
				      pt->magic == GL2_PT_STATE_MAGIC &&
				      pt->mode == GL2_PT_MODE_FULL,
				      &pt->nv_seq_floor, &pt->sep_rev_floor,
				      pt->magic == GL2_PT_STATE_MAGIC ? pt : NULL);
	return res;
}

/*
 * Called by gl2_ftpm_reset_entry (offset 0x0500) during locked-RVBAR secondary
 * CPU start or deep-sleep wake. Verifies GL2 + VHE + full SPRR lock, validates
 * the stored per-CPU start request via gl2_pt_cpu_reset_enter(), switches
 * GXF_ENTER_EL1 to the normal opcode switchboard, and sets GXF_CONFIG_EL1
 * sticky lock (0x29) before returning to assembly for GEXIT into kernel text.
 */
int64_t gl2_ftpm_reset_dispatch(uintptr_t base, uint32_t cpu_id,
				struct gl2_pt_cpu_start_req *req_out)
{
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_pt_state *pt = (struct gl2_pt_state *)(base + GL2_PT_STATE_OFF);

	if (!(ftpm_gxf_status() & 1ULL) || !ftpm_vhe_enabled() ||
	    !ftpm_sprr_el0_locked() || !ftpm_sticky_gxf_vectors_ok(base))
		return GL2_PT_ERR_PERM;
	if (st->magic != GL2_FTPM_STATE_MAGIC)
		return GL2_PT_ERR_IO;

	return gl2_pt_cpu_reset_enter(pt, cpu_id, ftpm_arm_gxf_hw, (void *)base, req_out);
}

#if defined(GL2_PTMON_BLOB) && !defined(GL2_PTMON_UNITY)
_Static_assert(sizeof(struct ftpm_sha256_ctx) == sizeof(struct gl2_pt_hib_sha_state),
	       "gl2_pt_hib_sha_state must match ftpm_sha256_ctx");

void gl2_hib_sha256_init(struct gl2_pt_hib_sha_state *ctx)
{
	ftpm_sha256_init((struct ftpm_sha256_ctx *)ctx);
}

void gl2_hib_sha256_update(struct gl2_pt_hib_sha_state *ctx, const void *data, size_t len)
{
	ftpm_sha256_update((struct ftpm_sha256_ctx *)ctx, data, len);
}

void gl2_hib_sha256_final(struct gl2_pt_hib_sha_state *ctx, uint8_t out[32])
{
	ftpm_sha256_final((struct ftpm_sha256_ctx *)ctx, out);
}

void gl2_hib_hmac_sha256(const uint8_t key[32], const void *data, size_t len, uint8_t out[32])
{
	ftpm_hmac_sha256(key, data, len, out);
}

#if defined(__aarch64__) && !defined(GL2_PT_HOST) && !defined(GL2_FTPM_HOST_TEST)
void gl2_hib_sha256_blocks(uint32_t h[8], const void *data, uint64_t blocks, uint64_t stride)
{
	ftpm_sha256_hw_blocks(h, data, blocks, stride);
}
#endif
#endif

/*
 * Called by the abort stub with the stack reset to the entry frame, before it
 * returns -EFAULT to the caller: a call that faulted while it held the state
 * lock or per-frame PT/type locks would otherwise wedge other CPUs.
 */
void gl2_ftpm_abort_cleanup(uintptr_t base)
{
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_pt_state *pt = (struct gl2_pt_state *)(base + GL2_PT_STATE_OFF);

	gl2_ftpm_simd_abort_restore();
	gl2_pt_abort_cleanup(pt, ftpm_cpu_id(base));

	if (st->lock != ftpm_cpu_token())
		return;

	ftpm_zero(st->scratch_cmd, sizeof(st->scratch_cmd));
	ftpm_zero(st->scratch_resp, sizeof(st->scratch_resp));
	ftpm_spin_unlock(&st->lock);
}
#else /* !GL2_PTMON_BLOB: fTPM-only monitor */
int64_t gl2_ftpm_dispatch(uintptr_t base, uint64_t op, uint64_t arg0,
			  uint64_t arg1, uint64_t arg2)
{
	if (!(ftpm_gxf_status() & 1ULL))
		return -1;
	return ftpm_dispatch_common(base, op, arg0, arg1, arg2, 0U,
				    false, NULL, NULL, NULL);
}

/*
 * Called by the abort stub with the stack reset to the entry frame, before it
 * returns -EFAULT to the caller: a call that faulted while it held the state
 * lock would otherwise leave every later call, on every CPU, spinning on it.
 */
void gl2_ftpm_abort_cleanup(uintptr_t base)
{
	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);

	gl2_ftpm_simd_abort_restore();
	if (st->lock != ftpm_cpu_token())
		return;

	ftpm_zero(st->scratch_cmd, sizeof(st->scratch_cmd));
	ftpm_zero(st->scratch_resp, sizeof(st->scratch_resp));
	ftpm_spin_unlock(&st->lock);
}
#endif /* GL2_PTMON_BLOB */
