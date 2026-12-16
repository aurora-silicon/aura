/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Open-PPL: Minimal GL2 Page-Table & MMIO Monitor for Apple Silicon Linux.
 *
 * Enforces physical page ownership (4 bits per 16 KiB DRAM page inside the
 * GL2-private 4 MiB PPL_TABLE at base + GL2_PPL_TABLE_OFF, SPRR slot 1
 * G:RW, N:--) and mediates page-table writes, page-table lifecycle transitions
 * (Slot 3 N:RW <-> Slot 8 G:RW, N:RO), protected MMIO ranges, and hardware
 * GXF/VMSA register locks without a hypervisor and without breaking Linux
 * VHE EL2, KVM, or EL0 userspace ABI.
 */
#ifndef __GL2_PPL_H__
#define __GL2_PPL_H__

#include <stddef.h>
#include <stdint.h>

#include "gl2_ftpm_abi.h"

/* ARM64 16 KiB granule PTE / descriptor bit definitions */
#define GL2_PTE_VALID		(1ULL << 0)
#define GL2_PTE_TABLE		(1ULL << 1)
#define GL2_PTE_TYPE_MASK	(3ULL << 0)
#define GL2_PTE_USER		(1ULL << 6)
#define GL2_PTE_RDONLY		(1ULL << 7)
#define GL2_PTE_WRITE		(1ULL << 51) /* DBM */
#define GL2_PTE_PXN		(1ULL << 53)
#define GL2_PTE_UXN		(1ULL << 54)
#define GL2_PTE_ADDR_MASK	0x0000ffffffffc000ULL /* 16 KiB page PA [47:14] */
#define GL2_L2_BLOCK_SIZE	0x02000000ULL         /* 32 MiB L2 block (16 KiB granule) */
#define GL2_L2_BLOCK_MASK	(~(GL2_L2_BLOCK_SIZE - 1ULL))
#define GL2_L1_BLOCK_SIZE	0x1000000000ULL       /* 64 GiB L1 block (16 KiB granule) */
#define GL2_L1_BLOCK_MASK	(~(GL2_L1_BLOCK_SIZE - 1ULL))

#define GL2_S2PTE_WRITABLE	(1ULL << 7)           /* Stage-2 S2AP[1] (guest write) */

#define GL2_HCR_E2H		(1ULL << 34)
#define GL2_GXF_CONFIG_VALID	0x7fULL
#define GL2_VMSA_LOCK_VALID	0x800000000000001fULL

/* Permitted TCR_EL1 bits modifiable via GL2_PPL_OP_SET_TCR (TG0 | T0SZ only) */
#define GL2_TCR_TG0_MASK	(3ULL << 14)
#define GL2_TCR_T0SZ_MASK	0x3fULL
#define GL2_TCR_ALLOWED_MASK	(GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK)

/*
 * Permitted SCTLR_EL1 bits modifiable via GL2_PPL_OP_SET_SCTLR:
 *   TIDCP(63), TCSO(59), TCSO0(58), TCF(41:40), TCF0(39:38),
 *   EnIA(31), EnIB(30), EnDA(27), EnDB(13), SED(8), CP15BEN(5).
 * M(0), C(2), I(12), WXN(19), SPAN(23), EE(25) are unconditionally protected.
 */
#define GL2_SCTLR_ALLOWED_MASK	\
	((1ULL << 63) | (1ULL << 59) | (1ULL << 58) | \
	 (3ULL << 40) | (3ULL << 38) | \
	 (1ULL << 31) | (1ULL << 30) | (1ULL << 27) | (1ULL << 13) | \
	 (1ULL << 8)  | (1ULL << 5))

#define GL2_PPL_RWLOCK_WRITER	0x80000000U
#define GL2_PPL_RWLOCK_MAX_R	0x7ffffff0U

#ifdef GL2_FTPM_HOST_TEST
/* Provided by host test harness to translate mock kernel VAs to physical addresses. */
static int (*gl2_ppl_host_va_to_pa_fn)(uint64_t va, int want_write, uint64_t *pa_out);
/* Fallback L3 WRC buffer when a host harness keeps wrc_size == 0 (covers 1 GiB). */
static uint16_t gl2_ppl_host_wrc_buf[65536];
/* Fallback 4-bit type table when a host harness keeps tbl_size == 0 (covers 1 GiB). */
static uint8_t gl2_ppl_host_tbl_buf[32768];
/* Fallback L2 block WRC buffer when a host harness keeps l2_wrc_size == 0. */
static uint16_t gl2_ppl_host_l2_wrc_buf[GL2_PPL_L2_WRC_COUNT];
#endif

static inline int gl2_ppl_type_is_pt(uint8_t t)
{
	return t >= GL2_PPL_TYPE_PT_L0 && t <= GL2_PPL_TYPE_PT_L3_USER;
}

static inline int gl2_ppl_type_is_pt_l3(uint8_t t)
{
	return t == GL2_PPL_TYPE_PT_L3_KERN || t == GL2_PPL_TYPE_PT_L3_USER;
}

static inline int gl2_ppl_type_is_any_pt(uint8_t t)
{
	return gl2_ppl_type_is_pt(t) || t == GL2_PPL_TYPE_S2_PT;
}

static inline uint32_t gl2_ppl_pt_level(uint8_t t)
{
	if (t == GL2_PPL_TYPE_PT_L3_USER)
		return 3U;
	return (uint32_t)(t - GL2_PPL_TYPE_PT_L0);
}

static inline uint32_t gl2_ppl_pte_sprr_slot(uint64_t pte)
{
	return (uint32_t)((((pte >> 7) & 1ULL) << 3) |
			  (((pte >> 6) & 1ULL) << 2) |
			  (((pte >> 54) & 1ULL) << 1) |
			  ((pte >> 53) & 1ULL));
}

/*
 * Check whether an Apple SPRR kernel/user leaf slot grants normal write
 * access (or hardware DBM can upgrade RDONLY -> writable).
 */
static inline int gl2_ppl_slot_writable(uint64_t pte, uint32_t slot)
{
	if (pte & GL2_PTE_WRITE)
		return 1;
	return slot == 3U || slot == 5U || slot == 7U;
}

/* Check whether an Apple SPRR slot grants normal EL2 or EL0 execute access. */
static inline int gl2_ppl_slot_executable(uint32_t slot)
{
	return slot == 2U || slot == 5U || slot == 9U || slot == 10U || slot == 13U;
}

/* Slots reserved exclusively for GL2 monitor/PPL mappings (never EL2-forged). */
static inline int gl2_ppl_slot_is_gl2_reserved(uint32_t slot)
{
	return slot == 0U || slot == 1U || slot == 8U;
}

static inline void gl2_ppl_atomic_inc_u64(volatile uint64_t *ptr)
{
#ifdef GL2_FTPM_HOST_TEST
	(*ptr)++;
#else
	uint64_t v;
	uint32_t st;

	asm volatile(
		"1: ldxr  %0, [%2]\n"
		"   add   %0, %0, #1\n"
		"   stxr  %w1, %0, [%2]\n"
		"   cbnz  %w1, 1b\n"
		: "=&r"(v), "=&r"(st)
		: "r"(ptr)
		: "memory");
#endif
}

static inline void gl2_ppl_read_lock(struct gl2_ftpm_state *st, uint32_t slot)
{
#ifdef GL2_FTPM_HOST_TEST
	st->ppl.rwlock++;
	st->ppl.cpu_lock_mode[slot - 1U] = 1U;
#else
	volatile uint32_t *lock = &st->ppl.rwlock;
	uint32_t v, next, res;

	asm volatile(
		"1: ldaxr %w0, [%3]\n"
		"   tbnz  %w0, #31, 2f\n"
		"   add   %w1, %w0, #1\n"
		"   cmp   %w1, %w4\n"
		"   b.hs  2f\n"
		"   stxr  %w2, %w1, [%3]\n"
		"   cbnz  %w2, 1b\n"
		"   b     3f\n"
		"2: clrex\n"
		"   wfe\n"
		"   b     1b\n"
		"3:\n"
		: "=&r"(v), "=&r"(next), "=&r"(res)
		: "r"(lock), "r"(GL2_PPL_RWLOCK_MAX_R)
		: "memory", "cc");
	st->ppl.cpu_lock_mode[slot - 1U] = 1U;
#endif
}

static inline void gl2_ppl_read_unlock(struct gl2_ftpm_state *st, uint32_t slot)
{
	st->ppl.cpu_lock_mode[slot - 1U] = 0U;
#ifdef GL2_FTPM_HOST_TEST
	if (st->ppl.rwlock > 0)
		st->ppl.rwlock--;
#else
	volatile uint32_t *lock = &st->ppl.rwlock;
	uint32_t v, res;

	asm volatile(
		"1: ldxr  %w0, [%2]\n"
		"   sub   %w0, %w0, #1\n"
		"   stlxr %w1, %w0, [%2]\n"
		"   cbnz  %w1, 1b\n"
		"   cbnz  %w0, 2f\n"
		"   sev\n"
		"2:\n"
		: "=&r"(v), "=&r"(res)
		: "r"(lock)
		: "memory");
#endif
}

static inline void gl2_ppl_write_lock(struct gl2_ftpm_state *st, uint32_t slot)
{
#ifdef GL2_FTPM_HOST_TEST
	st->ppl.rwlock = GL2_PPL_RWLOCK_WRITER;
	st->ppl.cpu_lock_mode[slot - 1U] = 2U;
#else
	volatile uint32_t *lock = &st->ppl.rwlock;
	uint32_t v, res;
	uint32_t wbit = GL2_PPL_RWLOCK_WRITER;

	asm volatile(
		"1: ldaxr %w0, [%2]\n"
		"   cbnz  %w0, 2f\n"
		"   stxr  %w1, %w3, [%2]\n"
		"   cbnz  %w1, 1b\n"
		"   b     3f\n"
		"2: clrex\n"
		"   wfe\n"
		"   b     1b\n"
		"3:\n"
		: "=&r"(v), "=&r"(res)
		: "r"(lock), "r"(wbit)
		: "memory");
	st->ppl.cpu_lock_mode[slot - 1U] = 2U;
#endif
}

static inline void gl2_ppl_write_unlock(struct gl2_ftpm_state *st, uint32_t slot)
{
	st->ppl.cpu_lock_mode[slot - 1U] = 0U;
#ifdef GL2_FTPM_HOST_TEST
	st->ppl.rwlock = 0U;
#else
	volatile uint32_t *lock = &st->ppl.rwlock;

	asm volatile("stlr wzr, [%0]\nsev\n" :: "r"(lock) : "memory");
#endif
}

static inline void gl2_ppl_abort_unlock(struct gl2_ftpm_state *st, uint32_t slot)
{
	if (slot == 0U || slot > GL2_FTPM_MAX_CPUS)
		return;
	uint8_t mode = st->ppl.cpu_lock_mode[slot - 1U];

	if (mode == 1U)
		gl2_ppl_read_unlock(st, slot);
	else if (mode == 2U)
		gl2_ppl_write_unlock(st, slot);
}

static inline int gl2_ppl_va_to_pa(uint64_t va, int want_write, uint64_t *pa_out)
{
#ifdef GL2_FTPM_HOST_TEST
	if (!gl2_ppl_host_va_to_pa_fn)
		return -14;
	return gl2_ppl_host_va_to_pa_fn(va, want_write, pa_out);
#else
	uint64_t saved_par, par;

	asm volatile("mrs %0, par_el1" : "=r"(saved_par));
	if (want_write)
		asm volatile("at s1e2w, %0\nisb\n" :: "r"(va) : "memory");
	else
		asm volatile("at s1e2r, %0\nisb\n" :: "r"(va) : "memory");
	asm volatile("mrs %0, par_el1" : "=r"(par));
	asm volatile("msr par_el1, %0\nisb\n" :: "r"(saved_par));

	if (par & 1ULL)
		return -14; /* -EFAULT */
	*pa_out = (par & 0x0000fffffffff000ULL) | (va & 0xfffULL);
	return 0;
#endif
}

static inline void gl2_ppl_tlbi_va(uint64_t va)
{
#ifdef GL2_FTPM_HOST_TEST
	(void)va;
#else
	uint64_t arg = (va >> 12) & 0x00000fffffffffffULL;

	asm volatile(
		"dsb ishst\n"
		"tlbi vaae1is, %0\n"
		"dsb ish\n"
		"isb\n"
		:: "r"(arg) : "memory");
#endif
}

static inline void gl2_ppl_tlbi_all(void)
{
#ifndef GL2_FTPM_HOST_TEST
	asm volatile(
		"dsb ishst\n"
		"tlbi vmalle1is\n"
		"dsb ish\n"
		"isb\n"
		::: "memory");
#endif
}

static inline void gl2_ppl_tlbi_s12_all(void)
{
#ifndef GL2_FTPM_HOST_TEST
	asm volatile(
		"dsb ishst\n"
		"tlbi vmalls12e1is\n"
		"dsb ish\n"
		"isb\n"
		::: "memory");
#endif
}

static inline uint64_t gl2_ppl_xchg_u64(volatile uint64_t *p, uint64_t new_val)
{
#ifdef GL2_FTPM_HOST_TEST
	uint64_t prev = *p;

	*p = new_val;
	return prev;
#else
	uint64_t prev;
	uint32_t status;

	asm volatile(
		"1: ldxr  %0, [%2]\n"
		"   stxr  %w1, %3, [%2]\n"
		"   cbnz  %w1, 1b\n"
		: "=&r"(prev), "=&r"(status)
		: "r"(p), "r"(new_val)
		: "memory");
	return prev;
#endif
}

static inline int gl2_ppl_ranges_overlap(uint64_t a_start, uint64_t a_size,
					 uint64_t b_start, uint64_t b_size)
{
	if (!a_size || !b_size)
		return 0;
	uint64_t a_end = a_start + a_size;
	uint64_t b_end = b_start + b_size;

	if (a_end < a_start || b_end < b_start)
		return 1;
	return a_start < b_end && b_start < a_end;
}

static inline const struct gl2_ppl_mmio_range *
gl2_ppl_find_mmio(const struct gl2_ftpm_state *st, uint64_t pa, uint64_t size)
{
	uint32_t cnt = st->ppl.mmio_count;

	if (cnt > GL2_PPL_MAX_MMIO)
		cnt = GL2_PPL_MAX_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_ppl_mmio_range *r = &st->ppl.mmio[i];

		if (gl2_ppl_ranges_overlap(pa, size, r->base, r->size))
			return r;
	}
	return NULL;
}

static inline int gl2_ppl_pa_to_idx(const struct gl2_ftpm_state *st,
				    uint64_t pa, uint64_t *idx_out)
{
	if (!st->ppl.dram_size || pa < st->ppl.dram_base)
		return -1;
	uint64_t off = pa - st->ppl.dram_base;

	if (off >= st->ppl.dram_size)
		return -1;
	uint64_t idx = off >> 14; /* 16 KiB pages */

	if (idx >= st->ppl.max_pages || idx >= GL2_PPL_MAX_PAGES)
		return -1;
	*idx_out = idx;
	return 0;
}

static inline uint8_t *gl2_ppl_tbl_ptr(uintptr_t base,
				       const struct gl2_ftpm_state *st,
				       uint64_t byte_off)
{
	if (st->ppl.tbl_size > byte_off &&
	    st->ppl.meta_size >= st->ppl.tbl_size)
		return (uint8_t *)(uintptr_t)(base + GL2_PPL_TABLE_OFF);
#ifdef GL2_FTPM_HOST_TEST
	if (st->ppl.tbl_size == 0ULL && byte_off < sizeof(gl2_ppl_host_tbl_buf))
		return gl2_ppl_host_tbl_buf;
#endif
	return NULL;
}

static inline uint8_t gl2_ppl_get_type(uintptr_t base,
				       const struct gl2_ftpm_state *st,
				       uint64_t pa)
{
	/* Always guard the GL2 monitor carveout even if outside DRAM bounds. */
	if (st->ppl.carveout_size &&
	    pa >= st->ppl.carveout_pa &&
	    pa - st->ppl.carveout_pa < st->ppl.carveout_size) {
		uint64_t off = pa - st->ppl.carveout_pa;

		if (off >= GL2_FTPM_RO_OFF && off < GL2_FTPM_RO_OFF + GL2_FTPM_RO_SIZE)
			return GL2_PPL_TYPE_RO_VIEW;
		if (off >= GL2_FTPM_MBOX_OFF && off < GL2_FTPM_MBOX_OFF + GL2_FTPM_MBOX_SIZE)
			return GL2_PPL_TYPE_MAILBOX;
		return GL2_PPL_TYPE_PRIVATE;
	}

	if (st->ppl.meta_size && st->ppl.meta_pa &&
	    pa >= st->ppl.meta_pa &&
	    pa - st->ppl.meta_pa < st->ppl.meta_size)
		return GL2_PPL_TYPE_PRIVATE;

	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0) {
		/* Non-DRAM address (e.g. MMIO): treat as NORMAL unless in mmio[] */
		return GL2_PPL_TYPE_NORMAL;
	}

	const uint8_t *tbl = gl2_ppl_tbl_ptr(base, st, idx >> 1);

	if (!tbl)
		return GL2_PPL_TYPE_RESERVED;
	uint8_t byte = tbl[idx >> 1];

	return (uint8_t)((idx & 1ULL) ? (byte >> 4) : (byte & 0x0fU));
}

static inline int gl2_ppl_set_type(uintptr_t base,
				   const struct gl2_ftpm_state *st,
				   uint64_t pa, uint8_t type)
{
	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0)
		return -34; /* -ERANGE */

	uint8_t *tbl = gl2_ppl_tbl_ptr(base, st, idx >> 1);

	if (!tbl)
		return -34;
	uint8_t byte = tbl[idx >> 1];

	if (idx & 1ULL)
		byte = (uint8_t)((byte & 0x0fU) | ((type & 0x0fU) << 4));
	else
		byte = (uint8_t)((byte & 0xf0U) | (type & 0x0fU));
	tbl[idx >> 1] = byte;
	return 0;
}

/*
 * Per-page writable-mapping refcount (WRC) helpers.
 *
 * Raw uint16_t encoding for L3 pages is biased so zero-initialized memory
 * represents count == 1 (the single initial pre-boot 1:1 linear mapping):
 *   raw == 0x0000          -> count = 1
 *   0x0001..0xfffc         -> count = raw + 1 (2..65533)
 *   raw == 0xfffd (ZERO)   -> count = 0 (unmapped, RO, or promoted to Slot 8)
 *   raw == 0xffff (SAT)    -> sticky saturated (never decrements; refuses promote)
 *
 * L2 (32 MiB) and L1 (64 GiB) block refcounts in st->ppl use direct counts
 * starting at 0 with sticky saturation at 0xffff. All WRC updates run under
 * gl2_ppl_write_lock().
 */
#define GL2_PPL_WRC_MAX_RAW	0xfffcU
#define GL2_PPL_WRC_ZERO	0xfffdU
#define GL2_PPL_WRC_SAT		0xffffU

static inline uint16_t *gl2_ppl_l3_wrc_slot(uintptr_t base,
					    const struct gl2_ftpm_state *st,
					    uint64_t idx)
{
	if (idx >= st->ppl.max_pages || idx >= GL2_PPL_MAX_PAGES)
		return NULL;
	if (st->ppl.wrc_size >= (idx + 1ULL) * sizeof(uint16_t) &&
	    st->ppl.meta_size >= st->ppl.wrc_size &&
	    st->ppl.wrc_off >= GL2_PPL_TABLE_OFF &&
	    st->ppl.wrc_off - GL2_PPL_TABLE_OFF <= st->ppl.meta_size - st->ppl.wrc_size)
		return (uint16_t *)(uintptr_t)(base + st->ppl.wrc_off) + idx;
#ifdef GL2_FTPM_HOST_TEST
	if (st->ppl.wrc_size == 0ULL && idx < 65536ULL)
		return &gl2_ppl_host_wrc_buf[idx];
#endif
	return NULL;
}

static inline int gl2_ppl_l3_wrc_get(uintptr_t base,
				     const struct gl2_ftpm_state *st,
				     uint64_t idx, uint32_t *count_out)
{
	uint16_t *slot = gl2_ppl_l3_wrc_slot(base, st, idx);

	if (!slot)
		return -16; /* fail closed if WRC table is unmapped */
	uint16_t raw = *slot;

	if (raw == GL2_PPL_WRC_ZERO)
		*count_out = 0U;
	else if (raw == GL2_PPL_WRC_SAT)
		*count_out = UINT32_MAX;
	else
		*count_out = (uint32_t)raw + 1U;
	return 0;
}

static inline void gl2_ppl_l3_wrc_set_raw(uintptr_t base,
					  const struct gl2_ftpm_state *st,
					  uint64_t idx, uint16_t raw)
{
	uint16_t *slot = gl2_ppl_l3_wrc_slot(base, st, idx);

	if (slot)
		*slot = raw;
}

static inline uint16_t *gl2_ppl_l2_wrc_ptr(uintptr_t base,
					   const struct gl2_ftpm_state *st,
					   uint32_t *len_out)
{
	if (st->ppl.l2_wrc_size >= sizeof(uint16_t) &&
	    st->ppl.meta_size >= st->ppl.l2_wrc_size &&
	    st->ppl.l2_wrc_off >= GL2_PPL_TABLE_OFF &&
	    st->ppl.l2_wrc_off - GL2_PPL_TABLE_OFF <= st->ppl.meta_size - st->ppl.l2_wrc_size) {
		uint64_t n = st->ppl.l2_wrc_size / sizeof(uint16_t);

		if (n > GL2_PPL_L2_WRC_COUNT)
			n = GL2_PPL_L2_WRC_COUNT;
		*len_out = (uint32_t)n;
		return (uint16_t *)(uintptr_t)(base + st->ppl.l2_wrc_off);
	}
#ifdef GL2_FTPM_HOST_TEST
	if (st->ppl.l2_wrc_size == 0ULL) {
		*len_out = GL2_PPL_L2_WRC_COUNT;
		return gl2_ppl_host_l2_wrc_buf;
	}
#endif
	*len_out = 0U;
	return NULL;
}

static inline void gl2_ppl_l3_wrc_inc(uintptr_t base,
				      const struct gl2_ftpm_state *st,
				      uint64_t pa)
{
	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0)
		return;
	uint16_t *slot = gl2_ppl_l3_wrc_slot(base, st, idx);

	if (!slot)
		return;
#ifdef GL2_FTPM_HOST_TEST
	uint16_t raw = *slot;

	if (raw == GL2_PPL_WRC_SAT)
		return;
	if (raw == GL2_PPL_WRC_ZERO)
		*slot = 0U;
	else if (raw >= GL2_PPL_WRC_MAX_RAW)
		*slot = GL2_PPL_WRC_SAT;
	else
		*slot = (uint16_t)(raw + 1U);
#else
	volatile uint16_t *p = slot;
	uint32_t raw, next, status;

	asm volatile(
		"1: ldaxrh %w0, [%3]\n"
		"   cmp    %w0, %w4\n"		/* GL2_PPL_WRC_SAT */
		"   b.eq   2f\n"
		"   cmp    %w0, %w5\n"		/* GL2_PPL_WRC_ZERO */
		"   b.ne   3f\n"
		"   mov    %w1, #0\n"
		"   b      4f\n"
		"3: cmp    %w0, %w6\n"		/* GL2_PPL_WRC_MAX_RAW */
		"   b.hs   5f\n"
		"   add    %w1, %w0, #1\n"
		"   b      4f\n"
		"5: mov    %w1, %w4\n"
		"4: stlxrh %w2, %w1, [%3]\n"
		"   cbnz   %w2, 1b\n"
		"   b      6f\n"
		"2: clrex\n"
		"6:\n"
		: "=&r"(raw), "=&r"(next), "=&r"(status)
		: "r"(p), "r"(GL2_PPL_WRC_SAT), "r"(GL2_PPL_WRC_ZERO),
		  "r"(GL2_PPL_WRC_MAX_RAW)
		: "memory", "cc");
#endif
}

static inline void gl2_ppl_l3_wrc_dec(uintptr_t base,
				      const struct gl2_ftpm_state *st,
				      uint64_t pa)
{
	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0)
		return;
	uint16_t *slot = gl2_ppl_l3_wrc_slot(base, st, idx);

	if (!slot)
		return;
#ifdef GL2_FTPM_HOST_TEST
	uint16_t raw = *slot;

	if (raw == GL2_PPL_WRC_ZERO || raw == GL2_PPL_WRC_SAT)
		return;
	if (raw == 0U)
		*slot = GL2_PPL_WRC_ZERO;
	else
		*slot = (uint16_t)(raw - 1U);
#else
	volatile uint16_t *p = slot;
	uint32_t raw, next, status;

	asm volatile(
		"1: ldaxrh %w0, [%3]\n"
		"   cmp    %w0, %w4\n"		/* GL2_PPL_WRC_SAT */
		"   b.eq   2f\n"
		"   cmp    %w0, %w5\n"		/* GL2_PPL_WRC_ZERO */
		"   b.eq   2f\n"
		"   cbnz   %w0, 3f\n"
		"   mov    %w1, %w5\n"
		"   b      4f\n"
		"3: sub    %w1, %w0, #1\n"
		"4: stlxrh %w2, %w1, [%3]\n"
		"   cbnz   %w2, 1b\n"
		"   b      6f\n"
		"2: clrex\n"
		"6:\n"
		: "=&r"(raw), "=&r"(next), "=&r"(status)
		: "r"(p), "r"(GL2_PPL_WRC_SAT), "r"(GL2_PPL_WRC_ZERO)
		: "memory", "cc");
#endif
}

static inline void gl2_ppl_block_wrc_update(struct gl2_ftpm_state *st,
					    uint64_t bpa, uint64_t bsize,
					    uint32_t shift, uint16_t *arr,
					    uint32_t arr_len, int delta)
{
	if (!arr || !arr_len || !st->ppl.dram_size || !st->ppl.max_pages)
		return;
	uint64_t dram_base = st->ppl.dram_base;
	uint64_t dram_end = dram_base + (st->ppl.max_pages << 14);
	uint64_t end = bpa + bsize;

	if (end < bpa)
		end = dram_end;
	uint64_t start = bpa < dram_base ? dram_base : bpa;

	if (end > dram_end)
		end = dram_end;
	if (start >= end)
		return;

	uint64_t b_first = ((start - dram_base) >> 14) >> shift;
	uint64_t b_last = ((end - dram_base - 1ULL) >> 14) >> shift;

	if (b_last >= arr_len)
		b_last = arr_len - 1ULL;
	for (uint64_t b = b_first; b <= b_last; b++) {
		uint16_t v = arr[b];

		if (v == GL2_PPL_WRC_SAT)
			continue;
		if (delta > 0)
			arr[b] = (uint16_t)(v + 1U);
		else if (v > 0U)
			arr[b] = (uint16_t)(v - 1U);
	}
}

static inline int gl2_ppl_block_wrc_nonzero(uintptr_t base,
					    const struct gl2_ftpm_state *st,
					    uint64_t idx)
{
	uint64_t b2 = idx >> 11; /* 32 MiB / 16 KiB = 2048 = 1 << 11 */
	uint64_t b1 = idx >> 22; /* 64 GiB / 16 KiB = 4M = 1 << 22 */
	uint32_t l2_len = 0U;
	const uint16_t *l2 = gl2_ppl_l2_wrc_ptr(base, st, &l2_len);

	if (!l2 || b2 >= l2_len || b1 >= GL2_PPL_L1_WRC_COUNT)
		return 1;
	return l2[b2] != 0U || st->ppl.l1_wrc[b1] != 0U;
}

/*
 * Account writable mapping changes for promoted page-table pages only (so EL2
 * cannot forge a fake old descriptor in an unpromoted page to decrement WRC).
 */
static inline void gl2_ppl_wrc_account(uintptr_t base,
				       struct gl2_ftpm_state *st,
				       uint8_t entry_type,
				       uint64_t prev_val, uint64_t new_val)
{
	if (!gl2_ppl_type_is_pt(entry_type))
		return;

	uint32_t level = gl2_ppl_pt_level(entry_type);
	uint64_t want_dtype = (level == 3U) ? 3ULL : 1ULL;

	if (level == 0U)
		return;

	int old_w = ((prev_val & GL2_PTE_TYPE_MASK) == want_dtype) &&
		    gl2_ppl_slot_writable(prev_val, gl2_ppl_pte_sprr_slot(prev_val));
	int new_w = ((new_val & GL2_PTE_TYPE_MASK) == want_dtype) &&
		    gl2_ppl_slot_writable(new_val, gl2_ppl_pte_sprr_slot(new_val));

	if (!old_w && !new_w)
		return;

	uint64_t mask = (level == 3U) ? GL2_PTE_ADDR_MASK :
			(level == 2U) ? (GL2_PTE_ADDR_MASK & GL2_L2_BLOCK_MASK) :
					(GL2_PTE_ADDR_MASK & GL2_L1_BLOCK_MASK);
	uint64_t old_pa = prev_val & mask;
	uint64_t new_pa = new_val & mask;

	if (old_w && new_w && old_pa == new_pa)
		return;

	if (level == 3U) {
		if (old_w)
			gl2_ppl_l3_wrc_dec(base, st, old_pa);
		if (new_w)
			gl2_ppl_l3_wrc_inc(base, st, new_pa);
	} else if (level == 2U) {
		uint32_t l2_len = 0U;
		uint16_t *l2 = gl2_ppl_l2_wrc_ptr(base, st, &l2_len);

		if (old_w)
			gl2_ppl_block_wrc_update(st, old_pa, GL2_L2_BLOCK_SIZE, 11U,
						 l2, l2_len, -1);
		if (new_w)
			gl2_ppl_block_wrc_update(st, new_pa, GL2_L2_BLOCK_SIZE, 11U,
						 l2, l2_len, 1);
	} else {
		if (old_w)
			gl2_ppl_block_wrc_update(st, old_pa, GL2_L1_BLOCK_SIZE, 22U,
						 st->ppl.l1_wrc, GL2_PPL_L1_WRC_COUNT, -1);
		if (new_w)
			gl2_ppl_block_wrc_update(st, new_pa, GL2_L1_BLOCK_SIZE, 22U,
						 st->ppl.l1_wrc, GL2_PPL_L1_WRC_COUNT, 1);
	}
}

/*
 * Flush stale EL1/EL2 TLB entries before dropping write_lock whenever a mediated
 * write clears or changes the target PA of a valid kernel page-table branch or
 * a non-user (kernel) leaf mapping a promoted PT page, preventing concurrent
 * translation-to-store redirection across CPUs.
 *
 * PT_L3_USER and PT_L2 entries pointing solely at PT_L3_USER children cannot
 * alter kernel (TTBR1) translations and skip the global broadcast TLBI.
 */
static inline void gl2_ppl_maybe_tlbi_pt_remap(uintptr_t base,
					       const struct gl2_ftpm_state *st,
					       uint8_t entry_type,
					       uint64_t prev_val,
					       uint64_t new_val)
{
	if (!gl2_ppl_type_is_pt(entry_type) ||
	    entry_type == GL2_PPL_TYPE_PT_L3_USER ||
	    !(prev_val & GL2_PTE_VALID))
		return;

	uint32_t level = gl2_ppl_pt_level(entry_type);
	uint64_t old_pa = prev_val & GL2_PTE_ADDR_MASK;
	int pa_changed = !(new_val & GL2_PTE_VALID) ||
			 ((new_val & GL2_PTE_ADDR_MASK) != old_pa) ||
			 ((new_val & GL2_PTE_TYPE_MASK) != (prev_val & GL2_PTE_TYPE_MASK));

	if (!pa_changed)
		return;
	if (level < 3U) {
		/* Unlinking a user-only L3 table cannot remap any kernel VA. */
		if (level == 2U &&
		    (prev_val & GL2_PTE_TYPE_MASK) == 3ULL &&
		    gl2_ppl_get_type(base, st, old_pa) == GL2_PPL_TYPE_PT_L3_USER)
			return;
		gl2_ppl_tlbi_all();
		return;
	}
	if (!(prev_val & GL2_PTE_USER) &&
	    gl2_ppl_type_is_any_pt(gl2_ppl_get_type(base, st, old_pa)))
		gl2_ppl_tlbi_all();
}

/*
 * Check if any 16 KiB page inside [pa, pa + size) has a non-NORMAL ownership
 * type in PPL_TABLE or overlaps the GL2 carveout or a protected MMIO range.
 */
static int gl2_ppl_block_range_clean(uintptr_t base,
				     const struct gl2_ftpm_state *st,
				     uint64_t pa, uint64_t size)
{
	if (st->ppl.carveout_size &&
	    gl2_ppl_ranges_overlap(pa, size, st->ppl.carveout_pa, st->ppl.carveout_size))
		return 0;

	if (st->ppl.meta_size && st->ppl.meta_pa &&
	    gl2_ppl_ranges_overlap(pa, size, st->ppl.meta_pa, st->ppl.meta_size))
		return 0;

	if (gl2_ppl_find_mmio(st, pa, size) != NULL)
		return 0;

	if (!st->ppl.dram_size ||
	    !gl2_ppl_ranges_overlap(pa, size, st->ppl.dram_base, st->ppl.dram_size))
		return 1;

	uint64_t start = pa < st->ppl.dram_base ? st->ppl.dram_base : pa;
	uint64_t end = pa + size;
	uint64_t dram_end = st->ppl.dram_base + st->ppl.dram_size;

	if (end < pa || end > dram_end)
		end = dram_end;
	if (start >= end)
		return 1;

	uint64_t idx_start = (start - st->ppl.dram_base) >> 14;
	uint64_t idx_end = (end - st->ppl.dram_base + GL2_FTPM_PAGE_SIZE - 1ULL) >> 14;

	if (idx_end > st->ppl.max_pages || idx_end > GL2_PPL_MAX_PAGES)
		return 0;

	const uint8_t *tbl = gl2_ppl_tbl_ptr(base, st, (idx_end - 1ULL) >> 1);

	if (!tbl)
		return 0;

	/* Fast path: aligned byte scan */
	if ((idx_start & 1ULL) == 0ULL && (idx_end & 1ULL) == 0ULL) {
		uint64_t bstart = idx_start >> 1;
		uint64_t bend = idx_end >> 1;
		uint8_t acc = 0;

		for (uint64_t b = bstart; b < bend; b++) {
			acc |= tbl[b];
			if (acc)
				return 0;
		}
		return 1;
	}

	for (uint64_t i = idx_start; i < idx_end; i++) {
		uint8_t byte = tbl[i >> 1];
		uint8_t t = (uint8_t)((i & 1ULL) ? (byte >> 4) : (byte & 0x0fU));

		if (t != GL2_PPL_TYPE_NORMAL)
			return 0;
	}
	return 1;
}

/*
 * Validate a candidate 64-bit ARM64 descriptor before writing it into a page
 * table at entry_pa (whose authoritative ownership type is entry_type).
 * May rewrite *val_inout from Slot 3 -> Slot 8 (G:RW, N:RO) for enforcing
 * GL2-mediated MMIO (DART/SART) kernel mappings so EL2 never holds a writable
 * alias while readl() remains native.
 * Caller must hold ppl_read_lock (or ppl_write_lock).
 */
static int gl2_ppl_validate_desc(uintptr_t base,
				 const struct gl2_ftpm_state *st,
				 uint8_t entry_type, uint64_t *val_inout,
				 uint32_t hint_level)
{
	uint64_t val = *val_inout;

	/* Invalid / swap / PROT_NONE descriptors are always safe to write. */
	if (!(val & GL2_PTE_VALID))
		return 0;

	/*
	 * Authoritative page-table level:
	 * Once a page is promoted to PT_L0..PT_L3_{KERN,USER}, NEVER trust
	 * caller hint_level. During bringup (entry_type == NORMAL,
	 * enforcing == 0), use hint_level.
	 */
	uint32_t level;

	if (gl2_ppl_type_is_pt(entry_type))
		level = gl2_ppl_pt_level(entry_type);
	else
		level = hint_level <= 3U ? hint_level : 3U;

	uint64_t dtype = val & GL2_PTE_TYPE_MASK;

	/*
	 * Linux arm64 implements set_pmd_at() and THP atomic PMD updates via
	 * the PTE write/xchg/cmpxchg helpers (hint_level == 3). Before a page
	 * is authoritatively promoted to PT_L0..PT_L3, treat a valid block
	 * descriptor (bits [1:0] == 0b01) arriving with hint_level == 3 as an
	 * L2 block and still enforce full 32 MiB clean-range + SPRR checks.
	 * Once promoted to PT_L3_{KERN,USER}, bits [1:0] == 0b01 is refused.
	 */
	if (!gl2_ppl_type_is_pt(entry_type) && level == 3U && dtype == 1ULL)
		level = 2U;

	/* Case 1: Table descriptor (L0/L1/L2 with bits [1:0] == 0b11) */
	if (level < 3U && dtype == 3ULL) {
		uint64_t child_pa = val & GL2_PTE_ADDR_MASK;
		uint8_t child_type = gl2_ppl_get_type(base, st, child_pa);

		if (child_type == GL2_PPL_TYPE_PRIVATE ||
		    child_type == GL2_PPL_TYPE_RO_VIEW ||
		    child_type == GL2_PPL_TYPE_MAILBOX ||
		    child_type == GL2_PPL_TYPE_S2_PT ||
		    child_type == GL2_PPL_TYPE_RESERVED)
			return -1; /* -EPERM */

		if (gl2_ppl_find_mmio(st, child_pa, GL2_FTPM_PAGE_SIZE) != NULL)
			return -1;

		if (st->ppl.enforcing) {
			/* Child MUST be a promoted PT page strictly deeper than parent */
			if (level == 2U) {
				if (!gl2_ppl_type_is_pt_l3(child_type))
					return -1;
			} else {
				uint8_t expected_child = (uint8_t)(GL2_PPL_TYPE_PT_L0 + level + 1U);

				if (child_type != expected_child)
					return -1;
			}
		}
		return 0;
	}

	/* Case 2: Block descriptor (L1/L2 with bits [1:0] == 0b01) */
	if (level < 3U && dtype == 1ULL) {
		uint32_t slot = gl2_ppl_pte_sprr_slot(val);

		if (gl2_ppl_slot_is_gl2_reserved(slot))
			return -1;

		if (level == 0U)
			return -22; /* L0 blocks do not exist on ARM64 */

		uint64_t bsize = (level == 1U) ? GL2_L1_BLOCK_SIZE : GL2_L2_BLOCK_SIZE;
		uint64_t bpa = (val & GL2_PTE_ADDR_MASK) &
			       ((level == 1U) ? GL2_L1_BLOCK_MASK : GL2_L2_BLOCK_MASK);

		if (!gl2_ppl_block_range_clean(base, st, bpa, bsize))
			return -1;
		return 0;
	}

	/* Case 3: Level-3 leaf page descriptor (bits [1:0] == 0b11) */
	if (level == 3U && dtype == 3ULL) {
		uint32_t slot = gl2_ppl_pte_sprr_slot(val);
		int writable = gl2_ppl_slot_writable(val, slot);
		int exec = gl2_ppl_slot_executable(slot);
		uint64_t pa = val & GL2_PTE_ADDR_MASK;
		const struct gl2_ppl_mmio_range *mmio;
		uint8_t t;

		/* EL2 may NEVER forge GL2-reserved SPRR slots (0, 1, 8). */
		if (gl2_ppl_slot_is_gl2_reserved(slot))
			return -1;

		/*
		 * PT_L3_USER pages hold EL0 user mappings (which run lock-free
		 * under read_lock without a broadcast kernel TLBI). Never allow
		 * a non-user kernel-writable or kernel-executable leaf inside
		 * PT_L3_USER (EL0 execute-only slot 9 / RO slot 11 stay allowed).
		 */
		if (entry_type == GL2_PPL_TYPE_PT_L3_USER &&
		    !(val & GL2_PTE_USER) &&
		    (writable || !(val & GL2_PTE_PXN)))
			return -1;

		mmio = gl2_ppl_find_mmio(st, pa, GL2_FTPM_PAGE_SIZE);
		if (mmio) {
			if (mmio->flags & GL2_PPL_MMIO_FLAG_GL2_MEDIATED) {
				if (exec || (val & GL2_PTE_USER))
					return -1;
				if (st->ppl.enforcing && writable) {
					/*
					 * Transparently enforce hardware Slot 8
					 * (G:RW, N:RO) on any post-lockdown
					 * DART/SART ioremap() so EL2 readl()
					 * works natively while direct writel()
					 * faults in silicon.
					 */
					*val_inout = (val & ~(GL2_PTE_USER | GL2_PTE_WRITE |
							      GL2_PTE_PXN | GL2_PTE_UXN)) |
						     GL2_PTE_RDONLY;
				}
				return 0;
			}
			if (mmio->flags & GL2_PPL_MMIO_FLAG_DMA_GUARD) {
				/*
				 * DMA-engine / SEP / GPU MMIO windows: permit normal
				 * kernel device mappings while strictly forbidding
				 * EL0 (user) or executable mappings.
				 */
				if (exec || (val & GL2_PTE_USER))
					return -1;
				return 0;
			}
			if (writable || exec || !(mmio->flags & GL2_PPL_MMIO_FLAG_ALLOW_RO))
				return -1;
			return 0;
		}

		t = gl2_ppl_get_type(base, st, pa);
		switch (t) {
		case GL2_PPL_TYPE_NORMAL:
			return 0;
		case GL2_PPL_TYPE_MAILBOX:
			return exec ? -1 : 0;
		case GL2_PPL_TYPE_PT_L0:
		case GL2_PPL_TYPE_PT_L1:
		case GL2_PPL_TYPE_PT_L2:
		case GL2_PPL_TYPE_PT_L3_KERN:
		case GL2_PPL_TYPE_PT_L3_USER:
		case GL2_PPL_TYPE_S2_PT:
		case GL2_PPL_TYPE_RO_VIEW:
			/* Read-only, non-executable aliases of PT pages / RO_VIEW are allowed. */
			return (writable || exec) ? -1 : 0;
		case GL2_PPL_TYPE_PRIVATE:
		case GL2_PPL_TYPE_RESERVED:
		default:
			return -1;
		}
	}

	/* Malformed descriptor encoding (e.g. L3 with bits [1:0] == 0b01) */
	return -22;
}

static int gl2_ppl_check_entry_target(uintptr_t base,
				      const struct gl2_ftpm_state *st,
				      uint64_t entry_va,
				      uint64_t *entry_pa_out,
				      uint8_t *entry_type_out)
{
	if ((entry_va & 7ULL) != 0ULL)
		return -22; /* -EINVAL */
#ifndef GL2_FTPM_HOST_TEST
	/* Reject non-kernel (TTBR0) addresses. */
	if (entry_va < 0xffff000000000000ULL)
		return -14; /* -EFAULT */
#endif
	uint64_t pa = 0;
	int rc = gl2_ppl_va_to_pa(entry_va, 1, &pa);

	if (rc != 0)
		return rc;

	/*
	 * Unconditional anti-confused-deputy guard: NEVER allow Stage-1 PTE
	 * ops to write into GL2 PRIVATE/RO_VIEW/MAILBOX/RESERVED/S2_PT or
	 * protected MMIO, even while enforcing == 0 during bringup.
	 */
	if (gl2_ppl_find_mmio(st, pa, 8ULL) != NULL)
		return -1;

	uint8_t etype = gl2_ppl_get_type(base, st, pa);

	if (etype == GL2_PPL_TYPE_PRIVATE ||
	    etype == GL2_PPL_TYPE_RO_VIEW ||
	    etype == GL2_PPL_TYPE_MAILBOX ||
	    etype == GL2_PPL_TYPE_S2_PT ||
	    etype == GL2_PPL_TYPE_RESERVED)
		return -1;

	if (st->ppl.enforcing && !gl2_ppl_type_is_pt(etype))
		return -1;

	*entry_pa_out = pa;
	*entry_type_out = etype;
	return 0;
}

static inline int gl2_ppl_l3_leaf_writable(uint64_t val)
{
	return ((val & GL2_PTE_TYPE_MASK) == 3ULL) &&
	       gl2_ppl_slot_writable(val, gl2_ppl_pte_sprr_slot(val));
}

static int64_t gl2_ppl_op_write_pte(uintptr_t base, struct gl2_ftpm_state *st,
				    struct gl2_ftpm_ro_view *ro, uint32_t slot,
				    uint64_t entry_va, uint64_t new_val,
				    uint64_t level_hint)
{
	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	int rc;

	/*
	 * Parallel lock-free fast path for promoted user L3 page tables:
	 * Under read_lock, no kernel VA remap, PT_PROMOTE, or PT_DEMOTE can
	 * run concurrently (all take write_lock). Incrementing new_pa WRC
	 * before atomic xchg guarantees zero WRC underflow across concurrent
	 * cores updating the same PTE, with zero broadcast TLBI.
	 */
	gl2_ppl_read_lock(st, slot);
	rc = gl2_ppl_check_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0 && entry_type == GL2_PPL_TYPE_PT_L3_USER) {
		rc = gl2_ppl_validate_desc(base, st, entry_type, &new_val, 3U);
		if (rc == 0) {
			int new_w = gl2_ppl_l3_leaf_writable(new_val);
			uint64_t new_pa = new_val & GL2_PTE_ADDR_MASK;

			if (new_w)
				gl2_ppl_l3_wrc_inc(base, st, new_pa);
			uint64_t prev = gl2_ppl_xchg_u64(
				(volatile uint64_t *)(uintptr_t)entry_va, new_val);

			if (gl2_ppl_l3_leaf_writable(prev))
				gl2_ppl_l3_wrc_dec(base, st, prev & GL2_PTE_ADDR_MASK);
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_writes);
		} else {
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		}
		gl2_ppl_read_unlock(st, slot);
		return rc;
	}
	gl2_ppl_read_unlock(st, slot);
	if (rc != 0) {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		return rc;
	}

	gl2_ppl_write_lock(st, slot);
	rc = gl2_ppl_check_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0)
		rc = gl2_ppl_validate_desc(base, st, entry_type, &new_val,
					   (uint32_t)level_hint);
	if (rc == 0) {
		uint64_t prev = gl2_ppl_xchg_u64((volatile uint64_t *)(uintptr_t)entry_va,
						 new_val);

		gl2_ppl_wrc_account(base, st, entry_type, prev, new_val);
		gl2_ppl_maybe_tlbi_pt_remap(base, st, entry_type, prev, new_val);
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_writes);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
	}
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

static inline uint64_t gl2_ppl_cmpxchg_u64(volatile uint64_t *p,
					   uint64_t old_val, uint64_t new_val)
{
	uint64_t prev = 0;
#ifdef GL2_FTPM_HOST_TEST
	prev = *p;
	if (prev == old_val)
		*p = new_val;
#else
	uint32_t status;

	asm volatile(
		"1: ldxr  %0, [%2]\n"
		"   cmp   %0, %3\n"
		"   b.ne  2f\n"
		"   stxr  %w1, %4, [%2]\n"
		"   cbnz  %w1, 1b\n"
		"   b     3f\n"
		"2: clrex\n"
		"3:\n"
		: "=&r"(prev), "=&r"(status)
		: "r"(p), "r"(old_val), "r"(new_val)
		: "memory", "cc");
#endif
	return prev;
}

static int64_t gl2_ppl_op_cmpxchg_pte(uintptr_t base, struct gl2_ftpm_state *st,
				      struct gl2_ftpm_ro_view *ro, uint32_t slot,
				      uint64_t entry_va, uint64_t old_val,
				      uint64_t new_val, uint64_t *out_x1)
{
	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	uint64_t prev = 0;
	int rc;

	gl2_ppl_read_lock(st, slot);
	rc = gl2_ppl_check_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0 && entry_type == GL2_PPL_TYPE_PT_L3_USER) {
		rc = gl2_ppl_validate_desc(base, st, entry_type, &new_val, 3U);
		if (rc == 0) {
			int new_w = gl2_ppl_l3_leaf_writable(new_val);
			uint64_t new_pa = new_val & GL2_PTE_ADDR_MASK;

			if (new_w)
				gl2_ppl_l3_wrc_inc(base, st, new_pa);
			prev = gl2_ppl_cmpxchg_u64(
				(volatile uint64_t *)(uintptr_t)entry_va,
				old_val, new_val);
			if (prev == old_val) {
				if (gl2_ppl_l3_leaf_writable(prev))
					gl2_ppl_l3_wrc_dec(base, st, prev & GL2_PTE_ADDR_MASK);
			} else if (new_w) {
				gl2_ppl_l3_wrc_dec(base, st, new_pa);
			}
			*out_x1 = prev;
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_writes);
		} else {
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		}
		gl2_ppl_read_unlock(st, slot);
		return rc;
	}
	gl2_ppl_read_unlock(st, slot);
	if (rc != 0) {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		return rc;
	}

	gl2_ppl_write_lock(st, slot);
	rc = gl2_ppl_check_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0)
		rc = gl2_ppl_validate_desc(base, st, entry_type, &new_val, 3U);
	if (rc == 0) {
		prev = gl2_ppl_cmpxchg_u64((volatile uint64_t *)(uintptr_t)entry_va,
					   old_val, new_val);
		if (prev == old_val) {
			gl2_ppl_wrc_account(base, st, entry_type, prev, new_val);
			gl2_ppl_maybe_tlbi_pt_remap(base, st, entry_type, prev, new_val);
		}
		*out_x1 = prev;
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_writes);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
	}
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_xchg_pte(uintptr_t base, struct gl2_ftpm_state *st,
				   struct gl2_ftpm_ro_view *ro, uint32_t slot,
				   uint64_t entry_va, uint64_t new_val,
				   uint64_t *out_x1)
{
	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	uint64_t prev = 0;
	int rc;

	gl2_ppl_read_lock(st, slot);
	rc = gl2_ppl_check_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0 && entry_type == GL2_PPL_TYPE_PT_L3_USER) {
		rc = gl2_ppl_validate_desc(base, st, entry_type, &new_val, 3U);
		if (rc == 0) {
			int new_w = gl2_ppl_l3_leaf_writable(new_val);
			uint64_t new_pa = new_val & GL2_PTE_ADDR_MASK;

			if (new_w)
				gl2_ppl_l3_wrc_inc(base, st, new_pa);
			prev = gl2_ppl_xchg_u64(
				(volatile uint64_t *)(uintptr_t)entry_va, new_val);
			if (gl2_ppl_l3_leaf_writable(prev))
				gl2_ppl_l3_wrc_dec(base, st, prev & GL2_PTE_ADDR_MASK);
			*out_x1 = prev;
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_writes);
		} else {
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		}
		gl2_ppl_read_unlock(st, slot);
		return rc;
	}
	gl2_ppl_read_unlock(st, slot);
	if (rc != 0) {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		return rc;
	}

	gl2_ppl_write_lock(st, slot);
	rc = gl2_ppl_check_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0)
		rc = gl2_ppl_validate_desc(base, st, entry_type, &new_val, 3U);
	if (rc == 0) {
		prev = gl2_ppl_xchg_u64((volatile uint64_t *)(uintptr_t)entry_va,
					new_val);
		gl2_ppl_wrc_account(base, st, entry_type, prev, new_val);
		gl2_ppl_maybe_tlbi_pt_remap(base, st, entry_type, prev, new_val);
		*out_x1 = prev;
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_writes);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
	}
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

/*
 * Promote a 16 KiB DRAM page from NORMAL -> PT_L{0..3}_{KERN,USER} or S2_PT
 * and convert its linear-map leaf PTE from Slot 3 (N:RW) to Slot 8 (G:RW, N:RO)
 * + TLBI.
 */
static int64_t gl2_ppl_op_pt_promote(uintptr_t base, struct gl2_ftpm_state *st,
				     struct gl2_ftpm_ro_view *ro, uint32_t slot,
				     uint64_t linear_va, uint64_t linear_pte_va,
				     uint64_t pt_type_u64)
{
	uint8_t pt_type = (uint8_t)pt_type_u64;
	uint64_t page_pa = 0, pte_pa = 0;
	uint8_t pte_page_type = 0;
	int rc;

	if (!gl2_ppl_type_is_any_pt(pt_type))
		return -22;
	if ((linear_va & (GL2_FTPM_PAGE_SIZE - 1ULL)) != 0ULL)
		return -22;
#ifndef GL2_FTPM_HOST_TEST
	if (linear_va < 0xffff000000000000ULL)
		return -14;
#endif

	gl2_ppl_write_lock(st, slot);

	rc = gl2_ppl_va_to_pa(linear_va, 0, &page_pa);
	if (rc != 0)
		goto out;
	if ((page_pa & (GL2_FTPM_PAGE_SIZE - 1ULL)) != 0ULL) {
		rc = -22;
		goto out;
	}

	/* Target page MUST currently be NORMAL DRAM inside PPL_TABLE bounds */
	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, page_pa, &idx) != 0) {
		rc = -34;
		goto out;
	}
	if (gl2_ppl_get_type(base, st, page_pa) != GL2_PPL_TYPE_NORMAL) {
		rc = -16; /* -EBUSY */
		goto out;
	}

	/* Verify linear_pte_va is safe to write and maps page_pa as an L3 leaf */
	rc = gl2_ppl_check_entry_target(base, st, linear_pte_va, &pte_pa, &pte_page_type);
	if (rc != 0)
		goto out;
	if (st->ppl.enforcing && pte_page_type != GL2_PPL_TYPE_PT_L3_KERN) {
		rc = -1;
		goto out;
	}

	volatile uint64_t *ptep = (volatile uint64_t *)(uintptr_t)linear_pte_va;
	uint64_t cur = *ptep;

	if ((cur & GL2_PTE_TYPE_MASK) != 3ULL ||
	    (cur & GL2_PTE_ADDR_MASK) != page_pa) {
		rc = -22;
		goto out;
	}

	/*
	 * Refuse promotion if any writable alias (other than the single linear
	 * leaf being converted here) or covering L1/L2 writable block exists.
	 * Before enforcing == 1, pages already marked RO by early boot (e.g.
	 * swapper_pg_dir / reserved_pg_dir via mark_rodata_ro()) still carry
	 * their initial zero-biased WRC count of 1 until converted to Slot 8.
	 */
	uint32_t expected_wrc =
		gl2_ppl_slot_writable(cur, gl2_ppl_pte_sprr_slot(cur)) ? 1U : 0U;
	uint32_t cur_wrc = 0U;

	if (gl2_ppl_l3_wrc_get(base, st, idx, &cur_wrc) != 0 ||
	    (cur_wrc != expected_wrc &&
	     !(!st->ppl.enforcing && expected_wrc == 0U && cur_wrc == 1U)) ||
	    gl2_ppl_block_wrc_nonzero(base, st, idx)) {
		rc = -16; /* -EBUSY */
		goto out;
	}

	/*
	 * Convert linear-map PTE to SPRR Slot 8 (G:RW, N:RO):
	 *   AP[2] (PTE_RDONLY) = 1, AP[1] (PTE_USER) = 0,
	 *   UXN = 0, PXN = 0, DBM (PTE_WRITE) = 0.
	 */
	uint64_t slot8 = (cur & ~(GL2_PTE_USER | GL2_PTE_WRITE | GL2_PTE_PXN | GL2_PTE_UXN)) |
			 GL2_PTE_RDONLY;

	rc = gl2_ppl_set_type(base, st, page_pa, pt_type);
	if (rc != 0)
		goto out;

	*ptep = slot8;
	gl2_ppl_l3_wrc_set_raw(base, st, idx, GL2_PPL_WRC_ZERO);
	gl2_ppl_tlbi_va(linear_va);
#ifndef GL2_FTPM_HOST_TEST
	if (!st->ppl.has_linear_va_offset) {
		st->ppl.linear_va_offset = linear_va - page_pa;
		st->ppl.has_linear_va_offset = 1U;
	}
#endif
	if (pt_type == GL2_PPL_TYPE_S2_PT) {
		st->ppl.s2_pt_pages++;
		ro->ppl_s2_pt_pages = st->ppl.s2_pt_pages;
	} else {
		st->ppl.pt_pages++;
		ro->ppl_pt_pages = st->ppl.pt_pages;
	}
	rc = 0;

out:
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

/*
 * Demote an empty (all-zero) 16 KiB page-table page back to NORMAL DRAM and
 * restore its linear-map leaf PTE from Slot 8 (G:RW, N:RO) to Slot 3 (N:RW).
 */
static int64_t gl2_ppl_op_pt_demote(uintptr_t base, struct gl2_ftpm_state *st,
				    struct gl2_ftpm_ro_view *ro, uint32_t slot,
				    uint64_t linear_va, uint64_t linear_pte_va)
{
	uint64_t page_pa = 0, pte_pa = 0;
	uint8_t pte_page_type = 0, cur_type = 0;
	int rc;

	if ((linear_va & (GL2_FTPM_PAGE_SIZE - 1ULL)) != 0ULL)
		return -22;
#ifndef GL2_FTPM_HOST_TEST
	if (linear_va < 0xffff000000000000ULL)
		return -14;
#endif

	gl2_ppl_write_lock(st, slot);

	rc = gl2_ppl_va_to_pa(linear_va, 0, &page_pa);
	if (rc != 0)
		goto out;
	cur_type = gl2_ppl_get_type(base, st, page_pa);
	if (!gl2_ppl_type_is_any_pt(cur_type)) {
		rc = -22;
		goto out;
	}

	rc = gl2_ppl_check_entry_target(base, st, linear_pte_va, &pte_pa, &pte_page_type);
	if (rc != 0)
		goto out;
	if (st->ppl.enforcing && pte_page_type != GL2_PPL_TYPE_PT_L3_KERN) {
		rc = -1;
		goto out;
	}

	volatile uint64_t *ptep = (volatile uint64_t *)(uintptr_t)linear_pte_va;
	uint64_t cur = *ptep;

	if ((cur & GL2_PTE_TYPE_MASK) != 3ULL ||
	    (cur & GL2_PTE_ADDR_MASK) != page_pa ||
	    gl2_ppl_pte_sprr_slot(cur) != 8U) {
		rc = -22;
		goto out;
	}

	/* Require the entire 16 KiB page-table page to be empty before demoting. */
	const volatile uint64_t *entries = (const volatile uint64_t *)(uintptr_t)linear_va;
	uint64_t acc = 0;

	for (size_t i = 0; i < GL2_FTPM_PAGE_SIZE / sizeof(uint64_t); i++) {
		acc |= entries[i];
		if (acc) {
			rc = -16; /* -EBUSY: live descriptors remain */
			goto out;
		}
	}

	/* Restore SPRR Slot 3 (G:RW, N:RW): AP[2]=0, AP[1]=0, UXN=1, PXN=1, DBM=1 */
	uint64_t slot3 = (cur & ~(GL2_PTE_RDONLY | GL2_PTE_USER)) |
			 GL2_PTE_PXN | GL2_PTE_UXN | GL2_PTE_WRITE;

	rc = gl2_ppl_set_type(base, st, page_pa, GL2_PPL_TYPE_NORMAL);
	if (rc != 0)
		goto out;

	uint64_t dem_idx = 0;

	if (gl2_ppl_pa_to_idx(st, page_pa, &dem_idx) == 0)
		gl2_ppl_l3_wrc_set_raw(base, st, dem_idx, 0U); /* raw 0 == count 1 */

	*ptep = slot3;
	gl2_ppl_tlbi_va(linear_va);
	if (cur_type == GL2_PPL_TYPE_S2_PT) {
		if (st->ppl.s2_pt_pages > 0)
			st->ppl.s2_pt_pages--;
		ro->ppl_s2_pt_pages = st->ppl.s2_pt_pages;
	} else {
		if (st->ppl.pt_pages > 0)
			st->ppl.pt_pages--;
		ro->ppl_pt_pages = st->ppl.pt_pages;
	}
	rc = 0;

out:
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_register_mmio(struct gl2_ftpm_state *st,
					struct gl2_ftpm_ro_view *ro,
					uint32_t slot, uint64_t pa_base,
					uint64_t size, uint64_t kind_flags)
{
	uint32_t kind = (uint32_t)(kind_flags & 0xffffU);
	uint32_t flags = (uint32_t)((kind_flags >> 16) & 0xffffU);
	int rc = 0;

	if (!size || (pa_base & (GL2_FTPM_PAGE_SIZE - 1ULL)) != 0ULL ||
	    (size & (GL2_FTPM_PAGE_SIZE - 1ULL)) != 0ULL ||
	    pa_base > UINT64_MAX - size ||
	    kind < GL2_PPL_MMIO_KIND_DART || kind > GL2_PPL_MMIO_KIND_GPU_UAT)
		return -22;

	gl2_ppl_write_lock(st, slot);
	for (uint32_t i = 0; i < st->ppl.mmio_count && i < GL2_PPL_MAX_MMIO; i++) {
		if (st->ppl.mmio[i].base == pa_base && st->ppl.mmio[i].size == size) {
			/* Idempotent re-registration */
			st->ppl.mmio[i].kind = kind;
			st->ppl.mmio[i].flags = flags;
			goto out;
		}
	}
	if (st->ppl.mmio_count >= GL2_PPL_MAX_MMIO) {
		rc = -28; /* -ENOSPC */
		goto out;
	}
	struct gl2_ppl_mmio_range *r = &st->ppl.mmio[st->ppl.mmio_count++];

	r->base = pa_base;
	r->size = size;
	r->kind = kind;
	r->flags = flags;
	ro->ppl_mmio_count = st->ppl.mmio_count;

out:
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

/*
 * Authoritatively rebuild exact L3/L2/L1 writable-mapping refcounts from all
 * promoted Slot-8 page tables right before latching enforcing == 1, capturing
 * every pre-lockdown vmalloc/kimage/vmap alias so later vfree() decrements back
 * to WRC == 1 instead of underflowing to 0 and breaking PT_PROMOTE on reuse.
 */
static void gl2_ppl_rebuild_wrc(uintptr_t base, struct gl2_ftpm_state *st)
{
	if (!st->ppl.has_linear_va_offset || !st->ppl.max_pages)
		return;

	uint32_t l2_len = 0U;
	uint16_t *l2 = gl2_ppl_l2_wrc_ptr(base, st, &l2_len);

	for (uint64_t i = 0; i < st->ppl.max_pages; i++)
		gl2_ppl_l3_wrc_set_raw(base, st, i, GL2_PPL_WRC_ZERO);
	if (l2) {
		for (uint32_t i = 0; i < l2_len; i++)
			l2[i] = 0U;
	}
	for (uint32_t i = 0; i < GL2_PPL_L1_WRC_COUNT; i++)
		st->ppl.l1_wrc[i] = 0U;

	for (uint64_t idx = 0; idx < st->ppl.max_pages; idx++) {
		uint64_t pt_pa = st->ppl.dram_base + (idx << 14);
		uint8_t t = gl2_ppl_get_type(base, st, pt_pa);

		if (t != GL2_PPL_TYPE_PT_L1 &&
		    t != GL2_PPL_TYPE_PT_L2 &&
		    t != GL2_PPL_TYPE_PT_L3_KERN &&
		    t != GL2_PPL_TYPE_PT_L3_USER)
			continue;

		uint64_t pt_va = pt_pa + st->ppl.linear_va_offset;
		uint64_t chk_pa = 0;

		if (gl2_ppl_va_to_pa(pt_va, 0, &chk_pa) != 0 || chk_pa != pt_pa)
			continue;

		const volatile uint64_t *entries =
			(const volatile uint64_t *)(uintptr_t)pt_va;

		for (size_t j = 0; j < GL2_FTPM_PAGE_SIZE / sizeof(uint64_t); j++) {
			uint64_t e = entries[j];

			if (e & GL2_PTE_VALID)
				gl2_ppl_wrc_account(base, st, t, 0ULL, e);
		}
	}
}

static int64_t gl2_ppl_op_set_enforce(uintptr_t base,
				      struct gl2_ftpm_state *st,
				      struct gl2_ftpm_ro_view *ro,
				      uint32_t slot, uint64_t enable)
{
	if (enable != 1ULL)
		return -22;

	gl2_ppl_write_lock(st, slot);
	if (!st->ppl.enforcing)
		gl2_ppl_rebuild_wrc(base, st);
	st->ppl.enforcing = 1U;
	ro->ppl_enforcing = 1U;
	gl2_ppl_write_unlock(st, slot);
	return 0;
}

static int64_t gl2_ppl_op_lock_gxf(struct gl2_ftpm_state *st,
				   struct gl2_ftpm_ro_view *ro,
				   uint32_t slot, uint64_t mask,
				   uint64_t *out_x1)
{
	if (!(mask & 1ULL) || (mask & ~GL2_GXF_CONFIG_VALID) != 0ULL)
		return -22;

	uint64_t rb = mask;
#ifndef GL2_FTPM_HOST_TEST
	uint64_t cur = 0;

	asm volatile("mrs %0, s3_6_c15_c1_2" : "=r"(cur));
	/* Bit 5 (0x20) is write-once sticky even in GL2: stay idempotent if already locked. */
	if ((cur & 0x20ULL) || (cur & mask) == mask) {
		rb = cur;
	} else {
		cur |= mask;
		asm volatile("msr s3_6_c15_c1_2, %0\nisb\n" :: "r"(cur) : "memory");
		asm volatile("mrs %0, s3_6_c15_c1_2" : "=r"(rb));
	}
#endif
	gl2_ppl_write_lock(st, slot);
	st->ppl.gxf_lock_val = rb;
	st->ppl.gxf_locked = (rb & ~1ULL) ? 1U : 0U;
	ro->ppl_gxf_config = rb;
	ro->ppl_gxf_locked = st->ppl.gxf_locked;
	gl2_ppl_write_unlock(st, slot);

	*out_x1 = rb;
	return 0;
}

static int64_t gl2_ppl_op_lock_vmsa(struct gl2_ftpm_state *st,
				    struct gl2_ftpm_ro_view *ro,
				    uint32_t slot, uint64_t mask,
				    uint64_t *out_x1)
{
	if (!mask || (mask & ~GL2_VMSA_LOCK_VALID) != 0ULL)
		return -22;

	uint64_t rb = mask;
#ifndef GL2_FTPM_HOST_TEST
	uint64_t cur = 0;

	asm volatile("mrs %0, s3_4_c15_c1_2" : "=r"(cur));
	cur |= mask;
	asm volatile("msr s3_4_c15_c1_2, %0\nisb\n" :: "r"(cur) : "memory");
	asm volatile("mrs %0, s3_4_c15_c1_2" : "=r"(rb));
#endif
	gl2_ppl_write_lock(st, slot);
	st->ppl.vmsa_lock_val = rb;
	st->ppl.vmsa_locked = rb ? 1U : 0U;
	ro->ppl_vmsa_lock = rb;
	ro->ppl_vmsa_locked = st->ppl.vmsa_locked;
	gl2_ppl_write_unlock(st, slot);

	*out_x1 = rb;
	return 0;
}

static int64_t gl2_ppl_op_set_ttbr0(uintptr_t base, struct gl2_ftpm_state *st,
				    uint32_t slot, uint64_t ttbr0,
				    uint64_t *out_x1)
{
	uint64_t pgd_pa = ttbr0 & GL2_PTE_ADDR_MASK;
	int rc = 0;

	gl2_ppl_read_lock(st, slot);
	if (gl2_ppl_find_mmio(st, pgd_pa, GL2_FTPM_PAGE_SIZE) != NULL) {
		rc = -1;
	} else {
		uint8_t t = gl2_ppl_get_type(base, st, pgd_pa);

		if (t == GL2_PPL_TYPE_PRIVATE || t == GL2_PPL_TYPE_RO_VIEW ||
		    t == GL2_PPL_TYPE_MAILBOX || t == GL2_PPL_TYPE_RESERVED)
			rc = -1;
		else if (st->ppl.enforcing &&
			 t != GL2_PPL_TYPE_PT_L0 && t != GL2_PPL_TYPE_PT_L1)
			rc = -1;
	}
	if (rc == 0) {
		uint64_t rb = ttbr0;
#ifndef GL2_FTPM_HOST_TEST
		asm volatile("msr ttbr0_el1, %0\nisb\n" :: "r"(ttbr0) : "memory");
		asm volatile("mrs %0, ttbr0_el1" : "=r"(rb));
#endif
		*out_x1 = rb;
	}
	gl2_ppl_read_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_set_ttbr1(uint64_t ttbr1, uint64_t *out_x1)
{
	uint64_t rb = ttbr1;
#ifndef GL2_FTPM_HOST_TEST
	uint64_t cur = 0;

	asm volatile("mrs %0, ttbr1_el1" : "=r"(cur));
	/* Only allow changing ASID[63:48]; kernel BADDR[47:0] is immutable. */
	if ((ttbr1 & 0x0000ffffffffffffULL) != (cur & 0x0000ffffffffffffULL))
		return -1;
	asm volatile("msr ttbr1_el1, %0\nisb\n" :: "r"(ttbr1) : "memory");
	asm volatile("mrs %0, ttbr1_el1" : "=r"(rb));
#endif
	*out_x1 = rb;
	return 0;
}

static int64_t gl2_ppl_op_write_hcr(uint64_t hcr)
{
	/* Never allow leaving VHE host mode. */
	if (!(hcr & GL2_HCR_E2H))
		return -1;
#ifndef GL2_FTPM_HOST_TEST
	asm volatile("dsb nsh\nmsr hcr_el2, %0\nisb\n" :: "r"(hcr) : "memory");
#endif
	return 0;
}

static int64_t gl2_ppl_op_set_tcr(uint64_t clear_mask, uint64_t set_val,
				  uint64_t *out_x1)
{
	if ((clear_mask & ~GL2_TCR_ALLOWED_MASK) != 0ULL ||
	    (set_val & ~GL2_TCR_ALLOWED_MASK) != 0ULL)
		return -1; /* -EPERM */

	uint64_t rb = set_val;
#ifndef GL2_FTPM_HOST_TEST
	uint64_t cur = 0, next;

	asm volatile("mrs %0, tcr_el1" : "=r"(cur));
	next = (cur & ~clear_mask) | set_val;
	if (next != cur) {
		asm volatile("msr tcr_el1, %0\nisb\n" :: "r"(next) : "memory");
		asm volatile("mrs %0, tcr_el1" : "=r"(rb));
	} else {
		rb = cur;
	}
#endif
	*out_x1 = rb;
	return 0;
}

static int64_t gl2_ppl_op_set_sctlr(uint64_t clear_mask, uint64_t set_val,
				    uint64_t *out_x1)
{
	if ((clear_mask & ~GL2_SCTLR_ALLOWED_MASK) != 0ULL ||
	    (set_val & ~GL2_SCTLR_ALLOWED_MASK) != 0ULL)
		return -1; /* -EPERM */

	uint64_t rb = set_val;
#ifndef GL2_FTPM_HOST_TEST
	uint64_t cur = 0, next;

	asm volatile("mrs %0, sctlr_el1" : "=r"(cur));
	next = (cur & ~clear_mask) | set_val;
	if (next != cur) {
		asm volatile("msr sctlr_el1, %0\nisb\n" :: "r"(next) : "memory");
		asm volatile("mrs %0, sctlr_el1" : "=r"(rb));
	} else {
		rb = cur;
	}
#endif
	*out_x1 = rb;
	return 0;
}

static int gl2_ppl_validate_ttbr0_locked(uintptr_t base,
					 const struct gl2_ftpm_state *st,
					 uint64_t ttbr0, int allow_reserved)
{
	uint64_t pgd_pa = ttbr0 & GL2_PTE_ADDR_MASK;

	if (gl2_ppl_find_mmio(st, pgd_pa, GL2_FTPM_PAGE_SIZE) != NULL)
		return -1;

	uint8_t t = gl2_ppl_get_type(base, st, pgd_pa);

	if (t == GL2_PPL_TYPE_PRIVATE || t == GL2_PPL_TYPE_RO_VIEW ||
	    t == GL2_PPL_TYPE_MAILBOX || t == GL2_PPL_TYPE_RESERVED)
		return -1;

	if (st->ppl.enforcing && !allow_reserved &&
	    t != GL2_PPL_TYPE_PT_L0 && t != GL2_PPL_TYPE_PT_L1)
		return -1;

	return 0;
}

static int64_t gl2_ppl_op_switch_mm(uintptr_t base, struct gl2_ftpm_state *st,
				    uint32_t slot, uint64_t reserved_ttbr0,
				    uint64_t new_ttbr0, uint64_t tg0_or_keep)
{
	int rc;

	if (tg0_or_keep != GL2_PPL_SWITCH_MM_KEEP_TG0 &&
	    (tg0_or_keep & ~GL2_TCR_TG0_MASK) != 0ULL)
		return -1; /* -EPERM */

	gl2_ppl_read_lock(st, slot);
	rc = gl2_ppl_validate_ttbr0_locked(base, st, reserved_ttbr0, 1);
	if (rc == 0) {
		int is_same_res = ((new_ttbr0 & GL2_PTE_ADDR_MASK) ==
				   (reserved_ttbr0 & GL2_PTE_ADDR_MASK));

		rc = gl2_ppl_validate_ttbr0_locked(base, st, new_ttbr0, is_same_res);
	}
	if (rc == 0) {
#ifndef GL2_FTPM_HOST_TEST
		asm volatile("msr ttbr0_el1, %0" :: "r"(reserved_ttbr0) : "memory");
		if (tg0_or_keep != GL2_PPL_SWITCH_MM_KEEP_TG0) {
			uint64_t tcr = 0;

			asm volatile("mrs %0, tcr_el1" : "=r"(tcr));
			if ((tcr & GL2_TCR_TG0_MASK) != tg0_or_keep) {
				tcr = (tcr & ~GL2_TCR_TG0_MASK) | tg0_or_keep;
				asm volatile(
					"isb\n"
					"msr tcr_el1, %0\n"
					"isb\n"
					"tlbi vmalle1\n"
					"dsb nsh\n"
					"isb\n"
					:: "r"(tcr) : "memory");
			}
		}
		asm volatile("msr ttbr0_el1, %0\nisb\n" :: "r"(new_ttbr0) : "memory");
#endif
	}
	gl2_ppl_read_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_dma_check_pa(uintptr_t base,
				       struct gl2_ftpm_state *st,
				       uint32_t slot, uint64_t pa,
				       uint64_t size)
{
	int clean;

	if (!size || pa > UINT64_MAX - size)
		return -1; /* -EPERM */

	gl2_ppl_read_lock(st, slot);
	clean = gl2_ppl_block_range_clean(base, st, pa, size);
	gl2_ppl_read_unlock(st, slot);
	return clean ? 0 : -1;
}

static int64_t gl2_ppl_op_load_stage2(uintptr_t base,
				      struct gl2_ftpm_state *st,
				      uint32_t slot, uint64_t vtcr,
				      uint64_t vttbr)
{
	uint64_t pgd_pa = vttbr & GL2_PTE_ADDR_MASK;
	int rc = 0;

	if (pgd_pa) {
		gl2_ppl_read_lock(st, slot);
		if (gl2_ppl_find_mmio(st, pgd_pa, GL2_FTPM_PAGE_SIZE) != NULL) {
			rc = -1;
		} else {
			uint8_t t = gl2_ppl_get_type(base, st, pgd_pa);

			if (t == GL2_PPL_TYPE_PRIVATE ||
			    t == GL2_PPL_TYPE_RO_VIEW ||
			    t == GL2_PPL_TYPE_MAILBOX ||
			    t == GL2_PPL_TYPE_RESERVED)
				rc = -1;
			else if (st->ppl.enforcing && t != GL2_PPL_TYPE_S2_PT)
				rc = -1;
		}
		gl2_ppl_read_unlock(st, slot);
		if (rc != 0)
			return rc;
	}

#ifndef GL2_FTPM_HOST_TEST
	asm volatile(
		"msr vtcr_el2, %0\n"
		"msr vttbr_el2, %1\n"
		"isb\n"
		:: "r"(vtcr), "r"(vttbr) : "memory");
#else
	(void)vtcr;
#endif
	return 0;
}

static int gl2_ppl_check_s2_entry_target(uintptr_t base,
					 const struct gl2_ftpm_state *st,
					 uint64_t entry_va,
					 uint64_t *entry_pa_out,
					 uint8_t *entry_type_out)
{
	if ((entry_va & 7ULL) != 0ULL)
		return -22;
#ifndef GL2_FTPM_HOST_TEST
	if (entry_va < 0xffff000000000000ULL)
		return -14;
#endif
	uint64_t pa = 0;
	int rc = gl2_ppl_va_to_pa(entry_va, 1, &pa);

	if (rc != 0)
		return rc;

	if (gl2_ppl_find_mmio(st, pa, 8ULL) != NULL)
		return -1;

	uint8_t etype = gl2_ppl_get_type(base, st, pa);

	if (etype == GL2_PPL_TYPE_PRIVATE ||
	    etype == GL2_PPL_TYPE_RO_VIEW ||
	    etype == GL2_PPL_TYPE_MAILBOX ||
	    etype == GL2_PPL_TYPE_RESERVED ||
	    gl2_ppl_type_is_pt(etype))
		return -1;

	if (st->ppl.enforcing && etype != GL2_PPL_TYPE_S2_PT)
		return -1;

	*entry_pa_out = pa;
	*entry_type_out = etype;
	return 0;
}

static int gl2_ppl_validate_s2_desc(uintptr_t base,
				    const struct gl2_ftpm_state *st,
				    uint64_t val, uint32_t level)
{
	if (!(val & GL2_PTE_VALID))
		return 0;
	if (level > 3U)
		return -22;

	uint64_t dtype = val & GL2_PTE_TYPE_MASK;

	/* Stage-2 Table descriptor (L0/L1/L2, bits [1:0] == 0b11) */
	if (level < 3U && dtype == 3ULL) {
		uint64_t child_pa = val & GL2_PTE_ADDR_MASK;
		uint8_t child_type = gl2_ppl_get_type(base, st, child_pa);

		if (gl2_ppl_find_mmio(st, child_pa, GL2_FTPM_PAGE_SIZE) != NULL)
			return -1;
		if (child_type == GL2_PPL_TYPE_PRIVATE ||
		    child_type == GL2_PPL_TYPE_RO_VIEW ||
		    child_type == GL2_PPL_TYPE_MAILBOX ||
		    child_type == GL2_PPL_TYPE_RESERVED ||
		    gl2_ppl_type_is_pt(child_type))
			return -1;
		if (st->ppl.enforcing && child_type != GL2_PPL_TYPE_S2_PT)
			return -1;
		return 0;
	}

	/* Stage-2 Block descriptor (L1/L2, bits [1:0] == 0b01) */
	if ((level == 1U || level == 2U) && dtype == 1ULL) {
		uint64_t bsize = (level == 1U) ? GL2_L1_BLOCK_SIZE : GL2_L2_BLOCK_SIZE;
		uint64_t bpa = (val & GL2_PTE_ADDR_MASK) &
			       ((level == 1U) ? GL2_L1_BLOCK_MASK : GL2_L2_BLOCK_MASK);

		if (!gl2_ppl_block_range_clean(base, st, bpa, bsize))
			return -1;
		return 0;
	}

	/* Stage-2 Level-3 Page leaf (bits [1:0] == 0b11): guest may only map NORMAL DRAM */
	if (level == 3U && dtype == 3ULL) {
		uint64_t pa = val & GL2_PTE_ADDR_MASK;

		if (gl2_ppl_find_mmio(st, pa, GL2_FTPM_PAGE_SIZE) != NULL)
			return -1;
		if (gl2_ppl_get_type(base, st, pa) != GL2_PPL_TYPE_NORMAL)
			return -1;
		return 0;
	}

	return -22;
}

static inline int gl2_ppl_s2_l3_writable(uint64_t val)
{
	return ((val & GL2_PTE_TYPE_MASK) == 3ULL) &&
	       ((val & GL2_S2PTE_WRITABLE) != 0ULL);
}

static inline void gl2_ppl_s2_wrc_account(uintptr_t base,
					  struct gl2_ftpm_state *st,
					  uint8_t entry_type, uint32_t level,
					  uint64_t prev_val, uint64_t new_val)
{
	if (entry_type != GL2_PPL_TYPE_S2_PT || level == 0U || level > 3U)
		return;

	uint64_t want_dtype = (level == 3U) ? 3ULL : 1ULL;
	int old_w = ((prev_val & GL2_PTE_TYPE_MASK) == want_dtype) &&
		    ((prev_val & GL2_S2PTE_WRITABLE) != 0ULL);
	int new_w = ((new_val & GL2_PTE_TYPE_MASK) == want_dtype) &&
		    ((new_val & GL2_S2PTE_WRITABLE) != 0ULL);

	if (!old_w && !new_w)
		return;

	uint64_t mask = (level == 3U) ? GL2_PTE_ADDR_MASK :
			(level == 2U) ? (GL2_PTE_ADDR_MASK & GL2_L2_BLOCK_MASK) :
					(GL2_PTE_ADDR_MASK & GL2_L1_BLOCK_MASK);
	uint64_t old_pa = prev_val & mask;
	uint64_t new_pa = new_val & mask;

	if (old_w && new_w && old_pa == new_pa)
		return;

	if (level == 3U) {
		if (old_w)
			gl2_ppl_l3_wrc_dec(base, st, old_pa);
		if (new_w)
			gl2_ppl_l3_wrc_inc(base, st, new_pa);
	} else if (level == 2U) {
		uint32_t l2_len = 0U;
		uint16_t *l2 = gl2_ppl_l2_wrc_ptr(base, st, &l2_len);

		if (old_w)
			gl2_ppl_block_wrc_update(st, old_pa, GL2_L2_BLOCK_SIZE, 11U,
						 l2, l2_len, -1);
		if (new_w)
			gl2_ppl_block_wrc_update(st, new_pa, GL2_L2_BLOCK_SIZE, 11U,
						 l2, l2_len, 1);
	} else {
		if (old_w)
			gl2_ppl_block_wrc_update(st, old_pa, GL2_L1_BLOCK_SIZE, 22U,
						 st->ppl.l1_wrc, GL2_PPL_L1_WRC_COUNT, -1);
		if (new_w)
			gl2_ppl_block_wrc_update(st, new_pa, GL2_L1_BLOCK_SIZE, 22U,
						 st->ppl.l1_wrc, GL2_PPL_L1_WRC_COUNT, 1);
	}
}

static int64_t gl2_ppl_op_write_s2_pte(uintptr_t base, struct gl2_ftpm_state *st,
				       struct gl2_ftpm_ro_view *ro, uint32_t slot,
				       uint64_t entry_va, uint64_t new_val,
				       uint64_t level_u64)
{
	uint32_t level = (uint32_t)level_u64;
	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	int rc;

	if (level > 3U)
		return -22;

	if (level == 3U) {
		gl2_ppl_read_lock(st, slot);
		rc = gl2_ppl_check_s2_entry_target(base, st, entry_va,
						   &entry_pa, &entry_type);
		if (rc == 0 && entry_type == GL2_PPL_TYPE_S2_PT) {
			rc = gl2_ppl_validate_s2_desc(base, st, new_val, 3U);
			if (rc == 0) {
				int new_w = gl2_ppl_s2_l3_writable(new_val);
				uint64_t new_pa = new_val & GL2_PTE_ADDR_MASK;

				if (new_w)
					gl2_ppl_l3_wrc_inc(base, st, new_pa);
				uint64_t prev = gl2_ppl_xchg_u64(
					(volatile uint64_t *)(uintptr_t)entry_va,
					new_val);

				if (gl2_ppl_s2_l3_writable(prev))
					gl2_ppl_l3_wrc_dec(base, st,
							   prev & GL2_PTE_ADDR_MASK);
				gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_writes);
			} else {
				gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
			}
			gl2_ppl_read_unlock(st, slot);
			return rc;
		}
		gl2_ppl_read_unlock(st, slot);
		if (rc != 0) {
			gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
			return rc;
		}
	}

	gl2_ppl_write_lock(st, slot);
	rc = gl2_ppl_check_s2_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0)
		rc = gl2_ppl_validate_s2_desc(base, st, new_val, level);
	if (rc == 0) {
		uint64_t prev = gl2_ppl_xchg_u64((volatile uint64_t *)(uintptr_t)entry_va,
						 new_val);

		gl2_ppl_s2_wrc_account(base, st, entry_type, level, prev, new_val);
		gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_writes);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
	}
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_cmpxchg_s2_pte(uintptr_t base, struct gl2_ftpm_state *st,
					 struct gl2_ftpm_ro_view *ro, uint32_t slot,
					 uint64_t entry_va_lvl, uint64_t old_val,
					 uint64_t new_val, uint64_t *out_x1)
{
	uint32_t level = (uint32_t)(entry_va_lvl & 3ULL);
	uint64_t entry_va = entry_va_lvl & ~3ULL;
	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	uint64_t prev = 0;
	int rc;

	if (level == 3U) {
		gl2_ppl_read_lock(st, slot);
		rc = gl2_ppl_check_s2_entry_target(base, st, entry_va,
						   &entry_pa, &entry_type);
		if (rc == 0 && entry_type == GL2_PPL_TYPE_S2_PT) {
			rc = gl2_ppl_validate_s2_desc(base, st, new_val, 3U);
			if (rc == 0) {
				int new_w = gl2_ppl_s2_l3_writable(new_val);
				uint64_t new_pa = new_val & GL2_PTE_ADDR_MASK;

				if (new_w)
					gl2_ppl_l3_wrc_inc(base, st, new_pa);
				prev = gl2_ppl_cmpxchg_u64(
					(volatile uint64_t *)(uintptr_t)entry_va,
					old_val, new_val);
				if (prev == old_val) {
					if (gl2_ppl_s2_l3_writable(prev))
						gl2_ppl_l3_wrc_dec(base, st,
								   prev & GL2_PTE_ADDR_MASK);
				} else if (new_w) {
					gl2_ppl_l3_wrc_dec(base, st, new_pa);
				}
				*out_x1 = prev;
				gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_writes);
			} else {
				gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
			}
			gl2_ppl_read_unlock(st, slot);
			return rc;
		}
		gl2_ppl_read_unlock(st, slot);
		if (rc != 0) {
			gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
			return rc;
		}
	}

	gl2_ppl_write_lock(st, slot);
	rc = gl2_ppl_check_s2_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0)
		rc = gl2_ppl_validate_s2_desc(base, st, new_val, level);
	if (rc == 0) {
		prev = gl2_ppl_cmpxchg_u64((volatile uint64_t *)(uintptr_t)entry_va,
					   old_val, new_val);
		if (prev == old_val)
			gl2_ppl_s2_wrc_account(base, st, entry_type, level, prev, new_val);
		*out_x1 = prev;
		gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_writes);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
	}
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

/*
 * Zero an unlinked KVM Stage-2 page-table page inside GL2 (accounting WRC
 * decrements for any remaining writable guest leaves/blocks), flush Stage-1/2
 * TLBs if needed, and restore its linear-map PTE from Slot 8 -> Slot 3.
 */
static int64_t gl2_ppl_op_s2_pt_demote(uintptr_t base, struct gl2_ftpm_state *st,
				       struct gl2_ftpm_ro_view *ro, uint32_t slot,
				       uint64_t linear_va, uint64_t linear_pte_va,
				       uint64_t level_hint)
{
	uint64_t page_pa = 0, pte_pa = 0;
	uint8_t pte_page_type = 0;
	int rc;

	if ((linear_va & (GL2_FTPM_PAGE_SIZE - 1ULL)) != 0ULL)
		return -22;
#ifndef GL2_FTPM_HOST_TEST
	if (linear_va < 0xffff000000000000ULL)
		return -14;
#endif

	gl2_ppl_write_lock(st, slot);

	rc = gl2_ppl_va_to_pa(linear_va, 0, &page_pa);
	if (rc != 0)
		goto out;
	if (gl2_ppl_get_type(base, st, page_pa) != GL2_PPL_TYPE_S2_PT) {
		rc = -22;
		goto out;
	}

	rc = gl2_ppl_check_entry_target(base, st, linear_pte_va, &pte_pa, &pte_page_type);
	if (rc != 0)
		goto out;
	if (st->ppl.enforcing && pte_page_type != GL2_PPL_TYPE_PT_L3_KERN) {
		rc = -1;
		goto out;
	}

	volatile uint64_t *ptep = (volatile uint64_t *)(uintptr_t)linear_pte_va;
	uint64_t cur = *ptep;

	if ((cur & GL2_PTE_TYPE_MASK) != 3ULL ||
	    (cur & GL2_PTE_ADDR_MASK) != page_pa ||
	    gl2_ppl_pte_sprr_slot(cur) != 8U) {
		rc = -22;
		goto out;
	}

	volatile uint64_t *entries = (volatile uint64_t *)(uintptr_t)linear_va;
	int had_valid = 0;
	uint32_t l2_len = 0U;
	uint16_t *l2 = gl2_ppl_l2_wrc_ptr(base, st, &l2_len);

	for (size_t i = 0; i < GL2_FTPM_PAGE_SIZE / sizeof(uint64_t); i++) {
		uint64_t v = entries[i];

		if (!v)
			continue;
		if (v & GL2_PTE_VALID) {
			uint64_t dtype = v & GL2_PTE_TYPE_MASK;

			had_valid = 1;
			if (dtype == 3ULL && (v & GL2_S2PTE_WRITABLE)) {
				uint64_t target = v & GL2_PTE_ADDR_MASK;

				if (gl2_ppl_get_type(base, st, target) == GL2_PPL_TYPE_NORMAL)
					gl2_ppl_l3_wrc_dec(base, st, target);
			} else if (dtype == 1ULL && (v & GL2_S2PTE_WRITABLE)) {
				if (level_hint == 1ULL) {
					uint64_t bpa = (v & GL2_PTE_ADDR_MASK) & GL2_L1_BLOCK_MASK;

					gl2_ppl_block_wrc_update(st, bpa, GL2_L1_BLOCK_SIZE, 22U,
								 st->ppl.l1_wrc,
								 GL2_PPL_L1_WRC_COUNT, -1);
				} else {
					uint64_t bpa = (v & GL2_PTE_ADDR_MASK) & GL2_L2_BLOCK_MASK;

					gl2_ppl_block_wrc_update(st, bpa, GL2_L2_BLOCK_SIZE, 11U,
								 l2, l2_len, -1);
				}
			}
		}
		entries[i] = 0ULL;
	}
	if (had_valid)
		gl2_ppl_tlbi_s12_all();

	uint64_t slot3 = (cur & ~(GL2_PTE_RDONLY | GL2_PTE_USER)) |
			 GL2_PTE_PXN | GL2_PTE_UXN | GL2_PTE_WRITE;

	rc = gl2_ppl_set_type(base, st, page_pa, GL2_PPL_TYPE_NORMAL);
	if (rc != 0)
		goto out;

	uint64_t dem_idx = 0;

	if (gl2_ppl_pa_to_idx(st, page_pa, &dem_idx) == 0)
		gl2_ppl_l3_wrc_set_raw(base, st, dem_idx, 0U);

	*ptep = slot3;
	gl2_ppl_tlbi_va(linear_va);
	if (st->ppl.s2_pt_pages > 0)
		st->ppl.s2_pt_pages--;
	ro->ppl_s2_pt_pages = st->ppl.s2_pt_pages;
	rc = 0;

out:
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

/*
 * Lock an already-mapped DART/SART MMIO page in EL2 to SPRR Slot 8 (G:RW, N:RO)
 * while preserving its Device-nGnRnE AttrIndx, so EL2 readl() runs natively and
 * any direct EL2 writel() triggers a hardware permission fault.
 */
static int64_t gl2_ppl_op_lock_mmio_va(uintptr_t base, struct gl2_ftpm_state *st,
				       struct gl2_ftpm_ro_view *ro, uint32_t slot,
				       uint64_t mmio_va, uint64_t pte_va)
{
	uint64_t mmio_pa = 0, pte_pa = 0;
	uint8_t pte_page_type = 0;
	int rc;

	if ((mmio_va & (GL2_FTPM_PAGE_SIZE - 1ULL)) != 0ULL)
		return -22;
#ifndef GL2_FTPM_HOST_TEST
	if (mmio_va < 0xffff000000000000ULL)
		return -14;
#endif

	gl2_ppl_write_lock(st, slot);

	rc = gl2_ppl_va_to_pa(mmio_va, 0, &mmio_pa);
	if (rc != 0)
		goto out;
	if ((mmio_pa & (GL2_FTPM_PAGE_SIZE - 1ULL)) != 0ULL) {
		rc = -22;
		goto out;
	}

	const struct gl2_ppl_mmio_range *mmio =
		gl2_ppl_find_mmio(st, mmio_pa, GL2_FTPM_PAGE_SIZE);

	if (!mmio || !(mmio->flags & GL2_PPL_MMIO_FLAG_GL2_MEDIATED)) {
		rc = -1;
		goto out;
	}

	rc = gl2_ppl_check_entry_target(base, st, pte_va, &pte_pa, &pte_page_type);
	if (rc != 0)
		goto out;
	if (st->ppl.enforcing && pte_page_type != GL2_PPL_TYPE_PT_L3_KERN) {
		rc = -1;
		goto out;
	}

	volatile uint64_t *ptep = (volatile uint64_t *)(uintptr_t)pte_va;
	uint64_t cur = *ptep;

	if ((cur & GL2_PTE_TYPE_MASK) != 3ULL ||
	    (cur & GL2_PTE_ADDR_MASK) != mmio_pa) {
		rc = -22;
		goto out;
	}

	if (gl2_ppl_pte_sprr_slot(cur) == 8U) {
		rc = 0; /* Already locked to Slot 8 */
		goto out;
	}

	uint64_t slot8 = (cur & ~(GL2_PTE_USER | GL2_PTE_WRITE | GL2_PTE_PXN | GL2_PTE_UXN)) |
			 GL2_PTE_RDONLY;

	*ptep = slot8;
	gl2_ppl_tlbi_va(mmio_va);
	st->ppl.mmio_locked_pages++;
	ro->ppl_mmio_locked_pages = st->ppl.mmio_locked_pages;
	rc = 0;

out:
	gl2_ppl_write_unlock(st, slot);
	return rc;
}

static int gl2_ppl_validate_mmio_write32(uintptr_t base,
					 const struct gl2_ftpm_state *st,
					 const struct gl2_ppl_mmio_range *mmio,
					 uint64_t mmio_va, uint64_t pa,
					 uint32_t val)
{
	uint64_t off = pa - mmio->base;

	if (mmio->kind == GL2_PPL_MMIO_KIND_DART) {
		if (mmio->flags & GL2_PPL_MMIO_FLAG_DART_T8110) {
			/* T8110/Gen2+ TCR: 0x1000..0x13fc */
			if (off >= 0x1000ULL && off < 0x1400ULL) {
				if (st->ppl.enforcing && (val & (0x2U | 0x4U)))
					return -1;
				return 0;
			}
			/* T8110/Gen2+ TTBR: 0x1400..0x17fc */
			if (off >= 0x1400ULL && off < 0x1800ULL) {
				if (val & 1U) {
					uint64_t tt_pa = ((uint64_t)(val >> 2) << 14);

					if (!gl2_ppl_block_range_clean(base, st, tt_pa,
								       GL2_FTPM_PAGE_SIZE))
						return -1;
				}
				return 0;
			}
			return 0;
		}

		/* T8020/T6000 TCR: 0x100..0x13c */
		if (off >= 0x100ULL && off < 0x140ULL) {
			if (st->ppl.enforcing && (val & ((1U << 8) | (1U << 12))))
				return -1;
			return 0;
		}
		/* T8020/T6000 TTBR & USB4 TTBR: 0x200..0x4fc */
		if (off >= 0x200ULL && off < 0x500ULL) {
			if (val & (1U << 31)) {
				uint64_t tt_pa = ((uint64_t)(val & 0x7fffffffU) << 12);

				if (!gl2_ppl_block_range_clean(base, st, tt_pa,
							       GL2_FTPM_PAGE_SIZE))
					return -1;
			}
			return 0;
		}
		return 0;
	}

	if (mmio->kind == GL2_PPL_MMIO_KIND_SART) {
		uint64_t paddr_base = (mmio->flags & GL2_PPL_MMIO_FLAG_SART_V4) ?
				      0x60ULL : 0x40ULL;
		uint64_t size_base = (mmio->flags & GL2_PPL_MMIO_FLAG_SART_V4) ?
				     0xc0ULL : 0x80ULL;

		/* PADDR[0..15] */
		if (off >= paddr_base && off < paddr_base + 64ULL) {
			if (val != 0U) {
				uint64_t s_pa = (uint64_t)val << 12;

				if (!gl2_ppl_block_range_clean(base, st, s_pa,
							       GL2_FTPM_PAGE_SIZE))
					return -1;
			}
			return 0;
		}
		/* SIZE[0..15] (SARTv3/v4): cross-check full [paddr, paddr + size) */
		if (off >= size_base && off < size_base + 64ULL) {
			if (val != 0U) {
				uint32_t p_reg = *(const volatile uint32_t *)
					(uintptr_t)(mmio_va - (size_base - paddr_base));

				if (p_reg != 0U) {
					uint64_t s_pa = (uint64_t)p_reg << 12;
					uint64_t s_sz = (uint64_t)val << 12;

					if (!gl2_ppl_block_range_clean(base, st, s_pa, s_sz))
						return -1;
				}
			}
			return 0;
		}
		/* CONFIG[0..15] (SARTv0/v2 embed size in low bits when flags in [31:24]) */
		if (off < 0x40ULL && (val & 0xff000000U)) {
			uint32_t sz_field = val & 0x00ffffffU;
			uint32_t p_reg = *(const volatile uint32_t *)
				(uintptr_t)(mmio_va + paddr_base);

			if (sz_field != 0U && p_reg != 0U) {
				uint64_t s_pa = (uint64_t)p_reg << 12;
				uint64_t s_sz = (uint64_t)sz_field << 12;

				if (!gl2_ppl_block_range_clean(base, st, s_pa, s_sz))
					return -1;
			}
			return 0;
		}
		return 0;
	}

	return -1;
}

static int64_t gl2_ppl_op_mmio_write32(uintptr_t base, struct gl2_ftpm_state *st,
				       struct gl2_ftpm_ro_view *ro, uint32_t slot,
				       uint64_t mmio_va, uint64_t val64,
				       uint64_t flags)
{
	uint64_t pa = 0;
	int rc;

	if (flags != 0ULL || (mmio_va & 3ULL) != 0ULL || val64 > 0xffffffffULL)
		return -22;
#ifndef GL2_FTPM_HOST_TEST
	if (mmio_va < 0xffff000000000000ULL)
		return -14;
#endif

	gl2_ppl_read_lock(st, slot);
	rc = gl2_ppl_va_to_pa(mmio_va, 1, &pa);
	if (rc == 0) {
		const struct gl2_ppl_mmio_range *mmio =
			gl2_ppl_find_mmio(st, pa, 4ULL);

		if (!mmio || !(mmio->flags & GL2_PPL_MMIO_FLAG_GL2_MEDIATED))
			rc = -1;
		else
			rc = gl2_ppl_validate_mmio_write32(base, st, mmio, mmio_va,
							   pa, (uint32_t)val64);
	}
	if (rc == 0) {
		*(volatile uint32_t *)(uintptr_t)mmio_va = (uint32_t)val64;
#ifndef GL2_FTPM_HOST_TEST
		asm volatile("dsb sy\n" ::: "memory");
#endif
		gl2_ppl_atomic_inc_u64(&ro->ppl_mmio_writes);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_mmio_rejected);
	}
	gl2_ppl_read_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_write_hcrx(uint64_t hcrx)
{
#ifndef GL2_FTPM_HOST_TEST
	asm volatile("msr s3_4_c1_c2_2, %0\nisb\n" :: "r"(hcrx) : "memory");
#else
	(void)hcrx;
#endif
	return 0;
}

static int64_t gl2_ppl_op_probe_reg(uint64_t reg_id, uint64_t *out_x1)
{
	uint64_t val = 0;

#ifndef GL2_FTPM_HOST_TEST
	switch (reg_id) {
	case GL2_PPL_REG_GXF_CONFIG:
		asm volatile("mrs %0, s3_6_c15_c1_2" : "=r"(val));
		break;
	case GL2_PPL_REG_VMSA_LOCK:
		asm volatile("mrs %0, s3_4_c15_c1_2" : "=r"(val));
		break;
	case GL2_PPL_REG_SPRR_CONFIG:
		asm volatile("mrs %0, s3_6_c15_c1_0" : "=r"(val));
		break;
	case GL2_PPL_REG_TTBR0:
		asm volatile("mrs %0, ttbr0_el1" : "=r"(val));
		break;
	case GL2_PPL_REG_TTBR1:
		asm volatile("mrs %0, ttbr1_el1" : "=r"(val));
		break;
	case GL2_PPL_REG_HCR_EL2:
		asm volatile("mrs %0, hcr_el2" : "=r"(val));
		break;
	case GL2_PPL_REG_SPR_LOCKDOWN:
		asm volatile("mrs %0, s3_4_c15_c0_5" : "=r"(val));
		break;
	default:
		return -22;
	}
#else
	if (reg_id > GL2_PPL_REG_SPR_LOCKDOWN)
		return -22;
	val = 0x1000ULL + reg_id;
#endif
	*out_x1 = val;
	return 0;
}

static int64_t gl2_ppl_dispatch(uintptr_t base, struct gl2_ftpm_state *st,
				struct gl2_ftpm_ro_view *ro, uint64_t op,
				uint64_t arg0, uint64_t arg1, uint64_t arg2,
				uint32_t slot, uint64_t *out_x1)
{
	switch (op) {
	case GL2_PPL_OP_INFO: {
		uint64_t caps = GL2_PPL_CAP_PRESENT;

		if (st->ppl.enforcing)
			caps |= GL2_PPL_CAP_ENFORCING;
		if (st->ppl.gxf_locked)
			caps |= GL2_PPL_CAP_GXF_LOCKED;
		if (st->ppl.vmsa_locked)
			caps |= GL2_PPL_CAP_VMSA_LOCKED;
		*out_x1 = ((uint64_t)st->ppl.pt_pages << 32) |
			  ((uint64_t)st->ppl.mmio_count << 16) |
			  (uint64_t)GL2_FTPM_ABI_VERSION;
		return (int64_t)caps;
	}

	case GL2_PPL_OP_LOCK_GXF:
		return gl2_ppl_op_lock_gxf(st, ro, slot, arg0, out_x1);

	case GL2_PPL_OP_LOCK_VMSA:
		return gl2_ppl_op_lock_vmsa(st, ro, slot, arg0, out_x1);

	case GL2_PPL_OP_SET_TTBR0:
		return gl2_ppl_op_set_ttbr0(base, st, slot, arg0, out_x1);

	case GL2_PPL_OP_WRITE_PTE:
		return gl2_ppl_op_write_pte(base, st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_CMPXCHG_PTE:
		return gl2_ppl_op_cmpxchg_pte(base, st, ro, slot, arg0, arg1, arg2, out_x1);

	case GL2_PPL_OP_XCHG_PTE:
		return gl2_ppl_op_xchg_pte(base, st, ro, slot, arg0, arg1, out_x1);

	case GL2_PPL_OP_PT_PROMOTE:
		return gl2_ppl_op_pt_promote(base, st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_PT_DEMOTE:
		return gl2_ppl_op_pt_demote(base, st, ro, slot, arg0, arg1);

	case GL2_PPL_OP_REGISTER_MMIO:
		return gl2_ppl_op_register_mmio(st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_SET_ENFORCE:
		return gl2_ppl_op_set_enforce(base, st, ro, slot, arg0);

	case GL2_PPL_OP_WRITE_HCR:
		return gl2_ppl_op_write_hcr(arg0);

	case GL2_PPL_OP_QUERY_PA: {
		gl2_ppl_read_lock(st, slot);
		const struct gl2_ppl_mmio_range *r =
			gl2_ppl_find_mmio(st, arg0, GL2_FTPM_PAGE_SIZE);
		int64_t res = r ? (int64_t)(0x100U | r->kind)
				: (int64_t)gl2_ppl_get_type(base, st, arg0);
		gl2_ppl_read_unlock(st, slot);
		return res;
	}

	case GL2_PPL_OP_PROBE_REG:
		return gl2_ppl_op_probe_reg(arg0, out_x1);

	case GL2_PPL_OP_SET_TTBR1:
		return gl2_ppl_op_set_ttbr1(arg0, out_x1);

	case GL2_PPL_OP_CLEAR_VMSA: {
		uint64_t rb = 0;
#ifndef GL2_FTPM_HOST_TEST
		asm volatile("msr s3_4_c15_c1_2, xzr\nisb\n" ::: "memory");
		asm volatile("mrs %0, s3_4_c15_c1_2" : "=r"(rb));
#endif
		*out_x1 = rb;
		return 0;
	}

	case GL2_PPL_OP_WRITE_GXF: {
		uint64_t rb = arg0;
		if (!(arg0 & 1ULL) || (arg0 & ~GL2_GXF_CONFIG_VALID) != 0ULL)
			return -22;
#ifndef GL2_FTPM_HOST_TEST
		asm volatile("msr s3_6_c15_c1_2, %0\nisb\n" :: "r"(arg0) : "memory");
		asm volatile("mrs %0, s3_6_c15_c1_2" : "=r"(rb));
#endif
		*out_x1 = rb;
		return 0;
	}

	case GL2_PPL_OP_SET_TCR:
		return gl2_ppl_op_set_tcr(arg0, arg1, out_x1);

	case GL2_PPL_OP_SET_SCTLR:
		return gl2_ppl_op_set_sctlr(arg0, arg1, out_x1);

	case GL2_PPL_OP_SWITCH_MM:
		return gl2_ppl_op_switch_mm(base, st, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_DMA_CHECK_PA:
		return gl2_ppl_op_dma_check_pa(base, st, slot, arg0, arg1);

	case GL2_PPL_OP_LOAD_STAGE2:
		return gl2_ppl_op_load_stage2(base, st, slot, arg0, arg1);

	case GL2_PPL_OP_WRITE_HCRX:
		return gl2_ppl_op_write_hcrx(arg0);

	case GL2_PPL_OP_WRITE_S2_PTE:
		return gl2_ppl_op_write_s2_pte(base, st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_CMPXCHG_S2_PTE:
		return gl2_ppl_op_cmpxchg_s2_pte(base, st, ro, slot, arg0, arg1, arg2, out_x1);

	case GL2_PPL_OP_MMIO_WRITE32:
		return gl2_ppl_op_mmio_write32(base, st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_LOCK_MMIO_VA:
		return gl2_ppl_op_lock_mmio_va(base, st, ro, slot, arg0, arg1);

	case GL2_PPL_OP_S2_PT_DEMOTE:
		return gl2_ppl_op_s2_pt_demote(base, st, ro, slot, arg0, arg1, arg2);

	default:
		return -38; /* -ENOSYS */
	}
}

#endif /* __GL2_PPL_H__ */
