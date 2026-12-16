/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Open-PPL: Minimal GL2 Page-Table & MMIO Monitor for Apple Silicon Linux.
 *
 * Enforces physical page ownership via a unified 32-bit per-16 KiB frame table
 * entry (PPL_FTE: 16-bit per-frame LSE pin/retype lock + 4-bit ownership type +
 * 12-bit zero-biased writable refcount) inside GL2-private SPRR slot 1
 * (G:RW, N:--), mediating page-table writes, page-table lifecycle transitions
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
#define GL2_PTE_AF		(1ULL << 10)
#define GL2_PTE_PRESENT_INVALID	(1ULL << 11) /* PTE_NG when !PTE_VALID (PROT_NONE) */
#define GL2_PTE_WRITE		(1ULL << 51) /* DBM */
#define GL2_PTE_PXN		(1ULL << 53)
#define GL2_PTE_UXN		(1ULL << 54)
#define GL2_PTE_SW_DIRTY_SPRR	(1ULL << 57)
#define GL2_PTE_ADDR_MASK	0x0000ffffffffc000ULL /* 16 KiB page PA [47:14] */
#define GL2_PTE_ADDR_MASK_4K	0x0000fffffffff000ULL /* 4 KiB sub-page PA [47:12] */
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

#define GL2_PPL_PTE_FLUSH_THRESH	4096ULL
#define GL2_PPL_MMIO_FLUSH_THRESH	256ULL

#ifdef GL2_FTPM_HOST_TEST
/* Provided by host test harness to translate mock kernel VAs to physical addresses. */
static int (*gl2_ppl_host_va_to_pa_fn)(uint64_t va, int want_write, uint64_t *pa_out);
/* Fallback unified FTE buffer when a host harness keeps fte_size == 0 (covers 1 GiB). */
static struct gl2_ppl_fte gl2_ppl_host_fte_buf[65536];
/* Fallback L2 block WRC buffer when a host harness keeps l2_wrc_size == 0. */
static uint16_t gl2_ppl_host_l2_wrc_buf[GL2_PPL_L2_WRC_COUNT];
#endif

static inline int gl2_ppl_type_is_pt_user(uint8_t t)
{
	return t == GL2_PPL_TYPE_PT_L3_USER ||
	       (t >= GL2_PPL_TYPE_PT_L0_USER && t <= GL2_PPL_TYPE_PT_L2_USER);
}

static inline int gl2_ppl_type_is_pt(uint8_t t)
{
	return (t >= GL2_PPL_TYPE_PT_L0 && t <= GL2_PPL_TYPE_PT_L3_USER) ||
	       (t >= GL2_PPL_TYPE_PT_L0_USER && t <= GL2_PPL_TYPE_PT_L2_USER);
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
	if (t >= GL2_PPL_TYPE_PT_L0_USER && t <= GL2_PPL_TYPE_PT_L2_USER)
		return (uint32_t)(t - GL2_PPL_TYPE_PT_L0_USER);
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

static inline uint8_t gl2_ppl_fte_type(uint16_t tw)
{
	return (uint8_t)(tw & 0x0fU);
}

static inline uint16_t gl2_ppl_fte_wrc_raw(uint16_t tw)
{
	return (uint16_t)(tw >> 4);
}

static inline uint16_t gl2_ppl_fte_make(uint8_t type, uint16_t wrc_raw)
{
	return (uint16_t)(((wrc_raw & 0xfffU) << 4) | (type & 0x0fU));
}

static inline void gl2_ppl_atomic_add_u64(volatile uint64_t *ptr, uint64_t delta)
{
	if (delta)
		(void)__atomic_fetch_add(ptr, delta, __ATOMIC_RELAXED);
}

static inline void gl2_ppl_atomic_inc_u64(volatile uint64_t *ptr)
{
	(void)__atomic_fetch_add(ptr, 1ULL, __ATOMIC_RELAXED);
}

static inline void gl2_ppl_count_pte_writes(struct gl2_ftpm_state *st,
					    struct gl2_ftpm_ro_view *ro,
					    uint32_t slot, uint64_t delta)
{
	struct gl2_ppl_cpu_slot *cs = &st->ppl.cpu[slot - 1U];
	uint64_t n = cs->pte_writes + delta;

	if (n >= GL2_PPL_PTE_FLUSH_THRESH) {
		cs->pte_writes = 0ULL;
		gl2_ppl_atomic_add_u64(&ro->ppl_pte_writes, n);
	} else {
		cs->pte_writes = n;
	}
}

static inline void gl2_ppl_count_pte_write(struct gl2_ftpm_state *st,
					   struct gl2_ftpm_ro_view *ro,
					   uint32_t slot)
{
	gl2_ppl_count_pte_writes(st, ro, slot, 1ULL);
}

static inline void gl2_ppl_count_mmio_write(struct gl2_ftpm_state *st,
					    struct gl2_ftpm_ro_view *ro,
					    uint32_t slot)
{
	struct gl2_ppl_cpu_slot *cs = &st->ppl.cpu[slot - 1U];
	uint64_t n = cs->mmio_writes + 1ULL;

	if (n >= GL2_PPL_MMIO_FLUSH_THRESH) {
		cs->mmio_writes = 0ULL;
		gl2_ppl_atomic_add_u64(&ro->ppl_mmio_writes, n);
	} else {
		cs->mmio_writes = n;
	}
}

static inline void gl2_ppl_flush_cpu_counters(struct gl2_ftpm_state *st,
					      struct gl2_ftpm_ro_view *ro)
{
	uint64_t pte_sum = 0ULL, mmio_sum = 0ULL;

	for (uint32_t i = 0; i < GL2_FTPM_MAX_CPUS; i++) {
		uint64_t p = __atomic_exchange_n(&st->ppl.cpu[i].pte_writes,
						 0ULL, __ATOMIC_RELAXED);
		uint64_t m = __atomic_exchange_n(&st->ppl.cpu[i].mmio_writes,
						 0ULL, __ATOMIC_RELAXED);

		pte_sum += p;
		mmio_sum += m;
	}
	if (pte_sum)
		gl2_ppl_atomic_add_u64(&ro->ppl_pte_writes, pte_sum);
	if (mmio_sum)
		gl2_ppl_atomic_add_u64(&ro->ppl_mmio_writes, mmio_sum);
}

/*
 * Exclusive kernel spinlock protecting rare kernel PT mutations, PT_PROMOTE,
 * PT_DEMOTE, S2_PT_DEMOTE, MMIO registration, and enforcement latch.
 * Lock ordering: kern_lock -> fte_lock_excl (never reversed).
 */
static inline void gl2_ppl_kern_lock(struct gl2_ftpm_state *st, uint32_t slot)
{
	for (;;) {
		if (__atomic_exchange_n(&st->ppl.kern_lock, 1U, __ATOMIC_ACQUIRE) == 0U)
			break;
		while (__atomic_load_n(&st->ppl.kern_lock, __ATOMIC_RELAXED) != 0U) {
#ifndef GL2_FTPM_HOST_TEST
			asm volatile("yield" ::: "memory");
#endif
		}
	}
	st->ppl.kern_lock_owner = slot;
}

static inline void gl2_ppl_kern_unlock(struct gl2_ftpm_state *st, uint32_t slot)
{
	(void)slot;
	st->ppl.kern_lock_owner = 0U;
	__atomic_store_n(&st->ppl.kern_lock, 0U, __ATOMIC_RELEASE);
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

static inline struct gl2_ppl_fte *gl2_ppl_fte_ptr(uintptr_t base,
						  const struct gl2_ftpm_state *st,
						  uint64_t idx)
{
	if (idx >= st->ppl.max_pages || idx >= GL2_PPL_MAX_PAGES)
		return NULL;
	if (st->ppl.fte_size >= (idx + 1ULL) * sizeof(struct gl2_ppl_fte) &&
	    st->ppl.meta_size >= st->ppl.fte_size)
		return (struct gl2_ppl_fte *)(uintptr_t)(base + GL2_PPL_TABLE_OFF) + idx;
#ifdef GL2_FTPM_HOST_TEST
	if (st->ppl.fte_size == 0ULL && idx < 65536ULL)
		return &gl2_ppl_host_fte_buf[idx];
#endif
	return NULL;
}

/*
 * Per-frame LSE reader/writer pin protocol on fte->pin_lock:
 *   - Shared readers (PT_L3_USER / S2_PT writers) atomically add +2 (ldaddah).
 *     If bit 0 (exclusive retype lock) is set, they back off (-2) and spin
 *     read-only on bit 0 so exclusive retype writers never starve.
 *   - Exclusive writers (PT_PROMOTE / PT_DEMOTE / S2_PT_DEMOTE) atomically set
 *     bit 0 (ldsetah), then wait for in-flight readers to drain (pin_lock == 1).
 *   - Exclusive unlock clears ONLY bit 0 (ldclrlh ~1), preserving any transient
 *     +2 from a racing reader that is about to execute its -2 backoff.
 */
static inline int gl2_ppl_fte_pin_type(struct gl2_ppl_fte *fte,
				       uint8_t want_type,
				       struct gl2_ftpm_state *st,
				       uint32_t slot, uint64_t idx)
{
	for (;;) {
		uint16_t tw = __atomic_load_n(&fte->type_wrc, __ATOMIC_RELAXED);

		if (gl2_ppl_fte_type(tw) != want_type)
			return 0;

		uint16_t old = __atomic_fetch_add(&fte->pin_lock, 2U, __ATOMIC_ACQUIRE);

		if ((old & 1U) == 0U && old < 0xfffeU) {
			tw = __atomic_load_n(&fte->type_wrc, __ATOMIC_RELAXED);
			if (gl2_ppl_fte_type(tw) == want_type) {
				st->ppl.cpu[slot - 1U].pinned_idx_p1 = idx + 1ULL;
				return 1;
			}
			(void)__atomic_fetch_sub(&fte->pin_lock, 2U, __ATOMIC_RELEASE);
			return 0;
		}
		(void)__atomic_fetch_sub(&fte->pin_lock, 2U, __ATOMIC_RELAXED);
		while ((__atomic_load_n(&fte->pin_lock, __ATOMIC_RELAXED) & 1U) != 0U) {
#ifndef GL2_FTPM_HOST_TEST
			asm volatile("yield" ::: "memory");
#endif
		}
	}
}

static inline void gl2_ppl_fte_unpin_shared(struct gl2_ppl_fte *fte,
					    struct gl2_ftpm_state *st,
					    uint32_t slot)
{
	st->ppl.cpu[slot - 1U].pinned_idx_p1 = 0ULL;
	(void)__atomic_fetch_sub(&fte->pin_lock, 2U, __ATOMIC_RELEASE);
}

static inline void gl2_ppl_fte_lock_excl(struct gl2_ppl_fte *fte,
					 struct gl2_ftpm_state *st,
					 uint32_t slot, uint64_t idx)
{
	for (;;) {
		uint16_t old = __atomic_fetch_or(&fte->pin_lock, 1U, __ATOMIC_ACQUIRE);

		if ((old & 1U) == 0U)
			break;
		while ((__atomic_load_n(&fte->pin_lock, __ATOMIC_RELAXED) & 1U) != 0U) {
#ifndef GL2_FTPM_HOST_TEST
			asm volatile("yield" ::: "memory");
#endif
		}
	}
	st->ppl.cpu[slot - 1U].excl_idx_p1 = idx + 1ULL;
	while (__atomic_load_n(&fte->pin_lock, __ATOMIC_ACQUIRE) != 1U) {
#ifndef GL2_FTPM_HOST_TEST
		asm volatile("yield" ::: "memory");
#endif
	}
}

static inline void gl2_ppl_fte_unlock_excl(struct gl2_ppl_fte *fte,
					   struct gl2_ftpm_state *st,
					   uint32_t slot)
{
	st->ppl.cpu[slot - 1U].excl_idx_p1 = 0ULL;
	(void)__atomic_fetch_and(&fte->pin_lock, (uint16_t)~1U, __ATOMIC_RELEASE);
}

static inline void gl2_ppl_abort_unlock(uintptr_t base,
					struct gl2_ftpm_state *st,
					uint32_t slot)
{
	if (slot == 0U || slot > GL2_FTPM_MAX_CPUS)
		return;

	struct gl2_ppl_cpu_slot *cs = &st->ppl.cpu[slot - 1U];

	if (cs->pinned_idx_p1 != 0ULL) {
		uint64_t idx = cs->pinned_idx_p1 - 1ULL;
		struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

		cs->pinned_idx_p1 = 0ULL;
		if (fte)
			(void)__atomic_fetch_sub(&fte->pin_lock, 2U, __ATOMIC_RELEASE);
	}
	if (cs->excl_idx_p1 != 0ULL) {
		uint64_t idx = cs->excl_idx_p1 - 1ULL;
		struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

		cs->excl_idx_p1 = 0ULL;
		if (fte)
			(void)__atomic_fetch_and(&fte->pin_lock, (uint16_t)~1U, __ATOMIC_RELEASE);
	}
	if (st->ppl.kern_lock_owner == slot)
		gl2_ppl_kern_unlock(st, slot);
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
	return __atomic_exchange_n(p, new_val, __ATOMIC_RELEASE);
}

static inline uint64_t gl2_ppl_cmpxchg_u64(volatile uint64_t *p,
					   uint64_t old_val, uint64_t new_val)
{
	uint64_t expected = old_val;

	(void)__atomic_compare_exchange_n(p, &expected, new_val, 0,
					  __ATOMIC_RELEASE, __ATOMIC_RELAXED);
	return expected;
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
	uint32_t cnt = __atomic_load_n(&st->ppl.mmio_count, __ATOMIC_ACQUIRE);

	if (cnt == 0U)
		return NULL;
	uint64_t max_end = __atomic_load_n(&st->ppl.mmio_max_end, __ATOMIC_RELAXED);

	if (max_end != 0ULL && pa >= max_end)
		return NULL;
	if (cnt > GL2_PPL_MAX_MMIO)
		cnt = GL2_PPL_MAX_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_ppl_mmio_range *r = &st->ppl.mmio[i];

		if (gl2_ppl_ranges_overlap(pa, size, r->base, r->size))
			return r;
	}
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

	const struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

	if (!fte)
		return GL2_PPL_TYPE_RESERVED;
	return gl2_ppl_fte_type(__atomic_load_n(&fte->type_wrc, __ATOMIC_ACQUIRE));
}

static inline int gl2_ppl_set_type(uintptr_t base,
				   const struct gl2_ftpm_state *st,
				   uint64_t pa, uint8_t type)
{
	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0)
		return -34; /* -ERANGE */

	struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

	if (!fte)
		return -34;
	uint16_t cur = __atomic_load_n(&fte->type_wrc, __ATOMIC_RELAXED);

	for (;;) {
		uint16_t want = gl2_ppl_fte_make(type, gl2_ppl_fte_wrc_raw(cur));

		if (__atomic_compare_exchange_n(&fte->type_wrc, &cur, want, 0,
						__ATOMIC_RELEASE, __ATOMIC_RELAXED))
			return 0;
	}
}

/*
 * Atomically verify fte->type == NORMAL and increment its 12-bit zero-biased
 * writable refcount in a single CAS (casalh). Linearizes directly against
 * PT_PROMOTE's CAS (NORMAL, expected_wrc) -> (pt_type, WRC_ZERO) with zero
 * global locking.
 */
static inline int gl2_ppl_fte_wrc_inc_normal(struct gl2_ppl_fte *fte)
{
	uint16_t cur = __atomic_load_n(&fte->type_wrc, __ATOMIC_ACQUIRE);

	for (;;) {
		if (gl2_ppl_fte_type(cur) != GL2_PPL_TYPE_NORMAL)
			return -1;

		uint16_t raw = gl2_ppl_fte_wrc_raw(cur);
		uint16_t next_raw;

		if (raw == GL2_PPL_WRC_SAT)
			return 0;
		else if (raw == GL2_PPL_WRC_ZERO)
			next_raw = 0U;
		else if (raw >= GL2_PPL_WRC_MAX_RAW)
			next_raw = GL2_PPL_WRC_SAT;
		else
			next_raw = (uint16_t)(raw + 1U);

		uint16_t want = gl2_ppl_fte_make(GL2_PPL_TYPE_NORMAL, next_raw);

		if (__atomic_compare_exchange_n(&fte->type_wrc, &cur, want, 0,
						__ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
			return 0;
	}
}

static inline void gl2_ppl_fte_wrc_dec(struct gl2_ppl_fte *fte)
{
	uint16_t cur = __atomic_load_n(&fte->type_wrc, __ATOMIC_RELAXED);

	for (;;) {
		uint8_t t = gl2_ppl_fte_type(cur);
		uint16_t raw = gl2_ppl_fte_wrc_raw(cur);

		if (raw == GL2_PPL_WRC_ZERO || raw == GL2_PPL_WRC_SAT)
			return;
		uint16_t next_raw = (raw == 0U) ? GL2_PPL_WRC_ZERO : (uint16_t)(raw - 1U);
		uint16_t want = gl2_ppl_fte_make(t, next_raw);

		if (__atomic_compare_exchange_n(&fte->type_wrc, &cur, want, 0,
						__ATOMIC_RELEASE, __ATOMIC_RELAXED))
			return;
	}
}

static inline void gl2_ppl_l3_wrc_inc(uintptr_t base,
				      const struct gl2_ftpm_state *st,
				      uint64_t pa)
{
	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0)
		return;
	struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

	if (!fte)
		return;
	uint16_t cur = __atomic_load_n(&fte->type_wrc, __ATOMIC_RELAXED);

	for (;;) {
		uint8_t t = gl2_ppl_fte_type(cur);
		uint16_t raw = gl2_ppl_fte_wrc_raw(cur);
		uint16_t next_raw;

		if (raw == GL2_PPL_WRC_SAT)
			return;
		else if (raw == GL2_PPL_WRC_ZERO)
			next_raw = 0U;
		else if (raw >= GL2_PPL_WRC_MAX_RAW)
			next_raw = GL2_PPL_WRC_SAT;
		else
			next_raw = (uint16_t)(raw + 1U);

		uint16_t want = gl2_ppl_fte_make(t, next_raw);

		if (__atomic_compare_exchange_n(&fte->type_wrc, &cur, want, 0,
						__ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return;
	}
}

static inline void gl2_ppl_l3_wrc_dec(uintptr_t base,
				      const struct gl2_ftpm_state *st,
				      uint64_t pa)
{
	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0)
		return;
	struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

	if (fte)
		gl2_ppl_fte_wrc_dec(fte);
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

		if (v == 0xffffU)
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
 * Refuse mutating any entry on the pinned TTBR1 linear-map spine (L0/L1/L2)
 * or any Slot-8 PT_L3_KERN leaf pointing at a promoted PT page (only PT_DEMOTE
 * / S2_PT_DEMOTE may change a promoted PT page's linear-map leaf).
 */
static inline int gl2_ppl_check_kern_immutable(uintptr_t base,
					       const struct gl2_ftpm_state *st,
					       uint64_t entry_pa,
					       uint8_t entry_type,
					       uint64_t cur_val,
					       uint64_t new_val)
{
	if (!st->ppl.enforcing || cur_val == new_val)
		return 0;

	if (entry_type == GL2_PPL_TYPE_PT_L3_KERN &&
	    (cur_val & GL2_PTE_TYPE_MASK) == 3ULL &&
	    gl2_ppl_pte_sprr_slot(cur_val) == 8U) {
		uint64_t cur_pa = cur_val & GL2_PTE_ADDR_MASK;

		if (gl2_ppl_type_is_any_pt(gl2_ppl_get_type(base, st, cur_pa)))
			return -1;
	}

	if (!st->ppl.linear_spine_pinned)
		return 0;

	uint64_t page_pa = entry_pa & GL2_PTE_ADDR_MASK;
	uint32_t eidx = (uint32_t)((entry_pa & (GL2_FTPM_PAGE_SIZE - 1ULL)) >> 3);

	if (st->ppl.lin_l0_pa && page_pa == st->ppl.lin_l0_pa &&
	    eidx == st->ppl.lin_l0_idx)
		return -1;

	if (st->ppl.lin_l1_pa && page_pa == st->ppl.lin_l1_pa &&
	    eidx >= st->ppl.lin_l1_first && eidx <= st->ppl.lin_l1_last)
		return -1;

	for (uint32_t k = 0; k < st->ppl.lin_l2_count && k < GL2_PPL_L1_WRC_COUNT; k++) {
		if (page_pa == st->ppl.lin_l2_pa[k] &&
		    eidx >= st->ppl.lin_l2_first[k] && eidx <= st->ppl.lin_l2_last[k])
			return -1;
	}

	return 0;
}

static inline void gl2_ppl_maybe_tlbi_pt_remap(uintptr_t base,
					       const struct gl2_ftpm_state *st,
					       uint8_t entry_type,
					       uint64_t prev_val,
					       uint64_t new_val)
{
	if (!gl2_ppl_type_is_pt(entry_type) ||
	    gl2_ppl_type_is_pt_user(entry_type) ||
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

	const struct gl2_ppl_fte *fte0 = gl2_ppl_fte_ptr(base, st, idx_end - 1ULL);

	if (!fte0)
		return 0;

	const struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, 0ULL);
	uint64_t i = idx_start;

	for (; i + 4ULL <= idx_end; i += 4ULL) {
		uint16_t t = (uint16_t)(__atomic_load_n(&fte[i + 0ULL].type_wrc, __ATOMIC_RELAXED) |
					__atomic_load_n(&fte[i + 1ULL].type_wrc, __ATOMIC_RELAXED) |
					__atomic_load_n(&fte[i + 2ULL].type_wrc, __ATOMIC_RELAXED) |
					__atomic_load_n(&fte[i + 3ULL].type_wrc, __ATOMIC_RELAXED));
		if ((t & 0x0fU) != GL2_PPL_TYPE_NORMAL)
			return 0;
	}
	for (; i < idx_end; i++) {
		if (gl2_ppl_fte_type(__atomic_load_n(&fte[i].type_wrc, __ATOMIC_RELAXED)) !=
		    GL2_PPL_TYPE_NORMAL)
			return 0;
	}
	return 1;
}

static int gl2_ppl_validate_desc(uintptr_t base,
				 const struct gl2_ftpm_state *st,
				 uint8_t entry_type, uint64_t *val_inout,
				 uint32_t hint_level)
{
	uint64_t val = *val_inout;

	if (!(val & GL2_PTE_VALID))
		return 0;

	uint32_t level;

	if (gl2_ppl_type_is_pt(entry_type))
		level = gl2_ppl_pt_level(entry_type);
	else
		level = hint_level <= 3U ? hint_level : 3U;

	uint64_t dtype = val & GL2_PTE_TYPE_MASK;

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
			return -1;

		if (gl2_ppl_find_mmio(st, child_pa, GL2_FTPM_PAGE_SIZE) != NULL)
			return -1;

		if (st->ppl.enforcing) {
			if (gl2_ppl_type_is_pt_user(entry_type)) {
				uint8_t want = (level == 0U) ? GL2_PPL_TYPE_PT_L1_USER :
					       (level == 1U) ? GL2_PPL_TYPE_PT_L2_USER :
							       GL2_PPL_TYPE_PT_L3_USER;
				if (child_type != want)
					return -1;
			} else if (level == 2U) {
				if (!gl2_ppl_type_is_pt_l3(child_type))
					return -1;
			} else if (level == 1U) {
				if (child_type != GL2_PPL_TYPE_PT_L2 &&
				    child_type != GL2_PPL_TYPE_PT_L2_USER)
					return -1;
			} else {
				if (child_type != GL2_PPL_TYPE_PT_L1 &&
				    child_type != GL2_PPL_TYPE_PT_L1_USER)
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
			return -22;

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

		if (gl2_ppl_slot_is_gl2_reserved(slot))
			return -1;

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
					*val_inout = (val & ~(GL2_PTE_USER | GL2_PTE_WRITE |
							      GL2_PTE_PXN | GL2_PTE_UXN)) |
						     GL2_PTE_RDONLY;
				}
				return 0;
			}
			if (mmio->flags & GL2_PPL_MMIO_FLAG_DMA_GUARD) {
				if (exec || (val & GL2_PTE_USER))
					return -1;
				return 0;
			}
			if (writable || exec || !(mmio->flags & GL2_PPL_MMIO_FLAG_ALLOW_RO))
				return -1;
			return 0;
		}

		t = gl2_ppl_get_type(base, st, pa);
		if (t == GL2_PPL_TYPE_NORMAL)
			return 0;
		if (t == GL2_PPL_TYPE_MAILBOX)
			return exec ? -1 : 0;
		if (gl2_ppl_type_is_any_pt(t) || t == GL2_PPL_TYPE_RO_VIEW)
			return (writable || exec) ? -1 : 0;
		return -1;
	}

	return -22;
}

static inline int gl2_ppl_resolve_entry_pa(const struct gl2_ftpm_state *st,
					   uint64_t entry_va,
					   uint64_t *pa_out)
{
	if ((entry_va & 7ULL) != 0ULL)
		return -22;
#ifndef GL2_FTPM_HOST_TEST
	if (entry_va < 0xffff000000000000ULL)
		return -14;
#endif
	if (st->ppl.linear_spine_pinned && st->ppl.enforcing) {
		uint64_t lin_base = st->ppl.dram_base + st->ppl.linear_va_offset;

		if (entry_va >= lin_base && entry_va - lin_base < st->ppl.dram_size) {
			*pa_out = entry_va - st->ppl.linear_va_offset;
			return 0;
		}
	}
	return gl2_ppl_va_to_pa(entry_va, 1, pa_out);
}

static int gl2_ppl_check_entry_target(uintptr_t base,
				      const struct gl2_ftpm_state *st,
				      uint64_t entry_va,
				      uint64_t *entry_pa_out,
				      uint8_t *entry_type_out)
{
	uint64_t pa = 0;
	int rc = gl2_ppl_resolve_entry_pa(st, entry_va, &pa);

	if (rc != 0)
		return rc;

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

static inline int gl2_ppl_validate_and_ref_user_l3(uintptr_t base,
						   const struct gl2_ftpm_state *st,
						   uint64_t new_val,
						   int skip_wrc_inc,
						   int *did_inc_out,
						   struct gl2_ppl_fte **new_fte_out)
{
	*did_inc_out = 0;
	*new_fte_out = NULL;

	if (!(new_val & GL2_PTE_VALID))
		return 0;
	if ((new_val & GL2_PTE_TYPE_MASK) != 3ULL)
		return -22;

	uint32_t s = gl2_ppl_pte_sprr_slot(new_val);

	if (gl2_ppl_slot_is_gl2_reserved(s))
		return -1;

	int writable = gl2_ppl_slot_writable(new_val, s);

	if (!(new_val & GL2_PTE_USER) && (writable || !(new_val & GL2_PTE_PXN)))
		return -1;

	int exec = gl2_ppl_slot_executable(s);
	uint64_t pa = new_val & GL2_PTE_ADDR_MASK;
	const struct gl2_ppl_mmio_range *mmio = gl2_ppl_find_mmio(st, pa, GL2_FTPM_PAGE_SIZE);

	if (mmio) {
		if (mmio->flags & (GL2_PPL_MMIO_FLAG_GL2_MEDIATED | GL2_PPL_MMIO_FLAG_DMA_GUARD))
			return (exec || (new_val & GL2_PTE_USER)) ? -1 : 0;
		if (writable || exec || !(mmio->flags & GL2_PPL_MMIO_FLAG_ALLOW_RO))
			return -1;
		return 0;
	}

	if (st->ppl.carveout_size &&
	    pa >= st->ppl.carveout_pa &&
	    pa - st->ppl.carveout_pa < st->ppl.carveout_size) {
		uint64_t off = pa - st->ppl.carveout_pa;

		if (off >= GL2_FTPM_MBOX_OFF && off < GL2_FTPM_MBOX_OFF + GL2_FTPM_MBOX_SIZE)
			return exec ? -1 : 0;
		if (off >= GL2_FTPM_RO_OFF && off < GL2_FTPM_RO_OFF + GL2_FTPM_RO_SIZE)
			return (writable || exec) ? -1 : 0;
		return -1;
	}
	if (st->ppl.meta_size && st->ppl.meta_pa &&
	    pa >= st->ppl.meta_pa &&
	    pa - st->ppl.meta_pa < st->ppl.meta_size)
		return -1;

	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0)
		return 0;

	struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

	if (!fte)
		return -1;

	if (writable) {
		if (skip_wrc_inc) {
			uint8_t t = gl2_ppl_fte_type(
				__atomic_load_n(&fte->type_wrc, __ATOMIC_ACQUIRE));

			if (t == GL2_PPL_TYPE_NORMAL)
				return 0;
			if (t == GL2_PPL_TYPE_MAILBOX)
				return exec ? -1 : 0;
			return -1;
		}
		if (gl2_ppl_fte_wrc_inc_normal(fte) == 0) {
			*did_inc_out = 1;
			*new_fte_out = fte;
			return 0;
		}
		uint8_t t = gl2_ppl_fte_type(
			__atomic_load_n(&fte->type_wrc, __ATOMIC_ACQUIRE));

		if (t == GL2_PPL_TYPE_MAILBOX && !exec)
			return 0;
		return -1;
	}

	uint8_t t = gl2_ppl_fte_type(__atomic_load_n(&fte->type_wrc, __ATOMIC_ACQUIRE));

	if (t == GL2_PPL_TYPE_NORMAL)
		return 0;
	if (t == GL2_PPL_TYPE_MAILBOX || gl2_ppl_type_is_any_pt(t) ||
	    t == GL2_PPL_TYPE_RO_VIEW)
		return exec ? -1 : 0;
	return -1;
}

static inline struct gl2_ppl_fte *
gl2_ppl_try_pin_fast_l3(uintptr_t base, struct gl2_ftpm_state *st,
			uint32_t slot, uint64_t entry_va, uint8_t want_type,
			int *err_out)
{
	uint64_t entry_pa = 0;
	int rc = gl2_ppl_resolve_entry_pa(st, entry_va, &entry_pa);

	if (rc != 0) {
		*err_out = rc;
		return NULL;
	}

	uint64_t entry_idx = 0;

	if (gl2_ppl_pa_to_idx(st, entry_pa, &entry_idx) != 0) {
		*err_out = 0;
		return NULL;
	}

	struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, entry_idx);

	if (!fte) {
		*err_out = 0;
		return NULL;
	}
	if (gl2_ppl_fte_pin_type(fte, want_type, st, slot, entry_idx)) {
		*err_out = 0;
		return fte;
	}
	*err_out = 0;
	return NULL;
}

static int64_t gl2_ppl_op_write_pte(uintptr_t base, struct gl2_ftpm_state *st,
				    struct gl2_ftpm_ro_view *ro, uint32_t slot,
				    uint64_t entry_va, uint64_t new_val,
				    uint64_t level_hint)
{
	int err = 0;
	struct gl2_ppl_fte *entry_fte =
		gl2_ppl_try_pin_fast_l3(base, st, slot, entry_va,
					GL2_PPL_TYPE_PT_L3_USER, &err);

	if (err != 0) {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		return err;
	}
	if (entry_fte) {
		int did_inc = 0;
		struct gl2_ppl_fte *new_fte = NULL;
		int rc = gl2_ppl_validate_and_ref_user_l3(base, st, new_val, 0,
							  &did_inc, &new_fte);
		if (rc == 0) {
			uint64_t prev = gl2_ppl_xchg_u64(
				(volatile uint64_t *)(uintptr_t)entry_va, new_val);

			if (gl2_ppl_l3_leaf_writable(prev))
				gl2_ppl_l3_wrc_dec(base, st, prev & GL2_PTE_ADDR_MASK);
			gl2_ppl_count_pte_write(st, ro, slot);
		} else {
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		}
		gl2_ppl_fte_unpin_shared(entry_fte, st, slot);
		return rc;
	}

	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	int rc;

	gl2_ppl_kern_lock(st, slot);
	rc = gl2_ppl_check_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0) {
		uint64_t cur = *(const volatile uint64_t *)(uintptr_t)entry_va;

		rc = gl2_ppl_check_kern_immutable(base, st, entry_pa, entry_type,
						  cur, new_val);
	}
	if (rc == 0)
		rc = gl2_ppl_validate_desc(base, st, entry_type, &new_val,
					   (uint32_t)level_hint);
	if (rc == 0) {
		uint64_t prev = gl2_ppl_xchg_u64((volatile uint64_t *)(uintptr_t)entry_va,
						 new_val);

		gl2_ppl_wrc_account(base, st, entry_type, prev, new_val);
		gl2_ppl_maybe_tlbi_pt_remap(base, st, entry_type, prev, new_val);
		gl2_ppl_count_pte_write(st, ro, slot);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
	}
	gl2_ppl_kern_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_cmpxchg_pte(uintptr_t base, struct gl2_ftpm_state *st,
				      struct gl2_ftpm_ro_view *ro, uint32_t slot,
				      uint64_t entry_va, uint64_t old_val,
				      uint64_t new_val, uint64_t *out_x1)
{
	int err = 0;
	struct gl2_ppl_fte *entry_fte =
		gl2_ppl_try_pin_fast_l3(base, st, slot, entry_va,
					GL2_PPL_TYPE_PT_L3_USER, &err);

	if (err != 0) {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		return err;
	}
	if (entry_fte) {
		int new_w = gl2_ppl_l3_leaf_writable(new_val);
		int same_pa_w = new_w && gl2_ppl_l3_leaf_writable(old_val) &&
				((old_val & GL2_PTE_ADDR_MASK) == (new_val & GL2_PTE_ADDR_MASK));
		int did_inc = 0;
		struct gl2_ppl_fte *new_fte = NULL;
		int rc = gl2_ppl_validate_and_ref_user_l3(base, st, new_val, same_pa_w,
							  &did_inc, &new_fte);
		if (rc == 0) {
			uint64_t prev = gl2_ppl_cmpxchg_u64(
				(volatile uint64_t *)(uintptr_t)entry_va,
				old_val, new_val);

			if (!same_pa_w) {
				if (prev == old_val) {
					if (gl2_ppl_l3_leaf_writable(prev))
						gl2_ppl_l3_wrc_dec(base, st,
								   prev & GL2_PTE_ADDR_MASK);
				} else if (did_inc && new_fte) {
					gl2_ppl_fte_wrc_dec(new_fte);
				}
			}
			*out_x1 = prev;
			gl2_ppl_count_pte_write(st, ro, slot);
		} else {
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		}
		gl2_ppl_fte_unpin_shared(entry_fte, st, slot);
		return rc;
	}

	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	uint64_t prev = 0;
	int rc;

	gl2_ppl_kern_lock(st, slot);
	rc = gl2_ppl_check_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0) {
		uint64_t cur = *(const volatile uint64_t *)(uintptr_t)entry_va;

		if (cur == old_val)
			rc = gl2_ppl_check_kern_immutable(base, st, entry_pa, entry_type,
							  cur, new_val);
	}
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
		gl2_ppl_count_pte_write(st, ro, slot);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
	}
	gl2_ppl_kern_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_xchg_pte(uintptr_t base, struct gl2_ftpm_state *st,
				   struct gl2_ftpm_ro_view *ro, uint32_t slot,
				   uint64_t entry_va, uint64_t new_val,
				   uint64_t *out_x1)
{
	int err = 0;
	struct gl2_ppl_fte *entry_fte =
		gl2_ppl_try_pin_fast_l3(base, st, slot, entry_va,
					GL2_PPL_TYPE_PT_L3_USER, &err);

	if (err != 0) {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		return err;
	}
	if (entry_fte) {
		int did_inc = 0;
		struct gl2_ppl_fte *new_fte = NULL;
		int rc = gl2_ppl_validate_and_ref_user_l3(base, st, new_val, 0,
							  &did_inc, &new_fte);
		if (rc == 0) {
			uint64_t prev = gl2_ppl_xchg_u64(
				(volatile uint64_t *)(uintptr_t)entry_va, new_val);

			if (gl2_ppl_l3_leaf_writable(prev))
				gl2_ppl_l3_wrc_dec(base, st, prev & GL2_PTE_ADDR_MASK);
			*out_x1 = prev;
			gl2_ppl_count_pte_write(st, ro, slot);
		} else {
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		}
		gl2_ppl_fte_unpin_shared(entry_fte, st, slot);
		return rc;
	}

	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	uint64_t prev = 0;
	int rc;

	gl2_ppl_kern_lock(st, slot);
	rc = gl2_ppl_check_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0) {
		uint64_t cur = *(const volatile uint64_t *)(uintptr_t)entry_va;

		rc = gl2_ppl_check_kern_immutable(base, st, entry_pa, entry_type,
						  cur, new_val);
	}
	if (rc == 0)
		rc = gl2_ppl_validate_desc(base, st, entry_type, &new_val, 3U);
	if (rc == 0) {
		prev = gl2_ppl_xchg_u64((volatile uint64_t *)(uintptr_t)entry_va,
					new_val);
		gl2_ppl_wrc_account(base, st, entry_type, prev, new_val);
		gl2_ppl_maybe_tlbi_pt_remap(base, st, entry_type, prev, new_val);
		*out_x1 = prev;
		gl2_ppl_count_pte_write(st, ro, slot);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
	}
	gl2_ppl_kern_unlock(st, slot);
	return rc;
}

/*
 * Verify a caller-supplied batch request buffer [req_va, req_va + bytes) lies
 * strictly in NORMAL DRAM (never GL2 STATE/RO_VIEW/PT/MMIO) so batch reads and
 * MODE_CLEAR writebacks cannot act as a confused-deputy oracle or write.
 */
static int gl2_ppl_check_batch_buf(uintptr_t base,
				   const struct gl2_ftpm_state *st,
				   uint64_t req_va, uint64_t bytes,
				   int want_write)
{
	if (!bytes || (req_va & 7ULL) != 0ULL)
		return -22;
#ifndef GL2_FTPM_HOST_TEST
	if (req_va < 0xffff000000000000ULL)
		return -14;
#endif
	uint64_t start = req_va & ~(GL2_FTPM_PAGE_SIZE - 1ULL);
	uint64_t end = (req_va + bytes - 1ULL) & ~(GL2_FTPM_PAGE_SIZE - 1ULL);

	if (end < start)
		return -22;

	for (uint64_t va = start; ; va += GL2_FTPM_PAGE_SIZE) {
		uint64_t pa = 0;
		uint64_t idx = 0;
		int rc = gl2_ppl_va_to_pa(va, want_write, &pa);

		if (rc != 0)
			return rc;
		if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0)
			return -1;
		if (gl2_ppl_find_mmio(st, pa, GL2_FTPM_PAGE_SIZE) != NULL)
			return -1;
		if (gl2_ppl_get_type(base, st, pa) != GL2_PPL_TYPE_NORMAL)
			return -1;
		if (va == end)
			break;
	}
	return 0;
}

/*
 * Batched lock-free PT_L3_USER updater (up to GL2_PPL_BATCH_MAX = 128 entries,
 * matching ARM64 16 KiB CONT_PTES). Pins each PT_L3_USER page once across all
 * consecutive entries in that page and preserves hardware AF / DBM dirty bits
 * atomically in MODE_MODIFY_PROT.
 */
static int64_t gl2_ppl_op_write_pte_batch(uintptr_t base,
					  struct gl2_ftpm_state *st,
					  struct gl2_ftpm_ro_view *ro,
					  uint32_t slot, uint64_t req_va,
					  uint64_t count_mode, uint64_t flags,
					  uint64_t *out_x1)
{
	uint32_t count = (uint32_t)(count_mode & 0xffffU);
	uint32_t mode = (uint32_t)((count_mode >> 16) & 0xffffU);

	if (count == 0U || count > GL2_PPL_BATCH_MAX)
		return -22;
	if (mode > GL2_PPL_BATCH_MODE_CLEAR)
		return -22;
	if (mode == GL2_PPL_BATCH_MODE_MODIFY_PROT || mode == GL2_PPL_BATCH_MODE_CLEAR) {
		if (flags != 0ULL && flags != GL2_PTE_SW_DIRTY_SPRR)
			return -22;
	} else if (flags != 0ULL) {
		return -22;
	}

	if (mode == GL2_PPL_BATCH_MODE_CLEAR) {
		/*
		 * Contiguous single-page PT_L3_USER clear: a0 is the first
		 * entry VA (&ptep[0]). Never writes to any caller buffer;
		 * returns pte0 with folded AF and dirty bits in *out_x1.
		 */
		uint64_t entry_pa = 0;
		uint64_t off_in_page = req_va & (GL2_FTPM_PAGE_SIZE - 1ULL);

		if (off_in_page + (uint64_t)count * sizeof(uint64_t) > GL2_FTPM_PAGE_SIZE)
			return -22;

		int rc = gl2_ppl_resolve_entry_pa(st, req_va, &entry_pa);

		if (rc != 0) {
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
			return rc;
		}
		uint64_t page_pa = entry_pa & GL2_PTE_ADDR_MASK;
		uint64_t idx = 0;

		if (gl2_ppl_pa_to_idx(st, page_pa, &idx) != 0) {
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
			return -1;
		}
		struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

		if (!fte || !gl2_ppl_fte_pin_type(fte, GL2_PPL_TYPE_PT_L3_USER,
						  st, slot, idx)) {
			gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
			return -1;
		}

		volatile uint64_t *ptep = (volatile uint64_t *)(uintptr_t)req_va;
		uint64_t pte0 = 0ULL;
		uint64_t folded = 0ULL;

		for (uint32_t i = 0; i < count; i++) {
			uint64_t prev = gl2_ppl_xchg_u64(&ptep[i], 0ULL);

			if (gl2_ppl_l3_leaf_writable(prev))
				gl2_ppl_l3_wrc_dec(base, st, prev & GL2_PTE_ADDR_MASK);
			if (i == 0U) {
				pte0 = prev;
				folded = prev;
			}
			if ((pte0 & (GL2_PTE_VALID | GL2_PTE_PRESENT_INVALID)) != 0ULL) {
				if (prev & GL2_PTE_AF)
					folded |= GL2_PTE_AF;
				if (flags && ((prev & flags) ||
				    ((prev & GL2_PTE_VALID) && (prev & GL2_PTE_WRITE) &&
				     !(prev & GL2_PTE_RDONLY))))
					folded |= flags;
			}
		}

		gl2_ppl_fte_unpin_shared(fte, st, slot);
		gl2_ppl_count_pte_writes(st, ro, slot, count);
		if (out_x1)
			*out_x1 = folded;
		return 0;
	}

	uint64_t buf_bytes = (uint64_t)count * sizeof(struct gl2_ppl_pte_batch_entry);
	int rc = gl2_ppl_check_batch_buf(base, st, req_va, buf_bytes, 0);
	if (rc != 0) {
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
		return rc;
	}

	const struct gl2_ppl_pte_batch_entry *req =
		(const struct gl2_ppl_pte_batch_entry *)(uintptr_t)req_va;
	struct gl2_ppl_fte *pinned_fte = NULL;
	uint64_t pinned_page_pa = ~0ULL;
	uint64_t done = 0ULL;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t entry_va = req[i].entry_va;
		uint64_t new_val = req[i].new_val;
		uint64_t entry_pa = 0;

		rc = gl2_ppl_resolve_entry_pa(st, entry_va, &entry_pa);
		if (rc != 0)
			break;

		uint64_t page_pa = entry_pa & GL2_PTE_ADDR_MASK;

		if (page_pa != pinned_page_pa) {
			if (pinned_fte) {
				gl2_ppl_fte_unpin_shared(pinned_fte, st, slot);
				pinned_fte = NULL;
				pinned_page_pa = ~0ULL;
			}
			uint64_t idx = 0;

			if (gl2_ppl_pa_to_idx(st, page_pa, &idx) != 0) {
				rc = -1;
				break;
			}
			struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

			if (!fte ||
			    !gl2_ppl_fte_pin_type(fte, GL2_PPL_TYPE_PT_L3_USER,
						  st, slot, idx)) {
				rc = -1;
				break;
			}
			pinned_fte = fte;
			pinned_page_pa = page_pa;
		}

		volatile uint64_t *ptep = (volatile uint64_t *)(uintptr_t)entry_va;

		if (mode == GL2_PPL_BATCH_MODE_WRITE) {
			int did_inc = 0;
			struct gl2_ppl_fte *new_fte = NULL;

			rc = gl2_ppl_validate_and_ref_user_l3(base, st, new_val, 0,
							      &did_inc, &new_fte);
			if (rc != 0)
				break;
			uint64_t prev = gl2_ppl_xchg_u64(ptep, new_val);

			if (gl2_ppl_l3_leaf_writable(prev))
				gl2_ppl_l3_wrc_dec(base, st, prev & GL2_PTE_ADDR_MASK);
			done++;
		} else {
			/* GL2_PPL_BATCH_MODE_MODIFY_PROT */
			uint64_t cur = *ptep;
			int cur_present = ((cur & GL2_PTE_TYPE_MASK) == 3ULL) ||
					  (!(cur & GL2_PTE_VALID) && (cur & GL2_PTE_PRESENT_INVALID));
			int new_present = ((new_val & GL2_PTE_TYPE_MASK) == 3ULL) ||
					  (!(new_val & GL2_PTE_VALID) && (new_val & GL2_PTE_PRESENT_INVALID));

			if (!cur_present) {
				done++;
				continue;
			}
			if (!new_present ||
			    (cur & GL2_PTE_ADDR_MASK_4K) != (new_val & GL2_PTE_ADDR_MASK_4K)) {
				rc = -22;
				break;
			}

			int new_w = gl2_ppl_l3_leaf_writable(new_val);
			int did_inc = 0;
			struct gl2_ppl_fte *new_fte = NULL;

			for (;;) {
				uint64_t target = new_val;

				if (cur & GL2_PTE_AF)
					target |= GL2_PTE_AF;
				if (flags && ((cur & flags) ||
				    ((cur & GL2_PTE_VALID) && (cur & GL2_PTE_WRITE) &&
				     !(cur & GL2_PTE_RDONLY))))
					target |= flags;

				int cur_w = gl2_ppl_l3_leaf_writable(cur);
				int skip_inc = did_inc || (new_w && cur_w);
				int inc_now = 0;
				struct gl2_ppl_fte *fte_now = NULL;

				rc = gl2_ppl_validate_and_ref_user_l3(base, st, target,
								      skip_inc,
								      &inc_now, &fte_now);
				if (rc != 0) {
					if (did_inc && new_fte)
						gl2_ppl_fte_wrc_dec(new_fte);
					break;
				}
				if (inc_now) {
					did_inc = 1;
					new_fte = fte_now;
				}

				uint64_t prev = gl2_ppl_cmpxchg_u64(ptep, cur, target);

				if (prev == cur) {
					if (!did_inc && !new_w && cur_w)
						gl2_ppl_l3_wrc_dec(base, st,
								   cur & GL2_PTE_ADDR_MASK);
					else if (did_inc && cur_w && new_fte)
						gl2_ppl_fte_wrc_dec(new_fte);
					break;
				}
				cur = prev;
				if (!(((cur & GL2_PTE_TYPE_MASK) == 3ULL) ||
				      (!(cur & GL2_PTE_VALID) && (cur & GL2_PTE_PRESENT_INVALID))) ||
				    (cur & GL2_PTE_ADDR_MASK_4K) != (new_val & GL2_PTE_ADDR_MASK_4K)) {
					if (did_inc && new_fte)
						gl2_ppl_fte_wrc_dec(new_fte);
					rc = -11; /* -EAGAIN */
					break;
				}
			}
			if (rc != 0)
				break;
			done++;
		}
	}

	if (pinned_fte)
		gl2_ppl_fte_unpin_shared(pinned_fte, st, slot);
	if (done)
		gl2_ppl_count_pte_writes(st, ro, slot, done);
	if (rc != 0)
		gl2_ppl_atomic_inc_u64(&ro->ppl_pte_rejected);
	if (out_x1)
		*out_x1 = done;
	return rc;
}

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

	gl2_ppl_kern_lock(st, slot);

	rc = gl2_ppl_va_to_pa(linear_va, 0, &page_pa);
	if (rc != 0)
		goto out_kern;
	if ((page_pa & (GL2_FTPM_PAGE_SIZE - 1ULL)) != 0ULL) {
		rc = -22;
		goto out_kern;
	}

	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, page_pa, &idx) != 0) {
		rc = -34;
		goto out_kern;
	}

	struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

	if (!fte) {
		rc = -34;
		goto out_kern;
	}

	rc = gl2_ppl_check_entry_target(base, st, linear_pte_va, &pte_pa, &pte_page_type);
	if (rc != 0)
		goto out_kern;
	if (st->ppl.enforcing && pte_page_type != GL2_PPL_TYPE_PT_L3_KERN) {
		rc = -1;
		goto out_kern;
	}

	volatile uint64_t *ptep = (volatile uint64_t *)(uintptr_t)linear_pte_va;
	uint64_t cur = *ptep;

	if ((cur & GL2_PTE_TYPE_MASK) != 3ULL ||
	    (cur & GL2_PTE_ADDR_MASK) != page_pa) {
		rc = -22;
		goto out_kern;
	}

	if (gl2_ppl_block_wrc_nonzero(base, st, idx)) {
		rc = -16;
		goto out_kern;
	}

	gl2_ppl_fte_lock_excl(fte, st, slot, idx);

	uint16_t exp_raw = gl2_ppl_slot_writable(cur, gl2_ppl_pte_sprr_slot(cur)) ?
			   0U : GL2_PPL_WRC_ZERO;
	uint16_t exp_tw = gl2_ppl_fte_make(GL2_PPL_TYPE_NORMAL, exp_raw);
	uint16_t new_tw = gl2_ppl_fte_make(pt_type, GL2_PPL_WRC_ZERO);
	uint16_t obs = exp_tw;
	int cas_ok = __atomic_compare_exchange_n(&fte->type_wrc, &obs, new_tw, 0,
						 __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);

	if (!cas_ok && !st->ppl.enforcing && exp_raw == GL2_PPL_WRC_ZERO &&
	    obs == gl2_ppl_fte_make(GL2_PPL_TYPE_NORMAL, 0U)) {
		cas_ok = __atomic_compare_exchange_n(&fte->type_wrc, &obs, new_tw, 0,
						     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
	}
	if (!cas_ok) {
		gl2_ppl_fte_unlock_excl(fte, st, slot);
		rc = -16;
		goto out_kern;
	}

	uint64_t slot8 = (cur & ~(GL2_PTE_USER | GL2_PTE_WRITE | GL2_PTE_PXN | GL2_PTE_UXN)) |
			 GL2_PTE_RDONLY;

	*ptep = slot8;
	gl2_ppl_tlbi_va(linear_va);

	/*
	 * Once enforcing, every newly promoted PT page must be completely zero
	 * (checked after demoting its linear mapping to Slot 8 + TLBI under the
	 * exclusive FTE lock so no EL2 CPU can race to populate unvalidated
	 * entries before publication).
	 */
	if (st->ppl.enforcing) {
		const volatile uint64_t *p = (const volatile uint64_t *)(uintptr_t)linear_va;
		uint64_t nz = 0ULL;

		for (size_t i = 0; i < GL2_FTPM_PAGE_SIZE / sizeof(uint64_t); i += 4)
			nz |= p[i] | p[i + 1] | p[i + 2] | p[i + 3];
		if (nz != 0ULL) {
			*ptep = cur;
			gl2_ppl_tlbi_va(linear_va);
			__atomic_store_n(&fte->type_wrc, exp_tw, __ATOMIC_RELEASE);
			gl2_ppl_fte_unlock_excl(fte, st, slot);
			rc = -22;
			goto out_kern;
		}
	}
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
	gl2_ppl_fte_unlock_excl(fte, st, slot);
	rc = 0;

out_kern:
	gl2_ppl_kern_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_pt_demote(uintptr_t base, struct gl2_ftpm_state *st,
				    struct gl2_ftpm_ro_view *ro, uint32_t slot,
				    uint64_t linear_va, uint64_t linear_pte_va,
				    uint64_t *out_x1)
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

	gl2_ppl_kern_lock(st, slot);

	rc = gl2_ppl_va_to_pa(linear_va, 0, &page_pa);
	if (rc != 0)
		goto out_kern;

	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, page_pa, &idx) != 0) {
		rc = -22;
		goto out_kern;
	}

	struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

	if (!fte) {
		rc = -22;
		goto out_kern;
	}

	gl2_ppl_fte_lock_excl(fte, st, slot, idx);

	cur_type = gl2_ppl_fte_type(__atomic_load_n(&fte->type_wrc, __ATOMIC_RELAXED));
	if (!gl2_ppl_type_is_any_pt(cur_type)) {
		rc = -22;
		goto out_fte;
	}

	rc = gl2_ppl_check_entry_target(base, st, linear_pte_va, &pte_pa, &pte_page_type);
	if (rc != 0)
		goto out_fte;
	if (st->ppl.enforcing && pte_page_type != GL2_PPL_TYPE_PT_L3_KERN) {
		rc = -1;
		goto out_fte;
	}

	volatile uint64_t *ptep = (volatile uint64_t *)(uintptr_t)linear_pte_va;
	uint64_t cur = *ptep;

	if ((cur & GL2_PTE_TYPE_MASK) != 3ULL ||
	    (cur & GL2_PTE_ADDR_MASK) != page_pa ||
	    gl2_ppl_pte_sprr_slot(cur) != 8U) {
		rc = -22;
		goto out_fte;
	}

	const volatile uint64_t *entries = (const volatile uint64_t *)(uintptr_t)linear_va;

	for (size_t i = 0; i < GL2_FTPM_PAGE_SIZE / sizeof(uint64_t); i += 4) {
		uint64_t acc = entries[i + 0] | entries[i + 1] |
			       entries[i + 2] | entries[i + 3];

		if (acc) {
			if (out_x1)
				*out_x1 = (uint64_t)cur_type;
			rc = -16;
			goto out_fte;
		}
	}

	__atomic_store_n(&fte->type_wrc, gl2_ppl_fte_make(GL2_PPL_TYPE_NORMAL, 0U),
			 __ATOMIC_RELEASE);

	uint64_t slot3 = (cur & ~(GL2_PTE_RDONLY | GL2_PTE_USER)) |
			 GL2_PTE_PXN | GL2_PTE_UXN | GL2_PTE_WRITE;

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

out_fte:
	gl2_ppl_fte_unlock_excl(fte, st, slot);
out_kern:
	gl2_ppl_kern_unlock(st, slot);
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

	gl2_ppl_kern_lock(st, slot);
	uint32_t cnt = st->ppl.mmio_count;

	for (uint32_t i = 0; i < cnt && i < GL2_PPL_MAX_MMIO; i++) {
		if (st->ppl.mmio[i].base == pa_base && st->ppl.mmio[i].size == size) {
			st->ppl.mmio[i].kind = kind;
			st->ppl.mmio[i].flags = flags;
			goto out;
		}
	}
	if (cnt >= GL2_PPL_MAX_MMIO) {
		rc = -28;
		goto out;
	}
	struct gl2_ppl_mmio_range *r = &st->ppl.mmio[cnt];

	r->base = pa_base;
	r->size = size;
	r->kind = kind;
	r->flags = flags;
	if (pa_base + size > st->ppl.mmio_max_end)
		__atomic_store_n(&st->ppl.mmio_max_end, pa_base + size, __ATOMIC_RELAXED);
	__atomic_store_n(&st->ppl.mmio_count, cnt + 1U, __ATOMIC_RELEASE);
	ro->ppl_mmio_count = cnt + 1U;

out:
	gl2_ppl_kern_unlock(st, slot);
	return rc;
}

static void gl2_ppl_pin_linear_spine(uintptr_t base, struct gl2_ftpm_state *st)
{
	st->ppl.linear_spine_pinned = 0U;
	st->ppl.lin_l0_pa = 0ULL;
	st->ppl.lin_l1_pa = 0ULL;
	st->ppl.lin_l2_count = 0U;

#ifndef GL2_FTPM_HOST_TEST
	if (!st->ppl.has_linear_va_offset || !st->ppl.dram_size || !st->ppl.max_pages)
		return;

	uint64_t tcr = 0, ttbr1 = 0;

	asm volatile("mrs %0, tcr_el1" : "=r"(tcr));
	asm volatile("mrs %0, ttbr1_el1" : "=r"(ttbr1));

	uint64_t tg1 = (tcr >> 30) & 3ULL;
	uint64_t t1sz = (tcr >> 16) & 0x3fULL;

	if (tg1 != 1ULL || (t1sz != 16ULL && t1sz != 17ULL))
		return;

	uint64_t lin_start = st->ppl.dram_base + st->ppl.linear_va_offset;
	uint64_t lin_len = st->ppl.max_pages << 14;
	uint64_t lin_end = lin_start + lin_len;

	if (lin_start < 0xffff000000000000ULL || lin_end <= lin_start)
		return;

	uint64_t ttbr1_pa = ttbr1 & GL2_PTE_ADDR_MASK;
	uint64_t chk_pa = 0;
	uint64_t l1_pa = ttbr1_pa;

	if (t1sz == 16ULL) {
		uint64_t l0_first = (lin_start >> 47) & 1ULL;
		uint64_t l0_last = ((lin_end - 1ULL) >> 47) & 1ULL;

		if (l0_first != l0_last)
			return;
		if (gl2_ppl_get_type(base, st, ttbr1_pa) != GL2_PPL_TYPE_PT_L0)
			return;
		uint64_t l0_va = ttbr1_pa + st->ppl.linear_va_offset;

		if (gl2_ppl_va_to_pa(l0_va, 0, &chk_pa) != 0 || chk_pa != ttbr1_pa)
			return;
		uint64_t e0 = ((const volatile uint64_t *)(uintptr_t)l0_va)[l0_first];

		if ((e0 & GL2_PTE_TYPE_MASK) != 3ULL)
			return;
		l1_pa = e0 & GL2_PTE_ADDR_MASK;
		if (gl2_ppl_get_type(base, st, l1_pa) != GL2_PPL_TYPE_PT_L1)
			return;
		st->ppl.lin_l0_pa = ttbr1_pa;
		st->ppl.lin_l0_idx = (uint16_t)l0_first;
	} else {
		uint8_t rt = gl2_ppl_get_type(base, st, l1_pa);

		if (rt != GL2_PPL_TYPE_PT_L0 && rt != GL2_PPL_TYPE_PT_L1)
			return;
	}

	uint64_t l1_first = (lin_start >> 36) & 0x7ffULL;
	uint64_t l1_last = ((lin_end - 1ULL) >> 36) & 0x7ffULL;

	if (l1_last < l1_first || (l1_last - l1_first) >= GL2_PPL_L1_WRC_COUNT)
		return;

	uint64_t l1_va = l1_pa + st->ppl.linear_va_offset;

	if (gl2_ppl_va_to_pa(l1_va, 0, &chk_pa) != 0 || chk_pa != l1_pa)
		return;

	const volatile uint64_t *l1_tbl = (const volatile uint64_t *)(uintptr_t)l1_va;
	uint16_t l2_cnt = 0U;

	for (uint64_t i = l1_first; i <= l1_last; i++) {
		uint64_t e1 = l1_tbl[i];

		if ((e1 & GL2_PTE_TYPE_MASK) != 3ULL)
			return;
		uint64_t l2_pa = e1 & GL2_PTE_ADDR_MASK;

		if (gl2_ppl_get_type(base, st, l2_pa) != GL2_PPL_TYPE_PT_L2)
			return;
		uint64_t l2_va = l2_pa + st->ppl.linear_va_offset;

		if (gl2_ppl_va_to_pa(l2_va, 0, &chk_pa) != 0 || chk_pa != l2_pa)
			return;

		uint64_t f2 = (i == l1_first) ? ((lin_start >> 25) & 0x7ffULL) : 0ULL;
		uint64_t l2 = (i == l1_last) ? (((lin_end - 1ULL) >> 25) & 0x7ffULL) : 2047ULL;
		const volatile uint64_t *l2_tbl = (const volatile uint64_t *)(uintptr_t)l2_va;

		for (uint64_t j = f2; j <= l2; j++) {
			uint64_t e2 = l2_tbl[j];

			if (!e2)
				continue;
			if ((e2 & GL2_PTE_TYPE_MASK) != 3ULL)
				return;
			uint64_t l3_pa = e2 & GL2_PTE_ADDR_MASK;

			if (gl2_ppl_get_type(base, st, l3_pa) != GL2_PPL_TYPE_PT_L3_KERN)
				return;
		}
		st->ppl.lin_l2_pa[l2_cnt] = l2_pa;
		st->ppl.lin_l2_first[l2_cnt] = (uint16_t)f2;
		st->ppl.lin_l2_last[l2_cnt] = (uint16_t)l2;
		l2_cnt++;
	}

	st->ppl.lin_l1_pa = l1_pa;
	st->ppl.lin_l1_first = (uint16_t)l1_first;
	st->ppl.lin_l1_last = (uint16_t)l1_last;
	st->ppl.lin_l2_count = l2_cnt;
	st->ppl.linear_spine_pinned = 1U;
#else
	(void)base;
#endif
}

static void gl2_ppl_rebuild_wrc(uintptr_t base, struct gl2_ftpm_state *st)
{
	if (!st->ppl.has_linear_va_offset || !st->ppl.max_pages)
		return;

	uint32_t l2_len = 0U;
	uint16_t *l2 = gl2_ppl_l2_wrc_ptr(base, st, &l2_len);
	struct gl2_ppl_fte *ft = gl2_ppl_fte_ptr(base, st, 0ULL);

	if (!ft)
		return;

	for (uint64_t i = 0; i < st->ppl.max_pages; i++) {
		uint8_t t = gl2_ppl_fte_type(ft[i].type_wrc);

		ft[i].type_wrc = gl2_ppl_fte_make(t, GL2_PPL_WRC_ZERO);
	}
	if (l2) {
		for (uint32_t i = 0; i < l2_len; i++)
			l2[i] = 0U;
	}
	for (uint32_t i = 0; i < GL2_PPL_L1_WRC_COUNT; i++)
		st->ppl.l1_wrc[i] = 0U;

	for (uint64_t idx = 0; idx < st->ppl.max_pages; idx++) {
		uint8_t t = gl2_ppl_fte_type(ft[idx].type_wrc);

		if (!gl2_ppl_type_is_pt(t) || gl2_ppl_pt_level(t) == 0U)
			continue;

		uint64_t pt_pa = st->ppl.dram_base + (idx << 14);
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

	gl2_ppl_kern_lock(st, slot);
	if (!st->ppl.enforcing) {
		gl2_ppl_rebuild_wrc(base, st);
		gl2_ppl_pin_linear_spine(base, st);
	}
	st->ppl.enforcing = 1U;
	ro->ppl_enforcing = 1U;
	gl2_ppl_flush_cpu_counters(st, ro);
	gl2_ppl_kern_unlock(st, slot);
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
	if ((cur & 0x20ULL) || (cur & mask) == mask) {
		rb = cur;
	} else {
		cur |= mask;
		asm volatile("msr s3_6_c15_c1_2, %0\nisb\n" :: "r"(cur) : "memory");
		asm volatile("mrs %0, s3_6_c15_c1_2" : "=r"(rb));
	}
#endif
	gl2_ppl_kern_lock(st, slot);
	st->ppl.gxf_lock_val = rb;
	st->ppl.gxf_locked = (rb & ~1ULL) ? 1U : 0U;
	ro->ppl_gxf_config = rb;
	ro->ppl_gxf_locked = st->ppl.gxf_locked;
	gl2_ppl_kern_unlock(st, slot);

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
	gl2_ppl_kern_lock(st, slot);
	st->ppl.vmsa_lock_val = rb;
	st->ppl.vmsa_locked = rb ? 1U : 0U;
	ro->ppl_vmsa_lock = rb;
	ro->ppl_vmsa_locked = st->ppl.vmsa_locked;
	gl2_ppl_kern_unlock(st, slot);

	*out_x1 = rb;
	return 0;
}

static inline int gl2_ppl_validate_ttbr0_lockfree(uintptr_t base,
						  const struct gl2_ftpm_state *st,
						  uint64_t ttbr0)
{
	uint64_t pgd_pa = ttbr0 & GL2_PTE_ADDR_MASK;

	if (gl2_ppl_find_mmio(st, pgd_pa, GL2_FTPM_PAGE_SIZE) != NULL)
		return -1;

	uint8_t t = gl2_ppl_get_type(base, st, pgd_pa);

	if (t == GL2_PPL_TYPE_PRIVATE || t == GL2_PPL_TYPE_RO_VIEW ||
	    t == GL2_PPL_TYPE_MAILBOX || t == GL2_PPL_TYPE_RESERVED)
		return -1;

	if (st->ppl.enforcing &&
	    t != GL2_PPL_TYPE_PT_L0 && t != GL2_PPL_TYPE_PT_L1 &&
	    t != GL2_PPL_TYPE_PT_L0_USER && t != GL2_PPL_TYPE_PT_L1_USER)
		return -1;

	return 0;
}

static int64_t gl2_ppl_op_set_ttbr0(uintptr_t base, const struct gl2_ftpm_state *st,
				    uint64_t ttbr0, uint64_t *out_x1)
{
	int rc = gl2_ppl_validate_ttbr0_lockfree(base, st, ttbr0);

	if (rc != 0)
		return rc;

	uint64_t rb = ttbr0;
#ifndef GL2_FTPM_HOST_TEST
	asm volatile("msr ttbr0_el1, %0\nisb\n" :: "r"(ttbr0) : "memory");
	asm volatile("mrs %0, ttbr0_el1" : "=r"(rb));
#endif
	*out_x1 = rb;
	return 0;
}

static int64_t gl2_ppl_op_set_ttbr1(uint64_t ttbr1, uint64_t *out_x1)
{
	uint64_t rb = ttbr1;
#ifndef GL2_FTPM_HOST_TEST
	uint64_t cur = 0;

	asm volatile("mrs %0, ttbr1_el1" : "=r"(cur));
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
		return -1;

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
		return -1;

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

static int64_t gl2_ppl_op_switch_mm(uintptr_t base, const struct gl2_ftpm_state *st,
				    uint64_t reserved_ttbr0,
				    uint64_t new_ttbr0, uint64_t tg0_or_keep)
{
	int rc;

	if (tg0_or_keep != GL2_PPL_SWITCH_MM_KEEP_TG0 &&
	    (tg0_or_keep & ~GL2_TCR_TG0_MASK) != 0ULL)
		return -1;

	rc = gl2_ppl_validate_ttbr0_lockfree(base, st, reserved_ttbr0);
	if (rc != 0)
		return rc;

	rc = gl2_ppl_validate_ttbr0_lockfree(base, st, new_ttbr0);
	if (rc != 0) {
		/* Fail closed: switch to the validated empty reserved root. */
#ifndef GL2_FTPM_HOST_TEST
		asm volatile("msr ttbr0_el1, %0\nisb\n" :: "r"(reserved_ttbr0) : "memory");
#endif
		return rc;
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
	return rc;
}

static int64_t gl2_ppl_op_dma_check_pa(uintptr_t base,
				       const struct gl2_ftpm_state *st,
				       uint64_t pa, uint64_t size)
{
	if (!size || pa > UINT64_MAX - size)
		return -1;
	return gl2_ppl_block_range_clean(base, st, pa, size) ? 0 : -1;
}

static int64_t gl2_ppl_op_load_stage2(uintptr_t base,
				      const struct gl2_ftpm_state *st,
				      uint64_t vtcr, uint64_t vttbr)
{
	uint64_t pgd_pa = vttbr & GL2_PTE_ADDR_MASK;

	if (pgd_pa) {
		if (gl2_ppl_find_mmio(st, pgd_pa, GL2_FTPM_PAGE_SIZE) != NULL)
			goto fail_closed;
		uint8_t t = gl2_ppl_get_type(base, st, pgd_pa);

		if (t == GL2_PPL_TYPE_PRIVATE ||
		    t == GL2_PPL_TYPE_RO_VIEW ||
		    t == GL2_PPL_TYPE_MAILBOX ||
		    t == GL2_PPL_TYPE_RESERVED)
			goto fail_closed;
		if (st->ppl.enforcing && t != GL2_PPL_TYPE_S2_PT)
			goto fail_closed;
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

fail_closed:
#ifndef GL2_FTPM_HOST_TEST
	asm volatile("msr vttbr_el2, xzr\nisb\n" ::: "memory");
#else
	(void)vtcr;
#endif
	return -1;
}

static int gl2_ppl_check_s2_entry_target(uintptr_t base,
					 const struct gl2_ftpm_state *st,
					 uint64_t entry_va,
					 uint64_t *entry_pa_out,
					 uint8_t *entry_type_out)
{
	uint64_t pa = 0;
	int rc = gl2_ppl_resolve_entry_pa(st, entry_va, &pa);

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

	if ((level == 1U || level == 2U) && dtype == 1ULL) {
		uint64_t bsize = (level == 1U) ? GL2_L1_BLOCK_SIZE : GL2_L2_BLOCK_SIZE;
		uint64_t bpa = (val & GL2_PTE_ADDR_MASK) &
			       ((level == 1U) ? GL2_L1_BLOCK_MASK : GL2_L2_BLOCK_MASK);

		if (!gl2_ppl_block_range_clean(base, st, bpa, bsize))
			return -1;
		return 0;
	}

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

static inline int gl2_ppl_validate_and_ref_s2_l3(uintptr_t base,
						 const struct gl2_ftpm_state *st,
						 uint64_t new_val,
						 int skip_wrc_inc,
						 int *did_inc_out,
						 struct gl2_ppl_fte **new_fte_out)
{
	*did_inc_out = 0;
	*new_fte_out = NULL;

	if (!(new_val & GL2_PTE_VALID))
		return 0;
	if ((new_val & GL2_PTE_TYPE_MASK) != 3ULL)
		return -22;

	uint64_t pa = new_val & GL2_PTE_ADDR_MASK;

	if (gl2_ppl_find_mmio(st, pa, GL2_FTPM_PAGE_SIZE) != NULL)
		return -1;
	if (st->ppl.carveout_size &&
	    pa >= st->ppl.carveout_pa &&
	    pa - st->ppl.carveout_pa < st->ppl.carveout_size)
		return -1;
	if (st->ppl.meta_size && st->ppl.meta_pa &&
	    pa >= st->ppl.meta_pa &&
	    pa - st->ppl.meta_pa < st->ppl.meta_size)
		return -1;

	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, pa, &idx) != 0)
		return 0;

	struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

	if (!fte)
		return -1;

	if (new_val & GL2_S2PTE_WRITABLE) {
		if (skip_wrc_inc) {
			uint8_t t = gl2_ppl_fte_type(
				__atomic_load_n(&fte->type_wrc, __ATOMIC_ACQUIRE));
			return (t == GL2_PPL_TYPE_NORMAL) ? 0 : -1;
		}
		if (gl2_ppl_fte_wrc_inc_normal(fte) != 0)
			return -1;
		*did_inc_out = 1;
		*new_fte_out = fte;
		return 0;
	}

	uint8_t t = gl2_ppl_fte_type(__atomic_load_n(&fte->type_wrc, __ATOMIC_ACQUIRE));

	return (t == GL2_PPL_TYPE_NORMAL) ? 0 : -1;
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

/*
 * Bind an S2_PT page's immutable Stage-2 level in its unused 12-bit FTE
 * metadata field (S2_PT pages never hold writable mappings, so WRC is unused).
 * GL2_PPL_WRC_ZERO means unbound; values 0..3 represent bound Stage-2 levels.
 */
static inline int gl2_ppl_s2_bind_level(struct gl2_ppl_fte *fte, uint32_t level)
{
	if (!fte || level > 3U)
		return -22;

	uint16_t cur = __atomic_load_n(&fte->type_wrc, __ATOMIC_ACQUIRE);

	for (;;) {
		if (gl2_ppl_fte_type(cur) != GL2_PPL_TYPE_S2_PT)
			return -1;
		uint16_t raw = gl2_ppl_fte_wrc_raw(cur);

		if (raw == (uint16_t)level)
			return 0;
		if (raw != GL2_PPL_WRC_ZERO)
			return -1;
		uint16_t nxt = gl2_ppl_fte_make(GL2_PPL_TYPE_S2_PT, (uint16_t)level);

		if (__atomic_compare_exchange_n(&fte->type_wrc, &cur, nxt, 0,
						__ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
			return 0;
	}
}

static int64_t gl2_ppl_op_write_s2_pte(uintptr_t base, struct gl2_ftpm_state *st,
				       struct gl2_ftpm_ro_view *ro, uint32_t slot,
				       uint64_t entry_va, uint64_t new_val,
				       uint64_t level_u64)
{
	uint32_t level = (uint32_t)level_u64;

	if (level > 3U)
		return -22;

	if (level == 3U) {
		int err = 0;
		struct gl2_ppl_fte *entry_fte =
			gl2_ppl_try_pin_fast_l3(base, st, slot, entry_va,
						GL2_PPL_TYPE_S2_PT, &err);
		if (err != 0) {
			gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
			return err;
		}
		if (entry_fte) {
			int did_inc = 0;
			struct gl2_ppl_fte *new_fte = NULL;
			int rc = gl2_ppl_s2_bind_level(entry_fte, 3U);

			if (rc == 0)
				rc = gl2_ppl_validate_and_ref_s2_l3(base, st, new_val, 0,
								    &did_inc, &new_fte);
			if (rc == 0) {
				uint64_t prev = gl2_ppl_xchg_u64(
					(volatile uint64_t *)(uintptr_t)entry_va, new_val);

				if (gl2_ppl_s2_l3_writable(prev))
					gl2_ppl_l3_wrc_dec(base, st,
							   prev & GL2_PTE_ADDR_MASK);
				gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_writes);
			} else {
				gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
			}
			gl2_ppl_fte_unpin_shared(entry_fte, st, slot);
			return rc;
		}
	}

	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	int rc;

	gl2_ppl_kern_lock(st, slot);
	rc = gl2_ppl_check_s2_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0 && entry_type == GL2_PPL_TYPE_S2_PT) {
		uint64_t eidx = 0;

		if (gl2_ppl_pa_to_idx(st, entry_pa & GL2_PTE_ADDR_MASK, &eidx) == 0)
			rc = gl2_ppl_s2_bind_level(gl2_ppl_fte_ptr(base, st, eidx), level);
	}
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
	gl2_ppl_kern_unlock(st, slot);
	return rc;
}

static int64_t gl2_ppl_op_cmpxchg_s2_pte(uintptr_t base, struct gl2_ftpm_state *st,
					 struct gl2_ftpm_ro_view *ro, uint32_t slot,
					 uint64_t entry_va_lvl, uint64_t old_val,
					 uint64_t new_val, uint64_t *out_x1)
{
	uint32_t level = (uint32_t)(entry_va_lvl & 3ULL);
	uint64_t entry_va = entry_va_lvl & ~3ULL;

	if (level == 3U) {
		int err = 0;
		struct gl2_ppl_fte *entry_fte =
			gl2_ppl_try_pin_fast_l3(base, st, slot, entry_va,
						GL2_PPL_TYPE_S2_PT, &err);
		if (err != 0) {
			gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
			return err;
		}
		if (entry_fte) {
			int new_w = gl2_ppl_s2_l3_writable(new_val);
			int same_pa_w = new_w && gl2_ppl_s2_l3_writable(old_val) &&
					((old_val & GL2_PTE_ADDR_MASK) ==
					 (new_val & GL2_PTE_ADDR_MASK));
			int did_inc = 0;
			struct gl2_ppl_fte *new_fte = NULL;
			int rc = gl2_ppl_s2_bind_level(entry_fte, 3U);

			if (rc == 0)
				rc = gl2_ppl_validate_and_ref_s2_l3(base, st, new_val, same_pa_w,
								    &did_inc, &new_fte);
			if (rc == 0) {
				uint64_t prev = gl2_ppl_cmpxchg_u64(
					(volatile uint64_t *)(uintptr_t)entry_va,
					old_val, new_val);

				if (!same_pa_w) {
					if (prev == old_val) {
						if (gl2_ppl_s2_l3_writable(prev))
							gl2_ppl_l3_wrc_dec(base, st,
									   prev & GL2_PTE_ADDR_MASK);
					} else if (did_inc && new_fte) {
						gl2_ppl_fte_wrc_dec(new_fte);
					}
				}
				*out_x1 = prev;
				gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_writes);
			} else {
				gl2_ppl_atomic_inc_u64(&ro->ppl_s2_pte_rejected);
			}
			gl2_ppl_fte_unpin_shared(entry_fte, st, slot);
			return rc;
		}
	}

	uint64_t entry_pa = 0;
	uint8_t entry_type = 0;
	uint64_t prev = 0;
	int rc;

	gl2_ppl_kern_lock(st, slot);
	rc = gl2_ppl_check_s2_entry_target(base, st, entry_va, &entry_pa, &entry_type);
	if (rc == 0 && entry_type == GL2_PPL_TYPE_S2_PT) {
		uint64_t eidx = 0;

		if (gl2_ppl_pa_to_idx(st, entry_pa & GL2_PTE_ADDR_MASK, &eidx) == 0)
			rc = gl2_ppl_s2_bind_level(gl2_ppl_fte_ptr(base, st, eidx), level);
	}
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
	gl2_ppl_kern_unlock(st, slot);
	return rc;
}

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

	gl2_ppl_kern_lock(st, slot);

	rc = gl2_ppl_va_to_pa(linear_va, 0, &page_pa);
	if (rc != 0)
		goto out_kern;

	uint64_t idx = 0;

	if (gl2_ppl_pa_to_idx(st, page_pa, &idx) != 0) {
		rc = -22;
		goto out_kern;
	}

	struct gl2_ppl_fte *fte = gl2_ppl_fte_ptr(base, st, idx);

	if (!fte) {
		rc = -22;
		goto out_kern;
	}

	gl2_ppl_fte_lock_excl(fte, st, slot, idx);

	uint16_t s2_tw = __atomic_load_n(&fte->type_wrc, __ATOMIC_RELAXED);

	if (gl2_ppl_fte_type(s2_tw) != GL2_PPL_TYPE_S2_PT) {
		rc = -22;
		goto out_fte;
	}
	uint16_t bound_level = gl2_ppl_fte_wrc_raw(s2_tw);
	(void)level_hint;

	rc = gl2_ppl_check_entry_target(base, st, linear_pte_va, &pte_pa, &pte_page_type);
	if (rc != 0)
		goto out_fte;
	if (st->ppl.enforcing && pte_page_type != GL2_PPL_TYPE_PT_L3_KERN) {
		rc = -1;
		goto out_fte;
	}

	volatile uint64_t *ptep = (volatile uint64_t *)(uintptr_t)linear_pte_va;
	uint64_t cur = *ptep;

	if ((cur & GL2_PTE_TYPE_MASK) != 3ULL ||
	    (cur & GL2_PTE_ADDR_MASK) != page_pa ||
	    gl2_ppl_pte_sprr_slot(cur) != 8U) {
		rc = -22;
		goto out_fte;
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
			if (dtype == 3ULL && bound_level == 3U && (v & GL2_S2PTE_WRITABLE)) {
				uint64_t target = v & GL2_PTE_ADDR_MASK;

				if (gl2_ppl_get_type(base, st, target) == GL2_PPL_TYPE_NORMAL)
					gl2_ppl_l3_wrc_dec(base, st, target);
			} else if (dtype == 1ULL && (v & GL2_S2PTE_WRITABLE)) {
				if (bound_level == 1U) {
					uint64_t bpa = (v & GL2_PTE_ADDR_MASK) & GL2_L1_BLOCK_MASK;

					gl2_ppl_block_wrc_update(st, bpa, GL2_L1_BLOCK_SIZE, 22U,
								 st->ppl.l1_wrc,
								 GL2_PPL_L1_WRC_COUNT, -1);
				} else if (bound_level == 2U) {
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

	__atomic_store_n(&fte->type_wrc, gl2_ppl_fte_make(GL2_PPL_TYPE_NORMAL, 0U),
			 __ATOMIC_RELEASE);

	uint64_t slot3 = (cur & ~(GL2_PTE_RDONLY | GL2_PTE_USER)) |
			 GL2_PTE_PXN | GL2_PTE_UXN | GL2_PTE_WRITE;

	*ptep = slot3;
	gl2_ppl_tlbi_va(linear_va);
	if (st->ppl.s2_pt_pages > 0)
		st->ppl.s2_pt_pages--;
	ro->ppl_s2_pt_pages = st->ppl.s2_pt_pages;
	rc = 0;

out_fte:
	gl2_ppl_fte_unlock_excl(fte, st, slot);
out_kern:
	gl2_ppl_kern_unlock(st, slot);
	return rc;
}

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

	gl2_ppl_kern_lock(st, slot);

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
		rc = 0;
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
	gl2_ppl_kern_unlock(st, slot);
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
			if (off >= 0x1000ULL && off < 0x1400ULL) {
				if (st->ppl.enforcing && (val & (0x2U | 0x4U)))
					return -1;
				return 0;
			}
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

		if (off >= 0x100ULL && off < 0x140ULL) {
			if (st->ppl.enforcing && (val & ((1U << 8) | (1U << 12))))
				return -1;
			return 0;
		}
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

		if (off >= paddr_base && off < paddr_base + 64ULL) {
			if (val != 0U) {
				uint64_t s_pa = (uint64_t)val << 12;

				if (!gl2_ppl_block_range_clean(base, st, s_pa,
							       GL2_FTPM_PAGE_SIZE))
					return -1;
			}
			return 0;
		}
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
		gl2_ppl_count_mmio_write(st, ro, slot);
	} else {
		gl2_ppl_atomic_inc_u64(&ro->ppl_mmio_rejected);
	}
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
	case GL2_PPL_OP_WRITE_PTE:
		return gl2_ppl_op_write_pte(base, st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_WRITE_PTE_BATCH:
		return gl2_ppl_op_write_pte_batch(base, st, ro, slot, arg0, arg1, arg2, out_x1);

	case GL2_PPL_OP_CMPXCHG_PTE:
		return gl2_ppl_op_cmpxchg_pte(base, st, ro, slot, arg0, arg1, arg2, out_x1);

	case GL2_PPL_OP_XCHG_PTE:
		return gl2_ppl_op_xchg_pte(base, st, ro, slot, arg0, arg1, out_x1);

	case GL2_PPL_OP_SWITCH_MM:
		return gl2_ppl_op_switch_mm(base, st, arg0, arg1, arg2);

	case GL2_PPL_OP_MMIO_WRITE32:
		return gl2_ppl_op_mmio_write32(base, st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_PT_PROMOTE:
		return gl2_ppl_op_pt_promote(base, st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_PT_DEMOTE:
		return gl2_ppl_op_pt_demote(base, st, ro, slot, arg0, arg1, out_x1);

	case GL2_PPL_OP_INFO: {
		uint64_t caps = GL2_PPL_CAP_PRESENT;

		gl2_ppl_flush_cpu_counters(st, ro);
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
		return gl2_ppl_op_set_ttbr0(base, st, arg0, out_x1);

	case GL2_PPL_OP_REGISTER_MMIO:
		return gl2_ppl_op_register_mmio(st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_SET_ENFORCE:
		return gl2_ppl_op_set_enforce(base, st, ro, slot, arg0);

	case GL2_PPL_OP_WRITE_HCR:
		return gl2_ppl_op_write_hcr(arg0);

	case GL2_PPL_OP_QUERY_PA: {
		const struct gl2_ppl_mmio_range *r =
			gl2_ppl_find_mmio(st, arg0, GL2_FTPM_PAGE_SIZE);

		return r ? (int64_t)(0x100U | r->kind)
			 : (int64_t)gl2_ppl_get_type(base, st, arg0);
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

	case GL2_PPL_OP_DMA_CHECK_PA:
		return gl2_ppl_op_dma_check_pa(base, st, arg0, arg1);

	case GL2_PPL_OP_LOAD_STAGE2:
		return gl2_ppl_op_load_stage2(base, st, arg0, arg1);

	case GL2_PPL_OP_WRITE_HCRX:
		return gl2_ppl_op_write_hcrx(arg0);

	case GL2_PPL_OP_WRITE_S2_PTE:
		return gl2_ppl_op_write_s2_pte(base, st, ro, slot, arg0, arg1, arg2);

	case GL2_PPL_OP_CMPXCHG_S2_PTE:
		return gl2_ppl_op_cmpxchg_s2_pte(base, st, ro, slot, arg0, arg1, arg2, out_x1);

	case GL2_PPL_OP_LOCK_MMIO_VA:
		return gl2_ppl_op_lock_mmio_va(base, st, ro, slot, arg0, arg1);

	case GL2_PPL_OP_S2_PT_DEMOTE:
		return gl2_ppl_op_s2_pt_demote(base, st, ro, slot, arg0, arg1, arg2);

	default:
		return -38;
	}
}

#endif /* __GL2_PPL_H__ */
