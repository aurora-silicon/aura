/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Self-contained, freestanding DMA isolation core for the GL2 page-table
 * monitor. Compiles both into the position-independent AArch64 GL2 monitor
 * binary (zero .data/.bss/.got/.rela) and into the host unit-test harness
 * (-DGL2_PT_HOST).
 *
 * Enforced invariants:
 *   1. DART page-table pages (GL2_PT_FRAME_DART_PT) are kernel-RO and
 *      non-executable in Stage-1 and Stage-2, zero-verified on promotion,
 *      and may only be demoted back to ORDINARY when unreferenced by any
 *      parent DART table (ref_cnt == 0), empty (valid_cnt == 0), and
 *      unpinned by any hardware DART TTBR (aux_cnt == 0).
 *   2. DART branch entries (levels 1 and 2) may only point to child
 *      GL2_PT_FRAME_DART_PT frames at level + 1 with matching DART1/DART2
 *      format. DART leaf entries (level 3) may only target ORDINARY RAM
 *      (acquiring a frame refcount so mapped DMA buffers cannot be retyped
 *      to PT/KERNEL_EXEC/DART_PT while live) or, when explicitly flagged
 *      GL2_PT_DART_PTE_F_MMIO, non-RAM MMIO outside monitor and registered
 *      DMA control windows.
 *   3. Registered DART and SART MMIO windows cannot be mapped writable in
 *      Stage-1 or mapped at all in Stage-2; mediated 32-bit writes verify
 *      that mmio_va translates in kernel_root_pa to a GL2-RW / EL2-RO leaf
 *      inside the registered window before enforcing TCR bypass rejection,
 *      TTBR DART_PT root pinning, and SART ORDINARY-RAM bounds.
 */

#include "gl2_pt_dma.h"

/* DART PTE format constants (matching drivers/iommu/io-pgtable-dart.c) */
#define GL2_DART_PTE_VALID		(1ULL << 0)
#define GL2_DART1_PADDR_MASK		0x0000000FFFFFF000ULL /* bits [35:12] */
#define GL2_DART1_MAX_PA		(1ULL << 36)
#define GL2_DART2_PADDR_MASK		0x0000003FFFFFFC00ULL /* bits [37:10] */
#define GL2_DART2_PADDR_SHIFT		4U
#define GL2_DART2_MAX_PA		(1ULL << 42)

/* DART MMIO register windows */
#define GL2_DART1_STREAM_CMD		0x20ULL
#define GL2_DART1_STREAM_CMD_BUSY	(1U << 2)
#define GL2_DART1_STREAM_CMD_INV	(1U << 20)
#define GL2_DART1_STREAM_SEL0		0x34ULL
#define GL2_DART1_STREAM_SEL1		0x38ULL
#define GL2_DART1_TCR_BASE		0x100ULL
#define GL2_DART1_TCR_END		0x140ULL
#define GL2_DART1_USB4_TCR_END		0x200ULL
#define GL2_DART1_TCR_BYPASS_MASK	((1U << 8) | (1U << 12))
#define GL2_DART1_TTBR_BASE		0x200ULL
#define GL2_DART1_TTBR_END		0x300ULL
#define GL2_DART1_USB4_TTBR_BASE	0x400ULL
#define GL2_DART1_USB4_TTBR_END		0x800ULL
#define GL2_DART1_TTBR_VALID		(1U << 31)

#define GL2_DART2_TLB_CMD		0x80ULL
#define GL2_DART2_TLB_CMD_BUSY		(1U << 31)
#define GL2_DART2_TLB_CMD_RANGE		(1U << 14)
#define GL2_DART2_TLB_CMD_OP_SHIFT	8U
#define GL2_DART2_TLB_CMD_OP_MASK	0x7U
#define GL2_DART2_TLB_CMD_OP_ALL	0U
#define GL2_DART2_TLB_CMD_OP_SID	1U
#define GL2_DART2_TLB_CMD_SID_MASK	0xFFU
#define GL2_DART2_TCR_BASE		0x1000ULL
#define GL2_DART2_TCR_END		0x1400ULL
#define GL2_DART2_TCR_BYPASS_MASK	(0x2U | 0x4U)
#define GL2_DART2_TTBR_BASE		0x1400ULL
#define GL2_DART2_TTBR_END		0x1800ULL
#define GL2_DART2_TTBR_VALID		(1U << 0)

#define GL2_DART_TLBI_POLL_MAX		1000000U

/* SART MMIO register windows (16 entries x 4 bytes each) */
#define GL2_SART_CFG_END		0x40ULL
#define GL2_SART_V023_PADDR_BASE	0x40ULL
#define GL2_SART_V3_SIZE_BASE		0x80ULL
#define GL2_SART_V4_PADDR_BASE		0x60ULL
#define GL2_SART_V4_SIZE_BASE		0xC0ULL
#define GL2_SART_ARRAY_BYTES		64ULL
#define GL2_SART_SHIFT			12U

/* Packed ttbr_pins[] encoding: [63:32]=pfn, [31:16]=reg_off, [15:8]=mmio_idx, [1]=zombie, [0]=used */
#define GL2_TTBR_PIN_USED		(1ULL << 0)
#define GL2_TTBR_PIN_ZOMBIE		(1ULL << 1)
#define GL2_TTBR_PIN_IDX_SHIFT		8U
#define GL2_TTBR_PIN_IDX_MASK		(0xFFULL << 8)
#define GL2_TTBR_PIN_OFF_SHIFT		16U
#define GL2_TTBR_PIN_OFF_MASK		(0xFFFFULL << 16)
#define GL2_TTBR_PIN_PFN_SHIFT		32U
#define GL2_TTBR_PIN_KEY_MASK		(GL2_TTBR_PIN_USED | \
					 GL2_TTBR_PIN_IDX_MASK | \
					 GL2_TTBR_PIN_OFF_MASK)

/* Packed tlbi_pins[].pfn_and_kind bits */
#define GL2_TLBI_PIN_PFN_MASK		0x3FFFFFFFU
#define GL2_TLBI_PIN_DART_PT		(1U << 30)
#define GL2_TLBI_PIN_AUX		(1U << 31)

/* Non-root DART_PT parent PFN capacity (26 bits = 1 TiB RAM) */
#define GL2_DART_PARENT_PFN_MAX		(1ULL << 26)

static inline void gl2_dma_cpu_relax(void)
{
#ifdef GL2_PT_HOST
#if defined(__x86_64__) || defined(__i386__)
	__asm__ volatile("pause" ::: "memory");
#elif defined(__aarch64__)
	__asm__ volatile("yield" ::: "memory");
#endif
#else
	__asm__ volatile("yield" ::: "memory");
#endif
}

static inline void gl2_dma_tlbi_all(struct gl2_pt_state *pt)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->tlbi_all)
		pt->host_ops->tlbi_all(pt->host_opaque);
#else
	(void)pt;
	__asm__ volatile("dsb ish\n\t"
			 "tlbi alle2is\n\t"
			 "tlbi alle1is\n\t"
			 "dsb ish\n\t"
			 "isb\n\t"
			 ::: "memory");
#endif
}

static inline uint64_t *gl2_dma_frames(const struct gl2_pt_state *pt)
{
	return (uint64_t *)pt->frame_table_va;
}

static inline bool gl2_dma_pa_in_ram(const struct gl2_pt_state *pt, uint64_t pa)
{
	return pa >= pt->boot.ram_base &&
	       (pa - pt->boot.ram_base) < pt->boot.ram_size;
}

static inline bool gl2_dma_range_in_ram(const struct gl2_pt_state *pt,
					uint64_t pa, uint64_t size)
{
	if (size == 0 || pa < pt->boot.ram_base)
		return false;
	uint64_t off = pa - pt->boot.ram_base;

	return off <= pt->boot.ram_size && size <= (pt->boot.ram_size - off);
}

static inline bool gl2_dma_ranges_overlap(uint64_t a_start, uint64_t a_size,
					  uint64_t b_start, uint64_t b_size)
{
	if (a_size == 0 || b_size == 0)
		return false;
	uint64_t a_last = (a_start > UINT64_MAX - (a_size - 1ULL)) ?
			  UINT64_MAX : a_start + (a_size - 1ULL);
	uint64_t b_last = (b_start > UINT64_MAX - (b_size - 1ULL)) ?
			  UINT64_MAX : b_start + (b_size - 1ULL);

	return a_start <= b_last && b_start <= a_last;
}

static inline uint64_t gl2_dma_pa_to_pfn(const struct gl2_pt_state *pt, uint64_t pa)
{
	return (pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT;
}

static inline void *gl2_dma_pa_to_va(const struct gl2_pt_state *pt, uint64_t pa)
{
	return (void *)(pt->phys_map_va_base + (uintptr_t)(pa - pt->boot.ram_base));
}

static inline struct gl2_pt_cpu_state *gl2_dma_cpu(struct gl2_pt_state *pt,
						   uint32_t cpu_id)
{
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return NULL;
	return &pt->cpus[cpu_id];
}

static inline bool gl2_dma_full_active(const struct gl2_pt_state *pt)
{
	return pt != NULL &&
	       pt->magic == GL2_PT_STATE_MAGIC &&
	       pt->mode == GL2_PT_MODE_FULL &&
	       pt->frame_table_va != 0 &&
	       __atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0;
}

static inline void gl2_dma_lock_acquire(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	uint32_t token = cpu_id + 1U;

	for (;;) {
		uint32_t expected = 0;

		if (__atomic_compare_exchange_n(&pt->dma.lock, &expected, token,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
			return;
		gl2_dma_cpu_relax();
	}
}

static inline void gl2_dma_lock_release(struct gl2_pt_state *pt)
{
	__atomic_store_n(&pt->dma.lock, 0U, __ATOMIC_RELEASE);
}

void gl2_pt_dma_abort_cleanup(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || cpu_id >= GL2_PT_MAX_CPUS)
		return;
	if (__atomic_load_n(&pt->dma.lock, __ATOMIC_RELAXED) == cpu_id + 1U)
		gl2_dma_lock_release(pt);
}

/* Lock-free MMIO overlap check for Stage-1 and Stage-2 leaf validators */
bool gl2_pt_dma_mmio_overlaps(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || size == 0)
		return false;

	uint32_t cnt = __atomic_load_n(&pt->dma.mmio_count, __ATOMIC_ACQUIRE);

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		if (gl2_dma_ranges_overlap(pa, size,
					   pt->dma.mmio[i].pa_base,
					   pt->dma.mmio[i].size))
			return true;
	}
	return false;
}

/* --- Frame lock & refcount helpers --- */

static uint64_t gl2_dma_lock_type_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, cur | GL2_FR_TYPE_LOCK,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
			return cur | GL2_FR_TYPE_LOCK;
	}
}

static inline void gl2_dma_unlock_type_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	__atomic_fetch_and(&gl2_dma_frames(pt)[pfn], ~GL2_FR_TYPE_LOCK, __ATOMIC_RELEASE);
}

static int gl2_dma_lock_dart_pt_frame(struct gl2_pt_state *pt, uint64_t pfn,
				      uint64_t *fr_out)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (cur & (GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK)) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_DART_PT || gl2_fr_is_frozen(cur))
			return GL2_PT_ERR_ACCES;
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, cur | GL2_FR_PT_LOCK,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
			if (fr_out)
				*fr_out = cur | GL2_FR_PT_LOCK;
			return GL2_PT_OK;
		}
	}
}

static inline void gl2_dma_unlock_dart_pt_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	__atomic_fetch_and(&gl2_dma_frames(pt)[pfn], ~GL2_FR_PT_LOCK, __ATOMIC_RELEASE);
}

static int gl2_dma_lock_dart_pt_for_retype(struct gl2_pt_state *pt, uint64_t pfn,
					   uint64_t *fr_out)
{
	uint64_t *frames = gl2_dma_frames(pt);
	const uint64_t both = GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK;

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_DART_PT)
			return GL2_PT_ERR_INVAL;
		if (gl2_fr_is_frozen(cur))
			return GL2_PT_ERR_ACCES;
		if (cur & GL2_FR_PT_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, cur | both,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
			if (fr_out)
				*fr_out = cur | both;
			return GL2_PT_OK;
		}
	}
}

static inline void gl2_dma_unlock_dart_pt_for_retype(struct gl2_pt_state *pt, uint64_t pfn)
{
	__atomic_fetch_and(&gl2_dma_frames(pt)[pfn],
			   ~(GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK), __ATOMIC_RELEASE);
}

static inline void gl2_dma_adjust_valid_cnt(struct gl2_pt_state *pt, uint64_t pfn,
					    bool old_valid, bool new_valid)
{
	uint64_t *frames = gl2_dma_frames(pt);

	if (!old_valid && new_valid)
		__atomic_fetch_add(&frames[pfn], 1ULL << GL2_FR_VALID_SHIFT, __ATOMIC_RELAXED);
	else if (old_valid && !new_valid)
		__atomic_fetch_sub(&frames[pfn], 1ULL << GL2_FR_VALID_SHIFT, __ATOMIC_RELAXED);
}

static void gl2_dma_release_frame_ref(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
		uint64_t ref = gl2_fr_ref_cnt(cur);

		if (ref == 0)
			return;
		uint64_t next = gl2_fr_with_ref_cnt(cur, ref - 1ULL);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_RELEASE, __ATOMIC_RELAXED))
			return;
	}
}

static int gl2_dma_pin_dart_root(struct gl2_pt_state *pt, uint64_t pfn, bool expect_dart2)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_DART_PT ||
		    !gl2_fr_is_root(cur) ||
		    gl2_fr_is_dart2(cur) != expect_dart2)
			return GL2_PT_ERR_ACCES;

		uint32_t aux = gl2_fr_aux_cnt(cur);

		if ((uint64_t)aux >= GL2_FR_AUX_MAX)
			return GL2_PT_ERR_OVERFLOW;

		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(aux + 1U)) << GL2_FR_AUX_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static void gl2_dma_unpin_dart_root(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
		uint32_t aux = gl2_fr_aux_cnt(cur);

		if (aux == 0)
			return;
		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(aux - 1U)) << GL2_FR_AUX_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_RELEASE, __ATOMIC_RELAXED))
			return;
	}
}

static void gl2_dma_unlink_child_dart_pt(struct gl2_pt_state *pt, uint64_t child_pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[child_pfn], __ATOMIC_RELAXED);

		if (gl2_fr_type(cur) != GL2_PT_FRAME_DART_PT || gl2_fr_is_root(cur))
			return;
		uint64_t next = cur & ~(GL2_FR_REF_MASK | GL2_FR_AUX_MASK);

		if (__atomic_compare_exchange_n(&frames[child_pfn], &cur, next,
						false, __ATOMIC_RELEASE, __ATOMIC_RELAXED))
			return;
	}
}

static bool gl2_dma_child_dart_pt_parent(uint64_t fr, uint64_t *parent_pfn_out)
{
	uint32_t ref = (uint32_t)gl2_fr_ref_cnt(fr);

	if ((ref & 1U) == 0U)
		return false;
	*parent_pfn_out = ((uint64_t)(ref >> 1)) |
			  (((uint64_t)(gl2_fr_aux_cnt(fr) & 3U)) << 24);
	return true;
}

static uint32_t gl2_dma_ttbr_slot_sid(const struct gl2_pt_state *pt, uint64_t entry)
{
	uint32_t mmio_idx = (uint32_t)((entry & GL2_TTBR_PIN_IDX_MASK) >> GL2_TTBR_PIN_IDX_SHIFT);
	uint64_t reg_off = (entry & GL2_TTBR_PIN_OFF_MASK) >> GL2_TTBR_PIN_OFF_SHIFT;
	uint32_t flags = (mmio_idx < GL2_PT_MAX_DMA_MMIO) ? pt->dma.mmio[mmio_idx].flags : 0U;

	if (flags & GL2_PT_DART_MMIO_F_T8110)
		return (uint32_t)((reg_off - GL2_DART2_TTBR_BASE) >> 2);
	if (flags & GL2_PT_DART_MMIO_F_T8020_USB4)
		return (uint32_t)((reg_off - GL2_DART1_USB4_TTBR_BASE) >> 4);
	return (uint32_t)((reg_off - GL2_DART1_TTBR_BASE) >> 4);
}

static bool gl2_dma_table_need_pins_locked(const struct gl2_pt_state *pt,
					   uint64_t table_pfn,
					   uint64_t need_pins[4])
{
	const uint64_t *frames = gl2_dma_frames(pt);
	uint64_t cur_pfn = table_pfn;

	need_pins[0] = 0ULL;
	need_pins[1] = 0ULL;
	need_pins[2] = 0ULL;
	need_pins[3] = 0ULL;

	for (uint32_t hop = 0; hop < 3U; hop++) {
		if (cur_pfn >= pt->boot.frame_count)
			return false;
		uint64_t fr = __atomic_load_n(&frames[cur_pfn], __ATOMIC_ACQUIRE);

		if (gl2_fr_type(fr) != GL2_PT_FRAME_DART_PT)
			return false;
		if (gl2_fr_is_root(fr)) {
			if (gl2_fr_aux_cnt(fr) == 0U)
				return false;

			bool any = false;

			for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
				uint64_t entry = pt->dma.ttbr_pins[s];

				if (!(entry & GL2_TTBR_PIN_USED) ||
				    (entry & GL2_TTBR_PIN_ZOMBIE))
					continue;
				if ((entry >> GL2_TTBR_PIN_PFN_SHIFT) == cur_pfn) {
					need_pins[s >> 6] |= (1ULL << (s & 63U));
					any = true;
				}
			}
			return any;
		}
		if (!gl2_dma_child_dart_pt_parent(fr, &cur_pfn))
			return false;
	}
	return false;
}

static void gl2_dma_release_tlbi_pin(struct gl2_pt_state *pt, uint32_t pfn_and_kind)
{
	uint64_t pfn = (uint64_t)(pfn_and_kind & GL2_TLBI_PIN_PFN_MASK);

	if (pfn_and_kind & GL2_TLBI_PIN_AUX)
		gl2_dma_unpin_dart_root(pt, pfn);
	else if (pfn_and_kind & GL2_TLBI_PIN_DART_PT)
		gl2_dma_unlink_child_dart_pt(pt, pfn);
	else
		gl2_dma_release_frame_ref(pt, pfn);
}

static void gl2_dma_queue_tlbi_pin_locked(struct gl2_pt_state *pt,
					  uint32_t pfn_and_kind,
					  const uint64_t need_pins[4])
{
	uint32_t idx = pt->dma.tlbi_pin_count;

	if (idx >= GL2_PT_MAX_DMA_TLBI_PINS)
		return;
	pt->dma.tlbi_pins[idx].pfn_and_kind = pfn_and_kind;
	pt->dma.tlbi_pins[idx].pad = 0U;
	pt->dma.tlbi_pins[idx].need_pins[0] = need_pins[0];
	pt->dma.tlbi_pins[idx].need_pins[1] = need_pins[1];
	pt->dma.tlbi_pins[idx].need_pins[2] = need_pins[2];
	pt->dma.tlbi_pins[idx].need_pins[3] = need_pins[3];
	pt->dma.tlbi_pin_count = idx + 1U;
}

static void gl2_dma_drain_tlbi_locked(struct gl2_pt_state *pt,
				      uint32_t mmio_idx,
				      bool all_sids,
				      bool use_sid_mask,
				      uint64_t sid_mask,
				      uint32_t single_sid)
{
	if (pt->dma.tlbi_pin_count == 0U)
		return;

	uint64_t clear_mask[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t entry = pt->dma.ttbr_pins[s];

		if (!(entry & GL2_TTBR_PIN_USED))
			continue;
		uint32_t slot_idx = (uint32_t)((entry & GL2_TTBR_PIN_IDX_MASK) >>
					       GL2_TTBR_PIN_IDX_SHIFT);
		if (slot_idx != mmio_idx)
			continue;
		if (all_sids) {
			clear_mask[s >> 6] |= (1ULL << (s & 63U));
		} else {
			uint32_t sid = gl2_dma_ttbr_slot_sid(pt, entry);

			if (use_sid_mask) {
				if (sid < 64U && (sid_mask & (1ULL << sid)))
					clear_mask[s >> 6] |= (1ULL << (s & 63U));
			} else if (sid == single_sid) {
				clear_mask[s >> 6] |= (1ULL << (s & 63U));
			}
		}
	}

	if ((clear_mask[0] | clear_mask[1] | clear_mask[2] | clear_mask[3]) == 0ULL)
		return;

	uint32_t i = 0U;

	while (i < pt->dma.tlbi_pin_count) {
		struct gl2_pt_dma_tlbi_pin *pin = &pt->dma.tlbi_pins[i];

		pin->need_pins[0] &= ~clear_mask[0];
		pin->need_pins[1] &= ~clear_mask[1];
		pin->need_pins[2] &= ~clear_mask[2];
		pin->need_pins[3] &= ~clear_mask[3];

		if ((pin->need_pins[0] | pin->need_pins[1] |
		     pin->need_pins[2] | pin->need_pins[3]) == 0ULL) {
			uint32_t pfn_and_kind = pin->pfn_and_kind;
			uint32_t last = pt->dma.tlbi_pin_count - 1U;

			if (i != last)
				pt->dma.tlbi_pins[i] = pt->dma.tlbi_pins[last];
			pt->dma.tlbi_pins[last].pfn_and_kind = 0U;
			pt->dma.tlbi_pins[last].need_pins[0] = 0ULL;
			pt->dma.tlbi_pins[last].need_pins[1] = 0ULL;
			pt->dma.tlbi_pins[last].need_pins[2] = 0ULL;
			pt->dma.tlbi_pins[last].need_pins[3] = 0ULL;
			pt->dma.tlbi_pin_count = last;
			gl2_dma_release_tlbi_pin(pt, pfn_and_kind);
		} else {
			i++;
		}
	}

	/* Reclaim any ZOMBIE TTBR slots no longer referenced by pending TLBI pins */
	uint64_t still_used[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

	for (uint32_t j = 0; j < pt->dma.tlbi_pin_count; j++) {
		still_used[0] |= pt->dma.tlbi_pins[j].need_pins[0];
		still_used[1] |= pt->dma.tlbi_pins[j].need_pins[1];
		still_used[2] |= pt->dma.tlbi_pins[j].need_pins[2];
		still_used[3] |= pt->dma.tlbi_pins[j].need_pins[3];
	}
	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t entry = pt->dma.ttbr_pins[s];

		if ((entry & GL2_TTBR_PIN_ZOMBIE) &&
		    !(still_used[s >> 6] & (1ULL << (s & 63U))))
			pt->dma.ttbr_pins[s] = 0ULL;
	}
}

/* --- GL2_PT_FRAME_DART_PT ownership transitions --- */

int64_t gl2_pt_dma_retype_to_dart_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t page_pa, uint64_t pt_level,
				     uint64_t pt_flags)
{
	const uint64_t valid_flags = GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2;
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);

	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if ((page_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return GL2_PT_ERR_FAULT;
	/* DART levels: 1=4-level root, 2=3-level root / 4-level mid, 3=leaf table */
	if (pt_level < 1U || pt_level > 3U)
		return GL2_PT_ERR_INVAL;
	if ((pt_flags & ~valid_flags) != 0)
		return GL2_PT_ERR_INVAL;

	bool is_root = (pt_flags & GL2_PT_RETYPE_IS_ROOT) != 0;
	bool is_dart2 = (pt_flags & GL2_PT_RETYPE_DART2) != 0;

	if (is_root && pt_level == 3U)
		return GL2_PT_ERR_INVAL;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, page_pa);
	uint64_t *frames = gl2_dma_frames(pt);
	uint64_t cur = gl2_dma_lock_type_frame(pt, pfn);

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_TYPE_LOCK;
	cpu->held_lock_count = 1U;

	uint32_t cur_type = gl2_fr_type(cur);

	if (cur_type != GL2_PT_FRAME_ORDINARY) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return (cur_type == GL2_PT_FRAME_DART_PT || gl2_fr_is_pt_type(cur_type)) ?
		       GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
	}
	if (gl2_fr_ref_cnt(cur) != 0 || gl2_fr_is_frozen(cur)) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_BUSY;
	}

	gl2_dma_tlbi_all(pt);

	const uint64_t *words = (const uint64_t *)gl2_dma_pa_to_va(pt, page_pa);

	for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
		if (words[i] != 0ULL) {
			gl2_dma_unlock_type_frame(pt, pfn);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_INVAL;
		}
	}

	uint64_t next = gl2_fr_make(GL2_PT_FRAME_DART_PT, (uint32_t)pt_level,
				    is_dart2 ? 1U : 0U, is_root, 0U, 0U, 0U);

	__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_retype_from_dart_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t page_pa)
{
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);

	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (!cpu || (page_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, page_pa);
	uint64_t cur = 0;
	int rc = gl2_dma_lock_dart_pt_for_retype(pt, pfn, &cur);

	if (rc != GL2_PT_OK)
		return rc;

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_ref_cnt(cur) != 0 ||
	    gl2_fr_aux_cnt(cur) != 0 ||
	    gl2_fr_valid_cnt(cur) != 0) {
		gl2_dma_unlock_dart_pt_for_retype(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_BUSY;
	}

	gl2_dma_tlbi_all(pt);

	__atomic_store_n(&gl2_dma_frames(pt)[pfn],
			 gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 0, 0, 0),
			 __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

/* --- DART PTE validation & refcount tracking --- */

static inline uint64_t gl2_dart_pte_to_pa(uint64_t pte, bool is_dart2)
{
	if (is_dart2)
		return (pte & GL2_DART2_PADDR_MASK) << GL2_DART2_PADDR_SHIFT;
	return pte & GL2_DART1_PADDR_MASK;
}

static inline uint64_t gl2_dart_pte_with_pa(uint64_t template_pte, uint64_t pa,
					    bool is_dart2)
{
	if (is_dart2) {
		return (template_pte & ~GL2_DART2_PADDR_MASK) |
		       ((pa >> GL2_DART2_PADDR_SHIFT) & GL2_DART2_PADDR_MASK);
	}
	return (template_pte & ~GL2_DART1_PADDR_MASK) | (pa & GL2_DART1_PADDR_MASK);
}

static int gl2_dma_acquire_dart_entry(struct gl2_pt_state *pt, uint64_t parent_pfn,
				      uint32_t level, bool is_dart2, uint64_t pte,
				      bool allow_mmio)
{
	if (!(pte & GL2_DART_PTE_VALID))
		return GL2_PT_OK;

	uint64_t pa = gl2_dart_pte_to_pa(pte, is_dart2);

	/* Branch entry (level 1 or 2): must target an unlinked child DART_PT at level + 1 */
	if (level < 3U) {
		if ((pa & GL2_PT_PAGE_MASK) != 0)
			return GL2_PT_ERR_INVAL;
		if (!gl2_dma_pa_in_ram(pt, pa))
			return GL2_PT_ERR_FAULT;
		if (parent_pfn >= GL2_DART_PARENT_PFN_MAX)
			return GL2_PT_ERR_OVERFLOW;

		uint64_t child_pfn = gl2_dma_pa_to_pfn(pt, pa);
		uint64_t *frames = gl2_dma_frames(pt);

		for (;;) {
			uint64_t cur = __atomic_load_n(&frames[child_pfn], __ATOMIC_ACQUIRE);

			if (cur & GL2_FR_TYPE_LOCK) {
				gl2_dma_cpu_relax();
				continue;
			}
			if (gl2_fr_type(cur) != GL2_PT_FRAME_DART_PT ||
			    gl2_fr_is_root(cur) ||
			    gl2_fr_level(cur) != level + 1U ||
			    gl2_fr_is_dart2(cur) != is_dart2)
				return GL2_PT_ERR_ACCES;

			if (gl2_fr_ref_cnt(cur) != 0U || gl2_fr_aux_cnt(cur) != 0U)
				return GL2_PT_ERR_BUSY;

			uint32_t enc_ref = 1U | (uint32_t)((parent_pfn & 0xFFFFFFULL) << 1);
			uint32_t enc_aux = (uint32_t)((parent_pfn >> 24) & 0x3ULL);
			uint64_t next = (gl2_fr_with_ref_cnt(cur, enc_ref) & ~GL2_FR_AUX_MASK) |
					(((uint64_t)enc_aux) << GL2_FR_AUX_SHIFT);

			if (__atomic_compare_exchange_n(&frames[child_pfn], &cur, next,
							false, __ATOMIC_ACQ_REL,
							__ATOMIC_RELAXED))
				return GL2_PT_OK;
		}
	}

	/* Leaf entry (level 3): ORDINARY RAM (pinned) or explicitly flagged non-sensitive MMIO */
	uint64_t leaf_size = is_dart2 ? GL2_PT_PAGE_SIZE : GL2_PT_4K_SIZE;

	if (gl2_dma_range_in_ram(pt, pa, leaf_size)) {
		uint64_t frame_pa = pa & ~GL2_PT_PAGE_MASK;
		uint64_t pfn = gl2_dma_pa_to_pfn(pt, frame_pa);
		uint64_t *frames = gl2_dma_frames(pt);

		for (;;) {
			uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

			if (cur & GL2_FR_TYPE_LOCK) {
				gl2_dma_cpu_relax();
				continue;
			}
			if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY || gl2_fr_is_frozen(cur))
				return GL2_PT_ERR_ACCES;

			uint64_t ref = gl2_fr_ref_cnt(cur);

			if (ref >= gl2_fr_ref_max(GL2_PT_FRAME_ORDINARY))
				return GL2_PT_ERR_OVERFLOW;

			uint64_t next = gl2_fr_with_ref_cnt(cur, ref + 1ULL);

			if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
							false, __ATOMIC_ACQ_REL,
							__ATOMIC_RELAXED))
				return GL2_PT_OK;
		}
	}

	/* Non-RAM target: refuse partial RAM overlap, monitor carveouts, or registered DMA MMIO */
	if (gl2_dma_ranges_overlap(pa, leaf_size, pt->boot.ram_base, pt->boot.ram_size))
		return GL2_PT_ERR_INVAL;
	if (!allow_mmio)
		return GL2_PT_ERR_ACCES;
	if (gl2_dma_ranges_overlap(pa, leaf_size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dma_ranges_overlap(pa, leaf_size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dma_ranges_overlap(pa, leaf_size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size) ||
	    gl2_pt_dma_mmio_overlaps(pt, pa, leaf_size))
		return GL2_PT_ERR_ACCES;

	return GL2_PT_OK;
}

static bool gl2_dma_entry_to_tlbi_pin(const struct gl2_pt_state *pt, uint32_t level,
				      bool is_dart2, uint64_t pte,
				      uint32_t *pin_out)
{
	if (!(pte & GL2_DART_PTE_VALID))
		return false;

	uint64_t pa = gl2_dart_pte_to_pa(pte, is_dart2);

	if (level < 3U) {
		if ((pa & GL2_PT_PAGE_MASK) != 0 || !gl2_dma_pa_in_ram(pt, pa))
			return false;
		uint64_t pfn = gl2_dma_pa_to_pfn(pt, pa);

		if (pfn > GL2_TLBI_PIN_PFN_MASK)
			return false;
		*pin_out = ((uint32_t)pfn) | GL2_TLBI_PIN_DART_PT;
		return true;
	}

	uint64_t leaf_size = is_dart2 ? GL2_PT_PAGE_SIZE : GL2_PT_4K_SIZE;

	if (!gl2_dma_range_in_ram(pt, pa, leaf_size))
		return false;

	uint64_t frame_pa = pa & ~GL2_PT_PAGE_MASK;
	uint64_t pfn = gl2_dma_pa_to_pfn(pt, frame_pa);

	if (pfn > GL2_TLBI_PIN_PFN_MASK)
		return false;
	*pin_out = (uint32_t)pfn;
	return true;
}

static void gl2_dma_release_dart_entry_now(struct gl2_pt_state *pt, uint32_t level,
					   bool is_dart2, uint64_t pte)
{
	uint32_t pin = 0U;

	if (gl2_dma_entry_to_tlbi_pin(pt, level, is_dart2, pte, &pin))
		gl2_dma_release_tlbi_pin(pt, pin);
}

int64_t gl2_pt_dma_dart_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t table_pa, uint64_t index,
				    uint64_t new_pte, uint64_t level_and_flags)
{
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);

	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if ((level_and_flags & ~GL2_PT_DART_ENTRY_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t expected_level = (uint32_t)(level_and_flags & GL2_PT_DART_LEVEL_MASK);
	bool allow_mmio = (level_and_flags & GL2_PT_DART_PTE_F_MMIO) != 0;

	if (expected_level < 1U || expected_level > 3U)
		return GL2_PT_ERR_INVAL;
	if (allow_mmio && expected_level != 3U)
		return GL2_PT_ERR_INVAL;
	if ((table_pa & GL2_PT_PAGE_MASK) != 0 || index >= GL2_PT_ENTRIES_PER_PAGE)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, table_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, table_pa);
	uint64_t fr = 0;
	int rc = gl2_dma_lock_dart_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK)
		return rc;

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_level(fr) != expected_level) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}

	bool is_dart2 = gl2_fr_is_dart2(fr);

	rc = gl2_dma_acquire_dart_entry(pt, pfn, expected_level, is_dart2, new_pte, allow_mmio);
	if (rc != GL2_PT_OK) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return rc;
	}

	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	uint64_t cur_old = __atomic_load_n(&tbl[index], __ATOMIC_ACQUIRE);
	uint32_t old_pin = 0U;
	bool old_has_pin = gl2_dma_entry_to_tlbi_pin(pt, expected_level, is_dart2,
						     cur_old, &old_pin);

	if (old_has_pin) {
		uint64_t need_pins[4];

		gl2_dma_lock_acquire(pt, cpu_id);
		bool live = gl2_dma_table_need_pins_locked(pt, pfn, need_pins);

		if (live && pt->dma.tlbi_pin_count >= GL2_PT_MAX_DMA_TLBI_PINS) {
			gl2_dma_lock_release(pt);
			gl2_dma_release_dart_entry_now(pt, expected_level, is_dart2, new_pte);
			gl2_dma_unlock_dart_pt_frame(pt, pfn);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_AGAIN;
		}
		uint64_t old_pte = __atomic_exchange_n(&tbl[index], new_pte, __ATOMIC_ACQ_REL);

		gl2_dma_adjust_valid_cnt(pt, pfn,
					 (old_pte & GL2_DART_PTE_VALID) != 0,
					 (new_pte & GL2_DART_PTE_VALID) != 0);
		if (live)
			gl2_dma_queue_tlbi_pin_locked(pt, old_pin, need_pins);
		gl2_dma_lock_release(pt);
		if (!live)
			gl2_dma_release_tlbi_pin(pt, old_pin);
	} else {
		uint64_t old_pte = __atomic_exchange_n(&tbl[index], new_pte, __ATOMIC_ACQ_REL);

		gl2_dma_adjust_valid_cnt(pt, pfn,
					 (old_pte & GL2_DART_PTE_VALID) != 0,
					 (new_pte & GL2_DART_PTE_VALID) != 0);
	}

	gl2_dma_unlock_dart_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_dart_cmpxchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t table_pa, uint64_t index,
				      uint64_t expected_old_pte, uint64_t new_pte,
				      uint64_t level_and_flags,
				      uint64_t *actual_old_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);

	if (actual_old_out)
		*actual_old_out = 0;
	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if ((level_and_flags & ~GL2_PT_DART_ENTRY_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t expected_level = (uint32_t)(level_and_flags & GL2_PT_DART_LEVEL_MASK);
	bool allow_mmio = (level_and_flags & GL2_PT_DART_PTE_F_MMIO) != 0;

	if (expected_level < 1U || expected_level > 3U)
		return GL2_PT_ERR_INVAL;
	if (allow_mmio && expected_level != 3U)
		return GL2_PT_ERR_INVAL;
	if ((table_pa & GL2_PT_PAGE_MASK) != 0 || index >= GL2_PT_ENTRIES_PER_PAGE)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, table_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, table_pa);
	uint64_t fr = 0;
	int rc = gl2_dma_lock_dart_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK)
		return rc;

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_level(fr) != expected_level) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}

	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	uint64_t cur_pte = __atomic_load_n(&tbl[index], __ATOMIC_ACQUIRE);

	if (cur_pte != expected_old_pte) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (actual_old_out)
			*actual_old_out = cur_pte;
		return GL2_PT_ERR_AGAIN;
	}

	bool is_dart2 = gl2_fr_is_dart2(fr);

	rc = gl2_dma_acquire_dart_entry(pt, pfn, expected_level, is_dart2, new_pte, allow_mmio);
	if (rc != GL2_PT_OK) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return rc;
	}

	uint32_t old_pin = 0U;
	bool old_has_pin = gl2_dma_entry_to_tlbi_pin(pt, expected_level, is_dart2,
						     expected_old_pte, &old_pin);
	uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
	bool live = false;

	if (old_has_pin) {
		gl2_dma_lock_acquire(pt, cpu_id);
		live = gl2_dma_table_need_pins_locked(pt, pfn, need_pins);
		if (live && pt->dma.tlbi_pin_count >= GL2_PT_MAX_DMA_TLBI_PINS) {
			gl2_dma_lock_release(pt);
			gl2_dma_release_dart_entry_now(pt, expected_level, is_dart2, new_pte);
			gl2_dma_unlock_dart_pt_frame(pt, pfn);
			cpu->held_lock_count = 0;
			if (actual_old_out)
				*actual_old_out = expected_old_pte;
			return GL2_PT_ERR_AGAIN;
		}
	}

	uint64_t observed = expected_old_pte;

	if (!__atomic_compare_exchange_n(&tbl[index], &observed, new_pte,
					 false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		if (old_has_pin)
			gl2_dma_lock_release(pt);
		gl2_dma_release_dart_entry_now(pt, expected_level, is_dart2, new_pte);
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (actual_old_out)
			*actual_old_out = observed;
		return GL2_PT_ERR_AGAIN;
	}

	gl2_dma_adjust_valid_cnt(pt, pfn,
				 (expected_old_pte & GL2_DART_PTE_VALID) != 0,
				 (new_pte & GL2_DART_PTE_VALID) != 0);
	if (old_has_pin) {
		if (live)
			gl2_dma_queue_tlbi_pin_locked(pt, old_pin, need_pins);
		gl2_dma_lock_release(pt);
		if (!live)
			gl2_dma_release_tlbi_pin(pt, old_pin);
	}

	gl2_dma_unlock_dart_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	if (actual_old_out)
		*actual_old_out = expected_old_pte;
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_dart_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t table_pa, uint64_t start_and_count,
				    uint64_t first_pte, uint64_t pa_step,
				    uint64_t mode_and_flags,
				    uint64_t *fail_idx_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);

	if (fail_idx_out)
		*fail_idx_out = 0;
	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if ((mode_and_flags & ~GL2_PT_DART_RANGE_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t mode = (uint32_t)(mode_and_flags & GL2_PT_DART_RANGE_MODE_MASK);
	bool allow_mmio = (mode_and_flags & GL2_PT_DART_PTE_F_MMIO) != 0;
	uint32_t start_idx = (uint32_t)(start_and_count & 0xFFFFFFFFULL);
	uint32_t count = (uint32_t)(start_and_count >> 32);

	if (mode != GL2_PT_DART_RANGE_SET && mode != GL2_PT_DART_RANGE_CLEAR)
		return GL2_PT_ERR_INVAL;
	if (count == 0 || count > GL2_PT_MAX_RANGE)
		return GL2_PT_ERR_INVAL;
	if (start_idx >= GL2_PT_ENTRIES_PER_PAGE ||
	    count > GL2_PT_ENTRIES_PER_PAGE - start_idx)
		return GL2_PT_ERR_INVAL;
	if ((table_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, table_pa))
		return GL2_PT_ERR_FAULT;

	if (mode == GL2_PT_DART_RANGE_CLEAR) {
		if (first_pte != 0 || pa_step != 0 || allow_mmio)
			return GL2_PT_ERR_INVAL;
	} else {
		if (!(first_pte & GL2_DART_PTE_VALID))
			return GL2_PT_ERR_INVAL;
	}

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, table_pa);
	uint64_t fr = 0;
	int rc = gl2_dma_lock_dart_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK)
		return rc;

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	/* WRITE_RANGE operates strictly on leaf DART tables (level 3) */
	if (gl2_fr_level(fr) != 3U) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}

	bool is_dart2 = gl2_fr_is_dart2(fr);
	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);

	if (mode == GL2_PT_DART_RANGE_CLEAR) {
		uint32_t need_slots = 0U;

		for (uint32_t i = 0; i < count; i++) {
			uint64_t cur_pte = __atomic_load_n(&tbl[start_idx + i], __ATOMIC_ACQUIRE);
			uint32_t tmp_pin = 0U;

			if (gl2_dma_entry_to_tlbi_pin(pt, 3U, is_dart2, cur_pte, &tmp_pin))
				need_slots++;
		}

		uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
		bool live = false;

		if (need_slots > 0U) {
			gl2_dma_lock_acquire(pt, cpu_id);
			live = gl2_dma_table_need_pins_locked(pt, pfn, need_pins);
			if (live && need_slots > (GL2_PT_MAX_DMA_TLBI_PINS - pt->dma.tlbi_pin_count)) {
				gl2_dma_lock_release(pt);
				gl2_dma_unlock_dart_pt_frame(pt, pfn);
				cpu->held_lock_count = 0;
				return GL2_PT_ERR_AGAIN;
			}
		}

		uint32_t cleared_valid = 0U;

		for (uint32_t i = 0; i < count; i++) {
			uint64_t old_pte = __atomic_exchange_n(&tbl[start_idx + i],
							       0ULL, __ATOMIC_ACQ_REL);
			if (old_pte & GL2_DART_PTE_VALID) {
				uint32_t old_pin = 0U;

				cleared_valid++;
				if (gl2_dma_entry_to_tlbi_pin(pt, 3U, is_dart2, old_pte, &old_pin)) {
					if (live)
						gl2_dma_queue_tlbi_pin_locked(pt, old_pin, need_pins);
					else
						gl2_dma_release_tlbi_pin(pt, old_pin);
				}
			}
		}
		if (cleared_valid) {
			__atomic_fetch_sub(&gl2_dma_frames(pt)[pfn],
					   ((uint64_t)cleared_valid) << GL2_FR_VALID_SHIFT,
					   __ATOMIC_RELAXED);
		}
		if (need_slots > 0U)
			gl2_dma_lock_release(pt);
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_OK;
	}

	/* SET mode: validate pa_step and ensure no PA overflow past format OA limit */
	uint64_t max_pa = is_dart2 ? GL2_DART2_MAX_PA : GL2_DART1_MAX_PA;
	uint64_t align_mask = is_dart2 ? GL2_PT_PAGE_MASK : GL2_PT_4K_MASK;

	if (pa_step != 0 && (pa_step & align_mask) != 0) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}

	uint64_t base_pa = gl2_dart_pte_to_pa(first_pte, is_dart2);

	if (base_pa >= max_pa ||
	    (pa_step != 0 && ((uint64_t)(count - 1U)) > (max_pa - 1ULL - base_pa) / pa_step)) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}

	/* Phase 1: all-or-nothing validation and refcount acquire */
	for (uint32_t i = 0; i < count; i++) {
		uint64_t cur_pa = base_pa + ((uint64_t)i) * pa_step;
		uint64_t cur_pte = gl2_dart_pte_with_pa(first_pte, cur_pa, is_dart2);

		rc = gl2_dma_acquire_dart_entry(pt, pfn, 3U, is_dart2, cur_pte, allow_mmio);
		if (rc != GL2_PT_OK) {
			for (uint32_t j = 0; j < i; j++) {
				uint64_t rb_pa = base_pa + ((uint64_t)j) * pa_step;
				uint64_t rb_pte = gl2_dart_pte_with_pa(first_pte, rb_pa, is_dart2);

				gl2_dma_release_dart_entry_now(pt, 3U, is_dart2, rb_pte);
			}
			gl2_dma_unlock_dart_pt_frame(pt, pfn);
			cpu->held_lock_count = 0;
			if (fail_idx_out)
				*fail_idx_out = i;
			return rc;
		}
	}

	/* Phase 2: check deferred TLBI capacity for any displaced valid RAM leaves */
	uint32_t need_slots = 0U;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t cur_old = __atomic_load_n(&tbl[start_idx + i], __ATOMIC_ACQUIRE);
		uint32_t tmp_pin = 0U;

		if (gl2_dma_entry_to_tlbi_pin(pt, 3U, is_dart2, cur_old, &tmp_pin))
			need_slots++;
	}

	uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
	bool live = false;

	if (need_slots > 0U) {
		gl2_dma_lock_acquire(pt, cpu_id);
		live = gl2_dma_table_need_pins_locked(pt, pfn, need_pins);
		if (live && need_slots > (GL2_PT_MAX_DMA_TLBI_PINS - pt->dma.tlbi_pin_count)) {
			gl2_dma_lock_release(pt);
			for (uint32_t j = 0; j < count; j++) {
				uint64_t rb_pa = base_pa + ((uint64_t)j) * pa_step;
				uint64_t rb_pte = gl2_dart_pte_with_pa(first_pte, rb_pa, is_dart2);

				gl2_dma_release_dart_entry_now(pt, 3U, is_dart2, rb_pte);
			}
			gl2_dma_unlock_dart_pt_frame(pt, pfn);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_AGAIN;
		}
	}

	uint32_t added_valid = 0U;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t cur_pa = base_pa + ((uint64_t)i) * pa_step;
		uint64_t cur_pte = gl2_dart_pte_with_pa(first_pte, cur_pa, is_dart2);
		uint64_t old_pte = __atomic_exchange_n(&tbl[start_idx + i], cur_pte,
						       __ATOMIC_ACQ_REL);

		if (old_pte & GL2_DART_PTE_VALID) {
			uint32_t old_pin = 0U;

			if (gl2_dma_entry_to_tlbi_pin(pt, 3U, is_dart2, old_pte, &old_pin)) {
				if (live)
					gl2_dma_queue_tlbi_pin_locked(pt, old_pin, need_pins);
				else
					gl2_dma_release_tlbi_pin(pt, old_pin);
			}
		} else {
			added_valid++;
		}
	}
	if (added_valid) {
		__atomic_fetch_add(&gl2_dma_frames(pt)[pfn],
				   ((uint64_t)added_valid) << GL2_FR_VALID_SHIFT,
				   __ATOMIC_RELAXED);
	}
	if (need_slots > 0U)
		gl2_dma_lock_release(pt);

	gl2_dma_unlock_dart_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

/* --- Physical DMA RAM range validation (SART & DMA_CHECK_PA) --- */

static int gl2_dma_check_ordinary_ram_range(const struct gl2_pt_state *pt,
					    uint64_t pa, uint64_t size)
{
	if (size == 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_range_in_ram(pt, pa, size))
		return GL2_PT_ERR_ACCES;

	uint64_t start_frame = pa & ~GL2_PT_PAGE_MASK;
	uint64_t end_byte = pa + (size - 1ULL);
	uint64_t end_frame = end_byte & ~GL2_PT_PAGE_MASK;
	uint64_t pfn_start = gl2_dma_pa_to_pfn(pt, start_frame);
	uint64_t pfn_end = gl2_dma_pa_to_pfn(pt, end_frame);
	const uint64_t *frames = gl2_dma_frames(pt);

	for (uint64_t pfn = pfn_start; pfn <= pfn_end; pfn++) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY || gl2_fr_is_frozen(cur))
			return GL2_PT_ERR_ACCES;
	}
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_check_pa(const struct gl2_pt_state *pt, uint64_t pa,
			    uint64_t size, uint64_t flags)
{
	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (flags != 0 || size == 0)
		return GL2_PT_ERR_INVAL;
	return gl2_dma_check_ordinary_ram_range(pt, pa, size);
}

/* --- Kernel Stage-1 VA resolution and SPRR slot-8 verification for MMIO --- */

static uint8_t gl2_dma_sprr_el_rwx(uint32_t nibble)
{
	static const uint8_t tbl[16] = {
		0,
		GL2_SPRR_R | GL2_SPRR_X,
		GL2_SPRR_R,
		GL2_SPRR_R | GL2_SPRR_W,
		0,
		GL2_SPRR_R | GL2_SPRR_X,
		GL2_SPRR_R,
		0,
		0,
		GL2_SPRR_X,
		GL2_SPRR_R,
		GL2_SPRR_R | GL2_SPRR_W,
		0,
		GL2_SPRR_R | GL2_SPRR_X,
		GL2_SPRR_R,
		GL2_SPRR_R | GL2_SPRR_W,
	};

	return tbl[nibble & 0xFU];
}

static uint8_t gl2_dma_sprr_gl_rwx(uint32_t nibble)
{
	static const uint8_t tbl[16] = {
		0, 0, 0, 0,
		GL2_SPRR_R | GL2_SPRR_X, GL2_SPRR_R | GL2_SPRR_X,
		GL2_SPRR_R | GL2_SPRR_X, GL2_SPRR_R | GL2_SPRR_X,
		GL2_SPRR_R, GL2_SPRR_R, GL2_SPRR_R, GL2_SPRR_R,
		GL2_SPRR_R | GL2_SPRR_W, GL2_SPRR_R | GL2_SPRR_W,
		GL2_SPRR_R | GL2_SPRR_W, GL2_SPRR_R | GL2_SPRR_W,
	};

	return tbl[nibble & 0xFU];
}

static int gl2_dma_verify_mmio_pte_perm(const struct gl2_pt_state *pt, uint64_t pte)
{
	uint32_t slot = gl2_pt_sprr_slot(pte);
	uint32_t nib = (uint32_t)((pt->sprr_perm_el1 >> (slot * 4U)) & 0xFU);
	uint8_t k_rwx = gl2_dma_sprr_el_rwx(nib);
	uint8_t g_rwx = gl2_dma_sprr_gl_rwx(nib);
	bool user_slot = (pte & GL2_PTE_AP_EL0) != 0;
	bool dbm = (pte & GL2_PTE_DBM) != 0;
	bool el2_writable = (k_rwx & GL2_SPRR_W) != 0 || user_slot || dbm;

	/* MMIO mapping must be non-executable, EL2 read-only, and GL2 writable (Slot 8) */
	if (el2_writable || (k_rwx & GL2_SPRR_X) || (g_rwx & GL2_SPRR_X))
		return GL2_PT_ERR_ACCES;
	if (!(g_rwx & GL2_SPRR_W))
		return GL2_PT_ERR_ACCES;
	return GL2_PT_OK;
}

static int gl2_dma_resolve_mmio_va(const struct gl2_pt_state *pt, uint64_t mmio_va,
				   uint64_t *pa_out)
{
	static const uint8_t lvl_shift[4] = { 47U, 36U, 25U, 14U };
	uint64_t pte = 0;

#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_va_to_pa) {
		int rc = pt->host_ops->mmio_va_to_pa(mmio_va, pa_out, &pte,
						     pt->host_opaque);
		if (rc != GL2_PT_OK)
			return rc;
		return gl2_dma_verify_mmio_pte_perm(pt, pte);
	}
#endif

	if ((mmio_va >> 48) != 0xFFFFULL)
		return GL2_PT_ERR_FAULT;

	uint64_t tbl_pa = pt->kernel_root_pa;

	if (tbl_pa == 0 || !gl2_dma_pa_in_ram(pt, tbl_pa))
		return GL2_PT_ERR_IO;

	for (uint32_t lvl = pt->boot.kernel_root_level; lvl <= 3U; lvl++) {
		uint32_t max_e = (lvl == 0U) ? GL2_PT_L0_ENTRIES : GL2_PT_ENTRIES_PER_PAGE;
		uint32_t idx = (uint32_t)((mmio_va >> lvl_shift[lvl]) & (max_e - 1U));
		const uint64_t *tbl = (const uint64_t *)gl2_dma_pa_to_va(pt, tbl_pa);

		pte = __atomic_load_n(&tbl[idx], __ATOMIC_ACQUIRE);
		if (!(pte & GL2_PTE_VALID) || (pte & GL2_PTE_HIGH_OA_MASK))
			return GL2_PT_ERR_FAULT;

		if (lvl < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			if (pte & GL2_PTE_TABLE_ATTR_MASK)
				return GL2_PT_ERR_ACCES;
			tbl_pa = pte & GL2_PTE_OA_MASK;
			if (!gl2_dma_pa_in_ram(pt, tbl_pa))
				return GL2_PT_ERR_FAULT;
			continue;
		}

		uint64_t pa;

		if (lvl == 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			pa = (pte & GL2_PTE_OA_MASK) | (mmio_va & GL2_PT_PAGE_MASK);
		} else if (lvl == 2U && !(pte & GL2_PTE_TYPE_TABLE_PAGE) &&
			   !(pte & GL2_PTE_L2_BLOCK_LOW_OA)) {
			pa = (pte & GL2_PTE_L2_BLOCK_OA_MASK) |
			     (mmio_va & GL2_PT_L2_BLOCK_MASK);
		} else {
			return GL2_PT_ERR_FAULT;
		}

		int rc = gl2_dma_verify_mmio_pte_perm(pt, pte);

		if (rc != GL2_PT_OK)
			return rc;

		*pa_out = pa;
		return GL2_PT_OK;
	}

	return GL2_PT_ERR_FAULT;
}

static inline uint32_t gl2_dma_hw_read32(const struct gl2_pt_state *pt,
					 uint64_t mmio_va, uint64_t pa)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_read32)
		return pt->host_ops->mmio_read32(mmio_va, pa, pt->host_opaque);
	(void)mmio_va;
	(void)pa;
	return 0U;
#else
	(void)pt;
	(void)pa;
	uint32_t val = *(const volatile uint32_t *)(uintptr_t)mmio_va;

	__asm__ volatile("dsb sy" ::: "memory");
	return val;
#endif
}

static inline void gl2_dma_hw_write32(struct gl2_pt_state *pt,
				      uint64_t mmio_va, uint64_t pa,
				      uint32_t val)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_write32)
		pt->host_ops->mmio_write32(mmio_va, pa, val, pt->host_opaque);
#else
	(void)pt;
	(void)pa;
	__asm__ volatile("dsb sy" ::: "memory");
	*(volatile uint32_t *)(uintptr_t)mmio_va = val;
	__asm__ volatile("dsb sy" ::: "memory");
#endif
}

/* --- MMIO range registration (0x0120, 0x0140) --- */

static int64_t gl2_dma_register_mmio_common(struct gl2_pt_state *pt, uint32_t cpu_id,
					    uint64_t pa_base, uint64_t size,
					    uint32_t kind, uint32_t flags)
{
	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return GL2_PT_ERR_INVAL;
	if (size == 0 || size > 0xFFFF0000ULL || (pa_base & GL2_PT_PAGE_MASK) != 0 ||
	    (size & GL2_PT_PAGE_MASK) != 0 ||
	    pa_base > UINT64_MAX - (size - 1ULL))
		return GL2_PT_ERR_INVAL;
	if (gl2_dma_ranges_overlap(pa_base, size, pt->boot.ram_base, pt->boot.ram_size) ||
	    gl2_dma_ranges_overlap(pa_base, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dma_ranges_overlap(pa_base, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dma_ranges_overlap(pa_base, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return GL2_PT_ERR_ACCES;

	gl2_dma_lock_acquire(pt, cpu_id);

	uint32_t cnt = pt->dma.mmio_count;

	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->pa_base == pa_base && r->size == size &&
		    r->kind == kind && r->flags == flags) {
			gl2_dma_lock_release(pt);
			return GL2_PT_OK;
		}
		if (gl2_dma_ranges_overlap(pa_base, size, r->pa_base, r->size)) {
			gl2_dma_lock_release(pt);
			return GL2_PT_ERR_BUSY;
		}
	}

	if (cnt >= GL2_PT_MAX_DMA_MMIO) {
		gl2_dma_lock_release(pt);
		return GL2_PT_ERR_OVERFLOW;
	}

	pt->dma.mmio[cnt].pa_base = pa_base;
	pt->dma.mmio[cnt].size = (uint32_t)size;
	pt->dma.mmio[cnt].kind = (uint16_t)kind;
	pt->dma.mmio[cnt].flags = (uint16_t)flags;
	pt->dma.mmio[cnt].stream_select = 0ULL;
	__atomic_store_n(&pt->dma.mmio_count, cnt + 1U, __ATOMIC_RELEASE);

	gl2_dma_lock_release(pt);
	gl2_dma_tlbi_all(pt);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_dart_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t size,
				      uint64_t flags)
{
	if ((flags & ~GL2_PT_DART_MMIO_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	/* T8110 and T8020_USB4 describe mutually exclusive register layouts */
	if ((flags & GL2_PT_DART_MMIO_F_T8110) && (flags & GL2_PT_DART_MMIO_F_T8020_USB4))
		return GL2_PT_ERR_INVAL;
	return gl2_dma_register_mmio_common(pt, cpu_id, pa_base, size,
					    GL2_PT_DMA_MMIO_KIND_DART,
					    (uint32_t)flags);
}

int64_t gl2_pt_dma_sart_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t size,
				      uint64_t flags)
{
	if ((flags & ~GL2_PT_SART_MMIO_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	/* At most one version flag (0 = SARTv0, V2, V3, or V4) */
	if ((flags & (flags - 1ULL)) != 0)
		return GL2_PT_ERR_INVAL;
	return gl2_dma_register_mmio_common(pt, cpu_id, pa_base, size,
					    GL2_PT_DMA_MMIO_KIND_SART,
					    (uint32_t)flags);
}

static const struct gl2_pt_dma_mmio_range *
gl2_dma_find_mmio(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size,
		  uint32_t kind, uint32_t *idx_out)
{
	uint32_t cnt = __atomic_load_n(&pt->dma.mmio_count, __ATOMIC_ACQUIRE);

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->kind != kind)
			continue;
		if (pa >= r->pa_base && (pa - r->pa_base) <= r->size &&
		    size <= r->size - (pa - r->pa_base)) {
			if (idx_out)
				*idx_out = i;
			return r;
		}
	}
	return NULL;
}

/* --- Mediated DART MMIO 32-bit write (0x0121) --- */

static int64_t gl2_dma_dart_write_ttbr_locked(struct gl2_pt_state *pt,
					      uint32_t mmio_idx, uint64_t off,
					      bool is_t8110_reg, bool is_dart2_fmt,
					      uint64_t mmio_va, uint64_t pa,
					      uint32_t val)
{
	bool valid = is_t8110_reg ? ((val & GL2_DART2_TTBR_VALID) != 0) :
				    ((val & GL2_DART1_TTBR_VALID) != 0);
	uint64_t key = GL2_TTBR_PIN_USED |
		       (((uint64_t)mmio_idx & 0xFFULL) << GL2_TTBR_PIN_IDX_SHIFT) |
		       ((off & 0xFFFFULL) << GL2_TTBR_PIN_OFF_SHIFT);
	int existing_slot = -1;
	int free_slot = -1;

	if (off > 0xFFFFULL || mmio_idx > 0xFFU)
		return GL2_PT_ERR_INVAL;

	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_TTBR_PINS; i++) {
		uint64_t entry = pt->dma.ttbr_pins[i];

		if (!(entry & GL2_TTBR_PIN_USED)) {
			if (free_slot < 0)
				free_slot = (int)i;
		} else if ((entry & GL2_TTBR_PIN_KEY_MASK) == key) {
			existing_slot = (int)i;
			break;
		}
	}

	bool existing_active = (existing_slot >= 0) &&
			       !(pt->dma.ttbr_pins[existing_slot] & GL2_TTBR_PIN_ZOMBIE);

	if (!valid) {
		if (existing_active && pt->dma.tlbi_pin_count >= GL2_PT_MAX_DMA_TLBI_PINS)
			return GL2_PT_ERR_AGAIN;

		gl2_dma_hw_write32(pt, mmio_va, pa, val);
		if (existing_active) {
			uint64_t old_pfn = pt->dma.ttbr_pins[existing_slot] >> GL2_TTBR_PIN_PFN_SHIFT;
			uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

			need_pins[(uint32_t)existing_slot >> 6] =
				(1ULL << ((uint32_t)existing_slot & 63U));
			/* Keep slot identity as ZOMBIE and hold root aux_cnt until TLB flush */
			pt->dma.ttbr_pins[existing_slot] = key | GL2_TTBR_PIN_ZOMBIE;
			if (pt->dma.ttbr_pin_count > 0)
				pt->dma.ttbr_pin_count--;
			gl2_dma_queue_tlbi_pin_locked(pt,
						      ((uint32_t)old_pfn) | GL2_TLBI_PIN_AUX,
						      need_pins);
		}
		return GL2_PT_OK;
	}

	uint64_t tt_pa = is_t8110_reg ? (((uint64_t)(val >> 2)) << 14) :
					(((uint64_t)(val & 0x7FFFFFFFU)) << 12);

	if ((tt_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, tt_pa))
		return GL2_PT_ERR_ACCES;

	uint64_t new_pfn = gl2_dma_pa_to_pfn(pt, tt_pa);

	if (new_pfn > GL2_TLBI_PIN_PFN_MASK)
		return GL2_PT_ERR_OVERFLOW;

	/* Idempotent reprogram of same active root (e.g. runtime PM or S2R resume) */
	if (existing_active) {
		uint64_t old_pfn = pt->dma.ttbr_pins[existing_slot] >> GL2_TTBR_PIN_PFN_SHIFT;

		if (old_pfn == new_pfn) {
			uint64_t fr = __atomic_load_n(&gl2_dma_frames(pt)[new_pfn],
						      __ATOMIC_ACQUIRE);

			if (gl2_fr_type(fr) != GL2_PT_FRAME_DART_PT ||
			    !gl2_fr_is_root(fr) ||
			    gl2_fr_is_dart2(fr) != is_dart2_fmt)
				return GL2_PT_ERR_ACCES;
			gl2_dma_hw_write32(pt, mmio_va, pa, val);
			return GL2_PT_OK;
		}
		if (pt->dma.tlbi_pin_count >= GL2_PT_MAX_DMA_TLBI_PINS)
			return GL2_PT_ERR_AGAIN;
	} else if (existing_slot < 0 && free_slot < 0) {
		return GL2_PT_ERR_OVERFLOW;
	}

	int rc = gl2_dma_pin_dart_root(pt, new_pfn, is_dart2_fmt);

	if (rc != GL2_PT_OK)
		return rc;

	gl2_dma_hw_write32(pt, mmio_va, pa, val);

	if (existing_active) {
		uint64_t old_pfn = pt->dma.ttbr_pins[existing_slot] >> GL2_TTBR_PIN_PFN_SHIFT;
		uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

		need_pins[(uint32_t)existing_slot >> 6] =
			(1ULL << ((uint32_t)existing_slot & 63U));
		pt->dma.ttbr_pins[existing_slot] = key | (new_pfn << GL2_TTBR_PIN_PFN_SHIFT);
		gl2_dma_queue_tlbi_pin_locked(pt,
					      ((uint32_t)old_pfn) | GL2_TLBI_PIN_AUX,
					      need_pins);
	} else if (existing_slot >= 0) {
		/* Reusing a ZOMBIE slot for the exact same (mmio_idx, reg_off) */
		pt->dma.ttbr_pins[existing_slot] = key | (new_pfn << GL2_TTBR_PIN_PFN_SHIFT);
		pt->dma.ttbr_pin_count++;
	} else {
		pt->dma.ttbr_pins[free_slot] = key | (new_pfn << GL2_TTBR_PIN_PFN_SHIFT);
		pt->dma.ttbr_pin_count++;
	}
	return GL2_PT_OK;
}

static int64_t gl2_dma_dart_poll_clear(const struct gl2_pt_state *pt,
				       uint64_t mmio_va, uint64_t pa,
				       uint32_t busy_mask)
{
	for (uint32_t i = 0; i < GL2_DART_TLBI_POLL_MAX; i++) {
		if ((gl2_dma_hw_read32(pt, mmio_va, pa) & busy_mask) == 0U)
			return GL2_PT_OK;
		gl2_dma_cpu_relax();
	}
	return GL2_PT_ERR_TIMEDOUT;
}

int64_t gl2_pt_dma_dart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_va, uint64_t val64,
				     uint64_t flags)
{
	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || flags != 0 ||
	    (mmio_va & 3ULL) != 0 || val64 > 0xFFFFFFFFULL)
		return GL2_PT_ERR_INVAL;

	uint64_t pa = 0;
	int rc = gl2_dma_resolve_mmio_va(pt, mmio_va, &pa);

	if (rc != GL2_PT_OK)
		return rc;

	uint32_t mmio_idx = 0;
	const struct gl2_pt_dma_mmio_range *r =
		gl2_dma_find_mmio(pt, pa, 4ULL, GL2_PT_DMA_MMIO_KIND_DART, &mmio_idx);

	if (!r)
		return GL2_PT_ERR_ACCES;

	uint64_t off = pa - r->pa_base;
	uint32_t val = (uint32_t)val64;
	bool is_t8110_reg = (r->flags & GL2_PT_DART_MMIO_F_T8110) != 0;
	bool is_usb4_reg = (r->flags & GL2_PT_DART_MMIO_F_T8020_USB4) != 0;
	bool is_dart2_fmt = is_t8110_reg ||
			    ((r->flags & GL2_PT_DART_MMIO_F_DART2_FMT) != 0);

	if (is_t8110_reg) {
		if (off >= GL2_DART2_TCR_BASE && off < GL2_DART2_TCR_END) {
			if (val & GL2_DART2_TCR_BYPASS_MASK)
				return GL2_PT_ERR_ACCES;
			gl2_dma_hw_write32(pt, mmio_va, pa, val);
			return GL2_PT_OK;
		}
		if (off >= GL2_DART2_TTBR_BASE && off < GL2_DART2_TTBR_END) {
			gl2_dma_lock_acquire(pt, cpu_id);
			int64_t ret = gl2_dma_dart_write_ttbr_locked(pt, mmio_idx, off,
								     true, is_dart2_fmt,
								     mmio_va, pa, val);
			gl2_dma_lock_release(pt);
			return ret;
		}
		if (off == GL2_DART2_TLB_CMD) {
			gl2_dma_hw_write32(pt, mmio_va, pa, val);
			if (!(val & GL2_DART2_TLB_CMD_RANGE)) {
				uint32_t op = (val >> GL2_DART2_TLB_CMD_OP_SHIFT) &
					      GL2_DART2_TLB_CMD_OP_MASK;
				if (op == GL2_DART2_TLB_CMD_OP_ALL ||
				    op == GL2_DART2_TLB_CMD_OP_SID) {
					int64_t prc = gl2_dma_dart_poll_clear(
						pt, mmio_va, pa, GL2_DART2_TLB_CMD_BUSY);
					if (prc != GL2_PT_OK)
						return prc;
					gl2_dma_lock_acquire(pt, cpu_id);
					gl2_dma_drain_tlbi_locked(
						pt, mmio_idx,
						op == GL2_DART2_TLB_CMD_OP_ALL,
						false, 0ULL,
						val & GL2_DART2_TLB_CMD_SID_MASK);
					gl2_dma_lock_release(pt);
				}
			}
			return GL2_PT_OK;
		}
		gl2_dma_hw_write32(pt, mmio_va, pa, val);
		return GL2_PT_OK;
	}

	uint64_t tcr_end = is_usb4_reg ? GL2_DART1_USB4_TCR_END : GL2_DART1_TCR_END;
	uint64_t ttbr_base = is_usb4_reg ? GL2_DART1_USB4_TTBR_BASE : GL2_DART1_TTBR_BASE;
	uint64_t ttbr_end = is_usb4_reg ? GL2_DART1_USB4_TTBR_END : GL2_DART1_TTBR_END;

	if (off >= GL2_DART1_TCR_BASE && off < tcr_end) {
		if (val & GL2_DART1_TCR_BYPASS_MASK)
			return GL2_PT_ERR_ACCES;
		gl2_dma_hw_write32(pt, mmio_va, pa, val);
		return GL2_PT_OK;
	}
	if (off >= ttbr_base && off < ttbr_end) {
		gl2_dma_lock_acquire(pt, cpu_id);
		int64_t ret = gl2_dma_dart_write_ttbr_locked(pt, mmio_idx, off,
							     false, is_dart2_fmt,
							     mmio_va, pa, val);
		gl2_dma_lock_release(pt);
		return ret;
	}
	if (off == GL2_DART1_STREAM_SEL0 || (is_usb4_reg && off == GL2_DART1_STREAM_SEL1)) {
		gl2_dma_lock_acquire(pt, cpu_id);
		gl2_dma_hw_write32(pt, mmio_va, pa, val);
		if (off == GL2_DART1_STREAM_SEL0) {
			pt->dma.mmio[mmio_idx].stream_select =
				(pt->dma.mmio[mmio_idx].stream_select & 0xFFFFFFFF00000000ULL) |
				(uint64_t)val;
		} else {
			pt->dma.mmio[mmio_idx].stream_select =
				(pt->dma.mmio[mmio_idx].stream_select & 0x00000000FFFFFFFFULL) |
				(((uint64_t)val) << 32);
		}
		gl2_dma_lock_release(pt);
		return GL2_PT_OK;
	}
	if (off == GL2_DART1_STREAM_CMD) {
		gl2_dma_hw_write32(pt, mmio_va, pa, val);
		if (val & GL2_DART1_STREAM_CMD_INV) {
			int64_t prc = gl2_dma_dart_poll_clear(pt, mmio_va, pa,
							      GL2_DART1_STREAM_CMD_BUSY);
			if (prc != GL2_PT_OK)
				return prc;
			gl2_dma_lock_acquire(pt, cpu_id);
			uint64_t sel = pt->dma.mmio[mmio_idx].stream_select;
			gl2_dma_drain_tlbi_locked(pt, mmio_idx, false, true, sel, 0U);
			gl2_dma_lock_release(pt);
		}
		return GL2_PT_OK;
	}
	gl2_dma_hw_write32(pt, mmio_va, pa, val);
	return GL2_PT_OK;
}

/* --- Mediated SART MMIO 32-bit write (0x0141) --- */

static int gl2_dma_sart_read_sibling(const struct gl2_pt_state *pt,
				     uint64_t cur_va, uint64_t cur_pa,
				     uint64_t cur_off, uint64_t target_off,
				     uint32_t *val_out)
{
	int64_t delta = (int64_t)target_off - (int64_t)cur_off;
	uint64_t sib_va = (uint64_t)((int64_t)cur_va + delta);
	uint64_t sib_pa = (uint64_t)((int64_t)cur_pa + delta);

	/* Ensure sibling register stays inside the same validated 16 KiB page */
	if ((sib_va & ~GL2_PT_PAGE_MASK) != (cur_va & ~GL2_PT_PAGE_MASK))
		return GL2_PT_ERR_FAULT;

	*val_out = gl2_dma_hw_read32(pt, sib_va, sib_pa);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_sart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_va, uint64_t val64,
				     uint64_t flags)
{
	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || flags != 0 ||
	    (mmio_va & 3ULL) != 0 || val64 > 0xFFFFFFFFULL)
		return GL2_PT_ERR_INVAL;

	uint64_t pa = 0;
	int rc = gl2_dma_resolve_mmio_va(pt, mmio_va, &pa);

	if (rc != GL2_PT_OK)
		return rc;

	const struct gl2_pt_dma_mmio_range *r =
		gl2_dma_find_mmio(pt, pa, 4ULL, GL2_PT_DMA_MMIO_KIND_SART, NULL);

	if (!r)
		return GL2_PT_ERR_ACCES;

	uint64_t off = pa - r->pa_base;
	uint32_t val = (uint32_t)val64;
	bool is_v3 = (r->flags & GL2_PT_SART_MMIO_F_V3) != 0;
	bool is_v4 = (r->flags & GL2_PT_SART_MMIO_F_V4) != 0;
	bool is_v34 = is_v3 || is_v4;
	uint64_t paddr_base = is_v4 ? GL2_SART_V4_PADDR_BASE : GL2_SART_V023_PADDR_BASE;
	uint64_t size_base = is_v4 ? GL2_SART_V4_SIZE_BASE : GL2_SART_V3_SIZE_BASE;

	if (off >= paddr_base && off < paddr_base + GL2_SART_ARRAY_BYTES) {
		uint64_t idx_off = off - paddr_base;

		if (val != 0U) {
			uint64_t s_pa = ((uint64_t)val) << GL2_SART_SHIFT;
			uint64_t check_sz = GL2_PT_4K_SIZE;

			if (is_v34) {
				uint32_t sz_reg = 0;

				rc = gl2_dma_sart_read_sibling(pt, mmio_va, pa, off,
							       size_base + idx_off, &sz_reg);
				if (rc != GL2_PT_OK)
					return rc;
				if (sz_reg != 0U)
					check_sz = ((uint64_t)sz_reg) << GL2_SART_SHIFT;
			}
			rc = gl2_dma_check_ordinary_ram_range(pt, s_pa, check_sz);
			if (rc != GL2_PT_OK)
				return rc;
		}
		gl2_dma_hw_write32(pt, mmio_va, pa, val);
		return GL2_PT_OK;
	}

	if (is_v34 && off >= size_base && off < size_base + GL2_SART_ARRAY_BYTES) {
		uint64_t idx_off = off - size_base;

		if (val != 0U) {
			uint32_t p_reg = 0;

			rc = gl2_dma_sart_read_sibling(pt, mmio_va, pa, off,
						       paddr_base + idx_off, &p_reg);
			if (rc != GL2_PT_OK)
				return rc;
			if (p_reg == 0U)
				return GL2_PT_ERR_ACCES;

			uint64_t s_pa = ((uint64_t)p_reg) << GL2_SART_SHIFT;
			uint64_t s_sz = ((uint64_t)val) << GL2_SART_SHIFT;

			rc = gl2_dma_check_ordinary_ram_range(pt, s_pa, s_sz);
			if (rc != GL2_PT_OK)
				return rc;
		}
		gl2_dma_hw_write32(pt, mmio_va, pa, val);
		return GL2_PT_OK;
	}

	if (off < GL2_SART_CFG_END) {
		if (is_v34) {
			if ((val & 0xFFU) != 0U) {
				uint32_t p_reg = 0, sz_reg = 0;

				rc = gl2_dma_sart_read_sibling(pt, mmio_va, pa, off,
							       paddr_base + off, &p_reg);
				if (rc != GL2_PT_OK)
					return rc;
				rc = gl2_dma_sart_read_sibling(pt, mmio_va, pa, off,
							       size_base + off, &sz_reg);
				if (rc != GL2_PT_OK)
					return rc;
				if (sz_reg != 0U) {
					if (p_reg == 0U)
						return GL2_PT_ERR_ACCES;
					rc = gl2_dma_check_ordinary_ram_range(
						pt,
						((uint64_t)p_reg) << GL2_SART_SHIFT,
						((uint64_t)sz_reg) << GL2_SART_SHIFT);
					if (rc != GL2_PT_OK)
						return rc;
				}
			}
		} else {
			/* SARTv0 (flags[28:24], size[18:0]) or SARTv2 (flags[31:24], size[23:0]) */
			bool is_v2 = (r->flags & GL2_PT_SART_MMIO_F_V2) != 0;
			uint32_t flag_mask = is_v2 ? 0xFF000000U : 0x1F000000U;
			uint32_t size_mask = is_v2 ? 0x00FFFFFFU : 0x0007FFFFU;

			if ((val & flag_mask) != 0U) {
				uint32_t sz_field = val & size_mask;
				uint32_t p_reg = 0;

				rc = gl2_dma_sart_read_sibling(pt, mmio_va, pa, off,
							       paddr_base + off, &p_reg);
				if (rc != GL2_PT_OK)
					return rc;
				if (sz_field == 0U || p_reg == 0U)
					return GL2_PT_ERR_ACCES;

				uint64_t s_pa = ((uint64_t)p_reg) << GL2_SART_SHIFT;
				uint64_t s_sz = ((uint64_t)sz_field) << GL2_SART_SHIFT;

				rc = gl2_dma_check_ordinary_ram_range(pt, s_pa, s_sz);
				if (rc != GL2_PT_OK)
					return rc;
			}
		}
		gl2_dma_hw_write32(pt, mmio_va, pa, val);
		return GL2_PT_OK;
	}

	/* Allow benign auxiliary/control writes outside entry arrays inside registered SART */
	gl2_dma_hw_write32(pt, mmio_va, pa, val);
	return GL2_PT_OK;
}
