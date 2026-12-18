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
 *   3. Registered DART and SART MMIO windows are mapped exclusively inside
 *      monitor-private TTBR0 (Device-nGnRnE, G:RW/N:--), cannot be mapped
 *      writable (or GL2-writable) in Stage-1 or mapped at all in Stage-2,
 *      and reject pre-existing writable Stage-1 or any Stage-2 aliases at
 *      registration time. Mediated 32-bit MMIO writes take physical
 *      addresses and access hardware exclusively via monitor-private TTBR0.
 *   4. DART TTBR/TCR mediation rejects bypass and stream-remap modes,
 *      enforces root-level agreement with TCR.FOUR_LEVEL, pins active and
 *      quarantined roots/children/leaves until verified hardware IOTLB
 *      (and context-cache, when PARAMS2.CTC is set) invalidation completes.
 *   5. SART mediation serializes register pairs under dma->lock, validates
 *      the full enabled physical window against ORDINARY RAM on every
 *      CONFIG/PADDR/SIZE update, and pins every covered 16 KiB frame while
 *      the SART entry is enabled.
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
#define GL2_DART_PARAMS2		0x04ULL
#define GL2_DART1_STREAM_CMD		0x20ULL
#define GL2_DART1_STREAM_CMD_BUSY	(1U << 2)
#define GL2_DART1_STREAM_CMD_INV	(1U << 20)
#define GL2_DART1_STREAM_SEL0		0x34ULL
#define GL2_DART1_STREAM_SEL1		0x38ULL
#define GL2_DART1_REMAP_BASE		0x80ULL
#define GL2_DART1_REMAP_END		0x90ULL
#define GL2_DART1_USB4_REMAP_END	0xC0ULL
#define GL2_DART1_TCR_BASE		0x100ULL
#define GL2_DART1_TCR_END		0x140ULL
#define GL2_DART1_USB4_TCR_END		0x200ULL
#define GL2_DART1_TCR_BYPASS_MASK	((1U << 8) | (1U << 12))
#define GL2_DART1_TCR_REMAP_EN		(1U << 24)
#define GL2_DART1_TTBR_BASE		0x200ULL
#define GL2_DART1_TTBR_END		0x300ULL
#define GL2_DART1_USB4_TTBR_BASE	0x400ULL
#define GL2_DART1_USB4_TTBR_END		0x800ULL
#define GL2_DART1_TTBR_VALID		(1U << 31)

#define GL2_DART2_PARAMS2_CTC		(1U << 4)
#define GL2_DART2_TLB_CMD		0x80ULL
#define GL2_DART2_TLB_CMD_BUSY		(1U << 31)
#define GL2_DART2_TLB_CMD_RANGE		(1U << 14)
#define GL2_DART2_TLB_CMD_OP_SHIFT	8U
#define GL2_DART2_TLB_CMD_OP_MASK	0x7U
#define GL2_DART2_TLB_CMD_OP_ALL	0U
#define GL2_DART2_TLB_CMD_OP_SID	1U
#define GL2_DART2_TLB_CMD_SID_MASK	0xFFU
#define GL2_DART2_CTC_FLUSH		0x600ULL
#define GL2_DART2_TCR_BASE		0x1000ULL
#define GL2_DART2_TCR_END		0x1400ULL
#define GL2_DART2_TCR_TRANSLATE_EN	(1U << 0)
#define GL2_DART2_TCR_BYPASS_MASK	(0x2U | 0x4U)
#define GL2_DART2_TCR_FOUR_LEVEL	(1U << 3)
#define GL2_DART2_TCR_REMAP_EN		(1U << 7)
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

/* ANS2 NVMMU register offsets inside the 16 KiB NVMMU page (+0x28000) */
#define GL2_NVMMU_NUM_TCBS		0x100ULL
#define GL2_NVMMU_ASQ_TCB_BASE		0x108ULL
#define GL2_NVMMU_IOSQ_TCB_BASE		0x110ULL
#define GL2_NVMMU_TCB_INVAL		0x118ULL
#define GL2_NVMMU_TCB_STAT		0x120ULL
#define GL2_NVMMU_SECURE_LSQ_CTRL	0x13CULL
#define GL2_NVMMU_SECURE_LSQ_EN		1U
#define GL2_NVMMU_TCB_SIZE		128ULL
#define GL2_NVMMU_PRP_PER_4K		512U
#define GL2_NVMMU_PRP_MAX_SUBPAGES	4U
#define GL2_NVMMU_TCB_DMA_MASK		0x03U
#define GL2_NVMMU_TCB_FLAGS_ALLOWED	0x07U
#define GL2_NVME_REG_CC			0x14ULL
#define GL2_NVME_REG_CSTS		0x1CULL
#define GL2_NVME_CC_ENABLE		(1U << 0)
#define GL2_NVME_CSTS_RDY		(1U << 0)

/* Packed ctrl->slots[tag] layout */
#define GL2_NVMMU_SLOT_ACTIVE		(1ULL << 0)
#define GL2_NVMMU_SLOT_IOSQ		(1ULL << 1)
#define GL2_NVMMU_SLOT_NPRPS_SHIFT	16U
#define GL2_NVMMU_SLOT_NPRPS_MASK	0xFFFULL
#define GL2_NVMMU_SLOT_PRP_PFN_SHIFT	32U

/*
 * Packed ttbr_pins[] encoding:
 *   [63:32] root_pfn (preserved on ZOMBIE until slot reuse/reclaim)
 *   [31:16] reg_off
 *   [15:8]  mmio_idx
 *   [2]     l1 (1 if pinned root is level-1 4-level root, 0 if level-2)
 *   [1]     zombie (cleared in hardware, awaiting IOTLB flush)
 *   [0]     used
 */
#define GL2_TTBR_PIN_USED		(1ULL << 0)
#define GL2_TTBR_PIN_ZOMBIE		(1ULL << 1)
#define GL2_TTBR_PIN_L1			(1ULL << 2)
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

static inline void gl2_dma_clean_poc(const void *va, size_t len)
{
#ifdef GL2_PT_HOST
	(void)va;
	(void)len;
#else
	if (len == 0)
		return;
	uintptr_t addr = (uintptr_t)va & ~(uintptr_t)63U;
	uintptr_t end = (uintptr_t)va + len;

	__asm__ volatile("dsb ishst" ::: "memory");
	while (addr < end) {
		__asm__ volatile("dc cvac, %0" :: "r"(addr) : "memory");
		addr += 64U;
	}
	__asm__ volatile("dsb sy" ::: "memory");
#endif
}

static inline void gl2_dma_clean_inval_poc(const void *va, size_t len)
{
#ifdef GL2_PT_HOST
	(void)va;
	(void)len;
#else
	if (len == 0)
		return;
	uintptr_t addr = (uintptr_t)va & ~(uintptr_t)63U;
	uintptr_t end = (uintptr_t)va + len;

	__asm__ volatile("dsb sy" ::: "memory");
	while (addr < end) {
		__asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
		addr += 64U;
	}
	__asm__ volatile("dsb sy" ::: "memory");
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

static inline bool gl2_dma_full_ready(const struct gl2_pt_state *pt)
{
	return pt != NULL &&
	       pt->magic == GL2_PT_STATE_MAGIC &&
	       pt->mode == GL2_PT_MODE_FULL &&
	       pt->frame_table_va != 0 &&
	       pt->dma_state_va != 0;
}

static inline bool gl2_dma_full_active(const struct gl2_pt_state *pt)
{
	return gl2_dma_full_ready(pt) &&
	       __atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0;
}

static inline void gl2_dma_lock_acquire(struct gl2_pt_state *pt,
					struct gl2_pt_dma_state *dma,
					uint32_t cpu_id)
{
	uint32_t token = cpu_id + 1U;

	for (;;) {
		uint32_t expected = 0;

		if (__atomic_compare_exchange_n(&dma->lock, &expected, token,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
			if (cpu_id < GL2_PT_MAX_CPUS)
				__atomic_store_n(&pt->cpus[cpu_id].dma_lock_held, 1U,
						 __ATOMIC_RELAXED);
			return;
		}
		gl2_dma_cpu_relax();
	}
}

static inline void gl2_dma_lock_release(struct gl2_pt_state *pt,
					struct gl2_pt_dma_state *dma,
					uint32_t cpu_id)
{
	if (cpu_id < GL2_PT_MAX_CPUS)
		__atomic_store_n(&pt->cpus[cpu_id].dma_lock_held, 0U, __ATOMIC_RELAXED);
	__atomic_store_n(&dma->lock, 0U, __ATOMIC_RELEASE);
}

void gl2_pt_dma_abort_cleanup(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!dma || pt->magic != GL2_PT_STATE_MAGIC || cpu_id >= GL2_PT_MAX_CPUS)
		return;
	if (__atomic_load_n(&dma->lock, __ATOMIC_RELAXED) == cpu_id + 1U)
		gl2_dma_lock_release(pt, dma, cpu_id);
}

/* --- Monitor-private TTBR0 MMIO mapping and access helpers --- */

static int gl2_dma_dev_mair_idx(const struct gl2_pt_state *pt)
{
	uint64_t mair = pt->host_mair_el1;

#ifndef GL2_PT_HOST
	if (!pt->host_baseline_captured)
		__asm__ volatile("mrs %0, mair_el1" : "=r"(mair));
#else
	if (mair == 0ULL)
		return 3; /* Linux arm64 MT_DEVICE_nGnRnE default in host tests */
#endif

	for (int i = 0; i < 8; i++) {
		if (((mair >> (i * 8)) & 0xFFULL) == 0x00ULL)
			return i;
	}
	for (int i = 0; i < 8; i++) {
		if (((mair >> (i * 8)) & 0xFFULL) == 0x04ULL)
			return i;
	}
	return -1;
}

static inline uint32_t gl2_dma_hw_read32(const struct gl2_pt_state *pt,
					 const struct gl2_pt_dma_mmio_range *r,
					 uint64_t off)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_read32)
		return pt->host_ops->mmio_read32(r->pa_base + off, pt->host_opaque);
	(void)r;
	(void)off;
	return 0U;
#else
	uintptr_t va = (uintptr_t)(pt->dma_mmio_va_base +
				   (((uint64_t)r->l3_slot) << GL2_PT_PAGE_SHIFT) + off);
	uint32_t val = *(const volatile uint32_t *)va;

	__asm__ volatile("dsb sy" ::: "memory");
	return val;
#endif
}

static inline void gl2_dma_hw_write32(struct gl2_pt_state *pt,
				      const struct gl2_pt_dma_mmio_range *r,
				      uint64_t off, uint32_t val)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_write32)
		pt->host_ops->mmio_write32(r->pa_base + off, val, pt->host_opaque);
#else
	uintptr_t va = (uintptr_t)(pt->dma_mmio_va_base +
				   (((uint64_t)r->l3_slot) << GL2_PT_PAGE_SHIFT) + off);

	__asm__ volatile("dsb sy" ::: "memory");
	*(volatile uint32_t *)va = val;
	__asm__ volatile("dsb sy" ::: "memory");
#endif
}

static inline void gl2_dma_hw_write64(struct gl2_pt_state *pt,
				      const struct gl2_pt_dma_mmio_range *r,
				      uint64_t off, uint64_t val, bool split32)
{
	if (split32) {
		gl2_dma_hw_write32(pt, r, off, (uint32_t)(val & 0xFFFFFFFFULL));
		gl2_dma_hw_write32(pt, r, off + 4ULL, (uint32_t)(val >> 32));
		return;
	}
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_write64) {
		pt->host_ops->mmio_write64(r->pa_base + off, val, pt->host_opaque);
	} else if (pt->host_ops && pt->host_ops->mmio_write32) {
		pt->host_ops->mmio_write32(r->pa_base + off,
					   (uint32_t)(val & 0xFFFFFFFFULL),
					   pt->host_opaque);
		pt->host_ops->mmio_write32(r->pa_base + off + 4ULL,
					   (uint32_t)(val >> 32),
					   pt->host_opaque);
	}
#else
	uintptr_t va = (uintptr_t)(pt->dma_mmio_va_base +
				   (((uint64_t)r->l3_slot) << GL2_PT_PAGE_SHIFT) + off);

	__asm__ volatile("dsb sy" ::: "memory");
	*(volatile uint64_t *)va = val;
	__asm__ volatile("dsb sy" ::: "memory");
#endif
}

static inline uint32_t gl2_dma_nvmmu_status_read32(const struct gl2_pt_state *pt,
						   const struct gl2_pt_dma_nvmmu_ctrl *c,
						   uint64_t off)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_read32)
		return pt->host_ops->mmio_read32(c->status_pa + off, pt->host_opaque);
	return 0U;
#else
	uintptr_t va = (uintptr_t)(pt->dma_mmio_va_base +
				   (((uint64_t)c->status_l3_slot) << GL2_PT_PAGE_SHIFT) + off);
	uint32_t val = *(const volatile uint32_t *)va;

	__asm__ volatile("dsb sy" ::: "memory");
	return val;
#endif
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

/* Lock any Stage-1/Stage-2 PT frame for read-only inspection during MMIO registration */
static bool gl2_dma_try_lock_any_pt(struct gl2_pt_state *pt, uint64_t pfn,
				    uint64_t *fr_out)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (cur & (GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK)) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (!gl2_fr_is_pt_type(gl2_fr_type(cur)))
			return false;
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, cur | GL2_FR_PT_LOCK,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
			*fr_out = cur | GL2_FR_PT_LOCK;
			return true;
		}
	}
}

static inline void gl2_dma_unlock_any_pt(struct gl2_pt_state *pt, uint64_t pfn)
{
	__atomic_fetch_and(&gl2_dma_frames(pt)[pfn], ~GL2_FR_PT_LOCK, __ATOMIC_RELEASE);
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

		if (ref == 0ULL)
			return;
		uint64_t next = gl2_fr_with_ref_cnt(cur, ref - 1ULL);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_RELEASE, __ATOMIC_RELAXED))
			return;
	}
}

static int gl2_dma_pin_dart_root(struct gl2_pt_state *pt, uint64_t pfn,
				 bool expect_dart2, bool is_t8110_reg,
				 uint32_t *root_level_out)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		uint32_t lvl = gl2_fr_level(cur);

		if (gl2_fr_type(cur) != GL2_PT_FRAME_DART_PT ||
		    !gl2_fr_is_root(cur) ||
		    gl2_fr_is_dart2(cur) != expect_dart2)
			return GL2_PT_ERR_ACCES;
		/* Non-T8110 DARTs (T8020/T6000/USB4) only support 3-level (L2) roots */
		if (!is_t8110_reg && lvl != 2U)
			return GL2_PT_ERR_ACCES;
		if (lvl != 1U && lvl != 2U)
			return GL2_PT_ERR_ACCES;

		uint32_t aux = gl2_fr_aux_cnt(cur);

		if ((uint64_t)aux >= GL2_FR_AUX_MAX)
			return GL2_PT_ERR_OVERFLOW;

		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(aux + 1U)) << GL2_FR_AUX_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
			if (root_level_out)
				*root_level_out = lvl;
			return GL2_PT_OK;
		}
	}
}

static void gl2_dma_unpin_dart_root(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
		uint32_t aux = gl2_fr_aux_cnt(cur);

		if (aux == 0U)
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
	uint64_t ref = gl2_fr_ref_cnt(fr);

	if ((ref & 1ULL) == 0ULL)
		return false;
	*parent_pfn_out = (ref >> 1) |
			  (((uint64_t)(gl2_fr_aux_cnt(fr) & 3U)) << 24);
	return true;
}

static uint32_t gl2_dma_ttbr_slot_sid(const struct gl2_pt_dma_state *dma, uint64_t entry)
{
	uint32_t mmio_idx = (uint32_t)((entry & GL2_TTBR_PIN_IDX_MASK) >> GL2_TTBR_PIN_IDX_SHIFT);
	uint64_t reg_off = (entry & GL2_TTBR_PIN_OFF_MASK) >> GL2_TTBR_PIN_OFF_SHIFT;
	uint32_t flags = (mmio_idx < GL2_PT_MAX_DMA_MMIO) ? dma->mmio[mmio_idx].flags : 0U;

	if (flags & GL2_PT_DART_MMIO_F_T8110)
		return (uint32_t)((reg_off - GL2_DART2_TTBR_BASE) >> 2);
	if (flags & GL2_PT_DART_MMIO_F_T8020_USB4)
		return (uint32_t)((reg_off - GL2_DART1_USB4_TTBR_BASE) >> 4);
	return (uint32_t)((reg_off - GL2_DART1_TTBR_BASE) >> 4);
}

/*
 * Walk from table_pfn up to its DART root and collect EVERY TTBR pin slot
 * (active, ZOMBIE, or replaced-and-still-quarantined in tlbi_pins[]) whose
 * IOTLB may still cache translations reached through that root.
 */
static bool gl2_dma_table_need_pins_locked(const struct gl2_pt_state *pt,
					   const struct gl2_pt_dma_state *dma,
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

			/* 1. Active AND ZOMBIE TTBR slots pointing to cur_pfn */
			for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
				uint64_t entry = dma->ttbr_pins[s];

				if (!(entry & GL2_TTBR_PIN_USED))
					continue;
				if ((entry >> GL2_TTBR_PIN_PFN_SHIFT) == cur_pfn) {
					need_pins[s >> 6] |= (1ULL << (s & 63U));
					any = true;
				}
			}

			/* 2. Pending root AUX pins in tlbi_pins[] (replaced or reused TTBR slots) */
			uint32_t target_aux = ((uint32_t)cur_pfn) | GL2_TLBI_PIN_AUX;

			for (uint32_t j = 0; j < dma->tlbi_pin_count; j++) {
				if (dma->tlbi_pins[j].pfn_and_kind == target_aux) {
					need_pins[0] |= dma->tlbi_pins[j].need_pins[0];
					need_pins[1] |= dma->tlbi_pins[j].need_pins[1];
					need_pins[2] |= dma->tlbi_pins[j].need_pins[2];
					need_pins[3] |= dma->tlbi_pins[j].need_pins[3];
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

static void gl2_dma_queue_tlbi_pin_locked(struct gl2_pt_dma_state *dma,
					  uint32_t pfn_and_kind,
					  const uint64_t need_pins[4])
{
	uint32_t idx = dma->tlbi_pin_count;

	if (idx >= GL2_PT_MAX_DMA_TLBI_PINS)
		return;
	dma->tlbi_pins[idx].pfn_and_kind = pfn_and_kind;
	dma->tlbi_pins[idx].pad = 0U;
	dma->tlbi_pins[idx].need_pins[0] = need_pins[0];
	dma->tlbi_pins[idx].need_pins[1] = need_pins[1];
	dma->tlbi_pins[idx].need_pins[2] = need_pins[2];
	dma->tlbi_pins[idx].need_pins[3] = need_pins[3];
	dma->tlbi_pin_count = idx + 1U;
}

static void gl2_dma_drain_tlbi_locked(struct gl2_pt_state *pt,
				      struct gl2_pt_dma_state *dma,
				      uint32_t mmio_idx,
				      bool all_sids,
				      bool use_sid_mask,
				      uint64_t sid_mask,
				      uint32_t single_sid)
{
	if (dma->tlbi_pin_count == 0U)
		return;

	uint64_t clear_mask[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t entry = dma->ttbr_pins[s];

		if (!(entry & GL2_TTBR_PIN_USED))
			continue;
		uint32_t slot_idx = (uint32_t)((entry & GL2_TTBR_PIN_IDX_MASK) >>
					       GL2_TTBR_PIN_IDX_SHIFT);
		if (slot_idx != mmio_idx)
			continue;
		if (all_sids) {
			clear_mask[s >> 6] |= (1ULL << (s & 63U));
		} else {
			uint32_t sid = gl2_dma_ttbr_slot_sid(dma, entry);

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

	while (i < dma->tlbi_pin_count) {
		struct gl2_pt_dma_tlbi_pin *pin = &dma->tlbi_pins[i];

		pin->need_pins[0] &= ~clear_mask[0];
		pin->need_pins[1] &= ~clear_mask[1];
		pin->need_pins[2] &= ~clear_mask[2];
		pin->need_pins[3] &= ~clear_mask[3];

		if ((pin->need_pins[0] | pin->need_pins[1] |
		     pin->need_pins[2] | pin->need_pins[3]) == 0ULL) {
			uint32_t pfn_and_kind = pin->pfn_and_kind;
			uint32_t last = dma->tlbi_pin_count - 1U;

			if (i != last) {
				dma->tlbi_pins[i].pfn_and_kind = dma->tlbi_pins[last].pfn_and_kind;
				dma->tlbi_pins[i].pad = dma->tlbi_pins[last].pad;
				dma->tlbi_pins[i].need_pins[0] = dma->tlbi_pins[last].need_pins[0];
				dma->tlbi_pins[i].need_pins[1] = dma->tlbi_pins[last].need_pins[1];
				dma->tlbi_pins[i].need_pins[2] = dma->tlbi_pins[last].need_pins[2];
				dma->tlbi_pins[i].need_pins[3] = dma->tlbi_pins[last].need_pins[3];
			}
			dma->tlbi_pins[last].pfn_and_kind = 0U;
			dma->tlbi_pins[last].need_pins[0] = 0ULL;
			dma->tlbi_pins[last].need_pins[1] = 0ULL;
			dma->tlbi_pins[last].need_pins[2] = 0ULL;
			dma->tlbi_pins[last].need_pins[3] = 0ULL;
			dma->tlbi_pin_count = last;
			gl2_dma_release_tlbi_pin(pt, pfn_and_kind);
		} else {
			i++;
		}
	}

	/* Reclaim any ZOMBIE TTBR slots no longer referenced by pending TLBI pins */
	uint64_t still_used[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

	for (uint32_t j = 0; j < dma->tlbi_pin_count; j++) {
		still_used[0] |= dma->tlbi_pins[j].need_pins[0];
		still_used[1] |= dma->tlbi_pins[j].need_pins[1];
		still_used[2] |= dma->tlbi_pins[j].need_pins[2];
		still_used[3] |= dma->tlbi_pins[j].need_pins[3];
	}
	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t entry = dma->ttbr_pins[s];

		if ((entry & GL2_TTBR_PIN_ZOMBIE) &&
		    !(still_used[s >> 6] & (1ULL << (s & 63U))))
			dma->ttbr_pins[s] = 0ULL;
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
	/* DART levels: 1=4-level DART2 root, 2=3-level root / 4-level mid, 3=leaf */
	if (pt_level < 1U || pt_level > 3U)
		return GL2_PT_ERR_INVAL;
	if ((pt_flags & ~valid_flags) != 0)
		return GL2_PT_ERR_INVAL;

	bool is_root = (pt_flags & GL2_PT_RETYPE_IS_ROOT) != 0;
	bool is_dart2 = (pt_flags & GL2_PT_RETYPE_DART2) != 0;

	if (is_root && pt_level == 3U)
		return GL2_PT_ERR_INVAL;
	/* DART1 (T8020/USB4) has no 4-level mode; disallow L1 root for DART1 */
	if (is_root && !is_dart2 && pt_level == 1U)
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
	if (gl2_fr_ref_cnt(cur) != 0ULL || gl2_fr_is_frozen(cur)) {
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
	gl2_dma_clean_poc(words, GL2_PT_PAGE_SIZE);

	uint64_t next = gl2_fr_make(GL2_PT_FRAME_DART_PT, (uint32_t)pt_level,
				    is_dart2 ? 1U : 0U, is_root, 0ULL, 0U, 0U);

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

	if (gl2_fr_ref_cnt(cur) != 0ULL ||
	    gl2_fr_aux_cnt(cur) != 0U ||
	    gl2_fr_valid_cnt(cur) != 0U) {
		gl2_dma_unlock_dart_pt_for_retype(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_BUSY;
	}

	gl2_dma_tlbi_all(pt);

	__atomic_store_n(&gl2_dma_frames(pt)[pfn],
			 gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 0ULL, 0U, 0U),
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

	/*
	 * Branch entry (level 1 or 2): caller holds dma->lock and parent PT_LOCK.
	 * Acquire child PT_LOCK briefly around linking so concurrent leaf clears
	 * on child_pfn cannot race with linking child_pfn into a live tree.
	 */
	if (level < 3U) {
		if ((pa & GL2_PT_PAGE_MASK) != 0)
			return GL2_PT_ERR_INVAL;
		if (!gl2_dma_pa_in_ram(pt, pa))
			return GL2_PT_ERR_FAULT;
		if (parent_pfn >= GL2_DART_PARENT_PFN_MAX)
			return GL2_PT_ERR_OVERFLOW;

		uint64_t child_pfn = gl2_dma_pa_to_pfn(pt, pa);
		uint64_t *frames = gl2_dma_frames(pt);
		uint64_t cur = 0;

		if (child_pfn == parent_pfn)
			return GL2_PT_ERR_ACCES;

		int lrc = gl2_dma_lock_dart_pt_frame(pt, child_pfn, &cur);

		if (lrc != GL2_PT_OK)
			return lrc;

		if (gl2_fr_is_root(cur) ||
		    gl2_fr_level(cur) != level + 1U ||
		    gl2_fr_is_dart2(cur) != is_dart2) {
			gl2_dma_unlock_dart_pt_frame(pt, child_pfn);
			return GL2_PT_ERR_ACCES;
		}
		if (gl2_fr_ref_cnt(cur) != 0ULL || gl2_fr_aux_cnt(cur) != 0U) {
			gl2_dma_unlock_dart_pt_frame(pt, child_pfn);
			return GL2_PT_ERR_BUSY;
		}

		uint64_t enc_ref = 1ULL | ((parent_pfn & 0xFFFFFFULL) << 1);
		uint32_t enc_aux = (uint32_t)((parent_pfn >> 24) & 0x3ULL);
		uint64_t next = (gl2_fr_with_ref_cnt(cur, enc_ref) &
				 ~(GL2_FR_AUX_MASK | GL2_FR_PT_LOCK)) |
				(((uint64_t)enc_aux) << GL2_FR_AUX_SHIFT);

		__atomic_store_n(&frames[child_pfn], next, __ATOMIC_RELEASE);
		return GL2_PT_OK;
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
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (!cpu || !dma)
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
	/* Global lock order: dma->lock -> PT_LOCK -> TYPE_LOCK */
	bool hold_dma_lock = (expected_level < 3U) || !(new_pte & GL2_DART_PTE_VALID);

retry_with_dma_lock:
	if (hold_dma_lock)
		gl2_dma_lock_acquire(pt, dma, cpu_id);

	uint64_t fr = 0;
	int rc = gl2_dma_lock_dart_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK) {
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		return rc;
	}

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_level(fr) != expected_level) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_INVAL;
	}

	bool is_dart2 = gl2_fr_is_dart2(fr);
	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	uint64_t cur_old = __atomic_load_n(&tbl[index], __ATOMIC_ACQUIRE);
	uint32_t old_pin = 0U;
	bool old_has_pin = gl2_dma_entry_to_tlbi_pin(pt, expected_level, is_dart2,
						     cur_old, &old_pin);

	/* Rare leaf-replace case: drop PT_LOCK and re-acquire in dma->lock -> PT_LOCK order */
	if (old_has_pin && !hold_dma_lock) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		hold_dma_lock = true;
		goto retry_with_dma_lock;
	}

	uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
	bool live = false;

	if (old_has_pin) {
		live = gl2_dma_table_need_pins_locked(pt, dma, pfn, need_pins);
		if (live && dma->tlbi_pin_count >= GL2_PT_MAX_DMA_TLBI_PINS) {
			gl2_dma_unlock_dart_pt_frame(pt, pfn);
			cpu->held_lock_count = 0;
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_AGAIN;
		}
	}

	rc = gl2_dma_acquire_dart_entry(pt, pfn, expected_level, is_dart2, new_pte, allow_mmio);
	if (rc != GL2_PT_OK) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		return rc;
	}

	uint64_t old_pte = __atomic_exchange_n(&tbl[index], new_pte, __ATOMIC_ACQ_REL);

	gl2_dma_adjust_valid_cnt(pt, pfn,
				 (old_pte & GL2_DART_PTE_VALID) != 0,
				 (new_pte & GL2_DART_PTE_VALID) != 0);
	if (old_has_pin && live)
		gl2_dma_queue_tlbi_pin_locked(dma, old_pin, need_pins);

	gl2_dma_unlock_dart_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	if (hold_dma_lock)
		gl2_dma_lock_release(pt, dma, cpu_id);
	if (old_has_pin && !live)
		gl2_dma_release_tlbi_pin(pt, old_pin);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_dart_cmpxchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t table_pa, uint64_t index,
				      uint64_t expected_old_pte, uint64_t new_pte,
				      uint64_t level_and_flags,
				      uint64_t *actual_old_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (actual_old_out)
		*actual_old_out = 0;
	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (!cpu || !dma)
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
	bool hold_dma_lock = (expected_level < 3U) ||
			     (expected_old_pte & GL2_DART_PTE_VALID) != 0;

	if (hold_dma_lock)
		gl2_dma_lock_acquire(pt, dma, cpu_id);

	uint64_t fr = 0;
	int rc = gl2_dma_lock_dart_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK) {
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		return rc;
	}

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_level(fr) != expected_level) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_INVAL;
	}

	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	uint64_t cur_pte = __atomic_load_n(&tbl[index], __ATOMIC_ACQUIRE);

	if (cur_pte != expected_old_pte) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		if (actual_old_out)
			*actual_old_out = cur_pte;
		return GL2_PT_ERR_AGAIN;
	}

	bool is_dart2 = gl2_fr_is_dart2(fr);
	uint32_t old_pin = 0U;
	bool old_has_pin = gl2_dma_entry_to_tlbi_pin(pt, expected_level, is_dart2,
						     expected_old_pte, &old_pin);
	uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
	bool live = false;

	if (old_has_pin) {
		live = gl2_dma_table_need_pins_locked(pt, dma, pfn, need_pins);
		if (live && dma->tlbi_pin_count >= GL2_PT_MAX_DMA_TLBI_PINS) {
			gl2_dma_unlock_dart_pt_frame(pt, pfn);
			cpu->held_lock_count = 0;
			gl2_dma_lock_release(pt, dma, cpu_id);
			if (actual_old_out)
				*actual_old_out = expected_old_pte;
			return GL2_PT_ERR_AGAIN;
		}
	}

	rc = gl2_dma_acquire_dart_entry(pt, pfn, expected_level, is_dart2, new_pte, allow_mmio);
	if (rc != GL2_PT_OK) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		return rc;
	}

	uint64_t observed = expected_old_pte;

	if (!__atomic_compare_exchange_n(&tbl[index], &observed, new_pte,
					 false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		gl2_dma_release_dart_entry_now(pt, expected_level, is_dart2, new_pte);
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		if (actual_old_out)
			*actual_old_out = observed;
		return GL2_PT_ERR_AGAIN;
	}

	gl2_dma_adjust_valid_cnt(pt, pfn,
				 (expected_old_pte & GL2_DART_PTE_VALID) != 0,
				 (new_pte & GL2_DART_PTE_VALID) != 0);
	if (old_has_pin && live)
		gl2_dma_queue_tlbi_pin_locked(dma, old_pin, need_pins);

	gl2_dma_unlock_dart_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	if (hold_dma_lock)
		gl2_dma_lock_release(pt, dma, cpu_id);
	if (old_has_pin && !live)
		gl2_dma_release_tlbi_pin(pt, old_pin);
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
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (fail_idx_out)
		*fail_idx_out = 0;
	if (!gl2_dma_full_active(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (!cpu || !dma)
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
	bool hold_dma_lock = (mode == GL2_PT_DART_RANGE_CLEAR);

retry_range_lock:
	if (hold_dma_lock)
		gl2_dma_lock_acquire(pt, dma, cpu_id);

	uint64_t fr = 0;
	int rc = gl2_dma_lock_dart_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK) {
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		return rc;
	}

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	/* WRITE_RANGE operates strictly on leaf DART tables (level 3) */
	if (gl2_fr_level(fr) != 3U) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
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
			live = gl2_dma_table_need_pins_locked(pt, dma, pfn, need_pins);
			if (live && need_slots > (GL2_PT_MAX_DMA_TLBI_PINS - dma->tlbi_pin_count)) {
				gl2_dma_unlock_dart_pt_frame(pt, pfn);
				cpu->held_lock_count = 0;
				gl2_dma_lock_release(pt, dma, cpu_id);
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
						gl2_dma_queue_tlbi_pin_locked(dma, old_pin,
									      need_pins);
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
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_OK;
	}

	/* SET mode: validate pa_step and ensure no PA overflow past format OA limit */
	uint64_t max_pa = is_dart2 ? GL2_DART2_MAX_PA : GL2_DART1_MAX_PA;
	uint64_t align_mask = is_dart2 ? GL2_PT_PAGE_MASK : GL2_PT_4K_MASK;

	if (pa_step != 0 && (pa_step & align_mask) != 0) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_INVAL;
	}

	uint64_t base_pa = gl2_dart_pte_to_pa(first_pte, is_dart2);

	if (base_pa >= max_pa ||
	    (pa_step != 0 && ((uint64_t)(count - 1U)) > (max_pa - 1ULL - base_pa) / pa_step)) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (hold_dma_lock)
			gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_INVAL;
	}

	/* Check whether any target slot already holds a pinned RAM leaf */
	uint32_t need_slots = 0U;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t cur_old = __atomic_load_n(&tbl[start_idx + i], __ATOMIC_ACQUIRE);
		uint32_t tmp_pin = 0U;

		if (gl2_dma_entry_to_tlbi_pin(pt, 3U, is_dart2, cur_old, &tmp_pin))
			need_slots++;
	}

	/* Displacing existing valid leaves requires dma->lock BEFORE PT_LOCK */
	if (need_slots > 0U && !hold_dma_lock) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		hold_dma_lock = true;
		goto retry_range_lock;
	}

	uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
	bool live = false;

	if (need_slots > 0U) {
		live = gl2_dma_table_need_pins_locked(pt, dma, pfn, need_pins);
		if (live && need_slots > (GL2_PT_MAX_DMA_TLBI_PINS - dma->tlbi_pin_count)) {
			gl2_dma_unlock_dart_pt_frame(pt, pfn);
			cpu->held_lock_count = 0;
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_AGAIN;
		}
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
			if (hold_dma_lock)
				gl2_dma_lock_release(pt, dma, cpu_id);
			if (fail_idx_out)
				*fail_idx_out = i;
			return rc;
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
					gl2_dma_queue_tlbi_pin_locked(dma, old_pin, need_pins);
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

	gl2_dma_unlock_dart_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	if (hold_dma_lock)
		gl2_dma_lock_release(pt, dma, cpu_id);
	return GL2_PT_OK;
}

/* --- Physical DMA RAM range validation & SART frame pinning --- */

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

static int gl2_dma_pin_ordinary_ram_range(struct gl2_pt_state *pt,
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
	uint64_t *frames = gl2_dma_frames(pt);

	for (uint64_t pfn = pfn_start; pfn <= pfn_end; pfn++) {
		int rc = GL2_PT_OK;

		for (;;) {
			uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

			if (cur & GL2_FR_TYPE_LOCK) {
				gl2_dma_cpu_relax();
				continue;
			}
			if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY || gl2_fr_is_frozen(cur)) {
				rc = GL2_PT_ERR_ACCES;
				break;
			}
			uint64_t ref = gl2_fr_ref_cnt(cur);

			if (ref >= gl2_fr_ref_max(GL2_PT_FRAME_ORDINARY)) {
				rc = GL2_PT_ERR_OVERFLOW;
				break;
			}
			uint64_t next = gl2_fr_with_ref_cnt(cur, ref + 1ULL);

			if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
							false, __ATOMIC_ACQ_REL,
							__ATOMIC_RELAXED))
				break;
		}
		if (rc != GL2_PT_OK) {
			for (uint64_t rb = pfn_start; rb < pfn; rb++)
				gl2_dma_release_frame_ref(pt, rb);
			return rc;
		}
	}
	return GL2_PT_OK;
}

static void gl2_dma_unpin_ordinary_ram_range(struct gl2_pt_state *pt,
					     uint64_t pa, uint64_t size)
{
	if (size == 0 || !gl2_dma_range_in_ram(pt, pa, size))
		return;

	uint64_t start_frame = pa & ~GL2_PT_PAGE_MASK;
	uint64_t end_byte = pa + (size - 1ULL);
	uint64_t end_frame = end_byte & ~GL2_PT_PAGE_MASK;
	uint64_t pfn_start = gl2_dma_pa_to_pfn(pt, start_frame);
	uint64_t pfn_end = gl2_dma_pa_to_pfn(pt, end_frame);

	for (uint64_t pfn = pfn_start; pfn <= pfn_end; pfn++)
		gl2_dma_release_frame_ref(pt, pfn);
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

/* --- Pre-existing Stage-1 / Stage-2 alias scan on REGISTER_MMIO --- */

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

static bool gl2_dma_s1_pte_is_writable_or_gl_w(const struct gl2_pt_state *pt, uint64_t pte)
{
	uint32_t slot = gl2_pt_sprr_slot(pte);
	uint32_t nib = (uint32_t)((pt->sprr_perm_el1 >> (slot * 4U)) & 0xFU);
	uint8_t k_rwx = gl2_dma_sprr_el_rwx(nib);
	uint8_t g_rwx = gl2_dma_sprr_gl_rwx(nib);

	return (k_rwx & GL2_SPRR_W) != 0 ||
	       (g_rwx & GL2_SPRR_W) != 0 ||
	       (pte & GL2_PTE_AP_EL0) != 0 ||
	       (pte & GL2_PTE_DBM) != 0;
}

static bool gl2_dma_s1_leaf_overlaps_forbidden(const struct gl2_pt_state *pt,
					       uint32_t table_type, uint32_t level,
					       uint64_t pte,
					       uint64_t pa_base, uint64_t size)
{
	if (!(pte & GL2_PTE_VALID))
		return false;

	uint64_t l_pa = 0, l_sz = 0;

	if (table_type == GL2_PT_FRAME_USER_4K_PT) {
		if (level == 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			l_pa = (pte & GL2_PTE_4K_OA_MASK) & ~GL2_PT_PAGE_MASK;
			l_sz = GL2_PT_PAGE_SIZE;
		} else if (level == 2U && !(pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			l_pa = pte & GL2_PTE_4K_L2_BLOCK_OA_MASK;
			l_sz = GL2_PT_4K_L2_BLOCK_SIZE;
		} else {
			return false;
		}
	} else if (table_type == GL2_PT_FRAME_USER_64K_PT) {
		if (level == 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			l_pa = pte & GL2_PTE_64K_OA_MASK;
			l_sz = GL2_PT_64K_SIZE;
		} else if (level == 2U && !(pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			l_pa = pte & GL2_PTE_64K_L2_BLOCK_OA_MASK;
			l_sz = GL2_PT_64K_L2_BLOCK_SIZE;
		} else {
			return false;
		}
	} else {
		if (level == 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			l_pa = pte & GL2_PTE_OA_MASK;
			l_sz = GL2_PT_PAGE_SIZE;
		} else if (level == 2U && !(pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			l_pa = pte & GL2_PTE_L2_BLOCK_OA_MASK;
			l_sz = GL2_PT_L2_BLOCK_SIZE;
		} else {
			return false;
		}
	}

	if (!gl2_dma_ranges_overlap(l_pa, l_sz, pa_base, size))
		return false;
	return gl2_dma_s1_pte_is_writable_or_gl_w(pt, pte);
}

static bool gl2_dma_s2_leaf_overlaps(uint32_t level, uint64_t pte,
				     uint64_t pa_base, uint64_t size)
{
	if (!(pte & GL2_PTE_VALID))
		return false;

	uint64_t l_pa = 0, l_sz = 0;

	if (level == 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
		l_pa = pte & GL2_PTE_OA_MASK;
		l_sz = GL2_PT_PAGE_SIZE;
	} else if (level == 2U && !(pte & GL2_PTE_TYPE_TABLE_PAGE)) {
		l_pa = pte & GL2_PTE_L2_BLOCK_OA_MASK;
		l_sz = GL2_PT_L2_BLOCK_SIZE;
	} else {
		return false;
	}
	return gl2_dma_ranges_overlap(l_pa, l_sz, pa_base, size);
}

/* Iterative walk of kernel_root_pa (zero recursion, bounded stack) */
static bool gl2_dma_kernel_tree_has_alias(struct gl2_pt_state *pt,
					  uint64_t pa_base, uint64_t size)
{
	struct walk_frame {
		uint64_t tbl_pa;
		uint32_t lvl;
		uint32_t idx;
	} stk[4];

	if (pt->kernel_root_pa == 0 || !gl2_dma_pa_in_ram(pt, pt->kernel_root_pa))
		return false;

	int sp = 0;

	stk[0].tbl_pa = pt->kernel_root_pa;
	stk[0].lvl = pt->boot.kernel_root_level;
	stk[0].idx = 0U;

	while (sp >= 0) {
		uint64_t tbl_pa = stk[sp].tbl_pa;
		uint32_t lvl = stk[sp].lvl;
		uint32_t max_e = (lvl == 0U) ? GL2_PT_L0_ENTRIES : GL2_PT_ENTRIES_PER_PAGE;
		uint64_t pfn = gl2_dma_pa_to_pfn(pt, tbl_pa & ~GL2_PT_PAGE_MASK);
		uint64_t fr = 0;

		if (!gl2_dma_try_lock_any_pt(pt, pfn, &fr)) {
			sp--;
			continue;
		}

		const uint64_t *tbl = (const uint64_t *)gl2_dma_pa_to_va(pt, tbl_pa);
		bool descended = false;
		bool found_alias = false;

		while (stk[sp].idx < max_e) {
			uint64_t pte = __atomic_load_n(&tbl[stk[sp].idx++], __ATOMIC_ACQUIRE);

			if (!(pte & GL2_PTE_VALID))
				continue;
			if (lvl < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
				uint64_t child_pa = pte & GL2_PTE_OA_MASK;

				if (gl2_dma_pa_in_ram(pt, child_pa) && sp < 3) {
					stk[sp + 1].tbl_pa = child_pa;
					stk[sp + 1].lvl = lvl + 1U;
					stk[sp + 1].idx = 0U;
					descended = true;
					break;
				}
			} else if (gl2_dma_s1_leaf_overlaps_forbidden(pt, GL2_PT_FRAME_PT,
								      lvl, pte,
								      pa_base, size)) {
				found_alias = true;
				break;
			}
		}

		gl2_dma_unlock_any_pt(pt, pfn);
		if (found_alias)
			return true;
		if (descended)
			sp++;
		else
			sp--;
	}
	return false;
}

static bool gl2_dma_user_or_s2_has_alias(struct gl2_pt_state *pt,
					 const struct gl2_pt_dma_state *dma,
					 uint64_t pa_base, uint64_t size)
{
	bool check_user = __atomic_load_n(&dma->user_mmio_seen, __ATOMIC_ACQUIRE) != 0ULL;
	bool check_s2 = __atomic_load_n(&dma->s2_mmio_seen, __ATOMIC_ACQUIRE) != 0ULL;

	if (!check_user && !check_s2)
		return false;

	const uint64_t *frames = gl2_dma_frames(pt);
	uint64_t nframes = pt->boot.frame_count;

	for (uint64_t pfn = 0; pfn < nframes; pfn++) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
		uint32_t type = gl2_fr_type(cur);

		if (!gl2_fr_is_pt_type(type) || gl2_fr_valid_cnt(cur) == 0U)
			continue;
		if (type == GL2_PT_FRAME_S2_PT && !check_s2)
			continue;
		if (type != GL2_PT_FRAME_S2_PT && !check_user)
			continue;
		if (type == GL2_PT_FRAME_PT && gl2_fr_root_kind(cur) == GL2_PT_ROOT_KERNEL)
			continue;

		uint64_t fr = 0;

		if (!gl2_dma_try_lock_any_pt(pt, pfn, &fr))
			continue;
		type = gl2_fr_type(fr);

		uint64_t page_pa = pt->boot.ram_base + (pfn << GL2_PT_PAGE_SHIFT);
		const uint64_t *tbl = (const uint64_t *)gl2_dma_pa_to_va(pt, page_pa);
		bool alias = false;

		if (type == GL2_PT_FRAME_S2_PT) {
			uint32_t lvl = gl2_fr_level(fr);

			if (lvl == 2U || lvl == 3U) {
				for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
					uint64_t pte = __atomic_load_n(&tbl[i], __ATOMIC_ACQUIRE);

					if (gl2_dma_s2_leaf_overlaps(lvl, pte, pa_base, size)) {
						alias = true;
						break;
					}
				}
			}
		} else if (type == GL2_PT_FRAME_PT) {
			uint32_t lvl = gl2_fr_level(fr);

			if (gl2_fr_root_kind(fr) == GL2_PT_ROOT_USER &&
			    (lvl == 2U || lvl == 3U)) {
				for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
					uint64_t pte = __atomic_load_n(&tbl[i], __ATOMIC_ACQUIRE);

					if (gl2_dma_s1_leaf_overlaps_forbidden(pt, type, lvl, pte,
									       pa_base, size)) {
						alias = true;
						break;
					}
				}
			}
		} else if (type == GL2_PT_FRAME_USER_4K_PT) {
			for (uint32_t sub = 0; sub < GL2_PT_4K_SUBS_PER_FRAME && !alias; sub++) {
				if (!gl2_fr_4k_sub_is_typed(fr, sub))
					continue;
				uint32_t lvl = gl2_fr_4k_sub_level(fr, sub);

				if (lvl != 2U && lvl != 3U)
					continue;
				const uint64_t *stbl = tbl + (sub * GL2_PT_4K_ENTRIES);

				for (uint32_t i = 0; i < GL2_PT_4K_ENTRIES; i++) {
					uint64_t pte = __atomic_load_n(&stbl[i], __ATOMIC_ACQUIRE);

					if (gl2_dma_s1_leaf_overlaps_forbidden(pt, type, lvl, pte,
									       pa_base, size)) {
						alias = true;
						break;
					}
				}
			}
		} else if (type == GL2_PT_FRAME_USER_64K_PT) {
			uint32_t lvl = gl2_fr_level(fr);

			if (lvl == 2U || lvl == 3U) {
				for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
					uint64_t pte = __atomic_load_n(&tbl[i], __ATOMIC_ACQUIRE);

					if (gl2_dma_s1_leaf_overlaps_forbidden(pt, type, lvl, pte,
									       pa_base, size)) {
						alias = true;
						break;
					}
				}
			}
		}

		gl2_dma_unlock_any_pt(pt, pfn);
		if (alias)
			return true;
	}
	return false;
}

/* --- MMIO range registration (0x0120, 0x0140) --- */

static int64_t gl2_dma_register_mmio_common(struct gl2_pt_state *pt, uint32_t cpu_id,
					    uint64_t pa_base, uint64_t size,
					    uint32_t kind, uint32_t flags)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_ready(pt) || !dma)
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

	uint64_t pages = size >> GL2_PT_PAGE_SHIFT;

	if (pages == 0ULL || pages > GL2_PT_DMA_MMIO_L3_SLOTS)
		return GL2_PT_ERR_OVERFLOW;

	int attr_idx = 0;

	if (pt->dma_mmio_l3_pa != 0ULL && pt->dma_mmio_va_base != 0ULL) {
		attr_idx = gl2_dma_dev_mair_idx(pt);
		if (attr_idx < 0)
			return GL2_PT_ERR_IO;
	}

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	uint32_t cnt = dma->mmio_count;

	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &dma->mmio[i];

		if (r->pa_base == pa_base && r->size == size &&
		    r->kind == kind && r->flags == flags) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_OK;
		}
		if (gl2_dma_ranges_overlap(pa_base, size, r->pa_base, r->size)) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_BUSY;
		}
	}

	if (cnt >= GL2_PT_MAX_DMA_MMIO) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_OVERFLOW;
	}

	uint32_t l3_slot = dma->mmio_l3_next;

	if (pt->dma_mmio_l3_pa != 0ULL && pt->dma_mmio_va_base != 0ULL) {
		if (pages > (uint64_t)(GL2_PT_DMA_MMIO_L3_SLOTS - l3_slot)) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_OVERFLOW;
		}
		uint64_t *l3 = (uint64_t *)gl2_dma_pa_to_va(pt, pt->dma_mmio_l3_pa);
		uint64_t attr_bits = ((uint64_t)(uint32_t)attr_idx << 2) |
				     GL2_PTE_PXN | GL2_PTE_NG | GL2_PTE_AF |
				     GL2_PTE_SH_IS | GL2_PTE_VALID |
				     GL2_PTE_TYPE_TABLE_PAGE;

		for (uint64_t p = 0; p < pages; p++) {
			uint64_t pg_pa = pa_base + (p << GL2_PT_PAGE_SHIFT);

			__atomic_store_n(&l3[l3_slot + p],
					 (pg_pa & GL2_PTE_OA_MASK) | attr_bits,
					 __ATOMIC_RELEASE);
		}
		dma->mmio_l3_next = l3_slot + (uint32_t)pages;
	}

	/* Publish window first so concurrent leaf installs immediately observe it */
	dma->mmio[cnt].pa_base = pa_base;
	dma->mmio[cnt].size = (uint32_t)size;
	dma->mmio[cnt].l3_slot = (uint16_t)l3_slot;
	dma->mmio[cnt].l3_pages = (uint16_t)pages;
	dma->mmio[cnt].kind = (uint16_t)kind;
	dma->mmio[cnt].flags = (uint16_t)flags;
	dma->mmio[cnt].stream_select = 0ULL;
	dma->mmio[cnt].pad = 0U;
	__atomic_store_n(&dma->mmio_count, cnt + 1U, __ATOMIC_RELEASE);
	__atomic_store_n(&pt->dma_mmio_count, cnt + 1U, __ATOMIC_RELEASE);

	/*
	 * If already active (post-ADOPT registration), verify no existing writable
	 * or GL2-writable Stage-1 mapping or ANY Stage-2 mapping aliases this window.
	 */
	if (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0) {
		bool conflict = gl2_dma_kernel_tree_has_alias(pt, pa_base, size) ||
				gl2_dma_user_or_s2_has_alias(pt, dma, pa_base, size);

		if (conflict) {
			__atomic_store_n(&dma->mmio_count, cnt, __ATOMIC_RELEASE);
			__atomic_store_n(&pt->dma_mmio_count, cnt, __ATOMIC_RELEASE);
			dma->mmio[cnt].pa_base = 0ULL;
			dma->mmio[cnt].size = 0U;
			dma->mmio[cnt].kind = GL2_PT_DMA_MMIO_KIND_NONE;
			dma->mmio[cnt].flags = 0U;
			if (pt->dma_mmio_l3_pa != 0ULL && pt->dma_mmio_va_base != 0ULL) {
				uint64_t *l3 = (uint64_t *)gl2_dma_pa_to_va(pt,
									    pt->dma_mmio_l3_pa);

				for (uint64_t p = 0; p < pages; p++)
					__atomic_store_n(&l3[l3_slot + p], 0ULL, __ATOMIC_RELEASE);
				dma->mmio_l3_next = l3_slot;
			}
			gl2_dma_lock_release(pt, dma, cpu_id);
			gl2_dma_tlbi_all(pt);
			return GL2_PT_ERR_BUSY;
		}
	}

	gl2_dma_lock_release(pt, dma, cpu_id);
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
gl2_dma_find_mmio(const struct gl2_pt_dma_state *dma, uint64_t pa, uint64_t size,
		  uint32_t kind, uint32_t *idx_out)
{
	uint32_t cnt = __atomic_load_n(&dma->mmio_count, __ATOMIC_ACQUIRE);

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &dma->mmio[i];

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
					      struct gl2_pt_dma_state *dma,
					      const struct gl2_pt_dma_mmio_range *r,
					      uint32_t mmio_idx, uint64_t off,
					      bool is_t8110_reg, bool is_dart2_fmt,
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
		uint64_t entry = dma->ttbr_pins[i];

		if (!(entry & GL2_TTBR_PIN_USED)) {
			if (free_slot < 0)
				free_slot = (int)i;
		} else if ((entry & GL2_TTBR_PIN_KEY_MASK) == key) {
			existing_slot = (int)i;
			break;
		}
	}

	bool existing_active = (existing_slot >= 0) &&
			       !(dma->ttbr_pins[existing_slot] & GL2_TTBR_PIN_ZOMBIE);

	if (!valid) {
		if (existing_active && dma->tlbi_pin_count >= GL2_PT_MAX_DMA_TLBI_PINS)
			return GL2_PT_ERR_AGAIN;

		gl2_dma_hw_write32(pt, r, off, val);
		if (existing_active) {
			uint64_t old_entry = dma->ttbr_pins[existing_slot];
			uint64_t old_pfn = old_entry >> GL2_TTBR_PIN_PFN_SHIFT;
			uint64_t old_l1 = old_entry & GL2_TTBR_PIN_L1;
			uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

			need_pins[(uint32_t)existing_slot >> 6] =
				(1ULL << ((uint32_t)existing_slot & 63U));
			/*
			 * Preserve old_pfn and old_l1 in the ZOMBIE slot so leaf
			 * clears on the cleared tree continue to quarantine until
			 * a verified IOTLB flush drains this slot.
			 */
			dma->ttbr_pins[existing_slot] = key | GL2_TTBR_PIN_ZOMBIE |
							old_l1 |
							(old_pfn << GL2_TTBR_PIN_PFN_SHIFT);
			if (dma->ttbr_pin_count > 0)
				dma->ttbr_pin_count--;
			gl2_dma_queue_tlbi_pin_locked(dma,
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

	/* For T8110, check active TCR(sid).FOUR_LEVEL consistency when TRANSLATE_EN is set */
	uint32_t t8110_tcr = 0U;

	if (is_t8110_reg) {
		uint64_t sid = (off - GL2_DART2_TTBR_BASE) >> 2;
		uint64_t tcr_off = GL2_DART2_TCR_BASE + (sid << 2);

		if (tcr_off + 4ULL <= r->size)
			t8110_tcr = gl2_dma_hw_read32(pt, r, tcr_off);
	}

	/* Idempotent reprogram of same active root (e.g. runtime PM or S2R resume) */
	if (existing_active) {
		uint64_t old_pfn = dma->ttbr_pins[existing_slot] >> GL2_TTBR_PIN_PFN_SHIFT;

		if (old_pfn == new_pfn) {
			uint64_t fr = __atomic_load_n(&gl2_dma_frames(pt)[new_pfn],
						      __ATOMIC_ACQUIRE);
			uint32_t lvl = gl2_fr_level(fr);

			if (gl2_fr_type(fr) != GL2_PT_FRAME_DART_PT ||
			    !gl2_fr_is_root(fr) ||
			    gl2_fr_is_dart2(fr) != is_dart2_fmt ||
			    (!is_t8110_reg && lvl != 2U) ||
			    (lvl != 1U && lvl != 2U))
				return GL2_PT_ERR_ACCES;
			if (is_t8110_reg && (t8110_tcr & GL2_DART2_TCR_TRANSLATE_EN)) {
				bool want_l1 = (t8110_tcr & GL2_DART2_TCR_FOUR_LEVEL) != 0;

				if (want_l1 != (lvl == 1U))
					return GL2_PT_ERR_ACCES;
			}
			gl2_dma_hw_write32(pt, r, off, val);
			return GL2_PT_OK;
		}
		if (dma->tlbi_pin_count >= GL2_PT_MAX_DMA_TLBI_PINS)
			return GL2_PT_ERR_AGAIN;
	} else if (existing_slot < 0 && free_slot < 0) {
		return GL2_PT_ERR_OVERFLOW;
	}

	uint32_t root_level = 0U;
	int rc = gl2_dma_pin_dart_root(pt, new_pfn, is_dart2_fmt, is_t8110_reg, &root_level);

	if (rc != GL2_PT_OK)
		return rc;

	if (is_t8110_reg && (t8110_tcr & GL2_DART2_TCR_TRANSLATE_EN)) {
		bool want_l1 = (t8110_tcr & GL2_DART2_TCR_FOUR_LEVEL) != 0;

		if (want_l1 != (root_level == 1U)) {
			gl2_dma_unpin_dart_root(pt, new_pfn);
			return GL2_PT_ERR_ACCES;
		}
	}

	uint64_t l1_flag = (root_level == 1U) ? GL2_TTBR_PIN_L1 : 0ULL;

	gl2_dma_hw_write32(pt, r, off, val);

	if (existing_active) {
		uint64_t old_pfn = dma->ttbr_pins[existing_slot] >> GL2_TTBR_PIN_PFN_SHIFT;
		uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

		need_pins[(uint32_t)existing_slot >> 6] =
			(1ULL << ((uint32_t)existing_slot & 63U));
		dma->ttbr_pins[existing_slot] = key | l1_flag |
						(new_pfn << GL2_TTBR_PIN_PFN_SHIFT);
		gl2_dma_queue_tlbi_pin_locked(dma,
					      ((uint32_t)old_pfn) | GL2_TLBI_PIN_AUX,
					      need_pins);
	} else if (existing_slot >= 0) {
		/* Reusing a ZOMBIE slot for the exact same (mmio_idx, reg_off) */
		dma->ttbr_pins[existing_slot] = key | l1_flag |
						(new_pfn << GL2_TTBR_PIN_PFN_SHIFT);
		dma->ttbr_pin_count++;
	} else {
		dma->ttbr_pins[free_slot] = key | l1_flag |
					    (new_pfn << GL2_TTBR_PIN_PFN_SHIFT);
		dma->ttbr_pin_count++;
	}
	return GL2_PT_OK;
}

static int64_t gl2_dma_dart_poll_clear(const struct gl2_pt_state *pt,
				       const struct gl2_pt_dma_mmio_range *r,
				       uint64_t off, uint32_t busy_mask)
{
	for (uint32_t i = 0; i < GL2_DART_TLBI_POLL_MAX; i++) {
		if ((gl2_dma_hw_read32(pt, r, off) & busy_mask) == 0U)
			return GL2_PT_OK;
		gl2_dma_cpu_relax();
	}
	return GL2_PT_ERR_TIMEDOUT;
}

int64_t gl2_pt_dma_dart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_pa, uint64_t val64,
				     uint64_t flags)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || flags != 0 ||
	    (mmio_pa & 3ULL) != 0 || val64 > 0xFFFFFFFFULL)
		return GL2_PT_ERR_INVAL;

	uint32_t mmio_idx = 0;
	const struct gl2_pt_dma_mmio_range *r =
		gl2_dma_find_mmio(dma, mmio_pa, 4ULL, GL2_PT_DMA_MMIO_KIND_DART, &mmio_idx);

	if (!r)
		return GL2_PT_ERR_ACCES;

	uint64_t off = mmio_pa - r->pa_base;
	uint32_t val = (uint32_t)val64;
	bool is_t8110_reg = (r->flags & GL2_PT_DART_MMIO_F_T8110) != 0;
	bool is_usb4_reg = (r->flags & GL2_PT_DART_MMIO_F_T8020_USB4) != 0;
	bool is_dart2_fmt = is_t8110_reg ||
			    ((r->flags & GL2_PT_DART_MMIO_F_DART2_FMT) != 0);

	if (is_t8110_reg) {
		if (off >= GL2_DART2_TCR_BASE && off < GL2_DART2_TCR_END) {
			if (val & (GL2_DART2_TCR_BYPASS_MASK | GL2_DART2_TCR_REMAP_EN))
				return GL2_PT_ERR_ACCES;

			uint32_t sid = (uint32_t)((off - GL2_DART2_TCR_BASE) >> 2);

			gl2_dma_lock_acquire(pt, dma, cpu_id);
			uint32_t cur_tcr = gl2_dma_hw_read32(pt, r, off);

			if ((cur_tcr & GL2_DART2_TCR_TRANSLATE_EN) &&
			    (val & GL2_DART2_TCR_TRANSLATE_EN) &&
			    ((cur_tcr ^ val) & GL2_DART2_TCR_FOUR_LEVEL)) {
				gl2_dma_lock_release(pt, dma, cpu_id);
				return GL2_PT_ERR_ACCES;
			}
			if (val & GL2_DART2_TCR_TRANSLATE_EN) {
				bool want_l1 = (val & GL2_DART2_TCR_FOUR_LEVEL) != 0;

				for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
					uint64_t entry = dma->ttbr_pins[s];

					if (!(entry & GL2_TTBR_PIN_USED))
						continue;
					uint32_t e_idx = (uint32_t)((entry & GL2_TTBR_PIN_IDX_MASK) >>
								    GL2_TTBR_PIN_IDX_SHIFT);
					if (e_idx != mmio_idx)
						continue;
					if (gl2_dma_ttbr_slot_sid(dma, entry) != sid)
						continue;
					bool pin_l1 = (entry & GL2_TTBR_PIN_L1) != 0;

					if (want_l1 != pin_l1) {
						gl2_dma_lock_release(pt, dma, cpu_id);
						return GL2_PT_ERR_ACCES;
					}
				}
			}
			gl2_dma_hw_write32(pt, r, off, val);
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_OK;
		}
		if (off >= GL2_DART2_TTBR_BASE && off < GL2_DART2_TTBR_END) {
			gl2_dma_lock_acquire(pt, dma, cpu_id);
			int64_t ret = gl2_dma_dart_write_ttbr_locked(pt, dma, r, mmio_idx, off,
								     true, is_dart2_fmt, val);
			gl2_dma_lock_release(pt, dma, cpu_id);
			return ret;
		}
		if (off == GL2_DART2_TLB_CMD) {
			gl2_dma_lock_acquire(pt, dma, cpu_id);
			if (!(val & GL2_DART2_TLB_CMD_RANGE)) {
				uint32_t op = (val >> GL2_DART2_TLB_CMD_OP_SHIFT) &
					      GL2_DART2_TLB_CMD_OP_MASK;
				if (op == GL2_DART2_TLB_CMD_OP_ALL ||
				    op == GL2_DART2_TLB_CMD_OP_SID) {
					int64_t prc = gl2_dma_dart_poll_clear(
						pt, r, off, GL2_DART2_TLB_CMD_BUSY);
					if (prc != GL2_PT_OK) {
						gl2_dma_lock_release(pt, dma, cpu_id);
						return prc;
					}
					gl2_dma_hw_write32(pt, r, off, val);
					prc = gl2_dma_dart_poll_clear(
						pt, r, off, GL2_DART2_TLB_CMD_BUSY);
					if (prc != GL2_PT_OK) {
						gl2_dma_lock_release(pt, dma, cpu_id);
						return prc;
					}
					/* Flush context cache on V2 DARTs advertising PARAMS2.CTC */
					if (r->size >= GL2_DART2_CTC_FLUSH + 4ULL) {
						uint32_t p2 = gl2_dma_hw_read32(
							pt, r, GL2_DART_PARAMS2);
						if (p2 & GL2_DART2_PARAMS2_CTC)
							gl2_dma_hw_write32(
								pt, r, GL2_DART2_CTC_FLUSH, 0U);
					}
					gl2_dma_drain_tlbi_locked(
						pt, dma, mmio_idx,
						op == GL2_DART2_TLB_CMD_OP_ALL,
						false, 0ULL,
						val & GL2_DART2_TLB_CMD_SID_MASK);
					gl2_dma_lock_release(pt, dma, cpu_id);
					return GL2_PT_OK;
				}
			}
			gl2_dma_hw_write32(pt, r, off, val);
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_OK;
		}
		gl2_dma_hw_write32(pt, r, off, val);
		return GL2_PT_OK;
	}

	uint64_t remap_end = is_usb4_reg ? GL2_DART1_USB4_REMAP_END : GL2_DART1_REMAP_END;
	uint64_t tcr_end = is_usb4_reg ? GL2_DART1_USB4_TCR_END : GL2_DART1_TCR_END;
	uint64_t ttbr_base = is_usb4_reg ? GL2_DART1_USB4_TTBR_BASE : GL2_DART1_TTBR_BASE;
	uint64_t ttbr_end = is_usb4_reg ? GL2_DART1_USB4_TTBR_END : GL2_DART1_TTBR_END;

	if (off >= GL2_DART1_REMAP_BASE && off < remap_end)
		return GL2_PT_ERR_ACCES;

	if (off >= GL2_DART1_TCR_BASE && off < tcr_end) {
		if (val & (GL2_DART1_TCR_BYPASS_MASK | GL2_DART1_TCR_REMAP_EN))
			return GL2_PT_ERR_ACCES;
		gl2_dma_hw_write32(pt, r, off, val);
		return GL2_PT_OK;
	}
	if (off >= ttbr_base && off < ttbr_end) {
		gl2_dma_lock_acquire(pt, dma, cpu_id);
		int64_t ret = gl2_dma_dart_write_ttbr_locked(pt, dma, r, mmio_idx, off,
							     false, is_dart2_fmt, val);
		gl2_dma_lock_release(pt, dma, cpu_id);
		return ret;
	}
	if (off == GL2_DART1_STREAM_SEL0 || (is_usb4_reg && off == GL2_DART1_STREAM_SEL1)) {
		gl2_dma_lock_acquire(pt, dma, cpu_id);
		gl2_dma_hw_write32(pt, r, off, val);
		if (off == GL2_DART1_STREAM_SEL0) {
			dma->mmio[mmio_idx].stream_select =
				(dma->mmio[mmio_idx].stream_select & 0xFFFFFFFF00000000ULL) |
				(uint64_t)val;
		} else {
			dma->mmio[mmio_idx].stream_select =
				(dma->mmio[mmio_idx].stream_select & 0x00000000FFFFFFFFULL) |
				(((uint64_t)val) << 32);
		}
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_OK;
	}
	if (off == GL2_DART1_STREAM_CMD) {
		gl2_dma_lock_acquire(pt, dma, cpu_id);
		if (val & GL2_DART1_STREAM_CMD_INV) {
			int64_t prc = gl2_dma_dart_poll_clear(pt, r, off,
							      GL2_DART1_STREAM_CMD_BUSY);
			if (prc != GL2_PT_OK) {
				gl2_dma_lock_release(pt, dma, cpu_id);
				return prc;
			}
			uint64_t sel = dma->mmio[mmio_idx].stream_select;

			gl2_dma_hw_write32(pt, r, off, val);
			prc = gl2_dma_dart_poll_clear(pt, r, off, GL2_DART1_STREAM_CMD_BUSY);
			if (prc != GL2_PT_OK) {
				gl2_dma_lock_release(pt, dma, cpu_id);
				return prc;
			}
			gl2_dma_drain_tlbi_locked(pt, dma, mmio_idx, false, true, sel, 0U);
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_OK;
		}
		gl2_dma_hw_write32(pt, r, off, val);
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_OK;
	}
	gl2_dma_hw_write32(pt, r, off, val);
	return GL2_PT_OK;
}

/* --- Mediated SART MMIO 32-bit write (0x0141) --- */

static int gl2_dma_sart_find_pin(const struct gl2_pt_dma_state *dma,
				 uint32_t mmio_idx, uint32_t entry_idx,
				 int *free_slot_out)
{
	int existing = -1;
	int free_slot = -1;

	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		const struct gl2_pt_dma_sart_pin *p = &dma->sart_pins[i];

		if (!p->active) {
			if (free_slot < 0)
				free_slot = (int)i;
		} else if (p->mmio_idx == mmio_idx && p->entry_idx == entry_idx) {
			existing = (int)i;
			break;
		}
	}
	if (free_slot_out)
		*free_slot_out = free_slot;
	return existing;
}

static int64_t gl2_dma_sart_commit_entry_locked(struct gl2_pt_state *pt,
						struct gl2_pt_dma_state *dma,
						const struct gl2_pt_dma_mmio_range *r,
						uint32_t mmio_idx, uint32_t entry_idx,
						uint64_t write_off, uint32_t write_val,
						bool want_enabled,
						uint64_t want_pa, uint64_t want_size)
{
	int free_slot = -1;
	int cur_slot = gl2_dma_sart_find_pin(dma, mmio_idx, entry_idx, &free_slot);

	if (!want_enabled) {
		gl2_dma_hw_write32(pt, r, write_off, write_val);
		if (cur_slot >= 0) {
			uint64_t old_pa = dma->sart_pins[cur_slot].pa_base;
			uint64_t old_sz = dma->sart_pins[cur_slot].size;

			dma->sart_pins[cur_slot].active = 0U;
			dma->sart_pins[cur_slot].pa_base = 0ULL;
			dma->sart_pins[cur_slot].size = 0ULL;
			if (dma->sart_pin_count > 0U)
				dma->sart_pin_count--;
			gl2_dma_unpin_ordinary_ram_range(pt, old_pa, old_sz);
		}
		return GL2_PT_OK;
	}

	if (cur_slot >= 0 &&
	    dma->sart_pins[cur_slot].pa_base == want_pa &&
	    dma->sart_pins[cur_slot].size == want_size) {
		gl2_dma_hw_write32(pt, r, write_off, write_val);
		return GL2_PT_OK;
	}

	int dst_slot = (cur_slot >= 0) ? cur_slot : free_slot;

	if (dst_slot < 0)
		return GL2_PT_ERR_OVERFLOW;

	/* Pin new range BEFORE hardware write; unpin old range AFTER hardware write */
	int rc = gl2_dma_pin_ordinary_ram_range(pt, want_pa, want_size);

	if (rc != GL2_PT_OK)
		return rc;

	gl2_dma_hw_write32(pt, r, write_off, write_val);

	if (cur_slot >= 0) {
		uint64_t old_pa = dma->sart_pins[cur_slot].pa_base;
		uint64_t old_sz = dma->sart_pins[cur_slot].size;

		dma->sart_pins[cur_slot].pa_base = want_pa;
		dma->sart_pins[cur_slot].size = want_size;
		gl2_dma_unpin_ordinary_ram_range(pt, old_pa, old_sz);
	} else {
		dma->sart_pins[dst_slot].pa_base = want_pa;
		dma->sart_pins[dst_slot].size = want_size;
		dma->sart_pins[dst_slot].mmio_idx = (uint16_t)mmio_idx;
		dma->sart_pins[dst_slot].entry_idx = (uint16_t)entry_idx;
		dma->sart_pins[dst_slot].active = 1U;
		dma->sart_pin_count++;
	}
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_sart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_pa, uint64_t val64,
				     uint64_t flags)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || flags != 0 ||
	    (mmio_pa & 3ULL) != 0 || val64 > 0xFFFFFFFFULL)
		return GL2_PT_ERR_INVAL;

	uint32_t mmio_idx = 0;
	const struct gl2_pt_dma_mmio_range *r =
		gl2_dma_find_mmio(dma, mmio_pa, 4ULL, GL2_PT_DMA_MMIO_KIND_SART, &mmio_idx);

	if (!r)
		return GL2_PT_ERR_ACCES;

	uint64_t off = mmio_pa - r->pa_base;
	uint32_t val = (uint32_t)val64;
	bool is_v2 = (r->flags & GL2_PT_SART_MMIO_F_V2) != 0;
	bool is_v3 = (r->flags & GL2_PT_SART_MMIO_F_V3) != 0;
	bool is_v4 = (r->flags & GL2_PT_SART_MMIO_F_V4) != 0;
	bool is_v34 = is_v3 || is_v4;
	uint64_t paddr_base = is_v4 ? GL2_SART_V4_PADDR_BASE : GL2_SART_V023_PADDR_BASE;
	uint64_t size_base = is_v4 ? GL2_SART_V4_SIZE_BASE : GL2_SART_V3_SIZE_BASE;
	uint32_t v02_flag_mask = is_v2 ? 0xFF000000U : 0x1F000000U;
	uint32_t v02_size_mask = is_v2 ? 0x00FFFFFFU : 0x0007FFFFU;

	/* Serialize all SART register reads, frame pinning, and writes under dma->lock */
	gl2_dma_lock_acquire(pt, dma, cpu_id);

	int64_t rc = GL2_PT_OK;
	bool is_cfg = (off < GL2_SART_CFG_END);
	bool is_paddr = (off >= paddr_base && off < paddr_base + GL2_SART_ARRAY_BYTES);
	bool is_size = (is_v34 && off >= size_base && off < size_base + GL2_SART_ARRAY_BYTES);

	if (is_cfg || is_paddr || is_size) {
		uint64_t idx_off = is_cfg ? off :
				   (is_paddr ? (off - paddr_base) : (off - size_base));
		uint32_t entry_idx = (uint32_t)(idx_off >> 2);

		if (paddr_base + idx_off + 4ULL > r->size ||
		    (is_v34 && size_base + idx_off + 4ULL > r->size)) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_FAULT;
		}

		uint32_t new_cfg = is_cfg ? val : gl2_dma_hw_read32(pt, r, idx_off);
		uint32_t new_paddr = is_paddr ? val :
				     gl2_dma_hw_read32(pt, r, paddr_base + idx_off);
		uint32_t new_sz_reg = 0U;

		if (is_v34) {
			new_sz_reg = is_size ? val :
				     gl2_dma_hw_read32(pt, r, size_base + idx_off);
			bool enabled = ((new_cfg & 0xFFU) != 0U) && (new_sz_reg != 0U);

			if (enabled) {
				if (new_paddr == 0U) {
					rc = GL2_PT_ERR_ACCES;
					goto out_unlock;
				}
				uint64_t s_pa = ((uint64_t)new_paddr) << GL2_SART_SHIFT;
				uint64_t s_sz = ((uint64_t)new_sz_reg) << GL2_SART_SHIFT;

				rc = gl2_dma_sart_commit_entry_locked(
					pt, dma, r, mmio_idx, entry_idx, off, val,
					true, s_pa, s_sz);
			} else {
				/* Validate staged non-zero PADDR / SIZE even before CONFIG enable */
				if (is_paddr && val != 0U) {
					uint64_t s_pa = ((uint64_t)val) << GL2_SART_SHIFT;
					uint64_t chk_sz = new_sz_reg ?
							  (((uint64_t)new_sz_reg) << GL2_SART_SHIFT) :
							  GL2_PT_4K_SIZE;
					rc = gl2_dma_check_ordinary_ram_range(pt, s_pa, chk_sz);
					if (rc != GL2_PT_OK)
						goto out_unlock;
				} else if (is_size && val != 0U) {
					if (new_paddr == 0U) {
						rc = GL2_PT_ERR_ACCES;
						goto out_unlock;
					}
					rc = gl2_dma_check_ordinary_ram_range(
						pt,
						((uint64_t)new_paddr) << GL2_SART_SHIFT,
						((uint64_t)val) << GL2_SART_SHIFT);
					if (rc != GL2_PT_OK)
						goto out_unlock;
				}
				rc = gl2_dma_sart_commit_entry_locked(
					pt, dma, r, mmio_idx, entry_idx, off, val,
					false, 0ULL, 0ULL);
			}
		} else {
			/* SARTv0 / SARTv2: flags + size packed in CONFIG */
			bool enabled = (new_cfg & v02_flag_mask) != 0U;
			uint32_t sz_field = new_cfg & v02_size_mask;

			if (enabled) {
				if (new_paddr == 0U || sz_field == 0U) {
					rc = GL2_PT_ERR_ACCES;
					goto out_unlock;
				}
				uint64_t s_pa = ((uint64_t)new_paddr) << GL2_SART_SHIFT;
				uint64_t s_sz = ((uint64_t)sz_field) << GL2_SART_SHIFT;

				rc = gl2_dma_sart_commit_entry_locked(
					pt, dma, r, mmio_idx, entry_idx, off, val,
					true, s_pa, s_sz);
			} else {
				if (is_paddr && val != 0U) {
					uint64_t s_pa = ((uint64_t)val) << GL2_SART_SHIFT;
					uint64_t chk_sz = sz_field ?
							  (((uint64_t)sz_field) << GL2_SART_SHIFT) :
							  GL2_PT_4K_SIZE;
					rc = gl2_dma_check_ordinary_ram_range(pt, s_pa, chk_sz);
					if (rc != GL2_PT_OK)
						goto out_unlock;
				}
				rc = gl2_dma_sart_commit_entry_locked(
					pt, dma, r, mmio_idx, entry_idx, off, val,
					false, 0ULL, 0ULL);
			}
		}
		goto out_unlock;
	}

	/* Allow benign auxiliary/control writes outside entry arrays inside registered SART */
	gl2_dma_hw_write32(pt, r, off, val);

out_unlock:
	gl2_dma_lock_release(pt, dma, cpu_id);
	return rc;
}

/* --- ANS2 NVMMU TCB & shadow PRP mediation (0x0143..0x0147, ABI v1.15) --- */

static int gl2_dma_pin_ordinary_pfn(struct gl2_pt_state *pt, uint64_t pfn)
{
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

static int gl2_dma_pin_nvmmu_aux(struct gl2_pt_state *pt, uint64_t pfn, bool want_prp)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_NVMMU_TCB ||
		    gl2_fr_is_frozen(cur) ||
		    gl2_fr_is_nvmmu_prp(cur) != want_prp)
			return GL2_PT_ERR_ACCES;

		uint32_t aux = gl2_fr_aux_cnt(cur);

		if (aux >= (uint32_t)GL2_FR_AUX_MAX)
			return GL2_PT_ERR_OVERFLOW;

		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(aux + 1U)) << GL2_FR_AUX_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL,
						__ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static void gl2_dma_unpin_nvmmu_aux(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		uint32_t aux = gl2_fr_aux_cnt(cur);

		if (aux == 0U)
			return;
		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(aux - 1U)) << GL2_FR_AUX_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL,
						__ATOMIC_RELAXED))
			return;
	}
}

static int gl2_dma_claim_nvmmu_prp_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_NVMMU_TCB ||
		    gl2_fr_is_frozen(cur) || !gl2_fr_is_nvmmu_prp(cur))
			return GL2_PT_ERR_ACCES;
		if (gl2_fr_valid_cnt(cur) != 0U)
			return GL2_PT_ERR_BUSY;

		uint64_t next = (cur & ~GL2_FR_VALID_MASK) | (1ULL << GL2_FR_VALID_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL,
						__ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static void gl2_dma_adjust_nvmmu_valid(struct gl2_pt_state *pt, uint64_t pfn, int32_t delta)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		uint32_t vc = gl2_fr_valid_cnt(cur);
		uint32_t nvc;

		if (delta > 0)
			nvc = vc + (uint32_t)delta;
		else if ((uint32_t)(-delta) <= vc)
			nvc = vc - (uint32_t)(-delta);
		else
			nvc = 0U;

		uint64_t next = (cur & ~GL2_FR_VALID_MASK) |
				(((uint64_t)nvc & GL2_FR_VALID_MAX) << GL2_FR_VALID_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL,
						__ATOMIC_RELAXED))
			return;
	}
}

static struct gl2_pt_dma_nvmmu_ctrl *gl2_dma_find_nvmmu_locked(
	struct gl2_pt_dma_state *dma, uint64_t pa_base,
	const struct gl2_pt_dma_mmio_range **r_out)
{
	for (uint32_t i = 0; i < dma->nvmmu_count && i < GL2_PT_MAX_DMA_NVMMU; i++) {
		struct gl2_pt_dma_nvmmu_ctrl *c = &dma->nvmmu[i];

		if (!c->active || c->mmio_idx >= dma->mmio_count)
			continue;
		const struct gl2_pt_dma_mmio_range *r = &dma->mmio[c->mmio_idx];

		if (r->kind == GL2_PT_DMA_MMIO_KIND_NVMMU && r->pa_base == pa_base) {
			if (r_out)
				*r_out = r;
			return c;
		}
	}
	return NULL;
}

static void gl2_dma_unpin_nvmmu_prps(struct gl2_pt_state *pt, uint64_t prp1,
				     uint64_t prp2, uint64_t shadow_prp_pa,
				     uint32_t written_prps, uint32_t total_prps)
{
	if (written_prps == 0U)
		return;

	uint64_t prev_pfn = gl2_dma_pa_to_pfn(pt, prp1 & ~GL2_PT_PAGE_MASK);

	gl2_dma_release_frame_ref(pt, prev_pfn);
	if (written_prps == 1U)
		return;

	if (written_prps == 2U && shadow_prp_pa == 0ULL) {
		uint64_t p2_pfn = gl2_dma_pa_to_pfn(pt, prp2 & ~GL2_PT_PAGE_MASK);

		if (p2_pfn != prev_pfn)
			gl2_dma_release_frame_ref(pt, p2_pfn);
		return;
	}

	if (shadow_prp_pa == 0ULL)
		return;

	uint64_t *dst = (uint64_t *)gl2_dma_pa_to_va(pt, shadow_prp_pa);
	uint32_t written_list = written_prps - 1U;
	uint32_t total_list = (total_prps > 1U) ? (total_prps - 1U) : written_list;
	uint32_t sub = 0U;
	uint32_t idx = 0U;

	for (uint32_t k = 0; k < written_list; k++) {
		if (idx == GL2_NVMMU_PRP_PER_4K - 1U && (total_list - k) > 1U) {
			sub++;
			idx = 0U;
			if (sub >= GL2_NVMMU_PRP_MAX_SUBPAGES)
				break;
		}
		uint64_t pa = dst[sub * GL2_NVMMU_PRP_PER_4K + idx++];

		if (gl2_dma_pa_in_ram(pt, pa)) {
			uint64_t pfn = gl2_dma_pa_to_pfn(pt, pa & ~GL2_PT_PAGE_MASK);

			if (pfn != prev_pfn) {
				gl2_dma_release_frame_ref(pt, pfn);
				prev_pfn = pfn;
			}
		}
	}
}

static void gl2_dma_zero_shadow_prp(struct gl2_pt_state *pt, uint64_t shadow_prp_pa,
				    uint32_t written_prps, uint32_t total_prps)
{
	if (shadow_prp_pa == 0ULL)
		return;

	uint64_t *dst = (uint64_t *)gl2_dma_pa_to_va(pt, shadow_prp_pa);
	uint32_t written_list = (written_prps > 1U) ? (written_prps - 1U) : 0U;
	uint32_t total_list = (total_prps > 1U) ? (total_prps - 1U) : written_list;
	uint32_t sub = 0U;
	uint32_t idx = 0U;

	for (uint32_t k = 0; k < written_list; k++) {
		if (idx == GL2_NVMMU_PRP_PER_4K - 1U && (total_list - k) > 1U) {
			__atomic_store_n(&dst[sub * GL2_NVMMU_PRP_PER_4K + idx],
					 0ULL, __ATOMIC_RELAXED);
			sub++;
			idx = 0U;
			if (sub >= GL2_NVMMU_PRP_MAX_SUBPAGES)
				break;
		}
		__atomic_store_n(&dst[sub * GL2_NVMMU_PRP_PER_4K + idx++],
				 0ULL, __ATOMIC_RELAXED);
	}
	__atomic_thread_fence(__ATOMIC_RELEASE);
	gl2_dma_clean_poc(dst, ((size_t)sub + 1U) * GL2_PT_4K_SIZE);
}

static void gl2_dma_nvmmu_release_slot_locked(struct gl2_pt_state *pt,
					      struct gl2_pt_dma_nvmmu_ctrl *c,
					      uint32_t tag)
{
	uint64_t sv = c->slots[tag];

	if (!(sv & GL2_NVMMU_SLOT_ACTIVE))
		return;

	uint32_t qid = (sv & GL2_NVMMU_SLOT_IOSQ) ? GL2_PT_NVMMU_Q_IOSQ : GL2_PT_NVMMU_Q_ASQ;
	uint32_t nprps = (uint32_t)((sv >> GL2_NVMMU_SLOT_NPRPS_SHIFT) &
				    GL2_NVMMU_SLOT_NPRPS_MASK);
	uint64_t shadow_pfn = sv >> GL2_NVMMU_SLOT_PRP_PFN_SHIFT;
	uint64_t shadow_pa = (nprps >= 3U) ?
			     (pt->boot.ram_base + (shadow_pfn << GL2_PT_PAGE_SHIFT)) : 0ULL;
	uint64_t tcb_pa = c->tcb_pa[qid];

	if (tcb_pa != 0ULL) {
		uint64_t *tcb_words = (uint64_t *)((uint8_t *)gl2_dma_pa_to_va(pt, tcb_pa) +
						   ((uint64_t)tag * GL2_NVMMU_TCB_SIZE));
		uint64_t prp1 = tcb_words[3];
		uint64_t prp2 = tcb_words[4];

		gl2_dma_unpin_nvmmu_prps(pt, prp1, prp2, shadow_pa, nprps, nprps);
		for (uint32_t w = 0; w < 16U; w++)
			__atomic_store_n(&tcb_words[w], 0ULL, __ATOMIC_RELAXED);
		__atomic_thread_fence(__ATOMIC_RELEASE);
		gl2_dma_clean_poc(tcb_words, GL2_NVMMU_TCB_SIZE);
		gl2_dma_adjust_nvmmu_valid(pt, gl2_dma_pa_to_pfn(pt, tcb_pa), -1);
	}
	if (shadow_pa != 0ULL) {
		gl2_dma_zero_shadow_prp(pt, shadow_pa, nprps, nprps);
		gl2_dma_adjust_nvmmu_valid(pt, shadow_pfn, -1);
	}
	c->slots[tag] = 0ULL;
}

int64_t gl2_pt_dma_retype_to_nvmmu_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t page_pa, uint64_t role,
				       uint64_t flags)
{
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);

	if (!gl2_dma_full_active(pt) || !cpu)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (flags != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (role != GL2_PT_NVMMU_ROLE_TCB && role != GL2_PT_NVMMU_ROLE_PRP)
		return GL2_PT_ERR_INVAL;
	if ((page_pa & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return GL2_PT_ERR_FAULT;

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
		return (cur_type == GL2_PT_FRAME_NVMMU_TCB || gl2_fr_is_pt_type(cur_type)) ?
		       GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
	}
	if (gl2_fr_ref_cnt(cur) != 0ULL) {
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
	gl2_dma_clean_poc(words, GL2_PT_PAGE_SIZE);

	uint64_t next = gl2_fr_make(GL2_PT_FRAME_NVMMU_TCB, 0U,
				    (role == GL2_PT_NVMMU_ROLE_PRP) ? 1U : 0U,
				    false, 0ULL, 0U, 0U);

	__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_retype_from_nvmmu_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t page_pa)
{
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);

	if (!gl2_dma_full_active(pt) || !cpu)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if ((page_pa & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, page_pa);
	uint64_t *frames = gl2_dma_frames(pt);
	uint64_t cur = gl2_dma_lock_type_frame(pt, pfn);

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_TYPE_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_type(cur) != GL2_PT_FRAME_NVMMU_TCB) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}
	if (gl2_fr_is_frozen(cur)) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_ACCES;
	}
	if (gl2_fr_ref_cnt(cur) != 0ULL || gl2_fr_valid_cnt(cur) != 0U ||
	    gl2_fr_aux_cnt(cur) != 0U) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_BUSY;
	}

	gl2_dma_tlbi_all(pt);
	__atomic_store_n(&frames[pfn],
			 gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0U, 0U, false, 0ULL, 0U, 0U),
			 __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_nvmmu_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t pa_base, uint64_t size,
				       uint64_t flags, uint64_t ctrl_status_pa)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_ready(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return GL2_PT_ERR_INVAL;
	if (size != GL2_PT_PAGE_SIZE || (flags & ~GL2_PT_NVMMU_MMIO_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (ctrl_status_pa != 0ULL) {
		if ((ctrl_status_pa & GL2_PT_PAGE_MASK) != 0ULL ||
		    gl2_dma_ranges_overlap(ctrl_status_pa, GL2_PT_PAGE_SIZE,
					   pt->boot.ram_base, pt->boot.ram_size) ||
		    gl2_dma_ranges_overlap(ctrl_status_pa, GL2_PT_PAGE_SIZE,
					   pt->boot.carveout_pa, pt->boot.carveout_size) ||
		    gl2_dma_ranges_overlap(ctrl_status_pa, GL2_PT_PAGE_SIZE,
					   pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
		    gl2_dma_ranges_overlap(ctrl_status_pa, GL2_PT_PAGE_SIZE,
					   pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
			return GL2_PT_ERR_INVAL;
	}

	int64_t rc = gl2_dma_register_mmio_common(pt, cpu_id, pa_base, size,
						  GL2_PT_DMA_MMIO_KIND_NVMMU,
						  (uint32_t)flags);
	if (rc != GL2_PT_OK)
		return rc;

	int attr_idx = 0;

	if (ctrl_status_pa != 0ULL && pt->dma_mmio_l3_pa != 0ULL &&
	    pt->dma_mmio_va_base != 0ULL) {
		attr_idx = gl2_dma_dev_mair_idx(pt);
		if (attr_idx < 0)
			return GL2_PT_ERR_IO;
	}

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	/* Idempotent re-registration check */
	struct gl2_pt_dma_nvmmu_ctrl *existing = gl2_dma_find_nvmmu_locked(dma, pa_base, NULL);

	if (existing) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_OK;
	}

	uint32_t mmio_idx = 0U;

	if (!gl2_dma_find_mmio(dma, pa_base, GL2_PT_PAGE_SIZE,
			       GL2_PT_DMA_MMIO_KIND_NVMMU, &mmio_idx)) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_IO;
	}
	if (dma->nvmmu_count >= GL2_PT_MAX_DMA_NVMMU) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_OVERFLOW;
	}

	uint16_t status_l3 = 0U;
	uint8_t has_status = 0U;

	if (ctrl_status_pa != 0ULL) {
		if (pt->dma_mmio_l3_pa != 0ULL && pt->dma_mmio_va_base != 0ULL) {
			if (dma->mmio_l3_next >= GL2_PT_DMA_MMIO_L3_SLOTS) {
				gl2_dma_lock_release(pt, dma, cpu_id);
				return GL2_PT_ERR_OVERFLOW;
			}
			uint32_t slot = dma->mmio_l3_next;
			uint64_t *l3 = (uint64_t *)gl2_dma_pa_to_va(pt, pt->dma_mmio_l3_pa);
			/* SPRR slot 11 (AP[2]=1, AP[1]=0, UXN=1, PXN=1 -> G:R) */
			uint64_t pte = (ctrl_status_pa & GL2_PTE_OA_MASK) |
				       ((uint64_t)(uint32_t)attr_idx << 2) |
				       GL2_PTE_AP_RO | GL2_PTE_UXN | GL2_PTE_PXN |
				       GL2_PTE_NG | GL2_PTE_AF | GL2_PTE_SH_IS |
				       GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;

			__atomic_store_n(&l3[slot], pte, __ATOMIC_RELEASE);
			dma->mmio_l3_next = slot + 1U;
			status_l3 = (uint16_t)slot;
		}
		has_status = 1U;
	}

	struct gl2_pt_dma_nvmmu_ctrl *c = &dma->nvmmu[dma->nvmmu_count];

	c->tcb_pa[0] = 0ULL;
	c->tcb_pa[1] = 0ULL;
	c->status_pa = ctrl_status_pa;
	c->mmio_idx = (uint16_t)mmio_idx;
	c->status_l3_slot = status_l3;
	c->active = 1U;
	c->num_tcbs = GL2_PT_NVMMU_MAX_TAGS;
	c->has_status = has_status;
	c->pad = 0U;
	for (uint32_t t = 0; t < GL2_PT_NVMMU_MAX_TAGS; t++)
		c->slots[t] = 0ULL;
	dma->nvmmu_count++;

	gl2_dma_lock_release(pt, dma, cpu_id);
	if (has_status)
		gl2_dma_tlbi_all(pt);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_nvmmu_config_queue(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t cfg_packed,
				      uint64_t tcb_pa, uint64_t flags2)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || flags2 != 0ULL)
		return GL2_PT_ERR_INVAL;

	uint32_t qid = (uint32_t)(cfg_packed & 0xFFULL);
	uint32_t num_tcbs = (uint32_t)((cfg_packed >> 8) & 0xFFULL);
	uint64_t flags = cfg_packed >> 16;

	if ((qid != GL2_PT_NVMMU_Q_ASQ && qid != GL2_PT_NVMMU_Q_IOSQ) ||
	    num_tcbs > GL2_PT_NVMMU_MAX_TAGS ||
	    (flags & ~GL2_PT_NVMMU_CFG_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (tcb_pa != 0ULL && ((tcb_pa & GL2_PT_PAGE_MASK) != 0ULL ||
			       !gl2_dma_pa_in_ram(pt, tcb_pa)))
		return GL2_PT_ERR_INVAL;

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	const struct gl2_pt_dma_mmio_range *r = NULL;
	struct gl2_pt_dma_nvmmu_ctrl *c = gl2_dma_find_nvmmu_locked(dma, pa_base, &r);

	if (!c || !r) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_ACCES;
	}
	if ((flags & (GL2_PT_NVMMU_CFG_F_ENABLE_LSQ | GL2_PT_NVMMU_CFG_F_LSQ_ONLY)) &&
	    !(r->flags & GL2_PT_NVMMU_MMIO_F_SECURE_LSQ)) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_ACCES;
	}
	if (flags & GL2_PT_NVMMU_CFG_F_LSQ_ONLY) {
		if (num_tcbs != 0U || tcb_pa != 0ULL) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_INVAL;
		}
		gl2_dma_hw_write32(pt, r, GL2_NVMMU_SECURE_LSQ_CTRL,
				   GL2_NVMMU_SECURE_LSQ_EN);
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_OK;
	}

	/* Refuse changing or detaching a queue while any TCB on that queue is active */
	for (uint32_t t = 0; t < GL2_PT_NVMMU_MAX_TAGS; t++) {
		uint64_t sv = c->slots[t];

		if (!(sv & GL2_NVMMU_SLOT_ACTIVE))
			continue;
		uint32_t sq = (sv & GL2_NVMMU_SLOT_IOSQ) ?
			      GL2_PT_NVMMU_Q_IOSQ : GL2_PT_NVMMU_Q_ASQ;
		if (sq == qid) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_BUSY;
		}
	}

	uint64_t old_pa = c->tcb_pa[qid];
	int rc = GL2_PT_OK;

	if (tcb_pa != 0ULL && tcb_pa != old_pa) {
		rc = gl2_dma_pin_nvmmu_aux(pt, gl2_dma_pa_to_pfn(pt, tcb_pa), false);
		if (rc != GL2_PT_OK) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return rc;
		}
	}

	bool split32 = (r->flags & GL2_PT_NVMMU_MMIO_F_WRITEQ_32) != 0U;

	if (flags & GL2_PT_NVMMU_CFG_F_ENABLE_LSQ)
		gl2_dma_hw_write32(pt, r, GL2_NVMMU_SECURE_LSQ_CTRL,
				   GL2_NVMMU_SECURE_LSQ_EN);
	if (num_tcbs != 0U) {
		gl2_dma_hw_write32(pt, r, GL2_NVMMU_NUM_TCBS, num_tcbs - 1U);
		c->num_tcbs = (uint8_t)num_tcbs;
	}

	uint64_t base_off = (qid == GL2_PT_NVMMU_Q_ASQ) ?
			    GL2_NVMMU_ASQ_TCB_BASE : GL2_NVMMU_IOSQ_TCB_BASE;

	gl2_dma_hw_write64(pt, r, base_off, tcb_pa, split32);
	c->tcb_pa[qid] = tcb_pa;

	if (old_pa != 0ULL && old_pa != tcb_pa)
		gl2_dma_unpin_nvmmu_aux(pt, gl2_dma_pa_to_pfn(pt, old_pa));

	gl2_dma_lock_release(pt, dma, cpu_id);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_nvmmu_set_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				 uint64_t pa_base, uint64_t slot_packed,
				 uint64_t req_pa, uint64_t shadow_prp_pa)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return GL2_PT_ERR_INVAL;

	uint32_t qid = (uint32_t)(slot_packed & 0xFFULL);
	uint32_t tag = (uint32_t)((slot_packed >> 8) & 0xFFULL);
	uint32_t nprps = (uint32_t)((slot_packed >> 16) & 0xFFFFULL);
	uint32_t flags = (uint32_t)(slot_packed >> 32);

	if ((qid != GL2_PT_NVMMU_Q_ASQ && qid != GL2_PT_NVMMU_Q_IOSQ) ||
	    tag >= GL2_PT_NVMMU_MAX_TAGS || nprps > GL2_PT_NVMMU_MAX_PRPS ||
	    flags != 0U)
		return GL2_PT_ERR_INVAL;
	if ((req_pa & 7ULL) != 0ULL ||
	    !gl2_dma_range_in_ram(pt, req_pa, sizeof(struct gl2_pt_nvmmu_tcb_req)))
		return GL2_PT_ERR_FAULT;

	/* Reject reading req_pa from MONITOR frames */
	uint64_t req_pfn0 = gl2_dma_pa_to_pfn(pt, req_pa & ~GL2_PT_PAGE_MASK);
	uint64_t req_pfn1 = gl2_dma_pa_to_pfn(pt,
				(req_pa + sizeof(struct gl2_pt_nvmmu_tcb_req) - 1ULL) &
				~GL2_PT_PAGE_MASK);
	const uint64_t *frames = gl2_dma_frames(pt);

	if (gl2_fr_type(__atomic_load_n(&frames[req_pfn0], __ATOMIC_ACQUIRE)) ==
	    GL2_PT_FRAME_MONITOR ||
	    (req_pfn1 != req_pfn0 &&
	     gl2_fr_type(__atomic_load_n(&frames[req_pfn1], __ATOMIC_ACQUIRE)) ==
	     GL2_PT_FRAME_MONITOR))
		return GL2_PT_ERR_PERM;

	/* Snapshot caller TCB template once into GL2 stack (zero TOCTOU) */
	union {
		struct gl2_pt_nvmmu_tcb_req s;
		uint64_t w[16];
	} req_u;
	const uint64_t *req_src = (const uint64_t *)gl2_dma_pa_to_va(pt, req_pa);

	for (uint32_t w = 0; w < 16U; w++)
		req_u.w[w] = __atomic_load_n(&req_src[w], __ATOMIC_RELAXED);

	struct gl2_pt_nvmmu_tcb_req *req_p = &req_u.s;

	if (req_p->opcode != 0U || req_p->command_id != (uint8_t)tag ||
	    (req_p->dma_flags & ~GL2_NVMMU_TCB_FLAGS_ALLOWED) != 0U)
		return GL2_PT_ERR_INVAL;

	if (nprps == 0U) {
		if (req_p->prp1 != 0ULL || req_p->prp2 != 0ULL ||
		    (req_p->dma_flags & GL2_NVMMU_TCB_DMA_MASK) != 0U ||
		    shadow_prp_pa != 0ULL)
			return GL2_PT_ERR_INVAL;
	} else if (nprps == 1U) {
		if (req_p->prp1 == 0ULL || req_p->prp2 != 0ULL || shadow_prp_pa != 0ULL)
			return GL2_PT_ERR_INVAL;
	} else if (nprps == 2U) {
		if (req_p->prp1 == 0ULL || req_p->prp2 == 0ULL ||
		    (req_p->prp2 & GL2_PT_4K_MASK) != 0ULL || shadow_prp_pa != 0ULL)
			return GL2_PT_ERR_INVAL;
	} else {
		if (req_p->prp1 == 0ULL || req_p->prp2 == 0ULL ||
		    shadow_prp_pa == 0ULL || (shadow_prp_pa & GL2_PT_PAGE_MASK) != 0ULL ||
		    !gl2_dma_pa_in_ram(pt, shadow_prp_pa))
			return GL2_PT_ERR_INVAL;
	}

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	struct gl2_pt_dma_nvmmu_ctrl *c = gl2_dma_find_nvmmu_locked(dma, pa_base, NULL);

	if (!c || c->tcb_pa[qid] == 0ULL) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_ACCES;
	}
	if (tag >= c->num_tcbs) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_INVAL;
	}
	if (c->slots[tag] & GL2_NVMMU_SLOT_ACTIVE) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_BUSY;
	}

	uint64_t shadow_pfn = 0ULL;
	int rc = GL2_PT_OK;

	if (nprps >= 3U) {
		shadow_pfn = gl2_dma_pa_to_pfn(pt, shadow_prp_pa);
		rc = gl2_dma_claim_nvmmu_prp_frame(pt, shadow_pfn);
		if (rc != GL2_PT_OK) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return rc;
		}
	}

	if (nprps >= 1U) {
		if (!gl2_dma_pa_in_ram(pt, req_p->prp1)) {
			rc = GL2_PT_ERR_ACCES;
			goto err_release_shadow;
		}
		uint64_t prev_pfn = gl2_dma_pa_to_pfn(pt, req_p->prp1 & ~GL2_PT_PAGE_MASK);

		rc = gl2_dma_pin_ordinary_pfn(pt, prev_pfn);
		if (rc != GL2_PT_OK)
			goto err_release_shadow;

		if (nprps == 2U) {
			if (!gl2_dma_pa_in_ram(pt, req_p->prp2)) {
				gl2_dma_release_frame_ref(pt, prev_pfn);
				rc = GL2_PT_ERR_ACCES;
				goto err_release_shadow;
			}
			uint64_t p2_pfn = gl2_dma_pa_to_pfn(pt, req_p->prp2 & ~GL2_PT_PAGE_MASK);

			if (p2_pfn != prev_pfn) {
				rc = gl2_dma_pin_ordinary_pfn(pt, p2_pfn);
				if (rc != GL2_PT_OK) {
					gl2_dma_release_frame_ref(pt, prev_pfn);
					goto err_release_shadow;
				}
			}
		} else if (nprps >= 3U) {
			uint32_t list_rem = nprps - 1U;
			uint64_t src_pa = req_p->prp2;

			if (list_rem <= 32U) {
				if ((src_pa & 7ULL) != 0ULL ||
				    (src_pa & GL2_PT_4K_MASK) +
				    ((uint64_t)list_rem * 8ULL) > GL2_PT_4K_SIZE ||
				    !gl2_dma_range_in_ram(pt, src_pa,
							  (uint64_t)list_rem * 8ULL)) {
					gl2_dma_release_frame_ref(pt, prev_pfn);
					rc = GL2_PT_ERR_FAULT;
					goto err_release_shadow;
				}
			} else {
				if ((src_pa & GL2_PT_4K_MASK) != 0ULL ||
				    !gl2_dma_range_in_ram(pt, src_pa, GL2_PT_4K_SIZE)) {
					gl2_dma_release_frame_ref(pt, prev_pfn);
					rc = GL2_PT_ERR_FAULT;
					goto err_release_shadow;
				}
			}

			uint64_t src_pfn = gl2_dma_pa_to_pfn(pt, src_pa & ~GL2_PT_PAGE_MASK);

			if (gl2_fr_type(__atomic_load_n(&frames[src_pfn], __ATOMIC_ACQUIRE)) ==
			    GL2_PT_FRAME_MONITOR) {
				gl2_dma_release_frame_ref(pt, prev_pfn);
				rc = GL2_PT_ERR_PERM;
				goto err_release_shadow;
			}

			const uint64_t *src_words =
				(const uint64_t *)gl2_dma_pa_to_va(pt, src_pa);
			uint64_t *dst_words =
				(uint64_t *)gl2_dma_pa_to_va(pt, shadow_prp_pa);
			uint32_t src_idx = 0U;
			uint32_t src_hops = 0U;
			uint32_t dst_sub = 0U;
			uint32_t dst_idx = 0U;

			/* Caller PRP pool may be non-coherent (NC); drop stale cache lines */
			gl2_dma_clean_inval_poc(src_words,
						(list_rem <= 32U) ?
						((size_t)list_rem * 8U) : GL2_PT_4K_SIZE);

			for (uint32_t k = 0; k < list_rem; k++) {
				if (src_idx == GL2_NVMMU_PRP_PER_4K - 1U &&
				    (list_rem - k) > 1U) {
					uint64_t next_src = __atomic_load_n(&src_words[src_idx],
									    __ATOMIC_RELAXED);

					if (src_hops >= GL2_NVMMU_PRP_MAX_SUBPAGES ||
					    (next_src & GL2_PT_4K_MASK) != 0ULL ||
					    !gl2_dma_range_in_ram(pt, next_src, GL2_PT_4K_SIZE)) {
						gl2_dma_unpin_nvmmu_prps(pt, req_p->prp1, 0ULL,
									 shadow_prp_pa,
									 k + 1U, nprps);
						gl2_dma_zero_shadow_prp(pt, shadow_prp_pa,
									k + 1U, nprps);
						rc = GL2_PT_ERR_FAULT;
						goto err_release_shadow;
					}
					uint64_t next_pfn = gl2_dma_pa_to_pfn(
						pt, next_src & ~GL2_PT_PAGE_MASK);

					if (gl2_fr_type(__atomic_load_n(&frames[next_pfn],
									__ATOMIC_ACQUIRE)) ==
					    GL2_PT_FRAME_MONITOR) {
						gl2_dma_unpin_nvmmu_prps(pt, req_p->prp1, 0ULL,
									 shadow_prp_pa,
									 k + 1U, nprps);
						gl2_dma_zero_shadow_prp(pt, shadow_prp_pa,
									k + 1U, nprps);
						rc = GL2_PT_ERR_PERM;
						goto err_release_shadow;
					}
					src_words = (const uint64_t *)gl2_dma_pa_to_va(pt,
										       next_src);
					gl2_dma_clean_inval_poc(src_words, GL2_PT_4K_SIZE);
					src_idx = 0U;
					src_hops++;
				}

				uint64_t data_pa = __atomic_load_n(&src_words[src_idx++],
								   __ATOMIC_RELAXED);

				if ((data_pa & GL2_PT_4K_MASK) != 0ULL ||
				    !gl2_dma_pa_in_ram(pt, data_pa)) {
					gl2_dma_unpin_nvmmu_prps(pt, req_p->prp1, 0ULL,
								 shadow_prp_pa,
								 k + 1U, nprps);
					gl2_dma_zero_shadow_prp(pt, shadow_prp_pa,
								k + 1U, nprps);
					rc = GL2_PT_ERR_ACCES;
					goto err_release_shadow;
				}
				uint64_t data_pfn = gl2_dma_pa_to_pfn(pt,
								      data_pa & ~GL2_PT_PAGE_MASK);

				if (data_pfn != prev_pfn) {
					rc = gl2_dma_pin_ordinary_pfn(pt, data_pfn);
					if (rc != GL2_PT_OK) {
						gl2_dma_unpin_nvmmu_prps(pt, req_p->prp1, 0ULL,
									 shadow_prp_pa,
									 k + 1U, nprps);
						gl2_dma_zero_shadow_prp(pt, shadow_prp_pa,
									k + 1U, nprps);
						goto err_release_shadow;
					}
					prev_pfn = data_pfn;
				}

				if (dst_idx == GL2_NVMMU_PRP_PER_4K - 1U &&
				    (list_rem - k) > 1U) {
					dst_sub++;
					__atomic_store_n(
						&dst_words[(dst_sub - 1U) * GL2_NVMMU_PRP_PER_4K +
							   dst_idx],
						shadow_prp_pa +
						((uint64_t)dst_sub << GL2_PT_4K_SHIFT),
						__ATOMIC_RELAXED);
					dst_idx = 0U;
				}
				__atomic_store_n(&dst_words[dst_sub * GL2_NVMMU_PRP_PER_4K +
							    dst_idx++],
						 data_pa, __ATOMIC_RELAXED);
			}
			__atomic_thread_fence(__ATOMIC_RELEASE);
			gl2_dma_clean_poc(dst_words,
					  ((size_t)dst_sub * GL2_PT_4K_SIZE) +
					  ((size_t)dst_idx * 8U));
			req_p->prp2 = shadow_prp_pa;
		}
	}

	uint64_t tcb_pa = c->tcb_pa[qid];
	uint64_t *tcb_dst = (uint64_t *)((uint8_t *)gl2_dma_pa_to_va(pt, tcb_pa) +
					 ((uint64_t)tag * GL2_NVMMU_TCB_SIZE));

	for (uint32_t w = 0; w < 16U; w++)
		__atomic_store_n(&tcb_dst[w], req_u.w[w], __ATOMIC_RELAXED);
	gl2_dma_clean_poc(tcb_dst, GL2_NVMMU_TCB_SIZE);

	gl2_dma_adjust_nvmmu_valid(pt, gl2_dma_pa_to_pfn(pt, tcb_pa), 1);
	c->slots[tag] = GL2_NVMMU_SLOT_ACTIVE |
			((qid == GL2_PT_NVMMU_Q_IOSQ) ? GL2_NVMMU_SLOT_IOSQ : 0ULL) |
			(((uint64_t)nprps) << GL2_NVMMU_SLOT_NPRPS_SHIFT) |
			(shadow_pfn << GL2_NVMMU_SLOT_PRP_PFN_SHIFT);

	gl2_dma_lock_release(pt, dma, cpu_id);
	return GL2_PT_OK;

err_release_shadow:
	if (nprps >= 3U)
		gl2_dma_adjust_nvmmu_valid(pt, shadow_pfn, -1);
	gl2_dma_lock_release(pt, dma, cpu_id);
	return rc;
}

int64_t gl2_pt_dma_nvmmu_inval_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t pa_base, uint64_t slot_packed,
				   uint64_t *stat_out)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (stat_out)
		*stat_out = 0ULL;
	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return GL2_PT_ERR_INVAL;

	uint32_t qid = (uint32_t)(slot_packed & 0xFFULL);
	uint32_t tag = (uint32_t)((slot_packed >> 8) & 0xFFULL);
	uint64_t flags = slot_packed >> 16;

	if ((qid != GL2_PT_NVMMU_Q_ASQ && qid != GL2_PT_NVMMU_Q_IOSQ) ||
	    tag >= GL2_PT_NVMMU_MAX_TAGS || flags != 0ULL)
		return GL2_PT_ERR_INVAL;

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	const struct gl2_pt_dma_mmio_range *r = NULL;
	struct gl2_pt_dma_nvmmu_ctrl *c = gl2_dma_find_nvmmu_locked(dma, pa_base, &r);

	if (!c || !r) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_ACCES;
	}

	gl2_dma_hw_write32(pt, r, GL2_NVMMU_TCB_INVAL, tag);
	uint32_t stat = gl2_dma_hw_read32(pt, r, GL2_NVMMU_TCB_STAT);

	if (stat_out)
		*stat_out = (uint64_t)stat;
	if (stat != 0U) {
		/* Hardware did not invalidate the TCB: keep all pins intact! */
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_IO;
	}

	if (c->slots[tag] & GL2_NVMMU_SLOT_ACTIVE) {
		uint32_t slot_q = (c->slots[tag] & GL2_NVMMU_SLOT_IOSQ) ?
				  GL2_PT_NVMMU_Q_IOSQ : GL2_PT_NVMMU_Q_ASQ;
		if (slot_q == qid)
			gl2_dma_nvmmu_release_slot_locked(pt, c, tag);
	}

	gl2_dma_lock_release(pt, dma, cpu_id);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_nvmmu_reset_ctrl(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t pa_base, uint64_t flags)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || (flags & ~GL2_PT_NVMMU_RESET_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;

	bool force_stopped = (flags & GL2_PT_NVMMU_RESET_F_STOPPED) != 0ULL;

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	const struct gl2_pt_dma_mmio_range *r = NULL;
	struct gl2_pt_dma_nvmmu_ctrl *c = gl2_dma_find_nvmmu_locked(dma, pa_base, &r);

	if (!c || !r) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_ACCES;
	}

	bool hw_stopped = false;

	if (force_stopped) {
		if (!c->has_status) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_PERM;
		}
		uint32_t cc = gl2_dma_nvmmu_status_read32(pt, c, GL2_NVME_REG_CC);
		uint32_t csts = gl2_dma_nvmmu_status_read32(pt, c, GL2_NVME_REG_CSTS);

		if ((cc & GL2_NVME_CC_ENABLE) != 0U || (csts & GL2_NVME_CSTS_RDY) != 0U) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_BUSY;
		}
		hw_stopped = true;
	}

	uint32_t remaining = 0U;

	for (uint32_t t = 0; t < GL2_PT_NVMMU_MAX_TAGS; t++) {
		if (!(c->slots[t] & GL2_NVMMU_SLOT_ACTIVE))
			continue;
		if (hw_stopped) {
			gl2_dma_nvmmu_release_slot_locked(pt, c, t);
		} else {
			gl2_dma_hw_write32(pt, r, GL2_NVMMU_TCB_INVAL, t);
			if (gl2_dma_hw_read32(pt, r, GL2_NVMMU_TCB_STAT) == 0U)
				gl2_dma_nvmmu_release_slot_locked(pt, c, t);
			else
				remaining++;
		}
	}

	if (remaining != 0U) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_BUSY;
	}

	/* Zero both queue TCB tables cleanly once no slots remain active */
	for (uint32_t q = 0; q < 2U; q++) {
		if (c->tcb_pa[q] != 0ULL) {
			uint64_t *w = (uint64_t *)gl2_dma_pa_to_va(pt, c->tcb_pa[q]);

			for (uint32_t i = 0; i < (GL2_PT_NVMMU_MAX_TAGS * 16U); i++)
				__atomic_store_n(&w[i], 0ULL, __ATOMIC_RELAXED);
			gl2_dma_clean_poc(w, GL2_PT_NVMMU_MAX_TAGS * GL2_NVMMU_TCB_SIZE);
		}
	}

	gl2_dma_lock_release(pt, dma, cpu_id);
	return GL2_PT_OK;
}

/* =========================================================================
 * GPU UAT page-table & TTBAT mediation (GL2_PT_FRAME_GPU_UAT_PT, 0x0130..0x0134)
 * ========================================================================= */

#define GL2_UAT_PTE_TYPE_MASK		0x3ULL
#define GL2_UAT_PTE_VALID_LEAF_TABLE	0x3ULL
#define GL2_UAT_TTBR_VALID		0x1ULL
#define GL2_UAT_TTBR_ASID_SHIFT		48U
#define GL2_UAT_DEFAULT_OAS_MASK	((1ULL << 42) - 1ULL)
#define GL2_UAT_PROT_BITS		0xFFF00000000000DCULL /* HIGH[63:52]|AP[7:6]|MEMATTR[4:2] */
#define GL2_UAT_AF_BIT			(1ULL << 10)
#define GL2_UAT_TTB_PIN_VALID		(1ULL << 63)
#define GL2_UAT_TTB_PIN_PFN_MASK	0x000000003FFFFFFFULL
#define GL2_UAT_TLBI_PIN_AUX		(1U << 31)
#define GL2_UAT_TLBI_PIN_PFN_MASK	0x3FFFFFFFU
#define GL2_UAT_MAX_REG_PAGES		64ULL

static inline uint64_t gl2_dma_uat_oas_mask(const struct gl2_pt_dma_uat_state *u)
{
	return (u && u->oas_mask != 0ULL) ? u->oas_mask : GL2_UAT_DEFAULT_OAS_MASK;
}

static inline void gl2_dma_uat_tlbi_hw_all(void)
{
#ifndef GL2_PT_HOST
	__asm__ volatile(".arch armv8.4-a\n\t"
			 "dsb sy\n\t"
			 "tlbi vmalle1os\n\t"
			 "dsb sy\n\t"
			 "isb\n\t"
			 ::: "memory");
#endif
}

static inline void gl2_dma_uat_tlbi_hw_asid(uint64_t asid)
{
#ifndef GL2_PT_HOST
	uint64_t val = (asid & 0xFFULL) << 48;

	__asm__ volatile(".arch armv8.4-a\n\t"
			 "dsb sy\n\t"
			 "tlbi aside1os, %0\n\t"
			 "dsb sy\n\t"
			 "isb\n\t"
			 :: "r"(val) : "memory");
#else
	(void)asid;
#endif
}

static int gl2_dma_uat_pin_root_aux(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT ||
		    gl2_fr_level(cur) != 2U || !gl2_fr_is_root(cur))
			return GL2_PT_ERR_ACCES;

		uint32_t aux = gl2_fr_aux_cnt(cur);

		if (aux >= (uint32_t)GL2_FR_AUX_MAX)
			return GL2_PT_ERR_OVERFLOW;

		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(aux + 1U)) << GL2_FR_AUX_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next, false,
						__ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static void gl2_dma_uat_unpin_root_aux(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);
		uint32_t aux = gl2_fr_aux_cnt(cur);

		if (gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT || aux == 0U)
			return;
		if (gl2_fr_is_uat_reserved(cur) && aux <= 1U)
			return;

		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(aux - 1U)) << GL2_FR_AUX_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next, false,
						__ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return;
	}
}

static int gl2_dma_uat_pin_child_ref(struct gl2_pt_state *pt, uint64_t pfn,
				     uint32_t expected_level)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_dma_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT ||
		    gl2_fr_level(cur) != expected_level)
			return GL2_PT_ERR_ACCES;

		uint64_t ref = gl2_fr_ref_cnt(cur);

		if (ref >= GL2_FR_REF_MAX)
			return GL2_PT_ERR_OVERFLOW;

		uint64_t next = gl2_fr_with_ref_cnt(cur, ref + 1ULL);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next, false,
						__ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static void gl2_dma_uat_adjust_valid(struct gl2_pt_state *pt, uint64_t pfn, int32_t delta)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT)
			return;
		int32_t vc = (int32_t)gl2_fr_valid_cnt(cur) + delta;

		if (vc < 0)
			vc = 0;
		if ((uint32_t)vc > (uint32_t)GL2_FR_VALID_MAX)
			vc = (int32_t)GL2_FR_VALID_MAX;

		uint64_t next = (cur & ~GL2_FR_VALID_MASK) |
				(((uint64_t)(uint32_t)vc) << GL2_FR_VALID_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next, false,
						__ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return;
	}
}

static void gl2_dma_uat_drain_tlbi_locked(struct gl2_pt_state *pt,
					  struct gl2_pt_dma_uat_state *u)
{
	uint32_t cnt = u->tlbi_pin_count;

	if (cnt == 0U)
		return;
	if (cnt > GL2_PT_UAT_MAX_TLBI_PINS)
		cnt = GL2_PT_UAT_MAX_TLBI_PINS;

	for (uint32_t i = 0; i < cnt; i++) {
		uint32_t entry = u->tlbi_pins[i];
		uint64_t pfn = (uint64_t)(entry & GL2_UAT_TLBI_PIN_PFN_MASK);

		if (entry & GL2_UAT_TLBI_PIN_AUX)
			gl2_dma_uat_unpin_root_aux(pt, pfn);
		else
			gl2_dma_release_frame_ref(pt, pfn);
		u->tlbi_pins[i] = 0U;
	}
	u->tlbi_pin_count = 0U;
}

static void gl2_dma_uat_queue_tlbi_pin_locked(struct gl2_pt_state *pt,
					      struct gl2_pt_dma_uat_state *u,
					      uint64_t pfn, bool is_aux)
{
	if (pfn > (uint64_t)GL2_UAT_TLBI_PIN_PFN_MASK) {
		gl2_dma_uat_tlbi_hw_all();
		if (is_aux)
			gl2_dma_uat_unpin_root_aux(pt, pfn);
		else
			gl2_dma_release_frame_ref(pt, pfn);
		return;
	}
	if (u->tlbi_pin_count >= GL2_PT_UAT_MAX_TLBI_PINS) {
		gl2_dma_uat_tlbi_hw_all();
		gl2_dma_uat_drain_tlbi_locked(pt, u);
	}
	u->tlbi_pins[u->tlbi_pin_count++] =
		((uint32_t)pfn & GL2_UAT_TLBI_PIN_PFN_MASK) |
		(is_aux ? GL2_UAT_TLBI_PIN_AUX : 0U);
}

static bool gl2_dma_uat_mmio_leaf_allowed(const struct gl2_pt_state *pt, uint64_t pa)
{
	if (gl2_dma_ranges_overlap(pa, GL2_PT_PAGE_SIZE,
				   pt->boot.ram_base, pt->boot.ram_size) ||
	    gl2_dma_ranges_overlap(pa, GL2_PT_PAGE_SIZE,
				   pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dma_ranges_overlap(pa, GL2_PT_PAGE_SIZE,
				   pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dma_ranges_overlap(pa, GL2_PT_PAGE_SIZE,
				   pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return false;
	if (gl2_pt_dma_mmio_overlaps(pt, pa, GL2_PT_PAGE_SIZE))
		return false;
	return true;
}

static bool gl2_dma_uat_pa_in_region(const struct gl2_pt_dma_uat_state *u,
				     uint8_t role, uint64_t pa)
{
	for (uint32_t i = 0; i < u->res_count; i++) {
		if (u->res_role[i] != role)
			continue;
		if (pa >= u->res_base[i] &&
		    (pa - u->res_base[i]) < (uint64_t)u->res_size[i])
			return true;
	}
	return false;
}

static void gl2_dma_uat_set_reserved_level_locked(struct gl2_pt_state *pt,
						  uint64_t page_pa, uint32_t level)
{
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return;
	uint64_t pfn = gl2_dma_pa_to_pfn(pt, page_pa);
	uint64_t *frames = gl2_dma_frames(pt);
	uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

	if (gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT || !gl2_fr_is_uat_reserved(cur))
		return;
	if (gl2_fr_level(cur) == level)
		return;

	uint64_t next = (cur & ~GL2_FR_LEVEL_MASK) |
			(((uint64_t)level & 0x3ULL) << GL2_FR_LEVEL_SHIFT);

	__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
}

/*
 * Walk firmware-populated FW_ROOT pages (root page 0 = L1 -> L2 -> L3) to
 * latch exact levels on firmware-reserved sub-tables and verify no existing
 * leaf reaches MONITOR/PT/KERNEL_EXEC or registered DMA control windows.
 */
static int64_t gl2_dma_uat_scan_fw_tables_locked(struct gl2_pt_state *pt,
						 struct gl2_pt_dma_uat_state *u)
{
	uint64_t oas_mask = gl2_dma_uat_oas_mask(u);
	const uint64_t *frames = gl2_dma_frames(pt);

	for (uint32_t i = 0; i < u->res_count; i++) {
		if (u->res_role[i] != GL2_PT_UAT_ROLE_FW_ROOT)
			continue;
		uint64_t root_pa = u->res_base[i];
		const uint64_t *l1 = (const uint64_t *)gl2_dma_pa_to_va(pt, root_pa);

		for (uint32_t l1_idx = 0; l1_idx < GL2_PT_ENTRIES_PER_PAGE; l1_idx++) {
			uint64_t e1 = __atomic_load_n(&l1[l1_idx], __ATOMIC_ACQUIRE);

			if ((e1 & GL2_UAT_PTE_TYPE_MASK) != GL2_UAT_PTE_VALID_LEAF_TABLE)
				continue;
			uint64_t l2_pa = e1 & oas_mask & ~GL2_PT_PAGE_MASK;

			if (!gl2_dma_pa_in_ram(pt, l2_pa))
				continue;
			if (gl2_dma_uat_pa_in_region(u, GL2_PT_UAT_ROLE_FW_ROOT, l2_pa) &&
			    l2_pa != root_pa)
				gl2_dma_uat_set_reserved_level_locked(pt, l2_pa, 1U);

			uint64_t l2_pfn = gl2_dma_pa_to_pfn(pt, l2_pa);

			if (gl2_fr_type(__atomic_load_n(&frames[l2_pfn], __ATOMIC_ACQUIRE)) !=
			    GL2_PT_FRAME_GPU_UAT_PT)
				continue;

			const uint64_t *l2 = (const uint64_t *)gl2_dma_pa_to_va(pt, l2_pa);

			for (uint32_t l2_idx = 0; l2_idx < GL2_PT_ENTRIES_PER_PAGE; l2_idx++) {
				uint64_t e2 = __atomic_load_n(&l2[l2_idx], __ATOMIC_ACQUIRE);

				if ((e2 & GL2_UAT_PTE_TYPE_MASK) != GL2_UAT_PTE_VALID_LEAF_TABLE)
					continue;
				uint64_t l3_pa = e2 & oas_mask & ~GL2_PT_PAGE_MASK;

				if (!gl2_dma_pa_in_ram(pt, l3_pa))
					continue;
				if (gl2_dma_uat_pa_in_region(u, GL2_PT_UAT_ROLE_FW_ROOT, l3_pa) &&
				    l3_pa != root_pa)
					gl2_dma_uat_set_reserved_level_locked(pt, l3_pa, 0U);
			}
		}
	}
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_retype_to_uat_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t page_pa, uint64_t level,
				    uint64_t flags)
{
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);

	if (!gl2_dma_full_active(pt) || !cpu)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (level > 2ULL)
		return GL2_PT_ERR_INVAL;
	if ((flags & ~(GL2_PT_RETYPE_IS_ROOT | GL2_PT_UAT_RETYPE_F_CLEAN_POC)) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if ((flags & GL2_PT_RETYPE_IS_ROOT) && level != 2ULL)
		return GL2_PT_ERR_INVAL;
	if ((page_pa & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return GL2_PT_ERR_FAULT;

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
		return (cur_type == GL2_PT_FRAME_GPU_UAT_PT || gl2_fr_is_pt_type(cur_type)) ?
		       GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
	}
	if (gl2_fr_ref_cnt(cur) != 0ULL) {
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

	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if ((flags & GL2_PT_UAT_RETYPE_F_CLEAN_POC) || (dma && dma->uat.clean_poc))
		gl2_dma_clean_poc(words, GL2_PT_PAGE_SIZE);

	uint64_t next = gl2_fr_make(GL2_PT_FRAME_GPU_UAT_PT, (uint32_t)level, 0U,
				    (level == 2ULL), 0ULL, 0U, 0U);

	__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_retype_from_uat_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t page_pa)
{
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !cpu || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if ((page_pa & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, page_pa);
	uint64_t *frames = gl2_dma_frames(pt);

	/*
	 * If a detached UAT table still has a pending TLBI-quarantine pin,
	 * issue a hardware outer-shareable TLBI and drain the quarantine now
	 * before checking ref_cnt/aux_cnt.
	 */
	uint64_t peek = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

	if (gl2_fr_type(peek) == GL2_PT_FRAME_GPU_UAT_PT &&
	    !gl2_fr_is_uat_reserved(peek) &&
	    (gl2_fr_ref_cnt(peek) != 0ULL || gl2_fr_aux_cnt(peek) != 0U) &&
	    __atomic_load_n(&dma->uat.tlbi_pin_count, __ATOMIC_ACQUIRE) != 0U) {
		gl2_dma_lock_acquire(pt, dma, cpu_id);
		if (dma->uat.tlbi_pin_count != 0U) {
			gl2_dma_uat_tlbi_hw_all();
			gl2_dma_uat_drain_tlbi_locked(pt, &dma->uat);
		}
		gl2_dma_lock_release(pt, dma, cpu_id);
	}

	uint64_t cur = gl2_dma_lock_type_frame(pt, pfn);

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_TYPE_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_ACCES;
	}
	if (gl2_fr_is_uat_reserved(cur) ||
	    gl2_fr_ref_cnt(cur) != 0ULL ||
	    gl2_fr_valid_cnt(cur) != 0U ||
	    gl2_fr_aux_cnt(cur) != 0U) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_BUSY;
	}

	__atomic_store_n(&frames[pfn],
			 gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0U, 0U, false, 0ULL, 0U, 0U),
			 __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_uat_register(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t pa_base, uint64_t size,
				uint64_t role, uint64_t flags)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);
	struct gl2_pt_cpu_state *cpu = gl2_dma_cpu(pt, cpu_id);

	if (!gl2_dma_full_ready(pt) || !dma || !cpu)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if ((flags & ~GL2_PT_UAT_REG_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (role != GL2_PT_UAT_ROLE_TTBAT &&
	    role != GL2_PT_UAT_ROLE_FW_ROOT &&
	    role != GL2_PT_UAT_ROLE_RES_TABLE)
		return GL2_PT_ERR_INVAL;
	if (size == 0ULL || (pa_base & GL2_PT_PAGE_MASK) != 0ULL ||
	    (size & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	uint64_t pages = size >> GL2_PT_PAGE_SHIFT;

	if (pages == 0ULL || pages > GL2_UAT_MAX_REG_PAGES)
		return GL2_PT_ERR_INVAL;
	if (role == GL2_PT_UAT_ROLE_TTBAT && pages != 1ULL)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_range_in_ram(pt, pa_base, size) ||
	    gl2_dma_ranges_overlap(pa_base, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dma_ranges_overlap(pa_base, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dma_ranges_overlap(pa_base, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return GL2_PT_ERR_ACCES;

	uint32_t oas_bits = (uint32_t)((flags & GL2_PT_UAT_REG_OAS_MASK) >>
				       GL2_PT_UAT_REG_OAS_SHIFT);

	if (oas_bits != 0U && (oas_bits < 36U || oas_bits > 48U))
		return GL2_PT_ERR_INVAL;

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	struct gl2_pt_dma_uat_state *u = &dma->uat;

	/* Idempotent re-registration check */
	for (uint32_t i = 0; i < u->res_count; i++) {
		if (u->res_base[i] == pa_base &&
		    (uint64_t)u->res_size[i] == size &&
		    u->res_role[i] == (uint8_t)role) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_OK;
		}
		if (gl2_dma_ranges_overlap(pa_base, size, u->res_base[i], u->res_size[i])) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_BUSY;
		}
	}
	if (u->res_count >= GL2_PT_UAT_MAX_REGIONS ||
	    (role == GL2_PT_UAT_ROLE_TTBAT && u->ttbat_pa != 0ULL)) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_OVERFLOW;
	}

	uint64_t *frames = gl2_dma_frames(pt);
	uint64_t base_pfn = gl2_dma_pa_to_pfn(pt, pa_base);
	uint64_t done = 0ULL;

	for (uint64_t p = 0; p < pages; p++) {
		uint64_t pfn = base_pfn + p;
		uint64_t cur = gl2_dma_lock_type_frame(pt, pfn);

		cpu->held_pfns[0] = pfn;
		cpu->held_lock_bits = GL2_FR_TYPE_LOCK;
		cpu->held_lock_count = 1U;

		if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY ||
		    gl2_fr_ref_cnt(cur) != 0ULL) {
			gl2_dma_unlock_type_frame(pt, pfn);
			cpu->held_lock_count = 0;
			/* Roll back earlier frames in this region */
			for (uint64_t r = 0; r < done; r++) {
				__atomic_store_n(&frames[base_pfn + r],
						 gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0U, 0U,
							     false, 0ULL, 0U, 0U),
						 __ATOMIC_RELEASE);
			}
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_BUSY;
		}

		uint32_t lvl = 0U;
		bool is_root = false;

		if (role == GL2_PT_UAT_ROLE_TTBAT) {
			lvl = 3U;
		} else if (role == GL2_PT_UAT_ROLE_FW_ROOT) {
			lvl = (p == 0ULL) ? 2U : 0U;
			is_root = (p == 0ULL);
		} else {
			lvl = 1U;
		}

		uint64_t next = gl2_fr_make(GL2_PT_FRAME_GPU_UAT_PT, lvl, 1U,
					    is_root, 0ULL, 0U, 1U);

		__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
		cpu->held_lock_count = 0;
		done++;
	}

	uint32_t idx = u->res_count++;

	u->res_base[idx] = pa_base;
	u->res_size[idx] = (uint32_t)size;
	u->res_role[idx] = (uint8_t)role;
	if (role == GL2_PT_UAT_ROLE_TTBAT)
		u->ttbat_pa = pa_base;
	if (flags & GL2_PT_UAT_REG_F_CLEAN_POC)
		u->clean_poc = 1U;
	if (oas_bits != 0U)
		u->oas_mask = (oas_bits == 64U) ? UINT64_MAX : ((1ULL << oas_bits) - 1ULL);
	else if (u->oas_mask == 0ULL)
		u->oas_mask = GL2_UAT_DEFAULT_OAS_MASK;
	u->active = 1U;

	if (role == GL2_PT_UAT_ROLE_FW_ROOT || role == GL2_PT_UAT_ROLE_RES_TABLE)
		gl2_dma_uat_scan_fw_tables_locked(pt, u);

	gl2_dma_lock_release(pt, dma, cpu_id);
	gl2_dma_tlbi_all(pt);
	return GL2_PT_OK;
}

static int64_t gl2_dma_uat_validate_ttbr_val(const struct gl2_pt_state *pt,
					     const struct gl2_pt_dma_uat_state *u,
					     uint32_t slot, uint64_t val,
					     uint64_t *pfn_out)
{
	if (val == 0ULL) {
		*pfn_out = 0ULL;
		return GL2_PT_OK;
	}
	if ((val & GL2_UAT_TTBR_VALID) == 0ULL ||
	    (val & 0x3FFEULL) != 0ULL)
		return GL2_PT_ERR_INVAL;

	uint64_t asid = val >> GL2_UAT_TTBR_ASID_SHIFT;

	if (slot == 0U) {
		if (asid != 0ULL)
			return GL2_PT_ERR_INVAL;
	} else {
		if (asid != 0ULL && asid != (uint64_t)slot)
			return GL2_PT_ERR_INVAL;
	}

	uint64_t oas_mask = gl2_dma_uat_oas_mask(u);
	uint64_t root_pa = val & oas_mask & ~GL2_PT_PAGE_MASK;

	if (root_pa == 0ULL || !gl2_dma_pa_in_ram(pt, root_pa))
		return GL2_PT_ERR_ACCES;

	*pfn_out = gl2_dma_pa_to_pfn(pt, root_pa);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_uat_set_ttb(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t ttbat_pa, uint64_t slot,
			       uint64_t ttb0, uint64_t ttb1, uint64_t flags)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || slot >= GL2_PT_UAT_MAX_CTX ||
	    (flags & ~GL2_PT_UAT_TTB_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	struct gl2_pt_dma_uat_state *u = &dma->uat;

	if (!u->active || u->ttbat_pa == 0ULL || ttbat_pa != u->ttbat_pa) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_ACCES;
	}

	uint64_t new_pfn[2] = { 0ULL, 0ULL };
	uint64_t vals[2] = { ttb0, ttb1 };
	int64_t rc;

	for (uint32_t k = 0; k < 2U; k++) {
		rc = gl2_dma_uat_validate_ttbr_val(pt, u, (uint32_t)slot, vals[k], &new_pfn[k]);
		if (rc != GL2_PT_OK) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return rc;
		}
	}

	uint64_t old_pin[2] = { u->ttbat_pins[slot][0], u->ttbat_pins[slot][1] };
	bool pinned_new[2] = { false, false };

	for (uint32_t k = 0; k < 2U; k++) {
		if (vals[k] == 0ULL)
			continue;
		bool same = (old_pin[k] & GL2_UAT_TTB_PIN_VALID) != 0ULL &&
			    (old_pin[k] & GL2_UAT_TTB_PIN_PFN_MASK) == new_pfn[k];
		if (!same) {
			rc = gl2_dma_uat_pin_root_aux(pt, new_pfn[k]);
			if (rc != GL2_PT_OK) {
				if (k == 1U && pinned_new[0])
					gl2_dma_uat_unpin_root_aux(pt, new_pfn[0]);
				gl2_dma_lock_release(pt, dma, cpu_id);
				return rc;
			}
			pinned_new[k] = true;
		}
	}

	uint64_t *ttbs = (uint64_t *)gl2_dma_pa_to_va(pt, u->ttbat_pa);
	uint64_t *pair = &ttbs[slot * 2U];

	__atomic_store_n(&pair[0], ttb0, __ATOMIC_RELEASE);
	__atomic_store_n(&pair[1], ttb1, __ATOMIC_RELEASE);
	if ((flags & GL2_PT_UAT_PTE_F_CLEAN_POC) || u->clean_poc)
		gl2_dma_clean_poc(pair, 16U);

	for (uint32_t k = 0; k < 2U; k++) {
		uint64_t op = old_pin[k];
		bool had_old = (op & GL2_UAT_TTB_PIN_VALID) != 0ULL;
		uint64_t old_pfn = op & GL2_UAT_TTB_PIN_PFN_MASK;

		if (vals[k] == 0ULL) {
			u->ttbat_pins[slot][k] = 0ULL;
			if (had_old)
				gl2_dma_uat_queue_tlbi_pin_locked(pt, u, old_pfn, true);
		} else {
			u->ttbat_pins[slot][k] = GL2_UAT_TTB_PIN_VALID |
						 (new_pfn[k] & GL2_UAT_TTB_PIN_PFN_MASK);
			if (had_old && old_pfn != new_pfn[k])
				gl2_dma_uat_queue_tlbi_pin_locked(pt, u, old_pfn, true);
		}
	}

	gl2_dma_lock_release(pt, dma, cpu_id);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_uat_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t table_pa, uint64_t index,
				   uint64_t pte_val, uint64_t level_and_flags)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || (table_pa & GL2_PT_PAGE_MASK) != 0ULL ||
	    index >= GL2_PT_ENTRIES_PER_PAGE ||
	    (level_and_flags & ~GL2_PT_UAT_ENTRY_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, table_pa))
		return GL2_PT_ERR_FAULT;

	uint32_t level = (uint32_t)(level_and_flags & GL2_PT_UAT_LEVEL_MASK);

	if (level > 2U)
		return GL2_PT_ERR_INVAL;
	if (pte_val != 0ULL &&
	    (pte_val & GL2_UAT_PTE_TYPE_MASK) != GL2_UAT_PTE_VALID_LEAF_TABLE)
		return GL2_PT_ERR_INVAL;

	bool allow_mmio = (level_and_flags & GL2_PT_UAT_PTE_F_MMIO) != 0ULL;
	uint64_t tbl_pfn = gl2_dma_pa_to_pfn(pt, table_pa);

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	struct gl2_pt_dma_uat_state *u = &dma->uat;
	uint64_t tbl_fr = __atomic_load_n(&gl2_dma_frames(pt)[tbl_pfn], __ATOMIC_ACQUIRE);

	if (gl2_fr_type(tbl_fr) != GL2_PT_FRAME_GPU_UAT_PT ||
	    gl2_fr_level(tbl_fr) != level) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_ACCES;
	}

	uint64_t oas_mask = gl2_dma_uat_oas_mask(u);
	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	uint64_t old_pte = __atomic_load_n(&tbl[index], __ATOMIC_ACQUIRE);
	bool old_valid = (old_pte & GL2_UAT_PTE_TYPE_MASK) == GL2_UAT_PTE_VALID_LEAF_TABLE;
	bool new_valid = (pte_val != 0ULL);
	uint64_t old_pa = old_valid ? (old_pte & oas_mask & ~GL2_PT_PAGE_MASK) : 0ULL;
	uint64_t new_pa = new_valid ? (pte_val & oas_mask & ~GL2_PT_PAGE_MASK) : 0ULL;

	if (new_valid && (!old_valid || new_pa != old_pa)) {
		if (level > 0U) {
			/* Branch entry: target MUST be GPU_UAT_PT at level - 1 */
			if (!gl2_dma_pa_in_ram(pt, new_pa)) {
				gl2_dma_lock_release(pt, dma, cpu_id);
				return GL2_PT_ERR_ACCES;
			}
			int rc = gl2_dma_uat_pin_child_ref(pt, gl2_dma_pa_to_pfn(pt, new_pa),
							   level - 1U);
			if (rc != GL2_PT_OK) {
				gl2_dma_lock_release(pt, dma, cpu_id);
				return rc;
			}
		} else {
			/* Leaf entry: ORDINARY RAM or explicitly-flagged non-sensitive MMIO */
			if (gl2_dma_pa_in_ram(pt, new_pa)) {
				int rc = gl2_dma_pin_ordinary_pfn(pt,
								  gl2_dma_pa_to_pfn(pt, new_pa));
				if (rc != GL2_PT_OK) {
					gl2_dma_lock_release(pt, dma, cpu_id);
					return rc;
				}
			} else if (!allow_mmio || !gl2_dma_uat_mmio_leaf_allowed(pt, new_pa)) {
				gl2_dma_lock_release(pt, dma, cpu_id);
				return GL2_PT_ERR_ACCES;
			}
		}
	}

	__atomic_store_n(&tbl[index], pte_val, __ATOMIC_RELEASE);
	if ((level_and_flags & GL2_PT_UAT_PTE_F_CLEAN_POC) || u->clean_poc)
		gl2_dma_clean_poc(&tbl[index], sizeof(uint64_t));

	if (new_valid && !old_valid)
		gl2_dma_uat_adjust_valid(pt, tbl_pfn, 1);
	else if (!new_valid && old_valid)
		gl2_dma_uat_adjust_valid(pt, tbl_pfn, -1);

	if (old_valid && (!new_valid || new_pa != old_pa) && gl2_dma_pa_in_ram(pt, old_pa)) {
		uint64_t old_pfn = gl2_dma_pa_to_pfn(pt, old_pa);
		uint64_t old_fr = __atomic_load_n(&gl2_dma_frames(pt)[old_pfn], __ATOMIC_ACQUIRE);

		/* Only release refcount on frames that hold one (skip pre-boot reserved leaves) */
		if (gl2_fr_ref_cnt(old_fr) != 0ULL)
			gl2_dma_uat_queue_tlbi_pin_locked(pt, u, old_pfn, false);
	}

	gl2_dma_lock_release(pt, dma, cpu_id);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_uat_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t table_pa, uint64_t packed,
				   uint64_t arg2, uint64_t arg3)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || (table_pa & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, table_pa))
		return GL2_PT_ERR_FAULT;

	uint32_t start = (uint32_t)(packed & 0xFFFFULL);
	uint32_t count = (uint32_t)((packed >> 16) & 0xFFFFULL);
	uint64_t flags = packed >> 32;
	uint32_t mode = (uint32_t)(flags & GL2_PT_UAT_RANGE_MODE_MASK);

	if (count == 0U || start >= GL2_PT_ENTRIES_PER_PAGE ||
	    count > (GL2_PT_ENTRIES_PER_PAGE - start) ||
	    (flags & ~GL2_PT_UAT_RANGE_FLAGS_MASK) != 0ULL ||
	    mode > GL2_PT_UAT_RANGE_REPROT)
		return GL2_PT_ERR_INVAL;

	bool allow_mmio = (flags & GL2_PT_UAT_PTE_F_MMIO) != 0ULL;
	uint64_t tbl_pfn = gl2_dma_pa_to_pfn(pt, table_pa);

	if (mode == GL2_PT_UAT_RANGE_SET) {
		if ((arg2 & GL2_UAT_PTE_TYPE_MASK) != GL2_UAT_PTE_VALID_LEAF_TABLE)
			return GL2_PT_ERR_INVAL;
		if (arg3 != 0ULL && arg3 != GL2_PT_PAGE_SIZE)
			return GL2_PT_ERR_INVAL;
	} else if (mode == GL2_PT_UAT_RANGE_REPROT) {
		if ((arg2 & ~GL2_UAT_PROT_BITS) != 0ULL ||
		    (arg3 & ~(GL2_UAT_PROT_BITS | GL2_UAT_AF_BIT)) != 0ULL)
			return GL2_PT_ERR_INVAL;
	}

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	struct gl2_pt_dma_uat_state *u = &dma->uat;
	uint64_t tbl_fr = __atomic_load_n(&gl2_dma_frames(pt)[tbl_pfn], __ATOMIC_ACQUIRE);

	if (gl2_fr_type(tbl_fr) != GL2_PT_FRAME_GPU_UAT_PT ||
	    gl2_fr_level(tbl_fr) != 0U) {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_ACCES;
	}

	uint64_t oas_mask = gl2_dma_uat_oas_mask(u);
	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	int32_t valid_delta = 0;

	if (mode == GL2_PT_UAT_RANGE_SET) {
		uint64_t base_pa = arg2 & oas_mask & ~GL2_PT_PAGE_MASK;
		uint64_t attr_bits = arg2 & ~(oas_mask & ~GL2_PT_PAGE_MASK);

		/* Reject overwriting any live leaf before modifying anything */
		for (uint32_t i = 0; i < count; i++) {
			if (__atomic_load_n(&tbl[start + i], __ATOMIC_ACQUIRE) != 0ULL) {
				gl2_dma_lock_release(pt, dma, cpu_id);
				return GL2_PT_ERR_BUSY;
			}
		}

		/* Validate and pin every target page (with rollback on mid-range error) */
		uint32_t pinned = 0U;
		int64_t rc = GL2_PT_OK;

		for (uint32_t i = 0; i < count; i++) {
			uint64_t pa = base_pa + ((uint64_t)i * arg3);

			if ((pa & ~oas_mask) != 0ULL) {
				rc = GL2_PT_ERR_INVAL;
				break;
			}
			if (gl2_dma_pa_in_ram(pt, pa)) {
				rc = gl2_dma_pin_ordinary_pfn(pt, gl2_dma_pa_to_pfn(pt, pa));
				if (rc != GL2_PT_OK)
					break;
			} else if (!allow_mmio || !gl2_dma_uat_mmio_leaf_allowed(pt, pa)) {
				rc = GL2_PT_ERR_ACCES;
				break;
			}
			pinned++;
		}
		if (rc != GL2_PT_OK) {
			for (uint32_t j = 0; j < pinned; j++) {
				uint64_t pa = base_pa + ((uint64_t)j * arg3);

				if (gl2_dma_pa_in_ram(pt, pa))
					gl2_dma_release_frame_ref(pt, gl2_dma_pa_to_pfn(pt, pa));
			}
			gl2_dma_lock_release(pt, dma, cpu_id);
			return rc;
		}

		for (uint32_t i = 0; i < count; i++) {
			uint64_t pa = base_pa + ((uint64_t)i * arg3);

			__atomic_store_n(&tbl[start + i], pa | attr_bits, __ATOMIC_RELAXED);
		}
		__atomic_thread_fence(__ATOMIC_RELEASE);
		valid_delta = (int32_t)count;
	} else if (mode == GL2_PT_UAT_RANGE_CLEAR) {
		for (uint32_t i = 0; i < count; i++) {
			uint64_t old_pte = __atomic_load_n(&tbl[start + i], __ATOMIC_ACQUIRE);

			if (old_pte == 0ULL)
				continue;
			__atomic_store_n(&tbl[start + i], 0ULL, __ATOMIC_RELAXED);
			if ((old_pte & GL2_UAT_PTE_TYPE_MASK) == GL2_UAT_PTE_VALID_LEAF_TABLE) {
				uint64_t old_pa = old_pte & oas_mask & ~GL2_PT_PAGE_MASK;

				valid_delta--;
				if (gl2_dma_pa_in_ram(pt, old_pa)) {
					uint64_t old_pfn = gl2_dma_pa_to_pfn(pt, old_pa);
					uint64_t old_fr = __atomic_load_n(
						&gl2_dma_frames(pt)[old_pfn], __ATOMIC_ACQUIRE);

					if (gl2_fr_ref_cnt(old_fr) != 0ULL)
						gl2_dma_uat_queue_tlbi_pin_locked(pt, u, old_pfn,
										  false);
				}
			}
		}
		__atomic_thread_fence(__ATOMIC_RELEASE);
	} else {
		/* GL2_PT_UAT_RANGE_REPROT: update protection bits on valid leaves only */
		for (uint32_t i = 0; i < count; i++) {
			uint64_t old_pte = __atomic_load_n(&tbl[start + i], __ATOMIC_ACQUIRE);

			if ((old_pte & GL2_UAT_PTE_TYPE_MASK) != GL2_UAT_PTE_VALID_LEAF_TABLE)
				continue;
			uint64_t next_pte = (old_pte & ~arg2) | arg3;

			__atomic_store_n(&tbl[start + i], next_pte, __ATOMIC_RELAXED);
		}
		__atomic_thread_fence(__ATOMIC_RELEASE);
	}

	if (valid_delta != 0)
		gl2_dma_uat_adjust_valid(pt, tbl_pfn, valid_delta);
	if ((flags & GL2_PT_UAT_PTE_F_CLEAN_POC) || u->clean_poc)
		gl2_dma_clean_poc(&tbl[start], (size_t)count * sizeof(uint64_t));

	gl2_dma_lock_release(pt, dma, cpu_id);
	return GL2_PT_OK;
}

int64_t gl2_pt_dma_uat_tlbi(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t op_and_flags, uint64_t arg1,
			    uint64_t arg2)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!gl2_dma_full_active(pt) || !dma)
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || arg2 != 0ULL)
		return GL2_PT_ERR_INVAL;

	uint32_t op = (uint32_t)(op_and_flags & 0xFFULL);

	if ((op_and_flags & ~0xFFULL) != 0ULL)
		return GL2_PT_ERR_INVAL;

	gl2_dma_lock_acquire(pt, dma, cpu_id);

	struct gl2_pt_dma_uat_state *u = &dma->uat;

	if (op == GL2_PT_UAT_TLBI_ALL) {
		if (arg1 != 0ULL) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_INVAL;
		}
		gl2_dma_uat_tlbi_hw_all();
		gl2_dma_uat_drain_tlbi_locked(pt, u);
	} else if (op == GL2_PT_UAT_TLBI_ASID) {
		if (arg1 >= GL2_PT_UAT_MAX_CTX) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_INVAL;
		}
		/* If cross-ASID pins are queued, upgrade to vmalle1os so drain is sound */
		if (u->tlbi_pin_count != 0U) {
			gl2_dma_uat_tlbi_hw_all();
			gl2_dma_uat_drain_tlbi_locked(pt, u);
		} else {
			gl2_dma_uat_tlbi_hw_asid(arg1);
		}
	} else if (op == GL2_PT_UAT_TLBI_INVAL_RESERVED) {
		if (arg1 != 0ULL) {
			gl2_dma_lock_release(pt, dma, cpu_id);
			return GL2_PT_ERR_INVAL;
		}
		for (uint32_t i = 0; i < u->res_count; i++) {
			void *va = gl2_dma_pa_to_va(pt, u->res_base[i]);

			gl2_dma_clean_inval_poc(va, (size_t)u->res_size[i]);
		}
		gl2_dma_uat_scan_fw_tables_locked(pt, u);
	} else {
		gl2_dma_lock_release(pt, dma, cpu_id);
		return GL2_PT_ERR_INVAL;
	}

	gl2_dma_lock_release(pt, dma, cpu_id);
	return GL2_PT_OK;
}

/*
 * Single entry point at offset 0x0000 of gl2_ptmon_dma_blob.bin (section .entry).
 * Dispatches both public DMA monitor opcodes (0x0120..0x0147) and internal
 * retype/abort hooks invoked from gl2_pt_core.c.
 */
__attribute__((section(".entry")))
int64_t gl2_pt_dma_entry(struct gl2_pt_state *pt, uint32_t cpu_id, uint64_t op,
			 const struct gl2_pt_dma_call_args *args)
{
	if (!pt || !args)
		return GL2_PT_ERR_INVAL;

	switch (op) {
	case GL2_PT_DMA_INT_RETYPE_TO:
		return gl2_pt_dma_retype_to_dart_pt(pt, cpu_id, args->a0, args->a1, args->a2);
	case GL2_PT_DMA_INT_RETYPE_FROM:
		return gl2_pt_dma_retype_from_dart_pt(pt, cpu_id, args->a0);
	case GL2_PT_DMA_INT_ABORT_CLEANUP:
		gl2_pt_dma_abort_cleanup(pt, cpu_id);
		return GL2_PT_OK;
	case GL2_PT_DMA_INT_RETYPE_TO_NVMMU:
		return gl2_pt_dma_retype_to_nvmmu_tcb(pt, cpu_id, args->a0, args->a1, args->a2);
	case GL2_PT_DMA_INT_RETYPE_FROM_NVMMU:
		return gl2_pt_dma_retype_from_nvmmu_tcb(pt, cpu_id, args->a0);
	case GL2_PT_DMA_INT_RETYPE_TO_UAT:
		return gl2_pt_dma_retype_to_uat_pt(pt, cpu_id, args->a0, args->a1, args->a2);
	case GL2_PT_DMA_INT_RETYPE_FROM_UAT:
		return gl2_pt_dma_retype_from_uat_pt(pt, cpu_id, args->a0);
	case GL2_PT_OP_DART_REGISTER_MMIO:
		if (args->a3 != 0 || args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_dart_register_mmio(pt, cpu_id, args->a0, args->a1, args->a2);
	case GL2_PT_OP_DART_WRITE_MMIO32:
		if (args->a3 != 0 || args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_dart_write_mmio32(pt, cpu_id, args->a0, args->a1, args->a2);
	case GL2_PT_OP_DART_WRITE_ENTRY:
		if (args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_dart_write_entry(pt, cpu_id, args->a0, args->a1, args->a2,
						   args->a3);
	case GL2_PT_OP_DART_CMPXCHG_ENTRY:
		return gl2_pt_dma_dart_cmpxchg_entry(pt, cpu_id, args->a0, args->a1, args->a2,
						     args->a3, args->a4, args->aux_out);
	case GL2_PT_OP_DART_WRITE_RANGE:
		return gl2_pt_dma_dart_write_range(pt, cpu_id, args->a0, args->a1, args->a2,
						   args->a3, args->a4, args->aux_out);
	case GL2_PT_OP_GPU_UAT_REGISTER:
		if (args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_uat_register(pt, cpu_id, args->a0, args->a1, args->a2, args->a3);
	case GL2_PT_OP_GPU_UAT_SET_TTB:
		return gl2_pt_dma_uat_set_ttb(pt, cpu_id, args->a0, args->a1,
					      args->a2, args->a3, args->a4);
	case GL2_PT_OP_GPU_UAT_WRITE_ENTRY:
		if (args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_uat_write_entry(pt, cpu_id, args->a0, args->a1,
						  args->a2, args->a3);
	case GL2_PT_OP_GPU_UAT_WRITE_RANGE:
		if (args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_uat_write_range(pt, cpu_id, args->a0, args->a1,
						  args->a2, args->a3);
	case GL2_PT_OP_GPU_UAT_TLBI:
		if (args->a3 != 0 || args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_uat_tlbi(pt, cpu_id, args->a0, args->a1, args->a2);
	case GL2_PT_OP_SART_REGISTER_MMIO:
		if (args->a3 != 0 || args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_sart_register_mmio(pt, cpu_id, args->a0, args->a1, args->a2);
	case GL2_PT_OP_SART_WRITE_MMIO32:
		if (args->a3 != 0 || args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_sart_write_mmio32(pt, cpu_id, args->a0, args->a1, args->a2);
	case GL2_PT_OP_DMA_CHECK_PA:
		if (args->a3 != 0 || args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_check_pa(pt, args->a0, args->a1, args->a2);
	case GL2_PT_OP_NVMMU_REGISTER_MMIO:
		if (args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_nvmmu_register_mmio(pt, cpu_id, args->a0, args->a1,
						      args->a2, args->a3);
	case GL2_PT_OP_NVMMU_CONFIG_QUEUE:
		if (args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_nvmmu_config_queue(pt, cpu_id, args->a0, args->a1,
						     args->a2, args->a3);
	case GL2_PT_OP_NVMMU_SET_TCB:
		if (args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_nvmmu_set_tcb(pt, cpu_id, args->a0, args->a1,
						args->a2, args->a3);
	case GL2_PT_OP_NVMMU_INVAL_TCB:
		if (args->a2 != 0 || args->a3 != 0 || args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_nvmmu_inval_tcb(pt, cpu_id, args->a0, args->a1,
						  args->aux_out);
	case GL2_PT_OP_NVMMU_RESET_CTRL:
		if (args->a2 != 0 || args->a3 != 0 || args->a4 != 0)
			return GL2_PT_ERR_INVAL;
		return gl2_pt_dma_nvmmu_reset_ctrl(pt, cpu_id, args->a0, args->a1);
	default:
		return GL2_PT_ERR_NOSYS;
	}
}
