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

#ifdef __clang__
#define DMA_NOUNROLL _Pragma("clang loop unroll(disable)")
#else
#define DMA_NOUNROLL
#endif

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
#define GL2_DART1_CONFIG		0x60ULL
#define GL2_DART1_CONFIG_LOCK		(1U << 15)
#define GL2_DART1_REMAP_BASE		0x80ULL
#define GL2_DART1_REMAP_END		0x90ULL
#define GL2_DART1_USB4_REMAP_END	0xC0ULL
#define GL2_DART1_TCR_BASE		0x100ULL
#define GL2_DART1_TCR_END		0x140ULL
#define GL2_DART1_USB4_TCR_END		0x200ULL
#define GL2_DART1_TCR_TRANSLATE_EN	(1U << 7)
#define GL2_DART1_TCR_BYPASS_MASK	((1U << 8) | (1U << 12))
#define GL2_DART1_TCR_REMAP_EN		(1U << 24)
#define GL2_DART1_TCR_ALLOWED_MASK	(GL2_DART1_TCR_TRANSLATE_EN | \
					 GL2_DART1_TCR_REMAP_EN)
#define GL2_DART1_TTBR_BASE		0x200ULL
#define GL2_DART1_TTBR_END		0x300ULL
#define GL2_DART1_USB4_TTBR_BASE	0x400ULL
#define GL2_DART1_USB4_TTBR_END		0x800ULL
#define GL2_DART1_TTBR_VALID		(1U << 31)

#define GL2_DART2_PARAMS1		0x00ULL
#define GL2_DART2_PARAMS2		0x04ULL
#define GL2_DART2_PARAMS2_CTC		(1U << 4)
#define GL2_DART2_PARAMS3		0x08ULL
#define GL2_DART2_PARAMS3_VER_MASK	0xFFFFU
#define GL2_DART2_VER_V2		0x0202U
#define GL2_DART2_PARAMS4		0x0CULL
#define GL2_DART2_PARAMS4_NUM_SIDS_MASK	0x1FFU
#define GL2_DART2_TLB_CMD		0x80ULL
#define GL2_DART2_TLB_CMD_BUSY		(1U << 31)
#define GL2_DART2_TLB_CMD_V2		(1U << 15)
#define GL2_DART2_TLB_CMD_RANGE		(1U << 14)
#define GL2_DART2_TLB_CMD_STT		(1U << 13)
#define GL2_DART2_TLB_CMD_OP_SHIFT	8U
#define GL2_DART2_TLB_CMD_OP_MASK	0x7U
#define GL2_DART2_TLB_CMD_OP_ALL	0U
#define GL2_DART2_TLB_CMD_OP_SID	1U
#define GL2_DART2_TLB_CMD_OP_UNLOCK	4U
#define GL2_DART2_TLB_CMD_SID_MASK	0xFFU
#define GL2_DART2_PROTECT		0x200ULL
#define GL2_DART2_PROTECT_LOCK		0x208ULL
#define GL2_DART2_PROTECT_TTBR_TCR	(1U << 0)
#define GL2_DART2_CTC_FLUSH		0x600ULL
#define GL2_DART2_TLB_BUSY2		0x604ULL
#define GL2_DART2_TLB_BUSY2_BIT		(1U << 0)
#define GL2_DART2_TCR_BASE		0x1000ULL
#define GL2_DART2_TCR_END		0x1400ULL
#define GL2_DART2_TCR_TRANSLATE_EN	(1U << 0)
#define GL2_DART2_TCR_BYPASS_MASK	(0x2U | 0x4U)
#define GL2_DART2_TCR_FOUR_LEVEL	(1U << 3)
#define GL2_DART2_TCR_REMAP_EN		(1U << 7)
#define GL2_DART2_TCR_REMAP_SHIFT	8U
#define GL2_DART2_TCR_REMAP_MASK	0xFU
#define GL2_DART2_TCR_ALLOWED_MASK	(GL2_DART2_TCR_TRANSLATE_EN | \
					 GL2_DART2_TCR_FOUR_LEVEL | \
					 GL2_DART2_TCR_REMAP_EN | \
					 (GL2_DART2_TCR_REMAP_MASK << GL2_DART2_TCR_REMAP_SHIFT))
#define GL2_DART2_TTBR_BASE		0x1400ULL
#define GL2_DART2_TTBR_END		0x1800ULL
#define GL2_DART2_TTBR_VALID		(1U << 0)
#define GL2_DART2_TTBR_ADDR_MASK	0xFFFFFFFCU
#define GL2_DART2_TTBR_VALID_MASK	(GL2_DART2_TTBR_ADDR_MASK | GL2_DART2_TTBR_VALID)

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

#ifdef GL2_PTMON_UNITY
void *memcpy(void *dst, const void *src, size_t n);
void *memset(void *dst, int c, size_t n);
static GL2_VCAVE(14) int ftpm_is_all_zero(const uint8_t *p, size_t n);
static GL2_VCAVE(0) int ftpm_ct_eq(const uint8_t *a, const uint8_t *b, size_t n);
static GL2_VCAVE(2) void ftpm_zero(volatile void *dst, size_t n);
#define gl2_dma_tlbi_all        gl2_pt_tlbi_all_cave
#define gl2_dma_clean_poc       gl2_pt_clean_poc
#define gl2_dma_clean_inval_poc gl2_pt_clean_inval_poc
#define gl2_sep_copy            memcpy
#define gl2_sep_zero(p, n)      memset((p), 0, (n))
#define GL2_DMA_NOINLINE        static __attribute__((noinline))
#define GL2_DMA_CAVE1           static GL2_VCAVE(1)
#define GL2_DMA_CAVE3           static GL2_VCAVE(3)
#else
#define gl2_sep_copy            __builtin_memcpy
#define gl2_sep_zero(p, n)      __builtin_memset((p), 0, (n))
#define GL2_DMA_NOINLINE        static inline
#define GL2_DMA_CAVE1           static inline
#define GL2_DMA_CAVE3           static inline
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

#ifdef GL2_PTMON_UNITY
#define gl2_dma_clean_inval_poc gl2_pt_clean_inval_poc
#else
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
#endif
#endif

static inline uint64_t *gl2_dma_frames(const struct gl2_pt_state *pt)
{
	return (uint64_t *)pt->frame_table_va;
}

#ifdef GL2_PTMON_UNITY
#define gl2_dma_pa_in_ram    gl2_pt_pa_in_ram
#define gl2_dma_range_in_ram gl2_pt_range_in_ram
#define gl2_dma_ranges_overlap gl2_pt_ranges_overlap
#else
static inline bool gl2_dma_pa_in_ram(const struct gl2_pt_state *pt, uint64_t pa)
{
	return pa >= pt->boot.ram_base &&
	       (pa - pt->boot.ram_base) < pt->boot.ram_size;
}

#ifdef GL2_PTMON_UNITY
#define gl2_dma_range_in_ram    gl2_pt_range_in_ram
#define gl2_dma_ranges_overlap  gl2_pt_ranges_overlap
#else
GL2_DMA_NOINLINE bool gl2_dma_range_in_ram(const struct gl2_pt_state *pt,
					   uint64_t pa, uint64_t size)
{
	if (size == 0 || pa < pt->boot.ram_base)
		return false;
	uint64_t off = pa - pt->boot.ram_base;

	return off <= pt->boot.ram_size && size <= (pt->boot.ram_size - off);
}
#endif

GL2_DMA_NOINLINE bool
gl2_dma_ranges_overlap(uint64_t a_start, uint64_t a_size,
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
#endif

static inline uint64_t gl2_dma_pa_to_pfn(const struct gl2_pt_state *pt, uint64_t pa)
{
	return (pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT;
}

static inline uint64_t gl2_dma_pfn_to_pa(const struct gl2_pt_state *pt, uint64_t pfn)
{
	return pt->boot.ram_base + (pfn << GL2_PT_PAGE_SHIFT);
}

static inline void *gl2_dma_pa_to_va(const struct gl2_pt_state *pt, uint64_t pa)
{
	return (void *)(pt->phys_map_va_base + (uintptr_t)(pa - pt->boot.ram_base));
}

static inline __attribute__((unused)) struct gl2_pt_cpu_state *
gl2_dma_cpu(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return NULL;
	return &pt->cpus[cpu_id];
}

static inline bool gl2_dma_full_active_ro(const struct gl2_pt_state *pt)
{
	return pt != NULL && pt->magic == GL2_PT_STATE_MAGIC &&
	       pt->mode == GL2_PT_MODE_FULL && pt->frame_table_va != 0 &&
	       __atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0;
}

#ifdef GL2_PTMON_UNITY
static inline int64_t gl2_dma_enter_op(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	(void)pt;
	(void)cpu_id;
	return GL2_PT_OK;
}
#else
GL2_DMA_NOINLINE int64_t gl2_dma_enter_op(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	if (!gl2_dma_full_active_ro(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return GL2_PT_ERR_INVAL;
	if (gl2_pt_cpu_is_parked_sleep(&pt->cpus[cpu_id]))
		return GL2_PT_ERR_PERM;
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_on_mutation(pt);
	return GL2_PT_OK;
}
#endif

static __attribute__((noinline)) void gl2_dma_spin_take(uint32_t *lk, uint32_t cpu_id)
{
	uint32_t token = cpu_id + 1U;

	for (;;) {
		uint32_t expected = 0;

		if (__atomic_compare_exchange_n(lk, &expected, token,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
			return;
		gl2_dma_cpu_relax();
	}
}
#define gl2_dma_lock_acquire(pt, cpu_id)     gl2_dma_spin_take(&(pt)->dma.lock, (cpu_id))
#define gl2_dma_reg_lock_acquire(pt, cpu_id) gl2_dma_spin_take(&(pt)->dma.reg_lock, (cpu_id))

GL2_DMA_CAVE3 void gl2_dma_lock_release(struct gl2_pt_state *pt)
{
	__atomic_store_n(&pt->dma.lock, 0U, __ATOMIC_RELEASE);
}

GL2_DMA_CAVE1 void gl2_dma_reg_lock_release(struct gl2_pt_state *pt)
{
	__atomic_store_n(&pt->dma.reg_lock, 0U, __ATOMIC_RELEASE);
}

GL2_DMA_NOINLINE int64_t gl2_dma_unlock_ret(struct gl2_pt_state *pt, int64_t rc)
{
	gl2_dma_lock_release(pt);
	return rc;
}

GL2_DMA_NOINLINE int64_t gl2_dma_reg_unlock_ret(struct gl2_pt_state *pt, int64_t rc)
{
	gl2_dma_lock_release(pt);
	gl2_dma_reg_lock_release(pt);
	return rc;
}

GL2_UNITY_HELPER void gl2_pt_dma_abort_cleanup(struct gl2_pt_state *pt, uint32_t cpu_id)
{
#ifndef GL2_PTMON_UNITY
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || cpu_id >= GL2_PT_MAX_CPUS)
		return;
#endif
	if (__atomic_load_n(&pt->dma.lock, __ATOMIC_RELAXED) == cpu_id + 1U)
		gl2_dma_lock_release(pt);
	if (__atomic_load_n(&pt->dma.reg_lock, __ATOMIC_RELAXED) == cpu_id + 1U)
		gl2_dma_reg_lock_release(pt);
	if (__atomic_load_n(&pt->dma.sep_lock, __ATOMIC_RELAXED) == cpu_id + 1U)
		__atomic_store_n(&pt->dma.sep_lock, 0U, __ATOMIC_RELEASE);
}

/* Lock-free MMIO overlap check for Stage-1 and Stage-2 leaf validators */
GL2_UNITY_HELPER bool gl2_pt_dma_mmio_overlaps(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size)
{
#ifndef GL2_PTMON_UNITY
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return false;
#endif
	if (size == 0)
		return false;

	uint32_t cnt = __atomic_load_n(&pt->dma.mmio_count, __ATOMIC_ACQUIRE);

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];
		uint16_t st = __atomic_load_n(&r->state, __ATOMIC_ACQUIRE);

		if (r->kind == GL2_PT_DMA_MMIO_KIND_NONE ||
		    (st & GL2_DMA_MMIO_S_UNMEDIATED))
			continue;
		if (gl2_dma_ranges_overlap(pa, size, r->pa_base, r->size))
			return true;
	}
	return false;
}

GL2_UNITY_HELPER bool gl2_pt_dma_sep_mbox_overlaps(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size)
{
#ifndef GL2_PTMON_UNITY
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return false;
#endif
	if (size == 0ULL || !(pt->dma.sep_flags & GL2_SEP_F_MBOX_PRESENT) ||
	    pt->dma.sep_mbox_pa == 0ULL)
		return false;
	return gl2_dma_ranges_overlap(pa, size, pt->dma.sep_mbox_pa, GL2_PT_PAGE_SIZE);
}

GL2_UNITY_HELPER bool gl2_pt_dma_is_gpu_fw_mem(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size)
{
#ifndef GL2_PTMON_UNITY
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return false;
#endif
	if (size == 0ULL)
		return false;
	uint32_t cnt = pt->dma.uat.fw_mem_count;

	if (cnt == 0U)
		return false;
	if (cnt > GL2_PT_MAX_DMA_UAT_FW_MEM)
		cnt = GL2_PT_MAX_DMA_UAT_FW_MEM;
	for (uint32_t i = 0; i < cnt; i++) {
		if (gl2_dma_ranges_overlap(pa, size, pt->dma.uat.fw_mem[i].pa_base,
					   pt->dma.uat.fw_mem[i].size))
			return true;
	}
	return false;
}

/*
 * Diagnostic only: why a retype of the frame at @pa is refused as busy.
 * Read without dma.lock, so the queue bits are a best-effort snapshot.
 */
GL2_UNITY_HELPER uint64_t gl2_pt_dma_busy_cause(const struct gl2_pt_state *pt, uint64_t pa)
{
#ifndef GL2_PTMON_UNITY
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return 0ULL;
#endif
	if (!gl2_dma_pa_in_ram(pt, pa))
		return 0ULL;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, pa);
	uint64_t fr = __atomic_load_n(&gl2_dma_frames((struct gl2_pt_state *)pt)[pfn],
				      __ATOMIC_RELAXED);
	uint64_t ref = gl2_fr_ref_cnt(fr);
	uint64_t cause = (ref > 0xFFFFULL ? 0xFFFFULL : ref) |
			 ((uint64_t)(gl2_fr_type(fr) & 0xFFU) << 16);

	if (gl2_pt_dma_sart_overlaps(pt, pa, GL2_PT_PAGE_SIZE))
		cause |= GL2_PT_BUSY_CAUSE_SART;
	if (gl2_pt_dma_is_gpu_fw_mem(pt, pa, GL2_PT_PAGE_SIZE))
		cause |= GL2_PT_BUSY_CAUSE_GPU_FW_MEM;

	uint32_t ucnt = pt->dma.uat.tlbi_pin_count;

	if (ucnt > GL2_PT_UAT_MAX_TLBI_PINS)
		ucnt = GL2_PT_UAT_MAX_TLBI_PINS;
	for (uint32_t i = 0; i < ucnt; i++) {
		uint32_t e = pt->dma.uat.tlbi_pins[i];

		if (!(e & GL2_UAT_TLBI_PIN_AUX) &&
		    (uint64_t)(e & GL2_UAT_TLBI_PIN_PFN_MASK) == pfn) {
			cause |= GL2_PT_BUSY_CAUSE_GPU_QUEUED;
			break;
		}
	}

	uint32_t dcnt = pt->dma.tlbi_pin_count;

	if (dcnt > GL2_PT_MAX_DMA_TLBI_PINS)
		dcnt = GL2_PT_MAX_DMA_TLBI_PINS;
	for (uint32_t i = 0; i < dcnt; i++) {
		const struct gl2_pt_dma_tlbi_pin *pin = &pt->dma.tlbi_pins[i];
		uint64_t start = (uint64_t)(pin->pfn_and_kind & GL2_TLBI_PIN_PFN_MASK);

		if (!(pin->pfn_and_kind & (GL2_TLBI_PIN_AUX | GL2_TLBI_PIN_DART_PT)) &&
		    pfn >= start && pfn - start < (uint64_t)pin->count) {
			cause |= GL2_PT_BUSY_CAUSE_DART_QUEUED;
			break;
		}
	}
	cause |= (uint64_t)(ucnt & 0xFFFFU) << 32;
	cause |= (uint64_t)(dcnt & 0xFFFFU) << 48;
	return cause;
}

static bool gl2_pt_dma_gpu_fw_mem_contains(const struct gl2_pt_dma_uat_state *u, uint64_t pa)
{
	uint32_t cnt = u->fw_mem_count;

	if (cnt > GL2_PT_MAX_DMA_UAT_FW_MEM)
		cnt = GL2_PT_MAX_DMA_UAT_FW_MEM;
	for (uint32_t i = 0; i < cnt; i++) {
		uint64_t base = u->fw_mem[i].pa_base;
		uint64_t esz = u->fw_mem[i].size;

		if (pa >= base && (pa - base) <= esz &&
		    GL2_PT_PAGE_SIZE <= esz - (pa - base))
			return true;
	}
	return false;
}

GL2_UNITY_HELPER bool gl2_pt_dma_sart_overlaps(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size)
{
#ifndef GL2_PTMON_UNITY
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return false;
#endif
	if (size == 0 || __atomic_load_n(&pt->dma.sart_pin_count, __ATOMIC_ACQUIRE) == 0U)
		return false;

	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		const struct gl2_pt_dma_sart_pin *p = &pt->dma.sart_pins[i];

		if (!(__atomic_load_n(&p->flags, __ATOMIC_ACQUIRE) & GL2_SART_PIN_ACTIVE))
			continue;
		if (gl2_dma_ranges_overlap(pa, size, p->pa_start, p->size))
			return true;
	}
	return false;
}

static __attribute__((noinline)) uint64_t
gl2_dma_load_fr_unlocked(const uint64_t *frames, uint64_t pfn)
{
	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (!(cur & GL2_FR_TYPE_LOCK))
			return cur;
		gl2_dma_cpu_relax();
	}
}

GL2_DMA_NOINLINE uint64_t gl2_dma_lock_type_frame(struct gl2_pt_state *pt, uint64_t pfn)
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

#ifdef GL2_PTMON_UNITY
#define gl2_dma_unlock_type_frame gl2_pt_unlock_type_frame
#else
static inline void gl2_dma_unlock_type_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	__atomic_fetch_and(&gl2_dma_frames(pt)[pfn], ~GL2_FR_TYPE_LOCK, __ATOMIC_RELEASE);
}
#endif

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

#ifdef GL2_PTMON_UNITY
#define gl2_dma_release_frame_ref gl2_pt_release_frame_ref
#else
static __attribute__((noinline)) void gl2_dma_release_frame_ref(struct gl2_pt_state *pt, uint64_t pfn)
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
#endif

static __attribute__((noinline)) int
gl2_dma_pin_aux_ex(struct gl2_pt_state *pt, uint64_t pfn,
		   uint32_t kind, uint32_t arg)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = gl2_dma_load_fr_unlocked(frames, pfn);
		uint32_t aux = gl2_fr_aux_cnt(cur);

		if (gl2_fr_type(cur) != kind)
			return GL2_PT_ERR_ACCES;
		if (kind == GL2_PT_FRAME_NVMMU_TCB) {
			if (gl2_fr_is_frozen(cur) || gl2_fr_is_nvmmu_prp(cur))
				return GL2_PT_ERR_ACCES;
			if (aux != 0U)
				return GL2_PT_ERR_BUSY;
		} else {
			uint32_t req_lvl = arg >> 1;

			if (!gl2_fr_is_root(cur) ||
			    (req_lvl != 0U && gl2_fr_level(cur) != req_lvl) ||
			    (kind == GL2_PT_FRAME_DART_PT &&
			     gl2_fr_is_dart2(cur) != ((arg & 1U) != 0U)))
				return GL2_PT_ERR_ACCES;
		}
		if (aux >= (uint32_t)GL2_FR_AUX_MAX)
			return GL2_PT_ERR_OVERFLOW;

		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(aux + 1U)) << GL2_FR_AUX_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}
#define gl2_dma_pin_dart_root(pt, pfn, expect_dart2, req_level) \
	gl2_dma_pin_aux_ex((pt), (pfn), GL2_PT_FRAME_DART_PT, \
			   ((uint32_t)(req_level) << 1) | ((expect_dart2) ? 1U : 0U))

static __attribute__((noinline)) void
gl2_dma_unpin_aux_ex(struct gl2_pt_state *pt, uint64_t pfn, bool is_uat)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = gl2_dma_load_fr_unlocked(frames, pfn);
		uint32_t aux = gl2_fr_aux_cnt(cur);

		if (aux == 0U)
			return;
		if (is_uat && (gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT ||
			       (gl2_fr_is_uat_reserved(cur) && aux <= 1U)))
			return;
		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(aux - 1U)) << GL2_FR_AUX_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL,
						__ATOMIC_RELAXED))
			return;
	}
}
#define gl2_dma_unpin_dart_root(pt, pfn) gl2_dma_unpin_aux_ex((pt), (pfn), false)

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

static inline __attribute__((always_inline)) int64_t
gl2_dma_child_dart_pt_parent(uint64_t fr)
{
	uint32_t ref = (uint32_t)gl2_fr_ref_cnt(fr);

	if ((ref & 1U) == 0U)
		return -1;
	return (int64_t)(((uint64_t)(ref >> 1)) |
			 (((uint64_t)(gl2_fr_aux_cnt(fr) & 3U)) << 24));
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

static __attribute__((noinline)) bool
gl2_dma_overlaps_protected(const struct gl2_pt_state *pt, uint64_t pa,
			   uint64_t size, bool check_ram)
{
	if (check_ram &&
	    gl2_dma_ranges_overlap(pa, size, pt->boot.ram_base, pt->boot.ram_size))
		return true;
#ifdef GL2_PTMON_UNITY
	return gl2_pt_overlaps_mon_carveouts(pt, pa, size);
#else
	return gl2_dma_ranges_overlap(pa, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	       gl2_dma_ranges_overlap(pa, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	       gl2_dma_ranges_overlap(pa, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size);
#endif
}

static void gl2_dma_reap_one_pwrgated_usb_locked(struct gl2_pt_state *pt, uint32_t m);
static inline void gl2_dma_reap_pwrgated_usb_locked(struct gl2_pt_state *pt);

static bool gl2_dma_table_need_pins_locked(struct gl2_pt_state *pt,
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

			uint64_t usb_checked[2] = { 0ULL, 0ULL };

			DMA_NOUNROLL
			for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
				uint64_t entry = pt->dma.ttbr_pins[s];

				if (!(entry & GL2_TTBR_PIN_USED) ||
				    (entry >> GL2_TTBR_PIN_PFN_SHIFT) != cur_pfn)
					continue;
				uint32_t m = (uint32_t)((entry & GL2_TTBR_PIN_IDX_MASK) >>
							GL2_TTBR_PIN_IDX_SHIFT);
				if (m < GL2_PT_MAX_DMA_MMIO &&
				    gl2_usb_pd_tracked(&pt->dma.usb_pd[m]) &&
				    !(usb_checked[m >> 6] & (1ULL << (m & 63U)))) {
					usb_checked[m >> 6] |= (1ULL << (m & 63U));
					gl2_dma_reap_one_pwrgated_usb_locked(pt, m);
				}
			}
			if (gl2_fr_aux_cnt(__atomic_load_n(&frames[cur_pfn],
							   __ATOMIC_ACQUIRE)) == 0U)
				return false;

			bool any = false;

			DMA_NOUNROLL
			for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
				uint64_t entry = pt->dma.ttbr_pins[s];

				if (!(entry & GL2_TTBR_PIN_USED))
					continue;
				if ((entry >> GL2_TTBR_PIN_PFN_SHIFT) == cur_pfn) {
					need_pins[s >> 6] |= (1ULL << (s & 63U));
					any = true;
				}
			}
			/*
			 * Also include roots awaiting IOTLB drain in tlbi_pins[]
			 * (covers TTBR replacement and ZOMBIE slot reuse).
			 */
			if (cur_pfn <= GL2_TLBI_PIN_PFN_MASK) {
				uint32_t want = ((uint32_t)cur_pfn) | GL2_TLBI_PIN_AUX;

				for (uint32_t i = 0; i < pt->dma.tlbi_pin_count; i++) {
					const struct gl2_pt_dma_tlbi_pin *pin =
						&pt->dma.tlbi_pins[i];

					if (pin->pfn_and_kind != want)
						continue;
					for (uint32_t w = 0; w < 4U; w++)
						need_pins[w] |= pin->need_pins[w];
					any = true;
				}
			}
			return any;
		}
		int64_t par = gl2_dma_child_dart_pt_parent(fr);

		if (par < 0)
			return false;
		cur_pfn = (uint64_t)par;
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

GL2_UNITY_HELPER void gl2_dma_release_tlbi_pin_range(struct gl2_pt_state *pt,
						     uint32_t pfn_and_kind,
						     uint16_t count)
{
	uint32_t kind = pfn_and_kind & ~GL2_TLBI_PIN_PFN_MASK;
	uint32_t start = pfn_and_kind & GL2_TLBI_PIN_PFN_MASK;
	uint32_t n = (count == 0U) ? 1U : (uint32_t)count;

	for (uint32_t k = 0U; k < n; k++)
		gl2_dma_release_tlbi_pin(pt, (start + k) | kind);
}

static void gl2_dma_need_pins_mmio_mask(const struct gl2_pt_state *pt,
					const uint64_t need_pins[4],
					uint64_t mmio_mask[2])
{
	mmio_mask[0] = 0ULL;
	mmio_mask[1] = 0ULL;
	DMA_NOUNROLL
	for (uint32_t w = 0; w < 4U; w++) {
		uint64_t bits = need_pins[w];

		while (bits) {
			uint32_t b = (uint32_t)__builtin_ctzll(bits);
			uint32_t s = (w << 6) | b;
			uint32_t m = (uint32_t)((pt->dma.ttbr_pins[s] & GL2_TTBR_PIN_IDX_MASK) >>
						GL2_TTBR_PIN_IDX_SHIFT);
			if (m < GL2_PT_MAX_DMA_MMIO)
				mmio_mask[m >> 6] |= (1ULL << (m & 63U));
			bits &= bits - 1ULL;
		}
	}
}

static bool gl2_dma_tlbi_can_queue_locked(const struct gl2_pt_state *pt,
					  const uint64_t need_pins[4],
					  uint32_t need_slots)
{
	if (pt->dma.tlbi_pin_count > GL2_PT_MAX_DMA_TLBI_PINS ||
	    need_slots > GL2_PT_MAX_DMA_TLBI_PINS - pt->dma.tlbi_pin_count)
		return false;

	uint64_t mmio_mask[2];

	gl2_dma_need_pins_mmio_mask(pt, need_pins, mmio_mask);
	DMA_NOUNROLL
	for (uint32_t w = 0; w < 2U; w++) {
		uint64_t bits = mmio_mask[w];

		while (bits) {
			uint32_t b = (uint32_t)__builtin_ctzll(bits);
			uint32_t m = (w << 6) | b;

			if (pt->dma.mmio[m].tlbi_pending > GL2_PT_MAX_DMA_TLBI_PINS_PER_DART ||
			    need_slots > GL2_PT_MAX_DMA_TLBI_PINS_PER_DART -
					 pt->dma.mmio[m].tlbi_pending)
				return false;
			bits &= bits - 1ULL;
		}
	}
	return true;
}

static void gl2_dma_recompute_tlbi_pending_locked(struct gl2_pt_state *pt)
{
	uint32_t cnt = pt->dma.mmio_count;

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t m = 0; m < cnt; m++)
		pt->dma.mmio[m].tlbi_pending = 0U;

	for (uint32_t i = 0; i < pt->dma.tlbi_pin_count; i++) {
		uint64_t mmio_mask[2];

		gl2_dma_need_pins_mmio_mask(pt, pt->dma.tlbi_pins[i].need_pins, mmio_mask);
		mmio_mask[0] |= pt->dma.tlbi_pins[i].need_ctc[0];
		mmio_mask[1] |= pt->dma.tlbi_pins[i].need_ctc[1];
		DMA_NOUNROLL
		for (uint32_t w = 0; w < 2U; w++) {
			uint64_t bits = mmio_mask[w];

			while (bits) {
				uint32_t b = (uint32_t)__builtin_ctzll(bits);
				uint32_t m = (w << 6) | b;

				if (m < cnt)
					pt->dma.mmio[m].tlbi_pending++;
				bits &= bits - 1ULL;
			}
		}
	}
}

static void gl2_dma_queue_tlbi_pin_range_locked(struct gl2_pt_state *pt,
						uint32_t pfn_and_kind,
						uint16_t count,
						const uint64_t need_pins[4])
{
	if (count == 0U)
		return;

	bool is_non_leaf = (pfn_and_kind & (GL2_TLBI_PIN_DART_PT | GL2_TLBI_PIN_AUX)) != 0U;
	uint64_t need_ctc[2] = { 0ULL, 0ULL };
	uint64_t mmio_mask[2];

	gl2_dma_need_pins_mmio_mask(pt, need_pins, mmio_mask);
	if (is_non_leaf) {
		DMA_NOUNROLL
		for (uint32_t w = 0; w < 2U; w++) {
			uint64_t bits = mmio_mask[w];

			while (bits) {
				uint32_t b = (uint32_t)__builtin_ctzll(bits);
				uint32_t m = (w << 6) | b;

				if (m < pt->dma.mmio_count &&
				    (pt->dma.mmio[m].state & GL2_DMA_MMIO_S_HAS_CTC))
					need_ctc[w] |= (1ULL << b);
				bits &= bits - 1ULL;
			}
		}
	}

	uint32_t idx = pt->dma.tlbi_pin_count;

	/* Coalesce contiguous leaf runs onto the tail record when masks match */
	if (idx > 0U && !is_non_leaf) {
		struct gl2_pt_dma_tlbi_pin *tail = &pt->dma.tlbi_pins[idx - 1U];
		uint32_t tail_kind = tail->pfn_and_kind & ~GL2_TLBI_PIN_PFN_MASK;
		uint32_t tail_start = tail->pfn_and_kind & GL2_TLBI_PIN_PFN_MASK;
		uint32_t start = pfn_and_kind & GL2_TLBI_PIN_PFN_MASK;
		uint32_t tail_cnt = (tail->count == 0U) ? 1U : (uint32_t)tail->count;

		if (tail_kind == 0U &&
		    tail->seq == pt->dma.tlbi_seq &&
		    tail_start + tail_cnt == start &&
		    tail_cnt + (uint32_t)count <= UINT16_MAX &&
		    tail->need_pins[0] == need_pins[0] &&
		    tail->need_pins[1] == need_pins[1] &&
		    tail->need_pins[2] == need_pins[2] &&
		    tail->need_pins[3] == need_pins[3] &&
		    tail->need_ctc[0] == 0ULL &&
		    tail->need_ctc[1] == 0ULL) {
			tail->count = (uint16_t)(tail_cnt + (uint32_t)count);
			return;
		}
	}

	if (idx >= GL2_PT_MAX_DMA_TLBI_PINS)
		return;
	pt->dma.tlbi_pins[idx].pfn_and_kind = pfn_and_kind;
	pt->dma.tlbi_pins[idx].count = count;
	pt->dma.tlbi_pins[idx].pad = 0U;
	pt->dma.tlbi_pins[idx].seq = pt->dma.tlbi_seq;
	pt->dma.tlbi_pins[idx].need_pins[0] = need_pins[0];
	pt->dma.tlbi_pins[idx].need_pins[1] = need_pins[1];
	pt->dma.tlbi_pins[idx].need_pins[2] = need_pins[2];
	pt->dma.tlbi_pins[idx].need_pins[3] = need_pins[3];
	pt->dma.tlbi_pins[idx].need_ctc[0] = need_ctc[0];
	pt->dma.tlbi_pins[idx].need_ctc[1] = need_ctc[1];
	pt->dma.tlbi_pin_count = idx + 1U;

	DMA_NOUNROLL
	for (uint32_t w = 0; w < 2U; w++) {
		uint64_t bits = mmio_mask[w];

		while (bits) {
			uint32_t b = (uint32_t)__builtin_ctzll(bits);
			uint32_t m = (w << 6) | b;

			if (m < pt->dma.mmio_count)
				pt->dma.mmio[m].tlbi_pending++;
			bits &= bits - 1ULL;
		}
	}
}

static void gl2_dma_queue_tlbi_pin_locked(struct gl2_pt_state *pt,
					  uint32_t pfn_and_kind,
					  const uint64_t need_pins[4])
{
	gl2_dma_queue_tlbi_pin_range_locked(pt, pfn_and_kind, 1U, need_pins);
}

static __attribute__((noinline)) void
gl2_dma_tlbi_step_or_drop_locked(struct gl2_pt_state *pt, uint32_t *i_io)
{
	uint32_t i = *i_io;
	struct gl2_pt_dma_tlbi_pin *pin = &pt->dma.tlbi_pins[i];

	if ((pin->need_pins[0] | pin->need_pins[1] |
	     pin->need_pins[2] | pin->need_pins[3] |
	     pin->need_ctc[0] | pin->need_ctc[1]) != 0ULL) {
		*i_io = i + 1U;
		return;
	}
	uint32_t pfn_and_kind = pin->pfn_and_kind;
	uint16_t pcount = pin->count;
	uint32_t last = pt->dma.tlbi_pin_count - 1U;

	if (i != last)
		pt->dma.tlbi_pins[i] = pt->dma.tlbi_pins[last];
	gl2_sep_zero(&pt->dma.tlbi_pins[last], sizeof(pt->dma.tlbi_pins[last]));
	pt->dma.tlbi_pin_count = last;
	gl2_dma_release_tlbi_pin_range(pt, pfn_and_kind, pcount);
}

static void gl2_dma_drain_tlbi_locked(struct gl2_pt_state *pt,
				      uint32_t mmio_idx,
				      bool all_sids,
				      bool use_sid_mask,
				      uint64_t sid_mask,
				      uint32_t single_sid,
				      bool ctc_only,
				      uint64_t max_seq)
{
	if (pt->dma.tlbi_pin_count == 0U ||
	    mmio_idx >= GL2_PT_MAX_DMA_MMIO ||
	    pt->dma.mmio[mmio_idx].tlbi_pending == 0U)
		return;

	uint64_t clear_mask[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

	if (!ctc_only) {
		DMA_NOUNROLL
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
				const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];
				bool sid_is_remap_tgt = (sid < 64U) &&
							((r->remap_targets & (1ULL << sid)) != 0ULL);

				if (use_sid_mask) {
					bool is_usb4 = (r->flags & GL2_PT_DART_MMIO_F_T8020_USB4) != 0;
					uint64_t full_mask = is_usb4 ? ~0ULL : 0xFFFFULL;

					if (sid_is_remap_tgt) {
						if ((sid_mask & full_mask) == full_mask)
							clear_mask[s >> 6] |= (1ULL << (s & 63U));
					} else if (sid < 64U && (sid_mask & (1ULL << sid))) {
						clear_mask[s >> 6] |= (1ULL << (s & 63U));
					}
				} else if (sid == single_sid && !sid_is_remap_tgt) {
					clear_mask[s >> 6] |= (1ULL << (s & 63U));
				}
			}
		}

		if ((clear_mask[0] | clear_mask[1] | clear_mask[2] | clear_mask[3]) == 0ULL)
			return;
	}

	uint64_t ctc_bit = 1ULL << (mmio_idx & 63U);
	uint32_t ctc_word = mmio_idx >> 6;
	uint32_t i = 0U;

	while (i < pt->dma.tlbi_pin_count) {
		struct gl2_pt_dma_tlbi_pin *pin = &pt->dma.tlbi_pins[i];

		if (pin->seq > max_seq) {
			i++;
			continue;
		}
		if (ctc_only) {
			pin->need_ctc[ctc_word] &= ~ctc_bit;
		} else {
			pin->need_pins[0] &= ~clear_mask[0];
			pin->need_pins[1] &= ~clear_mask[1];
			pin->need_pins[2] &= ~clear_mask[2];
			pin->need_pins[3] &= ~clear_mask[3];
		}
		gl2_dma_tlbi_step_or_drop_locked(pt, &i);
	}

	/* Reclaim any ZOMBIE TTBR slots no longer referenced by pending TLBI pins */
	uint64_t still_used[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

	DMA_NOUNROLL
	for (uint32_t j = 0; j < pt->dma.tlbi_pin_count; j++) {
		still_used[0] |= pt->dma.tlbi_pins[j].need_pins[0];
		still_used[1] |= pt->dma.tlbi_pins[j].need_pins[1];
		still_used[2] |= pt->dma.tlbi_pins[j].need_pins[2];
		still_used[3] |= pt->dma.tlbi_pins[j].need_pins[3];
	}
	DMA_NOUNROLL
	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t entry = pt->dma.ttbr_pins[s];

		if ((entry & GL2_TTBR_PIN_ZOMBIE) &&
		    !(still_used[s >> 6] & (1ULL << (s & 63U))))
			pt->dma.ttbr_pins[s] = 0ULL;
	}
	gl2_dma_recompute_tlbi_pending_locked(pt);
}

/* --- GL2_PT_FRAME_DART_PT ownership transitions --- */

static __attribute__((noinline)) int64_t
gl2_dma_promote_zero_ordinary(struct gl2_pt_state *pt,
			      struct gl2_pt_cpu_state *cpu,
			      uint64_t page_pa, uint32_t target_type,
			      uint64_t next_fr, int64_t ovl_err,
			      bool clean_poc)
{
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
		return (cur_type == target_type || gl2_fr_is_pt_type(cur_type)) ?
		       GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
	}
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	if (gl2_fr_ref_cnt(cur) != 0ULL) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_BUSY;
	}
	if (gl2_fr_is_frozen(cur) ||
	    gl2_pt_dma_sart_overlaps(pt, page_pa, GL2_PT_PAGE_SIZE) ||
	    gl2_pt_dma_is_gpu_fw_mem(pt, page_pa, GL2_PT_PAGE_SIZE)) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return ovl_err;
	}

	gl2_dma_tlbi_all(pt);

	const uint64_t *words = (const uint64_t *)gl2_dma_pa_to_va(pt, page_pa);

#ifdef GL2_PTMON_UNITY
	if (!ftpm_is_all_zero((const uint8_t *)words, GL2_PT_PAGE_SIZE)) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}
#else
	for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
		if (words[i] != 0ULL) {
			gl2_dma_unlock_type_frame(pt, pfn);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_INVAL;
		}
	}
#endif

	if (clean_poc)
		gl2_dma_clean_poc(words, GL2_PT_PAGE_SIZE);

	__atomic_store_n(&frames[pfn], next_fr, __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_retype_to_dart_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t page_pa, uint64_t pt_level,
				     uint64_t pt_flags)
{
	const uint64_t valid_flags = GL2_PT_RETYPE_IS_ROOT | GL2_PT_RETYPE_DART2;
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	struct gl2_pt_cpu_state *cpu = &pt->cpus[cpu_id];
	/* DART levels: 1=4-level root, 2=3-level root / 4-level mid, 3=leaf table */
	if (pt_level < 1U || pt_level > 3U)
		return GL2_PT_ERR_INVAL;
	if ((pt_flags & ~valid_flags) != 0)
		return GL2_PT_ERR_INVAL;

	bool is_root = (pt_flags & GL2_PT_RETYPE_IS_ROOT) != 0;
	bool is_dart2 = (pt_flags & GL2_PT_RETYPE_DART2) != 0;

	if (is_root && pt_level == 3U)
		return GL2_PT_ERR_INVAL;
	/* DART1 (T8020/T8103) is strictly 3-level (levels 2 and 3 only) */
	if (!is_dart2 && pt_level == 1U)
		return GL2_PT_ERR_INVAL;

	uint64_t next = gl2_fr_make(GL2_PT_FRAME_DART_PT, (uint32_t)pt_level,
				    is_dart2 ? 1U : 0U, is_root, 0U, 0U, 0U);

	return gl2_dma_promote_zero_ordinary(pt, cpu, page_pa,
					     GL2_PT_FRAME_DART_PT, next,
					     GL2_PT_ERR_BUSY, true);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_retype_from_dart_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t page_pa)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	struct gl2_pt_cpu_state *cpu = &pt->cpus[cpu_id];

	if ((page_pa & GL2_PT_PAGE_MASK) != 0)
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
	    gl2_fr_aux_cnt(cur) != 0) {
		gl2_dma_unlock_dart_pt_for_retype(pt, pfn);
		cpu->held_lock_count = 0;
		gl2_dma_lock_acquire(pt, cpu_id);
		gl2_dma_reap_pwrgated_usb_locked(pt);
		gl2_dma_lock_release(pt);
		rc = gl2_dma_lock_dart_pt_for_retype(pt, pfn, &cur);
		if (rc != GL2_PT_OK)
			return rc;
		cpu->held_pfns[0] = pfn;
		cpu->held_lock_bits = GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK;
		cpu->held_lock_count = 1U;
	}

	if (gl2_fr_ref_cnt(cur) != 0 ||
	    gl2_fr_aux_cnt(cur) != 0 ||
	    gl2_fr_valid_cnt(cur) != 0) {
		gl2_dma_unlock_dart_pt_for_retype(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_BUSY;
	}

	/*
	 * No kernel-wide TLBI is needed on demotion (DART_PT -> ORDINARY):
	 * the frame only becomes more permissive, its Stage-1 linear mapping
	 * remains RO until the kernel explicitly restores RW, and all
	 * DART-side caches were already drained before ref/aux reached zero.
	 */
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

static bool gl2_dma_leaf_mmio_allowed(const struct gl2_pt_state *pt,
				      uint64_t pa, uint64_t size)
{
	uint32_t cnt = pt->dma.leaf_mmio_count;

	if (cnt > GL2_PT_MAX_DMA_LEAF_MMIO)
		cnt = GL2_PT_MAX_DMA_LEAF_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		uint64_t base = pt->dma.leaf_mmio[i].pa_base;
		uint64_t esz = pt->dma.leaf_mmio[i].size;

		if (pa >= base && (pa - base) <= esz && size <= esz - (pa - base))
			return true;
	}
	return false;
}

GL2_DMA_NOINLINE bool gl2_dma_is_sep_hw_in_pa(const struct gl2_pt_state *pt,
					      uint64_t pa, uint32_t *slot_out)
{
	if (!(pt->dma.sep_flags & GL2_SEP_F_SKS_OOL_LIVE) ||
	    pt->dma.sep_sks_hw_in_pa == 0ULL)
		return false;
	if (pa == pt->dma.sep_sks_hw_in_pa) {
		if (slot_out)
			*slot_out = 0U;
		return true;
	}
	if (pa == pt->dma.sep_sks_hw_in_pa + GL2_PT_PAGE_SIZE) {
		if (slot_out)
			*slot_out = 1U;
		return true;
	}
	return false;
}

static inline uint64_t gl2_dart_pte_sep_ro_bit(bool is_dart2)
{
	return is_dart2 ? (1ULL << 2) : (1ULL << 7);
}

static inline bool gl2_dart_pte_is_sep_ro(uint64_t pte, bool is_dart2)
{
	return (pte & gl2_dart_pte_sep_ro_bit(is_dart2)) != 0ULL;
}

static inline bool gl2_sep_sks_l3_ok(const struct gl2_pt_state *pt)
{
	return (pt->dma.sep_sks_in_iova & GL2_PT_PAGE_MASK) == 0ULL &&
	       ((pt->dma.sep_sks_in_iova >> 14) & 0x7FFU) <=
	       (GL2_PT_ENTRIES_PER_PAGE - 2U);
}

static GL2_CLANG_SINGLE bool
gl2_dma_l3_has_sep_hw_in(const struct gl2_pt_state *pt,
			 uint64_t l3_pa, bool is_dart2)
{
	const uint64_t *l3 = (const uint64_t *)gl2_dma_pa_to_va(pt, l3_pa);
	uint32_t idx = (uint32_t)((pt->dma.sep_sks_in_iova >> 14) & 0x7FFU);

	if (!gl2_sep_sks_l3_ok(pt))
		return false;
	for (uint32_t k = 0U; k < 2U; k++) {
		uint64_t pte = __atomic_load_n(&l3[idx + k], __ATOMIC_ACQUIRE);

		if ((pte & GL2_DART_PTE_VALID) &&
		    gl2_dma_is_sep_hw_in_pa(pt, gl2_dart_pte_to_pa(pte, is_dart2), NULL))
			return true;
	}
	return false;
}

static uint64_t gl2_dma_sep_sim_pte(const struct gl2_pt_state *pt, uint64_t tbl_pa,
				    uint32_t idx, uint64_t edit_pa, uint32_t edit_idx,
				    uint32_t edit_cnt, uint64_t first_pte,
				    uint64_t pa_step, bool is_dart2)
{
	if (edit_cnt != 0U && tbl_pa == edit_pa && idx >= edit_idx &&
	    idx - edit_idx < edit_cnt) {
		if (!(first_pte & GL2_DART_PTE_VALID))
			return 0ULL;
		uint64_t bpa = gl2_dart_pte_to_pa(first_pte, is_dart2) +
			       (uint64_t)(idx - edit_idx) * pa_step;
		uint64_t spte = gl2_dart_pte_with_pa(first_pte, bpa, is_dart2);

		if (gl2_dma_is_sep_hw_in_pa(pt, bpa, NULL))
			spte |= gl2_dart_pte_sep_ro_bit(is_dart2);
		return spte;
	}
	return __atomic_load_n(&((const uint64_t *)gl2_dma_pa_to_va(pt, tbl_pa))[idx],
			       __ATOMIC_ACQUIRE);
}

static __attribute__((noinline)) bool
gl2_dma_sep_root_ok_sim(const struct gl2_pt_state *pt, uint32_t mmio_idx,
			uint64_t reg_off, uint64_t root_pfn,
			uint32_t root_lvl, bool is_dart2,
			uint64_t edit_pa, uint32_t edit_idx, uint32_t edit_cnt,
			uint64_t first_pte, uint64_t pa_step)
{
	if (!(pt->dma.sep_flags & GL2_SEP_F_SKS_OOL_LIVE) ||
	    pt->dma.sep_sks_hw_in_pa == 0ULL || mmio_idx >= pt->dma.mmio_count)
		return true;
	const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];
	bool is_sep = (pt->dma.sep_dart_pa != 0ULL) &&
		      (r->pa_base == pt->dma.sep_dart_pa);
	bool sep_slot = is_sep;
	uint64_t iova = pt->dma.sep_sks_in_iova;
	uint32_t top = (uint32_t)((iova >> 36) & 0x3FU);
	uint32_t l2_idx = (uint32_t)((iova >> 25) & 0x7FFU);
	uint32_t l3_idx = (uint32_t)((iova >> 14) & 0x7FFU);

	if (root_pfn >= pt->boot.frame_count || !gl2_sep_sks_l3_ok(pt))
		return false;
	if (root_lvl == 0U)
		root_lvl = gl2_fr_level(__atomic_load_n(&gl2_dma_frames(pt)[root_pfn],
							__ATOMIC_ACQUIRE));

	uint64_t l2_pa = gl2_dma_pfn_to_pa(pt, root_pfn);

	if (root_lvl == 1U) {
		uint64_t l1e = gl2_dma_sep_sim_pte(pt, l2_pa, top, edit_pa, edit_idx,
						   edit_cnt, first_pte, pa_step, is_dart2);
		if (!(l1e & GL2_DART_PTE_VALID))
			return true;
		l2_pa = gl2_dart_pte_to_pa(l1e, is_dart2);
		if (!gl2_dma_pa_in_ram(pt, l2_pa))
			return false;
	} else if (root_lvl == 2U) {
		if (!(r->flags & GL2_PT_DART_MMIO_F_T8110)) {
			uint32_t ttbr_idx = 0U;
			uint64_t base = (r->flags & GL2_PT_DART_MMIO_F_T8020_USB4) ?
					GL2_DART1_USB4_TTBR_BASE : GL2_DART1_TTBR_BASE;
			if (reg_off >= base)
				ttbr_idx = (uint32_t)(((reg_off - base) >> 2) & 3U);
			if (ttbr_idx != (top & 3U))
				sep_slot = false;
		}
	} else {
		return false;
	}

	uint64_t l2e = gl2_dma_sep_sim_pte(pt, l2_pa, l2_idx, edit_pa, edit_idx,
					   edit_cnt, first_pte, pa_step, is_dart2);
	if (!(l2e & GL2_DART_PTE_VALID))
		return true;
	uint64_t l3_pa = gl2_dart_pte_to_pa(l2e, is_dart2);

	if (!gl2_dma_pa_in_ram(pt, l3_pa))
		return false;

	for (uint32_t k = 0U; k < 2U && l3_idx + k < GL2_PT_ENTRIES_PER_PAGE; k++) {
		uint64_t pte = gl2_dma_sep_sim_pte(pt, l3_pa, l3_idx + k, edit_pa,
						   edit_idx, edit_cnt, first_pte,
						   pa_step, is_dart2);
		if (!(pte & GL2_DART_PTE_VALID))
			continue;
		uint64_t tpa = gl2_dart_pte_to_pa(pte, is_dart2);

		if (sep_slot) {
			if (tpa != pt->dma.sep_sks_hw_in_pa + ((uint64_t)k << GL2_PT_PAGE_SHIFT) ||
			    !gl2_dart_pte_is_sep_ro(pte, is_dart2))
				return false;
		} else if (gl2_dma_is_sep_hw_in_pa(pt, tpa, NULL)) {
			return false;
		}
	}
	return true;
}

static inline bool
gl2_dma_sep_root_ok(const struct gl2_pt_state *pt, uint32_t mmio_idx,
		    uint64_t reg_off, uint64_t root_pfn,
		    uint32_t root_lvl, bool is_dart2)
{
	return gl2_dma_sep_root_ok_sim(pt, mmio_idx, reg_off, root_pfn, root_lvl,
				       is_dart2, 0ULL, 0U, 0U, 0ULL, 0ULL);
}

static GL2_CLANG_SINGLE bool
gl2_dma_sep_live_pins_ok_locked(const struct gl2_pt_state *pt,
				const uint64_t need_pins[4],
				uint64_t edit_pa, uint32_t edit_idx,
				uint32_t edit_cnt, uint64_t first_pte,
				uint64_t pa_step)
{
	const uint64_t *frames = gl2_dma_frames(pt);

#ifdef __clang__
#pragma clang loop unroll(disable)
#endif
	for (uint32_t w = 0U; w < 4U; w++) {
		uint64_t bits = need_pins[w];

		while (bits) {
			uint32_t s = (w << 6) | (uint32_t)__builtin_ctzll(bits);
			uint64_t e = pt->dma.ttbr_pins[s];

			bits &= bits - 1ULL;
			if (!(e & GL2_TTBR_PIN_USED) || (e & GL2_TTBR_PIN_ZOMBIE))
				continue;
			uint32_t midx = (uint32_t)((e & GL2_TTBR_PIN_IDX_MASK) >>
						   GL2_TTBR_PIN_IDX_SHIFT);
			uint64_t off = (e & GL2_TTBR_PIN_OFF_MASK) >> GL2_TTBR_PIN_OFF_SHIFT;
			uint64_t rpfn = e >> GL2_TTBR_PIN_PFN_SHIFT;
			uint64_t rfr = __atomic_load_n(&frames[rpfn], __ATOMIC_ACQUIRE);

			if (!gl2_dma_sep_root_ok_sim(pt, midx, off, rpfn,
						     gl2_fr_level(rfr),
						     gl2_fr_is_dart2(rfr),
						     edit_pa, edit_idx, edit_cnt,
						     first_pte, pa_step))
				return false;
		}
	}
	return true;
}

static inline bool
gl2_dma_l3_range_touches_sep(const struct gl2_pt_state *pt,
			     uint32_t start_idx, uint32_t count,
			     bool is_dart2, uint64_t first_pte, uint64_t pa_step)
{
	if (!(pt->dma.sep_flags & GL2_SEP_F_SKS_OOL_LIVE) ||
	    !(first_pte & GL2_DART_PTE_VALID))
		return false;
	uint32_t exp_l3 = (uint32_t)((pt->dma.sep_sks_in_iova >> 14) & 0x7FFU);

	if (start_idx <= exp_l3 + 1U && exp_l3 < start_idx + count)
		return true;
	uint64_t bpa = gl2_dart_pte_to_pa(first_pte, is_dart2);

	for (uint32_t i = 0; i < count; i++) {
		if (gl2_dma_is_sep_hw_in_pa(pt, bpa + (uint64_t)i * pa_step, NULL))
			return true;
	}
	return false;
}

static __attribute__((noinline)) int
gl2_dma_pin_ordinary_pfn(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = gl2_dma_load_fr_unlocked(frames, pfn);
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

GL2_DMA_NOINLINE bool
gl2_dma_sep_ancestors_ok(const struct gl2_pt_state *pt, uint64_t cur_pfn,
			 uint32_t cur_lvl, bool is_dart2)
{
	const uint64_t *frames = gl2_dma_frames(pt);
	uint64_t iova = pt->dma.sep_sks_in_iova;

#ifdef __clang__
#pragma clang loop unroll(disable)
#endif
	while (cur_lvl > 1U) {
		if (cur_pfn >= pt->boot.frame_count)
			return false;
		int64_t ppfn = gl2_dma_child_dart_pt_parent(
			__atomic_load_n(&frames[cur_pfn], __ATOMIC_ACQUIRE));

		if (ppfn < 0)
			return true;
		uint64_t par_pfn = (uint64_t)ppfn;

		if (par_pfn >= pt->boot.frame_count)
			return false;
		uint32_t req_idx = (cur_lvl == 3U) ?
				   (uint32_t)((iova >> 25) & 0x7FFU) :
				   (uint32_t)((iova >> 36) & 0x3FU);
		const uint64_t *par = (const uint64_t *)gl2_dma_pa_to_va(
			pt, gl2_dma_pfn_to_pa(pt, par_pfn));
		uint64_t pte = __atomic_load_n(&par[req_idx], __ATOMIC_ACQUIRE);

		if (!(pte & GL2_DART_PTE_VALID) ||
		    gl2_dart_pte_to_pa(pte, is_dart2) != gl2_dma_pfn_to_pa(pt, cur_pfn))
			return false;
		cur_pfn = par_pfn;
		cur_lvl--;
	}
	return true;
}

GL2_DMA_NOINLINE bool
gl2_dma_sep_l3_pa_ok(const struct gl2_pt_state *pt, uint32_t idx,
		     uint64_t tpa, bool *saw_sep)
{
	uint32_t sep_slot = 0U;

	if (!gl2_dma_is_sep_hw_in_pa(pt, tpa, &sep_slot))
		return true;
	if (saw_sep)
		*saw_sep = true;
	return gl2_sep_sks_l3_ok(pt) &&
	       idx == (uint32_t)((pt->dma.sep_sks_in_iova >> 14) & 0x7FFU) + sep_slot;
}

static GL2_CLANG_SINGLE bool
gl2_dma_sep_entry_ok_locked(const struct gl2_pt_state *pt,
			    uint64_t parent_pfn, uint32_t start_idx,
			    uint32_t count, uint32_t level,
			    bool is_dart2, uint64_t first_pte,
			    uint64_t pa_step)
{
	if (!(pt->dma.sep_flags & GL2_SEP_F_SKS_OOL_LIVE) ||
	    !(first_pte & GL2_DART_PTE_VALID))
		return true;

	uint64_t iova = pt->dma.sep_sks_in_iova;
	uint32_t top = (uint32_t)((iova >> 36) & 0x3FU);
	uint32_t l2_idx = (uint32_t)((iova >> 25) & 0x7FFU);
	uint64_t pa = gl2_dart_pte_to_pa(first_pte, is_dart2);

	bool check_anc = false;

	if (level == 3U) {
		for (uint32_t i = 0; i < count; i++) {
			if (!gl2_dma_sep_l3_pa_ok(pt, start_idx + i,
						  pa + (uint64_t)i * pa_step,
						  &check_anc))
				return false;
		}
	} else if (level == 1U || level == 2U) {
		if (level == 1U) {
			if (start_idx == top)
				return true;
			const uint64_t *l2 = (const uint64_t *)gl2_dma_pa_to_va(pt, pa);
			uint64_t l2e = __atomic_load_n(&l2[l2_idx], __ATOMIC_ACQUIRE);

			if (!(l2e & GL2_DART_PTE_VALID))
				return true;
			pa = gl2_dart_pte_to_pa(l2e, is_dart2);
			if (!gl2_dma_pa_in_ram(pt, pa))
				return true;
		}
		if (gl2_dma_l3_has_sep_hw_in(pt, pa, is_dart2)) {
			if (level == 1U || start_idx != l2_idx)
				return false;
			check_anc = true;
		}
	}
	return !check_anc ||
	       gl2_dma_sep_ancestors_ok(pt, parent_pfn, level, is_dart2);
}

static int gl2_dma_acquire_dart_entry(struct gl2_pt_state *pt, uint64_t parent_pfn,
				      uint32_t index, uint32_t level,
				      bool is_dart2, uint64_t pte)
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

			if (cur & (GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK)) {
				gl2_dma_cpu_relax();
				continue;
			}
			if (gl2_fr_type(cur) != GL2_PT_FRAME_DART_PT ||
			    gl2_fr_is_frozen(cur) ||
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

	/* Leaf entry (level 3): ORDINARY RAM (pinned), dart-sep sks_in_iova, or allowlisted MMIO */
	if ((pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	uint64_t leaf_size = GL2_PT_PAGE_SIZE;
	bool saw_sep = false;

	if (!gl2_dma_sep_l3_pa_ok(pt, index, pa, &saw_sep))
		return GL2_PT_ERR_ACCES;
	if (saw_sep)
		return gl2_dma_sep_ancestors_ok(pt, parent_pfn, 3U, is_dart2) ?
		       GL2_PT_OK : GL2_PT_ERR_ACCES;

	if (gl2_dma_range_in_ram(pt, pa, leaf_size))
		return gl2_dma_pin_ordinary_pfn(pt, gl2_dma_pa_to_pfn(pt, pa & ~GL2_PT_PAGE_MASK));

	/*
	 * Non-RAM target: refuse partial RAM overlap, monitor carveouts, and
	 * registered DMA MMIO, then require containment in the sealed DT-derived
	 * leaf_mmio[] allowlist. GL2_PT_DART_PTE_F_MMIO is accepted on level-3
	 * calls for ABI compatibility but does not bypass the allowlist.
	 */
	if (gl2_dma_ranges_overlap(pa, leaf_size, pt->boot.ram_base, pt->boot.ram_size))
		return GL2_PT_ERR_INVAL;
	if (gl2_dma_overlaps_protected(pt, pa, leaf_size, false) ||
	    gl2_pt_dma_mmio_overlaps(pt, pa, leaf_size))
		return GL2_PT_ERR_ACCES;
	if (!gl2_dma_leaf_mmio_allowed(pt, pa, leaf_size))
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

	if ((pa & GL2_PT_PAGE_MASK) != 0 || !gl2_dma_range_in_ram(pt, pa, GL2_PT_PAGE_SIZE) ||
	    gl2_dma_is_sep_hw_in_pa(pt, pa, NULL))
		return false;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, pa);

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

static inline int64_t gl2_dma_unlock_dart_pt_ret(struct gl2_pt_state *pt,
						 struct gl2_pt_cpu_state *cpu,
						 uint64_t pfn, int64_t rc)
{
	gl2_dma_unlock_dart_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	return rc;
}

GL2_DMA_NOINLINE int64_t
gl2_dma_dart_preflight_locked(struct gl2_pt_state *pt, uint32_t cpu_id,
			      uint64_t table_pa, uint64_t pfn,
			      uint32_t start_idx, uint32_t count,
			      uint32_t level, bool is_dart2,
			      uint64_t first_pte, uint64_t pa_step,
			      bool check_sep, uint32_t need_runs,
			      uint64_t need_pins[4], bool *live_out)
{
	gl2_dma_lock_acquire(pt, cpu_id);
	bool live = gl2_dma_table_need_pins_locked(pt, pfn, need_pins);

	*live_out = live;
	if (check_sep &&
	    (!gl2_dma_sep_entry_ok_locked(pt, pfn, start_idx, count, level,
					  is_dart2, first_pte, pa_step) ||
	     (live && !gl2_dma_sep_live_pins_ok_locked(pt, need_pins, table_pa,
						       start_idx, count,
						       first_pte, pa_step))))
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	if (need_runs > 0U && live &&
	    !gl2_dma_tlbi_can_queue_locked(pt, need_pins, need_runs))
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_AGAIN);
	return GL2_PT_OK;
}

static __attribute__((noinline)) int
gl2_dma_lock_dart_table_at_level(struct gl2_pt_state *pt,
				 struct gl2_pt_cpu_state *cpu,
				 uint64_t table_pa, uint32_t expected_level,
				 uint64_t *pfn_out, bool *is_dart2_out)
{
	if ((table_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, table_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, table_pa);
	uint64_t fr = 0;
	int rc = gl2_dma_lock_dart_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK)
		return rc;
	if (gl2_fr_level(fr) != expected_level) {
		gl2_dma_unlock_dart_pt_frame(pt, pfn);
		return GL2_PT_ERR_INVAL;
	}
	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;
	*pfn_out = pfn;
	*is_dart2_out = gl2_fr_is_dart2(fr);
	return GL2_PT_OK;
}

static __attribute__((noinline)) int64_t
gl2_dma_dart_entry_common(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t table_pa, uint64_t index,
			  uint64_t expected_old_pte, uint64_t new_pte,
			  uint64_t level_and_flags,
			  uint64_t *actual_old_out)
{
	bool is_cmpxchg = (actual_old_out != NULL);

	if (actual_old_out)
		*actual_old_out = 0;
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	struct gl2_pt_cpu_state *cpu = &pt->cpus[cpu_id];

	if ((level_and_flags & ~GL2_PT_DART_ENTRY_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t expected_level = (uint32_t)(level_and_flags & GL2_PT_DART_LEVEL_MASK);
	bool allow_mmio = (level_and_flags & GL2_PT_DART_PTE_F_MMIO) != 0;

	if (expected_level < 1U || expected_level > 3U ||
	    (allow_mmio && expected_level != 3U) ||
	    index >= GL2_PT_ENTRIES_PER_PAGE)
		return GL2_PT_ERR_INVAL;

	uint64_t pfn = 0;
	bool is_dart2 = false;
	int rc = gl2_dma_lock_dart_table_at_level(pt, cpu, table_pa,
						  expected_level, &pfn,
						  &is_dart2);

	if (rc != GL2_PT_OK)
		return rc;

	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	uint64_t cur_old = __atomic_load_n(&tbl[index], __ATOMIC_ACQUIRE);

	if (is_cmpxchg && cur_old != expected_old_pte) {
		*actual_old_out = cur_old;
		return gl2_dma_unlock_dart_pt_ret(pt, cpu, pfn, GL2_PT_ERR_AGAIN);
	}

	if (expected_level == 3U && (new_pte & GL2_DART_PTE_VALID) &&
	    gl2_dma_is_sep_hw_in_pa(pt, gl2_dart_pte_to_pa(new_pte, is_dart2), NULL))
		new_pte |= gl2_dart_pte_sep_ro_bit(is_dart2);

	rc = gl2_dma_acquire_dart_entry(pt, pfn, (uint32_t)index, expected_level,
					is_dart2, new_pte);
	if (rc != GL2_PT_OK)
		return gl2_dma_unlock_dart_pt_ret(pt, cpu, pfn, rc);

	uint32_t old_pin = 0U;
	bool old_has_pin = gl2_dma_entry_to_tlbi_pin(pt, expected_level, is_dart2,
						     cur_old, &old_pin);
	uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
	bool live = false;
	bool check_sep = (pt->dma.sep_flags & GL2_SEP_F_SKS_OOL_LIVE) != 0U &&
			 (new_pte & GL2_DART_PTE_VALID) != 0ULL &&
			 (expected_level < 3U ||
			  gl2_dma_l3_range_touches_sep(pt, (uint32_t)index, 1U,
						       is_dart2, new_pte, 0ULL));
	bool need_dma_lock = old_has_pin || check_sep ||
			     ((expected_level < 3U) && ((new_pte & GL2_DART_PTE_VALID) != 0));
	int64_t fail_rc = GL2_PT_OK;
	uint64_t old_pte = expected_old_pte;

	if (need_dma_lock) {
		fail_rc = gl2_dma_dart_preflight_locked(
			pt, cpu_id, table_pa, pfn, (uint32_t)index, 1U,
			expected_level, is_dart2, new_pte, 0ULL, check_sep,
			old_has_pin ? 1U : 0U, need_pins, &live);
		if (fail_rc != GL2_PT_OK) {
			if (fail_rc == GL2_PT_ERR_AGAIN && actual_old_out)
				*actual_old_out = expected_old_pte;
			need_dma_lock = false;
		}
	}

	if (fail_rc == GL2_PT_OK && is_cmpxchg) {
		if (!__atomic_compare_exchange_n(&tbl[index], &old_pte, new_pte,
						 false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
			if (actual_old_out)
				*actual_old_out = old_pte;
			fail_rc = GL2_PT_ERR_AGAIN;
		}
	}
	if (fail_rc != GL2_PT_OK) {
		if (need_dma_lock)
			gl2_dma_lock_release(pt);
		gl2_dma_release_dart_entry_now(pt, expected_level, is_dart2, new_pte);
		return gl2_dma_unlock_dart_pt_ret(pt, cpu, pfn, fail_rc);
	}
	if (!is_cmpxchg)
		old_pte = __atomic_exchange_n(&tbl[index], new_pte, __ATOMIC_ACQ_REL);

	gl2_dma_adjust_valid_cnt(pt, pfn,
				 (old_pte & GL2_DART_PTE_VALID) != 0,
				 (new_pte & GL2_DART_PTE_VALID) != 0);
	if (need_dma_lock) {
		if (old_has_pin && live)
			gl2_dma_queue_tlbi_pin_locked(pt, old_pin, need_pins);
		gl2_dma_lock_release(pt);
		if (old_has_pin && !live)
			gl2_dma_release_tlbi_pin(pt, old_pin);
	}

	if (actual_old_out)
		*actual_old_out = old_pte;
	return gl2_dma_unlock_dart_pt_ret(pt, cpu, pfn, GL2_PT_OK);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t table_pa, uint64_t index,
				    uint64_t new_pte, uint64_t level_and_flags)
{
	return gl2_dma_dart_entry_common(pt, cpu_id, table_pa, index, 0ULL,
					 new_pte, level_and_flags, NULL);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_cmpxchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t table_pa, uint64_t index,
				      uint64_t expected_old_pte, uint64_t new_pte,
				      uint64_t level_and_flags,
				      uint64_t *actual_old_out)
{
	uint64_t dummy_old = 0ULL;

	return gl2_dma_dart_entry_common(pt, cpu_id, table_pa, index,
					 expected_old_pte, new_pte,
					 level_and_flags,
					 actual_old_out ? actual_old_out :
							  &dummy_old);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t table_pa, uint64_t start_and_count,
				    uint64_t first_pte, uint64_t pa_step,
				    uint64_t mode_and_flags,
				    uint64_t *fail_idx_out)
{
	if (fail_idx_out)
		*fail_idx_out = 0;
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	struct gl2_pt_cpu_state *cpu = &pt->cpus[cpu_id];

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
	if (mode == GL2_PT_DART_RANGE_CLEAR) {
		if (first_pte != 0 || pa_step != 0 || allow_mmio)
			return GL2_PT_ERR_INVAL;
	} else {
		if (!(first_pte & GL2_DART_PTE_VALID))
			return GL2_PT_ERR_INVAL;
	}

	/* WRITE_RANGE operates strictly on leaf DART tables (level 3) */
	uint64_t pfn = 0;
	bool is_dart2 = false;
	int rc = gl2_dma_lock_dart_table_at_level(pt, cpu, table_pa, 3U, &pfn,
						  &is_dart2);

	if (rc != GL2_PT_OK)
		return rc;
	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	uint64_t base_pa = 0ULL;
	uint32_t acquired = 0U;
	int64_t ret_rc = GL2_PT_OK;

	if (mode == GL2_PT_DART_RANGE_SET) {
		uint64_t max_pa = is_dart2 ? GL2_DART2_MAX_PA : GL2_DART1_MAX_PA;

		if (pa_step != 0 && (pa_step & GL2_PT_PAGE_MASK) != 0) {
			ret_rc = GL2_PT_ERR_INVAL;
			goto out_unlock;
		}
		base_pa = gl2_dart_pte_to_pa(first_pte, is_dart2);
		if (base_pa >= max_pa ||
		    (pa_step != 0 &&
		     ((uint64_t)(count - 1U)) > (max_pa - 1ULL - base_pa) / pa_step)) {
			ret_rc = GL2_PT_ERR_INVAL;
			goto out_unlock;
		}
		for (uint32_t i = 0; i < count; i++) {
			uint64_t cur_pa = base_pa + ((uint64_t)i) * pa_step;
			uint64_t cur_pte = gl2_dart_pte_with_pa(first_pte, cur_pa, is_dart2);

			rc = gl2_dma_acquire_dart_entry(pt, pfn, start_idx + i, 3U,
							is_dart2, cur_pte);
			if (rc != GL2_PT_OK) {
				if (fail_idx_out)
					*fail_idx_out = i;
				ret_rc = rc;
				goto out_rollback;
			}
			acquired = i + 1U;
		}
	}

	uint32_t need_runs = 0U;
	uint32_t prev_pin = 0U;
	bool have_prev = false;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t cur_old = __atomic_load_n(&tbl[start_idx + i], __ATOMIC_ACQUIRE);
		uint32_t tmp_pin = 0U;

		if (gl2_dma_entry_to_tlbi_pin(pt, 3U, is_dart2, cur_old, &tmp_pin)) {
			if (!have_prev || tmp_pin != prev_pin + 1U)
				need_runs++;
			prev_pin = tmp_pin;
			have_prev = true;
		}
	}

	uint64_t need_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
	bool live = false;
	bool check_sep = (mode == GL2_PT_DART_RANGE_SET) &&
			 gl2_dma_l3_range_touches_sep(pt, start_idx, count,
						      is_dart2, first_pte, pa_step);
	bool hold_dma_lock = (need_runs > 0U) || check_sep;

	if (hold_dma_lock) {
		ret_rc = gl2_dma_dart_preflight_locked(
			pt, cpu_id, table_pa, pfn, start_idx, count, 3U,
			is_dart2, first_pte, pa_step, check_sep, need_runs,
			need_pins, &live);
		if (ret_rc != GL2_PT_OK)
			goto out_rollback;
	}

	int32_t valid_delta = 0;
	uint32_t run_start = 0U;
	uint16_t run_cnt = 0U;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t cur_pa = base_pa + ((uint64_t)i) * pa_step;
		uint64_t cur_pte = 0ULL;

		if (mode == GL2_PT_DART_RANGE_SET) {
			cur_pte = gl2_dart_pte_with_pa(first_pte, cur_pa, is_dart2);
			if (gl2_dma_is_sep_hw_in_pa(pt, cur_pa, NULL))
				cur_pte |= gl2_dart_pte_sep_ro_bit(is_dart2);
		}
		uint64_t old_pte = __atomic_exchange_n(&tbl[start_idx + i], cur_pte,
						       __ATOMIC_ACQ_REL);
		bool old_v = (old_pte & GL2_DART_PTE_VALID) != 0ULL;
		bool new_v = (cur_pte & GL2_DART_PTE_VALID) != 0ULL;

		valid_delta += (int32_t)new_v - (int32_t)old_v;
		if (old_v) {
			uint32_t old_pin = 0U;

			if (gl2_dma_entry_to_tlbi_pin(pt, 3U, is_dart2, old_pte, &old_pin)) {
				if (live) {
					if (run_cnt > 0U &&
					    old_pin == run_start + (uint32_t)run_cnt &&
					    run_cnt < UINT16_MAX) {
						run_cnt++;
					} else {
						if (run_cnt > 0U)
							gl2_dma_queue_tlbi_pin_range_locked(
								pt, run_start, run_cnt,
								need_pins);
						run_start = old_pin;
						run_cnt = 1U;
					}
				} else {
					gl2_dma_release_tlbi_pin(pt, old_pin);
				}
			}
		}
	}
	if (run_cnt > 0U)
		gl2_dma_queue_tlbi_pin_range_locked(pt, run_start, run_cnt, need_pins);
	if (valid_delta > 0)
		__atomic_fetch_add(&gl2_dma_frames(pt)[pfn],
				   ((uint64_t)valid_delta) << GL2_FR_VALID_SHIFT,
				   __ATOMIC_RELAXED);
	else if (valid_delta < 0)
		__atomic_fetch_sub(&gl2_dma_frames(pt)[pfn],
				   ((uint64_t)(-valid_delta)) << GL2_FR_VALID_SHIFT,
				   __ATOMIC_RELAXED);
	if (hold_dma_lock)
		gl2_dma_lock_release(pt);
	acquired = 0U;

out_rollback:
	for (uint32_t j = 0; j < acquired; j++) {
		uint64_t rb_pa = base_pa + ((uint64_t)j) * pa_step;

		gl2_dma_release_dart_entry_now(pt, 3U, is_dart2,
					       gl2_dart_pte_with_pa(first_pte, rb_pa, is_dart2));
	}
out_unlock:
	gl2_dma_unlock_dart_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	return ret_rc;
}

/* --- Physical DMA RAM range validation (SART & DMA_CHECK_PA) --- */

static int gl2_dma_check_ordinary_ram_range_wait(const struct gl2_pt_state *pt,
						 uint64_t pa, uint64_t size,
						 bool wait_type_lock)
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
		for (;;) {
			uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

			if (wait_type_lock && (cur & GL2_FR_TYPE_LOCK)) {
				gl2_dma_cpu_relax();
				continue;
			}
			if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY || gl2_fr_is_frozen(cur))
				return GL2_PT_ERR_ACCES;
			break;
		}
	}
	return GL2_PT_OK;
}

static int gl2_dma_check_ordinary_ram_range(const struct gl2_pt_state *pt,
					    uint64_t pa, uint64_t size)
{
	return gl2_dma_check_ordinary_ram_range_wait(pt, pa, size, false);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_check_pa(const struct gl2_pt_state *pt, uint64_t pa,
			    uint64_t size, uint64_t flags)
{
#ifndef GL2_PTMON_UNITY
	if (!gl2_dma_full_active_ro(pt))
		return (pt && pt->mode == GL2_PT_MODE_REGS) ?
		       GL2_PT_ERR_OPNOTSUPP : GL2_PT_ERR_IO;
#endif
	if (flags != 0 || size == 0)
		return GL2_PT_ERR_INVAL;
	return gl2_dma_check_ordinary_ram_range(pt, pa, size);
}

/* --- Kernel Stage-1 VA resolution and SPRR slot-8 verification for MMIO --- */

#ifdef GL2_PTMON_UNITY
static int gl2_dma_verify_mmio_pte_perm(const struct gl2_pt_state *pt, uint64_t pte)
{
	return gl2_pt_pte_is_ro_nx(pt, pte) ? GL2_PT_OK : GL2_PT_ERR_ACCES;
}

static __attribute__((noinline)) int
gl2_dma_resolve_mmio_va(const struct gl2_pt_state *pt, uint64_t mmio_va,
			uint64_t *pa_out)
{
	uint64_t pa = 0, pte = 0;

	if ((mmio_va >> 48) != 0xFFFFULL)
		return GL2_PT_ERR_FAULT;
	int rc = gl2_pt_walk_kernel_va(pt, mmio_va, GL2_PT_ERR_ACCES, &pa, &pte);

	if (rc != GL2_PT_OK)
		return rc;
	rc = gl2_dma_verify_mmio_pte_perm(pt, pte);
	if (rc != GL2_PT_OK)
		return rc;
	*pa_out = pa;
	return GL2_PT_OK;
}
#else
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

	/*
	 * Kernel TTBR1 mapping of registered MMIO must be read-only and
	 * non-executable to both normal EL2 and GL2 (SPRR slot 11: G:R, N:RO).
	 * GL2 accesses hardware strictly through its own mon_ttbr0 mapping.
	 */
	if (el2_writable || (g_rwx & GL2_SPRR_W) ||
	    (k_rwx & GL2_SPRR_X) || (g_rwx & GL2_SPRR_X))
		return GL2_PT_ERR_ACCES;
	return GL2_PT_OK;
}

static __attribute__((noinline)) int
gl2_dma_resolve_mmio_va(const struct gl2_pt_state *pt, uint64_t mmio_va,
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
#endif

/* --- Monitor-owned mon_ttbr0 MMIO mapping helpers --- */

static int gl2_dma_find_device_attrindx(const struct gl2_pt_state *pt)
{
	uint64_t mair = pt->host_mair_el1;

	if (mair == 0ULL) {
#ifdef GL2_PT_HOST
		return 3; /* Linux MT_DEVICE_nGnRnE default in synthetic tests */
#else
		__asm__ volatile("mrs %0, mair_el1" : "=r"(mair));
#endif
	}

	/* Prefer Device-nGnRnE (0x00) for non-posted ordering (e.g. PCIe-C); fallback Device-nGnRE (0x04) */
	DMA_NOUNROLL
	for (uint32_t want = 0U; want <= 0x04U; want += 0x04U) {
		DMA_NOUNROLL
		for (int i = 0; i < 8; i++) {
			if (((mair >> (i * 8)) & 0xFFULL) == want)
				return i;
		}
	}
	return -1;
}

static int gl2_dma_ensure_mmio_l3_locked(struct gl2_pt_state *pt, uint64_t **l3_out)
{
	if (pt->dma.mon_mmio_l3_pa != 0ULL) {
		*l3_out = (uint64_t *)gl2_dma_pa_to_va(pt, pt->dma.mon_mmio_l3_pa);
		return GL2_PT_OK;
	}

	uint64_t pa = pt->boot.mon_ttbr0_pa;

	if (pa == 0ULL || (pa & GL2_PT_PAGE_MASK) != 0ULL ||
	    !gl2_dma_pa_in_ram(pt, pa))
		return GL2_PT_ERR_IO;

	DMA_NOUNROLL
	for (uint32_t lvl = 0U; lvl < 3U; lvl++) {
		const uint64_t *tbl = (const uint64_t *)gl2_dma_pa_to_va(pt, pa);
		uint32_t idx = (lvl == 1U) ?
			       (uint32_t)((GL2_PT_MON_MMIO_VA_BASE >> 36) & 0x7FFU) : 0U;
		uint64_t pte = __atomic_load_n(&tbl[idx], __ATOMIC_ACQUIRE);

#ifdef GL2_PT_HOST
		if (lvl == 0U && pte == 0ULL) {
			/* Synthetic host tests that do not call gl2_pt_build_mon_ttbr0_ex() */
			*l3_out = NULL;
			return GL2_PT_OK;
		}
#endif
		if (!(pte & GL2_PTE_VALID) || !(pte & GL2_PTE_TYPE_TABLE_PAGE))
			return GL2_PT_ERR_IO;
		pa = pte & GL2_PTE_OA_MASK;
		if (!gl2_dma_pa_in_ram(pt, pa))
			return GL2_PT_ERR_IO;
	}

	pt->dma.mon_mmio_l3_pa = pa;
	*l3_out = (uint64_t *)gl2_dma_pa_to_va(pt, pa);
	return GL2_PT_OK;
}

static __attribute__((noinline)) int
gl2_dma_map_mon_mmio_ex_locked(struct gl2_pt_state *pt, uint64_t pa_base,
			       uint64_t size, bool ro,
			       uint32_t *mon_va_off_out)
{
	uint64_t npages64 = size >> GL2_PT_PAGE_SHIFT;

	if (npages64 == 0ULL || npages64 > GL2_PT_MON_MMIO_SLOTS)
		return GL2_PT_ERR_OVERFLOW;

	uint32_t npages = (uint32_t)npages64;
	uint32_t first_slot = pt->dma.mon_mmio_next_slot;

	if (first_slot > GL2_PT_MON_MMIO_SLOTS ||
	    npages > GL2_PT_MON_MMIO_SLOTS - first_slot)
		return GL2_PT_ERR_OVERFLOW;

	int attr_idx = gl2_dma_find_device_attrindx(pt);

	if (attr_idx < 0)
		return GL2_PT_ERR_IO;

	uint64_t *l3 = NULL;
	int rc = gl2_dma_ensure_mmio_l3_locked(pt, &l3);

	if (rc != GL2_PT_OK || !mon_va_off_out)
		return rc;

	if (l3) {
		uint64_t attr_bits = (((uint64_t)attr_idx) << 2) |
				     (ro ? (GL2_PTE_AP_RO | GL2_PTE_UXN) : 0ULL) |
				     GL2_PTE_PXN | GL2_PTE_NG | GL2_PTE_AF |
				     GL2_PTE_SH_IS | GL2_PTE_VALID |
				     GL2_PTE_TYPE_TABLE_PAGE;

		for (uint32_t i = 0; i < npages; i++) {
			uint64_t page_pa = pa_base + (((uint64_t)i) << GL2_PT_PAGE_SHIFT);
			uint64_t pte = (page_pa & GL2_PTE_OA_MASK) | attr_bits;

			__atomic_store_n(&l3[first_slot + i], pte, __ATOMIC_RELEASE);
		}
#ifndef GL2_PT_HOST
		__asm__ volatile("dsb ishst\n\tisb\n\t" ::: "memory");
#endif
	}

	pt->dma.mon_mmio_next_slot = first_slot + npages;
	*mon_va_off_out = first_slot << GL2_PT_PAGE_SHIFT;
	return GL2_PT_OK;
}

static inline int gl2_dma_map_mon_mmio_locked(struct gl2_pt_state *pt,
					      uint64_t pa_base, uint64_t size,
					      uint32_t *mon_va_off_out)
{
	return gl2_dma_map_mon_mmio_ex_locked(pt, pa_base, size, false, mon_va_off_out);
}

#ifdef GL2_PTMON_UNITY
#define gl2_pt_dma_hib_map_mmio gl2_dma_map_mon_mmio_ex_locked
#else
GL2_UNITY_HELPER int
gl2_pt_dma_hib_map_mmio(struct gl2_pt_state *pt, uint64_t pa_base,
			uint64_t size, bool ro, uint32_t *mon_va_off_out)
{
	return gl2_dma_map_mon_mmio_ex_locked(pt, pa_base, size, ro, mon_va_off_out);
}
#endif

static void gl2_dma_unmap_mon_mmio_locked(struct gl2_pt_state *pt,
					  uint32_t mon_va_off, uint64_t size)
{
	uint32_t first_slot = mon_va_off >> GL2_PT_PAGE_SHIFT;
	uint32_t npages = (uint32_t)(size >> GL2_PT_PAGE_SHIFT);

	if (pt->dma.mon_mmio_l3_pa != 0ULL) {
		uint64_t *l3 = (uint64_t *)gl2_dma_pa_to_va(pt, pt->dma.mon_mmio_l3_pa);

		for (uint32_t i = 0; i < npages; i++)
			__atomic_store_n(&l3[first_slot + i], 0ULL, __ATOMIC_RELEASE);
	}
	if (pt->dma.mon_mmio_next_slot == first_slot + npages)
		pt->dma.mon_mmio_next_slot = first_slot;
}

GL2_DMA_NOINLINE uint64_t gl2_dma_range_mon_va(const struct gl2_pt_dma_mmio_range *r,
					       uint64_t off)
{
	return GL2_PT_MON_MMIO_VA_BASE + (uint64_t)r->mon_va_off + off;
}

#ifndef GL2_PT_HOST
#ifdef GL2_PTMON_UNITY
static GL2_VCAVE(12) uint32_t gl2_dma_hw_read32_va(uint64_t mon_va)
#else
static __attribute__((noinline)) uint32_t gl2_dma_hw_read32_va(uint64_t mon_va)
#endif
{
	uint32_t val = *(const volatile uint32_t *)(uintptr_t)mon_va;

	__asm__ volatile("dsb sy" ::: "memory");
	return val;
}

#ifdef GL2_PTMON_UNITY
static GL2_VCAVE(16) void gl2_dma_hw_write32_va(uint64_t mon_va, uint32_t val)
#else
static __attribute__((noinline)) void gl2_dma_hw_write32_va(uint64_t mon_va, uint32_t val)
#endif
{
	__asm__ volatile("dsb sy" ::: "memory");
	*(volatile uint32_t *)(uintptr_t)mon_va = val;
	__asm__ volatile("dsb sy" ::: "memory");
}
#endif

static inline uint32_t gl2_dma_hw_read32(const struct gl2_pt_state *pt,
					 uint64_t mon_va, uint64_t pa)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_read32)
		return pt->host_ops->mmio_read32(mon_va, pa, pt->host_opaque);
	(void)mon_va;
	(void)pa;
	return 0U;
#else
	(void)pt;
	(void)pa;
	return gl2_dma_hw_read32_va(mon_va);
#endif
}

static inline uint64_t gl2_dma_hw_read64(const struct gl2_pt_state *pt,
					 uint64_t mon_va, uint64_t pa)
{
#ifdef GL2_PT_HOST
	return (uint64_t)gl2_dma_hw_read32(pt, mon_va, pa) |
	       ((uint64_t)gl2_dma_hw_read32(pt, mon_va + 4ULL, pa + 4ULL) << 32);
#else
	(void)pt;
	(void)pa;
	uint64_t val = *(const volatile uint64_t *)(uintptr_t)mon_va;

	__asm__ volatile("dsb sy" ::: "memory");
	return val;
#endif
}

static inline void gl2_dma_hw_write32(struct gl2_pt_state *pt,
				      uint64_t mon_va, uint64_t pa,
				      uint32_t val)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_write32)
		pt->host_ops->mmio_write32(mon_va, pa, val, pt->host_opaque);
#else
	(void)pt;
	(void)pa;
	gl2_dma_hw_write32_va(mon_va, val);
#endif
}

#ifndef GL2_PT_HOST
static GL2_VCAVE(17) uint32_t
gl2_dma_r_read32_hw(const struct gl2_pt_dma_mmio_range *r, uint64_t off)
{
	return gl2_dma_hw_read32_va(GL2_PT_MON_MMIO_VA_BASE + (uint64_t)r->mon_va_off + off);
}

static GL2_VCAVE(5) void
gl2_dma_r_write32_hw(const struct gl2_pt_dma_mmio_range *r, uint64_t off, uint32_t val)
{
	gl2_dma_hw_write32_va(GL2_PT_MON_MMIO_VA_BASE + (uint64_t)r->mon_va_off + off, val);
}

static GL2_VCAVE(8) uint64_t
gl2_dma_r_read64_hw(const struct gl2_pt_dma_mmio_range *r, uint64_t off)
{
	uint64_t val = *(const volatile uint64_t *)(uintptr_t)(
		GL2_PT_MON_MMIO_VA_BASE + (uint64_t)r->mon_va_off + off);

	__asm__ volatile("dsb sy" ::: "memory");
	return val;
}
#endif

static inline uint32_t gl2_dma_r_read32(const struct gl2_pt_state *pt,
					const struct gl2_pt_dma_mmio_range *r,
					uint64_t off)
{
#ifdef GL2_PT_HOST
	return gl2_dma_hw_read32(pt, gl2_dma_range_mon_va(r, off), r->pa_base + off);
#else
	(void)pt;
	return gl2_dma_r_read32_hw(r, off);
#endif
}

static inline void gl2_dma_r_write32(struct gl2_pt_state *pt,
				     const struct gl2_pt_dma_mmio_range *r,
				     uint64_t off, uint32_t val)
{
#ifdef GL2_PT_HOST
	gl2_dma_hw_write32(pt, gl2_dma_range_mon_va(r, off), r->pa_base + off, val);
#else
	(void)pt;
	gl2_dma_r_write32_hw(r, off, val);
#endif
}

static inline uint64_t gl2_dma_r_read64(const struct gl2_pt_state *pt,
					const struct gl2_pt_dma_mmio_range *r,
					uint64_t off)
{
#ifdef GL2_PT_HOST
	return gl2_dma_hw_read64(pt, gl2_dma_range_mon_va(r, off), r->pa_base + off);
#else
	(void)pt;
	return gl2_dma_r_read64_hw(r, off);
#endif
}

GL2_DMA_NOINLINE void gl2_dma_hw_write64(struct gl2_pt_state *pt,
					 const struct gl2_pt_dma_mmio_range *r,
					 uint64_t off, uint64_t val, bool split32)
{
	uint64_t mon_va = gl2_dma_range_mon_va(r, off);
	uint64_t pa = r->pa_base + off;

	if (split32) {
		gl2_dma_hw_write32(pt, mon_va, pa, (uint32_t)(val & 0xFFFFFFFFULL));
		gl2_dma_hw_write32(pt, mon_va + 4ULL, pa + 4ULL, (uint32_t)(val >> 32));
		return;
	}
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->mmio_write64) {
		pt->host_ops->mmio_write64(mon_va, pa, val, pt->host_opaque);
	} else if (pt->host_ops && pt->host_ops->mmio_write32) {
		pt->host_ops->mmio_write32(mon_va, pa,
					   (uint32_t)(val & 0xFFFFFFFFULL),
					   pt->host_opaque);
		pt->host_ops->mmio_write32(mon_va + 4ULL, pa + 4ULL,
					   (uint32_t)(val >> 32),
					   pt->host_opaque);
	}
#else
	(void)pt;
	(void)pa;
	__asm__ volatile("dsb sy" ::: "memory");
	*(volatile uint64_t *)(uintptr_t)mon_va = val;
	__asm__ volatile("dsb sy" ::: "memory");
#endif
}

/* --- MMIO range registration (0x0120, 0x0140) --- */

static int gl2_dma_sart_snapshot_boot_locked(struct gl2_pt_state *pt,
					     uint32_t mmio_idx);
static void gl2_dma_rollback_sart_pins_locked(struct gl2_pt_state *pt,
					      uint32_t mmio_idx);

static void gl2_dma_rollback_mmio_locked(struct gl2_pt_state *pt, uint32_t mmio_idx)
{
	uint64_t slot_mask[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

	DMA_NOUNROLL
	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t entry = pt->dma.ttbr_pins[s];

		if (!(entry & GL2_TTBR_PIN_USED))
			continue;
		uint32_t idx = (uint32_t)((entry & GL2_TTBR_PIN_IDX_MASK) >>
					  GL2_TTBR_PIN_IDX_SHIFT);
		if (idx != mmio_idx)
			continue;
		slot_mask[s >> 6] |= (1ULL << (s & 63U));
		if (!(entry & GL2_TTBR_PIN_ZOMBIE)) {
			gl2_dma_unpin_dart_root(pt, entry >> GL2_TTBR_PIN_PFN_SHIFT);
			if (pt->dma.ttbr_pin_count > 0U)
				pt->dma.ttbr_pin_count--;
		}
		pt->dma.ttbr_pins[s] = 0ULL;
	}

	uint64_t ctc_bit = 1ULL << (mmio_idx & 63U);
	uint32_t ctc_word = mmio_idx >> 6;
	uint32_t i = 0U;

	while (i < pt->dma.tlbi_pin_count) {
		struct gl2_pt_dma_tlbi_pin *pin = &pt->dma.tlbi_pins[i];

		DMA_NOUNROLL
		for (uint32_t w = 0; w < 4U; w++)
			pin->need_pins[w] &= ~slot_mask[w];
		pin->need_ctc[ctc_word] &= ~ctc_bit;
		gl2_dma_tlbi_step_or_drop_locked(pt, &i);
	}

	gl2_dma_rollback_sart_pins_locked(pt, mmio_idx);
	if (mmio_idx < GL2_PT_MAX_DMA_MMIO) {
		pt->dma.mmio[mmio_idx].remap_targets = 0ULL;
		pt->dma.mmio[mmio_idx].stream_select = 0ULL;
		pt->dma.mmio[mmio_idx].tlbi_pending = 0U;
	}
	gl2_dma_recompute_tlbi_pending_locked(pt);
}

static int gl2_dma_install_live_ttbr_locked(struct gl2_pt_state *pt,
					    uint32_t mmio_idx, uint64_t off,
					    bool is_t8110_reg, bool is_dart2_fmt,
					    uint32_t req_level, uint32_t val)
{
	uint64_t tt_pa = is_t8110_reg ? (((uint64_t)(val >> 2)) << 14) :
					(((uint64_t)(val & 0x7FFFFFFFU)) << 12);
	if ((tt_pa & GL2_PT_PAGE_MASK) != 0ULL || !gl2_dma_pa_in_ram(pt, tt_pa))
		return GL2_PT_ERR_ACCES;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, tt_pa);

	if (pfn > GL2_TLBI_PIN_PFN_MASK)
		return GL2_PT_ERR_OVERFLOW;

	uint64_t key = GL2_TTBR_PIN_USED |
		       (((uint64_t)mmio_idx & 0xFFULL) << GL2_TTBR_PIN_IDX_SHIFT) |
		       ((off & 0xFFFFULL) << GL2_TTBR_PIN_OFF_SHIFT);
	int free_slot = -1;

	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_TTBR_PINS; i++) {
		uint64_t e = pt->dma.ttbr_pins[i];

		if (!(e & GL2_TTBR_PIN_USED)) {
			if (free_slot < 0)
				free_slot = (int)i;
		} else if ((e & GL2_TTBR_PIN_KEY_MASK) == key &&
			   !(e & GL2_TTBR_PIN_ZOMBIE) &&
			   (e >> GL2_TTBR_PIN_PFN_SHIFT) == pfn) {
			return GL2_PT_OK;
		}
	}
	if (free_slot < 0)
		return GL2_PT_ERR_OVERFLOW;

	int rc = gl2_dma_pin_dart_root(pt, pfn, is_dart2_fmt, req_level);

	if (rc != GL2_PT_OK)
		return rc;
	if (!gl2_dma_sep_root_ok(pt, mmio_idx, off, pfn, req_level, is_dart2_fmt)) {
		gl2_dma_unpin_dart_root(pt, pfn);
		return GL2_PT_ERR_ACCES;
	}
	pt->dma.ttbr_pins[free_slot] = key | (pfn << GL2_TTBR_PIN_PFN_SHIFT);
	pt->dma.ttbr_pin_count++;
	return GL2_PT_OK;
}

static int64_t gl2_dma_dart_poll_clear(const struct gl2_pt_state *pt,
				       uint64_t mmio_va, uint64_t pa,
				       uint32_t busy_mask);

GL2_DMA_NOINLINE int64_t gl2_dma_dart_r_poll_clear(const struct gl2_pt_state *pt,
						   const struct gl2_pt_dma_mmio_range *r,
						   uint64_t off, uint32_t busy_mask)
{
	return gl2_dma_dart_poll_clear(pt, gl2_dma_range_mon_va(r, off), r->pa_base + off, busy_mask);
}

static void gl2_dma_drop_dart1_sid_pins_locked(struct gl2_pt_state *pt,
					       uint32_t mmio_idx,
					       uint64_t ttbr_base,
					       uint32_t sid)
{
	uint64_t lo = ttbr_base + ((uint64_t)sid << 4);
	uint64_t hi = lo + 16ULL;

	DMA_NOUNROLL
	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t e = pt->dma.ttbr_pins[s];

		if (!(e & GL2_TTBR_PIN_USED) || (e & GL2_TTBR_PIN_ZOMBIE))
			continue;
		uint32_t idx = (uint32_t)((e & GL2_TTBR_PIN_IDX_MASK) >>
					  GL2_TTBR_PIN_IDX_SHIFT);
		uint64_t off = (e & GL2_TTBR_PIN_OFF_MASK) >> GL2_TTBR_PIN_OFF_SHIFT;

		if (idx == mmio_idx && off >= lo && off < hi) {
			gl2_dma_unpin_dart_root(pt, e >> GL2_TTBR_PIN_PFN_SHIFT);
			pt->dma.ttbr_pins[s] = 0ULL;
			if (pt->dma.ttbr_pin_count > 0U)
				pt->dma.ttbr_pin_count--;
		}
	}
}

GL2_DMA_NOINLINE int64_t gl2_dma_dart2_flush_ctc(struct gl2_pt_state *pt,
						 const struct gl2_pt_dma_mmio_range *r)
{
	int64_t prc;

	gl2_dma_r_write32(pt, r, GL2_DART2_CTC_FLUSH, 0U);
	prc = gl2_dma_dart_r_poll_clear(pt, r, GL2_DART2_TLB_CMD, GL2_DART2_TLB_CMD_BUSY);
	if (prc == GL2_PT_OK && r->size >= GL2_DART2_TLB_BUSY2 + 4ULL)
		prc = gl2_dma_dart_r_poll_clear(pt, r, GL2_DART2_TLB_BUSY2, GL2_DART2_TLB_BUSY2_BIT);
	return prc;
}

GL2_DMA_NOINLINE int64_t gl2_dma_dart2_flush_tlb_all(struct gl2_pt_state *pt,
						     const struct gl2_pt_dma_mmio_range *r)
{
	int64_t prc = gl2_dma_dart_r_poll_clear(pt, r, GL2_DART2_TLB_CMD,
						GL2_DART2_TLB_CMD_BUSY);
	if (prc == GL2_PT_OK) {
		gl2_dma_r_write32(pt, r, GL2_DART2_TLB_CMD, 0U);
		prc = gl2_dma_dart_r_poll_clear(pt, r, GL2_DART2_TLB_CMD,
						GL2_DART2_TLB_CMD_BUSY);
	}
	return prc;
}

static GL2_VCAVE(18) __attribute__((noinline)) int
gl2_dma_fail_claim(int rc, uint64_t *detail_out,
					uint32_t code, uint32_t sid,
					uint32_t off, uint32_t val)
{
	if (detail_out)
		*detail_out = gl2_dma_claim_detail(code, sid, off, val);
	return rc;
}

GL2_DMA_NOINLINE int gl2_dma_zero_verify_reg(struct gl2_pt_state *pt,
					     const struct gl2_pt_dma_mmio_range *r,
					     uint64_t off, uint32_t mask,
					     uint32_t sid, uint32_t code,
					     uint64_t *detail_out)
{
	gl2_dma_r_write32(pt, r, off, 0U);
	uint32_t rb = gl2_dma_r_read32(pt, r, off);

	if ((rb & mask) != 0U)
		return gl2_dma_fail_claim(GL2_PT_ERR_ACCES, detail_out,
					  code, sid, (uint32_t)off, rb);
	return GL2_PT_OK;
}

static inline bool
gl2_dma_dart_read_param(const struct gl2_pt_state *pt,
			const struct gl2_pt_dma_mmio_range *r,
			uint32_t off, bool usb, uint32_t *out,
			uint64_t *detail_out)
{
	uint32_t val = gl2_dma_r_read32(pt, r, off);

	*out = val;
	if (!usb || (val != 0U && val != UINT32_MAX))
		return true;
	(void)gl2_dma_fail_claim(0, detail_out, GL2_DMA_CLAIM_ERR_USB_PARAMS, 0U, off, val);
	return false;
}

static int gl2_dma_dart_adopt_live_ex(struct gl2_pt_state *pt, uint32_t mmio_idx,
				      bool force_quiesce, bool *hw_locked_out,
				      bool *saw_tcr_out, bool *saw_ttbr_out,
				      uint64_t *detail_out)
{
	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];
	bool is_t8110_reg = (r->flags & GL2_PT_DART_MMIO_F_T8110) != 0U;
	bool is_usb4_reg = (r->flags & GL2_PT_DART_MMIO_F_T8020_USB4) != 0U;
	bool is_dart2_fmt = is_t8110_reg ||
			    ((r->flags & GL2_PT_DART_MMIO_F_DART2_FMT) != 0U);
	bool quiesced = false;

	*hw_locked_out = false;
	if (saw_tcr_out)
		*saw_tcr_out = false;
	if (saw_ttbr_out)
		*saw_ttbr_out = false;
	r->remap_targets = 0ULL;
	if (is_t8110_reg) {
		/*
		 * A DART that was powered off when the loader built the boot
		 * inventory (or lacked power-domains) could not have its
		 * PROTECT/PROTECT_LOCK register read until Linux powers it on
		 * for probe. Because BOOT_INV blocked writable mappings from
		 * ADOPT on and WRITE_MMIO32 refuses 0x200..0x208, a latched
		 * lock bit here must have been set by firmware before ADOPT.
		 * Require both PROTECT and PROTECT_LOCK bit 0 so a soft-locked
		 * DART stays mediated.
		 */
		if (r->size >= GL2_DART2_PROTECT_LOCK + 4ULL) {
			uint32_t prot = gl2_dma_r_read32(pt, r, GL2_DART2_PROTECT);
			uint32_t plock = gl2_dma_r_read32(pt, r, GL2_DART2_PROTECT_LOCK);
			if ((prot & plock & GL2_DART2_PROTECT_TTBR_TCR) != 0U) {
				*hw_locked_out = true;
				return GL2_PT_ERR_OPNOTSUPP;
			}
		}
		bool usb = gl2_usb_pd_tracked(&pt->dma.usb_pd[mmio_idx]);
		uint32_t pv = 0U;

		if (usb && !gl2_dma_dart_read_param(pt, r, GL2_DART2_PARAMS1, true, &pv, detail_out))
			return GL2_PT_ERR_ACCES;
		if (r->size >= 8ULL) {
			if (!gl2_dma_dart_read_param(pt, r, GL2_DART2_PARAMS2, usb, &pv, detail_out))
				return GL2_PT_ERR_ACCES;
			if (pv & GL2_DART2_PARAMS2_CTC)
				r->state |= GL2_DMA_MMIO_S_HAS_CTC;
		}
		if (r->size >= GL2_DART2_PARAMS3 + 4ULL) {
			if (!gl2_dma_dart_read_param(pt, r, GL2_DART2_PARAMS3, usb, &pv, detail_out))
				return GL2_PT_ERR_ACCES;
			uint16_t ver = (pv != 0xFFFFFFFFU) ?
				       (uint16_t)(pv & GL2_DART2_PARAMS3_VER_MASK) : 0U;
			uint16_t prev = __atomic_load_n(&pt->dma.mmio_version[mmio_idx],
							__ATOMIC_ACQUIRE);

			if (prev != 0U) {
				if (ver != 0U && ver != prev)
					return GL2_PT_ERR_ACCES;
			} else if (ver != 0U) {
				__atomic_store_n(&pt->dma.mmio_version[mmio_idx], ver,
						 __ATOMIC_RELEASE);
			}
		}
		uint32_t num_sids = 256U;

		if (r->size >= 16ULL) {
			if (!gl2_dma_dart_read_param(pt, r, GL2_DART2_PARAMS4, usb, &pv, detail_out))
				return GL2_PT_ERR_ACCES;
			uint32_t n = pv & GL2_DART2_PARAMS4_NUM_SIDS_MASK;

			if (n > 0U && n <= 256U)
				num_sids = n;
		}
		if (r->tun_count > 0U &&
		    (uint32_t)r->tun_start <= pt->dma.tunable_count &&
		    (uint32_t)r->tun_count <= pt->dma.tunable_count - (uint32_t)r->tun_start) {
			DMA_NOUNROLL
			for (uint32_t ti = 0U; ti < (uint32_t)r->tun_count; ti++) {
				struct gl2_pt_dma_tunable *t =
					&pt->dma.tunables[(uint32_t)r->tun_start + ti];

				if (t->mask == 0U && (uint64_t)t->offset + 4ULL <= r->size) {
					t->value = gl2_dma_r_read32(pt, r, t->offset);
					t->mask = 0xFFFFFFFFU;
				}
			}
		}
		DMA_NOUNROLL
		for (uint32_t sid = 0; sid < num_sids; sid++) {
			uint64_t tcr_off = GL2_DART2_TCR_BASE + ((uint64_t)sid << 2);
			uint64_t ttbr_off = GL2_DART2_TTBR_BASE + ((uint64_t)sid << 2);

			if (ttbr_off + 4ULL > r->size)
				break;
			uint32_t tcr = gl2_dma_r_read32(pt, r, tcr_off);
			uint32_t ttbr = gl2_dma_r_read32(pt, r, ttbr_off);
			bool tcr_bad = ((tcr & ~GL2_DART2_TCR_ALLOWED_MASK) != 0U) ||
				       ((tcr & GL2_DART2_TCR_REMAP_EN) &&
					(tcr & (GL2_DART2_TCR_TRANSLATE_EN |
						GL2_DART2_TCR_FOUR_LEVEL)));
			if (saw_tcr_out && tcr != 0U)
				*saw_tcr_out = true;
			if (saw_ttbr_out && (ttbr & GL2_DART2_TTBR_VALID) != 0U)
				*saw_ttbr_out = true;
			bool need_quiesce = tcr_bad ||
					    (force_quiesce &&
					     (tcr != 0U || (ttbr & GL2_DART2_TTBR_VALID) != 0U));

			if (!need_quiesce && (ttbr & GL2_DART2_TTBR_VALID)) {
				uint32_t req_lvl = (tcr & GL2_DART2_TCR_TRANSLATE_EN) ?
						   ((tcr & GL2_DART2_TCR_FOUR_LEVEL) ? 1U : 2U) : 0U;
				int rc = gl2_dma_install_live_ttbr_locked(pt, mmio_idx, ttbr_off,
									  true, is_dart2_fmt,
									  req_lvl, ttbr);
				if (rc == GL2_PT_ERR_OVERFLOW)
					return gl2_dma_fail_claim(rc, detail_out,
								  GL2_DMA_CLAIM_ERR_PIN_OVF, sid,
								  (uint32_t)ttbr_off, ttbr);
				if (rc != GL2_PT_OK)
					need_quiesce = true;
			}
			if (need_quiesce) {
				if (gl2_dma_zero_verify_reg(pt, r, tcr_off, 0xFFFFFFFFU, sid,
							    GL2_DMA_CLAIM_ERR_TCR_STUCK,
							    detail_out) != GL2_PT_OK ||
				    gl2_dma_zero_verify_reg(pt, r, ttbr_off, GL2_DART2_TTBR_VALID,
							    sid, GL2_DMA_CLAIM_ERR_TTBR_STUCK,
							    detail_out) != GL2_PT_OK)
					return GL2_PT_ERR_ACCES;
				quiesced = true;
				continue;
			}
			if (tcr & GL2_DART2_TCR_REMAP_EN) {
				uint32_t tgt = (tcr >> GL2_DART2_TCR_REMAP_SHIFT) &
					       GL2_DART2_TCR_REMAP_MASK;
				r->remap_targets |= (1ULL << tgt);
			}
		}
		if (quiesced) {
			int64_t prc = gl2_dma_dart2_flush_tlb_all(pt, r);

			if (prc != GL2_PT_OK)
				return gl2_dma_fail_claim((int)prc, detail_out,
							  GL2_DMA_CLAIM_ERR_TLBI_TMO, 0U,
							  (uint32_t)GL2_DART2_TLB_CMD, 0U);
			if (r->state & GL2_DMA_MMIO_S_HAS_CTC) {
				prc = gl2_dma_dart2_flush_ctc(pt, r);
				if (prc != GL2_PT_OK)
					return gl2_dma_fail_claim((int)prc, detail_out,
								  GL2_DMA_CLAIM_ERR_TLBI_TMO, 0U,
								  (uint32_t)GL2_DART2_CTC_FLUSH, 0U);
			}
		}
		return GL2_PT_OK;
	}

	if (r->size >= GL2_DART1_CONFIG + 4ULL) {
		uint32_t cfg = gl2_dma_r_read32(pt, r, GL2_DART1_CONFIG);
		if ((cfg & GL2_DART1_CONFIG_LOCK) != 0U) {
			*hw_locked_out = true;
			return GL2_PT_ERR_OPNOTSUPP;
		}
	}

	uint32_t num_sids = is_usb4_reg ? 64U : 16U;
	uint64_t ttbr_base = is_usb4_reg ? GL2_DART1_USB4_TTBR_BASE : GL2_DART1_TTBR_BASE;

	DMA_NOUNROLL
	for (uint32_t sid = 0; sid < num_sids; sid++) {
		uint64_t tcr_off = GL2_DART1_TCR_BASE + ((uint64_t)sid << 2);

		if (tcr_off + 4ULL > r->size)
			break;
		uint32_t tcr = gl2_dma_r_read32(pt, r, tcr_off);
		if (saw_tcr_out && tcr != 0U)
			*saw_tcr_out = true;
		bool need_quiesce = (tcr & ~GL2_DART1_TCR_ALLOWED_MASK) != 0U ||
				    (force_quiesce && tcr != 0U);

		if (!need_quiesce) {
			DMA_NOUNROLL
			for (uint32_t idx = 0; idx < 4U; idx++) {
				uint64_t ttbr_off = ttbr_base + ((uint64_t)sid << 4) +
						    ((uint64_t)idx << 2);
				if (ttbr_off + 4ULL > r->size)
					break;
				uint32_t ttbr = gl2_dma_r_read32(pt, r, ttbr_off);
				if (ttbr & GL2_DART1_TTBR_VALID) {
					if (saw_ttbr_out)
						*saw_ttbr_out = true;
					if (force_quiesce) {
						need_quiesce = true;
						break;
					}
					int rc = gl2_dma_install_live_ttbr_locked(
						pt, mmio_idx, ttbr_off, false,
						is_dart2_fmt, 2U, ttbr);
					if (rc == GL2_PT_ERR_OVERFLOW)
						return gl2_dma_fail_claim(
							rc, detail_out,
							GL2_DMA_CLAIM_ERR_PIN_OVF, sid,
							(uint32_t)ttbr_off, ttbr);
					if (rc != GL2_PT_OK) {
						need_quiesce = true;
						break;
					}
				}
			}
		}
		if (need_quiesce) {
			if (gl2_dma_zero_verify_reg(pt, r, tcr_off, 0xFFFFFFFFU, sid,
						    GL2_DMA_CLAIM_ERR_TCR_STUCK,
						    detail_out) != GL2_PT_OK)
				return GL2_PT_ERR_ACCES;
			DMA_NOUNROLL
			for (uint32_t idx = 0; idx < 4U; idx++) {
				uint64_t ttbr_off = ttbr_base + ((uint64_t)sid << 4) +
						    ((uint64_t)idx << 2);
				if (ttbr_off + 4ULL > r->size)
					break;
				if (gl2_dma_zero_verify_reg(pt, r, ttbr_off,
							    GL2_DART1_TTBR_VALID, sid,
							    GL2_DMA_CLAIM_ERR_TTBR_STUCK,
							    detail_out) != GL2_PT_OK)
					return GL2_PT_ERR_ACCES;
			}
			/* Drop pins only after TCR and all four TTBRs read back clear. */
			gl2_dma_drop_dart1_sid_pins_locked(pt, mmio_idx, ttbr_base, sid);
			quiesced = true;
			continue;
		}
		if (tcr & GL2_DART1_TCR_REMAP_EN) {
			uint64_t rmap_off = GL2_DART1_REMAP_BASE + (uint64_t)(sid & ~3U);
			uint32_t tgt = (gl2_dma_r_read32(pt, r, rmap_off) >>
					((sid & 3U) * 8U)) & 0xFFU;

			if (tgt < 64U)
				r->remap_targets |= (1ULL << tgt);
		}
	}
	if (quiesced) {
		int64_t prc = gl2_dma_dart_r_poll_clear(pt, r, GL2_DART1_STREAM_CMD,
							GL2_DART1_STREAM_CMD_BUSY);
		if (prc == GL2_PT_OK) {
			uint32_t sel0 = is_usb4_reg ? 0xFFFFFFFFU : 0xFFFFU;

			gl2_dma_r_write32(pt, r, GL2_DART1_STREAM_SEL0, sel0);
			if (is_usb4_reg)
				gl2_dma_r_write32(pt, r, GL2_DART1_STREAM_SEL1, 0xFFFFFFFFU);
			r->stream_select = 0ULL;
			gl2_dma_r_write32(pt, r, GL2_DART1_STREAM_CMD, GL2_DART1_STREAM_CMD_INV);
			prc = gl2_dma_dart_r_poll_clear(pt, r, GL2_DART1_STREAM_CMD,
							GL2_DART1_STREAM_CMD_BUSY);
		}
		if (prc != GL2_PT_OK)
			return gl2_dma_fail_claim((int)prc, detail_out,
						  GL2_DMA_CLAIM_ERR_TLBI_TMO, 0U,
						  (uint32_t)GL2_DART1_STREAM_CMD, 0U);
	}
	return GL2_PT_OK;
}

GL2_UNITY_HELPER void gl2_pt_dma_prepare_sleep(struct gl2_pt_state *pt)
{
	uint32_t cnt = pt->dma.mmio_count;

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < cnt; i++)
		pt->dma.mmio[i].stream_select = 0ULL;
}

static int gl2_dma_read_pmgr_ps_locked(struct gl2_pt_state *pt, uint64_t psreg_pa,
				       uint32_t *val_out)
{
	uint64_t page_pa = psreg_pa & ~GL2_PT_PAGE_MASK;
	uint64_t page_off = psreg_pa & GL2_PT_PAGE_MASK;
	uint32_t mon_va_off = 0U;

	if (page_off > GL2_PT_PAGE_SIZE - 4ULL)
		return GL2_PT_ERR_INVAL;
	int mrc = gl2_dma_map_mon_mmio_locked(pt, page_pa, GL2_PT_PAGE_SIZE, &mon_va_off);

	if (mrc != GL2_PT_OK)
		return mrc;
	*val_out = gl2_dma_hw_read32(pt, GL2_PT_MON_MMIO_VA_BASE + (uint64_t)mon_va_off + page_off,
				     psreg_pa);
	gl2_dma_unmap_mon_mmio_locked(pt, mon_va_off, GL2_PT_PAGE_SIZE);
	gl2_dma_tlbi_all(pt);
	return GL2_PT_OK;
}

static int gl2_dma_dart_adopt_live_locked(struct gl2_pt_state *pt, uint32_t mmio_idx,
					  bool *hw_locked_out, uint64_t *detail_out)
{
	return gl2_dma_dart_adopt_live_ex(pt, mmio_idx, false, hw_locked_out,
					  NULL, NULL, detail_out);
}

static uint32_t gl2_dma_leaf_mmio_union_count(const struct gl2_pt_dma_leaf_mmio *a,
					      uint32_t ac,
					      const struct gl2_pt_dma_leaf_mmio *b,
					      uint32_t bc)
{
	uint32_t i = 0U, j = 0U, out = 0U;
	bool have = false;
	uint64_t cur_end = 0ULL;

	while (i < ac || j < bc) {
		uint64_t s, e;

		if (i < ac && (j >= bc || a[i].pa_base <= b[j].pa_base)) {
			s = a[i].pa_base;
			e = s + (a[i].size - 1ULL);
			i++;
		} else {
			s = b[j].pa_base;
			e = s + (b[j].size - 1ULL);
			j++;
		}
		if (!have || (cur_end < s && (s - cur_end) > 1ULL)) {
			out++;
			have = true;
			cur_end = e;
		} else if (e > cur_end) {
			cur_end = e;
		}
	}
	return out;
}

static bool gl2_dma_leaf_mmio_touches(const struct gl2_pt_dma_leaf_mmio *arr,
				      uint32_t cnt, uint64_t pa_base, uint64_t size)
{
	uint64_t s = pa_base;
	uint64_t e = pa_base + (size - 1ULL);

	for (uint32_t i = 0U; i < cnt; i++) {
		uint64_t as = arr[i].pa_base;
		uint64_t ae = as + (arr[i].size - 1ULL);

		if (ae < s && (s - ae) > 1ULL)
			continue;
		if (e < as && (as - e) > 1ULL)
			break;
		return true;
	}
	return false;
}

/*
 * Keep the 16-entry scratch buffer out of gl2_pt_dma_adopt_finalize_ex()'s
 * stack frame so it does not stack with gl2_dma_rollback_mmio_locked().
 */
GL2_DMA_NOINLINE int
gl2_dma_adopt_set_err(struct gl2_pt_dma_adopt_err *err_out,
		      uint64_t pa, uint32_t code, uint64_t detail)
{
	if (err_out) {
		err_out->pa_base = pa;
		err_out->code = code;
		err_out->detail = detail;
	}
	return GL2_PT_ERR_ACCES;
}

GL2_DMA_NOINLINE int gl2_dma_adopt_map_range_locked(struct gl2_pt_state *pt,
						    uint32_t i, bool ro,
						    uint64_t *mapped_here)
{
	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

	if (r->state & GL2_DMA_MMIO_S_MON_MAPPED)
		return GL2_PT_OK;
	uint32_t mon_va_off = 0U;
	int mrc = gl2_dma_map_mon_mmio_ex_locked(pt, r->pa_base, r->size, ro,
						 &mon_va_off);
	if (mrc == GL2_PT_OK) {
		r->mon_va_off = mon_va_off;
		r->state |= GL2_DMA_MMIO_S_MON_MAPPED;
		mapped_here[i >> 6] |= (1ULL << (i & 63U));
	}
	return mrc;
}

GL2_DMA_NOINLINE void gl2_dma_adopt_unmap_if_here_locked(struct gl2_pt_state *pt,
							 uint32_t i,
							 uint64_t *mapped_here,
							 bool do_tlbi)
{
	uint64_t bit = 1ULL << (i & 63U);

	if ((mapped_here[i >> 6] & bit) == 0ULL)
		return;
	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

	gl2_dma_unmap_mon_mmio_locked(pt, r->mon_va_off, r->size);
	if (do_tlbi)
		gl2_dma_tlbi_all(pt);
	r->mon_va_off = 0U;
	r->state &= ~GL2_DMA_MMIO_S_MON_MAPPED;
	mapped_here[i >> 6] &= ~bit;
}

GL2_DMA_NOINLINE void gl2_dma_adopt_demote_defer_locked(struct gl2_pt_state *pt,
							uint32_t i,
							uint64_t *mapped_here,
							uint16_t extra_clr,
							uint8_t reason,
							bool clr_ver)
{
	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

	if (mapped_here)
		gl2_dma_adopt_unmap_if_here_locked(pt, i, mapped_here, true);
	r->state = (uint16_t)((r->state & ~(GL2_DMA_MMIO_S_DEFER_USB | extra_clr)) |
			      GL2_DMA_MMIO_S_UNMEDIATED);
	r->reason = reason;
	if (clr_ver)
		__atomic_store_n(&pt->dma.mmio_version[i], 0U, __ATOMIC_RELEASE);
}

#ifndef GL2_CLANG_SINGLE
#define GL2_CLANG_SINGLE
#endif

static __attribute__((noinline)) void
gl2_dma_adopt_merge_defer_leaves_locked(struct gl2_pt_state *pt, uint32_t cnt,
					const uint64_t *defer_seen,
					uint64_t *mapped_here)
{
	uint32_t dcnt = pt->dma.defer_leaf_count;

	if (dcnt > GL2_PT_MAX_DMA_DEFER_LEAF)
		dcnt = GL2_PT_MAX_DMA_DEFER_LEAF;
	for (uint32_t i = 0; i < cnt; i++) {
		if ((defer_seen[i >> 6] & (1ULL << (i & 63U))) == 0ULL)
			continue;
		struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->state & GL2_DMA_MMIO_S_UNMEDIATED)
			continue;
		struct gl2_pt_dma_leaf_mmio tmp[GL2_PT_MAX_DMA_DEFER_LEAF];
		uint32_t done_mask = 0U;
		uint32_t tcnt = 0U;
		bool bad = false;
		uint8_t reason = GL2_DMA_INV_REASON_UNMED_FAULT;
		uint8_t group = pt->dma.usb_group[i];

		/* The first bank owns all conditional leaves for this controller.
		 * Check every bank before adding them. A failed merge at the
		 * first bank is visible to all later members of the group.
		 */
		if (group) {
			for (uint32_t j = 0; j < cnt; j++) {
				if (pt->dma.usb_group[j] == group &&
				    (pt->dma.mmio[j].state & GL2_DMA_MMIO_S_UNMEDIATED)) {
					bad = true;
					reason = pt->dma.mmio[j].reason;
					break;
				}
			}
		}
		for (uint32_t k = 0; !bad && k < dcnt; k++) {
			const struct gl2_pt_dma_defer_leaf *dl = &pt->dma.defer_leaf_mmio[k];

			if (dl->mmio_idx != i)
				continue;
			if (gl2_pt_dma_leaf_mmio_insert(tmp, &tcnt,
							GL2_PT_MAX_DMA_DEFER_LEAF,
							dl->pa_base, dl->size) != 0) {
				bad = true;
				break;
			}
		}
		if (tcnt == 0U && !bad)
			continue;
		uint32_t lcnt = pt->dma.leaf_mmio_count;

		if (!bad && (lcnt > GL2_PT_MAX_DMA_LEAF_MMIO ||
			     gl2_dma_leaf_mmio_union_count(pt->dma.leaf_mmio, lcnt,
							   tmp, tcnt) >
			     GL2_PT_MAX_DMA_LEAF_MMIO))
			bad = true;
		if (!bad) {
			/*
			 * Insert overlapping/adjacent ranges first so bridging
			 * entries shrink leaf_mmio_count before any disjoint
			 * insertion grows it, avoiding transient overflow.
			 */
			for (uint32_t m = 0U; m < tcnt; m++) {
				if (gl2_dma_leaf_mmio_touches(pt->dma.leaf_mmio,
							      pt->dma.leaf_mmio_count,
							      tmp[m].pa_base, tmp[m].size)) {
					if (gl2_pt_dma_leaf_mmio_insert(pt->dma.leaf_mmio,
									&pt->dma.leaf_mmio_count,
									GL2_PT_MAX_DMA_LEAF_MMIO,
									tmp[m].pa_base,
									tmp[m].size) != 0) {
						bad = true;
						break;
					}
					done_mask |= (1U << m);
				}
			}
			for (uint32_t m = 0U; !bad && m < tcnt; m++) {
				if ((done_mask & (1U << m)) == 0U &&
				    gl2_pt_dma_leaf_mmio_insert(pt->dma.leaf_mmio,
								&pt->dma.leaf_mmio_count,
								GL2_PT_MAX_DMA_LEAF_MMIO,
								tmp[m].pa_base,
								tmp[m].size) != 0)
					bad = true;
			}
		}
		if (bad) {
			gl2_dma_adopt_demote_defer_locked(
				pt, i, mapped_here,
				(uint16_t)(GL2_DMA_MMIO_S_PROBED |
					   GL2_DMA_MMIO_S_ADOPTED |
					   GL2_DMA_MMIO_S_HAS_CTC),
				reason, true);
			pt->dma.mmio_probe_flags[i] &=
				(uint8_t)~GL2_DMA_PROBE_F_ADOPT_PROMOTED;
		}
	}
}

static __attribute__((noinline)) int gl2_dma_map_usb_pd_locked(struct gl2_pt_state *pt, uint32_t idx);
static __attribute__((noinline)) int64_t gl2_dma_uat_adopt_finalize_locked(struct gl2_pt_state *pt,
						 struct gl2_pt_dma_adopt_err *err_out);

GL2_UNITY_HELPER int64_t gl2_pt_dma_adopt_finalize_ex(struct gl2_pt_state *pt,
				     struct gl2_pt_dma_adopt_err *err_out)
{
	uint32_t cnt = pt->dma.mmio_count;
	uint32_t pd_total = pt->dma.pd_psreg_count;
	uint32_t orig_next_slot = pt->dma.mon_mmio_next_slot;
	uint64_t mapped_here[2] = { 0ULL, 0ULL };
	uint64_t defer_seen[2] = { 0ULL, 0ULL };
	uint16_t *orig_state = pt->dma.adopt_orig_state;
	uint8_t *orig_reason = pt->dma.adopt_orig_reason;
	uint8_t *orig_pflags = pt->dma.adopt_orig_pflags;

	if (err_out)
		gl2_sep_zero(err_out, sizeof(*err_out));
	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	if (pd_total > GL2_PT_MAX_DMA_PD_REGS)
		return gl2_dma_adopt_set_err(err_out, 0ULL,
					     GL2_DMA_ADOPT_ERR_PD_TOTAL, pd_total);

	for (uint32_t i = 0; i < cnt; i++) {
		struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		bool is_defer_usb = (r->kind == GL2_PT_DMA_MMIO_KIND_DART) &&
				    ((r->state & GL2_DMA_MMIO_S_DEFER_USB) != 0U);

		/* Checked last, below, once nothing else in this call can fail. */
		if (r->kind == GL2_PT_DMA_MMIO_KIND_CPU_RESET)
			continue;
		if (!(r->state & GL2_DMA_MMIO_S_BOOT_INV) ||
		    (r->state & GL2_DMA_MMIO_S_RO_ONLY) ||
		    ((r->state & GL2_DMA_MMIO_S_UNMEDIATED) && !is_defer_usb))
			continue;
		if (is_defer_usb) {
			defer_seen[i >> 6] |= (1ULL << (i & 63U));
			orig_state[i] = r->state;
			orig_reason[i] = r->reason;
			orig_pflags[i] = pt->dma.mmio_probe_flags[i];
			pt->dma.mmio_probe_flags[i] |= (uint8_t)GL2_DMA_PROBE_F_ADOPT_RAN;
			if (pt->dma.mmio_probe_flags[i] & GL2_DMA_PROBE_F_USB_RETAINED) {
				gl2_dma_adopt_demote_defer_locked(
					pt, i, NULL, 0U,
					(uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB, true);
				continue;
			}
		}

		if (r->kind == GL2_PT_DMA_MMIO_KIND_SART ||
		    r->kind == GL2_PT_DMA_MMIO_KIND_SEP_MBOX) {
			if (gl2_dma_adopt_map_range_locked(pt, i, false,
							   mapped_here) != GL2_PT_OK) {
				(void)gl2_dma_adopt_set_err(err_out, r->pa_base,
							    GL2_DMA_ADOPT_ERR_MON_MAP, 0ULL);
				goto fail;
			}
			if (r->kind == GL2_PT_DMA_MMIO_KIND_SEP_MBOX) {
				r->state |= GL2_DMA_MMIO_S_READY;
			} else if (gl2_dma_sart_snapshot_boot_locked(pt, i) != GL2_PT_OK) {
				(void)gl2_dma_adopt_set_err(err_out, r->pa_base,
							    GL2_DMA_ADOPT_ERR_SART_SNAP, 0ULL);
				goto fail;
			}
			continue;
		}

		if (r->kind != GL2_PT_DMA_MMIO_KIND_DART ||
		    (r->state & GL2_DMA_MMIO_S_READY))
			continue;

		bool usb_fabric = gl2_usb_pd_tracked(&pt->dma.usb_pd[i]);

		if ((usb_fabric && r->pd_count > GL2_PT_PROBE_MAX_PDS) ||
		    (is_defer_usb && !r->pd_count)) {
			if (is_defer_usb) {
				gl2_dma_adopt_demote_defer_locked(
					pt, i, NULL, 0U,
					(uint8_t)GL2_DMA_INV_REASON_UNMED_POWER_FAIL, false);
				continue;
			}
			goto fail;
		}
		if ((uint32_t)r->pd_start > pd_total ||
		    (uint32_t)r->pd_count > pd_total - (uint32_t)r->pd_start) {
			if (is_defer_usb) {
				gl2_dma_adopt_demote_defer_locked(
					pt, i, NULL, 0U,
					(uint8_t)GL2_DMA_INV_REASON_UNMED_POWER_FAIL, false);
				continue;
			}
			(void)gl2_dma_adopt_set_err(
				err_out, r->pa_base, GL2_DMA_ADOPT_ERR_PD_BOUNDS,
				((uint64_t)r->pd_count << 32) | r->pd_start);
			goto fail;
		}

		uint32_t n_pwrgate = 0U;
		bool any_nonactive = false;
		bool pd_read_err = false;
		uint64_t packed_pd = ((uint64_t)r->pd_count) << 32;

		for (uint32_t k = 0; k < (uint32_t)r->pd_count; k++) {
			uint32_t pwr = 0U;
			uint64_t ps_pa = pt->dma.pd_psregs[(uint32_t)r->pd_start + k];

			if (gl2_dma_read_pmgr_ps_locked(pt, ps_pa, &pwr) != GL2_PT_OK) {
				if (is_defer_usb) {
					pd_read_err = true;
					break;
				}
				(void)gl2_dma_adopt_set_err(
					err_out, r->pa_base, GL2_DMA_ADOPT_ERR_PD_READ,
					packed_pd | ((uint64_t)k << 48));
				goto fail;
			}
			uint32_t actual = (pwr >> 4) & 0xFU;

			if (k < 8U)
				packed_pd |= ((uint64_t)actual) << (4U * k);
			if (usb_fabric) {
				pt->dma.usb_adopt_ps[r->pd_start + k] = pwr;
				continue;
			}
			if (actual == 0U)
				n_pwrgate++;
			else if (actual != 0xFU)
				any_nonactive = true;
		}
		enum gl2_usb_power power = GL2_USB_ACTIVE;

		if (usb_fabric && !pd_read_err)
			power = gl2_pt_usb_power(&pt->dma.usb_adopt_ps[r->pd_start],
						 r->pd_count, pt->dma.usb_pd[i], NULL);
		if (pd_read_err || any_nonactive || power == GL2_USB_UNSAFE) {
			if (is_defer_usb) {
				gl2_dma_adopt_demote_defer_locked(
					pt, i, NULL, 0U,
					(uint8_t)GL2_DMA_INV_REASON_UNMED_POWER_FAIL, false);
				continue;
			}
			(void)gl2_dma_adopt_set_err(err_out, r->pa_base,
						    GL2_DMA_ADOPT_ERR_PD_NONACTIVE, packed_pd);
			goto fail;
		}
		if (power == GL2_USB_GATED ||
		    (r->pd_count > 0U && n_pwrgate == (uint32_t)r->pd_count)) {
			if (is_defer_usb) {
				if (gl2_pt_scan_pt_for_mmio_alias(pt, 0U, r->pa_base, r->size)) {
					gl2_dma_adopt_demote_defer_locked(
						pt, i, NULL, 0U,
						(uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB, false);
				} else {
					r->state = (uint16_t)(r->state &
							      ~(GL2_DMA_MMIO_S_UNMEDIATED |
								GL2_DMA_MMIO_S_DEFER_USB));
					r->reason = (uint8_t)GL2_DMA_INV_REASON_MEDIATED;
					pt->dma.mmio_probe_flags[i] |=
						(uint8_t)(GL2_DMA_PROBE_F_ADOPT_PROMOTED |
							  GL2_DMA_PROBE_F_ADOPT_GATED);
				}
			}
			continue;
		}
		if (n_pwrgate > 0U) {
			if (is_defer_usb) {
				gl2_dma_adopt_demote_defer_locked(
					pt, i, NULL, 0U,
					(uint8_t)GL2_DMA_INV_REASON_UNMED_POWER_FAIL, false);
				continue;
			}
			(void)gl2_dma_adopt_set_err(err_out, r->pa_base,
						    GL2_DMA_ADOPT_ERR_PD_MIXED, packed_pd);
			goto fail;
		}

		if (gl2_dma_adopt_map_range_locked(pt, i, false, mapped_here) != GL2_PT_OK) {
			if (is_defer_usb) {
				gl2_dma_adopt_demote_defer_locked(
					pt, i, NULL, 0U,
					(uint8_t)GL2_DMA_INV_REASON_UNMED_FAULT, false);
				continue;
			}
			(void)gl2_dma_adopt_set_err(err_out, r->pa_base,
						    GL2_DMA_ADOPT_ERR_MON_MAP, 0ULL);
			goto fail;
		}

		bool hw_locked = false;
		bool saw_tcr = false;
		bool saw_ttbr = false;
		int drc = gl2_dma_dart_adopt_live_ex(pt, i, is_defer_usb, &hw_locked,
						     &saw_tcr, &saw_ttbr, NULL);
		if (is_defer_usb) {
			if (saw_tcr)
				pt->dma.mmio_probe_flags[i] |=
					(uint8_t)GL2_DMA_PROBE_F_ADOPT_SAW_TCR;
			if (saw_ttbr)
				pt->dma.mmio_probe_flags[i] |=
					(uint8_t)GL2_DMA_PROBE_F_ADOPT_SAW_TTBR;
		}
		if (drc != GL2_PT_OK) {
			if (is_defer_usb) {
				gl2_dma_rollback_mmio_locked(pt, i);
				gl2_dma_adopt_demote_defer_locked(
					pt, i, mapped_here, GL2_DMA_MMIO_S_HAS_CTC,
					(uint8_t)(hw_locked ?
						  GL2_DMA_INV_REASON_UNMED_LOCKED :
						  GL2_DMA_INV_REASON_UNMED_FAULT),
					true);
				continue;
			}
			(void)gl2_dma_adopt_set_err(
				err_out, r->pa_base, GL2_DMA_ADOPT_ERR_DART_LIVE,
				packed_pd | (hw_locked ? (1ULL << 63) : 0ULL));
			goto fail;
		}
		if (is_defer_usb) {
			if (gl2_pt_scan_pt_for_mmio_alias(pt, 0U, r->pa_base, r->size)) {
				gl2_dma_adopt_demote_defer_locked(
					pt, i, mapped_here, GL2_DMA_MMIO_S_HAS_CTC,
					(uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB, true);
				continue;
			}
			r->state = (uint16_t)((r->state & ~(GL2_DMA_MMIO_S_UNMEDIATED |
							    GL2_DMA_MMIO_S_DEFER_USB)) |
					      GL2_DMA_MMIO_S_PROBED | GL2_DMA_MMIO_S_ADOPTED);
			r->reason = (uint8_t)((saw_tcr || saw_ttbr) ?
					      GL2_DMA_INV_REASON_MEDIATED_QUIESCED :
					      GL2_DMA_INV_REASON_MEDIATED);
			pt->dma.mmio_probe_flags[i] |= (uint8_t)GL2_DMA_PROBE_F_ADOPT_PROMOTED;
			continue;
		}
		r->state |= GL2_DMA_MMIO_S_ADOPTED;
	}

	/*
	 * Finish USB groups even without conditional leaves. A failed bank
	 * or leaf merge leaves the controller unmediated before publication.
	 */
	if (defer_seen[0] || defer_seen[1])
		gl2_dma_adopt_merge_defer_leaves_locked(pt, cnt, defer_seen, mapped_here);

	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->kind == GL2_PT_DMA_MMIO_KIND_DART &&
		    !(r->state & (GL2_DMA_MMIO_S_UNMEDIATED | GL2_DMA_MMIO_S_RO_ONLY)) &&
		    gl2_usb_pd_tracked(&pt->dma.usb_pd[i])) {
			if (gl2_dma_map_usb_pd_locked(pt, i) != GL2_PT_OK) {
				(void)gl2_dma_adopt_set_err(err_out, r->pa_base,
							    GL2_DMA_ADOPT_ERR_MON_MAP, 0ULL);
				goto fail;
			}
		}
	}

	if (gl2_dma_uat_adopt_finalize_locked(pt, err_out) != GL2_PT_OK)
		goto fail;

	for (uint32_t i = 0; i < cnt; i++) {
		struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->kind != GL2_PT_DMA_MMIO_KIND_CPU_RESET)
			continue;
		uint32_t rv_cnt = pt->dma.reset_vec_count;
		uint32_t rv_seen = 0U;

		if (rv_cnt > GL2_PT_MAX_CPUS)
			rv_cnt = GL2_PT_MAX_CPUS;
		if (gl2_dma_adopt_map_range_locked(pt, i, true, mapped_here) != GL2_PT_OK) {
			(void)gl2_dma_adopt_set_err(err_out, r->pa_base,
						    GL2_DMA_ADOPT_ERR_MON_MAP, 0ULL);
			goto fail;
		}
		for (uint32_t k = 0; k < rv_cnt; k++) {
			const struct gl2_pt_dma_reset_vec *rv = &pt->dma.reset_vecs[k];

			if (rv->reg_pa < r->pa_base ||
			    rv->reg_pa - r->pa_base > (uint64_t)r->size - 8ULL)
				continue;
			rv_seen++;

			uint64_t off = rv->reg_pa - r->pa_base;
			uint64_t cur = gl2_dma_hw_read64(pt, gl2_dma_range_mon_va(r, off),
							 rv->reg_pa);

			if ((cur & rv->mask) != rv->value) {
				(void)gl2_dma_adopt_set_err(err_out, rv->reg_pa,
							    GL2_DMA_ADOPT_ERR_RESET_VECTOR, cur);
				goto fail;
			}
		}
		if (rv_seen == 0U) {
			(void)gl2_dma_adopt_set_err(err_out, r->pa_base,
						    GL2_DMA_ADOPT_ERR_RESET_VECTOR, 0ULL);
			goto fail;
		}
	}
	return GL2_PT_OK;
fail:
	for (uint32_t j = 0; j < cnt; j++) {
		struct gl2_pt_dma_mmio_range *rj = &pt->dma.mmio[j];

		if ((defer_seen[j >> 6] & (1ULL << (j & 63U))) != 0ULL) {
			gl2_dma_rollback_mmio_locked(pt, j);
			rj->state = orig_state[j];
			rj->reason = orig_reason[j];
			pt->dma.mmio_probe_flags[j] = orig_pflags[j];
			__atomic_store_n(&pt->dma.mmio_version[j], 0U, __ATOMIC_RELEASE);
		} else if (rj->kind == GL2_PT_DMA_MMIO_KIND_SART) {
			gl2_dma_rollback_sart_pins_locked(pt, j);
			rj->state &= ~GL2_DMA_MMIO_S_SART_SNAP;
		} else if (rj->kind == GL2_PT_DMA_MMIO_KIND_DART &&
			   !(rj->state & GL2_DMA_MMIO_S_READY)) {
			gl2_dma_rollback_mmio_locked(pt, j);
			rj->state &= ~(GL2_DMA_MMIO_S_HAS_CTC | GL2_DMA_MMIO_S_ADOPTED);
			__atomic_store_n(&pt->dma.mmio_version[j], 0U, __ATOMIC_RELEASE);
		}
		gl2_dma_adopt_unmap_if_here_locked(pt, j, mapped_here, false);
	}
	pt->dma.mon_mmio_next_slot = orig_next_slot;
	gl2_dma_tlbi_all(pt);
	return GL2_PT_ERR_ACCES;
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_adopt_finalize(struct gl2_pt_state *pt)
{
	return gl2_pt_dma_adopt_finalize_ex(pt, NULL);
}

/*
 * Map only the USB dependencies used to gate register access. These mappings
 * live for the inventory lifetime, including across failed claim retries.
 * Publish them before READY so writes need no mapping changes or TLBI.
 */
static __attribute__((noinline)) int gl2_dma_map_usb_pd_locked(struct gl2_pt_state *pt, uint32_t mmio_idx)
{
	const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];

	for (uint32_t k = 0; k < r->pd_count; k++) {
		uint32_t idx = r->pd_start + k;
		uint64_t pa = pt->dma.pd_psregs[idx];
		uint32_t off;

		if ((pt->dma.usb_pd[mmio_idx].firmware & (1U << k)) || pt->dma.pd_mon_slot[idx])
			continue;
		int rc = gl2_dma_map_mon_mmio_ex_locked(pt, pa & ~GL2_PT_PAGE_MASK,
							GL2_PT_PAGE_SIZE, true, &off);

		if (rc != GL2_PT_OK)
			return rc;
		pt->dma.pd_mon_slot[idx] = (uint16_t)((off >> GL2_PT_PAGE_SHIFT) + 1U);
	}
	return GL2_PT_OK;
}

#ifdef GL2_PTMON_UNITY
#define gl2_pt_dma_hib_map_usb_pd gl2_dma_map_usb_pd_locked
#else
GL2_UNITY_HELPER int gl2_pt_dma_hib_map_usb_pd(struct gl2_pt_state *pt, uint32_t mmio_idx)
{
	return gl2_dma_map_usb_pd_locked(pt, mmio_idx);
}
#endif

GL2_DMA_NOINLINE bool
gl2_dma_read_pd_word(const struct gl2_pt_state *pt, uint32_t idx,
		     uint64_t *pa_out, uint32_t *word_out)
{
	uint32_t slot = pt->dma.pd_mon_slot[idx];

	if (!slot)
		return false;
	uint64_t pa = pt->dma.pd_psregs[idx];
	uint64_t va = GL2_PT_MON_MMIO_VA_BASE + ((slot - 1U) << GL2_PT_PAGE_SHIFT) +
		      (pa & GL2_PT_PAGE_MASK);
	if (pa_out)
		*pa_out = pa;
	*word_out = gl2_dma_hw_read32(pt, va, pa);
	return true;
}

static bool gl2_dma_usb_active(const struct gl2_pt_state *pt, uint32_t mmio_idx,
			       uint32_t reason, uint64_t *detail_out)
{
	const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];

	/* Check the direct domain last, closest to the register access. */
	for (uint32_t k = r->pd_count; k-- > 0U;) {
		if (pt->dma.usb_pd[mmio_idx].firmware & (1U << k))
			continue;
		uint32_t idx = r->pd_start + k;
		uint64_t pa = 0ULL;
		uint32_t word = 0U;

		if (!gl2_dma_read_pd_word(pt, idx, &pa, &word))
			return false;

		if (!gl2_usb_ps_active(word)) {
			if (detail_out)
				*detail_out = gl2_dma_claim_detail(reason, k, pa & GL2_PT_PAGE_MASK,
								   word);
			return false;
		}
	}
	return true;
}

static __attribute__((noinline)) void
gl2_dma_reap_one_pwrgated_usb_locked(struct gl2_pt_state *pt, uint32_t m)
{
	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[m];

	if (!gl2_usb_pd_tracked(&pt->dma.usb_pd[m]) ||
	    !(r->state & GL2_DMA_MMIO_S_READY) ||
	    r->pd_count == 0U || (pt->dma.usb_pd[m].firmware & 1U))
		return;
	uint32_t word0 = 0U;

	if (!gl2_dma_read_pd_word(pt, r->pd_start, NULL, &word0))
		return;

	if ((word0 & (GL2_USB_PS_ACTUAL | GL2_USB_PS_UNSTABLE)) == 0U) {
		gl2_dma_rollback_mmio_locked(pt, m);
		__atomic_store_n(&r->state,
				 (uint16_t)(r->state & ~GL2_DMA_MMIO_S_READY),
				 __ATOMIC_RELEASE);
	}
}

static inline void
gl2_dma_reap_pwrgated_usb_locked(struct gl2_pt_state *pt)
{
	uint32_t cnt = pt->dma.mmio_count;

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t m = 0; m < cnt; m++)
		gl2_dma_reap_one_pwrgated_usb_locked(pt, m);
}

static void gl2_dma_check_usb_hw_reset_locked(struct gl2_pt_state *pt, uint32_t idx)
{
	const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[idx];
	bool is_t8110 = (r->flags & GL2_PT_DART_MMIO_F_T8110) != 0U;

	if (!(r->state & GL2_DMA_MMIO_S_MON_MAPPED))
		return;
	DMA_NOUNROLL
	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t e = pt->dma.ttbr_pins[s];

		if (!(e & GL2_TTBR_PIN_USED) || (e & GL2_TTBR_PIN_ZOMBIE))
			continue;
		if (((e & GL2_TTBR_PIN_IDX_MASK) >> GL2_TTBR_PIN_IDX_SHIFT) != idx)
			continue;
		uint64_t off = (e & GL2_TTBR_PIN_OFF_MASK) >> GL2_TTBR_PIN_OFF_SHIFT;
		uint32_t hw = gl2_dma_r_read32(pt, r, off);
		bool valid = is_t8110 ? ((hw & GL2_DART2_TTBR_VALID) != 0U) :
					((hw & GL2_DART1_TTBR_VALID) != 0U);
		uint64_t hw_pa = is_t8110 ? (((uint64_t)(hw >> 2)) << 14) :
					    (((uint64_t)(hw & 0x7FFFFFFFU)) << 12);

		if (!valid || hw_pa != gl2_dma_pfn_to_pa(pt, e >> GL2_TTBR_PIN_PFN_SHIFT)) {
			gl2_dma_rollback_mmio_locked(pt, idx);
			return;
		}
	}
}

static int64_t gl2_dma_register_mmio_common(struct gl2_pt_state *pt, uint32_t cpu_id,
					    uint64_t pa_base, uint64_t size,
					    uint32_t kind, uint32_t flags,
					    uint64_t *detail_out)
{
	if (detail_out)
		*detail_out = 0ULL;
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if (size == 0 || size > 0xFFFF0000ULL || (pa_base & GL2_PT_PAGE_MASK) != 0 ||
	    (size & GL2_PT_PAGE_MASK) != 0 ||
	    pa_base > UINT64_MAX - (size - 1ULL))
		return GL2_PT_ERR_INVAL;
	if (gl2_dma_overlaps_protected(pt, pa_base, size, true))
		return GL2_PT_ERR_ACCES;

	gl2_dma_reg_lock_acquire(pt, cpu_id);
	gl2_dma_lock_acquire(pt, cpu_id);

	uint32_t cnt = pt->dma.mmio_count;

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;

	int match_idx = -1;

	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (!(r->state & GL2_DMA_MMIO_S_BOOT_INV))
			continue;
		if (r->pa_base == pa_base && r->size == size && r->kind == kind) {
			if (r->state & (GL2_DMA_MMIO_S_UNMEDIATED | GL2_DMA_MMIO_S_RO_ONLY))
				return gl2_dma_reg_unlock_ret(pt, GL2_PT_ERR_OPNOTSUPP);
			if (r->flags != flags)
				return gl2_dma_reg_unlock_ret(
					pt, gl2_dma_fail_claim(GL2_PT_ERR_ACCES, detail_out,
							       GL2_DMA_CLAIM_ERR_FLAGS,
							       0U, 0U, r->flags));
			match_idx = (int)i;
			break;
		}
	}

	if (match_idx < 0) {
		/* Claim-only: refuse any window not in the loader-built boot inventory */
		return gl2_dma_reg_unlock_ret(
			pt, gl2_dma_fail_claim(GL2_PT_ERR_ACCES, detail_out,
					       GL2_DMA_CLAIM_ERR_NOT_IN_INV, 0U, 0U, 0U));
	}

	uint32_t idx = (uint32_t)match_idx;
	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[idx];
	bool usb_fabric = (kind == GL2_PT_DMA_MMIO_KIND_DART) &&
			  gl2_usb_pd_tracked(&pt->dma.usb_pd[idx]);

	if ((r->state & GL2_DMA_MMIO_S_READY) && !usb_fabric)
		return gl2_dma_reg_unlock_ret(pt, GL2_PT_OK);

	if (usb_fabric) {
		int rc = gl2_dma_map_usb_pd_locked(pt, idx);

		if (rc != GL2_PT_OK)
			return gl2_dma_reg_unlock_ret(pt, rc);
		if (r->state & GL2_DMA_MMIO_S_READY) {
			if (!gl2_dma_usb_active(pt, idx, GL2_DMA_CLAIM_ERR_USB_POWER,
						detail_out)) {
				/*
				 * Drop TTBR/TLBI pins and S_READY only when the direct
				 * USB power domain is stably power-gated (ACTUAL == 0).
				 * A merely clock-gated domain keeps hardware TTBR live.
				 */
				gl2_dma_reap_one_pwrgated_usb_locked(pt, idx);
				return gl2_dma_reg_unlock_ret(pt, GL2_PT_ERR_ACCES);
			}
			gl2_dma_check_usb_hw_reset_locked(pt, idx);
			r->state &= ~GL2_DMA_MMIO_S_READY;
		}
	}

	bool had_adopted = (r->state & GL2_DMA_MMIO_S_ADOPTED) != 0U;
	bool mapped_here = false;
	uint32_t mon_va_off = r->mon_va_off;

	if (!(r->state & GL2_DMA_MMIO_S_MON_MAPPED)) {
		int mrc = gl2_dma_map_mon_mmio_locked(pt, pa_base, size, &mon_va_off);

		if (mrc != GL2_PT_OK)
			return gl2_dma_reg_unlock_ret(
				pt, gl2_dma_fail_claim(mrc, detail_out,
						       GL2_DMA_CLAIM_ERR_MON_MAP,
						       0U, 0U, (uint32_t)(-mrc)));
		r->mon_va_off = mon_va_off;
		r->state |= GL2_DMA_MMIO_S_MON_MAPPED;
		mapped_here = true;
	}

	bool had_sart_snap = (r->state & GL2_DMA_MMIO_S_SART_SNAP) != 0U;

	__atomic_store_n(&r->state, (uint16_t)(r->state | GL2_DMA_MMIO_S_SCANNING),
			 __ATOMIC_RELEASE);
	gl2_dma_lock_release(pt);

	/*
	 * Flush kernel TLBs BEFORE scanning all existing typed PT/S2_PT/DART_PT
	 * tables for any writable Stage-1, Stage-2, or DART_PT alias. The entry
	 * already has BOOT_INV set (protected from ADOPT on) and S_READY clear
	 * (unusable for WRITE_MMIO32) until the scan and live-state check pass.
	 */
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	int64_t fail_rc = GL2_PT_OK;

	gl2_dma_tlbi_all(pt);
	if (gl2_pt_scan_pt_for_mmio_alias(pt, cpu_id, pa_base, size))
		fail_rc = gl2_dma_fail_claim(GL2_PT_ERR_BUSY, detail_out,
					     GL2_DMA_CLAIM_ERR_ALIAS, 0U, 0U, 0U);

	bool hw_locked = false;

	gl2_dma_lock_acquire(pt, cpu_id);
	if (fail_rc == GL2_PT_OK) {
		if (kind == GL2_PT_DMA_MMIO_KIND_DART) {
			if (usb_fabric && !gl2_dma_usb_active(pt, idx, GL2_DMA_CLAIM_ERR_USB_POWER,
							    detail_out)) {
				fail_rc = GL2_PT_ERR_ACCES;
			} else {
				fail_rc = gl2_dma_dart_adopt_live_locked(pt, idx, &hw_locked, detail_out);
				if (usb_fabric && !gl2_dma_usb_active(pt, idx, GL2_DMA_CLAIM_ERR_USB_RECHECK,
								    detail_out))
					fail_rc = GL2_PT_ERR_ACCES;
			}
		} else if (kind == GL2_PT_DMA_MMIO_KIND_SART && !had_sart_snap) {
			fail_rc = gl2_dma_sart_snapshot_boot_locked(pt, idx);
			if (fail_rc != GL2_PT_OK)
				(void)gl2_dma_fail_claim(0, detail_out,
							 GL2_DMA_CLAIM_ERR_SART_SNAP,
							 0U, 0U, (uint32_t)(-fail_rc));
		}
	}
	if (fail_rc != GL2_PT_OK) {
		bool downgraded_unmed = hw_locked && !usb_fabric && !(r->state & GL2_DMA_MMIO_S_PROBED);

		if ((kind == GL2_PT_DMA_MMIO_KIND_SART && had_sart_snap) ||
		    (kind == GL2_PT_DMA_MMIO_KIND_DART && !downgraded_unmed)) {
			/*
			 * Keep TTBR pins for streams that were not quiesced while the
			 * entry stays mediated, including pins installed before a
			 * later-stream failure on an IOMMU that ADOPT skipped as
			 * fully power-gated.
			 */
			r->remap_targets = 0ULL;
			r->stream_select = 0ULL;
		} else {
			gl2_dma_rollback_mmio_locked(pt, idx);
			r->state &= ~(GL2_DMA_MMIO_S_SART_SNAP | GL2_DMA_MMIO_S_ADOPTED);
		}
		if (mapped_here) {
			gl2_dma_unmap_mon_mmio_locked(pt, mon_va_off, size);
			gl2_dma_tlbi_all(pt);
			r->mon_va_off = 0U;
			r->state &= ~GL2_DMA_MMIO_S_MON_MAPPED;
		}
		uint16_t clr_mask = (uint16_t)(GL2_DMA_MMIO_S_SCANNING |
					       GL2_DMA_MMIO_S_READY);

		if (!had_adopted || downgraded_unmed) {
			clr_mask |= (uint16_t)GL2_DMA_MMIO_S_HAS_CTC;
			__atomic_store_n(&pt->dma.mmio_version[idx], 0U, __ATOMIC_RELEASE);
		}
		uint16_t fail_st = (uint16_t)(r->state & ~clr_mask);
		if (hw_locked) {
			/*
			 * USB fabric entries stay protected even if gated at both
			 * handoffs. Only an ordinary, unprobed DART can downgrade.
			 */
			if (downgraded_unmed)
				fail_st |= GL2_DMA_MMIO_S_UNMEDIATED;
			else
				fail_rc = GL2_PT_ERR_ACCES;
			r->reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LOCKED_CLAIM;
		}
		__atomic_store_n(&r->state, fail_st, __ATOMIC_RELEASE);
		gl2_dma_lock_release(pt);
		gl2_dma_reg_lock_release(pt);
		gl2_dma_tlbi_all(pt);
		return fail_rc;
	}
	uint16_t ready_st = (r->state & ~GL2_DMA_MMIO_S_SCANNING) | GL2_DMA_MMIO_S_READY;

	__atomic_store_n(&r->state, ready_st, __ATOMIC_RELEASE);
	gl2_dma_lock_release(pt);

	gl2_dma_reg_lock_release(pt);
	gl2_dma_tlbi_all(pt);
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_register_mmio_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t pa_base, uint64_t size,
					 uint64_t flags, uint64_t *detail_out)
{
	if (detail_out)
		*detail_out = 0ULL;
	if ((flags & ~GL2_PT_DART_MMIO_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	/* T8110 and T8020_USB4 describe mutually exclusive register layouts */
	if ((flags & GL2_PT_DART_MMIO_F_T8110) && (flags & GL2_PT_DART_MMIO_F_T8020_USB4))
		return GL2_PT_ERR_INVAL;
	return gl2_dma_register_mmio_common(pt, cpu_id, pa_base, size,
					    GL2_PT_DMA_MMIO_KIND_DART,
					    (uint32_t)flags, detail_out);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t size,
				      uint64_t flags)
{
	return gl2_pt_dma_dart_register_mmio_ex(pt, cpu_id, pa_base, size,
						flags, NULL);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_sart_register_mmio_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t pa_base, uint64_t size,
					 uint64_t flags, uint64_t *detail_out)
{
	if (detail_out)
		*detail_out = 0ULL;
	if ((flags & ~GL2_PT_SART_MMIO_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	/* At most one version flag (0 = SARTv0, V2, V3, or V4) */
	if ((flags & (flags - 1ULL)) != 0)
		return GL2_PT_ERR_INVAL;
	return gl2_dma_register_mmio_common(pt, cpu_id, pa_base, size,
					    GL2_PT_DMA_MMIO_KIND_SART,
					    (uint32_t)flags, detail_out);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_sart_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t size,
				      uint64_t flags)
{
	return gl2_pt_dma_sart_register_mmio_ex(pt, cpu_id, pa_base, size,
						flags, NULL);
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
		uint16_t st = __atomic_load_n(&r->state, __ATOMIC_ACQUIRE);

		if (r->kind != kind || !(st & GL2_DMA_MMIO_S_READY))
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

/*
 * Handle a T8110 TTBR readback that stays VALID with an address matching
 * neither the pre-write nor written value (so nothing pins what hardware
 * walks). Write 0 and read back; if still VALID, write 0 to the stream's TCR
 * and read back to stop translation, then latch FAULTED to refuse all further
 * writes to this IOMMU.
 */
static void gl2_dma_t8110_ttbr_mismatch_fault_locked(
	struct gl2_pt_state *pt, const struct gl2_pt_dma_mmio_range *r,
	uint32_t mmio_idx, uint64_t off)
{
	gl2_dma_r_write32(pt, r, off, 0U);
	uint32_t rb2 = gl2_dma_r_read32(pt, r, off) & GL2_DART2_TTBR_VALID_MASK;

	if ((rb2 & GL2_DART2_TTBR_VALID) != 0U) {
		uint64_t tcr_off = GL2_DART2_TCR_BASE + (off - GL2_DART2_TTBR_BASE);

		gl2_dma_r_write32(pt, r, tcr_off, 0U);
		(void)gl2_dma_r_read32(pt, r, tcr_off);
		/*
		 * Flush the context cache (when present) and then all cached
		 * translations (version-independent 0x0000) before latching
		 * FAULTED, since FAULTED refuses all subsequent writes.
		 */
		(void)gl2_dma_dart_r_poll_clear(pt, r, GL2_DART2_TLB_CMD, GL2_DART2_TLB_CMD_BUSY);
		if (r->state & GL2_DMA_MMIO_S_HAS_CTC)
			(void)gl2_dma_dart2_flush_ctc(pt, r);
		(void)gl2_dma_dart2_flush_tlb_all(pt, r);
		__atomic_store_n(&pt->dma.mmio[mmio_idx].state,
				 (uint16_t)(pt->dma.mmio[mmio_idx].state |
					    GL2_DMA_MMIO_S_FAULTED),
				 __ATOMIC_RELEASE);
	}
}

static bool gl2_dma_dart_commit_ttbr_hw_locked(struct gl2_pt_state *pt,
					       const struct gl2_pt_dma_mmio_range *r,
					       uint32_t mmio_idx, uint64_t off,
					       uint32_t pre_ttbr, uint32_t val,
					       bool *matched_pre)
{
	gl2_dma_r_write32(pt, r, off, val);
	if (!(r->flags & GL2_PT_DART_MMIO_F_T8110))
		return true;
	uint32_t rb = gl2_dma_r_read32(pt, r, off) & GL2_DART2_TTBR_VALID_MASK;

	if ((val & GL2_DART2_TTBR_VALID) ? (rb == val) :
					   ((rb & GL2_DART2_TTBR_VALID) == 0U))
		return true;
	if (rb == pre_ttbr) {
		if (matched_pre)
			*matched_pre = true;
	} else if ((rb & GL2_DART2_TTBR_VALID) != 0U) {
		gl2_dma_t8110_ttbr_mismatch_fault_locked(pt, r, mmio_idx, off);
	}
	return false;
}

static int64_t gl2_dma_dart_write_ttbr_locked(struct gl2_pt_state *pt,
					      uint32_t mmio_idx, uint64_t off,
					      uint32_t val)
{
	const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];
	bool is_t8110_reg = (r->flags & GL2_PT_DART_MMIO_F_T8110) != 0U;
	bool is_dart2_fmt = is_t8110_reg ||
			    ((r->flags & GL2_PT_DART_MMIO_F_DART2_FMT) != 0U);
	bool valid = is_t8110_reg ? ((val & GL2_DART2_TTBR_VALID) != 0) :
				    ((val & GL2_DART1_TTBR_VALID) != 0);
	uint64_t key = GL2_TTBR_PIN_USED |
		       (((uint64_t)mmio_idx & 0xFFULL) << GL2_TTBR_PIN_IDX_SHIFT) |
		       ((off & 0xFFFFULL) << GL2_TTBR_PIN_OFF_SHIFT);
	int existing_slot = -1;
	int free_slot = -1;

	if (off > 0xFFFFULL || mmio_idx > 0xFFU)
		return GL2_PT_ERR_INVAL;
	/* Reject reserved T8110 TTBR bits (bit 1) so readback cannot mismatch on a dropped bit. */
	if (is_t8110_reg && (val & ~GL2_DART2_TTBR_VALID_MASK) != 0U)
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
	uint64_t slot_pins[4] = { 0ULL, 0ULL, 0ULL, 0ULL };

	if (existing_active)
		slot_pins[(uint32_t)existing_slot >> 6] =
			1ULL << ((uint32_t)existing_slot & 63U);
	uint32_t pre_ttbr = is_t8110_reg ?
			    (gl2_dma_r_read32(pt, r, off) & GL2_DART2_TTBR_VALID_MASK) :
			    0U;

	if (!valid) {
		if (existing_active &&
		    !gl2_dma_tlbi_can_queue_locked(pt, slot_pins, 1U))
			return GL2_PT_ERR_AGAIN;
		if (!gl2_dma_dart_commit_ttbr_hw_locked(pt, r, mmio_idx, off,
							pre_ttbr, val, NULL))
			return GL2_PT_ERR_ACCES;
		if (existing_active) {
			uint64_t old_pfn = pt->dma.ttbr_pins[existing_slot] >> GL2_TTBR_PIN_PFN_SHIFT;

			/* Keep slot identity and root PFN as ZOMBIE until TLB flush */
			pt->dma.ttbr_pins[existing_slot] =
				key | GL2_TTBR_PIN_ZOMBIE |
				(old_pfn << GL2_TTBR_PIN_PFN_SHIFT);
			if (pt->dma.ttbr_pin_count > 0)
				pt->dma.ttbr_pin_count--;
			gl2_dma_queue_tlbi_pin_locked(pt,
						      ((uint32_t)old_pfn) | GL2_TLBI_PIN_AUX,
						      slot_pins);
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

	uint32_t req_level = 2U; /* T8020 / T8020_USB4 / T6000 are strictly 3-level */

	if (is_t8110_reg) {
		uint64_t tcr_off = GL2_DART2_TCR_BASE + (off - GL2_DART2_TTBR_BASE);
		uint32_t tcr = gl2_dma_r_read32(pt, r, tcr_off);

		if (tcr & GL2_DART2_TCR_TRANSLATE_EN)
			req_level = (tcr & GL2_DART2_TCR_FOUR_LEVEL) ? 1U : 2U;
		else
			req_level = 0U; /* Verified when TCR.TRANSLATE_EN is later set */
	}

	/* Idempotent reprogram of same active root (e.g. runtime PM or S2R resume) */
	if (existing_active) {
		uint64_t old_pfn = pt->dma.ttbr_pins[existing_slot] >> GL2_TTBR_PIN_PFN_SHIFT;

		if (old_pfn == new_pfn) {
			uint64_t fr = __atomic_load_n(&gl2_dma_frames(pt)[new_pfn],
						      __ATOMIC_ACQUIRE);

			if (gl2_fr_type(fr) != GL2_PT_FRAME_DART_PT ||
			    !gl2_fr_is_root(fr) ||
			    gl2_fr_is_dart2(fr) != is_dart2_fmt ||
			    (req_level != 0U && gl2_fr_level(fr) != req_level) ||
			    !gl2_dma_sep_root_ok(pt, mmio_idx, off, new_pfn,
						 req_level, is_dart2_fmt))
				return GL2_PT_ERR_ACCES;
			return gl2_dma_dart_commit_ttbr_hw_locked(
				       pt, r, mmio_idx, off, pre_ttbr, val, NULL) ?
			       GL2_PT_OK : GL2_PT_ERR_ACCES;
		}
		if (!gl2_dma_tlbi_can_queue_locked(pt, slot_pins, 1U))
			return GL2_PT_ERR_AGAIN;
	} else if (existing_slot < 0 && free_slot < 0) {
		return GL2_PT_ERR_OVERFLOW;
	}

	int rc = gl2_dma_pin_dart_root(pt, new_pfn, is_dart2_fmt, req_level);

	if (rc != GL2_PT_OK)
		return rc;
	if (!gl2_dma_sep_root_ok(pt, mmio_idx, off, new_pfn, req_level, is_dart2_fmt)) {
		gl2_dma_release_tlbi_pin(pt, ((uint32_t)new_pfn) | GL2_TLBI_PIN_AUX);
		return GL2_PT_ERR_ACCES;
	}

	bool matched_pre = false;

	if (!gl2_dma_dart_commit_ttbr_hw_locked(pt, r, mmio_idx, off, pre_ttbr,
						val, &matched_pre)) {
		if (matched_pre)
			gl2_dma_release_tlbi_pin(pt, ((uint32_t)new_pfn) | GL2_TLBI_PIN_AUX);
		return GL2_PT_ERR_ACCES;
	}

	int dst_slot = (existing_slot >= 0) ? existing_slot : free_slot;
	uint64_t old_pfn = existing_active ?
			   (pt->dma.ttbr_pins[existing_slot] >> GL2_TTBR_PIN_PFN_SHIFT) : 0ULL;

	pt->dma.ttbr_pins[dst_slot] = key | (new_pfn << GL2_TTBR_PIN_PFN_SHIFT);
	if (existing_active)
		gl2_dma_queue_tlbi_pin_locked(pt, ((uint32_t)old_pfn) | GL2_TLBI_PIN_AUX,
					      slot_pins);
	else
		pt->dma.ttbr_pin_count++;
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

static bool gl2_dma_dart2_offset_allowed(uint64_t off, uint32_t val)
{
	/*
	 * Explicit T8110 non-TCR/TTBR/TLB/CTC register allowlist (4-byte aligned):
	 *   0x100: ERROR (W1C)
	 *   0x104: ERROR_MASK
	 *   0x1C0..0x1DC: ERROR_STREAMS[0..7] (W1C)
	 *   0x210: DIAG_LOCK (only 0 or DIAG_LOCK_ON_ERR = BIT(1))
	 *   0x700: ERR_IRQ_ENABLE
	 *   0x704: ERR_IRQ_STATUS / BLOCK_ERROR (W1C)
	 *   0x720..0x73C: ERR_SID_ENABLE[0..7]
	 *   0xC00..0xC1C: ENABLE_STREAMS[0..7]
	 *   0xC20..0xC3C: DISABLE_STREAMS[0..7]
	 *   0x4000..0x401C: EXCEPTION[0..7] (W1C)
	 *   0x4060: V2_ERROR_MASK
	 *   0x4200: V24_ERR_IRQ_ENABLE
	 *   0x4204: V24_ERR_IRQ_STATUS (W1C)
	 *   0x4220..0x423C: V24_ERR_SID_ENABLE[0..7]
	 * PROTECT/UNPROTECT/PROTECT_LOCK (0x200..0x208), unverified tunables
	 * (0x20C, 0x220..0x328), TZ regs (0x500..0x548), and client partitions
	 * (0x800..0xFFC) are conservatively refused.
	 */
	if (off == 0x100ULL || off == 0x104ULL ||
	    off == 0x700ULL || off == 0x704ULL ||
	    off == 0x4060ULL || off == 0x4200ULL || off == 0x4204ULL)
		return true;
	if (off == 0x210ULL)
		return (val & ~(1U << 1)) == 0U;
	if ((off >= 0x1C0ULL && off < 0x1E0ULL) ||
	    (off >= 0x720ULL && off < 0x740ULL) ||
	    (off >= 0xC00ULL && off < 0xC40ULL) ||
	    (off >= 0x4000ULL && off < 0x4020ULL) ||
	    (off >= 0x4220ULL && off < 0x4240ULL))
		return true;
	return false;
}

static bool gl2_dma_tunable_write_allowed_locked(const struct gl2_pt_state *pt,
						 const struct gl2_pt_dma_mmio_range *r,
						 uint64_t mon_va, uint64_t pa,
						 uint64_t off, uint32_t val)
{
	if (r->tun_count == 0U || off > UINT32_MAX)
		return false;

	uint32_t total = pt->dma.tunable_count;
	uint32_t start = r->tun_start;
	uint32_t count = r->tun_count;

	if (total > GL2_PT_MAX_DMA_TUNABLES || start > total || count > total - start)
		return false;

	bool have_cur = false;
	uint32_t cur = 0U;

	for (uint32_t i = 0; i < count; i++) {
		const struct gl2_pt_dma_tunable *t = &pt->dma.tunables[start + i];

		if (t->offset != (uint32_t)off)
			continue;
		if (!have_cur) {
			cur = gl2_dma_hw_read32(pt, mon_va, pa);
			have_cur = true;
		}
		if (((cur & ~t->mask) | (t->value & t->mask)) == val)
			return true;
	}
	return false;
}

static bool gl2_dma_dart1_offset_allowed(uint64_t off)
{
	/*
	 * Explicit T8020/T6000/USB4 non-TCR/TTBR/REMAP/STREAM_CMD/SEL allowlist:
	 *   0x40: ERROR (W1C)
	 *   0xFC: STREAMS_ENABLE
	 * CONFIG (0x60, contains LOCK bit 15) and all other offsets are refused.
	 */
	return off == 0x40ULL || off == 0xFCULL;
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_va, uint64_t val64,
				     uint64_t flags)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if (flags != 0 || (mmio_va & 3ULL) != 0 || val64 > 0xFFFFFFFFULL)
		return GL2_PT_ERR_INVAL;

	uint64_t pa = 0;
	int rc = gl2_dma_resolve_mmio_va(pt, mmio_va, &pa);

	if (rc != GL2_PT_OK)
		return rc;

	uint32_t mmio_idx = 0;
	const struct gl2_pt_dma_mmio_range *r =
		gl2_dma_find_mmio(pt, pa, 4ULL, GL2_PT_DMA_MMIO_KIND_DART, &mmio_idx);

	if (!r || (__atomic_load_n(&r->state, __ATOMIC_ACQUIRE) & GL2_DMA_MMIO_S_FAULTED) != 0U)
		return GL2_PT_ERR_ACCES;

	if (gl2_usb_pd_tracked(&pt->dma.usb_pd[mmio_idx]) &&
	    !gl2_dma_usb_active(pt, mmio_idx, 0U, NULL))
		return GL2_PT_ERR_ACCES;

	uint64_t off = pa - r->pa_base;
	uint64_t mon_va = gl2_dma_range_mon_va(r, off);
	uint32_t val = (uint32_t)val64;
	bool is_t8110_reg = (r->flags & GL2_PT_DART_MMIO_F_T8110) != 0;
	bool is_usb4_reg = (r->flags & GL2_PT_DART_MMIO_F_T8020_USB4) != 0;
	bool is_dart2_fmt = is_t8110_reg ||
			    ((r->flags & GL2_PT_DART_MMIO_F_DART2_FMT) != 0);

	if (is_t8110_reg) {
		if (off >= GL2_DART2_TCR_BASE && off < GL2_DART2_TCR_END) {
			if ((val & ~GL2_DART2_TCR_ALLOWED_MASK) != 0U)
				return GL2_PT_ERR_ACCES;
			if ((val & GL2_DART2_TCR_REMAP_EN) &&
			    (val & (GL2_DART2_TCR_TRANSLATE_EN | GL2_DART2_TCR_FOUR_LEVEL)))
				return GL2_PT_ERR_ACCES;
			gl2_dma_lock_acquire(pt, cpu_id);
			if (val & GL2_DART2_TCR_TRANSLATE_EN) {
				uint32_t sid = (uint32_t)((off - GL2_DART2_TCR_BASE) >> 2);
				uint32_t want_level = (val & GL2_DART2_TCR_FOUR_LEVEL) ? 1U : 2U;
				const uint64_t *frames = gl2_dma_frames(pt);

				DMA_NOUNROLL
			for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
					uint64_t entry = pt->dma.ttbr_pins[s];

					if (!(entry & GL2_TTBR_PIN_USED) ||
					    (entry & GL2_TTBR_PIN_ZOMBIE))
						continue;
					uint32_t e_idx = (uint32_t)((entry & GL2_TTBR_PIN_IDX_MASK) >>
								    GL2_TTBR_PIN_IDX_SHIFT);
					if (e_idx != mmio_idx ||
					    gl2_dma_ttbr_slot_sid(pt, entry) != sid)
						continue;
					uint64_t fr = __atomic_load_n(
						&frames[entry >> GL2_TTBR_PIN_PFN_SHIFT],
						__ATOMIC_ACQUIRE);
					if (gl2_fr_level(fr) != want_level ||
					    !gl2_dma_sep_root_ok(
						    pt, mmio_idx,
						    (entry & GL2_TTBR_PIN_OFF_MASK) >>
							    GL2_TTBR_PIN_OFF_SHIFT,
						    entry >> GL2_TTBR_PIN_PFN_SHIFT,
						    want_level, is_dart2_fmt)) {
						return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
					}
				}
			}
			if (val & GL2_DART2_TCR_REMAP_EN) {
				uint32_t tgt = (val >> GL2_DART2_TCR_REMAP_SHIFT) &
					       GL2_DART2_TCR_REMAP_MASK;
				pt->dma.mmio[mmio_idx].remap_targets |= (1ULL << tgt);
			}
			gl2_dma_hw_write32(pt, mon_va, pa, val);
			return gl2_dma_unlock_ret(pt, GL2_PT_OK);
		}
		if (off >= GL2_DART2_TTBR_BASE && off < GL2_DART2_TTBR_END) {
			gl2_dma_lock_acquire(pt, cpu_id);
			int64_t ret = gl2_dma_dart_write_ttbr_locked(
				pt, mmio_idx, off, val);
			return gl2_dma_unlock_ret(pt, ret);
		}
		if (off == GL2_DART2_TLB_CMD) {
			/*
			 * Version-gated T8110 TLB_CMD allowlist (refuse everything else).
			 * Hardware version is PARAMS3[15:0], read by the monitor at
			 * ADOPT/claim (0 = unknown):
			 *   0x0000: FLUSH_ALL (accepted on every version, drains all)
			 *   0x8000: V2 | FLUSH_ALL (ver >= 0x0202 only, drains all)
			 *   0x0100..0x01FF: FLUSH_SID (ver known and < 0x0202, drains sid)
			 *   0x8100..0x81FF: V2 | FLUSH_SID (ver >= 0x0202 only, drains sid)
			 *   0x2000: STT | FLUSH_ALL (ver known and < 0x0202, non-drain)
			 *   0xA000: V2 | STT | FLUSH_ALL (ver >= 0x0202 only, non-drain)
			 *   0x0400: FLUSH_UNLOCK (sid == 0, non-drain)
			 */
			uint16_t ver = __atomic_load_n(&pt->dma.mmio_version[mmio_idx],
						       __ATOMIC_ACQUIRE);
			bool ver_known = (ver != 0U);
			bool is_v2 = (ver >= GL2_DART2_VER_V2);
			bool is_drain = false;
			bool drain_all = false;
			uint32_t sid = val & GL2_DART2_TLB_CMD_SID_MASK;

			if (val == 0x0000U) {
				is_drain = true;
				drain_all = true;
			} else if (val == 0x8000U) {
				if (!is_v2)
					return GL2_PT_ERR_ACCES;
				is_drain = true;
				drain_all = true;
			} else if ((val & ~0xFFU) == 0x0100U) {
				if (!ver_known || is_v2)
					return GL2_PT_ERR_ACCES;
				is_drain = true;
			} else if ((val & ~0xFFU) == 0x8100U) {
				if (!is_v2)
					return GL2_PT_ERR_ACCES;
				is_drain = true;
			} else if (val == 0x2000U || (val & ~0xFFU) == 0x2100U) {
				if (!ver_known || is_v2)
					return GL2_PT_ERR_ACCES;
			} else if (val == 0xA000U || (val & ~0xFFU) == 0xA100U) {
				if (!is_v2)
					return GL2_PT_ERR_ACCES;
			} else if (val == (GL2_DART2_TLB_CMD_OP_UNLOCK <<
					   GL2_DART2_TLB_CMD_OP_SHIFT)) {
				is_drain = false;
			} else {
				return GL2_PT_ERR_ACCES;
			}

			gl2_dma_lock_acquire(pt, cpu_id);
			if (gl2_dma_hw_read32(pt, mon_va, pa) & GL2_DART2_TLB_CMD_BUSY) {
				return gl2_dma_unlock_ret(pt, GL2_PT_ERR_AGAIN);
			}
			uint64_t snap_seq = is_drain ? pt->dma.tlbi_seq++ : pt->dma.tlbi_seq;

			gl2_dma_hw_write32(pt, mon_va, pa, val);
			gl2_dma_lock_release(pt);
			if (is_drain) {
				int64_t prc = gl2_dma_dart_poll_clear(
					pt, mon_va, pa, GL2_DART2_TLB_CMD_BUSY);
				if (prc != GL2_PT_OK)
					return prc;
				gl2_dma_lock_acquire(pt, cpu_id);
				gl2_dma_drain_tlbi_locked(
					pt, mmio_idx, drain_all,
					false, 0ULL, sid, false, snap_seq);
				gl2_dma_lock_release(pt);
			}
			return GL2_PT_OK;
		}
		if (off == GL2_DART2_CTC_FLUSH) {
			if (val != 0U)
				return GL2_PT_ERR_ACCES;
			gl2_dma_lock_acquire(pt, cpu_id);
			if ((gl2_dma_r_read32(pt, r, GL2_DART2_TLB_CMD) &
			     GL2_DART2_TLB_CMD_BUSY) ||
			    (r->size >= GL2_DART2_TLB_BUSY2 + 4ULL &&
			     (gl2_dma_r_read32(pt, r, GL2_DART2_TLB_BUSY2) &
			      GL2_DART2_TLB_BUSY2_BIT))) {
				return gl2_dma_unlock_ret(pt, GL2_PT_ERR_AGAIN);
			}
			uint64_t snap_seq = pt->dma.tlbi_seq++;

			gl2_dma_hw_write32(pt, mon_va, pa, 0U);
			gl2_dma_lock_release(pt);
			int64_t prc = gl2_dma_dart_r_poll_clear(pt, r, GL2_DART2_TLB_CMD, GL2_DART2_TLB_CMD_BUSY);
			if (prc != GL2_PT_OK)
				return prc;
			if (r->size >= GL2_DART2_TLB_BUSY2 + 4ULL) {
				prc = gl2_dma_dart_r_poll_clear(pt, r, GL2_DART2_TLB_BUSY2, GL2_DART2_TLB_BUSY2_BIT);
				if (prc != GL2_PT_OK)
					return prc;
			}
			gl2_dma_lock_acquire(pt, cpu_id);
			gl2_dma_drain_tlbi_locked(pt, mmio_idx, false, false, 0ULL, 0U,
						  true, snap_seq);
			return gl2_dma_unlock_ret(pt, GL2_PT_OK);
		}
		if (!gl2_dma_dart2_offset_allowed(off, val)) {
			gl2_dma_lock_acquire(pt, cpu_id);
			if (!gl2_dma_tunable_write_allowed_locked(pt, r, mon_va, pa, off, val)) {
				return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
			}
			gl2_dma_hw_write32(pt, mon_va, pa, val);
			return gl2_dma_unlock_ret(pt, GL2_PT_OK);
		}
		gl2_dma_hw_write32(pt, mon_va, pa, val);
		return GL2_PT_OK;
	}

	uint64_t remap_end = is_usb4_reg ? GL2_DART1_USB4_REMAP_END : GL2_DART1_REMAP_END;
	uint64_t tcr_end = is_usb4_reg ? GL2_DART1_USB4_TCR_END : GL2_DART1_TCR_END;
	uint64_t ttbr_base = is_usb4_reg ? GL2_DART1_USB4_TTBR_BASE : GL2_DART1_TTBR_BASE;
	uint64_t ttbr_end = is_usb4_reg ? GL2_DART1_USB4_TTBR_END : GL2_DART1_TTBR_END;

	if (off >= GL2_DART1_REMAP_BASE && off < remap_end) {
		gl2_dma_lock_acquire(pt, cpu_id);
		uint32_t base_sid = (uint32_t)(off - GL2_DART1_REMAP_BASE);

		for (uint32_t lane = 0; lane < 4U; lane++) {
			uint64_t tcr_off = GL2_DART1_TCR_BASE + ((uint64_t)(base_sid + lane) << 2);
			uint32_t tcr = gl2_dma_r_read32(pt, r, tcr_off);
			if (tcr & GL2_DART1_TCR_REMAP_EN) {
				uint32_t tgt = (val >> (lane * 8U)) & 0xFFU;

				if (tgt < 64U)
					pt->dma.mmio[mmio_idx].remap_targets |= (1ULL << tgt);
			}
		}
		gl2_dma_hw_write32(pt, mon_va, pa, val);
		return gl2_dma_unlock_ret(pt, GL2_PT_OK);
	}
	if (off >= GL2_DART1_TCR_BASE && off < tcr_end) {
		if ((val & ~GL2_DART1_TCR_ALLOWED_MASK) != 0U)
			return GL2_PT_ERR_ACCES;
		gl2_dma_lock_acquire(pt, cpu_id);
		if (val & GL2_DART1_TCR_REMAP_EN) {
			uint32_t sid = (uint32_t)((off - GL2_DART1_TCR_BASE) >> 2);
			uint64_t rmap_off = GL2_DART1_REMAP_BASE + (uint64_t)(sid & ~3U);
			uint32_t rmap = gl2_dma_r_read32(pt, r, rmap_off);
			uint32_t tgt = (rmap >> ((sid & 3U) * 8U)) & 0xFFU;

			if (tgt < 64U)
				pt->dma.mmio[mmio_idx].remap_targets |= (1ULL << tgt);
		}
		gl2_dma_hw_write32(pt, mon_va, pa, val);
		return gl2_dma_unlock_ret(pt, GL2_PT_OK);
	}
	if (off >= ttbr_base && off < ttbr_end) {
		gl2_dma_lock_acquire(pt, cpu_id);
		int64_t ret = gl2_dma_dart_write_ttbr_locked(
			pt, mmio_idx, off, val);
		return gl2_dma_unlock_ret(pt, ret);
	}
	if (off == GL2_DART1_STREAM_SEL0 || (is_usb4_reg && off == GL2_DART1_STREAM_SEL1)) {
		gl2_dma_lock_acquire(pt, cpu_id);
		if (gl2_dma_r_read32(pt, r, GL2_DART1_STREAM_CMD) &
		    GL2_DART1_STREAM_CMD_BUSY) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_BUSY);
		}
		gl2_dma_hw_write32(pt, mon_va, pa, val);
		if (off == GL2_DART1_STREAM_SEL0) {
			pt->dma.mmio[mmio_idx].stream_select =
				(pt->dma.mmio[mmio_idx].stream_select & 0xFFFFFFFF00000000ULL) |
				(uint64_t)val;
		} else {
			pt->dma.mmio[mmio_idx].stream_select =
				(pt->dma.mmio[mmio_idx].stream_select & 0x00000000FFFFFFFFULL) |
				(((uint64_t)val) << 32);
		}
		return gl2_dma_unlock_ret(pt, GL2_PT_OK);
	}
	if (off == GL2_DART1_STREAM_CMD) {
		if (val != GL2_DART1_STREAM_CMD_INV)
			return GL2_PT_ERR_ACCES;

		gl2_dma_lock_acquire(pt, cpu_id);
		if (gl2_dma_hw_read32(pt, mon_va, pa) & GL2_DART1_STREAM_CMD_BUSY) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_AGAIN);
		}
		uint64_t snap_seq = pt->dma.tlbi_seq++;
		uint64_t sel = (uint64_t)gl2_dma_r_read32(pt, r, GL2_DART1_STREAM_SEL0);
		if (is_usb4_reg) {
			sel |= ((uint64_t)gl2_dma_r_read32(pt, r, GL2_DART1_STREAM_SEL1)) << 32;
		} else {
			sel &= 0xFFFFULL;
		}
		pt->dma.mmio[mmio_idx].stream_select = sel;

		gl2_dma_hw_write32(pt, mon_va, pa, val);
		gl2_dma_lock_release(pt);
		int64_t prc = gl2_dma_dart_poll_clear(pt, mon_va, pa,
						      GL2_DART1_STREAM_CMD_BUSY);
		if (prc != GL2_PT_OK)
			return prc;
		gl2_dma_lock_acquire(pt, cpu_id);
		gl2_dma_drain_tlbi_locked(pt, mmio_idx, false, true, sel, 0U,
					  false, snap_seq);
		return gl2_dma_unlock_ret(pt, GL2_PT_OK);
	}
	if (!gl2_dma_dart1_offset_allowed(off)) {
		gl2_dma_lock_acquire(pt, cpu_id);
		if (!gl2_dma_tunable_write_allowed_locked(pt, r, mon_va, pa, off, val)) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
		}
		gl2_dma_hw_write32(pt, mon_va, pa, val);
		return gl2_dma_unlock_ret(pt, GL2_PT_OK);
	}
	gl2_dma_hw_write32(pt, mon_va, pa, val);
	return GL2_PT_OK;
}

/* --- Mediated SART MMIO 32-bit write (0x0141) --- */

static int gl2_dma_sart_read_sibling(const struct gl2_pt_state *pt,
				     const struct gl2_pt_dma_mmio_range *r,
				     uint64_t target_off,
				     uint32_t *val_out)
{
	if (target_off > r->size || r->size - target_off < 4ULL)
		return GL2_PT_ERR_FAULT;

	*val_out = gl2_dma_r_read32(pt, r, target_off);
	return GL2_PT_OK;
}

static int gl2_dma_sart_find_slot_locked(const struct gl2_pt_state *pt,
					 uint32_t mmio_idx, uint32_t entry_idx,
					 uint8_t want_flag, uint8_t reject_flag)
{
	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		const struct gl2_pt_dma_sart_pin *p = &pt->dma.sart_pins[i];

		if (p->flags == 0U)
			continue;
		if (p->mmio_idx != mmio_idx || p->entry_idx != entry_idx)
			continue;
		if ((p->flags & want_flag) != want_flag)
			continue;
		if ((p->flags & reject_flag) != 0U)
			continue;
		return (int)i;
	}
	return -1;
}

static int gl2_dma_sart_alloc_slot_locked(const struct gl2_pt_state *pt)
{
	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		if (pt->dma.sart_pins[i].flags == 0U)
			return (int)i;
	}
	return -1;
}

static bool gl2_dma_sart_cfg_valid(uint16_t sart_flags, uint32_t cfg_reg)
{
	if (sart_flags & (GL2_PT_SART_MMIO_F_V3 | GL2_PT_SART_MMIO_F_V4))
		return (cfg_reg & ~0x000000FFU) == 0U;
	if (sart_flags & GL2_PT_SART_MMIO_F_V2)
		return true; /* flags[31:24] | size[23:0] */
	/* SARTv0: flags[28:24] | size[18:0] */
	return (cfg_reg & ~0x1F07FFFFU) == 0U;
}

static void gl2_dma_sart_decode_entry(uint16_t sart_flags, uint32_t cfg_reg,
				      uint32_t p_reg, uint32_t sz_reg,
				      uint32_t *flags_out, uint64_t *pa_out,
				      uint64_t *sz_out)
{
	bool is_v34 = (sart_flags & (GL2_PT_SART_MMIO_F_V3 | GL2_PT_SART_MMIO_F_V4)) != 0;

	*pa_out = ((uint64_t)p_reg) << GL2_SART_SHIFT;
	if (is_v34) {
		*flags_out = cfg_reg & 0xFFU;
		*sz_out = ((uint64_t)sz_reg) << GL2_SART_SHIFT;
	} else {
		bool is_v2 = (sart_flags & GL2_PT_SART_MMIO_F_V2) != 0;

		*flags_out = is_v2 ? ((cfg_reg >> 24) & 0xFFU) : ((cfg_reg >> 24) & 0x1FU);
		*sz_out = ((uint64_t)(cfg_reg & (is_v2 ? 0x00FFFFFFU : 0x0007FFFFU))) <<
			  GL2_SART_SHIFT;
	}
}

static void gl2_dma_rollback_sart_pins_locked(struct gl2_pt_state *pt,
					      uint32_t mmio_idx)
{
	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_SART_PINS; s++) {
		struct gl2_pt_dma_sart_pin *p = &pt->dma.sart_pins[s];

		if (p->flags == 0U || p->mmio_idx != mmio_idx)
			continue;
		if (p->flags & GL2_SART_PIN_ACTIVE)
			__atomic_fetch_sub(&pt->dma.sart_pin_count, 1U, __ATOMIC_RELEASE);
		__atomic_store_n(&p->flags, 0U, __ATOMIC_RELEASE);
		gl2_sep_zero(p, sizeof(*p));
	}
}

static inline void gl2_dma_sart_bases(uint32_t rflags, bool *is_v34_out,
				      uint64_t *paddr_out, uint64_t *size_out)
{
	bool is_v4 = (rflags & GL2_PT_SART_MMIO_F_V4) != 0U;

	*is_v34_out = is_v4 || ((rflags & GL2_PT_SART_MMIO_F_V3) != 0U);
	*paddr_out = is_v4 ? GL2_SART_V4_PADDR_BASE : GL2_SART_V023_PADDR_BASE;
	*size_out = is_v4 ? GL2_SART_V4_SIZE_BASE : GL2_SART_V3_SIZE_BASE;
}

static __attribute__((noinline)) int
gl2_dma_sart_install_pin_locked(struct gl2_pt_state *pt, uint32_t mmio_idx,
				uint32_t entry_idx, uint64_t pa, uint64_t sz,
				uint32_t boot_cfg, bool is_boot, bool in_ram)
{
	int slot = gl2_dma_sart_alloc_slot_locked(pt);

	if (slot < 0)
		return GL2_PT_ERR_OVERFLOW;

	struct gl2_pt_dma_sart_pin *sp = &pt->dma.sart_pins[slot];
	uint8_t pin_flags = (is_boot ? GL2_SART_PIN_BOOT : 0U) |
			    (in_ram ? GL2_SART_PIN_ACTIVE : 0U);

	/* Publish pin BEFORE validating frames (Dekker ordering vs RETYPE TYPE_LOCK) */
	sp->pa_start = pa;
	sp->size = sz;
	sp->mmio_idx = (uint16_t)mmio_idx;
	sp->entry_idx = (uint8_t)entry_idx;
	sp->boot_cfg = boot_cfg;
	__atomic_store_n(&sp->flags, pin_flags, __ATOMIC_RELEASE);
	if (in_ram) {
		__atomic_fetch_add(&pt->dma.sart_pin_count, 1U, __ATOMIC_RELEASE);
		__atomic_thread_fence(__ATOMIC_SEQ_CST);
		int rc = gl2_dma_check_ordinary_ram_range_wait(pt, pa, sz, true);

		if (rc != GL2_PT_OK) {
			if (!is_boot) {
				__atomic_store_n(&sp->flags, 0U, __ATOMIC_RELEASE);
				__atomic_fetch_sub(&pt->dma.sart_pin_count, 1U,
						   __ATOMIC_RELEASE);
			}
			return is_boot ? GL2_PT_ERR_ACCES : rc;
		}
	}
	return GL2_PT_OK;
}

static int gl2_dma_sart_snapshot_boot_locked(struct gl2_pt_state *pt,
					     uint32_t mmio_idx)
{
	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];
	bool is_v34;
	uint64_t paddr_base, size_base;
	int err = GL2_PT_OK;

	gl2_dma_sart_bases(r->flags, &is_v34, &paddr_base, &size_base);

	/* Idempotent: skip if already snapshotted for this SART */
	if (r->state & GL2_DMA_MMIO_S_SART_SNAP)
		return GL2_PT_OK;

	for (uint32_t i = 0; i < 16U; i++) {
		uint32_t cfg_reg = 0, p_reg = 0, sz_reg = 0;
		uint32_t e_flags = 0;
		uint64_t e_pa = 0, e_sz = 0;

		if (gl2_dma_sart_read_sibling(pt, r, (uint64_t)i * 4ULL, &cfg_reg) != GL2_PT_OK ||
		    gl2_dma_sart_read_sibling(pt, r, paddr_base + (uint64_t)i * 4ULL, &p_reg) != GL2_PT_OK)
			continue;
		if (is_v34 &&
		    gl2_dma_sart_read_sibling(pt, r, size_base + (uint64_t)i * 4ULL, &sz_reg) != GL2_PT_OK)
			continue;
		if (!gl2_dma_sart_cfg_valid(r->flags, cfg_reg)) {
			err = GL2_PT_ERR_INVAL;
			goto fail;
		}
		gl2_dma_sart_decode_entry(r->flags, cfg_reg, p_reg, sz_reg,
					  &e_flags, &e_pa, &e_sz);
		if (e_flags == 0U)
			continue;
		if (e_sz == 0ULL ||
		    gl2_dma_overlaps_protected(pt, e_pa, e_sz, false) ||
		    gl2_pt_dma_mmio_overlaps(pt, e_pa, e_sz)) {
			err = GL2_PT_ERR_ACCES;
			goto fail;
		}

		bool in_ram = gl2_dma_range_in_ram(pt, e_pa, e_sz);

		if (!in_ram && gl2_dma_ranges_overlap(e_pa, e_sz, pt->boot.ram_base,
						      pt->boot.ram_size)) {
			err = GL2_PT_ERR_ACCES;
			goto fail;
		}
		err = gl2_dma_sart_install_pin_locked(pt, mmio_idx, i, e_pa,
						      e_sz, e_flags, true,
						      in_ram);
		if (err != GL2_PT_OK)
			goto fail;
	}
	r->state |= GL2_DMA_MMIO_S_SART_SNAP;
	return GL2_PT_OK;
fail:
	gl2_dma_rollback_sart_pins_locked(pt, mmio_idx);
	return err;
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_sart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_va, uint64_t val64,
				     uint64_t flags)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if (flags != 0 || (mmio_va & 3ULL) != 0 || val64 > 0xFFFFFFFFULL)
		return GL2_PT_ERR_INVAL;

	uint64_t pa = 0;
	int rc = gl2_dma_resolve_mmio_va(pt, mmio_va, &pa);

	if (rc != GL2_PT_OK)
		return rc;

	uint32_t mmio_idx = 0;
	const struct gl2_pt_dma_mmio_range *r =
		gl2_dma_find_mmio(pt, pa, 4ULL, GL2_PT_DMA_MMIO_KIND_SART, &mmio_idx);

	if (!r || (__atomic_load_n(&r->state, __ATOMIC_ACQUIRE) & GL2_DMA_MMIO_S_FAULTED) != 0U)
		return GL2_PT_ERR_ACCES;

	uint64_t off = pa - r->pa_base;
	uint64_t mon_va = gl2_dma_range_mon_va(r, off);
	uint32_t val = (uint32_t)val64;
	bool is_v34;
	uint64_t paddr_base, size_base;

	gl2_dma_sart_bases(r->flags, &is_v34, &paddr_base, &size_base);

	bool is_cfg = (off < GL2_SART_CFG_END);
	bool is_paddr = (off >= paddr_base && off < paddr_base + GL2_SART_ARRAY_BYTES);
	bool is_size = is_v34 && (off >= size_base && off < size_base + GL2_SART_ARRAY_BYTES);

	if (!is_cfg && !is_paddr && !is_size)
		return GL2_PT_ERR_ACCES;

	uint32_t entry_idx = (uint32_t)((is_cfg ? off :
					 is_paddr ? (off - paddr_base) :
						    (off - size_base)) >> 2);
	uint64_t e_off = ((uint64_t)entry_idx) * 4ULL;

	gl2_dma_lock_acquire(pt, cpu_id);

	uint32_t cfg_reg = 0, p_reg = 0, sz_reg = 0;

	if (is_cfg) {
		if (!gl2_dma_sart_cfg_valid(r->flags, val)) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
		}
		cfg_reg = val;
	} else {
		rc = gl2_dma_sart_read_sibling(pt, r, e_off, &cfg_reg);
		if (rc == GL2_PT_OK && !gl2_dma_sart_cfg_valid(r->flags, cfg_reg))
			rc = GL2_PT_ERR_INVAL;
	}
	if (rc == GL2_PT_OK) {
		if (is_paddr)
			p_reg = val;
		else
			rc = gl2_dma_sart_read_sibling(pt, r, paddr_base + e_off, &p_reg);
	}
	if (rc == GL2_PT_OK && is_v34) {
		if (is_size)
			sz_reg = val;
		else
			rc = gl2_dma_sart_read_sibling(pt, r, size_base + e_off, &sz_reg);
	}
	if (rc != GL2_PT_OK) {
		return gl2_dma_unlock_ret(pt, rc);
	}

	uint32_t res_flags = 0;
	uint64_t res_pa = 0, res_sz = 0;

	gl2_dma_sart_decode_entry(r->flags, cfg_reg, p_reg, sz_reg,
				  &res_flags, &res_pa, &res_sz);

	int boot_slot = gl2_dma_sart_find_slot_locked(pt, mmio_idx, entry_idx,
						      GL2_SART_PIN_BOOT, 0U);
	int old_slot = gl2_dma_sart_find_slot_locked(pt, mmio_idx, entry_idx,
						     GL2_SART_PIN_ACTIVE,
						     GL2_SART_PIN_BOOT);
	bool res_active = (res_flags != 0U);

	if (res_active) {
		if (res_sz == 0ULL || p_reg == 0U) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
		}
		/* Exact replay of a bootloader-snapshotted entry (e.g. after S2R) */
		if (boot_slot >= 0 &&
		    pt->dma.sart_pins[boot_slot].boot_cfg == res_flags &&
		    pt->dma.sart_pins[boot_slot].pa_start == res_pa &&
		    pt->dma.sart_pins[boot_slot].size == res_sz) {
			old_slot = -1;
			goto write_and_done;
		}
		if (!gl2_dma_range_in_ram(pt, res_pa, res_sz)) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
		}
		/* Idempotent update to identical already-pinned active range */
		if (old_slot >= 0 &&
		    pt->dma.sart_pins[old_slot].pa_start == res_pa &&
		    pt->dma.sart_pins[old_slot].size == res_sz) {
			old_slot = -1;
			goto write_and_done;
		}

		rc = gl2_dma_sart_install_pin_locked(pt, mmio_idx, entry_idx,
						     res_pa, res_sz, 0U,
						     false, true);
		if (rc != GL2_PT_OK)
			return gl2_dma_unlock_ret(pt, rc);
		goto write_and_done;
	}

	/*
	 * Entry is disabled after this write. Still reject staging a non-ordinary
	 * PADDR/SIZE (except exact matching of a boot-snapshot entry being replayed
	 * during apple_sart_replay() with SIZE=0 or CONFIG=0).
	 */
	bool is_boot_stage = (boot_slot >= 0 &&
			      ((is_paddr && res_pa == pt->dma.sart_pins[boot_slot].pa_start) ||
			       (is_size && res_sz == pt->dma.sart_pins[boot_slot].size) ||
			       is_cfg));
	if (!is_boot_stage && val != 0U && (is_paddr || is_size)) {
		uint64_t check_sz = (res_sz != 0ULL) ? res_sz : GL2_PT_4K_SIZE;

		if (p_reg == 0U ||
		    gl2_dma_check_ordinary_ram_range(pt, res_pa, check_sz) != GL2_PT_OK) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
		}
	}

write_and_done:
	gl2_dma_hw_write32(pt, mon_va, pa, val);
	if (old_slot >= 0) {
		__atomic_store_n(&pt->dma.sart_pins[old_slot].flags, 0U, __ATOMIC_RELEASE);
		__atomic_fetch_sub(&pt->dma.sart_pin_count, 1U, __ATOMIC_RELEASE);
	}
	return gl2_dma_unlock_ret(pt, GL2_PT_OK);
}

/* --- ANS2 NVMMU TCB & shadow PRP mediation (0x0143..0x0147, ABI v1.15) --- */

#define gl2_dma_pin_nvmmu_aux(pt, pfn) \
	gl2_dma_pin_aux_ex((pt), (pfn), GL2_PT_FRAME_NVMMU_TCB, 0U)
#define gl2_dma_unpin_nvmmu_aux(pt, pfn) gl2_dma_unpin_aux_ex((pt), (pfn), false)

static int gl2_dma_claim_nvmmu_prp_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = gl2_dma_load_fr_unlocked(frames, pfn);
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

GL2_DMA_NOINLINE void
gl2_dma_adjust_valid_ex(struct gl2_pt_state *pt, uint64_t pfn, int32_t delta,
			bool uat_only)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = gl2_dma_load_fr_unlocked(frames, pfn);

		if (uat_only && gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT)
			return;
		int32_t vc = (int32_t)gl2_fr_valid_cnt(cur) + delta;

		if (vc < 0)
			vc = 0;
		if ((uint32_t)vc > (uint32_t)GL2_FR_VALID_MAX)
			vc = (int32_t)GL2_FR_VALID_MAX;

		uint64_t next = (cur & ~GL2_FR_VALID_MASK) |
				(((uint64_t)(uint32_t)vc) << GL2_FR_VALID_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL,
						__ATOMIC_RELAXED))
			return;
	}
}
#define gl2_dma_adjust_nvmmu_valid(pt, pfn, delta) \
	gl2_dma_adjust_valid_ex((pt), (pfn), (delta), false)

static struct gl2_pt_dma_nvmmu_ctrl *gl2_dma_find_nvmmu_locked(
	struct gl2_pt_state *pt, uint64_t pa_base,
	const struct gl2_pt_dma_mmio_range **r_out)
{
	for (uint32_t i = 0; i < pt->dma.nvmmu_count && i < GL2_PT_MAX_DMA_NVMMU; i++) {
		struct gl2_pt_dma_nvmmu_ctrl *c = &pt->dma.nvmmu[i];

		if (!c->active || c->mmio_idx >= pt->dma.mmio_count)
			continue;
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[c->mmio_idx];

		if (r->kind == GL2_PT_DMA_MMIO_KIND_NVMMU && r->pa_base == pa_base) {
			if (r_out)
				*r_out = r;
			return c;
		}
	}
	return NULL;
}

static bool gl2_dma_nvmmu_status_allowed(const struct gl2_pt_state *pt,
					 uint64_t nvmmu_pa, uint64_t status_pa)
{
	if ((status_pa & GL2_PT_PAGE_MASK) != 0ULL ||
	    gl2_dma_overlaps_protected(pt, status_pa, GL2_PT_PAGE_SIZE, true) ||
	    gl2_pt_dma_mmio_overlaps(pt, status_pa, GL2_PT_PAGE_SIZE))
		return false;

	uint32_t cnt = pt->dma.nvmmu_status_count;

	if (pt->dma.inventory_sealed != 0U) {
		for (uint32_t i = 0; i < cnt && i < GL2_PT_MAX_DMA_NVMMU; i++) {
			if (pt->dma.nvmmu_inv_status[i].nvmmu_pa == nvmmu_pa &&
			    pt->dma.nvmmu_inv_status[i].status_pa == status_pa)
				return true;
		}
		return false;
	}
	return true;
}

static bool gl2_dma_nvmmu_is_coherent(const struct gl2_pt_state *pt, uint64_t nvmmu_pa)
{
	uint32_t cnt = pt->dma.nvmmu_status_count;

	for (uint32_t i = 0; i < cnt && i < GL2_PT_MAX_DMA_NVMMU; i++) {
		if (pt->dma.nvmmu_inv_status[i].nvmmu_pa == nvmmu_pa)
			return pt->dma.nvmmu_inv_status[i].coherent != 0U;
	}
	return false;
}

static GL2_VCAVE(13) void gl2_dma_release_ordinary_ref(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t cur = __atomic_load_n(&gl2_dma_frames(pt)[pfn], __ATOMIC_ACQUIRE);

	if (gl2_fr_type(cur) == GL2_PT_FRAME_ORDINARY)
		gl2_dma_release_frame_ref(pt, pfn);
}

GL2_DMA_NOINLINE void
gl2_dma_unpin_and_zero_nvmmu_prps(struct gl2_pt_state *pt, uint64_t prp1,
				  uint64_t prp2, uint64_t shadow_prp_pa,
				  uint32_t written_prps, uint32_t total_prps,
				  bool coherent)
{
	uint64_t prev_pfn = UINT64_MAX;

	if (written_prps > 0U) {
		prev_pfn = gl2_dma_pa_to_pfn(pt, prp1 & ~GL2_PT_PAGE_MASK);
		gl2_dma_release_ordinary_ref(pt, prev_pfn);
	}
	if (written_prps == 2U && shadow_prp_pa == 0ULL) {
		uint64_t p2_pfn = gl2_dma_pa_to_pfn(pt, prp2 & ~GL2_PT_PAGE_MASK);

		if (p2_pfn != prev_pfn)
			gl2_dma_release_ordinary_ref(pt, p2_pfn);
		return;
	}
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
		uint32_t pos = sub * GL2_NVMMU_PRP_PER_4K + idx++;
		uint64_t pa = dst[pos];

		__atomic_store_n(&dst[pos], 0ULL, __ATOMIC_RELAXED);
		if (gl2_dma_pa_in_ram(pt, pa)) {
			uint64_t pfn = gl2_dma_pa_to_pfn(pt, pa & ~GL2_PT_PAGE_MASK);

			if (pfn != prev_pfn) {
				gl2_dma_release_ordinary_ref(pt, pfn);
				prev_pfn = pfn;
			}
		}
	}
	__atomic_thread_fence(__ATOMIC_RELEASE);
	if (!coherent)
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
	bool coherent = (c->coherent != 0U);
	/* Unpin strictly from monitor-recorded PRP pointers, never from the TCB page. */
	uint64_t prp1 = c->slot_prp1[tag];
	uint64_t prp2 = c->slot_prp2[tag];

	if (tcb_pa != 0ULL) {
		uint64_t *tcb_words = (uint64_t *)((uint8_t *)gl2_dma_pa_to_va(pt, tcb_pa) +
						   ((uint64_t)tag * GL2_NVMMU_TCB_SIZE));

#ifdef GL2_PTMON_UNITY
		memset(tcb_words, 0, GL2_NVMMU_TCB_SIZE);
#else
		for (uint32_t w = 0; w < 16U; w++)
			__atomic_store_n(&tcb_words[w], 0ULL, __ATOMIC_RELAXED);
#endif
		__atomic_thread_fence(__ATOMIC_RELEASE);
		if (!coherent)
			gl2_dma_clean_poc(tcb_words, GL2_NVMMU_TCB_SIZE);
		gl2_dma_adjust_nvmmu_valid(pt, gl2_dma_pa_to_pfn(pt, tcb_pa), -1);
	}
	gl2_dma_unpin_and_zero_nvmmu_prps(pt, prp1, prp2, shadow_pa, nprps,
					  nprps, coherent);
	if (shadow_pa != 0ULL)
		gl2_dma_adjust_nvmmu_valid(pt, shadow_pfn, -1);
	c->slots[tag] = 0ULL;
	c->slot_prp1[tag] = 0ULL;
	c->slot_prp2[tag] = 0ULL;
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_retype_to_nvmmu_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t page_pa, uint64_t role,
				       uint64_t flags)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	struct gl2_pt_cpu_state *cpu = &pt->cpus[cpu_id];

	if (flags != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (role != GL2_PT_NVMMU_ROLE_TCB && role != GL2_PT_NVMMU_ROLE_PRP)
		return GL2_PT_ERR_INVAL;

	uint64_t next = gl2_fr_make(GL2_PT_FRAME_NVMMU_TCB, 0U,
				    (role == GL2_PT_NVMMU_ROLE_PRP) ? 1U : 0U,
				    false, 0ULL, 0U, 0U);

	return gl2_dma_promote_zero_ordinary(pt, cpu, page_pa,
					     GL2_PT_FRAME_NVMMU_TCB, next,
					     GL2_PT_ERR_BUSY, true);
}

GL2_DMA_NOINLINE int64_t gl2_dma_demote_to_ordinary(struct gl2_pt_state *pt,
						    struct gl2_pt_cpu_state *cpu,
						    uint64_t pfn, uint32_t exp_type,
						    int64_t type_err, bool do_tlbi)
{
	uint64_t *frames = gl2_dma_frames(pt);
	uint64_t cur = gl2_dma_lock_type_frame(pt, pfn);

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_TYPE_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_type(cur) != exp_type) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return type_err;
	}
	if (exp_type == GL2_PT_FRAME_NVMMU_TCB && gl2_fr_is_frozen(cur)) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_ACCES;
	}
	if ((exp_type == GL2_PT_FRAME_GPU_UAT_PT && gl2_fr_is_uat_reserved(cur)) ||
	    gl2_fr_ref_cnt(cur) != 0ULL || gl2_fr_valid_cnt(cur) != 0U ||
	    gl2_fr_aux_cnt(cur) != 0U) {
		gl2_dma_unlock_type_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_BUSY;
	}

	if (do_tlbi)
		gl2_dma_tlbi_all(pt);
	__atomic_store_n(&frames[pfn],
			 gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0U, 0U, false, 0ULL, 0U, 0U),
			 __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_retype_from_nvmmu_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t page_pa)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	struct gl2_pt_cpu_state *cpu = &pt->cpus[cpu_id];

	if ((page_pa & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return GL2_PT_ERR_FAULT;

	return gl2_dma_demote_to_ordinary(pt, cpu, gl2_dma_pa_to_pfn(pt, page_pa),
					  GL2_PT_FRAME_NVMMU_TCB, GL2_PT_ERR_INVAL,
					  true);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_register_mmio_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
					  uint64_t pa_base, uint64_t size,
					  uint64_t flags, uint64_t ctrl_status_pa,
					  uint64_t *detail_out)
{
	if (detail_out)
		*detail_out = 0ULL;
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if (size != GL2_PT_PAGE_SIZE || (flags & ~GL2_PT_NVMMU_MMIO_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (ctrl_status_pa != 0ULL &&
	    !gl2_dma_nvmmu_status_allowed(pt, pa_base, ctrl_status_pa))
		return GL2_PT_ERR_INVAL;

	int64_t rc = gl2_dma_register_mmio_common(pt, cpu_id, pa_base, size,
						  GL2_PT_DMA_MMIO_KIND_NVMMU,
						  (uint32_t)flags, detail_out);
	if (rc != GL2_PT_OK)
		return rc;

	gl2_dma_lock_acquire(pt, cpu_id);

	/* Idempotent re-registration check */
	struct gl2_pt_dma_nvmmu_ctrl *existing = gl2_dma_find_nvmmu_locked(pt, pa_base, NULL);

	if (existing) {
		bool ok = (existing->status_pa == ctrl_status_pa);

		return gl2_dma_unlock_ret(pt, ok ? GL2_PT_OK : GL2_PT_ERR_INVAL);
	}

	uint32_t mmio_idx = 0U;

	if (!gl2_dma_find_mmio(pt, pa_base, GL2_PT_PAGE_SIZE,
			       GL2_PT_DMA_MMIO_KIND_NVMMU, &mmio_idx)) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_IO);
	}
	if (pt->dma.nvmmu_count >= GL2_PT_MAX_DMA_NVMMU) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_OVERFLOW);
	}

	uint32_t status_mon_va_off = 0U;
	uint8_t has_status = 0U;

	if (ctrl_status_pa != 0ULL) {
		int mrc = gl2_dma_map_mon_mmio_ex_locked(pt, ctrl_status_pa,
							 GL2_PT_PAGE_SIZE, true,
							 &status_mon_va_off);
		if (mrc != GL2_PT_OK) {
			if (detail_out)
				*detail_out = gl2_dma_claim_detail(
					GL2_DMA_CLAIM_ERR_MON_MAP, 0U, 0U, (uint32_t)(-mrc));
			return gl2_dma_unlock_ret(pt, mrc);
		}
		has_status = 1U;
	}

	struct gl2_pt_dma_nvmmu_ctrl *c = &pt->dma.nvmmu[pt->dma.nvmmu_count];

	c->tcb_pa[0] = 0ULL;
	c->tcb_pa[1] = 0ULL;
	c->status_pa = ctrl_status_pa;
	c->status_mon_va_off = status_mon_va_off;
	c->mmio_idx = (uint16_t)mmio_idx;
	c->active = 1U;
	c->num_tcbs = GL2_PT_NVMMU_MAX_TAGS;
	c->has_status = has_status;
	c->coherent = gl2_dma_nvmmu_is_coherent(pt, pa_base) ? 1U : 0U;
	c->pad[0] = 0U;
	c->pad[1] = 0U;
#ifdef GL2_PTMON_UNITY
	memset(c->slots, 0, sizeof(c->slots) + sizeof(c->slot_prp1) + sizeof(c->slot_prp2));
#else
	DMA_NOUNROLL
	for (uint32_t t = 0; t < GL2_PT_NVMMU_MAX_TAGS; t++) {
		c->slots[t] = 0ULL;
		c->slot_prp1[t] = 0ULL;
		c->slot_prp2[t] = 0ULL;
	}
#endif
	pt->dma.nvmmu_count++;

	gl2_dma_lock_release(pt);
	if (has_status)
		gl2_dma_tlbi_all(pt);
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t pa_base, uint64_t size,
				       uint64_t flags, uint64_t ctrl_status_pa)
{
	return gl2_pt_dma_nvmmu_register_mmio_ex(pt, cpu_id, pa_base, size,
						 flags, ctrl_status_pa, NULL);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_config_queue(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t cfg_packed,
				      uint64_t tcb_pa, uint64_t flags2)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if (flags2 != 0ULL)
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

	gl2_dma_lock_acquire(pt, cpu_id);

	const struct gl2_pt_dma_mmio_range *r = NULL;
	struct gl2_pt_dma_nvmmu_ctrl *c = gl2_dma_find_nvmmu_locked(pt, pa_base, &r);

	if (!c || !r) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}
	if ((flags & (GL2_PT_NVMMU_CFG_F_ENABLE_LSQ | GL2_PT_NVMMU_CFG_F_LSQ_ONLY)) &&
	    !(r->flags & GL2_PT_NVMMU_MMIO_F_SECURE_LSQ)) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}
	if (flags & GL2_PT_NVMMU_CFG_F_LSQ_ONLY) {
		if (num_tcbs != 0U || tcb_pa != 0ULL) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
		}
		gl2_dma_r_write32(pt, r, GL2_NVMMU_SECURE_LSQ_CTRL, GL2_NVMMU_SECURE_LSQ_EN);
		return gl2_dma_unlock_ret(pt, GL2_PT_OK);
	}

	/* Refuse changing or detaching a queue while any TCB on that queue is active */
	DMA_NOUNROLL
	for (uint32_t t = 0; t < GL2_PT_NVMMU_MAX_TAGS; t++) {
		uint64_t sv = c->slots[t];

		if (!(sv & GL2_NVMMU_SLOT_ACTIVE))
			continue;
		uint32_t sq = (sv & GL2_NVMMU_SLOT_IOSQ) ?
			      GL2_PT_NVMMU_Q_IOSQ : GL2_PT_NVMMU_Q_ASQ;
		if (sq == qid) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_BUSY);
		}
	}

	uint64_t old_pa = c->tcb_pa[qid];
	int rc = GL2_PT_OK;

	if (tcb_pa != 0ULL && tcb_pa != old_pa) {
		rc = gl2_dma_pin_nvmmu_aux(pt, gl2_dma_pa_to_pfn(pt, tcb_pa));
		if (rc != GL2_PT_OK) {
			return gl2_dma_unlock_ret(pt, rc);
		}
	}

	bool split32 = (r->flags & GL2_PT_NVMMU_MMIO_F_WRITEQ_32) != 0U;

	if (flags & GL2_PT_NVMMU_CFG_F_ENABLE_LSQ)
		gl2_dma_r_write32(pt, r, GL2_NVMMU_SECURE_LSQ_CTRL, GL2_NVMMU_SECURE_LSQ_EN);
	if (num_tcbs != 0U) {
		gl2_dma_r_write32(pt, r, GL2_NVMMU_NUM_TCBS, num_tcbs - 1U);
		c->num_tcbs = (uint8_t)num_tcbs;
	}

	uint64_t base_off = (qid == GL2_PT_NVMMU_Q_ASQ) ?
			    GL2_NVMMU_ASQ_TCB_BASE : GL2_NVMMU_IOSQ_TCB_BASE;

	gl2_dma_hw_write64(pt, r, base_off, tcb_pa, split32);
	c->tcb_pa[qid] = tcb_pa;

	if (old_pa != 0ULL && old_pa != tcb_pa)
		gl2_dma_unpin_nvmmu_aux(pt, gl2_dma_pa_to_pfn(pt, old_pa));

	return gl2_dma_unlock_ret(pt, GL2_PT_OK);
}

GL2_CLANG_HELPER int64_t gl2_pt_dma_nvmmu_set_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				 uint64_t pa_base, uint64_t slot_packed,
				 uint64_t req_pa, uint64_t shadow_prp_pa)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;

	uint32_t qid = (uint32_t)(slot_packed & 0xFFULL);
	uint32_t tag = (uint32_t)((slot_packed >> 8) & 0xFFULL);
	uint32_t nprps = (uint32_t)((slot_packed >> 16) & 0xFFFFULL);
	uint32_t flags = (uint32_t)(slot_packed >> 32);

	if ((qid != GL2_PT_NVMMU_Q_ASQ && qid != GL2_PT_NVMMU_Q_IOSQ) ||
	    tag >= GL2_PT_NVMMU_MAX_TAGS || nprps > GL2_PT_NVMMU_MAX_PRPS ||
	    flags != 0U)
		return GL2_PT_ERR_INVAL;
	if ((req_pa & 7ULL) != 0ULL)
		return GL2_PT_ERR_FAULT;

	/* Snapshot caller TCB template once into GL2 stack (zero TOCTOU) */
	union {
		struct gl2_pt_nvmmu_tcb_req s;
		uint64_t w[16];
	} req_u;
#ifdef GL2_PTMON_UNITY
	{
		int crc = gl2_pt_copy_non_mon_ram(pt, req_pa, sizeof(req_u),
						  &req_u, GL2_PT_ERR_PERM);
		if (crc != GL2_PT_OK)
			return crc;
	}
#else
	if (!gl2_dma_range_in_ram(pt, req_pa, sizeof(struct gl2_pt_nvmmu_tcb_req)))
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
	{
		const uint64_t *req_src = (const uint64_t *)gl2_dma_pa_to_va(pt, req_pa);

		for (uint32_t w = 0; w < 16U; w++)
			req_u.w[w] = __atomic_load_n(&req_src[w], __ATOMIC_RELAXED);
	}
#endif

	struct gl2_pt_nvmmu_tcb_req *req_p = &req_u.s;

	if (req_p->opcode != 0U || req_p->command_id != (uint8_t)tag ||
	    (req_p->dma_flags & ~GL2_NVMMU_TCB_FLAGS_ALLOWED) != 0U)
		return GL2_PT_ERR_INVAL;

	/*
	 * Bound the 0-based 4 KiB block count tightly against nprps and prp1's
	 * sub-page offset (matching apple_nvme_setup_prps). Both lower and upper
	 * bounds are enforced so hardware can never treat a caller-writable prp2
	 * (nprps == 2) as a PRP list pointer, treat the shadow PRP list page
	 * (nprps >= 3) as a direct data page on a short transfer, or read past
	 * the validated shadow PRP list.
	 */
	if (nprps == 0U) {
		if (req_p->prp1 != 0ULL || req_p->prp2 != 0ULL ||
		    (req_p->dma_flags & GL2_NVMMU_TCB_DMA_MASK) != 0U ||
		    shadow_prp_pa != 0ULL)
			return GL2_PT_ERR_INVAL;
	} else {
		uint64_t span = ((uint64_t)req_p->length + 1ULL) * GL2_PT_4K_SIZE +
				(req_p->prp1 & GL2_PT_4K_MASK);

		if (req_p->prp1 == 0ULL ||
		    (nprps == 1U ? req_p->prp2 != 0ULL : req_p->prp2 == 0ULL) ||
		    (nprps == 2U && (req_p->prp2 & GL2_PT_4K_MASK) != 0ULL) ||
		    (nprps < 3U ? shadow_prp_pa != 0ULL :
		     (shadow_prp_pa == 0ULL || (shadow_prp_pa & GL2_PT_PAGE_MASK) != 0ULL ||
		      !gl2_dma_pa_in_ram(pt, shadow_prp_pa))) ||
		    span <= (uint64_t)(nprps - 1U) * GL2_PT_4K_SIZE ||
		    span > (uint64_t)nprps * GL2_PT_4K_SIZE)
			return GL2_PT_ERR_INVAL;
	}

	gl2_dma_lock_acquire(pt, cpu_id);

	struct gl2_pt_dma_nvmmu_ctrl *c = gl2_dma_find_nvmmu_locked(pt, pa_base, NULL);

	if (!c || c->tcb_pa[qid] == 0ULL) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}
	if (tag >= c->num_tcbs) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
	}
	if (c->slots[tag] & GL2_NVMMU_SLOT_ACTIVE) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_BUSY);
	}

	uint64_t shadow_pfn = 0ULL;
	bool coherent = (c->coherent != 0U);
	int rc = GL2_PT_OK;

	if (nprps >= 3U) {
		shadow_pfn = gl2_dma_pa_to_pfn(pt, shadow_prp_pa);
		rc = gl2_dma_claim_nvmmu_prp_frame(pt, shadow_pfn);
		if (rc != GL2_PT_OK) {
			return gl2_dma_unlock_ret(pt, rc);
		}
	}

	uint64_t prev_pfn = UINT64_MAX;

	if (nprps >= 1U) {
		if (!gl2_dma_pa_in_ram(pt, req_p->prp1)) {
			rc = GL2_PT_ERR_ACCES;
			goto err_release_shadow;
		}
		prev_pfn = gl2_dma_pa_to_pfn(pt, req_p->prp1 & ~GL2_PT_PAGE_MASK);

		rc = gl2_dma_pin_ordinary_pfn(pt, prev_pfn);
		if (rc != GL2_PT_OK)
			goto err_release_shadow;

		if (nprps == 2U) {
			if (!gl2_dma_pa_in_ram(pt, req_p->prp2)) {
				rc = GL2_PT_ERR_ACCES;
				goto err_release_prev;
			}
			uint64_t p2_pfn = gl2_dma_pa_to_pfn(pt, req_p->prp2 & ~GL2_PT_PAGE_MASK);

			if (p2_pfn != prev_pfn) {
				rc = gl2_dma_pin_ordinary_pfn(pt, p2_pfn);
				if (rc != GL2_PT_OK)
					goto err_release_prev;
			}
		} else if (nprps >= 3U) {
			uint32_t list_rem = nprps - 1U;
			uint64_t src_pa = req_p->prp2;
			uint64_t chk_len = (list_rem <= 32U) ? ((uint64_t)list_rem * 8ULL) : GL2_PT_4K_SIZE;

			if ((src_pa & (list_rem <= 32U ? 7ULL : GL2_PT_4K_MASK)) != 0ULL ||
			    (src_pa & GL2_PT_4K_MASK) + chk_len > GL2_PT_4K_SIZE) {
				rc = GL2_PT_ERR_FAULT;
				goto err_release_prev;
			}
#ifdef GL2_PTMON_UNITY
			rc = gl2_pt_copy_non_mon_ram(pt, src_pa, (size_t)chk_len,
						     NULL, GL2_PT_ERR_PERM);
			if (rc != GL2_PT_OK)
				goto err_release_prev;
#else
			if (!gl2_dma_range_in_ram(pt, src_pa, chk_len)) {
				rc = GL2_PT_ERR_FAULT;
				goto err_release_prev;
			}
			{
				uint64_t src_pfn = gl2_dma_pa_to_pfn(pt, src_pa & ~GL2_PT_PAGE_MASK);

				if (gl2_fr_type(__atomic_load_n(&frames[src_pfn], __ATOMIC_ACQUIRE)) ==
				    GL2_PT_FRAME_MONITOR) {
					rc = GL2_PT_ERR_PERM;
					goto err_release_prev;
				}
			}
#endif

			const uint64_t *src_words =
				(const uint64_t *)gl2_dma_pa_to_va(pt, src_pa);
			uint64_t *dst_words =
				(uint64_t *)gl2_dma_pa_to_va(pt, shadow_prp_pa);
			uint32_t src_idx = 0U;
			uint32_t src_hops = 0U;
			uint32_t dst_sub = 0U;
			uint32_t dst_idx = 0U;

			/* Caller PRP pool may be non-coherent (NC); drop stale cache lines */
			if (!coherent)
				gl2_dma_clean_inval_poc(src_words,
							(list_rem <= 32U) ?
							((size_t)list_rem * 8U) : GL2_PT_4K_SIZE);

			uint32_t fail_pinned = 0U;

			for (uint32_t k = 0; k < list_rem; k++) {
				if (src_idx == GL2_NVMMU_PRP_PER_4K - 1U &&
				    (list_rem - k) > 1U) {
					uint64_t next_src = __atomic_load_n(&src_words[src_idx],
									    __ATOMIC_RELAXED);

					if (src_hops >= GL2_NVMMU_PRP_MAX_SUBPAGES ||
					    (next_src & GL2_PT_4K_MASK) != 0ULL) {
						fail_pinned = k + 1U;
						rc = GL2_PT_ERR_FAULT;
						break;
					}
#ifdef GL2_PTMON_UNITY
					rc = gl2_pt_copy_non_mon_ram(pt, next_src, GL2_PT_4K_SIZE,
								     NULL, GL2_PT_ERR_PERM);
					if (rc != GL2_PT_OK) {
						fail_pinned = k + 1U;
						break;
					}
#else
					if (!gl2_dma_range_in_ram(pt, next_src, GL2_PT_4K_SIZE)) {
						fail_pinned = k + 1U;
						rc = GL2_PT_ERR_FAULT;
						break;
					}
					{
						uint64_t next_pfn = gl2_dma_pa_to_pfn(
							pt, next_src & ~GL2_PT_PAGE_MASK);

						if (gl2_fr_type(__atomic_load_n(&frames[next_pfn],
										__ATOMIC_ACQUIRE)) ==
						    GL2_PT_FRAME_MONITOR) {
							fail_pinned = k + 1U;
							rc = GL2_PT_ERR_PERM;
							break;
						}
					}
#endif
					src_words = (const uint64_t *)gl2_dma_pa_to_va(pt,
										       next_src);
					if (!coherent)
						gl2_dma_clean_inval_poc(src_words, GL2_PT_4K_SIZE);
					src_idx = 0U;
					src_hops++;
				}

				uint64_t data_pa = __atomic_load_n(&src_words[src_idx++],
								   __ATOMIC_RELAXED);

				if ((data_pa & GL2_PT_4K_MASK) != 0ULL ||
				    !gl2_dma_pa_in_ram(pt, data_pa)) {
					fail_pinned = k + 1U;
					rc = GL2_PT_ERR_ACCES;
					break;
				}
				uint64_t data_pfn = gl2_dma_pa_to_pfn(pt,
								      data_pa & ~GL2_PT_PAGE_MASK);

				if (data_pfn != prev_pfn) {
					rc = gl2_dma_pin_ordinary_pfn(pt, data_pfn);
					if (rc != GL2_PT_OK) {
						fail_pinned = k + 1U;
						break;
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
			if (fail_pinned != 0U) {
				gl2_dma_unpin_and_zero_nvmmu_prps(
					pt, req_p->prp1, 0ULL, shadow_prp_pa,
					fail_pinned, nprps, coherent);
				goto err_release_shadow;
			}
			__atomic_thread_fence(__ATOMIC_RELEASE);
			if (!coherent)
				gl2_dma_clean_poc(dst_words,
						  ((size_t)dst_sub * GL2_PT_4K_SIZE) +
						  ((size_t)dst_idx * 8U));
			req_p->prp2 = shadow_prp_pa;
		}
	}

	uint64_t tcb_pa = c->tcb_pa[qid];
	uint64_t *tcb_dst = (uint64_t *)((uint8_t *)gl2_dma_pa_to_va(pt, tcb_pa) +
					 ((uint64_t)tag * GL2_NVMMU_TCB_SIZE));

#ifdef GL2_PTMON_UNITY
	memcpy(tcb_dst, &req_u, sizeof(req_u));
#else
	for (uint32_t w = 0; w < 16U; w++)
		__atomic_store_n(&tcb_dst[w], req_u.w[w], __ATOMIC_RELAXED);
#endif
	if (!coherent)
		gl2_dma_clean_poc(tcb_dst, GL2_NVMMU_TCB_SIZE);

	gl2_dma_adjust_nvmmu_valid(pt, gl2_dma_pa_to_pfn(pt, tcb_pa), 1);
	c->slot_prp1[tag] = req_p->prp1;
	c->slot_prp2[tag] = req_p->prp2;
	c->slots[tag] = GL2_NVMMU_SLOT_ACTIVE |
			((qid == GL2_PT_NVMMU_Q_IOSQ) ? GL2_NVMMU_SLOT_IOSQ : 0ULL) |
			(((uint64_t)nprps) << GL2_NVMMU_SLOT_NPRPS_SHIFT) |
			(shadow_pfn << GL2_NVMMU_SLOT_PRP_PFN_SHIFT);

	return gl2_dma_unlock_ret(pt, GL2_PT_OK);

err_release_prev:
	gl2_dma_release_frame_ref(pt, prev_pfn);
err_release_shadow:
	if (nprps >= 3U)
		gl2_dma_adjust_nvmmu_valid(pt, shadow_pfn, -1);
	return gl2_dma_unlock_ret(pt, rc);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_inval_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t pa_base, uint64_t slot_packed,
				   uint64_t *stat_out)
{
	if (stat_out)
		*stat_out = 0ULL;
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;

	uint32_t qid = (uint32_t)(slot_packed & 0xFFULL);
	uint32_t tag = (uint32_t)((slot_packed >> 8) & 0xFFULL);
	uint64_t flags = slot_packed >> 16;

	if ((qid != GL2_PT_NVMMU_Q_ASQ && qid != GL2_PT_NVMMU_Q_IOSQ) ||
	    tag >= GL2_PT_NVMMU_MAX_TAGS || flags != 0ULL)
		return GL2_PT_ERR_INVAL;

	gl2_dma_lock_acquire(pt, cpu_id);

	const struct gl2_pt_dma_mmio_range *r = NULL;
	struct gl2_pt_dma_nvmmu_ctrl *c = gl2_dma_find_nvmmu_locked(pt, pa_base, &r);

	if (!c || !r) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}

	gl2_dma_r_write32(pt, r, GL2_NVMMU_TCB_INVAL, tag);
	uint32_t stat = gl2_dma_r_read32(pt, r, GL2_NVMMU_TCB_STAT);

	if (stat_out)
		*stat_out = (uint64_t)stat;
	if (stat != 0U) {
		/* Hardware did not invalidate the TCB: keep all pins intact. */
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_IO);
	}

	if (c->slots[tag] & GL2_NVMMU_SLOT_ACTIVE) {
		uint32_t slot_q = (c->slots[tag] & GL2_NVMMU_SLOT_IOSQ) ?
				  GL2_PT_NVMMU_Q_IOSQ : GL2_PT_NVMMU_Q_ASQ;
		if (slot_q == qid)
			gl2_dma_nvmmu_release_slot_locked(pt, c, tag);
	}

	return gl2_dma_unlock_ret(pt, GL2_PT_OK);
}

static __attribute__((noinline)) int
gl2_dma_nvmmu_quiesce_ctrl_locked(struct gl2_pt_state *pt,
				  const struct gl2_pt_dma_mmio_range *r,
				  struct gl2_pt_dma_nvmmu_ctrl *c,
				  bool hw_stopped, bool pwr, bool unpin_tcb)
{
	DMA_NOUNROLL
	for (uint32_t t = 0; t < GL2_PT_NVMMU_MAX_TAGS; t++) {
		if (!(c->slots[t] & GL2_NVMMU_SLOT_ACTIVE))
			continue;
		uint32_t stat = 0U;

		if (pwr && r) {
			gl2_dma_r_write32(pt, r, GL2_NVMMU_TCB_INVAL, t);
			stat = gl2_dma_r_read32(pt, r, GL2_NVMMU_TCB_STAT);
		}
		if (!hw_stopped && stat != 0U)
			return GL2_PT_ERR_BUSY;
		gl2_dma_nvmmu_release_slot_locked(pt, c, t);
	}
	if (unpin_tcb && pwr && r) {
		bool split32 = (r->flags & GL2_PT_NVMMU_MMIO_F_WRITEQ_32) != 0U;

		gl2_dma_r_write32(pt, r, GL2_NVMMU_SECURE_LSQ_CTRL, 0U);
		gl2_dma_r_write32(pt, r, GL2_NVMMU_NUM_TCBS, 0U);
		gl2_dma_hw_write64(pt, r, GL2_NVMMU_ASQ_TCB_BASE, 0ULL, split32);
		gl2_dma_hw_write64(pt, r, GL2_NVMMU_IOSQ_TCB_BASE, 0ULL, split32);
	}
	for (uint32_t q = 0; q < 2U; q++) {
		uint64_t tpa = c->tcb_pa[q];

		if (tpa != 0ULL && gl2_dma_pa_in_ram(pt, tpa)) {
			uint64_t *w = (uint64_t *)gl2_dma_pa_to_va(pt, tpa);

#ifdef GL2_PTMON_UNITY
			memset(w, 0, GL2_PT_NVMMU_MAX_TAGS * GL2_NVMMU_TCB_SIZE);
#else
			for (uint32_t i = 0; i < (GL2_PT_NVMMU_MAX_TAGS * 16U); i++)
				__atomic_store_n(&w[i], 0ULL, __ATOMIC_RELAXED);
#endif
			if (!c->coherent)
				gl2_dma_clean_poc(w, GL2_PT_NVMMU_MAX_TAGS * GL2_NVMMU_TCB_SIZE);
			if (unpin_tcb && (q == 0U || tpa != c->tcb_pa[0]))
				gl2_dma_unpin_nvmmu_aux(pt, gl2_dma_pa_to_pfn(pt, tpa));
		}
		if (unpin_tcb)
			c->tcb_pa[q] = 0ULL;
	}
	return GL2_PT_OK;
}

static inline bool
gl2_dma_nvmmu_hw_stopped(const struct gl2_pt_state *pt,
			 const struct gl2_pt_dma_nvmmu_ctrl *c)
{
	uint64_t st_base_va = GL2_PT_MON_MMIO_VA_BASE + (uint64_t)c->status_mon_va_off;
	uint32_t cc = gl2_dma_hw_read32(pt, st_base_va + GL2_NVME_REG_CC,
					c->status_pa + GL2_NVME_REG_CC);
	uint32_t csts = gl2_dma_hw_read32(pt, st_base_va + GL2_NVME_REG_CSTS,
					  c->status_pa + GL2_NVME_REG_CSTS);

	return (cc & GL2_NVME_CC_ENABLE) == 0U && (csts & GL2_NVME_CSTS_RDY) == 0U;
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_reset_ctrl(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t pa_base, uint64_t flags)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if ((flags & ~GL2_PT_NVMMU_RESET_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;

	bool force_stopped = (flags & GL2_PT_NVMMU_RESET_F_STOPPED) != 0ULL;

	gl2_dma_lock_acquire(pt, cpu_id);

	const struct gl2_pt_dma_mmio_range *r = NULL;
	struct gl2_pt_dma_nvmmu_ctrl *c = gl2_dma_find_nvmmu_locked(pt, pa_base, &r);

	if (!c || !r) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}

	bool hw_stopped = false;

	if (force_stopped) {
		if (!c->has_status) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_PERM);
		}
		if (!gl2_dma_nvmmu_hw_stopped(pt, c)) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_BUSY);
		}
		hw_stopped = true;
	}

	int rc = gl2_dma_nvmmu_quiesce_ctrl_locked(pt, r, c, hw_stopped, true, false);

	return gl2_dma_unlock_ret(pt, rc);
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
#define GL2_UAT_MAX_REG_PAGES		64ULL

static inline uint32_t gl2_dma_uat_oas_bits(const struct gl2_pt_dma_uat_state *u)
{
#ifdef GL2_PTMON_UNITY
	return u->inv_oas_bits ? (uint32_t)u->inv_oas_bits : 42U;
#else
	return (u && u->inv_oas_bits != 0U) ? (uint32_t)u->inv_oas_bits : 42U;
#endif
}

static inline uint64_t gl2_dma_uat_oas_mask(const struct gl2_pt_dma_uat_state *u)
{
#ifdef GL2_PTMON_UNITY
	return u->oas_mask ? u->oas_mask : ((1ULL << gl2_dma_uat_oas_bits(u)) - 1ULL);
#else
	if (u && u->oas_mask != 0ULL)
		return u->oas_mask;
	uint32_t bits = gl2_dma_uat_oas_bits(u);

	return (bits >= 64U) ? UINT64_MAX : ((1ULL << bits) - 1ULL);
#endif
}

/* Reject any bit set between the fixed hardware OAS width and bit 51 (bits [51:oas]). */
static inline bool gl2_dma_uat_has_bad_hi_bits(const struct gl2_pt_dma_uat_state *u,
					       uint64_t val)
{
	uint64_t hi_mask = 0x000FFFFFFFFFFFFFULL & ~gl2_dma_uat_oas_mask(u);

	return (val & hi_mask) != 0ULL;
}

/* Reject any bit set between the fixed hardware OAS width and bit 47 (TTBR [47:oas]). */
static inline bool gl2_dma_uat_ttbr_has_bad_hi_bits(const struct gl2_pt_dma_uat_state *u,
						    uint64_t val)
{
	uint64_t hi_mask = 0x0000FFFFFFFFFFFFULL & ~gl2_dma_uat_oas_mask(u);

	return (val & hi_mask) != 0ULL;
}

GL2_DMA_NOINLINE void gl2_dma_uat_tlbi_hw_all(void)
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

#define gl2_dma_uat_pin_root_aux(pt, pfn) \
	gl2_dma_pin_aux_ex((pt), (pfn), GL2_PT_FRAME_GPU_UAT_PT, 2U << 1)
#define gl2_dma_uat_unpin_root_aux(pt, pfn) gl2_dma_unpin_aux_ex((pt), (pfn), true)

static int gl2_dma_uat_pin_child_ref(struct gl2_pt_state *pt, uint64_t pfn,
				     uint32_t expected_level, bool parent_reserved)
{
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = gl2_dma_load_fr_unlocked(frames, pfn);
		if (gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT ||
		    gl2_fr_level(cur) != expected_level ||
		    (!parent_reserved && gl2_fr_is_uat_reserved(cur)))
			return GL2_PT_ERR_ACCES;

		uint64_t ref = gl2_fr_ref_cnt(cur);

		if (ref >= gl2_fr_ref_max(GL2_PT_FRAME_GPU_UAT_PT))
			return GL2_PT_ERR_OVERFLOW;

		uint64_t next = gl2_fr_with_ref_cnt(cur, ref + 1ULL);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next, false,
						__ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

#define gl2_dma_uat_adjust_valid(pt, pfn, delta) \
	gl2_dma_adjust_valid_ex((pt), (pfn), (delta), true)

static void gl2_dma_uat_release_or_unpin(struct gl2_pt_state *pt,
					 uint64_t pfn, bool is_aux)
{
	if (is_aux)
		gl2_dma_uat_unpin_root_aux(pt, pfn);
	else
		gl2_dma_release_frame_ref(pt, pfn);
}

static __attribute__((noinline)) void
gl2_dma_uat_drain_tlbi_locked(struct gl2_pt_state *pt)
{
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint32_t cnt = u->tlbi_pin_count;

	gl2_dma_uat_tlbi_hw_all();
	if (cnt == 0U)
		return;
	if (cnt > GL2_PT_UAT_MAX_TLBI_PINS)
		cnt = GL2_PT_UAT_MAX_TLBI_PINS;

	for (uint32_t i = 0; i < cnt; i++) {
		uint32_t entry = u->tlbi_pins[i];

		gl2_dma_uat_release_or_unpin(
			pt, (uint64_t)(entry & GL2_UAT_TLBI_PIN_PFN_MASK),
			(entry & GL2_UAT_TLBI_PIN_AUX) != 0U);
		u->tlbi_pins[i] = 0U;
	}
	u->tlbi_pin_count = 0U;
}

static __attribute__((noinline)) void
gl2_dma_uat_queue_tlbi_pin_locked(struct gl2_pt_state *pt,
				  uint64_t pfn, bool is_aux)
{
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;

	if (pfn > (uint64_t)GL2_UAT_TLBI_PIN_PFN_MASK) {
		gl2_dma_uat_tlbi_hw_all();
		gl2_dma_uat_release_or_unpin(pt, pfn, is_aux);
		return;
	}
	if (u->tlbi_pin_count >= GL2_PT_UAT_MAX_TLBI_PINS)
		gl2_dma_uat_drain_tlbi_locked(pt);
	u->tlbi_pins[u->tlbi_pin_count++] =
		((uint32_t)pfn & GL2_UAT_TLBI_PIN_PFN_MASK) |
		(is_aux ? GL2_UAT_TLBI_PIN_AUX : 0U);
}

static bool gl2_dma_uat_mmio_leaf_allowed(const struct gl2_pt_state *pt, uint64_t pa)
{
	if (gl2_dma_overlaps_protected(pt, pa, GL2_PT_PAGE_SIZE, true))
		return false;
	/* Never allow any inventoried DMA MMIO range (including unclaimed/unmediated). */
	uint32_t dcnt = pt->dma.mmio_count;

	if (dcnt > GL2_PT_MAX_DMA_MMIO)
		dcnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < dcnt; i++) {
		if (pt->dma.mmio[i].kind != GL2_PT_DMA_MMIO_KIND_NONE &&
		    gl2_dma_ranges_overlap(pa, GL2_PT_PAGE_SIZE,
					   pt->dma.mmio[i].pa_base, pt->dma.mmio[i].size))
			return false;
	}
	/* Strict allowlist built from DT at boot. */
	const struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint32_t ucnt = u->mmio_count;

	if (ucnt > GL2_PT_MAX_DMA_UAT_MMIO)
		ucnt = GL2_PT_MAX_DMA_UAT_MMIO;
	for (uint32_t i = 0; i < ucnt; i++) {
		uint64_t base = u->mmio[i].pa_base;
		uint64_t esz = u->mmio[i].size;

		if (pa >= base && (pa - base) <= esz &&
		    GL2_PT_PAGE_SIZE <= esz - (pa - base))
			return true;
	}
	return false;
}

static bool gl2_dma_uat_reserved_page_idx(const struct gl2_pt_dma_uat_state *u,
					  uint64_t pa, uint32_t *ri_out,
					  uint32_t *pi_out)
{
	for (uint32_t i = 0; i < u->res_count; i++) {
		if (u->res_role[i] != GL2_PT_UAT_ROLE_FW_ROOT &&
		    u->res_role[i] != GL2_PT_UAT_ROLE_RES_TABLE)
			continue;
		if (pa >= u->res_base[i] &&
		    (pa - u->res_base[i]) < (uint64_t)u->res_size[i]) {
			uint32_t pi = (uint32_t)((pa - u->res_base[i]) >> GL2_PT_PAGE_SHIFT);

			if (pi < 64U) {
				if (ri_out)
					*ri_out = i;
				if (pi_out)
					*pi_out = pi;
				return true;
			}
		}
	}
	return false;
}

static bool gl2_dma_uat_is_any_fw_root_page(const struct gl2_pt_dma_uat_state *u,
					    uint64_t pa)
{
	for (uint32_t i = 0; i < u->res_count; i++) {
		if (u->res_role[i] != GL2_PT_UAT_ROLE_FW_ROOT)
			continue;
		if (pa == u->res_base[i])
			return true;
		if (u->res_sec_root[i] != 0U &&
		    pa == u->res_base[i] + ((uint64_t)u->res_sec_root[i] << GL2_PT_PAGE_SHIFT))
			return true;
	}
	return false;
}

static inline uint32_t gl2_dma_uat_slot_key(uint32_t ri, uint32_t pi, uint32_t idx)
{
	return (ri << 17) | (pi << 11) | idx;
}

/* Position of the record for key, or where it would be inserted. */
static __attribute__((noinline)) uint32_t gl2_dma_uat_slot_find(const struct gl2_pt_dma_uat_state *u,
				      uint32_t key, bool *found)
{
	uint32_t lo = 0U;
	uint32_t hi = u->mon_slot_count;

	if (hi > GL2_PT_UAT_MAX_OWNED_SLOTS)
		hi = GL2_PT_UAT_MAX_OWNED_SLOTS;
	*found = false;
	while (lo < hi) {
		uint32_t mid = lo + ((hi - lo) >> 1);
		uint32_t k = (uint32_t)(u->mon_slots[mid] >> 32);

		if (k == key) {
			*found = true;
			return mid;
		}
		if (k < key)
			lo = mid + 1U;
		else
			hi = mid;
	}
	return lo;
}

/*
 * True if the monitor wrote the entry at (ri, pi, idx) of a firmware-reserved
 * table. *pfn_out is the child frame that entry holds a reference on. The
 * table word itself is never trusted for this: GPU firmware can rewrite it.
 */
static bool gl2_dma_uat_slot_get(const struct gl2_pt_dma_uat_state *u,
				 uint32_t ri, uint32_t pi, uint32_t idx,
				 uint64_t *pfn_out)
{
	bool found;

	if (ri >= GL2_PT_UAT_MAX_REGIONS || pi >= 64U || idx >= GL2_PT_ENTRIES_PER_PAGE)
		return false;
	uint32_t pos = gl2_dma_uat_slot_find(u, gl2_dma_uat_slot_key(ri, pi, idx), &found);

	if (found && pfn_out)
		*pfn_out = u->mon_slots[pos] & 0xFFFFFFFFULL;
	return found;
}

static void gl2_dma_uat_slot_set(struct gl2_pt_dma_uat_state *u,
				 uint32_t ri, uint32_t pi, uint32_t idx,
				 uint64_t pfn)
{
	uint32_t key = gl2_dma_uat_slot_key(ri, pi, idx);
	uint64_t rec = ((uint64_t)key << 32) | (pfn & 0xFFFFFFFFULL);
	bool found;
	uint32_t pos = gl2_dma_uat_slot_find(u, key, &found);

	if (!found) {
		uint32_t cnt = u->mon_slot_count;

		if (cnt >= GL2_PT_UAT_MAX_OWNED_SLOTS)
			return;
		for (uint32_t i = cnt; i > pos; i--)
			u->mon_slots[i] = u->mon_slots[i - 1U];
		u->mon_slot_count = (uint16_t)(cnt + 1U);
	}
	u->mon_slots[pos] = rec;
}

static void gl2_dma_uat_slot_clear(struct gl2_pt_dma_uat_state *u,
				   uint32_t ri, uint32_t pi, uint32_t idx)
{
	bool found;
	uint32_t pos = gl2_dma_uat_slot_find(u, gl2_dma_uat_slot_key(ri, pi, idx), &found);

	if (!found)
		return;
	uint32_t cnt = u->mon_slot_count;

	for (uint32_t i = pos; i + 1U < cnt; i++)
		u->mon_slots[i] = u->mon_slots[i + 1U];
	u->mon_slots[cnt - 1U] = 0ULL;
	u->mon_slot_count = (uint16_t)(cnt - 1U);
}

/*
 * GPU-side (shader) write permission of a leaf, in the driver's encoding:
 * AP 0 grants it with UXN set, AP 2 when UXN and PXN differ.
 */
static inline bool gl2_dma_uat_leaf_gpu_writable(uint64_t pte)
{
	uint32_t ap = (uint32_t)((pte >> 6) & 3ULL);
	bool pxn = (pte & (1ULL << 53)) != 0ULL;
	bool uxn = (pte & (1ULL << 54)) != 0ULL;

	return (ap == 0U && uxn) || (ap == 2U && uxn != pxn);
}

static inline bool gl2_dma_uat_reserved_level_locked_busy(uint64_t fr, uint32_t want_level)
{
	if (gl2_fr_level(fr) == want_level)
		return false;
	return gl2_fr_is_root(fr) ||
	       gl2_fr_ref_cnt(fr) != 0ULL ||
	       gl2_fr_aux_cnt(fr) > 1U ||
	       gl2_fr_valid_cnt(fr) != 0U;
}

static GL2_CLANG_SINGLE void
gl2_dma_uat_set_reserved_level_locked(struct gl2_pt_state *pt,
				      uint64_t page_pa, uint32_t level)
{
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return;
	uint64_t pfn = gl2_dma_pa_to_pfn(pt, page_pa);
	uint64_t *frames = gl2_dma_frames(pt);

	for (;;) {
		uint64_t cur = gl2_dma_load_fr_unlocked(frames, pfn);
		if (gl2_fr_type(cur) != GL2_PT_FRAME_GPU_UAT_PT || !gl2_fr_is_uat_reserved(cur))
			return;
		if (gl2_fr_level(cur) == level || gl2_dma_uat_reserved_level_locked_busy(cur, level))
			return;

		uint64_t next = (cur & ~GL2_FR_LEVEL_MASK) |
				(((uint64_t)level & 0x3ULL) << GL2_FR_LEVEL_SHIFT);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next, false,
						__ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return;
	}
}

static uint32_t gl2_dma_uat_fw_roots(const struct gl2_pt_dma_uat_state *u,
				     uint32_t ri, uint64_t roots[2])
{
	roots[0] = u->res_base[ri];
	if (u->res_sec_root[ri] != 0U) {
		roots[1] = u->res_base[ri] +
			   ((uint64_t)u->res_sec_root[ri] << GL2_PT_PAGE_SHIFT);
		return 2U;
	}
	return 1U;
}

static inline uint64_t gl2_uat_scan_loc(uint8_t role, uint8_t page_idx,
					uint8_t level, uint16_t entry_idx)
{
	return (uint64_t)entry_idx |
	       ((uint64_t)role << 16) |
	       ((uint64_t)page_idx << 24) |
	       ((uint64_t)level << 32);
}

static inline uint32_t gl2_uat_scan_detail(uint8_t reason, uint8_t target_type,
					   uint8_t flags)
{
	return (uint32_t)reason |
	       ((uint32_t)target_type << 8) |
	       ((uint32_t)flags << 16);
}

/*
 * Returns true if pa/fr belongs to this GPU's sealed reserved-table inventory
 * (FW_ROOT, RES_TABLE, or TTBAT), is currently typed GPU_UAT_PT, carries the
 * reserved flag, and is not frozen.
 *
 * A firmware self-map leaf to these frames is accepted by the scan only when
 * it denies GPU-side (shader) write. The kernel cannot create or change such
 * a leaf from the CPU: WRITE_ENTRY(level 0) and WRITE_RANGE are refused on
 * reserved pages, these frames are never kernel-writable and cannot be
 * untyped/retyped, and reserved L3 leaves are never reference-counted.
 *
 * This does not confine the GPU firmware processor. Code running there can
 * rewrite reserved tables through the self-map, and after ADOPT the scan only
 * detects that. See "residual exposure" in gl2_ptmon_abi.md.
 */
static bool gl2_dma_uat_is_reserved_table_frame(const struct gl2_pt_dma_uat_state *u,
						uint64_t pa, uint64_t fr)
{
	if (gl2_fr_type(fr) != GL2_PT_FRAME_GPU_UAT_PT ||
	    !gl2_fr_is_uat_reserved(fr) ||
	    gl2_fr_is_frozen(fr))
		return false;
	for (uint32_t i = 0; i < u->res_count; i++) {
		uint8_t role = u->res_role[i];

		if (role != GL2_PT_UAT_ROLE_FW_ROOT &&
		    role != GL2_PT_UAT_ROLE_RES_TABLE &&
		    role != GL2_PT_UAT_ROLE_TTBAT)
			continue;
		if (pa >= u->res_base[i] &&
		    (pa - u->res_base[i]) < (uint64_t)u->res_size[i])
			return true;
	}
	return false;
}

static __attribute__((noinline)) void
gl2_dma_uat_record_scan_fail(struct gl2_pt_dma_uat_state *u,
			     uint64_t table_pa, uint64_t pte,
			     uint64_t target_pa, uint64_t loc,
			     uint32_t detail, bool *failed)
{
	uint16_t entry_idx = (uint16_t)(loc & 0xFFFFULL);
	uint8_t role = (uint8_t)((loc >> 16) & 0xFFULL);
	uint8_t page_idx = (uint8_t)((loc >> 24) & 0xFFULL);
	uint8_t level = (uint8_t)((loc >> 32) & 0xFFULL);
	uint8_t reason = (uint8_t)(detail & 0xFFU);
	uint8_t target_type = (uint8_t)((detail >> 8) & 0xFFU);
	uint8_t flags = (uint8_t)((detail >> 16) & 0xFFU);
	struct gl2_pt_uat_scan_log *log = &u->scan_log;

	if (!*failed) {
		uint64_t next_seq = __atomic_load_n(&u->scan_fail.seq, __ATOMIC_RELAXED) + 1ULL;

		*failed = true;
		u->scan_fail.pte = pte;
		u->scan_fail.target_pa = target_pa;
		u->scan_fail.table_pa = table_pa;
		u->scan_fail.entry_idx = entry_idx;
		u->scan_fail.region_role = role;
		u->scan_fail.page_idx = page_idx;
		u->scan_fail.level = level;
		u->scan_fail.reason = reason;
		u->scan_fail.target_type = target_type;
		u->scan_fail.flags = flags;
		u->scan_fail.reserved = 0ULL;
		__atomic_store_n(&u->scan_fail.seq, next_seq, __ATOMIC_RELEASE);

		log->total_count = 0U;
		log->recorded = 0U;
		for (uint32_t i = 0; i < GL2_PT_UAT_SCAN_ERR_COUNT; i++)
			log->reason_counts[i] = 0U;
		log->seq = next_seq;
	}

	log->total_count++;
	if (reason < GL2_PT_UAT_SCAN_ERR_COUNT)
		log->reason_counts[reason]++;

	uint32_t rec = log->recorded;

	if (rec < GL2_PT_UAT_SCAN_LOG_MAX) {
		for (uint32_t i = 0; i < rec; i++) {
			const struct gl2_pt_uat_scan_entry *e = &log->entries[i];

			if (e->reason == reason && e->level == level &&
			    e->target_type == target_type &&
			    (target_pa != 0ULL ? (e->target_pa == target_pa) :
						 (e->pte == pte)))
				return;
		}
		struct gl2_pt_uat_scan_entry *dst = &log->entries[rec];

		dst->pte = pte;
		dst->target_pa = target_pa;
		dst->table_pa = table_pa;
		dst->entry_idx = entry_idx;
		dst->region_role = role;
		dst->page_idx = page_idx;
		dst->level = level;
		dst->reason = reason;
		dst->target_type = target_type;
		dst->flags = flags;
		log->recorded = rec + 1U;
	}
}

GL2_UNITY_HELPER __attribute__((noinline)) void
gl2_pt_diag_sync_uat_scan(const struct gl2_pt_state *pt, struct gl2_pt_diag_view *diag)
{
#ifndef GL2_PTMON_UNITY
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return;
#endif
	if (!diag || diag->magic != GL2_PT_DIAG_MAGIC)
		return;

	const struct gl2_pt_uat_scan_diag *src = &pt->dma.uat.scan_fail;
	struct gl2_pt_uat_scan_diag *dst = &diag->uat_scan_fail;
	struct gl2_pt_uat_scan_log *dlog = &diag->uat_scan_log;
	uint64_t seq = __atomic_load_n(&src->seq, __ATOMIC_ACQUIRE);

	if (seq == 0ULL) {
		__atomic_store_n(&dst->seq, 0ULL, __ATOMIC_RELEASE);
		__atomic_store_n(&dlog->seq, 0ULL, __ATOMIC_RELEASE);
		return;
	}

	const struct gl2_pt_uat_scan_log *slog = &pt->dma.uat.scan_log;
	uint32_t rec = slog->recorded;

	if (rec > GL2_PT_UAT_SCAN_LOG_MAX)
		rec = GL2_PT_UAT_SCAN_LOG_MAX;

#ifdef GL2_PTMON_UNITY
	memcpy(&dst->pte, &src->pte,
	       sizeof(*dst) - offsetof(struct gl2_pt_uat_scan_diag, pte));
	dst->reserved = 0ULL;
	dlog->total_count = slog->total_count;
	dlog->recorded = rec;
	memcpy(dlog->reason_counts, slog->reason_counts, sizeof(dlog->reason_counts));
	memcpy(dlog->entries, slog->entries, rec * sizeof(dlog->entries[0]));
#else
	__atomic_store_n(&dst->pte, __atomic_load_n(&src->pte, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->target_pa, __atomic_load_n(&src->target_pa, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->table_pa, __atomic_load_n(&src->table_pa, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->entry_idx, __atomic_load_n(&src->entry_idx, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->region_role, __atomic_load_n(&src->region_role, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->page_idx, __atomic_load_n(&src->page_idx, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->level, __atomic_load_n(&src->level, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->reason, __atomic_load_n(&src->reason, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->target_type, __atomic_load_n(&src->target_type, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->flags, __atomic_load_n(&src->flags, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dst->reserved, 0ULL, __ATOMIC_RELAXED);

	__atomic_store_n(&dlog->total_count, slog->total_count, __ATOMIC_RELAXED);
	__atomic_store_n(&dlog->recorded, rec, __ATOMIC_RELAXED);
	for (uint32_t i = 0; i < GL2_PT_UAT_SCAN_ERR_COUNT; i++)
		__atomic_store_n(&dlog->reason_counts[i], slog->reason_counts[i],
				 __ATOMIC_RELAXED);
	for (uint32_t i = 0; i < rec; i++) {
		const struct gl2_pt_uat_scan_entry *se = &slog->entries[i];
		struct gl2_pt_uat_scan_entry *de = &dlog->entries[i];

		__atomic_store_n(&de->pte, se->pte, __ATOMIC_RELAXED);
		__atomic_store_n(&de->target_pa, se->target_pa, __ATOMIC_RELAXED);
		__atomic_store_n(&de->table_pa, se->table_pa, __ATOMIC_RELAXED);
		__atomic_store_n(&de->entry_idx, se->entry_idx, __ATOMIC_RELAXED);
		__atomic_store_n(&de->region_role, se->region_role, __ATOMIC_RELAXED);
		__atomic_store_n(&de->page_idx, se->page_idx, __ATOMIC_RELAXED);
		__atomic_store_n(&de->level, se->level, __ATOMIC_RELAXED);
		__atomic_store_n(&de->reason, se->reason, __ATOMIC_RELAXED);
		__atomic_store_n(&de->target_type, se->target_type, __ATOMIC_RELAXED);
		__atomic_store_n(&de->flags, se->flags, __ATOMIC_RELAXED);
	}
#endif
	__atomic_store_n(&dlog->seq, slog->seq, __ATOMIC_RELEASE);
	__atomic_store_n(&dst->seq, seq, __ATOMIC_RELEASE);
}

/* As above, under dma.lock so a scan on another CPU cannot tear the copy. */
GL2_UNITY_HELPER void gl2_pt_dma_uat_diag_sync(struct gl2_pt_state *pt, uint32_t cpu_id,
			      struct gl2_pt_diag_view *diag)
{
#ifndef GL2_PTMON_UNITY
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || cpu_id >= GL2_PT_MAX_CPUS)
		return;
#endif
	gl2_dma_lock_acquire(pt, cpu_id);
	gl2_pt_diag_sync_uat_scan(pt, diag);
	gl2_dma_lock_release(pt);
}

static __attribute__((noinline)) void
gl2_dma_uat_fail_cfr(struct gl2_pt_dma_uat_state *u, uint64_t tbl_pa,
		     uint64_t e, uint64_t pa, uint64_t loc,
		     uint8_t rsn, uint8_t base_flags, uint64_t cfr,
		     uint8_t mode, bool *failed)
{
	uint8_t ttype = (mode == 0U) ? 0xFFU :
			((mode <= 2U) ? (uint8_t)GL2_PT_FRAME_GPU_UAT_PT :
					(uint8_t)gl2_fr_type(cfr));
	uint8_t fl = base_flags;

	if (mode >= 2U)
		fl |= (uint8_t)((gl2_fr_level(cfr) & 3U) << GL2_PT_UAT_SCAN_F_TGT_LVL_SHIFT);
	if (mode == 3U && gl2_fr_is_frozen(cfr))
		fl |= (uint8_t)GL2_PT_UAT_SCAN_F_FROZEN;
	gl2_dma_uat_record_scan_fail(u, tbl_pa, e, pa, loc,
				     gl2_uat_scan_detail(rsn, ttype, fl), failed);
}

static inline bool
gl2_dma_uat_check_desc_hi(struct gl2_pt_dma_uat_state *u, uint64_t tbl_pa,
			  uint64_t e, uint64_t loc, uint8_t base_flags,
			  bool *failed)
{
	uint8_t err = 0U;

	if ((e & GL2_UAT_PTE_TYPE_MASK) != GL2_UAT_PTE_VALID_LEAF_TABLE)
		err = GL2_PT_UAT_SCAN_ERR_BAD_DESC;
	else if (gl2_dma_uat_has_bad_hi_bits(u, e))
		err = GL2_PT_UAT_SCAN_ERR_BAD_HI_BITS;
	else
		return true;
	gl2_dma_uat_fail_cfr(u, tbl_pa, e, 0ULL, loc, err, base_flags, 0ULL, 0U, failed);
	return false;
}

static __attribute__((noinline)) bool
gl2_dma_uat_validate_child_table_locked(
	struct gl2_pt_state *pt, uint64_t tbl_pa, uint32_t pri, uint32_t ppi,
	uint32_t idx, uint8_t parent_lvl, uint8_t base_flags, uint64_t e,
	bool *failed, uint64_t *child_pa_out,
	uint32_t *tri_out, uint32_t *tpi_out)
{
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint64_t *seen_child = (parent_lvl == 1U) ? u->scan_seen_l3 : u->scan_seen_l2;
	const uint64_t *seen_other = (parent_lvl == 1U) ? u->scan_seen_l2 : u->scan_seen_l3;
	uint64_t loc = gl2_uat_scan_loc(u->res_role[pri], (uint8_t)ppi,
					parent_lvl, (uint16_t)idx);
	uint32_t child_lvl = (uint32_t)(parent_lvl - 1U);
	bool in_adopt = (base_flags & GL2_PT_UAT_SCAN_F_IN_ADOPT) != 0U;

	if (!gl2_dma_uat_check_desc_hi(u, tbl_pa, e, loc, base_flags, failed))
		return false;
	uint64_t child_pa = e & gl2_dma_uat_oas_mask(u) & ~GL2_PT_PAGE_MASK;

	if (!gl2_dma_pa_in_ram(pt, child_pa)) {
		gl2_dma_uat_fail_cfr(u, tbl_pa, e, child_pa, loc,
				     GL2_PT_UAT_SCAN_ERR_CHILD_NOT_RAM,
				     base_flags, 0ULL, 0U, failed);
		return false;
	}
	if (gl2_dma_uat_is_any_fw_root_page(u, child_pa)) {
		gl2_dma_uat_fail_cfr(u, tbl_pa, e, child_pa, loc,
				     GL2_PT_UAT_SCAN_ERR_ROOT_CYCLE,
				     base_flags, 0ULL, 1U, failed);
		return false;
	}

	uint64_t cfr = __atomic_load_n(
		&gl2_dma_frames(pt)[gl2_dma_pa_to_pfn(pt, child_pa)], __ATOMIC_ACQUIRE);
	uint32_t tri = 0U, tpi = 0U;

	if (gl2_fr_type(cfr) != GL2_PT_FRAME_GPU_UAT_PT) {
		gl2_dma_uat_fail_cfr(u, tbl_pa, e, child_pa, loc,
				     GL2_PT_UAT_SCAN_ERR_CHILD_TYPE,
				     base_flags, cfr, 3U, failed);
		return false;
	}
	if (!gl2_dma_uat_reserved_page_idx(u, child_pa, &tri, &tpi)) {
		uint64_t own_pfn = 0ULL;
		bool mon_owned = gl2_dma_uat_slot_get(u, pri, ppi, idx, &own_pfn) &&
				 own_pfn == gl2_dma_pa_to_pfn(pt, child_pa);

		if (in_adopt || !mon_owned || gl2_fr_level(cfr) != child_lvl ||
		    gl2_fr_ref_cnt(cfr) == 0ULL) {
			uint8_t rsn = in_adopt ? (uint8_t)GL2_PT_UAT_SCAN_ERR_CHILD_UNRES :
				      (!mon_owned ? (uint8_t)GL2_PT_UAT_SCAN_ERR_CHILD_UNOWNED :
				      (gl2_fr_level(cfr) != child_lvl ?
				       (uint8_t)GL2_PT_UAT_SCAN_ERR_CHILD_LEVEL :
				       (uint8_t)GL2_PT_UAT_SCAN_ERR_CHILD_UNREF));
			gl2_dma_uat_fail_cfr(u, tbl_pa, e, child_pa, loc,
					     rsn, base_flags, cfr, 2U, failed);
		}
		return false;
	}
	if (u->res_role[tri] == GL2_PT_UAT_ROLE_FW_ROOT) {
		if (seen_other[tri] & (1ULL << tpi)) {
			gl2_dma_uat_fail_cfr(u, tbl_pa, e, child_pa, loc,
					     GL2_PT_UAT_SCAN_ERR_ROLE_CONFLICT,
					     base_flags, 0ULL, 1U, failed);
			return false;
		}
		if (gl2_dma_uat_reserved_level_locked_busy(cfr, child_lvl)) {
			gl2_dma_uat_fail_cfr(u, tbl_pa, e, child_pa, loc,
					     GL2_PT_UAT_SCAN_ERR_CHILD_LEVEL,
					     base_flags, cfr, 2U, failed);
			return false;
		}
		seen_child[tri] |= (1ULL << tpi);
	} else if (gl2_fr_level(cfr) != child_lvl) {
		gl2_dma_uat_fail_cfr(u, tbl_pa, e, child_pa, loc,
				     GL2_PT_UAT_SCAN_ERR_CHILD_LEVEL,
				     base_flags, cfr, 2U, failed);
		return false;
	}
	*child_pa_out = child_pa;
	*tri_out = tri;
	*tpi_out = tpi;
	return true;
}

static void gl2_dma_uat_validate_l2_page_locked(
	struct gl2_pt_state *pt, uint64_t l2_pa, uint32_t tri2,
	uint32_t tpi2, uint8_t base_flags, bool *failed)
{
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;

	if (u->scan_walked_l2[tri2] & (1ULL << tpi2))
		return;
	u->scan_walked_l2[tri2] |= (1ULL << tpi2);

	uint64_t oas_mask = gl2_dma_uat_oas_mask(u);
	const uint64_t *frames = gl2_dma_frames(pt);
	const uint64_t *l2 = (const uint64_t *)gl2_dma_pa_to_va(pt, l2_pa);

	for (uint32_t l2_idx = 0; l2_idx < GL2_PT_ENTRIES_PER_PAGE; l2_idx++) {
		uint64_t e2 = __atomic_load_n(&l2[l2_idx], __ATOMIC_ACQUIRE);

		if (e2 == 0ULL)
			continue;
		uint64_t l3_pa = 0ULL;
		uint32_t tri3 = 0U, tpi3 = 0U;

		if (!gl2_dma_uat_validate_child_table_locked(
			    pt, l2_pa, tri2, tpi2, l2_idx, 1U, base_flags, e2,
			    failed, &l3_pa, &tri3, &tpi3))
			continue;

		if (u->scan_walked_l3[tri3] & (1ULL << tpi3))
			continue;
		u->scan_walked_l3[tri3] |= (1ULL << tpi3);

		const uint64_t *l3 = (const uint64_t *)gl2_dma_pa_to_va(pt, l3_pa);
		uint8_t role3 = u->res_role[tri3];

		for (uint32_t l3_idx = 0; l3_idx < GL2_PT_ENTRIES_PER_PAGE; l3_idx++) {
			uint64_t e3 = __atomic_load_n(&l3[l3_idx], __ATOMIC_ACQUIRE);

			if (e3 == 0ULL)
				continue;
			uint64_t l3_loc = gl2_uat_scan_loc(role3, (uint8_t)tpi3, 0U, (uint16_t)l3_idx);

			if (!gl2_dma_uat_check_desc_hi(u, l3_pa, e3, l3_loc, base_flags, failed))
				continue;
			uint64_t leaf_pa = e3 & oas_mask & ~GL2_PT_PAGE_MASK;

			if (gl2_dma_pa_in_ram(pt, leaf_pa)) {
				uint64_t lfr = __atomic_load_n(
					&frames[gl2_dma_pa_to_pfn(pt, leaf_pa)],
					__ATOMIC_ACQUIRE);

				if (gl2_dma_uat_is_reserved_table_frame(u, leaf_pa, lfr) &&
				    !gl2_dma_uat_leaf_gpu_writable(e3))
					continue;
				if (gl2_fr_type(lfr) != GL2_PT_FRAME_ORDINARY ||
				    gl2_fr_is_frozen(lfr) ||
				    !gl2_pt_dma_gpu_fw_mem_contains(u, leaf_pa)) {
					uint8_t rsn = gl2_fr_is_frozen(lfr) ?
						      (uint8_t)GL2_PT_UAT_SCAN_ERR_LEAF_FROZEN :
						      ((gl2_fr_type(lfr) != GL2_PT_FRAME_ORDINARY) ?
						       (uint8_t)GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD :
						       (uint8_t)GL2_PT_UAT_SCAN_ERR_LEAF_NOT_FW_MEM);
					gl2_dma_uat_fail_cfr(u, l3_pa, e3, leaf_pa, l3_loc,
							     rsn, base_flags, lfr, 3U, failed);
				}
			} else if (!gl2_dma_uat_mmio_leaf_allowed(pt, leaf_pa)) {
				gl2_dma_uat_fail_cfr(u, l3_pa, e3, leaf_pa, l3_loc,
						     GL2_PT_UAT_SCAN_ERR_LEAF_MMIO,
						     base_flags, 0ULL, 0U, failed);
			}
		}
	}
}

/*
 * Bounded two-pass validation of firmware-reserved GPU UAT tables (FW_ROOT
 * primary/secondary roots and RES_TABLE L2 pages). Each reserved page is
 * visited at most once (<= GL2_PT_UAT_MAX_REGIONS * 64 = 256 pages,
 * <= 524,288 entries worst case). Kernel-made child tables are never descended
 * into (rejected during ADOPT; verified as referenced GPU_UAT_PT post-ADOPT).
 */
static int64_t gl2_dma_uat_scan_fw_tables_locked(struct gl2_pt_state *pt,
						 bool in_adopt)
{
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint64_t *walked_l2 = u->scan_walked_l2;
	uint64_t *seen_l2 = u->scan_seen_l2;
	uint64_t *seen_l3 = u->scan_seen_l3;

#ifdef GL2_PTMON_UNITY
	_Static_assert(offsetof(struct gl2_pt_dma_uat_state, mmio) -
		       offsetof(struct gl2_pt_dma_uat_state, scan_walked_l2) ==
		       4U * sizeof(u->scan_walked_l2),
		       "UAT scan bitmaps must be contiguous");
	memset(walked_l2, 0, 4U * sizeof(u->scan_walked_l2));
#else
	uint64_t *walked_l3 = u->scan_walked_l3;

	for (uint32_t i = 0; i < GL2_PT_UAT_MAX_REGIONS; i++) {
		walked_l2[i] = 0ULL;
		walked_l3[i] = 0ULL;
		seen_l2[i] = 0ULL;
		seen_l3[i] = 0ULL;
	}
#endif

	bool failed = false;
	uint8_t adopt_fl = in_adopt ? (uint8_t)GL2_PT_UAT_SCAN_F_IN_ADOPT : 0U;

	/* Pass 1: strict validation, zero mutations; continues on refusal for diagnostics only */
	for (uint32_t i = 0; i < u->res_count; i++) {
		if (u->res_role[i] == GL2_PT_UAT_ROLE_RES_TABLE) {
			uint32_t np = u->res_size[i] >> GL2_PT_PAGE_SHIFT;

			for (uint32_t p = 0; p < np && p < 64U; p++) {
				uint64_t l2_pa = u->res_base[i] + ((uint64_t)p << GL2_PT_PAGE_SHIFT);

				gl2_dma_uat_validate_l2_page_locked(
					pt, l2_pa, i, p, adopt_fl, &failed);
			}
			continue;
		}
		if (u->res_role[i] != GL2_PT_UAT_ROLE_FW_ROOT)
			continue;
		if (u->res_sec_root[i] != 0U &&
		    (((uint64_t)u->res_sec_root[i] << GL2_PT_PAGE_SHIFT) >= (uint64_t)u->res_size[i] ||
		     u->res_sec_root[i] >= 64U)) {
			uint8_t fl = adopt_fl | (uint8_t)GL2_PT_UAT_SCAN_F_SEC_ROOT;

			gl2_dma_uat_record_scan_fail(
				u, u->res_base[i], (uint64_t)u->res_sec_root[i],
				(uint64_t)u->res_size[i],
				gl2_uat_scan_loc(GL2_PT_UAT_ROLE_FW_ROOT, u->res_sec_root[i], 2U, 0U),
				gl2_uat_scan_detail(GL2_PT_UAT_SCAN_ERR_SEC_ROOT, 0xFFU, fl),
				&failed);
			continue;
		}
		uint64_t roots[2];
		uint32_t nroots = gl2_dma_uat_fw_roots(u, i, roots);

		for (uint32_t r = 0; r < nroots; r++) {
			bool is_sec = (r == 1U);
			uint8_t rpi = is_sec ? u->res_sec_root[i] : 0U;
			uint8_t rflags = adopt_fl |
					 (is_sec ? (uint8_t)GL2_PT_UAT_SCAN_F_SEC_ROOT : 0U);
			const uint64_t *l1 = (const uint64_t *)gl2_dma_pa_to_va(pt, roots[r]);

			for (uint32_t l1_idx = 0; l1_idx < GL2_PT_ENTRIES_PER_PAGE; l1_idx++) {
				uint64_t e1 = __atomic_load_n(&l1[l1_idx], __ATOMIC_ACQUIRE);

				if (e1 == 0ULL)
					continue;
				uint64_t l2_pa = 0ULL;
				uint32_t tri2 = 0U, tpi2 = 0U;

				if (!gl2_dma_uat_validate_child_table_locked(
					    pt, roots[r], i, rpi, l1_idx, 2U, rflags, e1,
					    &failed, &l2_pa, &tri2, &tpi2))
					continue;

				gl2_dma_uat_validate_l2_page_locked(
					pt, l2_pa, tri2, tpi2, rflags, &failed);
			}
		}
	}

	if (failed)
		return GL2_PT_ERR_ACCES;

	/* Pass 2: latch exact levels on unlinked firmware-reserved sub-tables */
	for (uint32_t i = 0; i < u->res_count; i++) {
		if (u->res_role[i] != GL2_PT_UAT_ROLE_FW_ROOT)
			continue;
		uint32_t np = u->res_size[i] >> GL2_PT_PAGE_SHIFT;

		for (uint32_t p = 0; p < np && p < 64U; p++) {
			uint64_t ppa = u->res_base[i] + ((uint64_t)p << GL2_PT_PAGE_SHIFT);

			uint64_t l2b = seen_l2[i] & (1ULL << p);

			if (l2b | (seen_l3[i] & (1ULL << p)))
				gl2_dma_uat_set_reserved_level_locked(
					pt, ppa, l2b != 0ULL ? 1U : 0U);
		}
	}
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
	if (gl2_dma_uat_ttbr_has_bad_hi_bits(u, val))
		return GL2_PT_ERR_INVAL;
	uint64_t root_pa = val & oas_mask & ~GL2_PT_PAGE_MASK;

	if (root_pa == 0ULL || !gl2_dma_pa_in_ram(pt, root_pa))
		return GL2_PT_ERR_ACCES;

	*pfn_out = gl2_dma_pa_to_pfn(pt, root_pa);
	return GL2_PT_OK;
}

GL2_CLANG_HELPER int64_t gl2_pt_dma_retype_to_uat_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t page_pa, uint64_t level,
				    uint64_t flags)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return (er == GL2_PT_ERR_INVAL) ? GL2_PT_ERR_IO : er;
	struct gl2_pt_cpu_state *cpu = &pt->cpus[cpu_id];

	if (level > 2ULL)
		return GL2_PT_ERR_INVAL;
	if ((flags & ~(GL2_PT_RETYPE_IS_ROOT | GL2_PT_UAT_RETYPE_F_CLEAN_POC)) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if ((flags & GL2_PT_RETYPE_IS_ROOT) && level != 2ULL)
		return GL2_PT_ERR_INVAL;

	uint64_t next = gl2_fr_make(GL2_PT_FRAME_GPU_UAT_PT, (uint32_t)level, 0U,
				    (level == 2ULL), 0ULL, 0U, 0U);
	bool clean_poc = ((flags & GL2_PT_UAT_RETYPE_F_CLEAN_POC) != 0ULL) ||
			 (pt->dma.uat.clean_poc != 0U);

	return gl2_dma_promote_zero_ordinary(pt, cpu, page_pa,
					     GL2_PT_FRAME_GPU_UAT_PT, next,
					     GL2_PT_ERR_ACCES, clean_poc);
}

GL2_CLANG_HELPER int64_t gl2_pt_dma_retype_from_uat_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t page_pa)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return (er == GL2_PT_ERR_INVAL) ? GL2_PT_ERR_IO : er;
	struct gl2_pt_cpu_state *cpu = &pt->cpus[cpu_id];

	if ((page_pa & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (!gl2_dma_pa_in_ram(pt, page_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_dma_pa_to_pfn(pt, page_pa);
	uint64_t *frames = gl2_dma_frames(pt);
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;

	uint64_t peek = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

	if (gl2_fr_type(peek) == GL2_PT_FRAME_GPU_UAT_PT &&
	    !gl2_fr_is_uat_reserved(peek) &&
	    (gl2_fr_ref_cnt(peek) != 0ULL || gl2_fr_aux_cnt(peek) != 0U) &&
	    __atomic_load_n(&u->tlbi_pin_count, __ATOMIC_ACQUIRE) != 0U) {
		gl2_dma_lock_acquire(pt, cpu_id);
		if (u->tlbi_pin_count != 0U)
			gl2_dma_uat_drain_tlbi_locked(pt);
		gl2_dma_lock_release(pt);
	}

	return gl2_dma_demote_to_ordinary(pt, cpu, pfn, GL2_PT_FRAME_GPU_UAT_PT,
					  GL2_PT_ERR_ACCES, false);
}

static __attribute__((noinline)) void
gl2_dma_uat_clear_ttbat_pins_locked(struct gl2_pt_state *pt, uint32_t start_ctx,
				    bool clear_hw)
{
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint64_t *ttbat = (clear_hw && u->ttbat_pa && gl2_dma_pa_in_ram(pt, u->ttbat_pa)) ?
			  (uint64_t *)gl2_dma_pa_to_va(pt, u->ttbat_pa) : NULL;

	if (clear_hw && !ttbat)
		return;
	for (uint32_t ctx = start_ctx; ctx < GL2_PT_UAT_MAX_CTX; ctx++) {
		DMA_NOUNROLL
		for (uint32_t b = 0; b < 2U; b++) {
			uint64_t upin = u->ttbat_pins[ctx][b];

			if (!(upin & GL2_UAT_TTB_PIN_VALID))
				continue;
			if (ttbat)
				__atomic_store_n(&ttbat[ctx * 2U + b], 0ULL,
						 __ATOMIC_RELEASE);
			gl2_dma_uat_unpin_root_aux(pt, upin & GL2_UAT_TTB_PIN_PFN_MASK);
			u->ttbat_pins[ctx][b] = 0ULL;
		}
	}
	if (ttbat)
		gl2_dma_clean_poc(ttbat, GL2_PT_UAT_MAX_CTX * 16U);
}

static __attribute__((noinline)) int64_t gl2_dma_uat_adopt_finalize_locked(struct gl2_pt_state *pt,
						 struct gl2_pt_dma_adopt_err *err_out)
{
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;

	if (u->unmediated || u->inv_count == 0U)
		return GL2_PT_OK;
	if (u->inv_oas_bits < 36U || u->inv_oas_bits > 48U) {
		u->unmediated = 1U;
		u->unmed_reason = GL2_DMA_INV_REASON_UNMED_MISSING_OAS;
		return GL2_PT_OK;
	}
	uint32_t eff_oas = u->inv_oas_bits;
	uint64_t oas_mask = (eff_oas >= 64U) ? UINT64_MAX : ((1ULL << eff_oas) - 1ULL);

	u->oas_mask = oas_mask;

	/*
	 * GPU firmware memory stays ordinary RAM that firmware leaves may name,
	 * so it must not contain monitor memory. The loader cannot check this:
	 * it has no usable frame-table mapping when it collects the regions.
	 */
	uint32_t fcnt = u->fw_mem_count;

	if (fcnt > GL2_PT_MAX_DMA_UAT_FW_MEM)
		fcnt = GL2_PT_MAX_DMA_UAT_FW_MEM;
	for (uint32_t i = 0; i < fcnt; i++) {
		const uint64_t *fr = gl2_dma_frames(pt);
		uint64_t pfn = gl2_dma_pa_to_pfn(pt, u->fw_mem[i].pa_base);
		uint64_t n = u->fw_mem[i].size >> GL2_PT_PAGE_SHIFT;

		for (uint64_t k = 0; k < n; k++) {
			if (gl2_fr_type(__atomic_load_n(&fr[pfn + k], __ATOMIC_RELAXED)) !=
			    GL2_PT_FRAME_MONITOR)
				continue;
			return gl2_dma_adopt_set_err(
				err_out, u->fw_mem[i].pa_base + (k << GL2_PT_PAGE_SHIFT),
				GL2_DMA_ADOPT_ERR_UAT_ADOPT, 0ULL);
		}
	}
	if (u->inv_count > GL2_PT_UAT_MAX_REGIONS) {
		(void)gl2_dma_adopt_set_err(err_out, 0ULL,
					    GL2_DMA_ADOPT_ERR_UAT_ADOPT, 0ULL);
		return GL2_PT_ERR_INVAL;
	}

	/* Populate u->res_* in deterministic role order: RES_TABLE, FW_ROOT, TTBAT. */
	static const uint8_t role_order[3] = {
		GL2_PT_UAT_ROLE_RES_TABLE,
		GL2_PT_UAT_ROLE_FW_ROOT,
		GL2_PT_UAT_ROLE_TTBAT,
	};
	uint8_t rcnt = 0U;

	u->ttbat_pa = 0ULL;
	for (uint32_t ro = 0; ro < 3U; ro++) {
		for (uint32_t i = 0; i < u->inv_count; i++) {
			if (u->inv_role[i] != role_order[ro])
				continue;
			if (u->inv_role[i] == GL2_PT_UAT_ROLE_TTBAT && u->ttbat_pa != 0ULL) {
				(void)gl2_dma_adopt_set_err(err_out, u->inv_base[i],
							    GL2_DMA_ADOPT_ERR_UAT_ADOPT, 0ULL);
				return GL2_PT_ERR_OVERFLOW;
			}
			u->res_base[rcnt] = u->inv_base[i];
			u->res_size[rcnt] = u->inv_size[i];
			u->res_role[rcnt] = u->inv_role[i];
			u->res_sec_root[rcnt] = u->inv_sec_root[i];
			if (u->inv_role[i] == GL2_PT_UAT_ROLE_TTBAT)
				u->ttbat_pa = u->inv_base[i];
			rcnt++;
		}
	}
	u->res_count = rcnt;

	uint64_t *frames = gl2_dma_frames(pt);
	uint64_t typed_total = 0ULL;
	uint64_t fail_pa = 0ULL;
	int64_t rc = GL2_PT_OK;

	for (uint32_t i = 0; i < rcnt && rc == GL2_PT_OK; i++) {
		uint64_t pages = (uint64_t)u->res_size[i] >> GL2_PT_PAGE_SHIFT;
		uint64_t base_pfn = gl2_dma_pa_to_pfn(pt, u->res_base[i]);
		uint8_t role = u->res_role[i];
		uint8_t sec_root = u->res_sec_root[i];

		for (uint64_t p = 0; p < pages; p++) {
			uint64_t pfn = base_pfn + p;
			uint64_t page_pa = u->res_base[i] + (p << GL2_PT_PAGE_SHIFT);
			uint64_t cur = gl2_dma_lock_type_frame(pt, pfn);

			if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY ||
			    gl2_fr_ref_cnt(cur) != 0ULL) {
				rc = GL2_PT_ERR_BUSY;
			} else if (gl2_fr_is_frozen(cur) ||
				   gl2_pt_dma_sart_overlaps(pt, page_pa, GL2_PT_PAGE_SIZE) ||
				   gl2_pt_dma_is_gpu_fw_mem(pt, page_pa, GL2_PT_PAGE_SIZE)) {
				rc = GL2_PT_ERR_ACCES;
			}
			if (rc != GL2_PT_OK) {
				gl2_dma_unlock_type_frame(pt, pfn);
				fail_pa = page_pa;
				break;
			}

			uint32_t lvl = 0U;
			bool is_root = false;

			if (role == GL2_PT_UAT_ROLE_TTBAT) {
				lvl = 3U;
			} else if (role == GL2_PT_UAT_ROLE_FW_ROOT) {
				bool root_pg = (p == 0ULL) ||
					       (sec_root != 0U && p == (uint64_t)sec_root);

				lvl = root_pg ? 2U : 0U;
				is_root = root_pg;
			} else {
				lvl = 1U;
			}

			uint64_t next = gl2_fr_make(GL2_PT_FRAME_GPU_UAT_PT, lvl, 1U,
						    is_root, 0ULL, 0U, 1U);

			__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
			typed_total++;
		}
	}

	if (rc == GL2_PT_OK) {
		gl2_dma_tlbi_all(pt);
		rc = gl2_dma_uat_scan_fw_tables_locked(pt, true);
		if (rc != GL2_PT_OK)
			fail_pa = u->res_base[0];
	}

	if (rc == GL2_PT_OK && u->ttbat_pa != 0ULL) {
		const uint64_t *ttbs = (const uint64_t *)gl2_dma_pa_to_va(pt, u->ttbat_pa);

		for (uint32_t slot = 0; slot < GL2_PT_UAT_MAX_CTX && rc == GL2_PT_OK; slot++) {
			DMA_NOUNROLL
			for (uint32_t k = 0; k < 2U; k++) {
				uint64_t val = __atomic_load_n(&ttbs[slot * 2U + k], __ATOMIC_ACQUIRE);
				uint64_t pfn = 0ULL;

				if (val == 0ULL)
					continue;
				rc = gl2_dma_uat_validate_ttbr_val(pt, u, slot, val, &pfn);
				if (rc == GL2_PT_OK)
					rc = gl2_dma_uat_pin_root_aux(pt, pfn);
				if (rc != GL2_PT_OK) {
					fail_pa = u->ttbat_pa;
					break;
				}
				u->ttbat_pins[slot][k] = GL2_UAT_TTB_PIN_VALID |
							 (pfn & GL2_UAT_TTB_PIN_PFN_MASK);
			}
		}
	}

	if (rc != GL2_PT_OK) {
		gl2_dma_uat_clear_ttbat_pins_locked(pt, 0U, false);
#ifdef GL2_PTMON_UNITY
		memset(u->mon_slots, 0, sizeof(u->mon_slots));
#else
		for (uint32_t i = 0; i < GL2_PT_UAT_MAX_OWNED_SLOTS; i++)
			u->mon_slots[i] = 0ULL;
#endif
		u->mon_slot_count = 0U;
		uint64_t undone = 0ULL;

		for (uint32_t i = 0; i < rcnt && undone < typed_total; i++) {
			uint64_t pages = (uint64_t)u->res_size[i] >> GL2_PT_PAGE_SHIFT;
			uint64_t base_pfn = gl2_dma_pa_to_pfn(pt, u->res_base[i]);

			for (uint64_t p = 0; p < pages && undone < typed_total; p++) {
				uint64_t pfn = base_pfn + p;

				(void)gl2_dma_lock_type_frame(pt, pfn);
				__atomic_store_n(&frames[pfn],
						 gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0U, 0U,
							     false, 0ULL, 0U, 0U),
						 __ATOMIC_RELEASE);
				undone++;
			}
		}
#ifdef GL2_PTMON_UNITY
		memset(u->res_base, 0,
		       offsetof(struct gl2_pt_dma_uat_state, inv_base) -
		       offsetof(struct gl2_pt_dma_uat_state, res_base));
#else
		for (uint32_t i = 0; i < rcnt; i++) {
			u->res_base[i] = 0ULL;
			u->res_size[i] = 0U;
			u->res_role[i] = 0U;
			u->res_sec_root[i] = 0U;
		}
#endif
		u->res_count = 0U;
		u->ttbat_pa = 0ULL;
		u->adopted = 0U;
		u->active = 0U;
		(void)gl2_dma_adopt_set_err(err_out, fail_pa,
					    GL2_DMA_ADOPT_ERR_UAT_ADOPT, 0ULL);
		return rc;
	}

	u->adopted = 1U;
	u->active = 1U;
	return GL2_PT_OK;
}

/*
 * Pure claim of a bootloader-reserved GPU UAT address range that was already
 * typed, scanned, and pinned at ADOPT. Refuses un-adopted ranges and any
 * caller-supplied OAS width or secondary-root index that disagrees with the
 * sealed boot inventory.
 */
GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_register(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t pa_base, uint64_t size,
				uint64_t role, uint64_t flags)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return (er == GL2_PT_ERR_INVAL) ? GL2_PT_ERR_IO : er;

	if ((flags & ~GL2_PT_UAT_REG_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (role != GL2_PT_UAT_ROLE_TTBAT &&
	    role != GL2_PT_UAT_ROLE_FW_ROOT &&
	    role != GL2_PT_UAT_ROLE_RES_TABLE)
		return GL2_PT_ERR_INVAL;
	if (size == 0ULL || (pa_base & GL2_PT_PAGE_MASK) != 0ULL ||
	    (size & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;

	uint32_t oas_bits = (uint32_t)((flags & GL2_PT_UAT_REG_OAS_MASK) >>
				       GL2_PT_UAT_REG_OAS_SHIFT);
	uint8_t sec_root = (uint8_t)((flags & GL2_PT_UAT_REG_SEC_ROOT_MASK) >>
				     GL2_PT_UAT_REG_SEC_ROOT_SHIFT);

	gl2_dma_lock_acquire(pt, cpu_id);

	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;

	if (u->unmediated) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_OPNOTSUPP);
	}
	if (!u->adopted) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}
	uint32_t eff_oas = gl2_dma_uat_oas_bits(u);

	if (oas_bits != 0U && oas_bits != eff_oas) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
	}

	for (uint32_t i = 0; i < u->res_count; i++) {
		if (u->res_base[i] == pa_base &&
		    (uint64_t)u->res_size[i] == size &&
		    u->res_role[i] == (uint8_t)role) {
			if (sec_root != 0U && sec_root != u->res_sec_root[i]) {
				return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
			}
			if (flags & GL2_PT_UAT_REG_F_CLEAN_POC)
				u->clean_poc = 1U;
			return gl2_dma_unlock_ret(pt, GL2_PT_OK);
		}
	}

	return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_set_ttb(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t ttbat_pa, uint64_t slot,
			       uint64_t ttb0, uint64_t ttb1, uint64_t flags)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if (slot >= GL2_PT_UAT_MAX_CTX ||
	    (flags & ~GL2_PT_UAT_TTB_FLAGS_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;

	gl2_dma_lock_acquire(pt, cpu_id);

	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;

	if (!u->active || u->ttbat_pa == 0ULL || ttbat_pa != u->ttbat_pa) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}

	uint64_t new_pfn[2] = { 0ULL, 0ULL };
	uint64_t vals[2] = { ttb0, ttb1 };
	int64_t rc;

	DMA_NOUNROLL
	for (uint32_t k = 0; k < 2U; k++) {
		rc = gl2_dma_uat_validate_ttbr_val(pt, u, (uint32_t)slot, vals[k], &new_pfn[k]);
		if (rc != GL2_PT_OK) {
			return gl2_dma_unlock_ret(pt, rc);
		}
	}

	uint64_t old_pin[2] = { u->ttbat_pins[slot][0], u->ttbat_pins[slot][1] };
	bool pinned_new[2] = { false, false };

	DMA_NOUNROLL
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
				return gl2_dma_unlock_ret(pt, rc);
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

	DMA_NOUNROLL
	for (uint32_t k = 0; k < 2U; k++) {
		uint64_t op = old_pin[k];
		bool had_old = (op & GL2_UAT_TTB_PIN_VALID) != 0ULL;
		uint64_t old_pfn = op & GL2_UAT_TTB_PIN_PFN_MASK;

		u->ttbat_pins[slot][k] = (vals[k] == 0ULL) ? 0ULL :
					 (GL2_UAT_TTB_PIN_VALID |
					  (new_pfn[k] & GL2_UAT_TTB_PIN_PFN_MASK));
		if (had_old && (vals[k] == 0ULL || old_pfn != new_pfn[k]))
			gl2_dma_uat_queue_tlbi_pin_locked(pt, old_pfn, true);
	}

	return gl2_dma_unlock_ret(pt, GL2_PT_OK);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_write_entry_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t table_pa, uint64_t index,
				      uint64_t pte_val, uint64_t level_and_flags,
				      bool *queued_out)
{
	if (queued_out)
		*queued_out = false;
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if ((table_pa & GL2_PT_PAGE_MASK) != 0ULL ||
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

	gl2_dma_lock_acquire(pt, cpu_id);

	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint64_t tbl_fr = __atomic_load_n(&gl2_dma_frames(pt)[tbl_pfn], __ATOMIC_ACQUIRE);

	if (gl2_fr_type(tbl_fr) != GL2_PT_FRAME_GPU_UAT_PT ||
	    gl2_fr_level(tbl_fr) != level) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}

	bool tbl_reserved = gl2_fr_is_uat_reserved(tbl_fr) != 0;
	uint32_t tri = 0U, tpi = 0U;

	if (tbl_reserved) {
		if (level == 0U ||
		    !gl2_dma_uat_reserved_page_idx(u, table_pa, &tri, &tpi)) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
		}
	}

	uint64_t oas_mask = gl2_dma_uat_oas_mask(u);
	if (pte_val != 0ULL && gl2_dma_uat_has_bad_hi_bits(u, pte_val)) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
	}
	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	uint64_t old_pte = __atomic_load_n(&tbl[index], __ATOMIC_ACQUIRE);
	bool old_valid = (old_pte & GL2_UAT_PTE_TYPE_MASK) == GL2_UAT_PTE_VALID_LEAF_TABLE;
	uint64_t own_pfn = 0ULL;
	bool old_mon = tbl_reserved ?
		       gl2_dma_uat_slot_get(u, tri, tpi, (uint32_t)index, &own_pfn) : old_valid;
	bool new_valid = (pte_val != 0ULL);
	uint64_t old_pa = old_valid ? (old_pte & oas_mask & ~GL2_PT_PAGE_MASK) : 0ULL;
	uint64_t new_pa = new_valid ? (pte_val & oas_mask & ~GL2_PT_PAGE_MASK) : 0ULL;

	/*
	 * On a reserved table the old child is the one the monitor recorded
	 * when it wrote the entry, not whatever the table holds now.
	 */
	if (tbl_reserved)
		old_pa = old_mon ? pt->boot.ram_base + (own_pfn << GL2_PT_PAGE_SHIFT) : 0ULL;

	if (tbl_reserved && new_valid && !old_mon &&
	    u->mon_slot_count >= GL2_PT_UAT_MAX_OWNED_SLOTS) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_OVERFLOW);
	}

	if (new_valid && (!old_mon || new_pa != old_pa)) {
		if (level > 0U) {
			if (!gl2_dma_pa_in_ram(pt, new_pa)) {
				return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
			}
			int rc = gl2_dma_uat_pin_child_ref(pt, gl2_dma_pa_to_pfn(pt, new_pa),
							   level - 1U, tbl_reserved);
			if (rc != GL2_PT_OK) {
				return gl2_dma_unlock_ret(pt, rc);
			}
		} else {
			if (gl2_dma_pa_in_ram(pt, new_pa)) {
				int rc = gl2_dma_pin_ordinary_pfn(pt,
								  gl2_dma_pa_to_pfn(pt, new_pa));
				if (rc != GL2_PT_OK) {
					return gl2_dma_unlock_ret(pt, rc);
				}
			} else if (!allow_mmio || !gl2_dma_uat_mmio_leaf_allowed(pt, new_pa)) {
				return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
			}
		}
	}

	if (tbl_reserved) {
		if (new_valid)
			gl2_dma_uat_slot_set(u, tri, tpi, (uint32_t)index,
					     gl2_dma_pa_to_pfn(pt, new_pa));
		else
			gl2_dma_uat_slot_clear(u, tri, tpi, (uint32_t)index);
	}

	__atomic_store_n(&tbl[index], pte_val, __ATOMIC_RELEASE);
	if ((level_and_flags & GL2_PT_UAT_PTE_F_CLEAN_POC) || u->clean_poc)
		gl2_dma_clean_poc(&tbl[index], sizeof(uint64_t));

	bool prev_cnt = tbl_reserved ? old_mon : old_valid;

	if (new_valid && !prev_cnt)
		gl2_dma_uat_adjust_valid(pt, tbl_pfn, 1);
	else if (!new_valid && prev_cnt)
		gl2_dma_uat_adjust_valid(pt, tbl_pfn, -1);

	if (old_mon && (!new_valid || new_pa != old_pa) &&
	    gl2_dma_pa_in_ram(pt, old_pa)) {
		uint64_t old_pfn = gl2_dma_pa_to_pfn(pt, old_pa);
		uint64_t old_fr = __atomic_load_n(&gl2_dma_frames(pt)[old_pfn], __ATOMIC_ACQUIRE);

		if (gl2_fr_ref_cnt(old_fr) != 0ULL &&
		    (!tbl_reserved ||
		     (gl2_fr_type(old_fr) == GL2_PT_FRAME_GPU_UAT_PT &&
		      gl2_fr_level(old_fr) == level - 1U))) {
			gl2_dma_uat_queue_tlbi_pin_locked(pt, old_pfn, false);
			if (queued_out)
				*queued_out = true;
		}
	}

	return gl2_dma_unlock_ret(pt, GL2_PT_OK);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t table_pa, uint64_t index,
				   uint64_t pte_val, uint64_t level_and_flags)
{
	return gl2_pt_dma_uat_write_entry_ex(pt, cpu_id, table_pa, index,
					     pte_val, level_and_flags, NULL);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t table_pa, uint64_t packed,
				   uint64_t arg2, uint64_t arg3)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if ((table_pa & GL2_PT_PAGE_MASK) != 0ULL)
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

	gl2_dma_lock_acquire(pt, cpu_id);

	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint64_t tbl_fr = __atomic_load_n(&gl2_dma_frames(pt)[tbl_pfn], __ATOMIC_ACQUIRE);

	if (gl2_fr_type(tbl_fr) != GL2_PT_FRAME_GPU_UAT_PT ||
	    gl2_fr_level(tbl_fr) != 0U ||
	    gl2_fr_is_uat_reserved(tbl_fr)) {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}

	uint64_t oas_mask = gl2_dma_uat_oas_mask(u);
	uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, table_pa);
	int32_t valid_delta = 0;

	if (mode == GL2_PT_UAT_RANGE_SET) {
		if (gl2_dma_uat_has_bad_hi_bits(u, arg2)) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
		}
		uint64_t base_pa = arg2 & oas_mask & ~GL2_PT_PAGE_MASK;
		uint64_t attr_bits = arg2 & ~(0x000FFFFFFFFFFFFFULL & ~GL2_PT_PAGE_MASK);

		for (uint32_t i = 0; i < count; i++) {
			if (__atomic_load_n(&tbl[start + i], __ATOMIC_ACQUIRE) != 0ULL) {
				return gl2_dma_unlock_ret(pt, GL2_PT_ERR_BUSY);
			}
		}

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
			return gl2_dma_unlock_ret(pt, rc);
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
						gl2_dma_uat_queue_tlbi_pin_locked(pt, old_pfn,
										  false);
				}
			}
		}
		__atomic_thread_fence(__ATOMIC_RELEASE);
	} else {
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

	return gl2_dma_unlock_ret(pt, GL2_PT_OK);
}

GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_tlbi(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t op_and_flags, uint64_t arg1,
			    uint64_t arg2)
{
	int64_t er = gl2_dma_enter_op(pt, cpu_id);

	if (er != GL2_PT_OK)
		return er;
	if (arg2 != 0ULL)
		return GL2_PT_ERR_INVAL;

	uint32_t op = (uint32_t)(op_and_flags & 0xFFULL);

	if ((op_and_flags & ~0xFFULL) != 0ULL)
		return GL2_PT_ERR_INVAL;

	gl2_dma_lock_acquire(pt, cpu_id);

	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	int64_t rc = GL2_PT_OK;

	if (op == GL2_PT_UAT_TLBI_ALL) {
		if (arg1 != 0ULL) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
		}
		gl2_dma_uat_drain_tlbi_locked(pt);
	} else if (op == GL2_PT_UAT_TLBI_ASID) {
		if (arg1 >= GL2_PT_UAT_MAX_CTX) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
		}
		if (u->tlbi_pin_count != 0U) {
			gl2_dma_uat_drain_tlbi_locked(pt);
		} else {
			gl2_dma_uat_tlbi_hw_asid(arg1);
		}
	} else if (op == GL2_PT_UAT_TLBI_INVAL_RESERVED) {
		if (arg1 != 0ULL) {
			return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
		}
		for (uint32_t i = 0; i < u->res_count; i++) {
			void *va = gl2_dma_pa_to_va(pt, u->res_base[i]);

			gl2_dma_clean_inval_poc(va, (size_t)u->res_size[i]);
		}
		rc = gl2_dma_uat_scan_fw_tables_locked(pt, false);
	} else {
		return gl2_dma_unlock_ret(pt, GL2_PT_ERR_INVAL);
	}

	return gl2_dma_unlock_ret(pt, rc);
}

#ifdef __clang__
#define DMA_HIB_NOUNROLL _Pragma("clang loop unroll(disable)")
#else
#define DMA_HIB_NOUNROLL
#endif

static int gl2_dma_hib_mmio_powered_locked(struct gl2_pt_state *pt, uint32_t mmio_idx,
					   bool *powered_out)
{
	const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];

	*powered_out = false;
	if (!(r->state & GL2_DMA_MMIO_S_MON_MAPPED) ||
	    (r->state & (GL2_DMA_MMIO_S_UNMEDIATED | GL2_DMA_MMIO_S_RO_ONLY)))
		return GL2_PT_OK;
	if (r->pd_count == 0U) {
		*powered_out = true;
		return GL2_PT_OK;
	}
	if (gl2_usb_pd_tracked(&pt->dma.usb_pd[mmio_idx])) {
		uint32_t words[GL2_PT_PROBE_MAX_PDS] = { 0 };
		uint32_t cnt = r->pd_count > GL2_PT_PROBE_MAX_PDS ?
			       GL2_PT_PROBE_MAX_PDS : r->pd_count;

		DMA_HIB_NOUNROLL
		for (uint32_t k = 0; k < cnt; k++) {
			if (pt->dma.usb_pd[mmio_idx].firmware & (1U << k))
				continue;
			uint32_t idx = r->pd_start + k;
			if (!gl2_dma_read_pd_word(pt, idx, NULL, &words[k]))
				return GL2_PT_OK;
		}
#ifdef GL2_PT_HOST
		if (!pt->host_ops || !pt->host_ops->mmio_read32)
			return GL2_PT_OK;
#endif
		enum gl2_usb_power pwr = gl2_pt_usb_power(words, cnt,
							  pt->dma.usb_pd[mmio_idx], NULL);
		if (pwr == GL2_USB_UNSAFE)
			return GL2_PT_ERR_BUSY;
		*powered_out = (pwr == GL2_USB_ACTIVE);
		return GL2_PT_OK;
	}
#ifdef GL2_PT_HOST
	if (!pt->host_ops || !pt->host_ops->mmio_read32) {
		*powered_out = true;
		return GL2_PT_OK;
	}
#endif
	DMA_HIB_NOUNROLL
	for (uint32_t k = 0; k < r->pd_count; k++) {
		uint32_t ps = 0U;
		int rc = gl2_dma_read_pmgr_ps_locked(pt, pt->dma.pd_psregs[r->pd_start + k], &ps);

		if (rc != GL2_PT_OK)
			return rc;
		if ((ps & 0xFFU) == 0U)
			return GL2_PT_OK;
		if ((ps & GL2_USB_PS_UNSTABLE) != 0U)
			return GL2_PT_ERR_BUSY;
		if ((ps & 0xFFU) != 0xFFU &&
		    !((ps & (1U << 28)) != 0U && (ps & 0xFU) == 0xFU))
			return GL2_PT_ERR_BUSY;
	}
	*powered_out = true;
	return GL2_PT_OK;
}

GL2_UNITY_HELPER GL2_CLANG_SINGLE int gl2_pt_dma_hib_quiesce(struct gl2_pt_state *pt)
{
	int rc = GL2_PT_OK;

	gl2_dma_lock_acquire(pt, 0U);
	gl2_dma_reg_lock_acquire(pt, 0U);

	if (__atomic_load_n(&pt->dma.sep_sks_inflight, __ATOMIC_ACQUIRE) != 0U) {
		rc = GL2_PT_ERR_BUSY;
		goto out_unlock;
	}

	/*
	 * 1. Collect referenced NVMMU, non-SEP DART, and non-boot SART MMIO
	 * indices, preflight their PMGR power states once before mutating any
	 * pin state, and verify powered NVMMU controllers are stopped.
	 */
	uint64_t used_mmio[2] = { 0ULL, 0ULL };
	uint64_t dart_refs[2] = { 0ULL, 0ULL };
	uint64_t mmio_pwr[2] = { 0ULL, 0ULL };
	uint64_t sep_pa = (pt->dma.sep_flags & GL2_SEP_F_SKS_OOL_LIVE) ?
			  pt->dma.sep_dart_pa : 0ULL;
	uint32_t kept_ttbr_pins = 0U;

	DMA_HIB_NOUNROLL
	for (uint32_t n = 0; n < pt->dma.nvmmu_count && n < GL2_PT_MAX_DMA_NVMMU; n++) {
		const struct gl2_pt_dma_nvmmu_ctrl *c = &pt->dma.nvmmu[n];

		if (c->active && c->mmio_idx < pt->dma.mmio_count &&
		    c->mmio_idx < GL2_PT_MAX_DMA_MMIO)
			used_mmio[c->mmio_idx >> 6] |= (1ULL << (c->mmio_idx & 63U));
	}

	DMA_HIB_NOUNROLL
	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t pin = pt->dma.ttbr_pins[s];

		if (!(pin & GL2_TTBR_PIN_USED))
			continue;
		uint32_t midx = (uint32_t)((pin & GL2_TTBR_PIN_IDX_MASK) >> GL2_TTBR_PIN_IDX_SHIFT);

		if (sep_pa != 0ULL && midx < pt->dma.mmio_count &&
		    pt->dma.mmio[midx].pa_base == sep_pa) {
			if (!(pin & GL2_TTBR_PIN_ZOMBIE))
				kept_ttbr_pins++;
			continue;
		}
		if (midx < pt->dma.mmio_count && midx < GL2_PT_MAX_DMA_MMIO) {
			uint64_t bit = 1ULL << (midx & 63U);

			used_mmio[midx >> 6] |= bit;
			dart_refs[midx >> 6] |= bit;
		}
	}

	DMA_HIB_NOUNROLL
	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		const struct gl2_pt_dma_sart_pin *sp = &pt->dma.sart_pins[i];

		if ((sp->flags & GL2_SART_PIN_ACTIVE) && !(sp->flags & GL2_SART_PIN_BOOT) &&
		    sp->mmio_idx < pt->dma.mmio_count && sp->mmio_idx < GL2_PT_MAX_DMA_MMIO)
			used_mmio[sp->mmio_idx >> 6] |= (1ULL << (sp->mmio_idx & 63U));
	}

	DMA_HIB_NOUNROLL
	for (uint32_t midx = 0; midx < pt->dma.mmio_count && midx < GL2_PT_MAX_DMA_MMIO; midx++) {
		uint64_t bit = 1ULL << (midx & 63U);

		if (used_mmio[midx >> 6] & bit) {
			bool pwr = false;

			rc = gl2_dma_hib_mmio_powered_locked(pt, midx, &pwr);
			if (rc != GL2_PT_OK)
				goto out_unlock;
			if (pwr)
				mmio_pwr[midx >> 6] |= bit;
		}
	}

	DMA_HIB_NOUNROLL
	for (uint32_t n = 0; n < pt->dma.nvmmu_count && n < GL2_PT_MAX_DMA_NVMMU; n++) {
		struct gl2_pt_dma_nvmmu_ctrl *c = &pt->dma.nvmmu[n];

		if (!c->active || c->mmio_idx >= pt->dma.mmio_count ||
		    c->mmio_idx >= GL2_PT_MAX_DMA_MMIO)
			continue;
		if ((mmio_pwr[c->mmio_idx >> 6] & (1ULL << (c->mmio_idx & 63U))) &&
		    c->has_status && !gl2_dma_nvmmu_hw_stopped(pt, c)) {
			rc = GL2_PT_ERR_BUSY;
			goto out_unlock;
		}
	}

	/*
	 * 2. Disable hardware DART TTBRs (+ flush IOTLB/CTC) and clear
	 * hardware SART entries BEFORE unpinning software roots.
	 */
	DMA_HIB_NOUNROLL
	for (uint32_t midx = 0; midx < pt->dma.mmio_count && midx < GL2_PT_MAX_DMA_MMIO; midx++) {
		if ((dart_refs[midx >> 6] & mmio_pwr[midx >> 6]) & (1ULL << (midx & 63U))) {
			bool hw_locked = false;

			rc = gl2_dma_dart_adopt_live_ex(pt, midx, true, &hw_locked,
							NULL, NULL, NULL);
			if (rc != GL2_PT_OK)
				goto out_unlock;
		}
	}

	/* 3. Clear powered non-boot SART entries (HW first, then software pin) */
	DMA_HIB_NOUNROLL
	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		struct gl2_pt_dma_sart_pin *sp = &pt->dma.sart_pins[i];

		if (!(sp->flags & GL2_SART_PIN_ACTIVE) || (sp->flags & GL2_SART_PIN_BOOT))
			continue;
		if (sp->mmio_idx < pt->dma.mmio_count && sp->mmio_idx < GL2_PT_MAX_DMA_MMIO &&
		    (mmio_pwr[sp->mmio_idx >> 6] & (1ULL << (sp->mmio_idx & 63U)))) {
			const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[sp->mmio_idx];
			bool is_v34;
			uint64_t pbase, sbase;
			uint64_t coff = (uint64_t)sp->entry_idx << 2;

			gl2_dma_sart_bases(r->flags, &is_v34, &pbase, &sbase);
			gl2_dma_r_write32(pt, r, coff, 0U);
			if (is_v34)
				gl2_dma_r_write32(pt, r, sbase + coff, 0U);
			gl2_dma_r_write32(pt, r, pbase + coff, 0U);
			if (gl2_dma_r_read32(pt, r, coff) != 0U) {
				rc = GL2_PT_ERR_ACCES;
				goto out_unlock;
			}
		}
		sp->flags = 0U;
		sp->pa_start = 0ULL;
		sp->size = 0ULL;
		if (pt->dma.sart_pin_count > 0U)
			pt->dma.sart_pin_count--;
	}

	/* Hardware DART TTBRs and SART entries are now off & flushed; commit DART unpins */
	DMA_HIB_NOUNROLL
	for (uint32_t s = 0; s < GL2_PT_MAX_DMA_TTBR_PINS; s++) {
		uint64_t pin = pt->dma.ttbr_pins[s];

		if (!(pin & GL2_TTBR_PIN_USED))
			continue;
		uint32_t midx = (uint32_t)((pin & GL2_TTBR_PIN_IDX_MASK) >> GL2_TTBR_PIN_IDX_SHIFT);

		if (sep_pa != 0ULL && midx < pt->dma.mmio_count &&
		    pt->dma.mmio[midx].pa_base == sep_pa) {
			if (pin & GL2_TTBR_PIN_ZOMBIE)
				pt->dma.ttbr_pins[s] = 0ULL;
			continue;
		}
		if (!(pin & GL2_TTBR_PIN_ZOMBIE))
			gl2_dma_unpin_dart_root(pt, pin >> GL2_TTBR_PIN_PFN_SHIFT);
		pt->dma.ttbr_pins[s] = 0ULL;
	}
	pt->dma.ttbr_pin_count = kept_ttbr_pins;

	DMA_HIB_NOUNROLL
	for (uint32_t midx = 0; midx < pt->dma.mmio_count && midx < GL2_PT_MAX_DMA_MMIO; midx++) {
		struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[midx];

		if (sep_pa != 0ULL && r->pa_base == sep_pa)
			continue;
		r->stream_select = 0ULL;
		r->remap_targets = 0ULL;
		r->tlbi_pending = 0U;
	}

	DMA_HIB_NOUNROLL
	for (uint32_t i = 0; i < pt->dma.tlbi_pin_count && i < GL2_PT_MAX_DMA_TLBI_PINS; i++)
		gl2_dma_release_tlbi_pin_range(pt, pt->dma.tlbi_pins[i].pfn_and_kind,
					       pt->dma.tlbi_pins[i].count);
	pt->dma.tlbi_pin_count = 0U;

	/*
	 * 4. Quiesce and unpin all active NVMMU queue TCB bases while keeping
	 * controller registration (c->active) and status MMIO metadata intact
	 * so an aborted Phase 1 restore can still recover via NVMMU_RESET_CTRL
	 * + NVMMU_CONFIG_QUEUE in the resuming kernel's thaw path.
	 */
	DMA_HIB_NOUNROLL
	for (uint32_t n = 0; n < pt->dma.nvmmu_count && n < GL2_PT_MAX_DMA_NVMMU; n++) {
		struct gl2_pt_dma_nvmmu_ctrl *c = &pt->dma.nvmmu[n];
		bool pwr;
		const struct gl2_pt_dma_mmio_range *r;

		if (!c->active)
			continue;
		pwr = c->mmio_idx < pt->dma.mmio_count &&
		      c->mmio_idx < GL2_PT_MAX_DMA_MMIO &&
		      (mmio_pwr[c->mmio_idx >> 6] & (1ULL << (c->mmio_idx & 63U))) != 0ULL;
		r = (c->mmio_idx < pt->dma.mmio_count) ? &pt->dma.mmio[c->mmio_idx] : NULL;
		(void)gl2_dma_nvmmu_quiesce_ctrl_locked(pt, r, c, true, pwr, true);
	}

	/* 5. Unpin any monitor-owned GPU UAT reserved-table slots & non-firmware TTBAT slots */
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;

	if (u->adopted) {
		uint32_t mcnt = u->mon_slot_count;

		if (mcnt > GL2_PT_UAT_MAX_OWNED_SLOTS)
			mcnt = GL2_PT_UAT_MAX_OWNED_SLOTS;
		DMA_HIB_NOUNROLL
		for (uint32_t s = 0U; s < mcnt; s++) {
			uint32_t key = (uint32_t)(u->mon_slots[s] >> 32);
			uint32_t ri = (key >> 17) & 7U;
			uint32_t pi = (key >> 11) & 63U;
			uint32_t idx = key & 0x7FFU;
			uint64_t cpfn = u->mon_slots[s] & 0xFFFFFFFFULL;

			if (ri < u->res_count &&
			    ((uint64_t)pi << GL2_PT_PAGE_SHIFT) < (uint64_t)u->res_size[ri]) {
				uint64_t tpa = u->res_base[ri] + ((uint64_t)pi << GL2_PT_PAGE_SHIFT);

				if (gl2_dma_pa_in_ram(pt, tpa)) {
					uint64_t *tbl = (uint64_t *)gl2_dma_pa_to_va(pt, tpa);

					__atomic_store_n(&tbl[idx], 0ULL, __ATOMIC_RELEASE);
					gl2_dma_clean_poc(&tbl[idx], sizeof(uint64_t));
					gl2_dma_uat_adjust_valid(pt, gl2_dma_pa_to_pfn(pt, tpa), -1);
				}
			}
			if (cpfn < pt->boot.frame_count)
				gl2_dma_release_frame_ref(pt, cpfn);
			u->mon_slots[s] = 0ULL;
		}
		u->mon_slot_count = 0U;

		gl2_dma_uat_clear_ttbat_pins_locked(pt, 1U, true);
		gl2_dma_uat_drain_tlbi_locked(pt);
	}

out_unlock:
	gl2_dma_reg_lock_release(pt);
	return gl2_dma_unlock_ret(pt, rc);
#undef DMA_HIB_NOUNROLL
}

/* --- Mediated SEP ASC mailbox TX & canonical SKS DER filter (0x0157, ABI v1.19) --- */

#define GL2_SEP_EP_CONTROL		0x00U
#define GL2_SEP_EP_SKS			0x12U
#define GL2_SEP_EP_XARM			0x13U
#define GL2_SEP_EP_SHMEM		0xFEU
#define GL2_SEP_XARM_OP_ROOT_WRITE	0x01U
#define GL2_SEP_XARM_OP_SESSION_WRITE	0x06U
#define GL2_SEP_XARM_STATUS_OK		0x00U
#define GL2_SEP_CTL_IN_ADDR		0x02U
#define GL2_SEP_CTL_OUT_ADDR		0x03U
#define GL2_SEP_CTL_IN_SIZE		0x04U
#define GL2_SEP_CTL_OUT_SIZE		0x05U
#define GL2_SEP_CTL_SLEEP		0x0CU
#define GL2_SEP_SKS_PERFORM_OP		0x22U
#define GL2_SEP_SKS_REPLY_BIT		0x80U
#define GL2_SEP_SKS_OOL_BYTES		0x8000U
#define GL2_SEP_SKS_HDR_SIZE		0x50U
#define GL2_SEP_SKS_HDR_WIRE		0x54U
#define GL2_SEP_SKS_OFF_VER		0x14U
#define GL2_SEP_SKS_PERFORM_FIXED	24U
#define GL2_SEP_MBOX_CTRL_FULL		(1U << 16)
#define GL2_SEP_MBOX_CTRL_EMPTY		(1U << 17)
#define GL2_SEP_MBOX_A2I_CONTROL	0x110ULL
#define GL2_SEP_MBOX_I2A_CONTROL	0x114ULL
#define GL2_SEP_MBOX_A2I_SEND0		0x800ULL
#define GL2_SEP_MBOX_A2I_SEND1		0x808ULL
#define GL2_SEP_MBOX_I2A_RECV0		0x830ULL
#define GL2_SEP_MBOX_I2A_RECV1		0x838ULL

#define GL2_DER_TAG_INTEGER		0x02U
#define GL2_DER_TAG_OCTET_STRING	0x04U
#define GL2_DER_TAG_UTF8		0x0cU
#define GL2_DER_TAG_SEQ			0x30U
#define GL2_DER_TAG_SET			0x31U

static inline __attribute__((always_inline)) uint32_t gl2_sep_le32(const uint8_t *p)
{
	uint32_t v;

	__builtin_memcpy(&v, p, sizeof(v));
	return v;
}

#ifdef GL2_PTMON_UNITY
static int ftpm_ct_eq(const uint8_t *a, const uint8_t *b, size_t len);
#define gl2_sep_ct_eq32(a, b) ftpm_ct_eq((a), (b), 32U)
#else
static bool gl2_sep_ct_eq32(const uint8_t *a, const uint8_t *b)
{
	uint8_t diff = 0U;

	for (uint32_t i = 0U; i < 32U; i++)
		diff |= (uint8_t)(a[i] ^ b[i]);
	return diff == 0U;
}
#endif

static __attribute__((noinline)) bool gl2_sep_str_in(const uint8_t *s, size_t len, const char *list)
{
	while (*list != '\0') {
		size_t i = 0U;

		while (list[i] != '\0' && i < len && s[i] == (uint8_t)list[i])
			i++;
		if (list[i] == '\0' && i == len)
			return true;
		while (*list != '\0')
			list++;
		list++;
	}
	return false;
}

static __attribute__((noinline)) bool
gl2_der_next_tlv(const uint8_t *buf, size_t end, size_t *pos,
		 uint8_t *tag_out, const uint8_t **val_out,
		 size_t *val_len_out)
{
	size_t i = *pos;

	if (i + 2U > end)
		return false;
	uint8_t tag = buf[i++];

	if ((tag & 0x1FU) == 0x1FU)
		return false;
	uint8_t lb = buf[i++];
	size_t len = 0U;

	if ((lb & 0x80U) == 0U) {
		len = lb;
	} else {
		uint8_t nb = lb & 0x7FU;

		if (nb == 0U || nb > 3U || i + nb > end || buf[i] == 0x00U)
			return false;
		for (uint8_t k = 0U; k < nb; k++)
			len = (len << 8) | buf[i++];
		if (len < 128U)
			return false;
	}
	if (len > end - i)
		return false;
	*tag_out = tag;
	*val_out = buf + i;
	*val_len_out = len;
	*pos = i + len;
	return true;
}

static bool gl2_der_parse_u32(const uint8_t *val, size_t len, uint32_t *out)
{
	if (len == 0U || len > 5U || (val[0] & 0x80U) != 0U)
		return false;
	if (len > 1U && val[0] == 0x00U && (val[1] & 0x80U) == 0U)
		return false;
	if (len == 5U && val[0] != 0x00U)
		return false;
	uint32_t acc = 0U;

	for (size_t i = 0U; i < len; i++)
		acc = (acc << 8) | val[i];
	*out = acc;
	return true;
}

static bool
gl2_sep_inspect_sks_perform(const uint8_t *img, uint32_t len,
			    uint8_t attest_digest[32], uint8_t *attest_valid)
{
	static const char benign_ops[] =
		"oc\0od\0odel\0ock\0ocmk\0osgn\0oskgp\0omd\0oecd\0ogd\0okd\0";
	const uint32_t min_len = GL2_SEP_SKS_HDR_WIRE + GL2_SEP_SKS_PERFORM_FIXED;

	if (!img || len < min_len || len > GL2_SEP_SKS_OOL_BYTES)
		return false;
	if (gl2_sep_le32(img) != GL2_SEP_SKS_HDR_SIZE)
		return false;
	uint32_t ver = gl2_sep_le32(img + GL2_SEP_SKS_OFF_VER);

	if (ver != 1U && ver != 2U)
		return false;
	const uint8_t *body = img + GL2_SEP_SKS_HDR_WIRE;
	uint32_t der_len = gl2_sep_le32(body + 20U);

	if (der_len < 2U || der_len > len - min_len)
		return false;
	uint32_t pad = (0U - der_len) & 3U;

	if (min_len + der_len + pad != len)
		return false;
	for (uint32_t k = 0U; k < pad; k++) {
		if (body[GL2_SEP_SKS_PERFORM_FIXED + der_len + k] != 0U)
			return false;
	}

	const uint8_t *der = body + GL2_SEP_SKS_PERFORM_FIXED;
	size_t pos = 0U;
	uint8_t root_tag = 0U;
	const uint8_t *set_val = NULL;
	size_t set_len = 0U;

	if (!gl2_der_next_tlv(der, der_len, &pos, &root_tag, &set_val, &set_len) ||
	    root_tag != GL2_DER_TAG_SET || pos != der_len || set_len == 0U)
		return false;

	uint16_t seen_koff[64];
	uint16_t seen_klen[64];
	const uint8_t *op_bytes = NULL;
	size_t op_len = 0U;
	bool seen_skt = false, seen_skg = false, seen_salt = false;
	uint32_t skt_val = 0U, skg_val = 0U;
	const uint8_t *salt_ptr = NULL;
	size_t salt_len = 0U;
	size_t sp = 0U;
	uint32_t entries = 0U;

	while (sp < set_len) {
		if (entries >= 64U)
			return false;
		uint8_t seq_tag = 0U, key_tag = 0U, val_tag = 0U;
		const uint8_t *seq_val = NULL, *key_bytes = NULL, *val_bytes = NULL;
		size_t seq_len = 0U, key_len = 0U, val_len = 0U, ep = 0U;

		if (!gl2_der_next_tlv(set_val, set_len, &sp, &seq_tag,
				      &seq_val, &seq_len) ||
		    seq_tag != GL2_DER_TAG_SEQ ||
		    !gl2_der_next_tlv(seq_val, seq_len, &ep, &key_tag,
				      &key_bytes, &key_len) ||
		    key_tag != GL2_DER_TAG_UTF8 || key_len == 0U || key_len > 0xFFFFU ||
		    !gl2_der_next_tlv(seq_val, seq_len, &ep, &val_tag,
				      &val_bytes, &val_len) ||
		    ep != seq_len)
			return false;

		for (uint32_t p = 0U; p < entries; p++) {
			if (seen_klen[p] == key_len) {
#ifdef GL2_PTMON_UNITY
				if (ftpm_ct_eq(set_val + seen_koff[p], key_bytes, key_len))
					return false;
#else
				const uint8_t *pk = set_val + seen_koff[p];
				size_t c = 0U;

				while (c < key_len && pk[c] == key_bytes[c])
					c++;
				if (c == key_len)
					return false;
#endif
			}
		}
		seen_koff[entries] = (uint16_t)(key_bytes - set_val);
		seen_klen[entries] = (uint16_t)key_len;
		entries++;

		if (key_len == 1U && key_bytes[0] == 'o') {
			if (val_tag != GL2_DER_TAG_UTF8 || val_len == 0U)
				return false;
			op_bytes = val_bytes;
			op_len = val_len;
		} else if (gl2_sep_str_in(key_bytes, key_len, "skt\0skg\0")) {
			bool is_t = (key_bytes[2] == 't');

			if (val_tag != GL2_DER_TAG_INTEGER ||
			    !gl2_der_parse_u32(val_bytes, val_len, is_t ? &skt_val : &skg_val))
				return false;
			*(is_t ? &seen_skt : &seen_skg) = true;
		} else if (gl2_sep_str_in(key_bytes, key_len, "salt\0")) {
			if (val_tag != GL2_DER_TAG_OCTET_STRING)
				return false;
			salt_ptr = val_bytes;
			salt_len = val_len;
			seen_salt = true;
		}
	}

	if (!op_bytes)
		return false;
	if (gl2_sep_str_in(op_bytes, op_len, "oskc\0oskc2\0"))
		return seen_skt && skt_val == 2U;
	if (gl2_sep_str_in(op_bytes, op_len, "oska\0")) {
		if (seen_skt && skt_val == 2U)
			return true;
		if (!seen_skt || skt_val != 9U ||
		    !seen_skg || skg_val != 2U ||
		    !seen_salt || salt_len != 32U ||
		    !attest_valid || *attest_valid == 0U || !attest_digest ||
		    !gl2_sep_ct_eq32(salt_ptr, attest_digest))
			return false;
		*attest_valid = 0U;
#ifdef GL2_PTMON_UNITY
		ftpm_zero(attest_digest, 32U);
#else
		for (uint32_t i = 0U; i < 32U; i++)
			((volatile uint8_t *)attest_digest)[i] = 0U;
#endif
		return true;
	}
	return gl2_sep_str_in(op_bytes, op_len, benign_ops);
}

static __attribute__((noinline)) bool
gl2_sep_iova_overlaps_sks(const struct gl2_pt_state *pt, uint64_t addr, uint64_t len)
{
	uint64_t sks = pt->dma.sep_sks_in_iova;
	const uint64_t m36 = (1ULL << 36) - 1ULL;

	if (len == 0ULL)
		len = 1ULL;
	return gl2_dma_ranges_overlap(addr, len, sks, GL2_SEP_SKS_OOL_BYTES) ||
	       gl2_dma_ranges_overlap(addr & m36, len, sks & m36, GL2_SEP_SKS_OOL_BYTES);
}

static inline bool gl2_sep_ool_pa_ok(const struct gl2_pt_state *pt, uint64_t pa)
{
	return (pa & GL2_PT_PAGE_MASK) == 0ULL &&
	       gl2_dma_range_in_ram(pt, pa, GL2_SEP_SKS_OOL_BYTES);
}

static __attribute__((noinline)) void
gl2_sep_zero_clean_hw(struct gl2_pt_state *pt, uint64_t hw_pa, uint32_t off)
{
	uint8_t *dst = (uint8_t *)gl2_dma_pa_to_va(pt, hw_pa);

	gl2_sep_zero(dst + off, GL2_SEP_SKS_OOL_BYTES - off);
	gl2_dma_clean_poc(dst, GL2_SEP_SKS_OOL_BYTES);
}

/*
 * Explicit allowlist of SEP Key Store (EP_SKS = 0x12) request selectors used
 * by Linux apple_sep (keybags, lock/device state, secret verification, DER
 * PERFORM_OPERATION 0x22, configuration/env/timer, media/file/volume keys,
 * and capabilities). Stage 2's boot-only generic/sealed_hashes_set selector
 * (0x1a), reply bit (0x80..0xff), and all unknown selectors are refused.
 */
#define GL2_SEP_SKS_ALLOW_LO ( \
	(1ULL << 0x01) | /* CREATE_KEYBAG */ \
	(1ULL << 0x02) | /* COPY_KEYBAG */ \
	(1ULL << 0x03) | /* LOAD_KEYBAG */ \
	(1ULL << 0x04) | /* CHANGE_LOCK_STATE */ \
	(1ULL << 0x05) | /* UNLOAD_KEYBAG */ \
	(1ULL << 0x06) | /* COPY_KEYBAG_UUID */ \
	(1ULL << 0x07) | /* CHANGE_SECRET */ \
	(1ULL << 0x09) | /* UNWRAP_PFK */ \
	(1ULL << 0x0d) | /* DESIGNATE_KEYBAG */ \
	(1ULL << 0x10) | /* NEW_PFK */ \
	(1ULL << 0x18) | /* DEVICE_STATE_TRANSITION */ \
	(1ULL << 0x19) | /* GET_DEVICE_STATE */ \
	(1ULL << 0x21) | /* VERIFY_SECRET */ \
	(1ULL << 0x22) | /* PERFORM_OPERATION */ \
	(1ULL << 0x23) | /* GET_CONFIGURATION */ \
	(1ULL << 0x2a) | /* SET_ENV */ \
	(1ULL << 0x2f) | /* HANDLE_TIMER_FIRE */ \
	(1ULL << 0x32))  /* UNWRAP_MEDIA_KEY */

#define GL2_SEP_SKS_ALLOW_HI ( \
	(1ULL << (0x40 - 64)) | /* FV_NEW_VEK */ \
	(1ULL << (0x41 - 64)) | /* FV_UNWRAP_VEK */ \
	(1ULL << (0x42 - 64)) | /* FV_NEW_KEK */ \
	(1ULL << (0x47 - 64)) | /* FV_SET_PROTECTION */ \
	(1ULL << (0x48 - 64)) | /* FV_GET_BLOB_STATE */ \
	(1ULL << (0x4d - 64)))  /* GET_CAPABILITIES */

static inline bool gl2_sep_sks_sel_allowed(uint8_t sel)
{
	if (sel >= 0x80U)
		return false;
	uint64_t mask = (sel < 64U) ? GL2_SEP_SKS_ALLOW_LO : GL2_SEP_SKS_ALLOW_HI;

	return ((mask >> (sel & 63U)) & 1ULL) != 0ULL;
}

static __attribute__((noinline)) int64_t
gl2_sep_mbox_xfer(struct gl2_pt_state *pt, uint32_t cpu_id, uint64_t mmio_pa,
		  bool is_send, uint64_t msg0, uint64_t msg1,
		  uint8_t attest_digest[32], uint8_t *attest_valid,
		  uint64_t *val_out)
{
	if (val_out)
		*val_out = 0ULL;
	int64_t ret = gl2_dma_enter_op(pt, cpu_id);

	if (ret != GL2_PT_OK)
		return ret;
	if ((mmio_pa & 3ULL) != 0ULL || (!is_send && (msg0 != 0ULL || !val_out)))
		return GL2_PT_ERR_INVAL;
	if (!(pt->dma.sep_flags & GL2_SEP_F_MBOX_PRESENT) || !pt->dma.sep_mbox_pa)
		return GL2_PT_ERR_OPNOTSUPP;
	if (mmio_pa < pt->dma.sep_mbox_pa ||
	    mmio_pa - pt->dma.sep_mbox_pa >= GL2_PT_PAGE_SIZE)
		return GL2_PT_ERR_ACCES;
	uint64_t moff = mmio_pa - pt->dma.sep_mbox_pa;
	bool is_ctrl = (moff == GL2_SEP_MBOX_A2I_CONTROL ||
			moff == GL2_SEP_MBOX_I2A_CONTROL);
	if (!is_ctrl && ((mmio_pa & 7ULL) != 0ULL ||
	    moff != (is_send ? GL2_SEP_MBOX_A2I_SEND0 : GL2_SEP_MBOX_I2A_RECV0)))
		return GL2_PT_ERR_ACCES;
	if (is_send && is_ctrl && (msg1 != 0ULL || (msg0 & ~1ULL) != 0ULL))
		return GL2_PT_ERR_ACCES;
	const struct gl2_pt_dma_mmio_range *r =
		gl2_dma_find_mmio(pt, pt->dma.sep_mbox_pa, GL2_PT_PAGE_SIZE,
				  GL2_PT_DMA_MMIO_KIND_SEP_MBOX, NULL);
	if (!r || !(r->state & GL2_DMA_MMIO_S_MON_MAPPED) ||
	    (r->state & (GL2_DMA_MMIO_S_UNMEDIATED | GL2_DMA_MMIO_S_RO_ONLY)))
		return GL2_PT_ERR_ACCES;

	gl2_dma_spin_take(&pt->dma.sep_lock, cpu_id);

	if (is_ctrl) {
		uint32_t v = gl2_dma_r_read32(pt, r, moff);

		if (is_send)
			gl2_dma_r_write32(pt, r, moff, (v & ~1U) | (uint32_t)msg0);
		else
			*val_out = (uint64_t)v;
		goto out_unlock;
	}

	if (!is_send) {
		if (gl2_dma_r_read32(pt, r, GL2_SEP_MBOX_I2A_CONTROL) &
		    GL2_SEP_MBOX_CTRL_EMPTY)
			goto out_unlock;
		uint64_t low = gl2_dma_r_read64(pt, r, GL2_SEP_MBOX_I2A_RECV0);
		uint64_t high = gl2_dma_r_read64(pt, r, GL2_SEP_MBOX_I2A_RECV1);

		if (__atomic_load_n(&pt->dma.sep_sks_inflight, __ATOMIC_RELAXED) &&
		    (uint8_t)low == GL2_SEP_EP_SKS &&
		    (uint8_t)(low >> 8) == (uint8_t)(pt->dma.sep_sks_inflight_sel | GL2_SEP_SKS_REPLY_BIT) &&
		    (uint8_t)(low >> 16) == pt->dma.sep_sks_inflight_seq) {
			if (gl2_sep_ool_pa_ok(pt, pt->dma.sep_sks_hw_in_pa))
				gl2_sep_zero_clean_hw(pt, pt->dma.sep_sks_hw_in_pa, 0U);
			pt->dma.sep_sks_inflight_sel = 0U;
			pt->dma.sep_sks_inflight_seq = 0U;
			__atomic_store_n(&pt->dma.sep_sks_inflight, 0U, __ATOMIC_RELEASE);
		} else if ((uint8_t)low == GL2_SEP_EP_XARM) {
			uint8_t xop = (uint8_t)(low >> 16);

			if (xop == GL2_SEP_XARM_OP_ROOT_WRITE ||
			    xop == GL2_SEP_XARM_OP_SESSION_WRITE) {
				pt->dma.sep_xarm_wr_tag = (uint8_t)(low >> 8);
				pt->dma.sep_xarm_wr_inflight =
					(xop == GL2_SEP_XARM_OP_ROOT_WRITE &&
					 (((low >> 40) & 1ULL) == 0ULL)) ? 2U : 1U;
			}
		}
		*val_out = low;
		ret = (int64_t)(GL2_PT_SEP_RECV_POPPED | (high & 0xFFFFFFFFULL));
		goto out_unlock;
	}

	if (gl2_dma_r_read32(pt, r, GL2_SEP_MBOX_A2I_CONTROL) &
	    GL2_SEP_MBOX_CTRL_FULL) {
		ret = GL2_PT_ERR_AGAIN;
		goto out_unlock;
	}

	uint8_t ep = (uint8_t)msg0, sel = (uint8_t)(msg0 >> 8);
	uint8_t ty = (uint8_t)(msg0 >> 16), param = (uint8_t)(msg0 >> 24);
	uint32_t data32 = (uint32_t)(msg0 >> 32);
	uint64_t iova_arg = ((uint64_t)data32) << 12;
	bool sks_live = (pt->dma.sep_flags & GL2_SEP_F_SKS_OOL_LIVE) != 0U;
	bool arm_sks = false;

	if (ep == GL2_SEP_EP_CONTROL) {
		if (param == GL2_SEP_EP_SKS &&
		    (ty == GL2_SEP_CTL_IN_ADDR || ty == GL2_SEP_CTL_IN_SIZE)) {
			ret = GL2_PT_ERR_ACCES;
		} else if (sks_live && ty == GL2_SEP_CTL_IN_ADDR &&
			   gl2_sep_iova_overlaps_sks(pt, iova_arg,
						     GL2_SEP_SKS_OOL_BYTES)) {
			ret = GL2_PT_ERR_ACCES;
		} else if (sks_live && (ty == GL2_SEP_CTL_OUT_SIZE || ty == GL2_SEP_CTL_OUT_ADDR)) {
			struct gl2_pt_sep_ep_out *eo = NULL;
			bool is_sz = (ty == GL2_SEP_CTL_OUT_SIZE);

			for (uint32_t i = 0U; i < GL2_SEP_MAX_EP_OUT; i++) {
				if (pt->dma.sep_ep_out[i].flags &&
				    pt->dma.sep_ep_out[i].ep == param) {
					eo = &pt->dma.sep_ep_out[i];
					break;
				}
				if (!pt->dma.sep_ep_out[i].flags && !eo)
					eo = &pt->dma.sep_ep_out[i];
			}
			if (!eo ||
			    ((!is_sz || (eo->flags & 1U)) &&
			     gl2_sep_iova_overlaps_sks(
				     pt,
				     is_sz ? (((uint64_t)eo->iova4k) << 12) : iova_arg,
				     is_sz ? (uint64_t)data32 :
					     ((eo->flags & 2U) ? (uint64_t)eo->size :
								 (uint64_t)GL2_SEP_SKS_OOL_BYTES)))) {
				ret = GL2_PT_ERR_ACCES;
			} else {
				eo->ep = param;
				if (is_sz)
					eo->size = data32;
				else
					eo->iova4k = data32;
				eo->flags |= is_sz ? 2U : 1U;
			}
		} else if (ty == GL2_SEP_CTL_SLEEP &&
			   __atomic_load_n(&pt->dma.sep_sks_inflight, __ATOMIC_RELAXED)) {
			ret = GL2_PT_ERR_BUSY;
		}
	} else if (ep == GL2_SEP_EP_SHMEM) {
		if (sks_live &&
		    gl2_sep_iova_overlaps_sks(pt, iova_arg,
					      ty ? (((uint64_t)ty) << 12) : 0x1000ULL))
			ret = GL2_PT_ERR_ACCES;
	} else if (ep == GL2_SEP_EP_SKS) {
		if (!sks_live || !gl2_sep_sks_sel_allowed(sel)) {
			ret = GL2_PT_ERR_ACCES;
		} else {
			uint64_t stg_pa = pt->dma.sep_sks_stage_pa;
			uint64_t hw_pa = pt->dma.sep_sks_hw_in_pa;
			uint64_t mon_pa = pt->dma.sep_sks_mon_pa;
			uint32_t req_len = (uint32_t)((msg0 >> 48) & 0xFFFFU);

			if (__atomic_load_n(&pt->dma.sep_sks_inflight, __ATOMIC_RELAXED)) {
				ret = GL2_PT_ERR_BUSY;
			} else if (req_len > GL2_SEP_SKS_OOL_BYTES ||
				   !gl2_sep_ool_pa_ok(pt, stg_pa) || !gl2_sep_ool_pa_ok(pt, hw_pa)) {
				ret = GL2_PT_ERR_ACCES;
			} else {
				const uint8_t *src = (const uint8_t *)gl2_dma_pa_to_va(pt, stg_pa);
				uint8_t *dst = (uint8_t *)gl2_dma_pa_to_va(pt, hw_pa);

				if (sel == GL2_SEP_SKS_PERFORM_OP) {
					uint64_t mpfn = gl2_dma_pa_to_pfn(pt, mon_pa);

					if (!gl2_sep_ool_pa_ok(pt, mon_pa) || mon_pa == hw_pa || mon_pa == stg_pa ||
					    gl2_fr_type(__atomic_load_n(&gl2_dma_frames(pt)[mpfn], __ATOMIC_ACQUIRE)) != GL2_PT_FRAME_MONITOR ||
					    gl2_fr_type(__atomic_load_n(&gl2_dma_frames(pt)[mpfn + 1ULL], __ATOMIC_ACQUIRE)) != GL2_PT_FRAME_MONITOR) {
						ret = GL2_PT_ERR_ACCES;
					} else {
						uint8_t *mon = (uint8_t *)gl2_dma_pa_to_va(pt, mon_pa);

						gl2_sep_copy(mon, src, req_len);
						if (!gl2_sep_inspect_sks_perform(mon, req_len, attest_digest, attest_valid))
							ret = GL2_PT_ERR_ACCES;
						else
							gl2_sep_copy(dst, mon, req_len);
						gl2_sep_zero(mon, req_len);
					}
				} else if (req_len) {
					gl2_sep_copy(dst, src, req_len);
				}
				if (ret == GL2_PT_OK) {
					gl2_sep_zero_clean_hw(pt, hw_pa, req_len);
					arm_sks = true;
				}
			}
		}
	}

	if (ret == GL2_PT_OK) {
		if (arm_sks) {
			pt->dma.sep_sks_inflight_sel = sel;
			pt->dma.sep_sks_inflight_seq = ty;
			__atomic_store_n(&pt->dma.sep_sks_inflight, 1U, __ATOMIC_RELEASE);
		} else if (ep == GL2_SEP_EP_XARM &&
			   pt->dma.sep_xarm_wr_inflight != 0U &&
			   sel == pt->dma.sep_xarm_wr_tag) {
			uint8_t wr_kind = pt->dma.sep_xarm_wr_inflight;

			pt->dma.sep_xarm_wr_inflight = 0U;
			if (pt->dma.sep_xart_store_max < UINT64_MAX)
				pt->dma.sep_xart_store_max++;
			if (ty == GL2_SEP_XARM_STATUS_OK) {
				if (pt->dma.sep_xart_store_min < UINT64_MAX)
					pt->dma.sep_xart_store_min++;
				if (wr_kind == 2U) {
					pt->dma.sep_xart_kind1_min =
						pt->dma.sep_xart_store_min;
					pt->dma.sep_xart_kind1_max =
						pt->dma.sep_xart_store_max;
				}
			}
		}
		gl2_dma_hw_write64(pt, r, GL2_SEP_MBOX_A2I_SEND0, msg0, false);
		gl2_dma_hw_write64(pt, r, GL2_SEP_MBOX_A2I_SEND1, msg1, false);
	}

out_unlock:
	__atomic_store_n(&pt->dma.sep_lock, 0U, __ATOMIC_RELEASE);
	return ret;
}

GL2_UNITY_HELPER int gl2_pt_dma_sep_xart_verify_floor(struct gl2_pt_state *pt,
						      uint32_t cpu_id,
						      uint64_t floor)
{
	int rc = GL2_PT_ERR_ACCES;

	if (!pt || !(pt->dma.sep_flags & GL2_SEP_F_MBOX_PRESENT))
		return GL2_PT_ERR_OPNOTSUPP;

	gl2_dma_spin_take(&pt->dma.sep_lock, cpu_id);
	if (floor >= pt->dma.sep_xart_kind1_min &&
	    floor <= pt->dma.sep_xart_kind1_max &&
	    pt->dma.sep_xart_kind1_max != 0ULL) {
		pt->dma.sep_xart_kind1_min = floor;
		if (pt->dma.sep_xart_store_min < floor)
			pt->dma.sep_xart_store_min = floor;
		rc = GL2_PT_OK;
	}
	__atomic_store_n(&pt->dma.sep_lock, 0U, __ATOMIC_RELEASE);
	return rc;
}

#ifndef GL2_PTMON_UNITY
GL2_UNITY_LOCAL int64_t gl2_pt_dma_sep_mbox_send(struct gl2_pt_state *pt, uint32_t cpu_id,
				 uint64_t mmio_pa, uint64_t msg0, uint64_t msg1,
				 uint8_t attest_digest[32], uint8_t *attest_valid)
{
	return gl2_sep_mbox_xfer(pt, cpu_id, mmio_pa, true, msg0, msg1,
				 attest_digest, attest_valid, NULL);
}

GL2_UNITY_LOCAL int64_t gl2_pt_dma_sep_mbox_recv(struct gl2_pt_state *pt, uint32_t cpu_id,
				 uint64_t mmio_pa, uint64_t flags,
				 uint64_t *val_out)
{
	return gl2_sep_mbox_xfer(pt, cpu_id, mmio_pa, false, flags, 0ULL,
				 NULL, NULL, val_out);
}
#endif
