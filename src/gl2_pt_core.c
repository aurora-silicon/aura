/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Self-contained, freestanding page-table monitor validation core.
 *
 * Compiles both into a position-independent AArch64 GL2 binary (zero
 * .data/.bss/.got/.rela) and as a host-compiled unit test target
 * (-DGL2_PT_HOST). Contains no fTPM, bootloader, or OS-specific dependencies.
 *
 * Isolation & concurrency summary:
 *   - All physical RAM and frame-table accesses use monitor-owned TTBR0 tables
 *     built by the bootloader in GL2_PT_FRAME_MONITOR pages (installed on GL2
 *     entry under reserved mon_asid and restored on exit).
 *   - The upper-half L3 table page(s) mapping the monitor's own running window
 *     [code_base, +carveout_size) are marked GL2_FR_FROZEN at activation, and
 *     every ancestor path slot (L0..L2) leading to them from kernel_root_pa is
 *     recorded in pt->frozen_path[]; no write or retype path may alter them.
 *   - Per-frame PT_LOCK (bit 3) and TYPE_LOCK (bit 4) form a strict DAG
 *     (ascending PFN order on batches/ranges; PT_LOCK holders never take
 *     TYPE_LOCK; refcount release and switch_user_root are lock-free).
 */

#include "gl2_pt_core.h"

static inline void gl2_pt_cpu_relax(void)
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

static inline void gl2_pt_tlbi_all(struct gl2_pt_state *pt)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->tlbi_all)
		pt->host_ops->tlbi_all(pt->host_opaque);
#else
	(void)pt;
	/*
	 * Under AArch64 VHE (HCR_EL2.E2H == 1, verified on GL2 entry),
	 * TLBI ALLE2IS invalidates all stage-1 translations and walk caches
	 * in the EL2&0 regime (both EL2 and EL0, all ASIDs) across the Inner
	 * Shareable domain regardless of HCR_EL2.TGE.
	 */
	__asm__ volatile("dsb ish\n\t"
			 "tlbi alle2is\n\t"
			 "dsb ish\n\t"
			 "isb\n\t"
			 ::: "memory");
#endif
}

static inline void gl2_pt_write_ttbr0(struct gl2_pt_state *pt, uint64_t ttbr0)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_ttbr0)
		pt->host_ops->write_ttbr0(ttbr0, pt->host_opaque);
#else
	(void)pt;
	__asm__ volatile("msr ttbr0_el1, %0\n\tisb\n\t" :: "r"(ttbr0) : "memory");
#endif
}

static inline void gl2_pt_write_ttbr1(struct gl2_pt_state *pt, uint64_t ttbr1)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_ttbr1)
		pt->host_ops->write_ttbr1(ttbr1, pt->host_opaque);
#else
	(void)pt;
	__asm__ volatile("msr ttbr1_el1, %0\n\tisb\n\t" :: "r"(ttbr1) : "memory");
#endif
}

static inline uint64_t *gl2_pt_frames(const struct gl2_pt_state *pt)
{
	return (uint64_t *)pt->frame_table_va;
}

static inline bool gl2_pt_boot_ready(const struct gl2_pt_state *pt)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return false;
	if (pt->boot.ram_size == 0 ||
	    (pt->boot.ram_base & GL2_PT_PAGE_MASK) != 0 ||
	    (pt->boot.ram_size & GL2_PT_PAGE_MASK) != 0 ||
	    pt->boot.ram_base > UINT64_MAX - pt->boot.ram_size)
		return false;
	if (pt->boot.frame_table_pa == 0 || pt->boot.frame_table_size == 0)
		return false;
	if (pt->boot.mon_phys_va_base == 0 || pt->boot.mon_ft_va_base == 0 ||
	    (pt->boot.mon_phys_va_base & GL2_PT_PAGE_MASK) != 0 ||
	    (pt->boot.mon_ft_va_base & GL2_PT_PAGE_MASK) != 0)
		return false;
	if (pt->boot.mon_asid > 0xFFFFU)
		return false;
	if (pt->boot.frame_count != (pt->boot.ram_size >> GL2_PT_PAGE_SHIFT))
		return false;
	return pt->boot.frame_table_size >= gl2_pt_frame_table_bytes(pt->boot.ram_size);
}

static inline bool gl2_pt_pa_in_ram(const struct gl2_pt_state *pt, uint64_t pa)
{
	return pa >= pt->boot.ram_base &&
	       (pa - pt->boot.ram_base) < pt->boot.ram_size;
}

static inline bool gl2_pt_range_in_ram(const struct gl2_pt_state *pt,
				       uint64_t pa, uint64_t size)
{
	if (size == 0 || pa < pt->boot.ram_base)
		return false;
	uint64_t off = pa - pt->boot.ram_base;

	return off <= pt->boot.ram_size && size <= (pt->boot.ram_size - off);
}

static inline bool gl2_pt_ranges_overlap(uint64_t a_start, uint64_t a_size,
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

static inline uint64_t gl2_pt_pa_to_pfn(const struct gl2_pt_state *pt, uint64_t pa)
{
	return (pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT;
}

static inline void *gl2_pt_pa_to_va(const struct gl2_pt_state *pt, uint64_t pa)
{
	return (void *)(pt->phys_map_va_base + (uintptr_t)(pa - pt->boot.ram_base));
}

static inline uint32_t gl2_pt_max_entries(uint32_t level)
{
	return (level == 0U) ? GL2_PT_L0_ENTRIES : GL2_PT_ENTRIES_PER_PAGE;
}

static inline bool gl2_pt_is_frozen_path_slot(const struct gl2_pt_state *pt,
					      uint64_t table_pa, uint32_t index)
{
	uint32_t n = pt->frozen_path_count;

	for (uint32_t i = 0; i < n; i++) {
		if (pt->frozen_path[i].table_pa == table_pa &&
		    pt->frozen_path[i].index == index)
			return true;
	}
	return false;
}

/*
 * Decode 4-bit SPRR permission nibbles (matches enum SPRR_val_t in
 * src/memory.c and sprr_el_rwx[] / sprr_gl_rwx[] in src/hv/hv_sprr.c).
 */
static uint8_t gl2_pt_sprr_el_rwx(uint32_t nibble)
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

static uint8_t gl2_pt_sprr_gl_rwx(uint32_t nibble)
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

struct gl2_pt_leaf_perm {
	uint8_t k_rwx;
	uint8_t g_rwx;
	uint8_t user_slot;
	uint8_t dbm;
	uint8_t writable;
	uint8_t k_exec;
};

/*
 * Decode leaf permissions solely from hardware-locked SPRR_PERM_EL1 and
 * architecture-defined PTE bits. Independent of unlocked SPRR_PERM_EL0:
 * any user-accessible slot (AP[1] == 1) is conservatively treated as writable.
 */
static struct gl2_pt_leaf_perm gl2_pt_decode_leaf_perm(const struct gl2_pt_state *pt,
						       uint64_t pte)
{
	struct gl2_pt_leaf_perm p;
	uint32_t slot = gl2_pt_sprr_slot(pte);
	uint32_t nib_el1 = (uint32_t)((pt->sprr_perm_el1 >> (slot * 4U)) & 0xFU);

	p.k_rwx = gl2_pt_sprr_el_rwx(nib_el1);
	p.g_rwx = gl2_pt_sprr_gl_rwx(nib_el1);
	p.user_slot = (pte & GL2_PTE_AP_EL0) ? 1U : 0U;
	p.dbm = (pte & GL2_PTE_DBM) ? 1U : 0U;
	p.writable = ((p.k_rwx & GL2_SPRR_W) || p.user_slot || p.dbm) ? 1U : 0U;
	p.k_exec = (p.k_rwx & GL2_SPRR_X) ? 1U : 0U;
	return p;
}

/* --- Per-CPU lock helpers --- */

static inline struct gl2_pt_cpu_state *gl2_pt_cpu(struct gl2_pt_state *pt,
						  uint32_t cpu_id)
{
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return NULL;
	return &pt->cpus[cpu_id];
}

static inline void gl2_pt_adopt_lock_acquire(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	uint32_t token = cpu_id + 1U;

	for (;;) {
		uint32_t expected = 0;

		if (__atomic_compare_exchange_n(&pt->adopt_lock, &expected, token,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
			return;
		gl2_pt_cpu_relax();
	}
}

static inline void gl2_pt_adopt_lock_release(struct gl2_pt_state *pt)
{
	__atomic_store_n(&pt->adopt_lock, 0U, __ATOMIC_RELEASE);
}

static int gl2_pt_lock_pt_frame(struct gl2_pt_state *pt, uint64_t pfn,
				uint64_t *fr_out)
{
	uint64_t *frames = gl2_pt_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (cur & (GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK)) {
			gl2_pt_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_PT || gl2_fr_is_frozen(cur))
			return GL2_PT_ERR_ACCES;
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, cur | GL2_FR_PT_LOCK,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
			if (fr_out)
				*fr_out = cur | GL2_FR_PT_LOCK;
			return GL2_PT_OK;
		}
	}
}

static inline void gl2_pt_unlock_pt_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_pt_frames(pt);

	__atomic_fetch_and(&frames[pfn], ~GL2_FR_PT_LOCK, __ATOMIC_RELEASE);
}

static uint64_t gl2_pt_lock_type_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_pt_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, cur | GL2_FR_TYPE_LOCK,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
			return cur | GL2_FR_TYPE_LOCK;
	}
}

static inline void gl2_pt_unlock_type_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_pt_frames(pt);

	__atomic_fetch_and(&frames[pfn], ~GL2_FR_TYPE_LOCK, __ATOMIC_RELEASE);
}

static int gl2_pt_lock_pt_for_retype(struct gl2_pt_state *pt, uint64_t pfn,
				     uint64_t *fr_out)
{
	uint64_t *frames = gl2_pt_frames(pt);
	const uint64_t both = GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK;

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_PT)
			return (gl2_fr_type(cur) == GL2_PT_FRAME_MONITOR) ?
			       GL2_PT_ERR_ACCES : GL2_PT_ERR_INVAL;
		if (gl2_fr_is_frozen(cur))
			return GL2_PT_ERR_ACCES;
		if (cur & GL2_FR_PT_LOCK) {
			gl2_pt_cpu_relax();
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

static inline void gl2_pt_unlock_pt_for_retype(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_pt_frames(pt);

	__atomic_fetch_and(&frames[pfn], ~(GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK),
			   __ATOMIC_RELEASE);
}

static inline void gl2_pt_adjust_valid_cnt(struct gl2_pt_state *pt, uint64_t pfn,
					   bool old_valid, bool new_valid)
{
	uint64_t *frames = gl2_pt_frames(pt);

	if (!old_valid && new_valid)
		__atomic_fetch_add(&frames[pfn], 1ULL << GL2_FR_VALID_SHIFT, __ATOMIC_RELAXED);
	else if (old_valid && !new_valid)
		__atomic_fetch_sub(&frames[pfn], 1ULL << GL2_FR_VALID_SHIFT, __ATOMIC_RELAXED);
}

static void gl2_pt_release_frame_ref(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_pt_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
		uint32_t ref = gl2_fr_ref_cnt(cur);

		if (ref == 0)
			return;
		uint64_t next = (cur & ~GL2_FR_REF_MASK) |
				(((uint64_t)(ref - 1U)) << GL2_FR_REF_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_RELEASE, __ATOMIC_RELAXED))
			return;
	}
}

/* --- Leaf and table entry validation + refcount acquire/release --- */

static inline bool gl2_pt_is_ro_view_pa(const struct gl2_pt_state *pt, uint64_t pa)
{
	if (pt->boot.carveout_size != GL2_MON_WIN_TOTAL_SIZE)
		return false;
	return pa >= pt->boot.carveout_pa + GL2_MON_WIN_STATE_END &&
	       pa < pt->boot.carveout_pa + GL2_MON_WIN_RO_END;
}

static int gl2_pt_acquire_single_leaf_frame(struct gl2_pt_state *pt, uint64_t pfn,
					    const struct gl2_pt_leaf_perm *perm,
					    uint32_t root_kind, bool in_adopt,
					    uint64_t adopt_flags)
{
	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t pa = pt->boot.ram_base + (pfn << GL2_PT_PAGE_SHIFT);
	bool allow_mon_gl = in_adopt &&
			    (adopt_flags & GL2_PT_ADOPT_ALLOW_MONITOR_GL) &&
			    root_kind == GL2_PT_ROOT_KERNEL &&
			    !perm->writable &&
			    (perm->k_rwx == 0 ||
			     (gl2_pt_is_ro_view_pa(pt, pa) &&
			      perm->k_rwx == GL2_SPRR_R &&
			      perm->g_rwx == (GL2_SPRR_R | GL2_SPRR_W)));

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);
		uint32_t type = gl2_fr_type(cur);

		/*
		 * During ADOPT Pass 2, table pages claimed by Pass 1 hold
		 * (TYPE_LOCK | PT_LOCK); evaluate PT leaf permissions directly
		 * without spinning on our own Pass 1 lock.
		 */
		if (in_adopt && type == GL2_PT_FRAME_PT) {
			if (perm->writable || perm->k_exec || (perm->g_rwx & GL2_SPRR_X))
				return GL2_PT_ERR_ACCES;
			return GL2_PT_OK;
		}

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}

		switch (type) {
		case GL2_PT_FRAME_MONITOR:
			return allow_mon_gl ? GL2_PT_OK : GL2_PT_ERR_ACCES;

		case GL2_PT_FRAME_PT:
			if (perm->writable || perm->k_exec || (perm->g_rwx & GL2_SPRR_X))
				return GL2_PT_ERR_ACCES;
			return GL2_PT_OK;

		case GL2_PT_FRAME_KERNEL_EXEC:
			if (perm->writable)
				return GL2_PT_ERR_ACCES;
			if (!perm->k_exec)
				return GL2_PT_OK;
			break;

		case GL2_PT_FRAME_ORDINARY:
			if (perm->k_exec || (perm->g_rwx & GL2_SPRR_X))
				return GL2_PT_ERR_ACCES;
			if (!perm->writable)
				return GL2_PT_OK;
			break;

		default:
			return GL2_PT_ERR_ACCES;
		}

		uint32_t ref = gl2_fr_ref_cnt(cur);

		if ((uint64_t)ref >= GL2_FR_REF_MAX)
			return GL2_PT_ERR_OVERFLOW;
		uint64_t next = (cur & ~GL2_FR_REF_MASK) |
				(((uint64_t)(ref + 1U)) << GL2_FR_REF_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static bool gl2_pt_leaf_frame_holds_ref(uint32_t type,
					const struct gl2_pt_leaf_perm *perm)
{
	if (type == GL2_PT_FRAME_ORDINARY && perm->writable)
		return true;
	if (type == GL2_PT_FRAME_KERNEL_EXEC && perm->k_exec)
		return true;
	return false;
}

static int gl2_pt_validate_and_acquire_leaf(struct gl2_pt_state *pt,
					    uint32_t level, uint32_t root_kind,
					    uint64_t pte, bool in_adopt,
					    uint64_t adopt_flags)
{
	uint64_t pa, size, nframes;

	if (pte & GL2_PTE_HIGH_OA_MASK)
		return GL2_PT_ERR_INVAL;
	if (pte & GL2_PTE_CONT)
		return GL2_PT_ERR_INVAL;

	if (level == 3U) {
		if (!(pte & GL2_PTE_TYPE_TABLE_PAGE))
			return GL2_PT_ERR_INVAL;
		pa = pte & GL2_PTE_OA_MASK;
		size = GL2_PT_PAGE_SIZE;
		nframes = 1ULL;
	} else if (level == 2U) {
		if (pte & GL2_PTE_TYPE_TABLE_PAGE)
			return GL2_PT_ERR_INVAL;
		if (pte & GL2_PTE_L2_BLOCK_LOW_OA)
			return GL2_PT_ERR_INVAL;
		pa = pte & GL2_PTE_L2_BLOCK_OA_MASK;
		size = GL2_PT_L2_BLOCK_SIZE;
		nframes = GL2_PT_L2_BLOCK_PAGES;
	} else {
		return GL2_PT_ERR_INVAL;
	}

	struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, pte);

	/* W^X: never writable and kernel-executable simultaneously */
	if (perm.k_exec && perm.writable)
		return GL2_PT_ERR_ACCES;

	if (gl2_pt_range_in_ram(pt, pa, size)) {
		uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, pa);

		if (nframes == 1ULL) {
			return gl2_pt_acquire_single_leaf_frame(pt, base_pfn, &perm,
								root_kind, in_adopt,
								adopt_flags);
		}

		/* L2 32 MiB block: fast read-only pre-check then atomic acquire + rollback */
		uint64_t *frames = gl2_pt_frames(pt);
		bool allow_mon_gl = in_adopt &&
				    (adopt_flags & GL2_PT_ADOPT_ALLOW_MONITOR_GL) &&
				    root_kind == GL2_PT_ROOT_KERNEL &&
				    perm.k_rwx == 0 && !perm.writable;

		for (uint64_t i = 0; i < nframes; i++) {
			uint64_t cur = __atomic_load_n(&frames[base_pfn + i], __ATOMIC_ACQUIRE);
			uint32_t type = gl2_fr_type(cur);

			if (type == GL2_PT_FRAME_MONITOR && !allow_mon_gl)
				return GL2_PT_ERR_ACCES;
			if (type == GL2_PT_FRAME_PT &&
			    (perm.writable || perm.k_exec || (perm.g_rwx & GL2_SPRR_X)))
				return GL2_PT_ERR_ACCES;
			if (type == GL2_PT_FRAME_KERNEL_EXEC && perm.writable)
				return GL2_PT_ERR_ACCES;
			if (type == GL2_PT_FRAME_ORDINARY &&
			    (perm.k_exec || (perm.g_rwx & GL2_SPRR_X)))
				return GL2_PT_ERR_ACCES;
		}

		for (uint64_t i = 0; i < nframes; i++) {
			int rc = gl2_pt_acquire_single_leaf_frame(pt, base_pfn + i, &perm,
								  root_kind, in_adopt,
								  adopt_flags);
			if (rc != GL2_PT_OK) {
				for (uint64_t j = 0; j < i; j++) {
					uint64_t cur = __atomic_load_n(&frames[base_pfn + j],
								       __ATOMIC_RELAXED);
					if (gl2_pt_leaf_frame_holds_ref(gl2_fr_type(cur), &perm))
						gl2_pt_release_frame_ref(pt, base_pfn + j);
				}
				return rc;
			}
		}
		return GL2_PT_OK;
	}

	if (gl2_pt_ranges_overlap(pa, size, pt->boot.ram_base, pt->boot.ram_size))
		return GL2_PT_ERR_INVAL;

	if (gl2_pt_ranges_overlap(pa, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_pt_ranges_overlap(pa, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_pt_ranges_overlap(pa, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return GL2_PT_ERR_ACCES;
	if (perm.k_exec || (perm.g_rwx & GL2_SPRR_X))
		return GL2_PT_ERR_ACCES;

	return GL2_PT_OK;
}

static void gl2_pt_release_leaf(struct gl2_pt_state *pt, uint32_t level, uint64_t pte)
{
	uint64_t pa, size, nframes;

	if (!(pte & GL2_PTE_VALID))
		return;
	if (level == 3U) {
		if (!(pte & GL2_PTE_TYPE_TABLE_PAGE))
			return;
		pa = pte & GL2_PTE_OA_MASK;
		size = GL2_PT_PAGE_SIZE;
		nframes = 1ULL;
	} else if (level == 2U && !(pte & GL2_PTE_TYPE_TABLE_PAGE)) {
		pa = pte & GL2_PTE_L2_BLOCK_OA_MASK;
		size = GL2_PT_L2_BLOCK_SIZE;
		nframes = GL2_PT_L2_BLOCK_PAGES;
	} else {
		return;
	}

	if (!gl2_pt_range_in_ram(pt, pa, size))
		return;

	struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, pte);

	if (!perm.writable && !perm.k_exec)
		return;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, pa);

	for (uint64_t i = 0; i < nframes; i++) {
		uint64_t cur = __atomic_load_n(&frames[base_pfn + i], __ATOMIC_RELAXED);

		if (gl2_pt_leaf_frame_holds_ref(gl2_fr_type(cur), &perm))
			gl2_pt_release_frame_ref(pt, base_pfn + i);
	}
}

static int gl2_pt_validate_and_acquire_table(struct gl2_pt_state *pt,
					     uint32_t parent_level,
					     uint32_t parent_root_kind,
					     uint64_t pte)
{
	if (pte & GL2_PTE_HIGH_OA_MASK)
		return GL2_PT_ERR_INVAL;
	/* Reject hierarchical table permission attributes [63:59] under SPRR */
	if (pte & GL2_PTE_TABLE_ATTR_MASK)
		return GL2_PT_ERR_INVAL;

	uint64_t child_pa = pte & GL2_PTE_OA_MASK;

	if (!gl2_pt_pa_in_ram(pt, child_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t child_pfn = gl2_pt_pa_to_pfn(pt, child_pa);
	uint64_t *frames = gl2_pt_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[child_pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_PT)
			return GL2_PT_ERR_ACCES;
		if (gl2_fr_level(cur) != parent_level + 1U)
			return GL2_PT_ERR_ACCES;
		if (gl2_fr_root_kind(cur) != parent_root_kind)
			return GL2_PT_ERR_ACCES;

		uint32_t ref = gl2_fr_ref_cnt(cur);

		if ((uint64_t)ref >= GL2_FR_REF_MAX)
			return GL2_PT_ERR_OVERFLOW;
		uint64_t next = (cur & ~GL2_FR_REF_MASK) |
				(((uint64_t)(ref + 1U)) << GL2_FR_REF_SHIFT);
		if (__atomic_compare_exchange_n(&frames[child_pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static int gl2_pt_validate_and_acquire_entry(struct gl2_pt_state *pt,
					     uint32_t level, uint32_t root_kind,
					     uint64_t pte)
{
	if (!(pte & GL2_PTE_VALID))
		return GL2_PT_OK;

	if (level < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE))
		return gl2_pt_validate_and_acquire_table(pt, level, root_kind, pte);

	return gl2_pt_validate_and_acquire_leaf(pt, level, root_kind, pte, false, 0ULL);
}

static void gl2_pt_release_entry(struct gl2_pt_state *pt, uint32_t level, uint64_t pte)
{
	if (!(pte & GL2_PTE_VALID))
		return;

	if (level < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
		uint64_t child_pa = pte & GL2_PTE_OA_MASK;

		if (gl2_pt_pa_in_ram(pt, child_pa))
			gl2_pt_release_frame_ref(pt, gl2_pt_pa_to_pfn(pt, child_pa));
		return;
	}

	gl2_pt_release_leaf(pt, level, pte);
}

/* --- Boot & state initialization helpers --- */

int gl2_pt_init_boot(struct gl2_pt_state *pt, const struct gl2_pt_boot_info *boot)
{
	if (!pt || !boot)
		return GL2_PT_ERR_INVAL;
	if (boot->user_root_level > 3U || boot->kernel_root_level > 3U)
		return GL2_PT_ERR_INVAL;

	uint8_t *p = (uint8_t *)pt;

	for (size_t i = 0; i < sizeof(*pt); i++)
		p[i] = 0;

	pt->magic = GL2_PT_STATE_MAGIC;
	pt->boot = *boot;
	pt->phys_map_va_base = (uintptr_t)boot->mon_phys_va_base;
	pt->frame_table_va = (uintptr_t)boot->mon_ft_va_base;
	pt->mon_tcr_clr = GL2_MON_TCR_CLR;
	pt->mon_tcr_set = GL2_MON_TCR_SET;
	if (boot->mon_ttbr0_pa != 0 && (boot->mon_ttbr0_pa & GL2_PT_PAGE_MASK) == 0 &&
	    boot->mon_asid <= 0xFFFFU) {
		pt->mon_ttbr0 = (((uint64_t)boot->mon_asid) << 48) |
				(boot->mon_ttbr0_pa & GL2_PTE_OA_MASK);
	}
	return GL2_PT_OK;
}

int gl2_pt_init_state(struct gl2_pt_state *pt, const struct gl2_pt_boot_info *boot,
		      uint64_t sprr_perm_el1)
{
	int rc = gl2_pt_init_boot(pt, boot);

	if (rc != GL2_PT_OK)
		return rc;
	if (!gl2_pt_boot_ready(pt))
		return GL2_PT_ERR_INVAL;

	pt->sprr_perm_el1 = sprr_perm_el1;
	pt->layout_set = 1U;
	pt->active = 1U;
	return GL2_PT_OK;
}

int gl2_pt_mark_monitor_range(struct gl2_pt_state *pt, uint64_t pa, uint64_t size)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->frame_table_va == 0)
		return GL2_PT_ERR_IO;
	if (size == 0 || (pa & GL2_PT_PAGE_MASK) != 0 || (size & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_range_in_ram(pt, pa, size))
		return GL2_PT_ERR_FAULT;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, pa);
	uint64_t n = size >> GL2_PT_PAGE_SHIFT;

	for (uint64_t i = 0; i < n; i++) {
		__atomic_store_n(&frames[base_pfn + i],
				 gl2_fr_make(GL2_PT_FRAME_MONITOR, 0, 0, false, 0, 0, 0),
				 __ATOMIC_RELEASE);
	}
	return GL2_PT_OK;
}

void gl2_pt_register_cpu(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || cpu_id >= GL2_PT_MAX_CPUS)
		return;
	__atomic_fetch_or(&pt->setup_cpu_mask, 1U << cpu_id, __ATOMIC_RELEASE);
}

/* --- Monitor upper-half window verification & freezing --- */

static bool gl2_pt_check_monitor_page_perm(const struct gl2_pt_state *pt,
					   uint64_t off, uint64_t pa,
					   uint64_t leaf_pte)
{
	struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, leaf_pte);

	if (perm.user_slot || perm.dbm || (leaf_pte & GL2_PTE_CONT))
		return false;

	if (pt->boot.carveout_size == GL2_MON_WIN_TOTAL_SIZE) {
		if (off < GL2_MON_WIN_CODE_END)
			return perm.k_rwx == 0 && perm.g_rwx == (GL2_SPRR_R | GL2_SPRR_X);
		if (off < GL2_MON_WIN_STATE_END)
			return perm.k_rwx == 0 && perm.g_rwx == (GL2_SPRR_R | GL2_SPRR_W);
		if (off < GL2_MON_WIN_RO_END)
			return perm.k_rwx == GL2_SPRR_R && perm.g_rwx == (GL2_SPRR_R | GL2_SPRR_W);
		if (off < GL2_MON_WIN_MBOX_END)
			return (perm.k_rwx & (GL2_SPRR_R | GL2_SPRR_W)) == (GL2_SPRR_R | GL2_SPRR_W) &&
			       !(perm.k_rwx & GL2_SPRR_X) &&
			       perm.g_rwx == (GL2_SPRR_R | GL2_SPRR_W);
		return perm.k_rwx == 0 && perm.g_rwx == (GL2_SPRR_R | GL2_SPRR_W);
	}

	/* Generic check for synthetic test carveouts */
	uint64_t pfn = gl2_pt_pa_to_pfn(pt, pa);
	uint32_t type = gl2_fr_type(__atomic_load_n(&gl2_pt_frames(pt)[pfn], __ATOMIC_ACQUIRE));

	if (type == GL2_PT_FRAME_MONITOR) {
		return perm.k_rwx == 0 &&
		       (perm.g_rwx == (GL2_SPRR_R | GL2_SPRR_W) ||
			perm.g_rwx == (GL2_SPRR_R | GL2_SPRR_X));
	}
	return !(perm.k_rwx & GL2_SPRR_X) && perm.g_rwx == (GL2_SPRR_R | GL2_SPRR_W);
}

/*
 * Verify that [monitor_va_base, monitor_va_base + boot.carveout_size) maps at
 * L3 to [boot.carveout_pa, +boot.carveout_size) with exact expected permissions.
 * When apply_freeze is true, also records all ancestor path slots (L0..L2) into
 * pt->frozen_path[] and sets GL2_FR_FROZEN on every L3 table page mapping it.
 */
static int gl2_pt_process_monitor_window(struct gl2_pt_state *pt,
					 uint64_t root_pa, uint32_t root_level,
					 uint64_t monitor_va_base,
					 bool apply_freeze)
{
	static const uint8_t lvl_shift[4] = { 47U, 36U, 25U, 14U };
	uint64_t size = pt->boot.carveout_size;

	if (monitor_va_base == 0 || size == 0)
		return GL2_PT_OK;
	if ((monitor_va_base & GL2_PT_PAGE_MASK) != 0 ||
	    (pt->boot.carveout_pa & GL2_PT_PAGE_MASK) != 0 ||
	    (size & GL2_PT_PAGE_MASK) != 0 ||
	    monitor_va_base > UINT64_MAX - size)
		return GL2_PT_ERR_INVAL;

	struct gl2_pt_frozen_slot seen[GL2_PT_MAX_FROZEN_PATH];
	uint32_t seen_cnt = 0;
	uint64_t pages = size >> GL2_PT_PAGE_SHIFT;
	uint64_t *frames = gl2_pt_frames(pt);

	for (uint64_t pg = 0; pg < pages; pg++) {
		uint64_t off = pg << GL2_PT_PAGE_SHIFT;
		uint64_t va = monitor_va_base + off;
		uint64_t want_pa = pt->boot.carveout_pa + off;
		uint64_t tbl_pa = root_pa;

		for (uint32_t lvl = root_level; lvl <= 3U; lvl++) {
			uint32_t idx = (uint32_t)((va >> lvl_shift[lvl]) &
						  (gl2_pt_max_entries(lvl) - 1U));
			const uint64_t *tbl = (const uint64_t *)gl2_pt_pa_to_va(pt, tbl_pa);
			uint64_t pte = tbl[idx];

			if (!(pte & GL2_PTE_VALID) || (pte & GL2_PTE_HIGH_OA_MASK))
				return GL2_PT_ERR_ACCES;

			if (lvl < 3U) {
				if (!(pte & GL2_PTE_TYPE_TABLE_PAGE))
					return GL2_PT_ERR_ACCES; /* must map monitor at L3 */
				if (pte & GL2_PTE_TABLE_ATTR_MASK)
					return GL2_PT_ERR_INVAL;

				bool dup = false;

				for (uint32_t s = 0; s < seen_cnt; s++) {
					if (seen[s].table_pa == tbl_pa && seen[s].index == idx) {
						dup = true;
						break;
					}
				}
				if (!dup) {
					if (seen_cnt >= GL2_PT_MAX_FROZEN_PATH)
						return GL2_PT_ERR_OVERFLOW;
					seen[seen_cnt].table_pa = tbl_pa;
					seen[seen_cnt].index = idx;
					seen[seen_cnt].level = lvl;
					seen_cnt++;
				}

				tbl_pa = pte & GL2_PTE_OA_MASK;
				if (!gl2_pt_pa_in_ram(pt, tbl_pa))
					return GL2_PT_ERR_ACCES;
			} else {
				if (!(pte & GL2_PTE_TYPE_TABLE_PAGE))
					return GL2_PT_ERR_ACCES;
				if ((pte & GL2_PTE_OA_MASK) != want_pa)
					return GL2_PT_ERR_ACCES;
				if (!gl2_pt_check_monitor_page_perm(pt, off, want_pa, pte))
					return GL2_PT_ERR_ACCES;
				if (apply_freeze) {
					uint64_t l3_pfn = gl2_pt_pa_to_pfn(pt, tbl_pa);

					__atomic_fetch_or(&frames[l3_pfn], GL2_FR_FROZEN,
							  __ATOMIC_RELAXED);
				}
			}
		}
	}

	if (apply_freeze) {
		pt->frozen_path_count = seen_cnt;
		for (uint32_t s = 0; s < seen_cnt; s++)
			pt->frozen_path[s] = seen[s];
	}

	return GL2_PT_OK;
}

/* --- Operations 0x0100..0x0102: VERSION, GET_CAPS, SET_LAYOUT --- */

int64_t gl2_pt_version(const struct gl2_pt_state *pt, uint64_t hw_features,
		       uint64_t *features_out)
{
	uint64_t feat = GL2_PT_FEAT_L2_BLOCKS | GL2_PT_FEAT_BATCH | GL2_PT_FEAT_XCHG |
			GL2_PT_FEAT_EXEC_REVOKE | GL2_PT_FEAT_PARK;

	feat |= (hw_features & (GL2_PT_FEAT_EXEC_APPROVE | GL2_PT_FEAT_LOCKED_EL1));
	if (gl2_pt_boot_ready(pt)) {
		feat |= GL2_PT_FEAT_READY;
		if (pt->mon_ttbr0 != 0)
			feat |= GL2_PT_FEAT_MON_TTBR0;
	}
	if (pt && pt->magic == GL2_PT_STATE_MAGIC &&
	    __atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0)
		feat |= GL2_PT_FEAT_ACTIVE;

	if (features_out)
		*features_out = feat;
	return (int64_t)GL2_PT_ABI_VERSION;
}

int64_t gl2_pt_get_caps(const struct gl2_pt_state *pt, uint64_t cap_id,
			uint64_t *val_out)
{
	if (val_out)
		*val_out = 0;
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return GL2_PT_ERR_IO;

	uint64_t val = 0;

	switch (cap_id) {
	case GL2_PT_CAP_MAX_BATCH:
		val = GL2_PT_MAX_BATCH;
		break;
	case GL2_PT_CAP_GRANULE_SHIFT:
		val = GL2_PT_PAGE_SHIFT;
		break;
	case GL2_PT_CAP_RAM_BASE:
		val = pt->boot.ram_base;
		break;
	case GL2_PT_CAP_RAM_SIZE:
		val = pt->boot.ram_size;
		break;
	case GL2_PT_CAP_FRAME_TABLE_PA:
		val = pt->boot.frame_table_pa;
		break;
	case GL2_PT_CAP_FRAME_TABLE_SIZE:
		val = pt->boot.frame_table_size;
		break;
	case GL2_PT_CAP_MAX_CPUS:
		val = GL2_PT_MAX_CPUS;
		break;
	case GL2_PT_CAP_MON_ASID:
		val = pt->boot.mon_asid;
		break;
	default:
		return GL2_PT_ERR_INVAL;
	}

	if (val_out)
		*val_out = val;
	return GL2_PT_OK;
}

int64_t gl2_pt_set_layout(struct gl2_pt_state *pt, uint64_t layout_flags,
			  uint64_t sprr_perm_el1)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return GL2_PT_ERR_IO;
	if (!gl2_pt_boot_ready(pt))
		return GL2_PT_ERR_NOSYS;
	if (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0)
		return GL2_PT_ERR_BUSY;
	if ((layout_flags & ~GL2_PT_LAYOUT_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	pt->boot.user_root_level = (uint32_t)((layout_flags & GL2_PT_LAYOUT_USER_LVL_MASK) >>
					      GL2_PT_LAYOUT_USER_LVL_SHIFT);
	pt->boot.kernel_root_level = (uint32_t)((layout_flags & GL2_PT_LAYOUT_KERN_LVL_MASK) >>
						GL2_PT_LAYOUT_KERN_LVL_SHIFT);
	pt->asid_in_ttbr1 = (layout_flags & GL2_PT_LAYOUT_ASID_IN_TTBR1) ? 1U : 0U;
	pt->sprr_perm_el1 = sprr_perm_el1;
	__atomic_store_n(&pt->layout_set, 1U, __ATOMIC_RELEASE);
	return GL2_PT_OK;
}

/* --- Operation 0x0103: ADOPT (one-shot activation) --- */

struct gl2_pt_walk_frame {
	uint64_t table_pa;
	uint32_t next_idx;
	uint32_t max_entries;
	uint32_t valid_cnt;
	uint8_t level;
};

static void gl2_pt_adopt_finish_tables(struct gl2_pt_state *pt, uint64_t root_pa,
				       uint32_t root_level, uint64_t typed_count,
				       bool reset_to_ordinary)
{
	struct gl2_pt_walk_frame stack[4];
	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t seen = 1ULL;
	int depth = 0;
	const uint64_t unlock_mask = ~(GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK);

	if (typed_count == 0)
		return;

	stack[0].table_pa = root_pa;
	stack[0].next_idx = 0;
	stack[0].max_entries = gl2_pt_max_entries(root_level);
	stack[0].valid_cnt = 0;
	stack[0].level = (uint8_t)root_level;

	while (depth >= 0) {
		struct gl2_pt_walk_frame *wf = &stack[depth];

		if (seen >= typed_count || wf->next_idx >= wf->max_entries || wf->level == 3U) {
			uint64_t pfn = gl2_pt_pa_to_pfn(pt, wf->table_pa);

			if (reset_to_ordinary)
				__atomic_store_n(&frames[pfn], 0ULL, __ATOMIC_RELEASE);
			else
				__atomic_fetch_and(&frames[pfn], unlock_mask, __ATOMIC_RELEASE);
			depth--;
			continue;
		}

		const uint64_t *tbl = (const uint64_t *)gl2_pt_pa_to_va(pt, wf->table_pa);
		uint64_t pte = tbl[wf->next_idx++];

		if (!(pte & GL2_PTE_VALID) || !(pte & GL2_PTE_TYPE_TABLE_PAGE))
			continue;

		uint64_t child_pa = pte & GL2_PTE_OA_MASK;
		uint32_t child_lvl = (uint32_t)wf->level + 1U;

		seen++;
		if (child_lvl == 3U) {
			uint64_t cpfn = gl2_pt_pa_to_pfn(pt, child_pa);

			if (reset_to_ordinary)
				__atomic_store_n(&frames[cpfn], 0ULL, __ATOMIC_RELEASE);
			else
				__atomic_fetch_and(&frames[cpfn], unlock_mask, __ATOMIC_RELEASE);
		} else {
			depth++;
			stack[depth].table_pa = child_pa;
			stack[depth].next_idx = 0;
			stack[depth].max_entries = gl2_pt_max_entries(child_lvl);
			stack[depth].valid_cnt = 0;
			stack[depth].level = (uint8_t)child_lvl;
		}
	}
}

static void gl2_pt_adopt_rollback_leaves(struct gl2_pt_state *pt, uint64_t root_pa,
					 uint32_t root_level, uint64_t leaves_done)
{
	struct gl2_pt_walk_frame stack[4];
	uint64_t undone = 0;
	int depth = 0;

	if (leaves_done == 0)
		return;

	stack[0].table_pa = root_pa;
	stack[0].next_idx = 0;
	stack[0].max_entries = gl2_pt_max_entries(root_level);
	stack[0].valid_cnt = 0;
	stack[0].level = (uint8_t)root_level;

	while (depth >= 0 && undone < leaves_done) {
		struct gl2_pt_walk_frame *wf = &stack[depth];

		if (wf->next_idx >= wf->max_entries) {
			depth--;
			continue;
		}

		const uint64_t *tbl = (const uint64_t *)gl2_pt_pa_to_va(pt, wf->table_pa);
		uint64_t pte = tbl[wf->next_idx++];

		if (!(pte & GL2_PTE_VALID))
			continue;

		if (wf->level < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			uint64_t child_pa = pte & GL2_PTE_OA_MASK;
			uint32_t child_lvl = (uint32_t)wf->level + 1U;

			depth++;
			stack[depth].table_pa = child_pa;
			stack[depth].next_idx = 0;
			stack[depth].max_entries = gl2_pt_max_entries(child_lvl);
			stack[depth].valid_cnt = 0;
			stack[depth].level = (uint8_t)child_lvl;
		} else {
			gl2_pt_release_leaf(pt, wf->level, pte);
			undone++;
		}
	}
}

static int gl2_pt_adopt_claim_table(struct gl2_pt_state *pt, uint64_t table_pa,
				    uint32_t level, uint32_t root_kind,
				    bool is_root, uint32_t parent_ref)
{
	if ((table_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_pa_in_ram(pt, table_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_pt_pa_to_pfn(pt, table_pa);
	uint64_t *frames = gl2_pt_frames(pt);
	/* Hold both PT_LOCK and TYPE_LOCK so no concurrent op can link this table early */
	uint64_t new_fr = gl2_fr_make(GL2_PT_FRAME_PT, level, root_kind,
				      is_root, parent_ref, 0U, 0U) |
			  GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK;

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & (GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK))
			return GL2_PT_ERR_BUSY;
		if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY)
			return (gl2_fr_type(cur) == GL2_PT_FRAME_PT) ?
			       GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
		if (gl2_fr_ref_cnt(cur) != 0)
			return GL2_PT_ERR_BUSY;

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, new_fr,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

int64_t gl2_pt_activate_and_adopt(struct gl2_pt_state *pt, uint32_t cpu_id,
				  uint64_t root_pa, uint64_t flags,
				  uint64_t monitor_va_base)
{
	const uint64_t known_flags = GL2_PT_ADOPT_LEVEL_MASK | GL2_PT_ADOPT_KERNEL |
				     GL2_PT_ADOPT_PIN_ROOT | GL2_PT_ADOPT_ALLOW_MONITOR_GL;
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return GL2_PT_ERR_IO;
	if (!gl2_pt_boot_ready(pt))
		return GL2_PT_ERR_NOSYS;
	if (!__atomic_load_n(&pt->layout_set, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if ((flags & ~known_flags) != 0)
		return GL2_PT_ERR_INVAL;
	/* Post-activation ADOPT is forbidden: new trees are built via RETYPE from zeroed pages */
	if (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0)
		return GL2_PT_ERR_BUSY;

	uint32_t root_level = (uint32_t)(flags & GL2_PT_ADOPT_LEVEL_MASK);

	if (!(flags & GL2_PT_ADOPT_KERNEL))
		return GL2_PT_ERR_INVAL;
	if (root_level != pt->boot.kernel_root_level)
		return GL2_PT_ERR_INVAL;
	if ((root_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_pa_in_ram(pt, root_pa))
		return GL2_PT_ERR_FAULT;

	gl2_pt_adopt_lock_acquire(pt, cpu_id);

	if (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0) {
		gl2_pt_adopt_lock_release(pt);
		return GL2_PT_ERR_BUSY;
	}

	/* Require every other registered online CPU to be parked in GL2_PT_OP_PARK */
	uint32_t other_cpus = __atomic_load_n(&pt->setup_cpu_mask, __ATOMIC_ACQUIRE) &
			      ~(1U << cpu_id);
	uint32_t parked = __atomic_load_n(&pt->parked_cpu_mask, __ATOMIC_ACQUIRE);

	if ((parked & other_cpus) != other_cpus) {
		gl2_pt_adopt_lock_release(pt);
		return GL2_PT_ERR_BUSY;
	}

	/* Verify the monitor's own upper-half running window before typing anything */
	int rc = gl2_pt_process_monitor_window(pt, root_pa, root_level,
					       monitor_va_base, false);
	if (rc != GL2_PT_OK) {
		gl2_pt_adopt_lock_release(pt);
		return rc;
	}

	rc = gl2_pt_adopt_claim_table(pt, root_pa, root_level, GL2_PT_ROOT_KERNEL, true, 0U);
	if (rc != GL2_PT_OK) {
		gl2_pt_adopt_lock_release(pt);
		return rc;
	}

	/* Record adopt progress in per-CPU state so abort cleanup can roll back fully */
	cpu->adopt_root_pa = root_pa;
	cpu->adopt_root_level = (uint8_t)root_level;
	cpu->adopt_typed_count = 1ULL;
	cpu->adopt_leaves_done = 0ULL;
	__atomic_store_n(&cpu->adopt_in_progress, 1U, __ATOMIC_RELEASE);

	/* Pass 1: iteratively discover and type every table page in the tree */
	struct gl2_pt_walk_frame stack[4];
	int depth = 0;

	stack[0].table_pa = root_pa;
	stack[0].next_idx = 0;
	stack[0].max_entries = gl2_pt_max_entries(root_level);
	stack[0].valid_cnt = 0;
	stack[0].level = (uint8_t)root_level;

	while (depth >= 0) {
		struct gl2_pt_walk_frame *wf = &stack[depth];

		if (wf->next_idx >= wf->max_entries || wf->level == 3U) {
			depth--;
			continue;
		}

		const uint64_t *tbl = (const uint64_t *)gl2_pt_pa_to_va(pt, wf->table_pa);
		uint64_t pte = tbl[wf->next_idx++];

		if (!(pte & GL2_PTE_VALID) || !(pte & GL2_PTE_TYPE_TABLE_PAGE))
			continue;

		if ((pte & GL2_PTE_HIGH_OA_MASK) || (pte & GL2_PTE_TABLE_ATTR_MASK)) {
			rc = GL2_PT_ERR_INVAL;
			goto fail_pass1;
		}

		uint64_t child_pa = pte & GL2_PTE_OA_MASK;
		uint32_t child_lvl = (uint32_t)wf->level + 1U;

		rc = gl2_pt_adopt_claim_table(pt, child_pa, child_lvl, GL2_PT_ROOT_KERNEL,
					      false, 1U);
		if (rc != GL2_PT_OK)
			goto fail_pass1;

		cpu->adopt_typed_count++;
		if (child_lvl < 3U) {
			depth++;
			stack[depth].table_pa = child_pa;
			stack[depth].next_idx = 0;
			stack[depth].max_entries = gl2_pt_max_entries(child_lvl);
			stack[depth].valid_cnt = 0;
			stack[depth].level = (uint8_t)child_lvl;
		}
	}

	/* Pass 2: validate all leaves, acquire refcounts, populate valid_cnt */
	uint64_t *frames = gl2_pt_frames(pt);

	depth = 0;
	stack[0].table_pa = root_pa;
	stack[0].next_idx = 0;
	stack[0].max_entries = gl2_pt_max_entries(root_level);
	stack[0].valid_cnt = 0;
	stack[0].level = (uint8_t)root_level;

	while (depth >= 0) {
		struct gl2_pt_walk_frame *wf = &stack[depth];

		if (wf->next_idx >= wf->max_entries) {
			uint64_t pfn = gl2_pt_pa_to_pfn(pt, wf->table_pa);
			uint64_t add = ((uint64_t)wf->valid_cnt) << GL2_FR_VALID_SHIFT;

			if (add)
				__atomic_fetch_add(&frames[pfn], add, __ATOMIC_RELAXED);
			depth--;
			continue;
		}

		const uint64_t *tbl = (const uint64_t *)gl2_pt_pa_to_va(pt, wf->table_pa);
		uint64_t pte = tbl[wf->next_idx++];

		if (!(pte & GL2_PTE_VALID))
			continue;

		wf->valid_cnt++;

		if (wf->level < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			uint64_t child_pa = pte & GL2_PTE_OA_MASK;
			uint32_t child_lvl = (uint32_t)wf->level + 1U;

			depth++;
			stack[depth].table_pa = child_pa;
			stack[depth].next_idx = 0;
			stack[depth].max_entries = gl2_pt_max_entries(child_lvl);
			stack[depth].valid_cnt = 0;
			stack[depth].level = (uint8_t)child_lvl;
		} else {
			rc = gl2_pt_validate_and_acquire_leaf(pt, wf->level, GL2_PT_ROOT_KERNEL,
							      pte, true, flags);
			if (rc != GL2_PT_OK)
				goto fail_pass2;
			cpu->adopt_leaves_done++;
		}
	}

	/* Freeze monitor upper-half window L3 page(s) and ancestor path slots */
	rc = gl2_pt_process_monitor_window(pt, root_pa, root_level,
					   monitor_va_base, true);
	if (rc != GL2_PT_OK)
		goto fail_pass2;

	/* Pass 3: optionally pin root, unlock tables, flush TLBs, activate */
	if (flags & GL2_PT_ADOPT_PIN_ROOT) {
		uint64_t root_pfn = gl2_pt_pa_to_pfn(pt, root_pa);

		__atomic_fetch_add(&frames[root_pfn], 1ULL << GL2_FR_AUX_SHIFT, __ATOMIC_RELAXED);
	}

	pt->kernel_root_pa = root_pa;
	__atomic_store_n(&cpu->adopt_in_progress, 0U, __ATOMIC_RELEASE);
	gl2_pt_adopt_finish_tables(pt, root_pa, root_level, cpu->adopt_typed_count, false);
	gl2_pt_tlbi_all(pt);
	__atomic_store_n(&pt->active, 1U, __ATOMIC_RELEASE);
	gl2_pt_adopt_lock_release(pt);
	return GL2_PT_OK;

fail_pass2:
	__atomic_store_n(&cpu->adopt_in_progress, 0U, __ATOMIC_RELEASE);
	pt->frozen_path_count = 0;
	gl2_pt_adopt_rollback_leaves(pt, root_pa, root_level, cpu->adopt_leaves_done);
fail_pass1:
	__atomic_store_n(&cpu->adopt_in_progress, 0U, __ATOMIC_RELEASE);
	gl2_pt_adopt_finish_tables(pt, root_pa, root_level, cpu->adopt_typed_count, true);
	__atomic_fetch_add(&pt->park_abort, 1U, __ATOMIC_RELEASE);
	gl2_pt_adopt_lock_release(pt);
	return rc;
}

/* --- Operation 0x0104: RETYPE (ORDINARY <-> PT, KERNEL_EXEC -> ORDINARY) --- */

int64_t gl2_pt_retype(struct gl2_pt_state *pt, uint32_t cpu_id,
		      uint64_t page_pa, uint64_t new_type,
		      uint64_t pt_level, uint64_t pt_flags)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if ((page_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_pa_in_ram(pt, page_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_pt_pa_to_pfn(pt, page_pa);
	uint64_t *frames = gl2_pt_frames(pt);

	if (new_type == GL2_PT_FRAME_PT) {
		if (pt_level > 3U)
			return GL2_PT_ERR_INVAL;
		if ((pt_flags & ~(GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT)) != 0)
			return GL2_PT_ERR_INVAL;

		uint32_t root_kind = (pt_flags & GL2_PT_RETYPE_KERNEL) ?
				     GL2_PT_ROOT_KERNEL : GL2_PT_ROOT_USER;
		bool is_root = (pt_flags & GL2_PT_RETYPE_IS_ROOT) != 0;

		if (is_root) {
			uint32_t req_lvl = (root_kind == GL2_PT_ROOT_KERNEL) ?
					   pt->boot.kernel_root_level :
					   pt->boot.user_root_level;
			if (pt_level != req_lvl)
				return GL2_PT_ERR_INVAL;
		}

		uint64_t cur = gl2_pt_lock_type_frame(pt, pfn);

		cpu->held_pfns[0] = pfn;
		cpu->held_lock_bits = GL2_FR_TYPE_LOCK;
		cpu->held_lock_count = 1U;

		uint32_t cur_type = gl2_fr_type(cur);

		if (cur_type != GL2_PT_FRAME_ORDINARY) {
			gl2_pt_unlock_type_frame(pt, pfn);
			cpu->held_lock_count = 0;
			return (cur_type == GL2_PT_FRAME_PT) ?
			       GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
		}
		if (gl2_fr_ref_cnt(cur) != 0) {
			gl2_pt_unlock_type_frame(pt, pfn);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_BUSY;
		}

		gl2_pt_tlbi_all(pt);

		const uint64_t *words = (const uint64_t *)gl2_pt_pa_to_va(pt, page_pa);

		for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
			if (words[i] != 0ULL) {
				gl2_pt_unlock_type_frame(pt, pfn);
				cpu->held_lock_count = 0;
				return GL2_PT_ERR_INVAL;
			}
		}

		uint64_t next = gl2_fr_make(GL2_PT_FRAME_PT, (uint32_t)pt_level,
					    root_kind, is_root, 0U, 0U, 0U);

		__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
		cpu->held_lock_count = 0;
		return GL2_PT_OK;
	}

	if (new_type == GL2_PT_FRAME_ORDINARY) {
		if (pt_level != 0 || pt_flags != 0)
			return GL2_PT_ERR_INVAL;

		/* Dispatch cleanly between PT -> ORDINARY and KERNEL_EXEC -> ORDINARY */
		uint64_t peek = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);
		uint32_t ptype = gl2_fr_type(peek);

		if (ptype == GL2_PT_FRAME_KERNEL_EXEC) {
			uint64_t cur = gl2_pt_lock_type_frame(pt, pfn);

			cpu->held_pfns[0] = pfn;
			cpu->held_lock_bits = GL2_FR_TYPE_LOCK;
			cpu->held_lock_count = 1U;

			if (gl2_fr_type(cur) != GL2_PT_FRAME_KERNEL_EXEC) {
				gl2_pt_unlock_type_frame(pt, pfn);
				cpu->held_lock_count = 0;
				return GL2_PT_ERR_INVAL;
			}
			if (gl2_fr_ref_cnt(cur) != 0) {
				gl2_pt_unlock_type_frame(pt, pfn);
				cpu->held_lock_count = 0;
				return GL2_PT_ERR_BUSY; /* kernel-executable mapping still exists */
			}

			/* Flush stale executable TLB entries before returning frame to ORDINARY */
			gl2_pt_tlbi_all(pt);

			__atomic_store_n(&frames[pfn],
					 gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 0, 0, 0),
					 __ATOMIC_RELEASE);
			cpu->held_lock_count = 0;
			return GL2_PT_OK;
		}

		uint64_t cur = 0;
		int rc = gl2_pt_lock_pt_for_retype(pt, pfn, &cur);

		if (rc != GL2_PT_OK)
			return rc;

		cpu->held_pfns[0] = pfn;
		cpu->held_lock_bits = GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK;
		cpu->held_lock_count = 1U;

		if (gl2_fr_ref_cnt(cur) != 0 ||
		    gl2_fr_aux_cnt(cur) != 0 ||
		    gl2_fr_valid_cnt(cur) != 0) {
			gl2_pt_unlock_pt_for_retype(pt, pfn);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_BUSY;
		}

		gl2_pt_tlbi_all(pt);

		__atomic_store_n(&frames[pfn],
				 gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 0, 0, 0),
				 __ATOMIC_RELEASE);
		cpu->held_lock_count = 0;
		return GL2_PT_OK;
	}

	return GL2_PT_ERR_INVAL;
}

/* --- Operations 0x0105, 0x0107, 0x0108: WRITE_ENTRY, XCHG_ENTRY, CMPXCHG_ENTRY --- */

int64_t gl2_pt_xchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t table_pa, uint64_t index,
			  uint64_t new_pte, uint64_t expected_level,
			  uint64_t *old_pte_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (old_pte_out)
		*old_pte_out = 0;
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (expected_level > 3U || index >= gl2_pt_max_entries((uint32_t)expected_level))
		return GL2_PT_ERR_INVAL;
	if ((table_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_pa_in_ram(pt, table_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_pt_pa_to_pfn(pt, table_pa);
	uint64_t fr = 0;
	int rc = gl2_pt_lock_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK)
		return rc;

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_level(fr) != (uint32_t)expected_level) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}

	uint32_t root_kind = gl2_fr_root_kind(fr);

	if (expected_level < 3U && root_kind == GL2_PT_ROOT_KERNEL &&
	    gl2_pt_is_frozen_path_slot(pt, table_pa, (uint32_t)index)) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_ACCES;
	}

	rc = gl2_pt_validate_and_acquire_entry(pt, (uint32_t)expected_level, root_kind, new_pte);
	if (rc != GL2_PT_OK) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return rc;
	}

	uint64_t *tbl = (uint64_t *)gl2_pt_pa_to_va(pt, table_pa);
	uint64_t old_pte = __atomic_exchange_n(&tbl[index], new_pte, __ATOMIC_ACQ_REL);

	gl2_pt_adjust_valid_cnt(pt, pfn,
				(old_pte & GL2_PTE_VALID) != 0,
				(new_pte & GL2_PTE_VALID) != 0);
	gl2_pt_release_entry(pt, (uint32_t)expected_level, old_pte);

	gl2_pt_unlock_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;

	if (old_pte_out)
		*old_pte_out = old_pte;
	return GL2_PT_OK;
}

int64_t gl2_pt_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t table_pa, uint64_t index,
			   uint64_t new_pte, uint64_t expected_level)
{
	return gl2_pt_xchg_entry(pt, cpu_id, table_pa, index, new_pte, expected_level, NULL);
}

int64_t gl2_pt_cmpxchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t table_pa, uint64_t index,
			     uint64_t expected_old_pte, uint64_t new_pte,
			     uint64_t expected_level, uint64_t *actual_old_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (actual_old_out)
		*actual_old_out = 0;
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (expected_level > 3U || index >= gl2_pt_max_entries((uint32_t)expected_level))
		return GL2_PT_ERR_INVAL;
	if ((table_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_pa_in_ram(pt, table_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_pt_pa_to_pfn(pt, table_pa);
	uint64_t fr = 0;
	int rc = gl2_pt_lock_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK)
		return rc;

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_level(fr) != (uint32_t)expected_level) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}

	uint32_t root_kind = gl2_fr_root_kind(fr);

	if (expected_level < 3U && root_kind == GL2_PT_ROOT_KERNEL &&
	    gl2_pt_is_frozen_path_slot(pt, table_pa, (uint32_t)index)) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_ACCES;
	}

	uint64_t *tbl = (uint64_t *)gl2_pt_pa_to_va(pt, table_pa);
	uint64_t cur = __atomic_load_n(&tbl[index], __ATOMIC_ACQUIRE);

	if (cur != expected_old_pte) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (actual_old_out)
			*actual_old_out = cur;
		return GL2_PT_ERR_AGAIN;
	}

	rc = gl2_pt_validate_and_acquire_entry(pt, (uint32_t)expected_level, root_kind, new_pte);
	if (rc != GL2_PT_OK) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return rc;
	}

	uint64_t observed = expected_old_pte;

	if (!__atomic_compare_exchange_n(&tbl[index], &observed, new_pte,
					 false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		gl2_pt_release_entry(pt, (uint32_t)expected_level, new_pte);
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (actual_old_out)
			*actual_old_out = observed;
		return GL2_PT_ERR_AGAIN;
	}

	gl2_pt_adjust_valid_cnt(pt, pfn,
				(expected_old_pte & GL2_PTE_VALID) != 0,
				(new_pte & GL2_PTE_VALID) != 0);
	gl2_pt_release_entry(pt, (uint32_t)expected_level, expected_old_pte);

	gl2_pt_unlock_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;

	if (actual_old_out)
		*actual_old_out = expected_old_pte;
	return GL2_PT_OK;
}

/* --- Operation 0x0106: WRITE_BATCH (all-or-nothing) --- */

static void gl2_pt_unlock_batch_pfns(struct gl2_pt_state *pt,
				     struct gl2_pt_cpu_state *cpu,
				     uint32_t locked_count)
{
	while (locked_count > 0) {
		locked_count--;
		gl2_pt_unlock_pt_frame(pt, cpu->held_pfns[locked_count]);
	}
	cpu->held_lock_count = 0;
}

int64_t gl2_pt_write_batch(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t batch_pa, uint64_t count,
			   uint64_t flags, uint64_t *failed_idx_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (failed_idx_out)
		*failed_idx_out = 0;
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (flags != 0 || count == 0 || count > GL2_PT_MAX_BATCH)
		return GL2_PT_ERR_INVAL;

	uint64_t batch_bytes = count * (uint64_t)sizeof(struct gl2_pt_batch_entry);

	if (!gl2_pt_range_in_ram(pt, batch_pa, batch_bytes))
		return GL2_PT_ERR_FAULT;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t first_pfn = gl2_pt_pa_to_pfn(pt, batch_pa & ~GL2_PT_PAGE_MASK);
	uint64_t last_pfn = gl2_pt_pa_to_pfn(pt, (batch_pa + batch_bytes - 1ULL) & ~GL2_PT_PAGE_MASK);

	for (uint64_t p = first_pfn; p <= last_pfn; p++) {
		uint64_t fr = __atomic_load_n(&frames[p], __ATOMIC_ACQUIRE);

		if (gl2_fr_type(fr) == GL2_PT_FRAME_MONITOR)
			return GL2_PT_ERR_ACCES;
	}

	/* Read caller buffer via monitor-owned TTBR0 into private per-CPU STATE scratch */
	const uint8_t *src = (const uint8_t *)gl2_pt_pa_to_va(pt, batch_pa);
	uint8_t *dst = (uint8_t *)cpu->batch_entries;

	for (uint64_t b = 0; b < batch_bytes; b++)
		dst[b] = src[b];

	uint64_t uniq_pfns[GL2_PT_MAX_BATCH];
	uint32_t n_uniq = 0;
	uint32_t n = (uint32_t)count;

	for (uint32_t i = 0; i < n; i++) {
		const struct gl2_pt_batch_entry *e = &cpu->batch_entries[i];

		if (e->expected_level > 3U ||
		    e->index >= gl2_pt_max_entries(e->expected_level) ||
		    (e->table_pa & GL2_PT_PAGE_MASK) != 0) {
			if (failed_idx_out)
				*failed_idx_out = i;
			return GL2_PT_ERR_INVAL;
		}
		if (!gl2_pt_pa_in_ram(pt, e->table_pa)) {
			if (failed_idx_out)
				*failed_idx_out = i;
			return GL2_PT_ERR_FAULT;
		}

		uint64_t pfn = gl2_pt_pa_to_pfn(pt, e->table_pa);
		bool dup = false;

		for (uint32_t u = 0; u < n_uniq; u++) {
			if (uniq_pfns[u] == pfn) {
				dup = true;
				break;
			}
		}
		if (!dup) {
			uint32_t pos = n_uniq++;

			while (pos > 0 && uniq_pfns[pos - 1U] > pfn) {
				uniq_pfns[pos] = uniq_pfns[pos - 1U];
				pos--;
			}
			uniq_pfns[pos] = pfn;
		}
	}

	/* Acquire PT_LOCK (refuses non-PT and GL2_FR_FROZEN pages) in ascending PFN order */
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 0;
	for (uint32_t u = 0; u < n_uniq; u++) {
		int rc = gl2_pt_lock_pt_frame(pt, uniq_pfns[u], NULL);

		if (rc != GL2_PT_OK) {
			uint64_t bad_pa = pt->boot.ram_base + (uniq_pfns[u] << GL2_PT_PAGE_SHIFT);

			for (uint32_t i = 0; i < n; i++) {
				if (cpu->batch_entries[i].table_pa == bad_pa) {
					if (failed_idx_out)
						*failed_idx_out = i;
					break;
				}
			}
			gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
			return rc;
		}
		cpu->held_pfns[cpu->held_lock_count++] = uniq_pfns[u];
	}

	/* Verify expected_level and frozen ancestor path slots before any mutation */
	for (uint32_t i = 0; i < n; i++) {
		const struct gl2_pt_batch_entry *e = &cpu->batch_entries[i];
		uint64_t pfn = gl2_pt_pa_to_pfn(pt, e->table_pa);
		uint64_t fr = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (gl2_fr_level(fr) != e->expected_level) {
			if (failed_idx_out)
				*failed_idx_out = i;
			gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
			return GL2_PT_ERR_INVAL;
		}
		if (e->expected_level < 3U &&
		    gl2_fr_root_kind(fr) == GL2_PT_ROOT_KERNEL &&
		    gl2_pt_is_frozen_path_slot(pt, e->table_pa, e->index)) {
			if (failed_idx_out)
				*failed_idx_out = i;
			gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
			return GL2_PT_ERR_ACCES;
		}
	}

	/* Phase A: validate, acquire refs, write slots; roll back in reverse on error */
	for (uint32_t i = 0; i < n; i++) {
		const struct gl2_pt_batch_entry *e = &cpu->batch_entries[i];
		uint64_t pfn = gl2_pt_pa_to_pfn(pt, e->table_pa);
		uint64_t fr = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
		uint32_t root_kind = gl2_fr_root_kind(fr);

		int rc = gl2_pt_validate_and_acquire_entry(pt, e->expected_level,
							   root_kind, e->new_pte);
		if (rc != GL2_PT_OK) {
			for (uint32_t j = i; j > 0; j--) {
				const struct gl2_pt_batch_entry *ej = &cpu->batch_entries[j - 1U];
				uint64_t jpfn = gl2_pt_pa_to_pfn(pt, ej->table_pa);
				uint64_t *jtbl = (uint64_t *)gl2_pt_pa_to_va(pt, ej->table_pa);
				uint64_t old_p = cpu->batch_old_ptes[j - 1U];

				__atomic_store_n(&jtbl[ej->index], old_p, __ATOMIC_RELEASE);
				gl2_pt_adjust_valid_cnt(pt, jpfn,
							(ej->new_pte & GL2_PTE_VALID) != 0,
							(old_p & GL2_PTE_VALID) != 0);
				gl2_pt_release_entry(pt, ej->expected_level, ej->new_pte);
			}
			gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
			if (failed_idx_out)
				*failed_idx_out = i;
			return rc;
		}

		uint64_t *tbl = (uint64_t *)gl2_pt_pa_to_va(pt, e->table_pa);
		uint64_t old_pte = __atomic_exchange_n(&tbl[e->index], e->new_pte,
						       __ATOMIC_ACQ_REL);

		cpu->batch_old_ptes[i] = old_pte;
		gl2_pt_adjust_valid_cnt(pt, pfn,
					(old_pte & GL2_PTE_VALID) != 0,
					(e->new_pte & GL2_PTE_VALID) != 0);
	}

	/* Phase B: release all displaced old_pte references */
	for (uint32_t i = 0; i < n; i++) {
		const struct gl2_pt_batch_entry *e = &cpu->batch_entries[i];

		gl2_pt_release_entry(pt, e->expected_level, cpu->batch_old_ptes[i]);
	}

	gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
	return GL2_PT_OK;
}

/* --- Operation 0x0109: SWITCH_USER_ROOT --- */

static void gl2_pt_unpin_root(struct gl2_pt_state *pt, uint64_t root_pa)
{
	if (root_pa == 0 || !gl2_pt_pa_in_ram(pt, root_pa))
		return;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t pfn = gl2_pt_pa_to_pfn(pt, root_pa);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
		uint32_t pins = gl2_fr_aux_cnt(cur);

		if (pins == 0)
			return;
		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(pins - 1U)) << GL2_FR_AUX_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_RELEASE, __ATOMIC_RELAXED))
			return;
	}
}

int64_t gl2_pt_switch_user_root(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t root_pa, uint64_t ttbr0_meta,
				uint64_t *caller_ttbr0_slot)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if ((ttbr0_meta & ~GL2_TTBR0_META_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if ((root_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_pa_in_ram(pt, root_pa))
		return GL2_PT_ERR_FAULT;

	uint32_t asid = (uint32_t)(ttbr0_meta >> 48);

	/* Never permit the caller to select the monitor's reserved ASID */
	if (pt->mon_ttbr0 != 0) {
		if (!pt->asid_in_ttbr1 && asid == pt->boot.mon_asid)
			return GL2_PT_ERR_ACCES;
		if (pt->asid_in_ttbr1 && asid != 0 && asid == pt->boot.mon_asid)
			return GL2_PT_ERR_ACCES;
	}

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t pfn = gl2_pt_pa_to_pfn(pt, root_pa);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_PT ||
		    gl2_fr_root_kind(cur) != GL2_PT_ROOT_USER ||
		    !gl2_fr_is_root(cur) ||
		    gl2_fr_level(cur) != pt->boot.user_root_level)
			return GL2_PT_ERR_ACCES;

		uint32_t pins = gl2_fr_aux_cnt(cur);

		if ((uint64_t)pins >= GL2_FR_AUX_MAX)
			return GL2_PT_ERR_OVERFLOW;
		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(pins + 1U)) << GL2_FR_AUX_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			break;
	}

	uint64_t new_ttbr0;

	if (pt->asid_in_ttbr1) {
		new_ttbr0 = (ttbr0_meta & 1ULL) | (root_pa & GL2_PTE_OA_MASK);
		if (asid != 0 && pt->kernel_root_pa != 0) {
			uint64_t new_ttbr1 = (((uint64_t)asid) << 48) |
					     (pt->kernel_root_pa & GL2_PTE_OA_MASK);
			gl2_pt_write_ttbr1(pt, new_ttbr1);
		}
	} else {
		new_ttbr0 = (ttbr0_meta & GL2_TTBR0_META_MASK) | (root_pa & GL2_PTE_OA_MASK);
	}

	uint64_t prev_root = cpu->active_user_root_pa;

	if (caller_ttbr0_slot)
		*caller_ttbr0_slot = new_ttbr0;
	else
		gl2_pt_write_ttbr0(pt, new_ttbr0);

	cpu->active_user_root_pa = root_pa;
	gl2_pt_unpin_root(pt, prev_root);
	return GL2_PT_OK;
}

/* --- Operation 0x010A: APPROVE_EXEC --- */

static void gl2_pt_unlock_type_range(struct gl2_pt_state *pt,
				     struct gl2_pt_cpu_state *cpu,
				     uint64_t base_pfn, uint64_t count)
{
	while (count > 0) {
		count--;
		gl2_pt_unlock_type_frame(pt, base_pfn + count);
	}
	cpu->held_range_count = 0;
	cpu->held_range_pfn = 0;
}

int64_t gl2_pt_approve_exec(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t start_pa, uint64_t page_count,
			    uint64_t flags, gl2_pt_exec_scan_fn scan_fn,
			    void *scan_opaque, uint64_t *failed_idx_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (failed_idx_out)
		*failed_idx_out = 0;
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (flags != 0 || page_count == 0 || (start_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!scan_fn)
		return GL2_PT_ERR_NOSYS;
	if (!gl2_pt_pa_in_ram(pt, start_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, start_pa);

	if (page_count > pt->boot.frame_count - base_pfn)
		return GL2_PT_ERR_FAULT;

	cpu->held_range_pfn = base_pfn;
	cpu->held_range_count = 0;
	for (uint64_t i = 0; i < page_count; i++) {
		uint64_t cur = gl2_pt_lock_type_frame(pt, base_pfn + i);

		cpu->held_range_count = i + 1ULL;
		uint32_t type = gl2_fr_type(cur);

		if (type != GL2_PT_FRAME_ORDINARY) {
			gl2_pt_unlock_type_range(pt, cpu, base_pfn, i + 1ULL);
			if (failed_idx_out)
				*failed_idx_out = i;
			return (type == GL2_PT_FRAME_KERNEL_EXEC) ?
			       GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
		}
		if (gl2_fr_ref_cnt(cur) != 0) {
			gl2_pt_unlock_type_range(pt, cpu, base_pfn, i + 1ULL);
			if (failed_idx_out)
				*failed_idx_out = i;
			return GL2_PT_ERR_BUSY;
		}
	}

	gl2_pt_tlbi_all(pt);

	for (uint64_t i = 0; i < page_count; i++) {
		uint64_t pa = start_pa + (i << GL2_PT_PAGE_SHIFT);
		const void *va = gl2_pt_pa_to_va(pt, pa);
		int rc = scan_fn(pa, va, scan_opaque);

		if (rc != 0) {
			gl2_pt_unlock_type_range(pt, cpu, base_pfn, page_count);
			if (failed_idx_out)
				*failed_idx_out = i;
			return (rc < 0) ? rc : GL2_PT_ERR_ACCES;
		}
	}

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t exec_fr = gl2_fr_make(GL2_PT_FRAME_KERNEL_EXEC, 0, 0, false, 0, 0, 0);

	for (uint64_t i = 0; i < page_count; i++)
		__atomic_store_n(&frames[base_pfn + i], exec_fr, __ATOMIC_RELEASE);

	cpu->held_range_count = 0;
	cpu->held_range_pfn = 0;
	return GL2_PT_OK;
}

/* --- Operation 0x010B: PARK (secondary CPU barrier during activation) --- */

int64_t gl2_pt_park(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return GL2_PT_ERR_INVAL;
	if (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0)
		return GL2_PT_ERR_BUSY;

	uint32_t bit = 1U << cpu_id;
	uint32_t gen = __atomic_load_n(&pt->park_abort, __ATOMIC_ACQUIRE);

	__atomic_fetch_or(&pt->parked_cpu_mask, bit, __ATOMIC_RELEASE);

	while (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) == 0 &&
	       __atomic_load_n(&pt->park_abort, __ATOMIC_ACQUIRE) == gen)
		gl2_pt_cpu_relax();

	__atomic_fetch_and(&pt->parked_cpu_mask, ~bit, __ATOMIC_RELEASE);
	return (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0) ?
	       GL2_PT_OK : GL2_PT_ERR_AGAIN;
}

/* --- Abort cleanup --- */

void gl2_pt_abort_cleanup(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || !cpu)
		return;

	__atomic_fetch_and(&pt->parked_cpu_mask, ~(1U << cpu_id), __ATOMIC_RELEASE);

	if (pt->frame_table_va != 0) {
		/* Roll back an in-progress ADOPT completely (Pass 2 leaves + Pass 1 tables) */
		if (__atomic_exchange_n(&cpu->adopt_in_progress, 0U, __ATOMIC_ACQ_REL) != 0) {
			pt->frozen_path_count = 0;
			gl2_pt_adopt_rollback_leaves(pt, cpu->adopt_root_pa,
						     cpu->adopt_root_level,
						     cpu->adopt_leaves_done);
			gl2_pt_adopt_finish_tables(pt, cpu->adopt_root_pa,
						   cpu->adopt_root_level,
						   cpu->adopt_typed_count, true);
			cpu->adopt_typed_count = 0;
			cpu->adopt_leaves_done = 0;
			__atomic_fetch_add(&pt->park_abort, 1U, __ATOMIC_RELEASE);
		}

		uint64_t *frames = gl2_pt_frames(pt);

		if (cpu->held_lock_count > 0 && cpu->held_lock_count <= GL2_PT_MAX_BATCH) {
			uint64_t mask = ~((uint64_t)cpu->held_lock_bits);

			for (uint32_t i = 0; i < cpu->held_lock_count; i++) {
				if (cpu->held_pfns[i] < pt->boot.frame_count)
					__atomic_fetch_and(&frames[cpu->held_pfns[i]], mask,
							   __ATOMIC_RELEASE);
			}
		}
		cpu->held_lock_count = 0;
		cpu->held_lock_bits = 0;

		if (cpu->held_range_count > 0 &&
		    cpu->held_range_pfn < pt->boot.frame_count &&
		    cpu->held_range_count <= pt->boot.frame_count - cpu->held_range_pfn) {
			for (uint64_t i = 0; i < cpu->held_range_count; i++) {
				__atomic_fetch_and(&frames[cpu->held_range_pfn + i],
						   ~GL2_FR_TYPE_LOCK, __ATOMIC_RELEASE);
			}
		}
		cpu->held_range_count = 0;
		cpu->held_range_pfn = 0;
	}

	if (__atomic_load_n(&pt->adopt_lock, __ATOMIC_RELAXED) == cpu_id + 1U)
		gl2_pt_adopt_lock_release(pt);
}
