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

#ifdef GL2_PTMON_BLOB
#define GL2_PT_NOINLINE static __attribute__((noinline))
#else
#define GL2_PT_NOINLINE static inline
#endif

#ifndef GL2_PT_LOADER
#include "gl2_pt_dma.h"

#include "gl2_pt_insn_scan.h"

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

/*
 * Clean monitor-private state lines to Point of Coherency so MMU-off secondary
 * start and deep-sleep wake paths polling STATE in DRAM observe updates before
 * enabling the MMU.
 */
GL2_PT_NOINLINE void gl2_pt_clean_poc(const void *addr, size_t len)
{
#ifdef GL2_PT_HOST
	(void)addr;
	(void)len;
#else
	uintptr_t start = (uintptr_t)addr & ~(uintptr_t)63U;
	uintptr_t end = ((uintptr_t)addr + len + 63U) & ~(uintptr_t)63U;

	for (uintptr_t p = start; p < end; p += 64U)
		__asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
	__asm__ volatile("dsb sy" ::: "memory");
#endif
}

GL2_PT_NOINLINE void gl2_pt_clean_inval_poc(const void *addr, size_t len)
{
#ifdef GL2_PT_HOST
	(void)addr;
	(void)len;
#else
	uintptr_t start = (uintptr_t)addr & ~(uintptr_t)63U;
	uintptr_t end = ((uintptr_t)addr + len + 63U) & ~(uintptr_t)63U;

	for (uintptr_t p = start; p < end; p += 64U)
		__asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
	__asm__ volatile("dsb sy" ::: "memory");
#endif
}

GL2_PT_NOINLINE void gl2_pt_sync_exec_pou(const struct gl2_pt_state *pt,
					  const void *addr, size_t len)
{
#ifdef GL2_PT_HOST
	if (pt && pt->host_ops && pt->host_ops->sync_icache)
		pt->host_ops->sync_icache(addr, len, pt->host_opaque);
#else
	(void)pt;
	uint64_t ctr = 0;

	__asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
	uintptr_t line = (uintptr_t)4U << ((ctr >> 16) & 0xFU);
	uintptr_t start = (uintptr_t)addr & ~(line - 1U);
	uintptr_t end = (uintptr_t)addr + len;

	for (uintptr_t p = start; p < end; p += line)
		__asm__ volatile("dc cvau, %0" :: "r"(p) : "memory");
	__asm__ volatile("dsb ish\n\t"
			 "ic ialluis\n\t"
			 "dsb ish\n\t"
			 "isb\n\t"
			 ::: "memory");
#endif
}

GL2_UNITY_HELPER GL2_VCAVE(8) void gl2_pt_tlbi_all_cave(struct gl2_pt_state *pt)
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

static inline __attribute__((always_inline)) void gl2_pt_tlbi_all(struct gl2_pt_state *pt)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->tlbi_all)
		pt->host_ops->tlbi_all(pt->host_opaque);
#else
	(void)pt;
	/*
	 * Under AArch64 VHE (HCR_EL2.E2H == 1, verified on GL2 entry):
	 *   - TLBI ALLE2IS invalidates all host EL2&0 Stage-1 entries (all ASIDs)
	 *   - TLBI ALLE1IS invalidates all guest EL1&0 Stage-1+2 entries (all VMIDs)
	 * across the Inner Shareable domain, regardless of HCR_EL2.TGE.
	 */
	__asm__ volatile("dsb ish\n\t"
			 "tlbi alle2is\n\t"
			 "tlbi alle1is\n\t"
			 "dsb ish\n\t"
			 "isb\n\t"
			 ::: "memory");
#endif
}

static inline __attribute__((always_inline)) void gl2_pt_tlbi_local(struct gl2_pt_state *pt)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->tlbi_local)
		pt->host_ops->tlbi_local(pt->host_opaque);
	else if (pt->host_ops && pt->host_ops->tlbi_all)
		pt->host_ops->tlbi_all(pt->host_opaque);
#else
	(void)pt;
	/* Local EL2&0 Stage-1 invalidation for TG0/T0SZ switch (TGE-independent) */
	__asm__ volatile("dsb nsh\n\t"
			 "tlbi alle2\n\t"
			 "dsb nsh\n\t"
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

static inline void gl2_pt_write_tcr(struct gl2_pt_state *pt, uint64_t tcr)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_tcr)
		pt->host_ops->write_tcr(tcr, pt->host_opaque);
#else
	(void)pt;
	__asm__ volatile("msr tcr_el1, %0\n\tisb\n\t" :: "r"(tcr) : "memory");
#endif
}

static inline void gl2_pt_prefetch_r(const void *addr)
{
	__builtin_prefetch(addr, 0, 3);
}

static inline void gl2_pt_prefetch_w(const void *addr)
{
	__builtin_prefetch(addr, 1, 3);
}

static inline void gl2_pt_write_sctlr(struct gl2_pt_state *pt, uint64_t sctlr)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_sctlr)
		pt->host_ops->write_sctlr(sctlr, pt->host_opaque);
#else
	(void)pt;
	__asm__ volatile("msr sctlr_el1, %0\n\tisb\n\t" :: "r"(sctlr) : "memory");
#endif
}

static inline void gl2_pt_write_sctlr_nosync(struct gl2_pt_state *pt, uint64_t sctlr)
{
#ifdef GL2_PT_HOST
	gl2_pt_write_sctlr(pt, sctlr);
#else
	(void)pt;
	/* Synchronized by .Lgl2_return's final isb before GEXIT (never touches M/C/I). */
	__asm__ volatile("msr sctlr_el1, %0" :: "r"(sctlr) : "memory");
#endif
}

static inline void gl2_pt_write_mair(struct gl2_pt_state *pt, uint64_t mair)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_mair)
		pt->host_ops->write_mair(mair, pt->host_opaque);
#else
	(void)pt;
	/* Exact host baseline match; synchronized by .Lgl2_return's isb before GEXIT. */
	__asm__ volatile("msr mair_el1, %0" :: "r"(mair) : "memory");
#endif
}

static inline void gl2_pt_write_hcr(struct gl2_pt_state *pt, uint64_t hcr)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_hcr)
		pt->host_ops->write_hcr(hcr, pt->host_opaque);
#else
	(void)pt;
	/* Does not affect GL2 translation or vectors; synchronized by .Lgl2_return's isb. */
	__asm__ volatile("msr hcr_el2, %0" :: "r"(hcr) : "memory");
#endif
}

static inline bool gl2_pt_hw_probe_hcx(void)
{
#ifdef GL2_PT_HOST
	return true;
#else
	uint64_t mmfr1;

	__asm__ volatile("mrs %0, id_aa64mmfr1_el1" : "=r"(mmfr1));
	return ((mmfr1 >> 40) & 0xFULL) != 0;
#endif
}

static inline bool gl2_pt_hw_has_hcx(const struct gl2_pt_state *pt)
{
	if (pt && pt->hw_has_hcx != 0U)
		return pt->hw_has_hcx == 2U;
	return gl2_pt_hw_probe_hcx();
}

static inline void gl2_pt_write_hcrx(struct gl2_pt_state *pt, uint64_t hcrx)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_hcrx)
		pt->host_ops->write_hcrx(hcrx, pt->host_opaque);
#else
	if (gl2_pt_hw_has_hcx(pt))
		/* Does not affect GL2; synchronized by .Lgl2_return's isb before GEXIT. */
		__asm__ volatile("msr s3_4_c1_c2_2, %0" :: "r"(hcrx) : "memory");
#endif
}

static inline void gl2_pt_write_vbar(struct gl2_pt_state *pt, uint64_t vbar)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_vbar)
		pt->host_ops->write_vbar(vbar, pt->host_opaque);
#else
	(void)pt;
	/* GL2 uses VBAR_GL1 (not VBAR_EL1); synchronized by .Lgl2_return's isb before GEXIT. */
	__asm__ volatile("msr vbar_el1, %0" :: "r"(vbar) : "memory");
#endif
}

static inline void gl2_pt_write_sprr_el0(struct gl2_pt_state *pt, uint64_t val)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_sprr_el0)
		pt->host_ops->write_sprr_el0(val, pt->host_opaque);
#else
	(void)pt;
	/* Does not affect GL2; synchronized by .Lgl2_return's isb before GEXIT. */
	__asm__ volatile("msr s3_6_c15_c1_5, %0" :: "r"(val) : "memory");
#endif
}

static inline void gl2_pt_write_vttbr(struct gl2_pt_state *pt, uint64_t vttbr)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_vttbr)
		pt->host_ops->write_vttbr(vttbr, pt->host_opaque);
#else
	(void)pt;
	__asm__ volatile("msr vttbr_el2, %0\n\tisb\n\t" :: "r"(vttbr) : "memory");
#endif
}

static inline void gl2_pt_write_vttbr_nosync(struct gl2_pt_state *pt, uint64_t vttbr)
{
#ifdef GL2_PT_HOST
	gl2_pt_write_vttbr(pt, vttbr);
#else
	(void)pt;
	/* Used only when no different previous S2 root is unpinned; .Lgl2_return runs isb. */
	__asm__ volatile("msr vttbr_el2, %0" :: "r"(vttbr) : "memory");
#endif
}

static inline void gl2_pt_write_vtcr(struct gl2_pt_state *pt, uint64_t vtcr)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_vtcr)
		pt->host_ops->write_vtcr(vtcr, pt->host_opaque);
#else
	(void)pt;
	/* Synchronized by following gl2_pt_write_vttbr() or .Lgl2_return's isb before GEXIT. */
	__asm__ volatile("msr vtcr_el2, %0" :: "r"(vtcr) : "memory");
#endif
}

static inline void gl2_pt_write_pan(struct gl2_pt_state *pt, uint64_t pan)
{
#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_pan)
		pt->host_ops->write_pan(pan, pt->host_opaque);
#else
	(void)pt;
	__asm__ volatile("msr s3_0_c4_c2_3, %0\n\tisb\n\t" :: "r"(pan) : "memory");
#endif
}

static inline void
gl2_pt_temp_reg_save(struct gl2_pt_cpu_state *cpu,
		     uint32_t bit, uint64_t *slot,
		     uint64_t val)
{
	__atomic_store_n(slot, val, __ATOMIC_RELAXED);
	__atomic_signal_fence(__ATOMIC_RELEASE);
	uint32_t mask = __atomic_load_n(&cpu->temp_reg_restore_mask, __ATOMIC_RELAXED);

	__atomic_store_n(&cpu->temp_reg_restore_mask, mask | bit, __ATOMIC_RELAXED);
	__atomic_signal_fence(__ATOMIC_RELEASE);
}

static inline void
gl2_pt_temp_reg_clear(struct gl2_pt_cpu_state *cpu,
		      uint32_t bit)
{
	__atomic_signal_fence(__ATOMIC_ACQ_REL);
	uint32_t mask = __atomic_load_n(&cpu->temp_reg_restore_mask, __ATOMIC_RELAXED);

	__atomic_store_n(&cpu->temp_reg_restore_mask, mask & ~bit, __ATOMIC_RELAXED);
	__atomic_signal_fence(__ATOMIC_RELEASE);
}

static void gl2_pt_do_s2_tlbi(struct gl2_pt_state *pt,
			      struct gl2_pt_cpu_state *cpu,
			      uint64_t vttbr,
			      bool has_vtcr, uint64_t vtcr_el2,
			      uint64_t tlbi_op, uint64_t arg0, uint64_t arg1)
{
#ifdef GL2_PT_HOST
	uint64_t saved_vtcr = 0, saved_vttbr = 0, saved_hcr = 0;
	bool sw_vtcr = false, sw_vttbr = false, sw_hcr = false;

	if (has_vtcr) {
		if (pt->host_ops && pt->host_ops->read_vtcr) {
			saved_vtcr = pt->host_ops->read_vtcr(pt->host_opaque);
			if (saved_vtcr != vtcr_el2) {
				gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_VTCR,
						     &cpu->saved_vtcr, saved_vtcr);
				gl2_pt_write_vtcr(pt, vtcr_el2);
				sw_vtcr = true;
			}
		}
		if (pt->host_ops && pt->host_ops->s2_tlbi_vtcr)
			pt->host_ops->s2_tlbi_vtcr(vtcr_el2, pt->host_opaque);
	}
	if (vttbr != 0 && pt->host_ops && pt->host_ops->read_vttbr) {
		saved_vttbr = pt->host_ops->read_vttbr(pt->host_opaque);
		if (saved_vttbr != vttbr) {
			gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_VTTBR,
					     &cpu->saved_vttbr, saved_vttbr);
			gl2_pt_write_vttbr(pt, vttbr);
			sw_vttbr = true;
		}
	}
	if (pt->host_ops && pt->host_ops->read_hcr) {
		saved_hcr = pt->host_ops->read_hcr(pt->host_opaque);
		if (saved_hcr & GL2_HCR_TGE) {
			gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_HCR,
					     &cpu->saved_hcr, saved_hcr);
			gl2_pt_write_hcr(pt, saved_hcr & ~GL2_HCR_TGE);
			sw_hcr = true;
		}
	}
	if (pt->host_ops && pt->host_ops->s2_tlbi)
		pt->host_ops->s2_tlbi(vttbr, tlbi_op, arg0, arg1, pt->host_opaque);
	if (sw_hcr) {
		gl2_pt_write_hcr(pt, saved_hcr);
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_HCR);
	}
	if (sw_vttbr) {
		gl2_pt_write_vttbr(pt, saved_vttbr);
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_VTTBR);
	}
	if (sw_vtcr) {
		gl2_pt_write_vtcr(pt, saved_vtcr);
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_VTCR);
	}
#else
	uint64_t saved_vtcr = 0;
	uint64_t saved_vttbr = 0;
	uint64_t saved_hcr;

	if (has_vtcr) {
		__asm__ volatile("mrs %0, vtcr_el2" : "=r"(saved_vtcr));
		if (saved_vtcr != vtcr_el2) {
			gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_VTCR,
					     &cpu->saved_vtcr, saved_vtcr);
			__asm__ volatile("msr vtcr_el2, %0\n\tisb\n\t" :: "r"(vtcr_el2) : "memory");
		}
	}
	if (vttbr != 0) {
		__asm__ volatile("mrs %0, vttbr_el2" : "=r"(saved_vttbr));
		if (saved_vttbr != vttbr) {
			gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_VTTBR,
					     &cpu->saved_vttbr, saved_vttbr);
			__asm__ volatile("msr vttbr_el2, %0\n\tisb\n\t" :: "r"(vttbr) : "memory");
		}
	}

	/*
	 * Enter the monitor-internal TLB maintenance window (TGE=0, VM=0,
	 * TIDCP=0): never returned to EL2; saved_hcr is unconditionally
	 * restored before exit (and on synchronous abort, even in guest ctx).
	 */
	__asm__ volatile("mrs %0, hcr_el2" : "=r"(saved_hcr));
	if (saved_hcr & GL2_HCR_TGE) {
		uint64_t notge = saved_hcr & ~GL2_HCR_TGE;

		gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_HCR,
				     &cpu->saved_hcr, saved_hcr);
		__asm__ volatile("msr hcr_el2, %0\n\tisb\n\t" :: "r"(notge) : "memory");
	}

	switch (tlbi_op) {
	case GL2_PT_S2_TLBI_VMALLS12:
		__asm__ volatile("dsb ish\n\t"
				 "tlbi vmalls12e1is\n\t"
				 "dsb ish\n\t"
				 "isb\n\t"
				 ::: "memory");
		break;

	case GL2_PT_S2_TLBI_IPA:
	case GL2_PT_S2_TLBI_IPA_RANGE: {
		uint32_t count = 1U;
		uint64_t flags = arg1;

		if (tlbi_op == GL2_PT_S2_TLBI_IPA_RANGE) {
			count = (uint32_t)(arg1 & 0xFFFFFFFFULL);
			flags = arg1 >> 32;
		}
		__asm__ volatile("dsb ish" ::: "memory");
		for (uint32_t i = 0; i < count; i++) {
			uint64_t ipa = (arg0 + ((uint64_t)i << 2)) & 0xFFFFFFFFFULL;

			if (flags & GL2_PT_S2_TLBI_F_LEAF)
				__asm__ volatile("tlbi ipas2le1is, %0" :: "r"(ipa) : "memory");
			else
				__asm__ volatile("tlbi ipas2e1is, %0" :: "r"(ipa) : "memory");
		}
		__asm__ volatile("dsb ish" ::: "memory");
		if (!(flags & GL2_PT_S2_TLBI_F_SKIP_S1))
			__asm__ volatile("tlbi vmalle1is\n\tdsb ish\n\t" ::: "memory");
		__asm__ volatile("isb" ::: "memory");
		break;
	}

	case GL2_PT_S2_TLBI_IPA_NSH:
		__asm__ volatile("dsb nsh" ::: "memory");
		if (arg1 & GL2_PT_S2_TLBI_F_LEAF)
			__asm__ volatile("tlbi ipas2le1, %0" :: "r"(arg0) : "memory");
		else
			__asm__ volatile("tlbi ipas2e1, %0" :: "r"(arg0) : "memory");
		__asm__ volatile("dsb nsh" ::: "memory");
		if (!(arg1 & GL2_PT_S2_TLBI_F_SKIP_S1))
			__asm__ volatile("tlbi vmalle1\n\tdsb nsh\n\t" ::: "memory");
		__asm__ volatile("isb" ::: "memory");
		break;

	case GL2_PT_S2_TLBI_CPU_CTX:
		__asm__ volatile("tlbi vmalle1\n\t"
				 "ic iallu\n\t"
				 "dsb nsh\n\t"
				 "isb\n\t"
				 ::: "memory");
		break;

	case GL2_PT_S2_TLBI_S1E2:
		switch (arg1) {
		case GL2_PT_S1E2_TLBI_VMALLE1IS:
			__asm__ volatile("tlbi vmalle1is" ::: "memory");
			break;
		case GL2_PT_S1E2_TLBI_VAE1IS:
			__asm__ volatile("tlbi vae1is, %0" :: "r"(arg0) : "memory");
			break;
		case GL2_PT_S1E2_TLBI_VALE1IS:
			__asm__ volatile("tlbi vale1is, %0" :: "r"(arg0) : "memory");
			break;
		case GL2_PT_S1E2_TLBI_ASIDE1IS:
			__asm__ volatile("tlbi aside1is, %0" :: "r"(arg0) : "memory");
			break;
		case GL2_PT_S1E2_TLBI_VAAE1IS:
			__asm__ volatile("tlbi vaae1is, %0" :: "r"(arg0) : "memory");
			break;
		case GL2_PT_S1E2_TLBI_VAALE1IS:
			__asm__ volatile("tlbi vaale1is, %0" :: "r"(arg0) : "memory");
			break;
		case GL2_PT_S1E2_TLBI_RVAE1IS:
			__asm__ volatile("sys #0, c8, c2, #1, %0" :: "r"(arg0) : "memory");
			break;
		case GL2_PT_S1E2_TLBI_RVALE1IS:
			__asm__ volatile("sys #0, c8, c2, #5, %0" :: "r"(arg0) : "memory");
			break;
		case GL2_PT_S1E2_TLBI_RVAAE1IS:
			__asm__ volatile("sys #0, c8, c2, #3, %0" :: "r"(arg0) : "memory");
			break;
		case GL2_PT_S1E2_TLBI_RVAALE1IS:
			__asm__ volatile("sys #0, c8, c2, #7, %0" :: "r"(arg0) : "memory");
			break;
		default:
			break;
		}
		__asm__ volatile("dsb ish\n\tisb\n\t" ::: "memory");
		break;

	default:
		break;
	}

	if (saved_hcr & GL2_HCR_TGE) {
		__asm__ volatile("msr hcr_el2, %0\n\tisb\n\t" :: "r"(saved_hcr) : "memory");
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_HCR);
	}
	if (vttbr != 0 && saved_vttbr != vttbr) {
		__asm__ volatile("msr vttbr_el2, %0\n\tisb\n\t" :: "r"(saved_vttbr) : "memory");
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_VTTBR);
	}
	if (has_vtcr && saved_vtcr != vtcr_el2) {
		__asm__ volatile("msr vtcr_el2, %0\n\tisb\n\t" :: "r"(saved_vtcr) : "memory");
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_VTCR);
	}
	(void)pt;
#endif
}

static __attribute__((noinline)) GL2_LEAN_NOOUTLINE uint64_t gl2_pt_do_at_exec(struct gl2_pt_state *pt,
				  struct gl2_pt_cpu_state *cpu,
				  const struct gl2_pt_at_req *req,
				  uint64_t vttbr)
{
#ifdef GL2_PT_HOST
	uint64_t saved_vttbr = 0, saved_vtcr = 0, saved_hcr = 0, saved_pan = 0;
	bool sw_s2 = false, sw_hcr = false, sw_pan = false;
	uint64_t par = 1ULL;

	if ((req->flags & GL2_PT_AT_F_SWITCH_S2) && pt->host_ops &&
	    pt->host_ops->read_vttbr && pt->host_ops->read_vtcr) {
		saved_vttbr = pt->host_ops->read_vttbr(pt->host_opaque);
		saved_vtcr = pt->host_ops->read_vtcr(pt->host_opaque);
		gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_VTCR, &cpu->saved_vtcr, saved_vtcr);
		gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_VTTBR, &cpu->saved_vttbr, saved_vttbr);
		gl2_pt_write_vtcr(pt, req->vtcr_el2);
		gl2_pt_write_vttbr(pt, vttbr);
		sw_s2 = true;
	}
	if (pt->host_ops && pt->host_ops->read_hcr) {
		saved_hcr = pt->host_ops->read_hcr(pt->host_opaque);
		gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_HCR, &cpu->saved_hcr, saved_hcr);
		gl2_pt_write_hcr(pt, req->hcr_el2);
		sw_hcr = true;
	}
	if ((req->at_op == GL2_PT_AT_S1E1RP || req->at_op == GL2_PT_AT_S1E1WP) &&
	    pt->host_ops && pt->host_ops->read_pan) {
		uint64_t guest_pan = (req->flags & GL2_PT_AT_F_PAN) ? (1ULL << 22) : 0ULL;

		saved_pan = pt->host_ops->read_pan(pt->host_opaque);
		gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_PAN, &cpu->saved_pan, saved_pan);
		gl2_pt_write_pan(pt, guest_pan);
		sw_pan = true;
	}
	if (pt->host_ops && pt->host_ops->at_exec)
		par = pt->host_ops->at_exec(req, pt->host_opaque);
	if (sw_pan) {
		gl2_pt_write_pan(pt, saved_pan);
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_PAN);
	}
	if (sw_hcr) {
		gl2_pt_write_hcr(pt, saved_hcr);
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_HCR);
	}
	if (sw_s2) {
		gl2_pt_write_vttbr(pt, saved_vttbr);
		gl2_pt_write_vtcr(pt, saved_vtcr);
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_VTTBR | GL2_PT_RESTORE_VTCR);
	}
	return par;
#else
	uint64_t saved_vttbr = 0, saved_vtcr = 0;
	uint64_t saved_hcr;
	uint64_t par = 1ULL; /* PAR_EL1.F */

	if (req->flags & GL2_PT_AT_F_SWITCH_S2) {
		__asm__ volatile("mrs %0, vttbr_el2" : "=r"(saved_vttbr));
		__asm__ volatile("mrs %0, vtcr_el2" : "=r"(saved_vtcr));
		gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_VTCR,
				     &cpu->saved_vtcr, saved_vtcr);
		gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_VTTBR,
				     &cpu->saved_vttbr, saved_vttbr);
		__asm__ volatile("msr vtcr_el2, %0\n\tmsr vttbr_el2, %1\n\tisb\n\t"
				 :: "r"(req->vtcr_el2), "r"(vttbr) : "memory");
	}

	__asm__ volatile("mrs %0, hcr_el2" : "=r"(saved_hcr));
	gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_HCR,
			     &cpu->saved_hcr, saved_hcr);
	__asm__ volatile("msr hcr_el2, %0\n\tisb\n\t" :: "r"(req->hcr_el2) : "memory");

	if (req->at_op == GL2_PT_AT_S1E1RP || req->at_op == GL2_PT_AT_S1E1WP) {
		uint64_t saved_pan;
		uint64_t guest_pan = (req->flags & GL2_PT_AT_F_PAN) ? (1ULL << 22) : 0ULL;

		__asm__ volatile("mrs %0, s3_0_c4_c2_3" : "=r"(saved_pan));
		gl2_pt_temp_reg_save(cpu, GL2_PT_RESTORE_PAN,
				     &cpu->saved_pan, saved_pan);
		__asm__ volatile("msr s3_0_c4_c2_3, %0\n\tisb\n\t" :: "r"(guest_pan) : "memory");
		if (req->at_op == GL2_PT_AT_S1E1RP)
			__asm__ volatile("sys #0, c7, c9, #0, %0\n\tisb\n\t"
					 :: "r"(req->vaddr) : "memory");
		else
			__asm__ volatile("sys #0, c7, c9, #1, %0\n\tisb\n\t"
					 :: "r"(req->vaddr) : "memory");
		__asm__ volatile("mrs %0, par_el1" : "=r"(par));
		__asm__ volatile("msr s3_0_c4_c2_3, %0\n\tisb\n\t" :: "r"(saved_pan) : "memory");
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_PAN);
	} else {
		switch (req->at_op) {
		case GL2_PT_AT_S1E1R:
			__asm__ volatile("at s1e1r, %0\n\tisb\n\t" :: "r"(req->vaddr) : "memory");
			break;
		case GL2_PT_AT_S1E1W:
			__asm__ volatile("at s1e1w, %0\n\tisb\n\t" :: "r"(req->vaddr) : "memory");
			break;
		case GL2_PT_AT_S1E0R:
			__asm__ volatile("at s1e0r, %0\n\tisb\n\t" :: "r"(req->vaddr) : "memory");
			break;
		case GL2_PT_AT_S1E0W:
			__asm__ volatile("at s1e0w, %0\n\tisb\n\t" :: "r"(req->vaddr) : "memory");
			break;
		case GL2_PT_AT_S1E1A:
			__asm__ volatile("sys #0, c7, c9, #2, %0\n\tisb\n\t"
					 :: "r"(req->vaddr) : "memory");
			break;
		default:
			break;
		}
		__asm__ volatile("mrs %0, par_el1" : "=r"(par));
	}

	__asm__ volatile("msr hcr_el2, %0\n\tisb\n\t" :: "r"(saved_hcr) : "memory");
	gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_HCR);
	if (req->flags & GL2_PT_AT_F_SWITCH_S2) {
		__asm__ volatile("msr vttbr_el2, %0\n\tmsr vtcr_el2, %1\n\tisb\n\t"
				 :: "r"(saved_vttbr), "r"(saved_vtcr) : "memory");
		gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_VTTBR | GL2_PT_RESTORE_VTCR);
	}
	(void)pt;
	return par;
#endif
}

#endif /* !GL2_PT_LOADER */

static inline uint64_t *gl2_pt_frames(const struct gl2_pt_state *pt)
{
	return (uint64_t *)pt->frame_table_va;
}

#ifdef GL2_PTMON_UNITY
static GL2_VCAVE(14) int ftpm_is_all_zero(const uint8_t *p, size_t n);
static inline __attribute__((unused)) bool
gl2_pt_words_all_zero(const uint64_t *words, uint32_t nwords)
{
	return ftpm_is_all_zero((const uint8_t *)words, (size_t)nwords * 8U) != 0;
}
#else
static inline __attribute__((unused)) bool
gl2_pt_words_all_zero(const uint64_t *words, uint32_t nwords)
{
	for (uint32_t i = 0; i < nwords; i++) {
		if (words[i] != 0ULL)
			return false;
	}
	return true;
}
#endif

GL2_PT_NOINLINE bool gl2_pt_boot_ready(const struct gl2_pt_state *pt)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return false;
	if (pt->mode != GL2_PT_MODE_REGS && pt->mode != GL2_PT_MODE_FULL)
		return false;
	if (pt->boot.ram_size == 0 ||
	    (pt->boot.ram_base & GL2_PT_PAGE_MASK) != 0 ||
	    (pt->boot.ram_size & GL2_PT_PAGE_MASK) != 0 ||
	    pt->boot.ram_base > UINT64_MAX - pt->boot.ram_size)
		return false;
	if (pt->boot.mon_phys_va_base == 0 ||
	    (pt->boot.mon_phys_va_base & GL2_PT_PAGE_MASK) != 0)
		return false;
	if (pt->boot.mon_asid > 0xFFFFU)
		return false;
	if (pt->mode == GL2_PT_MODE_REGS)
		return pt->mon_ttbr0 != 0;
	if (pt->boot.frame_table_pa == 0 || pt->boot.frame_table_size == 0)
		return false;
	if (pt->boot.mon_ft_va_base == 0 ||
	    (pt->boot.mon_ft_va_base & GL2_PT_PAGE_MASK) != 0)
		return false;
	if (pt->boot.frame_count != (pt->boot.ram_size >> GL2_PT_PAGE_SHIFT))
		return false;
	return pt->boot.frame_table_size >= gl2_pt_frame_table_bytes(pt->boot.ram_size);
}

GL2_PT_NOINLINE bool gl2_pt_range_in_ram(const struct gl2_pt_state *pt,
					 uint64_t pa, uint64_t size)
{
	if (size == 0 || pa < pt->boot.ram_base)
		return false;
	uint64_t off = pa - pt->boot.ram_base;

	return off <= pt->boot.ram_size && size <= (pt->boot.ram_size - off);
}

GL2_PT_NOINLINE bool gl2_pt_ranges_overlap(uint64_t a_start, uint64_t a_size,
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

#ifndef GL2_PT_LOADER

static inline bool gl2_pt_is_regs_mode(const struct gl2_pt_state *pt)
{
	return pt != NULL && pt->mode == GL2_PT_MODE_REGS;
}

static inline bool gl2_pt_pa_in_ram(const struct gl2_pt_state *pt, uint64_t pa)
{
	return pa >= pt->boot.ram_base &&
	       (pa - pt->boot.ram_base) < pt->boot.ram_size;
}

#ifdef GL2_PT_HOST
bool gl2_pt_host_disable_wref_fastpath;
uint64_t gl2_pt_host_wref_reuse_hits;
#endif

static inline void gl2_pt_prefetch_pte_target(const struct gl2_pt_state *pt,
					      uint64_t pte)
{
	if (!(pte & GL2_PTE_VALID))
		return;
	uint64_t pa = pte & GL2_PTE_OA_MASK;

	if (gl2_pt_pa_in_ram(pt, pa))
		gl2_pt_prefetch_r(&((const uint64_t *)pt->frame_table_va)[gl2_pt_pa_to_pfn(pt, pa)]);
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
static inline __attribute__((always_inline)) uint8_t
gl2_pt_sprr_el_rwx(uint32_t nibble)
{
	/*
	 * 4-bit packed LUT for nibbles 0..15 (exact match to hv_sprr.c):
	 *   0:0, 1:RX(5), 2:R(4), 3:RW(6), 4:0, 5:RX(5), 6:R(4), 7:0,
	 *   8:0, 9:X(1), 10:R(4), 11:RW(6), 12:0, 13:RX(5), 14:R(4), 15:RW(6)
	 */
	return (uint8_t)((0x6450641004506450ULL >> ((nibble & 0xFU) * 4U)) & 0xFU);
}

static inline __attribute__((always_inline)) uint8_t
gl2_pt_sprr_gl_rwx(uint32_t nibble)
{
	/* 0..3:0, 4..7:RX(5), 8..11:R(4), 12..15:RW(6) */
	return (uint8_t)((0x6450U >> (nibble & 0xCU)) & 0xFU);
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
#ifdef GL2_PTMON_BLOB
static __attribute__((noinline)) struct gl2_pt_leaf_perm
#else
static inline __attribute__((always_inline)) struct gl2_pt_leaf_perm
#endif
gl2_pt_decode_leaf_perm(const struct gl2_pt_state *pt, uint64_t pte)
{
	struct gl2_pt_leaf_perm p;
	uint32_t slot = gl2_pt_sprr_slot(pte);
	uint32_t nib_el1 = (uint32_t)((pt->sprr_perm_el1 >> (slot * 4U)) & 0xFU);

	p.k_rwx = gl2_pt_sprr_el_rwx(nib_el1);
	p.g_rwx = gl2_pt_sprr_gl_rwx(nib_el1);
	p.user_slot = (pte & GL2_PTE_AP_EL0) ? 1U : 0U;
	p.dbm = (pte & GL2_PTE_DBM) ? 1U : 0U;
	p.writable = ((p.k_rwx & GL2_SPRR_W) || (p.g_rwx & GL2_SPRR_W) ||
		      p.user_slot || p.dbm) ? 1U : 0U;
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

#ifdef GL2_PTMON_BLOB
static __attribute__((noinline)) void
#else
static inline void
#endif
gl2_pt_adopt_lock_acquire(struct gl2_pt_state *pt, uint32_t cpu_id)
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

#ifdef GL2_PTMON_BLOB
static GL2_VCAVE(3) void
#else
static inline void
#endif
gl2_pt_adopt_lock_release(struct gl2_pt_state *pt)
{
	__atomic_store_n(&pt->adopt_lock, 0U, __ATOMIC_RELEASE);
}

#ifdef GL2_PTMON_BLOB
static __attribute__((noinline)) int
#else
static inline __attribute__((always_inline)) int
#endif
gl2_pt_lock_pt_frame(struct gl2_pt_state *pt, uint64_t pfn, uint64_t *fr_out)
{
	uint64_t *frames = gl2_pt_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (cur & (GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK)) {
			gl2_pt_cpu_relax();
			continue;
		}
		uint32_t type = gl2_fr_type(cur);

		if (!gl2_fr_is_pt_type(type) || gl2_fr_is_frozen(cur))
			return GL2_PT_ERR_ACCES;
		if (type == GL2_PT_FRAME_USER_64K_PT && (cur & GL2_FR_64K_TAIL))
			return GL2_PT_ERR_INVAL;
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

static inline __attribute__((always_inline)) void gl2_pt_seq_cst_fence(uint64_t dep)
{
#ifdef GL2_PT_HOST
	(void)dep;
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
#else
	__asm__ volatile("dmb ish" :: "r"(dep) : "memory");
#endif
}

static inline __attribute__((always_inline)) uint64_t gl2_pt_lock_type_frame(struct gl2_pt_state *pt, uint64_t pfn)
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

#ifdef GL2_PTMON_BLOB
static __attribute__((noinline)) void
#else
static inline void
#endif
gl2_pt_unlock_type_frame(struct gl2_pt_state *pt, uint64_t pfn)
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
		uint32_t type = gl2_fr_type(cur);

		if (!gl2_fr_is_pt_type(type))
			return (type == GL2_PT_FRAME_MONITOR) ?
			       GL2_PT_ERR_ACCES : GL2_PT_ERR_INVAL;
		if (type == GL2_PT_FRAME_USER_64K_PT && (cur & GL2_FR_64K_TAIL))
			return GL2_PT_ERR_INVAL;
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

/*
 * Atomically apply a signed valid_cnt delta (bits [47:36]) and clear
 * GL2_FR_PT_LOCK (bit 4) on pfn in a single LSE ldaddl when valid_pfn == pfn
 * (all 16K/S2/4K tables). Bit 4 is guaranteed 1 under the lock and valid_cnt
 * stays within [0, 2048], so two's-complement addition is exact without
 * carrying or borrowing across any adjacent field boundary.
 */
static inline void gl2_pt_unlock_pt_frame_with_valid(struct gl2_pt_state *pt,
						     uint64_t pfn,
						     uint64_t valid_pfn,
						     int32_t valid_delta)
{
	uint64_t *frames = gl2_pt_frames(pt);

	if (valid_pfn == pfn) {
		uint64_t delta_bits = (uint64_t)(int64_t)valid_delta << GL2_FR_VALID_SHIFT;

		__atomic_fetch_add(&frames[pfn], delta_bits - GL2_FR_PT_LOCK,
				   __ATOMIC_RELEASE);
		return;
	}
	if (valid_delta != 0) {
		uint64_t delta_bits = (uint64_t)(int64_t)valid_delta << GL2_FR_VALID_SHIFT;

		__atomic_fetch_add(&frames[valid_pfn], delta_bits, __ATOMIC_RELAXED);
	}
	__atomic_fetch_and(&frames[pfn], ~GL2_FR_PT_LOCK, __ATOMIC_RELEASE);
}

static __attribute__((noinline)) GL2_LEAN_NOOUTLINE void gl2_pt_release_frame_ref(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_pt_frames(pt);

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

/*
 * Roll back an executable leaf reference acquired during ADOPT: decrements
 * x_map_cnt and reverts KERNEL_EXEC -> ORDINARY once the last adopted exec
 * reference drops to 0 (safe because no pre-existing KERNEL_EXEC frames exist
 * before ADOPT completes).
 */
static void gl2_pt_adopt_release_exec_frame(struct gl2_pt_state *pt, uint64_t pfn)
{
	uint64_t *frames = gl2_pt_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);

		if (gl2_fr_type(cur) != GL2_PT_FRAME_KERNEL_EXEC)
			return;
		uint64_t ref = gl2_fr_ref_cnt(cur);

		if (ref == 0)
			return;
		uint64_t next = (ref == 1ULL) ?
				gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 0, 0, 0) :
				gl2_fr_with_ref_cnt(cur, ref - 1ULL);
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

/* Internal detail returned by ADOPT leaf/window validators on refusal */
struct gl2_pt_adopt_fail_info {
	uint64_t frame_pa;
	uint64_t fail_va;
	uint64_t frame_idx;
	uint64_t pte;
	uint32_t insn_off;
	uint32_t rule_id;
	uint32_t insn;
	uint32_t reason;
	uint32_t level;
};

static inline void gl2_pt_adopt_fail_reset(struct gl2_pt_adopt_fail_info *f)
{
	f->frame_pa = 0;
	f->fail_va = 0;
	f->frame_idx = 0;
	f->pte = 0;
	f->insn_off = 0;
	f->rule_id = 0;
	f->insn = 0;
	f->reason = 0;
	f->level = 0;
}

static inline uint64_t gl2_pt_kern_va_base(uint32_t root_level)
{
	static const uint8_t top_bits[4] = { 48U, 47U, 36U, 25U };

	return ~((1ULL << top_bits[root_level & 3U]) - 1ULL);
}

static __attribute__((noinline)) void gl2_pt_record_adopt_fail(struct gl2_pt_state *pt, int64_t err,
				     uint64_t fail_pa, uint64_t fail_va,
				     uint64_t pte, uint32_t rule_id,
				     uint32_t insn, uint32_t reason,
				     uint32_t level)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return;

	uint64_t next_seq = __atomic_load_n(&pt->adopt_fail.seq, __ATOMIC_RELAXED) + 1ULL;

	__atomic_store_n(&pt->adopt_fail.err, err, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->adopt_fail.fail_pa, fail_pa, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->adopt_fail.fail_va, fail_va, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->adopt_fail.pte, pte, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->adopt_fail.rule_id, rule_id, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->adopt_fail.insn, insn, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->adopt_fail.reason, reason, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->adopt_fail.level, level, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->adopt_fail.reserved, 0ULL, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->adopt_fail.seq, next_seq, __ATOMIC_RELEASE);
}

GL2_UNITY_HELPER void gl2_pt_record_adopt_precond_fail(struct gl2_pt_state *pt, int64_t err,
				      uint64_t root_pa)
{
	gl2_pt_record_adopt_fail(pt, err, root_pa, 0ULL, 0ULL, 0U, 0U,
				 GL2_PT_ADOPT_REASON_PRECOND, GL2_PT_ADOPT_LEVEL_NA);
}

GL2_UNITY_HELPER __attribute__((noinline)) void
gl2_pt_diag_sync_adopt(const struct gl2_pt_state *pt, struct gl2_pt_diag_view *diag)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC ||
	    !diag || diag->magic != GL2_PT_DIAG_MAGIC)
		return;

	uint64_t seq = __atomic_load_n(&pt->adopt_fail.seq, __ATOMIC_ACQUIRE);

#ifdef GL2_PTMON_UNITY
	memcpy(&diag->adopt_fail.err, &pt->adopt_fail.err,
	       sizeof(diag->adopt_fail) - offsetof(struct gl2_pt_adopt_diag, err));
	diag->adopt_fail.reserved = 0ULL;
#else
	__atomic_store_n(&diag->adopt_fail.err,
			 __atomic_load_n(&pt->adopt_fail.err, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&diag->adopt_fail.fail_pa,
			 __atomic_load_n(&pt->adopt_fail.fail_pa, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&diag->adopt_fail.fail_va,
			 __atomic_load_n(&pt->adopt_fail.fail_va, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&diag->adopt_fail.pte,
			 __atomic_load_n(&pt->adopt_fail.pte, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&diag->adopt_fail.rule_id,
			 __atomic_load_n(&pt->adopt_fail.rule_id, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&diag->adopt_fail.insn,
			 __atomic_load_n(&pt->adopt_fail.insn, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&diag->adopt_fail.reason,
			 __atomic_load_n(&pt->adopt_fail.reason, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&diag->adopt_fail.level,
			 __atomic_load_n(&pt->adopt_fail.level, __ATOMIC_RELAXED),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&diag->adopt_fail.reserved, 0ULL, __ATOMIC_RELAXED);
#endif
	__atomic_store_n(&diag->adopt_fail.seq, seq, __ATOMIC_RELEASE);
	gl2_pt_diag_sync_uat_scan(pt, diag);
}

static int gl2_pt_acquire_single_leaf_frame(struct gl2_pt_state *pt, uint64_t pfn,
					    const struct gl2_pt_leaf_perm *perm,
					    uint32_t root_kind, bool in_adopt,
					    uint64_t adopt_flags,
					    struct gl2_pt_adopt_fail_info *fail_out)
{
	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t pa = pt->boot.ram_base + (pfn << GL2_PT_PAGE_SHIFT);
	bool allow_mon_gl = in_adopt &&
			    (adopt_flags & GL2_PT_ADOPT_ALLOW_MONITOR_GL) &&
			    root_kind == GL2_PT_ROOT_KERNEL &&
			    !(perm->k_rwx & GL2_SPRR_W) &&
			    !perm->user_slot && !perm->dbm &&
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
			if (perm->writable || perm->k_exec || (perm->g_rwx & GL2_SPRR_X)) {
				if (fail_out) {
					fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
					fail_out->frame_pa = pa;
				}
				return GL2_PT_ERR_ACCES;
			}
			return GL2_PT_OK;
		}

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}

		switch (type) {
		case GL2_PT_FRAME_MONITOR:
			if (allow_mon_gl)
				return GL2_PT_OK;
			if (fail_out) {
				fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
				fail_out->frame_pa = pa;
			}
			return GL2_PT_ERR_ACCES;

		case GL2_PT_FRAME_PT:
		case GL2_PT_FRAME_S2_PT:
		case GL2_PT_FRAME_USER_4K_PT:
		case GL2_PT_FRAME_USER_64K_PT:
		case GL2_PT_FRAME_DART_PT:
		case GL2_PT_FRAME_GPU_UAT_PT:
		case GL2_PT_FRAME_NVMMU_TCB:
			if (perm->writable || perm->k_exec || (perm->g_rwx & GL2_SPRR_X)) {
				if (fail_out) {
					fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
					fail_out->frame_pa = pa;
				}
				return GL2_PT_ERR_ACCES;
			}
			return GL2_PT_OK;

		case GL2_PT_FRAME_KERNEL_EXEC:
			if (perm->writable) {
				if (fail_out) {
					fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
					fail_out->frame_pa = pa;
				}
				return GL2_PT_ERR_ACCES;
			}
			if (!perm->k_exec)
				return GL2_PT_OK;
			break;

		case GL2_PT_FRAME_ORDINARY:
			if (in_adopt && root_kind == GL2_PT_ROOT_KERNEL &&
			    perm->k_exec && !perm->writable) {
				if (gl2_fr_ref_cnt(cur) != 0 ||
				    gl2_pt_dma_is_gpu_fw_mem(pt, pa, GL2_PT_PAGE_SIZE)) {
					if (fail_out) {
						fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
						fail_out->frame_pa = pa;
					}
					return GL2_PT_ERR_ACCES;
				}
				struct gl2_pt_insn_hit hit;
				const uint32_t *words = (const uint32_t *)gl2_pt_pa_to_va(pt, pa);

				if (gl2_pt_insn_scan_words(words, GL2_PT_PAGE_SIZE / 4U,
							   GL2_PT_INSN_RULE_FORBID, NULL, &hit)) {
					if (fail_out) {
						fail_out->reason = GL2_PT_ADOPT_REASON_FORBID_INSN;
						fail_out->frame_pa = pa;
						fail_out->insn_off = (uint32_t)hit.offset;
						fail_out->rule_id = hit.rule_id;
						fail_out->insn = hit.insn;
					}
					return GL2_PT_ERR_ACCES;
				}
				uint64_t exec_fr = gl2_fr_make(GL2_PT_FRAME_KERNEL_EXEC,
							       0, 0, false, 1U, 0, 0);
				if (__atomic_compare_exchange_n(&frames[pfn], &cur, exec_fr,
								false, __ATOMIC_ACQ_REL,
								__ATOMIC_RELAXED))
					return GL2_PT_OK;
				continue;
			}
			if (perm->k_exec || (perm->g_rwx & GL2_SPRR_X)) {
				if (fail_out) {
					fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
					fail_out->frame_pa = pa;
				}
				return GL2_PT_ERR_ACCES;
			}
			if (!perm->writable)
				return GL2_PT_OK;
			break;

		default:
			if (fail_out) {
				fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
				fail_out->frame_pa = pa;
			}
			return GL2_PT_ERR_ACCES;
		}

		uint64_t ref = gl2_fr_ref_cnt(cur);

		if (ref >= gl2_fr_ref_max(type)) {
			if (fail_out) {
				fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
				fail_out->frame_pa = pa;
			}
			return GL2_PT_ERR_OVERFLOW;
		}
		uint64_t next = gl2_fr_with_ref_cnt(cur, ref + 1ULL);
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

static __attribute__((noinline)) GL2_LEAN_NOOUTLINE int gl2_pt_decode_leaf_geom(uint32_t table_type, uint32_t level,
				   uint64_t pte, uint64_t *pa_out,
				   uint64_t *size_out, uint64_t *nframes_out)
{
	if (pte & GL2_PTE_HIGH_OA_MASK)
		return GL2_PT_ERR_INVAL;
	if (pte & GL2_PTE_CONT)
		return GL2_PT_ERR_INVAL;

	if (table_type == GL2_PT_FRAME_USER_4K_PT) {
		if (level == 3U) {
			if (!(pte & GL2_PTE_TYPE_TABLE_PAGE))
				return GL2_PT_ERR_INVAL;
			/* 4 KiB leaf maps 4 KiB inside its containing 16 KiB frame */
			uint64_t oa = pte & GL2_PTE_4K_OA_MASK;
			*pa_out = oa & ~GL2_PT_PAGE_MASK;
			*size_out = GL2_PT_PAGE_SIZE;
			*nframes_out = 1ULL;
			return GL2_PT_OK;
		}
		if (level == 2U) {
			if (pte & GL2_PTE_TYPE_TABLE_PAGE)
				return GL2_PT_ERR_INVAL;
			if (pte & GL2_PTE_4K_L2_BLOCK_LOW_OA)
				return GL2_PT_ERR_INVAL;
			*pa_out = pte & GL2_PTE_4K_L2_BLOCK_OA_MASK;
			*size_out = GL2_PT_4K_L2_BLOCK_SIZE;
			*nframes_out = GL2_PT_4K_L2_BLOCK_PAGES;
			return GL2_PT_OK;
		}
		/* 4 KiB L1 1 GiB blocks (65536 frames) refused to bound non-preemptible latency */
		return GL2_PT_ERR_INVAL;
	}

	if (table_type == GL2_PT_FRAME_USER_64K_PT) {
		if (level == 3U) {
			if (!(pte & GL2_PTE_TYPE_TABLE_PAGE))
				return GL2_PT_ERR_INVAL;
			if (pte & GL2_PTE_64K_LOW_OA)
				return GL2_PT_ERR_INVAL;
			*pa_out = pte & GL2_PTE_64K_OA_MASK;
			*size_out = GL2_PT_64K_SIZE;
			*nframes_out = GL2_PT_64K_FRAMES;
			return GL2_PT_OK;
		}
		if (level == 2U) {
			if (pte & GL2_PTE_TYPE_TABLE_PAGE)
				return GL2_PT_ERR_INVAL;
			if (pte & GL2_PTE_64K_L2_BLOCK_LOW_OA)
				return GL2_PT_ERR_INVAL;
			*pa_out = pte & GL2_PTE_64K_L2_BLOCK_OA_MASK;
			*size_out = GL2_PT_64K_L2_BLOCK_SIZE;
			*nframes_out = GL2_PT_64K_L2_BLOCK_PAGES;
			return GL2_PT_OK;
		}
		return GL2_PT_ERR_INVAL;
	}

	/* Standard 16 KiB Stage-1 PT */
	if (level == 3U) {
		if (!(pte & GL2_PTE_TYPE_TABLE_PAGE))
			return GL2_PT_ERR_INVAL;
		*pa_out = pte & GL2_PTE_OA_MASK;
		*size_out = GL2_PT_PAGE_SIZE;
		*nframes_out = 1ULL;
		return GL2_PT_OK;
	}
	if (level == 2U) {
		if (pte & GL2_PTE_TYPE_TABLE_PAGE)
			return GL2_PT_ERR_INVAL;
		if (pte & GL2_PTE_L2_BLOCK_LOW_OA)
			return GL2_PT_ERR_INVAL;
		*pa_out = pte & GL2_PTE_L2_BLOCK_OA_MASK;
		*size_out = GL2_PT_L2_BLOCK_SIZE;
		*nframes_out = GL2_PT_L2_BLOCK_PAGES;
		return GL2_PT_OK;
	}
	return GL2_PT_ERR_INVAL;
}

static int gl2_pt_validate_and_acquire_leaf_gran(struct gl2_pt_state *pt,
						 uint32_t table_type,
						 uint32_t level, uint32_t root_kind,
						 uint64_t pte, bool in_adopt,
						 uint64_t adopt_flags,
						 struct gl2_pt_adopt_fail_info *fail_out)
{
	uint64_t pa, size, nframes;
	int rc = gl2_pt_decode_leaf_geom(table_type, level, pte, &pa, &size, &nframes);

	if (rc != GL2_PT_OK) {
		if (fail_out) {
			fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_GEOM;
			fail_out->frame_pa = pte & GL2_PTE_OA_MASK;
		}
		return rc;
	}

	struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, pte);

	/* W^X: never writable and kernel-executable simultaneously */
	if (perm.k_exec && perm.writable) {
		if (fail_out) {
			fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_WX;
			fail_out->frame_pa = pa;
		}
		return GL2_PT_ERR_ACCES;
	}

	if (gl2_pt_range_in_ram(pt, pa, size)) {
		uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, pa);

		if (nframes == 1ULL) {
			return gl2_pt_acquire_single_leaf_frame(pt, base_pfn, &perm,
								root_kind, in_adopt,
								adopt_flags, fail_out);
		}

		/* Multi-frame leaf (64 KiB page or L2 block): fast pre-check + atomic acquire */
		uint64_t *frames = gl2_pt_frames(pt);
		bool allow_mon_gl = in_adopt &&
				    (adopt_flags & GL2_PT_ADOPT_ALLOW_MONITOR_GL) &&
				    root_kind == GL2_PT_ROOT_KERNEL &&
				    perm.k_rwx == 0 &&
				    !perm.user_slot && !perm.dbm;

		for (uint64_t i = 0; i < nframes; i++) {
			uint64_t cur = __atomic_load_n(&frames[base_pfn + i], __ATOMIC_ACQUIRE);
			uint32_t type = gl2_fr_type(cur);
			bool bad = false;

			if (type == GL2_PT_FRAME_MONITOR && !allow_mon_gl)
				bad = true;
			else if ((gl2_fr_is_pt_type(type) || gl2_fr_is_dma_reserved_type(type)) &&
				 (perm.writable || perm.k_exec || (perm.g_rwx & GL2_SPRR_X)))
				bad = true;
			else if (type == GL2_PT_FRAME_KERNEL_EXEC && perm.writable)
				bad = true;
			else if (type == GL2_PT_FRAME_ORDINARY) {
				if (perm.k_exec) {
					if (!in_adopt || root_kind != GL2_PT_ROOT_KERNEL ||
					    perm.writable || gl2_fr_ref_cnt(cur) != 0)
						bad = true;
				} else if (perm.g_rwx & GL2_SPRR_X) {
					bad = true;
				}
			}
			if (bad) {
				if (fail_out) {
					fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
					fail_out->frame_pa = pa + (i << GL2_PT_PAGE_SHIFT);
					fail_out->frame_idx = i;
				}
				return GL2_PT_ERR_ACCES;
			}
		}

		for (uint64_t i = 0; i < nframes; i++) {
			rc = gl2_pt_acquire_single_leaf_frame(pt, base_pfn + i, &perm,
							      root_kind, in_adopt,
							      adopt_flags, fail_out);
			if (rc != GL2_PT_OK) {
				if (fail_out)
					fail_out->frame_idx = i;
				for (uint64_t j = 0; j < i; j++) {
					uint64_t cur = __atomic_load_n(&frames[base_pfn + j],
								       __ATOMIC_RELAXED);
					uint32_t ctype = gl2_fr_type(cur);

					if (gl2_pt_leaf_frame_holds_ref(ctype, &perm)) {
						if (in_adopt && ctype == GL2_PT_FRAME_KERNEL_EXEC &&
						    perm.k_exec)
							gl2_pt_adopt_release_exec_frame(pt, base_pfn + j);
						else
							gl2_pt_release_frame_ref(pt, base_pfn + j);
					}
				}
				return rc;
			}
		}
		return GL2_PT_OK;
	}

	if (gl2_pt_ranges_overlap(pa, size, pt->boot.ram_base, pt->boot.ram_size)) {
		if (fail_out) {
			fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_GEOM;
			fail_out->frame_pa = pa;
		}
		return GL2_PT_ERR_INVAL;
	}

	if (gl2_pt_ranges_overlap(pa, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_pt_ranges_overlap(pa, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_pt_ranges_overlap(pa, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size)) {
		if (fail_out) {
			fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
			fail_out->frame_pa = pa;
		}
		return GL2_PT_ERR_ACCES;
	}
	if (perm.k_exec || (perm.g_rwx & GL2_SPRR_X)) {
		if (fail_out) {
			fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
			fail_out->frame_pa = pa;
		}
		return GL2_PT_ERR_ACCES;
	}
	if ((perm.writable && gl2_pt_dma_mmio_overlaps(pt, pa, size)) ||
	    gl2_pt_dma_sep_mbox_overlaps(pt, pa, size)) {
		if (fail_out) {
			fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
			fail_out->frame_pa = pa;
		}
		return GL2_PT_ERR_ACCES;
	}
	if (pt->boot.hmac_mmio_pa &&
	    gl2_pt_ranges_overlap(pa, size, pt->boot.hmac_mmio_pa, GL2_PT_PAGE_SIZE)) {
		if (fail_out) {
			fail_out->reason = GL2_PT_ADOPT_REASON_LEAF_FRAME;
			fail_out->frame_pa = pa;
		}
		return GL2_PT_ERR_ACCES;
	}

	return GL2_PT_OK;
}

static int gl2_pt_validate_and_acquire_leaf(struct gl2_pt_state *pt,
					    uint32_t level, uint32_t root_kind,
					    uint64_t pte, bool in_adopt,
					    uint64_t adopt_flags,
					    struct gl2_pt_adopt_fail_info *fail_out)
{
	return gl2_pt_validate_and_acquire_leaf_gran(pt, GL2_PT_FRAME_PT, level, root_kind,
						     pte, in_adopt, adopt_flags, fail_out);
}

static void gl2_pt_release_leaf_gran(struct gl2_pt_state *pt, uint32_t table_type,
				     uint32_t level, uint64_t pte)
{
	uint64_t pa, size, nframes;

	if (!(pte & GL2_PTE_VALID))
		return;
	if (gl2_pt_decode_leaf_geom(table_type, level, pte, &pa, &size, &nframes) != GL2_PT_OK)
		return;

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

static void gl2_pt_adopt_release_leaf(struct gl2_pt_state *pt, uint32_t level, uint64_t pte)
{
	uint64_t pa, size, nframes;

	if (!(pte & GL2_PTE_VALID))
		return;
	if (gl2_pt_decode_leaf_geom(GL2_PT_FRAME_PT, level, pte, &pa, &size, &nframes) != GL2_PT_OK)
		return;
	if (!gl2_pt_range_in_ram(pt, pa, size))
		return;

	struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, pte);

	if (!perm.writable && !perm.k_exec)
		return;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, pa);

	for (uint64_t i = 0; i < nframes; i++) {
		uint64_t cur = __atomic_load_n(&frames[base_pfn + i], __ATOMIC_RELAXED);
		uint32_t ctype = gl2_fr_type(cur);

		if (ctype == GL2_PT_FRAME_KERNEL_EXEC && perm.k_exec)
			gl2_pt_adopt_release_exec_frame(pt, base_pfn + i);
		else if (gl2_pt_leaf_frame_holds_ref(ctype, &perm))
			gl2_pt_release_frame_ref(pt, base_pfn + i);
	}
}

/* --- Stage-2 leaf validation + refcount acquire/release --- */

static int gl2_pt_s2_acquire_single_leaf_frame(struct gl2_pt_state *pt, uint64_t pfn,
					       bool s2_writable)
{
	uint64_t *frames = gl2_pt_frames(pt);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}

		uint32_t type = gl2_fr_type(cur);

		switch (type) {
		case GL2_PT_FRAME_MONITOR:
			/* Monitor frames are never mappable in Stage-2 (not even read-only) */
			return GL2_PT_ERR_ACCES;

		case GL2_PT_FRAME_PT:
		case GL2_PT_FRAME_S2_PT:
		case GL2_PT_FRAME_USER_4K_PT:
		case GL2_PT_FRAME_USER_64K_PT:
		case GL2_PT_FRAME_DART_PT:
		case GL2_PT_FRAME_GPU_UAT_PT:
		case GL2_PT_FRAME_NVMMU_TCB:
		case GL2_PT_FRAME_KERNEL_EXEC:
			if (s2_writable)
				return GL2_PT_ERR_ACCES;
			return GL2_PT_OK;

		case GL2_PT_FRAME_ORDINARY:
			if (gl2_fr_is_frozen(cur) && s2_writable)
				return GL2_PT_ERR_ACCES;
			if (!s2_writable)
				return GL2_PT_OK;
			break;

		default:
			return GL2_PT_ERR_ACCES;
		}

		uint64_t ref = gl2_fr_ref_cnt(cur);

		if (ref >= gl2_fr_ref_max(type))
			return GL2_PT_ERR_OVERFLOW;
		uint64_t next = gl2_fr_with_ref_cnt(cur, ref + 1ULL);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static int gl2_pt_s2_validate_and_acquire_leaf(struct gl2_pt_state *pt,
					       uint32_t level, uint64_t pte)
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

	/* Stage-2 write permission is S2AP[2] (bit 7) or DBM (bit 51); XN has no host meaning */
	bool s2_writable = (pte & (GL2_S2PTE_WRITE | GL2_PTE_DBM)) != 0;

	if (gl2_pt_range_in_ram(pt, pa, size)) {
		uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, pa);

		if (nframes == 1ULL)
			return gl2_pt_s2_acquire_single_leaf_frame(pt, base_pfn, s2_writable);

		uint64_t *frames = gl2_pt_frames(pt);

		for (uint64_t i = 0; i < nframes; i++) {
			uint64_t cur = __atomic_load_n(&frames[base_pfn + i], __ATOMIC_ACQUIRE);
			uint32_t type = gl2_fr_type(cur);

			if (type == GL2_PT_FRAME_MONITOR)
				return GL2_PT_ERR_ACCES;
			if (s2_writable &&
			    (gl2_fr_is_pt_type(type) || gl2_fr_is_dma_reserved_type(type) ||
			     type == GL2_PT_FRAME_KERNEL_EXEC || gl2_fr_is_frozen(cur)))
				return GL2_PT_ERR_ACCES;
		}

		for (uint64_t i = 0; i < nframes; i++) {
			int rc = gl2_pt_s2_acquire_single_leaf_frame(pt, base_pfn + i, s2_writable);

			if (rc != GL2_PT_OK) {
				if (s2_writable) {
					for (uint64_t j = 0; j < i; j++) {
						uint64_t cur = __atomic_load_n(&frames[base_pfn + j],
									       __ATOMIC_RELAXED);
						if (gl2_fr_type(cur) == GL2_PT_FRAME_ORDINARY)
							gl2_pt_release_frame_ref(pt, base_pfn + j);
					}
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
	    gl2_pt_ranges_overlap(pa, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size) ||
	    (pt->boot.hmac_mmio_pa &&
	     gl2_pt_ranges_overlap(pa, size, pt->boot.hmac_mmio_pa, GL2_PT_PAGE_SIZE)) ||
	    gl2_pt_dma_mmio_overlaps(pt, pa, size))
		return GL2_PT_ERR_ACCES;

	return GL2_PT_OK;
}

static void gl2_pt_s2_release_leaf(struct gl2_pt_state *pt, uint32_t level, uint64_t pte)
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
	if (!(pte & (GL2_S2PTE_WRITE | GL2_PTE_DBM)))
		return;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, pa);

	for (uint64_t i = 0; i < nframes; i++) {
		uint64_t cur = __atomic_load_n(&frames[base_pfn + i], __ATOMIC_RELAXED);

		if (gl2_fr_type(cur) == GL2_PT_FRAME_ORDINARY)
			gl2_pt_release_frame_ref(pt, base_pfn + i);
	}
}

static int gl2_pt_validate_and_acquire_table(struct gl2_pt_state *pt,
					     uint32_t table_type,
					     uint32_t parent_level,
					     uint32_t parent_root_kind,
					     uint64_t pte)
{
	if (pte & GL2_PTE_HIGH_OA_MASK)
		return GL2_PT_ERR_INVAL;
	/* Reject Stage-1 hierarchical table attrs and Stage-2 RES0 [63:59] */
	if (pte & GL2_PTE_TABLE_ATTR_MASK)
		return GL2_PT_ERR_INVAL;

	uint64_t child_pa;
	uint32_t child_sub = 0;

	if (table_type == GL2_PT_FRAME_USER_4K_PT) {
		child_pa = pte & GL2_PTE_4K_OA_MASK;
		child_sub = (uint32_t)((child_pa >> GL2_PT_4K_SHIFT) & 3U);
	} else if (table_type == GL2_PT_FRAME_USER_64K_PT) {
		if (pte & GL2_PTE_64K_LOW_OA)
			return GL2_PT_ERR_INVAL;
		child_pa = pte & GL2_PTE_64K_OA_MASK;
	} else {
		child_pa = pte & GL2_PTE_OA_MASK;
	}

	uint64_t child_frame_pa = child_pa & ~GL2_PT_PAGE_MASK;

	if (!gl2_pt_pa_in_ram(pt, child_frame_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t child_pfn = gl2_pt_pa_to_pfn(pt, child_frame_pa);
	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t ref_max = gl2_fr_ref_max(table_type);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[child_pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != table_type)
			return GL2_PT_ERR_ACCES;

		if (table_type == GL2_PT_FRAME_USER_4K_PT) {
			if (!gl2_fr_4k_sub_is_typed(cur, child_sub) ||
			    gl2_fr_4k_sub_level(cur, child_sub) != parent_level + 1U)
				return GL2_PT_ERR_ACCES;
		} else {
			if (table_type == GL2_PT_FRAME_USER_64K_PT && (cur & GL2_FR_64K_TAIL))
				return GL2_PT_ERR_ACCES;
			if (gl2_fr_level(cur) != parent_level + 1U)
				return GL2_PT_ERR_ACCES;
			if (table_type == GL2_PT_FRAME_PT &&
			    gl2_fr_root_kind(cur) != parent_root_kind)
				return GL2_PT_ERR_ACCES;
		}

		uint64_t ref = gl2_fr_ref_cnt(cur);

		if (ref >= ref_max)
			return GL2_PT_ERR_OVERFLOW;
		uint64_t next = gl2_fr_with_ref_cnt(cur, ref + 1ULL);
		if (__atomic_compare_exchange_n(&frames[child_pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static int gl2_pt_validate_and_acquire_entry(struct gl2_pt_state *pt,
					     uint32_t table_type,
					     uint32_t level, uint32_t root_kind,
					     uint64_t pte)
{
	if (!(pte & GL2_PTE_VALID))
		return GL2_PT_OK;

	if (level < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE))
		return gl2_pt_validate_and_acquire_table(pt, table_type, level, root_kind, pte);

	if (table_type == GL2_PT_FRAME_S2_PT)
		return gl2_pt_s2_validate_and_acquire_leaf(pt, level, pte);

	return gl2_pt_validate_and_acquire_leaf_gran(pt, table_type, level, root_kind,
						     pte, false, 0ULL, NULL);
}

static void gl2_pt_release_entry(struct gl2_pt_state *pt, uint32_t table_type,
				 uint32_t level, uint64_t pte)
{
	if (!(pte & GL2_PTE_VALID))
		return;

	if (level < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
		uint64_t child_pa;

		if (table_type == GL2_PT_FRAME_USER_4K_PT)
			child_pa = pte & GL2_PTE_4K_OA_MASK;
		else if (table_type == GL2_PT_FRAME_USER_64K_PT)
			child_pa = pte & GL2_PTE_64K_OA_MASK;
		else
			child_pa = pte & GL2_PTE_OA_MASK;

		uint64_t frame_pa = child_pa & ~GL2_PT_PAGE_MASK;

		if (gl2_pt_pa_in_ram(pt, frame_pa))
			gl2_pt_release_frame_ref(pt, gl2_pt_pa_to_pfn(pt, frame_pa));
		return;
	}

	if (table_type == GL2_PT_FRAME_S2_PT) {
		gl2_pt_s2_release_leaf(pt, level, pte);
		return;
	}

	gl2_pt_release_leaf_gran(pt, table_type, level, pte);
}

#endif /* !GL2_PT_LOADER */

/* --- Boot & state initialization helpers --- */

#if defined(GL2_PT_HOST) || defined(GL2_PT_LOADER)

#define GL2_MON_L1_SPAN			(1ULL << 36) /* 64 GiB per L1 entry */

static bool gl2_mon_block_needs_l3(uint64_t blk_pa,
				   const struct gl2_pt_pa_range *ranges,
				   size_t count)
{
	if (!ranges || count == 0 || blk_pa > UINT64_MAX - GL2_PT_L2_BLOCK_SIZE)
		return false;

	uint64_t blk_end = blk_pa + GL2_PT_L2_BLOCK_SIZE;

	for (size_t i = 0; i < count; i++) {
		if (ranges[i].end <= ranges[i].start)
			continue;
		if (blk_pa < ranges[i].end && blk_end > ranges[i].start)
			return true;
	}
	return false;
}

GL2_UNITY_HELPER uint64_t gl2_pt_mon_ttbr0_bytes_ex(uint64_t ram_base, uint64_t ram_size,
				   uint64_t ft_size, bool has_trampoline,
				   const struct gl2_pt_pa_range *no_block_ranges,
				   size_t no_block_count)
{
	if (ram_size == 0 ||
	    ram_base > UINT64_MAX - ram_size ||
	    (ram_base & GL2_PT_PAGE_MASK) != 0 ||
	    (ram_size & GL2_PT_PAGE_MASK) != 0 ||
	    (ft_size & GL2_PT_PAGE_MASK) != 0 ||
	    (no_block_count != 0 && !no_block_ranges))
		return 0;

	/* L0 + L1 */
	uint64_t pages = 2ULL;

	/* RAM window L2 pages (64 GiB each) + L3 pages for split/edge blocks */
	uint64_t ram_l2 = (ram_size + GL2_MON_L1_SPAN - 1ULL) / GL2_MON_L1_SPAN;

	pages += ram_l2;
	if ((ram_base & GL2_PT_L2_BLOCK_MASK) == 0) {
		for (uint64_t off = 0; off < ram_size; ) {
			uint64_t rem = ram_size - off;

			if (rem >= GL2_PT_L2_BLOCK_SIZE) {
				if (gl2_mon_block_needs_l3(ram_base + off,
							   no_block_ranges,
							   no_block_count))
					pages += 1ULL;
				off += GL2_PT_L2_BLOCK_SIZE;
			} else {
				pages += 1ULL; /* tail L3 */
				break;
			}
		}
	} else {
		/* Fallback: full L3 coverage if ram_base is not 32 MiB aligned */
		pages += (ram_size + GL2_PT_L2_BLOCK_SIZE - 1ULL) / GL2_PT_L2_BLOCK_SIZE + 1ULL;
	}

	/* Frame-table window (omitted in REGS mode when ft_size == 0) */
	if (ft_size != 0) {
		uint64_t ft_l2 = (ft_size + GL2_MON_L1_SPAN - 1ULL) / GL2_MON_L1_SPAN;
		uint64_t ft_l3 = (ft_size + GL2_PT_L2_BLOCK_SIZE - 1ULL) / GL2_PT_L2_BLOCK_SIZE + 1ULL;

		pages += ft_l2 + ft_l3;
		/* Pre-allocated DMA MMIO window (1 L2 + 1 L3 = 32 MiB at 96 TiB) */
		pages += 2ULL;
	}

	/* Optional 16 KiB identity-mapped reset trampoline (1 L2 + 1 L3) */
	if (has_trampoline)
		pages += 2ULL;

	return pages << GL2_PT_PAGE_SHIFT;
}

GL2_UNITY_HELPER uint64_t gl2_pt_mon_ttbr0_bytes(uint64_t ram_base, uint64_t ram_size,
				uint64_t ft_size, bool has_trampoline)
{
	return gl2_pt_mon_ttbr0_bytes_ex(ram_base, ram_size, ft_size,
					 has_trampoline, NULL, 0);
}

struct gl2_mon_pt_alloc {
	uint8_t *base_va;
	uint64_t base_pa;
	uint64_t total_size;
	uint64_t used;
};

static uint64_t *gl2_mon_alloc_page(struct gl2_mon_pt_alloc *a, uint64_t *pa_out)
{
	if (a->used > a->total_size || a->total_size - a->used < GL2_PT_PAGE_SIZE)
		return NULL;

	uint8_t *va = a->base_va + a->used;
	uint64_t pa = a->base_pa + a->used;

	a->used += GL2_PT_PAGE_SIZE;
	for (size_t i = 0; i < GL2_PT_PAGE_SIZE; i++)
		va[i] = 0;
	if (pa_out)
		*pa_out = pa;
	return (uint64_t *)va;
}

static uint64_t *gl2_mon_pa_to_tbl_va(const struct gl2_mon_pt_alloc *a, uint64_t pa)
{
	return (uint64_t *)(a->base_va + (pa - a->base_pa));
}

static int gl2_mon_map_l2_block(struct gl2_mon_pt_alloc *a, uint64_t *l1_va,
				uint64_t va, uint64_t pa, uint64_t perm_bits)
{
	if (va >= (1ULL << 47) ||
	    (va & GL2_PT_L2_BLOCK_MASK) != 0 ||
	    (pa & GL2_PT_L2_BLOCK_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t l1_idx = (uint32_t)((va >> 36) & 0x7FFU);
	uint32_t l2_idx = (uint32_t)((va >> 25) & 0x7FFU);
	uint64_t *l2_va;

	if (l1_va[l1_idx] == 0) {
		uint64_t l2_pa = 0;

		l2_va = gl2_mon_alloc_page(a, &l2_pa);
		if (!l2_va)
			return GL2_PT_ERR_OVERFLOW;
		l1_va[l1_idx] = (l2_pa & GL2_PTE_OA_MASK) |
				GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	} else {
		l2_va = gl2_mon_pa_to_tbl_va(a, l1_va[l1_idx] & GL2_PTE_OA_MASK);
	}

	if (l2_va[l2_idx] != 0)
		return GL2_PT_ERR_BUSY;

	l2_va[l2_idx] = (pa & GL2_PTE_L2_BLOCK_OA_MASK) | perm_bits |
			GL2_PTE_NG | GL2_PTE_AF | GL2_PTE_SH_IS | GL2_PTE_VALID;
	return GL2_PT_OK;
}

static int gl2_mon_map_l3_page(struct gl2_mon_pt_alloc *a, uint64_t *l1_va,
			       uint64_t va, uint64_t pa, uint64_t perm_bits)
{
	if (va >= (1ULL << 47) ||
	    (va & GL2_PT_PAGE_MASK) != 0 ||
	    (pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t l1_idx = (uint32_t)((va >> 36) & 0x7FFU);
	uint32_t l2_idx = (uint32_t)((va >> 25) & 0x7FFU);
	uint32_t l3_idx = (uint32_t)((va >> 14) & 0x7FFU);
	uint64_t *l2_va;
	uint64_t *l3_va;

	if (l1_va[l1_idx] == 0) {
		uint64_t l2_pa = 0;

		l2_va = gl2_mon_alloc_page(a, &l2_pa);
		if (!l2_va)
			return GL2_PT_ERR_OVERFLOW;
		l1_va[l1_idx] = (l2_pa & GL2_PTE_OA_MASK) |
				GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	} else {
		l2_va = gl2_mon_pa_to_tbl_va(a, l1_va[l1_idx] & GL2_PTE_OA_MASK);
	}

	if (l2_va[l2_idx] == 0) {
		uint64_t l3_pa = 0;

		l3_va = gl2_mon_alloc_page(a, &l3_pa);
		if (!l3_va)
			return GL2_PT_ERR_OVERFLOW;
		l2_va[l2_idx] = (l3_pa & GL2_PTE_OA_MASK) |
				GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	} else if (!(l2_va[l2_idx] & GL2_PTE_TYPE_TABLE_PAGE)) {
		return GL2_PT_ERR_BUSY;
	} else {
		l3_va = gl2_mon_pa_to_tbl_va(a, l2_va[l2_idx] & GL2_PTE_OA_MASK);
	}

	if (l3_va[l3_idx] != 0)
		return GL2_PT_ERR_BUSY;

	l3_va[l3_idx] = (pa & GL2_PTE_OA_MASK) | perm_bits |
			GL2_PTE_NG | GL2_PTE_AF | GL2_PTE_SH_IS |
			GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int gl2_pt_build_mon_ttbr0_ex(void *tables_va, uint64_t tables_pa,
			      uint64_t tables_size, uint64_t ram_base,
			      uint64_t ram_size, uint64_t ft_pa, uint64_t ft_size,
			      uint64_t phys_va_base, uint64_t ft_va_base,
			      uint64_t tramp_pa,
			      const struct gl2_pt_pa_range *no_block_ranges,
			      size_t no_block_count)
{
	if (!tables_va ||
	    (tables_pa & GL2_PT_PAGE_MASK) != 0 ||
	    (tables_size & GL2_PT_PAGE_MASK) != 0 ||
	    (ram_base & GL2_PT_PAGE_MASK) != 0 ||
	    (ram_size & GL2_PT_PAGE_MASK) != 0 || ram_size == 0 ||
	    ram_base > UINT64_MAX - ram_size ||
	    (ft_pa & GL2_PT_PAGE_MASK) != 0 ||
	    (ft_size & GL2_PT_PAGE_MASK) != 0 ||
	    (phys_va_base & (GL2_MON_L1_SPAN - 1ULL)) != 0 ||
	    (ft_va_base & (GL2_MON_L1_SPAN - 1ULL)) != 0 ||
	    (no_block_count != 0 && !no_block_ranges))
		return GL2_PT_ERR_INVAL;

	if (ft_size == 0) {
		if (ft_pa != 0 || ft_va_base != 0)
			return GL2_PT_ERR_INVAL;
	} else {
		if (ft_va_base >= (1ULL << 47) ||
		    ft_size > (1ULL << 47) - ft_va_base ||
		    gl2_pt_ranges_overlap(phys_va_base, ram_size, ft_va_base, ft_size) ||
		    gl2_pt_ranges_overlap(phys_va_base, ram_size,
					  GL2_PT_MON_MMIO_VA_BASE, GL2_PT_MON_MMIO_SIZE) ||
		    gl2_pt_ranges_overlap(ft_va_base, ft_size,
					  GL2_PT_MON_MMIO_VA_BASE, GL2_PT_MON_MMIO_SIZE))
			return GL2_PT_ERR_INVAL;
	}

	if (phys_va_base >= (1ULL << 47) ||
	    ram_size > (1ULL << 47) - phys_va_base)
		return GL2_PT_ERR_INVAL;

	if (tramp_pa != 0) {
		if ((tramp_pa & GL2_PT_PAGE_MASK) != 0 ||
		    tramp_pa >= (1ULL << 47) ||
		    gl2_pt_ranges_overlap(tramp_pa, GL2_PT_PAGE_SIZE, phys_va_base, ram_size) ||
		    (ft_size != 0 &&
		     (gl2_pt_ranges_overlap(tramp_pa, GL2_PT_PAGE_SIZE, ft_va_base, ft_size) ||
		      gl2_pt_ranges_overlap(tramp_pa, GL2_PT_PAGE_SIZE,
					    GL2_PT_MON_MMIO_VA_BASE, GL2_PT_MON_MMIO_SIZE))))
			return GL2_PT_ERR_INVAL;
	}

	uint64_t need = gl2_pt_mon_ttbr0_bytes_ex(ram_base, ram_size, ft_size,
						  tramp_pa != 0,
						  no_block_ranges,
						  no_block_count);

	if (need == 0 || tables_size < need)
		return GL2_PT_ERR_INVAL;

	struct gl2_mon_pt_alloc alloc = {
		.base_va = (uint8_t *)tables_va,
		.base_pa = tables_pa,
		.total_size = tables_size,
		.used = 0,
	};
	uint64_t l0_pa = 0, l1_pa = 0;
	uint64_t *l0_va = gl2_mon_alloc_page(&alloc, &l0_pa);
	uint64_t *l1_va = gl2_mon_alloc_page(&alloc, &l1_pa);

	if (!l0_va || !l1_va)
		return GL2_PT_ERR_OVERFLOW;

	l0_va[0] = (l1_pa & GL2_PTE_OA_MASK) | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;

	/* Map physical RAM window [phys_va_base, +ram_size) with SPRR slot 1 (G:RW, N:--) */
	uint64_t off = 0;

	while (off < ram_size) {
		uint64_t va = phys_va_base + off;
		uint64_t pa = ram_base + off;
		int rc;

		if (((va | pa) & GL2_PT_L2_BLOCK_MASK) == 0 &&
		    (ram_size - off) >= GL2_PT_L2_BLOCK_SIZE &&
		    !gl2_mon_block_needs_l3(pa, no_block_ranges, no_block_count)) {
			rc = gl2_mon_map_l2_block(&alloc, l1_va, va, pa, GL2_PTE_PXN);
			off += GL2_PT_L2_BLOCK_SIZE;
		} else {
			rc = gl2_mon_map_l3_page(&alloc, l1_va, va, pa, GL2_PTE_PXN);
			off += GL2_PT_PAGE_SIZE;
		}
		if (rc != GL2_PT_OK)
			return rc;
	}

	/* Map frame table [ft_va_base, +ft_size) with SPRR slot 1 (G:RW, N:--) */
	for (off = 0; off < ft_size; off += GL2_PT_PAGE_SIZE) {
		int rc = gl2_mon_map_l3_page(&alloc, l1_va, ft_va_base + off,
					     ft_pa + off, GL2_PTE_PXN);
		if (rc != GL2_PT_OK)
			return rc;
	}

	/* Pre-allocate empty L2 + L3 for monitor-owned DMA MMIO window in FULL mode */
	if (ft_size != 0) {
		uint32_t mmio_l1_idx = (uint32_t)((GL2_PT_MON_MMIO_VA_BASE >> 36) & 0x7FFU);
		uint64_t mmio_l2_pa = 0, mmio_l3_pa = 0;
		uint64_t *mmio_l2_va = gl2_mon_alloc_page(&alloc, &mmio_l2_pa);
		uint64_t *mmio_l3_va = gl2_mon_alloc_page(&alloc, &mmio_l3_pa);

		if (!mmio_l2_va || !mmio_l3_va)
			return GL2_PT_ERR_OVERFLOW;
		if (l1_va[mmio_l1_idx] != 0)
			return GL2_PT_ERR_BUSY;
		(void)mmio_l3_va;
		mmio_l2_va[0] = (mmio_l3_pa & GL2_PTE_OA_MASK) |
				GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
		l1_va[mmio_l1_idx] = (mmio_l2_pa & GL2_PTE_OA_MASK) |
				     GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	}

	/* Optionally identity-map 16 KiB reset trampoline with SPRR slot 10 (N:RX, G:--) */
	if (tramp_pa != 0) {
		int rc = gl2_mon_map_l3_page(&alloc, l1_va, tramp_pa, tramp_pa,
					     GL2_PTE_AP_RO | GL2_PTE_UXN);
		if (rc != GL2_PT_OK)
			return rc;
	}

	return GL2_PT_OK;
}

GL2_UNITY_HELPER int gl2_pt_build_mon_ttbr0(void *tables_va, uint64_t tables_pa,
			   uint64_t tables_size, uint64_t ram_base,
			   uint64_t ram_size, uint64_t ft_pa, uint64_t ft_size,
			   uint64_t phys_va_base, uint64_t ft_va_base,
			   uint64_t tramp_pa)
{
	return gl2_pt_build_mon_ttbr0_ex(tables_va, tables_pa, tables_size,
					 ram_base, ram_size, ft_pa, ft_size,
					 phys_va_base, ft_va_base, tramp_pa,
					 NULL, 0);
}

#endif /* GL2_PT_HOST || GL2_PT_LOADER */

static GL2_VCAVE(3) void gl2_pt_init_policy_masks(struct gl2_pt_state *pt)
{
	pt->tcr_mutable_mask = GL2_PT_TCR_MUTABLE_MASK;
	pt->tcr_set_only_mask = (pt->mode == GL2_PT_MODE_REGS) ?
				GL2_PT_TCR_SET_ONLY_REGS :
				GL2_PT_TCR_SET_ONLY_FULL;
	pt->tcr_clr_only_mask = GL2_PT_TCR_CLR_ONLY_MASK;
	pt->sctlr_mutable_mask = GL2_PT_SCTLR_MUTABLE_MASK;
	pt->sctlr_set_only_mask = GL2_PT_SCTLR_SET_ONLY_MASK;
	pt->sctlr_clr_only_mask = GL2_PT_SCTLR_CLR_ONLY_MASK;
	pt->hcr_guest_must_set = GL2_PT_HCR_GUEST_MUST_SET;
	pt->hcr_guest_must_clr = GL2_PT_HCR_GUEST_MUST_CLR;
}

GL2_UNITY_HELPER int gl2_pt_init_boot(struct gl2_pt_state *pt, const struct gl2_pt_boot_info *boot)
{
	if (!pt || !boot)
		return GL2_PT_ERR_INVAL;
	if (boot->user_root_level > 3U || boot->kernel_root_level > 3U)
		return GL2_PT_ERR_INVAL;
	if (boot->mode > GL2_PT_MODE_FULL)
		return GL2_PT_ERR_INVAL;

	uint8_t *p = (uint8_t *)pt;

	for (size_t i = 0; i < sizeof(*pt); i++)
		p[i] = 0;

	pt->magic = GL2_PT_STATE_MAGIC;
	pt->boot = *boot;
	if (boot->mode == GL2_PT_MODE_OFF) {
		pt->mode = (boot->frame_table_pa != 0 && boot->frame_table_size != 0) ?
			   GL2_PT_MODE_FULL : GL2_PT_MODE_OFF;
	} else {
		pt->mode = boot->mode;
	}
	pt->boot.mode = pt->mode;
	pt->phys_map_va_base = (uintptr_t)boot->mon_phys_va_base;
	pt->frame_table_va = (pt->mode == GL2_PT_MODE_FULL) ?
			     (uintptr_t)boot->mon_ft_va_base : 0;
	pt->mon_tcr_clr = GL2_MON_TCR_CLR;
	pt->mon_tcr_set = GL2_MON_TCR_SET;
	gl2_pt_init_policy_masks(pt);
	if (boot->mon_ttbr0_pa != 0 && (boot->mon_ttbr0_pa & GL2_PT_PAGE_MASK) == 0 &&
	    boot->mon_asid <= 0xFFFFU) {
		pt->mon_ttbr0 = (((uint64_t)boot->mon_asid) << 48) |
				(boot->mon_ttbr0_pa & GL2_PTE_OA_MASK);
	}
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int gl2_pt_init_state(struct gl2_pt_state *pt, const struct gl2_pt_boot_info *boot,
		      uint64_t sprr_perm_el1)
{
	int rc = gl2_pt_init_boot(pt, boot);

	if (rc != GL2_PT_OK)
		return rc;
	if (!gl2_pt_boot_ready(pt))
		return GL2_PT_ERR_INVAL;

	pt->sprr_perm_el1 = sprr_perm_el1;
#ifndef GL2_PT_LOADER
	pt->hw_has_hcx = gl2_pt_hw_probe_hcx() ? 2U : 1U;
#endif
	pt->layout_set = 1U;
	pt->active = 1U;
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int gl2_pt_mark_monitor_range(struct gl2_pt_state *pt, uint64_t pa, uint64_t size)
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

GL2_UNITY_HELPER void gl2_pt_register_cpu(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || cpu_id >= GL2_PT_MAX_CPUS)
		return;
	__atomic_fetch_or(&pt->setup_cpu_mask, 1U << cpu_id, __ATOMIC_RELEASE);
}

#ifndef GL2_PT_LOADER

GL2_UNITY_HELPER void gl2_pt_diag_enter(struct gl2_pt_diag_view *diag, uint32_t cpu_id, uint64_t op)
{
	if (!diag || diag->magic != GL2_PT_DIAG_MAGIC || cpu_id >= GL2_PT_MAX_CPUS)
		return;

	struct gl2_pt_cpu_diag *c = &diag->cpus[cpu_id];
	uint64_t prev = __atomic_load_n(&c->last_op_entered, __ATOMIC_RELAXED);
	uint64_t seq = (prev >> GL2_PT_BREADCRUMB_SEQ_SHIFT) + 1ULL;
	uint64_t word = (seq << GL2_PT_BREADCRUMB_SEQ_SHIFT) | (op & GL2_PT_BREADCRUMB_OP_MASK);

	__atomic_store_n(&c->last_op_entered, word, __ATOMIC_RELEASE);
}

GL2_UNITY_HELPER void gl2_pt_diag_exit(struct gl2_pt_diag_view *diag, uint32_t cpu_id)
{
	if (!diag || diag->magic != GL2_PT_DIAG_MAGIC || cpu_id >= GL2_PT_MAX_CPUS)
		return;

	struct gl2_pt_cpu_diag *c = &diag->cpus[cpu_id];
	uint64_t entered = __atomic_load_n(&c->last_op_entered, __ATOMIC_RELAXED);

	__atomic_store_n(&c->last_op_completed, entered, __ATOMIC_RELEASE);
}

GL2_UNITY_HELPER void gl2_pt_crash_record_write(struct gl2_pt_crash_record *rec,
			       uint32_t cpu_slot, uint32_t check_failed,
			       uint32_t vector_slot, uint32_t flags,
			       uint64_t op, uint64_t arg0, uint64_t arg1,
			       uint64_t esr_gl1, uint64_t elr_gl1,
			       uint64_t far_gl1, uint64_t spsr_gl1,
			       uint64_t aspsr_gl1, uint64_t sp_at_abort,
			       uint64_t orig_elr_gl1, uint64_t orig_spsr_gl1,
			       uint64_t tcr_at_abort)
{
	if (!rec)
		return;

	uint64_t seq = __atomic_load_n(&rec->seq, __ATOMIC_RELAXED) + 1ULL;

	__atomic_store_n(&rec->seq, seq, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->version, GL2_PT_CRASH_VERSION, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->cpu_slot, cpu_slot, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->check_failed, check_failed, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->vector_slot, vector_slot, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->flags, flags, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->op, op, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->arg0, arg0, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->arg1, arg1, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->esr_gl1, esr_gl1, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->elr_gl1, elr_gl1, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->far_gl1, far_gl1, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->spsr_gl1, spsr_gl1, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->aspsr_gl1, aspsr_gl1, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->sp_at_abort, sp_at_abort, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->orig_elr_gl1, orig_elr_gl1, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->orig_spsr_gl1, orig_spsr_gl1, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->tcr_at_abort, tcr_at_abort, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->magic, GL2_PT_CRASH_MAGIC, __ATOMIC_RELEASE);
}

GL2_UNITY_HELPER void gl2_pt_diag_record(struct gl2_pt_diag_view *diag, uint32_t cpu_id,
			uint64_t op, uint64_t arg0, uint64_t arg1, int64_t rc)
{
	if (!diag || diag->magic != GL2_PT_DIAG_MAGIC || cpu_id >= GL2_PT_MAX_CPUS)
		return;

	struct gl2_pt_cpu_diag *c = &diag->cpus[cpu_id];

	/*
	 * Each cpu_id slot is written solely by that CPU while running in GL2
	 * with DAIF masked, so relaxed single-copy-atomic load/add/store avoids
	 * two LSE ldadd RMWs per monitor call while keeping cross-CPU reads clean.
	 */
	if (op >= GL2_PT_OP_BASE && op < GL2_PT_OP_BASE + GL2_PT_DIAG_OP_SLOTS) {
		uint64_t *slot = &c->op_counts[op - GL2_PT_OP_BASE];

		__atomic_store_n(slot, __atomic_load_n(slot, __ATOMIC_RELAXED) + 1ULL,
				 __ATOMIC_RELAXED);
	}
	__atomic_store_n(&c->total_calls,
			 __atomic_load_n(&c->total_calls, __ATOMIC_RELAXED) + 1ULL,
			 __ATOMIC_RELAXED);

	if (rc < 0 && op != GL2_PT_OP_GET_LAST_ERR) {
		__atomic_store_n(&c->last_err, rc, __ATOMIC_RELAXED);
		__atomic_store_n(&c->last_err_op, op, __ATOMIC_RELAXED);
		__atomic_store_n(&c->last_err_arg0, arg0, __ATOMIC_RELAXED);
		__atomic_store_n(&c->last_err_arg1, arg1, __ATOMIC_RELAXED);
		__atomic_fetch_add(&c->last_err_seq, 1ULL, __ATOMIC_RELEASE);
	}
}

GL2_PT_NOINLINE int gl2_pt_resolve_diag_cpu(const struct gl2_pt_state *pt,
					    struct gl2_pt_diag_view *diag,
					    uint32_t cpu_id, uint64_t target_cpu,
					    uint64_t flags, uint64_t allowed_flags,
					    uint64_t *val_out,
					    struct gl2_pt_cpu_diag **out)
{
	if (val_out)
		*val_out = 0;
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC ||
	    !diag || diag->magic != GL2_PT_DIAG_MAGIC)
		return GL2_PT_ERR_IO;
	if ((flags & ~allowed_flags) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t target = (target_cpu == GL2_PT_CPU_SELF) ? cpu_id : (uint32_t)target_cpu;

	if ((target_cpu != GL2_PT_CPU_SELF && target_cpu >= GL2_PT_MAX_CPUS) ||
	    target >= GL2_PT_MAX_CPUS)
		return GL2_PT_ERR_INVAL;

	*out = &diag->cpus[target];
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_get_stats(const struct gl2_pt_state *pt,
			 struct gl2_pt_diag_view *diag, uint32_t cpu_id,
			 uint64_t target_cpu, uint64_t op_sel, uint64_t flags,
			 uint64_t *val_out)
{
	struct gl2_pt_cpu_diag *c;
	int rc = gl2_pt_resolve_diag_cpu(pt, diag, cpu_id, target_cpu, flags,
					 GL2_PT_STAT_F_RESET, val_out, &c);

	if (rc != GL2_PT_OK)
		return rc;

	uint64_t val = 0;

	if (op_sel == GL2_PT_STAT_TOTAL_CALLS) {
		val = __atomic_load_n(&c->total_calls, __ATOMIC_RELAXED);
	} else if (op_sel == GL2_PT_STAT_TOTAL_ERRORS) {
		val = __atomic_load_n(&c->last_err_seq, __ATOMIC_ACQUIRE);
	} else if (op_sel >= GL2_PT_OP_BASE &&
		   op_sel < GL2_PT_OP_BASE + GL2_PT_DIAG_OP_SLOTS) {
		val = __atomic_load_n(&c->op_counts[op_sel - GL2_PT_OP_BASE],
				      __ATOMIC_RELAXED);
	} else {
		return GL2_PT_ERR_INVAL;
	}

	if (flags & GL2_PT_STAT_F_RESET) {
#ifdef GL2_PTMON_UNITY
		memset(c->op_counts, 0, sizeof(c->op_counts));
#else
		for (uint32_t i = 0; i < GL2_PT_DIAG_OP_SLOTS; i++)
			__atomic_store_n(&c->op_counts[i], 0ULL, __ATOMIC_RELAXED);
#endif
		__atomic_store_n(&c->total_calls, 0ULL, __ATOMIC_RELEASE);
	}

	if (val_out)
		*val_out = val;
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_get_last_err(const struct gl2_pt_state *pt,
			    struct gl2_pt_diag_view *diag, uint32_t cpu_id,
			    uint64_t target_cpu, uint64_t field, uint64_t flags,
			    uint64_t *val_out)
{
	struct gl2_pt_cpu_diag *c;
	int rc = gl2_pt_resolve_diag_cpu(pt, diag, cpu_id, target_cpu, flags,
					 GL2_PT_ERR_F_CLEAR, val_out, &c);

	if (rc != GL2_PT_OK)
		return rc;

	uint64_t seq = __atomic_load_n(&c->last_err_seq, __ATOMIC_ACQUIRE);
	int64_t err = __atomic_load_n(&c->last_err, __ATOMIC_RELAXED);
	uint64_t op = __atomic_load_n(&c->last_err_op, __ATOMIC_RELAXED);
	uint64_t val = 0;

	switch (field) {
	case GL2_PT_ERR_INFO_SUMMARY:
		val = ((uint64_t)(uint32_t)(int32_t)err) |
		      ((op & 0xFFFFULL) << 32) |
		      ((seq & 0xFFFFULL) << 48);
		break;
	case GL2_PT_ERR_INFO_ARG0:
		val = __atomic_load_n(&c->last_err_arg0, __ATOMIC_RELAXED);
		break;
	case GL2_PT_ERR_INFO_ARG1:
		val = __atomic_load_n(&c->last_err_arg1, __ATOMIC_RELAXED);
		break;
	case GL2_PT_ERR_INFO_SEQ:
		val = seq;
		break;
	case GL2_PT_ERR_INFO_CODE:
		val = (uint64_t)err;
		break;
	case GL2_PT_ERR_INFO_OP:
		val = op;
		break;
	case GL2_PT_ERR_INFO_ADOPT_PA:
	case GL2_PT_ERR_INFO_ADOPT_VA:
	case GL2_PT_ERR_INFO_ADOPT_RULE:
	case GL2_PT_ERR_INFO_ADOPT_INSN:
	case GL2_PT_ERR_INFO_ADOPT_PTE: {
		if (flags & GL2_PT_ERR_F_CLEAR)
			return GL2_PT_ERR_INVAL;
		uint64_t aseq = __atomic_load_n(&pt->adopt_fail.seq, __ATOMIC_ACQUIRE);

		if (field == GL2_PT_ERR_INFO_ADOPT_PA) {
			val = __atomic_load_n(&pt->adopt_fail.fail_pa, __ATOMIC_RELAXED);
		} else if (field == GL2_PT_ERR_INFO_ADOPT_VA) {
			val = __atomic_load_n(&pt->adopt_fail.fail_va, __ATOMIC_RELAXED);
		} else if (field == GL2_PT_ERR_INFO_ADOPT_RULE) {
			uint32_t rid = __atomic_load_n(&pt->adopt_fail.rule_id, __ATOMIC_RELAXED);
			uint32_t rsn = __atomic_load_n(&pt->adopt_fail.reason, __ATOMIC_RELAXED);
			uint32_t lvl = __atomic_load_n(&pt->adopt_fail.level, __ATOMIC_RELAXED);

			val = ((uint64_t)(rid & 0xFFFFU)) |
			      (((uint64_t)(rsn & 0xFFU)) << 16) |
			      (((uint64_t)(lvl & 0xFFU)) << 24) |
			      ((aseq & 0xFFFFFFFFULL) << 32);
		} else if (field == GL2_PT_ERR_INFO_ADOPT_INSN) {
			val = (uint64_t)__atomic_load_n(&pt->adopt_fail.insn, __ATOMIC_RELAXED);
		} else {
			val = __atomic_load_n(&pt->adopt_fail.pte, __ATOMIC_RELAXED);
		}
		if (val_out)
			*val_out = val;
		return GL2_PT_OK;
	}
	default:
		return GL2_PT_ERR_INVAL;
	}

	if (flags & GL2_PT_ERR_F_CLEAR) {
		__atomic_store_n(&c->last_err, 0, __ATOMIC_RELAXED);
		__atomic_store_n(&c->last_err_op, 0ULL, __ATOMIC_RELAXED);
		__atomic_store_n(&c->last_err_arg0, 0ULL, __ATOMIC_RELAXED);
		__atomic_store_n(&c->last_err_arg1, 0ULL, __ATOMIC_RELEASE);
	}

	if (val_out)
		*val_out = val;
	return GL2_PT_OK;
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
					 bool apply_freeze,
					 struct gl2_pt_adopt_fail_info *fail_out)
{
	static const uint8_t lvl_shift[4] = { 47U, 36U, 25U, 14U };
	uint64_t size = pt->boot.carveout_size;

	if (monitor_va_base == 0 || size == 0)
		return GL2_PT_OK;
	if ((monitor_va_base & GL2_PT_PAGE_MASK) != 0 ||
	    (pt->boot.carveout_pa & GL2_PT_PAGE_MASK) != 0 ||
	    (size & GL2_PT_PAGE_MASK) != 0 ||
	    monitor_va_base > UINT64_MAX - size) {
		if (fail_out) {
			fail_out->reason = GL2_PT_ADOPT_REASON_MONITOR_WIN;
			fail_out->frame_pa = pt->boot.carveout_pa;
			fail_out->fail_va = monitor_va_base;
			fail_out->level = GL2_PT_ADOPT_LEVEL_NA;
		}
		return GL2_PT_ERR_INVAL;
	}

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

			if (!(pte & GL2_PTE_VALID) || (pte & GL2_PTE_HIGH_OA_MASK)) {
				if (fail_out) {
					fail_out->reason = GL2_PT_ADOPT_REASON_MONITOR_WIN;
					fail_out->frame_pa = want_pa;
					fail_out->fail_va = va;
					fail_out->pte = pte;
					fail_out->level = lvl;
				}
				return GL2_PT_ERR_ACCES;
			}

			if (lvl < 3U) {
				if (!(pte & GL2_PTE_TYPE_TABLE_PAGE)) {
					if (fail_out) {
						fail_out->reason = GL2_PT_ADOPT_REASON_MONITOR_WIN;
						fail_out->frame_pa = want_pa;
						fail_out->fail_va = va;
						fail_out->pte = pte;
						fail_out->level = lvl;
					}
					return GL2_PT_ERR_ACCES; /* must map monitor at L3 */
				}
				if (pte & GL2_PTE_TABLE_ATTR_MASK) {
					if (fail_out) {
						fail_out->reason = GL2_PT_ADOPT_REASON_MONITOR_WIN;
						fail_out->frame_pa = tbl_pa;
						fail_out->fail_va = va;
						fail_out->pte = pte;
						fail_out->level = lvl;
					}
					return GL2_PT_ERR_INVAL;
				}

				bool dup = false;

				for (uint32_t s = 0; s < seen_cnt; s++) {
					if (seen[s].table_pa == tbl_pa && seen[s].index == idx) {
						dup = true;
						break;
					}
				}
				if (!dup) {
					if (seen_cnt >= GL2_PT_MAX_FROZEN_PATH) {
						if (fail_out) {
							fail_out->reason = GL2_PT_ADOPT_REASON_MONITOR_WIN;
							fail_out->frame_pa = tbl_pa;
							fail_out->fail_va = va;
							fail_out->pte = pte;
							fail_out->level = lvl;
						}
						return GL2_PT_ERR_OVERFLOW;
					}
					seen[seen_cnt].table_pa = tbl_pa;
					seen[seen_cnt].index = idx;
					seen[seen_cnt].level = lvl;
					seen_cnt++;
				}

				tbl_pa = pte & GL2_PTE_OA_MASK;
				if (!gl2_pt_pa_in_ram(pt, tbl_pa)) {
					if (fail_out) {
						fail_out->reason = GL2_PT_ADOPT_REASON_MONITOR_WIN;
						fail_out->frame_pa = tbl_pa;
						fail_out->fail_va = va;
						fail_out->pte = pte;
						fail_out->level = lvl;
					}
					return GL2_PT_ERR_ACCES;
				}
			} else {
				if (!(pte & GL2_PTE_TYPE_TABLE_PAGE) ||
				    (pte & GL2_PTE_OA_MASK) != want_pa ||
				    !gl2_pt_check_monitor_page_perm(pt, off, want_pa, pte)) {
					if (fail_out) {
						fail_out->reason = GL2_PT_ADOPT_REASON_MONITOR_WIN;
						fail_out->frame_pa = want_pa;
						fail_out->fail_va = va;
						fail_out->pte = pte;
						fail_out->level = lvl;
					}
					return GL2_PT_ERR_ACCES;
				}
				if (gl2_pt_dma_is_gpu_fw_mem(pt, tbl_pa, GL2_PT_PAGE_SIZE) ||
				    gl2_pt_dma_is_gpu_fw_mem(pt, want_pa, GL2_PT_PAGE_SIZE)) {
					if (fail_out) {
						fail_out->reason = GL2_PT_ADOPT_REASON_MONITOR_WIN;
						fail_out->frame_pa = tbl_pa;
						fail_out->fail_va = va;
						fail_out->pte = pte;
						fail_out->level = lvl;
					}
					return GL2_PT_ERR_ACCES;
				}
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

static int gl2_pt_verify_kernel_exec_va(const struct gl2_pt_state *pt, uint64_t va);

GL2_UNITY_HELPER int gl2_pt_hib_refreeze_monitor_window(struct gl2_pt_state *pt,
							uint64_t root_pa,
							uint64_t monitor_va_base)
{
	return gl2_pt_process_monitor_window(pt, root_pa, pt->boot.kernel_root_level,
					     monitor_va_base, true, NULL);
}

GL2_UNITY_HELPER bool gl2_pt_hib_va_is_kernel_exec(const struct gl2_pt_state *pt,
						   uint64_t root_pa, uint64_t va)
{
	return pt && root_pa == pt->kernel_root_pa &&
	       gl2_pt_verify_kernel_exec_va(pt, va) == GL2_PT_OK;
}

#ifdef GL2_PTMON_UNITY
static inline __attribute__((always_inline)) void
#else
GL2_UNITY_HELPER void
#endif
gl2_pt_hib_adopt_lock(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	gl2_pt_adopt_lock_acquire(pt, cpu_id);
}

#ifdef GL2_PTMON_UNITY
static inline __attribute__((always_inline)) void
#else
GL2_UNITY_HELPER void
#endif
gl2_pt_hib_adopt_unlock(struct gl2_pt_state *pt)
{
	gl2_pt_adopt_lock_release(pt);
}

GL2_UNITY_HELPER int gl2_pt_hib_lock_ordinary(struct gl2_pt_state *pt, uint64_t pa)
{
	if ((pa & GL2_PT_PAGE_MASK) != 0ULL || !gl2_pt_pa_in_ram(pt, pa))
		return GL2_PT_ERR_INVAL;
	uint64_t pfn = gl2_pt_pa_to_pfn(pt, pa);
	uint64_t cur = gl2_pt_lock_type_frame(pt, pfn);

	if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY) {
		gl2_pt_unlock_type_frame(pt, pfn);
		return GL2_PT_ERR_ACCES;
	}
	pt->cpus[0].held_pfns[0] = pfn;
	pt->cpus[0].held_lock_bits = GL2_FR_TYPE_LOCK;
	pt->cpus[0].held_lock_count = 1U;
	return GL2_PT_OK;
}

GL2_UNITY_HELPER void gl2_pt_hib_unlock_ordinary(struct gl2_pt_state *pt, uint64_t pa)
{
	gl2_pt_unlock_type_frame(pt, gl2_pt_pa_to_pfn(pt, pa));
	pt->cpus[0].held_lock_count = 0U;
}

static void gl2_pt_hib_note_xchg(struct gl2_pt_state *pt, uint32_t cpu_id,
				 uint32_t table_type, uint32_t level,
				 uint32_t root_kind, uint64_t table_pa,
				 uint32_t index, uint64_t old_pte,
				 uint64_t new_pte)
{
	if (cpu_id == 0U && table_type == GL2_PT_FRAME_PT && level == 3U &&
	    root_kind == GL2_PT_ROOT_KERNEL) {
		bool new_ro_nx = false;

		if (new_pte & GL2_PTE_VALID) {
			struct gl2_pt_leaf_perm np = gl2_pt_decode_leaf_perm(pt, new_pte);

			new_ro_nx = !np.writable && !np.k_exec &&
				    !(np.g_rwx & GL2_SPRR_X);
		}
		if (!pt->hib.fixmap_slot_active && !(old_pte & GL2_PTE_VALID) && new_ro_nx) {
			pt->hib.fixmap_pa = table_pa;
			pt->hib.fixmap_idx = index;
			pt->hib.fixmap_slot_active = 1U;
			return;
		}
		if (pt->hib.fixmap_slot_active &&
		    table_pa == pt->hib.fixmap_pa && index == pt->hib.fixmap_idx) {
			if (!(new_pte & GL2_PTE_VALID)) {
				pt->hib.fixmap_slot_active = 0U;
				return;
			}
			if (new_ro_nx)
				return;
		}
	}
	gl2_pt_hib_on_mutation(pt);
}

GL2_UNITY_HELPER int64_t gl2_pt_version(const struct gl2_pt_state *pt, uint64_t hw_features,
		       uint64_t *features_out)
{
	uint64_t feat;

	if (gl2_pt_is_regs_mode(pt)) {
		feat = GL2_PT_FEAT_ARM_GXF | GL2_PT_FEAT_REG_OPS | GL2_PT_FEAT_STAGE2 |
		       GL2_PT_FEAT_CPU_LIFECYCLE | GL2_PT_FEAT_HCRX |
		       GL2_PT_FEAT_ALT_GRANULES | GL2_PT_FEAT_AT_EXEC |
		       GL2_PT_FEAT_REGS_MODE | GL2_PT_FEAT_DIAG | GL2_PT_FEAT_CRASH_REC |
		       GL2_PT_FEAT_GUEST_VBAR | GL2_PT_FEAT_GXF_STICKY_LOCK;
		feat |= (hw_features & (GL2_PT_FEAT_LOCKED_EL1 |
					GL2_PT_FEAT_LOCKED_EL0));
	} else {
		feat = GL2_PT_FEAT_L2_BLOCKS | GL2_PT_FEAT_BATCH | GL2_PT_FEAT_XCHG |
		       GL2_PT_FEAT_EXEC_APPROVE | GL2_PT_FEAT_EXEC_REVOKE | GL2_PT_FEAT_PARK |
		       GL2_PT_FEAT_ARM_GXF | GL2_PT_FEAT_REG_OPS | GL2_PT_FEAT_STAGE2 |
		       GL2_PT_FEAT_CPU_LIFECYCLE | GL2_PT_FEAT_HCRX |
		       GL2_PT_FEAT_ALT_GRANULES | GL2_PT_FEAT_WRITE_RANGE |
		       GL2_PT_FEAT_AT_EXEC | GL2_PT_FEAT_DIAG | GL2_PT_FEAT_CRASH_REC |
		       GL2_PT_FEAT_DMA_DART | GL2_PT_FEAT_DMA_SART |
		       GL2_PT_FEAT_PATCH_EXEC | GL2_PT_FEAT_ADOPT_DIAG |
		       GL2_PT_FEAT_GUEST_VBAR | GL2_PT_FEAT_DMA_NVMMU |
		       GL2_PT_FEAT_DMA_GPU_UAT | GL2_PT_FEAT_PRE_ADOPT_WRITE |
		       GL2_PT_FEAT_GXF_STICKY_LOCK;
		if (pt && pt->magic == GL2_PT_STATE_MAGIC) {
			if (pt->boot.mon_hib_ttbr1_pa != 0ULL &&
			    (!__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) ||
			     __atomic_load_n(&pt->hib.mon_hib_ttbr1_ready, __ATOMIC_ACQUIRE)))
				feat |= (hw_features & GL2_PT_FEAT_HIBERNATE);
			if (pt->mode == GL2_PT_MODE_FULL)
				feat |= (hw_features & GL2_PT_FEAT_FTPM_NV);
			if (pt->dma.sep_flags & GL2_SEP_F_MBOX_PRESENT)
				feat |= GL2_PT_FEAT_SEP_MBOX;
		}
		feat |= (hw_features & (GL2_PT_FEAT_LOCKED_EL1 |
					GL2_PT_FEAT_LOCKED_EL0));
	}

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

GL2_UNITY_HELPER int64_t gl2_pt_get_caps(const struct gl2_pt_state *pt, uint64_t cap_id,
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
	case GL2_PT_CAP_TCR_MUTABLE_MASK:
		val = pt->tcr_mutable_mask;
		break;
	case GL2_PT_CAP_SCTLR_MUTABLE_MASK:
		val = pt->sctlr_mutable_mask;
		break;
	case GL2_PT_CAP_HCR_GUEST_MUST_SET:
		val = pt->hcr_guest_must_set;
		break;
	case GL2_PT_CAP_HCR_GUEST_MUST_CLR:
		val = pt->hcr_guest_must_clr;
		break;
	case GL2_PT_CAP_MAX_RANGE:
		val = GL2_PT_MAX_RANGE;
		break;
	case GL2_PT_CAP_MODE:
		val = pt->mode;
		break;
	case GL2_PT_CAP_DIAG_RO_OFF:
		val = GL2_PT_DIAG_RO_OFF;
		break;
	case GL2_PT_CAP_DIAG_RO_SIZE:
		val = (uint64_t)sizeof(struct gl2_pt_diag_view);
		break;
	case GL2_PT_CAP_TCR_SET_ONLY_MASK:
		val = pt->tcr_set_only_mask;
		break;
	case GL2_PT_CAP_TCR_CLR_ONLY_MASK:
		val = pt->tcr_clr_only_mask;
		break;
	case GL2_PT_CAP_SCTLR_SET_ONLY_MASK:
		val = pt->sctlr_set_only_mask;
		break;
	case GL2_PT_CAP_SCTLR_CLR_ONLY_MASK:
		val = pt->sctlr_clr_only_mask;
		break;
	case GL2_PT_CAP_CRASH_RO_OFF:
		val = GL2_PT_CRASH_RO_OFF;
		break;
	case GL2_PT_CAP_CRASH_RO_SIZE:
		val = (uint64_t)sizeof(struct gl2_pt_crash_record);
		break;
	case GL2_PT_CAP_MAX_DMA_MMIO:
		val = GL2_PT_MAX_DMA_MMIO;
		break;
	case GL2_PT_CAP_DMA_MMIO_COUNT:
		val = __atomic_load_n(&pt->dma.mmio_count, __ATOMIC_ACQUIRE);
		break;
	case GL2_PT_CAP_MAX_DMA_TTBR_PINS:
		val = GL2_PT_MAX_DMA_TTBR_PINS;
		break;
	case GL2_PT_CAP_MAX_PATCH_WORDS:
		val = GL2_PT_MAX_PATCH_WORDS;
		break;
	case GL2_PT_CAP_GUEST_VBAR_SLOTS:
		val = GL2_PT_MAX_GUEST_VBAR_SLOTS;
		break;
	case GL2_PT_CAP_MAX_DMA_TLBI_PINS:
		val = GL2_PT_MAX_DMA_TLBI_PINS;
		break;
	case GL2_PT_CAP_DMA_INV_RO_OFF:
		val = GL2_PT_DMA_INV_RO_OFF;
		break;
	case GL2_PT_CAP_DMA_INV_RO_SIZE:
		val = (uint64_t)sizeof(struct gl2_pt_dma_inv_view);
		break;
	case GL2_PT_CAP_DMA_LEAF_RO_OFF:
		val = GL2_PT_DMA_LEAF_RO_OFF;
		break;
	case GL2_PT_CAP_DMA_LEAF_RO_SIZE:
		val = (uint64_t)sizeof(struct gl2_pt_dma_leaf_view);
		break;
	case GL2_PT_CAP_MAX_DMA_NVMMU:
		val = GL2_PT_MAX_DMA_NVMMU;
		break;
	case GL2_PT_CAP_MAX_DMA_UAT:
		val = GL2_PT_UAT_MAX_CTX;
		break;
	case GL2_PT_CAP_HIB_SNAP_MAX_PAGES:
		val = GL2_PT_HIB_MAX_SNAP_PAGES;
		break;
	case GL2_PT_CAP_HIB_PARKED_MASK:
		val = (uint64_t)__atomic_load_n(&pt->hib.parked_cpu_mask, __ATOMIC_ACQUIRE);
		break;
	case GL2_PT_CAP_FTPM_NV_SEQ:
		val = __atomic_load_n(&pt->nv_seq_floor, __ATOMIC_ACQUIRE);
		break;
	case GL2_PT_CAP_SEP_REV_FLOOR:
		val = __atomic_load_n(&pt->sep_rev_floor, __ATOMIC_ACQUIRE);
		break;
	default:
		return GL2_PT_ERR_INVAL;
	}

	if (val_out)
		*val_out = val;
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_set_layout_ex(struct gl2_pt_state *pt, uint64_t layout_flags,
			     uint64_t sprr_perm_el1, uint64_t monitor_va_base)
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
	pt->hw_has_hcx = gl2_pt_hw_probe_hcx() ? 2U : 1U;
	gl2_pt_init_policy_masks(pt);
	if (monitor_va_base != 0)
		pt->monitor_va_base = monitor_va_base;
	__atomic_store_n(&pt->layout_set, 1U, __ATOMIC_RELEASE);
	if (pt->mode == GL2_PT_MODE_REGS) {
		__atomic_store_n(&pt->active, 1U, __ATOMIC_RELEASE);
		gl2_pt_clean_poc(pt, offsetof(struct gl2_pt_state, cpus));
	}
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_set_layout(struct gl2_pt_state *pt, uint64_t layout_flags,
			  uint64_t sprr_perm_el1)
{
	return gl2_pt_set_layout_ex(pt, layout_flags, sprr_perm_el1, 0ULL);
}

/* --- Operation 0x0103: ADOPT (one-shot activation) --- */

struct gl2_pt_walk_frame {
	uint64_t table_pa;
	uint64_t va_base;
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
			gl2_pt_adopt_release_leaf(pt, wf->level, pte);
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
	if (gl2_pt_dma_is_gpu_fw_mem(pt, table_pa, GL2_PT_PAGE_SIZE))
		return GL2_PT_ERR_ACCES;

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

static __attribute__((noinline)) int
gl2_pt_adopt_stage1_tree(struct gl2_pt_state *pt, struct gl2_pt_cpu_state *cpu,
			 uint64_t root_pa, uint32_t root_level,
			 uint64_t flags, uint64_t monitor_va_base,
			 uint32_t *fail_stage_out)
{
	static const uint8_t lvl_shift[4] = { 47U, 36U, 25U, 14U };
	struct gl2_pt_adopt_fail_info fail;
	struct gl2_pt_walk_frame stack[4];
	int depth = 0;

	*fail_stage_out = 0U;

	/* Verify the monitor's own upper-half running window before typing anything */
	gl2_pt_adopt_fail_reset(&fail);
	int rc = gl2_pt_process_monitor_window(pt, root_pa, root_level,
					       monitor_va_base, false, &fail);
	if (rc != GL2_PT_OK) {
		gl2_pt_record_adopt_fail(pt, rc, fail.frame_pa, fail.fail_va, fail.pte,
					 0U, 0U, fail.reason, fail.level);
		return rc;
	}

	uint64_t root_va_base = gl2_pt_kern_va_base(root_level);

	rc = gl2_pt_adopt_claim_table(pt, root_pa, root_level, GL2_PT_ROOT_KERNEL, true, 0U);
	if (rc != GL2_PT_OK) {
		gl2_pt_record_adopt_fail(pt, rc, root_pa, root_va_base, 0ULL, 0U, 0U,
					 GL2_PT_ADOPT_REASON_TABLE_CLAIM, root_level);
		return rc;
	}

	/* Record adopt progress in per-CPU state so abort cleanup can roll back fully */
	cpu->adopt_root_pa = root_pa;
	cpu->adopt_root_level = (uint8_t)root_level;
	cpu->adopt_typed_count = 1ULL;
	cpu->adopt_leaves_done = 0ULL;
	__atomic_store_n(&cpu->adopt_in_progress, 1U, __ATOMIC_RELEASE);
	*fail_stage_out = 1U;

	/* Pass 1: iteratively discover and type every table page in the tree */
	stack[0].table_pa = root_pa;
	stack[0].va_base = root_va_base;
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
		uint32_t idx = wf->next_idx++;
		uint64_t slot_va = wf->va_base + ((uint64_t)idx << lvl_shift[wf->level]);
		uint64_t pte = tbl[idx];

		if (!(pte & GL2_PTE_VALID) || !(pte & GL2_PTE_TYPE_TABLE_PAGE))
			continue;

		if ((pte & GL2_PTE_HIGH_OA_MASK) || (pte & GL2_PTE_TABLE_ATTR_MASK)) {
			rc = GL2_PT_ERR_INVAL;
			gl2_pt_record_adopt_fail(pt, rc, wf->table_pa, slot_va, pte, 0U, 0U,
						 GL2_PT_ADOPT_REASON_TABLE_ATTR, wf->level);
			return rc;
		}

		uint64_t child_pa = pte & GL2_PTE_OA_MASK;
		uint32_t child_lvl = (uint32_t)wf->level + 1U;

		rc = gl2_pt_adopt_claim_table(pt, child_pa, child_lvl, GL2_PT_ROOT_KERNEL,
					      false, 1U);
		if (rc != GL2_PT_OK) {
			gl2_pt_record_adopt_fail(pt, rc, child_pa, slot_va, pte, 0U, 0U,
						 GL2_PT_ADOPT_REASON_TABLE_CLAIM, child_lvl);
			return rc;
		}

		cpu->adopt_typed_count++;
		if (child_lvl < 3U) {
			depth++;
			stack[depth].table_pa = child_pa;
			stack[depth].va_base = slot_va;
			stack[depth].next_idx = 0;
			stack[depth].max_entries = gl2_pt_max_entries(child_lvl);
			stack[depth].valid_cnt = 0;
			stack[depth].level = (uint8_t)child_lvl;
		}
	}

	/* Pass 2: validate all leaves, acquire refcounts, populate valid_cnt */
	uint64_t *frames = gl2_pt_frames(pt);

	*fail_stage_out = 2U;
	depth = 0;
	stack[0].table_pa = root_pa;
	stack[0].va_base = root_va_base;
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
		uint32_t idx = wf->next_idx++;
		uint64_t slot_va = wf->va_base + ((uint64_t)idx << lvl_shift[wf->level]);
		uint64_t pte = tbl[idx];

		if (!(pte & GL2_PTE_VALID))
			continue;

		wf->valid_cnt++;

		if (wf->level < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			uint64_t child_pa = pte & GL2_PTE_OA_MASK;
			uint32_t child_lvl = (uint32_t)wf->level + 1U;

			depth++;
			stack[depth].table_pa = child_pa;
			stack[depth].va_base = slot_va;
			stack[depth].next_idx = 0;
			stack[depth].max_entries = gl2_pt_max_entries(child_lvl);
			stack[depth].valid_cnt = 0;
			stack[depth].level = (uint8_t)child_lvl;
		} else {
			gl2_pt_adopt_fail_reset(&fail);
			rc = gl2_pt_validate_and_acquire_leaf(pt, wf->level, GL2_PT_ROOT_KERNEL,
							      pte, true, flags, &fail);
			if (rc != GL2_PT_OK) {
				uint64_t fail_pa = fail.frame_pa + (uint64_t)fail.insn_off;
				uint64_t fail_va = slot_va +
						   (fail.frame_idx << GL2_PT_PAGE_SHIFT) +
						   (uint64_t)fail.insn_off;

				gl2_pt_record_adopt_fail(pt, rc, fail_pa, fail_va, pte,
							 fail.rule_id, fail.insn,
							 fail.reason, wf->level);
				return rc;
			}
			cpu->adopt_leaves_done++;
		}
	}

	/* Freeze monitor upper-half window L3 page(s) and ancestor path slots */
	gl2_pt_adopt_fail_reset(&fail);
	rc = gl2_pt_process_monitor_window(pt, root_pa, root_level,
					   monitor_va_base, true, &fail);
	if (rc != GL2_PT_OK) {
		gl2_pt_record_adopt_fail(pt, rc, fail.frame_pa, fail.fail_va, fail.pte,
					 0U, 0U, fail.reason, fail.level);
		return rc;
	}
	return GL2_PT_OK;
}

GL2_PT_NOINLINE int64_t gl2_pt_fail_adopt_precond(struct gl2_pt_state *pt,
						  int64_t err, uint64_t root_pa)
{
	gl2_pt_record_adopt_precond_fail(pt, err, root_pa);
	return err;
}

GL2_PT_NOINLINE void gl2_pt_adopt_abort_rollback(struct gl2_pt_state *pt,
						 struct gl2_pt_cpu_state *cpu,
						 uint64_t root_pa, uint32_t root_level,
						 bool do_leaves)
{
	__atomic_store_n(&cpu->adopt_in_progress, 0U, __ATOMIC_RELEASE);
	if (do_leaves) {
		pt->frozen_path_count = 0;
		gl2_pt_adopt_rollback_leaves(pt, root_pa, root_level, cpu->adopt_leaves_done);
	}
	gl2_pt_adopt_finish_tables(pt, root_pa, root_level, cpu->adopt_typed_count, true);
	cpu->adopt_typed_count = 0;
	cpu->adopt_leaves_done = 0;
	__atomic_fetch_add(&pt->park_abort, 1U, __ATOMIC_RELEASE);
}

GL2_UNITY_LOCAL int64_t gl2_pt_activate_and_adopt(struct gl2_pt_state *pt, uint32_t cpu_id,
				  uint64_t root_pa, uint64_t flags,
				  uint64_t monitor_va_base)
{
	const uint64_t known_flags = GL2_PT_ADOPT_LEVEL_MASK | GL2_PT_ADOPT_KERNEL |
				     GL2_PT_ADOPT_PIN_ROOT | GL2_PT_ADOPT_ALLOW_MONITOR_GL;
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return GL2_PT_ERR_IO;
	if (gl2_pt_is_regs_mode(pt))
		return gl2_pt_fail_adopt_precond(pt, GL2_PT_ERR_OPNOTSUPP, root_pa);
	if (!gl2_pt_boot_ready(pt))
		return gl2_pt_fail_adopt_precond(pt, GL2_PT_ERR_NOSYS, root_pa);
	if (!__atomic_load_n(&pt->layout_set, __ATOMIC_ACQUIRE))
		return gl2_pt_fail_adopt_precond(pt, GL2_PT_ERR_IO, root_pa);
	if (!cpu || (flags & ~known_flags) != 0)
		return gl2_pt_fail_adopt_precond(pt, GL2_PT_ERR_INVAL, root_pa);
	/* Post-activation ADOPT is forbidden: new trees are built via RETYPE from zeroed pages */
	if (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0)
		return gl2_pt_fail_adopt_precond(pt, GL2_PT_ERR_BUSY, root_pa);

	uint32_t root_level = (uint32_t)(flags & GL2_PT_ADOPT_LEVEL_MASK);

	if (!(flags & GL2_PT_ADOPT_KERNEL) || root_level != pt->boot.kernel_root_level ||
	    (root_pa & GL2_PT_PAGE_MASK) != 0) {
		gl2_pt_record_adopt_fail(pt, GL2_PT_ERR_INVAL, root_pa, 0ULL, 0ULL, 0U, 0U,
					 GL2_PT_ADOPT_REASON_PRECOND, root_level);
		return GL2_PT_ERR_INVAL;
	}
	if (!gl2_pt_pa_in_ram(pt, root_pa)) {
		gl2_pt_record_adopt_fail(pt, GL2_PT_ERR_FAULT, root_pa, 0ULL, 0ULL, 0U, 0U,
					 GL2_PT_ADOPT_REASON_TABLE_CLAIM, root_level);
		return GL2_PT_ERR_FAULT;
	}

	gl2_pt_adopt_lock_acquire(pt, cpu_id);

	uint32_t other_cpus = __atomic_load_n(&pt->setup_cpu_mask, __ATOMIC_ACQUIRE) &
			      ~(1U << cpu_id);
	uint32_t parked = __atomic_load_n(&pt->parked_cpu_mask, __ATOMIC_ACQUIRE);

	if (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0 ||
	    (parked & other_cpus) != other_cpus) {
		gl2_pt_adopt_lock_release(pt);
		return gl2_pt_fail_adopt_precond(pt, GL2_PT_ERR_BUSY, root_pa);
	}

	uint32_t fail_stage = 0U;
	int rc = gl2_pt_adopt_stage1_tree(pt, cpu, root_pa, root_level, flags,
					  monitor_va_base, &fail_stage);
	if (rc != GL2_PT_OK) {
		if (fail_stage == 2U)
			goto fail_pass2;
		if (fail_stage == 1U)
			goto fail_pass1;
		gl2_pt_adopt_lock_release(pt);
		return rc;
	}

	uint64_t *frames = gl2_pt_frames(pt);

	/* Snapshot & pin inventoried SART boot entries and check live DARTs before activating */
	struct gl2_pt_dma_adopt_err derr = { 0 };

	rc = gl2_pt_dma_adopt_finalize_ex(pt, &derr);
	if (rc != GL2_PT_OK) {
		gl2_pt_record_adopt_fail(pt, rc, derr.pa_base, derr.detail, 0ULL,
					 derr.code, 0U, GL2_PT_ADOPT_REASON_DMA,
					 GL2_PT_ADOPT_LEVEL_NA);
		goto fail_pass2;
	}

	/* Pass 3: build immutable mon_hib_ttbr1 (non-fatal if absent), pin root, activate */
	pt->kernel_root_pa = root_pa;
	pt->monitor_va_base = monitor_va_base;
	(void)gl2_pt_hib_prepare_ttbr1(pt);

	if (flags & GL2_PT_ADOPT_PIN_ROOT) {
		uint64_t root_pfn = gl2_pt_pa_to_pfn(pt, root_pa);

		__atomic_fetch_add(&frames[root_pfn], 1ULL << GL2_FR_AUX_SHIFT, __ATOMIC_RELAXED);
	}

	__atomic_store_n(&cpu->adopt_in_progress, 0U, __ATOMIC_RELEASE);
	gl2_pt_adopt_finish_tables(pt, root_pa, root_level, cpu->adopt_typed_count, false);
	gl2_pt_tlbi_all(pt);
	__atomic_store_n(&pt->active, 1U, __ATOMIC_RELEASE);
	gl2_pt_clean_poc(pt, offsetof(struct gl2_pt_state, cpus));
	gl2_pt_clean_poc(&pt->dma, sizeof(pt->dma));
	gl2_pt_clean_poc(&pt->hib, offsetof(struct gl2_pt_hib_state, sha));
	if (pt->dma.mon_mmio_l3_pa != 0ULL)
		gl2_pt_clean_poc(gl2_pt_pa_to_va(pt, pt->dma.mon_mmio_l3_pa), GL2_PT_PAGE_SIZE);
	gl2_pt_adopt_lock_release(pt);
	return GL2_PT_OK;

fail_pass2:
	gl2_pt_adopt_abort_rollback(pt, cpu, root_pa, root_level, true);
	goto fail_done;
fail_pass1:
	gl2_pt_adopt_abort_rollback(pt, cpu, root_pa, root_level, false);
fail_done:
	cpu->adopt_root_pa = 0;
	cpu->adopt_root_level = 0;
	gl2_pt_adopt_lock_release(pt);
	return rc;
}

/* --- Operation 0x0104: RETYPE (ORDINARY <-> PT/S2/4K/64K, KERNEL_EXEC -> ORDINARY) --- */

static __attribute__((noinline)) int gl2_pt_retype_to_user_4k(struct gl2_pt_state *pt, struct gl2_pt_cpu_state *cpu,
				    uint64_t sub_pa, uint64_t pt_level, uint64_t pt_flags)
{
	if (pt_level > 3U || (pt_flags & ~GL2_PT_RETYPE_IS_ROOT) != 0)
		return GL2_PT_ERR_INVAL;
	if ((sub_pa & GL2_PT_4K_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint64_t frame_pa = sub_pa & ~GL2_PT_PAGE_MASK;

	if (!gl2_pt_pa_in_ram(pt, frame_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_pt_pa_to_pfn(pt, frame_pa);
	uint32_t sub_idx = (uint32_t)((sub_pa >> GL2_PT_4K_SHIFT) & 3U);
	bool is_root = (pt_flags & GL2_PT_RETYPE_IS_ROOT) != 0;
	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t cur = 0;
	uint64_t lock_bits = 0;

	/* Atomically acquire TYPE_LOCK (ORDINARY) or TYPE_LOCK|PT_LOCK (USER_4K_PT) */
	for (;;) {
		cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}
		uint32_t cur_type = gl2_fr_type(cur);

		if (cur_type == GL2_PT_FRAME_ORDINARY) {
			lock_bits = GL2_FR_TYPE_LOCK;
		} else if (cur_type == GL2_PT_FRAME_USER_4K_PT) {
			if (cur & GL2_FR_PT_LOCK) {
				gl2_pt_cpu_relax();
				continue;
			}
			lock_bits = GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK;
		} else {
			return gl2_fr_is_pt_type(cur_type) ? GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
		}

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, cur | lock_bits,
						false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
			break;
	}

	cpu->held_pfns[0] = pfn;
	cpu->held_lock_bits = (uint32_t)lock_bits;
	cpu->held_lock_count = 1U;

	if (gl2_fr_type(cur) == GL2_PT_FRAME_ORDINARY) {
		gl2_pt_seq_cst_fence(cur);
		if (gl2_fr_ref_cnt(cur) != 0 ||
		    gl2_pt_dma_sart_overlaps(pt, frame_pa, GL2_PT_PAGE_SIZE) ||
		    gl2_pt_dma_is_gpu_fw_mem(pt, frame_pa, GL2_PT_PAGE_SIZE)) {
			__atomic_fetch_and(&frames[pfn], ~lock_bits, __ATOMIC_RELEASE);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_BUSY;
		}
		gl2_pt_tlbi_all(pt);

		/* Entire 16 KiB frame must be zero-filled when entering USER_4K_PT */
		const uint64_t *words = (const uint64_t *)gl2_pt_pa_to_va(pt, frame_pa);

		if (!gl2_pt_words_all_zero(words, GL2_PT_ENTRIES_PER_PAGE)) {
			__atomic_fetch_and(&frames[pfn], ~lock_bits, __ATOMIC_RELEASE);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_INVAL;
		}

		uint64_t next = ((uint64_t)GL2_PT_FRAME_USER_4K_PT) << GL2_FR_TYPE_SHIFT;

		next = gl2_fr_4k_set_sub(next, sub_idx, (uint32_t)pt_level, is_root);
		__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
		cpu->held_lock_count = 0;
		return GL2_PT_OK;
	}

	/* Frame is already USER_4K_PT: activate an untyped 4 KiB sub-slot inside it */
	if (gl2_fr_4k_sub_is_typed(cur, sub_idx)) {
		__atomic_fetch_and(&frames[pfn], ~lock_bits, __ATOMIC_RELEASE);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_BUSY;
	}

	const uint64_t *sub_words = (const uint64_t *)gl2_pt_pa_to_va(pt, sub_pa);

	if (!gl2_pt_words_all_zero(sub_words, GL2_PT_4K_ENTRIES)) {
		__atomic_fetch_and(&frames[pfn], ~lock_bits, __ATOMIC_RELEASE);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}

	uint64_t next = gl2_fr_4k_set_sub(cur, sub_idx, (uint32_t)pt_level, is_root);

	next &= ~lock_bits;
	__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

static __attribute__((noinline)) int gl2_pt_retype_to_user_64k(struct gl2_pt_state *pt, struct gl2_pt_cpu_state *cpu,
				     uint64_t table_pa, uint64_t pt_level, uint64_t pt_flags)
{
	/* 64 KiB granule 48-bit VA uses levels 1..3 (no L0) */
	if (pt_level < 1U || pt_level > 3U || (pt_flags & ~GL2_PT_RETYPE_IS_ROOT) != 0)
		return GL2_PT_ERR_INVAL;
	if ((table_pa & GL2_PT_64K_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_range_in_ram(pt, table_pa, GL2_PT_64K_SIZE))
		return GL2_PT_ERR_FAULT;

	uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, table_pa);
	uint64_t *frames = gl2_pt_frames(pt);
	bool is_root = (pt_flags & GL2_PT_RETYPE_IS_ROOT) != 0;

	cpu->held_lock_bits = GL2_FR_TYPE_LOCK;
	cpu->held_lock_count = 0;
	for (uint32_t q = 0; q < (uint32_t)GL2_PT_64K_FRAMES; q++) {
		uint64_t cur = gl2_pt_lock_type_frame(pt, base_pfn + q);

		cpu->held_pfns[cpu->held_lock_count++] = base_pfn + q;
		uint32_t cur_type = gl2_fr_type(cur);

		gl2_pt_seq_cst_fence(cur);
		if (cur_type != GL2_PT_FRAME_ORDINARY || gl2_fr_ref_cnt(cur) != 0 ||
		    gl2_pt_dma_sart_overlaps(pt, pt->boot.ram_base + ((base_pfn + q) << GL2_PT_PAGE_SHIFT),
					     GL2_PT_PAGE_SIZE) ||
		    gl2_pt_dma_is_gpu_fw_mem(pt, pt->boot.ram_base + ((base_pfn + q) << GL2_PT_PAGE_SHIFT),
					     GL2_PT_PAGE_SIZE)) {
			int err = (cur_type == GL2_PT_FRAME_ORDINARY || gl2_fr_is_pt_type(cur_type)) ?
				  GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
			while (cpu->held_lock_count > 0) {
				cpu->held_lock_count--;
				gl2_pt_unlock_type_frame(pt, cpu->held_pfns[cpu->held_lock_count]);
			}
			return err;
		}
	}

	gl2_pt_tlbi_all(pt);

	const uint64_t *words = (const uint64_t *)gl2_pt_pa_to_va(pt, table_pa);

	if (!gl2_pt_words_all_zero(words, GL2_PT_64K_ENTRIES)) {
		while (cpu->held_lock_count > 0) {
			cpu->held_lock_count--;
			gl2_pt_unlock_type_frame(pt, cpu->held_pfns[cpu->held_lock_count]);
		}
		return GL2_PT_ERR_INVAL;
	}

	/* Write tail records first, then head record releasing TYPE_LOCK */
	uint64_t tail_fr = gl2_fr_make(GL2_PT_FRAME_USER_64K_PT, (uint32_t)pt_level,
				       1U, false, 0U, 0U, 0U);
	uint64_t head_fr = gl2_fr_make(GL2_PT_FRAME_USER_64K_PT, (uint32_t)pt_level,
				       0U, is_root, 0U, 0U, 0U);

	for (uint32_t q = 1; q < (uint32_t)GL2_PT_64K_FRAMES; q++)
		__atomic_store_n(&frames[base_pfn + q], tail_fr, __ATOMIC_RELEASE);
	__atomic_store_n(&frames[base_pfn], head_fr, __ATOMIC_RELEASE);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

static int64_t gl2_pt_retype_inner(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t page_pa, uint64_t new_type,
				   uint64_t pt_level, uint64_t pt_flags)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (gl2_pt_is_regs_mode(pt))
		return GL2_PT_ERR_OPNOTSUPP;
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (gl2_pt_cpu_is_parked_sleep(cpu))
		return GL2_PT_ERR_PERM;

	if (new_type == GL2_PT_FRAME_DART_PT)
		return gl2_pt_dma_retype_to_dart_pt(pt, cpu_id, page_pa, pt_level, pt_flags);
	if (new_type == GL2_PT_FRAME_NVMMU_TCB)
		return gl2_pt_dma_retype_to_nvmmu_tcb(pt, cpu_id, page_pa, pt_level, pt_flags);
	if (new_type == GL2_PT_FRAME_GPU_UAT_PT)
		return gl2_pt_dma_retype_to_uat_pt(pt, cpu_id, page_pa, pt_level, pt_flags);
	if (gl2_fr_is_dma_reserved_type((uint32_t)new_type))
		return GL2_PT_ERR_NOSYS;
	if (new_type == GL2_PT_FRAME_USER_4K_PT)
		return gl2_pt_retype_to_user_4k(pt, cpu, page_pa, pt_level, pt_flags);
	if (new_type == GL2_PT_FRAME_USER_64K_PT)
		return gl2_pt_retype_to_user_64k(pt, cpu, page_pa, pt_level, pt_flags);

	if (new_type == GL2_PT_FRAME_PT || new_type == GL2_PT_FRAME_S2_PT) {
		if ((page_pa & GL2_PT_PAGE_MASK) != 0)
			return GL2_PT_ERR_INVAL;
		if (!gl2_pt_pa_in_ram(pt, page_pa))
			return GL2_PT_ERR_FAULT;
		if (pt_level > 3U)
			return GL2_PT_ERR_INVAL;

		uint64_t pfn = gl2_pt_pa_to_pfn(pt, page_pa);
		uint64_t *frames = gl2_pt_frames(pt);
		uint32_t root_kind = 0U;
		bool is_root = (pt_flags & GL2_PT_RETYPE_IS_ROOT) != 0;

		if (new_type == GL2_PT_FRAME_PT) {
			if ((pt_flags & ~(GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT)) != 0)
				return GL2_PT_ERR_INVAL;
			root_kind = (pt_flags & GL2_PT_RETYPE_KERNEL) ?
				    GL2_PT_ROOT_KERNEL : GL2_PT_ROOT_USER;
			if (is_root) {
				uint32_t req_lvl = (root_kind == GL2_PT_ROOT_KERNEL) ?
						   pt->boot.kernel_root_level :
						   pt->boot.user_root_level;
				if (pt_level != req_lvl)
					return GL2_PT_ERR_INVAL;
			}
		} else {
			/* Stage-2 PT: only IS_ROOT flag is valid (no KERNEL root kind) */
			if ((pt_flags & ~GL2_PT_RETYPE_IS_ROOT) != 0)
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
			return gl2_fr_is_pt_type(cur_type) ?
			       GL2_PT_ERR_BUSY : GL2_PT_ERR_ACCES;
		}
		gl2_pt_seq_cst_fence(cur);
		if (gl2_fr_ref_cnt(cur) != 0 ||
		    gl2_pt_dma_sart_overlaps(pt, page_pa, GL2_PT_PAGE_SIZE) ||
		    gl2_pt_dma_is_gpu_fw_mem(pt, page_pa, GL2_PT_PAGE_SIZE)) {
			gl2_pt_unlock_type_frame(pt, pfn);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_BUSY;
		}

		gl2_pt_tlbi_all(pt);

		const uint64_t *words = (const uint64_t *)gl2_pt_pa_to_va(pt, page_pa);

		if (!gl2_pt_words_all_zero(words, GL2_PT_ENTRIES_PER_PAGE)) {
			gl2_pt_unlock_type_frame(pt, pfn);
			cpu->held_lock_count = 0;
			return GL2_PT_ERR_INVAL;
		}

		uint64_t next = gl2_fr_make((uint32_t)new_type, (uint32_t)pt_level,
					    root_kind, is_root, 0U, 0U, 0U);

		__atomic_store_n(&frames[pfn], next, __ATOMIC_RELEASE);
		cpu->held_lock_count = 0;
		return GL2_PT_OK;
	}

	if (new_type == GL2_PT_FRAME_ORDINARY) {
		if (pt_level != 0 || pt_flags != 0)
			return GL2_PT_ERR_INVAL;
		if ((page_pa & GL2_PT_4K_MASK) != 0)
			return GL2_PT_ERR_INVAL;

		uint64_t frame_pa = page_pa & ~GL2_PT_PAGE_MASK;

		if (!gl2_pt_pa_in_ram(pt, frame_pa))
			return GL2_PT_ERR_FAULT;

		uint64_t pfn = gl2_pt_pa_to_pfn(pt, frame_pa);
		uint64_t *frames = gl2_pt_frames(pt);
		uint64_t peek = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);
		uint32_t ptype = gl2_fr_type(peek);

		/* Only USER_4K_PT accepts a non-16 KiB-aligned sub-table address */
		if (ptype != GL2_PT_FRAME_USER_4K_PT && (page_pa & GL2_PT_PAGE_MASK) != 0)
			return GL2_PT_ERR_INVAL;

		if (ptype == GL2_PT_FRAME_DART_PT)
			return gl2_pt_dma_retype_from_dart_pt(pt, cpu_id, page_pa);
		if (ptype == GL2_PT_FRAME_NVMMU_TCB)
			return gl2_pt_dma_retype_from_nvmmu_tcb(pt, cpu_id, page_pa);
		if (ptype == GL2_PT_FRAME_GPU_UAT_PT)
			return gl2_pt_dma_retype_from_uat_pt(pt, cpu_id, page_pa);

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
				return GL2_PT_ERR_BUSY;
			}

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

		uint32_t cur_type = gl2_fr_type(cur);

		if (cur_type == GL2_PT_FRAME_USER_64K_PT) {
			if ((page_pa & GL2_PT_64K_MASK) != 0 ||
			    !gl2_pt_range_in_ram(pt, page_pa, GL2_PT_64K_SIZE)) {
				gl2_pt_unlock_pt_for_retype(pt, pfn);
				return GL2_PT_ERR_INVAL;
			}
			cpu->held_pfns[0] = pfn;
			cpu->held_lock_bits = GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK;
			cpu->held_lock_count = 1U;

			uint32_t total_valid = gl2_fr_valid_cnt(cur);

			for (uint32_t q = 1; q < (uint32_t)GL2_PT_64K_FRAMES; q++) {
				uint64_t tfr = gl2_pt_lock_type_frame(pt, pfn + q);

				cpu->held_pfns[cpu->held_lock_count++] = pfn + q;
				total_valid += gl2_fr_valid_cnt(tfr);
			}

			if (gl2_fr_ref_cnt(cur) != 0 ||
			    gl2_fr_aux_cnt(cur) != 0 ||
			    total_valid != 0) {
				for (uint32_t q = (uint32_t)GL2_PT_64K_FRAMES - 1U; q >= 1U; q--)
					gl2_pt_unlock_type_frame(pt, pfn + q);
				gl2_pt_unlock_pt_for_retype(pt, pfn);
				cpu->held_lock_count = 0;
				return GL2_PT_ERR_BUSY;
			}

			gl2_pt_tlbi_all(pt);

			uint64_t ord = gl2_fr_make(GL2_PT_FRAME_ORDINARY, 0, 0, false, 0, 0, 0);

			for (uint32_t q = (uint32_t)GL2_PT_64K_FRAMES; q > 0; q--)
				__atomic_store_n(&frames[pfn + (q - 1U)], ord, __ATOMIC_RELEASE);
			cpu->held_lock_count = 0;
			return GL2_PT_OK;
		}

		cpu->held_pfns[0] = pfn;
		cpu->held_lock_bits = GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK;
		cpu->held_lock_count = 1U;

		if (cur_type == GL2_PT_FRAME_USER_4K_PT && (page_pa & GL2_PT_PAGE_MASK) != 0) {
			uint32_t sub_idx = (uint32_t)((page_pa >> GL2_PT_4K_SHIFT) & 3U);

			if (!gl2_fr_4k_sub_is_typed(cur, sub_idx)) {
				gl2_pt_unlock_pt_for_retype(pt, pfn);
				cpu->held_lock_count = 0;
				return GL2_PT_ERR_INVAL;
			}
		}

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

GL2_UNITY_LOCAL int64_t gl2_pt_retype(struct gl2_pt_state *pt, uint32_t cpu_id,
		      uint64_t page_pa, uint64_t new_type,
		      uint64_t pt_level, uint64_t pt_flags)
{
	int64_t rc = gl2_pt_retype_inner(pt, cpu_id, page_pa, new_type, pt_level, pt_flags);

	if (rc == GL2_PT_OK && __atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_on_mutation(pt);
	return rc;
}

/* --- Table geometry helper shared by WRITE/XCHG/CMPXCHG/BATCH/RANGE --- */

struct gl2_pt_table_info {
	uint32_t table_type;
	uint32_t root_kind;
	uint32_t max_entries;
};

#ifdef GL2_PTMON_BLOB
static __attribute__((noinline)) int
#else
static inline __attribute__((always_inline)) int
#endif
gl2_pt_table_check_and_info(uint64_t fr, uint64_t table_pa,
			    uint32_t expected_level,
			    struct gl2_pt_table_info *info)
{
	uint32_t type = gl2_fr_type(fr);

	if (type == GL2_PT_FRAME_USER_4K_PT) {
		if ((table_pa & GL2_PT_4K_MASK) != 0)
			return GL2_PT_ERR_INVAL;
		uint32_t sub = (uint32_t)((table_pa >> GL2_PT_4K_SHIFT) & 3U);

		if (!gl2_fr_4k_sub_is_typed(fr, sub) ||
		    gl2_fr_4k_sub_level(fr, sub) != expected_level)
			return GL2_PT_ERR_INVAL;
		info->table_type = type;
		info->root_kind = GL2_PT_ROOT_USER;
		info->max_entries = GL2_PT_4K_ENTRIES;
		return GL2_PT_OK;
	}

	if (type == GL2_PT_FRAME_USER_64K_PT) {
		if ((table_pa & GL2_PT_64K_MASK) != 0 ||
		    (fr & GL2_FR_64K_TAIL) != 0 ||
		    expected_level < 1U ||
		    gl2_fr_level(fr) != expected_level)
			return GL2_PT_ERR_INVAL;
		info->table_type = type;
		info->root_kind = GL2_PT_ROOT_USER;
		info->max_entries = (expected_level == 1U) ?
				    GL2_PT_64K_L1_ENTRIES : GL2_PT_64K_ENTRIES;
		return GL2_PT_OK;
	}

	if ((table_pa & GL2_PT_PAGE_MASK) != 0 || gl2_fr_level(fr) != expected_level)
		return GL2_PT_ERR_INVAL;
	info->table_type = type;
	info->root_kind = (type == GL2_PT_FRAME_PT) ? gl2_fr_root_kind(fr) : GL2_PT_ROOT_USER;
	info->max_entries = gl2_pt_max_entries(expected_level);
	return GL2_PT_OK;
}

static inline uint64_t gl2_pt_valid_cnt_pfn(uint32_t table_type, uint64_t head_pfn,
					    uint32_t index)
{
	return (table_type == GL2_PT_FRAME_USER_64K_PT) ?
	       (head_pfn + ((uint64_t)index >> 11)) : head_pfn;
}

/*
 * Fast-path equivalence predicate for L3 single-frame writable leaf updates
 * (e.g. user fork COW wrprotect, access/dirty updates, mprotect, Stage-2
 * dirty updates) while the caller holds GL2_FR_PT_LOCK on the table page.
 *
 * When both old_pte (already validated and installed in this table) and
 * new_pte are valid, non-contiguous, 48-bit-OA L3 page leaves targeting the
 * exact same 16 KiB RAM frame with writable-ORDINARY semantics (and neither
 * kernel-exec nor GL-exec for Stage-1):
 *   - old_pte already holds a verified writable ref_cnt >= 1 on that frame,
 *     so the frame is guaranteed GL2_PT_FRAME_ORDINARY (and non-frozen for S2)
 *     and cannot change type while PT_LOCK holds old_pte in place.
 *   - Hardware AF (bit 10) or Stage-2 DBM->S2AP_WRITE updates cannot change
 *     OA, VALID, TYPE, CONT, HIGH_OA, or writable-ref membership.
 *   - Net frame ref_cnt delta is 0 and valid_cnt delta is 0, avoiding both
 *     frame-table CAS operations and the cold frame-table cache miss.
 */
#ifdef GL2_PTMON_BLOB
static __attribute__((noinline)) bool
#else
static inline __attribute__((always_inline)) bool
#endif
gl2_pt_can_reuse_l3_wref(const struct gl2_pt_state *pt,
			 uint32_t table_type,
			 uint32_t level,
			 uint64_t old_pte,
			 uint64_t new_pte)
{
#ifdef GL2_PT_HOST
	if (gl2_pt_host_disable_wref_fastpath)
		return false;
#endif
	const uint64_t req = GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	const uint64_t bad = GL2_PTE_HIGH_OA_MASK | GL2_PTE_CONT;

	if (level != 3U)
		return false;
	if (((old_pte | new_pte) & bad) != 0ULL)
		return false;
	if ((old_pte & req) != req || (new_pte & req) != req)
		return false;

	uint64_t pa = new_pte & GL2_PTE_OA_MASK;

	if ((old_pte & GL2_PTE_OA_MASK) != pa || !gl2_pt_pa_in_ram(pt, pa))
		return false;

	if (table_type == GL2_PT_FRAME_S2_PT) {
		const uint64_t s2w = GL2_S2PTE_WRITE | GL2_PTE_DBM;

		if ((old_pte & s2w) != 0ULL && (new_pte & s2w) != 0ULL) {
#ifdef GL2_PT_HOST
			gl2_pt_host_wref_reuse_hits++;
#endif
			return true;
		}
		return false;
	}

	if (table_type != GL2_PT_FRAME_PT && table_type != GL2_PT_FRAME_USER_4K_PT)
		return false;

	struct gl2_pt_leaf_perm op = gl2_pt_decode_leaf_perm(pt, old_pte);

	if (!op.writable || op.k_exec || (op.g_rwx & GL2_SPRR_X))
		return false;

	struct gl2_pt_leaf_perm np = gl2_pt_decode_leaf_perm(pt, new_pte);

	if (!np.writable || np.k_exec || (np.g_rwx & GL2_SPRR_X))
		return false;

#ifdef GL2_PT_HOST
	gl2_pt_host_wref_reuse_hits++;
#endif
	return true;
}

/* --- Operations 0x0105, 0x0107, 0x0108: WRITE_ENTRY, XCHG_ENTRY, CMPXCHG_ENTRY --- */

#ifdef GL2_PTMON_UNITY
static __attribute__((noinline)) int64_t
gl2_pt_xchg_common(struct gl2_pt_state *pt, uint32_t cpu_id,
		   uint64_t table_pa, uint64_t index,
		   uint64_t expected_old_pte, uint64_t new_pte,
		   uint64_t expected_level, bool is_cmpxchg,
		   uint64_t *old_pte_out) __asm__("gl2_pt_xchg_entry");
static __attribute__((noinline)) int64_t
#else
static inline __attribute__((always_inline)) int64_t
#endif
gl2_pt_xchg_common(struct gl2_pt_state *pt, uint32_t cpu_id,
		   uint64_t table_pa, uint64_t index,
		   uint64_t expected_old_pte, uint64_t new_pte,
		   uint64_t expected_level, bool is_cmpxchg,
		   uint64_t *old_pte_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (old_pte_out)
		*old_pte_out = 0;
	if (gl2_pt_is_regs_mode(pt))
		return GL2_PT_ERR_OPNOTSUPP;
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (gl2_pt_cpu_is_parked_sleep(cpu))
		return GL2_PT_ERR_PERM;
	if (is_cmpxchg && __atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_on_mutation(pt);
	if (expected_level > 3U || (table_pa & GL2_PT_4K_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint64_t frame_pa = table_pa & ~GL2_PT_PAGE_MASK;

	if (!gl2_pt_pa_in_ram(pt, frame_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_pt_pa_to_pfn(pt, frame_pa);
	uint64_t *tbl = (uint64_t *)gl2_pt_pa_to_va(pt, table_pa);

	/* Overlap cold frame-table and page-table cache misses before PT_LOCK */
	gl2_pt_prefetch_w(&gl2_pt_frames(pt)[pfn]);
	if (index < GL2_PT_64K_ENTRIES)
		gl2_pt_prefetch_w(&tbl[index]);
	gl2_pt_prefetch_pte_target(pt, new_pte);

	uint64_t fr = 0;
	int rc = gl2_pt_lock_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK)
		return rc;

	cpu->held_pfns[0] = pfn;
	cpu->held_valid_deltas[0] = 0;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	struct gl2_pt_table_info info;

	rc = gl2_pt_table_check_and_info(fr, table_pa, (uint32_t)expected_level, &info);
	if (rc != GL2_PT_OK || index >= info.max_entries) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_INVAL;
	}

	if (info.table_type == GL2_PT_FRAME_PT &&
	    expected_level < 3U && info.root_kind == GL2_PT_ROOT_KERNEL &&
	    gl2_pt_is_frozen_path_slot(pt, table_pa, (uint32_t)index)) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_ACCES;
	}

	uint64_t cur_pte = __atomic_load_n(&tbl[index], __ATOMIC_RELAXED);

	if (is_cmpxchg && cur_pte != expected_old_pte) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (old_pte_out)
			*old_pte_out = cur_pte;
		return GL2_PT_ERR_AGAIN;
	}

	/*
	 * Fast path: same-frame L3 writable leaf update reuses old_pte's
	 * verified ORDINARY writable refcount (net ref delta = 0, valid delta = 0).
	 */
	if (expected_level == 3U && (new_pte & GL2_PTE_VALID) &&
	    gl2_pt_can_reuse_l3_wref(pt, info.table_type, 3U, cur_pte, new_pte)) {
		uint64_t old_pte = expected_old_pte;

		if (is_cmpxchg) {
			if (!__atomic_compare_exchange_n(&tbl[index], &old_pte, new_pte,
							 false, __ATOMIC_ACQ_REL,
							 __ATOMIC_RELAXED)) {
				gl2_pt_unlock_pt_frame(pt, pfn);
				cpu->held_lock_count = 0;
				if (old_pte_out)
					*old_pte_out = old_pte;
				return GL2_PT_ERR_AGAIN;
			}
		} else {
			old_pte = __atomic_exchange_n(&tbl[index], new_pte, __ATOMIC_ACQ_REL);
		}
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		if (!is_cmpxchg && __atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
			gl2_pt_hib_on_mutation(pt);
		if (old_pte_out)
			*old_pte_out = old_pte;
		return GL2_PT_OK;
	}

	rc = gl2_pt_validate_and_acquire_entry(pt, info.table_type, (uint32_t)expected_level,
					       info.root_kind, new_pte);
	if (rc != GL2_PT_OK) {
		gl2_pt_unlock_pt_frame(pt, pfn);
		cpu->held_lock_count = 0;
		return rc;
	}

	uint64_t old_pte = expected_old_pte;

	if (is_cmpxchg) {
		if (!__atomic_compare_exchange_n(&tbl[index], &old_pte, new_pte,
						 false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
			gl2_pt_release_entry(pt, info.table_type, (uint32_t)expected_level,
					     new_pte);
			gl2_pt_unlock_pt_frame(pt, pfn);
			cpu->held_lock_count = 0;
			if (old_pte_out)
				*old_pte_out = old_pte;
			return GL2_PT_ERR_AGAIN;
		}
	} else {
		old_pte = __atomic_exchange_n(&tbl[index], new_pte, __ATOMIC_ACQ_REL);
	}

	int32_t valid_delta = ((new_pte & GL2_PTE_VALID) ? 1 : 0) -
			      ((old_pte & GL2_PTE_VALID) ? 1 : 0);

	gl2_pt_release_entry(pt, info.table_type, (uint32_t)expected_level, old_pte);

	gl2_pt_unlock_pt_frame_with_valid(pt, pfn,
					  gl2_pt_valid_cnt_pfn(info.table_type, pfn,
							       (uint32_t)index),
					  valid_delta);
	cpu->held_lock_count = 0;
	if (!is_cmpxchg && __atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_note_xchg(pt, cpu_id, info.table_type, (uint32_t)expected_level,
				     info.root_kind, table_pa, (uint32_t)index,
				     old_pte, new_pte);

	if (old_pte_out)
		*old_pte_out = old_pte;
	return GL2_PT_OK;
}

#ifdef GL2_PTMON_UNITY
static inline int64_t gl2_pt_xchg_entry_wrap(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t table_pa, uint64_t index,
			  uint64_t new_pte, uint64_t expected_level,
			  uint64_t *old_pte_out)
{
	return gl2_pt_xchg_common(pt, cpu_id, table_pa, index, 0ULL, new_pte,
				  expected_level, false, old_pte_out);
}
#define gl2_pt_xchg_entry gl2_pt_xchg_entry_wrap
#else
GL2_UNITY_LOCAL int64_t gl2_pt_xchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t table_pa, uint64_t index,
			  uint64_t new_pte, uint64_t expected_level,
			  uint64_t *old_pte_out)
{
	return gl2_pt_xchg_common(pt, cpu_id, table_pa, index, 0ULL, new_pte,
				  expected_level, false, old_pte_out);
}
#endif

GL2_UNITY_HELPER int64_t gl2_pt_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t table_pa, uint64_t index,
			   uint64_t new_pte, uint64_t expected_level)
{
	return gl2_pt_xchg_entry(pt, cpu_id, table_pa, index, new_pte,
				 expected_level, NULL);
}

GL2_UNITY_HELPER int64_t gl2_pt_cmpxchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t table_pa, uint64_t index,
			     uint64_t expected_old_pte, uint64_t new_pte,
			     uint64_t expected_level, uint64_t *actual_old_out)
{
	return gl2_pt_xchg_common(pt, cpu_id, table_pa, index, expected_old_pte,
				  new_pte, expected_level, true, actual_old_out);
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

GL2_UNITY_LOCAL int64_t gl2_pt_write_batch(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t batch_pa, uint64_t count,
			   uint64_t flags, uint64_t *failed_idx_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (failed_idx_out)
		*failed_idx_out = 0;
	if (gl2_pt_is_regs_mode(pt))
		return GL2_PT_ERR_OPNOTSUPP;
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (gl2_pt_cpu_is_parked_sleep(cpu))
		return GL2_PT_ERR_PERM;
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_on_mutation(pt);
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
	const void *src_va = gl2_pt_pa_to_va(pt, batch_pa);

#ifdef GL2_PTMON_BLOB
	memcpy(cpu->batch_entries, src_va, (size_t)batch_bytes);
#else
	const uint8_t *src = (const uint8_t *)src_va;
	uint8_t *dst = (uint8_t *)cpu->batch_entries;

	for (uint64_t b = 0; b < batch_bytes; b++)
		dst[b] = src[b];
#endif

	uint64_t uniq_pfns[GL2_PT_MAX_BATCH];
	uint64_t uniq_fr[GL2_PT_MAX_BATCH];
	uint8_t entry_uniq[GL2_PT_MAX_BATCH];
	uint32_t n_uniq = 0;
	uint32_t n = (uint32_t)count;
	uint64_t last_frame_pa = UINT64_MAX;

	for (uint32_t i = 0; i < n; i++) {
		const struct gl2_pt_batch_entry *e = &cpu->batch_entries[i];

		if (e->expected_level > 3U || (e->table_pa & GL2_PT_4K_MASK) != 0) {
			if (failed_idx_out)
				*failed_idx_out = i;
			return GL2_PT_ERR_INVAL;
		}
		uint64_t frame_pa = e->table_pa & ~GL2_PT_PAGE_MASK;

		if (frame_pa == last_frame_pa)
			continue;
		if (!gl2_pt_pa_in_ram(pt, frame_pa)) {
			if (failed_idx_out)
				*failed_idx_out = i;
			return GL2_PT_ERR_FAULT;
		}
		last_frame_pa = frame_pa;

		uint64_t pfn = gl2_pt_pa_to_pfn(pt, frame_pa);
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

	/* Prefetch all unique table frame records before ascending-PFN locking */
	for (uint32_t u = 0; u < n_uniq; u++)
		gl2_pt_prefetch_w(&frames[uniq_pfns[u]]);

	/* Acquire PT_LOCK (refuses non-PT and GL2_FR_FROZEN pages) in ascending PFN order */
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 0;
	for (uint32_t u = 0; u < n_uniq; u++) {
		int rc = gl2_pt_lock_pt_frame(pt, uniq_pfns[u], &uniq_fr[u]);

		if (rc != GL2_PT_OK) {
			for (uint32_t i = 0; i < n; i++) {
				uint64_t fp = cpu->batch_entries[i].table_pa & ~GL2_PT_PAGE_MASK;

				if (gl2_pt_pa_to_pfn(pt, fp) == uniq_pfns[u]) {
					if (failed_idx_out)
						*failed_idx_out = i;
					break;
				}
			}
			gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
			return rc;
		}
		cpu->held_valid_deltas[cpu->held_lock_count] = 0;
		cpu->held_pfns[cpu->held_lock_count++] = uniq_pfns[u];
	}

	/* Verify geometry, expected_level, index, and frozen path slots before any mutation */
	uint64_t cached_table_pa = UINT64_MAX;
	uint32_t cached_level = UINT32_MAX;
	uint32_t cached_u = 0;
	struct gl2_pt_table_info cached_info = { 0, 0, 0 };

	for (uint32_t i = 0; i < n; i++) {
		const struct gl2_pt_batch_entry *e = &cpu->batch_entries[i];

		if (e->table_pa != cached_table_pa || e->expected_level != cached_level) {
			uint64_t pfn = gl2_pt_pa_to_pfn(pt, e->table_pa & ~GL2_PT_PAGE_MASK);
			uint32_t u = 0;

			if (n_uniq > 1U) {
				while (u < n_uniq && uniq_pfns[u] != pfn)
					u++;
			}
			if (gl2_pt_table_check_and_info(uniq_fr[u], e->table_pa,
							e->expected_level,
							&cached_info) != GL2_PT_OK) {
				if (failed_idx_out)
					*failed_idx_out = i;
				gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
				return GL2_PT_ERR_INVAL;
			}
			cached_table_pa = e->table_pa;
			cached_level = e->expected_level;
			cached_u = u;
		}

		entry_uniq[i] = (uint8_t)cached_u;
		if (e->index >= cached_info.max_entries) {
			if (failed_idx_out)
				*failed_idx_out = i;
			gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
			return GL2_PT_ERR_INVAL;
		}
		if (cached_info.table_type == GL2_PT_FRAME_PT &&
		    e->expected_level < 3U &&
		    cached_info.root_kind == GL2_PT_ROOT_KERNEL &&
		    gl2_pt_is_frozen_path_slot(pt, e->table_pa, e->index)) {
			if (failed_idx_out)
				*failed_idx_out = i;
			gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
			return GL2_PT_ERR_ACCES;
		}
	}

	/* Phase A: validate, acquire refs, write slots; roll back in reverse on error */
	uint32_t reused_mask = 0U;
	uint64_t a_table_pa = UINT64_MAX;
	uint64_t *a_tbl = NULL;
	uint32_t a_u = UINT32_MAX;
	uint32_t a_type = 0;
	uint32_t a_root_kind = 0;

	if (n > 0U)
		gl2_pt_prefetch_pte_target(pt, cpu->batch_entries[0].new_pte);
	if (n > 1U)
		gl2_pt_prefetch_pte_target(pt, cpu->batch_entries[1].new_pte);

	for (uint32_t i = 0; i < n; i++) {
		const struct gl2_pt_batch_entry *e = &cpu->batch_entries[i];
		uint32_t u = entry_uniq[i];

		if (i + 2U < n)
			gl2_pt_prefetch_pte_target(pt, cpu->batch_entries[i + 2U].new_pte);

		if (u != a_u) {
			uint64_t fr = uniq_fr[u];

			a_u = u;
			a_type = gl2_fr_type(fr);
			a_root_kind = (a_type == GL2_PT_FRAME_PT) ?
				      gl2_fr_root_kind(fr) : GL2_PT_ROOT_USER;
		}
		if (e->table_pa != a_table_pa) {
			a_table_pa = e->table_pa;
			a_tbl = (uint64_t *)gl2_pt_pa_to_va(pt, a_table_pa);
		}

		bool reused = false;

		if (e->expected_level == 3U && (e->new_pte & GL2_PTE_VALID)) {
			uint64_t cur_pte = __atomic_load_n(&a_tbl[e->index], __ATOMIC_RELAXED);

			if (gl2_pt_can_reuse_l3_wref(pt, a_type, 3U, cur_pte, e->new_pte)) {
				reused = true;
				reused_mask |= (1U << i);
			}
		}

		if (!reused) {
			int rc = gl2_pt_validate_and_acquire_entry(pt, a_type, e->expected_level,
								   a_root_kind, e->new_pte);
			if (rc != GL2_PT_OK) {
				for (uint32_t j = i; j > 0; j--) {
					uint32_t idx_j = j - 1U;
					const struct gl2_pt_batch_entry *ej =
						&cpu->batch_entries[idx_j];
					uint32_t ju = entry_uniq[idx_j];
					uint32_t jtype = gl2_fr_type(uniq_fr[ju]);
					uint64_t *jtbl = (uint64_t *)gl2_pt_pa_to_va(pt,
										     ej->table_pa);
					uint64_t old_p = cpu->batch_old_ptes[idx_j];

					__atomic_store_n(&jtbl[ej->index], old_p, __ATOMIC_RELEASE);
					if (jtype == GL2_PT_FRAME_USER_64K_PT) {
						gl2_pt_adjust_valid_cnt(pt,
							gl2_pt_valid_cnt_pfn(jtype, uniq_pfns[ju],
									     ej->index),
							(ej->new_pte & GL2_PTE_VALID) != 0,
							(old_p & GL2_PTE_VALID) != 0);
					} else {
						int16_t d = (int16_t)(((old_p & GL2_PTE_VALID) ? 1 : 0) -
								      ((ej->new_pte & GL2_PTE_VALID) ? 1 : 0));
						cpu->held_valid_deltas[ju] =
							(int16_t)(cpu->held_valid_deltas[ju] + d);
					}
					if ((reused_mask & (1U << idx_j)) == 0U)
						gl2_pt_release_entry(pt, jtype, ej->expected_level,
								     ej->new_pte);
				}
				gl2_pt_unlock_batch_pfns(pt, cpu, cpu->held_lock_count);
				if (failed_idx_out)
					*failed_idx_out = i;
				return rc;
			}
		}

		uint64_t old_pte = __atomic_exchange_n(&a_tbl[e->index], e->new_pte,
						       __ATOMIC_ACQ_REL);

		cpu->batch_old_ptes[i] = old_pte;
		if (a_type == GL2_PT_FRAME_USER_64K_PT) {
			gl2_pt_adjust_valid_cnt(pt,
						gl2_pt_valid_cnt_pfn(a_type, uniq_pfns[u],
								     e->index),
						(old_pte & GL2_PTE_VALID) != 0,
						(e->new_pte & GL2_PTE_VALID) != 0);
		} else {
			int16_t d = (int16_t)(((e->new_pte & GL2_PTE_VALID) ? 1 : 0) -
					      ((old_pte & GL2_PTE_VALID) ? 1 : 0));
			/* Tracked in per-CPU state so gl2_pt_abort_cleanup keeps valid_cnt exact */
			cpu->held_valid_deltas[u] = (int16_t)(cpu->held_valid_deltas[u] + d);
		}
	}

	/* Phase B: release all displaced old_pte references (skipping reused L3 wrefs) */
	for (uint32_t i = 0; i < n; i++) {
		if (i + 2U < n && (reused_mask & (1U << (i + 2U))) == 0U)
			gl2_pt_prefetch_pte_target(pt, cpu->batch_old_ptes[i + 2U]);
		if ((reused_mask & (1U << i)) != 0U)
			continue;

		uint64_t old_pte = cpu->batch_old_ptes[i];

		if (!(old_pte & GL2_PTE_VALID))
			continue;

		const struct gl2_pt_batch_entry *e = &cpu->batch_entries[i];
		uint32_t u = entry_uniq[i];

		gl2_pt_release_entry(pt, gl2_fr_type(uniq_fr[u]), e->expected_level, old_pte);
	}

	/* Fold accumulated valid_cnt deltas into PT_LOCK unlock (1 atomic per unique frame) */
	for (uint32_t u = n_uniq; u > 0; u--) {
		uint32_t idx_u = u - 1U;
		int32_t vd = (int32_t)cpu->held_valid_deltas[idx_u];

		cpu->held_valid_deltas[idx_u] = 0;
		gl2_pt_unlock_pt_frame_with_valid(pt, uniq_pfns[idx_u], uniq_pfns[idx_u], vd);
	}
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

/* --- Operation 0x011A: WRITE_RANGE (SET / CLEAR / CHPROT on contiguous slots) --- */

static uint64_t gl2_pt_range_accum_leaf(uint32_t table_type, uint32_t level, uint64_t old_pte)
{
	if (!(old_pte & GL2_PTE_VALID))
		return 0ULL;
	if (level < 3U && (old_pte & GL2_PTE_TYPE_TABLE_PAGE))
		return 0ULL;

	uint64_t acc = 0ULL;

	if (old_pte & GL2_PTE_AF)
		acc |= GL2_PT_RANGE_ACC_AF;
	if (old_pte & GL2_PTE_DBM)
		acc |= GL2_PT_RANGE_ACC_DBM;
	if (table_type == GL2_PT_FRAME_S2_PT) {
		if (old_pte & GL2_S2PTE_WRITE)
			acc |= GL2_PT_RANGE_ACC_DIRTY;
	} else {
		if (!(old_pte & GL2_PTE_AP_RO))
			acc |= GL2_PT_RANGE_ACC_DIRTY;
	}
	return acc;
}

static uint32_t gl2_pt_range_oa_shift(uint32_t table_type, uint32_t level, uint64_t pte)
{
	bool is_block = (level < 3U && !(pte & GL2_PTE_TYPE_TABLE_PAGE));

	if (table_type == GL2_PT_FRAME_USER_4K_PT)
		return is_block ? 21U : 12U;
	if (table_type == GL2_PT_FRAME_USER_64K_PT)
		return is_block ? 29U : 16U;
	return is_block ? 25U : 14U;
}

static uint32_t gl2_pt_range_block_limit(uint32_t table_type)
{
	return (table_type == GL2_PT_FRAME_USER_4K_PT) ? GL2_PT_MAX_RANGE_BLOCK_4K : 1U;
}

static bool gl2_pt_leaf_holds_ram_ref(const struct gl2_pt_state *pt,
				      uint32_t table_type, uint32_t level,
				      uint64_t pte)
{
	uint64_t pa, size, nframes;

	if (!(pte & GL2_PTE_VALID))
		return false;
	if (table_type == GL2_PT_FRAME_S2_PT) {
		if (level == 3U) {
			if (!(pte & GL2_PTE_TYPE_TABLE_PAGE))
				return false;
			pa = pte & GL2_PTE_OA_MASK;
			size = GL2_PT_PAGE_SIZE;
		} else if (level == 2U && !(pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			pa = pte & GL2_PTE_L2_BLOCK_OA_MASK;
			size = GL2_PT_L2_BLOCK_SIZE;
		} else {
			return false;
		}
		if (!gl2_pt_range_in_ram(pt, pa, size))
			return false;
		return (pte & (GL2_S2PTE_WRITE | GL2_PTE_DBM)) != 0ULL;
	}
	if (gl2_pt_decode_leaf_geom(table_type, level, pte, &pa, &size, &nframes) != GL2_PT_OK)
		return false;
	if (!gl2_pt_range_in_ram(pt, pa, size))
		return false;

	struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, pte);

	return perm.writable || perm.k_exec;
}

static void gl2_pt_release_leaf_ram_frames(struct gl2_pt_state *pt,
					   uint32_t table_type, uint32_t level,
					   uint64_t pte)
{
	uint64_t pa, size, nframes;

	if (table_type == GL2_PT_FRAME_S2_PT) {
		if (level == 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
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
	} else {
		if (gl2_pt_decode_leaf_geom(table_type, level, pte, &pa, &size, &nframes) !=
		    GL2_PT_OK)
			return;
	}
	if (!gl2_pt_range_in_ram(pt, pa, size))
		return;

	uint64_t base_pfn = gl2_pt_pa_to_pfn(pt, pa);

	for (uint64_t k = 0; k < nframes; k++)
		gl2_pt_release_frame_ref(pt, base_pfn + k);
}

static inline int64_t gl2_pt_unlock_one_pt_ret(struct gl2_pt_state *pt,
					       struct gl2_pt_cpu_state *cpu,
					       uint64_t pfn, int64_t rc)
{
	gl2_pt_unlock_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	return rc;
}

GL2_UNITY_LOCAL int64_t gl2_pt_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t table_pa, uint64_t start_and_count,
			   uint64_t arg0, uint64_t arg1,
			   uint64_t level_and_mode, uint64_t *aux_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (aux_out)
		*aux_out = 0;
	if (gl2_pt_is_regs_mode(pt))
		return GL2_PT_ERR_OPNOTSUPP;
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (gl2_pt_cpu_is_parked_sleep(cpu))
		return GL2_PT_ERR_PERM;
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_on_mutation(pt);

	if ((level_and_mode & ~(GL2_PT_RANGE_LEVEL_MASK | GL2_PT_RANGE_MODE_MASK)) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t expected_level = (uint32_t)(level_and_mode & GL2_PT_RANGE_LEVEL_MASK);
	uint32_t mode = (uint32_t)((level_and_mode & GL2_PT_RANGE_MODE_MASK) >>
				   GL2_PT_RANGE_MODE_SHIFT);
	uint32_t start_idx = (uint32_t)(start_and_count & 0xFFFFFFFFULL);
	uint32_t count = (uint32_t)(start_and_count >> 32);

	if (mode > GL2_PT_RANGE_CHPROT || count == 0 || count > GL2_PT_MAX_RANGE ||
	    (table_pa & GL2_PT_4K_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint64_t frame_pa = table_pa & ~GL2_PT_PAGE_MASK;

	if (!gl2_pt_pa_in_ram(pt, frame_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t pfn = gl2_pt_pa_to_pfn(pt, frame_pa);
	uint64_t *tbl = (uint64_t *)gl2_pt_pa_to_va(pt, table_pa);

	/* Overlap cold frame-table and page-table cache misses before PT_LOCK */
	gl2_pt_prefetch_w(&gl2_pt_frames(pt)[pfn]);
	if (start_idx < GL2_PT_64K_ENTRIES)
		gl2_pt_prefetch_w(&tbl[start_idx]);

	uint64_t fr = 0;
	int rc = gl2_pt_lock_pt_frame(pt, pfn, &fr);

	if (rc != GL2_PT_OK)
		return rc;

	cpu->held_pfns[0] = pfn;
	cpu->held_valid_deltas[0] = 0;
	cpu->held_lock_bits = GL2_FR_PT_LOCK;
	cpu->held_lock_count = 1U;

	struct gl2_pt_table_info info;

	rc = gl2_pt_table_check_and_info(fr, table_pa, expected_level, &info);
	if (rc != GL2_PT_OK || start_idx >= info.max_entries ||
	    count > info.max_entries - start_idx)
		return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn, GL2_PT_ERR_INVAL);

	if (info.table_type == GL2_PT_FRAME_PT &&
	    expected_level < 3U && info.root_kind == GL2_PT_ROOT_KERNEL) {
		for (uint32_t i = 0; i < count; i++) {
			if (gl2_pt_is_frozen_path_slot(pt, table_pa, start_idx + i)) {
				if (aux_out)
					*aux_out = i;
				return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn, GL2_PT_ERR_ACCES);
			}
		}
	}

	uint32_t blk_lim = gl2_pt_range_block_limit(info.table_type);

	if (mode == GL2_PT_RANGE_SET || mode == GL2_PT_RANGE_CLEAR) {
		uint64_t first_pte = arg0;
		uint64_t pa_stride = arg1;
		uint64_t oa_mask = 0;
		uint64_t first_oa = 0;

		if (mode == GL2_PT_RANGE_CLEAR && (first_pte != 0ULL || pa_stride != 0ULL))
			return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn, GL2_PT_ERR_INVAL);
		if (!(first_pte & GL2_PTE_VALID)) {
			if (pa_stride != 0)
				return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn, GL2_PT_ERR_INVAL);
		} else {
			if (expected_level < 3U && !(first_pte & GL2_PTE_TYPE_TABLE_PAGE) &&
			    count > blk_lim)
				return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn, GL2_PT_ERR_INVAL);
			uint32_t oa_shift = gl2_pt_range_oa_shift(info.table_type, expected_level,
								  first_pte);
			uint64_t oa_step_mask = (1ULL << oa_shift) - 1ULL;

			oa_mask = ((1ULL << 48) - 1ULL) & ~oa_step_mask;
			first_oa = first_pte & oa_mask;
			if (count > 1U && pa_stride != 0) {
				uint64_t oa_limit = (1ULL << 48) - (1ULL << oa_shift);

				if ((pa_stride & oa_step_mask) != 0 ||
				    (uint64_t)(count - 1U) > (oa_limit - first_oa) / pa_stride)
					return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn,
									GL2_PT_ERR_INVAL);
			}
		}

		/* Bound existing L2 blocks being overwritten to keep non-preemptible time bounded */
		if (expected_level == 2U) {
			uint32_t old_blocks = 0;

			for (uint32_t i = 0; i < count; i++) {
				uint64_t op = __atomic_load_n(&tbl[start_idx + i], __ATOMIC_RELAXED);

				if ((op & GL2_PTE_VALID) && !(op & GL2_PTE_TYPE_TABLE_PAGE))
					old_blocks++;
			}
			if (old_blocks > blk_lim)
				return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn, GL2_PT_ERR_INVAL);
		}

		/* Phase 1: validate and acquire all new_ptes before mutating any slot */
		if (first_pte != 0ULL) {
			for (uint32_t i = 0; i < count; i++) {
				uint64_t pte_i = (first_pte & GL2_PTE_VALID) ?
						 ((first_pte & ~oa_mask) |
						  (first_oa + (uint64_t)i * pa_stride)) :
						 first_pte;

				rc = gl2_pt_validate_and_acquire_entry(pt, info.table_type,
								       expected_level,
								       info.root_kind, pte_i);
				if (rc != GL2_PT_OK) {
					for (uint32_t j = i; j > 0; j--) {
						uint64_t pte_j = (first_pte & GL2_PTE_VALID) ?
								 ((first_pte & ~oa_mask) |
								  (first_oa +
								   (uint64_t)(j - 1U) * pa_stride)) :
								 first_pte;
						gl2_pt_release_entry(pt, info.table_type,
								     expected_level, pte_j);
					}
					if (aux_out)
						*aux_out = i;
					return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn, rc);
				}
			}
		}

		/* Phase 2: commit slots, accumulate old leaf AF/DIRTY/DBM, release old refs */
		uint64_t accum = 0ULL;
		uint64_t mod_cnt = 0ULL;
		bool is_64k = (info.table_type == GL2_PT_FRAME_USER_64K_PT);

		for (uint32_t i = 0; i < count; i++) {
			uint32_t idx = start_idx + i;

			if (i + 2U < count)
				gl2_pt_prefetch_pte_target(
					pt, __atomic_load_n(&tbl[idx + 2U], __ATOMIC_RELAXED));
			if (first_pte == 0ULL &&
			    __atomic_load_n(&tbl[idx], __ATOMIC_RELAXED) == 0ULL)
				continue;

			uint64_t pte_i = (first_pte & GL2_PTE_VALID) ?
					 ((first_pte & ~oa_mask) | (first_oa + (uint64_t)i * pa_stride)) :
					 first_pte;
			uint64_t old_pte = __atomic_exchange_n(&tbl[idx], pte_i, __ATOMIC_ACQ_REL);

			if (is_64k) {
				gl2_pt_adjust_valid_cnt(pt,
							gl2_pt_valid_cnt_pfn(info.table_type,
									     pfn, idx),
							(old_pte & GL2_PTE_VALID) != 0,
							(pte_i & GL2_PTE_VALID) != 0);
			} else {
				int16_t d = (int16_t)(((pte_i & GL2_PTE_VALID) ? 1 : 0) -
						      ((old_pte & GL2_PTE_VALID) ? 1 : 0));
				cpu->held_valid_deltas[0] = (int16_t)(cpu->held_valid_deltas[0] + d);
			}
			if ((old_pte & GL2_PTE_VALID) &&
			    (expected_level == 3U || !(old_pte & GL2_PTE_TYPE_TABLE_PAGE))) {
				accum |= gl2_pt_range_accum_leaf(info.table_type, expected_level,
								 old_pte);
				mod_cnt++;
			}
			gl2_pt_release_entry(pt, info.table_type, expected_level, old_pte);
		}

		if (is_64k) {
			gl2_pt_unlock_pt_frame(pt, pfn);
		} else {
			int32_t vd = (int32_t)cpu->held_valid_deltas[0];

			cpu->held_valid_deltas[0] = 0;
			gl2_pt_unlock_pt_frame_with_valid(pt, pfn, pfn, vd);
		}
		cpu->held_lock_count = 0;
		if (aux_out)
			*aux_out = accum | (mod_cnt << GL2_PT_RANGE_ACC_CNT_SHIFT);
		return GL2_PT_OK;
	}

	/* mode == GL2_PT_RANGE_CHPROT */
	uint64_t clear_mask = arg0;
	uint64_t set_mask = arg1;

	if (((clear_mask | set_mask) & GL2_PTE_CHPROT_FORBIDDEN_MASK) != 0)
		return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn, GL2_PT_ERR_INVAL);

	/*
	 * Phase 1: check no table descriptors, bound blocks, acquire new refs
	 * before mutating. Track per-slot Phase-1 acquired refs in a 64-byte
	 * bitmap so Phase 2 can commit with atomic CAS against concurrent
	 * hardware HA/HD (AF / DBM->dirty) updates with exact refcount parity.
	 */
	uint64_t p1_ref_mask[GL2_PT_MAX_RANGE / 64U] = { 0 };
	uint32_t blocks_seen = 0;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t old_pte = __atomic_load_n(&tbl[start_idx + i], __ATOMIC_RELAXED);

		if (!(old_pte & GL2_PTE_VALID))
			continue;
		if (expected_level < 3U && (old_pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			rc = GL2_PT_ERR_INVAL;
			goto chprot_rollback;
		}
		if (expected_level == 2U && ++blocks_seen > blk_lim) {
			rc = GL2_PT_ERR_INVAL;
			goto chprot_rollback;
		}

		uint64_t new_pte = (old_pte & ~clear_mask) | set_mask;

		if (new_pte == old_pte)
			continue;
		if (gl2_pt_can_reuse_l3_wref(pt, info.table_type, expected_level,
					     old_pte, new_pte))
			continue;

		rc = gl2_pt_validate_and_acquire_entry(pt, info.table_type, expected_level,
						       info.root_kind, new_pte);
		if (rc != GL2_PT_OK) {
chprot_rollback:
			for (uint32_t j = i; j > 0; j--) {
				uint32_t idx_j = j - 1U;

				if ((p1_ref_mask[idx_j >> 6] & (1ULL << (idx_j & 63U))) != 0ULL) {
					uint64_t op = __atomic_load_n(&tbl[start_idx + idx_j],
								      __ATOMIC_RELAXED);
					gl2_pt_release_leaf_ram_frames(pt, info.table_type,
								       expected_level, op);
				}
			}
			if (aux_out)
				*aux_out = i;
			return gl2_pt_unlock_one_pt_ret(pt, cpu, pfn, rc);
		}
		if (gl2_pt_leaf_holds_ram_ref(pt, info.table_type, expected_level, new_pte))
			p1_ref_mask[i >> 6] |= (1ULL << (i & 63U));
	}

	/*
	 * Phase 2: commit all valid leaf updates via atomic CAS (preserving any
	 * concurrent hardware HA/HD AF or dirty bit transitions), accumulate
	 * old AF/DIRTY/DBM, and reconcile exact refcounts.
	 */
	uint64_t accum = 0ULL;
	uint64_t mod_cnt = 0ULL;

	for (uint32_t i = 0; i < count; i++) {
		uint32_t idx = start_idx + i;
		uint64_t cur = __atomic_load_n(&tbl[idx], __ATOMIC_RELAXED);

		if (i + 2U < count)
			gl2_pt_prefetch_pte_target(
				pt, __atomic_load_n(&tbl[idx + 2U], __ATOMIC_RELAXED));
		if (!(cur & GL2_PTE_VALID))
			continue;

		bool p1_ref = (p1_ref_mask[i >> 6] & (1ULL << (i & 63U))) != 0ULL;
		uint64_t new_pte;

		for (;;) {
			new_pte = (cur & ~clear_mask) | set_mask;
			if (new_pte == cur)
				break;
			if (__atomic_compare_exchange_n(&tbl[idx], &cur, new_pte,
							false, __ATOMIC_ACQ_REL,
							__ATOMIC_RELAXED))
				break;
		}

		accum |= gl2_pt_range_accum_leaf(info.table_type, expected_level, cur);
		mod_cnt++;

		if (new_pte == cur) {
			if (p1_ref)
				gl2_pt_release_leaf_ram_frames(pt, info.table_type,
							       expected_level, cur);
			continue;
		}

		bool cur_ref = gl2_pt_leaf_holds_ram_ref(pt, info.table_type, expected_level, cur);
		bool new_ref = gl2_pt_leaf_holds_ram_ref(pt, info.table_type, expected_level,
							 new_pte);
		int excess = (p1_ref ? 1 : 0) + (cur_ref ? 1 : 0) - (new_ref ? 1 : 0);

		if (excess > 0)
			gl2_pt_release_leaf_ram_frames(pt, info.table_type, expected_level, cur);
	}

	gl2_pt_unlock_pt_frame(pt, pfn);
	cpu->held_lock_count = 0;
	if (aux_out)
		*aux_out = accum | (mod_cnt << GL2_PT_RANGE_ACC_CNT_SHIFT);
	return GL2_PT_OK;
}

/* --- Operation 0x0109: SWITCH_USER_ROOT --- */

static uint64_t gl2_pt_tg0_for_granule(uint32_t granule)
{
	switch (granule) {
	case GL2_PT_GRANULE_4K:
		return GL2_TCR_TG0_4K;
	case GL2_PT_GRANULE_64K:
		return GL2_TCR_TG0_64K;
	default:
		return GL2_TCR_TG0_16K;
	}
}

static __attribute__((noinline)) GL2_LEAN_NOOUTLINE bool gl2_pt_t0sz_valid_for_granule(uint32_t granule, uint32_t level, uint32_t t0sz)
{
	if (granule == GL2_PT_GRANULE_4K) {
		switch (level) {
		case 0U:
			return t0sz >= 16U && t0sz <= 24U;
		case 1U:
			return t0sz >= 25U && t0sz <= 33U;
		case 2U:
			return t0sz >= 34U && t0sz <= 39U;
		default:
			return false;
		}
	}
	if (granule == GL2_PT_GRANULE_64K) {
		switch (level) {
		case 1U:
			return t0sz >= 16U && t0sz <= 21U;
		case 2U:
			return t0sz >= 22U && t0sz <= 34U;
		case 3U:
			return t0sz >= 35U && t0sz <= 39U;
		default:
			return false;
		}
	}
	/* 16 KiB granule */
	switch (level) {
	case 0U:
		return t0sz == 16U;
	case 1U:
		return t0sz >= 17U && t0sz <= 27U;
	case 2U:
		return t0sz >= 28U && t0sz <= 38U;
	case 3U:
		return t0sz >= 39U && t0sz <= 48U;
	default:
		return false;
	}
}

static void gl2_pt_unpin_root(struct gl2_pt_state *pt, uint64_t root_pa)
{
	if (root_pa == 0 || pt->frame_table_va == 0)
		return;
	uint64_t frame_pa = root_pa & ~GL2_PT_PAGE_MASK;

	if (!gl2_pt_pa_in_ram(pt, frame_pa))
		return;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t pfn = gl2_pt_pa_to_pfn(pt, frame_pa);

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

static int gl2_pt_pin_user_root_gran(struct gl2_pt_state *pt, uint64_t root_pa,
				     uint32_t granule, bool check_default_level,
				     uint32_t *root_level_out)
{
	uint64_t align_mask = (granule == GL2_PT_GRANULE_4K) ? GL2_PT_4K_MASK :
			      (granule == GL2_PT_GRANULE_64K) ? GL2_PT_64K_MASK :
			      GL2_PT_PAGE_MASK;

	if ((root_pa & align_mask) != 0)
		return GL2_PT_ERR_INVAL;

	uint64_t frame_pa = root_pa & ~GL2_PT_PAGE_MASK;

	if (!gl2_pt_pa_in_ram(pt, frame_pa))
		return GL2_PT_ERR_FAULT;
	if (granule == GL2_PT_GRANULE_64K &&
	    !gl2_pt_range_in_ram(pt, root_pa, GL2_PT_64K_SIZE))
		return GL2_PT_ERR_FAULT;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t pfn = gl2_pt_pa_to_pfn(pt, frame_pa);
	uint32_t sub_idx = (uint32_t)((root_pa >> GL2_PT_4K_SHIFT) & 3U);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}

		uint32_t lvl = 0;

		if (granule == GL2_PT_GRANULE_4K) {
			if (gl2_fr_type(cur) != GL2_PT_FRAME_USER_4K_PT ||
			    !gl2_fr_4k_sub_is_typed(cur, sub_idx) ||
			    !gl2_fr_4k_sub_is_root(cur, sub_idx))
				return GL2_PT_ERR_ACCES;
			lvl = gl2_fr_4k_sub_level(cur, sub_idx);
		} else if (granule == GL2_PT_GRANULE_64K) {
			if (gl2_fr_type(cur) != GL2_PT_FRAME_USER_64K_PT ||
			    (cur & GL2_FR_64K_TAIL) != 0 ||
			    !gl2_fr_is_root(cur))
				return GL2_PT_ERR_ACCES;
			lvl = gl2_fr_level(cur);
		} else {
			if (gl2_fr_type(cur) != GL2_PT_FRAME_PT ||
			    gl2_fr_root_kind(cur) != GL2_PT_ROOT_USER ||
			    !gl2_fr_is_root(cur))
				return GL2_PT_ERR_ACCES;
			lvl = gl2_fr_level(cur);
			if (check_default_level && lvl != pt->boot.user_root_level)
				return GL2_PT_ERR_ACCES;
		}

		uint32_t pins = gl2_fr_aux_cnt(cur);

		if ((uint64_t)pins >= GL2_FR_AUX_MAX)
			return GL2_PT_ERR_OVERFLOW;
		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(pins + 1U)) << GL2_FR_AUX_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
			if (root_level_out)
				*root_level_out = lvl;
			return GL2_PT_OK;
		}
	}
}

static int gl2_pt_pin_user_root(struct gl2_pt_state *pt, uint64_t root_pa)
{
	return gl2_pt_pin_user_root_gran(pt, root_pa, GL2_PT_GRANULE_16K, true, NULL);
}

static int gl2_pt_pin_s2_root(struct gl2_pt_state *pt, uint64_t s2_root_pa,
			      bool check_level, uint32_t req_level)
{
	if ((s2_root_pa & GL2_PT_PAGE_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_pa_in_ram(pt, s2_root_pa))
		return GL2_PT_ERR_FAULT;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t pfn = gl2_pt_pa_to_pfn(pt, s2_root_pa);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_S2_PT ||
		    !gl2_fr_is_root(cur) ||
		    (check_level && gl2_fr_level(cur) != req_level))
			return GL2_PT_ERR_ACCES;

		uint32_t pins = gl2_fr_aux_cnt(cur);

		if ((uint64_t)pins >= GL2_FR_AUX_MAX)
			return GL2_PT_ERR_OVERFLOW;
		uint64_t next = (cur & ~GL2_FR_AUX_MASK) |
				(((uint64_t)(pins + 1U)) << GL2_FR_AUX_SHIFT);
		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

static void gl2_pt_unpin_s2_root_pages(struct gl2_pt_state *pt,
				       uint64_t s2_root_pa,
				       uint32_t root_pages)
{
	if (s2_root_pa == 0 || root_pages == 0 || pt->frame_table_va == 0)
		return;
	for (uint32_t i = 0; i < root_pages; i++)
		gl2_pt_unpin_root(pt, s2_root_pa + ((uint64_t)i << GL2_PT_PAGE_SHIFT));
}

static inline void gl2_pt_temp_s2_pin_set(struct gl2_pt_cpu_state *cpu,
					  uint64_t s2_root_pa,
					  uint32_t root_pages)
{
	__atomic_store_n(&cpu->temp_s2_root_pa, s2_root_pa, __ATOMIC_RELAXED);
	__atomic_signal_fence(__ATOMIC_RELEASE);
	__atomic_store_n(&cpu->temp_s2_root_pages, root_pages, __ATOMIC_RELAXED);
	__atomic_signal_fence(__ATOMIC_RELEASE);
}

static inline void gl2_pt_temp_s2_unpin(struct gl2_pt_state *pt,
					struct gl2_pt_cpu_state *cpu)
{
	uint32_t pages = __atomic_load_n(&cpu->temp_s2_root_pages, __ATOMIC_RELAXED);

	if (pages != 0U) {
		__atomic_signal_fence(__ATOMIC_ACQUIRE);
		uint64_t pa = __atomic_load_n(&cpu->temp_s2_root_pa, __ATOMIC_RELAXED);

		__atomic_store_n(&cpu->temp_s2_root_pages, 0U, __ATOMIC_RELAXED);
		__atomic_store_n(&cpu->temp_s2_root_pa, 0ULL, __ATOMIC_RELAXED);
		__atomic_signal_fence(__ATOMIC_RELEASE);
		if (pa != 0ULL)
			gl2_pt_unpin_s2_root_pages(pt, pa, pages);
	}
}

static bool gl2_pt_s2_root_span_valid(uint64_t s2_root_pa, uint32_t root_pages)
{
	if (root_pages == 0 || root_pages > 16U || (root_pages & (root_pages - 1U)) != 0)
		return false;

	uint64_t span = (uint64_t)root_pages << GL2_PT_PAGE_SHIFT;

	if ((s2_root_pa & (span - 1ULL)) != 0)
		return false;
	if ((s2_root_pa & GL2_PTE_HIGH_OA_MASK) != 0)
		return false;
	if (s2_root_pa > UINT64_MAX - span)
		return false;
	return true;
}

static int gl2_pt_pin_s2_root_pages(struct gl2_pt_state *pt,
				    uint64_t s2_root_pa, uint32_t root_pages,
				    bool check_level, uint32_t req_level)
{
	if (!gl2_pt_s2_root_span_valid(s2_root_pa, root_pages))
		return GL2_PT_ERR_INVAL;

	uint64_t span = (uint64_t)root_pages << GL2_PT_PAGE_SHIFT;

	if (!gl2_pt_range_in_ram(pt, s2_root_pa, span))
		return GL2_PT_ERR_FAULT;

	for (uint32_t i = 0; i < root_pages; i++) {
		int rc = gl2_pt_pin_s2_root(pt,
					    s2_root_pa + ((uint64_t)i << GL2_PT_PAGE_SHIFT),
					    check_level, req_level);

		if (rc != GL2_PT_OK) {
			gl2_pt_unpin_s2_root_pages(pt, s2_root_pa, i);
			return rc;
		}
	}
	return GL2_PT_OK;
}
static uint64_t gl2_pt_reg_oneway_initial(uint64_t val, uint64_t set_only_mask,
					  uint64_t clr_only_mask)
{
	return (val & set_only_mask) | (~val & clr_only_mask);
}

#ifdef GL2_PTMON_BLOB
static __attribute__((noinline)) bool
#else
static inline __attribute__((always_inline)) bool
#endif
gl2_pt_reg_policy_check(uint64_t val, uint64_t baseline,
			uint64_t mutable_mask,
			uint64_t set_only_mask,
			uint64_t clr_only_mask,
			uint64_t latched,
			uint64_t *next_latched_out)
{
	uint64_t allowed = mutable_mask | set_only_mask | clr_only_mask;

	if (((val ^ baseline) & ~allowed) != 0ULL)
		return false;

	uint64_t must_be_one = (baseline | latched) & set_only_mask;

	if ((val & must_be_one) != must_be_one)
		return false;

	uint64_t must_be_zero = (~baseline | latched) & clr_only_mask;

	if ((val & must_be_zero) != 0ULL)
		return false;

	if (next_latched_out)
		*next_latched_out = latched | (val & set_only_mask) | (~val & clr_only_mask);
	return true;
}

static bool gl2_pt_granule_from_tg0(uint64_t tg0, uint32_t *gran_out)
{
	if (tg0 == GL2_TCR_TG0_4K) {
		*gran_out = GL2_PT_GRANULE_4K;
		return true;
	}
	if (tg0 == GL2_TCR_TG0_64K) {
		*gran_out = GL2_PT_GRANULE_64K;
		return true;
	}
	if (tg0 == GL2_TCR_TG0_16K) {
		*gran_out = GL2_PT_GRANULE_16K;
		return true;
	}
	return false;
}

GL2_UNITY_LOCAL int64_t gl2_pt_switch_user_root_ctx(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t root_pa, uint64_t asid_and_flags,
				    uint64_t arg2, uint64_t arg3,
				    uint64_t *caller_ttbr0_slot,
				    uint64_t *caller_tcr_slot,
				    uint64_t *caller_ttbr1_slot)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if ((asid_and_flags & ~GL2_PT_SWITCH_X2_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint64_t asid = asid_and_flags & GL2_PT_SWITCH_ASID_MASK;
	bool cnp = (asid_and_flags & GL2_PT_SWITCH_F_CNP) != 0;
	bool use_tcr_mask = (asid_and_flags & GL2_PT_SWITCH_F_TCR_MASK) != 0;

	/* Never permit the caller to select the monitor's reserved ASID */
	if (pt->mon_ttbr0 != 0 && (uint32_t)asid == pt->boot.mon_asid)
		return GL2_PT_ERR_ACCES;
	if (pt->asid_in_ttbr1 && pt->kernel_root_pa == 0)
		return GL2_PT_ERR_IO;

	uint64_t prev_root = cpu->active_user_root_pa;

	if (!gl2_pt_is_regs_mode(pt) && root_pa != prev_root) {
		uint64_t *frames = gl2_pt_frames(pt);
		uint64_t new_fpa = root_pa & ~GL2_PT_PAGE_MASK;

		if (gl2_pt_pa_in_ram(pt, new_fpa))
			gl2_pt_prefetch_w(&frames[gl2_pt_pa_to_pfn(pt, new_fpa)]);
		if (prev_root != 0ULL) {
			uint64_t prev_fpa = prev_root & ~GL2_PT_PAGE_MASK;

			if (gl2_pt_pa_in_ram(pt, prev_fpa))
				gl2_pt_prefetch_w(&frames[gl2_pt_pa_to_pfn(pt, prev_fpa)]);
		}
	}

	uint64_t cur_tcr_latched = __atomic_load_n(&cpu->tcr_oneway_latched, __ATOMIC_ACQUIRE);
	uint64_t next_tcr_latched = cur_tcr_latched;
	uint64_t base_tcr = (pt->host_tcr_el1 | (cur_tcr_latched & pt->tcr_set_only_mask)) &
			    ~(cur_tcr_latched & pt->tcr_clr_only_mask);
	uint64_t cur_tcr = caller_tcr_slot ? *caller_tcr_slot :
			   ((base_tcr & ~(GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK)) |
			    gl2_pt_tg0_for_granule(cpu->active_user_granule) |
			    (uint64_t)cpu->active_user_t0sz);
	uint32_t granule = cpu->active_user_granule;
	uint32_t t0sz = cpu->active_user_t0sz;

	if (caller_tcr_slot) {
		uint32_t slot_gran;

		if (!gl2_pt_granule_from_tg0(cur_tcr & GL2_TCR_TG0_MASK, &slot_gran))
			return GL2_PT_ERR_INVAL;
		granule = slot_gran;
		t0sz = (uint32_t)(cur_tcr & GL2_TCR_T0SZ_MASK);
	}

	uint64_t new_tcr = cur_tcr;
	bool explicit_cfg = false;
	bool tcr_changed = false;

	if (use_tcr_mask) {
		uint64_t tcr_clear = arg2;
		uint64_t tcr_set = arg3;

		new_tcr = (cur_tcr & ~tcr_clear) | tcr_set;
		if (!gl2_pt_reg_policy_check(new_tcr, pt->host_tcr_el1,
					     pt->tcr_mutable_mask | GL2_TCR_TG0_MASK,
					     pt->tcr_set_only_mask,
					     pt->tcr_clr_only_mask,
					     cur_tcr_latched,
					     &next_tcr_latched))
			return GL2_PT_ERR_ACCES;
		if (!gl2_pt_granule_from_tg0(new_tcr & GL2_TCR_TG0_MASK, &granule))
			return GL2_PT_ERR_INVAL;
		t0sz = (uint32_t)(new_tcr & GL2_TCR_T0SZ_MASK);
		tcr_changed = (new_tcr != cur_tcr);
	} else {
		if (arg3 != 0)
			return GL2_PT_ERR_INVAL;
		uint64_t granule_cfg = arg2;

		explicit_cfg = (granule_cfg != 0);
		if (explicit_cfg) {
			if ((granule_cfg & ~GL2_PT_SWITCH_CFG_MASK) != 0 ||
			    !(granule_cfg & GL2_PT_SWITCH_USE_GRANULE))
				return GL2_PT_ERR_INVAL;
			granule = (uint32_t)((granule_cfg & GL2_PT_SWITCH_GRANULE_MASK) >>
					     GL2_PT_SWITCH_GRANULE_SHIFT);
			if (granule > GL2_PT_GRANULE_64K)
				return GL2_PT_ERR_INVAL;
			t0sz = (uint32_t)(granule_cfg & GL2_PT_SWITCH_T0SZ_MASK);
			new_tcr = (cur_tcr & ~(GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK)) |
				  gl2_pt_tg0_for_granule(granule) | (uint64_t)t0sz;
			tcr_changed = (new_tcr != cur_tcr);
		}
	}

	uint32_t root_level = pt->boot.user_root_level;
	bool regs_16k_l0 = gl2_pt_is_regs_mode(pt) &&
			   granule == GL2_PT_GRANULE_16K &&
			   t0sz == 16U;
	uint64_t baddr_mask = regs_16k_l0 ? GL2_PTE_L0_16K_OA_MASK :
			      (granule == GL2_PT_GRANULE_4K) ? GL2_PTE_4K_OA_MASK :
			      (granule == GL2_PT_GRANULE_64K) ? GL2_PTE_64K_OA_MASK :
			      GL2_PTE_OA_MASK;

	bool reused_pin = false;

	if (gl2_pt_is_regs_mode(pt)) {
		/*
		 * In REGS mode there is no frame table, so accept the
		 * architecturally natural 16-byte alignment of a 2-entry 16 KiB
		 * L0 root (T0SZ=16, e.g. Linux pgd_cache slab roots) while
		 * rejecting any out-of-range high bits or sub-granule
		 * misalignment for other geometries. FULL mode still requires
		 * whole-frame roots.
		 */
		if ((root_pa & ~baddr_mask) != 0)
			return GL2_PT_ERR_INVAL;
		if (t0sz < 16U || t0sz > 48U)
			return GL2_PT_ERR_ACCES;
	} else {
		bool check_default_level = !explicit_cfg && !use_tcr_mask &&
					   granule == GL2_PT_GRANULE_16K;

		if (root_pa != 0ULL && root_pa == prev_root &&
		    granule == cpu->pinned_user_root_granule &&
		    (!check_default_level ||
		     cpu->active_user_root_level == pt->boot.user_root_level)) {
			/*
			 * CPU already holds an aux_cnt pin on prev_root for this
			 * exact granule (pinned_user_root_granule is never mutated
			 * by SET_TCR), preventing RETYPE from altering its
			 * type/level/is_root.
			 */
			root_level = cpu->active_user_root_level;
			bool t0sz_ok = (new_tcr & GL2_TCR_EPD0) ?
				       (t0sz >= 16U && t0sz <= 48U) :
				       gl2_pt_t0sz_valid_for_granule(granule, root_level, t0sz);
			if (!t0sz_ok)
				return GL2_PT_ERR_ACCES;
			reused_pin = true;
		} else {
			int rc = gl2_pt_pin_user_root_gran(pt, root_pa, granule,
							   check_default_level,
							   &root_level);
			if (rc != GL2_PT_OK)
				return rc;

			bool t0sz_ok = (new_tcr & GL2_TCR_EPD0) ?
				       (t0sz >= 16U && t0sz <= 48U) :
				       gl2_pt_t0sz_valid_for_granule(granule, root_level, t0sz);
			if (!t0sz_ok) {
				gl2_pt_unpin_root(pt, root_pa);
				return GL2_PT_ERR_ACCES;
			}
		}
	}

	uint64_t new_ttbr0;

	if (pt->asid_in_ttbr1) {
		new_ttbr0 = (root_pa & baddr_mask) | (cnp ? 1ULL : 0ULL);
		uint64_t new_ttbr1 = (asid << 48) |
				     (pt->kernel_root_pa & GL2_PTE_OA_MASK) |
				     (uint64_t)pt->host_ttbr1_cnp;
		if (caller_ttbr1_slot)
			*caller_ttbr1_slot = new_ttbr1;
		else
			gl2_pt_write_ttbr1(pt, new_ttbr1);
	} else {
		new_ttbr0 = (asid << 48) | (root_pa & baddr_mask) | (cnp ? 1ULL : 0ULL);
	}

	if (caller_ttbr0_slot)
		*caller_ttbr0_slot = new_ttbr0;
	else
		gl2_pt_write_ttbr0(pt, new_ttbr0);

	if (tcr_changed) {
		if (caller_tcr_slot) {
			*caller_tcr_slot = new_tcr;
#ifdef GL2_PT_HOST
			if (((new_tcr ^ cur_tcr) & ~GL2_TCR_EPD0) != 0ULL)
				gl2_pt_tlbi_local(pt);
#endif
			/*
			 * On GL2 hardware with caller_tcr_slot != NULL, entry
			 * and/or exit BBM in gl2_ftpm_entry.S is guaranteed to
			 * run dsb nsh; tlbi alle2; dsb nsh; isb with EPD0=1
			 * whenever ((new_tcr ^ cur_tcr) & ~EPD0) != 0 (by
			 * transitivity: mon_tcr cannot match both cur_tcr and
			 * new_tcr on the differing non-EPD0 bit).
			 */
		} else {
			gl2_pt_write_tcr(pt, new_tcr);
			if (((new_tcr ^ cur_tcr) & ~GL2_TCR_EPD0) != 0ULL)
				gl2_pt_tlbi_local(pt);
		}
	}

	cpu->active_user_root_pa = root_pa;
	cpu->active_user_granule = (uint8_t)granule;
	cpu->pinned_user_root_granule = (uint8_t)granule;
	cpu->active_user_root_level = (uint8_t)root_level;
	cpu->active_user_t0sz = (uint8_t)t0sz;
	if (next_tcr_latched != cur_tcr_latched)
		__atomic_store_n(&cpu->tcr_oneway_latched, next_tcr_latched, __ATOMIC_RELEASE);
	if (!reused_pin)
		gl2_pt_unpin_root(pt, prev_root);
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_switch_user_root_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t root_pa, uint64_t asid_and_flags,
				   uint64_t arg2, uint64_t arg3,
				   uint64_t *caller_ttbr0_slot,
				   uint64_t *caller_tcr_slot)
{
	return gl2_pt_switch_user_root_ctx(pt, cpu_id, root_pa, asid_and_flags,
					   arg2, arg3, caller_ttbr0_slot,
					   caller_tcr_slot, NULL);
}

GL2_UNITY_HELPER int64_t gl2_pt_switch_user_root(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t root_pa, uint64_t asid,
				uint64_t granule_cfg,
				uint64_t *caller_ttbr0_slot,
				uint64_t *caller_tcr_slot)
{
	if (asid > GL2_PT_SWITCH_ASID_MASK)
		return GL2_PT_ERR_INVAL;
	return gl2_pt_switch_user_root_ex(pt, cpu_id, root_pa, asid, granule_cfg, 0ULL,
					  caller_ttbr0_slot, caller_tcr_slot);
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

GL2_LEAN_LOCAL int64_t gl2_pt_approve_exec(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t start_pa, uint64_t page_count,
			    uint64_t flags, gl2_pt_exec_scan_fn scan_fn,
			    void *scan_opaque, uint64_t *failed_idx_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (failed_idx_out)
		*failed_idx_out = 0;
	if (gl2_pt_is_regs_mode(pt))
		return GL2_PT_ERR_OPNOTSUPP;
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (gl2_pt_cpu_is_parked_sleep(cpu))
		return GL2_PT_ERR_PERM;
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_on_mutation(pt);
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
		gl2_pt_seq_cst_fence(cur);
		if (gl2_fr_ref_cnt(cur) != 0 ||
		    gl2_pt_dma_sart_overlaps(pt, start_pa + (i << GL2_PT_PAGE_SHIFT),
					     GL2_PT_PAGE_SIZE) ||
		    gl2_pt_dma_is_gpu_fw_mem(pt, start_pa + (i << GL2_PT_PAGE_SHIFT),
					     GL2_PT_PAGE_SIZE)) {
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

GL2_UNITY_HELPER int64_t gl2_pt_park(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return GL2_PT_ERR_IO;
	if (gl2_pt_is_regs_mode(pt))
		return GL2_PT_ERR_OPNOTSUPP;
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

/* --- Operations 0x010C..0x0114: ARM_CPU, register ops, Stage-2 world switch --- */

static GL2_VCAVE(2) GL2_LEAN_OPT_NOOUTLINE bool gl2_pt_t0sz_valid_for_level(uint32_t level, uint32_t t0sz)
{
	switch (level) {
	case 0U:
		return t0sz == 16U;
	case 1U:
		return t0sz >= 17U && t0sz <= 27U;
	case 2U:
		return t0sz >= 28U && t0sz <= 38U;
	case 3U:
		return t0sz >= 39U && t0sz <= 48U;
	default:
		return false;
	}
}

static bool gl2_pt_tcr_t0sz_ok(const struct gl2_pt_state *pt, uint64_t tcr)
{
	uint32_t t0sz = (uint32_t)(tcr & GL2_TCR_T0SZ_MASK);

	if (tcr & GL2_TCR_EPD0)
		return t0sz >= 16U && t0sz <= 48U;
	return gl2_pt_t0sz_valid_for_level(pt->boot.user_root_level, t0sz);
}

/*
 * Validate VTCR_EL2 for the 16 KiB granule (TG0=0b10, DS=0, SL2=0, max 48-bit
 * IPA/OA), enforcing the explicit allowlist (GL2_VTCR_ALLOWED_MASK) and
 * deriving start level and architectural concatenated root page count
 * (N in {1, 2, 4, 8, 16}):
 *   - SL0=0b11: RESERVED for 16 KiB granule while DS=0 (rejected)
 *   - SL0=0b10 (L1): IA in [37..48] (T0SZ in [16..27]): T0SZ=16 -> N=2, 17..27 -> N=1
 *   - SL0=0b01 (L2): IA in [26..40] (T0SZ in [24..38]): 24->16, 25->8, 26->4, 27->2, 28..38->1
 *   - SL0=0b00 (L3): IA in [16..29] (T0SZ in [35..48]): 35->16, 36->8, 37->4, 38->2, 39..48->1
 */
static __attribute__((noinline)) GL2_LEAN_NOOUTLINE int gl2_pt_validate_vtcr(uint64_t vtcr, uint32_t *root_level_out,
				uint32_t *root_pages_out)
{
	/*
	 * ARMv8-A 16 KiB Stage-2 granule (TG0=0b10, DS=0, SL2=0):
	 *   SL0 = 3 - start_level  (0b00=L3, 0b01=L2, 0b10=L1; 0b11 is reserved)
	 * Each 16 KiB level resolves 11 bits (2048 entries); L1/L2/L3 allow
	 * up to 16 concatenated root pages (+4 IA bits), capped at 48-bit IA.
	 */
	static const uint8_t sl0_to_lvl[3] = { 3U, 2U, 1U };
	static const uint8_t single_ia_bits[4] = { 0U, 47U, 36U, 25U };
	static const uint8_t min_ia_bits[4] = { 0U, 37U, 26U, 16U };

	if ((vtcr & ~GL2_VTCR_ALLOWED_MASK) != 0ULL)
		return GL2_PT_ERR_INVAL;
	if ((vtcr & GL2_VTCR_TG0_MASK) != GL2_VTCR_TG0_16K)
		return GL2_PT_ERR_INVAL;

	uint32_t ps = (uint32_t)((vtcr & GL2_VTCR_PS_MASK) >> GL2_VTCR_PS_SHIFT);

	if (ps > GL2_VTCR_PS_MAX_48B)
		return GL2_PT_ERR_INVAL;

	uint32_t sl0 = (uint32_t)((vtcr & GL2_VTCR_SL0_MASK) >> GL2_VTCR_SL0_SHIFT);

	/* SL0=0b11 is reserved for 16 KiB granule unless FEAT_LPA2 (DS=1) is enabled */
	if (sl0 == 3U)
		return GL2_PT_ERR_INVAL;

	uint32_t lvl = sl0_to_lvl[sl0];
	uint32_t t0sz = (uint32_t)(vtcr & GL2_VTCR_T0SZ_MASK);

	if (t0sz < 16U || t0sz > 48U)
		return GL2_PT_ERR_INVAL;

	uint32_t ia_bits = 64U - t0sz;
	uint32_t max_ia = single_ia_bits[lvl] + 4U;

	if (max_ia > 48U)
		max_ia = 48U;
	if (ia_bits < min_ia_bits[lvl] || ia_bits > max_ia)
		return GL2_PT_ERR_INVAL;

	uint32_t pages = 1U;

	if (ia_bits > single_ia_bits[lvl])
		pages = 1U << (ia_bits - single_ia_bits[lvl]);

	if (root_level_out)
		*root_level_out = lvl;
	if (root_pages_out)
		*root_pages_out = pages;
	return GL2_PT_OK;
}

static __attribute__((always_inline)) inline bool gl2_pt_sprr_el0_valid(const struct gl2_pt_state *pt,
					 uint64_t sprr_perm_el0)
{
	if ((sprr_perm_el0 & GL2_SPRR_EL0_KERNEL_SLOTS_MASK) != 0)
		return false;
	uint32_t nib9 = (uint32_t)((sprr_perm_el0 >> GL2_SPRR_EL0_SLOT9_SHIFT) & 0xFULL);

	if (nib9 == 0U)
		return true;
	/* Slot 9 may be EL0 execute-only (0x9) only when kernel SPRR slot 9 is unused (0) */
	return nib9 == GL2_SPRR_EL0_SLOT9_EXEC_ONLY &&
	       ((pt->sprr_perm_el1 >> GL2_SPRR_EL0_SLOT9_SHIFT) & 0xFULL) == 0ULL;
}

static int gl2_pt_verify_kernel_exec_va(const struct gl2_pt_state *pt, uint64_t va);
static int gl2_pt_pin_kernel_exec_va(struct gl2_pt_state *pt, uint64_t va);

static __attribute__((always_inline)) inline bool gl2_pt_hcr_guest_valid(const struct gl2_pt_state *pt, uint64_t hcr)
{
	return (hcr & pt->hcr_guest_must_set) == pt->hcr_guest_must_set &&
	       (hcr & pt->hcr_guest_must_clr) == 0ULL;
}

static inline bool gl2_pt_vbar_va_well_formed(uint64_t vbar)
{
	return vbar != 0ULL && (vbar & 0x7FFULL) == 0ULL && (vbar >> 48) == 0xFFFFULL;
}

GL2_PT_NOINLINE int64_t gl2_pt_adopt_unlock_ret(struct gl2_pt_state *pt, int64_t rc)
{
	gl2_pt_adopt_lock_release(pt);
	return rc;
}

GL2_UNITY_LOCAL int64_t gl2_pt_arm_cpu(struct gl2_pt_state *pt, uint32_t cpu_id,
		       uint64_t arm_flags, const struct gl2_pt_arm_regs *cur_regs,
		       gl2_pt_arm_hw_fn arm_hw_fn, void *arm_hw_opaque)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (arm_flags != 0 && arm_flags != GL2_PT_ARM_REARM)
		return GL2_PT_ERR_INVAL;
	if (!cur_regs)
		return GL2_PT_ERR_INVAL;
	if (!cur_regs->sprr_el1_locked || !cur_regs->sprr_el0_locked)
		return GL2_PT_ERR_PERM;
	if (!gl2_pt_is_regs_mode(pt) && pt->kernel_root_pa == 0)
		return GL2_PT_ERR_IO;

	gl2_pt_adopt_lock_acquire(pt, cpu_id);

	uint32_t st = __atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE);

	if (gl2_pt_cpu_state_is_armed(st))
		return gl2_pt_adopt_unlock_ret(pt, GL2_PT_ERR_BUSY);
	if (arm_flags == GL2_PT_ARM_REARM) {
		if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE) ||
		    st != GL2_PT_CPU_PARKED_SLEEP)
			return gl2_pt_adopt_unlock_ret(pt, GL2_PT_ERR_INVAL);
	} else if (st != GL2_PT_CPU_NEVER_STARTED) {
		return gl2_pt_adopt_unlock_ret(pt, GL2_PT_ERR_INVAL);
	}

	bool has_baseline = __atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE) != 0;
	uint64_t cur_kroot = cur_regs->ttbr1_el1 & GL2_PTE_OA_MASK;
	uint32_t cur_kroot_cnp = (uint32_t)(cur_regs->ttbr1_el1 & 1ULL);

	/* Verify core architectural invariants on the calling CPU */
	if (cur_regs->sprr_perm_el1 != pt->sprr_perm_el1 ||
	    !gl2_pt_sprr_el0_valid(pt, cur_regs->sprr_perm_el0) ||
	    !gl2_pt_vbar_va_well_formed(cur_regs->vbar_el1) ||
	    (arm_flags == GL2_PT_ARM_REARM && cpu->host_vbar_el1 != 0 &&
	     cur_regs->vbar_el1 != cpu->host_vbar_el1) ||
	    cur_kroot == 0 ||
	    ((!gl2_pt_is_regs_mode(pt) || has_baseline) && cur_kroot != pt->kernel_root_pa) ||
	    (has_baseline && cur_kroot_cnp != pt->host_ttbr1_cnp) ||
	    !(cur_regs->sctlr_el1 & GL2_SCTLR_M) ||
	    !(cur_regs->hcr_el2 & GL2_HCR_E2H) ||
	    !(cur_regs->hcr_el2 & GL2_HCR_TGE) ||
	    (cur_regs->hcr_el2 & GL2_HCR_VM))
		return gl2_pt_adopt_unlock_ret(pt, GL2_PT_ERR_ACCES);

	if (!gl2_pt_is_regs_mode(pt) &&
	    gl2_pt_verify_kernel_exec_va(pt, cur_regs->vbar_el1) != GL2_PT_OK)
		return gl2_pt_adopt_unlock_ret(pt, GL2_PT_ERR_ACCES);

	if (pt->mon_ttbr0 != 0) {
		uint32_t asid = pt->asid_in_ttbr1 ?
				(uint32_t)(cur_regs->ttbr1_el1 >> 48) :
				(uint32_t)(cur_regs->ttbr0_el1 >> 48);
		if (asid == pt->boot.mon_asid)
			return gl2_pt_adopt_unlock_ret(pt, GL2_PT_ERR_ACCES);
	}

	uint64_t tcr = cur_regs->tcr_el1;
	uint32_t t1sz = (uint32_t)((tcr & GL2_TCR_T1SZ_MASK) >> GL2_TCR_T1SZ_SHIFT);
	uint32_t a1 = (tcr & GL2_TCR_A1) ? 1U : 0U;

	if ((tcr & GL2_TCR_TG0_MASK) != GL2_TCR_TG0_16K ||
	    (tcr & GL2_TCR_TG1_MASK) != GL2_TCR_TG1_16K ||
	    (tcr & GL2_TCR_EPD1) != 0 ||
	    (tcr & GL2_TCR_DS) != 0 ||
	    a1 != pt->asid_in_ttbr1 ||
	    !gl2_pt_t0sz_valid_for_level(pt->boot.kernel_root_level, t1sz) ||
	    !gl2_pt_tcr_t0sz_ok(pt, tcr))
		return gl2_pt_adopt_unlock_ret(pt, GL2_PT_ERR_ACCES);

	uint64_t next_tcr_latched = 0;
	uint64_t next_sctlr_latched = 0;

	if (has_baseline) {
		uint64_t cur_tcr_latched = __atomic_load_n(&cpu->tcr_oneway_latched,
							   __ATOMIC_ACQUIRE);
		uint64_t cur_sctlr_latched = __atomic_load_n(&cpu->sctlr_oneway_latched,
							     __ATOMIC_ACQUIRE);

		if (cur_regs->mair_el1 != pt->host_mair_el1 ||
		    cur_regs->hcr_el2 != pt->host_hcr_el2 ||
		    cur_regs->hcrx_el2 != pt->host_hcrx_el2 ||
		    cur_regs->sprr_umask0 != pt->host_sprr_umask0 ||
		    !gl2_pt_reg_policy_check(tcr, pt->host_tcr_el1,
					     pt->tcr_mutable_mask,
					     pt->tcr_set_only_mask,
					     pt->tcr_clr_only_mask,
					     cur_tcr_latched,
					     &next_tcr_latched) ||
		    !gl2_pt_reg_policy_check(cur_regs->sctlr_el1, pt->host_sctlr_el1,
					     pt->sctlr_mutable_mask,
					     pt->sctlr_set_only_mask,
					     pt->sctlr_clr_only_mask,
					     cur_sctlr_latched,
					     &next_sctlr_latched))
			return gl2_pt_adopt_unlock_ret(pt, GL2_PT_ERR_ACCES);
	} else {
		next_tcr_latched = gl2_pt_reg_oneway_initial(cur_regs->tcr_el1,
							     pt->tcr_set_only_mask,
							     pt->tcr_clr_only_mask);
		next_sctlr_latched = gl2_pt_reg_oneway_initial(cur_regs->sctlr_el1,
							       pt->sctlr_set_only_mask,
							       pt->sctlr_clr_only_mask);
	}

	uint64_t armed_user_root = 0;

	if (!(tcr & GL2_TCR_EPD0)) {
		uint64_t ttbr0_mask = (gl2_pt_is_regs_mode(pt) &&
				       (tcr & GL2_TCR_T0SZ_MASK) == 16ULL) ?
				      GL2_PTE_L0_16K_OA_MASK : GL2_PTE_OA_MASK;
		uint64_t ttbr0_pa = cur_regs->ttbr0_el1 & ttbr0_mask;

		if (!gl2_pt_is_regs_mode(pt)) {
			int rc = gl2_pt_pin_user_root(pt, ttbr0_pa);

			if (rc != GL2_PT_OK)
				return gl2_pt_adopt_unlock_ret(pt, rc);
		}
		armed_user_root = ttbr0_pa;
	}

	if (!gl2_pt_is_regs_mode(pt) &&
	    (!has_baseline || (cpu->host_vbar_el1 == 0 &&
			       cur_regs->vbar_el1 != pt->host_vbar_el1))) {
		int vrc = gl2_pt_pin_kernel_exec_va(pt, cur_regs->vbar_el1);

		if (vrc != GL2_PT_OK) {
			if (armed_user_root != 0)
				gl2_pt_unpin_root(pt, armed_user_root);
			return gl2_pt_adopt_unlock_ret(pt, vrc);
		}
	}

	if (!has_baseline) {
		if (gl2_pt_is_regs_mode(pt))
			pt->kernel_root_pa = cur_kroot;
		pt->host_ttbr1_cnp = cur_kroot_cnp;
		pt->host_tcr_el1 = cur_regs->tcr_el1;
		pt->host_sctlr_el1 = cur_regs->sctlr_el1;
		pt->host_mair_el1 = cur_regs->mair_el1;
		pt->host_hcr_el2 = cur_regs->hcr_el2;
		pt->host_hcrx_el2 = cur_regs->hcrx_el2;
		pt->host_hacr_el2 = cur_regs->hacr_el2;
		pt->host_vbar_el1 = cur_regs->vbar_el1;
		pt->host_sprr_perm_el0 = cur_regs->sprr_perm_el0;
		pt->host_sprr_umask0 = cur_regs->sprr_umask0;
		pt->hw_has_hcx = gl2_pt_hw_probe_hcx() ? 2U : 1U;
		__atomic_store_n(&pt->host_baseline_captured, 1U, __ATOMIC_RELEASE);
		gl2_pt_clean_poc(pt, offsetof(struct gl2_pt_state, cpus));
	}

	/* Ensure no stale Stage-2 root remains installed before locking GXF */
	gl2_pt_write_vttbr(pt, 0ULL);

	if (arm_hw_fn)
		arm_hw_fn(arm_hw_opaque);
	if (arm_flags == GL2_PT_ARM_REARM)
		gl2_pt_tlbi_all(pt);

	cpu->active_user_root_pa = armed_user_root;
	cpu->active_user_granule = GL2_PT_GRANULE_16K;
	cpu->pinned_user_root_granule = GL2_PT_GRANULE_16K;
	cpu->active_user_root_level = (uint8_t)pt->boot.user_root_level;
	cpu->active_user_t0sz = (uint8_t)(cur_regs->tcr_el1 & GL2_TCR_T0SZ_MASK);
	cpu->active_s2_root_pa = 0;
	cpu->active_s2_root_pages = 0;
	cpu->in_guest_ctx = 0;
	cpu->host_vbar_el1 = cur_regs->vbar_el1;
	cpu->guest_vbar_active = 0;
	__atomic_store_n(&cpu->tcr_oneway_latched, next_tcr_latched, __ATOMIC_RELEASE);
	__atomic_store_n(&cpu->sctlr_oneway_latched, next_sctlr_latched, __ATOMIC_RELEASE);
	__atomic_store_n(&cpu->cpu_state,
			 (arm_flags == GL2_PT_ARM_REARM) ?
			 GL2_PT_CPU_REARMED : GL2_PT_CPU_ARMED,
			 __ATOMIC_RELEASE);
	__atomic_fetch_or(&pt->armed_cpu_mask, 1U << cpu_id, __ATOMIC_RELEASE);

	gl2_pt_adopt_lock_release(pt);
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_set_tcr(struct gl2_pt_state *pt, uint32_t cpu_id,
		       uint64_t tcr_el1, uint64_t *caller_tcr_slot)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;

	uint64_t cur_tcr_latched = __atomic_load_n(&cpu->tcr_oneway_latched, __ATOMIC_ACQUIRE);
	uint64_t next_tcr_latched = cur_tcr_latched;

	if (!gl2_pt_reg_policy_check(tcr_el1, pt->host_tcr_el1,
				     pt->tcr_mutable_mask | GL2_TCR_TG0_MASK,
				     pt->tcr_set_only_mask,
				     pt->tcr_clr_only_mask,
				     cur_tcr_latched,
				     &next_tcr_latched))
		return GL2_PT_ERR_ACCES;

	uint64_t got_tg0 = tcr_el1 & GL2_TCR_TG0_MASK;
	uint32_t t0sz = (uint32_t)(tcr_el1 & GL2_TCR_T0SZ_MASK);
	uint32_t new_gran = cpu->active_user_granule;

	if (!gl2_pt_granule_from_tg0(got_tg0, &new_gran))
		return GL2_PT_ERR_INVAL;

	if (gl2_pt_is_regs_mode(pt)) {
		if (t0sz < 16U || t0sz > 48U)
			return GL2_PT_ERR_ACCES;
	} else {
		/*
		 * Validate against the granule active_user_root_pa was actually
		 * pinned as (pinned_user_root_granule), NOT active_user_granule:
		 * a prior SET_TCR(EPD0=1, TG0=16K) updates live TG0 without
		 * changing the pinned TTBR0 root, so EPD0=0 must still match
		 * the pinned root's granule to prevent 4K/64K vs 16K walk confusion.
		 */
		uint32_t pinned_gran = cpu->pinned_user_root_granule;
		uint64_t req_tg0 = gl2_pt_tg0_for_granule(pinned_gran);

		if (tcr_el1 & GL2_TCR_EPD0) {
			if (got_tg0 != req_tg0 && got_tg0 != GL2_TCR_TG0_16K)
				return GL2_PT_ERR_ACCES;
			if (t0sz < 16U || t0sz > 48U)
				return GL2_PT_ERR_ACCES;
		} else {
			/* Do not enable lower-half walks without a matching active user root */
			if (cpu->active_user_root_pa == 0 || got_tg0 != req_tg0)
				return GL2_PT_ERR_ACCES;
			if (!gl2_pt_t0sz_valid_for_granule(pinned_gran,
							   cpu->active_user_root_level, t0sz))
				return GL2_PT_ERR_ACCES;
		}
	}

	if (caller_tcr_slot)
		*caller_tcr_slot = tcr_el1;
	else
		gl2_pt_write_tcr(pt, tcr_el1);
	cpu->active_user_granule = (uint8_t)new_gran;
	cpu->active_user_t0sz = (uint8_t)t0sz;
	if (next_tcr_latched != cur_tcr_latched)
		__atomic_store_n(&cpu->tcr_oneway_latched, next_tcr_latched, __ATOMIC_RELEASE);

	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_set_sctlr(struct gl2_pt_state *pt, uint32_t cpu_id,
			 uint64_t sctlr_el1)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;

	uint64_t cur_sctlr_latched = __atomic_load_n(&cpu->sctlr_oneway_latched, __ATOMIC_ACQUIRE);
	uint64_t next_sctlr_latched = cur_sctlr_latched;

	if (!gl2_pt_reg_policy_check(sctlr_el1, pt->host_sctlr_el1,
				     pt->sctlr_mutable_mask,
				     pt->sctlr_set_only_mask,
				     pt->sctlr_clr_only_mask,
				     cur_sctlr_latched,
				     &next_sctlr_latched))
		return GL2_PT_ERR_ACCES;

	gl2_pt_write_sctlr_nosync(pt, sctlr_el1);
	if (next_sctlr_latched != cur_sctlr_latched)
		__atomic_store_n(&cpu->sctlr_oneway_latched, next_sctlr_latched, __ATOMIC_RELEASE);
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_set_mair(struct gl2_pt_state *pt, uint32_t cpu_id,
			uint64_t mair_el1)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;

	if (mair_el1 != pt->host_mair_el1)
		return GL2_PT_ERR_ACCES;

	gl2_pt_write_mair(pt, mair_el1);
	return GL2_PT_OK;
}

GL2_LEAN_LOCAL int64_t gl2_pt_set_hcr(struct gl2_pt_state *pt, uint32_t cpu_id,
		       uint64_t hcr_el2)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;

	/* Class 1: exact host baseline (E2H=1, TGE=1, VM=0, TIDCP=0) */
	if (hcr_el2 == pt->host_hcr_el2) {
		gl2_pt_write_hcr(pt, hcr_el2);
		if (cpu->guest_vbar_active && cpu->host_vbar_el1 != 0) {
			gl2_pt_write_vbar(pt, cpu->host_vbar_el1);
			cpu->guest_vbar_active = 0;
		}
		cpu->in_guest_ctx = 0;
		return GL2_PT_OK;
	}

	/*
	 * Guest class (ordinary, nested vEL2 E2H=1/0, nested L2 with optional
	 * DC=1 and TACR=0): requires an active validated Stage-2 root plus
	 * E2H=1, TGE=0, VM=1, SWIO=1, TIDCP=1.
	 *
	 * KVM's transient TGE=0 windows with VM=0 (TLB maintenance) or TIDCP=0
	 * (vEL2 AT fast path) are NEVER permitted via free-standing SET_HCR;
	 * they execute exclusively inside GL2_PT_OP_STAGE2_TLBI and
	 * GL2_PT_OP_AT_EXEC and always restore host_hcr_el2 before exit.
	 */
	if (cpu->active_s2_root_pa == 0)
		return GL2_PT_ERR_ACCES;
	if (!gl2_pt_hcr_guest_valid(pt, hcr_el2))
		return GL2_PT_ERR_ACCES;

	uint64_t gvbar = __atomic_load_n(&pt->guest_vbar_el1[0], __ATOMIC_ACQUIRE);

	if (gvbar == 0 && !gl2_pt_is_regs_mode(pt))
		return GL2_PT_ERR_ACCES;
	if (gvbar != 0 && cpu->host_vbar_el1 == 0)
		return GL2_PT_ERR_IO;

	gl2_pt_write_hcr(pt, hcr_el2);
	if (gvbar != 0) {
		gl2_pt_write_vbar(pt, gvbar);
		cpu->guest_vbar_active = 1U;
	}
	cpu->in_guest_ctx = 1U;
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_set_stage2(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t s2_root_pa, uint64_t vttbr_meta,
			  uint64_t vtcr_el2)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;

	if (s2_root_pa == 0) {
		if (vttbr_meta != 0 || vtcr_el2 != 0)
			return GL2_PT_ERR_INVAL;
		if (cpu->in_guest_ctx)
			return GL2_PT_ERR_BUSY;
		uint64_t prev = cpu->active_s2_root_pa;
		uint32_t prev_pages = cpu->active_s2_root_pages;

		/* Synchronize VTTBR_EL2=0 before releasing an active root's pin */
		if (prev != 0)
			gl2_pt_write_vttbr(pt, 0ULL);
		else
			gl2_pt_write_vttbr_nosync(pt, 0ULL);
		cpu->active_s2_root_pa = 0;
		cpu->active_s2_root_pages = 0;
		gl2_pt_unpin_s2_root_pages(pt, prev, prev_pages);
		return GL2_PT_OK;
	}

	if ((vttbr_meta & ~GL2_VTTBR_META_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t req_level = 0, req_pages = 0;
	int rc = gl2_pt_validate_vtcr(vtcr_el2, &req_level, &req_pages);

	if (rc != GL2_PT_OK)
		return rc;

	if (gl2_pt_is_regs_mode(pt)) {
		if (!gl2_pt_s2_root_span_valid(s2_root_pa, req_pages))
			return GL2_PT_ERR_INVAL;
	} else {
		rc = gl2_pt_pin_s2_root_pages(pt, s2_root_pa, req_pages, true, req_level);
		if (rc != GL2_PT_OK)
			return rc;
	}

	uint64_t new_vttbr = (vttbr_meta & GL2_VTTBR_META_MASK) |
			     (s2_root_pa & GL2_PTE_OA_MASK);
	uint64_t prev = cpu->active_s2_root_pa;
	uint32_t prev_pages = cpu->active_s2_root_pages;

	gl2_pt_write_vtcr(pt, vtcr_el2);
	/* Synchronize VTTBR_EL2 before unpinning a different previous Stage-2 root */
	if (prev != 0 && (prev != s2_root_pa || prev_pages != req_pages))
		gl2_pt_write_vttbr(pt, new_vttbr);
	else
		gl2_pt_write_vttbr_nosync(pt, new_vttbr);
	cpu->active_s2_root_pa = s2_root_pa;
	cpu->active_s2_root_pages = (uint8_t)req_pages;
	gl2_pt_unpin_s2_root_pages(pt, prev, prev_pages);
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_enter_guest_ctx(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t s2_root_pa, uint64_t vttbr_meta,
			       uint64_t vtcr_el2, uint64_t guest_hcr_el2,
			       uint64_t guest_hcrx_el2)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!gl2_pt_hw_has_hcx(pt) && guest_hcrx_el2 != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_hcr_guest_valid(pt, guest_hcr_el2))
		return GL2_PT_ERR_ACCES;

	uint32_t vbar_slot = (uint32_t)((vttbr_meta & GL2_PT_ENTER_VBAR_SLOT_MASK) >>
					GL2_PT_ENTER_VBAR_SLOT_SHIFT);
	uint64_t clean_vttbr_meta = vttbr_meta & ~GL2_PT_ENTER_VBAR_SLOT_MASK;
	uint64_t gvbar = __atomic_load_n(&pt->guest_vbar_el1[vbar_slot], __ATOMIC_ACQUIRE);

	if (gvbar == 0) {
		if (!gl2_pt_is_regs_mode(pt) || vbar_slot != 0)
			return GL2_PT_ERR_ACCES;
	} else if (cpu->host_vbar_el1 == 0) {
		return GL2_PT_ERR_IO;
	}

	if (s2_root_pa == 0) {
		/* Reuse already-loaded Stage-2 root (KVM split load_stage2 + enter_guest) */
		if (clean_vttbr_meta != 0 || vtcr_el2 != 0)
			return GL2_PT_ERR_INVAL;
		if (cpu->active_s2_root_pa == 0)
			return GL2_PT_ERR_ACCES;
		gl2_pt_write_hcrx(pt, guest_hcrx_el2);
		gl2_pt_write_hcr(pt, guest_hcr_el2);
		if (gvbar != 0) {
			gl2_pt_write_vbar(pt, gvbar);
			cpu->guest_vbar_active = 1U;
		}
		cpu->in_guest_ctx = 1U;
		return GL2_PT_OK;
	}

	if ((clean_vttbr_meta & ~GL2_VTTBR_META_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	uint32_t req_level = 0, req_pages = 0;
	int rc = gl2_pt_validate_vtcr(vtcr_el2, &req_level, &req_pages);

	if (rc != GL2_PT_OK)
		return rc;

	if (gl2_pt_is_regs_mode(pt)) {
		if (!gl2_pt_s2_root_span_valid(s2_root_pa, req_pages))
			return GL2_PT_ERR_INVAL;
	} else {
		rc = gl2_pt_pin_s2_root_pages(pt, s2_root_pa, req_pages, true, req_level);
		if (rc != GL2_PT_OK)
			return rc;
	}

	uint64_t new_vttbr = (clean_vttbr_meta & GL2_VTTBR_META_MASK) |
			     (s2_root_pa & GL2_PTE_OA_MASK);
	uint64_t prev = cpu->active_s2_root_pa;
	uint32_t prev_pages = cpu->active_s2_root_pages;

	gl2_pt_write_vtcr(pt, vtcr_el2);
	/* Synchronize VTTBR_EL2 before unpinning a different previous Stage-2 root */
	if (prev != 0 && (prev != s2_root_pa || prev_pages != req_pages))
		gl2_pt_write_vttbr(pt, new_vttbr);
	else
		gl2_pt_write_vttbr_nosync(pt, new_vttbr);
	gl2_pt_write_hcrx(pt, guest_hcrx_el2);
	gl2_pt_write_hcr(pt, guest_hcr_el2);
	if (gvbar != 0) {
		gl2_pt_write_vbar(pt, gvbar);
		cpu->guest_vbar_active = 1U;
	}
	cpu->active_s2_root_pa = s2_root_pa;
	cpu->active_s2_root_pages = (uint8_t)req_pages;
	cpu->in_guest_ctx = 1U;
	gl2_pt_unpin_s2_root_pages(pt, prev, prev_pages);
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_leave_guest_ctx(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t leave_flags)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if ((leave_flags & ~(GL2_PT_LEAVE_UNPIN_S2 | GL2_PT_LEAVE_SKIP_HCRX)) != 0)
		return GL2_PT_ERR_INVAL;

	if (!(leave_flags & GL2_PT_LEAVE_SKIP_HCRX))
		gl2_pt_write_hcrx(pt, pt->host_hcrx_el2);
	gl2_pt_write_hcr(pt, pt->host_hcr_el2);
	if (cpu->guest_vbar_active && cpu->host_vbar_el1 != 0) {
		gl2_pt_write_vbar(pt, cpu->host_vbar_el1);
		cpu->guest_vbar_active = 0;
	}
	cpu->in_guest_ctx = 0;

	if (leave_flags & GL2_PT_LEAVE_UNPIN_S2) {
		uint64_t prev = cpu->active_s2_root_pa;
		uint32_t prev_pages = cpu->active_s2_root_pages;

		/* Synchronize VTTBR_EL2=0 before releasing an active root's pin */
		if (prev != 0)
			gl2_pt_write_vttbr(pt, 0ULL);
		else
			gl2_pt_write_vttbr_nosync(pt, 0ULL);
		cpu->active_s2_root_pa = 0;
		cpu->active_s2_root_pages = 0;
		gl2_pt_unpin_s2_root_pages(pt, prev, prev_pages);
	}
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_stage2_tlbi(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t s2_root_pa, uint64_t vttbr_meta,
			   uint64_t tlbi_op, uint64_t arg0, uint64_t arg1)
{
	const uint64_t known_tlbi_flags = GL2_PT_S2_TLBI_F_LEAF | GL2_PT_S2_TLBI_F_SKIP_S1;
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if ((vttbr_meta & ~GL2_VTTBR_META_MASK) != 0)
		return GL2_PT_ERR_INVAL;

	bool has_vtcr = (tlbi_op & GL2_PT_S2_TLBI_OP_HAS_VTCR) != 0;
	uint64_t vtcr_el2 = has_vtcr ? (tlbi_op >> GL2_PT_S2_TLBI_VTCR_SHIFT) : 0ULL;
	uint64_t op = tlbi_op & GL2_PT_S2_TLBI_OP_MASK;

	if (has_vtcr) {
		if ((tlbi_op & ~0xFFFFFFFF800000FFULL) != 0 || s2_root_pa == 0)
			return GL2_PT_ERR_INVAL;
	} else if (tlbi_op != op) {
		return GL2_PT_ERR_INVAL;
	}

	switch (op) {
	case GL2_PT_S2_TLBI_VMALLS12:
		if (s2_root_pa == 0 || arg0 != 0 || arg1 != 0)
			return GL2_PT_ERR_INVAL;
		break;

	case GL2_PT_S2_TLBI_IPA:
	case GL2_PT_S2_TLBI_IPA_NSH:
		if (s2_root_pa == 0 || (arg0 >> 36) != 0 || (arg1 & ~known_tlbi_flags) != 0)
			return GL2_PT_ERR_INVAL;
		break;

	case GL2_PT_S2_TLBI_IPA_RANGE: {
		uint32_t count = (uint32_t)(arg1 & 0xFFFFFFFFULL);
		uint64_t flags = arg1 >> 32;

		if (s2_root_pa == 0 || count == 0 || count > GL2_PT_S2_TLBI_MAX_PAGES ||
		    (flags & ~known_tlbi_flags) != 0 ||
		    (arg0 & 3ULL) != 0 ||
		    (arg0 >> 36) != 0 ||
		    ((uint64_t)count << 2) > (1ULL << 36) - arg0)
			return GL2_PT_ERR_INVAL;
		break;
	}

	case GL2_PT_S2_TLBI_CPU_CTX:
		if (arg0 != 0 || arg1 != 0)
			return GL2_PT_ERR_INVAL;
		if (s2_root_pa == 0 && vttbr_meta != 0)
			return GL2_PT_ERR_INVAL;
		break;

	case GL2_PT_S2_TLBI_S1E2:
		if (s2_root_pa == 0 || arg1 > GL2_PT_S1E2_TLBI_RVAALE1IS)
			return GL2_PT_ERR_INVAL;
		break;

	default:
		return GL2_PT_ERR_INVAL;
	}

	uint64_t vttbr = 0;
	uint32_t tlbi_pages = 0;
	bool pinned = false;

	if (s2_root_pa != 0) {
		uint32_t req_level = 0;
		bool check_level = false;

		if (has_vtcr) {
			int vrc = gl2_pt_validate_vtcr(vtcr_el2, &req_level, &tlbi_pages);

			if (vrc != GL2_PT_OK)
				return vrc;
			check_level = true;
		} else if (s2_root_pa == cpu->active_s2_root_pa &&
			   cpu->active_s2_root_pages > 0) {
			tlbi_pages = (uint32_t)cpu->active_s2_root_pages;
		} else if (gl2_pt_is_regs_mode(pt)) {
			tlbi_pages = 1U;
		} else {
			/*
			 * In FULL mode, a non-active Stage-2 root requires
			 * HAS_VTCR so the monitor validates and pins all N
			 * concatenated root pages and switches VTCR_EL2.
			 */
			return GL2_PT_ERR_INVAL;
		}
		if (gl2_pt_is_regs_mode(pt)) {
			if (!gl2_pt_s2_root_span_valid(s2_root_pa, tlbi_pages))
				return GL2_PT_ERR_INVAL;
		} else {
			int rc = gl2_pt_pin_s2_root_pages(pt, s2_root_pa, tlbi_pages,
							  check_level, req_level);

			if (rc != GL2_PT_OK)
				return rc;
			gl2_pt_temp_s2_pin_set(cpu, s2_root_pa, tlbi_pages);
			pinned = true;
		}
		vttbr = (vttbr_meta & GL2_VTTBR_META_MASK) |
			(s2_root_pa & GL2_PTE_OA_MASK);
	}

	gl2_pt_do_s2_tlbi(pt, cpu, vttbr, has_vtcr, vtcr_el2, op, arg0, arg1);
	if (pinned)
		gl2_pt_temp_s2_unpin(pt, cpu);
	return GL2_PT_OK;
}

/* --- Operation 0x011B: AT_EXEC (mediated guest/nested AT instruction) --- */

GL2_UNITY_HELPER int64_t gl2_pt_at_exec(struct gl2_pt_state *pt, uint32_t cpu_id,
		       uint64_t req_pa, uint64_t flags, uint64_t *par_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (par_out)
		*par_out = 1ULL; /* PAR_EL1.F */
	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu || flags != 0 || (req_pa & 7ULL) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!gl2_pt_range_in_ram(pt, req_pa, sizeof(struct gl2_pt_at_req)))
		return GL2_PT_ERR_FAULT;

	if (!gl2_pt_is_regs_mode(pt)) {
		uint64_t *frames = gl2_pt_frames(pt);
		uint64_t first_pfn = gl2_pt_pa_to_pfn(pt, req_pa & ~GL2_PT_PAGE_MASK);
		uint64_t last_pfn = gl2_pt_pa_to_pfn(pt,
					(req_pa + sizeof(struct gl2_pt_at_req) - 1ULL) &
					~GL2_PT_PAGE_MASK);

		for (uint64_t p = first_pfn; p <= last_pfn; p++) {
			if (gl2_fr_type(__atomic_load_n(&frames[p], __ATOMIC_ACQUIRE)) ==
			    GL2_PT_FRAME_MONITOR)
				return GL2_PT_ERR_ACCES;
		}
	}

	struct gl2_pt_at_req req;
	const uint8_t *src = (const uint8_t *)gl2_pt_pa_to_va(pt, req_pa);
	uint8_t *dst = (uint8_t *)&req;

	for (size_t b = 0; b < sizeof(req); b++)
		dst[b] = src[b];

	if (req.at_op > GL2_PT_AT_S1E1A ||
	    (req.flags & ~(GL2_PT_AT_F_PAN | GL2_PT_AT_F_SWITCH_S2)) != 0 ||
	    req.reserved[0] != 0 || req.reserved[1] != 0)
		return GL2_PT_ERR_INVAL;

	/*
	 * AT_EXEC runs wholly inside GL2 with zero guest instructions executed,
	 * so TIDCP=0 (KVM's vEL2 AT fast path: (host & ~TGE) | VM [| NV | NV1])
	 * is safe here provided E2H=1, TGE=0, VM=1 and a validated Stage-2 root
	 * is installed for the AT instruction.
	 */
	if ((req.hcr_el2 & (GL2_HCR_E2H | GL2_HCR_VM)) != (GL2_HCR_E2H | GL2_HCR_VM) ||
	    (req.hcr_el2 & GL2_HCR_TGE) != 0)
		return GL2_PT_ERR_ACCES;

	uint64_t vttbr = 0;
	uint32_t at_s2_pages = 0;
	bool pinned = false;

	if (req.flags & GL2_PT_AT_F_SWITCH_S2) {
		if (req.s2_root_pa == 0 || (req.vttbr_meta & ~GL2_VTTBR_META_MASK) != 0)
			return GL2_PT_ERR_INVAL;
		uint32_t req_level = 0;
		int rc = gl2_pt_validate_vtcr(req.vtcr_el2, &req_level, &at_s2_pages);

		if (rc != GL2_PT_OK)
			return rc;
		if (gl2_pt_is_regs_mode(pt)) {
			if (!gl2_pt_s2_root_span_valid(req.s2_root_pa, at_s2_pages))
				return GL2_PT_ERR_INVAL;
		} else {
			rc = gl2_pt_pin_s2_root_pages(pt, req.s2_root_pa, at_s2_pages,
						      true, req_level);
			if (rc != GL2_PT_OK)
				return rc;
			gl2_pt_temp_s2_pin_set(cpu, req.s2_root_pa, at_s2_pages);
			pinned = true;
		}
		vttbr = (req.vttbr_meta & GL2_VTTBR_META_MASK) |
			(req.s2_root_pa & GL2_PTE_OA_MASK);
	} else {
		if (req.s2_root_pa != 0 || req.vttbr_meta != 0 || req.vtcr_el2 != 0)
			return GL2_PT_ERR_INVAL;
		if (cpu->active_s2_root_pa == 0)
			return GL2_PT_ERR_ACCES;
	}

	uint64_t par = gl2_pt_do_at_exec(pt, cpu, &req, vttbr);

	if (pinned)
		gl2_pt_temp_s2_unpin(pt, cpu);
	if (par_out)
		*par_out = par;
	return GL2_PT_OK;
}

/* --- Operations 0x0115..0x0116: SET_CPU_START, PREPARE_SLEEP, reset entry --- */

static int gl2_pt_verify_kernel_exec_va(const struct gl2_pt_state *pt, uint64_t va)
{
	static const uint8_t lvl_shift[4] = { 47U, 36U, 25U, 14U };
	uint64_t tbl_pa = pt->kernel_root_pa;

	if (tbl_pa == 0 || !gl2_pt_pa_in_ram(pt, tbl_pa))
		return GL2_PT_ERR_IO;

	for (uint32_t lvl = pt->boot.kernel_root_level; lvl <= 3U; lvl++) {
		uint32_t idx = (uint32_t)((va >> lvl_shift[lvl]) &
					  (gl2_pt_max_entries(lvl) - 1U));
		const uint64_t *tbl = (const uint64_t *)gl2_pt_pa_to_va(pt, tbl_pa);
		uint64_t pte = __atomic_load_n(&tbl[idx], __ATOMIC_ACQUIRE);

		if (!(pte & GL2_PTE_VALID) || (pte & GL2_PTE_HIGH_OA_MASK))
			return GL2_PT_ERR_ACCES;

		if (lvl < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			if (pte & GL2_PTE_TABLE_ATTR_MASK)
				return GL2_PT_ERR_ACCES;
			tbl_pa = pte & GL2_PTE_OA_MASK;
			if (!gl2_pt_pa_in_ram(pt, tbl_pa))
				return GL2_PT_ERR_ACCES;
			continue;
		}

		/* Leaf descriptor: L3 page or L2 32 MiB block */
		uint64_t target_pa;

		if (lvl == 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			target_pa = pte & GL2_PTE_OA_MASK;
		} else if (lvl == 2U && !(pte & GL2_PTE_TYPE_TABLE_PAGE) &&
			   !(pte & GL2_PTE_L2_BLOCK_LOW_OA)) {
			uint64_t block_pa = pte & GL2_PTE_L2_BLOCK_OA_MASK;

			target_pa = block_pa + ((va & GL2_PT_L2_BLOCK_MASK) & ~GL2_PT_PAGE_MASK);
		} else {
			return GL2_PT_ERR_ACCES;
		}

		if (!gl2_pt_pa_in_ram(pt, target_pa))
			return GL2_PT_ERR_ACCES;

		struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, pte);

		if (!perm.k_exec || perm.writable)
			return GL2_PT_ERR_ACCES;

		uint64_t pfn = gl2_pt_pa_to_pfn(pt, target_pa);
		uint64_t fr = __atomic_load_n(&gl2_pt_frames(pt)[pfn], __ATOMIC_ACQUIRE);

		if (gl2_fr_type(fr) != GL2_PT_FRAME_KERNEL_EXEC)
			return GL2_PT_ERR_ACCES;
		return GL2_PT_OK;
	}

	return GL2_PT_ERR_ACCES;
}

static int gl2_pt_validate_start_req(const struct gl2_pt_state *pt,
				     const struct gl2_pt_cpu_state *target_cpu,
				     const struct gl2_pt_cpu_start_req *req,
				     uint64_t *next_tcr_latched_out,
				     uint64_t *next_sctlr_latched_out)
{
	uint64_t cur_tcr_latched = __atomic_load_n(&target_cpu->tcr_oneway_latched,
						   __ATOMIC_ACQUIRE);
	uint64_t cur_sctlr_latched = __atomic_load_n(&target_cpu->sctlr_oneway_latched,
						     __ATOMIC_ACQUIRE);

	if (req->flags != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_vbar_va_well_formed(req->vbar_el1) || (req->entry_va & 3ULL) != 0 ||
	    req->entry_va == 0)
		return GL2_PT_ERR_INVAL;
	if ((req->kernel_root_pa & ~(GL2_PTE_OA_MASK | 1ULL)) != 0 ||
	    (req->kernel_root_pa & GL2_PTE_OA_MASK) != pt->kernel_root_pa ||
	    ((req->kernel_root_pa & 1ULL) != 0 && pt->host_ttbr1_cnp == 0))
		return GL2_PT_ERR_ACCES;
	if (req->mair_el1 != pt->host_mair_el1)
		return GL2_PT_ERR_ACCES;
	if (!gl2_pt_reg_policy_check(req->tcr_el1, pt->host_tcr_el1,
				     pt->tcr_mutable_mask,
				     pt->tcr_set_only_mask,
				     pt->tcr_clr_only_mask,
				     cur_tcr_latched,
				     next_tcr_latched_out))
		return GL2_PT_ERR_ACCES;
	/* Secondary/wake entry starts with EPD0=1 (no user root active yet) */
	if (!(req->tcr_el1 & GL2_TCR_EPD0) || !gl2_pt_tcr_t0sz_ok(pt, req->tcr_el1))
		return GL2_PT_ERR_ACCES;
	if (!gl2_pt_reg_policy_check(req->sctlr_el1, pt->host_sctlr_el1,
				     pt->sctlr_mutable_mask,
				     pt->sctlr_set_only_mask,
				     pt->sctlr_clr_only_mask,
				     cur_sctlr_latched,
				     next_sctlr_latched_out))
		return GL2_PT_ERR_ACCES;

	if (gl2_pt_is_regs_mode(pt))
		return GL2_PT_OK;
	int vrc = gl2_pt_verify_kernel_exec_va(pt, req->vbar_el1);

	if (vrc != GL2_PT_OK)
		return vrc;
	return gl2_pt_verify_kernel_exec_va(pt, req->entry_va);
}

GL2_UNITY_HELPER int64_t gl2_pt_set_cpu_start(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t target_cpu_id, uint64_t req_pa,
			     uint64_t flags)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_on_mutation(pt);
	if (!cpu || target_cpu_id >= GL2_PT_MAX_CPUS || flags != 0 || (req_pa & 7ULL) != 0)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!gl2_pt_range_in_ram(pt, req_pa, sizeof(struct gl2_pt_cpu_start_req)))
		return GL2_PT_ERR_FAULT;

	if (!gl2_pt_is_regs_mode(pt)) {
		uint64_t *frames = gl2_pt_frames(pt);
		uint64_t first_pfn = gl2_pt_pa_to_pfn(pt, req_pa & ~GL2_PT_PAGE_MASK);
		uint64_t last_pfn = gl2_pt_pa_to_pfn(pt,
					(req_pa + sizeof(struct gl2_pt_cpu_start_req) - 1ULL) &
					~GL2_PT_PAGE_MASK);

		for (uint64_t p = first_pfn; p <= last_pfn; p++) {
			if (gl2_fr_type(__atomic_load_n(&frames[p], __ATOMIC_ACQUIRE)) ==
			    GL2_PT_FRAME_MONITOR)
				return GL2_PT_ERR_ACCES;
		}
	}

	/* Copy caller request via monitor-owned TTBR0 into private stack before validation */
	struct gl2_pt_cpu_start_req req;
	const uint8_t *src = (const uint8_t *)gl2_pt_pa_to_va(pt, req_pa);
	uint8_t *dst = (uint8_t *)&req;

	for (size_t b = 0; b < sizeof(req); b++)
		dst[b] = src[b];

	int rc = gl2_pt_validate_start_req(pt, &pt->cpus[target_cpu_id], &req, NULL, NULL);

	if (rc != GL2_PT_OK)
		return rc;

	/* Normalize kernel_root_pa to carry boot CPU's TTBR1_EL1.CnP bit consistently */
	req.kernel_root_pa = pt->kernel_root_pa | (uint64_t)pt->host_ttbr1_cnp;

	gl2_pt_adopt_lock_acquire(pt, cpu_id);
	pt->cpus[target_cpu_id].start_req = req;
	__atomic_store_n(&pt->cpus[target_cpu_id].start_req_valid, 1U, __ATOMIC_RELEASE);
	gl2_pt_clean_poc(&pt->cpus[target_cpu_id], sizeof(pt->cpus[target_cpu_id]));
	gl2_pt_adopt_lock_release(pt);
#ifndef GL2_PT_HOST
	__asm__ volatile("dsb sy\n\tsev\n\t" ::: "memory");
#endif
	return GL2_PT_OK;
}

static void gl2_pt_cpu_park_roots_locked(struct gl2_pt_state *pt,
					 struct gl2_pt_cpu_state *cpu,
					 uint32_t cpu_id,
					 uint8_t sleep_dcache)
{
	uint64_t prev_user = cpu->active_user_root_pa;
	uint64_t prev_s2 = cpu->active_s2_root_pa;
	uint32_t prev_s2_pages = cpu->active_s2_root_pages;

	cpu->active_user_root_pa = 0ULL;
	cpu->active_user_granule = GL2_PT_GRANULE_16K;
	cpu->pinned_user_root_granule = GL2_PT_GRANULE_16K;
	cpu->active_user_root_level = (uint8_t)pt->boot.user_root_level;
	cpu->active_user_t0sz = (uint8_t)(pt->host_tcr_el1 & GL2_TCR_T0SZ_MASK);
	cpu->active_s2_root_pa = 0ULL;
	cpu->active_s2_root_pages = 0U;
	cpu->guest_vbar_active = 0U;
	cpu->sleep_disabled_dcache = sleep_dcache;
	__atomic_store_n(&cpu->cpu_state, GL2_PT_CPU_PARKED_SLEEP, __ATOMIC_RELEASE);
	__atomic_fetch_and(&pt->armed_cpu_mask, ~(1U << cpu_id), __ATOMIC_RELEASE);

	gl2_pt_unpin_root(pt, prev_user);
	gl2_pt_unpin_s2_root_pages(pt, prev_s2, prev_s2_pages);
}

static void gl2_pt_cpu_apply_start_locked(struct gl2_pt_state *pt,
					  struct gl2_pt_cpu_state *cpu,
					  uint32_t cpu_id,
					  const struct gl2_pt_cpu_start_req *req,
					  uint64_t next_tcr_latched,
					  uint64_t next_sctlr_latched,
					  uint32_t new_state)
{
	uint32_t reset_gran = GL2_PT_GRANULE_16K;

	(void)gl2_pt_granule_from_tg0(req->tcr_el1 & GL2_TCR_TG0_MASK, &reset_gran);
	cpu->active_user_root_pa = 0ULL;
	cpu->active_user_granule = (uint8_t)reset_gran;
	cpu->pinned_user_root_granule = GL2_PT_GRANULE_16K;
	cpu->active_user_root_level = (uint8_t)pt->boot.user_root_level;
	cpu->active_user_t0sz = (uint8_t)(req->tcr_el1 & GL2_TCR_T0SZ_MASK);
	cpu->active_s2_root_pa = 0ULL;
	cpu->active_s2_root_pages = 0U;
	cpu->temp_reg_restore_mask = 0U;
	cpu->in_guest_ctx = 0U;
	cpu->host_vbar_el1 = req->vbar_el1;
	cpu->guest_vbar_active = 0U;
	cpu->sleep_disabled_dcache = 0U;
	__atomic_store_n(&cpu->start_req_valid, 0U, __ATOMIC_RELEASE);
	__atomic_store_n(&cpu->tcr_oneway_latched, next_tcr_latched, __ATOMIC_RELEASE);
	__atomic_store_n(&cpu->sctlr_oneway_latched, next_sctlr_latched, __ATOMIC_RELEASE);
	__atomic_store_n(&cpu->cpu_state, new_state, __ATOMIC_RELEASE);
	__atomic_fetch_or(&pt->armed_cpu_mask, 1U << cpu_id, __ATOMIC_RELEASE);
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_on_mutation(pt);
}

static uint64_t gl2_pt_cpu_oneway_reg(uint64_t base, uint64_t latched,
				      uint64_t set_only, uint64_t clr_only)
{
	return (base | (latched & set_only)) & ~(latched & clr_only);
}

static void gl2_pt_cpu_sleep_lower_half(struct gl2_pt_state *pt,
					struct gl2_pt_cpu_state *cpu,
					uint64_t *caller_ttbr0_slot,
					uint64_t *caller_tcr_slot)
{
	uint64_t host_t0sz = pt->host_tcr_el1 & GL2_TCR_T0SZ_MASK;
	uint64_t tcr_base = caller_tcr_slot ? *caller_tcr_slot :
		gl2_pt_cpu_oneway_reg(pt->host_tcr_el1,
				      __atomic_load_n(&cpu->tcr_oneway_latched, __ATOMIC_ACQUIRE),
				      pt->tcr_set_only_mask, pt->tcr_clr_only_mask);
	uint64_t sleep_tcr = (tcr_base & ~(GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK)) |
			     GL2_TCR_TG0_16K | host_t0sz | GL2_TCR_EPD0;

	gl2_pt_write_vttbr(pt, 0ULL);
	if (caller_tcr_slot)
		*caller_tcr_slot = sleep_tcr;
	else
		gl2_pt_write_tcr(pt, sleep_tcr);
	if (caller_ttbr0_slot)
		*caller_ttbr0_slot = 0ULL;
	else
		gl2_pt_write_ttbr0(pt, 0ULL);
}

static int gl2_pt_cpu_take_start_locked(struct gl2_pt_state *pt,
					struct gl2_pt_cpu_state *cpu,
					uint32_t cpu_id,
					uint32_t new_state,
					struct gl2_pt_cpu_start_req *req_out)
{
	struct gl2_pt_cpu_start_req req = cpu->start_req;
	uint64_t next_tcr_latched = 0ULL, next_sctlr_latched = 0ULL;
	int rc = gl2_pt_validate_start_req(pt, cpu, &req,
					   &next_tcr_latched, &next_sctlr_latched);

	if (rc != GL2_PT_OK)
		return rc;

	uint64_t prev_user = cpu->active_user_root_pa;
	uint64_t prev_s2 = cpu->active_s2_root_pa;
	uint32_t prev_s2_pages = cpu->active_s2_root_pages;

	gl2_pt_cpu_apply_start_locked(pt, cpu, cpu_id, &req,
				      next_tcr_latched, next_sctlr_latched,
				      new_state);
	gl2_pt_temp_s2_unpin(pt, cpu);
	gl2_pt_unpin_root(pt, prev_user);
	gl2_pt_unpin_s2_root_pages(pt, prev_s2, prev_s2_pages);
	if (req_out)
		*req_out = req;
	return GL2_PT_OK;
}

GL2_UNITY_LOCAL int64_t gl2_pt_prepare_sleep_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t flags, uint64_t *caller_ttbr0_slot,
				uint64_t *caller_tcr_slot,
				const void *stack_base, size_t stack_size)
{
	const uint64_t known_flags = GL2_PT_SLEEP_F_DISABLE_DCACHE | GL2_PT_SLEEP_F_ABORT;
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu || (flags & ~known_flags) != 0)
		return GL2_PT_ERR_INVAL;
	if ((flags & GL2_PT_SLEEP_F_ABORT) && (flags & GL2_PT_SLEEP_F_DISABLE_DCACHE))
		return GL2_PT_ERR_INVAL;

	gl2_pt_adopt_lock_acquire(pt, cpu_id);

	uint32_t cur_state = __atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE);

	if (flags & GL2_PT_SLEEP_F_ABORT) {
		if (cur_state != GL2_PT_CPU_PARKED_SLEEP) {
			gl2_pt_adopt_lock_release(pt);
			return GL2_PT_ERR_PERM;
		}
		if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE)) {
			gl2_pt_adopt_lock_release(pt);
			return GL2_PT_ERR_IO;
		}
		if (cpu->sleep_disabled_dcache) {
			gl2_pt_write_sctlr(pt, gl2_pt_cpu_oneway_reg(
				pt->host_sctlr_el1,
				__atomic_load_n(&cpu->sctlr_oneway_latched, __ATOMIC_ACQUIRE),
				pt->sctlr_set_only_mask, pt->sctlr_clr_only_mask));
			cpu->sleep_disabled_dcache = 0;
		}
		__atomic_store_n(&cpu->start_req_valid, 0U, __ATOMIC_RELEASE);
		gl2_pt_cpu_sleep_lower_half(pt, cpu, caller_ttbr0_slot, caller_tcr_slot);
		cpu->active_user_root_pa = 0;
		cpu->active_user_granule = GL2_PT_GRANULE_16K;
		cpu->pinned_user_root_granule = GL2_PT_GRANULE_16K;
		cpu->active_user_t0sz = (uint8_t)(pt->host_tcr_el1 & GL2_TCR_T0SZ_MASK);
		__atomic_store_n(&cpu->cpu_state, GL2_PT_CPU_REARMED, __ATOMIC_RELEASE);
		__atomic_fetch_or(&pt->armed_cpu_mask, 1U << cpu_id, __ATOMIC_RELEASE);
		if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
			gl2_pt_hib_on_mutation(pt);
		gl2_pt_clean_poc(&pt->cpus[cpu_id], sizeof(pt->cpus[cpu_id]));
		gl2_pt_clean_poc(&pt->armed_cpu_mask, sizeof(pt->armed_cpu_mask));
		gl2_pt_adopt_lock_release(pt);
		return GL2_PT_OK;
	}

	if (!gl2_pt_cpu_state_is_armed(cur_state)) {
		gl2_pt_adopt_lock_release(pt);
		return GL2_PT_ERR_PERM;
	}
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE)) {
		gl2_pt_adopt_lock_release(pt);
		return GL2_PT_ERR_IO;
	}
	if (cpu->in_guest_ctx) {
		gl2_pt_adopt_lock_release(pt);
		return GL2_PT_ERR_BUSY;
	}
	if ((__atomic_load_n(&pt->armed_cpu_mask, __ATOMIC_ACQUIRE) & ~(1U << cpu_id)) == 0U &&
	    __atomic_load_n(&pt->dma.sep_sks_inflight, __ATOMIC_ACQUIRE) != 0U) {
		gl2_pt_adopt_lock_release(pt);
		return GL2_PT_ERR_BUSY;
	}

	gl2_pt_cpu_sleep_lower_half(pt, cpu, caller_ttbr0_slot, caller_tcr_slot);
	gl2_pt_tlbi_local(pt);
	gl2_pt_cpu_park_roots_locked(pt, cpu, cpu_id,
				     (flags & GL2_PT_SLEEP_F_DISABLE_DCACHE) ? 1U : 0U);

	if (flags & GL2_PT_SLEEP_F_DISABLE_DCACHE) {
		gl2_pt_clean_inval_poc(&pt->cpus[cpu_id], sizeof(pt->cpus[cpu_id]));
		gl2_pt_clean_inval_poc(&pt->armed_cpu_mask, sizeof(pt->armed_cpu_mask));
		if (__atomic_load_n(&pt->armed_cpu_mask, __ATOMIC_RELAXED) == 0U) {
			gl2_pt_dma_prepare_sleep(pt);
			gl2_pt_clean_inval_poc(&pt->dma, sizeof(pt->dma));
			if (pt->dma.mon_mmio_l3_pa != 0ULL)
				gl2_pt_clean_inval_poc(gl2_pt_pa_to_va(pt, pt->dma.mon_mmio_l3_pa),
						       GL2_PT_PAGE_SIZE);
		}
		if (stack_base && stack_size)
			gl2_pt_clean_inval_poc(stack_base, stack_size);

		gl2_pt_write_sctlr(pt, gl2_pt_cpu_oneway_reg(
			pt->host_sctlr_el1,
			__atomic_load_n(&cpu->sctlr_oneway_latched, __ATOMIC_ACQUIRE),
			pt->sctlr_set_only_mask, pt->sctlr_clr_only_mask) & ~GL2_SCTLR_C);
	} else {
		/*
		 * Default (flags == 0): keep SCTLR_EL1.C == 1 so platforms
		 * that clean caches and enter deep WFI with D-cache enabled
		 * never expose the GL2 return epilogue to C=0 bypasses.
		 */
		gl2_pt_clean_poc(&pt->cpus[cpu_id], sizeof(pt->cpus[cpu_id]));
		gl2_pt_clean_poc(&pt->armed_cpu_mask, sizeof(pt->armed_cpu_mask));
		if (__atomic_load_n(&pt->armed_cpu_mask, __ATOMIC_RELAXED) == 0U) {
			gl2_pt_dma_prepare_sleep(pt);
			gl2_pt_clean_poc(&pt->dma, sizeof(pt->dma));
			if (pt->dma.mon_mmio_l3_pa != 0ULL)
				gl2_pt_clean_poc(gl2_pt_pa_to_va(pt, pt->dma.mon_mmio_l3_pa),
						 GL2_PT_PAGE_SIZE);
		}
	}

	gl2_pt_adopt_lock_release(pt);
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_prepare_sleep(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t flags)
{
	return gl2_pt_prepare_sleep_ex(pt, cpu_id, flags, NULL, NULL, NULL, 0);
}

GL2_UNITY_LOCAL int64_t gl2_pt_hib_park(struct gl2_pt_state *pt, uint32_t cpu_id,
					uint64_t flags, uint64_t *caller_ctx,
					uint64_t *ctx_arg_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);
	int rc;

	if (ctx_arg_out)
		*ctx_arg_out = 0ULL;
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || !pt->active || !pt->host_baseline_captured)
		return GL2_PT_ERR_IO;
	if (pt->mode != GL2_PT_MODE_FULL || !pt->hib.mon_hib_ttbr1_ready)
		return GL2_PT_ERR_OPNOTSUPP;
	if (!cpu || cpu_id == 0U || flags != 0ULL || !caller_ctx)
		return GL2_PT_ERR_INVAL;

	gl2_pt_adopt_lock_acquire(pt, cpu_id);
	rc = !gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)) ?
	     GL2_PT_ERR_PERM : (cpu->in_guest_ctx ? GL2_PT_ERR_BUSY : GL2_PT_OK);
	if (rc != GL2_PT_OK) {
		gl2_pt_adopt_lock_release(pt);
		return rc;
	}

	uint64_t mon_asid_bits = ((uint64_t)pt->boot.mon_asid & 0xFFFFULL) << 48;

	gl2_pt_write_vttbr(pt, 0ULL);
	gl2_pt_write_ttbr1(pt, mon_asid_bits | pt->boot.mon_hib_ttbr1_pa);
	gl2_pt_tlbi_local(pt);
	__atomic_store_n(&cpu->start_req_valid, 0U, __ATOMIC_RELEASE);
	gl2_pt_cpu_park_roots_locked(pt, cpu, cpu_id, 0U);
	__atomic_fetch_or(&pt->hib.parked_cpu_mask, 1U << cpu_id, __ATOMIC_RELEASE);
	gl2_pt_adopt_lock_release(pt);

#ifndef GL2_PT_HOST
	__asm__ volatile("dsb ish\n\tsev\n\t" ::: "memory");
#endif

	struct gl2_pt_cpu_start_req req;

	for (;;) {
		while (!__atomic_load_n(&cpu->start_req_valid, __ATOMIC_ACQUIRE)) {
#ifdef GL2_PT_HOST
			gl2_pt_cpu_relax();
#else
			__asm__ volatile("wfe" ::: "memory");
#endif
		}
		gl2_pt_adopt_lock_acquire(pt, cpu_id);
		rc = __atomic_load_n(&cpu->start_req_valid, __ATOMIC_ACQUIRE) ?
		     gl2_pt_cpu_take_start_locked(pt, cpu, cpu_id,
						  GL2_PT_CPU_REARMED, &req) :
		     GL2_PT_ERR_AGAIN;
		if (rc == GL2_PT_OK)
			__atomic_fetch_and(&pt->hib.parked_cpu_mask, ~(1U << cpu_id),
					   __ATOMIC_RELEASE);
		else if (rc != GL2_PT_ERR_AGAIN)
			__atomic_store_n(&cpu->start_req_valid, 0U, __ATOMIC_RELEASE);
		gl2_pt_adopt_lock_release(pt);
		if (rc == GL2_PT_OK)
			break;
	}

	uint64_t target_ttbr1_cnp = pt->kernel_root_pa | (uint64_t)pt->host_ttbr1_cnp;
	uint64_t target_ttbr1_val = (pt->host_tcr_el1 & GL2_TCR_A1) ?
				    (mon_asid_bits | target_ttbr1_cnp) :
				    target_ttbr1_cnp;

#ifdef GL2_PT_HOST
	gl2_pt_write_ttbr1(pt, target_ttbr1_val);
	gl2_pt_write_mair(pt, req.mair_el1);
	gl2_pt_write_vbar(pt, req.vbar_el1);
	gl2_pt_write_sctlr(pt, req.sctlr_el1);
	gl2_pt_tlbi_local(pt);
	caller_ctx[5] = req.entry_va;
#else
	__asm__ volatile("msr ttbr1_el1, %0\n\tmsr mair_el1, %1\n\t"
			 "msr vbar_el1, %2\n\tmsr sctlr_el1, %3\n\t"
			 "dsb nsh\n\ttlbi alle2\n\ttlbi alle1\n\tic iallu\n\tdsb nsh\n\tisb\n\t"
			 "msr s3_6_c15_c10_6, %4\n\tmsr s3_6_c15_c10_3, %5\n\t"
			 "msr s3_6_c15_c10_4, xzr\n\tisb"
			 :: "r"(target_ttbr1_val), "r"(req.mair_el1),
			    "r"(req.vbar_el1), "r"(req.sctlr_el1),
			    "r"(req.entry_va), "r"(0x3c9ULL)
			 : "memory");
#endif
	caller_ctx[0] = 0ULL;
	caller_ctx[1] = req.tcr_el1;
	caller_ctx[2] = target_ttbr1_cnp;
	if (ctx_arg_out)
		*ctx_arg_out = req.context_arg;
	return GL2_PT_OK;
}

GL2_UNITY_LOCAL int64_t gl2_pt_cpu_reset_enter(struct gl2_pt_state *pt, uint32_t cpu_id,
			       gl2_pt_arm_hw_fn arm_hw_fn, void *arm_hw_opaque,
			       struct gl2_pt_cpu_start_req *req_out)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;

	gl2_pt_adopt_lock_acquire(pt, cpu_id);

	uint32_t st = __atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE);

	/*
	 * Every reset/wake entry consumes a fresh SET_CPU_START request. If no
	 * request is registered, refuse with -EBUSY when armed or -EIO when
	 * never-started/parked. If a fresh request IS registered while the CPU
	 * is still ARMED/REARMED (for example, a hardware reset/wake arrived
	 * before PREPARE_SLEEP completed), safely unpin any leftover roots and
	 * re-arm: gl2_ftpm_reset_entry is reachable only after hardware reset
	 * clears the locked GXF state.
	 */
	if (!__atomic_load_n(&cpu->start_req_valid, __ATOMIC_ACQUIRE)) {
		gl2_pt_adopt_lock_release(pt);
		return gl2_pt_cpu_state_is_armed(st) ? GL2_PT_ERR_BUSY : GL2_PT_ERR_IO;
	}

	int rc = gl2_pt_cpu_take_start_locked(pt, cpu, cpu_id,
					      (st == GL2_PT_CPU_NEVER_STARTED) ?
					      GL2_PT_CPU_ARMED : GL2_PT_CPU_REARMED,
					      req_out);

	if (rc != GL2_PT_OK) {
		gl2_pt_adopt_lock_release(pt);
		return rc;
	}
	gl2_pt_write_vttbr(pt, 0ULL);
	if (arm_hw_fn)
		arm_hw_fn(arm_hw_opaque);
	gl2_pt_tlbi_all(pt);
	gl2_pt_clean_poc(&pt->cpus[cpu_id], sizeof(pt->cpus[cpu_id]));
	gl2_pt_clean_poc(&pt->armed_cpu_mask, sizeof(pt->armed_cpu_mask));
	gl2_pt_adopt_lock_release(pt);
	return GL2_PT_OK;
}

GL2_LEAN_LOCAL int64_t gl2_pt_set_user_perm(struct gl2_pt_state *pt, uint32_t cpu_id,
			     uint64_t sprr_perm_el0)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_cpu_state_is_armed(__atomic_load_n(&cpu->cpu_state, __ATOMIC_ACQUIRE)))
		return GL2_PT_ERR_PERM;

	/*
	 * Kernel/monitor slots 0..3, 8, 10, 11 must remain 0 (EL0:---), and
	 * slot 9 may only be 0 (---) or 9 (EL0 execute-only, when unused in EL1).
	 */
	if (!gl2_pt_sprr_el0_valid(pt, sprr_perm_el0))
		return GL2_PT_ERR_ACCES;

	gl2_pt_write_sprr_el0(pt, sprr_perm_el0);
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int64_t gl2_pt_set_panic_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t entry_va, uint64_t panic_arg)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC ||
	    !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS)
		return GL2_PT_ERR_INVAL;

	if (entry_va == 0) {
		if (panic_arg != 0)
			return GL2_PT_ERR_INVAL;
		if (__atomic_load_n(&pt->armed_cpu_mask, __ATOMIC_ACQUIRE) != 0)
			return GL2_PT_ERR_ACCES;
		__atomic_store_n(&pt->panic_entry_va, 0ULL, __ATOMIC_RELEASE);
		__atomic_store_n(&pt->panic_arg, 0ULL, __ATOMIC_RELEASE);
		gl2_pt_clean_poc(&pt->panic_entry_va,
				 sizeof(pt->panic_entry_va) + sizeof(pt->panic_arg));
		return GL2_PT_OK;
	}

	if ((entry_va & 3ULL) != 0)
		return GL2_PT_ERR_INVAL;
	/* Must be an upper-half (TTBR1) kernel virtual address */
	if ((entry_va >> 48) != 0xFFFFULL)
		return GL2_PT_ERR_INVAL;

	if (!gl2_pt_is_regs_mode(pt)) {
		int rc = gl2_pt_verify_kernel_exec_va(pt, entry_va);

		if (rc != GL2_PT_OK)
			return rc;
	}

	__atomic_store_n(&pt->panic_arg, panic_arg, __ATOMIC_RELAXED);
	__atomic_store_n(&pt->panic_entry_va, entry_va, __ATOMIC_RELEASE);
	gl2_pt_clean_poc(&pt->panic_entry_va,
			 sizeof(pt->panic_entry_va) + sizeof(pt->panic_arg));
	return GL2_PT_OK;
}

/* --- Operation 0x0151: PRE_ADOPT_WRITE (one table entry, before activation only) --- */

/*
 * The kernel makes every kernel-space mapping of its page tables read-only
 * before it asks for ADOPT, and it holds the guarded-mode enable so that it
 * cannot change its own translation registers. If ADOPT then refuses, the
 * kernel has no writable mapping left to undo that with. This call writes one
 * entry for it through the monitor's own mapping of RAM.
 *
 * It grants nothing: until activation the kernel owns its page tables and no
 * rule is enforced. It is refused once the monitor is active, while ADOPT runs
 * (same lock), and for any page the monitor owns or has already typed.
 */
GL2_UNITY_HELPER int64_t gl2_pt_pre_adopt_write(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t tbl_pa, uint64_t idx, uint64_t pte)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return GL2_PT_ERR_IO;
	if (gl2_pt_is_regs_mode(pt))
		return GL2_PT_ERR_OPNOTSUPP;
	if (!gl2_pt_boot_ready(pt))
		return GL2_PT_ERR_NOSYS;
	if (cpu_id >= GL2_PT_MAX_CPUS || (tbl_pa & GL2_PT_PAGE_MASK) != 0 ||
	    idx >= GL2_PT_ENTRIES_PER_PAGE)
		return GL2_PT_ERR_INVAL;
	if (!gl2_pt_pa_in_ram(pt, tbl_pa))
		return GL2_PT_ERR_FAULT;
	if (gl2_pt_ranges_overlap(tbl_pa, GL2_PT_PAGE_SIZE,
				  pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_pt_ranges_overlap(tbl_pa, GL2_PT_PAGE_SIZE,
				  pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_pt_ranges_overlap(tbl_pa, GL2_PT_PAGE_SIZE,
				  pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return GL2_PT_ERR_ACCES;

	gl2_pt_adopt_lock_acquire(pt, cpu_id);

	int64_t rc = GL2_PT_OK;

	if (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0) {
		rc = GL2_PT_ERR_BUSY;
	} else {
		uint64_t fr = __atomic_load_n(&gl2_pt_frames(pt)[gl2_pt_pa_to_pfn(pt, tbl_pa)],
					      __ATOMIC_ACQUIRE);

		if (gl2_fr_type(fr) != GL2_PT_FRAME_ORDINARY) {
			rc = GL2_PT_ERR_ACCES;
		} else {
			uint64_t *slot = (uint64_t *)gl2_pt_pa_to_va(pt, tbl_pa) + idx;

			__atomic_store_n(slot, pte, __ATOMIC_RELEASE);
		}
	}

	gl2_pt_adopt_lock_release(pt);
	return rc;
}

/* --- Operation 0x0150: SET_GUEST_VBAR (pre-arming guest VBAR_EL1 registration) --- */

static int gl2_pt_resolve_kernel_exec_va(const struct gl2_pt_state *pt, uint64_t va,
					 uint64_t *page_pa_out);

static int gl2_pt_pin_kernel_exec_va(struct gl2_pt_state *pt, uint64_t va)
{
	uint64_t page_pa = 0;
	int rc = gl2_pt_resolve_kernel_exec_va(pt, va, &page_pa);

	if (rc != GL2_PT_OK)
		return GL2_PT_ERR_ACCES;

	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t pfn = gl2_pt_pa_to_pfn(pt, page_pa);

	for (;;) {
		uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

		if (cur & GL2_FR_TYPE_LOCK) {
			gl2_pt_cpu_relax();
			continue;
		}
		if (gl2_fr_type(cur) != GL2_PT_FRAME_KERNEL_EXEC)
			return GL2_PT_ERR_ACCES;

		uint64_t ref = gl2_fr_ref_cnt(cur);

		if (ref == 0)
			return GL2_PT_ERR_ACCES;
		if (ref >= gl2_fr_ref_max(GL2_PT_FRAME_KERNEL_EXEC))
			return GL2_PT_ERR_OVERFLOW;

		uint64_t next = gl2_fr_with_ref_cnt(cur, ref + 1ULL);

		if (__atomic_compare_exchange_n(&frames[pfn], &cur, next,
						false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return GL2_PT_OK;
	}
}

GL2_UNITY_HELPER int64_t gl2_pt_set_guest_vbar(struct gl2_pt_state *pt, uint32_t cpu_id,
			      uint64_t vbar_va, uint64_t slot, uint64_t flags)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC ||
	    !__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;
	if (cpu_id >= GL2_PT_MAX_CPUS || slot >= GL2_PT_MAX_GUEST_VBAR_SLOTS ||
	    flags != 0 || !gl2_pt_vbar_va_well_formed(vbar_va))
		return GL2_PT_ERR_INVAL;

	gl2_pt_adopt_lock_acquire(pt, cpu_id);

	if (__atomic_load_n(&pt->armed_cpu_mask, __ATOMIC_ACQUIRE) != 0) {
		gl2_pt_adopt_lock_release(pt);
		return GL2_PT_ERR_ACCES;
	}
	if (pt->guest_vbar_el1[slot] != 0) {
		gl2_pt_adopt_lock_release(pt);
		return GL2_PT_ERR_BUSY;
	}

	if (!gl2_pt_is_regs_mode(pt)) {
		int rc = gl2_pt_pin_kernel_exec_va(pt, vbar_va);

		if (rc != GL2_PT_OK) {
			gl2_pt_adopt_lock_release(pt);
			return rc;
		}
	}

	__atomic_store_n(&pt->guest_vbar_el1[slot], vbar_va, __ATOMIC_RELEASE);
	gl2_pt_clean_poc(&pt->guest_vbar_el1[slot], sizeof(pt->guest_vbar_el1[slot]));
	gl2_pt_adopt_lock_release(pt);
	return GL2_PT_OK;
}

/* --- Operation 0x011F: PATCH_EXEC (mediated text patching in FULL mode) --- */

static int gl2_pt_resolve_kernel_exec_va(const struct gl2_pt_state *pt, uint64_t va,
					 uint64_t *page_pa_out)
{
	static const uint8_t lvl_shift[4] = { 47U, 36U, 25U, 14U };
	uint64_t tbl_pa = pt->kernel_root_pa;

	if (tbl_pa == 0 || !gl2_pt_pa_in_ram(pt, tbl_pa))
		return GL2_PT_ERR_IO;

	for (uint32_t lvl = pt->boot.kernel_root_level; lvl <= 3U; lvl++) {
		uint32_t idx = (uint32_t)((va >> lvl_shift[lvl]) &
					  (gl2_pt_max_entries(lvl) - 1U));
		const uint64_t *tbl = (const uint64_t *)gl2_pt_pa_to_va(pt, tbl_pa);
		uint64_t pte = __atomic_load_n(&tbl[idx], __ATOMIC_ACQUIRE);

		if (!(pte & GL2_PTE_VALID) || (pte & GL2_PTE_HIGH_OA_MASK))
			return GL2_PT_ERR_FAULT;

		if (lvl < 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			if (pte & GL2_PTE_TABLE_ATTR_MASK)
				return GL2_PT_ERR_FAULT;
			tbl_pa = pte & GL2_PTE_OA_MASK;
			if (!gl2_pt_pa_in_ram(pt, tbl_pa))
				return GL2_PT_ERR_FAULT;
			continue;
		}

		uint64_t target_pa;

		if (lvl == 3U && (pte & GL2_PTE_TYPE_TABLE_PAGE)) {
			target_pa = pte & GL2_PTE_OA_MASK;
		} else if (lvl == 2U && !(pte & GL2_PTE_TYPE_TABLE_PAGE) &&
			   !(pte & GL2_PTE_L2_BLOCK_LOW_OA)) {
			uint64_t block_pa = pte & GL2_PTE_L2_BLOCK_OA_MASK;

			target_pa = block_pa + ((va & GL2_PT_L2_BLOCK_MASK) & ~GL2_PT_PAGE_MASK);
		} else {
			return GL2_PT_ERR_FAULT;
		}

		if (!gl2_pt_pa_in_ram(pt, target_pa))
			return GL2_PT_ERR_FAULT;

		struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, pte);

		if (!perm.k_exec || perm.writable)
			return GL2_PT_ERR_PERM;

		*page_pa_out = target_pa;
		return GL2_PT_OK;
	}

	return GL2_PT_ERR_FAULT;
}

GL2_UNITY_LOCAL int64_t gl2_pt_patch_exec(struct gl2_pt_state *pt, uint32_t cpu_id,
			  uint64_t target_va, uint64_t insn_or_buf_pa,
			  uint64_t word_count, uint64_t flags,
			  uint64_t *fail_idx_out)
{
	if (fail_idx_out)
		*fail_idx_out = 0;
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC)
		return GL2_PT_ERR_IO;
	if (gl2_pt_is_regs_mode(pt))
		return GL2_PT_ERR_OPNOTSUPP;
	if (!__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_IO;

	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!cpu)
		return GL2_PT_ERR_INVAL;
	if (gl2_pt_cpu_is_parked_sleep(cpu))
		return GL2_PT_ERR_PERM;
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 0U)
		gl2_pt_hib_on_mutation(pt);
	if ((flags & ~GL2_PT_PATCH_FLAGS_MASK) != 0)
		return GL2_PT_ERR_INVAL;
	/* At most one mode flag may be set */
	if ((flags & (flags - 1ULL)) != 0)
		return GL2_PT_ERR_INVAL;
	if ((target_va >> 48) != 0xFFFFULL || (target_va & 3ULL) != 0 ||
	    word_count == 0 || word_count > GL2_PT_MAX_PATCH_WORDS)
		return GL2_PT_ERR_INVAL;
	if ((flags == 0ULL && (word_count != 1ULL || (insn_or_buf_pa >> 32) != 0)) ||
	    (flags == GL2_PT_PATCH_F_RANGE && (insn_or_buf_pa & 3ULL) != 0) ||
	    (flags == GL2_PT_PATCH_F_FILL && (insn_or_buf_pa >> 32) != 0) ||
	    (flags == GL2_PT_PATCH_F_LITERAL64 &&
	     ((target_va & 7ULL) != 0 || word_count != 2ULL)))
		return GL2_PT_ERR_INVAL;

	uint64_t byte_len = word_count * 4ULL;
	uint64_t page_off = target_va & GL2_PT_PAGE_MASK;

	if (page_off + byte_len > GL2_PT_PAGE_SIZE)
		return GL2_PT_ERR_INVAL;

	/* Stage into private stack buffer before scanning (eliminates TOCTOU on RANGE) */
	uint32_t words[GL2_PT_MAX_PATCH_WORDS];

	if (flags == 0ULL || flags == GL2_PT_PATCH_F_FILL) {
		uint32_t fill = (uint32_t)insn_or_buf_pa;

		for (uint64_t i = 0; i < word_count; i++)
			words[i] = fill;
	} else if (flags == GL2_PT_PATCH_F_LITERAL64) {
		words[0] = (uint32_t)(insn_or_buf_pa & 0xFFFFFFFFULL);
		words[1] = (uint32_t)(insn_or_buf_pa >> 32);
	} else { /* GL2_PT_PATCH_F_RANGE */
		if (!gl2_pt_range_in_ram(pt, insn_or_buf_pa, byte_len))
			return GL2_PT_ERR_FAULT;

		uint64_t *frames = gl2_pt_frames(pt);
		uint64_t first_pfn = gl2_pt_pa_to_pfn(pt, insn_or_buf_pa & ~GL2_PT_PAGE_MASK);
		uint64_t last_pfn = gl2_pt_pa_to_pfn(pt,
					(insn_or_buf_pa + byte_len - 1ULL) & ~GL2_PT_PAGE_MASK);

		for (uint64_t p = first_pfn; p <= last_pfn; p++) {
			if (gl2_fr_type(__atomic_load_n(&frames[p], __ATOMIC_ACQUIRE)) ==
			    GL2_PT_FRAME_MONITOR)
				return GL2_PT_ERR_PERM;
		}

		const uint32_t *src = (const uint32_t *)gl2_pt_pa_to_va(pt, insn_or_buf_pa);

#ifdef GL2_PTMON_UNITY
		memcpy(words, src, (size_t)byte_len);
#else
		for (uint64_t i = 0; i < word_count; i++)
			words[i] = __atomic_load_n(&src[i], __ATOMIC_RELAXED);
#endif
	}

	size_t fail_idx = 0;

	if (gl2_pt_insn_scan_words(words, (size_t)word_count, GL2_PT_INSN_RULE_FORBID,
				   &fail_idx, NULL)) {
		if (fail_idx_out)
			*fail_idx_out = (uint64_t)fail_idx;
		return GL2_PT_ERR_ACCES;
	}

	uint64_t target_page_pa = 0;
	int rc = gl2_pt_resolve_kernel_exec_va(pt, target_va, &target_page_pa);

	if (rc != GL2_PT_OK)
		return rc;

	uint64_t target_pfn = gl2_pt_pa_to_pfn(pt, target_page_pa);
	uint64_t cur = gl2_pt_lock_type_frame(pt, target_pfn);

	cpu->held_pfns[0] = target_pfn;
	cpu->held_lock_bits = GL2_FR_TYPE_LOCK;
	cpu->held_lock_count = 1U;

	if (gl2_fr_type(cur) != GL2_PT_FRAME_KERNEL_EXEC || gl2_fr_ref_cnt(cur) == 0) {
		gl2_pt_unlock_type_frame(pt, target_pfn);
		cpu->held_lock_count = 0;
		return GL2_PT_ERR_PERM;
	}

	uint8_t *dst_page = (uint8_t *)gl2_pt_pa_to_va(pt, target_page_pa);
	void *dst = dst_page + page_off;

	if (flags == GL2_PT_PATCH_F_LITERAL64) {
		__atomic_store_n((uint64_t *)dst, insn_or_buf_pa, __ATOMIC_RELEASE);
	} else {
		uint32_t *dst32 = (uint32_t *)dst;

		for (uint64_t i = 0; i < word_count; i++)
			__atomic_store_n(&dst32[i], words[i], __ATOMIC_RELEASE);
	}

	gl2_pt_sync_exec_pou(pt, dst, (size_t)byte_len);

	gl2_pt_unlock_type_frame(pt, target_pfn);
	cpu->held_lock_count = 0;
	return GL2_PT_OK;
}

/* --- Abort cleanup --- */

GL2_UNITY_HELPER bool gl2_pt_scan_pt_for_mmio_alias(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t pa_base, uint64_t size)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);
	uint64_t *frames = gl2_pt_frames(pt);
	uint64_t count = pt->boot.frame_count;
	bool need_lock = (__atomic_load_n(&pt->active, __ATOMIC_ACQUIRE) != 0U);
	bool found = false;

	if (!cpu)
		return true;

	for (uint64_t pfn = 0; pfn < count && !found; pfn++) {
		uint64_t peek = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
		uint32_t t = gl2_fr_type(peek);

		if (t != GL2_PT_FRAME_PT && t != GL2_PT_FRAME_S2_PT &&
		    t != GL2_PT_FRAME_USER_4K_PT && t != GL2_PT_FRAME_USER_64K_PT &&
		    t != GL2_PT_FRAME_DART_PT && t != GL2_PT_FRAME_GPU_UAT_PT)
			continue;
		if (t == GL2_PT_FRAME_USER_64K_PT && (peek & GL2_FR_64K_TAIL))
			continue;

		/* Acquire PT_LOCK while active (during single-threaded ADOPT, PT_LOCK is already held). */
		uint64_t cur = peek;

		if (need_lock) {
			for (;;) {
				cur = __atomic_load_n(&frames[pfn], __ATOMIC_RELAXED);
				if (cur & (GL2_FR_TYPE_LOCK | GL2_FR_PT_LOCK)) {
					gl2_pt_cpu_relax();
					continue;
				}
				t = gl2_fr_type(cur);
				if (t != GL2_PT_FRAME_PT && t != GL2_PT_FRAME_S2_PT &&
				    t != GL2_PT_FRAME_USER_4K_PT && t != GL2_PT_FRAME_USER_64K_PT &&
				    t != GL2_PT_FRAME_DART_PT && t != GL2_PT_FRAME_GPU_UAT_PT)
					break;
				if (__atomic_compare_exchange_n(&frames[pfn], &cur,
								cur | GL2_FR_PT_LOCK,
								false, __ATOMIC_ACQUIRE,
								__ATOMIC_RELAXED))
					break;
			}
		}
		if (t != GL2_PT_FRAME_PT && t != GL2_PT_FRAME_S2_PT &&
		    t != GL2_PT_FRAME_USER_4K_PT && t != GL2_PT_FRAME_USER_64K_PT &&
		    t != GL2_PT_FRAME_DART_PT && t != GL2_PT_FRAME_GPU_UAT_PT)
			continue;

		if (need_lock) {
			cpu->held_pfns[0] = pfn;
			cpu->held_lock_bits = GL2_FR_PT_LOCK;
			cpu->held_lock_count = 1U;
		}

		uint64_t tbl_pa = pt->boot.ram_base + (pfn << GL2_PT_PAGE_SHIFT);
		const uint64_t *tbl = (const uint64_t *)gl2_pt_pa_to_va(pt, tbl_pa);
		uint32_t lvl = gl2_fr_level(cur);

		if (t == GL2_PT_FRAME_PT || (t == GL2_PT_FRAME_USER_64K_PT && !(cur & GL2_FR_64K_TAIL))) {
			if (lvl == 2U || lvl == 3U) {
				uint32_t nent = (t == GL2_PT_FRAME_USER_64K_PT) ?
						GL2_PT_64K_ENTRIES : GL2_PT_ENTRIES_PER_PAGE;

				for (uint32_t i = 0; i < nent; i++) {
					uint64_t pte = __atomic_load_n(&tbl[i], __ATOMIC_RELAXED);
					uint64_t lpa, lsz, nf;

					if (!(pte & GL2_PTE_VALID))
						continue;
					if (lvl == 2U && (pte & GL2_PTE_TYPE_TABLE_PAGE))
						continue;
					if (gl2_pt_decode_leaf_geom(t, lvl, pte, &lpa, &lsz, &nf) != GL2_PT_OK)
						continue;
					struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, pte);

					if (perm.writable && gl2_pt_ranges_overlap(lpa, lsz, pa_base, size)) {
						found = true;
						break;
					}
				}
			}
		} else if (t == GL2_PT_FRAME_USER_4K_PT) {
			for (uint32_t sub = 0; sub < 4U && !found; sub++) {
				if (!gl2_fr_4k_sub_is_typed(cur, sub))
					continue;
				uint32_t slvl = gl2_fr_4k_sub_level(cur, sub);

				if (slvl != 2U && slvl != 3U)
					continue;
				const uint64_t *stbl = tbl + (sub * GL2_PT_4K_ENTRIES);

				for (uint32_t i = 0; i < GL2_PT_4K_ENTRIES; i++) {
					uint64_t pte = __atomic_load_n(&stbl[i], __ATOMIC_RELAXED);
					uint64_t lpa, lsz, nf;

					if (!(pte & GL2_PTE_VALID))
						continue;
					if (slvl == 2U && (pte & GL2_PTE_TYPE_TABLE_PAGE))
						continue;
					if (gl2_pt_decode_leaf_geom(t, slvl, pte, &lpa, &lsz, &nf) != GL2_PT_OK)
						continue;
					struct gl2_pt_leaf_perm perm = gl2_pt_decode_leaf_perm(pt, pte);

					if (perm.writable && gl2_pt_ranges_overlap(lpa, lsz, pa_base, size)) {
						found = true;
						break;
					}
				}
			}
		} else if (t == GL2_PT_FRAME_S2_PT) {
			if (lvl == 2U || lvl == 3U) {
				for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
					uint64_t pte = __atomic_load_n(&tbl[i], __ATOMIC_RELAXED);
					uint64_t lpa, lsz;

					if (!(pte & GL2_PTE_VALID))
						continue;
					if (lvl == 2U) {
						if (pte & GL2_PTE_TYPE_TABLE_PAGE)
							continue;
						lpa = pte & GL2_PTE_L2_BLOCK_OA_MASK;
						lsz = GL2_PT_L2_BLOCK_SIZE;
					} else {
						if (!(pte & GL2_PTE_TYPE_TABLE_PAGE))
							continue;
						lpa = pte & GL2_PTE_OA_MASK;
						lsz = GL2_PT_PAGE_SIZE;
					}
					if (gl2_pt_ranges_overlap(lpa, lsz, pa_base, size)) {
						found = true;
						break;
					}
				}
			}
		} else if (t == GL2_PT_FRAME_DART_PT && lvl == 3U) {
			bool is_dart2 = gl2_fr_is_dart2(cur);
			const uint64_t lsz = GL2_PT_PAGE_SIZE;

			for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
				uint64_t pte = __atomic_load_n(&tbl[i], __ATOMIC_RELAXED);
				uint64_t lpa;

				if (!(pte & 1ULL))
					continue;
				lpa = is_dart2 ? ((pte & 0x0000003FFFFFFC00ULL) << 4) :
						 (pte & 0x0000000FFFFFC000ULL);
				if (gl2_pt_ranges_overlap(lpa, lsz, pa_base, size)) {
					found = true;
					break;
				}
			}
		} else if (t == GL2_PT_FRAME_GPU_UAT_PT && lvl == 0U) {
			uint64_t oas_mask = pt->dma.uat.oas_mask ?
					    pt->dma.uat.oas_mask : ((1ULL << 42) - 1ULL);

			for (uint32_t i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
				uint64_t pte = __atomic_load_n(&tbl[i], __ATOMIC_RELAXED);

				if ((pte & 3ULL) != 3ULL)
					continue;
				uint64_t lpa = pte & oas_mask & ~GL2_PT_PAGE_MASK;

				if (gl2_pt_ranges_overlap(lpa, GL2_PT_PAGE_SIZE, pa_base, size)) {
					found = true;
					break;
				}
			}
		}

		if (need_lock) {
			__atomic_fetch_and(&frames[pfn], ~GL2_FR_PT_LOCK, __ATOMIC_RELEASE);
			cpu->held_lock_count = 0U;
		}
	}
	return found;
}

GL2_UNITY_HELPER void gl2_pt_abort_cleanup(struct gl2_pt_state *pt, uint32_t cpu_id)
{
	struct gl2_pt_cpu_state *cpu = gl2_pt_cpu(pt, cpu_id);

	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || !cpu)
		return;

	__atomic_fetch_and(&pt->parked_cpu_mask, ~(1U << cpu_id), __ATOMIC_RELEASE);
	__atomic_fetch_and(&pt->hib.parked_cpu_mask, ~(1U << cpu_id), __ATOMIC_RELEASE);

	/*
	 * Restore any registers temporarily swapped inside AT_EXEC or
	 * STAGE2_TLBI first (regardless of in_guest_ctx) so a secondary fault
	 * during frame-table or DMA cleanup cannot leak them. Restore VTCR_EL2
	 * before VTTBR_EL2 with a single ISB so guest VM=1 never runs with a
	 * mismatched VTCR/VTTBR pair, then unpin any temporary Stage-2 root.
	 */
	uint32_t rmask = __atomic_load_n(&cpu->temp_reg_restore_mask, __ATOMIC_RELAXED);

	if (rmask != 0U) {
		__atomic_signal_fence(__ATOMIC_ACQUIRE);
		if (rmask & GL2_PT_RESTORE_PAN) {
			gl2_pt_write_pan(pt, __atomic_load_n(&cpu->saved_pan, __ATOMIC_RELAXED));
			gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_PAN);
		}
		if (rmask & GL2_PT_RESTORE_HCR) {
			gl2_pt_write_hcr(pt, __atomic_load_n(&cpu->saved_hcr, __ATOMIC_RELAXED));
			gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_HCR);
		}
		if (rmask & GL2_PT_RESTORE_VTCR) {
			gl2_pt_write_vtcr(pt, __atomic_load_n(&cpu->saved_vtcr, __ATOMIC_RELAXED));
			gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_VTCR);
		}
		if (rmask & GL2_PT_RESTORE_VTTBR) {
			gl2_pt_write_vttbr_nosync(pt, __atomic_load_n(&cpu->saved_vttbr, __ATOMIC_RELAXED));
			gl2_pt_temp_reg_clear(cpu, GL2_PT_RESTORE_VTTBR);
		}
#ifndef GL2_PT_HOST
		/* Synchronize HCR_EL2/VTCR_EL2/VTTBR_EL2 restores before unpinning or GEXIT */
		__asm__ volatile("isb" ::: "memory");
#endif
	}

	gl2_pt_temp_s2_unpin(pt, cpu);

	if (pt->frame_table_va != 0) {
		/* Roll back an in-progress ADOPT completely (Pass 2 leaves + Pass 1 tables) */
		if (__atomic_exchange_n(&cpu->adopt_in_progress, 0U, __ATOMIC_ACQ_REL) != 0)
			gl2_pt_adopt_abort_rollback(pt, cpu, cpu->adopt_root_pa,
						    cpu->adopt_root_level, true);

		uint64_t *frames = gl2_pt_frames(pt);

		if (cpu->held_lock_count > 0 && cpu->held_lock_count <= GL2_PT_MAX_BATCH) {
			uint64_t mask = ~((uint64_t)cpu->held_lock_bits);

			for (uint32_t i = 0; i < cpu->held_lock_count; i++) {
				int32_t vd = (int32_t)cpu->held_valid_deltas[i];

				cpu->held_valid_deltas[i] = 0;
				if (cpu->held_pfns[i] < pt->boot.frame_count) {
					if (cpu->held_lock_bits == GL2_FR_PT_LOCK && vd != 0)
						gl2_pt_unlock_pt_frame_with_valid(
							pt, cpu->held_pfns[i],
							cpu->held_pfns[i], vd);
					else
						__atomic_fetch_and(&frames[cpu->held_pfns[i]], mask,
								   __ATOMIC_RELEASE);
				}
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
	gl2_pt_dma_abort_cleanup(pt, cpu_id);

	/* Never allow a fault inside STAGE2_TLBI or AT_EXEC to leak TGE=0 or guest VBAR */
	if (__atomic_load_n(&pt->host_baseline_captured, __ATOMIC_ACQUIRE) &&
	    !cpu->in_guest_ctx) {
		gl2_pt_write_hcr(pt, pt->host_hcr_el2);
		if (cpu->guest_vbar_active && cpu->host_vbar_el1 != 0) {
			gl2_pt_write_vbar(pt, cpu->host_vbar_el1);
			cpu->guest_vbar_active = 0;
		}
	}
}

#endif /* !GL2_PT_LOADER */
