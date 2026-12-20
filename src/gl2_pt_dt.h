/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PT_DT_H__
#define __GL2_PT_DT_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct gl2_pt_pa_range;
struct gl2_pt_state;
struct gl2_usb_pd;

/*
 * Maximum consecutive SErrors taken at the same return address (ELR) while a
 * guarded DMA/PMGR probe is active before exc_serr() sets SPSR.A on return and
 * latches exc_guard_serr_latched so a level-held SError cannot live-lock the
 * loader. A different ELR resets the consecutive count so separate one-shot
 * SErrors keep counting as ordinary probe faults.
 */
#define GL2_PT_PROBE_SERR_LIMIT 2U

/* Architectural ISR_EL1.A bit: SError interrupt pending. */
#define GL2_PT_ISR_EL1_A (1ULL << 8)

/* Architectural DAIF.A bit (same bit position): SError mask. */
#define GL2_PT_DAIF_A (1ULL << 8)

/*
 * Record one SError taken at @elr under a guarded probe. Returns true (and
 * sets *@latched = true) once consecutive same-ELR SErrors reach @limit (when
 * @limit > 0), signaling exc_serr() to mask SError (SPSR.A) on return.
 */
static inline bool gl2_pt_guard_serr_record(volatile uint32_t *count,
					    volatile uint64_t *last_elr,
					    uint32_t limit, uint64_t elr,
					    volatile bool *latched)
{
	uint32_t c = (*count > 0U && *last_elr == elr) ? (*count + 1U) : 1U;

	*last_elr = elr;
	*count = c;
	if (limit > 0U && c >= limit) {
		if (latched)
			*latched = true;
		return true;
	}
	return false;
}

enum gl2_pt_serr_action {
	GL2_PT_SERR_NONE = 0,       /* No SError latch; ordinary init failure */
	GL2_PT_SERR_FALLBACK_FTPM,  /* Latched, ISR_EL1.A clear -> fTPM-only + dma-serror */
	GL2_PT_SERR_REBOOT_TRIAL,   /* Latched, ISR_EL1.A set, trial boot -> reboot */
	GL2_PT_SERR_STOP_PROXY,     /* Latched, ISR_EL1.A set, plain boot -> proxy fallback */
};

static inline enum gl2_pt_serr_action
gl2_pt_serr_decide(bool latched, uint64_t isr_el1, bool is_trial)
{
	if (!latched)
		return GL2_PT_SERR_NONE;
	if ((isr_el1 & GL2_PT_ISR_EL1_A) == 0ULL)
		return GL2_PT_SERR_FALLBACK_FTPM;
	return is_trial ? GL2_PT_SERR_REBOOT_TRIAL : GL2_PT_SERR_STOP_PROXY;
}

/*
 * Return true when the loader should clear DAIF.A after handling a probe
 * SError latch: only on the fallback path (where ISR_EL1.A was read clear)
 * and only when SError was unmasked before the probe guard was armed.
 */
static inline bool gl2_pt_serr_should_unmask(enum gl2_pt_serr_action act,
					     bool saved_daif_a)
{
	return act == GL2_PT_SERR_FALLBACK_FTPM && !saved_daif_a;
}

#define GL2_PT_MAX_MONITOR_NOMAP 64U

enum gl2_pt_dart_probe_result {
	GL2_DART_PROBE_MEDIATED = 0,          /* Clean at install; keep mediated */
	GL2_DART_PROBE_MEDIATED_QUIESCED,     /* Unlocked; stale state quiesced; keep mediated */
	GL2_DART_PROBE_UNMEDIATED_LOCKED,     /* Hardware-locked by firmware */
	GL2_DART_PROBE_UNMEDIATED_LIVE,       /* Live stream inherited by active consumer */
	GL2_DART_PROBE_UNMEDIATED_POWER_FAIL, /* Power domain missing, protected, or failed on */
	GL2_DART_PROBE_UNMEDIATED_FAULT,      /* Guarded MMIO fault or stuck quiesce */
	GL2_DART_PROBE_DEFER_USB,             /* Live USB stream; decided at ADOPT */
	GL2_DART_PROBE_DEFER_USB_IDLE,        /* Probed unlocked, pending handoff */
	GL2_DART_PROBE_DEFER_USB_GATED,       /* No DART access until ACTIVE */
};

typedef enum gl2_pt_dart_probe_result (*gl2_pt_dart_probe_fn)(
	const void *fdt, int node, uint64_t pa, uint64_t size,
	uint32_t dart_flags, bool may_inherit_live, void *opaque);

/*
 * Add one DART or SART MMIO window to the boot-time monitor inventory prior to
 * ADOPT and sealing. Returns 0 on success (including exact duplicate), or -1
 * on invalid geometry, conflicting overlap, sealed inventory, or overflow.
 */
int gl2_pt_dma_inventory_add(struct gl2_pt_state *pt, uint64_t pa_base,
			     uint64_t size, uint16_t kind, uint16_t flags,
			     bool unmediated);

/*
 * Record the expected 16 KiB-aligned NVMe controller status register page
 * paired with a mediated NVMMU register page prior to ADOPT and sealing.
 */
/*
 * Seal one CPU reset-vector register: its page becomes a read-only inventory
 * range and ADOPT refuses unless (register & mask) == value.
 */
int gl2_pt_dma_reset_vector_add(struct gl2_pt_state *pt, uint64_t reg_pa,
				uint64_t mask, uint64_t value);
int gl2_pt_dma_nvmmu_status_add(struct gl2_pt_state *pt, uint64_t nvmmu_pa,
				uint64_t status_pa);
int gl2_pt_dma_nvmmu_set_coherent(struct gl2_pt_state *pt, uint64_t nvmmu_pa);

/*
 * Record one bootloader-reserved GPU UAT address range (TTBAT, FW_ROOT, or
 * RES_TABLE), optional secondary L1 root page index, hardware OAS width, or
 * allowed GPU MMIO address range prior to ADOPT and sealing.
 */
int gl2_pt_dma_uat_inventory_add_ex(struct gl2_pt_state *pt, uint64_t pa_base,
				    uint64_t size, uint8_t role, uint8_t sec_root);
int gl2_pt_dma_uat_inventory_add(struct gl2_pt_state *pt, uint64_t pa_base,
				 uint64_t size, uint8_t role);
int gl2_pt_dma_uat_set_oas(struct gl2_pt_state *pt, uint8_t oas_bits);
int gl2_pt_dma_uat_mmio_add(struct gl2_pt_state *pt, uint64_t pa_base,
			    uint64_t size);
int gl2_pt_dma_uat_fw_mem_add(struct gl2_pt_state *pt, uint64_t pa_base,
			      uint64_t size);

/*
 * Add one 16 KiB-aligned non-RAM MMIO window to the sealed DART leaf allowlist
 * prior to ADOPT. Overlapping/adjacent ranges are merged. Returns 0 on success
 * (or when @pa_base+@size overlaps RAM, which is governed by ordinary-RAM
 * refcounts), or -1 on invalid geometry, sensitive overlap, sealed inventory,
 * or overflow.
 */
int gl2_pt_dma_leaf_mmio_add(struct gl2_pt_state *pt, uint64_t pa_base,
			     uint64_t size);

/*
 * Inspect a PMGR power-domain FDT node and its power-domains ancestor chain
 * (depth <= 16) for apple,firmware-owned, apple,consumer-switched, or
 * apple,inherited-on. Returns true if the node or any ancestor is
 * firmware-owned or consumer-switched (or if the ancestor chain is malformed/
 * exceeds depth). Sets *@inherited_out to true if any node in the chain carries
 * apple,inherited-on.
 */
bool gl2_dt_pmgr_domain_is_protected(const void *fdt, int ps_node,
				     bool *inherited_out);

/* For a USB DART behind a firmware-owned fabric, return the full set of
 * PMGR status words to check without changing power, or zero if ineligible.
 * @regs and optional @names hold GL2_PT_PROBE_MAX_PDS entries. @policy
 * distinguishes fixed dependencies from driver-owned switchable domains.
 */
uint32_t gl2_dt_usb_fabric_psregs(const void *fdt, int node,
				  uint64_t *regs, const char **names, struct gl2_usb_pd *policy);

/*
 * Return true if @ps_node is compatible with either apple,t8103-pmgr-pwrstate
 * or apple,pmgr-pwrstate (matching Linux's apple-pmgr-pwrstate driver).
 */
bool gl2_dt_is_pmgr_pwrstate(const void *fdt, int ps_node);

/*
 * Resolve the physical address of a PMGR power-state register from a
 * PMGR power-state FDT node @ps_node by verifying its parent is compatible
 * with apple,t8103-pmgr or apple,pmgr, translating the parent node's reg[0]
 * through ancestor ranges, and adding @ps_node's reg[0] offset.
 * Returns true on success with *@ps_pa_out set, or false if malformed,
 * untranslatable, unaligned, or out of parent PMGR bounds.
 */
bool gl2_dt_read_pmgr_psreg(const void *fdt, int ps_node, uint64_t *ps_pa_out);

/*
 * Walk the handoff FDT @fdt and record reg[0] of every DART and SART node in
 * @pt->dma.mmio[], marking exempt classes (Gen3/unsupported, display/DCP/SEP,
 * firmware-locked, bypass/retained/managed, live RTKit/MTP, unreadable,
 * undersized/unaligned) as unmediated, then seal the inventory. Fails closed
 * (-1) if any node overflows GL2_PT_MAX_DMA_MMIO or conflicts with another
 * window.
 */
int gl2_pt_dma_inventory_from_fdt(struct gl2_pt_state *pt, const void *fdt,
				  gl2_pt_dart_probe_fn probe_fn,
				  void *opaque, size_t *total_out,
				  size_t *unmediated_out);

/*
 * Transactionally publish the GL2 page-table monitor device-tree nodes and
 * CPU/S2R handoff properties into @fdt.
 *
 * All FDT mutations are staged into a separate, non-overlapping @scratch buffer (at least
 * @fdt_bufsize bytes) and packed before copying back into @fdt. On any failure
 * (invalid FDT, missing /reserved-memory or aura-gl2-ftpm node, missing CPU
 * reg property, zero enabled CPUs, out of FDT buffer space, or pack failure),
 * @fdt, @dt_mpidrs_out, and @n_dt_cpus_out remain completely unchanged so the
 * fallback boot preserves every secondary CPU's cpu-release-addr/enable-method
 * and /chosen/aurora,s2r-mailbox.
 *
 * Returns 0 on success, -1 on failure.
 */
/*
 * Mark [@pa, @pa + @size) rounded outward to GL2_PT_PAGE_SIZE (and clamped to
 * [@pt->boot.ram_base, @pt->boot.ram_base + @pt->boot.ram_size)) as
 * monitor-owned in @pt's frame table, and insert the same clamped,
 * page-aligned address range into @ranges (kept sorted, with overlapping and
 * adjacent entries merged). Callers must pass the recorded list to
 * gl2_pt_publish_dt_tx_ex() so monitor frame typing and no-map
 * /reserved-memory publication cannot drift apart.
 *
 * Returns 0 on success (including an empty range or one entirely outside RAM),
 * or -1 on invalid arguments, address overflow, list overflow, or frame-table
 * marking failure.
 */
int gl2_pt_mark_and_record_monitor(struct gl2_pt_state *pt,
				   struct gl2_pt_pa_range *ranges,
				   size_t *count, size_t cap,
				   uint64_t pa, uint64_t size);

/*
 * Like gl2_pt_publish_dt_tx(), and in GL2_PT_MODE_FULL additionally publishes
 * a no-map /reserved-memory/aurora-gl2-ptmon-mon@<start> node for every
 * uncovered page-aligned sub-range of @mon_ranges[0..@mon_range_cnt-1].
 * Existing enabled no-map /reserved-memory nodes are subtracted so no
 * duplicate or overlapping node is emitted; overlapping an existing enabled
 * non-no-map node or a page-unaligned boundary inside a monitor address range
 * fails closed without modifying @fdt. Ignored in GL2_PT_MODE_REGS.
 */
int gl2_pt_publish_dt_tx_ex(void *fdt, void *scratch, int fdt_bufsize,
			    uint64_t mon_pa, uint64_t aux_pa, uint64_t aux_size,
			    uint32_t mode,
			    const struct gl2_pt_pa_range *mon_ranges,
			    size_t mon_range_cnt, uint64_t *dt_mpidrs_out,
			    size_t max_cpus, size_t *n_dt_cpus_out);

int gl2_pt_publish_dt_tx(void *fdt, void *scratch, int fdt_bufsize,
			 uint64_t mon_pa, uint64_t aux_pa, uint64_t aux_size,
			 uint32_t mode, uint64_t *dt_mpidrs_out,
			 size_t max_cpus, size_t *n_dt_cpus_out);

#endif /* __GL2_PT_DT_H__ */
