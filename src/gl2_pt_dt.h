/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PT_DT_H__
#define __GL2_PT_DT_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct gl2_pt_state;

enum gl2_pt_dart_probe_result {
	GL2_DART_PROBE_MEDIATED = 0,          /* Clean at install; keep mediated */
	GL2_DART_PROBE_MEDIATED_QUIESCED,     /* Unlocked; stale state quiesced; keep mediated */
	GL2_DART_PROBE_UNMEDIATED_LOCKED,     /* Hardware-locked by firmware */
	GL2_DART_PROBE_UNMEDIATED_LIVE,       /* Live stream inherited by active consumer */
	GL2_DART_PROBE_UNMEDIATED_POWER_FAIL, /* Power domain missing, protected, or failed on */
	GL2_DART_PROBE_UNMEDIATED_FAULT,      /* Guarded MMIO fault or stuck quiesce */
	GL2_DART_PROBE_DEFER_USB,             /* Live USB stream; decided at ADOPT */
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
int gl2_pt_publish_dt_tx(void *fdt, void *scratch, int fdt_bufsize,
			 uint64_t mon_pa, uint64_t aux_pa, uint64_t aux_size,
			 uint32_t mode, uint64_t *dt_mpidrs_out,
			 size_t max_cpus, size_t *n_dt_cpus_out);

#endif /* __GL2_PT_DT_H__ */
