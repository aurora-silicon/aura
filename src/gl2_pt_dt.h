/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PT_DT_H__
#define __GL2_PT_DT_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct gl2_pt_state;

typedef bool (*gl2_pt_dart_locked_fn)(const void *fdt, int node, uint64_t pa,
				      uint64_t size, uint32_t dart_flags,
				      void *opaque);

/*
 * Add one DART or SART MMIO window to the boot-time monitor inventory prior to
 * ADOPT and sealing. Returns 0 on success (including exact duplicate), or -1
 * on invalid geometry, conflicting overlap, sealed inventory, or overflow.
 */
int gl2_pt_dma_inventory_add(struct gl2_pt_state *pt, uint64_t pa_base,
			     uint64_t size, uint16_t kind, uint16_t flags,
			     bool unmediated);

/*
 * Walk the handoff FDT @fdt and record every DART and SART register window in
 * @pt->dma.mmio[], marking exempt classes (Gen3/unsupported, display/DCP,
 * firmware-locked, bypass/retained/managed, live RTKit, undersized) as
 * unmediated, then seal the inventory. Fails closed (-1) if any node overflows
 * GL2_PT_MAX_DMA_MMIO or conflicts with another window.
 */
int gl2_pt_dma_inventory_from_fdt(struct gl2_pt_state *pt, const void *fdt,
				  gl2_pt_dart_locked_fn is_locked_fn,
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
