/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PT_DT_H__
#define __GL2_PT_DT_H__

#include <stddef.h>
#include <stdint.h>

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
