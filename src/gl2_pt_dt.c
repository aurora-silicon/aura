/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Transactional device-tree publisher for the GL2 page-table monitor.
 *
 * Stages every FDT change (/reserved-memory aux region, /firmware/gl2-ptmon,
 * /cpus/cpu@* enable-method + cpu-release-addr removal, and /chosen S2R
 * handoff) in a caller-provided shadow FDT buffer and copies back into the
 * live handoff FDT only after fdt_pack() succeeds.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gl2_ftpm_abi.h"
#include "gl2_pt_core.h"
#include "gl2_ptmon_abi.h"
#include "gl2_pt_dt.h"
#include "libfdt/libfdt.h"

#ifdef GL2_PT_HOST
#include <stdio.h>
#else
#include "utils.h"
#endif

static bool gl2_dt_read_u64_prop(const void *fdt, int node, const char *prop,
				 uint64_t *out)
{
	int len = 0;
	const void *val = fdt_getprop(fdt, node, prop, &len);

	if (!val)
		return false;
	if (len == 8) {
		fdt64_t v;

		memcpy(&v, val, 8);
		*out = fdt64_to_cpu(v);
		return true;
	}
	if (len == 4) {
		fdt32_t v;

		memcpy(&v, val, 4);
		*out = fdt32_to_cpu(v);
		return true;
	}
	return false;
}

static int gl2_pt_pa_range_insert(struct gl2_pt_pa_range *ranges, size_t *count,
				  size_t cap, uint64_t start, uint64_t end)
{
	if (!ranges || !count || start >= end)
		return -1;

	size_t n = *count;
	size_t pos = 0;

	while (pos < n && ranges[pos].end < start)
		pos++;

	size_t merge = 0;

	while (pos + merge < n && ranges[pos + merge].start <= end) {
		if (ranges[pos + merge].start < start)
			start = ranges[pos + merge].start;
		if (ranges[pos + merge].end > end)
			end = ranges[pos + merge].end;
		merge++;
	}

	if (merge == 0) {
		if (n >= cap)
			return -1;
		memmove(&ranges[pos + 1], &ranges[pos],
			(n - pos) * sizeof(ranges[0]));
		ranges[pos].start = start;
		ranges[pos].end = end;
		*count = n + 1;
	} else {
		ranges[pos].start = start;
		ranges[pos].end = end;
		if (merge > 1) {
			memmove(&ranges[pos + 1], &ranges[pos + merge],
				(n - pos - merge) * sizeof(ranges[0]));
		}
		*count = n - (merge - 1);
	}
	return 0;
}

int gl2_pt_mark_and_record_monitor(struct gl2_pt_state *pt,
				   struct gl2_pt_pa_range *ranges,
				   size_t *count, size_t cap,
				   uint64_t pa, uint64_t size)
{
	if (!pt || !ranges || !count || pt->magic != GL2_PT_STATE_MAGIC)
		return -1;
	if (size == 0ULL)
		return 0;
	if (pa > UINT64_MAX - size)
		return -1;

	uint64_t raw_end = pa + size;

	if (raw_end > UINT64_MAX - GL2_PT_PAGE_MASK)
		return -1;

	uint64_t start = pa & ~GL2_PT_PAGE_MASK;
	uint64_t end = (raw_end + GL2_PT_PAGE_MASK) & ~GL2_PT_PAGE_MASK;
	uint64_t ram_lo = pt->boot.ram_base;

	if (ram_lo > UINT64_MAX - pt->boot.ram_size)
		return -1;

	uint64_t ram_hi = ram_lo + pt->boot.ram_size;

	if (start < ram_lo)
		start = ram_lo;
	if (end > ram_hi)
		end = ram_hi;
	if (end <= start)
		return 0;

	if (gl2_pt_pa_range_insert(ranges, count, cap, start, end) != 0)
		return -1;
	if (gl2_pt_mark_monitor_range(pt, start, end - start) != GL2_PT_OK)
		return -1;
	return 0;
}

static int gl2_pt_publish_dt_nomap(void *scratch, int resv,
				   const struct gl2_pt_pa_range *mon_ranges,
				   size_t mon_range_cnt)
{
	struct gl2_pt_pa_range pending[GL2_PT_MAX_MONITOR_NOMAP * 2U];
	const size_t pending_cap = sizeof(pending) / sizeof(pending[0]);
	size_t pending_cnt = 0;

	for (size_t i = 0; i < mon_range_cnt; i++) {
		uint64_t s = mon_ranges[i].start;
		uint64_t e = mon_ranges[i].end;

		if (s >= e || (s & GL2_PT_PAGE_MASK) != 0ULL ||
		    (e & GL2_PT_PAGE_MASK) != 0ULL)
			return -1;
		if (gl2_pt_pa_range_insert(pending, &pending_cnt, pending_cap,
					   s, e) != 0)
			return -1;
	}

	int rlen = 0;

	if (fdt_address_cells(scratch, resv) != 2 ||
	    fdt_size_cells(scratch, resv) != 2 ||
	    !fdt_getprop(scratch, resv, "ranges", &rlen) || rlen != 0)
		return -1;

	int sub;

	fdt_for_each_subnode(sub, scratch, resv) {
		const char *status = fdt_getprop(scratch, sub, "status", NULL);

		if (status && strcmp(status, "okay") != 0 && strcmp(status, "ok") != 0)
			continue;

		int reg_len = 0;
		const void *reg = fdt_getprop(scratch, sub, "reg", &reg_len);

		if (!reg) {
			if (reg_len == -FDT_ERR_NOTFOUND)
				continue;
			return -1;
		}
		if (reg_len < 16)
			return -1;

		fdt64_t raw[2];

		memcpy(raw, reg, sizeof(raw));
		uint64_t e_start = fdt64_to_cpu(raw[0]);
		uint64_t e_sz = fdt64_to_cpu(raw[1]);

		if (e_sz == 0ULL)
			continue;
		if (e_start > UINT64_MAX - e_sz)
			return -1;

		uint64_t e_end = e_start + e_sz;
		bool has_nomap = fdt_getprop(scratch, sub, "no-map", NULL) != NULL;
		size_t k = 0;

		while (k < pending_cnt) {
			uint64_t ps = pending[k].start;
			uint64_t pe = pending[k].end;

			if (e_end <= ps || e_start >= pe) {
				k++;
				continue;
			}
			if (!has_nomap)
				return -1;
			if ((e_start > ps && (e_start & GL2_PT_PAGE_MASK) != 0ULL) ||
			    (e_end < pe && (e_end & GL2_PT_PAGE_MASK) != 0ULL))
				return -1;

			if (e_start <= ps && e_end >= pe) {
				memmove(&pending[k], &pending[k + 1],
					(pending_cnt - k - 1) * sizeof(pending[0]));
				pending_cnt--;
			} else if (e_start <= ps) {
				pending[k].start = e_end;
				k++;
			} else if (e_end >= pe) {
				pending[k].end = e_start;
				k++;
			} else {
				if (pending_cnt >= pending_cap)
					return -1;
				memmove(&pending[k + 2], &pending[k + 1],
					(pending_cnt - k - 1) * sizeof(pending[0]));
				pending[k].end = e_start;
				pending[k + 1].start = e_end;
				pending[k + 1].end = pe;
				pending_cnt++;
				k += 2;
			}
		}
	}
	if (sub != -FDT_ERR_NOTFOUND)
		return -1;

	for (size_t k = 0; k < pending_cnt; k++) {
		char name[64];

		resv = fdt_path_offset(scratch, "/reserved-memory");
		if (resv < 0)
			return -1;
		snprintf(name, sizeof(name), "aurora-gl2-ptmon-mon@%lx",
			 (unsigned long)pending[k].start);
		if (fdt_subnode_offset(scratch, resv, name) >= 0)
			return -1;

		int node = fdt_add_subnode(scratch, resv, name);

		if (node < 0)
			return -1;

		fdt64_t reg[2] = {
			cpu_to_fdt64(pending[k].start),
			cpu_to_fdt64(pending[k].end - pending[k].start),
		};

		if (fdt_setprop(scratch, node, "reg", reg, sizeof(reg)) ||
		    fdt_setprop_empty(scratch, node, "no-map"))
			return -1;
	}
	return 0;
}

int gl2_pt_publish_dt_tx_ex(void *fdt, void *scratch, int fdt_bufsize,
			    uint64_t mon_pa, uint64_t aux_pa, uint64_t aux_size,
			    uint32_t mode,
			    const struct gl2_pt_pa_range *mon_ranges,
			    size_t mon_range_cnt, uint64_t *dt_mpidrs_out,
			    size_t max_cpus, size_t *n_dt_cpus_out)
{
	if (!fdt || !scratch || fdt == scratch || fdt_bufsize <= 0 ||
	    !dt_mpidrs_out || !n_dt_cpus_out || max_cpus == 0 ||
	    (mon_range_cnt > 0 && !mon_ranges) ||
	    (mode != GL2_PT_MODE_REGS && mode != GL2_PT_MODE_FULL))
		return -1;
	if (fdt_check_header(fdt) != 0)
		return -1;

	uint32_t orig_total = fdt_totalsize(fdt);

	if (orig_total == 0 || orig_total > (uint32_t)fdt_bufsize)
		return -1;

	/* Stage all mutations inside scratch; leave live fdt untouched until commit */
	if (fdt_open_into(fdt, scratch, fdt_bufsize) != 0)
		return -1;

	int resv = fdt_path_offset(scratch, "/reserved-memory");

	if (resv < 0)
		return -1;

	char mon_name[64];

	snprintf(mon_name, sizeof(mon_name), "aura-gl2-ftpm@%lx", (unsigned long)mon_pa);
	int mon_rnode = fdt_subnode_offset(scratch, resv, mon_name);

	if (mon_rnode < 0)
		return -1;

	uint32_t mon_ph = fdt_get_phandle(scratch, mon_rnode);

	if (!mon_ph || mon_ph == UINT32_MAX) {
		if (fdt_generate_phandle(scratch, &mon_ph) ||
		    fdt_setprop_u32(scratch, mon_rnode, "phandle", mon_ph))
			return -1;
	}

	bool regs_only = (mode == GL2_PT_MODE_REGS);
	char aux_name[64];

	snprintf(aux_name, sizeof(aux_name), "%s@%lx",
		 regs_only ? "aurora-gl2-ptmon-ttbr0" : "aurora-gl2-ptmon-ft",
		 (unsigned long)aux_pa);
	int aux_rnode = fdt_subnode_offset(scratch, resv, aux_name);

	if (aux_rnode < 0)
		aux_rnode = fdt_add_subnode(scratch, resv, aux_name);
	if (aux_rnode < 0)
		return -1;

	uint32_t aux_ph = 0;
	fdt64_t aux_reg[2] = { cpu_to_fdt64(aux_pa), cpu_to_fdt64(aux_size) };

	if (fdt_generate_phandle(scratch, &aux_ph) ||
	    fdt_setprop_u32(scratch, aux_rnode, "phandle", aux_ph) ||
	    fdt_setprop(scratch, aux_rnode, "reg", aux_reg, sizeof(aux_reg)) ||
	    fdt_setprop_empty(scratch, aux_rnode, "no-map"))
		return -1;

	if (!regs_only && mon_range_cnt > 0) {
		resv = fdt_path_offset(scratch, "/reserved-memory");
		if (resv < 0 ||
		    gl2_pt_publish_dt_nomap(scratch, resv, mon_ranges,
					    mon_range_cnt) != 0)
			return -1;
	}

	int fw = fdt_path_offset(scratch, "/firmware");

	if (fw < 0)
		fw = fdt_add_subnode(scratch, 0, "firmware");
	if (fw < 0)
		return -1;

	int pnode = fdt_subnode_offset(scratch, fw, "gl2-ptmon");

	if (pnode < 0)
		pnode = fdt_add_subnode(scratch, fw, "gl2-ptmon");
	if (pnode < 0)
		return -1;

	static const char full_mem_names[] = "monitor\0frame-table";
	static const char regs_mem_names[] = "monitor\0mon-ttbr0";
	fdt32_t mem_regs[2] = { cpu_to_fdt32(mon_ph), cpu_to_fdt32(aux_ph) };
	fdt32_t entry_offs[2] = {
		cpu_to_fdt32(GL2_FTPM_SETUP_OFF),
		cpu_to_fdt32(GL2_FTPM_ENTRY_OFF),
	};

	if (fdt_setprop_string(scratch, pnode, "compatible", "aurora,gl2-ptmon-v2") ||
	    fdt_setprop_string(scratch, pnode, "aurora,mode", regs_only ? "regs" : "full") ||
	    fdt_setprop(scratch, pnode, "memory-region", mem_regs, sizeof(mem_regs)) ||
	    fdt_setprop(scratch, pnode, "memory-region-names",
			regs_only ? regs_mem_names : full_mem_names,
			regs_only ? sizeof(regs_mem_names) : sizeof(full_mem_names)) ||
	    fdt_setprop_u32(scratch, pnode, "aurora,granule-size", GL2_PT_PAGE_SIZE) ||
	    (!regs_only &&
	     fdt_setprop_u32(scratch, pnode, "aurora,frame-record-size", sizeof(uint64_t))) ||
	    fdt_setprop(scratch, pnode, "aurora,entry-offsets", entry_offs, sizeof(entry_offs)) ||
	    fdt_setprop_u32(scratch, pnode, "aurora,max-cpus", GL2_PT_MAX_CPUS) ||
	    fdt_setprop_string(scratch, pnode, "status", "okay"))
		return -1;

	uint64_t dt_mpidrs[GL2_PT_MAX_CPUS];
	size_t limit = (max_cpus < GL2_PT_MAX_CPUS) ? max_cpus : GL2_PT_MAX_CPUS;
	size_t n_dt_cpus = 0;

	int cpus = fdt_path_offset(scratch, "/cpus");

	if (cpus >= 0) {
		int cnode;

		fdt_for_each_subnode(cnode, scratch, cpus) {
			const char *cname = fdt_get_name(scratch, cnode, NULL);

			if (!cname || strncmp(cname, "cpu@", 4) != 0)
				continue;
			int rc = fdt_delprop(scratch, cnode, "cpu-release-addr");
			if (rc && rc != -FDT_ERR_NOTFOUND)
				return -1;
			const char *status = fdt_getprop(scratch, cnode, "status", NULL);

			if (status && strcmp(status, "okay") != 0 && strcmp(status, "ok") != 0)
				continue;
			uint64_t reg_mpidr = 0;

			if (!gl2_dt_read_u64_prop(scratch, cnode, "reg", &reg_mpidr))
				return -1;
			if (n_dt_cpus >= limit)
				return -1;
			dt_mpidrs[n_dt_cpus++] = reg_mpidr;
			if (fdt_setprop_string(scratch, cnode, "enable-method",
					       "aurora,gl2-ptmon"))
				return -1;
		}
		if (cnode != -FDT_ERR_NOTFOUND)
			return -1;
	}
	if (n_dt_cpus == 0)
		return -1;

	int chosen = fdt_path_offset(scratch, "/chosen");

	if (chosen >= 0) {
		int rc = fdt_delprop(scratch, chosen, "aurora,s2r-mailbox");
		if (rc && rc != -FDT_ERR_NOTFOUND)
			return -1;
		if (fdt_setprop_string(scratch, chosen, "aurora,s2r-method",
				       "aurora,gl2-ptmon"))
			return -1;
	}

	if (fdt_pack(scratch) != 0)
		return -1;

	uint32_t new_total = fdt_totalsize(scratch);

	if (new_total == 0 || new_total > (uint32_t)fdt_bufsize)
		return -1;

	/* No fallible operations after this point. */
	memcpy(fdt, scratch, new_total);
	for (size_t i = 0; i < n_dt_cpus; i++)
		dt_mpidrs_out[i] = dt_mpidrs[i];
	*n_dt_cpus_out = n_dt_cpus;
	return 0;
}

int gl2_pt_publish_dt_tx(void *fdt, void *scratch, int fdt_bufsize,
			 uint64_t mon_pa, uint64_t aux_pa, uint64_t aux_size,
			 uint32_t mode, uint64_t *dt_mpidrs_out,
			 size_t max_cpus, size_t *n_dt_cpus_out)
{
	return gl2_pt_publish_dt_tx_ex(fdt, scratch, fdt_bufsize, mon_pa,
				       aux_pa, aux_size, mode, NULL, 0,
				       dt_mpidrs_out, max_cpus, n_dt_cpus_out);
}

/* --- Boot-time DART/SART DMA MMIO inventory from handoff FDT --- */

static bool gl2_dt_ranges_overlap(uint64_t a0, uint64_t asz,
				  uint64_t b0, uint64_t bsz)
{
	if (asz == 0ULL || bsz == 0ULL)
		return false;
	uint64_t a1 = (a0 > UINT64_MAX - (asz - 1ULL)) ? UINT64_MAX : a0 + (asz - 1ULL);
	uint64_t b1 = (b0 > UINT64_MAX - (bsz - 1ULL)) ? UINT64_MAX : b0 + (bsz - 1ULL);

	return a0 <= b1 && b0 <= a1;
}

int gl2_pt_dma_inventory_add(struct gl2_pt_state *pt, uint64_t pa_base,
			     uint64_t size, uint16_t kind, uint16_t flags,
			     bool unmediated)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->active != 0U ||
	    pt->dma.inventory_sealed != 0U)
		return -1;
	if (kind != GL2_PT_DMA_MMIO_KIND_DART && kind != GL2_PT_DMA_MMIO_KIND_SART &&
	    kind != GL2_PT_DMA_MMIO_KIND_NVMMU && kind != GL2_PT_DMA_MMIO_KIND_CPU_RESET &&
	    kind != GL2_PT_DMA_MMIO_KIND_SEP_MBOX)
		return -1;
	if ((kind == GL2_PT_DMA_MMIO_KIND_CPU_RESET ||
	     kind == GL2_PT_DMA_MMIO_KIND_SEP_MBOX) &&
	    (unmediated || flags != 0U))
		return -1;
	if (size == 0ULL || size > 0xFFFF0000ULL ||
	    pa_base > UINT64_MAX - (size - 1ULL))
		return -1;
	if (!unmediated &&
	    ((pa_base & GL2_PT_PAGE_MASK) != 0ULL || (size & GL2_PT_PAGE_MASK) != 0ULL))
		return -1;
	if (!unmediated &&
	    (gl2_dt_ranges_overlap(pa_base, size, pt->boot.ram_base, pt->boot.ram_size) ||
	     gl2_dt_ranges_overlap(pa_base, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	     gl2_dt_ranges_overlap(pa_base, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	     gl2_dt_ranges_overlap(pa_base, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size)))
		return -1;

	uint32_t cnt = pt->dma.mmio_count;

	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->pa_base == pa_base && r->size == size && r->kind == kind) {
			bool r_unmed = (r->state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U;

			if (r_unmed == unmediated && (r_unmed || r->flags == flags))
				return 0;
			return -1;
		}
		if (!unmediated && !(r->state & GL2_DMA_MMIO_S_UNMEDIATED) &&
		    gl2_dt_ranges_overlap(pa_base, size, r->pa_base, r->size))
			return -1;
	}
	if (cnt >= GL2_PT_MAX_DMA_MMIO)
		return -1;

	struct gl2_pt_dma_mmio_range *dst = &pt->dma.mmio[cnt];

	memset(dst, 0, sizeof(*dst));
	dst->pa_base = pa_base;
	dst->size = (uint32_t)size;
	dst->kind = kind;
	dst->flags = flags;
	dst->state = GL2_DMA_MMIO_S_BOOT_INV | (unmediated ? GL2_DMA_MMIO_S_UNMEDIATED : 0U);
	dst->reason = (uint8_t)(unmediated ? GL2_DMA_INV_REASON_UNMED_DT_PROP :
					     GL2_DMA_INV_REASON_MEDIATED);
	if (kind == GL2_PT_DMA_MMIO_KIND_CPU_RESET) {
		dst->state |= GL2_DMA_MMIO_S_RO_ONLY;
		dst->reason = (uint8_t)GL2_DMA_INV_REASON_RESET_VECTOR;
	}
	pt->dma.mmio_count = cnt + 1U;
	return 0;
}

int gl2_pt_dma_reset_vector_add(struct gl2_pt_state *pt, uint64_t reg_pa,
				uint64_t mask, uint64_t value)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->active != 0U ||
	    pt->dma.inventory_sealed != 0U)
		return -1;
	if ((reg_pa & 7ULL) != 0ULL || mask == 0ULL || (value & ~mask) != 0ULL)
		return -1;

	uint32_t cnt = pt->dma.reset_vec_count;

	if (cnt >= GL2_PT_MAX_CPUS)
		return -1;
	for (uint32_t i = 0; i < cnt; i++) {
		if (pt->dma.reset_vecs[i].reg_pa == reg_pa)
			return -1;
	}
	/* Cores can share a page: an exact repeat of the range is accepted. */
	if (gl2_pt_dma_inventory_add(pt, reg_pa & ~(uint64_t)GL2_PT_PAGE_MASK,
				     GL2_PT_PAGE_SIZE, GL2_PT_DMA_MMIO_KIND_CPU_RESET,
				     0U, false) != 0)
		return -1;
	pt->dma.reset_vecs[cnt].reg_pa = reg_pa;
	pt->dma.reset_vecs[cnt].mask = mask;
	pt->dma.reset_vecs[cnt].value = value;
	pt->dma.reset_vec_count = cnt + 1U;
	return 0;
}

int gl2_pt_dma_nvmmu_status_add(struct gl2_pt_state *pt, uint64_t nvmmu_pa,
				uint64_t status_pa)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->active != 0U ||
	    pt->dma.inventory_sealed != 0U)
		return -1;
	if ((nvmmu_pa & GL2_PT_PAGE_MASK) != 0ULL ||
	    (status_pa & GL2_PT_PAGE_MASK) != 0ULL ||
	    status_pa == 0ULL ||
	    nvmmu_pa == status_pa)
		return -1;
	if (gl2_dt_ranges_overlap(status_pa, GL2_PT_PAGE_SIZE,
				  pt->boot.ram_base, pt->boot.ram_size) ||
	    gl2_dt_ranges_overlap(status_pa, GL2_PT_PAGE_SIZE,
				  pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dt_ranges_overlap(status_pa, GL2_PT_PAGE_SIZE,
				  pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dt_ranges_overlap(status_pa, GL2_PT_PAGE_SIZE,
				  pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return -1;

	uint32_t cnt = pt->dma.nvmmu_status_count;

	for (uint32_t i = 0; i < cnt && i < GL2_PT_MAX_DMA_NVMMU; i++) {
		if (pt->dma.nvmmu_inv_status[i].nvmmu_pa == nvmmu_pa)
			return (pt->dma.nvmmu_inv_status[i].status_pa == status_pa) ? 0 : -1;
	}
	if (cnt >= GL2_PT_MAX_DMA_NVMMU)
		return -1;
	pt->dma.nvmmu_inv_status[cnt].nvmmu_pa = nvmmu_pa;
	pt->dma.nvmmu_inv_status[cnt].status_pa = status_pa;
	pt->dma.nvmmu_inv_status[cnt].coherent = 0U;
	pt->dma.nvmmu_status_count = cnt + 1U;
	return 0;
}

int gl2_pt_dma_nvmmu_set_coherent(struct gl2_pt_state *pt, uint64_t nvmmu_pa)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->active != 0U ||
	    pt->dma.inventory_sealed != 0U)
		return -1;
	uint32_t cnt = pt->dma.nvmmu_status_count;

	for (uint32_t i = 0; i < cnt && i < GL2_PT_MAX_DMA_NVMMU; i++) {
		if (pt->dma.nvmmu_inv_status[i].nvmmu_pa == nvmmu_pa) {
			pt->dma.nvmmu_inv_status[i].coherent = 1U;
			return 0;
		}
	}
	return -1;
}

int gl2_pt_dma_uat_set_oas(struct gl2_pt_state *pt, uint8_t oas_bits)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->active != 0U ||
	    pt->dma.inventory_sealed != 0U)
		return -1;
	if (oas_bits < 36U || oas_bits > 48U)
		return -1;
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;

	if (u->inv_oas_bits != 0U && u->inv_oas_bits != oas_bits)
		return -1;
	u->inv_oas_bits = oas_bits;
	return 0;
}

int gl2_pt_dma_uat_mmio_add(struct gl2_pt_state *pt, uint64_t pa_base,
			    uint64_t size)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->active != 0U ||
	    pt->dma.inventory_sealed != 0U || size == 0ULL)
		return -1;

	if ((pa_base & GL2_PT_PAGE_MASK) != 0ULL ||
	    (size & GL2_PT_PAGE_MASK) != 0ULL)
		return -5;
	if (pa_base > UINT64_MAX - size)
		return -1;

	uint64_t pstart = pa_base;
	uint64_t pend = pa_base + size;
	uint64_t psize = size;

	if (gl2_dt_ranges_overlap(pstart, psize, pt->boot.ram_base, pt->boot.ram_size) ||
	    gl2_dt_ranges_overlap(pstart, psize, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dt_ranges_overlap(pstart, psize, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dt_ranges_overlap(pstart, psize, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return -3;
	uint32_t mcnt = pt->dma.mmio_count;

	if (mcnt > GL2_PT_MAX_DMA_MMIO)
		mcnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < mcnt; i++) {
		if (pt->dma.mmio[i].kind != GL2_PT_DMA_MMIO_KIND_NONE &&
		    gl2_dt_ranges_overlap(pstart, psize,
					  pt->dma.mmio[i].pa_base, pt->dma.mmio[i].size))
			return -4;
	}

	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint32_t cnt = u->mmio_count;

	if (cnt > GL2_PT_MAX_DMA_UAT_MMIO)
		return -1;
	/* Coalesce with all overlapping or adjacent entries */
	uint32_t dst = 0U;
	bool merged = false;

	for (uint32_t i = 0; i < cnt; i++) {
		uint64_t e0 = u->mmio[i].pa_base;
		uint64_t e1 = e0 + u->mmio[i].size;

		if (pstart <= e1 && e0 <= pend) {
			if (e0 < pstart)
				pstart = e0;
			if (e1 > pend)
				pend = e1;
			merged = true;
			continue;
		}
		if (dst != i)
			u->mmio[dst] = u->mmio[i];
		dst++;
	}
	if (!merged && dst >= GL2_PT_MAX_DMA_UAT_MMIO)
		return -2;
	u->mmio[dst].pa_base = pstart;
	u->mmio[dst].size = pend - pstart;
	u->mmio_count = dst + 1U;
	return 0;
}

int gl2_pt_dma_uat_fw_mem_add(struct gl2_pt_state *pt, uint64_t pa_base,
			      uint64_t size)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->active != 0U ||
	    pt->dma.inventory_sealed != 0U || size == 0ULL)
		return -1;
	if ((pa_base & GL2_PT_PAGE_MASK) != 0ULL ||
	    (size & GL2_PT_PAGE_MASK) != 0ULL)
		return -5;
	if (pa_base > UINT64_MAX - size)
		return -1;
	if (pa_base < pt->boot.ram_base ||
	    (pa_base - pt->boot.ram_base) > pt->boot.ram_size ||
	    size > pt->boot.ram_size - (pa_base - pt->boot.ram_base))
		return -3;
	if (gl2_dt_ranges_overlap(pa_base, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dt_ranges_overlap(pa_base, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dt_ranges_overlap(pa_base, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return -3;

	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint32_t cnt = u->fw_mem_count;

	if (cnt > GL2_PT_MAX_DMA_UAT_FW_MEM)
		return -1;
	uint64_t pstart = pa_base;
	uint64_t pend = pa_base + size;
	uint32_t dst = 0U;
	bool merged = false;

	for (uint32_t i = 0; i < cnt; i++) {
		uint64_t e0 = u->fw_mem[i].pa_base;
		uint64_t e1 = e0 + u->fw_mem[i].size;

		if (pstart <= e1 && e0 <= pend) {
			if (e0 < pstart)
				pstart = e0;
			if (e1 > pend)
				pend = e1;
			merged = true;
			continue;
		}
		if (dst != i)
			u->fw_mem[dst] = u->fw_mem[i];
		dst++;
	}
	if (!merged && dst >= GL2_PT_MAX_DMA_UAT_FW_MEM)
		return -2;
	u->fw_mem[dst].pa_base = pstart;
	u->fw_mem[dst].size = pend - pstart;
	u->fw_mem_count = dst + 1U;
	return 0;
}

int gl2_pt_dma_uat_inventory_add_ex(struct gl2_pt_state *pt, uint64_t pa_base,
				    uint64_t size, uint8_t role, uint8_t sec_root)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->active != 0U ||
	    pt->dma.inventory_sealed != 0U)
		return -1;
	if (role != GL2_PT_UAT_ROLE_TTBAT &&
	    role != GL2_PT_UAT_ROLE_FW_ROOT &&
	    role != GL2_PT_UAT_ROLE_RES_TABLE)
		return -1;
	if (size == 0ULL || (pa_base & GL2_PT_PAGE_MASK) != 0ULL ||
	    (size & GL2_PT_PAGE_MASK) != 0ULL ||
	    size > (64ULL * GL2_PT_PAGE_SIZE))
		return -1;
	if (role == GL2_PT_UAT_ROLE_TTBAT && size != GL2_PT_PAGE_SIZE)
		return -1;
	uint64_t pages = size >> GL2_PT_PAGE_SHIFT;

	if (sec_root != 0U && (role != GL2_PT_UAT_ROLE_FW_ROOT || (uint64_t)sec_root >= pages))
		return -1;
	if (pa_base < pt->boot.ram_base ||
	    (pa_base - pt->boot.ram_base) > pt->boot.ram_size ||
	    size > (pt->boot.ram_size - (pa_base - pt->boot.ram_base)))
		return -1;
	if (gl2_dt_ranges_overlap(pa_base, size,
				  pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dt_ranges_overlap(pa_base, size,
				  pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dt_ranges_overlap(pa_base, size,
				  pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return -1;

	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;
	uint32_t cnt = u->inv_count;

	for (uint32_t i = 0; i < cnt && i < GL2_PT_UAT_MAX_REGIONS; i++) {
		if (u->inv_base[i] == pa_base &&
		    (uint64_t)u->inv_size[i] == size &&
		    u->inv_role[i] == role &&
		    u->inv_sec_root[i] == sec_root)
			return 0;
		if (gl2_dt_ranges_overlap(pa_base, size, u->inv_base[i], u->inv_size[i]))
			return -1;
	}
	if (cnt >= GL2_PT_UAT_MAX_REGIONS)
		return -1;
	u->inv_base[cnt] = pa_base;
	u->inv_size[cnt] = (uint32_t)size;
	u->inv_role[cnt] = role;
	u->inv_sec_root[cnt] = sec_root;
	u->inv_count = (uint8_t)(cnt + 1U);
	return 0;
}

int gl2_pt_dma_uat_inventory_add(struct gl2_pt_state *pt, uint64_t pa_base,
				 uint64_t size, uint8_t role)
{
	return gl2_pt_dma_uat_inventory_add_ex(pt, pa_base, size, role, 0U);
}

int gl2_pt_dma_leaf_mmio_add(struct gl2_pt_state *pt, uint64_t pa_base,
			     uint64_t size)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || pt->active != 0U ||
	    pt->dma.inventory_sealed != 0U)
		return -1;
	if (size == 0ULL || (pa_base & GL2_PT_PAGE_MASK) != 0ULL ||
	    (size & GL2_PT_PAGE_MASK) != 0ULL ||
	    pa_base > UINT64_MAX - (size - 1ULL))
		return -1;
	if (gl2_dt_ranges_overlap(pa_base, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dt_ranges_overlap(pa_base, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dt_ranges_overlap(pa_base, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return -1;
	/* RAM targets are governed by ordinary-RAM frame refcounts, not leaf_mmio[]. */
	if (gl2_dt_ranges_overlap(pa_base, size, pt->boot.ram_base, pt->boot.ram_size))
		return 0;

	uint32_t mcnt = pt->dma.mmio_count;

	if (mcnt > GL2_PT_MAX_DMA_MMIO)
		mcnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < mcnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if ((!(r->state & GL2_DMA_MMIO_S_UNMEDIATED) ||
		     (r->state & GL2_DMA_MMIO_S_DEFER_USB)) &&
		    gl2_dt_ranges_overlap(pa_base, size, r->pa_base, r->size))
			return -1;
	}

	return gl2_pt_dma_leaf_mmio_insert(pt->dma.leaf_mmio,
					   &pt->dma.leaf_mmio_count,
					   GL2_PT_MAX_DMA_LEAF_MMIO,
					   pa_base, size);
}

static bool gl2_dt_ends_with(const char *s, const char *suf)
{
	size_t sl = strlen(s);
	size_t fl = strlen(suf);

	return sl >= fl && strcmp(s + sl - fl, suf) == 0;
}

static bool gl2_dt_starts_with(const char *s, const char *pre)
{
	return strncmp(s, pre, strlen(pre)) == 0;
}

static uint64_t gl2_dt_read_cells(const fdt32_t *p, int ncells)
{
	uint64_t v = 0ULL;

	for (int i = 0; i < ncells; i++)
		v = (v << 32) | (uint64_t)fdt32_to_cpu(p[i]);
	return v;
}

static bool gl2_dt_read_reg_idx(const void *fdt, int node, int idx,
				uint64_t *pa_out, uint64_t *sz_out)
{
	if (idx < 0)
		return false;
	int parent = fdt_parent_offset(fdt, node);

	if (parent < 0)
		return false;
	int ac = fdt_address_cells(fdt, parent);
	int sc = fdt_size_cells(fdt, parent);

	if (ac < 1 || ac > 2 || sc < 1 || sc > 2)
		return false;

	int len = 0;
	const fdt32_t *reg = fdt_getprop(fdt, node, "reg", &len);
	int entry_cells = ac + sc;

	if (!reg || len < (idx + 1) * entry_cells * 4)
		return false;

	const fdt32_t *e = reg + idx * entry_cells;
	uint64_t addr = gl2_dt_read_cells(e, ac);
	uint64_t size = gl2_dt_read_cells(e + ac, sc);

	/* Translate iteratively through ancestor 'ranges' properties */
	int cur = parent;

	while (cur > 0) {
		int gp = fdt_parent_offset(fdt, cur);

		if (gp < 0)
			return false;
		int pac = fdt_address_cells(fdt, gp);
		int psc = fdt_size_cells(fdt, gp);

		if (pac < 1 || pac > 2 || psc < 1 || psc > 2)
			return false;

		int rlen = 0;
		const fdt32_t *ranges = fdt_getprop(fdt, cur, "ranges", &rlen);

		/* Missing 'ranges' means untranslatable, not identity */
		if (!ranges || rlen < 0)
			return false;

		if (rlen > 0) {
			int stride = ac + pac + sc;
			int nwords = rlen / 4;
			bool mapped = false;

			for (int i = 0; i + stride <= nwords; i += stride) {
				uint64_t cbase = gl2_dt_read_cells(ranges + i, ac);
				uint64_t pbase = gl2_dt_read_cells(ranges + i + ac, pac);
				uint64_t rsz = gl2_dt_read_cells(ranges + i + ac + pac, sc);

				/* Match the entire [addr, addr + size) span, not start only */
				if (addr >= cbase && (addr - cbase) < rsz &&
				    size <= rsz - (addr - cbase)) {
					uint64_t off = addr - cbase;

					if (pbase > UINT64_MAX - off ||
					    (size > 0ULL && pbase + off > UINT64_MAX - (size - 1ULL)))
						return false;
					addr = pbase + off;
					mapped = true;
					break;
				}
			}
			if (!mapped)
				return false;
		}
		/* Empty 'ranges;' is identity, still carrying parent address/size cells down */
		ac = pac;
		sc = psc;
		cur = gp;
	}

	*pa_out = addr;
	*sz_out = size;
	return true;
}

static bool gl2_dt_read_reg0(const void *fdt, int node,
			     uint64_t *pa_out, uint64_t *sz_out)
{
	return gl2_dt_read_reg_idx(fdt, node, 0, pa_out, sz_out);
}

static int gl2_dt_find_string_idx(const void *fdt, int node, const char *prop,
				  const char *target)
{
	int len = 0;
	const char *list = fdt_getprop(fdt, node, prop, &len);

	if (!list || len <= 0 || list[len - 1] != '\0')
		return -1;
	int pos = 0;
	int idx = 0;

	while (pos < len) {
		const char *s = list + pos;

		if (strcmp(s, target) == 0)
			return idx;
		pos += (int)strlen(s) + 1;
		idx++;
	}
	return -1;
}

static bool gl2_dt_read_reg_byname(const void *fdt, int node, const char *name,
				   uint64_t *pa_out, uint64_t *sz_out)
{
	int idx = gl2_dt_find_string_idx(fdt, node, "reg-names", name);

	if (idx < 0)
		return false;
	return gl2_dt_read_reg_idx(fdt, node, idx, pa_out, sz_out);
}

static bool gl2_dt_node_is_exempt_consumer_self(const void *fdt, int node)
{
	int clen = 0;
	const char *compat = fdt_getprop(fdt, node, "compatible", &clen);

	if (compat && clen > 0 && compat[clen - 1] == '\0') {
		int pos = 0;

		while (pos < clen) {
			const char *c = compat + pos;

			if (strcmp(c, "apple,display-subsystem") == 0 ||
			    gl2_dt_ends_with(c, "-dcp") ||
			    gl2_dt_ends_with(c, "-dcpext") ||
			    strcmp(c, "apple,dcp") == 0 ||
			    strcmp(c, "apple,dcpext") == 0 ||
			    strcmp(c, "apple,mtp") == 0 ||
			    gl2_dt_ends_with(c, "-mtp"))
				return true;
			pos += (int)strlen(c) + 1;
		}
	}

	const char *handoff = fdt_getprop(fdt, node, "apple,rtkit-handoff", NULL);

	if (handoff &&
	    (strcmp(handoff, "mtp-live-v1") == 0 || strcmp(handoff, "dcp-live-v1") == 0))
		return true;
	return false;
}

static bool gl2_dt_dart_has_exempt_consumer(const void *fdt, uint32_t dart_ph)
{
	if (dart_ph == 0U || dart_ph == UINT32_MAX)
		return false;

	int node = -1;
	int depth = 0;

	/*
	 * Do not skip disabled consumers: on J716c (and other base trees),
	 * display, DCP, SEP, and MTP nodes may still be "disabled" when the
	 * base tree is scanned even though firmware left them locked and live.
	 */
	while ((node = fdt_next_node(fdt, node, &depth)) >= 0) {
		int ilen = 0;
		const fdt32_t *iommus = fdt_getprop(fdt, node, "iommus", &ilen);

		if (!iommus || ilen < 4)
			continue;

		bool is_exempt = gl2_dt_node_is_exempt_consumer_self(fdt, node);

		if (!is_exempt) {
			int par = fdt_parent_offset(fdt, node);

			if (par > 0 && gl2_dt_node_is_exempt_consumer_self(fdt, par))
				is_exempt = true;
		}
		if (!is_exempt)
			continue;

		int nwords = ilen / 4;
		int i = 0;

		while (i < nwords) {
			uint32_t ph = fdt32_to_cpu(iommus[i++]);

			if (ph == dart_ph)
				return true;
			int tgt = fdt_node_offset_by_phandle(fdt, ph);
			int cells = 1;

			if (tgt >= 0) {
				int clen = 0;
				const fdt32_t *cp = fdt_getprop(fdt, tgt, "#iommu-cells", &clen);

				if (cp && clen == 4)
					cells = (int)fdt32_to_cpu(*cp);
			}
			if (cells < 0)
				break;
			i += cells;
		}
	}
	return false;
}

static bool gl2_dt_classify_node(const void *fdt, int node, uint16_t *kind_out,
				 uint16_t *flags_out, bool *unmed_compat_out,
				 bool *is_smmu_out)
{
	int clen = 0;
	const char *compat = fdt_getprop(fdt, node, "compatible", &clen);

	if (!compat || clen <= 0 || compat[clen - 1] != '\0')
		return false;

	bool saw_dart = false;
	bool saw_sart = false;
	bool saw_nvmmu = false;
	bool saw_smmu = false;
	bool force_unmed_other = false;
	int pos = 0;

	*is_smmu_out = false;

	/* First pass: inspect all compat strings for explicit exempt/specific tags */
	while (pos < clen) {
		const char *c = compat + pos;

		if (gl2_dt_starts_with(c, "apple,")) {
			bool is_smmu = strcmp(c, "apple,dart-smmu") == 0 ||
				       gl2_dt_ends_with(c, "-dart-smmu");

			if (gl2_dt_ends_with(c, "-dart") || gl2_dt_ends_with(c, "-dart-gen3") ||
			    is_smmu)
				saw_dart = true;
			if (is_smmu)
				saw_smmu = true;
			if (gl2_dt_ends_with(c, "-sart"))
				saw_sart = true;
			if (strcmp(c, "apple,nvme-ans2") == 0 ||
			    gl2_dt_ends_with(c, "-nvme-ans2") ||
			    gl2_dt_ends_with(c, "-nvme-ans3"))
				saw_nvmmu = true;
			if (strcmp(c, "apple,t6000-display-dart") == 0 ||
			    strcmp(c, "apple,t6050-isp-dart") == 0 ||
			    strcmp(c, "apple,t8140-ane-dart") == 0 ||
			    strcmp(c, "apple,t8142-ane-dart") == 0 ||
			    strcmp(c, "apple,t8015-nvme-ans2") == 0 ||
			    gl2_dt_ends_with(c, "-dart-gen3") ||
			    (gl2_dt_starts_with(c, "apple,t8152-") && gl2_dt_ends_with(c, "-dart")))
				force_unmed_other = true;
		}
		pos += (int)strlen(c) + 1;
	}

	if (!saw_dart && !saw_sart && !saw_nvmmu)
		return false;

	if (force_unmed_other || saw_smmu) {
		*kind_out = saw_dart ? GL2_PT_DMA_MMIO_KIND_DART :
			    saw_sart ? GL2_PT_DMA_MMIO_KIND_SART :
				       GL2_PT_DMA_MMIO_KIND_NVMMU;
		*flags_out = 0U;
		*unmed_compat_out = true;
		*is_smmu_out = saw_smmu && !force_unmed_other;
		return true;
	}

	/* Second pass: match most-specific compatible in node order (matches Linux __of_match_node) */
	pos = 0;
	while (pos < clen) {
		const char *c = compat + pos;

		if (saw_dart) {
			if (strcmp(c, "apple,t8103-dart") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_DART;
				*flags_out = 0U;
				*unmed_compat_out = false;
				return true;
			}
			if (strcmp(c, "apple,t8103-usb4-dart") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_DART;
				*flags_out = (uint16_t)GL2_PT_DART_MMIO_F_T8020_USB4;
				*unmed_compat_out = false;
				return true;
			}
			if (strcmp(c, "apple,t6000-dart") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_DART;
				*flags_out = (uint16_t)GL2_PT_DART_MMIO_F_DART2_FMT;
				*unmed_compat_out = false;
				return true;
			}
			if (strcmp(c, "apple,t8110-dart") == 0 ||
			    strcmp(c, "apple,t8132-dart") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_DART;
				*flags_out = (uint16_t)(GL2_PT_DART_MMIO_F_T8110 |
							GL2_PT_DART_MMIO_F_DART2_FMT);
				*unmed_compat_out = false;
				return true;
			}
		} else if (saw_nvmmu) {
			if (strcmp(c, "apple,t8152-nvme-ans2") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_NVMMU;
				*flags_out = (uint16_t)(GL2_PT_NVMMU_MMIO_F_SECURE_LSQ |
							GL2_PT_NVMMU_MMIO_F_WRITEQ_32);
				*unmed_compat_out = false;
				return true;
			}
			if (strcmp(c, "apple,t8132-nvme-ans2") == 0 ||
			    strcmp(c, "apple,t8140-nvme-ans2") == 0 ||
			    strcmp(c, "apple,t8142-nvme-ans2") == 0 ||
			    strcmp(c, "apple,t6041-nvme-ans2") == 0 ||
			    strcmp(c, "apple,t6050-nvme-ans2") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_NVMMU;
				*flags_out = (uint16_t)GL2_PT_NVMMU_MMIO_F_WRITEQ_32;
				*unmed_compat_out = false;
				return true;
			}
			if (strcmp(c, "apple,t8103-nvme-ans2") == 0 ||
			    strcmp(c, "apple,t8122-nvme-ans2") == 0 ||
			    strcmp(c, "apple,t6030-nvme-ans3") == 0 ||
			    strcmp(c, "apple,t6031-nvme-ans2") == 0 ||
			    strcmp(c, "apple,nvme-ans2") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_NVMMU;
				*flags_out = 0U;
				*unmed_compat_out = false;
				return true;
			}
		} else {
			if (strcmp(c, "apple,t6050-sart") == 0 ||
			    strcmp(c, "apple,t8152-sart") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_SART;
				*flags_out = (uint16_t)GL2_PT_SART_MMIO_F_V4;
				*unmed_compat_out = false;
				return true;
			}
			if (strcmp(c, "apple,t6000-sart") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_SART;
				*flags_out = (uint16_t)GL2_PT_SART_MMIO_F_V3;
				*unmed_compat_out = false;
				return true;
			}
			if (strcmp(c, "apple,t8103-sart") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_SART;
				*flags_out = (uint16_t)GL2_PT_SART_MMIO_F_V2;
				*unmed_compat_out = false;
				return true;
			}
			if (strcmp(c, "apple,t8015-sart") == 0) {
				*kind_out = GL2_PT_DMA_MMIO_KIND_SART;
				*flags_out = 0U;
				*unmed_compat_out = false;
				return true;
			}
		}
		pos += (int)strlen(c) + 1;
	}

	/* Unknown DART/SART/NVMMU variant: record as unmediated (unsupported layout) */
	*kind_out = saw_dart ? GL2_PT_DMA_MMIO_KIND_DART :
		    saw_sart ? GL2_PT_DMA_MMIO_KIND_SART :
			       GL2_PT_DMA_MMIO_KIND_NVMMU;
	*flags_out = 0U;
	*unmed_compat_out = true;
	return true;
}

static bool gl2_dt_tunable_offset_safe(uint64_t off, uint16_t flags, uint64_t size)
{
	if ((off & 3ULL) != 0ULL || off < 0x10ULL || size < 4ULL || off > size - 4ULL)
		return false;

	if (flags & GL2_PT_DART_MMIO_F_T8110) {
		/* Never allow tunables to touch TLB, lock, TZ, CTC, TCR, or TTBR regs */
		if (off == 0x80ULL || (off >= 0x98ULL && off <= 0xA4ULL) ||
		    (off >= 0x200ULL && off <= 0x208ULL) || off == 0x210ULL ||
		    (off >= 0x500ULL && off <= 0x54CULL) || off == 0x600ULL ||
		    (off >= 0x1000ULL && off < 0x1800ULL))
			return false;
		return true;
	}

	/* T8020 / T6000 / USB4: never touch stream cmd/sel, CONFIG/LOCK, remap, TCR, TTBR */
	if (off == 0x20ULL || off == 0x34ULL || off == 0x38ULL || off == 0x60ULL ||
	    (off >= 0x80ULL && off < 0x800ULL))
		return false;
	return true;
}

static void gl2_dt_push_dart_tunable(struct gl2_pt_state *pt,
				     struct gl2_pt_dma_mmio_range *r,
				     uint32_t off, uint32_t mask, uint32_t val)
{
	if (!gl2_dt_tunable_offset_safe(off, r->flags, r->size))
		return;
	if (r->tun_count == 0U)
		r->tun_start = (uint16_t)pt->dma.tunable_count;

	for (uint32_t j = 0; j < r->tun_count; j++) {
		const struct gl2_pt_dma_tunable *t =
			&pt->dma.tunables[(uint32_t)r->tun_start + j];
		if (t->offset == off && t->mask == mask && t->value == val)
			return;
	}
	if (pt->dma.tunable_count >= GL2_PT_MAX_DMA_TUNABLES ||
	    r->tun_count == UINT16_MAX) {
		pt->dma.tunable_overflow = 1U;
		return;
	}

	struct gl2_pt_dma_tunable *dst = &pt->dma.tunables[pt->dma.tunable_count++];

	dst->offset = off;
	dst->mask = mask;
	dst->value = val;
	r->tun_count++;
}

static void gl2_dt_record_dart_tunables(struct gl2_pt_state *pt, const void *fdt,
					int node, uint32_t mmio_idx,
					const char *prop_name)
{
	int len = 0;
	const fdt32_t *cells = fdt_getprop(fdt, node, prop_name, &len);

	if (!cells || len <= 0 || (len % 12) != 0)
		return;

	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];
	uint32_t nrows = (uint32_t)(len / 12);

	for (uint32_t i = 0; i < nrows; i++) {
		uint32_t off = fdt32_to_cpu(cells[3U * i]);
		uint32_t mask = fdt32_to_cpu(cells[3U * i + 1U]);
		uint32_t val = fdt32_to_cpu(cells[3U * i + 2U]);

		if (mask == 0U || (val & ~mask) != 0U)
			continue;
		gl2_dt_push_dart_tunable(pt, r, off, mask, val);
	}
}

static void gl2_dt_record_dart_sleep_list(struct gl2_pt_state *pt, const void *fdt,
					  int node, uint32_t mmio_idx,
					  const char *prop_name, bool keep_boot_cfg)
{
	int len = 0;
	const fdt32_t *cells = fdt_getprop(fdt, node, prop_name, &len);

	if (!cells || len <= 0 || (len % 8) != 0)
		return;

	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];
	uint32_t npairs = (uint32_t)(len / 8);

	for (uint32_t i = 0; i < npairs; i++) {
		uint32_t off = fdt32_to_cpu(cells[2U * i]);
		uint32_t val = fdt32_to_cpu(cells[2U * i + 1U]);

		gl2_dt_push_dart_tunable(pt, r, off, 0xFFFFFFFFU, val);
		if (keep_boot_cfg && (r->flags & GL2_PT_DART_MMIO_F_T8110) &&
		    ((off >= 0x200U && off <= 0x22CU) ||
		     (off >= 0x300U && off <= 0x31CU)))
			gl2_dt_push_dart_tunable(pt, r, off, 0U, 0U);
	}
}

static bool gl2_dt_node_is_usb4_cio_self(const void *fdt, int node)
{
	if (node <= 0)
		return false;
	if (fdt_getprop(fdt, node, "thunderbolt-switch", NULL))
		return true;

	int clen = 0;
	const char *compat = fdt_getprop(fdt, node, "compatible", &clen);

	if (!compat || clen <= 0 || compat[clen - 1] != '\0')
		return false;
	for (int pos = 0; pos < clen; pos += (int)strlen(compat + pos) + 1) {
		const char *c = compat + pos;

		if (gl2_dt_ends_with(c, "-usb4-nhi") ||
		    gl2_dt_ends_with(c, "-usb4-acio"))
			return true;
	}
	return false;
}

static bool gl2_dt_node_is_usb_self(const void *fdt, int node)
{
	if (gl2_dt_node_is_usb4_cio_self(fdt, node))
		return true;

	int clen = 0;
	const char *compat = fdt_getprop(fdt, node, "compatible", &clen);

	if (!compat || clen <= 0 || compat[clen - 1] != '\0')
		return false;
	int pos = 0;

	while (pos < clen) {
		const char *c = compat + pos;

		if (strcmp(c, "snps,dwc3") == 0 || strcmp(c, "apple,dwc3") == 0 ||
		    gl2_dt_ends_with(c, "-dwc3"))
			return true;
		pos += (int)strlen(c) + 1;
	}
	return false;
}

static int gl2_dt_dart_usb_consumer_ex(const void *fdt, int dart_node,
				       uint32_t dart_ph, bool *is_cio_out)
{
	if (is_cio_out)
		*is_cio_out = false;
	if (dart_node > 0) {
		int par = fdt_parent_offset(fdt, dart_node);

		if (par > 0 && gl2_dt_node_is_usb4_cio_self(fdt, par)) {
			if (is_cio_out)
				*is_cio_out = true;
			return par;
		}
	}
	if (dart_ph == 0U || dart_ph == UINT32_MAX)
		return 0;

	int node = -1;
	int depth = 0;

	while ((node = fdt_next_node(fdt, node, &depth)) >= 0) {
		int ilen = 0;
		const fdt32_t *iommus = fdt_getprop(fdt, node, "iommus", &ilen);

		if (!iommus || ilen < 4 || !gl2_dt_node_is_usb_self(fdt, node))
			continue;
		int nwords = ilen / 4;
		int i = 0;

		while (i < nwords) {
			uint32_t ph = fdt32_to_cpu(iommus[i++]);

			if (ph == dart_ph) {
				if (is_cio_out) {
					int par = fdt_parent_offset(fdt, node);

					*is_cio_out = gl2_dt_node_is_usb4_cio_self(fdt, node) ||
						      (par > 0 &&
						       gl2_dt_node_is_usb4_cio_self(fdt, par));
				}
				return node;
			}
			int tgt = fdt_node_offset_by_phandle(fdt, ph);
			int cells = 1;

			if (tgt >= 0) {
				int clen = 0;
				const fdt32_t *cp = fdt_getprop(fdt, tgt, "#iommu-cells", &clen);

				if (cp && clen == 4)
					cells = (int)fdt32_to_cpu(*cp);
			}
			if (cells < 0)
				break;
			i += cells;
		}
	}
	return 0;
}

static bool gl2_dt_pmgr_domain_is_protected_rec(const void *fdt, int ps_node,
						bool *inherited_out,
						unsigned int depth)
{
	if (!fdt || ps_node < 0 || depth > 16U)
		return true;
	if (fdt_getprop(fdt, ps_node, "apple,firmware-owned", NULL) ||
	    fdt_getprop(fdt, ps_node, "apple,consumer-switched", NULL))
		return true;
	if (inherited_out && fdt_getprop(fdt, ps_node, "apple,inherited-on", NULL))
		*inherited_out = true;

	int len = 0;
	const fdt32_t *pd = fdt_getprop(fdt, ps_node, "power-domains", &len);

	if (!pd)
		return false;
	if (len <= 0 || (len % 4) != 0)
		return true;
	int nwords = len / 4;

	for (int i = 0; i < nwords; i++) {
		uint32_t ph = fdt32_to_cpu(pd[i]);
		int par = fdt_node_offset_by_phandle(fdt, ph);

		if (par < 0 ||
		    gl2_dt_pmgr_domain_is_protected_rec(fdt, par, inherited_out, depth + 1U))
			return true;
	}
	return false;
}

bool gl2_dt_pmgr_domain_is_protected(const void *fdt, int ps_node,
				     bool *inherited_out)
{
	if (inherited_out)
		*inherited_out = false;
	return gl2_dt_pmgr_domain_is_protected_rec(fdt, ps_node, inherited_out, 0U);
}

bool gl2_dt_is_pmgr_pwrstate(const void *fdt, int ps_node)
{
	if (!fdt || ps_node < 0)
		return false;
	return fdt_node_check_compatible(fdt, ps_node, "apple,t8103-pmgr-pwrstate") == 0 ||
	       fdt_node_check_compatible(fdt, ps_node, "apple,pmgr-pwrstate") == 0;
}

bool gl2_dt_read_pmgr_psreg(const void *fdt, int ps_node, uint64_t *ps_pa_out)
{
	if (!fdt || ps_node < 0 || !ps_pa_out)
		return false;

	int rlen = 0;
	const fdt32_t *reg = fdt_getprop(fdt, ps_node, "reg", &rlen);
	int pmgr_node = fdt_parent_offset(fdt, ps_node);
	uint64_t pmgr_base = 0ULL, pmgr_sz = 0ULL;

	if (!reg || rlen < 4 || pmgr_node < 0 ||
	    (fdt_node_check_compatible(fdt, pmgr_node, "apple,t8103-pmgr") != 0 &&
	     fdt_node_check_compatible(fdt, pmgr_node, "apple,pmgr") != 0) ||
	    !gl2_dt_read_reg0(fdt, pmgr_node, &pmgr_base, &pmgr_sz))
		return false;

	uint64_t off = (uint64_t)fdt32_to_cpu(reg[0]);

	if ((off & 3ULL) != 0ULL || pmgr_base == 0ULL ||
	    (pmgr_sz > 0ULL && (off >= pmgr_sz || pmgr_sz - off < 4ULL)) ||
	    pmgr_base > UINT64_MAX - off)
		return false;

	*ps_pa_out = pmgr_base + off;
	return true;
}

static bool gl2_dt_node_enabled(const void *fdt, int node);

/*
 * A firmware-owned parent prevents recursive power-on, but need not own
 * the USB controller's domain. Collect the entire dependency tree for
 * read-only checks at both probe and ADOPT. Bound the walk including
 * repeated parents so a cycle or an oversized tree cannot be truncated.
 */
uint32_t gl2_dt_usb_fabric_psregs(const void *fdt, int node,
				  uint64_t *regs, const char **names, struct gl2_usb_pd *policy)
{
	int len, nodes[GL2_PT_PROBE_MAX_PDS];
	const fdt32_t *pd = fdt_getprop(fdt, node, "power-domains", &len);
	struct gl2_usb_pd masks = { 0 };
	uint32_t direct_parents = 0U;
	bool common = false;
	bool is_cio = false;
	uint32_t count = 1U;

	if (!pd || len != 4 || !gl2_dt_node_enabled(fdt, node))
		return 0;
	(void)gl2_dt_dart_usb_consumer_ex(fdt, node, fdt_get_phandle(fdt, node), &is_cio);
	nodes[0] = fdt_node_offset_by_phandle(fdt, fdt32_to_cpu(*pd));
	for (uint32_t i = 0; i < count; i++) {
		int ps = nodes[i];
		bool always_on = (ps >= 0) &&
				 (fdt_getprop(fdt, ps, "apple,always-on", NULL) != NULL);

		if (ps < 0 || !gl2_dt_node_enabled(fdt, ps) || !gl2_dt_is_pmgr_pwrstate(fdt, ps) ||
		    fdt_getprop(fdt, ps, "apple,consumer-switched", NULL) ||
		    (!(i > 0U && always_on) && fdt_getprop(fdt, ps, "apple,auto-managed", NULL)) ||
		    fdt_getprop(fdt, ps, "apple,auto-pm", NULL) ||
		    fdt_getprop(fdt, ps, "apple,externally-clocked", NULL))
			return 0;
		/* Only the direct domain and its common parent are switchable.
		 * Keep every other ancestor in the inventory, even when its
		 * status word cannot indicate whether the child is powered.
		 */
		bool firmware = fdt_getprop(fdt, ps, "apple,firmware-owned", NULL);

		if (fdt_getprop(fdt, ps, "apple,inherited-on", NULL) ||
		    (firmware && always_on) || (!i && (firmware || always_on)))
			return 0;
		if (firmware)
			masks.firmware |= 1U << i;
		else if (always_on)
			masks.always_on |= 1U << i;
		else if (i) {
			if (i > direct_parents || common)
				return 0;
			common = true;
		}
		if (names) {
			names[i] = fdt_get_name(fdt, ps, NULL);
			if (!names[i])
				return 0;
		}
		const fdt32_t *cells = fdt_getprop(fdt, ps, "#power-domain-cells", &len);

		if (!cells || len != 4 || fdt32_to_cpu(*cells) != 0U ||
		    !gl2_dt_read_pmgr_psreg(fdt, ps, &regs[i]))
			return 0;
		pd = fdt_getprop(fdt, ps, "power-domains", &len);
		if (!pd && len == -FDT_ERR_NOTFOUND)
			continue;
		if (!pd || len <= 0 || len % 4 ||
		    (uint32_t)(len / 4) > GL2_PT_PROBE_MAX_PDS - count)
			return 0;
		if (i == 0U)
			direct_parents = len / 4;
		for (int k = 0; k < len / 4; k++)
			nodes[count++] = fdt_node_offset_by_phandle(fdt, fdt32_to_cpu(pd[k]));
	}
	if (!common)
		return 0;
	if (is_cio)
		masks.cio_gated = 1U;
	else if (!masks.firmware)
		return 0;
	*policy = masks;
	return count;
}

static int gl2_dt_append_dart_pd_psreg(struct gl2_pt_state *pt, const void *fdt,
				       int ps, uint16_t pd_start,
				       uint8_t *pd_count, bool is_ancestor,
				       unsigned int depth)
{
	if (ps < 0 || depth > 16U)
		return -1;
	if (is_ancestor && fdt_getprop(fdt, ps, "apple,always-on", NULL))
		return 0;

	int clen = 0;
	const fdt32_t *cells = fdt_getprop(fdt, ps, "#power-domain-cells", &clen);
	uint64_t ps_pa = 0ULL;

	if ((cells && (clen != 4 || fdt32_to_cpu(*cells) != 0U)) ||
	    !gl2_dt_is_pmgr_pwrstate(fdt, ps) ||
	    !gl2_dt_read_pmgr_psreg(fdt, ps, &ps_pa))
		return -1;

	/* Record non-always-on parent domains before their children. */
	int plen = 0;
	const fdt32_t *ppd = fdt_getprop(fdt, ps, "power-domains", &plen);

	if (ppd) {
		if (plen <= 0 || (plen % 4) != 0)
			return -1;
		int pnwords = plen / 4;

		for (int i = 0; i < pnwords; i++) {
			int par = fdt_node_offset_by_phandle(fdt, fdt32_to_cpu(ppd[i]));

			if (gl2_dt_append_dart_pd_psreg(pt, fdt, par, pd_start,
							pd_count, true,
							depth + 1U) != 0)
				return -1;
		}
	}

	for (uint32_t k = 0; k < *pd_count; k++) {
		if (pt->dma.pd_psregs[(uint32_t)pd_start + k] == ps_pa)
			return 0;
	}
	if (pt->dma.pd_psreg_count >= GL2_PT_MAX_DMA_PD_REGS ||
	    *pd_count == UINT8_MAX)
		return -1;
	pt->dma.pd_psregs[pt->dma.pd_psreg_count++] = ps_pa;
	(*pd_count)++;
	return 0;
}

static int gl2_dt_record_dart_pd_psregs(struct gl2_pt_state *pt, const void *fdt,
					int node, uint32_t mmio_idx)
{
	int len = 0;
	const fdt32_t *pd = fdt_getprop(fdt, node, "power-domains", &len);

	if (!pd)
		return 0;
	if (len <= 0 || (len % 4) != 0)
		return -1;

	struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[mmio_idx];
	int nwords = len / 4;

	r->pd_start = (uint16_t)pt->dma.pd_psreg_count;
	r->pd_count = 0U;

	bool is_cio = false;

	(void)gl2_dt_dart_usb_consumer_ex(fdt, node, fdt_get_phandle(fdt, node), &is_cio);
	if ((r->state & GL2_DMA_MMIO_S_DEFER_USB) || is_cio) {
		uint64_t regs[GL2_PT_PROBE_MAX_PDS];
		uint32_t count = gl2_dt_usb_fabric_psregs(fdt, node, regs, NULL,
							  &pt->dma.usb_pd[mmio_idx]);

		if (count) {
			if (count > GL2_PT_MAX_DMA_PD_REGS - pt->dma.pd_psreg_count)
				return -1;
			memcpy(&pt->dma.pd_psregs[r->pd_start], regs, count * sizeof(*regs));
			pt->dma.pd_psreg_count += count;
			r->pd_count = (uint8_t)count;
			/* A live translation was also observed on an unlocked bank. */
			if (r->reason == GL2_DMA_INV_REASON_UNMED_LIVE_USB)
				r->state |= GL2_DMA_MMIO_S_PROBED;
			return 0;
		}
	}

	for (int i = 0; i < nwords; i++) {
		int ps = fdt_node_offset_by_phandle(fdt, fdt32_to_cpu(pd[i]));

		if (gl2_dt_append_dart_pd_psreg(pt, fdt, ps, r->pd_start,
						&r->pd_count, false, 0U) != 0)
			return -1;
	}
	return 0;
}

static bool gl2_dt_is_mediated_dart_node(const struct gl2_pt_state *pt,
					 const void *fdt, int node)
{
	uint64_t pa = 0ULL, sz = 0ULL;

	if (!gl2_dt_read_reg0(fdt, node, &pa, &sz))
		return false;

	uint32_t cnt = pt->dma.mmio_count;

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->kind == GL2_PT_DMA_MMIO_KIND_DART && r->pa_base == pa &&
		    r->size == sz &&
		    !(r->state & (GL2_DMA_MMIO_S_UNMEDIATED | GL2_DMA_MMIO_S_RO_ONLY)))
			return true;
	}
	return false;
}

static int gl2_dt_find_defer_usb_dart_node(const struct gl2_pt_state *pt,
					   const void *fdt, int node)
{
	uint64_t pa = 0ULL, sz = 0ULL;

	if (!gl2_dt_read_reg0(fdt, node, &pa, &sz))
		return -1;

	uint32_t cnt = pt->dma.mmio_count;

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->kind == GL2_PT_DMA_MMIO_KIND_DART && r->pa_base == pa &&
		    r->size == sz && (r->state & GL2_DMA_MMIO_S_DEFER_USB)) {
			uint8_t group = pt->dma.usb_group[i];

			return group ? (int)group - 1 : (int)i;
		}
	}
	return -1;
}

static int gl2_dt_node_targets_defer_usb_dart(const struct gl2_pt_state *pt,
					      const void *fdt, int node)
{
	int ilen = 0;
	const fdt32_t *iommus = fdt_getprop(fdt, node, "iommus", &ilen);

	if (!iommus || ilen < 4)
		return -1;

	int nwords = ilen / 4;
	int i = 0;

	while (i < nwords) {
		uint32_t ph = fdt32_to_cpu(iommus[i++]);
		int tgt = fdt_node_offset_by_phandle(fdt, ph);
		int cells = 1;

		if (tgt >= 0) {
			int idx = gl2_dt_find_defer_usb_dart_node(pt, fdt, tgt);

			if (idx >= 0)
				return idx;
			int clen = 0;
			const fdt32_t *cp = fdt_getprop(fdt, tgt, "#iommu-cells", &clen);

			if (cp && clen == 4)
				cells = (int)fdt32_to_cpu(*cp);
		}
		if (cells < 0)
			break;
		i += cells;
	}
	return -1;
}

static int gl2_dt_defer_leaf_add(struct gl2_pt_state *pt, uint64_t pa_base,
				 uint64_t size, uint32_t mmio_idx)
{
	if (!pt || pt->active != 0U || pt->dma.inventory_sealed != 0U)
		return -1;
	if (size == 0ULL || (pa_base & GL2_PT_PAGE_MASK) != 0ULL ||
	    (size & GL2_PT_PAGE_MASK) != 0ULL ||
	    pa_base > UINT64_MAX - (size - 1ULL))
		return -1;
	if (gl2_dt_ranges_overlap(pa_base, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dt_ranges_overlap(pa_base, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dt_ranges_overlap(pa_base, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return -1;
	if (gl2_dt_ranges_overlap(pa_base, size, pt->boot.ram_base, pt->boot.ram_size))
		return 0;
	uint32_t mcnt = pt->dma.mmio_count;

	if (mcnt > GL2_PT_MAX_DMA_MMIO)
		mcnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < mcnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if ((!(r->state & GL2_DMA_MMIO_S_UNMEDIATED) ||
		     (r->state & GL2_DMA_MMIO_S_DEFER_USB)) &&
		    gl2_dt_ranges_overlap(pa_base, size, r->pa_base, r->size))
			return -1;
	}
	for (uint32_t i = 0; i < pt->dma.defer_leaf_count; i++) {
		if (pt->dma.defer_leaf_mmio[i].pa_base == pa_base &&
		    pt->dma.defer_leaf_mmio[i].size == size &&
		    pt->dma.defer_leaf_mmio[i].mmio_idx == mmio_idx)
			return 0;
	}
	if (pt->dma.defer_leaf_count >= GL2_PT_MAX_DMA_DEFER_LEAF)
		return -1;
	struct gl2_pt_dma_defer_leaf *dl = &pt->dma.defer_leaf_mmio[pt->dma.defer_leaf_count++];

	dl->pa_base = pa_base;
	dl->size = size;
	dl->mmio_idx = mmio_idx;
	dl->pad = 0U;
	return 0;
}

static bool gl2_dt_node_targets_mediated_dart(const struct gl2_pt_state *pt,
					      const void *fdt, int node)
{
	int ilen = 0;
	const fdt32_t *iommus = fdt_getprop(fdt, node, "iommus", &ilen);

	if (!iommus || ilen < 4)
		return false;

	int nwords = ilen / 4;
	int i = 0;

	while (i < nwords) {
		uint32_t ph = fdt32_to_cpu(iommus[i++]);
		int tgt = fdt_node_offset_by_phandle(fdt, ph);
		int cells = 1;

		if (tgt >= 0) {
			if (gl2_dt_is_mediated_dart_node(pt, fdt, tgt))
				return true;
			int clen = 0;
			const fdt32_t *cp = fdt_getprop(fdt, tgt, "#iommu-cells", &clen);

			if (cp && clen == 4)
				cells = (int)fdt32_to_cpu(*cp);
		}
		if (cells < 0)
			break;
		i += cells;
	}
	return false;
}

#define GL2_DT_ISP_DAPF_CTRL_MMIO	0x31U

/* Whether leaf_mmio[] may hold [@pa, @pa + @size): not monitor memory, not a mediated window. */
static bool gl2_dt_leaf_mmio_addable(const struct gl2_pt_state *pt, uint64_t pa,
				     uint64_t size)
{
	uint32_t mcnt = pt->dma.mmio_count;

	if (gl2_dt_ranges_overlap(pa, size, pt->boot.carveout_pa, pt->boot.carveout_size) ||
	    gl2_dt_ranges_overlap(pa, size, pt->boot.frame_table_pa, pt->boot.frame_table_size) ||
	    gl2_dt_ranges_overlap(pa, size, pt->boot.mon_ttbr0_pa, pt->boot.mon_ttbr0_size))
		return false;
	if (mcnt > GL2_PT_MAX_DMA_MMIO)
		mcnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < mcnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if ((!(r->state & GL2_DMA_MMIO_S_UNMEDIATED) ||
		     (r->state & GL2_DMA_MMIO_S_DEFER_USB)) &&
		    gl2_dt_ranges_overlap(pa, size, r->pa_base, r->size))
			return false;
	}
	return true;
}

static int gl2_dt_collect_leaf_mmio(struct gl2_pt_state *pt, const void *fdt)
{
	int node = -1;
	int depth = 0;

	while ((node = fdt_next_node(fdt, node, &depth)) >= 0) {
		/* 1. /reserved-memory apple,asc-mmio windows owned by mediated-DART devices */
		if (fdt_node_check_compatible(fdt, node, "apple,asc-mmio") == 0) {
			uint64_t pa = 0ULL, sz = 0ULL;
			int alen = 0;
			const uint8_t *iaddr = fdt_getprop(fdt, node, "iommu-addresses", &alen);

			if (gl2_dt_read_reg0(fdt, node, &pa, &sz) && sz > 0ULL &&
			    iaddr && alen >= 20 && (alen % 20) == 0) {
				bool owned_by_med = false;
				int defer_usb_idx = -1;

				for (int off = 0; off < alen; off += 20) {
					fdt32_t raw_ph;

					memcpy(&raw_ph, iaddr + off, sizeof(raw_ph));
					int dev = fdt_node_offset_by_phandle(fdt,
									     fdt32_to_cpu(raw_ph));
					if (dev >= 0 &&
					    gl2_dt_node_targets_mediated_dart(pt, fdt, dev)) {
						owned_by_med = true;
						break;
					}
					if (dev >= 0 && defer_usb_idx < 0)
						defer_usb_idx =
							gl2_dt_node_targets_defer_usb_dart(
								pt, fdt, dev);
				}
				if (owned_by_med || defer_usb_idx >= 0) {
					if (pa > UINT64_MAX - (sz - 1ULL))
						return -1;
					uint64_t end = pa + (sz - 1ULL);

					if (end > UINT64_MAX - GL2_PT_PAGE_SIZE)
						return -1;
					uint64_t pstart = pa & ~GL2_PT_PAGE_MASK;
					uint64_t pend = (end & ~GL2_PT_PAGE_MASK) +
							GL2_PT_PAGE_SIZE;
					int lrc = owned_by_med ?
						  gl2_pt_dma_leaf_mmio_add(pt, pstart,
									   pend - pstart) :
						  gl2_dt_defer_leaf_add(pt, pstart,
									pend - pstart,
									(uint32_t)defer_usb_idx);
					if (lrc != 0)
						return -1;
				}
			}
		}

		/*
		 * 2. Register windows of a power-management coprocessor behind a
		 * mediated DART. Its firmware reaches the blocks it manages by
		 * DMA, and the device tree lists them as the node's own windows.
		 * A window the monitor protects is left out, so mapping it stays
		 * refused, instead of failing the inventory.
		 */
		if (fdt_node_check_compatible(fdt, node, "apple,pmp") == 0 &&
		    gl2_dt_node_enabled(fdt, node) &&
		    gl2_dt_node_targets_mediated_dart(pt, fdt, node)) {
			uint64_t pa = 0ULL, sz = 0ULL;

			for (int idx = 0; gl2_dt_read_reg_idx(fdt, node, idx, &pa, &sz); idx++) {
				if (sz == 0ULL)
					continue;
				if (pa > UINT64_MAX - (sz - 1ULL))
					return -1;
				uint64_t end = pa + (sz - 1ULL);

				if (end > UINT64_MAX - GL2_PT_PAGE_SIZE)
					return -1;
				uint64_t pstart = pa & ~GL2_PT_PAGE_MASK;
				uint64_t pend = (end & ~GL2_PT_PAGE_MASK) + GL2_PT_PAGE_SIZE;

				if (!gl2_dt_leaf_mmio_addable(pt, pstart, pend - pstart)) {
					printf("gl2_ptmon: coprocessor window 0x%lx+0x%lx is protected, not a DMA target\n",
					       (unsigned long)pstart,
					       (unsigned long)(pend - pstart));
					continue;
				}
				if (gl2_pt_dma_leaf_mmio_add(pt, pstart, pend - pstart) != 0)
					return -1;
			}
		}

		/* 3. apple,dapf-ranges on mediated DARTs or their consumer devices */
		int dlen = 0;
		const fdt32_t *dapf = fdt_getprop(fdt, node, "apple,dapf-ranges", &dlen);

		bool dapf_med = dapf && dlen > 0 && (dlen % 16) == 0 &&
				(gl2_dt_is_mediated_dart_node(pt, fdt, node) ||
				 gl2_dt_node_targets_mediated_dart(pt, fdt, node));
		int dapf_usb_idx = -1;

		if (dapf && dlen > 0 && (dlen % 16) == 0 && !dapf_med) {
			dapf_usb_idx = gl2_dt_find_defer_usb_dart_node(pt, fdt, node);
			if (dapf_usb_idx < 0)
				dapf_usb_idx = gl2_dt_node_targets_defer_usb_dart(pt, fdt, node);
		}
		if (dapf_med || dapf_usb_idx >= 0) {
			int num = dlen / 16;
			int clen = 0;
			const fdt32_t *ctrl = fdt_getprop(fdt, node, "apple,dapf-ctrl", &clen);

			if (!ctrl || clen != num * 4)
				ctrl = NULL;
			for (int i = 0; i < num; i++) {
				uint64_t start = gl2_dt_read_cells(dapf + i * 4, 2);
				uint64_t end = gl2_dt_read_cells(dapf + i * 4 + 2, 2);

				if (end < start || end > UINT64_MAX - GL2_PT_PAGE_SIZE)
					continue;
				if (ctrl ? (fdt32_to_cpu(ctrl[i]) != GL2_DT_ISP_DAPF_CTRL_MMIO)
					 : (start == 0ULL))
					continue;
				uint64_t pstart = start & ~GL2_PT_PAGE_MASK;
				uint64_t pend = (end & ~GL2_PT_PAGE_MASK) + GL2_PT_PAGE_SIZE;
				int lrc = dapf_med ?
					  gl2_pt_dma_leaf_mmio_add(pt, pstart, pend - pstart) :
					  gl2_dt_defer_leaf_add(pt, pstart, pend - pstart,
								(uint32_t)dapf_usb_idx);

				if (lrc != 0)
					return -1;
			}
		}
	}
	return 0;
}

static bool gl2_dt_node_enabled(const void *fdt, int node)
{
	int len = 0;
	const char *status = fdt_getprop(fdt, node, "status", &len);

	if (!status)
		return len == -FDT_ERR_NOTFOUND;
	return (len == 5 && memcmp(status, "okay", 5) == 0) ||
	       (len == 3 && memcmp(status, "ok", 3) == 0);
}

static bool gl2_dt_has_probeable_sibling_dart(const void *fdt, int skip_node,
					      uint64_t pa, uint64_t size)
{
	int node = -1;
	int depth = 0;

	while ((node = fdt_next_node(fdt, node, &depth)) >= 0) {
		uint16_t kind = 0U, flags = 0U;
		bool unmed = false, smmu = false;
		uint64_t npa = 0ULL, nsz = 0ULL;

		if (node == skip_node)
			continue;
		if (!gl2_dt_classify_node(fdt, node, &kind, &flags, &unmed, &smmu) ||
		    kind != GL2_PT_DMA_MMIO_KIND_DART)
			continue;
		if (!gl2_dt_read_reg0(fdt, node, &npa, &nsz) || npa != pa || nsz != size)
			continue;
		int plen = 0;
		bool has_pd = fdt_getprop(fdt, node, "power-domains", &plen) && plen > 0;

		if (gl2_dt_node_enabled(fdt, node) || has_pd)
			return true;
	}
	return false;
}

static const char *gl2_dt_uat_mmio_err_str(int rc)
{
	switch (rc) {
	case -2:
		return "allowlist full";
	case -3:
		return "overlaps RAM or monitor memory";
	case -4:
		return "overlaps inventoried IOMMU register range";
	case -5:
		return "unaligned address or size";
	default:
		return "invalid or overflow";
	}
}

int gl2_pt_dma_inventory_from_fdt(struct gl2_pt_state *pt, const void *fdt,
				  gl2_pt_dart_probe_fn probe_fn,
				  void *opaque, size_t *total_out,
				  size_t *unmediated_out)
{
	if (!pt || !fdt || fdt_check_header(fdt) != 0)
		return -1;

	int usb_nodes[GL2_PT_MAX_DMA_MMIO] = { 0 };
	size_t total = 0, unmed = 0;
	int sep_snode = -1;
	uint64_t sep_mbox_pa = 0ULL;
	bool sep_has_pd = false;

	for (int snode = fdt_next_node(fdt, -1, NULL);
	     snode >= 0;
	     snode = fdt_next_node(fdt, snode, NULL)) {
		if (fdt_node_check_compatible(fdt, snode, "apple,sep") != 0)
			continue;
		int mlen = 0;
		const fdt32_t *mboxes = fdt_getprop(fdt, snode, "mboxes", &mlen);

		if (!mboxes || mlen < 4)
			continue;
		int mnode = fdt_node_offset_by_phandle(fdt, fdt32_to_cpu(mboxes[0]));
		uint64_t mpa = 0ULL, msz = 0ULL;

		if (mnode < 0 || !gl2_dt_node_enabled(fdt, mnode) ||
		    fdt_node_check_compatible(fdt, mnode, "apple,asc-mailbox-v4") != 0 ||
		    !gl2_dt_read_reg0(fdt, mnode, &mpa, &msz) ||
		    msz != GL2_PT_PAGE_SIZE || (mpa & GL2_PT_PAGE_MASK) != 0ULL)
			continue;

		sep_snode = snode;
		sep_mbox_pa = mpa;
		int splen = 0;

		sep_has_pd = gl2_dt_node_enabled(fdt, snode) ||
			     (fdt_getprop(fdt, snode, "power-domains", &splen) && splen > 0);
		int ilen = 0;
		const fdt32_t *iommus = fdt_getprop(fdt, snode, "iommus", &ilen);

		if (iommus && ilen >= 8) {
			int dnode = fdt_node_offset_by_phandle(fdt, fdt32_to_cpu(iommus[0]));
			uint64_t dpa = 0ULL, dsz = 0ULL;

			if (dnode >= 0 && gl2_dt_read_reg0(fdt, dnode, &dpa, &dsz))
				pt->dma.sep_dart_pa = dpa;
		}
		break;
	}

	int node = -1;
	int depth = 0;

	while ((node = fdt_next_node(fdt, node, &depth)) >= 0) {
		uint16_t kind = 0U, flags = 0U;
		bool unmediated = false;
		bool is_smmu = false;
		bool ro_only = false;
		bool probed = false;
		bool defer_usb = false;
		int usb_node = 0;
		uint8_t reason = (uint8_t)GL2_DMA_INV_REASON_MEDIATED;

		if (!gl2_dt_classify_node(fdt, node, &kind, &flags, &unmediated, &is_smmu))
			continue;
		if (unmediated)
			reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_COMPAT;

		uint64_t pa = 0ULL, size = 0ULL;
		uint64_t nvmmu_status_pa = 0ULL;

		if (kind == GL2_PT_DMA_MMIO_KIND_NVMMU) {
			uint64_t base_pa = 0ULL, base_sz = 0ULL;
			uint64_t st_pa = 0ULL, st_sz = 0ULL;

			if (!gl2_dt_read_reg_byname(fdt, node, "nvmmu", &base_pa, &base_sz) &&
			    !gl2_dt_read_reg_byname(fdt, node, "nvme", &base_pa, &base_sz) &&
			    !gl2_dt_read_reg0(fdt, node, &base_pa, &base_sz))
				return -1;
			if ((gl2_dt_read_reg_byname(fdt, node, "nvme", &st_pa, &st_sz) ||
			     gl2_dt_read_reg0(fdt, node, &st_pa, &st_sz)) &&
			    st_sz >= GL2_PT_PAGE_SIZE && (st_pa & GL2_PT_PAGE_MASK) == 0ULL)
				nvmmu_status_pa = st_pa;

			const uint64_t nvmmu_off = 0x28000ULL;

			if (!unmediated &&
			    (base_sz < nvmmu_off + GL2_PT_PAGE_SIZE ||
			     (base_pa & GL2_PT_PAGE_MASK) != 0ULL ||
			     base_pa > UINT64_MAX - (nvmmu_off + GL2_PT_PAGE_SIZE - 1ULL))) {
				unmediated = true;
				reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_GEOMETRY;
			}
			if (unmediated) {
				pa = base_pa;
				size = (base_sz != 0ULL) ? base_sz : GL2_PT_PAGE_SIZE;
			} else {
				pa = base_pa + nvmmu_off;
				size = GL2_PT_PAGE_SIZE;
			}
		} else {
			/* Fail closed if a DART/SART node has an untranslatable reg[0]. */
			if (!gl2_dt_read_reg0(fdt, node, &pa, &size))
				return -1;
		}

		if (is_smmu && size >= GL2_PT_PAGE_SIZE &&
		    (pa & GL2_PT_PAGE_MASK) == 0ULL && (size & GL2_PT_PAGE_MASK) == 0ULL) {
			int slen = 0;
			const char *st = fdt_getprop(fdt, node, "status", &slen);

			if (st && slen > 0 && st[slen - 1] == '\0' && strcmp(st, "disabled") == 0) {
				ro_only = true;
				unmediated = false;
				reason = (uint8_t)GL2_DMA_INV_REASON_RO_SEALED;
			}
		}

		if (!unmediated &&
		    (size < GL2_PT_PAGE_SIZE || (pa & GL2_PT_PAGE_MASK) != 0ULL ||
		     (size & GL2_PT_PAGE_MASK) != 0ULL)) {
			unmediated = true;
			reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_GEOMETRY;
		}

		if (kind == GL2_PT_DMA_MMIO_KIND_DART && !unmediated && !ro_only) {
			uint32_t ph = fdt_get_phandle(fdt, node);
			int dart_par = fdt_parent_offset(fdt, node);

			usb_node = gl2_dt_dart_usb_consumer_ex(fdt, node, ph, NULL);
			if (fdt_getprop(fdt, node, "apple,bypass-sids", NULL) ||
			    fdt_getprop(fdt, node, "apple,bypass-handoff-streams", NULL) ||
			    fdt_getprop(fdt, node, "apple,retain-translation", NULL) ||
			    fdt_getprop(fdt, node, "apple,managed-sids", NULL) ||
			    fdt_getprop(fdt, node, "apple,clock-protection", NULL)) {
				unmediated = true;
				reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_DT_PROP;
			} else if ((dart_par > 0 &&
				    gl2_dt_node_is_exempt_consumer_self(fdt, dart_par)) ||
				   gl2_dt_dart_has_exempt_consumer(fdt, ph)) {
				unmediated = true;
				reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_CONSUMER;
			} else {
				bool is_disabled = !gl2_dt_node_enabled(fdt, node);
				int pd_len = 0;
				bool has_pd = (fdt_getprop(fdt, node, "power-domains", &pd_len) &&
					       pd_len > 0) ||
					      (pt->dma.sep_dart_pa != 0ULL &&
					       pa == pt->dma.sep_dart_pa && sep_has_pd);

				if (is_disabled && !has_pd) {
					/*
					 * Disabled node with no power-domains gives the loader no
					 * evidence the block is clocked or any PMGR domain to
					 * inspect/enable. Do not touch its registers (reading an
					 * unclocked port DART can assert a sticky SError). If the
					 * tree also carries an enabled or power-domain-bearing node
					 * for the exact same reg[0], defer to that node instead of
					 * raising a mediated-vs-unmediated duplicate conflict.
					 */
					if (gl2_dt_has_probeable_sibling_dart(fdt, node, pa, size))
						continue;
					unmediated = true;
					reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_POWER_FAIL;
				} else if (probe_fn) {
					enum gl2_pt_dart_probe_result pr =
						probe_fn(fdt, node, pa, size, flags, usb_node != 0,
							 opaque);

					switch (pr) {
					case GL2_DART_PROBE_MEDIATED:
						probed = true;
						reason = (uint8_t)GL2_DMA_INV_REASON_MEDIATED;
						break;
					case GL2_DART_PROBE_MEDIATED_QUIESCED:
						probed = true;
						reason = (uint8_t)GL2_DMA_INV_REASON_MEDIATED_QUIESCED;
						break;
					case GL2_DART_PROBE_DEFER_USB_IDLE:
					case GL2_DART_PROBE_DEFER_USB_GATED:
						probed = pr == GL2_DART_PROBE_DEFER_USB_IDLE;
						unmediated = true;
						defer_usb = true;
						/* No failure or live translation to report. */
						reason = (uint8_t)GL2_DMA_INV_REASON_MEDIATED;
						break;
					case GL2_DART_PROBE_DEFER_USB:
						unmediated = true;
						defer_usb = true;
						reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB;
						break;
					case GL2_DART_PROBE_UNMEDIATED_LOCKED:
						unmediated = true;
						reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LOCKED;
						break;
					case GL2_DART_PROBE_UNMEDIATED_LIVE:
						unmediated = true;
						reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_LIVE_USB;
						break;
					case GL2_DART_PROBE_UNMEDIATED_POWER_FAIL:
						unmediated = true;
						reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_POWER_FAIL;
						break;
					case GL2_DART_PROBE_UNMEDIATED_FAULT:
					default:
						unmediated = true;
						reason = (uint8_t)GL2_DMA_INV_REASON_UNMED_FAULT;
						break;
					}
				}
			}
		}

		uint32_t before = pt->dma.mmio_count;

		if (gl2_pt_dma_inventory_add(pt, pa, size, kind, flags, unmediated) != 0)
			return -1;
		if (pt->dma.mmio_count > before) {
			usb_nodes[before] = usb_node;
			pt->dma.mmio[before].reason = reason;
			if (ro_only)
				pt->dma.mmio[before].state |= GL2_DMA_MMIO_S_RO_ONLY;
			if (probed)
				pt->dma.mmio[before].state |= GL2_DMA_MMIO_S_PROBED;
			if (defer_usb)
				pt->dma.mmio[before].state |= GL2_DMA_MMIO_S_DEFER_USB;
			if (kind == GL2_PT_DMA_MMIO_KIND_DART && !ro_only &&
			    (!unmediated || defer_usb)) {
				gl2_dt_record_dart_tunables(pt, fdt, node, before,
							    "apple,tunable");
				gl2_dt_record_dart_tunables(pt, fdt, node, before,
							    "apple,resume-tunable");
				gl2_dt_record_dart_sleep_list(pt, fdt, node, before,
							      "apple,sleep-prepare", false);
				gl2_dt_record_dart_sleep_list(pt, fdt, node, before,
							      "apple,sleep-restore", true);
				gl2_dt_record_dart_sleep_list(pt, fdt, node, before,
							      "apple,sleep-restore-late", true);
				if (gl2_dt_record_dart_pd_psregs(pt, fdt, node, before) != 0)
					return -1;
			} else if (kind == GL2_PT_DMA_MMIO_KIND_NVMMU && !unmediated &&
				   nvmmu_status_pa != 0ULL) {
				if (gl2_pt_dma_nvmmu_status_add(pt, pa, nvmmu_status_pa) != 0)
					return -1;
				for (int anc = node; anc >= 0; anc = fdt_parent_offset(fdt, anc)) {
					if (fdt_getprop(fdt, anc, "dma-coherent", NULL) != NULL) {
						gl2_pt_dma_nvmmu_set_coherent(pt, pa);
						break;
					}
					if (anc == 0)
						break;
				}
			}
			total++;
			if (unmediated)
				unmed++;
		} else {
			/* Duplicate entry: fail closed if RO_ONLY disagrees. */
			for (uint32_t i = 0; i < before; i++) {
				const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

				if (r->pa_base == pa && r->size == size && r->kind == kind) {
					bool r_ro = (r->state & GL2_DMA_MMIO_S_RO_ONLY) != 0U;

					if (r_ro != ro_only)
						return -1;
					break;
				}
			}
		}
	}

	/* Linux cannot share a DMA domain between mediated and unmediated
	 * banks. Keep the whole USB fabric group out if one failed at install.
	 * Otherwise give its conditional leaves a single owner at ADOPT.
	 */
	for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
		struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (!usb_nodes[i] || !gl2_usb_pd_tracked(&pt->dma.usb_pd[i]))
			continue;
		uint32_t first = i;

		for (uint32_t j = 0; j < pt->dma.mmio_count; j++) {
			const struct gl2_pt_dma_mmio_range *other = &pt->dma.mmio[j];

			if (usb_nodes[j] != usb_nodes[i])
				continue;
			if (!(other->state & GL2_DMA_MMIO_S_DEFER_USB) &&
			    (other->state & GL2_DMA_MMIO_S_UNMEDIATED)) {
				r->state &= ~GL2_DMA_MMIO_S_DEFER_USB;
				r->reason = other->reason;
				break;
			}
			if (j < first && gl2_usb_pd_tracked(&pt->dma.usb_pd[j]))
				first = j;
		}
		if (r->state & GL2_DMA_MMIO_S_DEFER_USB)
			pt->dma.usb_group[i] = (uint8_t)(first + 1U);
	}

	/*
	 * Register pre-discovered SEP ASC mailbox (apple,sep mboxes -> enabled
	 * apple,asc-mailbox-v4) for GL2_PT_OP_SEP_MBOX_SEND TX mediation and
	 * seal any adjacent, page-aligned disjoint apple,sep wrapper MMIO
	 * slices read-only.
	 */
	if (sep_snode >= 0 && sep_mbox_pa != 0ULL) {
		uint64_t mpa = sep_mbox_pa;
		uint64_t msz = GL2_PT_PAGE_SIZE;
		uint32_t mb_idx = pt->dma.mmio_count;

		if (gl2_pt_dma_inventory_add(pt, mpa, msz,
					     GL2_PT_DMA_MMIO_KIND_SEP_MBOX,
					     0U, false) != 0)
			return -1;
		if (pt->dma.mmio_count > mb_idx) {
			pt->dma.mmio[mb_idx].reason =
				(uint8_t)GL2_DMA_INV_REASON_SEP_MBOX;
			total++;
		}
		pt->dma.sep_mbox_pa = mpa;
		pt->dma.sep_flags |= GL2_SEP_F_MBOX_PRESENT;

		uint64_t spa = 0ULL, ssz = 0ULL;

		if (gl2_dt_read_reg0(fdt, sep_snode, &spa, &ssz) && ssz != 0ULL &&
		    (spa & GL2_PT_PAGE_MASK) == 0ULL &&
		    (ssz & GL2_PT_PAGE_MASK) == 0ULL &&
		    spa <= UINT64_MAX - ssz) {
			uint64_t send = spa + ssz;
			uint64_t mend = mpa + msz;
			struct {
				uint64_t base;
				uint64_t size;
			} ro_slices[2] = { { 0ULL, 0ULL }, { 0ULL, 0ULL } };
			size_t n_ro = 0U;

			if (send <= mpa || spa >= mend) {
				ro_slices[n_ro].base = spa;
				ro_slices[n_ro].size = ssz;
				n_ro++;
			} else if (spa <= mpa && send >= mend) {
				if (mpa > spa) {
					ro_slices[n_ro].base = spa;
					ro_slices[n_ro].size = mpa - spa;
					n_ro++;
				}
				if (send > mend) {
					ro_slices[n_ro].base = mend;
					ro_slices[n_ro].size = send - mend;
					n_ro++;
				}
			}
			for (size_t k = 0U; k < n_ro; k++) {
				uint32_t ridx = pt->dma.mmio_count;

				if (gl2_pt_dma_inventory_add(pt, ro_slices[k].base,
							     ro_slices[k].size,
							     GL2_PT_DMA_MMIO_KIND_SEP_MBOX,
							     0U, false) != 0)
					return -1;
				if (pt->dma.mmio_count > ridx) {
					pt->dma.mmio[ridx].state |= GL2_DMA_MMIO_S_RO_ONLY;
					pt->dma.mmio[ridx].reason =
						(uint8_t)GL2_DMA_INV_REASON_RO_SEALED;
					total++;
				}
			}
		}
	}

	if (gl2_dt_collect_leaf_mmio(pt, fdt) != 0)
		return -1;

	/*
	 * Collect populated GPU UAT reserved-memory address ranges, OAS width,
	 * optional secondary L1 root index, and allowed GPU MMIO address ranges
	 * from enabled apple,agx-* nodes before sealing the inventory.
	 */
	for (int node = fdt_next_node(fdt, -1, NULL);
	     node >= 0;
	     node = fdt_next_node(fdt, node, NULL)) {
		int clen = 0;
		const char *compat = fdt_getprop(fdt, node, "compatible", &clen);
		bool is_agx = false;

		if (!compat || clen <= 0)
			continue;
		for (int off = 0; off < clen; ) {
			const char *s = compat + off;
			size_t slen = strnlen(s, (size_t)(clen - off));

			if (gl2_dt_starts_with(s, "apple,agx-")) {
				is_agx = true;
				break;
			}
			off += (int)slen + 1;
		}
		if (!is_agx)
			continue;
		const char *status = fdt_getprop(fdt, node, "status", NULL);

		if (status && strcmp(status, "okay") != 0 && strcmp(status, "ok") != 0)
			continue;
		const char *gname = fdt_get_name(fdt, node, NULL);

		if (!gname)
			gname = "gpu";

		int olen = 0;
		const fdt32_t *op = fdt_getprop(fdt, node, "apple,uat-oas", &olen);

		if (!op) {
			printf("gl2_ptmon: GPU node '%s' missing apple,uat-oas; marking GPU UAT unmediated\n",
			       gname);
			pt->dma.uat.unmediated = 1U;
			pt->dma.uat.unmed_reason = GL2_DMA_INV_REASON_UNMED_MISSING_OAS;
			pt->dma.uat.inv_count = 0U;
			pt->dma.uat.inv_oas_bits = 0U;
			pt->dma.uat.mmio_count = 0U;
			pt->dma.uat.fw_mem_count = 0U;
			continue;
		}
		if (olen != 4) {
			printf("gl2_ptmon: GPU node '%s' invalid apple,uat-oas length %d\n",
			       gname, olen);
			return -1;
		}
		uint32_t ov = fdt32_to_cpu(*op);

		if (ov < 36U || ov > 48U) {
			printf("gl2_ptmon: GPU node '%s' invalid apple,uat-oas value %u\n",
			       gname, ov);
			return -1;
		}
		if (gl2_pt_dma_uat_set_oas(pt, (uint8_t)ov) != 0) {
			printf("gl2_ptmon: GPU node '%s' conflicting apple,uat-oas %u\n",
			       gname, ov);
			return -1;
		}

		uint8_t want_sec_root = 0U;
		int slen_p = 0;
		const fdt32_t *sp = fdt_getprop(fdt, node, "apple,uat-secondary-root-offset",
						&slen_p);

		if (sp) {
			if (slen_p != 4) {
				printf("gl2_ptmon: GPU node '%s' invalid apple,uat-secondary-root-offset length %d\n",
				       gname, slen_p);
				return -1;
			}
			uint32_t soff = fdt32_to_cpu(*sp);

			if (soff == 0U || (soff & GL2_PT_PAGE_MASK) != 0U ||
			    (soff >> GL2_PT_PAGE_SHIFT) >= 64U) {
				printf("gl2_ptmon: GPU node '%s' invalid apple,uat-secondary-root-offset 0x%x\n",
				       gname, soff);
				return -1;
			}
			want_sec_root = (uint8_t)(soff >> GL2_PT_PAGE_SHIFT);
		}

		/* Allowlist GPU node's own reg address ranges (aligning sub-page reg outward) */
		for (int ri = 0; ; ri++) {
			uint64_t rpa = 0ULL, rsz = 0ULL;

			if (!gl2_dt_read_reg_idx(fdt, node, ri, &rpa, &rsz))
				break;
			if (rsz == 0ULL)
				continue;
			uint64_t pstart = rpa & ~GL2_PT_PAGE_MASK;
			uint64_t last = (rpa > UINT64_MAX - (rsz - 1ULL)) ?
					UINT64_MAX : (rpa + (rsz - 1ULL));
			if (last > UINT64_MAX - GL2_PT_PAGE_SIZE) {
				printf("gl2_ptmon: GPU node '%s' reg[%d] 0x%lx+0x%lx refused: overflow\n",
				       gname, ri, (unsigned long)rpa, (unsigned long)rsz);
				return -1;
			}
			uint64_t pend = (last + GL2_PT_PAGE_SIZE) & ~GL2_PT_PAGE_MASK;
			int mrc = gl2_pt_dma_uat_mmio_add(pt, pstart, pend - pstart);

			if (mrc != 0) {
				printf("gl2_ptmon: GPU node '%s' reg[%d] 0x%lx+0x%lx refused: %s\n",
				       gname, ri, (unsigned long)rpa, (unsigned long)rsz,
				       gl2_dt_uat_mmio_err_str(mrc));
				return -1;
			}
		}

		/*
		 * Allowlist CPU physical MMIO address ranges from apple,fw-mmio-ranges
		 * (address/size pairs using parent cell sizes; not translated through
		 * narrow parent bus ranges). Refuse any overlap loudly at seal time.
		 */
		int flen = 0;
		const fdt32_t *fp = fdt_getprop(fdt, node, "apple,fw-mmio-ranges", &flen);

		if (fp && flen > 0) {
			int parent = fdt_parent_offset(fdt, node);
			int ac = (parent >= 0) ? fdt_address_cells(fdt, parent) : -1;
			int sc = (parent >= 0) ? fdt_size_cells(fdt, parent) : -1;
			int entry_cells = ac + sc;

			if (ac < 1 || ac > 2 || sc < 1 || sc > 2 ||
			    (flen % (entry_cells * 4)) != 0) {
				printf("gl2_ptmon: GPU node '%s' malformed apple,fw-mmio-ranges (len=%d ac=%d sc=%d)\n",
				       gname, flen, ac, sc);
				return -1;
			}
			int nent = flen / (entry_cells * 4);

			for (int fi = 0; fi < nent; fi++) {
				const fdt32_t *fe = fp + fi * entry_cells;
				uint64_t fpa = gl2_dt_read_cells(fe, ac);
				uint64_t fsz = gl2_dt_read_cells(fe + ac, sc);

				if (fsz == 0ULL)
					continue;
				int mrc = gl2_pt_dma_uat_mmio_add(pt, fpa, fsz);

				if (mrc != 0) {
					printf("gl2_ptmon: GPU node '%s' apple,fw-mmio-ranges[%d] 0x%lx+0x%lx refused: %s\n",
					       gname, fi, (unsigned long)fpa, (unsigned long)fsz,
					       gl2_dt_uat_mmio_err_str(mrc));
					return -1;
				}
			}
		}

		/* Allowlist any /reserved-memory apple,asc-mmio targeting this GPU */
		uint32_t gpu_ph = fdt_get_phandle(fdt, node);

		if (gpu_ph != 0U) {
			for (int rn = fdt_next_node(fdt, -1, NULL);
			     rn >= 0;
			     rn = fdt_next_node(fdt, rn, NULL)) {
				if (fdt_node_check_compatible(fdt, rn, "apple,asc-mmio") != 0)
					continue;
				int alen = 0;
				const uint8_t *ia = fdt_getprop(fdt, rn, "iommu-addresses", &alen);
				uint64_t apa = 0ULL, asz = 0ULL;

				if (!ia || alen < 20 || (alen % 20) != 0 ||
				    !gl2_dt_read_reg0(fdt, rn, &apa, &asz) || asz == 0ULL)
					continue;
				for (int off = 0; off < alen; off += 20) {
					fdt32_t raw_ph;

					memcpy(&raw_ph, ia + off, sizeof(raw_ph));
					if (fdt32_to_cpu(raw_ph) == gpu_ph) {
						int mrc = gl2_pt_dma_uat_mmio_add(pt, apa, asz);

						if (mrc != 0) {
							printf("gl2_ptmon: GPU node '%s' apple,asc-mmio 0x%lx+0x%lx refused: %s\n",
							       gname, (unsigned long)apa, (unsigned long)asz,
							       gl2_dt_uat_mmio_err_str(mrc));
							return -1;
						}
						break;
					}
				}
			}
		}

		int mlen = 0;
		const fdt32_t *mregs = fdt_getprop(fdt, node, "memory-region", &mlen);

		if (!mregs || mlen <= 0 || (mlen & 3) != 0)
			continue;
		int nph = mlen / 4;
		static const struct {
			const char *name;
			uint8_t role;
		} uat_names[] = {
			{ "ttbs", GL2_PT_UAT_ROLE_TTBAT },
			{ "pagetables", GL2_PT_UAT_ROLE_FW_ROOT },
			{ "l2-pagetables", GL2_PT_UAT_ROLE_RES_TABLE },
			{ "shared-l2", GL2_PT_UAT_ROLE_RES_TABLE },
			{ "pagetables-l2", GL2_PT_UAT_ROLE_RES_TABLE },
		};

		uint64_t uat_tbl_mask = 0ULL;

		for (size_t k = 0; k < sizeof(uat_names) / sizeof(uat_names[0]); k++) {
			int idx = gl2_dt_find_string_idx(fdt, node, "memory-region-names",
							 uat_names[k].name);
			uint64_t rpa = 0, rsz = 0;

			if (idx < 0 || idx >= nph)
				continue;
			if (idx < 64)
				uat_tbl_mask |= (1ULL << (unsigned)idx);
			int tgt = fdt_node_offset_by_phandle(fdt, fdt32_to_cpu(mregs[idx]));

			if (tgt < 0)
				continue;
			const char *tstat = fdt_getprop(fdt, tgt, "status", NULL);

			if (tstat && strcmp(tstat, "okay") != 0 && strcmp(tstat, "ok") != 0)
				continue;
			if (!gl2_dt_read_reg0(fdt, tgt, &rpa, &rsz) || rsz == 0ULL)
				continue;
			if (rpa < pt->boot.ram_base ||
			    (rpa - pt->boot.ram_base) >= pt->boot.ram_size ||
			    (rpa & GL2_PT_PAGE_MASK) != 0ULL ||
			    (rsz & GL2_PT_PAGE_MASK) != 0ULL)
				continue;
			uint8_t sroot = 0U;

			if (uat_names[k].role == GL2_PT_UAT_ROLE_FW_ROOT &&
			    want_sec_root != 0U &&
			    rsz >= ((uint64_t)want_sec_root + 1ULL) * GL2_PT_PAGE_SIZE)
				sroot = want_sec_root;
			if (gl2_pt_dma_uat_inventory_add_ex(pt, rpa, rsz,
							    uat_names[k].role, sroot) != 0)
				return -1;
		}

		/*
		 * Record every remaining enabled GPU memory-region inside RAM as
		 * never-protectable GPU firmware memory (derived strictly from DT;
		 * no chip lists).
		 */
		for (int mi = 0; mi < nph; mi++) {
			if (mi < 64 && (uat_tbl_mask & (1ULL << (unsigned)mi)))
				continue;
			int tgt = fdt_node_offset_by_phandle(fdt, fdt32_to_cpu(mregs[mi]));

			if (tgt < 0)
				continue;
			const char *tstat = fdt_getprop(fdt, tgt, "status", NULL);

			if (tstat && strcmp(tstat, "okay") != 0 && strcmp(tstat, "ok") != 0)
				continue;
			uint64_t rpa = 0ULL, rsz = 0ULL;

			if (!gl2_dt_read_reg0(fdt, tgt, &rpa, &rsz) || rsz == 0ULL)
				continue;
			if (rpa < pt->boot.ram_base ||
			    (rpa - pt->boot.ram_base) >= pt->boot.ram_size)
				continue;
			int frc = gl2_pt_dma_uat_fw_mem_add(pt, rpa, rsz);

			if (frc != 0) {
				printf("gl2_ptmon: GPU node '%s' memory-region[%d] 0x%lx+0x%lx refused: %s\n",
				       gname, mi, (unsigned long)rpa, (unsigned long)rsz,
				       gl2_dt_uat_mmio_err_str(frc));
				return -1;
			}
		}
	}

	pt->dma.inventory_sealed = 1U;
	if (total_out)
		*total_out = total;
	if (unmediated_out)
		*unmediated_out = unmed;
	return 0;
}
