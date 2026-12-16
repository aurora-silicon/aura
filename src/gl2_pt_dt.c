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
#include "gl2_ptmon_abi.h"
#include "gl2_pt_dt.h"
#include "libfdt/libfdt.h"

static bool gl2_dt_format_hex_name(char *buf, size_t cap,
				   const char *prefix, uint64_t val)
{
	static const char hex[] = "0123456789abcdef";
	size_t plen = 0;

	while (prefix[plen] != '\0')
		plen++;

	char digits[16];
	size_t ndigits = 0;

	do {
		digits[ndigits++] = hex[val & 0xFULL];
		val >>= 4;
	} while (val != 0);

	if (plen + ndigits + 1U > cap)
		return false;

	for (size_t i = 0; i < plen; i++)
		buf[i] = prefix[i];
	for (size_t i = 0; i < ndigits; i++)
		buf[plen + i] = digits[ndigits - 1U - i];
	buf[plen + ndigits] = '\0';
	return true;
}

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

int gl2_pt_publish_dt_tx(void *fdt, void *scratch, int fdt_bufsize,
			 uint64_t mon_pa, uint64_t aux_pa, uint64_t aux_size,
			 uint32_t mode, uint64_t *dt_mpidrs_out,
			 size_t max_cpus, size_t *n_dt_cpus_out)
{
	if (!fdt || !scratch || fdt_bufsize <= 0 ||
	    !dt_mpidrs_out || !n_dt_cpus_out || max_cpus == 0 ||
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

	if (!gl2_dt_format_hex_name(mon_name, sizeof(mon_name),
				    "aura-gl2-ftpm@", mon_pa))
		return -1;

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

	if (!gl2_dt_format_hex_name(aux_name, sizeof(aux_name),
				    regs_only ? "aurora-gl2-ptmon-ttbr0@"
					      : "aurora-gl2-ptmon-ft@",
				    aux_pa))
		return -1;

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

	if (fdt_setprop_string(scratch, pnode, "compatible", "aurora,gl2-ptmon-v1") ||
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
			fdt_delprop(scratch, cnode, "cpu-release-addr");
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
	}
	if (n_dt_cpus == 0)
		return -1;

	int chosen = fdt_path_offset(scratch, "/chosen");

	if (chosen >= 0) {
		fdt_delprop(scratch, chosen, "aurora,s2r-mailbox");
		if (fdt_setprop_string(scratch, chosen, "aurora,s2r-method",
				       "aurora,gl2-ptmon"))
			return -1;
	}

	if (fdt_pack(scratch) != 0)
		return -1;

	uint32_t new_total = fdt_totalsize(scratch);

	if (new_total == 0 || new_total > (uint32_t)fdt_bufsize)
		return -1;

	/* Commit atomically after the final failure point */
	memcpy(fdt, scratch, new_total);
	for (size_t i = 0; i < n_dt_cpus; i++)
		dt_mpidrs_out[i] = dt_mpidrs[i];
	*n_dt_cpus_out = n_dt_cpus;
	return 0;
}
