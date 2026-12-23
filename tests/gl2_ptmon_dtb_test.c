/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Host test that feeds compiled Linux device trees (.dtb) through Aura's
 * gl2_pt_dma_inventory_from_fdt() and then performs every DART and SART
 * REGISTER_MMIO claim that Linux's apple-dart and apple-sart drivers make for
 * enabled nodes in that tree.
 *
 * Usage:
 *   gl2-ptmon-dtb-test path/to/t8132-j713.dtb [path/to/t8103-j313.dtb ...]
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gl2_pt_core.h"
#include "gl2_pt_dma.h"
#include "gl2_pt_dt.h"
#include "gl2_ptmon_abi.h"
#include "libfdt/libfdt.h"

#define DTB_RAM_BASE	0x10000000000ULL /* Above Apple SoC MMIO windows */
#define DTB_RAM_PAGES	256ULL
#define DTB_RAM_SIZE	(DTB_RAM_PAGES << GL2_PT_PAGE_SHIFT)

static void dtb_tlbi_noop(void *opaque)
{
	(void)opaque;
}

static uint32_t dtb_mmio_read32(uint64_t mmio_va, uint64_t pa, void *opaque)
{
	const struct gl2_pt_state *pt = opaque;

	(void)mmio_va;
	if (pt) {
		for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
			const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];
			struct gl2_usb_pd policy = pt->dma.usb_pd[i];

			if (!gl2_usb_pd_tracked(&policy))
				continue;
			for (uint32_t k = 0; k < r->pd_count; k++)
				if (pa == pt->dma.pd_psregs[r->pd_start + k])
					return (policy.firmware & (1U << k)) ? 0x1000030f :
					       (policy.always_on & (1U << k)) ? 0x2ff :
					       pt->active ? 0x3ff : 0x300;
			if ((r->flags & GL2_PT_DART_MMIO_F_T8110) &&
			    pa >= r->pa_base && pa - r->pa_base < r->size) {
				assert(pt->active);
				switch (pa - r->pa_base) {
				case 0: return 14U << 24;
				case 4: return 1U << 16;
				case 8: return 0x202;
				case 12: return 4;
				}
			}
		}
	}
	return 0U;
}

static void dtb_mmio_write32(uint64_t mmio_va, uint64_t pa, uint32_t val, void *opaque)
{
	(void)mmio_va;
	(void)pa;
	(void)val;
	(void)opaque;
}

static const struct gl2_pt_host_ops DTB_HOST_OPS = {
	.tlbi_all = dtb_tlbi_noop,
	.tlbi_local = dtb_tlbi_noop,
	.mmio_read32 = dtb_mmio_read32,
	.mmio_write32 = dtb_mmio_write32,
};

static bool node_okay(const void *fdt, int node)
{
	const char *st = fdt_getprop(fdt, node, "status", NULL);

	return !st || strcmp(st, "okay") == 0 || strcmp(st, "ok") == 0;
}

static uint64_t read_cells(const fdt32_t *p, int ncells)
{
	uint64_t v = 0ULL;

	for (int i = 0; i < ncells; i++)
		v = (v << 32) | (uint64_t)fdt32_to_cpu(p[i]);
	return v;
}

static bool read_reg_idx_translated(const void *fdt, int node, int idx,
				    uint64_t *pa_out, uint64_t *sz_out)
{
	int parent = fdt_parent_offset(fdt, node);

	if (parent < 0)
		return false;
	int ac = fdt_address_cells(fdt, parent);
	int sc = fdt_size_cells(fdt, parent);

	if (ac < 1 || ac > 2 || sc < 1 || sc > 2)
		return false;

	int len = 0;
	const fdt32_t *reg = fdt_getprop(fdt, node, "reg", &len);
	int tuple = ac + sc;

	if (!reg || idx < 0 || (idx + 1) * tuple * 4 > len)
		return false;

	uint64_t addr = read_cells(reg + idx * tuple, ac);
	uint64_t size = read_cells(reg + idx * tuple + ac, sc);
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

		if (!ranges || rlen < 0)
			return false;
		if (rlen > 0) {
			int stride = ac + pac + sc;
			int nwords = rlen / 4;
			bool mapped = false;

			for (int i = 0; i + stride <= nwords; i += stride) {
				uint64_t cbase = read_cells(ranges + i, ac);
				uint64_t pbase = read_cells(ranges + i + ac, pac);
				uint64_t rsz = read_cells(ranges + i + ac + pac, sc);

				if (addr >= cbase && (addr - cbase) < rsz &&
				    size <= rsz - (addr - cbase)) {
					addr = pbase + (addr - cbase);
					mapped = true;
					break;
				}
			}
			if (!mapped)
				return false;
		}
		ac = pac;
		sc = psc;
		cur = gp;
	}
	*pa_out = addr;
	*sz_out = size;
	return true;
}

static bool read_reg0_translated(const void *fdt, int node,
				 uint64_t *pa_out, uint64_t *sz_out)
{
	return read_reg_idx_translated(fdt, node, 0, pa_out, sz_out);
}

/*
 * Mirror Linux's apple_dart_of_match[] + apple_dart_probe() claim flags
 * (drivers/iommu/apple-dart.c) and apple_sart_of_match[] (drivers/soc/apple/sart.c).
 */
struct linux_match {
	const char *compat;
	bool is_sart;
	uint64_t flags;
	bool gen3;
};

static const struct linux_match LINUX_MATCHES[] = {
	{ "apple,t8152-dart-gen3", false, 0ULL, true },
	{ "apple,t8152-avd-dart", false, 0ULL, true },
	{ "apple,t8152-ave-dart", false, 0ULL, true },
	{ "apple,t8152-jpeg-dart", false, 0ULL, true },
	{ "apple,t8152-apr-dart", false, 0ULL, true },
	{ "apple,t8152-ane-dart", false, 0ULL, true },
	{ "apple,t8152-scaler-dart", false, 0ULL, true },
	{ "apple,t8152-disp-isoc-dart", false, 0ULL, true },
	{ "apple,t8152-sep-dart", false, 0ULL, true },
	{ "apple,t8152-sio-dart", false, 0ULL, true },
	{ "apple,t8152-acio-dart", false, 0ULL, true },
	{ "apple,t8152-pciec-dart", false, 0ULL, true },
	{ "apple,t8103-dart", false, 0ULL, false },
	{ "apple,t8103-usb4-dart", false, GL2_PT_DART_MMIO_F_T8020_USB4, false },
	{ "apple,t8110-dart", false,
	  GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false },
	{ "apple,t8132-dart", false,
	  GL2_PT_DART_MMIO_F_T8110 | GL2_PT_DART_MMIO_F_DART2_FMT, false },
	{ "apple,t6000-dart", false, GL2_PT_DART_MMIO_F_DART2_FMT, false },
	{ "apple,t6050-sart", true, GL2_PT_SART_MMIO_F_V4, false },
	{ "apple,t8152-sart", true, GL2_PT_SART_MMIO_F_V4, false },
	{ "apple,t6000-sart", true, GL2_PT_SART_MMIO_F_V3, false },
	{ "apple,t8103-sart", true, GL2_PT_SART_MMIO_F_V2, false },
	{ "apple,t8015-sart", true, 0ULL, false },
};

static const struct linux_match *linux_of_match(const void *fdt, int node)
{
	int clen = 0;
	const char *compat = fdt_getprop(fdt, node, "compatible", &clen);

	if (!compat || clen <= 0 || compat[clen - 1] != '\0')
		return NULL;
	int pos = 0;

	/* __of_match_node prefers the earliest compatible string in the DT node */
	while (pos < clen) {
		const char *c = compat + pos;

		for (size_t i = 0; i < sizeof(LINUX_MATCHES) / sizeof(LINUX_MATCHES[0]); i++) {
			if (strcmp(c, LINUX_MATCHES[i].compat) == 0)
				return &LINUX_MATCHES[i];
		}
		pos += (int)strlen(c) + 1;
	}
	return NULL;
}

static bool str_ends_with(const char *s, const char *suf)
{
	size_t sl = strlen(s), fl = strlen(suf);

	return sl >= fl && strcmp(s + sl - fl, suf) == 0;
}

static bool has_compat(const void *fdt, int node, const char *want)
{
	return fdt_node_check_compatible(fdt, node, want) == 0;
}

static bool consumer_is_exempt(const void *fdt, int node)
{
	int clen = 0;
	const char *compat = fdt_getprop(fdt, node, "compatible", &clen);

	if (compat && clen > 0 && compat[clen - 1] == '\0') {
		int pos = 0;

		while (pos < clen) {
			const char *c = compat + pos;

			if (strcmp(c, "apple,display-subsystem") == 0 ||
			    strcmp(c, "apple,dcp") == 0 || strcmp(c, "apple,dcpext") == 0 ||
			    str_ends_with(c, "-dcp") || str_ends_with(c, "-dcpext") ||
			    strcmp(c, "apple,mtp") == 0 || str_ends_with(c, "-mtp"))
				return true;
			pos += (int)strlen(c) + 1;
		}
	}
	const char *h = fdt_getprop(fdt, node, "apple,rtkit-handoff", NULL);

	return h && (strcmp(h, "mtp-live-v1") == 0 || strcmp(h, "dcp-live-v1") == 0);
}

static bool dart_expected_exempt(const void *fdt, int node,
				 const struct linux_match *m, uint64_t size)
{
	if (m->gen3 || size < GL2_PT_PAGE_SIZE)
		return true;
	if (has_compat(fdt, node, "apple,t6000-display-dart") ||
	    has_compat(fdt, node, "apple,t6050-isp-dart") ||
	    has_compat(fdt, node, "apple,t8140-ane-dart") ||
	    has_compat(fdt, node, "apple,t8142-ane-dart") ||
	    has_compat(fdt, node, "apple,t8152-dart"))
		return true;
	if (fdt_getprop(fdt, node, "apple,bypass-sids", NULL) ||
	    fdt_getprop(fdt, node, "apple,bypass-handoff-streams", NULL) ||
	    fdt_getprop(fdt, node, "apple,retain-translation", NULL) ||
	    fdt_getprop(fdt, node, "apple,managed-sids", NULL) ||
	    fdt_getprop(fdt, node, "apple,clock-protection", NULL))
		return true;

	int dart_par = fdt_parent_offset(fdt, node);

	if (dart_par > 0 && consumer_is_exempt(fdt, dart_par))
		return true;

	uint32_t ph = fdt_get_phandle(fdt, node);

	if (ph == 0U || ph == UINT32_MAX)
		return false;
	int cnode = -1, depth = 0;

	while ((cnode = fdt_next_node(fdt, cnode, &depth)) >= 0) {
		int ilen = 0;
		const fdt32_t *iommus = fdt_getprop(fdt, cnode, "iommus", &ilen);

		if (!iommus || ilen < 4)
			continue;
		int par = fdt_parent_offset(fdt, cnode);

		if (!consumer_is_exempt(fdt, cnode) &&
		    !(par > 0 && consumer_is_exempt(fdt, par)))
			continue;
		int nwords = ilen / 4, i = 0;

		while (i < nwords) {
			uint32_t tph = fdt32_to_cpu(iommus[i++]);

			if (tph == ph)
				return true;
			int tgt = fdt_node_offset_by_phandle(fdt, tph);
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

static void *load_file(const char *path, size_t *sz_out)
{
	FILE *fp = fopen(path, "rb");

	if (!fp) {
		perror(path);
		return NULL;
	}
	if (fseek(fp, 0, SEEK_END) != 0) {
		fclose(fp);
		return NULL;
	}
	long len = ftell(fp);

	if (len <= 0 || fseek(fp, 0, SEEK_SET) != 0) {
		fclose(fp);
		return NULL;
	}
	void *buf = malloc((size_t)len);

	if (!buf || fread(buf, 1, (size_t)len, fp) != (size_t)len) {
		free(buf);
		fclose(fp);
		return NULL;
	}
	fclose(fp);
	*sz_out = (size_t)len;
	return buf;
}

static const char *reason_name(uint8_t reason)
{
	switch (reason) {
	case GL2_DMA_INV_REASON_MEDIATED:
		return "mediated";
	case GL2_DMA_INV_REASON_MEDIATED_QUIESCED:
		return "quiesced";
	case GL2_DMA_INV_REASON_UNMED_COMPAT:
		return "compat";
	case GL2_DMA_INV_REASON_UNMED_GEOMETRY:
		return "geometry";
	case GL2_DMA_INV_REASON_UNMED_DT_PROP:
		return "dt-prop";
	case GL2_DMA_INV_REASON_UNMED_CONSUMER:
		return "exempt-consumer";
	case GL2_DMA_INV_REASON_UNMED_LOCKED:
		return "hw-locked";
	case GL2_DMA_INV_REASON_UNMED_LIVE_USB:
		return "live-usb";
	case GL2_DMA_INV_REASON_UNMED_POWER_FAIL:
		return "power-fail";
	case GL2_DMA_INV_REASON_UNMED_FAULT:
		return "fault";
	case GL2_DMA_INV_REASON_UNMED_LOCKED_CLAIM:
		return "hw-locked-claim";
	case GL2_DMA_INV_REASON_RO_SEALED:
		return "ro-sealed";
	case GL2_DMA_INV_REASON_SEP_MBOX:
		return "sep-mbox";
	default:
		return "unknown";
	}
}

static const char *find_node_name_for_pa(const void *fdt, uint64_t want_pa,
					 bool *okay_out)
{
	int node = -1, depth = 0;

	while ((node = fdt_next_node(fdt, node, &depth)) >= 0) {
		uint64_t pa = 0, sz = 0;

		if (read_reg0_translated(fdt, node, &pa, &sz) && pa == want_pa) {
			if (okay_out)
				*okay_out = node_okay(fdt, node);
			return fdt_get_name(fdt, node, NULL);
		}
	}
	if (okay_out)
		*okay_out = false;
	return "<unknown>";
}

enum sim_mode {
	SIM_CLEAN = 0,
	SIM_LIVE,
	SIM_OFF_J713,
	SIM_USB_GATED,
};

struct sim_probe_ctx {
	enum sim_mode mode;
	uint64_t forced_unmed[32];
	size_t forced_cnt;
	uint64_t expected_quiesced[16];
	size_t expected_quiesced_cnt;
	size_t probed;
	int probed_411_nodes[4];
	size_t probed_411_cnt;
};

static bool dart_has_non_pmgr_pd(const void *fdt, int node)
{
	int len = 0;
	const fdt32_t *pd = fdt_getprop(fdt, node, "power-domains", &len);

	if (!pd)
		return false;
	if (len <= 0 || (len % 4) != 0)
		return true;
	int nwords = len / 4;

	for (int i = 0; i < nwords; i++) {
		int ps = fdt_node_offset_by_phandle(fdt, fdt32_to_cpu(pd[i]));
		int clen = 0;
		const fdt32_t *cells = (ps < 0) ? NULL :
				       fdt_getprop(fdt, ps, "#power-domain-cells", &clen);
		if (ps < 0 || (cells && (clen != 4 || fdt32_to_cpu(*cells) != 0U)) ||
		    !gl2_dt_is_pmgr_pwrstate(fdt, ps))
			return true;
	}
	return false;
}

static enum gl2_pt_dart_probe_result
sim_live_probe(const void *fdt, int node, uint64_t pa, uint64_t size,
	       uint32_t dart_flags, bool may_inherit_live, void *opaque)
{
	struct sim_probe_ctx *ctx = (struct sim_probe_ctx *)opaque;

	(void)size;
	(void)dart_flags;
	/* A disabled DART with no power-domains must never be probed. */
	{
		int slen = 0;
		const char *st = fdt_getprop(fdt, node, "status", &slen);
		bool enabled = !st ? (slen == -FDT_ERR_NOTFOUND) :
			       ((slen == 5 && memcmp(st, "okay", 5) == 0) ||
				(slen == 3 && memcmp(st, "ok", 3) == 0));
		int pd_len = 0;
		bool has_pd = fdt_getprop(fdt, node, "power-domains", &pd_len) && pd_len > 0;
		uint32_t dph = fdt_get_phandle(fdt, node);

		if (!has_pd && dph != 0U && dph != UINT32_MAX) {
			for (int sn = fdt_node_offset_by_compatible(fdt, -1, "apple,sep");
			     sn >= 0;
			     sn = fdt_node_offset_by_compatible(fdt, sn, "apple,sep")) {
				int ilen = 0;
				const fdt32_t *iom = fdt_getprop(fdt, sn, "iommus", &ilen);

				if (iom && ilen >= 8 && fdt32_to_cpu(iom[0]) == dph) {
					int splen = 0;
					has_pd = node_okay(fdt, sn) ||
						 (fdt_getprop(fdt, sn, "power-domains", &splen) &&
						  splen > 0);
					break;
				}
			}
		}

		assert(!(!enabled && !has_pd));
	}
	if (pa == 0x411000000ULL) {
		assert(ctx->probed_411_cnt <
		       sizeof(ctx->probed_411_nodes) / sizeof(ctx->probed_411_nodes[0]));
		ctx->probed_411_nodes[ctx->probed_411_cnt++] = node;
	}
	/* Mirror gl2_ftpm_loader.c: non-PMGR power-domains return POWER_FAIL. */
	if (dart_has_non_pmgr_pd(fdt, node)) {
		assert(ctx->forced_cnt < sizeof(ctx->forced_unmed) / sizeof(ctx->forced_unmed[0]));
		ctx->forced_unmed[ctx->forced_cnt++] = pa;
		return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
	}
	if (ctx->mode == SIM_USB_GATED) {
		uint64_t regs[GL2_PT_PROBE_MAX_PDS];
		struct gl2_usb_pd policy;

		if (may_inherit_live && gl2_dt_usb_fabric_psregs(fdt, node, regs, NULL, &policy))
			return GL2_DART_PROBE_DEFER_USB_GATED;
		return GL2_DART_PROBE_MEDIATED;
	}
	if (ctx->mode == SIM_CLEAN)
		return GL2_DART_PROBE_MEDIATED;
	if (ctx->mode == SIM_OFF_J713) {
		/*
		 * First-boot failing J713 DARTs:
		 *  - ANE (501800000, 501840000), ISP (48e8c0000, 48e8e0000),
		 *    AVE (4210a0000), SIO (3ad060000): off at install -> powered
		 *    on by loader -> stale state quiesced -> restored off.
		 *  - dwc3_{0,1}_dart_{0,1} (402f00000, 402f80000, 40af00000,
		 *    40af80000): may_inherit_live, hardware keeps all four as
		 *    unmediated live-usb (16 mediated / 24 unmediated total).
		 *  - aop_dart (390f00000): unlocked, quiesced (hardware shows mediated).
		 *  - pmp_dart (380300000): hardware-locked (hardware shows hw-locked).
		 *  - mtp_dart (394800000): exempt-consumer (must not reach here).
		 */
		assert(pa != 0x394800000ULL);
		switch (pa) {
		case 0x501800000ULL:
		case 0x501840000ULL:
		case 0x48e8c0000ULL:
		case 0x48e8e0000ULL:
		case 0x4210a0000ULL:
		case 0x3ad060000ULL:
		case 0x390f00000ULL:
			ctx->expected_quiesced[ctx->expected_quiesced_cnt++] = pa;
			return GL2_DART_PROBE_MEDIATED_QUIESCED;
		case 0x402f00000ULL:
		case 0x402f80000ULL:
		case 0x40af00000ULL:
		case 0x40af80000ULL:
			assert(may_inherit_live);
			return GL2_DART_PROBE_DEFER_USB;
		case 0x380300000ULL:
			ctx->forced_unmed[ctx->forced_cnt++] = pa;
			return GL2_DART_PROBE_UNMEDIATED_LOCKED;
		default:
			return GL2_DART_PROBE_MEDIATED;
		}
	}

	size_t idx = ctx->probed++;

	if (idx < 4U) {
		ctx->forced_unmed[ctx->forced_cnt++] = pa;
		if (idx == 0U)
			return GL2_DART_PROBE_UNMEDIATED_LOCKED;
		if (idx == 1U)
			return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
		if (idx == 2U)
			return GL2_DART_PROBE_UNMEDIATED_FAULT;
		return GL2_DART_PROBE_UNMEDIATED_LIVE;
	}
	if (idx == 4U) {
		ctx->expected_quiesced[ctx->expected_quiesced_cnt++] = pa;
		return GL2_DART_PROBE_MEDIATED_QUIESCED;
	}
	return GL2_DART_PROBE_MEDIATED;
}

static bool pa_in_list(uint64_t pa, const uint64_t *list, size_t cnt)
{
	for (size_t i = 0; i < cnt; i++) {
		if (list[i] == pa)
			return true;
	}
	return false;
}

static bool uat_mmio_covers(const struct gl2_pt_state *pt, uint64_t pa, uint64_t sz)
{
	uint64_t p0 = pa & ~GL2_PT_PAGE_MASK;
	uint64_t p1 = (pa + sz + GL2_PT_PAGE_MASK) & ~GL2_PT_PAGE_MASK;

	for (uint32_t i = 0; i < pt->dma.uat.mmio_count; i++) {
		uint64_t e0 = pt->dma.uat.mmio[i].pa_base;
		uint64_t e1 = e0 + pt->dma.uat.mmio[i].size;

		if (p0 >= e0 && p1 <= e1)
			return true;
	}
	return false;
}

static uint64_t dtb_read_cells_be(const fdt32_t *p, int n)
{
	uint64_t v = fdt32_to_cpu(p[0]);

	if (n == 2)
		v = (v << 32) | fdt32_to_cpu(p[1]);
	return v;
}

static int check_gpu_dt_ranges(const char *path, const void *fdt,
			       const struct gl2_pt_state *pt,
			       const struct gl2_pt_boot_info *boot,
			       bool is_j313, bool is_j713, bool is_j716c)
{
	int failures = 0;
	int gpu_node = -1;
	bool gpu_has_oas = false;

	for (int n = fdt_next_node(fdt, -1, NULL); n >= 0; n = fdt_next_node(fdt, n, NULL)) {
		int clen = 0;
		const char *compat = fdt_getprop(fdt, n, "compatible", &clen);
		bool is_agx = false;

		if (!compat || clen <= 0)
			continue;
		for (int off = 0; off < clen; ) {
			const char *s = compat + off;
			size_t slen = strnlen(s, (size_t)(clen - off));

			if (strncmp(s, "apple,agx-", 10) == 0) {
				is_agx = true;
				break;
			}
			off += (int)slen + 1;
		}
		if (!is_agx)
			continue;
		int flen = 0;
		const fdt32_t *fp = fdt_getprop(fdt, n, "apple,fw-mmio-ranges", &flen);

		if (fp && flen > 0) {
			int parent = fdt_parent_offset(fdt, n);
			int ac = (parent >= 0) ? fdt_address_cells(fdt, parent) : -1;
			int sc = (parent >= 0) ? fdt_size_cells(fdt, parent) : -1;
			int ec = ac + sc;

			if (ac < 1 || ac > 2 || sc < 1 || sc > 2 || (flen % (ec * 4)) != 0) {
				fprintf(stderr, "FAIL: %s: malformed apple,fw-mmio-ranges\n", path);
				return 1;
			}
			int nent = flen / (ec * 4);

			for (int i = 0; i < nent; i++) {
				uint64_t pa = dtb_read_cells_be(fp + i * ec, ac);
				uint64_t sz = dtb_read_cells_be(fp + i * ec + ac, sc);
				uint64_t p0 = pa & ~GL2_PT_PAGE_MASK;
				uint64_t p1 = (pa + sz + GL2_PT_PAGE_MASK) & ~GL2_PT_PAGE_MASK;

				if (sz == 0)
					continue;
				if (p0 < boot->ram_base + boot->ram_size && p1 > boot->ram_base) {
					fprintf(stderr, "FAIL: %s: apple,fw-mmio-ranges[%d] 0x%lx+0x%lx overlaps RAM\n",
						path, i, (unsigned long)pa, (unsigned long)sz);
					failures++;
				}
				for (uint32_t m = 0; m < pt->dma.mmio_count; m++) {
					uint64_t m0 = pt->dma.mmio[m].pa_base;
					uint64_t m1 = m0 + pt->dma.mmio[m].size;

					if (pt->dma.mmio[m].kind != GL2_PT_DMA_MMIO_KIND_NONE &&
					    p0 < m1 && p1 > m0) {
						fprintf(stderr, "FAIL: %s: apple,fw-mmio-ranges[%d] 0x%lx+0x%lx overlaps IOMMU 0x%lx+0x%lx\n",
							path, i, (unsigned long)pa, (unsigned long)sz,
							(unsigned long)m0, (unsigned long)(m1 - m0));
						failures++;
					}
				}
			}
		}
		if (fdt_getprop(fdt, n, "apple,uat-oas", NULL)) {
			gpu_node = n;
			gpu_has_oas = true;
		}
	}

	if (!(is_j313 || is_j713 || is_j716c) || !gpu_has_oas)
		return failures;

	/* Clone FDT, enable GPU node, and verify sealed allowlist covers all driver-table ranges */
	size_t fsz = fdt_totalsize(fdt) + 4096U;
	void *cfdt = malloc(fsz);

	assert(cfdt != NULL);
	assert(fdt_open_into(fdt, cfdt, (int)fsz) == 0);
	assert(fdt_setprop_string(cfdt, gpu_node, "status", "okay") == 0);
	assert(fdt_pack(cfdt) == 0);

	struct gl2_pt_state *gpt = calloc(1, sizeof(*gpt));
	struct sim_probe_ctx gctx;

	memset(&gctx, 0, sizeof(gctx));
	gctx.mode = SIM_CLEAN;
	assert(gpt != NULL);
	assert(gl2_pt_init_boot(gpt, boot) == GL2_PT_OK);
	gpt->host_ops = &DTB_HOST_OPS;
	if (gl2_pt_dma_inventory_from_fdt(gpt, cfdt, sim_live_probe, &gctx, NULL, NULL) != 0) {
		fprintf(stderr, "FAIL: %s: GPU-enabled gl2_pt_dma_inventory_from_fdt failed\n", path);
		free(gpt);
		free(cfdt);
		return failures + 1;
	}
	assert(gpt->dma.uat.unmediated == 0U);

	struct rng { uint64_t pa, sz; };
	static const struct rng j313_req[] = {
		{ 0x200000000ULL, 0xd6400ULL }, { 0x200004000ULL, 0x50000ULL },
		{ 0x204000000ULL, 0x20000ULL }, { 0x204d00000ULL, 0x1c000ULL },
		{ 0x204d61000ULL, 0x1000ULL },  { 0x204d80000ULL, 0x5000ULL },
		{ 0x204e10000ULL, 0x1000ULL },  { 0x20e100000ULL, 0x4000ULL },
		{ 0x23b104000ULL, 0x4000ULL },  { 0x23b2e8000ULL, 0x1000ULL },
		{ 0x23b738000ULL, 0x1000ULL },  { 0x23bc00000ULL, 0x1000ULL },
		{ 0x26b45c000ULL, 0x4000ULL },
	};
	static const struct rng j713_req[] = {
		{ 0x2201c4000ULL, 0x18000ULL }, { 0x2221c4000ULL, 0x18000ULL },
		{ 0x300000000ULL, 0x20000ULL }, { 0x300d04000ULL, 0x8000ULL },
		{ 0x300d60000ULL, 0x8000ULL },  { 0x300e1f800ULL, 0x4000ULL },
		{ 0x301000000ULL, 0x8000ULL },  { 0x380280000ULL, 0x8000ULL },
		{ 0x3803c0000ULL, 0x2000ULL },  { 0x3803d0000ULL, 0x1000ULL },
		{ 0x381014000ULL, 0x4000ULL },  { 0x38c840000ULL, 0x24000ULL },
		{ 0x50165c000ULL, 0x4000ULL },
	};
	static const struct rng j716c_req[] = {
		{ 0x280414000ULL, 0x4000ULL },   { 0x280468000ULL, 0x4000ULL },
		{ 0x284240000ULL, 0x4000ULL },   { 0x284250000ULL, 0x4000ULL },
		{ 0x284258000ULL, 0x4000ULL },   { 0x28cdc0000ULL, 0x24000ULL },
		{ 0x50965c000ULL, 0x4000ULL },
		{ 0x2220104000ULL, 0x18000ULL }, { 0x2222104000ULL, 0x18000ULL },
		{ 0x2224104000ULL, 0x18000ULL }, { 0x2226104000ULL, 0x18000ULL },
		{ 0x2228104000ULL, 0x18000ULL }, { 0x222a104000ULL, 0x18000ULL },
		{ 0x222c104000ULL, 0x18000ULL }, { 0x222e104000ULL, 0x18000ULL },
		{ 0x2300000000ULL, 0x21500ULL }, { 0x2300d04000ULL, 0x8000ULL },
		{ 0x2300e73800ULL, 0x4000ULL },  { 0x2301000000ULL, 0x8000ULL },
		{ 0x2303000000ULL, 0x40000ULL }, { 0x2303600000ULL, 0x40000ULL },
		{ 0x2380300000ULL, 0x8000ULL },
	};
	const struct rng *req = is_j313 ? j313_req : (is_j713 ? j713_req : j716c_req);
	size_t nreq = is_j313 ? (sizeof(j313_req) / sizeof(j313_req[0])) :
		      (is_j713 ? (sizeof(j713_req) / sizeof(j713_req[0])) :
				 (sizeof(j716c_req) / sizeof(j716c_req[0])));
	uint8_t exp_oas = is_j313 ? 40U : 42U;

	if (gpt->dma.uat.inv_oas_bits != exp_oas) {
		fprintf(stderr, "FAIL: %s: GPU OAS %u != expected %u\n",
			path, gpt->dma.uat.inv_oas_bits, exp_oas);
		failures++;
	}
	for (size_t i = 0; i < nreq; i++) {
		if (!uat_mmio_covers(gpt, req[i].pa, req[i].sz)) {
			fprintf(stderr, "FAIL: %s: sealed GPU allowlist missing 0x%lx+0x%lx\n",
				path, (unsigned long)req[i].pa, (unsigned long)req[i].sz);
			failures++;
		}
	}
	if (is_j716c) {
		/* M5 Max SGX is at 0x23_0000_0000 (not J813's 0x5_8000_0000) */
		if (uat_mmio_covers(gpt, 0x580000000ULL, 0x4000ULL)) {
			fprintf(stderr, "FAIL: %s: J813 0x580000000 unexpectedly in J716c allowlist\n", path);
			failures++;
		}
	}
	/* Verify removing apple,uat-oas marks GPU UAT unmediated with UNMED_MISSING_OAS */
	assert(fdt_open_into(fdt, cfdt, (int)fsz) == 0);
	assert(fdt_setprop_string(cfdt, gpu_node, "status", "okay") == 0);
	assert(fdt_delprop(cfdt, gpu_node, "apple,uat-oas") == 0);
	assert(fdt_pack(cfdt) == 0);
	memset(gpt, 0, sizeof(*gpt));
	memset(&gctx, 0, sizeof(gctx));
	gctx.mode = SIM_CLEAN;
	assert(gl2_pt_init_boot(gpt, boot) == GL2_PT_OK);
	gpt->host_ops = &DTB_HOST_OPS;
	assert(gl2_pt_dma_inventory_from_fdt(gpt, cfdt, sim_live_probe, &gctx, NULL, NULL) == 0);
	assert(gpt->dma.uat.unmediated == 1U &&
	       gpt->dma.uat.unmed_reason == GL2_DMA_INV_REASON_UNMED_MISSING_OAS);
	/* Verify GPU_UAT_REGISTER returns -EOPNOTSUPP when unmediated */
	gpt->mode = GL2_PT_MODE_FULL;
	gpt->active = 1U;
	assert(gl2_pt_dma_uat_register(gpt, 0, boot->ram_base, GL2_PT_PAGE_SIZE,
				       GL2_PT_UAT_ROLE_TTBAT, 0ULL) == GL2_PT_ERR_OPNOTSUPP);
	/* Verify an apple,fw-mmio-ranges entry overlapping an IOMMU is refused at seal time */
	if (pt->dma.mmio_count > 0) {
		uint64_t bad_pa = pt->dma.mmio[0].pa_base;
		fdt32_t bad_prop[4] = {
			cpu_to_fdt32((uint32_t)(bad_pa >> 32)),
			cpu_to_fdt32((uint32_t)(bad_pa & 0xffffffffU)),
			cpu_to_fdt32(0U),
			cpu_to_fdt32(0x4000U),
		};
		assert(fdt_open_into(fdt, cfdt, (int)fsz) == 0);
		assert(fdt_setprop_string(cfdt, gpu_node, "status", "okay") == 0);
		assert(fdt_setprop(cfdt, gpu_node, "apple,fw-mmio-ranges", bad_prop, sizeof(bad_prop)) == 0);
		assert(fdt_pack(cfdt) == 0);
		memset(gpt, 0, sizeof(*gpt));
		memset(&gctx, 0, sizeof(gctx));
		gctx.mode = SIM_CLEAN;
		assert(gl2_pt_init_boot(gpt, boot) == GL2_PT_OK);
		gpt->host_ops = &DTB_HOST_OPS;
		assert(gl2_pt_dma_inventory_from_fdt(gpt, cfdt, sim_live_probe, &gctx, NULL, NULL) == -1);
	}
	/* Verify an unaligned apple,fw-mmio-ranges entry is refused at seal time */
	{
		fdt32_t unal_prop[4] = {
			cpu_to_fdt32(0x23U),
			cpu_to_fdt32(0x80301000U),
			cpu_to_fdt32(0U),
			cpu_to_fdt32(0x4000U),
		};
		assert(fdt_open_into(fdt, cfdt, (int)fsz) == 0);
		assert(fdt_setprop_string(cfdt, gpu_node, "status", "okay") == 0);
		assert(fdt_setprop(cfdt, gpu_node, "apple,fw-mmio-ranges", unal_prop, sizeof(unal_prop)) == 0);
		assert(fdt_pack(cfdt) == 0);
		memset(gpt, 0, sizeof(*gpt));
		memset(&gctx, 0, sizeof(gctx));
		gctx.mode = SIM_CLEAN;
		assert(gl2_pt_init_boot(gpt, boot) == GL2_PT_OK);
		gpt->host_ops = &DTB_HOST_OPS;
		assert(gl2_pt_dma_inventory_from_fdt(gpt, cfdt, sim_live_probe, &gctx, NULL, NULL) == -1);
	}
	free(gpt);
	free(cfdt);
	return failures;
}

static int check_dtb_pass(const char *path, const void *fdt, enum sim_mode mode,
			  bool dump_list, bool audit_overlaps)
{
	struct gl2_pt_state *pt = calloc(1, sizeof(*pt));
	size_t ft_bytes = (size_t)gl2_pt_frame_table_bytes(DTB_RAM_SIZE);
	void *ram = NULL, *frames = NULL;

	assert(pt != NULL);
	assert(posix_memalign(&ram, GL2_PT_PAGE_SIZE, DTB_RAM_SIZE) == 0);
	assert(posix_memalign(&frames, GL2_PT_PAGE_SIZE, ft_bytes) == 0);
	memset(ram, 0, DTB_RAM_SIZE);
	memset(frames, 0, ft_bytes);

	struct gl2_pt_boot_info boot;

	memset(&boot, 0, sizeof(boot));
	boot.ram_base = DTB_RAM_BASE;
	boot.ram_size = DTB_RAM_SIZE;
	boot.carveout_pa = DTB_RAM_BASE;
	boot.carveout_size = GL2_MON_WIN_TOTAL_SIZE;
	boot.frame_table_pa = DTB_RAM_BASE + (100ULL << GL2_PT_PAGE_SHIFT);
	boot.frame_table_size = ft_bytes;
	boot.frame_count = DTB_RAM_PAGES;
	boot.mon_ttbr0_pa = DTB_RAM_BASE + (120ULL << GL2_PT_PAGE_SHIFT);
	boot.mon_ttbr0_size = 4ULL << GL2_PT_PAGE_SHIFT;
	boot.mon_phys_va_base = (uint64_t)(uintptr_t)ram;
	boot.mon_ft_va_base = (uint64_t)(uintptr_t)frames;

	assert(gl2_pt_init_boot(pt, &boot) == GL2_PT_OK);
	pt->host_ops = &DTB_HOST_OPS;
	pt->host_opaque = pt;

	struct sim_probe_ctx sctx;
	size_t inv_total = 0, inv_unmed = 0;

	memset(&sctx, 0, sizeof(sctx));
	sctx.mode = mode;
	if (gl2_pt_dma_inventory_from_fdt(pt, fdt, sim_live_probe, &sctx,
					  &inv_total, &inv_unmed) != 0) {
		fprintf(stderr, "FAIL: %s: gl2_pt_dma_inventory_from_fdt failed\n", path);
		free(frames);
		free(ram);
		free(pt);
		return 1;
	}
	assert(pt->dma.tunable_overflow == 0U);
	if (mode == SIM_USB_GATED) {
		pt->host_opaque = pt;
		assert(gl2_pt_dma_adopt_finalize(pt) == GL2_PT_OK);
		size_t promoted = 0;

		for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
			if (!gl2_usb_pd_tracked(&pt->dma.usb_pd[i]))
				continue;
			assert(pt->dma.mmio[i].state == GL2_DMA_MMIO_S_BOOT_INV);
			assert(pt->dma.mmio_probe_flags[i] ==
			       (GL2_DMA_PROBE_F_ADOPT_RAN | GL2_DMA_PROBE_F_ADOPT_PROMOTED |
				GL2_DMA_PROBE_F_ADOPT_GATED));
			promoted++;
		}
		printf("  USB banks promoted while gated: %zu\n", promoted);
		inv_unmed -= promoted;
	}
	if (mode == SIM_OFF_J713) {
		static const uint64_t usb_pas[4] = {
			0x402f00000ULL, 0x402f80000ULL, 0x40af00000ULL, 0x40af80000ULL,
		};

		/* Pre-ADOPT: 17 mediated + 1 sep_mbox + 8 ro-sealed / 17 unmediated; deferred USB ranges are NOT RO. */
		assert(inv_total == 44U && inv_total - inv_unmed == 27U && inv_unmed == 17U);
		for (size_t u = 0; u < 4U; u++)
			assert(!gl2_pt_dma_mmio_overlaps(pt, usb_pas[u], 0xc000ULL));
		/* Run ADOPT: all 4 deferred USB DARTs promote -> 31 protected (23 mediated + 8 ro-sealed) / 13 unmediated. */
		assert(gl2_pt_dma_adopt_finalize(pt) == GL2_PT_OK);
		size_t post_unmed = 0U;

		for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
			if (pt->dma.mmio[i].state & GL2_DMA_MMIO_S_UNMEDIATED)
				post_unmed++;
		}
		assert(post_unmed == 13U && inv_total - post_unmed == 31U);
		for (size_t u = 0; u < 4U; u++)
			assert(gl2_pt_dma_mmio_overlaps(pt, usb_pas[u], 0xc000ULL));
		inv_unmed = post_unmed;
	}
	if (mode == SIM_CLEAN || mode == SIM_LIVE)
		assert(gl2_pt_dma_adopt_finalize(pt) == GL2_PT_OK);
	pt->active = 1U;

	size_t claimed_ok = 0, claimed_unmed = 0, skipped_small = 0, sart_ok = 0;
	int failures = 0;
	int node = -1, depth = 0;

	while ((node = fdt_next_node(fdt, node, &depth)) >= 0) {
		if (!node_okay(fdt, node))
			continue;
		const struct linux_match *m = linux_of_match(fdt, node);

		if (!m)
			continue;
		uint64_t pa = 0ULL, size = 0ULL;

		if (!read_reg0_translated(fdt, node, &pa, &size))
			continue;

		const char *name = fdt_get_name(fdt, node, NULL);
		uint64_t detail = 0ULL;
		int64_t rc;

		if (m->is_sart) {
			rc = gl2_pt_dma_sart_register_mmio_ex(pt, 0, pa, size, m->flags, &detail);
			if (rc != GL2_PT_OK) {
				fprintf(stderr, "FAIL: %s: SART %s (%#lx+%#lx f=%#lx) rc=%ld detail=%#lx\n",
					path, name, (unsigned long)pa, (unsigned long)size,
					(unsigned long)m->flags, (long)rc, (unsigned long)detail);
				failures++;
			} else {
				sart_ok++;
			}
			continue;
		}

		if (size < GL2_PT_PAGE_SIZE) {
			skipped_small++;
			continue;
		}

		bool expect_exempt = dart_expected_exempt(fdt, node, m, size) ||
				     pa_in_list(pa, sctx.forced_unmed, sctx.forced_cnt);

		rc = gl2_pt_dma_dart_register_mmio_ex(pt, 0, pa, size, m->flags, &detail);
		if (expect_exempt) {
			if (rc != GL2_PT_ERR_OPNOTSUPP) {
				fprintf(stderr, "FAIL: %s: exempt DART %s (%#lx+%#lx f=%#lx) expected OPNOTSUPP, got rc=%ld detail=%#lx\n",
					path, name, (unsigned long)pa, (unsigned long)size,
					(unsigned long)m->flags, (long)rc, (unsigned long)detail);
				failures++;
			} else {
				claimed_unmed++;
			}
		} else {
			if (rc != GL2_PT_OK) {
				fprintf(stderr, "FAIL: %s: mediated DART %s (%#lx+%#lx f=%#lx) expected OK, got rc=%ld detail=%#lx\n",
					path, name, (unsigned long)pa, (unsigned long)size,
					(unsigned long)m->flags, (long)rc, (unsigned long)detail);
				failures++;
			} else {
				claimed_ok++;
			}
		}
	}

	for (size_t i = 0; i < sctx.expected_quiesced_cnt; i++) {
		bool found = false;

		for (uint32_t j = 0; j < pt->dma.mmio_count; j++) {
			if (pt->dma.mmio[j].pa_base == sctx.expected_quiesced[i]) {
				assert(pt->dma.mmio[j].reason ==
				       GL2_DMA_INV_REASON_MEDIATED_QUIESCED);
				found = true;
				break;
			}
		}
		assert(found);
	}
	/*
	 * Verify the monitor's RO-protected overlap predicate covers
	 * every byte of each mediated inventory window and NO neighboring page
	 * outside an inventoried mediated DART/SART block (including 0x5018a4000,
	 * ANE scratch inside the 32 MiB ane@500000000 MMIO window).
	 */
	for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->state & GL2_DMA_MMIO_S_UNMEDIATED)
			continue;
		assert(gl2_pt_dma_mmio_overlaps(pt, r->pa_base, r->size));
		uint64_t probes[2] = {
			(r->pa_base >= 0x4000ULL) ? (r->pa_base - 0x4000ULL) : 0ULL,
			r->pa_base + r->size,
		};
		for (int p = 0; p < 2; p++) {
			uint64_t pg = probes[p];

			if (!pg)
				continue;
			bool in_other = false;

			for (uint32_t j = 0; j < pt->dma.mmio_count; j++) {
				const struct gl2_pt_dma_mmio_range *rj = &pt->dma.mmio[j];

				if (rj->state & GL2_DMA_MMIO_S_UNMEDIATED)
					continue;
				if (pg < rj->pa_base + rj->size && pg + 0x4000ULL > rj->pa_base) {
					in_other = true;
					break;
				}
			}
			if (!in_other && gl2_pt_dma_mmio_overlaps(pt, pg, 0x4000ULL)) {
				fprintf(stderr, "FAIL: %s: RO overlap leaked outside mediated window %#lx+%#x onto %#lx\n",
					path, (unsigned long)r->pa_base, r->size, (unsigned long)pg);
				failures++;
			}
		}
	}
	if (gl2_pt_dma_mmio_overlaps(pt, 0x5018a4000ULL, 0x4000ULL)) {
		fprintf(stderr, "FAIL: %s: RO overlap covers non-IOMMU ANE page 0x5018a4000\n", path);
		failures++;
	}

	if (mode == SIM_OFF_J713) {
		assert(sctx.expected_quiesced_cnt == 7U);
		assert(sctx.forced_cnt == 1U);
		assert(inv_total == 44U && inv_total - inv_unmed == 31U && inv_unmed == 13U);
	}

	const char *mode_str = (mode == SIM_CLEAN) ? "clean" :
			       (mode == SIM_LIVE) ? "sim-live" :
			       (mode == SIM_USB_GATED) ? "sim-usb-gated" : "sim-off-j713";

	size_t inv_ro = 0U;

	for (uint32_t i = 0; i < pt->dma.mmio_count && i < GL2_PT_MAX_DMA_MMIO; i++) {
		if (pt->dma.mmio[i].state & GL2_DMA_MMIO_S_RO_ONLY)
			inv_ro++;
	}
	printf("%s: %s [%s]: inv=%zu (med=%zu ro_sealed=%zu unmed=%zu tun=%u leaf=%u pd=%u) | enabled claims: dart_ok=%zu dart_unmed=%zu sart_ok=%zu small=%zu | failures=%d\n",
	       failures ? "FAIL" : "PASS", path, mode_str,
	       inv_total, inv_total - inv_unmed - inv_ro, inv_ro, inv_unmed, pt->dma.tunable_count,
	       pt->dma.leaf_mmio_count, pt->dma.pd_psreg_count,
	       claimed_ok, claimed_unmed, sart_ok, skipped_small, failures);
	if (mode == SIM_CLEAN) {
		/* Assert exact REG-OVERLAP and LEAF-PD-OVERLAP sets per tree. */
		struct exp_reg_ov {
			uint64_t npa;
			uint64_t nsz;
			uint64_t mpa;
			bool seen;
		};
		struct exp_reg_ov j716c_exp[] = {
			{ 0x2b0000000ULL, 0x4000000ULL, 0x2b2180000ULL, false },
			{ 0x390000000ULL, 0x4000000ULL, 0x392180000ULL, false },
			{ 0x300000000ULL, 0x4000000ULL, 0x302180000ULL, false },
			{ 0x304000000ULL, 0x4000000ULL, 0x306180000ULL, false },
		};
		/*
		 * Known enabled enclosing overlaps outside the three lab trees.
		 * Every entry is explicitly justified; T8112, T6020/T6021/T6022,
		 * T8122, T6030, T6031, T8132, and T6040/T6041 all split their
		 * ANE engine reg and must stay absent here.
		 */
		static const struct {
			int reg_idx;
			uint64_t npa;
			uint64_t nsz;
			uint64_t mpa;
		} known_enabled_ov[] = {
			/*
			 * DCP disp-0 reg[1]: never ioremapped by dcp.c (which
			 * maps reg[0] and named ps/pmgr/pmc windows only). Its
			 * reachability through the unmediated display IOMMU is
			 * covered by the residual-exposure section of
			 * src/gl2_ptmon_abi.md.
			 */
			{ 1, 0x288000000ULL, 0x4000000ULL, 0x289300000ULL },
			{ 1, 0x314000000ULL, 0x4000000ULL, 0x315300000ULL },
			{ 1, 0x48c000000ULL, 0x4000000ULL, 0x48d300000ULL },
			{ 1, 0x50c000000ULL, 0x4000000ULL, 0x50d300000ULL },
			{ 1, 0x2288000000ULL, 0x4000000ULL, 0x2289300000ULL },
		};
		const char *base = strrchr(path, '/');

		base = base ? base + 1 : path;
		bool is_j313 = strstr(base, "j313") != NULL;
		bool is_j616s = strstr(base, "j616s") != NULL;
		bool is_j713 = strstr(base, "j713") != NULL;
		bool is_j716c = strstr(base, "j716c") != NULL;
		bool is_j716s = strstr(base, "j716s") != NULL;
		bool is_k114c = strstr(base, "k114c") != NULL;

		if (is_j313)
			assert(inv_total == 37U && inv_total - inv_unmed == 33U && inv_unmed == 4U);
		if (is_j616s) {
			static const uint64_t j616s_usb_darts[] = {
				0x382f00000ULL, 0x382f80000ULL,
				0x38af00000ULL, 0x38af80000ULL,
				0x392f00000ULL, 0x392f80000ULL,
			};
			static const uint64_t j616s_usb4_darts[] = {
				0x381a80000ULL, 0x389a80000ULL, 0x391a80000ULL,
			};
			assert(inv_total == 43U && inv_total - inv_unmed == 33U && inv_unmed == 10U);
			for (size_t k = 0; k < sizeof(j616s_usb_darts) / sizeof(j616s_usb_darts[0]); k++) {
				bool found = false;

				for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
					const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

					if (r->pa_base != j616s_usb_darts[k])
						continue;
					assert(!(r->state & GL2_DMA_MMIO_S_UNMEDIATED));
					assert(r->pd_count == 2U);
					found = true;
					break;
				}
				assert(found);
			}
			for (size_t k = 0; k < sizeof(j616s_usb4_darts) / sizeof(j616s_usb4_darts[0]); k++) {
				bool found = false;

				for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
					const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

					if (r->pa_base != j616s_usb4_darts[k])
						continue;
					assert((r->state & GL2_DMA_MMIO_S_UNMEDIATED) == 0U);
					assert(r->reason == GL2_DMA_INV_REASON_MEDIATED);
					assert(pt->dma.usb_pd[i].cio_gated == 1U);
					found = true;
					break;
				}
				assert(found);
			}
		}
		if (is_j713)
			assert(inv_total == 44U && inv_total - inv_unmed == 32U && inv_unmed == 12U);
		if (is_j716c) {
			static const uint64_t j716c_dis_nopd[] = {
				0x412000000ULL, 0x410000000ULL,
				0x413000000ULL, 0x48a180000ULL,
			};
			assert(inv_total == 62U && inv_total - inv_unmed == 34U && inv_unmed == 28U);
			for (size_t k = 0; k < sizeof(j716c_dis_nopd) / sizeof(j716c_dis_nopd[0]); k++) {
				bool found = false;

				for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
					const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

					if (r->pa_base != j716c_dis_nopd[k])
						continue;
					assert((r->state & GL2_DMA_MMIO_S_UNMEDIATED) != 0U);
					assert(r->reason == GL2_DMA_INV_REASON_UNMED_POWER_FAIL);
					found = true;
					break;
				}
				assert(found);
			}
		}
		if (is_j716s || is_k114c) {
			/*
			 * Verify duplicate 0x411000000 DART pair (disabled placeholder with
			 * no power-domains alongside real PD-bearing node): placeholder is
			 * never probed, real node is probed once, and reversing their
			 * power-domains (thus visit order) yields the identical entry.
			 */
			int real_off = -1, ph_off = -1;
			int n = -1, d = 0;
			while ((n = fdt_next_node(fdt, n, &d)) >= 0) {
				const char *nn = fdt_get_name(fdt, n, NULL);
				if (!nn || strcmp(nn, "iommu@411000000") != 0)
					continue;
				int plen = 0;
				if (fdt_getprop(fdt, n, "power-domains", &plen) && plen > 0)
					real_off = n;
				else
					ph_off = n;
			}
			assert(real_off >= 0 && ph_off >= 0);
			assert(sctx.probed_411_cnt == 1U && sctx.probed_411_nodes[0] == real_off);
			const struct gl2_pt_dma_mmio_range *orig_r = NULL;
			for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
				if (pt->dma.mmio[i].pa_base == 0x411000000ULL) {
					assert(!orig_r);
					orig_r = &pt->dma.mmio[i];
				}
			}
			assert(orig_r && !(orig_r->state & GL2_DMA_MMIO_S_UNMEDIATED) &&
			       orig_r->pd_count > 0U);

			int pd_len = 0;
			const void *pd_val = fdt_getprop(fdt, real_off, "power-domains", &pd_len);
			assert(pd_val && pd_len > 0 && pd_len <= 64);
			uint8_t pd_copy[64];
			memcpy(pd_copy, pd_val, (size_t)pd_len);
			size_t csz = (size_t)fdt_totalsize(fdt) + 1024U;
			void *cfdt = malloc(csz);
			assert(cfdt && fdt_open_into(fdt, cfdt, (int)csz) == 0);
			/* Find both nodes in cfdt by order; swap power-domains */
			int cnodes[2] = { -1, -1 };
			size_t ccnt = 0;
			n = -1; d = 0;
			while ((n = fdt_next_node(cfdt, n, &d)) >= 0) {
				const char *nn = fdt_get_name(cfdt, n, NULL);
				if (nn && strcmp(nn, "iommu@411000000") == 0 && ccnt < 2U)
					cnodes[ccnt++] = n;
			}
			assert(ccnt == 2U);
			int c_plen = 0;
			bool first_had_pd = fdt_getprop(cfdt, cnodes[0], "power-domains",
							&c_plen) && c_plen > 0;
			int st0_len = 0, st1_len = 0;
			const char *st0 = fdt_getprop(cfdt, cnodes[0], "status", &st0_len);
			const char *st1 = fdt_getprop(cfdt, cnodes[1], "status", &st1_len);
			char st0_copy[32] = { 0 }, st1_copy[32] = { 0 };
			bool has_st0 = st0 && st0_len > 0 && st0_len <= (int)sizeof(st0_copy);
			bool has_st1 = st1 && st1_len > 0 && st1_len <= (int)sizeof(st1_copy);
			if (has_st0)
				memcpy(st0_copy, st0, (size_t)st0_len);
			if (has_st1)
				memcpy(st1_copy, st1, (size_t)st1_len);
			/* Modify higher-offset node first so cnodes[0] stays valid */
			if (has_st0)
				assert(fdt_setprop(cfdt, cnodes[1], "status", st0_copy, st0_len) == 0);
			else
				fdt_delprop(cfdt, cnodes[1], "status");
			if (first_had_pd)
				assert(fdt_setprop(cfdt, cnodes[1], "power-domains",
						   pd_copy, pd_len) == 0);
			else
				assert(fdt_delprop(cfdt, cnodes[1], "power-domains") == 0);
			if (has_st1)
				assert(fdt_setprop(cfdt, cnodes[0], "status", st1_copy, st1_len) == 0);
			else
				fdt_delprop(cfdt, cnodes[0], "status");
			if (first_had_pd)
				assert(fdt_delprop(cfdt, cnodes[0], "power-domains") == 0);
			else
				assert(fdt_setprop(cfdt, cnodes[0], "power-domains",
						   pd_copy, pd_len) == 0);
			assert(fdt_pack(cfdt) == 0);
			int rev_real = -1;
			n = -1; d = 0;
			while ((n = fdt_next_node(cfdt, n, &d)) >= 0) {
				const char *nn = fdt_get_name(cfdt, n, NULL);
				if (!nn || strcmp(nn, "iommu@411000000") != 0)
					continue;
				c_plen = 0;
				if (fdt_getprop(cfdt, n, "power-domains", &c_plen) && c_plen > 0)
					rev_real = n;
			}
			assert(rev_real >= 0);

			struct gl2_pt_state *rpt = calloc(1, sizeof(*rpt));
			struct sim_probe_ctx rpctx;
			memset(&rpctx, 0, sizeof(rpctx));
			rpctx.mode = SIM_CLEAN;
			size_t rtot = 0, runmed = 0;
			assert(rpt);
			assert(gl2_pt_init_boot(rpt, &boot) == GL2_PT_OK);
			rpt->host_ops = &DTB_HOST_OPS;
			assert(gl2_pt_dma_inventory_from_fdt(rpt, cfdt, sim_live_probe,
							     &rpctx, &rtot, &runmed) == 0);
			assert(rtot == inv_total && runmed == inv_unmed);
			assert(rpctx.probed_411_cnt == 1U &&
			       rpctx.probed_411_nodes[0] == rev_real);
			const struct gl2_pt_dma_mmio_range *rev_r = NULL;
			for (uint32_t i = 0; i < rpt->dma.mmio_count; i++) {
				if (rpt->dma.mmio[i].pa_base == 0x411000000ULL)
					rev_r = &rpt->dma.mmio[i];
			}
			assert(rev_r && !(rev_r->state & GL2_DMA_MMIO_S_UNMEDIATED) &&
			       (rev_r->state & GL2_DMA_MMIO_S_BOOT_INV) != 0U &&
			       rev_r->reason == orig_r->reason &&
			       rev_r->pd_count == orig_r->pd_count);
			free(rpt);
			free(cfdt);
		}
		struct exp_reg_ov *exp_reg = is_j716c ? j716c_exp : NULL;
		size_t exp_reg_cnt = is_j716c ? (sizeof(j716c_exp) / sizeof(j716c_exp[0])) : 0U;
		size_t exp_leaf_pd_cnt = is_j713 ? 19U : 0U;
		size_t got_leaf_pd_cnt = 0U;
		int off = -1, depth = 0;

		while ((off = fdt_next_node(fdt, off, &depth)) >= 0) {
			const char *nm = fdt_get_name(fdt, off, NULL);

			if (!nm || strncmp(nm, "memory", 6) == 0 ||
			    strncmp(nm, "reserved-memory", 15) == 0)
				continue;
			for (int ri = 0; ri < 32; ri++) {
				uint64_t npa = 0, nsz = 0;

				if (!read_reg_idx_translated(fdt, off, ri, &npa, &nsz))
					break;
				if (!nsz)
					continue;
				for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
					const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

					if (r->state & GL2_DMA_MMIO_S_UNMEDIATED)
						continue;
					if (npa < r->pa_base + r->size && npa + nsz > r->pa_base) {
						bool exact = (npa == r->pa_base && nsz == r->size);
						bool contained = (npa >= r->pa_base &&
								  npa + nsz <= r->pa_base + r->size);
						bool is_nvmmu_slice = (r->kind == GL2_PT_DMA_MMIO_KIND_NVMMU &&
								       strncmp(nm, "nvme@", 5) == 0 &&
								       npa + 0x28000ULL == r->pa_base &&
								       r->size == GL2_PT_PAGE_SIZE);
						bool is_sep_slice = (r->kind == GL2_PT_DMA_MMIO_KIND_SEP_MBOX &&
								     strncmp(nm, "sep@", 4) == 0 &&
								     npa <= r->pa_base &&
								     npa + nsz >= r->pa_base + r->size);
						if (!exact && !contained && !is_nvmmu_slice && !is_sep_slice) {
							bool matched = false;

							for (size_t e = 0; e < exp_reg_cnt; e++) {
								if (!exp_reg[e].seen &&
								    exp_reg[e].npa == npa &&
								    exp_reg[e].nsz == nsz &&
								    exp_reg[e].mpa == r->pa_base) {
									exp_reg[e].seen = true;
									matched = true;
									break;
								}
							}
							if (audit_overlaps)
								printf("  REG-OVERLAP %s reg[%d]=0x%lx+0x%lx (%s) overlaps mediated[%u] 0x%lx+0x%x\n",
								       nm, ri, (unsigned long)npa,
								       (unsigned long)nsz,
								       node_okay(fdt, off) ? "okay" : "disabled",
								       i, (unsigned long)r->pa_base, r->size);
							if (!matched && (is_j313 || is_j713 || is_j716c)) {
								fprintf(stderr, "FAIL: %s: unexpected REG-OVERLAP %s reg[%d]=0x%lx+0x%lx -> mediated 0x%lx\n",
									path, nm, ri, (unsigned long)npa,
									(unsigned long)nsz,
									(unsigned long)r->pa_base);
								failures++;
							} else if (!(is_j313 || is_j713 || is_j716c) &&
								   node_okay(fdt, off)) {
								bool known = false;

								for (size_t e = 0; e < sizeof(known_enabled_ov) / sizeof(known_enabled_ov[0]); e++) {
									if (known_enabled_ov[e].reg_idx == ri &&
									    known_enabled_ov[e].npa == npa &&
									    known_enabled_ov[e].nsz == nsz &&
									    known_enabled_ov[e].mpa == r->pa_base) {
										known = true;
										break;
									}
								}
								if (!known) {
									fprintf(stderr, "FAIL: %s: unexpected enabled REG-OVERLAP %s reg[%d]=0x%lx+0x%lx -> mediated 0x%lx\n",
										path, nm, ri, (unsigned long)npa,
										(unsigned long)nsz,
										(unsigned long)r->pa_base);
									failures++;
								}
							}
						}
					}
				}
			}
		}
		for (size_t e = 0; e < exp_reg_cnt; e++) {
			if (!exp_reg[e].seen) {
				fprintf(stderr, "FAIL: %s: missing expected REG-OVERLAP 0x%lx+0x%lx -> 0x%lx\n",
					path, (unsigned long)exp_reg[e].npa,
					(unsigned long)exp_reg[e].nsz,
					(unsigned long)exp_reg[e].mpa);
				failures++;
			}
		}
		for (uint32_t i = 0; i < pt->dma.leaf_mmio_count; i++) {
			uint64_t lb = pt->dma.leaf_mmio[i].pa_base;
			uint64_t ls = pt->dma.leaf_mmio[i].size;

			for (uint32_t k = 0; k < pt->dma.pd_psreg_count; k++) {
				uint64_t ps = pt->dma.pd_psregs[k];
				uint64_t pg = ps & ~0x3FFFULL;

				if (pg >= lb && pg - lb < ls) {
					got_leaf_pd_cnt++;
					if (audit_overlaps)
						printf("  LEAF-PD-OVERLAP leaf[%u]=0x%lx+0x%lx overlaps pd_psreg[%u]=0x%lx\n",
						       i, (unsigned long)lb, (unsigned long)ls,
						       k, (unsigned long)ps);
				}
			}
		}
		if ((is_j313 || is_j713 || is_j716c) && got_leaf_pd_cnt != exp_leaf_pd_cnt) {
			fprintf(stderr, "FAIL: %s: LEAF-PD-OVERLAP count %zu != expected %zu\n",
				path, got_leaf_pd_cnt, exp_leaf_pd_cnt);
			failures++;
		}
		if (is_j313 || is_j713 || is_j716c) {
			size_t got_ro_cnt = 0U;
			size_t exp_ro_cnt = is_j713 ? 8U : 2U;

			for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
				if (pt->dma.mmio[i].state & GL2_DMA_MMIO_S_RO_ONLY)
					got_ro_cnt++;
			}
			if (got_ro_cnt != exp_ro_cnt) {
				fprintf(stderr, "FAIL: %s: RO-SEALED count %zu != expected %zu\n",
					path, got_ro_cnt, exp_ro_cnt);
				failures++;
			}
		}
		failures += check_gpu_dt_ranges(path, fdt, pt, &boot, is_j313, is_j713, is_j716c);
	}
	if (dump_list) {
		for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
			const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];
			bool okay = false;
			const char *nname = find_node_name_for_pa(fdt, r->pa_base, &okay);

			printf("  [%02u] %-4s 0x%010lx+0x%-6x %-10s %-16s(%u) %-8s %s\n",
			       i, (r->kind == GL2_PT_DMA_MMIO_KIND_SART) ? "sart" :
				  (r->kind == GL2_PT_DMA_MMIO_KIND_NVMMU) ? "nvmmu" :
				  (r->kind == GL2_PT_DMA_MMIO_KIND_SEP_MBOX) ? "sep" : "dart",
			       (unsigned long)r->pa_base, r->size,
			       (r->state & GL2_DMA_MMIO_S_UNMEDIATED) ? "unmediated" :
			       (r->state & GL2_DMA_MMIO_S_RO_ONLY) ? "ro-sealed" : "mediated",
			       reason_name(r->reason), (unsigned int)r->reason,
			       okay ? "okay" : "disabled", nname);
		}
	}

	free(frames);
	free(ram);
	free(pt);
	return failures ? 1 : 0;
}

static int check_dtb(const char *path, bool dump_list)
{
	size_t fdt_sz = 0;
	void *fdt = load_file(path, &fdt_sz);

	if (!fdt || fdt_check_header(fdt) != 0) {
		fprintf(stderr, "FAIL: %s: invalid FDT\n", path);
		free(fdt);
		return 1;
	}
	const char *base = strrchr(path, '/');

	base = base ? base + 1 : path;
	bool is_j713 = strstr(base, "j713") != NULL;
	int rc = check_dtb_pass(path, fdt, SIM_CLEAN, dump_list && !is_j713, dump_list) |
		 check_dtb_pass(path, fdt, SIM_LIVE, false, false) |
		 check_dtb_pass(path, fdt, SIM_USB_GATED, false, false);

	if (is_j713)
		rc |= check_dtb_pass(path, fdt, SIM_OFF_J713, dump_list, false);

	free(fdt);
	return rc;
}

int main(int argc, char **argv)
{
	bool dump_list = false;
	int first = 1;

	if (argc >= 2 && strcmp(argv[1], "--dump") == 0) {
		dump_list = true;
		first = 2;
	}
	if (argc <= first) {
		fprintf(stderr, "usage: %s [--dump] <dtb> [dtb ...]\n", argv[0]);
		return 2;
	}
	int rc = 0;

	for (int i = first; i < argc; i++)
		rc |= check_dtb(argv[i], dump_list);
	return rc;
}
