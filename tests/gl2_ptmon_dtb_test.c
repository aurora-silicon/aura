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
	(void)mmio_va;
	(void)pa;
	(void)opaque;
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

static bool read_reg0_translated(const void *fdt, int node,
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

	if (!reg || len < (ac + sc) * 4)
		return false;

	uint64_t addr = read_cells(reg, ac);
	uint64_t size = read_cells(reg + ac, sc);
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
			    strcmp(c, "apple,sep") == 0 || str_ends_with(c, "-sep") ||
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
	    has_compat(fdt, node, "apple,t8142-ane-dart"))
		return true;
	if (fdt_getprop(fdt, node, "apple,bypass-sids", NULL) ||
	    fdt_getprop(fdt, node, "apple,bypass-handoff-streams", NULL) ||
	    fdt_getprop(fdt, node, "apple,retain-translation", NULL) ||
	    fdt_getprop(fdt, node, "apple,managed-sids", NULL) ||
	    fdt_getprop(fdt, node, "apple,clock-protection", NULL))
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
};

struct sim_probe_ctx {
	enum sim_mode mode;
	uint64_t forced_unmed[8];
	size_t forced_cnt;
	uint64_t expected_quiesced[16];
	size_t expected_quiesced_cnt;
	size_t probed;
};

static enum gl2_pt_dart_probe_result
sim_live_probe(const void *fdt, int node, uint64_t pa, uint64_t size,
	       uint32_t dart_flags, bool may_inherit_live, void *opaque)
{
	struct sim_probe_ctx *ctx = (struct sim_probe_ctx *)opaque;

	(void)fdt;
	(void)node;
	(void)size;
	(void)dart_flags;
	if (ctx->mode == SIM_OFF_J713) {
		/*
		 * First-boot failing J713 DARTs:
		 *  - ANE (501800000, 501840000), ISP (48e8c0000, 48e8e0000),
		 *    AVE (4210a0000), SIO (3ad060000): off at install -> powered
		 *    on by loader -> stale state quiesced -> restored off.
		 *  - dwc3_{0,1}_dart_1 (402f80000, 40af80000): may_inherit_live,
		 *    idle bypass -> quiesced.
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
		case 0x402f80000ULL:
		case 0x40af80000ULL:
			assert(may_inherit_live);
			ctx->expected_quiesced[ctx->expected_quiesced_cnt++] = pa;
			return GL2_DART_PROBE_MEDIATED_QUIESCED;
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

static int check_dtb_pass(const char *path, const void *fdt, enum sim_mode mode,
			  bool dump_list)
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

	struct sim_probe_ctx sctx;
	size_t inv_total = 0, inv_unmed = 0;

	memset(&sctx, 0, sizeof(sctx));
	sctx.mode = mode;
	if (gl2_pt_dma_inventory_from_fdt(pt, fdt,
					  (mode != SIM_CLEAN) ? sim_live_probe : NULL,
					  (mode != SIM_CLEAN) ? &sctx : NULL,
					  &inv_total, &inv_unmed) != 0) {
		fprintf(stderr, "FAIL: %s: gl2_pt_dma_inventory_from_fdt failed\n", path);
		free(frames);
		free(ram);
		free(pt);
		return 1;
	}
	assert(pt->dma.tunable_overflow == 0U);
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
				     (mode != SIM_CLEAN && pa_in_list(pa, sctx.forced_unmed,
								      sctx.forced_cnt));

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
	if (mode == SIM_OFF_J713) {
		assert(sctx.expected_quiesced_cnt == 9U);
		assert(sctx.forced_cnt == 1U);
	}

	const char *mode_str = (mode == SIM_CLEAN) ? "clean" :
			       (mode == SIM_LIVE) ? "sim-live" : "sim-off-j713";

	printf("%s: %s [%s]: inv=%zu (med=%zu unmed=%zu tun=%u leaf=%u pd=%u) | enabled claims: dart_ok=%zu dart_unmed=%zu sart_ok=%zu small=%zu | failures=%d\n",
	       failures ? "FAIL" : "PASS", path, mode_str,
	       inv_total, inv_total - inv_unmed, inv_unmed, pt->dma.tunable_count,
	       pt->dma.leaf_mmio_count, pt->dma.pd_psreg_count,
	       claimed_ok, claimed_unmed, sart_ok, skipped_small, failures);
	if (dump_list) {
		for (uint32_t i = 0; i < pt->dma.mmio_count; i++) {
			const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];
			bool okay = false;
			const char *nname = find_node_name_for_pa(fdt, r->pa_base, &okay);

			printf("  [%02u] %-4s 0x%010lx+0x%-6x %-10s %-16s(%u) %-8s %s\n",
			       i, (r->kind == GL2_PT_DMA_MMIO_KIND_SART) ? "sart" : "dart",
			       (unsigned long)r->pa_base, r->size,
			       (r->state & GL2_DMA_MMIO_S_UNMEDIATED) ? "unmediated" : "mediated",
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
	bool is_j713 = strstr(path, "j713") != NULL;
	int rc = check_dtb_pass(path, fdt, SIM_CLEAN, dump_list && !is_j713) |
		 check_dtb_pass(path, fdt, SIM_LIVE, false);

	if (is_j713)
		rc |= check_dtb_pass(path, fdt, SIM_OFF_J713, dump_list);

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
