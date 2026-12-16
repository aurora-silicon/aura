/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Aura Stage 2 boot-time installer for the resident GL2 fTPM monitor.
 *
 * Allocates a 720 KiB 16 KiB-aligned no-map carveout inside CTXR_D (checking
 * against overlap with FDT, kernel, initrd, and existing /reserved-memory),
 * copies the PIC GL2 monitor binary, seeds a non-exportable NIST P-256 AK and
 * DRBG/sealing keys in STATE from Apple SEP hardware RNG + RNDR + CNTPCT,
 * initializes empty per-CPU MPIDR slots for hardware MPIDR_EL1 claiming,
 * measures boot artifacts into PCRs 0, 1, 4, 7, 8, and 9 plus a standard TCG 2.0
 * publishes /reserved-memory and /aura-gl2-ftpm in the handoff FDT, and
 * cleans caches before handing off to the next stage.
 */

#include "../build/build_cfg.h"

#include "gl2_ftpm_loader.h"
#include "gl2_ftpm_abi.h"
#include "gl2_ftpm_sha256.h"
#include "gl2_ftpm_p256.h"

#include "adt.h"
#include "cpu_regs.h"
#include "ctxr_exec.h"
#include "heapblock.h"
#include "memory.h"
#include "secboot.h"
#include "soc.h"
#include "string.h"
#include "types.h"
#include "utils.h"
#include "xnuboot.h"

#include "libfdt/libfdt.h"

extern const u8 gl2_ftpm_blob_start[];
extern const u8 gl2_ftpm_blob_end[];
extern const u8 gl2_ftpm_blob_sha256[GL2_FTPM_SHA256_SIZE];
extern const char *const aura_version;

#define SYS_ID_AA64MMFR3_EL1_REG sys_reg(3, 0, 0, 7, 3)
#define ARM64_IMAGE_MAGIC        0x644d5241U /* "ARM\x64" */
#define MAX_OS_SEED_SIZE         256U

/* Standard TCG PC Client PFP event types */
#define TCG_EV_NO_ACTION          0x00000003U
#define TCG_EV_SEPARATOR          0x00000004U
#define TCG_EV_ACTION             0x00000005U
#define TCG_EV_EVENT_TAG          0x00000006U
#define TCG_EV_S_CRTM_VERSION     0x00000008U
#define TCG_EV_POST_CODE          0x00000001U
#define TCG_EV_EFI_ACTION         0x80000007U
#define TCG_EV_EFI_VARIABLE_BOOT  0x80000002U

#define TCG_ALG_SHA256            0x000BU
#define TPM2_AK_OBJECT_ATTRS_LDR  0x00050072U

static bool cpu_supports_gl2_ftpm(void)
{
	if (!in_el2())
		return false;

	/*
	 * Check hardware GXF support directly rather than supports_gxf():
	 * Aura does not enable mmu_sprr for its own boot MMU on M4/M5, even
	 * though Linux enables Apple SPRR and GXF on those cores.
	 */
	if (!(mrs(AIDR_EL1) & AIDR_EL1_GXF))
		return false;

	/* Skip CPUs with FEAT_S1PIE, where Linux does not use Apple SPRR. */
	if (mrs(SYS_ID_AA64MMFR3_EL1_REG) & GENMASK(11, 8))
		return false;

	return true;
}

static bool try_rndr(u64 *out)
{
	u64 isar0 = mrs(ID_AA64ISAR0_EL1);

	if (((isar0 >> 60) & 0xf) == 0)
		return false;

	u64 val = 0;
	u64 ok = 0;

	asm volatile(
		"mrs %0, s3_3_c2_c4_0\n"
		"cset %1, ne\n"
		: "=r"(val), "=r"(ok)
		:: "cc");
	if (!ok)
		return false;
	*out = val;
	return true;
}

static void put_le16(u8 *p, u16 v)
{
	p[0] = (u8)(v & 0xff);
	p[1] = (u8)((v >> 8) & 0xff);
}

static void put_le32(u8 *p, u32 v)
{
	p[0] = (u8)(v & 0xff);
	p[1] = (u8)((v >> 8) & 0xff);
	p[2] = (u8)((v >> 16) & 0xff);
	p[3] = (u8)((v >> 24) & 0xff);
}

static void gl2_ftpm_tcg_log_init(struct gl2_ftpm_ro_view *ro)
{
	/*
	 * Emit standard TCG PC Client PFP v1.05 Spec ID Event03 header
	 * (EV_NO_ACTION on PCR 0, 1 digest algorithm: SHA-256 = 0x000B / 32B)
	 * so Linux's tpm_read_log_of / binary_bios_measurements parses it natively.
	 */
	static const u8 spec_sig[16] = "Spec ID Event03";
	u8 ev_data[33];
	u32 pos = 0;

	memset(ev_data, 0, sizeof(ev_data));
	memcpy(ev_data + 0, spec_sig, 16);
	put_le32(ev_data + 16, 0); /* platformClass = PC Client */
	ev_data[20] = 0;           /* specVersionMinor */
	ev_data[21] = 2;           /* specVersionMajor */
	ev_data[22] = 105;         /* specErrata */
	ev_data[23] = 2;           /* uintnSize = 64-bit */
	put_le32(ev_data + 24, 1); /* numberOfAlgorithms = 1 */
	put_le16(ev_data + 28, TCG_ALG_SHA256);
	put_le16(ev_data + 30, 32);
	ev_data[32] = 0;           /* vendorInfoSize = 0 */

	/* Legacy TCG_PCR_EVENT header: pcr(4) + type(4) + sha1(20) + size(4) + data(33) = 65B */
	if (32U + sizeof(ev_data) > GL2_FTPM_TCG_LOG_CAP)
		return;

	put_le32(ro->tcg_log + pos, 0);                 pos += 4;
	put_le32(ro->tcg_log + pos, TCG_EV_NO_ACTION);  pos += 4;
	memset(ro->tcg_log + pos, 0, 20);               pos += 20;
	put_le32(ro->tcg_log + pos, sizeof(ev_data));   pos += 4;
	memcpy(ro->tcg_log + pos, ev_data, sizeof(ev_data));
	pos += sizeof(ev_data);
	ro->tcg_log_len = pos;
}

static void gl2_ftpm_tcg_log_append(struct gl2_ftpm_ro_view *ro, u32 pcr,
				    u32 tcg_ev_type, const u8 digest[32],
				    const char *desc)
{
	u32 dlen = desc ? (u32)strlen(desc) : 0;
	/* TCG_PCR_EVENT2: pcr(4) + type(4) + count(4) + alg(2) + digest(32) + esize(4) + data */
	u32 need = 4U + 4U + 4U + 2U + 32U + 4U + dlen;

	if (ro->tcg_log_len > GL2_FTPM_TCG_LOG_CAP ||
	    need > GL2_FTPM_TCG_LOG_CAP - ro->tcg_log_len)
		return;

	u8 *p = ro->tcg_log + ro->tcg_log_len;

	put_le32(p + 0, pcr);
	put_le32(p + 4, tcg_ev_type);
	put_le32(p + 8, 1); /* digest count = 1 (SHA-256) */
	put_le16(p + 12, TCG_ALG_SHA256);
	memcpy(p + 14, digest, 32);
	put_le32(p + 46, dlen);
	if (dlen)
		memcpy(p + 50, desc, dlen);
	ro->tcg_log_len += need;
}

static void gl2_ftpm_compute_ak_name(struct gl2_ftpm_state *st)
{
	u8 pub[96];
	size_t pos = 0;

	ftpm_put_be16(pub + pos, 0x0023U); pos += 2; /* TPM_ALG_ECC */
	ftpm_put_be16(pub + pos, 0x000BU); pos += 2; /* TPM_ALG_SHA256 */
	ftpm_put_be32(pub + pos, TPM2_AK_OBJECT_ATTRS_LDR); pos += 4;
	ftpm_put_be16(pub + pos, 0);       pos += 2; /* authPolicy */
	ftpm_put_be16(pub + pos, 0x0010U); pos += 2; /* symmetric = NULL */
	ftpm_put_be16(pub + pos, 0x0018U); pos += 2; /* scheme = ECDSA */
	ftpm_put_be16(pub + pos, 0x000BU); pos += 2; /* scheme.hashAlg = SHA256 */
	ftpm_put_be16(pub + pos, 0x0003U); pos += 2; /* curve = NIST_P256 */
	ftpm_put_be16(pub + pos, 0x0010U); pos += 2; /* kdf = NULL */
	ftpm_put_be16(pub + pos, 32);      pos += 2;
	memcpy(pub + pos, st->ak_pub_x, 32); pos += 32;
	ftpm_put_be16(pub + pos, 32);      pos += 2;
	memcpy(pub + pos, st->ak_pub_y, 32); pos += 32;

	ftpm_put_be16(st->ak_name, 0x000BU); /* nameAlg = SHA256 */
	ftpm_sha256_once(pub, pos, st->ak_name + 2);
}

/*
 * Derive a monitor-private boot entropy block from FDT /chosen/rng-seed (or
 * ADT /chosen/random-seed when FDT has none), then replace the FDT rng-seed,
 * FDT kaslr-seed, and ADT random-seed handed to the OS with one-way
 * derivations so the OS can never recompute GL2's master seed.
 */
static int gl2_ftpm_take_boot_entropy(void *fdt, u8 key[32])
{
	static const char dom[] = "Aurora/GL2-fTPM/BootEntropy/v1";
	static const char os_rng[] = "Aurora/GL2-fTPM/OS-rng-seed/v1";
	static const char os_kaslr[] = "Aurora/GL2-fTPM/OS-kaslr-seed/v1";
	static const char os_adt[] = "Aurora/GL2-fTPM/OS-adt-seed/v1";
	struct ftpm_sha256_ctx ctx;
	u8 out[MAX_OS_SEED_SIZE];
	u8 msg[sizeof(os_kaslr) + 4];
	u8 blk[32];
	int fdt_chosen = fdt_path_offset(fdt, "/chosen");
	int flen = 0, klen = 0;
	const void *fseed = fdt_chosen < 0 ? NULL : fdt_getprop(fdt, fdt_chosen, "rng-seed", &flen);
	const void *kaslr = fdt_chosen < 0 ? NULL : fdt_getprop(fdt, fdt_chosen, "kaslr-seed", &klen);
	int anode = adt ? adt_path_offset(adt, "/chosen") : -1;
	u32 alen = 0;
	const void *aseed = anode < 0 ? NULL : adt_getprop(adt, anode, "random-seed", &alen);
	bool have_fdt = (fseed && flen >= 32 && (u32)flen <= MAX_OS_SEED_SIZE);
	bool have_adt = (aseed && alen >= 32);
	int ret = -1;

	if (!have_fdt && !have_adt)
		return -1;

	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, dom, sizeof(dom));
	if (have_fdt)
		ftpm_sha256_update(&ctx, fseed, (size_t)flen);
	if (kaslr && klen > 0)
		ftpm_sha256_update(&ctx, kaslr, (size_t)klen);
	if (have_adt)
		ftpm_sha256_update(&ctx, aseed, alen);
	ftpm_sha256_final(&ctx, key);
	p256_wipe(&ctx, sizeof(ctx));

	if (have_fdt) {
		memcpy(msg, os_rng, sizeof(os_rng));
		for (int off = 0; off < flen; off += 32) {
			int take = flen - off < 32 ? flen - off : 32;

			ftpm_put_be32(msg + sizeof(os_rng), (u32)(off / 32));
			ftpm_hmac_sha256(key, msg, sizeof(os_rng) + 4, blk);
			memcpy(out + off, blk, (size_t)take);
		}
		if (fdt_setprop_inplace(fdt, fdt_chosen, "rng-seed", out, flen))
			goto out;
	}

	if (fdt_chosen >= 0 && kaslr && klen > 0 && klen <= 32) {
		ftpm_hmac_sha256(key, os_kaslr, sizeof(os_kaslr), blk);
		if (fdt_setprop_inplace(fdt, fdt_chosen, "kaslr-seed", blk, klen))
			goto out;
	}

	if (have_adt) {
		memcpy(msg, os_adt, sizeof(os_adt));
		for (u32 off = 0; off < alen; off += 32) {
			u32 take = alen - off < 32 ? alen - off : 32;

			ftpm_put_be32(msg + sizeof(os_adt), off / 32);
			ftpm_hmac_sha256(key, msg, sizeof(os_adt) + 4, blk);
			memcpy((u8 *)aseed + off, blk, take);
		}
	}

	ret = 0;
out:
	p256_wipe(out, sizeof(out));
	p256_wipe(blk, sizeof(blk));
	if (ret)
		p256_wipe(key, 32);
	return ret;
}

static int gl2_ftpm_seed_keys(struct gl2_ftpm_state *st,
			      struct gl2_ftpm_ro_view *ro,
			      const u8 boot_entropy[32],
			      u64 carveout_pa, const void *fdt,
			      const void *kernel)
{
	struct ftpm_sha256_ctx ctx;
	u8 master[32];
	u8 ak_seed[32];
	u64 vals[12];
	int i;

	memset(vals, 0, sizeof(vals));

	vals[0] = mrs(CNTPCT_EL0);
	vals[1] = chip_id;
	vals[2] = board_id;
	vals[3] = carveout_pa;
	vals[4] = (u64)(uintptr_t)fdt;
	vals[5] = (u64)(uintptr_t)kernel;
	for (i = 0; i < 6; i++) {
		u64 r = 0;

		if (try_rndr(&r))
			vals[6 + i] = r;
		else
			vals[6 + i] = mrs(CNTPCT_EL0) ^ ((u64)(i + 1) * 0x9e3779b97f4a7c15ULL);
	}

	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, "Aurora/GL2-fTPM/MasterSeed/v2", 30);
	ftpm_sha256_update(&ctx, boot_entropy, 32);
	ftpm_sha256_update(&ctx, vals, sizeof(vals));
	if (aura_version)
		ftpm_sha256_update(&ctx, aura_version, strlen(aura_version));
	ftpm_sha256_final(&ctx, master);
	p256_wipe(&ctx, sizeof(ctx));

	/* Derive isolated private keys kept strictly in G:RW, N:-- STATE */
	ftpm_hmac_sha256(master, "AK-P256", 7, ak_seed);
	ftpm_hmac_sha256(master, "SK", 2, st->sk);
	ftpm_hmac_sha256(master, "DRBG", 4, st->drbg_key);

	/* Generate real non-exportable NIST P-256 Attestation Key */
	int rc = ftpm_p256_keygen(ak_seed, st->ak_priv, st->ak_pub_x, st->ak_pub_y);

	if (rc == 0) {
		ftpm_p256_encode_spki(st->ak_pub_x, st->ak_pub_y, st->ak_spki);
		ftpm_sha256_once(st->ak_spki, GL2_FTPM_AK_SPKI_LEN, st->ak_hash);
		gl2_ftpm_compute_ak_name(st);

		/* Publish only public SPKI and SHA-256(SPKI) fingerprint in RO_VIEW */
		ro->ak_spki_len = GL2_FTPM_AK_SPKI_LEN;
		memcpy(ro->ak_spki, st->ak_spki, GL2_FTPM_AK_SPKI_LEN);
		memcpy(ro->ak_id, st->ak_hash, GL2_FTPM_SHA256_SIZE);
	}

	st->boot_epoch = vals[0];
	ro->boot_epoch = vals[0];

	p256_wipe(master, sizeof(master));
	p256_wipe(ak_seed, sizeof(ak_seed));
	p256_wipe(vals, sizeof(vals));

	if (rc != 0)
		printf("GL2-fTPM: failed to generate P-256 AK\n");
	else
		printf("GL2-fTPM: provisioned P-256 AK (re-derived OS seeds)\n");
	return rc;
}

static u64 fdt_read_cells(const fdt32_t *p, int cells)
{
	u64 v = 0;

	for (int i = 0; i < cells; i++)
		v = (v << 32) | (u64)fdt32_to_cpu(p[i]);
	return v;
}

static bool fdt_translate_one(const void *fdt, int parent, int ac, int sc,
			      u64 addr, u64 size, u64 *out_pa)
{
	if (parent <= 0) {
		*out_pa = addr;
		return true;
	}

	int rlen = 0;
	const fdt32_t *rng = fdt_getprop(fdt, parent, "ranges", &rlen);

	if (!rng)
		return false;
	if (rlen == 0) {
		*out_pa = addr;
		return true;
	}

	int pac = fdt_address_cells(fdt, fdt_parent_offset(fdt, parent));

	if (pac < 1 || pac > 2)
		pac = 2;
	int stride = (ac + pac + sc) * 4;

	if (stride <= 0)
		return false;
	for (int off = 0; off + stride <= rlen; off += stride) {
		const fdt32_t *e = rng + (off / 4);
		u64 cbase = fdt_read_cells(e, ac);
		u64 pbase = fdt_read_cells(e + ac, pac);
		u64 rsize = fdt_read_cells(e + ac + pac, sc);

		if (addr >= cbase && addr - cbase <= rsize &&
		    size <= rsize - (addr - cbase)) {
			*out_pa = pbase + (addr - cbase);
			return true;
		}
	}
	return false;
}

static u32 gl2_ftpm_classify_mmio_compat(const char *compat, int len, u32 *flags_out)
{
	int pos = 0;

	*flags_out = GL2_PPL_MMIO_FLAG_DMA_GUARD;
	while (pos < len) {
		const char *s = compat + pos;
		size_t slen = strnlen(s, (size_t)(len - pos));

		if (slen >= 5 && strncmp(s, "apple,", 6) == 0) {
			if (strstr(s, "dart")) {
				u32 flags = GL2_PPL_MMIO_FLAG_DMA_GUARD |
					    GL2_PPL_MMIO_FLAG_GL2_MEDIATED;

				if (!strstr(s, "t8020") && !strstr(s, "t8103") &&
				    !strstr(s, "t6000"))
					flags |= GL2_PPL_MMIO_FLAG_DART_T8110;
				*flags_out = flags;
				return GL2_PPL_MMIO_KIND_DART;
			}
			if (strstr(s, "sart")) {
				u32 flags = GL2_PPL_MMIO_FLAG_DMA_GUARD |
					    GL2_PPL_MMIO_FLAG_GL2_MEDIATED;

				if (strstr(s, "t6050") || strstr(s, "t8152"))
					flags |= GL2_PPL_MMIO_FLAG_SART_V4;
				*flags_out = flags;
				return GL2_PPL_MMIO_KIND_SART;
			}
			if (strcmp(s, "apple,sep") == 0 || strstr(s, "-sep"))
				return GL2_PPL_MMIO_KIND_SEP;
			if (strstr(s, "agx"))
				return GL2_PPL_MMIO_KIND_GPU_UAT;
		}
		pos += (int)slen + 1;
	}
	return 0;
}

static void gl2_ftpm_add_mmio_boot(struct gl2_ftpm_state *st,
				   struct gl2_ftpm_ro_view *ro,
				   u64 pa, u64 size, u32 kind, u32 flags)
{
	if (!size || pa > UINT64_MAX - size)
		return;

	u64 mask = (u64)GL2_FTPM_PAGE_SIZE - 1ULL;
	u64 aligned_pa = pa & ~mask;
	u64 end = (pa + size + mask) & ~mask;

	if (end <= aligned_pa)
		return;
	u64 aligned_sz = end - aligned_pa;

	for (u32 i = 0; i < st->ppl.mmio_count && i < GL2_PPL_MAX_MMIO; i++) {
		if (st->ppl.mmio[i].base == aligned_pa &&
		    st->ppl.mmio[i].size == aligned_sz)
			return;
	}
	if (st->ppl.mmio_count >= GL2_PPL_MAX_MMIO)
		return;

	struct gl2_ppl_mmio_range *r = &st->ppl.mmio[st->ppl.mmio_count++];

	r->base = aligned_pa;
	r->size = aligned_sz;
	r->kind = kind;
	r->flags = flags;
	ro->ppl_mmio_count = st->ppl.mmio_count;
}

static void gl2_ftpm_register_fdt_mmio(struct gl2_ftpm_state *st,
				       struct gl2_ftpm_ro_view *ro,
				       const void *fdt)
{
	int depth = 0;
	int parents[8] = { 0 };

	for (int node = fdt_next_node(fdt, 0, &depth);
	     node >= 0 && depth > 0;
	     node = fdt_next_node(fdt, node, &depth)) {
		if (depth < 8)
			parents[depth] = node;
		if (depth > 3)
			continue;

		int clen = 0;
		const char *compat = fdt_getprop(fdt, node, "compatible", &clen);

		if (!compat || clen <= 0)
			continue;

		u32 base_flags = GL2_PPL_MMIO_FLAG_DMA_GUARD;
		u32 kind = gl2_ftpm_classify_mmio_compat(compat, clen, &base_flags);

		if (!kind)
			continue;

		int parent = parents[depth - 1];
		int ac = fdt_address_cells(fdt, parent);
		int sc = fdt_size_cells(fdt, parent);

		if (ac < 1 || ac > 2 || sc < 1 || sc > 2)
			continue;

		int rlen = 0;
		const fdt32_t *reg = fdt_getprop(fdt, node, "reg", &rlen);

		if (!reg || rlen <= 0)
			continue;

		int stride = (ac + sc) * 4;

		for (int off = 0; off + stride <= rlen; off += stride) {
			const fdt32_t *e = reg + (off / 4);
			u64 addr = fdt_read_cells(e, ac);
			u64 size = fdt_read_cells(e + ac, sc);
			u64 pa = 0;
			u32 rflags = (off == 0) ? base_flags : GL2_PPL_MMIO_FLAG_DMA_GUARD;

			if (!size)
				continue;
			if (!fdt_translate_one(fdt, parent, ac, sc, addr, size, &pa))
				continue;
			gl2_ftpm_add_mmio_boot(st, ro, pa, size, kind, rflags);
		}
	}
}

static bool ranges_overlap(u64 a_start, u64 a_size, u64 b_start, u64 b_size);
static bool gl2_ftpm_region_clear_range(const void *fdt, const void *kernel,
					u64 phys, u64 size);

static int gl2_ftpm_init_ppl(struct gl2_ftpm_state *st,
			     struct gl2_ftpm_ro_view *ro, const void *fdt,
			     const void *kernel, u64 phys)
{
	u64 dram_base = cur_boot_args.phys_base;
	u64 dram_end = dram_base + (mem_size_actual ? mem_size_actual : cur_boot_args.mem_size);

	/* Union with FDT /memory* ranges so every Linux DRAM page is covered. */
	int sub;

	fdt_for_each_subnode(sub, fdt, 0) {
		const char *dtype = fdt_getprop(fdt, sub, "device_type", NULL);

		if (!dtype || strcmp(dtype, "memory") != 0)
			continue;
		int rlen = 0;
		const fdt64_t *reg = fdt_getprop(fdt, sub, "reg", &rlen);

		if (!reg || rlen < 16)
			continue;
		for (int i = 0; i + 16 <= rlen; i += 16) {
			u64 b = fdt64_to_cpu(reg[i / 8]);
			u64 s = fdt64_to_cpu(reg[i / 8 + 1]);

			if (!s || b > UINT64_MAX - s)
				continue;
			if (!dram_base || b < dram_base)
				dram_base = b;
			if (b + s > dram_end)
				dram_end = b + s;
		}
	}

	u64 dram_size = (dram_end > dram_base) ? (dram_end - dram_base) : 0;
	u64 max_pages = (dram_size + GL2_FTPM_PAGE_SIZE - 1ULL) >> 14;

	if (max_pages > GL2_PPL_MAX_PAGES)
		max_pages = GL2_PPL_MAX_PAGES;

	st->ppl.dram_base = dram_base;
	st->ppl.dram_size = dram_size;
	st->ppl.max_pages = max_pages;
	st->ppl.carveout_pa = phys;
	st->ppl.carveout_size = GL2_FTPM_TOTAL_SIZE;
	ro->ppl_dram_base = dram_base;
	ro->ppl_dram_size = dram_size;

	/*
	 * Allocate dynamically sized PPL metadata (PPL_TABLE + PPL_WRC +
	 * PPL_L2_WRC) in general DRAM outside the CTXR exec window so only the
	 * 720 KiB core consumes CTXR exec space while scaling up to 512 GiB.
	 */
	u64 mask = (u64)GL2_FTPM_PAGE_SIZE - 1ULL;
	u64 tbl_bytes = (max_pages + 1ULL) >> 1;
	u64 tbl_size = (tbl_bytes + mask) & ~mask;
	u64 wrc_size = ((max_pages * sizeof(uint16_t)) + mask) & ~mask;
	u64 l2_blocks = (max_pages + 2047ULL) >> 11;
	u64 l2_wrc_size = ((l2_blocks * sizeof(uint16_t)) + mask) & ~mask;

	if (tbl_size == 0)
		tbl_size = GL2_FTPM_PAGE_SIZE;
	if (tbl_size > GL2_PPL_TABLE_MAX_SIZE)
		tbl_size = GL2_PPL_TABLE_MAX_SIZE;
	if (wrc_size == 0)
		wrc_size = GL2_FTPM_PAGE_SIZE;
	if (wrc_size > GL2_PPL_WRC_MAX_SIZE)
		wrc_size = GL2_PPL_WRC_MAX_SIZE;
	if (l2_wrc_size == 0)
		l2_wrc_size = GL2_FTPM_PAGE_SIZE;
	if (l2_wrc_size > GL2_PPL_L2_WRC_MAX_SIZE)
		l2_wrc_size = GL2_PPL_L2_WRC_MAX_SIZE;
	u64 meta_size = tbl_size + wrc_size + l2_wrc_size;

	if (meta_size > GL2_PPL_META_MAX_SIZE) {
		printf("GL2-fTPM: PPL metadata size 0x%lx exceeds cap\n", meta_size);
		return -1;
	}

	u8 *meta = heapblock_alloc_aligned((size_t)meta_size, SZ_16K);

	if (!meta) {
		printf("GL2-fTPM: failed to allocate %lu KiB PPL metadata\n",
		       meta_size >> 10);
		return -1;
	}
	u64 meta_pa = (u64)(uintptr_t)meta;

	if (ranges_overlap(meta_pa, meta_size, phys, GL2_FTPM_TOTAL_SIZE) ||
	    !gl2_ftpm_region_clear_range(fdt, kernel, meta_pa, meta_size)) {
		printf("GL2-fTPM: PPL metadata 0x%lx+%lu KiB overlaps reserved region\n",
		       meta_pa, meta_size >> 10);
		return -1;
	}
	memset(meta, 0, (size_t)meta_size);
	st->ppl.meta_pa = meta_pa;
	st->ppl.meta_size = meta_size;
	st->ppl.tbl_size = tbl_size;
	st->ppl.wrc_off = GL2_PPL_TABLE_OFF + tbl_size;
	st->ppl.wrc_size = wrc_size;
	st->ppl.l2_wrc_off = GL2_PPL_TABLE_OFF + tbl_size + wrc_size;
	st->ppl.l2_wrc_size = l2_wrc_size;

	/* Pre-populate PPL_TABLE entries for the GL2 core carveout and PPL metadata. */
	u8 *tbl = meta;

	for (u64 off = 0; off < GL2_FTPM_TOTAL_SIZE; off += GL2_FTPM_PAGE_SIZE) {
		u64 pa = phys + off;

		if (pa < dram_base || pa - dram_base >= dram_size)
			continue;
		u64 idx = (pa - dram_base) >> 14;

		if (idx >= max_pages || (idx >> 1) >= tbl_size)
			continue;

		u8 type = GL2_PPL_TYPE_PRIVATE;

		if (off >= GL2_FTPM_RO_OFF && off < GL2_FTPM_RO_OFF + GL2_FTPM_RO_SIZE)
			type = GL2_PPL_TYPE_RO_VIEW;
		else if (off >= GL2_FTPM_MBOX_OFF && off < GL2_FTPM_MBOX_OFF + GL2_FTPM_MBOX_SIZE)
			type = GL2_PPL_TYPE_MAILBOX;

		if (idx & 1ULL)
			tbl[idx >> 1] = (u8)((tbl[idx >> 1] & 0x0fU) | (type << 4));
		else
			tbl[idx >> 1] = (u8)((tbl[idx >> 1] & 0xf0U) | type);
	}

	for (u64 off = 0; off < meta_size; off += GL2_FTPM_PAGE_SIZE) {
		u64 pa = meta_pa + off;

		if (pa < dram_base || pa - dram_base >= dram_size)
			continue;
		u64 idx = (pa - dram_base) >> 14;

		if (idx >= max_pages || (idx >> 1) >= tbl_size)
			continue;
		if (idx & 1ULL)
			tbl[idx >> 1] = (u8)((tbl[idx >> 1] & 0x0fU) |
					     (GL2_PPL_TYPE_PRIVATE << 4));
		else
			tbl[idx >> 1] = (u8)((tbl[idx >> 1] & 0xf0U) |
					     GL2_PPL_TYPE_PRIVATE);
	}

	dc_cvac_range(meta, (size_t)meta_size);
	gl2_ftpm_register_fdt_mmio(st, ro, fdt);
	return 0;
}

static void gl2_ftpm_init_cpu_slots(struct gl2_ftpm_state *st)
{
	/*
	 * Leave all slots empty so each online CPU claims its own slot using
	 * its live hardware MPIDR_EL1 (including Aff2 on multi-cluster /
	 * multi-die SoCs) and re-matches the same slot across S2R wake.
	 */
	for (u32 i = 0; i < GL2_FTPM_MAX_CPUS; i++)
		st->cpu_mpidr[i] = GL2_FTPM_MPIDR_EMPTY;
}

static void gl2_ftpm_boot_extend(struct gl2_ftpm_state *st,
				 struct gl2_ftpm_ro_view *ro,
				 u32 pcr, u32 ev_type, u32 tcg_ev_type,
				 const void *data, size_t len,
				 const char *desc)
{
	u8 digest[32];
	u8 pair[64];

	ftpm_sha256_once(data, len, digest);
	memcpy(pair, st->pcrs[pcr], 32);
	memcpy(pair + 32, digest, 32);
	ftpm_sha256_once(pair, 64, st->pcrs[pcr]);
	memcpy(ro->pcrs[pcr], st->pcrs[pcr], 32);
	ro->pcr_gen++;
	ro->boot_measured_mask |= (1U << pcr);

	if (ro->event_count < GL2_FTPM_MAX_EVENTS) {
		struct gl2_ftpm_event *ev = &ro->log[ro->event_count++];

		ev->pcr_index = pcr;
		ev->event_type = ev_type;
		ev->seq = ro->pcr_gen;
		memcpy(ev->digest, digest, 32);
		memset(ev->desc, 0, sizeof(ev->desc));
		if (desc) {
			size_t n = strlen(desc);

			if (n >= sizeof(ev->desc))
				n = sizeof(ev->desc) - 1;
			memcpy(ev->desc, desc, n);
		}
	}

	gl2_ftpm_tcg_log_append(ro, pcr, tcg_ev_type, digest, desc);
}

static bool ranges_overlap(u64 a_start, u64 a_size, u64 b_start, u64 b_size)
{
	if (!a_size || !b_size)
		return false;
	u64 a_end = a_start + a_size;
	u64 b_end = b_start + b_size;

	if (a_end < a_start || b_end < b_start)
		return true;
	return a_start < b_end && b_start < a_end;
}

static bool read_fdt_u64_prop(const void *fdt, int node, const char *prop, u64 *out)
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

static bool gl2_ftpm_region_clear_range(const void *fdt, const void *kernel,
					u64 phys, u64 size)
{

	if (ranges_overlap(phys, size, (u64)(uintptr_t)fdt, fdt_totalsize(fdt)))
		return false;

	if (kernel) {
		const u8 *kp = (const u8 *)kernel;
		u32 magic = 0;
		u64 img_sz = 0;

		memcpy(&magic, kp + 56, 4);
		memcpy(&img_sz, kp + 16, 8);
		if (magic == ARM64_IMAGE_MAGIC && img_sz >= 0x1000 &&
		    img_sz <= 0x20000000ULL &&
		    ranges_overlap(phys, size, (u64)(uintptr_t)kernel, img_sz))
			return false;
	}

	int chosen = fdt_path_offset(fdt, "/chosen");

	if (chosen >= 0) {
		u64 initrd_start = 0, initrd_end = 0;

		if (read_fdt_u64_prop(fdt, chosen, "linux,initrd-start", &initrd_start) &&
		    read_fdt_u64_prop(fdt, chosen, "linux,initrd-end", &initrd_end) &&
		    initrd_end > initrd_start &&
		    ranges_overlap(phys, size, initrd_start, initrd_end - initrd_start))
			return false;
	}

	int resv = fdt_path_offset(fdt, "/reserved-memory");

	if (resv >= 0) {
		int sub;

		fdt_for_each_subnode(sub, fdt, resv) {
			int rlen = 0;
			const fdt64_t *reg = fdt_getprop(fdt, sub, "reg", &rlen);

			if (reg && rlen >= 16) {
				u64 rbase = fdt64_to_cpu(reg[0]);
				u64 rsize = fdt64_to_cpu(reg[1]);

				if (ranges_overlap(phys, size, rbase, rsize))
					return false;
			}
		}
	}

	return true;
}

static int gl2_ftpm_add_dt_nodes(void *fdt, int fdt_bufsize, u64 phys,
				 u64 meta_pa, u64 meta_size)
{
	if (fdt_open_into(fdt, fdt, fdt_bufsize))
		return -1;

	int resv = fdt_path_offset(fdt, "/reserved-memory");
	if (resv < 0) {
		resv = fdt_add_subnode(fdt, 0, "reserved-memory");
		if (resv < 0 ||
		    fdt_setprop_u32(fdt, resv, "#address-cells", 2) ||
		    fdt_setprop_u32(fdt, resv, "#size-cells", 2) ||
		    fdt_setprop_empty(fdt, resv, "ranges"))
			return -1;
	}

	char name[64];
	snprintf(name, sizeof(name), "aura-gl2-ftpm@%lx", phys);
	int rnode = fdt_subnode_offset(fdt, resv, name);
	if (rnode < 0)
		rnode = fdt_add_subnode(fdt, resv, name);
	if (rnode < 0)
		return -1;

	fdt64_t reg[2] = { cpu_to_fdt64(phys), cpu_to_fdt64(GL2_FTPM_TOTAL_SIZE) };
	if (fdt_setprop(fdt, rnode, "reg", reg, sizeof(reg)) ||
	    fdt_setprop_empty(fdt, rnode, "no-map"))
		return -1;

	if (meta_size) {
		char mname[64];

		snprintf(mname, sizeof(mname), "aura-gl2-ppl-meta@%lx", meta_pa);
		int mnode = fdt_subnode_offset(fdt, resv, mname);

		if (mnode < 0)
			mnode = fdt_add_subnode(fdt, resv, mname);
		if (mnode < 0)
			return -1;
		fdt64_t mreg[2] = { cpu_to_fdt64(meta_pa), cpu_to_fdt64(meta_size) };

		if (fdt_setprop(fdt, mnode, "reg", mreg, sizeof(mreg)) ||
		    fdt_setprop_empty(fdt, mnode, "no-map"))
			return -1;
	}

	int dnode = fdt_path_offset(fdt, "/aura-gl2-ftpm");
	if (dnode < 0)
		dnode = fdt_add_subnode(fdt, 0, "aura-gl2-ftpm");
	if (dnode < 0)
		return -1;

	fdt64_t dreg[4] = {
		cpu_to_fdt64(phys), cpu_to_fdt64(GL2_FTPM_TOTAL_SIZE),
		cpu_to_fdt64(meta_pa), cpu_to_fdt64(meta_size),
	};
	size_t dreg_sz = meta_size ? sizeof(dreg) : sizeof(reg);

	if (fdt_setprop_string(fdt, dnode, "compatible", "aurora,gl2-ftpm-v1") ||
	    fdt_setprop(fdt, dnode, "reg", dreg, (int)dreg_sz) ||
	    fdt_setprop_string(fdt, dnode, "status", "okay"))
		return -1;

	if (fdt_pack(fdt))
		return -1;

	return 0;
}

int gl2_ftpm_install(void *fdt, int fdt_bufsize, const void *kernel)
{
	if (!cpu_supports_gl2_ftpm())
		return 0;

	size_t blob_size = (size_t)(gl2_ftpm_blob_end - gl2_ftpm_blob_start);
	if (blob_size == 0 || blob_size > GL2_FTPM_CODE_SIZE) {
		printf("GL2-fTPM: invalid resident blob size %zu\n", blob_size);
		return -1;
	}

	u8 *base = NULL;
	u64 phys = 0;
	u64 ctxr_base = 0, ctxr_size = 0;
	u8 boot_entropy[32];

	if (gl2_ftpm_take_boot_entropy(fdt, boot_entropy)) {
		printf("GL2-fTPM: no usable boot random seed to key monitor\n");
		return -1;
	}

	/*
	 * On CTXR-confined Macs (M4/M5), secondary CPUs can only fetch
	 * privileged instructions inside CTXR_D, and Linux's
	 * execmem_confine_arch_verify() verifies every PTE_PXN=0 mapping lies
	 * inside aurora,ctxr-exec-window. Place the 720 KiB no-map carveout
	 * 8 MiB below the top of the OS exec window after verifying zero
	 * overlap with FDT, kernel, initrd, or existing reserved-memory nodes.
	 */
	if (ctxr_exec_window(&ctxr_base, &ctxr_size) &&
	    ctxr_size >= (16ULL * SZ_1M)) {
		u64 mask = (u64)GL2_FTPM_PAGE_SIZE - 1ULL;
		u64 cand = 0;

		/* Probe downward from ctxr_top - 2 MiB in 2 MiB steps to stay clear of reservations. */
		for (u64 off = 2ULL * SZ_1M; off <= 8ULL * SZ_1M && off < ctxr_size;
		     off += 2ULL * SZ_1M) {
			u64 try_pa = (ctxr_base + ctxr_size - off) & ~mask;

			if (gl2_ftpm_region_clear_range(fdt, kernel, try_pa,
							GL2_FTPM_TOTAL_SIZE)) {
				cand = try_pa;
				break;
			}
		}
		if (!cand) {
			printf("GL2-fTPM: no clear 720 KiB CTXR placement in 0x%lx+%lu MiB\n",
			       ctxr_base, ctxr_size >> 20);
			p256_wipe(boot_entropy, sizeof(boot_entropy));
			return -1;
		}
		phys = cand;
		base = (u8 *)(uintptr_t)phys;
	} else {
		base = heapblock_alloc_aligned(GL2_FTPM_TOTAL_SIZE, SZ_16K);
		phys = (u64)(uintptr_t)base;
	}

	memset(base, 0, GL2_FTPM_TOTAL_SIZE);
	memcpy(base + GL2_FTPM_CODE_OFF, gl2_ftpm_blob_start, blob_size);

	u8 blob_hash[GL2_FTPM_SHA256_SIZE];

	ftpm_sha256_once(base + GL2_FTPM_CODE_OFF, blob_size, blob_hash);
	if (memcmp(blob_hash, gl2_ftpm_blob_sha256, sizeof(blob_hash)) != 0) {
		printf("GL2-fTPM: resident blob SHA-256 mismatch after copy (corrupted stage2 tail?)\n");
		p256_wipe(boot_entropy, sizeof(boot_entropy));
		p256_wipe(base, GL2_FTPM_TOTAL_SIZE);
		return -1;
	}

	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro = (struct gl2_ftpm_ro_view *)(base + GL2_FTPM_RO_OFF);

	st->magic = GL2_FTPM_STATE_MAGIC;
	ro->magic = GL2_FTPM_RO_MAGIC;
	ro->version = GL2_FTPM_ABI_VERSION;
	ro->pcr_count = GL2_FTPM_PCR_COUNT;
	ro->secboot_enforcing = secboot_enforcing() ? 1U : 0U;

	gl2_ftpm_init_cpu_slots(st);
	if (gl2_ftpm_init_ppl(st, ro, fdt, kernel, phys)) {
		p256_wipe(boot_entropy, sizeof(boot_entropy));
		p256_wipe(base, GL2_FTPM_TOTAL_SIZE);
		return -1;
	}
	gl2_ftpm_tcg_log_init(ro);

	int seed_rc = gl2_ftpm_seed_keys(st, ro, boot_entropy, phys, fdt, kernel);

	p256_wipe(boot_entropy, sizeof(boot_entropy));
	if (seed_rc) {
		p256_wipe(base, GL2_FTPM_TOTAL_SIZE);
		return -1;
	}

	if (gl2_ftpm_add_dt_nodes(fdt, fdt_bufsize, phys,
				  st->ppl.meta_pa, st->ppl.meta_size)) {
		printf("GL2-fTPM: failed to publish DT nodes\n");
		p256_wipe(base, GL2_FTPM_TOTAL_SIZE);
		return -1;
	}

	/* PCR 0: Aura resident GL2 fTPM code + Aura build version */
	gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_CODE, TCG_EV_POST_CODE,
			     base + GL2_FTPM_CODE_OFF, blob_size, "aura:gl2-ftpm-code");
	if (aura_version && aura_version[0])
		gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_VER, TCG_EV_S_CRTM_VERSION,
				     aura_version, strlen(aura_version), "aura:version");

	/* PCR 1: Final packed FDT handed to next stage */
	gl2_ftpm_boot_extend(st, ro, 1, GL2_FTPM_EV_LINUX_FDT, TCG_EV_EVENT_TAG,
			     fdt, fdt_totalsize(fdt), "aura:handoff-fdt");

	/* PCR 4: Next-stage ARM64 Image (Linux kernel or U-Boot) */
	if (kernel) {
		const u8 *kp = (const u8 *)kernel;
		u32 magic = 0;
		u64 img_sz = 0;

		memcpy(&magic, kp + 56, 4);
		memcpy(&img_sz, kp + 16, 8);
		if (magic == ARM64_IMAGE_MAGIC && img_sz >= 0x1000 &&
		    img_sz <= 0x20000000ULL) {
			/* Hash the entire next-stage image so no unmeasured tail remains. */
			gl2_ftpm_boot_extend(st, ro, 4, GL2_FTPM_EV_KERNEL_IMG,
					     TCG_EV_EFI_ACTION, kp, (size_t)img_sz,
					     "aura:next-stage-image");
		}
	}

	/* PCR 7: Stage 2 secure boot enforcement state */
	{
		const char *sb_state = ro->secboot_enforcing ?
			"secboot=enforce" : "secboot=audit";
		gl2_ftpm_boot_extend(st, ro, 7, GL2_FTPM_EV_SECBOOT,
				     TCG_EV_EFI_VARIABLE_BOOT, sb_state,
				     strlen(sb_state), "aura:secboot-policy");
	}

	/* PCR 8 & 9: /chosen bootargs and initrd (when booting Linux directly) */
	int chosen = fdt_path_offset(fdt, "/chosen");
	if (chosen >= 0) {
		int blen = 0;
		const char *bootargs = fdt_getprop(fdt, chosen, "bootargs", &blen);

		if (bootargs && blen > 0)
			gl2_ftpm_boot_extend(st, ro, 8, GL2_FTPM_EV_BOOTARGS,
					     TCG_EV_ACTION, bootargs, (size_t)blen,
					     "aura:bootargs");

		u64 initrd_start = 0, initrd_end = 0;
		if (read_fdt_u64_prop(fdt, chosen, "linux,initrd-start", &initrd_start) &&
		    read_fdt_u64_prop(fdt, chosen, "linux,initrd-end", &initrd_end) &&
		    initrd_end > initrd_start) {
			gl2_ftpm_boot_extend(st, ro, 9, GL2_FTPM_EV_INITRD,
					     TCG_EV_ACTION,
					     (const void *)(uintptr_t)initrd_start,
					     (size_t)(initrd_end - initrd_start),
					     "aura:initrd");
		}
	}

	dc_cvac_range(base, GL2_FTPM_TOTAL_SIZE);
	dc_cvac_range(fdt, fdt_totalsize(fdt));
	sysop("dsb sy");
	ic_ialluis();

	printf("GL2-fTPM: installed at 0x%lx (%u KiB core, ppl_meta 0x%lx+%lu KiB, blob %zu B, mask 0x%x, %u events, tcg_log %u B, ppl_mmio %u)\n",
	       phys, GL2_FTPM_TOTAL_SIZE >> 10, st->ppl.meta_pa,
	       st->ppl.meta_size >> 10, blob_size,
	       ro->boot_measured_mask, ro->event_count, ro->tcg_log_len,
	       ro->ppl_mmio_count);
	return 0;
}
