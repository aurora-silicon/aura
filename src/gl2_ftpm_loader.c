/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Aura Stage 2 boot-time installer for the resident GL2 fTPM monitor.
 * Allocates a 336 KiB 16 KiB-aligned no-map carveout, copies the PIC GL2
 * monitor binary, seeds private keys in STATE, measures boot artifacts into
 * PCRs 0, 1, 4, 7, 8, and 9, publishes /reserved-memory and /aura-gl2-ftpm in
 * the handoff FDT, and cleans caches before Linux takes over.
 */

#include "../build/build_cfg.h"

#include "gl2_ftpm_loader.h"
#include "gl2_ftpm_abi.h"
#include "gl2_ptmon_abi.h"
#include "gl2_ftpm_ak.h"
#include "gl2_ftpm_log.h"
#include "gl2_ftpm_nv_load.h"
#include "secboot.h"
#ifdef ESP_STAGE2
#include "sep_csr.h"
#include "sep_xarm.h"
#endif
#ifdef GL2_PTMON
#include "boot_options.h"
#include "fb.h"
#include "gl2_pt_core.h"
#include "gl2_pt_dma.h"
#include "gl2_pt_dt.h"
#include "gl2_ptmon_select.h"
#include "proxy_fallback.h"
#include "uartproxy.h"
#include "../build/gl2_ptmon_blob_hash.h"
#endif

#include "adt.h"
#include "cpu_regs.h"
#include "ctxr_exec.h"
#include "dart.h"
#include "exception.h"
#include "heapblock.h"
#include "malloc.h"
#include "memory.h"
#include "pmgr.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "types.h"
#include "utils.h"
#include "xnuboot.h"

#include "libfdt/libfdt.h"
#include "tinf/tinf.h"

extern const u8 gl2_ftpm_blob_start[];
extern const u8 gl2_ftpm_blob_end[];
#ifdef GL2_PTMON
extern const u8 gl2_ptmon_blob_start[];
extern const u8 gl2_ptmon_blob_end[];
#endif
extern const char *const aura_version;
extern u64 mem_size_actual;
extern u64 relocated_from;

#define SYS_ID_AA64MMFR3_EL1_REG sys_reg(3, 0, 0, 7, 3)
#define SYS_RNDR_REG             sys_reg(3, 3, 2, 4, 0)
#define ARM64_IMAGE_MAGIC        0x644d5241U /* "ARM\x64" */
#define MAX_OS_SEED_SIZE         256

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

/*
 * The monitor's keys need entropy, and no CPU this runs on has RNDR: the timer
 * and the addresses mixed in below are no secret, and boot_epoch publishes the
 * first timer read. /chosen/rng-seed is what this boot has (from the SEP, or
 * iBoot's seed), so take it from there, and then replace what the OS is handed
 * with one-way derivations of it: the OS must not hold the monitor's seed.
 * The OS is handed the ADT too, where iBoot's seed is /chosen/random-seed, so
 * that copy is replaced the same way: a tree prepared again after a failed
 * handoff still finds a seed there.
 * Fails if the tree has no seed to take.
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
	int len = 0, klen = 0;
	int ret = -1;

	int chosen = fdt_path_offset(fdt, "/chosen");
	if (chosen < 0)
		return -1;

	const void *seed = fdt_getprop(fdt, chosen, "rng-seed", &len);
	if (!seed || len < 32 || len > MAX_OS_SEED_SIZE)
		return -1;
	const void *kaslr = fdt_getprop(fdt, chosen, "kaslr-seed", &klen);

	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, dom, sizeof(dom));
	ftpm_sha256_update(&ctx, seed, len);
	if (kaslr && klen > 0)
		ftpm_sha256_update(&ctx, kaslr, klen);
	ftpm_sha256_final(&ctx, key);
	for (size_t i = 0; i < sizeof(ctx); i++)
		((volatile u8 *)&ctx)[i] = 0;

	memcpy(msg, os_rng, sizeof(os_rng));
	for (int off = 0; off < len; off += 32) {
		int take = len - off < 32 ? len - off : 32;

		ftpm_put_be32(msg + sizeof(os_rng), off / 32);
		ftpm_hmac_sha256(key, msg, sizeof(os_rng) + 4, blk);
		memcpy(out + off, blk, take);
	}
	if (fdt_setprop_inplace(fdt, chosen, "rng-seed", out, len))
		goto out;

	if (kaslr && klen > 0 && klen <= 32) {
		ftpm_hmac_sha256(key, os_kaslr, sizeof(os_kaslr), blk);
		if (fdt_setprop_inplace(fdt, chosen, "kaslr-seed", blk, klen))
			goto out;
	}

	int anode = adt_path_offset(adt, "/chosen");
	u32 alen = 0;
	const void *aseed = anode < 0 ? NULL : adt_getprop(adt, anode, "random-seed", &alen);

	memcpy(msg, os_adt, sizeof(os_adt));
	for (u32 off = 0; aseed && off < alen; off += 32) {
		u32 take = alen - off < 32 ? alen - off : 32;

		ftpm_put_be32(msg + sizeof(os_adt), off / 32);
		ftpm_hmac_sha256(key, msg, sizeof(os_adt) + 4, blk);
		memcpy((u8 *)aseed + off, blk, take);
	}
	ret = 0;
out:
	for (size_t i = 0; i < sizeof(out); i++)
		((volatile u8 *)out)[i] = 0;
	for (size_t i = 0; i < sizeof(blk); i++)
		((volatile u8 *)blk)[i] = 0;
	if (ret)
		for (int i = 0; i < 32; i++)
			((volatile u8 *)key)[i] = 0;
	return ret;
}

static bool gl2_adt_read_u64_or_u32(int node, const char *prop, u64 *out)
{
	u32 len = 0;
	const void *p = adt_getprop(adt, node, prop, &len);

	if (!p)
		return false;
	if (len == 8) {
		u64 v = 0;

		memcpy(&v, p, 8);
		*out = v;
		return true;
	}
	if (len == 4) {
		u32 v = 0;

		memcpy(&v, p, 4);
		*out = v;
		return true;
	}
	return false;
}

static bool gl2_hw_hmac_run(u64 base, u32 cfg, const u32 *words, u32 nwords, u8 out[48])
{
	if (!base || !nwords || nwords > 32)
		return false;

	if ((read32(base + 0x14) & 0x3ffU) >= 4U)
		return false;

	write32(base + 0x08, cfg);
	write32(base + 0x1c, nwords * 4U);
	write32(base + 0x08, cfg | 2U);

	if (poll32(base + 0x0c, 1U, 0U, 20000U) < 0)
		return false;
	for (u32 i = 0; i < nwords; i++)
		write32(base + 0x200U + 4U * i, words[i]);
	write32(base + 0x0c, 1U);

	if (poll32(base + 0x08, 2U, 0U, 20000U) < 0)
		return false;

	u32 st = read32(base + 0x14);

	if (st >= 4U || !(st & 2U))
		return false;

	for (u32 i = 0; i < 12U; i++) {
		u32 w = read32(base + 0x100U + 4U * i);

		memcpy(out + 4U * i, &w, 4U);
	}
	return true;
}

#define SIO_AES_REG_CONTROL		0x08U
#define SIO_AES_CTRL_START		BIT(0)
#define SIO_AES_CTRL_STOP		BIT(1)
#define SIO_AES_CTRL_CLEAR_FIFO		BIT(2)
#define SIO_AES_CTRL_RESET		BIT(3)
#define SIO_AES_REG_READINESS		0x0cU
#define SIO_AES_REG_IRQ_STATUS		0x18U
#define SIO_AES_REG_IRQ_ENABLE		0x1cU
#define SIO_AES_IRQ_FLAG		BIT(5)
#define SIO_AES_IRQ_ERR_MASK		(BIT(1) | BIT(2) | BIT(7) | BIT(11) | BIT(13) | BIT(17))
#define SIO_AES_REG_FIFO_STATUS		0x24U
#define SIO_AES_FIFO_FULL		BIT(2)
#define SIO_AES_REG_CMD_FIFO		0x200U

/* SET_KEY: slot 0, hardware UID1 (select=1), 256-bit (len=2), encrypt=1, ECB (mode=0). */
#define SIO_AES_CMD_SET_KEY_UID1_ENC	0x11900000U
/* CRYPT: slot 0, iv 0, 32 bytes (2 blocks). */
#define SIO_AES_CMD_CRYPT_32B		0x50000020U
/* BARRIER with IRQ flag set. */
#define SIO_AES_CMD_BARRIER_IRQ		0x88000000U

#define SIO_AES_DIS_ENABLED_MAGIC	0xa050c030U
#define SIO_AES_DIS_LOCK_MAGIC		0xa55ac33cU
#define SIO_AES_STAGE2_IOVA		0x40000ULL

static bool gl2_sio_aes_push(u64 base, u32 word)
{
	if (poll32(base + SIO_AES_REG_FIFO_STATUS, SIO_AES_FIFO_FULL, 0U, 20000U) < 0)
		return false;
	write32(base + SIO_AES_REG_CMD_FIFO, word);
	return true;
}

/*
 * Always latch the SoC AES engine's one-way hardware UID1 key-disable register
 * before handing off to EL2/Linux, and derive a cold-boot-persistent hardware
 * root key ONLY when full GL2 page-table & DMA isolation is active. Restores
 * the AES DART stream and both PMGR states cleanly in reverse order.
 */
static bool gl2_ftpm_probe_hw_uid1(struct gl2_ftpm_state *st, bool isolate_full)
{
	if (!adt)
		return false;

	int aes_path[8];
	int aes_node = adt_path_offset_trace(adt, "/arm-io/aes", aes_path);
	if (aes_node < 0)
		return false;

	u64 aes_pa = 0, aes_sz = 0, dis_pa = 0, dis_sz = 0;
	if (adt_get_reg(adt, aes_path, "reg", 0, &aes_pa, &aes_sz) < 0 || !aes_pa || aes_sz < 0x400U)
		return false;
	if (adt_get_reg(adt, aes_path, "reg", 1, &dis_pa, &dis_sz) < 0 || !dis_pa || dis_sz < 0x10U)
		return false;

	u64 uid1_off = 0, aes_ver = 0;
	bool split_dis = gl2_adt_read_u64_or_u32(aes_node, "sioaesdisableuid1-offset", &uid1_off);
	if (!split_dis && !gl2_adt_read_u64_or_u32(aes_node, "sioaesdisable-offset", &uid1_off))
		return false;
	if (uid1_off + 4ULL > dis_sz)
		return false;
	gl2_adt_read_u64_or_u32(aes_node, "aes-version", &aes_ver);

	struct pmgr_saved_modes saved_dart_pmgr, saved_aes_pmgr;
	bool dart_pmgr_on = false;

	memset(&saved_dart_pmgr, 0, sizeof(saved_dart_pmgr));
	memset(&saved_aes_pmgr, 0, sizeof(saved_aes_pmgr));
	if (pmgr_adt_power_enable_traced_saved("/arm-io/aes", &saved_aes_pmgr) < 0)
		return false;

	int dart_path[8];
	int dart_node = -1;
	u64 dart_base = 0, sid = 1ULL;
	bool is_t8110 = false, dart_cfg_ok = false;

	if (isolate_full) {
		dart_node = adt_path_offset_trace(adt, "/arm-io/dart-sio", dart_path);
		if (dart_node >= 0 &&
		    adt_get_reg(adt, dart_path, "reg", 0, &dart_base, NULL) >= 0 &&
		    dart_base != 0ULL) {
			is_t8110 = adt_is_compatible(adt, dart_node, "dart,t8110");
			bool compat = is_t8110 ||
				      adt_is_compatible(adt, dart_node, "dart,t8020") ||
				      adt_is_compatible(adt, dart_node, "dart,t6000");
			int mapper = adt_path_offset(adt, "/arm-io/dart-sio/mapper-aes");

			if (mapper >= 0)
				gl2_adt_read_u64_or_u32(mapper, "reg", &sid);
			if (compat && sid < 16ULL &&
			    pmgr_adt_power_enable_traced_saved("/arm-io/dart-sio",
							       &saved_dart_pmgr) == 0) {
				dart_pmgr_on = true;
				dart_cfg_ok = true;
			}
		}
	}

	static const u8 uid1_tag[32] = {
		'A', 'u', 'r', 'o', 'r', 'a', '/', 'G',
		'L', '2', '/', 'H', 'w', 'R', 'o', 'o',
		't', '/', 'U', 'I', 'D', '1', '/', 'F',
		'U', 'L', 'L', '/', 'v', '2', 0,   1,
	};
	u8 ct[32];
	memset(ct, 0, sizeof(ct));

	u8 *dma_buf = dart_cfg_ok ? memalign(SZ_16K, SZ_16K) : NULL;
	if (dma_buf) {
		memset(dma_buf, 0, SZ_16K);
		memcpy(dma_buf, uid1_tag, sizeof(uid1_tag));
		dc_cvac_range(dma_buf, SZ_16K);
	}

	enum exc_guard_t prev_guard = exc_guard;
	int prev_exc = exc_count;
	u32 readiness = 0, irq = 0, dart_err = 0;
	u32 dis_before = 0, dis_after = 0;
	bool aes_ok = false, locked = false;
	dart_dev_t *dart = NULL;
	bool mapped = false;

	exc_guard = GUARD_MARK | GUARD_SILENT;
	sysop("dsb sy");
	sysop("isb");

	dis_before = read32(dis_pa + uid1_off);
	readiness = read32(aes_pa + SIO_AES_REG_READINESS);
	u32 ready_req = (aes_ver <= 2ULL) ? 0x180U : 0x3f80U;
	bool key_enabled = split_dis ? (dis_before == SIO_AES_DIS_ENABLED_MAGIC)
				     : ((dis_before & 1U) == 0U);
	bool dart_unlocked = dart_cfg_ok && (!is_t8110 || !(read32(dart_base + 0x200U) & 1U));

	if (exc_count == prev_exc && dma_buf && key_enabled && dart_unlocked &&
	    (readiness & ready_req) == ready_req) {
		dart = dart_init_adt("/arm-io/dart-sio", 0, (int)sid, false);
		if (dart && !dart_is_locked(dart) &&
		    dart_map(dart, SIO_AES_STAGE2_IOVA, dma_buf, SZ_16K) == 0) {
			mapped = true;
			write32(aes_pa + SIO_AES_REG_IRQ_ENABLE, 0U);
			write32(aes_pa + SIO_AES_REG_IRQ_STATUS, ~0U);
			set32(aes_pa + SIO_AES_REG_CONTROL, SIO_AES_CTRL_CLEAR_FIFO);
			set32(aes_pa + SIO_AES_REG_CONTROL, SIO_AES_CTRL_RESET);
			set32(aes_pa + SIO_AES_REG_CONTROL, SIO_AES_CTRL_START);

			bool pushed = gl2_sio_aes_push(aes_pa, SIO_AES_CMD_SET_KEY_UID1_ENC) &&
				      gl2_sio_aes_push(aes_pa, SIO_AES_CMD_CRYPT_32B) &&
				      gl2_sio_aes_push(aes_pa, 0U) &&
				      gl2_sio_aes_push(aes_pa, (u32)SIO_AES_STAGE2_IOVA) &&
				      gl2_sio_aes_push(aes_pa, (u32)SIO_AES_STAGE2_IOVA) &&
				      gl2_sio_aes_push(aes_pa, SIO_AES_CMD_BARRIER_IRQ);

			if (pushed) {
				for (u32 t = 0; t < 50000U; t++) {
					irq = read32(aes_pa + SIO_AES_REG_IRQ_STATUS);
					if (irq & (SIO_AES_IRQ_FLAG | SIO_AES_IRQ_ERR_MASK))
						break;
					udelay(1);
				}
			}

			set32(aes_pa + SIO_AES_REG_CONTROL, SIO_AES_CTRL_STOP);
			set32(aes_pa + SIO_AES_REG_CONTROL,
			      SIO_AES_CTRL_CLEAR_FIFO | SIO_AES_CTRL_RESET);
			write32(aes_pa + SIO_AES_REG_IRQ_STATUS, ~0U);

			if (is_t8110) {
				dart_err = read32(dart_base + 0x100U);
				if (dart_err)
					write32(dart_base + 0x100U, dart_err);
			}

			dc_civac_range(dma_buf, SZ_16K);
			memcpy(ct, dma_buf, sizeof(ct));

			u8 nz = 0;
			for (size_t i = 0; i < sizeof(ct); i++)
				nz |= ct[i];
			if (pushed && (irq & SIO_AES_IRQ_FLAG) &&
			    !(irq & SIO_AES_IRQ_ERR_MASK) && !dart_err &&
			    nz != 0U && memcmp(ct, uid1_tag, sizeof(ct)) != 0)
				aes_ok = true;
		}
	}

	/* Always lock UID1 before OS handoff regardless of mode or derivation outcome. */
	if (exc_count == prev_exc) {
		if (key_enabled) {
			if (split_dis)
				write32(dis_pa + uid1_off, SIO_AES_DIS_LOCK_MAGIC);
			else
				write32(dis_pa + uid1_off, dis_before | 1U);
			sysop("dsb sy");
		}
		dis_after = read32(dis_pa + uid1_off);
		locked = split_dis ? (dis_after != SIO_AES_DIS_ENABLED_MAGIC)
				   : ((dis_after & 1U) != 0U);
	}

	if (dma_buf) {
		p256_wipe(dma_buf, 64);
		dc_cvac_range(dma_buf, 64);
	}
	if (dart) {
		if (mapped)
			dart_unmap_checked(dart, SIO_AES_STAGE2_IOVA, SZ_16K);
		bool shut_ok = dart_shutdown_checked(dart);
		if (shut_ok && exc_count == prev_exc) {
			/*
			 * dart_shutdown() leaves TCR in bypass mode; restore
			 * translation-off with stream disabled so the page-table
			 * monitor and OS IOMMU driver see a clean power-on stream.
			 */
			if (is_t8110) {
				write32(dart_base + 0x1000U + 4U * (u32)sid, 0U);
				write32(dart_base + 0xc20U + 4U * (u32)(sid >> 5),
					BIT(sid & 31U));
				write32(dart_base + 0x80U, (1U << 8) | (u32)(sid & 0xffU));
				(void)poll32(dart_base + 0x80U, BIT(31), 0U, 20000U);
			} else {
				write32(dart_base + 0x100U + 4U * (u32)sid, 0U);
			}
		}
	}

	sysop("dsb sy");
	sysop("isb");
	bool faulted = (exc_count != prev_exc);
	exc_guard = prev_guard;

	free(dma_buf);
	if (dart_pmgr_on)
		pmgr_restore_modes(&saved_dart_pmgr);
	pmgr_restore_modes(&saved_aes_pmgr);

	u64 fp = 0;
	bool ok = st && isolate_full && !faulted && aes_ok && locked;
	if (ok) {
		struct ftpm_sha256_ctx ctx;
		u8 fp_digest[32];

		ftpm_sha256_init(&ctx);
		ftpm_sha256_update(&ctx, "Aurora/GL2/HwRoot/UID1/FULL/v2", 30);
		ftpm_sha256_update(&ctx, ct, sizeof(ct));
		ftpm_sha256_final(&ctx, st->hw_root_key);

		ftpm_hmac_sha256(st->hw_root_key, "FP-PUBLIC-v1", 12, fp_digest);
		memcpy(&fp, fp_digest, sizeof(fp));

		st->hw_root_flags |= GL2_FTPM_HW_FLAG_UID1_LOCKED;
		p256_wipe(&ctx, sizeof(ctx));
		p256_wipe(fp_digest, sizeof(fp_digest));
	}
	p256_wipe(ct, sizeof(ct));

	printf("GL2-fTPM: hw-uid1 @0x%lx mode=%s fault=%d ready=0x%x irq=0x%x derr=0x%x ok=%d dis=0x%x->0x%x flags=0x%x fp=%016lx\n",
	       (unsigned long)aes_pa, isolate_full ? "full" : "lock-only",
	       faulted ? 1 : 0, readiness, irq, dart_err,
	       ok ? 1 : 0, dis_before, dis_after,
	       st ? st->hw_root_flags : 0U, (unsigned long)fp);

	return ok;
}

/*
 * Probe the SoC hardware HMAC engine described in the firmware device tree,
 * latch the one-way slot 1 disable register before handing off to EL2/Linux,
 * and return the HMAC MMIO base PA so the page-table monitor can isolate it.
 * When a cold-boot-persistent UID1 root key is already established, export the
 * per-boot HMAC output strictly as session entropy without replacing the
 * persistent root key.
 */
static u64 gl2_ftpm_probe_hw_hmac(struct gl2_ftpm_state *st,
				  u8 session_hmac[48], bool *have_session_hmac)
{
	if (!adt)
		return 0ULL;

	int hnode = adt_path_offset(adt, "/hibernate");
	if (hnode < 0)
		return 0ULL;

	u64 hmac_pa = 0, pmgr_base = 0, pmgr_aes_off = 0;
	if (!gl2_adt_read_u64_or_u32(hnode, "hmac-reg-base", &hmac_pa) || !hmac_pa)
		return 0ULL;

	gl2_adt_read_u64_or_u32(hnode, "pmgr-reg-base", &pmgr_base);
	gl2_adt_read_u64_or_u32(hnode, "pmgr-aes-offset", &pmgr_aes_off);

	u64 dis_reg_pa = 0, dis_mask = 0;
	int sep_nub = adt_path_offset(adt, "/arm-io/sep/iop-sep-nub");
	if (sep_nub >= 0) {
		int child = sep_nub;

		ADT_FOREACH_CHILD(adt, child) {
			u64 rb[2] = { 0, 0 };
			u64 off = 0, mask = 0;
			u32 rblen = 0;
			const void *rbp = adt_getprop(adt, child, "reg-block", &rblen);

			if (!rbp || rblen < 16)
				continue;
			memcpy(rb, rbp, sizeof(rb));
			if (gl2_adt_read_u64_or_u32(child, "sio-hmac1-offset", &off) &&
			    gl2_adt_read_u64_or_u32(child, "sio-hmac1-disable-mask", &mask) &&
			    rb[0] && off < rb[1] && mask) {
				dis_reg_pa = rb[0] + off;
				dis_mask = mask;
				break;
			}
		}
	}

	enum exc_guard_t prev_guard = exc_guard;
	int prev_exc = exc_count;
	u32 cap = 0;
	u32 dis_before = 0, dis_after = 0;
	bool s1_ok = false, s0_ok = false;
	u8 d1[48], d0[48];
	static const u32 tag1[8] = {
		0x4175726fU, 0x7261474cU, 0x32487752U, 0x6f6f7453U,
		0x6c6f7431U, 0x2f763100U, 0x484d4143U, 0x00000001U,
	};
	static const u32 tag0[8] = {
		0x4175726fU, 0x7261474cU, 0x32487752U, 0x6f6f7453U,
		0x6c6f7430U, 0x2f763100U, 0x484d4143U, 0x00000000U,
	};

	memset(d1, 0, sizeof(d1));
	memset(d0, 0, sizeof(d0));

	exc_guard = GUARD_MARK | GUARD_SILENT;
	sysop("dsb sy");
	sysop("isb");

	if (pmgr_base && pmgr_aes_off) {
		u64 ps_addr = pmgr_base + pmgr_aes_off;
		u32 ps = read32(ps_addr);

		/* Clear AUTO_ENABLE / WAS_CLKGATED / WAS_PWRGATED / TARGET, then request active (0xf). */
		write32(ps_addr, (ps & ~((1U << 28) | (1U << 9) | (1U << 8) | 0xfU)) | 0xfU);
		for (u32 t = 0; t < 20000U; t++) {
			u32 cur = read32(ps_addr);

			if (((cur >> 4) & 0xfU) == 0xfU && ((cur ^ (cur >> 4)) & 0xfU) == 0U)
				break;
			udelay(1);
		}
	}

	if (exc_count == prev_exc) {
		cap = read32(hmac_pa + 0x34U);
		if (exc_count == prev_exc && (cap & (1U << 9))) {
			if (cap & (1U << 13))
				s1_ok = gl2_hw_hmac_run(hmac_pa, 0x445U, tag1, 8U, d1);
			if (cap & (1U << 12))
				s0_ok = gl2_hw_hmac_run(hmac_pa, 0x045U, tag0, 8U, d0);
		}
	}

	if (exc_count == prev_exc && dis_reg_pa && dis_mask) {
		dis_before = read32(dis_reg_pa);
		write32(dis_reg_pa, dis_before | (u32)dis_mask);
		sysop("dsb sy");
		dis_after = read32(dis_reg_pa);
	}

	sysop("dsb sy");
	sysop("isb");
	bool faulted = (exc_count != prev_exc);
	exc_guard = prev_guard;

	u32 flags = 0;
	u64 fp = 0;

	if (st && !faulted && (s1_ok || s0_ok)) {
		if (s1_ok && (!dis_reg_pa || (dis_after & (u32)dis_mask)))
			flags |= GL2_FTPM_HW_FLAG_SLOT1_LOCKED;
		if (s0_ok)
			flags |= GL2_FTPM_HW_FLAG_SLOT0_ACTIVE;
		st->hw_root_flags |= flags;
		if (s1_ok && session_hmac && have_session_hmac) {
			memcpy(session_hmac, d1, sizeof(d1));
			*have_session_hmac = true;
		}
	}

	p256_wipe(d1, sizeof(d1));
	p256_wipe(d0, sizeof(d0));

	printf("GL2-fTPM: hw-hmac @0x%lx fault=%d cap=0x%x s1=%d s0=%d dis=0x%x->0x%x flags=0x%x fp=%016lx\n",
	       (unsigned long)hmac_pa, faulted ? 1 : 0, cap, s1_ok ? 1 : 0, s0_ok ? 1 : 0,
	       dis_before, dis_after, st ? st->hw_root_flags : 0U, (unsigned long)fp);

	return faulted ? 0ULL : (hmac_pa & ~(u64)0x3fffULL);
}

static bool gl2_ftpm_parse_uuid_prop(const void *prop, int len, u8 out[16])
{
	if (!prop)
		return false;
	if (len == 16) {
		u8 nz = 0;

		memcpy(out, prop, 16);
		for (int i = 0; i < 16; i++)
			nz |= out[i];
		return nz != 0;
	}
	const char *text = (const char *)prop;

	if (len < 36 || (len > 36 && text[36] != '\0'))
		return false;
	u8 tmp[16];
	u8 nz = 0;

	for (size_t i = 0, j = 0; i < 36;) {
		if (i < 24 && ((0x00842100U >> i) & 1U)) {
			if (text[i++] != '-')
				return false;
			continue;
		}
		int hi = -1, lo = -1;

		for (int nib = 0; nib < 2; nib++) {
			char c = text[i++];
			int v = ((u8)(c - '0') <= 9U) ? (c - '0') :
				(((u8)((c | 0x20) - 'a') <= 5U) ?
				 (int)((u8)((c | 0x20) - 'a') + 10U) : -1);

			if (nib == 0)
				hi = v;
			else
				lo = v;
		}
		if (hi < 0 || lo < 0)
			return false;
		tmp[j] = (u8)((hi << 4) | lo);
		nz |= tmp[j++];
	}
	if (!nz)
		return false;
	memcpy(out, tmp, 16);
	return true;
}

static void gl2_ftpm_resolve_fdt_os_uuid(const void *fdt, u8 out[16])
{
	int chosen = fdt ? fdt_path_offset(fdt, "/chosen") : -1;
	int ulen = 0;
	const void *prop;

	memset(out, 0, 16);
	if (chosen < 0)
		return;
	prop = fdt_getprop(fdt, chosen, "apfs-preboot-uuid", &ulen);
	if (gl2_ftpm_parse_uuid_prop(prop, ulen, out))
		return;
	prop = fdt_getprop(fdt, chosen, "boot-uuid", &ulen);
	(void)gl2_ftpm_parse_uuid_prop(prop, ulen, out);
}

static int gl2_ftpm_seed_keys(struct gl2_ftpm_state *st,
			       struct gl2_ftpm_ro_view *ro,
			       const u8 entropy[32],
			       const u8 *session_hmac, bool have_session_hmac,
			       u32 eff_mode,
			       u64 carveout_pa, const void *fdt,
			       const void *kernel)
{
	struct ftpm_sha256_ctx ctx;
	u8 master[32];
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
	ftpm_sha256_update(&ctx, &eff_mode, sizeof(eff_mode));
	ftpm_sha256_update(&ctx, entropy, 32);
	if (eff_mode == GL2_PT_MODE_FULL &&
	    (st->hw_root_flags & GL2_FTPM_HW_FLAG_UID1_LOCKED))
		ftpm_sha256_update(&ctx, st->hw_root_key, 32);
	if (have_session_hmac && session_hmac)
		ftpm_sha256_update(&ctx, session_hmac, 48);
	ftpm_sha256_update(&ctx, vals, sizeof(vals));
	if (aura_version)
		ftpm_sha256_update(&ctx, aura_version, strlen(aura_version));
	ftpm_sha256_final(&ctx, master);

	/*
	 * Derive isolated private keys kept strictly in G:RW, N:-- STATE.
	 * Durable UID1-rooted SK and HIB_KEY exist ONLY in full GL2 isolation
	 * mode so regs/off/fallback boots never hold full-mode persistent keys.
	 */
	if (eff_mode == GL2_PT_MODE_FULL &&
	    (st->hw_root_flags & GL2_FTPM_HW_FLAG_UID1_LOCKED)) {
		ftpm_hmac_sha256(st->hw_root_key, "SK-PERSIST-FULL-v2", 18, st->sk);
		if (gl2_ftpm_nv_uuid_nonzero(st->os_uuid)) {
			u8 hib_in[19 + 16];

			memcpy(hib_in, "HIB-PERSIST-FULL-v2", 19);
			memcpy(hib_in + 19, st->os_uuid, 16);
			ftpm_hmac_sha256(st->hw_root_key, hib_in, sizeof(hib_in), st->hib_key);
			p256_wipe(hib_in, sizeof(hib_in));
		} else {
			p256_wipe(st->hib_key, sizeof(st->hib_key));
		}
	} else {
		p256_wipe(st->hw_root_key, sizeof(st->hw_root_key));
		p256_wipe(st->hib_key, sizeof(st->hib_key));
		st->hw_root_flags &= ~GL2_FTPM_HW_FLAG_UID1_LOCKED;
		ftpm_hmac_sha256(master, "SK-EPHEMERAL-v2", 15, st->sk);
	}
	ftpm_hmac_sha256(master, "DRBG", 4, st->drbg_key);

	u8 ak_seed[32];
	ftpm_hmac_sha256(master, "AK-P256", 7, ak_seed);
	int rc = ftpm_init_ak(st, ro, ak_seed);
	p256_wipe(ak_seed, sizeof(ak_seed));
	p256_wipe(&ctx, sizeof(ctx));

	st->boot_epoch = vals[0];
	ro->boot_epoch = vals[0];

	for (i = 0; i < 32; i++)
		((volatile u8 *)master)[i] = 0;
	for (i = 0; i < 12; i++)
		((volatile u64 *)vals)[i] = 0;
	return rc;
}

static void gl2_ftpm_boot_extend(struct gl2_ftpm_state *st,
				 struct gl2_ftpm_ro_view *ro,
				 u32 pcr, u32 ev_type,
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
}

static int gl2_ftpm_add_dt_nodes(void *fdt, int fdt_bufsize, u64 phys)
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

	int dnode = fdt_path_offset(fdt, "/aura-gl2-ftpm");
	if (dnode < 0)
		dnode = fdt_add_subnode(fdt, 0, "aura-gl2-ftpm");
	if (dnode < 0)
		return -1;

	if (fdt_setprop_string(fdt, dnode, "compatible", "aurora,gl2-ftpm-v2") ||
	    fdt_setprop(fdt, dnode, "reg", reg, sizeof(reg)) ||
	    fdt_setprop_u32(fdt, dnode, "aurora,gl2-ftpm-preos-entry",
			    GL2_FTPM_PREOS_OFF) ||
	    fdt_setprop_string(fdt, dnode, "status", "okay"))
		return -1;

	if (fdt_pack(fdt))
		return -1;

	return 0;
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

#ifdef GL2_PTMON
extern void gl2_ptmon_reset_trampoline(u64 cpu_id, u64 host_sctlr, u64 reset_entry_va)
	__attribute__((noreturn));

/*
 * Physical base of the active 336 KiB monitor carveout and the hardware-MPIDR
 * to dense FDT logical CPU slot map when page-table monitoring is enabled at
 * boot. Both live in .bss.smp_shared (mapped uncached and typed
 * GL2_PT_FRAME_MONITOR) so MMU-off reset paths can read them safely.
 */
static u64 gl2_ptmon_carveout_shared __attribute__((section(".bss.smp_shared")));
static u64 gl2_ptmon_cpu_mpidr[GL2_PT_MAX_CPUS] __attribute__((section(".bss.smp_shared")));
static volatile u32 gl2_ptmon_handoff_done __attribute__((section(".bss.smp_shared")));
static volatile u32 gl2_ptmon_boot_reset_active __attribute__((section(".bss.smp_shared")));
static volatile u32 gl2_ptmon_secondary_reset_active __attribute__((section(".bss.smp_shared")));

bool gl2_ptmon_is_enabled(void)
{
	return gl2_ptmon_carveout_shared != 0;
}

u64 gl2_ptmon_carveout_pa(void)
{
	return gl2_ptmon_carveout_shared;
}

void gl2_ptmon_mark_handoff(void)
{
	if (!gl2_ptmon_carveout_shared)
		return;
	gl2_ptmon_handoff_done = 1;
	dc_cvac_range((void *)&gl2_ptmon_handoff_done, sizeof(gl2_ptmon_handoff_done));
	sysop("dsb sy");
}

bool gl2_ptmon_is_handoff_done(void)
{
	return gl2_ptmon_carveout_shared != 0 && gl2_ptmon_handoff_done != 0;
}

void gl2_ptmon_enter_boot_reset(void)
{
	if (!gl2_ptmon_carveout_shared || !gl2_ptmon_handoff_done)
		return;
	gl2_ptmon_boot_reset_active = 1;
	dc_civac_range((void *)&gl2_ptmon_boot_reset_active,
		       sizeof(gl2_ptmon_boot_reset_active));
	sysop("dsb sy");
}

bool gl2_ptmon_should_park_current_exc(bool guard_off)
{
	bool is_boot = is_boot_cpu() != 0;
	bool on_reset = is_boot ? (gl2_ptmon_boot_reset_active != 0) :
				  (gl2_ptmon_secondary_reset_active != 0);

	return gl2_ptmon_should_park_el2_exc(gl2_ptmon_carveout_shared != 0,
					     guard_off, is_boot,
					     gl2_ptmon_handoff_done != 0,
					     on_reset);
}

static void gl2_ptmon_write_reset_status(u64 carveout_pa, int cpu_slot,
					 u64 status, u64 mpidr)
{
	if (!carveout_pa || cpu_slot < 0 || cpu_slot >= (int)GL2_PT_MAX_CPUS)
		return;

	volatile struct gl2_pt_diag_view *diag =
		(volatile struct gl2_pt_diag_view *)(uintptr_t)(carveout_pa +
								GL2_FTPM_RO_OFF +
								GL2_PT_DIAG_RO_OFF);
	volatile struct gl2_pt_cpu_reset_diag *slot = &diag->cpu_reset[cpu_slot];

	slot->mpidr = mpidr;
	sysop("dsb sy");
	slot->status = status;
	sysop("dsb sy");
	dc_civac_range((void *)(uintptr_t)slot, sizeof(*slot));
	sysop("dsb sy");
}

static void gl2_ptmon_record_reset_crash(u64 carveout_pa, int cpu_slot,
					 u32 check_failed, u64 op_stage,
					 u64 mpidr, u64 detail,
					 u64 esr, u64 elr, u64 far,
					 u64 spsr, u64 sp_val)
{
	if (!carveout_pa)
		return;

	volatile struct gl2_pt_crash_record *rec =
		(volatile struct gl2_pt_crash_record *)(uintptr_t)(carveout_pa +
								   GL2_FTPM_RO_OFF +
								   GL2_PT_CRASH_RO_OFF);

	rec->seq = rec->seq + 1ULL;
	rec->version = GL2_PT_CRASH_VERSION;
	rec->cpu_slot = (cpu_slot >= 0 && cpu_slot < (int)GL2_PT_MAX_CPUS) ?
			(u32)cpu_slot : GL2_PT_CRASH_CPU_INVALID;
	rec->check_failed = check_failed;
	rec->vector_slot = GL2_PT_VEC_RESET_FAIL;
	rec->flags = 0;
	rec->op = op_stage;
	rec->arg0 = mpidr;
	rec->arg1 = detail;
	rec->esr_gl1 = esr;
	rec->elr_gl1 = elr;
	rec->far_gl1 = far;
	rec->spsr_gl1 = spsr;
	rec->aspsr_gl1 = 0;
	rec->sp_at_abort = sp_val;
	rec->orig_elr_gl1 = 0;
	rec->orig_spsr_gl1 = 0;
	rec->tcr_at_abort = mrs(TCR_EL1);
	sysop("dsb sy");
	rec->magic = GL2_PT_CRASH_MAGIC;
	sysop("dsb sy");
	dc_civac_range((void *)(uintptr_t)rec, sizeof(*rec));
	sysop("dsb sy");
}

static void __attribute__((noreturn)) gl2_ptmon_park_forever(void)
{
	msr(DAIF, 0xf << 6);
	for (;;)
		sysop("wfe");
}

void gl2_ptmon_reset_fail_and_park(u32 check_failed, u64 stage, u64 detail)
{
	msr(DAIF, 0xf << 6);
	u64 carveout_pa = gl2_ptmon_carveout_shared;
	u64 mpidr = mrs(MPIDR_EL1);
	sysop("dmb ld");
	int cpu_slot = gl2_ptmon_lookup_cpu_slot(gl2_ptmon_cpu_mpidr,
						 GL2_PT_MAX_CPUS, mpidr);
	u64 st = (u64)GL2_PT_RESET_ST_FAILED | (stage & 0x7FULL) |
		 ((u64)(check_failed & 0xFFU) << GL2_PT_RESET_REASON_SHIFT) |
		 (((u64)(u32)detail) << GL2_PT_RESET_DETAIL_SHIFT);

	gl2_ptmon_write_reset_status(carveout_pa, cpu_slot, st, mpidr);
	gl2_ptmon_record_reset_crash(carveout_pa, cpu_slot, check_failed,
				     stage, mpidr, detail,
				     0, 0, 0, 0, 0);
	gl2_ptmon_park_forever();
}

void gl2_ptmon_secondary_exc_park(u64 esr, u64 elr, u64 far, u64 spsr,
				  u64 sp_val, u32 kind)
{
	msr(DAIF, 0xf << 6);
	u64 carveout_pa = gl2_ptmon_carveout_shared;
	u64 mpidr = mrs(MPIDR_EL1);
	sysop("dmb ld");
	int cpu_slot = gl2_ptmon_lookup_cpu_slot(gl2_ptmon_cpu_mpidr,
						 GL2_PT_MAX_CPUS, mpidr);
	u64 st = (u64)GL2_PT_RESET_ST_FAILED | (u64)GL2_PT_RESET_ST_PREP_MMU |
		 ((u64)GL2_PT_ABORT_RESET_EXC << GL2_PT_RESET_REASON_SHIFT) |
		 (((u64)(u32)esr) << GL2_PT_RESET_DETAIL_SHIFT);

	gl2_ptmon_write_reset_status(carveout_pa, cpu_slot, st, mpidr);
	gl2_ptmon_record_reset_crash(carveout_pa, cpu_slot, GL2_PT_ABORT_RESET_EXC,
				     (u64)kind, mpidr,
				     (cpu_slot >= 0) ? (u64)cpu_slot : ~0ULL,
				     esr, elr, far, spsr, sp_val);
	gl2_ptmon_park_forever();
}

/*
 * Locked-RVBAR reset-path entry for secondary CPU start and deep-sleep wake.
 * Waits in monitor-owned RAM for the armed kernel's GL2_PT_OP_SET_CPU_START
 * request, locks SPRR (EN -> perms -> ALL_LOCK), loads mon_ttbr0 +
 * kernel_root_pa, and enters gl2_ftpm_reset_entry via the 16 KiB identity-
 * mapped trampoline before any kernel instruction runs. Never reboots on
 * failure: records a crash record + per-slot reset status in RO_VIEW and parks.
 */
void gl2_ptmon_reset_wait_and_enter(int adt_cpu_id, bool is_wake)
{
	(void)adt_cpu_id;
	msr(DAIF, 0xf << 6);

	if (is_boot_cpu()) {
		if (is_wake)
			gl2_ptmon_boot_reset_active = 1;
	} else {
		gl2_ptmon_secondary_reset_active = 1;
	}
	sysop("dsb sy");

	if (mmu_active())
		mmu_disable();

	u64 carveout_pa = gl2_ptmon_carveout_shared;
	u64 mpidr = mrs(MPIDR_EL1);
	sysop("dmb ld");
	int cpu_slot = gl2_ptmon_lookup_cpu_slot(gl2_ptmon_cpu_mpidr,
						 GL2_PT_MAX_CPUS, mpidr);
	if (!carveout_pa || cpu_slot < 0 || cpu_slot >= (int)GL2_PT_MAX_CPUS)
		gl2_ptmon_reset_fail_and_park(GL2_PT_ABORT_RESET_BAD_MPIDR,
					      GL2_PT_RESET_ST_NONE,
					      (u64)(s64)cpu_slot);

	volatile const struct gl2_pt_state *pt =
		(volatile const struct gl2_pt_state *)(uintptr_t)(carveout_pa + GL2_PT_STATE_OFF);

	gl2_ptmon_write_reset_status(carveout_pa, cpu_slot,
				     GL2_PT_RESET_ST_WAITING, mpidr);

	for (;;) {
		sysop("dmb ld");
		u32 magic = pt->magic;
		u32 active = pt->active;
		u32 base_ok = pt->host_baseline_captured;
		u64 mon_va = pt->monitor_va_base;
		u8 req_ok = pt->cpus[cpu_slot].start_req_valid;

		if (magic != GL2_PT_STATE_MAGIC)
			gl2_ptmon_reset_fail_and_park(GL2_PT_ABORT_RESET_BAD_STATE,
						      GL2_PT_RESET_ST_WAITING,
						      (u64)magic);
		if (is_wake && (!active || !base_ok || !mon_va || !req_ok))
			gl2_ptmon_reset_fail_and_park(GL2_PT_ABORT_RESET_BAD_STATE,
						      GL2_PT_RESET_ST_WAITING,
						      ((u64)active << 0) |
						      ((u64)base_ok << 1) |
						      ((u64)(mon_va != 0) << 2) |
						      ((u64)req_ok << 3));
		if (active && base_ok && mon_va && req_ok)
			break;
		sysop("wfe");
	}

	gl2_ptmon_write_reset_status(carveout_pa, cpu_slot,
				     GL2_PT_RESET_ST_PREP_MMU, mpidr);

	sysop("dmb ld");
	u64 mon_va = pt->monitor_va_base;
	u64 kroot = pt->kernel_root_pa | (u64)pt->host_ttbr1_cnp;
	u64 mon_ttbr0 = pt->mon_ttbr0;
	u64 mon_tcr = (pt->host_tcr_el1 & ~pt->mon_tcr_clr) | pt->mon_tcr_set;
	u64 mair = pt->host_mair_el1;
	u64 hcr = pt->host_hcr_el2;
	u64 hcrx = pt->host_hcrx_el2;
	u64 hacr = pt->host_hacr_el2;
	u64 sctlr = pt->host_sctlr_el1;
	u64 sprr_el1 = pt->sprr_perm_el1;
	u64 sprr_el0 = pt->host_sprr_perm_el0;
	u64 sprr_umask0 = pt->host_sprr_umask0;

	if (!pt->kernel_root_pa || !mon_ttbr0)
		gl2_ptmon_reset_fail_and_park(GL2_PT_ABORT_RESET_BAD_STATE,
					      GL2_PT_RESET_ST_PREP_MMU,
					      pt->kernel_root_pa ? 2ULL : 1ULL);

	/* Install VHE host control + clean EL2 reset regs + monitor TTBR0 + kernel TTBR1 */
	asm volatile("msr vttbr_el2, xzr" ::: "memory");
	asm volatile("msr hcr_el2, %0\n\tisb" :: "r"(hcr) : "memory");
	if (((mrs(ID_AA64MMFR1_EL1) >> 40) & 0xFULL) != 0)
		asm volatile("msr s3_4_c1_c2_2, %0\n\tisb" :: "r"(hcrx) : "memory");
	/*
	 * HACR_EL2 cannot be written once this CPU is armed. Carry over what
	 * the kernel chose on the boot CPU; leave the register alone when it
	 * already matches, which is every CPU where the kernel left it at reset.
	 */
	if (mrs(HACR_EL2) != hacr)
		asm volatile("msr s3_4_c1_c1_7, %0\n\tisb" :: "r"(hacr) : "memory");

	/* Match Linux init_el2_state architectural reset defaults for VHE EL2 */
	asm volatile("msr cntvoff_el2, xzr" ::: "memory");
	asm volatile("msr cnthctl_el2, %0" :: "r"(3ULL << 10) : "memory");
	asm volatile("msr hstr_el2, xzr" ::: "memory");
	asm volatile("msr vpidr_el2, %0" :: "r"(mrs(MIDR_EL1)) : "memory");
	asm volatile("msr vmpidr_el2, %0" :: "r"(mpidr) : "memory");

	asm volatile("msr mair_el1, %0" :: "r"(mair) : "memory");
	asm volatile("msr ttbr1_el1, %0" :: "r"(kroot) : "memory");
	asm volatile("msr ttbr0_el1, %0" :: "r"(mon_ttbr0) : "memory");
	asm volatile("msr tcr_el1, %0\n\tisb" :: "r"(mon_tcr) : "memory");

	/*
	 * Enable SPRR first, then program SPRR_UMASK0 / SPRR_PERM_EL0 /
	 * SPRR_PERM_EL1, then lock all SPRR_CONFIG_EL1 bits (matching Linux
	 * apple_sprr_init and Aura mmu_init_sprr).
	 */
	asm volatile("msr s3_6_c15_c1_0, %0\n\tisb"
		     :: "r"((u64)GL2_SPRR_CONFIG_EN) : "memory");
	asm volatile("msr s3_6_c15_c3_0, %0\n\tisb" :: "r"(sprr_umask0) : "memory");
	asm volatile("msr s3_6_c15_c1_5, %0\n\tisb" :: "r"(sprr_el0) : "memory");
	asm volatile("msr s3_6_c15_c1_6, %0\n\tisb" :: "r"(sprr_el1) : "memory");
	asm volatile("msr s3_6_c15_c1_0, %0\n\tisb"
		     :: "r"((u64)GL2_SPRR_CONFIG_ALL_LOCK_MASK) : "memory");

	/*
	 * Keep GXF disabled until the MMU is enabled in the trampoline so the
	 * EL2 write to SCTLR_EL1 does not trap. Do NOT touch VBAR_GL1 or
	 * GXF_ABORT_EL1 from normal EL2 (VBAR_GL1 traps outside GL2); the
	 * trampoline sets GXF_CONFIG_EL1=EN and GXF_ENTER_EL1=reset_v right
	 * before genter, and gl2_ftpm_reset_entry installs VBAR_GL1/GXF_ABORT
	 * immediately inside GL2.
	 */
	asm volatile("msr s3_6_c15_c1_2, xzr\n\tisb" ::: "memory");

	/* Clear any stale local TLB entries before enabling MMU */
	sysop("tlbi alle2");
	sysop("dsb nsh");
	sysop("isb");

	gl2_ptmon_write_reset_status(carveout_pa, cpu_slot,
				     GL2_PT_RESET_ST_TRAMPOLINE, mpidr);

	/* Turn MMU on in the 16 KiB identity-mapped trampoline, enable GXF, and GENTER */
	gl2_ptmon_reset_trampoline((u64)cpu_slot, sctlr, mon_va + GL2_FTPM_RESET_OFF);
}

static void gl2_pt_get_dram_bounds(u64 *base_out, u64 *size_out)
{
	u64 dram_base = 0, dram_size = 0;
	int anode = adt_path_offset(adt, "/chosen");

	if (anode >= 0) {
		if (ADT_GETPROP(adt, anode, "dram-base", &dram_base) < 0)
			dram_base = 0;
		if (ADT_GETPROP(adt, anode, "dram-size", &dram_size) < 0)
			dram_size = 0;
	}
	if (!dram_base)
		dram_base = cur_boot_args.phys_base;
	if (!dram_size)
		dram_size = mem_size_actual ? mem_size_actual : cur_boot_args.mem_size;

	u64 lo = ALIGN_DOWN(dram_base, GL2_PT_PAGE_SIZE);
	u64 hi = ALIGN_UP(dram_base + dram_size, GL2_PT_PAGE_SIZE);
	u64 usable_lo = ALIGN_DOWN(cur_boot_args.phys_base, GL2_PT_PAGE_SIZE);
	u64 usable_hi = ALIGN_UP(cur_boot_args.phys_base + cur_boot_args.mem_size,
				 GL2_PT_PAGE_SIZE);

	if (usable_lo < lo)
		lo = usable_lo;
	if (usable_hi > hi)
		hi = usable_hi;

	*base_out = lo;
	*size_out = hi - lo;
}

static int gl2_pt_publish_dt(void *fdt, int fdt_bufsize, u64 mon_pa,
			     u64 aux_pa, u64 aux_size, u32 mode,
			     const struct gl2_pt_pa_range *mon_ranges,
			     size_t mon_range_cnt, u64 usable_end)
{
	/*
	 * Aura's malloc panics on exhaustion. Borrow the unused heap tail
	 * after the page-aligned tables instead. gl2_pt_publish_dt_tx_ex() and
	 * libfdt allocate nothing and retain no references to this buffer.
	 */
	u64 start = heapblock_high_water();
	if (fdt_bufsize <= 0 || start >= usable_end || (u64)fdt_bufsize > usable_end - start)
		return -1;

	void *scratch = heapblock_alloc(0);
	u64 dt_mpidrs[GL2_PT_MAX_CPUS];
	size_t n_dt_cpus = 0;
	int rc = gl2_pt_publish_dt_tx_ex(fdt, scratch, fdt_bufsize, mon_pa,
					 aux_pa, aux_size, mode, mon_ranges,
					 mon_range_cnt, dt_mpidrs,
					 GL2_PT_MAX_CPUS, &n_dt_cpus);
	if (rc != 0)
		return -1;

	gl2_ptmon_cpu_map_build(gl2_ptmon_cpu_mpidr, GL2_PT_MAX_CPUS,
				mrs(MPIDR_EL1), dt_mpidrs, n_dt_cpus);
	return 0;
}

/*
 * Collect physical ranges where a 32 MiB L2 block in mon_ttbr0 must be split
 * into L3 16 KiB pages. Secondary CPUs on Apple silicon take a level-2 address
 * size fault (DFSC=0x02) on any L2 block whose output range crosses or contains
 * an armed CTRR/CTXR range, through any virtual alias including mon_ttbr0.
 */
static size_t gl2_pt_collect_no_block_ranges(u64 dram_base, u64 ctxr_base,
					     u64 ctxr_size,
					     struct gl2_pt_pa_range *out,
					     size_t max_out)
{
	static const enum ctxr_range hw_ranges[] = {
		CTXR_RANGE_A, CTXR_RANGE_B, CTXR_RANGE_C, CTXR_RANGE_D,
		CTRR_RANGE_C, CTRR_RANGE_D,
	};
	size_t n = 0;
	u64 start = 0, end = 0;

	/* Mirror mmu_map(): keep everything below aura's _base at L3 (covers M1-M3 CTRR_A/B) */
	if ((u64)(uintptr_t)_base > dram_base && n < max_out) {
		out[n].start = dram_base;
		out[n].end = (u64)(uintptr_t)_base;
		n++;
	}

	if (memory_fw_ro_range(&start, &end) > 0 && end > start && n < max_out) {
		out[n].start = start;
		out[n].end = end;
		n++;
	}

	size_t hw_cnt = cpu_features->apple_sysregs_unlocked ? 4U : ARRAY_SIZE(hw_ranges);

	for (size_t i = 0; i < hw_cnt && n < max_out; i++) {
		if (ctxr_range(hw_ranges[i], &start, &end) && end > start) {
			out[n].start = start;
			out[n].end = end;
			n++;
		}
	}

	if (ctxr_size != 0 && ctxr_base <= UINT64_MAX - ctxr_size && n < max_out) {
		out[n].start = ctxr_base;
		out[n].end = ctxr_base + ctxr_size;
		n++;
	}

	return n;
}

static bool gl2_pt_loader_poll_clear(u64 reg_pa, u32 mask, int faults)
{
	for (u32 i = 0; i < 100000U; i++) {
		u32 v = read32(reg_pa);

		sysop("dsb sy");
		if (exc_count != faults)
			return false;
		if ((v & mask) == 0U)
			return true;
		sysop("yield");
	}
	return false;
}

static const char *gl2_pt_dma_reason_name(uint8_t reason)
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
	case GL2_DMA_INV_REASON_RESET_VECTOR:
		return "reset-vector";
	case GL2_DMA_INV_REASON_SEP_MBOX:
		return "sep-mbox";
	default:
		return "unknown";
	}
}

struct gl2_pt_probe_log_entry {
	u64 pa_base;
	u32 usb_words[GL2_PT_PROBE_MAX_PDS];
	bool usb_fabric;
	u8 pre_ps[GL2_PT_PROBE_MAX_PDS];
	u8 n_pds;
	bool did_power;
};

struct gl2_pt_probe_log {
	struct gl2_pt_probe_log_entry entries[GL2_PT_MAX_DMA_MMIO];
	size_t count;
	bool serr_latched;
	bool serr_saved_a;
	u64 serr_pa;
	u64 serr_isr;
};

static int gl2_pt_probe_guard_begin(enum exc_guard_t *prev_out, bool *saved_a_out)
{
	*prev_out = exc_guard;
	*saved_a_out = (mrs(DAIF) & GL2_PT_DAIF_A) != 0ULL;
	exc_guard_serr_count = 0U;
	exc_guard_serr_elr = 0ULL;
	exc_guard_serr_latched = false;
	exc_guard_serr_limit = GL2_PT_PROBE_SERR_LIMIT;
	/*
	 * Arm the guard before draining so any SError still in flight from
	 * unguarded PMGR writes is absorbed under GUARD_MARK | GUARD_SILENT
	 * (matching prior behavior) rather than rebooting, and bounded if
	 * level-held. Reset consecutive counts afterward so a one-shot stray
	 * SError does not charge the probe or latch early; keep serr_latched
	 * in case the drain itself masked PSTATE.A.
	 */
	exc_guard = GUARD_MARK | GUARD_SILENT;
	sysop("dsb sy");
	sysop("isb");
	exc_guard_serr_count = 0U;
	exc_guard_serr_elr = 0ULL;
	return exc_count;
}

static bool gl2_pt_probe_guard_end(enum exc_guard_t prev, bool saved_a, int faults,
				   struct gl2_pt_probe_log *plog, u64 pa)
{
	/* Drain any in-flight asynchronous SError while the guard is still armed. */
	sysop("dsb sy");
	sysop("isb");
	bool latched = exc_guard_serr_latched;
	bool faulted = (exc_count != faults) || latched;

	if (latched && plog && !plog->serr_latched) {
		plog->serr_latched = true;
		plog->serr_saved_a = saved_a;
		plog->serr_pa = pa;
	}
	exc_guard_serr_limit = 0U;
	exc_guard_serr_count = 0U;
	exc_guard_serr_elr = 0ULL;
	exc_guard = prev;
	return faulted;
}

static struct gl2_pt_probe_log gl2_pt_loader_probe_log;
/* Set when no hardware lock holds the reset vectors and the monitor must seal them. */
static bool gl2_pt_loader_seal_reset_vectors;

static bool gl2_pt_check_reset_vectors(enum aura_ptmon_mode mode)
{
	gl2_pt_loader_seal_reset_vectors = false;
	if (mode == AURA_PTMON_OFF)
		return false;

	if (smp_all_rvbars_locked()) {
		if (mode == AURA_PTMON_FULL) {
			u64 base, size;
			gl2_pt_get_dram_bounds(&base, &size);
			/* A failed check already names the CPU. Sealing cannot fix its entry. */
			return smp_verify_locked_reset_entries(base, size);
		}
		if (smp_resets_return_here())
			return true;
	} else if (mode == AURA_PTMON_FULL && smp_reset_vectors_sealable()) {
		gl2_pt_loader_seal_reset_vectors = true;
		return true;
	}
	printf("GL2-PTMon: refused (RVBAR unlocked); using fTPM-only monitor\n");
	return false;
}

static void gl2_pt_dma_inv_publish(const struct gl2_pt_state *pt,
				   struct gl2_pt_dma_inv_view *view,
				   const struct gl2_pt_probe_log *plog)
{
	uint32_t cnt = pt->dma.mmio_count;

	if (cnt > GL2_PT_DMA_INV_MAX_ENTRIES)
		cnt = GL2_PT_DMA_INV_MAX_ENTRIES;

	memset(view, 0, sizeof(*view));
	view->version = GL2_PT_DMA_INV_VERSION;
	view->count = cnt;
	view->tunable_total = (uint16_t)pt->dma.tunable_count;
	view->tunable_overflow = pt->dma.tunable_overflow;

	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];
		struct gl2_pt_dma_inv_entry *e = &view->entries[i];
		char ps_buf[64];
		uint8_t pflags = 0U;
		uint8_t pre_ps_packed = (uint8_t)GL2_DMA_PRE_PS_NONE;
		uint8_t pd_cnt = r->pd_count;

		ps_buf[0] = '\0';
		if (plog && r->kind == GL2_PT_DMA_MMIO_KIND_DART) {
			for (size_t k = 0; k < plog->count; k++) {
				const struct gl2_pt_probe_log_entry *pe = &plog->entries[k];

				if (pe->pa_base != r->pa_base)
					continue;
				pd_cnt = pe->n_pds;
				if (pe->did_power)
					pflags |= (uint8_t)GL2_DMA_PROBE_F_DID_POWER;
				if (pe->n_pds == 0U) {
					snprintf(ps_buf, sizeof(ps_buf), " pre_ps=none");
				} else {
					u8 min_ps = pe->pre_ps[0];
					u8 max_ps = pe->pre_ps[0];
					int pos = snprintf(ps_buf, sizeof(ps_buf), " pre_ps=");

					for (u8 p = 0; p < pe->n_pds; p++) {
						if (pe->pre_ps[p] < min_ps)
							min_ps = pe->pre_ps[p];
						if (pe->pre_ps[p] > max_ps)
							max_ps = pe->pre_ps[p];
						if (pos > 0 && (size_t)pos < sizeof(ps_buf))
							pos += snprintf(ps_buf + pos,
									sizeof(ps_buf) - (size_t)pos,
									"%s0x%x", p ? "," : "",
									(unsigned int)pe->pre_ps[p]);
					}
					pre_ps_packed = (uint8_t)(((max_ps & 0xFU) << 4) |
								  (min_ps & 0xFU));
					if (pe->did_power && pos > 0 &&
					    (size_t)pos < sizeof(ps_buf))
						snprintf(ps_buf + pos,
							 sizeof(ps_buf) - (size_t)pos,
							 "(powered)");
				}
				break;
			}
		}
		if (r->state & GL2_DMA_MMIO_S_DEFER_USB)
			pflags |= (uint8_t)GL2_DMA_PROBE_F_DEFERRED;

		e->pa_base = r->pa_base;
		e->size = r->size;
		e->kind = r->kind;
		e->flags = r->flags;
		e->state = r->state;
		e->tun_count = r->tun_count;
		e->reason = r->reason;
		e->probe_flags = pflags;
		e->pre_ps = pre_ps_packed;
		e->pd_count = pd_cnt;
		printf("GL2-PTMon: DMA[%02u] %s 0x%09lx+0x%x %s reason=%s(%u) tun=%u pflags=0x%x%s\n",
		       i, (r->kind == GL2_PT_DMA_MMIO_KIND_SART) ? "sart" :
			  (r->kind == GL2_PT_DMA_MMIO_KIND_NVMMU) ? "nvmmu" :
			  (r->kind == GL2_PT_DMA_MMIO_KIND_CPU_RESET) ? "cpu-reset" :
			  (r->kind == GL2_PT_DMA_MMIO_KIND_SEP_MBOX) ? "sep-mbox" : "dart",
		       (unsigned long)r->pa_base, r->size,
		       (r->state & GL2_DMA_MMIO_S_UNMEDIATED) ? "unmediated" :
		       (r->state & GL2_DMA_MMIO_S_RO_ONLY) ? "ro-sealed" : "mediated",
		       (r->state & GL2_DMA_MMIO_S_DEFER_USB) && !r->reason ?
			       "deferred-usb" : gl2_pt_dma_reason_name(r->reason),
		       (unsigned int)r->reason,
		       (unsigned int)r->tun_count, (unsigned int)pflags, ps_buf);
	}
	/* Print after the inventory so the samples stay together in the
	 * circular Stage 2 console log. Never delay an active probe to log.
	 */
	for (size_t k = 0; plog && k < plog->count; k++) {
		const struct gl2_pt_probe_log_entry *pe = &plog->entries[k];

		if (!pe->usb_fabric)
			continue;
		printf("GL2-PTMon: DART 0x%09lx install PMGR", (unsigned long)pe->pa_base);
		for (u8 n = 0; n < pe->n_pds; n++)
			printf(" %08x", pe->usb_words[n]);
		printf("\n");
	}
	__atomic_store_n(&view->magic, GL2_PT_DMA_INV_MAGIC, __ATOMIC_RELEASE);
}

static void gl2_pt_dma_leaf_publish(const struct gl2_pt_state *pt,
				    struct gl2_pt_dma_leaf_view *view)
{
	uint32_t cnt = pt->dma.leaf_mmio_count;

	if (cnt > GL2_PT_DMA_LEAF_MAX_ENTRIES)
		cnt = GL2_PT_DMA_LEAF_MAX_ENTRIES;

	memset(view, 0, sizeof(*view));
	view->version = GL2_PT_DMA_LEAF_VERSION;
	view->count = cnt;

	uint32_t pd_total = pt->dma.pd_psreg_count;

	if (pd_total > GL2_PT_MAX_DMA_PD_REGS)
		pd_total = GL2_PT_MAX_DMA_PD_REGS;
	for (uint32_t i = 0; i < cnt; i++) {
		uint64_t lbase = pt->dma.leaf_mmio[i].pa_base;
		uint64_t lsize = pt->dma.leaf_mmio[i].size;

		view->entries[i].pa_base = lbase;
		view->entries[i].size = lsize;
		printf("GL2-PTMon: DMA leaf_mmio[%02u] 0x%09lx+0x%lx\n",
		       i, (unsigned long)lbase, (unsigned long)lsize);
		for (uint32_t k = 0; k < pd_total; k++) {
			uint64_t ps_pg = pt->dma.pd_psregs[k] & ~GL2_PT_PAGE_MASK;

			if (ps_pg >= lbase && ps_pg - lbase < lsize)
				printf("GL2-PTMon: WARNING: leaf_mmio[%02u] 0x%09lx+0x%lx overlaps monitor-read pd_psreg[%u] 0x%09lx\n",
				       i, (unsigned long)lbase, (unsigned long)lsize,
				       k, (unsigned long)pt->dma.pd_psregs[k]);
		}
	}
	__atomic_store_n(&view->magic, GL2_PT_DMA_LEAF_MAGIC, __ATOMIC_RELEASE);
}

static enum gl2_pt_dart_probe_result
gl2_pt_loader_probe_dart_mmio(const char *node_name, u64 pa, u64 size,
			      u32 dart_flags, bool may_inherit_live,
			      bool defer_live, bool *saw_tcr_out,
			      bool *saw_ttbr_out)
{
	int faults = exc_count;
	bool is_t8110 = (dart_flags & GL2_PT_DART_MMIO_F_T8110) != 0U;
	bool is_usb4 = (dart_flags & GL2_PT_DART_MMIO_F_T8020_USB4) != 0U;

	if (saw_tcr_out)
		*saw_tcr_out = false;
	if (saw_ttbr_out)
		*saw_ttbr_out = false;

	if (is_t8110) {
		if (size < 0x1800ULL)
			return GL2_DART_PROBE_UNMEDIATED_FAULT;
		u32 prot = read32(pa + 0x200ULL);

		sysop("dsb sy");
		sysop("isb");
		if (exc_count != faults)
			return GL2_DART_PROBE_UNMEDIATED_FAULT;
		u32 plock = read32(pa + 0x208ULL);
		u32 p2 = read32(pa + 0x04ULL);
		u32 p4 = read32(pa + 0x0CULL);

		sysop("dsb sy");
		sysop("isb");
		if (exc_count != faults)
			return GL2_DART_PROBE_UNMEDIATED_FAULT;
		if ((prot & plock & 1U) != 0U)
			return GL2_DART_PROBE_UNMEDIATED_LOCKED;

		bool has_ctc = (p2 & (1U << 4)) != 0U;
		u32 num_sids = p4 & 0x1FFU;

		if (num_sids == 0U || num_sids > 256U)
			num_sids = 256U;

		bool any_live = false;
		bool any_active_xlat = false;

		for (u32 sid = 0; sid < num_sids; sid++) {
			u32 tcr = read32(pa + 0x1000ULL + ((u64)sid << 2));
			u32 ttbr = read32(pa + 0x1400ULL + ((u64)sid << 2));

			sysop("dsb sy");
			if (exc_count != faults)
				return GL2_DART_PROBE_UNMEDIATED_FAULT;
			if (tcr != 0U || (ttbr & 1U) != 0U)
				any_live = true;
			if ((tcr & 1U) != 0U) {
				any_active_xlat = true;
				if (saw_tcr_out)
					*saw_tcr_out = true;
			}
			if ((ttbr & 1U) != 0U) {
				any_active_xlat = true;
				if (saw_ttbr_out)
					*saw_ttbr_out = true;
			}
		}
		if (!any_live)
			return GL2_DART_PROBE_MEDIATED;
		if (may_inherit_live && any_active_xlat) {
			if (defer_live)
				return GL2_DART_PROBE_DEFER_USB;
			printf("GL2-PTMon: DART %s (0x%lx) still has active live USB translation; keeping unmediated\n",
			       node_name, (unsigned long)pa);
			return GL2_DART_PROBE_UNMEDIATED_LIVE;
		}
		for (u32 sid = 0; sid < num_sids; sid++) {
			u64 tcr_pa = pa + 0x1000ULL + ((u64)sid << 2);
			u64 ttbr_pa = pa + 0x1400ULL + ((u64)sid << 2);

			write32(tcr_pa, 0U);
			write32(ttbr_pa, 0U);
			sysop("dsb sy");
			u32 rb_tcr = read32(tcr_pa);
			u32 rb_ttbr = read32(ttbr_pa);

			sysop("dsb sy");
			if (exc_count != faults || rb_tcr != 0U || (rb_ttbr & 1U) != 0U) {
				printf("GL2-PTMon: DART %s (0x%lx) failed to quiesce SID %u; marking unmediated\n",
				       node_name, (unsigned long)pa, sid);
				return GL2_DART_PROBE_UNMEDIATED_FAULT;
			}
		}
		if (!gl2_pt_loader_poll_clear(pa + 0x80ULL, 1U << 31, faults))
			return GL2_DART_PROBE_UNMEDIATED_FAULT;
		write32(pa + 0x80ULL, 0x0000U);
		sysop("dsb sy");
		if (!gl2_pt_loader_poll_clear(pa + 0x80ULL, 1U << 31, faults))
			return GL2_DART_PROBE_UNMEDIATED_FAULT;
		if (has_ctc) {
			write32(pa + 0x600ULL, 0U);
			sysop("dsb sy");
			if (!gl2_pt_loader_poll_clear(pa + 0x80ULL, 1U << 31, faults) ||
			    (size >= 0x608ULL &&
			     !gl2_pt_loader_poll_clear(pa + 0x604ULL, 1U << 0, faults)))
				return GL2_DART_PROBE_UNMEDIATED_FAULT;
		}
		return GL2_DART_PROBE_MEDIATED_QUIESCED;
	}

	/* T8020 / T6000 / USB4 */
	u32 num_sids = is_usb4 ? 64U : 16U;
	u64 ttbr_base = is_usb4 ? 0x400ULL : 0x200ULL;

	if (size < ttbr_base + ((u64)num_sids << 4))
		return GL2_DART_PROBE_UNMEDIATED_FAULT;
	u32 cfg = read32(pa + 0x60ULL);

	sysop("dsb sy");
	sysop("isb");
	if (exc_count != faults)
		return GL2_DART_PROBE_UNMEDIATED_FAULT;
	if ((cfg & (1U << 15)) != 0U)
		return GL2_DART_PROBE_UNMEDIATED_LOCKED;

	bool any_live = false;
	bool any_active_xlat = false;

	for (u32 sid = 0; sid < num_sids; sid++) {
		u32 tcr = read32(pa + 0x100ULL + ((u64)sid << 2));

		sysop("dsb sy");
		if (exc_count != faults)
			return GL2_DART_PROBE_UNMEDIATED_FAULT;
		if (tcr != 0U)
			any_live = true;
		if ((tcr & (1U << 7)) != 0U) {
			any_active_xlat = true;
			if (saw_tcr_out)
				*saw_tcr_out = true;
		}
		for (u32 idx = 0; idx < 4U; idx++) {
			u32 ttbr = read32(pa + ttbr_base + ((u64)sid << 4) + ((u64)idx << 2));

			sysop("dsb sy");
			if (exc_count != faults)
				return GL2_DART_PROBE_UNMEDIATED_FAULT;
			if ((ttbr & (1U << 31)) != 0U) {
				any_live = true;
				any_active_xlat = true;
				if (saw_ttbr_out)
					*saw_ttbr_out = true;
			}
		}
	}
	if (!any_live)
		return GL2_DART_PROBE_MEDIATED;
	if (may_inherit_live && any_active_xlat) {
		if (defer_live)
			return GL2_DART_PROBE_DEFER_USB;
		printf("GL2-PTMon: DART %s (0x%lx) still has active live USB translation; keeping unmediated\n",
		       node_name, (unsigned long)pa);
		return GL2_DART_PROBE_UNMEDIATED_LIVE;
	}
	for (u32 sid = 0; sid < num_sids; sid++) {
		u64 tcr_pa = pa + 0x100ULL + ((u64)sid << 2);

		write32(tcr_pa, 0U);
		sysop("dsb sy");
		if (exc_count != faults || read32(tcr_pa) != 0U)
			return GL2_DART_PROBE_UNMEDIATED_FAULT;
		for (u32 idx = 0; idx < 4U; idx++) {
			u64 ttbr_pa = pa + ttbr_base + ((u64)sid << 4) + ((u64)idx << 2);

			write32(ttbr_pa, 0U);
			sysop("dsb sy");
			if (exc_count != faults || (read32(ttbr_pa) & (1U << 31)) != 0U)
				return GL2_DART_PROBE_UNMEDIATED_FAULT;
		}
	}
	if (!gl2_pt_loader_poll_clear(pa + 0x20ULL, 1U << 2, faults))
		return GL2_DART_PROBE_UNMEDIATED_FAULT;
	write32(pa + 0x34ULL, is_usb4 ? 0xFFFFFFFFU : 0xFFFFU);
	if (is_usb4)
		write32(pa + 0x38ULL, 0xFFFFFFFFU);
	write32(pa + 0x20ULL, 1U << 20);
	sysop("dsb sy");
	if (!gl2_pt_loader_poll_clear(pa + 0x20ULL, 1U << 2, faults))
		return GL2_DART_PROBE_UNMEDIATED_FAULT;
	return GL2_DART_PROBE_MEDIATED_QUIESCED;
}

void gl2_ptmon_note_usb_retained(bool usb_stopped)
{
	u64 carveout_pa = gl2_ptmon_carveout_shared;

	if (!carveout_pa)
		return;

	struct gl2_pt_state *pt =
		(struct gl2_pt_state *)(uintptr_t)(carveout_pa + GL2_PT_STATE_OFF);
	struct gl2_pt_dma_inv_view *inv_view =
		(struct gl2_pt_dma_inv_view *)(uintptr_t)(carveout_pa + GL2_FTPM_RO_OFF +
							  GL2_PT_DMA_INV_RO_OFF);
	if (pt->magic != GL2_PT_STATE_MAGIC || pt->mode != GL2_PT_MODE_FULL || pt->active != 0U)
		return;

	/*
	 * Deferred USB DARTs stay unmediated through U-Boot and are quiesced
	 * and promoted by the monitor itself during ADOPT (after UEFI
	 * ExitBootServices). Only record when usb_iodev_shutdown() left a
	 * controller retaining DMA buffers so ADOPT keeps it unmediated.
	 */
	if (usb_stopped)
		return;

	uint32_t cnt = pt->dma.mmio_count;
	bool updated = false;

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;
	for (uint32_t i = 0; i < cnt; i++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[i];

		if (r->kind != GL2_PT_DMA_MMIO_KIND_DART ||
		    !(r->state & GL2_DMA_MMIO_S_DEFER_USB) ||
		    pt->dma.usb_pd[i].cio_gated)
			continue;
		pt->dma.mmio_probe_flags[i] |= (uint8_t)GL2_DMA_PROBE_F_USB_RETAINED;
		if (inv_view->magic == GL2_PT_DMA_INV_MAGIC && i < inv_view->count)
			inv_view->entries[i].probe_flags |= (uint8_t)GL2_DMA_PROBE_F_USB_RETAINED;
		printf("GL2-PTMon: DMA[%02u] usb 0x%09lx marked usb-retained (will stay unmediated at ADOPT)\n",
		       i, (unsigned long)r->pa_base);
		updated = true;
	}
	if (updated) {
		dc_cvac_range(pt, sizeof(*pt));
		dc_cvac_range(inv_view, sizeof(*inv_view));
		sysop("dsb sy");
	}
}

/*
 * Inspect and, when unlocked and not inherited, quiesce a candidate mediated
 * DART at loader install time so a hostile kernel cannot leave bootloader
 * tables or bypass running by simply skipping DART_REGISTER_MMIO.
 *
 * Does not require power-domains (always-on blocks are probed directly). When
 * power-domains is present and PMGR reports a domain not active (e.g. PWRGATE
 * or CLKGATE — note CLKGATE retains registers), temporarily power it on via
 * pmgr_psreg_power_enable_saved() (parents first), run the probe/quiesce, and
 * restore its prior target mode via pmgr_restore_modes(). Never transition
 * firmware-owned, consumer-switched or inherited-on domains.
 */
static int gl2_pt_loader_collect_pd(const void *fdt, const char *node_name,
				    uint64_t pa, int ps, bool is_ancestor,
				    unsigned int depth, u64 *ps_addrs,
				    const char **ps_names, bool *ps_inherited,
				    bool *ps_needs_on, u32 *n_pds)
{
	if (ps < 0 || depth > 16U) {
		printf("GL2-PTMon: DART %s (0x%lx) unsupported power-domain; marking unmediated\n",
		       node_name, (unsigned long)pa);
		return -1;
	}
	if (is_ancestor && fdt_getprop(fdt, ps, "apple,always-on", NULL))
		return 0;

	int clen = 0;
	const fdt32_t *cells = fdt_getprop(fdt, ps, "#power-domain-cells", &clen);

	if ((cells && (clen != 4 || fdt32_ld(cells) != 0U)) ||
	    !gl2_dt_is_pmgr_pwrstate(fdt, ps)) {
		printf("GL2-PTMon: DART %s (0x%lx) unsupported power-domain; marking unmediated\n",
		       node_name, (unsigned long)pa);
		return -1;
	}

	const char *pname = fdt_get_name(fdt, ps, NULL);

	if (!pname)
		pname = "<unnamed>";

	bool inherited = false;

	if (gl2_dt_pmgr_domain_is_protected(fdt, ps, &inherited)) {
		printf("GL2-PTMon: DART %s (0x%lx) power-domain %s (or ancestor) is firmware/consumer-owned; marking unmediated\n",
		       node_name, (unsigned long)pa, pname);
		return -1;
	}

	uint64_t ps_pa = 0ULL;

	if (!gl2_dt_read_pmgr_psreg(fdt, ps, &ps_pa)) {
		printf("GL2-PTMon: DART %s (0x%lx) invalid power-domain %s reg; marking unmediated\n",
		       node_name, (unsigned long)pa, pname);
		return -1;
	}

	/* Collect non-always-on ancestors before children so parents enable first. */
	int plen = 0;
	const fdt32_t *ppd = fdt_getprop(fdt, ps, "power-domains", &plen);

	if (ppd) {
		if (plen <= 0 || (plen % 4) != 0)
			return -1;
		int pnwords = plen / 4;

		for (int i = 0; i < pnwords; i++) {
			int par = fdt_node_offset_by_phandle(fdt, fdt32_ld(&ppd[i]));

			if (gl2_pt_loader_collect_pd(fdt, node_name, pa, par,
						     true, depth + 1U, ps_addrs,
						     ps_names, ps_inherited,
						     ps_needs_on, n_pds) != 0)
				return -1;
		}
	}

	for (u32 k = 0; k < *n_pds; k++) {
		if (ps_addrs[k] == ps_pa)
			return 0;
	}
	if (*n_pds >= GL2_PT_PROBE_MAX_PDS) {
		printf("GL2-PTMon: DART %s (0x%lx) has >%u power-domains; marking unmediated\n",
		       node_name, (unsigned long)pa, GL2_PT_PROBE_MAX_PDS);
		return -1;
	}
	ps_addrs[*n_pds] = ps_pa;
	ps_names[*n_pds] = pname;
	ps_inherited[*n_pds] = inherited;
	ps_needs_on[*n_pds] = false;
	(*n_pds)++;
	return 0;
}

static enum gl2_pt_dart_probe_result
gl2_pt_loader_probe_dart(const void *fdt, int node, uint64_t pa,
			 uint64_t size, uint32_t dart_flags,
			 bool may_inherit_live, void *opaque)
{
	struct gl2_pt_probe_log *plog = (struct gl2_pt_probe_log *)opaque;
	if (plog && plog->serr_latched)
		return GL2_DART_PROBE_UNMEDIATED_FAULT;
	const char *node_name = fdt_get_name(fdt, node, NULL);

	if (!node_name)
		node_name = "<unnamed>";

	/*
	 * SEP's DART often ships disabled without its own power-domains while
	 * apple,sep owns an always-on or firmware-owned SEP PMGR domain that
	 * Stage 2 must never toggle. Check SEP's PMGR domain read-only first,
	 * and when Stage 2 SEP handoff is live, never quiesce dart-sep streams.
	 */
	{
		uint32_t dph = fdt_get_phandle(fdt, node);
		int snode = (dph != 0U && dph != UINT32_MAX) ?
			    fdt_node_offset_by_compatible(fdt, -1, "apple,sep") : -1;

		for (; snode >= 0;
		     snode = fdt_node_offset_by_compatible(fdt, snode, "apple,sep")) {
			int ilen = 0;
			const fdt32_t *iom = fdt_getprop(fdt, snode, "iommus", &ilen);

			if (!iom || ilen < 8 || fdt32_ld(&iom[0]) != dph)
				continue;
			int splen = 0;
			const fdt32_t *spd = fdt_getprop(fdt, snode, "power-domains", &splen);

			if (spd && splen >= 4) {
				int sps = fdt_node_offset_by_phandle(fdt, fdt32_ld(&spd[0]));
				uint64_t sps_pa = 0ULL;

				if (sps < 0 || !gl2_dt_is_pmgr_pwrstate(fdt, sps) ||
				    !gl2_dt_read_pmgr_psreg(fdt, sps, &sps_pa))
					return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
				enum exc_guard_t pprev = GUARD_OFF;
				bool psaved_a = false;
				int pfaults = gl2_pt_probe_guard_begin(&pprev, &psaved_a);
				u32 pwr = exc_guard_serr_latched ? 0U : read32(sps_pa);

				if (gl2_pt_probe_guard_end(pprev, psaved_a, pfaults, plog, pa))
					return GL2_DART_PROBE_UNMEDIATED_FAULT;
				if ((pwr & 0xF0U) == 0U)
					return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
			}
			break;
		}
	}

#ifdef ESP_STAGE2
	const struct sep_stage2_gl2_info *sep_info = sep_csr_stage2_gl2_info(NULL, NULL);

	if (sep_info && sep_info->sks_ool_live && sep_info->sep_dart_pa != 0ULL &&
	    pa == sep_info->sep_dart_pa) {
		enum exc_guard_t sprev = GUARD_OFF;
		bool ssaved_a = false;
		int sfaults = gl2_pt_probe_guard_begin(&sprev, &ssaved_a);
		bool locked = false;

		if (!exc_guard_serr_latched) {
			if (dart_flags & GL2_PT_DART_MMIO_F_T8110) {
				u32 prot = read32(pa + 0x200ULL);
				u32 plock = read32(pa + 0x208ULL);

				locked = (prot & plock & 1U) != 0U;
			} else {
				u32 cfg = read32(pa + 0x60ULL);

				locked = (cfg & (1U << 15)) != 0U;
			}
		}
		if (gl2_pt_probe_guard_end(sprev, ssaved_a, sfaults, plog, pa))
			return GL2_DART_PROBE_UNMEDIATED_FAULT;
		return locked ? GL2_DART_PROBE_UNMEDIATED_LOCKED : GL2_DART_PROBE_MEDIATED;
	}
#endif

	int len = 0;
	const fdt32_t *pd = fdt_getprop(fdt, node, "power-domains", &len);
	u64 ps_addrs[GL2_PT_PROBE_MAX_PDS];
	const char *ps_names[GL2_PT_PROBE_MAX_PDS];
	bool ps_inherited[GL2_PT_PROBE_MAX_PDS];
	bool ps_needs_on[GL2_PT_PROBE_MAX_PDS];
	struct gl2_usb_pd policy = { 0 };
	u32 words[GL2_PT_PROBE_MAX_PDS];
	u32 n_pds = may_inherit_live ?
		gl2_dt_usb_fabric_psregs(fdt, node, ps_addrs, ps_names, &policy) : 0U;
	bool usb_fabric = n_pds != 0U;

	if (!usb_fabric && pd) {
		if (len <= 0 || (len % 4) != 0) {
			printf("GL2-PTMon: DART %s (0x%lx) malformed power-domains; marking unmediated\n",
			       node_name, (unsigned long)pa);
			return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
		}
		int nwords = len / 4;

		for (int i = 0; i < nwords; i++) {
			int ps = fdt_node_offset_by_phandle(fdt, fdt32_ld(&pd[i]));

			if (gl2_pt_loader_collect_pd(fdt, node_name, pa, ps,
						     false, 0U, ps_addrs,
						     ps_names, ps_inherited,
						     ps_needs_on, &n_pds) != 0)
				return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
		}
	}

	enum exc_guard_t prev = GUARD_OFF;
	bool saved_a = false;
	int faults = 0;
	bool need_power = false;
	u8 pre_ps[GL2_PT_PROBE_MAX_PDS];

	memset(pre_ps, 0, sizeof(pre_ps));
	if (n_pds > 0) {
		faults = gl2_pt_probe_guard_begin(&prev, &saved_a);
		if (exc_guard_serr_latched) {
			gl2_pt_probe_guard_end(prev, saved_a, faults, plog, pa);
			return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
		}
		for (u32 i = 0; i < n_pds; i++) {
			u32 pwr = read32(ps_addrs[i]);

			sysop("dsb sy");
			sysop("isb");
			if (exc_count != faults) {
				gl2_pt_probe_guard_end(prev, saved_a, faults, plog, pa);
				printf("GL2-PTMon: DART %s (0x%lx) fault reading power-domain %s (0x%lx); marking unmediated\n",
				       node_name, (unsigned long)pa, ps_names[i],
				       (unsigned long)ps_addrs[i]);
				return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
			}
			words[i] = pwr;
			pre_ps[i] = (u8)((pwr >> 4) & 0xFU);
			if (!usb_fabric && pre_ps[i] != 0xFU) {
				if (ps_inherited[i]) {
					gl2_pt_probe_guard_end(prev, saved_a, faults, plog, pa);
					printf("GL2-PTMon: DART %s (0x%lx) inherited-on domain %s is off (0x%x); marking unmediated\n",
					       node_name, (unsigned long)pa, ps_names[i], pwr);
					return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
				}
				ps_needs_on[i] = true;
				need_power = true;
			}
		}
		if (gl2_pt_probe_guard_end(prev, saved_a, faults, plog, pa))
			return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
	}

	if (plog && plog->count < GL2_PT_MAX_DMA_MMIO) {
		struct gl2_pt_probe_log_entry *pe = &plog->entries[plog->count++];

		pe->pa_base = pa;
		pe->n_pds = (u8)n_pds;
		pe->did_power = need_power;
		memcpy(pe->pre_ps, pre_ps, sizeof(pre_ps));
		pe->usb_fabric = usb_fabric;
		if (usb_fabric)
			memcpy(pe->usb_words, words, n_pds * sizeof(*words));
	} else if (usb_fabric) {
		return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
	}

	if (usb_fabric) {
		u32 bad;
		enum gl2_usb_power power = gl2_pt_usb_power(words, n_pds, policy, &bad);

		if (power == GL2_USB_UNSAFE) {
			printf("GL2-PTMon: DART %s (0x%lx) domain %s (0x%lx) PMGR=0x%x; marking unmediated\n",
			       node_name, (unsigned long)pa, ps_names[bad],
			       (unsigned long)ps_addrs[bad], words[bad]);
			return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
		}
		if (power == GL2_USB_GATED)
			return GL2_DART_PROBE_DEFER_USB_GATED;
		if (policy.cio_gated)
			return GL2_DART_PROBE_DEFER_USB;
	}

	struct pmgr_saved_modes saved;
	bool did_power = false;

	saved.count = 0;
	if (need_power) {
		did_power = true;
		for (u32 i = 0; i < n_pds; i++) {
			if (!ps_needs_on[i])
				continue;
			if (pmgr_psreg_power_enable_saved((uintptr_t)ps_addrs[i], &saved) < 0) {
				pmgr_restore_modes(&saved);
				printf("GL2-PTMon: DART %s (0x%lx) failed to power on %s (0x%lx); marking unmediated\n",
				       node_name, (unsigned long)pa, ps_names[i],
				       (unsigned long)ps_addrs[i]);
				return GL2_DART_PROBE_UNMEDIATED_POWER_FAIL;
			}
		}
	}

	faults = gl2_pt_probe_guard_begin(&prev, &saved_a);
	enum gl2_pt_dart_probe_result res = exc_guard_serr_latched ?
		GL2_DART_PROBE_UNMEDIATED_FAULT :
		gl2_pt_loader_probe_dart_mmio(node_name, pa, size, dart_flags,
					      may_inherit_live, true, NULL, NULL);
	bool faulted = gl2_pt_probe_guard_end(prev, saved_a, faults, plog, pa);

	if (faulted) {
		res = GL2_DART_PROBE_UNMEDIATED_FAULT;
		printf("GL2-PTMon: DART %s (0x%lx) faulted during probe%s; marking unmediated\n",
		       node_name, (unsigned long)pa,
		       (plog && plog->serr_latched) ? " (SError latched)" : "");
	}
	if (did_power)
		pmgr_restore_modes(&saved);
	/* Even an idle bank must pass the USB handoff and power checks at ADOPT. */
	if (usb_fabric && (res == GL2_DART_PROBE_MEDIATED ||
			   res == GL2_DART_PROBE_MEDIATED_QUIESCED))
		return GL2_DART_PROBE_DEFER_USB_IDLE;
	return res;
}

static void gl2_pt_loader_record_dt_error(void *fdt, int fdt_bufsize, const char *reason)
{
	if (!fdt || fdt_bufsize <= 0 || !reason)
		return;
	if (fdt_open_into(fdt, fdt, fdt_bufsize) != 0)
		return;
	int chosen = fdt_path_offset(fdt, "/chosen");

	if (chosen < 0)
		chosen = fdt_add_subnode(fdt, 0, "chosen");
	if (chosen >= 0)
		(void)fdt_setprop_string(fdt, chosen, "aurora,gl2-ptmon-error", reason);
	(void)fdt_pack(fdt);
}

#ifdef ESP_STAGE2
static bool gl2_pt_pretype_sep_dart_tbl(struct gl2_pt_state *pt, uint64_t *frames,
					u64 tbl_pa, u32 lvl, bool is_dart2,
					bool is_root, u64 parent_pfn,
					u64 iova_base, u64 sks_iova)
{
	if ((tbl_pa & GL2_PT_PAGE_MASK) != 0ULL ||
	    tbl_pa < pt->boot.ram_base ||
	    tbl_pa - pt->boot.ram_base >= pt->boot.ram_size)
		return false;

	u64 pfn = (tbl_pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT;
	u64 cur = frames[pfn];

	if (gl2_fr_type(cur) == GL2_PT_FRAME_DART_PT) {
		/* Root tables may be shared only across TTBR slots; children have 1 parent. */
		return is_root && gl2_fr_is_root(cur) && gl2_fr_is_frozen(cur) &&
		       gl2_fr_level(cur) == lvl &&
		       gl2_fr_is_dart2(cur) == is_dart2;
	}
	if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY || gl2_fr_ref_cnt(cur) != 0ULL)
		return false;

	u32 enc_ref = is_root ? 0U : (1U | (u32)((parent_pfn & 0xFFFFFFULL) << 1));
	u32 enc_aux = is_root ? 0U : (u32)((parent_pfn >> 24) & 0x3ULL);

	if (!is_root && parent_pfn >= (1ULL << 26))
		return false;

	frames[pfn] = gl2_fr_make(GL2_PT_FRAME_DART_PT, lvl, is_dart2 ? 1U : 0U,
				  is_root, enc_ref, 0U, enc_aux) | GL2_FR_FROZEN;

	const u64 *entries = (const u64 *)(uintptr_t)tbl_pa;
	u32 valid_cnt = 0U;
	u32 shift = (lvl == 1U) ? 36U : ((lvl == 2U) ? 25U : 14U);

	for (u32 i = 0U; i < GL2_PT_ENTRIES_PER_PAGE; i++) {
		u64 pte = entries[i];
		u64 slot_iova = iova_base + ((u64)i << shift);

		if (!(pte & GL2_DART_PTE_VALID)) {
			if (pte != 0ULL)
				return false;
			continue;
		}
		valid_cnt++;
		u64 tpa = is_dart2 ? ((pte & GL2_DART2_PADDR_MASK) << GL2_DART2_PADDR_SHIFT) :
				     (pte & GL2_DART1_PADDR_MASK);
		if ((tpa & GL2_PT_PAGE_MASK) != 0ULL)
			return false;
		if (lvl < 3U) {
			if (!gl2_pt_pretype_sep_dart_tbl(pt, frames, tpa, lvl + 1U,
							 is_dart2, false, pfn,
							 slot_iova, sks_iova))
				return false;
		} else if (slot_iova == sks_iova ||
			   slot_iova == sks_iova + GL2_PT_PAGE_SIZE) {
			u64 exp_pa = pt->dma.sep_sks_hw_in_pa +
				     (slot_iova - sks_iova);
			if (tpa != exp_pa)
				return false;
		} else if (tpa == pt->dma.sep_sks_hw_in_pa ||
			   tpa == pt->dma.sep_sks_hw_in_pa + GL2_PT_PAGE_SIZE) {
			return false;
		} else {
			if (tpa < pt->boot.ram_base ||
			    tpa - pt->boot.ram_base >= pt->boot.ram_size)
				return false;
			u64 lpfn = (tpa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT;
			u64 lfr = frames[lpfn];

			if (gl2_fr_type(lfr) != GL2_PT_FRAME_ORDINARY)
				return false;
			frames[lpfn] = gl2_fr_with_ref_cnt(lfr, gl2_fr_ref_cnt(lfr) + 1ULL);
		}
	}

	frames[pfn] = (frames[pfn] & ~GL2_FR_VALID_MASK) |
		      (((u64)valid_cnt & GL2_FR_VALID_MAX) << GL2_FR_VALID_SHIFT);
	return true;
}

static bool gl2_pt_pretype_live_sep_dart(struct gl2_pt_state *pt, uint64_t *frames,
					 const struct gl2_pt_dma_mmio_range *r)
{
	u64 pa = r->pa_base;
	bool is_t8110 = (r->flags & GL2_PT_DART_MMIO_F_T8110) != 0U;
	bool is_dart2 = is_t8110 || ((r->flags & GL2_PT_DART_MMIO_F_DART2_FMT) != 0U);
	bool saw_any = false;

	if (is_t8110) {
		u32 num_sids = read32(pa + 0x0CULL) & 0x1FFU;

		if (num_sids == 0U || num_sids > 256U)
			num_sids = 256U;
		for (u32 sid = 0U; sid < num_sids; sid++) {
			u64 tcr_pa = pa + 0x1000ULL + ((u64)sid << 2);
			u32 tcr = read32(tcr_pa);
			u32 ttbr = read32(pa + 0x1400ULL + ((u64)sid << 2));
			u32 en = read32(pa + 0xC00ULL + ((u64)(sid >> 5) << 2));
			bool stream_en = (en & (1U << (sid & 31U))) != 0U;

			if (!(ttbr & 1U)) {
				if (stream_en && tcr != 0U)
					return false;
				if ((tcr & ~GL2_DART2_TCR_TRANSLATE_EN) != 0U) {
					write32(tcr_pa, 0U);
					sysop("dsb sy");
					if ((read32(tcr_pa) & ~GL2_DART2_TCR_TRANSLATE_EN) != 0U)
						return false;
				}
				continue;
			}
			if (!stream_en || !(tcr & 1U) ||
			    (tcr & ~GL2_DART2_TCR_ALLOWED_MASK) != 0U ||
			    (tcr & GL2_DART2_TCR_REMAP_EN) != 0U)
				return false;
			u32 root_lvl = (tcr & GL2_DART2_TCR_FOUR_LEVEL) ? 1U : 2U;
			u64 root_pa = ((u64)(ttbr >> 2)) << 14;
			u64 sks_iova = (root_lvl == 1U) ?
				       pt->dma.sep_sks_in_iova :
				       (pt->dma.sep_sks_in_iova & ((1ULL << 36) - 1ULL));

			if (!gl2_pt_pretype_sep_dart_tbl(pt, frames, root_pa, root_lvl,
							 true, true, 0ULL, 0ULL, sks_iova))
				return false;
			saw_any = true;
		}
		return saw_any;
	}

	u32 en_mask = read32(pa + 0xFCULL);
	u64 sks_iova = pt->dma.sep_sks_in_iova & ((1ULL << 38) - 1ULL);

	for (u32 sid = 0U; sid < 16U; sid++) {
		u64 tcr_pa = pa + 0x100ULL + ((u64)sid << 2);
		u32 tcr = read32(tcr_pa);
		bool sid_has_ttbr = false;

		for (u32 idx = 0U; idx < 4U; idx++) {
			u32 ttbr = read32(pa + 0x200ULL + ((u64)sid << 4) + ((u64)idx << 2));

			if (!(ttbr & (1U << 31)))
				continue;
			if (!(en_mask & (1U << sid)) || !(tcr & (1U << 7)) ||
			    (tcr & ~GL2_DART1_TCR_ALLOWED_MASK) != 0U)
				return false;
			u64 root_pa = ((u64)(ttbr & 0x7FFFFFFFU)) << 12;

			if (!gl2_pt_pretype_sep_dart_tbl(pt, frames, root_pa, 2U,
							 is_dart2, true, 0ULL,
							 ((u64)idx) << 36, sks_iova))
				return false;
			sid_has_ttbr = true;
			saw_any = true;
		}
		if (!sid_has_ttbr && tcr != 0U) {
			if (en_mask & (1U << sid))
				return false;
			write32(tcr_pa, 0U);
			sysop("dsb sy");
			if (read32(tcr_pa) != 0U)
				return false;
		}
	}
	return saw_any;
}
#endif

static bool gl2_pt_loader_init(struct gl2_pt_state *pt,
			       struct gl2_pt_diag_view *diag,
			       struct gl2_pt_dma_inv_view *inv_view,
			       struct gl2_pt_dma_leaf_view *leaf_view,
			       u64 carveout_pa, u64 hmac_mmio_pa,
			       void *fdt, int fdt_bufsize, u64 tramp_pa,
			       enum aura_ptmon_mode req_mode)
{
	gl2_ptmon_carveout_shared = 0;
	gl2_ptmon_handoff_done = 0;
	gl2_ptmon_boot_reset_active = 0;
	gl2_ptmon_secondary_reset_active = 0;
	memset(inv_view, 0, sizeof(*inv_view));
	memset(leaf_view, 0, sizeof(*leaf_view));
#ifdef ESP_STAGE2
	bool sks_remapped = false;
#endif

	bool regs_only = (req_mode == AURA_PTMON_REGS);
	u32 abi_mode = regs_only ? GL2_PT_MODE_REGS : GL2_PT_MODE_FULL;

	u64 dram_base = 0, dram_size = 0;
	gl2_pt_get_dram_bounds(&dram_base, &dram_size);

	/* Query CTXR exec window before sizing mon_ttbr0 so L2 blocks over it split to L3 */
	u64 ctxr_base = 0, ctxr_size = 0;
	bool has_ctxr_win = ctxr_exec_window(&ctxr_base, &ctxr_size);

	struct gl2_pt_pa_range no_block[10];
	size_t no_block_cnt = gl2_pt_collect_no_block_ranges(dram_base,
							     has_ctxr_win ? ctxr_base : 0ULL,
							     has_ctxr_win ? ctxr_size : 0ULL,
							     no_block, ARRAY_SIZE(no_block));

	u64 ft_size = regs_only ? 0ULL : gl2_pt_frame_table_bytes(dram_size);
	u64 mon_ttbr0_size = gl2_pt_mon_ttbr0_bytes_ex(dram_base, dram_size, ft_size,
						       tramp_pa != 0,
						       no_block, no_block_cnt);
	u64 mon_hib_ttbr1_size = regs_only ? 0ULL :
				 ((u64)GL2_PT_HIB_TTBR1_PAGES << GL2_PT_PAGE_SHIFT);
	u64 sep_sks_mon_size = regs_only ? 0ULL : (2ULL * GL2_PT_PAGE_SIZE);
	u64 total_size = ft_size + mon_ttbr0_size + mon_hib_ttbr1_size + sep_sks_mon_size;

	if ((!regs_only && !ft_size) || !mon_ttbr0_size || total_size < ft_size) {
		printf("GL2-PTMon: bad RAM geometry 0x%lx +0x%lx\n", dram_base, dram_size);
		goto fail;
	}

	/* Place frame table + mon_ttbr0 in regular RAM outside the CTXR exec window */
	if (has_ctxr_win) {
		u64 ctxr_end = ALIGN_UP(ctxr_base + ctxr_size, GL2_PT_PAGE_SIZE);
		if (heapblock_high_water() < ctxr_end && !heapblock_raise_base(ctxr_end)) {
			printf("GL2-PTMon: cannot place tables above exec window\n");
			goto fail;
		}
	}

	u64 alloc_start = ALIGN_UP(heapblock_high_water(), GL2_PT_PAGE_SIZE);
	u64 usable_end = cur_boot_args.phys_base + cur_boot_args.mem_size;
	u64 hlim = heapblock_limit();
	if (hlim && hlim < usable_end)
		usable_end = hlim;
	if (alloc_start >= usable_end || total_size > usable_end - alloc_start) {
		printf("GL2-PTMon: OOM for tables (%lu KiB)\n", (unsigned long)(total_size >> 10));
		goto fail;
	}

	u8 *region = heapblock_alloc_aligned(total_size, GL2_PT_PAGE_SIZE);
	u64 aux_pa = (u64)(uintptr_t)region;
	u64 ft_pa = regs_only ? 0ULL : aux_pa;
	u64 mon_ttbr0_pa = aux_pa + ft_size;
	u64 mon_hib_ttbr1_pa = regs_only ? 0ULL : (mon_ttbr0_pa + mon_ttbr0_size);
	u64 sep_sks_mon_pa = regs_only ? 0ULL : (mon_hib_ttbr1_pa + mon_hib_ttbr1_size);

	if (!regs_only) {
		/* Zero frame table, hibernation scratch TTBR1, and SKS inspection pages */
		memset(region, 0, ft_size);
		memset(region + ft_size + mon_ttbr0_size, 0,
		       mon_hib_ttbr1_size + sep_sks_mon_size);
	}

	int rc = gl2_pt_build_mon_ttbr0_ex(region + ft_size, mon_ttbr0_pa, mon_ttbr0_size,
					   dram_base, dram_size, ft_pa, ft_size,
					   GL2_PT_MON_PHYS_VA_BASE,
					   regs_only ? 0ULL : GL2_PT_MON_FT_VA_BASE,
					   tramp_pa, no_block, no_block_cnt);
	if (rc != GL2_PT_OK) {
		printf("GL2-PTMon: mon_ttbr0 build failed (%d)\n", rc);
		goto fail;
	}

	struct gl2_pt_boot_info boot;
	memset(&boot, 0, sizeof(boot));
	boot.ram_base = dram_base;
	boot.ram_size = dram_size;
	boot.carveout_pa = carveout_pa;
	boot.carveout_size = GL2_FTPM_TOTAL_SIZE;
	boot.frame_table_pa = ft_pa;
	boot.frame_table_size = ft_size;
	boot.frame_count = dram_size >> GL2_PT_PAGE_SHIFT;
	boot.user_root_level = 0;
	boot.kernel_root_level = 0;
	boot.mon_ttbr0_pa = mon_ttbr0_pa;
	boot.mon_ttbr0_size = mon_ttbr0_size;
	boot.mon_phys_va_base = GL2_PT_MON_PHYS_VA_BASE;
	boot.mon_ft_va_base = regs_only ? 0ULL : GL2_PT_MON_FT_VA_BASE;
	boot.mon_asid = 0xFFFFU;
	boot.mode = abi_mode;
	boot.mon_hib_ttbr1_pa = mon_hib_ttbr1_pa;
	boot.hmac_mmio_pa = regs_only ? 0ULL : hmac_mmio_pa;

	if (gl2_pt_init_boot(pt, &boot) != GL2_PT_OK)
		goto fail;

	struct gl2_pt_pa_range mon_ranges[GL2_PT_MAX_MONITOR_NOMAP];
	size_t mon_range_cnt = 0;

	if (!regs_only) {
		/* Temporarily point frame_table_va at identity-mapped ft_pa while marking frames */
		pt->frame_table_va = (uintptr_t)ft_pa;

		/*
		 * Mark and record every monitor-owned address range through one
		 * helper so frame-table typing and no-map /reserved-memory nodes
		 * cannot drift apart on direct-boot (no EFI memory map) machines.
		 */
#define MARK_MON_RANGE(pa, sz)                                                                     \
	do {                                                                                       \
		if (gl2_pt_mark_and_record_monitor(pt, mon_ranges, &mon_range_cnt,                 \
						   ARRAY_SIZE(mon_ranges), (pa), (sz)) != 0) {     \
			printf("GL2-PTMon: failed to mark monitor address range 0x%lx +0x%lx\n",   \
			       (unsigned long)(pa), (unsigned long)(sz));                          \
			goto fail;                                                                 \
		}                                                                                  \
	} while (0)

		/* 1. Monitor 336 KiB carveout (CODE, STATE, RO_VIEW, STACKS; MAILBOX stays ORDINARY) */
		MARK_MON_RANGE(carveout_pa + GL2_FTPM_CODE_OFF, GL2_FTPM_CODE_SIZE);
		MARK_MON_RANGE(carveout_pa + GL2_FTPM_STATE_OFF, GL2_FTPM_STATE_SIZE);
		MARK_MON_RANGE(carveout_pa + GL2_FTPM_RO_OFF, GL2_FTPM_RO_SIZE);
		MARK_MON_RANGE(carveout_pa + GL2_FTPM_STACKS_OFF, GL2_FTPM_STACKS_SIZE);

		/* 2. Frame table + monitor-owned TTBR0 table pages */
		MARK_MON_RANGE(ft_pa, total_size);

		/* 3. Bootloader resident image (vectors, reset code, .bss.smp_shared, spin_table, s2r_mailbox) */
		MARK_MON_RANGE((u64)(uintptr_t)_base,
			       (u64)(uintptr_t)_end - (u64)(uintptr_t)_base);

		/* 4. Locked-RVBAR relay page and relocated old vector page */
		u64 relay = smp_rvbar_relay();
		if (relay)
			MARK_MON_RANGE(ALIGN_DOWN(relay, GL2_PT_PAGE_SIZE), GL2_PT_PAGE_SIZE);
		if (relocated_from)
			MARK_MON_RANGE(ALIGN_DOWN(relocated_from, GL2_PT_PAGE_SIZE),
				       GL2_PT_PAGE_SIZE);
		/*
		 * Every other address a locked reset vector enters at: a branch an
		 * earlier stage left is accepted without this image installing a relay.
		 */
		u64 rv_entry[GL2_PT_MAX_CPUS];
		int rv_entries = smp_locked_reset_entries(rv_entry, ARRAY_SIZE(rv_entry));
		if (rv_entries < 0) {
			printf("GL2-PTMon: too many locked reset-vector entry addresses\n");
			goto fail;
		}
		for (int i = 0; i < rv_entries; i++) {
			u64 pg = ALIGN_DOWN(rv_entry[i], GL2_PT_PAGE_SIZE);

			/* Marking clamps to RAM; say so instead of skipping silently. */
			if (pg < pt->boot.ram_base || pg - pt->boot.ram_base >= pt->boot.ram_size)
				printf("GL2-PTMon: locked reset-vector entry 0x%lx is outside RAM, "
				       "not owned\n",
				       (unsigned long)pg);
			MARK_MON_RANGE(pg, GL2_PT_PAGE_SIZE);
		}

		/* 5. Out-of-image secondary CPU stacks / spin-table block */
		u64 smp_blk = 0, smp_blk_sz = 0;
		if (smp_secondary_block(&smp_blk, &smp_blk_sz))
			MARK_MON_RANGE(smp_blk, smp_blk_sz);
#ifdef SMP_HEAP_STACKS
		for (int i = 0; i < SECONDARY_STACKS; i++) {
			if (secondary_stacks[i])
				MARK_MON_RANGE((u64)(uintptr_t)secondary_stacks[i],
					       SECONDARY_STACK_SIZE);
		}
#endif
#ifdef ESP_STAGE2
		/* 6. Monitor-isolated SEP SKS hardware input DMA buffer (2 x 16 KiB) */
		const struct sep_stage2_gl2_info *sep_info = sep_csr_stage2_gl2_info(NULL, NULL);

		if (sep_info && sep_info->sks_ool_live && sep_info->sks_hw_in_pa &&
		    sep_info->sep_dart_pa) {
			if (sep_csr_stage2_remap_sks_hw_in(fdt, fdt_bufsize) != 0) {
				printf("GL2-PTMon: failed to remap SEP SKS hw-in DMA buffer\n");
				goto fail;
			}
			sks_remapped = true;
			MARK_MON_RANGE(sep_info->sks_hw_in_pa, SEP_HANDOFF_SKS_SIZE);
			pt->dma.sep_flags |= GL2_SEP_F_SKS_OOL_LIVE;
			pt->dma.sep_dart_pa = sep_info->sep_dart_pa;
			pt->dma.sep_sks_stage_pa = sep_info->sks_stage_pa;
			pt->dma.sep_sks_hw_in_pa = sep_info->sks_hw_in_pa;
			pt->dma.sep_sks_mon_pa = sep_sks_mon_pa;
			pt->dma.sep_sks_in_iova = sep_info->sks_in_dart_iova;
		}
#endif
#undef MARK_MON_RANGE

		/* Restore GL2 runtime monitor-TTBR0 virtual address for frame table */
		pt->frame_table_va = (uintptr_t)GL2_PT_MON_FT_VA_BASE;

		/* Populate sealed boot-time DART/SART DMA MMIO inventory from handoff FDT */
		size_t inv_total = 0, inv_unmed = 0;

		int rv_cnt = 0;

		if (gl2_pt_loader_seal_reset_vectors) {
			/*
			 * No hardware lock holds these cores' reset vectors, so keep the
			 * kernel from mapping the registers writable instead. They go in
			 * first: the device-tree pass below closes the inventory.
			 */
			u64 rv_regs[GL2_PT_MAX_CPUS], rv_vals[GL2_PT_MAX_CPUS], rv_mask = 0;

			rv_cnt = smp_reset_vector_regs(rv_regs, rv_vals, &rv_mask,
						       GL2_PT_MAX_CPUS);

			for (int i = 0; i < rv_cnt; i++) {
				if (gl2_pt_dma_reset_vector_add(pt, rv_regs[i], rv_mask,
								rv_vals[i]) != 0) {
					rv_cnt = -1;
					break;
				}
			}
			if (rv_cnt <= 0) {
				printf("GL2-PTMon: could not seal the CPU reset-vector registers\n");
				gl2_pt_loader_record_dt_error(fdt, fdt_bufsize,
							      "reset-vector-seal-failed");
				goto fail;
			}
			printf("GL2-PTMon: sealed %d CPU reset-vector registers read-only\n",
			       rv_cnt);
			/* Pages, not registers, are what the inventory counts. */
			rv_cnt = (int)pt->dma.mmio_count;
		}
		memset(&gl2_pt_loader_probe_log, 0, sizeof(gl2_pt_loader_probe_log));
		int inv_rc = gl2_pt_dma_inventory_from_fdt(pt, fdt, gl2_pt_loader_probe_dart,
							   &gl2_pt_loader_probe_log,
							   &inv_total, &inv_unmed);
		if (gl2_pt_loader_probe_log.serr_latched) {
			sysop("dsb sy");
			sysop("isb");
			gl2_pt_loader_probe_log.serr_isr = mrs(ISR_EL1);
			printf("GL2-PTMon: SError latched during DMA probe (0x%lx, ISR_EL1=0x%lx); aborting monitor install\n",
			       (unsigned long)gl2_pt_loader_probe_log.serr_pa,
			       (unsigned long)gl2_pt_loader_probe_log.serr_isr);
			gl2_pt_loader_record_dt_error(fdt, fdt_bufsize, "dma-serror");
			goto fail;
		}
		if (inv_rc != 0) {
			printf("GL2-PTMon: DMA MMIO inventory failed (overflow or conflict)\n");
			gl2_pt_loader_record_dt_error(fdt, fdt_bufsize, "dma-inventory-failed");
			goto fail;
		}
#ifdef ESP_STAGE2
		if (pt->dma.sep_flags & GL2_SEP_F_SKS_OOL_LIVE) {
			const struct gl2_pt_dma_mmio_range *sep_r = NULL;

			for (uint32_t i = 0; i < pt->dma.mmio_count && i < GL2_PT_MAX_DMA_MMIO; i++) {
				if (pt->dma.mmio[i].kind == GL2_PT_DMA_MMIO_KIND_DART &&
				    pt->dma.mmio[i].pa_base == pt->dma.sep_dart_pa &&
				    !(pt->dma.mmio[i].state & GL2_DMA_MMIO_S_UNMEDIATED)) {
					sep_r = &pt->dma.mmio[i];
					break;
				}
			}
			if (!sep_r ||
			    !gl2_pt_pretype_live_sep_dart(pt, (uint64_t *)(uintptr_t)ft_pa, sep_r)) {
				printf("GL2-PTMon: failed to pre-type live dart-sep tables\n");
				gl2_pt_loader_record_dt_error(fdt, fdt_bufsize,
							      "sep-dart-pretype-failed");
				goto fail;
			}
		}
#endif
		inv_total += (size_t)rv_cnt;
		size_t inv_ro = 0;

		for (uint32_t i = 0; i < pt->dma.mmio_count && i < GL2_PT_MAX_DMA_MMIO; i++) {
			if (pt->dma.mmio[i].state & GL2_DMA_MMIO_S_RO_ONLY)
				inv_ro++;
		}
		printf("GL2-PTMon: DMA inventory %zu address ranges (%zu mediated, %zu read-only sealed, %zu unmediated, %u tunables%s, %u leaf_mmio, %u pd_psregs)\n",
		       inv_total, inv_total - inv_unmed - inv_ro, inv_ro, inv_unmed,
		       pt->dma.tunable_count,
		       pt->dma.tunable_overflow ? ", OVERFLOW" : "",
		       pt->dma.leaf_mmio_count, pt->dma.pd_psreg_count);
		gl2_pt_dma_inv_publish(pt, inv_view, &gl2_pt_loader_probe_log);
		gl2_pt_dma_leaf_publish(pt, leaf_view);
	}

	pt->phys_map_va_base = (uintptr_t)GL2_PT_MON_PHYS_VA_BASE;
	gl2_pt_diag_init(diag, abi_mode);

	if (gl2_pt_publish_dt(fdt, fdt_bufsize, carveout_pa, aux_pa, total_size, abi_mode,
			      mon_ranges, mon_range_cnt, usable_end)) {
		printf("GL2-PTMon: DT publish failed\n");
		goto fail;
	}

	/*
	 * Publish MPIDR->slot map and page tables to PoC before making
	 * gl2_ptmon_carveout_shared non-zero for waiting secondary CPUs.
	 */
	dc_cvac_range(region, total_size);
	dc_cvac_range(gl2_ptmon_cpu_mpidr, sizeof(gl2_ptmon_cpu_mpidr));
	sysop("dsb sy");
	gl2_ptmon_carveout_shared = carveout_pa;
	dc_cvac_range(&gl2_ptmon_carveout_shared, sizeof(gl2_ptmon_carveout_shared));
	sysop("dsb sy");
	/* Wake any secondary CPU already parked in smp_secondary_entry() WFE loop */
	sysop("sev");

	printf("GL2-PTMon: %s (RAM 0x%lx +0x%lx, FT %lu KiB, ttbr0 0x%lx %lu KiB)\n",
	       regs_only ? "regs" : "full", dram_base, dram_size,
	       (unsigned long)(ft_size >> 10), mon_ttbr0_pa,
	       (unsigned long)(mon_ttbr0_size >> 10));
	return true;

fail:
#ifdef ESP_STAGE2
	if (sks_remapped && sep_csr_stage2_restore_sks_stage(fdt, fdt_bufsize) != 0)
		printf("GL2-PTMon: failed to restore SEP SKS stage DMA buffer after abort\n");
#endif
	memset(pt, 0, sizeof(*pt));
	memset(diag, 0, sizeof(*diag));
	memset(inv_view, 0, sizeof(*inv_view));
	memset(leaf_view, 0, sizeof(*leaf_view));
	gl2_ptmon_carveout_shared = 0;
	gl2_ptmon_handoff_done = 0;
	gl2_ptmon_boot_reset_active = 0;
	gl2_ptmon_secondary_reset_active = 0;
	for (size_t i = 0; i < GL2_PT_MAX_CPUS; i++)
		gl2_ptmon_cpu_mpidr[i] = GL2_PTMON_MPIDR_INVALID;
	dc_cvac_range(gl2_ptmon_cpu_mpidr, sizeof(gl2_ptmon_cpu_mpidr));
	return false;
}
#endif /* GL2_PTMON */

static void gl2_ftpm_abort_hw_lockout(bool hmac_done)
{
#ifdef ESP_STAGE2
	sep_csr_stage2_wipe_nv_blob();
#endif
	if (!hmac_done)
		(void)gl2_ftpm_probe_hw_hmac(NULL, NULL, NULL);
	(void)gl2_ftpm_probe_hw_uid1(NULL, false);
}

int gl2_ftpm_install(void *fdt, int fdt_bufsize, const void *kernel)
{
	if (!cpu_supports_gl2_ftpm()) {
		gl2_ftpm_abort_hw_lockout(false);
		return 0;
	}

	size_t gz_size = (size_t)(gl2_ftpm_blob_end - gl2_ftpm_blob_start);
	if (gz_size == 0 || gz_size > GL2_FTPM_CODE_SIZE) {
		gl2_ftpm_abort_hw_lockout(false);
		printf("GL2-fTPM: invalid compressed resident blob size %zu\n", gz_size);
		return -1;
	}

	u8 *base = NULL;
	u64 phys = 0;
	u64 ctxr_base = 0, ctxr_size = 0;
	u8 entropy[32];

	if (gl2_ftpm_take_boot_entropy(fdt, entropy)) {
		gl2_ftpm_abort_hw_lockout(false);
		printf("GL2-fTPM: no usable /chosen/rng-seed to key the monitor from\n");
		return -1;
	}

	/*
	 * On CTXR-confined Macs (M4/M5), secondary CPUs can only fetch
	 * privileged instructions inside CTXR_D, and Linux's
	 * execmem_confine_arch_verify() verifies every PTE_PXN=0 mapping lies
	 * inside aurora,ctxr-exec-window. Place the 336 KiB no-map carveout
	 * 8 MiB below the top of the OS exec window (leaving the top 8 MiB for
	 * U-Boot relocation and the lower window for Linux); Linux's
	 * ctxr_snapshot_free() automatically excludes no-map reserved-memory
	 * from the executable pool.
	 */
	if (ctxr_exec_window(&ctxr_base, &ctxr_size) &&
	    ctxr_size >= (64ULL * SZ_1M)) {
		phys = ctxr_base + ctxr_size - (8ULL * SZ_1M);
		base = (u8 *)(uintptr_t)phys;

		/*
		 * Nothing allocated this spot: kboot_move_to_exec_window() put
		 * the next stage at the bottom of the window, and an image
		 * that reaches up here (its BSS included) would share it.
		 */
		if (kernel) {
			const u8 *kp = (const u8 *)kernel;
			u64 kstart = (u64)(uintptr_t)kernel;
			u32 magic = 0;
			u64 img_sz = 0;

			memcpy(&magic, kp + 56, 4);
			memcpy(&img_sz, kp + 16, 8);
			if (magic == ARM64_IMAGE_MAGIC && kstart < phys + GL2_FTPM_TOTAL_SIZE &&
			    (img_sz == 0ULL || img_sz > UINT64_MAX - kstart ||
			     kstart + img_sz > phys)) {
				printf("GL2-fTPM: next stage [0x%lx, +0x%lx) reaches the carveout at 0x%lx\n",
				       kstart, img_sz, phys);
				gl2_ftpm_abort_hw_lockout(false);
				for (int i = 0; i < 32; i++)
					((volatile u8 *)entropy)[i] = 0;
				return -1;
			}
		}
	} else {
		base = heapblock_alloc_aligned(GL2_FTPM_TOTAL_SIZE, SZ_16K);
		phys = (u64)(uintptr_t)base;
	}

	memset(base, 0, GL2_FTPM_TOTAL_SIZE);

	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro = (struct gl2_ftpm_ro_view *)(base + GL2_FTPM_RO_OFF);

	st->magic = GL2_FTPM_STATE_MAGIC;
	ro->magic = GL2_FTPM_RO_MAGIC;
	ro->version = GL2_FTPM_ABI_VERSION;
	ro->pcr_count = GL2_FTPM_PCR_COUNT;

	u8 session_hmac[48];
	bool have_session_hmac = false;

	memset(session_hmac, 0, sizeof(session_hmac));
	u64 hmac_mmio_pa = gl2_ftpm_probe_hw_hmac(st, session_hmac, &have_session_hmac);
	(void)hmac_mmio_pa;

	if (gl2_ftpm_add_dt_nodes(fdt, fdt_bufsize, phys)) {
		gl2_ftpm_abort_hw_lockout(true);
		p256_wipe(session_hmac, sizeof(session_hmac));
		for (int i = 0; i < 32; i++)
			((volatile u8 *)entropy)[i] = 0;
		p256_wipe(st, sizeof(*st));
		printf("GL2-fTPM: failed to publish DT nodes\n");
		return -1;
	}

	bool use_ptmon = false;
	u32 eff_mode = GL2_PT_MODE_OFF;
	const char *mode_desc = NULL;
	const char *fallback_desc = NULL;
	const char *rv_desc = NULL;
	size_t blob_size = 0;

#ifdef GL2_PTMON
	memset(&gl2_pt_loader_probe_log, 0, sizeof(gl2_pt_loader_probe_log));
	if (aura_ptmon_cmdline_invalid())
		printf("GL2-PTMon: unknown aura-ptmon command-line value, treating as off\n");

	enum aura_ptmon_mode req_mode = aura_ptmon_mode();
	bool ptmon_req = (req_mode != AURA_PTMON_OFF);
	if (req_mode == AURA_PTMON_REGS)
		mode_desc = "aura:gl2-ptmon-mode:regs";
	else if (req_mode == AURA_PTMON_FULL)
		mode_desc = "aura:gl2-ptmon-mode:full";

	size_t ptmon_len = (size_t)(gl2_ptmon_blob_end - gl2_ptmon_blob_start);
	/*
	 * Resets must come back into this image and nowhere else. Either earlier
	 * boot stages locked every core's reset vector, or the monitor seals the
	 * registers itself. Only full mode can: the seal is a page-table rule.
	 */
	bool rv_ok = gl2_pt_check_reset_vectors(req_mode);
	enum gl2_ptmon_blob_choice choice = gl2_ptmon_stage_and_verify(
		ptmon_req,
		rv_ok,
		base + GL2_FTPM_CODE_OFF, GL2_FTPM_CODE_SIZE,
		gl2_ptmon_blob_start, ptmon_len,
		gl2_ptmon_blob_sha256, GL2_PTMON_BLOB_SIZE, NULL);

	if (choice == GL2_PTMON_BLOB_PTMON) {
		struct gl2_pt_state *pt = (struct gl2_pt_state *)(base + GL2_PT_STATE_OFF);
		struct gl2_pt_diag_view *diag =
			(struct gl2_pt_diag_view *)(base + GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF);
		struct gl2_pt_dma_inv_view *inv_view =
			(struct gl2_pt_dma_inv_view *)(base + GL2_FTPM_RO_OFF +
						       GL2_PT_DMA_INV_RO_OFF);
		struct gl2_pt_dma_leaf_view *leaf_view =
			(struct gl2_pt_dma_leaf_view *)(base + GL2_FTPM_RO_OFF +
							GL2_PT_DMA_LEAF_RO_OFF);
		u64 tramp_pa = ALIGN_DOWN((u64)(uintptr_t)gl2_ptmon_reset_trampoline,
					  GL2_PT_PAGE_SIZE);

		if (gl2_pt_loader_init(pt, diag, inv_view, leaf_view, phys, hmac_mmio_pa,
				       fdt, fdt_bufsize, tramp_pa, req_mode)) {
			if (hmac_mmio_pa && req_mode == AURA_PTMON_FULL)
				st->hw_root_flags |= GL2_FTPM_HW_FLAG_HMAC_ISOLATED;
			/* Verified bytes are already staged in CODE; no second copy. */
			blob_size = GL2_PTMON_BLOB_SIZE;
			use_ptmon = true;
			eff_mode = (req_mode == AURA_PTMON_FULL) ?
				   GL2_PT_MODE_FULL : GL2_PT_MODE_REGS;
			/* A verifier can tell this from a boot with hardware-locked vectors. */
			if (gl2_pt_loader_seal_reset_vectors)
				rv_desc = "aura:gl2-ptmon-reset-vector:sealed";
		} else {
			gl2_ptmon_wipe_code(base + GL2_FTPM_CODE_OFF, GL2_FTPM_CODE_SIZE);
			switch (gl2_pt_serr_decide(gl2_pt_loader_probe_log.serr_latched,
						   gl2_pt_loader_probe_log.serr_isr,
						   aura_trial_enabled())) {
			case GL2_PT_SERR_FALLBACK_FTPM:
				if (gl2_pt_serr_should_unmask(
					    GL2_PT_SERR_FALLBACK_FTPM,
					    gl2_pt_loader_probe_log.serr_saved_a)) {
					msr(DAIF, mrs(DAIF) & ~GL2_PT_DAIF_A);
					sysop("isb");
				}
				printf("GL2-PTMon: SError latched during DMA probe at 0x%lx "
				       "(ISR_EL1=0x%lx, A=0); none pending, falling back to fTPM-only\n",
				       (unsigned long)gl2_pt_loader_probe_log.serr_pa,
				       (unsigned long)gl2_pt_loader_probe_log.serr_isr);
				fallback_desc = "aura:gl2-ptmon-fallback:dma-serror";
				break;
			case GL2_PT_SERR_REBOOT_TRIAL:
				printf("GL2-PTMon: WARNING: SError still pending after DMA probe "
				       "at 0x%lx (ISR_EL1=0x%lx); trial boot, rebooting to "
				       "configured image\n",
				       (unsigned long)gl2_pt_loader_probe_log.serr_pa,
				       (unsigned long)gl2_pt_loader_probe_log.serr_isr);
				flush_and_reboot();
			case GL2_PT_SERR_STOP_PROXY:
				fb_set_active(true);
				printf("GL2-PTMon: WARNING: SError still pending after DMA probe "
				       "at 0x%lx (ISR_EL1=0x%lx); refusing handoff\n",
				       (unsigned long)gl2_pt_loader_probe_log.serr_pa,
				       (unsigned long)gl2_pt_loader_probe_log.serr_isr);
				if (!secboot_unrequested_proxy_allowed())
					flush_and_reboot();
				proxy_fallback("pending SError after DMA probe");
				uartproxy_run(NULL);
				panic("pending SError after DMA probe\n");
			case GL2_PT_SERR_NONE:
			default:
				fallback_desc = "aura:gl2-ptmon-fallback:init";
				break;
			}
		}
	} else if (choice == GL2_PTMON_BLOB_FALLBACK_RVBAR) {
		fallback_desc = gl2_ptmon_fallback_event_desc(choice);
	} else if (choice == GL2_PTMON_BLOB_FALLBACK_HASH) {
		printf("GL2-PTMon: non-vital blob hash mismatch; using fTPM-only monitor\n");
		fallback_desc = gl2_ptmon_fallback_event_desc(choice);
	}
#endif

	if (!use_ptmon) {
		unsigned int dec_size = GL2_FTPM_CODE_SIZE;
		unsigned int src_len = (unsigned int)gz_size;

		if (tinf_gzip_uncompress(base + GL2_FTPM_CODE_OFF, &dec_size,
					 gl2_ftpm_blob_start, &src_len) != TINF_OK ||
		    dec_size == 0 || dec_size > GL2_FTPM_CODE_SIZE) {
			gl2_ftpm_abort_hw_lockout(true);
			p256_wipe(session_hmac, sizeof(session_hmac));
			for (int i = 0; i < 32; i++)
				((volatile u8 *)entropy)[i] = 0;
			printf("GL2-fTPM: failed to decompress resident blob\n");
			p256_wipe(st, sizeof(*st));
			return -1;
		}
		blob_size = dec_size;
	}

	/*
	 * Resolve the bound OS identity UUID before deriving st->hib_key so
	 * UID1-backed hibernation keys are domain-separated per OS install.
	 */
	u8 os_uuid[16] = { 0 };
#ifdef ESP_STAGE2
	const u8 *nv_raw = NULL;
	size_t nv_len = 0U;
	const struct sep_stage2_gl2_info *sinfo =
		sep_csr_stage2_gl2_info(&nv_raw, &nv_len);

	if (sinfo && sinfo->has_os_uuid)
		memcpy(os_uuid, sinfo->os_uuid, sizeof(os_uuid));
	else
		gl2_ftpm_resolve_fdt_os_uuid(fdt, os_uuid);
#else
	gl2_ftpm_resolve_fdt_os_uuid(fdt, os_uuid);
#endif
	memcpy(st->os_uuid, os_uuid, sizeof(st->os_uuid));
#ifdef GL2_PTMON
	if (use_ptmon) {
		struct gl2_pt_state *pt =
			(struct gl2_pt_state *)(base + GL2_PT_STATE_OFF);
		memcpy(pt->hib.os_uuid, st->os_uuid, sizeof(pt->hib.os_uuid));
	}
#endif

	/*
	 * Always disable hardware UID1 before OS handoff, and derive durable
	 * UID1-backed keys strictly when full GL2 isolation is active.
	 */
	(void)gl2_ftpm_probe_hw_uid1(st, eff_mode == GL2_PT_MODE_FULL);
	int key_rc = gl2_ftpm_seed_keys(st, ro, entropy,
					session_hmac, have_session_hmac,
					eff_mode, phys, fdt, kernel);
	p256_wipe(session_hmac, sizeof(session_hmac));
	for (int i = 0; i < 32; i++)
		((volatile u8 *)entropy)[i] = 0;
	if (key_rc) {
#ifdef ESP_STAGE2
		sep_csr_stage2_wipe_nv_blob();
#endif
		p256_wipe(st, sizeof(*st));
		printf("GL2-fTPM: could not initialize attestation key\n");
		return -1;
	}

#ifdef ESP_STAGE2
	{
		int nv_rc = gl2_ftpm_nv_try_load(st, eff_mode,
						 sinfo ? sinfo->xart_attached : false,
						 sinfo ? sinfo->xart_kind1_rev : 0ULL,
						 os_uuid,
						 sinfo ? sinfo->xart_refused : false,
						 nv_raw, nv_len);
		sep_csr_stage2_wipe_nv_blob();
		if (nv_rc > 0)
			printf("GL2-fTPM: loaded NV state (nv_seq=%lu sep_rev_floor=%lu)\n",
			       (unsigned long)st->nv_seq, (unsigned long)st->sep_rev_floor);
		else if (nv_rc < 0)
			printf("GL2-fTPM: rejected NV state (%d); starting empty at sep_rev_floor=%lu\n",
			       nv_rc, (unsigned long)st->sep_rev_floor);
#ifdef GL2_PTMON
		if (use_ptmon) {
			struct gl2_pt_state *pt =
				(struct gl2_pt_state *)(base + GL2_PT_STATE_OFF);
			pt->nv_seq_floor = st->nv_seq;
			pt->sep_rev_floor = st->sep_rev_floor;
			memcpy(pt->hib.os_uuid, st->os_uuid, sizeof(pt->hib.os_uuid));
		}
#endif
	}
#endif

	/* PCR 0: Aura resident GL2 monitor code + Aura build version */
	gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_CODE,
			     base + GL2_FTPM_CODE_OFF, blob_size,
			     use_ptmon ? "aura:gl2-ptmon-code" : "aura:gl2-ftpm-code");
	if (aura_version && aura_version[0])
		gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_VER,
				     aura_version, strlen(aura_version), "aura:version");
	if (mode_desc)
		gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_CODE,
				     mode_desc, strlen(mode_desc), mode_desc);
	if (rv_desc)
		gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_CODE,
				     rv_desc, strlen(rv_desc), rv_desc);
	if (fallback_desc)
		gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_CODE,
				     fallback_desc, strlen(fallback_desc), fallback_desc);

	/* PCR 1: Final packed FDT handed to next stage */
	gl2_ftpm_boot_extend(st, ro, 1, GL2_FTPM_EV_LINUX_FDT,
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
			/* All of it: an unmeasured tail could hold anything. */
			gl2_ftpm_boot_extend(st, ro, 4, GL2_FTPM_EV_KERNEL_IMG,
					     kp, (size_t)img_sz, "aura:next-stage-image");
		}
	}

	/* PCR 7 records this stage's policy, independently of earlier stages. */
#if defined(SECBOOT_AUDIT) || defined(SECBOOT_ENFORCE)
	const char *policy = secboot_enforcing() ? "secboot=enforce" : "secboot=audit";
#else
	const char *policy = "secboot=off";
#endif
	gl2_ftpm_boot_extend(st, ro, 7, GL2_FTPM_EV_SECBOOT, policy, strlen(policy), policy);

	/* PCR 8 & 9: /chosen bootargs and initrd (when booting Linux directly) */
	int chosen = fdt_path_offset(fdt, "/chosen");
	if (chosen >= 0) {
		int blen = 0;
		const char *bootargs = fdt_getprop(fdt, chosen, "bootargs", &blen);

		if (bootargs && blen > 0)
			gl2_ftpm_boot_extend(st, ro, 8, GL2_FTPM_EV_BOOTARGS,
					     bootargs, (size_t)blen, "aura:bootargs");

		u64 initrd_start = 0, initrd_end = 0;
		if (read_fdt_u64_prop(fdt, chosen, "linux,initrd-start", &initrd_start) &&
		    read_fdt_u64_prop(fdt, chosen, "linux,initrd-end", &initrd_end) &&
		    initrd_end > initrd_start) {
			gl2_ftpm_boot_extend(st, ro, 9, GL2_FTPM_EV_INITRD,
					     (const void *)(uintptr_t)initrd_start,
					     (size_t)(initrd_end - initrd_start),
					     "aura:initrd");
		}
	}

	gl2_ftpm_boot_log(ro);
	ro->attest_version = GL2_FTPM_ATTEST_VERSION;
	ro->attest_magic = GL2_FTPM_ATTEST_MAGIC;

	dc_cvac_range(base, GL2_FTPM_TOTAL_SIZE);
	dc_cvac_range(fdt, fdt_totalsize(fdt));
	sysop("dsb sy");
	ic_ialluis();

	printf("GL2-fTPM: installed at 0x%lx (%u KiB, blob %zu B, mask 0x%x, %u events)\n",
	       phys, GL2_FTPM_TOTAL_SIZE >> 10, blob_size,
	       ro->boot_measured_mask, ro->event_count);
	return 0;
}
