/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Aura Stage 2 boot-time installer for the resident GL2 fTPM monitor.
 * Allocates a 336 KiB 16 KiB-aligned no-map carveout, copies the PIC GL2
 * monitor binary, seeds private keys in STATE, measures boot artifacts into
 * PCRs 0, 1, 4, 8, and 9, publishes /reserved-memory and /aura-gl2-ftpm in
 * the handoff FDT, and cleans caches before Linux takes over.
 */

#include "../build/build_cfg.h"

#include "gl2_ftpm_loader.h"
#include "gl2_ftpm_abi.h"
#include "gl2_ftpm_sha256.h"
#include "gl2_pt_core.h"

#include "adt.h"
#include "boot_options.h"
#include "cpu_regs.h"
#include "ctxr_exec.h"
#include "heapblock.h"
#include "memory.h"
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

static void gl2_ftpm_seed_keys(struct gl2_ftpm_state *st,
			       struct gl2_ftpm_ro_view *ro,
			       const u8 entropy[32],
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
	ftpm_sha256_update(&ctx, "Aurora/GL2-fTPM/MasterSeed/v1", 30);
	ftpm_sha256_update(&ctx, entropy, 32);
	ftpm_sha256_update(&ctx, vals, sizeof(vals));
	if (aura_version)
		ftpm_sha256_update(&ctx, aura_version, strlen(aura_version));
	ftpm_sha256_final(&ctx, master);

	/* Derive isolated private keys kept strictly in G:RW, N:-- STATE */
	ftpm_hmac_sha256(master, "AK", 2, st->ak);
	ftpm_hmac_sha256(master, "SK", 2, st->sk);
	ftpm_hmac_sha256(master, "DRBG", 4, st->drbg_key);

	/* Publish only a one-way public fingerprint of AK in RO_VIEW */
	static const char ak_dom[] = "Aurora/GL2-fTPM/AK-ID/v1";

	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, ak_dom, sizeof(ak_dom));
	ftpm_sha256_update(&ctx, st->ak, sizeof(st->ak));
	ftpm_sha256_final(&ctx, ro->ak_id);

	st->boot_epoch = vals[0];
	ro->boot_epoch = vals[0];

	for (i = 0; i < 32; i++)
		((volatile u8 *)master)[i] = 0;
	for (i = 0; i < 12; i++)
		((volatile u64 *)vals)[i] = 0;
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

	if (fdt_setprop_string(fdt, dnode, "compatible", "aurora,gl2-ftpm-v1") ||
	    fdt_setprop(fdt, dnode, "reg", reg, sizeof(reg)) ||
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

/*
 * Stub: dynamic frame-table and monitor-TTBR0 reservation for the GL2
 * page-table monitor.
 *
 * The frame table holds one 8-byte record per 16 KiB physical RAM frame
 * (0.0488% of RAM: 4 MiB on 8 GB, 64 MiB on 128 GB, 256 MiB on 512 GB).
 * Because it is pure monitor data (SPRR slot 1: G:RW, N:--) and too large for
 * the CTXR executable window on M4/M5, it must be reserved as a second no-map
 * carveout in regular RAM outside the CTXR exec window, together with a tiny
 * monitor-owned TTBR0 table tree (~64 KiB for 128 GiB RAM using 32 MiB L2
 * blocks with nG=1, SPRR slot 1 G:RW N:--) so the monitor never relies on
 * kernel-controlled translations:
 *   1. Reserve ft_bytes = gl2_pt_frame_table_bytes(ram_size) + mon_ttbr0_size,
 *      16 KiB aligned, clear of kernel/initrd/FDT and CTXR exec window.
 *   2. Build mon_ttbr0 mapping [ram_base, +ram_size) and frame_table at fixed
 *      lower-half VAs (mon_phys_va_base, mon_ft_va_base) with nG=1, G:RW N:--.
 *   3. Zero the frame table and pre-mark monitor-owned frames (Region 0 CODE,
 *      STATE, RO_VIEW, STACKS — leaving MAILBOX ORDINARY — plus Region 1 frame
 *      table and mon_ttbr0 table pages) as GL2_PT_FRAME_MONITOR.
 *   4. Populate pt->boot (including mon_ttbr0_pa, mon_phys_va_base,
 *      mon_ft_va_base, mon_asid) and pt->mon_ttbr0/mon_tcr_clr/mon_tcr_set,
 *      and publish the hardware-neutral DT nodes described in
 *      src/gl2_ptmon_abi.md.
 *   5. Clean the frame table and mon_ttbr0 pages to PoC before handoff.
 *
 * Left as a stub until the OS driver maps the second carveout; leaving
 * frame_table_pa == 0 and mon_ttbr0 == 0 keeps GL2_PT_FEAT_READY == 0 and
 * leaves entry TTBR0 switching bypassed so existing fTPM calls are unaffected.
 */
static void gl2_pt_loader_init_stub(struct gl2_pt_state *pt,
				    struct gl2_pt_diag_view *diag,
				    u64 carveout_pa)
{
	u64 ram_base = cur_boot_args.phys_base;
	u64 ram_size = cur_boot_args.mem_size;

	pt->magic = GL2_PT_STATE_MAGIC;
	pt->active = 0;
	pt->layout_set = 0;
	pt->mode = GL2_PT_MODE_OFF;
	pt->mon_ttbr0 = 0;
	pt->mon_tcr_clr = GL2_MON_TCR_CLR;
	pt->mon_tcr_set = GL2_MON_TCR_SET;
	pt->tcr_mutable_mask = GL2_PT_TCR_MUTABLE_MASK;
	pt->sctlr_mutable_mask = GL2_PT_SCTLR_MUTABLE_MASK;
	pt->hcr_guest_must_set = GL2_PT_HCR_GUEST_MUST_SET;
	pt->hcr_guest_must_clr = GL2_PT_HCR_GUEST_MUST_CLR;
	pt->boot.ram_base = ram_base;
	pt->boot.ram_size = ram_size;
	pt->boot.carveout_pa = carveout_pa;
	pt->boot.carveout_size = GL2_FTPM_TOTAL_SIZE;
	pt->boot.frame_table_pa = 0;
	pt->boot.frame_table_size = 0;
	pt->boot.frame_count = ram_size >> GL2_PT_PAGE_SHIFT;
	pt->boot.user_root_level = 0;
	pt->boot.kernel_root_level = 0;
	pt->boot.mon_ttbr0_pa = 0;
	pt->boot.mon_ttbr0_size = 0;
	pt->boot.mon_phys_va_base = 0;
	pt->boot.mon_ft_va_base = 0;
	pt->boot.mon_asid = 0xFFFFU;
	pt->boot.mode = GL2_PT_MODE_OFF;
	gl2_pt_diag_init(diag, GL2_PT_MODE_OFF);
}

#ifdef GL2_PTMON
extern void gl2_ptmon_reset_trampoline(u64 cpu_id, u64 host_sctlr) __attribute__((noreturn));

/*
 * Physical base of the active 336 KiB monitor carveout when page-table
 * monitoring is enabled at boot. Lives in .bss.smp_shared (mapped uncached
 * and typed GL2_PT_FRAME_MONITOR) so MMU-off reset paths can read it safely.
 */
static u64 gl2_ptmon_carveout_shared __attribute__((section(".bss.smp_shared")));

bool gl2_ptmon_is_enabled(void)
{
	return gl2_ptmon_carveout_shared != 0;
}

u64 gl2_ptmon_carveout_pa(void)
{
	return gl2_ptmon_carveout_shared;
}

/*
 * Locked-RVBAR reset-path entry for secondary CPU start and deep-sleep wake.
 * Waits in monitor-owned RAM for the armed kernel's GL2_PT_OP_SET_CPU_START
 * request, locks SPRR (EN|LOCK_CONFIG|LOCK_USER_PERM|LOCK_KERNEL_PERM), loads
 * mon_ttbr0 + kernel_root_pa, enables GXF, and enters gl2_ftpm_reset_entry
 * via the 16 KiB identity-mapped trampoline before any kernel instruction runs.
 */
void gl2_ptmon_reset_wait_and_enter(int cpu_id, bool is_wake)
{
	msr(DAIF, 0xf << 6);

	if (mmu_active())
		mmu_disable();

	u64 carveout_pa = gl2_ptmon_carveout_shared;
	if (!carveout_pa || cpu_id < 0 || cpu_id >= (int)GL2_PT_MAX_CPUS)
		reboot();

	volatile const struct gl2_pt_state *pt =
		(volatile const struct gl2_pt_state *)(uintptr_t)(carveout_pa + GL2_PT_STATE_OFF);

	for (;;) {
		sysop("dmb ld");
		u32 magic = pt->magic;
		u32 active = pt->active;
		u32 base_ok = pt->host_baseline_captured;
		u64 mon_va = pt->monitor_va_base;
		u8 req_ok = pt->cpus[cpu_id].start_req_valid;

		if (magic != GL2_PT_STATE_MAGIC)
			reboot();
		if (is_wake && (!active || !base_ok || !mon_va || !req_ok))
			reboot();
		if (active && base_ok && mon_va && req_ok)
			break;
		sysop("wfe");
	}

	sysop("dmb ld");
	u64 mon_va = pt->monitor_va_base;
	u64 kroot = pt->kernel_root_pa | (u64)pt->host_ttbr1_cnp;
	u64 mon_ttbr0 = pt->mon_ttbr0;
	u64 mon_tcr = (pt->host_tcr_el1 & ~pt->mon_tcr_clr) | pt->mon_tcr_set;
	u64 mair = pt->host_mair_el1;
	u64 hcr = pt->host_hcr_el2;
	u64 hcrx = pt->host_hcrx_el2;
	u64 sctlr = pt->host_sctlr_el1;
	u64 sprr_el1 = pt->sprr_perm_el1;
	u64 sprr_el0 = pt->host_sprr_perm_el0;
	u64 sprr_umask0 = pt->host_sprr_umask0;

	if (!pt->kernel_root_pa || !mon_ttbr0)
		reboot();

	/* Install VHE host control + monitor TTBR0 + kernel TTBR1 before MMU on */
	asm volatile("msr vttbr_el2, xzr" ::: "memory");
	asm volatile("msr hcr_el2, %0\n\tisb" :: "r"(hcr) : "memory");
	if (((mrs(ID_AA64MMFR1_EL1) >> 40) & 0xFULL) != 0)
		asm volatile("msr s3_4_c1_c2_2, %0\n\tisb" :: "r"(hcrx) : "memory");

	asm volatile("msr mair_el1, %0" :: "r"(mair) : "memory");
	asm volatile("msr ttbr1_el1, %0" :: "r"(kroot) : "memory");
	asm volatile("msr ttbr0_el1, %0" :: "r"(mon_ttbr0) : "memory");
	asm volatile("msr tcr_el1, %0\n\tisb" :: "r"(mon_tcr) : "memory");

	/*
	 * Program SPRR_UMASK0 before locking SPRR_CONFIG_EL1 bit 4 (EL2 writes
	 * to SPRR_UMASK0 trap once LOCK_USER_PERM is set), then lock all SPRR bits.
	 */
	asm volatile("msr s3_6_c15_c3_0, %0" :: "r"(sprr_umask0) : "memory");
	asm volatile("msr s3_6_c15_c1_5, %0" :: "r"(sprr_el0) : "memory");
	asm volatile("msr s3_6_c15_c1_6, %0" :: "r"(sprr_el1) : "memory");
	asm volatile("msr s3_6_c15_c1_0, %0\n\tisb"
		     :: "r"((u64)GL2_SPRR_CONFIG_ALL_LOCK_MASK) : "memory");

	/*
	 * Point GXF_ENTER_EL1 at the one-shot reset entry, keeping GXF off
	 * until gl2_ptmon_reset_trampoline has enabled the MMU via SCTLR_EL1.
	 */
	u64 vbar = mon_va + GL2_FTPM_VECTORS_OFF;
	u64 abort_v = mon_va + GL2_FTPM_ABORT_OFF;
	u64 reset_v = mon_va + GL2_FTPM_RESET_OFF;

	asm volatile("msr s3_6_c15_c10_2, %0" :: "r"(vbar) : "memory");
	asm volatile("msr s3_6_c15_c8_2, %0"  :: "r"(abort_v) : "memory");
	asm volatile("msr s3_6_c15_c8_1, %0"  :: "r"(reset_v) : "memory");
	asm volatile("msr s3_6_c15_c1_2, xzr\n\tisb" ::: "memory");

	/* Clear any stale local TLB entries before enabling MMU */
	sysop("tlbi alle2");
	sysop("dsb nsh");
	sysop("isb");

	/* Turn MMU on in the 16 KiB identity-mapped trampoline, enable GXF, and GENTER */
	gl2_ptmon_reset_trampoline((u64)cpu_id, sctlr);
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

static void gl2_pt_mark_range_clamped(struct gl2_pt_state *pt, u64 pa, u64 size)
{
	if (!size || pa > UINT64_MAX - size)
		return;

	u64 start = ALIGN_DOWN(pa, GL2_PT_PAGE_SIZE);
	u64 end = ALIGN_UP(pa + size, GL2_PT_PAGE_SIZE);
	u64 ram_lo = pt->boot.ram_base;
	u64 ram_hi = ram_lo + pt->boot.ram_size;

	if (start < ram_lo)
		start = ram_lo;
	if (end > ram_hi)
		end = ram_hi;
	if (end > start)
		gl2_pt_mark_monitor_range(pt, start, end - start);
}

static int gl2_pt_publish_dt(void *fdt, int fdt_bufsize, u64 mon_pa,
			     u64 aux_pa, u64 aux_size, u32 mode)
{
	if (fdt_open_into(fdt, fdt, fdt_bufsize))
		return -1;

	int resv = fdt_path_offset(fdt, "/reserved-memory");
	if (resv < 0)
		return -1;

	char mon_name[64];
	snprintf(mon_name, sizeof(mon_name), "aura-gl2-ftpm@%lx", mon_pa);
	int mon_rnode = fdt_subnode_offset(fdt, resv, mon_name);
	if (mon_rnode < 0)
		return -1;

	u32 mon_ph = fdt_get_phandle(fdt, mon_rnode);
	if (!mon_ph || mon_ph == UINT32_MAX) {
		if (fdt_generate_phandle(fdt, &mon_ph) ||
		    fdt_setprop_u32(fdt, mon_rnode, "phandle", mon_ph))
			return -1;
	}

	bool regs_only = (mode == GL2_PT_MODE_REGS);
	char aux_name[64];
	snprintf(aux_name, sizeof(aux_name),
		 regs_only ? "aurora-gl2-ptmon-ttbr0@%lx" : "aurora-gl2-ptmon-ft@%lx",
		 aux_pa);
	int aux_rnode = fdt_subnode_offset(fdt, resv, aux_name);
	if (aux_rnode < 0)
		aux_rnode = fdt_add_subnode(fdt, resv, aux_name);
	if (aux_rnode < 0)
		return -1;

	u32 aux_ph = 0;
	fdt64_t aux_reg[2] = { cpu_to_fdt64(aux_pa), cpu_to_fdt64(aux_size) };
	if (fdt_generate_phandle(fdt, &aux_ph) ||
	    fdt_setprop_u32(fdt, aux_rnode, "phandle", aux_ph) ||
	    fdt_setprop(fdt, aux_rnode, "reg", aux_reg, sizeof(aux_reg)) ||
	    fdt_setprop_empty(fdt, aux_rnode, "no-map"))
		return -1;

	int fw = fdt_path_offset(fdt, "/firmware");
	if (fw < 0)
		fw = fdt_add_subnode(fdt, 0, "firmware");
	if (fw < 0)
		return -1;

	int pnode = fdt_subnode_offset(fdt, fw, "gl2-ptmon");
	if (pnode < 0)
		pnode = fdt_add_subnode(fdt, fw, "gl2-ptmon");
	if (pnode < 0)
		return -1;

	static const char full_mem_names[] = "monitor\0frame-table";
	static const char regs_mem_names[] = "monitor\0mon-ttbr0";
	fdt32_t mem_regs[2] = { cpu_to_fdt32(mon_ph), cpu_to_fdt32(aux_ph) };
	fdt32_t entry_offs[2] = {
		cpu_to_fdt32(GL2_FTPM_SETUP_OFF),
		cpu_to_fdt32(GL2_FTPM_ENTRY_OFF),
	};

	if (fdt_setprop_string(fdt, pnode, "compatible", "aurora,gl2-ptmon-v1") ||
	    fdt_setprop_string(fdt, pnode, "aurora,mode", regs_only ? "regs" : "full") ||
	    fdt_setprop(fdt, pnode, "memory-region", mem_regs, sizeof(mem_regs)) ||
	    fdt_setprop(fdt, pnode, "memory-region-names",
			regs_only ? regs_mem_names : full_mem_names,
			regs_only ? sizeof(regs_mem_names) : sizeof(full_mem_names)) ||
	    fdt_setprop_u32(fdt, pnode, "aurora,granule-size", GL2_PT_PAGE_SIZE) ||
	    (!regs_only &&
	     fdt_setprop_u32(fdt, pnode, "aurora,frame-record-size", sizeof(uint64_t))) ||
	    fdt_setprop(fdt, pnode, "aurora,entry-offsets", entry_offs, sizeof(entry_offs)) ||
	    fdt_setprop_u32(fdt, pnode, "aurora,max-cpus", GL2_PT_MAX_CPUS) ||
	    fdt_setprop_string(fdt, pnode, "status", "okay"))
		return -1;

	/*
	 * Remove kernel-writable start/wake addresses from the handoff FDT:
	 * with ptmon active (regs or full), secondary start and S2R wake go
	 * exclusively through GL2_PT_OP_SET_CPU_START.
	 */
	int cpus = fdt_path_offset(fdt, "/cpus");
	if (cpus >= 0) {
		int cnode;
		fdt_for_each_subnode(cnode, fdt, cpus) {
			const char *cname = fdt_get_name(fdt, cnode, NULL);
			if (!cname || strncmp(cname, "cpu@", 4) != 0)
				continue;
			fdt_delprop(fdt, cnode, "cpu-release-addr");
			if (fdt_setprop_string(fdt, cnode, "enable-method", "aurora,gl2-ptmon"))
				return -1;
		}
	}

	int chosen = fdt_path_offset(fdt, "/chosen");
	if (chosen >= 0) {
		fdt_delprop(fdt, chosen, "aurora,s2r-mailbox");
		if (fdt_setprop_string(fdt, chosen, "aurora,s2r-method", "aurora,gl2-ptmon"))
			return -1;
	}

	return fdt_pack(fdt) ? -1 : 0;
}

static void gl2_pt_loader_init(struct gl2_pt_state *pt,
			       struct gl2_pt_diag_view *diag,
			       u64 carveout_pa,
			       void *fdt, int fdt_bufsize, u64 tramp_pa)
{
	gl2_ptmon_carveout_shared = 0;

	enum aura_ptmon_mode req_mode = aura_ptmon_mode();
	if (req_mode == AURA_PTMON_OFF) {
		gl2_pt_loader_init_stub(pt, diag, carveout_pa);
		return;
	}

	bool regs_only = (req_mode == AURA_PTMON_REGS);
	u32 abi_mode = regs_only ? GL2_PT_MODE_REGS : GL2_PT_MODE_FULL;

	/* Hardware-property gate (no chip-name list): require locked RVBAR on every CPU */
	if (!smp_all_rvbars_locked()) {
		printf("GL2-PTMon: refusing to enable monitor: "
		       "CPU RVBAR is not hardware-locked\n");
		gl2_pt_loader_init_stub(pt, diag, carveout_pa);
		return;
	}

	u64 dram_base = 0, dram_size = 0;
	gl2_pt_get_dram_bounds(&dram_base, &dram_size);

	u64 ft_size = regs_only ? 0ULL : gl2_pt_frame_table_bytes(dram_size);
	u64 mon_ttbr0_size = gl2_pt_mon_ttbr0_bytes(dram_base, dram_size, ft_size,
						    tramp_pa != 0);
	u64 total_size = ft_size + mon_ttbr0_size;

	if ((!regs_only && !ft_size) || !mon_ttbr0_size || total_size < ft_size) {
		printf("GL2-PTMon: invalid RAM/table geometry (base=0x%lx size=0x%lx)\n",
		       dram_base, dram_size);
		gl2_pt_loader_init_stub(pt, diag, carveout_pa);
		return;
	}

	/* Place frame table + mon_ttbr0 in regular RAM outside the CTXR exec window */
	u64 ctxr_base = 0, ctxr_size = 0;
	if (ctxr_exec_window(&ctxr_base, &ctxr_size)) {
		u64 ctxr_end = ALIGN_UP(ctxr_base + ctxr_size, GL2_PT_PAGE_SIZE);
		if (heapblock_high_water() < ctxr_end && !heapblock_raise_base(ctxr_end)) {
			printf("GL2-PTMon: cannot place monitor tables above CTXR exec window\n");
			gl2_pt_loader_init_stub(pt, diag, carveout_pa);
			return;
		}
	}

	u64 alloc_start = ALIGN_UP(heapblock_high_water(), GL2_PT_PAGE_SIZE);
	u64 usable_end = cur_boot_args.phys_base + cur_boot_args.mem_size;
	u64 hlim = heapblock_limit();
	if (hlim && hlim < usable_end)
		usable_end = hlim;
	if (alloc_start >= usable_end || total_size > usable_end - alloc_start) {
		printf("GL2-PTMon: insufficient RAM for monitor tables (%lu KiB)\n",
		       (unsigned long)(total_size >> 10));
		gl2_pt_loader_init_stub(pt, diag, carveout_pa);
		return;
	}

	u8 *region = heapblock_alloc_aligned(total_size, GL2_PT_PAGE_SIZE);
	u64 aux_pa = (u64)(uintptr_t)region;
	u64 ft_pa = regs_only ? 0ULL : aux_pa;
	u64 mon_ttbr0_pa = aux_pa + ft_size;

	if (!regs_only) {
		/* Zero frame table: all RAM frames start as GL2_PT_FRAME_ORDINARY */
		memset(region, 0, ft_size);
	}

	int rc = gl2_pt_build_mon_ttbr0(region + ft_size, mon_ttbr0_pa, mon_ttbr0_size,
					dram_base, dram_size, ft_pa, ft_size,
					GL2_PT_MON_PHYS_VA_BASE,
					regs_only ? 0ULL : GL2_PT_MON_FT_VA_BASE,
					tramp_pa);
	if (rc != GL2_PT_OK) {
		printf("GL2-PTMon: failed to build monitor TTBR0 tables (%d)\n", rc);
		gl2_pt_loader_init_stub(pt, diag, carveout_pa);
		return;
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

	if (gl2_pt_init_boot(pt, &boot) != GL2_PT_OK) {
		gl2_pt_loader_init_stub(pt, diag, carveout_pa);
		return;
	}

	if (!regs_only) {
		/* Temporarily point frame_table_va at identity-mapped ft_pa while marking frames */
		pt->frame_table_va = (uintptr_t)ft_pa;

		/* 1. Monitor 336 KiB carveout (CODE, STATE, RO_VIEW, STACKS; MAILBOX stays ORDINARY) */
		gl2_pt_mark_range_clamped(pt, carveout_pa + GL2_FTPM_CODE_OFF, GL2_FTPM_CODE_SIZE);
		gl2_pt_mark_range_clamped(pt, carveout_pa + GL2_FTPM_STATE_OFF, GL2_FTPM_STATE_SIZE);
		gl2_pt_mark_range_clamped(pt, carveout_pa + GL2_FTPM_RO_OFF, GL2_FTPM_RO_SIZE);
		gl2_pt_mark_range_clamped(pt, carveout_pa + GL2_FTPM_STACKS_OFF, GL2_FTPM_STACKS_SIZE);

		/* 2. Frame table + monitor-owned TTBR0 table pages */
		gl2_pt_mark_range_clamped(pt, ft_pa, total_size);

		/* 3. Bootloader resident image (vectors, reset code, .bss.smp_shared, spin_table, s2r_mailbox) */
		gl2_pt_mark_range_clamped(pt, (u64)(uintptr_t)_base,
					  (u64)(uintptr_t)_end - (u64)(uintptr_t)_base);

		/* 4. Locked-RVBAR relay page and relocated old vector page */
		u64 relay = smp_rvbar_relay();
		if (relay)
			gl2_pt_mark_range_clamped(pt, ALIGN_DOWN(relay, GL2_PT_PAGE_SIZE),
						  GL2_PT_PAGE_SIZE);
		if (relocated_from)
			gl2_pt_mark_range_clamped(pt, ALIGN_DOWN(relocated_from, GL2_PT_PAGE_SIZE),
						  GL2_PT_PAGE_SIZE);

		/* 5. Out-of-image secondary CPU stacks / spin-table block */
		u64 smp_blk = 0, smp_blk_sz = 0;
		if (smp_secondary_block(&smp_blk, &smp_blk_sz))
			gl2_pt_mark_range_clamped(pt, smp_blk, smp_blk_sz);
#ifdef SMP_HEAP_STACKS
		for (int i = 0; i < SECONDARY_STACKS; i++) {
			if (secondary_stacks[i])
				gl2_pt_mark_range_clamped(pt, (u64)(uintptr_t)secondary_stacks[i],
							  SECONDARY_STACK_SIZE);
		}
#endif

		/* Restore GL2 runtime monitor-TTBR0 virtual address for frame table */
		pt->frame_table_va = (uintptr_t)GL2_PT_MON_FT_VA_BASE;
	}

	pt->phys_map_va_base = (uintptr_t)GL2_PT_MON_PHYS_VA_BASE;
	gl2_pt_diag_init(diag, abi_mode);

	if (gl2_pt_publish_dt(fdt, fdt_bufsize, carveout_pa, aux_pa, total_size, abi_mode)) {
		printf("GL2-PTMon: failed to publish DT nodes; disabling monitor\n");
		gl2_pt_loader_init_stub(pt, diag, carveout_pa);
		return;
	}

	gl2_ptmon_carveout_shared = carveout_pa;
	dc_cvac_range(region, total_size);
	dc_cvac_range(&gl2_ptmon_carveout_shared, sizeof(gl2_ptmon_carveout_shared));
	sysop("dsb sy");
	/* Wake any secondary CPU already parked in smp_secondary_entry() WFE loop */
	sysop("sev");

	if (regs_only) {
		printf("GL2-PTMon: regs bring-up mode (no security guarantee; RAM 0x%lx +0x%lx, mon_ttbr0 0x%lx %lu KiB)\n",
		       dram_base, dram_size, mon_ttbr0_pa, (unsigned long)(mon_ttbr0_size >> 10));
	} else {
		printf("GL2-PTMon: full mode (RAM 0x%lx +0x%lx, FT 0x%lx %lu KiB, mon_ttbr0 0x%lx %lu KiB)\n",
		       dram_base, dram_size, ft_pa, (unsigned long)(ft_size >> 10),
		       mon_ttbr0_pa, (unsigned long)(mon_ttbr0_size >> 10));
	}
}
#endif /* GL2_PTMON */

int gl2_ftpm_install(void *fdt, int fdt_bufsize, const void *kernel)
{
	if (!cpu_supports_gl2_ftpm())
		return 0;

	size_t gz_size = (size_t)(gl2_ftpm_blob_end - gl2_ftpm_blob_start);
	if (gz_size == 0 || gz_size > GL2_FTPM_CODE_SIZE) {
		printf("GL2-fTPM: invalid compressed resident blob size %zu\n", gz_size);
		return -1;
	}

	u8 *base = NULL;
	u64 phys = 0;
	u64 ctxr_base = 0, ctxr_size = 0;
	u8 entropy[32];

	if (gl2_ftpm_take_boot_entropy(fdt, entropy)) {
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
			    kstart + img_sz > phys) {
				printf("GL2-fTPM: next stage [0x%lx, +0x%lx) reaches the carveout at 0x%lx\n",
				       kstart, img_sz, phys);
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
	unsigned int dec_size = GL2_FTPM_CODE_SIZE;
	unsigned int src_len = (unsigned int)gz_size;
	if (tinf_gzip_uncompress(base + GL2_FTPM_CODE_OFF, &dec_size,
				 gl2_ftpm_blob_start, &src_len) != TINF_OK ||
	    dec_size == 0 || dec_size > GL2_FTPM_CODE_SIZE) {
		printf("GL2-fTPM: failed to decompress resident blob\n");
		for (int i = 0; i < 32; i++)
			((volatile u8 *)entropy)[i] = 0;
		return -1;
	}
	size_t blob_size = dec_size;

	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro = (struct gl2_ftpm_ro_view *)(base + GL2_FTPM_RO_OFF);
	struct gl2_pt_state *pt = (struct gl2_pt_state *)(base + GL2_PT_STATE_OFF);
	struct gl2_pt_diag_view *diag =
		(struct gl2_pt_diag_view *)(base + GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF);

	st->magic = GL2_FTPM_STATE_MAGIC;
	ro->magic = GL2_FTPM_RO_MAGIC;
	ro->version = GL2_FTPM_ABI_VERSION;
	ro->pcr_count = GL2_FTPM_PCR_COUNT;

	gl2_ftpm_seed_keys(st, ro, entropy, phys, fdt, kernel);
	for (int i = 0; i < 32; i++)
		((volatile u8 *)entropy)[i] = 0;

	if (gl2_ftpm_add_dt_nodes(fdt, fdt_bufsize, phys)) {
		printf("GL2-fTPM: failed to publish DT nodes\n");
		return -1;
	}

#ifdef GL2_PTMON
	gl2_pt_loader_init(pt, diag, phys, fdt, fdt_bufsize,
			   ALIGN_DOWN((u64)(uintptr_t)gl2_ptmon_reset_trampoline,
				      GL2_PT_PAGE_SIZE));
#else
	gl2_pt_loader_init_stub(pt, diag, phys);
#endif

	/* PCR 0: Aura resident GL2 fTPM code + Aura build version */
	gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_CODE,
			     base + GL2_FTPM_CODE_OFF, blob_size, "aura:gl2-ftpm-code");
	if (aura_version && aura_version[0])
		gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_VER,
				     aura_version, strlen(aura_version), "aura:version");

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

	dc_cvac_range(base, GL2_FTPM_TOTAL_SIZE);
	dc_cvac_range(fdt, fdt_totalsize(fdt));
	sysop("dsb sy");
	ic_ialluis();

	printf("GL2-fTPM: installed at 0x%lx (%u KiB, blob %zu B, mask 0x%x, %u events)\n",
	       phys, GL2_FTPM_TOTAL_SIZE >> 10, blob_size,
	       ro->boot_measured_mask, ro->event_count);
	return 0;
}
