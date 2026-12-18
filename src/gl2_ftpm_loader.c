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
#include "gl2_ftpm_ak.h"
#include "gl2_ftpm_log.h"
#include "secboot.h"
#ifdef GL2_PTMON
#include "boot_options.h"
#include "gl2_pt_core.h"
#include "gl2_pt_dt.h"
#include "gl2_ptmon_select.h"
#include "../build/gl2_ptmon_blob_hash.h"
#include "../build/gl2_ptmon_dma_blob_hash.h"
#endif

#include "adt.h"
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
#ifdef GL2_PTMON
extern const u8 gl2_ptmon_blob_start[];
extern const u8 gl2_ptmon_blob_end[];
extern const u8 gl2_ptmon_dma_blob_start[];
extern const u8 gl2_ptmon_dma_blob_end[];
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

static int gl2_ftpm_seed_keys(struct gl2_ftpm_state *st,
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
	ftpm_hmac_sha256(master, "SK", 2, st->sk);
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
			     u64 aux_pa, u64 aux_size, u32 mode, u64 usable_end)
{
	/*
	 * Aura's malloc panics on exhaustion. Borrow the unused heap tail
	 * after the page-aligned tables instead. gl2_pt_publish_dt_tx() and
	 * libfdt allocate nothing and retain no references to this buffer.
	 */
	u64 start = heapblock_high_water();
	if (fdt_bufsize <= 0 || start >= usable_end || (u64)fdt_bufsize > usable_end - start)
		return -1;

	void *scratch = heapblock_alloc(0);
	u64 dt_mpidrs[GL2_PT_MAX_CPUS];
	size_t n_dt_cpus = 0;
	int rc = gl2_pt_publish_dt_tx(fdt, scratch, fdt_bufsize, mon_pa,
				      aux_pa, aux_size, mode,
				      dt_mpidrs, GL2_PT_MAX_CPUS, &n_dt_cpus);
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

static int gl2_pt_add_dma_code_dt_node(void *fdt, int fdt_bufsize, u64 dma_code_pa)
{
	if (fdt_open_into(fdt, fdt, fdt_bufsize))
		return -1;

	int resv = fdt_path_offset(fdt, "/reserved-memory");
	if (resv < 0)
		return -1;

	char name[64];
	snprintf(name, sizeof(name), "aura-gl2-ptmon-dma@%lx", dma_code_pa);
	int rnode = fdt_subnode_offset(fdt, resv, name);
	if (rnode < 0)
		rnode = fdt_add_subnode(fdt, resv, name);
	if (rnode < 0)
		return -1;

	fdt64_t reg[2] = { cpu_to_fdt64(dma_code_pa), cpu_to_fdt64(GL2_PT_DMA_CODE_SIZE) };
	if (fdt_setprop(fdt, rnode, "reg", reg, sizeof(reg)) ||
	    fdt_setprop_empty(fdt, rnode, "no-map") ||
	    fdt_pack(fdt))
		return -1;
	return 0;
}

static bool gl2_pt_loader_init(struct gl2_pt_state *pt,
			       struct gl2_pt_diag_view *diag,
			       u64 carveout_pa,
			       void *fdt, int fdt_bufsize, u64 tramp_pa,
			       enum aura_ptmon_mode req_mode,
			       u64 *dma_code_pa_out, size_t *dma_blob_size_out)
{
	if (dma_code_pa_out)
		*dma_code_pa_out = 0;
	if (dma_blob_size_out)
		*dma_blob_size_out = 0;
	gl2_ptmon_carveout_shared = 0;
	gl2_ptmon_handoff_done = 0;
	gl2_ptmon_boot_reset_active = 0;
	gl2_ptmon_secondary_reset_active = 0;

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
	/* FULL mode adds 3 pages: 16 KiB DMA state + 16 KiB MMIO L2 + 16 KiB MMIO L3 */
	u64 dma_aux_size = regs_only ? 0ULL : (3ULL * GL2_PT_PAGE_SIZE);
	u64 total_size = ft_size + mon_ttbr0_size + dma_aux_size;

	if ((!regs_only && !ft_size) || !mon_ttbr0_size ||
	    total_size < ft_size || total_size < mon_ttbr0_size) {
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

	if (!regs_only) {
		/* Zero frame table: all RAM frames start as GL2_PT_FRAME_ORDINARY */
		memset(region, 0, ft_size);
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

	u64 dma_state_pa = 0ULL;
	u64 dma_mmio_l2_pa = 0ULL;
	u64 dma_mmio_l3_pa = 0ULL;
	u64 dma_code_pa = 0ULL;

	if (!regs_only) {
		/*
		 * Place the out-of-line 32 KiB G:RX DMA module inside CTXR_D right
		 * above the 336 KiB fTPM/PTMon carveout on CTXR Macs (or in aligned
		 * heap on M1..M3), SHA-256-verified before mapping into mon_ttbr0.
		 */
		size_t dma_len = (size_t)(gl2_ptmon_dma_blob_end - gl2_ptmon_dma_blob_start);
		if (dma_len == 0 || dma_len != GL2_PTMON_DMA_BLOB_SIZE ||
		    dma_len > GL2_PT_DMA_CODE_SIZE) {
			printf("GL2-PTMon: invalid DMA module size %zu\n", dma_len);
			goto fail;
		}
		if (has_ctxr_win && ctxr_size >= (64ULL * SZ_1M)) {
			dma_code_pa = carveout_pa + GL2_FTPM_TOTAL_SIZE;
		} else {
			u8 *dma_code_mem = heapblock_alloc_aligned(GL2_PT_DMA_CODE_SIZE,
								   GL2_PT_PAGE_SIZE);
			dma_code_pa = (u64)(uintptr_t)dma_code_mem;
		}

		u8 *dma_code_dst = (u8 *)(uintptr_t)dma_code_pa;
		u8 dma_digest[32];

		memset(dma_code_dst, 0, GL2_PT_DMA_CODE_SIZE);
		memcpy(dma_code_dst, gl2_ptmon_dma_blob_start, dma_len);
		ftpm_sha256_once(dma_code_dst, dma_len, dma_digest);
		if (memcmp(dma_digest, gl2_ptmon_dma_blob_sha256, 32) != 0) {
			memset(dma_code_dst, 0, GL2_PT_DMA_CODE_SIZE);
			printf("GL2-PTMon: DMA module hash mismatch\n");
			goto fail;
		}
		dc_cvac_range(dma_code_dst, GL2_PT_DMA_CODE_SIZE);

		u8 *dma_aux = region + ft_size + mon_ttbr0_size;

		memset(dma_aux, 0, dma_aux_size);
		dma_state_pa = aux_pa + ft_size + mon_ttbr0_size;
		dma_mmio_l2_pa = dma_state_pa + GL2_PT_PAGE_SIZE;
		dma_mmio_l3_pa = dma_mmio_l2_pa + GL2_PT_PAGE_SIZE;

		/* Wire monitor-private DMA MMIO window at GL2_PT_MON_MMIO_VA_BASE (L1[0x600]) */
		u64 *mon_l1 = (u64 *)(region + ft_size + GL2_PT_PAGE_SIZE);
		u64 *mmio_l2 = (u64 *)(dma_aux + GL2_PT_PAGE_SIZE);
		u64 *mmio_l3 = (u64 *)(dma_aux + 2ULL * GL2_PT_PAGE_SIZE);
		u32 mmio_l1_idx = (u32)((GL2_PT_MON_MMIO_VA_BASE >> 36) & 0x7FFULL);

		if (mon_l1[mmio_l1_idx] != 0ULL) {
			printf("GL2-PTMon: mon_ttbr0 L1 slot 0x%x busy\n", mmio_l1_idx);
			goto fail;
		}
		mon_l1[mmio_l1_idx] = (dma_mmio_l2_pa & GL2_PTE_OA_MASK) |
				      GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
		mmio_l2[0] = (dma_mmio_l3_pa & GL2_PTE_OA_MASK) |
			     GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;

		/* Map the 32 KiB DMA module in top 2 L3 slots (2046..2047) as SPRR slot 0 (G:RX, N:--) */
		for (u32 p = 0; p < (GL2_PT_DMA_CODE_SIZE >> GL2_PT_PAGE_SHIFT); p++) {
			u64 pg_pa = dma_code_pa + ((u64)p << GL2_PT_PAGE_SHIFT);

			mmio_l3[GL2_PT_DMA_CODE_L3_SLOT + p] =
				(pg_pa & GL2_PTE_OA_MASK) |
				GL2_PTE_NG | GL2_PTE_AF | GL2_PTE_SH_IS |
				GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
		}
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

	if (gl2_pt_init_boot(pt, &boot) != GL2_PT_OK)
		goto fail;

	if (!regs_only) {
		/* Temporarily point frame_table_va at identity-mapped ft_pa while marking frames */
		pt->frame_table_va = (uintptr_t)ft_pa;

		/* 1. Monitor 336 KiB carveout (CODE, STATE, RO_VIEW, STACKS; MAILBOX stays ORDINARY) */
		gl2_pt_mark_range_clamped(pt, carveout_pa + GL2_FTPM_CODE_OFF, GL2_FTPM_CODE_SIZE);
		gl2_pt_mark_range_clamped(pt, carveout_pa + GL2_FTPM_STATE_OFF, GL2_FTPM_STATE_SIZE);
		gl2_pt_mark_range_clamped(pt, carveout_pa + GL2_FTPM_RO_OFF, GL2_FTPM_RO_SIZE);
		gl2_pt_mark_range_clamped(pt, carveout_pa + GL2_FTPM_STACKS_OFF, GL2_FTPM_STACKS_SIZE);

		/* 2. Frame table + monitor-owned TTBR0 table pages + out-of-line DMA module */
		gl2_pt_mark_range_clamped(pt, ft_pa, total_size);
		gl2_pt_mark_range_clamped(pt, dma_code_pa, GL2_PT_DMA_CODE_SIZE);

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

		/* Restore GL2 runtime monitor-TTBR0 virtual addresses */
		pt->frame_table_va = (uintptr_t)GL2_PT_MON_FT_VA_BASE;
		pt->dma_state_va = (uintptr_t)(GL2_PT_MON_PHYS_VA_BASE +
					       (dma_state_pa - dram_base));
		pt->dma_code_va = (uintptr_t)GL2_PT_MON_DMA_CODE_VA_BASE;
		pt->dma_mmio_l3_pa = dma_mmio_l3_pa;
		pt->dma_mmio_va_base = GL2_PT_MON_MMIO_VA_BASE;
	}

	pt->phys_map_va_base = (uintptr_t)GL2_PT_MON_PHYS_VA_BASE;
	gl2_pt_diag_init(diag, abi_mode);

	if (gl2_pt_publish_dt(fdt, fdt_bufsize, carveout_pa, aux_pa, total_size, abi_mode,
			      usable_end)) {
		printf("GL2-PTMon: DT publish failed\n");
		goto fail;
	}
	if (!regs_only && gl2_pt_add_dma_code_dt_node(fdt, fdt_bufsize, dma_code_pa)) {
		printf("GL2-PTMon: DMA code DT publish failed\n");
		goto fail;
	}
	if (dma_code_pa_out)
		*dma_code_pa_out = dma_code_pa;
	if (dma_blob_size_out)
		*dma_blob_size_out = regs_only ? 0 : GL2_PTMON_DMA_BLOB_SIZE;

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
	memset(pt, 0, sizeof(*pt));
	memset(diag, 0, sizeof(*diag));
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
			u64 carveout_span = GL2_FTPM_TOTAL_SIZE;
#ifdef GL2_PTMON
			carveout_span += GL2_PT_DMA_CODE_SIZE;
#endif
			if (magic == ARM64_IMAGE_MAGIC &&
			    kstart < phys + carveout_span &&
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

	struct gl2_ftpm_state *st = (struct gl2_ftpm_state *)(base + GL2_FTPM_STATE_OFF);
	struct gl2_ftpm_ro_view *ro = (struct gl2_ftpm_ro_view *)(base + GL2_FTPM_RO_OFF);

	st->magic = GL2_FTPM_STATE_MAGIC;
	ro->magic = GL2_FTPM_RO_MAGIC;
	ro->version = GL2_FTPM_ABI_VERSION;
	ro->pcr_count = GL2_FTPM_PCR_COUNT;

	int key_rc = gl2_ftpm_seed_keys(st, ro, entropy, phys, fdt, kernel);
	for (int i = 0; i < 32; i++)
		((volatile u8 *)entropy)[i] = 0;

	if (key_rc) {
		p256_wipe(st, sizeof(*st));
		printf("GL2-fTPM: could not initialize attestation key\n");
		return -1;
	}

	if (gl2_ftpm_add_dt_nodes(fdt, fdt_bufsize, phys)) {
		p256_wipe(st, sizeof(*st));
		printf("GL2-fTPM: failed to publish DT nodes\n");
		return -1;
	}

	bool use_ptmon = false;
	const char *mode_desc = NULL;
	const char *fallback_desc = NULL;
	size_t blob_size = 0;
	u64 dma_code_pa = 0;
	size_t dma_blob_size = 0;

#ifdef GL2_PTMON
	if (aura_ptmon_cmdline_invalid())
		printf("GL2-PTMon: unknown aura-ptmon command-line value, treating as off\n");

	enum aura_ptmon_mode req_mode = aura_ptmon_mode();
	bool ptmon_req = (req_mode != AURA_PTMON_OFF);
	if (req_mode == AURA_PTMON_REGS)
		mode_desc = "aura:gl2-ptmon-mode:regs";
	else if (req_mode == AURA_PTMON_FULL)
		mode_desc = "aura:gl2-ptmon-mode:full";

	size_t ptmon_len = (size_t)(gl2_ptmon_blob_end - gl2_ptmon_blob_start);
	enum gl2_ptmon_blob_choice choice = gl2_ptmon_stage_and_verify(
		ptmon_req,
		ptmon_req && smp_all_rvbars_locked(),
		base + GL2_FTPM_CODE_OFF, GL2_FTPM_CODE_SIZE,
		gl2_ptmon_blob_start, ptmon_len,
		gl2_ptmon_blob_sha256, GL2_PTMON_BLOB_SIZE, NULL);

	if (choice == GL2_PTMON_BLOB_PTMON) {
		struct gl2_pt_state *pt = (struct gl2_pt_state *)(base + GL2_PT_STATE_OFF);
		struct gl2_pt_diag_view *diag =
			(struct gl2_pt_diag_view *)(base + GL2_FTPM_RO_OFF + GL2_PT_DIAG_RO_OFF);
		u64 tramp_pa = ALIGN_DOWN((u64)(uintptr_t)gl2_ptmon_reset_trampoline,
					  GL2_PT_PAGE_SIZE);

		if (gl2_pt_loader_init(pt, diag, phys, fdt, fdt_bufsize, tramp_pa, req_mode,
				       &dma_code_pa, &dma_blob_size)) {
			/* Verified bytes are already staged in CODE; no second copy. */
			blob_size = GL2_PTMON_BLOB_SIZE;
			use_ptmon = true;
		} else {
			gl2_ptmon_wipe_code(base + GL2_FTPM_CODE_OFF, GL2_FTPM_CODE_SIZE);
			fallback_desc = "aura:gl2-ptmon-fallback:init";
		}
	} else if (choice == GL2_PTMON_BLOB_FALLBACK_RVBAR) {
		printf("GL2-PTMon: refused (RVBAR unlocked); using fTPM-only monitor\n");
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
			printf("GL2-fTPM: failed to decompress resident blob\n");
			memset(st, 0, sizeof(*st));
			return -1;
		}
		blob_size = dec_size;
	}

	/* PCR 0: Aura resident GL2 monitor code + Aura build version */
	gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_CODE,
			     base + GL2_FTPM_CODE_OFF, blob_size,
			     use_ptmon ? "aura:gl2-ptmon-code" : "aura:gl2-ftpm-code");
	if (dma_code_pa && dma_blob_size)
		gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_CODE,
				     (const void *)(uintptr_t)dma_code_pa, dma_blob_size,
				     "aura:gl2-ptmon-dma-code");
	if (aura_version && aura_version[0])
		gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_VER,
				     aura_version, strlen(aura_version), "aura:version");
	if (mode_desc)
		gl2_ftpm_boot_extend(st, ro, 0, GL2_FTPM_EV_AURA_CODE,
				     mode_desc, strlen(mode_desc), mode_desc);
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
