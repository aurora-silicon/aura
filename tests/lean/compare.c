/* SPDX-License-Identifier: GPL-2.0-only */
/* Read Vectors.lean output and exercise the actual static monitor helpers. */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

#include "gl2_pt_core.c"

/* Only the SPRR constants and the pure sanitizer need Linux definitions. */
typedef uint64_t u64;
#define CONFIG_ARM64_APPLE_SPRR 1
#define _AC(x, suffix) x##suffix
#define read_sysreg_s(reg) 0
#include "apple_sprr.h"

static unsigned int row;

static void expect(const char *field, uint64_t actual)
{
	uint64_t expected;

	if (scanf("%" SCNu64, &expected) != 1) {
		fprintf(stderr, "Missing %s on vector %u\n", field, row);
		exit(1);
	}
	if (expected != actual) {
		fprintf(stderr, "Vector %u, %s: Lean %#" PRIx64 ", C %#" PRIx64 "\n",
			row, field, expected, actual);
		exit(1);
	}
}

#define CHECK(expr) expect(#expr, (expr))

static struct gl2_pt_state pt;

static bool admits(const struct gl2_pt_leaf_perm *perm, uint32_t type)
{
	uint64_t frame = gl2_fr_make(type, 0, 0, false, 0, 0, 0);

	pt.frame_table_va = (uintptr_t)&frame;
	int rc = gl2_pt_acquire_single_leaf_frame(&pt, 0, perm, GL2_PT_ROOT_KERNEL,
						  false, 0, NULL);
	pt.frame_table_va = 0;
	if (rc != GL2_PT_OK && rc != GL2_PT_ERR_ACCES) {
		fprintf(stderr, "Unexpected admission status %d on vector %u\n", rc, row);
		exit(1);
	}
	return rc == GL2_PT_OK;
}

/* Keep a live three-frame fixture across all T rows. */
static void exchange(uint64_t index, uint64_t pte)
{
	static uint64_t ram[3 * GL2_PT_ENTRIES_PER_PAGE], frames[3];
	static struct gl2_pt_state trace;
	uint64_t hits = gl2_pt_host_wref_reuse_hits;
	uint64_t old;

	if (!trace.active) {
		trace.mode = GL2_PT_MODE_FULL;
		trace.boot.ram_size = sizeof(ram);
		trace.phys_map_va_base = (uintptr_t)ram;
		trace.frame_table_va = (uintptr_t)frames;
		trace.sprr_perm_el1 = APPLE_SPRR_KERNEL;
		frames[0] = gl2_fr_make(GL2_PT_FRAME_PT, 3, GL2_PT_ROOT_KERNEL, false, 0, 0, 0);
		trace.active = 1;
	}
	if (gl2_pt_xchg_entry(&trace, 0, 0, index, pte, 3, &old) != GL2_PT_OK ||
	    ram[index] != pte) {
		fprintf(stderr, "Unexpected exchange failure on vector %u\n", row);
		exit(1);
	}
	CHECK(old);
	CHECK(gl2_fr_ref_cnt(frames[1]));
	CHECK(gl2_fr_ref_cnt(frames[2]));
	CHECK(gl2_pt_host_wref_reuse_hits - hits);
}

static uint64_t input(void)
{
	uint64_t n;

	if (scanf("%" SCNu64, &n) != 1) {
		fprintf(stderr, "Missing input on vector %u\n", row);
		exit(1);
	}
	return n;
}

/* One unlocked 16 KiB frame. Exercise the last word of the zero check. */
static void retype(uint64_t frame, uint64_t target)
{
	static uint64_t page[GL2_PT_ENTRIES_PER_PAGE];
	static struct gl2_pt_state state;
	uint64_t level = input(), flags = input();
	uint64_t nonzero = input(), sart = input(), gpu = input();
	const uint64_t pa = GL2_PT_PAGE_SIZE;

	state.magic = GL2_PT_STATE_MAGIC;
	state.active = 1;
	state.mode = GL2_PT_MODE_FULL;
	state.boot.ram_base = pa;
	state.boot.ram_size = sizeof(page);
	state.boot.user_root_level = 1;
	state.boot.kernel_root_level = 2;
	state.phys_map_va_base = (uintptr_t)page;
	state.frame_table_va = (uintptr_t)&frame;
	page[GL2_PT_ENTRIES_PER_PAGE - 1] = nonzero;
	state.dma.sart_pin_count = sart;
	state.dma.sart_pins[0].flags = sart ? GL2_SART_PIN_ACTIVE : 0;
	state.dma.sart_pins[0].pa_start = pa;
	state.dma.sart_pins[0].size = sizeof(page);
	state.dma.uat.fw_mem_count = gpu;
	state.dma.uat.fw_mem[0].pa_base = pa;
	state.dma.uat.fw_mem[0].size = sizeof(page);

	CHECK(-gl2_pt_retype(&state, 0, pa, target, level, flags));
	CHECK(frame);
	CHECK(state.cpus[0].held_lock_count);
	state.frame_table_va = 0;
}

/*
 * PFNs 1 -> 2 -> 3 -> {4,5} are a four-level kernel tree. Two leaves per
 * L3 table point to PFNs 6 and 7. PFN 8 stores the frame table itself.
 * No monitor window or devices are mapped in this synthetic RAM.
 */
static void adopt(uint64_t busy, uint64_t pin)
{
	static _Alignas(GL2_PT_PAGE_SIZE) uint64_t ram[9][GL2_PT_ENTRIES_PER_PAGE];
	static struct gl2_pt_state state;
	uint64_t *frames = ram[8];
	uint64_t late = input();
	struct gl2_pt_boot_info boot = {
		.mode = GL2_PT_MODE_FULL,
		.ram_size = sizeof(ram),
		.frame_count = 9,
		.frame_table_pa = 8 * GL2_PT_PAGE_SIZE,
		.frame_table_size = sizeof(ram[8]),
		.mon_phys_va_base = (uintptr_t)ram,
		.mon_ft_va_base = (uintptr_t)frames,
	};
	uint64_t flags = GL2_PT_ADOPT_KERNEL | (pin ? GL2_PT_ADOPT_PIN_ROOT : 0);

	if (busy > 5 || gl2_pt_init_boot(&state, &boot) != GL2_PT_OK ||
	    gl2_pt_set_layout(&state, 0, APPLE_SPRR_KERNEL) != GL2_PT_OK) {
		fprintf(stderr, "Invalid ADOPT fixture on vector %u\n", row);
		exit(1);
	}
	gl2_pt_register_cpu(&state, 0);
	for (unsigned int i = 0; i < 9; i++)
		frames[i] = 0;
	frames[8] = GL2_PT_FRAME_MONITOR;
	if (busy)
		frames[busy] = 1ULL << GL2_FR_REF_SHIFT;
	for (unsigned int i = 1; i <= 3; i++)
		ram[i][0] = (i + 1) * GL2_PT_PAGE_SIZE | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	ram[3][1] = 5 * GL2_PT_PAGE_SIZE | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	for (unsigned int i = 0; i < 4; i++)
		ram[4 + i / 2][i % 2] = input();
	for (unsigned int i = 0; i < GL2_PT_ENTRIES_PER_PAGE; i++)
		ram[6][i] = ram[7][i] = 0xd503201fd503201fULL; /* two AArch64 NOPs */

	/* Exercise the final refusal path after every leaf has been acquired. */
	if (late)
		state.dma.pd_psreg_count = GL2_PT_MAX_DMA_PD_REGS + 1;
	CHECK(-gl2_pt_activate_and_adopt(&state, 0, GL2_PT_PAGE_SIZE, flags, 0));
	CHECK(state.active);
	CHECK(state.kernel_root_pa);
	CHECK(state.cpus[0].adopt_in_progress);
	for (unsigned int i = 1; i <= 7; i++)
		CHECK(frames[i]);
	if (frames[0] || frames[8] != GL2_PT_FRAME_MONITOR) {
		fprintf(stderr, "Unrelated frame changed on vector %u\n", row);
		exit(1);
	}
}

#include "ordering.h"

/* The two HCR gates share the same armed CPU, captured host baseline
 * and active Stage-2 root. The callbacks never issue hardware operations. */
struct hcr_fixture {
	struct gl2_pt_state state;
	struct gl2_pt_at_req req;
	uint64_t frame;
	uint64_t last;
	unsigned int writes, translations;
};

static void hcr_write(uint64_t hcr, void *opaque)
{
	struct hcr_fixture *f = opaque;

	f->writes++;
	f->last = hcr;
}

static uint64_t hcr_at(const struct gl2_pt_at_req *req, void *opaque)
{
	struct hcr_fixture *f = opaque;

	f->translations++;
	return req->hcr_el2;
}

static bool hcr_allowed(uint64_t hcr, bool at)
{
	static const struct gl2_pt_host_ops ops = { .write_hcr = hcr_write, .at_exec = hcr_at };
	static struct hcr_fixture f;
	struct gl2_pt_state *s = &f.state;
	struct gl2_pt_cpu_state *cpu = &s->cpus[0];

	if (!s->active) {
		s->mode = GL2_PT_MODE_FULL;
		s->active = s->host_baseline_captured = 1;
		s->boot.ram_size = sizeof(f.req);
		s->phys_map_va_base = (uintptr_t)&f.req;
		s->frame_table_va = (uintptr_t)&f.frame;
		s->host_ops = &ops;
		s->host_opaque = &f;
		s->host_hcr_el2 = GL2_HCR_E2H | GL2_HCR_TGE;
		s->guest_vbar_el1[0] = 0xffff800000002000ULL;
		cpu->host_vbar_el1 = 0xffff800000004000ULL;
		cpu->cpu_state = GL2_PT_CPU_ARMED;
		cpu->active_s2_root_pa = GL2_PT_PAGE_SIZE;
		gl2_pt_init_policy_masks(s);
	}
	f.writes = f.translations = 0;
	f.req.hcr_el2 = hcr;
	uint64_t par;
	int64_t rc = at ? gl2_pt_at_exec(s, 0, 0, 0, &par) : gl2_pt_set_hcr(s, 0, hcr);
	bool ok = rc == GL2_PT_OK;

	if ((!ok && rc != GL2_PT_ERR_ACCES) ||
	    f.writes != (!at && ok) || f.translations != (at && ok) ||
	    (ok && (at ? par : f.last) != hcr))
		goto fail;
	if (at)
		return ok;

	/* SET_HCR admits the exact host even though it is not a guest. */
	bool guest = gl2_pt_hcr_guest_valid(s, hcr);

	if (ok != (guest || hcr == s->host_hcr_el2) || cpu->in_guest_ctx != guest)
		goto fail;
	if (gl2_pt_set_hcr(s, 0, s->host_hcr_el2) != GL2_PT_OK ||
	    f.writes != (unsigned int)ok + 1 || f.last != s->host_hcr_el2 ||
	    cpu->in_guest_ctx || cpu->guest_vbar_active)
		goto fail;
	return guest;
fail:
	fprintf(stderr, "Unexpected HCR dispatch on vector %u (%#" PRIx64 ", AT=%d)\n",
		row, hcr, at);
	exit(1);
}

int main(void)
{
	char tag;
	uint64_t a, b;

	pt.boot.ram_size = 0x8000;
	while (scanf(" %c", &tag) == 1) {
		row++;
		if (tag == 'K') {
			CHECK(APPLE_SPRR_KERNEL);
			CHECK(APPLE_SPRR_USER_RW);
			CHECK(APPLE_SPRR_USER_RX);
			CHECK(APPLE_SPRR_JIT_UMASK);
			continue;
		}
		if (scanf("%" SCNu64 " %" SCNu64, &a, &b) != 2)
			return 1;
		switch (tag) {
		case 'H':
			CHECK(hcr_allowed(a, false));
			CHECK(hcr_allowed(b, false));
			CHECK(hcr_allowed(a, true));
			CHECK(hcr_allowed(b, true));
			break;
		case 'U':
			switch_root(a, b);
			break;
		case 'D':
			release_locked(a, b);
			break;
		case 'P':
		case 'E':
			promote(tag == 'E', a, b);
			break;
		case 'M':
			race(a, b);
			break;
		case 'Y':
			retype(a, b);
			break;
		case 'A':
			adopt(a, b);
			break;
		case 'R':
			pt.sprr_perm_el1 = a;
			CHECK(gl2_pt_sprr_el0_valid(&pt, b));
			CHECK(apple_sprr_sanitize_user(b));
			break;
		case 'L': {
			pt.sprr_perm_el1 = a;
			struct gl2_pt_leaf_perm p = gl2_pt_decode_leaf_perm(&pt, b);

			CHECK(gl2_pt_sprr_slot(b));
			CHECK(p.k_rwx);
			CHECK(p.g_rwx);
			CHECK(p.user_slot);
			CHECK(p.dbm);
			CHECK(p.writable);
			CHECK(p.k_exec);
			CHECK(admits(&p, GL2_PT_FRAME_PT));
			CHECK(admits(&p, GL2_PT_FRAME_KERNEL_EXEC));
			break;
		}
		case 'W':
			pt.sprr_perm_el1 = APPLE_SPRR_KERNEL;
			CHECK(gl2_pt_can_reuse_l3_wref(&pt, GL2_PT_FRAME_PT, 3, a, b));
			break;
		case 'T':
			exchange(a, b);
			break;
		case 'F':
			CHECK(gl2_fr_ref_max(gl2_fr_type(a)));
			CHECK(gl2_fr_ref_cnt(a));
			CHECK(gl2_fr_with_ref_cnt(a, b));
			break;
		default:
			fprintf(stderr, "Unknown tag %c on vector %u\n", tag, row);
			return 1;
		}
	}
	if (ferror(stdin) || row != 9459) {
		fprintf(stderr, "Incomplete input, read %u vectors\n", row);
		return 1;
	}
	printf("PASS: %u Lean vectors matched Aura and Linux\n", row);
	return 0;
}
