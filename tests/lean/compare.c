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
	if (ferror(stdin) || row != 2677) {
		fprintf(stderr, "Incomplete input, read %u vectors\n", row);
		return 1;
	}
	printf("PASS: %u Lean vectors matched Aura and Linux\n", row);
	return 0;
}
