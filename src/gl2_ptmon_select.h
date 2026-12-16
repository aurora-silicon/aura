/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PTMON_SELECT_H__
#define __GL2_PTMON_SELECT_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gl2_ftpm_abi.h"
#include "gl2_ftpm_sha256.h"

/*
 * Selection result for the dual-blob GL2 monitor loader:
 *   - Vital .rodata holds the fTPM-only monitor blob (identical to a build
 *     without GL2_PTMON).
 *   - Non-vital data past _file_vital_end holds the uncompressed page-table-
 *     capable monitor blob, authenticated by a 32-byte SHA-256 digest stored
 *     in vital .rodata.
 */
enum gl2_ptmon_blob_choice {
	GL2_PTMON_BLOB_FTPM_ONLY = 0,	   /* ptmon not requested: use vital fTPM-only blob */
	GL2_PTMON_BLOB_PTMON = 1,	   /* ptmon requested, RVBAR locked, SHA-256 verified */
	GL2_PTMON_BLOB_FALLBACK_RVBAR = 2, /* requested, but CPU RVBAR unlocked -> fTPM-only */
	GL2_PTMON_BLOB_FALLBACK_HASH = 3,  /* requested, but non-vital blob invalid -> fTPM-only */
};

/* Zero the CODE destination buffer via volatile writes so it is never elided. */
static inline void gl2_ptmon_wipe_code(uint8_t *code_buf, size_t code_cap)
{
	volatile uint8_t *p = (volatile uint8_t *)code_buf;

	for (size_t i = 0; i < code_cap; i++)
		p[i] = 0;
}

/*
 * Verify an already-copied buffer (e.g. inside the monitor CODE region)
 * against expected_len and expected_sha256 in constant time.
 */
static inline bool gl2_ptmon_verify_staged(const uint8_t *staged_buf,
					   size_t staged_len,
					   const uint8_t expected_sha256[32],
					   size_t expected_len,
					   uint8_t actual_sha256_out[32])
{
	if (!staged_buf || !expected_sha256 ||
	    expected_len == 0 || expected_len > GL2_FTPM_CODE_SIZE ||
	    staged_len != expected_len)
		return false;

	uint8_t digest[32];

	ftpm_sha256_once(staged_buf, staged_len, digest);
	if (actual_sha256_out) {
		for (size_t i = 0; i < 32; i++)
			actual_sha256_out[i] = digest[i];
	}

	uint8_t diff = 0;

	for (size_t i = 0; i < 32; i++)
		diff |= (uint8_t)(digest[i] ^ expected_sha256[i]);

	return diff == 0;
}

/*
 * Stage candidate non-vital ptmon bytes into the destination CODE buffer
 * first, then hash the staged copy in CODE so the verified digest covers the
 * exact bytes that will execute:
 *
 *   - When ptmon_requested is false, ptmon_src is never read, code_dst is
 *     untouched, and GL2_PTMON_BLOB_FTPM_ONLY is returned.
 *   - When rvbar_locked is false, ptmon_src is never read, code_dst is
 *     untouched, and GL2_PTMON_BLOB_FALLBACK_RVBAR is returned.
 *   - Otherwise checks 0 < ptmon_len == expected_len <= code_cap <=
 *     GL2_FTPM_CODE_SIZE, copies [ptmon_src, ptmon_src + ptmon_len) into
 *     code_dst (zeroing [ptmon_len, code_cap)), and verifies code_dst via
 *     gl2_ptmon_verify_staged().
 *   - On any size or digest mismatch, wipes the entire code_dst[0..code_cap)
 *     to zero before returning GL2_PTMON_BLOB_FALLBACK_HASH so no unverified
 *     bytes remain in CODE before fallback decompression.
 */
static inline enum gl2_ptmon_blob_choice
gl2_ptmon_stage_and_verify(bool ptmon_requested,
			   bool rvbar_locked,
			   uint8_t *code_dst,
			   size_t code_cap,
			   const uint8_t *ptmon_src,
			   size_t ptmon_len,
			   const uint8_t expected_sha256[32],
			   size_t expected_len,
			   uint8_t actual_sha256_out[32])
{
	if (!ptmon_requested)
		return GL2_PTMON_BLOB_FTPM_ONLY;

	if (!rvbar_locked)
		return GL2_PTMON_BLOB_FALLBACK_RVBAR;

	if (!code_dst || code_cap == 0 || code_cap > GL2_FTPM_CODE_SIZE ||
	    !ptmon_src || !expected_sha256 ||
	    expected_len == 0 || expected_len > code_cap ||
	    ptmon_len != expected_len) {
		if (code_dst && code_cap > 0)
			gl2_ptmon_wipe_code(code_dst, code_cap);
		return GL2_PTMON_BLOB_FALLBACK_HASH;
	}

	for (size_t i = 0; i < ptmon_len; i++)
		code_dst[i] = ptmon_src[i];
	for (size_t i = ptmon_len; i < code_cap; i++)
		code_dst[i] = 0;

	if (!gl2_ptmon_verify_staged(code_dst, ptmon_len, expected_sha256,
				     expected_len, actual_sha256_out)) {
		gl2_ptmon_wipe_code(code_dst, code_cap);
		return GL2_PTMON_BLOB_FALLBACK_HASH;
	}

	return GL2_PTMON_BLOB_PTMON;
}

static inline enum gl2_ptmon_blob_choice
gl2_ptmon_select_blob(bool ptmon_requested,
		      bool rvbar_locked,
		      const uint8_t *ptmon_blob,
		      size_t ptmon_len,
		      const uint8_t expected_sha256[32],
		      size_t expected_len,
		      uint8_t actual_sha256_out[32])
{
	if (!ptmon_requested)
		return GL2_PTMON_BLOB_FTPM_ONLY;

	if (!rvbar_locked)
		return GL2_PTMON_BLOB_FALLBACK_RVBAR;

	return gl2_ptmon_verify_staged(ptmon_blob, ptmon_len, expected_sha256,
				       expected_len, actual_sha256_out)
		       ? GL2_PTMON_BLOB_PTMON
		       : GL2_PTMON_BLOB_FALLBACK_HASH;
}

static inline const char *gl2_ptmon_fallback_event_desc(enum gl2_ptmon_blob_choice choice)
{
	switch (choice) {
	case GL2_PTMON_BLOB_FALLBACK_RVBAR:
		return "aura:gl2-ptmon-fallback:rvbar";
	case GL2_PTMON_BLOB_FALLBACK_HASH:
		return "aura:gl2-ptmon-fallback:hash";
	default:
		return NULL;
	}
}

/*
 * Hardware MPIDR (Aff3|Aff2|Aff1|Aff0, matching Linux MPIDR_HWID_BITMASK) to
 * dense logical CPU slot (0..max_cpus-1) mapping.
 *
 * Slot 0 is always the boot CPU's hardware MPIDR; slots 1..N-1 follow the exact
 * order of remaining enabled /cpus/cpu@* nodes in the handoff FDT, matching
 * Linux arch/arm64/kernel/smp.c::of_parse_and_init_cpus(). This decouples the
 * monitor's per-CPU slot index (used by GL2_PT_OP_SET_CPU_START and the reset
 * vector) from ADT cpu-id gaps (e.g. missing ADT cpu9 on J616s).
 */
#define GL2_PTMON_MPIDR_MASK		0xFF00FFFFFFULL
#define GL2_PTMON_MPIDR_INVALID		(~0ULL)

static inline size_t gl2_ptmon_cpu_map_build(uint64_t *slot_mpidr,
					     size_t max_cpus,
					     uint64_t boot_mpidr,
					     const uint64_t *fdt_mpidrs,
					     size_t fdt_count)
{
	if (!slot_mpidr || max_cpus == 0)
		return 0;

	for (size_t i = 0; i < max_cpus; i++)
		slot_mpidr[i] = GL2_PTMON_MPIDR_INVALID;

	uint64_t boot_hwid = boot_mpidr & GL2_PTMON_MPIDR_MASK;

	slot_mpidr[0] = boot_hwid;
	size_t count = 1;

	if (!fdt_mpidrs)
		return count;

	for (size_t i = 0; i < fdt_count; i++) {
		uint64_t hwid = fdt_mpidrs[i];

		if ((hwid & ~GL2_PTMON_MPIDR_MASK) != 0ULL)
			continue;
		if (hwid == boot_hwid)
			continue;

		bool dup = false;

		for (size_t j = 0; j < count; j++) {
			if (slot_mpidr[j] == hwid) {
				dup = true;
				break;
			}
		}
		if (dup)
			continue;
		if (count >= max_cpus)
			break;
		slot_mpidr[count++] = hwid;
	}

	return count;
}

static inline int gl2_ptmon_lookup_cpu_slot(const uint64_t *slot_mpidr,
					    size_t max_cpus,
					    uint64_t mpidr)
{
	if (!slot_mpidr)
		return -1;

	uint64_t hwid = mpidr & GL2_PTMON_MPIDR_MASK;

	for (size_t i = 0; i < max_cpus; i++) {
		if (slot_mpidr[i] == hwid)
			return (int)i;
	}
	return -1;
}

/*
 * Decide whether an unhandled Stage 2 EL2 synchronous or SError exception
 * should park the failing CPU in WFE with a RO_VIEW crash record rather than
 * printing to the boot console and rebooting.
 *
 * The boot CPU MUST keep normal Stage 2 print-and-reboot behavior between
 * monitor installation and kernel hand-off (otherwise a Stage 2 shutdown fault
 * on a non-trial boot hangs silently with interrupts masked). Parking applies
 * only to CPUs on the locked reset path: secondary cores after entering the
 * reset wait/entry loop (or any secondary after hand-off), and the boot CPU
 * once it re-enters Aura via RVBAR on deep-sleep wake after kernel hand-off.
 */
static inline bool gl2_ptmon_should_park_el2_exc(bool ptmon_enabled,
						 bool guard_off,
						 bool is_boot_cpu,
						 bool handoff_done,
						 bool on_reset_path)
{
	if (!ptmon_enabled || !guard_off)
		return false;
	if (!is_boot_cpu)
		return on_reset_path || handoff_done;
	return handoff_done && on_reset_path;
}

#endif /* __GL2_PTMON_SELECT_H__ */
