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

/*
 * Verify the non-vital page-table-capable monitor blob and choose which
 * resident monitor binary the loader installs into CODE:
 *
 *   - When ptmon_requested is false, ptmon_blob is never read and the vital
 *     fTPM-only blob is chosen.
 *   - When rvbar_locked is false, ptmon_blob is never read and fallback is
 *     selected.
 *   - Otherwise checks 0 < ptmon_len == expected_len <= GL2_FTPM_CODE_SIZE,
 *     computes SHA-256 over [ptmon_blob, ptmon_blob + ptmon_len), and compares
 *     in constant time against expected_sha256 (stored in vital .rodata).
 *   - Returns GL2_PTMON_BLOB_PTMON only on exact size and digest match; on
 *     any mismatch returns GL2_PTMON_BLOB_FALLBACK_HASH so the caller never
 *     copies, decompresses, or executes unverified non-vital bytes.
 */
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

	if (!ptmon_blob || !expected_sha256 ||
	    expected_len == 0 || expected_len > GL2_FTPM_CODE_SIZE ||
	    ptmon_len != expected_len)
		return GL2_PTMON_BLOB_FALLBACK_HASH;

	uint8_t digest[32];

	ftpm_sha256_once(ptmon_blob, ptmon_len, digest);
	if (actual_sha256_out) {
		for (size_t i = 0; i < 32; i++)
			actual_sha256_out[i] = digest[i];
	}

	uint8_t diff = 0;

	for (size_t i = 0; i < 32; i++)
		diff |= (uint8_t)(digest[i] ^ expected_sha256[i]);

	return diff == 0 ? GL2_PTMON_BLOB_PTMON : GL2_PTMON_BLOB_FALLBACK_HASH;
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

#endif /* __GL2_PTMON_SELECT_H__ */
