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

#endif /* __GL2_PTMON_SELECT_H__ */
