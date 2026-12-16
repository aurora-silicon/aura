/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_LOG_H__
#define __GL2_FTPM_LOG_H__

#include <string.h>
#include "gl2_ftpm_abi.h"

/*
 * Serialize the completed boot log once. Runtime PCR extensions still go
 * into the original view, never into the prefix a bootloader has consumed.
 * Keep the digest intact even if a future description needs shortening.
 */
#define FTPM_TCG_DESC_MAX 36U
#define FTPM_TCG_EVENT_SIZE 58U /* PCR_EVENT2 with one SHA-256 digest and a tag */

static inline void ftpm_put_le32(uint8_t *p, uint32_t v)
{
	for (unsigned i = 0; i < 4; i++)
		p[i] = (uint8_t)(v >> (8 * i));
}

static inline void gl2_ftpm_boot_log(struct gl2_ftpm_ro_view *ro)
{
	/* Legacy EV_NO_ACTION with a TCG_EfiSpecIDEventStruct payload. */
	static const uint8_t spec[65] = {
		[4] = 3, [28] = 33,
		[32] = 'S', 'p', 'e', 'c', ' ', 'I', 'D', ' ', 'E', 'v', 'e', 'n', 't', '0', '3', 0,
		[53] = 2, [55] = 2, /* version 2.0, 64-bit UINTN */
		[56] = 1, [60] = 0x0b, [62] = 32, /* one bank, SHA-256 */
	};
	_Static_assert(sizeof(spec) + GL2_FTPM_MAX_EVENTS *
		       (FTPM_TCG_EVENT_SIZE + FTPM_TCG_DESC_MAX) <= GL2_FTPM_TCG_LOG_CAP,
		       "TCG log must hold every boot event");
	_Static_assert(FTPM_TCG_DESC_MAX <= GL2_FTPM_EVENT_DESC_LEN, "description too long");

	uint8_t *p = ro->tcg_log;
	memcpy(p, spec, sizeof(spec));
	p += sizeof(spec);
	for (uint32_t i = 0; i < ro->event_count && i < GL2_FTPM_MAX_EVENTS; i++) {
		const struct gl2_ftpm_event *ev = &ro->log[i];
		uint32_t n = strnlen(ev->desc, FTPM_TCG_DESC_MAX);

		ftpm_put_le32(p, ev->pcr_index);
		ftpm_put_le32(p + 4, 6); /* EV_EVENT_TAG */
		ftpm_put_le32(p + 8, 1);
		p[12] = 0x0b; /* TPM_ALG_SHA256 */
		p[13] = 0;
		memcpy(p + 14, ev->digest, 32);
		ftpm_put_le32(p + 46, 8 + n);
		ftpm_put_le32(p + 50, ev->event_type);
		ftpm_put_le32(p + 54, n);
		memcpy(p + FTPM_TCG_EVENT_SIZE, ev->desc, n);
		p += FTPM_TCG_EVENT_SIZE + n;
	}
	ro->tcg_log_len = p - ro->tcg_log;
}

#endif
