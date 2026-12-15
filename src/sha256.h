/* SPDX-License-Identifier: MIT */

#ifndef SHA256_H
#define SHA256_H

#if defined(ESP_PLAN_HOST) || defined(ATTEST_MONITOR_HOST)
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
#ifndef AURA_XTEXT
#define AURA_XTEXT
#endif
#else
#include "types.h"
#endif

/* SHA-256 (FIPS 180-4) of a contiguous buffer (src/sha256.c). */
void sha256(const void *data, u64 len, u8 out[32]);

#endif
