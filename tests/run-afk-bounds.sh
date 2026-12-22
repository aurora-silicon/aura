#!/bin/sh
# SPDX-License-Identifier: MIT
# Host ASan/UBSan test of src/afk.c RX/TX bounds and endpoint lifecycle.
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM

mkdir -p "$tmp/inc/dcp"

cat > "$tmp/inc/types.h" <<'EOF'
#ifndef _HOST_TYPES_H
#define _HOST_TYPES_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;

#define PACKED __attribute__((packed))
#define BIT(x) (1UL << (x))
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1) & (~0ULL >> (64 - 1 - (h))))
#define FIELD_PREP(mask, val) (((u64)(val) << __builtin_ctzll(mask)) & (mask))
#define FIELD_GET(mask, reg) (((reg) & (mask)) >> __builtin_ctzll(mask))
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define UNUSED(x) ((void)(x))
#define USEC_PER_SEC 1000000UL
#define SZ_16K 0x4000UL
#define dprintf(...) ((void)0)
#endif
EOF

cat > "$tmp/inc/assert.h" <<'EOF'
#ifndef _HOST_ASSERT_H
#define _HOST_ASSERT_H
#include_next <assert.h>
#endif
EOF

cat > "$tmp/inc/malloc.h" <<'EOF'
#ifndef _HOST_MALLOC_H
#define _HOST_MALLOC_H
#include <stdlib.h>
#endif
EOF

cat > "$tmp/inc/string.h" <<'EOF'
#ifndef _HOST_STRING_H
#define _HOST_STRING_H
#include_next <string.h>
#endif
EOF

cat > "$tmp/inc/memory.h" <<'EOF'
#ifndef _HOST_MEMORY_H
#define _HOST_MEMORY_H
#include "types.h"
static inline void dma_rmb(void) {}
static inline void dma_wmb(void) {}
static inline void dma_mb(void) {}
void dc_cvac_range(void *addr, size_t size);
void dc_ivac_range(void *addr, size_t size);
#endif
EOF

cat > "$tmp/inc/utils.h" <<'EOF'
#ifndef _HOST_UTILS_H
#define _HOST_UTILS_H
#include "types.h"
void hexdump(const void *d, size_t len);
u64 timeout_calculate(u32 usec);
bool timeout_expired(u64 timeout);
u64 get_ticks(void);
u64 ticks_to_usecs(u64 ticks);
#endif
EOF

cat > "$tmp/inc/rtkit.h" <<'EOF'
#ifndef _HOST_RTKIT_H
#define _HOST_RTKIT_H
#include "types.h"

typedef struct rtkit_dev {
    int dummy;
} rtkit_dev_t;

struct rtkit_message {
    u8 ep;
    u64 msg;
};

struct rtkit_buffer {
    void *bfr;
    u64 dva;
    size_t sz;
    bool owned;
};

bool rtkit_start_ep(rtkit_dev_t *rtk, u8 ep);
bool rtkit_can_recv(rtkit_dev_t *rtk);
int rtkit_recv(rtkit_dev_t *rtk, struct rtkit_message *msg);
bool rtkit_send(rtkit_dev_t *rtk, const struct rtkit_message *msg);
bool rtkit_alloc_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr, size_t sz);
bool rtkit_free_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr);
u32 rtkit_get_timeout(rtkit_dev_t *rtk);
bool rtkit_access_remote(rtkit_dev_t *rtk, u64 dva, void *buf, size_t size, bool write);
#endif
EOF

cat > "$tmp/inc/dcp/parser.h" <<'EOF'
#ifndef _HOST_DCP_PARSER_H
#define _HOST_DCP_PARSER_H
#include "types.h"
struct dcp_parse_ctx {
    int dummy;
};
int parse(void *blob, size_t size, struct dcp_parse_ctx *ctx);
int parse_epic_service_init(struct dcp_parse_ctx *ctx, char **name, char **eclass, s64 *unit);
#endif
EOF

cp src/afk.c src/afk.h "$tmp/inc/"

cflags="-std=gnu11 -O1 -g -Wall -Wextra -Werror -Wno-multichar -Wno-unused-function
    -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined"
${CC:-cc} $cflags -I"$tmp/inc" tests/afk_bounds_host.c -o "$tmp/afk-bounds-host"
"$tmp/afk-bounds-host"
