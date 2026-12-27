#!/bin/sh
# Host ASan+UBSan regression tests for src/secboot.c bounds and chain-enforcement paths.
#
#   sh tests/run-secboot-bounds.sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM

mkdir -p "$tmp/src" "$tmp/stubs/libfdt" "$tmp/stubs/tinf" "$tmp/build"
ln -s "$PWD/src/secboot.c" "$PWD/src/secboot.h" "$PWD/src/sep_csr.h" "$tmp/src/"

cat > "$tmp/stubs/types.h" <<'EOF'
#pragma once
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;
#define UNUSED(x) (void)(x)
EOF

cat > "$tmp/stubs/adt.h" <<'EOF'
#pragma once
#include "types.h"
extern void *adt;
struct adt_property { char name[32]; u32 size; u8 value[]; };
int adt_path_offset(const void *adt, const char *path);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *len);
#define ADT_FOREACH_PROPERTY(adt, node, prop) \
    for (const struct adt_property *prop = NULL; prop; prop = NULL)
EOF

cat > "$tmp/stubs/string.h" <<'EOF'
#pragma once
#include_next <string.h>
#include <stdlib.h>
EOF

cat > "$tmp/stubs/utils.h" <<'EOF'
#pragma once
#include <stdio.h>
#define min(a, b) ((a) < (b) ? (a) : (b))
EOF

cat > "$tmp/stubs/libfdt/libfdt.h" <<'EOF'
#pragma once
#include "types.h"
int fdt_path_offset(const void *fdt, const char *path);
int fdt_add_subnode(void *fdt, int parentoffset, const char *name);
int fdt_subnode_offset(const void *fdt, int parentoffset, const char *name);
int fdt_setprop(void *fdt, int nodeoffset, const char *name, const void *val, int len);
int fdt_setprop_u32(void *fdt, int nodeoffset, const char *name, u32 val);
int fdt_setprop_string(void *fdt, int nodeoffset, const char *name, const char *val);
const void *fdt_getprop(const void *fdt, int nodeoffset, const char *name, int *lenp);
int fdt_delprop(void *fdt, int nodeoffset, const char *name);
EOF

cat > "$tmp/stubs/tinf/tinf.h" <<'EOF'
#pragma once
unsigned int tinf_crc32(const void *data, unsigned int length);
EOF

cat > "$tmp/build/secboot_key.h" <<'EOF'
static const u8 secboot_pubkey[32] = { 1 };
EOF

cflags="-std=gnu11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined
    -fno-omit-frame-pointer -fno-sanitize-recover=undefined"

filter=${1:-}

build_and_run() {
    mode=$1
    cfg=$2
    shift 2
    if [ -n "$filter" ]; then
        match=0
        for tc in "$@"; do
            [ "$filter" = "$tc" ] && match=1
        done
        [ "$match" = 1 ] || return 0
    fi
    printf '%s\n' "$cfg" > "$tmp/build/build_cfg.h"
    ${CC:-cc} $cflags ${EXTRA_HOST_CFLAGS:-} -D"$mode" -I"$tmp/stubs" -I"$tmp/src" \
        "$tmp/src/secboot.c" tests/test_secboot_bounds.c -o "$tmp/$mode"
    for tc in "$@"; do
        if [ -n "$filter" ] && [ "$filter" != "$tc" ]; then
            continue
        fi
        echo "=== $mode: $tc ==="
        ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=1} "$tmp/$mode" "$tc"
    done
}

build_and_run TEST_AUDIT \
    "$(printf '#define CHAINLOADING 1\n#define ESP_STAGE2 1\n#define SECBOOT_AUDIT 1')" \
    chain_enforces_payload_next malformed_record_size_audit export_fdt_unterminated_flavour

build_and_run TEST_ENFORCE \
    "$(printf '#define CHAINLOADING 1\n#define ESP_STAGE2 1\n#define SECBOOT_ENFORCE 1')" \
    short_tail_no_oob

build_and_run TEST_OFF \
    "$(printf '#define CHAINLOADING 1\n#define ESP_STAGE2 1')" \
    malformed_record_size_off

echo "ALL SECBOOT BOUNDS TESTS PASSED"
