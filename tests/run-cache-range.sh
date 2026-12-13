#!/bin/sh
# Host check of cache range maintenance in src/memory.c: unaligned tail coverage,
# zero-length early return, UINT64_MAX wrap safety, and dc_zva_range bounds.
#
#   sh tests/run-cache-range.sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM

awk '/^#define CACHE_LINE_SIZE/{flag=1} /^extern u8 _stack_top\[\];/{flag=0} flag' \
    src/memory.c > "$tmp/cache_range_ops.inc"

cflags="-std=gnu11 -DESP_STAGE2 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined
    -fno-omit-frame-pointer -fno-sanitize-recover=undefined -I$tmp -Isrc"
${CC:-cc} $cflags tests/cache_range_host.c -o "$tmp/cache-range-host"
ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=0} "$tmp/cache-range-host"
