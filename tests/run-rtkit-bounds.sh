#!/bin/sh
# SPDX-License-Identifier: MIT
# Host ASan/UBSan test of src/rtkit.c handshake, mapping, buffer request, and cleanup bounds.
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM

mkdir -p "$tmp/src" "$tmp/build"
: > "$tmp/build/build_cfg.h"
: > "$tmp/config.h"
cp src/rtkit.c src/rtkit.h "$tmp/src/"

for h in adt.h asc.h dart.h iova.h malloc.h memory.h sart.h soc.h string.h types.h utils.h; do
    printf '#include "stubs.h"\n' > "$tmp/src/$h"
done
cat >> "$tmp/src/adt.h" <<'EOF'
#undef ADT_GETPROP
static inline int _host_adt_getprop(const void *a, int n, const char *p, void *v)
{
    (void)a;
    (void)n;
    (void)p;
    (void)v;
    return -1;
}
#define ADT_GETPROP(a, n, p, v) _host_adt_getprop((a), (n), (p), (v))
EOF

cflags="-std=gnu11 -O1 -g -Wall -Wextra -Werror -Wno-unused-function -Wno-multichar
    -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined"
${CC:-cc} $cflags -iquote tests/rtkit_boot_host -iquote "$tmp/src" \
    tests/rtkit_bounds_host.c -o "$tmp/rtkit-bounds-host"
"$tmp/rtkit-bounds-host"
