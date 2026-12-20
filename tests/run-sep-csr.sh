#!/bin/sh
# Host unit tests for Stage 2 SEP CSR measured boot & FDT handoff (src/sep_csr.c).
#
#   sh tests/run-sep-csr.sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
# Exercise the real Stage 2 measurement importer without a target build or ARM utilities.
mkdir "$tmp/src" "$tmp/build"
ln -s "$PWD/src/secboot.c" "$PWD/src/secboot.h" "$tmp/src/"
printf '#define ESP_STAGE2 1\n' > "$tmp/build/build_cfg.h"
printf '#include <stdio.h>\n#include <stdlib.h>\n' > "$tmp/src/utils.h"
cflags="-std=gnu11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined
    -fno-omit-frame-pointer -fno-sanitize-recover=undefined -DSEP_CSR_HOST -DAURA_XTEXT="
${CC:-cc} $cflags -I"$tmp/src" -Isrc tests/test_sep_csr.c src/sep_csr.c src/sep_xarm.c src/sha256.c \
    "$tmp/src/secboot.c" \
    src/libfdt/fdt.c src/libfdt/fdt_ro.c src/libfdt/fdt_rw.c src/libfdt/fdt_sw.c \
    src/libfdt/fdt_wip.c src/libfdt/fdt_strerror.c src/libfdt/fdt_check.c src/libfdt/fdt_addresses.c \
    -o "$tmp/test-sep-csr"
ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=0} "$tmp/test-sep-csr" "$@"
