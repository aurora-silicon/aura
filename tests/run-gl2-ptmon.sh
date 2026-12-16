#!/bin/sh
# Host check of the GL2 page-table monitor validation core (src/gl2_pt_core.c).
#
#   sh tests/run-gl2-ptmon.sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
cflags="-std=gnu11 -O1 -g -Wall -Wextra -Werror -pthread -fsanitize=address,undefined -fno-omit-frame-pointer
    -fno-sanitize-recover=undefined -DGL2_PT_HOST -Isrc"
${CC:-cc} $cflags tests/gl2_ptmon_host.c src/gl2_pt_core.c src/boot_options.c -o "$tmp/gl2-ptmon-host"
"$tmp/gl2-ptmon-host"
