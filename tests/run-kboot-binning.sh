#!/bin/sh
# SPDX-License-Identifier: MIT
# No arguments runs the generated cases. Pass a Linux apple/ DTB directory for the fleet.
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
mkdir -p "$tmp/rs" "$tmp/src"
if grep -q 'CStr::from_bytes_until_nul(&self.name)' rust/src/adt.rs; then
    sed 's|CStr::from_bytes_until_nul(&self.name)|CStr::from_bytes_until_nul(unsafe { \&*(\&self.name as *const [c_char; 32] as *const [u8; 32]) })|' \
        rust/src/adt.rs > "$tmp/rs/adt.rs"
elif grep -q 'from_raw_parts(self.name.as_ptr() as \*const u8, 32)' rust/src/adt.rs; then
    cp rust/src/adt.rs "$tmp/rs/adt.rs"
else
    exit 1
fi
printf '#![allow(non_camel_case_types, dead_code, unused_imports)]\ntype c_size_t = usize;\nmod adt;\n' \
    > "$tmp/rs/lib.rs"
rustc --edition 2021 --crate-type staticlib -O \
    -o "$tmp/rs/libadt_host.a" "$tmp/rs/lib.rs" || exit 1

cp src/kboot_binning.c src/kboot_binning.h src/devicetree.c src/devicetree.h src/adt.h \
   tests/kboot_audio_host/types.h tests/kboot_audio_host/utils.h tests/kboot_binning_host.c "$tmp/src/"
printf '#include <stdlib.h>\n' > "$tmp/src/malloc.h"
${CC:-cc} -std=gnu11 -D_GNU_SOURCE -O1 -g -Wall -Wextra -Werror \
    -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined \
    -I"$tmp/src" -Isrc "$tmp"/src/*.c src/libfdt/fdt.c src/libfdt/fdt_ro.c \
    src/libfdt/fdt_rw.c src/libfdt/fdt_wip.c src/libfdt/fdt_sw.c src/libfdt/fdt_check.c \
    src/libfdt/fdt_empty_tree.c src/libfdt/fdt_strerror.c src/libfdt/fdt_addresses.c \
    "$tmp/rs/libadt_host.a" -lm -lpthread -ldl -o "$tmp/host"
python3 -B tests/kboot_binning.py "$tmp/host"
if [ "$#" -gt 0 ]; then
    python3 -B tests/kboot_binning_fleet.py "$tmp/host" "$@"
fi
