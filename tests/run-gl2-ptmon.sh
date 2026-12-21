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
libfdt_cflags="-std=gnu11 -O1 -g -Wall -Wextra -fsanitize=address,undefined -fno-omit-frame-pointer
    -fno-sanitize-recover=undefined -Isrc"
libfdt_objs=""
for f in fdt fdt_ro fdt_rw fdt_wip fdt_sw fdt_empty_tree fdt_strerror fdt_check fdt_addresses; do
    ${CC:-cc} $libfdt_cflags -c "src/libfdt/$f.c" -o "$tmp/$f.o"
    libfdt_objs="$libfdt_objs $tmp/$f.o"
done
${CC:-cc} $cflags tests/gl2_ptmon_host.c src/gl2_pt_core.c src/gl2_pt_dma.c src/gl2_pt_hib.c src/gl2_pt_insn_scan.c src/gl2_pt_dt.c src/boot_options.c $libfdt_objs -o "$tmp/gl2-ptmon-host"
"$tmp/gl2-ptmon-host"
${CC:-cc} $cflags tests/gl2_ptmon_dtb_test.c src/gl2_pt_core.c src/gl2_pt_dma.c src/gl2_pt_hib.c src/gl2_pt_insn_scan.c src/gl2_pt_dt.c src/boot_options.c $libfdt_objs -o "$tmp/gl2-ptmon-dtb-test"
if [ -n "${GL2_PT_TEST_DTBS:-}" ]; then
    # shellcheck disable=SC2086
    "$tmp/gl2-ptmon-dtb-test" $GL2_PT_TEST_DTBS
fi
