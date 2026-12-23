#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/lean"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM

export LEAN_PATH="$tmp"
lean=${LEAN:-lean}
"$lean" --version
for mod in Registers Leaves Protection Frames RefCounts Reuse Retype \
    AdoptTables AdoptLeaves Lifecycle LifecycleVectors \
    ConcurrentRefs Translations RootPins FrameCAS Ordering OrderingVectors \
    Handoff Invalidation Barriers Completion TranslationOrder ReleaseOrder \
    HCR Regimes Walk Revocation VTCR TCR MultiWalk GranuleVectors \
    AArch64 BinVerify; do
    echo "Checking $mod"
    "$lean" -DwarningAsError=true -o "$tmp/$mod.olean" "$mod.lean"
done
case "$*" in
    --monitor)
        make -C ../.. -B USE_CLANG=1 GL2_PTMON=1 build/gl2_ptmon_blob.bin
        llvm-nm --radix=d --print-size --defined-only ../../build/gl2_ptmon_blob.elf > "$tmp/symbols"
        "$lean" -DwarningAsError=true --run Blob.lean ../../build/gl2_ptmon_blob.bin "$tmp/symbols"
        ;;
    "") ;;
    *) echo "usage: $0 [--monitor]" >&2; exit 2 ;;
esac
"$lean" -DwarningAsError=true --run Vectors.lean > "$tmp/vectors"

# Use the exact Linux SPRR definitions without requiring a configured kernel.
mkdir "$tmp/asm"
touch "$tmp/asm/cputype.h" "$tmp/asm/sysreg.h"
if [ -n "${LINUX_SPRR_HEADER:-}" ]; then
    cp "$LINUX_SPRR_HEADER" "$tmp/apple_sprr.h"
else
    rev=a0eb3957533040655a301da61d3b9896b6d1b7a1
    curl -fsSL "https://raw.githubusercontent.com/aurora-silicon/linux/$rev/arch/arm64/include/asm/apple_sprr.h" \
        -o "$tmp/apple_sprr.h"
    echo "b474048b20883f187a66a1fb2c8d852a7e83ad4a91fc901e8c069cf14d9db71c  $tmp/apple_sprr.h" | sha256sum -c -
fi
src=../../src
"${CC:-cc}" -std=gnu11 -O1 -Wall -Wextra -Werror -pthread -DGL2_PT_HOST -I"$tmp" -I"$src" \
    compare.c "$src/gl2_pt_dma.c" "$src/gl2_pt_hib.c" "$src/gl2_pt_insn_scan.c" -o "$tmp/compare"
"$tmp/compare" < "$tmp/vectors"
