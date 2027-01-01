#!/bin/sh
# SPDX-License-Identifier: MIT AND GPL-2.0-only
# Requires Python cryptography for independent verification.
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
esys=
if pkg-config --exists tss2-esys 2>/dev/null; then
    esys="-DHAVE_TSS2 tests/gl2-ftpm/test_esys.c $(pkg-config --cflags --libs tss2-esys)"
else
    echo "Skipping ESAPI integration test (tss2-esys unavailable)" >&2
fi
${CC:-cc} -std=gnu11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -fno-sanitize-recover=all -fno-omit-frame-pointer tests/gl2-ftpm/test_gl2_ftpm.c $esys -o "$tmp/ftpm"
"$tmp/ftpm" --json > "$tmp/receipt"
python3 tests/gl2-ftpm/verify.py < "$tmp/receipt"

${CC:-cc} -std=gnu11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -fno-sanitize-recover=all -fno-omit-frame-pointer tests/gl2-ftpm/test_gl2_preos.c -o "$tmp/preos-standalone"
"$tmp/preos-standalone"

${CC:-cc} -std=gnu11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -fno-sanitize-recover=all -fno-omit-frame-pointer -DGL2_PTMON_BLOB -DGL2_PT_HOST -Isrc \
    tests/gl2-ftpm/test_gl2_preos.c src/gl2_pt_core.c src/gl2_pt_dma.c src/gl2_pt_hib.c src/gl2_pt_insn_scan.c -o "$tmp/preos-ptmon"
"$tmp/preos-ptmon"

${CC:-cc} -std=gnu11 -O2 -Wall -Wextra -Wno-unused-function -Werror -fsanitize=address,undefined \
    -fno-sanitize-recover=all -fno-omit-frame-pointer -DGL2_PTMON_BLOB -DGL2_PTMON_UNITY -DGL2_PT_HOST -Isrc \
    tests/gl2-ftpm/test_gl2_preos.c -o "$tmp/preos-unity"
"$tmp/preos-unity"
