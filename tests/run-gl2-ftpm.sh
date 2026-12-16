#!/bin/sh
# SPDX-License-Identifier: MIT AND GPL-2.0-only
# Requires Python cryptography for independent verification.
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
${CC:-cc} -std=gnu11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -fno-sanitize-recover=all -fno-omit-frame-pointer tests/gl2-ftpm/test_gl2_ftpm.c -o "$tmp/ftpm"
"$tmp/ftpm" --json > "$tmp/receipt"
python3 tests/gl2-ftpm/verify.py < "$tmp/receipt"
