#!/bin/sh
# Host check of the boot= splitter and initramfs checks (src/boot_spec.c).
#
#   sh tests/run-boot-spec.sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
cflags="-std=gnu11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer
    -fno-sanitize-recover=undefined -DBOOT_SPEC_HOST -Isrc"
${CC:-cc} $cflags tests/boot_spec_host.c src/boot_spec.c -o "$tmp/boot-spec-host"
"$tmp/boot-spec-host"
