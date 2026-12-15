#!/bin/sh
# Host check of the EL2 attestation monitor v1 (src/attest_monitor.c),
# SEP mediation gate (src/attest_sep_gate.c), T8110/T8020/SART/UAT DMA guards
# (src/attest_dart_guard.c, src/attest_dma_guard.c), and EL2 attestation engine
# (src/attest_engine.c) under ASan + UBSan.
#
#   sh tests/run-attest-monitor.sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
cflags="-std=gnu11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer
    -fno-sanitize-recover=undefined -DATTEST_MONITOR_HOST -Isrc"
${CC:-cc} $cflags tests/attest_monitor_host.c src/attest_monitor.c src/attest_sep_gate.c \
    src/attest_dart_guard.c src/attest_dma_guard.c src/attest_engine.c src/sha256.c \
    -o "$tmp/attest-monitor-host"
"$tmp/attest-monitor-host"
