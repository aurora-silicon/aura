#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
cd "$(dirname "$0")/../.."
out=$(mktemp -d)
trap 'rm -rf -- "${out:?}"' EXIT
clang --target=aarch64-none-elf -mcpu=cortex-a72 -mgeneral-regs-only -mstrict-align \
    -ffreestanding -nostdlib -fno-stack-protector -ffunction-sections -Os -Wall -Werror \
    -Isrc -isystem sysinc -fuse-ld=lld -Wl,--gc-sections,-T,tests/tpm-guest/test.ld \
    tests/tpm-guest/start.S tests/tpm-guest/check.c src/tpm_guest_log.c \
    src/tpm_guest_stub.c src/tpm_guest_vel2.c src/attest_monitor.c src/attest_sep_gate.c \
    src/attest_dart_guard.c src/attest_dma_guard.c src/attest_engine.c src/sha256.c src/string.c \
    -o "$out/check.elf"
timeout 20 qemu-system-aarch64 -M virt,virtualization=on -cpu max -m 128 -smp 1 \
    -display none -monitor none -serial file:"$out/uart" -nodefaults -nic none -no-reboot \
    -semihosting-config enable=on,target=native -device loader,file="$out/check.elf",cpu-num=0
grep -Fxq "EL2 guest checks passed" "$out/uart"
echo 'EL2 guest components passed: TCR, event log, TIS stub TPM_RC_FAILURE, #89 binding/SMCCC64/engine, SEP/DART/SART/UAT guards'
