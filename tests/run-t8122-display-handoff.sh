#!/bin/sh
# SPDX-License-Identifier: MIT AND GPL-2.0-only
# Host test of the T8122 (J613) internal display handoff (src/kboot_display_handoff.c) against
# what the kernel's display enable gate and drm/apple's J613 board read from the device tree.
#
#   sh tests/run-t8122-display-handoff.sh
#   J613_DTB=<kernel build>/arch/arm64/boot/dts/apple/t8122-j613.dtb sh tests/run-t8122-display-handoff.sh
#
# Builds tests/t8122_display_host.c with the tree's handoff code and libfdt (ASan, UBSan), and runs
# every scenario on tests/t8122-j613-display.dts (compiled with dtc) and, if J613_DTB is set, on
# that kernel device tree too. See tests/t8122_display_host.c for the scenarios and the checks.
set -eu
cd "$(dirname "$0")/.."
root=$(pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM

mkdir -p "$tmp/src"
handoff_srcs=""
while IFS= read -r f; do
    case "$f" in ""|"#"*) continue ;; esac
    cp "$root/src/$f" "$tmp/src/"
    h="${f%.c}.h"
    [ -f "$root/src/$h" ] && cp "$root/src/$h" "$tmp/src/"
    handoff_srcs="$handoff_srcs $tmp/src/$f"
done < "$root/tests/display-handoff-sources.txt"
cp "$root/tests/t8122_display_host.c" "$root"/tests/t8122_display_host/*.h "$tmp/src/"
if [ "$(uname -s)" = Darwin ]; then
    # This host fixture links as Mach-O, without aura's ELF linker script.
    sed 's/section("\.init\.t6050")/section("__TEXT,__t6050_init")/g' \
        "$root/src/kboot_display_handoff.c" > "$tmp/src/kboot_display_handoff.c"
fi
cc=${CC:-cc}
if [ -z "${CC:-}" ] && [ "${USE_CLANG:-0}" = 1 ]; then
    cc=clang
fi
# shellcheck disable=SC2086
$cc -std=gnu11 -D_GNU_SOURCE -O1 -g -Wall -Wextra -Wno-unused-function \
    -Wno-unused-parameter -Wno-sign-compare -Wno-format-truncation \
    -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined \
    -I"$tmp/src" -I"$root/src" \
    "$tmp/src/t8122_display_host.c" $handoff_srcs \
    "$root"/src/libfdt/fdt.c "$root"/src/libfdt/fdt_ro.c "$root"/src/libfdt/fdt_rw.c \
    "$root"/src/libfdt/fdt_wip.c "$root"/src/libfdt/fdt_sw.c \
    "$root"/src/libfdt/fdt_empty_tree.c "$root"/src/libfdt/fdt_strerror.c \
    "$root"/src/libfdt/fdt_addresses.c \
    -o "$tmp/t8122-display-host"

${DTC:-dtc} -q -I dts -O dtb -o "$tmp/fixture.dtb" "$root/tests/t8122-j613-display.dts"
dtbs="$tmp/fixture.dtb"
[ -n "${J613_DTB:-}" ] && dtbs="$dtbs $J613_DTB"

# No board list: a T8122 board is admitted by its ADT's DCP image. The J504 (14" M3 MacBook Pro)
# runs the same DCP image, and so does this fixture with a J433 (M3 iMac) root: the same scenarios
# on the fixture with each root, including the refusals (wrong image, not running, ...).
sed '14s/"apple,j613"/"apple,j504"/' "$root/tests/t8122-j613-display.dts" > "$tmp/j504.dts"
sed '14s/"apple,j613"/"apple,j433"/' "$root/tests/t8122-j613-display.dts" > "$tmp/j433.dts"
grep -q '"apple,j504", "apple,t8122"' "$tmp/j504.dts" && grep -q '"apple,j433", "apple,t8122"' "$tmp/j433.dts"
${DTC:-dtc} -q -I dts -O dtb -o "$tmp/j504.dtb" "$tmp/j504.dts"
${DTC:-dtc} -q -I dts -O dtb -o "$tmp/j433.dtb" "$tmp/j433.dts"

fail=0
extra=""
[ -n "${J613_25G83:-}" ] && extra="missing-clock wrong-os missing-profile"
for dtb in $dtbs; do
    echo "### $(basename "$dtb")"
    for s in unarmed publish publish-27_2 repeat wrong-image not-running outside-segment power-off \
        contract-selftest $extra; do
        if ! "$tmp/t8122-display-host" "$dtb" "$s" > "$tmp/$s.log" 2>&1; then
            fail=1
            cat "$tmp/$s.log"
        else
            grep -E '^(ok|FAIL) ' "$tmp/$s.log" | sed "s/^/$s: /"
            tail -n 1 "$tmp/$s.log"
        fi
    done
done
sed -e 's/t8122/t6030/g' -e 's/j613/j516s/g' tests/t8122-j613-display.dts |
    ${DTC:-dtc} -q -I dts -O dtb -o "$tmp/j516s.dtb" -
for s in t6030-publish-27_2 t6030-publish-27_2-unlisted-board t6030-27_2-owner-disabled \
    t6030-27_2-m3-defaults-off t6030-27_2-config-lost t6030-14_7-panel-dcpext \
    t6030-reordered-text-dcpext t6030-27_2-dcpext t6030-27_2-dcpext-bad-uuid \
    t6030-27_2-dcpext-missing-window t6030-27_2-dcpext-missing-clocks; do
    if ! "$tmp/t8122-display-host" "$tmp/j516s.dtb" "$s" > "$tmp/$s.log" 2>&1; then
        fail=1
        cat "$tmp/$s.log"
    else
        grep -E '^(ok|FAIL) ' "$tmp/$s.log" | sed "s/^/$s: /"
    fi
done
if [ -z "${J613_25G83:-}" ]; then
    for board in j504 j433; do
        echo "### $board.dtb"
        for s in unarmed publish repeat wrong-image not-running outside-segment power-off \
            contract-selftest; do
            if ! T8122_BOARD=apple,$board "$tmp/t8122-display-host" "$tmp/$board.dtb" "$s" \
                > "$tmp/$board-$s.log" 2>&1; then
                fail=1
                cat "$tmp/$board-$s.log"
            else
                tail -n 1 "$tmp/$board-$s.log" | sed "s/^/$board $s: /"
            fi
        done
    done
fi
# T6034 (J514M, J516M, any T6034 board): the same ADT-driven handoff with the T6034 names.
# On 27.2 it goes out under the T6031 names, which the T6034 device trees use, and only for the
# T6031's 27.2 image: any other image, or a tree with the T6034 names, leaves dart-dcp unlocked.
sed -e 's/t8122/t6034/g' -e 's/j613/j514m/g' tests/t8122-j613-display.dts |
    ${DTC:-dtc} -q -I dts -O dtb -o "$tmp/j514m.dtb" -
sed -e 's/apple,t8122-d/apple,t6031-d/g' -e 's/t8122/t6034/g' -e 's/j613/j514m/g' \
    tests/t8122-j613-display.dts | ${DTC:-dtc} -q -I dts -O dtb -o "$tmp/j514m-27.dtb" -
for s in t6034-publish t6034-publish-unlisted-board t6034-unarmed t6034-wrong-image \
    t6034-not-running t6034-outside-segment t6034-power-off t6034-publish-27_2 \
    t6034-27_2-owner-disabled t6034-27_2-m3-defaults-off t6034-27_2-config-lost \
    t6034-27_2-wrong-image t6034-27_2-not-running t6034-27_2-outside-segment \
    t6034-27_2-power-off t6034-27_2-other-tree; do
    case $s in
    t6034-27_2-other-tree) dtb=$tmp/j514m.dtb ;;
    *27_2*) dtb=$tmp/j514m-27.dtb ;;
    *) dtb=$tmp/j514m.dtb ;;
    esac
    if ! "$tmp/t8122-display-host" "$dtb" "$s" > "$tmp/$s.log" 2>&1; then
        fail=1
        cat "$tmp/$s.log"
    else
        grep -E '^(ok|FAIL) ' "$tmp/$s.log" | sed "s/^/$s: /"
    fi
done
[ $fail = 0 ] && echo "T8122 display handoff: every scenario passes"
exit $fail
