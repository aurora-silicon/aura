#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/lean/litmus"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM

# Check a single observation with witnesses. A parse error, an empty
# execution set or a tool silently skipping a test must fail the run.
check() {
    name=$(awk 'NR == 1 {print $2}' "$1")
    herd7 -model aarch64.cat "$1" > "$tmp/result" || { cat "$tmp/result"; exit 1; }
    awk -v name="$name" -v expected="$2" '
        $1 == "Observation" {
            print
            n++
            ok = $2 == name && $3 == expected && $5 > 0 &&
                (expected == "Never" ? $4 == 0 : $4 > 0)
        }
        END { exit !(n == 1 && ok) }
    ' "$tmp/result" || { cat "$tmp/result"; exit 1; }
}

check direct.litmus Never
check relay.litmus Never
check exchange.litmus Never
# Controls on the minimal pair, without the additional exchange or DMB.
for op in CASL CASA; do
    sed "s/GL2Direct/GL2Without$op/; s/$op /CAS /" direct.litmus > "$tmp/$op.litmus"
    check "$tmp/$op.litmus" Sometimes
done
