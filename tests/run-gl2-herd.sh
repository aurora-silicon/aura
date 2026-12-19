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
        $1 == "Flag" { print name, $0 }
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

# Each test selects vmsa,fatal and filters for the handoff or store of
# interest. A local TLBI keeps both DSBs but loses the remote pairing.
check_scope() {
    check "$1" Never
    sed '1s/$/Local/; s/TLBI ALLE2IS/TLBI ALLE2/; s/TLBI ALLE1IS/TLBI ALLE1/' \
        "$1" > "$tmp/local.litmus"
    check "$tmp/local.litmus" Sometimes
}

# Retire write permission by unmapping or by retaining a read-only leaf.
# The latter must produce a permission fault on a synchronized store.
for test in inspect remote walk; do
    check_scope "$test.litmus"
    grep -q 'valid:0' "$test.litmus" || { echo "$test.litmus: no descriptor to protect" >&2; exit 1; }
    sed '1s/$/Protect/; s/valid:0/valid:1, db:0, dbm:0/; s/MMU:Translation/MMU:Permission/' \
        "$test.litmus" > "$tmp/protect.litmus"
    check_scope "$tmp/protect.litmus"
done

# In the two-CPU inspection case, drop one full barrier at a time.
for n in 1 2; do
    awk -v n="$n" '
        NR == 1 { $2 = $2 "WithoutDSB" n }
        /DSB ISH/ && ++i == n { sub(/DSB ISH/, "       ") }
        { print }
        END { if (i != 2) exit 1 }
    ' inspect.litmus > "$tmp/without.litmus"
    check "$tmp/without.litmus" Sometimes
done
