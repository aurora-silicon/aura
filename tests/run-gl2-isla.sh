#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
set -eu
: "${ISLA_DIR:?set ISLA_DIR to an Isla checkout}"
: "${ISLA_IR:?set ISLA_IR to the armv9p4.ir snapshot}"
: "${ISLA_MODELS:?set ISLA_MODELS to the directory containing aarch64_mmu_strong_ETS.cat}"
isla=${ISLA:-isla-axiomatic}
cd "$(dirname "$0")/lean/isla"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM

# Derive both configurations from the stock MMU-on file. A substitution
# that no longer matches must fail the run.
edit() {
    grep -q "$1" "$tmp/$3" || { echo "$3: no line matches $1" >&2; exit 1; }
    sed "s/$1/$2/" "$tmp/$3" > "$tmp/edit"
    mv "$tmp/edit" "$tmp/$3"
}
for cfg in host guest; do
    cp "$ISLA_DIR/configs/armv9p4_mmu_on.toml" "$tmp/$cfg.toml"
    edit '^"FEAT_VHE_IMPLEMENTED" = false' '"FEAT_VHE_IMPLEMENTED" = true' $cfg.toml
done
# E2H and TGE for the host. E2H and VM with symbolic descriptors for the guest.
edit '^"HCR_EL2" = "{bits = 0x0000000080000001 }"' '"HCR_EL2" = "{bits = 0x0000000488000000 }"' host.toml
edit '^top = "0x700000"' 'top = "0x1000000"' host.toml
edit '^"HCR_EL2" = "{bits = 0x0000000080000001 }"' '"HCR_EL2" = "{bits = 0x0000000480000001 }"' guest.toml
edit '^"__monomorphize_descriptors" = true' '"__monomorphize_descriptors" = false' guest.toml

# Require exactly one verdict for the named test. An error, a timeout or
# a skipped test must fail the run.
check() {
    name=$(sed -n 's/^name = "\(.*\)"$/\1/p' "$2")
    mkdir "$tmp/cache"
    "$isla" -T "${ISLA_THREADS:-2}" -A "$ISLA_IR" -C "$tmp/$1.toml" \
        --footprint-config "$ISLA_DIR/configs/armv9p4.toml" --armv8-page-tables \
        --cache "$tmp/cache" -m "$ISLA_MODELS/aarch64_mmu_strong_ETS.cat" \
        --remove-uninteresting=safe \
        --check-sat-using '(then injectivity dt2bv eq2bv simplify distribute-forall cofactor-term-ite ctx-simplify qe solve-eqs bv)' \
        "$2" > "$tmp/result" 2>&1 || { cat "$tmp/result"; exit 1; }
    rm -rf "$tmp/cache"
    grep -v '^No primop ' "$tmp/result" | awk -v name="$name" -v expected="$3" '
        $1 == name { print $1, $2, $3, $4, $5, $6; n++; ok = $2 == expected }
        END { exit !(n == 1 && ok) }
    ' || { grep -v '^No primop ' "$tmp/result"; exit 1; }
}

# The unmodified test forbids a stale read after the flag is observed.
# A local TLBI or none at all must admit it. With the broadcast in place
# the fault handler must be reachable.
scope() {
    check "$1" "$2" forbidden
    sed '2s/"$/Local"/; s/TLBI ALLE2IS/TLBI ALLE2/; s/TLBI ALLE1IS/TLBI ALLE1/' "$2" > "$tmp/local.toml"
    check "$1" "$tmp/local.toml" allowed
    sed '2s/"$/None"/; /TLBI ALLE/d' "$2" > "$tmp/none.toml"
    check "$1" "$tmp/none.toml" allowed
    sed '2s/"$/Fault"/; s/1:X2=42/1:X2=99/' "$2" > "$tmp/fault.toml"
    check "$1" "$tmp/fault.toml" allowed
}

scope host host.toml
scope host parent.toml
case "$*" in
    # The guest controls take over half an hour each and are not run.
    --guest) check guest guest.toml forbidden ;;
    "") ;;
    *) echo "usage: $0 [--guest]" >&2; exit 2 ;;
esac
