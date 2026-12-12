#!/bin/sh
# Host differential test of the NV2 shadow stage-2 (see host.c for the failure modes it covers).
# Builds src/hv/windows/hv_shadow_s2.c verbatim (inline tlbi -> host_tlbi) under ASan/UBSan and
# runs it; it must pass.
#   sh tests/windows_shadow_s2/run.sh [steps] [seeds]
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-$(mktemp -d)}
mkdir -p "$OUT"
STEPS=${1:-20000}
SEEDS=${2:-4}
CC=${CC:-cc}
python3 -I "$HERE/transform.py" "$OUT"
cp "$HERE"/shim/*.h "$OUT"/
cp "$HERE/host.c" "$OUT/host.c"
status=0
run() {
    name=$1; shift
    "$CC" -std=gnu11 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined \
        -Wall -Wextra -Wno-unused-parameter -Wno-unused-function -iquote "$OUT" "$@" \
        -o "$OUT/t_$name" "$OUT/host.c" || return 1
    if "$OUT/t_$name" "$STEPS" "$SEEDS" > "$OUT/$name.log" 2>&1; then
        echo "PASS $name: $(tail -1 "$OUT/$name.log")"
    else
        echo "FAIL $name: $(grep -m1 FAIL "$OUT/$name.log" || tail -3 "$OUT/$name.log")"
        return 1
    fi
}
run shadow_s2 || status=1
echo "logs: $OUT"
exit $status
