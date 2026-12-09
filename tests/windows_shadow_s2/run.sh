#!/bin/sh
# Host differential test of the NV2 shadow stage-2 (see host.c for the failure modes it covers).
# Builds src/hv/windows/hv_shadow_s2.c verbatim (inline tlbi -> host_tlbi), under ASan/UBSan, with
# and without WINDOWS_NV2_FAST_TLBI.
#   sh tests/windows_shadow_s2/run.sh [steps] [seeds]
# The WINDOWS_NV2_FAST_TLBI build must pass. The default build is run too and its verdict
# reported: it is expected to fail F1/F2, the stale entries WINDOWS_NV2_FAST_TLBI fixes.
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
        -o "$OUT/t_$name" "$OUT/host.c"
    if "$OUT/t_$name" "$STEPS" "$SEEDS" > "$OUT/$name.log" 2>&1; then
        echo "PASS $name: $(tail -1 "$OUT/$name.log")"
    else
        echo "FAIL $name: $(grep -m1 FAIL "$OUT/$name.log" || tail -3 "$OUT/$name.log")"
        return 1
    fi
}
run fast_tlbi -DWINDOWS_NV2_FAST_TLBI || status=1
if run default; then
    echo "NOTE default build passed this run"
else
    echo "NOTE default build fails as expected (stale entries F1/F2, fixed by WINDOWS_NV2_FAST_TLBI)"
fi
echo "logs: $OUT"
exit $status
