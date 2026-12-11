# SPDX-License-Identifier: GPL-2.0-only
"""Host regression test for inclusive last-byte range overlap in DCP and G15."""

from pathlib import Path
import subprocess


def _extract_fn(source: str, signature: str) -> str:
    pos = 0
    while True:
        start = source.index(signature, pos)
        close = source.index(")", start)
        tail = source[close + 1 :].lstrip()
        if tail.startswith("{"):
            end = source.index("\n}", close) + 2
            return source[start:end]
        pos = close + 1


def test_overlaps_top_byte_saturation(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    dcp_src = (repo / "src/kboot_display_handoff.c").read_text()
    gpu_src = (repo / "src/kboot_gpu.c").read_text()

    dcp_fn = _extract_fn(dcp_src, "static bool dcp6_overlaps(")
    gpu_fn = _extract_fn(gpu_src, "static bool g15_overlaps(")

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

typedef uint64_t u64;

''' + dcp_fn + "\n" + gpu_fn + r'''

static bool ref_overlaps(u64 a, u64 a_size, u64 b, u64 b_size)
{
    if (!a_size || !b_size)
        return false;
    __uint128_t lim = ((__uint128_t)1 << 64);
    __uint128_t ae = (__uint128_t)a + a_size;
    __uint128_t be = (__uint128_t)b + b_size;
    if (ae > lim)
        ae = lim;
    if (be > lim)
        be = lim;
    return (__uint128_t)a < be && (__uint128_t)b < ae;
}

int main(void)
{
    static const u64 vals[] = {
        0ULL,
        1ULL,
        2ULL,
        0x4000ULL,
        0x7fffffffffffffffULL,
        0x8000000000000000ULL,
        0xfffffffffffffffeULL,
        0xffffffffffffffffULL,
    };
    const unsigned int n = sizeof(vals) / sizeof(vals[0]);

    /* Explicit top-byte witness: both ranges include 0xffffffffffffffff. */
    assert(dcp6_overlaps(~0ULL, 1, ~0ULL, 1));
    assert(g15_overlaps(~0ULL, 1, ~0ULL, 1));
    assert(dcp6_overlaps(0x1000ULL, ~0ULL, ~0ULL, 1));
    assert(g15_overlaps(0x1000ULL, ~0ULL, ~0ULL, 1));

    for (unsigned int i = 0; i < n; i++) {
        for (unsigned int j = 0; j < n; j++) {
            for (unsigned int k = 0; k < n; k++) {
                for (unsigned int l = 0; l < n; l++) {
                    bool exp = ref_overlaps(vals[i], vals[j], vals[k], vals[l]);
                    assert(dcp6_overlaps(vals[i], vals[j], vals[k], vals[l]) == exp);
                    assert(g15_overlaps(vals[i], vals[j], vals[k], vals[l]) == exp);
                }
            }
        }
    }
    return 0;
}
'''
    binary = tmp_path / "overlaps-test"
    subprocess.run(
        ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o", str(binary)],
        input=harness,
        text=True,
        check=True,
    )
    subprocess.run([str(binary)], check=True)
