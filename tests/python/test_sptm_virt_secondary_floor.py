# SPDX-License-Identifier: MIT
"""sptm_virt_place keeps the guest's RAM above the ranges armed on the secondaries.

Compiles the pure sptm_virt_secondary_floor() out of src/sptm_virt.c in a host harness. The
numbers are a T6041 chainload layout: aura (and the padded boot object's CTXR_D) low, a
CTRR_C range above it, and the window aura's own floor gave before the fix.
"""

import os
import subprocess
from pathlib import Path

from test_sptm_virt_carveout import REPO, function


def test_secondary_floor(tmp_path):
    source = (REPO / "src/sptm_virt.c").read_text()
    body = function(source, "sptm_virt_secondary_floor")
    harness = r'''
#include <assert.h>
#include <stdint.h>
typedef uint64_t u64;
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define SZ_32M (32UL << 20)
''' + body + r'''
int main(void)
{
    const u64 BASE = 0x10006000000UL, END = 0x105b9200000UL; /* the chainloaded floor */
    /* CTXR_D over a ~146 MiB padded boot object, CTRR_C 48 KiB above it, two unarmed. */
    const u64 armed[][2] = {
        {0x10005344000UL, 0x1000e63c000UL},
        {0x1000ece0000UL, 0x1000ecec000UL},
        {0, 0},
        {0, 0},
    };
    /* Raised past both, 32 MiB aligned: the enrolled run's floor. */
    assert(sptm_virt_secondary_floor(BASE, END, armed, 4) == 0x10010000000UL);
    /* Already above them (an enrolled Stage 1): unchanged. */
    assert(sptm_virt_secondary_floor(0x10010000000UL, END, armed, 4) == 0x10010000000UL);
    /* Nothing armed (M1 to M3): unchanged. */
    assert(sptm_virt_secondary_floor(BASE, END, armed + 2, 2) == BASE);
    /* A range past the window's end is not the guest's business. */
    const u64 high[][2] = {{END, END + 0x4000}};
    assert(sptm_virt_secondary_floor(BASE, END, high, 1) == BASE);
    /* Too little left above the ranges: refused. */
    const u64 huge[][2] = {{BASE, END - (32UL << 20)}};
    assert(sptm_virt_secondary_floor(BASE, END, huge, 1) == 0);
    return 0;
}
'''
    src = tmp_path / "floor.c"
    exe = tmp_path / "floor"
    src.write_text(harness)
    cc = os.environ.get("CC", "cc")
    subprocess.run([cc, "-std=gnu11", "-Wall", "-Werror", "-o", exe, src], check=True)
    subprocess.run([exe], check=True)
