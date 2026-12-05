# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""dapf_init_t8110a/b program only the entries that fit the ADT register window: a zero or
sub-entry window is refused with no write, an undersized one is clamped, and a window that
holds every entry is written in full. Both writers are compiled from src/dapf.c."""
from pathlib import Path
import subprocess


def test_dapf_t8110_window(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    text = (repo / "src/dapf.c").read_text()
    start = text.index("struct dapf_t8110_config {")
    production = text[start:text.index("static int dapf_init_t8110(const char", start)]
    harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define PACKED __attribute__((packed))
static u64 lo = ~0ull, hi, writes;
static void touch(u64 a, u64 n) { if (a < lo) lo = a; if (a + n > hi) hi = a + n; writes++; }
static void write32(u64 a, u32 v) { (void)v; touch(a, 4); }
static void write64(u64 a, u64 v) { (void)v; touch(a, 8); }
static void reset(void) { lo = ~0ull; hi = 0; writes = 0; }
''' + production + r'''
#define BASE 0x200000000ull
int main(void)
{
    struct dapf_t8110_config a[4];
    struct dapf_t8110b_config b[4];
    memset(a, 0, sizeof(a));
    memset(b, 0, sizeof(b));

    /* Zero span: refused, nothing written */
    reset(); assert(dapf_init_t8110a(BASE, 0, a, sizeof(a)) == -1 && writes == 0);
    reset(); assert(dapf_init_t8110b(BASE, 0, b, sizeof(b)) == -1 && writes == 0);
    /* A span smaller than one entry: refused, nothing written */
    reset(); assert(dapf_init_t8110a(BASE, 0x3c, a, sizeof(a)) == -1 && writes == 0);
    reset(); assert(dapf_init_t8110b(BASE, 0x3c, b, sizeof(b)) == -1 && writes == 0);
    /* Undersized: two of four entries fit, nothing past the window */
    reset(); assert(dapf_init_t8110a(BASE, 0x80, a, sizeof(a)) == 0);
    assert(writes == 2 * 5 && lo == BASE && hi <= BASE + 0x80);
    reset(); assert(dapf_init_t8110b(BASE, 0x90, b, sizeof(b)) == 0);
    assert(writes == 2 * 5 && lo == BASE && hi <= BASE + 0x90);
    /* Valid: every entry written, inside the window */
    reset(); assert(dapf_init_t8110a(BASE, 0x100, a, sizeof(a)) == 0);
    assert(writes == 4 * 5 && hi <= BASE + 0x100);
    reset(); assert(dapf_init_t8110b(BASE, 0x4000, b, sizeof(b)) == 0);
    assert(writes == 4 * 5 && hi <= BASE + 0x100);
    return 0;
}
'''
    source = tmp_path / "dapf-window.c"
    source.write_text(harness)
    binary = tmp_path / "dapf-window"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-format",
                    "-Wno-unused-parameter", "-Wno-unused-function", str(source), "-o", str(binary)],
                   check=True)
    subprocess.run([str(binary)], check=True)
