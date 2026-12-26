# SPDX-License-Identifier: MIT
"""Exercise standalone board preparation with the actual Windows caps lookup."""

import os
from pathlib import Path
import subprocess

SRC = Path(__file__).resolve().parents[2] / "src"
WINDOWS = SRC / "hv/windows"


def test_standalone_board_prep(tmp_path):
    header = (WINDOWS / "hv_platform.h").read_text()
    caps = (WINDOWS / "hv_platform.c").read_text()
    hv = (WINDOWS / "hv.c").read_text()
    source = tmp_path / "board.c"
    source.write_text(r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "types.h"
#include "soc.h"
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
static u32 chip_id, board_id;
""" + header[header.index("struct hv_soc_caps {"):header.index("static inline")] +
        caps[caps.index("static const struct hv_soc_caps hv_soc_caps_table"):] + r"""
static unsigned int spi, hpm;
static int pmgr_adt_power_enable(const char *path)
{
    assert(!strcmp(path, "/arm-io/spi3"));
    spi++;
    return 0;
}
#define HPM_FOREACH_MATCH 1
#define tps6598x_foreach_hpm(match, wake, skip) (assert((skip) == NULL), hpm++, HPM_FOREACH_MATCH)
""" + hv[hv.index("static void hv_standalone_prepare_board(void)"):hv.index("static bool t8103_board_prepared")] + r"""
static void check(u32 chip, u32 board, unsigned int expected)
{
    chip_id = chip;
    board_id = board;
    hpm = spi = 0;
    hv_standalone_prepare_board();
    assert(spi == expected && hpm == expected);
}
int main(void)
{
    check(T6000, 0x0a, 1); /* J316s has its own entry. */
    check(T6000, 0, 1);    /* Chip default. */
    check(T6001, 0, 1);
    check(T8103, 0x26, 0); /* Has its own preparation path. */
    check(0, 0, 0);
    return 0;
}
""")
    binary = tmp_path / "board"
    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-iquote", SRC, source, "-o", binary], check=True)
    subprocess.run([binary], check=True)
