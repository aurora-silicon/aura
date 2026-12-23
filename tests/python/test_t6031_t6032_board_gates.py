# SPDX-License-Identifier: MIT
"""Verify T6031 and T6032 handoff selection matches chip+SoC without board lists."""
from pathlib import Path
from test_siliconforest_handoff import run_c

ROOT = Path(__file__).resolve().parents[2]


def pick(source, signature):
    start = source.index(signature)
    return source[start:source.index("\n}", start) + 2]


def test_t6031_and_t6032_match_soc_without_board_lists(tmp_path):
    source = (ROOT / "src/kboot_t6031.c").read_text()
    code = (
        r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "libfdt.h"

typedef uint32_t u32;
#define T6031 0x6031
#define T6032 0x6032
#define T6034 0x6034
static u32 chip_id;
"""
        + pick(source, "bool t6031_board(")
        + "\n"
        + pick(source, "bool t6034_tree(")
        + "\n"
        + pick(source, "bool t6032_board(")
        + r"""
static unsigned char dt[4096];

static void set_root(const char *board, const char *soc)
{
    assert(!fdt_create_empty_tree(dt, sizeof(dt)));
    char compat[128];
    size_t n = strlen(board) + 1;
    memcpy(compat, board, n);
    memcpy(compat + n, soc, strlen(soc) + 1);
    assert(!fdt_setprop(dt, 0, "compatible", compat, n + strlen(soc) + 1));
}

int main(void)
{
    chip_id = T6031;
    set_root("apple,j514c", "apple,t6031");
    assert(t6031_board(dt) && !t6032_board(dt) && !t6034_tree(dt));
    set_root("apple,j516c", "apple,t6031");
    assert(t6031_board(dt) && !t6032_board(dt) && !t6034_tree(dt));
    set_root("apple,j999c", "apple,t6031");
    assert(t6031_board(dt) && !t6032_board(dt) && !t6034_tree(dt));
    set_root("apple,j516c", "apple,t6034");
    assert(!t6031_board(dt) && !t6034_tree(dt));

    chip_id = T6032;
    set_root("apple,j575d", "apple,t6032");
    assert(t6032_board(dt) && !t6031_board(dt) && !t6034_tree(dt));
    set_root("apple,j999d", "apple,t6032");
    assert(t6032_board(dt) && !t6031_board(dt) && !t6034_tree(dt));
    set_root("apple,j575d", "apple,t6031");
    assert(!t6032_board(dt) && !t6031_board(dt));

    chip_id = T6034;
    set_root("apple,j514m", "apple,t6034");
    assert(t6034_tree(dt) && !t6031_board(dt) && !t6032_board(dt));
    return 0;
}
"""
    )
    run_c(tmp_path, "t6031-t6032-board-gates", code)
