# SPDX-License-Identifier: MIT
"""Exercise dt_set_t8152_sleep_apcie() with synthetic tables."""

from pathlib import Path
import subprocess


def extract(source, signature):
    start = source.index(signature)
    end = source.index("{", start) + 1
    depth = 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def test_t8152_sleep_apcie(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/kboot.c").read_text()
    structs = "\n".join(
        extract(source, signature) + tail
        for signature, tail in (
            ("struct adt_tunable_info {", ";"),
            ("struct acio_tunable {", " PACKED;"),
        )
    )
    functions = "\n".join(
        extract(source, signature) + tail
        for signature, tail in (
            ("static int dt_append_acio_tunable(", ""),
            ("static bool t6040_apcie_st_tunable_ok(", ""),
            ("static int sleep_apcie_node(", ""),
            ("static const struct adt_tunable_info t8152_apcie_tunable = {", ";"),
            ("static void dt_set_t8152_sleep_apcie(", ""),
        )
    )
    code = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"
typedef uint32_t u32;
typedef unsigned long u64;
#define PACKED __attribute__((packed))
static char dt[4096], adt[1];
''' + structs + r'''
static struct acio_tunable table[4];
static u32 table_len;
static const char *soc;

static int adt_path_offset(const void *tree, const char *path)
{
    (void)tree;
    return soc && !strcmp(path, "/arm-io/apcie") ? 1 : -1;
}

static bool adt_is_compatible(const void *tree, int node, const char *compatible)
{
    (void)tree;
    return node == 1 && !strcmp(compatible, soc);
}

static const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    (void)tree;
    if (node != 1 || strcmp(name, "apcie-phy-tunables") || !table_len)
        return NULL;
    *len = table_len;
    return table;
}
''' + functions + r'''
/* A tree with a sleep controller that names its PCIe node */
static void tree(const char *sleep)
{
    int node;

    assert(!fdt_create_empty_tree(dt, sizeof(dt)));
    node = fdt_add_subnode(dt, 0, "pcie-shared");
    assert(node > 0 && !fdt_setprop_u32(dt, node, "phandle", 7));
    node = fdt_add_subnode(dt, 0, "sleep-controller");
    assert(node > 0 && !fdt_setprop_string(dt, node, "compatible", sleep));
    assert(!fdt_setprop_u32(dt, node, "apple,apcie", 7));
}

static const fdt32_t *published(int *len)
{
    int node = fdt_path_offset(dt, "/pcie-shared");

    assert(node > 0);
    return fdt_getprop(dt, node, "apple,tunable-phy", len);
}

static void good(void)
{
    /* Offset, size, mask, value, as the ADT packs them: a control word and a lane's */
    table[0] = (struct acio_tunable){0x20000, 4, 0x04000000, 0};
    table[1] = (struct acio_tunable){0x10000, 4, 0x10000000, 0};
    table[2] = (struct acio_tunable){0x10010, 4, 0xffc00, 0x10000};
    table_len = 3 * sizeof(table[0]);
    soc = "apcie,t8152";
    tree("apple,t8152-sleep");
}

static void expect_nothing(const char *what)
{
    int len;

    dt_set_t8152_sleep_apcie();
    if (published(&len)) {
        printf("FAIL: published with %s\n", what);
        exit(1);
    }
}

int main(void)
{
    static const u32 want[] = {
        0x20000, 0x04000000, 0, 0x10000, 0x10000000, 0, 0x10010, 0xffc00, 0x10000,
    };
    const fdt32_t *cells;
    int len;

    /* In the kernel's (offset, mask, value) form, and only once */
    good();
    for (int pass = 0; pass < 2; pass++) {
        dt_set_t8152_sleep_apcie();
        cells = published(&len);
        assert(cells && len == (int)sizeof(want));
        for (size_t i = 0; i < sizeof(want) / sizeof(*want); i++)
            assert(fdt32_ld(cells + i) == want[i]);
    }

    good();
    tree("apple,t8142-sleep");
    expect_nothing("another SoC's sleep controller");
    good();
    soc = "apcie,t8142";
    expect_nothing("another SoC's PCIe block");
    good();
    soc = NULL;
    expect_nothing("no PCIe block");

    good();
    table_len = 0;
    expect_nothing("no table");
    good();
    table_len -= 4;
    expect_nothing("a table cut short");
    good();
    table[2].offset = 0x40000;
    expect_nothing("a register past the window");
    good();
    table[2].size = 8;
    expect_nothing("a register of another size");

    puts("PASS: the T8152 PHY table reaches the sleep controller's PCIe node whole or not at all");
    return 0;
}
'''
    harness = tmp_path / "t8152-sleep-apcie.c"
    harness.write_text(code)
    binary = tmp_path / "t8152-sleep-apcie"
    lib = repo / "src/libfdt"
    files = [
        "fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_wip.c", "fdt_sw.c",
        "fdt_empty_tree.c", "fdt_addresses.c",
    ]
    subprocess.run([
        "cc", "-std=gnu11", "-Wall", "-Werror", "-Wno-sign-compare",
        "-I", str(lib), str(harness), *[str(lib / f) for f in files],
        "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)


def test_t8152_boot_publishes_it():
    """kboot_prepare_dt() leaves T8152 to dt_prepare_t8152(), so the call belongs there."""
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/kboot.c").read_text()
    call = "    dt_set_t8152_sleep_apcie();\n"
    assert source.count(call) == 1
    body = extract(source, "static int dt_prepare_t8152(void)\n")
    assert call in body
    # Not behind the minimal boot's branch, nor after the last return.
    assert body.index(call) > body.index("if (dt_set_dcp_state_t8152())")
    assert body.index(call) < body.rindex("return ")
