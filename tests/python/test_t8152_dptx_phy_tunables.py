# SPDX-License-Identifier: GPL-2.0-only
"""T8152: the HDMI PHY's calibration goes from the ADT to the kernel whole, or the tree keeps its own.

dt_set_dptx_phy_t8152() and the group table that aura applies itself (src/dcp/dptx_phy.c) run on a
made-up ADT and tree; every calibration value here is invented.
"""

from pathlib import Path
import re

from fdt_harness import PRELUDE, definition, run

REPO = Path(__file__).resolve().parents[2]
KBOOT = (REPO / "src/kboot.c").read_text()
DPTX_C = (REPO / "src/dcp/dptx_phy.c").read_text()
DPTX_H = (REPO / "src/dcp/dptx_phy.h").read_text()


def block(source, start, end):
    first = source.index(start)
    return source[first:source.index(end, first) + len(end)] + "\n"


CODE = PRELUDE + r'''
#include <stddef.h>
#include <stdlib.h>
#define PACKED __attribute__((packed))
#define UNUSED(x) (void)(x)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
''' + block(DPTX_H, "struct dptx_t8152_tunable {", "};") + \
    block(DPTX_H, "#define DPTX_T8152_TUNABLES", "\n") + \
    block(DPTX_C, "const struct dptx_t8152_tunable dptx_t8152_tunables[", "\n};") + \
    block(KBOOT, "struct adt_tunable_info {", "\n};") + \
    block(KBOOT, "struct acio_tunable {", "} PACKED;") + r'''
/* The ADT's dptx-phy: two rows in each group. */
static void *adt = (void *)1;
static const char *compatible;
static struct acio_tunable rows[DPTX_T8152_TUNABLES][2];
static u32 bytes[DPTX_T8152_TUNABLES];
static bool absent[DPTX_T8152_TUNABLES];
static int adt_path_offset_trace(const void *a, const char *path, int *trace)
{
    (void)a; (void)trace;
    return compatible && !strcmp(path, "/arm-io/dptx-phy") ? 1 : -1;
}
static bool adt_is_compatible(const void *a, int node, const char *c)
{
    (void)a;
    return node == 1 && !strcmp(compatible, c);
}
static int adt_get_reg(const void *a, int *trace, const char *prop, int idx, u64 *base, u64 *size)
{
    (void)a; (void)trace; (void)prop;
    assert(!idx);
    *base = 0x31a740000;
    *size = 0x10000;
    return 0;
}
static const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    (void)a;
    assert(node == 1);
    for (int i = 0; i < DPTX_T8152_TUNABLES; i++)
        if (!strcmp(name, dptx_t8152_tunables[i].name) && !absent[i]) {
            *len = bytes[i];
            return rows[i];
        }
    return NULL;
}
''' + "\n".join(definition(KBOOT, signature) for signature in (
    "static int dt_append_acio_tunable(", "static int dt_display_transaction(")) + \
    block(KBOOT, "#define T8152_DPTX_PHY_COMPAT", "\n") + "\n".join(
        definition(KBOOT, signature) for signature in (
            "static int dt_set_dptx_phy_t8152_one(", "static void dt_set_dptx_phy_t8152(")) + r'''
static void good_adt(void)
{
    compatible = "dptx-phy,t8152";
    memset(absent, 0, sizeof(absent));
    for (u32 i = 0; i < DPTX_T8152_TUNABLES; i++) {
        bytes[i] = sizeof(rows[i]);
        for (u32 k = 0; k < 2; k++)
            rows[i][k] = (struct acio_tunable){4 * k, 4, 0xff00 << k, (0x1000 + 0x100 * i) << k};
    }
}
#define PHY "/phy@31a700000"
static const fdt32_t *table(int *len)
{
    return fdt_getprop(dt, fdt_path_offset(dt, PHY), "apple,tunable-phy", len);
}
/* A tree with another machine's table, as Linux's J873g tree had one; none with @own false. */
static void phy_tree(bool own)
{
    static const u32 fixed[] = {0x1c60, 0x7fffff, 0x123456};
    dt = tree;
    fresh();
    int node = node_at("/", &PHY[1]);
    assert(!fdt_setprop_string(dt, node, "compatible", "apple,t8152-dptx-phy"));
    assert(!fdt_setprop_u32(dt, node, "apple,ufp-endpoint", 1));
    for (int i = 0; own && i < 3; i++)
        assert(!fdt_appendprop_u32(dt, node, "apple,tunable-phy", fixed[i]));
    node_at("/", "after"); /* the property grows in the middle of the tree */
}
static void expect_unchanged(const char *what)
{
    static unsigned char before[sizeof(tree)];
    for (int own = 0; own < 2; own++) {
        phy_tree(own);
        memcpy(before, tree, sizeof(tree));
        dt_set_dptx_phy_t8152();
        if (memcmp(before, tree, sizeof(tree))) {
            printf("changed: %s\n", what);
            assert(0);
        }
    }
}

int main(void)
{
    int len;

    /* Every row, in the order aura applies them, instead of the tree's or where it has none. The
     * four txd-cfg groups can be empty, as on a J873g. */
    for (int pass = 0; pass < 4; pass++) {
        bool own = pass & 1, empty = pass & 2;
        good_adt();
        for (u32 i = 0; empty && i < DPTX_T8152_TUNABLES; i++)
            if (strstr(dptx_t8152_tunables[i].name, "txd"))
                bytes[i] = 0;
        phy_tree(own);
        dt_set_dptx_phy_t8152();
        const fdt32_t *cells = table(&len);
        assert(cells && len == (empty ? 12 : 16) * 2 * 3 * 4);
        for (u32 i = 0; i < DPTX_T8152_TUNABLES; i++)
            for (u32 k = 0; k < bytes[i] / sizeof(rows[i][0]); k++, cells += 3) {
                assert(fdt32_ld(cells) == dptx_t8152_tunables[i].offset + 4 * k);
                assert(fdt32_ld(cells + 1) == 0xff00u << k);
                assert(fdt32_ld(cells + 2) == (0x1000 + 0x100 * i) << k);
            }
        assert(fdt_path_offset(dt, "/after") > 0);
        assert(fdt_getprop(dt, fdt_path_offset(dt, PHY), "apple,ufp-endpoint", NULL));
    }

    /* A tree without the PHY, such as a laptop's on the iBoot interface. */
    good_adt();
    fresh();
    static unsigned char before[sizeof(tree)];
    memcpy(before, tree, sizeof(tree));
    dt_set_dptx_phy_t8152();
    assert(!memcmp(before, tree, sizeof(tree)));

    good_adt();
    compatible = NULL;
    expect_unchanged("no PHY in the ADT");
    good_adt();
    compatible = "dptx-phy,t6050";
    expect_unchanged("another PHY in the ADT");
    good_adt();
    memset(bytes, 0, sizeof(bytes));
    expect_unchanged("no rows");
    good_adt();
    memset(absent, 1, sizeof(absent));
    expect_unchanged("no groups");

    /* One odd row, in the last group, spoils all of them. */
    enum { LAST = DPTX_T8152_TUNABLES - 1 };
    good_adt();
    bytes[LAST] -= 4;
    expect_unchanged("a row cut short");
    good_adt();
    rows[LAST][1].size = 8;
    expect_unchanged("a 64-bit register");
    good_adt();
    rows[LAST][1].offset = 0x10000 - dptx_t8152_tunables[LAST].offset;
    expect_unchanged("a register past the PHY's window");
    rows[LAST][1].offset -= 4; /* its last register is inside */
    phy_tree(true);
    dt_set_dptx_phy_t8152();
    assert(table(&len) && len == 16 * 2 * 3 * 4);
    good_adt();
    rows[LAST][1].mask = 1ULL << 32;
    expect_unchanged("a mask wider than the register");

    puts("DPTX_PHY_OK");
    return 0;
}
'''


def test_the_adt_calibration_replaces_the_trees(tmp_path):
    run(tmp_path, "t8152_dptx_phy", CODE, "DPTX_PHY_OK")


def test_copied_on_every_t8152_boot_path():
    body = definition(KBOOT, "static int dt_prepare_t8152(void)")
    minimal = body[body.index('"aurora,minimal-boot"'):body.index("dt_set_dcp_state_t8152()")]
    call = "dt_set_dptx_phy_t8152();"
    assert call not in minimal and body.count(call) == 1
    assert re.search(r"\n    " + re.escape(call) + r"\n", body)
    assert body.index(call) < body.index("dt_set_memory()") < body.index("fdt_pack(dt)")


def test_the_lanes_groups_are_a_lane_apart():
    offsets = dict(re.findall(r'\{"([a-z0-9-]+)-tunables", (0x[0-9a-f]+)\}', DPTX_C))
    assert len(offsets) == 16
    for group, first in (("asdc-txd-cfg", 0x5500), ("asdc-txspl-cfg", 0x5180),
                         ("lane-shm-regs", 0x4500)):
        assert [int(offsets[f"{group}-{lane}"], 16) for lane in range(4)] == \
            [first + 0x2800 * lane for lane in range(4)]


def test_one_table_of_groups():
    """What the kernel gets and what aura applies itself come from the same list."""
    assert DPTX_C.count("asdc-cmn-tunables") == 1 and "asdc-cmn-tunables" not in KBOOT
    applied = definition(DPTX_C, "static void dptx_t8152_apply_tunables(")
    assert "&dptx_t8152_tunables[i]" in applied
