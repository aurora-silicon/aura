# SPDX-License-Identifier: GPL-2.0-only
"""dt_set_nvram() moves the nvram alias to the boot NOR on the ADT's controller.

The kboot.c helpers run on a real tree, built with libfdt's sequential writer, laid out as the
T8122 J613/J615 DTs are: the boot NOR described on spi1 (disabled) and on qspi (enabled), with
the nvram alias on qspi's partition. dt_get_address() and fdt_disable_node() are the real ones.
"""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc

SPI1 = 0x2A1104000
QSPI = 0x2A1118000
QSPI_PART = "/soc/spi@2a1118000/flash@0/partitions/partition@700000"
SPI1_PART = "/soc/spi@2a1104000/flash@0/partitions/partition@700000"


CASES = [
    ("spi1-firmware", SPI1, SPI1_PART, "/soc/spi@2a1104000", "/soc/spi@2a1118000/flash@0"),
    ("qspi-firmware", QSPI, QSPI_PART, "/soc/spi@2a1118000", "/soc/spi@2a1104000/flash@0"),
    ("spi1-only", SPI1, SPI1_PART, "/soc/spi@2a1104000", None),
    ("distinct-buses", SPI1, SPI1_PART, "/soc/spi@2a1104000", "/bridge@0/spi@2a1104000/flash@0"),
    # Without a safe selection the entire tree must stay unchanged.
    ("unknown-controller", 0x2A1100000, None, None, None),
    ("ambiguous", SPI1, None, None, None),
    ("unreadable", QSPI, None, None, None),
    ("bad-label", QSPI, None, None, None),
    ("shadowed-partition", SPI1, None, None, None),
    ("shadowed-flash", QSPI, None, None, None),
    ("missing-end", SPI1, None, None, None),
    ("cut-before-second", SPI1, None, None, None),
]


@pytest.mark.parametrize("case, ctrl, alias, enabled, disabled", CASES, ids=[c[0] for c in CASES])
def test_nvram_follow_adt(tmp_path, case, ctrl, alias, enabled, disabled):
    bridge = {"distinct-buses": "bridge@0", "shadowed-partition": "soc@0",
              "shadowed-flash": "soc@0"}.get(case)
    initial = SPI1_PART if case == "spi1-only" else QSPI_PART
    if bridge:
        initial = SPI1_PART.replace("/soc/", f"/{bridge}/")
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/kboot.c").read_text()

    helper = source[source.index("#define NVRAM_START"):source.index("static int dt_set_wifi(")]
    harness = r'''
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "devicetree.h"
#include "fdt_disable.h"
#include "libfdt/libfdt.h"
#define TREE_SIZE 8192
/* devicetree.c logs through aura's printf. */
int debug_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int ret = vprintf(fmt, ap);
    va_end(ap);
    return ret;
}
#define ESP_STAGE2 1
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
static void *dt, *adt;
static int adt_path_offset_trace(const void *tree, const char *path, int *offsets)
{
    (void)tree;
    if (!strstr(path, CTRL == 0x2a1104000UL ? "/spi1/" : "/qspi/"))
        return -1;
    int trace[] = {1, 2, 3, 4, 0};
    memcpy(offsets, trace, sizeof(trace));
    return 4;
}
static int adt_get_reg(const void *tree, int *path, const char *prop, int index, u64 *a, u64 *s)
{
    (void)tree;
    assert(!strcmp(prop, "reg") && index == 0);
    if (path[2] == 0) {
        if (UNREADABLE) return -1;
        *a = CTRL;
    } else {
        *a = 0x700000;
        *s = 0xc0000;
    }
    return 0;
}
''' + helper + r'''
static void nor(void *t, const char *name, u64 base, const char *status, int part_disabled)
{
    fdt_begin_node(t, name);
    fdt_property_string(t, "compatible", "apple,test-spi");
    fdt32_t reg[4] = {cpu_to_fdt32(base >> 32), cpu_to_fdt32(base), 0, cpu_to_fdt32(0x4000)};
    fdt_property(t, "reg", reg, sizeof(reg));
    if (status)
        fdt_property_string(t, "status", status);
    fdt_property_u32(t, "#address-cells", 1);
    fdt_property_u32(t, "#size-cells", 0);
    fdt_begin_node(t, "flash@0");
    fdt_property_string(t, "compatible", "jedec,spi-nor");
    fdt_property_u32(t, "reg", 0);
    fdt_begin_node(t, "partitions");
    fdt_property_string(t, "compatible", "fixed-partitions");
    fdt_property_u32(t, "#address-cells", 1);
    fdt_property_u32(t, "#size-cells", 1);
    fdt_begin_node(t, "partition@700000");
    fdt_property(t, "label", "nvram", BAD_LABEL ? 5 : 6);
    if (part_disabled)
        fdt_property_string(t, "status", "disabled");
    fdt_end_node(t);
    fdt_begin_node(t, "partition@0");
    fdt_property_string(t, "label", "firmware");
    fdt_end_node(t);
    fdt_end_node(t);
    fdt_end_node(t);
    fdt_end_node(t);
}

static const char *status(const char *path)
{
    int node = fdt_path_offset(dt, path);
    assert(node >= 0);
    const char *s = fdt_getprop(dt, node, "status", NULL);
    return s ? s : "okay";
}

int main(void)
{
    static char tree[TREE_SIZE], before[TREE_SIZE];
    dt = tree;
    fdt_create(tree, TREE_SIZE);
    fdt_finish_reservemap(tree);
    fdt_begin_node(tree, "");
    fdt_property_u32(tree, "#address-cells", 2);
    fdt_property_u32(tree, "#size-cells", 2);
    fdt_begin_node(tree, "aliases");
    fdt_property_string(tree, "nvram", INITIAL);
    fdt_end_node(tree);
    if (BRIDGE[0]) {
        /* Same child path, translated to QSPI. /soc can also resolve to /soc@0. */
        fdt_begin_node(tree, BRIDGE);
        fdt_property_u32(tree, "#address-cells", 2);
        fdt_property_u32(tree, "#size-cells", 2);
        fdt32_t ranges[] = {cpu_to_fdt32(2), cpu_to_fdt32(0xa1104000),
                            cpu_to_fdt32(2), cpu_to_fdt32(0xa1118000), 0, cpu_to_fdt32(0x4000)};
        fdt_property(tree, "ranges", ranges, sizeof(ranges));
        nor(tree, "spi@2a1104000", 0x2a1104000ULL, "okay", 0);
        fdt_end_node(tree);
    }
    fdt_begin_node(tree, "soc");
    fdt_property_u32(tree, "#address-cells", 2);
    fdt_property_u32(tree, "#size-cells", 2);
    fdt_property(tree, "ranges", "", 0);
    nor(tree, "spi@2a1104000", 0x2a1104000ULL, BOTH ? "disabled" : "okay", 1);
    if (BOTH && !BRIDGE[0])
        nor(tree, "spi@2a1118000", AMBIGUOUS ? CTRL : 0x2a1118000ULL, "okay", 0);
    fdt_end_node(tree);
    fdt_end_node(tree);
    assert(!fdt_finish(tree));
    assert(!fdt_check_full(tree, TREE_SIZE));
    if (MISSING_END)
        fdt_set_size_dt_struct(tree, fdt_size_dt_struct(tree) - FDT_TAGSIZE);
    if (CUT_BEFORE_SECOND) {
        int second = fdt_path_offset(tree, "/soc/spi@2a1118000");
        assert(second > 0);
        fdt_set_size_dt_struct(tree, second);
    }
    assert(!fdt_pack(tree));
    assert(!fdt_open_into(tree, tree, TREE_SIZE));
    if (MISSING_END || CUT_BEFORE_SECOND)
        assert(fdt_check_full(tree, TREE_SIZE) == -FDT_ERR_TRUNCATED);
    memcpy(before, tree, TREE_SIZE);

    assert(!dt_set_nvram());

    if (UNCHANGED) {
        assert(!memcmp(before, tree, TREE_SIZE));
        return 0;
    }
    assert(!strcmp(fdt_get_alias(dt, "nvram"), ALIAS));
    int len;
    int part = fdt_path_offset(dt, "nvram"), flash;
    int ctrl = dt_nvram_partition_controller(part, &flash);
    assert(ctrl >= 0 && dt_get_address(dt, ctrl) == CTRL);
    const fdt32_t *reg = fdt_getprop(dt, part, "reg", &len);
    assert(reg && len == 8 && fdt32_ld(reg) == 0x700000 && fdt32_ld(reg + 1) == 0xc0000);
    assert(!strcmp(status(ALIAS), "okay"));
    assert(!strcmp(status(ENABLED), "okay"));
    assert(!strcmp(status(ENABLED "/flash@0"), "okay"));
    if (DISABLED[0])
        assert(strcmp(status(DISABLED), "okay"));
    else
        assert(fdt_path_offset(dt, "/soc/spi@2a1104000/flash@0") >= 0);
    return 0;
}
'''
    binary = tmp_path / "nvram-follow-adt"
    q = lambda s: f'"{s or ""}"'
    subprocess.run(
        host_cc() + [
         "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-Wno-format", "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined",
         f"-DBRIDGE={q(bridge)}", f"-DINITIAL={q(initial)}",
         f"-DMISSING_END={int(case == 'missing-end')}",
         f"-DCUT_BEFORE_SECOND={int(case == 'cut-before-second')}",
         f"-DAMBIGUOUS={int(case == 'ambiguous')}", f"-DUNREADABLE={int(case == 'unreadable')}",
         f"-DBAD_LABEL={int(case == 'bad-label')}", f"-DBOTH={int(case != 'spi1-only')}",
         f"-DCTRL={ctrl:#x}ULL", f"-DALIAS={q(alias)}",
         f"-DENABLED={q(enabled)}", f"-DDISABLED={q(disabled)}", f"-DUNCHANGED={int(alias is None)}",
         f"-I{repo / 'src'}", "-x", "c", "-", "-x", "none",
         *(str(repo / f) for f in ("src/devicetree.c", "src/fdt_disable.c",
                                   "src/libfdt/fdt.c", "src/libfdt/fdt_ro.c",
                                   "src/libfdt/fdt_rw.c", "src/libfdt/fdt_wip.c",
                                   "src/libfdt/fdt_sw.c", "src/libfdt/fdt_strerror.c",
                                   "src/libfdt/fdt_addresses.c", "src/libfdt/fdt_check.c")),
         "-o", str(binary)],
        input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True, env={"ASAN_OPTIONS": "detect_leaks=0"})
