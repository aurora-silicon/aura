# SPDX-License-Identifier: GPL-2.0-only
"""dt_nvram_follow_adt() moves the nvram alias to the boot NOR on the ADT's controller.

The kboot.c helpers run on a real tree, built with libfdt's sequential writer, laid out as the
T8122 J613/J615 DTs are: the boot NOR described on spi1 (disabled) and on qspi (enabled), with
the nvram alias on qspi's partition. dt_get_address() and fdt_disable_node() are the real ones.
"""

from pathlib import Path
import subprocess

import pytest

SPI1 = 0x2A1104000
QSPI = 0x2A1118000
QSPI_PART = "/soc/spi@2a1118000/flash@0/partitions/partition@700000"
SPI1_PART = "/soc/spi@2a1104000/flash@0/partitions/partition@700000"


@pytest.mark.parametrize("both, ctrl, alias, enabled, disabled, unchanged", [
    # The ADT has the NOR on spi1 (J615, older system firmware): spi1 takes over, qspi's goes.
    (True, SPI1, SPI1_PART, "/soc/spi@2a1104000", "/soc/spi@2a1118000/flash@0", False),
    # The ADT has it on qspi (J613/J615, system firmware 27.2): qspi stays, spi1's flash goes.
    (True, QSPI, QSPI_PART, "/soc/spi@2a1118000", "/soc/spi@2a1104000/flash@0", False),
    # A controller no partition sits on: the tree is left exactly as it was.
    (True, 0x2A1100000, QSPI_PART, None, None, True),
    # One NOR, on spi1 (M1/M2/M3 boards): the alias already points there; nothing is disabled.
    (False, SPI1, SPI1_PART, "/soc/spi@2a1104000", None, False),
], ids=["spi1-firmware", "qspi-firmware", "unknown-controller", "spi1-only"])
def test_nvram_follow_adt(tmp_path, both, ctrl, alias, enabled, disabled, unchanged):
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/kboot.c").read_text()

    def definition(start_text, terminator):
        begin = source.index(start_text)
        return source[begin:source.index(terminator, begin) + len(terminator)]

    helper = "\n".join((
        definition("#define NVRAM_DT_MAX_FLASHES", "\n\n"),
        definition("static int dt_nvram_partition_controller(", "\n}"),
        definition("static void dt_nvram_follow_adt(", "\n}"),
    ))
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
static void *dt;
''' + helper + r'''
static void nor(void *t, const char *name, const char *status, int part_disabled)
{
    fdt_begin_node(t, name);
    fdt_property_string(t, "compatible", "apple,test-spi");
    fdt_property_u64(t, "reg", 0);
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
    fdt_property_string(t, "label", "nvram");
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

/* reg is written after the fact: fdt_property_u64 above only reserves the two cells. */
static void set_reg(void *t, const char *path, unsigned long long base)
{
    fdt32_t reg[4] = {cpu_to_fdt32(base >> 32), cpu_to_fdt32(base), 0, cpu_to_fdt32(0x4000)};
    int node = fdt_path_offset(t, path);
    assert(node >= 0 && !fdt_setprop(t, node, "reg", reg, sizeof(reg)));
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
    fdt_property_string(tree, "nvram", BOTH ? "''' + QSPI_PART + r'''" : "''' + SPI1_PART + r'''");
    fdt_end_node(tree);
    fdt_begin_node(tree, "soc");
    fdt_property_u32(tree, "#address-cells", 2);
    fdt_property_u32(tree, "#size-cells", 2);
    fdt_property(tree, "ranges", "", 0);
    nor(tree, "spi@2a1104000", BOTH ? "disabled" : "okay", 1);
    if (BOTH)
        nor(tree, "spi@2a1118000", "okay", 0);
    fdt_end_node(tree);
    fdt_end_node(tree);
    fdt_finish(tree);
    assert(!fdt_open_into(tree, tree, TREE_SIZE));
    set_reg(tree, "/soc/spi@2a1104000", 0x2a1104000ULL);
    if (BOTH)
        set_reg(tree, "/soc/spi@2a1118000", 0x2a1118000ULL);
    memcpy(before, tree, TREE_SIZE);

    dt_nvram_follow_adt(CTRL);

    if (UNCHANGED) {
        assert(!memcmp(before, tree, TREE_SIZE));
        return 0;
    }
    assert(!strcmp(fdt_get_alias(dt, "nvram"), ALIAS));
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
        ["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-Wno-format", "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined",
         f"-DBOTH={int(both)}", f"-DCTRL={ctrl:#x}ULL", f"-DALIAS={q(alias)}",
         f"-DENABLED={q(enabled)}", f"-DDISABLED={q(disabled)}", f"-DUNCHANGED={int(unchanged)}",
         f"-I{repo / 'src'}", "-x", "c", "-", "-x", "none",
         *(str(repo / f) for f in ("src/devicetree.c", "src/fdt_disable.c",
                                   "src/libfdt/fdt.c", "src/libfdt/fdt_ro.c",
                                   "src/libfdt/fdt_rw.c", "src/libfdt/fdt_wip.c",
                                   "src/libfdt/fdt_sw.c", "src/libfdt/fdt_strerror.c",
                                   "src/libfdt/fdt_addresses.c")),
         "-o", str(binary)],
        input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True, env={"ASAN_OPTIONS": "detect_leaks=0"})
