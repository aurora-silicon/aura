# SPDX-License-Identifier: MIT
"""Exercise SPI fixups with real libfdt address translation and synthetic ADT buses."""

from pathlib import Path
import subprocess

from host_compiler import host_cc
from test_siliconforest_handoff import definition


def test_spi_peripherals(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/kboot.c").read_text()
    harness = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "adt.h"
#include "devicetree.h"

#define bail(...) return -1
#define BASE 0x385100000ULL
static unsigned char blob[4096];
static void *dt = blob;
void *adt;
static int count = 3;
static const char *names[] = {"other", "spi0", "spi3"};
static u64 addresses[] = {0, BASE, BASE + 0xc000};
static int touch = 2, bar = 3;
static u32 size = 3;
int debug_printf(const char *fmt, ...) { (void)fmt; return 0; }
int adt_path_offset(const void *tree, const char *path)
{
    assert(tree == adt && !strcmp(path, "/arm-io"));
    return count < 0 ? -1 : 10;
}
int adt_get_child_count(const void *tree, int node)
{
    assert(tree == adt && node == 10);
    return count;
}
int adt_first_child_offset(const void *tree, int node)
{
    assert(tree == adt && node == 10);
    return 1;
}
int adt_next_sibling_offset(const void *tree, int node)
{
    assert(tree == adt);
    return node < 3 ? node + 1 : -1;
}
const char *adt_get_name(const void *tree, int node)
{
    assert(tree == adt && node >= 1 && node <= 3);
    return names[node - 1];
}
int adt_get_reg(const void *tree, int *path, const char *prop, int index, u64 *addr, u64 *span)
{
    assert(tree == adt && path[0] == 10 && !path[2]);
    assert(!strcmp(prop, "reg") && !index && !span);
    *addr = addresses[path[1] - 1];
    return *addr ? 0 : -1;
}
int adt_subnode_offset(const void *tree, int bus, const char *name)
{
    assert(tree == adt);
    if (!strcmp(name, "touch-bar")) return bus == bar ? 12 : -1;
    assert(!strcmp(name, "multi-touch"));
    return bus == touch ? 11 : -1;
}
const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    assert(tree == adt && !strcmp(name, "multi-touch-calibration"));
    assert(node == 11 || node == 12);
    *len = size;
    return node == 11 ? "a.b" : "c.d";
}
''' + "\n".join(definition(source, name) for name in
                ("dt_adt_spi_bus", "dt_set_multitouch", "dt_disable_missing_touch_id")) + r'''
static int setup(u32 offset, const char *status)
{
    assert(!fdt_create_empty_tree(dt, sizeof(blob)));
    assert(!fdt_setprop_u32(dt, 0, "#address-cells", 2));
    int aliases = fdt_add_subnode(dt, 0, "aliases");
    assert(aliases >= 0 && !fdt_setprop_string(dt, aliases, "touchbar0", "/soc/spi@0/device@0"));
    int soc = fdt_add_subnode(dt, 0, "soc");
    assert(soc >= 0 && !fdt_setprop_u32(dt, soc, "#address-cells", 1));
    assert(!fdt_setprop_u32(dt, soc, "#size-cells", 1));
    fdt32_t ranges[] = {0, cpu_to_fdt32(BASE >> 32), cpu_to_fdt32((u32)BASE), cpu_to_fdt32(0x10000)};
    assert(!fdt_setprop(dt, soc, "ranges", ranges, sizeof(ranges)));
    int bus = fdt_add_subnode(dt, soc, "spi@0");
    fdt32_t reg[] = {cpu_to_fdt32(offset), cpu_to_fdt32(0x4000)};
    assert(bus >= 0 && !fdt_setprop(dt, bus, "reg", reg, sizeof(reg)));
    assert(!fdt_setprop_u32(dt, bus, "#address-cells", 1));
    assert(!fdt_setprop_u32(dt, bus, "#size-cells", 0));
    assert(!fdt_setprop_string(dt, bus, "status", status));
    int child = fdt_add_subnode(dt, bus, "device@0");
    assert(child >= 0 && !fdt_setprop_u32(dt, child, "reg", 0));
    return child;
}
static void calibration(const char *expected)
{
    assert(!dt_set_multitouch());
    int len;
    const char *cal = fdt_getprop(dt, fdt_path_offset(dt, "touchbar0"), "apple,z2-cal-blob", &len);
    if (expected) assert(cal && len == 3 && !memcmp(cal, expected, 3));
    else assert(!cal);
}
static void sensor(const char *status)
{
    assert(!dt_disable_missing_touch_id());
    int bus = fdt_path_offset(dt, "/soc/spi@0");
    assert(!strcmp(fdt_getprop(dt, bus, "status", NULL), status));
}
int main(void)
{
    setup(0, "okay"); calibration("a.b");
    setup(0xc000, "okay"); calibration("c.d");
    setup(0x8000, "okay"); calibration(NULL);
    bar = 2; setup(0, "okay"); calibration(NULL); /* conflicting children */
    touch = 0; setup(0, "okay"); calibration("c.d"); /* either name on any bus */
    size = 0; setup(0, "okay"); calibration(NULL);
    size = 3;
    int child = setup(0, "okay");
    assert(!fdt_setprop_u32(dt, child, "reg", 1));
    calibration(NULL);
    addresses[2] = BASE; setup(0, "okay"); calibration(NULL); /* ambiguous controller */
    addresses[2] = BASE + 0xc000;

    child = setup(0x8000, "okay");
    sensor("okay"); /* no fingerprint node */
    assert(!fdt_setprop_string(dt, child, "compatible", "apple,mesa-fingerprint"));
    count = -1; assert(dt_disable_missing_touch_id() == -1);
    count = 4; sensor("okay"); /* truncated traversal */
    count = 3;
    addresses[2] = 0; sensor("okay"); /* unreadable is not absent */
    addresses[2] = BASE + 0x8000; sensor("okay"); /* present under another SPI number */
    addresses[2] = BASE + 0xc000; sensor("disabled");
    child = setup(0x8000, "reserved");
    assert(!fdt_setprop_string(dt, child, "compatible", "apple,mesa-fingerprint"));
    sensor("reserved");
    child = setup(0x8000, "okay");
    assert(!fdt_setprop_string(dt, child, "compatible", "apple,mesa-fingerprint"));
    assert(fdt_add_subnode(dt, fdt_parent_offset(dt, child), "other@1") >= 0);
    sensor("okay");
    return 0;
}
'''
    binary = tmp_path / "spi-peripherals"
    sources = ("fdt", "fdt_addresses", "fdt_check", "fdt_empty_tree", "fdt_ro",
               "fdt_rw", "fdt_strerror", "fdt_sw", "fdt_wip")
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined",
                    "-I", str(repo / "src"), "-x", "c", "-", str(repo / "src/devicetree.c"),
                    *(str(repo / f"src/libfdt/{name}.c") for name in sources), "-o", str(binary)],
                   input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)
