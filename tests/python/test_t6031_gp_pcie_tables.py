# SPDX-License-Identifier: GPL-2.0-only
"""Exercise split GP/GE publication with the production ADT parser and libfdt.

The default inputs are synthetic. T6031_ADT optionally supplies a local ADT for
the same checks. T6031_LEGACY_DTB additionally checks an unextended host tree.
"""

import os
import shutil
import struct
import subprocess

import pytest

from adt_host import ROOT, adt_blob, adt_library, strs, u32
from host_compiler import host_cc

LIVE = os.environ.get("T6031_ADT")
LEGACY = os.environ.get("T6031_LEGACY_DTB")


def u64(*values):
    return b"".join(struct.pack("<Q", v) for v in values)


def rec(*records):
    return b"".join(struct.pack("<IIQQ", off, 4, mask, val) for off, mask, val in records)


# Synthetic windows with distinct high address cells for GP and GE at indices 4 and 5.
REGS = [(0x100000000 + i * 0x10000, 0x1000) for i in range(8)]
REGS[5] = (REGS[4][0] + (1 << 32), REGS[4][1])


def synthetic_adt(far=False, wide=False, missing=False, compatible="apcie,t6031"):
    tables = {
        "apcie-gp-axi2af-tunables": rec((0, 0xff, 1), (0xffc, 0xff, 2)),
        "apcie-ge-axi2af-tunables": rec((0, 0xff, 3), (0xffc, 0xff, 4)),
        "apcie-cio3pllcore-tunables": rec((4, 0xff, 5)),
        "apcie-pcieclkgen-tunables": rec((0x1000 if far else 0xffc, 0xff, 6)),
        "apcie-phy-ip-pll-tunables": rec((8, 0xff, 7)),
        "apcie-phy-ip-auspma-tunables": rec((12, 0xff, 8), (16, 0xff, 9)),
    }
    if missing:
        del tables["apcie-gp-axi2af-tunables"]
    if wide:
        tables["apcie-cio3pllcore-tunables"] = struct.pack("<IIQQ", 4, 8, 0xff, 5)
    apcie0 = {"compatible": strs(compatible),
              "reg": b"".join(u64(a, s) for a, s in REGS), **tables}
    return adt_blob({"name": "device-tree", "props": {
        "#address-cells": u32(2), "#size-cells": u32(2)}, "children": [{"name": "arm-io", "props": {
        "#address-cells": u32(2), "#size-cells": u32(2), "ranges": u64(0, 0, 0x2000000000)},
        "children": [{"name": "apcie0", "props": apcie0},
                     {"name": "ans", "props": {"compatible": strs("iop,ascwrap-v4")}}]}]})


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "libfdt.h"
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
typedef int smc_dev_t;
static smc_dev_t smc;
static smc_dev_t *smc_init(void) { return &smc; }
static int smc_write_u32(smc_dev_t *s, u32 key, u32 value) { return -1; }
static void smc_shutdown(smc_dev_t *s) {}
static int dart_set_bypass_fdt(void *dt, u32 phandle, u8 sid) { return -1; }
void *adt;
static u32 adt_size;
u32 adt_get_size(void) { return adt_size; }
''' + "\n".join(line for line in (ROOT / "src/pcie_fdt.c").read_text().splitlines()
                if not line.startswith("#include")) + r'''

/* The DT host's windows: "rc" and the GP windows, at the ADT's reg[] unless moved. */
static const struct { const char *name; int reg; } win[] = {
    {"config", 0}, {"rc", 1}, {"phy-ip", 3}, {"axi2af", 4}, {"cio3pll", 6}, {"clkgen", 7},
};
static const char *props[] = {"apple,tunable-axi2af", "apple,tunable-cio3pll",
                              "apple,tunable-clkgen", "apple,tunable-phy-ip-pll",
                              "apple,tunable-phy-ip-auspma"};
static const char *adt_props[] = {"apcie-gp-axi2af-tunables", "apcie-cio3pllcore-tunables",
                                  "apcie-pcieclkgen-tunables", "apcie-phy-ip-pll-tunables",
                                  "apcie-phy-ip-auspma-tunables"};

/* skip: a window the DT leaves out; ge: axi2af at the GE window; claim: a sleep node's status */
static void setup(void *dt, const char *skip, bool ge, const char *claim)
{
    int path[8];
    assert(adt_path_offset_trace(adt, "/arm-io/apcie0", path) >= 0);
    assert(!fdt_create_empty_tree(dt, 65536));
    assert(!fdt_setprop_u32(dt, 0, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, 0, "#size-cells", 2));
    int soc = fdt_add_subnode(dt, 0, "soc");
    assert(soc >= 0 && !fdt_setprop_u32(dt, soc, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, soc, "#size-cells", 2));
    int host = fdt_add_subnode(dt, soc, "pcie@100000000");
    assert(host >= 0 && !fdt_setprop_string(dt, host, "compatible", "apple,t6031-pcie"));
    for (size_t i = 0; i < ARRAY_SIZE(win); i++) {
        u64 a, s;
        fdt64_t cells[2];
        if (skip && !strcmp(skip, win[i].name))
            continue;
        assert(adt_get_reg(adt, path, "reg", ge && win[i].reg == 4 ? 5 : win[i].reg, &a, &s) >= 0);
        fdt64_st(&cells[0], a);
        fdt64_st(&cells[1], s);
        assert(!fdt_appendprop(dt, host, "reg", cells, sizeof(cells)));
        assert(!fdt_appendprop_string(dt, host, "reg-names", win[i].name));
    }
    assert(!fdt_setprop_u32(dt, host, "phandle", 128));
    if (claim) {
        int sleep = fdt_add_subnode(dt, soc, "sleep");
        assert(sleep >= 0 && !fdt_setprop_u32(dt, sleep, "apple,pcie-host", 128));
        assert(!fdt_setprop_string(dt, sleep, "status", claim));
    }
    assert(!fdt_pack(dt));
}

static int check_published(void *dt)
{
    int host = fdt_path_offset(dt, "/soc/pcie@100000000"), total = 0, len;
    int adt_node = adt_path_offset(adt, "/arm-io/apcie0");
    u32 alen;
    for (size_t i = 0; i < ARRAY_SIZE(props); i++) {
        const fdt32_t *c = fdt_getprop(dt, host, props[i], &len);
        const struct pcie_adt_tunable *t = adt_getprop(adt, adt_node, adt_props[i], &alen);
        assert(c && t && alen && !(alen % sizeof(*t)));
        assert(len == (int)(alen / sizeof(*t) * 12));
        for (u32 j = 0; j < alen / sizeof(*t); j++)
            assert(fdt32_to_cpu(c[3 * j]) == t[j].offset &&
                   fdt32_to_cpu(c[3 * j + 1]) == t[j].mask &&
                   fdt32_to_cpu(c[3 * j + 2]) == t[j].value);
        printf("%s %u records\n", props[i], (unsigned)(alen / sizeof(*t)));
        total += alen / sizeof(*t);
    }
    /* No generic PHY table in this ADT, and the GE one under no name: five tables in all. */
    assert(!adt_getprop(adt, adt_node, "apcie-phy-tunables", NULL));
    size_t n = 0;
    for (int p = fdt_first_property_offset(dt, host); p >= 0; p = fdt_next_property_offset(dt, p)) {
        const char *name;
        fdt_getprop_by_offset(dt, p, &name, NULL);
        n += !strncmp(name, "apple,tunable-", 14);
    }
    assert(n == ARRAY_SIZE(props));
    return total;
}

static void *load(const char *path, u32 *size)
{
    FILE *f = fopen(path, "rb");
    assert(f && !fseek(f, 0, SEEK_END));
    long n = ftell(f);
    void *buf = malloc(n);
    assert(buf && !fseek(f, 0, SEEK_SET) && fread(buf, 1, n, f) == (size_t)n);
    fclose(f);
    *size = n;
    return buf;
}

int main(int argc, char **argv)
{
    static char dt[65536], before[65536];
    adt = load(argv[1], &adt_size);

    if (!strcmp(argv[2], "legacy")) {
        u32 len;
        void *tree = load(argv[3], &len);
        int path[8];
        assert(!fdt_check_full(tree, len));
        assert(adt_path_offset_trace(adt, "/arm-io/apcie0", path) >= 0);
        int host = pcie_apcie_host(tree, path);
        assert(host >= 0 && !fdt_node_check_compatible(tree, host, "apple,t6031-pcie"));
        assert(fdt_stringlist_search(tree, host, "reg-names", "axi2af") == -FDT_ERR_NOTFOUND);
        void *copy = malloc(len + sizeof(dt));
        assert(copy);
        memcpy(copy, tree, len);
        assert(!pcie_gp_tables_fdt(copy, len + sizeof(dt)) && !memcmp(tree, copy, len));
        assert(!pcie_os_restores_host_fdt(copy, "/arm-io/apcie0"));
        free(tree);
        free(copy);
        puts("Legacy DT unchanged");
        return 0;
    }

    if (!strcmp(argv[2], "refused")) {
        /* Incompatible or incomplete source data leaves the DT untouched. */
        setup(dt, NULL, false, NULL);
        memcpy(before, dt, sizeof(dt));
        assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0 && !memcmp(before, dt, sizeof(dt)));
        puts("T6031 GP refused");
        return 0;
    }

    /* A matching RC address alone does not identify the GP host. */
    setup(dt, NULL, false, NULL);
    int host = fdt_path_offset(dt, "/soc/pcie@100000000");
    assert(!fdt_setprop_string(dt, host, "compatible", "apple,t6030-pcie"));
    memcpy(before, dt, sizeof(dt));
    assert(!pcie_apcie_tables_fdt(dt, sizeof(dt)) && !memcmp(before, dt, sizeof(dt)));

    setup(dt, NULL, false, NULL);
    host = fdt_path_offset(dt, "/soc/pcie@100000000");
    fdt32_t *reg = fdt_getprop_w(dt, host, "reg", NULL);
    assert(reg);
    /* A different RC base or a short RC or GP window cannot identify this layout. */
    for (size_t i = 1; i < ARRAY_SIZE(win); i++) {
        int cell = 4 * i + 3;
        fdt32_t saved = reg[cell];
        reg[cell] = cpu_to_fdt32(4);
        memcpy(before, dt, sizeof(dt));
        assert(!pcie_apcie_tables_fdt(dt, sizeof(dt)) && !memcmp(before, dt, sizeof(dt)));
        reg[cell] = saved;
    }
    reg[5] ^= cpu_to_fdt32(0x1000);
    memcpy(before, dt, sizeof(dt));
    assert(!pcie_apcie_tables_fdt(dt, sizeof(dt)) && !memcmp(before, dt, sizeof(dt)));

    setup(dt, NULL, false, NULL);
    memcpy(before, dt, sizeof(dt));
    assert(pcie_gp_tables_fdt(dt, fdt_totalsize(dt)) < 0 && !memcmp(before, dt, sizeof(dt)));

    /* A legacy tree without axi2af needs neither staging nor spare capacity. */
    setup(dt, "axi2af", false, NULL);
    memcpy(before, dt, sizeof(dt));
    assert(!pcie_gp_tables_fdt(dt, 0) && !memcmp(before, dt, sizeof(dt)));

    /* Every GP table, whole, under the T6030 names. */
    setup(dt, NULL, false, NULL);
    assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0);
    printf("T6031 GP OK, %d records\n", check_published(dt));

    /* A DT host without one of the windows, or with axi2af at the GE window: nothing. */
    for (size_t i = 1; i < ARRAY_SIZE(win); i++) {
        setup(dt, win[i].name, false, NULL);
        memcpy(before, dt, sizeof(dt));
        assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0 && !memcmp(before, dt, sizeof(dt)));
    }
    setup(dt, NULL, true, NULL);
    memcpy(before, dt, sizeof(dt));
    assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0 && !memcmp(before, dt, sizeof(dt)));

    /* The OS restores /arm-io/apcie0's host only when an enabled node names it. */
    setup(dt, NULL, false, NULL);
    assert(!pcie_os_restores_host_fdt(dt, "/arm-io/apcie0"));
    setup(dt, NULL, false, "disabled");
    assert(!pcie_os_restores_host_fdt(dt, "/arm-io/apcie0"));
    setup(dt, NULL, false, "okay");
    assert(pcie_os_restores_host_fdt(dt, "/arm-io/apcie0"));
    assert(!pcie_os_restores_host_fdt(dt, "/arm-io/apcie"));
    puts("T6031 os-restores OK");
    return 0;
}
'''


@pytest.fixture(scope="module")
def harness(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("t6031_gp")
    src = tmp / "src"
    src.mkdir()
    for f in ("adt.h", "types.h"):
        shutil.copy(ROOT / "src" / f, src / f)
    source = tmp / "t6031_gp.c"
    source.write_text(HARNESS)
    binary = tmp / "t6031_gp"
    libfdt = ROOT / "src/libfdt"
    sources = [libfdt / name for name in (
        "fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_wip.c", "fdt_sw.c", "fdt_strerror.c",
        "fdt_empty_tree.c", "fdt_addresses.c", "fdt_check.c")]
    subprocess.run([*host_cc(), "-D_GNU_SOURCE", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-function", "-Wno-unused-parameter",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", str(src), "-I", str(libfdt), str(source), *map(str, sources),
                    str(adt_library(tmp)), "-o", str(binary)], check=True)
    return tmp, binary


def run(binary, adt, mode="publish"):
    result = subprocess.run([str(binary), str(adt), mode], capture_output=True, text=True,
                            timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout


def test_t6031_gp_tables_synthetic(harness):
    tmp, binary = harness
    adt = tmp / "t6031.adt"
    adt.write_bytes(synthetic_adt())
    out = run(binary, adt)
    assert "T6031 GP OK, 7 records" in out and "T6031 os-restores OK" in out
    for name, kw in (("far", dict(far=True)), ("wide", dict(wide=True)),
                     ("ge-only", dict(missing=True)), ("other", dict(compatible="apcie,t60310"))):
        bad = tmp / f"t6031-{name}.adt"
        bad.write_bytes(synthetic_adt(**kw))
        assert "T6031 GP refused" in run(binary, bad, "refused")


@pytest.mark.skipif(not LIVE, reason="no live T6031 ADT (T6031_ADT)")
def test_t6031_gp_tables_live(harness):
    _tmp, binary = harness
    out = run(binary, LIVE)
    assert "T6031 GP OK" in out and "T6031 os-restores OK" in out


@pytest.mark.skipif(not LIVE or not LEGACY, reason="need T6031_ADT and T6031_LEGACY_DTB")
def test_t6031_legacy_tree_unchanged(harness):
    _, binary = harness
    result = subprocess.run([str(binary), LIVE, "legacy", LEGACY], check=True,
                            capture_output=True, text=True, timeout=60)
    assert "Legacy DT unchanged" in result.stdout
