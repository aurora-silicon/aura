# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Every root port of ANS's APCIe block gets its own four tables, all or none, never at port 0's cost."""

import shutil
import struct
import subprocess

from adt_host import ROOT, adt_blob, adt_library, strs, u32
from host_compiler import host_cc

STRIDE = 5  # reg entries per port after the host's seven (#ports 3: 7 + 3 * 5 = 22)
RC = 0x1CB0000000


def u64(*values):
    return b"".join(struct.pack("<Q", v) for v in values)


def rec(off, val, mask=0xFF, size=4):
    return struct.pack("<IIQQ", off, size, mask, val)


def regs(nports=3, port2_size=0x10000):
    out = b""
    for i in range(7 + nports * STRIDE):
        addr = RC if i == 1 else 0x1C00000000 + i * 0x100000
        size = 0x100000 if i == 0 else 0x4000 if i == 1 else 0x10000
        if i == 7 + 2 * STRIDE:
            size = port2_size
        out += u64(addr, size)
    return out


HOST = [
    "apcie-axi2af-tunables",
    "apcie-phy-tunables",
    "apcie-phy-ip-pll-tunables",
    "apcie-phy-ip-auspma-tunables",
    "apcie-cio3pllcore-tunables",
    "apcie-pcieclkgen-tunables",
]
PORT = [
    "apcie-config-tunables",
    "pcie-rc-tunables",
    "pcie-rc-gen3-shadow-tunables",
    "pcie-rc-gen4-shadow-tunables",
]


def bridge(n, base, broken=None, config_off=0x100):
    props = {}
    for i, name in enumerate(PORT):
        off = config_off if i == 0 else 0x200 + 4 * i
        props[name] = rec(off, base + i, size=8 if name == broken else 4)
    return {"name": f"pci-bridge{n}", "props": props}


def apcie_adt(bridge2=True, broken=None, nports=3, port2_size=0x10000, config_off=0x100):
    props = {"reg": regs(nports=nports or 3, port2_size=port2_size)}
    if nports is not None:
        props["#ports"] = u32(nports)
    for i, name in enumerate(HOST):
        props[name] = rec(0x10, 1 + i)
    children = [bridge(0, 0xA0)]
    if bridge2:
        children.append(bridge(2, 0xB0, broken, config_off))
    return adt_blob({
        "name": "device-tree",
        "props": {"#address-cells": u32(2), "#size-cells": u32(2)},
        "children": [{
            "name": "arm-io",
            "props": {
                "#address-cells": u32(2),
                "#size-cells": u32(2),
                "ranges": u64(0, 0, 0x2000000000),
            },
            "children": [
                {"name": "ans", "props": {"nvme-secure-bar": u32(1)}},
                {"name": "apcie", "props": props, "children": children},
            ],
        }],
    })


def c_array(name, data):
    body = ", ".join(str(b) for b in data)
    return f"static const u8 {name}[] = {{{body}}};\n"


def test_apcie_port_tables(tmp_path):
    for name in ("adt.h", "types.h"):
        shutil.copy(ROOT / "src" / name, tmp_path)

    cases = {
        "adt_full": apcie_adt(),
        "adt_no_bridge2": apcie_adt(bridge2=False),
        "adt_bad_rc": apcie_adt(broken="pcie-rc-gen4-shadow-tunables"),
        "adt_no_ports": apcie_adt(nports=None),
        "adt_port_oob": apcie_adt(nports=2),
        "adt_outside": apcie_adt(port2_size=0x4000, config_off=0x8000),
    }
    adts = "".join(c_array(name, blob) for name, blob in cases.items())
    pcie_fdt = "\n".join(
        line for line in (ROOT / "src/pcie_fdt.c").read_text().splitlines()
        if not line.startswith("#include")
    )

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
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
static int smc_write_u32(smc_dev_t *s, u32 key, u32 value) { return 0; }
static void smc_shutdown(smc_dev_t *s) {}
static int dart_set_bypass_fdt(void *dt, u32 phandle, u8 sid) { return 0; }
void *adt;
static u32 adt_size;
u32 adt_get_size(void) { return adt_size; }
''' + adts + pcie_fdt + r'''
static char blob[16384];
static void use_adt(const u8 *data, u32 len)
{
    adt = (void *)data;
    adt_size = len;
}
static void setup(bool port2)
{
    assert(!fdt_create_empty_tree(blob, 8192));
    assert(!fdt_setprop_u32(blob, 0, "#address-cells", 2));
    assert(!fdt_setprop_u32(blob, 0, "#size-cells", 2));
    int host = fdt_add_subnode(blob, 0, "pcie");
    assert(host >= 0);
    const char names[] = "config\0rc\0port0\0phy0\0port2\0phy2";
    assert(!fdt_setprop(blob, host, "reg-names", names, sizeof(names)));
    fdt32_t reg[24] = {0};
    reg[4] = cpu_to_fdt32((u32)(0x1CB0000000ULL >> 32));
    reg[5] = cpu_to_fdt32((u32)0x1CB0000000ULL);
    assert(!fdt_setprop(blob, host, "reg", reg, sizeof(reg)));
    assert(fdt_add_subnode(blob, fdt_path_offset(blob, "/pcie"), "pci@0,0") >= 0);
    if (port2)
        assert(fdt_add_subnode(blob, fdt_path_offset(blob, "/pcie"), "pci@2,0") >= 0);
}
static void expect(const char *node, const char *prop, u32 off, u32 val)
{
    int len;
    const fdt32_t *c = fdt_getprop(blob, fdt_path_offset(blob, node), prop, &len);
    if (!val) {
        assert(!c);
        return;
    }
    assert(c && len == 12);
    assert(fdt32_to_cpu(c[0]) == off && fdt32_to_cpu(c[1]) == 0xff && fdt32_to_cpu(c[2]) == val);
}
static void expect_port(const char *node, u32 base, u32 config_off)
{
    expect(node, "apple,tunable-port", config_off, base);
    expect(node, "apple,tunable-rc", 0x204, base ? base + 1 : 0);
    expect(node, "apple,tunable-rc-gen3", 0x208, base ? base + 2 : 0);
    expect(node, "apple,tunable-rc-gen4", 0x20c, base ? base + 3 : 0);
}
static void expect_host_and_port0(void)
{
    const char *host[] = {
        "apple,tunable-axi2af", "apple,tunable-phy", "apple,tunable-phy-ip-pll",
        "apple,tunable-phy-ip-auspma", "apple,tunable-cio3pll", "apple,tunable-clkgen",
    };
    for (u32 i = 0; i < 6; i++)
        expect("/pcie", host[i], 0x10, i + 1);
    expect_port("/pcie/pci@0,0", 0xa0, 0x100);
}
int main(void)
{
    /* Both ports: 6 + 4 + 4 records, port 2's from pci-bridge2 and its own window. */
    use_adt(adt_full, sizeof(adt_full));
    setup(true);
    assert(pcie_apcie_tables_fdt(blob, sizeof(blob)) == 14);
    expect_host_and_port0();
    expect_port("/pcie/pci@2,0", 0xb0, 0x100);

    /* No pci@2,0 in the DT, or no pci-bridge2 in the ADT: port 0 exactly as before. */
    setup(false);
    assert(pcie_apcie_tables_fdt(blob, sizeof(blob)) == 10);
    expect_host_and_port0();

    use_adt(adt_no_bridge2, sizeof(adt_no_bridge2));
    setup(true);
    assert(pcie_apcie_tables_fdt(blob, sizeof(blob)) == 10);
    expect_host_and_port0();
    expect_port("/pcie/pci@2,0", 0, 0);

    /*
     * Port 2 whole or not at all: a bad last table, missing #ports, port >= #ports,
     * or a record outside port 2's own window (inside port 0's) leaves port 2 out
     * and port 0 and the host whole.
     */
    const struct {
        const u8 *data;
        u32 len;
    } partial[] = {
        {adt_bad_rc, sizeof(adt_bad_rc)},
        {adt_no_ports, sizeof(adt_no_ports)},
        {adt_port_oob, sizeof(adt_port_oob)},
        {adt_outside, sizeof(adt_outside)},
    };
    for (u32 i = 0; i < ARRAY_SIZE(partial); i++) {
        use_adt(partial[i].data, partial[i].len);
        setup(true);
        assert(pcie_apcie_tables_fdt(blob, sizeof(blob)) == 10);
        expect_host_and_port0();
        expect_port("/pcie/pci@2,0", 0, 0);
    }

    /* Short FDT capacity mid-way through port 2 rolls back port 2 and keeps host + port 0. */
    use_adt(adt_full, sizeof(adt_full));
    setup(true);
    assert(pcie_apcie_tables_fdt(blob, sizeof(blob)) == 14);
    int full_size = fdt_totalsize(blob);
    setup(false);
    assert(pcie_apcie_tables_fdt(blob, sizeof(blob)) == 10);
    int port0_only = fdt_totalsize(blob);
    assert(full_size > port0_only);
    /* Give enough room for host + port 0 + pci@2,0 + part of port 2, not all 4 tables. */
    int tight = port0_only + (full_size - port0_only) * 2 / 3;
    assert(tight > port0_only && tight < full_size);
    setup(true);
    assert(!fdt_pack(blob));
    assert(pcie_apcie_tables_fdt(blob, tight) == 10);
    expect_host_and_port0();
    expect_port("/pcie/pci@2,0", 0, 0);
    return 0;
}
'''

    source = tmp_path / "apcie-port-tables.c"
    source.write_text(harness)
    binary = tmp_path / "apcie-port-tables"
    libfdt = ROOT / "src/libfdt"
    sources = [
        libfdt / (n + ".c")
        for n in (
            "fdt",
            "fdt_ro",
            "fdt_rw",
            "fdt_sw",
            "fdt_wip",
            "fdt_empty_tree",
            "fdt_check",
            "fdt_strerror",
            "fdt_addresses",
        )
    ]
    subprocess.run(
        [
            *host_cc(),
            "-D_GNU_SOURCE",
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-unused-parameter",
            "-Wno-unused-function",
            "-fsanitize=address,undefined",
            "-fno-sanitize-recover=all",
            "-I",
            str(tmp_path),
            "-I",
            str(libfdt),
            str(source),
            str(adt_library(tmp_path)),
            *map(str, sources),
            "-o",
            str(binary),
        ],
        check=True,
    )
    out = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout
    assert "port tables published for ports 0x5" in out
    assert "port 2 tables left out" in out
