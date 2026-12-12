# SPDX-License-Identifier: GPL-2.0-only
"""Compare every port write with the original three bring-up sequences."""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc


@pytest.fixture(scope="module")
def reset_trace(tmp_path_factory):
    src = Path(__file__).resolve().parents[2] / "src"
    source = (src / "pcie.c").read_text()
    start = source.index("void pcie_reset_port(")
    end = source.index("\n}", start) + 2
    harness = r'''
#include <stdio.h>
#include "pcie_port.h"

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define PORT_BASE 0x390028000ULL
static void write32(u64 addr, u32 value)
{
    printf("%llx %x\n", (unsigned long long)(addr - PORT_BASE), value);
}

''' + source[start:end] + r'''

int main(void)
{
    const enum pcie_port_layout layouts[] = {
        PCIE_PORT_MSI, PCIE_PORT_MSI_GE, PCIE_PORT_RID_MSI, PCIE_PORT_RID_MSI_GE,
        PCIE_PORT_GP_GEN4, PCIE_PORT_GP_GEN5,
    };
    for (size_t i = 0; i < ARRAY_SIZE(layouts); i++) {
        pcie_reset_port(PORT_BASE, layouts[i]);
        puts("-");
    }
}
'''
    exe = tmp_path_factory.mktemp("pcie-port-reset") / "reset"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
         "-iquote", str(src), "-x", "c", "-", "-o", str(exe)],
        input=harness, text=True, check=True,
    )
    out = subprocess.check_output([str(exe)], text=True)
    traces = out.split("-\n")
    assert len(traces) == 7 and traces[-1] == ""
    return [
        [tuple(int(v, 16) for v in line.split()) for line in trace.splitlines()]
        for trace in traces[:-1]
    ]


@pytest.mark.parametrize("index, has_rid, ge", [
    (0, False, False), (1, False, True), (2, True, False), (3, True, True),
])
def test_controller_port_reset(reset_trace, index, has_rid, ge):
    writes = [
        (0x088, 0x110), (0x100, 0xffffffff), (0x148, 0xffffffff), (0x210, 0xffffffff),
        (0x080, 0), (0x084, 0), (0x104, 0xfffffff0 if has_rid else 0x7fffffff),
        (0x124, 0x100), (0x16c, 0), (0x13c, 0x10), (0x800, 0x100100),
        (0x808, 0x1000ff), (0x82c, 0),
    ]
    if has_rid:
        writes.extend((0x3000 + 4 * i, 0) for i in range(16))
    writes.extend((0x3800 + 4 * i, 0) for i in range(512))
    if not has_rid:
        writes.append((0x397c, 0))
    writes.extend([
        (0x130, 0x3000008 if ge else 0x3000000), (0x140, 0x10),
        (0x144, 0x253770), (0x21c, 0), (0x834, 0),
    ])
    if ge or has_rid:
        writes.append((0x83c, 0))
    assert reset_trace[index] == writes


def test_gp_gen4_port_reset(reset_trace):
    assert reset_trace[4] == [
        (0x088, 0x110), (0x148, 0xffffffff), (0x210, 0xffffffff), (0x084, 0),
        (0x104, 0xfffffff0), (0x124, 0x100), (0x16c, 0), (0x13c, 0),
        (0x800, 0x100100), (0x808, 0x1001ff), (0x82c, 0x10000), (0x130, 0x3020000),
        (0x140, 0x10), (0x144, 0x253770), (0x834, 0), (0x83c, 0),
    ]


def test_gp_gen5_port_reset(reset_trace):
    assert reset_trace[5] == [
        (0x088, 0x110), (0x100, 0xffffffff), (0x148, 0xffffffff), (0x210, 0xffffffff),
        (0x080, 0), (0x084, 0), (0x104, 0xffffffff), (0x124, 0x100),
        (0x16c, 0), (0x13c, 0), (0x800, 0x100100), (0x808, 0x1001ff),
        (0x82c, 0x10000), (0x130, 0x3020000), (0x140, 0x10), (0x144, 0x253770),
        (0x21c, 0), (0x834, 0), (0x83c, 0),
    ]
