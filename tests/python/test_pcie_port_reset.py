# SPDX-License-Identifier: GPL-2.0-only
"""Compare every port write in ESP Stage 2 against the preserved Stage 1 sequences."""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc


def guarded_block(text, marker):
    pos = text.index(marker)
    start = text.rindex("#if", 0, pos)
    return text[start:text.index("#endif", pos) + len("#endif")]


@pytest.fixture(scope="module")
def reset_traces(tmp_path_factory):
    src = Path(__file__).resolve().parents[2] / "src"
    controller = (src / "pcie.c").read_text()
    gen4 = (src / "pcie_t8142.c").read_text()
    gen5 = (src / "pcie_t6050.c").read_text()

    stage_b = gen5[gen5.index("static int stage_b("):]
    gen5_reset = "\n".join([
        guarded_block(stage_b, "static const u32 table[][2]"),
        guarded_block(stage_b, "pcie_reset_port(p2,"),
    ])

    # Include the actual layout selection at each call site. A direct test of
    # pcie_reset_port alone would miss a caller selecting the wrong layout.
    harness = r'''
#include <stdio.h>
#include "pcie_port.h"

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define PORT_BASE 0x390028000ULL
static void write32(u64 addr, u32 value)
{
    printf("%llx %x\n", (unsigned long long)(addr - PORT_BASE), value);
}
''' + guarded_block(controller, "void pcie_reset_port(") + r'''

enum { APCIE_T602X, APCIE_T8122, APCIE_T8132, APCIE_T6031, APCIE_T8140, APCIE_T81XX };
enum { APCIE, APCIE_GE };
static void reset_controller(int type, int compat, int controller)
{
    const struct regs { int type, compat; } regs = {type, compat};
    const struct port_state { const struct regs *pcie_regs; u64 port_base[1]; }
        local = {&regs, {PORT_BASE}}, *state = &local;
    int port = 0;
''' + guarded_block(controller, "pcie_reset_port(state->port_base") + r'''
    puts("-");
}

static void reset_gen4(u64 port)
{
''' + guarded_block(gen4, "pcie_reset_port(port,") + r'''
    puts("-");
}

static void reset_gen5(u64 p2)
{
''' + gen5_reset + r'''
    puts("-");
}

int main(void)
{
    reset_controller(APCIE_T602X, APCIE_T602X, APCIE);
    reset_controller(APCIE_T602X, APCIE_T602X, APCIE_GE);
    reset_controller(APCIE_T8122, APCIE_T8122, APCIE);
    reset_controller(APCIE_T8122, APCIE_T8122, APCIE_GE);
    reset_gen4(PORT_BASE);
    reset_gen5(PORT_BASE);
    reset_controller(APCIE_T8132, APCIE_T8122, APCIE);
    reset_controller(APCIE_T6031, APCIE_T8122, APCIE);
    reset_controller(APCIE_T8140, APCIE_T8140, APCIE);
    reset_controller(APCIE_T81XX, APCIE_T81XX, APCIE);
}
'''
    folder = tmp_path_factory.mktemp("pcie-port-reset")

    def record(name, *flags):
        exe = folder / name
        subprocess.run(
            [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", *flags,
             "-iquote", str(src), "-x", "c", "-", "-o", str(exe)],
            input=harness, text=True, check=True,
        )
        out = subprocess.check_output([str(exe)], text=True)
        traces = out.split("-\n")
        assert len(traces) == 11 and traces[-1] == ""
        return [trace.splitlines() for trace in traces[:-1]]

    return record("stage1"), record("stage2", "-DESP_STAGE2=1")


@pytest.mark.parametrize("index, count", enumerate([531, 532, 547, 547, 16, 19, 547, 547, 547, 0]),
                         ids=["msi", "msi-ge", "rid-msi", "rid-msi-ge", "gp4", "gp5",
                              "t8132", "t6031", "t8140", "untouched"])
def test_port_writes(reset_traces, index, count):
    stage1, stage2 = reset_traces
    assert len(stage1[index]) == count
    assert stage2[index] == stage1[index]
