# SPDX-License-Identifier: GPL-2.0-only
"""Run smp_init() on host ADTs and read each core's bit in the PMGR start and stop words.

T6031 (J516C, 27.2 ADT) packs its clusters from bits {0, 4, 10}: its pmgr "clusters" property is
<4 0x40006 0xa0006> (first bit << 16 | cores), and /cpus gives cpu0..15 as E 0x0..0x3,
P 0x100..0x105 and P 0x200..0x205. Other controller layouts keep their existing packing.
"""
from pathlib import Path
import os
import re
import shutil
import subprocess

import pytest

from adt_host import adt_blob, adt_library, strs, u32
from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]

# (die, cluster, core) for cpu-id 0..15, from the J516C 27.2 ADT's /cpus reg values.
T6031_CPUS = [(0, 0, c) for c in range(4)] + [(0, 1, c) for c in range(6)] + \
             [(0, 2, c) for c in range(6)]


@pytest.fixture(scope="module")
def start_bit(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("smp_start_bit")
    src = (REPO / "src/smp.c").read_text()
    info = re.search(r"struct cpu_info \{.*?\n\};\n", src, re.S)[0]
    funcs = src[src.index("static bool smp_decode_cpu_banks("):
                src.index("static bool t8142_prepare_reset_vector(")]
    init = src[src.index("int smp_init(void)"):src.index("static void smp_start_t8152(void)")]
    pmgr = (REPO / "src/pmgr.c").read_text()
    path = re.search(r"int pmgr_adt_path_offset_trace\(.*?\n\}\n", pmgr, re.S)[0]
    fields = "".join(re.findall(r"^#define CPU_(?:REG|START_OFF)_.*\n", src, re.M))
    chips = "".join(re.findall(r"#define [ST]\w+ +0x[0-9a-fA-F]+\n", (REPO / "src/soc.h").read_text()))
    for name in ("adt.h", "types.h", "smp_asm.h"):
        shutil.copy(REPO / "src" / name, tmp)
    code = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "smp_asm.h"
void *adt;
static u32 size;
u32 adt_get_size(void) { return size; }
static u32 chip_id;
''' + chips + fields + info + r'''
static struct cpu_info cpu_info[MAX_CPUS];
static int cpu_nodes[MAX_CPUS], boot_cpu_idx = -1;
static u64 boot_cpu_mpidr, cpu_start_base;
static bool smp_initialized, wfe_mode, t8142_block;
static struct { u64 mpidr, stack; } smp_reset_stacks[MAX_CPUS], spin_table[MAX_CPUS];
static char _stack_bot[1];
static const char *pmgr_name = "/arm-io/pmgr";
static const char pmgr_name_t8152[] = "/arm-io/pmgr-child";

// Keep the production node lookup, CPU parsing, readiness check and mask selection.
#define smp_alloc_stacks() 0
#define smp_assign_stacks() ((void)0)
#define smp_init_t8152() (-1)
#define smp_t8142_block_init(cpus) ((void)(cpus), 0)
#define secondary_stack_top(i) 0
#define mrs(reg) 0
#define msr(reg, value) ((void)0)
#define in_el2() 0
#define sysop(op) ((void)0)
#define printf(...) fprintf(stderr, __VA_ARGS__)
''' + path + funcs + init + r'''
#undef printf
int main(int argc, char **argv)
{
    assert(argc == 3);
    chip_id = strtoul(argv[1], NULL, 0);
    FILE *f = fopen(argv[2], "rb");
    assert(f && !fseek(f, 0, SEEK_END));
    size = ftell(f);
    adt = malloc(size);
    assert(adt && !fseek(f, 0, SEEK_SET) && fread(adt, 1, size, f) == size);
    fclose(f);
    int ret = smp_init();
    assert((ret == 0) == smp_initialized);
    if (smp_initialized) {
        assert(cpu_start_base && !boot_cpu_mpidr && wfe_mode == (chip_id == T8142));
        assert(cpu_info[boot_cpu_idx].valid);
        for (int i = 0; i < MAX_CPUS; i++)
            if (cpu_info[i].valid)
                printf("%x %u\n", cpu_start_bit(i, &cpu_info[i]), cpu_info[i].die);
    }
    return 0;
}
'''
    exe = tmp / "start_bit"
    source = tmp / "start_bit.c"
    source.write_text(code)
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-fno-omit-frame-pointer",
                    str(source), str(adt_library(tmp)), "-o", str(exe)], check=True)

    def run(chip, cpus, clusters=u32(4, 0x40006, 0xa0006), compat=None, live=None,
            *, banks=u32(3), dies=u32(1), bus=True, die_ids=True, expected_dies=None):
        tree = tmp / "synthetic.adt"
        if not live:
            props = {"reg": u32(0x1000, 0x100000)}
            if compat is None:
                compat = [f"pmgr1,t{chip:x}"]
            if compat:
                props["compatible"] = strs(*compat)
            arm = {"#address-cells": u32(1), "#size-cells": u32(1)}
            if bus is True:
                bus = strs(f"arm-io,t{chip:x}")
            if bus is not None:
                arm["compatible"] = bus
            if dies is not None:
                arm["die-count"] = dies
            cpu_props = {"cpu-cluster-count": banks} if banks is not None else {}
            if clusters is not None:
                props["clusters"] = clusters
            nodes = []
            for i, (die, cl, core) in enumerate(cpus):
                cpu = {"reg": u32(die << 11 | cl << 8 | core), "cpu-id": u32(i)}
                cpu["state"] = strs("off" if i else "running")
                cpu["cpu-impl-reg"] = u32(0x10000 + i * 0x1000, 0, 0x1000, 0)
                if die_ids:
                    cpu["die-id"] = u32(die) if die_ids is True else die_ids.get(i, u32(die))
                nodes.append({"name": f"cpu{i}", "props": cpu})
            tree.write_bytes(adt_blob({"name": "device-tree", "children": [
                {"name": "arm-io", "props": arm,
                 "children": [{"name": "pmgr", "props": props}]},
                {"name": "cpus", "props": cpu_props, "children": nodes}]}))
        result = subprocess.run([str(exe), hex(chip), live or str(tree)], check=True,
                                capture_output=True, text=True)
        if not result.stdout:
            assert "SMP: invalid PMGR CPU start bits" in result.stderr
        rows = [line.split() for line in result.stdout.splitlines()]
        if expected_dies is not None:
            assert [int(die) for _, die in rows] == expected_dies
        return [int(mask, 16) for mask, _ in rows]
    return run


@pytest.mark.skipif(not os.environ.get("T6031_ADT"), reason="need T6031_ADT")
def test_t6031_adt(start_bit):
    assert start_bit(0x6031, [], live=os.environ["T6031_ADT"]) == [1 << i for i in range(16)]


@pytest.mark.parametrize("clusters", [
    None, b"", u32(4, 0x40006, 0xa0006) + b"x", u32(4, 0x40006), u32(4, 0x40006, 0xa0006, 0x100001),
    u32(4, 0x40006, 0x80006), u32(4, 0x40006, 0xb0006), u32(4, 0x40006, 0xa0000),
    u32(4, 0x40006, 0xa0017), u32(4, 0x40006, 0xffff0006),
])
def test_invalid_banks_refuse_all(start_bit, clusters):
    assert start_bit(0x6031, T6031_CPUS, clusters) == []


@pytest.mark.parametrize("compat", [[], ["pmgr1,t6030"], ["pmgr1,t6030", "pmgr1,t6031"]])
def test_expected_layout_requires_primary_pmgr(start_bit, compat):
    assert start_bit(0x6031, T6031_CPUS, compat=compat) == []


@pytest.mark.parametrize("bus", [
    None, b"", b"arm-io,t6031", b"\xff\0", strs("arm-io,t6034"), strs("arm-io,t6034", "arm-io,t6031"),
])
def test_primary_pmgr_selects_banks_independently_of_bus(start_bit, bus):
    bits = start_bit(0x6034, T6031_CPUS, compat=["pmgr1,t6031"], bus=bus)
    assert bits == [1 << i for i in range(16)]


def test_missing_bus_does_not_bypass_bank_validation(start_bit):
    assert start_bit(0x6031, T6031_CPUS, clusters=None, bus=None) == []


@pytest.mark.parametrize("die", [b"", b"\x01", u32(0, 0), u32(1), u32(16), u32(256)])
def test_invalid_die_id_prevents_readiness(start_bit, die):
    assert start_bit(0x6031, T6031_CPUS, die_ids={1: die}) == []


def test_missing_bus_does_not_bypass_die_validation(start_bit):
    assert start_bit(0x6031, T6031_CPUS, die_ids={1: u32(256)}, bus=None) == []


def test_missing_die_id_uses_reg(start_bit):
    assert start_bit(0x6031, T6031_CPUS, die_ids=False) == [1 << i for i in range(16)]


def test_t6050_die_id_overrides_reg_bit_12(start_bit):
    cpus = [(0, 0, 0), (2, 0, 0)]
    assert start_bit(0x6050, cpus, dies=u32(2), die_ids={1: u32(1)}, expected_dies=[0, 1]) == [1, 1]


def test_t6031_duplicate_cpu(start_bit):
    assert start_bit(0x6031, T6031_CPUS + [(0, 1, 5)]) == []


@pytest.mark.parametrize("banks", [None, b"", u32(0), u32(2), u32(4), u32(0xffffffff)])
def test_invalid_cluster_count(start_bit, banks):
    assert start_bit(0x6031, T6031_CPUS, banks=banks) == []


def test_reported_bank_count_and_controller_select_layout(start_bit):
    # A different chip ID with the same controller, four banks and a fused hole.
    cpus = [(0, 0, 0), (0, 1, 3), (0, 2, 0), (0, 3, 15)]
    bits = start_bit(0x6034, cpus, u32(4, 0x40006, 0xa0006, 0x100010),
                     compat=["pmgr1,t6031", "pmgr1"], banks=u32(4))
    assert bits == [1, 1 << 7, 1 << 10, 1 << 31]


def test_too_many_banks_for_reg(start_bit):
    banks = u32(*(i << 16 | 1 for i in range(9)))
    assert start_bit(0x6031, [(0, 0, 0)], banks, banks=u32(9)) == []


@pytest.mark.parametrize("dies", [b"", u32(0), u32(2), u32(0xffffffff)])
def test_invalid_die_count(start_bit, dies):
    assert start_bit(0x6031, T6031_CPUS, dies=dies) == []


def test_inconsistent_cpu_dies(start_bit):
    assert start_bit(0x6031, [(1, 1, 5)]) == []
    assert start_bit(0x6031, [(0, 0, 0), (1, 2, 0)], die_ids={1: u32(0)}) == []
    assert start_bit(0x6031, T6031_CPUS + [(1, 0, 0)]) == []
    assert start_bit(0x6031, [(0, 0, 0), (2, 0, 0)], dies=None) == []


# J575D: two dies with a T6031 controller each. Its 27.2 ADT gives the J516C's "clusters" once,
# and the bus and the controller are the T6031's. die-count is absent.
J575D_CPUS = [(d, cl, c) for d in range(2) for _, cl, c in T6031_CPUS]


@pytest.mark.parametrize("dies", [None, u32(2)])
@pytest.mark.parametrize("die_ids", [False, True])
@pytest.mark.parametrize("banks", [None, u32(3), u32(6)])
def test_every_die_has_the_banks(start_bit, dies, die_ids, banks):
    bits = start_bit(0x6032, J575D_CPUS, compat=["pmgr1,t6031"], bus=strs("arm-io,t6031"),
                     dies=dies, die_ids=die_ids, banks=banks,
                     expected_dies=[0] * 16 + [1] * 16)
    assert bits == [1 << n for n in range(16)] * 2


@pytest.mark.parametrize("change", [
    {"clusters": None}, {"clusters": b""}, {"clusters": u32(4, 0x40006)},
    {"clusters": u32(4, 0x40006, 0x80006)}, {"compat": ["pmgr1,t6032"]},
])
def test_two_dies_without_banks_keep_the_old_packing(start_bit, change):
    args = {"compat": ["pmgr1,t6031"], "bus": strs("arm-io,t6031"), "dies": None} | change
    assert start_bit(0x6032, J575D_CPUS, **args) == \
        [1 << (4 * cl + c) for _, cl, c in J575D_CPUS]


def test_adt_supplies_the_bank_start(start_bit):
    assert start_bit(0x6031, [(0, 2, 0)], u32(4, 0x40005, 0x90006)) == [1 << 9]


def test_t6031_all_sixteen_cores(start_bit):
    bits = start_bit(0x6031, T6031_CPUS)
    # cpu-id n gets bit n: P0 keeps bits 4..9, P1 takes 10..15.
    assert bits == [1 << n for n in range(16)]
    assert sum(bits) == 0xFFFF


def test_t6031_no_p1_alias(start_bit):
    # 4 * cluster + core put P1 core 0..1 on P0 core 4..5's bits 8..9 and never reached 14..15.
    p0c4, p0c5, p1c0, p1c1 = start_bit(0x6031, [(0, 1, 4), (0, 1, 5), (0, 2, 0), (0, 2, 1)])
    assert (p0c4, p0c5, p1c0, p1c1) == (1 << 8, 1 << 9, 1 << 10, 1 << 11)


def test_t6031_cluster_out_of_range(start_bit):
    assert start_bit(0x6031, [(0, 3, 0)]) == []


def test_t6031_core_out_of_range(start_bit):
    for cpu in [(0, 0, 4), (0, 1, 6), (0, 2, 6), (0, 2, 31), (0, 2, 255)]:
        assert start_bit(0x6031, [(0, 0, 0), cpu]) == []


def test_t6031_binned_sku(start_bit):
    # 14-core binned T6031 (4E + 5P0 + 5P1): P0 having 5 cores leaves P1 core 0 at BIT(10)
    # (logical cpu-id 9), and a fused hole does not shift physical bits.
    binned = [(0, 0, c) for c in range(4)] + [(0, 1, c) for c in range(5)] + \
             [(0, 2, c) for c in range(5)]
    bits = start_bit(0x6031, binned)
    assert bits[9] == 1 << 10
    assert bits == [1 << c for c in range(4)] + [1 << (4 + c) for c in range(5)] + \
                   [1 << (10 + c) for c in range(5)]
    # Non-contiguous fused core in P0 (core 5 at logical index 7) still maps to BIT(9).
    fused = [(0, 0, c) for c in range(4)] + [(0, 1, 0), (0, 1, 1), (0, 1, 2), (0, 1, 5), (0, 2, 5)]
    fused_bits = start_bit(0x6031, fused)
    assert fused_bits[7] == 1 << 9
    assert fused_bits[8] == 1 << 15


@pytest.mark.parametrize("chip", [0x6030, 0x6034, 0x6040, 0x6041, 0x8112, 0x6020, 0x8103])
def test_four_core_banks_unchanged(start_bit, chip):
    cpus = [(0, cl, c) for cl in range(3) for c in range(6)]
    assert start_bit(chip, cpus) == [1 << (4 * cl + c) for _d, cl, c in cpus]


@pytest.mark.parametrize("chip", [0x6032, 0x6034])
def test_t6031_fallback_preserves_sibling_banks(start_bit, chip):
    cpus = [(0, 0, 0), (0, 1, 4), (0, 2, 0)]
    if chip == 0x6032:
        cpus.append((1, 0, 0))
    compat = [f"pmgr1,t{chip:x}", "pmgr1,t6031"]
    expected = [1 << (4 * cl + core) for _, cl, core in cpus]
    bus = "arm-io,t6031" if chip == 0x6032 else "arm-io,t6034"
    assert start_bit(chip, cpus, compat=compat, bus=strs(bus), dies=None) == expected


@pytest.mark.parametrize("chip", [0x6050, 0x6051])
def test_t6050_six_core_banks_unchanged(start_bit, chip):
    cpus = [(d, cl, c) for d in range(2) for cl in range(3) for c in range(6)]
    assert start_bit(chip, cpus) == [1 << (6 * cl + c) for _d, cl, c in cpus]


def test_t8142_by_index_unchanged(start_bit):
    cpus = [(0, 0, c) for c in range(6)] + [(0, 1, c) for c in range(4)]
    assert start_bit(0x8142, cpus) == [1 << i for i in range(10)]


def test_t8132_by_index_no_pcore_alias(start_bit):
    # 6 E cores (cluster 0, cores 0..5) + 4 P cores (cluster 1, cores 0..3):
    # 4 * cluster + core would alias P0/P1 onto E4/E5 (bits 4..5) and miss bits 8..9.
    cpus = [(0, 0, c) for c in range(6)] + [(0, 1, c) for c in range(4)]
    bits = start_bit(0x8132, cpus, clusters=None, banks=None)
    assert bits == [1 << i for i in range(10)]
    assert len(set(bits)) == 10
    assert sum(bits) == 0x3FF

    # 8-core T8132 (4E + 4P): dense bits 0..7 remain unchanged.
    binned = [(0, 0, c) for c in range(4)] + [(0, 1, c) for c in range(4)]
    assert start_bit(0x8132, binned, clusters=None, banks=None) == [1 << i for i in range(8)]
