# SPDX-License-Identifier: GPL-2.0-only
"""Start the cores of a T8152 with all of its 12 cores, and of the parts that have fewer.

iBoot leaves out the /cpus nodes of the cores a smaller part does not have, and the others keep
their cpu-id. The production smp_init_t8152() and smp_start_t8152() must start exactly the cores
present, touch no register of an absent one, and give each core the stack cpu_reset takes in
start.S: number cluster * 6 + core, whatever lower core is absent.
"""
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from adt_host import adt_blob, adt_library, strs, u32
from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def start(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("smp_t8152")
    src = (REPO / "src/smp.c").read_text()

    def body(head):
        begin = src.index(head)
        return src[begin:src.index("\n}\n", begin) + 3]

    info = re.search(r"struct cpu_info \{.*?\n\};\n", src, re.S)[0]
    slots = re.search(r"^static u8 stack_slot\[MAX_CPUS\].*\n", src, re.M)[0]
    production = "\n".join(body(head) for head in (
        "static int t8152_cpu_index(", "static u8 *cpu_stack(", "static void smp_assign_stacks(",
        "static u64 secondary_stack_top(",
        "u8 *smp_secondary_stack(", "static int smp_init_t8152(", "static void smp_start_t8152("))
    for name in ("adt.h", "types.h", "smp_asm.h"):
        shutil.copy(REPO / "src" / name, tmp)
    code = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "smp_asm.h"
#define SMP_SHARED
#define RVBAR_LOCK 1UL
#define RVBAR_ADDR 0x0000fffffffff000UL
#define START_BASE 0x300734000UL
void *adt;
static u32 size;
u32 adt_get_size(void) { return size; }
static u32 chip_id = 0x8152;
static u64 cpu_features_word, *cpu_features = &cpu_features_word;
''' + info + slots + r'''
static struct cpu_info cpu_info[MAX_CPUS];
static int cpu_nodes[MAX_CPUS], boot_cpu_idx = -1;
static u64 boot_cpu_mpidr, cpu_start_base, smp_started_mask, smp_start_fail_mask;
static bool smp_initialized, wfe_mode;
static u8 *t8142_block;
static struct { u64 mpidr, flag; } spin_table[MAX_CPUS];
static u8 secondary_stacks[SECONDARY_STACKS][SECONDARY_STACK_SIZE];
static char image[16];
#define _base image
#define _rodata_end (image + sizeof(image))
#define _vectors_start 0x10000000UL
u8 _smp_shared_start[1], _smp_shared_end[1];
u8 *smp_secondary_stack(int index);

static u64 boot_mpidr, listed, started;
static u32 global_word;

/* One register block per core listed, 0x1000 apart. Any other address is a core not there. */
static int core_at(u64 addr)
{
    int id = (addr - 0x210050000UL) / 0x1000;
    assert(addr >= 0x210050000UL && !(addr & 0xfff) && id < 12 && (listed & BIT(id)));
    return id;
}
static u64 read64(u64 addr) { core_at(addr); return 0; }
static void write64(u64 addr, u64 value) { core_at(addr); assert(value == _vectors_start); }
static void set32(u64 addr, u32 bits)
{
    if (addr == START_BASE + 4) {
        global_word = bits;
        return;
    }
    u32 cluster = (addr - START_BASE - 8) / 4;
    assert(cluster < 2 && __builtin_popcount(bits) == 1);
    int id = cluster * 6 + __builtin_ctz(bits);
    assert(global_word == BIT(id) && (listed & BIT(id)) && !(started & BIT(id)));
    /* The stack cpu_reset computes in start.S against the one the C code owns. */
    assert(smp_secondary_stack(id) == secondary_stacks[id]);
    started |= BIT(id);
    spin_table[id].flag = 1;
}
#define mrs(reg) boot_mpidr
#define msr(reg, value) ((void)0)
#define in_el2() 1
#define sysop(op) ((void)0)
#define udelay(us) ((void)0)
#define mmu_publish_secondary() ((void)0)
#define dc_cvac_range(p, n) ((void)(p), (void)(n))
#define dc_civac_range(p, n) ((void)(p), (void)(n))
static int smp_prepare_rvbar_t8152(const struct cpu_info *cpu) { return cpu ? -1 : 0; }
''' + production + r'''
int main(int argc, char **argv)
{
    assert(argc == 4);
    boot_mpidr = 0x80000000UL | strtoul(argv[2], NULL, 0);
    listed = strtoul(argv[3], NULL, 0);
    FILE *f = fopen(argv[1], "rb");
    assert(f && !fseek(f, 0, SEEK_END));
    size = ftell(f);
    adt = malloc(size);
    assert(adt && !fseek(f, 0, SEEK_SET) && fread(adt, 1, size, f) == size);
    fclose(f);
    if (smp_init_t8152() < 0) {
        assert(!smp_initialized);
        puts("refused");
        return 0;
    }
    smp_start_t8152();
    assert(wfe_mode && started == smp_started_mask && !smp_start_fail_mask);
    printf("started %lx\n", started | BIT(boot_cpu_idx));
    return 0;
}
'''
    exe, source = tmp / "start", tmp / "start.c"
    source.write_text(code)
    # aura prints u64 as long. On macOS the host's uint64_t is long long: same size, other name.
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-function", "-Wno-format", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", str(source), str(adt_library(tmp)),
                    "-o", str(exe)], check=True)

    def run(ids, boot=0, renumber=False):
        nodes = []
        for place, i in enumerate(ids):
            nodes.append({"name": f"cpu{i}", "props": {
                "cpu-id": u32(place if renumber else i), "reg": u32((i // 6) << 8 | i % 6),
                "cpu-impl-reg": u32(0x10050000 + i * 0x1000, 2, 0x9010, 0)}})
        tree = tmp / "t8152.adt"
        cells = {"#address-cells": u32(2), "#size-cells": u32(2)}
        tree.write_bytes(adt_blob({"name": "device-tree", "props": cells, "children": [
            {"name": "arm-io", "props": {**cells, "ranges": u32(0, 0, 0, 0, 0, 16)}, "children": [
                {"name": "pmgr-child", "props": {
                    "compatible": strs("pmgr2,t8152"), "reg-maps": u32(0x128 << 16),
                    "reg": u32(0x730000, 3, 0x8000, 0)}}]},
            {"name": "cpus", "props": {}, "children": nodes}]}))
        mask = sum(1 << i for i in ids)
        out = subprocess.run([str(exe), str(tree), hex((boot // 6) << 8 | boot % 6), hex(mask)],
                             check=True, capture_output=True, text=True).stdout
        return out.splitlines()[-1]

    return run


@pytest.mark.parametrize("absent", [
    (), (5,), (11,), (5, 11), (10, 11), (4, 5), (8, 9, 10, 11), (1, 7)])
def test_the_cores_present_start_on_their_own_stacks(start, absent):
    ids = [i for i in range(12) if i not in absent]
    assert start(ids) == f"started {sum(1 << i for i in ids):x}"


def test_boot_core_in_the_second_cluster(start):
    ids = [i for i in range(12) if i not in (4, 5)]
    assert start(ids, boot=6) == f"started {sum(1 << i for i in ids):x}"


def test_a_tree_without_the_boot_core_is_refused(start):
    assert start(range(1, 12), boot=0) == "refused"


def test_cpu_ids_that_do_not_follow_reg_are_refused(start):
    assert start([0, 1, 2, 3, 4, 6, 7], renumber=True) == "refused"
