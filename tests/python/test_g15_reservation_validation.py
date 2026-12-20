# SPDX-License-Identifier: GPL-2.0-only
"""Host regression tests for G15 GPU UAT region reservation validation."""

from pathlib import Path
import subprocess


def _extract_fn(source: str, signature: str) -> str:
    pos = 0
    while True:
        start = source.index(signature, pos)
        close = source.index(")", start)
        tail = source[close + 1 :].lstrip()
        if tail.startswith("{"):
            end = source.index("\n}", close) + 2
            return source[start:end]
        pos = close + 1


def test_g15_check_regions_rejects_mcc_resv_and_memreserve(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    gpu_src = (repo / "src/kboot_gpu.c").read_text()

    overlaps_fn = _extract_fn(gpu_src, "static bool g15_overlaps(")
    check_props_fn = _extract_fn(gpu_src, "static int g15_check_node_props(")
    check_fn = _extract_fn(gpu_src, "static int g15_check_regions(")
    fw_nub_fn = _extract_fn(gpu_src, "static int g15_get_fw_segs_nub(")
    assert "g15_check_node_props(dt, resv)" in fw_nub_fn
    assert "g15_check_node_props(dt, node)" in fw_nub_fn

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "libfdt/libfdt.h"

typedef uint64_t u64;
typedef uint32_t u32;

#define bail(...) do { if (0) printf(__VA_ARGS__); return -1; } while (0)
#define G15_NUM_REGIONS 4
#define G15_MEM_REGIONS_HEADROOM 8
#define G15_MEM_REGIONS_LIMIT 32

struct g15_region {
    const char *adt_name;
    u64 base;
    u64 size;
};

struct mcc_carveout {
    u64 base;
    u64 size;
};

static struct mcc_carveout mcc_carveouts[4];
static size_t mcc_carveout_count;
static void *adt = (void *)1;

static u64 kboot_ram_base(void) { return 0x10000000000ULL; }
static u64 kboot_ram_size(void) { return 0x00f00000000ULL; }
static int adt_path_offset(const void *tree, const char *path)
{
    (void)tree; (void)path; return 1;
}
static int g15_adt_u64(int node, const char *name, u64 *val)
{
    (void)node;
    if (!strcmp(name, "dram-base")) {
        *val = 0x10000000000ULL;
        return 0;
    }
    if (!strcmp(name, "dram-size")) {
        *val = 0x01000000000ULL;
        return 0;
    }
    return -1;
}

''' + overlaps_fn + "\n" + check_props_fn + "\n" + check_fn + r'''

static void build_fdt(void *buf, int bufsz, bool with_resv, bool with_memrsv)
{
    assert(fdt_create_empty_tree(buf, bufsz) == 0);
    if (with_memrsv)
        assert(fdt_add_mem_rsv(buf, 0x10f60000000ULL, 0x1000000ULL) == 0);
    int rm = fdt_add_subnode(buf, 0, "reserved-memory");
    assert(rm > 0);
    assert(fdt_setprop_u32(buf, rm, "#address-cells", 2) == 0);
    assert(fdt_setprop_u32(buf, rm, "#size-cells", 2) == 0);
    if (with_resv) {
        int fb = fdt_add_subnode(buf, rm, "dcp-fb@10f80000000");
        assert(fb > 0);
        fdt64_t reg[2] = { cpu_to_fdt64(0x10f80000000ULL), cpu_to_fdt64(0x2000000ULL) };
        assert(fdt_setprop(buf, fb, "reg", reg, sizeof(reg)) == 0);
        assert(fdt_setprop_empty(buf, fb, "no-map") == 0);
    }
}

int main(void)
{
    static unsigned char fdt_buf[8192];
    struct g15_region ok_regions[G15_NUM_REGIONS] = {
        { "uat-handoff", 0x10f10000000ULL, 0x100000ULL },
        { "uat-ttbat",   0x10f20000000ULL, 0x100000ULL },
        { "uat-tba",     0x10f30000000ULL, 0x100000ULL },
        { "uat-tba-aux", 0x10f40000000ULL, 0x100000ULL },
    };

    /* Baseline: disjoint from MCC, /reserved-memory, and /memreserve/. */
    mcc_carveouts[0] = (struct mcc_carveout){ 0x10fa0000000ULL, 0x10000000ULL };
    mcc_carveout_count = 1;
    build_fdt(fdt_buf, sizeof(fdt_buf), true, true);
    assert(g15_check_regions(fdt_buf, ok_regions) == 0);

    /* Overlap with mcc_carveouts[] must fail. */
    struct g15_region bad_mcc[G15_NUM_REGIONS];
    memcpy(bad_mcc, ok_regions, sizeof(bad_mcc));
    bad_mcc[2].base = 0x10fa0000000ULL;
    assert(g15_check_regions(fdt_buf, bad_mcc) == -1);

    /* Overlap with enabled no-map /reserved-memory node must fail. */
    struct g15_region bad_resv[G15_NUM_REGIONS];
    memcpy(bad_resv, ok_regions, sizeof(bad_resv));
    bad_resv[2].base = 0x10f80100000ULL;
    assert(g15_check_regions(fdt_buf, bad_resv) == -1);

    /* Overlap with /memreserve/ entry must fail. */
    struct g15_region bad_memrsv[G15_NUM_REGIONS];
    memcpy(bad_memrsv, ok_regions, sizeof(bad_memrsv));
    bad_memrsv[2].base = 0x10f60000000ULL;
    assert(g15_check_regions(fdt_buf, bad_memrsv) == -1);

    /* Dynamic reservation without reg is preserved; malformed reg or bad cells fail. */
    int rm = fdt_path_offset(fdt_buf, "/reserved-memory");
    int fb = fdt_first_subnode(fdt_buf, rm);
    assert(fdt_delprop(fdt_buf, fb, "reg") == 0);
    assert(g15_check_regions(fdt_buf, ok_regions) == 0);
    char partial[17] = {0};
    assert(fdt_setprop(fdt_buf, fb, "reg", partial, sizeof(partial)) == 0);
    assert(g15_check_regions(fdt_buf, ok_regions) == -1);
    assert(fdt_delprop(fdt_buf, fb, "reg") == 0);
    assert(fdt_setprop_u32(fdt_buf, rm, "#size-cells", 1) == 0);
    assert(g15_check_regions(fdt_buf, ok_regions) == -1);

    /* Empty /reserved-memory and grandchild under a valid child both succeed. */
    build_fdt(fdt_buf, sizeof(fdt_buf), false, false);
    assert(g15_check_regions(fdt_buf, ok_regions) == 0);
    build_fdt(fdt_buf, sizeof(fdt_buf), true, false);
    rm = fdt_path_offset(fdt_buf, "/reserved-memory");
    fb = fdt_first_subnode(fdt_buf, rm);
    assert(fdt_add_subnode(fdt_buf, fb, "child") > 0);
    assert(g15_check_regions(fdt_buf, ok_regions) == 0);

    /*
     * Truncated, corrupted, or prematurely terminated /reserved-memory subnode
     * walks must fail closed rather than looking like a clean end-of-subnodes.
     */
    build_fdt(fdt_buf, sizeof(fdt_buf), true, false);
    rm = fdt_path_offset(fdt_buf, "/reserved-memory");
    int second = fdt_add_subnode(fdt_buf, rm, "second@10f90000000");
    assert(second > 0);
    fdt64_t reg2[2] = { cpu_to_fdt64(0x10f90000000ULL), cpu_to_fdt64(0x1000000ULL) };
    assert(fdt_setprop(fdt_buf, second, "reg", reg2, sizeof(reg2)) == 0);
    assert(g15_check_regions(fdt_buf, ok_regions) == 0);

    static unsigned char corrupt_buf[8192];
    /* 1) Truncated struct block right before the second child. */
    memcpy(corrupt_buf, fdt_buf, sizeof(corrupt_buf));
    fdt_set_size_dt_struct(corrupt_buf, (uint32_t)second);
    assert(g15_check_regions(corrupt_buf, ok_regions) == -1);

    /* 2) Invalid tag where the second child begins. */
    memcpy(corrupt_buf, fdt_buf, sizeof(corrupt_buf));
    fdt32_t *tagp = (fdt32_t *)(corrupt_buf + fdt_off_dt_struct(corrupt_buf) + second);
    *tagp = cpu_to_fdt32(0xdeadbeefU);
    assert(g15_check_regions(corrupt_buf, ok_regions) == -1);

    /* 3) Premature FDT_END before /reserved-memory closes. */
    memcpy(corrupt_buf, fdt_buf, sizeof(corrupt_buf));
    tagp = (fdt32_t *)(corrupt_buf + fdt_off_dt_struct(corrupt_buf) + second);
    *tagp = cpu_to_fdt32(FDT_END);
    assert(g15_check_regions(corrupt_buf, ok_regions) == -1);

    /*
     * 4) Corrupt/unreadable `reg` property name offset on an overlapping fixed
     * reservation must fail closed rather than looking like a dynamic
     * reservation without `reg`.
     */
    build_fdt(fdt_buf, sizeof(fdt_buf), true, false);
    memcpy(corrupt_buf, fdt_buf, sizeof(corrupt_buf));
    rm = fdt_path_offset(corrupt_buf, "/reserved-memory");
    fb = fdt_first_subnode(corrupt_buf, rm);
    int prop_off = -1;
    for (int p = fdt_first_property_offset(corrupt_buf, fb); p >= 0;
         p = fdt_next_property_offset(corrupt_buf, p)) {
        const char *pname = NULL;
        assert(fdt_getprop_by_offset(corrupt_buf, p, &pname, NULL) != NULL);
        if (!strcmp(pname, "reg")) {
            prop_off = p;
            break;
        }
    }
    assert(prop_off >= 0);
    struct fdt_property *reg_prop =
        (struct fdt_property *)(corrupt_buf + fdt_off_dt_struct(corrupt_buf) + prop_off);
    reg_prop->nameoff = cpu_to_fdt32(fdt_size_dt_strings(corrupt_buf) + 16U);
    assert(g15_check_regions(corrupt_buf, bad_resv) == -1);
    assert(g15_check_regions(corrupt_buf, ok_regions) == -1);

    /* 5) Corrupt property name offset on /reserved-memory itself must fail closed. */
    memcpy(corrupt_buf, fdt_buf, sizeof(corrupt_buf));
    rm = fdt_path_offset(corrupt_buf, "/reserved-memory");
    int rm_prop_off = fdt_first_property_offset(corrupt_buf, rm);
    assert(rm_prop_off >= 0);
    struct fdt_property *rm_prop =
        (struct fdt_property *)(corrupt_buf + fdt_off_dt_struct(corrupt_buf) + rm_prop_off);
    rm_prop->nameoff = cpu_to_fdt32(fdt_size_dt_strings(corrupt_buf) + 16U);
    assert(g15_check_regions(corrupt_buf, ok_regions) == -1);

    return 0;
}
'''
    binary = tmp_path / "g15-regions-test"
    fdt_srcs = [
        str(repo / "src/libfdt" / f)
        for f in ("fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_wip.c", "fdt_sw.c", "fdt_empty_tree.c", "fdt_addresses.c")
    ]
    subprocess.run(
        [
            "cc", "-std=gnu11", "-D_GNU_SOURCE", "-Wall", "-Wextra", "-Werror", "-Wno-format",
            f"-I{repo / 'src'}", "-x", "c", "-", *fdt_srcs, "-o", str(binary),
        ],
        input=harness,
        text=True,
        check=True,
    )
    subprocess.run([str(binary)], check=True)
