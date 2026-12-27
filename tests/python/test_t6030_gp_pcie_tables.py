# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""T6030 GP PCIe: the ADT's /arm-io/apcie tables go onto the DT host, whole or not at all."""
from pathlib import Path
import subprocess


def test_t6030_gp_pcie_tables(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    text = (repo / "src/pcie_fdt.c").read_text()
    production = "\n".join(line for line in text.splitlines() if not line.startswith("#include"))
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int smc_dev_t;
#define BIT(n) (1U << (n))
#define PACKED __attribute__((packed))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
static smc_dev_t smc;
static smc_dev_t *smc_init(void) { return &smc; }
static int smc_write_u32(smc_dev_t *s, u32 key, u32 value) { return -1; }
static void smc_shutdown(smc_dev_t *s) {}
static int dart_set_bypass_fdt(void *dt, u32 phandle, u8 sid) { return -1; }

/* A synthetic ADT: node 1 is /arm-io/apcie, node 2 /arm-io/ans (no nvme-secure-bar). */
struct rec { u32 offset, size; u64 mask, value; } __attribute__((packed));
static int adt_token;
static void *adt = &adt_token;
static const char *compat = "apcie,t6030";
static const char *missing;            /* a table the ADT lacks */
static bool core_name;                 /* the CIO3 PLL table under its older name */
static u32 far_offset;                 /* a record offset to put in the phy table */
static const u64 regs[][2] = {
    {0x580000000, 0x10000000}, {0x591000000, 0x4000}, {0x59e004000, 0xc000},
    {0x59e040000, 0x40000}, {0x59c000000, 0x8000}, {0x59e08a200, 0x4000},
    {0x59e088000, 0x4000},
};
static struct rec one[1], two[2];
static int adt_get_child_count(const void *a, int node) { return -1; }
static int adt_path_offset(const void *a, const char *path)
{
    return !strcmp(path, "/arm-io/apcie") ? 1 : !strcmp(path, "/arm-io/ans") ? 2 : -1;
}
static int adt_path_offset_trace(const void *a, const char *path, int *offsets)
{
    offsets[0] = 0;
    offsets[1] = adt_path_offset(a, path);
    offsets[2] = 0;
    return offsets[1];
}
static const void *adt_get_property(const void *a, int node, const char *name) { return NULL; }
static bool adt_is_compatible(const void *a, int node, const char *c)
{ return node == 1 && !strcmp(c, compat); }
static const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    if (node != 1 || (missing && !strcmp(name, missing)))
        return NULL;
    if (!strcmp(name, core_name ? "apcie-cio3pll-tunables" : "apcie-cio3pllcore-tunables"))
        return NULL;
    if (strncmp(name, "apcie-", 6) || !strstr(name, "-tunables"))
        return NULL;
    if (!strcmp(name, "apcie-phy-tunables")) {
        two[0] = (struct rec){0x800c, 4, 0xff, 0x30};
        two[1] = (struct rec){far_offset ? far_offset : 0x8010, 4, 0xff00, 0xc000};
        if (len)
            *len = sizeof(two);
        return two;
    }
    one[0] = (struct rec){0x0, 4, 0x3e0, 0x220};
    if (len)
        *len = sizeof(one);
    return one;
}
static int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    if (path[1] != 1 || idx < 0 || idx >= (int)ARRAY_SIZE(regs))
        return -1;
    *addr = regs[idx][0];
    if (size)
        *size = regs[idx][1];
    return 0;
}
''' + production + r'''
static const char *names[] = {"config", "rc", "axi2af", "cio3pll", "clkgen", "phy-common",
                              "phy-shared", "phy-ip", "phy-block"};
static const u64 dtreg[][2] = {
    {0x580000000, 0x1000000}, {0x591000000, 0x4000}, {0x59c000000, 0x8000},
    {0x59e08a200, 0x4000}, {0x59e088000, 0x4000}, {0x59e008000, 0x4000},
    {0x59e00c000, 0x4000}, {0x59e040000, 0x40000}, {0x59e004000, 0xc000},
};
static const char *props[] = {"apple,tunable-axi2af", "apple,tunable-cio3pll",
                              "apple,tunable-clkgen", "apple,tunable-phy",
                              "apple,tunable-phy-ip-pll", "apple,tunable-phy-ip-auspma"};

/* nwin: how many of the windows the DT names; moved: phy-block somewhere else */
static void setup(void *dt, int nwin, bool moved)
{
    assert(!fdt_create_empty_tree(dt, 16384));
    assert(!fdt_setprop_u32(dt, 0, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, 0, "#size-cells", 2));
    int host = fdt_add_subnode(dt, 0, "pcie");
    assert(host >= 0 && !fdt_setprop_string(dt, host, "compatible", "apple,t6030-pcie"));
    for (int i = 0; i < nwin; i++) {
        fdt64_t cells[2];
        fdt64_st(&cells[0], dtreg[i][0] + (moved && i == 8 ? 0x4000 : 0));
        fdt64_st(&cells[1], dtreg[i][1]);
        assert(!fdt_appendprop(dt, host, "reg", cells, sizeof(cells)));
        assert(!fdt_appendprop_string(dt, host, "reg-names", names[i]));
    }
    assert(!fdt_pack(dt));
}

static int published(void *dt)
{
    int host = fdt_path_offset(dt, "/pcie"), n = 0;
    for (size_t i = 0; i < ARRAY_SIZE(props); i++)
        n += fdt_getprop(dt, host, props[i], NULL) != NULL;
    return n;
}

static void reset(void) { compat = "apcie,t6030"; missing = NULL; core_name = false; far_offset = 0; }

int main(void)
{
    static char dt[32768], before[32768];
    int len;

    /* Every table, under the names the DT reads, as <offset mask value>. */
    reset();
    setup(dt, 9, false);
    assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0);
    assert(published(dt) == 6);
    const fdt32_t *phy = fdt_getprop(dt, fdt_path_offset(dt, "/pcie"), "apple,tunable-phy", &len);
    assert(phy && len == 6 * 4 && fdt32_to_cpu(phy[0]) == 0x800c && fdt32_to_cpu(phy[1]) == 0xff &&
           fdt32_to_cpu(phy[2]) == 0x30 && fdt32_to_cpu(phy[3]) == 0x8010);

    /* The older ADT name for the CIO3 PLL table. */
    reset();
    core_name = true;
    setup(dt, 9, false);
    assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0 && published(dt) == 6);

    /* A DT without the phy-block window, or with it elsewhere: nothing. */
    reset();
    setup(dt, 8, false);
    memcpy(before, dt, sizeof(dt));
    assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0 && !memcmp(before, dt, sizeof(dt)));
    setup(dt, 9, true);
    memcpy(before, dt, sizeof(dt));
    assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0 && !memcmp(before, dt, sizeof(dt)));

    /* A table missing from the ADT, or a record outside its window: nothing. */
    reset();
    missing = "apcie-phy-ip-auspma-tunables";
    setup(dt, 9, false);
    memcpy(before, dt, sizeof(dt));
    assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0 && !memcmp(before, dt, sizeof(dt)));
    reset();
    far_offset = 0xc000;
    setup(dt, 9, false);
    memcpy(before, dt, sizeof(dt));
    assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0 && !memcmp(before, dt, sizeof(dt)));

    /* Another SoC's block: untouched. */
    reset();
    compat = "apcie,t8122";
    setup(dt, 9, false);
    memcpy(before, dt, sizeof(dt));
    assert(pcie_apcie_tables_fdt(dt, sizeof(dt)) == 0 && !memcmp(before, dt, sizeof(dt)));

    puts("T6030 GP OK");
    return 0;
}
'''
    source = tmp_path / "t6030_gp.c"
    source.write_text(harness)
    binary = tmp_path / "t6030_gp"
    libfdt = repo / "src/libfdt"
    sources = [libfdt / name for name in (
        "fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_wip.c", "fdt_sw.c", "fdt_strerror.c",
        "fdt_empty_tree.c", "fdt_addresses.c")]
    subprocess.run(["cc", "-D_GNU_SOURCE", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                                "-Wno-unused-function", "-Wno-unused-parameter",
                                "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                                "-I", str(libfdt), str(source), *map(str, sources),
                                "-o", str(binary)], check=True)
    result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "T6030 GP OK" in result.stdout
