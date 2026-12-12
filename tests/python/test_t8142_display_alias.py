# SPDX-License-Identifier: MIT
"""Exercise T8142 PIODMA selection, stream reservation and enablement with real libfdt."""

import os
from pathlib import Path
import subprocess

from host_compiler import host_cc


SOURCE = Path(os.environ.get("T8142_ALIAS_SOURCE", Path(__file__).resolve().parents[2]))


def test_t8142_display_alias_publication(tmp_path):
    # Compile the complete production module, replacing only its platform includes.
    module = (SOURCE / "src/kboot_display_t8142.c").read_text()
    production = "\n".join(line for line in module.splitlines() if not line.startswith("#include"))
    platform = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"

typedef unsigned long u64;
typedef uint32_t u32;
typedef uint8_t u8;
typedef int dart_dev_t;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define SZ_16K 0x4000UL
#define min(a, b) ((a) < (b) ? (a) : (b))
#define DCP_DART 5
#define DISP_DART 6
#define DRAM_BASE 0x80000000UL
#define DRAM_SIZE 0x1000000UL
static bool refuse_piodma;

/* Each synthetic DART has one window and maps one page per stream. */
static int pmgr_adt_is_powered(const char *device) { return !strcmp(device, "/arm-io/dcp"); }
static int adt_path_offset(void *adt, const char *path) { return strcmp(path, "/chosen") ? -1 : 1; }
static void *adt;
static int adt_path_offset_trace(void *adt, const char *name, int *path)
{
    if (!strcmp(name, "/arm-io/dart-dcp"))
        return path[0] = DCP_DART;
    if (!strcmp(name, "/arm-io/dart-disp0"))
        return path[0] = DISP_DART;
    return -1;
}
#define ADT_GETPROP(adt, node, key, out) \
    (*(out) = !strcmp(key, "dram-base") ? DRAM_BASE : DRAM_SIZE, sizeof(*(out)))
static int adt_get_reg(void *adt, int *path, const char *key, int i, u64 *base, u64 *size)
{
    *base = path[0] * SZ_16K;
    *size = SZ_16K;
    return 0;
}
static u64 dt_get_address(void *dt, int node) { return fdt_get_phandle(dt, node) * SZ_16K; }
static int dart_fdt_t8110_window(void *dt, u32 provider, u64 *base, u64 *size)
{
    *base = provider * SZ_16K;
    *size = SZ_16K;
    return 0;
}
static int dart_t8110_stream_state(uintptr_t base, u64 size, u32 sid)
{
    return !(sid == 16 && refuse_piodma);
}
static int dart_walk_locked_t8110(uintptr_t base, u64 size, u8 sid, u64 dram, u64 length,
                                  int (*visit)(u64, u64, void *), void *opaque)
{
    return visit(sid * SZ_16K, dram + sid * SZ_16K, opaque);
}
static dart_dev_t *dart_init_fdt_locked(void *dt, u32 provider, int sid)
{
    static dart_dev_t dart;
    dart = sid;
    return &dart;
}
static int dart_collect_locked_tables(dart_dev_t *dart, u64 dram, u64 length, u64 *pages,
                                      size_t capacity, size_t *count)
{
    assert(capacity);
    pages[0] = dram + (32 + *dart) * SZ_16K;
    *count = 1;
    return 0;
}
static void dart_shutdown(dart_dev_t *dart) {}
'''
    cases = r'''
static u64 tree[16384];
static int node(const char *name, u32 phandle)
{
    int offset = fdt_add_subnode(tree, 0, name);
    assert(offset >= 0);
    assert(!fdt_setprop_u32(tree, offset, "phandle", phandle));
    assert(!fdt_setprop_string(tree, offset, "status", "disabled"));
    return offset;
}
static void provider(const char *name, u32 phandle)
{
    int offset = node(name, phandle);
    fdt64_t range[] = {cpu_to_fdt64(0), cpu_to_fdt64(DRAM_SIZE)};
    assert(!fdt_setprop(tree, offset, "apple,dma-range", range, sizeof(range)));
}
static void owner(const char *name, u32 phandle, u32 dart, u32 sid)
{
    int offset = node(name, phandle);
    fdt32_t spec[] = {cpu_to_fdt32(dart), cpu_to_fdt32(sid)};
    assert(!fdt_setprop(tree, offset, "iommus", spec, sizeof(spec)));
}
static void check_owner(u32 phandle, bool enabled, bool reserved)
{
    int offset = fdt_node_offset_by_phandle(tree, phandle), len;
    const char *status = fdt_getprop(tree, offset, "status", NULL);
    assert(status && !strcmp(status, enabled ? "okay" : "disabled"));
    const fdt32_t *region = fdt_getprop(tree, offset, "memory-region", &len);
    if (!reserved) {
        assert(!region && len == -FDT_ERR_NOTFOUND);
        return;
    }
    assert(region && len == 4);
    int target = fdt_node_offset_by_phandle(tree, fdt32_ld(region));
    const fdt32_t *mapping = fdt_getprop(tree, target, "iommu-addresses", &len);
    assert(mapping && len == 20 && fdt32_ld(mapping) == phandle);
}
static void run(const char *dash, const char *underscore, const char *expected_alias,
                u32 expected_owner, bool refuse)
{
    fprintf(stderr, "dash=%s underscore=%s refuse=%d\n",
            dash ? dash : "-", underscore ? underscore : "-", refuse);
    assert(!fdt_create_empty_tree(tree, sizeof(tree)));
    assert(fdt_add_subnode(tree, 0, "reserved-memory") >= 0);
    provider("dart-dcp", DCP_DART);
    provider("dart-disp0", DISP_DART);
    owner("dcp", 1, DCP_DART, 23);
    owner("display", 2, DISP_DART, 0);
    owner("canonical@0", 3, DISP_DART, 16);
    owner("legacy", 4, DISP_DART, 16);
    int aliases = fdt_add_subnode(tree, 0, "aliases");
    assert(aliases >= 0);
    assert(!fdt_setprop_string(tree, aliases, "dcp", "/dcp"));
    assert(!fdt_setprop_string(tree, aliases, "disp0", "/display"));
    if (dash)
        assert(!fdt_setprop_string(tree, aliases, "disp0-piodma", dash));
    if (underscore)
        assert(!fdt_setprop_string(tree, aliases, "disp0_piodma", underscore));

    const char *alias = kboot_t8142_disp0_piodma_alias(tree);
    assert(expected_alias ? alias && !strcmp(alias, expected_alias) : !alias);
    refuse_piodma = refuse;
    bool accepted = expected_owner != 0;
    assert(kboot_t8142_display_reserve(tree) == (accepted ? 0 : -1));
    if (accepted)
        assert(!kboot_t8142_display_enable(tree));
    else if (!refuse)
        assert(kboot_t8142_display_enable(tree) == -1);

    /* A late PIODMA refusal keeps the earlier live mappings but enables no owners. */
    assert(fdt_num_mem_rsv(tree) == (accepted ? 6 : refuse ? 4 : 0));
    check_owner(1, accepted, accepted || refuse);
    check_owner(2, accepted, accepted || refuse);
    check_owner(3, expected_owner == 3, expected_owner == 3);
    check_owner(4, expected_owner == 4, expected_owner == 4);
}
int main(void)
{
    run("/canonical@0", NULL, "disp0-piodma", 3, false);
    run(NULL, "/legacy", "disp0_piodma", 4, false);
    run("/canonical@0", "/canonical@0", "disp0-piodma", 3, false);
    /* The two paths name one node, even with the unit address omitted. */
    run("/canonical@0", "/canonical", "disp0-piodma", 3, false);
    run("/canonical@0", "/legacy", NULL, 0, false);
    run(NULL, NULL, NULL, 0, false);
    run("/missing", NULL, "disp0-piodma", 0, false);
    run(NULL, "/missing", "disp0_piodma", 0, false);
    run("/missing", "/legacy", NULL, 0, false);
    run("/canonical@0", "/missing", NULL, 0, false);
    run("/canonical@0", NULL, "disp0-piodma", 0, true);
    return 0;
}
'''
    source = tmp_path / "t8142-alias.c"
    source.write_text(platform + production + cases)
    lib = SOURCE / "src/libfdt"
    sources = [lib / name for name in (
        "fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_wip.c", "fdt_sw.c",
        "fdt_strerror.c", "fdt_empty_tree.c", "fdt_check.c",
    )]
    binary = tmp_path / "t8142-alias"
    subprocess.run([*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-parameter", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-I", lib, source, *sources, "-o", binary],
                   check=True)
    subprocess.run([binary], check=True, timeout=30)
