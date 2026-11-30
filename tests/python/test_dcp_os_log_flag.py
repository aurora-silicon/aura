# SPDX-License-Identifier: GPL-2.0-only
"""The DCP OS-log rule is keyed on the segment itself (flag 0xa, remap == phys), on every chip."""

from pathlib import Path
import subprocess


def test_dcp_os_log_keyed_on_segment_flag(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/kboot.c").read_text()
    header = (repo / "src/adt.h").read_text()
    layout_start = header.index("struct adt_segment_ranges {")
    layout = header[layout_start:header.index("} PACKED;", layout_start) + len("} PACKED;")]
    def definition(signature):
        start = source.index(signature)
        return source[start:source.index("\n}", start) + 2]

    firmware = definition("static int dt_reserve_asc_segments_at(") + "\n" + \
        definition("static int dt_reserve_asc_segments(") + "\n" + \
        definition("static int dt_reserve_asc_firmware(")
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef unsigned long u64;
typedef uint32_t u32;
#define SZ_16K 0x4000
#define T6030 0x6030
#define T6041 0x6041
#define T8132 0x8132
/* Only the dram_only segment filter reads properties this way. */
#define ADT_GETPROP(a, n, k, v) ((size_t)0)
static u32 chip_id;
static unsigned int mappings, links, os_logs;
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((a) - 1))
#define bail(...) do { return -1; } while (0)
static int dt_device_dart_va_bits(int fdt_node, int adt_node, u32 *bits) { (void)fdt_node; (void)adt_node; (void)bits; return -1; }
#define PACKED __attribute__((packed))
''' + layout + r'''
static struct adt_segment_ranges segment = {0x100000, 0x200000, 0, 0x4000, 0};
static void *dt, *adt;
static int fdt_path_offset(const void *tree, const char *path)
{ (void)tree; (void)path; return 1; }
static int adt_path_offset(const void *tree, const char *path)
{ (void)tree; (void)path; return 1; }
static uint32_t fdt_get_phandle(const void *tree, int node)
{ (void)tree; (void)node; return 1; }
static int fdt_generate_phandle(const void *tree, u32 *value)
{ (void)tree; *value = 1; return 0; }
static int fdt_setprop_u32(void *tree, int node, const char *name, u32 value)
{ (void)tree; (void)node; (void)name; (void)value; return 0; }
static const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{ (void)tree; (void)node; (void)name; *len = sizeof(segment); return &segment; }
static int dt_get_or_add_reserved_mem(const char *name, const char *compat,
                                      bool no_map, u64 phys, u64 size)
{ (void)name; (void)compat; (void)no_map; (void)phys; (void)size; return 2; }
static int dt_device_set_reserved_mem(int node, const char *name, u32 handle,
                                      u64 iova, u64 size)
{ (void)node; (void)name; (void)handle; (void)iova; (void)size; mappings++; return 0; }
static int fdt_node_offset_by_phandle(const void *tree, u32 handle)
{ (void)tree; (void)handle; return 1; }
static int fdt_appendprop_u32(void *tree, int node, const char *name, u32 value)
{ (void)tree; (void)node; (void)name; (void)value; links++; return 0; }
__attribute__((unused)) static const void *fdt_getprop(const void *tree, int node, const char *name, int *len)
{ (void)tree; (void)node; (void)name; (void)len; return "okay"; }
static int fdt_setprop_empty(void *tree, int node, const char *name)
{ (void)tree; (void)node; assert(!strcmp(name, "apple,dcp-os-log")); os_logs++; return 0; }
''' + firmware + r'''
int main(void)
{
    static const u32 chips[] = {0x8103, 0x8112, 0x6020, 0x8122, T6030, T8132, 0x8152};
    for (unsigned int i = 0; i < sizeof(chips) / sizeof(chips[0]); i++) {
        chip_id = chips[i];
        /* A flags-0xa DCP segment that runs at its physical address: RAM only, marked, no IOVA. */
        segment.unk = 0xa;
        segment.remap = segment.phys;
        mappings = links = os_logs = 0;
        assert(!dt_reserve_asc_firmware("/arm-io/dcp", NULL, "dcp", true, 0));
        assert(os_logs == 1 && !mappings && links == 1);
        mappings = links = os_logs = 0;
        assert(!dt_reserve_asc_firmware("/arm-io/dcpext0", NULL, "dcpext0", true, 0));
        assert(os_logs == 1 && !mappings && links == 1);
        /* A flags-0xa DCP segment with a real remap keeps its mapping. */
        segment.remap = 0x20000000;
        mappings = links = os_logs = 0;
        assert(!dt_reserve_asc_firmware("/arm-io/dcp", NULL, "dcp", true, 0));
        assert(!os_logs && mappings == 1 && links == 1);
        mappings = links = os_logs = 0;
        assert(!dt_reserve_asc_firmware("/arm-io/dcpext0", NULL, "dcpext0", true, 0));
        assert(!os_logs && mappings == 1 && links == 1);
        /* Any other DCP segment, and a flags-0xa segment of another coprocessor, is mapped. */
        segment.remap = segment.phys;
        segment.unk = 2;
        mappings = links = os_logs = 0;
        assert(!dt_reserve_asc_firmware("/arm-io/dcp", NULL, "dcp", true, 0));
        assert(!os_logs && mappings == 1 && links == 1);
        segment.unk = 0xa;
        mappings = links = os_logs = 0;
        assert(!dt_reserve_asc_firmware("/arm-io/isp", NULL, "isp", true, 0));
        assert(!os_logs && mappings == 1 && links == 1);
    }
    return 0;
}
'''
    binary = tmp_path / "dcp-os-log-flag"
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-",
                    "-o", str(binary)], input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)
