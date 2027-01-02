# SPDX-License-Identifier: MIT
"""The T8152 ISP handoff: any tree with an apple,t8152-isp node and the placeholders, through the
shared dt_fill_isp_placeholders(), with production kboot code and real FDTs.

Failure modes covered: a board check that skips a non-J804 tree; the shared fill not reached or
not writing reg/no-map/iommu-addresses; CRCs or IDs published for a refused handoff; a refusal
that leaves partial edits or the ISP enabled; firmware that is not preloaded, not the nub's, or
above the OS memory being handed over; a tree without the ISP being edited.
"""

import subprocess
from pathlib import Path

from host_compiler import require_dtc
from host_handoff_sha256 import handoff_sha256_source
from test_siliconforest_handoff import run_c

ROOT = Path(__file__).resolve().parents[2]

TREE = r'''/dts-v1/;
/ {
    compatible = "apple,j873g", "apple,t8152";
    #address-cells = <2>; #size-cells = <2>;
    chosen { };
    reserved-memory {
        #address-cells = <2>; #size-cells = <2>; ranges;
        isp_fw_text: isp-firmware-text { };
        isp_fw_data: isp-firmware-data { };
        isp_heap: isp-heap { iommu-addresses = <&isp 0x100 0x0 0x0 0x2000000>; };
    };
    soc {
        #address-cells = <2>; #size-cells = <2>; ranges;
        isp: isp@380000000 {
            compatible = "apple,t8152-isp", "apple,isp";
            iommus = <&isp_dart0 0>;
            memory-region = <&isp_fw_text>, <&isp_fw_data>, <&isp_heap>;
            memory-region-names = "text", "data", "heap";
            status = "okay";
        };
        isp_dart0: iommu@3828c0000 { #iommu-cells = <1>; status = "disabled"; };
    };
};
'''


def test_t8152_isp_handoff_shared_fill_or_camera_off(tmp_path):
    require_dtc()
    kboot = (ROOT / "src/kboot.c").read_text()

    def kboot_fn(sig):
        start = kboot.index(sig)
        return kboot[start:kboot.index("\n}", start) + 2] + "\n"

    header = (ROOT / "src/adt.h").read_text()
    start = header.index("struct adt_segment_ranges {")
    layout = header[start:header.index("} PACKED;", start) + len("} PACKED;")]
    dtb = tmp_path / "t8152.dtb"
    subprocess.run(["dtc", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb), "-"],
                   input=TREE, text=True, check=True)
    run_c(tmp_path, "t8152-isp-handoff", '#define DTB_PATH "%s"\n' % dtb + r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"
typedef unsigned long u64;
typedef uint8_t u8;
typedef uint32_t u32;
#define PACKED __attribute__((packed))
#define SZ_16K 0x4000
#define SZ_1M 0x100000
#define ISP_FW_WINDOW_MAX (64 * SZ_1M)
#define DAPF_T8110_MAX_SLICES 16
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((a) - 1))
#define UNUSED(x) (void)(x)
static char log_buf[8192];
#define printf(...) snprintf(log_buf + strlen(log_buf), sizeof(log_buf) - strlen(log_buf), __VA_ARGS__)
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)
struct dapf_window { u64 start, end; };
static int dapf_t8110_ranges(const char *p, int i, struct dapf_window *w, size_t n)
{ (void)p; (void)i; (void)w; (void)n; abort(); }
/* The CRC of what lies at a physical address; the host has no such memory, so name the range. */
static u32 tinf_crc32(const void *data, unsigned int length)
{ return (u32)((uintptr_t)data >> 14) ^ length; }
static struct { u64 phys_base; } cur_boot_args;
static void *dt, *adt;
static unsigned char blob[32768];
''' + layout + r'''
static struct adt_segment_ranges segments[2], nub_segments[2];
static u64 dram_base, dram_size, vm_base;
static u32 sensor, preloaded;
static bool have_isp0;
static const char *names, *uuid;
static int adt_path_offset(const void *tree, const char *path)
{
    (void)tree;
    if (!strcmp(path, "/chosen")) return 2;
    if (!strcmp(path, "/arm-io/isp")) return 3;
    if (!strcmp(path, "/arm-io/dart-isp")) return 4;
    if (!strcmp(path, "/arm-io/isp/iop-isp-nub")) return 5;
    if (!strcmp(path, "/arm-io/isp0") && have_isp0) return 6;
    return -1;
}
static const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    (void)tree;
    if (node == 2 && !strcmp(name, "dram-base")) { *len = 8; return &dram_base; }
    if (node == 2 && !strcmp(name, "dram-size")) { *len = 8; return &dram_size; }
    if (node == 3 && !strcmp(name, "segment-names")) { *len = strlen(names) + 1; return names; }
    if (node == 3 && !strcmp(name, "segment-ranges")) { *len = sizeof(segments); return segments; }
    if (node == 3 && !strcmp(name, "sensor-type")) { *len = 4; return &sensor; }
    if (node == 4 && !strcmp(name, "vm-base")) { *len = 8; return &vm_base; }
    if (node == 5 && !strcmp(name, "pre-loaded")) { *len = 4; return &preloaded; }
    if (node == 5 && !strcmp(name, "segment-ranges")) { *len = sizeof(nub_segments); return nub_segments; }
    if (node == 5 && !strcmp(name, "uuid") && uuid) { *len = strlen(uuid) + 1; return uuid; }
    return NULL;
}
static int get_value(int node, const char *name, void *out, size_t cap)
{
    u32 len = 0;
    const void *p = adt_getprop(adt, node, name, &len);
    if (!p || len > cap) return -1;
    memcpy(out, p, len);
    return len;
}
#define ADT_GETPROP(a, n, k, v) get_value(n, k, v, sizeof(*(v)))
''' + handoff_sha256_source(kboot) + kboot_fn("static int dt_display_transaction(") +
        kboot_fn("static bool dt_isp_has_placeholders(") +
        kboot_fn("static int dt_fill_isp_placeholders(") +
        "static const char *t8152_isp_why;\n" +
        kboot_fn("static int dt_set_t8152_isp_one(") +
        kboot_fn("static void dt_set_t8152_isp(") + r'''
static unsigned char pristine[32768];
static void world(void)
{
    FILE *f = fopen(DTB_PATH, "rb");
    unsigned char raw[8192];
    size_t n = fread(raw, 1, sizeof(raw), f);
    fclose(f);
    assert(n > 0);
    memset(blob, 0, sizeof(blob));
    assert(!fdt_open_into(raw, blob, sizeof(blob)));
    dt = blob;
    memcpy(pristine, blob, sizeof(blob));
    log_buf[0] = 0;
    dram_base = 0x10000000000ULL;
    dram_size = 0x400000000ULL;
    vm_base = 0x10000000000ULL;
    cur_boot_args.phys_base = 0x10008000000ULL;
    names = "__TEXT;__DATA";
    sensor = 0x1c;
    preloaded = 1;
    have_isp0 = false;
    uuid = "01234567-89ab-cdef-0123-456789abcdef";
    segments[0] = (struct adt_segment_ranges){.phys = 0x10000d30000ULL, .iova = 0,
        .remap = 0x10000000000ULL, .size = 0xca4000, .unk = 1};
    segments[1] = (struct adt_segment_ranges){.phys = 0x10001f40000ULL, .iova = 0xca4000,
        .remap = 0x10000ca4000ULL, .size = 0x746000};
    memcpy(nub_segments, segments, sizeof(segments));
}
static const char *isp_status(void)
{
    const char *s = fdt_getprop(dt, fdt_path_offset(dt, "/soc/isp@380000000"), "status", NULL);
    return s ? s : "okay";
}
static void check_region(const char *path, u64 phys, u64 iova, u64 size)
{
    int node = fdt_path_offset(dt, path), len;
    const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
    assert(reg && len == 16 && fdt64_ld(reg) == phys && fdt64_ld(reg + 1) == size);
    assert(fdt_getprop(dt, node, "no-map", &len) && !len);
    const fdt32_t *map = fdt_getprop(dt, node, "iommu-addresses", &len);
    u32 isp = fdt_get_phandle(dt, fdt_path_offset(dt, "/soc/isp@380000000"));
    assert(map && len == 20 && fdt32_ld(map) == isp);
    assert((((u64)fdt32_ld(map + 1) << 32) | fdt32_ld(map + 2)) == iova);
    assert((((u64)fdt32_ld(map + 3) << 32) | fdt32_ld(map + 4)) == size);
}
static void refused(const char *why)
{
    dt_set_t8152_isp();
    assert(strstr(log_buf, why));
    assert(!strcmp(isp_status(), "disabled"));
    /* Nothing of the refused handoff stays: placeholders empty, nothing published. */
    for (int i = 0; i < 2; i++) {
        int node = fdt_path_offset(dt, i ? "/reserved-memory/isp-firmware-data"
                                         : "/reserved-memory/isp-firmware-text");
        assert(node >= 0 && !fdt_getprop(dt, node, "reg", NULL) &&
               !fdt_getprop(dt, node, "no-map", NULL) &&
               !fdt_getprop(dt, node, "iommu-addresses", NULL));
    }
    int chosen = fdt_path_offset(dt, "/chosen");
    assert(!fdt_getprop(dt, chosen, "aurora,isp-text-crc32", NULL) &&
           !fdt_getprop(dt, chosen, "aurora,isp-data-crc32", NULL));
    int isp = fdt_path_offset(dt, "/soc/isp@380000000");
    assert(!fdt_getprop(dt, isp, "apple,platform-id", NULL) &&
           !fdt_getprop(dt, isp, "apple,firmware-uuid", NULL));
}
int main(void)
{
    char crc[9];
    int len;

    /* Handed over on a non-J804 board: the shared fill, the CRCs, the IDs; status untouched. */
    world();
    dt_set_t8152_isp();
    check_region("/reserved-memory/isp-firmware-text", 0x10000d30000ULL, 0x10000000000ULL,
                 0xca4000);
    check_region("/reserved-memory/isp-firmware-data", 0x10001f40000ULL, 0x10000ca4000ULL,
                 0x748000);
    int chosen = fdt_path_offset(dt, "/chosen");
    snprintf(crc, sizeof(crc), "%08x", tinf_crc32((void *)0x10000d30000ULL, 0xca4000));
    assert(!strcmp(fdt_getprop(dt, chosen, "aurora,isp-text-crc32", NULL), crc));
    snprintf(crc, sizeof(crc), "%08x", tinf_crc32((void *)0x10001f40000ULL, 0x748000));
    assert(!strcmp(fdt_getprop(dt, chosen, "aurora,isp-data-crc32", NULL), crc));
    int isp = fdt_path_offset(dt, "/soc/isp@380000000");
    const fdt32_t *id = fdt_getprop(dt, isp, "apple,platform-id", &len);
    assert(id && len == 4 && fdt32_ld(id) == 0x1c);
    assert(!strcmp(fdt_getprop(dt, isp, "apple,firmware-uuid", NULL), uuid));
    assert(!strcmp(isp_status(), "okay"));
    assert(strstr(log_buf, "T8152 ISP firmware 01234567-89ab-cdef-0123-456789abcdef kept"));

    /* No UUID in the nub: handed over without one. */
    world();
    uuid = NULL;
    dt_set_t8152_isp();
    assert(fdt_getprop(dt, fdt_path_offset(dt, "/soc/isp@380000000"), "apple,platform-id", NULL));
    assert(!fdt_getprop(dt, fdt_path_offset(dt, "/soc/isp@380000000"), "apple,firmware-uuid", NULL));

    /* Refusals: the T8152 checks around the shared fill, and the shared fill's own. */
    world(); preloaded = 0; refused("not handed over: the ADT does not describe a preloaded");
    world(); nub_segments[1].size = 0x748000; refused("does not describe a preloaded");
    world(); names = "__TEXT;__DATA;__OSLOG"; refused("does not describe a preloaded");
    world(); sensor = 0; refused("does not describe a preloaded");
    world(); have_isp0 = true; refused("does not describe a preloaded");
    world(); cur_boot_args.phys_base = 0x10002000000ULL; refused("not below the OS memory");
    world(); vm_base = 0x20000000000ULL; refused("does not match");
    world(); segments[1].remap = 0x10003000000ULL; memcpy(nub_segments, segments, sizeof(segments));
    refused("outside firmware window");

    /* A tree without the ISP node, or without the placeholders, is not edited. */
    world();
    assert(!fdt_del_node(dt, fdt_path_offset(dt, "/soc/isp@380000000")));
    memcpy(pristine, blob, sizeof(blob));
    dt_set_t8152_isp();
    assert(!memcmp(blob, pristine, sizeof(blob)) && !log_buf[0]);
    world();
    assert(!fdt_del_node(dt, fdt_path_offset(dt, "/reserved-memory/isp-firmware-data")));
    memcpy(pristine, blob, sizeof(blob));
    dt_set_t8152_isp();
    assert(!memcmp(blob, pristine, sizeof(blob)) && !log_buf[0]);
    return 0;
}
''')


def test_t8152_isp_and_ave_call_site():
    kboot = (ROOT / "src/kboot.c").read_text()
    start = kboot.index("static int dt_prepare_t8152(void)\n{")
    body = kboot[start:kboot.index("\n}\n", start)]
    minimal = body[body.index('"aurora,minimal-boot"'):body.index("if (dt_set_dcp_state_t8152())")]
    # Both run in the minimal-boot branch, after the display and dcpext hand-offs: the ISP one
    # never fatal, the AVE one fatal only where dt_set_ave() is fatal on every other chip.
    dcpext = minimal.index("dt_set_dcpext_t8152();")
    assert dcpext < minimal.index("    dt_set_t8152_isp();\n") < minimal.index(
        "if (dt_set_ave())\n            return -1;")
    assert body.count("dt_set_t8152_isp();") == 1 and body.count("dt_set_ave()") == 1
