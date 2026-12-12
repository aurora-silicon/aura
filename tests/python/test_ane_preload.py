# SPDX-License-Identifier: MIT
"""The M2, M3, M3 Pro, M3 Max, M4, M4 Pro, M5 Pro and A18 Pro ANE preload handoff: reservations, memory regions
and firmware IOVAs.

Runs kboot.c's dt_set_ane_firmware(), dt_set_ane_node(), dt_ane_fill_region() and
dt_get_or_add_reserved_mem() as they are, on real FDTs built with aura's libfdt, against a
fake ADT. Segment values are the J516s and J615 27.2 /arm-io/ane, J516c 27.2 /arm-io/ane0, J616s 26.6.2 /arm-io/ane0, the Neo (J700)
26.6.2 /arm-io/ane, the J713 26.6.2 /arm-io/ane and the J714s and J716c 27.0 /arm-io/ane0
segment-ranges, and the J473 27.2 /arm-io/ane (M2, optional: its 13.5 disk path stays). The T6050 DTs also have a soc@200000000 ahead of the /soc that holds the ANE,
which libfdt resolves "/soc" to.
"""

from pathlib import Path

import pytest
from test_siliconforest_handoff import run_c

ROOT = Path(__file__).resolve().parents[2]


BOARDS = {
    "j516c": dict(compat="apple,t6031-ane", node="ane@3c8000000", adt="/arm-io/ane0",
                  text=0x10000C34000, data=0x100016F0000, text_sz=0xC8000, data_sz=0x2A4000,
                  data_iova=0x100000C8000, phys_base=0x10002000000, sibling=0, nub_preload=1,
                  nub_name="iop-ane0-nub"),
    "j516s": dict(compat="apple,t6030-ane", node="ane@308000000", adt="/arm-io/ane",
                  text=0x1000090C000, data=0x1000157C000, text_sz=0xC8000, data_sz=0x2A4000,
                  data_iova=0x100000C8000, phys_base=0x10002000000, sibling=0, nub_preload=1),
    "j615": dict(compat="apple,t8122-ane", node="ane@310000000", adt="/arm-io/ane",
                 text=0x100009C4000, data=0x100015D0000, text_sz=0xC8000, data_sz=0x2A4000,
                 data_iova=0x100000C8000, phys_base=0x10002000000, sibling=0, nub_preload=1),
    "j616s": dict(compat="apple,t6041-ane", node="ane@484000000", adt="/arm-io/ane0",
                  text=0x100009D8000, data=0x1000196C000, text_sz=0xC0000, data_sz=0x2AC000,
                  data_iova=0x100000C0000, phys_base=0x10002000000, sibling=0, nub_preload=0),
    "j700": dict(compat="apple,t8140-ane", node="ane@400000000", adt="/arm-io/ane",
                 text=0x10000768000, data=0x100019A0000, text_sz=0xC0000, data_sz=0x2AC000,
                 data_iova=0x100000C0000, phys_base=0x10002000000, sibling=0, nub_preload=0),
    "j713": dict(compat="apple,t8132-ane", node="ane@500000000", adt="/arm-io/ane",
                 text=0x10000AC8000, data=0x10001A2C000, text_sz=0xC0000, data_sz=0x2AC000,
                 data_iova=0x100000C0000, phys_base=0x10002000000, sibling=0, nub_preload=0),
    "j714s": dict(compat="apple,t6050-ane", node="neural-processor@508000000",
                  adt="/arm-io/ane0", text=0x10000DC0000, data=0x10002114000, text_sz=0xC0000,
                  data_sz=0x2AC000, data_iova=0x100000C0000, phys_base=0x10003B40000,
                  sibling=1, nub_preload=0),
    "j716c": dict(compat="apple,t6050-ane", node="neural-processor@508000000",
                  adt="/arm-io/ane0", text=0x10000DC0000, data=0x10002268000, text_sz=0xC0000,
                  data_sz=0x2AC000, data_iova=0x100000C0000, phys_base=0x10003DC8000,
                  sibling=1, nub_preload=0),
    "j473": dict(compat="apple,t8112-ane", node="ane@26a000000", adt="/arm-io/ane",
                 text=0x80093C000, data=0x800BE8000, text_sz=0xD8000, data_sz=0x614000,
                 data_iova=0x8000D8000, phys_base=0x802000000, sibling=0, nub_preload=0,
                 dram=0x800000000, optional=1),
    "j873g": dict(compat="apple,t8152-ane", node="ane@418000000", adt="/arm-io/ane",
                  text=0x100014E8000, data=0x100030C4000, text_sz=0xC4000, data_sz=0x2AC000,
                  data_iova=0x100000C4000, phys_base=0x10004000000, sibling=0, nub_preload=1),
}


@pytest.mark.parametrize("board", sorted(BOARDS))
def test_ane_preload_handoff(tmp_path, board):
    b = BOARDS[board]
    source = (ROOT / "src/kboot.c").read_text()

    def function(name):
        start = source.index("static int " + name + "(")
        return source[start:source.index("\n}", start) + 2] + "\n"

    start = source.index("static const char *const ane_compatibles[]")
    end = source.index("\n}", source.index("static int dt_set_ane_firmware(void)")) + 2
    production = function("dt_get_or_add_reserved_mem") + source[start:end] + "\n"
    header = (ROOT / "src/adt.h").read_text()
    start = header.index("struct adt_segment_ranges {")
    layout = header[start:header.index("} PACKED;", start) + len("} PACKED;")]
    program = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"
#define ESP_STAGE2 1
typedef unsigned long u64;
typedef uint32_t u32;
#define PACKED __attribute__((packed))
#define SZ_16K 16384
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((a) - 1))
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)
static void *dt, *adt;
static bool el2 = true;
static bool in_el2(void) { return el2; }
static struct { u64 phys_base; } cur_boot_args = { @PHYS_BASE@UL };
''' + layout + r'''
static struct adt_segment_ranges segments[2];
static const char *segment_names;
static u32 names_len, segments_len, preloaded, nub_preloaded, alt_nub_preloaded;
static bool have_ane0, have_parent_preloaded, have_nub, have_nub_preloaded;
static bool have_alt_nub, have_alt_nub_preloaded;
static u64 dram_base;

static int adt_path_offset(void *tree, const char *path)
{
    (void)tree;
    if (!strcmp(path, "@ADT@"))
        return have_ane0 ? 1 : -1;
    if (!strcmp(path, "/chosen"))
        return 2;
    return -1;
}
static int adt_subnode_offset(void *tree, int parent, const char *name)
{
    (void)tree;
    if (parent == 1 && !strcmp(name, "@NUB_NAME@"))
        return have_nub ? 3 : -1;
    if (parent == 1 && !strcmp(name, "@ALT_NUB_NAME@"))
        return have_alt_nub ? 4 : -1;
    return -1;
}
static const void *adt_getprop(void *tree, int node, const char *name, u32 *len)
{
    (void)tree;
    assert(node == 1);
    if (!strcmp(name, "segment-ranges")) {
        *len = segments_len;
        return segments;
    }
    assert(!strcmp(name, "segment-names"));
    *len = names_len;
    return segment_names;
}
static int adt_getprop_copy(void *tree, int node, const char *name, void *out, size_t len)
{
    (void)tree;
    if (node == 1 && !strcmp(name, "pre-loaded") && len == 4) {
        if (!have_parent_preloaded)
            return -1;
        memcpy(out, &preloaded, 4);
        return 4;
    }
    if (node == 3 && !strcmp(name, "pre-loaded") && len == 4) {
        if (!have_nub_preloaded)
            return -1;
        memcpy(out, &nub_preloaded, 4);
        return 4;
    }
    if (node == 4 && !strcmp(name, "pre-loaded") && len == 4) {
        if (!have_alt_nub_preloaded)
            return -1;
        memcpy(out, &alt_nub_preloaded, 4);
        return 4;
    }
    if (node == 2 && !strcmp(name, "dram-base") && len == 8) {
        memcpy(out, &dram_base, 8);
        return 8;
    }
    return -1;
}
#define ADT_GETPROP(a, n, k, v) adt_getprop_copy(a, n, k, (v), sizeof(*(v)))
''' + production + r'''
static unsigned char blob[16384], before[16384];

static void reset_adt(void)
{
    el2 = true;
    have_ane0 = true;
    have_parent_preloaded = !@NUB_PRELOAD@;
    preloaded = have_parent_preloaded ? 1 : 0;
    have_nub = @NUB_PRELOAD@;
    have_nub_preloaded = @NUB_PRELOAD@;
    nub_preloaded = @NUB_PRELOAD@ ? 1 : 0;
    have_alt_nub = false;
    have_alt_nub_preloaded = false;
    alt_nub_preloaded = 0;
    dram_base = @DRAM@UL;
    segments[0] = (struct adt_segment_ranges){@TEXT@UL, 0, @DRAM@UL, @TEXT_SZ@, 1};
    segments[1] = (struct adt_segment_ranges){@DATA@UL, @TEXT_SZ@, @DATA_IOVA@UL,
                                              @DATA_SZ@, 0};
    segments_len = sizeof(segments);
    segment_names = "__TEXT;__DATA";
    names_len = 14;
}

/* placeholders: the shipping DT form; otherwise an older DT without memory regions. */
static void build(bool placeholders, const char *status, bool ane)
{
    dt = blob;
    assert(!fdt_create_empty_tree(dt, sizeof(blob)));
    assert(!fdt_setprop_u32(dt, 0, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, 0, "#size-cells", 2));
    int resv = fdt_add_subnode(dt, 0, "reserved-memory");
    assert(resv >= 0);
    assert(!fdt_setprop_u32(dt, resv, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, resv, "#size-cells", 2));
    assert(!fdt_setprop_empty(dt, resv, "ranges"));
    if (placeholders) {
        const char *names[2] = {"ane-firmware-text@0", "ane-firmware-data@0"};
        for (int i = 0; i < 2; i++) {
            u64 zero[2] = {0, 0};
            resv = fdt_path_offset(dt, "/reserved-memory");
            int n = fdt_add_subnode(dt, resv, names[i]);
            assert(n >= 0);
            assert(!fdt_setprop_string(dt, n, "compatible", "apple,asc-mem"));
            assert(!fdt_setprop(dt, n, "reg", zero, sizeof(zero)));
            assert(!fdt_setprop_empty(dt, n, "no-map"));
            assert(!fdt_setprop_string(dt, n, "status", "disabled"));
            assert(!fdt_setprop_u32(dt, n, "phandle", 0x10 + i));
        }
    }
    assert(fdt_add_subnode(dt, 0, "chosen") >= 0);
    int soc = fdt_add_subnode(dt, 0, "soc");
    assert(soc >= 0);
    if (!ane)
        return;
    int n = fdt_add_subnode(dt, soc, "@NODE@");
    assert(n >= 0);
    assert(!fdt_setprop_string(dt, n, "compatible", "@COMPAT@"));
    assert(!fdt_setprop_string(dt, n, "status", status));
    if (placeholders) {
        fdt32_t regions[2] = {cpu_to_fdt32(0x10), cpu_to_fdt32(0x11)};
        assert(!fdt_setprop(dt, n, "memory-region", regions, sizeof(regions)));
        assert(!fdt_setprop(dt, n, "memory-region-names", "firmware-text\0firmware-data", 28));
    }
    /* Added last, so it comes first: "/soc" now resolves to it, as on T6050. */
    if (@SIBLING@)
        assert(fdt_add_subnode(dt, 0, "soc@200000000") >= 0);
}

/* By compatible: with a soc@ sibling, "/soc/..." is not the ANE's path. */
static int ane_node(void)
{
    return fdt_node_offset_by_compatible(dt, -1, "@COMPAT@");
}

static const char *status(void)
{
    return fdt_getprop(dt, ane_node(), "status", NULL);
}

static void check_region(const fdt32_t *regions, int i, const char *name, u64 phys, u64 size)
{
    int n = fdt_node_offset_by_phandle(dt, fdt32_ld(&regions[i]));
    assert(n >= 0);
    assert(fdt_parent_offset(dt, n) == fdt_path_offset(dt, "/reserved-memory"));
    assert(!strcmp(fdt_get_name(dt, n, NULL), name));
    int len;
    const fdt64_t *reg = fdt_getprop(dt, n, "reg", &len);
    assert(reg && len == 16 && fdt64_ld(&reg[0]) == phys && fdt64_ld(&reg[1]) == size);
    assert(fdt_getprop(dt, n, "no-map", NULL));
    const char *st = fdt_getprop(dt, n, "status", NULL);
    assert(!st || !strcmp(st, "okay"));
}

static const char *marker(void)
{
    return fdt_getprop(dt, fdt_path_offset(dt, "/chosen"), "apple,ane-cold-boot", NULL);
}

static void check_handoff(const char *want_status)
{
    int ane = ane_node();
    int len;
    const char *m = fdt_getprop(dt, fdt_path_offset(dt, "/chosen"), "apple,ane-cold-boot", &len);
    assert(m && len == 28 && !strcmp(m, "raw-no-xnu-ane-untouched-v1"));
    assert(!strcmp(status(), want_status));
    const fdt32_t *regions = fdt_getprop(dt, ane, "memory-region", &len);
    assert(regions && len == 8);
    check_region(regions, 0, "ane-firmware-text@@TEXTN@", @TEXT@UL, @TEXT_SZ@);
    check_region(regions, 1, "ane-firmware-data@@DATAN@", @DATA@UL, @DATA_SZ@);
    const char *names = fdt_getprop(dt, ane, "memory-region-names", &len);
    assert(names && len == 28 && !memcmp(names, "firmware-text\0firmware-data", 28));
    const fdt64_t *iovas = fdt_getprop(dt, ane, "apple,firmware-iovas", &len);
    assert(iovas && len == 16);
    assert(fdt64_ld(&iovas[0]) == @DRAM@UL && fdt64_ld(&iovas[1]) == @DATA_IOVA@UL);
    /* Only the optional (M2) handoff says that a disk image must not be used. */
    assert(!fdt_getprop(dt, ane, "apple,firmware-preloaded", NULL) == !@OPTIONAL@);
}

/*
 * A refused handoff disables the node and never reserves anything. An optional
 * (M2) handoff leaves the FDT byte for byte as it was: the disk loader stays.
 */
static void check_refused(void (*fault)(void), const char *what)
{
    for (int form = 0; form < 2; form++) {
        reset_adt();
        fault();
        build(form, "okay", true);
        memcpy(before, blob, sizeof(blob));
        assert(dt_set_ane_firmware() == 0);
        if (@OPTIONAL@) {
            assert(!memcmp(before, blob, sizeof(blob)));
            printf("optional skipped (%s, %s DT): ok\n", what, form ? "placeholder" : "older");
            continue;
        }
        assert(!strcmp(status(), "disabled"));
        int resv = fdt_path_offset(dt, "/reserved-memory");
        int count = 0, child;
        fdt_for_each_subnode(child, dt, resv) {
            const char *st = fdt_getprop(dt, child, "status", NULL);
            assert(form && st && !strcmp(st, "disabled"));
            count++;
        }
        assert(count == (form ? 2 : 0));
        assert(!fdt_getprop(dt, ane_node(), "apple,firmware-iovas", NULL));
        assert(!marker());
        printf("refused (%s, %s DT): ok\n", what, form ? "placeholder" : "older");
    }
}

static void no_ane0(void) { have_ane0 = false; }
static void not_preloaded(void) { preloaded = 0; nub_preloaded = 0; }
static void missing_preloaded(void) { have_parent_preloaded = false; have_nub = false; }
static void three_segments(void) { segments_len = sizeof(segments) + 32; }
static void wrong_names(void) { segment_names = "__DATA;__TEXT"; }
static void unterminated_names(void) { segment_names = "__TEXT;__DATAX"; names_len = 14; }
static void above_os(void) { segments[1].phys = cur_boot_args.phys_base - 0x4000; }
static void below_dram(void) { segments[0].phys = dram_base - 0x100000; }
static void unaligned(void) { segments[0].phys += 0x1000; }
static void no_remap(void) { segments[1].remap = 0; }
static void overlap(void) { segments[1].phys = segments[0].phys + 0x4000; }
static void iova_overlap(void) { segments[1].remap = segments[0].remap; }
static void empty(void) { segments[0].size = 0; }

int main(void)
{
    /* Shipping DT: disabled node, placeholders filled in place, status kept. */
    reset_adt();
    build(true, "disabled", true);
    assert(dt_set_ane_firmware() == 0);
    check_handoff("disabled");
    printf("placeholders filled, node stays disabled: ok\n");

    /* An enabled node is handed over and stays enabled. */
    reset_adt();
    build(true, "okay", true);
    assert(dt_set_ane_firmware() == 0);
    check_handoff("okay");
    printf("enabled node keeps okay: ok\n");

    /* An older DT without memory regions gets them added. */
    reset_adt();
    build(false, "okay", true);
    assert(dt_set_ane_firmware() == 0);
    check_handoff("okay");
    printf("older DT gets regions added: ok\n");

    /* Names without the terminating NUL are accepted. */
    reset_adt();
    names_len = 13;
    build(true, "okay", true);
    assert(dt_set_ane_firmware() == 0);
    check_handoff("okay");
    printf("unterminated ADT names: ok\n");

    /* No ANE node: the DT is not touched. */
    reset_adt();
    build(true, "okay", false);
    memcpy(before, blob, sizeof(blob));
    assert(dt_set_ane_firmware() == 0);
    assert(!memcmp(before, blob, sizeof(blob)));
    printf("no ANE node, DT unchanged: ok\n");

    /*
     * Under a hypervisor (EL1 guest) the regions are handed over without the marker. An
     * optional handoff has no cold ownership there, so a valid native-size ADT leaves the
     * FDT exactly as it was (no apple,firmware-preloaded: the legacy loader stays usable).
     */
    for (int form = 0; form < 2; form++) {
        reset_adt();
        el2 = false;
        build(form, "okay", true);
        memcpy(before, blob, sizeof(blob));
        assert(dt_set_ane_firmware() == 0);
        assert(!marker());
        assert(!strcmp(status(), "okay"));
        if (@OPTIONAL@) {
            assert(!memcmp(before, blob, sizeof(blob)));
            assert(!fdt_getprop(dt, ane_node(), "apple,firmware-preloaded", NULL));
            assert(!fdt_getprop(dt, ane_node(), "apple,firmware-iovas", NULL));
        } else {
            assert(fdt_getprop(dt, ane_node(), "apple,firmware-iovas", NULL));
        }
    }
    printf("EL1 guest: no cold-boot marker, optional handoff leaves the FDT: ok\n");

    check_refused(no_ane0, "no ADT node");
    check_refused(not_preloaded, "not preloaded");
    check_refused(missing_preloaded, "pre-loaded absent on parent and nub");
    check_refused(three_segments, "three segments");
    check_refused(wrong_names, "segment order");
    check_refused(unterminated_names, "segment names");
    check_refused(above_os, "segment reaches the OS");
    check_refused(below_dram, "segment below DRAM");
    check_refused(unaligned, "unaligned segment");
    check_refused(no_remap, "no device address");
    check_refused(overlap, "overlapping segments");
    check_refused(iova_overlap, "overlapping device addresses");
    check_refused(empty, "empty segment");

    /* A placeholder phandle outside /reserved-memory is refused. */
    reset_adt();
    build(true, "okay", true);
    int soc = fdt_parent_offset(dt, ane_node());
    int stray = fdt_add_subnode(dt, soc, "stray");
    assert(stray >= 0 && !fdt_setprop_u32(dt, stray, "phandle", 0x20));
    fdt32_t regions[2] = {cpu_to_fdt32(0x10), cpu_to_fdt32(0x20)};
    assert(!fdt_setprop(dt, ane_node(), "memory-region", regions, sizeof(regions)));
    memcpy(before, blob, sizeof(blob));
    assert(dt_set_ane_firmware() == 0);
    if (@OPTIONAL@)
        assert(!memcmp(before, blob, sizeof(blob)));
    else
        assert(!strcmp(status(), "disabled"));
    printf("stray placeholder refused: ok\n");
    /* Two-child ADT: preserve iop-ane-nub priority and fall back only when pre-loaded!=1. */
    reset_adt();
    have_parent_preloaded = false;
    preloaded = 0;
    have_nub = true;
    have_nub_preloaded = true;
    nub_preloaded = 1;
    have_alt_nub = true;
    have_alt_nub_preloaded = false;
    alt_nub_preloaded = 0;
    build(true, "okay", true);
    assert(dt_set_ane_firmware() == 0);
    check_handoff("okay");

    reset_adt();
    have_parent_preloaded = false;
    preloaded = 0;
    have_nub = true;
    have_nub_preloaded = false;
    nub_preloaded = 0;
    have_alt_nub = true;
    have_alt_nub_preloaded = true;
    alt_nub_preloaded = 1;
    build(true, "okay", true);
    assert(dt_set_ane_firmware() == 0);
    check_handoff("okay");

    reset_adt();
    have_parent_preloaded = false;
    preloaded = 0;
    have_nub = true;
    have_nub_preloaded = true;
    nub_preloaded = 0;
    have_alt_nub = true;
    have_alt_nub_preloaded = false;
    alt_nub_preloaded = 0;
    build(true, "okay", true);
    memcpy(before, blob, sizeof(blob));
    assert(dt_set_ane_firmware() == 0);
    if (@OPTIONAL@)
        assert(!memcmp(before, blob, sizeof(blob)));
    else
        assert(!strcmp(status(), "disabled"));
    printf("two-child nub fallback: ok\n");

    return 0;
}
'''
    nub_name = b.get("nub_name", "iop-ane-nub")
    alt_nub_name = "iop-ane-nub" if nub_name == "iop-ane0-nub" else "iop-ane0-nub"
    for key, value in (("@ADT@", b["adt"]), ("@COMPAT@", b["compat"]), ("@NODE@", b["node"]),
                       ("@TEXTN@", "%x" % b["text"]), ("@DATAN@", "%x" % b["data"]),
                       ("@TEXT@", "0x%x" % b["text"]), ("@DATA@", "0x%x" % b["data"]),
                       ("@TEXT_SZ@", "0x%x" % b["text_sz"]), ("@DATA_SZ@", "0x%x" % b["data_sz"]),
                       ("@DATA_IOVA@", "0x%x" % b["data_iova"]),
                       ("@PHYS_BASE@", "0x%x" % b["phys_base"]), ("@SIBLING@", str(b["sibling"])),
                       ("@NUB_PRELOAD@", str(b["nub_preload"])),
                       ("@NUB_NAME@", nub_name),
                       ("@ALT_NUB_NAME@", alt_nub_name),
                       ("@DRAM@", "0x%x" % b.get("dram", 0x10000000000)),
                       ("@OPTIONAL@", str(b.get("optional", 0)))):
        program = program.replace(key, value)
    run_c(tmp_path, "ane-preload-" + board, program)


def test_t8152_ane_call_site():
    source = (ROOT / "src/kboot.c").read_text()
    start = source.index("static int dt_prepare_t8152(void)\n{")
    body = source[start:source.index("\n}\n", start)]
    m_start = body.index('if (fdt_getprop(dt, 0, "aurora,minimal-boot", NULL)) {')
    minimal = body[m_start:body.index("\n    }\n", m_start)]
    assert "dt_set_ane_firmware" not in minimal
    assert body.count("dt_set_ane_firmware()") == 1
    assert "#ifdef ESP_STAGE2\n    if (dt_set_ane_firmware())\n        return -1;\n#endif\n" in body
    assert body.index("dt_set_ane_firmware()") < body.index("dt_set_memory()")
