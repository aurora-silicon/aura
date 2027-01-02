# SPDX-License-Identifier: MIT
"""dcpext-only display arming (aura#741 item 3), with kboot.c's own functions and real FDTs.

An ADT with external display processors (iop-dcpextN-nub) but no internal DCP (no /arm-io/dcp,
no /arm-io/disp0), the M3 Ultra Mac Studio's shape, arms each dcpext from its own nub. A T6031
laptop ADT (with dcp and disp0) keeps the internal-handoff path, byte for byte.
"""

import re
from pathlib import Path

from test_siliconforest_handoff import run_c

ROOT = Path(__file__).resolve().parents[2]
SOURCE = (ROOT / "src/kboot.c").read_text()


def function(name, kind="static int "):
    start = SOURCE.index(kind + name + "(")
    return SOURCE[start:SOURCE.index("\n}", start) + 2] + "\n"


def table(name):
    end = SOURCE.index("} " + name + "[] = {")
    start = SOURCE.rindex("static const struct {", 0, end)
    return SOURCE[start:SOURCE.index("\n};", end) + 3] + "\n"


def test_dispatch_keys_on_adt_shape_not_board():
    """dt_set_display(): the dcpext-only path is chosen by the ADT, never by a board or chip."""
    body = SOURCE[SOURCE.index("static int dt_set_display(void)\n{"):]
    body = body[:body.index("\n}\n")]
    # The T6031/T6034/T8122/T6030 branch: dcpext-only first, else exactly the old call.
    assert ("        if (adt_dcpext_only())\n"
            "            dt_reserve_dcpext_only();\n"
            "        else if (!fdt_node_check_compatible(dt, 0, \"apple,t8122\") ||\n"
            "                 !fdt_node_check_compatible(dt, 0, \"apple,t6031\") || t6034_tree(dt))\n"
            "            dt_reserve_dcpext_firmware(false);\n") in body
    # The T6032 branch no longer refuses the external processors.
    t6032 = body[body.index('"apple,t6032")'):]
    t6032 = t6032[:t6032.index("} else if")]
    assert "dt_reserve_dcpext_only();" in t6032
    for name in ("adt_dcpext_only", "dt_dcpext_only_armed", "dt_reserve_dcpext_only_one"):
        kind = "static int " if name.endswith("_one") else "static bool "
        text = function(name, kind)
        assert not re.search(r"chip_id|check_compatible\(dt, 0|apple,j5", text), name
    text = function("dt_reserve_dcpext_only", "static void ")
    assert not re.search(r"chip_id|check_compatible\(dt, 0|apple,j5", text)


def test_dcpext_only_arms_from_each_nub_and_t6031_laptop_unchanged(tmp_path):
    start = SOURCE.index("static const char dcpext_aliases")
    aliases = SOURCE[start:SOURCE.index("\n};", start) + 3]
    header = (ROOT / "src/adt.h").read_text()
    start = header.index("struct adt_segment_ranges {")
    layout = header[start:header.index("} PACKED;", start) + len("} PACKED;")]
    run_c(tmp_path, "dcpext-only", r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"
typedef unsigned long u64;
_Static_assert(sizeof(u64) == 8, "the aura host fixture requires an LP64 host");
typedef uint32_t u32;
#define PACKED __attribute__((packed))
#define T8122 0x8122
#define T6031 0x6031
#define T6032 0x6032
#define T6034 0x6034
#define T6000 0x6000
#define T6001 0x6001
#define T6002 0x6002
#define SZ_16K 16384
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((a) - 1))
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define T8122_DCPEXT_READY "apple,t8122-dcpext-firmware-ready"
#define T6031_DCPEXT_READY "apple,t6031-dcpext-firmware-ready"
#define READY T6031_DCPEXT_READY
#define bail(...) do { return -1; } while (0)
enum fw_version { V14_7 = 147, V26_6_2 = 2662, V27_2 = 272 };
static struct { enum fw_version version; char string[16]; } os_firmware = {V27_2, "27.2"};
static void *dt, *adt;
static u32 chip_id = T6032;
static bool chosen_lost;
/* kboot_t6031.c's t6034_tree(), as built into aura. */
static bool t6034_tree(const void *tree)
{
    return chip_id == T6034 && !fdt_node_check_compatible(tree, 0, "apple,t6034");
}
static int dt_ext26_retain_cpu(const char *alias) { assert(0); return -1; }
static void dt_ext26_step(const char *step) { (void)step; }
static void dt_ext26_result(int error) { assert(0); }
static int dt_ext26_reserve(const char *alias) { assert(0); return -1; }
static int dt_ext26_snapshot(const char *alias) { assert(0); return -1; }
static int dt_reserve_asc_firmware(const char *path, const char *alt, const char *alias,
                                   bool remap, u64 base) { assert(0); return -1; }
static int dt_enable_dcp_with_typec_routes(const char *alias) { assert(0); return -1; }

/* The DART walk has its own fixture (test_dcpext_inherited_darts.py). */
static int darts_result, darts_calls;
static int dt_dcpext_inherited_darts(const char *alias) { darts_calls++; return darts_result; }
static unsigned char blob[32768];
''' + layout + r'''
/* The ADT: /chosen, an optional internal dcp/disp0, and dcpext0..2 nubs. */
#define NEXT 3
static bool has_dcp, has_disp0, preloaded[NEXT], has_ext[NEXT];
static struct adt_segment_ranges segs[NEXT][2], dcp_segs[2];
static const char *uuid[NEXT], *dcp_uuid;
static u64 dram_base = 0x10000000000ULL, dram_size = 0x10000000;
enum { N_CHOSEN = 1, N_DCP, N_DCP_NUB, N_DISP0, N_EXT0 = 10 };
static int adt_path_offset(void *tree, const char *path)
{
    if (!strcmp(path, "/chosen")) return N_CHOSEN;
    if (!strcmp(path, "/arm-io/dcp")) return has_dcp ? N_DCP : -1;
    if (!strcmp(path, "/arm-io/dcp/iop-dcp-nub")) return has_dcp ? N_DCP_NUB : -1;
    if (!strcmp(path, "/arm-io/disp0")) return has_disp0 ? N_DISP0 : -1;
    for (int i = 0; i < NEXT; i++) {
        char p[64];
        snprintf(p, sizeof(p), "/arm-io/dcpext%d/iop-dcpext%d-nub", i, i);
        if (!strcmp(path, p)) return has_ext[i] ? N_EXT0 + i : -1;
    }
    return -1;
}
static const void *adt_getprop(void *tree, int node, const char *name, u32 *len)
{
    int i = node - N_EXT0;
    bool ext = i >= 0 && i < NEXT;
    if (node == N_DCP_NUB || ext) {
        if (!strcmp(name, "segment-ranges")) {
            *len = sizeof(segs[0]);
            return ext ? (const void *)segs[i] : (const void *)dcp_segs;
        }
        if (!strcmp(name, "uuid")) {
            const char *u = ext ? uuid[i] : dcp_uuid;
            *len = u ? strlen(u) + 1 : 0;
            return u;
        }
        if (!strcmp(name, "pre-loaded") && (!ext || preloaded[i])) {
            *len = 0;
            return "";
        }
        return NULL;
    }
    if (node == N_CHOSEN) {
        *len = 8;
        if (!strcmp(name, "dram-base")) return &dram_base;
        if (!strcmp(name, "dram-size")) return &dram_size;
    }
    return NULL;
}
static int get_value(int node, const char *name, void *out, size_t capacity)
{
    u32 len = 0;
    const void *p = adt_getprop(adt, node, name, &len);
    if (!p || len > capacity) return -1;
    memcpy(out, p, len);
    return len;
}
#define ADT_GETPROP(a, n, k, v) get_value(n, k, v, sizeof(*(v)))
static int reservations;
static int dt_get_or_add_reserved_mem(const char *name, const char *compat, bool nomap,
                                      u64 physical, size_t size)
{
    int parent = fdt_path_offset(dt, "/reserved-memory");
    int node = fdt_subnode_offset(dt, parent, name);
    if (node >= 0) return node;
    reservations++;
    node = fdt_add_subnode(dt, parent, name);
    assert(node >= 0);
    assert(!fdt_setprop_u32(dt, node, "phandle", 100 + reservations));
    fdt64_t reg[2] = {cpu_to_fdt64(physical), cpu_to_fdt64(size)};
    assert(!fdt_setprop(dt, node, "reg", reg, sizeof(reg)));
    assert(!fdt_setprop_empty(dt, node, "no-map"));
    return node;
}
static int dt_set_dcp_firmware(const char *alias)
{
    int node = fdt_path_offset(dt, alias);
    fdt32_t ver[3] = {cpu_to_fdt32(27), cpu_to_fdt32(2), 0};
    assert(!fdt_setprop(dt, node, "apple,firmware-version", ver, sizeof(ver)));
    return 0;
}
''' + function("dt_device_set_reserved_mem") + aliases + "\n" +
        function("dt_display_transaction") +
        function("dt_dcpext_existing_reservation") + function("dt_t8122_dcpext_reserve") +
        function("dt_reserve_dcpext_ready") + function("dt_reserve_t8122_dcpext_one") +
        function("dt_reserve_t6031_dcpext_one") +
        function("adt_nub_first_segment", "static bool ") +
        function("dt_t8122_dcpext_shares_image", "static bool ") +
        function("dt_t8122_dcpext_armed", "static bool ") +
        function("dt_t6031_dcpext_switch", "static const char *") +
        function("dt_t6031_dcpext_armed", "static bool ") +
        function("dt_reserve_dcpext_firmware") +
        function("adt_dcpext_only", "static bool ") + table("dcpext_only_images") +
        function("dt_dcpext_only_armed", "static bool ") +
        function("dt_reserve_dcpext_only_one") +
        function("dt_reserve_dcpext_only", "static void ") + r'''
#define IMAGE "0C885956-0484-36CA-97D6-0255FA2D4F9E"

/* dt_set_display()'s T6031 branch after the internal handoff (the text the python test pins). */
static void dispatch(void)
{
    if (adt_dcpext_only())
        dt_reserve_dcpext_only();
    else if (!fdt_node_check_compatible(dt, 0, "apple,t8122") ||
             !fdt_node_check_compatible(dt, 0, "apple,t6031") || t6034_tree(dt))
        dt_reserve_dcpext_firmware(false);
}

/* J575D-like: no dcp/disp0; dcpext0 and dcpext1 share one text, dcpext2 has its own image. */
static void studio(void)
{
    chip_id = T6032; chosen_lost = false; darts_result = darts_calls = reservations = 0;
    os_firmware.version = V27_2;
    has_dcp = has_disp0 = false;
    for (int i = 0; i < NEXT; i++) {
        has_ext[i] = preloaded[i] = true;
        uuid[i] = IMAGE;
        segs[i][0] = (struct adt_segment_ranges){.phys = dram_base + 0x100000,
            .remap = 0x10000000, .size = 0x4000, .unk = 1};
        segs[i][1] = (struct adt_segment_ranges){.phys = dram_base + 0x200000 + i * 0x10000,
            .remap = 0x20000000, .size = 0x8000};
    }
    segs[2][0].phys = dram_base + 0x400000;
    dcp_uuid = NULL;
    memset(blob, 0, sizeof(blob)); dt = blob;
    assert(!fdt_create_empty_tree(dt, sizeof(blob)));
    assert(!fdt_setprop_string(dt, 0, "compatible", "apple,t6032"));
    assert(fdt_add_subnode(dt, 0, "reserved-memory") >= 0);
    int soc = fdt_add_subnode(dt, 0, "soc"), al = fdt_add_subnode(dt, 0, "aliases");
    assert(soc >= 0 && al >= 0 && fdt_add_subnode(dt, 0, "chosen") >= 0);
    for (int i = 0; i < NEXT; i++) {
        char name[16], path[32];
        snprintf(name, sizeof(name), "dcpext%d", i);
        snprintf(path, sizeof(path), "/soc/dcpext%d", i);
        int node = fdt_add_subnode(dt, fdt_path_offset(dt, "/soc"), name);
        assert(node >= 0 && !fdt_setprop_string(dt, node, "status", "disabled"));
        assert(!fdt_setprop_string(dt, node, "compatible", "apple,t6031-dcpext"));
        assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), name, path));
    }
}
static bool ready(int i)
{
    char a[16]; int len = 0;
    snprintf(a, sizeof(a), "dcpext%d", i);
    const fdt32_t *v = fdt_getprop(dt, fdt_path_offset(dt, a), READY, &len);
    return v && len == 4 && fdt32_ld(v) == 1;
}
static const char *fw_uuid(int i)
{
    char a[16];
    snprintf(a, sizeof(a), "dcpext%d", i);
    return fdt_getprop(dt, fdt_path_offset(dt, a), "apple,firmware-uuid", NULL);
}
static void still_disabled(void)
{
    for (int i = 0; i < NEXT; i++) {
        char a[16];
        snprintf(a, sizeof(a), "dcpext%d", i);
        const char *s = fdt_getprop(dt, fdt_path_offset(dt, a), "status", NULL);
        assert(s && !strcmp(s, "disabled"));
    }
}
static void none_armed(void)
{
    for (int i = 0; i < NEXT; i++)
        assert(!ready(i) && !fw_uuid(i));
    still_disabled();
}
static void set_chosen_named(const char *name, const char *value)
{
    assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/chosen"), name, value));
}
static void set_chosen(const char *value) { set_chosen_named("aurora,t6031-dcpext", value); }

int main(void)
{
    int len = 0;
    /* dcpext only, no config line: every processor is armed from its own nub. */
    studio();
    assert(adt_dcpext_only());
    dispatch();
    for (int i = 0; i < NEXT; i++) {
        assert(ready(i) && fw_uuid(i) && !strcmp(fw_uuid(i), IMAGE));
        char a[16]; snprintf(a, sizeof(a), "dcpext%d", i);
        assert(fdt_getprop(dt, fdt_path_offset(dt, a), "memory-region", &len) && len == 8);
        assert(fdt_getprop(dt, fdt_path_offset(dt, a), "apple,firmware-version", NULL));
    }
    still_disabled();
    assert(darts_calls == NEXT);
    /* The shared text is reserved once and maps for both processors; 2 texts + 3 data. */
    assert(reservations == 5);
    {
        char name[64];
        snprintf(name, sizeof(name), "/reserved-memory/asc-firmware@%lx", segs[0][0].phys);
        int text = fdt_path_offset(dt, name);
        assert(text >= 0 && fdt_getprop(dt, text, "iommu-addresses", &len) && len == 40);
    }
    /* The T6032 branch calls the same function directly. */
    studio(); dt_reserve_dcpext_only();
    for (int i = 0; i < NEXT; i++) assert(ready(i));
    /* Explicit opt-in arms; any other value, or a lost config line, arms none. */
    studio(); set_chosen("1"); dispatch();
    for (int i = 0; i < NEXT; i++) assert(ready(i));
    const char *values[] = {"0", "", "11", "yes"};
    for (unsigned v = 0; v < ARRAY_SIZE(values); v++) {
        studio(); set_chosen(values[v]); dispatch(); none_armed();
        assert(!reservations);
    }
    studio(); chosen_lost = true; dispatch(); none_armed();
    /* A stale promise is withdrawn when the processor is not armed now. */
    studio(); set_chosen("0");
    assert(!fdt_setprop_u32(dt, fdt_path_offset(dt, "dcpext1"), READY, 1));
    dispatch(); none_armed();
    /* Per processor: not pre-loaded, an unknown image, no uuid, or text not first: that one only. */
    for (int fault = 0; fault < 4; fault++) {
        studio();
        if (fault == 0) preloaded[1] = false;
        if (fault == 1) uuid[1] = "C042E95C-B9D8-3F0E-94B3-582A08AA6FDD";
        if (fault == 2) uuid[1] = NULL;
        if (fault == 3) segs[1][0].unk = 2;
        dispatch();
        assert(ready(0) && !ready(1) && !fw_uuid(1) && ready(2));
        still_disabled();
    }
    /* Sparse nubs: dcpext1 is described in the tree with a stale promise but has no nub. */
    studio(); has_ext[1] = false;
    assert(!fdt_setprop_u32(dt, fdt_path_offset(dt, "dcpext1"), READY, 1));
    dispatch();
    assert(ready(0) && !ready(1) && !fw_uuid(1) && ready(2));
    still_disabled();
    /* A uuid that is not one 36-character string is refused, for that processor only. */
    studio(); uuid[1] = IMAGE "X";
    /* dcpext_aliases[] starts with "dcpext": index 2 is dcpext1. */
    assert(dt_reserve_dcpext_only_one(2) < 0 && !ready(1) && !fw_uuid(1));
    /* The image is pinned per OS firmware. */
    studio(); os_firmware.version = V14_7; dispatch(); none_armed();
    /* A DART that cannot be kept refuses, and the tree is left as it was. */
    studio(); darts_result = -1;
    {
        unsigned char before[sizeof(blob)]; memcpy(before, blob, sizeof(blob));
        dispatch();
        assert(!memcmp(before, blob, sizeof(blob)));
    }
    /* A data segment overlapping another processor's: that one is refused, whole. */
    studio(); segs[1][1].phys = segs[0][1].phys + 0x4000;
    dispatch();
    assert(ready(0) && !ready(1) && !fw_uuid(1) && ready(2));
    /* Only disabled apple,t6031-dcpext nodes; a node the device tree lacks is skipped. */
    studio();
    assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "dcpext0"), "compatible", "apple,t8122-dcpext"));
    assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "dcpext2"), "status", "okay"));
    dispatch();
    assert(!ready(0) && ready(1) && !ready(2));
    studio(); assert(!fdt_delprop(dt, fdt_path_offset(dt, "/aliases"), "dcpext1"));
    dispatch();
    assert(ready(0) && ready(2));
    /* No dcpext nub at all, or an internal dcp or disp0: not this shape, nothing touched. */
    for (int shape = 0; shape < 3; shape++) {
        studio();
        if (shape == 0) for (int i = 0; i < NEXT; i++) has_ext[i] = false;
        if (shape == 1) has_dcp = true;
        if (shape == 2) has_disp0 = true;
        assert(!fdt_setprop_u32(dt, fdt_path_offset(dt, "dcpext1"), READY, 1));
        unsigned char before[sizeof(blob)]; memcpy(before, blob, sizeof(blob));
        assert(!adt_dcpext_only());
        dt_reserve_dcpext_only();
        assert(!memcmp(before, blob, sizeof(blob)) && !darts_calls);
    }

    /*
     * T6031 laptop (J514C/J516C shape): dcp, disp0 and the internal handoff. The dispatch takes
     * dt_reserve_dcpext_firmware(false) exactly as before: the same tree, byte for byte, as the
     * old call alone, for armed, opt-out, lost-line, not-handed-over and other-image cases.
     */
    /* T6034 (J514M/J516M): the T6031 nodes and 27.2 image, the same handoff and result. */
    for (int t = 0; t < 2; t++)
    for (int c = 0; c < 6; c++) {
        unsigned char expected[sizeof(blob)];
        for (int pass = 0; pass < 2; pass++) {
            studio(); chip_id = t ? T6034 : T6031;
            has_dcp = has_disp0 = true; has_ext[2] = false;
            assert(!fdt_setprop_string(dt, 0, "compatible", t ? "apple,t6034" : "apple,t6031"));
            int dcp = fdt_add_subnode(dt, fdt_path_offset(dt, "/soc"), "dcp");
            assert(dcp >= 0 && !fdt_setprop_u32(dt, dcp, "apple,t6031-handoff", 1));
            assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), "dcp", "/soc/dcp"));
            dcp_segs[0] = segs[0][0]; dcp_segs[1] = segs[0][1]; dcp_uuid = IMAGE;
            /* A T6034 reads its own namespace, as its other config lines do. */
            const char *sw = t ? "aurora,t6034-dcpext" : "aurora,t6031-dcpext";
            if (c == 1) set_chosen_named(sw, "0");
            if (c == 2) chosen_lost = true;
            if (c == 3) assert(!fdt_delprop(dt, fdt_path_offset(dt, "/soc/dcp"), "apple,t6031-handoff"));
            if (c == 4) dcp_uuid = "C042E95C-B9D8-3F0E-94B3-582A08AA6FDD";
            if (c == 5) set_chosen_named(sw, "1");
            assert(!adt_dcpext_only());
            if (pass == 0) {
                assert(!dt_reserve_dcpext_firmware(false));
                memcpy(expected, blob, sizeof(blob));
            } else {
                dispatch();
                assert(!memcmp(expected, blob, sizeof(blob)));
            }
        }
        /* The laptop path never publishes a dcpext image uuid; it arms only beside the panel. */
        assert(!fw_uuid(0) && !fw_uuid(1));
        assert(ready(0) == (c == 0 || c == 5));
    }

    /*
     * T6034: the T6031 line answers nothing there. =0 leaves it armed by default, and =1 does not
     * arm it past a lost config line.
     */
    for (int c = 0; c < 2; c++) {
        studio(); chip_id = T6034;
        has_dcp = has_disp0 = true; has_ext[2] = false;
        assert(!fdt_setprop_string(dt, 0, "compatible", "apple,t6034"));
        int dcp = fdt_add_subnode(dt, fdt_path_offset(dt, "/soc"), "dcp");
        assert(dcp >= 0 && !fdt_setprop_u32(dt, dcp, "apple,t6031-handoff", 1));
        assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), "dcp", "/soc/dcp"));
        dcp_segs[0] = segs[0][0]; dcp_segs[1] = segs[0][1]; dcp_uuid = IMAGE;
        set_chosen(c ? "1" : "0");
        if (c) chosen_lost = true;
        dispatch();
        assert(ready(0) == !c);
    }

    /* T6034: a dcpext the dcpext6 protocol already took is not reserved or marked again. */
    studio(); chip_id = T6034;
    has_dcp = has_disp0 = true; has_ext[2] = false;
    assert(!fdt_setprop_string(dt, 0, "compatible", "apple,t6034"));
    {
        int dcp = fdt_add_subnode(dt, fdt_path_offset(dt, "/soc"), "dcp");
        assert(dcp >= 0 && !fdt_setprop_u32(dt, dcp, "apple,t6031-handoff", 1));
        assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), "dcp", "/soc/dcp"));
    }
    dcp_segs[0] = segs[0][0]; dcp_segs[1] = segs[0][1]; dcp_uuid = IMAGE;
    assert(!fdt_setprop_u32(dt, fdt_path_offset(dt, "dcpext0"),
                            "apple,t6030-dcpext-memory-ready", 1));
    assert(!adt_dcpext_only());
    reservations = 0;
    dispatch();
    /* dcpext0 is left to the dcpext6 handoff; dcpext1 beside it is still armed. */
    assert(!ready(0) && ready(1));
    /* Only dcpext1's text and data: dcpext0 was not reserved again. */
    assert(reservations == 2);
    assert(!fdt_getprop(dt, fdt_path_offset(dt, "dcpext0"), "memory-region", NULL));
    assert(fdt_getprop(dt, fdt_path_offset(dt, "dcpext1"), "memory-region", NULL));
    puts("PASS dcpext-only arming; T6031 laptop path unchanged, T6034 armed as T6031, "
         "dcpext6-taken T6034 dcpext skipped");
    return 0;
}
''')
