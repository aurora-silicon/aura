# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise production T8132 ATC CIO (USB4/Thunderbolt) calibration export.

Uses deterministic synthetic register records (not a hardware or firmware capture)
through production dt_copy_atc_tunables(), the production Rust ADT parser, and
in-tree libfdt under ASan + UBSan.

Failure modes covered:
- board- or chip-id gating (must follow apple,t8132-atcphy + atc-phy,t8132);
- wrong ADT or DT compatible receiving CIO properties;
- stale DT fallback not replaced when all 25 ADT lists are valid;
- any of the 25 lists missing from the ADT clobbering a DT fallback, leaving a
  partial CIO set, affecting USB3, or blocking sibling ports;
- malformed ADT record (empty, unaligned length, width != 32, unaligned offset,
  out-of-window offset) clobbering a DT fallback or publishing a partial set;
- FDT write failure mid-copy leaving a partial CIO set or harming USB3.
"""

import shutil
import struct
import subprocess

from adt_host import ROOT, adt_blob, adt_library, strs, u32
from host_compiler import host_cc

USB3_GROUPS = [
    ("tunable_ATCAXI2AF", 0x0, 0x8000),
    ("tunable_ATCAXI2AF_WR_DIS", 0x0, 0x8000),
    ("tunable_ATCAXI2AF_LOCK_LOCK", 0x0, 0x8000),
    ("tunable_ATCAXI2AF_LIOA_IOA", 0x0, 0x4000),
    ("tunable_ATC_FABRIC", 0x0, 0x4000),
    ("tunable_ATC_COMMON_CFG", 0x0, 0x4000),
    ("tunable_AUSCMN_DIG", 0x800, 0x200),
    ("tunable_AUSPLL_CORE", 0x2200, 0x4000),
    ("tunable_CIO3PLL_CORE", 0x2A00, 0x200),
    ("tunable_CIO3PLL_TOP", 0x2800, 0x200),
    ("tunable_ACIOPHY_LANE_USBC0", 0x5000, 0x1000),
    ("tunable_ACIOPHY_PLL_TOP", 0x1000, 0x4000),
    ("tunable_ACIOPHY_TOP", 0x0, 0x4000),
    ("tunable_AUSCMN_SHM", 0xA00, 0x200),
    ("tunable_CLKMON_CFG", 0x2600, 0x100),
    ("tunable_LN0_RX_TOP_USB_DFLT", 0x9000, 0x1000),
    ("tunable_LN0_RX_EQ_USB_EQA", 0xA000, 0x1000),
    ("tunable_LN0_RX_SHM_USB_DFLT", 0xB000, 0x1000),
    ("tunable_LN0_TX_TOP_USB_DFLT", 0xC000, 0x1000),
    ("tunable_LN0_TX_SHM_USB_DFLT", 0xD000, 0x1000),
    ("tunable_LN1_RX_TOP_USB_DFLT", 0x10000, 0x1000),
    ("tunable_LN1_RX_EQ_USB_EQA", 0x11000, 0x1000),
    ("tunable_LN1_RX_SHM_USB_DFLT", 0x12000, 0x1000),
    ("tunable_LN1_TX_TOP_USB_DFLT", 0x13000, 0x1000),
    ("tunable_LN1_TX_SHM_USB_DFLT", 0x14000, 0x1000),
]

CIO_GROUPS = [
    ("tunable_ATCAXI2AF", "apple,tunable-cio-axi2af", 0x0, 0x8000),
    ("tunable_ATCAXI2AF_WR_DIS", "apple,tunable-cio-axi2af", 0x0, 0x8000),
    ("tunable_ATCAXI2AF_LOCK_LOCK", "apple,tunable-cio-axi2af", 0x0, 0x8000),
    ("tunable_ATCAXI2AF_LIOA_IOA", "apple,tunable-cio-lioa", 0x0, 0x4000),
    ("tunable_ATC_FABRIC", "apple,tunable-cio-fabric", 0x0, 0x4000),
    ("tunable_ATC_COMMON_CFG", "apple,tunable-cio-config", 0x0, 0x4000),
    ("tunable_AUSCMN_DIG", "apple,tunable-cio-common", 0x800, 0x200),
    ("tunable_AUSPLL_CORE", "apple,tunable-cio-common", 0x2200, 0x4000),
    ("tunable_CIO3PLL_CORE", "apple,tunable-cio-common", 0x2A00, 0x200),
    ("tunable_CIO3PLL_TOP", "apple,tunable-cio-common", 0x2800, 0x200),
    ("tunable_ACIOPHY_PLL_TOP", "apple,tunable-cio-common", 0x1000, 0x4000),
    ("tunable_CIO_SHIM", "apple,tunable-cio-common", 0x4000, 0x4000),
    ("tunable_ACIOPHY_TOP", "apple,tunable-cio-common", 0x0, 0x4000),
    ("tunable_LN0_RX_TOP_CIO_DFLT", "apple,tunable-cio-lane0", 0x9000, 0x1000),
    ("tunable_LN0_RX_SHM_CIO_DFLT", "apple,tunable-cio-lane0", 0xB000, 0x1000),
    ("tunable_LN0_TX_TOP_CIO_DFLT", "apple,tunable-cio-lane0", 0xC000, 0x1000),
    ("tunable_LN0_TX_SHM_CIO_DFLT", "apple,tunable-cio-lane0", 0xD000, 0x1000),
    ("tunable_LN0_RX_EQ_CIO_EQA", "apple,tunable-cio-lane0-eq", 0xA000, 0x1000),
    ("tunable_LN1_RX_TOP_CIO_DFLT", "apple,tunable-cio-lane1", 0x10000, 0x1000),
    ("tunable_LN1_RX_SHM_CIO_DFLT", "apple,tunable-cio-lane1", 0x12000, 0x1000),
    ("tunable_LN1_TX_TOP_CIO_DFLT", "apple,tunable-cio-lane1", 0x13000, 0x1000),
    ("tunable_LN1_TX_SHM_CIO_DFLT", "apple,tunable-cio-lane1", 0x14000, 0x1000),
    ("tunable_LN1_RX_EQ_CIO_EQA", "apple,tunable-cio-lane1-eq", 0x11000, 0x1000),
    ("tunable_AUSCMN_SHM", "apple,tunable-cio-post", 0xA00, 0x200),
    ("tunable_CLKMON_CFG", "apple,tunable-cio-post", 0x2600, 0x100),
]


def rec(off, mask, val, size=32):
    return struct.pack("<III", (size << 24) | off, mask, val)


def build_phy_props(port, compat="atc-phy,t8132", omit=None, override=None):
    props = {"compatible": strs(compat)}
    for idx, (name, _, reg_size) in enumerate(USB3_GROUPS):
        off = min(4 * (idx + 1), reg_size - 4)
        props[name] = rec(off, 0xFF00 | idx, 0x1000 * (port + 1) + idx)
    for idx, (name, _, _, reg_size) in enumerate(CIO_GROUPS):
        if name not in props:
            off = min(4 * (idx + 1), reg_size - 4)
            props[name] = rec(off, 0xEE00 | idx, 0x2000 * (port + 1) + idx)
    if omit:
        props.pop(omit, None)
    if override:
        props.update(override)
    return props


def expected_cio_by_fdt_prop(props):
    grouped = {}
    for adt_name, fdt_name, reg_off, _ in CIO_GROUPS:
        raw = props[adt_name]
        word, mask, val = struct.unpack("<III", raw)
        off = (word & 0xFFFFFF) + reg_off
        grouped.setdefault(fdt_name, b"")
        grouped[fdt_name] += struct.pack(">III", off, mask, val)
    return grouped


def c_array(name, data):
    body = ", ".join(str(b) for b in data) or "0"
    return f"static const u8 {name}[] = {{{body}}};\n"


def test_t8132_cio_calibration_export(tmp_path):
    for name in ("adt.h", "types.h"):
        shutil.copy(ROOT / "src" / name, tmp_path)

    fuses_h = "\n".join(
        line for line in (ROOT / "src/atc_fuses.h").read_text().splitlines()
        if not line.startswith("#include")
    )
    fuses_c = "\n".join(
        line for line in (ROOT / "src/atc_fuses_t8103.c").read_text().splitlines()
        if not line.startswith("#include")
    )
    source = (ROOT / "src/kboot_atc.c").read_text()
    production = (
        fuses_h + "\n" + fuses_c + "\n"
        + source[source.index("#define MAX_ATC_DEVS"):
                 source.index("/* T6040 uses separate register resources")]
    )

    p0_props = build_phy_props(0)
    p1_props = build_phy_props(1)
    expected0 = expected_cio_by_fdt_prop(p0_props)
    expected1 = expected_cio_by_fdt_prop(p1_props)
    assert len(expected0) == 10

    def make_adt(phy0_props, phy1_props=None):
        children = [{"name": "atc-phy0", "props": phy0_props}]
        if phy1_props is not None:
            children.append({"name": "atc-phy1", "props": phy1_props})
        return adt_blob({
            "name": "device-tree",
            "props": {"#address-cells": u32(2), "#size-cells": u32(2)},
            "children": [{"name": "arm-io", "children": children}],
        })

    blobs = {
        "adt_both": make_adt(p0_props, p1_props),
        "adt_other_compat": make_adt(build_phy_props(0, compat="atc-phy,t8140"), p1_props),
        "adt_bad_empty": make_adt(build_phy_props(0, override={"tunable_CIO_SHIM": b""}), p1_props),
        "adt_bad_len": make_adt(build_phy_props(0, override={"tunable_CIO_SHIM": b"\x00" * 11}), p1_props),
        "adt_bad_width": make_adt(build_phy_props(0, override={"tunable_LN1_RX_EQ_CIO_EQA": rec(0x10, 1, 1, size=16)}), p1_props),
        "adt_bad_align": make_adt(build_phy_props(0, override={"tunable_LN0_TX_TOP_CIO_DFLT": rec(0x12, 1, 1)}), p1_props),
        "adt_bad_range": make_adt(build_phy_props(0, override={"tunable_CLKMON_CFG": rec(0x100, 1, 1)}), p1_props),
    }
    for idx, (name, _, _, _) in enumerate(CIO_GROUPS):
        blobs[f"adt_miss_{idx}"] = make_adt(build_phy_props(0, omit=name), p1_props)

    decls = [c_array(k, v) for k, v in blobs.items()]
    for idx, (prop, data) in enumerate(expected0.items()):
        decls.append(c_array(f"exp0_{idx}", data))
    for idx, (prop, data) in enumerate(expected1.items()):
        decls.append(c_array(f"exp1_{idx}", data))

    fdt_props = list(expected0.keys())
    prop_names_c = ", ".join(f'"{p}"' for p in fdt_props)
    exp0_rows = ", ".join(f'{{"{p}", exp0_{i}, sizeof(exp0_{i})}}' for i, p in enumerate(fdt_props))
    exp1_rows = ", ".join(f'{{"{p}", exp1_{i}, sizeof(exp1_{i})}}' for i, p in enumerate(fdt_props))
    miss_rows = ", ".join(f"{{adt_miss_{i}, sizeof(adt_miss_{i})}}" for i in range(len(CIO_GROUPS)))

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "libfdt.h"
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
enum { T6030 = 0x6030, T8132 = 0x8132, T8140 = 0x8140 };
static u32 chip_id = T8132;
static u32 read32(u64 addr) { return 0; }
static void write32(u64 addr, u32 val) {}
static u32 mask32(u64 addr, u32 clear, u32 set) { return 0; }
void *adt;
static u32 adt_size;
u32 adt_get_size(void) { return adt_size; }
static int cio_append_fail = -1;
static int hook_appendprop_u32(void *dt, int node, const char *name, uint32_t value)
{
    if (!strncmp(name, "apple,tunable-cio-", 18) && cio_append_fail >= 0) {
        if (!cio_append_fail--)
            return -FDT_ERR_NOSPACE;
    }
    return fdt_appendprop_u32(dt, node, name, value);
}
#define fdt_appendprop_u32 hook_appendprop_u32
''' + production + "\n#undef fdt_appendprop_u32\n" + "".join(decls) + f'''
static const char *const cio_props[] = {{{prop_names_c}}};
struct exp {{ const char *name; const u8 *data; int len; }};
static const struct exp exp0[] = {{{exp0_rows}}};
static const struct exp exp1[] = {{{exp1_rows}}};
struct blob {{ const u8 *data; u32 len; }};
static const struct blob missing_blobs[] = {{{miss_rows}}};
''' + r'''
static char dt[65536];
static const u8 fallback_sentinel[12] = {0, 0, 0, 4, 0, 0, 0, 0xff, 0xde, 0xad, 0xbe, 0xef};

static void use_adt(const u8 *data, u32 len)
{
    adt = (void *)data;
    adt_size = len;
}

static void make_dt(const char *board, const char *phy0_compat, bool with_fallback)
{
    assert(!fdt_create_empty_tree(dt, sizeof(dt)));
    char compat[64];
    int n = snprintf(compat, sizeof(compat), "%s%capple,t8132%capple,arm-platform", board, 0, 0);
    assert(!fdt_setprop(dt, 0, "compatible", compat, n + 1));
    int soc = fdt_add_subnode(dt, 0, "soc");
    assert(soc >= 0);
    int aliases = fdt_add_subnode(dt, 0, "aliases");
    assert(aliases >= 0);
    static const char *const paths[2] = {"/soc/phy@402a90000", "/soc/phy@40aa90000"};
    for (int port = 0; port < 2; port++) {
        int node = fdt_add_subnode(dt, fdt_path_offset(dt, "/soc"), paths[port] + 5);
        assert(node >= 0);
        assert(!fdt_setprop_string(dt, node, "compatible", port == 0 ? phy0_compat : "apple,t8132-atcphy"));
        if (with_fallback) {
            for (size_t i = 0; i < ARRAY_SIZE(cio_props); i++)
                assert(!fdt_setprop(dt, node, cio_props[i], fallback_sentinel, sizeof(fallback_sentinel)));
        }
        char alias[16];
        snprintf(alias, sizeof(alias), "atcphy%d", port);
        assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), alias, paths[port]));
    }
}

static void expect_cio(const char *path, const struct exp *want, size_t count)
{
    int node = fdt_path_offset(dt, path);
    assert(node >= 0);
    for (size_t i = 0; i < count; i++) {
        int len;
        const void *p = fdt_getprop(dt, node, want[i].name, &len);
        assert(p && len == want[i].len && !memcmp(p, want[i].data, len));
    }
}

static void expect_cio_absent(const char *path)
{
    int node = fdt_path_offset(dt, path);
    assert(node >= 0);
    for (size_t i = 0; i < ARRAY_SIZE(cio_props); i++)
        assert(!fdt_getprop(dt, node, cio_props[i], NULL));
}

static void expect_cio_fallback(const char *path)
{
    int node = fdt_path_offset(dt, path);
    assert(node >= 0);
    for (size_t i = 0; i < ARRAY_SIZE(cio_props); i++) {
        int len;
        const void *p = fdt_getprop(dt, node, cio_props[i], &len);
        assert(p && len == (int)sizeof(fallback_sentinel) && !memcmp(p, fallback_sentinel, len));
    }
}

static void expect_usb3_present(const char *path)
{
    int node = fdt_path_offset(dt, path);
    assert(node >= 0);
    assert(fdt_getprop(dt, node, "apple,tunable-usb3-axi2af", NULL));
    assert(fdt_getprop(dt, node, "apple,tunable-usb3-common", NULL));
    assert(fdt_getprop(dt, node, "apple,tunable-lane0-usb", NULL));
    assert(fdt_getprop(dt, node, "apple,tunable-lane1-usb", NULL));
}

int main(void)
{
    /* 1. Works across any T8132 board and chip_id, with or without fallback DT values. */
    static const char *const boards[] = {
        "apple,j604", "apple,j713", "apple,j715", "apple,j773g", "apple,j623",
    };
    use_adt(adt_both, sizeof(adt_both));
    for (size_t i = 0; i < ARRAY_SIZE(boards); i++) {
        chip_id = (i & 1) ? 0 : T8132;
        for (int fb = 0; fb < 2; fb++) {
            make_dt(boards[i], "apple,t8132-atcphy", fb);
            dt_copy_atc_tunables(dt, "/arm-io/atc-phy0", "atcphy0", 0);
            dt_copy_atc_tunables(dt, "/arm-io/atc-phy1", "atcphy1", 1);
            expect_cio("/soc/phy@402a90000", exp0, ARRAY_SIZE(exp0));
            expect_cio("/soc/phy@40aa90000", exp1, ARRAY_SIZE(exp1));
            expect_usb3_present("/soc/phy@402a90000");
            expect_usb3_present("/soc/phy@40aa90000");
        }
    }
    chip_id = T8132;

    /* 2. Wrong ADT compatible or wrong DT compatible: never writes T8132 CIO properties. */
    use_adt(adt_other_compat, sizeof(adt_other_compat));
    make_dt("apple,j604", "apple,t8132-atcphy", false);
    dt_copy_atc_tunables(dt, "/arm-io/atc-phy0", "atcphy0", 0);
    dt_copy_atc_tunables(dt, "/arm-io/atc-phy1", "atcphy1", 1);
    expect_cio_absent("/soc/phy@402a90000");
    expect_cio("/soc/phy@40aa90000", exp1, ARRAY_SIZE(exp1));

    use_adt(adt_both, sizeof(adt_both));
    make_dt("apple,j604", "apple,t8122-atcphy", false);
    dt_copy_atc_tunables(dt, "/arm-io/atc-phy0", "atcphy0", 0);
    dt_copy_atc_tunables(dt, "/arm-io/atc-phy1", "atcphy1", 1);
    expect_cio_absent("/soc/phy@402a90000");
    expect_cio("/soc/phy@40aa90000", exp1, ARRAY_SIZE(exp1));

    /* 3. Missing any of the 25 lists preserves DT fallback or stays absent; sibling port unaffected. */
    for (size_t i = 0; i < ARRAY_SIZE(missing_blobs); i++) {
        use_adt(missing_blobs[i].data, missing_blobs[i].len);
        make_dt("apple,j713", "apple,t8132-atcphy", true);
        dt_copy_atc_tunables(dt, "/arm-io/atc-phy0", "atcphy0", 0);
        dt_copy_atc_tunables(dt, "/arm-io/atc-phy1", "atcphy1", 1);
        expect_cio_fallback("/soc/phy@402a90000");
        expect_cio("/soc/phy@40aa90000", exp1, ARRAY_SIZE(exp1));

        make_dt("apple,j713", "apple,t8132-atcphy", false);
        dt_copy_atc_tunables(dt, "/arm-io/atc-phy0", "atcphy0", 0);
        expect_cio_absent("/soc/phy@402a90000");
    }

    /* 4. Malformed ADT records pre-rejected before mutating DT fallback or leaving partial set. */
    const struct blob malformed[] = {
        {adt_bad_empty, sizeof(adt_bad_empty)},
        {adt_bad_len, sizeof(adt_bad_len)},
        {adt_bad_width, sizeof(adt_bad_width)},
        {adt_bad_align, sizeof(adt_bad_align)},
        {adt_bad_range, sizeof(adt_bad_range)},
    };
    for (size_t i = 0; i < ARRAY_SIZE(malformed); i++) {
        use_adt(malformed[i].data, malformed[i].len);
        make_dt("apple,j773g", "apple,t8132-atcphy", true);
        dt_copy_atc_tunables(dt, "/arm-io/atc-phy0", "atcphy0", 0);
        expect_cio_fallback("/soc/phy@402a90000");

        make_dt("apple,j773g", "apple,t8132-atcphy", false);
        dt_copy_atc_tunables(dt, "/arm-io/atc-phy0", "atcphy0", 0);
        expect_cio_absent("/soc/phy@402a90000");
    }

    /* 5. Mid-copy FDT write error rolls back all CIO properties while preserving USB3. */
    use_adt(adt_both, sizeof(adt_both));
    for (int fail_at = 0; fail_at < 75; fail_at += 7) {
        make_dt("apple,j604", "apple,t8132-atcphy", true);
        cio_append_fail = fail_at;
        dt_copy_atc_tunables(dt, "/arm-io/atc-phy0", "atcphy0", 0);
        cio_append_fail = -1;
        expect_cio_absent("/soc/phy@402a90000");
        expect_usb3_present("/soc/phy@402a90000");
    }
    return 0;
}
'''

    cfile = tmp_path / "t8132-atc-cio.c"
    binary = tmp_path / "t8132-atc-cio"
    cfile.write_text(harness)
    libfdt = ROOT / "src/libfdt"
    sources = [
        str(libfdt / name)
        for name in (
            "fdt.c",
            "fdt_ro.c",
            "fdt_rw.c",
            "fdt_sw.c",
            "fdt_wip.c",
            "fdt_empty_tree.c",
            "fdt_strerror.c",
        )
    ]
    subprocess.run(
        [
            *host_cc(),
            "-std=gnu11",
            "-D_GNU_SOURCE",
            "-Wall",
            "-Werror",
            "-Wno-unused-function",
            "-Wno-unused-parameter",
            "-fsanitize=address,undefined",
            "-fno-sanitize-recover=all",
            "-I",
            str(tmp_path),
            "-I",
            str(libfdt),
            str(cfile),
            str(adt_library(tmp_path)),
            *sources,
            "-o",
            str(binary),
        ],
        check=True,
    )
    res = subprocess.run([str(binary)], capture_output=True, text=True)
    assert res.returncode == 0, res.stdout + res.stderr
    assert "FDT: Copied T8132 CIO calibration" in res.stdout
    assert "T8132 CIO calibration not in the ADT" in res.stdout
    assert "T8132 CIO calibration malformed" in res.stdout
