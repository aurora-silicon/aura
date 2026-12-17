# SPDX-License-Identifier: GPL-2.0-only
"""The T6050 HDMI DPTX PHY ("dptx-phy,t6050") through src/dcp/dptx_phy.c's API.

src/dcp/dptx_phy.c and src/dcp/t6050_dptx.c are built on the host against a binary ADT read by
aura's own parser. The PHY's two register blocks are host memory behind the ADT's reg
addresses; the model answers what the sequencing waits on: the AUX impedance calibration's done
bit and code, the PLL command acknowledgment and the PLL lock, which follows the last command.

The ADT is shaped as the J775c's lpdptx-phy0: dptx block reg[0], core reg[1], output 4 on
display-crossbar0 (dp-switch-dfp-endpoint), the board's PLL calibration with one value absent
(0xffffffff) and pclkdrv-select set.
"""

import shutil
import subprocess

from adt_host import ROOT, adt_blob, adt_library, strs, u32
from host_compiler import host_cc

DPTX, CORE = 0x29C240000, 0x29C200000


def u64(*values):
    return b"".join(v.to_bytes(8, "little") for v in values)


def model(compat="dptx-phy,t6050", dfp=True, cal=True):
    props = {"compatible": strs(compat), "reg": u64(DPTX, 0x10000, CORE, 0x4000),
             "dp2hdmi-gpio-parent": u32(665), "dp-switch-parent": u32(275),
             "source-select-offset": u32(1), "pclkdrv-select": u32(1)}
    if dfp:
        props["dp-switch-dfp-endpoint"] = u32(4)
    if cal:
        props.update({"DCOCFG": u32(3), "DTCVREG": u32(15), "DTCCAL": u32(2),
                      "DCDADJ": u32(16), "DLFCFG": u32(3), "RODCOROLEAKCOMP": u32(0xffffffff)})
    return {"name": "device-tree", "props": {"#address-cells": u32(2), "#size-cells": u32(2)},
            "children": [{"name": "arm-io", "props": {
                "#address-cells": u32(2), "#size-cells": u32(2),
                "ranges": u64(0, 0, 0x1000000000)},
                "children": [{"name": "lpdptx-phy0", "props": props}]}]}


UTILS = r'''
#pragma once
#include <stdio.h>
#include "types.h"
#define UNUSED(x) (void)(x)
#undef dprintf
#define dprintf(...) do { } while (0)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#ifndef BIT
#define BIT(n) (1UL << (n))
#endif
u32 read32(u64 addr);
void write32(u64 addr, u32 val);
static inline u32 set32(u64 a, u32 s) { u32 v = read32(a) | s; write32(a, v); return v; }
static inline u32 clear32(u64 a, u32 c) { u32 v = read32(a) & ~c; write32(a, v); return v; }
static inline u32 mask32(u64 a, u32 c, u32 s) { u32 v = (read32(a) & ~c) | s; write32(a, v); return v; }
void udelay(u32 d);
static inline void mdelay(u32 d) { udelay(d * 1000); }
static inline int poll32(u64 addr, u32 mask, u32 target, u32 timeout)
{
    while (--timeout > 0) {
        if ((read32(addr) & mask) == target)
            return 0;
        udelay(1);
    }
    return -1;
}
'''

HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "exception.h"
#include "dcp/dptx_phy.h"
#include "dcp/atc_phy.h"
#include "dcp/atc_phy_t8103.h"

void *adt;
static u32 adt_size;
u32 adt_get_size(void) { return adt_size; }
volatile enum exc_guard_t exc_guard;
volatile int exc_count;

atc_phy_t *atc_phy_init(const char *p) { abort(); }
int atc_phy_activate(atc_phy_t *p) { abort(); }
int atc_phy_set_link_rate(atc_phy_t *p, u32 r) { abort(); }
int atc_phy_set_route(atc_phy_t *p, bool e) { abort(); }
int atc_phy_set_drive_settings(atc_phy_t *p, const struct dptx_drive_settings *s, u32 c) { abort(); }
int atc_phy_deactivate(atc_phy_t *p) { abort(); }
void atc_phy_shutdown(atc_phy_t *p) { abort(); }
atc_t8103_phy_t *atc_t8103_phy_init(const char *p) { abort(); }
int atc_t8103_phy_activate(atc_t8103_phy_t *p) { abort(); }
int atc_t8103_phy_deactivate(atc_t8103_phy_t *p) { abort(); }
int atc_t8103_phy_set_link_rate(atc_t8103_phy_t *p, u32 r) { abort(); }
int atc_t8103_phy_set_route(atc_t8103_phy_t *p, bool e) { abort(); }
u32 atc_t8103_phy_dcp_output(const atc_t8103_phy_t *p) { abort(); }
u32 atc_t8103_phy_max_lanes(const atc_t8103_phy_t *p) { abort(); }
void atc_t8103_phy_shutdown(atc_t8103_phy_t *p) { abort(); }

static u32 core[0x4000 / 4], dptx[0x10000 / 4];
static int fail_cal, fail_ack, fail_lock;
static unsigned writes;
#define D(off) dptx[(off) / 4]
#define C(off) core[(off) / 4]

static u32 *reg(u64 addr)
{
    assert(!(addr & 3));
    if (addr >= CORE && addr < CORE + sizeof(core))
        return &core[(addr - CORE) / 4];
    assert(addr >= DPTX && addr < DPTX + sizeof(dptx));
    return &dptx[(addr - DPTX) / 4];
}

/* A PHY left unpowered: its reads fault, which the exception guard counts */
static int fault;

u32 read32(u64 addr)
{
    u32 off = addr - DPTX;
    if (fault) {
        assert(exc_guard == (GUARD_MARK | GUARD_SILENT));
        exc_count++;
        return 0xffffffff;
    }
    if (off == 0x4204)
        return !fail_cal;
    if (off == 0x4210)
        return 0x15 << 18;
    if (off == 0x1014)
        return !fail_ack;
    if (off == 0x1008)
        return !fail_lock && (dptx[0x100c / 4] & 7) == 7 ? 8 : 0;
    return *reg(addr);
}

void write32(u64 addr, u32 val)
{
    writes++;
    *reg(addr) = val;
}

void udelay(u32 d) { assert(d <= 1000000); }


int main(int argc, char **argv)
{
    FILE *f = fopen(argv[1], "rb");
    static unsigned char blob[1 << 16];
    adt_size = fread(blob, 1, sizeof(blob), f);
    fclose(f);
    adt = blob;
    const char *mode = argv[2];

    if (!strcmp(mode, "source")) {
        u32 src = 99;
        C(0x10) = 0xa; /* other bits of the register are not the source */
        int ret = dptx_phy_inherited_source("/arm-io/lpdptx-phy0", &src);
        assert(!writes);
        printf("inherited=%d source=%u\n", ret, src);
        fault = 1;
        ret = dptx_phy_inherited_source("/arm-io/lpdptx-phy0", &src);
        printf("gated=%d\n", ret);
        return 0;
    }

    /* the engine's source (crossbar input 1 + source-select-offset 1) */
    dptx_phy_t *phy = dptx_phy_init("/arm-io/lpdptx-phy0", 2);
    if (!strcmp(mode, "refused")) {
        printf("phy=%s\n", phy ? "made" : "none");
        if (phy)
            dptx_phy_shutdown(phy);
        return 0;
    }
    assert(phy);
    assert(dptx_phy_dcp_output(phy) == 4);
    assert(dptx_phy_max_link_rate(phy) == 8100);
    assert(!dptx_phy_single_rate(phy));
    /* nothing is written before the link comes up */
    assert(!writes);
    /* the link-down request before activation is refused, not faulted */
    assert(dptx_phy_set_active_lane_count(phy, 4) < 0);

    if (!strcmp(mode, "calfail")) {
        fail_cal = 1;
        printf("activate=%d\n", dptx_phy_activate(phy));
        dptx_phy_shutdown(phy);
        return 0;
    }
    assert(!dptx_phy_activate(phy));
    /* crossbar source, then PLL, AUX and PHY block power */
    assert((C(0x10) & 7) == 2);
    assert((C(0x48) & 0x777) == 0x333);
    /* the board's calibration: DCOCFG 3, DTCVREG 15, DTCCAL 2, DCDADJ 16, DLFCFG 3 */
    assert((D(0x2240) & 0x6) == 0 && (D(0x2240) & 0x70) == 0x30);
    assert((D(0x2230) & 0x1f) == 15);
    assert((D(0x22e8) & 0x60000) == 2 << 17);
    assert((D(0x2240) & 0x7c00000) == 16 << 22);
    assert((D(0x22b0) & 0x700000) == 3 << 20);
    /* an absent value leaves its field */
    assert(!(D(0x2240) & 0x180000));
    /* pclkdrv-select: the pixel clock driver is bit 3 */
    assert(D(0x2200) & BIT(3) && !(D(0x2200) & BIT(1)));
    /* the AUX impedance code copied */
    assert((D(0x4228) & 0x7f8000) == ((0x15 << 16) | 0x8000));

    static const u32 rates[] = {1620, 2700, 5400, 8100};
    for (unsigned i = 0; i < 4; i++) {
        assert(!dptx_phy_set_active_lane_count(phy, 4));
        assert(!dptx_phy_set_link_rate(phy, rates[i]));
        assert(dptx_phy_get_active_lane_count(phy) == 4);
        assert(!(D(0x4004) & 1));
        assert((D(0x4000) & 0x3000040) == 0x3000040);
        /* half link rate from HBR up */
        assert(!!(D(0x4004) & 0x40) == (rates[i] >= 2000));
    }
    assert(dptx_phy_set_active_lane_count(phy, 3) < 0);
    assert(dptx_phy_set_link_rate(phy, 1234) < 0);

    if (!strcmp(mode, "pllfail")) {
        fail_lock = 1;
        printf("rate=%d\n", dptx_phy_set_link_rate(phy, 2700));
        dptx_phy_shutdown(phy);
        return 0;
    }
    assert(!dptx_phy_deactivate(phy));
    assert(dptx_phy_get_active_lane_count(phy) == 0);
    assert(!(C(0x48) & 0x333));
    unsigned before = writes;
    assert(!dptx_phy_deactivate(phy) && writes == before);
    /* and up again for the next link */
    assert(!dptx_phy_activate(phy));
    dptx_phy_shutdown(phy);
    printf("ok\n");
    return 0;
}
'''


def run(tmp_path, tree, mode="full"):
    src = tmp_path / "src"
    (src / "dcp").mkdir(parents=True, exist_ok=True)
    for f in ("adt.h", "types.h", "exception.h"):
        shutil.copy(ROOT / "src" / f, src / f)
    for f in ("dptx_phy.c", "dptx_phy.h", "atc_phy.h", "atc_phy_t8103.h",
              "t6050_dptx.c", "t6050_dptx.h"):
        shutil.copy(ROOT / "src/dcp" / f, src / "dcp" / f)
    (src / "utils.h").write_text(UTILS)
    shim = tmp_path / "shim"
    shim.mkdir(exist_ok=True)
    (shim / "malloc.h").write_text("#include <stdlib.h>\n")
    main = src / "main.c"
    main.write_text(f"#define DPTX 0x{DPTX:x}UL\n#define CORE 0x{CORE:x}UL\n" + HARNESS)
    exe = tmp_path / "phy"
    subprocess.run([*host_cc(), "-std=gnu11", "-g", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-Wall", "-Werror", "-Wno-unused-function",
                    "-Wno-return-type", "-I", str(shim), "-I", str(src), str(main),
                    str(src / "dcp/dptx_phy.c"), str(src / "dcp/t6050_dptx.c"),
                    str(adt_library(tmp_path)), "-o", str(exe)], check=True)
    adt = tmp_path / "adt.bin"
    adt.write_bytes(adt_blob(tree))
    return subprocess.run([str(exe), str(adt), mode], check=True, capture_output=True,
                          text=True).stdout


def test_t6050_hdmi_phy(tmp_path):
    out = run(tmp_path, model())
    assert out.splitlines()[-1] == "ok", out
    assert "takes crossbar source 2, drives output 4" in out


def test_without_calibration(tmp_path):
    """A board without calibration values still gets its PHY: every field is left as it is."""
    out = run(tmp_path, model(cal=False), mode="refused")
    assert "phy=made" in out


def test_without_output_endpoint(tmp_path):
    out = run(tmp_path, model(dfp=False), mode="refused")
    assert "phy=none" in out and "no dp-switch-dfp-endpoint" in out


def test_calibration_timeout(tmp_path):
    out = run(tmp_path, model(), mode="calfail")
    assert "activate=-110" in out and "impedance calibration did not complete" in out


def test_inherited_source(tmp_path):
    """The source the boot loader left selected is read, and only read; a gated PHY is refused."""
    out = run(tmp_path, model(), mode="source")
    assert "inherited=0 source=2" in out and "gated=-1" in out


def test_inherited_source_other_phy(tmp_path):
    out = run(tmp_path, model(compat="dptx-phy,t8152"), mode="source")
    assert "inherited=-1" in out


def test_pll_lock_missing(tmp_path):
    out = run(tmp_path, model(), mode="pllfail")
    assert "rate=-5" in out and "lock is missing" in out
