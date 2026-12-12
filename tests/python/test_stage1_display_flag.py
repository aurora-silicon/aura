# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for the STAGE1_DISPLAY build flag (default ON = 1, STAGE1_DISPLAY=0 headless)."""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


def _make_pn(*extra, check=True):
    return subprocess.run(
        ["make", "-pn", *extra, "all"],
        cwd=ROOT,
        text=True,
        capture_output=True,
        check=check,
    )


def _parse_vars(out):
    res = {}
    for name in ("CFG", "BUILD_ALL_OBJS", "STAGE1_DISPLAY", "STAGE1_HEADLESS"):
        m = re.search(rf"^{name}\s*:?=\s*(.*)$", out, re.M)
        res[name] = m.group(1).split() if m else []
    return res


def test_stage1_display_default_on_and_opt_out():
    dcp_objs = {
        "build/dcp.o",
        "build/dcp_iboot.o",
        "build/afk.o",
        "build/display_route.o",
        "build/smc.o",
        "build/ace3.o",
        "build/atc_fuses_t8103.o",
        "build/dcp/atc_phy.o",
        "build/dcp/atc_phy_t8103.o",
        "build/dcp/dptx_phy.o",
    }

    default_s1 = _parse_vars(_make_pn("CHAINLOADING=1").stdout)
    assert "STAGE1" in default_s1["CFG"]
    assert default_s1["STAGE1_DISPLAY"] == ["1"]
    assert not default_s1["STAGE1_HEADLESS"]
    assert "NO_DISPLAY" not in default_s1["CFG"]
    assert dcp_objs.issubset(set(default_s1["BUILD_ALL_OBJS"]))

    headless = _parse_vars(_make_pn("CHAINLOADING=1", "STAGE1_DISPLAY=0").stdout)
    assert "STAGE1" in headless["CFG"]
    assert headless["STAGE1_HEADLESS"] == ["1"]
    assert "NO_DISPLAY" in headless["CFG"]
    assert set(headless["BUILD_ALL_OBJS"]).isdisjoint(dcp_objs)
    assert "build/display.o" in set(headless["BUILD_ALL_OBJS"])
    assert "build/fb.o" in set(headless["BUILD_ALL_OBJS"])

    no_disp = _parse_vars(_make_pn("CHAINLOADING=1", "NO_DISPLAY=1").stdout)
    assert no_disp["STAGE1_HEADLESS"] == ["1"]
    assert "NO_DISPLAY" in no_disp["CFG"]
    assert set(no_disp["BUILD_ALL_OBJS"]).isdisjoint(dcp_objs)

    # ESP Stage 2 and SPTM-virt are unaffected by STAGE1_DISPLAY=0.
    s2 = _parse_vars(_make_pn("CHAINLOADING=1", "ESP_STAGE2=1", "STAGE1_DISPLAY=0").stdout)
    assert "NO_DISPLAY" not in s2["CFG"]
    assert dcp_objs.issubset(set(s2["BUILD_ALL_OBJS"]))

    sptm = _parse_vars(_make_pn("CHAINLOADING=1", "SPTM_VIRT=1", "STAGE1_DISPLAY=0").stdout)
    assert "NO_DISPLAY" not in sptm["CFG"]
    assert dcp_objs.issubset(set(sptm["BUILD_ALL_OBJS"]))


def test_stage1_display_rejects_invalid_and_conflicting_flags():
    for bad in ("2", "", "0 junk", "0 1", "1 bogus"):
        r_bad = _make_pn("CHAINLOADING=1", f"STAGE1_DISPLAY={bad}", check=False)
        assert r_bad.returncode != 0, bad
        assert "STAGE1_DISPLAY must be 0 or 1" in r_bad.stderr, bad

    for padded_one in ("1", "1 ", " 1 "):
        r_conflict = _make_pn(
            "CHAINLOADING=1", f"STAGE1_DISPLAY={padded_one}", "NO_DISPLAY=1", check=False
        )
        assert r_conflict.returncode != 0, padded_one
        assert "mutually exclusive" in r_conflict.stderr, padded_one

    # Leading/trailing whitespace around 0 still selects headless Stage 1.
    padded_zero = _parse_vars(_make_pn("CHAINLOADING=1", "STAGE1_DISPLAY=0 ").stdout)
    assert padded_zero["STAGE1_HEADLESS"] == ["1"]
    assert "NO_DISPLAY" in padded_zero["CFG"]
    assert "build/dcp.o" not in set(padded_zero["BUILD_ALL_OBJS"])


def test_display_c_no_display_compiles_without_dcp_symbols(tmp_path):
    """Under NO_DISPLAY, src/display.c adopts iBoot fb without linking any DCP/DPTX/ATC code."""
    build_dir = tmp_path / "build"
    build_dir.mkdir()
    (build_dir / "build_cfg.h").write_text("#define CHAINLOADING\n#define STAGE1\n#define NO_DISPLAY\n")

    src_dir = tmp_path / "src"
    src_dir.mkdir()
    (src_dir / "display.c").write_text((ROOT / "src/display.c").read_text())

    inc = tmp_path / "inc"
    inc.mkdir()
    (inc / "dcp").mkdir()
    (inc / "types.h").write_text(
        "#pragma once\n"
        "#include <stdbool.h>\n#include <stddef.h>\n#include <stdint.h>\n"
        "typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef unsigned long u64;\n"
    )
    (inc / "utils.h").write_text(
        "#pragma once\n#include <stdio.h>\n#define UNUSED(x) (void)(x)\n"
    )
    (inc / "xnuboot.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "struct boot_video { u64 base, display, stride, width, height, depth; };\n"
        "struct boot_args { struct boot_video video; };\n"
        "extern struct boot_args cur_boot_args;\n"
    )
    (inc / "rtkit.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "#define RTKIT_LIVE_MAX_BUFFERS 4\n"
        "struct rtkit_live_buffer { u64 iova, phys, size; u32 flags, pad; };\n"
        "struct rtkit_live_state { u64 ep_map; u32 version, n_buffers; u64 pad[3]; "
        "struct rtkit_live_buffer buffers[RTKIT_LIVE_MAX_BUFFERS]; };\n"
    )
    (inc / "dcp.h").write_text(
        "#pragma once\n#include \"rtkit.h\"\n"
        "typedef struct { char dummy; } display_config_t;\n"
    )
    (inc / "adt.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "extern void *adt;\n"
        "int adt_path_offset(void *adt, const char *path);\n"
        "bool adt_is_compatible(void *adt, int node, const char *compat);\n"
        "const void *adt_getprop(void *adt, int node, const char *name, u32 *len);\n"
        "#define ADT_GETPROP(a, n, p, v) (-1)\n"
    )
    for h in (
        "dcp_iboot.h",
        "display_route.h",
        "fb.h",
        "firmware.h",
        "memory.h",
        "soc.h",
        "sptm_virt.h",
        "dcp/atc_phy_t8103.h",
        "dcp/dptx_phy.h",
    ):
        (inc / h).write_text("#pragma once\n")
    (inc / "display.h").write_text((ROOT / "src/display.h").read_text())

    driver = tmp_path / "driver.c"
    driver.write_text(
        r"""
#include <assert.h>
#include <string.h>
#include "display.h"

void *adt = (void *)1;
struct boot_args cur_boot_args = {
    .video = {.base = 0x900000000UL, .width = 2560, .height = 1664, .stride = 2560 * 4, .depth = 32},
};

static bool fake_external;
static bool fake_dispext4_only;

int adt_path_offset(void *a, const char *path)
{
    (void)a;
    if (!fake_dispext4_only && !strcmp(path, "/arm-io/disp0"))
        return 10;
    if (fake_dispext4_only && !strcmp(path, "/arm-io/dispext4"))
        return 11;
    return -1;
}

bool adt_is_compatible(void *a, int node, const char *compat)
{
    (void)a;
    (void)node;
    (void)compat;
    return false;
}

const void *adt_getprop(void *a, int node, const char *name, u32 *len)
{
    (void)a;
    if (len)
        *len = 0;
    if ((node == 10 || node == 11) && !strcmp(name, "external") && fake_external)
        return "";
    return NULL;
}

int main(void)
{
    fake_dispext4_only = false;
    fake_external = false;
    assert(display_init() == 0);
    assert(!display_is_external);

    fake_external = true;
    assert(display_init() == 0);
    assert(display_is_external);

    fake_dispext4_only = true;
    fake_external = true;
    assert(display_init() == 0);
    assert(display_is_external);

    fake_external = false;
    assert(display_init() == 0);
    assert(!display_is_external);

    assert(display_start_dcp() == 0);
    assert(display_configure("max") == 0);
    assert(display_configure_second("max") == 0);
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == 0);
    assert(!display_needs_live_receiver());
    assert(!display_handed_on_live());
    assert(display_prepare_live_handoff() == 0);
    assert(display_afk_var() == NULL);
    assert(display_set_afk_live("0000,0000"));
    struct display_live_rtkit_record rec;
    assert(display_live_rtkit_record(&rec) == -1);
    return 0;
}
"""
    )
    binary = tmp_path / "test_display_nodisplay"
    subprocess.run(
        host_cc()
        + [
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-I{inc}",
            str(src_dir / "display.c"),
            str(driver),
            "-o",
            str(binary),
        ],
        check=True,
    )
    subprocess.run([str(binary)], check=True)
