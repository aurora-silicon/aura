# SPDX-License-Identifier: GPL-2.0-only
"""Stage 1 defaults to NO_DISPLAY; STAGE1_DISPLAY=1 opts back in; T8103 DP stays skipped."""

from pathlib import Path
import os
import re
import shutil
import subprocess


ROOT = Path(__file__).resolve().parents[2]
MAKE = shutil.which("gmake") or "make"


def build_cfg(*args: str) -> str:
    subprocess.run(
        [MAKE, "-s", "build-cfg", *args],
        cwd=ROOT,
        check=True,
    )
    return (ROOT / "build" / "build_cfg.h").read_text()


def test_no_display_is_explicit_and_defaults_off():
    assert "#define NO_DISPLAY" not in build_cfg("NO_DISPLAY=0")
    assert build_cfg("NO_DISPLAY=1").count("#define NO_DISPLAY") == 1


def test_stage1_defaults_to_no_display_and_opt_in_clears_it():
    stage1_default = build_cfg("CHAINLOADING=1")
    assert stage1_default.count("#define NO_DISPLAY") == 1

    stage1_explicit = build_cfg("CHAINLOADING=1", "NO_DISPLAY=1")
    assert stage1_explicit.count("#define NO_DISPLAY") == 1

    stage1_opt_in = build_cfg("CHAINLOADING=1", "STAGE1_DISPLAY=1")
    assert "#define NO_DISPLAY" not in stage1_opt_in

    stage2 = build_cfg("CHAINLOADING=1", "ESP_STAGE2=1")
    assert "#define NO_DISPLAY" not in stage2


def test_stage1_display_and_no_display_conflict():
    res = subprocess.run(
        [MAKE, "-s", "build-cfg", "CHAINLOADING=1", "STAGE1_DISPLAY=1", "NO_DISPLAY=1"],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    assert res.returncode != 0
    assert "mutually exclusive" in (res.stderr + res.stdout)


def _function(text: str, signature: str) -> str:
    start = text.index(signature)
    end, depth = text.index("{", start) + 1, 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


T8103_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef unsigned long u64;
#define UNUSED(x) (void)(x)
#define FB_DEPTH_FLAG_RETINA 0x10000
#define DCP_SLEEP_IF_EXTERNAL 1
#define DCP_QUIESCED 2
%(chips)s
enum fw_version { V15_0B1 = 1, V_UNKNOWN = 2 };
#define FW_MAX V_UNKNOWN

typedef struct { int dummy; } display_config_t;
static const display_config_t display_config_m1 = {0};
static const display_config_t display_config_t8103_dcpext[2] = {{1}, {2}};
static const display_config_t *t8103_config = &display_config_m1;

static u32 chip_id = T8103, board_id;
static bool is_mac = true;
static bool display_is_external, display_needs_power_cycle, display_mirroring_vram;
static void *dcp, *iboot;
static struct { struct { u64 base, width, height, depth; } video; } cur_boot_args;
static struct { enum fw_version version; } os_firmware = {V15_0B1};
static int dummy_adt;
static void *adt = &dummy_adt;

static bool inherited_live;
static unsigned dp_port_probes, configures;

static bool adt_is_compatible(void *tree, int node, const char *compat)
{
    (void)tree; (void)node; (void)compat;
    return false;
}
static int adt_path_offset(void *tree, const char *path)
{
    (void)tree;
    if (!strcmp(path, "/product"))
        return 1;
    if (!strcmp(path, "/arm-io/disp0"))
        return 2;
    return -1;
}
static int adt_getprop_copy(void *tree, int node, const char *name, void *out, size_t len)
{
    (void)tree; (void)node; (void)name;
    memset(out, 0, len);
    return -1;
}
#define ADT_GETPROP(adt, node, name, val) adt_getprop_copy(adt, node, name, (val), sizeof(*(val)))
static const void *adt_getprop(void *tree, int node, const char *name, u32 *len)
{
    (void)tree; (void)len;
    if (node == 2 && !strcmp(name, "external"))
        return (const void *)1;
    return NULL;
}
static int atc_t8103_find_dp_port(void)
{
    dp_port_probes++;
    return 0;
}
static int display_configure(const char *config)
{
    (void)config;
    configures++;
    return 0;
}
static void display_shutdown(int mode) { (void)mode; }
static bool dcp_handed_on_live(void) { return false; }
static bool display_inherited_live_heap(u64 *start) { (void)start; return inherited_live; }
static int display_init_t8152(void) { return 0; }
static const void *display_inherited_live_rtkit_state(const char **alias)
{
    *alias = "dcp";
    return (const void *)1;
}
static void fb_clear_direct(void) {}
static bool firmware_sfw_in_range(enum fw_version lo, enum fw_version hi)
{
    (void)lo; (void)hi;
    return false;
}
static bool display_internal_panel_absent(int node, int product)
{
    (void)node; (void)product;
    return false;
}

%(t8103_dp)s

%(display_init)s

int main(void)
{
    /* 1. External dummy framebuffer on T8103. */
    inherited_live = false;
    cur_boot_args.video.width = 640;
    cur_boot_args.video.height = 1136;
    cur_boot_args.video.depth = 32;
    dp_port_probes = configures = 0;
    assert(display_init() == 0);
#ifdef NO_DISPLAY
    assert(dp_port_probes == 0);
#else
    assert(dp_port_probes == 1);
#endif

    /* 2. External non-dummy framebuffer on T8103. */
    cur_boot_args.video.width = 1920;
    cur_boot_args.video.height = 1080;
    dp_port_probes = configures = 0;
    assert(display_init() == 0);
#ifdef NO_DISPLAY
    assert(dp_port_probes == 0);
#else
    assert(dp_port_probes == 1);
#endif

    /* 3. Inherited live heap on T8103. */
    inherited_live = true;
    dp_port_probes = configures = 0;
    assert(display_init() == 0);
#ifdef NO_DISPLAY
    assert(dp_port_probes == 0);
#else
    assert(dp_port_probes == 1);
#endif
    return 0;
}
"""


def test_t8103_dp_probe_skipped_under_no_display(tmp_path):
    display = (ROOT / "src/display.c").read_text()
    soc = (ROOT / "src/soc.h").read_text()
    chips = "\n".join(
        re.findall(
            r"^#define (?:T8103|T8140|T8132|T8152|T6000|T6040|T6041|S5L8960X)\s+0x[0-9a-fA-F]+\s*$",
            soc,
            re.M,
        )
    )
    code = tmp_path / "t8103-no-display.c"
    code.write_text(
        T8103_HARNESS
        % {
            "chips": chips,
            "t8103_dp": _function(display, "static int display_init_t8103_dp("),
            "display_init": _function(display, "int display_init(void)"),
        }
    )
    cc = os.environ.get("CC", "cc")
    for extra in (["-DNO_DISPLAY"], []):
        binary = tmp_path / ("t8103-nodisp" if extra else "t8103-disp")
        subprocess.run(
            [cc, "-std=gnu11", "-O1", "-Wall", "-Wextra", "-Werror",
             "-Wno-unused-function", "-Wno-unused-const-variable", "-Wno-unused-variable",
             "-Wno-format", *extra, str(code), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True, timeout=30)
