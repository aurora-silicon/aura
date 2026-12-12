# SPDX-License-Identifier: GPL-2.0-only
"""Run kboot's simplefb and notch fixups on a synthetic J516C tree."""
import subprocess

import pytest

from fdt_harness import LIBFDT, LIBFDT_SOURCES, PRELUDE, REPO, definition
from host_compiler import host_cc


@pytest.fixture(scope="module")
def framebuffer(tmp_path_factory):
    source = (REPO / "src/kboot.c").read_text()
    helpers = source[source.index("static bool adt_panel_has_notch("):
                     source.index("static int dt_set_rng_seed_sep(")]
    code = PRELUDE + r'''
#include "fdt_disable.h"
#define MAX_CHOSEN_PARAMS 2
#define T8015 0x8015
static unsigned chip_id = 0x6031, board_id;
static const char *chosen_params[MAX_CHOSEN_PARAMS][2];
struct boot_video { u64 base, display, stride, width, height, depth; };
static struct { struct boot_video video; } cur_boot_args;
static int adt_path_offset(void *a, const char *p) { return a && !strcmp(p, "/product") ? 1 : -1; }
static void *adt = tree;
static u32 occluded = 1;
#define ADT_GETPROP(a, n, name, out) (*(out) = occluded, 0)
''' + helpers + definition(source, "int kboot_fdt_path_exact(") + definition(
        source, "static int dt_set_fb(") + r'''
static u32 cell(int node, const char *key)
{
    int len;
    const fdt32_t *p = fdt_getprop(dt, node, key, &len);
    assert(p && len == 4);
    return fdt32_ld(p);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const char *mode = argv[1];
    fresh();
    int aliases = node_at("/", "aliases");
    assert(!fdt_setprop_string(dt, aliases, "dcp", "/soc/dcp@0"));
    node_at("/", "soc");
    int dcp = node_at("/soc", "dcp@0");
    node_at("/", "chosen");
    int fb = node_at("/chosen", "framebuffer@0");
    assert(!fdt_setprop_string(dt, fb, "status", "disabled"));
    assert(!fdt_setprop_string(dt, fb, "compatible", "simple-framebuffer"));
    const u64 base = 0x100000000UL, stride = 14080; /* padded, not width * 4 */
    struct boot_video *v = &cur_boot_args.video;
    *v = (struct boot_video){base, 0, stride, 3456, 2234, 0x1001e};
    bool crop = !strcmp(mode, "crop");
    bool plain = !strcmp(mode, "plain");
    if (crop) {
        chosen_params[0][0] = "aurora,show-notch";
        chosen_params[0][1] = "0";
        assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/chosen"), chosen_params[0][0], "0"));
        v->depth = 32;
    } else if (plain) {
        occluded = 0;
        v->depth = 16;
        v->stride = 6912;
    } else if (!strcmp(mode, "stale")) {
        assert(!fdt_setprop_u32(dt, fdt_path_offset(dt, "dcp"), "apple,notch-height", 32));
    } else if (strcmp(mode, "default")) {
        if (!strcmp(mode, "width")) v->width = 0;
        else if (!strcmp(mode, "short")) v->stride = v->width * 4 - 1;
        else if (!strcmp(mode, "height")) v->height = 1UL << 32;
        else if (!strcmp(mode, "stride")) v->stride += 1UL << 32;
        else if (!strcmp(mode, "wrap")) v->base = UINT64_MAX - stride * v->height + 2;
        else if (!strcmp(mode, "depth")) v->depth = 24;
        else assert(0);
        assert(!fdt_setprop_string(dt, fb, "status", "okay"));
        assert(!dt_set_fb());
        const char *s = fdt_getprop(dt, fdt_path_offset(dt, "/chosen/framebuffer"), "status", NULL);
        assert(s && !strcmp(s, "disabled"));
        return 0;
    }

    assert(!dt_set_fb());
    fb = fdt_path_offset(dt, "/chosen/framebuffer");
    dcp = fdt_path_offset(dt, "dcp");
    assert(fb >= 0 && dcp >= 0 && !fdt_getprop(dt, fb, "status", NULL));
    assert(cell(fb, "width") == 3456 && cell(fb, "stride") == v->stride);
    assert(cell(fb, "height") == (crop ? 2160 : 2234));
    const char *format = plain ? "r5g6b5" : crop ? "x8r8g8b8" : "x2r10g10b10";
    assert(!strcmp(fdt_getprop(dt, fb, "format", NULL), format));
    int len;
    const fdt64_t *r = fdt_getprop(dt, fb, "reg", &len);
    assert(r && len == 16 && fdt64_ld(r) == base + (crop ? 74 * stride : 0));
    assert(fdt64_ld(r) + fdt64_ld(r + 1) == base + v->stride * 2234);
    char name[32];
    snprintf(name, sizeof(name), "framebuffer@%lx", (u64)fdt64_ld(r));
    assert(!strcmp(fdt_get_name(dt, fb, NULL), name));
    const char *show = fdt_getprop(dt, fdt_path_offset(dt, "/chosen"), "aurora,show-notch", NULL);
    if (plain) {
        assert(!show && !fdt_getprop(dt, dcp, "apple,notch-height", NULL));
    } else {
        assert(show && !strcmp(show, crop ? "0" : "1"));
        assert(cell(dcp, "apple,notch-height") == 74);
    }
    return 0;
}
'''
    binary = tmp_path_factory.mktemp("simplefb") / "handoff"
    subprocess.run(host_cc() + [
        "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-I", str(LIBFDT),
        "-I", str(REPO / "src"), "-x", "c", "-", str(REPO / "src/fdt_disable.c"),
        *(str(LIBFDT / f) for f in LIBFDT_SOURCES), "-o", str(binary),
    ], check=True, input=code, text=True)
    return binary


@pytest.mark.parametrize("mode", ["default", "crop", "plain", "stale", "width", "short",
                                  "height", "stride", "wrap", "depth"])
def test_framebuffer(framebuffer, mode):
    subprocess.run([framebuffer, mode], check=True)
