# SPDX-License-Identifier: MIT
"""T8152 display framebuffer ownership and the J873g second display.

Builds one host unit from production sources (T8152_DISPLAY_SOURCE/src): the
display.c state block (globals, configs, second-display state) and its real
display_start_dcp, display_map_fb, mode parse/choose, display_swap,
display_configure, display_swap_state and display_configure_second. The iBoot
types come from dcp_iboot.h.

Host models:
- Each DCP has two DARTs (disp, dcp) that record every mapping. dart_unmap_checked()
  must match a live mapping exactly; dart_find_iova() returns the first gap.
- iova_alloc()/iova_free() track live allocations; a free must match one.
- The iBoot calls are scripted: one connected sink with a mode list and one
  32 bpp color mode. SET_SURFACE records the scanout DVA and requires it to be
  mapped on both DARTs of the current DCP.
- dcp_init() hands out a fresh DCP per call; the first one already maps the
  boot framebuffer (found by dart_search), later ones do not.
- display_shutdown(), fb_reinit() and the ADT identity are recorded leaves.
"""
from pathlib import Path
import os
import re
import subprocess

import pytest

SOURCE = Path(os.environ.get("T8152_DISPLAY_SOURCE", Path(__file__).resolve().parents[2]))


def block(text, start):
    end, depth = text.index("{", start) + 1, 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


def function(text, signature):
    match = re.search(r"^" + re.escape(signature), text, re.M)
    assert match, signature
    return block(text, match.start()) + "\n"


def define(text, name):
    match = re.search(r"^#define " + re.escape(name) + r"\b(?:.*\\\n)*.*$", text, re.M)
    assert match, name
    return match.group(0) + "\n"


def unit():
    ibh = (SOURCE / "src/dcp_iboot.h").read_text()
    dcph = (SOURCE / "src/dcp.h").read_text()
    disp = (SOURCE / "src/display.c").read_text()
    types = ibh[ibh.index("enum DCPEOTF {"):ibh.index("dcp_iboot_if_t *dcp_ib_init")]
    config = dcph[dcph.index("typedef struct {"):dcph.index("} display_config_t;")] + "} display_config_t;\n"
    state = disp[disp.index("static dcp_dev_t *dcp;"):disp.index("static const display_config_t *t8103_config")]
    display = "".join((
        define(disp, "DISPLAY_STATUS_DELAY"), define(disp, "DISPLAY_STATUS_RETRIES"),
        define(disp, "COMPARE"), define(disp, "abs"),
        state,
        LEAVES,
        function(disp, "u64 display_mode_fb_size("),
        function(disp, "static void display_choose_timing_mode("),
        function(disp, "static void display_choose_color_mode("),
        function(disp, "static bool display_t6030_hands_off("),
        function(disp, "static bool display_unmap_fb("),
        function(disp, "static bool display_fb_has_room("),
        function(disp, "static uintptr_t display_map_fb("),
        function(disp, "static void display_stop_failed_dcp("),
        function(disp, "int display_start_dcp("),
        block(disp, disp.index("struct display_options {")) + ";\n",
        function(disp, "int display_parse_mode("),
        function(disp, "static int display_swap("),
        function(disp, "static int display_service_dcp("),
        function(disp, "static bool display_wait_sink("),
        function(disp, "int display_configure("),
        function(disp, "static int display_init_t8152_hdmi("),
        function(disp, "static void display_swap_state("),
        function(disp, "static bool display_t8152_has_second_route("),
        function(disp, "int display_configure_second("),
    ))
    return PREFIX + types + config + display + CASES


PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32;
typedef unsigned long u64;
typedef long s64;
_Static_assert(sizeof(u64) == 8 && sizeof(s64) == 8, "target LP64 integer sizes");
#define PACKED __attribute__((packed))
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define SZ_16K (1 << 14)
#define SZ_32M (1 << 25)
#define T6030 0x6030
#define T8103 0x8103
#define T8152 0x8152
#define DART_PTR_ERR (1ULL << 63)
#define DART_IS_ERR(v) (((v) >> 63) & 1)
#define FB_DEPTH_MASK 0xff
#define FB_DEPTH_FLAG_RETINA 0x10000
static u32 chip_id = T8152, board_id = 0x24;
static bool adt_disp0_external = true;
static bool adt_has_dcpext0 = true;
static bool adt_has_dart_dcpext0 = true;
static bool adt_has_dart_dispext0 = true;
static bool adt_has_dp2hdmi_gpio0 = true;
static bool adt_has_dptx_phy = true;
static bool adt_dptx_phy_t8152 = true;

/* A DART that records mappings. */
struct mapping { u64 dva, pa, size; bool live; };
struct fake_dart { struct mapping maps[16]; };
typedef struct fake_dart dart_dev_t;
typedef struct { dart_dev_t *dart_disp, *dart_dcp; void *iovad_dcp, *dptx_ep; bool dp2hdmi; } dcp_dev_t;
typedef void afk_epic_ep_t;
typedef struct { int id; } dcp_iboot_if_t;
struct boot_video { u64 base, display, stride, width, height, depth; };
static struct { u64 revision; struct boot_video video; } cur_boot_args;
typedef enum _dcp_shutdown_mode { DCP_QUIESCED = 0, DCP_SLEEP_IF_EXTERNAL = 1, DCP_SLEEP = 2 } dcp_shutdown_mode;
'''

LEAVES = r'''
/* ---- host models ---- */
static u8 boot_args_copy[sizeof(cur_boot_args)];
static u64 boot_args_addr = (u64)boot_args_copy;
static void *adt = (void *)1;
#define BOOT_DVA 0x10004000UL
static u64 vram_pa, vram_size;
static int dcps_started, shutdowns, fb_reinits, allocations, hpd_pokes;
static dcp_dev_t dcps[4], *shut_down[4];
static struct fake_dart darts[8];
static dcp_iboot_if_t iboots[4];

static struct mapping *find_map(dart_dev_t *d, u64 dva)
{
    for (int i = 0; i < 16; i++)
        if (d->maps[i].live && d->maps[i].dva == dva)
            return &d->maps[i];
    return NULL;
}
static int live_maps(dart_dev_t *d)
{
    int n = 0;
    for (int i = 0; i < 16; i++)
        n += d->maps[i].live;
    return n;
}
static void add_map(dart_dev_t *d, u64 dva, u64 pa, u64 size)
{
    for (int i = 0; i < 16; i++) {
        struct mapping *m = &d->maps[i];
        if (m->live)
            assert(dva + size <= m->dva || m->dva + m->size <= dva);
    }
    for (int i = 0; i < 16; i++)
        if (!d->maps[i].live) {
            d->maps[i] = (struct mapping){dva, pa, size, true};
            return;
        }
    assert(!"mapping table full");
}
static int dart_map(dart_dev_t *d, u64 iova, void *pa, size_t size)
{
    add_map(d, iova, (u64)pa, size);
    return 0;
}
static bool dart_unmap_checked(dart_dev_t *d, u64 iova, size_t size)
{
    struct mapping *m = find_map(d, iova);
    assert(m && m->size == size && "unmap of a range that is not mapped");
    m->live = false;
    return true;
}
static bool dart_has_failed(dart_dev_t *d) { return !d; }
static void *dart_translate_silent(dart_dev_t *d, u64 iova)
{
    for (int i = 0; i < 16; i++) {
        struct mapping *m = &d->maps[i];
        if (m->live && iova >= m->dva && iova < m->dva + m->size)
            return (void *)(m->pa + (iova - m->dva));
    }
    return NULL;
}
static u64 dart_vm_base(dart_dev_t *d) { (void)d; return 0x10000000; }
static u64 dart_find_iova(dart_dev_t *d, s64 start, size_t size)
{
    u64 dva = start;
    for (bool moved = true; moved;) {
        moved = false;
        for (int i = 0; i < 16; i++) {
            struct mapping *m = &d->maps[i];
            if (m->live && dva < m->dva + m->size && m->dva < dva + size) {
                dva = ALIGN_UP(m->dva + m->size, SZ_16K);
                moved = true;
            }
        }
    }
    return dva;
}
static u64 dart_search(dart_dev_t *d, void *pa)
{
    for (int i = 0; i < 16; i++)
        if (d->maps[i].live && d->maps[i].pa == (u64)pa)
            return d->maps[i].dva;
    return 0;
}

/* DCP IOVA allocator: high window, live allocations tracked. */
static struct { u64 dva, size; bool live; } iovas[16];
static u64 iova_next = 0x80000000UL;
static int live_iovas(void)
{
    int n = 0;
    for (int i = 0; i < 16; i++)
        n += iovas[i].live;
    return n;
}
static bool iova_live(u64 dva)
{
    for (int i = 0; i < 16; i++)
        if (iovas[i].live && iovas[i].dva == dva)
            return true;
    return false;
}
static u64 iova_alloc(void *d, size_t size)
{
    (void)d;
    for (int i = 0; i < 16; i++)
        if (!iovas[i].live) {
            iovas[i].dva = iova_next;
            iovas[i].size = size;
            iovas[i].live = true;
            iova_next += ALIGN_UP(size, SZ_32M);
            return iovas[i].dva;
        }
    assert(!"iova table full");
    return 0;
}
static void iova_free(void *d, u64 dva, size_t size)
{
    (void)d;
    for (int i = 0; i < 16; i++)
        if (iovas[i].live && iovas[i].dva == dva) {
            assert(iovas[i].size == size);
            iovas[i].live = false;
            return;
        }
    assert(!"free of an IOVA that is not allocated");
}

/* DCP lifecycle */
static bool has_dcp_left_running;
static bool dcp_left_running(void) { return has_dcp_left_running; }
static bool has_dcp_init_left_quiesced;
static bool dcp_init_left_quiesced(void) { return has_dcp_init_left_quiesced; }
/* display.c: the AFK hand-off bookkeeping (test_display_afk_live.py) is out of scope here. */
static void display_afk_restart(const char *path) { (void)path; }
static const display_config_t *display_get_config(void) { has_dcp = true; return t8152_config; }
static void display_note_scanout(void) {}
static bool fail_dcp_init, dcp_init_leaves_running;
/* A page of the firmware's own, that far behind the start of the boot framebuffer, on one DART. */
static u64 neighbour_at;
static bool neighbour_on_dcp;
static dcp_dev_t *dcp_init(const display_config_t *cfg)
{
    if (fail_dcp_init) {
        /* A failed init that could not quiesce the RTKit it booted. */
        has_dcp_left_running = dcp_init_leaves_running;
        return NULL;
    }
    assert(dcps_started < 4);
    dcp_dev_t *d = &dcps[dcps_started];
    d->dp2hdmi = cfg->dp2hdmi_gpio[0];
    d->dart_disp = &darts[2 * dcps_started];
    d->dart_dcp = &darts[2 * dcps_started + 1];
    /* iBoot maps the boot framebuffer for the first DCP only. */
    if (!dcps_started) {
        add_map(d->dart_disp, BOOT_DVA, vram_pa, vram_size);
        add_map(d->dart_dcp, BOOT_DVA, vram_pa, vram_size);
        if (neighbour_at)
            add_map(neighbour_on_dcp ? d->dart_dcp : d->dart_disp, BOOT_DVA + neighbour_at,
                    0x5550000000UL, SZ_16K);
    }
    dcps_started++;
    return d;
}
static int dcp_shutdown(dcp_dev_t *d, bool sleep) { (void)d; (void)sleep; assert(!"DCP start failed"); return 0; }
static dcp_iboot_if_t *dcp_ib_init(dcp_dev_t *d) { iboots[d - dcps].id = d - dcps; return &iboots[d - dcps]; }
static int display_get_vram(u64 *pa, u64 *size) { *pa = vram_pa; *size = vram_size; return 0; }
static int display_shutdown(dcp_shutdown_mode mode)
{
    assert(mode == DCP_QUIESCED && shutdowns < 4);
    shut_down[shutdowns++] = dcp;
    iboot = NULL;
    return 0;
}
static int dcp_connect_dptx(dcp_dev_t *d) { (void)d; return 0; }
/* The converter's HPD pin level (-1: unreadable, the old always-asserted report) and what was
 * reported to the dptx-port. */
static int hpd_pin = -1, hpd_queries;
static bool hpd_reported;
static bool hpd_needed;
static int dcp_hdmi_hpd_level(dcp_dev_t *d, bool needed) { (void)d; hpd_needed = needed; return hpd_pin; }
static int dcp_dptx_hpd(void *ep, u32 port, bool hpd) { (void)ep; (void)port; hpd_reported = hpd; hpd_pokes++; return 0; }
/* The converter's modes appear once it was serviced irqs_needed times. */
static int sink_irqs, irqs_needed, queries_needed;
static bool dcp_work_fails;
static int dcp_dptx_sink_irq(void *ep, u32 port) { (void)ep; assert(!port); sink_irqs++; return 0; }
/* The J873g ADT gives dp2hdmi-gpio0 function-hdmi_hpd and its dptx-port speaks AFKv2. */
static bool dcp_dptx_needs_ap_hpd(dcp_dev_t *d) { (void)d; return chip_id == T8152; }
static u64 current_tick;
static int dcp_work(dcp_dev_t *d) { (void)d; current_tick += 1000; return dcp_work_fails ? -1 : 0; }
static u64 timeout_calculate(u32 usec) { return current_tick + usec; }
static void mdelay(unsigned ms) { (void)ms; }
static u64 get_ticks(void) { return current_tick; }
static u64 ticks_to_msecs(u64 t) { return t; }
static void mmu_map_framebuffer(u64 a, u64 s) { (void)a; (void)s; }
static bool display_inherited_live_heap(u64 *start) { (void)start; return false; }
static bool display_mirroring_vram;
static dart_dev_t *dart_init_adt(const char *p, int i, int d, bool k)
{ (void)p; (void)i; (void)d; (void)k; return NULL; }
static void dart_shutdown(dart_dev_t *d) { (void)d; }
enum {
    ADT_DISP0 = 1,
    ADT_DCPEXT0,
    ADT_DART_DCPEXT0,
    ADT_DART_DISPEXT0,
    ADT_DP2HDMI_GPIO0,
    ADT_DPTX_PHY,
};
static int adt_path_offset(void *a, const char *p)
{
    if (!a)
        return -1;
    if (!strcmp(p, "/arm-io/disp0"))
        return ADT_DISP0;
    if (!strcmp(p, "/arm-io/dcpext0"))
        return adt_has_dcpext0 ? ADT_DCPEXT0 : -1;
    if (!strcmp(p, "/arm-io/dart-dcpext0"))
        return adt_has_dart_dcpext0 ? ADT_DART_DCPEXT0 : -1;
    if (!strcmp(p, "/arm-io/dart-dispext0"))
        return adt_has_dart_dispext0 ? ADT_DART_DISPEXT0 : -1;
    if (!strcmp(p, "/arm-io/dp2hdmi-gpio0"))
        return adt_has_dp2hdmi_gpio0 ? ADT_DP2HDMI_GPIO0 : -1;
    if (!strcmp(p, "/arm-io/dptx-phy"))
        return adt_has_dptx_phy ? ADT_DPTX_PHY : -1;
    return -1;
}
static const void *adt_getprop(void *a, int n, const char *p, u32 *len)
{
    (void)a;
    if (len)
        *len = 0;
    if (n == ADT_DISP0 && !strcmp(p, "external") && adt_disp0_external)
        return (const void *)1;
    return NULL;
}
static int adt_setprop(void *a, int n, const char *p, void *v, size_t s) { (void)a; (void)n; (void)p; (void)v; (void)s; assert(0); return -1; }
static bool adt_is_compatible(void *a, int n, const char *c)
{
    (void)a;
    if (n == ADT_DPTX_PHY && !strcmp(c, "dptx-phy,t8152"))
        return adt_dptx_phy_t8152;
    return false;
}
static void fb_reinit(void) { fb_reinits++; }
static u64 top_of_memory_alloc(size_t s)
{
    allocations++;
    void *p = aligned_alloc(SZ_16K, ALIGN_UP(s, SZ_16K));
    assert(p);
    return (u64)p;
}

/* iBoot: one connected sink with a scripted mode list, one 32 bpp color mode. */
static dcp_timing_mode_t modes[4];
static int nmodes, set_mode_failures, set_mode_calls;
static int hpd_timings, hpd_colors;
static dcp_color_mode_t color = {.valid = 1, .bpp = 32};
static u64 scanout;
static dcp_dev_t *scanout_dcp;
static int dcp_ib_set_power(dcp_iboot_if_t *ib, bool on) { (void)ib; (void)on; return 0; }
static int dcp_ib_get_hpd(dcp_iboot_if_t *ib, int *timing_cnt, int *color_cnt)
{
    (void)ib;
    hpd_queries++;
    if (sink_irqs < irqs_needed || hpd_queries < queries_needed) {
        *timing_cnt = *color_cnt = 0;
        return 0;
    }
    *timing_cnt = hpd_timings ? hpd_timings : nmodes;
    *color_cnt = hpd_colors ? hpd_colors : 1;
    return 1;
}
static int dcp_ib_get_timing_modes(dcp_iboot_if_t *ib, dcp_timing_mode_t **m) { (void)ib; *m = modes; return nmodes; }
static int dcp_ib_get_color_modes(dcp_iboot_if_t *ib, dcp_color_mode_t **m) { (void)ib; *m = &color; return 1; }
static int dcp_ib_set_mode(dcp_iboot_if_t *ib, dcp_timing_mode_t *t, dcp_color_mode_t *c)
{
    (void)ib; (void)t; (void)c;
    set_mode_calls++;
    if (set_mode_failures) {
        set_mode_failures--;
        return -1;
    }
    return 0;
}
static int dcp_ib_set_surface(dcp_iboot_if_t *ib, dcp_layer_t *layer)
{
    assert(ib == iboot);
    u64 dva = layer->planes[0].addr;
    struct mapping *a = find_map(dcp->dart_disp, dva), *b = find_map(dcp->dart_dcp, dva);
    assert(a && b && "scanout DVA is not mapped on both DARTs");
    assert(a->size >= (u64)layer->planes[0].stride * layer->height);
    scanout = dva;
    scanout_dcp = dcp;
    return 0;
}
'''

CASES = r'''
static void mode(int i, u32 w, u32 h)
{
    modes[i] = (dcp_timing_mode_t){.valid = 1, .width = w, .height = h, .fps = 60 << 16};
}
/* A 640x1136 boot framebuffer (the stage before), too small for 1280x720. */
static void boot(u32 chip)
{
    chip_id = chip;
    vram_size = ALIGN_UP(640 * 1136 * 4, SZ_16K);
    vram_pa = top_of_memory_alloc(vram_size);
    allocations = 0;
    cur_boot_args.video = (struct boot_video){
        .base = vram_pa, .stride = 640 * 4, .width = 640, .height = 1136, .depth = 32};
    nmodes = 2;
    mode(0, 1280, 720);
    mode(1, 1920, 1080);
}
/* The scanout DVA is the framebuffer DVA, mapped on both DARTs, and nothing
 * else is left mapped or allocated. */
static void assert_scanout_owned(int maps)
{
    assert(scanout == fb_dva && scanout_dcp == dcp);
    assert(find_map(dcp->dart_disp, fb_dva) && find_map(dcp->dart_dcp, fb_dva));
    assert(find_map(dcp->dart_disp, fb_dva)->size == fb_size);
    assert(live_maps(dcp->dart_disp) == maps + (neighbour_at && !neighbour_on_dcp));
    assert(live_maps(dcp->dart_dcp) == maps + (neighbour_at && neighbour_on_dcp));
}

/* The size of a reallocated framebuffer: see display_configure(). */
#define GROWN(w, h) ALIGN_UP((w) * (h) * 4 + 24 * SZ_16K, SZ_16K)

/* No room at the old DVA: its last page is taken. */
static void no_room_keeps_scanout(u32 chip, bool on_dcp)
{
    boot(chip);
    if (chip != T8152)
        t8152_config = &display_config_j873_hdmi;
    neighbour_at = GROWN(1280, 720) - SZ_16K;
    neighbour_on_dcp = on_dcp;
    assert(display_configure("1280x720@60") == 1);
    /* The new framebuffer took over its temporary DVA: still mapped and
     * allocated; the boot framebuffer's DVA is gone. */
    assert(fb_dva != BOOT_DVA && iova_live(fb_dva) && live_iovas() == 1);
    assert(!find_map(dcp->dart_disp, BOOT_DVA) && !find_map(dcp->dart_dcp, BOOT_DVA));
    assert(cur_boot_args.video.base != vram_pa && cur_boot_args.video.width == 1280);
    assert_scanout_owned(1);
    u64 grown = fb_dva;

    /* A later modeset that fits swaps the same framebuffer again. */
    scanout = 0;
    assert(display_configure("1280x720@60") == 1);
    assert(fb_dva == grown && live_iovas() == 1);
    assert_scanout_owned(1);

    /* Growing again releases the previous allocated DVA. Whatever is free behind
     * it belongs to the allocator, so it does not grow in place. */
    assert(display_configure("1920x1080@60") == 1);
    assert(fb_dva != grown && !iova_live(grown) && iova_live(fb_dva) && live_iovas() == 1);
    assert(!find_map(dcp->dart_disp, grown) && !find_map(dcp->dart_dcp, grown));
    assert(cur_boot_args.video.width == 1920);
    assert_scanout_owned(1);
}

static void t8152_no_room_on_disp(void) { no_room_keeps_scanout(T8152, false); }
static void t8152_no_room_on_dcp(void) { no_room_keeps_scanout(T8152, true); }
static void other_chip_no_room(void) { no_room_keeps_scanout(T8103, false); }

static void t8152_growth_remaps(void)
{
    /* With room for it, the framebuffer moves back to its original DVA and the
     * temporary one is released. The first page behind it is taken. */
    boot(T8152);
    neighbour_at = GROWN(1920, 1080);
    assert(display_configure("1280x720@60") == 1);
    assert(fb_dva == BOOT_DVA && !live_iovas());
    assert(cur_boot_args.video.base != vram_pa && cur_boot_args.video.width == 1280);
    assert_scanout_owned(1);
    /* The internal DCP is running at the hand-off. */
    assert(display_dcp_handoff_state() == 1);

    static u64 grown; /* static: top_of_memory_alloc() is never undone, which is no leak */
    grown = cur_boot_args.video.base;
    assert(display_configure("1920x1080@60") == 1);
    assert(fb_dva == BOOT_DVA && cur_boot_args.video.base != grown && !live_iovas());
    assert(cur_boot_args.video.width == 1920);
    assert_scanout_owned(1);
}

static void other_chip_growth_remaps(void)
{
    /* The same elsewhere. */
    boot(T8103);
    t8152_config = &display_config_j873_hdmi;
    assert(display_configure("1280x720@60") == 1);
    assert(fb_dva == BOOT_DVA && !live_iovas());
    assert_scanout_owned(1);
    /* The hand-off state is T8152 only. */
    assert(display_dcp_handoff_state() == -1);
    /* The HPD poke is T8152 only, also on a DPTX route. */
    assert(display_is_dptx && !hpd_pokes);
}

static void second_display_failure_restores_first(void)
{
    boot(T8152);
    assert(display_configure("1280x720@60") == 1);
    dcp_dev_t *first = dcp;
    dcp_iboot_if_t *first_iboot = iboot;
    u64 first_dva = fb_dva, first_size = fb_size;
    struct boot_video first_video = cur_boot_args.video;
    int first_maps = live_maps(first->dart_disp);
    fb_reinits = allocations = 0;

    /* Both SET_MODE attempts fail on the second display. */
    set_mode_failures = 2;
    assert(display_configure_second("max") < 0);
    assert(allocations == 1 && shutdowns == 1 && shut_down[0] == &dcps[1]);
    assert(dcp == first && iboot == first_iboot && fb_dva == first_dva && fb_size == first_size);
    assert(!memcmp(&cur_boot_args.video, &first_video, sizeof(first_video)));
    assert(!memcmp(boot_args_copy + offsetof(__typeof__(cur_boot_args), video), &first_video,
                   sizeof(first_video)));
    assert(fb_reinits == 1 && live_maps(first->dart_disp) == first_maps);
    assert(!display_second_video.base);
    /* The second display's failure is not the internal DCP's state. */
    assert(display_dcp_handoff_state() == 1);

    /* A retry reuses the framebuffer allocated for the failed attempt. */
    u64 second_fb = display_other.video.base;
    assert(second_fb);
    assert(display_configure_second("max") == 1);
    assert(allocations == 1 && display_second_video.base == second_fb);
    assert(display_second_video.width == 1920 && scanout_dcp == &dcps[2]);
    assert(dcp == first && fb_dva == first_dva && fb_size == first_size);
    assert(!memcmp(&cur_boot_args.video, &first_video, sizeof(first_video)));
    /* The second display has its own framebuffer DVA, the first keeps its own. */
    assert(display_other.fb_dva && find_map(dcps[2].dart_disp, display_other.fb_dva));
    assert(find_map(first->dart_disp, first_dva) && find_map(first->dart_dcp, first_dva));
}

static void second_display_identity(void)
{
    boot(T8152);
    /* Internal-panel T8152 machine (disp0 lacks "external") refuses cleanly. */
    adt_disp0_external = false;
    assert(display_configure_second("max") == -1);
    adt_disp0_external = true;
    /* Missing HDMI route nodes or incompatible PHY refuse cleanly. */
    adt_has_dp2hdmi_gpio0 = false;
    assert(display_configure_second("max") == -1);
    adt_has_dp2hdmi_gpio0 = true;
    adt_has_dcpext0 = false;
    assert(display_configure_second("max") == -1);
    adt_has_dcpext0 = true;
    adt_dptx_phy_t8152 = false;
    assert(display_configure_second("max") == -1);
    adt_dptx_phy_t8152 = true;
    /* Non-T8152 chip refuses cleanly. */
    chip_id = T8103;
    assert(display_configure_second("max") == -1);
    chip_id = T8152;
    assert(!allocations && !dcps_started && !fb_reinits && !display_other.video.base);

    /* Any T8152 board_id whose ADT advertises the external HDMI route works. */
    board_id = 0x99;
    assert(display_configure_second("max") == 1);
    assert(allocations == 1 && display_second_video.width == 1920);
    /* It is not waited for; a first display is, also after it. */
    assert(!hpd_needed);
    t8152_config = &display_config_j873_hdmi;
    assert(display_configure("1280x720@60") == 1 && hpd_needed);
}

static void t8152_failed_start_state(void)
{
    boot(T8152);
    /* dcp_init() failed and left the internal DCP quiesced. */
    fail_dcp_init = has_dcp_init_left_quiesced = true;
    assert(display_configure("1280x720@60") < 0);
    assert(display_dcp_handoff_state() == 0);
    /* A failure that left it running reports it running. */
    has_dcp_init_left_quiesced = false;
    dcp_init_leaves_running = true;
    assert(display_configure("1280x720@60") < 0);
    assert(display_dcp_handoff_state() == 1);
    assert(!dcps_started && !allocations);
}

static void t8152_dcpext0_state(void)
{
    /* HDMI in place of a failed USB-C display runs on DCPEXT0 as the first display. */
    boot(T8152);
    assert(display_dcpext0_handoff_state() == -1);
    t8152_config = &display_config_j873_hdmi_ext;
    /* No sink: DCPEXT0 runs all the same, and the internal DCP was not started. */
    hpd_pin = 0;
    assert(display_configure("1280x720@60") == 0);
    assert(display_dcpext0_handoff_state() == 1 && display_dcp_handoff_state() == -1);

    /* HDMI as the second display, also one that fails. */
    display_dcp_state = display_dcpext0_state = -1;
    dcp = NULL;
    iboot = NULL;
    t8152_config = &display_config_m1;
    assert(display_configure_second("max") <= 0);
    assert(display_dcpext0_handoff_state() == 1 && display_dcp_handoff_state() == -1);
}

/* The mode chosen from @list for a display= value. */
static void picks(dcp_timing_mode_t *list, int cnt, const char *config, u32 w, u32 h, u32 hz)
{
    dcp_timing_mode_t want, best;
    assert(display_parse_mode(config, &want, NULL));
    display_choose_timing_mode(list, cnt, &best, &want);
    assert(best.width == w && best.height == h && best.fps == hz << 16);
}

static void size_without_rate(void)
{
#define MODE(w, h, hz) {.valid = 1, .width = w, .height = h, .fps = (hz) << 16}
    /* A 4K television. */
    dcp_timing_mode_t tv[] = {
        MODE(640, 480, 60),   MODE(1280, 720, 50),  MODE(1280, 720, 60),  MODE(1920, 1080, 24),
        MODE(1920, 1080, 50), MODE(1920, 1080, 60), MODE(1920, 1080, 120), MODE(3840, 2160, 24),
        MODE(3840, 2160, 25), MODE(3840, 2160, 30), MODE(3840, 2160, 50), MODE(3840, 2160, 60),
    };
#undef MODE
    picks(tv, 12, "3840x2160", 3840, 2160, 60);
    picks(tv, 12, "1920x1080", 1920, 1080, 60);
    /* A zero or unreadable rate is no rate. */
    picks(tv, 12, "3840x2160@0", 3840, 2160, 60);
    picks(tv, 12, "3840x2160@auto", 3840, 2160, 60);
    /* A given rate still decides. */
    picks(tv, 12, "3840x2160@24", 3840, 2160, 24);
    picks(tv, 12, "1920x1080@120", 1920, 1080, 120);
    /* A size the display does not offer gets the usual boot console mode. */
    picks(tv, 12, "2560x1440", 1920, 1080, 60);
    /* The display's own modes come before those a converter added. */
    tv[10].pad[0] = tv[11].pad[0] = 0x40;
    picks(tv, 12, "3840x2160", 3840, 2160, 30);
}

static void missing_size_with_rate(void)
{
    /* Only the converter lists 60 Hz. A request for a missing size must
     * not select that mode just because its rate matches. */
    dcp_timing_mode_t list[] = {
        {.valid = 1, .width = 1920, .height = 1080, .fps = 60 << 16, .pad = {0x40}},
        {.valid = 1, .width = 1920, .height = 1080, .fps = 50 << 16},
        {.valid = 1, .width = 1920, .height = 1080, .fps = 24 << 16},
    };
    picks(list, 3, "3840x2160@60", 1920, 1080, 50);
    picks(list, 3, "3840x2160@25", 1920, 1080, 24);
    /* An explicit request for the listed size and rate still wins. */
    picks(list, 3, "1920x1080@60", 1920, 1080, 60);
}

/* The lists can change between the status query and the modeset. */
static void changed_mode_count(int timings, int colors)
{
    boot(T8152);
    t8152_config = &display_config_j873_hdmi;
    struct boot_video before = cur_boot_args.video;
    hpd_timings = timings;
    hpd_colors = colors;
    assert(display_configure(NULL) < 0);
    assert(hpd_queries == 1 && !set_mode_calls && !scanout && !allocations);
    assert(!memcmp(&before, &cur_boot_args.video, sizeof(before)));

    /* A later attempt with stable lists succeeds on the same controller. */
    hpd_timings = hpd_colors = 0;
    assert(display_configure(NULL) == 1);
    assert(dcps_started == 1 && hpd_queries == 2 && set_mode_calls == 1);
    assert_scanout_owned(1);
}
static void timing_list_grew(void) { changed_mode_count(1, 1); }
static void color_list_shrank(void) { changed_mode_count(2, 2); }

/* T8103 has live HDMI. USB-C must use its framebuffer unchanged. */
static void mirror_hdmi(bool match, bool fits)
{
    chip_id = T8103;
    display_is_external = true;
    vram_size = GROWN(1920, 1080) - (fits ? 0 : SZ_16K);
    vram_pa = top_of_memory_alloc(vram_size);
    allocations = 0;
    cur_boot_args.video = (struct boot_video){
        .base = vram_pa, .stride = 1920 * 4, .width = 1920, .height = 1080, .depth = 30};
    struct boot_video before = cur_boot_args.video;
    mode(0, 1280, 720);
    mode(1, 1920, 1080);
    nmodes = match ? 2 : 1;

    /* As in display_init_t8103_dp(true), request the active HDMI resolution. */
    t8152_config = &display_config_t8103_dcpext[0];
    display_mirroring_vram = true;
    int ret = display_configure("1920x1080");
    assert(hpd_queries == 1 && !allocations && !fb_reinits);
    assert(!memcmp(&before, &cur_boot_args.video, sizeof(before)));
    if (match && fits) {
        assert(ret == 1 && set_mode_calls == 1 && !shutdowns);
        assert_scanout_owned(1);
    } else {
        assert(ret < 0 && !set_mode_calls && !scanout);
    }
}
static void mirror_missing_size(void) { mirror_hdmi(false, true); }
static void mirror_too_small(void) { mirror_hdmi(true, false); }
static void mirror_matches(void) { mirror_hdmi(true, true); }

static void t8152_hpd_pin_decides(void)
{
    /* An unreadable pin keeps the asserted report and the status wait. */
    boot(T8152);
    t8152_config = &display_config_j873_hdmi;
    assert(display_configure("1280x720@60") == 1);
    assert(hpd_pokes == 1 && hpd_reported && hpd_queries == 1);
}

static void t8152_hpd_low_skips_status_wait(void)
{
    /* No sink drives HPD: the firmware is told so and never asked for a display. */
    boot(T8152);
    t8152_config = &display_config_j873_hdmi;
    hpd_pin = 0;
    assert(display_configure("1280x720@60") == 0);
    assert(hpd_pokes == 1 && !hpd_reported && !hpd_queries);
    assert(!allocations && !scanout && !fb_reinits);
    /* A sink that drives it gets the normal modeset. */
    hpd_pin = 1;
    assert(display_configure("1280x720@60") == 1);
    assert(hpd_pokes == 2 && hpd_reported && hpd_queries == 1);
}

/* The modes of a 4K TV: 1920x1080 is there only as one that the converter adds. */
static void tv_modes(void)
{
    nmodes = 3;
    mode(0, 1920, 1080);
    modes[0].pad[0] = 0x40;
    mode(1, 640, 480);
    mode(2, 3840, 2160);
}

static void t8152_hdmi_alone_takes_the_largest_mode(void)
{
    boot(T8152);
    tv_modes();
    assert(display_init_t8152_hdmi(&display_config_j873_hdmi) == 1);
    assert(cur_boot_args.video.width == 3840 && cur_boot_args.video.height == 2160);
    assert(!shutdowns && dcps_started == 1);
}

static void t8152_hdmi_alone_falls_back(void)
{
    /* Both SET_MODE attempts fail: the default choice on the same DCP. */
    boot(T8152);
    tv_modes();
    set_mode_failures = 2;
    assert(display_init_t8152_hdmi(&display_config_j873_hdmi) == 1);
    assert(cur_boot_args.video.width == 640 && !shutdowns && dcps_started == 1);
}

static void t8152_hdmi_alone_no_dcp(void)
{
    /* A DCP that does not start is not started again. */
    boot(T8152);
    fail_dcp_init = true;
    assert(display_init_t8152_hdmi(&display_config_j873_hdmi) < 0);
    assert(!dcps_started && !dcp && t8152_config == &display_config_m1);
}

static void usbc_sink_wait(void)
{
    /* The wait for a USB-C display ends with its modes, not after a fixed time. */
    boot(T8152);
    iboot = &iboots[0];
    queries_needed = 3;
    u64 start = current_tick;
    assert(display_wait_sink() && hpd_queries == 3);
    assert(current_tick - start == 300000);
    /* Without a sink it gives up after 8 s, and with a dead mailbox at once. */
    queries_needed = 1000;
    start = current_tick;
    assert(!display_wait_sink() && current_tick - start == 8000000);
    queries_needed = hpd_queries = 0;
    dcp_work_fails = true;
    assert(!display_wait_sink() && !hpd_queries);
}

#ifdef ESP_STAGE2
static void t8152_hdmi_converter_is_serviced(void)
{
    /* The converter gets no FRL link without the firmware's help: it is serviced every 100 ms
     * until the modes are there, and no longer. */
    boot(T8152);
    t8152_config = &display_config_j873_hdmi;
    irqs_needed = 3;
    assert(display_configure("1280x720@60") == 1);
    assert(sink_irqs == 3 && hpd_queries == 3 * 5 + 1);
}

static void no_converter_is_left_alone(void)
{
    /* A route without the converter, as USB-C has it. */
    boot(T8152);
    irqs_needed = 1;
    assert(display_configure("1280x720@60") == 0);
    assert(!sink_irqs && hpd_queries == DISPLAY_STATUS_RETRIES(display_is_dptx));
    /* The converter of another chip */
    boot(T8103);
    t8152_config = &display_config_j873_hdmi;
    assert(display_configure("1280x720@60") == 0);
    assert(!sink_irqs);
}
#endif

static const struct { const char *name; void (*run)(void); } cases[] = {
    {"t8152-growth-remaps", t8152_growth_remaps},
    {"t8152-no-room-on-disp", t8152_no_room_on_disp},
    {"t8152-no-room-on-dcp", t8152_no_room_on_dcp},
    {"other-chip-no-room", other_chip_no_room},
    {"other-chip-growth-remaps", other_chip_growth_remaps},
    {"second-display-failure-restores-first", second_display_failure_restores_first},
    {"second-display-identity", second_display_identity},
    {"t8152-failed-start-state", t8152_failed_start_state},
    {"t8152-dcpext0-state", t8152_dcpext0_state},
    {"timing-list-grew", timing_list_grew},
    {"color-list-shrank", color_list_shrank},
    {"mirror-missing-size", mirror_missing_size},
    {"mirror-too-small", mirror_too_small},
    {"mirror-matches", mirror_matches},
    {"t8152-hpd-pin-decides", t8152_hpd_pin_decides},
    {"t8152-hpd-low-skips-status-wait", t8152_hpd_low_skips_status_wait},
    {"usbc-sink-wait", usbc_sink_wait},
    {"t8152-hdmi-alone-takes-the-largest-mode", t8152_hdmi_alone_takes_the_largest_mode},
    {"t8152-hdmi-alone-falls-back", t8152_hdmi_alone_falls_back},
    {"t8152-hdmi-alone-no-dcp", t8152_hdmi_alone_no_dcp},
    {"size-without-rate", size_without_rate},
    {"missing-size-with-rate", missing_size_with_rate},
#ifdef ESP_STAGE2
    {"t8152-hdmi-converter-is-serviced", t8152_hdmi_converter_is_serviced},
    {"no-converter-is-left-alone", no_converter_is_left_alone},
#endif
};

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (!strcmp(argv[1], "--list")) {
        for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
            printf("%s\n", cases[i].name);
        return 0;
    }
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        if (strcmp(argv[1], cases[i].name))
            continue;
        cases[i].run();
        printf("PASS %s\n", cases[i].name);
        return 0;
    }
    fprintf(stderr, "unknown case %s\n", argv[1]);
    return 2;
}
'''

CASES_LIST = ("t8152-growth-remaps", "t8152-no-room-on-disp", "t8152-no-room-on-dcp",
              "other-chip-no-room", "other-chip-growth-remaps",
              "second-display-failure-restores-first", "second-display-identity",
              "t8152-failed-start-state", "t8152-dcpext0-state",
              "timing-list-grew", "color-list-shrank",
              "mirror-missing-size", "mirror-too-small", "mirror-matches", "t8152-hpd-pin-decides",
              "t8152-hpd-low-skips-status-wait", "usbc-sink-wait",
              "t8152-hdmi-alone-takes-the-largest-mode", "t8152-hdmi-alone-falls-back",
              "t8152-hdmi-alone-no-dcp", "size-without-rate", "missing-size-with-rate")
# Only Stage 2 keeps the firmware serviced during the status wait.
STAGE2_CASES = CASES_LIST + ("t8152-hdmi-converter-is-serviced", "no-converter-is-left-alone")


def build(tmp_path_factory, flags, cases):
    work = tmp_path_factory.mktemp("t8152-display-fb")
    code = work / "unit.c"
    code.write_text(unit())
    program = work / "unit"
    result = subprocess.run([os.environ.get("CC", "cc"), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra",
                             "-Werror", "-Wno-unused-function", "-fsanitize=address,undefined",
                             "-fno-sanitize-recover=undefined", *flags, str(code), "-o", str(program)],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr[-6000:]
    listed = subprocess.run([str(program), "--list"], capture_output=True, text=True, check=True)
    assert tuple(listed.stdout.split()) == cases
    return program


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
    return build(tmp_path_factory, (), CASES_LIST)


@pytest.fixture(scope="module")
def stage2(tmp_path_factory):
    return build(tmp_path_factory, ("-DESP_STAGE2",), STAGE2_CASES)


@pytest.mark.parametrize("case", CASES_LIST)
def test_case(binary, case):
    run(binary, case)


@pytest.mark.parametrize("case", STAGE2_CASES)
def test_stage2_case(stage2, case):
    run(stage2, case)


def run(binary, case):
    result = subprocess.run([str(binary), case], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0 and ("PASS " + case) in result.stdout, \
        result.stdout[-3000:] + result.stderr[-3000:]
