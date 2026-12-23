# SPDX-License-Identifier: MIT
"""Host integration tests for the ATC tunables of the T6040 and T6041 Macs.

Failure model:
- The PHY lists hold PLL trims of one chip. A device tree that carries a copy (J616s, J773s, J575c)
  holds another Mac's, so the ADT's lists replace it, on every port.
- Linux takes a complete set for a PHY that can run USB3 and then waits for the PHY's mailbox. The
  early trees of the M4 Max Macs have only some of the lists, and that mailbox disabled. So a PHY
  that has lists in the tree gets those from the ADT and no others.
- Port 3 is the laptops' HDMI PHY, with nine lists and no controller, or a USB port with the same
  eleven as the others: the J773s's front ports, behind a hub, and the J575c's fourth USB-C port.
  The PHY's pipehandler window tells them apart.
- If the ADT lacks a list that the PHY needs, or has it malformed, none of its lists is used: the
  PHY keeps the tree's lists and its status. A PHY without lists in the tree is disabled then; for
  HDMI, and only then, kboot_hdmi_tuning_failed() says so, until the next tree.
- The log says for each PHY where its lists came from. That is how an owner can tell.
- A PHY without lists in the tree is enabled with the ADT's. The HDMI PHY never is: its power
  belongs to the kernel's display gate.
- The controller lists hold no trims, and the trees add an entry to them that the ADT lacks. They
  are written for a PHY without lists in the tree only.
- The USB2 default and device lists are a pair, or neither is there. Without a valid pair in the ADT
  the port still gets the others and works as a host.
- Synthetic tunable values only; any MMIO read/write aborts the test.
"""

from pathlib import Path
import re
import shutil
import subprocess
import sys

import pytest
from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
LIBFDT = [
    "fdt.c",
    "fdt_ro.c",
    "fdt_rw.c",
    "fdt_wip.c",
    "fdt_sw.c",
    "fdt_empty_tree.c",
    "fdt_strerror.c",
    "fdt_addresses.c",
]

HARNESS = r'''
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "kboot_atc.h"
#include "soc.h"
#include "types.h"
#include "utils.h"

#include "libfdt/libfdt.h"

void *adt = (void *)1;
u32 chip_id;
u32 board_id;

/* kboot_atc.c's T6050 ATC0 policy asks whether this is a debug boot: never here. */
bool aura_debug_enabled(void)
{
    return false;
}

bool aura_console_enabled(void)
{
    return false;
}

void host_mmio(u64 addr)
{
    fprintf(stderr, "unexpected MMIO access at 0x%llx\n", (unsigned long long)addr);
    abort();
}

static char log_text[16384]; /* since the last build_dt() */
static size_t log_len;

int debug_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int r = vsnprintf(log_text + log_len, sizeof(log_text) - log_len, fmt, ap);
    va_end(ap);
    assert(r >= 0 && log_len + r < sizeof(log_text));
    fputs(log_text + log_len, stdout);
    log_len += r;
    return r;
}

/* ---- synthetic ADT ---- */

static const char *adt_root_compat;
static bool port3_usb; /* port 3 is a USB port (J773s, J575c), not HDMI */
static int fault_port = -1;
static bool no_node; /* fault_port has no ADT nodes */
static const char *omit_prop;
static const char *replace_prop;
static const void *replace_data;
static u32 replace_len;

/* Valid synthetic (offset | 32-bit width, mask, value) records */
static const u32 rec_phy[] = {0x20000004, 0x000000ff, 0x00000011};
static const u32 rec_usb2_host[] = {0x20000010, 0x000000ff, 0x000000aa};
static const u32 rec_usb2_dflt[] = {0x20000014, 0x000000ff, 0x00000055};
static const u32 rec_usb2_dev[] = {0x20000018, 0x000000ff, 0x000000cc};
static const u32 rec_drd[] = {0x20000010, 0x0000000f, 0x00000005};

/* Invalid synthetic records for bank0 (size 0x4000); the last one is outside of every window */
static const u32 bad_unaligned[] = {0x20000002, 0x1, 0x1};
static const u32 bad_outside[] = {0x20004000, 0x1, 0x1};
static const u32 bad_width[] = {0x10000008, 0x1, 0x1};
static const u32 bad_far[] = {0x20fffffc, 0x1, 0x1};

/*
 * Synthetic ADT node IDs:
 *   0: root
 *   10..13: /arm-io/atc-phy0..3
 *   20..23: /arm-io/usb-drd0..3, the last one only with a USB port 3
 */
int adt_path_offset(const void *tree, const char *path)
{
    (void)tree;
    if (!strcmp(path, "/"))
        return 0;
    for (int i = 0; i < 4; i++) {
        char buf[32];
        if (no_node && i == fault_port)
            continue;
        snprintf(buf, sizeof(buf), "/arm-io/atc-phy%d", i);
        if (!strcmp(path, buf))
            return 10 + i;
        snprintf(buf, sizeof(buf), "/arm-io/usb-drd%d", i);
        if (!strcmp(path, buf) && (i < 3 || port3_usb))
            return 20 + i;
    }
    return -1;
}

int adt_path_offset_trace(const void *tree, const char *path, int *offsets)
{
    int off = adt_path_offset(tree, path);
    if (off >= 0 && offsets) {
        offsets[0] = off;
        offsets[1] = 0;
    }
    return off;
}

bool adt_is_compatible(const void *tree, int nodeoffset, const char *compat)
{
    (void)tree;
    return nodeoffset == 0 && adt_root_compat && !strcmp(adt_root_compat, compat);
}

bool adt_is_compatible_at(const void *tree, int nodeoffset, const char *compat, size_t index)
{
    (void)tree;
    (void)nodeoffset;
    (void)compat;
    (void)index;
    return false;
}

/* The first window of atc-phyN is the USB2 PHY's bank0. */
int adt_get_reg(const void *tree, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)tree;
    if (path[0] < 10 || path[0] > 13 || strcmp(prop, "reg") || idx)
        return -1;
    *addr = 0x382a90000ULL + 0x8000000ULL * (path[0] - 10);
    *size = 0x4000;
    return 0;
}

const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    (void)tree;
    int port = node >= 20 ? node - 20 : node >= 10 ? node - 10 : -1;
    if (port < 0)
        return NULL;
    if (port == fault_port) {
        if (omit_prop && !strcmp(omit_prop, name))
            return NULL;
        if (replace_prop && !strcmp(replace_prop, name)) {
            if (len)
                *len = replace_len;
            return replace_data;
        }
    }

    const void *p = NULL;
    u32 n = 0;
    if (node >= 10 && node <= 13) {
        if (!strcmp(name, "tunable_USB2PHY_HOST")) {
            p = rec_usb2_host;
            n = sizeof(rec_usb2_host);
        } else if (!strcmp(name, "tunable_USB2PHY_DFLT")) {
            p = rec_usb2_dflt;
            n = sizeof(rec_usb2_dflt);
        } else if (!strcmp(name, "tunable_USB2PHY_DEV")) {
            p = rec_usb2_dev;
            n = sizeof(rec_usb2_dev);
        } else if (!strncmp(name, "tunable_", 8)) {
            p = rec_phy;
            n = sizeof(rec_phy);
        }
    } else if (node >= 20 && node <= 23) {
        if (!strncmp(name, "tunable_", 8)) {
            p = rec_drd;
            n = sizeof(rec_drd);
        }
    }
    if (p && len)
        *len = n;
    return p;
}

/* ---- synthetic FDT matching t604x.dtsi + t604x-extdisp.dtsi ---- */

static const char *const phys[4] = {"phy@382a90000", "phy@38aa90000", "phy@392a90000",
                                    "phy@39aa90000"};
static const char *const usbs[4] = {"usb@382280000", "usb@38a280000", "usb@392280000",
                                    "usb@39a280000"};
static const u64 phy_bases[4] = {0x382a90000ULL, 0x38aa90000ULL, 0x392a90000ULL, 0x39aa90000ULL};
static const u64 usb_bases[4] = {0x382280000ULL, 0x38a280000ULL, 0x392280000ULL, 0x39a280000ULL};
/* The lists a PHY and its controller carry; the first nine are the HDMI PHY's. */
static const char *const phy_lists[] = {
    "apple,tunable-axi2af",      "apple,tunable-fabric",      "apple,tunable-common-cfg",
    "apple,tunable-axi2af-lioa", "apple,tunable-lane0",       "apple,tunable-lane1",
    "apple,tunable-aus40cmn-shm", "apple,tunable-auspll",     "apple,tunable-cio4pll",
    "apple,tunable-usb2-host",   "apple,tunable-pipehandler"};
static const char *const usb_lists[] = {"apple,tunable-gbl-default", "apple,tunable-gbl-host",
                                        "apple,tunable-dbg", "apple,tunable-cfg-host",
                                        "apple,tunable-link"};
/* Sets of them, one bit per list */
enum { USB_PHY = 0x7ff, HDMI_PHY = 0x1ff, USB2_HOST = 0x200, CONTROLLER = 0x1f };

static void add_reg_pair(void *dt, int node, u64 base, u64 size)
{
    assert(!fdt_appendprop_u64(dt, node, "reg", base));
    assert(!fdt_appendprop_u64(dt, node, "reg", size));
}

static void build_dt(void *dt, size_t cap, const char *board_compat)
{
    static const char phy_reg_names[] =
        "bank0\0core\0axi2af\0axi2af-lioa\0fabric\0common-cfg\0pipehandler";
    static const char usb_reg_names[] = "dwc3-core\0dwc3-apple\0drd-cfg";

    log_len = 0;
    log_text[0] = 0;
    assert(!fdt_create_empty_tree(dt, (int)cap));
    assert(!fdt_setprop_string(dt, 0, "compatible", board_compat));
    assert(!fdt_setprop_u32(dt, 0, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, 0, "#size-cells", 2));

    for (int i = 0; i < 4; i++) {
        bool usb = i < 3 || port3_usb;
        int phy = fdt_add_subnode(dt, 0, phys[i]);
        assert(phy >= 0);
        assert(!fdt_setprop_string(dt, phy, "compatible", "apple,t6040-atcphy"));
        /* A USB port 3 has no status, as in the J773s's tree. */
        if (i < 3 || !port3_usb)
            assert(!fdt_setprop_string(dt, phy, "status", "disabled"));
        assert(!fdt_setprop(dt, phy, "reg-names", phy_reg_names,
                            sizeof(phy_reg_names) - (usb ? 0 : sizeof("pipehandler"))));
        add_reg_pair(dt, phy, phy_bases[i], 0x4000);             /* bank0 */
        add_reg_pair(dt, phy, phy_bases[i] + 0x570000, 0x30000); /* core */
        add_reg_pair(dt, phy, phy_bases[i] - 0x2a90000, 0x8000); /* axi2af */
        add_reg_pair(dt, phy, phy_bases[i] - 0x2a70000, 0x4000); /* axi2af-lioa */
        add_reg_pair(dt, phy, phy_bases[i] + 0x7b4000, 0x4000);  /* fabric */
        add_reg_pair(dt, phy, phy_bases[i] + 0x7c0000, 0x4000);  /* common-cfg */
        if (usb)
            add_reg_pair(dt, phy, phy_bases[i] - 0xc000, 0x4000); /* pipehandler */
    }

    for (int i = 0; i < (port3_usb ? 4 : 3); i++) {
        int usb = fdt_add_subnode(dt, 0, usbs[i]);
        assert(usb >= 0);
        assert(!fdt_setprop_string(dt, usb, "compatible", "apple,t6040-dwc3"));
        if (i < 3)
            assert(!fdt_setprop_string(dt, usb, "status", "disabled"));
        assert(!fdt_setprop(dt, usb, "reg-names", usb_reg_names, sizeof(usb_reg_names)));
        add_reg_pair(dt, usb, usb_bases[i], 0xcd00);           /* dwc3-core */
        add_reg_pair(dt, usb, usb_bases[i] + 0xcd00, 0x3200);  /* dwc3-apple */
        add_reg_pair(dt, usb, usb_bases[i] - 0x80000, 0x4000); /* drd-cfg */
    }
}

static int phy_off(const void *dt, int port)
{
    char path[32];
    snprintf(path, sizeof(path), "/%s", phys[port]);
    int off = fdt_path_offset(dt, path);
    assert(off >= 0);
    return off;
}

static int usb_off(const void *dt, int port)
{
    char path[32];
    snprintf(path, sizeof(path), "/%s", usbs[port]);
    int off = fdt_path_offset(dt, path);
    assert(off >= 0);
    return off;
}

/* @want NULL: no status property */
static void expect_status(const void *dt, int node, const char *want)
{
    const char *s = fdt_getprop(dt, node, "status", NULL);
    assert(want ? s && !strcmp(s, want) : !s);
}

static void expect_triple(const void *dt, int node, const char *prop, u32 off, u32 mask, u32 val)
{
    int len = 0;
    const fdt32_t *v = fdt_getprop(dt, node, prop, &len);
    assert(v && len == 12);
    assert(fdt32_ld(v) == off && fdt32_ld(v + 1) == mask && fdt32_ld(v + 2) == val);
}

static void expect_usb2_pair(const void *dt, int port, bool present)
{
    int phy = phy_off(dt, port);
    if (present) {
        expect_triple(dt, phy, "apple,tunable-usb2-default", 0x14, 0xff, 0x55);
        expect_triple(dt, phy, "apple,tunable-usb2-device", 0x18, 0xff, 0xcc);
    } else {
        assert(!fdt_getprop(dt, phy, "apple,tunable-usb2-default", NULL));
        assert(!fdt_getprop(dt, phy, "apple,tunable-usb2-device", NULL));
    }
}

/* The PHY has the lists of @set from the ADT and no others. */
static void expect_adt_lists(const void *dt, int port, u32 set)
{
    static const u32 want[][3] = {
        {0x4, 0xff, 0x11},    {0x4, 0xff, 0x11},    {0x4, 0xff, 0x11},    {0x4, 0xff, 0x11},
        {0xd004, 0xff, 0x11}, {0x1d004, 0xff, 0x11}, {0xa04, 0xff, 0x11}, {0x3204, 0xff, 0x11},
        {0x3a04, 0xff, 0x11}, {0x10, 0xff, 0xaa},   {0x10, 0xf, 0x5},
    };
    int phy = phy_off(dt, port);
    for (size_t i = 0; i < ARRAY_SIZE(want); i++)
        if (set >> i & 1)
            expect_triple(dt, phy, phy_lists[i], want[i][0], want[i][1], want[i][2]);
        else
            assert(!fdt_getprop(dt, phy, phy_lists[i], NULL));
}

/* The PHY has its complete set of lists from the ADT. */
static void expect_adt_phy(const void *dt, int port)
{
    expect_adt_lists(dt, port, port < 3 || port3_usb ? USB_PHY : HDMI_PHY);
}

/* What the log says about the PHY's lists */
static void expect_log(int port, const char *from)
{
    char line[64];
    snprintf(line, sizeof(line), "FDT: ATC%d tuning %s\n", port, from);
    const char *at = strstr(log_text, line);
    assert(at);
    snprintf(line, sizeof(line), "FDT: ATC%d tuning ", port);
    assert(strstr(log_text, line) == at && !strstr(at + 1, line));
}

static void expect_adt_controller(const void *dt, int port)
{
    for (size_t i = 0; i < ARRAY_SIZE(usb_lists); i++)
        expect_triple(dt, usb_off(dt, port), usb_lists[i], 0x10, 0xf, 0x5);
}

static void expect_port_enabled_with_required(const void *dt, int port)
{
    expect_status(dt, phy_off(dt, port), "okay");
    expect_status(dt, usb_off(dt, port), "okay");
    expect_adt_phy(dt, port);
    expect_adt_controller(dt, port);
}

/* The lists of @set as add_own() writes them, or none of them */
static void expect_own(const void *dt, int node, const char *const *lists, u32 set, bool own)
{
    for (size_t i = 0; set >> i; i++) {
        int len = 0;
        const fdt32_t *v = fdt_getprop(dt, node, lists[i], &len);
        if (set >> i & 1)
            assert(own ? v && len == 4 && fdt32_ld(v) == 0xdead0000 + i : !v);
    }
}

static void add_own(void *dt, int node, const char *const *lists, u32 set)
{
    for (size_t i = 0; set >> i; i++)
        if (set >> i & 1)
            assert(!fdt_setprop_u32(dt, node, lists[i], 0xdead0000 + i));
}

/* A tree that carries every list of every port, as the J616s's, J773s's and J575c's do. */
static void add_all_own(void *dt)
{
    for (int p = 0; p < 4; p++) {
        bool usb = p < 3 || port3_usb;
        add_own(dt, phy_off(dt, p), phy_lists, usb ? USB_PHY : HDMI_PHY);
        if (usb)
            add_own(dt, usb_off(dt, p), usb_lists, CONTROLLER);
    }
}

static const struct mac {
    u32 chip, board;
    const char *adt, *dt;
    bool port3_usb;
} macs[] = {
    {T6040, 4, "J614sAP", "apple,j614s", false}, {T6040, 6, "J616sAP", "apple,j616s", false},
    {T6040, 2, "J773sAP", "apple,j773s", true},  {T6041, 4, "J614cAP", "apple,j614c", false},
    {T6041, 6, "J616cAP", "apple,j616c", false}, {T6041, 2, "J575cAP", "apple,j575c", true},
};

static void set_mac(const struct mac *m)
{
    chip_id = m->chip;
    board_id = m->board;
    adt_root_compat = m->adt;
    port3_usb = m->port3_usb;
}

static void reset_faults(void)
{
    fault_port = -1;
    no_node = false;
    omit_prop = NULL;
    replace_prop = NULL;
    replace_data = NULL;
    replace_len = 0;
}

static void run_case(const char *name)
{
    static u8 dt[65536];
    reset_faults();

    if (!strcmp(name, "own-lists-win")) {
        /* Whatever the Mac, and whatever port 3 is: this Mac's lists replace the tree's copy. */
        for (size_t m = 0; m < ARRAY_SIZE(macs); m++) {
            set_mac(&macs[m]);
            build_dt(dt, sizeof(dt), macs[m].dt);
            add_all_own(dt);
            assert(!kboot_setup_atc(dt));
            for (int p = 0; p < 4; p++) {
                const char *status = p == 3 && port3_usb ? NULL : "disabled";
                expect_adt_phy(dt, p);
                expect_log(p, "from the ADT");
                expect_status(dt, phy_off(dt, p), status);
                expect_usb2_pair(dt, p, p < 3);
                if (p < 3 || port3_usb) {
                    expect_own(dt, usb_off(dt, p), usb_lists, CONTROLLER, true);
                    expect_status(dt, usb_off(dt, p), status);
                }
            }
            assert(!kboot_hdmi_tuning_failed());
        }
        return;
    }

    if (!strcmp(name, "untuned-tree-from-adt")) {
        /* No lists in the tree: the ports get all of them and run. HDMI stays off. */
        for (size_t m = 0; m < ARRAY_SIZE(macs); m++) {
            set_mac(&macs[m]);
            build_dt(dt, sizeof(dt), macs[m].dt);
            assert(!kboot_setup_atc(dt));
            for (int p = 0; p < (port3_usb ? 4 : 3); p++) {
                expect_port_enabled_with_required(dt, p);
                expect_usb2_pair(dt, p, p < 3);
            }
            if (!port3_usb) {
                expect_adt_phy(dt, 3);
                expect_status(dt, phy_off(dt, 3), "disabled");
            }
            assert(!kboot_hdmi_tuning_failed());
        }
        return;
    }

    if (!strcmp(name, "incomplete-adt-keeps-tree") || !strcmp(name, "incomplete-adt-disables")) {
        /* One list missing or malformed, or no node: nothing of the ADT's is used for the PHY. */
        static const struct {
            const char *list;
            const u32 *data;
            u32 len;
        } faults[] = {
            {"tunable_ATC0AXI2AF"},
            {"tunable_CIO4PLL_CORE"},
            {"tunable_CIO4PLL_CORE", bad_far, sizeof(bad_far)},
            {"tunable_CIO4PLL_CORE", bad_width, sizeof(bad_width)},
            {"tunable_CIO4PLL_CORE", bad_unaligned, sizeof(bad_unaligned)},
            {"tunable_CIO4PLL_CORE", rec_phy, sizeof(rec_phy) - 1},
            {"tunable_CIO4PLL_CORE", rec_phy, 0},
            {NULL},
            {"tunable_PIPE_HANDLER_DEFAULT"}, /* USB PHYs only, as the last one */
            {"tunable_PIPE_HANDLER_DEFAULT", bad_far, sizeof(bad_far)},
        };
        bool own = !strcmp(name, "incomplete-adt-keeps-tree");
        for (size_t m = 0; m < ARRAY_SIZE(macs); m++)
            for (int bad = 0; bad < 4; bad++)
                for (size_t f = 0; f < ARRAY_SIZE(faults); f++) {
                    set_mac(&macs[m]);
                    bool usb = bad < 3 || port3_usb;
                    if (f >= 8 && !usb)
                        continue;
                    reset_faults();
                    fault_port = bad;
                    no_node = !faults[f].list;
                    if (faults[f].data) {
                        replace_prop = faults[f].list;
                        replace_data = faults[f].data;
                        replace_len = faults[f].len;
                    } else {
                        omit_prop = faults[f].list;
                    }
                    build_dt(dt, sizeof(dt), macs[m].dt);
                    if (own)
                        add_all_own(dt);
                    assert(!kboot_setup_atc(dt));
                    for (int p = 0; p < 4; p++)
                        if (p != bad) {
                            expect_adt_phy(dt, p);
                            expect_log(p, "from the ADT");
                        }
                    expect_log(bad, own ? "from the device tree" : "unavailable");
                    const char *status = own && bad == 3 && usb ? NULL : "disabled";
                    expect_own(dt, phy_off(dt, bad), phy_lists, usb ? USB_PHY : HDMI_PHY, own);
                    expect_status(dt, phy_off(dt, bad), status);
                    if (usb) {
                        expect_own(dt, usb_off(dt, bad), usb_lists, CONTROLLER, own);
                        expect_status(dt, usb_off(dt, bad), status);
                    }
                    assert(kboot_hdmi_tuning_failed() == (!own && !usb));
                }
        return;
    }

    if (!strcmp(name, "partly-tuned-tree")) {
        /*
         * The trees that have some of the lists. In the early ones the USB PHYs' mailboxes are
         * disabled: with a complete set Linux would wait for them, and the ports would not even
         * do USB2. (The J575c's have no port 3 yet, here it has all lists.)
         */
        static const struct {
            const struct mac *mac;
            u32 phy[4], controller; /* the lists in the tree, the latter on ports with some */
        } trees[] = {
            {&macs[5], {USB2_HOST, USB2_HOST, USB2_HOST, USB_PHY}, 0xa}, /* until linux#1546 */
            {&macs[4], {0, 0x3ff, USB2_HOST, HDMI_PHY}, 0xa},            /* until linux#1476 */
            {&macs[3], {0, 0x3ff, USB2_HOST, HDMI_PHY}, 0xa},            /* until linux#1476 */
            {&macs[0], {0, 0, 0, 0x3f}, 0},                              /* with linux#7680 */
        };
        /* The second time the ADT lacks a list that no port with a part of them has in the tree. */
        for (size_t t = 0; t < 2 * ARRAY_SIZE(trees); t++) {
            const u32 *have = trees[t / 2].phy, ctl = trees[t / 2].controller;
            set_mac(trees[t / 2].mac);
            for (int bad = 0; bad < (t % 2 ? 4 : 1); bad++) {
                u32 full = bad < 3 || port3_usb ? USB_PHY : HDMI_PHY;
                if (t % 2 && (!have[bad] || have[bad] == full))
                    continue;
                reset_faults();
                if (t % 2) {
                    fault_port = bad;
                    omit_prop = bad == 3 ? "tunable_CIO4PLL_CORE" : "tunable_PIPE_HANDLER_DEFAULT";
                }
                build_dt(dt, sizeof(dt), trees[t / 2].mac->dt);
                for (int p = 0; p < 4; p++) {
                    add_own(dt, phy_off(dt, p), phy_lists, have[p]);
                    if (!have[p] || (p == 3 && !port3_usb))
                        continue;
                    add_own(dt, usb_off(dt, p), usb_lists, ctl);
                    assert(!fdt_setprop_string(dt, phy_off(dt, p), "status", "okay"));
                    assert(!fdt_setprop_string(dt, usb_off(dt, p), "status", "okay"));
                }
                assert(!kboot_setup_atc(dt));
                for (int p = 0; p < 4; p++) {
                    expect_log(p, "from the ADT");
                    if (!have[p]) {
                        expect_port_enabled_with_required(dt, p);
                        continue;
                    }
                    expect_adt_lists(dt, p, have[p]);
                    if (p == 3 && !port3_usb) {
                        expect_status(dt, phy_off(dt, p), "disabled");
                        continue;
                    }
                    expect_status(dt, phy_off(dt, p), "okay");
                    expect_status(dt, usb_off(dt, p), "okay");
                    expect_own(dt, usb_off(dt, p), usb_lists, ctl, true);
                    expect_own(dt, usb_off(dt, p), usb_lists, CONTROLLER & ~ctl, false);
                }
                assert(!kboot_hdmi_tuning_failed());
            }
        }
        return;
    }

    if (!strcmp(name, "controller-list-of-tree-suffices")) {
        /* The ADT lacks a controller list that the tree has: the PHY lists are used all the same. */
        set_mac(&macs[1]);
        fault_port = 1;
        omit_prop = "tunable_DRD_USB31_GBL_DEFAULT";
        build_dt(dt, sizeof(dt), macs[1].dt);
        add_all_own(dt);
        assert(!kboot_setup_atc(dt));
        expect_adt_phy(dt, 1);
        expect_own(dt, usb_off(dt, 1), usb_lists, CONTROLLER, true);
        /* Neither has it: the port is not run without. */
        build_dt(dt, sizeof(dt), macs[1].dt);
        assert(!kboot_setup_atc(dt));
        expect_status(dt, phy_off(dt, 1), "disabled");
        expect_status(dt, usb_off(dt, 1), "disabled");
        return;
    }

    if (!strcmp(name, "usb2-pair-is-no-tuning")) {
        /* A PHY with nothing but the USB2 device pair has no lists of its own. */
        set_mac(&macs[3]);
        build_dt(dt, sizeof(dt), macs[3].dt);
        assert(!fdt_setprop_u32(dt, phy_off(dt, 0), "apple,tunable-usb2-default", 0xdead));
        assert(!fdt_setprop_u32(dt, phy_off(dt, 0), "apple,tunable-usb2-device", 0xdead));
        assert(!kboot_setup_atc(dt));
        expect_port_enabled_with_required(dt, 0);
        expect_usb2_pair(dt, 0, true);
        return;
    }

    if (!strcmp(name, "hdmi-failure-is-per-tree")) {
        /* A second tree in the same session: one that gets lists, then one that has its own. */
        for (int next = 0; next < 2; next++) {
            set_mac(&macs[0]);
            build_dt(dt, sizeof(dt), macs[0].dt);
            fault_port = 3;
            omit_prop = "tunable_ATC0AXI2AF";
            assert(!kboot_setup_atc(dt));
            assert(kboot_hdmi_tuning_failed());
            if (!next)
                reset_faults();
            build_dt(dt, sizeof(dt), macs[0].dt);
            if (next)
                add_all_own(dt);
            assert(!kboot_setup_atc(dt));
            assert(!kboot_hdmi_tuning_failed());
            reset_faults();
        }
        return;
    }

    /* All remaining scenarios exercise port 1 of a J616C, whose tree has no lists. */
    set_mac(&macs[4]);
    build_dt(dt, sizeof(dt), macs[4].dt);
    fault_port = 1;

    if (!strcmp(name, "missing-dflt-no-half-pair")) {
        omit_prop = "tunable_USB2PHY_DFLT";
        assert(!kboot_setup_atc(dt));
        expect_port_enabled_with_required(dt, 0);
        expect_usb2_pair(dt, 0, true);
        expect_port_enabled_with_required(dt, 1);
        expect_usb2_pair(dt, 1, false);
        expect_port_enabled_with_required(dt, 2);
        expect_usb2_pair(dt, 2, true);
        return;
    }

    if (!strcmp(name, "missing-dev-no-half-pair")) {
        omit_prop = "tunable_USB2PHY_DEV";
        assert(!kboot_setup_atc(dt));
        expect_port_enabled_with_required(dt, 1);
        expect_usb2_pair(dt, 1, false);
        return;
    }

    if (!strcmp(name, "empty-dflt-no-half-pair") || !strcmp(name, "empty-dev-no-half-pair")) {
        replace_prop =
            !strcmp(name, "empty-dflt-no-half-pair") ? "tunable_USB2PHY_DFLT" : "tunable_USB2PHY_DEV";
        replace_data = rec_usb2_dev;
        replace_len = 0;
        assert(!kboot_setup_atc(dt));
        expect_port_enabled_with_required(dt, 1);
        expect_usb2_pair(dt, 1, false);
        return;
    }

    if (!strcmp(name, "invalid-dflt-keeps-port-enabled") ||
        !strcmp(name, "invalid-dev-keeps-port-enabled")) {
        const struct {
            const void *data;
            u32 len;
        } bads[] = {
            {bad_unaligned, sizeof(bad_unaligned)},
            {bad_outside, sizeof(bad_outside)},
            {bad_width, sizeof(bad_width)},
            {rec_usb2_dev, sizeof(rec_usb2_dev) - 1},
        };
        const char *prop = !strcmp(name, "invalid-dflt-keeps-port-enabled")
                               ? "tunable_USB2PHY_DFLT"
                               : "tunable_USB2PHY_DEV";
        for (size_t i = 0; i < ARRAY_SIZE(bads); i++) {
            build_dt(dt, sizeof(dt), macs[4].dt);
            replace_prop = prop;
            replace_data = bads[i].data;
            replace_len = bads[i].len;
            assert(!kboot_setup_atc(dt));
            expect_port_enabled_with_required(dt, 0);
            expect_usb2_pair(dt, 0, true);
            expect_port_enabled_with_required(dt, 1);
            expect_usb2_pair(dt, 1, false);
            expect_port_enabled_with_required(dt, 2);
            expect_usb2_pair(dt, 2, true);
        }
        return;
    }

    if (!strcmp(name, "missing-required-disables-port")) {
        omit_prop = "tunable_USB2PHY_HOST";
        assert(!kboot_setup_atc(dt));
        expect_port_enabled_with_required(dt, 0);
        expect_usb2_pair(dt, 0, true);
        expect_status(dt, phy_off(dt, 1), "disabled");
        expect_status(dt, usb_off(dt, 1), "disabled");
        /* Rollback: required tunables were not partially committed on port 1. */
        assert(!fdt_getprop(dt, phy_off(dt, 1), "apple,tunable-axi2af", NULL));
        expect_port_enabled_with_required(dt, 2);
        expect_usb2_pair(dt, 2, true);
        return;
    }

    fprintf(stderr, "unknown case %s\n", name);
    abort();
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    run_case(argv[1]);
    printf("%s: pass\n", argv[1]);
    return 0;
}
'''

CASES = [
    "own-lists-win",
    "untuned-tree-from-adt",
    "incomplete-adt-keeps-tree",
    "incomplete-adt-disables",
    "partly-tuned-tree",
    "controller-list-of-tree-suffices",
    "usb2-pair-is-no-tuning",
    "hdmi-failure-is-per-tree",
    "missing-dflt-no-half-pair",
    "missing-dev-no-half-pair",
    "empty-dflt-no-half-pair",
    "empty-dev-no-half-pair",
    "invalid-dflt-keeps-port-enabled",
    "invalid-dev-keeps-port-enabled",
    "missing-required-disables-port",
]


@pytest.fixture(scope="module")
def host_atc(tmp_path_factory):
    cc = host_cc()
    if not shutil.which(cc[0]):
        pytest.skip("no host C compiler")
    tmp = tmp_path_factory.mktemp("t6041-atc")
    src = tmp / "src"
    src.mkdir()
    code = (REPO / "src/kboot_atc.c").read_text()
    if sys.platform == "darwin":
        code = code.replace('section(".init.t6050")', 'section("__TEXT,__t6050_init")')
    (src / "kboot_atc.c").write_text(code)
    shutil.copy(REPO / "src/atc_fuses_t8103.c", src / "atc_fuses_t8103.c")
    shutil.copy(REPO / "tests/t6030_host/utils.h", src / "utils.h")
    shutil.copy(REPO / "tests/t8122_display_host/malloc.h", src / "malloc.h")
    # Host libc headers (especially macOS SDK) already define uintptr_t, ptrdiff_t, and ssize_t
    # as long/unsigned long, colliding with src/types.h's u64/s64 typedefs. Pre-include a host-safe
    # copy so TYPES_H is set before src/kboot_atc.h pulls in src/types.h.
    types_h = (REPO / "src/types.h").read_text()
    # Accept either spelling (u64/s64 or the compiler's __UINTPTR_TYPE__/__PTRDIFF_TYPE__).
    for name in ("uintptr_t", "ptrdiff_t", "ssize_t"):
        types_h, count = re.subn(rf"^typedef [A-Za-z0-9_]+ {name};\n", "", types_h, flags=re.M)
        assert count == 1, name
    types_h = types_h.replace("#include <stdint.h>\n", "#include <stdint.h>\n#include <sys/types.h>\n", 1)
    (src / "types.h").write_text(types_h)
    (src / "harness.c").write_text(HARNESS)
    binary = tmp / "t6041-atc-host"
    subprocess.run(
        [
            *cc,
            "-std=gnu11",
            "-D_GNU_SOURCE",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-unused-function",
            "-Wno-unused-parameter",
            "-Wno-sign-compare",
            "-Wno-attributes",
            "-Wno-format",
            "-Wno-format-truncation",
            "-Wno-missing-field-initializers",
            "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer",
            "-fno-sanitize-recover=undefined",
            "-I",
            str(src),
            "-I",
            str(REPO / "src"),
            "-include",
            str(src / "types.h"),
            str(src / "harness.c"),
            str(src / "kboot_atc.c"),
            str(src / "atc_fuses_t8103.c"),
            *(str(REPO / "src/libfdt" / f) for f in LIBFDT),
            "-o",
            str(binary),
        ],
        check=True,
    )
    return binary


@pytest.mark.parametrize("case", CASES)
def test_t6041_atc_usb2_device(host_atc, case):
    env = {"ASAN_OPTIONS": "detect_leaks=0", "PATH": "/usr/bin:/bin"}
    res = subprocess.run([str(host_atc), case], capture_output=True, text=True, env=env)
    assert res.returncode == 0, res.stdout + res.stderr
    assert res.stdout.rstrip().endswith(f"{case}: pass"), res.stdout
