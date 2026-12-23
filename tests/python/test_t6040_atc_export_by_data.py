# SPDX-License-Identifier: MIT
"""Host tests for the by-data T6040-type ATC PHY export (aura#741 item 1).

Failure model recorded before changing src/kboot_atc.c:
- The J575d (T6032) ADT says atc-phy,t6032, so dt_copy_atc_tunables() took the default T8103
  list, missed a required name and removed everything: its apple,t6040-atcphy PHYs (no
  axi2af-lioa or common-cfg window) got no tunables at all.
- Wanted: any DT PHY compatible with apple,t6040-atcphy that its atcphyN alias leads to gets
  each T6040-type list whose ADT property exists and whose window its reg-names describes;
  a list whose window is described but whose ADT property is missing (or does not fit the
  window) fails that PHY, which then carries none of the lists.
- The pipehandler list (usb-drdN tunable_PIPE_HANDLER_DEFAULT) and the USB2 host list
  (atc-phyN tunable_USB2PHY_HOST) are optional on that path: exported when present on a
  described window, otherwise one log line each and the other lists still go.
- The T6040 and T6041 trees have no atcphyN aliases. Their node-path export writes no CIO lists,
  and replaces the PHY lists that a static DT carries (J616s).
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

int debug_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int r = vprintf(fmt, ap);
    va_end(ap);
    return r;
}

#define PORTS 6

/* ---- synthetic ADT: /arm-io/atc-phyN = 10 + N, /arm-io/usb-drdN = 20 + N ---- */

static const char *adt_root_compat;
/* Every name the 27.2 T6040 PHY driver reads, plus the USB2 PHY lists of atc-phyN. */
static const char *const adt_names[] = {
    "tunable_ATC0AXI2AF", "tunable_ATC0AXI2AF_LIOA", "tunable_ATC0AXI2AF_LOCK_LOCK",
    "tunable_ATC0AXI2AF_WR_DIS", "tunable_ATC_COMMON_CFG", "tunable_ATC_FABRIC",
    "tunable_AUS40CMN_SHM", "tunable_AUSPLL_CORE", "tunable_CIO4PLL_CORE",
    "tunable_LN0_RX_CFG_TX_OF_RXCLK", "tunable_LN0_RX_EQ_CIO_DFLT", "tunable_LN0_RX_TOP_CIO_DFLT",
    "tunable_LN1_RX_CFG_TX_OF_RXCLK", "tunable_LN1_RX_EQ_CIO_DFLT", "tunable_LN1_RX_TOP_CIO_DFLT",
    "tunable_UC_REGS_CIO_DFLT", "tunable_USB2PHY_HOST", "tunable_USB2PHY_DFLT",
    "tunable_USB2PHY_DEV",
};
static u32 records[PORTS][ARRAY_SIZE(adt_names)][3];
static const char *omit[PORTS];
static const char *outside[PORTS];
static bool no_optional; /* no tunable_USB2PHY_HOST, no usb-drdN tunable_PIPE_HANDLER_DEFAULT */
static const u32 rec_drd[] = {0x20000010, 0x0000000f, 0x00000005};

static int name_index(const char *name)
{
    for (size_t i = 0; i < ARRAY_SIZE(adt_names); i++)
        if (!strcmp(adt_names[i], name))
            return (int)i;
    return -1;
}

/* One 32-bit record per list: offset 4 * (index + 1), mask 0xff, value port << 8 | index. */
static void init_records(void)
{
    for (int p = 0; p < PORTS; p++) {
        omit[p] = outside[p] = NULL;
        no_optional = false;
        for (size_t i = 0; i < ARRAY_SIZE(adt_names); i++) {
            records[p][i][0] = 0x20000000 | (4 * (i + 1));
            records[p][i][1] = 0xff;
            records[p][i][2] = (p << 8) | i;
        }
    }
}

int adt_path_offset(const void *tree, const char *path)
{
    (void)tree;
    if (!strcmp(path, "/"))
        return 0;
    for (int i = 0; i < PORTS; i++) {
        char buf[32];
        snprintf(buf, sizeof(buf), "/arm-io/atc-phy%d", i);
        if (!strcmp(path, buf))
            return 10 + i;
        snprintf(buf, sizeof(buf), "/arm-io/usb-drd%d", i);
        if (!strcmp(path, buf))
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

/* No ADT PHY is atc-phy,t8xxx here: the T6032 one says atc-phy,t6032. */
bool adt_is_compatible_at(const void *tree, int nodeoffset, const char *compat, size_t index)
{
    (void)tree;
    return nodeoffset >= 10 && nodeoffset < 10 + PORTS && !index &&
           !strcmp(compat, chip_id == T6032 ? "atc-phy,t6032" : "atc-phy,t6040");
}

/* The first window of atc-phyN is the USB2 PHY's bank0. */
int adt_get_reg(const void *tree, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)tree;
    if (path[0] < 10 || path[0] >= 10 + PORTS || strcmp(prop, "reg") || idx)
        return -1;
    *addr = 0x382a90000ULL + 0x8000000ULL * (path[0] - 10);
    *size = 0x4000;
    return 0;
}

const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    (void)tree;
    if (node >= 20 && node < 20 + PORTS) {
        if (strncmp(name, "tunable_", 8) ||
            (no_optional && !strcmp(name, "tunable_PIPE_HANDLER_DEFAULT")))
            return NULL;
        if (len)
            *len = sizeof(rec_drd);
        return rec_drd;
    }
    if (node < 10 || node >= 10 + PORTS)
        return NULL;
    int port = node - 10, i = name_index(name);
    if (i < 0 || (omit[port] && !strcmp(omit[port], name)) ||
        (no_optional && !strcmp(name, "tunable_USB2PHY_HOST")))
        return NULL;
    if (outside[port] && !strcmp(outside[port], name))
        records[port][i][0] = 0x20000000 | 0x4000; /* one past a 16 KiB window */
    if (len)
        *len = sizeof(records[port][i]);
    return records[port][i];
}

/* ---- the lists Linux phy-apple-t6040 reads, as an independent oracle ---- */

struct want {
    const char *adt, *prop;
    u32 bias;
};

static const struct want usb3_lists[] = {
    {"tunable_ATC0AXI2AF", "apple,tunable-axi2af", 0},
    {"tunable_ATC_FABRIC", "apple,tunable-fabric", 0},
    {"tunable_ATC_COMMON_CFG", "apple,tunable-common-cfg", 0},
    {"tunable_ATC0AXI2AF_LIOA", "apple,tunable-axi2af-lioa", 0},
    {"tunable_LN0_RX_CFG_TX_OF_RXCLK", "apple,tunable-lane0", 0xd000},
    {"tunable_LN1_RX_CFG_TX_OF_RXCLK", "apple,tunable-lane1", 0x1d000},
    {"tunable_AUS40CMN_SHM", "apple,tunable-aus40cmn-shm", 0xa00},
    {"tunable_AUSPLL_CORE", "apple,tunable-auspll", 0x3200},
    {"tunable_CIO4PLL_CORE", "apple,tunable-cio4pll", 0x3a00},
};

static const struct want cio_lists[] = {
    {"tunable_UC_REGS_CIO_DFLT", "apple,tunable-cio-uc-regs", 0x400},
    {"tunable_LN0_RX_TOP_CIO_DFLT", "apple,tunable-cio-lane0", 0x9000},
    {"tunable_LN1_RX_TOP_CIO_DFLT", "apple,tunable-cio-lane1", 0x19000},
    {"tunable_LN0_RX_EQ_CIO_DFLT", "apple,tunable-cio-lane0-eq", 0xb000},
    {"tunable_LN1_RX_EQ_CIO_DFLT", "apple,tunable-cio-lane1-eq", 0x1b000},
};

static void expect_list(const void *dt, int node, int port, const struct want *w)
{
    int len = 0, i = name_index(w->adt);
    const fdt32_t *v = fdt_getprop(dt, node, w->prop, &len);
    if (!v || len != 12 || fdt32_ld(v) != w->bias + 4 * (i + 1) || fdt32_ld(v + 1) != 0xff ||
        fdt32_ld(v + 2) != (u32)((port << 8) | i)) {
        fprintf(stderr, "port %d: %s wrong or missing\n", port, w->prop);
        abort();
    }
}

static int tunable_props(const void *dt, int node)
{
    int prop, count = 0;
    fdt_for_each_property_offset(prop, dt, node)
    {
        const char *name;
        assert(fdt_getprop_by_offset(dt, prop, &name, NULL));
        count += !strncmp(name, "apple,tunable-", 14);
    }
    return count;
}

static int cio_props(const void *dt, int node)
{
    int prop, count = 0;
    fdt_for_each_property_offset(prop, dt, node)
    {
        const char *name;
        assert(fdt_getprop_by_offset(dt, prop, &name, NULL));
        count += !strncmp(name, "apple,tunable-cio-", 18);
    }
    return count;
}

static void add_reg(void *dt, int node, u64 base, u64 size)
{
    assert(!fdt_appendprop_u64(dt, node, "reg", base));
    assert(!fdt_appendprop_u64(dt, node, "reg", size));
}

static void root(void *dt, size_t cap, const char *board)
{
    assert(!fdt_create_empty_tree(dt, (int)cap));
    assert(!fdt_setprop_string(dt, 0, "compatible", board));
    assert(!fdt_setprop_u32(dt, 0, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, 0, "#size-cells", 2));
    assert(fdt_add_subnode(dt, 0, "aliases") >= 0);
}

/* ---- T6032 (J575d): linux#5177's PHY nodes, six ports over two dies ---- */

static const u64 t6032_bases[PORTS] = {0x702a90000ULL, 0xb02a90000ULL, 0xf02a90000ULL,
                                       0x1302a90000ULL, 0x2702a90000ULL, 0x2b02a90000ULL};

static int t6032_phy(const void *dt, int port)
{
    char path[32];
    snprintf(path, sizeof(path), "/phy@%llx", (unsigned long long)t6032_bases[port]);
    int off = fdt_path_offset(dt, path);
    assert(off >= 0);
    return off;
}

static void build_t6032(void *dt, size_t cap)
{
    static const char compat[] = "apple,t6032-atcphy\0apple,t6040-atcphy";
    static const char names[] = "bank0\0bank1\0pipehandler\0core\0cfg\0cpu\0cpu-data\0axi2af\0fabric";

    root(dt, cap, "apple,j575d");
    for (int p = 0; p < PORTS; p++) {
        char name[32], alias[16];
        u64 base = t6032_bases[p], hi = base & ~0xffffffffULL;
        snprintf(name, sizeof(name), "phy@%llx", (unsigned long long)base);
        int node = fdt_add_subnode(dt, 0, name);
        assert(node >= 0);
        assert(!fdt_setprop(dt, node, "compatible", compat, sizeof(compat)));
        assert(!fdt_setprop(dt, node, "reg-names", names, sizeof(names)));
        add_reg(dt, node, base, 0x4000);              /* bank0 */
        add_reg(dt, node, hi | 0x02800000, 0x4000);   /* bank1 */
        add_reg(dt, node, hi | 0x02a84000, 0x4000);   /* pipehandler */
        add_reg(dt, node, hi | 0x03000000, 0x30000);  /* core */
        add_reg(dt, node, hi | 0x03200000, 0x4000);   /* cfg */
        add_reg(dt, node, hi | 0x03140000, 0x4000);   /* cpu */
        add_reg(dt, node, hi | 0x030c0000, 0xc000);   /* cpu-data */
        add_reg(dt, node, hi, 0x1000000);             /* axi2af */
        add_reg(dt, node, hi | 0x03244000, 0x4000);   /* fabric */
        snprintf(alias, sizeof(alias), "atcphy%d", p);
        snprintf(name, sizeof(name), "/phy@%llx", (unsigned long long)base);
        assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), alias, name));
    }
}

static void expect_drd(const void *dt, int node, const char *prop);
static const struct want usb2_host = {"tunable_USB2PHY_HOST", "apple,tunable-usb2-host", 0};

/*
 * The twelve lists macOS's T6032 PHY reads: T6040's minus lioa, common-cfg (and two locks);
 * with @optional also the pipehandler list (usb-drdN record, offset 0x10 in its window) and the
 * USB2 host list.
 */
static void expect_t6032_port(const void *dt, int port, bool optional)
{
    int node = t6032_phy(dt, port);
    for (size_t i = 0; i < ARRAY_SIZE(usb3_lists); i++)
        if (strcmp(usb3_lists[i].prop, "apple,tunable-axi2af-lioa") &&
            strcmp(usb3_lists[i].prop, "apple,tunable-common-cfg"))
            expect_list(dt, node, port, &usb3_lists[i]);
    for (size_t i = 0; i < ARRAY_SIZE(cio_lists); i++)
        expect_list(dt, node, port, &cio_lists[i]);
    if (optional) {
        expect_drd(dt, node, "apple,tunable-pipehandler");
        expect_list(dt, node, port, &usb2_host);
        assert(tunable_props(dt, node) == 14);
    } else {
        assert(!fdt_getprop(dt, node, "apple,tunable-pipehandler", NULL));
        assert(!fdt_getprop(dt, node, "apple,tunable-usb2-host", NULL));
        assert(tunable_props(dt, node) == 12);
    }
}

/* ---- T6040 (J614s / J616s): t604x.dtsi's PHY and controller nodes ---- */

static const char *const t6040_phys[4] = {"phy@382a90000", "phy@38aa90000", "phy@392a90000",
                                          "phy@39aa90000"};
static const char *const t6040_usbs[3] = {"usb@382280000", "usb@38a280000", "usb@392280000"};

static int node_at(const void *dt, const char *name)
{
    char path[32];
    snprintf(path, sizeof(path), "/%s", name);
    int off = fdt_path_offset(dt, path);
    assert(off >= 0);
    return off;
}

static void build_t6040(void *dt, size_t cap, const char *board, bool aliases, bool statics)
{
    static const char phy_names[] =
        "bank0\0core\0axi2af\0axi2af-lioa\0fabric\0common-cfg\0pipehandler";
    static const char usb_names[] = "dwc3-core\0dwc3-apple\0drd-cfg";

    root(dt, cap, board);
    for (int i = 0; i < 4; i++) {
        u64 base = 0x382a90000ULL + 0x8000000ULL * i;
        int phy = fdt_add_subnode(dt, 0, t6040_phys[i]);
        assert(phy >= 0);
        assert(!fdt_setprop_string(dt, phy, "compatible", "apple,t6040-atcphy"));
        assert(!fdt_setprop_string(dt, phy, "status", "disabled"));
        /* Port 3 is HDMI: no pipehandler window. */
        assert(!fdt_setprop(dt, phy, "reg-names", phy_names,
                            sizeof(phy_names) - (i == 3 ? sizeof("pipehandler") : 0)));
        add_reg(dt, phy, base, 0x4000);              /* bank0 */
        add_reg(dt, phy, base + 0x570000, 0x30000);  /* core */
        add_reg(dt, phy, base - 0x2a90000, 0x8000);  /* axi2af */
        add_reg(dt, phy, base - 0x2a70000, 0x4000);  /* axi2af-lioa */
        add_reg(dt, phy, base + 0x7b4000, 0x4000);   /* fabric */
        add_reg(dt, phy, base + 0x7c0000, 0x4000);   /* common-cfg */
        if (i < 3)
            add_reg(dt, phy, base - 0xc000, 0x4000); /* pipehandler */
        if (statics)
            for (size_t l = 0; l < ARRAY_SIZE(usb3_lists) + (i < 3 ? 2 : 0); l++)
                assert(!fdt_setprop_u32(dt, phy,
                                        l < ARRAY_SIZE(usb3_lists) ? usb3_lists[l].prop
                                        : l == ARRAY_SIZE(usb3_lists)
                                            ? "apple,tunable-usb2-host"
                                            : "apple,tunable-pipehandler",
                                        0xdeadbeef));
        if (aliases) {
            char alias[16], path[32];
            snprintf(alias, sizeof(alias), "atcphy%d", i);
            snprintf(path, sizeof(path), "/%s", t6040_phys[i]);
            assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), alias, path));
        }
    }
    for (int i = 0; i < 3; i++) {
        u64 base = 0x382280000ULL + 0x8000000ULL * i;
        int usb = fdt_add_subnode(dt, 0, t6040_usbs[i]);
        assert(usb >= 0);
        assert(!fdt_setprop_string(dt, usb, "compatible", "apple,t6040-dwc3"));
        assert(!fdt_setprop_string(dt, usb, "status", "disabled"));
        assert(!fdt_setprop(dt, usb, "reg-names", usb_names, sizeof(usb_names)));
        add_reg(dt, usb, base, 0xcd00);
        add_reg(dt, usb, base + 0xcd00, 0x3200);
        add_reg(dt, usb, base - 0x80000, 0x4000);
    }
}

static void expect_drd(const void *dt, int node, const char *prop)
{
    int len = 0;
    const fdt32_t *v = fdt_getprop(dt, node, prop, &len);
    assert(v && len == 12 && fdt32_ld(v) == 0x10 && fdt32_ld(v + 1) == 0xf &&
           fdt32_ld(v + 2) == 5);
}

/*
 * What the J614s node-path export has always written: no CIO lists, the USB2 and drd lists. The
 * latter only with @controllers, else the controllers have no list.
 */
static void expect_j614s(const void *dt, bool controllers)
{
    static const struct want usb2[] = {
        {"tunable_USB2PHY_HOST", "apple,tunable-usb2-host", 0},
        {"tunable_USB2PHY_DFLT", "apple,tunable-usb2-default", 0},
        {"tunable_USB2PHY_DEV", "apple,tunable-usb2-device", 0},
    };
    static const char *const drd[] = {"apple,tunable-gbl-default", "apple,tunable-gbl-host",
                                      "apple,tunable-dbg", "apple,tunable-cfg-host",
                                      "apple,tunable-link"};
    for (int p = 0; p < 4; p++) {
        int phy = node_at(dt, t6040_phys[p]);
        for (size_t i = 0; i < ARRAY_SIZE(usb3_lists); i++)
            expect_list(dt, phy, p, &usb3_lists[i]);
        assert(!cio_props(dt, phy));
        if (p == 3) {
            assert(tunable_props(dt, phy) == 9);
            continue;
        }
        for (size_t i = 0; i < ARRAY_SIZE(usb2); i++)
            expect_list(dt, phy, p, &usb2[i]);
        expect_drd(dt, phy, "apple,tunable-pipehandler");
        assert(tunable_props(dt, phy) == 13);
        assert(!strcmp(fdt_getprop(dt, phy, "status", NULL), "okay"));
        int usb = node_at(dt, t6040_usbs[p]);
        for (size_t i = 0; controllers && i < ARRAY_SIZE(drd); i++)
            expect_drd(dt, usb, drd[i]);
        assert(tunable_props(dt, usb) == (controllers ? 5 : 0));
        assert(!strcmp(fdt_getprop(dt, usb, "status", NULL), "okay"));
    }
}

static void run_case(const char *name)
{
    static u8 dt[1 << 17], ref[1 << 17];
    init_records();

    if (!strcmp(name, "t6032-optional-present") || !strcmp(name, "t6032-optional-absent")) {
        bool present = !strcmp(name, "t6032-optional-present");
        chip_id = T6032;
        board_id = 0;
        adt_root_compat = "J575dAP";
        no_optional = !present;
        build_t6032(dt, sizeof(dt));
        assert(!kboot_setup_atc(dt));
        for (int p = 0; p < PORTS; p++)
            expect_t6032_port(dt, p, present);
        return;
    }

    if (!strcmp(name, "t6032-described-window-required")) {
        chip_id = T6032;
        board_id = 0;
        adt_root_compat = "J575dAP";
        omit[1] = "tunable_AUSPLL_CORE";        /* core is described: port 1 fails */
        omit[2] = "tunable_ATC0AXI2AF";         /* axi2af is described: port 2 fails */
        omit[3] = "tunable_ATC0AXI2AF_LIOA";    /* no axi2af-lioa window: port 3 unaffected */
        outside[4] = "tunable_ATC_FABRIC";      /* a record past the 16 KiB fabric window */
        omit[5] = "tunable_UC_REGS_CIO_DFLT";   /* a CIO list on core: port 5 fails */
        build_t6032(dt, sizeof(dt));
        assert(!kboot_setup_atc(dt));
        expect_t6032_port(dt, 0, true);
        expect_t6032_port(dt, 3, true);
        assert(!tunable_props(dt, t6032_phy(dt, 1)));
        assert(!tunable_props(dt, t6032_phy(dt, 2)));
        assert(!tunable_props(dt, t6032_phy(dt, 4)));
        assert(!tunable_props(dt, t6032_phy(dt, 5)));
        return;
    }

    if (!strcmp(name, "j614s-unchanged")) {
        chip_id = T6040;
        board_id = 4;
        adt_root_compat = "J614sAP";
        build_t6040(dt, sizeof(dt), "apple,j614s", false, false);
        assert(!kboot_setup_atc(dt));
        expect_j614s(dt, true);
        assert(!kboot_hdmi_tuning_failed());
        return;
    }

    if (!strcmp(name, "j616s-static-dt-replaced")) {
        /* The PHYs' lists as on a J614s. The controllers' lists and the status are the tree's. */
        chip_id = T6040;
        board_id = 6;
        adt_root_compat = "J616sAP";
        build_t6040(dt, sizeof(dt), "apple,j616s", false, true);
        for (int p = 0; p < 3; p++) {
            assert(!fdt_setprop_string(dt, node_at(dt, t6040_phys[p]), "status", "okay"));
            assert(!fdt_setprop_string(dt, node_at(dt, t6040_usbs[p]), "status", "okay"));
        }
        assert(!kboot_setup_atc(dt));
        expect_j614s(dt, false);
        return;
    }

    if (!strcmp(name, "t6040-by-data-matches-j614s")) {
        /* A J614s-shaped node reached by alias: the same nine lists, byte for byte, plus CIO. */
        chip_id = T6040;
        board_id = 4;
        adt_root_compat = "J614sAP";
        build_t6040(ref, sizeof(ref), "apple,j614s", false, false);
        assert(!kboot_setup_atc(ref));

        chip_id = T6040;
        board_id = 6;
        adt_root_compat = "J616sAP";
        build_t6040(dt, sizeof(dt), "apple,j616s", true, true);
        assert(!kboot_setup_atc(dt));
        for (int p = 0; p < 4; p++) {
            int a = node_at(ref, t6040_phys[p]), b = node_at(dt, t6040_phys[p]);
            const char *same[ARRAY_SIZE(usb3_lists) + 2];
            size_t n = 0;
            for (size_t i = 0; i < ARRAY_SIZE(usb3_lists); i++)
                same[n++] = usb3_lists[i].prop;
            /* The node-path export has these two on ports 0..2 only. */
            if (p < 3) {
                same[n++] = "apple,tunable-pipehandler";
                same[n++] = "apple,tunable-usb2-host";
            }
            for (size_t i = 0; i < n; i++) {
                int alen = 0, blen = 0;
                const void *av = fdt_getprop(ref, a, same[i], &alen);
                const void *bv = fdt_getprop(dt, b, same[i], &blen);
                assert(av && bv && alen == blen && !memcmp(av, bv, alen));
            }
            for (size_t i = 0; i < ARRAY_SIZE(cio_lists); i++)
                expect_list(dt, b, p, &cio_lists[i]);
            /* HDMI: no pipehandler list, and not the USB2 device pair */
            assert(tunable_props(dt, b) == (p < 3 ? 18 : 15));
        }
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
    "t6032-optional-present",
    "t6032-optional-absent",
    "t6032-described-window-required",
    "j614s-unchanged",
    "j616s-static-dt-replaced",
    "t6040-by-data-matches-j614s",
]


@pytest.fixture(scope="module")
def host_atc(tmp_path_factory):
    cc = host_cc()
    if not shutil.which(cc[0]):
        pytest.skip("no host C compiler")
    tmp = tmp_path_factory.mktemp("t6040-atc-by-data")
    src = tmp / "src"
    src.mkdir()
    code = (REPO / "src/kboot_atc.c").read_text()
    if sys.platform == "darwin":
        code = code.replace('section(".init.t6050")', 'section("__TEXT,__t6050_init")')
    (src / "kboot_atc.c").write_text(code)
    shutil.copy(REPO / "src/atc_fuses_t8103.c", src / "atc_fuses_t8103.c")
    shutil.copy(REPO / "tests/t6030_host/utils.h", src / "utils.h")
    shutil.copy(REPO / "tests/t8122_display_host/malloc.h", src / "malloc.h")
    # As in test_t6041_atc_usb2_device.py: a host-safe types.h (macOS SDK typedef collisions).
    types_h = (REPO / "src/types.h").read_text()
    for name in ("uintptr_t", "ptrdiff_t", "ssize_t"):
        types_h, count = re.subn(rf"^typedef [A-Za-z0-9_]+ {name};\n", "", types_h, flags=re.M)
        assert count == 1, name
    types_h = types_h.replace("#include <stdint.h>\n", "#include <stdint.h>\n#include <sys/types.h>\n", 1)
    (src / "types.h").write_text(types_h)
    (src / "harness.c").write_text(HARNESS)
    binary = tmp / "t6040-atc-by-data-host"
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
def test_t6040_atc_export_by_data(host_atc, case):
    env = {"ASAN_OPTIONS": "detect_leaks=0", "PATH": "/usr/bin:/bin"}
    res = subprocess.run([str(host_atc), case], capture_output=True, text=True, env=env)
    assert res.returncode == 0, res.stdout + res.stderr
    assert res.stdout.rstrip().endswith(f"{case}: pass"), res.stdout
    if case == "t6032-optional-present":
        assert res.stdout.count("14 T6040-type PHY tunable lists copied") == 6, res.stdout
        assert "left out" not in res.stdout, res.stdout
        assert "will not work" not in res.stdout, res.stdout
    if case == "t6032-optional-absent":
        assert res.stdout.count("12 T6040-type PHY tunable lists copied") == 6, res.stdout
        for port in range(6):
            assert (f"FDT: /arm-io/atc-phy{port}: no tunable_PIPE_HANDLER_DEFAULT in "
                    f"/arm-io/usb-drd{port}, apple,tunable-pipehandler left out") in res.stdout, res.stdout
            assert (f"FDT: /arm-io/atc-phy{port}: no tunable_USB2PHY_HOST in "
                    f"/arm-io/atc-phy{port}, apple,tunable-usb2-host left out") in res.stdout, res.stdout
        assert "will not work" not in res.stdout, res.stdout
    if case == "t6032-described-window-required":
        assert res.stdout.count("USB3/Thunderbolt will not work") == 4, res.stdout
        assert "no axi2af-lioa window, tunable_ATC0AXI2AF_LIOA skipped" in res.stdout, res.stdout
    if case in ("j614s-unchanged", "j616s-static-dt-replaced"):
        assert "T6040-type PHY" not in res.stdout, res.stdout
