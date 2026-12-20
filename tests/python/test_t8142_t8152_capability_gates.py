# SPDX-License-Identifier: GPL-2.0-only
"""Verify T8142/T8152 GPU, USB CDC, and display gates select by ADT capability, not board ID."""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"


def function(text, signature):
    match = re.search(r"^" + re.escape(signature) + r"[^;]*?\n\{", text, re.M)
    assert match, signature
    start = match.start()
    end, depth = text.index("{", start) + 1, 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


def test_no_board_id_gates_in_t8142_t8152_targets():
    gpu = (SRC / "kboot_gpu_t8152.c").read_text()
    assert "board_id" not in function(gpu, "int dt_set_gpu_t8152(")

    usb_t8152 = (SRC / "usb_t8152.c").read_text()
    assert "board_id" not in function(usb_t8152, "dwc3_dev_t *usb_t8152_init(")

    usb_cdc = (SRC / "usb_cdc.c").read_text()
    assert "board_id" not in function(usb_cdc, "static bool usb2_target(")

    usb = (SRC / "usb.c").read_text()
    assert "board_id" not in function(usb, "int usb_cdc_link_start(")

    atc = (SRC / "dcp/atc_phy.c").read_text()
    for sig in ("const char *atc_phy_find_port(", "atc_phy_t *atc_phy_init("):
        body = function(atc, sig)
        assert "board_id" not in body and "J873gAP" not in body

    disp = (SRC / "display.c").read_text()
    body = function(disp, "int display_configure_second(")
    assert "board_id" not in body and "J873gAP" not in body


def test_usb_cdc_t8142_t8152_adt_selection(tmp_path):
    usb = (SRC / "usb.c").read_text()
    cdc = (SRC / "usb_cdc.c").read_text()

    source = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef uint32_t u32;
#define T8142 0x8142
#define T8152 0x8152

static void *adt = (void *)1;
static u32 chip_id;
static const char *phy_compat;
static const char *drd_compat;
static bool has_phy, has_drd, has_hpm, drd_disabled;

enum { NODE_PHY = 1, NODE_DRD = 2, NODE_HPM = 3 };

static int adt_path_offset(void *a, const char *p)
{
    if (!a)
        return -1;
    if (!strcmp(p, "/arm-io/atc-phy0"))
        return has_phy ? NODE_PHY : -1;
    if (!strcmp(p, "/arm-io/usb-drd0"))
        return has_drd ? NODE_DRD : -1;
    if (!strcmp(p, "/arm-io/nub-spmi-a0/hpm0"))
        return has_hpm ? NODE_HPM : -1;
    return -1;
}

static bool adt_is_compatible(void *a, int node, const char *c)
{
    (void)a;
    if (node == NODE_PHY && phy_compat)
        return !strcmp(phy_compat, c);
    if (node == NODE_DRD && drd_compat)
        return !strcmp(drd_compat, c);
    return false;
}

static const void *adt_get_property(void *a, int node, const char *name)
{
    (void)a;
    if (node == NODE_DRD && !strcmp(name, "usb-device-disable") && drd_disabled)
        return (const void *)1;
    return NULL;
}

static bool usb_cdc_deferred_usb2(void) { return false; }
static bool usb_cdc_t6040_usb2(void) { return false; }
""" + "".join((
        function(usb, "static bool usb_atc0_usb2_capable("),
        function(usb, "bool usb_cdc_t8142_usb2("),
        function(usb, "bool usb_cdc_t8152_usb2("),
        function(cdc, "static bool usb2_target("),
    )) + r"""
static void reset(u32 chip, const char *pc, const char *dc)
{
    adt = (void *)1;
    chip_id = chip;
    phy_compat = pc;
    drd_compat = dc;
    has_phy = has_drd = has_hpm = true;
    drd_disabled = false;
}

int main(void)
{
    /* T8142: selects by atc-phy,t8142 + usb-drd0 + hpm0, fails closed on gaps. */
    reset(T8142, "atc-phy,t8142", NULL);
    assert(usb_cdc_t8142_usb2() && !usb_cdc_t8152_usb2() && usb2_target());
    drd_disabled = true;
    assert(!usb_cdc_t8142_usb2() && !usb2_target());
    drd_disabled = false;
    has_hpm = false;
    assert(!usb_cdc_t8142_usb2() && !usb2_target());
    has_hpm = true;
    phy_compat = "atc-phy,t8152";
    assert(!usb_cdc_t8142_usb2() && !usb2_target());

    /* T8152: requires atc-phy,t8152 + usb-drd,t8152 + hpm0 and no usb-device-disable. */
    reset(T8152, "atc-phy,t8152", "usb-drd,t8152");
    assert(usb_cdc_t8152_usb2() && !usb_cdc_t8142_usb2() && usb2_target());
    drd_compat = "usb-drd,t8142";
    assert(!usb_cdc_t8152_usb2() && !usb2_target());
    drd_compat = "usb-drd,t8152";
    drd_disabled = true;
    assert(!usb_cdc_t8152_usb2() && !usb2_target());
    drd_disabled = false;
    has_drd = false;
    assert(!usb_cdc_t8152_usb2() && !usb2_target());
    has_drd = true;
    adt = NULL;
    assert(!usb_cdc_t8152_usb2() && !usb2_target());
    return 0;
}
"""
    cfile = tmp_path / "usb_cdc_gate.c"
    exe = tmp_path / "usb_cdc_gate"
    cfile.write_text(source)
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", str(cfile), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)


def test_atc_phy_find_port_skips_non_matching_adt_ports(tmp_path):
    atc = (SRC / "dcp/atc_phy.c").read_text()
    decls = atc[atc.index("struct atc_port_desc {"):atc.index("struct atc_saved {")]

    source = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (1u << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define T8152 0x8152
#define T8142 0x8142
#define ATC_ALT_MODE_TIMEOUT 100
#define ACE3_REG_MODE 0
#define ACE3_REG_STATUS 1
#define TPS6598X_REG_DATA_STATUS 2
#define TPS6598X_STATUS_PLUG_PRESENT BIT(0)
#define TPS6598X_DATA_DP_CONNECTION BIT(8)
#define TPS6598X_DATA_DP_SINK BIT(9)
#define TPS6598X_DATA_HPD_LEVEL BIT(15)
#define TPS6598X_DATA_TBT_CONNECTION BIT(16)
#define TPS6598X_DATA_USB4_CONNECTION BIT(23)

typedef struct { int id; } spmi_dev_t;
typedef struct { int id; } tps6598x_dev_t;

static void *adt = (void *)1;
static u32 chip_id = T8152;
static bool pmgr_ok = true;
static u32 enabled_ports_mask;
static u32 probed_hpm_mask;
static u32 dp_connected_mask;

static u64 timeout_calculate(u32 us) { (void)us; return 1; }
static bool timeout_expired(u64 d) { (void)d; return true; }
static void mdelay(u32 ms) { (void)ms; }
""" + decls + r"""
static int adt_path_offset(void *a, const char *p)
{
    if (!a)
        return -1;
    if (!strcmp(p, "/arm-io/pmgr-child"))
        return pmgr_ok ? 10 : -1;
    return -1;
}
static int adt_path_offset_trace(void *a, const char *p, int *trace)
{
    (void)trace;
    if (!a)
        return -1;
    for (size_t i = 0; i < ARRAY_SIZE(atc_ports); i++)
        if (!strcmp(p, atc_ports[i].phy_path) && (enabled_ports_mask & BIT(atc_ports[i].index)))
            return (int)(100 + atc_ports[i].index);
    return -1;
}
static bool adt_is_compatible(void *a, int node, const char *c)
{
    (void)a;
    if (node == 10)
        return pmgr_ok && !strcmp(c, "pmgr2,t8152");
    if (node >= 100 && node <= 103)
        return !strcmp(c, "atc-phy,t8152");
    return false;
}
static int adt_get_reg(void *a, int *trace, const char *prop, int idx, u64 *base, u64 *size)
{
    (void)a; (void)trace; (void)prop; (void)idx; (void)base; (void)size;
    return -1;
}
static const void *adt_getprop(void *a, int node, const char *name, u32 *len)
{
    static const u32 gates[4] = {1, 2, 3, 4};
    (void)a;
    if (node >= 100 && !strcmp(name, "service-gates")) {
        if (len) *len = sizeof(gates);
        return gates;
    }
    return NULL;
}
static u64 atc_dp_clock(int pmgr, u32 idx) { (void)pmgr; return 0x300020044ULL + idx * 8; }
static bool atc_crossbar_check(const struct atc_port_desc *desc)
{
    return !!(enabled_ports_mask & BIT(desc->index));
}
static bool atc_hpm_find(u32 idx, char *bus, size_t bl, char *path, size_t pl, u32 *addr)
{
    probed_hpm_mask |= BIT(idx);
    snprintf(bus, bl, "/arm-io/nub-spmi-a0");
    snprintf(path, pl, "/arm-io/nub-spmi-a0/hpm%u", idx);
    *addr = idx;
    return true;
}
static spmi_dev_t *spmi_init(const char *bus) { (void)bus; return calloc(1, sizeof(spmi_dev_t)); }
static void spmi_shutdown(spmi_dev_t *s) { free(s); }
static tps6598x_dev_t *tps6598x_init_spmi(const char *p, spmi_dev_t *s)
{
    (void)p; (void)s;
    return calloc(1, sizeof(tps6598x_dev_t));
}
static int tps6598x_powerup(tps6598x_dev_t *t) { (void)t; return 0; }
static void tps6598x_shutdown(tps6598x_dev_t *t) { free(t); }
static int ace3_read(spmi_dev_t *s, u32 addr, u32 reg, u8 *buf, size_t len)
{
    (void)s;
    if (reg == ACE3_REG_MODE) {
        memcpy(buf, "APP ", 4);
        return 4;
    }
    if (reg == ACE3_REG_STATUS) {
        memset(buf, 0, len);
        buf[0] = (dp_connected_mask & BIT(addr)) ? TPS6598X_STATUS_PLUG_PRESENT : 0;
        return 4;
    }
    if (reg == TPS6598X_REG_DATA_STATUS) {
        u32 v = (dp_connected_mask & BIT(addr)) ? (TPS6598X_DATA_DP_CONNECTION | TPS6598X_DATA_HPD_LEVEL) : 0;
        memcpy(buf, &v, 4);
        return 4;
    }
    return -1;
}
""" + function(atc, "static bool atc_data_is_dp_sink(") + r"""
static int fake_get_reg(const struct atc_port_desc *desc, u64 *base, u64 *size)
{
    *base = desc->base;
    *size = 0x84000;
    return 0;
}
""" + function(atc, "static bool atc_port_matches_adt(").replace(
        'adt_get_reg(adt, trace, "reg", 2, &base, &size)',
        'fake_get_reg(desc, &base, &size)'
    ) + function(atc, "const char *atc_phy_find_port(") + r"""
int main(void)
{
    /* Wrong chip_id or missing pmgr2,t8152: fails closed without probing any HPM. */
    chip_id = T8142;
    enabled_ports_mask = BIT(0) | BIT(1) | BIT(3);
    dp_connected_mask = BIT(1);
    probed_hpm_mask = 0;
    assert(atc_phy_find_port() == NULL && probed_hpm_mask == 0);

    chip_id = T8152;
    pmgr_ok = false;
    assert(atc_phy_find_port() == NULL && probed_hpm_mask == 0);

    /* Sibling T8152 board with only ATC0/ATC1 matching ADT never touches HPM3. */
    pmgr_ok = true;
    enabled_ports_mask = BIT(0) | BIT(1);
    dp_connected_mask = BIT(1);
    probed_hpm_mask = 0;
    const char *found = atc_phy_find_port();
    assert(found && !strcmp(found, "/arm-io/atc-phy1"));
    assert(probed_hpm_mask == (BIT(0) | BIT(1)));

    /* No matching ADT ports: fails closed without probing any HPM. */
    enabled_ports_mask = 0;
    probed_hpm_mask = 0;
    assert(atc_phy_find_port() == NULL && probed_hpm_mask == 0);
    return 0;
}
"""
    cfile = tmp_path / "atc_phy_gate.c"
    exe = tmp_path / "atc_phy_gate"
    cfile.write_text(source)
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                    str(cfile), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
