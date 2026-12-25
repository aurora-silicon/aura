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
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
#define T8142 0x8142
#define T8152 0x8152
#define ADT_GETPROP(a, node, name, val) adt_getprop_copy(a, node, name, (val), sizeof(*(val)))

static void *adt = (void *)1;
static u32 chip_id;
static const char *phy_compat;
static const char *drd_compat;
static bool has_phy, has_drd, has_hpm, drd_disabled;
static bool has_phy_port, has_drd_port, has_hpm_port, has_port_type;
static u32 phy_port_val, drd_port_val, hpm_port_val, port_type_val;
static unsigned adt_walks;

enum { NODE_PHY = 1, NODE_DRD = 2, NODE_HPM = 3 };

static int adt_path_offset(void *a, const char *p)
{
    adt_walks++;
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

static int adt_getprop_copy(void *a, int node, const char *name, void *out, size_t len)
{
    (void)a;
    if (len != sizeof(u32))
        return -1;
    if (!strcmp(name, "port-number")) {
        if (node == NODE_PHY && has_phy_port) {
            memcpy(out, &phy_port_val, sizeof(u32));
            return (int)sizeof(u32);
        }
        if (node == NODE_DRD && has_drd_port) {
            memcpy(out, &drd_port_val, sizeof(u32));
            return (int)sizeof(u32);
        }
        if (node == NODE_HPM && has_hpm_port) {
            memcpy(out, &hpm_port_val, sizeof(u32));
            return (int)sizeof(u32);
        }
        return -1;
    }
    if (node == NODE_PHY && !strcmp(name, "port-type") && has_port_type) {
        memcpy(out, &port_type_val, sizeof(u32));
        return (int)sizeof(u32);
    }
    return -1;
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
    has_phy_port = has_drd_port = has_hpm_port = has_port_type = true;
    phy_port_val = drd_port_val = hpm_port_val = 1;
    port_type_val = 2;
}

static void check_predicate(const char *pc, const char *dc)
{
    assert(usb_atc0_usb2_capable(pc, dc));

    /* Mismatched, zero, or missing port-number on any node must refuse before HPM route. */
    hpm_port_val = 2;
    assert(!usb_atc0_usb2_capable(pc, dc));
    hpm_port_val = 1;
    drd_port_val = 3;
    assert(!usb_atc0_usb2_capable(pc, dc));
    drd_port_val = 1;
    phy_port_val = 0;
    drd_port_val = 0;
    hpm_port_val = 0;
    assert(!usb_atc0_usb2_capable(pc, dc));
    phy_port_val = drd_port_val = hpm_port_val = 1;
    has_hpm_port = false;
    assert(!usb_atc0_usb2_capable(pc, dc));
    has_hpm_port = true;
    has_drd_port = false;
    assert(!usb_atc0_usb2_capable(pc, dc));
    has_drd_port = true;
    has_phy_port = false;
    assert(!usb_atc0_usb2_capable(pc, dc));
    has_phy_port = true;

    /* Non-Type-C port-type or missing port-type must fail closed. */
    port_type_val = 6;
    assert(!usb_atc0_usb2_capable(pc, dc));
    has_port_type = false;
    assert(!usb_atc0_usb2_capable(pc, dc));
    has_port_type = true;
    port_type_val = 2;

    /* Disabled DRD, missing nodes, wrong compat, or NULL ADT must fail closed. */
    drd_disabled = true;
    assert(!usb_atc0_usb2_capable(pc, dc));
    drd_disabled = false;
    has_hpm = false;
    assert(!usb_atc0_usb2_capable(pc, dc));
    has_hpm = true;
    has_drd = false;
    assert(!usb_atc0_usb2_capable(pc, dc));
    has_drd = true;
    has_phy = false;
    assert(!usb_atc0_usb2_capable(pc, dc));
    has_phy = true;
    drd_compat = "usb-drd,wrong";
    assert(!usb_atc0_usb2_capable(pc, dc));
    drd_compat = dc;
    phy_compat = "atc-phy,wrong";
    assert(!usb_atc0_usb2_capable(pc, dc));
    phy_compat = pc;
    adt = NULL;
    assert(!usb_atc0_usb2_capable(pc, dc));
    adt = (void *)1;
}

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "t8142")) {
        reset(T8142, "atc-phy,t8142", "usb-drd,t8142");
        adt = NULL;
        assert(!usb2_target());
        adt = (void *)1;
        adt_walks = 0;
        assert(usb_cdc_t8142_usb2() && !usb_cdc_t8152_usb2() && usb2_target());
        unsigned first_walks = adt_walks;
        assert(first_walks > 0);
        /* Subsequent proxy polls must use the cached result without walking the ADT. */
        assert(usb_cdc_t8142_usb2() && !usb_cdc_t8152_usb2() && usb2_target());
        assert(adt_walks == first_walks);
        return 0;
    }
    if (argc == 2 && !strcmp(argv[1], "t8152")) {
        reset(T8152, "atc-phy,t8152", "usb-drd,t8152");
        adt_walks = 0;
        assert(usb_cdc_t8152_usb2() && !usb_cdc_t8142_usb2() && usb2_target());
        unsigned first_walks = adt_walks;
        assert(first_walks > 0);
        assert(usb_cdc_t8152_usb2() && !usb_cdc_t8142_usb2() && usb2_target());
        assert(adt_walks == first_walks);
        return 0;
    }
    if (argc == 2 && !strcmp(argv[1], "mismatch")) {
        reset(T8142, "atc-phy,t8142", "usb-drd,t8142");
        hpm_port_val = 2;
        assert(!usb_cdc_t8142_usb2() && !usb2_target());
        return 0;
    }

    reset(T8142, "atc-phy,t8142", "usb-drd,t8142");
    check_predicate("atc-phy,t8142", "usb-drd,t8142");

    reset(T8152, "atc-phy,t8152", "usb-drd,t8152");
    check_predicate("atc-phy,t8152", "usb-drd,t8152");
    return 0;
}
"""
    cfile = tmp_path / "usb_cdc_gate.c"
    exe = tmp_path / "usb_cdc_gate"
    cfile.write_text(source)
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", str(cfile), "-o", str(exe)], check=True)
    for mode in ([], ["t8142"], ["t8152"], ["mismatch"]):
        subprocess.run([str(exe), *mode], check=True)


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
#define ATC_ALT_MODE_TIMEOUT 2000000
#define ATC_PLUG_TIMEOUT 500000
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
static u32 reg_fail_mask;
static u64 port_reg_base[4];
static u64 port_reg_size[4];

static u64 now; /* us, passes only in mdelay() */
static u64 plug_at, dp_at; /* when the plugs of dp_connected_mask, and their DP state, show */
static u64 timeout_calculate(u32 us) { return now + us; }
static bool timeout_expired(u64 d) { return now >= d; }
static void mdelay(u32 ms) { now += (u64)ms * 1000; }
""" + decls + r"""
static void reset_port_regs(void)
{
    reg_fail_mask = 0;
    for (size_t i = 0; i < ARRAY_SIZE(atc_ports); i++) {
        port_reg_base[atc_ports[i].index] = atc_ports[i].base;
        port_reg_size[atc_ports[i].index] = 0x84000;
    }
}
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
    if (!a)
        return -1;
    for (size_t i = 0; i < ARRAY_SIZE(atc_ports); i++)
        if (!strcmp(p, atc_ports[i].phy_path) && (enabled_ports_mask & BIT(atc_ports[i].index))) {
            trace[0] = (int)atc_ports[i].index;
            return (int)(100 + atc_ports[i].index);
        }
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
    (void)a;
    if (!trace || strcmp(prop, "reg") || idx != 2)
        return -1;
    int port = trace[0];
    if (port < 0 || port >= 4 || (reg_fail_mask & BIT(port)))
        return -1;
    *base = port_reg_base[port];
    *size = port_reg_size[port];
    return 0;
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
        buf[0] = (dp_connected_mask & BIT(addr)) && now >= plug_at ? TPS6598X_STATUS_PLUG_PRESENT : 0;
        return 4;
    }
    if (reg == TPS6598X_REG_DATA_STATUS) {
        u32 v = (dp_connected_mask & BIT(addr)) && now >= dp_at ? (TPS6598X_DATA_DP_CONNECTION | TPS6598X_DATA_HPD_LEVEL) : 0;
        memcpy(buf, &v, 4);
        return 4;
    }
    return -1;
}
""" + function(atc, "static bool atc_data_is_dp_sink(") + function(
        atc, "static bool atc_port_matches_adt("
    ) + function(atc, "const char *atc_phy_find_port(") + r"""
int main(void)
{
    reset_port_regs();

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

    /* Wrong ATC register base: skips ATC1 without probing HPM1. */
    reset_port_regs();
    port_reg_base[1] ^= 0x10000ULL;
    probed_hpm_mask = 0;
    assert(atc_phy_find_port() == NULL);
    assert(probed_hpm_mask == BIT(0));

    /* Wrong ATC register size: skips ATC1 without probing HPM1. */
    reset_port_regs();
    port_reg_size[1] = 0x80000;
    probed_hpm_mask = 0;
    assert(atc_phy_find_port() == NULL);
    assert(probed_hpm_mask == BIT(0));

    /* Missing reg[2] entry: skips ATC1 without probing HPM1. */
    reset_port_regs();
    reg_fail_mask = BIT(1);
    probed_hpm_mask = 0;
    assert(atc_phy_find_port() == NULL);
    assert(probed_hpm_mask == BIT(0));

    /* No plug in any port: the search ends once the plugs are known, not at its limit. */
    reset_port_regs();
    enabled_ports_mask = BIT(0) | BIT(1) | BIT(3);
    dp_connected_mask = 0;
    now = 0;
    assert(atc_phy_find_port() == NULL && now == ATC_PLUG_TIMEOUT);

    /* A plug seen in time keeps its port until the DP state is there. */
    dp_connected_mask = BIT(3);
    now = 0;
    plug_at = 450000;
    dp_at = 1600000;
    found = atc_phy_find_port();
    assert(found && !strcmp(found, "/arm-io/atc-phy3") && now == dp_at);

    /* A plug without a display holds the search to its limit, as before. */
    now = 0;
    dp_at = UINT64_MAX;
    assert(atc_phy_find_port() == NULL && now == ATC_ALT_MODE_TIMEOUT);

    /* No matching ADT ports: fails closed without probing any HPM. */
    reset_port_regs();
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
