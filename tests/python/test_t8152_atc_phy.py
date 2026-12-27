# SPDX-License-Identifier: MIT
"""T8152 multi-port (ATC0/ATC1/ATC3) and 2-lane DP + USB3 PHY setup."""
from pathlib import Path
import re
import subprocess

SOURCE = Path(__file__).resolve().parents[2]


def function(text, signature):
    match = re.search(r"^" + re.escape(signature) + r"[^\n;]*\n\{", text, re.M)
    assert match, signature
    start = match.start()
    end, depth = text.index("{", start) + 1, 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


def test_t8152_atc_multiport_and_two_lane(tmp_path):
    src = (SOURCE / "src/dcp/atc_phy.c").read_text()

    harness = r"""
#include <assert.h>
#include <stdbool.h>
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
#define dprintf(...) do { } while (0)

#define TPS6598X_DATA_USB3_CONNECTION BIT(5)
#define TPS6598X_DATA_DP_CONNECTION   BIT(8)
#define TPS6598X_DATA_DP_SINK         BIT(9)
#define TPS6598X_DATA_HPD_LEVEL       BIT(15)
#define TPS6598X_DATA_TBT_CONNECTION  BIT(16)
#define TPS6598X_DATA_USB4_CONNECTION BIT(23)

typedef struct dptx_drive_settings {
    u32 voltage;
    u32 pre_emphasis;
    u32 format;
} dptx_drive_settings_t;

typedef struct atc_phy atc_phy_t;

#define ATC_CFG              0x60000
#define ATC_AON              0x1e00
#define ATC_XBAR             0x74000
#define ATC_CLKSW_SELECT     (ATC_CFG + 0x14)
#define ATC_CLKSW_ENABLE     (ATC_CFG + 0x18)
#define ATC_CLKSW_STATUS     (ATC_CFG + 0x1c)
#define ATC_CLKSW_PCLK1_MASK 0x1007
#define ATC_CLKSW_PCLK1_DP0  1
#define ATC_CLKSW_PCLK1_OFF  7
#define ATC_CLKSW_PCLK1_EN   BIT(1)
#define ATC_TIMEOUT          10000
#define ATC_SAVED_MAX        192

static void *adt;
static u32 mmio_phy[0x84000 / 4];
static bool mmio_written[0x84000 / 4];
static u32 mmio_dp_clock;
static u32 mmio_gates[4];
static u64 active_base;
static u64 active_gates[4];
static u64 active_dp_clock;

static void udelay(u32 us) { (void)us; }
static u64 timeout_calculate(u32 us) { (void)us; return 1; }
static bool timeout_expired(u64 d) { (void)d; return false; }

static u32 read32(u64 addr)
{
    if (addr >= active_base && addr < active_base + sizeof(mmio_phy)) {
        u32 off = (u32)(addr - active_base);
        if (off == ATC_CFG + 4)
            return mmio_phy[ATC_CFG / 4] & 3;
        if (off == ATC_CLKSW_STATUS)
            return mmio_phy[ATC_CLKSW_ENABLE / 4];
        if (off == ATC_XBAR + 0x800 || off == ATC_XBAR + 0x804 ||
            off == ATC_XBAR + 0x808 || off == ATC_XBAR + 0x818 ||
            off == ATC_XBAR + 0x81c || off == ATC_XBAR + 0x82c)
            return 0;
        return mmio_phy[off / 4];
    }
    if (addr == active_dp_clock)
        return mmio_dp_clock;
    if (addr == active_gates[1] + 0x80)
        return mmio_gates[1];
    if (addr == active_gates[1] + 0xbc)
        return 1;
    for (int i = 0; i < 4; i++)
        if (i != 1 && addr == active_gates[i])
            return mmio_gates[i];
    assert(!"unexpected read32");
    return 0;
}

static void write32(u64 addr, u32 val)
{
    if (addr >= active_base && addr < active_base + sizeof(mmio_phy)) {
        u32 off = (u32)(addr - active_base);
        mmio_phy[off / 4] = val;
        mmio_written[off / 4] = true;
        return;
    }
    if (addr == active_dp_clock) {
        mmio_dp_clock = val;
        return;
    }
    if (addr == active_gates[1] + 0x90) {
        mmio_gates[1] = val & 7;
        return;
    }
    for (int i = 0; i < 4; i++) {
        if (i != 1 && addr == active_gates[i]) {
            mmio_gates[i] = (val & ~0xf0u) | ((val & 0xfu) << 4);
            return;
        }
    }
    assert(!"unexpected write32");
}

static void set32(u64 addr, u32 bits) { write32(addr, read32(addr) | bits); }
static void clear32(u64 addr, u32 bits) { write32(addr, read32(addr) & ~bits); }
static void mask32(u64 addr, u32 clr, u32 set) { write32(addr, (read32(addr) & ~clr) | set); }
static int poll32(u64 addr, u32 mask, u32 want, u32 timeout)
{
    (void)timeout;
    return (read32(addr) & mask) == want ? 0 : -1;
}
static const void *adt_getprop(void *a, int node, const char *name, u32 *len)
{
    (void)a; (void)node; (void)name;
    if (len) *len = 0;
    return NULL;
}
"""

    check = r"""
static int atc_tunable_check(atc_phy_t *phy, unsigned int index, bool apply)
{
    (void)phy; (void)apply;
    assert(index < ARRAY_SIZE(tunables));
    assert(tunables[index].name && tunables[index].size);
    return 0;
}
"""

    decls = src[src.index("struct atc_port_desc {"):src.index("static int atc_tunable_check(")]
    decls = decls.replace("static const u32 gate_idle[] = {0x300, 6, 0x244, 0x244};",
                          "static const u32 gate_idle[] = {0x300, 6, 0x244, 0x244};\nstatic int atc_dp_stop(atc_phy_t *phy);")
    dp_setup = src[src.index("static const struct {\n    u32 offset, mask, value;\n} dp_setup[] = {"):
                   src.index("int atc_phy_set_link_rate(")]

    funcs = "".join(function(src, sig) for sig in (
        "static bool atc_dp_pma(",
        "static bool atc_dp_register(",
        "static const struct atc_port_desc *atc_port_by_path(",
        "static int atc_update(",
        "static int atc_psd_wait(",
        "static int atc_gates_restore(",
        "static int atc_gates_enable(",
        "static bool atc_data_is_dp_sink(",
        "static int atc_clock_write(",
        "static int atc_restore(",
        "static int atc_route_stop(",
        "static int atc_route_start(",
        "static int atc_dp_stop(",
        "int atc_phy_deactivate(",
        "int atc_phy_activate(",
        "int atc_phy_set_link_rate(",
        "int atc_phy_set_drive_settings(",
        "u32 atc_phy_dcp_output(",
        "u32 atc_phy_max_lanes(",
    ))

    main = r"""
static void run_two_lane_case(const char *path, u32 expected_idx, bool swap)
{
    const struct atc_port_desc *desc = atc_port_by_path(path);
    assert(desc && desc->index == expected_idx);

    memset(mmio_phy, 0, sizeof(mmio_phy));
    memset(mmio_written, 0, sizeof(mmio_written));
    mmio_phy[ATC_CFG / 4] = 4;
    mmio_dp_clock = 0x05000000;
    mmio_gates[0] = 0x300;
    mmio_gates[1] = 6;
    mmio_gates[2] = 0x244;
    mmio_gates[3] = 0x244;
    active_base = desc->base;
    memcpy(active_gates, desc->gates, sizeof(active_gates));
    active_dp_clock = 0x300020044ULL + (u64)desc->index * 8;

    atc_phy_t phy = {
        .desc = desc,
        .base = desc->base,
        .swap = swap,
        .lanes = 2,
        .dp_clock = active_dp_clock,
    };

    assert(atc_phy_dcp_output(&phy) == expected_idx);
    assert(atc_phy_max_lanes(&phy) == 2);
    assert(atc_phy_activate(&phy) == 0);
    assert((mmio_phy[0x4c / 4] & 0x1f) == (swap ? 0x11u : 0x10u));
    assert((mmio_phy[0x4c / 4] & 0x3ffe0) == 0x100u);

    /* Initial HBR, then retrain to HBR2 on 2 lanes. */
    assert(atc_phy_set_link_rate(&phy, 0x0a) == 0);
    assert(atc_phy_set_link_rate(&phy, 0x14) == 0);
    assert(phy.link_rate == 0x14);
    assert((mmio_phy[ATC_CLKSW_SELECT / 4] & ATC_CLKSW_PCLK1_MASK) == ATC_CLKSW_PCLK1_DP0);
    assert((mmio_phy[ATC_CLKSW_ENABLE / 4] & ATC_CLKSW_PCLK1_EN) == ATC_CLKSW_PCLK1_EN);

    /* Drive settings: 2 lanes accepted at HBR2, 3 lanes rejected. */
    dptx_drive_settings_t ds[3] = {{1, 1, 0}, {2, 0, 0}, {0, 0, 0}};
    assert(atc_phy_set_drive_settings(&phy, ds, 2) == 0);
    assert(atc_phy_set_drive_settings(&phy, ds, 3) == -1);

    /* The USB3 PMA must never be touched during 2-lane DP setup. */
    u32 usb_start = swap ? 0xc000 : 0x3000;
    u32 usb_end = swap ? 0x15000 : 0xc000;
    for (u32 off = usb_start; off < usb_end; off += 4)
        assert(!mmio_written[off / 4]);

    assert(atc_phy_deactivate(&phy) == 0);
    assert((mmio_phy[ATC_CLKSW_ENABLE / 4] & ATC_CLKSW_PCLK1_EN) == 0);
}

/* Stage 1 leaves USB_AON on for the USB of ATC1 and ATC3. */
static void run_usb_aon_case(const char *path)
{
    const struct atc_port_desc *desc = atc_port_by_path(path);
    atc_phy_t phy = {.desc = desc, .base = desc->base, .lanes = 4};

    memset(mmio_phy, 0, sizeof(mmio_phy));
    mmio_phy[ATC_CFG / 4] = 4;
    active_base = desc->base;
    memcpy(active_gates, desc->gates, sizeof(active_gates));
    memcpy(mmio_gates, gate_idle, sizeof(mmio_gates));
    /* On before: shared, and still on afterwards. The rest is switched as usual. */
    mmio_gates[0] = 0x3ff;
    assert(atc_phy_activate(&phy) == 0);
    assert(mmio_gates[0] == 0x3ff && !mmio_gates[1] && (mmio_gates[2] & 0xf0) == 0xf0);
    assert(atc_phy_deactivate(&phy) == 0);
    assert(mmio_gates[0] == 0x3ff && mmio_gates[1] == 6 && mmio_gates[2] == 0x244);
    /* Off before: off again. */
    mmio_gates[0] = 0x300;
    assert(atc_phy_activate(&phy) == 0);
    assert((mmio_gates[0] & 0xf0) == 0xf0);
    assert(atc_phy_deactivate(&phy) == 0);
    assert(!(mmio_gates[0] & 0xf0));
    /* Any other state of it, and a display part that is on, belong to someone else. */
    mmio_gates[0] = 0x344;
    assert(atc_phy_activate(&phy) == -1 && mmio_gates[0] == 0x344);
    mmio_gates[0] = 0x3ff;
    mmio_gates[1] = 0;
    assert(atc_phy_activate(&phy) == -1 && mmio_gates[0] == 0x3ff && !mmio_gates[1]);
}

int main(void)
{
    /* Port descriptors. */
    assert(atc_port_by_path("/arm-io/atc-phy3")->index == 3);
    assert(atc_port_by_path("/arm-io/atc-phy1")->index == 1);
    assert(atc_port_by_path("/arm-io/atc-phy0")->index == 0);
    assert(!atc_port_by_path("/arm-io/atc-phy2"));

    /* DP sink filtering: require HPD_LEVEL so empty USB-C HDMI hubs/dongles
     * without an attached sink are skipped; reject USB4/TBT/DP sink ports. */
    assert(atc_data_is_dp_sink(TPS6598X_DATA_DP_CONNECTION | TPS6598X_DATA_HPD_LEVEL));
    assert(atc_data_is_dp_sink(TPS6598X_DATA_DP_CONNECTION | TPS6598X_DATA_HPD_LEVEL |
                               TPS6598X_DATA_USB3_CONNECTION));
    assert(!atc_data_is_dp_sink(TPS6598X_DATA_DP_CONNECTION));
    assert(!atc_data_is_dp_sink(TPS6598X_DATA_DP_CONNECTION | TPS6598X_DATA_USB3_CONNECTION));
    assert(!atc_data_is_dp_sink(TPS6598X_DATA_DP_CONNECTION | TPS6598X_DATA_HPD_LEVEL |
                                TPS6598X_DATA_USB4_CONNECTION));
    assert(!atc_data_is_dp_sink(TPS6598X_DATA_DP_CONNECTION | TPS6598X_DATA_HPD_LEVEL |
                                TPS6598X_DATA_TBT_CONNECTION));
    assert(!atc_data_is_dp_sink(TPS6598X_DATA_DP_CONNECTION | TPS6598X_DATA_HPD_LEVEL |
                                TPS6598X_DATA_DP_SINK));
    assert(!atc_data_is_dp_sink(TPS6598X_DATA_USB3_CONNECTION));

    run_two_lane_case("/arm-io/atc-phy1", 1, false);
    run_two_lane_case("/arm-io/atc-phy1", 1, true);
    run_two_lane_case("/arm-io/atc-phy0", 0, false);
    run_two_lane_case("/arm-io/atc-phy3", 3, true);
    run_usb_aon_case("/arm-io/atc-phy1");
    run_usb_aon_case("/arm-io/atc-phy3");

    puts("ok");
    return 0;
}
"""

    source = harness + decls + check + dp_setup + funcs + main
    exe = tmp_path / "t8152_atc_phy"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o",
                    str(exe)], input=source, text=True, check=True)
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout
    assert out.endswith("ok\n")
