# SPDX-License-Identifier: GPL-2.0-only
"""Run the production PCIe initializer against a fail-closed MMIO model.

The model checks that T8140 skips both PHY IP groups after the shared PHY
clock/reset handshake, then reaches common clock mode, RC readiness and port
bring-up. It also checks that T8132 still applies both groups. APPCLK, port
PHY and RUN prerequisites are checked at ECAM access. The model does not
qualify the T8140 reset bit on hardware.
"""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc


@pytest.mark.parametrize("stage2", [False, True], ids=["stage1", "esp-stage2"])
def test_t8140_sequence(tmp_path, stage2):
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/pcie_port.h").read_text() + (repo / "src/pcie.c").read_text()
    source = "\n".join(line for line in source.splitlines()
                       if not line.startswith("#include"))
    harness = r'''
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
#define BIT(n) (1UL << (n))
#define GENMASK(h, l) ((BIT((h) + 1) - 1) & ~(BIT(l) - 1))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define FIELD_PREP(f, v) (((v) * ((f) & -(f))) & (f))
#define T8140 0x8140
#define T6050 0x6050
#define T8142 0x8142
#define ADT_GETPROP(a, n, p, v) adt_getprop_copy(a, n, p, v, sizeof(*(v)))
static void *adt;
static int chip_id = T8140;
static const char *controller_compat = "apcie,t8140";
static u64 regs[][2] = {
    {0x1cb0000000, 0x10000000}, {0x394000000, 0x4000},
    {0x397000000, 0x40000}, {0x397040000, 0x28000},
    {0x396000000, 0x1000000}, {0x395046200, 0x4000}, {0x395044000, 0x4000},
    {0x390028000, 0x8000}, {0x39003c000, 0x4000}, {0x397020000, 0x4000},
    {0x390024000, 0x4000}, {0x390048000, 0x4000}, {0x390044000, 0x4000},
    {0x391028000, 0x8000}, {0x39103c000, 0x4000}, {0x397024000, 0x4000},
    {0x391024000, 0x4000}, {0x391048000, 0x4000}, {0x391044000, 0x4000},
    {0x392028000, 0x8000}, {0x39203c000, 0x4000}, {0x397028000, 0x4000},
    {0x392024000, 0x4000}, {0x392048000, 0x4000}, {0x392044000, 0x4000},
};
#define PHY 0x397008000ULL
#define PORT_PHY 0x397020000ULL
#define PORT 0x390028000ULL
#define ECAM 0x1cb0000000ULL
static int powered, accesses, polls, fail_poll, invalid_adt, stuck_reset;
static int reset_delay, pll, auspma, port_run, fail_tunable;
static int common_mode, rc_ready, port_tunables;
static int bad_common;
static u32 reg_len_override;
/* pci-bridge0's apcie-port and reg (phys.hi first), each with its length; 0 is absent. */
static u32 bridge_port, bridge_port_len, bridge_reg[5], bridge_reg_len;
static u32 phy_ctrl, port_ctrl, appclk;
/* /arm-io/ans, and whether it has nvme-secure-bar (an ANS on the APCIe block) */
static int ans_present, ans_secure_bar;
/* The RC window's word at +4, and how often it was read and written */
#define RC_MISC 0x394000004ULL
static u32 rc_misc;
static int rc_misc_reads, rc_misc_writes;
/* The host's lane-cfg, -1 for a tree without one */
static int lane_cfg;
static int adt_path_offset(const void *a, const char *path)
{
    if (!strcmp(path, "/arm-io/apcie")) return 1;
    if (!strcmp(path, "/arm-io/apcie/pci-bridge0")) return 2;
    if (!strcmp(path, "/arm-io/ans") && ans_present) return 3;
    return -1;
}
static const void *adt_get_property(const void *a, int node, const char *prop)
{
    return node == 3 && !strcmp(prop, "nvme-secure-bar") && ans_secure_bar ? &ans_secure_bar
                                                                           : NULL;
}
static int adt_path_offset_trace(const void *a, const char *path, int *trace)
{
    trace[0] = adt_path_offset(a, path);
    return trace[0];
}
static bool adt_is_compatible(const void *a, int node, const char *compat)
{
    return !strcmp(compat, node == 1 ? controller_compat : "apcie-bridge");
}
static const void *adt_getprop(const void *a, int node, const char *prop, u32 *len)
{
    if (node == 1 && !strcmp(prop, "compatible")) {
        if (len) *len = strlen(controller_compat) + 1;
        return controller_compat;
    }
    if (node == 2 && !strcmp(prop, "reg")) {
        if (len) *len = bridge_reg_len;
        return bridge_reg_len ? bridge_reg : NULL;
    }
    if (!strcmp(prop, "apcie-common-tunables")) return bad_common ? regs : NULL;
    if (len) *len = reg_len_override ? reg_len_override : sizeof(regs);
    return regs;
}
static int adt_getprop_copy(const void *a, int node, const char *prop, void *out, size_t len)
{
    assert(len == 4);
    if (!strcmp(prop, "#ports")) *(u32 *)out = 3;
    else if (!strcmp(prop, "maximum-link-speed")) *(u32 *)out = 2;
    /* Absent, or not the size asked for, is a miss, as in adt_getprop_copy. */
    else if (!strcmp(prop, "apcie-port") && node == 2 && bridge_port_len == len)
        *(u32 *)out = bridge_port;
    else if (!strcmp(prop, "lane-cfg") && node == 1 && lane_cfg >= 0)
        *(u32 *)out = lane_cfg;
    else return -1;
    return 4;
}
static int adt_get_reg(const void *a, int *path, const char *prop, int i, u64 *base, u64 *size)
{
    assert(i >= 0 && i < (int)ARRAY_SIZE(regs));
    *base = regs[i][0];
    if (size) *size = regs[i][1];
    return 0;
}
static int adt_first_child_offset(const void *a, int node) { return -1; }
static int tunables_validate_local(const char *path, const char *prop, u64 span)
{
    assert(!powered);
    if (invalid_adt) return -1;
    if (!strcmp(prop, "apcie-common-tunables") && span < 0x100) return -1;
    if (!strcmp(prop, "apcie-config-tunables") && span < 0x5000) return -1;
    return 0;
}
static int pmgr_adt_power_enable(const char *path) { powered++; return 0; }
/* T6050 hardware is outside this T8140/T8132 MMIO model. */
static int pcie_t6050_init(void) { abort(); }
/* ANS's storage gates (T6050, T8142): each step recorded, "name+" on and "name-" off. */
static char steps[512];
static const char *fail_step;
static int pmgr_power_steps(int die, const char *name, bool on)
{
    assert(die == 0 && (chip_id == T6050 || chip_id == T8142));
    snprintf(steps + strlen(steps), sizeof(steps) - strlen(steps), "%s%c ", name, on ? '+' : '-');
    return fail_step && !strcmp(name, fail_step) ? -1 : 0;
}
static const char *gate_off, *gate_forced;
static int pmgr_power_is_on(int die, const char *name)
{
    assert(die == 0);
    return !gate_off || strcmp(name, gate_off);
}
static int pmgr_power_is_auto(int die, const char *name)
{
    assert(die == 0);
    return !gate_forced || strcmp(name, gate_forced);
}
/*
 * pcie_fdt.c's answer for the tree kboot hands over: the ADT controller whose host the OS says it
 * brings back after a sleep (Linux's T6030 sleep controller, apple,pcie-host), and the paths asked.
 */
static const char *os_restored_path;
static char asked[256];
static bool pcie_os_restores_host_fdt(void *dt, const char *path)
{
    assert(dt == &asked);
    snprintf(asked + strlen(asked), sizeof(asked) - strlen(asked), "%s ", path);
    return os_restored_path && !strcmp(path, os_restored_path);
}
static int pmgr_adt_power_disable_index(const char *path, int i) { assert(0); return -1; }
static int pmgr_adt_power_disable_under(const char *path, const char *name) { assert(0); return -1; }
static void access_mmio(u64 addr)
{
    assert(powered);
    accesses++;
    if (addr >= ECAM && addr < ECAM + 0x10000000)
        assert(common_mode && rc_ready && port_tunables && port_run &&
               (appclk & 1) && (port_ctrl & 0xf) == 0xf && !(port_ctrl & 0x10));
}
static u32 read32(u64 addr)
{
    access_mmio(addr);
    if (addr == PHY) return phy_ctrl;
    /* RUN_EN and RUN_EN2: ANS runs on the PHY, as on every boot this models. */
    if (addr == PHY + 4) return 0x11;
    if (addr == PORT_PHY) return port_ctrl;
    if (addr == PORT + 0x800) return appclk;
    if (addr == RC_MISC) {
        rc_misc_reads++;
        return rc_misc;
    }
    return 0;
}
static void write32(u64 addr, u32 val)
{
    access_mmio(addr);
    if (addr == RC_MISC) {
        rc_misc_writes++;
        rc_misc = val;
    }
    if (addr == PHY || addr == PORT_PHY) {
        u32 *ctrl = addr == PHY ? &phy_ctrl : &port_ctrl;
        if ((*ctrl & 0x10) && !(val & 0x10)) assert((*ctrl & 0xf) == 0xf);
        if (addr == PORT_PHY) assert(appclk & 1);
        if (stuck_reset && addr == PHY) val |= 0x10;
        *ctrl = val | ((val & 3) << 2);
    }
    if (addr == PORT + 0x800) appclk = val;
    if (addr == 0x394000050ULL || addr == 0x394000054ULL) {
        assert(common_mode);
        if (addr == 0x394000050ULL) rc_ready = 1;
    }
}
static void set32(u64 addr, u32 val) { write32(addr, read32(addr) | val); }
static void clear32(u64 addr, u32 val) { write32(addr, read32(addr) & ~val); }
static void mask32(u64 addr, u32 mask, u32 val)
{
    if (addr == 0x397004000ULL) {
        assert((phy_ctrl & 0xf) == 0xf && !(phy_ctrl & 0x10) && reset_delay >= 1);
        common_mode = 1;
    }
    write32(addr, (read32(addr) & ~mask) | val);
}
static void mask16(u64 addr, u16 mask, u16 val) { mask32(addr, mask, val); }
static void udelay(int us) { if (!(phy_ctrl & 0x10)) reset_delay += us; }
static int poll32(u64 addr, u32 mask, u32 target, int timeout)
{
    assert(timeout > 0 && timeout <= 250000);
    polls++;
    if (polls == fail_poll) return -1;
    if (addr == PHY || addr == PORT_PHY) return (read32(addr) & mask) != target;
    access_mmio(addr);
    if (addr == PORT + 0x804) { assert(port_tunables); port_run = 1; }
    return 0;
}
static int tunables_apply_local_addr(const char *path, const char *prop, uintptr_t base)
{
    if (strstr(prop, "phy-ip-")) {
        assert(base == 0x397040000);
        assert(chip_id != T8140 && !common_mode);
        assert((phy_ctrl & 0xf) == 0xf && !(phy_ctrl & 0x10) && reset_delay >= 1);
        if (strstr(prop, "-pll-")) { assert(!auspma); pll++; }
        else { assert(pll == 1); auspma++; }
        access_mmio(base + (strstr(prop, "-pll-") ? 0x90 : 0xa000));
    } else {
        if (!strcmp(prop, "apcie-config-tunables")) {
            assert(rc_ready && common_mode);
            port_tunables = 1;
        }
        access_mmio(base);
    }
    return fail_tunable && strstr(prop, "phy-ip-pll") ? -1 : 0;
}
static int tunables_apply_local(const char *path, const char *prop, u32 index)
{
    return tunables_apply_local_addr(path, prop, regs[index][0]);
}
''' + source + r'''
static void reset_model(void)
{
    memset(controllers, 0, sizeof(controllers));
    pcie_initialized = false;
    chip_id = T8140;
    controller_compat = "apcie,t8140";
    powered = accesses = polls = fail_poll = invalid_adt = stuck_reset = 0;
    reset_delay = pll = auspma = port_run = fail_tunable = 0;
    common_mode = rc_ready = port_tunables = 0;
    bad_common = 0;
    reg_len_override = 0;
    /* As on T8132 (J604): pci-bridge0 has apcie-port 0 and no reg. */
    bridge_port = 0;
    bridge_port_len = 4;
    memset(bridge_reg, 0, sizeof(bridge_reg));
    bridge_reg_len = 0;
    regs[1][1] = 0x4000;
    regs[7][1] = 0x8000;
    phy_ctrl = port_ctrl = 0x10;
    appclk = 0;
    ans_present = 1;
    ans_secure_bar = 0;
    rc_misc = 0;
    rc_misc_reads = rc_misc_writes = 0;
    lane_cfg = -1;
    pcie_set_os_restores_apcie(false);
    os_restored_path = NULL;
    asked[0] = 0;
}
/* A system sleep: the hardware loses its state, aura's memory keeps controllers[]. */
static void power_cycle(void)
{
    powered = common_mode = rc_ready = port_tunables = 0;
    reset_delay = pll = auspma = port_run = 0;
    phy_ctrl = port_ctrl = 0x10;
    appclk = 0;
}
static void expect_failure(void)
{
    assert(pcie_init() == -1);
    assert(!pcie_initialized && !controllers[APCIE].initialized);
    int before = accesses;
    assert(pcie_init() == -1);
    assert(accesses == before && powered == 1);
}
int main(void)
{
    reset_model();
    assert(pcie_init() == 0);
    assert(pll == 0 && auspma == 0 && common_mode && rc_ready &&
           port_tunables && port_run && controllers[APCIE].active_ports == 1);
    int total_polls = polls, before = accesses;
    assert(total_polls >= 8);
    assert(pcie_init() == 0 && accesses == before);
    for (int i = 1; i <= total_polls; i++) {
        reset_model();
        fail_poll = i;
        expect_failure();
        assert(pll == 0 && auspma == 0);
    }
    reset_model();
    stuck_reset = 1;
    expect_failure();
    assert(pll == 0 && auspma == 0);
    reset_model();
    fail_tunable = 1;
    assert(pcie_init() == 0 && pll == 0 && auspma == 0 && port_run);
    reset_model();
    invalid_adt = 1;
    assert(pcie_init() == 1 && powered == 0 && accesses == 0);
    reset_model();
    reg_len_override = sizeof(regs) - 16;
    assert(pcie_init() == 1 && powered == 0 && accesses == 0);
    reset_model();
    bad_common = 1;
    regs[1][1] = 0x5c;
    assert(pcie_init() == 1 && powered == 0 && accesses == 0);
    reset_model();
    regs[7][1] = 0x4000;
    assert(pcie_init() == 1 && powered == 0 && accesses == 0);
    reset_model();
    chip_id = 0x8132;
    controller_compat = "apcie,t8132";
    assert(pcie_init() == 0 && pll == 1 && auspma == 1 && port_run);
    reset_model();
    chip_id = 0x8132;
    controller_compat = "apcie,t8132";
    fail_tunable = 1;
    assert(pcie_init() == -1 && pll == 1 && auspma == 0 && !port_run);

    /*
     * After a system sleep: the controller that came up at boot comes up again from the node it
     * came up from, with the same MMIO accesses and polls, and nothing else is tried. A step that
     * fails fails the whole bring-up; with nothing up at boot there is nothing to bring back.
     */
    reset_model();
    chip_id = 0x8132;
    controller_compat = "apcie,t8132";
    rc_misc = 0x5;
    assert(pcie_init() == 0 && !strcmp(controllers[APCIE].up_path, "/arm-io/apcie"));
    assert(!controllers[APCIE_GE0].up_path && !controllers[APCIE_GE1].up_path);
    /* Boot writes the RC word without reading it, as it always has. */
    assert(rc_misc == 0 && rc_misc_reads == 0 && rc_misc_writes == 1);
    /* Replayed: no tables for the OS and an ANS off the APCIe block (T8103). */
    assert(pcie_needs_sleep_reinit());
    int boot_accesses = accesses, boot_polls = polls;
    power_cycle();
    /* Left clear by the sleep: read, not written. */
    assert(pcie_reinit_after_sleep() == 0 && pcie_initialized && port_run);
    assert(controllers[APCIE].initialized && controllers[APCIE].active_ports == 1);
    assert(rc_misc_reads == 1 && rc_misc_writes == 1);
    assert(accesses == 2 * boot_accesses && polls == 2 * boot_polls);
    /* Left set: read, then cleared. */
    power_cycle();
    rc_misc = 0x5;
    assert(pcie_reinit_after_sleep() == 0 && rc_misc == 0);
    assert(rc_misc_reads == 2 && rc_misc_writes == 2);
    /* A tree that says 0 is the same as one that says nothing. */
    reset_model();
    chip_id = 0x8132;
    controller_compat = "apcie,t8132";
    rc_misc = 0x5;
    lane_cfg = 0;
    assert(pcie_init() == 0 && rc_misc == 0 && rc_misc_writes == 1);
    /* The iMacs' 2 is written at boot, and after a sleep only if the sleep lost it. */
    reset_model();
    chip_id = 0x8132;
    controller_compat = "apcie,t8132";
    lane_cfg = 2;
    assert(pcie_init() == 0 && rc_misc == 2 && rc_misc_reads == 0 && rc_misc_writes == 1);
    power_cycle();
    assert(pcie_reinit_after_sleep() == 0 && rc_misc == 2 && rc_misc_writes == 1);
    power_cycle();
    rc_misc = 0;
    assert(pcie_reinit_after_sleep() == 0 && rc_misc == 2 && rc_misc_writes == 2);
    /* Not replayed: an OS that got the tables, an ANS on the APCIe block, or no ANS. */
    pcie_set_os_restores_apcie(true);
    assert(!pcie_needs_sleep_reinit());
    pcie_set_os_restores_apcie(false);
    ans_secure_bar = 1;
    assert(!pcie_needs_sleep_reinit() && !pcie_sleep_reinit_possible());
    ans_secure_bar = 0;
    ans_present = 0;
    assert(!pcie_needs_sleep_reinit() && !pcie_sleep_reinit_possible());
    ans_present = 1;
    assert(pcie_needs_sleep_reinit());
    power_cycle();
    fail_poll = polls + 1;
    assert(pcie_reinit_after_sleep() == -1 && !pcie_initialized);
    /*
     * A host the OS brings back itself (J516s: Linux's T6030 sleep controller names it in
     * apple,pcie-host and restores the complex in its own wake) is not replayed: no power, no
     * MMIO, so the OS finds it as its sleep left it. Only controllers that came up are asked
     * about; the answer is the tree's, taken again each time kboot hands one over. With the host
     * the OS's, nothing is left to replay, and the wake step doesn't run.
     */
    reset_model();
    chip_id = 0x8132;
    controller_compat = "apcie,t8132";
    assert(pcie_init() == 0);
    os_restored_path = "/arm-io/apcie";
    pcie_set_os_restores_hosts(&asked);
    assert(!strcmp(asked, "/arm-io/apcie "));
    assert(pcie_sleep_reinit_possible() && !pcie_needs_sleep_reinit());
    power_cycle();
    boot_accesses = accesses;
    boot_polls = polls;
    assert(pcie_reinit_after_sleep() == -1);
    assert(accesses == boot_accesses && polls == boot_polls && powered == 0);
    /* Another tree, with no such claim (J313): replayed again, as before. */
    os_restored_path = NULL;
    asked[0] = 0;
    pcie_set_os_restores_hosts(&asked);
    assert(!strcmp(asked, "/arm-io/apcie ") && pcie_needs_sleep_reinit());
    assert(pcie_reinit_after_sleep() == 0 && powered == 1 && port_run);
    /* A claim on a host that didn't come up here changes nothing. */
    os_restored_path = "/arm-io/apcie-ge0";
    asked[0] = 0;
    pcie_set_os_restores_hosts(&asked);
    assert(!strcmp(asked, "/arm-io/apcie ") && pcie_needs_sleep_reinit());
    /*
     * Two controllers up, the OS's claim on one: the other is still replayed, alone. (This model
     * has no /arm-io/apcie-ge0 node, so its replay stops before any MMIO and fails.)
     */
    controllers[APCIE_GE0].up_path = "/arm-io/apcie-ge0";
    os_restored_path = "/arm-io/apcie";
    asked[0] = 0;
    pcie_set_os_restores_hosts(&asked);
    assert(!strcmp(asked, "/arm-io/apcie /arm-io/apcie-ge0 "));
    assert(pcie_needs_sleep_reinit());
    power_cycle();
    boot_accesses = accesses;
    assert(pcie_reinit_after_sleep() == -1 && accesses == boot_accesses && powered == 0);
    assert(!pcie_initialized);

    reset_model();
    assert(pcie_reinit_after_sleep() == -1 && accesses == 0);
    /*
     * PCIe up without a controller set up here (T6050's own bring-up): nothing to replay, even
     * with no tables handed over and an ANS off the APCIe block.
     */
    pcie_initialized = true;
    assert(pcie_sleep_reinit_possible() && !pcie_needs_sleep_reinit());

    /*
     * ANS through its storage gates alone: no APCIe block power or MMIO, so the GP ports (N1 on
     * T8142) stay as they are. T8142: AppleT8142PCIe's storage half, on in ADT order.
     */
    reset_model();
    chip_id = T8142;
    assert(pcie_ans_power_off() == 0);
    assert(!strcmp(steps, "ST0_AUS5- ST0_AUS5_AON- APCIE_SYS_ST- APCIE_ST- ANS- "));
    steps[0] = 0;
    assert(pcie_ans_power_on() == 0);
    assert(!strcmp(steps, "ANS+ APCIE_ST+ APCIE_SYS_ST+ ST0_AUS5_AON+ ST0_AUS5+ "));
    assert(powered == 0 && accesses == 0);
    /* With ANS running, only a forced-on gate is touched, and one that fails is reported. */
    steps[0] = 0;
    gate_forced = "APCIE_ST";
    assert(pcie_ans_power_auto() == 0 && !strcmp(steps, "APCIE_ST+ "));
    fail_step = "APCIE_ST";
    assert(pcie_ans_power_auto() == -1);
    fail_step = gate_forced = NULL;
    /* A gate that doesn't move stops the sequence there. */
    steps[0] = 0;
    fail_step = "APCIE_SYS_ST";
    assert(pcie_ans_power_off() == -1);
    assert(!strcmp(steps, "ST0_AUS5- ST0_AUS5_AON- APCIE_SYS_ST- "));
    fail_step = NULL;
    reset_model();
    chip_id = T6050;
    steps[0] = 0;
    assert(pcie_ans_power_off() == 0);
    assert(!strcmp(steps, "APHY_ST0_AUS5- APHY_ST0_AUS5_A- APHY_ST1_AUS5- APHY_ST1_AUS5_A- "
                          "APCIE_SYS_ST1- APCIE_SYS_ST0- ANS- "));
    steps[0] = 0;
    assert(pcie_ans_power_on() == 0);
    assert(!strcmp(steps, "ANS+ APCIE_SYS_ST0+ APCIE_SYS_ST1+ APHY_ST0_AUS5_A+ APHY_ST1_AUS5_A+ "
                          "APHY_ST0_AUS5+ APHY_ST1_AUS5+ "));
    assert(powered == 0 && accesses == 0);
    /* With ANS running: only a gate that is on and not automatic is touched, as iBoot's ANS. */
    steps[0] = 0;
    assert(pcie_ans_power_auto() == 0 && !strcmp(steps, ""));
    gate_forced = "ANS";
    assert(pcie_ans_power_auto() == 0 && !strcmp(steps, "ANS+ "));
    steps[0] = 0;
    gate_off = "ANS";
    assert(pcie_ans_power_auto() == 0 && !strcmp(steps, ""));
    gate_off = gate_forced = NULL;
    assert(powered == 0 && accesses == 0);

    /*
     * Stage 2 kernel handoff on apcie,t8142: selected by the enumerated block
     * compatible (not chip_id), skips generic whole-block init without logging
     * "Unsupported compatible" or probing absent apcie0/ge0/ge1 nodes, and
     * leaves pcie_initialized false and hardware untouched.
     */
    reset_model();
    chip_id = T8142;
    controller_compat = "apcie,t8142";
    ans_present = 1;
    ans_secure_bar = 1;
    printf("t8142 case 0\n");
    assert(pcie_init() == 1 && !pcie_initialized && powered == 0 && accesses == 0);
    assert(!pcie_needs_sleep_reinit());
    /* Same block compatible under another chip_id proves no chip_id gating. */
    reset_model();
    chip_id = 0x8132;
    controller_compat = "apcie,t8142";
    printf("t8142 case 1\n");
    assert(pcie_init() == 1 && !pcie_initialized && powered == 0 && accesses == 0);
    /* A genuinely unknown compatible still logs Unsupported compatible and fails. */
    reset_model();
    chip_id = 0x8132;
    controller_compat = "apcie,unknown";
    printf("t8142 case 2\n");
    assert(pcie_init() == -1 && !pcie_initialized && powered == 0 && accesses == 0);

    /*
     * The bridge check: apcie-port first, else reg's device number, else one "has neither"
     * line. Port 0 is set up the same way in each case; the lines are checked below.
     */
    static const struct {
        u32 port, port_len, phys_hi, reg_len;
    } bridges[] = {
        {0, 4, 0, 0},       /* apcie-port 0, no reg (T8132): silent */
        {1, 4, 0, 0},       /* apcie-port 1 */
        {0, 4, 0x1000, 20}, /* apcie-port 0 is read before reg's device 2: silent */
        {0, 0, 0, 20},      /* no apcie-port, reg device 0: silent */
        {0, 0, 0x1000, 20}, /* no apcie-port, reg device 2 */
        {0, 2, 0, 0},       /* a 2-byte apcie-port is a miss, and no reg */
        {0, 0, 0, 2},       /* no apcie-port, a 2-byte reg */
        {0, 0, 0, 0},       /* neither */
    };
    int first_accesses = 0, first_polls = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(bridges); i++) {
        reset_model();
        chip_id = 0x8132;
        controller_compat = "apcie,t8132";
        bridge_port = bridges[i].port;
        bridge_port_len = bridges[i].port_len;
        bridge_reg[0] = bridges[i].phys_hi;
        bridge_reg_len = bridges[i].reg_len;
        printf("bridge case %u\n", i);
        assert(pcie_init() == 0 && pll == 1 && auspma == 1 && port_run);
        /* The same MMIO accesses and polls whatever the bridge carries. */
        if (!i) {
            first_accesses = accesses;
            first_polls = polls;
        }
        assert(accesses == first_accesses && polls == first_polls);
    }
    return 0;
}
'''
    if stage2:
        harness = "#define ESP_STAGE2 1\n" + harness
    binary = tmp_path / "pcie-sequence"
    subprocess.run(
        [*host_cc(), "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
         "-x", "c", "-", "-o", str(binary)],
        input=harness, text=True, check=True,
    )
    out = subprocess.run([str(binary)], check=True, capture_output=True,
                         text=True).stdout
    bridge = "pcie: /arm-io/apcie/pci-bridge0 has "
    lines = [line for line in out.splitlines()
             if line.startswith(("bridge case ", bridge))]
    neither = bridge + "neither apcie-port nor reg"
    assert lines == [
        "bridge case 0",
        "bridge case 1", bridge + "apcie-port 1",
        "bridge case 2",
        "bridge case 3",
        "bridge case 4", bridge + "reg device 2",
        "bridge case 5", neither,
        "bridge case 6", neither,
        "bridge case 7", neither,
    ]
    t8142_lines = []
    in_t8142 = False
    for line in out.splitlines():
        if line == "t8142 case 0":
            in_t8142 = True
        elif line == "bridge case 0":
            in_t8142 = False
        if in_t8142:
            t8142_lines.append(line)
    skip_msg = (
        "pcie: /arm-io/apcie (apcie,t8142) uses storage-gate and kernel handoff; "
        "skipping generic init"
    )
    assert t8142_lines == [
        "t8142 case 0",
        skip_msg,
        "t8142 case 1",
        skip_msg,
        "t8142 case 2",
        'pcie: Unsupported compatible: "apcie,unknown"',
        "pcie: Error getting node /arm-io/apcie0",
        "pcie: Error getting node /arm-io/apcie-ge0",
        "pcie: Error getting node /arm-io/apcie-ge1",
    ]
