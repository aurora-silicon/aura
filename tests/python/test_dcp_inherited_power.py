# SPDX-License-Identifier: MIT
"""A DCP the boot loader started keeps its CPU domain's power state.

iBoot leaves an external DCP it started with its CPU domain targeted on and AUTO_ENABLE set, the
hardware gating it while the controller idles (a J775c's DISPEXT0_CPU reads 0x1404024f). Writing
that power state register raises an asynchronous SError, so dcp_init() must neither power the
domain up through pmgr nor reset it. A domain left off is still powered up and reset as before.

These compile the real dcp_init() and pmgr_power_is_auto() against small stand-ins.
"""
from pathlib import Path
import os
import re
import subprocess

REPO = Path(os.environ.get("AURA_DCP_SOURCE", Path(__file__).resolve().parents[2]))


def definition(source, name):
    match = re.search(r"^\w[\w *]*?\b" + name + r"\([^;]*?\)\s*\{", source, re.M | re.S)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


def compile_and_run(tmp_path, name, source):
    binary = tmp_path / name
    subprocess.run(
        ["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
         "-Wno-unused-function", "-x", "c", "-", "-o", str(binary)],
        input=source, text=True, check=True,
    )
    subprocess.run([str(binary)], check=True)


PRELUDE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (1U << (n))
#define GENMASK(h, l) (((~0U) << (l)) & (~0U >> (31 - (h))))
#define FIELD_GET(m, v) (((v) & (m)) >> __builtin_ctz(m))
#define PMGR_AUTO_ENABLE BIT(28)
#define PMGR_PS_ACTUAL GENMASK(7, 4)
#define PMGR_PS_TARGET GENMASK(3, 0)
#define PMGR_PS_ACTIVE 0xf
'''


def test_auto_enabled_domain_is_recognised(tmp_path):
    pmgr = (REPO / "src/pmgr.c").read_text()
    harness = PRELUDE + r'''
static u32 word;
static uintptr_t pmgr_psreg_by_name(int die, const char *name)
{
    return strcmp(name, "DISPEXT0_CPU") ? 0 : 0x280600278;
}
static u32 read32(uintptr_t addr) { assert(addr == 0x280600278); return word; }
''' + definition(pmgr, "pmgr_power_is_auto") + r'''
int main(void)
{
    word = 0x1404024f; /* iBoot's: targeted on, AUTO_ENABLE, hardware-gated while idle */
    assert(pmgr_power_is_auto(0, "DISPEXT0_CPU") == 1);
    word = 0x140402ff; /* the same, while the controller runs */
    assert(pmgr_power_is_auto(0, "DISPEXT0_CPU") == 1);
    word = 0x000000ff; /* on, but this stage's to change */
    assert(pmgr_power_is_auto(0, "DISPEXT0_CPU") == 0);
    word = 0x10000000; /* AUTO_ENABLE but targeted off */
    assert(pmgr_power_is_auto(0, "DISPEXT0_CPU") == 0);
    word = 0;
    assert(pmgr_power_is_auto(0, "DISPEXT0_CPU") == 0);
    assert(pmgr_power_is_auto(0, "NOT_A_DEVICE") == -1);
    return 0;
}
'''
    compile_and_run(tmp_path, "pmgr-auto", harness)


def test_dcp_init_leaves_a_started_dcp_power_alone(tmp_path):
    dcp = (REPO / "src/dcp.c").read_text()
    harness = PRELUDE + r'''
typedef struct {
    char dcp[64], dcp_dart[64], disp_dart[64], dptx_phy[64], pmgr_dev[16];
    u32 die;
} display_config_t;
typedef struct {
    void *dart_dcp, *dart_disp, *iovad_dcp, *asc, *rtkit, *afk;
} dcp_dev_t;

static void *adt;
static char dcp_pmgr_dev[16] = "DISP0_CPU0";
static u32 dcp_die;
static bool dcp_init_quiesced, dcp_power_inherited;
static int dummy;

/* The model: one CPU domain power state word, and what was done to it. */
static u32 cpu_word;
static int power_enables, resets, mappings_created;
static int stop_order, reset_order, dart_order, seq;
static const char *reset_name;

static int pmgr_power_is_auto(int die, const char *name)
{
    assert(die == 1 && !strcmp(name, "DISPEXT0_CPU"));
    return (cpu_word & PMGR_PS_TARGET) == PMGR_PS_ACTIVE && (cpu_word & PMGR_AUTO_ENABLE);
}
static int phy_enables;
static int pmgr_adt_power_enable(const char *path)
{
    if (!strcmp(path, "/arm-io/lpdptx-phy0")) {
        phy_enables++;
        return 0;
    }
    assert(!strcmp(path, "/arm-io/dcpext0"));
    /* the stage's write: clears AUTO_ENABLE, which the hardware answers with an SError */
    assert(!(cpu_word & PMGR_AUTO_ENABLE));
    power_enables++;
    cpu_word = 0xff;
    return 0;
}
static int pmgr_reset(int die, const char *name)
{
    assert(!(cpu_word & PMGR_AUTO_ENABLE));
    reset_name = name;
    resets++;
    reset_order = ++seq;
    return 0;
}
static int pmgr_power_on(int die, const char *name) { abort(); }
static int t8152_psd_power_on(u32 gate) { abort(); }
static int adt_path_offset(void *a, const char *path) { return 1; }
static bool adt_is_compatible(void *a, int node, const char *c) { return false; }
static int adt_first_child_offset(void *a, int node) { return 2; }
#define ADT_GETPROP(a, node, name, val) (*(val) = 23, (int)sizeof(*(val)))
static void mdelay(int ms) {}
static void *dart_init_adt_display(const char *path, int a, u32 sid) { return &dummy; }
static u64 dart_vm_base(void *dart) { return 0; }
static void dart_setup_pt_region(void *dart, const char *path, u32 sid, u64 base) {}
static void *iovad_init(u64 start, u64 end) { return &dummy; }
static int dcp_create_firmware_mappings(const display_config_t *cfg, dcp_dev_t *dcp)
{
    return mappings_created;
}
static void *asc_init(const char *path) { return &dummy; }
static void *rtkit_init(const char *name, void *asc, void *dart, void *iovad, void *ops, bool s)
{
    return &dummy;
}
static bool asc_is_v8(void *asc) { return false; }
static bool asc_cpu_running(void *asc) { return true; }
static u32 asc_cpu_status(void *asc) { return 0; }
#define DCP_IOP_POWER_TIMEOUT_US 6000000
static bool boot_succeeds = true, owned_buffers;
static int rtkit_stops, rtkit_frees, iovad_shutdowns, dart_shutdowns, mark_runnings;
static bool rtkit_boot(void *rtk) { return true; }
static bool rtkit_boot_timed(void *rtk, u32 timeout_usec) { return boot_succeeds; }
static bool rtkit_boot_bounded(void *rtk, u32 iop_timeout_usec)
{
    assert(iop_timeout_usec == DCP_IOP_POWER_TIMEOUT_US);
    return boot_succeeds;
}
static bool rtkit_has_owned_buffers(void *rtk) { return owned_buffers; }
static void *afk_epic_init(void *rtk) { return &dummy; }
static int dcp_hdmi_dptx_init(dcp_dev_t *dcp, const display_config_t *cfg) { return 0; }
static int afk_epic_shutdown(void *afk) { return 0; }
static bool rtkit_quiesce(void *rtk) { return true; }
static void rtkit_stop(void *rtk) { rtkit_stops++; stop_order = ++seq; }
static void rtkit_free(void *rtk) { rtkit_frees++; }
static void iovad_shutdown(void *iovad, void *dart) { iovad_shutdowns++; }
static void dart_shutdown(void *dart)
{
    dart_shutdowns++;
    if (!dart_order)
        dart_order = ++seq;
}
static void dcp_mark_running(void) { mark_runnings++; }
''' + definition(dcp, "dcp_init") + r'''
static const display_config_t hdmi = {
    .dcp = "/arm-io/dcpext0", .dcp_dart = "/arm-io/dart-dcpext0",
    .disp_dart = "/arm-io/dart-dispext0", .dptx_phy = "/arm-io/lpdptx-phy0",
    .pmgr_dev = "DISPEXT0_CPU", .die = 1,
};

static dcp_dev_t *run(u32 word, int created)
{
    cpu_word = word;
    mappings_created = created;
    power_enables = resets = phy_enables = 0;
    rtkit_stops = rtkit_frees = iovad_shutdowns = dart_shutdowns = mark_runnings = 0;
    stop_order = reset_order = dart_order = seq = 0;
    reset_name = NULL;
    return dcp_init(&hdmi);
}

int main(void)
{
    dcp_dev_t *d;

    /* Started by the boot loader, its DART already holding the firmware: nothing written. */
    boot_succeeds = true;
    owned_buffers = false;
    d = run(0x1404024f, 0);
    assert(d && dcp_power_inherited && power_enables == 0 && resets == 0);
    assert(phy_enables == 1); /* the PHY is still this stage's to power */
    assert(cpu_word == 0x1404024f);
    free(d);

    /* Started, and this stage had to map firmware segments: still no reset. */
    d = run(0x1404024f, 2);
    assert(d && dcp_power_inherited && power_enables == 0 && resets == 0);
    free(d);

    /* Left off: powered up, and reset once its firmware is mapped, as before. */
    d = run(0x00000000, 2);
    assert(d && !dcp_power_inherited && power_enables == 1 && resets == 1);
    assert(!strcmp(reset_name, "DISPEXT0_CPU"));
    free(d);

    /* On without AUTO_ENABLE: this stage's to take, as before. */
    d = run(0x000000ff, 0);
    assert(d && !dcp_power_inherited && power_enables == 1 && resets == 0);
    free(d);

    /* Bounded IOP power wait times out without owned buffers on an inherited-power DCP:
     * stop the CPU and drain stale traffic before tearing down DARTs, without touching PMGR. */
    boot_succeeds = false;
    owned_buffers = false;
    d = run(0x1404024f, 0);
    assert(!d && dcp_power_inherited && power_enables == 0 && resets == 0);
    assert(rtkit_stops == 1 && rtkit_frees == 1 && iovad_shutdowns == 1 && dart_shutdowns == 2);
    assert(mark_runnings == 0 && stop_order > 0 && stop_order < dart_order);

    /* Bounded IOP power wait times out without owned buffers on a cold-started DCP:
     * stop the CPU, reset PMGR, free RTKit, and tear down DARTs so Stage 2 starts cold. */
    d = run(0x000000ff, 0);
    assert(!d && !dcp_power_inherited && power_enables == 1 && resets == 1);
    assert(rtkit_stops == 1 && rtkit_frees == 1 && iovad_shutdowns == 1 && dart_shutdowns == 2);
    assert(mark_runnings == 0 && stop_order < reset_order && reset_order < dart_order);

    /* Bounded IOP power wait times out after aura heap buffers were granted:
     * leave mappings and RTKit intact and mark DCP running so handoff blocks for DMA safety. */
    owned_buffers = true;
    d = run(0x1404024f, 0);
    assert(!d && mark_runnings == 1);
    assert(rtkit_stops == 0 && resets == 0 && rtkit_frees == 0);
    assert(iovad_shutdowns == 0 && dart_shutdowns == 0);
    return 0;
}
'''
    compile_and_run(tmp_path, "dcp-init-inherited", harness)
