"""Host unit tests for pmgr_find_device_by_name() on ps-regs and PMGR2 ps-groups tables."""

import os
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]


def define(src, name):
    m = re.search(rf"^#define\s+{name}\b.*$", src, re.M)
    assert m, f"missing #define {name}"
    return m.group(0) + "\n"


def function(src, name, ret_prefix):
    m = re.search(rf"^{re.escape(ret_prefix)}{name}\(.*?^\}}", src, re.M | re.S)
    assert m, f"missing function {name}"
    return m.group(0) + "\n"


def test_pmgr_find_device_by_name_ps_groups_and_virtual(tmp_path):
    pmgr = (ROOT / "src/pmgr.c").read_text()
    src = (
        """
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
"""
        + define(pmgr, "PMGR_FLAG_VIRTUAL")
        + """
struct pmgr_device {
    u8 flags;
    struct {
        u32 offset : 24;
        u32 group : 8;
    } group_and_offset;
    const char name[0x10];
};

static const struct pmgr_device devices[] = {
    {.flags = PMGR_FLAG_VIRTUAL, .group_and_offset = {0, 0}, .name = "APCIE_PHY_SW"},
    {.flags = 0, .group_and_offset = {0x15a0, 0}, .name = "APCIE_PHY_SW"},
    {.flags = PMGR_FLAG_VIRTUAL, .group_and_offset = {0x16c0, 0}, .name = "DPTX_PHY"},
    {.flags = PMGR_FLAG_VIRTUAL, .group_and_offset = {0, 2}, .name = "GPX"},
    {.flags = PMGR_FLAG_VIRTUAL, .group_and_offset = {0, 0}, .name = "DCP0-V"},
};
static const struct pmgr_device *pmgr_devices = devices;
static u32 pmgr_devices_len = sizeof(devices) / sizeof(devices[0]);
static bool pmgr_use_group_and_offset;
"""
        + function(pmgr, "pmgr_find_device_by_name", "static const struct pmgr_device *")
        + """
int main(void)
{
    /* Legacy ps-regs tables keep skipping every PMGR_FLAG_VIRTUAL entry. */
    pmgr_use_group_and_offset = false;
    assert(pmgr_find_device_by_name("APCIE_PHY_SW") == &devices[1]);
    assert(pmgr_find_device_by_name("DPTX_PHY") == NULL);
    assert(pmgr_find_device_by_name("GPX") == NULL);
    assert(pmgr_find_device_by_name("DCP0-V") == NULL);

    /* PMGR2/ps-groups tables prefer non-virtual entries when names collide,
     * allow PMGR_FLAG_VIRTUAL entries with a real group/offset (T8152 DPTX_PHY),
     * and still reject true virtual entries with group 0 and offset 0. */
    pmgr_use_group_and_offset = true;
    assert(pmgr_find_device_by_name("APCIE_PHY_SW") == &devices[1]);
    assert(pmgr_find_device_by_name("DPTX_PHY") == &devices[2]);
    assert(pmgr_find_device_by_name("GPX") == &devices[3]);
    assert(pmgr_find_device_by_name("DCP0-V") == NULL);
    assert(pmgr_find_device_by_name("MISSING") == NULL);
    return 0;
}
"""
    )
    cfile = tmp_path / "test_pmgr_find.c"
    exe = tmp_path / "test_pmgr_find"
    cfile.write_text(src)
    cc = os.environ.get("CC", "cc")
    subprocess.run([cc, "-Wall", "-Werror", "-O2", str(cfile), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)


def test_pmgr_adt_is_powered_virtual_parents_and_pmgr2(tmp_path):
    """T8140 virtual clock-gates walk real parents; PMGR2 no_ps with group/offset != 0 is real."""
    pmgr = (ROOT / "src/pmgr.c").read_text()
    src = (
        """
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BIT(n) (1u << (n))
#define GENMASK(h, l) (((1u << ((h) - (l) + 1)) - 1) << (l))
#define FIELD_GET(m, v) (((v) & (m)) / ((m) & -(m)))
#define FIELD_PREP(m, v) (((v) * ((m) & -(m))) & (m))
#define PMGR_DEVICE_ID 0xffffU
#define PMGR_DIE_ID    0xf0000000U
#define PMGR_PS_ACTIVE 0xf
"""
        + define(pmgr, "PMGR_FLAG_VIRTUAL")
        + define(pmgr, "PMGR_PS_ACTUAL")
        + """
struct pmgr_device {
    u8 flags;
    u16 id;
    u16 parents[2];
    struct {
        u32 offset : 24;
        u32 group : 8;
    } group_and_offset;
    uintptr_t addr;
};

static const struct pmgr_device devs[] = {
    /* T8140 /arm-io/ans: APCIE_SYS_ST-V (virtual) -> APCIE_SYS_ST (real) */
    {.flags = PMGR_FLAG_VIRTUAL, .id = 0x134, .parents = {0x5e, 0}, .group_and_offset = {0, 0}, .addr = 0x1000},
    {.flags = 0, .id = 0x5e, .parents = {0x39, 0x4c}, .group_and_offset = {0x3a0, 0}, .addr = 0x2000},
    /* Virtual-only leaf with no real parent: must return -1, never 1. */
    {.flags = PMGR_FLAG_VIRTUAL, .id = 0x200, .parents = {0, 0}, .group_and_offset = {0, 0}, .addr = 0x1000},
    /* PMGR2 real hardware domain with flags=0x10 and non-zero offset (e.g. T8152 ANS). */
    {.flags = PMGR_FLAG_VIRTUAL, .id = 0x36, .parents = {0, 0}, .group_and_offset = {0x8a0, 0}, .addr = 0x3000},
};
static int pmgr_initialized = 1;
static bool pmgr_use_group_and_offset = true;
static void *adt;
static u32 cur_gate;
static u32 reg_2000, reg_3000;
static int adt_path_offset(void *a, const char *p) { (void)a; (void)p; return 1; }
static const void *adt_getprop(void *a, int n, const char *p, u32 *l)
{
    (void)a; (void)n; (void)p;
    *l = sizeof(cur_gate);
    return &cur_gate;
}
static int pmgr_find_device(u16 id, const struct pmgr_device **out)
{
    for (size_t i = 0; i < ARRAY_SIZE(devs); i++) {
        if (devs[i].id == id) {
            *out = &devs[i];
            return 0;
        }
    }
    return -1;
}
static void pmgr_adt_get_parents(const struct pmgr_device *dev, u16 parents[2])
{
    parents[0] = dev->parents[0];
    parents[1] = dev->parents[1];
}
static uintptr_t pmgr_device_get_addr(u8 die, const struct pmgr_device *dev)
{
    (void)die;
    return dev->addr;
}
static u32 read32(uintptr_t addr)
{
    if (addr == 0x2000) return reg_2000;
    if (addr == 0x3000) return reg_3000;
    assert(0 && "read of virtual group-0 base");
    return 0;
}
"""
        + function(pmgr, "pmgr_adt_is_powered", "int ")
        + """
int main(void)
{
    /* T8140 APCIE_SYS_ST-V off -> must return 0 (not 1!). */
    cur_gate = 0x134;
    reg_2000 = 0x00;
    assert(pmgr_adt_is_powered("/arm-io/ans") == 0);

    /* T8140 APCIE_SYS_ST-V on -> parent APCIE_SYS_ST active -> returns 1. */
    reg_2000 = 0xf0;
    assert(pmgr_adt_is_powered("/arm-io/ans") == 1);

    /* Virtual-only with zero real parents -> unknown (-1), never 1. */
    cur_gate = 0x200;
    assert(pmgr_adt_is_powered("/arm-io/virt") == -1);

    /* PMGR2 real domain with flags=0x10 and offset!=0 checked directly. */
    cur_gate = 0x36;
    reg_3000 = 0x00;
    assert(pmgr_adt_is_powered("/arm-io/ans") == 0);
    reg_3000 = 0xf0;
    assert(pmgr_adt_is_powered("/arm-io/ans") == 1);
    return 0;
}
"""
    )
    cfile = tmp_path / "test_pmgr_powered.c"
    exe = tmp_path / "test_pmgr_powered"
    cfile.write_text(src)
    cc = os.environ.get("CC", "cc")
    subprocess.run([cc, "-Wall", "-Werror", "-O2", "-fsanitize=address,undefined",
                    str(cfile), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
