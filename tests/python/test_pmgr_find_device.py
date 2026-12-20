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
