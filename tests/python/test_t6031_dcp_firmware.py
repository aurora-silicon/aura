# SPDX-License-Identifier: MIT
"""T6031 must apply the image policy of the selected OS firmware to the running DCP."""
import subprocess

from fdt_harness import REPO, definition
from host_compiler import host_cc


def test_t6031_dcp_firmware_selection(tmp_path):
    source = (REPO / "src/kboot_display_handoff.c").read_text()

    def declaration(start):
        at = source.index(start)
        return source[at:source.index("\n};", at) + 3] + "\n"

    code = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define T6031 0x6031
#define DCP6_DART_VM_BASE 0
#define DCP6_DART_VM_SIZE 0
#define DCP6_NUB "/arm-io/dcp/iop-dcp-nub"
#define bail(...) return -1
#define dlog_debug(...) ((void)0)
enum { V_UNKNOWN, V14_7, V27_2, OTHER };
''' + declaration("struct dcp_fw {") + declaration("struct dcp_soc {") + declaration(
        "static const struct dcp_fw dcp_fws_t6031[]") + declaration(
        "static const struct dcp_soc dcp_soc_t6031 =") + r'''
static u32 version, chip_id = T6031;
static void *adt;
static const char *image;
static struct {
    const struct dcp_soc *soc;
    const struct dcp_fw *fw;
    struct dcp_fw fw_single;
    char uuid[40];
    bool mmio_ok, dcp_running, dcp_locked, lock_due, disp_locked, segs_ok;
    struct { bool ok; } sid[3];
} dcp6;
static u32 firmware_os_components(void) { return version; }
static int adt_path_offset(void *tree, const char *path)
{
    assert(tree == adt && !strcmp(path, DCP6_NUB));
    return 1;
}
static const char *adt_getprop(void *tree, int node, const char *key, u32 *len)
{
    assert(tree == adt && node == 1 && !strcmp(key, "uuid"));
    *len = image ? strlen(image) + 1 : 0;
    return image;
}
static int dcp6_adt_u32(int node, const char *key, u32 *value)
{
    assert(node == 1 && (!strcmp(key, "running") || !strcmp(key, "pre-loaded")));
    *value = 1;
    return 0;
}
''' + definition(source, "static const struct dcp_fw *dcp6_select_fw(") + definition(
        source, "static bool dcp6_is_uuid(") + definition(source, "static int dcp6_check_adt(") + r'''
static bool admitted(u32 os, const char *running)
{
    version = os;
    image = running;
    dcp6.fw = dcp6_select_fw(dcp6.soc);
    return !dcp6_check_adt();
}
int main(void)
{
    dcp6.soc = &dcp_soc_t6031;
    dcp6.mmio_ok = dcp6.dcp_running = dcp6.dcp_locked = dcp6.disp_locked = dcp6.segs_ok = true;
    for (int i = 0; i < 3; i++)
        dcp6.sid[i].ok = true;
    const char *other = "aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee";
    assert(admitted(V14_7, other) && !strcmp(dcp6.uuid, other));
    assert(!admitted(V14_7, "bad"));
    assert(!admitted(V27_2, other));
    assert(dcp6.fw && dcp6.fw->uuid && !dcp6.fw->any_uuid);
    const char *pinned = dcp6.fw->uuid;
    assert(dcp6_is_uuid(pinned, strlen(pinned) + 1));
    assert(admitted(V27_2, pinned) && !strcmp(dcp6.uuid, pinned));
    assert(!admitted(V27_2, NULL));
    assert(!admitted(V_UNKNOWN, pinned) && !admitted(OTHER, pinned));
    return 0;
}
'''
    binary = tmp_path / "dcp-firmware"
    subprocess.run(host_cc() + ["-std=gnu11", "-Wall", "-Wextra", "-Werror",
                                "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                                "-x", "c", "-", "-o", str(binary)], check=True, input=code, text=True)
    subprocess.run([binary], check=True)
