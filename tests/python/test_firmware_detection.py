"""Recognize the boot firmware captured from J616s without prefix matching.

The J616s units on macOS 26.6.1 report mBoot-18000.161.9, the same boot
firmware that the table lists for 26.6, so they are identified as V26_6.
"""

from pathlib import Path
import subprocess


def test_j616s_boot_firmware_detection(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/firmware.c").read_text()
    start = source.index("const struct fw_version_info fw_versions[")
    end = source.index("\n};", start) + len("\n};")
    table = source[start:end]
    start = source.index("enum fw_version firmware_os_components(")
    end = source.index("bool firmware_iboot_in_range(", start)
    detector = source[start:end]
    harness = """
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
/* Host types instead of aura's freestanding types.h, whose uintptr_t and
 * ssize_t typedefs clash with the macOS SDK's. */
#define TYPES_H
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#include "firmware.h"
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
struct fw_version_info os_firmware;
""" + table + "\n" + detector + """
int main(void)
{
    struct fw_version_info info;
    detect_firmware(&info, "mBoot-18000.161.9");
    assert(info.version == V26_6);
    assert(!strcmp(info.string, "26.6"));
    assert(info.num_length == 3);
    assert(info.num[0] == 26 && info.num[1] == 6 && info.num[2] == 0);
    assert(info.version > V15_0B1);

    detect_firmware(&info, "mBoot-18000.161.10");
    assert(info.version == V26_6_2);
    assert(V26_4 < V26_6 && V26_6 < V26_6_2);

    /* 26.7 and 26.7.1 share an iBoot. Only the component version changes for ISP. */
    detect_firmware(&os_firmware, "mBoot-18000.161.10.701.1");
    assert(firmware_os_components() == V26_6_2);
    assert(os_firmware.version == V26_7);

    /* A longer numeric field is not a dotted suffix. */
    detect_firmware(&os_firmware, "mBoot-18000.161.100.701.1");
    assert(firmware_os_components() == V_UNKNOWN);

    detect_firmware(&info, "mBoot-20457.61.4");
    assert(info.version == V27_3);
    assert(!strcmp(info.string, "27.3"));
    assert(info.num_length == 3);
    assert(info.num[0] == 27 && info.num[1] == 3 && info.num[2] == 0);
    assert(V27_2 < V27_3B && V27_3B < V27_3 && V27_3 < V27_4B1);

    detect_firmware(&os_firmware, "mBoot-20457.61.4");
    assert(firmware_os_components() == V27_3);

    detect_firmware(&info, "mBoot-18000.161.91");
    assert(info.version == V_UNKNOWN);
    assert(!strcmp(info.iboot, "mBoot-18000.161.91"));
    return 0;
}
"""
    program = tmp_path / "firmware-detection"
    subprocess.run(
        ["cc", "-std=c11", "-Wall", "-Wextra", "-fsanitize=address,undefined",
         "-I", str(repo / "src"), "-x", "c", "-", "-o", str(program)],
        input=harness, text=True, check=True,
    )
    subprocess.run([str(program)], check=True)


def test_unlisted_os_firmware_goes_by_its_iboot(tmp_path):
    """A 27.x release newer than the table must still get the 27 device tree."""
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/firmware.c").read_text()
    payload = (repo / "src/payload.c").read_text()
    start = source.index("const struct fw_version_info fw_versions[")
    table = source[start:source.index("\n};", start) + len("\n};")]
    start = source.index("void firmware_parse_version(")
    functions = source[start:source.index("// clang-format off", start)]
    # The tree choice itself, as load_fdt() makes it in the ESP's Stage 2.
    start = payload.index("enum fw_version os_fw = firmware_os_components();")
    choice = payload[start:payload.index("#else", start)]
    harness = """
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#define TYPES_H
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#include "firmware.h"
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
struct fw_version_info os_firmware, system_firmware;
""" + table + "\n" + functions + """
static int payload_profile_rank_fw(const void *p, bool os_26_6_2, bool os_27)
{
    (void)p;
    return os_26_6_2 ? 2 : os_27;
}

static int choose(const char *iboot)
{
    const void *p = NULL;
    detect_firmware(&os_firmware, iboot);
""" + choice + """
    return rank;
}

int main(void)
{
    /* Listed releases: as before. */
    assert(choose("mBoot-20457.1.29") == 1);
    assert(choose("mBoot-20457.41.3") == 1);
    assert(choose("mBoot-18000.161.9") == 0);
    assert(choose("mBoot-18000.161.10") == 2);
    assert(choose("mBoot-18000.161.10.701.1") == 2);

    /* Not in the table: newer than 27.0, and older. */
    assert(choose("mBoot-20457.99.1") == 1);
    assert(os_firmware.version == V_UNKNOWN);
    assert(choose("mBoot-20457.41.4") == 1);
    assert(choose("mBoot-22000.1.1") == 1);
    assert(choose("mBoot-18000.161.91") == 0);
    assert(choose("iBoot-8422.999.1") == 0);
    assert(choose("") == 0);
    return 0;
}
"""
    program = tmp_path / "firmware-tree-choice"
    subprocess.run(
        ["cc", "-std=c11", "-Wall", "-Wextra", "-fsanitize=address,undefined",
         "-I", str(repo / "src"), "-x", "c", "-", "-o", str(program)],
        input=harness, text=True, check=True,
    )
    subprocess.run([str(program)], check=True)
