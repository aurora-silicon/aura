# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""T8152 Type-C ports publish both USB3 lane lists together without disturbing common/CIO tuning."""
from pathlib import Path
import subprocess

REPO = Path(__file__).resolve().parents[2]


def test_t8152_cio_usb3_tunables_complete_and_isolated(tmp_path):
    source = (REPO / "src/kboot_atc.c").read_text()
    definitions = source[source.index("struct atc_tunable {"):source.index("struct atc_fuse_info {")]
    table = source[source.index("static const struct adt_tunable_info atc_tunables_t8152_usb3[]"):
                   source.index("static const struct atc_fuse_info atc_fuses_t8103_port0[]")]
    start = source.index("static int dt_append_atc_tunable(")
    append = source[start:source.index("\n}", start) + 2] + "\n"
    start = source.index("static void dt_copy_t8152_cio_usb3_tunables(")
    copy = source[start:source.index("\n}", start) + 2] + "\n"

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <libfdt.h>
typedef uint8_t u8;
typedef uint32_t u32;
#define PACKED __attribute__((packed))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
void *adt;
static const char *omit, *malform, *empty;
static const u32 good_row[] = {0x20000004, 0x000000ff, 0x000000a5};
static const u32 bad_row[] = {0x20000400, 0x000000ff, 0x000000a5};
const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    if (node != 7 || (omit && !strcmp(name, omit)))
        return NULL;
    if (empty && !strcmp(name, empty)) {
        if (len)
            *len = 0;
        return good_row;
    }
    if (malform && !strcmp(name, malform)) {
        if (len)
            *len = sizeof(bad_row);
        return bad_row;
    }
    if (len)
        *len = sizeof(good_row);
    return good_row;
}
''' + definitions + table + append + copy + r'''
static void expect_common_and_cio(void *dt, int node)
{
    static const char *const keep[] = {
        "apple,tunable-common-a",
        "apple,tunable-common-b",
        "apple,tunable-common",
        "apple,tunable-lane0-cio",
        "apple,tunable-lane1-cio",
    };
    for (size_t i = 0; i < ARRAY_SIZE(keep); i++) {
        int len;
        const fdt32_t *val = fdt_getprop(dt, node, keep[i], &len);
        assert(val && len == 4 && fdt32_to_cpu(*val) == 0x12340000u + (u32)i);
    }
}
int main(void)
{
    static char dt[32768];
    assert(!fdt_create_empty_tree(dt, sizeof(dt)));
    int node = fdt_add_subnode(dt, 0, "phy");
    assert(node >= 0);

    static const char *const keep[] = {
        "apple,tunable-common-a",
        "apple,tunable-common-b",
        "apple,tunable-common",
        "apple,tunable-lane0-cio",
        "apple,tunable-lane1-cio",
    };
    for (size_t i = 0; i < ARRAY_SIZE(keep); i++)
        assert(!fdt_setprop_u32(dt, node, keep[i], 0x12340000u + (u32)i));

    /* Complete bundle: 24 triples per lane; USBC0 stays at 0x15c00, lane 1 adds 0x9000. */
    dt_copy_t8152_cio_usb3_tunables(dt, 7, node, "/arm-io/atc-phy1");
    expect_common_and_cio(dt, node);
    int len0, len1;
    const fdt32_t *l0 = fdt_getprop(dt, node, "apple,tunable-lane0-usb", &len0);
    const fdt32_t *l1 = fdt_getprop(dt, node, "apple,tunable-lane1-usb", &len1);
    assert(l0 && l1 && len0 == 24 * 3 * 4 && len1 == 24 * 3 * 4);
    /* First two entries are USBC0 at 0x15c00 + 4 on both lanes. */
    assert(fdt32_to_cpu(l0[0]) == 0x15c04 && fdt32_to_cpu(l1[0]) == 0x15c04);
    assert(fdt32_to_cpu(l0[3]) == 0x15c04 && fdt32_to_cpu(l1[3]) == 0x15c04);
    /* Remaining 22 entries on lane 1 are lane 0 + 0x9000. */
    for (int i = 2; i < 24; i++)
        assert(fdt32_to_cpu(l1[i * 3]) == fdt32_to_cpu(l0[i * 3]) + 0x9000);

    /* Missing USB3 group clears both USB3 lists (including stale values) and keeps CIO. */
    omit = "tunable_LN0_DETECTOR_REGS_USB";
    dt_copy_t8152_cio_usb3_tunables(dt, 7, node, "/arm-io/atc-phy1");
    expect_common_and_cio(dt, node);
    assert(!fdt_getprop(dt, node, "apple,tunable-lane0-usb", NULL));
    assert(!fdt_getprop(dt, node, "apple,tunable-lane1-usb", NULL));
    omit = NULL;

    /* Re-populate, then fail on a malformed group: both USB3 lists cleared, CIO intact. */
    dt_copy_t8152_cio_usb3_tunables(dt, 7, node, "/arm-io/atc-phy1");
    assert(fdt_getprop(dt, node, "apple,tunable-lane0-usb", NULL));
    assert(fdt_getprop(dt, node, "apple,tunable-lane1-usb", NULL));
    malform = "tunable_LN0_TXSEQ_REGS_USB";
    dt_copy_t8152_cio_usb3_tunables(dt, 7, node, "/arm-io/atc-phy1");
    expect_common_and_cio(dt, node);
    assert(!fdt_getprop(dt, node, "apple,tunable-lane0-usb", NULL));
    assert(!fdt_getprop(dt, node, "apple,tunable-lane1-usb", NULL));
    malform = NULL;

    /* Re-populate, then fail on a present-but-empty required group: both USB3 lists cleared, CIO intact. */
    dt_copy_t8152_cio_usb3_tunables(dt, 7, node, "/arm-io/atc-phy1");
    assert(fdt_getprop(dt, node, "apple,tunable-lane0-usb", NULL));
    assert(fdt_getprop(dt, node, "apple,tunable-lane1-usb", NULL));
    empty = "tunable_ACIOPHY_USBC0_USB";
    dt_copy_t8152_cio_usb3_tunables(dt, 7, node, "/arm-io/atc-phy1");
    expect_common_and_cio(dt, node);
    assert(!fdt_getprop(dt, node, "apple,tunable-lane0-usb", NULL));
    assert(!fdt_getprop(dt, node, "apple,tunable-lane1-usb", NULL));
    return 0;
}
'''
    c_file = tmp_path / "t8152_usb3.c"
    exe = tmp_path / "t8152_usb3"
    c_file.write_text(harness)
    libfdt = [
        REPO / "src/libfdt" / name
        for name in ("fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_sw.c", "fdt_wip.c", "fdt_empty_tree.c")
    ]
    subprocess.run(
        ["cc", "-O2", "-Wall", "-Werror", f"-I{REPO / 'src/libfdt'}", str(c_file),
         *(str(f) for f in libfdt), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
