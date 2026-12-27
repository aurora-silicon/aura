# SPDX-License-Identifier: GPL-2.0-only
"""T8152 internal DCP handoff: selected by the hardware, bases from the ADT, fail-closed."""

from pathlib import Path
import re
import subprocess

SOURCE = (Path(__file__).resolve().parents[2] / "src/kboot.c").read_text()


def definition(signature):
    start = SOURCE.index(signature)
    return SOURCE[start:SOURCE.index("\n}\n", start) + 3]


def test_no_boot_argument_or_board_selector():
    assert "j804.dcp" not in SOURCE
    assert "dt_bootargs_have" not in SOURCE
    select = definition("static int dt_set_t8152_dcp_handoff(void)")
    assert "board_id" not in select and "bootargs" not in select
    # The dcp alias naming an apple,t8152-dcp node selects it, and the edit is one transaction.
    assert 'fdt_path_offset(dt, "dcp")' in select
    assert 'fdt_node_check_compatible(dt, dcp, "apple,t8152-dcp")' in select
    assert "dt_display_transaction(dt_set_t8152_dcp_handoff_one, 0)" in select


def test_called_fail_soft_in_the_minimal_boot_branch():
    prepare = definition("static int dt_prepare_t8152(void)")
    minimal = prepare[prepare.index('"aurora,minimal-boot"'):prepare.index("dt_set_dcp_state_t8152()")]
    call = minimal.index("if (dt_set_t8152_dcp_handoff())")
    assert minimal.index("dt_set_gpu(dt)") < call < minimal.index("dt_set_dcpext_t8152();")
    assert re.search(r"if \(dt_set_t8152_dcp_handoff\(\)\)\s*printf\(", minimal)


def test_bases_come_from_the_adt():
    one = definition("static int dt_set_t8152_dcp_handoff_one(unsigned int unused)")
    # No coprocessor or DART address is built in.
    assert not re.search(r"0x2[0-9a-f]{8}", one)
    assert 'asc_init("/arm-io/dcp")' in one and "asc_cpu_running(asc)" in one
    assert "asc_free(asc)" in one
    assert 't8152_dcp_dart("/arm-io/dart-dcp", &dart_dcp, &dart_dcp_size)' in one
    assert 't8152_dcp_dart("/arm-io/dart-disp0", &dart_disp0, &dart_disp0_size)' in one
    assert "dart_walk_locked_t8110(dart_dcp, dart_dcp_size, T8152_DCP_SID" in one
    assert "dart_walk_locked_t8110(dart_disp0, dart_disp0_size, streams[n]" in one
    dart = definition("static int t8152_dcp_dart(const char *path, u64 *base, u64 *size)")
    assert "adt_path_offset_trace(adt, path, trace)" in dart
    assert 'adt_get_reg(adt, trace, "reg", 0, base, size)' in dart
    # Named stream and DVA window.
    assert "#define T8152_DCP_SID 23" in SOURCE
    page = definition("static int t8152_dcp_page(u64 iova, u64 physical, void *opaque)")
    assert "(seg->remap >> T8152_DCP_DVA_SHIFT) != T8152_DCP_DVA_WINDOW" in page
    assert ">> 36" not in page


def test_os_log_rule_keyed_on_the_segment_flag():
    at = definition("static int dt_reserve_asc_segments_at(")
    rule = at[at.rindex("if (", 0, at.index('"apple,dcp-os-log"')):at.index('"apple,dcp-os-log"')]
    assert "chip_id" not in rule
    assert '!strncmp(fdt_path, "dcp", 3) && seg->unk == 0xa' in rule


def test_os_log_rule_needs_the_log_to_run_at_its_physical_address():
    at = definition("static int dt_reserve_asc_segments_at(")
    assert "seg->unk == 0xa && seg->remap == seg->phys" in at


def test_dram_bounds_are_exact_and_checked():
    one = definition("static int dt_set_t8152_dcp_handoff_one(unsigned int unused)")
    # dt_t8152_dram(): exact u64 widths, non-zero size, no wrap.
    assert "dt_t8152_dram(&dram_start, &dram_size)" in one
    assert '"dram-base"' not in one and "dram_start + dram_size" not in one
    assert "t8152_dcp_bad_segment(segments, count, dram_start, dram_size)" in one
    dram = definition("static int dt_t8152_dram(u64 *dram, u64 *size)\n{")
    assert '"dram-base", dram) != 8' in dram and '"dram-size", size) != 8' in dram
    assert "*dram > UINT64_MAX - *size" in dram


def test_publishes_firmware_compat_and_accepts_hyphenated_piodma_alias():
    one = definition("static int dt_set_t8152_dcp_handoff_one(unsigned int unused)")
    assert "kboot_t8142_disp0_piodma_alias(dt)" in one
    assert '"disp0_piodma"' not in one
    assert "firmware_os_components()" in one
    assert "fw == V_UNKNOWN" in one
    assert 'firmware_set_fdt(dt, dcp, "apple,firmware-version", ver)' in one
    assert 'firmware_set_fdt(dt, dcp, "apple,firmware-compat", ver)' in one


def test_segment_extents(tmp_path):
    header = (Path(__file__).resolve().parents[2] / "src/adt.h").read_text()
    start = header.index("struct adt_segment_ranges {")
    layout = header[start:header.index("} PACKED;", start) + len("} PACKED;")]
    helper = SOURCE[SOURCE.index("static int t8152_dcp_bad_segment("):]
    helper = helper[:helper.index("\n}\n") + 3]
    harness = r'''
#include <assert.h>
#include <stdint.h>
typedef uint64_t u64;
typedef uint32_t u32;
#define PACKED __attribute__((packed))
#define SZ_16K 0x4000ULL
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((u64)(a) - 1))
''' + layout + "\n" + helper + r'''
#define TB 0x10000000000ULL
#define SEG(p, r, s) ((struct adt_segment_ranges){.phys = (p), .remap = (r), .size = (s)})
int main(void)
{
    struct adt_segment_ranges s[2];
    u64 base = TB, size = 0x100000000ULL;
    /* Whole segments inside DRAM, including one that ends exactly at its top. */
    s[0] = SEG(TB, TB, 0x8000);
    s[1] = SEG(TB + size - 0x4000, 0x10000000000ULL, 0x4000);
    assert(t8152_dcp_bad_segment(s, 2, base, size) == -1);
    /* Past the end, by one page. */
    s[1] = SEG(TB + size - 0x4000, TB, 0x8000);
    assert(t8152_dcp_bad_segment(s, 2, base, size) == 1);
    /* Below the start. */
    s[1] = SEG(TB - 0x4000, TB, 0x4000);
    assert(t8152_dcp_bad_segment(s, 2, base, size) == 1);
    /* Larger than DRAM. */
    s[1] = SEG(TB, TB, 0xffffc000u);
    assert(t8152_dcp_bad_segment(&s[1], 1, base, 0x4000) == 0);
    /* phys + size and remap + size wrap. */
    s[1] = SEG(0xffffffffffffc000ULL, TB, 0x8000);
    assert(t8152_dcp_bad_segment(s, 2, 0, UINT64_MAX) == 1);
    s[1] = SEG(TB, 0xffffffffffffc000ULL, 0x8000);
    assert(t8152_dcp_bad_segment(s, 2, base, size) == 1);
    /* Unaligned, and empty. */
    s[1] = SEG(TB + 0x1000, TB, 0x4000);
    assert(t8152_dcp_bad_segment(s, 2, base, size) == 1);
    s[1] = SEG(TB, TB + 0x1000, 0x4000);
    assert(t8152_dcp_bad_segment(s, 2, base, size) == 1);
    s[1] = SEG(TB, TB, 0);
    assert(t8152_dcp_bad_segment(s, 2, base, size) == 1);
    /* The first bad one is reported. */
    s[0] = SEG(TB - 0x4000, TB, 0x4000);
    assert(t8152_dcp_bad_segment(s, 2, base, size) == 0);
    return 0;
}
'''
    binary = tmp_path / "t8152-dcp-segments"
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-",
                    "-o", str(binary)], input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def test_external_disp0_accepts_and_publishes_vram_framebuffer():
    one = definition("static int dt_set_t8152_dcp_handoff_one(unsigned int unused)")
    assert 'adt_path_offset(adt, "/arm-io/disp0")' in one
    assert 'adt_getprop(adt, disp0, "external", NULL)' in one
    assert 'adt_path_offset_trace(adt, "/vram", vram_path)' in one
    assert 'dt_get_or_add_reserved_mem(name, "framebuffer", true, fb_base, fb_size)' in one
    assert 'dt_device_add_mem_region("disp0", fdt_get_phandle(dt, node), "framebuffer")' in one
    assert ".retained_base = external ? dt_t8152_retained_lo : 0" in one
    page = definition("static int t8152_dcp_page(u64 iova, u64 physical, void *opaque)")
    assert "physical >= maps->fb_base && physical - maps->fb_base < maps->fb_size" in page
    assert "physical >= maps->retained_base &&" in page

