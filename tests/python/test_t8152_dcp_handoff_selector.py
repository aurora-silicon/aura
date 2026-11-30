# SPDX-License-Identifier: GPL-2.0-only
"""T8152 internal DCP handoff: selected by the hardware, bases from the ADT, fail-closed."""

from pathlib import Path
import re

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
