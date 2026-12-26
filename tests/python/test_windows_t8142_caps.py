# SPDX-License-Identifier: GPL-2.0-only
"""Host source rules for the T8142 (J813/J815/J704) Windows caps rows.

hv_gic_timer_p_intid()/hv_gic_timer_v_intid() fall back to INTIDs 30/27 when a caps row
leaves gic_timer_p_ppi/gic_timer_v_ppi at 0.  T8142 routes the EL1 timers to PPIs 17/18,
so a board row that omits the fields hands Windows the wrong timer interrupts and the HAL
stops with bugcheck 0x5C before logon (seen on a J815 row that predated the fields).
Every T8142 row, board-specific or chip-wide, must name both PPIs.  Nothing here touches
hardware.
"""

from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]
PLATFORM = REPO / "src/hv/windows/hv_platform.c"
MTP = REPO / "src/hv/windows/mtp_handoff.c"


def caps_rows(text):
    rows = []
    depth = 0
    start = None
    table = text[text.index("{", text.index("=")):]
    for i, ch in enumerate(table):
        if ch == "{":
            depth += 1
            if depth == 2:
                start = i
        elif ch == "}":
            if depth == 2:
                rows.append(table[start:i + 1])
            depth -= 1
            if depth == 0:
                break
    return rows


def field(row, name):
    m = re.search(rf"\.{name}\s*=\s*([^,]+),", row)
    return m.group(1).strip() if m else None


def test_every_t8142_row_names_the_timer_ppis():
    rows = [r for r in caps_rows(PLATFORM.read_text()) if field(r, "chip_id") == "T8142"]
    boards = sorted(field(r, "board_id") for r in rows)
    assert "0" in boards and len(rows) >= 3, boards
    for row in rows:
        board = field(row, "board_id")
        assert field(row, "gic_timer_p_ppi") == "17", f"T8142 board {board}"
        assert field(row, "gic_timer_v_ppi") == "18", f"T8142 board {board}"


def test_t8142_board_rows_precede_the_chip_default():
    rows = [r for r in caps_rows(PLATFORM.read_text()) if field(r, "chip_id") == "T8142"]
    assert field(rows[-1], "board_id") == "0"


def test_every_t8142_mtp_board_gets_the_handoff():
    # ADT-driven MTP discovery handles any T8142 laptop exposing /arm-io/mtp; every T8142 caps
    # row (board-specific or chip default) must allow HV_WINDOWS_MTP and match stage_pa.
    rows = {field(r, "board_id"): r for r in caps_rows(PLATFORM.read_text())
            if field(r, "chip_id") == "T8142"}
    assert "0" in rows and "0x24" in rows and "0x26" in rows
    for board, row in rows.items():
        assert field(row, "supports_mtp_handoff") == "true", board
    mtp_src = MTP.read_text()
    assert "mtp_boards[]" not in mtp_src
    assert '"iop,ascwrap-v4"' in mtp_src and '"iop,ascwrap-v6"' in mtp_src
    assert '"dockchannel,t8002"' in mtp_src
    assert "case T8142:" in mtp_src and "0x10020000000ULL" in mtp_src
