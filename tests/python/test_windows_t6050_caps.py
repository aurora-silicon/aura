# SPDX-License-Identifier: GPL-2.0-only
"""Host source rules for the T6050 (J714s) Windows caps, MTP, and AIC alias tables."""

import hashlib
import json
from pathlib import Path
import re
import sys

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "proxyclient"))
from aura import windows  # noqa: E402

PLATFORM = REPO / "src/hv/windows/hv_platform.c"
MTP = REPO / "src/hv/windows/mtp_handoff.c"
ALIAS = REPO / "src/hv/windows/hv_aic_alias.c"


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


def test_every_t6050_row_names_the_timer_ppis():
    rows = [r for r in caps_rows(PLATFORM.read_text()) if field(r, "chip_id") == "T6050"]
    boards = sorted(field(r, "board_id") for r in rows)
    assert boards == ["0"], boards
    for row in rows:
        board = field(row, "board_id")
        assert field(row, "gic_timer_p_ppi") == "17", f"T6050 board {board}"
        assert field(row, "gic_timer_v_ppi") == "18", f"T6050 board {board}"


def test_t6050_board_rows_precede_the_chip_default():
    rows = [r for r in caps_rows(PLATFORM.read_text()) if field(r, "chip_id") == "T6050"]
    assert field(rows[-1], "board_id") == "0"


def test_every_t6050_mtp_board_gets_the_handoff():
    for chip in ("T6050", "T6051"):
        rows = {field(r, "board_id"): r for r in caps_rows(PLATFORM.read_text())
                if field(r, "chip_id") == chip}
        assert "0" in rows, chip
        for board, row in rows.items():
            assert field(row, "supports_mtp_handoff") == "true", (chip, board)
            assert field(row, "supports_cpufreq_hvc") == "true", (chip, board)
    mtp_src = MTP.read_text()
    assert "mtp_boards[]" not in mtp_src
    assert '"iop,ascwrap-v4"' in mtp_src and '"iop,ascwrap-v6"' in mtp_src
    assert "case T6050:" in mtp_src and "case T6051:" in mtp_src
    assert "0x10100000000ULL" in mtp_src


def test_t6050_aic_aliases_cover_ans():
    text = ALIAS.read_text()
    m = re.search(r"static const struct hv_aic_alias hv_aic_aliases_t6050\[\] = \{(.*?)\};",
                  text, re.S)
    assert m, "missing hv_aic_aliases_t6050[]"
    pairs = {(int(a), int(b)) for a, b in re.findall(r"\{\s*(\d+)\s*,\s*(\d+)\s*\}", m.group(1))}
    assert (996, 2338) in pairs, pairs
    assert "if (chip_id == T6050 || chip_id == T6051)" in text


def test_j714s_profile_resolves_board_policies(tmp_path):
    fd = tmp_path / "mu.fd"
    fd.write_bytes(bytes(range(256)) * 64)
    profile = {
        "schema": "aura.windows.boot.v1",
        "name": "j714s-fixture",
        "target": {"chip_id": "0x6050", "model": "Mac17,9"},
        "mu": {
            "path": fd.name,
            "sha256": hashlib.sha256(fd.read_bytes()).hexdigest(),
            "entry_offset": "0x0",
        },
        "usb": "passthrough-adt",
        "mtp": "rtkit-handoff",
        "guest_compatibility": "absent-pmuv3-undef",
        "framebuffer": "bgra-shadow",
        "nested_el2": True,
        "tso": True,
    }
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(profile))
    plan = windows.plan_profile(path)
    assert plan.usb == "j714s-v1"
    assert plan.mtp == "j714s-v1"
    assert plan.guest_compatibility == "t8142-experimental"
    assert plan.nested_el2 is True
    assert any(r["name"] == "aura-mtp-handoff" and r["base"] == 0x10100000000
               for r in plan.reserved_memory)

    mtp_src = MTP.read_text()
    assert "case T6050:" in mtp_src and "0x10100000000ULL" in mtp_src
    assert windows.MTP_PROFILES["j714s-v1"]["reserved_base"] == 0x10100000000

    class _Video:
        base = 0x105d310c000
        stride = 0x2f40
        height = 1964

    class _Args:
        phys_base = 0x10003b64000
        mem_size = 0x5c6a94000
        devtree_size = 0xb8000
        video = _Video()

    class _MemMap:
        SEPFW = (0x100171c0000, 0x5bc000)
        TrustCache = (0x100178d4000, 0x74000)
        preoslog = (0x1001778c000, 0x40000)

    adt = {"/chosen/memory-map": _MemMap()}
    guard = windows.memory_reservation_preflight(
        plan, _Args(), adt, 0x1001794c000, 0x10006cec000, 0x10017948000, 0x4000, 0x10017800000)
    assert any(r["name"] == "aura-mtp-handoff" and r["base"] == 0x10100000000
               and not r.get("below_guest") for r in guard["reservations"])


def test_hv_init_allows_t6050_software_gic_and_gpu_fw():
    assert 0x6050 in windows.NV2_CHIPS
    assert 0x6051 in windows.NV2_CHIPS
    hv_init = (REPO / "proxyclient/aura/hv/__init__.py").read_text()
    assert 'self.adt["/chosen"].chip_id not in NV2_CHIPS' in hv_init
    assert "elif chosen.chip_id in (0x8142, 0x6050, 0x6051):" in hv_init
    assert "if chosen.chip_id == 0x8152:" in hv_init


def test_nvme_wake_handoff_powers_ans_before_probing_asc():
    text = (REPO / "src/nvme.c").read_text()
    fn = text[text.index("int nvme_prepare_wake_handoff(void)"):]
    fn = fn[:fn.index("\nbool nvme_flush(")]
    power_check = fn.index('pmgr_name_is_powered(0, "ANS")')
    power_on = fn.index("pcie_ans_power_on()")
    asc_probe = fn.index("asc_cpu_running(")
    gate_capture = fn.index("nvme_t8142_storage_gate_off()")
    assert gate_capture < power_on < asc_probe
    assert power_check < power_on < asc_probe


def test_nvme_does_not_adopt_quiesced_ans_or_keep_stale_sart_snapshot():
    text = (REPO / "src/nvme.c").read_text()
    power_on = text[text.index("static bool nvme_ans_power_on(void)"):]
    power_on = power_on[:power_on.index("\nstatic bool nvme_exec_io_write(")]
    assert "nvme_sart_saved_cnt = 0;" in power_on

    init_fn = text[text.index("bool nvme_init(void)"):]
    init_fn = init_fn[:init_fn.index("\nsetup_controller:")]
    assert "earlier = running && (read32(nvme_base + NVME_CC) & NVME_CC_EN)" in init_fn


def test_j714s_n1_profile_and_descriptor(tmp_path):
    import struct
    fd = tmp_path / "mu.fd"
    fd.write_bytes(bytes(range(256)) * 64)
    profile = {
        "schema": "aura.windows.boot.v1",
        "name": "j714s-n1-fixture",
        "target": {"chip_id": "0x6050", "model": "Mac17,9"},
        "mu": {
            "path": fd.name,
            "sha256": hashlib.sha256(fd.read_bytes()).hexdigest(),
            "entry_offset": "0x0",
        },
        "usb": "passthrough-adt",
        "mtp": "rtkit-handoff",
        "n1": "j714s-v1",
        "guest_compatibility": "absent-pmuv3-undef",
        "framebuffer": "bgra-shadow",
        "nested_el2": True,
        "tso": True,
    }
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(profile))
    plan = windows.plan_profile(path)
    assert plan.n1 == "j714s-v1"

    desc = bytearray(windows.N1_BYTES)
    struct.pack_into("<IHHIIII4H", desc, 0,
                     0x4831574e, 1, windows.N1_BYTES, 7, 0x6050, 0x08, 0x32354776,
                     0x100, 0x101, 0x102, 0)
    for i, (base, size) in enumerate(windows.N1_RESOURCES_J714S):
        struct.pack_into("<QQ", desc, 32 + i * 16, base, size)
    receipt = windows.validate_n1_descriptor(bytes(desc))
    assert receipt["profile"] == "j714s-v1"
    assert len(receipt["resources"]) == 6

    hv_init = (REPO / "proxyclient/aura/hv/__init__.py").read_text()
    assert 'elif self.windows_n1 == "j714s-v1":' in hv_init


def test_j714s_unified_display_and_gpu_dcp_aliases():
    import pytest
    assert windows.unified_display_marker("j714s-v1", 0x6050, 0x08, "Mac17,9") == b"\x01\x00\x00\x00"
    with pytest.raises(ValueError):
        windows.unified_display_marker("j714s-v1", 0x8142, 0x24, "Mac17,3")
    text = ALIAS.read_text()
    m = re.search(r"static const struct hv_aic_alias hv_aic_aliases_t6050\[\] = \{(.*?)\};",
                  text, re.S)
    assert m, "missing hv_aic_aliases_t6050[]"
    pairs = {(int(a), int(b)) for a, b in re.findall(r"\{\s*(\d+)\s*,\s*(\d+)\s*\}", m.group(1))}
    for pair in ((968, 2800), (969, 2804), (975, 1046)):
        assert pair in pairs, pair
