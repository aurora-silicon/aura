# SPDX-License-Identifier: MIT
"""Test current and legacy Stage 1 layouts and required or forbidden link symbols."""

import importlib.util
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("stage1_room", ROOT / "tools/stage1_room.py")
stage1_room = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stage1_room)

STEP = 0x4000


def syms(**kw):
    base = {
        "_init_content_end": 0x1DC68,
        "_text_content_end": 0xAD178,
        "_rodata_content_end": 0xE9000,
        "_data_start": 0x100000,
        "_file_vital_end": 0x11B538,
    }
    base.update(kw)
    return base


def test_one_code_region():
    # .init, .text, .rodata and .rela.dyn are one region: only its end and .data count.
    r, headroom = stage1_room.room(syms(_text_content_start=0x1E000, _layout_step=STEP,
                                        _rodata_content_end=0xE6840, _data_start=0xE8000,
                                        _file_vital_end=0xF9010))
    assert set(r) == {"code", "data"}
    assert r["code"] == 0xE8000 - 0xE6840
    assert headroom == r["data"] == 0x120000 - 0xF9010


def test_one_code_region_near_the_limit():
    # Less than a step of data room: a code step would push _file_vital_end past the limit.
    r, headroom = stage1_room.room(syms(_text_content_start=0x1E000, _layout_step=STEP,
                                        _rodata_content_end=0x10FF00, _data_start=0x110000,
                                        _file_vital_end=0x11E000))
    assert r == {"code": 0x100, "data": 0x2000}
    assert headroom == 0x100


def test_code_region_ending_on_a_step_is_full():
    r, headroom = stage1_room.room(syms(_text_content_start=0x1E000, _layout_step=STEP,
                                        _rodata_content_end=0xE8000, _data_start=0xE8000,
                                        _file_vital_end=0x11F000))
    assert r["code"] == 0 and headroom == 0


def test_text_follows_init():
    # .text right after .init: one slot, so .init's distance to its step does not count.
    r, headroom = stage1_room.room(syms(_text_content_start=0x1E000))
    assert "init" not in r
    assert r["text"] == 0xB0000 - 0xAD178
    assert headroom == min(r["text"], r["rodata"], r["data"]) == 0x2E88


def test_text_on_its_own_step():
    # An older link: .text starts on the step after .init, and .init's room counts.
    r, headroom = stage1_room.room(syms(_init_content_end=0x1FFA0, _text_content_end=0xAF000))
    assert r["init"] == 0x60
    assert headroom == 0x60


def test_init_ending_on_a_step_is_not_full():
    # With no step between them, .init ending exactly on 64 KiB is not zero room.
    r, headroom = stage1_room.room(syms(_init_content_end=0x20000, _text_content_start=0x20000))
    assert "init" not in r and headroom > 0


def test_data_room_of_a_step_or_more_wins():
    r, headroom = stage1_room.room(syms(_text_content_start=0x1E000, _file_vital_end=0x100000))
    assert headroom == r["data"] == 0x20000


def test_built_stage1():
    elf = ROOT / "build/aura-raw.elf"
    nm = next((n for n in ("llvm-nm", "aarch64-linux-gnu-nm", "nm") if shutil.which(n)), None)
    if not elf.exists() or nm is None:
        pytest.skip("no Stage 1 build")
    out = subprocess.run([nm, str(elf)], capture_output=True, text=True, check=True).stdout
    s = {f[-1]: int(f[0], 16) for f in (l.split() for l in out.splitlines()) if len(f) == 3}
    if "_text_content_start" not in s:
        pytest.skip("not an aura-raw.ld link")
    # .text starts within one page of the end of .init, not on the next 64 KiB step.
    assert s["_text_content_start"] - s["_init_content_end"] < 0x4000
    if "_layout_step" not in s:
        return
    # The read-execute region ends on the first step after .rela.dyn, and .data starts there.
    step = s["_layout_step"]
    assert step == STEP
    assert s["_data_start"] == s["_rodata_end"] == stage1_room.to_step(s["_rodata_content_end"], step)
    for name in ("_smp_shared_start", "_smp_shared_end", "_file_end", "_stack_top", "_end"):
        assert s[name] % step == 0, name
    # The SMP_SHARED pages are .bss: past the file, so they take none of its room.
    assert s["_file_end"] <= s["_bss_start"] == s["_smp_shared_start"] < s["_smp_shared_end"]


def test_symbol_problems():
    names = {"_file_vital_end", "dt_set_dcpext_handoff"}
    assert stage1_room.symbol_problems(names) == []
    assert stage1_room.symbol_problems(names, forbid=["dt_set_dcpext_handoff"]) == \
        ["links dt_set_dcpext_handoff, which it must not"]
    assert stage1_room.symbol_problems(names, require=["dt_set_dcpext_handoff"]) == []
    assert stage1_room.symbol_problems(set(), require=["dt_set_dcpext_handoff"]) == \
        ["does not link dt_set_dcpext_handoff"]


def fake_nm(tmp_path, lines, status=0):
    nm = tmp_path / "nm"
    out = tmp_path / "nm.out"
    out.write_text("".join(f"{line}\n" for line in lines))
    nm.write_text(f"#!/bin/sh\ncat '{out}'\nexit {status}\n")
    nm.chmod(0o755)
    return nm


LAYOUT = ["000000000001e000 T _text_content_start", "000000000001dc68 T _init_content_end",
          "00000000000ad178 T _text_content_end", "00000000000e9000 T _rodata_content_end",
          "0000000000100000 T _data_start", "000000000011b538 T _file_vital_end"]


def room_cli(tmp_path, nm, *args):
    return subprocess.run([sys.executable, str(ROOT / "tools/stage1_room.py"), "unused.elf",
                           "--nm", str(nm), *args], capture_output=True, text=True)


def test_cli_symbol_checks(tmp_path):
    nm = fake_nm(tmp_path, LAYOUT + ["0000000000041458 T dt_set_dcpext_handoff"])
    assert room_cli(tmp_path, nm, "--require", "dt_set_dcpext_handoff").returncode == 0
    r = room_cli(tmp_path, nm, "--forbid", "dt_set_dcpext_handoff")
    assert r.returncode == 1 and "links dt_set_dcpext_handoff" in r.stderr
    nm = fake_nm(tmp_path, LAYOUT)
    assert room_cli(tmp_path, nm, "--forbid", "dt_set_dcpext_handoff").returncode == 0
    r = room_cli(tmp_path, nm, "--require", "dt_set_dcpext_handoff")
    assert r.returncode == 1 and "does not link dt_set_dcpext_handoff" in r.stderr


def test_cli_nm_failure_fails(tmp_path):
    # A broken nm must not let a --forbid check pass silently.
    nm = fake_nm(tmp_path, [], status=1)
    r = room_cli(tmp_path, nm, "--forbid", "dt_set_dcpext_handoff")
    assert r.returncode != 0
