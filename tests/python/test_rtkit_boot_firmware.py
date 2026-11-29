# SPDX-License-Identifier: MIT
"""src/rtkit.c's coprocessor start against a scripted firmware (tests/rtkit_boot_host).

The whole of src/rtkit.c is compiled on the host behind a model ASC mailbox and an RTKit
firmware that can be told to misbehave as a DCP has on hardware. Time only moves when aura
polls the mailbox, so an unbounded wait shows up as exit status 3 instead of a hung test.
"""
from pathlib import Path
import shutil
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
HOST = ROOT / "tests/rtkit_boot_host"

SILENT_IOP = 1 << 0
OSLOG_REQUEST = 1 << 1
OSLOG_COUNTER = 1 << 2

AURA_HEADERS = ("adt.h", "asc.h", "dart.h", "iova.h", "malloc.h", "sart.h", "soc.h",
                "string.h", "types.h", "utils.h")


@pytest.fixture(scope="module")
def host(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("clang") or shutil.which("gcc")
    if not cc:
        pytest.skip("no host C compiler")
    tmp = tmp_path_factory.mktemp("rtkit_boot")
    (tmp / "src").mkdir()
    (tmp / "build").mkdir()
    (tmp / "build/build_cfg.h").write_text("")
    (tmp / "config.h").write_text("")
    shutil.copy(ROOT / "src/rtkit.c", tmp / "src/rtkit.c")
    shutil.copy(ROOT / "src/rtkit.h", tmp / "src/rtkit.h")
    for name in AURA_HEADERS:
        (tmp / "src" / name).write_text('#include "stubs.h"\n')
    binary = tmp / "rtkit-boot-host"
    subprocess.run([cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wno-unused-function",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined",
                    "-iquote", str(HOST), "-iquote", str(tmp / "src"),
                    str(tmp / "src/rtkit.c"), str(HOST / "firmware.c"), str(HOST / "main.c"),
                    "-o", str(binary)], check=True)
    return binary


def run(host, how, mode):
    proc = subprocess.run([str(host), how, str(mode)], capture_output=True, text=True,
                          env={"ASAN_OPTIONS": "detect_leaks=0"}, timeout=120)
    return proc.returncode, proc.stdout + proc.stderr


def transcript(out):
    return [line for line in out.splitlines() if line.startswith("  ep")]


def test_bounded_start_gives_up_on_a_silent_iop(host):
    """A DCP that answers HELLO and its endpoint map but never reports IOP power (aura#584)."""
    code, out = run(host, "bounded", SILENT_IOP)
    assert code == 1, out
    us = int(out.split(" us=")[1].split()[0])
    assert 5_000_000 <= us < 5_100_000, out
    assert "timed out waiting for IOP power state 0x20" in out


def test_untimed_start_still_waits_forever(host):
    """The unbounded rtkit_boot() the DCP used before: this is the hang the bound removes."""
    code, out = run(host, "boot", SILENT_IOP)
    assert code == 3, out


def test_bounded_start_is_the_untimed_exchange_when_firmware_answers(host):
    code_a, out_a = run(host, "boot", 0)
    code_b, out_b = run(host, "bounded", 0)
    assert code_a == 0 and code_b == 0, out_a + out_b
    assert transcript(out_a) == transcript(out_b)
    # No AP power wait was added: the last message aura sent is the AP power-on request.
    assert transcript(out_b)[-1].endswith("00b0000000000020")


def test_dcp_starts_legacy_mailboxes_bounded():
    """dcp_init() must not use the untimed start for any mailbox."""
    dcp = (ROOT / "src/dcp.c").read_text()
    start = dcp.index("bool booted =")
    stmt = dcp[start:dcp.index(";", start)]
    assert "rtkit_boot(" not in stmt, stmt
    assert "rtkit_boot_bounded(dcp->rtkit)" in stmt
