# SPDX-License-Identifier: MIT
"""src/rtkit.c's coprocessor start against a scripted firmware (tests/rtkit_boot_host).

The whole of src/rtkit.c is compiled on the host behind a model ASC mailbox and an RTKit
firmware that can be told to misbehave as a DCP has on hardware: here, a legacy-mailbox DCP
that waits for its OSLog buffer answer and its log counter echo. Time only moves when aura
polls the mailbox, so an unbounded wait shows up as exit status 3 instead of a hung test.
"""
from pathlib import Path
import shutil
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
HOST = ROOT / "tests/rtkit_boot_host"

OSLOG_REQUEST = 1 << 1
OSLOG_COUNTER = 1 << 2

AURA_HEADERS = ("adt.h", "asc.h", "dart.h", "iova.h", "malloc.h", "memory.h", "sart.h", "soc.h",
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


OSLOG_OTHER_CHANNEL = 1 << 4
OSLOG_BUFFER_REPLY = "ep08 01"          # type 1 in bits 63:56
COUNTER = "ep08 0200000000001234"       # channel zero, count 0x1234


def test_legacy_mailbox_answers_the_oslog_buffer_request(host):
    """A legacy-mailbox DCP that powers on only once its OSLog buffer request is answered.

    Unanswered, the untimed start never returns (status 3), which is the silent stop after
    `rtkit(dcp): booting with version 12` of aura#584.
    """
    code, out = run(host, "boot", OSLOG_REQUEST)
    assert code == 0, out
    replies = [l for l in transcript(out) if l.strip().startswith(OSLOG_BUFFER_REPLY)]
    assert len(replies) == 1, out
    assert "unknown oslog message" not in out


def test_channel_zero_counter_is_echoed_before_quiesce(host):
    """The firmware takes no AP quiesce while a log counter is outstanding."""
    code, out = run(host, "boot", OSLOG_REQUEST | OSLOG_COUNTER)
    assert code == 0, out
    assert "quiesce=1" in out, out
    sent = [l.strip() for l in transcript(out)]
    # The exact counter goes back, before the quiesce request.
    assert COUNTER in sent, out
    assert sent.index(COUNTER) < sent.index("ep00 00b0000000000010"), out


def test_other_channels_are_not_echoed(host):
    code, out = run(host, "boot", OSLOG_REQUEST | OSLOG_COUNTER | OSLOG_OTHER_CHANNEL)
    assert code == 0, out
    assert not any(l.strip().startswith("ep08 02") for l in transcript(out)), out


def test_no_counter_echo_without_an_admitted_buffer(host):
    """A counter from a firmware this session gave no OSLog buffer stays unanswered."""
    code, out = run(host, "boot", OSLOG_COUNTER)
    assert "quiesce=0" in out, out
    assert not any(l.strip().startswith("ep08 02") for l in transcript(out)), out
