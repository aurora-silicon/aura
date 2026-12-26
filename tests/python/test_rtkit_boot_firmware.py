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

SMC_LIVE = 1 << 15
SMC_ASLEEP = 1 << 16
SMC_DEAD = 1 << 17
SMC_GUEST_REPLY = 1 << 18
SMC_BAD_SHMEM_EDGE = 1 << 19
SMC_NO_SRAM_RANGE = 1 << 20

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
    for name in ("rtkit.c", "rtkit.h", "smc.c", "smc.h"):
        shutil.copy(ROOT / "src" / name, tmp / "src" / name)
    for name in AURA_HEADERS:
        (tmp / "src" / name).write_text('#include "stubs.h"\n')
    binary = tmp / "rtkit-boot-host"
    subprocess.run([cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wno-unused-function",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined",
                    "-iquote", str(HOST), "-iquote", str(tmp / "src"),
                    str(tmp / "src/rtkit.c"), str(tmp / "src/smc.c"), str(HOST / "firmware.c"), str(HOST / "main.c"),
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


WARM_CRASH = 1 << 6
CRASHLOG_OUTSIDE_SART = 1 << 7


def test_warm_start_without_crash_is_not_a_crash(host):
    """ANS after a power cycle under kept state: HELLO, endpoint map, power report, AP on."""
    code, out = run(host, "warm", 0)
    assert code == 0, out
    assert "crashed_in_warm_start=0" in out, out


def test_warm_start_crash_reads_the_inherited_crash_log(host):
    """aura#613: a warm start that crashes after the endpoint map.

    The crash message names the log buffer an earlier stage granted; it lies inside a SART
    entry, so the log is decoded, and the start counts as a crash in the warm start (which the
    NVMe start may reset).
    """
    code, out = run(host, "warm", WARM_CRASH)
    assert code == 1, out
    assert "IOP crashed!" in out, out
    assert "== CRASH INFO ==" in out, out
    assert "host test panic" in out, out
    assert "crashed_in_warm_start=1" in out, out


def test_warm_start_crash_log_outside_sart_is_not_read(host):
    """A crash log address no SART entry covers is reported and never read."""
    code, out = run(host, "warm", WARM_CRASH | CRASHLOG_OUTSIDE_SART)
    assert code == 1, out
    assert "outside the SART entries; not read" in out, out
    assert "== CRASH INFO ==" not in out, out
    assert "crashed_in_warm_start=1" in out, out


IDLE_LATE = 1 << 8
IDLE_NEVER = 1 << 9
IDLE_SEND_FULL = 1 << 10
AP_IDLE_NEVER = 1 << 11
IDLE_CPU_BUSY = 1 << 12


def test_idle_acknowledged_in_time(host):
    code, out = run(host, "idle", 0)
    assert code == 0, out
    assert "first=1 late=0 asks=1 cpu_running=0" in out, out


def test_late_idle_is_waited_for_without_asking_again(host):
    """aura#613: an IDLE acknowledged after the first wait gave up. The same request is waited
    for, IDLE is asked only once, and the CPU is stopped only after the acknowledgement."""
    code, out = run(host, "idle", IDLE_LATE)
    assert code == 0, out
    assert "IOP power transition timed out" in out, out
    assert "first=0 late=1 asks=1 cpu_running=0" in out, out


def test_idle_never_acknowledged_leaves_the_cpu_to_the_caller(host):
    code, out = run(host, "idle", IDLE_NEVER)
    assert code == 1, out
    assert "first=0 late=0 asks=1 cpu_running=1" in out, out


@pytest.mark.parametrize("mode,why", [
    (IDLE_SEND_FULL, "unable to send shutdown message"),
    (AP_IDLE_NEVER, "AP power transition timed out"),
])
def test_idle_never_sent_is_not_waited_for(host, mode, why):
    """aura#790 review: IDLE never reached the firmware (the mailbox stayed full, or the AP
    transition failed), so there is no acknowledgement to wait for: no second wait."""
    code, out = run(host, "idle", mode)
    assert code == 1, out
    assert why in out, out
    assert "first=0 late=0 asks=0 cpu_running=1 waited_ms=0" in out, out


def test_idle_acknowledged_but_cpu_busy_is_not_waited_for(host):
    """IDLE was acknowledged in time and only stopping the CPU failed: no second wait."""
    code, out = run(host, "idle", IDLE_CPU_BUSY)
    assert code == 1, out
    assert "first=0 late=0 asks=1 cpu_running=1 waited_ms=0" in out, out


IDLE_COUNTER = 1 << 13
IDLE_NOT_SHOWN = 1 << 14


def test_idle_stop_serves_the_mailbox_until_the_cpu_stopped(host):
    """A firmware that acknowledges the idle, then has one more log counter to hand over.

    With the mailbox closed at the acknowledgement it would never reach its idle loop.
    """
    code, out = run(host, "idle_stop", IDLE_COUNTER)
    assert code == 0, out
    assert "running=0 idle=1 recv_off=1" in out, out
    assert transcript(out)[-1].strip() == "ep08 0200000000000099", out
    assert "not stopped" not in out, out


def test_idle_stop_stops_a_cpu_that_does_not_show_its_idle(host):
    """Both idles acknowledged and nothing in the CPU's status: said, and stopped all the same."""
    code, out = run(host, "idle_stop", IDLE_NOT_SHOWN)
    assert code == 0, out
    assert "running=0 idle=0 recv_off=1" in out, out
    assert "idle, but not stopped: CPU status 0x4c" in out, out
    assert int(out.split("took=")[1].split()[0]) < 10000, out


OFFW_WRITTEN = "smc=1 write=1 writes=1 key=4d425345 value=6f666677"


def test_live_guest_smc_session_is_taken_over(host):
    """Windows drove the SMC and left a notification unread: no handshake, and no wait for one."""
    code, out = run(host, "smc", SMC_LIVE)
    assert code == 0, out
    assert OFFW_WRITTEN + " wakes=0 open_ms=0" in out, out


@pytest.mark.parametrize("mode", [SMC_ASLEEP, 0], ids=["asleep", "stopped"])
def test_smc_without_a_guest_session_is_woken(host, mode):
    """aura#960 review: no Windows SMC driver ran (Windows Setup), so the SMC is as aura's own
    smc_shutdown() left it: its CPU run bit is set, and it answers only after the handshake."""
    code, out = run(host, "smc", mode)
    assert code == 0, out
    assert OFFW_WRITTEN + " wakes=1 " in out, out


def test_dead_smc_gives_up_in_bounded_time(host):
    code, out = run(host, "smc", SMC_DEAD)
    assert code == 1, out
    assert "smc=0 write=0 writes=0" in out, out
    assert int(out.split("open_ms=")[1].split()[0]) <= 6000, out


def test_late_guest_read_reply_is_dropped_before_shmem(host):
    """aura#960 review: a late guest SMC read answer (result 0, value 100 -> 0x0000006400013000)
    has bits >= 2^32 and low two bits clear, so it must be rejected against the SMC's ADT SRAM
    range rather than treated as shmem."""
    code, out = run(host, "smc", SMC_LIVE | SMC_GUEST_REPLY)
    assert code == 0, out
    assert OFFW_WRITTEN + " wakes=0 open_ms=0" in out, out
    assert "ignoring pre-init msg 0x0000006400013000" in out, out


def test_unaligned_or_truncated_shmem_candidates_are_dropped(host):
    """Candidates inside the SRAM range that are unaligned or lack room for the shmem page are
    dropped until the valid shmem address arrives."""
    code, out = run(host, "smc", SMC_LIVE | SMC_BAD_SHMEM_EDGE)
    assert code == 0, out
    assert OFFW_WRITTEN + " wakes=0 open_ms=0" in out, out


def test_adopted_smc_without_adt_sram_range_refuses_takeover(host):
    """When adopting a running SMC without a valid ADT SRAM range, fail closed rather than
    accepting an arbitrary pre-init reply as a writable address."""
    code, out = run(host, "smc", SMC_LIVE | SMC_GUEST_REPLY | SMC_NO_SRAM_RANGE)
    assert code == 1, out
    assert "smc=0 write=0 writes=0" in out, out
