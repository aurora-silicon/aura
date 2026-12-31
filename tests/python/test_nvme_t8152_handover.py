# SPDX-License-Identifier: MIT
"""T8152: how boot stages pass the SSD on, against a model of its coprocessor.

The whole of src/nvme.c and src/rtkit.c is built once per stage (tests/nvme_t8152_host), so that a
stage starts with nothing of the one before it but the coprocessor and RAM. The times are a J873g's:
in its next start after a normal shutdown (iBoot's, or that of a stage that wrote) the firmware
works for 0.68 s before it shuts down or quiesces, else for 8 ms. With a write in between the Mac
took 0.46 to 0.62 s; the model does not know why, and takes 0.68 s then too.
"""
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]
HOST = ROOT / "tests/nvme_t8152_host"

HEADERS = ("adt.h", "asc.h", "assert.h", "dart.h", "iova.h", "malloc.h", "memory.h", "pcie.h",
           "pmgr.h", "sart.h", "soc.h", "string.h", "types.h", "utils.h", "xnuboot.h")
# syslog: a debug Stage 2 that prints the firmware's log. other: an image that does not take a
# session over, such as an older Stage 2.
STAGES = {"stage1": "", "stage2": "#define ESP_STAGE2\n",
          "syslog": "#define ESP_STAGE2\n#define RTKIT_SYSLOG\n", "other": ""}


@pytest.fixture(scope="module")
def host(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("nvme_t8152")
    flags = ["-std=gnu11", "-O1", "-g", "-Wall", "-Wno-unused-function", "-Wno-multichar",
             "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined"]
    # Each stage's own copy: the names the two files define get the stage's prefix.
    names = {n for name in ("nvme.c", "rtkit.c")
             for n in re.findall(r"^(?!static)\w[\w *]*?\b((?:nvme|rtkit)_\w+)(?=\(| =|;)",
                                 (ROOT / "src" / name).read_text(), re.M)}
    objects = []
    for stage, config in STAGES.items():
        src = tmp / stage / "src"
        src.mkdir(parents=True)
        (tmp / stage / "build").mkdir()
        (tmp / stage / "build/build_cfg.h").write_text(
            "#define CHAINLOADING\n" + config +
            "".join(f"#define {n} {stage}_{n}\n" for n in sorted(names)))
        (tmp / stage / "config.h").write_text("")
        for name in HEADERS:
            (src / name).write_text('#include "stubs.h"\n')
        for name in ("nvme.c", "nvme.h", "rtkit.c", "rtkit.h"):
            shutil.copy(ROOT / "src" / name, src / name)
        for name in ("nvme", "rtkit"):
            objects.append(str(tmp / f"{stage}-{name}.o"))
            subprocess.run([*host_cc(), *flags, "-iquote", str(HOST), "-iquote", str(src), "-c",
                            str(src / f"{name}.c"), "-o", objects[-1]], check=True)
    binary = tmp / "nvme-t8152-host"
    subprocess.run([*host_cc(), *flags, "-iquote", str(HOST), str(HOST / "ans.c"),
                    str(HOST / "main.c"), *objects, "-o", str(binary)], check=True)
    return binary


class Run:
    """The words run, each with its result and the time it took, and what was left at the end."""

    def __init__(self, binary, words):
        proc = subprocess.run([str(binary), *words.split()], capture_output=True, text=True,
                              env={"ASAN_OPTIONS": "detect_leaks=0"}, timeout=120)
        self.out = proc.stdout + proc.stderr
        assert proc.returncode == 0, self.out
        self.words = re.findall(r"^([a-z][\w=-]*)(?: ok=(\d))? ms=(\d+)$", self.out, re.M)
        assert [w[0] for w in self.words] == words.split(), self.out
        end = re.search(r"^end (.*)$", self.out, re.M)[1]
        self.end = {k: int(v) for k, v in (item.split("=") for item in end.split())}
        assert self.end["broken"] == 0, self.out

    def ok(self, word):
        return [w[1] == "1" for w in self.words if w[0] == word]

    def ms(self, word):
        return [int(w[2]) for w in self.words if w[0] == word]


@pytest.fixture
def run(host):
    return lambda words: Run(host, words)


# A Stage 1 that spent an aura-try marker closes with a normal shutdown.
STAGE1_TRIAL = "stage1 open read write flush close ms=54 "
STAGE1 = "stage1 open read close ms=54 "
# Stage 2 to U-Boot needs ANS for the SEP step alone, 0.8 s before the jump.
STAGE2_UBOOT = "stage2 payload sep ms=800 jump close"


def test_the_model_waits_as_the_mac_did(run):
    """A Stage 1 that only read waits, and Stage 2 after it does not. One that wrote shuts the
    controller down, and Stage 2 waits as well."""
    r = run(STAGE1 + "stage2 open read close")
    assert r.ok("close") == [True, True] and r.end["hello"]
    assert 600 < r.ms("close")[0] < 700
    assert r.ms("close")[1] < 20
    r = run(STAGE1_TRIAL + "stage2 open read close")
    assert 550 < r.ms("close")[0] < 650
    assert 600 < r.ms("close")[1] < 700
    assert r.end["marker"] and r.end["hello"]


def test_the_close_says_what_it_waited_for(run):
    r = run(STAGE1)
    line = re.search(r"nvme: shutdown (\d+) ms: queues (\d+) ms, disable (\d+) ms, "
                     r"RTKit quiesce (\d+) ms; ANS up (\d+) ms\n.*nvme: controller disabled, "
                     r"RTKit quiesced", r.out)
    assert line, r.out
    total, queues, disable, quiesce, up = map(int, line.groups())
    assert queues == disable == 0 and quiesce > 600 and quiesce <= total <= up
    assert "shutdown+disable" in run(STAGE1_TRIAL).out


@pytest.mark.parametrize("busy_ms", (4000, 7000, 50000))
def test_a_busy_ssd_is_waited_for(run, busy_ms):
    """To give up resets the Mac without a shutdown, and the next start finds the SSD busy again."""
    r = run(f"fw-work={busy_ms} " + STAGE1)
    assert r.ok("close") == [True] and r.end["hello"], r.out
    assert busy_ms - 200 < r.ms("close")[0] < busy_ms + 200


def test_an_ssd_that_never_quiesces_is_given_up(run):
    """Within the watchdog's 178 s, and the log says what it waited for."""
    r = run("fw-no-quiesce " + STAGE1)
    assert r.ok("close") == [False]
    assert 59000 < r.ms("close")[0] < 62000
    assert re.search(r"RTKit quiesce FAILED 6\d{4} ms; ANS up 6\d{4} ms", r.out), r.out


def test_stage2_leaves_ans_open_until_the_jump(run):
    """The SEP step's session has the 0.8 s of the SEP's own wait to finish the firmware's work."""
    r = run(STAGE1_TRIAL + STAGE2_UBOOT)
    assert r.ok("payload") + r.ok("sep") == [True, True] and all(r.ok("close")), r.out
    assert r.ms("sep")[0] < 10 and r.ms("close")[1] < 20, r.out
    assert r.end["hello"] and r.end["sart"] == 4 + 3 + 3


def test_a_jump_before_the_firmware_is_done_waits_for_it(run):
    """Closing late never costs more than closing early did."""
    r = run(STAGE1_TRIAL + "stage2 payload sep ms=200 jump close")
    assert 400 < r.ms("close")[-1] < 500
    assert r.end["hello"]


def test_ans_stays_usable_until_the_jump(run):
    r = run(STAGE1 + "stage2 payload sep read jump close")
    assert r.ok("read") == [True, True] and r.end["hello"]


def test_a_failed_boot_closes_ans_for_the_proxy(run):
    """payload.c: boot_failed drops nvme_keep_running_for_linux and closes, with no next stage."""
    r = run(STAGE1_TRIAL + "stage2 payload sep keep=0 close")
    assert all(r.ok("close")) and r.end["hello"]


@pytest.mark.parametrize("trouble, says", [
    ("fw-no-quiesce", "IOP power transition timed out"),
    ("fw-crash-in-quiesce", "model ANS panic"),
])
def test_no_jump_when_ans_does_not_quiesce(run, trouble, says):
    r = run(STAGE1_TRIAL + "stage2 payload sep ms=800 " + trouble + " jump close close")
    assert r.ok("sep") == [True] and r.ok("close") == [True, False, False], r.out
    assert says in r.out and "retaining DMA resources until reboot" in r.out


def test_log_records_during_the_close_are_acknowledged(run):
    r = run(STAGE1_TRIAL + "stage2 payload sep fw-log=7 ms=100 jump close")
    assert all(r.ok("close")) and r.end["hello"] and not r.end["unanswered"]


# A stage that leaves its session to Stage 2 while the firmware is still busy with its start
LEFT = "stage1 open read leave ms=54 "


def handshakes(r):
    return r.out.count("booting with version")


def test_stage2_takes_over_a_running_session(run):
    """No second handshake and no new buffers, and ANS closes as always for the next owner."""
    r = run(LEFT + "stage2 open read keep=1 ms=1300 jump close")
    assert all(r.ok("open") + r.ok("read") + r.ok("close")), r.out
    assert r.ms("open")[1] < 10 and r.ms("close")[0] < 20
    assert handshakes(r) == 1 and r.end["sart"] == 4 + 3
    assert r.end["hello"] and not r.end["unanswered"]


def test_stage2_closes_a_running_session_it_did_not_use(run):
    r = run(LEFT + "stage2 ms=1000 jump close")
    assert r.ok("close") == [True] and r.end["hello"] and handshakes(r) == 1


def test_stage2_to_uboot_keeps_the_running_session_for_the_sep(run):
    r = run(LEFT + STAGE2_UBOOT)
    assert r.ok("payload") + r.ok("sep") + r.ok("close") == [True, True, True], r.out
    assert max(r.ms("payload") + r.ms("sep") + r.ms("close")) < 20
    assert r.end["hello"] and handshakes(r) == 1 and r.end["sart"] == 4 + 3


def test_a_closed_session_gets_the_usual_handshake(run):
    r = run(STAGE1 + "stage2 open read close")
    assert "adopting" not in r.out and handshakes(r) == 2 and r.end["hello"]


def test_log_records_between_the_stages_are_acknowledged(run):
    """The firmware takes no command once its log of 8 is unread; a start alone fills 7."""
    r = run(LEFT + "fw-log=7 stage2 open read jump close")
    assert all(r.ok("open") + r.ok("read") + r.ok("close")), r.out
    assert r.end["hello"] and not r.end["unanswered"]


def test_a_debug_stage2_does_not_look_for_the_log_it_did_not_grant(run):
    r = run(LEFT + "syslog open read close open read close")
    assert all(r.ok("open") + r.ok("read") + r.ok("close")), r.out
    # The second session is its own, and so is that one's log.
    assert r.out.count("syslog: [model]record") == 7 and not r.end["unanswered"]


def test_a_busy_firmware_is_waited_for(run):
    r = run(LEFT + "fw-slow-disable=1600 stage2 open fw-slow-disable=0 read jump close")
    assert all(r.ok("open") + r.ok("read") + r.ok("close")), r.out


@pytest.mark.parametrize("trouble, says", [
    ("fw-crash", "model ANS panic"),
    ("fw-slow-disable=20000", "NOT disabled"),
    ("fw-never-ready", "timeout while waiting for CSTS.RDY to be set"),
    ("fw-refuses=5", "create cq command failed"),
    ("fw-refuses=1", "create sq command failed"),
])
def test_no_jump_when_the_session_cannot_be_taken_over(run, trouble, says):
    """And no normal shutdown, which would hide from the next start that this one failed."""
    r = run(LEFT + trouble + " stage2 open close jump close")
    assert r.ok("open") == [True, False] and r.ok("close") == [False, False], r.out
    assert says in r.out and not r.end["shut-down"]
    assert trouble != "fw-crash" or r.ms("open")[1] < 10, r.out


@pytest.mark.parametrize("left", [STAGE1, LEFT])
def test_linux_is_told_that_ans_is_on(run, left):
    """The device tree is written while Stage 2 has the session open."""
    r = run(left + "stage2 payload sep tree jump close")
    assert r.ok("tree") == [True] and all(r.ok("close")), r.out


@pytest.mark.parametrize("adt", [0, 2, 3])
def test_another_mac_is_not_asked_for_a_running_session(run, adt):
    """M1 to M3 have no nvme-secure- property, M4 has nvme-secure-bar, which nvme_init() asks for
    first. The registers are elsewhere there; the model counts each access as a broken rule."""
    r = run(f"adt={adt} stage2 payload close")
    assert r.ok("payload") + r.ok("close") == [True, True] and r.ms("payload") == [0], r.out


def test_other_images_cannot_use_a_running_session(run):
    """Why Stage 1 has to know which image it starts."""
    r = run(LEFT + "other open")
    assert r.ok("open") == [True, False] and "did not receive HELLO" in r.out


# Stage 1 after a boot that went well, with an image that takes ANS over
S1 = "stage1 iboot-count=0 open read takes-over close ms=54 "
S1_TRIAL = "stage1 iboot-count=0 open read write flush takes-over close ms=54 "
S2 = "stage2 open read keep=1 ms=1300 jump close"


def boots(run, *each):
    """The Mac boots once per argument. Nothing outlasts the reset in between but the flash, and
    there the firmware finds whether a normal shutdown ended the boot before. Three boots of a
    J873g after one without took 1.2, 1.5 and about 3 s to start the controller, all others 4 ms."""
    done, before = [], ""
    for words in each:
        done.append(run(before + words))
        before = "" if done[-1].end["shut-down"] else "fw-recovers "
    return done


def left_running(r):
    return "handing the live ANS session on" in r.out


@pytest.mark.parametrize("stage1", [S1, S1_TRIAL])
def test_stage1_leaves_ans_running_for_an_image_that_takes_it_over(run, stage1):
    """Nobody waits: not for the firmware's start-up work, and not for a normal shutdown after an
    aura-try marker that is on flash already."""
    r = run(stage1 + S2)
    assert all(r.ok("open") + r.ok("read") + r.ok("close")), r.out
    assert max(r.ms("close")) < 20
    assert r.end["marker"] == (stage1 == S1_TRIAL)
    assert handshakes(r) == 1 and r.end["sart"] == 4 + 3 and r.end["hello"]


@pytest.mark.parametrize("write", ["write", "write fw-flush-fails flush", "write flush write"])
def test_a_write_that_was_not_flushed_gets_the_full_close(run, write):
    r = run(S1_TRIAL.replace("write flush", write) + S2)
    assert "shutdown+disable" in r.out and not left_running(r)
    assert r.end["marker"] and r.end["hello"], r.out


@pytest.mark.parametrize("trouble", ["fw-never-ready", "fw-refuses=5", "fw-refuses=1"])
def test_trouble_with_running_sessions_does_not_repeat(run, trouble):
    """A firmware that cannot go on with Stage 2 in the same session does so in every boot."""
    first, second = boots(run, S1 + trouble + " stage2 open close", S1 + trouble + " " + S2)
    assert left_running(first) and first.ok("open") == [True, False], first.out
    assert not left_running(second) and all(second.ok("open") + second.ok("close")), second.out


@pytest.mark.parametrize("failure", [
    "",                                         # Stage 2 hangs before it opens ANS
    "fw-crash stage2 open close",
    "fw-slow-disable=20000 stage2 open close",  # the controller does not stop
    "stage2 open read keep=1",                  # Stage 2 hangs with ANS open
    STAGE2_UBOOT,                               # U-Boot hangs, or Linux before it uses ANS
    S2,                                         # Linux starts and finds no SSD
])
def test_after_any_failed_boot_ans_is_closed(run, failure):
    """None of them ends in a normal shutdown, however the reset comes. iBoot's count is not needed
    for that, and it misses the last one: a kernel had started."""
    first, second = boots(run, S1 + failure, S1 + S2)
    assert left_running(first) and not left_running(second), second.out
    assert "slow start 1" in second.out
    assert all(second.ok("open") + second.ok("read") + second.ok("close")), second.out


@pytest.mark.parametrize("count", ["iboot-count=1 ", ""])
def test_iboots_count_is_enough_too(run, count):
    """Stage 2 wrote a log and shut ANS down for that, then the boot failed. Or Stage 1 cannot
    read iBoot's record."""
    first, second = boots(run, S1 + "stage2 open read write flush keep=1 jump close",
                          S1.replace("iboot-count=0 ", count) + S2)
    assert left_running(first) and first.end["shut-down"], first.out
    assert not left_running(second) and "slow start 0" in second.out, second.out
    assert all(second.ok("open") + second.ok("close"))


def test_a_slow_start_counts_for_the_whole_stage(run):
    """chainload_load() starts ANS again after an I/O error, and the firmware has recovered then."""
    r = boots(run, S1, "stage1 iboot-count=0 open close open read takes-over close ms=54 " + S2)[1]
    assert r.ms("open")[0] > 1000 > 100 > r.ms("open")[1]
    assert not left_running(r) and all(r.ok("open") + r.ok("close")), r.out


def test_other_images_get_ans_closed(run):
    r = run("stage1 iboot-count=0 open read close ms=54 other open read jump close")
    assert not left_running(r) and r.end["hello"], r.out


def test_a_failed_hand_over_stops_the_jump(run):
    """Deleting the I/O queues is the last thing Stage 1 asks of ANS."""
    r = run(S1.replace("close", "fw-crash close"))
    assert r.ok("close") == [False], r.out


def test_a_firmware_that_never_quiesces_stops_stage2_not_stage1(run):
    """aura#1043: Stage 1 gave up on this wait. It no longer asks; Stage 2 still has to."""
    r = run(S1.replace("read", "read fw-no-quiesce") + S2)
    assert all(r.ok("open") + r.ok("read")) and r.ok("close") == [True, False], r.out
