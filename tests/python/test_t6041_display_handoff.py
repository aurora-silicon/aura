# SPDX-License-Identifier: MIT
"""T6041 (M4 Pro J616s) display handoff without a /chosen opt-in.

Builds tests/t6041_display_host.c with the tree's src/kboot_display_handoff.c, the host stand-in
headers of tests/t8122_display_host/ and aura's libfdt (ASan, UBSan), and runs every scenario:
a supported boot with no chosen property publishes the existing contract; an unsupported chip,
board, firmware or device tree gets nothing at all; every missing ADT node and failed validation publishes
nothing. The ADT, the MMIO and the device tree are synthetic; no hardware is exercised.
"""
from pathlib import Path
import re
import shutil
import subprocess
import sys

import pytest
from host_compiler import display_handoff_sources, host_cc

ROOT = Path(__file__).resolve().parents[2]
LIBFDT = ["fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_wip.c", "fdt_sw.c", "fdt_empty_tree.c",
          "fdt_strerror.c", "fdt_addresses.c"]


@pytest.fixture(scope="module")
def host(tmp_path_factory):
    return build_host(tmp_path_factory.mktemp("t6041"))


def build_host(tmp, unknown_profile=False, host_source="t6041_display_host.c", defines=()):
    cc = host_cc()
    if not shutil.which(cc[0]):
        pytest.skip("no host C compiler")
    src = tmp / "src"
    src.mkdir()
    # The code under test next to the stand-ins, so that its #include "utils.h" finds them
    code = (ROOT / "src/kboot_display_handoff.c").read_text()
    if sys.platform == "darwin":
        # The host fixture has no aura ELF linker script; retain a dedicated Mach-O section.
        code = code.replace('section(".init.t6050")', 'section("__TEXT,__t6050_init")')
    if unknown_profile:
        # An unqualified profile must never match even when the loaded firmware is unknown too.
        # The 26.6.2 row of the block's firmware rows, which dcp_soc_t6041 runs.
        start = code.index("static const struct dcp_fw dcp_fws_t6041_block[] = {")
        end = code.index("\n};", start)
        record = code[start:end]
        assert record.count(".os_fw = V26_6_2,") == 1
        assert ".fws = dcp_fws_t6041_block," in code[code.index(
            "static const struct dcp_soc dcp_soc_t6041 = {"):]
        code = code[:start] + record.replace(".os_fw = V26_6_2,", ".os_fw = V_UNKNOWN,") + code[end:]
    (src / "kboot_display_handoff.c").write_text(code)
    handoff_srcs = display_handoff_sources(ROOT)
    for name in handoff_srcs:
        if name != "kboot_display_handoff.c":
            shutil.copy(ROOT / "src" / name, src)
        hdr = ROOT / "src" / name.replace(".c", ".h")
        if hdr.exists():
            shutil.copy(hdr, src)
    shutil.copy(ROOT / "tests/t6041_display_host.c", src)
    if host_source != "t6041_display_host.c":
        shutil.copy(ROOT / "tests" / host_source, src)
    for header in (ROOT / "tests/t8122_display_host").glob("*.h"):
        shutil.copy(header, src)
    binary = tmp / "t6041-display-host"
    subprocess.run(
        [*cc, "-std=gnu11", "-D_GNU_SOURCE", "-O1", "-g", "-Wall", "-Wno-unused-function",
         "-Wno-format", "-Wno-format-truncation", "-fsanitize=address,undefined",
         "-fno-omit-frame-pointer", "-fno-sanitize-recover=undefined",
         *(f"-D{d}" for d in defines), "-I", str(src), "-I", str(ROOT / "src"),
         str(src / host_source), *(str(src / name) for name in handoff_srcs),
         *(str(ROOT / "src/libfdt" / f) for f in LIBFDT), "-o", str(binary)],
        check=True,
    )
    return binary


def scenarios(binary):
    out = subprocess.run([str(binary), "list"], check=True, capture_output=True, text=True)
    return out.stdout.split()


def run(binary, scenario):
    env = {"ASAN_OPTIONS": "detect_leaks=0", "PATH": "/usr/bin:/bin"}
    return subprocess.run([str(binary), scenario], capture_output=True, text=True, env=env)


SCENARIOS = re.findall(r'^    \{"([a-z0-9-]+)", (?:PUBLISH|NOTHING|REFUSE|REFUSE_NO_OSLOG),',
                       (ROOT / "tests/t6041_display_host.c").read_text(), re.M)


def test_scenario_list_matches(host):
    assert scenarios(host) == SCENARIOS
    assert sorted(REASONS) == sorted(SCENARIOS)
    for required in ("publish", "wrong-chip", "other-board", "no-display-dt", "no-adt-nub",
                     "no-adt-dart-dcp", "wrong-os", "not-running", "outside-segment"):
        assert required in SCENARIOS


PUBLISHED = "handoff published (firmware "
NOT_DESCRIBED = "the device tree does not describe the display block"
# The log line of the check each scenario is meant to reach, so that none passes for another reason
REASONS = {
    "publish": PUBLISHED,
    "external": PUBLISHED,
    "external-refuse": PUBLISHED,
    "stale-optin": PUBLISHED,
    "stale-optin-zero": PUBLISHED,
    "repeat": "handoff already published",
    "oslog-in-memreserve": "lies inside /memreserve/",
    "os-26-7-train": PUBLISHED,
    "wrong-chip": "not a T6040 (chip 0x6041): nothing done",
    "other-board": PUBLISHED,
    "no-adt-disp0": "the ADT has no /arm-io/dcp, iop-dcp-nub or disp0: nothing done",
    "j614-no-optin": PUBLISHED,
    "j614-optin": PUBLISHED,
    "j616c": PUBLISHED,
    "j616c-external": PUBLISHED,
    "j616c-on-t6040": "not a T6041 (chip 0x6040): nothing done",
    "j614c": PUBLISHED,
    "j614c-external": PUBLISHED,
    "j614c-on-t6040": "not a T6041 (chip 0x6040): nothing done",
    "no-display-dt": NOT_DESCRIBED,
    "no-dcp-alias": NOT_DESCRIBED,
    "wrong-dcp-compat": NOT_DESCRIBED,
    "wrong-disp-compat": NOT_DESCRIBED,
    "no-adt-nub": "the ADT has no /arm-io/dcp, iop-dcp-nub or disp0: nothing done",
    "no-adt-dart-dcp": "ADT dcp/dart-dcp/dart-disp0 not as expected",
    "no-adt-dart-disp0": "ADT dcp/dart-dcp/dart-disp0 not as expected",
    "no-adt-dcp-reg": "ADT dcp/dart-dcp/dart-disp0 not as expected",
    "no-adt-vram": "no /vram",
    "no-adt-carveouts": "no /chosen/carveout-memory-map",
    "no-adt-pt-region": "no /arm-io/dart-dcp/pt-region-23",
    "no-adt-clock-gates": "no ADT /arm-io/dcp clock-gate has a PMGR power state",
    "wrong-os": "no qualified OS firmware for apple,t6041-dcp: nothing done",
    "unknown-os": "no qualified OS firmware for apple,t6041-dcp: nothing done",
    "stale-optin-wrong-os": "no qualified OS firmware for apple,t6041-dcp: nothing done",
    "no-disp-alias": NOT_DESCRIBED,
    "stale-optin-no-dcp": NOT_DESCRIBED,
    "stale-optin-wrong-disp": NOT_DESCRIBED,
    "bad-uuid": "no well-formed ADT uuid",
    "not-preloaded": "iBoot did not leave the dcp firmware loaded and running",
    "not-running": "DCP not running, leaving dart-dcp unlocked",
    "power-off": "display power domain not active",
    "disp-unlocked": "DCP not running or its DARTs not locked",
    "outside-segment": "outside the firmware segments",
    "wrong-dcp-reg": "ADT dcp/dart-dcp/dart-disp0 not as expected",
    "wrong-sid": "dcp iommus is not <&dart 23>",
    "dcp-enabled": 'dcp is not status "disabled"',
    "display-enabled": 'display is not status "disabled"',
    "dart-enabled": 'the DART of the display nodes is not status "disabled"',
    "mbox-enabled": "dcp mailbox missing or enabled",
    "no-piodma": "device tree has no dcp/disp0/disp0-piodma aliases",
    "segment-reserved": "overlaps /reserved-memory/other@0",
    "oslog-straddles": "straddles /memreserve/",
    "dt-full": "DT write failed (full?); handoff NOT published, nothing changed",
}


@pytest.mark.parametrize("scenario", SCENARIOS)
def test_t6041_scenario(host, scenario):
    result = run(host, scenario)
    assert result.returncode == 0, result.stdout + result.stderr
    assert REASONS[scenario] in result.stdout, result.stdout
    if REASONS[scenario] != PUBLISHED and scenario != "repeat" and scenario != "oslog-in-memreserve":
        assert PUBLISHED not in result.stdout, result.stdout
    assert result.stdout.rstrip().endswith(f"{scenario}: pass"), result.stdout
    assert "FAIL" not in result.stdout, result.stdout


def test_publish_without_chosen_property(host):
    out = run(host, "publish").stdout
    assert "ok   no /chosen/aurora,t6041-dcp in the device tree handed to aura" in out
    assert "handoff published" in out
    assert "not armed" not in out


def test_unsupported_dt_does_nothing(host):
    out = run(host, "no-display-dt").stdout
    assert "the device tree does not describe the display block" in out
    assert "nothing done: no MMIO access at all" in out


def test_t6041_record_has_no_optin():
    source = (ROOT / "src/kboot_display_handoff.c").read_text()
    start = source.index("static const struct dcp_soc dcp_soc_t6041 = {")
    record = source[start:source.index("\n};", start)]
    assert ".optin" not in record
    assert 'optin_name = "aurora,t6041-dcp"' not in source
    assert "aurora,t6041-dcp" not in (ROOT / "src/kboot.c").read_text()


def test_other_socs_keep_their_optin():
    source = (ROOT / "src/kboot_display_handoff.c").read_text()
    for soc, optin in (("t6030", "aurora,t6030-dcp"), ("t8122", "aurora,t8122-dcp"),
                       ("j613_25g83", "aurora,t8122-dcp"), ("t6031", "aurora,t6031-dcp")):
        start = source.index(f"static const struct dcp_soc dcp_soc_{soc} = {{")
        record = source[start:source.index("\n};", start)]
        assert f'.optin = "{optin}",' in record, soc


def test_t8122_handoff_unchanged():
    """The T8122 host suite, including its unarmed (no opt-in) scenario."""
    if not shutil.which(host_cc()[0]) or not shutil.which("dtc"):
        pytest.skip("needs a host C compiler and dtc")
    result = subprocess.run(["sh", str(ROOT / "tests/run-t8122-display-handoff.sh")],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stdout[-4000:] + result.stderr[-4000:]
    assert "T8122 display handoff: every scenario passes" in result.stdout


@pytest.mark.parametrize("scenario", ["wrong-os", "unknown-os", "stale-optin-wrong-os",
                                      "stale-optin-no-dcp", "stale-optin-wrong-disp"])
def test_unqualified_profile_does_nothing(host, scenario):
    result = run(host, scenario)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "nothing done: the device tree is byte for byte unchanged" in result.stdout
    assert "nothing done: no MMIO access at all" in result.stdout


def test_unknown_profile_does_not_match_unknown_firmware(tmp_path):
    binary = build_host(tmp_path, unknown_profile=True)
    result = run(binary, "unknown-os")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "no qualified OS firmware for apple,t6041-dcp: nothing done" in result.stdout
    assert "nothing done: the device tree is byte for byte unchanged" in result.stdout
    assert "nothing done: no MMIO access at all" in result.stdout


@pytest.fixture(scope="module")
def t6050_host(tmp_path_factory):
    return build_host(tmp_path_factory.mktemp("t6050"), host_source="t6050_display_host.c",
                      defines=("ESP_STAGE2",))


@pytest.fixture(scope="module")
def t6050_stage1_host(tmp_path_factory):
    return build_host(tmp_path_factory.mktemp("t6050s1"), host_source="t6050_display_host.c")


T6050_SCENARIOS = re.findall(r'^    \{"(t6050-[a-z0-9.-]+)",\s+"',
                             (ROOT / "tests/t6050_display_host.c").read_text(), re.M)
T6050_ADOPTED = "dcp and disp0 are enabled already: the kernel adopts the internal DCP"
T6050_REFUSED = "internal display handoff refused; the boot framebuffer keeps the panel"
# As REASONS: the log line of the path each T6050 scenario is meant to take
T6050_REASONS = {
    "t6050-27.3": "internal display handed off: firmware ",
    "t6050-27.3-any-os": "internal display handed off: firmware ",
    "t6050-27.3-hybrid-hdmi": "dcpext0: 4 route node(s) enabled",
    "t6050-adopted": T6050_ADOPTED,
    "t6050-adopted-existing-pmc": T6050_ADOPTED,
    "t6050-adopted-pmc-other-bus": T6050_ADOPTED,
    "t6050-adopted-pmc-nested-bus": T6050_ADOPTED,
    "t6050-adopted-pmc-mismatch": "could not publish the PMC metadata for the external engines",
    "t6050-adopted-no-status": T6050_ADOPTED,
    "t6050-adopted-dcp-only": T6050_REFUSED,
    "t6050-adopted-reserved": T6050_REFUSED,
    "t6050-adopted-wrong-compat": T6050_REFUSED,
    "t6050-adopted-dangling-alias": T6050_REFUSED,
    "t6050-adopted-mapped-bus": "dcp is not on an identity-mapped bus: external engines not handed off",
}


def test_t6050_scenario_list_matches(t6050_host):
    assert scenarios(t6050_host) == T6050_SCENARIOS
    assert sorted(T6050_REASONS) == sorted(T6050_SCENARIOS)


@pytest.mark.parametrize("scenario", T6050_SCENARIOS)
def test_t6050_scenario(t6050_host, scenario):
    result = run(t6050_host, scenario)
    assert result.returncode == 0, result.stdout + result.stderr
    assert T6050_REASONS[scenario] in result.stdout, result.stdout
    if T6050_REASONS[scenario] != T6050_ADOPTED:
        assert T6050_ADOPTED not in result.stdout, result.stdout
    handed_off = scenario in ("t6050-27.3", "t6050-27.3-any-os", "t6050-27.3-hybrid-hdmi",
                              "t6050-adopted", "t6050-adopted-existing-pmc",
                              "t6050-adopted-pmc-other-bus", "t6050-adopted-pmc-nested-bus",
                              "t6050-adopted-no-status")
    assert ("dcpext0 handed off: bw-scratch" in result.stdout) == handed_off, result.stdout
    assert result.stdout.rstrip().endswith(f"{scenario}: pass"), result.stdout
    assert "FAIL" not in result.stdout, result.stdout


@pytest.mark.parametrize("scenario", T6050_SCENARIOS)
def test_t6050_stage1_scenario(t6050_stage1_host, scenario):
    """A Stage 1 can boot Linux directly: the 27.3 beta row and the adopted path are not in it."""
    result = run(t6050_stage1_host, scenario)
    assert result.returncode == 0, result.stdout + result.stderr
    assert T6050_REFUSED in result.stdout, result.stdout
    assert T6050_ADOPTED not in result.stdout, result.stdout
    assert "dcpext0 handed off" not in result.stdout, result.stdout
    assert result.stdout.rstrip().endswith(f"{scenario}: pass"), result.stdout
