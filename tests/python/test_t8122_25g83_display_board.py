# SPDX-License-Identifier: MIT
"""Which Macs get the macOS 26.6.2 (25G83) display handoff: a J613, and a J615 with its switch.

Runs dt_set_display_handoff() through tests/t8122_display_host.c, whose fake Mac passes every
other check. So a refused Mac is refused by its board alone, and must find nothing published in
its device tree.
"""
import shutil
import subprocess

import pytest
from test_t6041_display_handoff import ROOT, build_host

FIXTURE = (ROOT / "tests/t8122-j613-display.dts").read_text()
SWITCH = "aurora,j615-25g83-experimental"


@pytest.fixture(scope="module")
def host(tmp_path_factory):
    if not shutil.which("dtc"):
        pytest.skip("needs dtc")
    return build_host(tmp_path_factory.mktemp("t8122"), host_source="t8122_display_host.c")


def handoff(host, tmp_path, scenario, board, switch):
    root = '"apple,j613", "apple,t8122"'
    assert FIXTURE.count(root) == 1 and FIXTURE.count("chosen {") == 1
    source = FIXTURE.replace(root, f'"apple,{board}", "apple,t8122"')
    if switch is not None:
        source = source.replace("chosen {", f'chosen {{ {SWITCH} = "{switch}";')
    dtb = tmp_path / "in.dtb"
    subprocess.run(["dtc", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb), "-"], input=source,
                   text=True, check=True)
    env = {"ASAN_OPTIONS": "detect_leaks=0", "PATH": "/usr/bin:/bin", "J613_25G83": "1",
           "T8122_BOARD": f"apple,{board}"}
    result = subprocess.run([str(host), str(dtb), scenario], capture_output=True, text=True,
                            env=env)
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout


@pytest.mark.parametrize("board, switch", [("j613", None), ("j615", "1")])
def test_admitted(host, tmp_path, board, switch):
    out = handoff(host, tmp_path, "publish", board, switch)
    assert "marker apple,j613-25g83-mapping-handoff set" in out


@pytest.mark.parametrize("board, switch", [
    ("j615", None), ("j615", "0"), ("j615", ""), ("j615", "11"), ("j504", None), ("j504", "1")])
def test_refused(host, tmp_path, board, switch):
    out = handoff(host, tmp_path, "refused-board", board, switch)
    # The board check's own line, so that no Mac is refused for another reason
    assert "25G83 is experimental on this Mac: no display handoff" in out
