# SPDX-License-Identifier: GPL-2.0-only
"""Host checks of the J704 (Mac17,2) launch profiles in proxyclient/aura/windows.py.

Synthetic values only: no ADT, boot_args or address read from a machine.
"""

import hashlib
import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "proxyclient"))

from aura import windows  # noqa: E402


def write_profile(tmp_path, model="Mac17,2", **fields):
    fd = tmp_path / "mu.fd"
    fd.write_bytes(bytes(range(256)) * 64)
    profile = {"schema": "aura.windows.boot.v1", "name": "j704-fixture",
               "target": {"chip_id": "0x8142", "model": model},
               "mu": {"path": fd.name, "sha256": hashlib.sha256(fd.read_bytes()).hexdigest(),
                      "entry_offset": "0x0"}}
    profile.update(fields)
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(profile))
    return path


@pytest.mark.parametrize("name", ["j704-v1", "rtkit-handoff"])
def test_mtp_profile(tmp_path, name):
    plan = windows.plan_profile(write_profile(tmp_path, mtp=name))
    assert plan.mtp == "j704-v1"
    # The handoff's reservation is added automatically, at the T8142 base.
    assert {"name": "aura-mtp-handoff", "base": windows.MTP_RESERVED_BASE,
            "size": windows.MTP_RESERVED_SIZE} in plan.reserved_memory


def test_mtp_profile_needs_mac17_2(tmp_path):
    message = "j704-v1 MTP handoff requires chip 0x8142 and model Mac17,2"
    with pytest.raises(ValueError, match=re.escape(message)):
        windows.plan_profile(write_profile(tmp_path, model="Mac17,3", mtp="j704-v1"))


@pytest.mark.parametrize("name", ["j704-v1", "passthrough-adt"])
def test_usb_profile(tmp_path, name):
    assert windows.plan_profile(write_profile(tmp_path, usb=name)).usb == "j704-v1"


def test_usb_profile_needs_mac17_2(tmp_path):
    message = "j704-v1 USB-C/USB4 handoff requires chip 0x8142 and model Mac17,2"
    with pytest.raises(ValueError, match=re.escape(message)):
        windows.plan_profile(write_profile(tmp_path, model="Mac17,3", usb="j704-v1"))


def test_every_usb_controller_has_a_gsiv():
    # AIC lines of usb-drd0, usb-drd1 and usb-drd3 (`interrupts`[0] of each ADT node).  The proxy
    # may sit on any of them, so each one needs an alias below the 1020 limit of Windows.
    alias = (REPO / "src/hv/windows/hv_aic_alias.c").read_text()
    table = alias[alias.index("hv_aic_aliases_t8142[] = {"):]
    pairs = [(int(a), int(b)) for a, b in
             re.findall(r"^    \{(\d+), (\d+)\},", table[:table.index("\n};")], re.M)]
    published = [a for a, _ in pairs]
    assert len(set(published)) == len(published)
    gsiv = {physical: a for a, physical in pairs}
    assert [gsiv[line] for line in (1511, 1574, 1700)] == [997, 994, 974]
    assert all(a < 1020 for a in published)
