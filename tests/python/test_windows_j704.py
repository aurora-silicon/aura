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
