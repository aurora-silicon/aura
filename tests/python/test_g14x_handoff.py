# SPDX-License-Identifier: MIT AND GPL-2.0-only
"""Exercise GPU dispatch with absent SGX and the G14X handoff on real FDTs."""
import os
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.skipif(sys.platform != "linux", reason="Linux GPU host fixture")
def test_g14x_handoff():
    root = Path(__file__).resolve().parents[2]
    scenarios = (
        "gpu-absent-sgx gpu-absent-sgx-firmware "
        "g14s-27-pmp-domain g14s-27-handoff g14c-27-pmp-domain g14c-27-identity "
        "g14c-27-handoff g14c-27-aux-opp g14c-27-opp-overflow g14d-27-handoff"
    )
    subprocess.run(
        ["sh", "tests/run-kboot-gpu-g15.sh"],
        cwd=root,
        env={**os.environ, "G15_SCENARIOS": scenarios},
        check=True,
        timeout=180,
    )
