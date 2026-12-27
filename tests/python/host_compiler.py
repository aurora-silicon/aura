# SPDX-License-Identifier: MIT
"""Select the host compiler consistently with the CI compiler environment."""

import os
from pathlib import Path
import shlex
import shutil


def host_cc():
    return shlex.split(os.environ.get("CC") or
                       ("clang" if os.environ.get("USE_CLANG") == "1" else "cc"))


def require_dtc(tool="dtc"):
    """Skip without dtc on a developer's machine, but fail in GitHub Actions, where the workflow installs it."""
    if not shutil.which(tool):
        import pytest  # not at the top: some users of this file also run without pytest
        (pytest.fail if os.environ.get("GITHUB_ACTIONS") == "true" else pytest.skip)(f"needs {tool}")


def display_handoff_sources(root=None):
    """Single source list for host tests that link src/kboot_display_handoff.c."""
    base = Path(root) if root is not None else Path(__file__).resolve().parents[2]
    lines = (base / "tests/display-handoff-sources.txt").read_text().splitlines()
    return tuple(line.strip() for line in lines if line.strip() and not line.strip().startswith("#"))
