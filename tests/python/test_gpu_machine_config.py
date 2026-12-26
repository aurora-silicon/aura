# SPDX-License-Identifier: GPL-2.0-only
"""Run the GPU power settings code of the Rust init data against host-made ADTs."""

from pathlib import Path
import subprocess


def test_gpu_machine_config(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    binary = tmp_path / "gpu-machine-config"
    subprocess.run(
        ["rustc", "--edition=2021", str(repo / "tests/rust/gpu_machine_config.rs"),
         "-o", str(binary)],
        check=True,
    )
    subprocess.run([str(binary)], check=True)
