#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Replay J516c CSM SMC telemetry, cold wake, takeover, and verified release."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cc", default="clang")
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)

    report = {
        "result": "failed",
        "hardware_accessed": False,
        "sources": {},
        "commands": [],
        "observations": {},
        "limitations": [
            "SMC mailbox, fan hardware, and virtual clock modeled; no physical J516c hardware run"
        ],
    }

    def run(command, cwd: Path, log_name: str) -> str:
        cmd = [str(x) for x in command]
        report["commands"].append(cmd)
        res = subprocess.run(cmd, cwd=cwd, text=True, capture_output=True, timeout=30)
        (out / log_name).write_text(res.stdout + res.stderr)
        res.check_returncode()
        return res.stdout

    try:
        names = [
            "src/hv/windows/hv_csm_smc.c",
            "docs/windows-csm-smc.md",
            "tests/e2e/windows_csm_smc_host.c",
            "tools/windows_csm_smc_e2e.py",
        ]
        source = out / "source"
        for name in names:
            target = source / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(ROOT / name, target)
            report["sources"][name] = sha(target)

        stubs = source / "stubs"
        stubs.mkdir(parents=True, exist_ok=True)
        for hdr in ("adt.h", "hv.h", "smc.h", "smp.h", "soc.h", "utils.h"):
            (stubs / hdr).write_text("/* provided by windows_csm_smc_host.c */\n")

        base_flags = [
            "-std=gnu11",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-multichar",
            "-I",
            "stubs",
            "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer",
            "-fno-sanitize-recover=undefined",
        ]
        binaries = {}
        for mode, extra in (
            ("readonly", ["-DAURA_CSM_SMC"]),
            ("boost", ["-DAURA_CSM_SMC", "-DAURA_CSM_BOOST"]),
        ):
            binary = out / f"csm-smc-{mode}-host"
            run(
                [args.cc, *base_flags, *extra, "tests/e2e/windows_csm_smc_host.c", "-o", binary],
                source,
                f"compile-{mode}.log",
            )
            obs = json.loads(run([binary], source, f"replay-{mode}.log"))
            report["observations"][mode] = obs
            binaries[mode] = sha(binary)

        report.update(result="passed", binary_sha256=binaries)
    except (OSError, ValueError, AssertionError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    finally:
        (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")

    print(f"{report['result']}: {out / 'result.json'}")
    return 0 if report["result"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
