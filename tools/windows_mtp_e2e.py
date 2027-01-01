#!/usr/bin/env python3
"""Replay the production MTP lifecycle against a bounded device model."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
CASES = """disabled success t8112-ascwrap-v4 m2-ascwrap-v4 t6051-ascwrap-v6 t8132-ascwrap-v6
desktop-no-mtp chip board model sid mapper compatible dock-compatible data-reg
segment-size segment-overflow segment-alias sram-in-dram gates-size ram-outside
heap-overlap adt-overlap firmware-overlap mcc-overlap fb-overlap ctxr-overlap
t8132-carveout-absent t8132-carveout-overlap t8132-seg-outside-carveout
t8132-tcr-bad t8132-dapf t8132-disable-not-owned t8132-disable-clean-stop t8132-disable-stop-fail power-fail power-inactive asc-allocation running locked
active-root active-stream bypass tlbi-busy mmio-fault dapf dart-allocation
iova-allocation dart-map translation rtkit-allocation sram-window pool-map
boot-timeout no-init service-fail service-mmio readiness-mmio stage2-map final-map
runtime-fail stop-fail s2r-lifecycle s2r-lost""".split()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    snapshot = out / "source"
    for path in [*ROOT.glob("src/*.h"), ROOT / "src/hv/windows/hv.h",
                 ROOT / "src/hv/windows/mtp_handoff.c", ROOT / "src/hv/windows/mtp_handoff.h",
                 ROOT / "src/hv/windows/hv_s2r_mtp.c", ROOT / "src/hv/windows/hv_s2r_mtp.h",
                 ROOT / "src/hv/windows/hv_s2r_mtp_dart.c", ROOT / "src/hv/windows/hv_s2r_mtp_dart.h",
                 ROOT / "tests/e2e/windows_mtp_host.c", ROOT / "tools/windows_mtp_e2e.py",
                 ROOT / "docs/windows-mtp-handoff.md"]:
        dest = snapshot / path.relative_to(ROOT)
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, dest)
    report = {"result": "failed", "hardware_accessed": False,
              "scope": "Production MTP state machine and SoC-sleep helpers with modeled ADT/MMIO, allocator and RTKit; not hardware qualification",
              "cases": [], "replay": "python3 source/tools/windows_mtp_e2e.py --output /tmp/mtp-replay-new"}
    try:
        command = ["clang", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                   "-fsanitize=address,undefined", "-I", str(snapshot), "-I", str(snapshot / "src"),
                   "-I", str(snapshot / "src/hv/windows"),
                   str(snapshot / "tests/e2e/windows_mtp_host.c"),
                   str(snapshot / "src/hv/windows/hv_s2r_mtp.c"),
                   str(snapshot / "src/hv/windows/hv_s2r_mtp_dart.c"),
                   "-o", str(out / "mtp-host")]
        report["compile_command"] = command
        result = subprocess.run(command, capture_output=True, text=True, timeout=60)
        (out / "compile.log").write_text(result.stdout + result.stderr)
        result.check_returncode()
        for case in CASES:
            result = subprocess.run([out / "mtp-host", case], capture_output=True, text=True, timeout=10)
            (out / f"{case}.log").write_text(result.stdout + result.stderr)
            result.check_returncode()
            expected_retained = {
                "no-init": "phase7 readiness timeout",
                "service-fail": "phase7 RTKit rejected reason=3 msg0=0x123456789abcdef0 msg1=0x2",
                "service-mmio": "phase7 RTKit MMIO fault",
                "readiness-mmio": "phase7 DockChannel MMIO fault",
                "t8132-tcr-bad": "phase3 fail",
                "t8132-dapf": "phase4 DAPF and DART setup",
                "t8132-disable-clean-stop": "phase6 fixed-pool RTKit boot",
                "t8132-disable-stop-fail": "phase6 fixed-pool RTKit boot",
            }.get(case)
            if expected_retained:
                assert expected_retained in result.stdout, (case, result.stdout)
                assert "failed; allocations retained" in result.stdout
            expected_phase1 = {
                "firmware-overlap": "overlaps memory-map 'SEPFW'",
                "mcc-overlap": "overlaps mcc carveout 0",
                "fb-overlap": "overlaps framebuffer",
                "ctxr-overlap": "overlaps CTXR/CTRR",
                "t8132-carveout-overlap": "stage_pa 0x10110000000 overlaps carveout 'region-id-344'",
                "t8132-disable-not-owned": "stage_pa 0x10110000000 overlaps carveout 'region-id-344'",
                "t8132-carveout-absent": "resource or reserved-memory admission failed",
                "t8132-seg-outside-carveout": "resource or reserved-memory admission failed",
            }.get(case)
            if expected_phase1:
                assert expected_phase1 in result.stdout, (case, result.stdout)
            if case in {"success", "t8112-ascwrap-v4", "m2-ascwrap-v4", "t6051-ascwrap-v6",
                        "t8132-ascwrap-v6", "runtime-fail", "stop-fail", "final-map",
                        "s2r-lifecycle", "s2r-lost"}:
                assert "phase7 notifications app=2 debug=1 oslog=3" in result.stdout
            if case == "t8132-ascwrap-v6":
                assert "stage2 IPA 0x1800000 -> 0x10110000000/+0x100000" in result.stdout
                assert "Mac16,12 ready, preserved DockChannel RX=12, DART SID0, pool 0x10110100000/+0x100000" in result.stdout
            if case == "s2r-lifecycle":
                assert "AP power word" in result.stdout
            if case == "s2r-lost":
                assert "the MTP did not come through the SoC sleep" in result.stdout
            report["cases"].append(case)
        report["result"] = "passed"
    finally:
        report["artifacts"] = {str(path.relative_to(out)): hashlib.sha256(path.read_bytes()).hexdigest()
                               for path in sorted(out.rglob("*")) if path.is_file()}
        (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")
        print(out / "result.json")


if __name__ == "__main__":
    main()
