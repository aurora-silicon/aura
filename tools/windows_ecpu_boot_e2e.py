#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Replay the actual J813 E boot-state source offline: no device, proxy or hardware.

Extracts the real T8142 setter, table, and handoff code from src/cpufreq.c, the
real SoC capability table from src/hv/windows/hv_platform.{h,c}, the
configuration, latch, apply, hv_start_session() prologue and hv_start() wrapper
from src/hv/windows/hv.c, and the proxy cases from src/proxy.c, then compiles
them under ASan/UBSan with tests/e2e/windows_ecpu_boot.c, which models only
registers, polling and the ADT.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def between(text, begin, end, include_end=True):
    start = text.index(begin)
    stop = text.index(end, start) + (len(end) if include_end else 0)
    return text[start:stop]


def function(text, signature):
    return between(text, signature + "\n{", "\n}\n")


def ifdef_block(text, begin):
    start = text.index(begin)
    depth = 0
    pos = start
    while pos < len(text):
        nl = text.find("\n", pos)
        line_end = len(text) if nl == -1 else nl + 1
        directive = text[pos:line_end].lstrip()
        if re.match(r"#\s*if(?:def|ndef)?\b", directive):
            depth += 1
        elif re.match(r"#\s*endif\b", directive):
            depth -= 1
            if depth == 0:
                return text[start:line_end]
            assert depth > 0, f"unmatched #endif after {begin!r}"
        pos = line_end
    raise ValueError(f"unterminated #if block starting at {begin!r}")


def pp_balance(text):
    depth = 0
    for line in text.splitlines():
        directive = line.lstrip()
        if re.match(r"#\s*if(?:def|ndef)?\b", directive):
            depth += 1
        elif re.match(r"#\s*endif\b", directive):
            depth -= 1
            assert depth >= 0, f"unmatched #endif in: {line}"
    return depth


def single_define(text, name):
    lines = [l for l in text.splitlines() if re.match(rf"#define\s+{re.escape(name)}(?:\s|\()", l)]
    assert len(lines) == 1, name
    return lines[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    out = parser.parse_args().out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    cpufreq, hv, hv_h, plat_h, plat_c, proxy = (
        ROOT / p for p in (
            "src/cpufreq.c",
            "src/hv/windows/hv.c",
            "src/hv/windows/hv.h",
            "src/hv/windows/hv_platform.h",
            "src/hv/windows/hv_platform.c",
            "src/proxy.c",
        )
    )
    soc, types, utils, harness = (
        ROOT / p for p in ("src/soc.h", "src/types.h", "src/utils.h", "tests/e2e/windows_ecpu_boot.c")
    )

    # Bound cpufreq.c extraction strictly to the shared setter, t8142_clusters[], and
    # real T8142 functions inside the #ifdef AURA_WINDOWS block.
    cpufreq_text = cpufreq.read_text()
    cpufreq_win = ifdef_block(cpufreq_text, "#ifdef AURA_WINDOWS\n/* J813 firmware handoff commands")
    t8142_cpufreq = "\n".join([
        "#ifdef AURA_WINDOWS",
        single_define(cpufreq_win, "T8142_ECPU_HANDOFF"),
        single_define(cpufreq_win, "T8142_PCPU_HANDOFF"),
        function(cpufreq_win, "u32 cpufreq_t8142_ecpu_khz(u32 state)"),
        function(cpufreq_win, "int cpufreq_t8142_raise_ecpu(u32 state)"),
        "#endif",
    ]) + "\n"
    source = between(cpufreq_text, "#define CLUSTER_PSTATE ", "\nint cpufreq_init_cluster(", False)
    source += "\n" + between(cpufreq_text, "static const struct cluster_t t8142_clusters[] = {", "\n};")
    source += "\n" + t8142_cpufreq
    assert pp_balance(source) == 0
    for forbidden in ("cpufreq_t6000_windows_boot", "cpufreq_t6031_windows_boot",
                      "windows_boot_ladder_target", "t6000_clusters", "t6030_clusters",
                      "t6031_clusters"):
        assert forbidden not in source, forbidden
    (out / "ecpu-cpufreq.inc").write_text(source)

    macros = [l for l in soc.read_text().splitlines()
              if re.fullmatch(r"#define\s+(?:T\d+|S[A-Z0-9]+)\s+0x[0-9a-fA-F]+", l)]
    types_text = types.read_text()
    for name in ("BIT", "GENMASK", "_FIELD_LSB", "FIELD_PREP", "FIELD_GET"):
        macros.append(single_define(types_text, name))
    macros.append(single_define(utils.read_text(), "ARRAY_SIZE"))
    macros.append(single_define(hv_h.read_text(), "HV_WINDOWS_CPUFREQ"))
    (out / "ecpu-defines.inc").write_text("\n".join(macros) + "\n")

    plat_h_text = plat_h.read_text()
    plat_c_text = plat_c.read_text()
    platform_src = "\n\n".join([
        between(plat_h_text, "struct hv_soc_caps {", "\n};"),
        between(plat_c_text, "static const struct hv_soc_caps hv_soc_caps_table[] = {", "\n};"),
        between(plat_c_text, "static const struct hv_soc_caps hv_soc_caps_default = {", "\n};"),
        function(plat_c_text,
                 "const struct hv_soc_caps *hv_soc_caps_lookup(u32 soc_chip_id, u32 soc_board_id)"),
        function(plat_c_text, "const struct hv_soc_caps *hv_soc_caps_get(void)"),
    ]) + "\n"
    assert pp_balance(platform_src) == 0
    (out / "ecpu-platform.inc").write_text(platform_src)

    hv_text = hv.read_text()
    session_fn = function(hv_text, "static int hv_start_session(void *entry, u64 regs[4])")
    prologue = between(session_fn, "static int hv_start_session(void *entry, u64 regs[4])",
                       "    hv_windows_entered = true;\n")
    # Readiness checks must precede the apply; guest entry and device handoffs must follow it.
    assert session_fn.index("hv_windows_ready") < session_fn.index("hv_windows_apply_ecpu()")
    assert session_fn.index("hv_windows_apply_ecpu()") < session_fn.index("hv_windows_entered = true;")
    assert session_fn.index("hv_windows_entered = true;") < session_fn.index("hv_windows_mtp_map_guest()")
    assert session_fn.index("hv_windows_entered = true;") < session_fn.index("hv_fb_init(")
    hv_start_fn = function(hv_text, "int hv_start(void *entry, u64 regs[4])")
    assert "hv_start_session(entry, regs)" in hv_start_fn
    pieces = [function(hv_text, s) for s in ("int hv_windows_configure_ecpu(u64 state, u64 khz)",
                                             "bool hv_windows_cpufreq_owned(void)",
                                             "static bool hv_windows_apply_ecpu(void)")]
    pieces.append(prologue + "    (void)entry;\n    (void)regs;\n    return 0;\n}\n")
    pieces.append(hv_start_fn)
    hv_src = "\n".join(pieces)
    assert pp_balance(hv_src) == 0
    (out / "ecpu-hv.inc").write_text(hv_src)

    proxy_text = proxy.read_text()
    stage2_cases = ifdef_block(proxy_text, "#ifndef STAGE1\n        case P_DAPF_INIT_ALL:")
    assert stage2_cases.endswith("\n#endif\n")
    stage2_inner = stage2_cases[:-len("#endif\n")]
    cpufreq_cases = stage2_inner[stage2_inner.index("        case P_CPUFREQ_INIT:"):]
    assert cpufreq_cases.endswith("break;\n")
    ecpu_case = ifdef_block(proxy_text, "#ifdef AURA_WINDOWS\n        /* Not handled by the default image")
    caps_case = between(proxy_text, "        case P_HV_WINDOWS_CAPS:", "            break;\n")
    cases = cpufreq_cases + "\n" + ecpu_case + "\n" + caps_case
    assert pp_balance(cases) == 0
    for expected in ("case P_CPUFREQ_INIT:", "case P_CPUFREQ_GET_CLUSTER_HZ:",
                     "case P_CPUFREQ_SET_CLUSTER_PSTATE:", "case P_HV_WINDOWS_ECPU_BOOT_STATE:",
                     "case P_HV_WINDOWS_CAPS:", "reply->retval = 0;"):
        assert expected in cases, expected
    (out / "ecpu-proxy.inc").write_text(cases)

    command = ["clang", "-std=gnu17", "-Wall", "-Wextra", "-Werror", "-Wno-missing-field-initializers",
               "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-I", str(out), str(harness),
               "-o", str(out / "replay")]
    report = {"schema": 1, "hardware_accessed": False, "command": command, "passed": False,
              "sources": {str(p): sha(p) for p in (cpufreq, hv, hv_h, plat_h, plat_c, proxy,
                                                   soc, types, utils, harness,
                                                   Path(__file__).resolve())}}
    result = subprocess.run(command, capture_output=True, timeout=120)
    (out / "compile.log").write_bytes(result.stdout + result.stderr)
    report["compile_rc"] = result.returncode
    if result.returncode == 0:
        result = subprocess.run([str(out / "replay")], capture_output=True, timeout=60)
        (out / "trace.log").write_bytes(result.stdout)
        (out / "stderr.log").write_bytes(result.stderr)
        report["run_rc"] = result.returncode
        report["passed"] = result.returncode == 0 and b'"result":"PASS"' in result.stdout
    report["artifacts"] = {p.name: {"sha256": sha(p), "bytes": p.stat().st_size}
                           for p in sorted(out.iterdir()) if p.is_file()}
    report["replay"] = ["python3", str(Path(__file__).resolve()), "--out", "NEW_EMPTY_DIRECTORY"]
    (out / "receipt.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({"passed": report["passed"], "receipt": str(out / "receipt.json")}))
    return not report["passed"]


if __name__ == "__main__":
    raise SystemExit(main())
