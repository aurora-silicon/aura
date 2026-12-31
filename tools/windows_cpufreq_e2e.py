#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Replay the real host-to-Mu CPU-frequency handoff without accessing hardware."""
import argparse
import contextlib
import hashlib
import io
import json
import pathlib
import re
import struct
import subprocess
import sys
from types import SimpleNamespace

ROOT = pathlib.Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()


def between(text, begin, end, include_end=True):
    start = text.index(begin)
    stop = text.index(end, start) + (len(end) if include_end else 0)
    return text[start:stop]


def extract_func(text, signature):
    return between(text, signature, "\n}\n", include_end=True)


def raw_prop(node, name):
    for prop in node.tostruct()["properties"]:
        if prop["name"] == name:
            return prop["value"]
    return None


def build_adt_blob(chip, board, model, tables, *, stale_marker=True):
    from construct import Array, Bytes, Int32ul
    from aura.adt import ADTNode
    from aura.windows import CPUFREQ_PROPERTY

    root = ADTNode()
    root.name = "device-tree"
    root.model = model
    product = root.create_node("product")
    product.product_name = "Synthetic Mac"
    product.product_description = "Synthetic Mac"
    product.product_soc_name = "T8142"
    root.create_node("defaults")
    chosen = root.create_node("chosen")
    chosen.chip_id = chip
    if board is not None:
        chosen.board_id = board
    if stale_marker:
        chosen._properties[CPUFREQ_PROPERTY] = struct.pack("<I", 1)
        chosen._types[CPUFREQ_PROPERTY] = (Bytes(4), False)
    root.create_node("aliases")
    arm = root.create_node("arm-io")
    pmgr = arm.create_node("pmgr")
    pmgr.compatible = b"pmgr,synthetic\0"
    pmgr.devices = bytes(48 * 2)
    for prop_name, words in zip(("voltage-states1-sram", "voltage-states5-sram"), tables):
        pmgr._properties[prop_name] = list(words)
        pmgr._types[prop_name] = (Array(len(words), Int32ul), False)
    uart = arm.create_node("uart0")
    setattr(uart, "AAPL,phandle", 1)
    return root.build()


def run_logged(cmd, out, prefix, timeout=30):
    result = subprocess.run(cmd, text=True, capture_output=True, timeout=timeout)
    log_path = out / f"{prefix}-{len(list(out.glob(prefix + '-*')))}.log"
    log_path.write_text(result.stdout + result.stderr)
    result.check_returncode()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mu", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    report = {
        "result": "failed",
        "hardware_accessed": False,
        "cases": [],
        "sources": {},
    }
    try:
        sys.path.insert(0, str(ROOT / "proxyclient"))
        from aura.adt import load_adt
        from aura.hv import HV
        from aura.windows import (
            CAPS_MAGIC,
            CONFIGURATION,
            CPUFREQ_OWNERSHIP,
            CPUFREQ_PROPERTY,
            ECPU_BOOT_STATE,
            J813_CPU_OPP_KHZ,
            REQUIRED_CAPS,
            cpufreq_handoff_marker,
            ecpu_boot_state_khz,
            plan_profile,
            validate_capabilities,
        )

        frequencies = [
            [972000, 1152000, 1584000, 1992000, 2352000, 2700000, 2964000, 3048000],
            [
                1308000, 1608000, 1932000, 2220000, 2508000, 2820000, 3072000,
                3300000, 3516000, 3720000, 3876000, 4020000, 4176000, 4248000,
                4272000, 4332000, 4428000, 4416000, 4464000,
            ],
        ]
        assert tuple(tuple(ladder) for ladder in frequencies) == J813_CPU_OPP_KHZ
        tables = [[word for khz in ladder for word in (khz, 900)] for ladder in frequencies]
        image = out / "fixture.fd"
        image.write_bytes(bytes(65536))
        base = {
            "schema": "aura.windows.boot.v1",
            "name": "cpu-handoff-replay",
            "target": {"chip_id": "0x8142", "model": "Mac17,3"},
            "mu": {"path": str(image), "sha256": sha(image), "entry_offset": 0},
            "usb": "disabled",
        }

        # Stage 1: Host profile admission, manual J813 board checks, and boot-dvfs E6.
        host_cases = [
            ("disabled", "disabled", None, 0x8142, 0x24, "Mac17,3", True, None, None),
            ("enabled", "j813-manual-v1", None, 0x8142, 0x24, "Mac17,3", True, struct.pack("<I", 1), None),
            ("boot-dvfs", "boot-dvfs", None, 0x8142, 0x24, "Mac17,3", True, None, None),
            ("boot-dvfs-e6", "boot-dvfs", 6, 0x8142, 0x24, "Mac17,3", True, None, 2352000),
            ("wrong-chip", "j813-manual-v1", None, 0x8152, 0x24, "Mac17,3", False, None, None),
            ("wrong-board", "j813-manual-v1", None, 0x8142, 0x23, "Mac17,3", False, None, None),
            ("wrong-board-j815", "j813-manual-v1", None, 0x8142, 0x26, "Mac17,3", False, None, None),
            ("missing-board", "j813-manual-v1", None, 0x8142, None, "Mac17,3", False, None, None),
            ("wrong-model", "j813-manual-v1", None, 0x8142, 0x24, "Mac17,4", False, None, None),
            ("unknown", "auto", None, 0x8142, 0x24, "Mac17,3", False, None, None),
            ("wrong-type", True, None, 0x8142, 0x24, "Mac17,3", False, None, None),
            ("e6-wrong-board", "boot-dvfs", 6, 0x8142, 0x23, "Mac17,3", False, None, None),
            ("e6-missing-board", "boot-dvfs", 6, 0x8142, None, "Mac17,3", False, None, None),
            ("e6-wrong-chip", "boot-dvfs", 6, 0x8152, 0x24, "Mac17,3", False, None, None),
            ("e6-wrong-model", "boot-dvfs", 6, 0x8142, 0x24, "Mac17,4", False, None, None),
            ("e6-floor", "boot-dvfs", 1, 0x8142, 0x24, "Mac17,3", False, None, None),
            ("e6-out-of-range", "boot-dvfs", 10, 0x8142, 0x24, "Mac17,3", False, None, None),
            ("e6-bool", "boot-dvfs", True, 0x8142, 0x24, "Mac17,3", False, None, None),
        ]
        for name, policy, ecpu, chip, board, model, accepted, expected_marker, expected_khz in host_cases:
            profile = dict(base, cpufreq=policy, target={"chip_id": hex(chip), "model": model})
            if ecpu is not None:
                profile["ecpu_boot_state"] = ecpu
            prof_path = out / f"{name}.json"
            prof_path.write_text(json.dumps(profile))
            try:
                plan = plan_profile(prof_path)
                marker = cpufreq_handoff_marker(plan.cpufreq, chip, board, model, tables)
                assert marker == expected_marker, (name, marker)
                if policy == "boot-dvfs":
                    assert cpufreq_handoff_marker(plan.cpufreq, chip, board, model, None) is None
                if plan.ecpu_boot_state:
                    khz = ecpu_boot_state_khz(plan.ecpu_boot_state, chip, board, model, tables[0])
                    assert khz == expected_khz, (name, khz)
                ok = True
            except ValueError:
                ok = False
            assert ok == accepted, name
            report["cases"].append({"name": name, "passed": True})

        for mutation in ("missing", "wrong-frequency", "missing-word", "extra-word", "opp-wrong-type"):
            changed = [list(t) for t in tables]
            if mutation == "missing":
                changed = None
            elif mutation == "wrong-frequency":
                changed[1][0] += 1
            elif mutation == "missing-word":
                changed[0].pop()
            elif mutation == "extra-word":
                changed[0].append(0)
            else:
                changed[0][1] = True
            try:
                cpufreq_handoff_marker("j813-manual-v1", 0x8142, 0x24, "Mac17,3", changed)
            except ValueError:
                pass
            else:
                raise AssertionError("accepted " + mutation)
            report["cases"].append({"name": mutation, "passed": True})

        # Mutated E-cluster OPP ladder must also reject boot-dvfs E6 at host boundary.
        mutated_e = list(tables[0])
        mutated_e[8] += 1
        try:
            ecpu_boot_state_khz(6, 0x8142, 0x24, "Mac17,3", mutated_e)
        except ValueError:
            pass
        else:
            raise AssertionError("accepted e6-wrong-frequency")
        report["cases"].append({"name": "e6-wrong-frequency", "passed": True})

        default_path = out / "default.json"
        default_path.write_text(json.dumps(base))
        default_plan = plan_profile(default_path)
        assert default_plan.cpufreq == "disabled" and default_plan.ecpu_boot_state == 0
        report["cases"].append({"name": "default", "passed": True})

        # Capability preflight checks for boot-dvfs + E6 and manual handoff.
        caps_base = CAPS_MAGIC | (1 << 16) | REQUIRED_CAPS
        caps_full = caps_base | CONFIGURATION | CPUFREQ_OWNERSHIP | ECPU_BOOT_STATE
        validate_capabilities(caps_full, cpufreq="boot-dvfs", ecpu_boot_state=6)
        validate_capabilities(caps_base | CONFIGURATION | CPUFREQ_OWNERSHIP, cpufreq="j813-manual-v1")
        for cap_name, bits, kw in (
            ("caps-boot-dvfs-e6-missing-config", CPUFREQ_OWNERSHIP | ECPU_BOOT_STATE, dict(cpufreq="boot-dvfs", ecpu_boot_state=6)),
            ("caps-boot-dvfs-e6-missing-cpufreq", CONFIGURATION | ECPU_BOOT_STATE, dict(cpufreq="boot-dvfs", ecpu_boot_state=6)),
            ("caps-boot-dvfs-e6-missing-ecpu", CONFIGURATION | CPUFREQ_OWNERSHIP, dict(cpufreq="boot-dvfs", ecpu_boot_state=6)),
            ("caps-manual-missing-cpufreq", CONFIGURATION, dict(cpufreq="j813-manual-v1")),
        ):
            try:
                validate_capabilities(caps_base | bits, **kw)
            except ValueError:
                pass
            else:
                raise AssertionError("accepted " + cap_name)
            report["cases"].append({"name": cap_name, "passed": True})

        # Stage 2: Real HV.setup_adt() marker publication and stale-marker stripping.
        adt_log = io.StringIO()
        adt_markers = {}
        with contextlib.redirect_stdout(adt_log):
            for adt_name, policy, ecpu, board, stale_marker, accepted in (
                ("adt-disabled", "disabled", 0, 0x24, True, True),
                ("adt-boot-dvfs-e6", "boot-dvfs", 6, 0x24, True, True),
                ("adt-j813-manual", "j813-manual-v1", 0, 0x24, False, True),
                ("adt-j813-manual-wrong-board", "j813-manual-v1", 0, 0x23, False, False),
                ("adt-j813-manual-j815-board", "j813-manual-v1", 0, 0x26, False, False),
            ):
                blob = build_adt_blob(0x8142, board, "Mac17,3", tables, stale_marker=stale_marker)
                hv = HV(SimpleNamespace(), SimpleNamespace(), SimpleNamespace(), windows=True)
                hv.adt = load_adt(blob)
                hv.iodev = 0
                hv.emulate_sprr = False
                hv.windows_usb = "disabled"
                hv.windows_cpufreq = policy
                hv.windows_ecpu_boot_state = ecpu
                try:
                    hv.setup_adt()
                    rebuilt = load_adt(hv.adt.build())
                    marker_bytes = raw_prop(rebuilt["/chosen"], CPUFREQ_PROPERTY)
                    if policy == "j813-manual-v1":
                        assert marker_bytes == struct.pack("<I", 1), (adt_name, marker_bytes)
                    else:
                        assert marker_bytes is None, (adt_name, marker_bytes)
                    if ecpu:
                        rebuilt_e = rebuilt["/arm-io/pmgr"].getprop("voltage-states1-sram")
                        assert ecpu_boot_state_khz(ecpu, 0x8142, board, "Mac17,3", rebuilt_e) == 2352000
                    adt_markers[adt_name] = marker_bytes
                    ok = True
                except ValueError:
                    ok = False
                assert ok == accepted, adt_name
                report["cases"].append({"name": adt_name, "passed": True})
        (out / "adt-setup.log").write_text(adt_log.getvalue())

        hv_py = ROOT / "proxyclient/aura/hv/__init__.py"
        hv_py_text = hv_py.read_text()
        assert 'if self.windows_cpufreq in ("boot-dvfs", "j813-manual-v1"' in hv_py_text
        assert "flags |= CONFIG_CPUFREQ" in hv_py_text
        assert "self.p.hv_windows_configure_ecpu(" in hv_py_text

        # Stage 3: Actual Mu 132 J813 CPUF.asl, DSC wiring, and AppleCpuFreqTableAdmitted gate.
        mu = args.mu.resolve()
        source = mu / "Silicon/Apple/AppleSiliconPkg/Drivers/AcpiPlatformDxe/AcpiPlatform.c"
        asl = mu / "Platform/J813BoardPkg/AcpiTables/CPUF.asl"
        device_inf = mu / "Platform/J813BoardPkg/AcpiTables/DeviceAcpiTables.inf"
        board_dsc = mu / "Platform/J813BoardPkg/J813BoardPkg.dsc.inc"
        platform_dsc = mu / "Platform/MacBookAir2026Pkg/MacBookAir2026.dsc"
        family_dsc = mu / "Platform/MacBookAirFamilyPkg/T8142MacBookAir.dsc.inc"
        soc_dsc = mu / "Silicon/Apple/T8142FamilyPkg/T8142FamilyPkg.dsc.inc"
        harness = ROOT / "tests/e2e/windows_cpufreq_gate.c"

        assert re.search(r"^\s*DEFINE\s+T8142_BOARD_PKG\s*=\s*J813BoardPkg\s*$", platform_dsc.read_text(), re.M)
        family_text = family_dsc.read_text()
        assert "$(T8142_BOARD_PKG)/AcpiTables/DeviceAcpiTables.inf" in family_text
        assert "!include $(T8142_BOARD_PKG)/$(T8142_BOARD_PKG).dsc.inc" in family_text
        assert "!include T8142FamilyPkg/T8142FamilyPkg.dsc.inc" in family_text
        assert re.search(r"^\s*CPUF\.asl\s*$", device_inf.read_text(), re.M)
        assert "gAppleSiliconPkgTokenSpaceGuid.PcdAppleCpuFreqAcpiPolicy|TRUE" in board_dsc.read_text()
        assert "gAppleSiliconPkgTokenSpaceGuid.PcdAppleSocIdentifier|0x8142" in soc_dsc.read_text()

        acpi_text = source.read_text()
        (out / "cpufreq-gate.inc").write_text(
            extract_func(acpi_text, "STATIC\nBOOLEAN\nAppleCpuFreqTableAdmitted (")
        )
        withhold_block = between(
            acpi_text,
            "if (!AppleCpuFreqTableAdmitted ((EFI_ACPI_DESCRIPTION_HEADER *)CurrentTable, Size)) {",
            "continue;\n      }",
        )
        assert "gBS->FreePool (CurrentTable);" in withhold_block
        assert "CurrentTable = NULL;" in withhold_block
        assert "Instance++;" in withhold_block

        for src_file in (
            source,
            asl,
            device_inf,
            board_dsc,
            platform_dsc,
            family_dsc,
            soc_dsc,
            harness,
            pathlib.Path(__file__).resolve(),
            ROOT / "proxyclient/aura/windows.py",
            hv_py,
        ):
            report["sources"][str(src_file)] = sha(src_file)

        run_logged(["iasl", "-p", str(out / "CPUF"), str(asl)], out, "command")
        aml = (out / "CPUF.aml").read_bytes()
        sig, length, _rev, _csum, _oem_id, oem_table_id = struct.unpack_from("<4sIBB6s8s", aml, 0)
        assert sig == b"SSDT" and length == len(aml) and oem_table_id == b"J813CPUF"
        assert b"AURA8142" in aml and b"_CPC" not in aml and b"_PSS" not in aml
        for address in (0x210E20000, 0x211E20000):
            assert struct.pack("<Q", address) in aml and struct.pack("<Q", address + 0xFFF) in aml
        assert sum(aml) % 256 == 0

        run_logged(
            [
                "clang",
                "-std=c17",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-fsanitize=address,undefined",
                "-fno-sanitize-recover=all",
                "-I",
                str(out),
                str(harness),
                "-o",
                str(out / "gate"),
            ],
            out,
            "command",
        )
        gate_matrix = run_logged([str(out / "gate"), str(out / "CPUF.aml")], out, "command")
        assert "admission cases passed" in gate_matrix.stdout
        report["cases"].append({"name": "mu-gate-matrix", "passed": True})

        # Cross-boundary: feed rebuilt ADT marker state from HV.setup_adt() directly into Mu gate.
        for handoff_name, adt_key, expected_admitted in (
            ("handoff-j813-manual-admitted", "adt-j813-manual", 1),
            ("handoff-boot-dvfs-e6-withheld", "adt-boot-dvfs-e6", 0),
            ("handoff-disabled-withheld", "adt-disabled", 0),
        ):
            marker_val = adt_markers[adt_key]
            arg = "absent" if marker_val is None else marker_val.hex()
            res = run_logged(
                [str(out / "gate"), str(out / "CPUF.aml"), "0x8142", "0x8142", arg],
                out,
                "command",
            )
            assert res.stdout.startswith(f"admitted={expected_admitted} "), (handoff_name, res.stdout)
            report["cases"].append({"name": handoff_name, "passed": True})

        # Stage 4: Native Aura hv_soc_caps, hv_windows_configure/ecpu, cpufreq_t8142_ecpu_khz, proxy.
        soc_h = ROOT / "src/soc.h"
        hv_h = ROOT / "src/hv/windows/hv.h"
        platform_h = ROOT / "src/hv/windows/hv_platform.h"
        platform_c = ROOT / "src/hv/windows/hv_platform.c"
        cpufreq_c = ROOT / "src/cpufreq.c"
        hv_c = ROOT / "src/hv/windows/hv.c"
        proxy_c = ROOT / "src/proxy.c"
        native_harness = ROOT / "tests/e2e/windows_cpufreq_native.c"

        soc_macros = [
            line
            for line in soc_h.read_text().splitlines()
            if re.fullmatch(r"#define\s+(?:T\d+|S[A-Z0-9]+)\s+0x[0-9a-fA-F]+", line)
        ]
        flag_macros = [
            line
            for line in hv_h.read_text().splitlines()
            if re.fullmatch(r"#define\s+HV_WINDOWS_[A-Z0-9_]+\s+BIT\(\d+\)", line)
        ]
        assert any("T8142" in line for line in soc_macros)
        assert any("HV_WINDOWS_CPUFREQ" in line for line in flag_macros)
        (out / "cpufreq-defines.inc").write_text("\n".join(soc_macros + flag_macros) + "\n")

        plat_h_text = platform_h.read_text()
        plat_c_text = platform_c.read_text()
        plat_inc = between(plat_h_text, "struct hv_soc_caps {", "\n};\n") + "\n"
        plat_inc += plat_c_text[plat_c_text.index("static const struct hv_soc_caps hv_soc_caps_table[] = {"):]
        assert "hv_soc_caps_get" in plat_inc
        (out / "cpufreq-platform.inc").write_text(plat_inc)

        (out / "cpufreq-ecpu-khz.inc").write_text(
            extract_func(cpufreq_c.read_text(), "u32 cpufreq_t8142_ecpu_khz(u32 state)")
        )

        hv_c_text = hv_c.read_text()
        native_pieces = [
            extract_func(hv_c_text, sig_line)
            for sig_line in (
                "int hv_windows_configure(u64 flags)",
                "int hv_windows_configure_ecpu(u64 state, u64 khz)",
                "bool hv_absent_pmuv3(void)",
                "bool hv_windows_cpufreq_owned(void)",
            )
        ]
        (out / "cpufreq-native.inc").write_text("\n".join(native_pieces))

        proxy_text = proxy_c.read_text()
        proxy_config = between(
            proxy_text,
            "        case P_HV_WINDOWS_CONFIG:",
            "        case P_HV_WINDOWS_HEAP_HIGH_WATER:",
            include_end=False,
        )
        proxy_cpufreq = between(
            proxy_text,
            "        case P_CPUFREQ_INIT:",
            "\n#endif\n\n        case P_READ_GIGALOCKER:",
            include_end=False,
        )
        (out / "cpufreq-proxy.inc").write_text(proxy_config + "\n" + proxy_cpufreq + "\n")

        for src_file in (soc_h, hv_h, platform_h, platform_c, cpufreq_c, hv_c, proxy_c, native_harness):
            report["sources"][str(src_file)] = sha(src_file)

        run_logged(
            [
                "clang",
                "-std=c17",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-fsanitize=address,undefined",
                "-fno-sanitize-recover=all",
                "-I",
                str(out),
                str(native_harness),
                "-o",
                str(out / "native"),
            ],
            out,
            "native",
        )
        native_res = run_logged([str(out / "native")], out, "native")
        assert "passed" in native_res.stdout
        report["cases"].append({"name": "native-config-ecpu-proxy", "passed": True})

        report.update(
            result="passed",
            aml_sha256=sha(out / "CPUF.aml"),
            replay=[
                "python",
                str(pathlib.Path(__file__).resolve()),
                "--mu",
                str(mu),
                "--output",
                "NEW_EMPTY_DIRECTORY",
            ],
            scope=(
                "Actual profile/capability/marker/HV.setup_adt/compiled Mu J813 CPUF.asl + "
                "AppleCpuFreqTableAdmitted gate/compiled Aura hv_soc_caps + hv_windows_configure + "
                "hv_windows_configure_ecpu + cpufreq_t8142_ecpu_khz + proxy ownership; "
                "no hardware MMIO, hv_start() register stepping, or Windows PEP qualification"
            ),
        )
    except Exception as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        report["artifacts"] = {
            p.name: {"sha256": sha(p), "bytes": p.stat().st_size}
            for p in sorted(out.iterdir())
            if p.is_file() and p.name != "receipt.json"
        }
        (out / "receipt.json").write_text(json.dumps(report, indent=2) + "\n")
    print(report["result"], str(out / "receipt.json"))
    return 0 if report["result"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
