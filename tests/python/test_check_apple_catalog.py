# SPDX-License-Identifier: MIT
"""Offline unit tests for tools/fwabi/check_apple_catalog.py."""

import datetime
import importlib.util
import json
from pathlib import Path
import plistlib
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "tools/fwabi/check_apple_catalog.py"
spec = importlib.util.spec_from_file_location("check_apple_catalog", SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def _mesu_bytes(entries):
    models = {}
    for model, build, version, url in entries:
        models.setdefault(model, {})[build] = {
            "Restore": {
                "ProductVersion": version,
                "BuildVersion": build,
                "FirmwareURL": url,
            }
        }
    return plistlib.dumps(
        {"MobileDeviceSoftwareVersionsByVersion": {"1": {"MobileDeviceSoftwareVersions": models}}}
    )


def _swscan_bytes(products):
    return plistlib.dumps({"Products": products})


def _dist_bytes(version, build):
    return (
        '<?xml version="1.0" encoding="utf-8"?>'
        "<installer-gui-script minSpecVersion='2'>"
        "<auxinfo><dict>"
        f"<key>BUILD</key><string>{build}</string>"
        f"<key>VERSION</key><string>{version}</string>"
        "</dict></auxinfo>"
        "</installer-gui-script>"
    ).encode("utf-8")


def test_parse_mesu_and_compare_against_repo():
    fw_names, fact_pairs = mod.load_known(
        ROOT / "src/firmware.c", ROOT / "tools/fwabi/firmware-facts.json"
    )
    mesu = _mesu_bytes(
        [
            ("Mac17,5", "26B123", "27.2", "https://example.invalid/27.2.ipsw"),
            ("Mac16,8", "26B131", "27.2.1", "https://example.invalid/27.2.1.ipsw"),
            ("Mac17,5", "26C91", "27.3.1", "https://example.invalid/27.3.1.ipsw"),
            ("Mac16,1", "26C91", "27.3.1", "https://example.invalid/27.3.1.ipsw"),
            ("iBridge2,1", "26C91", "27.3.1", "https://example.invalid/ignored.ipsw"),
        ]
    )
    releases = mod.parse_mesu_plist(mesu)
    assert set(releases) == {("27.2", "26B123"), ("27.2.1", "26B131"), ("27.3.1", "26C91")}
    assert releases[("27.3.1", "26C91")].models == {"Mac17,5", "Mac16,1"}

    covered, unknown = mod.compare_catalog(releases, fw_names, fact_pairs, min_major=14)
    assert {(r.version, r.build) for r in covered} == {("27.2", "26B123"), ("27.2.1", "26B131")}
    assert [(r.version, r.build) for r in unknown] == [("27.3.1", "26C91")]


def test_parse_swscan_and_merge():
    swscan = _swscan_bytes(
        {
            "001-00001": {
                "ExtendedMetaInfo": {"InstallAssistantPackageIdentifiers": {"OSInstall": "x"}},
                "Distributions": {"English": "https://example.invalid/001-00001.English.dist"},
                "PostDate": datetime.datetime(2026, 12, 14, 18, 0, 0),
            },
            "001-00002": {
                "ExtendedMetaInfo": {"InstallAssistantPackageIdentifiers": {"OSInstall": "x"}},
                "Distributions": {"English": "https://example.invalid/001-00002.English.dist"},
                "PostDate": datetime.datetime(2026, 12, 21, 18, 0, 0),
            },
            "001-ignored": {
                "Distributions": {"English": "https://example.invalid/001-ignored.English.dist"},
            },
        }
    )
    dists = {
        "001-00001": _dist_bytes("27.3", "26C62"),
        "001-00002": _dist_bytes("27.3.1", "26C91"),
    }
    sw_rel, notes = mod.parse_swscan_catalog(swscan, lambda pid, _u: dists[pid])
    assert not notes
    assert set(sw_rel) == {("27.3", "26C62"), ("27.3.1", "26C91")}
    assert sw_rel[("27.3", "26C62")].post_date == "2026-12-14"

    mesu_rel = mod.parse_mesu_plist(
        _mesu_bytes([("Mac17,5", "26C91", "27.3.1", "https://example.invalid/27.3.1.ipsw")])
    )
    merged = mod.merge_releases(mesu_rel, sw_rel)
    assert merged[("27.3.1", "26C91")].sources == {"mesu", "swscan"}
    assert merged[("27.3", "26C62")].sources == {"swscan"}


def test_cli_warns_by_default_and_fails_with_strict(tmp_path):
    mesu_file = tmp_path / "mesu.xml"
    mesu_file.write_bytes(
        _mesu_bytes(
            [
                ("Mac17,5", "26B123", "27.2", "https://example.invalid/27.2.ipsw"),
                ("Mac17,5", "26C91", "27.3.1", "https://example.invalid/27.3.1.ipsw"),
            ]
        )
    )
    swscan_file = tmp_path / "swscan.sucatalog"
    swscan_file.write_bytes(
        _swscan_bytes(
            {
                "001-273": {
                    "ExtendedMetaInfo": {"InstallAssistantPackageIdentifiers": {"OSInstall": "x"}},
                    "Distributions": {"English": "https://example.invalid/001-273.English.dist"},
                    "PostDate": datetime.datetime(2026, 12, 14, 18, 0, 0),
                },
            }
        )
    )
    dist_dir = tmp_path / "dists"
    dist_dir.mkdir()
    (dist_dir / "001-273.English.dist").write_bytes(_dist_bytes("27.3", "26C62"))
    summary = tmp_path / "summary.md"

    base_cmd = [
        sys.executable,
        str(SCRIPT),
        "--mesu-file",
        str(mesu_file),
        "--swscan-file",
        str(swscan_file),
        "--dist-dir",
        str(dist_dir),
        "--github-annotations",
    ]
    env = {"PATH": "", "GITHUB_STEP_SUMMARY": str(summary)}
    res = subprocess.run(base_cmd, capture_output=True, text=True, env=env)
    assert res.returncode == 0, res.stdout + res.stderr
    assert "::warning file=src/firmware.c::macOS 27.3.1 (26C91)" in res.stdout
    assert "::warning file=src/firmware.c::macOS 27.3 (26C62)" in res.stdout
    assert "27.2 (26B123)" not in res.stdout
    md = summary.read_text()
    assert "`27.3.1`" in md and "`27.3`" in md

    strict = subprocess.run(base_cmd + ["--strict"], capture_output=True, text=True)
    assert strict.returncode == 1

    as_json = subprocess.run(base_cmd + ["--json"], capture_output=True, text=True)
    assert as_json.returncode == 0
    report = json.loads(as_json.stdout)
    assert [(r["version"], r["build"]) for r in report["unknown"]] == [
        ("27.3.1", "26C91"),
        ("27.3", "26C62"),
    ]
    assert [(r["version"], r["build"]) for r in report["covered"]] == [("27.2", "26B123")]


def test_min_major_filters_older_trains():
    releases = mod.parse_mesu_plist(
        _mesu_bytes(
            [
                ("Mac14,2", "22G120", "13.5.2", "https://example.invalid/13.5.2.ipsw"),
                ("Mac17,5", "26C91", "27.3.1", "https://example.invalid/27.3.1.ipsw"),
            ]
        )
    )
    covered, unknown = mod.compare_catalog(releases, {"27.2"}, set(), min_major=14)
    assert not covered
    assert [(r.version, r.build) for r in unknown] == [("27.3.1", "26C91")]
