# SPDX-License-Identifier: GPL-2.0-only
"""Verify Stage 1 release metadata request generation and fail-closed checks."""

import hashlib
import json
from pathlib import Path
import sys
import zipfile

import pytest

from tools import emit_stage1_request, package_release

COMMIT = "4dbe902be7f3acf7f17b06449001354798955908"
REPO = Path(__file__).resolve().parents[2]


def _make_packaged_dist(tmp_path, monkeypatch, version="1.0.0b21", *, variant="stage1", commit=COMMIT):
    root = tmp_path / "source"
    output = tmp_path / "dist"
    for name in (
        "LICENSE", "docs/releases/0.1.0.md", "docs/boot-options.md",
        "docs/j700-install.md", "docs/stage2-dtbs.md", "tools/compose_stage2.py",
        "tools/secboot_sign.py",
        "data/execute-window.json", "tools/execute_window.py", "docs/macho-boot-object.md",
        "LICENSES/MIT.txt", "3rdparty_licenses/LICENSE.MIT.fatfs",
        "build/aura.bin", "build/aura.macho", "build/aura-boot.macho",
        "build/aura.elf", "build/aura-raw.elf",
    ):
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(f"payload:{name}\n")
    (root / "build/build_tag.h").write_text(f'#define BUILD_TAG "{version}"\n')
    (root / "build/aura.bin").write_bytes(f"payload:build/aura.bin\n##aura_ver##{version}\0".encode())
    cfg = "#define RELEASE\n#define CHAINLOADING\n"
    if variant == "stage2":
        cfg += "#define ESP_STAGE2\n"
    (root / "build/build_cfg.h").write_text(cfg)

    def identify(command, **kwargs):
        if command[:2] == ["git", "status"]:
            return ""
        if command[:3] == ["git", "rev-parse", "HEAD"]:
            return f"{commit}\n"
        return "fixture compiler\n"

    monkeypatch.setattr(package_release, "__file__", str(root / "tools/package_release.py"))
    monkeypatch.setattr(package_release.subprocess, "check_output", identify)
    monkeypatch.setattr(
        sys, "argv",
        ["package_release.py", "--version", version, "--variant", variant, "--output", str(output)],
    )
    package_release.main()
    return output


def test_emit_stage1_request_from_packaged_release(tmp_path, monkeypatch):
    dist = _make_packaged_dist(tmp_path, monkeypatch, version="1.0.0b21")
    out = dist / "stage1-release-request-1.0.0b21.json"

    rc = emit_stage1_request.main([
        "--dist", str(dist),
        "--tag", "v1.0.0b21",
        "--version", "1.0.0b21",
        "--output", str(out),
    ])
    assert rc == 0

    req = json.loads(out.read_text(encoding="utf-8"))
    assert req["schema_version"] == 1
    assert req["domain"] == "aurora-stage1-release-metadata-v1"
    rel = req["release"]
    assert rel["tag"] == "v1.0.0b21"
    assert rel["version"] == "1.0.0b21"
    assert rel["commit"] == COMMIT
    assert rel["prerelease"] is True
    assert rel["format"] == "slim-stage1-v1"
    assert rel["min_firmware"] == "27.2"
    assert rel["release_url"] == "https://github.com/aurora-silicon/aura/releases/tag/v1.0.0b21"
    assert rel["archive"]["name"] == "aura-1.0.0b21-stage1.zip"
    assert rel["archive"]["url"] == (
        "https://github.com/aurora-silicon/aura/releases/download/v1.0.0b21/aura-1.0.0b21-stage1.zip"
    )
    zip_bytes = (dist / "aura-1.0.0b21-stage1.zip").read_bytes()
    assert rel["archive"]["size"] == len(zip_bytes)
    assert rel["archive"]["sha256"] == hashlib.sha256(zip_bytes).hexdigest()
    assert set(rel["members"]) == set(emit_stage1_request.REQUIRED_MEMBERS)
    with zipfile.ZipFile(dist / "aura-1.0.0b21-stage1.zip") as zf:
        for member, info in rel["members"].items():
            raw = zf.read(member)
            assert info["size"] == len(raw)
            assert info["sha256"] == hashlib.sha256(raw).hexdigest()


def test_stable_version_auto_sets_prerelease_false(tmp_path, monkeypatch):
    dist = _make_packaged_dist(tmp_path, monkeypatch, version="1.0.0")
    req = emit_stage1_request.build_stage1_request(
        dist_dir=dist, tag="v1.0.0", version="1.0.0",
    )
    assert req["release"]["prerelease"] is False


def test_rejects_tag_version_mismatch_and_old_firmware(tmp_path, monkeypatch):
    dist = _make_packaged_dist(tmp_path, monkeypatch, version="1.0.0b21")
    with pytest.raises(ValueError, match="must equal v1.0.0b21"):
        emit_stage1_request.build_stage1_request(
            dist_dir=dist, tag="v1.0.0b22", version="1.0.0b21",
        )
    with pytest.raises(ValueError, match=">= 27.2"):
        emit_stage1_request.build_stage1_request(
            dist_dir=dist, tag="v1.0.0b21", version="1.0.0b21", min_firmware="26.6.2",
        )


def test_rejects_dist_sha256sums_tamper(tmp_path, monkeypatch):
    dist = _make_packaged_dist(tmp_path, monkeypatch, version="1.0.0b21")
    sums = dist / "SHA256SUMS"
    sums.write_text("0" * 64 + "  aura-1.0.0b21-stage1.zip\n", encoding="utf-8")
    with pytest.raises(ValueError, match="dist/SHA256SUMS mismatch"):
        emit_stage1_request.build_stage1_request(
            dist_dir=dist, tag="v1.0.0b21", version="1.0.0b21",
        )


def test_rejects_elf_member_and_esp_stage2_config(tmp_path, monkeypatch):
    dist = _make_packaged_dist(tmp_path, monkeypatch, version="1.0.0b21")
    zpath = dist / "aura-1.0.0b21-stage1.zip"
    with zipfile.ZipFile(zpath, "a") as zf:
        zf.writestr("aura.elf", b"not-allowed")
    (dist / "SHA256SUMS").write_text(
        f"{hashlib.sha256(zpath.read_bytes()).hexdigest()}  {zpath.name}\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="forbidden debug ELF"):
        emit_stage1_request.build_stage1_request(
            dist_dir=dist, tag="v1.0.0b21", version="1.0.0b21",
        )

    dist2 = _make_packaged_dist(tmp_path / "esp2", monkeypatch, version="1.0.0b21")
    zpath2 = dist2 / "aura-1.0.0b21-stage1.zip"
    rebuilt = dist2 / "rebuilt.zip"
    bad_cfg = b"#define RELEASE\n#define CHAINLOADING\n#define ESP_STAGE2\n"
    with zipfile.ZipFile(zpath2, "r") as zin, zipfile.ZipFile(rebuilt, "w") as zout:
        inner_sums = zin.read("SHA256SUMS").decode("utf-8").splitlines()
        new_sums = [
            f"{hashlib.sha256(bad_cfg).hexdigest()}  build_cfg.h" if line.endswith("  build_cfg.h") else line
            for line in inner_sums
        ]
        for item in zin.infolist():
            if item.filename == "build_cfg.h":
                zout.writestr(item, bad_cfg)
            elif item.filename == "SHA256SUMS":
                zout.writestr(item, "\n".join(new_sums) + "\n")
            else:
                zout.writestr(item, zin.read(item.filename))
    rebuilt.replace(zpath2)
    (dist2 / "SHA256SUMS").write_text(
        f"{hashlib.sha256(zpath2.read_bytes()).hexdigest()}  {zpath2.name}\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="must not define ESP_STAGE2"):
        emit_stage1_request.build_stage1_request(
            dist_dir=dist2, tag="v1.0.0b21", version="1.0.0b21",
        )


def test_rejects_missing_required_member(tmp_path, monkeypatch):
    dist = _make_packaged_dist(tmp_path, monkeypatch, version="1.0.0b21")
    zpath = dist / "aura-1.0.0b21-stage1.zip"
    rebuilt = dist / "rebuilt.zip"
    with zipfile.ZipFile(zpath, "r") as zin, zipfile.ZipFile(rebuilt, "w") as zout:
        for item in zin.infolist():
            if item.filename != "aura-boot.macho":
                zout.writestr(item, zin.read(item.filename))
    rebuilt.replace(zpath)
    (dist / "SHA256SUMS").write_text(
        f"{hashlib.sha256(zpath.read_bytes()).hexdigest()}  {zpath.name}\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="missing required Stage 1 member: aura-boot.macho"):
        emit_stage1_request.build_stage1_request(
            dist_dir=dist, tag="v1.0.0b21", version="1.0.0b21",
        )


def test_rejects_invalid_socs(tmp_path, monkeypatch):
    dist = _make_packaged_dist(tmp_path, monkeypatch, version="1.0.0b21")
    with pytest.raises(ValueError, match="unique identifiers"):
        emit_stage1_request.build_stage1_request(
            dist_dir=dist, tag="v1.0.0b21", version="1.0.0b21", socs=["t8112", "t8112"],
        )
    with pytest.raises(ValueError, match="invalid SoC"):
        emit_stage1_request.build_stage1_request(
            dist_dir=dist, tag="v1.0.0b21", version="1.0.0b21", socs=["T8112"],
        )


def test_release_workflow_emits_stage1_request_on_release_tags():
    workflow = (REPO / ".github/workflows/release.yml").read_text(encoding="utf-8")
    assert "tools/emit_stage1_request.py" in workflow
    assert "stage1-release-request-${AURA_VERSION_TAG}.json" in workflow
