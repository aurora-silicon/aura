# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the release packager with synthetic build files and inspect its outputs."""

import hashlib
import sys
import zipfile

import pytest

from tools import package_release


@pytest.fixture
def build(tmp_path, monkeypatch):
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
        path.write_text(name)
    (root / "build/build_tag.h").write_text('#define BUILD_TAG "fixture"\n')
    (root / "build/aura.bin").write_bytes(b"image\0##aura_ver##fixture\0tail")

    def identify(command, **kwargs):
        if command[:2] == ["git", "status"]:
            return ""
        if command[:3] == ["git", "rev-parse", "HEAD"]:
            return "fixture-source\n"
        return "fixture compiler\n"

    monkeypatch.setattr(package_release, "__file__", str(root / "tools/package_release.py"))
    monkeypatch.setattr(package_release.subprocess, "check_output", identify)

    def package(variant):
        config = "#define RELEASE\n#define CHAINLOADING\n"
        if variant == "stage2":
            config += "#define ESP_STAGE2\n"
        (root / "build/build_cfg.h").write_text(config)
        monkeypatch.setattr(sys, "argv", ["package_release.py", "--version", "fixture",
                                         "--variant", variant, "--output", str(output)])
        package_release.main()

    return output, package


def test_both_variants_and_checksums(build):
    output, package = build
    package("stage1")
    package("stage2")

    for variant in ("stage1", "stage2"):
        name = f"aura-fixture-{variant}"
        with zipfile.ZipFile(output / f"{name}.zip") as archive:
            assert archive.testzip() is None
            assert ("aura-boot.macho" in archive.namelist()) == (variant == "stage1")
            assert "tools/secboot_sign.py" in archive.namelist()
            assert "3rdparty_licenses/LICENSE.MIT.fatfs" in archive.namelist()
        with zipfile.ZipFile(output / f"{name}-debug.zip") as archive:
            assert archive.testzip() is None
            assert set(archive.namelist()) == {"aura.elf", "aura-raw.elf", "BUILD-INFO.json"}
    checksums = [f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path.name}"
                 for path in sorted(output.glob("*.zip"))]
    assert (output / "SHA256SUMS").read_text().splitlines() == checksums
    assert len(list(output.iterdir())) == 5


@pytest.mark.parametrize("failure", ["debug archive", "archive checksum"])
def test_failed_repack_preserves_published_assets(build, monkeypatch, failure):
    output, package = build
    package("stage1")
    package("stage2")
    before = {path.name: path.read_bytes() for path in output.iterdir()}
    (output.parent / "source/build/aura.bin").write_bytes(b"changed build image\0##aura_ver##fixture\0")
    write = zipfile.ZipFile.write
    read_bytes = package_release.Path.read_bytes

    def fail_write(archive, path, *args, **kwargs):
        if path.name == "aura-raw.elf":
            raise OSError("injected debug archive failure")
        return write(archive, path, *args, **kwargs)

    def fail_checksum(path):
        if path.name == "aura-fixture-stage2.zip":
            raise OSError("injected archive checksum failure")
        return read_bytes(path)

    with monkeypatch.context() as patch:
        if failure == "debug archive":
            patch.setattr(zipfile.ZipFile, "write", fail_write)
        else:
            patch.setattr(package_release.Path, "read_bytes", fail_checksum)
        with pytest.raises(OSError, match=f"injected {failure} failure"):
            package("stage2")

    assert {path.name: path.read_bytes() for path in output.iterdir()} == before
    package("stage2")
    assert set(path.name for path in output.iterdir()) == before.keys()


@pytest.mark.parametrize("image", [b"no marker", b"##aura_ver##fixture-2\0", b"##aura_ver##1.0.0b21\0"])
def test_image_must_report_the_requested_version(build, image):
    output, package = build
    (output.parent / "source/build/aura.bin").write_bytes(image)
    with pytest.raises(SystemExit, match="does not report the requested release version"):
        package("stage2")
    assert not output.exists() or not list(output.glob("*.zip"))
