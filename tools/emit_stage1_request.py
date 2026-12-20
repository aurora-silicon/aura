#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Emit an unsigned Stage 1 release metadata request from a packaged dist/ directory.

Produces the unsigned input consumed by aurora-distributions' channel signing
workflow (aurora-installer#488): verifies the Stage 1 zip against dist/SHA256SUMS,
inner BUILD-INFO.json, inner SHA256SUMS, and Stage 1 build flags, then emits the
exact archive and required member sizes and SHA-256 digests.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import tempfile
import zipfile

DOMAIN = "aurora-stage1-release-metadata-v1"
FORMAT = "slim-stage1-v1"
DEFAULT_REPO = "aurora-silicon/aura"
DEFAULT_MIN_FIRMWARE = "27.2"
DEFAULT_SOCS = (
    "t8103", "t6000", "t6001", "t6002",
    "t8112", "t6020", "t6021", "t6022",
    "t8122", "t6030", "t6031", "t6032", "t6034",
    "t8132", "t6040", "t6041",
    "t8140", "t8142", "t6050", "t8152",
)
REQUIRED_MEMBERS = (
    "aura.bin",
    "aura.macho",
    "aura-boot.macho",
    "build_cfg.h",
    "build_tag.h",
    "data/execute-window.json",
)
VERSION_RE = re.compile(r"^\d+\.\d+\.\d+(?:(?:a|b|rc)\d+)?(?:\.\d+)?$")
PRERELEASE_RE = re.compile(r"(?:a|b|rc)\d+")
COMMIT_RE = re.compile(r"^[0-9a-f]{40}$")
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
SOC_RE = re.compile(r"^[a-z][0-9a-z]{3,15}$")
FW_RE = re.compile(r"^\d+(?:\.\d+)+$")


def _fw_tuple(version: str) -> tuple[int, ...]:
    if not isinstance(version, str) or not FW_RE.fullmatch(version):
        raise ValueError(f"invalid firmware version: {version!r}")
    return tuple(int(part) for part in version.split("."))


def _parse_sha256sums(text: str) -> dict[str, str]:
    entries: dict[str, str] = {}
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        parts = line.split(None, 1)
        if len(parts) != 2:
            raise ValueError(f"malformed SHA256SUMS line: {raw_line!r}")
        digest, name = parts
        name = name.lstrip("*")
        if not SHA256_RE.fullmatch(digest):
            raise ValueError(f"invalid SHA-256 digest in SHA256SUMS: {digest!r}")
        if name in entries:
            raise ValueError(f"duplicate SHA256SUMS entry: {name}")
        entries[name] = digest
    return entries


def build_stage1_request(
    *,
    dist_dir: Path,
    tag: str,
    version: str,
    repo: str = DEFAULT_REPO,
    min_firmware: str = DEFAULT_MIN_FIRMWARE,
    socs: list[str] | tuple[str, ...] = DEFAULT_SOCS,
    prerelease: bool | None = None,
) -> dict:
    """Build and verify an unsigned Stage 1 release request dictionary."""
    if not isinstance(version, str) or not VERSION_RE.fullmatch(version):
        raise ValueError(f"invalid Stage 1 release version: {version!r}")
    if tag != f"v{version}":
        raise ValueError(f"tag {tag!r} must equal v{version}")
    if _fw_tuple(min_firmware) < (27, 2):
        raise ValueError(f"min_firmware {min_firmware!r} must be >= 27.2")
    if not re.fullmatch(r"[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+", repo):
        raise ValueError(f"invalid repository slug: {repo!r}")

    soc_list = list(socs)
    if not soc_list or len(set(soc_list)) != len(soc_list):
        raise ValueError("socs must be a non-empty list of unique identifiers")
    for soc in soc_list:
        if not isinstance(soc, str) or not SOC_RE.fullmatch(soc):
            raise ValueError(f"invalid SoC identifier: {soc!r}")

    archive_name = f"aura-{version}-stage1.zip"
    if "debug" in archive_name:
        raise ValueError(f"forbidden debug archive name: {archive_name}")
    archive_path = dist_dir / archive_name
    if archive_path.is_symlink() or not archive_path.is_file():
        raise ValueError(f"missing Stage 1 archive: {archive_path}")

    sums_path = dist_dir / "SHA256SUMS"
    if sums_path.is_symlink() or not sums_path.is_file():
        raise ValueError(f"missing dist SHA256SUMS: {sums_path}")
    dist_sums = _parse_sha256sums(sums_path.read_text(encoding="utf-8"))

    archive_bytes = archive_path.read_bytes()
    if not archive_bytes:
        raise ValueError(f"empty Stage 1 archive: {archive_path}")
    archive_sha256 = hashlib.sha256(archive_bytes).hexdigest()
    if dist_sums.get(archive_name) != archive_sha256:
        raise ValueError(
            f"dist/SHA256SUMS mismatch for {archive_name}: "
            f"expected {dist_sums.get(archive_name)!r}, got {archive_sha256}"
        )

    members: dict[str, dict[str, int | str]] = {}
    with zipfile.ZipFile(archive_path, "r") as zf:
        bad = zf.testzip()
        if bad is not None:
            raise ValueError(f"corrupt zip member in {archive_name}: {bad}")
        names = zf.namelist()
        if len(set(names)) != len(names):
            raise ValueError(f"duplicate zip members in {archive_name}")
        for name in names:
            if name.endswith(".elf"):
                raise ValueError(f"forbidden debug ELF member in Stage 1 zip: {name}")

        if "BUILD-INFO.json" not in names or "SHA256SUMS" not in names:
            raise ValueError("Stage 1 archive missing BUILD-INFO.json or inner SHA256SUMS")

        build_info = json.loads(zf.read("BUILD-INFO.json").decode("utf-8"))
        if build_info.get("variant") != "stage1":
            raise ValueError(f"BUILD-INFO.json variant must be 'stage1', got {build_info.get('variant')!r}")
        if build_info.get("version") != version:
            raise ValueError(
                f"BUILD-INFO.json version {build_info.get('version')!r} != {version!r}"
            )
        commit = build_info.get("commit")
        if not isinstance(commit, str) or not COMMIT_RE.fullmatch(commit):
            raise ValueError(f"invalid BUILD-INFO.json commit SHA: {commit!r}")

        inner_sums = _parse_sha256sums(zf.read("SHA256SUMS").decode("utf-8"))

        for member in REQUIRED_MEMBERS:
            if member not in names:
                raise ValueError(f"missing required Stage 1 member: {member}")
            data = zf.read(member)
            if not data:
                raise ValueError(f"empty required Stage 1 member: {member}")
            digest = hashlib.sha256(data).hexdigest()
            if inner_sums.get(member) != digest:
                raise ValueError(
                    f"inner SHA256SUMS mismatch for {member}: "
                    f"expected {inner_sums.get(member)!r}, got {digest}"
                )
            members[member] = {"size": len(data), "sha256": digest}

        cfg_text = zf.read("build_cfg.h").decode("utf-8")
        if "#define RELEASE\n" not in cfg_text or "#define CHAINLOADING\n" not in cfg_text:
            raise ValueError("Stage 1 build_cfg.h must define RELEASE and CHAINLOADING")
        if "#define ESP_STAGE2\n" in cfg_text:
            raise ValueError("Stage 1 build_cfg.h must not define ESP_STAGE2")

        tag_text = zf.read("build_tag.h").decode("utf-8").strip()
        if tag_text != f'#define BUILD_TAG "{version}"':
            raise ValueError(f"build_tag.h mismatch: got {tag_text!r}")

    is_prerelease = bool(PRERELEASE_RE.search(version)) if prerelease is None else prerelease

    return {
        "schema_version": 1,
        "domain": DOMAIN,
        "release": {
            "tag": tag,
            "version": version,
            "commit": commit,
            "prerelease": is_prerelease,
            "release_url": f"https://github.com/{repo}/releases/tag/{tag}",
            "format": FORMAT,
            "min_firmware": min_firmware,
            "socs": soc_list,
            "archive": {
                "name": archive_name,
                "url": f"https://github.com/{repo}/releases/download/{tag}/{archive_name}",
                "size": len(archive_bytes),
                "sha256": archive_sha256,
            },
            "members": members,
        },
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dist", type=Path, default=Path("dist"), help="Packaged dist/ directory")
    parser.add_argument("--tag", required=True, help="Release git tag (must equal v<version>)")
    parser.add_argument("--version", required=True, help="Release version (e.g. 1.0.0b21 or 1.0.0)")
    parser.add_argument("--repo", default=DEFAULT_REPO, help="GitHub owner/repo for release URLs")
    parser.add_argument("--min-firmware", default=DEFAULT_MIN_FIRMWARE, help="Minimum firmware (>= 27.2)")
    parser.add_argument(
        "--socs",
        default=",".join(DEFAULT_SOCS),
        help="Comma-separated lowercase SoC identifiers covered by this Stage 1 release",
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--prerelease", dest="prerelease", action="store_true", default=None)
    group.add_argument("--no-prerelease", dest="prerelease", action="store_false")
    parser.add_argument("--output", type=Path, help="Output JSON path (default: <dist>/stage1-release-request-<version>.json)")
    args = parser.parse_args(argv)

    socs = [s.strip() for s in args.socs.split(",") if s.strip()]
    request = build_stage1_request(
        dist_dir=args.dist,
        tag=args.tag,
        version=args.version,
        repo=args.repo,
        min_firmware=args.min_firmware,
        socs=socs,
        prerelease=args.prerelease,
    )

    out_path = args.output or (args.dist / f"stage1-release-request-{args.version}.json")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    raw = (json.dumps(request, indent=2) + "\n").encode("utf-8")
    with tempfile.NamedTemporaryFile(dir=out_path.parent, prefix=".stage1-req-", delete=False) as tf:
        tmp_path = Path(tf.name)
        tf.write(raw)
    tmp_path.replace(out_path)

    req_sha256 = hashlib.sha256(raw).hexdigest()
    print(f"Wrote {out_path} (sha256={req_sha256})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
