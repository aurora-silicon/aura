#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Compare Apple's public macOS catalog metadata against aura's firmware table.

Only public Apple XML catalog metadata is read (MESU IPSW catalog and, optionally,
Apple's Software Update catalog plus small InstallAssistant .English.dist files).
No IPSW archives or Apple firmware binaries are downloaded or inspected.

A catalog release (ProductVersion, BuildVersion) counts as covered when either:
1. ProductVersion has its own row in fw_versions[] (src/firmware.c), or
2. (ProductVersion, BuildVersion) is recorded in tools/fwabi/firmware-facts.json
   os_releases[], which aura_fw_gen.py verifies maps to a recognized fw_versions[]
   row (such as point releases that keep their base release's iBoot string).

Any published release missing from both emits a warning (and exits non-zero under
--strict).
"""

import argparse
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import plistlib
import re
import sys
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import aura_fw_gen as fw_gen  # noqa: E402

MESU_URL = (
    "https://mesu.apple.com/assets/macos/com_apple_macOSIPSW/"
    "com_apple_macOSIPSW.xml"
)
SWSCAN_URLS = (
    "https://swscan.apple.com/content/catalogs/others/"
    "index-27-26-15-14-13-12-10.16-10.15-10.14-10.13-10.12-10.11-10.10-10.9-"
    "mountainlion-lion-snowleopard-leopard.merged-1.sucatalog",
)
MAX_CATALOG_BYTES = 16 * 1024 * 1024
MAX_DIST_BYTES = 512 * 1024
DEFAULT_TIMEOUT = 20
USER_AGENT = "aura-firmware-catalog-check/1"


@dataclass
class CatalogRelease:
    version: str
    build: str
    sources: set[str] = field(default_factory=set)
    models: set[str] = field(default_factory=set)
    urls: set[str] = field(default_factory=set)
    post_date: str = ""


def version_key(version: str) -> tuple[int, ...]:
    parts = [int(x) for x in re.findall(r"\d+", version)]
    return tuple(parts) if parts else (0,)


def fetch_bytes(url: str, max_bytes: int, timeout: int = DEFAULT_TIMEOUT) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        data = resp.read(max_bytes + 1)
    if len(data) > max_bytes:
        raise ValueError(f"{url}: response exceeds {max_bytes} bytes")
    return data


def parse_mesu_plist(data: bytes) -> dict[tuple[str, str], CatalogRelease]:
    """Extract (ProductVersion, BuildVersion) entries for Apple Silicon Macs."""
    plist = plistlib.loads(data)
    by_ver = plist.get("MobileDeviceSoftwareVersionsByVersion", {})
    found: dict[tuple[str, str], CatalogRelease] = {}
    if not isinstance(by_ver, dict):
        return found
    for ver_bucket in by_ver.values():
        if not isinstance(ver_bucket, dict):
            continue
        models = ver_bucket.get("MobileDeviceSoftwareVersions", {})
        if not isinstance(models, dict):
            continue
        for model, builds in models.items():
            if not isinstance(model, str) or not model.startswith("Mac"):
                continue
            if not isinstance(builds, dict):
                continue
            for build_key, entry in builds.items():
                if not isinstance(entry, dict):
                    continue
                restore = entry.get("Restore")
                if not isinstance(restore, dict):
                    continue
                version = restore.get("ProductVersion")
                build = restore.get("BuildVersion") or build_key
                url = restore.get("FirmwareURL", "")
                if not isinstance(version, str) or not isinstance(build, str):
                    continue
                version, build = version.strip(), build.strip()
                if not version or not build:
                    continue
                key = (version, build)
                rel = found.setdefault(key, CatalogRelease(version=version, build=build))
                rel.sources.add("mesu")
                rel.models.add(model)
                if isinstance(url, str) and url:
                    rel.urls.add(url)
    return found


def parse_dist_xml(data: bytes) -> tuple[str, str] | None:
    """Extract (VERSION, BUILD) from an InstallAssistant .English.dist XML."""
    text = data.decode("utf-8", errors="replace")
    m = re.search(r"<auxinfo>\s*(<dict>.*?</dict>)\s*</auxinfo>", text, re.S)
    if m:
        wrapped = (
            '<?xml version="1.0" encoding="UTF-8"?>'
            '<plist version="1.0">' + m.group(1) + "</plist>"
        ).encode("utf-8")
        try:
            aux = plistlib.loads(wrapped)
            version = aux.get("VERSION")
            build = aux.get("BUILD")
            if isinstance(version, str) and isinstance(build, str):
                version, build = version.strip(), build.strip()
                if version and build:
                    return version, build
        except Exception:
            pass
    vm = re.search(r"<key>\s*VERSION\s*</key>\s*<string>\s*([^<\s]+)\s*</string>", text)
    bm = re.search(r"<key>\s*BUILD\s*</key>\s*<string>\s*([^<\s]+)\s*</string>", text)
    if vm and bm:
        return vm.group(1).strip(), bm.group(1).strip()
    return None


def parse_swscan_catalog(
    data: bytes, fetch_dist
) -> tuple[dict[tuple[str, str], CatalogRelease], list[str]]:
    """Extract InstallAssistant releases from an Apple Software Update catalog."""
    plist = plistlib.loads(data)
    products = plist.get("Products", {})
    found: dict[tuple[str, str], CatalogRelease] = {}
    notes: list[str] = []
    if not isinstance(products, dict):
        return found, notes
    for prod_id, prod in sorted(products.items()):
        if not isinstance(prod, dict):
            continue
        meta = prod.get("ExtendedMetaInfo")
        if not isinstance(meta, dict) or "InstallAssistantPackageIdentifiers" not in meta:
            continue
        dists = prod.get("Distributions")
        if not isinstance(dists, dict):
            continue
        dist_url = dists.get("English") or dists.get("en")
        if not isinstance(dist_url, str) or not dist_url:
            continue
        try:
            dist_bytes = fetch_dist(prod_id, dist_url)
        except Exception as err:
            notes.append(f"swscan product {prod_id}: could not fetch distribution metadata ({err})")
            continue
        parsed = parse_dist_xml(dist_bytes)
        if not parsed:
            continue
        version, build = parsed
        key = (version, build)
        rel = found.setdefault(key, CatalogRelease(version=version, build=build))
        rel.sources.add("swscan")
        post = prod.get("PostDate")
        if post is not None:
            post_str = post.strftime("%Y-%m-%d") if hasattr(post, "strftime") else str(post)
            if not rel.post_date or post_str > rel.post_date:
                rel.post_date = post_str
    return found, notes


def merge_releases(
    *maps: dict[tuple[str, str], CatalogRelease],
) -> dict[tuple[str, str], CatalogRelease]:
    merged: dict[tuple[str, str], CatalogRelease] = {}
    for mapping in maps:
        for key, rel in mapping.items():
            dst = merged.setdefault(key, CatalogRelease(version=rel.version, build=rel.build))
            dst.sources |= rel.sources
            dst.models |= rel.models
            dst.urls |= rel.urls
            if rel.post_date and (not dst.post_date or rel.post_date > dst.post_date):
                dst.post_date = rel.post_date
    return merged


def load_known(
    source_path: Path, facts_path: Path | None
) -> tuple[set[str], set[tuple[str, str]]]:
    vers, _, unparsed = fw_gen.rows(source_path.read_text())
    if unparsed:
        raise ValueError(f"{source_path}: could not parse table rows: {unparsed}")
    fw_names = {name for _, name, _, _, _ in vers}
    fact_pairs: set[tuple[str, str]] = set()
    if facts_path and facts_path.is_file():
        facts = fw_gen.load(facts_path)
        for entry in facts.get("os_releases", ()):
            rel = entry.get("release")
            bld = entry.get("build")
            if isinstance(rel, str) and isinstance(bld, str):
                fact_pairs.add((rel, bld))
    return fw_names, fact_pairs


def compare_catalog(
    releases: dict[tuple[str, str], CatalogRelease],
    fw_names: set[str],
    fact_pairs: set[tuple[str, str]],
    min_major: int = 14,
) -> tuple[list[CatalogRelease], list[CatalogRelease]]:
    """Split catalog releases into (covered, unknown) for releases with major >= min_major."""
    covered: list[CatalogRelease] = []
    unknown: list[CatalogRelease] = []
    ordered = sorted(
        releases.values(),
        key=lambda r: (version_key(r.version), r.build),
        reverse=True,
    )
    for rel in ordered:
        if version_key(rel.version)[0] < min_major:
            continue
        if rel.version in fw_names or (rel.version, rel.build) in fact_pairs:
            covered.append(rel)
        else:
            unknown.append(rel)
    return covered, unknown


def format_summary_markdown(
    covered: list[CatalogRelease],
    unknown: list[CatalogRelease],
    notes: list[str],
) -> str:
    lines = ["## Apple Public Firmware Catalog Check", ""]
    if not unknown:
        lines.append(
            f"All {len(covered)} published macOS release(s) are covered by "
            "`src/firmware.c` or `tools/fwabi/firmware-facts.json`."
        )
    else:
        lines.append(
            f"Found **{len(unknown)}** published macOS release(s) not yet covered by "
            "`src/firmware.c` or `tools/fwabi/firmware-facts.json` "
            f"({len(covered)} covered):"
        )
        lines.append("")
        lines.append("| macOS | Build | Sources | Models | Posted |")
        lines.append("| --- | --- | --- | --- | --- |")
        for rel in unknown:
            sources = ", ".join(sorted(rel.sources))
            models = str(len(rel.models)) if rel.models else "-"
            posted = rel.post_date or "-"
            lines.append(f"| `{rel.version}` | `{rel.build}` | {sources} | {models} | {posted} |")
    if notes:
        lines.append("")
        lines.append("Notes:")
        for note in notes:
            lines.append(f"- {note}")
    lines.append("")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--source", type=Path, default=ROOT / "src/firmware.c")
    ap.add_argument("--facts", type=Path, default=ROOT / "tools/fwabi/firmware-facts.json")
    ap.add_argument("--mesu-url", default=MESU_URL)
    ap.add_argument("--mesu-file", type=Path, help="Read MESU XML plist from a local file")
    ap.add_argument("--swscan-url", action="append", help="Override Software Update catalog URL(s)")
    ap.add_argument("--swscan-file", type=Path, help="Read swscan XML plist from a local file")
    ap.add_argument(
        "--dist-dir",
        type=Path,
        help="Directory of local <product_id>.English.dist files when using --swscan-file",
    )
    ap.add_argument("--no-swscan", action="store_true", help="Skip the Software Update catalog")
    ap.add_argument(
        "--min-major",
        type=int,
        default=14,
        help="Ignore catalog releases older than this macOS major version (default: 14)",
    )
    ap.add_argument("--timeout", type=int, default=DEFAULT_TIMEOUT)
    ap.add_argument(
        "--github-annotations",
        action="store_true",
        help="Emit GitHub Actions ::warning:: lines (also enabled when GITHUB_ACTIONS=true)",
    )
    ap.add_argument("--json", action="store_true", help="Print JSON report to stdout")
    ap.add_argument(
        "--strict",
        action="store_true",
        help="Exit with status 1 when unrecognized releases are found",
    )
    args = ap.parse_args(argv)

    fw_names, fact_pairs = load_known(args.source, args.facts)
    notes: list[str] = []

    if args.mesu_file:
        mesu_data = args.mesu_file.read_bytes()
    else:
        mesu_data = fetch_bytes(args.mesu_url, MAX_CATALOG_BYTES, timeout=args.timeout)
    mesu_releases = parse_mesu_plist(mesu_data)

    swscan_releases: dict[tuple[str, str], CatalogRelease] = {}
    if not args.no_swscan:
        if args.swscan_file:
            def local_dist(prod_id: str, url: str) -> bytes:
                if args.dist_dir:
                    for candidate in (
                        args.dist_dir / f"{prod_id}.English.dist",
                        args.dist_dir / Path(url).name,
                    ):
                        if candidate.is_file():
                            return candidate.read_bytes()
                raise FileNotFoundError(f"no local dist file for {prod_id} ({url})")

            swscan_releases, sw_notes = parse_swscan_catalog(
                args.swscan_file.read_bytes(), local_dist
            )
            notes.extend(sw_notes)
        else:
            urls = args.swscan_url or list(SWSCAN_URLS)
            fetched = False
            for url in urls:
                try:
                    sw_data = fetch_bytes(url, MAX_CATALOG_BYTES, timeout=args.timeout)
                    swscan_releases, sw_notes = parse_swscan_catalog(
                        sw_data,
                        lambda _pid, u: fetch_bytes(u, MAX_DIST_BYTES, timeout=args.timeout),
                    )
                    notes.extend(sw_notes)
                    fetched = True
                    break
                except (urllib.error.URLError, TimeoutError, ValueError) as err:
                    notes.append(f"swscan catalog unavailable ({url}): {err}")
            if not fetched and not swscan_releases:
                notes.append("continuing with MESU IPSW catalog results only")

    releases = merge_releases(mesu_releases, swscan_releases)
    covered, unknown = compare_catalog(releases, fw_names, fact_pairs, min_major=args.min_major)

    emit_gha = args.github_annotations or os.environ.get("GITHUB_ACTIONS") == "true"
    if args.json:
        payload = {
            "covered": [
                {
                    "version": r.version,
                    "build": r.build,
                    "sources": sorted(r.sources),
                    "model_count": len(r.models),
                    "post_date": r.post_date,
                }
                for r in covered
            ],
            "unknown": [
                {
                    "version": r.version,
                    "build": r.build,
                    "sources": sorted(r.sources),
                    "model_count": len(r.models),
                    "post_date": r.post_date,
                }
                for r in unknown
            ],
            "notes": notes,
        }
        print(json.dumps(payload, indent=2))
    else:
        for rel in unknown:
            src = ",".join(sorted(rel.sources))
            detail = f" ({len(rel.models)} Mac models)" if rel.models else ""
            msg = (
                f"macOS {rel.version} ({rel.build}) in Apple public catalog [{src}]{detail} "
                "is not in src/firmware.c or tools/fwabi/firmware-facts.json"
            )
            if emit_gha:
                print(f"::warning file=src/firmware.c::{msg}")
            print(f"WARNING: {msg}")
        for note in notes:
            if emit_gha:
                print(f"::notice::{note}")
            print(f"NOTE: {note}")
        print(
            f"Checked {len(covered) + len(unknown)} catalog releases "
            f"(major >= {args.min_major}): {len(covered)} covered, {len(unknown)} unrecognized."
        )

    summary_path = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary_path:
        with open(summary_path, "a", encoding="utf-8") as fh:
            fh.write(format_summary_markdown(covered, unknown, notes))

    return 1 if (args.strict and unknown) else 0


if __name__ == "__main__":
    sys.exit(main())
