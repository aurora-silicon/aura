#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check aura's firmware tables in src/firmware.c against tools/fwabi/firmware-facts.json.

The facts are computed from Apple's public macOS restore images:
- os_releases: the OS iBoot version string of each release;
- gpu_images: the Mach-O UUIDs of every member of each GPU firmware image.

--check (default) proves:
1. every release that has its own row in fw_versions[] carries the image's
   iBoot string (KNOWN_DIFFERENCES lists the reviewed exceptions);
2. every other release (a point release that kept its base release's iBoot)
   is still recognized: some row carries its iBoot string;
3. every gfx_fw_images[] row keyed by a nub UUID names a UUID that the
   restore image of its release carries for that GPU.

--emit prints the fw_versions[] rows of the releases that have their own row.

Usage: tools/fwabi/aura_fw_gen.py [--check] [--facts JSON] [--source FILE] [--emit]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

# release: (the exact iBoot string aura's row carries, the exact one its full restore image carries, why they differ).
KNOWN_DIFFERENCES = {
    '13.4.1': ('iBoot-8422.121.3.1.1', 'iBoot-8422.121.1',
               'the 13.4.1 restore image ships the 13.4 iBoot; the row keeps the string seen on updated Macs'),
}

# The release whose restore image a GPU image row was computed from.
GPU_BUILDS = {'V27_2': ('26B123', '26B131')}


def load(path):
    facts = json.loads(Path(path).read_text())
    assert facts.get('kind') == 'aura-firmware', f"{path}: not an aura firmware facts file"
    return facts


def table(source, name):
    m = re.search(rf'{name}\[[^\]]*\]\s*=\s*\{{(.*?)\n\}};', source, re.S)
    assert m, f'{name}: table not found'
    return m[1]


def rows(source):
    """Every row of fw_versions[] and every nub-UUID row of gfx_fw_images[], plus the rows that did not parse."""
    vt, gt = table(source, 'fw_versions'), table(source, 'gfx_fw_images')
    vrow = r'\[(V\w+)\]\s*=\s*\{\s*V\w+\s*,\s*"([^"]+)"\s*,\s*\{([^}]*)\}\s*,\s*(\d+)\s*,\s*"([^"]+)"\s*\}'
    vers = re.findall(vrow, vt)
    unparsed = [f'fw_versions row {e}' for e in re.findall(r'\[(V\w+)\]\s*=', vt)
                if e not in {v[0] for v in vers}]
    # A nub-UUID row ends with a quoted 36-character string; match any case so a changed one is compared, not lost.
    grow = r'\{\s*(T\d{4})\s*,\s*(V\w+)\s*,\s*"(g1\d[a-z])[^"]*"\s*,[^"]*"([0-9A-Fa-f-]{36})"\s*\}'
    gpu = re.findall(grow, gt)
    # Candidate rows are counted without validating the UUID: every row whose last field is a quoted string.
    # A malformed value (short, non-hex) is then a row that did not parse, not a row that vanished.
    cand = re.findall(r'\{\s*(T\d{4})\s*,\s*(V\w+)\s*,\s*"[^"]*"\s*,(?:\{[^{}]*\}|[^{}"])*"([^"]*)"\s*\}', gt)
    good = {u for *_, u in gpu}
    unparsed += [f'gfx_fw_images row {soc} {ver}: nub UUID "{u}" is not a UUID' for soc, ver, u in cand if u not in good]
    if len(cand) != len(gpu):
        unparsed.append(f'gfx_fw_images: {len(cand)} UUID rows but {len(gpu)} parsed')
    return vers, gpu, unparsed


def check(facts, source):
    vers, gpu, unparsed = rows(source)
    assert vers and gpu, 'tables not found'
    by_name = {name: ib for _, name, _, _, ib in vers}
    known = {ib for *_, ib in vers}
    errors, own = [f'cannot parse {u}' for u in unparsed], 0
    for r in facts['os_releases']:
        if r['release'] in by_name:
            own += 1
            row = by_name[r['release']]
            if r['release'] in KNOWN_DIFFERENCES:
                # both sides of the reviewed difference are pinned: the row string and the restore-image string
                want_row, want_image, _ = KNOWN_DIFFERENCES[r['release']]
                if (row, r['iboot']) != (want_row, want_image):
                    errors.append(f"{r['release']}: row {row} / image {r['iboot']} is not the reviewed pair "
                                  f"{want_row} / {want_image}")
            elif row != r['iboot']:
                errors.append(f"{r['release']}: row {row} != image {r['iboot']}")
        elif r['iboot'] not in known:
            errors.append(f"{r['release']} ({r['build']}): {r['iboot']} is in no row; aura reports unknown")
    images = {}
    for g in facts['gpu_images']:
        images.setdefault((g['build'], g['image'].split('_')[-1]), set()).update(g['uuids'])
    for soc, ver, fam, uid in gpu:
        builds = GPU_BUILDS.get(ver)
        if not builds:
            errors.append(f'{soc} {ver} {fam}: no restore image facts for {ver}')
            continue
        for b in builds:
            if uid not in images.get((b, fam), ()):
                errors.append(f'{soc} {ver} {fam} {uid}: not a member of the {b} {fam} image')
    return errors, own, len(gpu)


def emit(facts, source):
    vers, _, _ = rows(source)
    enum = {name: e for e, name, *_ in vers}
    out = []
    for r in facts['os_releases']:
        e = enum.get(r['release'])
        if not e:
            continue
        v = [int(x) for x in r['release'].split('.')] + [0] * (3 - r['release'].count('.') - 1)
        out.append(f"    [{e}] = {{{e}, \"{r['release']}\", {{{', '.join(map(str, v))}}}, 3, \"{r['iboot']}\"}},")
    return '\n'.join(out) + '\n'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', default=ROOT / 'tools/fwabi/firmware-facts.json')
    ap.add_argument('--source', default=ROOT / 'src/firmware.c')
    ap.add_argument('--emit', action='store_true')
    ap.add_argument('--check', action='store_true', help='check the tables (the default)')
    a = ap.parse_args()
    facts, source = load(a.facts), Path(a.source).read_text()
    if a.emit:
        sys.stdout.write(emit(facts, source))
        return 0
    errors, own, gpu = check(facts, source)
    for e in errors:
        print('MISMATCH', e)
    print(f"{len(facts['os_releases'])} releases ({own} with their own row), {gpu} GPU image rows: "
          f"{'equal' if not errors else f'{len(errors)} mismatches'}")
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
