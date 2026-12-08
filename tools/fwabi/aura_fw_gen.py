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


def c_strip(src):
    """@src with every comment replaced by spaces (newlines kept). String and character literals, escapes included,
    are copied as they are, so a // or /* inside a string is text, not a comment."""
    out, i, n = [], 0, len(src)
    while i < n:
        c = src[i]
        if c in '"\'':
            j = i + 1
            while j < n and src[j] != c:
                j += 2 if src[j] == '\\' else 1
            out.append(src[i:j + 1])
            i = j + 1
        elif src.startswith('//', i):
            j = src.find('\n', i)
            j = n if j < 0 else j
            out.append(' ' * (j - i))
            i = j
        elif src.startswith('/*', i):
            j = src.find('*/', i + 2)
            j = n if j < 0 else j + 2
            out.append(re.sub(r'[^\n]', ' ', src[i:j]))
            i = j
        else:
            out.append(c)
            i += 1
    return ''.join(out)


def c_groups(text):
    """Scan comment-free @text skipping string and character literals: the top-level {...} groups, and a message
    for anything else at the top level (stray text, an unterminated group)."""
    groups, bad, depth, start, i, n = [], [], 0, None, 0, len(text)
    while i < n:
        c = text[i]
        if c in '"\'':
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == '\\' else 1
            if depth == 0:
                bad.append(f'stray literal {text[i:j + 1][:40]!r}')
            i = j + 1
            continue
        if c == '{':
            if depth == 0:
                start = i + 1
            depth += 1
        elif c == '}':
            depth -= 1
            if depth == 0:
                groups.append(text[start:i])
            elif depth < 0:
                bad.append('unbalanced }')
                depth = 0
        elif depth == 0 and not (c.isspace() or c == ','):
            bad.append(f'stray text {text[i:i + 40]!r}')
            while i + 1 < n and text[i + 1] not in '{,':
                i += 1
        i += 1
    if depth:
        bad.append(f'unterminated row {text[start:start + 60]!r}')
    return groups, bad


def table(source, name):
    """The body of initializer table @name, found on the comment-free source by literal-aware brace matching."""
    text = c_strip(source)
    m = re.search(rf'\b{name}\s*\[[^\]]*\]\s*=\s*\{{', text)
    assert m, f'{name}: table not found'
    depth, i, n = 1, m.end(), len(text)
    while i < n and depth:
        c = text[i]
        if c in '"\'':
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == '\\' else 1
            i = j + 1
            continue
        depth += {'{': 1, '}': -1}.get(c, 0)
        i += 1
    assert depth == 0, f'{name}: table is not terminated'
    return text[m.end():i - 1]


def c_split(text, sep=','):
    """Top-level fields of one comment-free row: split at @sep outside braces and literals."""
    out, depth, cur, i, n = [], 0, '', 0, len(text)
    while i < n:
        c = text[i]
        if c in '"\'':
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == '\\' else 1
            cur += text[i:j + 1]
            i = j + 1
            continue
        depth += {'{': 1, '}': -1}.get(c, 0)
        if c == sep and depth == 0:
            out.append(cur.strip())
            cur = ''
        else:
            cur += c
        i += 1
    if cur.strip():
        out.append(cur.strip())
    return out   # a trailing separator leaves no empty last piece


UUID_RE = r'[0-9A-Fa-f]{8}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{12}'


def gpu_rows(gt):
    """(soc, ver, family, uuid) of every gfx_fw_images row identified by a nub UUID string, and a message for every
    row that is neither such a row nor a row identified by its 16 UUID bytes. Every row is classified, so a changed
    value is compared or reported, never skipped."""
    rows, bad = c_groups(gt)
    bad = [f'gfx_fw_images: {b}' for b in bad]
    gpu = []
    for row in rows:
        f = c_split(row)
        head = ' '.join(f[:2])
        fm = re.fullmatch(r'"(g1\d[a-z])[^"]*"', f[2]) if len(f) >= 4 else None
        if not fm or not re.fullmatch(r'T\d{4}', f[0]) or not re.fullmatch(r'V\w+', f[1]):
            bad.append(f'gfx_fw_images row "{row.strip()[:60]}": not a GPU image row')
            continue
        fam = fm[1]
        strings = [x for x in f[3:] if x.startswith('"')]
        if strings:
            u = strings[-1].strip('"')
            if len(strings) != 1 or not re.fullmatch(UUID_RE, u):
                bad.append(f'gfx_fw_images row {head}: nub UUID "{u}" is not a UUID')
            else:
                gpu.append((f[0], f[1], fam, u))
            continue
        by = re.findall(r'0[xX]([0-9a-fA-F]{2})', f[3])
        if len(by) != 16 or not any(int(b, 16) for b in by):
            bad.append(f'gfx_fw_images row {head}: neither a nub UUID string nor 16 UUID bytes')
    return gpu, bad


def rows(source):
    """Every row of fw_versions[] and every nub-UUID row of gfx_fw_images[], plus the rows that did not parse."""
    vt, gt = table(source, 'fw_versions'), table(source, 'gfx_fw_images')
    vrow = r'\[(V\w+)\]\s*=\s*\{\s*V\w+\s*,\s*"([^"]+)"\s*,\s*\{([^}]*)\}\s*,\s*(\d+)\s*,\s*"([^"]+)"\s*,?\s*\}'
    vers = re.findall(vrow, vt)
    unparsed = [f'fw_versions row {e}' for e in re.findall(r'\[(V\w+)\]\s*=', vt)
                if e not in {v[0] for v in vers}]
    gpu, bad = gpu_rows(gt)
    unparsed += bad
    return vers, gpu, unparsed


def check(facts, source):
    try:
        vers, gpu, unparsed = rows(source)
        assert vers and gpu, 'tables not found'
    except AssertionError as e:   # a table that cannot be delimited is a failure to report, not a crash
        return [f'cannot parse: {e}'], 0, 0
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
