#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check aura's firmware tables in src/firmware.c against tools/fwabi/firmware-facts.json.

The facts are computed from Apple's public macOS restore images:
- os_releases: the OS iBoot version string of each release;
- gpu_images: the Mach-O UUIDs of every member of each GPU firmware image;
- gpu_nub_text: the loaded TEXT size shared by the revisions of a headerless GPU image;
- dcp_builds and dcp_images: the Mach-O UUIDs of each DCP firmware image of each release;
- gpu_digests: each two-image GPU firmware's text size, record offsets and normalized digest.

--check (default) proves:
1. every release that has its own row in fw_versions[] carries the image's
   iBoot string (KNOWN_DIFFERENCES lists the reviewed exceptions);
2. every other release (a point release that kept its base release's iBoot)
   is still recognized: some row carries its iBoot string;
3. every gfx_fw_images[] row keyed by a nub UUID matches both that UUID
   and the first segment size for the GPU in each restore image of the release;
4. every DCP firmware image the display handoff pins (a UUID string in DCP_SOURCES) is an image
   some restore image carries, and a pin in an initializer that names a release (enum
   fw_version) names the release of an image that carries it. --dcp-notes also lists, for each
   release that has pins, its restore images whose DCP image no pin names.
5. every build row of the two-image GPU table (GPU_DIGEST_TABLE in GPU_DIGEST_SOURCE) carries the text
   size, the boot-filled ranges and the digest that the restore image of its build gives (gpu_digests):
   the ranges are those G17_FILL derives from the image's own record offsets, the digest is the image's.

--emit prints the fw_versions[] rows of the releases that have their own row.

Usage: tools/fwabi/aura_fw_gen.py [--check] [--facts JSON] [--source FILE] [--gpu-source FILE] [--emit]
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

# The files whose UUID strings are DCP firmware image pins (every one of them is checked).
DCP_SOURCES = ('src/kboot.c', 'src/kboot_display_handoff.c')

# release: (the fw_versions[] row aura detects it as, why). Only for releases whose iBoot string is not in the facts
# (an encrypted image) and that have no row of their own.
RELEASE_ROWS = {
    '14.8.1': ('14.7', 'the 14.8 releases keep the 14.7 iBoot string (firmware.c), so aura detects them as 14.7'),
}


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


def gpu_rows(gt, text_sizes=None):
    """(soc, ver, family, uuid) of every gfx_fw_images row identified by a nub UUID string, and a message for every
    row that is neither such a row nor a row identified by its 16 UUID bytes. Every row is classified, so a changed
    value is compared or reported, never skipped."""
    # Check all Stage 2 rows, including those excluded from a direct Stage 1 OS boot.
    # Leave unpaired or other directives to the stray-text check.
    gt = re.sub(r'(?m)^#if !defined\(CHAINLOADING\) \|\| defined\(ESP_STAGE2\)[ \t]*\n'
                r'([^#]*)^#endif[ \t]*$', r'\1', gt)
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
            elif len(f) != 9 or strings[0] != f[8] or not re.fullmatch(r'0[xX][\da-fA-F]+|[1-9]\d*|0', f[6]):
                bad.append(f'gfx_fw_images row {head}: expected a text_size literal and final nub UUID')
            else:
                gpu.append((f[0], f[1], fam, u))
                # firmware_gfx_version_ex compares both keys. Sizes are uniform across members
                # of these images. A new image with unequal sizes needs per-member facts.
                if text_sizes is not None:
                    for build in GPU_BUILDS.get(f[1], ()):
                        size = text_sizes.get(build, {}).get(fam)
                        if size != hex(int(f[6], 0)):
                            bad.append(f'{head} {fam} {build}: text_size {f[6]} != {size}')
            continue
        by = re.findall(r'0[xX]([0-9a-fA-F]{2})', f[3])
        if len(by) != 16 or not any(int(b, 16) for b in by):
            bad.append(f'gfx_fw_images row {head}: neither a nub UUID string nor 16 UUID bytes')
    return gpu, bad


def rows(source, text_sizes=None):
    """Every row of fw_versions[] and every nub-UUID row of gfx_fw_images[], plus the rows that did not parse."""
    vt, gt = table(source, 'fw_versions'), table(source, 'gfx_fw_images')
    vrow = r'\[(V\w+)\]\s*=\s*\{\s*V\w+\s*,\s*"([^"]+)"\s*,\s*\{([^}]*)\}\s*,\s*(\d+)\s*,\s*"([^"]+)"\s*,?\s*\}'
    vers = re.findall(vrow, vt)
    unparsed = [f'fw_versions row {e}' for e in re.findall(r'\[(V\w+)\]\s*=', vt)
                if e not in {v[0] for v in vers}]
    gpu, bad = gpu_rows(gt, text_sizes)
    unparsed += bad
    return vers, gpu, unparsed


def check(facts, source):
    try:
        vers, gpu, unparsed = rows(source, facts.get("gpu_nub_text", {}))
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


def literal_sites(text):
    """(start, end, body) of every string literal of comment-free @text."""
    out, i, n = [], 0, len(text)
    while i < n:
        c = text[i]
        if c in '"\'':
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == '\\' else 1
            if c == '"':
                out.append((i, j + 1, text[i + 1:j]))
            i = j + 1
        else:
            i += 1
    return out


UUID_SHAPED = r'[0-9A-Za-z]{7,9}-[0-9A-Za-z]{3,5}-[0-9A-Za-z]{3,5}-[0-9A-Za-z]{3,5}-[0-9A-Za-z]{11,13}'
PIN_CALLS = ('memcmp', 'strcmp', 'strncmp', 'sizeof')


_NESTING = {}


def enclosing(masked, pos, open_, close):
    """Index of the unmatched @open_ before @pos, or -1 (one pass per text and bracket pair, then a lookup)."""
    key = (id(masked), open_)
    if _NESTING.get(key, (None,))[0] is not masked:
        inner, stack = [0] * (len(masked) + 1), []
        for i, c in enumerate(masked):
            inner[i] = stack[-1] if stack else -1
            if c == open_:
                stack.append(i)
            elif c == close and stack:
                stack.pop()
        inner[len(masked)] = stack[-1] if stack else -1
        _NESTING.clear() if len(_NESTING) > 8 else None
        _NESTING[key] = (masked, inner)
    return _NESTING[key][1][pos]


def pin_context(masked, a):
    """Why the string literal at @a is a DCP image pin, or None. The context decides, not the literal's syntax, so
    a malformed pin is still a pin: a .uuid field; an initializer of an array named for UUIDs or images; or, in
    code, an argument of memcmp/strcmp/strncmp/sizeof in a statement that tests a uuid variable."""
    if re.search(r'\.uuid\s*=\s*$', masked[max(0, a - 64):a]):
        return 'field'
    i, top = a, -1
    while True:
        i = enclosing(masked, i, '{', '}')
        if i < 0:
            break
        before = masked[:i].rstrip()
        if before.endswith('='):
            top = i
        elif before.endswith(')') or not before.endswith((',', '{')):
            break
    if top >= 0:
        m = re.search(r'(\w+)\s*\[[^\]]*\]\s*=\s*$', masked[max(0, top - 200):top])
        if m and re.search(r'uuid|images', m[1], re.I):
            return 'array'
        return None
    p = enclosing(masked, a, '(', ')')
    call = re.search(r'(\w+)\s*$', masked[max(0, p - 64):p]) if p >= 0 else None
    if call and call[1] in PIN_CALLS:
        start = max(masked.rfind(';', 0, a), masked.rfind('{', 0, a), masked.rfind('}', 0, a))
        end = masked.find(';', a)
        if re.search(r'\w*uuid\w*', masked[start + 1:end], re.I):
            return 'code'
    return None


def pin_sites(source):
    """(line, value, releases, why) of every DCP image pin of @source, chosen by pin_context() (or a macro named
    for a UUID, at each use), so a malformed value is still reported. releases: the enum fw_version names of the
    initializer the pin sits in (empty when it names none, as a list of images or a fallback field); None when the
    pin sits in code (a function body), whose release gate is the code's. A UUID-shaped string in no pin context
    is returned with why None, for the caller to report."""
    text = c_strip(source)
    lits = literal_sites(text)
    masked = list(text)
    for a, b, _ in lits:
        masked[a + 1:b - 1] = ' ' * (b - a - 2)
    masked = ''.join(masked)
    defines = {}
    for m in re.finditer(r'(?m)^[ \t]*#\s*define\s+(\w*UUID\w*)\s+"', text):
        defines[m.end() - 1] = m[1]
    # preprocessor lines (#ifdef around a row) are not initializer text
    masked = re.sub(r'(?m)^[ \t]*#.*$', lambda m: ' ' * len(m[0]), masked)
    macros, sites = {}, []
    for a, _, body in lits:
        if a in defines:
            macros[defines[a]] = body
            continue
        why = pin_context(masked, a)
        if why or re.fullmatch(UUID_SHAPED, body):
            sites.append((a, body, why))
    for name, body in macros.items():
        for m in re.finditer(rf'\b{name}\b', masked):
            sites.append((m.start(), body, 'macro'))
    out = []
    for pos, body, why in sorted(sites):
        i = enclosing(masked, pos, '{', '}')
        before = masked[:i].rstrip() if i >= 0 else ''
        releases = None
        if i > 0 and before and before[-1] in '={,':
            depth, j = 1, i + 1
            while j < len(masked) and depth:
                depth += {'{': 1, '}': -1}.get(masked[j], 0)
                j += 1
            releases = set(re.findall(r'\bV\d\w*', masked[i:j]))
        out.append((text.count('\n', 0, pos) + 1, body, releases, why))
    return out


def build_releases(facts, vers):
    """{build: enum fw_version aura detects it as}: by its iBoot string when the facts have it (the first row
    carrying it, as detect_firmware() picks), else by its release's row (or RELEASE_ROWS), resolved the same way."""
    first, by_name = {}, {}
    for e, name, _, _, ib in vers:
        first.setdefault(ib, e)
        by_name[name] = ib
    iboot = {r['build']: r['iboot'] for r in facts['os_releases']}
    out = {}
    for b in facts.get('dcp_builds', ()):
        ib = b.get('iboot') or iboot.get(b['build'])
        if not ib:
            row = by_name.get(b['release']) or by_name.get(RELEASE_ROWS.get(b['release'], (None,))[0])
            ib = row
        if ib in first:
            out[b['build']] = first[ib]
    return out


def dcp_check(facts, sources, vers):
    """Check 4: (errors, pins, notes)."""
    rel = build_releases(facts, vers)
    errors = [f"DCP facts: build {b['build']} ({b['release']}) is no release aura detects"
              for b in facts.get('dcp_builds', ()) if b['build'] not in rel]
    carriers = {}
    for img in facts.get('dcp_images', ()):
        for u in img['uuids']:
            carriers.setdefault(u, []).append((img['build'], img['image']))
    pins, pinned = 0, set()
    for path, source in sources.items():
        for line, uid, releases, why in pin_sites(source):
            if why is None:
                errors.append(f'{path}:{line}: UUID string {uid!r} is in no DCP pin context (.uuid field, a UUID '
                              f'or images array, a *UUID* macro, a uuid compare)')
                continue
            pins += 1
            if not re.fullmatch(UUID_RE, uid):
                errors.append(f'{path}:{line}: DCP image pin {uid!r} ({why}) is not a UUID')
                continue
            pinned.add(uid)
            where = carriers.get(uid.upper())
            if not where:
                errors.append(f'{path}:{line}: {uid} is in no restore image\'s DCP firmware')
                continue
            if releases:
                have = {rel.get(b) for b, _ in where}
                if not releases & have:
                    errors.append(f"{path}:{line}: {uid} is pinned for {'/'.join(sorted(releases))}, but the image "
                                  f"is {', '.join(f'{b} {i}' for b, i in where)} "
                                  f"({'/'.join(sorted(x for x in have if x))})")
    notes = []
    images = {(i['build'], i['image']): i['uuids'] for i in facts.get('dcp_images', ())}
    for (b, image), uuids in sorted(images.items()):
        siblings = [o for (ob, oi), o in images.items() if oi == image and ob != b and rel.get(ob) == rel.get(b)]
        if not set(uuids) & pinned and any(set(o) & pinned for o in siblings):
            notes.append(f'{rel.get(b)}: {b} {image} ({uuids[-1] if len(uuids) == 1 else ", ".join(uuids)}) '
                         f'has no pin; another {rel.get(b)} restore image of {image} has one')
    return errors, pins, notes


# The two-image GPU table: text size, boot-filled ranges, digest, build and GPU letter of each build row.
GPU_DIGEST_SOURCE = 'src/kboot_gpu.c'
GPU_DIGEST_TABLE = 't6050_gpu'
GPU_DIGEST_NUM = r'(?:0[xX][0-9a-fA-F]+|\d+)'
GPU_DIGEST_ROW = (rf'\{{\s*(\w+)\s*,\s*\{{((?:\s*\{{\s*{GPU_DIGEST_NUM}\s*,\s*{GPU_DIGEST_NUM}\s*\}}\s*,?)+)\s*\}}\s*,'
                  r'\s*\{((?:\s*0[xX][0-9a-fA-F]{2}\s*,?)+)\s*\}\s*,\s*"(\w+)"\s*,\s*\'(\w)\'\s*\}')


def g17_fill(primary, gkts):
    """The ranges the loader zeroes in a two-image GPU text before hashing, per member (base 0, then @primary): the
    header word at 0x224 (4 bytes), the data address at 0x23c (8), the tunable block that ends at the member's GKTS
    record (0x740) and the record block from that record (0x231). @gkts: the records' offsets in the joined text."""
    out = []
    for base, g in zip((0, primary), gkts):
        out += [(base + 0x224, 4), (base + 0x23c, 8), (g - 0x740, 0x740), (g, 0x231)]
    return out


def gpu_digest_rows(source):
    """(line, build, gpu, text, fills, sha256) of every build row of GPU_DIGEST_TABLE, and a message when a row (any
    string build name followed by a GPU letter) did not parse, so a changed row is reported, never skipped."""
    text = c_strip(source)
    m = re.search(rf'\b{GPU_DIGEST_TABLE}\s*=\s*\{{', text)
    if not m:
        return [], [f'{GPU_DIGEST_TABLE}: table not found']
    depth, i = 1, m.end()
    while i < len(text) and depth:
        if text[i] in '"\'':
            j = i + 1
            while j < len(text) and text[j] != text[i]:
                j += 2 if text[j] == '\\' else 1
            i = j + 1
            continue
        depth += {'{': 1, '}': -1}.get(text[i], 0)
        i += 1
    body, start = text[m.end():i - 1], m.end()
    macros = {d[1]: int(d[2], 16) for d in re.finditer(r'(?m)^[ \t]*#\s*define\s+(\w+)\s+(0[xX][0-9a-fA-F]+)\b', text)}
    rows, bad = [], []
    for r in re.finditer(GPU_DIGEST_ROW, body):
        size = macros.get(r[1]) if not re.fullmatch(r'0[xX][0-9a-fA-F]+', r[1]) else int(r[1], 16)
        line = text.count('\n', 0, start + r.start(4)) + 1
        if size is None:
            bad.append(f'{GPU_DIGEST_SOURCE}:{line}: {GPU_DIGEST_TABLE} row {r[4]}: text size {r[1]} is no hex macro')
            continue
        fills = [(int(a, 0), int(b, 0)) for a, b in re.findall(rf'\{{\s*({GPU_DIGEST_NUM})\s*,\s*({GPU_DIGEST_NUM})\s*\}}', r[2])]
        sha = ''.join(f'{int(x, 16):02x}' for x in re.findall(r'0[xX]([0-9a-fA-F]{2})', r[3]))
        rows.append((line, r[4], r[5], size, fills, sha))
    # any string followed by a character literal is a build row, whatever its characters, so a build name the row
    # pattern rejects ("26B123.1", "26B 123") is counted as unparsed instead of vanishing from both counts
    named = len(re.findall(r'"(?:[^"\\]|\\.)*"\s*,\s*\'(?:[^\'\\]|\\.)+\'', body))
    if named != len(rows) + len(bad):
        bad.append(f'{GPU_DIGEST_TABLE}: {named - len(rows) - len(bad)} build rows did not parse')
    return rows, bad


def gpu_digest_check(facts, source, min_rows=1):
    """Check 5: (errors, [(line, build)] of the rows checked). Fewer than @min_rows parsed rows is an error, so an
    emptied or renamed table cannot pass with nothing checked."""
    rows, errors = gpu_digest_rows(source)
    if len(rows) < min_rows:
        errors.append(f'{GPU_DIGEST_SOURCE}: {GPU_DIGEST_TABLE} has {len(rows)} parsed build rows, want at least '
                      f'{min_rows}')
    by_sha = {}
    for d in facts.get('gpu_digests', ()):
        by_sha.setdefault(d['sha256'], []).append(d)
    for line, build, gpu, size, fills, sha in rows:
        where = f'{GPU_DIGEST_SOURCE}:{line}: {build} G17{gpu}'
        if len(sha) != 64:
            errors.append(f'{where}: digest is not 32 bytes')
            continue
        have = by_sha.get(sha)
        if not have:
            errors.append(f'{where}: digest {sha[:16]}.. is no restore image\'s GPU firmware')
            continue
        own = [d for d in have if d['build'] == build]
        if not own:
            errors.append(f"{where}: digest {sha[:16]}.. is the {', '.join(sorted({d['build'] for d in have}))} "
                          f"firmware, not {build}'s")
            continue
        d = own[0]
        if size != int(d['text_size'], 16):
            errors.append(f"{where}: text size {size:#x} != image {d['text_size']}")
        want = g17_fill(int(d['primary_size'], 16), [int(g, 16) for g in d['gkts']])
        if fills != want:
            errors.append(f"{where}: boot-filled ranges {[(hex(a), hex(b)) for a, b in fills]} != image "
                          f"{[(hex(a), hex(b)) for a, b in want]}")
    return errors, [(r[0], r[1]) for r in rows]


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
    ap.add_argument('--dcp-source', action='append', help=f'DCP pin source (default: {", ".join(DCP_SOURCES)})')
    ap.add_argument('--dcp-notes', action='store_true', help='also list the restore images no DCP pin names')
    ap.add_argument('--gpu-source', default=ROOT / GPU_DIGEST_SOURCE, help='two-image GPU table source')
    ap.add_argument('--min-gpu-rows', type=int, default=1,
                    help='fail when the two-image GPU table has fewer parsed build rows (default 1)')
    ap.add_argument('--check', action='store_true', help='check the tables (the default)')
    a = ap.parse_args()
    facts, source = load(a.facts), Path(a.source).read_text()
    if a.emit:
        sys.stdout.write(emit(facts, source))
        return 0
    errors, own, gpu = check(facts, source)
    dcp_paths = a.dcp_source or [ROOT / p for p in DCP_SOURCES]
    try:
        vers, _, _ = rows(source)
    except AssertionError:
        vers = []
    derr, pins, notes = dcp_check(facts, {str(p): Path(p).read_text() for p in dcp_paths}, vers)
    errors += derr
    gerr, grows = gpu_digest_check(facts, Path(a.gpu_source).read_text(), a.min_gpu_rows)
    errors += gerr
    for e in errors:
        print('MISMATCH', e)
    if a.dcp_notes:
        for n in notes:
            print('NOTE', n)
    print(f"{len(facts['os_releases'])} releases ({own} with their own row), {gpu} GPU image rows, {pins} DCP image "
          f"pins, {len(grows)} GPU digest rows: {'equal' if not errors else f'{len(errors)} mismatches'}")
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
