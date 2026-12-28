# SPDX-License-Identifier: MIT
"""aura's firmware tables must equal the facts computed from the restore images."""
import copy
import importlib.util
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('aura_fw_gen', ROOT / 'tools/fwabi/aura_fw_gen.py')
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)

FACTS = gen.load(ROOT / 'tools/fwabi/firmware-facts.json')
SOURCE = (ROOT / 'src/firmware.c').read_text()


def test_tables_equal_facts():
    errors, own, gpu = gen.check(FACTS, SOURCE)
    assert not errors, errors
    assert own >= 40 and gpu >= 7


def test_g13c_273_nub_identities():
    expected = next(g['uuids'] for g in FACTS['gpu_images']
                    if g['build'] == '26C62' and g['image'] == 'armfw_g13x')
    _, rows, errors = gen.rows(SOURCE, FACTS['gpu_nub_text'])
    assert not errors, errors
    found = [uid for soc, ver, family, uid in rows
             if (soc, ver, family) == ('T6001', 'V27_3', 'g13x')]
    assert len(set(expected)) == 2
    assert sorted(found) == sorted(expected)


def test_g14c_handoff_covers_both_image_revisions():
    # Membership alone would let one revision disappear or be listed twice.
    _, rows, bad = gen.rows(SOURCE)
    assert not bad
    selected = [uid for soc, ver, family, uid in rows
                if (soc, ver, family) == ('T6021', 'V27_2', 'g14c')]
    for build in gen.GPU_BUILDS['V27_2']:
        expected = next(g['uuids'] for g in FACTS['gpu_images']
                        if g['build'] == build and g['image'] == 'armfw_g14c')
        assert len(set(expected)) == 2
        assert sorted(selected) == sorted(expected)


@pytest.mark.parametrize('directive', ['#if 0', '#ifdef ESP_STAGE2', ''])
def test_g14c_unexpected_guard_rejected(directive):
    guard = '#if !defined(CHAINLOADING) || defined(ESP_STAGE2)'
    table = gen.table(SOURCE, 'gfx_fw_images')
    assert guard in table
    _, errors = gen.gpu_rows(table.replace(guard, directive))
    assert errors


@pytest.mark.parametrize('build', ['26B123', '26B131'])
def test_t6034_has_both_g15c_members(build):
    expected = next(g['uuids'] for g in FACTS['gpu_images']
                    if g['build'] == build and g['image'] == 'armfw_g15c')
    _, rows, errors = gen.rows(SOURCE, FACTS['gpu_nub_text'])
    assert not errors, errors
    found = [uid for soc, ver, family, uid in rows
             if (soc, ver, family) == ('T6034', 'V27_2', 'g15c')]
    assert len(set(expected)) == 2
    assert sorted(found) == sorted(expected)


def test_emit_reproduces_rows():
    norm = lambda s: re.sub(r'\s+', '', s)
    rows = {norm(m[0]) for m in re.finditer(r'\[V\w+\]\s*=\s*\{V\w+,[^\n]*\},', SOURCE)}
    emitted = [norm(line) for line in gen.emit(FACTS, SOURCE).splitlines()]
    known = set(gen.KNOWN_DIFFERENCES)
    mismatched = [e for e in emitted if e not in rows and not any(f'"{k}"' in e for k in known)]
    assert not mismatched, mismatched


def release(f, name):
    return next(r for r in f['os_releases'] if r['release'] == name)


MUTATIONS = {
    'row-iboot': lambda f: release(f, '27.2').update(iboot='mBoot-20457.41.4'),
    'point-release-unknown': lambda f: release(f, '27.2.1').update(iboot='mBoot-20457.41.9'),
    'gpu-uuid': lambda f: [g['uuids'].clear() for g in f['gpu_images'] if g['image'] == 'armfw_g15s'],
}


@pytest.mark.parametrize('name', sorted(MUTATIONS))
def test_mutation_is_caught(name):
    facts = copy.deepcopy(FACTS)
    MUTATIONS[name](facts)
    errors, _, _ = gen.check(facts, SOURCE)
    assert errors, f'{name}: mutation survived'


SOURCE_MUTATIONS = {
    'lowercase-uuid': lambda t: t.replace('3FC79C19-5D8B-3EE9-80FF-0F49FC416C00', '3fc79c19-5d8b-3ee9-80ff-0f49fc416c00'),
    'space-before-brace': lambda t: t.replace('"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00"}', '"3FC79C19-5D8B-3EE9-80FF-0F49FC416C01" }'),
    'known-difference-row': lambda t: t.replace('"iBoot-8422.121.3.1.1"', '"iBoot-0.0.0"'),
    'short-uuid': lambda t: t.replace('"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00"', '"3FC79C19-5D8B-3EE9-80FF-0F49FC416C0"'),
    'non-hex-uuid': lambda t: t.replace('"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00"', '"ZFC79C19-5D8B-3EE9-80FF-0F49FC416C00"'),
    'trailing-comma-changed': lambda t: t.replace('"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00"}', '"3FC79C19-5D8B-3EE9-80FF-0F49FC416C01",}'),
    'comment-changed': lambda t: t.replace('"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00"}', '"3FC79C19-5D8B-3EE9-80FF-0F49FC416C01" /* x */}'),
    'unparsable-version-row': lambda t: t.replace('{V27_2,      "27.2",', '{V27_2,      AURA_27_2_NAME,'),
}


@pytest.mark.parametrize('name', sorted(SOURCE_MUTATIONS))
def test_source_mutation_is_caught(name):
    source = SOURCE_MUTATIONS[name](SOURCE)
    assert source != SOURCE, f'{name}: mutation did not apply'
    errors, _, _ = gen.check(copy.deepcopy(FACTS), source)
    assert errors, f'{name}: mutation survived'


@pytest.mark.parametrize('family,size', [('g14g', '0x60000'), ('g14s', '0x5c000')])
@pytest.mark.parametrize('replacement', ['0x58000', 'UNKNOWN_SIZE', '0x60000, 0'])
def test_nub_text_size_is_checked(family, size, replacement):
    prefix = f'"{family} 27.2", {{0}}, 0, 0, '
    changed = SOURCE.replace(prefix + size, prefix + replacement)
    assert changed != SOURCE
    errors, _, _ = gen.check(FACTS, changed)
    assert any('text_size' in e for e in errors), errors


@pytest.mark.parametrize('replacement', ['0x50000', 'UNKNOWN_SIZE'])
def test_g13x_nub_text_size_is_checked(replacement):
    prefix = '"g13x 27.2 b000", {0}, 0, 0, '
    changed = SOURCE.replace(prefix + '0x54000', prefix + replacement)
    assert changed != SOURCE
    errors, _, _ = gen.check(FACTS, changed)
    assert any('text_size' in e for e in errors), errors


@pytest.mark.parametrize('build', ['26B123', '26B131'])
@pytest.mark.parametrize('family', ['g14s', 'g13x'])
def test_missing_nub_text_fact_fails(build, family):
    facts = copy.deepcopy(FACTS)
    del facts['gpu_nub_text'][build][family]
    errors, _, _ = gen.check(facts, SOURCE)
    assert any(f'{family} {build}: text_size' in e for e in errors), errors


@pytest.mark.parametrize('build', ['26B123', '26B131'])
def test_g13x_t6002_nub_identities(build):
    expected = next(g['uuids'] for g in FACTS['gpu_images']
                    if g['build'] == build and g['image'] == 'armfw_g13x')
    _, rows, errors = gen.rows(SOURCE, FACTS['gpu_nub_text'])
    assert not errors, errors
    found = [uid for soc, ver, family, uid in rows
             if (soc, ver, family) == ('T6002', 'V27_2', 'g13x')]
    assert len(set(expected)) == 2
    assert sorted(found) == sorted(expected)


@pytest.mark.parametrize('build', ['26B123', '26B131'])
def test_g15d_nub_identities(build):
    expected = next(g['uuids'] for g in FACTS['gpu_images']
                    if g['build'] == build and g['image'] == 'armfw_g15d')
    _, rows, errors = gen.rows(SOURCE, FACTS['gpu_nub_text'])
    assert not errors, errors
    found = [uid for soc, ver, family, uid in rows
             if (soc, ver, family) == ('T6032', 'V27_2', 'g15d')]
    assert len(set(expected)) == 2
    assert sorted(found) == sorted(expected)


def test_space_before_brace_still_parsed():
    source = SOURCE.replace('"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00"}', '"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00" }')
    errors, _, gpu = gen.check(FACTS, source)
    assert not errors and gpu == gen.check(FACTS, SOURCE)[2]


def test_documented_check_flag():
    import subprocess, sys
    r = subprocess.run([sys.executable, str(ROOT / 'tools/fwabi/aura_fw_gen.py'), '--check'], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_known_difference_image_side_pinned():
    facts = copy.deepcopy(FACTS)
    r = next(x for x in facts['os_releases'] if x['release'] == '13.4.1')
    r['iboot'] = 'iBoot-0.0.0'
    errors, _, _ = gen.check(facts, SOURCE)
    assert any('13.4.1' in e for e in errors), errors


@pytest.mark.parametrize('form', [',}', ' /* note */}', ', // note\n}'])
def test_legal_row_forms_still_compared(form):
    source = SOURCE.replace('"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00"}', '"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00"' + form)
    errors, _, gpu = gen.check(FACTS, source)
    assert not errors and gpu == gen.check(FACTS, SOURCE)[2], errors


def test_version_row_trailing_comma_and_comment():
    row = re.search(r'\[V27_2\][^\n]*\}', SOURCE)[0]
    source = SOURCE.replace(row, row[:-1] + ', /* note */ }')
    errors, own, _ = gen.check(FACTS, source)
    assert not errors and own == gen.check(FACTS, SOURCE)[1], errors


UUID = '"3FC79C19-5D8B-3EE9-80FF-0F49FC416C00"'
LEGAL_FORMS = {
    # quoted text that looks like a comment or a brace is label text, not syntax
    'line-comment-in-label': lambda t: t.replace('"g15s 27.2 a000"', '"g15s 27.2 a000 // retail"'),
    'brace-in-label': lambda t: t.replace('"g15s 27.2 a000"', '"g15s 27.2 a000 {x}"'),
    'block-comment-with-table-end': lambda t: t.replace(
        '    {T6030, V27_2, "g15s 27.2 a000"', '    /* old rows\n};\n    */\n    {T6030, V27_2, "g15s 27.2 a000"'),
}


@pytest.mark.parametrize('form', sorted(LEGAL_FORMS))
def test_label_and_comment_forms_keep_every_row(form):
    source = LEGAL_FORMS[form](SOURCE)
    assert source != SOURCE
    errors, _, gpu = gen.check(FACTS, source)
    assert not errors and gpu == gen.check(FACTS, SOURCE)[2], errors
    changed = source.replace(UUID, UUID[:-2] + '1"')
    assert gen.check(FACTS, changed)[0], f'{form}: a changed UUID passed'


def test_unterminated_row_is_reported():
    source = SOURCE.replace(UUID + '},', UUID + ',')
    assert gen.check(FACTS, source)[0], 'an unterminated row passed'


# Check 4: the DCP firmware images the display handoff pins.
DCP = {p: (ROOT / p).read_text() for p in gen.DCP_SOURCES}
VERS = gen.rows(SOURCE)[0]
T6030_27_2 = '"94D7C96F-63F6-3D8A-B208-B3D8E2D3621E"'
HANDOFF = 'src/kboot_display_handoff.c'


def dcp(facts=FACTS, **changed):
    return gen.dcp_check(facts, {**DCP, **changed}, VERS)


def test_dcp_pins_equal_facts():
    errors, pins, _ = dcp()
    assert not errors, errors
    assert pins >= 18


def test_dcp_pins_in_initializers_are_release_checked():
    sites = [s for p in gen.DCP_SOURCES for s in gen.pin_sites(DCP[p])]
    gated = [s for s in sites if s[2]]
    # every dcp_fw and t6050_images row (under #ifdef too) names its release; kboot_ext26.inc's J613 pins are code-gated
    assert len(gated) >= 13 and any(s[2] == {'V27_3B'} for s in gated), sites
    assert [s[2] for s in gen.pin_sites(DCP['src/kboot_ext26.inc']) if s[1].startswith('C042')] == [None, None]


def test_dcp_macro_pins_are_followed():
    uses = [s for s in gen.pin_sites(DCP[HANDOFF]) if s[1] == 'DDF38191-93B3-324A-BC8F-643006F5AC82']
    assert {frozenset(s[2]) for s in uses} == {frozenset({'V14_7'}), frozenset()}, uses


DCP_MUTATIONS = {
    'unknown-image': lambda t: t.replace(T6030_27_2, T6030_27_2[:-2] + '0"'),
    'wrong-release': lambda t: re.sub(
        r'\.os_fw = V27_2,(\s*\.os_fw_name = "27\.2",\s*\.uuid = ' + re.escape(T6030_27_2) + ')',
        r'.os_fw = V26_6_2,\1', t),
    'macro-changed': lambda t: t.replace('#define DCP6_UUID "DDF38191', '#define DCP6_UUID "DDF38192'),
    'positional-row-release': lambda t: t.replace('{V27_0, "64863924-', '{V27_2, "64863924-'),
    'ifdef-row-release': lambda t: t.replace('{V27_3B, "58CB3FFC-', '{V27_2, "58CB3FFC-'),
}


@pytest.mark.parametrize('name', sorted(DCP_MUTATIONS))
def test_dcp_mutation_is_caught(name):
    source = DCP_MUTATIONS[name](DCP[HANDOFF])
    assert source != DCP[HANDOFF], f'{name}: mutation did not apply'
    errors, _, _ = dcp(**{HANDOFF: source})
    assert errors, f'{name}: mutation survived'


def test_dcp_fact_mutation_is_caught():
    facts = copy.deepcopy(FACTS)
    for i in facts['dcp_images']:
        if i['build'] == '26B123' and i['image'] == 't6030dcp':
            i['uuids'] = ['00000000-0000-0000-0000-000000000000']
    assert dcp(facts)[0]


def test_dcp_notes_name_unpinned_point_release():
    notes = dcp()[2]
    assert any('26B131 t6030dcp' in n for n in notes), notes
    facts = copy.deepcopy(FACTS)
    facts['dcp_images'] = [i for i in facts['dcp_images'] if not (i['build'] == '26B131' and i['image'] == 't6030dcp')]
    assert not any('26B131 t6030dcp' in n for n in dcp(facts)[2])


# A pin is found by its context, not its syntax: a malformed value is a failure, never a dropped pin.
KBOOT = 'src/kboot.c'
EXT26 = 'src/kboot_ext26.inc'
MALFORMED = {
    'field-short': (HANDOFF, T6030_27_2, T6030_27_2[:-2] + '"'),
    'field-nonhex': (HANDOFF, T6030_27_2, '"Z' + T6030_27_2[2:]),
    'array-short': (HANDOFF, '"C51FB0C8-C45D-39B0-85BC-520E600FC950"', '"C51FB0C8-C45D-39B0-85BC-520E600FC95"'),
    'array-nonhex': (HANDOFF, '"C51FB0C8-C45D-39B0-85BC-520E600FC950"', '"C51FB0C8-C45D-39B0-85BC-520E600FC95G"'),
    'macro-short': (HANDOFF, '#define DCP6_UUID "DDF38191-93B3-324A-BC8F-643006F5AC82"',
                    '#define DCP6_UUID "DDF38191-93B3-324A-BC8F-643006F5AC8"'),
    'code-nonhex': (EXT26, 'memcmp(uuid, "C042E95C-B9D8-3F0E-94B3-582A08AA6FDD"',
                    'memcmp(uuid, "C042E95C-B9D8-3F0E-94B3-582A08AA6FDX"'),
    'code-short': (EXT26, 'loaded != sizeof("C042E95C-B9D8-3F0E-94B3-582A08AA6FDD")',
                   'loaded != sizeof("C042E95C-B9D8-3F0E-94B3-582A08AA6FD")'),
    'list-short': (KBOOT, '    {V27_2, "0C885956-0484-36CA-97D6-0255FA2D4F9E"},\n};',
                   '    {V27_2, "0C885956-0484-36CA-97D6-0255FA2D4F9"},\n};'),
}


@pytest.mark.parametrize('name', sorted(MALFORMED))
def test_malformed_pin_is_caught_not_dropped(name):
    path, old, new = MALFORMED[name]
    source = DCP[path].replace(old, new, 1)
    assert source != DCP[path], f'{name}: mutation did not apply'
    errors, pins, _ = dcp(**{path: source})
    assert pins == dcp()[1], f'{name}: the pin was dropped ({pins} pins)'
    assert any('is not a UUID' in e for e in errors), (name, errors)


def test_uuid_outside_a_pin_context_is_reported():
    source = DCP[KBOOT].replace('"native-switch-and-internal-handoff"', '"DDF38191-93B3-324A-BC8F-643006F5AC8"', 1)
    assert source != DCP[KBOOT]
    assert any('no DCP pin context' in e for e in dcp(**{KBOOT: source})[0])


def test_property_strings_are_not_pins():
    for path in gen.DCP_SOURCES:
        assert all(s[3] for s in gen.pin_sites(DCP[path])), path


# Check 5: T6050 G17S/G17D derives fw-text/fw-data from ADT without a bootloader SHA-256 allowlist.
GPU_SRC = (ROOT / gen.GPU_DIGEST_SOURCE).read_text()


def _sample_gpu_src():
    d = next(x for x in FACTS['gpu_digests'] if x['build'] == '26B123' and x['text_size'] == '0xa4000')
    fills = gen.g17_fill(int(d['primary_size'], 16), [int(g, 16) for g in d['gkts']])
    fill_str = ',\n       '.join(f'{{{hex(o)}, {hex(n) if n >= 16 else n}}}' for o, n in fills)
    sha_bytes = ', '.join(f'0x{d["sha256"][i:i+2]}' for i in range(0, 64, 2))
    return (
        "#define T6050_GPU_TEXT   0xa4000\n"
        "#define T6050_GPU_TEXT_D 0xa8000\n"
        "static const struct {\n"
        "    struct { u32 text, fill[8][2]; u8 sha[32]; char name[8], gpu; } build[1];\n"
        "} t6050_gpu = {\n"
        f"    {{{{T6050_GPU_TEXT,\n      {{{fill_str}}},\n      {{{sha_bytes}}},\n      \"{d['build']}\",\n      'S'}}}},\n"
        "};\n"
    )


SAMPLE_GPU_SRC = _sample_gpu_src()


def test_gpu_digests_absent_in_kboot_gpu():
    errors, rows = gen.gpu_digest_check(FACTS, GPU_SRC)
    assert not errors, errors
    assert rows == [], f'unexpected hardcoded GPU digest allowlist rows in kboot_gpu.c: {rows}'


def test_gpu_fill_rule_matches_every_fact():
    # the rule reproduces each image's record layout: the tunable block ends where the record block starts
    for d in FACTS['gpu_digests']:
        fill = gen.g17_fill(int(d['primary_size'], 16), [int(g, 16) for g in d['gkts']])
        assert len(fill) == 8 and all(o + n <= int(d['text_size'], 16) for o, n in fill), d


def _flip_first_sha_byte(src):
    return re.sub(r'0x([0-9a-f]{2})(, 0x[0-9a-f]{2}){31}',
                  lambda m: f"0x{(int(m.group(1), 16) ^ 1):02x}" + m.group(0)[4:], src, count=1)


GPU_MUTATIONS = {
    'digest-byte': _flip_first_sha_byte,
    'fill-range': lambda t: t.replace('{0x9d1ec, 0x740}', '{0x9d1f0, 0x740}', 1),
    'fill-size': lambda t: t.replace('{0x49ea4, 0x231}', '{0x49ea4, 0x230}', 1),
    'build-name': lambda t: t.replace('"26B123",\n      \'S\'', '"26B8125",\n      \'S\'', 1),
    'text-size': lambda t: re.sub(r'\{T6050_GPU_TEXT,(\s*\{\{0x224, 4\},\s*\{0x23c, 8\},\s*\{0x49764)',
                                  r'{T6050_GPU_TEXT_D,\1', t, count=1),
    'unparsed-row': lambda t: t.replace('"26B123",\n      \'S\'', '"26B123", \'S\', 0', 1),
    'non-word-build': lambda t: t.replace('"26B123",\n      \'S\'', '"26B123.1",\n      \'S\'', 1),
    'build-with-space': lambda t: t.replace('"26B123",\n      \'S\'', '"26B 123",\n      \'S\'', 1),
}


@pytest.mark.parametrize('name', sorted(GPU_MUTATIONS))
def test_gpu_digest_mutation_is_caught(name):
    source = GPU_MUTATIONS[name](SAMPLE_GPU_SRC)
    assert source != SAMPLE_GPU_SRC, f'{name}: mutation did not apply'
    errors, _ = gen.gpu_digest_check(FACTS, source, min_rows=1)
    assert errors, f'{name}: mutation survived'


def test_gpu_digest_fact_mutation_is_caught():
    facts = copy.deepcopy(FACTS)
    for d in facts['gpu_digests']:
        if d['build'] == '26B123' and d['text_size'] == '0xa4000':
            d['gkts'][1] = hex(int(d['gkts'][1], 16) + 4)
    assert gen.gpu_digest_check(facts, SAMPLE_GPU_SRC, min_rows=1)[0]


def test_gpu_digest_min_rows():
    rows = len(gen.gpu_digest_check(FACTS, SAMPLE_GPU_SRC, min_rows=1)[1])
    assert not gen.gpu_digest_check(FACTS, SAMPLE_GPU_SRC, rows)[0]
    assert gen.gpu_digest_check(FACTS, SAMPLE_GPU_SRC, rows + 1)[0], 'a table below the floor passed'
    errors, got = gen.gpu_digest_check(FACTS, GPU_SRC, min_rows=1)
    assert not got and any('parsed build rows' in e for e in errors), errors


def test_cli_min_gpu_rows():
    import subprocess, sys
    r = subprocess.run([sys.executable, str(ROOT / 'tools/fwabi/aura_fw_gen.py'), '--min-gpu-rows', '999'],
                       capture_output=True, text=True)
    assert r.returncode == 1 and 'parsed build rows' in r.stdout, r.stdout + r.stderr
