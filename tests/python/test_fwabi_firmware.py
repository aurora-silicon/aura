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


def test_emit_reproduces_rows():
    norm = lambda s: re.sub(r'\s+', '', s)
    rows = {norm(m[0]) for m in re.finditer(r'\[V\w+\]\s*=\s*\{V\w+,[^\n]*\},', SOURCE)}
    emitted = [norm(line) for line in gen.emit(FACTS, SOURCE).splitlines()]
    known = {r for r, _ in gen.KNOWN_DIFFERENCES.items()}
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
