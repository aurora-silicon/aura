#!/usr/bin/env python3
"""Mutation check for host.c: each mutant of the WINDOWS_NV2_FAST_TLBI path (applied to the
test's copy of hv_shadow_s2.c, never to src/) must make the differential test fail.
   python3 -I tests/windows_shadow_s2/mutants.py <out-dir> [steps]"""
import pathlib, subprocess, sys
here = pathlib.Path(__file__).resolve().parent
out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); steps = sys.argv[2] if len(sys.argv) > 2 else '60000'
ALL = ['-DWINDOWS_NV2_FAST_TLBI']
MUTANTS = [
    ('F1 no leaf widening', 'u64 sz = 1ULL << shadow_pte_leaf_log2(pte);', 'u64 sz = 4096;'),
    ('F2 skip far slots', 'if (!in && mx <= 21) {', 'if (!in) {'),
    ('F3 range end short', 'return lb < end && lb + sz > start;', 'return lb + 4096 < end && lb + sz > start;'),
    ('F5 no hw ipas2', 'host_tlbi("ipas2e1is", (pl.ipas[j] >> 12));', ';'),
    ('leaf code too small', 'if (shadow_leaf_log2_tbl[c] >= lg)', 'if (shadow_leaf_log2_tbl[c] + 9 >= lg)'),
    ('F4 decode scale', '(5 * scale + 1)', '(2 * scale + 1)'),
    ('F4 decode OS range', 'range = (op2 == 2 || op2 == 3 || op2 == 6 || op2 == 7);', 'range = (op2 == 2 || op2 == 6);'),
]
subprocess.run([sys.executable, '-I', str(here / 'transform.py'), str(out)], check=True)
base_c = (out / 'hv_shadow_s2.c').read_text(); base_h = (out / 'hv_shadow_s2.h').read_text()
for f in (here / 'shim').glob('*.h'):
    (out / f.name).write_text(f.read_text())
(out / 'host.c').write_text((here / 'host.c').read_text())
bad = 0
for name, a, b in MUTANTS:
    c, h = base_c, base_h
    if c.count(a) == 1: c = c.replace(a, b)
    elif h.count(a) == 1: h = h.replace(a, b)
    else: print('STALE mutant (pattern not found once):', name); bad += 1; continue
    (out / 'hv_shadow_s2.c').write_text(c); (out / 'hv_shadow_s2.h').write_text(h)
    exe = out / 'mut'
    subprocess.run(['cc', '-std=gnu11', '-O1', '-w', '-iquote', str(out), *ALL, '-o', str(exe), str(out / 'host.c')], check=True)
    r = subprocess.run([str(exe), steps, '3'], capture_output=True, text=True)
    if r.returncode == 0: print('SURVIVED', name); bad += 1
    else: print('killed  ', name, '|', (r.stderr.strip().splitlines() or ['?'])[0][:110])
(out / 'hv_shadow_s2.c').write_text(base_c); (out / 'hv_shadow_s2.h').write_text(base_h)
print('RESULT', 'ok' if not bad else f'{bad} mutant(s) survived')
sys.exit(1 if bad else 0)
