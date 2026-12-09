#!/usr/bin/env python3
"""Copy src/hv/windows/hv_shadow_s2.{c,h} for a host build: every inline `tlbi` becomes a call to
host_tlbi(op, operand) so the test's TLB model sees each hardware invalidation. Nothing else in the
production source changes; any other inline asm left over is an error."""
import pathlib, re, sys

root = pathlib.Path(__file__).resolve().parents[2]
out = pathlib.Path(sys.argv[1])
src = (root / 'src/hv/windows/hv_shadow_s2.c').read_text()
src = re.sub(r'__asm__ volatile\("tlbi (\w+)"\s*:::\s*"memory"\)', r'host_tlbi("\1", 0)', src)
src = re.sub(r'__asm__ volatile\("tlbi (\w+), %0"\s*::\s*"r"\((.*?)\)\s*:\s*"memory"\)',
             r'host_tlbi("\1", (\2))', src)
if '__asm__' in src:
    sys.exit('transform.py: unhandled inline asm left in hv_shadow_s2.c')
(out / 'hv_shadow_s2.c').write_text(src)
(out / 'hv_shadow_s2.h').write_text((root / 'src/hv/windows/hv_shadow_s2.h').read_text())
