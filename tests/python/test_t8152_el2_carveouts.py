# SPDX-License-Identifier: GPL-2.0-only
"""EL2 carve-out unmap check for T8152 (src/mcc.c and src/memory.c).

Upstream's mcc_unmap_adt_carveouts() (src/mcc.c) takes region-id-4 and region-id-2 out of
the EL2 map on every chip without a usable MCC TZ layout, T8152 included, so memory.c keeps
no second T8152-only unmap.
"""

from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]


def test_c6_upstream_unmaps_region_2_and_4_and_memory_c_has_no_second_unmap():
    mcc = (REPO / "src/mcc.c").read_text()
    names = mcc[mcc.index("mcc_adt_carveout_names[]"):]
    names = names[:names.index("};")]
    assert re.findall(r'"(region-id-\d+)"', names) == ["region-id-4", "region-id-2"]
    assert "return mcc_unmap_adt_carveouts();" in mcc
    memory = (REPO / "src/memory.c").read_text()
    body = memory[memory.index("static void mmu_add_default_mappings(void)"):]
    body = body[:body.index("\n}\n")]
    assert "mcc_unmap_carveouts()" in body
    assert "mmu_unmap_t8152" not in memory
