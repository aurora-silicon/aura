# SPDX-License-Identifier: MIT
"""The SMP_SHARED state is .bss: no initializer in smp.c, and both linker scripts place it there."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_smp_shared_has_no_initializer():
    # A static initializer would not survive: _start_c clears .bss, and a non-zero one would make
    # the compiler emit .bss.smp_shared with file contents. smp_shared_init() sets them instead.
    src = (ROOT / "src/smp.c").read_text()
    assert 'section(".bss.smp_shared")' in src
    decls = re.findall(r"^[A-Za-z_][^\n]*\bSMP_SHARED\b[^;]*;", src, re.M)
    assert len(decls) >= 10
    for decl in decls:
        assert "=" not in decl, decl


def test_smp_shared_init_values():
    body = (ROOT / "src/smp.c").read_text().split("void smp_shared_init(void)\n{", 1)[1]
    body = body.split("\n}\n", 1)[0]
    assert "boot_cpu_idx = -1;" in body
    assert "spin_table = spin_table_image;" in body
    assert "smp_reset_stacks[i].mpidr = ~0ULL;" in body
    start = (ROOT / "src/startup.c").read_text()
    assert re.search(r"memset64\(_bss_start, 0, _bss_end - _bss_start\);\n\s*smp_shared_init\(\);",
                     start)


def test_secondary_stacks_are_not_cleared():
    # _start_c clears [_bss_start, _bss_end) with the caches off; the stacks need no clearing.
    # The first pattern that matches takes a section, so theirs must come before .bss.*.
    src = (ROOT / "src/smp.c").read_text()
    assert src.count("[SECONDARY_STACK_SIZE] STACK_BSS ALIGNED(0x4000);") == 2
    for name in ("aura-raw.ld", "aura.ld"):
        ld = (ROOT / name).read_text()
        bss = ld.split(".bss : ALIGN(", 1)[1]
        assert (bss.index("*(.bss.secondary_stacks)") < bss.index("_bss_start = .;")
                < bss.index("*(.bss.*)")), name


def test_linker_scripts_place_smp_shared_in_bss():
    for name in ("aura-raw.ld", "aura.ld"):
        ld = (ROOT / name).read_text()
        assert ".data.smp_shared" not in ld, name
        bss = ld.split(".bss : ALIGN(", 1)[1].split("}", 1)[0]
        assert re.search(r"_bss_start = \.;.*_smp_shared_start = \.;\s*\*\(\.bss\.smp_shared\)\s*"
                         r"\. = ALIGN\([^)]*\);\s*_smp_shared_end = \.;", bss, re.S), name
