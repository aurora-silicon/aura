# SPDX-License-Identifier: MIT
"""T8152 publishes SIO as every other chip does: dt_setup_sio() on both boot paths, before /memory."""

from pathlib import Path


def extract(source, start, end):
    first = source.index(start)
    return source[first:source.index(end, first)]


def test_t8152_sio_call_site():
    source = (Path(__file__).resolve().parents[2] / "src/kboot.c").read_text()
    body = extract(source, "static int dt_prepare_t8152(void)\n{", "\n}\n")
    minimal = extract(body, 'if (fdt_getprop(dt, 0, "aurora,minimal-boot", NULL)) {', "\n    }\n")
    # Outside the minimal-boot branch, so both boot paths take it, before /memory is written
    # (sio_setup_fwdata allocates table pages via top_of_memory_alloc).
    assert "dt_setup_sio" not in minimal
    assert body.count("dt_setup_sio()") == 1
    assert body.index("if (dt_setup_sio())") < body.index("if (dt_set_memory())")
