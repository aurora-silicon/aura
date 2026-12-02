# SPDX-License-Identifier: GPL-2.0-only
"""T8152 publishes the SEP as every other chip does: dt_set_sep() on both boot paths, fatal on a refusal."""

from pathlib import Path


def extract(source, start, end):
    first = source.index(start)
    return source[first:source.index(end, first)]


def test_t8152_sep_call_site():
    source = (Path(__file__).resolve().parents[2] / "src/kboot.c").read_text()
    body = extract(source, "static int dt_prepare_t8152(void)\n{", "\n}\n")
    minimal = extract(body, 'if (fdt_getprop(dt, 0, "aurora,minimal-boot", NULL)) {', "\n    }\n")
    # Outside the minimal-boot branch, so both boot paths take it, before /memory is written.
    assert "dt_set_sep" not in minimal
    assert body.count("dt_set_sep()") == 1
    assert body.index("dt_set_sep()") < body.index("dt_set_memory()")


def test_t8152_sep_failure_is_fatal():
    source = (Path(__file__).resolve().parents[2] / "src/kboot.c").read_text()
    body = extract(source, "static int dt_prepare_t8152(void)\n{", "\n}\n")
    # A refusal once the alias resolves stops the boot, as on every other path: the SEP node must
    # never stay enabled without its no-map sep-firmware reservation.
    assert "    if (dt_set_sep())\n        return -1;\n" in body
    # No T8152 wrapper that logs and goes on.
    assert "dt_set_sep_t8152" not in source
    # Every caller of dt_set_sep() treats a refusal as fatal.
    calls = source.count("dt_set_sep()")
    fatal = source.count("if (dt_set_sep())\n        return -1;") + source.count(
        "if (dt_set_sep())\n            return -1;")
    assert calls == fatal >= 2
