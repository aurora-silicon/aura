# SPDX-License-Identifier: MIT
"""A build switch reaches every object, also after a build of another kind in the same tree.

src/hv and src/hv/windows have sources of the same name. When they shared a dependency file, a
build without Windows took away what was known about the Windows objects, and the next Windows
build linked them as they were, with the switches of the build before.
"""
from pathlib import Path
import shutil
import subprocess

REPO = Path(__file__).resolve().parents[2]
MAKE = shutil.which("gmake") or "make"
DOUBLED = sorted(path.name[:-2] for path in (REPO / "src/hv/windows").glob("*.c")
                 if (REPO / "src/hv" / path.name).exists())

# Writes the object and its dependencies, as -MMD does, and leaves the switches in the object.
COMPILER = """#!/bin/sh
while [ $# -gt 0 ]; do
    case "$1" in
        -MF) deps=$2; shift ;;
        -MQ) target=$2; shift ;;
        -o) object=$2; shift ;;
    esac
    shift
done
[ -n "$deps" ] || exit 0
cp build/build_cfg.h "$object"
echo "$target: src/../build/build_cfg.h" > "$deps"
"""


def test_a_switch_reaches_the_objects_after_a_build_of_the_other_kind(tmp_path):
    for name in ("Makefile", "version.sh", "config.h"):
        shutil.copy2(REPO / name, tmp_path / name)
    # A copy, not a link: the Makefile also reaches build/ as src/../build.
    shutil.copytree(REPO / "src", tmp_path / "src")
    for name in ("rust", "data", "font", "tools"):
        (tmp_path / name).symlink_to(REPO / name)
    compiler = tmp_path / "compiler"
    compiler.write_text(COMPILER)
    compiler.chmod(0o755)

    def make(folder, *switches):
        objects = [f"build/{folder}/{name}.o" for name in DOUBLED]
        subprocess.run([MAKE, "-s", f"CC={compiler}", *switches, *objects], cwd=tmp_path,
                       check=True, stdout=subprocess.DEVNULL)
        return [(tmp_path / path).read_text() for path in objects]

    assert DOUBLED
    assert all("WINDOWS_TOUCHID" in text
               for text in make("hv/windows", "WINDOWS=1", "WINDOWS_TOUCHID=1"))
    assert not any("AURA_WINDOWS" in text for text in make("hv"))
    assert not any("WINDOWS_TOUCHID" in text
                   for text in make("hv/windows", "WINDOWS=1", "WINDOWS_TOUCHID=0"))
