# SPDX-License-Identifier: GPL-2.0-only
"""Binary ADTs and the production ADT parser for host tests of C code that reads the ADT.

adt_blob() encodes a tree of {"name": str, "props": {name: bytes}, "children": [...]} as Apple's
device tree; adt_library() builds rust/src/adt.rs, aura's own parser, as a host static library
whose C API (adt.h) the code under test links against. The test program defines `void *adt`
and `u32 adt_get_size(void)`, as aura does.
"""

from pathlib import Path
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[2]


def u32(*values):
    return b"".join(struct.pack("<I", v) for v in values)


def strs(*values):
    return b"".join(v.encode() + b"\0" for v in values)


def adt_blob(node):
    props = {"name": node["name"].encode() + b"\0", **node.get("props", {})}
    kids = node.get("children", [])
    out = struct.pack("<II", len(props), len(kids))
    for name, value in props.items():
        out += name.encode().ljust(32, b"\0") + struct.pack("<I", len(value))
        out += value + b"\0" * (-len(value) % 4)
    for kid in kids:
        out += adt_blob(kid)
    return out


def adt_library(tmp_path):
    src = tmp_path / "adt.rs"
    src.write_text("#![allow(non_camel_case_types, dead_code)]\n"
                   "type c_size_t = usize;\n"
                   f'#[path = "{ROOT / "rust/src/adt.rs"}"]\n'
                   "pub mod parser;\n")
    lib = tmp_path / "libadt.a"
    subprocess.run(["rustc", "--edition=2021", "--crate-type=staticlib", "-O", str(src),
                    "-o", str(lib)], check=True)
    return lib
