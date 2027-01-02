# SPDX-License-Identifier: MIT
"""Synthetic ADTs carrying root aurora,synthetic must be refused at startup and chainload."""

from pathlib import Path
import subprocess

from adt_host import adt_blob, adt_library

ROOT = Path(__file__).resolve().parents[2]


def test_adt_is_synthetic_against_production_parser(tmp_path):
    """Link src/adt.h's adt_is_synthetic() with rust/src/adt.rs and check real binary ADTs."""
    lib = adt_library(tmp_path)

    normal = adt_blob({
        "name": "device-tree",
        "children": [{"name": "chosen", "props": {"chip-id": b"\x12\x81\x00\x00"}}],
    })
    root_string = adt_blob({
        "name": "device-tree",
        "props": {"aurora,synthetic": b"for checks only, never for a real Mac\0"},
        "children": [{"name": "chosen", "props": {}}],
    })
    root_empty = adt_blob({
        "name": "device-tree",
        "props": {"aurora,synthetic": b""},
    })
    child_only = adt_blob({
        "name": "device-tree",
        "children": [{"name": "chosen", "props": {"aurora,synthetic": b"decoy\0"}}],
    })

    blobs = {
        "normal": (normal, False),
        "root_string": (root_string, True),
        "root_empty": (root_empty, True),
        "child_only": (child_only, False),
    }
    for name, (data, _) in blobs.items():
        (tmp_path / f"{name}.bin").write_bytes(data)

    harness = tmp_path / "harness.c"
    harness.write_text(r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "adt.h"

void *adt;
static u32 cur_size;

u32 adt_get_size(void)
{
    return cur_size;
}

static void load_blob(const char *path, bool want)
{
    FILE *f = fopen(path, "rb");
    assert(f && !fseek(f, 0, SEEK_END));
    long sz = ftell(f);
    assert(sz > 0);
    rewind(f);
    u8 *buf = malloc((size_t)sz);
    assert(buf && fread(buf, 1, (size_t)sz, f) == (size_t)sz);
    fclose(f);

    adt = buf;
    cur_size = (u32)sz;
    /* Invalidate any cached ADT index across blobs by signalling a write. */
    adt_proxy_memwrite_end();
    assert(adt_is_synthetic(adt) == want);
    free(buf);
    adt = NULL;
    cur_size = 0;
}

int main(int argc, char **argv)
{
    assert(argc == 5);
    load_blob(argv[1], false);
    load_blob(argv[2], true);
    load_blob(argv[3], true);
    load_blob(argv[4], false);
    return 0;
}
''')
    exe = tmp_path / "test_synth"
    subprocess.run(
        [
            "cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
            f"-I{ROOT / 'src'}", str(harness), str(lib),
            "-lpthread", "-ldl", "-lm", "-o", str(exe),
        ],
        check=True,
    )
    subprocess.run(
        [
            str(exe),
            str(tmp_path / "normal.bin"),
            str(tmp_path / "root_string.bin"),
            str(tmp_path / "root_empty.bin"),
            str(tmp_path / "child_only.bin"),
        ],
        check=True,
    )


def test_startup_refuses_synthetic_adt_before_hardware_init():
    src = (ROOT / "src/startup.c").read_text()
    start_c = src[src.index("void _start_c("):src.index("/* Secondary SMP core boot */")]
    refuse_pos = start_c.index("adt_is_synthetic(adt)")
    assert refuse_pos > start_c.index("dockchannel_uart_init()")
    assert refuse_pos < start_c.index("get_device_info()")
    assert refuse_pos < start_c.index("init_cpu()")
    assert refuse_pos < start_c.index("aura_main()")
    assert 'sysop("wfe")' in start_c[refuse_pos:start_c.index("get_device_info()")]
