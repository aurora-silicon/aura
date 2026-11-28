# SPDX-License-Identifier: MIT
"""The T8132 internal DCP firmware-ready marker, with production kboot code.

dt_mark_m4_dcp_ready() runs once the internal DCP's firmware memory is reserved. It marks the
dcp node apple,t8132-dcp-firmware-ready = <1> so the kernel can key the display DART adoption on
the handoff instead of on a firmware version. Firmware 27 is marked only when the inherited
display maps and apple,clock-ids both went out. A stale mark is always withdrawn first, and a
failure leaves the gate closed without failing the handoff.
"""

import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_t8132_dcp_firmware_ready(tmp_path):
    kboot = (ROOT / "src/kboot.c").read_text()
    define = re.search(r'#define T8132_DCP_READY\s+"[^"]+"\n', kboot).group(0)
    start = kboot.index("static void dt_mark_m4_dcp_ready(bool maps)\n{")
    helper = kboot[start:kboot.index("\n}", start) + 2] + "\n"

    source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "libfdt.h"
typedef uint32_t u32;
enum fw_version { V13_5, V26_6_2, V27_0, V27_2 };
static struct { enum fw_version version; } os_firmware;
static unsigned char blob[8192];
static void *dt = blob;
''' + define + helper + r'''
static int dcp(void) { return fdt_path_offset(dt, "dcp"); }
static int ready(void)
{
    int len = 0;
    const fdt32_t *v = fdt_getprop(dt, dcp(), T8132_DCP_READY, &len);
    if (!v)
        return -1;
    assert(len == 4);
    return fdt32_to_cpu(*v);
}
static void tree(bool clocks, bool stale)
{
    assert(!fdt_create_empty_tree(blob, sizeof(blob)));
    int aliases = fdt_add_subnode(dt, 0, "aliases");
    int soc = fdt_add_subnode(dt, 0, "soc");
    int node = fdt_add_subnode(dt, soc, "dcp@30a000000");
    assert(aliases >= 0 && soc >= 0 && node >= 0);
    assert(!fdt_setprop_string(dt, node, "compatible", "apple,t8132-dcp"));
    if (clocks)
        assert(!fdt_setprop_empty(dt, fdt_path_offset(dt, "/soc/dcp@30a000000"), "apple,clock-ids"));
    if (stale)
        assert(!fdt_setprop_u32(dt, fdt_path_offset(dt, "/soc/dcp@30a000000"), T8132_DCP_READY, 1));
    assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), "dcp", "/soc/dcp@30a000000"));
    assert(dcp() >= 0);
}
int main(void)
{
    /* 26.x: the reserved firmware memory is the whole handoff. */
    os_firmware.version = V26_6_2;
    tree(false, false); dt_mark_m4_dcp_ready(false); assert(ready() == 1);
    tree(false, true);  dt_mark_m4_dcp_ready(false); assert(ready() == 1);
    /* 27: maps and clocks both, or no mark; a stale mark is withdrawn. */
    os_firmware.version = V27_2;
    tree(true, false);  dt_mark_m4_dcp_ready(true);  assert(ready() == 1);
    tree(true, true);   dt_mark_m4_dcp_ready(false); assert(ready() == -1);
    tree(false, true);  dt_mark_m4_dcp_ready(true);  assert(ready() == -1);
    tree(false, false); dt_mark_m4_dcp_ready(false); assert(ready() == -1);
    os_firmware.version = V27_0;
    tree(true, true);   dt_mark_m4_dcp_ready(true);  assert(ready() == 1);
    /* No dcp node: nothing written, nothing fails. */
    assert(!fdt_create_empty_tree(blob, sizeof(blob)));
    dt_mark_m4_dcp_ready(true);
    puts("PASS");
    return 0;
}
'''
    src = tmp_path / "ready.c"
    src.write_text(source)
    lib = ROOT / "src/libfdt"
    fdt = [lib / f for f in ("fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_sw.c", "fdt_wip.c",
                             "fdt_empty_tree.c", "fdt_strerror.c")]
    binary = tmp_path / "ready"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", "-I", str(ROOT / "src/libfdt"),
                    str(src), *map(str, fdt), "-o", str(binary)], check=True)
    out = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout
    assert out.splitlines()[-1] == "PASS"
    assert out.count("marked ready for display DART adoption") == 4
    assert out.count("not marked ready") == 3
    assert out.splitlines()[-2].startswith("FDT: cannot clear the M4 DCP firmware marker")
