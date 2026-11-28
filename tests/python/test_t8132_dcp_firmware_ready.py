# SPDX-License-Identifier: MIT
"""The T8132 internal DCP firmware-ready marker, with production kboot code.

dt_set_m4_dcp_handoff() withdraws apple,t8132-dcp-firmware-ready before any early exit
(dt_clear_m4_dcp_ready()) and sets it again only at the end (dt_mark_m4_dcp_ready()). Firmware 27
is marked only when THIS pass published apple,clock-ids with the inherited display maps
(dt_publish_m4_dcp_fw27_clocks()): a clock property the tree already carried, empty or not, or a
failed publication leaves the gate closed. dt_set_dcp_fw27_clocks() is stubbed here with its
real contract: 0 without writing when the node already has apple,clock-ids or on firmware < 27.
"""

import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def function(source, signature):
    start = source.index(signature + "\n{")
    return source[start:source.index("\n}", start) + 2] + "\n"


def test_clear_runs_before_every_early_exit():
    kboot = (ROOT / "src/kboot.c").read_text()
    body = function(kboot, "static int dt_set_m4_dcp_handoff(void)")
    clear = body.index("dt_clear_m4_dcp_ready();")
    bails = [m.start() for m in re.finditer(r"\bbail\(|\breturn ret;", body)]
    # Only the unsupported-target bail (not a T8132 dcp: the marker is not ours) comes first.
    assert [b for b in bails if b < clear] == [body.index('bail("FDT: unsupported native DCP')]
    assert body.index("dt_mark_m4_dcp_ready(dt_publish_m4_dcp_fw27_clocks(maps));") > bails[-1]


def test_t8132_dcp_firmware_ready(tmp_path):
    kboot = (ROOT / "src/kboot.c").read_text()
    define = re.search(r'#define T8132_DCP_READY\s+"[^"]+"\n', kboot).group(0)
    production = "".join(function(kboot, sig) for sig in (
        "static void dt_clear_m4_dcp_ready(void)",
        "static bool dt_publish_m4_dcp_fw27_clocks(bool maps)",
        "static void dt_mark_m4_dcp_ready(bool fw27_clocks)"))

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
static int stub_ret; /* what the publication returns */
#define P "/soc/dcp@30a000000"
static int dt_set_dcp_fw27_clocks(const char *alias, const char *adt_engine)
{
    int node = fdt_path_offset(dt, P);
    assert(!strcmp(alias, "dcp") && !strcmp(adt_engine, "/arm-io/disp0") && node >= 0);
    if (stub_ret)
        return stub_ret;
    if (os_firmware.version < V27_0 || fdt_getprop(dt, node, "apple,clock-ids", NULL))
        return 0; /* the real function's early returns: nothing written */
    u32 ids[2] = {cpu_to_fdt32(0x16c), cpu_to_fdt32(0x1af)};
    return fdt_setprop(dt, node, "apple,clock-ids", ids, sizeof(ids));
}
''' + define + production + r'''
static int ready(void)
{
    int len = 0;
    const fdt32_t *v = fdt_getprop(dt, fdt_path_offset(dt, P), T8132_DCP_READY, &len);
    if (!v)
        return -1;
    assert(len == 4);
    return fdt32_to_cpu(*v);
}
/* clocks: 0 none, 1 stale pair, 2 stale empty. */
static void tree(int clocks, bool stale_ready)
{
    assert(!fdt_create_empty_tree(blob, sizeof(blob)));
    assert(fdt_add_subnode(dt, 0, "aliases") >= 0);
    int soc = fdt_add_subnode(dt, 0, "soc");
    assert(soc >= 0 && fdt_add_subnode(dt, soc, "dcp@30a000000") >= 0);
    int node = fdt_path_offset(dt, P);
    u32 ids[2] = {cpu_to_fdt32(1), cpu_to_fdt32(2)};
    if (clocks == 1)
        assert(!fdt_setprop(dt, node, "apple,clock-ids", ids, sizeof(ids)));
    if (clocks == 2)
        assert(!fdt_setprop_empty(dt, fdt_path_offset(dt, P), "apple,clock-ids"));
    if (stale_ready)
        assert(!fdt_setprop_u32(dt, fdt_path_offset(dt, P), T8132_DCP_READY, 1));
    assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), "dcp", P));
}
/* The handoff's marker sequence: clear first, then (unless it exits early) publish and mark. */
static int run(enum fw_version v, int clocks, bool stale_ready, bool maps, int ret, bool early_exit)
{
    os_firmware.version = v;
    stub_ret = ret;
    tree(clocks, stale_ready);
    dt_clear_m4_dcp_ready();
    if (!early_exit)
        dt_mark_m4_dcp_ready(dt_publish_m4_dcp_fw27_clocks(maps));
    return ready();
}
int main(void)
{
    /* Firmware 27: this pass publishes the clocks with the maps -> marked. */
    assert(run(V27_2, 0, false, true, 0, false) == 1);
    assert(run(V27_2, 0, true, true, 0, false) == 1);
    assert(run(V27_0, 0, true, true, 0, false) == 1);
    /* Stale clock property (pair or empty) satisfies nothing, with or without a stale marker. */
    assert(run(V27_2, 1, true, true, 0, false) == -1);
    assert(run(V27_2, 2, true, true, 0, false) == -1);
    assert(run(V27_2, 2, false, true, 0, false) == -1);
    /* Failed publication with stale clocks and a stale marker. */
    assert(run(V27_2, 1, true, true, -1, false) == -1);
    assert(run(V27_2, 0, true, true, -1, false) == -1);
    /* No inherited maps: no clocks published, no mark. */
    assert(run(V27_2, 0, true, false, 0, false) == -1);
    /* Firmware 26.x: the reserved firmware memory is the whole handoff. */
    assert(run(V26_6_2, 0, false, false, 0, false) == 1);
    assert(run(V26_6_2, 1, true, true, 0, false) == 1);
    /* An early exit after the clear leaves no marker, whatever was there. */
    assert(run(V26_6_2, 0, true, false, 0, true) == -1);
    assert(run(V27_2, 1, true, true, 0, true) == -1);
    /* No dcp node: nothing written, nothing fails. */
    assert(!fdt_create_empty_tree(blob, sizeof(blob)));
    dt_clear_m4_dcp_ready();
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
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                    "-I", str(lib), str(src), *map(str, fdt), "-o", str(binary)], check=True)
    out = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout
    assert out.splitlines()[-1] == "PASS"
    assert out.count("marked ready for display DART adoption") == 5
    assert out.count("not marked ready") == 6
    assert out.count("M4 DCP firmware clocks not published") == 2
