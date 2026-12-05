# SPDX-License-Identifier: MIT
"""T6050 left-back port (ATC0) table export policy in t6050_setup_atc().

Failure model recorded before the change in src/kboot_atc.c:
- Port 0 carries the debug link. Its PHY tables are exported only when the device tree enables
  that PHY and the boot is not a debug boot (aura-debug, aura-console, or a debugusb host on the
  DockChannel console in DEBUGUSB_PROXY builds).
- On a debug boot an enabled port-0 PHY must end up with none of the 14 tables, including
  tables the input device tree already carried, so the OS PHY driver cannot bind it.
- A disabled port-0 PHY (J714s, handed over by its own group) is never touched: no export, and
  whatever it carries stays.
- Ports 1..5 export as before on any boot; properties outside the 14 tables are never removed.
The export itself is stubbed (it is covered by hardware rows); no ADT or MMIO is used.
"""

from pathlib import Path
import subprocess

import pytest
from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
LIBFDT = ["fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_sw.c", "fdt_wip.c", "fdt_empty_tree.c",
          "fdt_strerror.c"]


def _slices():
    src = (REPO / "src/kboot_atc.c").read_text()
    table = src[src.index("struct t6050_atc_tunable {"):src.index("static T6050_ATC int t6050_export_atc(")]
    table = "\n".join(l for l in table.splitlines() if not l.startswith("#define T6050_ATC"))
    start = src.index("static T6050_ATC_INIT void t6050_clear_atc(")
    end = src.index("\n}\n", src.index("void t6050_setup_atc(void *dt)")) + 3
    return table, src[start:end]


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <libfdt.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define T6050_ATC
#define T6050_ATC_INIT
static bool debug, console, host_seen;
static bool aura_debug_enabled(void) { return debug; }
static bool aura_console_enabled(void) { return console; }
static bool dockchannel_uart_host_seen(void) { return host_seen; }
static int exported[6];
TABLE
/* Stub: the real export validates the ADT and appends every list; here it appends one cell each. */
static int t6050_export_atc(void *dt, int node, u32 port, bool dp)
{
    (void)dp;
    exported[port]++;
    for (size_t i = 0; i < ARRAY_SIZE(t6050_atc_tunables); i++)
        assert(!fdt_appendprop_u32(dt, node, t6050_atc_tunables[i].fdt_name, 0x60500000 + port));
    return 0;
}
FUNCS
static int add_phy(void *dt, const char *name, u32 port, const char *status, bool tables)
{
    int node = fdt_add_subnode(dt, 0, name);
    assert(node >= 0);
    assert(!fdt_setprop_string(dt, node, "compatible", "apple,t6050-combo-phy"));
    assert(!fdt_setprop_u32(dt, node, "apple,port-index", port));
    /* Every port here is one the tree hands to the OS */
    assert(!fdt_setprop_empty(dt, node, "apple,guest-port-reserved"));
    if (status)
        assert(!fdt_setprop_string(dt, node, "status", status));
    /* A static property outside the 14 tables, as the RX_TOP CIO lists */
    assert(!fdt_setprop_u32(dt, node, "apple,tunable-lane0-rx-top-cio", 0x35c));
    if (tables)
        for (size_t i = 0; i < ARRAY_SIZE(t6050_atc_tunables); i++)
            assert(!fdt_setprop_u32(dt, node, t6050_atc_tunables[i].fdt_name, 0xdead));
    return node;
}
/* 1: all 14 tables from the export stub for this port, 0: none, 2: the input's 0xdead tables */
static void expect(void *dt, const char *path, int state, u32 port)
{
    int node = fdt_path_offset(dt, path);
    assert(node >= 0);
    assert(fdt_getprop(dt, node, "apple,tunable-lane0-rx-top-cio", NULL));
    for (size_t i = 0; i < ARRAY_SIZE(t6050_atc_tunables); i++) {
        int len;
        const fdt32_t *v = fdt_getprop(dt, node, t6050_atc_tunables[i].fdt_name, &len);
        if (!state) {
            assert(!v);
            continue;
        }
        assert(v && len == 4);
        assert(fdt32_to_cpu(*v) == (state == 1 ? 0x60500000 + port : 0xdead));
    }
}
static void run(bool d, bool c, bool h, const char *atc0_status, bool prepopulated)
{
    static char dt[16384];
    debug = d;
    console = c;
    host_seen = h;
    memset(exported, 0, sizeof(exported));
    assert(!fdt_create_empty_tree(dt, sizeof(dt)));
    add_phy(dt, "phy0", 0, atc0_status, prepopulated);
    add_phy(dt, "phy1", 1, "okay", prepopulated);
    add_phy(dt, "phy2", 2, NULL, false);
    t6050_setup_atc(dt);
    bool enabled = !atc0_status || !strcmp(atc0_status, "okay");
#ifdef DEBUGUSB_PROXY
    bool debug_boot = d || c || h;
#else
    bool debug_boot = d || c;
#endif
    if (!enabled) {
        assert(!exported[0]);
        expect(dt, "/phy0", prepopulated ? 2 : 0, 0);
    } else if (debug_boot) {
        assert(!exported[0]);
        expect(dt, "/phy0", 0, 0);
    } else {
        assert(exported[0] == 1);
        expect(dt, "/phy0", 1, 0);
    }
    assert(exported[1] == 1 && exported[2] == 1);
    expect(dt, "/phy1", 1, 1);
    expect(dt, "/phy2", 1, 2);
}
int main(void)
{
    const char *statuses[] = {NULL, "okay", "disabled"};
    for (int bits = 0; bits < 8; bits++)
        for (size_t s = 0; s < ARRAY_SIZE(statuses); s++)
            for (int pre = 0; pre < 2; pre++)
                run(bits & 1, bits & 2, bits & 4, statuses[s], pre);
    return 0;
}
'''


@pytest.mark.parametrize("proxy", [False, True], ids=["release", "debugusb-proxy"])
def test_t6050_atc0_debug_policy(tmp_path, proxy):
    table, funcs = _slices()
    cfile = tmp_path / "t6050_atc0.c"
    binary = tmp_path / "t6050_atc0"
    cfile.write_text(HARNESS.replace("TABLE", table).replace("FUNCS", funcs))
    libfdt = REPO / "src/libfdt"
    cmd = [*host_cc(), "-D_GNU_SOURCE", "-Wall", "-Werror", "-Wno-unused-function", "-I", str(libfdt)]
    if proxy:
        cmd.append("-DDEBUGUSB_PROXY")
    subprocess.run([*cmd, str(cfile), *[str(libfdt / n) for n in LIBFDT], "-o", str(binary)],
                   check=True)
    subprocess.run([str(binary)], check=True, capture_output=True)
