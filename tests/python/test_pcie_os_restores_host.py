# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Whether the OS brings a PCIe host back from a system sleep itself, read from its tree.

aura replays its boot-time PCIe bring-up on an S2R wake only for a host that is its alone
(pcie_needs_sleep_reinit()). Linux's T6030 sleep controller names the general-purpose host it
parks and restores across a sleep in apple,pcie-host. On J516s, aura's replay ahead of that
restore cold-booted the Mac on every deep wake.
pcie_os_restores_host_fdt() is the tree's side of that decision.

How it could go wrong, each checked below:
- it claims a host on a tree where nothing names one (J313): J313's wake loses its PCIe;
- it counts a claim from a disabled node: no OS driver restores the host, and the wake loses it;
- it counts a claim on another host (a second complex, another phandle);
- it matches the ADT controller to the wrong DT host: the host is found by its "rc" window, which
  has to be the ADT's reg[1], as pcie_apcie_tables_fdt() finds it;
- it takes a malformed claim (not one phandle cell), or one on a host with no phandle;
- it answers yes for an ADT controller that isn't there.
"""

from pathlib import Path
import subprocess


def test_os_restores_host(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    text = (repo / "src/pcie_fdt.c").read_text()
    production = "\n".join(line for line in text.splitlines() if not line.startswith("#include"))
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int smc_dev_t;
#define BIT(n) (1U << (n))
#define PACKED __attribute__((packed))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
/* J516s's ADT: /arm-io/apcie, whose reg[1] is the RC window at 0x591000000. */
static void *adt;
static int adt_apcie = 1;
static u64 adt_rc = 0x591000000;
static int adt_get_child_count(const void *a, int node) { return -1; }
static int adt_path_offset(const void *a, const char *path)
{
    return adt_apcie && !strcmp(path, "/arm-io/apcie") ? 1 : -1;
}
static int adt_path_offset_trace(const void *a, const char *path, int *offsets)
{
    offsets[0] = adt_path_offset(a, path);
    return offsets[0];
}
static const void *adt_get_property(const void *a, int node, const char *name) { return NULL; }
static const void *adt_getprop(const void *a, int node, const char *name, u32 *len) { return NULL; }
static __attribute__((unused)) bool adt_is_compatible(const void *a, int node, const char *c)
{
    return false;
}
static int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    assert(path[0] == 1 && !strcmp(prop, "reg"));
    if (idx != 1)
        return -1;
    *addr = adt_rc;
    if (size)
        *size = 0x4000;
    return 0;
}
static smc_dev_t smc;
static smc_dev_t *smc_init(void) { return &smc; }
static int smc_write_u32(smc_dev_t *s, u32 key, u32 value) { abort(); }
static void smc_shutdown(smc_dev_t *s) {}
static int dart_set_bypass_fdt(void *dt, u32 phandle, u8 sid) { abort(); }
''' + production + r'''
/* J516s's tree, the parts that matter: the GP host and the sleep controller that names it. */
static void j516s(void *dt)
{
    assert(!fdt_create_empty_tree(dt, 8192));
    int soc = fdt_add_subnode(dt, 0, "soc");
    assert(soc >= 0 && !fdt_setprop_u32(dt, soc, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, soc, "#size-cells", 2));
    const struct { const char *name; u32 hi, rc_lo, phandle; } hosts[] = {
        {"pcie@580000000", 5, 0x91000000, 0x73},
        {"pcie@680000000", 6, 0x81000000, 0x74},
    };
    for (unsigned i = 0; i < ARRAY_SIZE(hosts); i++) {
        int host = fdt_add_subnode(dt, soc, hosts[i].name);
        fdt32_t reg[] = {cpu_to_fdt32(hosts[i].hi), cpu_to_fdt32(0x80000000), 0,
                         cpu_to_fdt32(0x1000000), cpu_to_fdt32(hosts[i].hi),
                         cpu_to_fdt32(hosts[i].rc_lo), 0, cpu_to_fdt32(0x4000)};
        assert(host >= 0 && !fdt_setprop(dt, host, "reg", reg, sizeof(reg)));
        assert(!fdt_setprop(dt, host, "reg-names", "config\0rc", sizeof("config\0rc")));
        assert(!fdt_setprop_u32(dt, host, "phandle", hosts[i].phandle));
    }
    int sleep = fdt_add_subnode(dt, soc, "sleep-controller@3642d4000");
    assert(sleep >= 0 && !fdt_setprop_string(dt, sleep, "compatible", "apple,t6030-sleep"));
    assert(!fdt_setprop_u32(dt, sleep, "apple,pcie-host", 0x73));
    assert(!fdt_setprop_string(dt, sleep, "status", "okay"));
}
static int node(void *dt, const char *name)
{
    int soc = fdt_path_offset(dt, "/soc");
    return fdt_subnode_offset(dt, soc, name);
}
#define SLEEP "sleep-controller@3642d4000"
int main(void)
{
    static char dt[8192];
    const char *apcie = "/arm-io/apcie";

    j516s(dt);
    assert(pcie_os_restores_host_fdt(dt, apcie));
    /* No status is enabled, as "okay" and "ok" are. */
    assert(!fdt_delprop(dt, node(dt, SLEEP), "status"));
    assert(pcie_os_restores_host_fdt(dt, apcie));
    assert(!fdt_setprop_string(dt, node(dt, SLEEP), "status", "ok"));
    assert(pcie_os_restores_host_fdt(dt, apcie));
    /* A disabled node's claim is no OS driver's. */
    assert(!fdt_setprop_string(dt, node(dt, SLEEP), "status", "disabled"));
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    /* ... but an enabled one after it counts. */
    int other = fdt_add_subnode(dt, fdt_path_offset(dt, "/soc"), "other");
    assert(other >= 0 && !fdt_setprop_u32(dt, other, "apple,pcie-host", 0x73));
    assert(pcie_os_restores_host_fdt(dt, apcie));

    /*
     * An enabled claimant below a disabled bus: Linux doesn't populate what is under that bus,
     * so no driver restores the host. A disabled grandparent counts as a disabled parent does.
     */
    j516s(dt);
    assert(!fdt_delprop(dt, node(dt, SLEEP), "apple,pcie-host"));
    int bus = fdt_add_subnode(dt, fdt_path_offset(dt, "/soc"), "bus");
    assert(bus >= 0 && !fdt_setprop_string(dt, bus, "compatible", "simple-bus"));
    assert(!fdt_setprop_string(dt, bus, "status", "disabled"));
    int group = fdt_add_subnode(dt, bus, "group");
    int claim = group < 0 ? group : fdt_add_subnode(dt, group, "sleep-controller");
    assert(claim >= 0 && !fdt_setprop_u32(dt, claim, "apple,pcie-host", 0x73));
    assert(!fdt_setprop_string(dt, claim, "status", "okay"));
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/soc/bus"), "status", "okay"));
    assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/soc/bus/group"), "status", "disabled"));
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    /* ... and it counts once every node above it is enabled. */
    assert(!fdt_delprop(dt, fdt_path_offset(dt, "/soc/bus/group"), "status"));
    assert(pcie_os_restores_host_fdt(dt, apcie));

    /* No claim anywhere (J313). */
    j516s(dt);
    assert(!fdt_delprop(dt, node(dt, SLEEP), "apple,pcie-host"));
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    /* A claim on the other complex. */
    j516s(dt);
    assert(!fdt_setprop_u32(dt, node(dt, SLEEP), "apple,pcie-host", 0x74));
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    /* Not one phandle cell. */
    j516s(dt);
    fdt32_t two[] = {cpu_to_fdt32(0x73), 0};
    assert(!fdt_setprop(dt, node(dt, SLEEP), "apple,pcie-host", two, sizeof(two)));
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    /* The host has no phandle: nothing can name it. */
    j516s(dt);
    assert(!fdt_delprop(dt, node(dt, "pcie@580000000"), "phandle"));
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    /* The ADT's RC is the other host's: the claim is on a host this controller isn't. */
    j516s(dt);
    adt_rc = 0x681000000;
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    /* ... and once it is claimed, that host is this controller's. */
    assert(!fdt_setprop_u32(dt, node(dt, SLEEP), "apple,pcie-host", 0x74));
    assert(pcie_os_restores_host_fdt(dt, apcie));
    adt_rc = 0x591000000;
    /* No DT host has the ADT's RC window. */
    adt_rc = 0x5910f0000;
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    adt_rc = 0x591000000;
    /* No such ADT controller. */
    j516s(dt);
    adt_apcie = 0;
    assert(!pcie_os_restores_host_fdt(dt, apcie));
    adt_apcie = 1;
    assert(pcie_os_restores_host_fdt(dt, apcie));
    return 0;
}
'''
    source = tmp_path / "pcie-os-restores-host.c"
    source.write_text(harness)
    binary = tmp_path / "pcie-os-restores-host"
    libfdt = repo / "src/libfdt"
    sources = [libfdt / (n + ".c") for n in ("fdt", "fdt_ro", "fdt_rw", "fdt_sw",
               "fdt_wip", "fdt_empty_tree", "fdt_check", "fdt_strerror", "fdt_addresses")]
    subprocess.run(["cc", "-D_GNU_SOURCE", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-parameter", "-Wno-format", "-I", str(libfdt), str(source),
                    *map(str, sources), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
