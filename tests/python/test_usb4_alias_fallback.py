# SPDX-License-Identifier: MIT
"""dt_set_acio_tunables() and dt_set_pcie_tunables() find each USB4 node under either alias spelling.

dt_set_acio_tunables() handles each of a port's router, PCIe-adapter and NHI nodes by its own alias
and leaves a node without one (under either spelling) alone, whatever the port's other nodes have.

Runs the production function against real FDTs. The tunable copies themselves are recorded,
not performed, so this checks which alias each lookup hands on.
"""

from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "libfdt.h"
typedef uint32_t u32;
typedef unsigned long u64;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define MAX_CIO_DEVS 8
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)
struct adt_tunable_info { const char *adt_name, *fdt_name; int a, b, c; };
static const struct adt_tunable_info usb4_rc_tunables[1], usb4_pcie_adapter_tunables[1],
    usb4_nhi_tunables[1], usb4_v2_nhi_tunables[1];
/* Every /arm-io/acioN exists and is a v1 router. */
static const void *adt;
static int adt_path_offset(const void *tree, const char *path)
{
    (void)tree; (void)path;
    return 0;
}
static bool adt_acio_is_v2(int node)
{
    (void)node;
    return false;
}
static unsigned char blob[8192];
static void *dt = blob;
static char seen[64][32];
static int nseen;
static u64 rust_usb4_router_uuid(void) { return 0x1000; }
/* Every copy is recorded as "<kind>:<alias>": rc, ap (router AP firmware), pcie, nhi, drom. */
static void record(const char *kind, const char *alias)
{
    assert(nseen < 64);
    snprintf(seen[nseen++], sizeof(seen[0]), "%s:%s", kind, alias);
}
static void dt_copy_acio_tunables(const char *adt_path, const char *alias,
                                  const struct adt_tunable_info *tunables, size_t count)
{
    (void)adt_path; (void)count;
    record(tunables == usb4_rc_tunables ? "rc" : tunables == usb4_pcie_adapter_tunables ? "pcie"
                                                                                      : "nhi",
           alias);
}
static void dt_copy_usb4_drom(const char *adt_path, const char *alias, u64 uuid)
{
    (void)adt_path; (void)uuid;
    record("drom", alias);
}
static void dt_copy_router_ap_fw_tunable(int adt_node, const char *alias)
{
    (void)adt_node;
    record("ap", alias);
}
/* How many recorded copies are of @kind; with @alias, of exactly that "<kind>:<alias>". */
static int count(const char *kind, const char *alias)
{
    char want[64];
    int n = 0;
    snprintf(want, sizeof(want), "%s:%s", kind, alias ? alias : "");
    for (int i = 0; i < nseen; i++)
        n += alias ? !strcmp(seen[i], want) : !strncmp(seen[i], want, strlen(kind) + 1);
    return n;
}
'''

MAIN = r'''
static void tree(const char *const *aliases)
{
    assert(!fdt_create_empty_tree(dt, sizeof(blob)));
    int node = fdt_add_subnode(dt, 0, "aliases");
    assert(node >= 0);
    for (; *aliases; aliases++)
        assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), *aliases, "/soc/x"));
    nseen = 0;
}

int main(void)
{
    /* Mac Studio style: only the hyphenated spellings, every node of every port described. */
    static const char *hyphen[3 * MAX_CIO_DEVS + 1];
    static char names[3 * MAX_CIO_DEVS][32];
    for (int i = 0; i < MAX_CIO_DEVS; i++) {
        snprintf(names[3 * i], 32, "usb4-%d-acio", i);
        snprintf(names[3 * i + 1], 32, "usb4-%d-pcie-adapter", i);
        snprintf(names[3 * i + 2], 32, "usb4-%d-nhi", i);
    }
    for (int i = 0; i < 3 * MAX_CIO_DEVS; i++)
        hyphen[i] = names[i];
    tree(hyphen);
    assert(dt_set_acio_tunables() == 0);
    assert(nseen == 5 * MAX_CIO_DEVS);
    assert(count("rc", "usb4-0-acio") == 1 && count("ap", "usb4-0-acio") == 1);
    assert(count("pcie", "usb4-1-pcie-adapter") == 1);
    assert(count("nhi", "usb4-7-nhi") == 1 && count("drom", "usb4-7-nhi") == 1);

    /* Both spellings, as the M1 Pro tree has them: the underscored one stays first. */
    static const char *const both[] = {"usb4_0_rc", "usb4_0_pcie_adapter", "usb4-0-pcie-adapter",
                                       "usb4_0_nhi", NULL};
    tree(both);
    assert(dt_set_acio_tunables() == 0);
    assert(nseen == 5);
    assert(count("rc", "usb4_0_rc") == 1 && count("pcie", "usb4_0_pcie_adapter") == 1);
    assert(count("nhi", "usb4_0_nhi") == 1 && count("drom", "usb4_0_nhi") == 1);

    /* A described router without adapter or NHI aliases: only the router's copies. */
    static const char *const rc_only[] = {"usb4-0-acio", NULL};
    tree(rc_only);
    assert(dt_set_acio_tunables() == 0);
    assert(nseen == 2 && count("rc", "usb4-0-acio") == 1 && count("ap", "usb4-0-acio") == 1);

    /*
     * Child aliases without a router alias: the adapter and the NHI (and its DROM) are still
     * handled by their own aliases; only the router-dependent copies are skipped.
     */
    static const char *const child_only[] = {"usb4-5-pcie-adapter", "usb4_6_nhi", NULL};
    tree(child_only);
    assert(dt_set_acio_tunables() == 0);
    assert(nseen == 3);
    assert(count("rc", NULL) == 0 && count("ap", NULL) == 0);
    assert(count("pcie", "usb4-5-pcie-adapter") == 1);
    assert(count("nhi", "usb4_6_nhi") == 1 && count("drom", "usb4_6_nhi") == 1);

    /* T8152 J804 style: only the right port's nodes are described; nothing else is copied. */
    static const char *const one_port[] = {"usb4-3-acio", "usb4-3-pcie-adapter", "usb4-3-nhi",
                                           NULL};
    tree(one_port);
    assert(dt_set_acio_tunables() == 0);
    assert(nseen == 5);
    assert(count("rc", "usb4-3-acio") == 1 && count("drom", "usb4-3-nhi") == 1);

    /* No alias at all: nothing is copied, nothing is looked up under a missing name. */
    static const char *const none[] = {NULL};
    tree(none);
    assert(dt_set_acio_tunables() == 0);
    assert(nseen == 0);
    puts("PASS usb4 alias fallback");
    return 0;
}
'''


def test_usb4_pcie_adapter_alias_fallback(tmp_path):
    source = (ROOT / "src/kboot.c").read_text()
    start = source.index("static int dt_set_acio_tunables(void)")
    function = source[start:source.index("\n}", start) + 2] + "\n"
    cfile = tmp_path / "usb4-alias.c"
    cfile.write_text(HARNESS + function + MAIN)
    libfdt = ROOT / "src/libfdt"
    sources = [str(libfdt / name) for name in (
        "fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_sw.c", "fdt_wip.c", "fdt_empty_tree.c",
        "fdt_strerror.c",
    )]
    binary = tmp_path / "usb4-alias"
    subprocess.run(["cc", "-D_GNU_SOURCE", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-parameter", "-Wno-unused-const-variable", "-I", str(libfdt),
                    str(cfile), *sources, "-o", str(binary)], check=True)
    result = subprocess.run([str(binary)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "PASS usb4 alias fallback" in result.stdout


PCIE_HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "libfdt.h"
#define MAX_CIO_DEVS 8
static unsigned char blob[8192];
static void *dt = blob;
static char seen[64][32];
static int nseen;
static int dt_copy_pciec_tunables(const char *adt_path, const char *alias)
{
    (void)adt_path;
    snprintf(seen[nseen++], sizeof(seen[0]), "%s", alias);
    return 0;
}
'''

PCIE_MAIN = r'''
static void tree(const char *const *aliases)
{
    assert(!fdt_create_empty_tree(dt, sizeof(blob)));
    int node = fdt_add_subnode(dt, 0, "aliases");
    assert(node >= 0);
    for (; *aliases; aliases++)
        assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), *aliases, "/soc/x"));
    nseen = 0;
}

int main(void)
{
    /* Only the hyphenated spelling, which the device tree checks accept. */
    static const char *const hyphen[] = {"usb4-1-pcie", NULL};
    tree(hyphen);
    assert(dt_set_pcie_tunables() == 0);
    assert(nseen == MAX_CIO_DEVS);
    assert(!strcmp(seen[0], "usb4-0-pcie") && !strcmp(seen[1], "usb4-1-pcie"));

    /* Both spellings: the underscored one stays first, as before. */
    static const char *const both[] = {"usb4_1_pcie", "usb4-1-pcie", NULL};
    tree(both);
    assert(dt_set_pcie_tunables() == 0);
    assert(!strcmp(seen[1], "usb4_1_pcie"));

    /* The underscored spelling alone still works. */
    static const char *const underscore[] = {"usb4_1_pcie", NULL};
    tree(underscore);
    assert(dt_set_pcie_tunables() == 0);
    assert(!strcmp(seen[1], "usb4_1_pcie"));
    puts("PASS usb4 pcie alias fallback");
    return 0;
}
'''


def test_usb4_pcie_alias_fallback(tmp_path):
    source = (ROOT / "src/kboot.c").read_text()
    start = source.index("static int dt_set_pcie_tunables(void)")
    function = source[start:source.index("\n}", start) + 2] + "\n"
    cfile = tmp_path / "usb4-pcie-alias.c"
    cfile.write_text(PCIE_HARNESS + function + PCIE_MAIN)
    libfdt = ROOT / "src/libfdt"
    sources = [str(libfdt / name) for name in (
        "fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_sw.c", "fdt_wip.c", "fdt_empty_tree.c",
        "fdt_strerror.c",
    )]
    binary = tmp_path / "usb4-pcie-alias"
    subprocess.run(["cc", "-D_GNU_SOURCE", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-parameter", "-I", str(libfdt),
                    str(cfile), *sources, "-o", str(binary)], check=True)
    result = subprocess.run([str(binary)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "PASS usb4 pcie alias fallback" in result.stdout
