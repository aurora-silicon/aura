# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the production SEP handoff across an FDT relocation."""

from pathlib import Path
import subprocess


def test_sep_fdt_handoff(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/kboot.c").read_text()
    start = source.index("static int dt_set_sep(void)")
    end = source.index("static int dt_set_sio_fwdata(", start)
    append = source.index("static int dt_device_add_mem_region(")
    append_end = source.index("\n}", append) + 2
    helper = source[append:append_end] + "\n\n" + source[start:end]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "libfdt.h"
typedef uint64_t u64;
typedef uint32_t u32;
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)
#define ADT_GETPROP(a, n, p, v) adt_get((n), (p), (v), sizeof(*(v)))
#define ADT_GETPROP_ARRAY(a, n, p, v) adt_get((n), (p), (v), sizeof(v))
static unsigned char old_blob[8192], new_blob[8192];
static void *dt;
static int dt_bufsize = sizeof(old_blob);
static void *adt;
static u64 ram_base, mem_size_actual;
static unsigned char lpol[] = {1, 2, 3, 4}, ibot[] = {5, 6, 7};
static int manifest_present, omit_ibot, reservations;
static u64 fw_base, fw_size, lpol_base, lpol_size;
static const char *const interfaces[] = {"sep@0", "iommu@1", "mailbox@2", "spi@3", "mesa@4"};
static u64 dram_base, dram_size;

static int adt_path_offset(void *a, const char *path)
{
    (void)a;
    if (!strcmp(path, "/chosen")) return 1;
    if (!strcmp(path, "/chosen/memory-map")) return 2;
    if (!strcmp(path, "/chosen/boot-object-manifests"))
        return manifest_present ? 3 : -1;
    return -1;
}

static int adt_get(int node, const char *prop, void *out, size_t len)
{
    u64 pair[2];
    if (node == 1 && !strcmp(prop, "dram-base") && len == 8) {
        memcpy(out, &dram_base, 8); return 8;
    }
    if (node == 1 && !strcmp(prop, "dram-size") && len == 8) {
        memcpy(out, &dram_size, 8); return 8;
    }
    if (node == 2 && !strcmp(prop, "SEPFW") && len == 16) {
        pair[0] = fw_base;
        pair[1] = fw_size;
    } else if (node == 3 && !strcmp(prop, "lpol") && len == 16) {
        pair[0] = lpol_base;
        pair[1] = lpol_size;
    } else if (node == 3 && !omit_ibot && !strcmp(prop, "ibot") && len == 16) {
        pair[0] = (u64)(uintptr_t)ibot;
        pair[1] = sizeof(ibot);
    } else {
        return -1;
    }
    memcpy(out, pair, len);
    return len;
}

static int dt_get_or_add_reserved_mem(const char *name, const char *compat,
                                       int nomap, u64 addr, size_t size)
{
    assert(!nomap);
    int parent = fdt_path_offset(dt, "/reserved-memory");
    int node = fdt_add_subnode(dt, parent, name);
    assert(node >= 0);
    assert(fdt_setprop_string(dt, node, "compatible", compat) == 0);
    node = fdt_path_offset(dt, "/reserved-memory/sep-firmware");
    assert(fdt_setprop_u32(dt, node, "phandle", 1) == 0);
    node = fdt_path_offset(dt, "/reserved-memory/sep-firmware");
    u64 reg[] = {cpu_to_fdt64(addr), cpu_to_fdt64(size)};
    assert(fdt_setprop(dt, node, "reg", reg, sizeof(reg)) == 0);
    assert(fdt_open_into(dt, new_blob, sizeof(new_blob)) == 0);
    dt = new_blob;
    memset(old_blob, 0xa5, sizeof(old_blob));
    reservations++;
    return fdt_path_offset(dt, "/reserved-memory/sep-firmware");
}

''' + helper + r'''
static void setup(void)
{
    memset(old_blob, 0, sizeof(old_blob));
    memset(new_blob, 0, sizeof(new_blob));
    dt = old_blob;
    reservations = omit_ibot = 0;
    manifest_present = 1;
    assert(fdt_create_empty_tree(dt, sizeof(old_blob)) == 0);
    assert(fdt_add_subnode(dt, 0, "aliases") >= 0);
    assert(fdt_add_subnode(dt, 0, "reserved-memory") >= 0);
    assert(fdt_add_subnode(dt, 0, "soc") >= 0);
    for (size_t i = 0; i < ARRAY_SIZE(interfaces); i++) {
        int node = fdt_add_subnode(dt, fdt_path_offset(dt, "/soc"), interfaces[i]);
        assert(node >= 0);
        assert(fdt_setprop_string(dt, node, "status", "disabled") == 0);
    }
    int aliases = fdt_path_offset(dt, "/aliases");
    assert(fdt_setprop_string(dt, aliases, "sep", "/soc/sep@0") == 0);
    uintptr_t lo = (uintptr_t)lpol < (uintptr_t)ibot ? (uintptr_t)lpol : (uintptr_t)ibot;
    uintptr_t hi = (uintptr_t)lpol > (uintptr_t)ibot ?
                   (uintptr_t)lpol + sizeof(lpol) : (uintptr_t)ibot + sizeof(ibot);
    dram_base = lo - 4096;
    dram_size = hi - dram_base + 4096;
    lpol_base = (uintptr_t)lpol;
    lpol_size = sizeof(lpol);
    fw_base = dram_base;
    fw_size = 1024;
}

static void expect_region(void)
{
    int node = fdt_path_offset(dt, "/soc/sep@0"), len;
    assert(node >= 0);
    const u32 *region = fdt_getprop(dt, node, "memory-region", &len);
    assert(region && len == 4 && fdt32_to_cpu(*region) == 1);
    const char *name = fdt_getprop(dt, node, "memory-region-names", &len);
    assert(name && len == sizeof("sepfw") && !strcmp(name, "sepfw"));
    assert(reservations == 1 && dt == new_blob);
}

/* dt_set_sep can publish partial metadata. It must never enable a device. */
static void expect_disabled(void)
{
    int soc = fdt_path_offset(dt, "/soc");
    for (size_t i = 0; i < ARRAY_SIZE(interfaces); i++) {
        int node = fdt_subnode_offset(dt, soc, interfaces[i]), len;
        const char *status = fdt_getprop(dt, node, "status", &len);
        assert(status && len == sizeof("disabled") && !strcmp(status, "disabled"));
    }
}

static void expect_rejected_span(void)
{
    memcpy(new_blob, old_blob, sizeof(old_blob));
    assert(dt_set_sep() == -1 && reservations == 0 && dt == old_blob);
    assert(!memcmp(new_blob, old_blob, sizeof(old_blob)));
    expect_disabled();
}

int main(void)
{
    /* A tree without a sep alias (J873g's): dt_set_sep() returns 0 and leaves it untouched. */
    setup();
    assert(fdt_delprop(dt, fdt_path_offset(dt, "/aliases"), "sep") == 0);
    memcpy(new_blob, old_blob, sizeof(old_blob));
    assert(dt_set_sep() == 0 && reservations == 0);
    assert(!memcmp(new_blob, old_blob, sizeof(old_blob)));

    setup();
    assert(dt_set_sep() == 0);
    expect_region();
    int node = fdt_path_offset(dt, "/soc/sep@0"), len;
    const unsigned char *prop = fdt_getprop(dt, node, "local-policy-manifest", &len);
    assert(prop && len == sizeof(lpol) && !memcmp(prop, lpol, len));
    prop = fdt_getprop(dt, node, "iboot-manifest", &len);
    assert(prop && len == sizeof(ibot) && !memcmp(prop, ibot, len));
    assert(fdt_check_header(dt) == 0);
    expect_disabled();

    /* A pre-existing sepfw reference survives the append after relocation. */
    setup();
    assert(dt_device_add_mem_region("/soc/sep@0", 1, "sepfw") == 0);
    assert(dt_set_sep() == 0);
    assert(reservations == 1 && dt == new_blob);
    node = fdt_path_offset(dt, "/soc/sep@0");
    const fdt32_t *refs = fdt_getprop(dt, node, "memory-region", &len);
    assert(refs && len == 8 && fdt32_to_cpu(refs[0]) == 1 && fdt32_to_cpu(refs[1]) == 1);
    const char names[] = "sepfw\0sepfw";
    prop = fdt_getprop(dt, node, "memory-region-names", &len);
    assert(prop && len == sizeof(names) && !memcmp(prop, names, len));
    expect_disabled();

    setup();
    manifest_present = 0;
    assert(dt_set_sep() == 0);
    expect_region();
    node = fdt_path_offset(dt, "/soc/sep@0");
    assert(!fdt_getprop(dt, node, "local-policy-manifest", NULL));
    assert(!fdt_getprop(dt, node, "iboot-manifest", NULL));
    expect_disabled();

    setup();
    omit_ibot = 1;
    assert(dt_set_sep() == 0);
    expect_region();
    node = fdt_path_offset(dt, "/soc/sep@0");
    prop = fdt_getprop(dt, node, "local-policy-manifest", &len);
    assert(prop && len == sizeof(lpol) && !memcmp(prop, lpol, len));
    assert(!fdt_getprop(dt, node, "iboot-manifest", NULL));
    expect_disabled();

    const u64 invalid_lpol[][2] = {
        {(uintptr_t)lpol, UINT64_MAX},
        {dram_base + dram_size - sizeof(lpol) + 1, sizeof(lpol)},
        {UINT64_MAX - sizeof(lpol) + 1, sizeof(lpol)},
        {(uintptr_t)lpol, 0},
    };
    for (size_t i = 0; i < ARRAY_SIZE(invalid_lpol); i++) {
        setup();
        lpol_base = invalid_lpol[i][0];
        lpol_size = invalid_lpol[i][1];
        assert(dt_set_sep() == 0);
        expect_region();
        node = fdt_path_offset(dt, "/soc/sep@0");
        assert(!fdt_getprop(dt, node, "local-policy-manifest", NULL));
        prop = fdt_getprop(dt, node, "iboot-manifest", &len);
        assert(prop && len == sizeof(ibot) && !memcmp(prop, ibot, len));
        expect_disabled();
    }

    setup();
    fw_base = dram_base - 1;
    expect_rejected_span();
    setup();
    fw_base = dram_base + dram_size - fw_size + 1;
    expect_rejected_span();
    setup();
    fw_size = 0;
    expect_rejected_span();
    setup();
    fw_base = UINT64_MAX - fw_size + 1;
    expect_rejected_span();
    setup();
    dram_size = 0;
    expect_rejected_span();
    setup();
    dram_size = UINT64_MAX - dram_base + 1;
    expect_rejected_span();
    return 0;
}
'''
    binary = tmp_path / "sep-fdt-handoff"
    libfdt = repo / "src/libfdt"
    sources = [libfdt / name for name in (
        "fdt.c", "fdt_addresses.c", "fdt_check.c", "fdt_empty_tree.c",
        "fdt_ro.c", "fdt_rw.c", "fdt_strerror.c", "fdt_sw.c", "fdt_wip.c",
    )]
    subprocess.run(
        ["cc", "-D_GNU_SOURCE", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(libfdt),
         "-x", "c", "-", *map(str, sources), "-o", str(binary)],
        input=harness, text=True, check=True,
    )
    subprocess.run([str(binary)], check=True)
