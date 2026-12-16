"""Host regression tests for ADT/DT-driven T6050 G17S/G17D GPU handoff in src/kboot_gpu.c."""

from pathlib import Path
import shutil
import subprocess
import pytest

ROOT = Path(__file__).resolve().parents[2]


def host_cc():
    for cc in ("cc", "gcc", "clang"):
        if shutil.which(cc):
            return cc
    pytest.skip("no host C compiler available")


def extract_function(source, signature):
    start = source.index(signature)
    i = source.index("{", start)
    depth = 0
    while i < len(source):
        if source[i] == "{":
            depth += 1
        elif source[i] == "}":
            depth -= 1
            if depth == 0:
                return source[start : i + 1] + "\n\n"
        i += 1
    raise AssertionError(f"unterminated function: {signature}")


HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
/* Match aura's aarch64-linux-gnu target, not the host libc's uint64_t alias. */
typedef unsigned long u64;
typedef long s64;
_Static_assert(sizeof(u64) == 8 && sizeof(s64) == 8,
               "the aura host fixture requires an LP64 host");

#define AURA_XTEXT
#define PACKED __attribute__((packed))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define SZ_16K 0x4000UL
#define min(a, b) ((a) < (b) ? (a) : (b))
#define MAX_PSTATES 64
#define T6050 0x6050
#define T6050_G17C_DEPS 16
#define T6050_GPU_TABLES_MAX 8
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)

struct adt_segment_ranges {
    u64 phys;
    u64 iova;
    u64 remap;
    u32 size;
    u32 unk;
} PACKED;

struct perf_state {
    u32 freq;
    u32 volt;
} PACKED;

struct fw_version_info {
    const char *string;
};

static struct fw_version_info os_firmware = { "27.2" };
static u32 chip_id = T6050;
static void *adt = (void *)1;

/* Synthetic ADT store */
struct prop_entry {
    const char *node;
    const char *name;
    u8 data[256];
    u32 len;
};

static struct prop_entry props[64];
static size_t nprops;

static void adt_reset(void) { nprops = 0; }

static void adt_set(const char *node, const char *name, const void *data, u32 len)
{
    assert(len <= sizeof(props[0].data));
    for (size_t i = 0; i < nprops; i++) {
        if (!strcmp(props[i].node, node) && !strcmp(props[i].name, name)) {
            memcpy(props[i].data, data, len);
            props[i].len = len;
            return;
        }
    }
    assert(nprops < ARRAY_SIZE(props));
    props[nprops].node = node;
    props[nprops].name = name;
    memcpy(props[nprops].data, data, len);
    props[nprops].len = len;
    nprops++;
}

static void adt_set_u64(const char *node, const char *name, u64 v)
{
    adt_set(node, name, &v, sizeof(v));
}

static void adt_set_u32(const char *node, const char *name, u32 v)
{
    adt_set(node, name, &v, sizeof(v));
}

static const char *node_table[] = { "/arm-io/sgx", "/arm-io/gfx-asc", "/arm-io/gfx1-asc" };

static int adt_path_offset(void *a, const char *path)
{
    (void)a;
    for (size_t i = 0; i < ARRAY_SIZE(node_table); i++)
        if (!strcmp(node_table[i], path))
            return (int)i;
    return -1;
}

static const void *adt_getprop(void *a, int off, const char *name, u32 *len)
{
    (void)a;
    if (off < 0 || (size_t)off >= ARRAY_SIZE(node_table))
        return NULL;
    for (size_t i = 0; i < nprops; i++) {
        if (!strcmp(props[i].node, node_table[off]) && !strcmp(props[i].name, name)) {
            if (len)
                *len = props[i].len;
            return props[i].data;
        }
    }
    return NULL;
}

static int adt_getprop_copy(void *a, int off, const char *name, void *out, u32 len)
{
    u32 plen = 0;
    const void *p = adt_getprop(a, off, name, &plen);
    if (!p || plen != len)
        return -1;
    memcpy(out, p, len);
    return (int)len;
}

#define ADT_GETPROP(a, off, name, ptr) adt_getprop_copy(a, off, name, ptr, sizeof(*(ptr)))

static int firmware_set_fdt(void *dt, int node, const char *prop, const struct fw_version_info *fw)
{
    return fdt_setprop_string(dt, node, prop, fw->string);
}

static int t6050_gpu_leakage(void *dt, int gpu)
{
    (void)dt;
    (void)gpu;
    return 1;
}

static int t6040_opp_table(void *dt, int gpu, const char *prop, u32 count, u32 vlen)
{
    (void)vlen;
    int len;
    const fdt32_t *ph = fdt_getprop(dt, gpu, prop, &len);
    if (!ph || len != sizeof(*ph))
        return -1;
    int table = fdt_node_offset_by_phandle(dt, fdt32_ld(ph));
    if (table < 0)
        return -1;
    int opp, n = 0;
    fdt_for_each_subnode(opp, dt, table)
        n++;
    return n == (int)count ? table : -1;
}
"""

MAIN = r"""
static void build_base_dt(void *buf, size_t sz, const char *gpu_compat, bool with_pmp_wrapper,
                          bool with_mboxes, bool with_resv)
{
    assert(!fdt_create_empty_tree(buf, (int)sz));
    int root = 0;
    assert(!fdt_setprop_u32(buf, root, "#address-cells", 2));
    assert(!fdt_setprop_u32(buf, root, "#size-cells", 2));

    int aliases = fdt_add_subnode(buf, root, "aliases");
    assert(aliases >= 0);
    assert(!fdt_setprop_string(buf, aliases, "gpu", "/soc/gpu@2300000000"));

    if (with_resv) {
        int rm = fdt_add_subnode(buf, root, "reserved-memory");
        assert(rm >= 0);
        assert(!fdt_setprop_u32(buf, rm, "#address-cells", 2));
        assert(!fdt_setprop_u32(buf, rm, "#size-cells", 2));
        const char *rnames[6] = { "uat-ttbs", "uat-pagetables", "uat-l2-pagetables",
                                  "uat-handoff", "gpu-fw-text", "gpu-fw-data" };
        for (int i = 0; i < 6; i++) {
            int n = fdt_add_subnode(buf, rm, rnames[i]);
            assert(n >= 0);
            assert(!fdt_setprop_string(buf, n, "status", "disabled"));
        }
    }

    int soc = fdt_add_subnode(buf, root, "soc");
    assert(soc >= 0);

    int pmgr = fdt_add_subnode(buf, soc, "power-management@2300e80000");
    assert(pmgr >= 0);
    assert(!fdt_setprop_string(buf, pmgr, "status", "disabled"));

    int ps_gpx = fdt_add_subnode(buf, pmgr, "power-controller@0");
    assert(!fdt_setprop_u32(buf, ps_gpx, "phandle", 10));
    assert(!fdt_setprop_u32(buf, ps_gpx, "#power-domain-cells", 0));
    assert(!fdt_setprop_string(buf, ps_gpx, "status", "disabled"));

    int ps_afr = fdt_add_subnode(buf, pmgr, "power-controller@100");
    assert(!fdt_setprop_u32(buf, ps_afr, "phandle", 11));
    assert(!fdt_setprop_u32(buf, ps_afr, "#power-domain-cells", 0));
    assert(!fdt_setprop_string(buf, ps_afr, "status", "disabled"));

    int ps_gfx = fdt_add_subnode(buf, pmgr, "power-controller@110");
    assert(!fdt_setprop_u32(buf, ps_gfx, "phandle", 12));
    assert(!fdt_setprop_u32(buf, ps_gfx, "#power-domain-cells", 0));
    fdt32_t gfx_pds[2] = { cpu_to_fdt32(11), cpu_to_fdt32(10) };
    assert(!fdt_setprop(buf, ps_gfx, "power-domains", gfx_pds, sizeof(gfx_pds)));
    assert(!fdt_setprop_string(buf, ps_gfx, "status", "disabled"));

    u32 gpu_pd = 12;
    if (with_pmp_wrapper) {
        int pmp_rep = fdt_add_subnode(buf, soc, "pmp-report@0");
        assert(!fdt_setprop_string(buf, pmp_rep, "status", "okay"));
        int pmp_gfx = fdt_add_subnode(buf, pmp_rep, "report@f");
        assert(!fdt_setprop_u32(buf, pmp_gfx, "phandle", 13));
        assert(!fdt_setprop_u32(buf, pmp_gfx, "#power-domain-cells", 0));
        assert(!fdt_setprop_u32(buf, pmp_gfx, "power-domains", 12));
        gpu_pd = 13;
    }

    if (with_mboxes) {
        int mb0 = fdt_add_subnode(buf, soc, "mailbox@2302600000");
        assert(!fdt_setprop_u32(buf, mb0, "phandle", 20));
        assert(!fdt_setprop_u32(buf, mb0, "#mbox-cells", 0));
        assert(!fdt_setprop_u32(buf, mb0, "power-domains", 12));
        assert(!fdt_setprop_string(buf, mb0, "status", "disabled"));

        int mb1 = fdt_add_subnode(buf, soc, "mailbox@2302e00000");
        assert(!fdt_setprop_u32(buf, mb1, "phandle", 21));
        assert(!fdt_setprop_u32(buf, mb1, "#mbox-cells", 0));
        assert(!fdt_setprop_u32(buf, mb1, "power-domains", 12));
        assert(!fdt_setprop_string(buf, mb1, "status", "disabled"));
    }

    int gpu = fdt_add_subnode(buf, soc, "gpu@2300000000");
    assert(gpu >= 0);
    assert(!fdt_setprop_string(buf, gpu, "compatible", gpu_compat));
    assert(!fdt_setprop_u32(buf, gpu, "power-domains", gpu_pd));
    if (with_mboxes) {
        fdt32_t mbs[2] = { cpu_to_fdt32(20), cpu_to_fdt32(21) };
        assert(!fdt_setprop(buf, gpu, "mboxes", mbs, sizeof(mbs)));
    }
    assert(!fdt_setprop_string(buf, gpu, "status", "disabled"));
}

static void setup_valid_adt(u32 gfx0_text, u32 gfx1_text, u32 gfx0_data, u32 gfx0_ro,
                            u32 gfx1_data, u32 gfx1_ro)
{
    adt_reset();
    adt_set_u64("/arm-io/sgx", "gpu-region-base", 0x10ffffa8000ULL);
    adt_set_u64("/arm-io/sgx", "gpu-region-size", 0x10000ULL);
    adt_set_u64("/arm-io/sgx", "gfx-shared-region-base", 0x10ffff28000ULL);
    adt_set_u64("/arm-io/sgx", "gfx-shared-region-size", 0x80000ULL);
    adt_set_u64("/arm-io/sgx", "gfx-shared-l2-region-base", 0x10ffff24000ULL);
    adt_set_u64("/arm-io/sgx", "gfx-shared-l2-region-size", 0x4000ULL);
    adt_set_u64("/arm-io/sgx", "gfx-handoff-base", 0x10ffff20000ULL);
    adt_set_u64("/arm-io/sgx", "gfx-handoff-size", 0x4000ULL);

    u64 text0 = 0x10000fd4000ULL;
    u64 data0 = 0x100024f4000ULL;
    u64 ro0 = data0 + gfx0_data;
    u64 data1 = ro0 + gfx0_ro;
    u64 ro1 = data1 + gfx1_data;

    adt_set_u64("/arm-io/sgx", "gfx-data-base", data0);
    adt_set_u64("/arm-io/sgx", "gfx1-data-shared-ro-base", ro1);
    adt_set_u64("/arm-io/sgx", "gfx1-data-shared-ro-size", gfx1_ro);

    struct adt_segment_ranges gfx[3] = {
        { text0, 0x10000, 0, gfx0_text, 0 },
        { data0, 0x20000, 0, gfx0_data, 0 },
        { ro0,   0x30000, 0, gfx0_ro,   0 },
    };
    struct adt_segment_ranges gfx1[3] = {
        { text0 + gfx0_text, 0x10000, 0, gfx1_text, 0 },
        { data1,             0x20000, 0, gfx1_data, 0 },
        { ro1,               0x30000, 0, gfx1_ro,   0 },
    };
    adt_set("/arm-io/gfx-asc", "segment-ranges", gfx, sizeof(gfx));
    adt_set("/arm-io/gfx1-asc", "segment-ranges", gfx1, sizeof(gfx1));
}

static bool status_is(const void *dt, const char *path, const char *want)
{
    int off = fdt_path_offset(dt, path);
    if (off < 0)
        return false;
    int len;
    const char *st = fdt_getprop(dt, off, "status", &len);
    return st && len == (int)strlen(want) + 1 && !strcmp(st, want);
}

static void check_reg(const void *dt, const char *path, u64 want_base, u64 want_size)
{
    int off = fdt_path_offset(dt, path);
    assert(off >= 0);
    int len;
    const fdt64_t *reg = fdt_getprop(dt, off, "reg", &len);
    assert(reg && len == 16);
    assert(fdt64_ld(&reg[0]) == want_base);
    assert(fdt64_ld(&reg[1]) == want_size);
    assert(status_is(dt, path, "okay"));
}

int main(void)
{
    u8 dt[16384];

    /* Case 1: G17S with arbitrary future firmware text/data sizes (no SHA-256 allowlist),
     * K114s-style pmp0_gfx wrapper + disabled pmgr_gpx parent container. */
    build_base_dt(dt, sizeof(dt), "apple,agx-g17s", true, true, true);
    setup_valid_adt(0x54000, 0x5c000, 0xb8000, 0x8000, 0xc0000, 0x8000);
    assert(dt_set_gpu_t6050(dt) == 0);
    check_reg(dt, "/reserved-memory/gpu-fw-text", 0x10000fd4000ULL, 0xb0000ULL);
    check_reg(dt, "/reserved-memory/gpu-fw-data", 0x100024f4000ULL, 0x188000ULL);
    assert(status_is(dt, "/soc/power-management@2300e80000", "okay"));
    assert(status_is(dt, "/soc/power-management@2300e80000/power-controller@0", "okay"));
    assert(status_is(dt, "/soc/power-management@2300e80000/power-controller@100", "okay"));
    assert(status_is(dt, "/soc/power-management@2300e80000/power-controller@110", "okay"));
    assert(status_is(dt, "/soc/mailbox@2302600000", "okay"));
    assert(status_is(dt, "/soc/mailbox@2302e00000", "okay"));
    assert(status_is(dt, "/soc/gpu@2300000000", "okay"));
    printf("PASS case1_g17s_arbitrary_sizes_and_pmp_wrapper\n");

    /* Case 2: apple,agx-t6050 compatible (e.g. J873s) with full reservations & mboxes succeeds. */
    build_base_dt(dt, sizeof(dt), "apple,agx-t6050", false, true, true);
    setup_valid_adt(0x50000, 0x58000, 0xb4000, 0x8000, 0xc0000, 0x8000);
    assert(dt_set_gpu_t6050(dt) == 0);
    check_reg(dt, "/reserved-memory/gpu-fw-text", 0x10000fd4000ULL, 0xa8000ULL);
    check_reg(dt, "/reserved-memory/gpu-fw-data", 0x100024f4000ULL, 0x184000ULL);
    assert(status_is(dt, "/soc/gpu@2300000000", "okay"));
    printf("PASS case2_agx_t6050_compat\n");

    /* Case 3: apple,agx-t6050 without mboxes (current J873s DT) refuses cleanly, zero enables. */
    build_base_dt(dt, sizeof(dt), "apple,agx-t6050", false, false, true);
    setup_valid_adt(0x50000, 0x54000, 0xb4000, 0x8000, 0xc0000, 0x8000);
    assert(dt_set_gpu_t6050(dt) == 0);
    assert(status_is(dt, "/soc/gpu@2300000000", "disabled"));
    assert(status_is(dt, "/soc/power-management@2300e80000", "disabled"));
    assert(status_is(dt, "/reserved-memory/gpu-fw-text", "disabled"));
    printf("PASS case3_missing_mboxes_fail_closed\n");

    /* Case 4: non-contiguous __TEXT between gfx-asc and gfx1-asc refuses cleanly. */
    build_base_dt(dt, sizeof(dt), "apple,agx-g17s", false, true, true);
    setup_valid_adt(0x50000, 0x54000, 0xb4000, 0x8000, 0xc0000, 0x8000);
    struct adt_segment_ranges bad_gfx1[3];
    assert(adt_getprop_copy(adt, 2, "segment-ranges", bad_gfx1, sizeof(bad_gfx1)) > 0);
    bad_gfx1[0].phys += 0x4000;
    adt_set("/arm-io/gfx1-asc", "segment-ranges", bad_gfx1, sizeof(bad_gfx1));
    assert(dt_set_gpu_t6050(dt) == 0);
    assert(status_is(dt, "/soc/gpu@2300000000", "disabled"));
    assert(status_is(dt, "/soc/power-management@2300e80000", "disabled"));
    printf("PASS case4_noncontiguous_text_refused\n");

    /* Case 5: overlapping reservations (fw-text overlaps uat-handoff) refuses cleanly. */
    build_base_dt(dt, sizeof(dt), "apple,agx-g17s", false, true, true);
    setup_valid_adt(0x50000, 0x54000, 0xb4000, 0x8000, 0xc0000, 0x8000);
    adt_set_u64("/arm-io/sgx", "gfx-handoff-base", 0x10000fd4000ULL);
    assert(dt_set_gpu_t6050(dt) == 0);
    assert(status_is(dt, "/soc/gpu@2300000000", "disabled"));
    assert(status_is(dt, "/reserved-memory/uat-ttbs", "disabled"));
    printf("PASS case5_overlapping_regions_refused\n");

    /* Case 6: missing /reserved-memory target refuses cleanly without touching deps. */
    build_base_dt(dt, sizeof(dt), "apple,agx-g17s", false, true, false);
    setup_valid_adt(0x50000, 0x54000, 0xb4000, 0x8000, 0xc0000, 0x8000);
    assert(dt_set_gpu_t6050(dt) == 0);
    assert(status_is(dt, "/soc/gpu@2300000000", "disabled"));
    assert(status_is(dt, "/soc/power-management@2300e80000", "disabled"));
    printf("PASS case6_missing_resvmem_refused\n");

    return 0;
}
"""


def test_t6050_g17s_adt_handoff(tmp_path):
    source = (ROOT / "src/kboot_gpu.c").read_text()
    kboot = (ROOT / "src/kboot.c").read_text()

    t6050_start = source.index("#define T6050_GPU_DEPS_MAX")
    t6050_end = source.index("#define T6050_GPU_LEAK_WINDOW")
    t6050_block = source[t6050_start:t6050_end]

    g17c_tail = source[source.index("#define T6050_G17C_CLUSTERS_MAX"):]
    code = (
        HARNESS
        + extract_function(kboot, "int kboot_fdt_path_exact(")
        + extract_function(source, "static int dt_set_resvmem(")
        + t6050_block
        + extract_function(source, "static AURA_XTEXT int t6050_gpu_opps(")
        + extract_function(source, "static AURA_XTEXT int dt_set_gpu_t6050(")
        + extract_function(g17c_tail, "static AURA_XTEXT int t6050_g17c_deps(")
        + MAIN
    )

    cfile = tmp_path / "t6050-g17s-fill.c"
    cfile.write_text(code)
    libfdt = ROOT / "src/libfdt"
    sources = [
        str(libfdt / name)
        for name in (
            "fdt.c",
            "fdt_ro.c",
            "fdt_rw.c",
            "fdt_sw.c",
            "fdt_wip.c",
            "fdt_empty_tree.c",
            "fdt_strerror.c",
        )
    ]
    binary = tmp_path / "t6050-g17s-fill"
    built = subprocess.run(
        [
            host_cc(),
            "-D_GNU_SOURCE",
            "-DESP_STAGE2=1",
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-unused-function",
            "-Wno-unused-parameter",
            "-I",
            str(libfdt),
            str(cfile),
            *sources,
            "-o",
            str(binary),
        ],
        capture_output=True,
        text=True,
    )
    assert built.returncode == 0, built.stdout + built.stderr
    result = subprocess.run([str(binary)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.count("PASS") == 6, result.stdout
