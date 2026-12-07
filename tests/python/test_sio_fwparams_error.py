# SPDX-License-Identifier: GPL-2.0-only
"""Failed SIO firmware-parameter publication must keep the SIO node disabled
and release its allocated sio_data."""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc


@pytest.fixture(scope="module")
def sio_harness(tmp_path_factory):
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/kboot.c").read_text()

    bail_start = source.index("#define bail(")
    bail_end = source.index("\n\n", source.index("#define bail_cleanup(")) + 1
    macros = source[bail_start:bail_end]

    start = source.index("static int dt_set_sio_fwdata(")
    setup = source.index("static int dt_setup_sio(void)", start)
    helper = source[start:source.index("\n}", setup) + 2] + "\n"

    harness = (
        r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
typedef unsigned long u64;
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))

struct sio_mapping { u64 phys, iova, size; };
struct sio_fwparam { u32 key, value; };
struct sio_data {
    struct sio_mapping fwdata[1];
    struct sio_fwparam fwparams[1];
    int num_fwdata, num_fwparams;
    struct sio_fwparam fwparams_v10[1];
    int num_fwparams_v10;
};

static void *dt;
static int fail_append_at;
static int fail_offset_at;
static int fail_resmem_step;
static int append_calls;
static int offset_calls;
static int enabled;
static int alloc_balance;

static void tracked_free(void *p)
{
    if (p)
        alloc_balance--;
    free(p);
}
#define free(p) tracked_free(p)

static int fdt_path_offset(const void *tree, const char *path)
{
    (void)tree;
    if (strcmp(path, "sio") != 0)
        return -1;
    offset_calls++;
    if (fail_offset_at && offset_calls == fail_offset_at)
        return -1;
    return 1;
}
static u32 fdt_get_phandle(const void *tree, int node)
{
    (void)tree;
    (void)node;
    return 1;
}
static int fdt_find_max_phandle(const void *tree, u32 *value)
{
    (void)tree;
    *value = 1;
    return 0;
}
static int fdt_setprop_u32(void *tree, int node, const char *name, u32 value)
{
    (void)tree;
    (void)node;
    (void)name;
    (void)value;
    return 0;
}
static struct sio_data *sio_setup_fwdata(const char *path)
{
    assert(strcmp(path, "/arm-io/sio") == 0);
    struct sio_data *data = calloc(1, sizeof(*data));
    assert(data);
    alloc_balance++;
    data->num_fwdata = 1;
    data->fwdata[0] = (struct sio_mapping){0x100000, 0x200000, 0x4000};
    data->num_fwparams = 1;
    data->fwparams[0] = (struct sio_fwparam){0x11, 0x22};
    data->num_fwparams_v10 = 1;
    data->fwparams_v10[0] = (struct sio_fwparam){0x33, 0x44};
    return data;
}
static int dt_get_or_add_reserved_mem(const char *name, const char *compat,
                                      bool no_map, u64 phys, u64 size)
{
    (void)name;
    (void)compat;
    (void)no_map;
    (void)phys;
    (void)size;
    return fail_resmem_step == 1 ? -3 : 2;
}
static int dt_device_set_reserved_mem(int node, const char *name, u32 phandle,
                                      u64 iova, u64 size)
{
    (void)node;
    (void)name;
    (void)phandle;
    (void)iova;
    (void)size;
    return fail_resmem_step == 2 ? -3 : 0;
}
static int dt_device_add_mem_region(const char *path, u32 phandle, const char *name)
{
    (void)path;
    (void)phandle;
    (void)name;
    return fail_resmem_step == 3 ? -3 : 0;
}
static int fdt_appendprop_u32(void *tree, int node, const char *name, u32 value)
{
    (void)tree;
    (void)node;
    (void)name;
    (void)value;
    append_calls++;
    if (fail_append_at && append_calls == fail_append_at)
        return -3;
    return 0;
}
static int dt_reserve_asc_firmware(const char *adt_path, const char *alt,
                                   const char *fdt_path, bool no_map, u64 offset)
{
    (void)adt_path;
    (void)alt;
    (void)fdt_path;
    (void)no_map;
    (void)offset;
    return 0;
}
static int fdt_setprop_string(void *tree, int node, const char *name, const char *value)
{
    (void)tree;
    (void)node;
    assert(strcmp(name, "status") == 0 && strcmp(value, "okay") == 0);
    enabled++;
    return 0;
}
'''
        + macros
        + helper
        + r'''
int main(int argc, char **argv)
{
    assert(argc == 4);
    fail_append_at = atoi(argv[1]);
    fail_offset_at = atoi(argv[2]);
    fail_resmem_step = atoi(argv[3]);

    assert(dt_setup_sio() == 0);
    printf("%d %d %d\n", enabled, append_calls, alloc_balance);
    return 0;
}
'''
    )

    build = tmp_path_factory.mktemp("sio-fwparams")
    binaries = {}
    for variant, extra in (("stage2", ["-DESP_STAGE2=1"]), ("stage1", [])):
        binary = build / f"sio-fwparams-{variant}"
        subprocess.run(
            [
                *host_cc(),
                *extra,
                "-std=gnu11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-x",
                "c",
                "-",
                "-o",
                str(binary),
            ],
            input=harness,
            text=True,
            check=True,
        )
        binaries[variant] = binary
    return binaries


@pytest.mark.parametrize(
    "case, args, expected_enabled, expected_appends",
    [
        ("ok", ("0", "0", "0"), 1, 4),
        ("fail-orig-key", ("1", "0", "0"), 0, 1),
        ("fail-orig-val", ("2", "0", "0"), 0, 2),
        ("fail-v10-key", ("3", "0", "0"), 0, 3),
        ("fail-v10-val", ("4", "0", "0"), 0, 4),
        ("fail-recheck-offset", ("0", "3", "0"), 0, 0),
        ("fail-resmem-add", ("0", "0", "1"), 0, 0),
        ("fail-resmem-set", ("0", "0", "2"), 0, 0),
        ("fail-resmem-region", ("0", "0", "3"), 0, 0),
    ],
)
def test_sio_fwparams_error(sio_harness, case, args, expected_enabled, expected_appends):
    result = subprocess.run(
        [str(sio_harness["stage2"]), *args], check=True, capture_output=True, text=True
    )
    summary = result.stdout.splitlines()[-1]
    enabled, appends, alloc_balance = map(int, summary.split())
    assert enabled == expected_enabled, f"{case}: enabled={enabled}"
    assert appends == expected_appends, f"{case}: appends={appends}"
    assert alloc_balance == 0, f"{case}: leaked siodata (balance={alloc_balance})"


def test_sio_fwparams_stage1_unchanged(sio_harness):
    ok = subprocess.run(
        [str(sio_harness["stage1"]), "0", "0", "0"], check=True, capture_output=True, text=True
    )
    enabled, appends, alloc_balance = map(int, ok.stdout.splitlines()[-1].split())
    assert (enabled, appends, alloc_balance) == (1, 4, 0)

    err = subprocess.run(
        [str(sio_harness["stage1"]), "1", "0", "0"], check=True, capture_output=True, text=True
    )
    enabled, appends, alloc_balance = map(int, err.stdout.splitlines()[-1].split())
    assert (enabled, appends, alloc_balance) == (1, 1, 0)
