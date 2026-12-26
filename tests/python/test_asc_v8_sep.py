# SPDX-License-Identifier: GPL-2.0-only
"""Host test for ASCWrap-v8 compatible matching in src/asc.c (including iop-sep,ascwrap-v8)."""

from pathlib import Path
import shutil
import subprocess

REPO = Path(__file__).resolve().parents[2]


HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define BIT(n) (1ULL << (n))
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1) & (~0ULL >> (63 - (h))))
#define FIELD_GET(mask, val) (((val) & (mask)) >> __builtin_ctzll(mask))

void *adt = (void *)1;

struct mock_node {
    const char *compat;
    u64 reg0;
    u64 reg2_base;
    u64 reg2_size;
    bool has_mailbox;
    u32 mailbox;
    const char *postoffice;
    const char *using_alias;
};

static struct mock_node cur;

int adt_path_offset_trace(void *a, const char *path, int *trace)
{
    (void)a;
    (void)path;
    trace[0] = 1;
    return 1;
}

int adt_get_reg(void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)a;
    (void)path;
    (void)prop;
    if (idx == 0) {
        *addr = cur.reg0;
        if (size)
            *size = 0x74000;
        return 0;
    }
    if (idx == 2) {
        *addr = cur.reg2_base;
        if (size)
            *size = cur.reg2_size;
        return 0;
    }
    return -1;
}

int adt_first_child_offset(void *a, int node)
{
    (void)a;
    (void)node;
    return 2;
}

bool adt_is_compatible(void *a, int node, const char *compat)
{
    (void)a;
    (void)node;
    return strcmp(cur.compat, compat) == 0;
}

const void *adt_getprop(void *a, int node, const char *name, u32 *lenp)
{
    (void)a;
    (void)node;
    if (!strcmp(name, "msgbox-mailbox-num") && cur.has_mailbox) {
        *lenp = sizeof(cur.mailbox);
        return &cur.mailbox;
    }
    if (!strcmp(name, "msgbox-using-postoffice") && cur.postoffice) {
        *lenp = (u32)strlen(cur.postoffice) + 1;
        return cur.postoffice;
    }
    if (!strcmp(name, "msgbox-using-alias") && cur.using_alias) {
        *lenp = (u32)strlen(cur.using_alias) + 1;
        return cur.using_alias;
    }
    *lenp = 0;
    return NULL;
}

static inline u32 read32(u64 addr) { (void)addr; return 0; }
static inline u64 read64(u64 addr) { (void)addr; return 0; }
static inline void write32(u64 addr, u32 v) { (void)addr; (void)v; }
static inline void write64(u64 addr, u64 v) { (void)addr; (void)v; }
static inline u32 set32(u64 addr, u32 v) { (void)addr; return v; }
static inline u32 clear32(u64 addr, u32 v) { (void)addr; return v; }
static inline int poll32(u64 addr, u32 mask, u32 target, u32 timeout)
{
    (void)addr; (void)mask; (void)target; (void)timeout;
    return 0;
}
static inline u64 timeout_calculate(u32 usec) { return usec; }
static inline bool timeout_expired(u64 deadline) { (void)deadline; return true; }
static inline void dma_rmb(void) {}
static inline void dma_wmb(void) {}
static inline void udelay(u32 us) { (void)us; }
static inline void dc_cvac_range(void *addr, size_t len) { (void)addr; (void)len; }

#include "asc.c"

int main(void)
{
    /* 1. T8152 /arm-io/sep: iop-sep,ascwrap-v8 defaults to mailbox 0, aperture 1, non-alias bank */
    cur = (struct mock_node){
        .compat = "iop-sep,ascwrap-v8",
        .reg0 = 0x28a600000ULL,
        .reg2_base = 0x28a700000ULL,
        .reg2_size = 0x20000ULL,
    };
    asc_dev_t *sep = asc_init("/arm-io/sep");
    assert(sep != NULL);
    assert(asc_is_v8(sep));
    assert(sep->cpu_base == 0x28a600000ULL);
    assert(sep->base == 0x28a710080ULL);
    asc_free(sep);

    /* 2. Standard iop,ascwrap-v8 with alias + postoffice + mailbox 2 */
    cur = (struct mock_node){
        .compat = "iop,ascwrap-v8",
        .reg0 = 0x28a600000ULL,
        .reg2_base = 0x28a700000ULL,
        .reg2_size = 0x20000ULL,
        .has_mailbox = true,
        .mailbox = 2,
        .postoffice = "true",
        .using_alias = "true",
    };
    asc_dev_t *iop = asc_init("/arm-io/smc");
    assert(iop != NULL);
    assert(asc_is_v8(iop));
    assert(iop->base == 0x28a700200ULL);
    asc_free(iop);

    /* 3. Non-v8 SEP (e.g. T8142 iop-sep,ascwrap-v6) keeps legacy base + 0x8000 */
    cur = (struct mock_node){
        .compat = "iop-sep,ascwrap-v6",
        .reg0 = 0x30a600000ULL,
    };
    asc_dev_t *v6 = asc_init("/arm-io/sep");
    assert(v6 != NULL);
    assert(!asc_is_v8(v6));
    assert(v6->base == 0x30a608000ULL);
    asc_free(v6);

    return 0;
}
"""


def test_asc_init_matches_iop_sep_ascwrap_v8(tmp_path):
    inc = tmp_path / "inc"
    inc.mkdir()
    for name in ("adt.h", "malloc.h", "types.h", "utils.h"):
        (inc / name).write_text("/* stub */\n")
    (inc / "string.h").write_text("#include_next <string.h>\n")
    shutil.copy2(REPO / "src/asc.h", inc / "asc.h")
    src = (REPO / "src/asc.c").read_text()
    (tmp_path / "asc.c").write_text(src[: src.index("\nvoid asc_cpu_start(")])
    harness = tmp_path / "test_asc.c"
    harness.write_text(HARNESS)
    exe = tmp_path / "test_asc"
    cc = shutil.which("cc") or "gcc"
    subprocess.run(
        [
            cc,
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            # The truncated asc.c leaves some MMIO stubs unused; clang flags
            # unused static inline functions in the main file, gcc does not.
            "-Wno-unused-function",
            f"-I{inc}",
            str(harness),
            "-o",
            str(exe),
        ],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
