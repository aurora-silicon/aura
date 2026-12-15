# SPDX-License-Identifier: MIT
"""Host regression tests for cache range maintenance and ARMv8 I/D-cache barriers."""

import os
from pathlib import Path
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
ASAN_CFLAGS = [
    "-std=gnu11",
    "-DESP_STAGE2",
    "-O1",
    "-g",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-fsanitize=address,undefined",
    "-fno-omit-frame-pointer",
    "-fno-sanitize-recover=undefined",
]


def _extract_fn(source: str, signature: str) -> str:
    pos = 0
    while True:
        start = source.index(signature, pos)
        close = source.index(")", start)
        tail = source[close + 1:].lstrip()
        if tail.startswith("{"):
            end = source.index("\n}", close) + 2
            return source[start:end]
        pos = close + 1


def _run_asan(binary: Path) -> None:
    env = dict(os.environ)
    env.setdefault("ASAN_OPTIONS", "detect_leaks=0")
    subprocess.run([str(binary)], check=True, env=env)


def test_cache_range_ops_host(tmp_path):
    memory = (REPO / "src/memory.c").read_text()
    start = memory.index("#define CACHE_LINE_SIZE")
    end = memory.index("extern u8 _stack_top[];", start)
    (tmp_path / "cache_range_ops.inc").write_text(memory[start:end])

    binary = tmp_path / "cache-range-host"
    subprocess.run(
        [*host_cc(), *ASAN_CFLAGS, f"-I{tmp_path}", f"-I{REPO / 'src'}",
         str(REPO / "tests/cache_range_host.c"), "-o", str(binary)],
        check=True,
    )
    _run_asan(binary)


def test_t8142_reset_vector_id_barrier(tmp_path):
    smp = (REPO / "src/smp.c").read_text()
    fn = _extract_fn(smp, "static bool t8142_prepare_reset_vector(")

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* Match the AArch64 firmware ABI for %lx even on Darwin hosts. */
typedef unsigned long u64;
_Static_assert(sizeof(u64) == sizeof(uint64_t), "u64 must be 64 bits");
typedef uint32_t u32;

#define RVBAR_ADDR      (~0x3fffULL)
#define MAIR_IDX_NORMAL 0
#define PERM_RWX        0
#define PERM_RX_EL0     1
#define PERM_RW         2
#define PERM_RX         3

static u32 fake_image[0x2000] __attribute__((aligned(0x4000)));
static char *_base = (char *)fake_image;
static char *_vectors_start = (char *)&fake_image[0x1000];

static const char *log_ops[16];
static size_t log_len;

static void record(const char *op)
{
    assert(log_len < sizeof(log_ops) / sizeof(log_ops[0]));
    log_ops[log_len++] = op;
}

static u32 read32(u64 addr)
{
    u32 v;
    memcpy(&v, (const void *)(uintptr_t)addr, sizeof(v));
    return v;
}

static void write32(u64 addr, u32 v)
{
    memcpy((void *)(uintptr_t)addr, &v, sizeof(v));
}

static bool mmu_active(void) { return true; }

static void mmu_add_mapping(u64 from, u64 to, size_t size, int attr, u64 perms)
{
    (void)from;
    (void)to;
    (void)size;
    (void)attr;
    (void)perms;
}

static void dc_cvac_range(void *addr, size_t len)
{
    (void)addr;
    (void)len;
    record("dc_cvac");
}

static void ic_ivau_range(void *addr, size_t len)
{
    (void)addr;
    (void)len;
    record("ic_ivau");
}

#define sysop(op) record(op)
''' + fn + r'''

int main(void)
{
    /* Align the simulated Mach-O load base to 16 KiB inside fake_image. */
    uintptr_t aligned = ((uintptr_t)fake_image + 0x3fffU) & ~(uintptr_t)0x3fffU;
    assert(aligned + 0x4000U <= (uintptr_t)(fake_image + 0x2000));
    _base = (char *)aligned;
    _vectors_start = _base + 0x4000;
    write32((u64)(uintptr_t)_base, 0xfeedfacfU);

    assert(t8142_prepare_reset_vector((u64)(uintptr_t)_base));
    assert(log_len == 5);
    assert(strcmp(log_ops[0], "dc_cvac") == 0);
    assert(strcmp(log_ops[1], "dsb sy") == 0);
    assert(strcmp(log_ops[2], "ic_ivau") == 0);
    assert(strcmp(log_ops[3], "dsb sy") == 0);
    assert(strcmp(log_ops[4], "isb") == 0);
    return 0;
}
'''
    binary = tmp_path / "t8142-barrier-host"
    subprocess.run(
        [*host_cc(), *ASAN_CFLAGS, "-x", "c", "-", "-o", str(binary)],
        input=harness,
        text=True,
        check=True,
    )
    _run_asan(binary)


def test_ctxr_exec_probe_id_barrier(tmp_path):
    source = (REPO / "src/ctxr_exec.c").read_text()
    header = (REPO / "src/ctxr_exec.h").read_text()
    ranges = header[header.index("enum ctxr_range {"):
                    header.index("};", header.index("enum ctxr_range {")) + 2]
    start = source.index("bool ctxr_range(")
    end = source.index("\n}\n", source.index("bool ctxr_exec_confined(void)")) + 3
    body = ranges + "\n" + source[start:end]

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint64_t u64;
typedef uint32_t u32;

#define MAX_CPUS    4
#define SZ_4K       4096
#define SZ_16K      16384
#define SMP_TIMEOUT -2

enum exc_guard_t {
    GUARD_OFF = 0,
    GUARD_SKIP,
    GUARD_MARK,
    GUARD_RETURN,
    GUARD_TYPE_MASK = 0xff,
    GUARD_SILENT = 0x100,
};

static volatile int exc_guard, exc_count;
static volatile u64 exc_last_esr;
static int boot_cpu_idx;
static u64 SYS_IMP_APL_CTXR_D_LWR_EL1, SYS_IMP_APL_CTXR_D_UPR_EL1;
static u64 SYS_IMP_APL_CTXR_A_LWR_EL1, SYS_IMP_APL_CTXR_A_UPR_EL1;
static u64 SYS_IMP_APL_CTXR_B_LWR_EL1, SYS_IMP_APL_CTXR_B_UPR_EL1;
static u64 SYS_IMP_APL_CTXR_C_LWR_EL1, SYS_IMP_APL_CTXR_C_UPR_EL1;
static u64 SYS_IMP_APL_CTRR_C_LWR_EL1, SYS_IMP_APL_CTRR_C_UPR_EL1;
static u64 SYS_IMP_APL_CTRR_D_LWR_EL1, SYS_IMP_APL_CTRR_D_UPR_EL1;
#define SYS_IMP_APL_ACC_CTXR_A_CTL_EL2 0ULL
#define SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 0ULL
#define SYS_IMP_APL_ACC_CTXR_C_CTL_EL2 0ULL
#define SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 0ULL

static const char *log_ops[16];
static size_t log_len;

static void record(const char *op)
{
    assert(log_len < sizeof(log_ops) / sizeof(log_ops[0]));
    log_ops[log_len++] = op;
}

static bool in_el2(void) { return true; }
static const char *ctxr_exec_problem(void) { return NULL; }
static bool smp_is_alive(int cpu) { return cpu == 1; }
static void *memalign(size_t a, size_t s) { return aligned_alloc(a, s); }
static void fb_set_active(bool active) { (void)active; }

static void dc_cvau_range(void *p, size_t s)
{
    (void)p;
    (void)s;
    record("dc_cvau");
}

static void ic_ivau_range(void *p, size_t s)
{
    (void)p;
    (void)s;
    record("ic_ivau");
}

static int smp_call1(int cpu, void *fn, u64 arg)
{
    (void)cpu;
    (void)fn;
    (void)arg;
    record("smp_call1");
    return 0;
}

static int smp_wait_timed(int cpu, u64 *ret, u32 timeout_ms)
{
    (void)cpu;
    (void)timeout_ms;
    *ret = 1;
    return 0;
}

static void test_printf(const char *fmt, ...)
{
    (void)fmt;
}

#define mrs(reg)  (reg)
#define sysop(op) record(op)
#define printf    test_printf
''' + body + r'''
#undef printf

int main(void)
{
    assert(!ctxr_exec_confined());
    assert(probe_stuck_cpu < 0);
    /* First two ops are D-cache clean + dsb ish, then I-cache invalidate + dsb ish + isb before call. */
    assert(log_len == 6);
    assert(strcmp(log_ops[0], "dc_cvau") == 0);
    assert(strcmp(log_ops[1], "dsb ish") == 0);
    assert(strcmp(log_ops[2], "ic_ivau") == 0);
    assert(strcmp(log_ops[3], "dsb ish") == 0);
    assert(strcmp(log_ops[4], "isb") == 0);
    assert(strcmp(log_ops[5], "smp_call1") == 0);
    return 0;
}
'''
    binary = tmp_path / "ctxr-barrier-host"
    subprocess.run(
        [*host_cc(), *ASAN_CFLAGS, "-Wno-unused-function", "-x", "c", "-", "-o", str(binary)],
        input=harness,
        text=True,
        check=True,
    )
    _run_asan(binary)
