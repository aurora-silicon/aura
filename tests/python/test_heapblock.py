# SPDX-License-Identifier: MIT
"""Host tests for the bump allocator (src/heapblock.c).

The production heapblock.c is compiled unchanged against small host stand-ins
for aura's headers, then driven through normal allocations, alignment and size
overflow edge cases, zero/non-power-of-two alignments, limit enforcement, and
heapblock_raise_base() bounds.
"""
from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]

STUBS = {
    "types.h": r'''
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint64_t u64;
''',
    "assert.h": r'''
#pragma once
_Noreturn void __assert_fail(const char *assertion, const char *file, unsigned int line,
                             const char *function);
#define assert(expr) ((expr) ? (void)0 : __assert_fail(#expr, __FILE__, __LINE__, __func__))
''',
    "sptm_virt.h": r'''
#pragma once
#include "types.h"
bool sptm_virt_heap_window(u64 *base, u64 *limit);
''',
    "xnuboot.h": r'''
#pragma once
#include "types.h"
struct boot_args {
    u64 top_of_kernel_data;
};
extern struct boot_args cur_boot_args;
''',
    "utils.h": r'''
#pragma once
#include <stdio.h>
#include "types.h"
#define AURA_XTEXT
static inline int stub_printf(const char *fmt, ...)
{
    (void)fmt;
    return 0;
}
#define printf stub_printf
_Noreturn void panic(const char *fmt, ...);
''',
}

HARNESS = r'''
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "heapblock.h"
#include "sptm_virt.h"
#include "xnuboot.h"

struct boot_args cur_boot_args;

static bool fake_sptm_window;
static u64 fake_sptm_base;
static u64 fake_sptm_limit;

bool sptm_virt_heap_window(u64 *base, u64 *limit)
{
    if (!fake_sptm_window)
        return false;
    *base = fake_sptm_base;
    *limit = fake_sptm_limit;
    return true;
}

static jmp_buf trap_jmp;
static int trap_armed;
static int trap_kind; /* 1 = panic, 2 = assert */

_Noreturn void panic(const char *fmt, ...)
{
    if (trap_armed) {
        trap_kind = 1;
        longjmp(trap_jmp, 1);
    }
    fprintf(stderr, "unexpected panic: %s\n", fmt);
    abort();
}

_Noreturn void __assert_fail(const char *assertion, const char *file, unsigned int line,
                             const char *function)
{
    if (trap_armed) {
        trap_kind = 2;
        longjmp(trap_jmp, 2);
    }
    fprintf(stderr, "unexpected assert: %s at %s:%u (%s)\n", assertion, file, line, function);
    abort();
}

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            fprintf(stderr, "CHECK failed at line %d: %s\n", __LINE__, #cond);                     \
            abort();                                                                               \
        }                                                                                          \
    } while (0)

#define EXPECT_TRAP(expected_kind, stmt)                                                           \
    do {                                                                                           \
        trap_kind = 0;                                                                             \
        trap_armed = 1;                                                                            \
        int _r = setjmp(trap_jmp);                                                                 \
        if (!_r) {                                                                                 \
            stmt;                                                                                  \
            trap_armed = 0;                                                                        \
            fprintf(stderr, "expected trap (%d) did not trigger at line %d: %s\n",                 \
                    (expected_kind), __LINE__, #stmt);                                             \
            abort();                                                                               \
        }                                                                                          \
        trap_armed = 0;                                                                            \
        CHECK(_r == (expected_kind));                                                              \
    } while (0)

static void reset_heap(uintptr_t base, uintptr_t limit)
{
    fake_sptm_window = false;
    cur_boot_args.top_of_kernel_data = base;
    heapblock_set_limit(NULL);
    heapblock_init();
    heapblock_set_limit((void *)limit);
}

static void test_uninitialized_raise_base(void)
{
    /* Before heapblock_init(), heap_base is NULL and raise_base must refuse. */
    CHECK(!heapblock_raise_base(0x10000));
    CHECK(heapblock_high_water() == 0);
}

static void test_normal_and_limit(void)
{
    const uintptr_t base = 0x100000000ULL;
    const uintptr_t limit = base + 0x100000ULL;

    reset_heap(base + 13, limit);
    CHECK(heapblock_high_water() == base + 64);
    CHECK(heapblock_limit() == limit);

    /* Unaligned (align=1) and aligned allocations */
    void *p1 = heapblock_alloc_aligned(17, 1);
    CHECK((uintptr_t)p1 == base + 64);
    CHECK(heapblock_high_water() == base + 81);

    /* Zero-byte peek aligns base without reserving extra bytes */
    void *p2 = heapblock_alloc_aligned(0, 4096);
    CHECK((uintptr_t)p2 == base + 4096);
    CHECK(heapblock_high_water() == base + 4096);

    /* Default 64-byte alignment */
    void *p3 = heapblock_alloc(128);
    CHECK((uintptr_t)p3 == base + 4096);
    CHECK(heapblock_high_water() == base + 4096 + 128);

    /* Exact allocation up to limit succeeds */
    size_t rem = limit - heapblock_high_water();
    void *p4 = heapblock_alloc_aligned(rem, 1);
    CHECK((uintptr_t)p4 == base + 4096 + 128);
    CHECK(heapblock_high_water() == limit);

    /* Zero-byte allocation exactly at limit succeeds */
    void *p5 = heapblock_alloc_aligned(0, 1);
    CHECK((uintptr_t)p5 == limit);

    /* 1 more byte panics and leaves heap_base intact */
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned(1, 1));
    CHECK(heapblock_high_water() == limit);
}

static void test_sptm_init_and_malloc_fits(void)
{
    const uintptr_t base = 0x200000000ULL;
    const uintptr_t limit = base + 0x100000ULL; /* 1 MiB */

    heapblock_set_limit(NULL);
    fake_sptm_window = true;
    fake_sptm_base = base + 1;
    fake_sptm_limit = limit;
    heapblock_init();

#ifdef ESP_STAGE2
    CHECK(heapblock_start() == base + 64);
#endif
    CHECK(heapblock_high_water() == base + 64);
    CHECK(heapblock_limit() == limit);
    CHECK(heapblock_malloc_fits(limit - (base + 64) - 256 * 1024));
    CHECK(!heapblock_malloc_fits(limit - (base + 64) - 256 * 1024 + 1));
    fake_sptm_window = false;
}

static void test_invalid_align(void)
{
    const uintptr_t base = 0x100000000ULL;
    const uintptr_t limit = base + 0x100000ULL;

    reset_heap(base, limit);

    /* align == 0 must assert and never wrap or reset heap_base to NULL */
    EXPECT_TRAP(2, (void)heapblock_alloc_aligned(64, 0));
    CHECK(heapblock_high_water() == base);

    /* Non-power-of-two alignments must assert */
    EXPECT_TRAP(2, (void)heapblock_alloc_aligned(64, 3));
    EXPECT_TRAP(2, (void)heapblock_alloc_aligned(64, 48));
    CHECK(heapblock_high_water() == base);
}

static void test_align_and_size_overflow(void)
{
    /* Alignment wraparound near UINTPTR_MAX */
    reset_heap(0x100000000ULL, 0);
    CHECK(heapblock_raise_base(UINTPTR_MAX - 15));
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned(0, 64));
    CHECK(heapblock_high_water() == UINTPTR_MAX - 15);

    /* Exact high-bit alignment boundary: aligned base succeeds, base+1 overflows */
    reset_heap(0x100000000ULL, 0);
    const uintptr_t high_bit = (uintptr_t)1ULL << 63;
    CHECK(heapblock_raise_base(high_bit));
    void *p = heapblock_alloc_aligned(0, high_bit);
    CHECK((uintptr_t)p == high_bit);

    CHECK(heapblock_raise_base(high_bit + 1));
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned(0, high_bit));
    CHECK(heapblock_high_water() == high_bit + 1);

    /* Size wraparound WITH heap_limit must panic rather than bypass the limit */
    const uintptr_t base = 0x100000000ULL;
    const uintptr_t limit = base + 0x100000ULL;
    reset_heap(base, limit);
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned(SIZE_MAX, 64));
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned((size_t)(0ULL - base), 64));
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned((size_t)(0ULL - base + 0x1000ULL), 64));
    CHECK(heapblock_high_water() == base);

    /* Size wraparound WITHOUT heap_limit must also panic */
    reset_heap(base, 0);
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned(SIZE_MAX, 64));
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned((size_t)(UINTPTR_MAX - base + 1), 64));
    CHECK(heapblock_high_water() == base);
}

static void test_align_past_limit_and_below_base_limit(void)
{
    const uintptr_t base = 0x100000000ULL;
    const uintptr_t limit = base + 0x1020ULL;

    /* Aligning block past heap_limit with size == 0 must panic, not underflow */
    reset_heap(base, limit);
    CHECK(heapblock_raise_base(limit - 8));
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned(0, 64));
    CHECK(heapblock_high_water() == limit - 8);

    /* Setting limit below heap_base must not trigger UB, and any alloc must panic */
    heapblock_set_limit((void *)(base - 0x1000ULL));
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned(0, 1));
    EXPECT_TRAP(1, (void)heapblock_alloc_aligned(16, 16));
    CHECK(!heapblock_malloc_fits(0));
}

static void test_raise_base_bounds(void)
{
    const uintptr_t base = 0x100000000ULL;
    const uintptr_t limit = base + 0x100000ULL;

    reset_heap(base, limit);

    /* Cannot move backwards */
    CHECK(!heapblock_raise_base(base - 1));
    CHECK(heapblock_high_water() == base);

    /* Cannot move past heap_limit */
    CHECK(!heapblock_raise_base(limit + 1));
    CHECK(heapblock_high_water() == base);

    /* Can raise up to and including heap_limit */
    CHECK(heapblock_raise_base(base + 0x2000ULL));
    CHECK(heapblock_high_water() == base + 0x2000ULL);
    CHECK(heapblock_raise_base(limit));
    CHECK(heapblock_high_water() == limit);

    /* Without heap_limit, raising to any higher address succeeds */
    heapblock_set_limit(NULL);
    CHECK(heapblock_raise_base(limit + 0x10000ULL));
    CHECK(heapblock_high_water() == limit + 0x10000ULL);
}

int main(int argc, char **argv)
{
    const char *which = argc > 1 ? argv[1] : "all";
    if (!strcmp(which, "uninitialized") || !strcmp(which, "all"))
        test_uninitialized_raise_base();
    if (!strcmp(which, "normal") || !strcmp(which, "all"))
        test_normal_and_limit();
    if (!strcmp(which, "sptm") || !strcmp(which, "all"))
        test_sptm_init_and_malloc_fits();
    if (!strcmp(which, "invalid_align") || !strcmp(which, "all"))
        test_invalid_align();
    if (!strcmp(which, "overflow") || !strcmp(which, "all"))
        test_align_and_size_overflow();
    if (!strcmp(which, "past_limit") || !strcmp(which, "all"))
        test_align_past_limit_and_below_base_limit();
    if (!strcmp(which, "raise_base") || !strcmp(which, "all"))
        test_raise_base_bounds();
    puts("heapblock: ok");
    return 0;
}
'''


def build(tmp_path, extra_flags=()):
    build_dir = tmp_path / "build"
    build_dir.mkdir(exist_ok=True)
    (build_dir / "build_cfg.h").write_text("")
    src_dir = tmp_path / "src"
    src_dir.mkdir(exist_ok=True)
    inc = tmp_path / "inc"
    inc.mkdir(exist_ok=True)
    for name, text in STUBS.items():
        (inc / name).write_text(text)
    (src_dir / "heapblock.h").write_text((ROOT / "src/heapblock.h").read_text())
    (src_dir / "heapblock.c").write_text((ROOT / "src/heapblock.c").read_text())
    (tmp_path / "harness.c").write_text(HARNESS)
    binary = tmp_path / "heapblock-host"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         *extra_flags, "-I", str(inc), "-I", str(src_dir),
         str(src_dir / "heapblock.c"), str(tmp_path / "harness.c"), "-o", str(binary)],
        check=True,
    )
    return binary


@pytest.mark.parametrize(
    "case",
    ["uninitialized", "normal", "sptm", "invalid_align", "overflow", "past_limit", "raise_base"],
)
def test_heapblock_case(tmp_path, case):
    result = subprocess.run([str(build(tmp_path)), case], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "heapblock: ok" in result.stdout


def test_heapblock_esp_stage2(tmp_path):
    result = subprocess.run([str(build(tmp_path, ("-DESP_STAGE2",))), "all"], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "heapblock: ok" in result.stdout
