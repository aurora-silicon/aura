# SPDX-License-Identifier: MIT
"""Unit tests for Aura boot hot-path optimizations:

1. ARMv8 SHA-256 hardware block compression (src/sha256_ce.S) and software SHA-256
   (src/sha256.c) against FIPS 180-4 test vectors, boundary lengths, unaligned inputs,
   and AAPCS64 callee-saved SIMD/GP register preservation.
2. Unrolled memcpy128, memset64, and memset32 (src/utils_asm.S) across all lengths,
   non-multiple truncation guards, and minimum required alignments.
3. Consolidated FDT open/pack lifecycle in src/kboot.c (dt_add_legacy_aliases,
   T6050 open-across-prepare/boot, and J614s transactional AOP/ISP updates).
"""
import hashlib
import platform
import shutil
import subprocess
import sys

import pytest

from test_locked_dart_tables import function
from test_smp_timeouts import REPO, host_cc


def aarch64_runner():
    """Return (cc_cmd, run_prefix) for executing aarch64 binaries, or None."""
    if sys.platform != "linux":
        return None
    if platform.machine() in ("aarch64", "arm64"):
        return (host_cc(), [])
    gcc = shutil.which("aarch64-linux-gnu-gcc")
    qemu = shutil.which("qemu-aarch64-static") or shutil.which("qemu-aarch64")
    if gcc and qemu:
        return ([gcc, "-static"], [qemu])
    return None


def test_sha256_c_host_vectors(tmp_path):
    """Host test of src/sha256.c against FIPS 180-4 vectors and boundary lengths."""
    harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ESP_PLAN_HOST 1
#include "sptm_virt_esp_plan.h"

static void check_hex(const char *label, const void *data, size_t len, const char *expected)
{
    u8 out[32];
    char hex[65];
    sha256(data, len, out);
    for (int i = 0; i < 32; i++)
        snprintf(hex + 2 * i, 3, "%02x", out[i]);
    if (strcmp(hex, expected) != 0) {
        fprintf(stderr, "FAIL %s: got %s expected %s\n", label, hex, expected);
        abort();
    }
}

int main(void)
{
    check_hex("empty", "", 0,
              "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    check_hex("abc", "abc", 3,
              "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    check_hex("448bit", "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq", 56,
              "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    check_hex("896bit",
              "abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmno"
              "ijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu",
              112, "cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1");

    u8 *million = malloc(1000000);
    assert(million);
    memset(million, 'a', 1000000);
    check_hex("million_a", million, 1000000,
              "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    free(million);
    return 0;
}
'''
    src = tmp_path / "test_sha256_host.c"
    exe = tmp_path / "test_sha256_host"
    src.write_text(harness)
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
         "-DESP_PLAN_HOST", f"-I{REPO / 'src'}",
         str(src), str(REPO / "src/sha256.c"), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)


def test_sha256_ce_aarch64(tmp_path):
    """Execute src/sha256_ce.S on AArch64 (native or QEMU) and cross-check vs Python hashlib."""
    runner = aarch64_runner()
    if runner is None:
        pytest.skip("no aarch64 execution environment available")
    cc, run_prefix = runner

    lengths = [0, 1, 2, 3, 54, 55, 56, 57, 63, 64, 65, 112, 119, 120, 127, 128, 129, 191, 192,
               255, 256, 513, 1024, 4097]
    expected_rows = []
    for n in lengths:
        data = bytes((i * 131 + 17) & 0xff for i in range(n))
        expected_rows.append(f'    {{{n}, "{hashlib.sha256(data).hexdigest()}"}},')

    harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern void aura_sha256_blocks_ce(uint32_t state[8], const uint8_t *data, size_t blocks);

static void sha256_ce_digest(const uint8_t *data, size_t len, uint8_t out[32])
{
    uint32_t h[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u,
    };
    size_t full = len / 64;
    if (full)
        aura_sha256_blocks_ce(h, data, full);

    size_t rem = len - full * 64;
    uint8_t tail[128];
    memset(tail, 0, sizeof(tail));
    if (rem)
        memcpy(tail, data + full * 64, rem);
    tail[rem] = 0x80;
    size_t tail_blocks = rem < 56 ? 1 : 2;
    uint64_t bits = (uint64_t)len * 8;
    for (int i = 0; i < 8; i++)
        tail[tail_blocks * 64 - 1 - i] = (uint8_t)(bits >> (8 * i));
    aura_sha256_blocks_ce(h, tail, tail_blocks);

    for (int i = 0; i < 8; i++) {
        out[4 * i] = (uint8_t)(h[i] >> 24);
        out[4 * i + 1] = (uint8_t)(h[i] >> 16);
        out[4 * i + 2] = (uint8_t)(h[i] >> 8);
        out[4 * i + 3] = (uint8_t)h[i];
    }
}

static void check_hex(const char *label, const uint8_t *data, size_t len, const char *expected)
{
    uint8_t out[32];
    char hex[65];
    sha256_ce_digest(data, len, out);
    for (int i = 0; i < 32; i++)
        snprintf(hex + 2 * i, 3, "%02x", out[i]);
    if (strcmp(hex, expected) != 0) {
        fprintf(stderr, "FAIL %s: got %s expected %s\n", label, hex, expected);
        abort();
    }
}

static void check_callee_saved_v8_v15(void)
{
    uint64_t before[8] = {
        0x0123456789abcdefULL, 0xfedcba9876543210ULL,
        0x1111222233334444ULL, 0x5555666677778888ULL,
        0x9999aaaabbbbccccULL, 0xddddeeeeffff0000ULL,
        0xa5a55a5aa5a55a5aULL, 0xdeadbeefcafebabeULL,
    };
    uint64_t after[8] = {0};
    uint32_t state[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u,
    };
    uint8_t buf[256];
    memset(buf, 0x5a, sizeof(buf));

    register uint64_t *p_before asm("x19") = before;
    register uint64_t *p_after asm("x20") = after;
    register uint32_t *p_state asm("x21") = state;
    register uint8_t *p_buf asm("x22") = buf;

    __asm__ volatile(
        "ldp d8,  d9,  [%[b], #0]\n"
        "ldp d10, d11, [%[b], #16]\n"
        "ldp d12, d13, [%[b], #32]\n"
        "ldp d14, d15, [%[b], #48]\n"
        "mov x0, %[s]\n"
        "mov x1, %[d]\n"
        "mov x2, #4\n"
        "bl aura_sha256_blocks_ce\n"
        "stp d8,  d9,  [%[a], #0]\n"
        "stp d10, d11, [%[a], #16]\n"
        "stp d12, d13, [%[a], #32]\n"
        "stp d14, d15, [%[a], #48]\n"
        :
        : [b] "r"(p_before), [a] "r"(p_after), [s] "r"(p_state), [d] "r"(p_buf)
        : "x0", "x1", "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17", "x30",
          "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
          "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
          "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31",
          "cc", "memory");
    assert(memcmp(before, after, sizeof(before)) == 0);
}

int main(void)
{
    /* blocks == 0 must be a no-op */
    uint32_t st[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint32_t st_orig[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    aura_sha256_blocks_ce(st, NULL, 0);
    assert(memcmp(st, st_orig, sizeof(st)) == 0);

    /* FIPS 180-4 vectors */
    check_hex("empty", (const uint8_t *)"", 0,
              "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    check_hex("abc", (const uint8_t *)"abc", 3,
              "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    check_hex("448bit", (const uint8_t *)"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq", 56,
              "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    check_hex("896bit",
              (const uint8_t *)"abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmno"
                               "ijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu",
              112, "cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1");

    uint8_t *million = malloc(1000000);
    assert(million);
    memset(million, 'a', 1000000);
    check_hex("million_a", million, 1000000,
              "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    free(million);

    /* Pattern vectors across boundary lengths and unaligned offsets 0..15 */
    static const struct { size_t len; const char *hex; } cases[] = {
''' + "\n".join(expected_rows) + r'''
    };
    uint8_t raw[4097 + 16];
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        size_t n = cases[c].len;
        for (size_t off = 0; off < 16; off++) {
            for (size_t i = 0; i < n; i++)
                raw[off + i] = (uint8_t)((i * 131 + 17) & 0xff);
            check_hex("pattern", raw + off, n, cases[c].hex);
        }
    }

    check_callee_saved_v8_v15();
    return 0;
}
'''
    src = tmp_path / "test_sha256_ce.c"
    exe = tmp_path / "test_sha256_ce"
    src.write_text(harness)
    subprocess.run(
        [*cc, "-O2", "-Wall", "-Wextra", "-Werror", "-march=armv8.2-a",
         str(src), str(REPO / "src/sha256_ce.S"), "-o", str(exe)],
        check=True,
    )
    subprocess.run([*run_prefix, str(exe)], check=True)


def test_utils_asm_memcpy_memset_aarch64(tmp_path):
    """Test unrolled memcpy128, memset64, and memset32 on AArch64 (native or QEMU)."""
    runner = aarch64_runner()
    if runner is None:
        pytest.skip("no aarch64 execution environment available")
    cc, run_prefix = runner

    harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

extern void memcpy128(void *dst, void *src, size_t size);
extern void memset64(void *dst, uint64_t value, size_t size);
extern void memset32(void *dst, uint32_t value, size_t size);

static void test_memcpy128(void)
{
    static uint8_t src[4352] __attribute__((aligned(64)));
    static uint8_t dst[4352] __attribute__((aligned(64)));
    for (size_t i = 0; i < sizeof(src); i++)
        src[i] = (uint8_t)((i * 73 + 19) & 0xff);

    size_t sizes[325];
    size_t n = 0;
    for (size_t s = 0; s <= 320; s++)
        sizes[n++] = s;
    sizes[n++] = 4096;
    sizes[n++] = 4112;
    sizes[n++] = 4128;
    sizes[n++] = 4144;

    for (size_t k = 0; k < n; k++) {
        size_t sz = sizes[k];
        size_t copied = sz & ~(size_t)15;
        memset(dst, 0xee, sizeof(dst));
        memcpy128(dst + 16, src + 32, sz);
        /* Guard bytes before destination */
        for (size_t i = 0; i < 16; i++)
            assert(dst[i] == 0xee);
        /* Copied bytes */
        assert(memcmp(dst + 16, src + 32, copied) == 0);
        /* Guard bytes after truncated tail */
        for (size_t i = 16 + copied; i < 16 + copied + 64; i++)
            assert(dst[i] == 0xee);
    }
}

static void test_memset64(void)
{
    static uint8_t buf[512] __attribute__((aligned(64)));
    const uint64_t pat = 0x0123456789abcdefULL;

    for (size_t off = 8; off <= 24; off += 8) {
        for (size_t sz = 0; sz <= 260; sz++) {
            size_t written = sz & ~(size_t)7;
            memset(buf, 0xdd, sizeof(buf));
            memset64(buf + off, pat, sz);
            for (size_t i = 0; i < off; i++)
                assert(buf[i] == 0xdd);
            for (size_t i = 0; i < written; i += 8) {
                uint64_t got;
                memcpy(&got, buf + off + i, 8);
                assert(got == pat);
            }
            for (size_t i = off + written; i < off + written + 32; i++)
                assert(buf[i] == 0xdd);
        }
    }
}

static void test_memset32(void)
{
    static uint8_t buf[512] __attribute__((aligned(64)));
    const uint32_t pat = 0xdeadbeefU;

    for (size_t off = 4; off <= 20; off += 4) {
        for (size_t sz = 0; sz <= 260; sz++) {
            size_t written = sz & ~(size_t)3;
            memset(buf, 0xcc, sizeof(buf));
            memset32(buf + off, pat, sz);
            for (size_t i = 0; i < off; i++)
                assert(buf[i] == 0xcc);
            for (size_t i = 0; i < written; i += 4) {
                uint32_t got;
                memcpy(&got, buf + off + i, 4);
                assert(got == pat);
            }
            for (size_t i = off + written; i < off + written + 32; i++)
                assert(buf[i] == 0xcc);
        }
    }
}

int main(void)
{
    test_memcpy128();
    test_memset64();
    test_memset32();
    return 0;
}
'''
    src = tmp_path / "test_utils_asm.c"
    exe = tmp_path / "test_utils_asm"
    src.write_text(harness)
    # Assemble only the memcpy/memset functions from src/utils_asm.S (strip smp_kernel_park's
    # mmu_disable external reference so the test links standalone).
    asm_full = (REPO / "src/utils_asm.S").read_text()
    asm_cut = asm_full[:asm_full.index(".globl smp_kernel_park")]
    asm_file = tmp_path / "utils_asm_cut.S"
    asm_file.write_text(asm_cut)
    subprocess.run(
        [*cc, "-O2", "-Wall", "-Wextra", "-Werror", "-march=armv8.2-a",
         f"-I{REPO / 'src'}", str(src), str(asm_file), "-o", str(exe)],
        check=True,
    )
    subprocess.run([*run_prefix, str(exe)], check=True)


def test_kboot_fdt_open_pack_consolidation(tmp_path):
    """Verify kboot.c eliminates redundant FDT open/pack cycles cleanly."""
    kboot = (REPO / "src/kboot.c").read_text()

    start = kboot.index("static void dt_add_legacy_aliases(void)\n{")
    aliases = kboot[start:kboot.index("\n}\n", start) + 3]
    assert "fdt_open_into" not in aliases
    assert "fdt_pack" not in aliases

    t8152_prep = function(kboot, "dt_prepare_t8152")
    assert t8152_prep.index("dt_add_legacy_aliases();") < t8152_prep.index("fdt_pack(dt)")
    t8152_boot = function(kboot, "kboot_boot_t8152")
    assert "dt_add_legacy_aliases" not in t8152_boot

    prepare = function(kboot, "kboot_prepare_dt")
    assert prepare.index("dt_add_legacy_aliases();") < prepare.index("fdt_pack(dt)")
    assert "chip_id != T8140 && chip_id != T6050 && fdt_pack(dt)" in prepare

    boot = function(kboot, "kboot_boot")
    assert "dt_add_legacy_aliases" not in boot
    # T6050 must run pcie_t6050_handoff_fdt() while dt is already open, then pack once.
    t6050_idx = boot.index("pcie_t6050_handoff_fdt(dt)")
    t6050_snippet = boot[t6050_idx - 80:t6050_idx + 320]
    assert "fdt_open_into" not in t6050_snippet
    assert "fdt_pack(dt)" in t6050_snippet
    assert "dt_remain < SZ_16K" in t6050_snippet

    # J614s transactional AOP/ISP block must keep dt packed and copy only packed fdt_totalsize.
    j614s_start = boot.index('adt_is_compatible(adt, 0, "J614sAP")')
    j614s_end = boot.index("free(aop_tree);", j614s_start) + len("free(aop_tree);")
    j614s = boot[j614s_start:j614s_end]
    assert "memcpy(dt, aop_tree, fdt_totalsize(aop_tree));" in j614s
    assert "memcpy(dt, aop_tree, dt_bufsize);" not in j614s

    # Execute the extracted J614s transactional block on real libfdt trees across all 4
    # pass/fail combinations of AOP and ISP.
    j614s_body = boot[boot.index("if (chip_id == T6040 && board_id == 4"):boot.index("    printf(\"Setting SMP mode to WFE")]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt/libfdt.h"

#define T6040 0x6040
static int chip_id = T6040, board_id = 4;
static void *adt = (void *)1;
static void *dt;
static int dt_bufsize = 8192;
static bool aop_should_ok, isp_should_ok;

static bool adt_is_compatible(void *a, int n, const char *c)
{
    (void)a; (void)n; (void)c;
    return true;
}
static bool dapf_j614s_aop_ready(void) { return aop_should_ok; }
static bool dapf_j614s_isp_ready(void) { return isp_should_ok; }

static int dt_finish_j614s_aop(void *tree, bool ready)
{
    int n = fdt_node_offset_by_compatible(tree, -1, "apple,t6041-aop");
    assert(n >= 0);
    /* Mutate the staging tree even on failure to verify transactional rollback. */
    assert(!fdt_setprop_string(tree, n, "staged-marker", "aop"));
    if (!ready)
        return -1;
    return fdt_setprop_string(tree, n, "status", "okay");
}

static int dt_finish_j614s_isp(bool ready)
{
    int n = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-isp");
    assert(n >= 0);
    assert(!fdt_setprop_string(dt, n, "staged-marker", "isp"));
    if (!ready)
        return -1;
    return fdt_setprop_string(dt, n, "status", "okay");
}

static int run_j614s(void)
{
''' + j614s_body + r'''
    return 0;
}

static void build_tree(void *buf, int cap)
{
    assert(!fdt_create_empty_tree(buf, cap));
    assert(!fdt_setprop_string(buf, 0, "compatible", "apple,j614s"));
    int aop = fdt_add_subnode(buf, 0, "aop");
    assert(aop >= 0);
    assert(!fdt_setprop_string(buf, aop, "compatible", "apple,t6041-aop"));
    assert(!fdt_setprop_string(buf, aop, "status", "okay"));
    int isp = fdt_add_subnode(buf, 0, "isp");
    assert(isp >= 0);
    assert(!fdt_setprop_string(buf, isp, "compatible", "apple,t6041-isp"));
    assert(!fdt_setprop_string(buf, isp, "status", "okay"));
    assert(!fdt_pack(buf));
}

int main(void)
{
    dt = malloc(dt_bufsize);
    assert(dt);

    for (int a = 0; a <= 1; a++) {
        for (int i = 0; i <= 1; i++) {
            aop_should_ok = a != 0;
            isp_should_ok = i != 0;
            build_tree(dt, dt_bufsize);
            assert(run_j614s() == 0);
            /* Tree must remain packed (< dt_bufsize) and valid. */
            assert(fdt_check_header(dt) == 0);
            assert(fdt_totalsize(dt) < (uint32_t)dt_bufsize);

            int aop = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-aop");
            int isp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-isp");
            assert(aop >= 0 && isp >= 0);
            assert(strcmp(fdt_getprop(dt, aop, "status", NULL), a ? "okay" : "disabled") == 0);
            assert(strcmp(fdt_getprop(dt, isp, "status", NULL), i ? "okay" : "disabled") == 0);
            assert((fdt_getprop(dt, aop, "staged-marker", NULL) != NULL) == (a != 0));
            assert((fdt_getprop(dt, isp, "staged-marker", NULL) != NULL) == (i != 0));
        }
    }
    free(dt);
    return 0;
}
'''
    src = tmp_path / "test_j614s_fdt.c"
    exe = tmp_path / "test_j614s_fdt"
    src.write_text(harness)
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-Wall", "-Wextra", "-Werror",
         f"-I{REPO / 'src'}", str(src),
         str(REPO / "src/libfdt/fdt.c"), str(REPO / "src/libfdt/fdt_ro.c"),
         str(REPO / "src/libfdt/fdt_rw.c"), str(REPO / "src/libfdt/fdt_wip.c"),
         str(REPO / "src/libfdt/fdt_sw.c"),
         str(REPO / "src/libfdt/fdt_empty_tree.c"), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
