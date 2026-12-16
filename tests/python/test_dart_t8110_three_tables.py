# SPDX-License-Identifier: MIT
# Host test for dart_t8110_use_three_tables() (src/dart.c), the helper the T8142
# EL2 PMP bring-up (src/hv/windows/hv_pmp_t8142.c) uses to put a freshly taken
# dart-pmp stream on a three-table walk.
#
# METHOD: actual-body. The function body and the constants it uses are extracted
#   verbatim from src/dart.c (brace matched) and compiled against a stand-in
#   dart_dev_t whose registers are a plain array, so the test runs on any host
#   with a C compiler (Linux, macOS, Windows). It skips if there is none.
#
# Checked:
#   - refusals: NULL, failed, locked, keep, not T8110, already three-table, no
#     L1 root, any valid PTE in the root (first or last slot). A refusal writes
#     no register and changes no state.
#   - success: TCR = TRANSLATE_ENABLE | FOUR_LEVEL at the stream's TCR offset,
#     exactly one register write, one TLB invalidate, vm_base masked to 42 bits.
#   - a TLB invalidate that fails the DART makes the call return -1.
#   - mutants: each check above is load-bearing (the suite fails without it).

import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import pytest

ROOT = Path(os.environ.get("AURA_SOURCE", Path(__file__).resolve().parents[2]))
DART_C = ROOT / "src" / "dart.c"
CC = os.environ.get("CC") or shutil.which("cc") or shutil.which("clang") or shutil.which("gcc")
EXE = ".exe" if os.name == "nt" else ""

DEFINES = (
    "DART_PTE_VALID",
    "DART_T8110_TCR_FOUR_LEVEL",
    "DART_T8110_TCR_TRANSLATE_ENABLE",
    "DART_THREE_TABLE_IOVA_MASK",
    "DART_TCR",
)


def _brace_body(text, start):
    i = text.index("{", start)
    depth = 0
    for j in range(i, len(text)):
        if text[j] == "{":
            depth += 1
        elif text[j] == "}":
            depth -= 1
            if depth == 0:
                return text[i:j + 1]
    raise RuntimeError("unbalanced braces")


def _extract(source):
    lines = []
    for name in DEFINES:
        m = re.search(r"^#define\s+%s\b.*$" % re.escape(name), source, re.M)
        assert m, "%s not found in src/dart.c" % name
        lines.append(m.group(0))
    m = re.search(r"^int dart_t8110_use_three_tables\(dart_dev_t \*dart\)\s*", source, re.M)
    assert m, "dart_t8110_use_three_tables() not found in src/dart.c"
    body = "int dart_t8110_use_three_tables(dart_dev_t *dart)\n" + _brace_body(source, m.start())
    return "\n".join(lines) + "\n", body


HARNESS = r"""
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint64_t u64;
typedef uint32_t u32;
typedef uint8_t u8;
#define BIT(x) (1ULL << (x))
#define GENMASK(h, l) (((~0ULL) << (l)) & (~0ULL >> (63 - (h))))
#define SZ_16K 16384

enum dart_type_t { DART_T8020, DART_T8110, DART_T6000 };
typedef struct dart_dev dart_dev_t;
struct dart_params {
    u32 tcr_off;
    void (*tlb_invalidate)(dart_dev_t *dart);
};
struct dart_dev {
    uintptr_t regs;
    u8 device;
    enum dart_type_t type;
    bool failed, locked, keep, three_tables;
    u64 vm_base;
    const struct dart_params *params;
    u64 *l1[1];
};

static u32 mmio[64];
static unsigned writes, tlbis;
static bool tlbi_fails;

static void write32(uintptr_t address, u32 value)
{
    if (address < (uintptr_t)mmio || address >= (uintptr_t)(mmio + 64) || (address & 3)) {
        printf("FAIL write outside the register window\n");
        return;
    }
    *(u32 *)address = value;
    writes++;
}

static void tlbi(dart_dev_t *dart)
{
    tlbis++;
    if (tlbi_fails)
        dart->failed = true;
}

static const struct dart_params params = {0x40, tlbi};

@DEFINES@
@BODY@

static u64 root[SZ_16K / sizeof(u64)];
static int failures;
#define CHECK(cond, what)                                                                          \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            printf("FAIL %s: %s\n", what, #cond);                                                  \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

#define VM_BASE (BIT(42) | 0x10000000000ULL)

static dart_dev_t fresh(void)
{
    dart_dev_t d;
    memset(&d, 0, sizeof(d));
    memset(mmio, 0, sizeof(mmio));
    memset(root, 0, sizeof(root));
    writes = tlbis = 0;
    tlbi_fails = false;
    d.regs = (uintptr_t)mmio;
    d.device = 3;
    d.type = DART_T8110;
    d.vm_base = VM_BASE;
    d.params = &params;
    d.l1[0] = root;
    return d;
}

static void refused(dart_dev_t *d, const char *what)
{
    bool was_three = d->three_tables;
    CHECK(dart_t8110_use_three_tables(d) == -1, what);
    CHECK(writes == 0 && tlbis == 0, what);
    CHECK(d->three_tables == was_three && d->vm_base == VM_BASE, what);
}

int main(void)
{
    dart_dev_t d;

    CHECK(dart_t8110_use_three_tables(NULL) == -1, "NULL");

    d = fresh(); d.failed = true; refused(&d, "failed DART");
    d = fresh(); d.locked = true; refused(&d, "locked DART");
    d = fresh(); d.keep = true; refused(&d, "kept DART");
    d = fresh(); d.type = DART_T8020; refused(&d, "T8020");
    d = fresh(); d.type = DART_T6000; refused(&d, "T6000");
    d = fresh(); d.three_tables = true; refused(&d, "already three-table");
    d = fresh(); d.l1[0] = NULL; refused(&d, "no L1 root");
    d = fresh(); root[0] = DART_PTE_VALID; refused(&d, "valid PTE in slot 0");
    d = fresh(); root[SZ_16K / sizeof(u64) - 1] = DART_PTE_VALID | 0x4000;
    refused(&d, "valid PTE in the last slot");

    d = fresh();
    CHECK(dart_t8110_use_three_tables(&d) == 0, "empty root");
    CHECK(d.three_tables, "empty root");
    CHECK(d.vm_base == 0x10000000000ULL, "vm_base masked to 42 bits");
    CHECK(mmio[(0x40 + 4 * 3) / 4] ==
              (u32)(DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL),
          "TCR of the stream");
    CHECK(writes == 1 && tlbis == 1, "one TCR write, one TLB invalidate");

    d = fresh(); tlbi_fails = true;
    CHECK(dart_t8110_use_three_tables(&d) == -1, "TLB invalidate fails the DART");

    if (failures)
        return 1;
    puts("PASS dart_t8110_use_three_tables refusals, switch and TLB failure");
    return 0;
}
"""


def _build_and_run(defines, body, work, tag):
    src = os.path.join(work, "three_tables_%s.c" % tag)
    exe = os.path.join(work, "three_tables_%s%s" % (tag, EXE))
    with open(src, "w") as f:
        f.write(HARNESS.replace("@DEFINES@", defines).replace("@BODY@", body))
    build = subprocess.run([CC, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-o", exe, src],
                           capture_output=True, text=True)
    if build.returncode:
        return None, build.stderr
    run = subprocess.run([exe], capture_output=True, text=True, timeout=60)
    return run.returncode, run.stdout + run.stderr


MUTANTS = (
    ("ignore failed", "!dart || dart->failed ||", "!dart ||"),
    ("ignore locked", "dart->locked || ", ""),
    ("ignore keep", "dart->keep || ", ""),
    ("ignore type", "dart->type != DART_T8110 ||", "0 ||"),
    ("ignore three_tables", "dart->three_tables ||", "0 ||"),
    ("scan stops one slot early", "i < SZ_16K / sizeof(u64)", "i < SZ_16K / sizeof(u64) - 1"),
    ("no vm_base mask", "dart->vm_base &= DART_THREE_TABLE_IOVA_MASK;", ""),
    ("no four-level bit", "| DART_T8110_TCR_FOUR_LEVEL", ""),
    ("no TLB invalidate", "dart->params->tlb_invalidate(dart);", ""),
    ("ignore TLB failure", "return dart->failed ? -1 : 0;", "return 0;"),
)


@pytest.fixture(scope="module")
def extracted():
    if not CC:
        pytest.skip("no C compiler")
    return _extract(DART_C.read_text())


def test_actual_body(extracted):
    defines, body = extracted
    with tempfile.TemporaryDirectory(prefix="dart-3t-") as work:
        rc, out = _build_and_run(defines, body, work, "real")
    assert rc == 0, out


@pytest.mark.parametrize("name,find,replace", MUTANTS, ids=[m[0] for m in MUTANTS])
def test_mutant_killed(extracted, name, find, replace):
    defines, body = extracted
    assert body.count(find) == 1, "mutant site for %r not found exactly once" % name
    with tempfile.TemporaryDirectory(prefix="dart-3t-") as work:
        rc, out = _build_and_run(defines, body.replace(find, replace), work, "mut")
    assert rc not in (None, 0), "mutant survived: %s\n%s" % (name, out)
