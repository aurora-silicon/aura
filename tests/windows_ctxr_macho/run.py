#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Host tests for T8142 kcbz=0 Mach-O reset-vector relay and Windows HV CTXR checks."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def extract_function(source, name):
    m = re.search(r"(?m)^(?:static )?(?:bool|int|void) " + re.escape(name) + r"\([^;]*?\)\n\{", source)
    if not m:
        raise ValueError(f"missing function {name}")
    end = source.index("\n}", m.end()) + 2
    return source[m.start():end]


HARNESS_TEMPLATE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef unsigned long u64;
_Static_assert(sizeof(u64) == 8, "production u64 ABI");

#define TYPES_H
#define RVBAR_ADDR 0x0000fffffffff000ULL
#define MAIR_IDX_NORMAL 0
#define PERM_RW 1
#define PERM_RX 2
#define sysop(x) do { (void)(x); } while (0)

#include "hv_ctxr.h"

/* Simulated memory space covering [0x10000000, 0x10040000). */
#define MEM_BASE 0x10000000ULL
#define MEM_SIZE 0x40000ULL
static u8 sim_mem[MEM_SIZE];
static u64 sim_base, sim_vectors;
static bool sim_mmu_on = true;
static unsigned mmu_rw_calls, mmu_rx_calls, dc_calls, ic_calls;

#define _base ((char *)sim_base)
#define _vectors_start ((u8 *)sim_vectors)

static u32 read32(u64 addr) {
    assert(addr >= MEM_BASE && addr + 4 <= MEM_BASE + MEM_SIZE);
    u32 v;
    memcpy(&v, sim_mem + (addr - MEM_BASE), 4);
    return v;
}
static void write32(u64 addr, u32 v) {
    assert(addr >= MEM_BASE && addr + 4 <= MEM_BASE + MEM_SIZE);
    memcpy(sim_mem + (addr - MEM_BASE), &v, 4);
}
static bool mmu_active(void) { return sim_mmu_on; }
static void mmu_add_mapping(u64 from, u64 to, u64 size, u8 attr, u8 perm) {
    assert(from == to && size == 0x4000 && attr == MAIR_IDX_NORMAL);
    if (perm == PERM_RW) mmu_rw_calls++;
    else if (perm == PERM_RX) mmu_rx_calls++;
    else assert(!"unexpected perm");
}
static void dc_cvac_range(void *p, size_t n) { (void)p; assert(n == 4); dc_calls++; }
static void ic_ivau_range(void *p, size_t n) { (void)p; assert(n == 4); ic_calls++; }

__PROD_FN__

static void reset_sim(u64 base, u64 vectors) {
    memset(sim_mem, 0, sizeof(sim_mem));
    sim_base = base;
    sim_vectors = vectors;
    sim_mmu_on = true;
    mmu_rw_calls = mmu_rx_calls = dc_calls = ic_calls = 0;
}

int main(void) {
    /* 1. Direct kcev match (aura.bin): vector == _vectors_start. */
    reset_sim(MEM_BASE + 0x10000, MEM_BASE + 0x10000);
    assert(t8142_prepare_reset_vector((MEM_BASE + 0x10000) | 1));
    assert(mmu_rw_calls == 0 && dc_calls == 0);

    /* 2. kcev-honoring Mach-O + aura.macho Stage 2: vector == _base, vectors at +0x10000. */
    reset_sim(MEM_BASE + 0x10000, MEM_BASE + 0x20000);
    write32(MEM_BASE + 0x10000, 0xfeedfacf);
    assert(t8142_prepare_reset_vector((MEM_BASE + 0x10000) | 1));
    assert(read32(MEM_BASE + 0x10000) == 0x14004000);
    assert(mmu_rw_calls == 1 && mmu_rx_calls == 1 && dc_calls == 1 && ic_calls == 1);
    /* Re-running is idempotent. */
    assert(t8142_prepare_reset_vector((MEM_BASE + 0x10000) | 1));
    assert(mmu_rw_calls == 1);

    /* 3. Header-locked kcbz=0 Mach-O + aura.bin: vector == _base - 0x10000 (0xfeedfacf). */
    reset_sim(MEM_BASE + 0x10000, MEM_BASE + 0x10000);
    write32(MEM_BASE, 0xfeedfacf);
    assert(t8142_prepare_reset_vector(MEM_BASE | 1));
    assert(read32(MEM_BASE) == 0x14004000);
    assert(mmu_rw_calls == 1 && mmu_rx_calls == 1);

    /* 4. Header-locked kcbz=0 Mach-O + aura.macho Stage 2 (fresh header 0xfeedfacf). */
    reset_sim(MEM_BASE + 0x10000, MEM_BASE + 0x20000);
    write32(MEM_BASE, 0xfeedfacf);
    assert(t8142_prepare_reset_vector(MEM_BASE | 1));
    assert(read32(MEM_BASE) == 0x14008000);

    /* 5. Header-locked kcbz=0 Mach-O + aura.macho Stage 2 after Stage 1 patched b +0x10000. */
    reset_sim(MEM_BASE + 0x10000, MEM_BASE + 0x20000);
    write32(MEM_BASE, 0x14004000);
    assert(t8142_prepare_reset_vector(MEM_BASE | 1));
    assert(read32(MEM_BASE) == 0x14008000);

    /* 6. Reject wrong magic at _base - 0x10000. */
    reset_sim(MEM_BASE + 0x10000, MEM_BASE + 0x10000);
    write32(MEM_BASE, 0xdeadbeef);
    assert(!t8142_prepare_reset_vector(MEM_BASE | 1));
    assert(read32(MEM_BASE) == 0xdeadbeef);

    /* 7. Reject arbitrary address below _base - 0x10000 or unaligned address. */
    reset_sim(MEM_BASE + 0x20000, MEM_BASE + 0x20000);
    write32(MEM_BASE, 0xfeedfacf);
    assert(!t8142_prepare_reset_vector(MEM_BASE | 1));
    assert(!t8142_prepare_reset_vector((MEM_BASE + 0x11000) | 1));

    /* 8. hv_ctxr_d_is_enforced & hv_ctxr_el2_code_confined checks. */
    /* M1-M3 / unarmed CTXR_D: not enforced. */
    assert(!hv_ctxr_d_is_enforced(0x100048b8000ULL, false, 0, 0, 0));
    /* T8142 RAW Stage 1: CTXR_D=[ADT,_base), lock-only sec_ctl=0xc000000000000000 -> unconfined. */
    assert(!hv_ctxr_d_is_enforced(0x100048b8000ULL, true, 0x100047dc000ULL, 0x100048b8000ULL,
                                  0xc000000000000000ULL));
    /* Hypothetical RAW Stage 1 with active CTXR rule bits -> enforced (caught). */
    assert(hv_ctxr_d_is_enforced(0x100048b8000ULL, true, 0x100047dc000ULL, 0x100048b8000ULL,
                                 0xc000000000aa02a9ULL));
    /* kcbz=0 Mach-O Stage 1 (padded or unpadded): _base inside CTXR_D -> always enforced. */
    assert(hv_ctxr_d_is_enforced(0x10004b2c000ULL, true, 0x10004a50000ULL, 0x10005b28000ULL,
                                 0xc000000000aa02a9ULL));
    assert(hv_ctxr_d_is_enforced(0x10004b2c000ULL, true, 0x10004a50000ULL, 0x10004ee0000ULL, 0));

    assert(hv_ctxr_el2_code_confined(0x10004b2c000ULL, 0x10004c28000ULL, false, 0, 0));
    assert(hv_ctxr_el2_code_confined(0x10004b2c000ULL, 0x10004c28000ULL, true,
                                     0x10004a50000ULL, 0x10005b28000ULL));
    assert(!hv_ctxr_el2_code_confined(0x10004b2c000ULL, 0x10005c00000ULL, true,
                                      0x10004a50000ULL, 0x10005b28000ULL));
    assert(!hv_ctxr_el2_code_confined(0x10004a00000ULL, 0x10004c28000ULL, true,
                                      0x10004a50000ULL, 0x10005b28000ULL));
    assert(!hv_ctxr_el2_code_confined(0x1000, 0x1000, false, 0, 0));

    /* 8b. hv_ctxr_el2_data_writable checks (CTRR_D vs .data/.bss). */
    assert(hv_ctxr_el2_data_writable(0x100049e8000ULL, 0x10004d08000ULL, false, 0, 0));
    assert(hv_ctxr_el2_data_writable(0x100049e8000ULL, 0x10004d08000ULL, true,
                                     0x100047dc000ULL, 0x100049e8000ULL));
    assert(!hv_ctxr_el2_data_writable(0x100049e8000ULL, 0x10004d08000ULL, true,
                                      0x100047dc000ULL, 0x10005b28000ULL));
    assert(!hv_ctxr_el2_data_writable(0x1000, 0x1000, false, 0, 0));

    /* 9. hv_ctxr_guest_ram_clear checks (EL1/EL0 exclusion). */
    /* Guest RAM starts above CTXR_D: allowed. */
    assert(hv_ctxr_guest_ram_clear(0x1001a000000ULL, 0x3c0000000ULL, true,
                                   0x10004a50000ULL, 0x10005b28000ULL));
    /* Adjacent (CTXR_D ends exactly where guest RAM starts): allowed. */
    assert(hv_ctxr_guest_ram_clear(0x10005b28000ULL, 0x100000000ULL, true,
                                   0x10004a50000ULL, 0x10005b28000ULL));
    /* Overlaps CTXR_D by 1 page: refused. */
    assert(!hv_ctxr_guest_ram_clear(0x10005b24000ULL, 0x100000000ULL, true,
                                    0x10004a50000ULL, 0x10005b28000ULL));
    /* Armed CTXR_A inside guest RAM: refused. */
    assert(!hv_ctxr_guest_ram_clear(0x1001a000000ULL, 0x100000000ULL, true,
                                    0x10020000000ULL, 0x10020004000ULL));
    /* Unarmed range: allowed. */
    assert(hv_ctxr_guest_ram_clear(0x1001a000000ULL, 0x100000000ULL, false,
                                   0x10020000000ULL, 0x10020004000ULL));
    /* Overflow or zero size: refused. */
    assert(!hv_ctxr_guest_ram_clear(0x1001a000000ULL, 0, false, 0, 0));
    assert(!hv_ctxr_guest_ram_clear(UINT64_MAX - 0x1000ULL, 0x4000ULL, false, 0, 0));

    puts("PASS windows_ctxr_macho");
    return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--cc", default="clang")
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)

    smp_src = (ROOT / "src/smp.c").read_text()
    fn = extract_function(smp_src, "t8142_prepare_reset_vector")
    c_file = out / "ctxr_macho_host.c"
    c_file.write_text(HARNESS_TEMPLATE.replace("__PROD_FN__", fn))

    binary = out / "ctxr-macho-host"
    subprocess.run([
        args.cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined",
        f"-I{ROOT / 'src/hv/windows'}",
        f"-I{ROOT / 'src'}",
        str(c_file), "-o", str(binary),
    ], check=True)
    run = subprocess.run([str(binary)], capture_output=True, text=True, check=True)
    result = {"verdict": "PASS", "stdout": run.stdout.strip()}
    (out / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))


if __name__ == "__main__":
    main()
