# SPDX-License-Identifier: MIT
"""Wave 3a E2E host tests: Unified Standalone winmu= Foundation (ASan/UBSan, zero hardware).

Failure modes verified before implementation:
1. Cell-aware /arm-io + RAM-LOW + RAM-HIGH Stage-2 mapping (src/hv/windows/hv.c):
   - hv_standalone_map_hw_range() rejects !size, pa + size overflow, and non-4B alignment;
     splits unaligned sub-16 KiB head/tail via hv_map_sw() and 16 KiB body via hv_map_hw()
     without wrapping ALIGN_UP(pa, SZ_16K) near UINT64_MAX.
   - hv_standalone_map_low() validates #address-cells/#size-cells property length (== 4 when
     present; default 2 only when absent) across 64-bit, 32-bit, and mixed cell sizes,
     enforces pa + size <= mmio_ceiling (ram_base ? ram_base : cur_boot_args.phys_base),
     clips [0, SZ_16K) to preserve the zero-page hook, fails closed on missing/truncated/
     overflow/zero-mapped ranges, and maps RAM-LOW [ram_base, cur_boot_args.phys_base) in its
     own separate hv_standalone_map_hw_range() call so hv_vm.c's CTRR L3-page boundary rule
     triggers.
   - hv_standalone_map_high_ram(orig_mem_top) maps [ALIGN_DOWN(orig_mem_top, SZ_16K),
     ALIGN_DOWN(phys_top, SZ_16K)) and unmaps BOTH mcc_carveouts[] AND hardware MTE2 tag
     storage /chosen/carveout-memory-map/region-id-218, failing closed on DRAM overflow,
     carveout overflow, malformed region-id-218 length, uend <= ustart wraparound (including
     cb = 0, uend == 0 == ustart), or hv_map_hw()/hv_unmap() < 0.
2. Safe hv_hib_layout() (src/hv/windows/hv_hib_layout.h):
   - Shifts fb_slot/guest_base above MTP staging ONLY when [stage, stage + stage_size)
     overlaps [fb_slot, guest_base + hib_span):
       * +512 MiB chips (T8142 2 MiB, T8152 8 MiB) shift cleanly above staging.
       * +4 GiB chips (T6030, T6050, T6051, T8112, T8132) NEVER shift and lose 0 bytes of RAM.
       * Overflowing dram_base/stage/stage_size fails closed.
3. Unified MTP reservation, stale-DART cleanup with dsb sy; isb; barriers, and fail-closed
   disable on both ascwrap-v4/v6 and ascwrap-v8 (mtp_handoff.{h,c}, hv_mtp_t8152.c):
   - hv_windows_mtp_reservation() NULL-checks out pointers, returns false when /arm-io/mtp
     is absent, sets below_guest = true for +512 MiB chips (8 MiB on ascwrap-v8, 2 MiB on
     v4/v6) and below_guest = false for +4 GiB chips.
   - hv_windows_mtp_clear_stale_dart() brackets probe reads and post-clear readbacks with
     dsb sy; isb; before evaluating stale and before restoring exc_guard, and never touches
     running ASC, locked DART, busy TLBI, clean stream, ascwrap-v8, or faulting MMIO.
   - hv_windows_mtp_disable() initializes ascwrap-v8 detection even on early call, returns
     true ONLY iff !mtp.owned || mtp.stopped on v4/v6, and on ascwrap-v8 stops partially-
     started ASC while preserving unified_failed == true (returning false) so DMA quarantine
     can never be bypassed.
4. Hardware-only carveout allowlist + real-J813 compiled hv_boot_windows_mu_standalone() E2E:
   - hv_carveout_entry_applicable() allowlists ONLY hardware-off-limits carveouts
     (region-id-2, region-id-4, region-id-218) plus mcc_carveouts[], matching Mu #141 so
     interior XNU sub-regions (region-id-46..166 starting at +576 MiB) never break winhib=1
     or trigger a 1.5 GiB bottom-trim cascade.
   - Untrimmed orig_mem_top is passed to hv_standalone_map_high_ram() and region-id-218 is
     proven NOT mapped RW in Stage-2 across both normal and winhib=1 J813 boots.
   - n1_rc == -2 routes to fail: (MTP stop, quarantine, hv_windows_hib_fb = 0,
     standalone_mu_active = false, no USB teardown, no hv_start()); n1_rc == -1 skips cleanly.
   - USB release + HPM IRQ restore are deferred on standalone boots until the point of no
     return after all fallible setup succeeds (no duplicate T8103 teardown).
   - HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY is deduplicated and gated on gpu_fw measurement
     succeeding on T8142/T6050/T6051/T8152.
   - standalone_hide_logstrip is gated on hv_standalone_mu_active() so tethered proxy boots
     are unaffected while fatal traps remain forced visible.
   - payload.c preserves #1151 gzip unpack cleanup while using hv_nvme_shutdown_for_guest().
"""

import os
from pathlib import Path
import re
import subprocess
import sys

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"
sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_windows_t8142_caps import caps_rows, field  # noqa: E402


def _asan_env():
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = "detect_leaks=0:halt_on_error=1"
    env["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1"
    return env


def _no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _extract_fn(text, sig):
    idx = 0
    while True:
        start = text.index(sig, idx)
        after_paren = text.index(")", start) + 1
        while after_paren < len(text) and text[after_paren] in " \t\r\n":
            after_paren += 1
        if after_paren < len(text) and text[after_paren] == "{":
            brace = after_paren
            break
        idx = after_paren
    depth = 1
    i = brace + 1
    while depth:
        depth += (text[i] == "{") - (text[i] == "}")
        i += 1
    return text[start:i] + "\n"


def _compile_and_run(tmp_path, name, source, extra_flags=()):
    src = tmp_path / f"{name}.c"
    exe = tmp_path / name
    src.write_text(source)
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         *extra_flags, str(src), "-o", str(exe)],
        check=True,
    )
    res = subprocess.run([str(exe)], check=True, capture_output=True, text=True, env=_asan_env())
    return res.stdout


# ---- 1. Cell-aware /arm-io + RAM-LOW + RAM-HIGH (with region-id-218 unmap) compiled E2E -------

def test_standalone_mappers_compiled_e2e(tmp_path):
    hv_c = (WIN / "hv.c").read_text()
    cells_fn = _extract_fn(hv_c, "static bool hv_adt_read_cells(")
    hw_fn = _extract_fn(hv_c, "static int hv_standalone_map_hw_range(")
    low_fn = _extract_fn(hv_c, "static bool hv_standalone_map_low(")
    high_fn = _extract_fn(hv_c, "static bool hv_standalone_map_high_ram(")

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef unsigned long u64;
_Static_assert(sizeof(u64) == 8, "u64 must be 64-bit");

#define SZ_16K 0x4000UL
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define min(a, b) ((a) < (b) ? (a) : (b))

struct mcc_carveout {{ u64 base; u64 size; }};
static struct mcc_carveout mcc_carveouts[16];
static size_t mcc_carveout_count;

static void *adt = (void *)1;
static u64 ram_base = 0x10000000000UL;
static u64 mem_size_actual = 0x400000000UL;
static struct {{ u64 phys_base; }} cur_boot_args = {{ 0x10001f98000UL }};

static int armio_node = 1;
static int carveout_node = -1;
static bool has_ac = true, has_sc = true, has_pac = true;
static u32 prop_ac = 2, prop_sc = 2, prop_pac = 2;
static u32 ac_len = 4, sc_len = 4, pac_len = 4;
static u8 ranges_buf[256];
static u32 ranges_len;

static bool has_r218;
static u64 r218_val[2];
static u32 r218_len = 16;

enum op_kind {{ OP_HW = 1, OP_SW = 2, OP_UNMAP = 3 }};
struct op_rec {{ enum op_kind kind; u64 pa; u64 size; }};
static struct op_rec ops[64];
static size_t op_count;
static int fail_hw_at, fail_sw_at, fail_unmap_at;
static int hw_calls, sw_calls, unmap_calls;

static void reset_ops(void)
{{
    op_count = 0;
    fail_hw_at = fail_sw_at = fail_unmap_at = 0;
    hw_calls = sw_calls = unmap_calls = 0;
}}

static int adt_path_offset(const void *t, const char *p)
{{
    (void)t;
    if (!strcmp(p, "/arm-io")) return armio_node;
    if (!strcmp(p, "/chosen/carveout-memory-map")) return carveout_node;
    return -1;
}}

static const void *adt_getprop(const void *t, int node, const char *name, u32 *len)
{{
    (void)t;
    if (node == 1 && !strcmp(name, "ranges")) {{
        if (len) *len = ranges_len;
        return ranges_len ? ranges_buf : NULL;
    }}
    if (node == 1 && !strcmp(name, "#address-cells")) {{
        if (!has_ac) return NULL;
        if (len) *len = ac_len;
        return &prop_ac;
    }}
    if (node == 1 && !strcmp(name, "#size-cells")) {{
        if (!has_sc) return NULL;
        if (len) *len = sc_len;
        return &prop_sc;
    }}
    if (node == 0 && !strcmp(name, "#address-cells")) {{
        if (!has_pac) return NULL;
        if (len) *len = pac_len;
        return &prop_pac;
    }}
    if (node == 2 && !strcmp(name, "region-id-218")) {{
        if (!has_r218) return NULL;
        if (len) *len = r218_len;
        return r218_val;
    }}
    return NULL;
}}

static int hv_map_hw(u64 ipa, u64 pa, u64 size)
{{
    assert(ipa == pa && size > 0 && ((pa | size) & (SZ_16K - 1)) == 0);
    if (++hw_calls == fail_hw_at)
        return -1;
    assert(op_count < 64);
    ops[op_count++] = (struct op_rec){{ OP_HW, pa, size }};
    return 0;
}}

static int hv_map_sw(u64 ipa, u64 pa, u64 size)
{{
    assert(ipa == pa && size > 0 && ((pa | size) & 3UL) == 0);
    if (++sw_calls == fail_sw_at)
        return -1;
    assert(op_count < 64);
    ops[op_count++] = (struct op_rec){{ OP_SW, pa, size }};
    return 0;
}}

static int hv_unmap(u64 from, u64 size)
{{
    assert(size > 0 && ((from | size) & (SZ_16K - 1)) == 0);
    if (++unmap_calls == fail_unmap_at)
        return -1;
    assert(op_count < 64);
    ops[op_count++] = (struct op_rec){{ OP_UNMAP, from, size }};
    return 0;
}}

{cells_fn}
{hw_fn}
{low_fn}
{high_fn}

static void add_range_cells(u32 ac, u32 pac, u32 sc, u64 child, u64 parent, u64 size)
{{
    memcpy(ranges_buf + ranges_len, &child, 4U * ac);
    ranges_len += 4U * ac;
    memcpy(ranges_buf + ranges_len, &parent, 4U * pac);
    ranges_len += 4U * pac;
    memcpy(ranges_buf + ranges_len, &size, 4U * sc);
    ranges_len += 4U * sc;
}}

static bool addr_mapped_after_ops(u64 addr)
{{
    bool mapped = false;
    for (size_t i = 0; i < op_count; i++) {{
        if (addr >= ops[i].pa && addr < ops[i].pa + ops[i].size)
            mapped = (ops[i].kind != OP_UNMAP);
    }}
    return mapped;
}}

int main(void)
{{
    /* 1. hv_standalone_map_hw_range() bounds, alignment, splitting, and near-UINT64_MAX safety. */
    reset_ops();
    assert(hv_standalone_map_hw_range(0x200000000UL, 0) == -1);
    assert(hv_standalone_map_hw_range(UINT64_MAX - 0x100UL, 0x200UL) == -1);
    assert(hv_standalone_map_hw_range(0x200000002UL, 0x4000UL) == -1);
    assert(hv_standalone_map_hw_range(0x200000000UL, 0x4002UL) == -1);
    assert(op_count == 0);

    assert(hv_standalone_map_hw_range(0x700001000UL, 0x9000UL) == 0);
    assert(op_count == 3);
    assert(ops[0].kind == OP_SW && ops[0].pa == 0x700001000UL && ops[0].size == 0x3000UL);
    assert(ops[1].kind == OP_HW && ops[1].pa == 0x700004000UL && ops[1].size == 0x4000UL);
    assert(ops[2].kind == OP_SW && ops[2].pa == 0x700008000UL && ops[2].size == 0x2000UL);

    reset_ops();
    assert(hv_standalone_map_hw_range(0xfffffffffffff000UL, 0x800UL) == 0);
    assert(op_count == 1 && ops[0].kind == OP_SW &&
           ops[0].pa == 0xfffffffffffff000UL && ops[0].size == 0x800UL);

    reset_ops(); fail_hw_at = 1;
    assert(hv_standalone_map_hw_range(0x700001000UL, 0x9000UL) == -1);
    reset_ops(); fail_sw_at = 2;
    assert(hv_standalone_map_hw_range(0x700001000UL, 0x9000UL) == -1);

    /* 2. hv_standalone_map_low(): 64-bit cells, zero-page clip, unaligned range, separate RAM-LOW. */
    reset_ops();
    armio_node = 1; has_ac = has_sc = has_pac = true;
    prop_ac = 2; prop_pac = 2; prop_sc = 2; ac_len = sc_len = pac_len = 4;
    ram_base = 0x10000000000UL; cur_boot_args.phys_base = 0x10001f98000UL;
    ranges_len = 0;
    add_range_cells(2, 2, 2, 0, 0x0, 0x4000UL);
    add_range_cells(2, 2, 2, 0, 0x2000UL, 0x6000UL);
    add_range_cells(2, 2, 2, 0, 0x210000000UL, 0x190000000UL);
    add_range_cells(2, 2, 2, 0, 0x300000000UL, 0);
    add_range_cells(2, 2, 2, 0, 0x700001000UL, 0x9000UL);
    assert(hv_standalone_map_low());
    assert(op_count == 6);
    assert(ops[0].kind == OP_HW && ops[0].pa == 0x4000UL && ops[0].size == 0x4000UL);
    assert(ops[1].kind == OP_HW && ops[1].pa == 0x210000000UL && ops[1].size == 0x190000000UL);
    assert(ops[2].kind == OP_SW && ops[2].pa == 0x700001000UL && ops[2].size == 0x3000UL);
    assert(ops[3].kind == OP_HW && ops[3].pa == 0x700004000UL && ops[3].size == 0x4000UL);
    assert(ops[4].kind == OP_SW && ops[4].pa == 0x700008000UL && ops[4].size == 0x2000UL);
    assert(ops[5].kind == OP_HW && ops[5].pa == ram_base &&
           ops[5].size == cur_boot_args.phys_base - ram_base);

    /* 2b. Absent #address-cells/#size-cells defaults to 2; malformed length != 4 fails closed! */
    reset_ops(); ranges_len = 0;
    add_range_cells(2, 2, 2, 0, 0x210000000UL, 0x4000UL);
    has_ac = has_sc = has_pac = false;
    assert(hv_standalone_map_low());
    has_ac = has_sc = has_pac = true;
    ac_len = 2; assert(!hv_standalone_map_low()); ac_len = 4;
    sc_len = 8; assert(!hv_standalone_map_low()); sc_len = 4;
    pac_len = 0; assert(!hv_standalone_map_low()); pac_len = 4;

    /* 3. 32-bit cell parsing (1/1/1) & mixed cells (2/2/1). */
    reset_ops();
    prop_ac = 1; prop_pac = 1; prop_sc = 1; ranges_len = 0;
    add_range_cells(1, 1, 1, 0x10000000UL, 0x20000000UL, 0x10000000UL);
    assert(hv_standalone_map_low());
    assert(op_count == 2 && ops[0].pa == 0x20000000UL && ops[0].size == 0x10000000UL);

    reset_ops();
    prop_ac = 2; prop_pac = 2; prop_sc = 1; ranges_len = 0;
    add_range_cells(2, 2, 1, 0x200000000UL, 0x200000000UL, 0x08000000UL);
    assert(hv_standalone_map_low());
    assert(op_count == 2 && ops[0].pa == 0x200000000UL && ops[0].size == 0x08000000UL);

    /* 4. mmio_ceiling enforcement (ram_base vs phys_base fallback). */
    prop_ac = 2; prop_pac = 2; prop_sc = 2;
    reset_ops(); ranges_len = 0;
    add_range_cells(2, 2, 2, 0, ram_base - 0x4000UL, 0x8000UL);
    assert(!hv_standalone_map_low());

    reset_ops(); ranges_len = 0;
    add_range_cells(2, 2, 2, 0, ram_base - 0x4000UL, 0x4000UL);
    assert(hv_standalone_map_low());

    ram_base = 0; cur_boot_args.phys_base = 0x800000000UL;
    reset_ops(); ranges_len = 0;
    add_range_cells(2, 2, 2, 0, 0x7ffffc000UL, 0x4000UL);
    assert(hv_standalone_map_low());
    assert(op_count == 1 && ops[0].pa == 0x7ffffc000UL);
    reset_ops(); ranges_len = 0;
    add_range_cells(2, 2, 2, 0, 0x7ffffc000UL, 0x8000UL);
    assert(!hv_standalone_map_low());

    /* 5. Overflow, zero-usable ranges, invalid cells, truncated prop, missing node, map fail. */
    ram_base = 0x10000000000UL; cur_boot_args.phys_base = 0x10001f98000UL;
    reset_ops(); ranges_len = 0;
    add_range_cells(2, 2, 2, 0, 0xfffffffffffff000UL, 0x4000UL);
    assert(!hv_standalone_map_low());

    reset_ops(); ranges_len = 0;
    add_range_cells(2, 2, 2, 0, 0x0, 0x4000UL);
    assert(!hv_standalone_map_low());

    reset_ops(); ranges_len = 0;
    assert(!hv_standalone_map_low());

    ranges_len = 0; add_range_cells(2, 2, 2, 0, 0x210000000UL, 0x4000UL);
    prop_ac = 0; assert(!hv_standalone_map_low());
    prop_ac = 3; assert(!hv_standalone_map_low());
    prop_ac = 2; prop_pac = 0; assert(!hv_standalone_map_low());
    prop_pac = 2; prop_sc = 3; assert(!hv_standalone_map_low());
    prop_sc = 2; ranges_len -= 4; assert(!hv_standalone_map_low());
    ranges_len += 4; armio_node = -1; assert(!hv_standalone_map_low());
    armio_node = 1;
    reset_ops(); fail_hw_at = 2; assert(!hv_standalone_map_low());

    /* 6. hv_standalone_map_high_ram(): RAM-HIGH + MCC carveouts + region-id-218 MTE unmap! */
    ram_base = 0x10000000000UL;
    mem_size_actual = 0x400000000UL; /* phys_top = 0x10400000000 */
    mcc_carveout_count = 2;
    mcc_carveouts[0] = (struct mcc_carveout){{ 0x103e0001000UL, 0x3000UL }};
    mcc_carveouts[1] = (struct mcc_carveout){{ 0x103f0000000UL, 0x1000000UL }};
    carveout_node = 2;
    has_r218 = true;
    r218_len = 16;
    /* region-id-218 overlapping [orig_mem_top, phys_top) MUST be explicitly unmapped! */
    r218_val[0] = 0x103c8000000UL;
    r218_val[1] = 0x010000000UL;
    reset_ops();
    assert(hv_standalone_map_high_ram(0x103c0001000UL));
    assert(op_count == 4);
    assert(ops[0].kind == OP_HW && ops[0].pa == 0x103c0000000UL && ops[0].size == 0x40000000UL);
    assert(ops[1].kind == OP_UNMAP && ops[1].pa == 0x103e0000000UL && ops[1].size == 0x4000UL);
    assert(ops[2].kind == OP_UNMAP && ops[2].pa == 0x103f0000000UL && ops[2].size == 0x1000000UL);
    assert(ops[3].kind == OP_UNMAP && ops[3].pa == 0x103c8000000UL && ops[3].size == 0x10000000UL);
    assert(!addr_mapped_after_ops(0x103c8000000UL));
    assert(!addr_mapped_after_ops(0x103d7ffc000UL));
    assert(addr_mapped_after_ops(0x103d8000000UL));

    /* Malformed / overflowing / wrapping region-id-218 fails closed. */
    r218_len = 8; reset_ops(); assert(!hv_standalone_map_high_ram(0x103c0000000UL)); r218_len = 16;
    r218_val[0] = UINT64_MAX - 0x1000UL; r218_val[1] = 0x2000UL;
    reset_ops(); assert(!hv_standalone_map_high_ram(0x103c0000000UL));
    r218_val[0] = 0UL; r218_val[1] = 0xfffffffffffff000UL;
    reset_ops(); assert(!hv_standalone_map_high_ram(0x103c0000000UL));
    has_r218 = false;

    /* DRAM overflow, MCC overflow, uend <= ustart wraparound (including cb=0, uend=0), fail < 0. */
    mem_size_actual = UINT64_MAX; reset_ops();
    assert(!hv_standalone_map_high_ram(0x103c0000000UL));
    mem_size_actual = 0x400000000UL;

    mcc_carveout_count = 1;
    mcc_carveouts[0] = (struct mcc_carveout){{ UINT64_MAX - 0x1000UL, 0x2000UL }};
    reset_ops(); assert(!hv_standalone_map_high_ram(0x103c0000000UL));
    mcc_carveouts[0] = (struct mcc_carveout){{ 0xffffffffffffc000UL, 0x3000UL }};
    reset_ops(); assert(!hv_standalone_map_high_ram(0x103c0000000UL));
    mcc_carveouts[0] = (struct mcc_carveout){{ 0UL, 0xfffffffffffff000UL }};
    reset_ops(); assert(!hv_standalone_map_high_ram(0x103c0000000UL));

    mcc_carveouts[0] = (struct mcc_carveout){{ 0x103f0000000UL, 0x1000000UL }};
    reset_ops(); fail_unmap_at = 1; assert(!hv_standalone_map_high_ram(0x103c0000000UL));
    reset_ops(); fail_hw_at = 1; assert(!hv_standalone_map_high_ram(0x103c0000000UL));

    puts("PASS standalone_mappers_e2e");
    return 0;
}}
"""
    out = _compile_and_run(tmp_path, "standalone_mappers_e2e", harness)
    assert "PASS standalone_mappers_e2e" in out


# ---- 2. Safe hv_hib_layout() compiled E2E (+512 MiB T8142/T8152 vs +4 GiB T6030/T6050) --------

def test_hib_layout_mtp_overlap_compiled_e2e(tmp_path):
    harness = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint64_t u64;
#include "hv_hib_layout.h"

#define MIB (1ULL << 20)
#define GIB (1ULL << 30)

int main(void)
{
    const u64 DRAM42 = 0x10000000000ULL;
    const u64 DRAM36 = 0x800000000ULL;
    const u64 HIB_SPAN = 50ULL * MIB;

    struct hv_hib_layout l = hv_hib_layout(DRAM42, 0, 0, HIB_SPAN);
    assert(l.heap_limit == DRAM42 + 480 * MIB);
    assert(l.fb_slot == DRAM42 + 480 * MIB);
    assert(l.guest_base == DRAM42 + 512 * MIB);

    /* MTP strictly below fb_slot: nothing shifts, heap_limit tightens to stage. */
    l = hv_hib_layout(DRAM42, DRAM42 + 256 * MIB, 2 * MIB, HIB_SPAN);
    assert(l.heap_limit == DRAM42 + 256 * MIB && l.fb_slot == DRAM42 + 480 * MIB &&
           l.guest_base == DRAM42 + 512 * MIB);
    l = hv_hib_layout(DRAM42, DRAM42 + 478 * MIB, 2 * MIB, HIB_SPAN);
    assert(l.heap_limit == DRAM42 + 478 * MIB && l.fb_slot == DRAM42 + 480 * MIB &&
           l.guest_base == DRAM42 + 512 * MIB);

    /* T8142 (+512 MiB, 2 MiB) & T8152 (+512 MiB, 8 MiB): shift cleanly above staging. */
    l = hv_hib_layout(DRAM42, DRAM42 + 512 * MIB, 2 * MIB, HIB_SPAN);
    assert(l.heap_limit == DRAM42 + 512 * MIB && l.fb_slot == DRAM42 + 544 * MIB &&
           l.guest_base == DRAM42 + 576 * MIB && (l.guest_base % (32 * MIB)) == 0);
    l = hv_hib_layout(DRAM42, DRAM42 + 512 * MIB, 8 * MIB, HIB_SPAN);
    assert(l.heap_limit == DRAM42 + 512 * MIB && l.fb_slot == DRAM42 + 544 * MIB &&
           l.guest_base == DRAM42 + 576 * MIB);

    /* +4 GiB chips (T6030 / T6050 / T6051 / T8132 / T8112): 0 bytes of RAM lost! */
    l = hv_hib_layout(DRAM42, DRAM42 + 4 * GIB, 2 * MIB, HIB_SPAN);
    assert(l.heap_limit == DRAM42 + 480 * MIB && l.fb_slot == DRAM42 + 480 * MIB &&
           l.guest_base == DRAM42 + 512 * MIB);
    l = hv_hib_layout(DRAM36, DRAM36 + 4 * GIB, 2 * MIB, HIB_SPAN);
    assert(l.heap_limit == DRAM36 + 480 * MIB && l.fb_slot == DRAM36 + 480 * MIB &&
           l.guest_base == DRAM36 + 512 * MIB);

    /* Boundary overlap cases + zero hib_span + overflow fail-closed. */
    l = hv_hib_layout(DRAM42, DRAM42 + 478 * MIB, 4 * MIB, HIB_SPAN);
    assert(l.heap_limit == DRAM42 + 478 * MIB && l.fb_slot == DRAM42 + 512 * MIB &&
           l.guest_base == DRAM42 + 544 * MIB);
    l = hv_hib_layout(DRAM42, DRAM42 + 560 * MIB, 2 * MIB, HIB_SPAN);
    assert(l.heap_limit == DRAM42 + 560 * MIB && l.fb_slot == DRAM42 + 576 * MIB &&
           l.guest_base == DRAM42 + 608 * MIB);
    l = hv_hib_layout(DRAM42, DRAM42 + 562 * MIB, 2 * MIB, HIB_SPAN);
    assert(l.heap_limit == DRAM42 + 480 * MIB && l.fb_slot == DRAM42 + 480 * MIB &&
           l.guest_base == DRAM42 + 512 * MIB);
    l = hv_hib_layout(DRAM42, DRAM42 + 512 * MIB, 2 * MIB, 0);
    assert(l.guest_base == DRAM42 + 576 * MIB);

    l = hv_hib_layout(DRAM42, UINT64_MAX - MIB, 2 * MIB, HIB_SPAN);
    assert(l.heap_limit == 0 && l.guest_base == UINT64_MAX);
    l = hv_hib_layout(UINT64_MAX - 16 * MIB, 0, 0, HIB_SPAN);
    assert(l.heap_limit == 0 && l.guest_base == UINT64_MAX);

    puts("PASS hib_layout_e2e");
    return 0;
}
"""
    out = _compile_and_run(tmp_path, "hib_layout_e2e", harness, extra_flags=(f"-I{WIN}",))
    assert "PASS hib_layout_e2e" in out


# ---- 3. MTP reservation, stale-DART barriers & fail-closed disable (v4/v6 + v8) E2E -----------

def test_mtp_reservation_stale_dart_and_disable_compiled_e2e(tmp_path):
    mtp_src = (WIN / "mtp_handoff.c").read_text()
    v8_src = (WIN / "hv_mtp_t8152.c").read_text()
    stage_fn = _extract_fn(mtp_src, "static u64 mtp_stage_pa_for_soc(")
    rsv_fn = _extract_fn(mtp_src, "bool hv_windows_mtp_reservation(")
    clear_fn = _extract_fn(mtp_src, "void hv_windows_mtp_clear_stale_dart(")
    stop_fn = _extract_fn(mtp_src, "bool hv_windows_mtp_stop(")
    disable_fn = _extract_fn(mtp_src, "bool hv_windows_mtp_disable(")
    v8_stop_fn = _extract_fn(v8_src, "bool hv_mtp_t8152_unified_stop(")

    # Verify dsb sy; isb; barrier placement in hv_windows_mtp_clear_stale_dart() source.
    clear_clean = _no_comments(clear_fn)
    i_stale = clear_clean.index("bool stale =")
    i_restore = clear_clean.index("exc_guard = saved;")
    pre_stale = clear_clean[:i_stale]
    post_clear = clear_clean[i_stale:i_restore]
    assert 'sysop("dsb sy");' in pre_stale and 'sysop("isb");' in pre_stale
    assert pre_stale.rindex('sysop("dsb sy");') < pre_stale.rindex('sysop("isb");')
    assert 'sysop("dsb sy");' in post_clear and 'sysop("isb");' in post_clear
    assert post_clear.rindex('sysop("dsb sy");') < post_clear.rindex('sysop("isb");')

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef unsigned long u64;
_Static_assert(sizeof(u64) == 8, "u64 must be 64-bit");

#define AURA_WINDOWS 1
#define BIT(x) (1ULL << (x))
#define MTP_PATH "/arm-io/mtp"
#define DART_PATH "/arm-io/dart-mtp"
#define MTP_T8132_STAGE_PA  0x10110000000ULL
#define MTP_RESERVE_SIZE    0x200000ULL
#define MTP_V8_RESERVE_SIZE 0x800000ULL
#define DART_PROTECT 0x200
#define DART_ENABLE  0xc00
#define DART_DISABLE 0xc20
#define DART_TCR     0x1000
#define DART_TTBR    0x1400
#define DART_TLBI    0x80
#define T8112 0x8112
#define T6020 0x6020
#define T6021 0x6021
#define T8122 0x8122
#define T8132 0x8132
#define T6030 0x6030
#define T6031 0x6031
#define T6034 0x6034
#define T6040 0x6040
#define T6041 0x6041
#define T8140 0x8140
#define T8142 0x8142
#define T6050 0x6050
#define T6051 0x6051
#define T8152 0x8152

enum exc_guard_t {{ GUARD_OFF, GUARD_MARK = 1, GUARD_SILENT = 0x100 }};
static enum exc_guard_t exc_guard = GUARD_OFF;
static int exc_count;
static void *adt = (void *)1;
static u32 chip_id = T8142;

static bool has_mtp_node = true;
static const char *mtp_compat = "iop,ascwrap-v6";
static const char *dart_compat = "dart,t8110";
static u32 model_sid = 1;
static const u64 ASC_BASE = 0x294600000ULL;
static const u64 DART_BASE = 0x294800000ULL;

static u32 reg_ctrl, reg_prot, reg_en, reg_tcr, reg_ttbr, reg_tlbi;
static unsigned write_count, disable_mask, tlbi_cmd, dsb_count, isb_count, asc_stop_calls;
static bool fault_on_read, stop_asc_stuck, stop_tcr_stuck, stop_tlbi_stuck, stop_fault;
static bool asc_running;

typedef struct {{ int dummy; }} asc_dev_t;
static asc_dev_t fake_asc;

/* v8 unified MTP state (shared with hv_mtp_t8152_unified_stop). */
static asc_dev_t *asc;
static bool unified_ready;
static bool unified_failed;
static bool unified_stopped;

static bool mtp_ascwrap_v8_cached;
static struct {{
    struct {{ u32 dart_sid; }} res;
    asc_dev_t *asc;
    u64 dart_base;
    bool owned, ready, failed, stopped;
    u32 busy;
}} mtp;

static int adt_path_offset(const void *t, const char *p)
{{
    (void)t;
    if (!strcmp(p, MTP_PATH)) return has_mtp_node ? 1 : -1;
    if (!strcmp(p, DART_PATH)) return 2;
    if (!strcmp(p, DART_PATH "/mapper-mtp")) return 3;
    return -1;
}}

static bool adt_is_compatible(const void *t, int node, const char *c)
{{
    (void)t;
    if (node == 1) return !strcmp(c, mtp_compat);
    if (node == 2) return !strcmp(c, dart_compat);
    return false;
}}

static void hv_windows_mtp_init(void)
{{
    int node = adt_path_offset(adt, MTP_PATH);
    bool is_v8 = node >= 0 && adt_is_compatible(adt, node, "iop,ascwrap-v8");
    __atomic_store_n(&mtp_ascwrap_v8_cached, is_v8, __ATOMIC_RELEASE);
}}

static inline bool mtp_is_ascwrap_v8(void)
{{
    return __atomic_load_n(&mtp_ascwrap_v8_cached, __ATOMIC_ACQUIRE);
}}

static bool prop32(int node, const char *name, u32 *v)
{{
    if (node == 3 && !strcmp(name, "reg")) {{ *v = model_sid; return true; }}
    return false;
}}

static bool reg(const char *path, int idx, u64 *base, u64 *size)
{{
    if (idx != 0) return false;
    if (!strcmp(path, MTP_PATH)) {{ *base = ASC_BASE; *size = 0x8000; return true; }}
    if (!strcmp(path, DART_PATH)) {{ *base = DART_BASE; *size = 0x4000; return true; }}
    return false;
}}

static bool power(const char *path) {{ (void)path; return true; }}
static void udelay(u32 us) {{ (void)us; }}
static void asc_cpu_stop(asc_dev_t *a)
{{
    (void)a;
    asc_stop_calls++;
    if (stop_fault) exc_count++;
    if (!stop_asc_stuck)
        asc_running = false;
}}
static bool asc_cpu_running(asc_dev_t *a)
{{
    (void)a;
    /* Must never be read outside exc_guard during stop! */
    assert(exc_guard != GUARD_OFF);
    return asc_running;
}}
static u32 read32(u64 addr)
{{
    if (fault_on_read || stop_fault) exc_count++;
    if (addr == ASC_BASE + 0x44) return reg_ctrl;
    if (addr == DART_BASE + DART_PROTECT) return reg_prot;
    if (addr == DART_BASE + DART_ENABLE) return reg_en;
    if (addr == DART_BASE + DART_TCR + 4 * model_sid) return reg_tcr;
    if (addr == DART_BASE + DART_TTBR + 4 * model_sid) return reg_ttbr;
    if (addr == DART_BASE + DART_TLBI) return reg_tlbi;
    assert(!"unexpected read32");
    return 0;
}}
static void write32(u64 addr, u32 v)
{{
    write_count++;
    if (addr == DART_BASE + DART_TCR + 4 * model_sid)
        reg_tcr = stop_tcr_stuck ? 1U : v;
    else if (addr == DART_BASE + DART_TTBR + 4 * model_sid)
        reg_ttbr = v;
    else if (addr == DART_BASE + DART_DISABLE) {{ disable_mask = v; reg_en &= ~v; }}
    else if (addr == DART_BASE + DART_TLBI) {{
        tlbi_cmd = v;
        reg_tlbi = stop_tlbi_stuck ? (u32)BIT(31) : 0U;
    }} else
        assert(!"unexpected write32");
}}
static int poll32(u64 addr, u32 mask, u32 target, u32 timeout)
{{
    (void)timeout;
    return (read32(addr) & mask) != target;
}}
static void sysop(const char *op)
{{
    if (!strcmp(op, "dsb sy")) dsb_count++;
    else if (!strcmp(op, "isb")) isb_count++;
    else assert(!"unexpected sysop");
}}

{v8_stop_fn}
{stage_fn}
{rsv_fn}
{clear_fn}
{stop_fn}
{disable_fn}

static void reset_hw(void)
{{
    exc_guard = GUARD_OFF;
    exc_count = 0;
    has_mtp_node = true;
    mtp_compat = "iop,ascwrap-v6";
    dart_compat = "dart,t8110";
    mtp_ascwrap_v8_cached = false;
    reg_ctrl = reg_prot = reg_en = reg_tcr = reg_ttbr = reg_tlbi = 0;
    write_count = disable_mask = tlbi_cmd = dsb_count = isb_count = asc_stop_calls = 0;
    fault_on_read = stop_asc_stuck = stop_tcr_stuck = stop_tlbi_stuck = stop_fault = false;
    asc_running = false;
    asc = NULL; unified_ready = false; unified_failed = false; unified_stopped = false;
    memset(&mtp, 0, sizeof(mtp));
    mtp.res.dart_sid = model_sid;
    mtp.asc = &fake_asc;
    mtp.dart_base = DART_BASE;
}}

int main(void)
{{
    /* 1. hv_windows_mtp_reservation(): NULL-safety, absent MTP, below_guest & sizes. */
    reset_hw();
    u64 base = 0, size = 0;
    bool below = false;

    has_mtp_node = false;
    assert(!hv_windows_mtp_reservation(&base, &size, &below));
    assert(!hv_windows_mtp_reservation(NULL, NULL, NULL));

    has_mtp_node = true;
    chip_id = T8142;
    assert(hv_windows_mtp_reservation(NULL, NULL, NULL));
    assert(hv_windows_mtp_reservation(&base, &size, &below));
    assert(base == 0x10020000000ULL && size == 0x200000ULL && below == true);

    chip_id = T8152;
    mtp_compat = "iop,ascwrap-v8";
    assert(hv_windows_mtp_reservation(&base, &size, &below));
    assert(base == 0x10020000000ULL && size == 0x800000ULL && below == true);
    mtp_compat = "iop,ascwrap-v6";

    const u32 high_chips[] = {{ T6030, T6031, T6034, T6040, T6041, T6050, T6051, T8122, T8140 }};
    for (size_t i = 0; i < sizeof(high_chips) / sizeof(high_chips[0]); i++) {{
        chip_id = high_chips[i];
        assert(hv_windows_mtp_reservation(&base, &size, &below));
        assert(base == 0x10100000000ULL && size == 0x200000ULL && below == false);
    }}
    chip_id = T8132;
    assert(hv_windows_mtp_reservation(&base, &size, &below));
    assert(base == 0x10110000000ULL && size == 0x200000ULL && below == false);
    chip_id = T8112;
    assert(hv_windows_mtp_reservation(&base, &size, &below));
    assert(base == 0x900000000ULL && size == 0x200000ULL && below == false);

    /* 2. hv_windows_mtp_clear_stale_dart() guards + dsb sy / isb barriers. */
    reset_hw();
    reg_tcr = 0x701; reg_ttbr = 0x40012345; reg_en = BIT(1);
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 4 && reg_tcr == 0 && reg_ttbr == 0 && reg_en == 0);
    assert(disable_mask == BIT(1) && tlbi_cmd == ((1U << 8) | 1U) && exc_guard == GUARD_OFF);
    assert(dsb_count >= 3 && isb_count >= 2);

    /* Clean path still executes both dsb sy; isb; pairs under exc_guard. */
    reset_hw(); reg_tcr = 1;
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0 && dsb_count == 2 && isb_count == 2 && exc_guard == GUARD_OFF);

    /* Never touch running ASC, locked DART, busy TLBI, ascwrap-v8, or fault. */
    reset_hw(); reg_ctrl = BIT(4); reg_tcr = 0x701; hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0 && exc_guard == GUARD_OFF);
    reset_hw(); reg_prot = 1; reg_tcr = 0x701; hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0);
    reset_hw(); reg_tlbi = BIT(31); reg_tcr = 0x701; hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0);
    reset_hw(); mtp_compat = "iop,ascwrap-v8"; reg_tcr = 0x701; hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0);
    reset_hw(); fault_on_read = true; reg_tcr = 0x701; hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0 && exc_guard == GUARD_OFF);

    /* 3. hv_windows_mtp_disable() on v4/v6: fail-closed DMA quarantine semantics. */
    reset_hw(); mtp.owned = false; mtp.failed = true;
    assert(hv_windows_mtp_disable() == true && !mtp.failed && !mtp.ready);

    reset_hw(); mtp.owned = true; mtp.stopped = true; mtp.failed = true;
    assert(hv_windows_mtp_disable() == true && !mtp.failed && !mtp.ready);

    reset_hw(); mtp.owned = true; mtp.ready = true; asc_running = true; reg_tcr = 1;
    assert(hv_windows_mtp_disable() == true && mtp.stopped && !mtp.failed && !asc_running);

    reset_hw(); mtp.owned = true; mtp.ready = true; mtp.busy = 1; asc_running = true;
    assert(hv_windows_mtp_disable() == false && !mtp.stopped && mtp.failed);

    reset_hw(); mtp.owned = true; mtp.ready = true; asc_running = true; stop_asc_stuck = true;
    assert(hv_windows_mtp_disable() == false && !mtp.stopped && mtp.failed);

    reset_hw(); mtp.owned = true; mtp.ready = true; asc_running = true; stop_tcr_stuck = true;
    assert(hv_windows_mtp_disable() == false && !mtp.stopped && mtp.failed);

    reset_hw(); mtp.owned = true; mtp.ready = true; asc_running = true; stop_tlbi_stuck = true;
    assert(hv_windows_mtp_disable() == false && !mtp.stopped && mtp.failed);

    reset_hw(); mtp.owned = true; mtp.ready = true; asc_running = true; stop_fault = true;
    assert(hv_windows_mtp_disable() == false && !mtp.stopped && mtp.failed && exc_guard == GUARD_OFF);

    /* 4. hv_windows_mtp_disable() on ascwrap-v8: early call + partial-start teardown! */
    /* 4a. Early call BEFORE hv_windows_mtp_init() still detects v8 and returns true when idle. */
    reset_hw();
    mtp_compat = "iop,ascwrap-v8";
    mtp_ascwrap_v8_cached = false; /* deliberately uncached! */
    assert(hv_windows_mtp_disable() == true && mtp_ascwrap_v8_cached == true);

    /* 4b. Partial-start failure (asc != NULL, unified_ready == false, unified_failed == true):
     *     MUST stop the running ASC AND still return false so quarantine is never bypassed! */
    reset_hw();
    mtp_compat = "iop,ascwrap-v8";
    asc = &fake_asc;
    asc_running = true;
    unified_ready = false;
    unified_failed = true;
    assert(hv_windows_mtp_disable() == false);
    assert(asc_stop_calls == 1 && !asc_running && unified_stopped && unified_failed);
    assert(exc_guard == GUARD_OFF);

    /* 4c. Running v8 ASC refuses to stop: returns false and keeps unified_stopped == false! */
    reset_hw();
    mtp_compat = "iop,ascwrap-v8";
    asc = &fake_asc;
    asc_running = true;
    unified_ready = true;
    stop_asc_stuck = true;
    assert(hv_windows_mtp_disable() == false);
    assert(asc_stop_calls == 1 && !unified_stopped && unified_failed && exc_guard == GUARD_OFF);

    puts("PASS mtp_wave3a_e2e");
    return 0;
}}
"""
    out = _compile_and_run(tmp_path, "mtp_wave3a_e2e", harness)
    assert "PASS mtp_wave3a_e2e" in out


# ---- 4. Declarative caps, USB release timing, quiet logstrip, unified display & payload -------

def test_wave3a_caps_and_standalone_lifecycle_contracts():
    plat_h = (WIN / "hv_platform.h").read_text()
    for decl in (
        "bool standalone_launcher_map;",
        "bool standalone_no_tso;",
        "bool standalone_guest_compat;",
        "bool standalone_mtp;",
        "bool standalone_n1;",
        "bool standalone_unified_display;",
        "bool standalone_hide_logstrip;",
        "bool standalone_nested_el2;",
        "u32 standalone_mu_slot_min_mb;",
    ):
        assert decl in plat_h, decl
    assert "standalone_ans_running" not in plat_h

    rows = caps_rows((WIN / "hv_platform.c").read_text())
    expected_caps = {
        "standalone_launcher_map": ["T8142", "T6030", "T6050"],
        "standalone_no_tso": ["T8142"],
        "standalone_guest_compat": ["T8142", "T6050"],
        "standalone_mtp": ["T8142", "T6030", "T6050"],
        "standalone_n1": ["T8142", "T6050"],
        "standalone_unified_display": ["T8142", "T6030", "T6050"],
        "standalone_nested_el2": ["T6050"],
    }
    for name, want in expected_caps.items():
        enabled = [field(r, "chip_id") for r in rows if field(r, name) == "true"]
        assert enabled == want, (name, enabled)

    t8142 = [r for r in rows if field(r, "chip_id") == "T8142"]
    assert len(t8142) == 1
    assert field(t8142[0], "standalone_cpufreq_init") == "true"
    assert field(t8142[0], "standalone_cpufreq_marker") == "true"
    assert field(t8142[0], "nvme_quiesce_for_guest") == "true"

    # payload.c uses hv_nvme_shutdown_for_guest() while preserving #1151 gzip unpack cleanup.
    payload_c = _no_comments((REPO / "src/payload.c").read_text())
    winmu_start = payload_c.index("PMU_WIN_START_STORAGE")
    winmu_tail = payload_c[winmu_start : payload_c.index("#ifdef SPTM_VIRT_ESP", winmu_start)]
    assert "if (hv_nvme_shutdown_for_guest())" in winmu_tail
    assert "nvme_shutdown()" not in winmu_tail
    assert "free(mu_unpacked);" in winmu_tail
    assert "rust_free_image(mu_file, mu_alloc_size);" in winmu_tail

    hv_c = _no_comments((WIN / "hv.c").read_text())

    # Tethered boots release non-proxy USB in hv_init(); standalone boots defer all-port USB
    # release & HPM restore until the point of no return in hv_boot_windows_mu_standalone().
    hv_init_fn = _extract_fn(hv_c, "int hv_init(void)")
    assert "if (caps->release_non_proxy_usb && !hv_standalone_mu_active())" in hv_init_fn
    assert "usb_release_non_proxy_for_guest(uartproxy_iodev);" in hv_init_fn
    assert "if (caps->restore_hpm_irqs && !hv_standalone_mu_active())" in hv_init_fn

    usb_c = _no_comments((REPO / "src/usb.c").read_text())
    rel_fn = _extract_fn(usb_c, "void usb_release_non_proxy_for_guest(iodev_id_t keep)")
    assert "if ((iodev_id_t)(IODEV_USB0 + idx) == keep)" in rel_fn
    assert "if (usb_windows_proxy_usb0_only() && idx != 0)" not in rel_fn
    assert "if (usb_windows_proxy_usb0_only()) {" in rel_fn

    prep_fn = _extract_fn(hv_c, "static void hv_standalone_prepare_board(void)")
    assert 'adt_path_offset(adt, "/arm-io/spi3") >= 0' in prep_fn

    # Standalone lifecycle ordering & single post-hv_init() fail: quarantine path.
    boot_fn = _extract_fn(hv_c, "int hv_boot_windows_mu_standalone(")
    for cap in (
        "caps->standalone_no_tso",
        "caps->standalone_guest_compat",
        "caps->standalone_nested_el2",
        "caps->standalone_mtp",
        "caps->standalone_launcher_map",
        "caps->standalone_n1",
        "caps->standalone_unified_display",
        "caps->standalone_hide_logstrip",
        "caps->standalone_mu_slot_min_mb",
    ):
        assert cap in boot_fn, cap

    # Point-of-no-return USB release replaces duplicate T8103 teardown.
    assert "T8103 usb-drd" not in boot_fn
    assert "usb_iodev_shutdown();" not in boot_fn
    i_high = boot_fn.index("hv_standalone_map_high_ram(orig_mem_top)")
    i_usb = boot_fn.index("usb_release_non_proxy_for_guest(IODEV_MAX);")
    i_hpm = boot_fn.index("usb_hpm_restore_irqs(caps->restore_proxy_hpm_irqs);")
    i_wdt = boot_fn.index("wdt_disarm_boot();")
    assert i_high < i_usb < i_hpm < i_wdt

    # Pre-hv_init MTP headroom check + stale DART clear before hv_windows_configure/hv_init.
    i_rsv = boot_fn.index("hv_windows_mtp_reservation(&mtp_stage, &mtp_stage_size, &mtp_below_guest)")
    i_clear = boot_fn.index("hv_windows_mtp_clear_stale_dart();")
    i_cfg = boot_fn.index("hv_windows_configure(flags)")
    i_init = boot_fn.index("if (hv_init() < 0)")
    assert i_rsv < i_clear < i_cfg < i_init

    # N1 acquisition checks n1_rc == -2 -> goto fail; (mandatory quarantine).
    i_n1 = boot_fn.index("hv_windows_n1_acquire(")
    i_audio = boot_fn.index("hv_audio_j813_prepare()")
    assert i_init < i_n1 < i_audio
    n1_block = boot_fn[i_n1:i_audio]
    m_n1_neg2 = re.search(r"if\s*\(n1_rc\s*==\s*-2\)\s*\{([^}]*)\}", n1_block, re.S)
    assert m_n1_neg2 and "goto fail;" in m_n1_neg2.group(1)

    # MTP overflow check runs unconditionally for HV_WINDOWS_MTP (outside mtp_below_guest).
    i_mtp_ov = boot_fn.index("mtp_stage > UINT64_MAX - mtp_stage_size")
    i_below = boot_fn.index("if ((flags & HV_WINDOWS_MTP) && mtp_below_guest)")
    assert i_mtp_ov < i_below

    # HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY deduplicated and gated on gpu_fw measurement.
    assert boot_fn.count("HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY") == 4  # unified insert+log + J313 insert+log

    # Every error exit after hv_init() routes through ONE shared fail: label.
    started = boot_fn.index("}", i_init)
    label = boot_fn.index("\nfail:\n")
    assert "goto fail;" not in boot_fn[:started]
    assert not re.search(r"return -1;|standalone_mu_active = false;", boot_fn[started:label])
    assert re.findall(r"\breturn\b[^;]*;", boot_fn[started:label]) == ["return ret;"]
    fail_steps = (
        "hv_windows_mtp_stop();",
        "hv_windows_quarantine();",
        "hv_windows_hib_fb = 0;",
        "standalone_mu_active = false;",
        "return -1;",
    )
    pos = [boot_fn.index(s, label) for s in fail_steps]
    assert pos == sorted(pos), (fail_steps, pos)

    # Quiet logstrip gated on hv_standalone_mu_active() so tethered proxy boots are untouched.
    exit_fn = _extract_fn(hv_c, "void hv_windows_system_exit(bool reset)")
    assert "hv_standalone_mu_active() &&" in exit_fn
    assert "hv_logstrip_normal_hidden(hv_soc_caps_get()->standalone_hide_logstrip)" in exit_fn
    fb_c = _no_comments((WIN / "hv_fb_shadow.c").read_text())
    fatal_fn = _extract_fn(fb_c, "void hv_fb_logstrip_fatal(u32 seconds)")
    i_clean = fatal_fn.index("hv_logstrip_exit_was_clean() && hv_standalone_mu_active()")
    i_force = fatal_fn.index("hv_logstrip_force();")
    assert i_clean < i_force


# ---- 5. Compiled C behavioral E2E of hv_boot_windows_mu_standalone() with REAL carveouts ------

def test_standalone_boot_lifecycle_and_n1_quarantine_compiled_e2e(tmp_path):
    """Compile and execute production hv_boot_windows_mu_standalone() + REAL carveout helpers +
    REAL hv_standalone_map_high_ram() under ASan/UBSan against a real host-allocated backing
    arena carrying live J813 ADT carveout layouts (region-id-24, region-id-45..166 starting at
    +576 MiB, MTE region-id-218, TZ region-id-2/4, and mcc_carveouts[])."""
    hv_c = (WIN / "hv.c").read_text()
    is_fn = _extract_fn(hv_c, "static bool hv_carveout_entry_applicable(")
    ov_fn = _extract_fn(hv_c, "static bool hv_windows_carveout_overlaps(")
    trim_fn = _extract_fn(hv_c, "static void hv_windows_trim_carveouts(")
    headroom_fn = _extract_fn(hv_c, "static bool hv_standalone_check_mtp_headroom(")
    high_fn = _extract_fn(hv_c, "static bool hv_standalone_map_high_ram(")
    boot_fn = _extract_fn(hv_c, "int hv_boot_windows_mu_standalone(")

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef unsigned long u64;
_Static_assert(sizeof(u64) == 8, "u64 must be 64-bit");

#define BIT(x) (1UL << (x))
#define SZ_16K 0x4000UL
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define min(a, b) ((a) < (b) ? (a) : (b))

#define ESP_STAGE2 1
#define WINDOWS_AUDIO 1
#define T8103 0x8103
#define T8132 0x8132
#define T8142 0x8142
#define T6030 0x6030
#define T6050 0x6050
#define T6051 0x6051
#define T8152 0x8152

#define HV_WINDOWS_GUEST_COMPAT     BIT(0)
#define HV_WINDOWS_FB_SHADOW        BIT(1)
#define HV_WINDOWS_MTP              BIT(4)
#define HV_WINDOWS_CPUFREQ          BIT(5)
#define HV_WINDOWS_TSO              BIT(6)
#define HV_WINDOWS_NESTED_EL2       BIT(7)
#define HV_WINDOWS_SOFT_GIC_TRAPALL BIT(8)

#define HV_STANDALONE_HEAP_RESERVE (64UL << 20)
#define HV_WINDOWS_N1_DESCRIPTOR_SIZE 128
#define HV_J313_GPU_REGION_COUNT 7
#define HV_WINDOWS_GPU_FW_PROPERTY "aura,windows-gpu-fw-v1"
#define HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY "aura,windows-unified-display-v1"
#define HV_WINDOWS_PSCI_SUSPEND_PROPERTY "aura,windows-psci-suspend-v1"
#define HV_WINDOWS_S0IX_PROPERTY "aura,windows-s0ix-v1"
#define HV_WINDOWS_HIBER_WRITE_PROPERTY "aura,windows-hiber-write-v1"
#define AURA_AUTHVARS_STORE_SIZE (512UL << 10)
#define HV_SLOW_TICK_RATE 1
#define STANDALONE_UART_RING 64
#define DCP_QUIESCED 0
#define CNTFRQ_EL0 0
#define IODEV_MAX 99
#define PMU_WIN_START_MMIO 1
#define PMU_WIN_START_AUDIO 2
#define PMU_WIN_START_LAYOUT 3
#define PMU_WIN_START_RAM 4
#define PMU_WIN_RUNNING 5
#define HV_EXIT_START 1
#define HV_FB_SHADOW_CTL_PAUSE 1

#include "hv_hib_layout.h"

struct boot_args {{
    u64 phys_base;
    u64 virt_base;
    u64 mem_size;
    void *devtree;
    u32 devtree_size;
    u64 top_of_kernel_data;
    struct {{ u64 base; u64 stride; u64 width; u64 height; u64 depth; }} video;
}};

struct hv_soc_caps {{
    const char *name;
    bool supports_mtp_handoff;
    bool supports_nv2;
    bool soft_gic_cpuif;
    bool soft_gic_trapall;
    bool allows_no_fast_ipi;
    bool release_non_proxy_usb;
    bool restore_hpm_irqs;
    bool restore_proxy_hpm_irqs;
    bool standalone_cpufreq_init;
    bool standalone_cpufreq_marker;
    bool standalone_launcher_map;
    bool standalone_no_tso;
    bool standalone_guest_compat;
    bool standalone_mtp;
    bool standalone_n1;
    bool standalone_unified_display;
    bool standalone_hide_logstrip;
    bool standalone_nested_el2;
    u32 standalone_mu_slot_min_mb;
}};

struct mcc_carveout {{ u64 base; u64 size; }};
static struct mcc_carveout mcc_carveouts[16];
static size_t mcc_carveout_count;

struct adt_property {{
    const char *name;
    const void *value;
    u32 size;
}};
#define MAX_PROPS 64
static struct {{ char name[32]; u8 value[16]; u32 size; }} mock_props[MAX_PROPS];
static u32 mock_prop_count;
static bool mock_has_cnode;

struct windows_gpu_fw {{ u8 data[48]; }};
struct hv_j313_gpu_regions {{ u64 base[7]; u64 size[7]; }};
struct hv_exit_record {{ int kind; int cpu; }};

static struct hv_soc_caps mock_caps;
static u32 chip_id = T8142;
static u32 board_id = 0;
static u64 ram_base;
static u64 mem_size_actual;
static struct boot_args cur_boot_args;
static u8 mock_adt_src[0x4000];
static void *adt = mock_adt_src;

static bool standalone_mu_active;
static bool hv_windows_hib_requested;
static u64 hv_windows_hib_fb;
static u64 hv_tick_interval;
static u64 hv_secondary_tick_interval;
static u32 standalone_uart_total;
static u64 standalone_uart_base;
static char standalone_uart_ring[STANDALONE_UART_RING];

/* Stage-2 mapping log to prove region-id-218 & MCC carveouts are NEVER left mapped RW! */
struct s2_op {{ bool unmap; u64 pa; u64 size; }};
static struct s2_op s2_ops[128];
static size_t s2_op_count;

static u64 mock_heap_hw;
static u64 mock_mtp_stage;
static u64 mock_mtp_size;
static bool mock_mtp_below;
static bool mock_has_mtp;
static int mock_n1_rc;
static int mock_secboot_rc;
static bool mock_low_map_ok;
static bool mock_gpu_fw_ok;

static u64 seen_cfg_flags;
static int mtp_clear_calls, mtp_stop_calls, quarantine_calls, hv_start_calls;
static int usb_release_calls, hpm_restore_calls, logstrip_start_calls, reboot_calls;
static int n1_prop_inserts, mtp_prop_inserts, unified_prop_inserts;
static u32 mtp_prop_val;
static u64 seen_guest_ba_phys, seen_guest_ba_mem_size, seen_mu_base, seen_mu_clean_size;

static void add_carveout_prop(const char *name, u64 base, u64 size)
{{
    assert(mock_prop_count < MAX_PROPS);
    u64 pair[2] = {{ base, size }};
    strncpy(mock_props[mock_prop_count].name, name, sizeof(mock_props[0].name) - 1);
    mock_props[mock_prop_count].name[sizeof(mock_props[0].name) - 1] = '\\0';
    memcpy(mock_props[mock_prop_count].value, pair, sizeof(pair));
    mock_props[mock_prop_count].size = sizeof(pair);
    mock_prop_count++;
}}

static int adt_path_offset(const void *t, const char *p)
{{
    (void)t;
    if (mock_has_cnode && !strcmp(p, "/chosen/carveout-memory-map"))
        return 1;
    return -1;
}}

static const void *adt_getprop(const void *t, int node, const char *name, u32 *len)
{{
    (void)t;
    if (node == 1) {{
        for (u32 i = 0; i < mock_prop_count; i++) {{
            if (!strcmp(mock_props[i].name, name)) {{
                if (len) *len = mock_props[i].size;
                return mock_props[i].value;
            }}
        }}
    }}
    return NULL;
}}

#define ADT_FOREACH_PROPERTY(a, node, prop)                                                        \\
    for (u32 _i = 0; _i < mock_prop_count; _i++)                                                   \\
        for (struct adt_property _p = {{mock_props[_i].name, mock_props[_i].value,                  \\
                                       mock_props[_i].size}},                                       \\
                                 *prop = &_p;                                                      \\
             prop; prop = NULL)

static const struct hv_soc_caps *hv_soc_caps_get(void) {{ return &mock_caps; }}
static void hv_t8103_prepare_board(bool s) {{ (void)s; }}
static int display_configure(const char *m) {{ (void)m; return 0; }}
static void display_shutdown(int m) {{ (void)m; }}
static void mdelay(u32 ms) {{ (void)ms; }}
static void hv_standalone_prepare_board(void) {{}}
static bool hv_absent_pmuv3(void) {{ return true; }}
static u64 heapblock_high_water(void) {{ return mock_heap_hw; }}
static bool hv_windows_mtp_reservation(u64 *b, u64 *s, bool *bg)
{{
    if (!mock_has_mtp) return false;
    if (b) *b = mock_mtp_stage;
    if (s) *s = mock_mtp_size;
    if (bg) *bg = mock_mtp_below;
    return true;
}}
static void hv_windows_mtp_clear_stale_dart(void) {{ mtp_clear_calls++; }}
static int hv_windows_configure(u64 flags) {{ seen_cfg_flags = flags; return 0; }}
static int hv_windows_secboot_attach_sep(void) {{ return 0; }}
static int hv_init(void) {{ return 0; }}
static void hv_start_step(int s) {{ (void)s; }}
static bool hv_standalone_map_low(void) {{ return mock_low_map_ok; }}
static int hv_map_hw(u64 f, u64 t, u64 s)
{{
    assert(f == t && s > 0 && ((f | s) & (SZ_16K - 1)) == 0);
    assert(s2_op_count < 128);
    s2_ops[s2_op_count++] = (struct s2_op){{ false, f, s }};
    return 0;
}}
static int hv_unmap(u64 f, u64 s)
{{
    assert(s > 0 && ((f | s) & (SZ_16K - 1)) == 0);
    assert(s2_op_count < 128);
    s2_ops[s2_op_count++] = (struct s2_op){{ true, f, s }};
    return 0;
}}
static int hv_map_hw_ngnre(u64 f, u64 t, u64 s) {{ (void)f; (void)t; (void)s; return 0; }}
static int hv_map_hook(u64 f, void *h, u64 s) {{ (void)f; (void)h; (void)s; return 0; }}
static int hv_windows_n1_acquire(void *d, size_t sz)
{{
    memset(d, mock_n1_rc == 0 ? 0x5a : 0, sz);
    return mock_n1_rc;
}}
static int hv_audio_j813_prepare(void) {{ return 0; }}
static bool hv_windows_secboot_has_nvstore(u32 *sz, u32 *gen)
{{ (void)sz; (void)gen; return false; }}
static bool hv_windows_gpu_fw_measure(struct windows_gpu_fw *fw)
{{
    memset(fw, 0x11, sizeof(*fw));
    return mock_gpu_fw_ok;
}}
static bool mock_afe_reset;
static int afe_prop_inserts;
static bool hv_windows_adt_set_or_insert(void *t, size_t *sz, size_t cap, const char *p,
                                         const char *name, const void *val, size_t vlen)
{{
    (void)t; (void)sz; (void)cap; (void)p;
    if (!strcmp(name, "aura,windows-n1-v1")) n1_prop_inserts++;
    if (!strcmp(name, "aura,mtp-afe-reset-hvc-v1")) afe_prop_inserts++;
    if (!strcmp(name, "aura,windows-mtp-disabled") && vlen == 4) {{
        mtp_prop_inserts++;
        memcpy(&mtp_prop_val, val, 4);
    }}
    if (!strcmp(name, HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY)) unified_prop_inserts++;
    return true;
}}
static bool hv_s2r_standby_wanted(void) {{ return false; }}
static bool hv_windows_afe_reset_offered(void) {{ return mock_afe_reset; }}
static int pmu_rtc_init(void) {{ return -1; }}
static int pmu_read_rtc_epoch(u64 *e) {{ (void)e; return -1; }}
static bool hv_rtc_ensure_hooked(u64 b, u64 s) {{ (void)b; (void)s; return false; }}
static void hv_soc_sleep_init(void) {{}}
static void hv_s2r_init(void) {{}}
static bool hv_t8103_laptop_panel(void) {{ return false; }}
static bool hv_windows_j313_gpu_handoff(u64 mt, struct hv_j313_gpu_regions *g)
{{ (void)mt; (void)g; return false; }}
static int hv_windows_secboot_prepare(void *t, size_t *sz, size_t cap, void *img, size_t isz,
                                      u64 gpb, u64 gsz, u64 nv)
{{ (void)t; (void)sz; (void)cap; (void)img; (void)isz; (void)gpb; (void)gsz; (void)nv; return mock_secboot_rc; }}
static void dc_civac_range(void *p, size_t sz)
{{
    (void)p;
    if (sz >= 0x1000000UL)
        seen_mu_clean_size = sz;
}}
static void sysop(const char *op) {{ (void)op; }}
static void ic_ialluis(void) {{}}
static u64 mrs(int r) {{ (void)r; return 24000000UL; }}
static bool hv_fast_ipi(void) {{ return true; }}
static int adt_path_offset_trace(const void *t, const char *p, int *o) {{ (void)t; (void)p; (void)o; return -1; }}
static int adt_get_reg(const void *t, int *p, const char *n, int i, u64 *a, u64 *s)
{{ (void)t; (void)p; (void)n; (void)i; (void)a; (void)s; return -1; }}
static void handle_standalone_uart(void) {{}}
static void usb_release_non_proxy_for_guest(int keep)
{{
    assert(keep == IODEV_MAX);
    usb_release_calls++;
}}
static void usb_hpm_restore_irqs(bool force) {{ (void)force; hpm_restore_calls++; }}
static void wdt_disarm_boot(void) {{}}
static bool hv_windows_trial_start(void) {{ return false; }}
static void wdt_disable(void) {{}}
static bool hv_logstrip_normal_hidden(bool soc_hide) {{ return soc_hide; }}
static void hv_logstrip_start(void) {{ logstrip_start_calls++; }}
static int smp_id(void) {{ return 0; }}
static void hv_windows_exit_record(const struct hv_exit_record *r) {{ (void)r; }}
static void hv_exit_step(int s) {{ (void)s; }}
static int hv_start(void *entry, u64 regs[4])
{{
    hv_start_calls++;
    seen_mu_base = (u64)entry;
    struct boot_args *gba = (struct boot_args *)regs[0];
    seen_guest_ba_phys = gba->phys_base;
    seen_guest_ba_mem_size = gba->mem_size;
    return 0;
}}
static void hv_windows_standalone_end(int r) {{ (void)r; }}
static void hv_fb_shadow_ctl(int op) {{ (void)op; }}
static void fb_set_active(bool a) {{ (void)a; }}
static int hv_native_aic_windows_active(void) {{ return 0; }}
static int hv_native_aic_windows_ready(void) {{ return 0; }}
static void iodev_console_flush(void) {{}}
static void flush_and_reboot(void) {{ reboot_calls++; }}
static bool hv_windows_mtp_stop(void) {{ mtp_stop_calls++; return true; }}
static void hv_windows_quarantine(void) {{ quarantine_calls++; }}
static void hv_t6050_standalone_map_sgx_regions(const void *g, u64 b, u64 t)
{{ (void)g; (void)b; (void)t; }}
static void hv_t8132_power_wireless_rail(void) {{}}
static bool hv_t8132_trim_standalone_layout(u64 orig_mem_top, u64 *g, u64 *t)
{{ (void)orig_mem_top; (void)g; (void)t; return true; }}
static bool hv_t8132_publish_chosen_props(void *a, size_t *sz, size_t cap)
{{ (void)a; (void)sz; (void)cap; return true; }}
static void hv_t8132_finish_standalone_setup(void *a, size_t sz, u64 t)
{{ (void)a; (void)sz; (void)t; }}
static void hv_t8132_standalone_cleanup(void) {{}}
static int hv_pcie_t6030_power_rails(void) {{ return -1; }}
static int hv_pcie_t6030_handoff(u64 gt, u64 pt) {{ (void)gt; (void)pt; return -1; }}
static void hv_pcie_t6030_teardown(void) {{}}

{is_fn}
{ov_fn}
{trim_fn}
{headroom_fn}
{high_fn}
{boot_fn}

static bool s2_is_mapped(u64 addr)
{{
    bool mapped = false;
    for (size_t i = 0; i < s2_op_count; i++) {{
        if (addr >= s2_ops[i].pa && addr < s2_ops[i].pa + s2_ops[i].size)
            mapped = !s2_ops[i].unmap;
    }}
    return mapped;
}}

/* Backing memory window for host execution (768 MiB virtual arena). */
static u8 *arena;
static const size_t ARENA_SIZE = 768UL << 20;

/* Populate a realistic J813 (T8142) /chosen/carveout-memory-map inside arena:
 *   - region-id-24: usable OS DRAM [phys_base, +704M) -> orig_mem_top = +720M
 *   - region-id-45: boot-object RAM [+64M, +576M)
 *   - region-id-46..166: interior XNU/Exclave sub-regions starting right at +576M!
 *   - region-id-218: hardware MTE2 tag storage [+688M, +720M) (32 MiB at top of region-id-24)
 *   - region-id-4 / region-id-2 & mcc_carveouts[]: TZ carveouts in RAM-HIGH [+736M, +768M) */
static void setup_j813_carveouts(void)
{{
    mock_prop_count = 0;
    mock_has_cnode = true;
    u64 orig_mem_top = cur_boot_args.phys_base + cur_boot_args.mem_size; /* ram_base + 720M */
    add_carveout_prop("region-id-24",  cur_boot_args.phys_base, cur_boot_args.mem_size);
    add_carveout_prop("region-id-45",  ram_base + (64UL << 20), 512UL << 20);
    add_carveout_prop("region-id-46",  ram_base + (576UL << 20), 32UL << 20);
    add_carveout_prop("region-id-48",  ram_base + (608UL << 20), 32UL << 20);
    add_carveout_prop("region-id-166", ram_base + (640UL << 20), 16UL << 20);
    add_carveout_prop("region-id-218", orig_mem_top - (32UL << 20), 32UL << 20);
    add_carveout_prop("region-id-4",   ram_base + (736UL << 20), 16UL << 20);
    add_carveout_prop("region-id-2",   ram_base + (752UL << 20), 16UL << 20);
    mcc_carveouts[0] = (struct mcc_carveout){{ ram_base + (736UL << 20), 16UL << 20 }};
    mcc_carveouts[1] = (struct mcc_carveout){{ ram_base + (752UL << 20), 16UL << 20 }};
    mcc_carveout_count = 2;
}}

static void reset_case(void)
{{
    memset(&mock_caps, 0, sizeof(mock_caps));
    mock_caps.name = "T8142";
    mock_caps.supports_nv2 = true;
    mock_caps.soft_gic_cpuif = true;
    mock_caps.release_non_proxy_usb = true;
    mock_caps.restore_hpm_irqs = true;
    mock_caps.standalone_cpufreq_init = true;
    mock_caps.standalone_cpufreq_marker = true;
    mock_caps.standalone_launcher_map = true;
    mock_caps.standalone_no_tso = true;
    mock_caps.standalone_guest_compat = true;
    mock_caps.standalone_mtp = true;
    mock_caps.standalone_n1 = true;
    mock_caps.standalone_unified_display = true;

    chip_id = T8142;
    ram_base = (u64)arena;
    mem_size_actual = ARENA_SIZE; /* phys_top = ram_base + 768M */
    cur_boot_args.phys_base = ram_base + (16UL << 20);
    cur_boot_args.virt_base = cur_boot_args.phys_base;
    cur_boot_args.mem_size = (704UL << 20); /* orig_mem_top = ram_base + 720M; RAM-HIGH = [720M, 768M) */
    cur_boot_args.devtree = mock_adt_src;
    cur_boot_args.devtree_size = sizeof(mock_adt_src);
    cur_boot_args.video.base = 0;
    cur_boot_args.video.stride = 2880 * 4;
    cur_boot_args.video.width = 2880;
    cur_boot_args.video.height = 1864;
    cur_boot_args.video.depth = 30;

    setup_j813_carveouts();

    mock_heap_hw = ram_base + (128UL << 20);
    mock_has_mtp = true;
    mock_mtp_stage = ram_base + (512UL << 20);
    mock_mtp_size = 2UL << 20;
    mock_mtp_below = true;
    mock_n1_rc = 0;
    mock_secboot_rc = 0;
    mock_low_map_ok = true;
    mock_gpu_fw_ok = true;

    standalone_mu_active = false;
    hv_windows_hib_requested = false;
    hv_windows_hib_fb = 0;
    seen_cfg_flags = 0;
    s2_op_count = 0;
    mtp_clear_calls = mtp_stop_calls = quarantine_calls = hv_start_calls = 0;
    usb_release_calls = hpm_restore_calls = logstrip_start_calls = reboot_calls = 0;
    n1_prop_inserts = mtp_prop_inserts = unified_prop_inserts = afe_prop_inserts = 0;
    mock_afe_reset = false;
    mtp_prop_val = 99;
    seen_guest_ba_phys = seen_guest_ba_mem_size = seen_mu_base = seen_mu_clean_size = 0;
}}

int main(void)
{{
    void *raw = NULL;
    assert(posix_memalign(&raw, 32UL << 20, ARENA_SIZE) == 0 && raw != NULL);
    arena = raw;

    static u8 mu_img[0x1d88000];
    memset(mu_img, 0xaa, sizeof(mu_img));

    /* Case 1: n1_rc == -2 MUST quarantine via fail:, NOT release USB, NOT enter hv_start()! */
    reset_case();
    mock_n1_rc = -2;
    assert(hv_boot_windows_mu_standalone(mu_img, sizeof(mu_img)) == -1);
    assert(mtp_clear_calls == 1 && mtp_stop_calls == 1 && quarantine_calls == 1);
    assert(hv_windows_hib_fb == 0 && standalone_mu_active == false);
    assert(usb_release_calls == 0 && hpm_restore_calls == 0 && hv_start_calls == 0);

    /* Case 2: Live-J813 non-hib boot (with region-id-46..166 at +576M & region-id-218 at +688M):
     *   - boot_end crosses +576M (region-id-46) -> NO cascade across region-id-46..166!
     *   - mem_top trimmed strictly below region-id-218 (+688M).
     *   - region-id-218 [+688M, +720M) is NOT mapped RW in Stage-2!
     *   - RAM-HIGH GPU/DCP buffer [+720M, +736M) IS mapped; MCC TZ [+736M, +768M) is NOT mapped!
     *   - GPU FW measurement failure withholds aura,windows-unified-display-v1! */
    reset_case();
    mock_n1_rc = -1;
    mock_gpu_fw_ok = false;
    assert(hv_boot_windows_mu_standalone(mu_img, sizeof(mu_img)) == 0);
    assert(hv_start_calls == 1 && usb_release_calls == 1 && hpm_restore_calls == 1);
    assert(quarantine_calls == 0 && n1_prop_inserts == 0 && unified_prop_inserts == 0);
    assert(afe_prop_inserts == 0);
    assert(seen_guest_ba_phys == ram_base + (528UL << 20)); /* NO cascade to +656M! */
    assert(seen_guest_ba_phys + seen_guest_ba_mem_size == ram_base + (688UL << 20));
    /* Stage-2 checks: region-id-218 [+688M, +720M) MUST NOT be mapped! */
    assert(s2_is_mapped(ram_base + (528UL << 20)));
    assert(s2_is_mapped(ram_base + (688UL << 20) - SZ_16K));
    assert(!s2_is_mapped(ram_base + (688UL << 20)));
    assert(!s2_is_mapped(ram_base + (704UL << 20)));
    assert(!s2_is_mapped(ram_base + (720UL << 20) - SZ_16K));
    /* RAM-HIGH iBoot buffers [+720M, +736M) mapped; MCC TZ [+736M, +768M) unmapped! */
    assert(s2_is_mapped(ram_base + (720UL << 20)));
    assert(s2_is_mapped(ram_base + (736UL << 20) - SZ_16K));
    assert(!s2_is_mapped(ram_base + (736UL << 20)));
    assert(!s2_is_mapped(ram_base + (752UL << 20)));
    /* Verify 2 MiB mu_slot tail zeroed & cache-cleaned. */
    assert(((const u8 *)seen_mu_base)[sizeof(mu_img)] == 0x00);
    assert(((const u8 *)seen_mu_base)[0x1e00000 - 1] == 0x00);
    assert(seen_mu_clean_size == 0x1e00000UL);

    /* Case 3: Live-J813 winhib=1 boot: guest_base=+576M overlaps region-id-46..166 (XNU software
     *         sub-regions) -> MUST SUCCEED (NOT broken by region-id-46!), keep region-id-218
     *         unmapped, and publish aura,windows-unified-display-v1 when gpu_fw succeeds! */
    reset_case();
    hv_windows_hib_requested = true;
    mock_afe_reset = true;
    assert(hv_boot_windows_mu_standalone(mu_img, sizeof(mu_img)) == 0);
    assert(hv_start_calls == 1 && n1_prop_inserts == 1 && unified_prop_inserts == 1);
    assert(afe_prop_inserts == 1);
    assert(seen_guest_ba_phys == ram_base + (576UL << 20));
    assert(hv_windows_hib_fb == ram_base + (544UL << 20));
    assert(seen_guest_ba_phys + seen_guest_ba_mem_size == ram_base + (688UL << 20));
    assert(!s2_is_mapped(ram_base + (688UL << 20)));
    assert(!s2_is_mapped(ram_base + (720UL << 20) - SZ_16K));

    /* Case 4: Failure AFTER winhib=1 sets hv_windows_hib_fb clears hv_windows_hib_fb = 0,
     *         quarantines, and does NOT release USB! */
    reset_case();
    hv_windows_hib_requested = true;
    mock_secboot_rc = -1;
    assert(hv_boot_windows_mu_standalone(mu_img, sizeof(mu_img)) == -1);
    assert(mtp_stop_calls == 1 && quarantine_calls == 1);
    assert(hv_windows_hib_fb == 0 && standalone_mu_active == false);
    assert(usb_release_calls == 0 && hv_start_calls == 0);

    /* Case 5: +4 GiB MTP (T6030/T6050: below_guest = false) with winhib=1 preserves +512 MiB
     *         guest_base (0 RAM lost!), reserves standalone_mu_slot_min_mb=32, enables NV2,
     *         and respects standalone_hide_logstrip=true. */
    reset_case();
    chip_id = T6050;
    mock_caps.name = "T6050";
    mock_caps.standalone_hide_logstrip = true;
    mock_caps.standalone_nested_el2 = true;
    mock_caps.standalone_mu_slot_min_mb = 32;
    mock_mtp_stage = ram_base + (4UL << 30);
    mock_mtp_below = false;
    hv_windows_hib_requested = true;
    memset(arena + (512UL << 20) + (18UL << 20), 0xee, 32UL << 20);
    assert(hv_boot_windows_mu_standalone(mu_img, sizeof(mu_img)) == 0);
    assert(hv_start_calls == 1 && seen_guest_ba_phys == ram_base + (512UL << 20));
    assert(hv_windows_hib_fb == ram_base + (480UL << 20));
    assert(logstrip_start_calls == 0 && (seen_cfg_flags & HV_WINDOWS_NESTED_EL2) != 0);
    assert(((const u8 *)seen_mu_base)[(32UL << 20) - 1] == 0x00);
    assert(seen_mu_clean_size == (32UL << 20));

    /* Case 6: Payload overlapping in-guest MTP staging fails closed via fail:! */
    reset_case();
    mock_mtp_stage = ram_base + (532UL << 20);
    mock_mtp_below = false;
    mock_heap_hw = ram_base + (440UL << 20);
    assert(hv_boot_windows_mu_standalone(mu_img, sizeof(mu_img)) == -1);
    assert(mtp_stop_calls == 1 && quarantine_calls == 1 && usb_release_calls == 0 && hv_start_calls == 0);

    free(raw);
    puts("PASS standalone_lifecycle_e2e");
    return 0;
}}
"""
    out = _compile_and_run(tmp_path, "standalone_lifecycle_e2e", harness, extra_flags=(f"-I{WIN}",))
    assert "PASS standalone_lifecycle_e2e" in out
