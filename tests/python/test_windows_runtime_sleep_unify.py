# SPDX-License-Identifier: MIT
"""E2E & contract test suite for Aura Windows runtime-ADT audio/Touch ID gating and hv_sleep parity.

Failure modes written before implementation:
1. Makefile runtime-ADT defaults & overrides under WINDOWS=1:
   - Omitting WINDOWS_AUDIO / WINDOWS_TOUCHID under WINDOWS=1 must default both to 1 in CFG
     and default FILE_LIMIT ?= 0x200000 (below J804's 0x234000 DCP __OS_LOG boundary) so a
     single ESP Stage 2 Windows image works across every eligible Mac without board flags.
   - Explicit WINDOWS_AUDIO=0 / WINDOWS_TOUCHID=0 / FILE_LIMIT=... overrides must be honored.
   - Non-Windows builds (Stage 1 and Linux ESP Stage 2) must NEVER inherit WINDOWS_AUDIO,
     WINDOWS_TOUCHID, or a raised FILE_LIMIT (default _file_limit stays 0x120000).
2. Runtime no-op safety & live-ADT gating of src/hv/windows/hv_audio_j813.c (compiled C ASan/UBSan):
   - Non-T8142 SoCs (M1..M6, A18 Pro, Ultra) and non-J813/J815/J704 T8142 boards must return 0
     immediately with zero allocations, zero MMIO, zero Stage-2 calls, and ready() == false.
   - NULL ADT or missing /arm-io/aop or /arm-io/dart-aop, non-dart,t8110 compatible, undersized
     reg, or faulting T8110_PROTECT read must fail closed BEFORE allocating the 16 MiB arena and
     restore exc_guard == GUARD_OFF.
   - Valid T8142 J813 (4 amps), J815 (6 amps), and J704 (6 amps) resolve dart-aop dynamically
     from live ADT reg[0] (never touching hardcoded 0x390FC0000UL), map streams 0/1/8/11 into
     vacant root slots without altering TCR/TTBR/PROTECT, flush TLBs, populate J8AU+J3XT
     handoff + ADT speaker/IMU metadata, and map arena RW + handoff RO.
   - An occupied root slot on SID 0 refuses audio cleanly without clobbering firmware PTEs.
3. Runtime no-op safety of src/hv/windows/hv_sep_j804.c (compiled C ASan/UBSan):
   - Calling hv_sep_j804_board_supported() with adt == NULL must return false WITHOUT latching
     sep_hw_probed = true so subsequent valid ADT discovery still succeeds.
   - Desktops (no biosensor,mesa) and unsupported rails fail closed: board_supported() == false,
     prepare() returns 0 with zero allocations/MMIO/Stage-2 calls, snapshot_xart_nvme() returns
     -1 with zero NVMe calls, and xart_hvc() returns error without dereferencing null buffers.
4. Retired hv_cppc.c & live-ADT CPUFreq OPP audit:
   - Legacy J804 carrier hv_cppc.{c,h} stays deleted (retired in Wave 5 f52d4069).
   - src/cpufreq.c already reads live ADT voltage-states*-sram ladders across M1-M6 via
     cluster_ladder().
5. hv_sleep.c SoC descriptor completeness & MMIO safety (compiled C ASan/UBSan):
   - T6040 (M4 Pro) enables boot cluster power gates 0x50282c000 / 0x50282c040 (matching kboot.c).
   - T8140 (A18 Pro) toggles standby CPM power gates 0x300724060 / 0x300724068 on PREPARE/RESUME.
   - T6050 (M5 Pro) and T6051 (M5 Max) toggle all 3 standby CPM power gates 0x28062c120 /
     0x28062c128 / 0x28062c130 on PREPARE/RESUME and run EL2 WFI on ENTER_IDLE.
   - Unmapped MMIO addresses in cluster_pwrgate_addrs or cpm_pwrgate_addrs are skipped cleanly
     without reading or writing hardware.
   - Dual-die Ultra SoCs (T6002, T6022, T6032) stay disabled in hv_sleep_soc_table[] until
     multi-die Die 1 bases are verified; T8152 keeps its descriptor while refusing PREPARE/IDLE.
"""

import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from host_compiler import host_cc  # noqa: E402
from test_windows_t8152_sep import SEP_STUBS  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"


def _asan_env():
    env = os.environ.copy()
    opts = env.get("ASAN_OPTIONS", "")
    if "detect_leaks=" not in opts:
        env["ASAN_OPTIONS"] = f"{opts}:detect_leaks=0" if opts else "detect_leaks=0"
    return env


def _make_bin():
    for cand in ("gmake", "make"):
        p = shutil.which(cand)
        if not p:
            continue
        ver = subprocess.run([p, "--version"], capture_output=True, text=True).stdout
        if "GNU Make 4" in ver or "GNU Make 5" in ver:
            return p
    pytest.skip("GNU Make 4+ required")


def _eval_makefile(*args):
    make = _make_bin()
    probe = "print-probe:; @echo CFG=$(CFG); echo FILE_LIMIT=$(FILE_LIMIT); echo LDFLAGS=$(LDFLAGS)"
    cmd = [make, "-s", "-f", str(REPO / "Makefile"), "--eval", probe, *args, "print-probe"]
    out = subprocess.run(cmd, cwd=REPO, check=True, capture_output=True, text=True).stdout
    vals = {}
    for line in out.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            vals[k.strip()] = v.strip()
    return vals


# ---- 1. Makefile WINDOWS_AUDIO / WINDOWS_TOUCHID / FILE_LIMIT defaults & overrides ------------

def test_makefile_windows_audio_touchid_and_file_limit_defaults():
    # Default WINDOWS=1 ESP Stage 2: both WINDOWS_AUDIO and WINDOWS_TOUCHID enabled, FILE_LIMIT=0x200000
    win_default = _eval_makefile("USE_CLANG=1", "RELEASE=1", "CHAINLOADING=1",
                                 "ESP_STAGE2=1", "WINDOWS=1")
    cfg = set(win_default["CFG"].split())
    assert {"AURA_WINDOWS", "ESP_STAGE2", "WINDOWS_AUDIO", "WINDOWS_TOUCHID"} <= cfg
    assert win_default["FILE_LIMIT"] == "0x200000"
    assert "--defsym=_file_limit_override=0x200000" in win_default["LDFLAGS"]

    # Explicit =0 overrides disable WINDOWS_AUDIO and/or WINDOWS_TOUCHID cleanly
    win_off = _eval_makefile("USE_CLANG=1", "RELEASE=1", "CHAINLOADING=1", "ESP_STAGE2=1",
                             "WINDOWS=1", "WINDOWS_AUDIO=0", "WINDOWS_TOUCHID=0",
                             "FILE_LIMIT=0x1e0000")
    cfg_off = set(win_off["CFG"].split())
    assert "AURA_WINDOWS" in cfg_off
    assert "WINDOWS_AUDIO" not in cfg_off
    assert "WINDOWS_TOUCHID" not in cfg_off
    assert win_off["FILE_LIMIT"] == "0x1e0000"
    assert "--defsym=_file_limit_override=0x1e0000" in win_off["LDFLAGS"]

    # Independent single overrides
    win_audio_only = _eval_makefile("USE_CLANG=1", "WINDOWS=1", "WINDOWS_TOUCHID=0")
    cfg_ao = set(win_audio_only["CFG"].split())
    assert "WINDOWS_AUDIO" in cfg_ao and "WINDOWS_TOUCHID" not in cfg_ao

    win_touch_only = _eval_makefile("USE_CLANG=1", "WINDOWS=1", "WINDOWS_AUDIO=0")
    cfg_to = set(win_touch_only["CFG"].split())
    assert "WINDOWS_TOUCHID" in cfg_to and "WINDOWS_AUDIO" not in cfg_to

    # Non-Windows Stage 1 and Linux ESP Stage 2 must NOT get WINDOWS_AUDIO, WINDOWS_TOUCHID, or FILE_LIMIT
    for extra in (("CHAINLOADING=1",), ("CHAINLOADING=1", "ESP_STAGE2=1")):
        non_win = _eval_makefile("USE_CLANG=1", "RELEASE=1", *extra)
        cfg_nw = set(non_win["CFG"].split())
        assert "WINDOWS_AUDIO" not in cfg_nw
        assert "WINDOWS_TOUCHID" not in cfg_nw
        assert non_win["FILE_LIMIT"] == ""
        assert "_file_limit_override" not in non_win["LDFLAGS"]


# ---- 2. Compiled C E2E test for src/hv/windows/hv_audio_j813.c --------------------------------

AUDIO_J813_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "types.h"
#include "soc.h"
#include "exception.h"
#include "hv.h"
#include "hv_audio_j813.h"

void *adt = NULL;
u32 chip_id = 0;
u32 board_id = 0;
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;

/* Allocation, MMIO, and Stage-2 instrumentation */
static int alloc_calls = 0;
static int mmio_reads = 0;
static int mmio_writes = 0;
static int map_hw_calls = 0;
static int map_hw_ro_calls = 0;
static u64 last_arena_ipa = 0, last_arena_pa = 0, last_arena_sz = 0;
static u64 last_handoff_ipa = 0, last_handoff_pa = 0, last_handoff_sz = 0;

void *host_memalign(size_t align, size_t size)
{
    alloc_calls++;
    void *p = NULL;
    if (posix_memalign(&p, align < sizeof(void *) ? sizeof(void *) : align, size) != 0)
        return NULL;
    return p;
}

int hv_map_hw(u64 from, u64 to, u64 size)
{
    map_hw_calls++;
    last_arena_ipa = from;
    last_arena_pa = to;
    last_arena_sz = size;
    return 0;
}

int hv_map_hw_ro(u64 from, u64 to, u64 size)
{
    map_hw_ro_calls++;
    last_handoff_ipa = from;
    last_handoff_pa = to;
    last_handoff_sz = size;
    return 0;
}

/* Mock ADT */
#define MAX_NODES 24
#define MAX_PROPS 16
struct mprop { char name[40]; u8 data[160]; u32 len; };
struct mnode {
    char path[64];
    char name[32];
    int parent;
    u64 reg_base;
    u64 reg_size;
    bool has_reg;
    struct mprop props[MAX_PROPS];
    unsigned nprops;
};
static struct mnode nodes[MAX_NODES];
static unsigned nnodes;
static int dummy_adt = 1;

static void adt_reset(void) { memset(nodes, 0, sizeof(nodes)); nnodes = 0; adt = &dummy_adt; }
static int adt_add(const char *path, int parent)
{
    assert(nnodes < MAX_NODES);
    int id = (int)nnodes++;
    snprintf(nodes[id].path, sizeof(nodes[id].path), "%s", path);
    const char *slash = strrchr(path, '/');
    snprintf(nodes[id].name, sizeof(nodes[id].name), "%s", slash ? slash + 1 : path);
    nodes[id].parent = parent;
    return id;
}
static void adt_set_reg0(int id, u64 base, u64 size)
{
    nodes[id].reg_base = base;
    nodes[id].reg_size = size;
    nodes[id].has_reg = true;
}
static void adt_set_prop(int id, const char *name, const void *data, u32 len)
{
    struct mnode *n = &nodes[id];
    assert(n->nprops < MAX_PROPS && len <= sizeof(n->props[0].data));
    struct mprop *p = &n->props[n->nprops++];
    snprintf(p->name, sizeof(p->name), "%s", name);
    memcpy(p->data, data, len);
    p->len = len;
}
static void adt_set_str(int id, const char *name, const char *s)
{
    adt_set_prop(id, name, s, (u32)strlen(s) + 1);
}
static void adt_set_u64(int id, const char *name, u64 v) { adt_set_prop(id, name, &v, 8); }

int adt_path_offset(const void *a, const char *path)
{
    assert(a != NULL);
    for (unsigned i = 0; i < nnodes; i++)
        if (!strcmp(nodes[i].path, path))
            return (int)i;
    return -1;
}
int adt_path_offset_trace(const void *a, const char *path, int *offsets)
{
    int id = adt_path_offset(a, path);
    if (id >= 0 && offsets) offsets[0] = id;
    return id;
}
const void *adt_getprop(const void *a, int node, const char *name, u32 *lenp)
{
    assert(a != NULL);
    if (node < 0 || (unsigned)node >= nnodes) return NULL;
    struct mnode *n = &nodes[node];
    for (unsigned i = 0; i < n->nprops; i++) {
        if (!strcmp(n->props[i].name, name)) {
            if (lenp) *lenp = n->props[i].len;
            return n->props[i].data;
        }
    }
    return NULL;
}
int adt_getprop_copy(const void *a, int node, const char *name, void *out, size_t size)
{
    u32 len = 0;
    const void *p = adt_getprop(a, node, name, &len);
    if (!p || len != size) return -1;
    memcpy(out, p, size);
    return (int)len;
}
int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    assert(a != NULL && !strcmp(prop, "reg"));
    int id = path[0];
    if (id < 0 || (unsigned)id >= nnodes || idx != 0 || !nodes[id].has_reg)
        return -1;
    if (addr) *addr = nodes[id].reg_base;
    if (size) *size = nodes[id].reg_size;
    return 0;
}
bool adt_is_compatible(const void *a, int node, const char *compat)
{
    u32 len = 0;
    const char *p = adt_getprop(a, node, "compatible", &len);
    return p && len > 0 && !strcmp(p, compat);
}
int adt_get_child_count(const void *a, int offset)
{
    assert(a != NULL);
    int c = 0;
    for (unsigned i = 0; i < nnodes; i++)
        if (nodes[i].parent == offset) c++;
    return c;
}
int adt_first_child_offset(const void *a, int offset)
{
    assert(a != NULL);
    for (unsigned i = 0; i < nnodes; i++)
        if (nodes[i].parent == offset) return (int)i;
    return -1;
}
int adt_next_sibling_offset(const void *a, int offset)
{
    assert(a != NULL);
    if (offset < 0 || (unsigned)offset >= nnodes) return -1;
    int p = nodes[offset].parent;
    for (unsigned i = (unsigned)offset + 1; i < nnodes; i++)
        if (nodes[i].parent == p) return (int)i;
    return -1;
}

/* Modeled dart-aop registers + four-level roots */
static u64 mock_dart_base = 0x590FC0000ULL; /* deliberately NOT hardcoded 0x390FC0000 */
static bool mock_protect_fault = false;
static u32 mock_protect = 0x1;
static u32 mock_tcr[16];
static u32 mock_ttbr[16];
static u32 mock_flushed_mask = 0;
static u64 mock_root_tables[4][64];
static const u64 mock_root_pas[4] = {
    0x800100000ULL, 0x800104000ULL, 0x800108000ULL, 0x80010c000ULL,
};
static const u32 mock_sids[4] = {0, 1, 8, 11};

static int root_idx_for_pa(u64 root)
{
    for (int i = 0; i < 4; i++)
        if (mock_root_pas[i] == root) return i;
    return -1;
}

u64 host_audio_root_read64(u64 root, u32 idx)
{
    int r = root_idx_for_pa(root);
    assert(r >= 0 && idx < 64);
    return mock_root_tables[r][idx];
}

void host_audio_root_write64(u64 root, u32 idx, u64 val)
{
    int r = root_idx_for_pa(root);
    assert(r >= 0 && idx < 64);
    mock_root_tables[r][idx] = val;
}

void udelay(u32 us) { (void)us; }

u32 read32(u64 addr)
{
    mmio_reads++;
    /* Hardcoded J813 PA must NEVER be touched when ADT places dart-aop elsewhere! */
    assert(addr < 0x390FC0000ULL || addr >= 0x390FD0000ULL);
    assert(addr >= mock_dart_base && addr < mock_dart_base + 0x4000ULL);
    u64 off = addr - mock_dart_base;
    if (off == 0x200ULL) {
        if (mock_protect_fault) {
            exc_count++;
            return 0xffffffffU;
        }
        return mock_protect;
    }
    if (off == 0x04ULL)
        return 0; /* PARAMS2 (no CTC_FLUSH on v1) */
    if (off == 0x08ULL)
        return 0x201U; /* PARAMS3 (T8110 v2.1) */
    if (off == 0x80ULL)
        return 0; /* TLB flush complete */
    if (off == 0x600ULL)
        return 0; /* CTC_FLUSH complete */
    if (off >= 0x1000ULL && off < 0x1040ULL)
        return mock_tcr[(off - 0x1000ULL) / 4ULL];
    if (off >= 0x1400ULL && off < 0x1440ULL)
        return mock_ttbr[(off - 0x1400ULL) / 4ULL];
    assert(!"unexpected dart-aop read32");
    return 0;
}

void write32(u64 addr, u32 val)
{
    mmio_writes++;
    assert(addr == mock_dart_base + 0x80ULL); /* ONLY TLB_CMD may ever be written */
    assert((val & (1U << 8)) != 0);
    u32 sid = val & 0xffU;
    mock_flushed_mask |= (1U << sid);
}

static void reset_hw(void)
{
    hv_audio_j813_host_reset();
    alloc_calls = 0;
    mmio_reads = 0;
    mmio_writes = 0;
    map_hw_calls = 0;
    map_hw_ro_calls = 0;
    last_arena_ipa = last_arena_pa = last_arena_sz = 0;
    last_handoff_ipa = last_handoff_pa = last_handoff_sz = 0;
    exc_guard = GUARD_OFF;
    exc_count = 0;
    mock_protect_fault = false;
    mock_flushed_mask = 0;
    memset(mock_tcr, 0, sizeof(mock_tcr));
    memset(mock_ttbr, 0, sizeof(mock_ttbr));
    memset(mock_root_tables, 0, sizeof(mock_root_tables));
    for (int i = 0; i < 4; i++) {
        u32 sid = mock_sids[i];
        mock_tcr[sid] = (1U << 0) | (1U << 3); /* TRANSLATE | FOUR_LEVEL */
        mock_ttbr[sid] = (u32)(((mock_root_pas[i] >> 14) << 2) | 1U);
    }
}

static void build_t8142_audio_adt(u32 n_amps, bool with_aop, bool with_dart, const char *dart_compat,
                                  u64 dart_size)
{
    adt_reset();
    int root = adt_add("/", -1);
    int chosen = adt_add("/chosen", root);
    adt_set_u64(chosen, "dram-base", 0x800000000ULL);
    adt_set_u64(chosen, "dram-size", 0x400000000ULL);

    int arm_io = adt_add("/arm-io", root);
    if (with_aop) {
        int aop = adt_add("/arm-io/aop", arm_io);
        int nub = adt_add("/arm-io/aop/iop-aop-nub", aop);
        int accel = adt_add("/arm-io/aop/iop-aop-nub/accel", nub);
        u8 cal[4 + 8 + 4] = {0, 0, 1, 1, 0, 0, 0, 0, 4, 0, 0, 0, 0xaa, 0xbb, 0xcc, 0xdd};
        adt_set_prop(accel, "accel-range-intr-cal", cal, sizeof(cal));
    }
    if (with_dart) {
        int dart = adt_add("/arm-io/dart-aop", arm_io);
        adt_set_str(dart, "compatible", dart_compat);
        adt_set_reg0(dart, mock_dart_base, dart_size);
    }
    int i2c3 = adt_add("/arm-io/i2c3", arm_io);
    int spk = adt_add("/arm-io/i2c3/audio-speaker", i2c3);
    u8 bop[24];
    memset(bop, 0x42, sizeof(bop));
    adt_set_prop(spk, "bop-config", bop, sizeof(bop));
    u8 dcblk[2] = {0x12, 0x34};
    adt_set_prop(spk, "amp-dcblocker-config", dcblk, sizeof(dcblk));
    u8 spkcfg[16];
    memset(spkcfg, 0x77, sizeof(spkcfg));
    adt_set_prop(spk, "speaker-config", spkcfg, sizeof(spkcfg));
    for (u32 i = 0; i < n_amps; i++) {
        char path[64];
        snprintf(path, sizeof(path), "/arm-io/i2c3/audio-amp%u", i);
        int amp = adt_add(path, i2c3);
        adt_set_str(amp, "compatible", "audio-control,sn012776");
    }
}

int main(void)
{
    /* 1. Every non-T8142 Mac (M1..M6, A18 Pro, Ultra) is an immediate 0-alloc, 0-MMIO no-op */
    static const u32 non_t8142[] = {
        T8103, T6000, T6001, T6002, T8112, T6020, T6021, T6022,
        T8122, T6030, T6031, T6032, T6034, T8132, T6040, T6041,
        T8140, T6050, T6051, T8152,
    };
    for (size_t i = 0; i < sizeof(non_t8142) / sizeof(non_t8142[0]); i++) {
        reset_hw();
        build_t8142_audio_adt(4, true, true, "dart,t8110", 0xc000);
        chip_id = non_t8142[i];
        board_id = 0x24;
        assert(hv_audio_j813_prepare() == 0);
        assert(!hv_audio_j813_ready());
        assert(alloc_calls == 0 && mmio_reads == 0 && mmio_writes == 0);
        assert(map_hw_calls == 0 && map_hw_ro_calls == 0);
    }

    /* 2. Unsupported T8142 board_id (e.g. desktop 0x00) is an immediate no-op */
    reset_hw();
    build_t8142_audio_adt(4, true, true, "dart,t8110", 0xc000);
    chip_id = T8142;
    board_id = 0x00;
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(alloc_calls == 0 && mmio_reads == 0 && mmio_writes == 0);

    /* 3. NULL ADT fails closed with zero allocations/MMIO */
    reset_hw();
    adt = NULL;
    chip_id = T8142;
    board_id = 0x24;
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(alloc_calls == 0 && mmio_reads == 0 && mmio_writes == 0);

    /* 4. Missing /arm-io/aop, missing /arm-io/dart-aop, wrong compat, small reg, or faulting
     *    T8110_PROTECT all fail closed BEFORE allocating the 16 MiB DMA arena */
    reset_hw();
    chip_id = T8142;
    board_id = 0x24;
    build_t8142_audio_adt(4, false, true, "dart,t8110", 0xc000);
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready() && alloc_calls == 0);

    reset_hw();
    build_t8142_audio_adt(4, true, false, "dart,t8110", 0xc000);
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready() && alloc_calls == 0);

    reset_hw();
    build_t8142_audio_adt(4, true, true, "dart,gen3", 0xc000);
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready() && alloc_calls == 0);

    reset_hw();
    build_t8142_audio_adt(4, true, true, "dart,t8110", 0x1000);
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready() && alloc_calls == 0);

    reset_hw();
    build_t8142_audio_adt(4, true, true, "dart,t8110", 0xc000);
    mock_protect_fault = true;
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(alloc_calls == 0 && exc_guard == GUARD_OFF);

    /* 5. Occupied root slot on SID 0 refuses cleanly without overwriting firmware's PTE */
    reset_hw();
    build_t8142_audio_adt(4, true, true, "dart,t8110", 0xc000);
    mock_root_tables[0][0x11000000000ULL >> 36] = 0xdeadbeef00000001ULL;
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(mock_root_tables[0][0x11000000000ULL >> 36] == 0xdeadbeef00000001ULL);
    assert(map_hw_calls == 0 && map_hw_ro_calls == 0);

    /* 6. Valid J813 (0x24, 4 amps), J815 (0x26, 6 amps), and J704 (0x22, 6 amps) succeed using
     *    synthetic live-ADT dart-aop base 0x590FC0000ULL */
    static const struct { u32 bid; u32 amps; } boards[] = {
        {0x24, 4}, {0x26, 6}, {0x22, 6},
    };
    for (size_t i = 0; i < 3; i++) {
        reset_hw();
        chip_id = T8142;
        board_id = boards[i].bid;
        build_t8142_audio_adt(boards[i].amps, true, true, "dart,t8110", 0xc000);
        assert(hv_audio_j813_prepare() == 0);
        assert(hv_audio_j813_ready());
        assert(map_hw_calls == 1 && last_arena_ipa == HV_AUDIO_ARENA_IPA &&
               last_arena_sz == HV_AUDIO_ARENA_SIZE);
        assert(map_hw_ro_calls == 1 && last_handoff_ipa == HV_AUDIO_HANDOFF_BASE &&
               last_handoff_sz == HV_AUDIO_HANDOFF_SIZE);
        assert(mock_flushed_mask == ((1U << 0) | (1U << 1) | (1U << 8) | (1U << 11)));
        const struct j804_audio_handoff *b = (const struct j804_audio_handoff *)(uintptr_t)last_handoff_pa;
        assert(b->magic == J804_AUDIO_HANDOFF_MAGIC && b->version == J804_AUDIO_HANDOFF_VERSION);
        assert((b->flags & (J804_AUDIO_FLAG_MIC_READY | J804_AUDIO_FLAG_JACK_READY |
                            J804_AUDIO_FLAG_SPKR_READY | J804_AUDIO_FLAG_BOP_VALID |
                            J804_AUDIO_FLAG_SENSOR_CAL_VALID)) ==
               (J804_AUDIO_FLAG_MIC_READY | J804_AUDIO_FLAG_JACK_READY |
                J804_AUDIO_FLAG_SPKR_READY | J804_AUDIO_FLAG_BOP_VALID |
                J804_AUDIO_FLAG_SENSOR_CAL_VALID));
        /* Idempotent second call does nothing */
        int prev_allocs = alloc_calls;
        assert(hv_audio_j813_prepare() == 0 && alloc_calls == prev_allocs);
    }

    puts("PASS audio_j813");
    return 0;
}
"""


def test_hv_audio_j813_runtime_safety_and_live_adt_e2e(tmp_path):
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    (stubs / "types.h").write_text(SEP_STUBS["types.h"])
    (stubs / "soc.h").write_text(
        SEP_STUBS["soc.h"] + "\n#define T6002 0x6002\n#define T6022 0x6022\n"
        "#define T6032 0x6032\n#define T6034 0x6034\n#define T8140 0x8140\n#define T6051 0x6051\n"
    )
    (stubs / "string.h").write_text(SEP_STUBS["string.h"])
    (stubs / "cpu_regs.h").write_text(SEP_STUBS["cpu_regs.h"])
    (stubs / "memory.h").write_text(SEP_STUBS["memory.h"])
    (stubs / "exception.h").write_text(SEP_STUBS["exception.h"])
    (stubs / "adt.h").write_text(SEP_STUBS["adt.h"])
    (stubs / "adt_gpio.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "#define ADT_GPIO_PIN_DATA     BIT(0)\n"
        "#define ADT_GPIO_PIN_MODE     GENMASK(3, 1)\n"
        "#define ADT_GPIO_PIN_MODE_IN  7\n"
        "#define ADT_GPIO_PIN_PERIPH   GENMASK(6, 5)\n"
        "#define ADT_GPIO_PIN_INPUT_EN BIT(9)\n"
        "struct adt_gpio_pin { u64 reg; bool active_high; };\n"
        "static inline int adt_gpio_function_pin(const void *adt, int node, const char *prop,\n"
        "                                        struct adt_gpio_pin *pin)\n"
        "{ (void)adt; (void)node; (void)prop; (void)pin; return 1; }\n"
    )
    (stubs / "hv.h").write_text(SEP_STUBS["hv.h"])
    (stubs / "utils.h").write_text(SEP_STUBS["utils.h"])
    (stubs / "malloc.h").write_text(
        "#pragma once\n#include <stdlib.h>\n"
        "void *host_memalign(size_t align, size_t size);\n"
        "#define memalign(a, s) host_memalign((a), (s))\n"
    )
    for name in ("hv_audio_j813.c", "hv_audio_j813.h"):
        shutil.copyfile(WIN / name, stubs / name)
    harness = tmp_path / "audio_host.c"
    harness.write_text(AUDIO_J813_HARNESS)
    exe = tmp_path / "audio_host"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-format",
         "-Wno-unknown-warning-option", "-Wno-unused-but-set-global",
         "-DHV_AUDIO_J813_HOST_TEST", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-iquote", str(stubs),
         str(harness), str(stubs / "hv_audio_j813.c"), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True,
                         env=_asan_env()).stdout
    assert "PASS audio_j813" in out


# ---- 3. Compiled C E2E test for hv_sep_j804.c NULL ADT + desktop no-op safety -----------------

SEP_NOOP_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "types.h"
#include "soc.h"
#include "exception.h"
#include "hv.h"
#include "nvme.h"
#include "dart.h"
#include "pmgr.h"
#include "hv_sep_j804.h"

void *adt = NULL;
u32 chip_id = T6032;
u32 board_id = 0x04;
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;

static int nvme_calls = 0, mmio_calls = 0, hv_calls = 0;

void aura_sha256(const void *data, size_t size, u8 digest[32])
{ (void)data; (void)size; memset(digest, 0x5a, 32); }
void host_sep_tlbi(u64 ap, u64 lo, u64 hi) { (void)ap; (void)lo; (void)hi; mmio_calls++; }
void host_sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi) { (void)pa; *lo = *hi = 0; mmio_calls++; }
void host_sep_mbox_stp(u64 pa, u64 lo, u64 hi) { (void)pa; (void)lo; (void)hi; mmio_calls++; }
void udelay(u32 us) { (void)us; }
u32 read32(u64 addr) { (void)addr; mmio_calls++; return 0; }
u64 read64(u64 addr) { (void)addr; mmio_calls++; return 0; }
void write32(u64 addr, u32 val) { (void)addr; (void)val; mmio_calls++; }
void write64(u64 addr, u64 val) { (void)addr; (void)val; mmio_calls++; }
int hv_unmap(u64 from, u64 size) { (void)from; (void)size; hv_calls++; return 0; }
int hv_map_hw(u64 from, u64 to, u64 size) { (void)from; (void)to; (void)size; hv_calls++; return 0; }
int hv_map_hw_ro(u64 from, u64 to, u64 size) { (void)from; (void)to; (void)size; hv_calls++; return 0; }
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size) { (void)from; (void)hook; (void)size; hv_calls++; return 0; }
void nvme_set_xart_fence(u32 n, u64 f, u64 l, bool w) { (void)n; (void)f; (void)l; (void)w; nvme_calls++; }
void nvme_xart_set_writable(bool w) { (void)w; nvme_calls++; }
void nvme_clear_fence(void) { nvme_calls++; }
bool nvme_identify_ns(u32 n, void *b) { (void)n; (void)b; nvme_calls++; return false; }
bool nvme_read_blocks(u32 n, u64 l, void *b, u32 c) { (void)n; (void)l; (void)b; (void)c; nvme_calls++; return false; }
bool nvme_xart_read_block(u64 l, void *b) { (void)l; (void)b; nvme_calls++; return false; }
dart_dev_t *dart_init(uintptr_t b, u8 d, bool k, enum dart_type_t t) { (void)b; (void)d; (void)k; (void)t; mmio_calls++; return NULL; }
int dart_map(dart_dev_t *d, uintptr_t i, void *b, size_t l) { (void)d; (void)i; (void)b; (void)l; mmio_calls++; return -1; }
void dart_shutdown(dart_dev_t *d) { (void)d; }
int pmgr_adt_power_enable(const char *p) { (void)p; return 0; }
int pmgr_adt_gate(const char *p, const char *prop, u32 idx, struct pmgr_gate *g)
{ (void)p; (void)prop; (void)idx; (void)g; return -1; }
int pmgr_device_gate(u8 d, u16 id, struct pmgr_gate *g) { (void)d; (void)id; (void)g; return -1; }
uintptr_t pmgr_psreg_by_name(int d, const char *n) { (void)d; (void)n; return 0; }

/* Minimal ADT mock: toggles between empty desktop ADT and NULL */
static int desktop_adt_storage = 1;
static int adt_probe_count = 0;

int adt_path_offset(const void *a, const char *path)
{
    assert(a != NULL);
    adt_probe_count++;
    if (!strcmp(path, "/arm-io")) return 1;
    return -1;
}
int adt_path_offset_trace(const void *a, const char *path, int *o)
{ int id = adt_path_offset(a, path); if (id >= 0 && o) o[0] = id; return id; }
int adt_get_child_count(const void *a, int off) { assert(a != NULL); (void)off; return 0; }
int adt_first_child_offset(const void *a, int off) { assert(a != NULL); (void)off; return -1; }
int adt_next_sibling_offset(const void *a, int off) { assert(a != NULL); (void)off; return -1; }
const char *adt_get_name(const void *a, int off) { assert(a != NULL); (void)off; return ""; }
const void *adt_getprop(const void *a, int n, const char *k, u32 *l)
{ assert(a != NULL); (void)n; (void)k; (void)l; return NULL; }
int adt_getprop_copy(const void *a, int n, const char *k, void *o, size_t s)
{ (void)a; (void)n; (void)k; (void)o; (void)s; return -1; }
int adt_get_reg(const void *a, int *p, const char *k, int i, u64 *ad, u64 *sz)
{ (void)a; (void)p; (void)k; (void)i; (void)ad; (void)sz; return -1; }
bool adt_is_compatible(const void *a, int n, const char *c)
{ assert(a != NULL); (void)n; (void)c; return false; }

int main(void)
{
    /* 1. NULL ADT returns false without crashing and WITHOUT latching sep_hw_probed */
    adt = NULL;
    assert(!hv_sep_j804_board_supported());
    assert(hv_sep_j804_prepare() == 0 && !hv_sep_j804_ready());
    assert(hv_sep_j804_snapshot_xart_nvme() == -1);
    assert(adt_probe_count == 0 && nvme_calls == 0 && mmio_calls == 0 && hv_calls == 0);

    /* 2. Once ADT becomes non-NULL (desktop with no biosensor,mesa), probe actually runs and
     *    returns clean no-op with zero NVMe/MMIO/Stage-2 side effects */
    adt = &desktop_adt_storage;
    assert(!hv_sep_j804_board_supported());
    assert(adt_probe_count == 1);
    assert(hv_sep_j804_prepare() == 0 && !hv_sep_j804_ready());
    assert(hv_sep_j804_snapshot_xart_nvme() == -1);
    assert(nvme_calls == 0 && mmio_calls == 0 && hv_calls == 0);

    /* 3. XART HVC fails closed while unprepared */
    u64 regs[4] = {HV_WINDOWS_J804_SEP_XART_CALL, HV_SEP_XART_OP_INFO, 0, 0};
    assert(hv_sep_j804_xart_hvc(regs));
    assert(regs[0] == HV_WINDOWS_J804_SEP_XART_ACK && regs[1] == 1);

    puts("PASS sep_noop");
    return 0;
}
"""


def test_hv_sep_j804_null_adt_and_desktop_noop_e2e(tmp_path):
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    for name, content in SEP_STUBS.items():
        if name == "soc.h":
            content += "\n#define T6032 0x6032\n#define T6051 0x6051\n#define T8140 0x8140\n"
        (stubs / name).write_text(content)
    for name in ("hv_sep_j804.c", "hv_sep_j804.h", "hv_s2r_sep.c", "hv_s2r_sep.h"):
        shutil.copyfile(WIN / name, stubs / name)
    for name in ("adt_gpio.c", "adt_gpio.h"):
        shutil.copyfile(REPO / "src" / name, stubs / name)
    harness = tmp_path / "sep_noop_host.c"
    harness.write_text(SEP_NOOP_HARNESS)
    exe = tmp_path / "sep_noop_host"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-format",
         "-Wno-unknown-warning-option", "-Wno-unused-but-set-global",
         "-DHV_SEP_J804_HOST_TEST", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-iquote", str(stubs),
         str(harness), str(stubs / "hv_sep_j804.c"), str(stubs / "hv_s2r_sep.c"),
         str(stubs / "adt_gpio.c"), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True,
                         env=_asan_env()).stdout
    assert "PASS sep_noop" in out


# ---- 4. Retired hv_cppc.c & live-ADT CPUFreq OPP audit ----------------------------------------

def test_hv_cppc_retired_and_cpufreq_uses_live_adt_ladders():
    assert not (WIN / "hv_cppc.c").exists()
    assert not (WIN / "hv_cppc.h").exists()
    cpufreq_c = (REPO / "src/cpufreq.c").read_text()
    assert "static int cluster_ladder(" in cpufreq_c
    assert '"/arm-io/pmgr"' in cpufreq_c
    assert '"voltage-states1-sram"' in cpufreq_c
    assert '"voltage-states5-sram"' in cpufreq_c
    assert '"cpu-perf-state0-index"' in cpufreq_c


# ---- 5. Compiled C E2E test for hv_sleep.c SoC parity & MMIO safety ---------------------------

HV_SLEEP_PARITY_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;

#define BIT(x) (1ULL << (x))
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1) & (~0ULL >> (63 - (h))))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define SZ_16K (16U * 1024U)
#define UNUSED(x) ((void)(x))
#define FIELD_GET(mask, val) (((val) & (mask)) >> __builtin_ctzll(mask))
#define FIELD_PREP(mask, val) (((u64)(val) << __builtin_ctzll(mask)) & (mask))

#define T8103 0x8103
#define T6000 0x6000
#define T6001 0x6001
#define T6002 0x6002
#define T8112 0x8112
#define T6020 0x6020
#define T6021 0x6021
#define T6022 0x6022
#define T8122 0x8122
#define T6030 0x6030
#define T6031 0x6031
#define T6032 0x6032
#define T6034 0x6034
#define T8132 0x8132
#define T6040 0x6040
#define T6041 0x6041
#define T8140 0x8140
#define T8142 0x8142
#define T6050 0x6050
#define T6051 0x6051
#define T8152 0x8152

typedef int spinlock_t;
#define SPINLOCK_INIT 0
#define DECLARE_SPINLOCK(n) spinlock_t n = SPINLOCK_INIT
static inline void spin_lock(spinlock_t *l) { assert(*l == 0); *l = 1; }
static inline void spin_unlock(spinlock_t *l) { assert(*l == 1); *l = 0; }

struct midr_part_features { bool apple_sysregs_unlocked; };
static struct midr_part_features mock_features = { .apple_sysregs_unlocked = false };
static const struct midr_part_features *cpu_features = &mock_features;
static u32 chip_id = T6051;
static u64 hv_rendezvous_pending = 0;

struct hv_soc_caps { bool supports_standby_wake; bool wfi_wipes_state; };
static struct hv_soc_caps mock_caps = { .supports_standby_wake = true, .wfi_wipes_state = false };
static bool mock_fast_ipi = true;
static const struct hv_soc_caps *hv_soc_caps_get(void) { return &mock_caps; }
static bool hv_fast_ipi(void) { return mock_fast_ipi; }
static void hv_standby_pacing_enter(u32 c) { UNUSED(c); }
static void hv_standby_pacing_exit(u32 c) { UNUSED(c); }
static int mcc_enable_cache(void) { return 0; }
static u64 mock_cntvct = 1000ULL;
static u64 get_ticks(void) { return mock_cntvct; }
static void udelay(u32 us) { mock_cntvct += us * 24ULL; }
#define HV_STANDBY_CLIENT_SLEEP BIT(1)
#define HCR_VI BIT(7)
#define HCR_VF BIT(6)
#define sysop(x) do { (void)(x); } while (0)
enum { REG_ISR_EL1 = 1, REG_HCR_EL2 = 2, REG_CNTFRQ_EL0 = 3, REG_CNTVCT_EL0 = 4 };
#define ISR_EL1 REG_ISR_EL1
#define HCR_EL2 REG_HCR_EL2
#define CNTFRQ_EL0 REG_CNTFRQ_EL0
#define CNTVCT_EL0 REG_CNTVCT_EL0
static u64 mrs(int r)
{
    if (r == REG_CNTFRQ_EL0) return 24000000ULL;
    if (r == REG_CNTVCT_EL0) return mock_cntvct;
    return 0;
}

/* Mock register bank + mmu_mapped override */
struct reg_entry { u64 addr; u32 val; u32 reads; u32 writes; };
static struct reg_entry regs[128];
static int nregs = 0;
static u64 unmapped_pa = 0;
static int el2_wfi_calls = 0;

static void regs_reset(void) { memset(regs, 0, sizeof(regs)); nregs = 0; unmapped_pa = 0; el2_wfi_calls = 0; }
static struct reg_entry *reg_find(u64 addr, bool create)
{
    for (int i = 0; i < nregs; i++)
        if (regs[i].addr == addr) return &regs[i];
    if (!create) return NULL;
    assert(nregs < 128);
    regs[nregs].addr = addr;
    return &regs[nregs++];
}
static void reg_seed(u64 addr, u32 val) { reg_find(addr, true)->val = val; }
static u32 read32(u64 addr)
{
    assert(addr != unmapped_pa);
    struct reg_entry *e = reg_find(addr, true);
    e->reads++;
    return e->val;
}
static void write32(u64 addr, u32 val)
{
    assert(addr != unmapped_pa);
    struct reg_entry *e = reg_find(addr, true);
    e->val = val;
    e->writes++;
}
static u64 read64(u64 addr) { (void)addr; return 0; }
static void write64(u64 addr, u64 val) { (void)addr; (void)val; }

static bool host_mmio_mapped(u64 pa) { return pa != unmapped_pa; }
static void hv_sleep_host_deep_wfi_hook(void) { mock_cntvct += 100; }
static void hv_sleep_host_el2_wfi_hook(void) { el2_wfi_calls++; mock_cntvct += 100; }

#define HV_SLEEP_HOST_TEST 1
#define HV_SLEEP_HOST_MMIO_MAPPED(pa) host_mmio_mapped(pa)
#include "hv_sleep.c"

int main(void)
{
    /* 1. T6040 (M4 Pro): boot cluster power gates match kboot.c (0x50282c000 / 0x50282c040) */
    const struct hv_sleep_soc_desc *d6040 = hv_sleep_soc_desc_lookup(T6040);
    assert(d6040 != NULL);
    assert(d6040->cluster_pwrgate_count == 2);
    assert(d6040->cluster_pwrgate_addrs[0] == 0x50282c000ULL);
    assert(d6040->cluster_pwrgate_addrs[1] == 0x50282c040ULL);

    hv_sleep_reset_for_test();
    regs_reset();
    chip_id = T6040;
    reg_seed(0x50282c000ULL, 0x00000001U);
    reg_seed(0x50282c040ULL, 0x00000002U);
    hv_sleep_init();
    assert(read32(0x50282c000ULL) == 0x80000001U);
    assert(read32(0x50282c040ULL) == 0x80000002U);
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 1) & 1ULL) == 1);

    /* 2. T8140 (A18 Pro): standby CPM power gates 0x300724060 / 0x300724068 */
    const struct hv_sleep_soc_desc *d8140 = hv_sleep_soc_desc_lookup(T8140);
    assert(d8140 != NULL && d8140->cpm_pwrgate_count == 2);
    assert(d8140->cpm_pwrgate_addrs[0] == 0x300724060ULL);
    assert(d8140->cpm_pwrgate_addrs[1] == 0x300724068ULL);

    hv_sleep_reset_for_test();
    regs_reset();
    chip_id = T8140;
    reg_seed(0x300724060ULL, 0x00000011U);
    reg_seed(0x300724068ULL, 0x00000022U);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(read32(0x300724060ULL) == 0x80000011U);
    assert(read32(0x300724068ULL) == 0x80000022U);
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 2) & 1ULL) == 1);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 1 && el2_wfi_calls == 1);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);
    assert(read32(0x300724060ULL) == 0x00000011U);
    assert(read32(0x300724068ULL) == 0x00000022U);

    /* 3. T6050 (M5 Pro) & T6051 (M5 Max): 3-cluster CPM power gates 0x28062c120/128/130 */
    static const u32 m5_pro_max[] = {T6050, T6051};
    for (size_t i = 0; i < 2; i++) {
        const struct hv_sleep_soc_desc *d = hv_sleep_soc_desc_lookup(m5_pro_max[i]);
        assert(d != NULL && d->cpm_pwrgate_count == 3);
        assert(d->cpm_pwrgate_addrs[0] == 0x28062c120ULL);
        assert(d->cpm_pwrgate_addrs[1] == 0x28062c128ULL);
        assert(d->cpm_pwrgate_addrs[2] == 0x28062c130ULL);

        hv_sleep_reset_for_test();
        regs_reset();
        chip_id = m5_pro_max[i];
        reg_seed(0x28062c120ULL, 0x00000001U);
        reg_seed(0x28062c128ULL, 0x00000002U);
        reg_seed(0x28062c130ULL, 0x00000003U);
        assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
        assert(read32(0x28062c120ULL) == 0x80000001U);
        assert(read32(0x28062c128ULL) == 0x80000002U);
        assert(read32(0x28062c130ULL) == 0x80000003U);
        assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 1 && el2_wfi_calls == 1);
        assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);
        assert(read32(0x28062c120ULL) == 0x00000001U);
        assert(read32(0x28062c128ULL) == 0x00000002U);
        assert(read32(0x28062c130ULL) == 0x00000003U);
    }

    /* 4. Unmapped cluster/CPM MMIO registers are skipped cleanly without read/write */
    hv_sleep_reset_for_test();
    regs_reset();
    chip_id = T6040;
    unmapped_pa = 0x50282c040ULL;
    reg_seed(0x50282c000ULL, 0x00000001U);
    hv_sleep_init();
    assert(read32(0x50282c000ULL) == 0x80000001U);

    hv_sleep_reset_for_test();
    regs_reset();
    chip_id = T8140;
    unmapped_pa = 0x300724068ULL;
    reg_seed(0x300724060ULL, 0x00000005U);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(read32(0x300724060ULL) == 0x80000005U);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);
    assert(read32(0x300724060ULL) == 0x00000005U);

    /* 5. Dual-die Ultra chips stay disabled in hv_sleep_soc_table[] */
    static const u32 ultras[] = {T6002, T6022, T6032};
    for (size_t i = 0; i < 3; i++) {
        chip_id = ultras[i];
        assert(hv_sleep_soc_desc_lookup(ultras[i]) == NULL);
        assert(!hv_sleep_supported());
    }

    puts("PASS sleep_parity");
    return 0;
}
"""


def test_hv_sleep_soc_parity_and_mmio_guard_e2e(tmp_path):
    src = tmp_path / "sleep_parity.c"
    exe = tmp_path / "sleep_parity"
    src.write_text(HV_SLEEP_PARITY_HARNESS)
    subprocess.run(
        [*host_cc(), "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-I", str(WIN), str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True,
                         env=_asan_env()).stdout
    assert "PASS sleep_parity" in out
