# SPDX-License-Identifier: MIT
"""Wave 4 unification & cross-Mac parity checks.

Failure modes verified before implementation:
1. T8112 (plain M2) MTP staging base lockstep:
   - 8 GiB T8112 RAM spans [0x800000000, 0xA00000000); placing MTP at 0x10100000000
     lies outside RAM and fails reservation preflight and mtp_handoff admission.
   - Moving T8112 to 0x900000000 (2 MiB carveout [0x900000000, 0x900200000)) keeps
     Aura C, proxyclient, and Mu in lockstep, inside 8 GiB RAM, and safely below
     Mu's 0x920000000 boot-args/ADT and 0x940000000 SEC stack without moving other SoCs.
2. ADT-driven hv_windows_disable_nested_el2() PCIe MSI suppression:
   - Unpowered apcie/apcie0 MMIO causes an SError/bus hang: must require
     pmgr_adt_is_powered(apcie_path) == 1 before any PCIe MMIO read or write.
   - Unwired ports lacking %s/pci-bridge%u must never be probed.
   - All PCIe MMIO accesses must be bracketed by exc_guard = GUARD_MARK | GUARD_SILENT
     and leave exc_guard == GUARD_OFF on both clean and faulting paths.
   - Per-port stride varies across generations (4, 5, 6, 7, 8 regs/port) and must be
     derived as (reg_count - shared) / nports rather than hardcoded to 4.
   - Compatible table must map (shared, msiaddr_off) accurately across M1-M5/A18 Pro
     (0x168 on T8103/T6000/T8112; 0x16c on T6020+/T6050+), probe /arm-io/apcie then
     fall back to /arm-io/apcie0, and cleanly skip apcie,t8142 and apcie,t8152.
   - T8103 must drop hardcoded 0x681000000ULL while preserving hv_vgic3_set_it_lines(20u)
     unconditionally even if PCIe is unpowered or ADT is absent.
3. Unified hv_exc_undef.c diagnostics:
   - hv_absent_pmu_chip() must derive chip names from hv_soc_caps_get()->name and
     fall back to "T8142" only if null or "generic".
   - Dynamic PE-export bugcheck helpers (hv_check_t8142_bugcheck,
     hv_dump_t8142_bugcheck_stack, hv_report_t8142_bugcheck) must cover every non-T8152
     SoC while preserving the T8152 exclusion; build-specific current-process offsets
     remain T8142-only.
"""

from pathlib import Path
import re
import shutil
import subprocess
import sys
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"
sys.path.insert(0, str(REPO / "proxyclient"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from aura import windows  # noqa: E402
from test_windows_wave3_unification import (  # noqa: E402
    func_body,
    make_synthetic_adt,
    no_comments,
    write_profile,
)


def _cc():
    return shutil.which("clang") or shutil.which("gcc")


def _extract_c_fn(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth = 0
    for i in range(brace, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(f"unterminated body for {signature}")


# ---- 1. T8112 MTP staging base lockstep -------------------------------------------------------

def test_t8112_mtp_base_lockstep_and_8gib_preflight(tmp_path):
    assert windows.MTP_RESERVED_BASE_T8112 == 0x900000000
    assert windows.mtp_reserved_base_for_chip(0x8112) == 0x900000000
    assert windows.mtp_reserved_base("rtkit-handoff", 0x8112) == 0x900000000
    # T8132 uses the same slot above the J713 iBoot carveouts in both modes.
    for profile in ("j713-v1", "j715-v1", "j604-v1", "rtkit-handoff"):
        assert windows.mtp_reserved_base(profile, 0x8132) == 0x10110000000
    # Other SoCs stay unchanged.
    for chip in (0x8142, 0x8152, 0x6020, 0x6021):
        assert windows.mtp_reserved_base_for_chip(chip) == 0x10020000000
    for chip in (0x8122, 0x6030, 0x6031, 0x6034, 0x6040, 0x6041, 0x8140, 0x6050, 0x6051):
        assert windows.mtp_reserved_base_for_chip(chip) == 0x10100000000

    # C resident matches proxyclient.
    mtp_src = no_comments((WIN / "mtp_handoff.c").read_text())
    stage_fn = func_body(mtp_src, "static u64 mtp_stage_pa_for_soc(u32 soc_chip_id)")
    idx = stage_fn.index("case T8112:")
    ret_end = stage_fn.index(";", idx)
    assert "return 0x900000000ULL" in stage_fn[idx:ret_end + 1]

    # Full memory_reservation_preflight on an 8 GiB T8112 Mac [0x800000000, 0xA00000000).
    plan = windows.plan_profile(write_profile(
        tmp_path, "0x8112", "Mac14,2",
        usb="passthrough-adt", mtp="rtkit-handoff", cpufreq="boot-dvfs",
        unified_display="direct-dcp-gpu", nested_el2=True,
    ))
    adt = make_synthetic_adt(0x8112, "Mac14,2", board_id=0x28, has_mtp=True)
    # Place SEPFW/TrustCache inside T8112 8 GiB RAM near the top.
    mm = adt["/chosen/memory-map"]
    mm.SEPFW = (0x9f0000000, 0x100000)
    mm.TrustCache = (0x9f0200000, 0x10000)
    args = SimpleNamespace(
        phys_base=0x800000000,
        mem_size=0x200000000,  # 8 GiB -> ram_end = 0xA00000000
        devtree_size=0x40000,
        video=SimpleNamespace(base=0x9f8000000, stride=2560 * 4, height=1664),
    )
    guard = windows.memory_reservation_preflight(
        plan, args, adt,
        high_water=0x810000000,
        resident_base=0x808000000,
        bootargs_address=0x801000000,
        bootargs_size=0x1000,
        adt_address=0x801100000,
    )
    assert guard["ram_end"] == 0xA00000000
    assert {"name": "aura-mtp-handoff", "base": 0x900000000, "size": 0x200000} in guard["reservations"]


# ---- 2. ADT-driven hv_windows_disable_nested_el2() compiled C E2E contract --------------------

def test_disable_nested_el2_adt_driven_and_guarded(tmp_path):
    hv_src = (WIN / "hv.c").read_text()
    hv_clean = no_comments(hv_src)
    disable_fn = _extract_c_fn(hv_src, "void hv_windows_disable_nested_el2(void)")
    params_fn = _extract_c_fn(hv_src, "static bool hv_apcie_msi_params(")

    # Source hygiene: no hardcoded T8103 MMIO base or legacy 6-chip cascade.
    disable_clean = no_comments(disable_fn)
    assert "0x681000000ULL" not in disable_clean
    assert "chip_id == T6030" not in disable_clean
    assert "chip_id == T6031" not in disable_clean
    assert "chip_id == T8132" not in disable_clean
    assert "pmgr_adt_is_powered(apcie_path) == 1" in disable_clean
    assert "GUARD_MARK | GUARD_SILENT" in disable_clean
    assert "GUARD_OFF" in disable_clean
    assert "if (chip_id == T8103)" in disable_clean
    assert "hv_vgic3_set_it_lines(20u);" in disable_clean

    cc = _cc()
    assert cc, "C compiler required for compiled hv_windows_disable_nested_el2 contract test"

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;

#define T8103 0x8103
#define T6000 0x6000
#define T8112 0x8112
#define T6020 0x6020
#define T8122 0x8122
#define T6030 0x6030
#define T6031 0x6031
#define T8132 0x8132
#define T6040 0x6040
#define T6041 0x6041
#define T8140 0x8140
#define T8142 0x8142
#define T6050 0x6050
#define T6051 0x6051
#define T8152 0x8152

#define HV_WINDOWS_NESTED_EL2       (1ULL << 7)
#define HV_WINDOWS_SOFT_GIC_TRAPALL (1ULL << 8)

enum exc_guard_t {{ GUARD_OFF = 0, GUARD_MARK = 2, GUARD_SILENT = 0x100 }};
static enum exc_guard_t exc_guard = GUARD_OFF;
static int exc_count = 0;

static u32 chip_id = 0;
static u64 hv_windows_flags = 0;
static int dummy_adt_storage = 1;
static void *adt = &dummy_adt_storage;

/* Modeled ADT + PMGR + MMIO state */
static const char *m_apcie_path = "/arm-io/apcie";
static const char *m_compat = "";
static u32 m_nports = 0;
static u32 m_reg_count = 0;
static u64 m_reg_base[64];
static u64 m_reg_size[64];
static bool m_bridge_present[8];
static int m_pmgr_powered = 1;

static u32 m_msicfg[8];
static u32 m_msiaddr[8];
static u32 m_expected_off = 0x16c;
static u32 m_read_count = 0;
static u32 m_write_count = 0;
static int m_fault_on_read = -1;
static int m_fault_on_write = -1;
static u32 m_vgic_it_lines = 0;
static u32 m_vgic_calls = 0;

static void hv_vgic3_set_it_lines(u32 it_lines)
{{
    m_vgic_it_lines = it_lines;
    m_vgic_calls++;
}}

static int pmgr_adt_is_powered(const char *path)
{{
    assert(!strcmp(path, m_apcie_path));
    return m_pmgr_powered;
}}

static int adt_path_offset_trace(const void *tree, const char *path, int *offsets)
{{
    assert(tree == adt);
    if (!m_apcie_path || strcmp(path, m_apcie_path))
        return -1;
    offsets[0] = 10;
    return 10;
}}

static int adt_path_offset(const void *tree, const char *path)
{{
    assert(tree == adt);
    if (!m_apcie_path)
        return -1;
    for (u32 i = 0; i < 8; i++) {{
        char expected[64];
        snprintf(expected, sizeof(expected), "%s/pci-bridge%u", m_apcie_path, i);
        if (!strcmp(path, expected))
            return m_bridge_present[i] ? (int)(20 + i) : -1;
    }}
    return -1;
}}

static bool adt_is_compatible(const void *tree, int node, const char *compat)
{{
    assert(tree == adt && node == 10);
    return !strcmp(m_compat, compat);
}}

static const void *adt_getprop(const void *tree, int node, const char *name, u32 *lenp)
{{
    assert(tree == adt && node == 10);
    if (!strcmp(name, "reg")) {{
        static u8 dummy_reg[64 * 16];
        if (lenp)
            *lenp = m_reg_count * 16u;
        return m_reg_count ? dummy_reg : NULL;
    }}
    return NULL;
}}

static int adt_getprop_copy(const void *tree, int node, const char *name, void *out, size_t len)
{{
    assert(tree == adt && node == 10);
    if (!strcmp(name, "#ports") && len == sizeof(u32)) {{
        memcpy(out, &m_nports, sizeof(u32));
        return 0;
    }}
    return -1;
}}

#define ADT_GETPROP(a, n, prop, val) adt_getprop_copy((a), (n), (prop), (val), sizeof(*(val)))

static int adt_get_reg(const void *tree, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{{
    assert(tree == adt && path[0] == 10 && !strcmp(prop, "reg"));
    if (idx < 0 || (u32)idx >= m_reg_count)
        return -1;
    if (addr)
        *addr = m_reg_base[idx];
    if (size)
        *size = m_reg_size[idx];
    return 0;
}}

static int port_for_base(u64 addr, u32 *off_out)
{{
    for (u32 p = 0; p < 8; p++) {{
        u64 base = 0x500000000ULL + ((u64)p << 20);
        if (addr >= base && addr < base + 0x8000) {{
            *off_out = (u32)(addr - base);
            return (int)p;
        }}
    }}
    return -1;
}}

static u32 read32(u64 addr)
{{
    assert(m_pmgr_powered == 1);
    assert(exc_guard == (GUARD_MARK | GUARD_SILENT));
    u32 off = 0;
    int p = port_for_base(addr, &off);
    assert(p >= 0 && m_bridge_present[p]);
    m_read_count++;
    if (m_fault_on_read == p) {{
        exc_count++;
        return 0xffffffffu;
    }}
    if (off == 0x124)
        return m_msicfg[p];
    assert(off == m_expected_off);
    return m_msiaddr[p];
}}

static void write32(u64 addr, u32 val)
{{
    assert(m_pmgr_powered == 1);
    assert(exc_guard == (GUARD_MARK | GUARD_SILENT));
    u32 off = 0;
    int p = port_for_base(addr, &off);
    assert(p >= 0 && m_bridge_present[p]);
    assert(off == m_expected_off);
    m_write_count++;
    if (m_fault_on_write == p) {{
        exc_count++;
        return;
    }}
    m_msiaddr[p] = val;
}}

static void sysop(const char *op)
{{
    assert(!strcmp(op, "dsb sy"));
}}

{params_fn}

{disable_fn}

static void setup_soc(u32 chip, const char *path, const char *compat, u32 shared, u32 per_port,
                      u32 nports, u32 msiaddr_off, u32 bridge_mask)
{{
    chip_id = chip;
    adt = &dummy_adt_storage;
    hv_windows_flags = HV_WINDOWS_NESTED_EL2 | HV_WINDOWS_SOFT_GIC_TRAPALL;
    exc_guard = GUARD_OFF;
    exc_count = 0;
    m_apcie_path = path;
    m_compat = compat;
    m_nports = nports;
    m_reg_count = shared + per_port * nports;
    m_expected_off = msiaddr_off;
    m_pmgr_powered = 1;
    m_read_count = 0;
    m_write_count = 0;
    m_fault_on_read = -1;
    m_fault_on_write = -1;
    m_vgic_it_lines = 0;
    m_vgic_calls = 0;
    memset(m_reg_base, 0, sizeof(m_reg_base));
    memset(m_reg_size, 0, sizeof(m_reg_size));
    for (u32 i = 0; i < m_reg_count; i++) {{
        m_reg_base[i] = 0x100000000ULL + ((u64)i << 16); /* poison non-port regs */
        m_reg_size[i] = 0x4000;
    }}
    for (u32 p = 0; p < 8; p++) {{
        m_bridge_present[p] = (bridge_mask & (1u << p)) != 0;
        m_msicfg[p] = 1u;
        m_msiaddr[p] = 0xfffff040u;
    }}
    for (u32 p = 0; p < nports; p++) {{
        u32 idx = shared + p * per_port;
        m_reg_base[idx] = 0x500000000ULL + ((u64)p << 20);
        m_reg_size[idx] = 0x8000;
    }}
}}

int main(void)
{{
    /* 1. T8103 macOS 11 (4/port) and macOS 12+ (5/port): 0x168 + vGIC it_lines=20. */
    setup_soc(T8103, "/arm-io/apcie", "apcie,t8103", 6, 4, 3, 0x168, 0x7);
    hv_windows_disable_nested_el2();
    assert(hv_windows_flags == 0 && exc_guard == GUARD_OFF);
    assert(m_write_count == 3 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[2] == 0xfffff000u);
    assert(m_vgic_calls == 1 && m_vgic_it_lines == 20u);

    setup_soc(T8103, "/arm-io/apcie", "apcie,t8103", 6, 5, 3, 0x168, 0x1);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 1 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[1] == 0xfffff040u);
    assert(m_vgic_calls == 1 && m_vgic_it_lines == 20u);

    /* 2. T6000 & T8112: shared=6, per_port=5, msiaddr_off=0x168. */
    setup_soc(T6000, "/arm-io/apcie", "apcie,t6000", 6, 5, 4, 0x168, 0x3);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 2 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[1] == 0xfffff000u);
    assert(m_msiaddr[2] == 0xfffff040u && m_vgic_calls == 0);

    setup_soc(T8112, "/arm-io/apcie", "apcie,t8112", 6, 5, 4, 0x168, 0x1);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 1 && m_msiaddr[0] == 0xfffff000u && exc_guard == GUARD_OFF);

    /* 3. T6020 (/arm-io/apcie) & T6031 (/arm-io/apcie0 fallback): shared=8, 5/port, 0x16c. */
    setup_soc(T6020, "/arm-io/apcie", "apcie,t6020", 8, 5, 4, 0x16c, 0x3);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 2 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[1] == 0xfffff000u);

    setup_soc(T6031, "/arm-io/apcie0", "apcie,t6031", 8, 5, 4, 0x16c, 0x3);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 2 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[1] == 0xfffff000u);

    /* 4. T8122/T6030 (4/port), T8132 (8/port, unwired port 1), T6040/T6041 (7/port), T8140 (6/port). */
    setup_soc(T8122, "/arm-io/apcie", "apcie,t8122", 7, 4, 4, 0x16c, 0x1);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 1 && m_msiaddr[0] == 0xfffff000u);

    setup_soc(T6030, "/arm-io/apcie", "apcie,t6030", 7, 4, 4, 0x16c, 0x3);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 2 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[1] == 0xfffff000u);

    setup_soc(T8132, "/arm-io/apcie", "apcie,t8132", 7, 8, 3, 0x16c, 0x5); /* bridges 0 and 2 only */
    hv_windows_disable_nested_el2();
    assert(m_write_count == 2 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[1] == 0xfffff040u && m_msiaddr[2] == 0xfffff000u);

    setup_soc(T6040, "/arm-io/apcie0", "apcie,t6040", 7, 7, 4, 0x16c, 0x3);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 2 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[1] == 0xfffff000u);

    setup_soc(T6041, "/arm-io/apcie0", "apcie,t6041", 7, 7, 4, 0x16c, 0xf);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 4 && m_msiaddr[3] == 0xfffff000u);

    setup_soc(T8140, "/arm-io/apcie", "apcie,t8140", 7, 6, 3, 0x16c, 0x1);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 1 && m_msiaddr[0] == 0xfffff000u);

    /* 5. T6050 & T6051: shared=16, per_port=6 (40 reg entries), msiaddr_off=0x16c. */
    setup_soc(T6050, "/arm-io/apcie0", "apcie,t6050", 16, 6, 4, 0x16c, 0x3);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 2 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[1] == 0xfffff000u);

    setup_soc(T6051, "/arm-io/apcie0", "apcie,t6051", 16, 6, 4, 0x16c, 0x3);
    hv_windows_disable_nested_el2();
    assert(m_write_count == 2 && m_msiaddr[0] == 0xfffff000u && m_msiaddr[1] == 0xfffff000u);

    /* 6. Cleanly skip apcie,t8142 and apcie,t8152: zero MMIO accesses. */
    setup_soc(T8142, "/arm-io/apcie", "apcie,t8142", 8, 6, 3, 0x16c, 0x5);
    hv_windows_disable_nested_el2();
    assert(m_read_count == 0 && m_write_count == 0 && exc_guard == GUARD_OFF);

    setup_soc(T8152, "/arm-io/apcie", "apcie,t8152", 10, 6, 3, 0x16c, 0x5);
    hv_windows_disable_nested_el2();
    assert(m_read_count == 0 && m_write_count == 0 && exc_guard == GUARD_OFF);

    /* 7. PMGR unpowered guard: zero MMIO, and T8103 still runs hv_vgic3_set_it_lines(20u). */
    setup_soc(T8103, "/arm-io/apcie", "apcie,t8103", 6, 5, 3, 0x168, 0x7);
    m_pmgr_powered = 0;
    hv_windows_disable_nested_el2();
    assert(m_read_count == 0 && m_write_count == 0 && exc_guard == GUARD_OFF);
    assert(m_vgic_calls == 1 && m_vgic_it_lines == 20u);

    setup_soc(T6040, "/arm-io/apcie0", "apcie,t6040", 7, 7, 4, 0x16c, 0x3);
    m_pmgr_powered = -1;
    hv_windows_disable_nested_el2();
    assert(m_read_count == 0 && m_write_count == 0 && exc_guard == GUARD_OFF);

    /* 8. NULL ADT still preserves T8103 vGIC ITLines without crashing. */
    setup_soc(T8103, "/arm-io/apcie", "apcie,t8103", 6, 5, 3, 0x168, 0x7);
    adt = NULL;
    hv_windows_disable_nested_el2();
    assert(m_read_count == 0 && m_write_count == 0 && m_vgic_calls == 1 && m_vgic_it_lines == 20u);

    /* 9. Faulting MMIO on port 0 leaves exc_guard == GUARD_OFF and still processes port 1. */
    setup_soc(T6031, "/arm-io/apcie0", "apcie,t6031", 8, 5, 4, 0x16c, 0x3);
    m_fault_on_read = 0;
    hv_windows_disable_nested_el2();
    assert(exc_guard == GUARD_OFF && m_write_count == 1 && m_msiaddr[0] == 0xfffff040u && m_msiaddr[1] == 0xfffff000u);

    /* 10. Non-0xfffff040 or disabled MSICFG ports are left untouched. */
    setup_soc(T6030, "/arm-io/apcie", "apcie,t6030", 7, 4, 4, 0x16c, 0x3);
    m_msicfg[0] = 0;
    m_msiaddr[1] = 0xfffff000u;
    hv_windows_disable_nested_el2();
    assert(m_write_count == 0 && exc_guard == GUARD_OFF);

    /* 11. Non-divisible reg count (e.g. truncated ADT) is cleanly skipped. */
    setup_soc(T6050, "/arm-io/apcie0", "apcie,t6050", 16, 6, 4, 0x16c, 0x3);
    m_reg_count = 38;
    hv_windows_disable_nested_el2();
    assert(m_read_count == 0 && m_write_count == 0 && exc_guard == GUARD_OFF);

    printf("PASS disable_nested_el2\\n");
    return 0;
}}
"""
    src = tmp_path / "disable_nested_host.c"
    exe = tmp_path / "disable_nested_host"
    src.write_text(harness)
    subprocess.run(
        [cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS disable_nested_el2" in out


# ---- 3. Unified hv_exc_undef.c diagnostics compiled C contract --------------------------------

def test_absent_pmu_chip_uses_soc_caps_and_falls_back_to_t8142(tmp_path):
    undef_src = (WIN / "hv_exc_undef.c").read_text()
    chip_fn = _extract_c_fn(undef_src, "const char *hv_absent_pmu_chip(void)")
    assert "hv_soc_caps_get()->name" in no_comments(chip_fn)

    cc = _cc()
    assert cc, "C compiler required"

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TYPES_H
#define UTILS_H
#define CPU_REGS_H
#define WINDOWS_REGS_H
#define SOC_H
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define sys_reg(a,b,c,d,e) 0
#define mrs(x) 0ULL
#define msr(x, v) ((void)(v))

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

static u32 chip_id = 0;
static u32 board_id = 0;

#include "hv_platform.c"

{chip_fn}

int main(void)
{{
    static const struct {{ u32 chip; const char *want; }} cases[] = {{
        {{T8103, "T8103"}}, {{T6000, "T6000"}}, {{T6002, "T6002"}},
        {{T8112, "T8112"}}, {{T6020, "T6020"}}, {{T6022, "T6022"}},
        {{T8122, "T8122"}}, {{T6030, "T6030"}}, {{T6031, "T6031"}}, {{T6032, "T6032"}},
        {{T8132, "T8132"}}, {{T6040, "T6040"}}, {{T6041, "T6041"}},
        {{T8140, "T8140"}}, {{T8142, "T8142"}}, {{T6050, "T6050"}}, {{T6051, "T6051"}},
        {{T8152, "T8152"}},
        {{0xdead, "T8142"}}, /* unknown chip -> hv_soc_caps_default ("generic") -> "T8142" */
    }};
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {{
        chip_id = cases[i].chip;
        board_id = 0;
        const char *got = hv_absent_pmu_chip();
        assert(got && !strcmp(got, cases[i].want));
    }}
    printf("PASS absent_pmu_chip\\n");
    return 0;
}}
"""
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    for hdr in ("cpu_regs.h", "types.h", "utils.h", "windows_regs.h", "soc.h"):
        (stubs / hdr).write_text("/* host stub */\n")

    src = tmp_path / "absent_pmu_chip_host.c"
    exe = tmp_path / "absent_pmu_chip_host"
    src.write_text(harness)
    subprocess.run(
        [cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-I", str(stubs), "-I", str(WIN), str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS absent_pmu_chip" in out
