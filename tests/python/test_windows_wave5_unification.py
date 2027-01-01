# SPDX-License-Identifier: MIT
"""Wave 5: Full J804/M6 De-Hardcoding & Unification E2E & contract test suite.

Failure modes written before implementation:
1. Phase 1 Shared ABIs & ADT-driven Gen3 DART TLBI (hv_dart_gen3_tlbi.c):
   - Deleting hv_ahci.h / hv_audio_j804.h / hv_borealis_j804.c must preserve
     HV_WINDOWS_CAPS2_MAGIC, BIT(12) T8152_GIC_TRAPALL, BIT(13) NESTED_EL2,
     struct j804_audio_handoff (1008 bytes) for M5 hv_audio_j813.c, and J8MEDCAP
     (bit 0 audio, bit 2 Touch ID).
   - Compiled C host test of src/hv/windows/hv_dart_gen3_tlbi.c under ASan/UBSan:
     * Discovers /arm-io/dart-tlbi-aperture (u64/u32 offset, 16B alignment, bounds)
       and Gen3 DART nodes (/arm-io/dart-dcp, /arm-io/dart-disp0, /arm-io/dart-isp
       with /arm-io/dart-isp0 fallback, /arm-io/dart-ane, /arm-io/dart-avd,
       /arm-io/dart-ave) purely from live ADT with ZERO hardcoded J804 PAs and
       ZERO board_id checks.
     * Multi-bank DART nodes (dart-isp, dart-ane) skip DAPF FPAD/0x4000 reg banks
       and flush every Gen3 DART TRAD bank; ANETLB flushes SID 0 only (never
       Exclave SIDs 1..7); ISPTLB supports whole-SID mode 0 and exact range mode 1;
       DSPTLB validates stream/SID pairing; AVDTLB (0..2/0xFFFF) and AVETLB
       (0..15/0xFFFF) reject out-of-range SIDs; faulted DART_GEN3_ROUTE restores
       exc_guard and fails cleanly.
   - hv_sep_j804.c keeps universal M1-M6 Touch ID + nvme_xart_read_block in nvme.c
     while removing hardcoded J804_PMGR_PS_SPI_P_PA / J804_SEP_DART_TLBI fallbacks
     and deleted hv_t8152_* / hv_ahci_nvme_* hooks.
   - hv_exc_gic.c drops t8152_unowned_irq / t8152_vspi_* and gates trap-all via
     semantic cap soft_gic_trapall without regressing M5 (T8142/T6050/T6051)
     bare-metal EL1 software GICv3 CPUIF.
2. Phase 2 Semantic Capabilities & Core HV Unification:
   - hv_platform.c deletes the board_id=0x22 J804 row and unifies all M6 silicon
     and unified Windows flags in the single generic T8152 (board_id=0) row;
     hv_platform.h adds wfi_wipes_state, vuart_no_physical_uart, soft_gic_trapall
     and deletes supports_t8152_vdevs, supports_j804_board_vdevs, arm_hv_fatal,
     needs_t8152_preflight.
   - Raw chip_id ==/!= T8152 checks replaced with semantic caps in windows_compat.c,
     hv_sleep.c, hv_vuart.c, hv_exc_sysreg.c, hv_exc.c, hv_exc_undef.c, hv.c,
     hv_secboot.c; hv_aic_alias.c promotes single static hv_aic_aliases_t8152[].
3. Phase 3 Legacy J804 Carrier Deletion:
   - All 41 legacy carrier C/H pairs and J804_GPU_POWER/J804_GPU_G2 Makefile rules
     are deleted while non-Windows Stage 1/2/Linux M6 files and J804_GPU_PROFILE
     remain intact.
4. Phase 4 Unified M6 Subsystems:
   - src/usb.c adds T8152/T6051 to 0x42 PIPEHANDLER branch.
   - src/nvme.c allows nvme-secure-reg-layout in nvme_guest_controller_shutdown()
     and adds T8152/T6051 in nvme_prepare_wake_handoff().
   - mtp_handoff.c / hv_mtp_t8152.c / mtp_bringup.c dispatch purely on
     iop,ascwrap-v8 and discover ASC/DART/SID/vm-base/PMGR from live ADT.
   - windows_n1.c supports apcie,t8152 + dart,gen3 + N1TLBI purely from live ADT.
5. Phase 5 Unified Python proxyclient & Tools:
   - windows_vdevs.py and windows_nvme_gate.py deleted; run_guest.py stripped of
     --windows-* / run_windows_t8152().
   - windows.py plans 0x8152 through the exact unified tokens without requiring
     guest_ram; _publish_windows_gpu_fw() measures 0x8152 G18G firmware matching
     windows_gpu_fw.c.
"""

import hashlib
import json
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys

import pytest

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"
sys.path.insert(0, str(REPO / "proxyclient"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from aura import windows  # noqa: E402
from test_windows_t8142_caps import caps_rows, field  # noqa: E402


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def func_body(text, signature):
    start = text.index("{", text.index(signature))
    depth = 0
    for i in range(start, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(f"unterminated body for {signature}")


# ---- 1. Compiled C host test for ADT-driven hv_dart_gen3_tlbi.c --------------------------------

GEN3_TLBI_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef int64_t s64;

#define BIT(x) (1ULL << (x))
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1ULL) & (~0ULL >> (63 - (h))))
#define FIELD_PREP(mask, val) ((((u64)(val)) << __builtin_ctzll(mask)) & (mask))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define UNUSED(x) ((void)(x))

enum exc_guard_t { GUARD_OFF = 0, GUARD_MARK = 2, GUARD_SILENT = 0x100 };
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;

typedef int spinlock_t;
#define SPINLOCK_INIT 0
#define DECLARE_SPINLOCK(n) spinlock_t n = SPINLOCK_INIT
static inline void spin_lock(spinlock_t *l) { assert(*l == 0); *l = 1; }
static inline void spin_unlock(spinlock_t *l) { assert(*l == 1); *l = 0; }
static inline void sysop(const char *op) { (void)op; }

/* Mock ADT */
#define MAX_NODES 16
#define MAX_REGS  8
#define MAX_PROPS 8
struct mprop { char name[32]; u8 data[128]; u32 len; };
struct mnode {
    char path[64];
    struct { u64 base, size; } regs[MAX_REGS];
    unsigned nregs;
    struct mprop props[MAX_PROPS];
    unsigned nprops;
};
static struct mnode nodes[MAX_NODES];
static unsigned nnodes;
static int dummy_adt = 1;
void *adt = &dummy_adt;

static void adt_reset(void) { memset(nodes, 0, sizeof(nodes)); nnodes = 0; }
static int adt_add(const char *path)
{
    assert(nnodes < MAX_NODES);
    int id = (int)nnodes++;
    snprintf(nodes[id].path, sizeof(nodes[id].path), "%s", path);
    return id;
}
static void adt_add_reg(int id, u64 base, u64 size)
{
    struct mnode *n = &nodes[id];
    assert(n->nregs < MAX_REGS);
    n->regs[n->nregs].base = base;
    n->regs[n->nregs].size = size;
    n->nregs++;
}
static void adt_set_prop(int id, const char *name, const void *data, u32 len)
{
    struct mnode *n = &nodes[id];
    assert(n->nprops < MAX_PROPS && len <= 128);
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
static void adt_set_u32(int id, const char *name, u32 v) { adt_set_prop(id, name, &v, 4); }

static bool adt_locked_for_secondary = false;
static unsigned adt_calls_after_lock = 0;

int adt_path_offset(const void *a, const char *path)
{
    assert(a == adt);
    if (adt_locked_for_secondary) {
        adt_calls_after_lock++;
        return -15;
    }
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
    assert(a == adt);
    if (node < 0 || (unsigned)node >= nnodes) return NULL;
    struct mnode *n = &nodes[node];
    for (unsigned i = 0; i < n->nprops; i++) {
        if (!strcmp(n->props[i].name, name)) {
            if (lenp) *lenp = n->props[i].len;
            return n->props[i].data;
        }
    }
    if (!strcmp(name, "reg") && n->nregs) {
        static u8 dummy[MAX_REGS * 16];
        if (lenp) *lenp = n->nregs * 16;
        return dummy;
    }
    return NULL;
}
int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    assert(a == adt && !strcmp(prop, "reg"));
    int id = path[0];
    if (id < 0 || (unsigned)id >= nnodes || idx < 0 || (unsigned)idx >= nodes[id].nregs)
        return -1;
    if (addr) *addr = nodes[id].regs[idx].base;
    if (size) *size = nodes[id].regs[idx].size;
    return 0;
}
bool adt_is_compatible(const void *a, int node, const char *compat)
{
    u32 len = 0;
    const char *p = adt_getprop(a, node, "compatible", &len);
    return p && len > 0 && !strcmp(p, compat);
}

/* Modeled route registers + TLBI aperture log */
struct route_entry { u64 base; u32 route; bool fault; };
static struct route_entry routes[16];
static unsigned nroutes;

struct tlbi_rec { u64 ap, lo, hi; };
static struct tlbi_rec log_recs[64];
static unsigned nlog;

static void hw_reset(void) { nroutes = 0; nlog = 0; exc_guard = GUARD_OFF; exc_count = 0; }
static void add_route(u64 base, u32 route, bool fault)
{
    assert(nroutes < 16);
    routes[nroutes++] = (struct route_entry){base, route, fault};
}

static u32 read32(u64 addr)
{
    assert(exc_guard == (GUARD_MARK | GUARD_SILENT));
    for (unsigned i = 0; i < nroutes; i++) {
        if (addr == routes[i].base + 0x4604ULL) {
            if (routes[i].fault) {
                exc_count++;
                return 0xffffffffU;
            }
            return routes[i].route;
        }
    }
    assert(!"unexpected read32 address (e.g. DAPF bank read)");
    return 0;
}

void hv_dart_gen3_host_tlbi_stp(u64 ap, u64 lo, u64 hi)
{
    assert(nlog < 64);
    log_recs[nlog++] = (struct tlbi_rec){ap, lo, hi};
}

#define HV_DART_GEN3_TLBI_HOST_TEST 1
#include "hv_dart_gen3_tlbi.c"

static void build_synthetic_adt(void)
{
    adt_reset();
    hw_reset();

    /* Synthetic non-J804 addresses to prove zero hardcoded J804 PAs */
    int ap = adt_add("/arm-io/dart-tlbi-aperture");
    adt_add_reg(ap, 0x510000000ULL, 0x4000ULL);

    int dcp = adt_add("/arm-io/dart-dcp");
    adt_set_str(dcp, "compatible", "dart,gen3");
    adt_add_reg(dcp, 0x520000000ULL, 0xC000ULL);
    adt_set_u64(dcp, "tlbi-aperture-offset", 0x100ULL);
    add_route(0x520000000ULL, 3U, false);

    int disp0 = adt_add("/arm-io/dart-disp0");
    adt_set_str(disp0, "compatible", "dart,gen3");
    adt_add_reg(disp0, 0x521000000ULL, 0xC000ULL);
    adt_set_u32(disp0, "tlbi-aperture-offset", 0x110U); /* test u32 property too */
    add_route(0x521000000ULL, 5U, false);

    /* Multi-bank ISP: TRAD (0xC000), FPAD (0x4000), TRAD (0xC000) */
    int isp = adt_add("/arm-io/dart-isp");
    adt_set_str(isp, "compatible", "dart,gen3");
    adt_add_reg(isp, 0x522000000ULL, 0xC000ULL);
    adt_add_reg(isp, 0x522010000ULL, 0x4000ULL); /* DAPF: must be skipped */
    adt_add_reg(isp, 0x522020000ULL, 0xC000ULL);
    u8 isp_inst[48] = {0};
    memcpy(isp_inst + 0, "TRAD", 4);
    memcpy(isp_inst + 16, "FPAD", 4);
    memcpy(isp_inst + 32, "TRAD", 4);
    adt_set_prop(isp, "instance", isp_inst, sizeof(isp_inst));
    adt_set_u64(isp, "tlbi-aperture-offset", 0x200ULL);
    add_route(0x522000000ULL, 1U, false);
    add_route(0x522020000ULL, 2U, false);

    /* Multi-bank ANE without instance prop: fallback to reg_size >= 0x4608 */
    int ane = adt_add("/arm-io/dart-ane");
    adt_set_str(ane, "compatible", "dart,gen3");
    adt_add_reg(ane, 0x523000000ULL, 0xC000ULL);
    adt_add_reg(ane, 0x523010000ULL, 0x4000ULL); /* DAPF: must be skipped */
    adt_add_reg(ane, 0x523020000ULL, 0xC000ULL);
    adt_set_u64(ane, "tlbi-aperture-offset", 0x300ULL);
    add_route(0x523000000ULL, 6U, false);
    add_route(0x523020000ULL, 7U, false);

    int avd = adt_add("/arm-io/dart-avd");
    adt_set_str(avd, "compatible", "dart,gen3");
    adt_add_reg(avd, 0x524000000ULL, 0xC000ULL);
    adt_set_u64(avd, "tlbi-aperture-offset", 0x400ULL);
    add_route(0x524000000ULL, 4U, false);

    int ave = adt_add("/arm-io/dart-ave");
    adt_set_str(ave, "compatible", "dart,gen3");
    adt_add_reg(ave, 0x525000000ULL, 0xC000ULL);
    adt_set_u64(ave, "tlbi-aperture-offset", 0x500ULL);
    add_route(0x525000000ULL, 9U, false);
}

int main(void)
{
    build_synthetic_adt();
    hv_dart_gen3_tlbi_init();
    /* Simulate secondary CPU after adt_proxy_guest_begin() reserves ADT for boot CPU */
    adt_locked_for_secondary = true;
    adt_calls_after_lock = 0;

    /* 1. DSPTLB: stream 0 (dcp sid 23), stream 1 (disp0 sid 16), stream 2 (disp0 sid 0) */
    u64 r[4] = {HV_WINDOWS_J804_DISP_TLBI_CALL, 0, 23, 0};
    assert(hv_dart_gen3_tlbi_hvc(r));
    assert(r[0] == HV_WINDOWS_J804_DISP_TLBI_ACK && r[1] == 0);
    assert(nlog == 1 && log_recs[0].ap == 0x510000100ULL);
    assert(log_recs[0].lo == (BIT(60) | (3ULL << 56) | (23ULL << 48)) && log_recs[0].hi == 0);

    nlog = 0;
    r[0] = HV_WINDOWS_J804_DISP_TLBI_CALL; r[1] = 1; r[2] = 16; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && r[0] == HV_WINDOWS_J804_DISP_TLBI_ACK && r[1] == 0);
    assert(nlog == 1 && log_recs[0].ap == 0x510000110ULL);
    assert(log_recs[0].lo == (BIT(60) | (5ULL << 56) | (16ULL << 48)));

    /* Mismatched SID rejected */
    nlog = 0;
    r[0] = HV_WINDOWS_J804_DISP_TLBI_CALL; r[1] = 2; r[2] = 16; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && r[1] != 0 && nlog == 0);

    /* 2. ISPTLB: mode 0 whole SID 0 on both TRAD banks, skipping FPAD */
    nlog = 0;
    r[0] = HV_WINDOWS_ISP_TLBI_CALL; r[1] = 0; r[2] = 0; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && r[0] == HV_WINDOWS_ISP_TLBI_ACK && r[1] == 0);
    assert(nlog == 2 && log_recs[0].ap == 0x510000200ULL && log_recs[1].ap == 0x510000200ULL);
    assert(log_recs[0].lo == (BIT(60) | (1ULL << 56)) && log_recs[1].lo == (BIT(60) | (2ULL << 56)));

    /* ISPTLB mode 1 exact range flush */
    nlog = 0;
    r[0] = HV_WINDOWS_ISP_TLBI_CALL; r[1] = 1; r[2] = 0x100000ULL; r[3] = 0x108000ULL;
    assert(hv_dart_gen3_tlbi_hvc(r) && r[0] == HV_WINDOWS_ISP_TLBI_ACK && r[1] == 0);
    assert(nlog == 2);
    assert(log_recs[0].lo == (BIT(61) | BIT(60) | (1ULL << 56) | 0x100000ULL));
    assert(log_recs[0].hi == 0x108000ULL);

    /* ISPTLB invalid mode -> -2 */
    nlog = 0;
    r[0] = HV_WINDOWS_ISP_TLBI_CALL; r[1] = 2; r[2] = 0; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && (s64)r[1] == -2 && nlog == 0);

    /* 3. ANETLB: SID 0 only across both DART banks, skipping 0x4000 DAPF */
    nlog = 0;
    r[0] = HV_WINDOWS_ANE_TLBI_CALL; r[1] = 0; r[2] = 0; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && r[0] == HV_WINDOWS_ANE_TLBI_ACK && r[1] == 0);
    assert(nlog == 2 && log_recs[0].ap == 0x510000300ULL);
    assert(log_recs[0].lo == (BIT(60) | (6ULL << 56)) && log_recs[1].lo == (BIT(60) | (7ULL << 56)));

    /* 4. AVDTLB: single SID, 0xFFFF all 3, and OOB SID 3 -> -2 */
    nlog = 0;
    r[0] = HV_WINDOWS_AVD_TLBI_CALL; r[1] = 0xFFFF; r[2] = 0; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && r[0] == HV_WINDOWS_AVD_TLBI_ACK && r[1] == 0);
    assert(nlog == 3);
    assert(log_recs[2].lo == (BIT(60) | (4ULL << 56) | (2ULL << 48)));

    nlog = 0;
    r[0] = HV_WINDOWS_AVD_TLBI_CALL; r[1] = 3; r[2] = 0; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && (s64)r[1] == -2 && nlog == 0);

    /* 5. AVETLB: single SID, 0xFFFF all 16, and OOB SID 16 -> -2 */
    nlog = 0;
    r[0] = HV_WINDOWS_AVE_TLBI_CALL; r[1] = 15; r[2] = 0; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && r[0] == HV_WINDOWS_AVE_TLBI_ACK && r[1] == 0);
    assert(nlog == 1 && log_recs[0].lo == (BIT(60) | (9ULL << 56) | (15ULL << 48)));

    nlog = 0;
    r[0] = HV_WINDOWS_AVE_TLBI_CALL; r[1] = 0xFFFF; r[2] = 0; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && r[0] == HV_WINDOWS_AVE_TLBI_ACK && r[1] == 0 && nlog == 16);

    nlog = 0;
    r[0] = HV_WINDOWS_AVE_TLBI_CALL; r[1] = 16; r[2] = 0; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && (s64)r[1] == -2 && nlog == 0);

    /* 6. Guarded route read fault restores exc_guard and returns error */
    routes[0].fault = true;
    nlog = 0;
    r[0] = HV_WINDOWS_J804_DISP_TLBI_CALL; r[1] = 0; r[2] = 23; r[3] = 0;
    assert(hv_dart_gen3_tlbi_hvc(r) && (s64)r[1] < 0 && nlog == 0 && exc_guard == GUARD_OFF);

    /* 7. Unknown HVC returns false untouched */
    r[0] = 0x12345678ULL;
    assert(!hv_dart_gen3_tlbi_hvc(r) && r[0] == 0x12345678ULL);

    /* 8. Runtime HVC path must never touch the ADT (works from any secondary CPU) */
    assert(adt_calls_after_lock == 0);

    puts("PASS gen3_tlbi");
    return 0;
}
"""


def test_phase1_gen3_dart_tlbi_compiled_e2e_and_no_hardcoded_pas(tmp_path):
    c_path = WIN / "hv_dart_gen3_tlbi.c"
    h_path = WIN / "hv_dart_gen3_tlbi.h"
    assert c_path.exists() and h_path.exists()
    text = c_path.read_text() + h_path.read_text()
    for forbidden in ("board_id", "0x22", "0x200000000", "0x294400000", "0x294c00000",
                      "0x326000000", "0x2a6000000", "0x280c00000", "0x284c00000"):
        assert forbidden not in text, forbidden

    cc = shutil.which("clang") or shutil.which("gcc")
    assert cc, "host C compiler required"
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    for hdr in ("adt.h", "exception.h", "types.h", "utils.h"):
        (stubs / hdr).write_text("#pragma once\n")
    (stubs / "string.h").write_text("#pragma once\n#include_next <string.h>\n")
    shutil.copy2(c_path, stubs / "hv_dart_gen3_tlbi.c")
    shutil.copy2(h_path, stubs / "hv_dart_gen3_tlbi.h")
    harness = tmp_path / "tlbi_host.c"
    harness.write_text(GEN3_TLBI_HARNESS)
    exe = tmp_path / "tlbi_host"
    subprocess.run(
        [cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-I", str(stubs), str(harness), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS gen3_tlbi" in out

    hv_c = no_comments((WIN / "hv.c").read_text())
    assert "hv_dart_gen3_tlbi_init();" in hv_c
    assert "hv_windows_mtp_init();" in hv_c
    mtp_c = no_comments((WIN / "mtp_handoff.c").read_text())
    poll_body = func_body(mtp_c, "void hv_windows_mtp_poll(void)")
    assert "adt_path_offset" not in poll_body
    assert "adt_is_compatible" not in poll_body
    is_v8_body = func_body(mtp_c, "static inline bool mtp_is_ascwrap_v8(void)")
    assert "adt_path_offset" not in is_v8_body
    assert "mtp_ascwrap_v8_cached" in is_v8_body
    assert "hv_input_idle_poll" not in (WIN / "hv.c").read_text()
    assert "--windows-tick-cpu" not in (WIN / "hv_exc.c").read_text()
    standalone_body = func_body(hv_c, "int hv_boot_windows_mu_standalone(void *mu_image, size_t mu_size)")
    assert "allows_no_fast_ipi" in standalone_body
    assert "!hv_fast_ipi()" in standalone_body
    # Standalone boot trims /chosen/carveout-memory-map unconditionally across all SoCs
    # (e.g. MTE tag storage region-id-218), and keeps HV_WINDOWS_CPUFREQ,
    # aura,windows-cpufreq-v1, and aura,windows-unified-display-v1 when GPU FW is measured.
    assert "/chosen/carveout-memory-map" in standalone_body
    assert "hv_windows_trim_carveouts(" in standalone_body
    assert "HV_WINDOWS_CPUFREQ" in standalone_body
    assert "aura,windows-cpufreq-v1" in standalone_body
    assert "HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY" in standalone_body
    carveout_fn = func_body(hv_c, "static bool hv_carveout_entry_applicable(")
    assert "r_end >= orig_top" in carveout_fn


def test_phase1_shared_abis_preserved():
    hv_h = (WIN / "hv.h").read_text()
    assert "HV_WINDOWS_CAPS2_MAGIC" in hv_h
    assert re.search(r"#define\s+HV_WINDOWS_CAPS2_T8152_GIC_TRAPALL\s+BIT\(12\)", hv_h)
    assert re.search(r"#define\s+HV_WINDOWS_CAPS2_NESTED_EL2\s+BIT\(13\)", hv_h)
    assert "HV_WINDOWS_T8152_" not in hv_h

    audio_hdr = (WIN / "hv_audio_j813.h").read_text()
    assert "struct j804_audio_handoff" in audio_hdr
    assert "HV_AUDIO_HANDOFF_BASE" in audio_hdr

    exc_c = no_comments((WIN / "hv_exc.c").read_text())
    assert "HV_WINDOWS_J804_MEDIA_CAPS_CALL" in exc_c or "hv_windows_media_caps_hvc" in exc_c
    assert "hv_audio_j813_ready()" in exc_c
    assert "hv_sep_j804_ready()" in exc_c

    nv2_c = (WIN / "hv_nv2.c").read_text()
    for sym in ("HV_WINDOWS_ISP_TLBI_CALL", "HV_WINDOWS_AVD_TLBI_CALL",
                "HV_WINDOWS_AVE_TLBI_CALL", "HV_WINDOWS_J804_DISP_TLBI_CALL",
                "HV_WINDOWS_ANE_TLBI_CALL", "HV_WINDOWS_J804_MEDIA_CAPS_CALL"):
        assert sym in nv2_c, sym

    sep_c = (WIN / "hv_sep_j804.c").read_text()
    for forbidden in ("J804_PMGR_PS_SPI_P_PA", "J804_SEP_DART_TLBI", "hv_t8152_",
                      "hv_ahci_nvme_"):
        assert forbidden not in sep_c, forbidden
    assert "nvme_xart_read_block" in (REPO / "src/nvme.c").read_text()

    gic_c = no_comments((WIN / "hv_exc_gic.c").read_text())
    for forbidden in ("t8152_unowned_irq", "t8152_vspi", "vdev_spi"):
        assert forbidden not in gic_c, forbidden
    t8152_gic_fn = func_body(gic_c, "bool hv_t8152_gic(void)")
    assert "chip_id" not in t8152_gic_fn
    assert "soft_gic_trapall" in t8152_gic_fn


# ---- 2. Phase 2 Semantic Capabilities & Core HV Unification ------------------------------------

def test_phase2_platform_caps_and_semantic_gates():
    plat_h = (WIN / "hv_platform.h").read_text()
    for added in ("bool wfi_wipes_state;", "bool vuart_no_physical_uart;",
                  "bool soft_gic_trapall;"):
        assert added in plat_h, added
    for removed in ("supports_t8152_vdevs", "supports_j804_board_vdevs",
                    "arm_hv_fatal", "needs_t8152_preflight"):
        assert removed not in plat_h, removed

    rows = caps_rows((WIN / "hv_platform.c").read_text())
    t8152_rows = [r for r in rows if field(r, "chip_id") == "T8152"]
    assert len(t8152_rows) == 1, "J804 board_id=0x22 row must be deleted; keep single generic T8152"
    row = t8152_rows[0]
    assert field(row, "board_id") == "0"
    for flag in ("absent_pmuv3", "ecv_broken", "trap_el1_cntp_timer", "lower_tick_when_fb_paused",
                 "quiesce_guest_vtimer", "soft_gic_cpuif", "soft_gic_trapall", "require_wfi_trap",
                 "allows_no_fast_ipi", "force_arch_actlr_el12", "wfi_wipes_state",
                 "vuart_no_physical_uart", "supports_nv2", "supports_cpufreq_hvc",
                 "supports_mtp_handoff", "supports_sysreg_fastpath", "release_non_proxy_usb",
                 "restore_hpm_irqs", "map_el2_adt_alias", "log_tso_boot_sysregs",
                 "guest_owns_ans"):
        assert field(row, flag) == "true", flag
    assert field(row, "require_wfe_trap") != "true"
    assert field(row, "gic_timer_p_ppi") == "17"
    assert field(row, "gic_timer_v_ppi") == "18"
    assert field(row, "supports_standby_wake") != "true"
    assert field(row, "supports_deep_wfi_cap") != "true"

    # M5 bare-metal EL1 keeps soft_gic_trapall false and enables the zero-spill sysreg fastpath.
    for chip in ("T8142", "T6050", "T6051"):
        for r in [x for x in rows if field(x, "chip_id") == chip]:
            assert field(r, "soft_gic_trapall") != "true", chip
            assert field(r, "supports_sysreg_fastpath") == "true", chip

    # Semantic cap replacements (zero raw T8152 checks in these files).
    for rel, required in [
        ("src/hv/windows/windows_compat.c", "wfi_wipes_state"),
        ("src/hv/windows/hv_sleep.c", "wfi_wipes_state"),
        ("src/hv/hv_vuart.c", "vuart_no_physical_uart"),
    ]:
        src = no_comments((REPO / rel).read_text())
        assert required in src, (rel, required)
        assert "chip_id == T8152" not in src and "chip_id != T8152" not in src, rel

    vuart_src = (REPO / "src/hv/hv_vuart.c").read_text()
    assert "hv_input_owns_vuart_rx" not in vuart_src

    hv_c = no_comments((WIN / "hv.c").read_text())
    for forbidden in ("aura,windows-usb-j804-v1", "hv_t8152_preflight", "hv_t8152_verify",
                      "hv_t8152_allow", "hv_t8152_guest_ram", "hv_t8152_hcr_filter",
                      "hv_t8152_policy_armed", "hv_ahci_", "hv_scanout_",
                      "hv_input_", "hv_usb_", "hv_gpu_", "hv_cppc_", "hv_power_",
                      "hv_borealis_", "hv_fatal_", "hv_status_", "hv_pmp_j804_"):
        assert forbidden not in hv_c, forbidden
    hcr_fn = func_body(hv_c, "void hv_write_hcr(u64 val)")
    assert "require_wfi_trap" in hcr_fn and "require_wfe_trap" in hcr_fn
    assert "chip_id != T8152" not in hv_c

    undef_c = no_comments((WIN / "hv_exc_undef.c").read_text())
    assert "hv_t8152_guest_ram" not in undef_c
    assert "hv_pt_is_ram" in func_body(undef_c, "static u64 hv_absent_pmu_translate(")
    assert "t8152_next" not in undef_c
    assert "chip_id == T8152" not in undef_c

    alias_c = no_comments((WIN / "hv_aic_alias.c").read_text())
    assert "hv_aic_t8152_unified_live" not in alias_c
    assert "hv_aic_alias_t8152_usb" not in alias_c
    assert "hv_aic_alias_t8152_gpu" not in alias_c
    assert "static const struct hv_aic_alias hv_aic_aliases_t8152[]" in alias_c


# ---- 3. Phase 3 Deleted Legacy Carrier Files & Preserved Non-Windows M6 Files -----------------

DELETED_CARRIER_STEMS = (
    "hv_t8152", "hv_fatal", "hv_serror", "hv_status", "ahci_model", "hv_ahci",
    "ahci_nvme", "hv_ahci_nvme", "gpt_check", "hv_vdev_spi", "hv_usb", "hv_usb_dart",
    "hv_gpu", "gpu_t8152_admit", "gpu_t8152_power", "gpu_t8152_probe", "gpu_t8152_g2",
    "gpu_t8152_uat", "hv_input", "input_model", "hid_desc", "input_kbd", "input_tp",
    "input_ptp", "input_haptics", "hv_scanout", "scanout_model", "hv_cppc", "hv_power",
    "hv_borealis_j804", "hv_audio_j804", "hv_pmp_j804", "hv_isp_j804", "hv_sdxc_j804",
    "hv_avd_j804", "hv_ave_j804", "hv_ane_j804", "j804_n1",
)


def test_phase3_legacy_carrier_deleted_and_stage1_preserved():
    for stem in DELETED_CARRIER_STEMS:
        assert not (WIN / f"{stem}.c").exists(), f"{stem}.c still exists"
        assert not (WIN / f"{stem}.h").exists(), f"{stem}.h still exists"
    for extra in ("hv_fatal_apl.c", "gpu_t8152_power_recipe.c", "gpu_t8152_g2_recipe.c"):
        assert not (WIN / extra).exists(), f"{extra} still exists"

    mk = (REPO / "Makefile").read_text()
    assert "J804_GPU_POWER" not in mk
    assert "J804_GPU_G2" not in mk
    assert "J804_GPU_PROFILE" in mk
    assert "hv_dart_gen3_tlbi.o" in mk

    # Non-Windows Stage 1/2/Linux M6 files must stay intact.
    for keep in ("src/smp.c", "src/cpufreq.c", "src/usb_t8152.c", "src/bringup_t8152.c",
                 "src/kboot_gpu_t8152.c", "tools/j804-build-aura.sh",
                 "tools/g18g_firmware_identity.py", "src/chickens.c"):
        assert (REPO / keep).exists(), keep


# ---- 4. Phase 4 Unified M6 Subsystems (USB, NVMe, MTP, N1) ------------------------------------

def test_phase4_usb_nvme_mtp_n1_unified():
    usb_c = no_comments((REPO / "src/usb.c").read_text())
    rel_fn = func_body(usb_c, "void usb_release_non_proxy_for_guest(")
    assert "T8152" in rel_fn and "T6051" in rel_fn

    nvme_c = no_comments((REPO / "src/nvme.c").read_text())
    shut_fn = func_body(nvme_c, "bool nvme_guest_controller_shutdown(void)")
    assert "nvme-secure-reg-layout" not in shut_fn
    wake_fn = func_body(nvme_c, "int nvme_prepare_wake_handoff(void)")
    assert "T8152" in wake_fn and "T6051" in wake_fn

    mtp_handoff = no_comments((WIN / "mtp_handoff.c").read_text())
    assert "board_id == 0x22" not in mtp_handoff
    assert 'iop,ascwrap-v8' in mtp_handoff

    mtp_t8152 = no_comments((WIN / "hv_mtp_t8152.c").read_text() +
                            (WIN / "mtp_bringup.c").read_text() +
                            (WIN / "mtp_bringup.h").read_text())
    for forbidden in ("MTP_T8152_ASC", "MTP_T8152_DART", "MTP_T8152_PMGR_PS",
                      "board_id == 0x22", "hv_t8152_", "hv_input", "input_kbd"):
        assert forbidden not in mtp_t8152, forbidden

    n1_c = no_comments((WIN / "windows_n1.c").read_text())
    assert "j804_n1.h" not in n1_c
    assert "apcie,t8152" in n1_c
    assert "dart,gen3" in n1_c
    assert "HV_WINDOWS_N1_TLBI_CALL" in n1_c
    for hardcoded in ("0x388000000", "0x388028000", "0x38f010000", "0x31a00000c", "board_id == 0x22"):
        assert hardcoded not in n1_c, hardcoded

    proxy_c = no_comments((REPO / "src/proxy.c").read_text())
    assert "hv_j804_n1_" not in proxy_c
    n1_case = proxy_c[proxy_c.index("case P_HV_WINDOWS_N1_PREPARE:"):
                      proxy_c.index("case P_HV_WINDOWS_HEAP_HIGH_WATER:")]
    assert "chip_id != T8152" not in n1_case


# ---- 5. Phase 5 Unified Python proxyclient & G18G GPU FW Measurement --------------------------

def test_phase5_python_unified_m6_profile_and_gpu_fw(tmp_path):
    assert not (REPO / "proxyclient/aura/windows_vdevs.py").exists()
    assert not (REPO / "proxyclient/tools/windows_nvme_gate.py").exists()
    rg = (REPO / "proxyclient/tools/run_guest.py").read_text()
    assert "run_windows_t8152" not in rg
    assert "--windows-guest-ram" not in rg

    # Unified 0x8152 profile boots WITHOUT requiring guest_ram, using exact unified tokens.
    fd = tmp_path / "mu.fd"
    fd.write_bytes(bytes(range(256)) * 64)
    profile = {
        "schema": "aura.windows.boot.v1",
        "name": "m6-unified-fixture",
        "target": {"chip_id": "0x8152", "model": "Mac18,1"},
        "mu": {
            "path": fd.name,
            "sha256": hashlib.sha256(fd.read_bytes()).hexdigest(),
            "entry_offset": "0x0",
        },
        "framebuffer": "bgra-shadow",
        "usb": "passthrough-adt",
        "mtp": "rtkit-handoff",
        "cpufreq": "boot-dvfs",
        "unified_display": "direct-dcp-gpu",
        "guest_compatibility": "absent-pmuv3-undef",
        "nested_el2": True,
        "n1": "auto",
    }
    pfile = tmp_path / "m6.json"
    pfile.write_text(json.dumps(profile))
    plan = windows.plan_profile(pfile)
    assert plan.chip_id == 0x8152
    assert not hasattr(plan, "guest_ram")
    assert plan.usb == "j804-v1" or plan.usb == "passthrough-adt"
    assert plan.mtp in ("j804-v1", "rtkit-handoff")
    assert plan.cpufreq == "boot-dvfs"
    assert plan.unified_display in ("j804-v1", "direct-dcp-gpu")
    assert plan.guest_compatibility in ("t8152-pmu-undef", "absent-pmuv3-undef")
    assert plan.nested_el2 is True
    assert plan.gic_cpuif == "software"
    assert plan.n1 == "auto"

    # Unlisted future T8152 Mac (e.g. Mac18,2) also plans cleanly with generic tokens!
    profile["target"]["model"] = "Mac18,2"
    pfile2 = tmp_path / "m6_generic.json"
    pfile2.write_text(json.dumps(profile))
    plan2 = windows.plan_profile(pfile2)
    assert plan2.usb == "passthrough-adt"
    assert plan2.mtp == "rtkit-handoff"
    assert plan2.cpufreq == "boot-dvfs"
    assert plan2.unified_display == "direct-dcp-gpu"
    assert plan2.nested_el2 is True

    # 0x8152 G18G GPU firmware measurement matches windows_gpu_fw.c structural TLVs.
    class FakeNode:
        def __init__(self, props):
            self._properties = dict(props)

    def make_g18g_chunk(size, rtkit_ver=b"RTKit-3514.60.8\x00"):
        buf = bytearray(size)
        struct.pack_into("<III", buf, 0x204, 0x64697575, 5, 0x300)
        buf[0x300:0x300 + len(rtkit_ver)] = rtkit_ver
        buf[0x400:0x40C] = b"_COS" + struct.pack("<II", 4, 0x8152)
        buf[0x420:0x430] = b"dArW" + struct.pack("<I", 8) + b"\x01" * 8
        return bytes(buf)

    gfx_raw = make_g18g_chunk(0x50000, b"RTKit-3514.60.8\x00")
    gfx1_raw = make_g18g_chunk(0x54000, b"RTKit-3514.60.8\x00")
    adt = {
        "/arm-io/gfx-asc": FakeNode({
            "segment-ranges": struct.pack("<QQQII", 0x900000000, 0, 0x900000000, 0x50000, 0),
            "segment-names": b"__TEXT;__DATA\x00",
        }),
        "/arm-io/gfx1-asc": FakeNode({
            "segment-ranges": struct.pack("<QQQII", 0x900100000, 0, 0x900100000, 0x54000, 0),
            "segment-names": b"__TEXT;__DATA\x00",
        }),
    }

    def readmem(pa, sz):
        if pa == 0x900000000 and sz == 0x50000:
            return gfx_raw
        if pa == 0x900100000 and sz == 0x54000:
            return gfx1_raw
        raise AssertionError((hex(pa), hex(sz)))

    res = windows.measure_t8152_gpu_fw(adt, readmem)
    assert res is not None
    blob, receipt = res
    assert len(blob) == 48
    build, total, phys, sha = struct.unpack("<IIQ32s", blob)
    assert build == 0x00026C62
    assert total == 0xA4000 and phys == 0x900000000
    assert sha == hashlib.sha256(gfx_raw + gfx1_raw).digest()
    assert receipt["build"] == 0x00026C62

    hv_init = (REPO / "proxyclient/aura/hv/__init__.py").read_text()
    pub_fn = hv_init[hv_init.index("def _publish_windows_gpu_fw("):
                     hv_init.index("def setup_adt(")]
    assert "0x8152" in pub_fn


def test_phase4_pure_mtp_scm_and_dart_replays(tmp_path):
    """Preserve ASan/UBSan replay coverage of pure mtp_scm.c and mtp_dart_t8152.c."""
    cc = shutil.which("clang")
    if cc is None:
        pytest.skip("no host clang")
    (tmp_path / "types.h").write_text(
        "#pragma once\n#include <stdbool.h>\n#include <stddef.h>\n"
        "#include <stdint.h>\n#include <sys/types.h>\n"
        "typedef unsigned long u64;\ntypedef uint32_t u32;\n"
        "typedef uint16_t u16;\ntypedef uint8_t u8;\n"
        "typedef int8_t s8;\ntypedef int16_t s16;\n"
        "typedef int32_t s32;\ntypedef long s64;\n"
        "#define BIT(x) (1UL << (x))\n"
    )
    for name in ("mtp_scm.c", "mtp_scm.h", "mtp_dart_t8152.c", "mtp_dart_t8152.h"):
        shutil.copy2(WIN / name, tmp_path / name)

    cases = [
        ("scm", "mtp_scm.c", "windows_mtp_scm_host.c", ["100000"],
         ["checksum", "ring_rx", "ring_rx_refusals", "oversize", "ring_tx", "parse", "build",
          "init", "events", "ack", "fuzz"]),
        ("dart", "mtp_dart_t8152.c", "windows_mtp_dart_host.c", [],
         ["pte_format", "dva_plan", "walk", "foreign", "mapped", "tables", "args",
          "l3_boundary"]),
    ]
    for key, src, driver, args, want_order in cases:
        exe = tmp_path / f"{key}-host"
        subprocess.run(
            [cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-DMTP_HOST_TEST",
             "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-iquote", str(tmp_path),
             str(tmp_path / src), str(REPO / "tests/e2e" / driver), "-o", str(exe)],
            check=True, capture_output=True, text=True, timeout=120,
        )
        run = subprocess.run([str(exe), *args], capture_output=True, text=True, timeout=120)
        assert run.returncode == 0, run.stdout[-2000:] + run.stderr[-2000:]
        lines = [json.loads(line) for line in run.stdout.splitlines() if line.startswith("{")]
        assert [line["case"] for line in lines] == want_order
        assert all(line["result"] == "passed" for line in lines)

