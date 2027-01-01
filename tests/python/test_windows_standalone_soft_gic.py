# SPDX-License-Identifier: MIT
"""Standalone winmu= software-GIC WinPE support + dual-mode AicHal handoff tests.

Failure modes verified before implementation:
1. Standalone winmu= flag policy across all 21 Apple Silicon SoCs:
   - M1/M2/M3/M4 Pro/A18 Pro rows (supports_nv2 && !soft_gic_cpuif && !soft_gic_trapall)
     MUST enable HV_WINDOWS_SOFT_GIC_TRAPALL in hv_boot_windows_mu_standalone() so stock
     WinPE without AicHal never hits the hv_exc_irq() early-return freeze on its first
     USB/NVMe interrupt.
   - T8132, T6041, T8142, T6050, T6051 (soft_gic_cpuif == true), T8152 (soft_gic_trapall == true),
     and unknown fallback chips (supports_nv2 == false) MUST stay untouched.
2. Timer PPI alignment across every SoC where hv_t8152_gic() can activate:
   - hv_gic_timer_p_intid() / hv_gic_timer_v_intid() fall back from 0 to (30, 27).
   - Every chip row in hv_soc_caps_table[] must resolve to valid PPIs in [16, 31] matching
     its Mu GTDT.aslc: (30, 27) on T8103, T6000, T6001, T6020, T6021, T6022, T8122, T6030,
     T6031, T6034; and (17, 18) on T6002, T8112, T6032, T8132, T6040, T6041, T8140, T8142,
     T6050, T6051, T8152.
3. Dual-mode WinPE vs AicHal handoff safety (compiled C behavioral E2E test):
   - Scenario A (Stock WinPE / no AicHal): Mu runs native AIC (ICH_HCR_EL2=0, HCR_IMO=0),
     ExitBootServices claims t8152_gic_owned=true with ICH_HCR_EL2=0x1c01 and HCR_IMO|HCR_FMO,
     and hv_gic_cpuif_active() stays true for the entire WinPE session.
   - Scenario B (Installed Windows WITH AicHal): ExitBootServices claims t8152_gic_owned=true
     for early GICv3 init/clock calibration, then AicHal's hv_native_aic_windows_controller_ready()
     releases HV_WINDOWS_SOFT_GIC_TRAPALL + t8152_gic_owned + t8152_gic_claimed, migrates any
     pending SGI to ipi_pending, unmasks any held owned enabled SPI, clears locked-sysreg
     timer_held IMASK, drops to ICH_HCR_EL2=0 & HCR_IMO=0, and prevents re-claiming.
     No CPU may retain the software interface or stale deadlines, and APs must
     retain both timer mask ownership bits until they clear their local IMASK.
   - A secondary CPU's carrier IAR can precede global CONFIG while EOIR follows
     it. Complete that IRQ, reject new deliveries and stop handling retired traps.
   - Scenario C (Mandatory trap-all refusal): T8152 (soft_gic_trapall) and FEAT_NV2 armed
     (HV_WINDOWS_NESTED_EL2) MUST continue to refuse hv_native_aic_windows_controller_ready().
4. T8103 (AIC1) alias ownership under standalone soft-GIC:
   - hv_aic_alias_table() must expose hv_aic_aliases_t8103 whenever chip_id == T8103 &&
     hv_t8152_gic() so standalone WinPE unmasks USB/NVMe/SPI3 lines in AIC1, and turns off
     once AicHal releases trap-all or NV2 disarms.
"""

from pathlib import Path
import re
import subprocess
import sys

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"
sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_windows_t8142_caps import caps_rows, field  # noqa: E402


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def extract_c_fn(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth = 0
    for i in range(brace, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(f"unterminated body for {signature}")


# ---- 1. Source-level contracts ----------------------------------------------------------------

def test_standalone_enables_soft_gic_trapall_and_preserves_invariants():
    hv_c = no_comments((WIN / "hv.c").read_text())
    boot = extract_c_fn(hv_c, "int hv_boot_windows_mu_standalone(void *mu_image, size_t mu_size)")
    assert "caps->supports_nv2 && !caps->soft_gic_cpuif && !caps->soft_gic_trapall" in boot
    assert "flags |= HV_WINDOWS_SOFT_GIC_TRAPALL;" in boot
    assert boot.index("HV_WINDOWS_SOFT_GIC_TRAPALL") < boot.index("hv_windows_configure(flags)")

    assert "void hv_windows_disable_soft_gic_trapall(void)" in hv_c
    assert "void hv_windows_disable_soft_gic_trapall(void);" in (WIN / "hv.h").read_text()
    assert "void hv_t8152_gic_release(void);" in (WIN / "hv.h").read_text()

    aic_c = no_comments((WIN / "hv_aic.c").read_text())
    assert "if (!hv_windows_soft_gic_trapall_enabled())" in aic_c
    ready = extract_c_fn(aic_c, "bool hv_native_aic_windows_controller_ready(const char *source)")
    assert "soft_gic_trapall" in ready
    assert "hv_windows_nested_el2_enabled()" in ready
    assert "hv_t8152_gic_release();" in ready
    assert ready.index("hv_t8152_gic_owned()") < ready.index("windows_aic_enabled, true")
    assert ready.index("hv_t8152_gic_release();") < ready.index("windows_aic_enabled, true")

    alias_c = no_comments((WIN / "hv_aic_alias.c").read_text())
    table_fn = extract_c_fn(alias_c, "static const struct hv_aic_alias *hv_aic_alias_table(u32 *count)")
    assert "chip_id == T8103 && hv_t8152_gic()" in table_fn


def test_every_soc_row_timer_ppis_and_standalone_soft_gic_eligibility():
    rows = caps_rows((WIN / "hv_platform.c").read_text())

    expected_ppis = {
        # Architectural GICv3 PPIs (30, 27) — Mu GTDT overrides to 30/27.
        "T8103": (30, 27),
        "T6000": (30, 27),
        "T6001": (30, 27),
        "T6020": (30, 27),
        "T6021": (30, 27),
        "T6022": (30, 27),
        "T8122": (30, 27),
        "T6030": (30, 27),
        "T6031": (30, 27),
        "T6034": (30, 27),
        # Apple GTDT PPIs (17, 18) — Mu GTDT uses PcdArmArchTimer* defaults 17/18.
        "T6002": (17, 18),
        "T8112": (17, 18),
        "T6032": (17, 18),
        "T8132": (17, 18),
        "T6040": (17, 18),
        "T6041": (17, 18),
        "T8140": (17, 18),
        "T8142": (17, 18),
        "T6050": (17, 18),
        "T6051": (17, 18),
        "T8152": (17, 18),
    }
    expected_standalone_trapall = {
        "T8103", "T6000", "T6001", "T6002",
        "T8112", "T6020", "T6021", "T6022",
        "T8122", "T6030", "T6031", "T6032", "T6034",
        "T6040", "T8140",
    }
    expected_untouched = {"T8132", "T6041", "T8142", "T6050", "T6051", "T8152"}

    seen_chips = set()
    for r in rows:
        chip = field(r, "chip_id")
        board = field(r, "board_id")
        seen_chips.add(chip)
        assert chip in expected_ppis, f"unexpected chip {chip} in hv_soc_caps_table"
        assert field(r, "supports_nv2") == "true", f"{chip} board {board} missing supports_nv2"

        raw_p = int(field(r, "gic_timer_p_ppi") or "0", 0)
        raw_v = int(field(r, "gic_timer_v_ppi") or "0", 0)
        eff_p = raw_p if raw_p else 30
        eff_v = raw_v if raw_v else 27
        assert 16 <= eff_p <= 31 and 16 <= eff_v <= 31 and eff_p != eff_v, (chip, eff_p, eff_v)
        assert (eff_p, eff_v) == expected_ppis[chip], (
            f"{chip} board {board}: got timer PPIs ({eff_p}, {eff_v}), expected {expected_ppis[chip]}"
        )

        soft_cpuif = field(r, "soft_gic_cpuif") == "true"
        soft_trapall = field(r, "soft_gic_trapall") == "true"
        eligible = (field(r, "supports_nv2") == "true") and (not soft_cpuif) and (not soft_trapall)
        if chip in expected_standalone_trapall:
            assert eligible, f"{chip} board {board} should enable standalone HV_WINDOWS_SOFT_GIC_TRAPALL"
        else:
            assert chip in expected_untouched
            assert not eligible, f"{chip} board {board} must keep its existing soft-GIC profile"

    assert seen_chips == set(expected_ppis.keys())


# ---- 2. Compiled C behavioral E2E harness (WinPE vs AicHal vs T8152/NV2) ----------------------

def test_dual_mode_winpe_and_aichal_handoff_compiled_e2e(tmp_path):
    hv_c = (WIN / "hv.c").read_text()
    gic_c = (WIN / "hv_exc_gic.c").read_text()
    aic_c = (WIN / "hv_aic.c").read_text()

    fn_soft_trapall_en = extract_c_fn(hv_c, "bool hv_windows_soft_gic_trapall_enabled(void)")
    fn_soft_trapall_dis = extract_c_fn(hv_c, "void hv_windows_disable_soft_gic_trapall(void)")
    fn_nested_en = extract_c_fn(hv_c, "bool hv_windows_nested_el2_enabled(void)")

    fn_t8152_gic = extract_c_fn(gic_c, "bool hv_t8152_gic(void)")
    fn_wait_owned = extract_c_fn(gic_c, "static void hv_t8152_gic_wait_owned(void)")
    fn_t8152_owned = extract_c_fn(gic_c, "bool hv_t8152_gic_owned(void)")
    fn_route_cpu = extract_c_fn(gic_c, "static void hv_t8152_gic_route_cpu(void)")
    fn_reset_el1 = extract_c_fn(gic_c, "void hv_t8152_gic_reset_for_el1(void)")
    fn_claim = extract_c_fn(gic_c, "void hv_t8152_gic_claim(const char *why)")
    fn_release = extract_c_fn(gic_c, "void hv_t8152_gic_release(void)")
    fn_enter_cpu_gic = extract_c_fn(gic_c, "bool hv_t8152_gic_enter_cpu(bool os_phase)")
    fn_carrier = extract_c_fn(gic_c, "bool hv_handle_native_aic_carrier_cpuif(")

    fn_apply_hcr = extract_c_fn(aic_c, "void hv_native_aic_apply_hcr_route(enum hv_native_aic_hcr_route route)")
    fn_enter_cpu_aic = extract_c_fn(aic_c, "void hv_native_aic_enter_cpu(void)")
    fn_ctrl_ready = extract_c_fn(aic_c, "bool hv_native_aic_windows_controller_ready(const char *source)")

    stubs = tmp_path / "stubs"
    stubs.mkdir()
    for hdr in ("cpu_regs.h", "types.h", "utils.h", "windows_regs.h", "soc.h"):
        (stubs / hdr).write_text("/* host stub */\n")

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
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef int64_t s64;

#define BIT(x) (1ULL << (x))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define sys_reg(a,b,c,d,e) 0
#define MAX_CPUS 4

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

#define HV_WINDOWS_TSO              BIT(6)
#define HV_WINDOWS_NESTED_EL2       BIT(7)
#define HV_WINDOWS_SOFT_GIC_TRAPALL BIT(8)

#define HCR_IMO BIT(4)
#define HCR_FMO BIT(3)
#define HCR_VF  BIT(6)
#define HCR_VI  BIT(7)

#define CNTx_CTL_IMASK BIT(1)
#define HV_GUEST_IPI_DELIVERABLE    BIT(0)
#define HV_GUEST_IPI_QUEUED_CARRIER BIT(31)

#define ENABLE_NATIVE_AIC_PASSTHROUGH 1

enum hv_native_aic_hcr_route {{
    HV_NATIVE_AIC_HCR_PASSTHROUGH,
    HV_NATIVE_AIC_HCR_STARTUP_CARRIER,
    HV_NATIVE_AIC_HCR_SYNTHETIC_DOORBELL,
    HV_NATIVE_AIC_HCR_STARTUP_PENDING,
    HV_NATIVE_AIC_HCR_CLEAR_VI,
}};

enum {{
    REG_HCR_EL2 = 1,
    REG_ICH_HCR_EL2,
    REG_ICH_VMCR_EL2,
    REG_CNTP_CTL_EL02,
    REG_CNTV_CTL_EL02,
    REG_CNTHP_CTL_EL2,
    REG_CNTHP_TVAL_EL2,
    REG_CNTP_CTL_EL0,
    REG_CNTP_TVAL_EL0,
    REG_CNTP_CVAL_EL0,
}};
#define HCR_EL2            REG_HCR_EL2
#define ICH_HCR_EL2        REG_ICH_HCR_EL2
#define ICH_VMCR_EL2       REG_ICH_VMCR_EL2
#define CNTP_CTL_EL02      REG_CNTP_CTL_EL02
#define CNTV_CTL_EL02      REG_CNTV_CTL_EL02
#define SYS_CNTHP_CTL_EL2  REG_CNTHP_CTL_EL2
#define SYS_CNTHP_TVAL_EL2 REG_CNTHP_TVAL_EL2
#define CNTP_CTL_EL0       REG_CNTP_CTL_EL0
#define CNTP_TVAL_EL0      REG_CNTP_TVAL_EL0
#define CNTP_CVAL_EL0      REG_CNTP_CVAL_EL0

static u32 chip_id;
static u32 board_id;
static u64 cur_cpu;
static u64 mock_hcr[MAX_CPUS];
static u64 mock_ich_hcr[MAX_CPUS];
static u64 mock_ich_vmcr[MAX_CPUS];
static u64 mock_cntp_ctl[MAX_CPUS];
static u64 mock_cntv_ctl[MAX_CPUS];
static u64 hv_windows_flags;

static u64 mrs_impl(int r)
{{
    switch (r) {{
        case REG_HCR_EL2:       return mock_hcr[cur_cpu];
        case REG_ICH_HCR_EL2:   return mock_ich_hcr[cur_cpu];
        case REG_ICH_VMCR_EL2:  return mock_ich_vmcr[cur_cpu];
        case REG_CNTP_CTL_EL02: return mock_cntp_ctl[cur_cpu];
        case REG_CNTV_CTL_EL02: return mock_cntv_ctl[cur_cpu];
        default: assert(0); return 0;
    }}
}}
static void msr_impl(int r, u64 v)
{{
    switch (r) {{
        case REG_HCR_EL2:       mock_hcr[cur_cpu] = v; break;
        case REG_ICH_HCR_EL2:   mock_ich_hcr[cur_cpu] = v; break;
        case REG_ICH_VMCR_EL2:  mock_ich_vmcr[cur_cpu] = v; break;
        case REG_CNTP_CTL_EL02: mock_cntp_ctl[cur_cpu] = v; break;
        case REG_CNTV_CTL_EL02: mock_cntv_ctl[cur_cpu] = v; break;
        default: assert(0); break;
    }}
}}
#define mrs(r)       mrs_impl(r)
#define msr(r, v)    msr_impl(r, (v))
#define reg_clr(r,b) msr_impl(r, mrs_impl(r) & ~(u64)(b))
#define sysop(op)    ((void)(op))
static int smp_id(void) {{ return (int)cur_cpu; }}
static void hv_write_hcr(u64 v) {{ mock_hcr[cur_cpu] = v; }}

#include "hv_platform.c"
#include "hv_gic_cpuif.c"

struct hv_t8152_cpuif_aux {{
    bool brought_up;
    bool stale_p;
    bool stale_v;
    u64 stale_cval_p;
    u64 stale_cval_v;
    bool timer_held[2];
    bool timer_disabled_logged[2];
    bool unknown_logged;
}};

struct hv_pcpu_mock {{
    u64 ipi_pending;
    u64 vgic_pmr;
    bool carrier_stack_ready, carrier_delivery_proven, carrier_irq_active;
    u32 carrier_iar_count, carrier_eoi_count;
}};
static struct hv_pcpu_mock pcpu_mock[MAX_CPUS];
#define PERCPU_N(cpu, field) (pcpu_mock[(cpu)].field)
#define PERCPU(field) PERCPU_N(cur_cpu, field)
#define SYSREG_ISS(reg) (reg)
enum {{ ICC_PMR_EL1, ICC_IAR1_EL1, ICC_EOIR1_EL1, ICC_BPR1_EL1, ICC_IGRPEN1_EL1 }};
#define ICH_LR_VIRTUAL_MASK 0xffffff
#define hv_native_aic_trace_record(...) ((void)0)
static u32 hv_carrier_do_iar1(void)
{{
    assert(!PERCPU(carrier_irq_active));
    PERCPU(carrier_irq_active) = true;
    return 18;
}}
static void hv_carrier_do_eoir1(u32 intid)
{{
    assert(PERCPU(carrier_irq_active) && intid == 18);
    PERCPU(carrier_irq_active) = false;
}}

static struct gicv3_cpuif t8152_cpuif[MAX_CPUS];
static struct hv_t8152_cpuif_aux t8152_cpuif_aux[MAX_CPUS];
static bool t8152_gic_claimed;
static bool t8152_gic_owned;

#define HV_T8152_ICH_HCR_TRAPALL 0x1c01
#define HV_T8152_ICH_VMCR_VENG1  BIT(1)

static bool native_aic_active;
static bool windows_aic_phase;
static bool windows_aic_enabled;
static bool windows_ready_claimed;

static u32 mock_unmask_calls;
static u32 mock_last_unmasked_phys;
static u32 mock_retire_sgis_calls;
static u32 mock_timer_reflect_enable_calls;

static u32 hv_vgic3_num_lrs(void) {{ return 4; }}
static void hv_vgic3_write_lr(u32 lr, u64 v) {{ (void)lr; (void)v; }}
static u16 hv_vgic3_num_cpus(void) {{ return MAX_CPUS; }}
static int hv_vgic3_cpu_for_frame(u16 frame) {{ return (int)frame; }}
static bool hv_aic_alias_is_owned(u32 published) {{ return published == 996u; }}
static u32 hv_aic_alias_to_physical(u32 published) {{ return published == 996u ? 2366u : published; }}
static bool hv_vgic3_spi_enabled(u32 intid) {{ return intid == 996u; }}
static void aic_set_mask(int irq, bool mask)
{{
    if (!mask) {{
        mock_unmask_calls++;
        mock_last_unmasked_phys = (u32)irq;
    }}
}}
static void hv_carrier_retire_active_sgis(void) {{ mock_retire_sgis_calls++; }}
static void hv_timer_reflect_enable(void) {{ mock_timer_reflect_enable_calls++; }}
static bool hv_native_aic_windows_active(void) {{ return __atomic_load_n(&windows_aic_phase, __ATOMIC_ACQUIRE); }}
static bool hv_native_aic_windows_ready(void) {{ return __atomic_load_n(&windows_aic_enabled, __ATOMIC_ACQUIRE); }}

{fn_soft_trapall_en}
{fn_soft_trapall_dis}
{fn_nested_en}
{fn_t8152_gic}
{fn_wait_owned}
{fn_t8152_owned}
{fn_route_cpu}
{fn_reset_el1}
{fn_claim}
{fn_release}
{fn_enter_cpu_gic}
{fn_apply_hcr}
{fn_enter_cpu_aic}
{fn_ctrl_ready}
{fn_carrier}

static void reset_session(u32 chip, u32 board, u64 flags)
{{
    chip_id = chip;
    board_id = board;
    cur_cpu = 0;
    hv_windows_flags = flags;
    memset(mock_hcr, 0, sizeof(mock_hcr));
    memset(mock_ich_hcr, 0, sizeof(mock_ich_hcr));
    memset(mock_ich_vmcr, 0, sizeof(mock_ich_vmcr));
    memset(mock_cntp_ctl, 0, sizeof(mock_cntp_ctl));
    memset(mock_cntv_ctl, 0, sizeof(mock_cntv_ctl));
    memset(pcpu_mock, 0, sizeof(pcpu_mock));
    memset(t8152_cpuif, 0, sizeof(t8152_cpuif));
    memset(t8152_cpuif_aux, 0, sizeof(t8152_cpuif_aux));
    t8152_gic_claimed = false;
    t8152_gic_owned = false;
    native_aic_active = true;
    windows_aic_phase = false;
    windows_aic_enabled = false;
    windows_ready_claimed = false;
    mock_unmask_calls = 0;
    mock_last_unmasked_phys = 0;
    mock_retire_sgis_calls = 0;
    mock_timer_reflect_enable_calls = 0;
}}

static u64 standalone_flags_for(u32 chip, u32 board)
{{
    chip_id = chip;
    board_id = board;
    const struct hv_soc_caps *caps = hv_soc_caps_get();
    u64 flags = HV_WINDOWS_TSO;
    if (caps->supports_nv2 && !caps->soft_gic_cpuif && !caps->soft_gic_trapall)
        flags |= HV_WINDOWS_SOFT_GIC_TRAPALL;
    return flags;
}}

int main(void)
{{
    /* --- Scenario A: Stock WinPE (no AicHal) on T6031 (M3 Max) --- */
    u64 f = standalone_flags_for(T6031, 0x46);
    assert((f & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);
    reset_session(T6031, 0x46, f);

    /* Mu phase: native AIC passthrough (ICH_HCR_EL2 = 0, IMO = 0). */
    hv_native_aic_enter_cpu();
    assert(!hv_t8152_gic_owned());
    assert(mock_ich_hcr[0] == 0);
    assert((mock_hcr[0] & HCR_IMO) == 0 && (mock_hcr[0] & HCR_FMO) != 0);

    /* Mu ExitBootServices -> claims trap-all software GICv3. */
    windows_aic_phase = true;
    hv_native_aic_enter_cpu();
    assert(hv_t8152_gic() && hv_t8152_gic_owned());
    assert(mock_ich_hcr[0] == HV_T8152_ICH_HCR_TRAPALL);
    assert(mock_ich_vmcr[0] == HV_T8152_ICH_VMCR_VENG1);
    assert((mock_hcr[0] & (HCR_IMO | HCR_FMO)) == (HCR_IMO | HCR_FMO));

    /* Secondary CPU brought up under WinPE also gets trap-all GICv3. */
    cur_cpu = 1;
    hv_native_aic_enter_cpu();
    assert(mock_ich_hcr[1] == HV_T8152_ICH_HCR_TRAPALL);
    assert((mock_hcr[1] & (HCR_IMO | HCR_FMO)) == (HCR_IMO | HCR_FMO));

    /* A native-AIC AP can still be handling the startup carrier at CONFIG. */
    reset_session(T6031, 0x46, HV_WINDOWS_TSO);
    windows_aic_phase = true;
    cur_cpu = 1;
    hv_native_aic_enter_cpu();
    assert(mock_ich_hcr[1] & BIT(12));
    PERCPU(carrier_stack_ready) = true;
    u64 regs[32] = {{0}};
    assert(hv_handle_native_aic_carrier_cpuif(ICC_IAR1_EL1, true, 0, regs, false));
    assert(regs[0] == 18 && PERCPU(carrier_irq_active));
    cur_cpu = 0;
    assert(hv_native_aic_windows_controller_ready("CONFIG"));
    cur_cpu = 1;
    assert(hv_handle_native_aic_carrier_cpuif(ICC_EOIR1_EL1, false, 0, regs, false));
    assert(!PERCPU(carrier_irq_active) && PERCPU(carrier_eoi_count) == 1);
    assert(hv_handle_native_aic_carrier_cpuif(ICC_IAR1_EL1, true, 0, regs, false));
    assert(regs[0] == 0x3ff && PERCPU(carrier_iar_count) == 1);
    assert(hv_handle_native_aic_carrier_cpuif(ICC_BPR1_EL1, true, 0, regs, false));
    assert(regs[0] == 0);
    assert(!hv_handle_native_aic_carrier_cpuif(ICC_PMR_EL1, true, 0, regs, false));
    hv_native_aic_enter_cpu();
    assert(!hv_handle_native_aic_carrier_cpuif(ICC_IAR1_EL1, true, 0, regs, false));

    /* --- Scenario B: Installed Windows WITH AicHal on T6040 (M4 Pro, locked sysregs) --- */
    f = standalone_flags_for(T6040, 0x06);
    assert((f & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);
    reset_session(T6040, 0x06, f);
    windows_aic_phase = true;
    hv_native_aic_enter_cpu();
    assert(hv_t8152_gic_owned());

    /* Simulate early-boot pending SGI, auto-masked owned SPI 996, and locked-sysreg timer_held. */
    gicv3_cpuif_set_pending(&t8152_cpuif[0], 3);
    gicv3_cpuif_set_pending(&t8152_cpuif[0], 996);
    for (int i = 0; i < 2; i++) {{
        t8152_cpuif_aux[i].brought_up = true;
        t8152_cpuif_aux[i].stale_p = t8152_cpuif_aux[i].stale_v = true;
        t8152_cpuif_aux[i].stale_cval_p = t8152_cpuif_aux[i].stale_cval_v = 123;
    }}
    t8152_cpuif_aux[1].timer_held[0] = true;
    mock_cntp_ctl[1] = CNTx_CTL_IMASK;
    t8152_cpuif_aux[0].timer_held[1] = true;
    mock_cntv_ctl[0] = CNTx_CTL_IMASK;
    t8152_cpuif_aux[1].timer_held[1] = true;
    mock_cntv_ctl[1] = CNTx_CTL_IMASK;

    /* AicHal signals controller ready -> cleanly releases trap-all to native AIC! */
    assert(hv_native_aic_windows_controller_ready("HAL extension SMC") == true);
    assert(hv_native_aic_windows_ready());
    assert(!hv_windows_soft_gic_trapall_enabled());
    assert(!hv_t8152_gic() && !hv_t8152_gic_owned());
    assert(mock_ich_hcr[0] == 0);
    assert((mock_hcr[0] & (HCR_IMO | HCR_VI)) == 0 && (mock_hcr[0] & HCR_FMO) != 0);
    assert(!t8152_cpuif_aux[0].timer_held[1] && (mock_cntv_ctl[0] & CNTx_CTL_IMASK) == 0);
    for (int i = 0; i < MAX_CPUS; i++) {{
        assert(!t8152_cpuif[i].valid && !t8152_cpuif_aux[i].brought_up);
        assert(!t8152_cpuif_aux[i].stale_p && !t8152_cpuif_aux[i].stale_v);
    }}
    assert(t8152_cpuif_aux[1].timer_held[0] && t8152_cpuif_aux[1].timer_held[1]);
    assert((pcpu_mock[0].ipi_pending & (HV_GUEST_IPI_DELIVERABLE | HV_GUEST_IPI_QUEUED_CARRIER)) ==
           (HV_GUEST_IPI_DELIVERABLE | HV_GUEST_IPI_QUEUED_CARRIER));
    assert(mock_unmask_calls == 1 && mock_last_unmasked_phys == 2366u);
    assert(mock_retire_sgis_calls == 1 && mock_timer_reflect_enable_calls == 1);

    /* Subsequent GICD/GICR write cannot re-claim over native AicHal. */
    hv_t8152_gic_claim("stray write");
    assert(!hv_t8152_gic_owned());

    /* AP entering native AIC also clears its timer_held IMASK and drops ICH_HCR_EL2/IMO. */
    cur_cpu = 1;
    mock_ich_hcr[1] = HV_T8152_ICH_HCR_TRAPALL;
    mock_hcr[1] = HCR_IMO | HCR_FMO;
    hv_native_aic_enter_cpu();
    assert(!t8152_cpuif_aux[1].timer_held[1] && (mock_cntv_ctl[1] & CNTx_CTL_IMASK) == 0);
    assert(!t8152_cpuif_aux[1].timer_held[0] && (mock_cntp_ctl[1] & CNTx_CTL_IMASK) == 0);
    assert(mock_ich_hcr[1] == 0 && (mock_hcr[1] & HCR_IMO) == 0);

    /* --- Scenario C1: T8152 (soft_gic_trapall) STILL refuses native AIC handoff --- */
    f = standalone_flags_for(T8152, 0);
    assert((f & HV_WINDOWS_SOFT_GIC_TRAPALL) == 0);
    reset_session(T8152, 0, f);
    windows_aic_phase = true;
    hv_native_aic_enter_cpu();
    assert(hv_t8152_gic_owned());
    assert(hv_native_aic_windows_controller_ready("HAL extension SMC") == false);
    assert(!hv_native_aic_windows_ready());
    assert(hv_t8152_gic_owned());
    assert(mock_ich_hcr[0] == HV_T8152_ICH_HCR_TRAPALL && (mock_hcr[0] & HCR_IMO) != 0);

    /* --- Scenario C2: FEAT_NV2 armed on T6031 STILL refuses native AIC handoff --- */
    reset_session(T6031, 0x46, HV_WINDOWS_TSO | HV_WINDOWS_NESTED_EL2 | HV_WINDOWS_SOFT_GIC_TRAPALL);
    windows_aic_phase = true;
    hv_native_aic_enter_cpu();
    assert(hv_t8152_gic_owned());
    assert(hv_native_aic_windows_controller_ready("AIC2 CONFIG enable") == false);
    assert(!hv_native_aic_windows_ready());
    assert(hv_t8152_gic_owned() && hv_windows_soft_gic_trapall_enabled());

    /* --- Scenario D: T8132/T8142/T6050/T6051 standalone keep SOFT_GIC_TRAPALL clear --- */
    assert((standalone_flags_for(T8132, 0x2c) & HV_WINDOWS_SOFT_GIC_TRAPALL) == 0);
    assert((standalone_flags_for(T8142, 0x24) & HV_WINDOWS_SOFT_GIC_TRAPALL) == 0);
    assert((standalone_flags_for(T6050, 0x08) & HV_WINDOWS_SOFT_GIC_TRAPALL) == 0);
    assert((standalone_flags_for(T6051, 0) & HV_WINDOWS_SOFT_GIC_TRAPALL) == 0);
    assert((standalone_flags_for(0xdead, 0) & HV_WINDOWS_SOFT_GIC_TRAPALL) == 0);

    /* --- Scenario E: T8103/T6000/T6001/T6020/T6021/T6022/T8140 enable standalone trapall --- */
    assert((standalone_flags_for(T8103, 0x26) & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);
    assert((standalone_flags_for(T6000, 0x0a) & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);
    assert((standalone_flags_for(T6001, 0) & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);
    assert((standalone_flags_for(T6020, 0) & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);
    assert((standalone_flags_for(T6021, 0) & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);
    assert((standalone_flags_for(T6022, 0) & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);
    assert((standalone_flags_for(T8140, 0) & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);

    puts("PASS standalone_soft_gic_dual_mode");
    return 0;
}}
"""
    src = tmp_path / "standalone_soft_gic_host.c"
    exe = tmp_path / "standalone_soft_gic_host"
    src.write_text(harness)
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-I", str(stubs), "-I", str(WIN), str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS standalone_soft_gic_dual_mode" in out
