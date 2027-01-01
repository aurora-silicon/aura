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
    assert "void hv_t8152_gic_release_post_publish(void);" in (WIN / "hv.h").read_text()

    aic_c = no_comments((WIN / "hv_aic.c").read_text())
    assert "if (!hv_windows_soft_gic_trapall_enabled())" in aic_c
    ready = extract_c_fn(aic_c, "bool hv_native_aic_windows_controller_ready(const char *source)")
    assert "soft_gic_trapall" in ready
    assert "hv_windows_nested_el2_enabled()" in ready
    assert "hv_t8152_gic_release();" in ready
    assert "hv_t8152_gic_release_post_publish();" in ready
    assert ready.index("hv_t8152_gic_owned()") < ready.index("windows_aic_enabled, true")
    assert ready.index("hv_t8152_gic_release();") < ready.index("windows_aic_enabled, true")
    assert ready.index("windows_aic_enabled, true") < ready.index("hv_t8152_gic_release_post_publish();")
    assert ready.index("hv_timer_reflect_enable();") < ready.index("hv_t8152_gic_release_post_publish();")

    exc_c = no_comments((WIN / "hv_exc.c").read_text())
    exc_irq = extract_c_fn(exc_c, "void hv_exc_irq(struct exc_info *ctx)")
    assert "bool trapall_was_owned = hv_t8152_gic_owned();" in exc_irq
    assert "bool gic_cpuif_was_active = trapall_was_owned || hv_gic_cpuif_active();" in exc_irq
    assert exc_irq.index("bool trapall_was_owned = hv_t8152_gic_owned();") < exc_irq.index(
        "if (hv_native_aic_active() && !gic_cpuif_was_active)"
    )
    assert exc_irq.index("if (hv_native_aic_active() && !gic_cpuif_was_active)") < exc_irq.index("aic_ack()")
    assert "if ((!hv_native_aic_active() || gic_cpuif_was_active) && hv_timer_swirq_is_reserved(irq))" in exc_irq
    assert "if (trapall_was_owned || hv_t8152_gic_owned())" in exc_irq
    assert "!hv_t8152_gic_set_pending_checked(guest_irq)" in exc_irq
    assert "hv_t8152_gic_mask_and_record_hw_irq(irq);" in exc_irq
    tmr_init = extract_c_fn(exc_c, "void hv_timer_reflect_init(void)")
    assert "native_aic_ready_deferred_step35" in tmr_init
    assert "native_aic_iounit_entered" in tmr_init

    gic_c = no_comments((WIN / "hv_exc_gic.c").read_text())
    clear_fn = extract_c_fn(gic_c, "void hv_t8152_gic_clear_masked_hw_irq(u32 irq)")
    assert "__ATOMIC_ACQUIRE" in clear_fn and "__ATOMIC_RELAXED" not in clear_fn
    reset_fn = extract_c_fn(gic_c, "void hv_t8152_gic_reset_for_el1(void)")
    assert "HCR_IMO | HCR_VI | HCR_VF" in reset_fn
    claim_fn = extract_c_fn(gic_c, "void hv_t8152_gic_claim(const char *why)")
    assert "memset(t8152_gic_el1_reset_pending, 0, sizeof(t8152_gic_el1_reset_pending));" in claim_fn
    rel_fn = extract_c_fn(gic_c, "void hv_t8152_gic_release(void)")
    assert rel_fn.index("memset(t8152_cpuif, 0, sizeof(t8152_cpuif));") < rel_fn.index(
        "hv_windows_disable_soft_gic_trapall();"
    )
    assert rel_fn.index("memset(t8152_cpuif, 0, sizeof(t8152_cpuif));") < rel_fn.index(
        "__atomic_store_n(&t8152_gic_claimed, false, __ATOMIC_RELEASE);"
    )

    hv_h = (REPO / "src/hv/hv.h").read_text()
    assert "hv_pt_restore_hooked_hw_page" not in hv_h
    assert "int hv_pt_restore_hooked_hw_page(u64 ipa, hv_hook_t *expected_hook);" in (WIN / "hv.h").read_text()
    vm_c = no_comments((REPO / "src/hv/hv_vm.c").read_text())
    restore_fn = extract_c_fn(vm_c, "int hv_pt_restore_hooked_hw_page(u64 ipa, hv_hook_t *expected_hook)")
    assert "hv_pt_get_l3" not in restore_fn
    assert "hv_pt_restore_hooked_hw_page(page, handle_native_aic_transition)" in aic_c

    sysreg_c = no_comments((WIN / "hv_exc_sysreg.c").read_text())
    aura_call = extract_c_fn(sysreg_c, "bool hv_handle_aura_call(struct exc_info *ctx)")
    assert "NTASI_STEP_IOUNIT_ENTER" in aura_call
    assert "native_aic_iounit_entered" in aura_call
    assert "native_aic_ready_deferred_step35" in aura_call
    assert "S4 IoUnit resume" not in aura_call
    assert "hv_native_aic_complete_deferred_s4_handoff" in aic_c
    psci_c = no_comments((WIN / "hv_psci.c").read_text())
    psci_smc = extract_c_fn(psci_c, "bool hv_handle_psci_smc(struct exc_info *ctx)")
    assert 'hv_native_aic_complete_deferred_s4_handoff("S4 IoUnit resume");' in psci_smc
    assert psci_smc.index('hv_native_aic_complete_deferred_s4_handoff("S4 IoUnit resume");') < psci_smc.index(
        "hv_psci_turn_on_cpu(a1, a2, a3);"
    )
    assert "native_aic_iounit_entered" in aic_c
    assert "native_aic_ready_deferred_step35" in aic_c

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
    fn_drain_reset = extract_c_fn(gic_c, "void hv_t8152_gic_drain_el1_reset(void)")
    fn_record_masked = extract_c_fn(gic_c, "void hv_t8152_gic_record_masked_hw_irq(u32 irq)")
    fn_clear_masked = extract_c_fn(gic_c, "void hv_t8152_gic_clear_masked_hw_irq(u32 irq)")
    fn_take_masked = extract_c_fn(gic_c, "static bool hv_t8152_gic_take_masked_hw_irq(u32 irq)")
    fn_mask_and_record = extract_c_fn(gic_c, "void hv_t8152_gic_mask_and_record_hw_irq(u32 irq)")
    fn_claim = extract_c_fn(gic_c, "void hv_t8152_gic_claim(const char *why)")
    fn_release = extract_c_fn(gic_c, "void hv_t8152_gic_release(void)")
    fn_release_post = extract_c_fn(gic_c, "void hv_t8152_gic_release_post_publish(void)")
    fn_enter_cpu_gic = extract_c_fn(gic_c, "bool hv_t8152_gic_enter_cpu(bool os_phase)")
    fn_set_pending_checked = extract_c_fn(gic_c, "bool hv_t8152_gic_set_pending_checked(u32 intid)")
    fn_carrier = extract_c_fn(gic_c, "bool hv_handle_native_aic_carrier_cpuif(")

    fn_apply_hcr = extract_c_fn(aic_c, "void hv_native_aic_apply_hcr_route(enum hv_native_aic_hcr_route route)")
    fn_enter_cpu_aic = extract_c_fn(aic_c, "void hv_native_aic_enter_cpu(void)")
    fn_observe_mask_set = extract_c_fn(aic_c, "static void hv_native_aic_observe_mask_set(u64 addr, u32 mask)")
    fn_unhook_mask_set = extract_c_fn(aic_c, "static void hv_native_aic_unhook_mask_set(void)")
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
static bool t8152_gic_el1_reset_pending[MAX_CPUS];
#define HV_T8152_MASKED_HW_IRQ_MAX   4096u
#define HV_T8152_MASKED_HW_IRQ_WORDS (HV_T8152_MASKED_HW_IRQ_MAX / 32u)
static u32 t8152_masked_hw_irqs[HV_T8152_MASKED_HW_IRQ_WORDS];
static bool t8152_masked_hw_irqs_drained;
static bool hv_started_cpus[MAX_CPUS];
static u32 mock_kicked_mask;
static bool mock_kick_saw_windows_ready;
static bool mock_unmask_saw_windows_ready;

struct aic_regs {{
    u64 event;
    u64 mask_set;
}};
struct aic {{
    u64 base;
    u32 nr_die;
    u32 max_irq;
    u32 intmaskset_stride;
    struct aic_regs regs;
}};
static struct aic mock_aic_inst;
static struct aic *aic = &mock_aic_inst;

#define HV_T8152_ICH_HCR_TRAPALL 0x1c01
#define HV_T8152_ICH_VMCR_VENG1  BIT(1)

static bool native_aic_active;
static bool windows_aic_phase;
static bool windows_aic_enabled;
static bool windows_ready_claimed;
static bool mask_set_hooks_installed;

static u32 mock_mask_calls;
static u32 mock_unmask_calls;
static u32 mock_last_unmasked_phys;
static u32 mock_unmasked_irqs[16];
static u32 mock_unmasked_count;
static bool mock_mask_saw_bit_already_set;
static u32 mock_retire_sgis_calls;
static u32 mock_timer_reflect_enable_calls;
struct exc_info;
typedef bool (hv_hook_t)(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);

static u64 mock_restored_pages[16];
static u32 mock_restored_page_count;
static hv_hook_t *mock_restored_hooks[16];
static bool mock_drop_owned_on_raise;
static u32 mock_sync_vi_calls;
static bool mock_spi_enabled_override;
static bool mock_spi_enabled_val;

static void hv_kick_cpu(int cpu)
{{
    if (!__atomic_load_n(&windows_aic_enabled, __ATOMIC_ACQUIRE) ||
        mock_timer_reflect_enable_calls == 0)
        mock_kick_saw_windows_ready = false;
    mock_kicked_mask |= (1u << cpu);
}}

static int hv_pt_restore_hooked_hw_page(u64 ipa, hv_hook_t *expected_hook)
{{
    assert(mock_restored_page_count < ARRAY_SIZE(mock_restored_pages));
    mock_restored_pages[mock_restored_page_count] = ipa & ~0x3fffULL;
    mock_restored_hooks[mock_restored_page_count] = expected_hook;
    mock_restored_page_count++;
    return 0;
}}

static bool handle_native_aic_transition(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                         int width)
{{
    (void)ctx;
    (void)addr;
    (void)val;
    (void)write;
    (void)width;
    return true;
}}

static u32 hv_vgic3_num_lrs(void) {{ return 4; }}
static void hv_vgic3_write_lr(u32 lr, u64 v) {{ (void)lr; (void)v; }}
static u16 hv_vgic3_num_cpus(void) {{ return MAX_CPUS; }}
static int hv_vgic3_cpu_for_frame(u16 frame) {{ return (int)frame; }}
static bool hv_aic_alias_is_owned(u32 published) {{ return published == 996u; }}
static u32 hv_aic_alias_to_physical(u32 published) {{ return published == 996u ? 2366u : published; }}
static bool hv_vgic3_spi_enabled(u32 intid)
{{
    if (mock_spi_enabled_override)
        return mock_spi_enabled_val;
    return intid == 996u;
}}
static u64 hv_vgic3_spi_route(u32 intid) {{ (void)intid; return 0; }}
static int hv_gic_spi_target_for_route(u64 route, u64 self) {{ (void)route; return (int)self; }}
static void hv_gic_cpuif_sync_vi(void) {{ mock_sync_vi_calls++; }}
static void hv_t8152_gic_raise(u64 cpu, u32 intid)
{{
    gicv3_cpuif_set_pending(&t8152_cpuif[cpu], intid);
    if (mock_drop_owned_on_raise) {{
        mock_drop_owned_on_raise = false;
        __atomic_store_n(&t8152_gic_owned, false, __ATOMIC_SEQ_CST);
    }}
}}
static void aic_set_mask(int irq, bool mask)
{{
    if (mask) {{
        mock_mask_calls++;
        if ((u32)irq < HV_T8152_MASKED_HW_IRQ_MAX &&
            (t8152_masked_hw_irqs[(u32)irq / 32u] & BIT((u32)irq % 32u)))
            mock_mask_saw_bit_already_set = true;
    }} else {{
        if (!__atomic_load_n(&windows_aic_enabled, __ATOMIC_ACQUIRE) ||
            mock_timer_reflect_enable_calls == 0)
            mock_unmask_saw_windows_ready = false;
        mock_unmask_calls++;
        mock_last_unmasked_phys = (u32)irq;
        if (mock_unmasked_count < ARRAY_SIZE(mock_unmasked_irqs))
            mock_unmasked_irqs[mock_unmasked_count++] = (u32)irq;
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
{fn_drain_reset}
{fn_record_masked}
{fn_clear_masked}
{fn_take_masked}
{fn_mask_and_record}
{fn_claim}
{fn_release}
{fn_release_post}
{fn_enter_cpu_gic}
{fn_set_pending_checked}
{fn_apply_hcr}
{fn_enter_cpu_aic}
{fn_observe_mask_set}
{fn_unhook_mask_set}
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
    memset(t8152_gic_el1_reset_pending, 0, sizeof(t8152_gic_el1_reset_pending));
    memset(t8152_masked_hw_irqs, 0, sizeof(t8152_masked_hw_irqs));
    t8152_masked_hw_irqs_drained = false;
    memset(hv_started_cpus, 0, sizeof(hv_started_cpus));
    hv_started_cpus[0] = true;
    mock_kicked_mask = 0;
    mock_kick_saw_windows_ready = true;
    mock_unmask_saw_windows_ready = true;
    memset(&mock_aic_inst, 0, sizeof(mock_aic_inst));
    mock_aic_inst.base = 0x23b100000ULL;
    mock_aic_inst.nr_die = 1;
    mock_aic_inst.max_irq = 2048;
    mock_aic_inst.intmaskset_stride = 0x4000;
    mock_aic_inst.regs.event = 0xc000;
    mock_aic_inst.regs.mask_set = 0x12100;
    aic = &mock_aic_inst;
    native_aic_active = true;
    windows_aic_phase = false;
    windows_aic_enabled = false;
    windows_ready_claimed = false;
    mask_set_hooks_installed = false;
    mock_mask_calls = 0;
    mock_unmask_calls = 0;
    mock_last_unmasked_phys = 0;
    memset(mock_unmasked_irqs, 0, sizeof(mock_unmasked_irqs));
    mock_unmasked_count = 0;
    mock_mask_saw_bit_already_set = false;
    mock_retire_sgis_calls = 0;
    mock_timer_reflect_enable_calls = 0;
    memset(mock_restored_pages, 0, sizeof(mock_restored_pages));
    memset(mock_restored_hooks, 0, sizeof(mock_restored_hooks));
    mock_restored_page_count = 0;
    mock_drop_owned_on_raise = false;
    mock_sync_vi_calls = 0;
    mock_spi_enabled_override = false;
    mock_spi_enabled_val = false;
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

    /* Simulate early-boot pending SGI, auto-masked owned SPI 996, physical AIC
     * IRQs masked while !vgic3_spi_enabled (1420 left untouched for S4 resume;
     * 1421 explicitly masked by guest AIC MASK_SET as in cold-boot
     * InitializeIoUnit), and locked-sysreg timer_held on both an online AP
     * (CPU 1) and an offline AP (CPU 2). */
    mask_set_hooks_installed = true;
    hv_started_cpus[1] = true;
    hv_started_cpus[2] = false;
    mock_ich_hcr[1] = HV_T8152_ICH_HCR_TRAPALL;
    mock_hcr[1] = HCR_IMO | HCR_VI | HCR_FMO;
    mock_ich_hcr[2] = HV_T8152_ICH_HCR_TRAPALL;
    mock_hcr[2] = HCR_IMO | HCR_VI | HCR_FMO;
    gicv3_cpuif_set_pending(&t8152_cpuif[0], 3);
    gicv3_cpuif_set_pending(&t8152_cpuif[0], 996);
    hv_t8152_gic_mask_and_record_hw_irq(1420u);
    hv_t8152_gic_mask_and_record_hw_irq(1421u);
    assert(mock_mask_calls == 2 && !mock_mask_saw_bit_already_set);
    /* Guest explicitly masks line 1421 via AIC MASK_SET -> cleared from auto-unmask set. */
    hv_native_aic_observe_mask_set(mock_aic_inst.base + mock_aic_inst.regs.mask_set +
                                   (1421u / 32u) * 4u,
                                   (u32)BIT(1421u % 32u));
    for (int i = 0; i < 3; i++) {{
        t8152_cpuif_aux[i].brought_up = true;
        t8152_cpuif_aux[i].stale_p = t8152_cpuif_aux[i].stale_v = true;
        t8152_cpuif_aux[i].stale_cval_p = t8152_cpuif_aux[i].stale_cval_v = 123;
    }}
    t8152_cpuif_aux[0].timer_held[1] = true;
    mock_cntv_ctl[0] = CNTx_CTL_IMASK;
    for (int i = 1; i <= 2; i++) {{
        t8152_cpuif_aux[i].timer_held[0] = true;
        mock_cntp_ctl[i] = CNTx_CTL_IMASK;
        t8152_cpuif_aux[i].timer_held[1] = true;
        mock_cntv_ctl[i] = CNTx_CTL_IMASK;
    }}

    /* Blocker 3 check: calling hv_t8152_gic_reset_for_el1() while t8152_gic_owned
     * is still true MUST NOT drop t8152_gic_el1_reset_pending[cpu] or ICH_HCR_EL2. */
    cur_cpu = 1;
    t8152_gic_el1_reset_pending[1] = true;
    hv_t8152_gic_reset_for_el1();
    assert(t8152_gic_el1_reset_pending[1] == true);
    assert(mock_ich_hcr[1] == HV_T8152_ICH_HCR_TRAPALL);
    t8152_cpuif_aux[1].timer_held[0] = true;
    mock_cntp_ctl[1] = CNTx_CTL_IMASK;
    t8152_cpuif_aux[1].timer_held[1] = true;
    mock_cntv_ctl[1] = CNTx_CTL_IMASK;
    t8152_gic_el1_reset_pending[1] = false;
    cur_cpu = 0;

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
    assert(t8152_cpuif_aux[2].timer_held[0] && t8152_cpuif_aux[2].timer_held[1]);
    assert((pcpu_mock[0].ipi_pending & (HV_GUEST_IPI_DELIVERABLE | HV_GUEST_IPI_QUEUED_CARRIER)) ==
           (HV_GUEST_IPI_DELIVERABLE | HV_GUEST_IPI_QUEUED_CARRIER));
    /* Blocker 1 ordering check: EVERY AP kick and EVERY physical IRQ unmask
     * occurred strictly AFTER windows_aic_enabled == true and hv_timer_reflect_enable(). */
    assert(mock_kick_saw_windows_ready);
    assert(mock_unmask_saw_windows_ready);
    /* Line 1420 (untouched) and aliased SPI 996->2366 unmasked; line 1421 (MASK_SET) stays masked. */
    assert(mock_unmask_calls == 2 && mock_unmasked_count == 2);
    assert((mock_unmasked_irqs[0] == 1420u && mock_unmasked_irqs[1] == 2366u) ||
           (mock_unmasked_irqs[0] == 2366u && mock_unmasked_irqs[1] == 1420u));
    assert(mock_retire_sgis_calls == 1 && mock_timer_reflect_enable_calls == 1);
    /* Online AP (CPU 1) was kicked; offline AP (CPU 2) was NOT kicked. */
    assert(t8152_gic_el1_reset_pending[1] && (mock_kicked_mask & (1u << 1)) != 0);
    assert(t8152_gic_el1_reset_pending[2] && (mock_kicked_mask & (1u << 2)) == 0);
    /* Disjoint MASK_SET 16 KiB page (0x23b110000) was restored back to direct HW
     * with handle_native_aic_transition verified as expected_hook. */
    assert(!mask_set_hooks_installed && mock_restored_page_count == 1 &&
           mock_restored_pages[0] == 0x23b110000ULL &&
           mock_restored_hooks[0] == handle_native_aic_transition);

    /* Subsequent GICD/GICR write cannot re-claim over native AicHal. */
    hv_t8152_gic_claim("stray write");
    assert(!hv_t8152_gic_owned());

    /* Online AP (CPU 1) taking its release kick drains ICH_HCR_EL2/IMO/VI/timer_held immediately. */
    cur_cpu = 1;
    hv_t8152_gic_drain_el1_reset();
    assert(!t8152_gic_el1_reset_pending[1]);
    assert(!t8152_cpuif_aux[1].timer_held[1] && (mock_cntv_ctl[1] & CNTx_CTL_IMASK) == 0);
    assert(!t8152_cpuif_aux[1].timer_held[0] && (mock_cntp_ctl[1] & CNTx_CTL_IMASK) == 0);
    assert(mock_ich_hcr[1] == 0 && (mock_hcr[1] & (HCR_IMO | HCR_VI | HCR_VF)) == 0);

    /* Offline AP (CPU 2) entering later via hv_native_aic_enter_cpu() clears its own IMASK/EL1 state. */
    cur_cpu = 2;
    hv_native_aic_enter_cpu();
    assert(!t8152_gic_el1_reset_pending[2]);
    assert(!t8152_cpuif_aux[2].timer_held[1] && (mock_cntv_ctl[2] & CNTx_CTL_IMASK) == 0);
    assert(!t8152_cpuif_aux[2].timer_held[0] && (mock_cntp_ctl[2] & CNTx_CTL_IMASK) == 0);
    assert(mock_ich_hcr[2] == 0 && (mock_hcr[2] & (HCR_IMO | HCR_VI | HCR_VF)) == 0);

    /* Defense-in-depth nit: hv_t8152_gic_claim() clears stale el1_reset_pending bits. */
    reset_session(T6040, 0x06, f);
    t8152_gic_el1_reset_pending[1] = true;
    t8152_gic_el1_reset_pending[2] = true;
    windows_aic_phase = true;
    hv_t8152_gic_claim("fresh boot");
    assert(!t8152_gic_el1_reset_pending[1] && !t8152_gic_el1_reset_pending[2]);
    hv_t8152_gic_release();
    windows_aic_enabled = true;
    hv_timer_reflect_enable();
    hv_t8152_gic_release_post_publish();

    /* Blocker 1A/1B SMP handoff race in hv_exc_irq() + hv_t8152_gic_set_pending_checked():
     * Case 1: trapall_was_owned == true before aic_ack(), release flips owned=false
     * before hv_exc_irq() checks !owned || !spi_enabled || !set_pending_checked ->
     * hv_t8152_gic_mask_and_record_hw_irq() records/unmasks the already-acked line
     * even when hv_vgic3_spi_enabled(guest_irq) is true. */
    reset_session(T6030, 0x04, standalone_flags_for(T6030, 0x04));
    windows_aic_phase = true;
    hv_native_aic_enter_cpu();
    assert(hv_t8152_gic_owned());
    cur_cpu = 1;
    bool trapall_was_owned = hv_t8152_gic_owned();
    assert(trapall_was_owned);
    /* Concurrent BSP release drains while AP 1 already ran aic_ack() for IRQ 2366 (guest 996). */
    cur_cpu = 0;
    assert(hv_native_aic_windows_controller_ready("HAL extension SMC"));
    cur_cpu = 1;
    assert(trapall_was_owned && !hv_t8152_gic_owned());
    assert(hv_vgic3_spi_enabled(996u));
    if (trapall_was_owned || hv_t8152_gic_owned()) {{
        if (!hv_t8152_gic_owned() || !hv_vgic3_spi_enabled(996u) ||
            !hv_t8152_gic_set_pending_checked(996u)) {{
            hv_t8152_gic_mask_and_record_hw_irq(2366u);
        }}
    }}
    assert(mock_unmask_calls == 1 && mock_last_unmasked_phys == 2366u);

    /* Case 2: hv_t8152_gic_owned() flips false MID-CALL inside
     * hv_t8152_gic_set_pending_checked(996u) right after hv_t8152_gic_raise()
     * (before post-fence check). Must clear pending, return false, and let
     * hv_exc_irq() record+unmask the line via hv_t8152_gic_mask_and_record_hw_irq(). */
    reset_session(T6030, 0x04, standalone_flags_for(T6030, 0x04));
    windows_aic_phase = true;
    hv_native_aic_enter_cpu();
    cur_cpu = 1;
    mock_drop_owned_on_raise = true;
    assert(hv_t8152_gic_owned() && hv_vgic3_spi_enabled(996u));
    assert(hv_t8152_gic_set_pending_checked(996u) == false);
    assert(!gicv3_cpuif_is_pending(&t8152_cpuif[1], 996u));
    hv_t8152_gic_mask_and_record_hw_irq(2366u);
    assert((t8152_masked_hw_irqs[2366u / 32u] & BIT(2366u % 32u)) != 0);
    /* Post-publish drains and unmasks 2366 cleanly once windows_aic_enabled == true. */
    cur_cpu = 0;
    windows_aic_enabled = true;
    hv_timer_reflect_enable();
    hv_t8152_gic_release_post_publish();
    assert(mock_unmask_calls == 1 && mock_last_unmasked_phys == 2366u);

    /* Case 3: intid < 32 tail of hv_t8152_gic_set_pending_checked() also clears
     * pending and returns false if owned flips mid-call. */
    reset_session(T6030, 0x04, standalone_flags_for(T6030, 0x04));
    windows_aic_phase = true;
    hv_native_aic_enter_cpu();
    cur_cpu = 0;
    mock_drop_owned_on_raise = true;
    assert(hv_t8152_gic_set_pending_checked(27u) == false);
    assert(!gicv3_cpuif_is_pending(&t8152_cpuif[0], 27u));

    /* Blocker 2A race check: AP finishing hv_t8152_gic_mask_and_record_hw_irq()
     * AFTER post_publish drained immediately sees !owned && drained, claims its
     * bit back, and unmasks the line so it cannot stay permanently masked. */
    reset_session(T6040, 0x06, standalone_flags_for(T6040, 0x06));
    windows_aic_phase = true;
    hv_native_aic_enter_cpu();
    assert(hv_native_aic_windows_controller_ready("HAL extension SMC"));
    cur_cpu = 1;
    u32 before_unmask = mock_unmask_calls;
    hv_t8152_gic_mask_and_record_hw_irq(1500u);
    assert(mock_unmask_calls == before_unmask + 1 && mock_last_unmasked_phys == 1500u);
    assert((t8152_masked_hw_irqs[1500u / 32u] & BIT(1500u % 32u)) == 0);

    /* Blocker 2A mid-window race check (between release() and post_publish()):
     * AP must NOT unmask before windows_aic_enabled == true; post_publish()
     * unmasks the recorded line once windows_aic_enabled == true. */
    reset_session(T6040, 0x06, f);
    windows_aic_phase = true;
    hv_native_aic_enter_cpu();
    assert(hv_t8152_gic_owned());
    hv_t8152_gic_release();
    assert(!hv_t8152_gic_owned() && !windows_aic_enabled && !t8152_masked_hw_irqs_drained);
    cur_cpu = 1;
    hv_t8152_gic_mask_and_record_hw_irq(1501u);
    assert(mock_unmask_calls == 0);
    assert((t8152_masked_hw_irqs[1501u / 32u] & BIT(1501u % 32u)) != 0);
    cur_cpu = 0;
    windows_aic_enabled = true;
    hv_timer_reflect_enable();
    hv_t8152_gic_release_post_publish();
    assert(mock_unmask_saw_windows_ready);
    assert(mock_unmask_calls == 1 && mock_last_unmasked_phys == 1501u);
    assert((t8152_masked_hw_irqs[1501u / 32u] & BIT(1501u % 32u)) == 0);

    /* Blocker 2B multi-die MASK_SET + overlapping CONFIG/EVENT page safety check:
     * Small AIC2 (max_irq=1024, mask_set=0x3100 shares 16 KiB page 0x0 with CONFIG)
     * must NOT restore page 0x0, while die 1 (0x3100 + 0x4000 = 0x7100) IS restored. */
    reset_session(T6020, 0, standalone_flags_for(T6020, 0));
    mock_aic_inst.base = 0x23b100000ULL;
    mock_aic_inst.nr_die = 2;
    mock_aic_inst.max_irq = 1024;
    mock_aic_inst.intmaskset_stride = 0x4000;
    mock_aic_inst.regs.event = 0xc000;
    mock_aic_inst.regs.mask_set = 0x3100;
    mask_set_hooks_installed = true;
    hv_t8152_gic_record_masked_hw_irq(1024u + 65u); /* die 1, local 65 */
    hv_t8152_gic_record_masked_hw_irq(1024u + 66u); /* die 1, local 66 */
    hv_native_aic_observe_mask_set(mock_aic_inst.base + 0x3100 + 0x4000 + (65u / 32u) * 4u,
                                   (u32)BIT(65u % 32u));
    assert((t8152_masked_hw_irqs[(1024u + 65u) / 32u] & BIT((1024u + 65u) % 32u)) == 0);
    assert((t8152_masked_hw_irqs[(1024u + 66u) / 32u] & BIT((1024u + 66u) % 32u)) != 0);
    hv_native_aic_unhook_mask_set();
    assert(!mask_set_hooks_installed);
    assert(mock_restored_page_count == 1 && mock_restored_pages[0] == 0x23b104000ULL &&
           mock_restored_hooks[0] == handle_native_aic_transition);

    /* S4 resume handoff initiated from AP 1 after BSP (CPU 0) entered IoUnit
     * (step 23) and started AP 1: AP 1 releases trap-all, kicks online BSP
     * CPU 0 strictly after windows_aic_enabled == true, and BSP drains its own
     * ICH_HCR_EL2 / HCR_IMO / timer_held IMASK cleanly. */
    reset_session(T6030, 0x04, standalone_flags_for(T6030, 0x04));
    windows_aic_phase = true;
    cur_cpu = 0;
    hv_native_aic_enter_cpu();
    assert(hv_t8152_gic_owned());
    t8152_cpuif_aux[0].timer_held[1] = true;
    mock_cntv_ctl[0] = CNTx_CTL_IMASK;
    hv_started_cpus[1] = true;
    cur_cpu = 1;
    hv_native_aic_enter_cpu();
    assert(mock_ich_hcr[1] == HV_T8152_ICH_HCR_TRAPALL);
    assert(hv_native_aic_windows_controller_ready("HAL extension SMC") == true);
    assert(mock_kick_saw_windows_ready);
    assert(t8152_gic_el1_reset_pending[0] && (mock_kicked_mask & (1u << 0)) != 0);
    assert(mock_ich_hcr[1] == 0 && (mock_hcr[1] & HCR_IMO) == 0);
    cur_cpu = 0;
    hv_t8152_gic_drain_el1_reset();
    assert(!t8152_gic_el1_reset_pending[0]);
    assert(!t8152_cpuif_aux[0].timer_held[1] && (mock_cntv_ctl[0] & CNTx_CTL_IMASK) == 0);
    assert(mock_ich_hcr[0] == 0 && (mock_hcr[0] & HCR_IMO) == 0);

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


# ---- 3. Compiled C unit test for hv_pt_restore_hooked_hw_page() -------------------------------

def test_pt_restore_hooked_hw_page_compiled(tmp_path):
    vm_c = (REPO / "src/hv/hv_vm.c").read_text()
    fn_restore = extract_c_fn(vm_c, "int hv_pt_restore_hooked_hw_page(u64 ipa, hv_hook_t *expected_hook)")

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define BIT(x) (1ULL << (x))
#define MASK(x) (BIT(x) - 1ULL)
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1ULL) & (~0ULL >> (63 - (h))))
#define FIELD_PREP(mask, val) (((u64)(val) << __builtin_ctzll(mask)) & (mask))
#define FIELD_GET(mask, reg)  (((u64)(reg) & (mask)) >> __builtin_ctzll(mask))

#define PTE_ACCESS            BIT(10)
#define PTE_SH_NS             (0b11ULL << 8)
#define PTE_S2AP_RW           (0b11ULL << 6)
#define PTE_MEMATTR_UNCHANGED (0b1111ULL << 2)
#define PTE_ATTRIBUTES        (PTE_ACCESS | PTE_SH_NS | PTE_S2AP_RW | PTE_MEMATTR_UNCHANGED)

#define PTE_VALID BIT(0)
#define PTE_TYPE  BIT(1)
#define PTE_BLOCK 0
#define PTE_TABLE 1
#define PTE_PAGE  1

#define VADDR_L4_INDEX_BITS 12
#define VADDR_L3_INDEX_BITS 11
#define VADDR_L2_INDEX_BITS 11
#define VADDR_L1_INDEX_BITS 8

#define VADDR_L4_OFFSET_BITS 2
#define VADDR_L3_OFFSET_BITS 14
#define VADDR_L2_OFFSET_BITS 25
#define VADDR_L1_OFFSET_BITS 36

#define PTE_TARGET_MASK     GENMASK(49, VADDR_L3_OFFSET_BITS)
#define PTE_TARGET_MASK_L4  GENMASK(49, VADDR_L4_OFFSET_BITS)

#define ENTRIES_PER_L1_TABLE BIT(VADDR_L1_INDEX_BITS)
#define ENTRIES_PER_L2_TABLE BIT(VADDR_L2_INDEX_BITS)
#define ENTRIES_PER_L3_TABLE BIT(VADDR_L3_INDEX_BITS)
#define ENTRIES_PER_L4_TABLE BIT(VADDR_L4_INDEX_BITS)

#define SPTE_TRACE_READ    BIT(63)
#define SPTE_TRACE_WRITE   BIT(62)
#define SPTE_TRACE_UNBUF   BIT(61)
#define SPTE_TYPE          GENMASK(52, 50)
#define SPTE_MAP           0
#define SPTE_HOOK          1
#define SPTE_PROXY_HOOK_R  2

#define IS_HW(pte) ((pte) && ((pte) & PTE_VALID))
#define IS_SW(pte) ((pte) && !((pte) & PTE_VALID))
#define L1_IS_TABLE(pte) ((pte) && FIELD_GET(PTE_TYPE, pte) == PTE_TABLE)
#define L2_IS_TABLE(pte) ((pte) && FIELD_GET(PTE_TYPE, pte) == PTE_TABLE)
#define L3_IS_TABLE(pte) (IS_SW(pte) && FIELD_GET(PTE_TYPE, pte) == PTE_TABLE)

struct exc_info;
typedef bool (hv_hook_t)(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);

static u64 vaddr_bits = 40;
static u64 *hv_Ltop;
static u32 mock_tlbi_count;
static void sysop(const char *op)
{{
    if (strcmp(op, "tlbi vmalls12e1is") == 0)
        mock_tlbi_count++;
}}

static bool hook_expected(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{{
    (void)ctx; (void)addr; (void)val; (void)write; (void)width;
    return true;
}}

static bool hook_other(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{{
    (void)ctx; (void)addr; (void)val; (void)write; (void)width;
    return false;
}}

{fn_restore}

static void *alloc_pt(size_t entries)
{{
    void *p = NULL;
    assert(posix_memalign(&p, 0x4000, entries * sizeof(u64)) == 0);
    memset(p, 0, entries * sizeof(u64));
    return p;
}}

static void fill_valid_l4(u64 *l4, u64 ipa, hv_hook_t *hook)
{{
    for (u64 i = 0; i < ENTRIES_PER_L4_TABLE; i++) {{
        if (i >= 64 && i < 128) {{
            l4[i] = ((u64)hook & PTE_TARGET_MASK_L4) |
                    FIELD_PREP(SPTE_TYPE, SPTE_HOOK) |
                    FIELD_PREP(PTE_TYPE, PTE_PAGE);
        }} else {{
            l4[i] = (ipa + (i << VADDR_L4_OFFSET_BITS)) |
                    FIELD_PREP(SPTE_TYPE, SPTE_MAP) |
                    FIELD_PREP(PTE_TYPE, PTE_PAGE);
        }}
    }}
}}

int main(void)
{{
    u64 *l1 = alloc_pt(ENTRIES_PER_L1_TABLE);
    u64 *l2 = alloc_pt(ENTRIES_PER_L2_TABLE);
    u64 *l3 = alloc_pt(ENTRIES_PER_L3_TABLE);
    u64 *l4 = alloc_pt(ENTRIES_PER_L4_TABLE);
    hv_Ltop = l1;

    const u64 ipa = 0x23b110000ULL;
    u64 i1 = ipa >> VADDR_L1_OFFSET_BITS;
    u64 i2 = (ipa >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS);
    u64 i3 = (ipa >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);

    /* Reject out-of-range IPA and NULL expected_hook. */
    assert(hv_pt_restore_hooked_hw_page(BIT(vaddr_bits), hook_expected) == -1);
    assert(hv_pt_restore_hooked_hw_page(ipa, NULL) == -1);

    /* Read-only walk: unmapped L1 returns 0 without allocating/mutating L1. */
    assert(hv_pt_restore_hooked_hw_page(ipa, hook_expected) == 0);
    assert(l1[i1] == 0 && mock_tlbi_count == 0);

    /* Read-only walk: L2 block (not table) returns 0 without mutating L2. */
    l1[i1] = (u64)l2 | FIELD_PREP(PTE_TYPE, PTE_TABLE) | PTE_VALID;
    u64 l2_block = (ipa & ~MASK(VADDR_L2_OFFSET_BITS)) | PTE_ATTRIBUTES |
                   FIELD_PREP(PTE_TYPE, PTE_BLOCK) | PTE_VALID;
    l2[i2] = l2_block;
    assert(hv_pt_restore_hooked_hw_page(ipa, hook_expected) == 0);
    assert(l2[i2] == l2_block && mock_tlbi_count == 0);

    /* Read-only walk: L3 already HW leaf returns 0 without touching l3[i3]. */
    l2[i2] = (u64)l3 | FIELD_PREP(PTE_TYPE, PTE_TABLE) | PTE_VALID;
    u64 hw_leaf = ipa | PTE_ATTRIBUTES | FIELD_PREP(PTE_TYPE, PTE_PAGE) | PTE_VALID;
    l3[i3] = hw_leaf;
    assert(hv_pt_restore_hooked_hw_page(ipa, hook_expected) == 0);
    assert(l3[i3] == hw_leaf && mock_tlbi_count == 0);

    /* Wire L4 table into L3[i3]. */
    u64 l3_table = (u64)l4 | FIELD_PREP(PTE_TYPE, PTE_TABLE);
    l3[i3] = l3_table;

    /* Reject unrelated hook in L4. */
    fill_valid_l4(l4, ipa, hook_expected);
    l4[70] = ((u64)hook_other & PTE_TARGET_MASK_L4) |
             FIELD_PREP(SPTE_TYPE, SPTE_HOOK) | FIELD_PREP(PTE_TYPE, PTE_PAGE);
    assert(hv_pt_restore_hooked_hw_page(ipa, hook_expected) == -1);
    assert(l3[i3] == l3_table && mock_tlbi_count == 0);

    /* Reject non-identity SPTE_MAP target in L4. */
    fill_valid_l4(l4, ipa, hook_expected);
    l4[5] = (ipa + 0x4000ULL + (5ULL << VADDR_L4_OFFSET_BITS)) |
            FIELD_PREP(SPTE_TYPE, SPTE_MAP) | FIELD_PREP(PTE_TYPE, PTE_PAGE);
    assert(hv_pt_restore_hooked_hw_page(ipa, hook_expected) == -1);
    assert(l3[i3] == l3_table);

    /* Reject trace flags in L4. */
    fill_valid_l4(l4, ipa, hook_expected);
    l4[10] |= SPTE_TRACE_WRITE;
    assert(hv_pt_restore_hooked_hw_page(ipa, hook_expected) == -1);
    assert(l3[i3] == l3_table);

    /* Reject zero / unmapped slot in L4. */
    fill_valid_l4(l4, ipa, hook_expected);
    l4[0] = 0;
    assert(hv_pt_restore_hooked_hw_page(ipa, hook_expected) == -1);
    assert(l3[i3] == l3_table);

    /* Reject proxy hook SPTE type in L4. */
    fill_valid_l4(l4, ipa, hook_expected);
    l4[80] = ((u64)hook_expected & PTE_TARGET_MASK_L4) |
             FIELD_PREP(SPTE_TYPE, SPTE_PROXY_HOOK_R) | FIELD_PREP(PTE_TYPE, PTE_PAGE);
    assert(hv_pt_restore_hooked_hw_page(ipa, hook_expected) == -1);
    assert(l3[i3] == l3_table);

    /* Reject non-PTE_PAGE entry in L4. */
    fill_valid_l4(l4, ipa, hook_expected);
    l4[12] &= ~PTE_TYPE;
    assert(hv_pt_restore_hooked_hw_page(ipa, hook_expected) == -1);
    assert(l3[i3] == l3_table);

    /* Valid L4 (only identity SPTE_MAP + expected_hook SPTE_HOOK) restores HW leaf! */
    fill_valid_l4(l4, ipa, hook_expected);
    assert(hv_pt_restore_hooked_hw_page(ipa + 0x104ULL, hook_expected) == 0);
    assert(l3[i3] == hw_leaf && mock_tlbi_count == 1);

    /* 3-level (vaddr_bits == 36, M1/T8103): hv_Ltop is L2 directly (no L1 walk). */
    vaddr_bits = 36;
    hv_Ltop = l2;
    mock_tlbi_count = 0;
    const u64 ipa36 = 0x023b110000ULL; /* < 64 GiB (BIT(36)) */
    u64 i2_36 = (ipa36 >> VADDR_L2_OFFSET_BITS) & MASK(VADDR_L2_INDEX_BITS);
    u64 i3_36 = (ipa36 >> VADDR_L3_OFFSET_BITS) & MASK(VADDR_L3_INDEX_BITS);
    memset(l2, 0, ENTRIES_PER_L2_TABLE * sizeof(u64));
    memset(l3, 0, ENTRIES_PER_L3_TABLE * sizeof(u64));
    assert(hv_pt_restore_hooked_hw_page(BIT(36), hook_expected) == -1);
    assert(hv_pt_restore_hooked_hw_page(ipa36, hook_expected) == 0);
    assert(l2[i2_36] == 0 && mock_tlbi_count == 0);

    l2[i2_36] = (u64)l3 | FIELD_PREP(PTE_TYPE, PTE_TABLE) | PTE_VALID;
    u64 hw_leaf36 = ipa36 | PTE_ATTRIBUTES | FIELD_PREP(PTE_TYPE, PTE_PAGE) | PTE_VALID;
    l3[i3_36] = (u64)l4 | FIELD_PREP(PTE_TYPE, PTE_TABLE);
    fill_valid_l4(l4, ipa36, hook_expected);
    assert(hv_pt_restore_hooked_hw_page(ipa36 + 0x208ULL, hook_expected) == 0);
    assert(l3[i3_36] == hw_leaf36 && mock_tlbi_count == 1);

    free(l4);
    free(l3);
    free(l2);
    free(l1);
    puts("PASS pt_restore_hooked_hw_page");
    return 0;
}}
"""
    src = tmp_path / "pt_restore_host.c"
    exe = tmp_path / "pt_restore_host"
    src.write_text(harness)
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS pt_restore_hooked_hw_page" in out


def test_exc_irq_toctou_and_s4_vs_cold_handoff_compiled(tmp_path):
    exc_c = (WIN / "hv_exc.c").read_text()
    sysreg_c = (WIN / "hv_exc_sysreg.c").read_text()
    aic_c = (WIN / "hv_aic.c").read_text()

    fn_exc_irq = extract_c_fn(exc_c, "void hv_exc_irq(struct exc_info *ctx)")
    fn_aura_call = extract_c_fn(sysreg_c, "bool hv_handle_aura_call(struct exc_info *ctx)")
    fn_s4_done = extract_c_fn(aic_c, "bool hv_native_aic_complete_deferred_s4_handoff(const char *source)")

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef unsigned long u64;

#define BIT(x) (1UL << (x))
#define GENMASK(h, l) (((~0UL) - (1UL << (l)) + 1UL) & (~0UL >> (63 - (h))))
#define FIELD_GET(mask, reg) (((u64)(reg) & (mask)) >> __builtin_ctzl(mask))
#define MAX_CPUS 4

#define AIC_EVENT_DIE  GENMASK(31, 24)
#define AIC_EVENT_TYPE GENMASK(23, 16)
#define AIC_EVENT_NUM  GENMASK(15, 0)
#define AIC_EVENT_TYPE_HW 1

#define HV_FB_SHADOW_CTL_MAGIC                 0x4155524146425300UL
#define HV_FB_SHADOW_CTL_QUERY_ADT             4UL
#define HV_AURA_CAP_VALID                      BIT(63)
#define HV_SLEEP_CTL_MAGIC                     0x41555241534c5000UL
#define HV_SLEEP_CTL_ENTER_IDLE                1
#define HV_USB_PROXY_CTL_MAGIC                 0x4155524155534200UL
#define HV_STANDBY_CTL_MAGIC                   0x4155524153544200UL
#define HV_STANDBY_CTL_SOC_SMC_BUFFER          1
#define HV_STANDBY_CTL_SOC_MTP_AP_POWER        2
#define HV_STANDBY_CTL_SOC_WAKE_RECORD         3
#define HV_DEEP_WFI_MAGIC                      0x4155524157464900UL
#define HV_DEEP_WFI_ENTER                      1
#define HV_NV2_CTL_MAGIC                       0x415552414e563200UL
#define HV_NV2_CTL_OP_QUERY                    1
#define HV_NV2_CTL_OP_DISARM                   2
#define HV_NV2_CTL_ACK                         0
#define HV_CSM_CTL_MAGIC                       0x4155524143534d00UL
#define HV_CSM_CTL_OP_QUERY                    1
#define HV_CSM_CTL_OP_SET_TSO                  2
#define HV_CSM_CTL_OP_PREPARE                  3
#define HV_CSM_CTL_OP_ENUM_CPUS                4
#define HV_CSM_CTL_ACK                         0
#define HV_SYSREG_ASSIST_CALL_MAGIC            0x4155524153595300UL
#define HV_EL2_WFI                             1
#define HCR_VI                                 BIT(7)
#define HCR_VF                                 BIT(6)
#define ISR_EL1                                1
#define HV_TIMER_REFLECT_CALL_MAGIC            0x4e54414943UL
#define HV_TIMER_REFLECT_CALL_REPOST_P         0x100
#define HV_TIMER_REFLECT_CALL_REPOST_V         0x101
#define HV_TIMER_REFLECT_CALL_CONTROLLER_READY 0x102
#define HV_TIMER_REFLECT_CALL_PROGRESS         0x103
#define HV_TIMER_REFLECT_READY_ACCEPTED        0
#define HV_TIMER_REFLECT_READY_ALREADY         1
#define HV_TIMER_REFLECT_READY_IGNORED         2
#define NTASI_STEP_IOUNIT_ENTER                23
#define NTASI_STEP_LOCAL_UNIT_READY            35
#define HV_NATIVE_AIC_TRACE_EVENT_RESERVED     1
#define HV_NATIVE_AIC_TRACE_CARRIER_DEFER      2

struct exc_info {{ u64 regs[32]; }};
typedef struct {{
    u32 vintid;
    u8 priority;
    bool active;
    bool pending;
    bool hw_status;
    u32 hw_irq;
}} virq_t;

struct hv_soc_caps {{ const char *name; bool supports_deep_wfi_cap; }};
static struct hv_soc_caps mock_caps = {{ .name = "T6030", .supports_deep_wfi_cap = false }};
static const struct hv_soc_caps *hv_soc_caps_get(void) {{ return &mock_caps; }}
struct cpu_features_mock {{ bool apple_sysregs_unlocked; }};
static struct cpu_features_mock mock_cpu_features = {{ .apple_sysregs_unlocked = true }};
static struct cpu_features_mock *cpu_features = &mock_cpu_features;
struct aic {{ u32 max_irq; }};
static struct aic mock_aic = {{ .max_irq = 1920 }};
static struct aic *aic = &mock_aic;

static u32 cur_cpu;
static int smp_id(void) {{ return (int)cur_cpu; }}

/* Shared state for hv_exc_irq() TOCTOU test */
static bool mock_native_aic_active = true;
static bool mock_windows_active = true;
static bool mock_windows_ready;
static bool mock_t8152_owned;
static bool mock_soft_gic_cpuif;
static bool mock_nv2_in_vm;
static bool mock_carrier_irq_active[MAX_CPUS];
static bool mock_carrier_stack_ready[MAX_CPUS];
static bool mock_carrier_stack_defer_logged[MAX_CPUS];
static int mock_irq_queue[MAX_CPUS];
static bool gic_cpuif_aic_logged[MAX_CPUS];
static bool native_irq_rearm_deferred[MAX_CPUS];
static u32 native_irq_entry_epoch[MAX_CPUS];
static u32 native_irq_rearm_entry_epoch[MAX_CPUS];
static u32 native_irq_rearm_start_time[MAX_CPUS];
static u32 native_irq_bounce_count[MAX_CPUS];
static u64 hv_rendezvous_pending;
#define PERCPU(f) (mock_##f[cur_cpu])
#define HCR_EL2 0
#define HV_GUEST_DIAG_INC(f) ((void)0)
static u64 mrs(int r) {{ (void)r; return 0; }}
static void hv_native_aic_exception_entry(void) {{}}
static void hv_wdt_breadcrumb(char c) {{ (void)c; }}
static void hv_el2_cause(int c) {{ (void)c; }}
static bool hv_rendezvous_requested(void) {{ return false; }}
static void hv_rendezvous_quiesce(void) {{}}
static void hv_windows_update_carrier_readiness(struct exc_info *c) {{ (void)c; }}
static bool hv_native_aic_active(void) {{ return mock_native_aic_active; }}
static bool hv_native_aic_windows_active(void) {{ return mock_windows_active; }}
static bool hv_native_aic_windows_ready(void) {{ return mock_windows_ready; }}
static bool hv_t8152_gic_owned(void) {{ return mock_t8152_owned; }}
static bool hv_gic_cpuif_active(void) {{ return mock_t8152_owned; }}
static bool hv_soft_gic_cpuif(void) {{ return mock_soft_gic_cpuif; }}
static bool hv_nv2_cpu_in_vm(void) {{ return mock_nv2_in_vm; }}
static bool hv_nv2_handle_child_maint_irq(void) {{ return false; }}
static void hv_nv2_child_exit_async(struct exc_info *c, int k) {{ (void)c; (void)k; }}
static void hv_update_fiq(struct exc_info *c) {{ (void)c; }}
static void hv_native_aic_doorbell_sync(void) {{}}
static u32 mock_enter_cpu_calls;
static void hv_native_aic_enter_cpu(void) {{ mock_enter_cpu_calls++; }}
static u32 hv_guest_ipi_clock_now(void) {{ return 0; }}
static void hv_arm_tick(bool b) {{ (void)b; }}
static bool hv_timer_swirq_is_reserved(u32 irq) {{ return irq == 1872; }}
static void hv_native_aic_trace_record(int e, u32 a, u64 b) {{ (void)e; (void)a; (void)b; }}
static u32 hv_aic_alias_to_published(u32 irq) {{ return irq + 32; }}
static bool hv_t6050_pcie_msi_to_guest_spi(u32 irq, u32 *out) {{ (void)irq; (void)out; return false; }}
static bool hv_vgic3_spi_enabled(u32 g) {{ (void)g; return false; }}
static u64 hv_vgic3_spi_route(u32 g) {{ (void)g; return 0; }}
static u8 hv_vgic3_get_priority(u32 g) {{ (void)g; return 0; }}
static void hv_gic_cpuif_set_pending(u32 g) {{ (void)g; }}
static void virq_queue_push(int *q, const virq_t *v) {{ (void)q; (void)v; }}
static bool hv_t8152_gic_set_pending_checked(u32 g) {{ (void)g; return false; }}

static u32 mock_raw_mask_calls;
static u32 mock_record_mask_calls;
static u32 mock_last_recorded_irq;
static u32 mock_sw_clear_calls;
static u32 mock_ack_event;
static bool mock_release_during_ack;

static void aic_set_mask(u32 irq, bool m) {{ (void)irq; if (m) mock_raw_mask_calls++; }}
static void aic_set_sw(u32 irq, bool s) {{ (void)irq; if (!s) mock_sw_clear_calls++; }}
static void hv_t8152_gic_mask_and_record_hw_irq(u32 irq)
{{
    mock_record_mask_calls++;
    mock_last_recorded_irq = irq;
}}
static u32 aic_ack(void)
{{
    /* Simulate another CPU finishing hv_t8152_gic_release() + windows_aic_enabled=true
     * + hv_t8152_gic_release_post_publish() AFTER the line-3145 gate and BEFORE aic_ack(). */
    if (mock_release_during_ack) {{
        mock_t8152_owned = false;
        mock_windows_ready = true;
    }}
    return mock_ack_event;
}}

{fn_exc_irq}

/* Shared state for hv_handle_aura_call() + hv_native_aic_complete_deferred_s4_handoff() */
static u32 native_aic_last_progress[MAX_CPUS];
static bool native_aic_local_unit_ready[MAX_CPUS];
static bool native_aic_ready_deferred_step35[MAX_CPUS];
static bool native_aic_iounit_entered;
static bool t8142_sysreg_assist_logged;
static u32 mock_ready_calls;
static char mock_last_ready_source[64];

static u64 hv_fb_shadow_ctl(u64 a) {{ return a; }}
static bool hv_adt_el2_info(u64 *pa, u64 *sz, u64 *win) {{ (void)pa; (void)sz; (void)win; return false; }}
static u32 hv_gic_timer_p_intid(void) {{ return 30; }}
static u32 hv_gic_timer_v_intid(void) {{ return 27; }}
static u64 hv_sleep_ctl(u64 a) {{ return a; }}
static u64 usb_proxy_ctl_request(u64 a) {{ return a; }}
static u64 hv_standby_ctl(u64 a) {{ return a; }}
static u64 hv_s2r_soc_smc_buffer(u64 a) {{ return a; }}
static u64 hv_windows_mtp_ap_power(u64 a) {{ return a; }}
static u64 hv_s2r_soc_wake_raw(void) {{ return 0; }}
static void hv_deep_wfi_guest(void) {{}}
static u64 hv_nv2_query_caps(void) {{ return 0; }}
static bool hv_nv2_cpu_disarm(void) {{ return false; }}
static u64 hv_csm_query_caps(u64 *c, u64 *x) {{ *c = 1; *x = 0; return 0; }}
static bool hv_csm_set_tso(bool e, u64 *c) {{ (void)e; *c = 0; return false; }}
static bool hv_csm_prepare(u64 a, u64 *c) {{ (void)a; *c = 0; return false; }}
static bool hv_psci_get_cpu_info(unsigned int i, u64 *m, u64 *t) {{ (void)i; *m = 0; *t = 0; return false; }}
static bool hv_absent_pmuv3(void) {{ return false; }}
static const char *hv_absent_pmu_chip(void) {{ return "T6030"; }}
static bool hv_handle_t8142_sysreg_assist(u32 a, u64 b, u64 *o) {{ (void)a; (void)b; *o = 0; return false; }}
static void hv_timer_reflect_guest_rearm(bool p, bool d, u64 c, bool r) {{ (void)p; (void)d; (void)c; (void)r; }}
static u64 hv_timer_reflect_guest_repost(bool p) {{ (void)p; return 0; }}
static bool hv_native_aic_windows_controller_ready(const char *source)
{{
    if (mock_windows_ready)
        return false;
    mock_windows_ready = true;
    mock_ready_calls++;
    strncpy(mock_last_ready_source, source, sizeof(mock_last_ready_source) - 1);
    mock_last_ready_source[sizeof(mock_last_ready_source) - 1] = '\\0';
    return true;
}}

{fn_aura_call}
{fn_s4_done}

static void reset_handoff_state(void)
{{
    cur_cpu = 0;
    mock_windows_ready = false;
    mock_ready_calls = 0;
    mock_last_ready_source[0] = '\\0';
    memset(native_aic_last_progress, 0, sizeof(native_aic_last_progress));
    memset(native_aic_local_unit_ready, 0, sizeof(native_aic_local_unit_ready));
    memset(native_aic_ready_deferred_step35, 0, sizeof(native_aic_ready_deferred_step35));
    native_aic_iounit_entered = false;
}}

static u64 send_progress(u32 step)
{{
    struct exc_info ctx = {{0}};
    ctx.regs[0] = HV_TIMER_REFLECT_CALL_MAGIC;
    ctx.regs[1] = HV_TIMER_REFLECT_CALL_PROGRESS;
    ctx.regs[2] = step;
    assert(hv_handle_aura_call(&ctx));
    return ctx.regs[0];
}}

static u64 send_controller_ready(void)
{{
    struct exc_info ctx = {{0}};
    ctx.regs[0] = HV_TIMER_REFLECT_CALL_MAGIC;
    ctx.regs[1] = HV_TIMER_REFLECT_CALL_CONTROLLER_READY;
    assert(hv_handle_aura_call(&ctx));
    return ctx.regs[0];
}}

int main(void)
{{
    /* 1. hv_exc_irq() TOCTOU race: AP samples trapall_was_owned == true before
     * line 3145, another CPU completes release before aic_ack(), and hv_exc_irq()
     * MUST route the acknowledged HW IRQ through hv_t8152_gic_mask_and_record_hw_irq()
     * rather than falling through to raw aic_set_mask() and stranding it. */
    struct exc_info ctx = {{0}};
    cur_cpu = 1;
    mock_native_aic_active = true;
    mock_windows_ready = false;
    mock_t8152_owned = true;
    mock_release_during_ack = true;
    mock_ack_event = ((u32)AIC_EVENT_TYPE_HW << 16) | 77u;
    mock_raw_mask_calls = 0;
    mock_record_mask_calls = 0;
    mock_last_recorded_irq = 0;
    mock_enter_cpu_calls = 0;

    hv_exc_irq(&ctx);
    assert(mock_enter_cpu_calls == 0);
    assert(mock_raw_mask_calls == 0);
    assert(mock_record_mask_calls == 1 && mock_last_recorded_irq == 77u);

    /* Reserved SWIRQ check uses gic_cpuif_was_active consistently when racing too. */
    mock_t8152_owned = true;
    mock_windows_ready = false;
    mock_release_during_ack = true;
    mock_ack_event = ((u32)AIC_EVENT_TYPE_HW << 16) | 1872u;
    mock_raw_mask_calls = 0;
    mock_sw_clear_calls = 0;
    hv_exc_irq(&ctx);
    assert(mock_raw_mask_calls == 1 && mock_sw_clear_calls == 1);

    /* 2. Cold boot with v5 AIC3 HAL: step 35 + CONTROLLER_READY is deferred,
     * step 23 (IOUNIT_ENTER) MUST NOT prematurely hand off before InitializeIoUnit's
     * MASK_SET loop, and post-IoUnit CONTROLLER_READY completes handoff cleanly. */
    reset_handoff_state();
    send_progress(NTASI_STEP_LOCAL_UNIT_READY);
    assert(send_controller_ready() == HV_TIMER_REFLECT_READY_ACCEPTED);
    assert(!mock_windows_ready && mock_ready_calls == 0);
    assert(native_aic_ready_deferred_step35[0]);

    send_progress(NTASI_STEP_IOUNIT_ENTER);
    assert(native_aic_iounit_entered);
    /* Must still be unready here so MASK_SET hooks stay armed for IoUnit's loop! */
    assert(!mock_windows_ready && mock_ready_calls == 0);

    assert(send_controller_ready() == HV_TIMER_REFLECT_READY_ACCEPTED);
    assert(mock_windows_ready && mock_ready_calls == 1);
    assert(strcmp(mock_last_ready_source, "HAL extension SMC") == 0);
    /* Subsequent PSCI CPU_ON hook is a no-op once cold boot handed off. */
    assert(!hv_native_aic_complete_deferred_s4_handoff("S4 IoUnit resume"));
    assert(mock_ready_calls == 1);

    /* 3. S4 / Fast Startup resume: step 35 + CONTROLLER_READY deferred, step 23
     * returns early without another CONTROLLER_READY, and PSCI CPU_ON completes
     * handoff on the BSP before any AP starts. */
    reset_handoff_state();
    send_progress(NTASI_STEP_LOCAL_UNIT_READY);
    assert(send_controller_ready() == HV_TIMER_REFLECT_READY_ACCEPTED);
    send_progress(NTASI_STEP_IOUNIT_ENTER);
    assert(!mock_windows_ready && mock_ready_calls == 0);
    assert(hv_native_aic_complete_deferred_s4_handoff("S4 IoUnit resume"));
    assert(mock_windows_ready && mock_ready_calls == 1);
    assert(strcmp(mock_last_ready_source, "S4 IoUnit resume") == 0);
    assert(!native_aic_ready_deferred_step35[0]);
    assert(!hv_native_aic_complete_deferred_s4_handoff("S4 IoUnit resume"));

    /* 4. Delayed cold boot: PSCI CPU_ON before IOUNIT_ENTER MUST NOT hand off. */
    reset_handoff_state();
    send_progress(NTASI_STEP_LOCAL_UNIT_READY);
    assert(send_controller_ready() == HV_TIMER_REFLECT_READY_ACCEPTED);
    assert(!hv_native_aic_complete_deferred_s4_handoff("S4 IoUnit resume"));
    assert(!mock_windows_ready && mock_ready_calls == 0);

    puts("PASS exc_irq_toctou_and_s4_vs_cold_handoff");
    return 0;
}}
"""
    src = tmp_path / "exc_irq_s4_handoff_host.c"
    exe = tmp_path / "exc_irq_s4_handoff_host"
    src.write_text(harness)
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS exc_irq_toctou_and_s4_vs_cold_handoff" in out
