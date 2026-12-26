# SPDX-License-Identifier: MIT
"""The Modern Standby epoch HVC ("AURASTBY", src/hv/windows/hv.c).

While Windows is in standby the PEP asks aura to bound a guest WFI held at EL2
at a lower rate.  It is offered only where that wake delivers no guest timer or
IPI (real EL02 timers, Fast IPIs, no nested EL2), so the slower rate only paces
idle-path polling.  These are source rules: nothing here touches hardware.
"""

from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def body(text, signature):
    start = text.index("{", text.index(signature))
    depth = 0
    for i in range(start, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(signature)


def define(text, name):
    m = re.search(rf"#define\s+{name}\s+(\S+)", text)
    assert m, name
    return m.group(1)


def test_abi_values():
    h = (WIN / "hv.h").read_text()
    magic = int(define(h, "HV_STANDBY_CTL_MAGIC").rstrip("ULul"), 16)
    assert magic.to_bytes(8, "big") == b"AURASTBY"
    assert [define(h, f"HV_STANDBY_CTL_{op}") for op in ("QUERY", "ENTER", "EXIT")] == \
        ["0ULL", "1ULL", "2ULL"]
    assert define(h, "HV_AURA_CAP_STANDBY_WAKE") == "BIT(1)"
    assert define(h, "HV_AURA_CAP_DEEP_WFI") == "BIT(0)"


def test_rates():
    hv = (WIN / "hv.c").read_text()
    assert int(define(hv, "HV_STANDBY_WFI_WAKE_RATE")) == 25
    assert int(define(hv, "HV_WFI_WAKE_RATE")) == 250


def test_offered_only_without_wake_dependent_delivery():
    hv = no_comments((WIN / "hv.c").read_text())
    fn = body(hv, "bool hv_standby_wake_supported(void)")
    for need in ("supports_standby_wake", "hv_fast_ipi()", "!hv_windows_nested_el2_enabled()"):
        assert need in fn


def test_enter_is_gated_and_exit_never_refused():
    hv = no_comments((WIN / "hv.c").read_text())
    fn = body(hv, "u64 hv_standby_ctl(u64 op)")
    enter = body(fn, "if (op == HV_STANDBY_CTL_ENTER)")
    exit_ = body(fn, "if (op == HV_STANDBY_CTL_EXIT)")
    assert "hv_standby_wake_supported()" in enter
    assert enter.index("hv_standby_wake_supported()") < enter.index("hv_standby_enter();")
    assert "HV_STANDBY_WFI_WAKE_RATE" in body(hv, "void hv_standby_pacing_enter(u32 client)")
    assert "hv_standby_wake_supported" not in exit_
    assert "hv_standby_leave();" in exit_
    leave = body(hv, "void hv_standby_pacing_exit(u32 client)")
    assert "HV_WFI_WAKE_RATE" in leave and "hv_standby_wake_supported" not in leave
    # QUERY answers before any gate, so a caller can always read the state back.
    assert fn.index("HV_STANDBY_CTL_QUERY") < fn.index("hv_standby_wake_supported")


def test_wake_interval_is_read_atomically():
    hv = no_comments((WIN / "hv.c").read_text())
    fn = body(hv, "void hv_arm_wfi_wake(void)")
    assert "__atomic_load_n(&hv_wfi_wake_interval" in fn
    assert fn.count("hv_wfi_wake_interval") == 1


def test_dispatch_caps_and_nested_passthrough():
    sysreg = no_comments((WIN / "hv_exc_sysreg.c").read_text())
    call = body(sysreg, "bool hv_handle_aura_call(struct exc_info *ctx)")
    assert re.search(r"HV_STANDBY_CTL_MAGIC\)\s*\{\s*ctx->regs\[0\] = hv_standby_ctl\(ctx->regs\[1\]\);",
                     call)
    fb = no_comments((WIN / "hv_fb_shadow.c").read_text())
    assert re.search(r"if \(hv_standby_wake_supported\(\)\)\s*out_caps \|= HV_AURA_CAP_STANDBY_WAKE;", fb)
    nv2 = (WIN / "hv_nv2.c").read_text()
    assert "ctx->regs[0] == HV_STANDBY_CTL_MAGIC ||" in nv2


def test_m1_through_m5_rows_advertise_it_and_t8152_does_not():
    text = (WIN / "hv_platform.c").read_text()
    rows = re.findall(r"\{[^{}]*\.chip_id\s*=\s*(\w+)[^{}]*\}", text)
    blocks = re.findall(r"\{[^{}]*\.chip_id\s*=\s*\w+[^{}]*\}", text)
    flagged = [chip for chip, blk in zip(rows, blocks) if ".supports_standby_wake = true" in blk]
    unflagged = [chip for chip, blk in zip(rows, blocks) if ".supports_standby_wake = true" not in blk]
    assert "T8152" not in flagged
    assert set(unflagged) == {"0", "T8152"}
    for chip in ("T8103", "T6000", "T6001", "T8112", "T6020", "T6021",
                 "T8122", "T6030", "T6031", "T6032", "T6034",
                 "T8132", "T6040", "T6041", "T8140", "T8142", "T6050"):
        assert chip in flagged, chip
    assert flagged.count("T8142") == 3
    assert rows.count("T8142") == 3
