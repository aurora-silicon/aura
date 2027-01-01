# SPDX-License-Identifier: MIT
"""Wave 3 unification checks across M1-M6 laptops and desktops.

Failure modes verified before implementation:
1. vGIC sizing & IRQ delivery:
   - hv_vgicv3_init() never sizes num_cpus via smp_cpu_count() or hardcoded 8;
     uses hv_vgic_live_cpu_count() across every SoC including T6032 (42-bit),
     T8140 (36-bit), and T6051 (42-bit).
   - hv_vgic_arm_device_delivery() gates on AIC version (!aic || aic->version < 2)
     rather than a hardcoded chip allowlist.
2. Multi-die AIC IRQ & T6051 / T6020 parity:
   - hv_exc_irq() computes flat_irq = die * aic->max_irq + irq from AIC_EVENT_DIE.
   - hv_guest_timer_counter() checks caps->trap_el1_cntpct instead of chip_id == T8142.
   - hv.c removes duplicate chip_id == T8103 SMC trap once T8103 sets smc_trap_chicken.
   - T6051 is wired alongside T6050 across hv.c, hv_exc_undef.c, hv_secboot.c,
     hv_aic_alias.c, hv_platform.c, and hv_sleep.c.
   - T6020/T6021 ALI2 aliases match Mu T602XFamilyPkg/AcpiTables/CSRT.aslc.
3. Generic launcher tokens & ADT-driven live resolution:
   - Offline plan_profile() preserves exact legacy board tokens for known targets
     while keeping generic tokens ("passthrough-adt", "rtkit-handoff", "boot-dvfs",
     "direct-dcp-gpu", "passthrough-handoff", "auto") valid for unlisted Macs
     (M2 laptops, M2/M3 Ultra desktops, A18 Pro, T6051).
   - Live HardwareSession.prepare(plan) / resolve_generic_plan() skips MTP cleanly
     on desktops lacking /arm-io/mtp, enables N1 under n1="auto" only when
     centauri-alpha/centauri-control exists in ADT (never on Broadcom J704),
     and enables shared_proxy_usb4 dynamically from ADT acio/atc-phy presence.
   - NV2_CHIPS covers all Apple Silicon SoCs (0x8103..0x8152, 0x6000..0x6051),
     absent-pmuv3-undef and _publish_windows_gpu_fw() include 0x6051, and
     j313-boot-v1 / j704-manual-v1 are accepted and validated strictly.
"""

import hashlib
import json
from pathlib import Path
import re
import struct
import sys
from types import SimpleNamespace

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


def write_profile(tmp_path, chip_id, model, **fields):
    fd = tmp_path / "mu.fd"
    fd.write_bytes(bytes(range(256)) * 64)
    profile = {
        "schema": "aura.windows.boot.v1",
        "name": "wave3-fixture",
        "target": {"chip_id": chip_id, "model": model},
        "mu": {
            "path": fd.name,
            "sha256": hashlib.sha256(fd.read_bytes()).hexdigest(),
            "entry_offset": "0x0",
        },
    }
    profile.update(fields)
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(profile))
    return path


def make_synthetic_adt(chip_id, model, board_id=0x04, *, has_mtp=True, has_centauri=False,
                       has_acio0=True, has_atc_phy0=True):
    pytest.importorskip("construct")
    from construct import Array, Container, Int64ul
    from aura.adt import ADTNode, load_adt

    root = ADTNode()
    root.name = "device-tree"
    root.model = model
    root.address_cells = root.size_cells = 2
    product = root.create_node("product")
    product.product_name = product.product_description = "Synthetic Mac"
    product.product_soc_name = f"T{chip_id:04X}"
    root.create_node("defaults")
    chosen = root.create_node("chosen")
    chosen.chip_id = chip_id
    chosen.board_id = board_id
    memory = chosen.create_node("memory-map")
    for name, value in (("SEPFW", (0x10010000000, 0x1000)),
                        ("TrustCache", (0x10010004000, 0x1000)),
                        ("DeviceTree", (0x10000100000, 0x10000)),
                        ("BootArgs", (0x10000110000, 0x4000))):
        setattr(memory, name, value)
        memory._types[name] = (Array(2, Int64ul), False)
    cpus = root.create_node("cpus")
    cpu0 = cpus.create_node("cpu0")
    cpu0.cpu_id, cpu0.cluster_id = 0, 0
    cpu0.state = "running"
    cpu0.cpu_impl_reg = (0x210000000, 0x4000)
    cpu0._types["cpu-impl-reg"] = (Array(2, Int64ul), False)
    arm = root.create_node("arm-io")
    arm.address_cells = arm.size_cells = 2
    arm.ranges = struct.pack("<QQQ", 0, 0, 1 << 40)
    uart = arm.create_node("uart0")
    uart.reg = [Container(addr=0x235200000, size=0x4000)]
    uart.interrupts = (10,)
    setattr(uart, "AAPL,phandle", 1)
    pmgr = arm.create_node("pmgr")
    pmgr.compatible = b"pmgr,synthetic\0"
    pmgr.devices = bytes(48 * 2)
    arm.create_node("usb-drd0")
    arm.create_node("dart-usb0")
    if has_atc_phy0:
        arm.create_node("atc-phy0")
    if has_acio0:
        arm.create_node("acio0")
    if has_mtp:
        arm.create_node("mtp")
    if has_centauri:
        apcie = arm.create_node("apcie")
        bridge0 = apcie.create_node("pci-bridge0")
        bridge0.create_node("centauri-control")
        bridge0.create_node("centauri-alpha")
    return load_adt(root.build())


# ---- 1. hv_vgic.c -----------------------------------------------------------------------------

def test_vgic_uses_live_cpu_count_and_covers_t6032_t8140_t6051():
    src = no_comments((WIN / "hv_vgic.c").read_text())
    init_fn = func_body(src, "void hv_vgicv3_init(void)")
    assert "num_cpus = 8;" not in init_fn
    assert "num_cpus = (u16)smp_cpu_count();" not in init_fn
    assert "num_cpus = hv_vgic_live_cpu_count();" in init_fn

    for chip in ("T6032", "T8140", "T6051"):
        assert f"case {chip}:" in init_fn

    # Verify T6032 and T6051 select 42-bit bases while T8140 selects 36-bit bases.
    for chip, expected_dist in (("T6032", "DIST_BASE_42_BIT"),
                                ("T6051", "DIST_BASE_42_BIT"),
                                ("T8140", "DIST_BASE_36_BIT")):
        idx = init_fn.index(f"case {chip}:")
        arm = init_fn[idx:init_fn.index("break;", idx)]
        assert f"dist_base = {expected_dist};" in arm, (chip, arm)

    arm_fn = func_body(src, "static void hv_vgic_arm_device_delivery(u32 irq_num)")
    assert "!aic || aic->version < 2" in arm_fn
    assert "chip_id !=" not in arm_fn


# ---- 2. hv_exc.c / hv_exc_undef.c / hv_secboot.c / hv.c / hv_aic_alias.c ----------------------

def test_exc_multidie_irq_and_cntpct_cap():
    exc = no_comments((WIN / "hv_exc.c").read_text())
    cnt_fn = func_body(exc, "static u64 hv_guest_timer_counter(bool physical)")
    assert "trap_el1_cntpct" in cnt_fn
    assert "chip_id == T8142" not in cnt_fn

    irq_fn = func_body(exc, "void hv_exc_irq(struct exc_info *ctx)")
    ack_idx = irq_fn.index("u32 reason = aic_ack();")
    head = irq_fn[ack_idx:ack_idx + 400]
    assert "FIELD_GET(AIC_EVENT_DIE, reason)" in head
    assert "aic->max_irq" in head


def test_hv_removes_duplicate_t8103_smc_trap_and_adds_t6051():
    hv = no_comments((WIN / "hv.c").read_text())
    assert "hv_enable_trap_smc" not in hv
    assert "T6051" in hv
    assert "caps->nvme_quiesce_for_guest && nvme_prepare_wake_handoff()" in hv
    assert "hv_nvme_shutdown_for_guest()" in hv

    undef = no_comments((WIN / "hv_exc_undef.c").read_text())
    chip_fn = func_body(undef, "const char *hv_absent_pmu_chip(void)")
    assert "hv_soc_caps_get()->name" in chip_fn
    assert '"T8142"' in chip_fn
    for bug_sig in (
        "static void hv_report_t8142_bugcheck(struct exc_info *ctx)",
        "void hv_check_t8142_bugcheck(void)",
        "void hv_dump_t8142_bugcheck_stack(struct exc_info *ctx)",
    ):
        bug_fn = func_body(undef, bug_sig)
        assert "chip_id == T8152" not in bug_fn, bug_sig
        assert "chip_id != T6051" not in bug_fn, bug_sig

    secboot = no_comments((WIN / "hv_secboot.c").read_text())
    assert "sep_xarm_load_nvme(" not in secboot
    assert secboot.count("hv_nvme_shutdown_for_guest") >= 2
    assert "win_t8142_nvme_quiesce_shutdown" not in secboot

    # T8140 (A18 Pro J700) uses WAKE handoff with Touch ID: must quiesce, never power off.
    t8140_rows = [r for r in caps_rows((WIN / "hv_platform.c").read_text())
                  if field(r, "chip_id") == "T8140"]
    assert len(t8140_rows) == 1 and field(t8140_rows[0], "nvme_quiesce_for_guest") == "true"
    nvme_c = no_comments((REPO / "src/nvme.c").read_text())
    assert "chip_id != T8140" in func_body(nvme_c, "int nvme_prepare_wake_handoff(void)")
    assert "chip_id == T8140" in func_body(nvme_c, "static int nvme_t8142_storage_gate_off(void)")
    shut_wrap = func_body(nvme_c, "bool nvme_shutdown(void)")
    assert "nvme_quiesce_for_next = false;" in shut_wrap
    assert "nvme_force_normal_shutdown = false;" in shut_wrap

    # T6051 PCIe GP bring-up matches T6050 in both pcie.c and pcie_t6050.c.
    pcie_c = no_comments((REPO / "src/pcie.c").read_text())
    assert "chip_id == T6050 || chip_id == T6051" in pcie_c
    pcie_t6050 = no_comments((REPO / "src/pcie_t6050.c").read_text())
    assert '"apcie,t6051"' in pcie_t6050


def test_aic_aliases_include_t6020_t6021_and_t6051():
    src = (WIN / "hv_aic_alias.c").read_text()
    m = re.search(r"static const struct hv_aic_alias hv_aic_aliases_t6020\[\] = \{(.*?)\};",
                  src, re.S)
    assert m, "missing hv_aic_aliases_t6020[]"
    pairs = {(int(a), int(b)) for a, b in re.findall(r"\{\s*(\d+)\s*,\s*(\d+)\s*\}", m.group(1))}
    expected = {
        (37, 1274), (38, 1832), (39, 1292), (40, 1218), (41, 1211),
        (42, 1213), (43, 1221), (45, 1231), (46, 1146), (47, 1198),
    }
    assert pairs == expected
    assert "if (chip_id == T6020 || chip_id == T6021)" in src
    assert "if (chip_id == T6050 || chip_id == T6051)" in src


# ---- 3. hv_platform.c & hv_sleep.c ------------------------------------------------------------

def test_platform_caps_wave3_rows_and_flags():
    rows = caps_rows((WIN / "hv_platform.c").read_text())
    by_chip = {}
    for r in rows:
        by_chip.setdefault(field(r, "chip_id"), []).append(r)

    for chip in ("T6002", "T6022", "T6051"):
        assert chip in by_chip, f"missing {chip}"
        assert any(field(r, "board_id") == "0" for r in by_chip[chip])

    for r in by_chip["T8103"]:
        assert field(r, "smc_trap_chicken") == "true"
        assert field(r, "supports_cpufreq_hvc") == "true"

    for chip in ("T8112", "T6020", "T6021", "T8122", "T8140", "T6050", "T6051"):
        for r in by_chip[chip]:
            assert field(r, "supports_nv2") == "true", chip
            assert field(r, "supports_cpufreq_hvc") == "true", chip
            assert field(r, "supports_mtp_handoff") == "true", chip

    # T6032 uses 42-bit GICD so it must not set alias_port2_axi2af.
    for r in by_chip["T6032"]:
        assert field(r, "alias_port2_axi2af") != "true"
        assert field(r, "supports_nv2") == "true"
        assert field(r, "supports_cpufreq_hvc") == "true"

    # T8140 and T6051 timer PPIs match Mu GTDT (17 / 18).
    for chip in ("T8140", "T6051"):
        for r in by_chip[chip]:
            assert field(r, "gic_timer_p_ppi") == "17", chip
            assert field(r, "gic_timer_v_ppi") == "18", chip

    # T6051 mirrors T6050 M5 capabilities.
    t6051 = by_chip["T6051"][0]
    for flag in ("absent_pmuv3", "trap_el1_cntpct", "trap_el1_cntp_timer",
                 "uses_cnthp_el2", "ecv_broken", "soft_gic_cpuif",
                 "supports_nv2", "supports_mtp_handoff", "supports_cpufreq_hvc",
                 "supports_standby_wake"):
        assert field(t6051, flag) == "true", flag

    sleep_src = (WIN / "hv_sleep.c").read_text()
    assert ".chip_id = T6051," in sleep_src
    for ultra in ("T6002", "T6022", "T6032"):
        assert f".chip_id = {ultra}," not in sleep_src


# ---- 4. proxyclient generic tokens, NV2_CHIPS, T6051, j313-boot-v1, j704-manual-v1 -----------

def test_nv2_chips_and_new_legacy_cpufreq_tokens(tmp_path):
    for chip in (0x8103, 0x8112, 0x8122, 0x8132, 0x8140, 0x8142, 0x8152,
                 0x6000, 0x6001, 0x6002, 0x6020, 0x6021, 0x6022,
                 0x6030, 0x6031, 0x6032, 0x6034, 0x6040, 0x6041, 0x6050, 0x6051):
        assert chip in windows.NV2_CHIPS, hex(chip)

    p_j313 = windows.plan_profile(write_profile(
        tmp_path, "0x8103", "MacBookAir10,1", cpufreq="boot-dvfs"))
    assert p_j313.cpufreq == "j313-boot-v1"
    assert windows.cpufreq_handoff_marker("j313-boot-v1", 0x8103, 0x26, "MacBookAir10,1") is None

    p_j704 = windows.plan_profile(write_profile(
        tmp_path, "0x8142", "Mac17,2", cpufreq="j704-manual-v1"))
    assert p_j704.cpufreq == "j704-manual-v1"
    e_tbl = [w for khz in windows.J813_CPU_OPP_KHZ[0] for w in (khz, 900)]
    p_tbl = [w for khz in windows.J813_CPU_OPP_KHZ[1] for w in (khz, 900)]
    assert windows.cpufreq_handoff_marker("j704-manual-v1", 0x8142, 0x22, "Mac17,2",
                                          [e_tbl, p_tbl]) == struct.pack("<I", 1)
    with pytest.raises(ValueError, match="exact J704 target"):
        windows.cpufreq_handoff_marker("j704-manual-v1", 0x8142, 0x24, "Mac17,3", [e_tbl, p_tbl])


@pytest.mark.parametrize("chip_hex,model,expected_mtp_base", [
    ("0x6020", "Mac14,9", 0x10020000000),   # M2 Pro 14" (unlisted in legacy dicts)
    ("0x8112", "Mac14,3", 0x900000000),     # M2 Mac mini / 8 GiB RAM [0x800000000, 0xA00000000)
    ("0x6032", "Mac15,14", 0x10100000000),  # M3 Ultra Mac Studio desktop (unlisted)
    ("0x8140", "Mac17,5", 0x10100000000),   # A18 Pro MacBook Neo (unlisted)
    ("0x6051", "Mac17,6", 0x10100000000),   # M5 Max Sotra C (unlisted)
])
def test_generic_tokens_plan_offline_for_unlisted_macs(tmp_path, chip_hex, model, expected_mtp_base):
    extra = {}
    if chip_hex == "0x6051":
        extra["guest_compatibility"] = "absent-pmuv3-undef"
    plan = windows.plan_profile(write_profile(
        tmp_path, chip_hex, model,
        usb="passthrough-adt",
        mtp="rtkit-handoff",
        cpufreq="boot-dvfs",
        unified_display="direct-dcp-gpu",
        pcie="passthrough-handoff",
        n1="auto",
        nested_el2=True,
        **extra,
    ))
    assert plan.usb == "passthrough-adt"
    assert plan.mtp == "rtkit-handoff"
    assert plan.cpufreq == "boot-dvfs"
    assert plan.unified_display == "direct-dcp-gpu"
    assert plan.pcie == "passthrough-handoff"
    assert plan.n1 == "auto"
    assert plan.nested_el2 is True
    assert {"name": "aura-mtp-handoff", "base": expected_mtp_base,
            "size": windows.MTP_RESERVED_SIZE} in plan.reserved_memory
    if chip_hex == "0x8112":
        # T8112 8 GiB RAM spans [0x800000000, 0xA00000000); MTP sits below Mu's 0x920000000 ADT.
        assert 0x800000000 <= expected_mtp_base
        assert expected_mtp_base + windows.MTP_RESERVED_SIZE <= 0x920000000
        assert expected_mtp_base + windows.MTP_RESERVED_SIZE <= 0xA00000000
    if chip_hex == "0x6051":
        assert plan.guest_compatibility == "t8142-experimental"


def test_live_generic_resolution_for_laptop_desktop_and_n1_auto(tmp_path):
    # M2 Pro laptop with /arm-io/mtp: keeps rtkit-handoff, disables n1/pcie cleanly.
    plan_m2 = windows.plan_profile(write_profile(
        tmp_path, "0x6020", "Mac14,9",
        usb="passthrough-adt", mtp="rtkit-handoff", cpufreq="boot-dvfs",
        unified_display="direct-dcp-gpu", pcie="passthrough-handoff", n1="auto"))
    adt_m2 = make_synthetic_adt(0x6020, "Mac14,9", board_id=0x04, has_mtp=True, has_centauri=False)
    resolved_m2 = windows.resolve_generic_plan(plan_m2, adt_m2)
    assert resolved_m2.mtp == "rtkit-handoff"
    assert any(r["name"] == "aura-mtp-handoff" for r in resolved_m2.reserved_memory)
    assert resolved_m2.n1 == "disabled"
    assert resolved_m2.pcie == "disabled"
    assert resolved_m2.usb == "passthrough-adt"

    # Desktop (M2 Mac mini / M3 Ultra) without /arm-io/mtp: skips MTP & drops reservation.
    plan_desk = windows.plan_profile(write_profile(
        tmp_path, "0x6032", "Mac15,14",
        usb="passthrough-adt", mtp="rtkit-handoff", cpufreq="boot-dvfs",
        unified_display="direct-dcp-gpu", pcie="passthrough-handoff", n1="auto"))
    adt_desk = make_synthetic_adt(0x6032, "Mac15,14", board_id=0x04, has_mtp=False)
    resolved_desk = windows.resolve_generic_plan(plan_desk, adt_desk)
    assert resolved_desk.mtp == "disabled"
    assert not any(r["name"] == "aura-mtp-handoff" for r in resolved_desk.reserved_memory)
    assert resolved_desk.n1 == "disabled"
    assert resolved_desk.pcie == "disabled"

    # n1: "auto" on J813 WITH centauri-alpha/control -> j813-v1; on J704 Broadcom -> disabled!
    plan_j813 = windows.plan_profile(write_profile(tmp_path, "0x8142", "Mac17,3", n1="auto"))
    adt_j813 = make_synthetic_adt(0x8142, "Mac17,3", board_id=0x24, has_centauri=True)
    assert windows.resolve_generic_plan(plan_j813, adt_j813).n1 == "j813-v1"
    adt_j813_no_n1 = make_synthetic_adt(0x8142, "Mac17,3", board_id=0x24, has_centauri=False)
    assert windows.resolve_generic_plan(plan_j813, adt_j813_no_n1).n1 == "disabled"

    plan_j704 = windows.plan_profile(write_profile(tmp_path, "0x8142", "Mac17,2", n1="auto"))
    adt_j704 = make_synthetic_adt(0x8142, "Mac17,2", board_id=0x22, has_centauri=False)
    assert windows.resolve_generic_plan(plan_j704, adt_j704).n1 == "disabled"


def j416s_usb_guest(tmp_path):
    from construct import Container
    from aura.adt import load_adt
    from aura.hv import HV
    from aura.proxy import IODEV

    plan = windows.plan_profile(write_profile(tmp_path, "0x6020", "Mac14,10", usb="j416s-xhc1-v1"))
    hv = HV(None, None, SimpleNamespace(ba=SimpleNamespace()), windows=True)
    hv.adt = make_synthetic_adt(0x6020, "Mac14,10", board_id=6)
    arm = hv.adt["/arm-io"]
    drd = arm.create_node("usb-drd1")
    drd.reg = [Container(addr=addr, size=size) for addr, size in (
        (0xb02280000, 0x10000), (0, 0), (0, 0), (0xb02a84000, 0x4000))]
    drd.interrupts = (1274,)
    arm.create_node("dart-usb1").reg = [
        Container(addr=addr, size=0x4000) for addr in (0xb02f00000, 0xb02f80000)]
    arm.create_node("atc-phy1").reg = [
        Container(addr=addr, size=size) for addr, size in (
            (0xb02a90000, 0x4000), (0xb00000000, 0x4000), (0, 0),
            (0xb03000000, 0x4c000))]
    for name in ("usb-drd2", "dart-usb2", "atc-phy2", "acio2"):
        arm.create_node(name)
    hv.iodev = IODEV.USB0
    hv.emulate_sprr = False
    hv.windows_usb = plan.usb
    hv.adt = load_adt(hv.adt.build())
    return hv


def test_j416s_xhc1_is_explicit_and_exclusive(tmp_path):
    from aura.adt import load_adt
    from aura.windows_usb_t6020 import prepare_j416s_usb_handoff

    for usb in ("disabled", "passthrough-adt"):
        plan = windows.plan_profile(write_profile(tmp_path, "0x6020", "Mac14,10", usb=usb))
        assert plan.usb != "j416s-xhc1-v1"
    with pytest.raises(ValueError, match="requires T6020"):
        windows.plan_profile(write_profile(tmp_path, "0x6020", "Mac14,9", usb="j416s-xhc1-v1"))
    hv = j416s_usb_guest(tmp_path)
    hv.adt["/arm-io/usb-drd1"].interrupts = (1274,)
    hv.setup_adt()
    guest = load_adt(hv.adt.build())
    for name in ("usb-drd", "dart-usb", "atc-phy"):
        assert [i for i in range(3) if f"/arm-io/{name}{i}" in guest] == [1]
    assert "/arm-io/acio0" not in guest and "/arm-io/acio2" not in guest
    assert windows.USB_DISABLED_PROPERTY not in guest["/chosen"]._properties
    maps = []
    hv.map_hw = lambda *args: maps.append(args)
    hv.u.adt = guest
    # No Type-C controller: USB 2 still needs the alias and its power domains.
    powered = []
    hv.u.proxy = SimpleNamespace(pmgr_adt_power_enable=lambda path: powered.append(path) or 0)
    prepare_j416s_usb_handoff(hv)
    assert powered == ["/arm-io/atc-phy1", "/arm-io/dart-usb1", "/arm-io/usb-drd1"]
    assert maps == [(0x60000000, 0xb02280000, 0x10000)]
    hv.u.ba = SimpleNamespace(phys_base=0x800000000, mem_size_actual=0x400000000)
    hv.u.inst = lambda _insn: None
    hv.print_tracer = SimpleNamespace(log_file=None)
    hv.pt_update()
    for ipa in (0x60000000, 0x6000c000):
        assert any("XHC1" in reason for reason in hv.xfer_doorbell_conflicts(ipa))
    assert not hv.xfer_doorbell_conflicts(0x60010000)
    assert len(maps) == 1


def test_j416s_setup_reads_properties_as_load_adt_decodes_them(tmp_path):
    from unittest import mock

    from aura import windows_usb_t6020 as usb
    from aura.adt import load_adt

    hv = j416s_usb_guest(tmp_path)
    phy = hv.adt["/arm-io/atc-phy1"]
    names = [name for name, _ in (*usb.COMMON, *usb.LANE_USB[0], *usb.LANE_USB[1], *usb.LANE_DPTX)]
    for count, name in enumerate([*names, "tunable_ATC0AXI2AF"], 1):
        # 12 to 48 byte tables, offset 0 and a zero last byte included.
        # Attribute access would turn the underscores into dashes.
        phy._properties[name] = b"".join(
            struct.pack("<III", 32 << 24 | 4 * i, 0xff, i) for i in range(count % 4 + 1))
    hpm = hv.adt["/arm-io"].create_node("i2c0").create_node("hpmBusManager").create_node("hpm1")
    setattr(hpm, "hpm-iic-addr", 0x3f)
    raw = hv.adt.build()
    assert b"\x04\0\0\0\x3f\0\0\0" in raw  # a 4 byte property
    tree = load_adt(raw)

    for swapped in (False, True):
        axi, core = usb.collect(tree["/arm-io/atc-phy1"], swapped)
        assert axi[0] == (0, 0xff, 0) and len(core) > 8
    u = SimpleNamespace(adt=tree, proxy=SimpleNamespace(pmgr_adt_power_enable=lambda _path: 0))
    with mock.patch("aura.hw.i2c.I2C") as bus:
        bus.return_value.read_reg.return_value = b"\x04\x11\0\0\0"
        assert usb.plug_status(u) == 0x11
        bus.return_value.read_reg.assert_called_once_with(0x3f, 0x1a, 5)


@pytest.mark.parametrize("bad", [
    "proxy", "board", "missing-board", "irq", "dart", "phy", "axi", "span", "empty-dart", "empty-phy"])
def test_j416s_refuses_bad_usb_layout_before_pruning(tmp_path, bad):
    from aura.proxy import IODEV

    hv = j416s_usb_guest(tmp_path)
    if bad == "proxy":
        hv.iodev = IODEV.USB1
    elif bad == "board":
        hv.adt["/chosen"].board_id = 4
    elif bad == "missing-board":
        del hv.adt["/chosen"]._properties["board-id"]
    elif bad == "axi":
        hv.adt["/arm-io/atc-phy1"].reg[1].addr += 0x4000
    elif bad == "span":
        hv.adt["/arm-io/atc-phy1"].reg[1].size = 0x3fff
    elif bad == "irq":
        hv.adt["/arm-io/usb-drd1"].interrupts = [1292]
    elif bad == "dart":
        del hv.adt["/arm-io/dart-usb1"]
    elif bad.startswith("empty-"):
        node = {"empty-dart": "dart-usb1", "empty-phy": "atc-phy1"}[bad]
        hv.adt["/arm-io/" + node]._properties["reg"] = None
    else:
        hv.adt["/arm-io/atc-phy1"].reg[3].size = 0x1000
    with pytest.raises(ValueError, match="J416s XHC1"):
        hv.setup_adt()
    assert "/arm-io/usb-drd0" in hv.adt and "/arm-io/usb-drd2" in hv.adt


def test_setup_adt_generic_usb4_split_and_unified_display():
    pytest.importorskip("serial")
    from aura.adt import load_adt
    from aura.hv import HV
    from aura.proxy import IODEV

    # M2 Pro with acio0 + atc-phy0 and generic usb="passthrough-adt" shares USB4 on proxy port 0.
    hv = HV(None, None, SimpleNamespace(ba=SimpleNamespace()), windows=True)
    hv.adt = make_synthetic_adt(0x6020, "Mac14,9", has_mtp=True, has_acio0=True, has_atc_phy0=True)
    hv.iodev = IODEV.USB0
    hv.emulate_sprr = False
    hv.windows_usb = "passthrough-adt"
    hv.windows_mtp = "rtkit-handoff"
    hv.windows_cpufreq = "boot-dvfs"
    hv.windows_unified_display = "direct-dcp-gpu"
    hv.setup_adt()
    parsed = load_adt(hv.adt.build())
    assert parsed["/chosen"]._properties.get("aura,proxy-usb4-port-mask") == 1
    assert parsed["/chosen"]._properties.get(windows.UNIFIED_DISPLAY_PROPERTY) == 1
    assert "/arm-io/acio0" in parsed and "/arm-io/atc-phy0" in parsed
    assert "/arm-io/usb-drd0" not in parsed

    # T8140 without acio0 does NOT publish aura,proxy-usb4-port-mask and strips atc-phy0.
    hv_neo = HV(None, None, SimpleNamespace(ba=SimpleNamespace()), windows=True)
    hv_neo.adt = make_synthetic_adt(0x8140, "Mac17,5", has_mtp=True, has_acio0=False, has_atc_phy0=True)
    hv_neo.iodev = IODEV.USB0
    hv_neo.emulate_sprr = False
    hv_neo.windows_usb = "passthrough-adt"
    hv_neo.setup_adt()
    parsed_neo = load_adt(hv_neo.adt.build())
    assert "aura,proxy-usb4-port-mask" not in parsed_neo["/chosen"]._properties
    assert "/arm-io/atc-phy0" not in parsed_neo
