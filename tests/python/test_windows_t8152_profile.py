# SPDX-License-Identifier: GPL-2.0-only
"""Host checks of the unified T8152 (M6) Windows launch rules in proxyclient/aura/windows.py.

Synthetic values only: no ADT, boot_args or address from a real machine.
"""

import hashlib
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "proxyclient"))

from aura import windows  # noqa: E402

CAPS_BASE = 0x4157494E00017FFF
CAPS2_NONE = windows.CAPS2_MAGIC
CAPS2_GIC = windows.CAPS2_MAGIC | windows.CAPS2_T8152_GIC_TRAPALL
CAPS2_ALL = CAPS2_GIC | windows.CAPS2_NESTED_EL2


def write_profile(tmp_path, **fields):
    fd = tmp_path / "mu.fd"
    fd.write_bytes(bytes(range(256)) * 64)
    profile = {"schema": "aura.windows.boot.v1", "name": "t8152-fixture",
               "target": {"chip_id": "0x8152", "model": "Mac18,1"},
               "mu": {"path": fd.name, "sha256": hashlib.sha256(fd.read_bytes()).hexdigest(),
                      "entry_offset": "0x0"},
               "framebuffer": "bgra-shadow"}
    profile.update(fields)
    for key in [k for k, v in profile.items() if v is None]:
        del profile[key]
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(profile))
    return path


def test_t8152_unified_profile_defaults_and_tokens(tmp_path):
    plan = windows.plan_profile(write_profile(tmp_path))
    assert plan.gic_cpuif == "software"
    assert plan.on_reset == "stay"
    assert plan.on_poweroff == "stay"
    assert plan.nested_el2 is False

    plan = windows.plan_profile(write_profile(
        tmp_path, on_reset="reboot", usb="passthrough-adt", mtp="rtkit-handoff",
        cpufreq="boot-dvfs", unified_display="direct-dcp-gpu",
        guest_compatibility="absent-pmuv3-undef", nested_el2=True, n1="auto",
        reserved_memory=[{"name": "diag", "from_ram_top": "0x10000000", "size": "0x10000"}]))
    assert plan.on_reset == "reboot"
    assert plan.gic_cpuif == "software"
    assert plan.guest_compatibility == "t8152-pmu-undef"
    assert plan.nested_el2 is True
    assert plan.n1 == "auto"
    assert any(r["name"] == "aura-mtp-handoff" for r in plan.reserved_memory)


@pytest.mark.parametrize("fields, message", [
    ({"guest_ram": {"base": "0x10040000000", "top": "0x10080000000"}}, "unknown Windows profile field"),
    ({"ipi": "fast"}, "unknown Windows profile field"),
    ({"wfi": "poll"}, "unknown Windows profile field"),
    ({"on_reset": "now"}, "on_reset must be"),
    ({"gic_cpuif": "hardware"}, "gic_cpuif must be"),
    ({"gic_cpuif": "carrier"}, "GIC_CPUIF_UNDEF"),
    ({"guest_compatibility": "t8142-experimental"}, "requires chip 0x8142"),
    ({"guest_compatibility": "all"}, "unsupported guest compatibility"),
])
def test_t8152_profile_refusals(tmp_path, fields, message):
    with pytest.raises(ValueError, match=message):
        windows.plan_profile(write_profile(tmp_path, **fields))


def test_t8152_profile_takes_the_pmu_undef_recovery(tmp_path):
    plan = windows.plan_profile(write_profile(tmp_path, guest_compatibility="t8152-pmu-undef"))
    assert plan.guest_compatibility == "t8152-pmu-undef"
    assert windows.plan_profile(write_profile(tmp_path)).guest_compatibility == "none"
    with pytest.raises(ValueError, match="requires chip 0x8152"):
        windows.plan_profile(write_profile(tmp_path, guest_compatibility="t8152-pmu-undef",
                                           target={"chip_id": "0x8142", "model": "Mac17,3"}))


def test_t8152_capabilities_require_trapped_software_gic():
    with pytest.raises(ValueError, match="trapped software GIC CPU interface"):
        windows.validate_capabilities(CAPS_BASE, "bgra-shadow", t8152=True, caps2=CAPS2_NONE)
    with pytest.raises(ValueError, match="trapped software GIC CPU interface"):
        windows.validate_capabilities(CAPS_BASE, gic_cpuif="software", caps2=CAPS2_NONE)
    with pytest.raises(ValueError, match="GIC_CPUIF_UNDEF"):
        windows.validate_capabilities(CAPS_BASE, "bgra-shadow", t8152=True, gic_cpuif="carrier",
                                      caps2=CAPS2_GIC)
    with pytest.raises(ValueError, match="FEAT_NV2"):
        windows.validate_capabilities(CAPS_BASE, "bgra-shadow", t8152=True, nested_el2=True,
                                      caps2=CAPS2_GIC)
    assert windows.validate_capabilities(CAPS_BASE, "bgra-shadow", t8152=True,
                                         gic_cpuif="software", caps2=CAPS2_GIC) == 0x7FFF
    assert windows.validate_capabilities(CAPS_BASE, "bgra-shadow", t8152=True, nested_el2=True,
                                         caps2=CAPS2_ALL) == 0x7FFF
    # Non-T8152 without software GIC stays valid without CAPS2.
    windows.validate_capabilities(CAPS_BASE, "bgra-shadow")


def test_system_reset_shuts_nvme_down_first():
    calls = []
    proxy = SimpleNamespace(nvme_shutdown=lambda: calls.append("nvme_shutdown"),
                            reboot=lambda: calls.append("reboot"))
    windows.windows_system_reset(proxy)
    assert calls == ["nvme_shutdown", "reboot"]

    def failing():
        calls.append("nvme_shutdown-failed")
        raise RuntimeError("S_ERROR")
    calls.clear()
    proxy.nvme_shutdown = failing
    with pytest.raises(RuntimeError):
        windows.windows_system_reset(proxy)
    assert calls == ["nvme_shutdown-failed"]


def test_c_and_python_agree_on_abi():
    import re
    proxy_c = (REPO / "src/proxy.c").read_text()
    hv_h = (REPO / "src/hv/windows/hv.h").read_text()
    assert "0x4157494e0001ffffULL" in proxy_c
    assert re.search(r"HV_WINDOWS_CAPS2_T8152_GIC_TRAPALL\s+BIT\(12\)", hv_h)
    assert re.search(r"HV_WINDOWS_CAPS2_NESTED_EL2\s+BIT\(13\)", hv_h)
    assert windows.CAPS2_T8152_GIC_TRAPALL == 1 << 12
    assert windows.CAPS2_NESTED_EL2 == 1 << 13
    assert re.search(r"HV_WINDOWS_GUEST_COMPAT\s+BIT\(0\)", hv_h) and windows.CONFIG_GUEST_COMPAT == 1 << 0
    assert re.search(r"HV_WINDOWS_NESTED_EL2\s+BIT\(7\)", hv_h) and windows.CONFIG_NESTED_EL2 == 1 << 7
    assert re.search(r"HV_WINDOWS_SOFT_GIC_TRAPALL\s+BIT\(8\)", hv_h) and windows.CONFIG_SOFT_GIC_TRAPALL == 1 << 8
