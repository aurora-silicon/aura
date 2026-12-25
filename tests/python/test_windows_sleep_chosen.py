# SPDX-License-Identifier: MIT
"""The sleep contract aura publishes to Mu in /chosen (src/payload.c, src/hv/windows/hv.c).

aura,windows-psci-suspend-v1 says this aura answers PSCI CPU_SUSPEND, so Mu may
describe _LPI states that call it.  aura,windows-s0ix-v1 is the winsleep=
opt-in: Mu then sets the FADT LOW_POWER_S0_IDLE_CAPABLE flag.  Both are
published on the standalone Mu boot of every chip.  Source rules; nothing here touches hardware.
"""

from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def test_winsleep_is_an_esp_stage2_windows_var():
    payload = (REPO / "src/payload.c").read_text()
    names = payload[payload.index("config_names[] = {"):]
    names = names[:names.index("};")]
    guarded = re.search(r"#if defined\(AURA_WINDOWS\) && defined\(ESP_STAGE2\)(.*?)#endif", names, re.S)
    assert guarded and '"winsleep="' in guarded.group(1)
    assert names.count('"winsleep="') == 1


def test_winsleep_goes_through_the_tested_parser():
    payload = no_comments((REPO / "src/payload.c").read_text())
    m = re.search(r'IS_VAR\("winsleep="\)\)\s*\{\s*(.*?)\n\s*\}', payload, re.S)
    assert m
    # which values count is tested on the parser itself (test_windows_s2r.py)
    assert m.group(1).split("\n")[0] == "hv_s2r_set_mode(hv_s2r_parse_mode(val));"


def test_standalone_publishes_the_unified_sleep_contract():
    hv = (REPO / "src/hv/windows/hv.c").read_text()
    assert '#define HV_WINDOWS_PSCI_SUSPEND_PROPERTY "aura,windows-psci-suspend-v1"' in hv
    assert '#define HV_WINDOWS_S0IX_PROPERTY         "aura,windows-s0ix-v1"' in hv
    code = no_comments(hv)
    fn = code[code.index("int hv_boot_windows_mu_standalone(void *mu_image, size_t mu_size)"):]
    fn = fn[:fn.index("\n}\n")]
    t8142 = fn[fn.index("if (chip_id == T8142) {"):fn.index("} else if (chip_id == T8152) {")]
    assert "HV_WINDOWS_PSCI_SUSPEND_PROPERTY" not in t8142
    assert "HV_WINDOWS_S0IX_PROPERTY" not in t8142
    psci = fn.index("HV_WINDOWS_PSCI_SUSPEND_PROPERTY")
    gate = fn.index("if (hv_s2r_standby_wanted()) {")
    s0ix = fn.index("HV_WINDOWS_S0IX_PROPERTY")
    assert fn.index("} else if (chip_id == T8152) {") < psci < gate < s0ix
