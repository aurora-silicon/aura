# SPDX-License-Identifier: MIT
"""The end of a standalone Windows session (src/hv/windows/hv.c): source rules, nothing here
touches hardware."""

from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]


def code(path):
    text = re.sub(r"/\*.*?\*/", "", (REPO / path).read_text(), flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def body(text, start):
    head = text.index(start)
    return text[head:text.index("\n}\n", head)]


def in_order(text, items):
    at = 0
    for item in items:
        at = text.index(item, at) + len(item)


HV = code("src/hv/windows/hv.c")


def define(text, name):
    return int(re.search(rf"#define {name}\s+(\d+)", text).group(1))


def test_nvme_close_has_its_own_watchdog_budget():
    nvme = code("src/nvme.c")
    ahci = code("src/hv/windows/hv_ahci_nvme.c")
    lock = int(re.search(r"#define LOCK_WAIT_US\s+(\d+)", ahci).group(1)) // 1000000
    flush = int(re.search(r"#define NVME_WRITE_TIMEOUT\s+(\d+)", nvme).group(1)) // 1000000
    # lock, flush, two queue commands, two CC.SHN waits, the guest's CC.SHN
    worst = lock + flush + 2 + 2 * 5 + 5
    budget = define(HV, "HV_WINDOWS_RESTART_NVME_S")
    assert worst < budget <= 178
    fn = body(HV, "static void hv_windows_standalone_restart(void)")
    in_order(fn, ["wdt_arm_backstop(HV_WINDOWS_RESTART_BACKSTOP_S)",
                  "wdt_arm_backstop(HV_WINDOWS_RESTART_NVME_S)",
                  "hv_guest_nvme_reset_close()", "hv_ahci_nvme_reset_close()",
                  "wdt_arm_backstop(own_nvme_down ?", "SMC_MBSE_PHRA"])


def test_every_exit_step_has_its_own_note():
    head = code("src/pmu_counter.h")
    steps = re.findall(r"#define (PMU_WIN_\w+)\s+(0x[0-9a-f]{2})\b", head)
    assert len({v for _, v in steps}) == len(steps) >= 13
    for name, _ in steps:
        if name == "PMU_WIN_START_STORAGE":
            in_order(code("src/payload.c"), [name, "nvme_shutdown()",
                                             "hv_boot_windows_mu_standalone(mu_img,"])
            continue
        assert HV.count(name) >= 1, name
    fn = body(HV, "static void hv_windows_standalone_power_off(void)")
    in_order(fn, ["PMU_WIN_OFF)", "hv_ahci_nvme_reset_close()", "PMU_WIN_OFF_NVME",
                  "smc_init_adopt_timed(", "PMU_WIN_OFF_NO_SMC", "SMC_MBSE_OFFW", "PMU_WIN_OFF1",
                  "SMC_MBSE_OFF1", "PMU_WIN_OFF_FAILED"])
    fn = body(HV, "void hv_windows_system_exit(bool reset)")
    # the PMU note comes after the sleep state is gone: its SPMI bus may be off while it is armed
    in_order(fn, ["hv_s2r_soc_disarm();", "hv_sleep_is_prepared()", "standalone_mu_active",
                  "PMU_WIN_OFF_CALL", "hv_exit_guest()"])
