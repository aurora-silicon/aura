# SPDX-License-Identifier: MIT
"""The end of a standalone Windows session (src/hv/windows/hv.c): source rules, nothing here
touches hardware."""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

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
    flush = int(re.search(r"#define NVME_WRITE_TIMEOUT\s+(\d+)", nvme).group(1)) // 1000000
    # the lock, flush, queue commands, CC.SHN waits, and the guest's CC.SHN and CC.EN
    worst = 12 + flush + 2 + 2 * 5 + 2 * 5
    budget = define(HV, "HV_WINDOWS_RESTART_NVME_S")
    assert worst < budget <= 178
    fn = body(HV, "static void hv_windows_standalone_restart(void)")
    in_order(fn, ["wdt_arm_backstop(HV_WINDOWS_RESTART_BACKSTOP_S)",
                  "wdt_arm_backstop(HV_WINDOWS_RESTART_NVME_S)",
                  "hv_guest_nvme_reset_close()",
                  "wdt_arm_backstop(own_nvme_down ?", "SMC_MBSE_PHRA"])


def test_a_power_off_is_bounded_like_a_restart():
    fn = body(HV, "static void hv_windows_standalone_power_off(void)")
    # tightened once the disk is closed
    in_order(fn, ["PMU_WIN_OFF)", "nvme_shutdown()", "hv_guest_nvme_reset_close()",
                  "wdt_arm_backstop(nvme_down ? HV_WINDOWS_RESTART_BACKSTOP_S : "
                  "HV_WINDOWS_RESTART_NVME_S)", "if (!nvme_down)", "SMC_MBSE_OFF1"])


def test_the_watchdog_runs_before_the_first_step_of_any_end():
    fn = body(HV, "static void __attribute__((noreturn)) hv_windows_standalone_end(int status)")
    first = re.findall(r"^    (\S.*)$", fn, re.M)[:2]
    assert first == ["wdt_arm_backstop(HV_WINDOWS_RESTART_NVME_S);", "reboot_set_guest_restart();"]
    in_order(fn, ["reboot_set_guest_restart()", "hv_sleep_ctl(", "hv_windows_standalone_restart()",
                  "hv_windows_standalone_power_off()"])


STATUS = """
#include <stdbool.h>
%s
}
int main(void)
{
    /* standalone: the guest's own end stands, whatever did not stop in time */
    if (hv_session_status(0, 1, true) != 1 || hv_session_status(-1, 1, true) != 1 ||
        hv_session_status(0, 2, true) != 2 || hv_session_status(-1, 2, true) != 2)
        return 1;
    /* no such end: an error stays an error */
    if (hv_session_status(-1, 0, true) != -1 || hv_session_status(-1, -1, true) != -1 ||
        hv_session_status(0, 0, true) != 0 || hv_session_status(0, 3, true) != 3)
        return 2;
    /* a host has to know that something still runs */
    if (hv_session_status(-1, 1, false) != -1 || hv_session_status(-1, 2, false) != -1 ||
        hv_session_status(0, 1, false) != 1 || hv_session_status(0, 2, false) != 2)
        return 3;
    return 0;
}
"""


def test_a_late_cpu_does_not_turn_a_power_off_into_a_restart(tmp_path):
    (tmp_path / "s.c").write_text(STATUS % body(HV, "static int hv_session_status("))
    subprocess.run([*host_cc(), "-Wall", "-Werror", "-o", tmp_path / "s", tmp_path / "s.c"],
                   check=True)
    assert subprocess.run([tmp_path / "s"]).returncode == 0
    fn = body(HV, "static int hv_start_session(void *entry, u64 regs[4])\n{")
    in_order(fn, ["hv_join_cpus()", "hv_windows_mtp_stop()", "return hv_session_status("])


def test_every_exit_step_has_its_own_note():
    head = code("src/pmu_counter.h")
    steps = re.findall(r"#define (PMU_WIN_\w+)\s+(0x[0-9a-f]{2})\b", head)
    assert len({v for _, v in steps}) == len(steps) >= 13
    for name, _ in steps:
        if name == "PMU_WIN_START_STORAGE":
            in_order(code("src/payload.c"), [name, "hv_nvme_shutdown_for_guest()",
                                             "hv_boot_windows_mu_standalone("])
            continue
        assert HV.count(name) >= 1, name
    fn = body(HV, "static void hv_windows_standalone_power_off(void)")
    in_order(fn, ["PMU_WIN_OFF)", "hv_guest_nvme_reset_close()", "PMU_WIN_OFF_NVME",
                  "smc_init_adopt_timed(", "PMU_WIN_OFF_NO_SMC", "SMC_MBSE_OFFW", "PMU_WIN_OFF1",
                  "SMC_MBSE_OFF1", "PMU_WIN_OFF_FAILED"])
    fn = body(HV, "void hv_windows_system_exit(bool reset)")
    # the PMU note comes after the sleep state is gone: its SPMI bus may be off while it is armed
    in_order(fn, ["hv_s2r_soc_disarm();", "hv_sleep_is_prepared()", "standalone_mu_active",
                  "PMU_WIN_OFF_CALL", "hv_exit_guest()"])
