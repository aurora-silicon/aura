# SPDX-License-Identifier: MIT
"""PSCI CPU_SUSPEND for the Windows guest (src/hv/windows/hv_psci.c).

Windows idles a CPU through its ACPI _LPI states, which name PSCI CPU_SUSPEND
power_state values.  aura powers nothing down: a valid request is held as the
same EL2 idle wait as a trapped guest WFI and returns SUCCESS.  The
power_state checks are compiled from hv_psci_suspend.h; the rest are source
rules for the parts that only run at EL2.  Nothing here touches hardware.
"""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include "hv_psci_suspend.h"

int main(void)
{
    /* valid: StateID is free, StateType either way, levels 0..2 */
    static const unsigned long long ok[] = {
        0x00000000ULL, 0x0000ffffULL, 0x00010000ULL, 0x01000000ULL, 0x01010000ULL,
        0x02010000ULL, 0x0201ffffULL,
        /* a 64-bit caller's upper x1 bits are not part of power_state */
        0xffffffff00010000ULL,
    };
    static const unsigned long long bad[] = {
        0x00020000ULL, 0x00800000ULL, 0x03000000ULL, 0x03010000ULL, 0x04000000ULL,
        0x80000000ULL, 0x40010000ULL, 0xfcfe0000ULL,
    };
    for (unsigned i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
        assert(hv_psci_suspend_check(ok[i]) == 0);
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
        assert(hv_psci_suspend_check(bad[i]) == -2);

    assert(!hv_psci_suspend_is_powerdown(0x01000000ULL));
    assert(hv_psci_suspend_is_powerdown(0x00010000ULL));
    assert(hv_psci_suspend_is_powerdown(0x01010000ULL));

    assert(hv_psci_is_cpu_suspend(0x84000001ULL));
    assert(hv_psci_is_cpu_suspend(0xc4000001ULL));
    assert(!hv_psci_is_cpu_suspend(0x84000002ULL));
    assert(!hv_psci_is_cpu_suspend(0xc4000003ULL));
    assert(!hv_psci_is_cpu_suspend(0x1c4000001ULL));

    assert(HV_PSCI_SUSPEND_FEATURES == 0);

    /* The first-seen record: a key per (power_state, entry looks usable), never 0. */
    unsigned long long k1 = hv_psci_suspend_seen_key(0x00010000ULL, 0x80001000ULL);
    unsigned long long k2 = hv_psci_suspend_seen_key(0x00010000ULL, 0);
    unsigned long long k3 = hv_psci_suspend_seen_key(0x00010000ULL, 0x80001002ULL);
    unsigned long long k4 = hv_psci_suspend_seen_key(0xffffffff00010000ULL, 0x80001000ULL);
    assert(k1 && k2 && k1 != k2 && k2 == k3 && k1 == k4);
    assert(hv_psci_suspend_seen_key(0, 0) != 0);

    unsigned long long slots[HV_PSCI_SUSPEND_SEEN_SLOTS] = {0};
    assert(hv_psci_suspend_note(slots, k1) == 1); /* new: print once */
    assert(hv_psci_suspend_note(slots, k1) == 0); /* seen: quiet */
    assert(hv_psci_suspend_note(slots, k2) == 1);
    assert(hv_psci_suspend_note(slots, k2) == 0 && hv_psci_suspend_note(slots, k1) == 0);
    /* bounded: once full, nothing new is recorded or printed */
    for (unsigned i = 2; i < HV_PSCI_SUSPEND_SEEN_SLOTS; i++)
        assert(hv_psci_suspend_note(slots, hv_psci_suspend_seen_key(0x02010000ULL + i, 0)) == 1);
    assert(hv_psci_suspend_note(slots, hv_psci_suspend_seen_key(0x0201ffffULL, 0)) == 0);
    assert(hv_psci_suspend_note(slots, k1) == 0);
    puts("ok");
    return 0;
}
"""


def body(text, signature):
    start = text.index(signature)
    start = text.index("{", start)
    depth = 0
    for i in range(start, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return text[start:i + 1]
    raise AssertionError(f"unterminated body for {signature}")


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def test_power_state_checks(tmp_path):
    src = tmp_path / "psci_suspend.c"
    exe = tmp_path / "psci_suspend"
    src.write_text(HARNESS)
    subprocess.run([*host_cc(), "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(WIN),
                    str(src), "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
    assert out.stdout.strip() == "ok"


def test_cpu_suspend_ids_match_hv_psci_h():
    psci_h = (WIN / "hv_psci.h").read_text()
    ids = dict(re.findall(r"#define\s+(PSCI_SUSPEND_CPU_ARM(?:32|64)_FUNCTION_ID)\s+(0x[0-9A-Fa-f]+)",
                          psci_h))
    assert int(ids["PSCI_SUSPEND_CPU_ARM32_FUNCTION_ID"], 16) == 0x84000001
    assert int(ids["PSCI_SUSPEND_CPU_ARM64_FUNCTION_ID"], 16) == 0xC4000001


def test_suspend_waits_like_a_guest_wfi():
    psci = (WIN / "hv_psci.c").read_text()
    fn = no_comments(body(psci, "int hv_psci_suspend_cpu(uint64_t power_state"))
    assert "hv_psci_suspend_check(power_state)" in fn
    assert "PSCI_STATUS_INVALID_PARAMETERS" in fn
    assert "hv_guest_idle_wait();" in fn
    assert "PSCI_STATUS_SUCCESS" in fn
    # A WFI at EL2 can return with the general-purpose registers cleared (hv_init()).  The only
    # wait allowed is the shared one, which ends in cpu_wfi_stateless().
    assert not re.search(r"\bwfi\b", fn.replace("hv_guest_idle_wait", ""))

    exc = (WIN / "hv_exc.c").read_text()
    wait = no_comments(body(exc, "void hv_guest_idle_wait(void)"))
    assert "cpu_wfi_stateless();" in wait
    assert "hv_arm_wfi_wake();" in wait
    assert not re.search(r'asm[^;]*"\s*wfi', wait)
    wfx = no_comments(body(exc, "static bool hv_handle_wfx(struct exc_info *ctx)"))
    assert "hv_guest_idle_wait();" in wfx


def test_dispatch_and_features_cover_both_conventions():
    psci = (WIN / "hv_psci.c").read_text()
    smc = no_comments(body(psci, "bool hv_handle_psci_smc(struct exc_info *ctx)"))
    assert re.search(r"case PSCI_SUSPEND_CPU_ARM32_FUNCTION_ID:\s*"
                     r"case PSCI_SUSPEND_CPU_ARM64_FUNCTION_ID:\s*"
                     r"result = hv_psci_suspend_cpu\(a1, a2, a3\);", smc)
    feat = no_comments(body(psci, "int hv_psci_features(unsigned int function_id)"))
    assert re.search(r"case PSCI_SUSPEND_CPU_ARM32_FUNCTION_ID:\s*"
                     r"case PSCI_SUSPEND_CPU_ARM64_FUNCTION_ID:\s*"
                     r"return HV_PSCI_SUSPEND_FEATURES;", feat)


def test_cpu_suspend_is_not_logged_per_call():
    sysreg = no_comments((WIN / "hv_exc_sysreg.c").read_text())
    smc = body(sysreg, "bool hv_handle_smc(struct exc_info *ctx)")
    assert re.search(r"if \(!hv_psci_is_cpu_suspend\(ctx->regs\[0\]\)\)\s*printf\(\"PSCI SMC DEBUG",
                     smc)


def test_first_seen_states_are_logged_once_without_changing_the_wait():
    """S2R evidence: which power_state values Windows sends, and whether it passes a usable
    entry point, logged once per new value.  The check, the wait and the result are as before."""
    psci = no_comments((WIN / "hv_psci.c").read_text())
    fn = body(psci, "int hv_psci_suspend_cpu(uint64_t power_state")
    i_check = fn.index("hv_psci_suspend_check(power_state)")
    i_note = fn.index("hv_psci_suspend_note(hv_psci_suspend_seen,")
    i_wait = fn.index("hv_guest_idle_wait();")
    assert i_check < i_note < i_wait
    assert fn.count("printf(") == 1
    assert re.search(r"if \(hv_psci_suspend_note\([^;]*\)\)\s*printf\(", fn)
    assert "return PSCI_STATUS_SUCCESS;" in fn[i_wait:]
    # no stage-2 walk on this unlocked path
    assert "hv_pt_" not in fn
    assert re.search(r"static unsigned long long hv_psci_suspend_seen\[HV_PSCI_SUSPEND_SEEN_SLOTS\];", psci)
