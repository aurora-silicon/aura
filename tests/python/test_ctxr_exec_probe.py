# SPDX-License-Identifier: MIT AND GPL-2.0-only
"""ctxr_exec_confined() decides the same way on every chip: an armed CTXR_D, else its probe."""

from test_smp_timeouts import REPO, compile_and_run


def probe_source():
    source = (REPO / "src/ctxr_exec.c").read_text()
    header = (REPO / "src/ctxr_exec.h").read_text()
    ranges = header[header.index("enum ctxr_range {"):header.index("};", header.index("enum ctxr_range {")) + 2]
    start = source.index("bool ctxr_range(")
    end = source.index("\n}\n", source.index("bool ctxr_exec_confined(void)")) + 3
    return ranges + "\n" + source[start:end]


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint64_t u64; typedef uint32_t u32;
#define MAX_CPUS 4
#define SZ_16K 16384
#define T6040 0x6040
#define T6041 0x6041
#define T6050 0x6050
#define T8112 0x8112
#define T8140 0x8140
#define T8142 0x8142
enum exc_guard_t { GUARD_OFF = 0, GUARD_SKIP, GUARD_MARK, GUARD_RETURN, GUARD_TYPE_MASK = 0xff,
                   GUARD_SILENT = 0x100 };
static volatile int exc_guard, exc_count;
static volatile u64 exc_last_esr;
/* Set per case to model each chip; the probe must not read it. */
static int chip_id __attribute__((unused));
static int boot_cpu_idx, alive_mask, probe_faults, call_fails, reads_fault;
/* Shared observations: each scenario uses only the counters relevant to its path. */
static int calls __attribute__((unused)), printed __attribute__((unused)), reads __attribute__((unused));
static int at_el1;
static bool in_el2(void) { return !at_el1; }
/* Window layout validation has its own production-code fixture in test_ctxr_exec_window.py. */
static const char *window_problem = "no executable window in this probe fixture";
static const char *ctxr_exec_problem(void) { return window_problem; }
static const char *last_format;
#define SZ_4K 4096
static u64 SYS_IMP_APL_CTXR_D_LWR_EL1, SYS_IMP_APL_CTXR_D_UPR_EL1, SYS_IMP_APL_CTXR_A_LWR_EL1,
    SYS_IMP_APL_CTXR_A_UPR_EL1, SYS_IMP_APL_CTXR_B_LWR_EL1, SYS_IMP_APL_CTXR_B_UPR_EL1,
    SYS_IMP_APL_CTXR_C_LWR_EL1, SYS_IMP_APL_CTXR_C_UPR_EL1, SYS_IMP_APL_ACC_CTXR_A_CTL_EL2,
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2, SYS_IMP_APL_ACC_CTXR_C_CTL_EL2, SYS_IMP_APL_ACC_CTXR_D_CTL_EL2,
    SYS_IMP_APL_CTRR_C_LWR_EL1, SYS_IMP_APL_CTRR_C_UPR_EL1, SYS_IMP_APL_CTRR_D_LWR_EL1,
    SYS_IMP_APL_CTRR_D_UPR_EL1;
static u64 fault_value = 0xacce5515abad1deaULL;
static const u64 *fault_reg;
static u64 read_register(const u64 *reg)
{
    reads++;
    assert(exc_guard == (GUARD_MARK | GUARD_SILENT));
    if (reads_fault || reg == fault_reg) { exc_count++; return fault_value; }
    return *reg;
}
#define mrs(reg) read_register(&(reg))
static void sysop_stub(void) {}
#define sysop(op) sysop_stub()
static bool smp_is_alive(int cpu) { return alive_mask & (1 << cpu); }
static void *memalign(size_t a, size_t s) { return aligned_alloc(a, s); }
static void dc_cvau_range(void *p, size_t s) {}
static int panel __attribute__((unused));
static void fb_set_active(bool active) { panel = active; }
static void ic_ivau_range(void *p, size_t s) {}
#define SMP_TIMEOUT -2
static u64 result;
/* call_fails: -1 the call was never sent, SMP_TIMEOUT it was not acknowledged. */
static int wait_times_out, last_timeout_ms __attribute__((unused));
static int smp_call1(int cpu, void *fn, u64 arg) {
    calls++;
    assert(cpu != boot_cpu_idx && smp_is_alive(cpu));
    assert(exc_guard == (GUARD_RETURN | GUARD_SILENT));
    /* The probe is "mov x0, #1; ret": a secondary that may execute the heap returns 1. A
     * confined one takes an instruction abort, which GUARD_RETURN turns into 0xacce5515abad1dea. */
    const u32 *insn = fn;
    assert(insn[0] == 0xd2800020 && insn[1] == 0xd65f03c0);
    if (call_fails)
        return call_fails;
    if (probe_faults) { exc_last_esr = 0x8600000f; result = 0xacce5515abad1deaULL; } else { result = 1; }
    return 0;
}
/* As smp.c: a call still in the slot when the time runs out is SMP_TIMEOUT. */
static int smp_wait_timed(int cpu, u64 *ret, u32 timeout_ms)
{
    assert(exc_guard == (GUARD_RETURN | GUARD_SILENT));
    last_timeout_ms = timeout_ms;
    if (wait_times_out)
        return SMP_TIMEOUT;
    *ret = result;
    return 0;
}
#define printf(format, ...) (printed++, last_format = (format))
''' + "%s"

MAIN = r'''
#undef printf
static int run(int chip, int alive, int faults) {
    /* ctxr_exec_confined() caches its answer per boot: model each case as a fresh boot. */
    chip_id = chip; alive_mask = alive; probe_faults = faults; calls = 0; printed = 0;
    call_fails = 0; reads = 0; unprobed_warned = false; wait_times_out = 0;
    int ret = ctxr_exec_confined();
    assert(exc_guard == GUARD_OFF);
    return ret;
}
int main(void) {
    /* Confined chips (M4 Pro / M4 Max / A18 Pro / M5) whose CTXR_D did not read armed: the
     * probe faults and decides. */
    int chips[] = { T6040, T6041, T8140, T8142, 0x1234 };
    for (unsigned i = 0; i < sizeof(chips) / sizeof(chips[0]); i++) {
        assert(run(chips[i], 0x2, 1) == 1 && calls == 1 && printed == 1);
    }
    /* M1 to M3, or any raw boot object with empty bounds: CTXR_D is not armed, the probe runs. */
    for (unsigned i = 0; i < sizeof(chips) / sizeof(chips[0]); i++)
        assert(run(chips[i], 0x2, 0) == 0 && calls == 1 && printed == 0 && reads == 2);
    assert(run(T8112, 0xe, 0) == 0 && calls == 1 && reads == 2);
    /* Where reading CTXR_D bounds faults (M1 to M3), the probe still runs. */
    reads_fault = 1;
    assert(run(T8112, 0x2, 0) == 0 && calls == 1 && printed == 0 && reads == 2);
    reads_fault = 0;
    /* A probe that never ran is not evidence of confinement: say so, do not refuse. */
    chip_id = T8112; alive_mask = 0x2; probe_faults = 0; calls = 0; printed = 0; call_fails = -1;
    assert(ctxr_exec_confined() == 0 && calls == 1 && printed == 1 && probe_stuck_cpu < 0);
    assert(exc_guard == GUARD_OFF);
    /* No secondary: admission checks CTXR_D, then the warning reads it again. */
    SYS_IMP_APL_CTXR_D_LWR_EL1 = 0; SYS_IMP_APL_CTXR_D_UPR_EL1 = 0;
    assert(run(T8112, 0x1, 0) == 0 && calls == 0 && printed == 1 && reads == 4);
    assert(strstr(last_format, "not armed"));
    /* An M1 to M3 has no such registers: the read faults under the guard. */
    reads_fault = 1;
    assert(run(T8112, 0x1, 0) == 0 && calls == 0 && printed == 1);
    assert(strstr(last_format, "not armed"));
    reads_fault = 0;
    /* T6040 in Mach-O mode, or secondaries that failed to start. */
    SYS_IMP_APL_CTXR_D_LWR_EL1 = 0x10000000000; SYS_IMP_APL_CTXR_D_UPR_EL1 = 0x10010000000;
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0xc000000000aa0199ULL;
    assert(run(T6040, 0x1, 1) == 0 && calls == 0 && printed == 1);
    assert(strstr(last_format, "WARNING") && strstr(last_format, "armed"));
    assert(exc_guard == GUARD_OFF);
    /* With an admitted executable window, an armed reset core is confined without a probe. */
    window_problem = NULL;
    assert(run(T6040, 0x1, 1) == 1 && calls == 0 && printed == 1);
    assert(exc_guard == GUARD_OFF);
    window_problem = "no executable window in this probe fixture";
    /* A guest under the hypervisor does not touch them, and has nothing armed to report. */
    at_el1 = 1;
    assert(run(T6040, 0x1, 1) == 0 && calls == 0 && printed == 1 && !reads);
    assert(strstr(last_format, "not armed"));
    at_el1 = 0;
    /*
     * An armed CTXR_D with a secondary running is the answer: no probe is sent, on any chip.
     * A T6050 secondary hangs on a fetch outside the window instead of faulting.
     */
    SYS_IMP_APL_CTXR_D_LWR_EL1 = 0x10006238000; SYS_IMP_APL_CTXR_D_UPR_EL1 = 0x10006577000;
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0xc000000000aa0199ULL;
    int armed_chips[] = { T6040, T6041, T6050, T8112, T8140, T8142, 0x1234 };
    for (unsigned i = 0; i < sizeof(armed_chips) / sizeof(armed_chips[0]); i++)
        assert(run(armed_chips[i], 0x2, 0) == 1 && calls == 0 && printed == 1 && reads == 3);
    /* Without a window for the OS it is still confined; refusing the OS is then left to
     * ctxr_exec_os_may_start(). */
    assert(window_problem && run(T6050, 0x6, 1) == 1 && calls == 0);
    /*
     * Raw Stage 1 on T8140: iBoot populates CTXR_D bounds over the raw image while locking
     * ACC_CTXR_D_CTL_EL2 at 0xc000000000000000 (lock bits only, zero policy bits). That is not
     * armed, so the probe runs and decides.
     */
    SYS_IMP_APL_CTXR_D_LWR_EL1 = 0x10004c68000; SYS_IMP_APL_CTXR_D_UPR_EL1 = 0x10004d2f000;
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0xc000000000000000ULL;
    assert(run(T8140, 0x2, 0) == 0 && calls == 1 && printed == 0 && reads == 3);
    assert(run(T8140, 0x2, 1) == 1 && calls == 1 && printed == 1 && reads == 3);
    assert(run(T8140, 0x1, 0) == 0 && calls == 0 && printed == 1 && strstr(last_format, "not armed"));
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0;
    assert(run(T8140, 0x2, 0) == 0 && calls == 1 && printed == 0 && reads == 3);
    /*
     * If reading ACC_CTXR_D_CTL_EL2 faults after valid bounds, fail safe as armed (test both the
     * real GUARD_MARK poison value and zero to prove exc_count == ctl_exc is enforced).
     */
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0;
    fault_reg = &SYS_IMP_APL_ACC_CTXR_D_CTL_EL2;
    fault_value = 0xacce5515abad1deaULL;
    assert(run(T6050, 0x2, 0) == 1 && calls == 0 && printed == 1 && reads == 3);
    fault_value = 0;
    assert(run(T6050, 0x2, 0) == 1 && calls == 0 && printed == 1 && reads == 3);
    fault_value = 0xacce5515abad1deaULL;
    fault_reg = NULL;
    SYS_IMP_APL_CTXR_D_LWR_EL1 = 0; SYS_IMP_APL_CTXR_D_UPR_EL1 = 0;
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0;
    puts("ctxr exec probe OK");
    return 0;
}
'''

CACHE_MAIN = r'''
#undef printf
int main(void) {
    /* Nothing to ask: warn once, keep no answer. */
    alive_mask = 0x1;
    assert(!ctxr_exec_confined() && !ctxr_exec_confined());
    assert(calls == 0 && printed == 1);
    /* Once a secondary runs, the question gets its answer, and that answer stays. */
    alive_mask = 0x3; probe_faults = 1;
    assert(ctxr_exec_confined() && ctxr_exec_confined());
    assert(calls == 1 && printed == 2);
    alive_mask = 0x1; probe_faults = 0;
    assert(ctxr_exec_confined() && calls == 1);
    assert(probe_stuck_cpu < 0);
    puts("ctxr exec probe cache OK");
    return 0;
}
'''

STUCK_MAIN = r'''
#undef printf
int main(void) {
    /*
     * The secondary took the call and never finished it: the wait gives up within a second,
     * the guard comes off, the CPU is remembered as holding the call, and nothing is sent again.
     */
    alive_mask = 0x3; wait_times_out = 1;
    assert(!ctxr_exec_confined() && exc_guard == GUARD_OFF);
    assert(calls == 1 && printed == 1 && probe_stuck_cpu == 1);
    /* Said once, on the panel, with no Recovery advice: re-enrolling would not help. */
    assert(panel && strstr(last_format, "Not starting the OS") && !strstr(last_format, "Recovery"));
    assert(last_timeout_ms >= 100 && last_timeout_ms <= 1000);
    assert(!ctxr_exec_confined() && calls == 1 && printed == 1);
    puts("ctxr exec probe stuck OK");
    return 0;
}
'''

UNACKED_MAIN = r'''
#undef printf
int main(void) {
    /* Not acknowledged: the call is in the slot all the same. */
    alive_mask = 0x3; call_fails = SMP_TIMEOUT;
    assert(!ctxr_exec_confined() && exc_guard == GUARD_OFF && probe_stuck_cpu == 1);
    assert(!ctxr_exec_confined() && calls == 1);
    puts("ctxr exec probe unacknowledged OK");
    return 0;
}
'''

RANGE_MAIN = r'''
#undef printf
int main(void) {
    u64 s = 0, e = 0;
    /* Armed: [LWR, UPR + 4K), read under the guard, which comes off after. */
    SYS_IMP_APL_CTRR_C_LWR_EL1 = 0x10000000000; SYS_IMP_APL_CTRR_C_UPR_EL1 = 0x10000008000;
    assert(ctxr_range(CTRR_RANGE_C, &s, &e) && s == 0x10000000000 && e == 0x10000009000);
    assert(reads == 2 && exc_guard == GUARD_OFF);
    /* LWR 0, UPR below LWR, or UPR + 4K wrapping to 0: not armed. */
    SYS_IMP_APL_CTRR_C_LWR_EL1 = 0;
    assert(!ctxr_range(CTRR_RANGE_C, &s, &e));
    SYS_IMP_APL_CTRR_C_LWR_EL1 = 0x10000010000;
    assert(!ctxr_range(CTRR_RANGE_C, &s, &e));
    SYS_IMP_APL_CTRR_C_UPR_EL1 = 0xfffffffffffff000ULL;
    assert(!ctxr_range(CTRR_RANGE_C, &s, &e));
    SYS_IMP_APL_CTRR_C_UPR_EL1 = 0x10000008000;
    /* A register that faults here: not armed, and the boot goes on. */
    SYS_IMP_APL_CTXR_A_LWR_EL1 = 0x10000000000; SYS_IMP_APL_CTXR_A_UPR_EL1 = 0x10000000000;
    SYS_IMP_APL_ACC_CTXR_A_CTL_EL2 = 0xc000000000aa02aaULL;
    reads_fault = 1;
    assert(!ctxr_range(CTXR_RANGE_A, &s, &e) && exc_guard == GUARD_OFF);
    reads_fault = 0;
    reads = 0;
    assert(ctxr_range(CTXR_RANGE_A, &s, &e) && reads == 3 && exc_guard == GUARD_OFF);
    /* Lock bits only (or zero) in ACC_CTXR_*_CTL_EL2: not armed across A to D. */
    SYS_IMP_APL_CTXR_B_LWR_EL1 = 0x10000010000; SYS_IMP_APL_CTXR_B_UPR_EL1 = 0x10000013000;
    SYS_IMP_APL_CTXR_C_LWR_EL1 = 0x10000020000; SYS_IMP_APL_CTXR_C_UPR_EL1 = 0x10000023000;
    SYS_IMP_APL_CTXR_D_LWR_EL1 = 0x10004c68000; SYS_IMP_APL_CTXR_D_UPR_EL1 = 0x10004d2f000;
    u64 unarmed_ctls[] = { 0, 0x4000000000000000ULL, 0x8000000000000000ULL, 0xc000000000000000ULL };
    for (unsigned i = 0; i < sizeof(unarmed_ctls) / sizeof(unarmed_ctls[0]); i++) {
        SYS_IMP_APL_ACC_CTXR_A_CTL_EL2 = unarmed_ctls[i];
        SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 = unarmed_ctls[i];
        SYS_IMP_APL_ACC_CTXR_C_CTL_EL2 = unarmed_ctls[i];
        SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = unarmed_ctls[i];
        assert(!ctxr_range(CTXR_RANGE_A, &s, &e) && exc_guard == GUARD_OFF);
        assert(!ctxr_range(CTXR_RANGE_B, &s, &e) && exc_guard == GUARD_OFF);
        assert(!ctxr_range(CTXR_RANGE_C, &s, &e) && exc_guard == GUARD_OFF);
        assert(!ctxr_range(CTXR_RANGE_D, &s, &e) && exc_guard == GUARD_OFF);
    }
    /* Policy bits set in ACC_CTXR_*_CTL_EL2: armed. */
    SYS_IMP_APL_ACC_CTXR_A_CTL_EL2 = 0xc000000000aa02aaULL;
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 = 0xc000000000aa02aaULL;
    SYS_IMP_APL_ACC_CTXR_C_CTL_EL2 = 0xc000000000aa02aaULL;
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0xc000000000aa0199ULL;
    assert(ctxr_range(CTXR_RANGE_B, &s, &e) && s == 0x10000010000 && e == 0x10000014000);
    assert(ctxr_range(CTXR_RANGE_C, &s, &e) && s == 0x10000020000 && e == 0x10000024000);
    assert(ctxr_range(CTXR_RANGE_D, &s, &e) && s == 0x10004c68000 && e == 0x10004d30000);
    /* Fault reading ACC_CTXR_D_CTL_EL2 after valid bounds: fail safe as armed (poison and 0). */
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0;
    fault_reg = &SYS_IMP_APL_ACC_CTXR_D_CTL_EL2;
    fault_value = 0xacce5515abad1deaULL;
    assert(ctxr_range(CTXR_RANGE_D, &s, &e) && s == 0x10004c68000 && e == 0x10004d30000);
    assert(exc_guard == GUARD_OFF);
    fault_value = 0;
    assert(ctxr_range(CTXR_RANGE_D, &s, &e) && s == 0x10004c68000 && e == 0x10004d30000);
    assert(exc_guard == GUARD_OFF);
    fault_value = 0xacce5515abad1deaULL;
    fault_reg = NULL;
    /* At EL1 nothing is read. */
    at_el1 = 1; reads = 0;
    assert(!ctxr_range(CTXR_RANGE_A, &s, &e) && !reads);
    assert(probe_stuck_cpu < 0);
    puts("ctxr range OK");
    return 0;
}
'''


def build(tmp_path, cases_source):
    body = probe_source()
    # Each case is a fresh boot: drop the static cache so one binary can run them all.
    body = body.replace("static int confined = -1;", "int confined = -1;")
    function = body[body.index("bool ctxr_exec_confined(void)"):]
    assert "chip_id" not in function, "ctxr_exec_confined() must not filter by chip ID"
    compile_and_run(tmp_path, "ctxr_exec_probe", HARNESS % body + MAIN)


def test_confinement_is_decided_the_same_on_every_chip(tmp_path):
    build(tmp_path, None)


def test_only_a_real_answer_is_cached(tmp_path):
    compile_and_run(tmp_path, "ctxr_exec_probe_cache", HARNESS % probe_source() + CACHE_MAIN)


def test_a_stuck_probe_is_not_repeated(tmp_path):
    compile_and_run(tmp_path, "ctxr_exec_probe_stuck", HARNESS % probe_source() + STUCK_MAIN)


def test_an_unacknowledged_probe_is_stuck_too(tmp_path):
    compile_and_run(tmp_path, "ctxr_exec_probe_unacked", HARNESS % probe_source() + UNACKED_MAIN)


def test_ranges_are_read_under_a_guard(tmp_path):
    compile_and_run(tmp_path, "ctxr_range", HARNESS % probe_source() + RANGE_MAIN)


def test_reports_the_fault():
    body = probe_source()
    assert "exc_last_esr = 0;" in body and "ESR 0x%lx" in body


def test_callers_use_the_probe():
    source = (REPO / "src/ctxr_exec.c").read_text()
    assert "if (!ctxr_exec_confined() || ctxr_exec_problem())" in source
    os_may_start = source[source.index("bool ctxr_exec_os_may_start(void)"):]
    assert "bool confined = ctxr_exec_confined();" in os_may_start
    assert os_may_start.index("probe_stuck_cpu >= 0") < os_may_start.index("if (!confined || !ctxr_exec_problem())")
    assert "if (ctxr_exec_confined()) {" in (REPO / "src/kboot.c").read_text()
