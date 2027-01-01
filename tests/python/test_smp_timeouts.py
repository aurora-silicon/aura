# SPDX-License-Identifier: GPL-2.0-only
"""Inject dispatch/completion failures into production SMP and its callers."""

from pathlib import Path
import os
import subprocess

from host_compiler import host_cc


REPO = Path(os.environ.get("AURA_SMP_SOURCE", Path(__file__).resolve().parents[2]))


def compile_and_run(tmp_path, name, source):
    binary = tmp_path / name
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
         "-Wno-unused-parameter", "-Wno-unused-function", "-x", "c", "-", "-o", str(binary)],
        input=source, text=True, check=True,
    )
    subprocess.run([str(binary)], check=True)


def test_timeout_status_and_late_completion(tmp_path):
    source = (REPO / "src/smp.c").read_text()
    table = source[source.index("struct spin_table {"):source.index("void *_reset_stack")]
    functions = source[source.index("int smp_call4("):source.index("void smp_set_wfe_mode(")]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
#define MAX_CPUS 4
#define SMP_TIMEOUT -2
#define sysop(op) ((void)0)
''' + table + r'''
static struct spin_table spin_table[MAX_CPUS];
static int boot_cpu_idx;
static bool wfe_mode = true;
static bool mmu_coherent(void) { return true; }
static u64 ticks;
static bool complete;
static u64 complete_after;
static u64 callback_result;
static void smp_send_ipi(int cpu) {}
static u64 get_ticks(void)
{
    ticks += 1000;
    if (complete && ticks >= complete_after && spin_table[1].target) {
        spin_table[1].flag++;
        spin_table[1].retval = callback_result;
        spin_table[1].target = 0;
    }
    return ticks;
}
static u64 ticks_to_msecs(u64 value) { return value; }
static void callback(void) {}
''' + functions + r'''
int main(void)
{
    u64 result = 0xfeed;
    assert(smp_call4(-1, callback, 0, 0, 0, 0) == -1);
    assert(smp_call4(MAX_CPUS, callback, 0, 0, 0, 0) == -1);
    assert(smp_call4(boot_cpu_idx, callback, 0, 0, 0, 0) == -1);
    assert(smp_call4(1, callback, 0, 0, 0, 0) == -1); /* offline */
    assert(smp_wait(1, &result) == -1 && result == 0xfeed);

    spin_table[1].flag = 1;
    assert(smp_call4(1, NULL, 0, 0, 0, 0) == -1);
    assert(smp_call4(1, callback, 11, 22, 33, 44) == SMP_TIMEOUT);
    assert(spin_table[1].target == (u64)callback);
    struct spin_table pending = spin_table[1];
    assert(smp_call4(1, callback, 55, 66, 77, 88) == -1);
    assert(!memcmp(&pending, &spin_table[1], sizeof(pending)));
    assert(smp_wait(1, &result) == SMP_TIMEOUT && result == 0xfeed);
    assert(smp_wait(1, NULL) == SMP_TIMEOUT);
    assert(!memcmp(&pending, &spin_table[1], sizeof(pending)));

    /* Completion after timeout remains observable; pending arguments survive. */
    complete = true;
    callback_result = 73;
    assert(smp_wait(1, &result) == 0 && result == 73);
    assert(spin_table[1].target == 0);

    /* A zero callback value is a successful completion, not an error sentinel. */
    callback_result = 0;
    assert(smp_call4(1, callback, 1, 2, 3, 4) == 0);
    assert(smp_wait(1, &result) == 0 && result == 0);
    assert(smp_wait(1, NULL) == 0);
    assert(!smp_has_pending_calls());
    complete_after = 4000;
    ticks = 0;
    assert(smp_call_sync0(1, callback) == 0); /* ACK times out; completion is joined. */
    assert(!smp_has_pending_calls() && !spin_table[1].target);

    complete = false;
    assert(smp_call_sync0(1, callback) == SMP_TIMEOUT);
    assert(smp_has_pending_calls());
    pending = spin_table[1];
    assert(smp_call_sync0(1, callback) == SMP_TIMEOUT); /* Busy and still pending. */
    assert(!memcmp(&pending, &spin_table[1], sizeof(pending)));
    complete = true;
    complete_after = 0;
    assert(smp_call_sync0(1, callback) == -1); /* Busy request joined, not dispatched. */
    assert(!smp_has_pending_calls());

    /* The 1 s ACK and 5 s join stay bounded; fake reads advance by 1 s. */
    complete = false;
    ticks = 0;
    assert(smp_call_sync0(1, callback) == SMP_TIMEOUT);
    assert(ticks <= 9000);
    /* It still completes later, and is joined then. */
    complete = true;
    complete_after = 0;
    assert(smp_wait(1, &result) == 0);
    assert(!smp_has_pending_calls());
    return 0;
}
'''
    compile_and_run(tmp_path, "smp-timeouts", harness)


def test_internal_callers_stop_on_failure(tmp_path):
    smp = (REPO / "src/smp.c").read_text()
    sync = smp[smp.index("int smp_call_sync0("):smp.index("bool smp_has_pending_calls(")]
    memory = (REPO / "src/memory.c").read_text()
    mmu = memory[memory.index("int mmu_init_secondary("):memory.index("void mmu_shutdown(")]
    mitigation = (REPO / "src/mitigations.c").read_text()
    mitigation = mitigation[mitigation.index("int mitigations_perform("):]
    hv = (REPO / "src/hv/hv.c").read_text()
    hv = hv[hv.index("int hv_start_secondary("):hv.index("void hv_exit_cpu(")]
    watchdog = (REPO / "src/hv/hv_wdt.c").read_text()
    watchdog = watchdog[watchdog.index("int hv_wdt_start("):]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
#define MAX_CPUS 4
#define SMP_TIMEOUT -2
#define SMP_SETUP_JOIN_MS 5000
#define BIT(n) (1ULL << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define sysop(op) ((void)0)
#define dc_cvac_range(p, n) ((void)(p), (void)(n))
#define mrs(reg) 1000
#define WDT_TIMEOUT 1
#define smp_call0(cpu, fn) smp_call4(cpu, fn, 0, 0, 0, 0)
static int calls, waits, fail_call, fail_wait, dispatch_error = -1;
static int boot_cpu_idx;
static bool hv_started_cpus[MAX_CPUS], hv_setup_pending[MAX_CPUS], hv_shutdown_failed;
static u64 hv_cpus_in_guest;
static int hv_secondary_info;
static u64 hv_secondary_regs[MAX_CPUS][4];
static u64 *queued_regs;
static bool hv_wdt_active, hv_wdt_enabled, hv_wdt_join_pending;
static int hv_wdt_cpu;
static u64 hv_wdt_timeout, hv_wdt_breadcrumbs[MAX_CPUS];
struct mitigation { const char *name; bool vulnerable, mitigate, mitigated; };
static struct mitigation mitigations[] = {{"test", true, false, false}};
static u64 apply_mitigations(void) { return 0; }
static bool smp_is_alive(int cpu) { return cpu == 1; }
static void mmu_init_secondary_local(void) {}
static void hv_init_secondary(void) {}
static void hv_enter_secondary(void) {}
static void hv_wdt_main(void) {}
static void hv_wdt_pet(void) {}
static void iodev_console_flush(void) {}
static int smp_call4(int cpu, void *fn, u64 a, u64 b, u64 c, u64 d)
{
    if (fn == hv_enter_secondary)
        queued_regs = (u64 *)b;
    return ++calls == fail_call ? dispatch_error : 0;
}
static int smp_wait(int cpu, u64 *result)
{ return ++waits == fail_wait ? SMP_TIMEOUT : 0; }
/* Setup calls keep a five-second join, not smp_wait()'s minutes. */
static int smp_wait_timed(int cpu, u64 *result, u32 timeout_ms)
{ assert(timeout_ms == 5000); return smp_wait(cpu, result); }
static int smp_call_all_sync0_timed(void *fn, bool run_on_boot, u32 timeout_ms, u64 *retvals,
                                    int *errors)
{
    assert(timeout_ms == 5000);
    if (retvals)
        memset(retvals, 0, sizeof(*retvals) * MAX_CPUS);
    if (errors)
        memset(errors, 0, sizeof(*errors) * MAX_CPUS);
    int dispatched[MAX_CPUS] = {0};
    int ret = 0;
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu == boot_cpu_idx || !smp_is_alive(cpu))
            continue;
        dispatched[cpu] = smp_call4(cpu, fn, 0, 0, 0, 0);
    }
    if (run_on_boot && retvals)
        retvals[boot_cpu_idx] = ((u64 (*)(void))fn)();
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (cpu == boot_cpu_idx || !smp_is_alive(cpu))
            continue;
        u64 val = 0;
        int joined = smp_wait_timed(cpu, &val, timeout_ms);
        int err = joined ? joined : (dispatched[cpu] == SMP_TIMEOUT ? 0 : dispatched[cpu]);
        if (errors)
            errors[cpu] = err;
        if (!err && retvals)
            retvals[cpu] = val;
        if (err == SMP_TIMEOUT)
            ret = SMP_TIMEOUT;
        else if (err && !ret)
            ret = err;
    }
    return ret;
}
''' + mmu + sync + mitigation + hv + watchdog + r'''
static void reset(void)
{
    calls = waits = fail_call = fail_wait = 0;
    dispatch_error = -1;
    memset(hv_started_cpus, 0, sizeof(hv_started_cpus));
    memset(hv_setup_pending, 0, sizeof(hv_setup_pending));
    hv_shutdown_failed = false;
    hv_cpus_in_guest = 0;
    hv_wdt_active = hv_wdt_enabled = hv_wdt_join_pending = false;
}
int main(void)
{
    reset(); fail_call = 1;
    assert(mmu_init_secondary(1) == -1 && calls == 1 && waits == 0);
    reset(); fail_wait = 1;
    assert(mmu_init_secondary(1) == SMP_TIMEOUT);
    reset();
    assert(mmu_init_secondary(1) == 0);

    reset(); fail_call = 1;
    assert(mitigations_perform() == -1 && waits == 1);
    reset(); fail_wait = 1;
    assert(mitigations_perform() == SMP_TIMEOUT);
    reset();
    assert(mitigations_perform() == 0);

    u64 regs[4] = {11, 22, 33, 44};
    for (int phase = 1; phase <= 2; phase++) {
        reset(); fail_call = phase;
        assert(hv_start_secondary(1, (void *)1, regs) == -1);
        assert(!hv_started_cpus[1] && !hv_cpus_in_guest);
        assert(calls == phase && waits == phase - 1);
        reset(); fail_wait = phase;
        assert(hv_start_secondary(1, (void *)1, regs) == SMP_TIMEOUT);
        assert(hv_setup_pending[1] && hv_shutdown_failed);
        assert(!hv_started_cpus[1] && !hv_cpus_in_guest && calls == phase);
    }
    reset();
    assert(hv_start_secondary(1, (void *)1, regs) == 0);
    assert(hv_started_cpus[1] && hv_cpus_in_guest == BIT(1));
    reset(); fail_call = 3; dispatch_error = SMP_TIMEOUT;
    assert(hv_start_secondary(1, (void *)1, regs) == SMP_TIMEOUT);
    assert(hv_started_cpus[1] && hv_cpus_in_guest == BIT(1) && hv_shutdown_failed);
    assert(queued_regs != regs && !memcmp(queued_regs, regs, sizeof(regs)));
    memset(regs, 0, sizeof(regs)); /* The next proxy request reuses its buffer. */
    assert(queued_regs[0] == 11 && queued_regs[3] == 44);
    reset(); fail_call = 3;
    assert(hv_start_secondary(1, (void *)1, regs) == -1);
    assert(!hv_started_cpus[1] && !hv_cpus_in_guest);

    reset(); fail_call = 1;
    assert(hv_wdt_start(1) == -1);
    assert(!hv_wdt_active && !hv_wdt_enabled && !hv_wdt_join_pending);
    assert(hv_wdt_stop() == 0 && waits == 0);

    reset(); fail_call = 1; dispatch_error = SMP_TIMEOUT;
    assert(hv_wdt_start(1) == -1);
    assert(!hv_wdt_active && !hv_wdt_enabled && hv_wdt_join_pending);
    assert(hv_wdt_start(2) == -1 && calls == 1);
    fail_wait = 1;
    assert(hv_wdt_stop() == -1 && hv_wdt_join_pending);
    assert(hv_wdt_stop() == 0 && !hv_wdt_join_pending && waits == 2);

    reset();
    assert(hv_wdt_start(1) == 0 && hv_wdt_active && hv_wdt_join_pending);
    fail_wait = 1;
    assert(hv_wdt_stop() == -1 && hv_wdt_join_pending);
    assert(hv_wdt_stop() == 0 && !hv_wdt_join_pending);
    return 0;
}
'''
    compile_and_run(tmp_path, "smp-callers", harness)


def test_hv_join_failure_retains_state_and_joins_other_cpus(tmp_path):
    hv = (REPO / "src/hv/hv.c").read_text()
    join = hv[hv.index("static int hv_join_cpus("):hv.index("int hv_init(")]
    # Exercise the same exit path that returns the P_HV_START reply to the host.
    start = hv[hv.index("int hv_start("):hv.index("static void hv_init_secondary(")]
    tail = start[start.index("    __atomic_and_fetch("):]
    guard = start[:start.index("    memset(hv_should_exit")]
    guard = guard.replace("int hv_start(", "static int check_start(") + "    return 0;\n}\n"
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
typedef uint64_t u64;
#define MAX_CPUS 4
#define BIT(n) (1ULL << (n))
static bool hv_started_cpus[MAX_CPUS], hv_should_exit[MAX_CPUS], hv_setup_pending[MAX_CPUS];
static bool hv_shutdown_failed;
static u64 hv_cpus_in_guest;
static int boot_cpu_idx, bhl, locked, waits, failed_cpu = -1, watchdog_error;
static void spin_lock(int *lock) { assert(!locked); locked = 1; }
static void spin_unlock(int *lock) { assert(locked); locked = 0; }
static bool hv_cpu_state_setup_hook(void) { return true; }
static int smp_id(void) { return boot_cpu_idx; }
static void udelay(unsigned delay) {}
static int hv_wdt_stop(void) { return watchdog_error; }
static int smp_wait(int cpu, u64 *result)
{
    assert(!locked);
    for (int i = 0; i < MAX_CPUS; i++)
        assert(hv_should_exit[i]);
    waits |= BIT(cpu);
    if (cpu == failed_cpu)
        return -2;
    hv_cpus_in_guest &= ~BIT(cpu); /* The returning callback clears its bit. */
    return 0;
}
''' + join + guard + '\nstatic int finish_guest(void)\n{\n' + tail + r'''
int main(void)
{
    hv_cpus_in_guest = BIT(0) | BIT(1) | BIT(2);
    hv_started_cpus[0] = hv_started_cpus[1] = hv_started_cpus[2] = true;
    failed_cpu = 1;
    assert(finish_guest() == -1);
    assert(hv_shutdown_failed && !locked);
    assert(waits == (BIT(1) | BIT(2)));
    assert(!hv_started_cpus[0] && hv_started_cpus[1] && !hv_started_cpus[2]);
    assert(hv_cpus_in_guest == BIT(1));
    failed_cpu = -1;
    assert(hv_join_cpus() == 0 && !hv_shutdown_failed && !hv_started_cpus[1]);
    watchdog_error = -1;
    assert(finish_guest() == -1 && hv_shutdown_failed && !locked);
    watchdog_error = 0;
    assert(check_start(NULL, NULL) == -1 && !hv_shutdown_failed);
    assert(check_start(NULL, NULL) == 0);
    hv_setup_pending[3] = true;
    failed_cpu = 3;
    assert(hv_join_cpus() == -1 && hv_setup_pending[3] && hv_shutdown_failed);
    failed_cpu = -1;
    assert(hv_join_cpus() == 0 && !hv_setup_pending[3] && !hv_shutdown_failed);
    assert(waits & BIT(3));
    return 0;
}
'''
    compile_and_run(tmp_path, "hv-join", harness)


def test_stop_attempts_all_cpus_and_tracks_late_sleep(tmp_path):
    smp = (REPO / "src/smp.c").read_text()
    stop = smp[smp.index("static int smp_stop_cpu("):smp.index("static int smp_init_t8152(")]
    all_cpus = smp[smp.index("int smp_stop_secondaries("):smp.index("void smp_send_ipi(")]
    state = smp[smp.index("static struct {\n    bool pending;"):smp.index("u64 smp_started_mask;")]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
#define MAX_CPUS 4
#define SMP_TIMEOUT -2
#define T8152 0x8152
#define PMGR_DIE_OFFSET 0x1000
static u64 pmgr_die_stride(void) { return PMGR_DIE_OFFSET; }
#define sysop(op) ((void)0)
#define smp_call1(cpu, fn, a) smp_call4(cpu, fn, a, 0, 0, 0)
struct spin_table { u64 flag, target; };
static struct spin_table spin_table[MAX_CPUS];
struct cpu_info { bool valid; int die, cluster, core; u64 impl_reg; };
static struct cpu_info cpu_info[MAX_CPUS];
static u64 cpu_start_base;
static int boot_cpu_idx, chip_id, calls[MAX_CPUS], writes, pending_failure = -1;
static int ack_failure = -1, shutdown_failure = -1;
static bool smp_initialized = true, coherent = true;
static bool mmu_coherent(void) { return coherent; }
static void cpu_sleep(bool deep) {}
static void smp_set_wfe_mode(bool mode) {}
static void udelay(unsigned delay) {}
static u64 cpu_start_bit(int index, const struct cpu_info *cpu) { return 1ULL << index; }
static void write32(u64 address, u64 value) { writes++; }
static u64 read64(u64 address)
{
    for (int i = 0; i < MAX_CPUS; i++)
        if (address == cpu_info[i].impl_reg + 0x100)
            return i == shutdown_failure;
    assert(0); return 0;
}
static int smp_wait(int cpu, u64 *result)
{
    if (cpu == pending_failure)
        return SMP_TIMEOUT;
    spin_table[cpu].target = 0;
    return 0;
}
static int smp_call4(int cpu, void *fn, u64 a, u64 b, u64 c, u64 d)
{
    calls[cpu]++;
    assert(!spin_table[cpu].target);
    spin_table[cpu].target = (u64)fn;
    if (cpu == ack_failure)
        return SMP_TIMEOUT;
    spin_table[cpu].flag++;
    return 0;
}
''' + state + stop + all_cpus + r'''
static void reset(void)
{
    writes = 0;
    coherent = true;
    pending_failure = ack_failure = shutdown_failure = -1;
    memset(calls, 0, sizeof(calls));
    memset(cpu_stop_state, 0, sizeof(cpu_stop_state));
    for (int i = 0; i < MAX_CPUS; i++) {
        cpu_info[i].valid = true;
        cpu_info[i].impl_reg = 0x1000 * (i + 1);
        spin_table[i].flag = 1;
        spin_table[i].target = 0;
    }
}
int main(void)
{
    reset(); pending_failure = 1;
    spin_table[1].target = 0x1234;
    assert(smp_stop_secondaries(false) == -1);
    assert(calls[1] == 0 && calls[2] == 1 && calls[3] == 1 && writes == 2);
    assert(spin_table[1].target == 0x1234 && spin_table[1].flag == 1);
    assert(!spin_table[2].flag && !spin_table[3].flag);

    reset(); spin_table[1].target = 0x1234;
    assert(smp_stop_cpu(1, &cpu_info[1], false) == 0 && calls[1] == 1 && writes == 1);

    reset(); ack_failure = 1;
    assert(smp_stop_cpu(1, &cpu_info[1], true) == SMP_TIMEOUT);
    assert(cpu_stop_state[1].pending && spin_table[1].target == (u64)cpu_sleep);
    assert(smp_stop_cpu(1, &cpu_info[1], true) == SMP_TIMEOUT);
    assert(calls[1] == 1 && writes == 1);
    spin_table[1].flag++; /* Late acknowledgement of the original deep sleep. */
    assert(smp_stop_cpu(1, &cpu_info[1], false) == 0);
    assert(calls[1] == 1 && writes == 1 && !spin_table[1].flag);
    assert(!cpu_stop_state[1].pending);

    reset(); shutdown_failure = 1;
    assert(smp_stop_secondaries(false) == -1);
    assert(calls[1] == 1 && calls[2] == 1 && calls[3] == 1);
    assert(cpu_stop_state[1].pending && spin_table[1].target == (u64)cpu_sleep);
    shutdown_failure = -1;
    assert(smp_stop_cpu(1, &cpu_info[1], false) == 0 && calls[1] == 1);

    /* With the MMU off smp_call1() would refuse: no CPU gets the PMGR stop write. */
    reset(); coherent = false;
    assert(smp_stop_secondaries(false) == -1);
    assert(writes == 0 && !calls[1] && !calls[2] && !calls[3]);
    for (int i = 1; i < MAX_CPUS; i++)
        assert(!cpu_stop_state[i].pending && spin_table[i].flag == 1 && !spin_table[i].target);

    /* An already-queued stop is still observed (no new write or call) with the MMU off. */
    reset(); ack_failure = 1;
    assert(smp_stop_cpu(1, &cpu_info[1], false) == SMP_TIMEOUT && writes == 1);
    coherent = false;
    spin_table[1].flag++;
    assert(smp_stop_cpu(1, &cpu_info[1], false) == 0);
    assert(calls[1] == 1 && writes == 1 && !cpu_stop_state[1].pending);
    return 0;
}
'''
    compile_and_run(tmp_path, "smp-stop", harness)


def test_guest_runner_retains_shell_and_attempts_sleep_after_errors():
    source = (REPO / "proxyclient/tools/run_guest.py").read_text()
    tail = source[source.index("try:\n    hv.start()\n"):]
    events = []

    class RemoteError(Exception):
        pass

    class Guest:
        shell_locals = {}

        def start(self):
            raise RemoteError("join failed")

    class Proxy:
        def smp_stop_secondaries(self, deep):
            events.append("stop")
            raise RemoteError("one CPU did not stop")

        def sleep(self, deep):
            events.append("sleep")

    exec(tail, {
        "hv": Guest(), "p": Proxy(), "ProxyRemoteError": RemoteError,
        "run_shell": lambda *_args: events.append("shell"),
    })
    assert events == ["shell", "stop", "sleep"]


def test_mmu_rejected_dispatch_does_not_wait(tmp_path):
    source = (REPO / "src/memory.c").read_text()
    start = source.index(" mmu_init_secondary(int cpu)")
    start = source.rfind("\n", 0, start) + 1
    mmu = source[start:source.index("void mmu_shutdown(", start)]
    harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
typedef uint64_t u64;
static int calls, waits;
static void mmu_init_secondary_local(void) {}
static int smp_call4(int cpu, void *fn, u64 a, u64 b, u64 c, u64 d)
{ calls++; return -1; }
static int smp_wait(int cpu, ...) { waits++; return -2; }
''' + mmu + r'''
int main(void)
{
    mmu_init_secondary(1);
    assert(calls == 1 && waits == 0);
    return 0;
}
'''
    compile_and_run(tmp_path, "mmu-rejected-dispatch", harness)


def test_dispatch_timeout_is_bounded(tmp_path):
    source = (REPO / "src/smp.c").read_text()
    table = source[source.index("struct spin_table {"):source.index("void *_reset_stack")]
    start = source.index(" smp_call4(int cpu,")
    start = source.rfind("\n", 0, start) + 1
    end = source.index("\n}", start) + 2
    call = source[start:end]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
typedef uint64_t u64;
#define MAX_CPUS 4
#define SMP_TIMEOUT -2
static int barriers;
#define sysop(op) assert(++barriers < 12)
''' + table + r'''
static struct spin_table spin_table[MAX_CPUS];
static int boot_cpu_idx;
static bool wfe_mode = true;
static bool mmu_coherent(void) { return true; }
static u64 ticks;
static void smp_send_ipi(int cpu) {}
static u64 get_ticks(void) { return ticks += 1000; }
static u64 ticks_to_msecs(u64 value) { return value; }
static void callback(void) {}
''' + call + r'''
int main(void)
{
    spin_table[1].flag = 1;
    smp_call4(1, callback, 11, 22, 33, 44);
    assert(spin_table[1].target == (u64)callback);
    assert(spin_table[1].args[0] == 11 && spin_table[1].args[3] == 44);
    return 0;
}
'''
    compile_and_run(tmp_path, "bounded-dispatch", harness)


def test_proxy_reports_dispatch_and_completion_failures(tmp_path):
    source = (REPO / "src/proxy.c").read_text()
    status_definitions = "\n".join(
        line for line in (REPO / "src/proxy.h").read_text().splitlines()
        if line.startswith("#define S_")
    )
    cases = source[source.index("        case P_SMP_START_SECONDARIES:"):
                   source.index("        case P_HEAPBLOCK_ALLOC:")]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint64_t u64;
enum { P_SMP_START_SECONDARIES, P_SMP_STOP_SECONDARIES, P_SMP_CALL,
       P_SMP_CALL_SYNC, P_SMP_WAIT, P_SMP_SET_WFE_MODE, P_SMP_IS_ALIVE,
       P_SMP_CALL_EL1, P_SMP_CALL_EL1_SYNC, P_SMP_CALL_EL0, P_SMP_CALL_EL0_SYNC };
''' + status_definitions + r'''
struct request { u64 args[6]; };
struct reply { int status; u64 retval; };
static int dispatch_error, wait_error, calls, waits;
static void el1_call(void) {}
static void el0_call(void) {}
static int smp_start_secondaries(void) { return dispatch_error; }
static int smp_stop_secondaries(bool deep) { return dispatch_error; }
static void smp_set_wfe_mode(bool mode) {}
static bool smp_is_alive(int cpu) { return true; }
static int smp_call4(int cpu, void *fn, u64 a, u64 b, u64 c, u64 d)
{ calls++; return dispatch_error; }
static int smp_wait_timed(int cpu, u64 *retval, unsigned timeout)
{ waits++; if (!wait_error) *retval = 73; return wait_error; }
static u64 smp_wait(int cpu, ...) { waits++; return 0; }
static void process(int opcode, struct request *request, struct reply *reply)
{
    switch (opcode) {
''' + cases + r'''
    }
}
int main(void)
{
    struct request request = {.args = {1, 2, 3, 4, 5, 6}};
    int async_ops[] = {P_SMP_CALL, P_SMP_CALL_EL1, P_SMP_CALL_EL0};
    int sync_ops[] = {P_SMP_CALL_SYNC, P_SMP_CALL_EL1_SYNC, P_SMP_CALL_EL0_SYNC};
    for (unsigned i = 0; i < 3; i++) {
        struct reply reply = {.retval = 0xfeed};
        dispatch_error = -2; calls = waits = 0;
        process(async_ops[i], &request, &reply);
        assert(reply.status == S_ERROR && calls == 1 && waits == 0);
        reply.status = 0; calls = waits = 0;
        process(sync_ops[i], &request, &reply);
        assert(reply.status == S_ERROR && reply.retval == 0xfeed && waits == 0);
        dispatch_error = 0; wait_error = -2;
        reply.status = 0;
        process(sync_ops[i], &request, &reply);
        assert(reply.status == S_ERROR && reply.retval == 0xfeed);
        wait_error = 0; reply.status = 0;
        process(sync_ops[i], &request, &reply);
        assert(reply.status == 0 && reply.retval == 73);
    }
    struct reply reply = {.retval = 0xfeed};
    wait_error = -2;
    process(P_SMP_WAIT, &request, &reply);
    assert(reply.status == S_ERROR && reply.retval == 0xfeed);
    dispatch_error = -1; reply.status = 0;
    process(P_SMP_START_SECONDARIES, &request, &reply);
    assert(reply.status == S_ERROR);
    reply.status = 0;
    process(P_SMP_STOP_SECONDARIES, &request, &reply);
    assert(reply.status == S_ERROR);
    return 0;
}
'''
    compile_and_run(tmp_path, "proxy-smp-status", harness)


def test_setup_join_margin_preserves_pending_call(tmp_path):
    """A fake delayed callback completes after 1 s; no hardware latency claim."""
    source = (REPO / "src/smp.c").read_text()
    table = source[source.index("struct spin_table {"):source.index("void *_reset_stack")]
    functions = source[source.index("int smp_call4("):source.index("void smp_set_wfe_mode(")]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
#define MAX_CPUS 4
#define SMP_TIMEOUT -2
#define sysop(op) ((void)0)
''' + table + r'''
static struct spin_table spin_table[MAX_CPUS];
static int boot_cpu_idx;
static bool wfe_mode = true;
static bool mmu_coherent(void) { return true; }
static u64 ticks, acknowledge_at, complete_at;
static bool acknowledged;
static void smp_send_ipi(int cpu) {}
static u64 get_ticks(void)
{
    ++ticks;
    if (spin_table[1].target && !acknowledged && ticks >= acknowledge_at) {
        spin_table[1].flag++;
        acknowledged = true;
    }
    if (spin_table[1].target && ticks >= complete_at) {
        spin_table[1].retval = 73;
        spin_table[1].target = 0;
    }
    return ticks;
}
static u64 ticks_to_msecs(u64 value) { return value; }
static void callback(void) {}
''' + functions + r'''
static void reset(u64 ack, u64 completion)
{
    memset(spin_table, 0, sizeof(spin_table));
    spin_table[1].flag = 1;
    ticks = 0;
    acknowledged = false;
    acknowledge_at = ack;
    complete_at = completion;
}
int main(void)
{
    /* The ACK is prompt; completion takes longer than the old 1 s join. */
    reset(5, 2500);
    assert(smp_call_sync0(1, callback) == 0);
    assert(ticks >= 2500 && ticks < 5000);
    assert(spin_table[1].retval == 73 && !smp_has_pending_calls());

    /* Completion on the join deadline is still success, not a false timeout. */
    reset(5, 5006);
    assert(smp_call_sync0(1, callback) == 0);
    assert(ticks == 5006 && !smp_has_pending_calls());

    /* Even a missed ACK can be recovered by observing actual completion. */
    reset(UINT64_MAX, 2500);
    assert(smp_call_sync0(1, callback) == 0);
    assert(ticks >= 2500 && ticks < 6005 && !smp_has_pending_calls());

    /* Neither timeout consumes or clears a call still owned by a secondary. */
    reset(UINT64_MAX, UINT64_MAX);
    assert(smp_call_sync0(1, callback) == SMP_TIMEOUT);
    assert(ticks >= 6000 && ticks <= 6005);
    struct spin_table pending = spin_table[1];
    assert(smp_has_pending_calls());
    u64 before = ticks;
    assert(smp_call_sync0(1, callback) == SMP_TIMEOUT);
    assert(ticks - before >= 5000 && ticks - before <= 5005);
    assert(!memcmp(&pending, &spin_table[1], sizeof(pending)));
    assert(smp_has_pending_calls());

    /* Join the old slot without dispatching the new request over it. */
    before = ticks;
    complete_at = ticks + 2500;
    assert(smp_call_sync0(1, callback) == -1);
    assert(ticks - before >= 2500 && ticks - before < 5000);
    assert(!spin_table[1].target && spin_table[1].retval == 73);
    assert(!memcmp(pending.args, spin_table[1].args, sizeof(pending.args)));
    assert(!smp_has_pending_calls());
    return 0;
}
'''
    compile_and_run(tmp_path, "smp-setup-join-margin", harness)


def test_mmu_off_proxy_keeps_secondaries_out(tmp_path):
    """Watchdog/MMU-off overlap: ADT proxy counters fall back to plain RMW only alone."""
    smp = (REPO / "src/smp.c").read_text()
    table = smp[smp.index("struct spin_table {"):smp.index("void *_reset_stack")]
    functions = smp[smp.index("int smp_call4("):smp.index("void smp_set_wfe_mode(")]
    proxy = (REPO / "src/proxy.c").read_text()
    cases = proxy[proxy.index("        case P_MMU_SHUTDOWN:"):proxy.index("        case P_MMU_INIT:")]
    restore = proxy[proxy.index("        case P_MMU_RESTORE:"):proxy.index("        case P_MMU_INIT_SECONDARY:")]
    memory = (REPO / "src/memory.h").read_text()
    predicate = memory[memory.index("static inline bool sctlr_coherent("):memory.index("#endif", memory.index("mmu_coherent(void)"))]
    utils = (REPO / "src/utils.h").read_text()
    boot_cpu = utils[utils.index("static inline int is_boot_cpu("):utils.index("static inline size_t get_page_size(")]
    watchdog = (REPO / "src/hv/hv_wdt.c").read_text()
    bark = watchdog[watchdog.index("void hv_wdt_bark(void)"):watchdog.index("void hv_wdt_main(void)")]
    uart = (REPO / "src/uartproxy.c").read_text()
    entry = uart.index("int uartproxy_run(struct uartproxy_msg_start *start)")
    # The session gate, up to and including the first ADT counter access.
    entry = uart[entry:uart.index("    bool use_presynced", entry)] + "    return 0;\n}\n"
    status_definitions = "\n".join(
        line for line in (REPO / "src/proxy.h").read_text().splitlines()
        if line.startswith("#define S_")
    )
    harness = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
typedef uint64_t u64;
typedef uint32_t u32;
#define MAX_CPUS 4
#define SMP_TIMEOUT -2
#define SCTLR_M (1 << 0)
#define SCTLR_C (1 << 2)
#define START_HV 1
#define HV_WDT_BARK 2
#define sysop(op) ((void)0)
/* Each fake CPU has its own SCTLR; `current` is the CPU executing. */
static int current, boot_cpu_idx = -1;
static u64 sctlr[MAX_CPUS], boot_cpu_mpidr;
#define mrs(reg) mrs_##reg()
static u64 mrs_SCTLR_EL1(void) { return sctlr[current]; }
static u64 mrs_MPIDR_EL1(void) { return 0x100 + current; }
enum { P_MMU_SHUTDOWN, P_MMU_DISABLE, P_MMU_RESTORE };
""" + status_definitions + "\n" + table + predicate + boot_cpu + r"""
struct request { int opcode; u64 args[6]; };
struct reply { int status; u64 retval; };
struct uartproxy_msg_start { int reason, code; };
static struct spin_table spin_table[MAX_CPUS];
static bool wfe_mode = true;
static u64 ticks, hv_wdt_breadcrumbs[MAX_CPUS];
static int disables, shutdowns, local_inits, enters, reboots, printfs;
static int mem_res, cache_res;
static bool cache_dirty;
static int count_printf(const char *fmt, ...) { (void)fmt; return ++printfs; }
#define printf count_printf
static void cache_clean_invalidate(void)
{
    if (cache_dirty) {
        mem_res = cache_res;
        cache_dirty = false;
    }
}
static void reserve_dispatch(void)
{
    if (mmu_coherent()) {
        if (!cache_dirty)
            cache_res = mem_res;
        cache_res++;
        cache_dirty = true;
    } else {
        mem_res++;
    }
}
static void release_dispatch(void)
{
    if (mmu_coherent()) {
        if (!cache_dirty)
            cache_res = mem_res;
        assert(cache_res > 0);
        cache_res--;
        cache_dirty = true;
    } else {
        assert(mem_res > 0);
        mem_res--;
    }
}
static u64 mmu_disable(void) { disables++; u64 old = sctlr[current]; cache_clean_invalidate(); sctlr[current] = 0; return old; }
static void mmu_shutdown(void) { shutdowns++; cache_clean_invalidate(); sctlr[current] = 0; }
static void mmu_restore(u64 state) { sctlr[current] = state; }
static void mmu_init_secondary_local(void) { local_inits++; sctlr[current] = 5; }
bool smp_has_pending_calls(void);
static int smp_id(void) { return current; }
/* rust/src/adt.rs update(): a plain RMW unless M and C are set, so exclusive only on the
 * boot CPU while no secondary runs a call. */
static bool adt_index_proxy_enter(void)
{
    assert(mmu_coherent() || (is_boot_cpu() && !smp_has_pending_calls()));
    enters++;
    return true;
}
static void smp_send_ipi(int cpu) {}
static bool smp_is_alive(int cpu) { return true; }
static void uart_puts(const char *s) {}
static void uart_printf(const char *fmt, ...) {}
static void uart_putchar(char c) {}
static void reboot(void) { reboots++; }
/* The secondary acknowledges and keeps running the callback (a live watchdog). */
static u64 get_ticks(void)
{
    if (spin_table[1].target)
        spin_table[1].flag++;
    return ticks += 1000;
}
static u64 ticks_to_msecs(u64 value) { return value; }
static void hv_wdt_main(void) {}
int uartproxy_run(struct uartproxy_msg_start *start);
""" + functions + entry + bark + r"""
static struct reply process(int opcode, u64 arg)
{
    struct request request_storage = {.opcode = opcode, .args = {arg}}, *request = &request_storage;
    struct reply reply_storage = {0}, *reply = &reply_storage;
    reserve_dispatch();
    switch (opcode) {
""" + cases + restore + r"""
    }
    release_dispatch();
    return reply_storage;
}
/* The watchdog CPU barks with its own MMU state while the boot CPU keeps its own. */
static void bark_on(int cpu, u64 state)
{
    sctlr[cpu] = state;
    local_inits = enters = reboots = 0;
    current = cpu;
    hv_wdt_bark();
    current = boot_cpu_idx;
    assert(enters == 1 && reboots == 1 && local_inits == (state != 5));
    assert(sctlr[cpu] == 5 && sctlr[boot_cpu_idx] == 5);
}
int main(void)
{
    /* Before SMP starts, the lone CPU may use the MMU-off fallback. */
    current = 0;
    assert(uartproxy_run(NULL) == 0 && enters == 1);

    boot_cpu_idx = 0;
    boot_cpu_mpidr = mrs(MPIDR_EL1);
    sctlr[0] = 5;
    spin_table[1].flag = 1;
    for (int op = P_MMU_SHUTDOWN; op <= P_MMU_DISABLE; op++) {
        /* A running watchdog can bark into uartproxy_run(): keep the MMU on. */
        assert(smp_call4(1, hv_wdt_main, 0, 0, 0, 0) == 0);
        struct reply reply = process(op, 0);
        assert(reply.status == S_ERROR && sctlr[0] == 5 && !disables && !shutdowns);

        /* Restoring any state without both M and C is refused the same way. */
        u64 states[] = {0, SCTLR_M, SCTLR_C, 4 | 0x1000};
        for (size_t i = 0; i < sizeof(states) / sizeof(states[0]); i++) {
            reply = process(P_MMU_RESTORE, states[i]);
            assert(reply.status == S_ERROR && sctlr[0] == 5);
        }
        reply = process(P_MMU_RESTORE, 5 | 0x1000);
        assert(reply.status == 0 && sctlr[0] == (5 | 0x1000));
        sctlr[0] = 5;

        /* The T6031 watchdog CPU comes out of reset with its own MMU off: it enables
         * it before the proxy's first counter access, whatever the boot CPU's state. */
        bark_on(1, 0);
        bark_on(1, SCTLR_M);
        bark_on(1, 5);

        /* Once the watchdog is joined, an idle boot CPU with M+C still refuses
         * P_MMU_RESTORE out of M+C so a cached dispatch reservation cannot be
         * orphaned dirty and resurrect after uncached release. */
        spin_table[1].target = 0;
        for (size_t i = 0; i < sizeof(states) / sizeof(states[0]); i++) {
            reply = process(P_MMU_RESTORE, states[i]);
            assert(reply.status == S_ERROR && sctlr[0] == 5);
            cache_clean_invalidate();
            assert(mem_res == 0);
        }
        reply = process(op, 0);
        assert(reply.status == 0 && sctlr[0] == 0);
        assert(!cache_dirty && mem_res == 0);
        assert(op == P_MMU_SHUTDOWN ? shutdowns == 1 : disables == 1 && reply.retval == 5);
        assert(uartproxy_run(NULL) == 0);

        /* ... and no secondary can be given work until it is back on. */
        u64 flag = spin_table[1].flag;
        assert(smp_call4(1, hv_wdt_main, 0, 0, 0, 0) == -1);
        assert(!spin_table[1].target && spin_table[1].flag == flag && !smp_has_pending_calls());

        /* M without C still uses the plain-RMW fallback: no peer work either. */
        reply = process(P_MMU_RESTORE, SCTLR_M);
        assert(reply.status == 0 && sctlr[0] == SCTLR_M && mem_res == 0);
        assert(smp_call4(1, hv_wdt_main, 0, 0, 0, 0) == -1);
        assert(!spin_table[1].target && spin_table[1].flag == flag);

        /* A secondary that reaches the proxy with its MMU off is refused directly
         * before its first counter access and without calling printf/console_lock. */
        sctlr[1] = SCTLR_M;
        current = 1;
        enters = 0;
        printfs = 0;
        assert(uartproxy_run(NULL) == -1 && !enters && !printfs);
        current = 0;

        reply = process(P_MMU_RESTORE, 5);
        assert(reply.status == 0 && sctlr[0] == 5);
        cache_clean_invalidate();
        assert(mem_res == 0);
        assert(smp_call4(1, hv_wdt_main, 0, 0, 0, 0) == 0);
        spin_table[1].target = 0;
        disables = shutdowns = 0;
    }
    return 0;
}
"""
    compile_and_run(tmp_path, "mmu-off-proxy-exclusion", harness)
