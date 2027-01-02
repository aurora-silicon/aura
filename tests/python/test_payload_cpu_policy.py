# SPDX-License-Identifier: GPL-2.0-only
"""Exercise payload CPU setup failures: every chip refuses the handoff. And the order of the last
steps, where T8152 resets its port controllers beside the wait for the SEP."""

import pytest

from test_smp_timeouts import REPO, compile_and_run


def test_payload_handoff_fails_closed_on_every_chip(tmp_path):
    smp = (REPO / "src/smp.c").read_text()
    sync = smp[smp.index("int smp_call_sync0("):smp.index("bool smp_has_pending_calls(")]
    payload = (REPO / "src/payload.c").read_text()
    setup = payload[payload.index("        cpufreq_init();"):
                    payload.index("        for (size_t i = 0; i < chosen_cnt; i++)")]
    mitigations = (REPO / "src/mitigations.c").read_text()
    mitigations = mitigations[mitigations.index("int mitigations_perform("):]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
#define MAX_CPUS 4
#define T8140 0x8140
#define SMP_TIMEOUT -2
#define SMP_SETUP_JOIN_MS 5000
#define BIT(n) (1ULL << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define sysop(op) ((void)0)
#define dc_cvac_range(p, n) ((void)(p), (void)(n))
#define smp_call0(cpu, fn) smp_call4(cpu, fn, 0, 0, 0, 0)
static int chip_id, boot_cpu_idx, start_error, fail_mitigation_cpu, fail_tso_cpu, fail_mitigation_wait, fail_tso_wait, waiting_kind;
static int mitigation_calls, tso_calls, advertised_tso;
static bool enable_tso = true;
struct mitigation { const char *name; bool vulnerable, mitigate, mitigated; };
static struct mitigation mitigations[] = {{"test", true, false, false}};
static u64 apply_mitigations(void) { return 0; }
static void do_enable_tso(void) {}
static void cpufreq_init(void) {}
static bool nvme_keep_running_for_linux;
static void boot_storage_log_checkpoint(const char *tag) { (void)tag; }
static bool smp_is_alive(int cpu) { return cpu > 0; }
static int smp_start_secondaries(void) { return start_error; }
static int smp_call4(int cpu, void *fn, u64 a, u64 b, u64 c, u64 d)
{
    if (fn == apply_mitigations) {
        mitigation_calls++;
        waiting_kind = 1;
        return cpu == fail_mitigation_cpu ? -1 : 0;
    }
    tso_calls++;
    waiting_kind = 2;
    return cpu == fail_tso_cpu ? -1 : 0;
}
static int smp_wait(int cpu, u64 *retval)
{ return (waiting_kind == 1 ? cpu == fail_mitigation_wait : cpu == fail_tso_wait) ? -2 : 0; }
static int smp_wait_timed(int cpu, u64 *retval, u32 timeout_ms)
{ assert(timeout_ms == 5000); return smp_wait(cpu, retval); }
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
    if (run_on_boot) {
        if (retvals)
            retvals[boot_cpu_idx] = ((u64 (*)(void))fn)();
        else
            ((void (*)(void))fn)();
    }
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
static int smp_call_all_sync0(void *fn, int *errors)
{ return smp_call_all_sync0_timed(fn, true, SMP_SETUP_JOIN_MS, NULL, errors); }
static void kboot_delete_chosen(const char *key) { advertised_tso = 0; }
static void kboot_set_chosen(const char *key, const char *value)
{ advertised_tso = value != NULL; }
''' + sync + mitigations + '\nstatic int prepare_cpus(void)\n{\n' + setup + r'''
    return 0;
boot_failed:
    return -1;
}
static void reset(void)
{
    start_error = fail_mitigation_cpu = fail_tso_cpu = 0;
    fail_mitigation_wait = fail_tso_wait = waiting_kind = 0;
    mitigation_calls = tso_calls = advertised_tso = 0;
}
int main(void)
{
    int chips[] = {0x8103, 0x6000, 0x8112, 0x6020, 0x8122, 0x6030, 0x8132, 0x6040, 0x6050, T8140};
    for (unsigned i = 0; i < ARRAY_SIZE(chips); i++) {
        chip_id = chips[i];
        reset();
        assert(prepare_cpus() == 0 && advertised_tso == 1);
        fail_tso_cpu = 1;
        assert(prepare_cpus() == -1);
        assert(!advertised_tso);
        reset(); fail_mitigation_cpu = 1;
        assert(prepare_cpus() == -1);
        assert(mitigation_calls == 3); /* Every live CPU is still attempted and reported. */
        assert(tso_calls == 0);
        reset(); fail_tso_cpu = 1;
        assert(prepare_cpus() == -1);
        assert(!advertised_tso);
        assert(tso_calls == 3); /* Parallel fan-out dispatches every live CPU before joining. */
        reset(); fail_mitigation_wait = 1;
        assert(prepare_cpus() == -1);
        assert(mitigation_calls == 3);
        reset(); fail_tso_wait = 1;
        assert(prepare_cpus() == -1);
        assert(!advertised_tso);
        assert(tso_calls == 3);
        reset(); start_error = -1;
        assert(prepare_cpus() == -1);
        assert(mitigation_calls == 0);
    }
    return 0;
}
'''
    compile_and_run(tmp_path, "payload-cpu-policy", harness)


@pytest.mark.parametrize("flags", ["#define ESP_STAGE2\n", "#define ESP_STAGE2\n#define NO_DISPLAY\n",
                                   ""], ids=["esp-stage2", "no-display", "plain"])
def test_t8152_port_resets_run_beside_kboot_prepare_dt(tmp_path, flags):
    payload = (REPO / "src/payload.c").read_text()
    start = payload.index("        /* T8152: hand the display controllers this stage")
    last = payload[start:payload.index("    } else {", start)]
    harness = flags + r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#define T8152 0x8152
enum { DCP_HANDOFF };
static struct { void *entry; } next_stage;
static int chip_id, tree;
static const char *boot_spec;
static bool nvme_keep_running_for_linux, no_tree, no_boot;
static char trace[128];
static void note(const char *what) { strcat(strcat(trace, " "), what); }
static int display_shutdown(int mode) { assert(mode == DCP_HANDOFF); note("display"); return 0; }
static __attribute__((unused)) void t8152_usb_reset_early(const void *fdt)
{ assert(fdt == &tree); note("reset"); }
static __attribute__((unused)) void t8152_usb_reset_early_wait(void) { note("reset-end"); }
static int kboot_prepare_dt(void *fdt) { assert(fdt == &tree); note("tree"); return no_tree ? -1 : 0; }
static int kboot_boot(void *kernel) { (void)kernel; note("boot"); return no_boot ? -1 : 0; }
static void kboot_set_initrd(void *start, size_t size) { (void)start; (void)size; }
static void boot_storage_log_checkpoint(const char *tag) { (void)tag; }
static void boot_storage_clear_esp_log(void) {}
static bool nvme_shutdown(void) { return true; }
static int last_steps(void *kernel, void *fdt)
{
    bool storage_boot = boot_spec != NULL;
#if 1
''' + last + r'''
}
static void expect(int chip, const char *spec, int ret, const char *want)
{
    chip_id = chip;
    boot_spec = spec;
    trace[0] = 0;
    int got = last_steps(NULL, &tree);
    if (got != ret || strcmp(trace, want))
        printf("want %d%s\n got %d%s\n", ret, want, got, trace);
    assert(got == ret && !strcmp(trace, want));
}
int main(void)
{
#if defined(ESP_STAGE2) && !defined(NO_DISPLAY)
    /* Only for a payload after a display search, where the SEP still has to be waited for. */
    expect(T8152, NULL, 0, " display reset tree boot");
    no_tree = true;
    expect(T8152, NULL, -1, " display reset tree reset-end");
    no_tree = false, no_boot = true;
    expect(T8152, NULL, -1, " display reset tree boot reset-end");
    no_boot = false;
#else
    expect(T8152, NULL, 0, " display tree boot");
    no_tree = true;
    expect(T8152, NULL, -1, " display tree");
    no_tree = false;
#endif
    expect(T8152, "esp;image;dtb;-", 0, " display tree boot");
    expect(0x8142, NULL, 0, " tree boot");
    return 0;
}
'''
    compile_and_run(tmp_path, "last-steps", harness)


def test_chosen_deletion_preserves_other_properties(tmp_path):
    source = (REPO / "src/kboot.c").read_text()
    chosen = source[source.index("int kboot_set_chosen("):
                    source.index("int kboot_set_uboot(")]
    harness = r'''
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#define MAX_CHOSEN_PARAMS 4
#define MAX_CHOSEN_MEASURE_PARAMS 10
static char *chosen_params[MAX_CHOSEN_PARAMS][2];
static char *chosen_measure_params[MAX_CHOSEN_MEASURE_PARAMS][2];
static bool chosen_is_default[MAX_CHOSEN_PARAMS];
static bool chosen_lost;
void kboot_delete_chosen(const char *name);
''' + chosen + r'''
int main(void)
{
    assert(kboot_set_chosen("first", "one") == 0);
    assert(kboot_set_chosen("apple,tso", "") == 1);
    assert(kboot_set_chosen("third", "three") == 2);
    assert(kboot_set_chosen("last", "four") == 3);
    kboot_delete_chosen("apple,tso");
    assert(!strcmp(chosen_params[0][0], "first"));
    assert(!strcmp(chosen_params[1][0], "third"));
    assert(!strcmp(chosen_params[1][1], "three"));
    assert(!strcmp(chosen_params[2][0], "last"));
    assert(!chosen_params[3][0] && !chosen_params[3][1]);
    kboot_delete_chosen("absent");
    kboot_delete_chosen(NULL);
    assert(kboot_set_chosen("apple,tso", "") == 3);
    kboot_delete_chosen("apple,tso");
    kboot_delete_chosen("first");
    assert(!strcmp(chosen_params[0][0], "third"));
    assert(!strcmp(chosen_params[1][0], "last"));
    assert(!chosen_params[2][0] && !chosen_params[3][0]);
    kboot_delete_chosen("third");
    kboot_delete_chosen("last");
    assert(!chosen_params[0][0]);
    return 0;
}
'''
    compile_and_run(tmp_path, "chosen-delete", harness)
