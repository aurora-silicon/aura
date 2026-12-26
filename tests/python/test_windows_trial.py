"""A bounded trial of a standalone Windows boot: src/hv/windows/hv_trial.h and its callers."""
from pathlib import Path
import re
import subprocess

REPO = Path(__file__).resolve().parents[2]
HV = (REPO / 'src/hv/windows/hv.c').read_text()


def test_trial_steps(tmp_path):
    header = (REPO / 'src/hv/windows/hv_trial.h').read_text().replace('#include "../../types.h"', '')
    source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
''' + header + r'''
int main(void)
{
    assert(hv_trial_parse("600") == 600 && hv_trial_parse("60\n") == 60);
    assert(hv_trial_parse("3600") == 3600 && !hv_trial_parse("3601") && !hv_trial_parse("59"));
    assert(!hv_trial_parse("") && !hv_trial_parse("-90") && !hv_trial_parse("90s"));
    assert(!hv_trial_parse("99999999999999999999"));
    /* the sleeps' own limit: a plain number in range, or the whole line counts for nothing */
    assert(hv_trial_parse("900,120") == 900 && hv_trial_parse("900,120\n") == 900);
    assert(!hv_trial_parse("900,") && !hv_trial_parse("900,9") && !hv_trial_parse("900,601"));
    assert(!hv_trial_parse("900,120s") && !hv_trial_parse(",120") && !hv_trial_parse("900,120,5"));
    assert(hv_trial_parse_sleep("900,120") == 120 && hv_trial_parse_sleep("900,600\n") == 600);
    assert(hv_trial_parse_sleep("900") == HV_TRIAL_SLEEP_S);
    assert(hv_trial_parse_sleep("900,9") == HV_TRIAL_SLEEP_S);

    const u64 f = 1000;
    struct hv_trial t = {0};
    /* never begun: every boot without wintrial= */
    assert(hv_trial_step(&t, ~0ull, f) == HV_TRIAL_NOTHING);
    hv_trial_begin(&t, 5000, f, 0);
    assert(hv_trial_step(&t, ~0ull, f) == HV_TRIAL_NOTHING);

    hv_trial_begin(&t, 5000, f, 100);
    unsigned feeds = 0, ends = 0;
    u64 last = 5000, gap = 0;
    for (u64 now = 5000; now < 5000 + 200 * f; now += 7) {
        enum hv_trial_event e = hv_trial_step(&t, now, f);
        if (e == HV_TRIAL_FEED) {
            assert(!ends);
            gap = now - last > gap ? now - last : gap;
            last = now;
            feeds++;
        } else if (e == HV_TRIAL_DEADLINE) {
            assert(now >= 105000 && now < 105007);
            ends++;
        }
    }
    /* the deadline once, nothing after it, and never near the watchdog's own period */
    assert(ends == 1 && feeds >= 9 && gap < HV_TRIAL_WDT_S * f / 2);

    /* a session that ends by itself is not ended again, nor fed */
    hv_trial_begin(&t, 0, f, 100);
    t.ending = true;
    assert(hv_trial_step(&t, 50 * f, f) == HV_TRIAL_NOTHING);
    assert(hv_trial_step(&t, 500 * f, f) == HV_TRIAL_NOTHING);

    /* a sleep past the limit: the counter ran through it, and the guest still gets its time */
    hv_trial_begin(&t, 0, f, 900);
    assert(hv_trial_step(&t, 150 * f, f) == HV_TRIAL_FEED);
    hv_trial_slept(&t, 1000 * f, f);
    assert(hv_trial_step(&t, 1150 * f, f) == HV_TRIAL_FEED);
    assert(hv_trial_step(&t, 1899 * f, f) == HV_TRIAL_FEED);
    /* one that did not move the counter, or moved it back, is nothing */
    hv_trial_slept(&t, 0, f);
    hv_trial_slept(&t, -(u64)5, f);
    assert(hv_trial_step(&t, 1900 * f, f) == HV_TRIAL_DEADLINE);
    /* and nothing moves the end of an ended one */
    hv_trial_slept(&t, 1000 * f, f);
    assert(t.deadline == 1900 * f);

    /* a guest that does nothing but sleep ends too */
    hv_trial_begin(&t, 0, f, 60);
    u64 at = 0;
    ends = 0;
    for (int i = 0; i < 100 && !ends; i++) {
        hv_trial_slept(&t, HV_TRIAL_SLEEP_S * f, f);
        at += HV_TRIAL_SLEEP_S * f + 1;
        ends = hv_trial_step(&t, at, f) == HV_TRIAL_DEADLINE;
    }
    assert(ends && at <= (60 + HV_TRIAL_SLEEP_ALL_S + HV_TRIAL_SLEEP_S + 1) * f);

    /* a lost core ends it at the next tick, slept or not */
    hv_trial_begin(&t, 0, f, 900);
    t.deadline = 0;
    hv_trial_slept(&t, 1000 * f, f);
    assert(hv_trial_step(&t, 1000 * f, f) == HV_TRIAL_DEADLINE);
    return 0;
}
'''
    binary = tmp_path / 'trial'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                    '-fsanitize=address,undefined', '-x', 'c', '-', '-o', str(binary)],
                   input=source, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def body(name):
    start = re.search(r'^\w[\w ()\*]*\b%s\([^;]*?\)\n\{' % name, HV, re.M).start()
    return HV[start:HV.index('\n}\n', start)]


def test_only_a_trial_boot_keeps_the_watchdog():
    start = body('hv_windows_trial_start')
    assert start.index('aura_trial_enabled()') < start.index('wdt_arm_backstop')
    assert 'if (!hv_windows_trial_start())\n        wdt_disable();' in HV
    # the first note of the session already says that the watchdog was read back
    assert re.search(r'if \(armed\)\n        pmu_win_note_flags\(PMU_WIN_FLAG_TRIAL\);', start)
    assert HV.index('if (!hv_windows_trial_start())') < HV.index('hv_exit_step(PMU_WIN_RUNNING);')


def test_the_flags_never_collide_with_a_step():
    header = (REPO / 'src/pmu_counter.h').read_text()
    flags = {n: int(v, 16) for n, v in re.findall(r'#define (PMU_WIN_FLAG_\w+)\s+(0x\w+)', header)}
    steps = {n: int(v, 16) for n, v in re.findall(r'#define (PMU_WIN_(?!FLAG|NOTE)\w+)\s+(0x\w+)', header)}
    assert len(flags) == 3 and len(steps) >= 13
    mask = sum(flags.values())
    assert mask == flags['PMU_WIN_FLAG_TRIAL'] | flags['PMU_WIN_FLAG_TRIAL_OFF'] | flags['PMU_WIN_FLAG_DEADLINE']
    assert not [n for n, v in steps.items() if v & mask]


def test_a_sleep_of_the_soc_is_short_and_not_counted():
    slept = body('hv_windows_trial_slept')
    assert 'hv_trial_slept(&hv_windows_trial, moved, mrs(CNTFRQ_EL0));' in slept
    soc = (REPO / 'src/hv/windows/hv_s2r_soc.c').read_text()
    # what the counter moved by, not what the PMU says: the limit is in the counter
    assert re.search(r'hv_windows_trial_slept\(s->after\.counter - s->before\.counter\);', soc)
    look = soc[soc.index('static enum hv_s2r_soc_verdict soc_look('):]
    assert look.index('hv_s2r_t8142_alarm_seconds(ms)') < look.index('hv_windows_trial_sleep_limit()') \
        < look.index('hv_s2r_soc_decide(st)')
    assert 'hv_windows_trial.active ? hv_windows_trial_sleep_s : 0' in body('hv_windows_trial_sleep_limit')


def test_the_tick_feeds_with_the_arm_that_started_it():
    tick = body('hv_windows_trial_tick')
    assert tick.count('wdt_arm_backstop(HV_TRIAL_WDT_S);') == 1 and 'wdt_arm_seconds' not in tick
    # and the watchdog that the end has to beat is the same
    end = body('hv_windows_end_guest')
    assert end.index('hv_windows_exit_once, 1') < end.index('wdt_arm_backstop(HV_TRIAL_WDT_S);') \
        < end.index('hv_exit_step(') < end.index('hv_windows_request_exit(2);')


def test_a_lost_core_ends_the_session_with_or_without_a_trial():
    fail = body('hv_windows_s2r_fail')
    # outside of a trial nothing else is recorded, and nothing for a guest without its own mu
    assert re.search(r'hv_windows_trial\.active \? !hv_windows_trial_observing\(\)\s*'
                     r': !lost \|\| !standalone_mu_active', fail)
    assert fail.index('hv_windows_exit_record(') < fail.index('hv_windows_core_lost, true')
    tick = body('hv_windows_trial_tick')
    assert tick.index('hv_windows_core_lost') < tick.index('hv_windows_end_guest(') \
        < tick.index('hv_windows_trial_observing()')


def test_power_off_restarts_in_a_trial_only():
    end = body('hv_windows_standalone_end')
    assert re.search(r'else if \(hv_windows_trial\.active\) \{[^}]*standalone_restart\(\);\n    \} else \{'
                     r'[^}]*hv_windows_standalone_power_off\(\);', end)


def test_the_exit_path_stops_the_feeding_first():
    exit_ = body('hv_windows_system_exit')
    assert exit_.index('hv_windows_trial.ending, true') < exit_.index('hv_s2r_soc_disarm();')


def test_exit_record(tmp_path):
    header = (REPO / 'src/hv/windows/hv_exit_record.h').read_text()
    header = header.replace('#include "../../types.h"', '')
    source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#define BIT(x) (1UL << (x))
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
''' + header + r'''
int main(void)
{
    struct hv_exit_record r = {
        .kind = HV_EXIT_GUEST_SYNC, .cpu = 9, .where = '.', .pc = 0xfffff80512345678,
        .esr = 0x5693c08006, .addr = 0xff40a280010, .spsr = 0x600003c5};
    static const u8 want[HV_EXIT_RECORD_LEN] = {
        0x39, '.', 0x78, 0x56, 0x34, 0x12, 0x05, 0xf8, 0x06, 0x80, 0xc0, 0x93,
        0x10, 0x00, 0x28, 0x0a, 0xf4, 0xc5};
    u8 raw[HV_EXIT_RECORD_LEN];
    hv_exit_record_encode(&r, raw);
    assert(!memcmp(raw, want, sizeof(raw)));

    /* only what ends the session stays; every kind fits its four bits */
    for (int k = HV_EXIT_START; k <= HV_EXIT_BUGCHECK; k++) /* the others: test_windows_s2r_test.py */
        assert(hv_exit_kind_is_fault(k) ==
               ((k >= HV_EXIT_GUEST_SYNC && k <= HV_EXIT_RESET) || k == HV_EXIT_BUGCHECK));
    assert(HV_EXIT_BUGCHECK < 16);

    /* what a resumed guest does with its interrupt controller, one bit each */
    assert(hv_exit_seen_bit(0xd538cc09, 1023) == HV_EXIT_SEEN_IAR1);
    assert(hv_exit_seen_bit(0xd538cc09, 27) == (HV_EXIT_SEEN_IAR1 | HV_EXIT_SEEN_INTID));
    assert(hv_exit_seen_bit(0xd518cce1, 0) == HV_EXIT_SEEN_IGRPEN1);
    assert(hv_exit_seen_bit(0xd518cba1, 0) == HV_EXIT_SEEN_SGI1R);
    assert(hv_exit_seen_bit(0xd5184600, 0) == HV_EXIT_SEEN_PMR);
    assert(hv_exit_seen_bit(0xd518cb20, 0) == HV_EXIT_SEEN_OTHER);

    /* HPFAR is stale for anything but a lower-EL abort */
    assert(hv_exit_abort_ipa(0x24ul << 26, 0xfffff80000000014, 0x40a2800) == 0x40a280014);
    assert(hv_exit_abort_ipa(0x20ul << 26, 0x14, 0x40a2800) == 0x40a280014);
    assert(!hv_exit_abort_ipa(0x2ful << 26, 0x14, 0x40a2800));
    return 0;
}
'''
    binary = tmp_path / 'record'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                    '-fsanitize=address,undefined', '-x', 'c', '-', '-o', str(binary)],
                   input=source, text=True, check=True)
    subprocess.run([str(binary)], check=True)
    pmu = (REPO / 'src/pmu_counter.h').read_text()
    assert re.search(r'#define PMU_NOTE_DETAIL_LEN 18\n', pmu)
    assert '#define HV_EXIT_RECORD_LEN 18\n' in header


def test_a_fault_is_recorded_before_anything_can_stall():
    fault = body('hv_windows_exit_fault')
    assert fault.index('hv_windows_exit_record(&r);') < fault.index('pmu_set_win_note(') < \
        fault.index('wdt_arm_backstop(HV_TRIAL_FAULT_S);')
    reset = body('hv_safe_reset')
    assert reset.index('hv_windows_exit_fault(') < reset.index('hv_fb_shadow_ctl')
    exc = (REPO / 'src/hv/windows/hv_exc.c').read_text()
    proxy = exc[exc.index('static void _hv_exc_proxy('):]
    assert proxy.index('hv_windows_exit_fault(') < proxy.index('hv_rendezvous();')
    el2 = (REPO / 'src/exception.c').read_text()
    for kind in ('HV_EXIT_OWN_SYNC', 'HV_EXIT_OWN_SERROR'):
        at = el2.index(kind)
        assert at < el2.index('Unhandled exception, rebooting', at) < el2.index('flush_and_reboot', at)


def test_the_guests_own_exit_is_on_record_first():
    exit_ = body('hv_windows_system_exit')
    # the watchdog bounds it, then the sleep state goes (the PMU's bus may be off while it is
    # armed), then the record
    assert exit_.index('wdt_arm_backstop(HV_TRIAL_EXIT_S)') < exit_.index('hv_s2r_soc_disarm();')
    assert exit_.index('hv_sleep_ctl(HV_SLEEP_CTL_RESUME)') < exit_.index('.kind = HV_EXIT_CALL')
    assert exit_.index('.kind = HV_EXIT_CALL') < exit_.index('hv_windows_request_exit(')
    # a restart of the guest's own is not a fault
    utils = (REPO / 'src/utils.c').read_text()
    assert re.search(r'if \(!guest_restart_here\(\)\)\n        hv_windows_exit_fault\(', utils)


def test_a_trial_does_not_hold_the_panel():
    assert re.search(r'if \(!hv_windows_trial_running\(\)\) \{\n[^}]*mdelay\(10000\);',
                     body('hv_safe_reset'))
    assert 'hv_fb_logstrip_fatal(hv_windows_trial_running() ? 0 : 60);' in \
        (REPO / 'src/utils.c').read_text()


def test_a_guest_crash_is_recorded_but_not_ended():
    crash = body('hv_windows_exit_bugcheck')
    assert '.kind = HV_EXIT_BUGCHECK' in crash
    assert '.ending' not in crash and 'wdt_arm' not in crash and 'pmu_set_win_note' not in crash


def test_a_bugcheck_record_says_where_it_happened(tmp_path):
    """The record has room for two of the four parameters: the instruction, not whatever comes first."""
    undef = (REPO / 'src/hv/windows/hv_exc_undef.c').read_text()
    start = undef.index('static void hv_bugcheck_place(')
    source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define ARGS 0xffffd000aabbcc00UL
static bool hv_read_guest32(u64 va, u32 *out)
{
    assert(va == ARGS + 28);
    *out = 5;
    return true;
}
''' + undef[start:undef.index('\n}\n', start) + 3] + r'''
static void check(u64 code, u64 p1, u64 p2, u64 p3, u64 p4, u64 want_where, u64 want_what)
{
    u64 where = p1, what = p2;
    hv_bugcheck_place(code, p1, p2, p3, p4, &where, &what);
    assert(where == want_where && what == want_what);
}
int main(void)
{
    check(0xd1, 0x10, 2, 0, 0xfffff80312345678, 0xfffff80312345678, 0x10);
    check(0x0a, 0x10, 2, 0, 0xfffff80312345678, 0xfffff80312345678, 0x10);
    check(0x50, 0x20, 0, 0xfffff80312345678, 2, 0xfffff80312345678, 0x20);
    check(0x7e, 0xc0000005, 0xfffff80312345678, 1, 2, 0xfffff80312345678, 0xc0000005);
    check(0x10e, 0xb, ARGS, 0xffffffffc01e0102, 0, 0xb00c01e0102, 5);
    check(0x10e, 0xb, 0, 0xffffffffc01e0102, 0, 0xb00c01e0102, 0xffffffff);
    check(0x10e, 0x3, 7, 8, 9, 3, 7);
    check(0x12, 1, 2, 3, 4, 1, 2);
    return 0;
}
'''
    binary = tmp_path / 'place'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                    '-x', 'c', '-', '-o', str(binary)], input=source, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def test_a_parked_cpu_watches_until_the_guest_starts_it():
    """Before that no CPU but the boot one can notice that the boot CPU has stopped."""
    session = body('hv_start_session')
    assert session.index('hv_windows_trial_watcher_start();') < session.index('hv_enter_guest(')
    assert 'if (!hv_windows_trial_observing())\n        return;' in body('hv_windows_trial_watcher_start')
    second = body('hv_start_secondary')
    assert second.index('hv_windows_trial_watcher_end(cpu)') < second.index('smp_wait_timed(cpu') < \
        second.index('watcher ? 0 : mmu_init_secondary(cpu)')
