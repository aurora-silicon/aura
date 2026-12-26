"""The standby steps one by one in a trial: src/hv/windows/hv_s2r_test.h and its callers."""
from pathlib import Path
import re
import subprocess

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / 'src/hv/windows'
HV = (SRC / 'hv.c').read_text()
S2R = (SRC / 'hv_s2r.c').read_text()
CPU = (SRC / 'hv_s2r_cpu.c').read_text()


def body(text, name):
    start = re.search(r'^\w[\w ()\*]*\b%s\([^;]*?\)\n\{' % name, text, re.M).start()
    return text[start:text.index('\n}\n', start)]


def test_schedule(tmp_path):
    header = (SRC / 'hv_s2r_test.h').read_text().replace('#include "../../types.h"', '')
    source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
''' + header + r'''
enum { F = 1000 };

/*
 * Runs it tick by tick. pass: steps that pass after 10 s; bad: the one that fails after 7 s.
 * *opened gets the steps that ran, as decimal digits in their order.
 */
static u32 run(struct hv_s2r_test *t, u32 pass, u32 bad, u32 *opened)
{
    u32 at = 0, last_close = 0;

    *opened = 0;
    for (u32 s = 0; s < 1000; s++) {
        bool passed = t->open && (pass >> (t->step - 1) & 1) && s - at >= 10;
        bool failed = t->open && t->step == bad && s - at >= 7;

        switch (hv_s2r_test_tick(t, (u64)s * F, F, passed, failed)) {
            case HV_S2R_TEST_OPEN:
                assert(s >= t->start_s && (!last_close || s - last_close >= HV_S2R_TEST_GAP_S));
                *opened = *opened * 10 + t->step;
                at = s;
                break;
            case HV_S2R_TEST_CLOSE:
                assert(!t->open && s - at >= HV_S2R_TEST_MIN_S);
                assert(s - at <= hv_s2r_test_budget_s(t->step));
                last_close = s;
                break;
            case HV_S2R_TEST_NOTHING:
                break;
        }
    }
    assert(t->done && !t->open);
    return last_close;
}

int main(void)
{
    struct hv_s2r_test t = {0};
    u32 opened;

    /* no line: never anything */
    assert(hv_s2r_test_tick(&t, ~0ull, F, true, true) == HV_S2R_TEST_NOTHING);

    assert(hv_s2r_test_parse("300", &t) && t.start_s == 300 && t.order[0] == 1);
    assert(hv_s2r_test_parse("60:14\n", &t) && t.start_s == 60);
    assert(t.order[0] == 1 && t.order[1] == 4 && !t.order[2]);
    static const char *const wrong[] = {"",       ":",      "0",      "300:",    "300:0",   "300:6",
                                        "300:3",  "300:124x",
                                        "300:11", "300:12421", "-1",  "3001",    "300s",    "300:1x",
                                        " 300",   "300:1:1", "99999999999", "300 5", "300:1 4", "300:134",
                                        "300:5",  "300:1245"};
    struct hv_s2r_test kept = t;
    for (unsigned i = 0; i < sizeof(wrong) / sizeof(*wrong); i++)
        assert(!hv_s2r_test_parse(wrong[i], &t) && t.start_s == kept.start_s &&
               t.order[1] == kept.order[1]);

    /* all pass: each once, and well within the trial */
    assert(hv_s2r_test_parse("300", &t));
    hv_s2r_test_begin(&t, 0, F);
    assert(run(&t, 0xf, 0, &opened) < 360 && opened == 124);
    for (u32 i = 1; i < HV_S2R_TEST_STEPS; i++)
        assert(t.result[i] == (i == HV_S2R_TEST_NO_STEP ? HV_S2R_TEST_NOT_RUN
                                                       : HV_S2R_TEST_PASSED));

    /* none passes or fails: the time of each is up, and the next one still runs */
    assert(hv_s2r_test_parse("300", &t));
    hv_s2r_test_begin(&t, 0, F);
    assert(run(&t, 0, 0, &opened) <= 500 && opened == 124);
    for (u32 i = 1; i < HV_S2R_TEST_STEPS; i++)
        assert(t.result[i] == (i == HV_S2R_TEST_NO_STEP ? HV_S2R_TEST_NOT_RUN
                                                       : HV_S2R_TEST_TIME_UP));

    /* a failure ends all of it */
    assert(hv_s2r_test_parse("300", &t));
    hv_s2r_test_begin(&t, 0, F);
    run(&t, 0xf, HV_S2R_TEST_CYCLE, &opened);
    assert(opened == 12 && t.result[HV_S2R_TEST_REHEARSE] == HV_S2R_TEST_PASSED);
    assert(t.result[HV_S2R_TEST_CYCLE] == HV_S2R_TEST_FAILED && !t.result[HV_S2R_TEST_WHOLE]);

    /* only the steps asked for, in the order asked for */
    assert(hv_s2r_test_parse("300:421", &t));
    hv_s2r_test_begin(&t, 0, F);
    run(&t, 0xf, 0, &opened);
    assert(opened == 421);

    /* every `where` is apart from the tick's letters and the exit's steps */
    for (u32 s = 1; s < HV_S2R_TEST_STEPS; s++)
        for (u32 p = HV_S2R_PHASE_ASK; p <= HV_S2R_PHASE_COMPARE; p++)
            assert(hv_s2r_test_where(s, p) == (0x80 | s << 4 | p));
    for (u32 p = HV_S2R_SOC_PHASE_CHECK; p <= HV_S2R_SOC_PHASE_WAIT; p++)
        assert(hv_s2r_test_where(HV_S2R_STEP_SOC, p) == (0xe0 | p));
    assert(HV_S2R_STEP_SOC >= HV_S2R_TEST_STEPS && HV_S2R_SOC_PHASE_WAIT == 15);
    assert(hv_s2r_test_fail_word(HV_S2R_FAIL_FREEZE, 0xffffffff) == 0x4fffffff);
    return 0;
}
'''
    binary = tmp_path / 's2r_test'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                    '-Wno-unused-function', '-fsanitize=address,undefined', '-x', 'c', '-', '-o',
                    str(binary)], input=source, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def test_only_a_trial_runs_it():
    assert 'hv_windows_trial_running()' in body(S2R, 'hv_s2r_test_armed')
    assert '!hv_s2r_test_armed()' in body(S2R, 'hv_s2r_test_poll')
    start = body(HV, 'hv_windows_trial_start')
    assert start.index('hv_trial_begin(') < start.index('hv_s2r_test_start(')
    for name in ('hv_windows_s2r_mark', 'hv_windows_s2r_fail'):
        assert '!hv_windows_trial_observing()' in body(HV, name)


def test_the_guest_cannot_open_or_close_the_tests_epochs():
    ctl = body(HV, 'hv_standby_ctl')
    enter = ctl[ctl.index('HV_STANDBY_CTL_ENTER'):]
    assert enter.index('hv_s2r_test_armed()') < enter.index('hv_standby_enter();')
    assert re.search(r'if \(!hv_s2r_test_armed\(\)\)\s+hv_standby_leave\(\);', ctl)
    assert body(S2R, 'hv_s2r_limit_mode').count('!hv_s2r_test_armed()') == 2


def test_the_soc_never_sleeps_in_it():
    freeze = body(CPU, 's2r_freeze')
    assert 'const bool soc = s2r_boot && !hv_s2r_test_now();' in freeze
    assert re.search(r'if \(soc\)\s+slept = hv_s2r_soc_try\(', freeze)
    assert CPU.count('hv_s2r_soc_try(') == 1


def test_an_attempt_is_marked_before_a_core_is_asked():
    for name in ('s2r_cpu_turn', 's2r_freeze'):
        text = body(CPU, name)
        # an SError's record takes the attempt from s2r_try once the mark is there
        assert text.index('s2r_attempt_begin(') < text.index('hv_windows_s2r_mark(') \
            < text.index('s2r_cpu_ask(')
        assert text.index('s2r_cpu_back(') < text.index('hv_windows_s2r_mark_end();',
                                                       text.index('HV_S2R_PHASE_COMPARE'))
    # a core that is lost is on record before anything is printed about it
    back = body(CPU, 's2r_cpu_back')
    assert back.index('hv_windows_s2r_fail(') < back.index('printf(')
    same = body(CPU, 's2r_cpu_same')
    assert same.index('hv_windows_s2r_fail(') < same.index('printf(')


def test_nothing_touches_a_cores_debug_block():
    # its first write ends in an L2 error under Windows, with the debug locks shut or open
    for name in ('hv_s2r.c', 'hv_s2r_cpu.c', 'hv_s2r_cpu.h', 'hv_s2r_soc.c', 'hv_s2r_t8142.c',
                 'hv_s2r_t8142_commit.c'):
        text = (SRC / name).read_text()
        assert not re.search(r'EDLAR|EDPRCR|OSLAR|OSDLR|0x210010000', text), name


def test_a_core_that_comes_through_its_reset_twice_never_resumes_the_guest_again():
    wake = body(CPU, 's2r_cpu_wake')
    twice = wake.index('__atomic_fetch_add(&c->resets, 1')
    assert twice < wake.index('s2r_cpu_twice(c);') < wake.index('hv_s2r_ctx_resume(')
    assert 'c->resets = 0;' in body(CPU, 's2r_cpu_ask')
    lost = body(CPU, 's2r_cpu_twice')
    assert lost.index('s2r_cpu_stop_all();') < lost.index('HV_S2R_FAIL_TWICE') \
        < lost.index('while (1)')


def test_an_serrors_record_is_written_before_more_is_read():
    fault = body(HV, 'hv_windows_exit_fault')
    assert fault.index('hv_windows_exit_record(&r);') < fault.index('pmu_set_win_note(') \
        < fault.index('wdt_arm_backstop(HV_TRIAL_FAULT_S);') < fault.index('hv_windows_exit_serror(')
    # the reads can trap, which takes the registers of the exception in hand
    serror = body(HV, 'hv_windows_exit_serror')
    read = serror.index('hv_windows_l2c_err_read(')
    for reg in ('ELR_EL2', 'SPSR_EL2', 'ESR_EL2', 'FAR_EL2'):
        assert serror.index(f'mrs({reg})') < read < serror.index(f'msr({reg},')
    guarded = body(HV, 'hv_windows_l2c_err_read')
    assert guarded.index('exc_guard = GUARD_MARK | GUARD_SILENT') < guarded.index('mrs(') < \
        guarded.rindex('mrs(') < guarded.index('exc_guard = saved')
    # a write would clear the error
    assert 'msr(SYS_IMP_APL_L2C' not in serror and 'msr(' not in guarded


def test_what_an_serror_says_can_be_read_back(tmp_path):
    header = (SRC / 'hv_exit_record.h').read_text().replace('#include "../../types.h"', '')
    source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define BIT(x) (1UL << (x))
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
''' + header + r'''
int main(void)
{
    struct hv_exit_s2r_serror s = {.core = 15};

    assert(hv_exit_s2r_serror_word(&s) == 0xf);
    s = (struct hv_exit_s2r_serror){.core = 3, .state = 7, .resets = 1, .order = 2,
                                    .attempts = 99, .results = 0x41, .held = true, .l2c = true,
                                    .l2c_sts = 0x82, .l2c_adr = 0x30240a28004};
    assert(hv_exit_s2r_serror_word(&s) == 0xf241f9f3);
    s.resets = ~0u, s.order = 3;
    assert(hv_exit_s2r_serror_word(&s) == 0xf341fff3);

    /* the steps that passed never touch a bit that an SPSR of either level can have */
    assert(hv_exit_s2r_passed(0x45) == 0x32 && !hv_exit_s2r_passed(0xaa) &&
           !hv_exit_s2r_passed(0xff) && hv_exit_s2r_passed(0x5) == 0x12 &&
           hv_exit_s2r_passed(0x10) == 0);
    assert(!(hv_exit_s2r_passed(0x55) & 0xcd));

    struct hv_exit_record r = {.kind = HV_EXIT_S2R_SERROR, .cpu = 6, .where = 0xa2,
                               .pc = 0xfffff80223889700, .esr = 0xf241f9f3,
                               .addr = 0x30240a28004, .spsr = 0x44};
    u8 raw[HV_EXIT_RECORD_LEN];

    hv_exit_record_encode(&r, raw);
    assert(hv_exit_kind_is_fault(r.kind) && r.kind < 16);
    for (unsigned i = 0; i < sizeof(raw); i++)
        printf("%02x", raw[i]);
    return 0;
}
'''
    binary = tmp_path / 'serror'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                    '-fsanitize=address,undefined', '-x', 'c', '-', '-o', str(binary)],
                   input=source, text=True, check=True)
    raw = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout
    assert raw == 'f6a200978823' + '02f8' + 'f3f941f2' + '0480a24002' + '44'


def test_the_results_outlive_a_restart_the_guest_asks_for():
    exit_ = body(HV, 'hv_windows_system_exit')
    call = exit_[exit_.index('.kind = HV_EXIT_CALL'):]
    assert call.index('hv_s2r_test_record(&r.esr, &r.addr)') < call.index('hv_s2r_test_rehearsed()') \
        < call.index('hv_windows_exit_record(&r);') < call.index('hv_exit_step(')


def test_why_freezes_were_not_taken(tmp_path):
    source = r'''
#include <assert.h>
#include "hv_s2r_cpu.h"
int main(void)
{
    unsigned int not[HV_S2R_FREEZE_VERDICTS] = {0};

    assert(hv_s2r_freeze_not_byte(not) == 0);
    not[HV_S2R_FREEZE_OK] = 99; /* never a reason */
    assert(hv_s2r_freeze_not_byte(not) == 0);
    not[HV_S2R_FREEZE_TIMER] = 1;
    assert(hv_s2r_freeze_not_byte(not) == (1 << 3 | HV_S2R_FREEZE_TIMER));
    not[HV_S2R_FREEZE_AWAKE] = 5999;
    assert(hv_s2r_freeze_not_byte(not) == (13 << 3 | HV_S2R_FREEZE_AWAKE));
    not[HV_S2R_FREEZE_PENDING] = ~0u;
    assert(hv_s2r_freeze_not_byte(not) == (31 << 3 | HV_S2R_FREEZE_PENDING));
    assert(HV_S2R_FREEZE_VERDICTS <= 8);
    return 0;
}
'''
    binary = tmp_path / 'not'
    subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                    '-Wno-unused-parameter', '-I', str(SRC), '-x', 'c', '-', '-o', str(binary)],
                   input=source, text=True, check=True)
    subprocess.run([str(binary)], check=True)
