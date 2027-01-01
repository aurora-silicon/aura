# SPDX-License-Identifier: MIT
"""winsleep=5, the SoC's sleep under Modern Standby (src/hv/windows/hv_s2r_soc.h).

The decisions are compiled and run: each gate must stop a sleep on its own, a timer's compare
value must never wrap when the clock is corrected, and the way back must name the first thing
that did not come back.  The order of the steps around the commit, and that the wake sets the
watchdog before anything else, are source rules: the steps themselves are tested against a
simulated SoC in test_windows_s2r_t8142*.py.  Numbers in the comments are the header's failure
modes.
"""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <string.h>
#include "hv_s2r_soc.h"
#include "hv_s2r_t8142_dispext.h"

#define VALID (1ULL << 63)

static struct hv_s2r_soc_state clear(void)
{
    struct hv_s2r_soc_state s = {
        .ready = 1, .proven = 1, .allowed = 1, .reasons = VALID, .alarm = 60,
        .now = 1000, .not_before = 1000, .pcie_ready = 1, .smc_buffer = 1,
    };
    return s;
}

static void gates(void)
{
    struct hv_s2r_soc_state s = clear();

    assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_OK);

    /* each gate stops it alone */
    s = clear(); s.ready = 0;        assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_OFF);
    s = clear(); s.stopped = 1;      assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_STOPPED);
    s = clear(); s.proven = 0;       assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_UNPROVEN);
    s = clear(); s.allowed = 0;      assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_NOT_ALLOWED);
    s = clear(); s.alarm = 0;        assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_TOO_SOON);
    s = clear(); s.pending = 1;      assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_PENDING);
    s = clear(); s.not_before = 1001; assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_BACKOFF);
    s = clear(); s.pcie_ready = 0;   assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_PCIE);
    s = clear(); s.smc_buffer = 0;   assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_SMC_NO_BUFFER);
    s = clear(); s.smc_owed = 1;     assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_SMC_OWED);

    /* 18: no buffer is a standing reason, below the guest's own allowance */
    s = clear(); s.smc_buffer = 0; s.allowed = 0;
    assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_NOT_ALLOWED);

    /* 19: the guest's SMC steps are a standing reason too, below its allowance; with no buffer
     * at all, that is the reason given */
    s = clear(); s.smc_owed = 1; s.allowed = 0;
    assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_NOT_ALLOWED);
    s = clear(); s.smc_owed = 1; s.smc_buffer = 0;
    assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_SMC_NO_BUFFER);
    s = clear(); s.smc_owed = 1; s.reasons = 0;
    assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_SMC_OWED);

    /* 3: any reason at all, or an answer without VALID (a firmware without the query) */
    for (int bit = 0; bit < 63; bit++) {
        s = clear();
        s.reasons = VALID | (1ULL << bit);
        assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_BLOCKED);
    }
    s = clear(); s.reasons = 0;      assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_BLOCKED);

    /* 2: a stop holds whatever else is clear */
    s = clear(); s.stopped = 1; s.not_before = 0;
    assert(hv_s2r_soc_decide(&s) == HV_S2R_SOC_STOPPED);

    /* the verdicts and failures fit their report fields */
    assert(HV_S2R_SOC_VERDICTS <= 32 && HV_S2R_SOC_FAILURES <= 16);
}

static void deadlines(void)
{
    const unsigned long long ghz = 1000000000ULL;

    assert(hv_s2r_soc_ms_left(HV_S2R_SOC_NO_DEADLINE, 5, ghz) == HV_S2R_SOC_NO_DEADLINE);
    assert(hv_s2r_soc_ms_left(100, 100, ghz) == 0);
    assert(hv_s2r_soc_ms_left(100, 200, ghz) == 0); /* passed: due, never far */
    assert(hv_s2r_soc_ms_left(30 * ghz + 5, 5, ghz) == 30000);
    assert(hv_s2r_soc_ms_left(ghz - 1, 0, ghz) == 999); /* rounds to the early side */
    assert(hv_s2r_soc_ms_left(24000000, 0, 24000000) == 1000);
    assert(hv_s2r_soc_ms_left(100, 0, 0) == 0); /* no frequency: never a long sleep */
}

/* 13 */
static void shifts(void)
{
    const unsigned long long top = ~0ULL;

    assert(hv_s2r_soc_shift(1000, 0) == 1000);
    assert(hv_s2r_soc_shift(1000, -300ULL) == 700);
    assert(hv_s2r_soc_shift(1000, 300) == 1300);
    assert(hv_s2r_soc_shift(1000, -1000ULL) == 0);
    assert(hv_s2r_soc_shift(1000, -1001ULL) == 0);   /* due now, not 2^64 - 1 */
    assert(hv_s2r_soc_shift(0, -5ULL) == 0);
    assert(hv_s2r_soc_shift(top, 5) == top);         /* never stays never */
    assert(hv_s2r_soc_shift(top - 2, 5) == top);
    assert(hv_s2r_soc_shift(top, -5ULL) == top - 5); /* still far */
    /* CNTVOFF is an offset, not a deadline: it is moved by hv_add_time(), not by this */
}

/* 1 */
static void windows(void)
{
    assert(hv_s2r_soc_window_ok(0x380700000ULL, 0, 0x18000, 0x380700000ULL, 0x18000));
    assert(hv_s2r_soc_window_ok(0x382000000ULL, 0x70c000, 8, 0x382000000ULL, 0x1000000));
    assert(!hv_s2r_soc_window_ok(0x380700000ULL, 0, 0x18000, 0x380700000ULL, 0x17ffc));
    assert(!hv_s2r_soc_window_ok(0x380700000ULL, 0, 0x4, 0x380704000ULL, 0x18000));
    assert(!hv_s2r_soc_window_ok(0x380700000ULL, 0, 0, 0x380700000ULL, 0x18000));
    assert(!hv_s2r_soc_window_ok(0x1000, 0xfffffffcU, 8, 0x1000, 0xffffffffULL));
}

/* 12, 13: the first thing that did not come back */
static void judge(void)
{
    struct hv_s2r_soc_after a;

    memset(&a, 0, sizeof(a));
    assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_WHOLE);
    a.clock_flags = 1 | 2; /* the counters were corrected, and nothing more */
    assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_WHOLE);
    a.clock_flags = 4;     /* NO_LENGTH */
    assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_FAIL_CLOCK);
    a.rtc_ret = -1;        assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_FAIL_ALARM);
    a.sep_lost = 1;        assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_FAIL_SEP);
    a.mtp_lost = 1;        assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_FAIL_MTP);
    a.fabric_ret = -5;     assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_FAIL_FABRIC);
    a.pcie_late = 4;       assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_FAIL_PCIE);
    a.cfg_lost = 1;        assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_FAIL_MEMORY);
    a.ps_late = 2;         assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_FAIL_DOMAIN);
    a.cluster_late = 1;    assert(hv_s2r_soc_judge(&a) == HV_S2R_SOC_FAIL_CLUSTER);
}

/*
 * 16: never 0, so a driver tells "no sleep yet" from "no such op"; neither the count nor the tag
 * reaches bit 63 or the other's bits.  17: a fresh boot (a hibernation's resume) differs from the
 * boot before it at the same count.
 */
static void generation(void)
{
    unsigned long long t1, t2, t3, ticks;
    int collisions = 0;

    assert(hv_s2r_soc_generation_word(0, 0) == VALID);
    assert(hv_s2r_soc_generation_word(0, 3) == (VALID | 3));
    assert(hv_s2r_soc_generation_word(5, 3) == (VALID | (5ULL << 32) | 3));
    assert(hv_s2r_soc_generation_word(~0ULL, ~0ULL) == ~0ULL);
    assert(hv_s2r_soc_generation_word(0, VALID) == VALID);
    assert(hv_s2r_soc_generation_word(0, 1ULL << 32) == VALID);      /* the count stays low */
    assert(hv_s2r_soc_generation_word(1ULL << 31, 0) == VALID);      /* the tag stays below 63 */
    assert(hv_s2r_soc_generation_word(7, 0) != hv_s2r_soc_generation_word(8, 0));

    /* The tag takes the seed and the counter both, and lands in its 31 bits. */
    t1 = hv_s2r_soc_boot_tag(0, 1000);
    t2 = hv_s2r_soc_boot_tag(0, 1001);
    t3 = hv_s2r_soc_boot_tag(1, 1000);
    assert(t1 != t2 && t1 != t3 && t2 != t3);
    assert((t1 | t2 | t3) <= HV_S2R_SOC_GEN_TAG);
    /* No seed, boots a few ticks apart: they still differ (no seed reads as 0). */
    for (ticks = 1; ticks < 4096; ticks++)
        if (hv_s2r_soc_boot_tag(0, ticks) == hv_s2r_soc_boot_tag(0, ticks - 1))
            collisions++;
    assert(collisions == 0);
}

/* 24, 5: the detail word, each field in its place and none in its neighbour's */
static void detail(void)
{
    struct hv_s2r_soc_soon n = {0};

    assert(hv_s2r_soc_detail_word(0, 0, &n) == VALID);
    assert(hv_s2r_soc_detail_word(0x7f01, 0, &n) == (VALID | 0x7f01));
    assert(hv_s2r_soc_detail_word(~0u, 0, &n) == (VALID | 0xffff));
    assert(hv_s2r_soc_detail_word(0, 2, &n) == (VALID | (2ULL << 16)));
    assert(hv_s2r_soc_detail_word(0, ~0u, &n) == (VALID | (0xffULL << 16)));
    n = (struct hv_s2r_soc_soon){.tries = 3, .near_ms = 1, .far_ms = 9999};
    assert(hv_s2r_soc_detail_word(0, 0, &n) == (VALID | (3ULL << 24) | (9999ULL << 40)));
    n = (struct hv_s2r_soc_soon){.tries = ~0u, .far_ms = ~0ULL};
    assert(hv_s2r_soc_detail_word(~0u, ~0u, &n) == ~0ULL);
    /* 28: no refusal for a display port reads as one for the engines */
    assert(HV_S2R_SOC_DETAIL_ENGINES <= 0xffu);
    assert(HV_S2R_SOC_DETAIL_ENGINES >= 1u << HV_S2R_T8142_DISPEXT_PORTS);
}

/* 5: an epoch's too-soon deadlines, for its report: a driver's poll shows as its period */
static void soon(void)
{
    struct hv_s2r_soc_soon n = {0};

    hv_s2r_soc_soon_note(&n, 1999);
    assert(n.tries == 1 && n.near_ms == 1999 && n.far_ms == 1999);
    hv_s2r_soc_soon_note(&n, 0);
    hv_s2r_soc_soon_note(&n, 9999);
    hv_s2r_soc_soon_note(&n, 500);
    assert(n.tries == 4 && n.near_ms == 0 && n.far_ms == 9999);
    /* the first note sets both ends, whatever a cleared one holds */
    n = (struct hv_s2r_soc_soon){0};
    hv_s2r_soc_soon_note(&n, 7000);
    assert(n.near_ms == 7000 && n.far_ms == 7000);
    n.tries = ~0u;
    hv_s2r_soc_soon_note(&n, 3);
    assert(n.tries == ~0u && n.near_ms == 3); /* saturates, keeps noting */
}

int main(void)
{
    gates();
    detail();
    soon();
    generation();
    deadlines();
    shifts();
    windows();
    judge();
    return 0;
}
"""


LOOK = "static enum hv_s2r_soc_verdict soc_look("


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def body(text, signature):
    start = text.index("{", text.index(signature))
    depth = 0
    for i in range(start, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(signature)


def in_order(text, calls):
    at = -1
    for call in calls:
        i = text.find(call, at + 1)
        assert i > at, f"{call} out of order"
        at = i


def test_decisions(tmp_path):
    src = tmp_path / "soc.c"
    src.write_text(HARNESS)
    exe = tmp_path / "soc"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", f"-I{WIN}",
                    str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)


def test_down_in_the_commit_modules_order():
    """hv_s2r_t8142_commit.h's order, with the boot core's reset armed before the first step
    (9), every AIC line masked by the save before anything is lowered (14), and the caches
    cleaned last (8).  As the Linux driver, the boot core quiets its timers and PMU interrupts and
    arms the deep WFI, but sets no C1_6 power-down of its own: the SoC takes it."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    down = body(soc, "static u64 s2r_soc_down(void *arg)")
    in_order(down, [
        "hv_windows_mtp_soc_save(", "hv_sep_soc_save(", "hv_windows_n1_quiet(",
        "hv_s2r_smc_prepare(", "s2r_soc_clean(",
        "hv_s2r_cpu_boot_arm(", "hv_s2r_t8142_prepare(", "hv_s2r_aic_save(", "hv_sep_soc_stop(",
        "soc_pins_save(", "hv_s2r_t8142_arm(", "hv_s2r_t8142_match(",
        "hv_s2r_smc_stop(", "hv_s2r_cpu_off(s->others)", "hv_s2r_t8142_extra_down(",
        "hv_s2r_t8142_usb_down(", "hv_s2r_t8142_pcie_down(", "hv_s2r_t8142_pmp_down(",
        "s2r_soc_clean_data(", "hv_s2r_t8142_last_watchdog(", "hv_s2r_t8142_memory_down(",
        "hv_s2r_t8142_power_down(", "s2r_soc_clean_last(", "hv_s2r_t8142_go(",
        "hv_s2r_t8142_alarm(", "C1_6_POWER_DOWN", "SYS_IMP_APL_PMCR0", "SYS_IMP_APL_UPMCR0",
        "DEEP_SLEEP_ENABLE", "cpu_wfi_stateless()", "hv_s2r_aic_take(",
    ])
    # 7: a refusal by prepare() has nothing to undo; one by the AIC has prepare's to undo
    refuse = down[down.index("hv_s2r_t8142_prepare("):down.index("hv_s2r_t8142_extra_down(")]
    assert "hv_s2r_t8142_finish(" in refuse
    assert refuse.index("hv_s2r_aic_save(") < refuse.index("hv_s2r_t8142_finish(")
    # the reset reads the context with the MMU off: cleaned once its magic is set
    last = body(soc, "static void s2r_soc_clean_last(struct s2r_soc *s)")
    in_order(last, ["S2R_SOC_MAGIC", "dc_civac_range(", "hv_s2r_cpu_boot_clean("])
    # and no megabytes of it: the engine's time for the cores' last WFI runs by then
    assert "_data_start" not in last and "soc_cfg" not in last
    # after the commit there is no way out of the last wait
    after_go = down[down.index("hv_s2r_t8142_go("):]
    assert "return" not in after_go
    # 18: the SMC's refusal comes before anything is armed, so it has nothing to undo; once it
    # is warned there is no refusal left (hv_s2r_smc.h, 1)
    smc = down[:down.index("s2r_soc_clean(")]
    assert "return 0" in smc and "hv_s2r_cpu_boot_arm(" not in smc
    assert "return" not in down[down.index("hv_s2r_smc_stop("):]
    # the other cores last of all but the power (hv_s2r_cpu.h, 1): one that is off stays off
    # until the SoC has slept
    assert down.rindex("return") < down.index("hv_s2r_t8142_arm(") < down.index("hv_s2r_cpu_off(")
    assert down.count("hv_s2r_smc_stop(") == 1


RADIO = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (1ULL << (n))
#define DAIF 0
#define ISR_EL1 1
static u64 sys[2] = {0x3c0, 0};
#define mrs(r) (sys[r])
#define msr(r, v) (sys[r] = (v))
#define sysop(s) ((void)0)
#define PAD  0x10ULL
#define PORT 0x1000ULL
#define ECAM 0x2000ULL
enum { GUARD_OFF, GUARD_ON } exc_guard;
static bool n1_prepared;
static u32 pad, link, root;
static u64 fault;
static int clean, past_pin;
static int n1_read(u64 a, unsigned w, u32 *v)
{
    (void)w;
    assert(sys[DAIF] == 0x2c0);                  /* its SError is taken here, nothing else is */
    past_pin += a != PAD;
    *v = a == PAD ? pad : a == PORT + 0x208 ? link : a == ECAM + 4 ? root : ~0u;
    return a == fault ? -1 : 0;
}
static int n1_endpoints_clean(void) { past_pin++; return clean ? 0 : -1; }
FN
int main(void)
{
    pad = 3; link = 1; root = 6;
    assert(hv_windows_n1_quiet() && !past_pin);  /* never the guest's */
    n1_prepared = true;
    assert(!hv_windows_n1_quiet());              /* a radio that runs */
    clean = 1; assert(hv_windows_n1_quiet());    /* cold, as aura hands it over */
    clean = 0; root = 2; assert(hv_windows_n1_quiet()); root = 6;
    link = 0; assert(hv_windows_n1_quiet()); link = 1;
    /* held in reset: the port, which has no clock after a sleep, is not read */
    pad = 0x402; past_pin = 0; assert(hv_windows_n1_quiet() && !past_pin); pad = 3;
    clean = 1;                                   /* a read that faults is no answer */
    fault = PAD; assert(!hv_windows_n1_quiet());
    fault = PORT + 0x208; assert(!hv_windows_n1_quiet());
    fault = ECAM + 4; assert(!hv_windows_n1_quiet());
    fault = 0; exc_guard = GUARD_ON; assert(!hv_windows_n1_quiet());
    exc_guard = GUARD_OFF; assert(hv_windows_n1_quiet() && sys[DAIF] == 0x3c0);
    sys[ISR_EL1] = 0x100; past_pin = 0;          /* somebody else's is not this read's */
    assert(!hv_windows_n1_quiet() && !past_pin);
    return 0;
}
"""


def test_radio_must_be_quiet(tmp_path):
    """26: compiled from the file; the steps after it have the refusal to themselves."""
    n1 = (WIN / "windows_n1.c").read_text()
    heads = ["static bool n1_quiet_now(void)", "bool hv_windows_n1_quiet(void)"]
    src = tmp_path / "radio.c"
    src.write_text(RADIO.replace("FN", "\n".join(h + "\n" + body(n1, h) for h in heads) + "\n"))
    exe = tmp_path / "radio"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Werror", str(src), "-o", str(exe)],
                   check=True)
    subprocess.run([str(exe)], check=True)
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    assert "v == HV_S2R_SOC_RADIO" in body(soc, "static bool soc_backs_off(")


def test_slc_off_for_all_of_it():
    """8: it loses its power, and nothing but aura can set it up again after."""
    tried = body(no_comments((WIN / "hv_s2r_soc.c").read_text()), "int hv_s2r_soc_try(")
    in_order(tried, ["hv_sleep_pre_s2r(&slc_off)", "if (!slc_off)", "hv_sleep_post_s2r(",
                     "return soc_not(HV_S2R_SOC_REFUSED", "hv_s2r_cpu_boot_cycle(",
                     "hv_sleep_post_s2r("])
    sleep = no_comments((WIN / "hv_sleep.c").read_text())
    pre = body(sleep, "bool hv_sleep_pre_s2r(bool *slc_off)")
    in_order(pre, ["hv_sleep_resume_from(true)", "hv_sleep_slc_ways_off_locked("])
    assert "ways_on" not in pre and "hv_sleep_resume()" not in pre
    in_order(body(sleep, "void hv_sleep_post_s2r(bool was_prepared)"),
             ["hv_sleep_slc_ways_on_locked(", "hv_sleep_prepare()"])


def test_wake_sets_the_watchdog_first():
    """10: before anything that could hang, and before the context is trusted."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    early = body(soc, "static void s2r_soc_early(void *arg)")
    in_order(early, ["hv_s2r_t8142_watchdog(", "S2R_SOC_MAGIC", "reboot()"])


def test_up_in_order_and_time_fixed_before_any_core_runs():
    """12 to 14: the AIC back first, as the Linux driver's apple_sleep_return() does, then the
    hardware, the PMU's clock read in finish(), and every saved timer moved before the boot
    core or any other is restored."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    up = body(soc, "static void s2r_soc_up(void *arg)")
    in_order(up, [
        "hv_s2r_aic_restore(", "hv_s2r_t8142_up(", "hv_s2r_t8142_woke(",
        "hv_s2r_t8142_restore_early(", "hv_s2r_cpu_start(s->others)", "hv_s2r_t8142_pcie_up(",
        "soc_pins_restore(", "hv_windows_n1_after_sleep(", "hv_s2r_smc_wake(",
        "hv_s2r_smc_word(", "hv_windows_mtp_soc_woke(", "hv_sep_soc_woke(",
        "hv_s2r_t8142_restore_late(", "soc_usb_restore(", "hv_s2r_t8142_finish(",
        "hv_s2r_clock_judge(",
        "hv_s2r_cpu_shift_saved(", "hv_add_time(", "timer_windows_offset",
        "hv_timer_skew -= s->k.virt_add",
    ])
    cpu = no_comments((WIN / "hv_s2r_cpu.c").read_text())
    boot = body(cpu, "enum hv_s2r_cpu_boot hv_s2r_cpu_boot_cycle(")
    in_order(boot, ["hv_s2r_ctx_call(", "up(arg)", "hv_vcpu_snapshot_restore_host(",
                    "s2r_el2_restore(", "hv_vcpu_snapshot_restore_guest("])
    # the other cores are started by then, but put nothing back before the freeze's word, which
    # comes after the shift above (hv_s2r_cpu.h, 14)
    in_order(body(cpu, "static void s2r_cpu_put_back("), ["&c->go", "restore_host("])
    freeze = body(cpu, "static void s2r_freeze(u64 cores)")
    in_order(freeze, ["hv_s2r_soc_try(", "->go, 1", "s2r_cpu_back("])
    assert cpu.count("->go, 1") == 1 and "go" not in body(cpu, "void hv_s2r_cpu_start(")


def test_how_far_a_sleep_got_is_on_record():
    """11: the marks go out as the sleep's own writes, as the generic ones would touch the power
    of the PMU's bus, and none between the last watchdog and the PMU's return."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    assert "hv_s2r_t8142_note(" in body(soc, "static void s2r_soc_phase(")
    for name in ("static u64 s2r_soc_down(void *arg)", "static void s2r_soc_up(void *arg)"):
        assert "hv_windows_s2r_phase(" not in body(soc, name), name
    down = body(soc, "static u64 s2r_soc_down(void *arg)")
    in_order(down, ["hv_s2r_t8142_prepare(", "hv_sep_soc_stop(", "PHASE_ARMED", "PHASE_COPROC",
                    "PHASE_SMC", "PHASE_CPUS", "PHASE_IO", "PHASE_LAST",
                    "hv_s2r_t8142_last_watchdog("])
    assert "PHASE_" not in down[down.index("hv_s2r_t8142_last_watchdog("):]
    assert "PHASE_" not in down[:down.index("hv_s2r_t8142_prepare(")]
    up = body(soc, "static void s2r_soc_up(void *arg)")
    in_order(up, ["hv_s2r_t8142_woke(", "PHASE_UP", "PHASE_START", "PHASE_PCIE_UP",
                  "PHASE_SSD_UP", "PHASE_COPROC_UP", "PHASE_DONE", "hv_s2r_t8142_finish("])
    assert "PHASE_" not in up[:up.index("hv_s2r_t8142_woke(")]
    assert "PHASE_" not in up[up.index("hv_s2r_t8142_finish("):]
    commit = no_comments((WIN / "hv_s2r_t8142_commit.c").read_text())
    assert "pmgr_power_on" not in commit


def test_every_gate_is_read_again_with_the_cores_held():
    """4: the look before the cores are held is the same one, and counts for nothing after it."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    for name in ("int hv_s2r_soc_due(", "int hv_s2r_soc_try("):
        in_order(body(soc, name), ["soc_look(others, ", "HV_S2R_SOC_OK", "soc_not(v"])
    assert soc.count("hv_s2r_soc_decide(") == 1
    in_order(body(soc, "int hv_s2r_soc_try("), ["soc_look(", "hv_s2r_cpu_boot_cycle("])


def test_every_window_checked_against_the_adt():
    """1"""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    for table in ("hv_s2r_t8142_windows", "hv_s2r_t8142_commit_windows",
                  "hv_s2r_t8142_pcie_windows"):
        assert f"{table}," in soc or f"{table}[" in soc, table


def test_query_says_commit_only_when_it_can():
    """The query's NO_COMMIT and PROTOCOL_UNOWNED follow winsleep=5 and the guest."""
    q = no_comments((WIN / "hv_soc_sleep.c").read_text())
    query = body(q, "struct hv_soc_sleep_answer hv_soc_sleep_query(void)")
    assert "hv_s2r_soc_can_commit()" in query
    assert "hv_s2r_soc_allowed()" in query


def test_allowance_ends_with_the_epoch():
    """3"""
    hv = no_comments((WIN / "hv.c").read_text())
    fn = body(hv, "u64 hv_standby_ctl(u64 op)")
    exit_ = body(fn, "if (op == HV_STANDBY_CTL_EXIT)")
    assert "hv_s2r_soc_allow(0)" in exit_
    # and it is the first thing EXIT does, before the epoch's report is made
    assert exit_.index("hv_s2r_soc_allow(0)") < exit_.index("hv_standby_leave()")
    assert "hv_s2r_epoch_end()" in body(hv, "static void hv_standby_leave(void)\n{")


def test_reset_path_takes_the_boot_wake_only_when_armed():
    """9"""
    st = no_comments((REPO / "src/startup.c").read_text())
    fn = body(st, "void _cpu_reset_c(void *stack)")
    assert "smp_cycle_boot_armed()" in fn
    i = fn.index("smp_cycle_boot_armed()")
    assert i < fn.index("smp_s2r_published())\n") or i < fn.index("aura_main()")


def test_generation_grows_before_any_core_runs_the_guest():
    """16: the first thing the way back does, whole or not, so a driver that compares it after
    taking the allowance back never misses a sleep; and op 6 answers with or without winsleep=5."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    up = body(soc, "static void s2r_soc_up(void *arg)")
    in_order(up, ["soc_generation", "hv_s2r_aic_restore("])
    assert up.index("soc_generation") < up.index("s->stage")
    gen = body(soc, "unsigned long long hv_s2r_soc_generation(void)")
    assert "soc_ready" not in gen and "soc_stopped" not in gen
    hv = no_comments((WIN / "hv.c").read_text())
    fn = body(hv, "u64 hv_standby_ctl(u64 op)")
    assert "if (op == HV_STANDBY_CTL_SOC_GENERATION)\n        return hv_s2r_soc_generation();" in fn
    h = (WIN / "hv.h").read_text()
    assert re.search(r"#define HV_STANDBY_CTL_SOC_GENERATION\s+6ULL", h)


def test_generation_tags_the_boot_before_the_guest_runs():
    """17: the boot's tag is chosen once, at boot, on the M5 whether winsleep is on or not (a
    hibernation needs it either way), from the ADT's seed and the counter; op 6 never walks the
    ADT, which the guest could have changed by then."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    tag = body(soc, "void hv_s2r_soc_tag_init(void)")
    assert '"random-seed"' in tag and "CNTPCT_EL0" in tag
    assert "hv_s2r_soc_boot_tag(" in tag
    gen = body(soc, "unsigned long long hv_s2r_soc_generation(void)")
    assert "soc_boot_tag" in gen and "adt" not in gen
    assert "hv_s2r_soc_tag_init" not in body(soc, "void hv_s2r_soc_init(void)")
    hv = no_comments((WIN / "hv.c").read_text())
    # Both tethered and standalone boots run hv_init, and every Windows SoC gets a boot tag
    # (not only T8142) so S4 hibernation resume compares a unique boot-generation word.
    common = body(hv, "int hv_init(void)")
    assert "hv_s2r_soc_tag_init();" in common
    assert "if (chip_id == T8142)\n        hv_s2r_soc_tag_init();" not in common
    assert hv.count("hv_s2r_soc_tag_init();") == 1


def test_smc_role_from_the_adt_and_the_guest():
    """18: the SMC's SRAM window from the ADT, inside aura's device mapping of /arm-io, no
    literal; without it or without the mailbox winsleep=5 stays off.  Op 7 takes the guest's
    buffer through hv_s2r_smc_buffer_ok() and answers 0 when it does not; the reset reads the
    mailbox handle, so it is cleaned with the rest."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    init = body(soc, "void hv_s2r_soc_init(void)")
    smc_init = body(soc, "static bool soc_smc_init(void)")
    assert "soc_smc_init()" in init
    assert init.index("soc_smc_init()") < init.index("soc_ready, true")
    assert 'asc_init("/arm-io/smc")' in smc_init and "soc_smc_window(" in smc_init
    # the window and its verdict, printed on every M5 boot (hv_s2r_soc_tag_init() runs whatever
    # winsleep is), so the first log says what region-base holds
    win = body(soc, "static enum hv_s2r_smc_window soc_smc_window(u64 *base, u64 *size)")
    for want in ('"/arm-io/smc/iop-smc-nub"', '"region-base"', '"region-size"', '"ranges"',
                 "hv_s2r_smc_window(", "printf("):
        assert want in win, want
    # the whole property, however many entries: adt_getprop_copy() wants its exact length
    assert re.search(r"adt_getprop\(adt, \w+, \"ranges\", &", win)
    assert "soc_smc_window(" in body(soc, "void hv_s2r_soc_tag_init(void)")
    assert not re.search(r"0x3[0-9a-f]{8}", soc)
    buf = body(soc, "unsigned long long hv_s2r_soc_smc_buffer(unsigned long long pa)")
    assert "hv_s2r_smc_buffer_ok(" in buf and "soc_smc_ready" in buf and "soc_ready" in buf
    # the endpoint is the low byte, as the Linux RTKit library takes it
    assert re.search(r"\*ep = m\.msg1 & 0xff;", body(soc, "static bool soc_smc_recv("))
    assert "hv_s2r_smc_sram_out(" in body(soc, "static void soc_smc_sram_write(")
    assert "hv_s2r_smc_sram_in(" in body(soc, "static void soc_smc_sram_read(")
    clean = body(soc, "static void s2r_soc_clean(struct s2r_soc *s)")
    assert "asc_clean(" in clean
    assert ".smc_buffer" in body(soc, LOOK)
    sys = no_comments((WIN / "hv_exc_sysreg.c").read_text())
    i = sys.index("HV_STANDBY_CTL_MAGIC) {")
    stby = sys[i:sys.index("return true;", i)]
    assert "HV_STANDBY_CTL_SOC_SMC_BUFFER" in stby
    assert "hv_s2r_soc_smc_buffer(ctx->regs[2])" in stby
    h = (WIN / "hv.h").read_text()
    assert re.search(r"#define HV_STANDBY_CTL_SOC_SMC_BUFFER\s+7ULL", h)
    hv = no_comments((WIN / "hv.c").read_text())
    assert "HV_STANDBY_CTL_SOC_SMC_BUFFER" not in body(hv, "u64 hv_standby_ctl(u64 op)")


def test_smc_refusals_back_off_and_numbers_stay():
    """The report word's verdict numbers are read by the guest: new ones only at the end."""
    h = no_comments((WIN / "hv_s2r_soc.h").read_text())
    enum = body(h, "enum hv_s2r_soc_verdict")
    names = re.findall(r"(HV_S2R_SOC_[A-Z_]+)", enum)
    assert names[:14] == [
        "HV_S2R_SOC_OK", "HV_S2R_SOC_OFF", "HV_S2R_SOC_STOPPED", "HV_S2R_SOC_UNPROVEN",
        "HV_S2R_SOC_NOT_ALLOWED", "HV_S2R_SOC_BLOCKED", "HV_S2R_SOC_TOO_SOON",
        "HV_S2R_SOC_PENDING", "HV_S2R_SOC_BACKOFF", "HV_S2R_SOC_PCIE", "HV_S2R_SOC_PMU_BUSY",
        "HV_S2R_SOC_NO_PMU", "HV_S2R_SOC_AIC", "HV_S2R_SOC_REFUSED"]
    assert names[14:] == ["HV_S2R_SOC_SMC_NO_BUFFER", "HV_S2R_SOC_SMC_BUSY",
                          "HV_S2R_SOC_SMC_OWED", "HV_S2R_SOC_MTP", "HV_S2R_SOC_SEP",
                          "HV_S2R_SOC_ANS", "HV_S2R_SOC_PMP", "HV_S2R_SOC_DISPEXT",
                          "HV_S2R_SOC_RADIO", "HV_S2R_SOC_ENGINES", "HV_S2R_SOC_VERDICTS"]
    fails = re.findall(r"(HV_S2R_SOC_[A-Z_]+)", body(h, "enum hv_s2r_soc_failure"))
    assert fails == ["HV_S2R_SOC_WHOLE"] + ["HV_S2R_SOC_FAIL_" + n for n in (
        "CLUSTER", "DOMAIN", "MEMORY", "PCIE", "FABRIC", "ALARM", "CLOCK", "CPUS", "MTP",
        "SEP")] + ["HV_S2R_SOC_FAILURES"]
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    backs = body(soc, "static bool soc_backs_off(enum hv_s2r_soc_verdict v)")
    assert "HV_S2R_SOC_SMC_BUSY" in backs and "SMC_NO_BUFFER" not in backs
    assert "SMC_OWED" not in backs


def test_mtp_lost_is_a_failure_and_its_refusal_backs_off():
    """20: the MTP's refusal comes first on the way down, with nothing to undo, and is tried
    again later; a lost MTP reaches the judge whatever else came back."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    down = body(soc, "static u64 s2r_soc_down(void *arg)")
    refuse = re.search(r"if \(!hv_windows_mtp_soc_save\(\)\) \{\s*s->refused = HV_S2R_SOC_MTP;"
                       r"\s*return 0;\s*\}", down)
    assert refuse
    up = body(soc, "static void s2r_soc_up(void *arg)")
    assert re.search(r"\n    a\.mtp_lost = !hv_windows_mtp_soc_woke\(\);", up)
    assert "HV_S2R_SOC_MTP" in body(soc, "static bool soc_backs_off(enum hv_s2r_soc_verdict v)")


def test_sep_is_told_after_every_refusal():
    """21: what refuses early has nothing to undo; the stop is the last that can call it off, and
    gives the AIC and the PMU back.  A SEP lost there stops the sleeps though nothing slept."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    down = body(soc, "static u64 s2r_soc_down(void *arg)")
    assert re.search(r"if \(!hv_sep_soc_save\(\)\) \{\s*s->refused = HV_S2R_SOC_SEP;"
                     r"\s*return 0;\s*\}", down)
    told = down.index("hv_sep_soc_stop(")
    undo = body(down[told:], "hv_sep_soc_stop(")
    in_order(undo, ["hv_s2r_aic_restore(", "hv_s2r_t8142_finish(", "HV_S2R_SOC_SEP",
                    "if (sep_lost)", "s->failure = HV_S2R_SOC_FAIL_SEP", "return 0"])
    after = down[told:].replace(undo, "", 1)
    assert "return" not in after
    up = body(soc, "static void s2r_soc_up(void *arg)")
    assert re.search(r"\n    a\.sep_lost = !hv_sep_soc_woke\(\);", up)
    assert "HV_S2R_SOC_SEP" in body(soc, "static bool soc_backs_off(enum hv_s2r_soc_verdict v)")
    tried = body(soc, "int hv_s2r_soc_try(")
    in_order(tried[tried.index("case HV_S2R_CPU_BOOT_NOT_DOWN"):],
             ["soc_fail(soc->failure)", "return soc_not(soc->refused"])


def test_a_lid_or_button_on_the_way_down_is_not_lost():
    """18: the SMC reports the lid and the button as plain events until it is told that the AP
    goes, so one that comes after prepare()'s look is not a wake.  The mailbox is looked at again
    with the last refusal, before the SEP is told; one that comes later still brings the alarm
    forward, before it is armed for good, and is in the wake word op 12 gives the guest."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    down = body(soc, "static u64 s2r_soc_down(void *arg)")
    in_order(down, ["hv_s2r_smc_prepare(", "hv_s2r_t8142_dispext_down(",
                    "smc_quiet = hv_s2r_smc_look(&s->smc, &soc_smc_io) == HV_S2R_SMC_OK",
                    "if (!smc_quiet || !hv_sep_soc_stop(&sep_lost))", "hv_s2r_smc_stop("])
    # nothing is told or armed for good between the look and the SEP
    look = down.index("hv_s2r_smc_look(")
    assert "hv_s2r_" not in down[look + len("hv_s2r_smc_look("):down.index("hv_sep_soc_stop(")]
    assert re.search(r"s->refused = smc_quiet \? HV_S2R_SOC_SEP : HV_S2R_SOC_SMC_BUSY;", down)
    assert "bool sep_lost = false" in down
    late = re.search(r"if \(hv_s2r_smc_called\(&s->smc\)\) \{\s*hv_s2r_t8142_alarm_soon\(&s->c\);"
                     r"\s*s->seconds = s->c\.seconds;\s*\}", down)
    assert late
    assert down.index("hv_s2r_smc_stop(") < late.start() < down.index("hv_s2r_t8142_go(")
    assert late.start() < down.index("hv_s2r_t8142_alarm(")
    up = body(soc, "static void s2r_soc_up(void *arg)")
    assert re.search(r"&soc_wake_last,\s*hv_s2r_smc_wake_word\([^;]*\|"
                     r"\s*hv_s2r_smc_called_word\(&s->smc\),", up)
    # and a PMP that did not take its requests back after a refusal is in the log
    back = body(soc, "static void soc_pmp_restore_requests(struct s2r_soc *s)")
    in_order(back, ["= hv_s2r_pmp_restore_requests(", "if (!back)", "printf("])


def test_smc_steps_owed_hold_the_next_sleep():
    """19: a wake whose op 7 word names steps the guest must finish (a late answer, waka or
    pmVC 0x100 not sent) holds every later sleep until op 7 takes a buffer again.  The latch is
    set in the way back, before any core runs the guest, and never cleared there; only an
    accepted, non-zero buffer clears it, not a refused one and not a deregistration (0)."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    assert re.search(r"static bool soc_smc_owed;", soc)
    up = body(soc, "static void s2r_soc_up(void *arg)")
    set_ = re.search(r"if \(\w+ & HV_S2R_SMC_WORD_OWED\)\s*"
                     r"__atomic_store_n\(&soc_smc_owed, true, __ATOMIC_RELEASE\);", up)
    assert set_, "the wake sets the latch from the word"
    assert up.count("soc_smc_owed") == 1
    in_order(up, ["hv_s2r_smc_word(", "soc_smc_owed", "soc_smc_last", "hv_s2r_t8142_finish("])
    buf = body(soc, "unsigned long long hv_s2r_soc_smc_buffer(unsigned long long pa)")
    clear = re.search(r"if \(pa\)\s*__atomic_store_n\(&soc_smc_owed, false, __ATOMIC_RELEASE\);",
                      buf)
    assert clear and buf.count("soc_smc_owed") == 1
    assert buf.index("hv_s2r_smc_buffer_ok(") < clear.start()
    assert buf.index("soc_smc_owed") < buf.index("return __atomic_load_n(&soc_smc_last")
    # nothing else clears it: not the epoch's end, not a revoke
    assert soc.count("soc_smc_owed, false") == 1
    assert re.search(r"\.smc_owed = __atomic_load_n\(&soc_smc_owed, __ATOMIC_ACQUIRE\)",
                     body(soc, LOOK))
    h = no_comments((WIN / "hv_s2r_soc.h").read_text())
    assert "int smc_owed;" in body(h, "struct hv_s2r_soc_state")


def test_too_soon_deadlines_reported_at_the_epochs_end():
    """5: every try the nearest guest timer turned down is noted with how far it was, and the
    epoch's end prints the count and both ends, then starts again: TOO_SOON alone cannot say
    whether a driver's poll or Windows' own timers keep the SoC up."""
    soc = no_comments((WIN / "hv_s2r_soc.c").read_text())
    assert re.search(r"static struct hv_s2r_soc_soon soc_soon;", soc)
    try_ = body(soc, LOOK)
    assert re.search(r"(\w+) = hv_s2r_soc_ms_left\(", try_)
    ms = re.search(r"(\w+) = hv_s2r_soc_ms_left\(", try_).group(1)
    assert f"hv_s2r_t8142_alarm_seconds({ms})" in try_
    assert re.search(r"if \(v == HV_S2R_SOC_TOO_SOON\)\s*hv_s2r_soc_soon_note\(&soc_soon, "
                     + ms + r"\);", try_)
    in_order(try_, ["hv_s2r_soc_decide(", "hv_s2r_soc_soon_note("])
    end = body(soc, "void hv_s2r_soc_epoch_end(struct hv_s2r_report *r)")
    assert re.search(r"if \(soc_soon\.tries\)\s*printf\(\"HV: s2r: soc: too soon", end)
    in_order(end, ["soc_soon.far_ms", "memset(&soc_soon"])
