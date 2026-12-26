# SPDX-License-Identifier: MIT
"""The read-only SoC sleep query for the Windows guest (AURASTBY op 3, src/hv/windows/hv_soc_sleep.c).

It says whether the SoC could suspend to RAM now and why not, and changes nothing.  The
decision is compiled from hv_soc_sleep.h; the rest are source rules for the parts that only run
at EL2 (no coprocessor register read, no write, no allocation, ADT-resolved table).  Nothing here
touches hardware.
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
#include "hv_soc_sleep.h"

#define ALWAYS (HV_SOC_SLEEP_VALID | HV_SOC_SLEEP_NO_COMMIT | HV_SOC_SLEEP_PROTOCOL_UNOWNED)

static struct hv_soc_sleep_state quiet(void)
{
    struct hv_soc_sleep_state s = {
        .qualified = 1, .standby_active = 1, .in_guest = 0xffULL, .idle_at_el2 = 0xfeULL,
        .self = 0,
    };
    return s;
}

/* Failure mode 12: a J815-shaped PMGR table (ids and parents as its ADT lists them; words are
 * the PS offsets the Linux T8142 table reads, GFX's in its own block). */
struct fake_dev { unsigned short id; int virt; unsigned long long ps; unsigned short p0, p1; };
static const struct fake_dev fake_j815[] = {
    {0x193, 1, 0, 0xb7, 0},          /* DCP0-V */
    {0xb7, 0, 0x10000, 0x4f, 0},     /* DISP_CPU */
    {0x4f, 0, 0x318, 0x3e, 0},       /* DISP_FE: never reached */
    {0x196, 1, 0, 0x71, 0},          /* DISPEXT0-V */
    {0x71, 0, 0x428, 0x6f, 0},       /* DISPEXT0_CPU */
    {0x197, 1, 0, 0x63, 0},          /* DISPEXT1-V */
    {0x63, 0, 0x3b8, 0x61, 0},       /* DISPEXT1_CPU */
    {0x205, 1, 0, 0x202, 0},         /* GFX-ASC */
    {0x202, 0, 0x2000110, 0x201, 0}, /* GFX */
    {0x9f, 0, 0x598, 0, 0},          /* PMP */
    {0xa0, 0, 0x5a0, 0, 0},          /* PMS_SRAM */
    /* broken shapes */
    {0x300, 1, 0, 0, 0},             /* virtual, no parent */
    {0x301, 1, 0, 0x3ff, 0},         /* parent not in the table */
    {0x302, 0, 0, 0, 0},             /* real, no word */
    {0x303, 1, 0, 0x304, 0},         /* cycle */
    {0x304, 1, 0, 0x303, 0},
    {0x305, 1, 0, 0xb7, 0x306},      /* two branches, same real device */
    {0x306, 1, 0, 0xb7, 0},
    {0x307, 1, 0, 0x308, 0},         /* deep chain */
    {0x308, 1, 0, 0x309, 0}, {0x309, 1, 0, 0x30a, 0}, {0x30a, 1, 0, 0x30b, 0},
    {0x30b, 1, 0, 0x30c, 0}, {0x30c, 0, 0x777, 0, 0},
    {0x30d, 1, 0, 0x30e, 0x30f},     /* a branch that fails fails the whole */
    {0x30e, 0, 0x111, 0, 0}, {0x30f, 1, 0, 0, 0},
};
static unsigned int fake_last_die = 99;

static int fake_lookup(void *ctx, unsigned int die, unsigned int id,
                       struct hv_soc_sleep_gate_view *out)
{
    (void)ctx;
    fake_last_die = die;
    for (unsigned int i = 0; i < sizeof(fake_j815) / sizeof(fake_j815[0]); i++) {
        if (fake_j815[i].id != id)
            continue;
        out->found = 1;
        out->virt = fake_j815[i].virt;
        out->psreg = fake_j815[i].ps;
        out->parent[0] = fake_j815[i].p0;
        out->parent[1] = fake_j815[i].p1;
        return 0;
    }
    out->found = 0;
    return 0;
}

static int words_of(unsigned int id, unsigned long long *w, unsigned int *n)
{
    *n = 0;
    return hv_soc_sleep_gate_words(fake_lookup, NULL, 0, id, w, n);
}

static void gate_words_tests(void)
{
    unsigned long long w[HV_SOC_SLEEP_MAX_GATES];
    unsigned int n;

    /* the virtual gates resolve to the words the Linux table reads, and stop there */
    assert(words_of(0x193, w, &n) == 0 && n == 1 && w[0] == 0x10000);
    assert(words_of(0x196, w, &n) == 0 && n == 1 && w[0] == 0x428);
    assert(words_of(0x197, w, &n) == 0 && n == 1 && w[0] == 0x3b8);
    assert(words_of(0x205, w, &n) == 0 && n == 1 && w[0] == 0x2000110);
    /* a real gate is its own word */
    assert(words_of(0x9f, w, &n) == 0 && n == 1 && w[0] == 0x598);
    /* PMP's two gates accumulate */
    n = 0;
    assert(hv_soc_sleep_gate_words(fake_lookup, NULL, 0, 0x9f, w, &n) == 0);
    assert(hv_soc_sleep_gate_words(fake_lookup, NULL, 0, 0xa0, w, &n) == 0);
    assert(n == 2 && w[0] == 0x598 && w[1] == 0x5a0);
    /* broken shapes never resolve */
    assert(words_of(0x300, w, &n) < 0);
    assert(words_of(0x301, w, &n) < 0);
    assert(words_of(0x302, w, &n) < 0);
    assert(words_of(0x303, w, &n) < 0);
    assert(words_of(0x3ff, w, &n) < 0);
    assert(words_of(0, w, &n) < 0);
    assert(words_of(0x307, w, &n) < 0);
    assert(words_of(0x30d, w, &n) < 0);
    /* two branches to one device: one word */
    assert(words_of(0x305, w, &n) == 0 && n == 1 && w[0] == 0x10000);
    /* full: refused, not truncated */
    n = HV_SOC_SLEEP_MAX_GATES;
    for (unsigned int i = 0; i < n; i++)
        w[i] = 0x1000 + i;
    assert(hv_soc_sleep_gate_words(fake_lookup, NULL, 0, 0x193, w, &n) < 0);
    /* the entry's die is the one looked up */
    n = 0;
    assert(hv_soc_sleep_gate_words(fake_lookup, NULL, 1, 0x193, w, &n) == 0 && fake_last_die == 1);
}

int main(void)
{
    struct hv_soc_sleep_state s;
    struct hv_soc_sleep_answer a;

    /* power words: only the actual field counts, and only 0 is off */
    assert(hv_soc_sleep_ps_off(0x00000000U));
    assert(hv_soc_sleep_ps_off(0x0000000fU));  /* asked for on, still off */
    assert(!hv_soc_sleep_ps_off(0x000000f0U)); /* asked for off, still on */
    assert(!hv_soc_sleep_ps_off(0x1000030fU)); /* idled under AUTO, asked for on */
    assert(hv_soc_sleep_ps_off(0x10000300U));  /* under AUTO, asked for off */
    assert(!hv_soc_sleep_ps_off(0x00000040U)); /* clock-gated is not off */
    assert(!hv_soc_sleep_ps_off(0x000000ffU));
    assert(hv_soc_sleep_ps_off(0x0f00ff0fU));  /* other fields are not the state */

    /* never "ready" while there is no commit path, and always told from "no such op" (0) */
    s = quiet();
    a = hv_soc_sleep_decide(&s);
    assert(a.reasons == ALWAYS && a.coprocs == 0 && a.vcpus == 0);

    /* not offered: only that, and nothing else is looked at */
    s = quiet();
    s.qualified = 0;
    s.in_guest = 0xff;
    s.idle_at_el2 = 0;
    s.coproc_on = 1;
    a = hv_soc_sleep_decide(&s);
    assert(a.reasons == (ALWAYS | HV_SOC_SLEEP_NOT_QUALIFIED) && !a.coprocs && !a.vcpus);

    /* the asking core is in the guest and not idle, and does not block */
    s = quiet();
    s.idle_at_el2 = 0xfe;
    s.self = 0;
    assert(hv_soc_sleep_decide(&s).vcpus == 0);
    s.self = 3;
    a = hv_soc_sleep_decide(&s);
    assert(a.vcpus == 1 && (a.reasons & HV_SOC_SLEEP_VCPU_AWAKE));

    /* a core parked by CPU_OFF is not in the guest and does not block */
    s = quiet();
    s.in_guest = 0x0fULL;
    s.idle_at_el2 = 0x0eULL;
    assert(!(hv_soc_sleep_decide(&s).reasons & HV_SOC_SLEEP_VCPU_AWAKE));
    s.idle_at_el2 = 0x0aULL;
    a = hv_soc_sleep_decide(&s);
    assert(a.vcpus == 0x04ULL && (a.reasons & HV_SOC_SLEEP_VCPU_AWAKE));
    /* a self index past the mask must not shift out of range */
    s.self = 64;
    assert(hv_soc_sleep_decide(&s).vcpus == 0x05ULL);

    /* an entry the ADT did not resolve blocks: missing is never "off" */
    s = quiet();
    s.unresolved = 1ULL << HV_SOC_SLEEP_COPROC_PMP;
    a = hv_soc_sleep_decide(&s);
    assert((a.reasons & HV_SOC_SLEEP_GATE_MISSING) && !(a.reasons & HV_SOC_SLEEP_COPROC_ON));
    assert(a.coprocs == 1ULL << HV_SOC_SLEEP_COPROC_PMP);

    /* a powered must-stop coprocessor blocks, by its index */
    s = quiet();
    s.coproc_on = (1ULL << HV_SOC_SLEEP_COPROC_DCP) | (1ULL << HV_SOC_SLEEP_COPROC_GPU);
    a = hv_soc_sleep_decide(&s);
    assert((a.reasons & HV_SOC_SLEEP_COPROC_ON) && a.coprocs == s.coproc_on);

    /* boot findings pass through; nothing else in boot_reasons does */
    s = quiet();
    s.boot_reasons = HV_SOC_SLEEP_RVBAR | HV_SOC_SLEEP_CTXR | HV_SOC_SLEEP_PCIE_WDT |
                     HV_SOC_SLEEP_VCPU_AWAKE | (1ULL << 40);
    a = hv_soc_sleep_decide(&s);
    assert(a.reasons == (ALWAYS | HV_SOC_SLEEP_RVBAR | HV_SOC_SLEEP_CTXR | HV_SOC_SLEEP_PCIE_WDT));

    s = quiet();
    s.standby_active = 0;
    s.el2_user = 1;
    a = hv_soc_sleep_decide(&s);
    assert(a.reasons == (ALWAYS | HV_SOC_SLEEP_NO_STANDBY_EPOCH | HV_SOC_SLEEP_EL2_USER));

    /* winsleep=5: the commit and the guest's allowance each drop their own bit, and only with
     * both and nothing else in the way is the answer VALID alone (hv_s2r_soc.h, 3) */
    s = quiet();
    s.can_commit = 1;
    assert(hv_soc_sleep_decide(&s).reasons ==
           (HV_SOC_SLEEP_VALID | HV_SOC_SLEEP_PROTOCOL_UNOWNED));
    s.can_commit = 0;
    s.guest_allowed = 1;
    assert(hv_soc_sleep_decide(&s).reasons == (HV_SOC_SLEEP_VALID | HV_SOC_SLEEP_NO_COMMIT));
    s.can_commit = 1;
    assert(hv_soc_sleep_decide(&s).reasons == HV_SOC_SLEEP_VALID);
    s.coproc_on = 1ULL << HV_SOC_SLEEP_COPROC_DCP;
    assert(hv_soc_sleep_decide(&s).reasons == (HV_SOC_SLEEP_VALID | HV_SOC_SLEEP_COPROC_ON));

    /* 13: a must-stop entry the commit stops itself is passed; only its own bit, only power */
    s.coproc_on = 1ULL << HV_SOC_SLEEP_COPROC_PMP;
    s.aura_stops = 1ULL << HV_SOC_SLEEP_COPROC_PMP;
    a = hv_soc_sleep_decide(&s);
    assert(a.reasons == HV_SOC_SLEEP_VALID && a.coprocs == 0);
    s.coproc_on |= 1ULL << HV_SOC_SLEEP_COPROC_GPU;
    a = hv_soc_sleep_decide(&s);
    assert(a.reasons == (HV_SOC_SLEEP_VALID | HV_SOC_SLEEP_COPROC_ON) &&
           a.coprocs == 1ULL << HV_SOC_SLEEP_COPROC_GPU);
    s.coproc_on = 0;
    s.unresolved = 1ULL << HV_SOC_SLEEP_COPROC_PMP;
    a = hv_soc_sleep_decide(&s);
    assert((a.reasons & HV_SOC_SLEEP_GATE_MISSING) && a.coprocs == 1ULL << HV_SOC_SLEEP_COPROC_PMP);
    s.unresolved = 0;
    s.aura_stops = 0;
    s = quiet();
    s.qualified = 0;
    s.can_commit = s.guest_allowed = 1;
    assert(hv_soc_sleep_decide(&s).reasons ==
           (HV_SOC_SLEEP_VALID | HV_SOC_SLEEP_NOT_QUALIFIED));

    /* every reason fits the mask, and the coprocessor table fits x1 */
    assert(!(HV_SOC_SLEEP_REASONS & HV_SOC_SLEEP_VALID));
    assert((ALWAYS | HV_SOC_SLEEP_NOT_QUALIFIED | HV_SOC_SLEEP_RVBAR | HV_SOC_SLEEP_CTXR |
            HV_SOC_SLEEP_PCIE_WDT | HV_SOC_SLEEP_NO_STANDBY_EPOCH | HV_SOC_SLEEP_VCPU_AWAKE |
            HV_SOC_SLEEP_COPROC_ON | HV_SOC_SLEEP_GATE_MISSING | HV_SOC_SLEEP_EL2_USER) ==
           (HV_SOC_SLEEP_VALID | HV_SOC_SLEEP_REASONS));
    assert(HV_SOC_SLEEP_COPROC_COUNT <= 63);

    /* the idle-path sampler: only once set up, only in a standby epoch, not before its time */
    assert(hv_soc_sleep_sample_due(1, 1, 100, 100));
    assert(hv_soc_sleep_sample_due(1, 1, 101, 100));
    assert(!hv_soc_sleep_sample_due(1, 1, 99, 100));
    assert(!hv_soc_sleep_sample_due(0, 1, 101, 100));
    assert(!hv_soc_sleep_sample_due(1, 0, 101, 100));
    assert(hv_soc_sleep_sample_due(1, 1, 0, 0)); /* the first sample of a boot */

    /* failure mode 11: a guest timer's deadline in the host counter */
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ENABLE, 500, 20) == 520);
    /* fired already: due now, even with IMASK set (aura masks a fired timer while delivering) */
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ENABLE | HV_SOC_SLEEP_TIMER_ISTATUS,
                                       500, 20) == 0);
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ENABLE | HV_SOC_SLEEP_TIMER_ISTATUS |
                                       HV_SOC_SLEEP_TIMER_IMASK, ~0ULL, 0) == 0);
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ISTATUS, 500, 0) ==
           HV_SOC_SLEEP_NO_DEADLINE); /* disabled: ISTATUS means nothing */
    assert(hv_soc_sleep_timer_deadline(0, 500, 0) == HV_SOC_SLEEP_NO_DEADLINE);  /* disabled */
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ENABLE | HV_SOC_SLEEP_TIMER_IMASK, 500,
                                       0) == HV_SOC_SLEEP_NO_DEADLINE);         /* masked */
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ENABLE, ~0ULL, 0) ==
           HV_SOC_SLEEP_NO_DEADLINE);                                          /* "never" */
    /* a far compare value plus the offset must not wrap round to look imminent */
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ENABLE, ~0ULL - 5, 10) ==
           HV_SOC_SLEEP_NO_DEADLINE);
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ENABLE, ~0ULL - 10, 9) == ~0ULL - 1);
    /* negative two's-complement CNTVOFF_EL2 wraps physical counter below virtual counter */
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ENABLE, 5000, (unsigned long long)-1000LL) == 4000);
    assert(hv_soc_sleep_timer_deadline(HV_SOC_SLEEP_TIMER_ENABLE, 500, (unsigned long long)-1000LL) == 0);

    /* only the cores in the mask count; none in it is no deadline */
    {
        unsigned long long d[4] = {900, 100, 0, 400};
        assert(hv_soc_sleep_min_deadline(d, 4, 0x9) == 400);
        assert(hv_soc_sleep_min_deadline(d, 4, 0xb) == 100);
        assert(hv_soc_sleep_min_deadline(d, 4, 0x4) == 0); /* not recorded yet: due now */
        assert(hv_soc_sleep_min_deadline(d, 4, 0) == HV_SOC_SLEEP_NO_DEADLINE);
        assert(hv_soc_sleep_min_deadline(d, 2, 0xc) == HV_SOC_SLEEP_NO_DEADLINE); /* past ncpus */
    }

    /* buckets, at the T8142 1 GHz counter and at 24 MHz */
    {
        const unsigned long long g = 1000000000ULL, now = 1ULL << 40;
        assert(hv_soc_sleep_headroom_bucket(now, now, g) == HV_SOC_SLEEP_HEADROOM_1MS);
        assert(hv_soc_sleep_headroom_bucket(now - 1, now, g) == HV_SOC_SLEEP_HEADROOM_1MS);
        assert(hv_soc_sleep_headroom_bucket(0, now, g) == HV_SOC_SLEEP_HEADROOM_1MS);
        assert(hv_soc_sleep_headroom_bucket(now + g / 1000 - 1, now, g) == HV_SOC_SLEEP_HEADROOM_1MS);
        assert(hv_soc_sleep_headroom_bucket(now + g / 1000, now, g) == HV_SOC_SLEEP_HEADROOM_10MS);
        assert(hv_soc_sleep_headroom_bucket(now + g / 20, now, g) == HV_SOC_SLEEP_HEADROOM_100MS);
        assert(hv_soc_sleep_headroom_bucket(now + g / 2, now, g) == HV_SOC_SLEEP_HEADROOM_1S);
        assert(hv_soc_sleep_headroom_bucket(now + g, now, g) == HV_SOC_SLEEP_HEADROOM_10S);
        assert(hv_soc_sleep_headroom_bucket(now + 10 * g - 1, now, g) == HV_SOC_SLEEP_HEADROOM_10S);
        assert(hv_soc_sleep_headroom_bucket(now + 10 * g, now, g) == HV_SOC_SLEEP_HEADROOM_LONGER);
        assert(hv_soc_sleep_headroom_bucket(now + 3600 * g, now, g) == HV_SOC_SLEEP_HEADROOM_LONGER);
        assert(hv_soc_sleep_headroom_bucket(HV_SOC_SLEEP_NO_DEADLINE, now, g) ==
               HV_SOC_SLEEP_HEADROOM_NONE);
        assert(hv_soc_sleep_headroom_bucket(now + 24000 * 50, now, 24000000ULL) ==
               HV_SOC_SLEEP_HEADROOM_100MS);
        /* no usable counter frequency: nothing is claimed */
        assert(hv_soc_sleep_headroom_bucket(now + g, now, 0) == HV_SOC_SLEEP_HEADROOM_NONE);
        assert(hv_soc_sleep_headroom_bucket(now + g, now, 999) == HV_SOC_SLEEP_HEADROOM_NONE);
    }
    assert(HV_SOC_SLEEP_HEADROOM_AWAKE == HV_SOC_SLEEP_HEADROOM_COUNT - 1);
    gate_words_tests();
    puts("ok");
    return 0;
}
"""


def body(text, signature):
    start = text.index("{", text.index(signature))
    depth = 0
    for i in range(start, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(signature)


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def define(text, name):
    m = re.search(rf"#define\s+{name}\s+(\S+)", text)
    assert m, name
    return m.group(1)


def test_decision(tmp_path):
    src = tmp_path / "soc_sleep.c"
    exe = tmp_path / "soc_sleep"
    src.write_text(HARNESS)
    subprocess.run([*host_cc(), "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(WIN),
                    str(src), "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
    assert out.stdout.strip() == "ok"


def test_abi_extends_aurastby_without_moving_it():
    h = (WIN / "hv.h").read_text()
    assert [define(h, f"HV_STANDBY_CTL_{op}") for op in
            ("QUERY", "ENTER", "EXIT", "SOC_SLEEP_QUERY")] == ["0ULL", "1ULL", "2ULL", "3ULL"]
    assert define(h, "HV_AURA_CAP_SOC_SLEEP_QUERY") == "BIT(4)"
    caps = [define(h, n) for n in ("HV_AURA_CAP_DEEP_WFI", "HV_AURA_CAP_STANDBY_WAKE",
                                   "HV_AURA_CAP_SOC_SLEEP", "HV_AURA_CAP_USB_PROXY_CTL",
                                   "HV_AURA_CAP_SOC_SLEEP_QUERY")]
    assert len(set(caps)) == 5

    fb = no_comments((WIN / "hv_fb_shadow.c").read_text())
    assert re.search(r"if \(hv_soc_sleep_supported\(\)\)\s*out_caps \|= HV_AURA_CAP_SOC_SLEEP_QUERY;", fb)


def test_dispatch_fills_x1_x2_only_for_the_query():
    sysreg = no_comments((WIN / "hv_exc_sysreg.c").read_text())
    call = body(sysreg, "bool hv_handle_aura_call(struct exc_info *ctx)")
    stby = body(call, "if (ctx->regs[0] == HV_STANDBY_CTL_MAGIC)")
    # ops 0..2 keep their one-register answer, first, as before
    assert re.match(r"\{\s*ctx->regs\[0\] = hv_standby_ctl\(ctx->regs\[1\]\);", stby)
    query = body(stby, "if (ctx->regs[1] == HV_STANDBY_CTL_SOC_SLEEP_QUERY)")
    for reg in ("ctx->regs[0]", "ctx->regs[1]", "ctx->regs[2]"):
        assert f"{reg} = " in query
    assert "hv_soc_sleep_query(" in query
    # op 12 gives the SMC's record in x1 (hv_s2r_smc.h, 4)
    wake = body(stby, "if (ctx->regs[1] == HV_STANDBY_CTL_SOC_WAKE_RECORD)")
    assert re.fullmatch(r"\{\s*ctx->regs\[1\] = hv_s2r_soc_wake_raw\(\);\s*\}", wake)
    rest = stby.replace(query, "").replace(wake, "")
    # ops 7, 8 and 9 read x2 (hv_s2r_soc.h, 18; hv_s2r_mtp.h; LIMIT_MODE); no other op writes x1 or x2
    assert not re.search(r"ctx->regs\[[12]\] = ", rest)
    assert re.findall(r"regs\[2\]", rest) == ["regs[2]", "regs[2]", "regs[2]"]
    assert "hv_s2r_soc_smc_buffer(ctx->regs[2])" in rest
    assert "hv_windows_mtp_ap_power(ctx->regs[2])" in rest
    # hv_standby_ctl() itself must not act on op 3 (it answers 0 for unknown ops)
    hv = no_comments((WIN / "hv.c").read_text())
    assert "SOC_SLEEP" not in body(hv, "u64 hv_standby_ctl(u64 op)")
    # the hypervisor lock is not taken for it: it is a snapshot, see hv_soc_sleep.h
    assert "hv_lock" not in query and "spin_lock" not in query


def test_query_reads_only_power_words():
    c = no_comments((WIN / "hv_soc_sleep.c").read_text())
    query = body(c, "struct hv_soc_sleep_answer hv_soc_sleep_query(void)")
    # No coprocessor register, no write, no power change, no allocation, no RVBAR write.
    for bad in ("asc_", "write32", "write64", "set32", "clear32", "mask32", "pmgr_adt_power_",
                "pmgr_set_mode", "pmgr_power_", "malloc", "calloc", "smp_resets_return_here",
                "adt_"):
        assert bad not in query, bad
    for bad in ("asc_", "write32", "write64", "set32", "clear32", "mask32", "pmgr_adt_power_",
                "pmgr_set_mode", "pmgr_power_", "smp_resets_return_here"):
        assert bad not in c, bad
    assert re.findall(r"\bread\w*\(", query) == ["read32("]
    assert "hv_soc_sleep_decide(" in query
    # 13: the PMP is passed from aura's own session state; 14: the two external display ports
    # only under the guest's allowance and only for a port the commit lowers; 15: the GPU
    assert re.findall(r"aura_stops \|= ([^;]*);", query) == [
        "BIT(HV_SOC_SLEEP_COPROC_PMP)", "BIT(HV_SOC_SLEEP_COPROC_DCPEXT0)",
        "BIT(HV_SOC_SLEEP_COPROC_DCPEXT1)", "BIT(HV_SOC_SLEEP_COPROC_GPU)"]
    assert "if (hv_s2r_soc_pmp_ready())" in query
    ports = query[query.index("if (s.guest_allowed) {"):]
    assert "hv_s2r_soc_dispext_ports()" in ports
    assert "if (ports & BIT(0))\n                s.aura_stops |= BIT(HV_SOC_SLEEP_COPROC_DCPEXT0)" in ports
    assert "if (ports & BIT(1))\n                s.aura_stops |= BIT(HV_SOC_SLEEP_COPROC_DCPEXT1)" in ports
    # 15: the GPU under the same allowance, and only when the commit stops it
    assert "if (hv_s2r_soc_gpu_stops())\n                s.aura_stops |= BIT(HV_SOC_SLEEP_COPROC_GPU)" in ports
    # the atomic loads of the other cores' state
    for need in ("__atomic_load_n(&hv_cpus_in_guest", "__atomic_load_n(&hv_cpus_idle_el2"):
        assert need in query
    # prints only when the answer changes
    assert query.count("printf(") == 1
    assert re.search(r"__atomic_exchange_n\(&hv_soc_sleep_last, [^;]*\) != ", query)
    # which cores are awake changes between samples; it must not be part of the change key
    assert re.search(r"u64 seen = \(a\.reasons & ~HV_SOC_SLEEP_VCPU_AWAKE\)", query)


def test_table_comes_from_the_adt_in_header_order():
    c = (WIN / "hv_soc_sleep.c").read_text()
    h = (WIN / "hv_soc_sleep.h").read_text()
    order = re.findall(r"HV_SOC_SLEEP_COPROC_([A-Z0-9]+),", body(h, "enum hv_soc_sleep_coproc"))
    assert order[-1] == "COUNT"
    rows = re.findall(r"\[HV_SOC_SLEEP_COPROC_([A-Z0-9]+)\]\s*=\s*\{\s*\"([a-z0-9-]+)\"", c)
    assert [r[0] for r in rows] == order[:-1]
    assert dict(rows) == {"DCP": "dcp", "DCPEXT0": "dcpext0", "DCPEXT1": "dcpext1", "PMP": "pmp",
                          "GPU": "gfx-asc", "ANS": "ans", "MTP": "mtp", "AOP": "aop",
                          "SMC": "smc", "SEP": "sep"}
    # no addresses: nodes by name, gates from the ADT's PMGR table
    assert not re.search(r"0x[0-9a-fA-F]{6,}", no_comments(c))
    init = no_comments(body(c, "void hv_soc_sleep_init(void)"))
    assert "pmgr_adt_gate(" in c and '"power-gates"' in c
    # failure mode 12: virtual gates go through the tested walk, never refused or skipped
    resolve = no_comments(body(c, "static bool hv_soc_sleep_resolve_gates("))
    assert "hv_soc_sleep_gate_words(hv_soc_sleep_pmgr_lookup" in resolve
    assert "gate.virt ||" not in resolve
    lookup = no_comments(body(c, "static int hv_soc_sleep_pmgr_lookup("))
    assert "pmgr_device_gate(die, id" in lookup
    assert "smp_resets_would_return_here()" in init


def test_rvbar_check_used_here_never_writes():
    smp = no_comments((REPO / "src/smp.c").read_text())
    fn = body(smp, "bool smp_resets_would_return_here(void)")
    for bad in ("write64", "write32", "smp_point_rvbar_here", "smp_prepare_rvbar", "msr("):
        assert bad not in fn, bad
    assert "smp_rvbar_reaches_here(" in fn
    assert "RVBAR_LOCK" in fn


def test_idle_mask_brackets_the_wait_only():
    exc = no_comments((WIN / "hv_exc.c").read_text())
    wait = body(exc, "void hv_guest_idle_wait(void)")
    i_set = wait.index("__atomic_or_fetch(&hv_cpus_idle_el2")
    i_wfi = wait.index("cpu_wfi_stateless();")
    i_clr = wait.index("__atomic_and_fetch(&hv_cpus_idle_el2")
    assert i_set < i_wfi < i_clr
    # no early return between setting and clearing it
    assert "return" not in wait[i_set:i_clr]


def test_only_t8142_rows_offer_it():
    text = (WIN / "hv_platform.c").read_text()
    rows = re.findall(r"\{[^{}]*\.chip_id\s*=\s*(\w+)[^{}]*\}", text)
    blocks = re.findall(r"\{[^{}]*\.chip_id\s*=\s*\w+[^{}]*\}", text)
    flagged = [chip for chip, blk in zip(rows, blocks) if ".supports_soc_sleep_query = true" in blk]
    assert flagged == ["T8142"] * rows.count("T8142") and flagged
    hv = no_comments((WIN / "hv.c").read_text())
    boot = body(hv, "hv_boot_windows_mu_standalone(")
    assert "hv_soc_sleep_init();" in boot


def test_sampler_is_bounded_and_outside_the_idle_window():
    """Failure mode 10: the idle path samples, but cheaply, rarely, and never inside the window
    in which the core counts as idle."""
    src = no_comments((WIN / "hv_soc_sleep.c").read_text())
    fn = body(src, "void hv_soc_sleep_sample(void)")
    # gated before any read: set-up finished and a standby epoch, through the tested helper
    i_ready = fn.index("hv_soc_sleep_ready")
    i_due = fn.index("hv_soc_sleep_sample_due(")
    i_cas = fn.index("__atomic_compare_exchange_n(&hv_soc_sleep_next")
    i_query = fn.index("hv_soc_sleep_query();")
    assert i_ready < i_due < i_cas < i_query
    # the early-out on ready comes before the standby query and the counter reads
    assert fn.index("return;") < fn.index("hv_standby_ctl(")
    # one period of the counter: once a second, from CNTFRQ, not a literal
    assert "mrs(CNTFRQ_EL0)" in fn and "hv_host_counter()" in fn
    assert not re.search(r"0x[0-9a-fA-F]{3,}|\b\d{4,}\b", fn)
    # it prints only through the query's change log
    assert "printf" not in fn
    for bad in ("read32", "write32", "write64", "malloc", "asc_"):
        assert bad not in fn, bad

    exc = no_comments((WIN / "hv_exc.c").read_text())
    wait = body(exc, "void hv_guest_idle_wait(void)")
    assert wait.count("hv_soc_sleep_sample();") == 1
    assert wait.index("hv_soc_sleep_sample();") < wait.index("__atomic_or_fetch(&hv_cpus_idle_el2")


def test_init_names_each_power_word():
    """The first boot log must carry the PS registers each must-stop entry resolved to, so they
    can be checked against the Linux table before anything relies on them."""
    src = no_comments((WIN / "hv_soc_sleep.c").read_text())
    init = body(src, "void hv_soc_sleep_init(void)")
    assert re.search(r'printf\("HV: soc sleep: %s gate %u ps 0x%lx\\n"', init)


def test_headroom_is_measured_only_and_printed_once_per_epoch():
    """Failure mode 11: each idle core records its own next guest deadline during a standby
    epoch; the samples go into a histogram printed when the epoch ends.  No timer changes."""
    src = no_comments((WIN / "hv_soc_sleep.c").read_text())
    own = body(src, "static unsigned long long hv_soc_sleep_own_deadline(void)")
    # this core's own EL02 timers, in the counter domain of hv_guest_timer_counter()
    for reg in ("CNTV_CTL_EL02", "CNTV_CVAL_EL02", "CNTVOFF_EL2", "CNTP_CTL_EL02",
                "CNTP_CVAL_EL02"):
        assert f"mrs({reg})" in own, reg
    assert "msr(" not in src
    assert own.count("hv_soc_sleep_timer_deadline(") == 2

    fn = body(src, "void hv_soc_sleep_sample(void)")
    # recorded only in a standby epoch, by the core itself, before the rate limit
    rec = fn.index("__atomic_store_n(&hv_soc_sleep_deadline[smp_id()]")
    assert re.search(r"if \(standby\)\s*__atomic_store_n\(&hv_soc_sleep_deadline\[smp_id\(\)\]", fn)
    assert fn.index("hv_standby_ctl(") < rec < fn.index("hv_soc_sleep_sample_due(")
    # the histogram once per sample, after the query
    assert fn.index("hv_soc_sleep_query();") < fn.index("hv_soc_sleep_note_headroom();")
    assert fn.count("hv_soc_sleep_note_headroom();") == 1

    note = body(src, "static void hv_soc_sleep_note_headroom(void)")
    assert "HV_SOC_SLEEP_HEADROOM_AWAKE" in note
    assert re.search(r"if \(!\(in_guest & ~idle & ~self\)\)", note)
    assert "(in_guest & idle) | self" in note
    assert "hv_host_counter()" in note and "mrs(CNTFRQ_EL0)" in note
    for f in (own, fn, note):
        assert "printf" not in f
        assert not re.search(r"0x[0-9a-fA-F]{3,}|\b\d{4,}\b", f)

    end = body(src, "void hv_soc_sleep_epoch_end(void)")
    assert end.count("printf(") == 1
    assert "__atomic_exchange_n(&hv_soc_sleep_headroom[i], 0" in end
    # a new epoch starts conservative: unrecorded cores read as due now
    assert "__atomic_store_n(&hv_soc_sleep_deadline[i], 0" in end
    assert end.index("hv_soc_sleep_ready") < end.index("printf(")

    hv = no_comments((WIN / "hv.c").read_text())
    assert hv.count("hv_soc_sleep_epoch_end();") == 1
    leave = body(hv, "static void hv_standby_leave(void)\n{")
    assert "hv_soc_sleep_epoch_end();" in leave
    ctl = body(hv, "u64 hv_standby_ctl(u64 op)")
    assert ctl.count("hv_standby_leave();") == 1
    assert ctl.index("if (op == HV_STANDBY_CTL_EXIT)") < ctl.index("hv_standby_leave();")
