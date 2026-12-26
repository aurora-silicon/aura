# SPDX-License-Identifier: MIT
"""Suspend to RAM under a Windows guest: the opt-in and the register snapshot
(src/hv/windows/hv_s2r.h, hv_vcpu_snapshot.h), and the cores' way back (hv_s2r_cpu.h).

The decisions are compiled from the headers; the order and the hook are source rules, as they
only run at EL2.  What the snapshot really brings back is proven on the machine, by the
rehearsals that winsleep=2 to 4 turn on.  Nothing here touches hardware.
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
#include "hv_s2r.h"
#include "hv_s2r_cpu.h"
#include "hv_vcpu_snapshot.h"

#define FPEN (3ULL << 20)
#define SMEN(v) ((unsigned long long)(v) << 24)
#define ZEN(v) ((unsigned long long)(v) << 16)

static void modes(void)
{
    /* only the exact values count: a typo or a newer build's value is off, never "more" */
    assert(hv_s2r_parse_mode("1") == HV_S2R_STANDBY);
    assert(hv_s2r_parse_mode("1\nboot=") == HV_S2R_STANDBY);
    assert(hv_s2r_parse_mode("2") == HV_S2R_REHEARSE);
    assert(hv_s2r_parse_mode("2\n") == HV_S2R_REHEARSE);
    assert(hv_s2r_parse_mode("") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("\n") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("0") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("3") == HV_S2R_CYCLE);
    assert(hv_s2r_parse_mode("4") == HV_S2R_FREEZE);
    assert(hv_s2r_parse_mode("5") == HV_S2R_SOC);
    assert(hv_s2r_parse_mode("5\n") == HV_S2R_SOC);
    assert(hv_s2r_parse_mode("6") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("12") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("2 ") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("yes") == HV_S2R_OFF);

    assert(hv_s2r_rehearsal_due(1, 1, 100, 100));
    assert(!hv_s2r_rehearsal_due(1, 1, 99, 100));
    assert(!hv_s2r_rehearsal_due(1, 0, 100, 0));
    assert(!hv_s2r_rehearsal_due(0, 1, 100, 0));
}

static void features(void)
{
    struct hv_vcpu_ids id;

    /* a core with nothing optional, and no SIMD access from EL2 */
    memset(&id, 0, sizeof(id));
    assert(hv_vcpu_features(&id) == HV_VCPU_HAS_BASE);
    assert(hv_vcpu_num_brps(&id) == 1 && hv_vcpu_num_wrps(&id) == 1);

    id.cptr_el2 = FPEN;
    assert(hv_vcpu_features(&id) == (HV_VCPU_HAS_BASE | HV_VCPU_HAS_FP));
    id.pfr0 = 0xfULL << 20; /* no SIMD at all */
    assert(!(hv_vcpu_features(&id) & HV_VCPU_HAS_FP));

    /* SME: the guest can have live state as soon as SMEN bit 0 is set */
    memset(&id, 0, sizeof(id));
    id.pfr1 = 1ULL << 24;
    for (int v = 0; v < 4; v++) {
        id.cptr_el2 = SMEN(v);
        assert(hv_vcpu_features(&id) & HV_VCPU_HAS_TPIDR2);
        assert(!!(hv_vcpu_features(&id) & HV_VCPU_HAS_SME) == (v & 1));
    }
    /* SVE: anything but fully trapped counts as possibly live */
    memset(&id, 0, sizeof(id));
    id.pfr0 = 1ULL << 32;
    assert(!(hv_vcpu_features(&id) & HV_VCPU_HAS_SVE));
    id.cptr_el2 = ZEN(1);
    assert(hv_vcpu_features(&id) & HV_VCPU_HAS_SVE);

    /* fields that need more than "present" */
    memset(&id, 0, sizeof(id));
    id.pfr1 = 1ULL << 8;
    assert(!(hv_vcpu_features(&id) & HV_VCPU_HAS_MTE)); /* instructions only, no registers */
    id.pfr1 = 2ULL << 8;
    assert(hv_vcpu_features(&id) & HV_VCPU_HAS_MTE);
    id.mmfr0 = 1ULL << 56;
    assert((hv_vcpu_features(&id) & (HV_VCPU_HAS_FGT | HV_VCPU_HAS_FGT2)) == HV_VCPU_HAS_FGT);
    id.mmfr0 = 2ULL << 56;
    assert(hv_vcpu_features(&id) & HV_VCPU_HAS_FGT2);
    id.dfr0 = (5ULL << 12) | (3ULL << 20);
    assert(hv_vcpu_num_brps(&id) == 6 && hv_vcpu_num_wrps(&id) == 4);
}

static void refusals(void)
{
    unsigned long long has = HV_VCPU_HAS_BASE | HV_VCPU_HAS_FP;

    assert(hv_vcpu_refusal(has, 0, 0, 1) == HV_VCPU_OK);
    assert(hv_vcpu_refusal(has, 0, 0, 0) == HV_VCPU_REFUSE_IRQS_ON);
    assert(hv_vcpu_refusal(has, 1, 0, 1) == HV_VCPU_REFUSE_NESTED);
    assert(hv_vcpu_refusal(has | HV_VCPU_HAS_SVE, 0, 0, 1) == HV_VCPU_REFUSE_SVE);
    assert(hv_vcpu_refusal(has | HV_VCPU_HAS_SME, 0, 0, 1) == HV_VCPU_OK);
    assert(hv_vcpu_refusal(has | HV_VCPU_HAS_SME, 0, 1, 1) == HV_VCPU_REFUSE_STREAMING);
    assert(hv_vcpu_refusal(has | HV_VCPU_HAS_SME, 0, 2, 1) == HV_VCPU_REFUSE_STREAMING);
    assert(hv_vcpu_refusal(HV_VCPU_HAS_BASE, 0, 0, 1) == HV_VCPU_REFUSE_FP);
}

static void differences(void)
{
    static struct hv_vcpu_snapshot a, b;

    a.has = HV_VCPU_HAS_BASE;
    a.brps = 6;
    a.wrps = 4;
#define SAME() (b = a, hv_vcpu_snapshot_diff(&a, &b))
    assert(SAME() == -1);

    /* every register is compared, and named */
    for (int i = 0; i < HV_VCPU_REG_COUNT; i++) {
        SAME();
        b.reg[i] ^= 1ULL << 63;
        assert(hv_vcpu_snapshot_diff(&a, &b) == i);
        assert(hv_vcpu_reg_name(i)[0]);
    }
    /* a timer's status moves by itself; its enable does not */
    SAME();
    b.reg[HV_VCPU_REG_CNTV_CTL_EL02] ^= 4;
    b.reg[HV_VCPU_REG_CNTP_CTL_EL02] ^= 4;
    assert(hv_vcpu_snapshot_diff(&a, &b) == -1);
    b.reg[HV_VCPU_REG_CNTV_CTL_EL02] ^= 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_REG_CNTV_CTL_EL02);

    /* the parts past the table, each under its own name */
    SAME(), b.dbgbvr[5] = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_DEBUG);
    SAME(), b.dbgwcr[3] = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_DEBUG);
    SAME(), b.dbgwcr[4] = 1; /* not one this core has */
    assert(hv_vcpu_snapshot_diff(&a, &b) == -1);
    SAME(), b.actlr = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_ACTLR);
    SAME(), b.oslk = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_OSLK);
    SAME(), b.simd[511] = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_FP);
    SAME(), b.hcr = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_HCR);
    SAME(), b.has |= HV_VCPU_HAS_MTE;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_SHAPE);

    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_REG_SCTLR_EL12), "SCTLR_EL12"));
    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_REG_CNTHCTL_EL2), "CNTHCTL_EL2"));
    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_DIFF_DEBUG), "debug registers"));
    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_DIFF_HCR), "HCR_EL2"));
    assert(!strcmp(hv_vcpu_reg_name(-1), "nothing"));
    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_DIFF_SHAPE + 1), "nothing"));
}

static void wakes(void)
{
    /* every core in turn, whatever the gaps; the same one again only if it is alone */
    /* Cores still to do go first; once all had their turn, everyone again. */
    assert(hv_s2r_cpu_wanted(0x3bf, 0) == 0x3bf);
    assert(hv_s2r_cpu_wanted(0x3bf, 0x3be) == 1);
    assert(hv_s2r_cpu_wanted(0x3bf, 0x3bf) == 0x3bf);
    assert(hv_s2r_cpu_next(0, -1) == -1);
    assert(hv_s2r_cpu_next(0x3fe, -1) == 1);
    assert(hv_s2r_cpu_next(0x3fe, 1) == 2);
    assert(hv_s2r_cpu_next(0x3fe, 9) == 1);
    assert(hv_s2r_cpu_next(0x202, 1) == 9);
    assert(hv_s2r_cpu_next(0x10, 4) == 4);
    assert(hv_s2r_cpu_next(1ULL << 63, 63) == 63);

    /* the wait ends on every way out, and on no step on the way there */
    for (unsigned int i = HV_S2R_CPU_IDLE; i <= HV_S2R_CPU_MMU_ON; i++)
        assert(!hv_s2r_cpu_settled(i));
    assert(!hv_s2r_cpu_settled(HV_S2R_CPU_HELD));
    assert(hv_s2r_cpu_settled(HV_S2R_CPU_REFUSED));
    assert(hv_s2r_cpu_settled(HV_S2R_CPU_AWAKE));
}

static void freeze(void)
{
    /* ten cores, the boot core 0, all quiet, the next timer a second away */
    const struct hv_s2r_freeze_state ok = {
        .others = 0x3fe, .proven = 0x3fe, .in_guest = 0x3ff, .idle = 0x3fe,
        .deadline = 25000000, .now = 1000000, .freq = 24000000,
    };
    struct hv_s2r_freeze_state s;

#define WITH(change) (s = ok, change, hv_s2r_freeze_decide(&s))
    assert(WITH((void)0) == HV_S2R_FREEZE_OK);
    assert(WITH(s.others = 0) == HV_S2R_FREEZE_NOT_PROVEN); /* nothing to learn from */
    for (int i = 1; i < 10; i++) { /* any one core is enough to stop it */
        assert(WITH(s.proven &= ~(1ULL << i)) == HV_S2R_FREEZE_NOT_PROVEN);
        assert(WITH(s.in_guest &= ~(1ULL << i)) == HV_S2R_FREEZE_NOT_GUEST);
        assert(WITH(s.idle &= ~(1ULL << i)) == HV_S2R_FREEZE_AWAKE);
    }
    assert(WITH(s.pending = 1) == HV_S2R_FREEZE_PENDING);
    /* a timer that has fired, one just too near, the nearest that is far enough, and none */
    assert(WITH(s.deadline = 0) == HV_S2R_FREEZE_TIMER);
    assert(WITH(s.deadline = s.now) == HV_S2R_FREEZE_TIMER);
    assert(WITH(s.deadline = s.now + 4799999) == HV_S2R_FREEZE_TIMER);
    assert(WITH(s.deadline = s.now + 4800000) == HV_S2R_FREEZE_OK);
    assert(WITH(s.deadline = ~0ULL) == HV_S2R_FREEZE_OK);
}

/* Failure modes 8 to 12: the word EXIT gives back to the guest. */
static void report(void)
{
    struct hv_s2r_report r;
    unsigned w;

    /* 8: not armed (winsleep=1 or off) is exactly the old answer, whatever the fields say */
    memset(&r, 0xff, sizeof(r));
    r.armed = 0;
    assert(hv_s2r_report_word(&r) == 1);

    /* 12: armed, nothing ran yet: bit 0, armed, the mode, and nothing else */
    memset(&r, 0, sizeof(r));
    r.armed = 1;
    r.mode = HV_S2R_REHEARSE;
    assert(hv_s2r_report_word(&r) == (1u | 2u | (2u << 2)));
    r.mode = HV_S2R_FREEZE;
    assert(hv_s2r_report_word(&r) == (1u | 2u | (4u << 2)));

    /* each field in its place */
    memset(&r, 0, sizeof(r));
    r.armed = 1;
    r.mode = HV_S2R_REHEARSE;
    r.rehearsal_stopped = 1;
    assert(hv_s2r_report_word(&r) == (0xbu | (1u << 5)));
    r.rehearsal_stopped = 0;
    r.cycle_stopped = 1;
    assert(hv_s2r_report_word(&r) == (0xbu | (1u << 6)));
    r.cycle_stopped = 0;
    r.rehearsed = 0x3ff;
    assert(hv_s2r_report_word(&r) == (0xbu | (0x3ffu << 7)));
    r.rehearsed = 0;
    r.cycled = 0x3fe;
    assert(hv_s2r_report_word(&r) == (0xbu | (0x3feu << 17)));
    r.cycled = 0;
    r.refused = 2;
    assert(hv_s2r_report_word(&r) == (0xbu | (2u << 27)));
    r.refused = 0;
    r.freezes = 7;
    assert(hv_s2r_report_word(&r) == (0xbu | (1u << 30)));

    /* 10: no field reaches its neighbour */
    memset(&r, 0, sizeof(r));
    r.armed = 1;
    r.mode = HV_S2R_REHEARSE;
    r.rehearsed = ~0ULL;
    assert(hv_s2r_report_word(&r) == (0xbu | (0x3ffu << 7)));
    r.rehearsed = 0;
    r.cycled = ~0ULL;
    assert(hv_s2r_report_word(&r) == (0xbu | (0x3ffu << 17)));
    r.cycled = 0;
    for (unsigned n = 3; n; n <<= 1) {
        r.refused = n;
        assert(hv_s2r_report_word(&r) == (0xbu | (3u << 27)));
    }

    /* 9 and 12: everything at once still fits in 31 bits, and a stop shows next to passes */
    memset(&r, 0xff, sizeof(r));
    r.armed = 1;
    r.mode = HV_S2R_FREEZE;
    w = hv_s2r_report_word(&r);
    assert(w == 0x5ffffff3u);
    assert(!(w & 0x80000000u) && (w & 1));
    assert(HV_S2R_REPORT_CPUS == 10);

    /* 13: mode 5 has the SoC's fields where the masks were, and only there */
    memset(&r, 0, sizeof(r));
    r.armed = 1;
    r.mode = HV_S2R_SOC;
    r.rehearsed = r.cycled = ~0ULL;
    assert(hv_s2r_report_word(&r) == (1u | 2u | (5u << 2)));
    r.soc_sleeps = 3;
    assert(hv_s2r_report_word(&r) == (0x17u | (3u << 7)));
    r.soc_sleeps = 5000;
    assert(hv_s2r_report_word(&r) == (0x17u | (1023u << 7)));
    r.soc_sleeps = 0;
    r.soc_verdict = 6;
    assert(hv_s2r_report_word(&r) == (0x17u | (6u << 17)));
    r.soc_verdict = 0;
    r.soc_stopped = 1;
    assert(hv_s2r_report_word(&r) == (0x17u | (1u << 22)));
    r.soc_stopped = 0;
    r.soc_failure = 9;
    assert(hv_s2r_report_word(&r) == (0x17u | (9u << 23)));
    memset(&r, 0xff, sizeof(r));
    r.armed = 1;
    r.mode = HV_S2R_SOC;
    assert(hv_s2r_report_word(&r) == 0x5ffffff7u);
    /* and below mode 5 the SoC's fields show nowhere */
    memset(&r, 0, sizeof(r));
    r.armed = 1;
    r.mode = HV_S2R_FREEZE;
    r.soc_sleeps = r.soc_verdict = r.soc_failure = ~0u;
    r.soc_stopped = 1;
    assert(hv_s2r_report_word(&r) == (1u | 2u | (4u << 2)));
}

int main(void)
{
    report();
    wakes();
    freeze();
    modes();
    features();
    refusals();
    differences();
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


def in_order(text, items):
    at = 0
    for item in items:
        at = text.index(item, at) + len(item)


def table(name):
    text = no_comments((WIN / "hv_vcpu_snapshot.h").read_text())
    block = re.search(rf"#define {name}\(X\)((?:.*\\\n)*.*)", text).group(1)
    return re.findall(r"X\((\w+), (\d), (\d), (\d+), (\d+), (\d), (\w+), (\w+)\)", block)


def test_decisions(tmp_path):
    src = tmp_path / "s2r.c"
    src.write_text(HARNESS)
    exe = tmp_path / "s2r"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", f"-I{WIN}",
                    str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)


def test_guest_registers_go_through_the_redirected_names():
    """Failure mode 2: with E2H set a plain _EL1 name is EL2's own register, so one that has a
    redirected form must use it."""
    redirected = {"SCTLR", "CPACR", "TTBR0", "TTBR1", "TCR", "TCR2", "SCTLR2", "AFSR0", "AFSR1",
                  "ESR", "FAR", "MAIR", "AMAIR", "VBAR", "CONTEXTIDR", "CNTKCTL", "ELR", "SPSR",
                  "SCXTNUM", "SMCR", "TFSR", "PIR", "PIRE0", "POR", "GCSCR", "GCSPR"}
    rows = table("HV_VCPU_GUEST_REGS")
    names = [r[0] for r in rows]
    for base in redirected:
        assert f"{base}_EL12" in names, base
        assert f"{base}_EL1" not in names, base
    for row in rows:
        if row[0].endswith(("_EL12", "_EL02")):
            assert row[2] == "5", row  # op1 of the redirected space
    everything = names + [r[0] for r in table("HV_VCPU_HOST_REGS")]
    assert len(everything) == len(set(everything))


def test_restore_order():
    """Failure mode 4."""
    names = [r[0] for r in table("HV_VCPU_GUEST_REGS")]
    at = names.index
    for reg in ("MAIR_EL12", "TCR_EL12", "TCR2_EL12", "TTBR0_EL12", "TTBR1_EL12", "PIR_EL12",
                "PIRE0_EL12", "SCTLR2_EL12"):
        assert at(reg) < at("SCTLR_EL12"), reg
    assert at("CNTVOFF_EL2") < at("CNTV_CVAL_EL02") < at("CNTV_CTL_EL02")
    assert at("CNTP_CVAL_EL02") < at("CNTP_CTL_EL02")

    src = no_comments((WIN / "hv_vcpu_snapshot.c").read_text())
    fn = body(src, "int hv_vcpu_snapshot_restore_guest(")
    # a stale snapshot is refused, and used once
    assert fn.index("if (!s->valid)") < fn.index("s->valid = 0;") < fn.index("snap_simd_restore(")
    # the debug pairs before the table, which holds MDSCR; the guest's TLB entries last
    assert fn.index("snap_debug_write(s, false);") < fn.index("HV_VCPU_GUEST_REGS(X)")
    assert fn.index("HV_VCPU_GUEST_REGS(X)") < fn.index("tlbi vmalls12e1")

    save = body(src, "enum hv_vcpu_refusal hv_vcpu_snapshot_save(")
    assert save.index("s->valid = 0;") < save.index("return no;") < save.index("s->valid = 1;")

    clobber = body(src, "static void snap_clobber_guest(")
    assert clobber.index("msr(SYS_SCTLR_EL12, 0);") < clobber.index("HV_VCPU_GUEST_REGS(X)")


def test_rehearsal_never_touches_the_host_registers():
    """Failure mode 9: aura runs on them."""
    src = no_comments((WIN / "hv_vcpu_snapshot.c").read_text())
    for fn in ("static void snap_clobber_guest(", "int hv_vcpu_snapshot_restore_guest("):
        assert "HV_VCPU_HOST_REGS" not in body(src, fn), fn
    rehearse = body(src, "enum hv_vcpu_refusal hv_vcpu_snapshot_rehearse(")
    assert "restore_host" not in rehearse
    # nothing runs between the clobber and the restore
    assert re.search(r"snap_clobber_guest\(s\);\s*hv_vcpu_snapshot_restore_guest\(s\);", rehearse)
    s2r = no_comments((WIN / "hv_s2r.c").read_text())
    assert "restore_host" not in s2r


def test_hook_is_gated_and_outside_the_idle_window():
    s2r = no_comments((WIN / "hv_s2r.c").read_text())
    fn = body(s2r, "int hv_s2r_idle(void)")
    # off: one load and out, before the epoch query and the counter
    assert fn.index("hv_s2r_gathers()") < fn.index("return 0;") < fn.index("hv_host_counter()")
    assert "&hv_s2r_rehearsing" in body(s2r, "int hv_s2r_gathers(void)")
    assert fn.index("hv_s2r_rehearsal_due(") < fn.index("hv_vcpu_snapshot_rehearse(")
    assert "printf" not in fn

    # only the explicit mode turns it on, and only where the SoC is qualified
    init = body(s2r, "void hv_s2r_init(void)")
    assert re.search(r"if \(hv_s2r_mode < HV_S2R_REHEARSE \|\| "
                     r"!hv_soc_caps_get\(\)->supports_soc_sleep_query\)\s*return;", init)
    assert s2r.count("&hv_s2r_rehearsing, true") == 1

    # the first failure stops all of them
    failed = body(s2r, "static void hv_s2r_rehearsal_failed(")
    assert failed.index("__atomic_exchange_n(&hv_s2r_rehearsing, false") < failed.index("printf")

    exc = no_comments((WIN / "hv_exc.c").read_text())
    wait = body(exc, "void hv_guest_idle_wait(void)")
    assert wait.count("hv_s2r_idle()") == 1
    assert wait.index("hv_s2r_idle()") < wait.index("__atomic_or_fetch(&hv_cpus_idle_el2")


def test_every_idle_core_is_gathered_and_the_guest_looks_after_a_sleep():
    """Failure modes 14 and 15."""
    # Windows' platform idle state comes through AURASLP, not a WFI
    enter = no_comments(body((WIN / "hv_sleep.c").read_text(), "static u64 hv_sleep_enter_idle(void)"))
    assert re.search(r"if \(hv_s2r_gathers\(\)\)\s*hv_guest_idle_wait\(\);\s*"
                     r"else\s*hv_el2_wfi_fp_safe\(\);", enter)
    # the count is read around the hold, and a core that saw it move does not wait again
    fn = no_comments(body((WIN / "hv_s2r.c").read_text(), "int hv_s2r_idle(void)"))
    in_order(fn, ["generation = hv_s2r_soc_generation();", "hv_s2r_cpu_idle(",
                  "hv_s2r_soc_generation() != generation", "return 1;", "hv_s2r_rehearsal_due("])
    wait = no_comments(body((WIN / "hv_exc.c").read_text(), "void hv_guest_idle_wait(void)"))
    assert re.search(r"if \(hv_s2r_idle\(\)\)\s*return;", wait)


def test_wake_order():
    """hv_s2r_cpu.h: what must come before what on the way to the hold and back."""
    src = no_comments((WIN / "hv_s2r_cpu.c").read_text())

    # held: memory first (5, 6), then `state`, as the boot core acts on it; the order after that
    held = body(src, "static u64 s2r_cpu_held(")
    in_order(held, ["dc_civac_range((void *)sp", "dc_civac_range(c, sizeof(*c));", "dsb sy",
                    "HV_S2R_CPU_HELD", "HV_S2R_CPU_WAIT", "s2r_cpu_off(c);", "s2r_cpu_reenter(c);",
                    "return 0;"])

    # way back: nothing but the kept registers and the stack before the MMU is on
    wake = body(src, "static void s2r_cpu_wake(")
    in_order(wake, ["msr(DAIF", "msr(MAIR_EL1", "msr(TCR_EL1", "msr(TTBR0_EL1", "msr(TTBR1_EL1",
                    "tlbi alle2", "msr(SCTLR_EL1", "hv_s2r_ctx_resume("])
    assert "printf" not in wake and "state" not in wake

    # then the hypervisor's registers before the guest's, and both compared; nothing before `go`
    cycle = body(src, "static void s2r_cpu_cycle(")
    in_order(cycle, ["__atomic_compare_exchange_n(&c->state", "hv_vcpu_snapshot_save(&c->guest)",
                     "s2r_el2_save(&c->el2)", "hv_s2r_ctx_call(", "s2r_cpu_put_back(c);",
                     "HV_S2R_CPU_AWAKE", "&c->hold", "smp_send_ipi(smp_id());"])
    in_order(body(src, "static void s2r_cpu_put_back("),
             ["&c->go", "hv_vcpu_snapshot_restore_host(", "s2r_el2_restore(",
              "hv_vcpu_snapshot_restore_guest(", "s2r_el2_diff(", "hv_vcpu_snapshot_diff("])

    # the boot core arms the way back before it asks
    in_order(body(src, "static bool s2r_cpu_ask("),
             ["smp_cycle_arm(", "HV_S2R_CPU_WAIT", "HV_S2R_CPU_REQUEST);", "hv_kick_cpu("])
    # a lost core stays armed, and only one that came back is compared, disarmed and counted
    back = body(src, "static bool s2r_cpu_back(")
    assert "disarm" not in back and "s2r_cpu_done" not in back
    turn = body(src, "static void s2r_cpu_turn(")
    assert re.search(r"if \(!s2r_cpu_back\(cpu, false\)\) \{\s*hv_windows_s2r_mark_end\(\);"
                     r"\s*return;", turn)
    in_order(turn, ["s2r_cpu_going(cpu)", "HV_S2R_CPU_REENTER", "s2r_cpu_back(cpu, false)",
                    "s2r_cpu_whole(cpu, c, 1)", "s2r_cpu_release(cpu);", "s2r_cpu_done(cpu);",
                    "if (!whole)", "return;", "s2r_cpu_ok++;"])


def test_reentry_finds_what_a_reset_leaves():
    """hv_s2r_cpu.h: the rehearsal loses the registers, the MMU and the stack, and takes the reset
    path's own way from there."""
    src = no_comments((WIN / "hv_s2r_cpu.c").read_text())
    again = body(src, "s2r_cpu_reenter(struct s2r_cpu *c)")
    in_order(again, ["hv_vcpu_snapshot_clobber(&c->guest);", "s2r_el2_clobber();",
                     "hv_s2r_reenter(", "SCTLR_M | SCTLR_C", "c->wake_stack + S2R_CPU_WAKE_STACK",
                     "smp_cycle_wake)"])
    asm = (WIN / "hv_asm.S").read_text()
    asm = no_comments(asm[asm.index("\nhv_s2r_reenter:"):])
    in_order(asm, ["dsb sy", "msr SCTLR_EL1, x0", "isb", "mov sp, x1", "br x2"])
    # what EL2 itself runs on is left alone: aura is still on it
    clobber = body((WIN / "hv_vcpu_snapshot.c").read_text(), "static bool snap_host_quiet(")
    for reg in ("HCR_EL2", "VTTBR_EL2", "VTCR_EL2", "CPTR_EL2", "MDCR_EL2", "CNTHCTL_EL2",
                "TPIDR_EL2", "VBAR"):
        assert f"HV_VCPU_REG_{reg}" not in clobber, reg


def test_no_core_goes_off_while_the_soc_stays_up():
    """hv_s2r_cpu.h, failure mode 1: such a core never comes back.  One place tells them to, and
    only the sleep calls it, with nothing left that can refuse (test_windows_s2r_soc.py)."""
    src = no_comments((WIN / "hv_s2r_cpu.c").read_text())
    off = body(src, "unsigned long long hv_s2r_cpu_off(")
    # the cores wait for `go` once they are back (14): cleared before they can see the order
    in_order(off, ["->go = 0;", "s2r_cpu_tell(cores, HV_S2R_CPU_GO_OFF);", "HV_S2R_CPU_DOWN",
                   "smp_cycle_pmgr_off("])
    assert src.count("HV_S2R_CPU_GO_OFF") == 2  # and where the held core reads it
    assert src.count("smp_cycle_stop_self(") == 1
    in_order(body(src, "s2r_cpu_off(struct s2r_cpu *c)"),
             ["smp_cycle_stop_self(", "msr(CNTP_CTL_EL0", "C1_6_POWER_DOWN",
              "msr(SYS_IMP_APL_PMCR0, 0);", "DEEP_SLEEP_ENABLE", "HV_S2R_CPU_DOWN",
              "dc_civac_range(c, sizeof(*c));", "cpu_wfi_stateless();"])
    callers = [f.name for f in sorted((REPO / "src").rglob("*.c"))
               if re.search(r"\bhv_s2r_cpu_(off|start)\(", no_comments(f.read_text()))]
    assert callers == ["hv_s2r_cpu.c", "hv_s2r_soc.c"]
    # 12: all of them at once, with nothing read or waited for in between
    start = body(no_comments((REPO / "src/smp.c").read_text()), "void smp_cycle_start(u64 cores)")
    assert start.count("write32(") == 3
    for word in ("read32", "read64", "udelay", "mdelay", "timeout"):
        assert word not in start, word


def test_freeze_order():
    """hv_s2r_cpu.h, failure modes 3, 10, 13 and 14."""
    src = no_comments((WIN / "hv_s2r_cpu.c").read_text())
    freeze = body(src, "static void s2r_freeze(")
    # every core that answered gets its order, is waited for, then compared, and only then let go
    in_order(freeze, ["s2r_cpu_ask(i)", "s2r_cpu_going(i)", "held == cores",
                      "hv_s2r_soc_try(", "->go, 1", "s2r_cpu_tell(answered, order);",
                      "s2r_cpu_back(i, slept)", "s2r_cpu_whole(i", "s2r_cpu_release(i)",
                      "s2r_cpu_done(i)"])
    assert "return" not in freeze[freeze.index("s2r_cpu_ask("):freeze.index("s2r_cpu_done(i)")]
    # one that did not answer in time means nothing is tried: the others run on
    assert re.search(r"order = HV_S2R_CPU_RUN_ON;", freeze)
    held = freeze[freeze.index("if (frozen) {"):]
    assert held.index("hv_s2r_soc_try(") < held.index("order = HV_S2R_CPU_REENTER;") \
        < held.index("if (slept)")

    attempt = body(src, "static void s2r_freeze_try(")
    assert attempt.count("s2r_freeze(others);") == 1
    # a core of a guest that is not quite idle is waited for, but no interrupt of the boot core's
    in_order(body(src, "static u64 s2r_gather("),
             ["others & ~idle", "mrs(ISR_EL1)", ">= until", "return idle;"])
    in_order(attempt, ["s2r_gather(others)", "now = hv_host_counter()",
                       "hv_s2r_freeze_decide(", "HV_S2R_FREEZE_OK", "return;",
                       "!step && s2r_boot && s2r_freeze_ok && !hv_s2r_soc_due(others)", "return;",
                       "s2r_freeze(others);"])
    # outside of the test (step 0) each core has come back on its own first
    assert ".proven = step ? proven : proven & s2r_cpu_seen," in attempt

    # the core holds only after it said that it is back
    cycle = body(src, "static void s2r_cpu_cycle(")
    in_order(cycle, ["HV_S2R_CPU_AWAKE", "&c->hold", "smp_send_ipi("])


def test_a_core_that_is_not_the_same_never_runs_the_guest_again():
    """hv_s2r_cpu.h, failure mode 7: it stays at EL2, and the session ends as for a lost one."""
    src = no_comments((WIN / "hv_s2r_cpu.c").read_text())
    # every asked core waits once it is back, and only one place lets it go
    assert "c->hold = 1;" in body(src, "static bool s2r_cpu_ask(")
    assert src.count("->hold, 0") == body(src, "static void s2r_cpu_release(").count("->hold, 0") == 1
    turn = body(src, "static void s2r_cpu_turn(")
    in_order(body(turn, "if (whole)"), ["s2r_cpu_release(cpu);", "s2r_cpu_done(cpu);"])
    assert turn.count("s2r_cpu_release(") == 1
    freeze = body(src, "static void s2r_freeze(")
    assert len(re.findall(r"if \(whole & BIT\(i\)\)\s*s2r_cpu_(?:release|done)\(i\);", freeze)) == 2
    assert freeze.count("s2r_cpu_release(") == freeze.count("s2r_cpu_done(") == 1
    assert "bool good = whole == answered;" in freeze
    # none of these leaves the session running
    fails = re.findall(r"hv_windows_s2r_fail\((?:[^;]*?),\s*(true|false)\);", src)
    assert len(fails) == src.count("hv_windows_s2r_fail(") and set(fails) == {"true"}
    # the boot core compares after a refusal too, and has no one to end it
    boot = body(src, "enum hv_s2r_cpu_boot hv_s2r_cpu_boot_cycle(")
    assert re.search(r"if \(!s2r_cpu_same\(smp_id\(\), c\)\)\s*reboot\(\);", boot)
    assert boot.index("reboot();") < boot.index("HV_S2R_CPU_BOOT_NOT_DOWN")


def test_wakes_are_their_own_opt_in():
    s2r = no_comments((WIN / "hv_s2r.c").read_text())
    init = body(s2r, "void hv_s2r_init(void)")
    assert re.search(r"if \(hv_s2r_mode >= HV_S2R_CYCLE\)\s*hv_s2r_cpu_init\(hv_s2r_mode >= HV_S2R_FREEZE\);", init)
    src = no_comments((WIN / "hv_s2r_cpu.c").read_text())
    assert src.count("&s2r_cpu_on, true") == 1
    assert re.search(r"if \(freeze && all\)\s*s2r_freeze_others = others;", src)
    idle = body(src, "void hv_s2r_cpu_idle(")
    assert idle.index("&s2r_cpu_on") < idle.index("return;") < idle.index("smp_id()")

    # a core that was not armed goes the usual way
    smp = no_comments((REPO / "src/smp.c").read_text())
    wake = body(smp, "void smp_cycle_wake(void)")
    assert wake.index("if (!smp_cycle[i].fn)") < wake.index("msr(TPIDR_EL2")
    startup = no_comments((REPO / "src/startup.c").read_text())
    assert re.search(r"smp_cycle_wake\(\);\s*smp_secondary_entry\(\);", startup)


def test_exit_reports_the_last_epoch():
    """Failure modes 8 and 11: what EXIT gives back, and when the word changes."""
    hv = no_comments((WIN / "hv.c").read_text())
    exit_ = body(body(hv, "u64 hv_standby_ctl(u64 op)"), "if (op == HV_STANDBY_CTL_EXIT)")
    # the epoch ends (and its word is made) before the answer, on every EXIT, epoch or not; only
    # the test of the steps, which has its own epochs, keeps the guest from ending one
    assert re.search(r"if \(!hv_s2r_test_armed\(\)\)\s*hv_standby_leave\(\);", exit_)
    assert exit_.index("hv_standby_leave();") < exit_.rindex("return hv_s2r_exit_word();")
    assert "return 1;" not in exit_
    assert body(hv, "static void hv_standby_leave(void)\n{").count("hv_s2r_epoch_end();") == 1

    s2r = no_comments((WIN / "hv_s2r.c").read_text())
    word = body(s2r, "u32 hv_s2r_exit_word(void)")
    assert "hv_s2r_report_word(" not in word  # only read here, made once per epoch
    end = body(s2r, "void hv_s2r_epoch_end(void)")
    assert end.index("hv_s2r_cpu_epoch_end(&r)") < end.index("hv_s2r_report_word(&r)")
    # 11: the word is written only where an epoch ends, and once at boot before any could
    assert s2r.count("&hv_s2r_last_word,") == 3  # init, epoch_end, the load in exit_word
    assert "__atomic_store_n(&hv_s2r_last_word" in end
    init = body(s2r, "void hv_s2r_init(void)")
    assert init.index("__atomic_store_n(&hv_s2r_last_word") < init.index("&hv_s2r_rehearsing, true")
    # a power-cycle stop counts only on a boot that armed them
    cpu = no_comments((WIN / "hv_s2r_cpu.c").read_text())
    assert "r->cycle_stopped = s2r_cpu_armed && !" in body(cpu, "void hv_s2r_cpu_epoch_end(")
    assert cpu.count("s2r_cpu_armed = true;") == 1
    # 8: a boot that never armed answers exactly 1
    assert re.search(r"if \(!hv_s2r_rehearsals\)\s*return 1;", word)
