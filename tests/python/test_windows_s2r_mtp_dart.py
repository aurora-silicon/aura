# SPDX-License-Identifier: MIT
"""The MTP and its DART across a sleep of the SoC (src/hv/windows/hv_s2r_mtp_dart.h), simulated.

Behind the module is a model DART with one stream's registers, the MTP's CPU and its mailbox.  A
case takes the save, changes what a sleep may change, and looks at what the way back says and
writes.  The cases follow the list of failures in the header.  Nothing here touches hardware.
"""

from pathlib import Path
import re
import subprocess

import pytest

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "hv_s2r_mtp_dart.h"

#define SID     33u /* past the first ENABLE word, so a wrong word or bit shows */
#define EN      (0xc00u + 4)
#define EN_BIT  (1u << 1)
#define TCR     (0x1000u + 4 * SID)
#define TTBR    (0x1400u + 4 * SID)
#define TLB     0x80u
#define TLB_BSY (1u << 31)
#define ROOT    0x00801235u

static uint32_t regs[0x2000 / 4];
static bool running, message, exc;
static uint32_t fault_at;  /* this offset faults, 0: none */
static bool cpu_faults;
static uint32_t flush_us;  /* a TLB command stays busy this long */
static uint32_t busy_left;
static int writes, reads, flushes, waited;
static uint32_t flushed;

static uint32_t m_r32(void *ctx, uint32_t off)
{
    (void)ctx;
    reads++;
    assert(off < sizeof(regs) && !(off & 3));
    if (fault_at && off == fault_at) {
        exc = true;
        return 0xacce5515;
    }
    if (off == TLB)
        return regs[off / 4] | (busy_left ? TLB_BSY : 0);
    return regs[off / 4];
}

static void m_w32(void *ctx, uint32_t off, uint32_t val)
{
    (void)ctx;
    writes++;
    /* 6: the stream's own registers are never written */
    assert(off == TLB);
    flushes++;
    flushed = val;
    busy_left = flush_us;
}

static bool m_running(void *ctx)
{
    (void)ctx;
    if (cpu_faults)
        exc = true;
    return running;
}

static bool m_message(void *ctx)
{
    (void)ctx;
    return message;
}

static bool m_faulted(void *ctx)
{
    (void)ctx;
    return exc;
}

static void m_delay(void *ctx, uint32_t us)
{
    (void)ctx;
    waited += us;
    busy_left = busy_left > us ? busy_left - us : 0;
}

static const struct hv_s2r_mtp_dart_io io = {
    .r32 = m_r32,
    .w32 = m_w32,
    .cpu_running = m_running,
    .message = m_message,
    .faulted = m_faulted,
    .delay_us = m_delay,
};

static void live(void)
{
    memset(regs, 0, sizeof(regs));
    regs[EN / 4] = EN_BIT | (1u << 7); /* another stream's bit beside it */
    regs[TCR / 4] = 1;
    regs[TTBR / 4] = ROOT;
    running = true;
    message = exc = cpu_faults = false;
    fault_at = 0;
    flush_us = 3;
    busy_left = 0;
    writes = reads = flushes = waited = 0;
    flushed = 0;
}

static enum hv_s2r_mtp_save save(struct hv_s2r_mtp_dart *d)
{
    return hv_s2r_mtp_dart_save(d, &io, SID, true, false);
}

/* saved whole, as before a sleep */
static struct hv_s2r_mtp_dart slept(void)
{
    struct hv_s2r_mtp_dart d;

    memset(&d, 0xff, sizeof(d));
    live();
    assert(save(&d) == HV_S2R_MTP_SAVE_OK && d.taken);
    assert(writes == 0); /* the save only reads */
    reads = 0;
    return d;
}

/* 1 */
static void rests(void)
{
    const uint64_t ok = HV_S2R_MTP_WORD_ACCEPTED | HV_S2R_MTP_WORD_IDLE;

    assert(hv_s2r_mtp_rests(ok, HV_S2R_MTP_WANT_IDLE));
    /* the counts of a word say nothing */
    assert(hv_s2r_mtp_rests(ok | 0x0000ffffffffff10ULL, HV_S2R_MTP_WANT_IDLE));
    assert(!hv_s2r_mtp_rests(0, HV_S2R_MTP_WANT_IDLE));
    assert(!hv_s2r_mtp_rests(HV_S2R_MTP_WORD_IDLE, HV_S2R_MTP_WANT_IDLE));
    assert(!hv_s2r_mtp_rests(HV_S2R_MTP_WORD_ACCEPTED, HV_S2R_MTP_WANT_IDLE));
    assert(!hv_s2r_mtp_rests(ok | HV_S2R_MTP_WORD_WAITING, HV_S2R_MTP_WANT_IDLE));
    assert(!hv_s2r_mtp_rests(ok | HV_S2R_MTP_WORD_PENDING, HV_S2R_MTP_WANT_IDLE));
    /* the word is the last tick's; the guest asked for it back since */
    assert(!hv_s2r_mtp_rests(ok | (1ULL << HV_S2R_MTP_WORD_WANT), HV_S2R_MTP_WANT_ON));
    assert(!hv_s2r_mtp_rests(ok, HV_S2R_MTP_WANT_STATUS));
}

static void refusals(void)
{
    struct hv_s2r_mtp_dart d = {.taken = true};

    /* 1, 2: nothing is read for an MTP that is not at rest */
    live();
    assert(hv_s2r_mtp_dart_save(&d, &io, SID, false, false) == HV_S2R_MTP_SAVE_AWAKE);
    assert(!d.taken && reads == 0);
    d.taken = true;
    assert(hv_s2r_mtp_dart_save(&d, &io, SID, true, true) == HV_S2R_MTP_SAVE_BUSY);
    assert(!d.taken && reads == 0);
    /* 3 */
    d.taken = true;
    message = true;
    assert(save(&d) == HV_S2R_MTP_SAVE_BUSY && !d.taken);

    /* 4: each alone */
    live(); d.taken = true; running = false;
    assert(save(&d) == HV_S2R_MTP_SAVE_NOT_LIVE && !d.taken);
    live(); d.taken = true; busy_left = 5;
    assert(save(&d) == HV_S2R_MTP_SAVE_NOT_LIVE && !d.taken);
    live(); d.taken = true; regs[TCR / 4] = 0;
    assert(save(&d) == HV_S2R_MTP_SAVE_NOT_LIVE && !d.taken);
    live(); d.taken = true; regs[TCR / 4] = 3; /* translating, and something not aura's */
    assert(save(&d) == HV_S2R_MTP_SAVE_NOT_LIVE && !d.taken);
    live(); d.taken = true; regs[TTBR / 4] = ROOT & ~1u;
    assert(save(&d) == HV_S2R_MTP_SAVE_NOT_LIVE && !d.taken);

    /* 5: whatever else the garbage looks like */
    const uint32_t at[] = {TLB, EN, TCR, TTBR};
    for (unsigned i = 0; i < 4; i++) {
        live(); d.taken = true; fault_at = at[i];
        assert(save(&d) == HV_S2R_MTP_SAVE_FAULT && !d.taken);
    }
    live(); d.taken = true; cpu_faults = true;
    assert(save(&d) == HV_S2R_MTP_SAVE_FAULT && !d.taken);
    assert(writes == 0);
}

static void kept(void)
{
    struct hv_s2r_mtp_dart d = slept();

    /* another stream's enable is not this one's business */
    regs[EN / 4] = EN_BIT;
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_KEPT);
    assert(writes == 1 && flushes == 1 && flushed == ((1u << 8) | SID)); /* 8 */
    assert(waited == 3);
    /* 9: looked at once */
    reads = 0;
    regs[TCR / 4] = 0;
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_KEPT);
    assert(reads == 0 && writes == 1);

    /* an ENABLE that does not read back at all is the same before and after */
    live();
    regs[EN / 4] = 0;
    assert(save(&d) == HV_S2R_MTP_SAVE_OK);
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_KEPT);

    /* 10 */
    memset(&d, 0, sizeof(d));
    live();
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_KEPT && reads == 0 && writes == 0);
}

static void lost(void)
{
    struct hv_s2r_mtp_dart d;

    /* 6: each register alone, and nothing written */
    d = slept(); regs[EN / 4] &= ~EN_BIT;
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_LOST && writes == 0);
    d = slept(); regs[TCR / 4] = 0;
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_LOST && writes == 0);
    d = slept(); regs[TTBR / 4] ^= 0x100; /* valid still, another table */
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_LOST && writes == 0 && !d.taken);

    /* 7 */
    d = slept(); running = false;
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_STOPPED && writes == 0);

    /* 5: a fault is a fault, not a comparison */
    const uint32_t at[] = {EN, TCR, TTBR};
    for (unsigned i = 0; i < 3; i++) {
        d = slept(); fault_at = at[i];
        assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_FAULT && writes == 0);
    }
    d = slept(); cpu_faults = true;
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_FAULT && writes == 0);
    d = slept(); fault_at = TLB;
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_FAULT && waited == 0);

    /* 8: the bound is in, one past it is out, and the wait ends */
    d = slept(); flush_us = HV_S2R_MTP_DART_TLBI_US;
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_KEPT);
    d = slept(); flush_us = HV_S2R_MTP_DART_TLBI_US + 1;
    assert(hv_s2r_mtp_dart_woke(&d, &io) == HV_S2R_MTP_WOKE_TLB);
    assert(waited == HV_S2R_MTP_DART_TLBI_US);
}

int main(void)
{
    rests();
    refusals();
    kept();
    lost();
    puts("ok");
    return 0;
}
"""


def _body(src, head):
    i = src.index(head)
    j = src.index("{", i)
    depth = 0
    for k in range(j, len(src)):
        depth += {"{": 1, "}": -1}.get(src[k], 0)
        if depth == 0:
            return src[j:k + 1]
    raise AssertionError(head)


def _code(name):
    text = re.sub(r"/\*.*?\*/", "", (WIN / name).read_text(), flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_mtp_dart")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_mtp_dart.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_mtp_dart_across_a_sleep(output):
    assert output.strip().endswith("ok")


def test_registers_are_the_handoffs():
    """The stream looked at is the one mtp_handoff.c set up: the same offsets."""
    handoff, ours = _code("mtp_handoff.c"), _code("hv_s2r_mtp_dart.h")
    for theirs, name in (("DART_ENABLE", "ENABLE"), ("DART_TCR", "TCR"), ("DART_TTBR", "TTBR"),
                         ("DART_TLBI", "TLB_CMD")):
        a = re.search(rf"#define {theirs}\s+(0x[0-9a-f]+)", handoff)
        b = re.search(rf"#define HV_S2R_MTP_DART_{name}\s+(0x[0-9a-f]+)", ours)
        assert a and b and int(a[1], 16) == int(b[1], 16), name


def test_handoff_glue():
    handoff = _code("mtp_handoff.c")
    # 1: the guest's wish is read again, not taken from the word
    rests = _body(handoff, "static bool mtp_rests(void)")
    assert "&mtp.ap_word" in rests and "&mtp.ap_want" in rests
    save = _body(handoff, "bool hv_windows_mtp_soc_save(void)")
    assert "mtp_rests()" in save and "&mtp.busy" in save and "mtp.board->dart_sid" in save
    woke = _body(handoff, "bool hv_windows_mtp_soc_woke(void)")
    # 5: both look at the faults since they began, with the guard on and given back
    for fn, call in ((save, "hv_s2r_mtp_dart_save("), (woke, "hv_s2r_mtp_dart_woke(")):
        assert fn.index("exc_guard = GUARD_MARK | GUARD_SILENT") < fn.index(
            "mtp.kept_exc = exc_count") < fn.index(call) < fn.index("exc_guard = saved")
    # 6: given up without the failure that aborts the guest
    assert "&mtp.ready, false" in woke and "mtp.failed" not in woke
    # 11: before the MTP is looked at, so whatever that says
    assert woke.index("&mtp.next_poll, 0") < woke.index("hv_s2r_mtp_dart_woke(")


def test_handoff_glue_reads_what_it_says():
    """3, 5, 9, 10: the functions behind the io, and what the save hands back."""
    code = _code("mtp_handoff.c")
    assert "return exc_count != mtp.kept_exc;" in _body(code, "static bool mtp_kept_faulted(")
    assert "return asc_can_recv(mtp.asc);" in _body(code, "static bool mtp_kept_message(")
    assert "return asc_cpu_running(mtp.asc);" in _body(code, "static bool mtp_kept_running(")
    save = _body(code, "bool hv_windows_mtp_soc_save(void)")
    assert save.rstrip().rstrip("}").rstrip().endswith("return r == HV_S2R_MTP_SAVE_OK;")
    none = save[save.index("!mtp.rtkit"):save.index("return true;")]
    assert "mtp.kept.taken = false;" in none


def test_query_lets_an_idle_mtp_pass():
    """1: the query's EL2_USER goes only for an MTP at rest; one aura does not run never held."""
    holds = _body(_code("mtp_handoff.c"), "bool hv_windows_mtp_holds_soc(void)")
    assert "hv_windows_mtp_active() && !mtp_rests()" in holds
    query = _code("hv_soc_sleep.c")
    assert "s.el2_user = hv_windows_mtp_holds_soc() || hv_fb_shadow_running();" in query
