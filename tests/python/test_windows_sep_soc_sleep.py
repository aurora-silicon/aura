# SPDX-License-Identifier: MIT
"""The SEP across a sleep of the SoC on the T8142 (src/hv/windows/hv_sep_j804.c, hv_s2r_sep.c).

The Touch ID driver's FIFO is emulated over an ASC mailbox there: messages aura kept from a sleep of
the SoC come first, and a SEP that was lost there is never touched again.  The machine around it is
the J813 case of the ADT-driven host test (test_windows_t8152_sep.py), with a model of the SEP's
power word and mailbox added.
"""

import shutil

import pytest

from test_windows_t8152_sep import UNIVERSAL_HARNESS, _compile_and_run

READ32 = "u32 read32(u64 addr) { u32 *r = find_reg(addr, false); return r ? *r : 0; }\n"
WRITE32 = "void write32(u64 addr, u32 val)\n{\n"
UDELAY = "void udelay(u32 us) { (void)us; }\n"
MAIN = "int main(void)\n"

MODEL = r"""
/* ---- T8142: dart-sep, the SEP's power word and its ASC mailbox ---- */
#define SEP_DART 0x308B80000UL
#define SEP_MBOX 0x30A608000UL
#define SEP_PS   0x380700C00UL
#define SEP_DIS  BIT(10)

static unsigned now_us, gate_us, sep_touches;
static bool t8142_silent;
static u64 t8142_rx[8][2], t8142_tx[8][2];
static unsigned t8142_rx_n, t8142_rx_at, t8142_tx_n;

static void t8142_post(u64 lo, u64 hi)
{
    t8142_rx[t8142_rx_n][0] = lo;
    t8142_rx[t8142_rx_n++][1] = hi;
}

static bool t8142_gated(void) { return *find_reg(SEP_PS, true) & SEP_DIS; }

void udelay(u32 us)
{
    now_us += us;
    if (gate_us && now_us >= gate_us) {
        *find_reg(SEP_PS, true) |= SEP_DIS;
        gate_us = 0;
    }
}

static u32 t8142_read(u64 pa)
{
    if ((pa & ~0x3fffULL) == SEP_MBOX || (pa & ~0x3fffULL) == SEP_DART) {
        assert(!t8142_gated()); /* it would hang */
        sep_touches++;
    }
    bool empty = t8142_rx_at == t8142_rx_n;
    switch (pa) {
        case SEP_MBOX + 0x110: return BIT(17);
        case SEP_MBOX + 0x114: return *find_reg(pa, true) | (empty ? BIT(17) : 0);
        case SEP_MBOX + 0x830: case SEP_MBOX + 0x834:
            assert(!empty);
            return (u32)(t8142_rx[t8142_rx_at][0] >> (pa & 4 ? 32 : 0));
        case SEP_MBOX + 0x838: return (u32)t8142_rx[t8142_rx_at][1];
        case SEP_MBOX + 0x83c: return (u32)(t8142_rx[t8142_rx_at++][1] >> 32);
        case SEP_DART + 0x80: return 0;
    }
    u32 *r = find_reg(pa, false);
    return r ? *r : 0;
}

static bool t8142_write(u64 pa, u32 val)
{
    if ((pa & ~0x3fffULL) == SEP_MBOX || (pa & ~0x3fffULL) == SEP_DART) {
        assert(!t8142_gated());
        sep_touches++;
    }
    if (pa == SEP_DART + 0xc00) {
        *find_reg(pa, true) |= val;
        return true;
    }
    if (pa == SEP_MBOX + 0x114) {
        *find_reg(pa, true) = val & BIT(0); /* the rest is the block's */
        return true;
    }
    if (pa >= SEP_MBOX + 0x800 && pa < SEP_MBOX + 0x810) {
        u64 *w = &t8142_tx[t8142_tx_n][(pa >> 3) & 1];
        *w = pa & 4 ? *w | ((u64)val << 32) : val;
        if ((pa & 15) == 12 && t8142_tx[t8142_tx_n++][0] == 0x020c0800 && !t8142_silent) {
            t8142_post(0x5555000012ULL, 7); /* the guest's, before the answer */
            t8142_post(0x00010800ULL, 0);
            gate_us = now_us + 500;
        } else if ((pa & 15) == 12 && t8142_tx[t8142_tx_n - 1][0] == 0xffffffffa4829303ULL) {
            t8142_post(0x000d0000ULL, 0);
            t8142_post(0x6666000012ULL, 8); /* the guest's, while it wakes */
            t8142_post(0x00100000ULL, 0);
        }
        return true;
    }
    return false;
}
"""

SLEEP = r"""
static int t8142_sleep(void)
{
    u64 val[2] = {0, 0};
    bool lost = true;

    chip_id = T8142;
    /* no handoff yet: the SEP is not looked at */
    assert(!hv_sep_soc_save() && !sep_touches);
    test_j813_t8142();
    hv_sep_j804_host_reset();
    hooks_n = unmaps_n = dart_maps_n = 0;
    *find_reg(SEP_DART + 0x1000, true) = *find_reg(SEP_DART + 0x1400, true) = 0;
    mock_add_gate(0, 201, "SEP", false, SEP_PS, 0);

    *find_reg(SEP_MBOX + 0x114, true) = 1;
    *find_reg(SEP_PS, true) = 0x1000230f;
    *find_reg(SEP_DART + 0xc00, true) = 6;
    for (unsigned sid = 1; sid < 3; sid++) {
        *find_reg(SEP_DART + 0x1000 + 4 * sid, true) = 1;
        *find_reg(SEP_DART + 0x1400 + 4 * sid, true) = 0x00123001 + sid * 0x100;
    }
    assert(hv_sep_j804_prepare() == 0 && hv_sep_j804_ready());
    hv_hook_t *mbox = NULL;
    for (unsigned i = 0; i < hooks_n; i++)
        if (hooks[i].base == HV_MESA_MBOX_ALIAS_BASE)
            mbox = hooks[i].fn;
    assert(mbox);
    const u64 A = HV_MESA_MBOX_ALIAS_BASE;
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x100);

    /* before guest 0xFE SHMEM attach (e.g. post-S4 before re-attach): refuse cleanly */
    assert(!hv_sep_soc_save() && t8142_tx_n == 0);
    val[0] = 0xFEULL;
    val[1] = 0;
    assert(mbox(NULL, A + 0x10, val, true, 4));
    t8142_tx_n = 0;

    /* a message for the guest: no sleep, and it stays the guest's */
    t8142_post(0x1111000034ULL, 5);
    assert(!hv_sep_soc_save() && t8142_rx_at == 0 && t8142_tx_n == 0);
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x101);
    assert(mbox(NULL, A + 0x00, val, false, 4) && val[0] == 0x1111000034ULL && val[1] == 5);

    /* a whole sleep: the request, the domain, the wake message */
    assert(hv_sep_soc_save() && hv_sep_soc_stop(&lost) && !lost);
    assert(t8142_gated() && t8142_tx_n == 1 && t8142_tx[0][0] == 0x020c0800 && t8142_tx[0][1] == 0);
    assert(*find_reg(SEP_MBOX + 0x114, true) == 0);
    *find_reg(SEP_DART + 0x1400, true) = 0; /* the sleep took aura's table */
    assert(hv_sep_soc_woke() && !t8142_gated() && t8142_tx_n == 2);
    assert(t8142_tx[1][0] == 0xffffffffa4829303ULL && t8142_tx[1][1] == 0);
    assert(*find_reg(SEP_MBOX + 0x114, true) == 1);
    assert(*find_reg(SEP_DART + 0x1400, true) == 0x55550001);
    assert(*find_reg(SEP_PS, true) == 0x1000230f);

    /* what came in meanwhile is the guest's, oldest first, before what the mailbox has */
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x101);
    t8142_post(0x7777000012ULL, 9);
    const u64 want[3][2] = {{0x5555000012ULL, 7}, {0x6666000012ULL, 8}, {0x7777000012ULL, 9}};
    for (unsigned i = 0; i < 3; i++) {
        assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x101);
        assert(mbox(NULL, A + 0x00, val, false, 3) && val[0] == want[i][0]);
        assert(mbox(NULL, A + 0x08, val, false, 3) && val[0] == want[i][1]);
    }
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x100);

    /* no answer: lost, and nothing the guest does touches it again */
    t8142_silent = true;
    assert(hv_sep_soc_save() && !hv_sep_soc_stop(&lost) && lost);
    sep_touches = 0;
    unsigned sent = t8142_tx_n;
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0);
    val[0] = val[1] = 9;
    assert(mbox(NULL, A + 0x00, val, false, 4) && val[0] == 0 && val[1] == 0);
    val[0] = 1; val[1] = 2;
    assert(mbox(NULL, A + 0x10, val, true, 4) && t8142_tx_n == sent);
    assert(!hv_sep_soc_save() && hv_sep_soc_woke() && !sep_touches);
    puts("SEP T8142 HOST TEST OK");
    return 0;
}

int main(void) { return t8142_sleep(); }
"""


def swap(text, old, new):
    assert text.count(old) == 1, old
    return text.replace(old, new)


def test_sep_soc_sleep(tmp_path):
    if not shutil.which("clang"):
        pytest.skip("no clang")
    src = swap(UNIVERSAL_HARNESS, UDELAY, "")
    src = swap(src, READ32, MODEL + "u32 read32(u64 addr) { return t8142_read(addr); }\n")
    src = swap(src, WRITE32, WRITE32 + "    if (chip_id == T8142 && t8142_write(addr, val))\n"
                                       "        return;\n")
    src = swap(src, MAIN, "int universal_main(void);\nint universal_main(void)\n")
    _compile_and_run(tmp_path, src + SLEEP, "sep-soc-sleep", "SEP T8142 HOST TEST OK")
