# SPDX-License-Identifier: MIT
"""dt_set_s2r_mailbox() withholds aurora,s2r-mailbox on raw boots of execute-window chips."""

import subprocess
import sys

from test_locked_dart_tables import function
from test_smp_timeouts import REPO, compile_and_run


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
typedef uint64_t u64;

enum ctxr_range { CTXR_RANGE_D = 3 };

static u32 chip_id;
static bool at_el2 = true;
static bool resets_return = true;
static bool ctxr_d_armed;
static bool has_window;
static bool pcie_reinit;
static bool wdt_guard = true;
static void *dt;

static bool mailbox_set;
static u64 mailbox_val;
static char unavailable[128];

static bool in_el2(void) { return at_el2; }
static bool smp_resets_return_here(void) { return resets_return; }
static const char *smp_s2r_why(void) { return "RVBAR does not return here"; }
static bool ctxr_range(enum ctxr_range range, u64 *start, u64 *end)
{
    (void)range;
    if (!ctxr_d_armed)
        return false;
    *start = 0x100000000ULL;
    *end = 0x100100000ULL;
    return true;
}
static bool ctxr_exec_window(u64 *base, u64 *size)
{
    if (!has_window)
        return false;
    if (base)
        *base = 0x101000000ULL;
    if (size)
        *size = 0x8000000ULL;
    return true;
}
static bool pcie_sleep_reinit_possible(void) { return pcie_reinit; }
static bool wdt_s2r_guard_supported(void) { return wdt_guard; }
static u64 smp_s2r_publish(void) { return 0x100020000ULL; }

static int fdt_setprop_string(void *fdt, int node, const char *name, const char *val)
{
    (void)fdt;
    (void)node;
    assert(strcmp(name, "aurora,s2r-unavailable") == 0);
    snprintf(unavailable, sizeof(unavailable), "%%s", val);
    return 0;
}

static int fdt_setprop_u64(void *fdt, int node, const char *name, u64 val)
{
    (void)fdt;
    (void)node;
    assert(strcmp(name, "aurora,s2r-mailbox") == 0);
    mailbox_set = true;
    mailbox_val = val;
    return 0;
}

#define bail(...) do { return -1; } while (0)
#define printf(...) ((void)0)

%(expected)s
%(ctxr_exec_expected)s
%(dt_set_s2r_mailbox)s

#undef printf

static void reset_state(u32 chip, bool armed, bool win)
{
    chip_id = chip;
    at_el2 = true;
    resets_return = true;
    ctxr_d_armed = armed;
    has_window = win;
    pcie_reinit = false;
    wdt_guard = true;
    mailbox_set = false;
    mailbox_val = 0;
    unavailable[0] = '\0';
}

int main(void)
{
    /* M1-M3 chips (not in data/execute-window.json): unconfined boot still publishes mailbox. */
    const u32 m1_to_m3[] = { 0x8103, 0x8112, 0x8122, 0x6000, 0x6020, 0x6030, 0x6031, 0x6034 };
    for (size_t i = 0; i < sizeof(m1_to_m3) / sizeof(m1_to_m3[0]); i++) {
        reset_state(m1_to_m3[i], false, false);
        assert(dt_set_s2r_mailbox(0) == 0);
        assert(mailbox_set && mailbox_val == 0x100020000ULL);
        assert(unavailable[0] == '\0');
    }

    /* Execute-window chips behind padded Mach-O Stage 1 (active window): publishes mailbox. */
    const u32 exec_window_chips[] = { 0x8132, 0x8140, 0x8142, 0x8152, 0x6040, 0x6041, 0x6050 };
    for (size_t i = 0; i < sizeof(exec_window_chips) / sizeof(exec_window_chips[0]); i++) {
        reset_state(exec_window_chips[i], true, true);
        assert(dt_set_s2r_mailbox(0) == 0);
        assert(mailbox_set && mailbox_val == 0x100020000ULL);
        assert(unavailable[0] == '\0');
    }

    /* Execute-window chip on raw Stage 1 (CTXR_D unarmed, no window): withholds mailbox. */
    for (size_t i = 0; i < sizeof(exec_window_chips) / sizeof(exec_window_chips[0]); i++) {
        reset_state(exec_window_chips[i], false, false);
        assert(dt_set_s2r_mailbox(0) == 0);
        assert(!mailbox_set);
        assert(strcmp(unavailable,
                      "raw boot of an execute-window chip: S2R requires Mach-O Stage 1") == 0);
    }

    /* Confined CTXR_D armed without usable window keeps its existing reason. */
    reset_state(0x8140, true, false);
    assert(dt_set_s2r_mailbox(0) == 0);
    assert(!mailbox_set);
    assert(strcmp(unavailable, "CTXR_D armed, OS outside its window") == 0);

    puts("s2r mailbox raw execute-window gate OK");
    return 0;
}
'''


def test_s2r_mailbox_withheld_on_raw_execute_window_chips(tmp_path):
    expected = subprocess.run(
        [sys.executable, str(REPO / "tools/execute_window.py"), "c-header"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    ctxr_src = (REPO / "src/ctxr_exec.c").read_text()
    kboot_src = (REPO / "src/kboot.c").read_text()
    source = HARNESS % {
        "expected": expected,
        "ctxr_exec_expected": function(ctxr_src, "ctxr_exec_expected"),
        "dt_set_s2r_mailbox": function(kboot_src, "dt_set_s2r_mailbox"),
    }
    compile_and_run(tmp_path, "s2r-mailbox-gate", source)
