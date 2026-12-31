# SPDX-License-Identifier: GPL-2.0-only
"""A post-M4 ANS started from off: stale messages in the receive mailbox are dropped before the run
bit, a start that fails is made again from a reset ANS (warm, then cold, then after a power cycle),
and a failed start says which step failed."""

from pathlib import Path
import os
import subprocess

import pytest

from host_compiler import host_cc

CASES = {
    # name: (stale messages, power on fails, SART fails, warm starts with no HELLO, failed
    #        BOOT_STATUS polls, cold starts with no HELLO, reset fails, buffers granted, warm starts
    #        failing after HELLO, cold starts failing after HELLO, expected)
    "clean": (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ok drained=0 boots=1 resets=0 cycles=0"),
    "stale-at-start": (3, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ok drained=3 boots=1 resets=0 cycles=0"),
    "power-on-fails": (0, 1, 0, 0, 0, 0, 0, 0, 0, 0, "fail drained=0 boots=0 resets=0 cycles=0 why=power"),
    "sart-fails": (0, 0, 1, 0, 0, 0, 0, 0, 0, 0, "fail drained=0 boots=0 resets=0 cycles=0 why=sart"),
    "warm-after-reset": (0, 0, 0, 1, 0, 0, 0, 0, 0, 0, "ok drained=0 boots=2 resets=1 cycles=0"),
    "boot-status-fails": (0, 0, 0, 0, 1, 0, 0, 0, 0, 0, "fail drained=0 boots=1 resets=0 cycles=0 why=boot_status"),
    "late-power-report": (0, 0, 0, 0, 0, 0, 0, 0, 1, 0, "fail drained=0 boots=1 resets=0 cycles=0 why=power_report"),
    "warm-after-reset-answers": (0, 0, 0, 1, 0, 0, 0, 0, 1, 0, "fail drained=0 boots=2 resets=1 cycles=0 why=power_report"),
    "cold-answers": (0, 0, 0, 99, 0, 0, 0, 0, 0, 1, "fail drained=0 boots=3 resets=2 cycles=0 why=cold_power_report"),
    "cold-after-reset": (0, 0, 0, 99, 0, 0, 0, 0, 0, 0, "ok drained=0 boots=3 resets=2 cycles=0"),
    "after-power-cycle": (0, 0, 0, 99, 0, 1, 0, 0, 0, 0, "ok drained=0 boots=5 resets=4 cycles=1"),
    "never": (0, 0, 0, 99, 0, 99, 0, 0, 0, 0, "fail drained=0 boots=5 resets=4 cycles=1 why=cold"),
    "reset-fails": (0, 0, 0, 1, 0, 0, 1, 0, 0, 0, "fail drained=0 boots=1 resets=1 cycles=0 why=reset"),
    "buffers-granted": (0, 0, 0, 1, 0, 0, 0, 1, 0, 0, "fail drained=0 boots=1 resets=0 cycles=0 why=buffers"),
    # HELLO, then no IOP power report of any kind: made again like a start with no HELLO.
    "no-power-report": (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ok drained=0 boots=2 resets=1 cycles=0"),
    "no-power-report-then-cold": (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ok drained=0 boots=3 resets=2 cycles=0"),
    "no-power-report-cold-too": (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "ok drained=0 boots=5 resets=4 cycles=1"),
    "no-power-report-never": (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "fail drained=0 boots=5 resets=4 cycles=1 why=cold_no_report"),
    "no-power-report-buffers": (0, 0, 0, 0, 0, 0, 0, 1, 0, 0, "fail drained=0 boots=1 resets=0 cycles=0 why=buffers"),
    # A quiet start whose firmware has a message queued by the time of the reset isn't reset; a
    # start with no HELLO is reset as before.
    "no-power-report-late-message": (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "fail drained=0 boots=1 resets=0 cycles=0 why=no_report"),
    "no-hello-late-message": (0, 0, 0, 1, 0, 0, 0, 0, 0, 0, "ok drained=0 boots=2 resets=1 cycles=0"),
}

# Cases with a message queued in the mailbox when the reset is about to stop ANS.
LATE_MESSAGE = {"no-power-report-late-message", "no-hello-late-message"}

# name: (warm starts with HELLO and no power report, cold starts with HELLO and no power report)
NO_REPORT = {
    "no-power-report": (1, 0),
    "no-power-report-then-cold": (99, 0),
    "no-power-report-cold-too": (99, 1),
    "no-power-report-never": (99, 99),
    "no-power-report-buffers": (1, 0),
    "no-power-report-late-message": (1, 0),
}


@pytest.mark.parametrize("case", sorted(CASES))
def test_ans_warm_start(tmp_path, case):
    stale, pwr, sart, hs, bs, cs, rst, own, hh, ch, expected = CASES[case]
    wnr, cnr = NO_REPORT.get(case, (0, 0))
    source = Path(os.environ.get("NVME_SOURCE", Path(__file__).resolve().parents[2] / "src/nvme.c")).read_text()
    start = source.index("/*\n * Discard what an earlier owner left in the receive mailbox")
    body = source[start:source.index("/* A write or flush, timed:")]
    harness = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (1U << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define USEC_PER_SEC 1000000
#define NVME_CC 0x14
#define NVME_CSTS 0x1c
#define NVME_CSTS_CFS BIT(1)
#define NVME_BOOT_STATUS 0x1300
#define NVME_BOOT_STATUS_OK 0xde71ce55
typedef int asc_dev_t;
typedef int rtkit_dev_t;
typedef int sart_dev_t;
struct sart_entry { u64 a; };
struct asc_message { u64 msg0; u32 msg1; };
static asc_dev_t asc;
static rtkit_dev_t rtkit;
static sart_dev_t sart;
static asc_dev_t *nvme_asc = &asc;
static rtkit_dev_t *nvme_rtkit = &rtkit;
static sart_dev_t *nvme_sart = &sart;
static struct sart_entry nvme_sart_saved[16];
static int nvme_sart_saved_cnt = 9;
static u64 nvme_base, nvme_boot_ticks;
static u8 nvme_die;
static void *adt;
static int stale = @STALE@, drained, boots, resets, cycles;
static int warm_fails = @HS@, poll_fails = @BS@, cold_fails = @CS@, warm_late = @HH@, cold_late = @CH@;
static int warm_no_report = @WNR@, cold_no_report = @CNR@;
static bool no_hello, no_report, late_message = @LATE@;
static const char *why = "";
static u64 get_ticks(void) { return 1; }
static u32 read32(u64 a) { return 0; }
static int adt_path_offset(void *a, const char *p) { return 1; }
static bool adt_is_compatible(void *a, int n, const char *c) { return false; }
static const void *payload_fdt(void) { return NULL; }
static int fdt_node_offset_by_compatible(const void *f, int s, const char *c) { return -1; }
static bool asc_cpu_running(asc_dev_t *a) { return false; }
static u32 asc_cpu_status(asc_dev_t *a) { return 0x6a; }
static void asc_i2a_enable(asc_dev_t *a, bool on) {}
static bool asc_recv(asc_dev_t *a, struct asc_message *m)
{
    if (!stale)
        return false;
    stale--; drained++; m->msg0 = 0x0070000000000020ull; m->msg1 = 0;
    return true;
}
static int pcie_ans_power_on(void) { if (@PWR@) why = "power"; return @PWR@; }
static bool sart_set_entries(sart_dev_t *s, const struct sart_entry *e, int n)
{ if (@SART@) why = "sart"; return !@SART@; }
static int pcie_ans_power_off(void) { cycles++; return 0; }
static bool rtkit_boot_warm(rtkit_dev_t *r, u32 mask)
{
    boots++;
    /* A queued message is read in place of HELLO. */
    no_hello = !stale && warm_fails;
    no_report = false;
    if (stale || warm_fails) { warm_fails -= !stale; why = "handshake"; return false; }
    if (warm_no_report) { warm_no_report--; no_report = true; why = "no_report"; return false; }
    if (warm_late) { warm_late--; why = "power_report"; return false; }
    return true;
}
static bool rtkit_boot_timed(rtkit_dev_t *r, u32 timeout)
{
    boots++;
    no_hello = cold_fails;
    no_report = false;
    if (!timeout) { why = "untimed"; return false; }
    if (cold_fails) { cold_fails--; why = "cold"; return false; }
    if (cold_no_report) { cold_no_report--; no_report = true; why = "cold_no_report"; return false; }
    if (cold_late) { cold_late--; why = "cold_power_report"; return false; }
    return true;
}
static bool rtkit_no_hello(const rtkit_dev_t *r) { return no_hello; }
static bool rtkit_silent_after_power_wait(rtkit_dev_t *r) { return no_report; }
/* No warm start crashes here (the crash case is test_rtkit_boot_firmware.py's). */
static bool rtkit_crashed_in_warm_start(const rtkit_dev_t *r) { return false; }
static bool rtkit_can_recv(rtkit_dev_t *r) { return late_message; }
static bool rtkit_has_owned_buffers(const rtkit_dev_t *r) { if (@OWN@) why = "buffers"; return @OWN@; }
/* Order of the stop: the CPU first, then the drain (rtkit_stop()). */
static bool cpu_stopped, drained_before_stop;
static void asc_cpu_stop(asc_dev_t *a) { cpu_stopped = true; }
static void rtkit_stop(rtkit_dev_t *r) { drained_before_stop |= !cpu_stopped; }
static void rtkit_free(rtkit_dev_t *r) {}
/* A fresh RTKit instance is a fresh start: the stop order is checked again for it. */
static rtkit_dev_t *rtkit_init(const char *n, asc_dev_t *a, void *m, void *h, sart_dev_t *s, bool f)
{ cpu_stopped = false; return &rtkit; }
static int pmgr_reset_held(int die, const char *name)
{ if (!strcmp(name, "ANS2")) return -1; resets++; if (@RST@) why = "reset"; return @RST@; }
static int poll32(u64 a, u32 m, u32 v, unsigned t)
{
    if (!poll_fails)
        return 0;
    poll_fails--; why = "boot_status";
    return -1;
}
''' + body + r'''
int main(void)
{
    bool ok = nvme_ans_power_on();
    printf("%s drained=%d boots=%d resets=%d cycles=%d%s%s%s\n", ok ? "ok" : "fail", drained, boots,
           resets, cycles, ok ? "" : " why=", ok ? "" : why,
           drained_before_stop ? " DRAINED-BEFORE-STOP" : "");
    return 0;
}
'''
    for k, v in (("@STALE@", stale), ("@PWR@", pwr), ("@SART@", sart), ("@HS@", hs), ("@BS@", bs),
                 ("@CS@", cs), ("@RST@", rst), ("@OWN@", own), ("@HH@", hh), ("@CH@", ch),
                 ("@WNR@", wnr), ("@CNR@", cnr), ("@LATE@", int(case in LATE_MESSAGE))):
        harness = harness.replace(k, str(v))
    c = tmp_path / "t.c"
    c.write_text(harness)
    exe = tmp_path / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                    "-Wno-unused-function", "-Wno-unused-variable", "-Wno-format", "-o", str(exe), str(c)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert out.splitlines()[-1] == expected
