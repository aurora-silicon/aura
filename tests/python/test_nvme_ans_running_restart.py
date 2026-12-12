# SPDX-License-Identifier: GPL-2.0-only
"""A post-M4 ANS running from iBoot: its handshake's IOP power report is bounded, and a firmware that
never answers, or answers and then sends nothing, is reset and started cold (then once more after a
power cycle). A firmware that answered and got further, was granted buffers, or sent anything in the
grace after its failed start is left alone, untouched. The test build idles iBoot's session instead
of its handshake and resets it only after an acknowledged idle."""

from pathlib import Path
import os
import subprocess

import pytest

from host_compiler import host_cc

# name: (first handshake: "ok" | "no_hello" | "quiet" | "answered", BOOT_STATUS fails after it,
#        cold starts with no HELLO, cold start answers and fails, buffers granted, message queued
#        before the reset, reset fails, expected)
CASES = {
    "clean": ("ok", 0, 0, 0, 0, 0, 0, "ok boots=1 resets=0 cycles=0 restarted=0 saved=0"),
    "boot-status-fails": ("ok", 1, 0, 0, 0, 0, 0, "fail boots=1 resets=0 cycles=0 restarted=0 saved=0"),
    # iBoot's SART entries are kept for the resets only: never reported as ANS powered off after.
    "no-hello": ("no_hello", 0, 0, 0, 0, 0, 0, "ok boots=2 resets=1 cycles=0 restarted=1 saved=0"),
    "quiet": ("quiet", 0, 0, 0, 0, 0, 0, "ok boots=2 resets=1 cycles=0 restarted=1 saved=0"),
    "after-power-cycle": ("no_hello", 0, 1, 0, 0, 0, 0, "ok boots=3 resets=2 cycles=1 restarted=1 saved=0"),
    "never": ("no_hello", 0, 99, 0, 0, 0, 0, "fail boots=3 resets=2 cycles=1 restarted=1 saved=0"),
    "cold-answers": ("no_hello", 0, 0, 1, 0, 0, 0, "fail boots=2 resets=1 cycles=0 restarted=1 saved=0"),
    "reset-fails": ("no_hello", 0, 0, 0, 0, 0, 1, "fail boots=1 resets=1 cycles=0 restarted=1 saved=0"),
    # Left untouched: a firmware that answered, was granted buffers, or sent anything afterwards.
    "answered": ("answered", 0, 0, 0, 0, 0, 0, "fail boots=1 resets=0 cycles=0 restarted=0 saved=0"),
    "buffers-granted": ("no_hello", 0, 0, 0, 1, 0, 0, "fail boots=1 resets=0 cycles=0 restarted=0 saved=0"),
    "no-hello-late-message": ("no_hello", 0, 0, 0, 0, 1, 0, "fail boots=1 resets=0 cycles=0 restarted=0 saved=0"),
    # A message that comes after the 0.5 s grace (3 looks) but before the stop still stops the reset:
    # at the last look before the reset, or at nvme_ans_reset_for_start()'s own, right before its stop.
    "no-hello-message-before-reset": ("no_hello", 0, 0, 0, 0, 4, 0, "fail boots=1 resets=0 cycles=0 restarted=0 saved=0"),
    "no-hello-message-at-stop": ("no_hello", 0, 0, 0, 0, 5, 0, "fail boots=1 resets=0 cycles=0 restarted=0 saved=0"),
    # Once the CPU is stopped the reset goes on; what it sent is drained only after the stop.
    "no-hello-message-as-stopped": ("no_hello", 0, 0, 0, 0, 6, 0, "ok boots=2 resets=1 cycles=0 restarted=1 saved=0"),
    "quiet-message-before-reset": ("quiet", 0, 0, 0, 0, 1, 0, "fail boots=1 resets=0 cycles=0 restarted=0 saved=0"),
    # The test build: no handshake, iBoot's session idled, reset only after an acknowledged idle.
    "test-build": ("test", 0, 0, 0, 0, 0, 0, "ok boots=1 resets=1 cycles=0 restarted=1 saved=0 idles=1"),
    "test-build-no-idle-ack": ("test_noack", 0, 0, 0, 0, 0, 0, "fail boots=0 resets=0 cycles=0 restarted=0 saved=0 idles=1"),
}


@pytest.mark.parametrize("case", sorted(CASES))
def test_ans_running_restart(tmp_path, case):
    first, bs, cs, ch, own, late, rst, expected = CASES[case]
    test_build = first.startswith("test")
    source = Path(os.environ.get("NVME_SOURCE", Path(__file__).resolve().parents[2] / "src/nvme.c")).read_text()
    start = source.index("/*\n * Discard what an earlier owner left in the receive mailbox")
    body = source[start:source.index("/* A write or flush, timed:")]
    start = source.index("/* Nothing at all arrives in ANS's mailbox")
    body += source[start:source.index("bool nvme_init(void)\n{")]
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
static int nvme_sart_saved_cnt;
static u64 nvme_base, nvme_boot_ticks;
static u8 nvme_die;
static void *adt;
static int boots, resets, cycles, poll_fails = @BS@, cold_fails = @CS@, cold_late = @CH@;
static bool no_hello, no_report;
/* A message is queued from this mailbox look on (1: from the start, 0: never). */
static unsigned late_from = @LATE@, looks;
static u64 get_ticks(void) { return 1; }
static u32 read32(u64 a) { return 0; }
static int adt_path_offset(void *a, const char *p) { return 1; }
static bool adt_is_compatible(void *a, int n, const char *c) { return false; }
static const void *payload_fdt(void) { return NULL; }
static int fdt_node_offset_by_compatible(const void *f, int s, const char *c) { return -1; }
static bool asc_cpu_running(asc_dev_t *a) { return false; }
static u32 asc_cpu_status(asc_dev_t *a) { return 0x6e; }
static void asc_i2a_enable(asc_dev_t *a, bool on) {}
static bool asc_recv(asc_dev_t *a, struct asc_message *m) { return false; }
static int pcie_ans_power_on(void) { return 0; }
static int pcie_ans_power_off(void) { cycles++; return 0; }
static unsigned now, idles;
static u64 timeout_calculate(u32 usec) { return now + 3; }
static bool timeout_expired(u64 t) { return now >= t; }
static bool rtkit_idle(rtkit_dev_t *r) { idles++; return strcmp("@FIRST@", "test_noack"); }
static int sart_get_entries(sart_dev_t *s, struct sart_entry *e, int max) { return 3; }
static bool sart_set_entries(sart_dev_t *s, const struct sart_entry *e, int n) { return n == 3; }
static bool rtkit_boot_bounded(rtkit_dev_t *r, u32 timeout)
{
    boots++;
    const char *first = "@FIRST@";
    no_hello = !strcmp(first, "no_hello");
    no_report = !strcmp(first, "quiet");
    return timeout && !strcmp(first, "ok");
}
static bool rtkit_boot_warm(rtkit_dev_t *r, u32 mask) { boots++; return false; }
static bool rtkit_boot_timed(rtkit_dev_t *r, u32 timeout)
{
    boots++;
    no_hello = cold_fails;
    no_report = false;
    if (!timeout)
        return false;
    if (cold_fails) { cold_fails--; return false; }
    if (cold_late) { cold_late--; return false; }
    return true;
}
static bool rtkit_no_hello(const rtkit_dev_t *r) { return no_hello; }
static bool rtkit_silent_after_power_wait(rtkit_dev_t *r) { return no_report; }
/* No warm start crashes here (the crash case is test_rtkit_boot_firmware.py's). */
static bool rtkit_crashed_in_warm_start(const rtkit_dev_t *r) { return false; }
static bool rtkit_can_recv(rtkit_dev_t *r) { now++; return late_from && ++looks >= late_from; }
static bool rtkit_has_owned_buffers(const rtkit_dev_t *r) { return @OWN@; }
/* Order of the stop: the CPU first, then the drain (rtkit_stop()). */
static bool cpu_stopped, drained_before_stop;
static void asc_cpu_stop(asc_dev_t *a) { cpu_stopped = true; }
static void rtkit_stop(rtkit_dev_t *r) { drained_before_stop |= !cpu_stopped; }
static void rtkit_free(rtkit_dev_t *r) {}
/* A fresh RTKit instance is a fresh start: the stop order is checked again for it. */
static rtkit_dev_t *rtkit_init(const char *n, asc_dev_t *a, void *m, void *h, sart_dev_t *s, bool f)
{ cpu_stopped = false; return &rtkit; }
static int pmgr_reset_held(int die, const char *name)
{ if (!strcmp(name, "ANS2")) return -1; resets++; return @RST@; }
static int poll32(u64 a, u32 m, u32 v, unsigned t)
{
    if (!poll_fails)
        return 0;
    poll_fails--;
    return -1;
}
''' + body + r'''
int main(void)
{
    bool restarted = true;
    bool ok = nvme_ans_boot_running(&restarted);
    printf("%s boots=%d resets=%d cycles=%d restarted=%d saved=%d%s", ok ? "ok" : "fail", boots,
           resets, cycles, restarted, nvme_sart_saved_cnt, @TEST@ || drained_before_stop ? "" : "\n");
    if (drained_before_stop)
        printf(" DRAINED-BEFORE-STOP%s", @TEST@ ? "" : "\n");
    if (@TEST@)
        printf(" idles=%u\n", idles);
    return 0;
}
'''
    for k, v in (("@FIRST@", first), ("@BS@", bs), ("@CS@", cs), ("@CH@", ch), ("@OWN@", own),
                 ("@LATE@", late), ("@RST@", rst), ("@TEST@", int(test_build))):
        harness = harness.replace(k, str(v))
    c = tmp_path / "t.c"
    c.write_text(harness)
    exe = tmp_path / "t"
    subprocess.run([*host_cc(), *(["-DNVME_TEST_RUNNING_FALLBACK"] if test_build else []), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                    "-Wno-unused-function", "-Wno-unused-variable", "-Wno-format", "-o", str(exe), str(c)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert out.splitlines()[-1] == expected
