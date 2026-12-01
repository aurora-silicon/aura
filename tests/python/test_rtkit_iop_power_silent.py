# SPDX-License-Identifier: MIT
"""An IOP power wait that gave up counts as silence only on a timeout with nothing read during it,
and only when nothing at all is queued in the short grace after it, which looks at the mailbox
without reading it."""
from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


def function(source, signature):
    start = source.index(signature)
    return source[start:source.index("\n}", source.index("{", start)) + 2] + "\n"


# name: (script of mailbox events, one per rtkit_recv() call, expected "wait=<0|1> silent=<0|1>")
# Events: "-" nothing queued, "ack0" an IOP power report of state 0, "on" a report of ON,
# "sys" a system message rtkit_recv() handles itself, "app" an app message, "err" a receive error,
# "crash" a crash. The wait times out after 4 recv calls, the grace after 3 more looks.
CASES = {
    "silent": ("- - - - - - - - -", "wait=0 timed_out=1 silent=1 left=0"),
    "power-on": ("- on", "wait=1 timed_out=0 silent=0 left=0"),
    # A report read by the call that reaches the deadline counts.
    "power-on-at-deadline": ("- - - on", "wait=1 timed_out=0 silent=0 left=0"),
    "report-of-0-in-wait": ("- ack0 - - - - - - -", "wait=0 timed_out=1 silent=0 left=0"),
    "system-message-at-end-of-wait": ("- - - sys - - - -", "wait=0 timed_out=1 silent=0 left=0"),
    "app-message-in-wait": ("- app - - - - - -", "wait=0 timed_out=1 silent=0 left=0"),
    "recv-error-in-wait": ("- err - - - - - -", "wait=0 timed_out=0 silent=0 left=0"),
    "crash-in-wait": ("- crash - - - - - -", "wait=0 timed_out=0 silent=0 left=0"),
    # A message seen in the grace stays queued: it is neither handled nor discarded.
    "ack-in-grace": ("- - - - ack0 - - -", "wait=0 timed_out=1 silent=0 left=1"),
    "on-late-in-grace": ("- - - - - - on -", "wait=0 timed_out=1 silent=0 left=1"),
    "system-message-in-grace": ("- - - - - sys - -", "wait=0 timed_out=1 silent=0 left=1"),
    "app-message-in-grace": ("- - - - app - - -", "wait=0 timed_out=1 silent=0 left=1"),
}


@pytest.mark.parametrize("case", sorted(CASES))
def test_iop_power_silent(tmp_path, case):
    script, expected = CASES[case]
    rtkit = (ROOT / "src/rtkit.c").read_text()
    body = (rtkit[rtkit.index("#define RTKIT_WAIT_REPORT_FIRST_US"):rtkit.index("static bool rtkit_wait_for_power(")] +
            function(rtkit, "static bool rtkit_wait_for_power(") +
            function(rtkit, "static bool rtkit_iop_wait_was_silent(") +
            rtkit[rtkit.index("#define RTKIT_SILENT_GRACE_US"):rtkit.index("bool rtkit_silent_after_power_wait(")] +
            function(rtkit, "bool rtkit_silent_after_power_wait("))
    events = ", ".join(f'"{e}"' for e in script.split())
    harness = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define USEC_PER_SEC 1000000U
static void rtkit_discard(const char *fmt, ...) { (void)fmt; }
#define rtkit_printf(...) rtkit_discard(__VA_ARGS__)
enum rtkit_power_state { RTKIT_POWER_OFF = 0x00, RTKIT_POWER_ON = 0x20 };
struct rtkit_message { u8 ep; u64 msg; };
struct asc_message { u64 msg0, msg1; };
typedef struct {
    enum rtkit_power_state iop_power;
    bool iop_power_reported, crashed, iop_wait_silent;
    u32 rx_count;
    u32 epmap[8];
    struct asc_message last_rx;
} rtkit_dev_t;
static const char *events[] = {@EVENTS@};
static unsigned next_event, now;
/* The wait's 6 s are 4 recv calls; the grace's 0.5 s are 3 more. */
static u64 timeout_calculate(u32 usec) { return now + (usec >= 1000000 ? 4 : 3); }
static bool timeout_expired(u64 t) { return now >= t; }
#define NEVENTS (sizeof(events) / sizeof(events[0]))
/* Looks without reading: time passes over an empty slot only. */
static bool rtkit_can_recv(rtkit_dev_t *rtk)
{
    now++;
    if (rtk->crashed)
        return false;
    if (next_event < NEVENTS && strcmp(events[next_event], "-"))
        return true;
    next_event++;
    return false;
}
static int rtkit_recv(rtkit_dev_t *rtk, struct rtkit_message *msg)
{
    now++;
    if (rtk->crashed)
        return -1;
    const char *e = next_event < sizeof(events) / sizeof(events[0]) ? events[next_event++] : "-";
    if (!strcmp(e, "-"))
        return 0;
    rtk->rx_count++;
    if (!strcmp(e, "ack0") || !strcmp(e, "on")) {
        rtk->iop_power = !strcmp(e, "on") ? RTKIT_POWER_ON : RTKIT_POWER_OFF;
        rtk->iop_power_reported = true;
        return 0;
    }
    if (!strcmp(e, "sys"))
        return 0;
    if (!strcmp(e, "app")) {
        msg->ep = 0x20;
        return 1;
    }
    if (!strcmp(e, "crash"))
        rtk->crashed = true;
    return -1;
}
''' + body + r'''
int main(void)
{
    rtkit_dev_t rtk = {0};
    bool timed_out;
    u32 rx_before = rtk.rx_count;
    bool ok = rtkit_wait_for_power(&rtk, &rtk.iop_power, RTKIT_POWER_ON, 6000000, "IOP", &timed_out);
    if (!ok)
        rtk.iop_wait_silent = rtkit_iop_wait_was_silent(&rtk, timed_out, rx_before);
    bool silent = !ok && rtkit_silent_after_power_wait(&rtk);
    bool left = next_event < NEVENTS && strcmp(events[next_event], "-");
    printf("wait=%d timed_out=%d silent=%d left=%d\n", ok, timed_out, silent, left);
    return 0;
}
'''
    harness = harness.replace("@EVENTS@", events)
    c = tmp_path / "t.c"
    c.write_text(harness)
    exe = tmp_path / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                    "-Wno-unused-function", "-o", str(exe), str(c)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert out.splitlines()[-1] == expected
