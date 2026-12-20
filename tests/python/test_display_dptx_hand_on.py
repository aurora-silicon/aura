# SPDX-License-Identifier: MIT
"""display_shutdown() hands a DCP with a connected AFKv2 dptx-port on running.

Once such a port has been connected, its DCP acknowledges no power request (M2 Mac mini, 27.2
firmware), so display_shutdown() stops its endpoints and leaves it running instead of sleeping it.
Every other DCP keeps the sleep/quiesce it had. display_shutdown() and display_dptx_hands_on() are
taken from src/display.c; the DCP calls are stubs that record what was asked.
"""
from pathlib import Path
import os
import subprocess

SOURCE = Path(os.environ.get("DART_DISPLAY_SOURCE", Path(__file__).resolve().parents[2]))


def function(text, signature):
    start = text.index(signature)
    depth = 0
    for i in range(text.index("{", start), len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if not depth:
                return text[start:i + 1] + "\n"
    raise AssertionError("unterminated " + signature)


HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#define T8112 0x8112
#define T8132 0x8132
#define T8140 0x8140
#define T8152 0x8152
typedef enum { DCP_QUIESCED, DCP_SLEEP_IF_EXTERNAL, DCP_SLEEP, DCP_HANDOFF } dcp_shutdown_mode;
typedef struct { bool afkv2; } dcp_dptx_if_t;
typedef struct { dcp_dptx_if_t *dptx_ep; bool endpoint_fails; } dcp_dev_t;
typedef struct { bool afkv2; } dcp_iboot_if_t;
static unsigned chip_id = T8112;
static bool has_dcp = true, display_is_external = true, display_is_dptx, display_external_lit;
static dcp_dev_t *dcp;
static dcp_iboot_if_t *iboot;
static bool running, handed_on;
static char calls[256];
static void call(const char *what) { strcat(calls, what); strcat(calls, " "); }
static bool display_hands_on_live(void) { return chip_id == T8140 || chip_id == T8132 || chip_id == T8152; }
static int display_handoff_one_t8152(const char *what) { (void)what; call("t8152-one"); return 0; }
static int display_handoff_t8152(void) { call("t8152"); return 0; }
static bool dcp_dptx_is_afkv2(const dcp_dptx_if_t *ep) { return ep && ep->afkv2; }
static bool dcp_ib_is_afkv2(const dcp_iboot_if_t *ib) { return ib && ib->afkv2; }
static int dcp_ib_shutdown(dcp_iboot_if_t *ib) { (void)ib; call("ib"); return 0; }
static int dcp_shutdown(dcp_dev_t *d, bool sleep) { (void)d; call(sleep ? "sleep" : "quiesce"); return 0; }
static int dcp_hand_on(dcp_dev_t *d)
{
    call("hand-on");
    running = true;
    handed_on = !d->endpoint_fails;
    return d->endpoint_fails ? -1 : 0;
}
static bool dcp_handed_on_live(void) { return handed_on; }
static bool dcp_left_running(void) { return running; }
int display_shutdown(dcp_shutdown_mode mode);
"""

MAIN = r"""
static void reset(dcp_dev_t *d, dcp_iboot_if_t *ib, bool dptx, bool external, bool lit)
{
    dcp = d;
    iboot = ib;
    display_is_dptx = dptx;
    display_is_external = external;
    display_external_lit = lit;
    running = handed_on = false;
    calls[0] = 0;
}
int main(void)
{
    dcp_dptx_if_t v2 = {true}, v1 = {false};
    dcp_dev_t d2 = {&v2, false}, d1 = {&v1, false}, direct = {NULL, false}, stuck = {&v2, true};
    dcp_iboot_if_t ib_v1 = {false}, ib_v2 = {true};

    /* AFKv2 dptx-port: iBoot interface stopped, then handed on running; no sleep. */
    reset(&d2, &ib_v2, true, true, true);
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == 0);
    assert(!strcmp(calls, "ib hand-on ") && !iboot && !display_external_lit);
    /* The Linux boundary asks again: nothing more to do, and still no failure. */
    calls[0] = 0;
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == 0 && !calls[0]);

    /* Direct external HDMI on AFKv2 (J274 27.2) after power-on: handed on running. */
    reset(&direct, &ib_v2, false, true, true);
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == 0);
    assert(!strcmp(calls, "ib hand-on ") && !iboot && !display_external_lit);

    /* Direct external HDMI on AFKv2 headless (no display lit): still sleeps cleanly. */
    reset(&direct, &ib_v2, false, true, false);
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == 0 && !strcmp(calls, "ib sleep "));

    /* Direct external HDMI on AFKv1 (J274 13.5): keeps the sleep. */
    reset(&direct, &ib_v1, false, true, true);
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == 0 && !strcmp(calls, "ib sleep "));

    /* The pre-AFKv2 dptx-port format (13.5 firmware) keeps the sleep. */
    reset(&d1, &ib_v1, true, true, true);
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == 0 && !strcmp(calls, "ib sleep "));

    /* An internal panel without a dptx-port keeps the quiesce, even on AFKv2. */
    reset(&direct, &ib_v2, false, false, false);
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == 0 && !strcmp(calls, "ib quiesce "));

    /* A modeset after main's initial shutdown still hands off before kboot measures the heap. */
    reset(&d2, &ib_v2, true, true, true);
    assert(!handed_on);
    assert(display_prepare_live_handoff() == 0);
    assert(handed_on && !iboot && !strcmp(calls, "ib hand-on "));
    reset(&direct, &ib_v2, false, true, true);
    assert(!handed_on);
    assert(display_prepare_live_handoff() == 0);
    assert(handed_on && !iboot && !strcmp(calls, "ib hand-on "));
    reset(&d1, &ib_v1, true, true, true);
    assert(display_prepare_live_handoff() == 0 && !handed_on && !calls[0]);

    /* An endpoint that does not stop fails the hand-on, then and at the next boundary. */
    reset(&stuck, &ib_v2, true, true, true);
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == -1 && !strcmp(calls, "ib hand-on "));
    assert(display_shutdown(DCP_SLEEP_IF_EXTERNAL) == -1);

    /* T8152 DCP_QUIESCED (failed bring-up cleanup) stops the current DCP's endpoints. */
    reset(&d2, &ib_v2, true, true, true);
    chip_id = T8152;
    assert(display_shutdown(DCP_QUIESCED) == 0 && !strcmp(calls, "t8152-one "));
    puts("ok");
    return 0;
}
"""


def test_afkv2_dptx_dcp_is_handed_on_running(tmp_path):
    disp = (SOURCE / "src/display.c").read_text()
    source = HARNESS + "".join(function(disp, signature) for signature in (
        "static bool display_dcp_hands_on(",
        "int display_prepare_live_handoff(void)",
        "int display_shutdown(dcp_shutdown_mode mode)\n",
    )) + MAIN
    exe = tmp_path / "hand-on"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-Wno-switch",
                    "-x", "c", "-", "-o", str(exe)], input=source, text=True, check=True)
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout
    assert out.count("handing the DCP on running") == 5
    assert out.endswith("ok\n")
