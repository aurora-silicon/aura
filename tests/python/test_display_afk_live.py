# SPDX-License-Identifier: MIT
"""The live AFK endpoints a display hand-off reports, and dcp.afk-live= between stages.

Builds display.c's display_hands_on_live(), display_live_endpoints(), display_set_afk_live()
and display_afk_var() with their state against a host model of the first and second
display's DCP, each with an AFK context whose started endpoints are a given mask.
"""
from pathlib import Path
import re
import subprocess

SOURCE = Path(__file__).resolve().parents[2]


def block(text, start):
    end, depth = text.index("{", start) + 1, 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


def function(text, signature):
    match = re.search(r"^" + re.escape(signature), text, re.M)
    assert match, signature
    return block(text, match.start()) + "\n"


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define T8140 0x8140
#define T8132 0x8132
#define T8152 0x8152
static u32 chip_id = T8152;
typedef struct { u32 live; } afk_epic_t;
typedef struct { afk_epic_t *afk; } dcp_dev_t;
typedef struct { const char *dcp; } display_config_t;
static u32 afk_epic_live_endpoints(const afk_epic_t *afk) { return afk ? afk->live : 0; }
static dcp_dev_t *dcp;
static const display_config_t *t8152_config;
static struct { dcp_dev_t *dcp; const display_config_t *cfg; } display_other;
'''

MAIN = r'''
int main(void)
{
    static const display_config_t hdmi = {"/arm-io/dcp"}, ext = {"/arm-io/dcpext0"};
    afk_epic_t a = {0x419}, b = {0x418};
    dcp_dev_t d = {&a}, e = {&b};

    /* Nothing started, nothing inherited: nothing to report or pass on. */
    assert(!display_live_endpoints("/arm-io/dcp") && !display_afk_var());

    /* This stage's sessions: the main DCP, and dcpext0 for the second display. */
    dcp = &d;
    t8152_config = &hdmi;
    display_other.dcp = &e;
    display_other.cfg = &ext;
    assert(display_live_endpoints("/arm-io/dcp") == 0x419);
    assert(display_live_endpoints("/arm-io/dcpext0") == 0x418);
    assert(!display_live_endpoints("/arm-io/dcpext1"));
    assert(!strcmp(display_afk_var(), "dcp.afk-live=0419,0418"));
    /* Handed on live here too: the mask decides. */
    chip_id = T8132;
    assert(!strcmp(display_afk_var(), "dcp.afk-live=0419,0418"));
    /* display_shutdown() stops these before the next stage runs: nothing is passed on. */
    chip_id = 0x8103;
    assert(!display_afk_var());
    chip_id = T8152;

    /* A later stage that has not adopted the earlier stage's display reports none of it. */
    dcp = NULL;
    display_other.dcp = NULL;
    display_other.cfg = NULL;
    assert(display_set_afk_live("0418,0000"));
    assert(!display_live_endpoints("/arm-io/dcp") && !display_afk_var());
    /* It adopted the framebuffer and has no session of its own. */
    display_afk_adopted = true;
    assert(display_live_endpoints("/arm-io/dcp") == 0x418);
    assert(!display_live_endpoints("/arm-io/dcpext0"));
    assert(!strcmp(display_afk_var(), "dcp.afk-live=0418,0000"));
    assert(display_set_afk_live("00Ab,FfFf"));
    assert(display_live_endpoints("/arm-io/dcp") == 0xab);
    assert(display_live_endpoints("/arm-io/dcpext0") == 0xffff);

    /* A malformed value is refused and changes nothing. */
    static const char *const bad[] = {"",          "418,0",      "0418",      "0418,",
                                      "0418;0000", "0418,0000 ", "0418,00000", "0x18,0000",
                                      "041g,0000"};
    for (size_t i = 0; i < ARRAY_SIZE(bad); i++)
        assert(!display_set_afk_live(bad[i]));
    assert(display_live_endpoints("/arm-io/dcp") == 0xab);
    assert(display_live_endpoints("/arm-io/dcpext0") == 0xffff);

    /* A session this stage starts replaces the earlier one on that controller only. */
    display_afk_restart("/arm-io/dcp");
    assert(!display_live_endpoints("/arm-io/dcp"));
    assert(display_live_endpoints("/arm-io/dcpext0") == 0xffff);
    assert(!strcmp(display_afk_var(), "dcp.afk-live=0000,ffff"));
    display_afk_restart("/arm-io/dcpext0");
    assert(!display_afk_var());
    puts("ok");
    return 0;
}
'''


def test_live_endpoints_are_reported_and_passed_on(tmp_path):
    disp = (SOURCE / "src/display.c").read_text()
    state = disp[disp.index("/* The controllers whose live AFK endpoints"):
                 disp.index("/* This stage starts a session of its own")]
    source = HARNESS + function(disp, "static bool display_hands_on_live(") + state + "".join(
        function(disp, signature) for signature in (
            "static void display_afk_restart(",
            "u32 display_live_endpoints(",
            "bool display_set_afk_live(",
            "char *display_afk_var(",
        )) + MAIN
    exe = tmp_path / "afk_live"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o",
                    str(exe)], input=source, text=True, check=True)
    assert subprocess.run([str(exe)], capture_output=True, text=True,
                          check=True).stdout == "ok\n"


KBOOT_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define bail(...)                                                                                  \
    do {                                                                                           \
        printf(__VA_ARGS__);                                                                       \
        return -1;                                                                                 \
    } while (0)
static void *adt, *dt;
static u32 live_dcp, live_ext;
static bool ext_in_adt, ext_in_dt;
static int writes, written_node;
static u32 written;
static u32 display_live_endpoints(const char *path)
{
    return !strcmp(path, "/arm-io/dcp") ? live_dcp : !strcmp(path, "/arm-io/dcpext0") ? live_ext : 0;
}
static int adt_path_offset_trace(void *a, const char *path, int *trace)
{
    (void)a;
    trace[0] = !strcmp(path, "/arm-io/dcp") ? 1 : 2;
    return trace[0] == 2 && !ext_in_adt ? -1 : 0;
}
static int adt_get_reg(void *a, int *trace, const char *name, int index, u64 *reg, u64 *size)
{
    (void)a, (void)name, (void)index, (void)size;
    *reg = trace[0] == 1 ? 0x286e00000 : 0x32ae00000;
    return 0;
}
static int dt_t8152_dcp_node(u64 coproc)
{
    return coproc == 0x286e00000 ? 10 : ext_in_dt ? 20 : -1;
}
static int fdt_setprop_u32(void *fdt, int node, const char *name, u32 value)
{
    (void)fdt;
    assert(!strcmp(name, "apple,afk-active-endpoints"));
    writes++;
    written_node = node;
    written = value;
    return 0;
}
"""

KBOOT_MAIN = r"""
int main(void)
{
    /* dcpext0 bits on a Mac without dcpext0 in the ADT: logged, the main DCP still reported. */
    live_dcp = 0x418;
    live_ext = 0x10;
    assert(dt_set_live_afk_t8152() == 0 && writes == 1 && written_node == 10 && written == 0x418);
    /* In the ADT but without a device tree node: the same. */
    ext_in_adt = true;
    writes = 0;
    assert(dt_set_live_afk_t8152() == 0 && writes == 1 && written_node == 10);
    /* Both present: both reported. */
    ext_in_dt = true;
    writes = 0;
    assert(dt_set_live_afk_t8152() == 0 && writes == 2 && written_node == 20 && written == 0x10);
    /* Nothing live: nothing written. */
    live_dcp = live_ext = 0;
    writes = 0;
    assert(dt_set_live_afk_t8152() == 0 && !writes);
    puts("ok");
    return 0;
}
"""


def test_a_missing_controller_is_skipped_not_fatal(tmp_path):
    kboot = (SOURCE / "src/kboot.c").read_text()
    source = KBOOT_HARNESS + function(kboot, "static int dt_set_live_afk_t8152(") + KBOOT_MAIN
    exe = tmp_path / "afk_kboot"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o",
                    str(exe)], input=source, text=True, check=True)
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout
    assert out.count("no /arm-io/dcpext0 in the ADT; its AFK endpoints 0x10 are not reported") == 1
    assert out.count("no node for /arm-io/dcpext0; its AFK endpoints 0x10 are not reported") == 1
    assert out.endswith("ok\n")


HANDOFF_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
typedef struct { const char *name; bool endpoint_fails; } dcp_dev_t;
typedef struct { const char *name; } dcp_iboot_if_t;
static dcp_dev_t *dcp;
static dcp_iboot_if_t *iboot;
static struct { dcp_dev_t *dcp; dcp_iboot_if_t *iboot; } display_other;
static char calls[512];
static void call(const char *what, const char *name)
{
    strcat(calls, what);
    strcat(calls, ":");
    strcat(calls, name);
    strcat(calls, " ");
}
static int dcp_ib_shutdown(dcp_iboot_if_t *ib)
{
    call("ib", ib->name);
    return 0;
}
static int dcp_handoff(dcp_dev_t *d)
{
    call("eps", d->name);
    return d->endpoint_fails ? -1 : 0;
}
/* display.c's swaps more state; these two are what the hand-off uses. */
static void display_swap_state(void)
{
    dcp_dev_t *d = dcp;
    dcp_iboot_if_t *i = iboot;
    dcp = display_other.dcp;
    iboot = display_other.iboot;
    display_other.dcp = d;
    display_other.iboot = i;
}
"""

HANDOFF_MAIN = r"""
int main(void)
{
    dcp_dev_t first = {"dcp", false}, second = {"dcpext0", false};
    dcp_iboot_if_t ib1 = {"dcp"}, ib2 = {"dcpext0"};

    /* A stage that only adopted the display: nothing of its own to hand over. */
    assert(display_handoff_t8152() == 0 && !calls[0]);

    /* Both displays this stage started: left lit while each iBoot interface and the other
     * endpoints are stopped, the first display's state swapped back in afterwards. */
    dcp = &first;
    iboot = &ib1;
    display_other.dcp = &second;
    display_other.iboot = &ib2;
    assert(display_handoff_t8152() == 0);
    assert(!strcmp(calls, "ib:dcp eps:dcp ib:dcpext0 eps:dcpext0 "));
    assert(dcp == &first && !iboot && display_other.dcp == &second && !display_other.iboot);

    /* Once is enough: the chainload and the Linux boundary may both ask. */
    calls[0] = 0;
    assert(display_handoff_t8152() == 0 && !calls[0]);

    /* An endpoint that does not stop fails the hand-off but not the other display's. */
    calls[0] = 0;
    iboot = &ib1;
    display_other.iboot = &ib2;
    second.endpoint_fails = true;
    assert(display_handoff_t8152() == -1);
    assert(!strcmp(calls, "ib:dcp eps:dcp ib:dcpext0 eps:dcpext0 "));

    /* Only the first display. */
    calls[0] = 0;
    iboot = &ib1;
    display_other.dcp = NULL;
    assert(display_handoff_t8152() == 0 && !strcmp(calls, "ib:dcp eps:dcp "));
    puts("ok");
    return 0;
}
"""


def test_t8152_handoff_stops_what_this_stage_started(tmp_path):
    disp = (SOURCE / "src/display.c").read_text()
    source = HANDOFF_HARNESS + "".join(function(disp, signature) for signature in (
        "static int display_handoff_one_t8152(",
        "static int display_handoff_t8152(",
    )) + HANDOFF_MAIN
    exe = tmp_path / "handoff"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o",
                    str(exe)], input=source, text=True, check=True)
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout
    assert out.count("a second DCP endpoint did not stop") == 1
    assert out.endswith("ok\n")


REAL_HANDOFF_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint32_t u32;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BIT(n) (1u << (n))
#define T8140 0x8140
#define T8132 0x8132
#define T8152 0x8152
static u32 chip_id = T8152;
typedef struct rtkit_dev rtkit_dev_t;
typedef struct afk_epic_ep afk_epic_ep_t;
struct afk_epic {
    rtkit_dev_t *rtk;
    afk_epic_ep_t *endpoint[0x10];
};
typedef struct afk_epic afk_epic_t;
struct afk_epic_ep { int ep; afk_epic_t *afk; bool started; bool stuck; };
/* afk.c's sends SHUTDOWN and polls; here an endpoint stops unless it is stuck. */
static int afk_epic_shutdown_ep(afk_epic_ep_t *epic)
{
    if (epic->stuck)
        return -1;
    epic->afk->endpoint[epic->ep - 0x20] = NULL;
    free(epic);
    return 0;
}
typedef struct { int unused; } dcp_system_if_t, dcp_dptx_if_t, dcp_dpav_if_t;
static int dcp_system_shutdown(dcp_system_if_t *s) { (void)s; return 0; }
static int dcp_dptx_shutdown(dcp_dptx_if_t *s) { (void)s; return 0; }
static int dcp_dpav_shutdown(dcp_dpav_if_t *s) { (void)s; return 0; }
typedef struct {
    afk_epic_t *afk;
    dcp_system_if_t *system_ep;
    dcp_dpav_if_t *dpav_ep;
    dcp_dptx_if_t *dptx_ep;
} dcp_dev_t;
typedef struct { const char *dcp; } display_config_t;
static dcp_dev_t *dcp;
static const display_config_t *t8152_config;
static struct { dcp_dev_t *dcp; const display_config_t *cfg; } display_other;
"""

REAL_HANDOFF_MAIN = r"""
static afk_epic_t *context(u32 started, u32 stuck)
{
    afk_epic_t *afk = calloc(1, sizeof(*afk));
    for (int i = 0; i < 0x10; i++) {
        if (!(started & BIT(i)))
            continue;
        afk->endpoint[i] = calloc(1, sizeof(*afk->endpoint[i]));
        *afk->endpoint[i] = (afk_epic_ep_t){0x20 + i, afk, true, !!(stuck & BIT(i))};
    }
    return afk;
}

int main(void)
{
    static const display_config_t hdmi = {"/arm-io/dcp"};
    dcp_dev_t d = {context(0x419, 0), NULL, NULL, NULL};
    dcp = &d;
    t8152_config = &hdmi;

    /* Every endpoint stops: the context is freed, and nothing reads it afterwards. */
    assert(display_live_endpoints("/arm-io/dcp") == 0x419);
    assert(dcp_handoff(&d) == 0 && !d.afk);
    assert(!display_live_endpoints("/arm-io/dcp") && !display_afk_var());

    /* One does not: the context stays, and that endpoint is reported and passed on. */
    d.afk = context(0x419, 0x8);
    assert(dcp_handoff(&d) == -1 && d.afk);
    assert(display_live_endpoints("/arm-io/dcp") == 0x8);
    assert(!strcmp(display_afk_var(), "dcp.afk-live=0008,0000"));
    free(d.afk->endpoint[3]);
    free(d.afk);
    puts("ok");
    return 0;
}
"""


def test_dcp_handoff_leaves_no_freed_afk_context(tmp_path):
    disp = (SOURCE / "src/display.c").read_text()
    afk = (SOURCE / "src/afk.c").read_text()
    dcpc = (SOURCE / "src/dcp.c").read_text()
    state = disp[disp.index("/* The controllers whose live AFK endpoints"):
                 disp.index("/* This stage starts a session of its own")]
    source = REAL_HANDOFF_HARNESS + "".join(function(afk, signature) for signature in (
        "int afk_epic_shutdown(",
        "u32 afk_epic_live_endpoints(",
    )) + function(dcpc, "int dcp_handoff(") + function(
        disp, "static bool display_hands_on_live(") + state + "".join(
        function(disp, signature) for signature in (
            "u32 display_live_endpoints(",
            "char *display_afk_var(",
        )) + REAL_HANDOFF_MAIN
    exe = tmp_path / "real_handoff"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-x", "c", "-",
                    "-o", str(exe)], input=source, text=True, check=True)
    assert subprocess.run([str(exe)], capture_output=True, text=True,
                          check=True).stdout == "ok\n"


FALLBACK_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (1u << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define T8140 0x8140
#define T8132 0x8132
#define T8152 0x8152
typedef enum { DCP_QUIESCED, DCP_HANDOFF } dcp_shutdown_mode;
static u32 chip_id = T8152;
typedef struct { u32 live; } afk_epic_t;
typedef struct { int unused; } dptx_phy_t, dcp_dptx_if_t, dcp_dpav_if_t, dcp_iboot_if_t;
typedef struct {
    afk_epic_t *afk;
    dptx_phy_t *phy;
    dcp_dpav_if_t *dpav_ep;
    dcp_dptx_if_t *dptx_ep;
} dcp_dev_t;
typedef struct { const char *dcp; } display_config_t;
static const display_config_t display_config_m1 = {"/arm-io/dcp"};
static const display_config_t display_config_j873_hdmi = {"/arm-io/dcp"};
static const display_config_t display_config_j873_hdmi_ext = {"/arm-io/dcpext0"};
/* Model the target LP64 ABI even on hosts where uint64_t is unsigned long long. */
_Static_assert(sizeof(unsigned long) == sizeof(u64), "expected LP64");
static struct { struct { u64 base; unsigned long width, height; } video; } cur_boot_args;
static dcp_dev_t *dcp;
static dcp_iboot_if_t *iboot;
static const display_config_t *t8152_config = &display_config_m1;
static struct { dcp_dev_t *dcp; const display_config_t *cfg; } display_other;

static u32 afk_epic_live_endpoints(const afk_epic_t *afk) { return afk ? afk->live : 0; }

static afk_epic_t base_afk, hdmi_afk;
static dcp_dev_t base_dcp, hdmi_dcp;
static dptx_phy_t fake_phy;
static dcp_dpav_if_t fake_dpav;
static dcp_dptx_if_t fake_dptx;
static dcp_iboot_if_t fake_iboot;
static bool handoff_fail;
static int phy_shutdown_calls, hdmi_configure_calls;
static int hdmi_configure_ret = 1;
static const char *hdmi_started_dcp;

static const char *atc_phy_find_port(void) { return "/arm-io/atc-phy1"; }
static dptx_phy_t *dptx_phy_init(const char *p, u32 idx) { (void)p; (void)idx; return &fake_phy; }
static void dptx_phy_shutdown(dptx_phy_t *p) { assert(p == &fake_phy); phy_shutdown_calls++; }
static int display_start_dcp(void)
{
    base_dcp = (dcp_dev_t){.afk = &base_afk};
    dcp = &base_dcp;
    iboot = &fake_iboot;
    return 0;
}
static dcp_dpav_if_t *dcp_dpav_init(dcp_dev_t *d) { (void)d; return &fake_dpav; }
static dcp_dptx_if_t *dcp_dptx_init(dcp_dev_t *d, int n) { (void)d; (void)n; return &fake_dptx; }
static int dcp_connect_dptx(dcp_dev_t *d) { (void)d; return 0; }
static int dcp_dptx_hpd(dcp_dptx_if_t *e, u32 p, bool c) { (void)e; (void)p; (void)c; return 0; }
static int dcp_dptx_disconnect(dcp_dptx_if_t *e, u32 p) { (void)e; (void)p; return 0; }
static bool usbc_sink;
static bool display_wait_sink(void) { return usbc_sink; }
static int dcp_ib_set_power(dcp_iboot_if_t *i, bool on) { (void)i; (void)on; return 0; }
static int dcp_ib_shutdown(dcp_iboot_if_t *i) { (void)i; return 0; }
/* One display is lit without being asked: display2= is the only way to a second. */
__attribute__((unused)) static int display_configure_second(const char *cfg) { (void)cfg; abort(); }
static int display_configure(const char *cfg)
{
    (void)cfg;
    hdmi_configure_calls++;
    hdmi_started_dcp = t8152_config->dcp;
    hdmi_dcp = (dcp_dev_t){.afk = &hdmi_afk};
    dcp = &hdmi_dcp;
    iboot = &fake_iboot;
    return hdmi_configure_ret;
}
static int dcp_handoff(dcp_dev_t *d)
{
    if (handoff_fail)
        return -1;
    d->afk->live = 0;
    d->afk = NULL;
    return 0;
}
static int display_handoff_one_t8152(const char *what);
static int display_shutdown(dcp_shutdown_mode mode)
{
    assert(mode == DCP_QUIESCED);
    return display_handoff_one_t8152("failed");
}
"""

FALLBACK_MAIN = r"""
int main(void)
{
    cur_boot_args.video.base = 0x1000;
    cur_boot_args.video.width = 640;
    cur_boot_args.video.height = 1136;

    /* 1. Stop timeout on /arm-io/dcp: retain dcp + phy, keep live mask visible, never start dcpext0. */
    base_afk.live = 0x0400;
    handoff_fail = true;
    phy_shutdown_calls = 0;
    hdmi_configure_calls = 0;
    hdmi_started_dcp = NULL;
    t8152_config = &display_config_m1;
    dcp = NULL;
    iboot = NULL;
    assert(display_init_t8152() == -1);
    assert(dcp == &base_dcp && dcp->phy == &fake_phy);
    assert(phy_shutdown_calls == 0);
    assert(hdmi_configure_calls == 0 && !hdmi_started_dcp);
    assert(display_live_endpoints("/arm-io/dcp") == 0x0400);
    assert(!strcmp(display_afk_var(), "dcp.afk-live=0400,0000"));

    /* 2. Clean teardown on /arm-io/dcp: detach + release phy and start dcpext0 exactly once. */
    base_afk.live = 0x0400;
    handoff_fail = false;
    hdmi_configure_ret = 1;
    phy_shutdown_calls = 0;
    hdmi_configure_calls = 0;
    hdmi_started_dcp = NULL;
    t8152_config = &display_config_m1;
    dcp = NULL;
    iboot = NULL;
    assert(display_init_t8152() == 1);
    assert(phy_shutdown_calls == 1);
    assert(!base_dcp.phy);
    assert(hdmi_configure_calls == 1 && !strcmp(hdmi_started_dcp, "/arm-io/dcpext0"));

    /* 3. HDMI bring-up fails and its cleanup times out: retain dcp + config for live mask reporting. */
    hdmi_afk.live = 0x0010;
    handoff_fail = true;
    hdmi_configure_ret = 0;
    dcp = NULL;
    iboot = NULL;
    assert(display_init_t8152_hdmi(&display_config_j873_hdmi_ext) == -1);
    assert(dcp == &hdmi_dcp && t8152_config == &display_config_j873_hdmi_ext);
    assert(display_live_endpoints("/arm-io/dcpext0") == 0x0010);
    assert(!strcmp(display_afk_var(), "dcp.afk-live=0000,0010"));

    /* 4. The USB-C monitor comes up: HDMI is left to the OS (display_configure_second() aborts). */
    usbc_sink = true;
    hdmi_configure_ret = 1;
    phy_shutdown_calls = 0;
    hdmi_configure_calls = 0;
    t8152_config = &display_config_m1;
    dcp = NULL;
    iboot = NULL;
    assert(display_init_t8152() == 1);
    assert(phy_shutdown_calls == 0 && hdmi_configure_calls == 1);
    assert(!strcmp(hdmi_started_dcp, "/arm-io/dcp"));

    puts("ok");
    return 0;
}
"""


STAGE1_MAIN = r"""
int main(void)
{
    cur_boot_args.video.base = 0x1000;
    cur_boot_args.video.width = 640;
    cur_boot_args.video.height = 1136;
    t8152_config = &display_config_m1;

    /* Stage 1 leaves every display to the next stage ... */
    hdmi_configure_ret = 1;
    assert(display_init_t8152() == 0);
    assert(!dcp && !iboot && !hdmi_configure_calls && !hdmi_started_dcp && !phy_shutdown_calls);
    assert(!display_afk_var());
    /* ... also a lit firmware framebuffer, which it only draws on ... */
    cur_boot_args.video.width = 3024;
    cur_boot_args.video.height = 1964;
    assert(display_init_t8152() == 0 && !hdmi_configure_calls);
    /* ... and brings one up only when there is none. */
    cur_boot_args.video.width = 640;
    cur_boot_args.video.height = 1136;
    display_last_stage = true;
    assert(display_init_t8152() == 1 && hdmi_configure_calls == 1);

    puts("ok");
    return 0;
}
"""


def test_t8152_fallback_gates_dcpext0_on_endpoint_shutdown(tmp_path):
    run_t8152_init(tmp_path, FALLBACK_MAIN)


def test_t8152_stage1_leaves_the_displays_to_the_next_stage(tmp_path):
    run_t8152_init(tmp_path, STAGE1_MAIN, "-DSTAGE1")


def run_t8152_init(tmp_path, main, *flags):
    disp = (SOURCE / "src/display.c").read_text()
    state = disp[disp.index("/* The controllers whose live AFK endpoints"):
                 disp.index("/* This stage starts a session of its own")]
    source = FALLBACK_HARNESS + "static bool __attribute__((unused)) display_last_stage;\n" + function(
        disp, "static bool display_hands_on_live(") + state + "".join(
        function(disp, signature) for signature in (
            "static int display_init_t8152_hdmi(",
            "u32 display_live_endpoints(",
            "char *display_afk_var(",
            "static int display_init_t8152(",
            "static int display_handoff_one_t8152(",
        )) + main
    exe = tmp_path / "t8152_fallback"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", *flags,
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-x", "c", "-",
                    "-o", str(exe)], input=source, text=True, check=True)
    assert subprocess.run([str(exe)], capture_output=True, text=True,
                          check=True).stdout.endswith("ok\n")
