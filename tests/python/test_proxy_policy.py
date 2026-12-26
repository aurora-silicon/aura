# SPDX-License-Identifier: GPL-2.0-only
"""When an aura stage may give a USB host the proxy (src/main.c, docs/secure-boot.md)."""

from pathlib import Path
import subprocess

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]
MAIN = (ROOT / "src/main.c").read_text()


def build_and_run(tmp_path, name, harness):
    binary = tmp_path / name
    subprocess.run(
        host_cc() + ["-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function",
                     "-Wno-unused-variable", "-x", "c", "-", "-o", str(binary)],
        input=harness, text=True, check=True,
    )
    subprocess.run([str(binary)], check=True)


J873G_STUBS = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
typedef unsigned int u32;
static void *adt;
static u32 board_id = 0x24;
static const char *adt_getprop(void *a, int node, const char *name, u32 *len)
{
    const char *v = !strcmp(name, "model") ? "Mac18,5" : "J873g";
    *len = strlen(v) + 1;
    return v;
}
#define panic(...) assert(!"panic")
static void mmu_init(void) {}
static void watchdog_init(void) {}
static int smp_init(void) { return 0; }
static void debugport_powerup(void) {}
static int pmgr_init(void) { return 0; }
static void t8152_usb_prep(void) {}
static void t8152_n1_power(void) {}
static void t8152_sdreader_power(void) {}
static void t8152_pcie_prep(void) {}
static void debugport_check(void) {}
static void mdelay(int ms) {}

/* The boot under test */
static bool proxy_arg, allowed, unrequested_allowed, payload_ok;
static int payloads, proxies, reboots;
static bool trial, host;
static unsigned waited;
static bool shown; /* the log is on the screen */
static void fb_set_active(bool on) { shown = on; }
static bool aura_trial_enabled(void) { return trial; }
static bool aura_debug_enabled(void) { return false; }
static bool wdt_boot_watchdog_armed(void) { return !trial; }
static bool wdt_host_was_attached(void) { return false; }
static int wdt_arm_boot(void) { assert(0); return -1; }
static int wdt_arm_trial(void) { assert(0); return -1; }
static bool uartproxy_wait_host(unsigned ms) { waited = ms; return host; }
#define WDT_BOOT_SECONDS 178
#define WDT_TRIAL_SECONDS 178
static jmp_buf out;
static bool aura_proxy_enabled(void) { return proxy_arg; }
static const char *stage1_config_target(void) { return NULL; }
static bool secboot_enforcing(void) { return false; }
static bool secboot_host_proxy_allowed(void) { return allowed; }
static bool secboot_unrequested_proxy_allowed(void) { return unrequested_allowed; }
static int payload_run(void) { payloads++; return payload_ok ? 0 : -1; }
static bool ans_running; /* left so by Stage 1, for this stage */
static bool nvme_shutdown(void) { ans_running = false; return true; }
static int uartproxy_run(void *start)
{
    assert(shown && !ans_running);
    proxies++;
    longjmp(out, 1);
}
static _Noreturn void flush_and_reboot(void) { assert(shown); reboots++; longjmp(out, 1); }
'''


def t8152_source():
    failure = MAIN.index("static void stage1_explain_failure(")
    start = MAIN.index("static void t8152_debugport_check(void)")
    return (MAIN[failure:MAIN.index("void run_actions(void)", failure)] +
            MAIN[start:MAIN.index("void aura_main(void)", start)])


def test_j873g_stage1_asks_iboot_whether_the_last_boot_failed(tmp_path):
    """Stage 1 may leave the SSD running only after a boot that did not fail (nvme.c). The answer
    has to come before a payload, and opens no recovery window as it does on other chips."""
    harness = J873G_STUBS + r'''
#define CHAINLOADING 1
#define STAGE1 1
typedef unsigned char u8;
static bool proxy_fallback(const char *why) { (void)why; return false; }
static bool stage1_boot_record_valid; /* what opens the recovery window */
static bool nvme_previous_boot_ok;
static int unreadable, record;
static int pmu_read_boot_record(u8 *counts, u8 *stage)
{
    assert(!payloads);
    *counts = record;
    *stage = record >> 8;
    return unreadable;
}
''' + t8152_source() + r'''
static bool ok_after(int result, int counts_and_stage)
{
    unreadable = result;
    record = counts_and_stage;
    payloads = 0;
    payload_ok = nvme_previous_boot_ok = true;
    t8152_run_proxy();
    assert(payloads == 1 && !stage1_boot_record_valid);
    return nvme_previous_boot_ok;
}

int main(void)
{
    assert(ok_after(0, 0));
    /* One failed boot, or three. The stage it had reached does not matter. */
    assert(!ok_after(0, 0x1001) && !ok_after(0, 0x3001) && !ok_after(0, 3));
    /* A panic of a kernel that ran is no reason: the high digit counts those. */
    assert(ok_after(0, 0x3010));
    assert(!ok_after(-1, 0));
    return 0;
}
'''
    build_and_run(tmp_path, "j873g-boot-record", harness)


def test_j873g_enforcing_stage_never_runs_the_proxy(tmp_path):
    header = (ROOT / "src/proxy_fallback.h").read_text()
    window = next(line for line in header.splitlines()
                  if line.startswith("#define PROXY_FALLBACK_HOST_MS"))
    fallback = (ROOT / "src/proxy_fallback.c").read_text()
    fallback = fallback[fallback.index("bool proxy_fallback("):]
    stubs = J873G_STUBS + "#define ESP_STAGE2 1\n" + window + "\n"
    harness = stubs + fallback + t8152_source() + r'''
static void boot(bool arg, bool may, bool ok)
{
    proxy_arg = arg;
    allowed = unrequested_allowed = may;
    payload_ok = ok;
    payloads = proxies = reboots = waited = 0;
    shown = false;
    ans_running = true;
    if (!setjmp(out))
        t8152_run_proxy();
}

int main(void)
{
    /* Enforcing (or secure): aura-proxy does not skip the payloads ... */
    boot(true, false, true);
    assert(payloads == 1 && !proxies && !reboots);
    /* The log comes to the screen only on a failure (checked in the stubs above). */
    assert(!shown);
    /* ... and a payload that fails reboots instead of falling back to the proxy. */
    boot(true, false, false);
    assert(payloads == 1 && !proxies && reboots == 1);
    boot(false, false, false);
    assert(payloads == 1 && !proxies && reboots == 1);

    /* A stage that may give the proxy keeps aura-proxy and the fallback. */
    boot(true, true, true);
    assert(!payloads && proxies == 1 && !reboots);
    boot(false, true, false);
    assert(payloads == 1 && proxies == 1 && !reboots);
    boot(false, true, true);
    assert(payloads == 1 && !proxies && !reboots);
    /* An unattended failed trial reboots at the host deadline, before WD2 fires. */
    trial = true;
    boot(false, true, false);
    assert(payloads == 1 && !proxies && reboots == 1 && waited == PROXY_FALLBACK_HOST_MS);
    host = true;
    boot(false, true, false);
    assert(payloads == 1 && proxies == 1 && !reboots && waited == PROXY_FALLBACK_HOST_MS);
    /* No fallback window on a requested proxy, a secure refusal or a successful trial. */
    boot(true, true, false);
    assert(!payloads && proxies == 1 && !reboots && !waited);
    boot(false, false, false);
    assert(payloads == 1 && !proxies && reboots == 1 && !waited);
    boot(false, true, true);
    assert(payloads == 1 && !proxies && !reboots && !waited);
    return 0;
}
'''
    build_and_run(tmp_path, "j873g-proxy-policy", harness)



def test_t8152_stage1_lights_a_display_only_without_a_next_stage(tmp_path):
    stubs = J873G_STUBS + r'''
#define STAGE1 1
#define USE_FB 1
static int inits, last_inits;
static int display_init(void) { inits++; return 0; }
static int display_init_last_stage(void) { assert(!proxies && !reboots); last_inits++; return 0; }
/* The console: a cut line, then the reason. It is repeated once the display is up. */
static const char console[] = "of a cut line\nChainload failed: FileNotFound\nNo valid payload found\n";
static char repeated[128];
static size_t iodev_console_snapshot(char *dst, size_t max_len)
{
    assert(!last_inits && sizeof(console) - 1 <= max_len);
    memcpy(dst, console, sizeof(console) - 1);
    return sizeof(console) - 1;
}
static void iodev_console_write(const void *buf, size_t length)
{
    assert(last_inits == 1 && length < sizeof(repeated));
    memcpy(repeated, buf, length);
    repeated[length] = 0;
}
static void fb_init(bool clear) { (void)clear; }
static void fb_display_logo(void) {}
static bool proxy_fallback(const char *why) { (void)why; return false; }
'''
    harness = stubs + t8152_source() + r'''
static void boot(bool arg, bool may, bool ok)
{
    proxy_arg = arg;
    allowed = unrequested_allowed = may;
    payload_ok = ok;
    payloads = proxies = reboots = inits = last_inits = repeated[0] = 0;
    if (!setjmp(out))
        t8152_run_proxy();
    assert(inits == 1);
}

int main(void)
{
    (void)trial; (void)host; (void)waited;
    /* The next stage runs: the displays are its own. */
    boot(false, true, true);
    assert(payloads == 1 && !last_inits && !repeated[0]);
    /* None does, or a proxy was asked for: a display shows why, before the proxy or the reboot. */
    boot(false, true, false);
    assert(last_inits == 1 && proxies == 1);
    assert(!strcmp(repeated, "Chainload failed: FileNotFound\nNo valid payload found\n"));
    boot(false, false, false);
    assert(last_inits == 1 && reboots == 1);
    boot(true, true, true);
    assert(!payloads && last_inits == 1 && proxies == 1);
    return 0;
}
'''
    build_and_run(tmp_path, "t8152-stage1-display", harness)


STAGE1_STUBS = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
/* The real window and payload decisions */
#include "stage1_proxy.c"
#define CHAINLOADING 1
#define STAGE1_PROXY_REQUEST_MS 15000
#define STAGE1_RECOVERY_WINDOW_MS 10000
#define WDT_BOOT_SECONDS 178
#define T8140 0x8140
#define panic(...) assert(!"panic")
static struct { void *entry; } next_stage;
static void *adt;
static int chip_id;
static bool stage1_chained;
static void fb_set_active(bool on) {}
static void mdelay(int ms) {}
static void usb_init(void) {}
static void usb_iodev_init(void) {}
static bool aura_debug_enabled(void) { return false; }
static bool aura_trial_enabled(void) { return false; }
static bool usb_cdc_ready(void) { return true; }
static bool usb_cdc_owns_carrier(void) { return true; }
static const char *stage1_config_target(void) { return "uuid;aurora/stage2.bin"; }
static bool wdt_boot_watchdog_armed(void) { return true; }
/* The aura-try trial fallback (proxy_fallback.c): no trial here, so no host attaches. */
static bool proxy_fallback(const char *why) { (void)why; return false; }

/* The boot under test: a Stage 1 that does not enforce. */
static bool lab, failed_boot, proxy_arg;
static unsigned config_window_ms;
static int windows, proxies, reboots, payloads;
static unsigned last_window_ms;
static jmp_buf out;
static bool secboot_enforcing(void) { return false; }
static bool secboot_host_proxy_allowed(void) { return true; }
static bool secboot_unrequested_proxy_allowed(void) { return lab; }
static int pmu_read_boot_record(unsigned char *counts, unsigned char *stage)
{
    *counts = failed_boot ? 1 : 0;
    *stage = 0x10;
    return 0;
}
static unsigned stage1_config_window_ms(void) { return config_window_ms; }
static bool aura_proxy_enabled(void) { return proxy_arg; }
/* No host ever syncs. */
static enum stage1_proxy_result uartproxy_wait_stage1(unsigned ms)
{
    windows++;
    last_window_ms = ms;
    return STAGE1_PROXY_TIMEOUT;
}
static void uartproxy_run_presynced(void) {}
static int uartproxy_run(void *start) { proxies++; longjmp(out, 1); }
static void flush_and_reboot(void) { reboots++; longjmp(out, 1); }
static int payload_run(void) { payloads++; return -1; }
'''


def stage1_source():
    start = MAIN.index("/* Stage 1 runs at most one proxy window per boot")
    return MAIN[start:MAIN.index("static void t8152_debugport_check(void)", start)]


def test_release_stage1_gives_no_host_an_unrequested_proxy(tmp_path):
    harness = STAGE1_STUBS + stage1_source() + r'''
static void reset(bool is_lab, bool failed, bool arg, unsigned window)
{
    lab = is_lab;
    failed_boot = failed;
    proxy_arg = arg;
    config_window_ms = window;
    stage1_window_done = false;
    stage1_window_result = STAGE1_PROXY_TIMEOUT;
    windows = proxies = reboots = payloads = 0;
    last_window_ms = 0;
    stage1_read_boot_record();
}

static void run(void)
{
    if (!setjmp(out))
        run_actions();
}

int main(void)
{
    /* A release Stage 1 after a boot that stopped early: no recovery window. */
    reset(false, true, false, 0);
    assert(!stage1_recovery_window() && windows == 0);
    /* No payload: it reboots, it does not fall back to the proxy. */
    reset(false, false, false, 0);
    run();
    assert(payloads == 1 && reboots == 1 && proxies == 0);

    /* Windows the owner asks for stay: aura-proxy and the configured window. */
    reset(false, false, true, 0);
    run();
    assert(windows == 1 && last_window_ms == STAGE1_PROXY_REQUEST_MS && proxies == 0);
    reset(false, false, false, 3000);
    run();
    assert(windows == 1 && last_window_ms == 3000 && proxies == 0);

    /* A lab Stage 1 keeps the recovery window and the proxy fallback. */
    reset(true, true, false, 0);
    assert(!stage1_recovery_window() && windows == 1 &&
           last_window_ms == STAGE1_RECOVERY_WINDOW_MS);
    reset(true, false, false, 0);
    run();
    assert(payloads == 1 && reboots == 0 && proxies == 1);
    return 0;
}
'''
    binary = tmp_path / "stage1-proxy-policy"
    subprocess.run(
        host_cc() + ["-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function",
                     "-Wno-unused-variable", "-I", str(ROOT / "src"), "-DSTAGE1_PROXY_HOST_TEST",
                     "-x", "c", "-", "-o", str(binary)],
        input=harness, text=True, check=True,
    )
    subprocess.run([str(binary)], check=True)


def test_a_failed_stage1_says_what_to_do(tmp_path):
    start = MAIN.index("/* Stage 1 runs at most one proxy window per boot")
    source = MAIN[start:MAIN.index("void aura_main(void)", start)]
    harness = STAGE1_STUBS + r'''
#define STAGE1 1
#define USE_FB 1
static unsigned board_id = 0x24;
static bool nvme_previous_boot_ok;
static bool nvme_shutdown(void) { return true; }
static void mmu_init(void) {}
static void watchdog_init(void) {}
static int smp_init(void) { return 0; }
static int pmgr_init(void) { return 0; }
static void debugport_powerup(void) {}
static void debugport_check(void) {}
static void fb_init(bool clear) { (void)clear; }
static void fb_display_logo(void) {}
static int display_init(void) { return 0; }
static int display_init_last_stage(void) { printf("(display on)\n"); return 0; }
static size_t iodev_console_snapshot(char *dst, size_t max_len)
{
    return snprintf(dst, max_len, "of a cut line\nChainload failed: FileNotFound\n");
}
static void iodev_console_write(const void *buf, size_t len) { fwrite(buf, 1, len, stdout); }
''' + source + r'''
int main(int argc, char **argv)
{
    lab = argc > 2;
    if (!setjmp(out)) {
        if (!strcmp(argv[1], "t8152"))
            t8152_run_proxy();
        else
            run_actions();
    }
    assert(payloads == 1 && reboots == !lab && proxies == lab);
    return 0;
}
'''
    binary = tmp_path / "stage1-failure-text"
    subprocess.run(
        host_cc() + ["-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function",
                     "-Wno-unused-variable", "-I", str(ROOT / "src"), "-DSTAGE1_PROXY_HOST_TEST",
                     "-x", "c", "-", "-o", str(binary)],
        input=harness, text=True, check=True,
    )

    def text(*args):
        out = subprocess.run([str(binary), *args], capture_output=True, text=True, check=True)
        return out.stdout.split("No valid payload found\n")[1]

    def explained(file):
        return f'''
Stage 1: could not start the configured Stage 2 from the EFI partition.
  Check that {file} exists on its EFI partition.
  Hold the power button to shut down, then hold it again to choose another system.
'''

    retry = "  Without a host, this Mac restarts by itself within 178 s to try again.\n"
    reboot = '''
No next stage could be started, and this build gives no USB host a proxy.
  Rebooting in 10 s. To stop, hold the power button and choose another
  system; then reinstall Stage 2.
'''
    assert text("other") == explained("the file this Stage 1 names") + reboot
    assert text("other", "lab") == (explained("the file this Stage 1 names") + retry +
                                    "Running proxy...\n")
    # The M6 names the file, below the display's own log and the repeated reason.
    lit = "(display on)\n\nBefore the display came up:\nChainload failed: FileNotFound\n"
    assert text("t8152") == lit + explained("aurora/stage2.bin") + reboot
    assert text("t8152", "lab") == (lit + explained("aurora/stage2.bin") + retry +
                                    "Running proxy...\n")
