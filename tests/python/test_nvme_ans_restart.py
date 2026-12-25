# SPDX-License-Identifier: GPL-2.0-only
"""The post-M4 ANS start from off (preserving main's 4-step PMGR-reset recovery ladder when
CSTS.CFS is set at power-on, cold-reset compatible matching, and controller-state logging) plus
boot watchdog shortening."""

from pathlib import Path
import os
import subprocess

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


def test_ans_start_read_once(tmp_path):
    source = Path(os.environ.get("NVME_SOURCE", ROOT / "src/nvme.c")).read_text()
    declarations = source[source.index("#define NVME_TIMEOUT"):source.index("static u64 nvme_read64_lo_hi")]
    qregs = source[source.index("static u64 nvme_qreg(u32 reg)"):source.index("static void nvme_log_entry_state")]
    power = source[source.index("/* The ADT describes a post-M4 ANS"):source.index("/* A write or flush, timed:")]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int asc_dev_t;
typedef int rtkit_dev_t;
typedef int sart_dev_t;
struct sart_entry { u8 index, flags; u64 paddr, size; };
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define static_assert _Static_assert
#define BIT(n) (1ULL << (n))
#define GENMASK(h, l) ((BIT((h) + 1) - 1) & ~(BIT(l) - 1))
#define FIELD_GET(mask, value) (((value) & (mask)) >> __builtin_ctzll(mask))
#define FIELD_PREP(mask, value) (((u64)(value) << __builtin_ctzll(mask)) & (mask))
#define USEC_PER_SEC 1000000
#define T8140 0x8140
#define T8132 0x8132
#define T6040 0x6040
#define T6041 0x6041
#define T6050 0x6050
#define T8142 0x8142
static u32 chip_id = T8132;
static void *adt;
static u64 get_ticks(void) { return 0; }
static u64 ticks_to_msecs(u64 t) { return t; }
''' + declarations + r'''
static int asc, rtkit, sart;
static char events[128];
static u32 hello[8];
static int hellos;
/* Which tries the firmware starts on, one bit per try. */
static unsigned starts_on;
static int try_no, resets_ans, resets_ans2, disables;
static bool running, booted, cfs, disable_fails, no_hello;
static bool powered, fail_repower;
static void event(char c) { size_t n = strlen(events); assert(n + 1 < sizeof(events)); events[n] = c; }
static u32 read32(u64 addr)
{
    assert(powered);
    if (addr == nvme_base + NVME_BOOT_STATUS)
        return booted ? NVME_BOOT_STATUS_OK : 0;
    if (addr == nvme_base + NVME_CSTS)
        return cfs ? NVME_CSTS_CFS : 0;
    return 0;
}
static int poll32(u64 a, u32 mask, u32 value, u32 timeout) { return booted ? 0 : -1; }
static int adt_path_offset(void *a, const char *p) { return 1; }
/* The ANS node: the ADT's names only its ASC wrapper, as on the J604; the payload tree's the type. */
static const char *adt_ans_compatible = "iop,ascwrap-v6";
static char payload_ans_compatible[32];
static int payload_tree;
static bool payload_loaded;
static bool adt_is_compatible(const void *a, int n, const char *c) { return !strcmp(c, adt_ans_compatible); }
static const void *payload_fdt(void) { return payload_loaded ? &payload_tree : NULL; }
static int fdt_node_offset_by_compatible(const void *f, int s, const char *c)
{
    return f == &payload_tree && !strcmp(c, payload_ans_compatible) ? 1 : -1;
}
static const void *adt_get_property(void *a, int n, const char *p) { return NULL; }
static bool asc_cpu_running(asc_dev_t *a) { assert(powered); return running; }
struct asc_message { u64 msg0; u32 msg1; };
static void asc_i2a_enable(asc_dev_t *a, bool on) {}
static bool asc_recv(asc_dev_t *a, struct asc_message *m) { return false; }
static u32 asc_cpu_status(asc_dev_t *a) { return 0; }
static void asc_cpu_stop(asc_dev_t *a) { event('X'); running = false; }
static int pcie_ans_power_off(void) { event('O'); booted = powered = false; return 0; }
static int pcie_ans_power_on(void)
{
    event('P');
    powered = !(fail_repower && strchr(events, 'O'));
    return powered ? 0 : -1;
}
static int pmgr_reset_held(int die, const char *name)
{
    event('R');
    if (!strcmp(name, "ANS")) {
        resets_ans++;
        return 0;
    }
    if (!strcmp(name, "ANS2")) {
        resets_ans2++;
        return 0;
    }
    return -1;
}
static bool sart_set_entries(sart_dev_t *s, const struct sart_entry *e, int n) { event('E'); return true; }
static int sart_get_entries(sart_dev_t *s, struct sart_entry *e, int max) { return 0; }
static rtkit_dev_t *rtkit_init(const char *name, asc_dev_t *a, void *d, void *i, sart_dev_t *s, bool sram)
{ event('I'); return &rtkit; }
static void rtkit_stop(rtkit_dev_t *r) { event('S'); running = false; }
static void rtkit_free(rtkit_dev_t *r) { event('F'); }
static bool rtkit_idle(rtkit_dev_t *r) { return true; }
static bool rtkit_idle_late(rtkit_dev_t *r) { return true; }
static bool rtkit_idle_wait(rtkit_dev_t *r, u32 timeout_usec) { return true; }
static bool rtkit_has_owned_buffers(const rtkit_dev_t *r) { return false; }
static bool rtkit_can_recv(rtkit_dev_t *r) { return false; }
static bool rtkit_no_hello(const rtkit_dev_t *r) { return no_hello; }
static bool rtkit_silent_after_power_wait(rtkit_dev_t *r) { return false; }
static bool rtkit_crashed_in_warm_start(const rtkit_dev_t *r) { return false; }
static bool rtkit_boot_attempt(char c, u32 wait)
{
    event(c);
    hello[hellos++] = wait;
    running = true;
    booted = starts_on & (1u << try_no++);
    no_hello = !booted;
    return booted;
}
static bool rtkit_boot_warm(rtkit_dev_t *r, u32 mask) { assert(mask == 1); return rtkit_boot_attempt('W', USEC_PER_SEC); }
static bool rtkit_boot_timed(rtkit_dev_t *r, u32 timeout) { return rtkit_boot_attempt('C', timeout); }
static bool nvme_ctrl_disable(void) { disables++; return !disable_fails; }
static bool nvme_ctrl_shutdown(void) { return true; }
static bool nvme_ctrl_suspend(void) { abort(); }
''' + qregs + power + r'''
static void reset(u32 chip, unsigned on)
{
    memset(events, 0, sizeof(events));
    memset(hello, 0, sizeof(hello));
    hellos = try_no = resets_ans = resets_ans2 = disables = 0;
    chip_id = chip;
    snprintf(payload_ans_compatible, sizeof(payload_ans_compatible), "apple,t%x-nvme-ans2", chip);
    payload_loaded = true;
    adt_ans_compatible = "iop,ascwrap-v6";
    starts_on = on;
    running = booted = cfs = disable_fails = no_hello = false;
    powered = fail_repower = false;
    nvme_type = NVME_T8132;
    nvme_secure_regs = false;
    nvme_initialized = false;
    nvme_reboot_required = false;
    nvme_asc = &asc;
    nvme_rtkit = &rtkit;
    nvme_sart = &sart;
    nvme_base = 0x4c5cc0000;
    nvmmu_base = 0x485cc0000;
}

int main(void)
{
    /* A good start: the one warm start every good boot took, unchanged. */
    reset(T8132, 1);
    assert(nvme_ans_power_on());
    assert(!strcmp(events, "PEW") && hellos == 1 && !resets_ans && !nvme_ans_cold_started);

    /* Stopped and fatal at power-on: never short-circuit main's 4-step recovery ladder.
     * Step 1 recovery (reset + warm) still runs and succeeds without forcing cold-only. */
    reset(T8132, 1u << 1);
    cfs = true;
    assert(nvme_ans_power_on());
    assert(!strcmp(events, "PEWXSFREIW") && hellos == 2 && resets_ans == 1 &&
           !nvme_ans_cold_started);

    /* Stopped and fatal at power-on: reset + warm fails, reset + cold succeeds. */
    reset(T8132, 1u << 2);
    cfs = true;
    assert(nvme_ans_power_on());
    assert(hellos == 3 && hello[2] == NVME_ANS_COLD_TIMEOUT_US && resets_ans == 2 &&
           nvme_ans_cold_started);

    /* Stopped and fatal at power-on: reset-alone warm+cold fail, power-cycle + reset + warm succeeds. */
    reset(T8132, 1u << 3);
    cfs = true;
    assert(nvme_ans_power_on());
    assert(hellos == 4 && strchr(events, 'O') != NULL && !nvme_ans_cold_started);

    /* Stopped and fatal at power-on: all ladder steps fail -> down after full ladder. */
    reset(T8132, 0);
    cfs = true;
    assert(!nvme_ans_power_on());
    assert(hellos == 5 && strchr(events, 'O') != NULL);

    /* If the power cycle leaves ANS off, even a diagnostic register read is unsafe. */
    reset(T8132, 0);
    fail_repower = true;
    assert(!nvme_ans_power_on());
    assert(!powered && hellos == 3 && strstr(events, "OP") != NULL);

    /* Fatal but the CPU still running: normal warm start unchanged. */
    reset(T8132, 1);
    cfs = running = true;
    assert(nvme_ans_power_on());
    assert(!strcmp(events, "PEW") && !resets_ans && !nvme_ans_cold_started);

    /* The type is the ANS node's compatible, the one Linux keys cold_reset on, never the chip. */
    reset(T8132, 0);
    assert(nvme_ans_cold_reset());
    for (unsigned c = 0; c < 5; c++) {
        static const u32 others[] = {T8140, T6040, T6041, T8142, T6050};
        reset(others[c], 0);
        assert(!nvme_ans_cold_reset());
    }
    /* The chip alone picks nothing: a T8132 whose payload tree names another type, or no tree. */
    reset(T8132, 0);
    strcpy(payload_ans_compatible, "apple,t8140-nvme-ans2");
    assert(!nvme_ans_cold_reset());
    reset(T8132, 0);
    payload_loaded = false;
    assert(!nvme_ans_cold_reset());
    /* An ADT ANS node that names the type is enough, on any chip, without a payload tree. */
    reset(0x9999, 0);
    payload_loaded = false;
    adt_ans_compatible = "apple,t8132-nvme-ans2";
    assert(nvme_ans_cold_reset());
    return 0;
}
'''
    binary = tmp_path / "nvme-ans-restart"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
         "-Wno-unused-variable", "-Wno-unused-function", "-Wno-format", "-x", "c", "-", "-o",
         str(binary)],
        input=harness, text=True, check=True,
    )
    subprocess.run([str(binary)], check=True)


def test_wdt_boot_watchdog_shorten(tmp_path):
    source = (ROOT / "src/wdt.c").read_text()
    body = source[source.index("#define WDT_COUNT"):]
    body = body.replace("void wdt_disable(void)", "static void real_wdt_disable(void)")
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(x) (1u << (x))
#define T8140 0x8140
#define T6040 0x6040
#define WDT_TRIAL_SECONDS 178
#define WDT_BOOT_SECONDS 178
#define WDT_NVME_RESTART_SECONDS 20
#define ADT_GETPROP(a,n,k,v) (*(v)=adt_version,0)
#define sysop(x) ((void)0)
struct wdt_guard {
    bool borrowed;
    u64 base;
    u32 ctl, count, alarm;
};
static void dc_cvac_range(const void *p, size_t n) { (void)p; (void)n; }
static u32 adt_version = 2, regs[12], secondary_value, reconfig_value;
static u64 primary = 0x1000, primary_size = 0x4000, secondary_size = 4, reconfig_size = 4;
static bool has_simple_reconfig;
static unsigned disables;
static int adt_dummy;
static void *adt = &adt_dummy;
static void real_wdt_disable(void);
static void wdt_disable(void) { disables++; real_wdt_disable(); }
static int adt_path_offset_trace(void *a, const char *p, int *trace) { (void)a; (void)p; (void)trace; return 1; }
static const void *adt_getprop(void *a, int node, const char *key, u32 *len)
{
    (void)a; (void)node; (void)len;
    if (!strcmp(key, "simple-reconfig-wdog-support"))
        return has_simple_reconfig ? (const void *)1 : NULL;
    return NULL;
}
static int adt_get_reg(void *a, int *p, const char *key, int i, u64 *base, u64 *size)
{
    (void)a; (void)p; (void)key;
    if (i == 0) { *base = primary; if (size) *size = primary_size; return 0; }
    if (i == 2) { *base = 0x2000; if (size) *size = secondary_size; return 0; }
    if (i == 3) { *base = 0x3000; if (size) *size = reconfig_size; return 0; }
    return -1;
}
static u32 read32(u64 addr)
{
    if (addr == 0x2000) return secondary_value;
    if (addr == 0x3000) return reconfig_value;
    return regs[(addr - primary) / 4];
}
static void write32(u64 addr, u32 value)
{
    if (addr == 0x2000) { secondary_value = value; return; }
    if (addr == 0x3000) { reconfig_value = value; return; }
    regs[(addr - primary) / 4] = value;
}
''' + body + r'''
int main(void)
{
    /* Disarmed: shortening is refused. */
    assert(wdt_boot_watchdog_shorten(WDT_NVME_RESTART_SECONDS) == -1);
    assert(!wdt_boot_watchdog_armed());
    assert(wdt_boot_watchdog_seconds() == 0);

    /* Armed: invalid periods are refused without disarming. */
    assert(wdt_arm_boot() == 0);
    assert(wdt_boot_watchdog_armed());
    assert(wdt_boot_watchdog_seconds() == WDT_BOOT_SECONDS);
    assert(wdt_boot_watchdog_shorten(0) == -1);
    assert(wdt_boot_watchdog_shorten(WDT_BOOT_SECONDS) == -1);
    assert(wdt_boot_watchdog_shorten(WDT_BOOT_SECONDS + 1) == -1);
    assert(wdt_boot_watchdog_armed());
    assert(wdt_boot_watchdog_seconds() == WDT_BOOT_SECONDS);
    assert(regs[WDT_ALARM / 4] == WDT_BOOT_SECONDS * 24000000u);

    /* Shortening arms the shorter period and keeps it the boot watchdog (host sync disarms it). */
    assert(wdt_boot_watchdog_shorten(WDT_NVME_RESTART_SECONDS) == 0);
    assert(wdt_boot_watchdog_armed());
    assert(wdt_boot_watchdog_seconds() == WDT_NVME_RESTART_SECONDS);
    assert(regs[WDT_ALARM / 4] == WDT_NVME_RESTART_SECONDS * 24000000u);
    assert(regs[WDT_CTL / 4] & WDT_CTL_RESET_EN);

    wdt_host_attached();
    assert(!wdt_boot_watchdog_armed());
    assert(wdt_boot_watchdog_seconds() == 0);
    assert(disables == 1);
    return 0;
}
'''
    binary = tmp_path / "wdt-shorten"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-Wno-format", "-x", "c", "-", "-o", str(binary)],
        input=harness, text=True, check=True,
    )
    subprocess.run([str(binary)], check=True)


def _extract_fn(source, signature):
    start = source.index(signature)
    depth = 0
    for i in range(source.index("{", start), len(source)):
        depth += {"{": 1, "}": -1}.get(source[i], 0)
        if depth == 0:
            return source[start:i + 1]
    raise AssertionError(signature)


def test_run_actions_proxy_fallback_single_deadline(tmp_path):
    """ESP Stage 2 and Stage 1 print one deadline matching the armed boot watchdog."""
    main_src = (ROOT / "src/main.c").read_text()
    fallback_src = (ROOT / "src/proxy_fallback.c").read_text()
    wdt_src = (ROOT / "src/wdt.c").read_text()
    explain_fn = _extract_fn(main_src, "static void stage1_explain_failure(const char *file)")
    reboot_fn = _extract_fn(main_src, "static void reboot_without_next_stage(void)")
    run_actions_fn = _extract_fn(main_src, "void run_actions(void)")
    fallback_fn = _extract_fn(fallback_src, "bool proxy_fallback(const char *why)")
    wdt_parts = ["static bool wdt_boot_armed;", "static unsigned wdt_boot_seconds;",
                 "static bool wdt_host_seen;"]
    for sig in ("int wdt_arm_seconds(unsigned seconds)", "int wdt_arm_trial(void)",
                "int wdt_arm_boot(void)", "bool wdt_boot_watchdog_armed(void)",
                "unsigned wdt_boot_watchdog_seconds(void)",
                "int wdt_boot_watchdog_shorten(unsigned seconds)",
                "void wdt_disarm_boot(void)", "bool wdt_host_was_attached(void)",
                "void wdt_host_attached(void)"):
        wdt_parts.append(_extract_fn(wdt_src, sig))

    harness = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint32_t u32;
#include "stage1_proxy.c"
#define STAGE1_PROXY_REQUEST_MS 15000
#define STAGE1_RECOVERY_WINDOW_MS 10000
#define PROXY_FALLBACK_HOST_MS 15000
#define WDT_TRIAL_SECONDS 178
#define WDT_BOOT_SECONDS 178
#define WDT_NVME_RESTART_SECONDS 20
#define T8140 0x8140
#define panic(...) assert(!"panic")
static struct { void *entry; } next_stage;
static void *adt;
static int chip_id;
static bool stage1_chained, stage1_window_done;
static enum stage1_proxy_result stage1_window_result = STAGE1_PROXY_TIMEOUT;
static void stage1_run_host_proxy(void) { assert(!"stage1_run_host_proxy"); }
static unsigned armed_seconds, arm_calls;
static bool opt_nvme_failed, opt_stage1_target, opt_shorten_fails;
static jmp_buf done_jmp;
static void fb_set_active(bool on) { (void)on; }
static void mdelay(int ms) { (void)ms; }
static void usb_init(void) {}
static void usb_iodev_init(void) {}
static bool aura_debug_enabled(void) { return false; }
static bool aura_trial_enabled(void) { return false; }
static bool aura_proxy_enabled(void) { return false; }
static bool usb_cdc_ready(void) { return true; }
static bool usb_cdc_owns_carrier(void) { return true; }
static bool secboot_enforcing(void) { return false; }
static bool secboot_host_proxy_allowed(void) { return true; }
static bool secboot_unrequested_proxy_allowed(void) { return true; }
static unsigned stage1_config_window_ms(void) { return 0; }
static const char *stage1_config_target(void)
{
    return opt_stage1_target ? "uuid;aurora/stage2.bin" : NULL;
}
static int pmu_read_boot_record(unsigned char *counts, unsigned char *stage)
{
    *counts = 0;
    *stage = 0x10;
    return 0;
}
static enum stage1_proxy_result uartproxy_wait_stage1(unsigned ms)
{
    (void)ms;
    return STAGE1_PROXY_TIMEOUT;
}
static bool uartproxy_wait_host(unsigned ms) { (void)ms; return false; }
static int payload_run(void) { return -1; }
static bool nvme_io_failed(void) { return opt_nvme_failed; }
static void wdt_disable(void) {}
static int wdt_arm(unsigned seconds)
{
    arm_calls++;
    if (opt_shorten_fails && seconds == WDT_NVME_RESTART_SECONDS)
        return -1;
    armed_seconds = seconds;
    return 0;
}
__attribute__((noreturn)) static void flush_and_reboot(void) { assert(!"reboot"); }
static void uartproxy_run(void *x) { (void)x; longjmp(done_jmp, 1); }
''' + "\n".join(wdt_parts) + "\n" + fallback_fn + "\n" + explain_fn + "\n" + reboot_fn + "\n" + run_actions_fn + r'''
int main(int argc, char **argv)
{
    opt_nvme_failed = atoi(argv[1]);
    opt_stage1_target = atoi(argv[2]);
    opt_shorten_fails = atoi(argv[3]);
    assert(wdt_arm_boot() == 0);
    if (!setjmp(done_jmp))
        run_actions();
    printf("RESULT armed=%u wdt_s=%u calls=%u\n", armed_seconds, wdt_boot_watchdog_seconds(),
           arm_calls);
    return 0;
}
'''
    src = tmp_path / "deadline.c"
    src.write_text(harness)

    for label, flags, cases in (
        (
            "esp",
            ["-DESP_STAGE2"],
            [(1, 0, 0, 20, 2), (0, 0, 0, 178, 1), (1, 0, 1, 178, 3)],
        ),
        (
            "stage1",
            ["-DSTAGE1"],
            # Shipped Stage 1 stays unchanged: never shortens the armed boot watchdog.
            [(1, 1, 0, 178, 1), (0, 1, 0, 178, 1), (1, 1, 1, 178, 1)],
        ),
        (
            "dev",
            [],
            [(1, 1, 0, 20, 2), (0, 1, 0, 178, 1), (1, 1, 1, 178, 3)],
        ),
    ):
        exe = tmp_path / f"deadline-{label}"
        subprocess.run(
            [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
             "-Wno-unused-parameter", "-Wno-unused-variable", "-DCHAINLOADING",
             "-I", str(ROOT / "src"), *flags, str(src), "-o", str(exe)],
            check=True,
        )
        # (nvme_failed, stage1_target, shorten_fails, want_s, want_calls)
        for nvme_failed, s1_target, shorten_fails, want_s, want_calls in cases:
            out = subprocess.run(
                [str(exe), str(nvme_failed), str(s1_target), str(shorten_fails)],
                check=True, capture_output=True, text=True,
            ).stdout
            assert out.count("restarts by itself within ") == 1, out
            assert f"within {want_s} s to try again." in out, out
            other_s = 178 if want_s == 20 else 20
            assert f"within {other_s} s" not in out, out
            assert out.strip().splitlines()[-1] == (
                f"RESULT armed={want_s} wdt_s={want_s} calls={want_calls}"
            ), out
