# SPDX-License-Identifier: GPL-2.0-only
"""Stage 1's boot watchdog: a plain boot that stops in Stage 1 or early Stage 2 must reset itself.

Ways it can fail, and the check for each:
1. A plain Stage 1 boot leaves every watchdog off (the 11-08/11-09 M2 hangs): main.c must arm it
   after disarming iBoot's, in Stage 1 builds only.
2. Stage 2 (ESP_STAGE2) leaves it armed into U-Boot/GRUB, whose menus may wait for a person
   indefinitely: it re-arms it at its start (plain, non-debug, non-BRINGUP boots only) and must
   disarm it before it vectors to the next stage.
3. A host that attaches gets reset under it: the first synced window or proxy request disarms it.
4. A host attach disarms something else: a trial watchdog or one a host armed (P_WDT_ARM) stays.
5. Arming on a layout it cannot drive: wdt_arm()'s ADT checks refuse, nothing is written.
6. A bounded host window outlives the watchdog: both windows must be shorter than the period.
"""
import re
import subprocess
from pathlib import Path

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


def harness(main_body, extra_source=''):
    source = (ROOT / 'src/wdt.c').read_text()
    body = source[source.index('#define WDT_COUNT'):]
    # Replace wdt_disable with a counting wrapper by renaming the real one.
    body = body.replace('void wdt_disable(void)', 'static void real_wdt_disable(void)')
    return r'''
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
#define ADT_GETPROP(a,n,k,v) (*(v)=adt_version,0)
#define sysop(x) ((void)0)
struct wdt_guard {
    bool borrowed;
    u64 base;
    u32 ctl, count, alarm;
};
static void dc_cvac_range(const void *p, size_t n)
{ (void)p; (void)n; }
static u32 chip_id = 0x8112, adt_version = 2, regs[12], secondary_value, reconfig_value;
static u64 primary = 0x1000, primary_size = 0x4000, secondary_size = 4, reconfig_size = 4;
static bool has_simple_reconfig;
static unsigned writes, disables;
static int adt_dummy;
static void *adt = &adt_dummy;
static void real_wdt_disable(void);
static void wdt_disable(void)
{
    disables++;
    real_wdt_disable();
}
static int adt_path_offset_trace(void *a, const char *p, int *trace)
{ (void)a; (void)p; (void)trace; return 1; }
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
    if (i == 0) {
        *base = primary;
        if (size) *size = primary_size;
        return 0;
    }
    if (i == 2) {
        *base = 0x2000;
        if (size) *size = secondary_size;
        return 0;
    }
    if (i == 3) {
        *base = 0x3000;
        if (size) *size = reconfig_size;
        return 0;
    }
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
    if (addr == 0x2000) {
        secondary_value = value;
        writes++;
        return;
    }
    if (addr == 0x3000) {
        reconfig_value = value;
        writes++;
        return;
    }
    if (addr == primary + 0x2c)
        value &= ~2u; /* WD2 IRQ_STATUS is write-1-to-clear */
    regs[(addr - primary) / 4] = value;
    writes++;
}
''' + body + extra_source + '\nint main(void)\n{\n' + main_body + '\n    return 0;\n}\n'


def run(tmp_path, body, extra_source='', flags=()):
    binary = tmp_path / 'wdt-boot'
    subprocess.run(host_cc() + ['-std=c11', '-Wall', '-Wextra', '-fsanitize=address,undefined',
                    *flags, '-x', 'c', '-', '-o', str(binary)],
                   input=harness(body, extra_source), text=True,
                   check=True)
    subprocess.run([str(binary)], check=True)


def test_boot_watchdog_arms_on_any_v2_chip_and_a_host_disarms_it(tmp_path):
    run(tmp_path, r'''
    /* T8112 (M2) is neither T8140 nor T6040: the boot watchdog must still arm */
    assert(wdt_arm_boot() == 0);
    assert(regs[WDT_ALARM/4] == 4272000000U && regs[WDT_CTL/4] == 4 && regs[WDT_COUNT/4] == 0);
    disables = 0;
    wdt_host_attached();
    assert(disables == 1 && regs[WDT_CTL/4] == 0);
    /* once only: later requests leave whatever the host does alone */
    wdt_host_attached();
    assert(disables == 1);
    /* a host-armed watchdog survives further requests */
    chip_id = T8140;
    assert(wdt_arm_seconds(30) == 0);
    wdt_host_attached();
    assert(disables == 1 && regs[WDT_CTL/4] == 4);
    /* T6040 shape: wdt-version 2 with simple-reconfig-wdog-support stays on WD1 */
    chip_id = T6040;
    adt_version = 2;
    has_simple_reconfig = true;
    regs[WDT_WD2_CTL/4] = 0;
    reconfig_value = 0x55u;
    assert(wdt_arm_boot() == 0);
    assert(regs[WDT_ALARM/4] == 4272000000U && regs[WDT_CTL/4] == 4);
    assert(regs[WDT_WD2_CTL/4] == 0 && reconfig_value == 0x55u);
    disables = 0;
    wdt_host_attached();
    assert(disables == 1 && regs[WDT_CTL/4] == 0);
''')


@pytest.mark.parametrize('stage2', [False, True], ids=['stage1', 'stage2'])
def test_boot_watchdog_arms_wd2_on_v3_simple_reconfig_and_host_disarms_it(tmp_path, stage2):
    run(tmp_path, r'''
    adt_version = 3;
    has_simple_reconfig = true;
    assert(wdt_arm_boot() == 0);
    assert(regs[WDT_WD2_BARK/4] == 4272000000U && regs[WDT_WD2_CTL/4] == 1);
    assert((reconfig_value & 0x30u) == 0x10u);
    disables = 0;
    wdt_host_attached();
    assert(disables == 1 && regs[WDT_WD2_CTL/4] == 0);
#ifdef ESP_STAGE2
    assert((reconfig_value & 0x30u) == 0 && regs[WDT_WD2_BARK/4] == 0xffffffffu);
#else
    assert((reconfig_value & 0x30u) == 0x10u && regs[WDT_WD2_BARK/4] == 4272000000U);
#endif
''', flags=['-DESP_STAGE2'] if stage2 else [])


def test_trial_watchdog_is_not_disarmed_by_a_host(tmp_path):
    run(tmp_path, r'''
    assert(wdt_arm_boot() == 0);
    assert(wdt_arm_trial() == 0);
    disables = 0;
    wdt_host_attached();
    assert(disables == 0 && regs[WDT_CTL/4] == 4);
''')


def test_boot_watchdog_refuses_layouts_it_cannot_drive(tmp_path):
    run(tmp_path, r'''
    adt_version = 3;
    has_simple_reconfig = false;
    writes = disables = 0;
    assert(wdt_arm_boot() == -1 && writes == 0);
    wdt_host_attached();
    assert(disables == 0);
    adt_version = 2;
    secondary_value = 1;
    assert(wdt_arm_boot() == -1 && writes == 0);
''')


def function_body(source, signature):
    start = source.index(signature)
    depth = 0
    for i in range(source.index('{', start), len(source)):
        depth += {'{': 1, '}': -1}.get(source[i], 0)
        if depth == 0:
            return source[start:i + 1]
    raise AssertionError(signature)


@pytest.mark.parametrize('flags', [
    (), ('CHAINLOADING', 'STAGE1'), ('CHAINLOADING', 'ESP_STAGE2'),
    ('BRINGUP',), ('CHAINLOADING', 'STAGE1', 'BRINGUP'),
    ('CHAINLOADING', 'ESP_STAGE2', 'BRINGUP'),
])
def test_boot_paths_keep_the_watchdog_until_handoff(tmp_path, flags):
    """Run main's real T8152 and generic paths, including proxy attach and trial handoff."""
    source = (ROOT / 'src/main.c').read_text()
    stubs = r'''
#include <setjmp.h>
#define T8152 0x8152
#define mrs(reg) 4UL
#define panic(...) assert(!"panic")
static const char *aura_version = "test";
static u32 board_id;
static bool trial, debug, proxy;
static bool aura_trial_enabled(void) { return trial; }
static bool aura_debug_enabled(void) { return debug; }
static bool aura_proxy_enabled(void) { return proxy; }
static bool secboot_host_proxy_allowed(void) { return true; }
static bool secboot_unrequested_proxy_allowed(void) { return true; }
static bool kboot_hibernate_resume_boot(void) { return false; }
static bool supports_gxf(void) { return false; }
static bool smp_has_pending_calls(void) { return false; }
static int mcc_init(void) { return 0; }
static int smp_init(void) { return 0; }
static int pmgr_init(void) { return 0; }
static bool nvme_shutdown(void) { return true; }
static int kboot_reserve_usb_dma(void) { return 0; }
#define DCP_SLEEP_IF_EXTERNAL 0
static int display_shutdown(int mode) { (void)mode; return 0; }
static void fb_set_active(bool active) { (void)active; }
static bool proxy_fallback(const char *why) { (void)why; return false; }
static const char *stage1_config_target(void) { return NULL; }
static void stage1_explain_failure(const char *file) { (void)file; }
static void reboot_without_next_stage(void) { assert(!"unexpected reboot"); }
static void mdelay(int ms) { (void)ms; }
static bool aic_init(void) { return true; }
#define NOOP(name) static void name(void) {}
NOOP(firmware_init) NOOP(heapblock_init) NOOP(mmu_init) NOOP(mmu_shutdown)
NOOP(gxf_init) NOOP(debugport_powerup) NOOP(debugport_check)
NOOP(t8152_usb_prep) NOOP(t8152_n1_power)
NOOP(t8152_sdreader_power) NOOP(t8152_pcie_prep) NOOP(tps6598x_enable_debugusb)
NOOP(cpufreq_fixup) NOOP(stage1_read_boot_record) NOOP(pmu_clear_panic_counter)
NOOP(usb_cdc_cleanup) NOOP(exception_shutdown) NOOP(usb_iodev_shutdown)
NOOP(stage1_log_flush)

static struct {
    void (*entry)(u64, u64, u64, u64, u64);
    u64 args[5];
} next_stage;
static jmp_buf handoff;
static bool boot_expected;
static unsigned payloads, proxies;
static int payload_run(void)
{
    payloads++;
    assert(wdt_boot_watchdog_armed() == boot_expected);
    assert(regs[WDT_CTL/4] == (trial || boot_expected ? 4u : 0u));
    if (trial || boot_expected)
        assert(regs[WDT_ALARM/4] == 4272000000U);
    return 0;
}
static int uartproxy_run(void *start)
{
    (void)start;
    proxies++;
    assert(wdt_boot_watchdog_armed() == boot_expected);
    wdt_host_attached();
    assert(!wdt_boot_watchdog_armed());
    assert(regs[WDT_CTL/4] == (trial ? 4u : 0u));
    return 0;
}
static void run_actions(void)
{
    if (proxy)
        uartproxy_run(NULL);
    else
        payload_run();
}
static void flush_and_reboot(void) { assert(!"unexpected reboot"); }
static void entered(u64 a, u64 b, u64 c, u64 d, u64 e)
{
    (void)a; (void)b; (void)c; (void)d; (void)e;
    bool expected = trial;
#if !defined(CHAINLOADING) || !defined(ESP_STAGE2)
    expected |= boot_expected && !proxy;
#endif
    assert(regs[WDT_CTL/4] == (expected ? 4u : 0u));
    longjmp(handoff, 1);
}
'''
    functions = '\n'.join(function_body(source, signature) for signature in (
        'static void watchdog_init(void)', 'static void t8152_debugport_check(void)',
        'static void t8152_run_proxy(void)', 'void aura_main(void)',
    ))
    run(tmp_path, r'''
    for (unsigned chip = 0; chip < 2; chip++)
    for (unsigned mode = 0; mode < 8; mode++) {
        chip_id = chip ? T8152 : 0x8112;
        trial = mode & 1;
        debug = mode & 2;
        proxy = mode & 4;
        boot_expected = false;
#if defined(CHAINLOADING) && !defined(ESP_STAGE2)
        boot_expected = !trial;
#elif defined(CHAINLOADING) && !defined(BRINGUP)
        boot_expected = !trial && !debug;
#endif
        /* Firmware left both watchdogs running. */
        regs[WDT_CTL/4] = 4;
        secondary_value = 1;
        payloads = proxies = 0;
        next_stage.entry = entered;
        if (!setjmp(handoff))
            aura_main();
        assert(payloads == !proxy && proxies == proxy);
        assert(secondary_value == 0);
    }
''', stubs + functions, ['-D' + flag for flag in flags])


def test_stage1_arms_it_after_disarming_iboot():
    source = (ROOT / 'src/main.c').read_text()
    body = function_body(source, 'static void watchdog_init(void)')
    main = function_body(source, 'void aura_main(void)')
    assert main.index('watchdog_init();') < main.index('run_actions();')
    disable = body.index('wdt_disable();')
    arm = body.index('wdt_arm_boot()')
    assert disable < arm
    guard = body.rindex('#if', 0, arm)
    assert re.match(r'#if defined\(CHAINLOADING\) && !defined\(ESP_STAGE2\)', body[guard:])
    assert body.index('#elif', guard) > arm


def test_esp_stage2_runs_it_until_the_hand_off_only():
    source = (ROOT / 'src/main.c').read_text()
    init = function_body(source, 'static void watchdog_init(void)')
    body = function_body(source, 'void aura_main(void)')
    first = init.index('wdt_arm_boot()')
    arm = init.index('wdt_arm_boot()', first + 1)
    assert init.count('wdt_arm_boot()') == 2
    # the second arm: ESP Stage 2, not BRINGUP, not a trial or a debug boot, before any device work
    guard = init.rindex('#elif', 0, arm)
    assert init[guard:init.index('\n', guard)] == '#elif defined(CHAINLOADING) && !defined(BRINGUP)'
    assert init.index('#if defined(CHAINLOADING) && !defined(ESP_STAGE2)') < guard
    line = init[init.rindex('\n', 0, arm):arm]
    assert '!aura_trial_enabled() && !aura_debug_enabled()' in line
    assert body.index('watchdog_init();') < body.index('pmgr_init()') < body.index('run_actions();')
    # the hand-off disarms only the boot watchdog, in ESP Stage 2 builds, before vectoring
    disarm = body.index('wdt_disarm_boot();')
    assert body.count('wdt_disarm_boot();') == 1
    assert body.rindex('#if defined(CHAINLOADING) && defined(ESP_STAGE2)', 0, disarm) > \
        body.index('mmu_shutdown();')
    assert disarm < body.index('next_stage.entry(')
    wdt = (ROOT / 'src/wdt.c').read_text()
    fn = function_body(wdt, 'void wdt_disarm_boot(void)')
    assert fn.index('if (!wdt_boot_armed)') < fn.index('wdt_boot_armed = false;') < \
        fn.index('wdt_disable();')


def test_a_host_disarms_it_as_soon_as_it_is_seen():
    proxy = (ROOT / 'src/uartproxy.c').read_text()
    run_body = function_body(proxy, 'int uartproxy_run(struct uartproxy_msg_start *start)')
    checked = run_body.index('!= request.checksum')
    assert checked < run_body.index('wdt_host_attached();') < run_body.index('switch (request.type)')
    wait = function_body(proxy, 'enum stage1_proxy_result uartproxy_wait_stage1(')
    assert wait.count('wdt_host_attached();') == 2


def test_host_windows_are_shorter_than_the_watchdog():
    config = (ROOT / 'src/stage1_config.h').read_text()
    header = (ROOT / 'src/wdt.h').read_text()
    period = int(re.search(r'#define WDT_BOOT_SECONDS (\d+)', header).group(1))
    for name in ('STAGE1_PROXY_REQUEST_MS', 'STAGE1_RECOVERY_WINDOW_MS'):
        ms = int(re.search(r'#define %s (\d+)' % name, config).group(1))
        assert ms < period * 1000 // 2, name
    # a Stage 1 config window (stage1_config.c caps window_ms) runs under it as well
    cap = int(re.search(r'config\.window_ms > (\d+)', (ROOT / 'src/stage1_config.c').read_text()).group(1))
    assert cap < period * 1000 - 30_000
