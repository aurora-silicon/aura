"""The payload-load P-cluster raise and the restore of firmware's state, on every chip's table.

cpufreq_payload_boost() raises each P cluster whose table holds a state above firmware's to that
state while payloads load and puts firmware's state back after. The boost code, the ladder check
and every chip's cluster table are the production ones; the register and the ADT are modelled.
"""
from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


def section(source, first, last):
    start = source.index(first)
    return source[start:source.index(last, start)]


def defines(source, code, prefix):
    names = set(re.findall(r'\b' + prefix + r'[A-Z0-9_]*\b', code))
    return '\n'.join(re.search(r'^#define ' + name + r'\s+[^\n]+', source, re.M)[0]
                     for name in sorted(names) if re.search(r'^#define ' + name + r'\s', source, re.M))


def test_payload_boost(tmp_path):
    source = (ROOT / 'src/cpufreq.c').read_text()
    cluster = section(source, 'struct cluster_t {', '};') + '};'
    tables = section(source, 'static const struct cluster_t s5l8960x_clusters[]',
                     'const struct cluster_t *cpufreq_get_clusters(void)')
    ladder = section(source, 'struct cluster_ladder {', 'static bool cluster_failed[')
    boost = section(source, '/*\n * Loading payloads', 'int cpufreq_init(void)')
    code = tables + ladder + boost
    macros = defines(source, code, 'CLUSTER_') + '\n' + defines(source, code, 'PMGR_VOLTAGE_CTL_OFF_')
    program = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "soc.h"
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (UINT64_C(1) << (n))
#define GENMASK(h, l) ((UINT64_MAX << (l)) & (UINT64_MAX >> (63 - (h))))
#define FIELD_GET(mask, value) (((value) & (mask)) >> __builtin_ctzll(mask))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ADT_GETPROP(adt, node, name, val) (state0_set ? (*(val) = state0_val, (int)sizeof(state0_val)) : -1)
''' + macros + '\n' + cluster + r'''
static u32 chip_id;
static void *adt;

/* The PMGR ladder: `ladder` entries, in Hz, for every cluster's property. */
static unsigned ladder = 17;
static bool state0_set;
static u32 state0_val = 1;
static u32 opps[64];
static int adt_path_offset(void *tree, const char *path)
{ (void)tree; return strcmp(path, "/arm-io/pmgr") ? -1 : 1; }
static const void *adt_getprop(void *tree, int node, const char *name, u32 *len)
{
    (void)tree; (void)node;
    if (!strncmp(name, "cpu-perf-state0-index", 21))
        return state0_set ? &state0_val : NULL;
    if (!ladder)
        return NULL;
    assert(!strncmp(name, "voltage-states", 14));
    *len = ladder * 8;
    return opps;
}

/* Each cluster's request register: the P-state firmware left, and PS2 above it. */
static u64 regs[8];
static unsigned calls, last_state, last_ps2, last_cluster;
static bool fail, busy, ps2_chip, checked_chip, adt_mismatch;
static const struct cluster_t *chip_clusters(void);
static unsigned cluster_index(const struct cluster_t *c) { return c - chip_clusters(); }
static bool has_ps2(void) { return ps2_chip; }
static bool requests_checked(void) { return checked_chip; }
static bool cluster_matches_adt(const struct cluster_t *c) { (void)c; return !adt_mismatch; }
static u32 pstate_reg_to_pstate(u64 value) { return FIELD_GET(CLUSTER_PSTATE_DESIRED1, value); }
static u64 read64(u64 addr)
{
    for (const struct cluster_t *c = chip_clusters(); c->base; c++)
        if (addr == c->base + CLUSTER_PSTATE)
            return regs[cluster_index(c)];
    assert(0);
}
static int poll64(u64 addr, u64 mask, u64 value, u32 timeout)
{ (void)addr; (void)mask; (void)value; (void)timeout; return busy ? -1 : 0; }
static int set_pstate_ps2(const struct cluster_t *c, u32 state, u32 ps2)
{
    calls++; last_state = state; last_ps2 = ps2; last_cluster = cluster_index(c);
    if (fail)
        return -1;
    regs[last_cluster] = (regs[last_cluster] & ~CLUSTER_PSTATE_DESIRED1) | state;
    return 0;
}
''' + code + r'''
static void machine(u32 chip, bool ps2, bool checked)
{
    chip_id = chip; ps2_chip = ps2; checked_chip = checked;
    calls = 0; fail = busy = adt_mismatch = false; ladder = 17;
    state0_set = false; state0_val = 1;
    memset(boost, 0, sizeof(boost));
    memset(regs, 0, sizeof(regs));
}
static void inherit(unsigned cluster, u32 state, u32 ps2)
{ regs[cluster] = state | ((u64)ps2 << __builtin_ctzll(CLUSTER_PSTATE_DESIRED2)); }

int main(void)
{
    for (unsigned i = 0; i < ARRAY_SIZE(opps) / 2; i++)
        opps[2 * i] = 600000000 + i * 100000000;

    /* T8140: the P cluster (index 1) is held at P8; its E cluster keeps firmware's state. */
    machine(T8140, false, true);
    inherit(0, 3, 0); inherit(1, 5, 0);
    cpufreq_payload_boost(true); assert(calls == 1 && last_cluster == 1 && last_state == 8);
    cpufreq_payload_boost(true); assert(calls == 1);
    cpufreq_payload_boost(false); assert(calls == 2 && last_cluster == 1 && last_state == 5);
    cpufreq_payload_boost(false); assert(calls == 2);
    assert(pstate_reg_to_pstate(regs[0]) == 3);
    inherit(1, 3, 0); fail = true;
    cpufreq_payload_boost(true); assert(calls == 3 && last_state == 8);
    fail = false; cpufreq_payload_boost(false); assert(calls == 4 && last_state == 3);

    /* A failed restore keeps firmware's state: the next raise does not save P8 as inherited,
     * and the next restore tries the original state again. */
    inherit(1, 4, 0);
    cpufreq_payload_boost(true); assert(calls == 5 && last_state == 8);
    fail = true; cpufreq_payload_boost(false); assert(calls == 6 && last_state == 4);
    fail = false; cpufreq_payload_boost(true); assert(calls == 6);
    cpufreq_payload_boost(false); assert(calls == 7 && last_state == 4);
    cpufreq_payload_boost(false); assert(calls == 7);

    /* The hold state must be on the ADT's ladder for the cluster, and so must the inherited one. */
    inherit(1, 2, 0); ladder = 7; cpufreq_payload_boost(true); assert(calls == 7);
    ladder = 0; cpufreq_payload_boost(true); assert(calls == 7);
    ladder = 17; inherit(1, 0, 0); cpufreq_payload_boost(true); assert(calls == 7);
    inherit(1, 18, 0); cpufreq_payload_boost(true); assert(calls == 7);
    cpufreq_payload_boost(false); assert(calls == 7);
    inherit(1, 17, 0); cpufreq_payload_boost(true); assert(calls == 7); /* already above P8 */
    inherit(1, 7, 0); cpufreq_payload_boost(true); assert(calls == 8 && last_state == 8);
    cpufreq_payload_boost(false); assert(calls == 9 && last_state == 7);

    /* Custom cpu-perf-state0-index: valid state0=2, state0=0 rejected, and u32 overflow rejected. */
    state0_set = true; state0_val = 2;
    inherit(1, 1, 0); cpufreq_payload_boost(true); assert(calls == 9); /* inherited below state0 */
    inherit(1, 2, 0); ladder = 6; cpufreq_payload_boost(true); assert(calls == 9); /* max=7 < 8 */
    ladder = 7; cpufreq_payload_boost(true); assert(calls == 10 && last_state == 8); /* max=8 */
    cpufreq_payload_boost(false); assert(calls == 11 && last_state == 2);
    state0_val = 0; cpufreq_payload_boost(true); assert(calls == 11);
    state0_val = UINT32_MAX; ladder = 2; cpufreq_payload_boost(true); assert(calls == 11);
    state0_set = false; ladder = 17;

    /* Multiple sequential boost/unboost cycles (display/FB, payload scan, boot storage). */
    inherit(1, 2, 0);
    for (unsigned cycle = 0; cycle < 3; cycle++) {
        unsigned base_calls = calls;
        cpufreq_payload_boost(true);
        assert(calls == base_calls + 1 && last_state == 8 && pstate_reg_to_pstate(regs[1]) == 8);
        cpufreq_payload_boost(false);
        assert(calls == base_calls + 2 && last_state == 2 && pstate_reg_to_pstate(regs[1]) == 2);
    }

    /* Not touched: a busy cluster, or one the ADT does not place where the table does. */
    unsigned saved_calls = calls;
    busy = true; cpufreq_payload_boost(true); assert(calls == saved_calls);
    busy = false; adt_mismatch = true; cpufreq_payload_boost(true); assert(calls == saved_calls);

    /* T8142: PCPU0 default_pstate=10; no-op at firmware handoff P10, raises and restores below it. */
    machine(T8142, false, true);
    inherit(0, 2, 0); inherit(1, 10, 0);
    cpufreq_payload_boost(true); assert(!calls);
    inherit(1, 4, 0);
    cpufreq_payload_boost(true); assert(calls == 1 && last_cluster == 1 && last_state == 10);
    cpufreq_payload_boost(false); assert(calls == 2 && last_cluster == 1 && last_state == 4);
    assert(pstate_reg_to_pstate(regs[0]) == 2);

    /* T6000, by its own table (no ADT ladder named): both P clusters, PS2 left as found. */
    machine(T6000, true, false);
    inherit(0, 2, 2); inherit(1, 3, 9); inherit(2, 1, 4);
    cpufreq_payload_boost(true);
    assert(calls == 2 && last_cluster == 2 && last_state == 7 && last_ps2 == 4);
    assert(pstate_reg_to_pstate(regs[0]) == 2 && pstate_reg_to_pstate(regs[1]) == 7);
    cpufreq_payload_boost(false);
    assert(calls == 4 && last_cluster == 2 && last_state == 1 && last_ps2 == 4);
    assert(pstate_reg_to_pstate(regs[1]) == 3 && pstate_reg_to_pstate(regs[2]) == 1);

    /* All M1/M2/M3 chips with voltage_ctl==0 raise P clusters to default_pstate and restore. */
    const struct { u32 chip; bool ps2; u32 target; unsigned pclusters; } m_chips[] = {
        {T8103, true, 7, 1},  {T6001, true, 7, 2},  {T6002, true, 7, 4},
        {T8112, false, 6, 1}, {T6020, false, 6, 2}, {T6021, false, 6, 2}, {T6022, false, 6, 4},
        {T8122, false, 6, 1}, {T6030, false, 6, 1}, {T6031, false, 6, 2}, {T6032, false, 6, 4},
        {T6034, false, 6, 2},
    };
    for (unsigned i = 0; i < ARRAY_SIZE(m_chips); i++) {
        machine(m_chips[i].chip, m_chips[i].ps2, false);
        for (unsigned c = 0; c < 6; c++)
            inherit(c, 1, 3);
        cpufreq_payload_boost(true);
        assert(calls == m_chips[i].pclusters && last_state == m_chips[i].target);
        cpufreq_payload_boost(false);
        assert(calls == 2 * m_chips[i].pclusters && last_state == 1);
    }

    /* T6040/T6041, T8132 and T8152 keep firmware's state: their tables hold none. */
    const u32 kept[] = {T8132, T6040, T6041, T8152};
    for (unsigned i = 0; i < ARRAY_SIZE(kept); i++) {
        machine(kept[i], false, true);
        inherit(1, 1, 0); inherit(2, 1, 0);
        cpufreq_payload_boost(true); cpufreq_payload_boost(false); assert(!calls);
    }

    /* Before T8103 the table programs PMGR voltage control: no raise ahead of cpufreq_init(). */
    const u32 early[] = {S5L8960X, T7000, T7001, S8000, S8001, S8003, T8010, T8011, T8012, T8015};
    for (unsigned i = 0; i < ARRAY_SIZE(early); i++) {
        machine(early[i], true, false);
        cpufreq_payload_boost(true); cpufreq_payload_boost(false); assert(!calls);
    }

    /* T6050/T6051 and unknown chips have no table: nothing touched. */
    const u32 no_table[] = {T6050, T6051, 0x1234};
    for (unsigned i = 0; i < ARRAY_SIZE(no_table); i++) {
        machine(no_table[i], false, false);
        cpufreq_payload_boost(true); cpufreq_payload_boost(false); assert(!calls);
    }
    puts("payload boost and inherited-state restoration passed");
}
'''
    file = tmp_path / 'boost.c'
    file.write_text(program)
    binary = tmp_path / 'boost'
    subprocess.run([*host_cc(), '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                    '-Wno-missing-field-initializers', '-I', str(ROOT / 'src'), str(file), '-o',
                    str(binary)], check=True)
    subprocess.run([str(binary)], check=True)


def test_checked_pstate_request_waits_and_checks(tmp_path):
    source = (ROOT / 'src/cpufreq.c').read_text()
    start = source.index('static u32 pstate_reg_to_pstate(u64 val)')
    end = source.index('int cpufreq_init_cluster(', start)
    functions = source[start:end]
    names = set(re.findall(r'\bCLUSTER_[A-Z0-9_]+\b', functions))
    macros = '\n'.join(re.search(r'^#define ' + name + r'\s+[^\n]+', source, re.M)[0]
                       for name in sorted(names))
    program = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "soc.h"
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (UINT64_C(1) << (n))
#define GENMASK(h, l) ((UINT64_MAX << (l)) & (UINT64_MAX >> (63 - (h))))
#define FIELD_GET(mask, value) (((value) & (mask)) >> __builtin_ctzll(mask))
#define FIELD_PREP(mask, value) (((u64)(value) << __builtin_ctzll(mask)) & (mask))
struct cluster_t { const char *name; u64 base; bool pcluster; u32 apsc_pstate, default_pstate, voltage_ctl; };
''' + macros + r'''
static u32 chip_id = T8140;
static u64 reg, writes;
static bool busy_before, stuck, refuse;
static u64 read64(u64 addr) { (void)addr; return reg; }
static void write64(u64 addr, u64 value)
{
    (void)addr;
    writes++;
    /* A refused request leaves the desired state where it was. */
    reg = refuse ? (reg & ~CLUSTER_PSTATE_SET) : (value & ~CLUSTER_PSTATE_SET);
    if (stuck)
        reg |= CLUSTER_PSTATE_BUSY;
}
static int poll64(u64 addr, u64 mask, u64 target, u32 timeout)
{
    (void)addr; (void)target; (void)timeout;
    if (busy_before) return -1;
    return (reg & mask) ? -1 : 0;
}
''' + functions + r'''
int main(void)
{
    const struct cluster_t c = {"PCPU", 0x211e00000, true, 0, 0, 0};
    const u32 chips[] = {T8132, T8140, T8142, T6040, T6041, T8152};
    for (unsigned i = 0; i < sizeof(chips) / sizeof(chips[0]); i++) {
        chip_id = chips[i];
        writes = 0;
        busy_before = stuck = refuse = false;
        reg = 1;
        assert(!set_pstate(&c, 8) && writes == 1 && pstate_reg_to_pstate(reg) == 8);
        /* Busy before the request: nothing is written. */
        busy_before = true;
        assert(set_pstate(&c, 1) == -1 && writes == 1);
        busy_before = false;
        /* A request the cluster does not take is reported. */
        refuse = true;
        assert(set_pstate(&c, 2) == -1 && writes == 2 && pstate_reg_to_pstate(reg) == 8);
        refuse = false;
        stuck = true;
        assert(set_pstate(&c, 3) == -1);
    }
    puts("checked P-state request protocol passed");
    return 0;
}
'''
    file = tmp_path / 'request.c'
    file.write_text(program)
    binary = tmp_path / 'request'
    subprocess.run([*host_cc(), '-Wall', '-Wextra', '-Werror', '-Wno-unused-function', '-I',
                    str(ROOT / 'src'), str(file), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)


def test_cpufreq_fixup_behavior(tmp_path):
    source = (ROOT / 'src/cpufreq.c').read_text()
    cluster = section(source, 'struct cluster_t {', '};') + '};'
    fixup_cluster = section(source, 'void cpufreq_fixup_cluster(', 'static const struct cluster_t s5l8960x_clusters[]')
    tables = section(source, 'static const struct cluster_t s5l8960x_clusters[]',
                     'static const struct feat_t s5l8960x_features[]')
    fixup = source[source.index('void cpufreq_fixup(void)'):]
    code = fixup_cluster + tables + fixup
    macros = defines(source, code, 'CLUSTER_') + '\n' + defines(source, code, 'PMGR_VOLTAGE_CTL_OFF_')
    program = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "soc.h"
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (UINT64_C(1) << (n))
#define GENMASK(h, l) ((UINT64_MAX << (l)) & (UINT64_MAX >> (63 - (h))))
enum fw_version { V_UNKNOWN = 0, V13_0 = 1, V13_3 = 2, V13_4 = 3 };
static struct { enum fw_version version; } os_firmware;
''' + macros + '\n' + cluster + r'''
static u32 chip_id;
static u64 regs[4];
static unsigned reads, writes;
static const struct cluster_t *chip_clusters(void);
static unsigned idx_for(u64 addr)
{
    const struct cluster_t *c = chip_clusters();
    for (unsigned i = 0; c && c[i].base; i++)
        if (addr == c[i].base + CLUSTER_PSTATE)
            return i;
    assert(0);
}
static u64 read64(u64 addr) { reads++; return regs[idx_for(addr)]; }
static void write64(u64 addr, u64 val) { writes++; regs[idx_for(addr)] = val; }
''' + code + r'''
int main(void)
{
    /* M1 on <= V13_3: sets UNK_M1 and clears DESIRED2. */
    chip_id = T8103; os_firmware.version = V13_3;
    regs[0] = CLUSTER_PSTATE_DESIRED2 | 5; regs[1] = CLUSTER_PSTATE_UNK_M1 | 7;
    reads = writes = 0;
    cpufreq_fixup();
    assert(reads == 2 && writes == 1);
    assert((regs[0] & CLUSTER_PSTATE_UNK_M1) && !(regs[0] & CLUSTER_PSTATE_DESIRED2));

    /* M2 on <= V13_3: sets UNK_M2 and clears DESIRED2. */
    chip_id = T8112; os_firmware.version = V13_0;
    regs[0] = 3; regs[1] = 6;
    reads = writes = 0;
    cpufreq_fixup();
    assert(reads == 2 && writes == 2);
    assert((regs[0] & CLUSTER_PSTATE_UNK_M2) && (regs[1] & CLUSTER_PSTATE_UNK_M2));

    /* Newer firmware or V_UNKNOWN: never touches MMIO (even on M1/M2 or T6050). */
    const struct { u32 chip; enum fw_version fw; } skip[] = {
        {T8103, V13_4}, {T8103, V_UNKNOWN}, {T8112, V13_4}, {T8140, V13_4}, {T6050, V13_4},
        {T6050, V_UNKNOWN}, {T8140, V13_3},
    };
    for (unsigned i = 0; i < sizeof(skip) / sizeof(skip[0]); i++) {
        chip_id = skip[i].chip; os_firmware.version = skip[i].fw;
        reads = writes = 0;
        cpufreq_fixup();
        assert(reads == 0 && writes == 0);
    }
    return 0;
}
'''
    file = tmp_path / 'fixup.c'
    file.write_text(program)
    binary = tmp_path / 'fixup'
    subprocess.run([*host_cc(), '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                    '-Wno-missing-field-initializers', '-I', str(ROOT / 'src'), str(file), '-o',
                    str(binary)], check=True)
    subprocess.run([str(binary)], check=True)


def _function_body(source, signature):
    start = source.index(signature)
    depth = 0
    for i in range(source.index('{', start), len(source)):
        depth += {'{': 1, '}': -1}.get(source[i], 0)
        if depth == 0:
            return source[start:i + 1]
    raise AssertionError(signature)


def test_aura_main_early_fixup_and_display_boost(tmp_path):
    """Stage 2 aura_main runs cpufreq_fixup after pmgr_init and boosts display/FB only."""
    main_src = (ROOT / 'src/main.c').read_text()
    aura_main = _function_body(main_src, 'void aura_main(void)')
    harness = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define T8140 0x8140
#define T8152 0x8152
#define DCP_SLEEP_IF_EXTERNAL 0
#define mrs(reg) 4UL
#define sysop(x) ((void)0)
#define panic(...) assert(!"panic")
static const char *aura_version = "test";
static u32 chip_id = T8140;
static bool is_mac = true;
static struct { struct { u64 display; } video; } cur_boot_args;
static struct { void (*entry)(u64, u64, u64, u64, u64); u64 args[5]; bool restore_logo; } next_stage;
static jmp_buf done;

enum step {
    STEP_PMGR = 1,
    STEP_FIXUP,
    STEP_BOOST_ON,
    STEP_DISPLAY_INIT,
    STEP_DISPLAY_SHUTDOWN,
    STEP_FB_INIT,
    STEP_FB_LOGO,
    STEP_FB_ACTIVE,
    STEP_BOOST_OFF,
    STEP_RUN_ACTIONS,
};
static int log_steps[32];
static unsigned nsteps;
static bool boosted;
static void record(int s) { assert(nsteps < 32); log_steps[nsteps++] = s; }

static void firmware_init(void) {}
static void heapblock_init(void) {}
static void t8152_run_proxy(void) {}
static bool supports_gxf(void) { return false; }
static void gxf_init(void) {}
static int mcc_init(void) { return 0; }
static void mmu_init(void) {}
static bool aic_init(void) { return false; }
static int smp_init(void) { return 0; }
static void watchdog_init(void) {}
static int pmgr_init(void) { record(STEP_PMGR); return 0; }
static bool aura_debug_enabled(void) { return false; }
static void tps6598x_enable_debugusb(void) {}
static void cpufreq_fixup(void) { assert(!boosted); record(STEP_FIXUP); }
static void cpufreq_payload_boost(bool enable)
{
    boosted = enable;
    record(enable ? STEP_BOOST_ON : STEP_BOOST_OFF);
}
static int display_init(void) { assert(boosted == EXPECTED_BOOST); record(STEP_DISPLAY_INIT); return 0; }
static int display_shutdown(int mode) { (void)mode; record(STEP_DISPLAY_SHUTDOWN); return 0; }
static void fb_init(bool clear) { (void)clear; assert(boosted == EXPECTED_BOOST); record(STEP_FB_INIT); }
static void fb_display_logo(void) { assert(boosted == EXPECTED_BOOST); record(STEP_FB_LOGO); }
static void fb_set_active(bool a) { (void)a; record(STEP_FB_ACTIVE); }
static void stage1_read_boot_record(void) {}
static void pmu_clear_panic_counter(void) {}
static void run_actions(void)
{
    assert(!boosted);
    record(STEP_RUN_ACTIONS);
    longjmp(done, 1);
}
static bool smp_has_pending_calls(void) { return false; }
static bool nvme_shutdown(void) { return true; }
static bool secboot_unrequested_proxy_allowed(void) { return true; }
static void flush_and_reboot(void) {}
static void t8152_debugport_check(void) {}
static bool proxy_fallback(const char *why) { (void)why; return false; }
static int uartproxy_run(void *s) { (void)s; return 0; }
static void usb_cdc_cleanup(void) {}
static void exception_shutdown(void) {}
static void usb_iodev_shutdown(void) {}
static int kboot_reserve_usb_dma(void) { return 0; }
static void fb_shutdown(bool r) { (void)r; }
static void mmu_shutdown(void) {}
static bool aura_trial_enabled(void) { return false; }
static int wdt_arm_trial(void) { return 0; }
static bool kboot_hibernate_resume_boot(void) { return false; }
static int wdt_arm_seconds(u32 s) { (void)s; return 0; }
static void wdt_disarm_boot(void) {}
static void stage1_log_flush(void) {}
#define WDT_BOOT_SECONDS 178
''' + aura_main + r'''
int main(void)
{
    if (!setjmp(done))
        aura_main();
#ifndef STAGE1
    const int expected[] = {
        STEP_PMGR, STEP_FIXUP, STEP_BOOST_ON, STEP_DISPLAY_INIT, STEP_DISPLAY_SHUTDOWN,
        STEP_FB_INIT, STEP_FB_LOGO, STEP_FB_ACTIVE, STEP_BOOST_OFF, STEP_RUN_ACTIONS,
    };
#else
    const int expected[] = {
        STEP_PMGR, STEP_DISPLAY_INIT, STEP_DISPLAY_SHUTDOWN, STEP_FB_INIT, STEP_FB_LOGO,
        STEP_FB_ACTIVE, STEP_RUN_ACTIONS,
    };
#endif
    assert(nsteps == sizeof(expected) / sizeof(expected[0]));
    for (unsigned i = 0; i < nsteps; i++)
        assert(log_steps[i] == expected[i]);
    assert(!boosted);
    return 0;
}
'''
    for label, flags in (
        ('stage2', ['-DUSE_FB', '-DEXPECTED_BOOST=true']),
        ('stage1', ['-DUSE_FB', '-DSTAGE1', '-DEXPECTED_BOOST=false']),
    ):
        binary = tmp_path / f'main-{label}'
        subprocess.run([*host_cc(), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-function', '-Wno-unused-variable', *flags, '-x', 'c', '-',
                        '-o', str(binary)], input=harness, text=True, check=True)
        subprocess.run([str(binary)], check=True)


def test_payload_run_boost_lifecycle_and_error_paths(tmp_path):
    """payload_run boosts secboot_check_payloads + scan + boot_storage_load and never leaks boost."""
    build_dir = tmp_path / 'build'
    build_dir.mkdir()
    (build_dir / 'build_cfg.h').write_text('#define CHAINLOADING\n#define ESP_STAGE2\n#define DEBUGUSB_PROXY\n')
    (build_dir / 'build_tag.h').write_text('#define BUILD_TAG "test-s2"\n')

    src_dir = tmp_path / 'src'
    src_dir.mkdir()
    payload_src = (ROOT / 'src/payload.c').read_text().replace(' __attribute__((section(".data")))', '')
    (src_dir / 'payload.c').write_text(payload_src)

    inc = tmp_path / 'inc'
    inc.mkdir()
    (inc / 'types.h').write_text(
        '#pragma once\n#include <stdbool.h>\n#include <stddef.h>\n#include <stdint.h>\n'
        'typedef uint8_t u8; typedef uint32_t u32; typedef unsigned long u64;\n'
        'typedef void (*generic_func)(u64, u64, u64, u64, u64);\n'
        'struct vector_args { generic_func entry; u64 args[5]; bool restore_logo; };\n'
    )
    (inc / 'utils.h').write_text(
        '#include <ctype.h>\n#include <stdio.h>\n#include "types.h"\n'
        '#define UNUSED(x) (void)(x)\n#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))\n'
        '#define BIT(n) (1UL << (n))\n#define mrs(r) 0UL\n#define msr(r, v) ((void)(v))\n'
        '#define panic(...) do { } while (0)\n'
        'extern u8 _base[], _payload_start[];\nextern u32 chip_id;\n'
        '#define T8152 0x8152\n'
    )
    (inc / 'adt.h').write_text('#include "types.h"\nextern void *adt;\nconst void *adt_getprop(void *a, int n, const char *k, u32 *l);\n')
    (inc / 'boot_options.h').write_text('\n')
    (inc / 'boot_storage.h').write_text(
        '#include <stdbool.h>\nstruct kernel_header;\n'
        'int boot_storage_load(const char *spec, struct kernel_header **k, void **fdt);\n'
        'int boot_storage_load_direct(const char *spec, struct kernel_header **k, void **fdt,\n'
        '                             bool *used_esp_dtb, const char **cmdline_out);\n'
        'void boot_storage_log_checkpoint(const char *tag);\n'
        'void boot_storage_clear_esp_log(void);\n'
        'void boot_storage_log_payload_rejection(const char *uuid);\n'
    )
    (inc / 'bringup_t8152.h').write_text(
        'void t8152_usb_reset_early(const void *fdt);\n'
        'void t8152_usb_reset_early_wait(void);\n'
    )
    (inc / 'chainload.h').write_text(
        '#include <stddef.h>\nextern struct vector_args next_stage;\n'
        'int chainload_load(const char *spec, char **vars, size_t *var_cnt, size_t var_cap);\n'
    )
    (inc / 'cpufreq.h').write_text('#include <stdbool.h>\nint cpufreq_init(void);\nvoid cpufreq_payload_boost(bool enable);\n')
    (inc / 'display.h').write_text(
        '#include <stdbool.h>\ntypedef enum { DCP_HANDOFF = 3 } dcp_shutdown_mode;\n'
        'bool display_set_afk_live(const char *val);\n'
        'int display_configure(const char *c);\nint display_configure_second(const char *c);\n'
        'int display_shutdown(dcp_shutdown_mode mode);\n'
    )
    (inc / 'firmware.h').write_text('enum fw_version { V26_6_2 = 1, V27_0 = 2 };\nenum fw_version firmware_os_components(void);\nbool firmware_os_at_least(enum fw_version version);\n')
    (inc / 'heapblock.h').write_text('void *heapblock_alloc_aligned(size_t size, size_t align);\n')
    (inc / 'kboot.h').write_text(
        '#include "types.h"\n'
        'struct kernel_header { u32 code0, code1; u64 text_offset, image_size, flags, res2, res3, res4; u32 magic, res5; };\n'
        'void kboot_set_initrd(void *start, size_t size);\n'
        'int kboot_set_chosen(const char *name, const char *val);\n'
        'size_t kboot_chosen_free(void);\n'
        'void kboot_delete_chosen(const char *name);\n'
        'void kboot_set_config_lost(void);\n'
        'void kboot_request_hibernate_layout(bool on);\n'
        'void kboot_request_hibernate_resume_boot(bool on);\n'
        'int kboot_prepare_dt(void *fdt);\nint kboot_boot(void *kernel);\n'
    )
    (inc / 'mitigations.h').write_text('int mitigations_perform(void);\nvoid mitigations_configure(const char *v);\n')
    (inc / 'nvme.h').write_text(
        '#include <stdbool.h>\nextern bool nvme_keep_running_for_linux;\n'
        'bool nvme_set_sart_var(const char *val);\nbool nvme_post_m4_passed_off(void);\n'
        'bool nvme_keep_for_kboot(bool keep);\n'
        'bool nvme_init(void);\nbool nvme_shutdown(void);\n'
    )
    (inc / 'payload.h').write_text('#include <stdbool.h>\nint payload_run(void);\nint payload_boot_storage(const char *spec);\nbool debugusb_proxy_window(void);\n')
    (inc / 'payload_profile.h').write_text('#include <stdbool.h>\nint payload_profile_rank_fw(const void *fdt, bool v26, bool v27);\n')
    (inc / 'secboot.h').write_text(
        '#include <stddef.h>\n#include "types.h"\n'
        'enum secboot_verdict { SECBOOT_MEASURED = 0 };\n'
        'int secboot_check_payloads(u8 *start, u8 **out);\n'
        'u8 *secboot_payload_next(u8 *p);\n'
        'enum secboot_verdict secboot_payload_verdict(const void *p, size_t len);\n'
        'void secboot_note_chosen(const char *line);\n'
        'void secboot_measure(const char *c, const void *d, size_t s, enum secboot_verdict v);\n'
    )
    (inc / 'smp.h').write_text(
        '#include <stdbool.h>\n#define MAX_CPUS 4\nextern int boot_cpu_idx;\n'
        'int smp_start_secondaries(void);\nbool smp_is_alive(int cpu);\n'
        'int smp_call_sync0(int cpu, void (*fn)(void));\n'
        'int smp_call_all_sync0(void *fn, int *errors);\n'
    )
    (inc / 'stage1_config.h').write_text('\n')
    (inc / 'libfdt').mkdir()
    (inc / 'libfdt/libfdt.h').write_text(
        '#include <stdint.h>\nstruct fdt_header { uint32_t magic; };\n'
        'int fdt_check_header(const void *f);\nuint32_t fdt_totalsize(const void *f);\n'
        'int fdt_node_check_compatible(const void *f, int o, const char *c);\n'
    )
    (inc / 'minilzlib').mkdir()
    (inc / 'minilzlib/minlzma.h').write_text('#include <stdint.h>\nint XzDecode(const void *s, uint32_t *sl, void *d, uint32_t *dl);\n')
    (inc / 'tinf').mkdir()
    (inc / 'tinf/tinf.h').write_text('#define TINF_OK 0\nint tinf_gzip_uncompress(void *d, unsigned int *dl, const void *s, unsigned int *sl);\n')

    driver = tmp_path / 'driver.c'
    driver.write_text(r'''
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "types.h"
#include "kboot.h"
#include "libfdt/libfdt.h"
#include "payload.h"
#include "secboot.h"

u8 _base[64];
u8 _payload_start[512];
struct vector_args next_stage;
void *adt = (void *)1;
u32 chip_id = 0x8140;
bool nvme_keep_running_for_linux;
int boot_cpu_idx;

static bool boosted, cpufreq_inited;
static int secboot_rc, boot_storage_rc;
static int secboot_seen_boost, boot_storage_seen_boost, proxy_seen_boost;
static int kboot_prepare_after_init, kboot_boot_after_init;
static struct kernel_header fake_kernel = {.image_size = 64};
static struct fdt_header fake_fdt = {.magic = 0xedfe0dd0};

void cpufreq_payload_boost(bool enable) { boosted = enable; }
int cpufreq_init(void) { assert(!boosted); cpufreq_inited = true; return 0; }
const void *adt_getprop(void *a, int n, const char *k, u32 *l) { (void)a; (void)n; (void)k; (void)l; return "J700AP"; }
int secboot_check_payloads(u8 *start, u8 **out)
{
    secboot_seen_boost = boosted ? 1 : -1;
    *out = start;
    return secboot_rc;
}
u8 *secboot_payload_next(u8 *p) { return p; }
enum secboot_verdict secboot_payload_verdict(const void *p, size_t len) { (void)p; (void)len; return SECBOOT_MEASURED; }
void secboot_note_chosen(const char *line) { (void)line; }
void secboot_measure(const char *c, const void *d, size_t s, enum secboot_verdict v)
{ (void)c; (void)d; (void)s; (void)v; }
bool debugusb_proxy_window(void) { proxy_seen_boost = boosted ? 1 : -1; return false; }
int boot_storage_load(const char *spec, struct kernel_header **k, void **fdt)
{
    (void)spec;
    boot_storage_seen_boost = boosted ? 1 : -1;
    if (boot_storage_rc)
        return boot_storage_rc;
    *k = &fake_kernel;
    *fdt = &fake_fdt;
    return 0;
}
void boot_storage_log_checkpoint(const char *tag) { (void)tag; }
void boot_storage_clear_esp_log(void) {}
void boot_storage_log_payload_rejection(const char *uuid) { (void)uuid; }
int boot_storage_load_direct(const char *spec, struct kernel_header **k, void **fdt,
                             bool *used_esp_dtb, const char **cmdline_out)
{
    (void)spec; (void)k; (void)fdt; (void)used_esp_dtb; (void)cmdline_out;
    return -1;
}
int chainload_load(const char *s, char **v, size_t *vc, size_t cap) { (void)s; (void)v; (void)vc; (void)cap; return -1; }
bool display_set_afk_live(const char *v) { (void)v; return true; }
int display_configure(const char *c) { (void)c; return 0; }
int display_configure_second(const char *c) { (void)c; return 0; }
int display_shutdown(int mode) { (void)mode; return 0; }
int firmware_os_components(void) { return 2; }
bool firmware_os_at_least(int version) { return firmware_os_components() >= version; }
void *heapblock_alloc_aligned(size_t s, size_t a) { (void)s; (void)a; return NULL; }
void kboot_set_initrd(void *s, size_t sz) { (void)s; (void)sz; }
int kboot_set_chosen(const char *n, const char *v) { (void)n; (void)v; return 0; }
size_t kboot_chosen_free(void) { return 16; }
void kboot_delete_chosen(const char *n) { (void)n; }
void kboot_set_config_lost(void) {}
void kboot_request_hibernate_layout(bool on) { (void)on; }
void kboot_request_hibernate_resume_boot(bool on) { (void)on; }
int kboot_prepare_dt(void *fdt) { (void)fdt; assert(cpufreq_inited && !boosted); kboot_prepare_after_init++; return 0; }
int kboot_boot(void *k) { (void)k; assert(cpufreq_inited && !boosted); kboot_boot_after_init++; return 0; }
void t8152_usb_reset_early(const void *fdt) { (void)fdt; }
void t8152_usb_reset_early_wait(void) {}
int mitigations_perform(void) { return 0; }
void mitigations_configure(const char *v) { (void)v; }
bool nvme_set_sart_var(const char *v) { (void)v; return false; }
bool nvme_post_m4_passed_off(void) { return false; }
bool nvme_keep_for_kboot(bool keep) { (void)keep; return false; }
bool nvme_init(void) { return true; }
bool nvme_shutdown(void) { return true; }
int payload_profile_rank_fw(const void *f, bool a, bool b) { (void)f; (void)a; (void)b; return 1; }
int smp_start_secondaries(void) { return 0; }
bool smp_is_alive(int c) { (void)c; return false; }
int smp_call_sync0(int c, void (*fn)(void)) { (void)c; (void)fn; return 0; }
int smp_call_all_sync0(void *fn, int *errors) { (void)fn; (void)errors; return 0; }
int fdt_check_header(const void *f) { (void)f; return 0; }
uint32_t fdt_totalsize(const void *f) { (void)f; return 64; }
int fdt_node_check_compatible(const void *f, int o, const char *c) { (void)f; (void)o; (void)c; return 0; }
int XzDecode(const void *s, uint32_t *sl, void *d, uint32_t *dl) { (void)s; (void)sl; (void)d; (void)dl; return 0; }
int tinf_gzip_uncompress(void *d, unsigned int *dl, const void *s, unsigned int *sl) { (void)d; (void)dl; (void)s; (void)sl; return -1; }

int main(void)
{
    /* 1. secboot_check_payloads() runs boosted and unboosts on signature failure. */
    memset(_payload_start, 0, sizeof(_payload_start));
    secboot_rc = -1;
    assert(payload_run() == -1);
    assert(secboot_seen_boost == 1 && !boosted);

    /* 2. Payload scan succeeds with boot=, boot_storage_load fails -> unboosted on return. */
    const char *line = "boot=12345678-1234-1234-1234-123456789abc;vmlinuz;dtb\n";
    memcpy(_payload_start, line, strlen(line));
    secboot_rc = 0;
    boot_storage_rc = -1;
    secboot_seen_boost = boot_storage_seen_boost = proxy_seen_boost = 0;
    assert(payload_run() == -1);
    assert(secboot_seen_boost == 1 && proxy_seen_boost == -1 && boot_storage_seen_boost == 1);
    assert(!boosted && !cpufreq_inited);

    /* 3. boot_storage_load succeeds -> unboosts before cpufreq_init -> prepare_dt/kboot_boot run after cpufreq_init. */
    boot_storage_rc = 0;
    boot_storage_seen_boost = proxy_seen_boost = 0;
    assert(payload_run() == 0);
    assert(proxy_seen_boost == -1 && boot_storage_seen_boost == 1 && !boosted);
    assert(cpufreq_inited && kboot_prepare_after_init == 1 && kboot_boot_after_init == 1);
    return 0;
}
''')
    binary = tmp_path / 'payload-boost-lifecycle'
    subprocess.run([*host_cc(), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                    '-Wno-unused-function', f'-I{inc}', str(src_dir / 'payload.c'),
                    str(driver), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
