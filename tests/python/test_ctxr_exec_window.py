# SPDX-License-Identifier: MIT
"""On a confined machine the OS runs at EL2 inside the armed window, or not at all."""

from test_locked_dart_tables import function
from test_smp_timeouts import REPO, compile_and_run


def window_source():
    source = (REPO / "src/ctxr_exec.c").read_text()
    header = (REPO / "src/ctxr_exec.h").read_text()
    ranges = header[header.index("enum ctxr_range {"):header.index("};", header.index("enum ctxr_range {")) + 2]
    return ranges + "\n" + function(source, "ctxr_range") + "\n" + source[source.index("#define CTXR_EXEC_AURA_SLOT"):]


WINDOW_HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
/* unsigned long matches the %%lx the source prints with, on Linux and macOS alike. */
typedef unsigned long u64;
#define SZ_4K 0x1000
#define SZ_16K 0x4000
#define SZ_1M (1 << 20)
#define SZ_32M (1UL << 25)
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
enum exc_guard_t { GUARD_OFF = 0, GUARD_MARK = 2, GUARD_SILENT = 0x100 };
static volatile int exc_guard, exc_count;
static int register_reads, at_el1, probe_stuck_cpu = -1;
static bool in_el2(void) { return !at_el1; }
/* It only logs. */
static void ctxr_exec_check_expected(bool confined) { (void)confined; }
/* The register whose read faults, as an undefined one would under the guard. */
static const u64 *fault_reg;
static u64 fault_value = 0xacce5515abad1deaULL;
static u64 read_register(const u64 *reg)
{
    register_reads++;
    if (reg == fault_reg && exc_guard == (GUARD_MARK | GUARD_SILENT)) { exc_count++; return fault_value; }
    return *reg;
}
#define mrs(reg) read_register(&(reg))
static u64 SYS_IMP_APL_CTXR_A_LWR_EL1, SYS_IMP_APL_CTXR_A_UPR_EL1, SYS_IMP_APL_CTXR_B_LWR_EL1,
    SYS_IMP_APL_CTXR_B_UPR_EL1, SYS_IMP_APL_CTXR_C_LWR_EL1, SYS_IMP_APL_CTXR_C_UPR_EL1,
    SYS_IMP_APL_CTXR_D_LWR_EL1, SYS_IMP_APL_CTXR_D_UPR_EL1, SYS_IMP_APL_ACC_CTXR_A_CTL_EL2,
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2, SYS_IMP_APL_ACC_CTXR_C_CTL_EL2, SYS_IMP_APL_ACC_CTXR_D_CTL_EL2,
    SYS_IMP_APL_CTRR_C_LWR_EL1, SYS_IMP_APL_CTRR_C_UPR_EL1, SYS_IMP_APL_CTRR_D_LWR_EL1,
    SYS_IMP_APL_CTRR_D_UPR_EL1;
static struct { bool apple_sysregs_unlocked; } features, *cpu_features = &features;
static int confined, ro_status, fb_active;
static u64 _base, _end, boot_args_addr, ro_start_v, ro_end_v;
static struct { u64 phys_base, top_of_kernel_data; } cur_boot_args;
static char console[1024];
static bool ctxr_exec_confined(void) { return confined; }
static int memory_fw_ro_range(u64 *start, u64 *end)
{ *start = ro_start_v; *end = ro_end_v; return ro_status; }
static void fb_set_active(bool active) { fb_active = active; }
#define printf(...) snprintf(console + strlen(console), sizeof(console) - strlen(console), __VA_ARGS__)
''' + "%s" + r'''
#undef printf
#define BASE 0x10005254000UL
#define MIB (1UL << 20)
#define WINDOW (128 * MIB)
static const u64 start = ALIGN_UP(BASE + 16 * MIB, 2 * MIB);
static void place_low_windows(u64 at)
{
    SYS_IMP_APL_CTXR_A_LWR_EL1 = SYS_IMP_APL_CTRR_C_LWR_EL1 = at;
    SYS_IMP_APL_CTXR_A_UPR_EL1 = at + SZ_16K - SZ_4K;
    SYS_IMP_APL_CTXR_B_LWR_EL1 = at + SZ_16K;
    SYS_IMP_APL_CTXR_B_UPR_EL1 = at + 2 * SZ_16K - SZ_4K;
    SYS_IMP_APL_CTXR_C_LWR_EL1 = at + 2 * SZ_16K;
    SYS_IMP_APL_CTXR_C_UPR_EL1 = SYS_IMP_APL_CTRR_C_UPR_EL1 = at + 3 * SZ_16K - SZ_4K;
    SYS_IMP_APL_ACC_CTXR_A_CTL_EL2 = SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 =
        SYS_IMP_APL_ACC_CTXR_C_CTL_EL2 = 0xc000000000aa02aaULL;
}
/* A fresh boot on the layout of an object from aurora-installer's expandExecuteWindow, on a J700. */
static void expanded(void)
{
    window_checked = false; window_problem = NULL; window_base = window_size = 0;
    confined = 1; ro_status = 1; register_reads = 0; fb_active = 0; console[0] = 0;
    features.apple_sysregs_unlocked = false;
    fault_reg = NULL; probe_stuck_cpu = -1;
    _base = BASE; _end = BASE + 0x3d0000;
    SYS_IMP_APL_CTXR_D_LWR_EL1 = BASE - 0xd8000;
    SYS_IMP_APL_CTXR_D_UPR_EL1 = BASE + 16 * MIB + 2 * MIB - SZ_16K + WINDOW - SZ_4K;
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0xc000000000aa0199ULL;
    u64 above = BASE + 16 * MIB + 2 * MIB + WINDOW;
    ro_start_v = above + 0x6c0000; ro_end_v = ro_start_v + 3 * SZ_16K;
    boot_args_addr = above + 0x800000;
    cur_boot_args.top_of_kernel_data = above + 0x804000;
    /* On T8140 windows A to C and CTRR_C are the firmware RO range, one 16K page each. */
    place_low_windows(ro_start_v);
    SYS_IMP_APL_CTRR_D_LWR_EL1 = SYS_IMP_APL_CTRR_D_UPR_EL1 = 0;
}
/* The same object padded for 256 MiB, as the Neo's proxy Stage 1 is. */
static void armed_256(void)
{
    expanded();
    SYS_IMP_APL_CTXR_D_UPR_EL1 += WINDOW;
    u64 above = BASE + 16 * MIB + 2 * MIB + 2 * WINDOW;
    ro_start_v = above + 0x6c0000; ro_end_v = ro_start_v + 3 * SZ_16K;
    boot_args_addr = above + 0x800000;
    cur_boot_args.top_of_kernel_data = above + 0x804000;
}
/* A chip with no firmware RO range of its own (memory_fw_ro_range() answers 0). */
static void other_chip(void)
{
    expanded();
    ro_status = 0;
    place_low_windows(BASE - 0x100000);
}
/* ctxr_exec_max_kernel_span(), asked first, gives the size of the window decided on, and never "no
 * limit" for an armed CTXR_D without one. */
static bool usable(void)
{
    u64 b, s, span = 0;
    if (window_checked)
        return ctxr_exec_window(&b, &s);
    bool armed = ctxr_range(CTXR_RANGE_D, &b, &s), fits = ctxr_exec_max_kernel_span(&span);
    assert(!window_checked && !window_problem);
    bool window = ctxr_exec_window(&b, &s);
    if (armed)
        assert(fits == window && (!fits || span == s));
    else
        assert(fits && span == UINT64_MAX && !window);
    return window;
}
/* The boot stops, on the panel too, and says how to get out of it. */
static bool refused(const char *why)
{
    console[0] = 0;
    return !usable() && !ctxr_exec_os_may_start() && fb_active && strstr(console, why) &&
           strstr(console, "Recovery step") && strstr(console, "Not starting the OS");
}
int main(void)
{
    u64 base = 0, size = 0;

    /* Not confined (M1 to M3, a raw object): as ever, and no CTXR register is touched. */
    expanded();
    confined = 0;
    assert(!ctxr_exec_window(&base, &size) && !base && !size);
    assert(ctxr_exec_os_may_start());
    assert(!register_reads && !fb_active && !console[0]);

    /* The release object: the window starts past aura and its slot and is exactly 128 MiB. */
    expanded();
    assert(ctxr_exec_window(&base, &size));
    assert(base == start && !(base & (2 * MIB - 1)) && size == WINDOW);
    assert(base + size <= SYS_IMP_APL_CTXR_D_UPR_EL1 + SZ_4K);
    assert(base > BASE && base > SYS_IMP_APL_CTXR_D_LWR_EL1);
    assert(ctxr_exec_window(NULL, NULL) && ctxr_exec_os_may_start() && !fb_active);

    /* Armed for more: the OS gets the same 128 MiB at the same place. */
    armed_256();
    assert(ctxr_exec_window(&base, &size));
    assert(base == start && size == WINDOW);
    assert(base + size < SYS_IMP_APL_CTXR_D_UPR_EL1 + SZ_4K);
    assert(strstr(console, "armed bytes above it stay reserved"));
    /* What lies past the window is not its problem, or the OS's: kboot reserves it. */
    armed_256();
    boot_args_addr = start + WINDOW + 8 * MIB;
    cur_boot_args.top_of_kernel_data = start + WINDOW + 8 * MIB + SZ_16K;
    ro_start_v = start + WINDOW; ro_end_v = ro_start_v + 3 * SZ_16K;
    assert(usable());

    /* The check is decided once a boot: no second read of the registers. */
    expanded();
    assert(usable());
    int reads = register_reads;
    assert(usable() && ctxr_exec_os_may_start() && register_reads == reads);

    /* No chip is special: every chip goes by its own registers. */
    other_chip();
    assert(usable() && ctxr_exec_os_may_start());
    other_chip();
    SYS_IMP_APL_CTXR_B_LWR_EL1 = start + 8 * MIB; SYS_IMP_APL_CTXR_B_UPR_EL1 = start + 8 * MIB;
    assert(refused("read-only firmware range"));
    other_chip();
    SYS_IMP_APL_CTRR_C_LWR_EL1 = start; SYS_IMP_APL_CTRR_C_UPR_EL1 = start + SZ_16K;
    assert(refused("read-only firmware range"));
    other_chip();
    SYS_IMP_APL_CTRR_D_LWR_EL1 = start + WINDOW - SZ_4K; SYS_IMP_APL_CTRR_D_UPR_EL1 = start + WINDOW;
    assert(refused("read-only firmware range"));
    /* Unlocked sysregs (M1 to M3) do not take the CTRR reads kboot would not make either. */
    other_chip();
    features.apple_sysregs_unlocked = true;
    SYS_IMP_APL_CTRR_C_LWR_EL1 = start; SYS_IMP_APL_CTRR_C_UPR_EL1 = start + SZ_16K;
    assert(usable());
    /* A range whose LWR reads 0 is not armed, whatever its UPR says, as in kboot. */
    other_chip();
    SYS_IMP_APL_CTXR_B_LWR_EL1 = 0; SYS_IMP_APL_CTXR_B_UPR_EL1 = start + 8 * MIB;
    assert(usable());
    /* A CTXR range with lock-only CTL (no policy bits) is not armed either. */
    other_chip();
    SYS_IMP_APL_CTXR_B_LWR_EL1 = start + 8 * MIB; SYS_IMP_APL_CTXR_B_UPR_EL1 = start + 8 * MIB;
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 = 0xc000000000000000ULL;
    assert(usable());
    other_chip();
    SYS_IMP_APL_CTRR_D_LWR_EL1 = 0; SYS_IMP_APL_CTRR_D_UPR_EL1 = start + 8 * MIB;
    assert(usable());
    /* A read that faults means nothing armed, and does not stop the boot. */
    other_chip();
    SYS_IMP_APL_CTRR_C_LWR_EL1 = start; SYS_IMP_APL_CTRR_C_UPR_EL1 = start + SZ_16K;
    fault_reg = &SYS_IMP_APL_CTRR_C_LWR_EL1;
    assert(usable() && exc_guard == GUARD_OFF);
    /* CTXR_D goes through the same guard: a fault there reads as nothing armed. */
    expanded();
    fault_reg = &SYS_IMP_APL_CTXR_D_UPR_EL1;
    assert(refused("reads as empty") && exc_guard == GUARD_OFF);
    /* A fault reading ACC_CTXR_D_CTL_EL2 after valid bounds fails safe as armed (poison and 0). */
    expanded();
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0;
    fault_reg = &SYS_IMP_APL_ACC_CTXR_D_CTL_EL2;
    fault_value = 0xacce5515abad1deaULL;
    assert(usable() && exc_guard == GUARD_OFF);
    expanded();
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0;
    fault_reg = &SYS_IMP_APL_ACC_CTXR_D_CTL_EL2;
    fault_value = 0;
    assert(usable() && exc_guard == GUARD_OFF);
    fault_value = 0xacce5515abad1deaULL;
    /* Lock-only ACC_CTXR_D_CTL_EL2 (no policy bits) reads as empty. */
    expanded();
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0xc000000000000000ULL;
    assert(refused("reads as empty"));
    /* A chip with a firmware RO range is checked against the same registers as well. */
    expanded();
    SYS_IMP_APL_CTXR_C_LWR_EL1 = start; SYS_IMP_APL_CTXR_C_UPR_EL1 = start;
    assert(refused("read-only firmware range"));
    expanded();
    SYS_IMP_APL_CTRR_C_LWR_EL1 = start; SYS_IMP_APL_CTRR_C_UPR_EL1 = start + SZ_16K;
    assert(refused("read-only firmware range"));

    /* Everything below stops the boot: a confined secondary would fault in the kernel. */
    expanded();
    SYS_IMP_APL_CTXR_D_LWR_EL1 = 0;
    assert(refused("reads as empty"));
    /* The object as enrolled before the padding, armed for 0x508000 bytes. */
    expanded();
    SYS_IMP_APL_CTXR_D_UPR_EL1 = SYS_IMP_APL_CTXR_D_LWR_EL1 + 0x507000;
    assert(refused("did not arm a large enough window"));
    /* A page short of the window is short; exactly the window is enough. */
    expanded();
    SYS_IMP_APL_CTXR_D_UPR_EL1 = start + WINDOW - SZ_16K - SZ_4K;
    assert(refused("did not arm a large enough window"));
    expanded();
    SYS_IMP_APL_CTXR_D_UPR_EL1 = start + WINDOW - SZ_4K;
    assert(usable());
    expanded();
    _base = SYS_IMP_APL_CTXR_D_LWR_EL1 - SZ_16K;
    assert(refused("not inside CTXR_D"));
    expanded();
    _end = start + SZ_16K;
    assert(refused("not inside CTXR_D"));
    expanded();
    _end = start;
    assert(usable());
    expanded();
    ro_status = -1;
    assert(refused("read-only firmware range"));
    expanded();
    ro_start_v = start + 8 * MIB; ro_end_v = ro_start_v + 3 * SZ_16K;
    assert(refused("read-only firmware range"));
    /* Firmware RO below the window, in aura's slot, is out of the OS's way. */
    expanded();
    ro_start_v = BASE + 0xafc000; ro_end_v = ro_start_v + 3 * SZ_16K;
    assert(usable());
    expanded();
    boot_args_addr = start + 64 * MIB;
    assert(refused("boot_args"));
    expanded();
    boot_args_addr = start - SZ_16K;
    assert(usable());
    expanded();
    cur_boot_args.top_of_kernel_data = start + 64 * MIB;
    assert(refused("heap"));
    /* A secondary still holding the probe stops the boot, confined or not. The probe said why. */
    expanded();
    confined = 0; probe_stuck_cpu = 3; console[0] = 0;
    assert(!ctxr_exec_os_may_start() && !console[0]);
    puts("ctxr exec window OK");
    return 0;
}
'''


def test_window_decision(tmp_path):
    compile_and_run(tmp_path, "ctxr-exec-window", WINDOW_HARNESS % window_source())


def kboot_source():
    return (REPO / "src/kboot.c").read_text()


RESERVE_HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
static void *dt;
static u64 window, window_size, rsv[4][2];
static int nrsv, fail_at = -1;
static bool ctxr_exec_window(u64 *b, u64 *s)
{ if (!window_size) return false; *b = window; *s = window_size; return true; }
static int fdt_add_mem_rsv(void *p, u64 start, u64 size)
{
    if (nrsv == fail_at) return -1;
    rsv[nrsv][0] = start; rsv[nrsv][1] = size; nrsv++;
    return 0;
}
''' + "%s" + r'''
#define CHECK(start, size, n) do { nrsv = 0; assert(!dt_reserve_outside_exec_window(start, size)); assert(nrsv == (n)); } while (0)
int main(void)
{
    /* No window: exactly one call with the caller's arguments, as on a normal boot. */
    CHECK(0x1000, 0x5000, 1);
    assert(rsv[0][0] == 0x1000 && rsv[0][1] == 0x5000);

    window = 0x10000; window_size = 0x10000;
    /* Spanning the window: reserve both sides of it. */
    CHECK(0x1000, 0x30000, 2);
    assert(rsv[0][0] == 0x1000 && rsv[0][1] == 0xf000);
    assert(rsv[1][0] == 0x20000 && rsv[1][1] == 0x11000);
    /* CTXR_D itself ends with the window: only the part below it stays. */
    CHECK(0x1000, 0x1f000, 1);
    assert(rsv[0][0] == 0x1000 && rsv[0][1] == 0xf000);
    /* Clear of the window, on either side. */
    CHECK(0x1000, 0x2000, 1);
    assert(rsv[0][0] == 0x1000 && rsv[0][1] == 0x2000);
    CHECK(0x30000, 0x1000, 1);
    assert(rsv[0][0] == 0x30000 && rsv[0][1] == 0x1000);
    /* Starting or ending inside it, and wholly inside. */
    CHECK(0x18000, 0x10000, 1);
    assert(rsv[0][0] == 0x20000 && rsv[0][1] == 0x8000);
    CHECK(0x8000, 0x10000, 1);
    assert(rsv[0][0] == 0x8000 && rsv[0][1] == 0x8000);
    CHECK(0x12000, 0x1000, 0);
    /* A failure is reported on either side. */
    fail_at = 0; nrsv = 0;
    assert(dt_reserve_outside_exec_window(0x1000, 0x30000) == -1);
    fail_at = 1; nrsv = 0;
    assert(dt_reserve_outside_exec_window(0x1000, 0x30000) == -1);
    fail_at = -1;

    /* CTXR_D armed at 256 MiB: everything but the 128 MiB OS window stays out of the allocator. */
    u64 lower = 0x10005254000UL - 0xd8000, armed_end = 0x10006400000UL + (256UL << 20);
    window = 0x10006400000UL; window_size = 128UL << 20;
    CHECK(lower, armed_end - lower, 2);
    assert(rsv[0][0] == lower && rsv[0][0] + rsv[0][1] == window);
    assert(rsv[1][0] == window + window_size && rsv[1][0] + rsv[1][1] == armed_end);
    assert(rsv[1][1] == window_size);
    puts("ctxr exec reservations OK");
    return 0;
}
'''


def test_reservations_leave_the_window_to_the_os(tmp_path):
    body = function(kboot_source(), "dt_reserve_outside_exec_window")
    compile_and_run(tmp_path, "ctxr-exec-reserve", RESERVE_HARNESS % body)


LOW_WINDOWS_HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
typedef uint64_t u64;
#define SZ_4K 0x1000UL
#define SZ_16K 0x4000UL
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
enum exc_guard_t { GUARD_OFF = 0, GUARD_MARK = 2, GUARD_SILENT = 0x100 };
static volatile int exc_guard, exc_count;
static bool in_el2(void) { return true; }
static const u64 *fault_reg;
static u64 fault_value = 0xacce5515abad1deaULL;
static u64 read_register(const u64 *reg)
{
    if (reg == fault_reg && exc_guard == (GUARD_MARK | GUARD_SILENT)) { exc_count++; return fault_value; }
    return *reg;
}
#define mrs(reg) read_register(&(reg))
static u64 SYS_IMP_APL_CTXR_A_LWR_EL1, SYS_IMP_APL_CTXR_A_UPR_EL1, SYS_IMP_APL_CTXR_B_LWR_EL1,
    SYS_IMP_APL_CTXR_B_UPR_EL1, SYS_IMP_APL_CTXR_C_LWR_EL1, SYS_IMP_APL_CTXR_C_UPR_EL1,
    SYS_IMP_APL_CTXR_D_LWR_EL1, SYS_IMP_APL_CTXR_D_UPR_EL1, SYS_IMP_APL_ACC_CTXR_A_CTL_EL2,
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2, SYS_IMP_APL_ACC_CTXR_C_CTL_EL2, SYS_IMP_APL_ACC_CTXR_D_CTL_EL2,
    SYS_IMP_APL_CTRR_C_LWR_EL1, SYS_IMP_APL_CTRR_C_UPR_EL1, SYS_IMP_APL_CTRR_D_LWR_EL1,
    SYS_IMP_APL_CTRR_D_UPR_EL1;
static void *dt;
static u64 rsv[4][2], ro_start_v, ro_end_v;
static int nrsv, fail_at = -1, ro_status;
static int fdt_add_mem_rsv(void *p, u64 start, u64 size)
{
    if (nrsv == fail_at) return -1;
    rsv[nrsv][0] = start; rsv[nrsv][1] = size; nrsv++;
    return 0;
}
static int memory_fw_ro_range(u64 *start, u64 *end)
{ *start = ro_start_v; *end = ro_end_v; return ro_status; }
#define printf(...) ((void)0)
''' + "%s" + r'''
#undef printf
int main(void)
{
    /* Disarmed windows read as zero and reserve nothing. */
    assert(!dt_reserve_ctxr_low_windows() && !nrsv);

    /* Each armed window on its own, whole 16K pages, wherever the three of them are. */
    SYS_IMP_APL_CTXR_A_LWR_EL1 = 0x100000; SYS_IMP_APL_CTXR_A_UPR_EL1 = 0x103000;
    SYS_IMP_APL_ACC_CTXR_A_CTL_EL2 = 0xc000000000aa02aaULL;
    SYS_IMP_APL_CTXR_C_LWR_EL1 = 0x204000; SYS_IMP_APL_CTXR_C_UPR_EL1 = 0x204fff;
    SYS_IMP_APL_ACC_CTXR_C_CTL_EL2 = 0xc000000000aa02aaULL;
    assert(!dt_reserve_ctxr_low_windows() && nrsv == 2);
    assert(rsv[0][0] == 0x100000 && rsv[0][1] == SZ_16K);
    assert(rsv[1][0] == 0x204000 && rsv[1][1] == SZ_16K);

    /* Mixed controls: lock-only B is left alone; a CTL fault (even returning 0) fails safe armed. */
    nrsv = 0;
    SYS_IMP_APL_CTXR_B_LWR_EL1 = 0x180000; SYS_IMP_APL_CTXR_B_UPR_EL1 = 0x183000;
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 = 0xc000000000000000ULL;
    assert(!dt_reserve_ctxr_low_windows() && nrsv == 2);
    nrsv = 0;
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 = 0;
    fault_reg = &SYS_IMP_APL_ACC_CTXR_B_CTL_EL2; fault_value = 0;
    assert(!dt_reserve_ctxr_low_windows() && nrsv == 3);
    assert(rsv[1][0] == 0x180000 && rsv[1][1] == SZ_16K);
    fault_reg = NULL; fault_value = 0xacce5515abad1deaULL;

    /* A window whose bounds make no sense is left alone. */
    nrsv = 0;
    SYS_IMP_APL_CTXR_B_LWR_EL1 = 0x180000; SYS_IMP_APL_CTXR_B_UPR_EL1 = 0x17c000;
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 = 0xc000000000aa02aaULL;
    assert(!dt_reserve_ctxr_low_windows() && nrsv == 2);

    /* A window inside the firmware RO range (T8140) is reserved with that range. */
    nrsv = 0; ro_status = 1; ro_start_v = 0x200000; ro_end_v = 0x20c000;
    assert(!dt_reserve_ctxr_low_windows() && nrsv == 1 && rsv[0][0] == 0x100000);
    /* One that reaches past it is reserved on its own. */
    nrsv = 0; ro_end_v = 0x204000;
    assert(!dt_reserve_ctxr_low_windows() && nrsv == 2);
    /* So is everything when the range is unknown or invalid. */
    nrsv = 0; ro_status = -1; ro_end_v = 0x20c000;
    assert(!dt_reserve_ctxr_low_windows() && nrsv == 2);
    /* The J700 layout the window test models: all three inside the range, so no new entry. */
    nrsv = 0; ro_status = 1; ro_start_v = 0x300000; ro_end_v = 0x30c000;
    SYS_IMP_APL_CTXR_A_LWR_EL1 = 0x300000; SYS_IMP_APL_CTXR_A_UPR_EL1 = 0x303000;
    SYS_IMP_APL_CTXR_B_LWR_EL1 = 0x304000; SYS_IMP_APL_CTXR_B_UPR_EL1 = 0x307000;
    SYS_IMP_APL_CTXR_C_LWR_EL1 = 0x308000; SYS_IMP_APL_CTXR_C_UPR_EL1 = 0x30b000;
    assert(!dt_reserve_ctxr_low_windows() && nrsv == 0);
    SYS_IMP_APL_CTXR_C_LWR_EL1 = 0x204000; SYS_IMP_APL_CTXR_C_UPR_EL1 = 0x204fff;
    ro_status = 0;

    nrsv = 0; fail_at = 1;
    assert(dt_reserve_ctxr_low_windows() == -1);
    puts("ctxr low windows OK");
    return 0;
}
'''


def test_every_chip_reserves_windows_a_to_c(tmp_path):
    ctxr = (REPO / "src/ctxr_exec.c").read_text()
    header = (REPO / "src/ctxr_exec.h").read_text()
    ranges = header[header.index("enum ctxr_range {"):header.index("};", header.index("enum ctxr_range {")) + 2]
    body = ranges + "\n" + function(ctxr, "ctxr_range") + "\n" + function(kboot_source(), "dt_reserve_ctxr_low_windows")
    compile_and_run(tmp_path, "ctxr-low-windows", LOW_WINDOWS_HARNESS % body)


S2R_MAILBOX_HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
#define SZ_4K 0x1000UL
#define bail(...) do { return -1; } while (0)
#define printf(...) ((void)0)
enum exc_guard_t { GUARD_OFF = 0, GUARD_MARK = 2, GUARD_SILENT = 0x100 };
static volatile int exc_guard, exc_count;
static bool in_el2(void) { return true; }
static const u64 *fault_reg;
static u64 fault_value = 0xacce5515abad1deaULL;
static u64 read_register(const u64 *reg)
{
    if (reg == fault_reg && exc_guard == (GUARD_MARK | GUARD_SILENT)) { exc_count++; return fault_value; }
    return *reg;
}
#define mrs(reg) read_register(&(reg))
static u64 SYS_IMP_APL_CTXR_A_LWR_EL1, SYS_IMP_APL_CTXR_A_UPR_EL1, SYS_IMP_APL_CTXR_B_LWR_EL1,
    SYS_IMP_APL_CTXR_B_UPR_EL1, SYS_IMP_APL_CTXR_C_LWR_EL1, SYS_IMP_APL_CTXR_C_UPR_EL1,
    SYS_IMP_APL_CTXR_D_LWR_EL1, SYS_IMP_APL_CTXR_D_UPR_EL1, SYS_IMP_APL_ACC_CTXR_A_CTL_EL2,
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2, SYS_IMP_APL_ACC_CTXR_C_CTL_EL2, SYS_IMP_APL_ACC_CTXR_D_CTL_EL2,
    SYS_IMP_APL_CTRR_C_LWR_EL1, SYS_IMP_APL_CTRR_C_UPR_EL1, SYS_IMP_APL_CTRR_D_LWR_EL1,
    SYS_IMP_APL_CTRR_D_UPR_EL1;
static void *dt;
static bool has_window;
static bool exec_expected;
static int mailbox_published;
static char unavailable[128];
static bool smp_resets_return_here(void) { return true; }
static const char *smp_s2r_why(void) { return "none"; }
static bool pcie_sleep_reinit_possible(void) { return false; }
static bool wdt_s2r_guard_supported(void) { return true; }
static u64 smp_s2r_publish(void) { return 0x10008000000ULL; }
static bool ctxr_exec_window(u64 *b, u64 *s) { (void)b; (void)s; return has_window; }
static bool ctxr_exec_expected(void) { return exec_expected; }
static int fdt_setprop_string(void *p, int node, const char *name, const char *val)
{
    (void)p; (void)node;
    if (!strcmp(name, "aurora,s2r-unavailable"))
        snprintf(unavailable, sizeof(unavailable), "%%s", val);
    return 0;
}
static int fdt_setprop_u64(void *p, int node, const char *name, u64 val)
{
    (void)p; (void)node;
    if (!strcmp(name, "aurora,s2r-mailbox") && val == 0x10008000000ULL)
        mailbox_published++;
    return 0;
}
''' + "%s" + r'''
#undef printf
int main(void)
{
    SYS_IMP_APL_CTXR_D_LWR_EL1 = 0x10004c68000ULL;
    SYS_IMP_APL_CTXR_D_UPR_EL1 = 0x10004d2f000ULL;

    /* Armed CTXR_D without an OS window suppresses the S2R mailbox. */
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0xc000000000aa0199ULL;
    mailbox_published = 0; unavailable[0] = 0;
    assert(!dt_set_s2r_mailbox(0) && !mailbox_published && strstr(unavailable, "CTXR_D armed"));

    /* CTL read fault (even returning 0) fails safe as armed and suppresses the mailbox. */
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0;
    fault_reg = &SYS_IMP_APL_ACC_CTXR_D_CTL_EL2; fault_value = 0;
    mailbox_published = 0; unavailable[0] = 0;
    assert(!dt_set_s2r_mailbox(0) && !mailbox_published && strstr(unavailable, "CTXR_D armed"));
    fault_reg = NULL; fault_value = 0xacce5515abad1deaULL;

    /* Lock-only CTXR_D on a non-execute-window chip is unarmed, so the mailbox is permitted. */
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0xc000000000000000ULL;
    exec_expected = false; has_window = false;
    mailbox_published = 0; unavailable[0] = 0;
    assert(!dt_set_s2r_mailbox(0) && mailbox_published == 1 && !unavailable[0]);

    /* Lock-only CTXR_D on an execute-window chip booting raw suppresses the mailbox. */
    exec_expected = true; has_window = false;
    mailbox_published = 0; unavailable[0] = 0;
    assert(!dt_set_s2r_mailbox(0) && !mailbox_published &&
           strstr(unavailable, "raw boot of an execute-window chip"));

    /* Execute-window chip with an active Mach-O Stage 1 window publishes the mailbox. */
    exec_expected = true; has_window = true;
    mailbox_published = 0; unavailable[0] = 0;
    assert(!dt_set_s2r_mailbox(0) && mailbox_published == 1 && !unavailable[0]);

    puts("ctxr s2r mailbox OK");
    return 0;
}
'''


def test_s2r_mailbox_follows_ctxr_d_ctl(tmp_path):
    ctxr = (REPO / "src/ctxr_exec.c").read_text()
    header = (REPO / "src/ctxr_exec.h").read_text()
    ranges = header[header.index("enum ctxr_range {"):header.index("};", header.index("enum ctxr_range {")) + 2]
    body = ranges + "\n" + function(ctxr, "ctxr_range") + "\n" + function(kboot_source(), "dt_set_s2r_mailbox")
    compile_and_run(tmp_path, "ctxr-s2r-mailbox", S2R_MAILBOX_HARNESS % body)


EMIT_HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
typedef uint64_t fdt64_t;
#define bail(...) do { return -1; } while (0)
#define cpu_to_fdt64(x) (x)
#define printf(...) ((void)0)
static void *dt;
static u64 base_v, size_v;
static const char *names[] = {"aurora,ctxr-exec-window", "linux,exec-window"};
static int props, fail_at;
static bool ctxr_exec_window(u64 *b, u64 *s)
{ if (!size_v) return false; *b = base_v; *s = size_v; return true; }
static int fdt_setprop(void *p, int node, const char *name, const void *value, int length)
{
    const fdt64_t expected[] = {cpu_to_fdt64(base_v), cpu_to_fdt64(size_v)};
    assert(props < 2 && !strcmp(name, names[props]));
    assert(length == sizeof(expected) && !memcmp(value, expected, sizeof(expected)));
    props++;
    return props == fail_at ? -1 : 0;
}
''' + "%s" + r'''
#undef printf
int main(void)
{
    /* Without a window neither property is written. */
    assert(!dt_set_ctxr_exec_window(0) && !props);

    base_v = 0x10006400000UL; size_v = 128UL << 20;
    assert(!dt_set_ctxr_exec_window(0) && props == 2);

    /* Stop at the first failed write, including a failure on linux,exec-window. */
    for (fail_at = 1; fail_at <= 2; fail_at++) {
        props = 0;
        assert(dt_set_ctxr_exec_window(0) == -1 && props == fail_at);
    }
    puts("ctxr exec window property OK");
    return 0;
}
'''


def test_window_property_needs_a_real_window(tmp_path):
    body = function(kboot_source(), "dt_set_ctxr_exec_window")
    compile_and_run(tmp_path, "ctxr-exec-emit", EMIT_HARNESS % body)


MOVE_HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint64_t u64;
struct kernel_header {
    uint32_t code[2]; u64 text_offset; u64 image_size; u64 flags, res2, res3, res4;
    uint32_t magic, res5;
};
#define KERNEL_HEADER_MAGIC 0x644d5241
#define bail(...) do { return -1; } while (0)
#define sysop(op) ((void)0)
static u64 window, window_size;
static int cleaned, invalidated;
static void *initrd_start, *dt;
static size_t initrd_size;
static int dt_bufsize;
static bool ctxr_exec_window(u64 *b, u64 *s)
{ if (!window_size) return false; *b = window; *s = window_size; return true; }
static void dc_cvac_range(void *p, size_t s) { cleaned = (p == (void *)(window + ((struct kernel_header *)p)->text_offset)); }
static void ic_ivau_range(void *p, size_t s) { invalidated = 1; }
''' + "%s" + r'''
int main(void)
{
    enum { SIZE = 0x8000 };
    static char source[SIZE], target[4 * SIZE];
    static char elsewhere[SIZE];
    struct kernel_header *hdr = (void *)source;
    void *kernel = source;

    /* No window: the kernel stays where the payload put it, whatever it looks like. */
    hdr->image_size = SIZE;
    assert(!kboot_move_to_exec_window(&kernel) && kernel == source);
    assert(!cleaned && !invalidated);

    window = (u64)target; window_size = sizeof(target);
    /* image_size means nothing without the arm64 magic, and nothing moves. */
    assert(kboot_move_to_exec_window(&kernel) == -1 && kernel == source && !cleaned);
    hdr->magic = KERNEL_HEADER_MAGIC;

    /* An initrd or device tree in the window refuses the move; elsewhere they are fine. */
    dt = elsewhere; dt_bufsize = SIZE; initrd_start = elsewhere; initrd_size = SIZE;
    initrd_start = target + sizeof(target) - 1;
    assert(kboot_move_to_exec_window(&kernel) == -1 && kernel == source && !cleaned);
    initrd_start = target - 1; initrd_size = 2;
    assert(kboot_move_to_exec_window(&kernel) == -1 && kernel == source && !cleaned);
    /* Touching the window's edge from below is not inside it. */
    initrd_start = target - 2; initrd_size = 2;
    assert(!kboot_move_to_exec_window(&kernel));
    kernel = source; cleaned = invalidated = 0;
    initrd_start = target; initrd_size = 0;
    dt = target + SIZE;
    assert(kboot_move_to_exec_window(&kernel) == -1 && kernel == source && !cleaned);
    dt = elsewhere; initrd_start = NULL;

    memset(source + sizeof(*hdr), 0x5a, SIZE - sizeof(*hdr));
    assert(!kboot_move_to_exec_window(&kernel));
    assert(kernel == target && !memcmp(target, source, SIZE) && cleaned && invalidated);

    /* The image goes text_offset past the 2 MiB aligned base, as arm64 booting asks. */
    kernel = source; hdr->text_offset = SIZE;
    assert(!kboot_move_to_exec_window(&kernel) && kernel == target + SIZE);

    /* Nothing is copied past the end of the armed window. */
    kernel = source; memset(target, 0, sizeof(target));
    hdr->text_offset = 0; hdr->image_size = sizeof(target) + 1;
    assert(kboot_move_to_exec_window(&kernel) == -1 && kernel == source);
    hdr->text_offset = 3 * SIZE + 1; hdr->image_size = SIZE;
    assert(kboot_move_to_exec_window(&kernel) == -1 && kernel == source);
    hdr->text_offset = UINT64_MAX; hdr->image_size = SIZE;
    assert(kboot_move_to_exec_window(&kernel) == -1 && kernel == source);
    hdr->text_offset = 0; hdr->image_size = 0;
    assert(kboot_move_to_exec_window(&kernel) == -1 && kernel == source);
    for (size_t i = 0; i < sizeof(target); i++)
        assert(!target[i]);
    puts("ctxr exec kernel move OK");
    return 0;
}
'''


def test_kernel_moves_into_the_window(tmp_path):
    source = kboot_source()
    body = function(source, "in_exec_window") + "\n" + function(source, "kboot_move_to_exec_window")
    compile_and_run(tmp_path, "ctxr-exec-move", MOVE_HARNESS % body)


HANDOFF_HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
typedef uint64_t fdt64_t;
#define SZ_16K 0x4000UL
#define printf(...) ((void)0)
#define fdt64_ld(p) (*(p))
static void *dt;
static u64 window, window_size, reg[2], rsv_start, rsv_size;
static int nodes, deleted, reserved;
static bool ctxr_exec_window(u64 *b, u64 *s)
{ if (!window_size) return false; *b = window; *s = window_size; return true; }
static int fdt_node_offset_by_compatible(void *p, int after, const char *c) { return nodes ? 1 : -1; }
static const void *fdt_getprop(void *p, int node, const char *name, int *len)
{ *len = sizeof(reg); return reg; }
static const char *fdt_get_name(void *p, int node, int *len) { return "handoff"; }
static int fdt_add_mem_rsv(void *p, u64 start, u64 size)
{ reserved++; rsv_start = start; rsv_size = size; return 0; }
static int fdt_del_node(void *p, int node) { nodes = 0; deleted++; return 0; }
''' + "%s" + r'''
#undef printf
int main(void)
{
    /* No window: the described range is reserved, as ever. */
    nodes = 1; reg[0] = 0x100000; reg[1] = 0x8000;
    assert(!dt_reserve_bootloader_handoff());
    assert(reserved == 1 && rsv_start == 0x100000 && rsv_size == 0x8000 && deleted == 1);

    /* Clear of the window, on either side. */
    window = 0x200000; window_size = 0x100000;
    nodes = 1; reg[0] = 0x1f8000; reg[1] = 0x8000;
    assert(!dt_reserve_bootloader_handoff() && reserved == 2);
    nodes = 1; reg[0] = 0x300000; reg[1] = 0x8000;
    assert(!dt_reserve_bootloader_handoff() && reserved == 3);

    /* Touching it is a refusal: something lives there, and the kernel needs the room. */
    nodes = 1; reg[0] = 0x1fc000; reg[1] = 0x8000;
    assert(dt_reserve_bootloader_handoff() == -1 && reserved == 3 && deleted == 3);
    nodes = 1; reg[0] = 0x2fc000; reg[1] = 0x8000;
    assert(dt_reserve_bootloader_handoff() == -1 && reserved == 3);
    nodes = 1; reg[0] = 0x100000; reg[1] = 0x400000;
    assert(dt_reserve_bootloader_handoff() == -1 && reserved == 3);
    puts("ctxr exec bootloader handoff OK");
    return 0;
}
'''


def test_a_described_handoff_in_the_window_refuses(tmp_path):
    source = kboot_source()
    body = function(source, "in_exec_window") + "\n" + function(source, "dt_reserve_bootloader_handoff")
    compile_and_run(tmp_path, "ctxr-exec-handoff", HANDOFF_HARNESS % body)


def test_no_path_enters_a_confined_kernel_without_a_window():
    source = kboot_source()
    # Both ways into the kernel stop first, before any hardware or memory is touched.
    prepare = source[source.index("int kboot_prepare_dt(void *fdt)\n{"):]
    assert prepare.index("ctxr_exec_os_may_start()") < prepare.index("isp_init()")
    boot = function(source, "kboot_boot")
    assert boot.index("ctxr_exec_os_may_start()") < boot.index("kboot_boot_t8152(kernel)")
    assert boot.index("ctxr_exec_os_may_start()") < boot.index("mcc_enable_cache()")
    # Both handoffs have the kernel in place before its address is published.
    assert boot.index("kboot_move_to_exec_window(&kernel)") < boot.index("next_stage.entry = kernel;")
    t8152 = function(source, "kboot_boot_t8152")
    assert t8152.index("kboot_move_to_exec_window(&kernel)") < t8152.index("next_stage.entry = kernel;")


def test_nothing_reserves_the_window_from_the_os():
    source = kboot_source()
    # Each range that can span the window goes around it: the heap, the image, CTXR_D
    # and the T8132 high-water interval.
    prepare = function(source, "kboot_prepare_dt")
    retained = function(source, "dt_reserve_retained_span")
    assert "dt_reserve_retained_span(heap_start, heap_end)" in prepare
    assert "dt_reserve_retained_span(image_start, image_end)" in prepare
    assert "dt_reserve_outside_exec_window(start, gap_end - start)" in retained
    assert "dt_reserve_outside_exec_window(start, end - start)" in prepare
    assert "dt_reserve_outside_exec_window(start, end - start))\n            bail(\"FDT: couldn't reserve the T8132" in source
    # The firmware RO range stays reserved in every mode, before the EL1 guest goes its own way.
    ro = function(source, "dt_reserve_secondary_ro")
    assert ro.index("fdt_add_mem_rsv(dt, start, end - start)") < ro.index("if (!in_el2())")
    # Every confined chip reserves windows A to C, with no chip list.
    assert "        if (dt_reserve_ctxr_low_windows())\n" in source


def test_no_option_turns_it_off():
    for name in ["src/boot_options.c", "src/boot_options.h", "src/payload.c", "src/kboot.c"]:
        text = (REPO / name).read_text()
        for gone in ["aura-ctxr-exec", "aura_ctxr_exec", "ctxr_exec_override", "chosen.aura,ctxr-exec",
                     "ctxr-exec-enforce"]:
            assert gone not in text, (name, gone)


def test_a_confined_kernel_keeps_spin_table():
    source = kboot_source()
    assert "psci" not in source.lower()
    assert "smp_get_release_addr(idx)" in function(source, "dt_set_cpus")
