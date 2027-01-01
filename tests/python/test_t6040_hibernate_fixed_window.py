# SPDX-License-Identifier: MIT
"""T6040 hib=1 under a boot object iBoot moves: the fixed CTXR exec window and the layout around it.

ctxr_exec.c's window code (ctxr_range(), the fixed and the moving window, the checks) and the
whole hibernation block of kboot.c with heapblock_raise_base() are the production bodies, run
against real libfdt. The machine is the J616s as two EL2 boots of one padded Stage 1 measured it
on 2026-11-08: RAM, CTXR_D 0xf4000 below the object's load base and 0x920c000 above it, the
CTXR_A-C pages, boot_args and top_of_kernel_data after it, this stage's heap 0xf064000 above it
when the tree is allocated. Only the load base moves, over every 16 KiB step of the range iBoot
loads this object in, and a little past it.
"""
import re
import subprocess
import sys

from test_locked_dart_tables import function
from test_smp_timeouts import REPO
from test_t6040_hibernate_layout import hibernation_block, prepare_dt_end_check


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"
typedef unsigned long u64;
typedef uint32_t u32;
typedef uint8_t u8;
_Static_assert(sizeof(u64) == 8, "the aura host fixture requires an LP64 host");
#define T6040 0x6040
#define T6041 0x6041
#define T6050 0x6050
#define T8103 0x8103
#define T8112 0x8112
#define T8132 0x8132
#define T8140 0x8140
#define T8142 0x8142
#define SZ_4K  0x1000UL
#define SZ_16K 0x4000UL
#define SZ_1M  0x100000UL
#define SZ_32M 0x2000000UL
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define sysop(op) ((void)0)
static void dc_cvac_range(void *p, size_t n) { (void)p; (void)n; }
static char log_text[1 << 16];
#define printf(...) snprintf(log_text + strlen(log_text), sizeof(log_text) - strlen(log_text), __VA_ARGS__)
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)

/* What ctxr_range() reads: the registers, at EL2, with optional single-register fault injection */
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
static struct { bool apple_sysregs_unlocked; } features, *cpu_features = &features;

/* The machine */
static int chip_id;
static struct { u64 phys_base, mem_size, top_of_kernel_data; } cur_boot_args;
static u64 boot_args_addr, aura_base, aura_end;
#define _base ((char *)aura_base)
#define _end ((char *)aura_end)
/* T6040 has no firmware RO range of its own */
static int memory_fw_ro_range(u64 *start, u64 *end) { *start = *end = 0; return 0; }
static bool confined;
static int probe_stuck_cpu = -1;
static bool ctxr_exec_confined(void) { return confined; }
static void fb_set_active(bool active) { (void)active; }
''' + "%(ranges)s\n%(ctxr_range)s\n%(expected)s\n%(window)s" + r'''
struct mcc_carveout { u64 base, size; };
static struct mcc_carveout mcc_carveouts[4];
static size_t mcc_carveout_count;

/* heapblock */
static void *heap_base;
static void *heap_limit;
static uintptr_t heapblock_high_water(void) { return (uintptr_t)heap_base; }
''' + "%(raise_base)s" + r'''

/* The ADT: /chosen/memory-map (node 1) and /chosen/carveout-memory-map (node 2) */
struct adt_property { char name[32]; u32 size; u8 value[16]; };
static struct adt_property adt_maps[3][64];
static int map_count[3];
static void *adt;
static int adt_path_offset(void *tree, const char *path)
{
    (void)tree;
    return strcmp(path, "/chosen/memory-map") ? 2 : 1;
}
#define ADT_FOREACH_PROPERTY(tree, node, prop)                                               \
    for (int _i = 0; _i < map_count[node]; _i++)                                             \
        for (const struct adt_property *prop = &adt_maps[node][_i]; prop; prop = NULL)
static void map_entry(int node, const char *name, u64 base, u64 size)
{
    struct adt_property *p = &adt_maps[node][map_count[node]++];
    u64 r[2] = {base, size};
    snprintf(p->name, sizeof(p->name), "%%s", name);
    p->size = sizeof(r);
    memcpy(p->value, r, sizeof(r));
}

static _Alignas(8) unsigned char blob[4 << 20];
static void *dt = blob;
''' + "%(emit_window)s\n%(block)s" + r'''

#define RAM       0x100032b8000UL
#define RAM_SIZE  0xbc98d4000UL
#define LO        0x10004000000UL    /* the 32 MiB aligned start of RAM */
#define SLOT      (LO + 320 * SZ_1M)
#define END       (SLOT + 128 * SZ_1M)
/* Measured above the object's load base on both EL2 boots */
#define BELOW     0xf4000UL          /* CTXR_D (the ADT) starts this far below it */
#define ARMED     0x920c000UL        /* CTXR_D ends this far above it */
#define BOOT_ARGS 0x98b0000UL
#define LOW_WINS  0x98b4000UL        /* CTXR_A-C and CTRR_C, 16K each */
#define TOP       0x98c0000UL        /* top_of_kernel_data */
#define HEAP      0xf064000UL        /* this stage's heap when the tree is allocated */
/* Where iBoot loads this object: its first iBoot page at least 0x1004000 above LO, the object at
 * most 0x3000000 above it (ctxr_exec.c). */
#define LOAD_MIN  (LO + 0x1004000UL + BELOW)
#define LOAD_MAX  (LO + 0x3000000UL)
#define FIXED     (LO + 0x4200000UL)
#define FIXED_END (LO + 0xa200000UL)
#define WINDOW    (128 * SZ_1M)

struct board {
    int chip_id;
    u64 ram, ram_size, r25_base, r25_size, r4_base, r4_size, r14_base, mcc_base;
    u64 below, dt_size, sepfw_off, preoslog_off, boot_args_off, top_off;
};

static const struct board J616S = {
    T6040, RAM, RAM_SIZE, 0x10001c18000UL, 0x16a0000, 0, 0, 0x10bd1474000UL, 0x10bd9ce0000UL,
    BELOW, 0x94000, ARMED + 0x84000, 0, BOOT_ARGS, TOP,
};
/* J616c (T6041, Mac16,5): exact low-RAM geometry from a live 36 GiB j616c.adt */
static const struct board J616C = {
    T6041, 0x10003538000UL, 0x8c70fc000UL, 0x10001d64000UL, 0x17d4000, 0x108ca634000UL, 0x1fd0000,
    0x108d1474000UL, 0x108d9ce0000UL, 0xfc000UL, 0x9c000, 0xc2e8000UL, 0xc894000UL, 0xc8d4000UL,
    0xc8d8000UL,
};
#define J616C_LOAD     0x10006b30000UL
#define J616C_LOAD_MIN (LO + 0x1004000UL)

static _Alignas(8) unsigned char input[1 << 16];

static void reset_for(const struct board *b)
{
    window_checked = false;
    window_problem = NULL;
    window_base = window_size = 0;
    fixed_requested = window_fixed = false;
    hib_requested = hib_explicit = hib_decided = false;
    hib_dt_base = hib_heap_base = hib_heap_end = hib_window_base = hib_window_end = 0;
    log_text[0] = 0;
    memset(map_count, 0, sizeof(map_count));
    mcc_carveout_count = 0;
    confined = true;
    chip_id = b->chip_id;
    cur_boot_args.phys_base = b->ram;
    cur_boot_args.mem_size = b->ram_size;
    map_entry(2, "region-id-1", 0x10000000000UL, 0x4000);
    map_entry(2, "region-id-25", b->r25_base, b->r25_size);
    map_entry(2, "region-id-24", b->ram, b->ram_size);
    map_entry(2, "region-id-45", 0x10003000000UL, 0x20000000);
    map_entry(2, "region-id-46", 0x10023000000UL, 0x1e000000);
    map_entry(2, "region-id-48", 0x10041100000UL, 0x20000000);
    map_entry(2, "region-id-167", 0x10074004000UL, 0x9c00000);
    if (b->r4_size)
        map_entry(2, "region-id-4", b->r4_base, b->r4_size);
    map_entry(2, "region-id-14", b->r14_base, 0x72c4000);
    mcc_carveouts[mcc_carveout_count++] = (struct mcc_carveout){b->mcc_base, 0x25800000};
}

/* A boot with iBoot's object at @load, arming CTXR_D @armed above it. */
static void boot_for(const struct board *b, u64 load, u64 armed)
{
    reset_for(b);
    aura_base = load + 0x10000;
    aura_end = aura_base + 0x4a0000;
    SYS_IMP_APL_CTXR_D_LWR_EL1 = load - b->below;
    SYS_IMP_APL_CTXR_D_UPR_EL1 = load + armed + 0x3000 - SZ_4K;
    SYS_IMP_APL_ACC_CTXR_D_CTL_EL2 = 0xc000000000aa0199ULL;
    u64 shift = armed > ARMED ? armed - ARMED : 0;
    u64 w = load + shift + LOW_WINS;
    SYS_IMP_APL_CTXR_A_LWR_EL1 = SYS_IMP_APL_CTRR_C_LWR_EL1 = w;
    SYS_IMP_APL_CTXR_A_UPR_EL1 = w + 0x3000;
    SYS_IMP_APL_CTXR_B_LWR_EL1 = w + SZ_16K;
    SYS_IMP_APL_CTXR_B_UPR_EL1 = w + SZ_16K + 0x3000;
    SYS_IMP_APL_CTXR_C_LWR_EL1 = w + 2 * SZ_16K;
    SYS_IMP_APL_CTXR_C_UPR_EL1 = SYS_IMP_APL_CTRR_C_UPR_EL1 = w + 2 * SZ_16K + 0x3000;
    SYS_IMP_APL_ACC_CTXR_A_CTL_EL2 = SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 =
        SYS_IMP_APL_ACC_CTXR_C_CTL_EL2 = 0xc000000000aa02aaULL;
    SYS_IMP_APL_CTRR_D_LWR_EL1 = SYS_IMP_APL_CTRR_D_UPR_EL1 = 0;
    boot_args_addr = load + shift + b->boot_args_off;
    cur_boot_args.top_of_kernel_data = load + shift + b->top_off;
    heap_base = (void *)(load + shift + HEAP);
    map_entry(1, "DeviceTree", load - b->below, b->dt_size);
    map_entry(1, "TrustCache", load - b->below + b->dt_size, 0x60000);
    map_entry(1, "SEPFW", load + shift + b->sepfw_off, 0x5ac000);
    if (b->preoslog_off)
        map_entry(1, "preoslog", load + shift + b->preoslog_off, 0x40000);
    map_entry(1, "BootArgs", boot_args_addr, SZ_16K);
}
static void boot_armed(u64 load, u64 armed) { boot_for(&J616S, load, armed); }
static void boot(u64 load) { boot_armed(load, ARMED); }
static void boot_j616c(u64 load) { boot_for(&J616C, load, ARMED); }

static void make_input(void)
{
    assert(!fdt_create_empty_tree(input, sizeof(input)));
    assert(fdt_add_subnode(input, 0, "chosen") >= 0);
    assert(!fdt_add_mem_rsv(input, 0x10bd1474000UL, 0x72c4000));
    assert(!fdt_pack(input));
}

/* kboot_prepare_dt() from the window to the end check, as test_t6040_hibernate_layout.py has it */
static int prepare_dt(void)
{
    if (!ctxr_exec_os_may_start())
        return -1;
    kboot_decide_hibernate_layout(input);
    assert(!fdt_open_into(input, dt, sizeof(blob)));
    heap_base = (u8 *)heap_base + 0x60000;
    if (dt_reserve_hibernate_layout())
        return -1;
    assert(!fdt_add_mem_rsv(dt, (u64)heap_base - 0x60000, 0x60000));
    int node = fdt_path_offset(dt, "/chosen");
    assert(node >= 0);
    if (dt_set_ctxr_exec_window(node))
        return -1;
    if (dt_set_hibernate_layout(node))
        return -1;
    assert(!fdt_pack(dt));
''' + "%(end_check)s" + r'''
    return 0;
}

/* ctxr_exec_max_kernel_span(), asked first, agrees with the window decided on, fixed or moving. */
static bool window(u64 *base, u64 *size)
{
    u64 span = 0;
    bool first = !window_checked, fits = ctxr_exec_max_kernel_span(&span);
    *base = *size = 0;
    bool found = ctxr_exec_window(base, size);
    if (first && confined)
        assert(fits == found && (!fits || span == *size));
    return found;
}

/* The window above aura's slot, as without hib=1 */
static void moving(u64 load, u64 *start, u64 *end)
{
    *start = ALIGN_UP(load + 0x10000 + 16 * SZ_1M, 2 * SZ_1M);
    *end = *start + WINDOW;
}

static void chosen_u64s(const char *name, u64 *out, int n)
{
    int len;
    const fdt64_t *v = fdt_getprop(dt, fdt_path_offset(dt, "/chosen"), name, &len);
    assert(v && len == n * 8);
    for (int i = 0; i < n; i++)
        out[i] = fdt64_ld(&v[i]);
}

static void check_chosen_window(u64 base, u64 size)
{
    u64 aurora[2], linux_win[2];
    chosen_u64s("aurora,ctxr-exec-window", aurora, 2);
    chosen_u64s("linux,exec-window", linux_win, 2);
    assert(aurora[0] == base && aurora[1] == size);
    assert(!memcmp(aurora, linux_win, sizeof(aurora)));
}

int main(void)
{
    u64 base, size, s, e;
    make_input();
    _Static_assert(FIXED_END - FIXED == 96 * SZ_1M, "this object's fixed window is 96 MiB");
    /* Why the slot moved from 288 MiB: the highest object's heap reaches past it. */
    _Static_assert(LOAD_MAX + HEAP > LO + 288 * SZ_1M && LOAD_MAX + HEAP + 31 * SZ_1M < SLOT,
                   "the slot clears the highest object's heap by 31 MiB");

    /*
     * Without hib=1 the two EL2 boots come out as aura logged them, to the byte, and nothing about
     * a fixed window is said.
     */
    boot(0x10005904000UL);
    assert(window(&base, &size) && base == 0x10006a00000UL && size == WINDOW);
    assert(!strcmp(log_text, "CTXR exec: armed [0x10005810000, 0x1000eb10000)\n"
                             "CTXR exec: OS window [0x10006a00000, 0x1000ea00000); 0x110000 armed "
                             "bytes above it stay reserved\n"));
    assert(!ctxr_exec_window_is_fixed());
    boot(0x10005cbc000UL);
    assert(window(&base, &size) && base == 0x10006e00000UL && size == WINDOW);
    assert(!strcmp(log_text, "CTXR exec: armed [0x10005bc8000, 0x1000eec8000)\n"
                             "CTXR exec: OS window [0x10006e00000, 0x1000ee00000); 0xc8000 armed "
                             "bytes above it stay reserved\n"));

    /* Every placement without hib=1, and with hib=0 after hib=1: the window above aura's slot. */
    for (u64 load = LOAD_MIN - 16 * SZ_1M; load <= LOAD_MAX + 16 * SZ_1M; load += SZ_16K) {
        for (int again = 0; again < 2; again++) {
            boot(load);
            if (again) {
                kboot_request_hibernate_layout(true);
                kboot_request_hibernate_layout(false);
            }
            moving(load, &s, &e);
            assert(window(&base, &size) && base == s && base + size == e);
            assert(!ctxr_exec_window_is_fixed() && !strstr(log_text, "fixed") &&
                   !strstr(log_text, "iBoot places it"));
        }
    }

    /*
     * hib=1 on every placement iBoot can choose: one window, the same on every boot, inside what
     * every one of them arms and above aura's slot; and the same hibernation layout around it.
     */
    unsigned placements = 0;
    static unsigned char first[4 << 20];
    u32 first_size = 0;
    for (u64 load = LOAD_MIN; load <= LOAD_MAX; load += SZ_16K, placements++) {
        boot(load);
        kboot_request_hibernate_layout(true);
        if (prepare_dt()) {
            fprintf(stderr, "load 0x%%lx:\n%%s\n", load, log_text);
            assert(0);
        }
        assert(window(&base, &size) && base == FIXED && base + size == FIXED_END);
        assert(ctxr_exec_window_is_fixed() && strstr(log_text, "fixed OS window"));
        assert(strstr(log_text, "iBoot places it at +0x1014000 to +0x3010000\n"));
        assert(load - BELOW < FIXED && FIXED_END <= load + ARMED);
        assert(load + 0x10000 + 16 * SZ_1M <= FIXED);
        assert(hib_dt_base == SLOT && hib_heap_end == END && hib_window_base == FIXED &&
               hib_window_end == FIXED_END && strstr(log_text, "hib: fixed layout: RAM"));
        u64 layout[2], slot;
        chosen_u64s("aura,hibernate-layout", layout, 2);
        chosen_u64s("aura,hibernate-dt", &slot, 1);
        check_chosen_window(FIXED, FIXED_END - FIXED);
        assert(layout[0] == RAM && layout[1] == END && slot == SLOT);
        uint64_t a, sz;
        int n = fdt_num_mem_rsv(input);
        assert(!fdt_get_mem_rsv(dt, n, &a, &sz) && a == RAM && a + sz == FIXED);
        assert(!fdt_get_mem_rsv(dt, n + 1, &a, &sz) && a == FIXED_END && a + sz == END);
        /* What this model puts in the tree is all fixed: the tree is the same on every boot. */
        if (!first_size) {
            first_size = fdt_totalsize(dt);
            memcpy(first, dt, first_size);
        }
        assert(fdt_totalsize(dt) == first_size && !memcmp(first, dt, first_size));
    }
    assert(placements == (LOAD_MAX - LOAD_MIN) / SZ_16K + 1);

    /* The two EL2 boots with hib=1: the fixed window. */
    boot(0x10005904000UL);
    kboot_request_hibernate_layout(true);
    assert(window(&base, &size) && base == 0x10008200000UL && size == 96 * SZ_1M);
    assert(strstr(log_text, "CTXR exec: aura at 0x10005914000 = 0x10004000000 + 0x1914000, iBoot "
                            "places it at +0x1014000 to +0x3010000\n"
                            "CTXR exec: fixed OS window [0x10008200000, 0x1000e200000); 0x910000 "
                            "armed bytes above it stay reserved\n"));
    boot(0x10005cbc000UL);
    kboot_request_hibernate_layout(true);
    assert(window(&base, &size) && base == 0x10008200000UL && size == 96 * SZ_1M);

    /*
     * Past iBoot's range, as far as the window still fits it: the same window, said to be outside.
     * Further out it doesn't fit, the OS gets the window above aura's slot, and kboot gives no
     * layout, so Linux won't hibernate on that boot.
     */
    static const struct { u64 load; bool fits; const char *why; } outside[] = {
        {LO + 0x31f0000UL, true, NULL},
        {LO + 0x31f4000UL, false, "aura is not inside CTXR_D and its slot"},
        {LO + 0xff4000UL, true, NULL},
        {LO + 0xff0000UL, false, "this Stage 1 did not arm a large enough window"},
    };
    for (size_t i = 0; i < ARRAY_SIZE(outside); i++) {
        u64 load = outside[i].load;
        boot(load);
        kboot_request_hibernate_layout(true);
        assert(!prepare_dt());
        assert(strstr(log_text, "(this boot is outside that)"));
        if (outside[i].fits) {
            assert(window(&base, &size) && base == FIXED && hib_heap_end == END);
            continue;
        }
        moving(load, &s, &e);
        assert(window(&base, &size) && base == s && base + size == e);
        check_chosen_window(s, e - s);
        assert(strstr(log_text, outside[i].why) && strstr(log_text, "no fixed window"));
        assert(strstr(log_text, "the CTXR exec window is not at a fixed address") &&
               strstr(log_text, "Linux will not hibernate") && !hib_heap_end && !hib_dt_base);
        assert(!fdt_getprop(dt, fdt_path_offset(dt, "/chosen"), "aura,hibernate-layout", NULL));
    }

    /* Padded for 256 MiB: still 128 MiB, at the same fixed base. */
    for (u64 load = LOAD_MIN; load <= LOAD_MAX; load += 61 * SZ_16K) {
        boot_armed(load, ARMED + WINDOW);
        kboot_request_hibernate_layout(true);
        assert(window(&base, &size) && base == FIXED && size == WINDOW && ctxr_exec_window_is_fixed());
        assert(base + size <= load + ARMED + WINDOW);
    }

    /* An unpadded object: no fixed window, and the boot stops as it does without hib=1. */
    boot_armed(LOAD_MIN, 0x508000);
    kboot_request_hibernate_layout(true);
    assert(!window(&base, &size) && !ctxr_exec_os_may_start());
    assert(strstr(log_text, "too small for a window every placement arms") &&
           strstr(log_text, "did not arm a large enough window"));

    /* Another chip doesn't get the fixed window; its hib=1 is refused as before. */
    static const int unsupported_chips[] = {T8140, T6050};
    for (size_t i = 0; i < ARRAY_SIZE(unsupported_chips); i++) {
        boot(0x10005904000UL);
        chip_id = unsupported_chips[i];
        kboot_request_hibernate_layout(true);
        moving(0x10005904000UL, &s, &e);
        assert(window(&base, &size) && base == s && !ctxr_exec_window_is_fixed());
    }

    /*
     * ESP Stage 2 default policy: T6040 gets the fixed window by default, while T6041 (J616c)
     * stays opt-in (moving window unless hib=1 is requested).
     */
    boot(0x10005904000UL);
    kboot_request_hibernate_layout_default();
    assert(!prepare_dt() && window(&base, &size) && base == FIXED && base + size == FIXED_END &&
           ctxr_exec_window_is_fixed());

    boot_j616c(J616C_LOAD);
    kboot_request_hibernate_layout_default();
    moving(J616C_LOAD, &s, &e);
    assert(window(&base, &size) && base == s && base + size == e && !ctxr_exec_window_is_fixed());

    /*
     * T6041 (J616c): full 2048-slide sweep over every 16 KiB placement iBoot can choose produces
     * the identical [0x10008200000, 0x1000e200000) fixed window, layout, and FDT bytes.
     */
    boot_j616c(J616C_LOAD);
    moving(J616C_LOAD, &s, &e);
    assert(window(&base, &size) && base == s && base + size == e && !ctxr_exec_window_is_fixed());

    unsigned j616c_n = 0;
    u32 j616c_len = 0;
    for (u64 load = J616C_LOAD_MIN; load <= LOAD_MAX; load += SZ_16K, j616c_n++) {
        u64 jl[2], js;
        uint64_t ra, rs;
        boot_j616c(load);
        kboot_request_hibernate_layout(true);
        assert(!prepare_dt() && window(&base, &size) && base == FIXED && base + size == FIXED_END);
        assert(ctxr_exec_window_is_fixed() && !strstr(log_text, "(this boot is outside that)"));
        assert(hib_dt_base == SLOT && hib_heap_end == END && hib_window_base == FIXED &&
               hib_window_end == FIXED_END);
        chosen_u64s("aura,hibernate-layout", jl, 2);
        chosen_u64s("aura,hibernate-dt", &js, 1);
        check_chosen_window(FIXED, FIXED_END - FIXED);
        assert(jl[0] == J616C.ram && jl[1] == END && js == SLOT);
        int base_rsv = fdt_num_mem_rsv(input);
        assert(!fdt_get_mem_rsv(dt, base_rsv, &ra, &rs) && ra == J616C.ram && ra + rs == FIXED);
        assert(!fdt_get_mem_rsv(dt, base_rsv + 1, &ra, &rs) && ra == FIXED_END && ra + rs == END);
        if (!j616c_len) {
            j616c_len = fdt_totalsize(dt);
            memcpy(first, dt, j616c_len);
        }
        assert(fdt_totalsize(dt) == j616c_len && !memcmp(first, dt, j616c_len));
    }
    assert(j616c_n == 2048);

    /*
     * T8132 (J713): the moving window without hib=1, and with it the same window and layout on
     * every placement. RAM and the carveouts are those of a live 24 GiB J713's ADT.
     */
    {
        const u64 j713_ram = 0x10002780000UL, j713_size = 0x5daa18000UL;
        unsigned int n = 0;

        for (u64 load = LOAD_MIN; load <= LOAD_MAX; load += SZ_16K, n++) {
            for (int hib = 0; hib < 2; hib++) {
                u64 jl[2], js;

                boot(load);
                chip_id = T8132;
                cur_boot_args.phys_base = j713_ram;
                cur_boot_args.mem_size = j713_size;
                map_count[2] = 0;
                map_entry(2, "region-id-1", 0x10000000000UL, 0x4000);
                map_entry(2, "region-id-25", 0x10001cd8000UL, 0xaa8000);
                map_entry(2, "region-id-24", j713_ram, j713_size);
                map_entry(2, "region-id-45", LO, 512 * SZ_1M);
                map_entry(2, "region-id-46", LO + 512 * SZ_1M, 480 * SZ_1M);
                map_entry(2, "region-id-48", 0x10042100000UL, 0x20000000);
                map_entry(2, "region-id-167", 0x100b4004000UL, 0x9c00000);
                map_entry(2, "region-id-4", 0x105dd198000UL, 0x2070000);
                map_entry(2, "region-id-14", 0x105e1be8000UL, 0x3f70000);
                map_entry(2, "region-id-2", 0x105e6da4000UL, 0x19000000);
                kboot_request_hibernate_layout_default();
                if (!hib) {
                    moving(load, &s, &e);
                    assert(window(&base, &size) && base == s && !ctxr_exec_window_is_fixed());
                    continue;
                }
                kboot_request_hibernate_layout(true);
                assert(!prepare_dt() && window(&base, &size) && base == FIXED &&
                       base + size == FIXED_END && ctxr_exec_window_is_fixed());
                chosen_u64s("aura,hibernate-layout", jl, 2);
                chosen_u64s("aura,hibernate-dt", &js, 1);
                assert(jl[0] == j713_ram && jl[1] == END && js == SLOT);
            }
        }
        assert(n >= 1980);
    }

    /* Asked for once the window was looked up: too late, and no layout on that boot. */
    boot(0x10005904000UL);
    assert(window(&base, &size));
    assert(!ctxr_exec_request_fixed_window(true));
    kboot_request_hibernate_layout(true);
    assert(!prepare_dt() && !ctxr_exec_window_is_fixed() &&
           strstr(log_text, "the CTXR exec window is not at a fixed address") && !hib_heap_end);

    /* Unknown RAM: no fixed window. */
    boot(0x10005904000UL);
    cur_boot_args.phys_base = 0;
    kboot_request_hibernate_layout(true);
    assert(window(&base, &size) && !ctxr_exec_window_is_fixed() &&
           strstr(log_text, "the start of RAM is not known"));

    /* T8142 (J815): full 2048-slide sweep under the padded Stage 1 fixed window. */
    {
        const u64 j815_ram = 0x10003058000UL;
        const u64 j815_size = 0x7d84a8000UL;
        const u64 j815_slot = LO + 432 * SZ_1M;
        const u64 j815_end = LO + 512 * SZ_1M;
        unsigned int j815_placements = 0;

        for (u64 load = LOAD_MIN; load <= LOAD_MAX; load += SZ_16K) {
            boot(load);
            chip_id = T8142;
            cur_boot_args.phys_base = j815_ram;
            cur_boot_args.mem_size = j815_size;
            memset(map_count, 0, sizeof(map_count));
            map_entry(2, "region-id-1", 0x10000000000UL, 0x4000);
            map_entry(2, "region-id-25", 0x1000232c000UL, 0xd2c000UL);
            map_entry(2, "region-id-24", j815_ram, j815_size);
            map_entry(2, "region-id-45", LO, 512 * SZ_1M);
            map_entry(2, "region-id-46", LO + 512 * SZ_1M, 480 * SZ_1M);
            map_entry(2, "region-id-353", j815_ram, (LO + 512 * SZ_1M) - j815_ram);
            map_entry(1, "DeviceTree", load - BELOW, 0x94000);
            map_entry(1, "TrustCache", load - BELOW + 0x94000, 0x60000);
            map_entry(1, "SEPFW", load + ARMED + 0x84000, 0x5ac000);
            map_entry(1, "BootArgs", boot_args_addr, SZ_16K);
            heap_base = (void *)(load + 0x15000000UL); /* direct boot= heap */

            kboot_request_hibernate_layout(true);
            assert(!prepare_dt() && ctxr_exec_window_is_fixed());
            assert(window(&base, &size) && base == FIXED && size == FIXED_END - FIXED);
            assert(hib_dt_base == j815_slot && hib_heap_end == j815_end);
            u64 lay[2], dt_slot;
            chosen_u64s("aura,hibernate-layout", lay, 2);
            chosen_u64s("aura,hibernate-dt", &dt_slot, 1);
            assert(lay[0] == j815_ram && lay[1] == j815_end && dt_slot == j815_slot);
            j815_placements++;
        }
        assert(j815_placements > 1900);
        printf("T8142 %%u placements\n", j815_placements);
    }

    /* Mixed CTXR controls in hib_fixed_range_taken(): lock-only CTXR_B inside the fixed slot is
     * unarmed and allowed; active or CTL-faulting (even returning 0) CTXR_B refuses hibernation. */
    boot(0x10005904000ULL);
    SYS_IMP_APL_CTXR_B_LWR_EL1 = SLOT; SYS_IMP_APL_CTXR_B_UPR_EL1 = SLOT + 0x3000;
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 = 0xc000000000000000ULL;
    kboot_request_hibernate_layout(true);
    assert(!prepare_dt() && hib_heap_end == END && hib_dt_base == SLOT);

    boot(0x10005904000ULL);
    SYS_IMP_APL_CTXR_B_LWR_EL1 = SLOT; SYS_IMP_APL_CTXR_B_UPR_EL1 = SLOT + 0x3000;
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 = 0xc000000000aa02aaULL;
    kboot_request_hibernate_layout(true);
    assert(!prepare_dt() && !hib_heap_end && strstr(log_text, "meets CTXR/CTRR range 1"));

    boot(0x10005904000ULL);
    SYS_IMP_APL_CTXR_B_LWR_EL1 = SLOT; SYS_IMP_APL_CTXR_B_UPR_EL1 = SLOT + 0x3000;
    SYS_IMP_APL_ACC_CTXR_B_CTL_EL2 = 0;
    fault_reg = &SYS_IMP_APL_ACC_CTXR_B_CTL_EL2; fault_value = 0;
    kboot_request_hibernate_layout(true);
    assert(!prepare_dt() && !hib_heap_end && strstr(log_text, "meets CTXR/CTRR range 1"));
    fault_reg = NULL; fault_value = 0xacce5515abad1deaULL;

    printf("%%u placements\n", placements);
    fputs(log_text, stdout);
    puts("T6040 fixed window PASS");
    return 0;
}
'''


def build(tmp_path):
    kboot = (REPO / "src/kboot.c").read_text()
    heap = (REPO / "src/heapblock.c").read_text()
    ctxr = (REPO / "src/ctxr_exec.c").read_text()
    header = (REPO / "src/ctxr_exec.h").read_text()
    start = header.index("enum ctxr_range {")
    source = HARNESS % {
        "ranges": header[start:header.index("};", start) + 2],
        "ctxr_range": function(ctxr, "ctxr_range"),
        "window": ctxr[ctxr.index("#define CTXR_EXEC_AURA_SLOT"):],
        # The boot's check of data/execute-window.json against the probe, with the header the
        # build generates from it.
        "expected": subprocess.run([sys.executable, str(REPO / "tools/execute_window.py"), "c-header"],
                                   check=True, capture_output=True, text=True).stdout +
                    re.search(r"^static void ctxr_exec_check_expected\(bool confined\)\n\{.*?\n\}\n",
                              ctxr, re.M | re.S)[0],
        "raise_base": function(heap, "heapblock_raise_base"),
        "emit_window": function(kboot, "dt_set_ctxr_exec_window"),
        "block": hibernation_block(kboot),
        "end_check": prepare_dt_end_check(kboot),
    }
    source_file = tmp_path / "t6040-fixed-window.c"
    source_file.write_text(source)
    binary = tmp_path / "t6040-fixed-window"
    libfdt = REPO / "src/libfdt"
    sources = [libfdt / name for name in (
        "fdt.c", "fdt_addresses.c", "fdt_empty_tree.c", "fdt_ro.c",
        "fdt_rw.c", "fdt_strerror.c", "fdt_sw.c", "fdt_wip.c",
    )]
    subprocess.run(
        ["cc", "-std=gnu11", "-D_GNU_SOURCE", "-DESP_STAGE2", "-Wall", "-Wextra", "-Werror",
         "-Wno-unused-function", "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined",
         "-I", str(libfdt), str(source_file), *map(str, sources), "-o", str(binary)],
        check=True,
    )
    return binary


def test_t6040_fixed_window(tmp_path):
    result = subprocess.run([str(build(tmp_path))], capture_output=True, text=True)
    assert result.returncode == 0 and "T6040 fixed window PASS" in result.stdout, \
        result.stdout[-4000:] + result.stderr[-4000:]


def test_fixed_window_is_asked_for_before_the_window_is_found():
    # The hib= line is read with the payloads, before kboot_prepare_dt() looks the window up.
    kboot = (REPO / "src/kboot.c").read_text()

    def body(signature):
        start = kboot.index(signature)
        return kboot[start:kboot.index("\n}\n", start)]

    uses_ctxr = body("static bool hib_chip_uses_ctxr_window(void)\n{")
    assert "#ifdef ESP_STAGE2" in uses_ctxr
    assert "if (chip_id == T6041 || chip_id == T8132)" in uses_ctxr
    assert "return chip_id == T6040 || chip_id == T8142;" in uses_ctxr
    target_gated = body("static bool hib_chip_target_dt_gated(void)\n{")
    assert "return chip_id == T8103 || chip_id == T8112;" in target_gated
    supported = body("static bool hib_chip_supported(void)\n{")
    assert "return hib_chip_uses_ctxr_window() || hib_chip_target_dt_gated();" in supported
    default_on = body("static bool hib_chip_default_on(void)\n{")
    assert "return chip_id == T6040 || chip_id == T8142;" in default_on
    request_default = body("void kboot_request_hibernate_layout_default(void)\n{")
    assert "if (hib_chip_default_on() || hib_chip_target_dt_gated())" in request_default
    assert "kboot_request_hibernate_layout(true);" in request_default
    assert "hib_explicit = false;" in request_default
    request = body("void kboot_request_hibernate_layout(bool on)\n{")
    assert "ctxr_exec_request_fixed_window(on && hib_chip_uses_ctxr_window());" in request
    refused = body("static const char *hib_layout_refused(")
    assert "if (!hib_chip_supported())" in refused
    assert "#ifdef ESP_STAGE2" in refused
    assert "only known for T6040, T6041, T8103, T8112, T8132, and T8142" in refused
    assert "only known for T6040, T8103, T8112, and T8142" in refused
    assert refused.index("ctxr_exec_window(&win, &win_size)") < \
        refused.index("!ctxr_exec_window_is_fixed()")
    ctxr = (REPO / "src/ctxr_exec.c").read_text()
    # Only the window search and ctxr_exec_max_kernel_span(), which foretells its answer, read the
    # request; nothing else changes the window it gives.
    assert ctxr.count("fixed_requested") == 4
    assert ctxr.count("window_fixed = true;") == 1
