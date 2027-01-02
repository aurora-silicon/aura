# SPDX-License-Identifier: MIT
"""Verify parallel SMP bring-up, fan-out calls, race-free mitigations, and kernel parking."""

from test_locked_dart_tables import function
from test_smp_timeouts import REPO, compile_and_run


def _extract_void_fn(source, name):
    begin = source.index(f"{name}(")
    begin = source.rfind("\n", 0, begin) + 1
    end = source.index("\n}\n", begin) + 3
    return source[begin:end]


def test_smp_call_all_sync0_parallel_fanout_and_errors(tmp_path):
    smp = (REPO / "src/smp.c").read_text()
    table = smp[smp.index("struct spin_table {"):smp.index("void *_reset_stack")]
    bodies = "\n".join(function(smp, name) for name in (
        "smp_has_pending_calls", "smp_call_all_sync0_timed", "smp_call_all_sync0"))
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint8_t u8;
#define MAX_CPUS 32
#define SMP_TIMEOUT -2
#define SMP_SETUP_JOIN_MS 5000
static int sev_count, ipi_count;
static u64 ipi_mask;
#define sysop(op) do { if (!strcmp(op, "sev")) on_sev(); else on_barrier(op); } while (0)
''' + table + r'''
static struct spin_table spin_table[MAX_CPUS];
static int boot_cpu_idx = 0;
/* This CPU completes after the last poll; its result needs a barrier after target reads 0. */
static int race_cpu = -1;
static u64 race_after;
static bool wfe_mode = true, coherent = true;
static u64 ticks, complete_at[MAX_CPUS], fake_retvals[MAX_CPUS];
static int boot_calls;
static bool boot_saw_all_queued;
static u64 expected_fanout_mask;

static bool mmu_coherent(void) { return coherent; }

static void on_barrier(const char *op)
{
    if (race_cpu < 0 || ticks < race_after)
        return;
    if (spin_table[race_cpu].target) {
        assert(!strcmp(op, "dmb sy"));
        spin_table[race_cpu].target = 0;
    } else {
        spin_table[race_cpu].retval = fake_retvals[race_cpu];
    }
}

static void on_sev(void)
{
    sev_count++;
    /* Every target secondary must be queued BEFORE the single SEV fires. */
    for (int i = 0; i < MAX_CPUS; i++) {
        if (expected_fanout_mask & (1ULL << i))
            assert(spin_table[i].target != 0);
    }
}

static void smp_send_ipi(int cpu)
{
    ipi_count++;
    ipi_mask |= 1ULL << cpu;
    /* In IPI mode, all target slots must be populated before ANY IPI is sent. */
    for (int i = 0; i < MAX_CPUS; i++) {
        if (expected_fanout_mask & (1ULL << i))
            assert(spin_table[i].target != 0);
    }
}

static u64 get_ticks(void)
{
    ticks += 500;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (spin_table[i].target && ticks >= complete_at[i]) {
            spin_table[i].flag++;
            spin_table[i].retval = fake_retvals[i];
            spin_table[i].target = 0;
        }
    }
    return ticks;
}

static u64 ticks_to_msecs(u64 value) { return value; }

static void void_cb(void)
{
    boot_calls++;
    boot_saw_all_queued = true;
    for (int i = 0; i < MAX_CPUS; i++) {
        if ((expected_fanout_mask & (1ULL << i)) && !spin_table[i].target)
            boot_saw_all_queued = false;
    }
}

static u64 val_cb(void)
{
    void_cb();
    return 0x1000ULL + (u64)boot_cpu_idx;
}

static void old_cb(void) {}
''' + bodies + r'''
static void setup_alive(int count)
{
    memset(spin_table, 0, sizeof(spin_table));
    sev_count = ipi_count = boot_calls = 0;
    ipi_mask = 0;
    ticks = 0;
    coherent = true;
    boot_saw_all_queued = false;
    expected_fanout_mask = 0;
    race_cpu = -1;
    for (int i = 0; i < MAX_CPUS; i++) {
        complete_at[i] = 1000;
        fake_retvals[i] = 0x2000ULL + (u64)i;
    }
    for (int i = 0; i < count; i++) {
        spin_table[i].flag = 1;
        if (i != boot_cpu_idx)
            expected_fanout_mask |= 1ULL << i;
    }
}

int main(void)
{
    u64 retvals[MAX_CPUS];
    int errors[MAX_CPUS];

    /* 1. 18-core WFE fan-out: all 17 secondaries queued before ONE sev, boot runs concurrently. */
    wfe_mode = true;
    setup_alive(18);
    fake_retvals[5] = 0; /* zero retval is valid, not an error */
    assert(smp_call_all_sync0_timed(val_cb, true, SMP_SETUP_JOIN_MS, retvals, errors) == 0);
    assert(sev_count == 1 && ipi_count == 0);
    assert(boot_calls == 1 && boot_saw_all_queued);
    assert(retvals[0] == 0x1000ULL && retvals[5] == 0 && retvals[17] == 0x2011ULL);
    for (int i = 0; i < 18; i++)
        assert(errors[i] == 0);
    assert(!smp_has_pending_calls());

    /* 2. 18-core IPI fan-out: all 17 secondaries queued before any IPI is sent. */
    wfe_mode = false;
    setup_alive(18);
    assert(smp_call_all_sync0(void_cb, errors) == 0);
    assert(sev_count == 0 && ipi_count == 17 && ipi_mask == expected_fanout_mask);
    assert(boot_calls == 1 && boot_saw_all_queued);
    assert(!smp_has_pending_calls());

    /* 3. Busy slot joined without overwriting; healthy siblings still execute in parallel. */
    wfe_mode = true;
    setup_alive(8);
    spin_table[3].target = (u64)old_cb;
    spin_table[3].args[0] = 0xaa;
    spin_table[3].args[3] = 0xdd;
    complete_at[3] = 2000;
    assert(smp_call_all_sync0_timed(val_cb, true, SMP_SETUP_JOIN_MS, retvals, errors) == -1);
    assert(sev_count == 1 && !smp_has_pending_calls());
    assert(errors[3] == -1 && spin_table[3].args[0] == 0xaa && spin_table[3].args[3] == 0xdd);
    for (int i = 1; i < 8; i++)
        if (i != 3)
            assert(errors[i] == 0 && retvals[i] == 0x2000ULL + (u64)i);

    /* 4. Busy slot that stays stuck past timeout returns SMP_TIMEOUT and preserves slot. */
    setup_alive(8);
    spin_table[3].target = (u64)old_cb;
    spin_table[3].args[0] = 0xbb;
    complete_at[3] = UINT64_MAX;
    assert(smp_call_all_sync0_timed(val_cb, true, 2000, retvals, errors) == SMP_TIMEOUT);
    assert(errors[3] == SMP_TIMEOUT && spin_table[3].target == (u64)old_cb);
    assert(spin_table[3].args[0] == 0xbb && smp_has_pending_calls());
    for (int i = 1; i < 8; i++)
        if (i != 3)
            assert(errors[i] == 0 && !spin_table[i].target);

    /* 5. Multiple hung CPUs share ONE timeout window (not N * timeout_ms). */
    setup_alive(8);
    complete_at[2] = complete_at[4] = complete_at[6] = UINT64_MAX;
    assert(smp_call_all_sync0_timed(val_cb, false, 2000, retvals, errors) == SMP_TIMEOUT);
    assert(ticks <= 3500);
    assert(boot_calls == 0);
    assert(errors[2] == SMP_TIMEOUT && errors[4] == SMP_TIMEOUT && errors[6] == SMP_TIMEOUT);
    assert(errors[1] == 0 && errors[3] == 0 && errors[5] == 0 && errors[7] == 0);
    assert(smp_has_pending_calls());

    /* 6. Completion exactly on the deadline tick succeeds. */
    setup_alive(4);
    complete_at[2] = 2500; /* ticks advances 500 -> 1000 -> 1500 -> 2000 -> 2500 */
    assert(smp_call_all_sync0_timed(val_cb, false, 2000, retvals, errors) == 0);
    assert(errors[2] == 0 && retvals[2] == 0x2002ULL && !smp_has_pending_calls());

    /* 7. MMU off rejects every secondary without dispatching or waking. */
    setup_alive(4);
    coherent = false;
    expected_fanout_mask = 0;
    assert(smp_call_all_sync0(void_cb, errors) == -1);
    assert(sev_count == 0 && ipi_count == 0 && boot_calls == 1);
    for (int i = 1; i < 4; i++)
        assert(errors[i] == -1 && !spin_table[i].target);

    /* 8. Single-core boot (no alive secondaries). */
    setup_alive(1);
    assert(smp_call_all_sync0_timed(val_cb, true, SMP_SETUP_JOIN_MS, retvals, errors) == 0);
    assert(sev_count == 0 && ipi_count == 0 && boot_calls == 1 && retvals[0] == 0x1000ULL);

    /* 9. Completion between the last poll and the final check returns the result, not stale data. */
    setup_alive(4);
    complete_at[2] = UINT64_MAX;
    spin_table[2].retval = 0xdeadULL;
    race_cpu = 2;
    race_after = 2500; /* started = 500, so the 2000 ms window closes at 2500 */
    assert(smp_call_all_sync0_timed(val_cb, false, 2000, retvals, errors) == 0);
    assert(errors[2] == 0 && retvals[2] == 0x2002ULL && !smp_has_pending_calls());

    return 0;
}
'''
    compile_and_run(tmp_path, "smp-call-all-parallel", harness)


def test_smp_start_secondaries_parallel_and_fallbacks(tmp_path):
    smp = (REPO / "src/smp.c").read_text()
    table = smp[smp.index("struct spin_table {"):smp.index("void *_reset_stack")]
    bodies = "\n".join((
        _extract_void_fn(smp, "smp_secondary_entry"),
        function(smp, "smp_start_cpu"),
        function(smp, "smp_can_start_parallel"),
        function(smp, "smp_start_secondaries"),
    ))
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef unsigned long u64;
typedef uint32_t u32;
typedef uint8_t u8;
#define MAX_CPUS 36
#define MAX_EL3_CPUS 4
#define SECONDARY_STACK_SIZE 0x1000
#define DUMMY_STACK_SIZE 0x100
#define BIT(n) (1ULL << (n))
#define SMP_MPIDR_MATCH_AFF01 BIT(32)
#define RVBAR_LOCK 1UL
#define FIELD_GET(mask, x) (!!((x) & (mask)))
#define T8142 0x8142
#define T8152 0x8152
#define T6050 0x6050
#define AIC_IPI_MASK_SET 0
#define AIC_IPI_SELF 0
#define AIC_IPI_ACK 0
#define AIC_IPI_OTHER 0
#define AIC_IPI_MASK_CLR 0
#define SYS_IMP_APL_IPI_SR_EL1 0
#define TPIDR_EL1 1
#define TPIDR_EL2 2
#define DAIF 3
#define SCTLR_EL1 4
#define SCTLR_EL2 5
#define HCR_EL2 6
#define SCTLR_M 1
#define SCTLR_C 4
#define SCTLR_I 0x1000
#define S2R_OS_HCR 0
#define MPIDR_EL1 7
''' + table + r'''
struct cpu_info { bool valid; u8 die, cluster, core; u32 reg; u64 impl_reg; };
struct smp_reset_stack { u64 mpidr, stack; };
struct kernel_park_slot { u64 release, ready, sctlr; };
static struct spin_table spin_table[MAX_CPUS];
static struct cpu_info cpu_info[MAX_CPUS];
static int cpu_nodes[MAX_CPUS];
static struct smp_reset_stack smp_reset_stacks[MAX_CPUS];
static struct kernel_park_slot kernel_park[MAX_CPUS];
static u8 secondary_stacks[MAX_CPUS][SECONDARY_STACK_SIZE];
static u8 secondary_stacks_el3[MAX_EL3_CPUS][SECONDARY_STACK_SIZE];
static u8 dummy_stack[DUMMY_STACK_SIZE], dummy_stack_el1[DUMMY_STACK_SIZE];
static void *_reset_stack, *_reset_stack_el1;
static unsigned char _vectors_start[4096] __attribute__((aligned(4096)));
static int chip_id, boot_cpu_idx, target_cpu;
static u64 boot_cpu_mpidr, cpu_start_base = 0x10000, smp_start_fail_mask;
static bool smp_initialized = true, wfe_mode = true, el3_mode = false;
static struct { bool apple_sysregs_unlocked, unsafe_wfi, fast_ipi; } feat, *cpu_features = &feat;
static u64 rvbars[MAX_CPUS], hw_mpidrs[MAX_CPUS], kicked_mask;
static u64 current_mpidr;
static int stuck_cpu = -1, udelay_calls, seq_kicks_before_wait;
static bool in_secondary;
static struct smp_reset_stack saved_t8142_stacks[MAX_CPUS];

static bool has_el3(void) { return el3_mode; }
static bool in_el2(void) { return true; }
static bool smp_s2r_published(void) { return false; }
static int smp_id(void) { return 0; }
static void mmu_init_secondary_local(void) {}
static void smp_kernel_park_wait(struct kernel_park_slot *s) { (void)s; abort(); }
static void deep_wfi(void) {}
static void aic_ack(void) {}
static void aic_write(int r, int v) { (void)r; (void)v; }
static u64 pmgr_die_stride(void) { return 0x100000; }
static u32 cpu_start_bit(int i, const struct cpu_info *c) { (void)c; return (u32)(1u << (i % 32)); }
static u64 secondary_stack_top(int i) { return (u64)secondary_stacks[i] + SECONDARY_STACK_SIZE; }
static int smp_prepare_rvbar(const struct cpu_info *c) { (void)c; return 0; }
static bool t8142_prepare_reset_vector(u64 v) { (void)v; return true; }
static void smp_start_t8152(void) {}
static void smp_set_wfe_mode(bool m) { wfe_mode = m; }
static u64 read64(u64 a) { assert(a < MAX_CPUS); return rvbars[a]; }
static void write64(u64 a, u64 v) { assert(a < MAX_CPUS); rvbars[a] = v; }
static u64 mrs(int reg) { return reg == MPIDR_EL1 ? current_mpidr : 0; }
static void msr(int reg, u64 val) { (void)reg; (void)val; }
#include <setjmp.h>
static jmp_buf secondary_idle;
#define sysop(op) do { if (in_secondary && !strcmp(op, "wfe")) longjmp(secondary_idle, 1); } while (0)
static void write32(u64 a, u32 v)
{
    u64 off = (a - cpu_start_base) % 0x100000;
    if (off < 8)
        return;
    u32 die = (u32)((a - cpu_start_base) / 0x100000);
    u32 cluster = (u32)((off - 8) / 4);
    u32 core = (u32)__builtin_ctz(v);
    for (int i = 0; i < MAX_CPUS; i++) {
        if (cpu_info[i].valid && cpu_info[i].die == die && cpu_info[i].cluster == cluster &&
            cpu_info[i].core == core) {
            kicked_mask |= BIT(i);
            seq_kicks_before_wait++;
            return;
        }
    }
    assert(0);
}
static void smp_secondary_entry(void);
static void simulate_kicked_secondaries(void)
{
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!(kicked_mask & BIT(i)) || spin_table[i].flag || i == stuck_cpu)
            continue;
        /* Emulate start.S cpu_reset stack lookup (24-bit exact OR Aff1:Aff0 tag). */
        u64 mpidr = hw_mpidrs[i] & 0xffffff;
        u64 tag = (mpidr & 0xffff) | SMP_MPIDR_MATCH_AFF01;
        u64 found_stack = 0;
        if (!el3_mode) {
            for (int j = 0; j < MAX_CPUS; j++) {
                if (smp_reset_stacks[j].mpidr == mpidr || smp_reset_stacks[j].mpidr == tag) {
                    found_stack = smp_reset_stacks[j].stack;
                    break;
                }
            }
            assert(found_stack == secondary_stack_top(i));
        } else {
            assert(_reset_stack == secondary_stacks_el3[i] + SECONDARY_STACK_SIZE);
            assert(_reset_stack_el1 == (void *)secondary_stack_top(i));
        }
        current_mpidr = hw_mpidrs[i];
        in_secondary = true;
        if (!setjmp(secondary_idle))
            smp_secondary_entry();
        in_secondary = false;
    }
}
static void udelay(int us)
{
    assert(us == 5);
    udelay_calls++;
    if (!el3_mode) {
        if (udelay_calls == 1) {
            /* All secondaries must be kicked BEFORE the first poll sleep! */
            assert(seq_kicks_before_wait == __builtin_popcountll(kicked_mask));
            simulate_kicked_secondaries();
        }
    } else {
        /* Sequential EL3 mode kicks one core at a time. */
        simulate_kicked_secondaries();
    }
}
''' + bodies + r'''
static void reset_common(void)
{
    memset(spin_table, 0, sizeof(spin_table));
    memset(cpu_info, 0, sizeof(cpu_info));
    memset(cpu_nodes, 0, sizeof(cpu_nodes));
    for (int i = 0; i < MAX_CPUS; i++) {
        smp_reset_stacks[i] = (struct smp_reset_stack){~0ULL, 0};
        rvbars[i] = (u64)_vectors_start | RVBAR_LOCK;
        hw_mpidrs[i] = 0;
    }
    kicked_mask = 0;
    udelay_calls = seq_kicks_before_wait = 0;
    stuck_cpu = -1;
    el3_mode = false;
    feat.apple_sysregs_unlocked = false;
    feat.unsafe_wfi = true;
    feat.fast_ipi = true;
}

int main(void)
{
    /* 1. M5 Ultra (T6050): 32 cores across 2 dies, Aff2=4 M-cores, Aff2=1 P-cores. */
    reset_common();
    chip_id = T6050;
    boot_cpu_idx = 0;
    int idx = 0;
    for (u8 d = 0; d < 2; d++) {
        for (u8 cl = 0; cl < 3; cl++) {
            int ncores = cl == 0 ? 6 : 5;
            for (u8 c = 0; c < ncores; c++) {
                u32 reg = (d ? 0x1000u : 0u) | ((u32)cl << 8) | c;
                u64 aff2 = cl == 0 ? 4ULL : 1ULL;
                cpu_info[idx] = (struct cpu_info){true, d, cl, c, reg, (u64)idx};
                hw_mpidrs[idx] = 0x80000000ULL | (aff2 << 16) | reg;
                idx++;
            }
        }
    }
    assert(idx == 32);
    boot_cpu_mpidr = hw_mpidrs[0];
    spin_table[0].flag = 1;
    spin_table[0].mpidr = boot_cpu_mpidr & 0xffffff;
    smp_reset_stacks[0] = (struct smp_reset_stack){spin_table[0].mpidr, 0xdead0000};
    assert(smp_can_start_parallel());
    assert(smp_start_secondaries() == 0);
    assert(seq_kicks_before_wait == 31);
    assert(udelay_calls == 1); /* Single parallel wait for all 31 secondaries! */
    for (int i = 1; i < 32; i++) {
        assert(spin_table[i].flag == 1);
        assert(spin_table[i].mpidr == (hw_mpidrs[i] & 0xffffff));
        assert(smp_reset_stacks[i].mpidr == (hw_mpidrs[i] & 0xffffff));
        assert(smp_reset_stacks[i].stack == secondary_stack_top(i));
    }

    /* 2. Partial timeout: 1 core stuck, other 30 still start, returns -1. */
    reset_common();
    chip_id = T6050;
    boot_cpu_idx = 0;
    for (int i = 0; i < 6; i++) {
        cpu_info[i] = (struct cpu_info){true, 0, (u8)(i / 3), (u8)(i % 3), (u32)((i / 3) << 8 | (i % 3)), (u64)i};
        hw_mpidrs[i] = 0x80000000ULL | ((i >= 3 ? 1ULL : 4ULL) << 16) | cpu_info[i].reg;
    }
    boot_cpu_mpidr = hw_mpidrs[0];
    spin_table[0].flag = 1;
    stuck_cpu = 3;
    assert(smp_start_secondaries() == -1);
    assert(spin_table[1].flag == 1 && spin_table[2].flag == 1 && spin_table[3].flag == 0 &&
           spin_table[4].flag == 1 && spin_table[5].flag == 1);

    /* 3. T8142: exact 24-bit smp_reset_stacks published in smp_init() are never overwritten. */
    reset_common();
    chip_id = T8142;
    boot_cpu_idx = 0;
    for (int i = 0; i < 10; i++) {
        u8 cl = i < 6 ? 0 : 1;
        u8 c = i < 6 ? (u8)i : (u8)(i - 6);
        u32 reg = ((u32)cl << 8) | c;
        cpu_info[i] = (struct cpu_info){true, 0, cl, c, reg, (u64)i};
        hw_mpidrs[i] = 0x80000000ULL | (cl ? BIT(16) : 0) | reg;
        smp_reset_stacks[i] = (struct smp_reset_stack){hw_mpidrs[i] & 0xffffff, secondary_stack_top(i)};
    }
    boot_cpu_mpidr = hw_mpidrs[0];
    spin_table[0].flag = 1;
    memcpy(saved_t8142_stacks, smp_reset_stacks, sizeof(saved_t8142_stacks));
    assert(smp_can_start_parallel());
    assert(smp_start_secondaries() == 0);
    assert(seq_kicks_before_wait == 9);
    assert(!memcmp(saved_t8142_stacks, smp_reset_stacks, sizeof(saved_t8142_stacks)));

    /* 4. EL3 falls back cleanly to sequential smp_start_cpu() and boots all cores. */
    reset_common();
    chip_id = 0x7000;
    el3_mode = true;
    feat.apple_sysregs_unlocked = true;
    boot_cpu_idx = 0;
    for (int i = 0; i < 3; i++) {
        cpu_info[i] = (struct cpu_info){true, 0, 0, (u8)i, (u32)i, (u64)i};
        hw_mpidrs[i] = 0x80000000ULL | (u64)i;
    }
    boot_cpu_mpidr = hw_mpidrs[0];
    spin_table[0].flag = 1;
    assert(!smp_can_start_parallel());
    assert(smp_start_secondaries() == 0);
    assert(udelay_calls == 2); /* Two sequential waits (one per secondary). */
    assert(spin_table[1].flag == 1 && spin_table[2].flag == 1);
    assert(spin_table[1].mpidr == 1 && spin_table[2].mpidr == 2);

    /* 5. Ambiguous / non-matching ADT reg gates off parallel start safely. */
    el3_mode = false;
    assert(smp_can_start_parallel() == true);
    /* Duplicate reg & 0xffff */
    cpu_info[2].reg = cpu_info[1].reg;
    assert(smp_can_start_parallel() == false);
    /* High bits in reg */
    cpu_info[2].reg = 0x10002;
    assert(smp_can_start_parallel() == false);
    /* Boot MPIDR mismatch */
    cpu_info[2].reg = 2;
    boot_cpu_mpidr = 0x80000005ULL;
    assert(smp_can_start_parallel() == false);

    return 0;
}
'''
    compile_and_run(tmp_path, "smp-start-parallel", harness)


def test_smp_park_for_kernel_parallel(tmp_path):
    smp = (REPO / "src/smp.c").read_text()
    table = smp[smp.index("struct spin_table {"):smp.index("void *_reset_stack")]
    park = function(smp, "smp_park_for_kernel")
    pending = function(smp, "smp_has_pending_calls")
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint8_t u8;
#define MAX_CPUS 12
#define T8152 0x8152
#define BIT(n) (1ULL << (n))
#define MPIDR_EL1 0
''' + table + r'''
struct kernel_park_slot { u64 release, ready, sctlr; u8 padding[128 - 24]; };
static struct spin_table spin_table[MAX_CPUS];
static struct kernel_park_slot kernel_park[MAX_CPUS];
static int chip_id = T8152, sev_count, fail_park_cpu = -1, bad_sctlr_cpu = -1;
static u64 polls;
static bool coherent = true;
/*
 * A parking core writes memory with its MMU off. kernel_park[] is the boot core's cached view, which
 * follows memory only once a DSB completes an earlier DC CIVAC.
 */
static struct { u64 ready, sctlr; } memory[MAX_CPUS];
static u64 cleaning;
static int dsb_count, clean_count, late_cpu = -1;
static u64 targets(void)
{
    u64 mask = 0;
    for (int i = 0; i < MAX_CPUS; i++)
        if (spin_table[i].target)
            mask |= BIT(i);
    return mask;
}
static void core_parks(int i)
{
    memory[i].ready = 1;
    memory[i].sctlr = (i == bad_sctlr_cpu) ? 0x5 : 0;
}
void smp_kernel_park(void) {}
static bool mmu_coherent(void) { return coherent; }
static bool smp_is_alive(int cpu) { return cpu >= 0 && cpu < MAX_CPUS && spin_table[cpu].flag; }
static u64 smp_get_mpidr(int cpu) { return spin_table[cpu].mpidr; }
static u64 mrs(int reg) { (void)reg; return 0x80000000ULL; }
static void dc_civac_range(void *p, size_t n)
{
    size_t i = (size_t)((struct kernel_park_slot *)p - kernel_park);
    assert(i < MAX_CPUS && n == sizeof(kernel_park[0]));
    cleaning |= BIT(i);
    clean_count++;
    if (!sev_count) {
        /* The slot is zeroed first, and no core may be started until every slot is clean. */
        assert(!kernel_park[i].ready && !kernel_park[i].sctlr && !targets());
        memory[i].ready = memory[i].sctlr = 0;
    }
}
static void on_barrier(const char *op)
{
    bool dsb = !strcmp(op, "dsb sy");
    if (dsb) {
        dsb_count++;
        if (dsb_count == 1)
            assert(cleaning == 0xffeULL && !targets());
    }
    for (int i = 0; i < MAX_CPUS; i++) {
        /* sctlr may be read ahead of ready unless a barrier separates them. */
        if (kernel_park[i].ready)
            kernel_park[i].sctlr = memory[i].sctlr;
        if (dsb && (cleaning & BIT(i)))
            kernel_park[i].ready = memory[i].ready;
    }
    if (dsb)
        cleaning = 0;
}
static u64 timeout_calculate(u64 us) { (void)us; polls = 0; return 5; }
static bool timeout_expired(u64 d)
{
    bool expired = ++polls >= d;
    if (expired && late_cpu >= 0)
        core_parks(late_cpu);
    return expired;
}
static void on_sev(void)
{
    sev_count++;
    /* One DSB to finish cleaning and one to publish, however many cores there are. */
    assert(dsb_count == 2 && clean_count == MAX_CPUS - 1 && !cleaning);
    /* All 11 secondaries must be queued before the single SEV! */
    for (int i = 1; i < MAX_CPUS; i++) {
        assert(spin_table[i].target == (u64)smp_kernel_park);
        assert(spin_table[i].args[0] == (u64)&kernel_park[i]);
        if (i != fail_park_cpu && i != late_cpu)
            core_parks(i);
    }
}
#define sysop(op) do { if (!strcmp(op, "sev")) on_sev(); else on_barrier(op); } while (0)
''' + pending + "\n" + park + r'''
static void setup(void)
{
    memset(spin_table, 0, sizeof(spin_table));
    /* Left over from an earlier use: a slot that is not zeroed and cleaned looks parked. */
    for (int i = 0; i < MAX_CPUS; i++) {
        kernel_park[i].ready = memory[i].ready = 1;
        kernel_park[i].sctlr = memory[i].sctlr = 0;
    }
    cleaning = 0;
    sev_count = dsb_count = clean_count = 0;
    fail_park_cpu = bad_sctlr_cpu = late_cpu = -1;
    coherent = true;
    for (int i = 0; i < MAX_CPUS; i++) {
        spin_table[i].flag = 1;
        spin_table[i].mpidr = (u64)i;
    }
}
int main(void)
{
    /* 1. All 11 T8152 secondaries park in parallel under ONE SEV. */
    setup();
    assert(smp_park_for_kernel() == 0);
    assert(sev_count == 1 && !smp_has_pending_calls());
    /* Setup, publish, one poll pass, final check, exit: no per-core DSB. */
    assert(dsb_count == 5 && clean_count == 3 * (MAX_CPUS - 1));

    /* 2. A core that fails to park returns -1 and keeps target non-zero. */
    setup();
    fail_park_cpu = 7;
    assert(smp_park_for_kernel() == -1);
    assert(sev_count == 1 && spin_table[7].target == (u64)smp_kernel_park);
    assert(spin_table[1].target == 0 && smp_has_pending_calls());
    /* Later passes clean only the core still missing: 5 polls, one DSB each. */
    assert(dsb_count == 2 + 5 + 1 && clean_count == 3 * (MAX_CPUS - 1) + 4);

    /* 3. A core reporting MMU/cache still enabled in sctlr fails closed. */
    setup();
    bad_sctlr_cpu = 4;
    assert(smp_park_for_kernel() == -1);
    assert(spin_table[4].target == (u64)smp_kernel_park && smp_has_pending_calls());

    /* 4. MMU off refuses before queuing anything. */
    setup();
    coherent = false;
    assert(smp_park_for_kernel() == -1 && sev_count == 0 && !smp_has_pending_calls());

    /* 5. A core that parks after the last poll is accepted, but only with its real sctlr. */
    setup();
    late_cpu = 9;
    assert(smp_park_for_kernel() == 0 && !smp_has_pending_calls());
    setup();
    late_cpu = bad_sctlr_cpu = 9;
    assert(smp_park_for_kernel() == -1);
    assert(spin_table[9].target == (u64)smp_kernel_park && spin_table[1].target == 0);

    return 0;
}
'''
    compile_and_run(tmp_path, "smp-park-parallel", harness)


def test_mitigations_parallel_race_free(tmp_path):
    mit = (REPO / "src/mitigations.c").read_text()
    apply_fn = mit[mit.index("static u64 apply_mitigations("):]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
#define MAX_CPUS 8
#define SMP_TIMEOUT -2
#define SMP_SETUP_JOIN_MS 5000
#define BIT(n) (1ULL << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define FIELD_GET(m, x) ((u32)(x))
#define MIDR_PART 0
#define MIDR_EL1 0
#define dc_cvac_range(p, n) do { clean_count++; (void)(p); (void)(n); } while (0)
#define sysop(op) ((void)0)
static int boot_cpu_idx = 0, current_cpu = 0, clean_count;
static int fail_patch_cpu = -1, timeout_cpu = -1;
static u32 cpu_parts[MAX_CPUS];
static u32 vuln_parts[] = { 0x23, (u32)-1 };
static bool patch_fn(void) { return current_cpu != fail_patch_cpu; }
struct mitigation {
    const char *name;
    u32 *cpus;
    bool (*apply_patch)(void);
    bool vulnerable;
    bool mitigate;
    bool mitigated;
};
static struct mitigation mitigations[] = {
    {"gofetch", vuln_parts, patch_fn, false, false, false},
};
static u64 mrs(int reg) { (void)reg; return cpu_parts[current_cpu]; }
static bool smp_is_alive(int cpu) { return cpu >= 0 && cpu < 6; }
static int smp_call_all_sync0_timed(void *fn, bool run_on_boot, u32 timeout_ms, u64 *retvals,
                                    int *errors)
{
    u64 (*cb)(void) = fn;
    assert(run_on_boot && timeout_ms == SMP_SETUP_JOIN_MS);
    memset(retvals, 0, sizeof(*retvals) * MAX_CPUS);
    memset(errors, 0, sizeof(*errors) * MAX_CPUS);
    struct mitigation before = mitigations[0];
    int ret = 0;
    for (int c = 0; c < MAX_CPUS; c++) {
        if (!smp_is_alive(c))
            continue;
        if (c != boot_cpu_idx && c == timeout_cpu) {
            errors[c] = SMP_TIMEOUT;
            ret = SMP_TIMEOUT;
            continue;
        }
        current_cpu = c;
        retvals[c] = cb();
        /* Secondary callbacks must NEVER mutate shared mitigations[] state! */
        assert(!memcmp(&before, &mitigations[0], sizeof(before)));
    }
    current_cpu = boot_cpu_idx;
    return ret;
}
''' + apply_fn + r'''
static void reset_mit(bool mitigate)
{
    mitigations[0].vulnerable = false;
    mitigations[0].mitigate = mitigate;
    mitigations[0].mitigated = false;
    fail_patch_cpu = timeout_cpu = -1;
    clean_count = 0;
    /* Boot CPU 0 & 1 are E-cores (0x22, safe); CPUs 2..5 are P-cores (0x23, vulnerable). */
    cpu_parts[0] = cpu_parts[1] = 0x22;
    for (int i = 2; i < 6; i++)
        cpu_parts[i] = 0x23;
}
int main(void)
{
    /* 1. Vulnerable P-cores with mitigate=false: detected via return bitmask, no global race. */
    reset_mit(false);
    assert(mitigations_perform() == 0 && clean_count == 1);
    assert(mitigations[0].vulnerable && !mitigations[0].mitigated);

    /* 2. Vulnerable P-cores with mitigate=true, all succeed. */
    reset_mit(true);
    assert(mitigations_perform() == 0);
    assert(mitigations[0].vulnerable && mitigations[0].mitigated);

    /* 3. ONE secondary's patch fails while later secondaries succeed: failure is NOT clobbered. */
    reset_mit(true);
    fail_patch_cpu = 3;
    assert(mitigations_perform() == 0);
    assert(mitigations[0].vulnerable && !mitigations[0].mitigated);

    /* 4. Timeout propagates SMP_TIMEOUT. */
    reset_mit(true);
    timeout_cpu = 4;
    assert(mitigations_perform() == SMP_TIMEOUT);

    return 0;
}
'''
    compile_and_run(tmp_path, "mitigations-parallel", harness)


def test_start_s_matches_aff01_tag():
    start_s = (REPO / "src/start.S").read_text()
    cpu_reset = start_s[start_s.index("cpu_reset:"):start_s.index("cpu_reset_el3:")]
    assert "and x9, x3, #0xffff" in cpu_reset
    assert "orr x9, x9, #(1 << SMP_MPIDR_MATCH_AFF01_BIT)" in cpu_reset
    assert "ccmp x6, x9, #4, ne" in cpu_reset


def test_smp_start_t8152_parallel_and_timeout(tmp_path):
    smp = (REPO / "src/smp.c").read_text()
    table = smp[smp.index("struct spin_table {"):smp.index("void *_reset_stack")]
    body = _extract_void_fn(smp, "smp_start_t8152")
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef unsigned long u64;
typedef uint32_t u32;
typedef uint8_t u8;
#define MAX_CPUS 12
#define SECONDARY_STACK_SIZE 0x1000
#define BIT(n) (1ULL << (n))
#define RVBAR_LOCK 1UL
#define RVBAR_ADDR 0x0000fffffffff000UL
''' + table + r'''
struct cpu_info { bool valid; u8 die, cluster, core; u32 reg; u64 impl_reg; };
static struct cpu_info cpu_info[MAX_CPUS];
static struct spin_table spin_table[MAX_CPUS];
static bool smp_initialized = true;
static int boot_cpu_idx = 0, chip_id = 0x8152, stuck_cpu = -1;
static u64 cpu_start_base = 0x10000, smp_started_mask, smp_start_fail_mask;
static u64 cpu_features_val, *cpu_features = &cpu_features_val;
static u64 kicked_mask;
static int sev_count, udelay_calls;
static char img[16];
#define _base img
#define _rodata_end (img + sizeof(img))
#define _vectors_start 0x20000000UL
u8 _smp_shared_start[1], _smp_shared_end[1];
static u8 *smp_secondary_stack(int i) { return (u8 *)(uintptr_t)(0x30000000UL + (u64)i * 0x1000); }
static void dc_cvac_range(void *p, size_t n) { (void)p; (void)n; }
static void dc_civac_range(void *p, size_t n) { (void)p; (void)n; }
static void mmu_publish_secondary(void) {}
static u64 read64(u64 a) { (void)a; return 0; }
static void write64(u64 a, u64 v) { (void)a; (void)v; }
static int smp_prepare_rvbar_t8152(const struct cpu_info *c) { (void)c; return -1; }
static void set32(u64 a, u32 v)
{
    if (a >= cpu_start_base + 8) {
        int cluster = (int)((a - (cpu_start_base + 8)) / 4);
        int id = cluster * 6 + __builtin_ctz(v);
        kicked_mask |= BIT(id);
    }
}
static void on_sev(void)
{
    sev_count++;
    /* All 11 secondaries must be kicked before SEV! */
    assert(kicked_mask == 0xffeULL);
}
#define sysop(op) do { if (!strcmp(op, "sev")) on_sev(); } while (0)
static void udelay(int us)
{
    assert(us == 10);
    udelay_calls++;
    if (udelay_calls == 1) {
        for (int i = 1; i < 12; i++) {
            if (i != stuck_cpu)
                spin_table[i].flag = 1;
        }
    }
}
''' + body + r'''
static void setup(void)
{
    memset(spin_table, 0, sizeof(spin_table));
    memset(cpu_info, 0, sizeof(cpu_info));
    smp_started_mask = smp_start_fail_mask = kicked_mask = 0;
    sev_count = udelay_calls = 0;
    stuck_cpu = -1;
    spin_table[0].flag = 1;
    for (int i = 0; i < 12; i++)
        cpu_info[i] = (struct cpu_info){true, 0, (u8)(i / 6), (u8)(i % 6), (u32)((i / 6) << 8 | (i % 6)), (u64)i};
}
int main(void)
{
    setup();
    smp_start_t8152();
    assert(sev_count == 1 && udelay_calls == 1);
    assert(smp_started_mask == 0xffeULL && smp_start_fail_mask == 0);

    setup();
    stuck_cpu = 9;
    smp_start_t8152();
    assert(sev_count == 1 && smp_started_mask == (0xffeULL & ~BIT(9)) && smp_start_fail_mask == BIT(9));
    return 0;
}
'''
    compile_and_run(tmp_path, "smp-start-t8152-parallel", harness)
