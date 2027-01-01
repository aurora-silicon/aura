/**
 * Copyright (c) 2023, amarioguy (AppleWOA authors), 2023.
 *
 * Filename: hv_psci.c
 *
 * Description: Implements PSCI services for a running guest when the hypervisor is in use.
 *
 * License: SPDX-License-Identifier: MIT OR BSD-3-Clause
 */

#include "hv.h"
#include "adt.h"
#include "cpu_regs.h"
#include "exception.h"
#include "guest_diag.h"
#include "hv_platform.h"
#include "hv_psci.h"
#include "hv_psci_suspend.h"
#include "smp.h"
#include "string.h"
#include "types.h"
#include "utils.h"

_Static_assert(HV_PSCI_CPU_SUSPEND_SMC32 == PSCI_SUSPEND_CPU_ARM32_FUNCTION_ID, "CPU_SUSPEND ID");
_Static_assert(HV_PSCI_CPU_SUSPEND_SMC64 == PSCI_SUSPEND_CPU_ARM64_FUNCTION_ID, "CPU_SUSPEND ID");

unsigned int psci_num_cores;

static psci_per_cpu_data_t psci_cpu_data_array[MAX_CPUS];
static int adt_cpu_nodes[MAX_CPUS];
/*
 * Apple physical CPU IDs are not necessarily dense (J414s omits 7 and 11).
 * Dense topology indices map to physical ADT cpu-id values stored here.
 */
static uint8_t psci_active_cpu_ids[MAX_CPUS];
static bool psci_cpu_present[MAX_CPUS];

typedef struct psci_adt_cpu {
    uint8_t cpu_id;
    uint32_t cluster_key;
    uint32_t local_core_id;
} psci_adt_cpu_t;

static bool hv_psci_cpu_precedes(const psci_adt_cpu_t *left, const psci_adt_cpu_t *right)
{
    if (left->cluster_key != right->cluster_key)
        return left->cluster_key < right->cluster_key;
    if (left->local_core_id != right->local_core_id)
        return left->local_core_id < right->local_core_id;
    return left->cpu_id < right->cpu_id;
}

/*
 * Build the PSCI CPU topology from Apple's live device tree. Family-wide core
 * maxima are not topology: binned parts such as J414s legitimately have
 * sparse cpu-id values and fewer active cores in a cluster.
 */
static void hv_psci_build_adt_topology(void)
{
    psci_adt_cpu_t cpus[MAX_CPUS];
    unsigned int cpu_count = 0;
    int cpus_node = adt_path_offset(adt, "/cpus");
    int node = cpus_node;

    if (cpus_node < 0)
        panic("PSCI setup fatal error: /cpus is missing from ADT\n");

    memset(adt_cpu_nodes, 0, sizeof(adt_cpu_nodes));
    memset(psci_active_cpu_ids, 0xff, sizeof(psci_active_cpu_ids));
    memset(psci_cpu_present, 0, sizeof(psci_cpu_present));
    memset(psci_cpu_data_array, 0, sizeof(psci_cpu_data_array));
    for (unsigned int i = 0; i < MAX_CPUS; i++)
        psci_cpu_data_array[i].affinity_state = AFFINITY_STATE_OFF;

    ADT_FOREACH_CHILD(adt, node)
    {
        unsigned int cpu_id;
        unsigned int reg;
        unsigned int cluster_id;
        unsigned int local_core_id;
        unsigned int die_id = 0;
        unsigned short cluster_type;
        uint64_t mpidr = BIT(31);

        if (ADT_GETPROP(adt, node, "cpu-id", &cpu_id) < 0)
            continue;
        if (cpu_id >= MAX_CPUS)
            panic("PSCI setup fatal error: ADT cpu-id %u exceeds MAX_CPUS\n", cpu_id);
        if (psci_cpu_present[cpu_id])
            panic("PSCI setup fatal error: duplicate ADT cpu-id %u\n", cpu_id);
        if (cpu_count >= MAX_CPUS)
            panic("PSCI setup fatal error: too many ADT CPUs\n");
        if (ADT_GETPROP(adt, node, "reg", &reg) < 0)
            panic("PSCI setup fatal error: CPU%u has no reg property\n", cpu_id);
        if (ADT_GETPROP(adt, node, "die-cluster-id", &cluster_id) < 0)
            cluster_id = (reg >> 8) & 0xff;
        if (ADT_GETPROP(adt, node, "die-id", &die_id) < 0)
            die_id = 0;
        if (ADT_GETPROP(adt, node, "cluster-core-id", &local_core_id) < 0)
            local_core_id = reg & 0xff;
        if (ADT_GETPROP(adt, node, "cluster-type", &cluster_type) < 0)
            panic("PSCI setup fatal error: CPU%u has no cluster-type property\n", cpu_id);

        /* Apple ADT reg omits Aff2=1 on P cores; MPIDR_EL1 and Linux include it. */
        mpidr |= reg;
        if (smp_is_alive(cpu_id))
            mpidr = smp_get_mpidr(cpu_id);
        else if (cluster_type == 'P')
            mpidr |= BIT(16);
        /* Unstarted CPUs remain enumerable, but CPU_ON refuses them. */

        adt_cpu_nodes[cpu_id] = node;
        psci_cpu_present[cpu_id] = true;
        psci_cpu_data_array[cpu_id].mpidr = mpidr;
        psci_cpu_data_array[cpu_id].cluster_index = cluster_id;
        psci_cpu_data_array[cpu_id].die_index = die_id;
        psci_cpu_data_array[cpu_id].local_core_number = local_core_id;
        cpus[cpu_count++] = (psci_adt_cpu_t){
            .cpu_id = (uint8_t)cpu_id,
            .cluster_key = (die_id << 16) | (cluster_id & 0xffff),
            .local_core_id = local_core_id,
        };
    }

    if (!cpu_count)
        panic("PSCI setup fatal error: ADT contains no usable CPU nodes\n");

    for (unsigned int i = 1; i < cpu_count; i++) {
        psci_adt_cpu_t current = cpus[i];
        unsigned int j = i;
        while (j && hv_psci_cpu_precedes(&current, &cpus[j - 1])) {
            cpus[j] = cpus[j - 1];
            j--;
        }
        cpus[j] = current;
    }

    uint32_t previous_cluster = ~0u;
    unsigned int cluster_count = 0;
    for (unsigned int dense = 0; dense < cpu_count; dense++) {
        unsigned int cpu_id = cpus[dense].cpu_id;
        if (cpus[dense].cluster_key != previous_cluster) {
            previous_cluster = cpus[dense].cluster_key;
            if (++cluster_count >= MAX_CPUS)
                panic("PSCI setup fatal error: too many ADT clusters\n");
        }
        psci_active_cpu_ids[dense] = (uint8_t)cpu_id;
    }
    psci_num_cores = cpu_count;

    printf("PSCI: ADT topology has %u active CPUs in %u clusters:", psci_num_cores, cluster_count);
    for (unsigned int dense = 0; dense < psci_num_cores; dense++)
        printf(" %u", psci_active_cpu_ids[dense]);
    printf("\n");
}

void hv_psci_init(void)
{
    hv_psci_build_adt_topology();
    if (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS)
        psci_cpu_data_array[boot_cpu_idx].affinity_state = AFFINITY_STATE_ON;
}

void hv_exit_guest(void) __attribute__((noreturn));

/*
 * PSCI CPU_OFF is a park, never a power-off.  On T8152 a core that is really
 * powered off does not come back (aura smp.c refuses smp_stop_secondaries()
 * there for that reason), so the core leaves the guest and returns to aura's
 * spin table in smp_secondary_entry(), where the next CPU_ON (a spin-table
 * release through hv_start_secondary()) picks it up again.  The same holds on
 * every other SoC, so this is not chip-gated.
 *
 * The affinity state turns OFF only once the core is back in the spin table
 * (hv_psci_cpu_parked(), called from hv_enter_secondary()), so a CPU_ON that
 * races the exit sees ON or ON_PENDING rather than a core that is not ready.
 */
static bool psci_cpu_parking[MAX_CPUS];

int hv_psci_turn_off_cpu(void)
{
    int cpu = smp_id();

    if (cpu < 0 || cpu >= MAX_CPUS || cpu == boot_cpu_idx)
        return PSCI_STATUS_OPERATION_DENIED;
    if (__atomic_load_n(&psci_cpu_data_array[cpu].affinity_state, __ATOMIC_ACQUIRE) !=
        AFFINITY_STATE_ON)
        return PSCI_STATUS_OPERATION_DENIED;

    __atomic_store_n(&psci_cpu_parking[cpu], true, __ATOMIC_RELEASE);

    /* A parked core must not be woken by a stale guest timer or the host tick. */
    msr(SYS_CNTV_CTL_EL02, 0);
    msr(SYS_CNTP_CTL_EL02, 0);
    hv_host_timer_write_ctl(0);
    sysop("isb");

    printf("PSCI: CPU %d CPU_OFF: parking in the aura spin table (no power-off)\n", cpu);
    hv_exit_guest(); /* returns from hv_enter_guest() in hv_enter_secondary() */
}

void hv_psci_cpu_parked(int cpu)
{
    if (cpu < 0 || cpu >= MAX_CPUS)
        return;
    if (__atomic_exchange_n(&psci_cpu_parking[cpu], false, __ATOMIC_ACQ_REL)) {
        __atomic_store_n(&psci_cpu_data_array[cpu].affinity_state, AFFINITY_STATE_OFF,
                         __ATOMIC_RELEASE);
        printf("PSCI: CPU %d parked; CPU_ON may release it again\n", cpu);
    }
}

static unsigned int hv_psci_translate_mpidr_to_cpu(uint64_t target_cpu)
{
    const uint64_t affinity_mask = 0xff00ffffffULL;
    /* The U/MT bits are not affinity, but callers may pass a read MPIDR. */
    if (target_cpu & ~(affinity_mask | BIT(31) | BIT(24)))
        return MAX_CPUS;
    for (unsigned int dense = 0; dense < psci_num_cores; dense++) {
        unsigned int cpu = psci_active_cpu_ids[dense];
        if ((target_cpu & affinity_mask) == (psci_cpu_data_array[cpu].mpidr & affinity_mask))
            return cpu;
    }
    return MAX_CPUS;
}

bool hv_psci_get_cpu_info(unsigned int dense, u64 *mpidr_out, u64 *meta_out)
{
    if (dense >= psci_num_cores)
        return false;
    unsigned int cpu = psci_active_cpu_ids[dense];
    if (cpu >= MAX_CPUS || !psci_cpu_present[cpu])
        return false;
    unsigned short ctype = 0;
    if (adt_cpu_nodes[cpu])
        ADT_GETPROP(adt, adt_cpu_nodes[cpu], "cluster-type", &ctype);
    if (mpidr_out)
        *mpidr_out = psci_cpu_data_array[cpu].mpidr & 0xff00ffffffULL;
    if (meta_out) {
        u64 meta = (psci_cpu_data_array[cpu].cluster_index & 0xffULL) |
                   ((u64)(psci_cpu_data_array[cpu].die_index & 0xffu) << 8) |
                   ((u64)(psci_cpu_data_array[cpu].local_core_number & 0xffu) << 16) |
                   ((ctype == 'P' ? 1ULL : 0ULL) << 24) |
                   ((smp_is_alive(cpu) ? 1ULL : 0ULL) << 25) | ((u64)psci_num_cores << 32);
        *meta_out = meta;
    }
    return true;
}

int hv_psci_turn_on_cpu(uint64_t target_cpu, uint64_t entry_point, uint64_t context_id)
{
    unsigned int cpu = hv_psci_translate_mpidr_to_cpu(target_cpu);
    if (cpu >= MAX_CPUS)
        return PSCI_STATUS_INVALID_PARAMETERS;
    if (!entry_point || (entry_point & 3) || !hv_pt_is_ram(entry_point))
        return PSCI_STATUS_INVALID_ADDRESS;
    if (!smp_is_alive(cpu))
        return PSCI_STATUS_INTERNAL_FAILURE;

    affinity_info_state_t expected = AFFINITY_STATE_OFF;
    if (!__atomic_compare_exchange_n(&psci_cpu_data_array[cpu].affinity_state, &expected,
                                     AFFINITY_STATE_ON_PENDING, false, __ATOMIC_ACQ_REL,
                                     __ATOMIC_ACQUIRE))
        return expected == AFFINITY_STATE_ON ? PSCI_STATUS_ALREADY_ON : PSCI_STATUS_ON_PENDING;

    uint64_t regs[4] = {context_id, 0, 0, 0};
    int ret = hv_start_secondary(cpu, (void *)entry_point, regs);
    /* A timed-out handoff may enter late. Do not permit a second launch. */
    affinity_info_state_t state = !ret                 ? AFFINITY_STATE_ON
                                  : ret == SMP_TIMEOUT ? AFFINITY_STATE_ON_PENDING
                                                       : AFFINITY_STATE_OFF;
    __atomic_store_n(&psci_cpu_data_array[cpu].affinity_state, state, __ATOMIC_RELEASE);
    return ret ? PSCI_STATUS_INTERNAL_FAILURE : PSCI_STATUS_SUCCESS;
}

static int hv_psci_affinity_info(uint64_t target_cpu, uint64_t lowest_level)
{
    if (lowest_level != 0)
        return PSCI_STATUS_INVALID_PARAMETERS;
    unsigned int cpu = hv_psci_translate_mpidr_to_cpu(target_cpu);
    if (cpu >= MAX_CPUS)
        return PSCI_STATUS_INVALID_PARAMETERS;
    return __atomic_load_n(&psci_cpu_data_array[cpu].affinity_state, __ATOMIC_ACQUIRE);
}

/*
 * No state powers anything down (see hv_psci_suspend.h): a valid request waits like a trapped
 * guest WFI and returns SUCCESS with the caller's registers intact, so the re-entry address and
 * context are never used.  Reached on the unlocked fast path from hv_handle_smc().
 */
static unsigned long long hv_psci_suspend_seen[HV_PSCI_SUSPEND_SEEN_SLOTS];

int hv_psci_suspend_cpu(uint64_t power_state, uint64_t cpu_reentry_addr, uint64_t context)
{
    if (hv_psci_suspend_check(power_state) != 0)
        return PSCI_STATUS_INVALID_PARAMETERS;
    /* Once per new (power_state, entry usable): what an S2R design needs to know. */
    if (hv_psci_suspend_note(hv_psci_suspend_seen,
                             hv_psci_suspend_seen_key(power_state, cpu_reentry_addr)))
        printf("PSCI: CPU_SUSPEND 0x%x first seen on cpu %d: entry 0x%lx context 0x%lx\n",
               (u32)power_state, smp_id(), (u64)cpu_reentry_addr, (u64)context);
    if (hv_psci_suspend_is_powerdown(power_state) && cpu_features->apple_sysregs_unlocked) {
        hv_guest_deep_idle_wait();
        return PSCI_STATUS_SUCCESS;
    }
    hv_guest_idle_wait();
    return PSCI_STATUS_SUCCESS;
}

/*
 * SYSTEM_OFF and SYSTEM_RESET end the virtual machine and return to the host
 * proxy (hv_windows_system_exit()); the machine is reset, if at all, by the
 * host after an NVMe shutdown.
 */

int hv_psci_features(unsigned int function_id)
{
    /* Exact IDs avoid accepting unrelated SMCs that share their low 5 bits. */
    switch (function_id) {
        case PSCI_SUSPEND_CPU_ARM32_FUNCTION_ID:
        case PSCI_SUSPEND_CPU_ARM64_FUNCTION_ID:
            /* Original power_state format, platform-coordinated mode only. */
            return HV_PSCI_SUSPEND_FEATURES;
        case PSCI_GET_VERSION_FUNCTION_ID:
        case PSCI_CPU_ON_ARM32_FUNCTION_ID:
        case PSCI_CPU_ON_ARM64_FUNCTION_ID:
        case PSCI_CPU_OFF_FUNCTION_ID:
        case PSCI_AFFINITY_INFO_ARM32_FUNCTION_ID:
        case PSCI_AFFINITY_INFO_ARM64_FUNCTION_ID:
        case PSCI_SYSTEM_POWEROFF_FUNCTION_ID:
        case PSCI_SYSTEM_RESET_FUNCTION_ID:
        case PSCI_SYSTEM_RESET2_ARM32_FUNCTION_ID:
        case PSCI_SYSTEM_RESET2_ARM64_FUNCTION_ID:
        case PSCI_FEATURES_FUNCTION_ID:
            return PSCI_STATUS_SUCCESS;
        default:
            return PSCI_STATUS_NOT_SUPPORTED;
    }
}

#ifndef RELEASE
u32 hv_psci_calls[HV_PSCI_CALL_SLOTS];
#endif

bool hv_handle_psci_smc(struct exc_info *ctx)
{
    uint64_t function_id = ctx->regs[0];

#ifndef RELEASE
    if (!hv_psci_is_cpu_suspend(function_id)) {
        u32 slot = (u32)function_id & 0x1f;

        if ((function_id & ~(uint64_t)0x1f) != 0x84000000 &&
            (function_id & ~(uint64_t)0x1f) != 0xc4000000)
            slot = HV_PSCI_CALL_SLOTS - 1;
        __atomic_fetch_add(&hv_psci_calls[slot], 1, __ATOMIC_RELAXED);
    }
#endif
    uint64_t a1 = ctx->regs[1], a2 = ctx->regs[2], a3 = ctx->regs[3];
    if (!(function_id & SMC_64_FUNCTION)) {
        a1 = (uint32_t)a1;
        a2 = (uint32_t)a2;
        a3 = (uint32_t)a3;
    }

    int result = PSCI_STATUS_NOT_SUPPORTED;
    switch (function_id) {
        case PSCI_GET_VERSION_FUNCTION_ID:
            result = PSCI_VERSION;
            break;
        case PSCI_FEATURES_FUNCTION_ID:
            result = hv_psci_features(a1);
            break;
        case PSCI_SUSPEND_CPU_ARM32_FUNCTION_ID:
        case PSCI_SUSPEND_CPU_ARM64_FUNCTION_ID:
            result = hv_psci_suspend_cpu(a1, a2, a3);
            break;
        case PSCI_CPU_ON_ARM32_FUNCTION_ID:
        case PSCI_CPU_ON_ARM64_FUNCTION_ID:
            hv_native_aic_complete_deferred_s4_handoff("S4 IoUnit resume");
            result = hv_psci_turn_on_cpu(a1, a2, a3);
            break;
        case PSCI_CPU_OFF_FUNCTION_ID:
            result = hv_psci_turn_off_cpu(); /* returns only when denied */
            break;
        case PSCI_AFFINITY_INFO_ARM32_FUNCTION_ID:
        case PSCI_AFFINITY_INFO_ARM64_FUNCTION_ID:
            result = hv_psci_affinity_info(a1, a2);
            break;
        case PSCI_SYSTEM_POWEROFF_FUNCTION_ID:
        case PSCI_SYSTEM_RESET_FUNCTION_ID:
            hv_windows_system_exit(function_id == PSCI_SYSTEM_RESET_FUNCTION_ID);
        case PSCI_SYSTEM_RESET2_ARM32_FUNCTION_ID:
        case PSCI_SYSTEM_RESET2_ARM64_FUNCTION_ID:
            if (a1 == 0)
                hv_windows_system_exit(true);
            result = PSCI_STATUS_INVALID_PARAMETERS;
            break;
        default:
            break;
    }
    ctx->regs[0] = result;
    return true;
}
