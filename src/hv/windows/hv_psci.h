/**
 * Copyright (c) 2023, amarioguy (AppleWOA authors), 2023.
 *
 * Filename: hv_psci.h
 *
 * Description: PSCI definitions for the Windows EL2 hypervisor.
 *
 * License: SPDX-License-Identifier: MIT OR BSD-3-Clause
 */

#ifndef HV_PSCI_H
#define HV_PSCI_H

#define PSCI_MAJOR_VER_1 (1U << 16)
#define PSCI_MINOR_VER_0 0
#define PSCI_MINOR_VER_1 1
#define PSCI_VERSION     (PSCI_MAJOR_VER_1 | PSCI_MINOR_VER_1)
#define SMC_64_FUNCTION  BIT(30)

//
// PSCI return values.
//
#define PSCI_STATUS_SUCCESS            0
#define PSCI_STATUS_NOT_SUPPORTED      -1
#define PSCI_STATUS_INVALID_PARAMETERS -2
#define PSCI_STATUS_OPERATION_DENIED   -3
#define PSCI_STATUS_ALREADY_ON         -4
#define PSCI_STATUS_ON_PENDING         -5
#define PSCI_STATUS_INTERNAL_FAILURE   -6
#define PSCI_STATUS_NOT_PRESENT        -7
#define PSCI_STATUS_DISABLED           -8
#define PSCI_STATUS_INVALID_ADDRESS    -9

//
// PSCI function IDs.
//
#define PSCI_GET_VERSION_FUNCTION_ID         0x84000000
#define PSCI_SUSPEND_CPU_ARM32_FUNCTION_ID   0x84000001
#define PSCI_CPU_OFF_FUNCTION_ID             0x84000002
#define PSCI_CPU_ON_ARM32_FUNCTION_ID        0x84000003
#define PSCI_AFFINITY_INFO_ARM32_FUNCTION_ID 0x84000004
#define PSCI_SYSTEM_POWEROFF_FUNCTION_ID     0x84000008
#define PSCI_SYSTEM_RESET_FUNCTION_ID        0x84000009
#define PSCI_FEATURES_FUNCTION_ID            0x8400000A
#define PSCI_SYSTEM_RESET2_ARM32_FUNCTION_ID 0x84000012
#define PSCI_SUSPEND_CPU_ARM64_FUNCTION_ID   0xC4000001
#define PSCI_CPU_ON_ARM64_FUNCTION_ID        0xC4000003
#define PSCI_AFFINITY_INFO_ARM64_FUNCTION_ID 0xC4000004
#define PSCI_SYSTEM_RESET2_ARM64_FUNCTION_ID 0xC4000012

typedef enum {
    AFFINITY_STATE_ON = 0U,
    AFFINITY_STATE_OFF = 1U,
    AFFINITY_STATE_ON_PENDING = 2U
} affinity_info_state_t;

typedef struct psci_per_cpu_data {
    affinity_info_state_t affinity_state;
    uint64_t mpidr;
    unsigned int cluster_index;
    unsigned int die_index;
    unsigned int local_core_number;
} psci_per_cpu_data_t;

int hv_psci_features(unsigned int psci_function_id);
int hv_psci_suspend_cpu(uint64_t power_state, uint64_t cpu_reentry_addr, uint64_t context);
int hv_psci_turn_on_cpu(uint64_t target_cpu, uint64_t entry_point, uint64_t context_id);
int hv_psci_turn_off_cpu(void);
void hv_psci_cpu_parked(int cpu);

#endif // HV_PSCI_H
