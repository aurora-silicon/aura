/* SPDX-License-Identifier: MIT */
/*
 * PSCI CPU_SUSPEND power_state checks for the Windows guest.
 *
 * aura implements no power-down state.  Every valid CPU_SUSPEND is held as a
 * guest idle wait at EL2 (the same wait as a trapped WFI) and returns
 * SUCCESS, with the caller's context intact.  For a standby request that is
 * the state itself.  For a power-down request it is the "returned without
 * entering the state" case PSCI allows (an early wakeup): the caller resumes
 * after the SMC as if the state had not been entered, and the entry point and
 * context ID are not used.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_PSCI_SUSPEND_H
#define HV_PSCI_SUSPEND_H

/*
 * Original power_state format (PSCI 1.1, 5.4.2.2):
 *   [15:0]  StateID (implementation defined, accepted as is)
 *   [16]    StateType: 0 standby or retention, 1 power-down
 *   [23:17] reserved, must be zero
 *   [25:24] PowerLevel: 0 core, 1 cluster, 2 system
 *   [31:26] reserved, must be zero
 * PSCI_FEATURES(CPU_SUSPEND) reports this format (bit 1 clear) without OS-initiated mode (bit 0
 * clear), so a caller must not pass the extended format.
 */
#define HV_PSCI_SUSPEND_STATE_TYPE_BIT    (1U << 16)
#define HV_PSCI_SUSPEND_RESERVED_MASK     0xfcfe0000U
#define HV_PSCI_SUSPEND_LEVEL_SHIFT       24U
#define HV_PSCI_SUSPEND_LEVEL_MASK        0x3U
#define HV_PSCI_SUSPEND_MAX_LEVEL         2U
#define HV_PSCI_SUSPEND_FEATURES          0

/* CPU_SUSPEND function IDs, the same values as PSCI_SUSPEND_CPU_ARM{32,64}_FUNCTION_ID. */
#define HV_PSCI_CPU_SUSPEND_SMC32         0x84000001ULL
#define HV_PSCI_CPU_SUSPEND_SMC64         0xc4000001ULL

static inline int hv_psci_is_cpu_suspend(unsigned long long function_id)
{
    return function_id == HV_PSCI_CPU_SUSPEND_SMC32 || function_id == HV_PSCI_CPU_SUSPEND_SMC64;
}

/* Returns 0 when power_state is a valid original-format request, -2 (INVALID_PARAMETERS) if not. */
static inline int hv_psci_suspend_check(unsigned long long power_state)
{
    unsigned int ps = (unsigned int)power_state;
    unsigned int level = (ps >> HV_PSCI_SUSPEND_LEVEL_SHIFT) & HV_PSCI_SUSPEND_LEVEL_MASK;

    /* power_state is 32 bits in both conventions; a 64-bit caller's upper x1 bits are ignored. */
    if ((ps & HV_PSCI_SUSPEND_RESERVED_MASK) != 0)
        return -2;
    if (level > HV_PSCI_SUSPEND_MAX_LEVEL)
        return -2;
    return 0;
}

static inline int hv_psci_suspend_is_powerdown(unsigned long long power_state)
{
    return ((unsigned int)power_state & HV_PSCI_SUSPEND_STATE_TYPE_BIT) != 0;
}

#endif
