/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "mitigations.h"
#include "cpu_regs.h"
#include "memory.h"
#include "midr.h"
#include "smp.h"
#include "string.h"
#include "types.h"
#include "utils.h"

bool patch_gofetch(void)
{
    reg_set(SYS_IMP_APL_HID11, HID11_DISABLE_DMP);
    return true;
}

// M3 and later CPUs implement DIT to disable the DMP, so these CPUs behave as architecturally
// intended. We do not consider M3 and later to be vulnerable to GoFetch. The correct mitigation
// on those CPUs is for software to enable the DIT feature around crypto code. Not doing so is a
// software bug.
static u32 cpus_gofetch[] = {
    MIDR_PART_T8101_FIRESTORM,
    MIDR_PART_T8103_FIRESTORM,
    MIDR_PART_T6000_FIRESTORM,
    MIDR_PART_T6001_FIRESTORM,
    MIDR_PART_T8110_AVALANCHE,
    MIDR_PART_T8112_AVALANCHE,
    MIDR_PART_T6020_AVALANCHE,
    MIDR_PART_T6021_AVALANCHE,
    /* This table is complete, do not add newer CPUs */
    -1,
};

struct mitigation {
    const char *name;
    u32 *cpus;
    bool (*apply_patch)(void);
    bool vulnerable;
    bool mitigate;
    bool mitigated;
};

static struct mitigation mitigations[] = {
    {"gofetch", cpus_gofetch, patch_gofetch},
};

void mitigations_configure(const char *config)
{
    const char *end;
    size_t len;
    do {
        end = strchr(config, ',');
        if (end)
            len = end - config;
        else
            len = strlen(config);

        for (unsigned i = 0; i < ARRAY_SIZE(mitigations); i++) {
            struct mitigation *p = &mitigations[i];
            if (strlen(p->name) == len && !memcmp(p->name, config, len))
                p->mitigate = true;
        }
        if (end)
            config = end + 1;
    } while (end != NULL);
}

static u64 apply_mitigations(void)
{
    uint64_t midr = mrs(MIDR_EL1);
    u32 part = FIELD_GET(MIDR_PART, midr);
    u64 status = 0;

    for (unsigned i = 0; i < ARRAY_SIZE(mitigations); i++) {
        const struct mitigation *p = &mitigations[i];
        const u32 *ppart = p->cpus;
        while (*ppart != (u32)-1) {
            if (*ppart++ == part) {
                status |= BIT(i);
                if (p->mitigate && !p->apply_patch())
                    status |= BIT(32 + i);
            }
        }
    }
    return status;
}

int mitigations_perform(void)
{
    _Static_assert(ARRAY_SIZE(mitigations) <= 32, "mitigations status bitmask");
    u64 results[MAX_CPUS];
    int errs[MAX_CPUS];
    bool failed = false;

    /* MMU-off secondaries read mitigations[].mitigate from DRAM. */
    dc_cvac_range(mitigations, sizeof(mitigations));
    sysop("dsb sy");

    int ret = smp_call_all_sync0_timed(apply_mitigations, true, SMP_SETUP_JOIN_MS, results, errs);

    u64 combined = (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS) ? results[boot_cpu_idx] : 0;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (i == boot_cpu_idx || !smp_is_alive(i))
            continue;
        if (errs[i]) {
            printf("Mitigations: CPU %d initialization failed\n", i);
            failed = true;
        } else {
            combined |= results[i];
        }
    }

    for (unsigned i = 0; i < ARRAY_SIZE(mitigations); i++) {
        struct mitigation *p = &mitigations[i];
        if (combined & BIT(i)) {
            if (!p->vulnerable)
                p->mitigated = p->mitigate;
            if (p->mitigate && (combined & BIT(32 + i)))
                p->mitigated = false;
            p->vulnerable = true;
        }
    }

    if (ret == SMP_TIMEOUT)
        return SMP_TIMEOUT;

    printf("\nCPU vulnerability status:\n");
    for (unsigned i = 0; i < ARRAY_SIZE(mitigations); i++) {
        const struct mitigation *p = &mitigations[i];
        printf("  %4s: %s\n", p->name,
               failed          ? "Unknown (CPU initialization incomplete)"
               : p->vulnerable ? (p->mitigated ? "Mitigated" : "Vulnerable")
                               : "Not vulnerable");
    }
    printf("\n");
    return failed ? -1 : 0;
}
