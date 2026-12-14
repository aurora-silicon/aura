/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * T8152 (J804) ACPI 6.5 CPPC v3 dynamic DVFS service.
 *
 * Hooks HV_CPPC_BASE (0xF70000000, 16 KiB) in EL2, raises ECPU0 and PCPU0 to full clocks at
 * guest entry, and handles Windows PPM DesiredPerformance writes + Reference/Delivered
 * performance counter reads for both hardware DVFS domains (E cores and P/M cores).
 */

#include "hv_cppc.h"
#include "cpufreq.h"
#include "hv.h"
#include "soc.h"
#include "utils.h"

#define CPPC_DOMAINS 2u
#define CPPC_STATE0  2u

static const u32 ecpu_mhz[] = {
    972, 1152, 1584, 1980, 2304, 2640, 2940,
};

static const u32 pcpu_mhz[] = {
    1440, 1728, 2040, 2340, 2640, 2940, 3216, 3468, 3696, 3924,
    4092, 4272, 4416, 4476, 4512, 4536, 4584, 4644, 4692, 4788,
};

struct cppc_domain {
    const char *name;
    const u32 *table;
    u32 count;
    u32 nom_mhz;
    u32 cur_idx;
    u32 cur_mhz;
    u32 desired_mhz;
    u64 last_ts;
    u64 delivered_acc;
    bool ready;
};

static struct cppc_domain domains[CPPC_DOMAINS] = {
    {.name = "ECPU0", .table = ecpu_mhz, .count = ARRAY_SIZE(ecpu_mhz), .nom_mhz = 2940},
    {.name = "PCPU0", .table = pcpu_mhz, .count = ARRAY_SIZE(pcpu_mhz), .nom_mhz = 4788},
};

static u64 cppc_epoch;
static bool cppc_hooked;
static u32 cppc_trace_count;
static DECLARE_SPINLOCK(cppc_lock);

static u32 mhz_to_idx(const struct cppc_domain *d, u32 mhz)
{
    for (u32 i = 0; i < d->count; i++) {
        if (d->table[i] >= mhz)
            return i;
    }
    return d->count - 1;
}

static u64 domain_delivered(const struct cppc_domain *d, u64 now)
{
    u64 dt = now >= d->last_ts ? now - d->last_ts : 0;
    return d->delivered_acc + (dt * d->cur_mhz) / d->nom_mhz;
}

static void domain_set_idx(unsigned int dom, u32 target_idx, u64 now)
{
    struct cppc_domain *d = &domains[dom];
    if (!d->ready || target_idx >= d->count)
        return;

    d->delivered_acc = domain_delivered(d, now);
    d->last_ts = now;

    if (target_idx == d->cur_idx)
        return;

    /* Step one state at a time when raising so voltage rails ramp cleanly. */
    if (target_idx > d->cur_idx) {
        for (u32 i = d->cur_idx + 1; i <= target_idx; i++) {
            if (cpufreq_set_cluster_pstate(dom, CPPC_STATE0 + i) < 0)
                break;
            d->cur_idx = i;
            d->cur_mhz = d->table[i];
        }
    } else {
        if (cpufreq_set_cluster_pstate(dom, CPPC_STATE0 + target_idx) == 0) {
            d->cur_idx = target_idx;
            d->cur_mhz = d->table[target_idx];
        }
    }
}

static bool hv_cppc_mmio(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_CPPC_BASE;
    unsigned int dom = (unsigned int)(off >> 8);
    u32 reg = (u32)(off & 0xffu);
    u64 now = mrs(CNTPCT_EL0);

    if (dom >= CPPC_DOMAINS) {
        if (!write)
            val[0] = 0;
        return true;
    }

    spin_lock(&cppc_lock);
    struct cppc_domain *d = &domains[dom];

    if (write) {
        if (reg == 0x00 && d->ready) {
            u32 req = (u32)val[0];
            if (req < d->table[0])
                req = d->table[0];
            if (req > d->nom_mhz)
                req = d->nom_mhz;
            d->desired_mhz = req;
            domain_set_idx(dom, mhz_to_idx(d, req), now);
        }
    } else {
        u64 out = 0;
        switch (reg) {
            case 0x00: /* DESIRED_PERF */
                out = d->desired_mhz;
                break;
            case 0x08: /* REF_PERF_CNT (lo or 64-bit) */
                out = now - cppc_epoch;
                break;
            case 0x0c: /* REF_PERF_CNT hi */
                out = (now - cppc_epoch) >> 32;
                break;
            case 0x10: /* DEL_PERF_CNT (lo or 64-bit) */
                out = domain_delivered(d, now);
                break;
            case 0x14: /* DEL_PERF_CNT hi */
                out = domain_delivered(d, now) >> 32;
                break;
            case 0x18: /* PERF_LIMITED */
                out = 0;
                break;
            case 0x20: /* CUR_MHZ */
                out = d->cur_mhz;
                break;
            default:
                out = 0;
                break;
        }
        val[0] = (width < 3) ? (u32)out : out;
    }

    spin_unlock(&cppc_lock);
    if (cppc_trace_count < 8) {
        cppc_trace_count++;
        printf("HV: T8152: cppc: mmio #%u dom=%u reg=0x%x %s val=0x%lx w=%d\n", cppc_trace_count,
               dom, reg, write ? "W" : "R", (unsigned long)val[0], width);
    }
    return true;
}

void hv_cppc_guest_entered(void)
{
    if (chip_id != T8152 || hv_windows_cpufreq_owned())
        return;

    spin_lock(&cppc_lock);
    if (!cppc_hooked) {
        if (hv_map_hook(HV_CPPC_BASE, hv_cppc_mmio, HV_CPPC_SIZE) == 0)
            cppc_hooked = true;
        else
            printf("HV: T8152: cppc: failed to hook page 0x%lx\n", HV_CPPC_BASE);
    }

    cppc_epoch = mrs(CNTPCT_EL0);
    for (unsigned int dom = 0; dom < CPPC_DOMAINS; dom++) {
        struct cppc_domain *d = &domains[dom];
        u64 hz = cpufreq_get_cluster_hz(dom);
        u32 before_mhz = (u32)(hz / 1000000ULL);
        if (!before_mhz) {
            d->ready = false;
            continue;
        }
        d->cur_idx = mhz_to_idx(d, before_mhz);
        d->cur_mhz = d->table[d->cur_idx];
        d->desired_mhz = d->nom_mhz;
        d->last_ts = cppc_epoch;
        d->delivered_acc = 0;
        d->ready = true;
        domain_set_idx(dom, d->count - 1, cppc_epoch);
        printf("HV: T8152: cppc: %s %u -> %u MHz (P%u..P%u)\n", d->name, before_mhz, d->cur_mhz,
               CPPC_STATE0, CPPC_STATE0 + d->count - 1);
    }
    spin_unlock(&cppc_lock);
}
