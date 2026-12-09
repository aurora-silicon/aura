/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * T8142 (J813 / M5) ACPI 6.5 CPPC v3 DVFS service: Windows' inbox processor driver writes
 * DesiredPerformance through Mu's _CPC objects into a hooked page (layout in hv_cppc_t8142.h),
 * and this turns each cluster's highest request into a command state with the bounded T8142
 * setter in cpufreq.c. E and P are independent. Firmware CLPC/PMP keeps its own power and
 * thermal limits; nothing here touches voltage, PLL or throttling registers.
 *
 * The page is addressed by processor UID, never by the CPU that traps, so the same handler serves
 * Windows running directly in Aura's guest and as Hyper-V's root partition (FEAT_NV2): there an
 * L2 access reaches hv_handle_dabort_ipa() through hv_nv2.c's HV_NV2_EMULATE_L0 path with the
 * L1 IPA, which is this page.
 *
 * Safety: requests are clamped to E 2..9 / P 2..20 (state 1, the 300 MHz floor, is never
 * requested); each register write is the busy-polled set_pstate(); one failure stops all further
 * requests on that cluster for this boot, leaving it in the legal state it reached.
 */

#include "hv_cppc_t8142.h"
#include "cpufreq.h"
#include "hv.h"
#include "soc.h"
#include "utils.h"

#ifdef WINDOWS_CPPC

#define CPPC_CPU_STRIDE  0x40u
#define CPPC_CPUS        10u
#define CPPC_STATUS      0x1000u
#define CPPC_MAGIC       0x43385043u /* 'C8PC' */
#define CPPC_STATE0      2u
#define CPPC_TRACE_LIMIT 24u

/* Command state -> MHz from state 2 up (Glass AppleCpuFreqCore.c; docs/t8142-cpufreq.md). */
static const u32 ecpu_mhz[] = {972, 1152, 1584, 1992, 2352, 2700, 2964, 3048};
static const u32 pcpu_mhz[] = {1308, 1608, 1932, 2220, 2508, 2820, 3072, 3300, 3516, 3720,
                               3876, 4020, 4176, 4248, 4272, 4332, 4428, 4416, 4464};

struct cppc_cluster {
    const char *name;
    unsigned int index; /* cpufreq_t8142_* cluster index */
    u32 first_uid;
    u32 ncpu;
    const u32 *mhz;
    u32 max_state;   /* highest state requests may reach */
    u32 nominal_mhz; /* _CPC Highest = Nominal = Reference performance */
    u32 vote[6];     /* per-core DesiredPerformance, 0 = none yet */
    u32 state;       /* last seen command state */
    u64 last_ts;
    u64 delivered;
    u32 transitions;
    bool failed;
};

static struct cppc_cluster clusters[2] = {
    {.name = "ECPU0", .index = 0, .first_uid = 0, .ncpu = 6, .mhz = ecpu_mhz,
     .max_state = CPPC_STATE0 + ARRAY_SIZE(ecpu_mhz) - 1, .nominal_mhz = 3048},
    {.name = "PCPU0", .index = 1, .first_uid = 6, .ncpu = 4, .mhz = pcpu_mhz,
     .max_state = CPPC_STATE0 + ARRAY_SIZE(pcpu_mhz) - 1, .nominal_mhz = 4464},
};

static u64 cppc_epoch;
static u32 cppc_writes;
static u32 cppc_trace;
static bool cppc_ready;
static DECLARE_SPINLOCK(cppc_lock);

static u32 state_mhz(const struct cppc_cluster *c, u32 state)
{
    if (state < CPPC_STATE0)
        return 300;
    if (state > c->max_state)
        state = c->max_state;
    return c->mhz[state - CPPC_STATE0];
}

/* The lowest legal state whose frequency meets `perf` MHz (the P table is not monotonic). */
static u32 perf_to_state(const struct cppc_cluster *c, u32 perf)
{
    for (u32 s = CPPC_STATE0; s <= c->max_state; s++) {
        if (state_mhz(c, s) >= perf)
            return s;
    }
    return c->max_state;
}

/* Account delivered work at the old command state, then pick up the live one. */
static void cluster_sync(struct cppc_cluster *c, u64 now)
{
    if (now > c->last_ts)
        c->delivered += ((now - c->last_ts) * state_mhz(c, c->state)) / c->nominal_mhz;
    c->last_ts = now;
    u32 live = cpufreq_t8142_state(c->index);
    if (live)
        c->state = live;
}

static void cluster_request(struct cppc_cluster *c, u32 slot, u32 perf, u64 now)
{
    u32 lo = state_mhz(c, CPPC_STATE0);

    if (perf < lo)
        perf = lo;
    if (perf > c->nominal_mhz)
        perf = c->nominal_mhz;
    c->vote[slot] = perf;
    if (c->failed)
        return;

    u32 agg = 0;
    for (u32 i = 0; i < c->ncpu; i++)
        agg = max(agg, c->vote[i]);
    u32 target = perf_to_state(c, agg);

    cluster_sync(c, now);
    if (target == c->state)
        return;

    u32 from = c->state;
    if (cpufreq_t8142_set_state(c->index, target) < 0) {
        c->failed = true;
        printf("HV: T8142 cppc: %s request %u -> %u failed; no further requests this boot\n",
               c->name, from, target);
    } else {
        c->transitions++;
        if (cppc_trace < CPPC_TRACE_LIMIT) {
            cppc_trace++;
            printf("HV: T8142 cppc: %s %u -> %u (%u MHz)\n", c->name, from, target,
                   state_mhz(c, target));
        }
    }
    /* The time spent switching counts at the old state; read where the cluster is now. */
    u32 live = cpufreq_t8142_state(c->index);
    if (live)
        c->state = live;
}

static u32 status_read(u32 off)
{
    switch (off) {
        case 0x00:
            return CPPC_MAGIC;
        case 0x04:
            return clusters[0].state;
        case 0x08:
            return clusters[1].state;
        case 0x0c:
            return (clusters[0].failed ? 1u : 0u) | (clusters[1].failed ? 2u : 0u);
        case 0x10:
            return clusters[0].transitions;
        case 0x14:
            return clusters[1].transitions;
        case 0x18:
            return cppc_writes;
        default:
            return 0;
    }
}

static bool hv_cppc_t8142_mmio(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_CPPC_T8142_BASE;
    u64 now = hv_host_counter();

    spin_lock(&cppc_lock);
    if (off >= CPPC_STATUS) {
        if (!write)
            val[0] = off < CPPC_STATUS + 0x100 ? status_read((u32)(off - CPPC_STATUS) & ~3u) : 0;
        spin_unlock(&cppc_lock);
        return true;
    }

    u32 uid = (u32)(off / CPPC_CPU_STRIDE);
    u32 reg = (u32)(off % CPPC_CPU_STRIDE);
    if (uid >= CPPC_CPUS) {
        if (!write)
            val[0] = 0;
        spin_unlock(&cppc_lock);
        return true;
    }
    struct cppc_cluster *c = &clusters[uid < clusters[1].first_uid ? 0 : 1];
    u32 slot = uid - c->first_uid;

    if (write) {
        if (reg == 0x00) {
            cppc_writes++;
            cluster_request(c, slot, (u32)val[0], now);
        }
    } else {
        u64 out = 0;
        cluster_sync(c, now);
        switch (reg) {
            case 0x00: /* DesiredPerformance */
                out = c->vote[slot] ? c->vote[slot] : state_mhz(c, c->state);
                break;
            case 0x08: /* ReferencePerformanceCounter */
                out = now - cppc_epoch;
                break;
            case 0x0c:
                out = (now - cppc_epoch) >> 32;
                break;
            case 0x10: /* DeliveredPerformanceCounter */
                out = c->delivered;
                break;
            case 0x14:
                out = c->delivered >> 32;
                break;
            case 0x20:
                out = state_mhz(c, c->state);
                break;
            case 0x24:
                out = c->state;
                break;
            default: /* 0x18 PerformanceLimited and the rest */
                out = 0;
                break;
        }
        val[0] = (width < 3) ? (u32)out : out;
    }
    spin_unlock(&cppc_lock);
    return true;
}

int hv_cppc_t8142_prepare(void)
{
    if (chip_id != T8142)
        return -1;
    if (cppc_ready)
        return 0;

    /* E: requests stay within the states the ADT's E table (voltage-states1-sram) carries. */
    u32 emax = 0;
    for (u32 s = CPPC_STATE0; s < CPPC_STATE0 + ARRAY_SIZE(ecpu_mhz); s++) {
        u32 khz = cpufreq_t8142_ecpu_khz(s);
        if (!khz)
            break;
        u32 mhz = ecpu_mhz[s - CPPC_STATE0];
        if (khz / 1000 + 50 < mhz || khz / 1000 > mhz + 50)
            printf("HV: T8142 cppc: E state %u is %u kHz in the ADT, %u MHz in the table\n", s,
                   khz, mhz);
        emax = s;
    }
    if (emax < CPPC_STATE0 + 1) {
        printf("HV: T8142 cppc: no E table in the ADT; CPPC off\n");
        return -1;
    }
    clusters[0].max_state = emax;

    cppc_epoch = hv_host_counter();
    for (unsigned int i = 0; i < ARRAY_SIZE(clusters); i++) {
        struct cppc_cluster *c = &clusters[i];
        c->state = cpufreq_t8142_state(c->index);
        if (!c->state) {
            printf("HV: T8142 cppc: %s command state unreadable; CPPC off\n", c->name);
            return -1;
        }
        c->last_ts = cppc_epoch;
        c->delivered = 0;
    }
    if (hv_map_hook(HV_CPPC_T8142_BASE, hv_cppc_t8142_mmio, HV_CPPC_T8142_SIZE) < 0) {
        printf("HV: T8142 cppc: failed to hook 0x%lx; CPPC off\n", HV_CPPC_T8142_BASE);
        return -1;
    }
    cppc_ready = true;
    printf("HV: T8142 cppc: _CPC page 0x%lx; E state %u (2..%u, %u MHz max), P state %u "
           "(2..%u, %u MHz max)\n",
           HV_CPPC_T8142_BASE, clusters[0].state, clusters[0].max_state,
           state_mhz(&clusters[0], clusters[0].max_state), clusters[1].state,
           clusters[1].max_state, state_mhz(&clusters[1], clusters[1].max_state));
    return 0;
}

#else

int hv_cppc_t8142_prepare(void)
{
    return -1;
}

#endif
