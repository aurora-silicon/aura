# SPDX-License-Identifier: MIT
"""Hardware SPIs of the software GIC CPU interface (src/hv/windows/hv_exc_gic.c): they go to the
CPU GICD_IROUTER names, and wait for it while it is not up.

After a hibernation resume the distributor routes lines to CPUs that Windows has not started yet.
"""
from pathlib import Path
import shutil
import subprocess

import pytest

REPO = Path(__file__).resolve().parents[2]
GIC = (REPO / 'src/hv/windows/hv_exc_gic.c').read_text()

PRELUDE = r'''
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;
#define BIT(n) (1UL << (n))
#define MAX_CPUS 10
#define HV_GIC_MAX_INTID 1020
#define HV_GIC_INTID_WORDS ((HV_GIC_MAX_INTID + 31) / 32)
#define GICV3_CPUIF_NR_INTID 1020
struct hv_gic_cpuif { u32 pending[HV_GIC_INTID_WORDS], active[HV_GIC_INTID_WORDS], pending_words;
                      bool valid; };
static struct hv_gic_cpuif gic_cpuif[MAX_CPUS];
static bool gic_cpuif_brought_up[MAX_CPUS], gic_cpuif_blocked_logged[MAX_CPUS];
static struct gicv3_cpuif { int x; } t8152_cpuif[MAX_CPUS];
static int boot_cpu_idx = 6;
static bool alive[MAX_CPUS];
static __thread int this_cpu;
static u32 enabled[HV_GIC_INTID_WORDS];
static u64 routes[HV_GIC_MAX_INTID];
static bool masked[HV_GIC_MAX_INTID];
#define printf(...) ((void)0)
static int smp_id(void) { return this_cpu; }
static bool smp_is_alive(int cpu) { return __atomic_load_n(&alive[cpu], __ATOMIC_SEQ_CST); }
/* two clusters, as MPIDR_EL1 numbers them */
static u64 smp_get_mpidr(int cpu) { return 0x80000000UL | (cpu < 6 ? cpu : 0x100 + cpu - 6); }
static u16 hv_vgic3_num_cpus(void) { return MAX_CPUS; }
static int hv_vgic3_cpu_for_frame(u16 frame) { return frame; }
static u64 hv_vgic3_spi_route(u32 i) { return __atomic_load_n(&routes[i], __ATOMIC_ACQUIRE); }
static bool hv_vgic3_spi_enabled(u32 i)
{ return __atomic_load_n(&enabled[i / 32], __ATOMIC_ACQUIRE) >> (i % 32) & 1; }
static bool hv_aic_alias_is_owned(u32 i) { return i >= 32; }
static u32 hv_aic_alias_to_physical(u32 i) { return i; }
static void aic_set_mask(int i, bool m) { __atomic_store_n(&masked[i], m, __ATOMIC_SEQ_CST); }
static struct hv_gic_cpuif *hv_gic_cpuif_this(void) { return &gic_cpuif[this_cpu]; }
static int synced, kicked;
static void hv_gic_cpuif_sync_vi(void) { __atomic_fetch_add(&synced, 1, __ATOMIC_RELAXED); }
static void hv_kick_cpu(int cpu) { __atomic_fetch_or(&kicked, 1 << cpu, __ATOMIC_RELAXED); }
static bool hv_soft_gic_cpuif(void) { return true; }
static bool hv_t8152_gic(void) { return false; }
static bool hv_t8152_gic_owned(void) { return false; }
static void hv_t8152_gic_set_pending(u32 i) { (void)i; }
static void hv_t8152_gic_sync_vi(void) {}
static int hv_gic_spi_target_for_route(u64 r, u64 self) { (void)r; return (int)self; }
static bool gicv3_cpuif_is_pending(struct gicv3_cpuif *c, u32 i) { (void)c; (void)i; return false; }
static bool gicv3_cpuif_is_active(struct gicv3_cpuif *c, u32 i) { (void)c; (void)i; return false; }
static void gicv3_cpuif_clear_pending(struct gicv3_cpuif *c, u32 i) { (void)c; (void)i; }
'''

MAIN = r'''
static bool pends(int cpu, u32 i) { return hv_gic_bitmap_test(gic_cpuif[cpu].pending, i); }
static bool held(u32 i) { return hv_gic_bitmap_test(gic_spi_held, i); }
static int copies(u32 i)
{
    int n = held(i);
    for (int cpu = 0; cpu < MAX_CPUS; cpu++)
        n += pends(cpu, i);
    return n;
}
static u64 route_to(int cpu) { return smp_get_mpidr(cpu) & 0xff00ffffffUL & ~0x80000000UL; }

/* what the ICC_IGRPEN1_EL1 and GICD handlers do around the functions under test */
static void bring_up(int cpu)
{
    this_cpu = cpu;
    memset(gic_cpuif[cpu].pending, 0, sizeof(gic_cpuif[cpu].pending));
    gic_cpuif[cpu].pending_words = 0;
    __atomic_store_n(&gic_cpuif_brought_up[cpu], true, __ATOMIC_SEQ_CST);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    hv_gic_spi_release_held();
}
static void start(int cpu)
{
    __atomic_store_n(&gic_cpuif[cpu].valid, true, __ATOMIC_SEQ_CST);
    __atomic_store_n(&alive[cpu], true, __ATOMIC_SEQ_CST);
}
static void set_route(u32 i, u64 r)
{
    if (__atomic_exchange_n(&routes[i], r, __ATOMIC_SEQ_CST) != r)
        hv_gic_spi_reroute(i);
}
static void enable(u32 i)
{
    __atomic_fetch_or(&enabled[i / 32], (u32)BIT(i % 32), __ATOMIC_SEQ_CST);
    aic_set_mask(i, false);
}
static void disable(u32 i)
{
    __atomic_fetch_and(&enabled[i / 32], ~(u32)BIT(i % 32), __ATOMIC_SEQ_CST);
    aic_set_mask(i, true);
    hv_gic_spi_disable(i);
}
static void reset(void)
{
    memset(gic_cpuif, 0, sizeof(gic_cpuif));
    memset(gic_cpuif_brought_up, 0, sizeof(gic_cpuif_brought_up));
    memset(gic_spi_held, 0, sizeof(gic_spi_held));
    memset(alive, 0, sizeof(alive));
    memset(enabled, 0, sizeof(enabled));
    memset(routes, 0, sizeof(routes));
    kicked = synced = 0;
    gic_cpuif[boot_cpu_idx].valid = true; /* the boot CPU never sets its alive flag */
    bring_up(boot_cpu_idx);
}

static void scenario(void)
{
    const u32 nvme = 996, other = 500, stray = 700;

    reset();
    set_route(nvme, route_to(3)), enable(nvme);
    set_route(other, route_to(8)), enable(other);
    set_route(stray, 0x5500), enable(stray);

    /* only the boot CPU runs: a line for another CPU waits, on nobody's interface */
    hv_gic_cpuif_set_pending(nvme);
    hv_gic_cpuif_set_pending(other);
    assert(held(nvme) && held(other) && copies(nvme) == 1 && !kicked);
    /* a route that names no CPU still goes to the boot CPU, a route to itself stays */
    hv_gic_cpuif_set_pending(stray);
    assert(pends(6, stray) && copies(stray) == 1);

    /* a CPU that runs but has not enabled its interface would lose it in the reset */
    start(3);
    hv_gic_cpuif_set_pending(nvme);
    assert(held(nvme) && copies(nvme) == 1);
    bring_up(3);
    assert(pends(3, nvme) && copies(nvme) == 1 && held(other));

    /* once up, delivered directly, from any CPU */
    this_cpu = 6;
    hv_gic_pending_clear(&gic_cpuif[3], nvme);
    hv_gic_cpuif_set_pending(nvme);
    assert(pends(3, nvme) && copies(nvme) == 1 && kicked == 1 << 3);

    /* a new route moves a waiting line to a CPU that is up, and back */
    set_route(other, route_to(3));
    assert(pends(3, other) && copies(other) == 1);
    set_route(other, route_to(9));
    assert(held(other) && copies(other) == 1);

    /* a disabled line does not come back when its CPU does */
    disable(other);
    assert(!copies(other) && masked[other]);
    start(9), bring_up(9);
    assert(!copies(other));
    /* nor one disabled while it was raised */
    this_cpu = 6;
    hv_gic_cpuif_set_pending(other);
    assert(!copies(other) && masked[other]);
}

/*
 * Races: every CPU raises lines (AIC EVENT gives a line to one CPU and masks it) while the guest
 * routes, disables and enables them and starts the others. No enabled line may be lost or doubled.
 */
#define LINES 24
#define FIRST 600
#ifdef __APPLE__
typedef struct {
    pthread_mutex_t mu;
    pthread_cond_t cv;
    unsigned count, arrived, gen;
} pthread_barrier_t;
static int pthread_barrier_init(pthread_barrier_t *b, const void *attr, unsigned count)
{
    (void)attr;
    pthread_mutex_init(&b->mu, NULL);
    pthread_cond_init(&b->cv, NULL);
    b->count = count;
    b->arrived = 0;
    b->gen = 0;
    return 0;
}
static int pthread_barrier_wait(pthread_barrier_t *b)
{
    pthread_mutex_lock(&b->mu);
    unsigned g = b->gen;
    if (++b->arrived == b->count) {
        b->arrived = 0;
        b->gen++;
        pthread_cond_broadcast(&b->cv);
    } else {
        while (b->gen == g)
            pthread_cond_wait(&b->cv, &b->mu);
    }
    pthread_mutex_unlock(&b->mu);
    return 0;
}
#endif
static pthread_barrier_t gate;
static bool raised[LINES];

static void *raiser(void *arg)
{
    int cpu = (int)(intptr_t)arg;
    this_cpu = cpu;
    pthread_barrier_wait(&gate);
    if (cpu != boot_cpu_idx) {
        start(cpu);
        bring_up(cpu);
    }
    for (u32 n = 0; n < LINES; n++)
        if (n % MAX_CPUS == (u32)cpu) {
            hv_gic_cpuif_set_pending(FIRST + n);
            __atomic_store_n(&raised[n], true, __ATOMIC_SEQ_CST);
        }
    return NULL;
}
static void *router(void *arg)
{
    this_cpu = 6;
    pthread_barrier_wait(&gate);
    for (u32 n = 0; n < LINES; n++)
        set_route(FIRST + n, route_to((int)((n * 7 + (uintptr_t)arg) % MAX_CPUS)));
    for (u32 n = 0; n < LINES; n += 5)
        disable(FIRST + n);
    return NULL;
}

static void races(int rounds)
{
    pthread_barrier_init(&gate, NULL, MAX_CPUS + 1);
    for (int round = 0; round < rounds; round++) {
        pthread_t t[MAX_CPUS + 1];
        reset();
        memset(raised, 0, sizeof(raised));
        for (u32 n = 0; n < LINES; n++) {
            routes[FIRST + n] = route_to((int)((n + (u32)round) % MAX_CPUS));
            enable(FIRST + n);
        }
        for (int cpu = 0; cpu < MAX_CPUS; cpu++)
            pthread_create(&t[cpu], NULL, raiser, (void *)(intptr_t)cpu);
        pthread_create(&t[MAX_CPUS], NULL, router, (void *)(intptr_t)round);
        for (int i = 0; i <= MAX_CPUS; i++)
            pthread_join(t[i], NULL);
        for (u32 n = 0; n < LINES; n++) {
            u32 i = FIRST + n;
            int want = (int)((n * 7 + (u32)round) % MAX_CPUS);
            assert(raised[n]);
            if (n % 5 == 0)
                assert(!copies(i));
            else
                assert(copies(i) == 1 && pends(want, i) &&
                       (gic_cpuif[want].pending_words >> (i / 32) & 1));
        }
    }
}

int main(void)
{
    scenario();
    races(ROUNDS);
    return 0;
}
'''


def between(start, end):
    a = GIC.index(start)
    return GIC[a:GIC.index('\n}\n', GIC.index(end, a)) + 3]


def test_spi_waits_for_the_cpu_it_is_routed_to(tmp_path):
    cc = shutil.which('clang')
    if cc is None:
        pytest.skip('no host clang')
    defines = '\n'.join(line for line in GIC.splitlines()
                        if line.startswith('#define HV_GIC_IROUTER_'))
    source = (PRELUDE + defines + '\n' +
              between('static int hv_gic_spi_route_match(', 'static int hv_gic_spi_route_match(') +
              between('static bool hv_gic_bitmap_test(', 'static bool hv_gic_bitmap_test(') +
              between('static inline void hv_gic_pending_set(', 'static inline bool hv_gic_pending_clear(') +
              between('static u32 gic_spi_held[', 'void hv_gic_spi_reroute(') +
              MAIN.replace('ROUNDS', '4000'))
    c = tmp_path / 'spi_hold.c'
    c.write_text(source)
    subprocess.run([cc, '-std=gnu11', '-O2', '-g', '-Wall', '-Werror', '-Wno-unused-function', '-pthread',
                    str(c), '-o', str(tmp_path / 'spi_hold')], check=True, timeout=60)
    subprocess.run([str(tmp_path / 'spi_hold')], check=True, timeout=60)


def test_bring_up_publishes_itself_after_the_reset():
    """An SPI pended between the two would be wiped, with its line still masked."""
    up = GIC[GIC.index('if (s->igrpen1 && !was && !gic_cpuif_brought_up[cpu]) {'):]
    up = up[:up.index('case SYSREG_ISS(ICC_SRE_EL1)')]
    reset = up.index('memset(s->active, 0, sizeof(s->active));')
    published = up.index('__atomic_store_n(&gic_cpuif_brought_up[cpu], true, __ATOMIC_SEQ_CST);')
    assert reset < up.index('hv_write_hcr(mrs(HCR_EL2) | HCR_IMO);') < published
    assert published < up.index('hv_gic_spi_release_held();')
