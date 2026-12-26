/* SPDX-License-Identifier: MIT */
/*
 * Suspend to RAM under a Windows guest: see hv_s2r.h for the modes and the ways it could go
 * wrong.
 */

#include "hv_s2r.h"
#include "hv.h"
#include "hv_exit_record.h"
#include "hv_platform.h"
#include "hv_s2r_cpu.h"
#include "hv_s2r_soc.h"
#include "hv_s2r_test.h"
#include "hv_vcpu_snapshot.h"
#include "malloc.h"
#include "smp.h"
#include "string.h"
#include "utils.h"

/* One core's rehearsal: what it saved, and what it found after the restore. */
struct hv_s2r_rehearsal {
    struct hv_vcpu_snapshot before, after;
    u64 next; /* CNTPCT of this core's next one */
};

static enum hv_s2r_mode hv_s2r_mode;
static enum hv_s2r_mode hv_s2r_payload_mode;
static bool hv_s2r_standby_locked_off;
static struct hv_s2r_rehearsal *hv_s2r_rehearsals; /* MAX_CPUS of them */
static bool hv_s2r_rehearsing;
static u64 hv_s2r_cpus_ok;   /* this epoch, by CPU index */
static u64 hv_s2r_test_cpus; /* the same of all the test's epochs */
static u32 hv_s2r_count_ok;
static u32 hv_s2r_count_refused;
static u32 hv_s2r_last_refusal;
/* Failure mode 11: the last finished epoch, as hv_s2r_report_word() made it. */
static u32 hv_s2r_last_word;

void hv_s2r_set_mode(enum hv_s2r_mode mode)
{
    hv_s2r_mode = mode;
    hv_s2r_payload_mode = mode;
}

/* Failure mode 2. */
int hv_s2r_standby_wanted(void)
{
    return __atomic_load_n(&hv_s2r_mode, __ATOMIC_ACQUIRE) >= HV_S2R_STANDBY;
}

int hv_s2r_standby_disabled(void)
{
    return __atomic_load_n(&hv_s2r_standby_locked_off, __ATOMIC_ACQUIRE) ? 1 : 0;
}

unsigned long long hv_s2r_limit_mode(unsigned long long max_mode)
{
    enum hv_s2r_mode cur;

    if (max_mode > HV_S2R_SOC)
        return 0;
    if (hv_standby_ctl(HV_STANDBY_CTL_QUERY) != 0)
        return 0;

    cur = __atomic_load_n(&hv_s2r_mode, __ATOMIC_ACQUIRE);
    if (max_mode < (unsigned long long)cur) {
        __atomic_store_n(&hv_s2r_mode, (enum hv_s2r_mode)max_mode, __ATOMIC_RELEASE);
        if (max_mode < HV_S2R_SOC)
            hv_s2r_soc_disarm();
        /* The test runs the steps itself, whatever the guest may do. */
        if (max_mode < HV_S2R_FREEZE && !hv_s2r_test_armed())
            hv_s2r_cpu_limit(max_mode >= HV_S2R_CYCLE, 0);
        if (max_mode < HV_S2R_REHEARSE && !hv_s2r_test_armed())
            __atomic_store_n(&hv_s2r_rehearsing, false, __ATOMIC_RELEASE);
        printf("HV: s2r: mode limited %d -> %d by firmware\n", (int)cur, (int)max_mode);
        cur = (enum hv_s2r_mode)max_mode;
    }
    if (max_mode == HV_S2R_OFF)
        __atomic_store_n(&hv_s2r_standby_locked_off, true, __ATOMIC_RELEASE);

    return (1ULL << 63) | (unsigned long long)cur;
}

unsigned long long hv_s2r_caps_word(int winhib)
{
    unsigned long long cur = (unsigned long long)__atomic_load_n(&hv_s2r_mode, __ATOMIC_ACQUIRE);
    unsigned long long payload = (unsigned long long)hv_s2r_payload_mode;

    return (1ULL << 63) | (cur & 0xFFULL) | ((payload & 0xFFULL) << 8) |
           ((winhib ? 1ULL : 0ULL) << 16);
}

void hv_s2r_init(void)
{
    if (hv_s2r_mode < HV_S2R_REHEARSE || !hv_soc_caps_get()->supports_soc_sleep_query)
        return;

    size_t size = MAX_CPUS * sizeof(*hv_s2r_rehearsals);

    hv_s2r_rehearsals = memalign(__alignof__(*hv_s2r_rehearsals), size);
    if (!hv_s2r_rehearsals) {
        printf("HV: s2r: no memory for the rehearsal, it stays off\n");
        return;
    }
    memset(hv_s2r_rehearsals, 0, size);
    /* Failure mode 12: armed, before any epoch ended.  Never 0, which reads as "refused". */
    __atomic_store_n(&hv_s2r_last_word,
                     hv_s2r_report_word(&(struct hv_s2r_report){.armed = 1, .mode = hv_s2r_mode}),
                     __ATOMIC_RELEASE);
    __atomic_store_n(&hv_s2r_rehearsing, true, __ATOMIC_RELEASE);
    printf("HV: s2r: register rehearsal on during standby (winsleep=%d); the SoC does not sleep\n",
           hv_s2r_mode);
    if (hv_s2r_mode >= HV_S2R_CYCLE)
        hv_s2r_cpu_init(hv_s2r_mode >= HV_S2R_FREEZE);
    if (hv_s2r_mode >= HV_S2R_SOC)
        hv_s2r_soc_init();
}

/* Failure mode 5. */
static void hv_s2r_rehearsal_failed(const struct hv_s2r_rehearsal *r, int diff)
{
    if (!__atomic_exchange_n(&hv_s2r_rehearsing, false, __ATOMIC_ACQ_REL))
        return;
    if (diff < HV_VCPU_REG_COUNT)
        printf("HV: s2r: rehearsal FAILED on CPU %u: %s was 0x%lx, came back 0x%lx; stopped\n",
               smp_id(), hv_vcpu_reg_name(diff), (u64)r->before.reg[diff], (u64)r->after.reg[diff]);
    else
        printf("HV: s2r: rehearsal FAILED on CPU %u: %s did not come back; stopped\n", smp_id(),
               hv_vcpu_reg_name(diff));
    hv_windows_s2r_fail(smp_id(), hv_s2r_test_fail_word(HV_S2R_FAIL_DIFFERS, diff),
                        diff < HV_VCPU_REG_COUNT ? r->before.reg[diff] : 0,
                        diff < HV_VCPU_REG_COUNT ? r->after.reg[diff] : 0, false);
}

/* ---- the test of the steps (hv_s2r_test.h) ---- */

static struct hv_s2r_test hv_s2r_test;
static u32 hv_s2r_test_open; /* enum hv_s2r_test_step, from before its epoch until after it */

void hv_s2r_test_set(const char *line)
{
    if (!hv_s2r_test_parse(line, &hv_s2r_test))
        hv_s2r_test.start_s = 0;
}

void hv_s2r_test_start(u64 now, u64 freq)
{
    if (!hv_s2r_test.start_s)
        return;
    if (!hv_s2r_rehearsals || hv_s2r_payload_mode < HV_S2R_FREEZE) {
        printf("HV: s2r: test ignored: it needs winsleep=4 and up\n");
        hv_s2r_test.start_s = 0;
        return;
    }
    hv_s2r_test_begin(&hv_s2r_test, now, freq);
    printf("HV: s2r: test: from %u s, steps", hv_s2r_test.start_s);
    for (const u8 *step = hv_s2r_test.order; *step != HV_S2R_TEST_NONE; step++)
        printf(" %u", *step);
    printf("\n");
}

bool hv_s2r_test_armed(void)
{
    return hv_s2r_test.start_s && hv_windows_trial_running();
}

enum hv_s2r_test_step hv_s2r_test_now(void)
{
    return (enum hv_s2r_test_step)__atomic_load_n(&hv_s2r_test_open, __ATOMIC_ACQUIRE);
}

static bool hv_s2r_test_passed(void)
{
    u64 cores = hv_s2r_cpu_cores();

    if (hv_s2r_test.step == HV_S2R_TEST_REHEARSE) {
        cores |= BIT(boot_cpu_idx);
        return __atomic_load_n(&hv_s2r_cpus_ok, __ATOMIC_RELAXED) == cores &&
               __atomic_load_n(&hv_s2r_count_ok, __ATOMIC_RELAXED) >=
                   3 * (u32)__builtin_popcountll(cores);
    }
    return hv_s2r_cpu_passed(hv_s2r_test.step);
}

enum hv_s2r_test_event hv_s2r_test_poll(u64 now, u64 freq)
{
    bool open = hv_s2r_test.open;

    if (!hv_s2r_test_armed())
        return HV_S2R_TEST_NOTHING;

    enum hv_s2r_test_event e = hv_s2r_test_tick(
        &hv_s2r_test, now, freq, open && hv_s2r_test_passed(),
        open && (!__atomic_load_n(&hv_s2r_rehearsing, __ATOMIC_ACQUIRE) || hv_s2r_cpu_stopped()));

    if (e == HV_S2R_TEST_OPEN) {
        printf("HV: s2r: test: step %u starts\n", hv_s2r_test.step);
        __atomic_store_n(&hv_s2r_test_open, hv_s2r_test.step, __ATOMIC_RELEASE);
    }
    return e;
}

void hv_s2r_test_closed(void)
{
    static const char *const result[] = {"did not run", "passed", "out of time", "FAILED"};

    __atomic_store_n(&hv_s2r_test_open, HV_S2R_TEST_NONE, __ATOMIC_RELEASE);
    printf("HV: s2r: test: step %u %s\n", hv_s2r_test.step,
           result[hv_s2r_test.result[hv_s2r_test.step] & 3]);
}

u32 hv_s2r_test_results(void)
{
    u32 results = 0;

    for (u32 i = 1; i < HV_S2R_TEST_STEPS; i++)
        results |= (u32)(hv_s2r_test.result[i] & 3) << (2 * (i - 1));
    return results;
}

bool hv_s2r_test_started(void)
{
    return hv_s2r_test.step != HV_S2R_TEST_NONE;
}

bool hv_s2r_test_record(u64 *esr, u64 *addr)
{
    if (!hv_s2r_test_started())
        return false;
    hv_s2r_cpu_test_record(esr, addr);
    *addr |= (hv_s2r_test_results() & 0xff) | (u64)hv_s2r_test.step << 8;
    return true;
}

u8 hv_s2r_test_rehearsed(void)
{
    u64 cpus = __atomic_load_n(&hv_s2r_test_cpus, __ATOMIC_RELAXED) |
               __atomic_load_n(&hv_s2r_cpus_ok, __ATOMIC_RELAXED);

    return (u8)(__atomic_load_n(&hv_s2r_last_refusal, __ATOMIC_RELAXED) << 4 |
                (__builtin_popcountll(cpus) & 0xf));
}

/* What the steps run as: the payload's mode in the test, which the guest does not lower. */
static enum hv_s2r_mode hv_s2r_run_mode(void)
{
    if (hv_s2r_test_now())
        return HV_S2R_FREEZE;
    return __atomic_load_n(&hv_s2r_mode, __ATOMIC_ACQUIRE);
}

/* Failure mode 14. */
int hv_s2r_gathers(void)
{
    return __atomic_load_n(&hv_s2r_rehearsing, __ATOMIC_ACQUIRE);
}

/* From hv_guest_idle_wait(): this core's guest registers are in its frame or still live. */
int hv_s2r_idle(void)
{
    if (!hv_s2r_gathers())
        return 0;

    struct hv_s2r_rehearsal *r = &hv_s2r_rehearsals[smp_id()];
    u64 now = hv_host_counter();
    bool standby = hv_standby_ctl(HV_STANDBY_CTL_QUERY) & 1;
    u64 generation = hv_s2r_soc_generation();

    hv_s2r_cpu_idle(standby, __atomic_load_n(&hv_s2r_cpus_ok, __ATOMIC_RELAXED));
    if (hv_s2r_soc_generation() != generation)
        return 1; /* failure mode 15 */
    if (!hv_s2r_rehearsal_due(1, standby, now, r->next))
        return 0;
    r->next = now + mrs(CNTFRQ_EL0);

    int diff;
    enum hv_vcpu_refusal no = hv_vcpu_snapshot_rehearse(&r->before, &r->after, &diff);

    if (no != HV_VCPU_OK) {
        __atomic_store_n(&hv_s2r_last_refusal, no, __ATOMIC_RELAXED);
        __atomic_add_fetch(&hv_s2r_count_refused, 1, __ATOMIC_RELAXED);
    } else if (diff >= 0) {
        hv_s2r_rehearsal_failed(r, diff);
    } else {
        __atomic_or_fetch(&hv_s2r_cpus_ok, BIT(smp_id()), __ATOMIC_RELAXED);
        __atomic_add_fetch(&hv_s2r_count_ok, 1, __ATOMIC_RELAXED);
    }
    return 0;
}

/* From hv_standby_ctl() as the epoch ends: one line, then a clean start (failure mode 6). */
void hv_s2r_epoch_end(void)
{
    enum hv_s2r_mode mode = hv_s2r_run_mode();

    if (!hv_s2r_rehearsals || mode < HV_S2R_REHEARSE)
        return;

    u32 ok = __atomic_exchange_n(&hv_s2r_count_ok, 0, __ATOMIC_RELAXED);
    u32 refused = __atomic_exchange_n(&hv_s2r_count_refused, 0, __ATOMIC_RELAXED);
    u64 cpus = __atomic_exchange_n(&hv_s2r_cpus_ok, 0, __ATOMIC_RELAXED);
    __atomic_or_fetch(&hv_s2r_test_cpus, cpus, __ATOMIC_RELAXED);
    struct hv_s2r_report r = {
        .armed = 1,
        .mode = mode,
        .rehearsed = cpus,
        .refused = refused,
        .rehearsal_stopped = !__atomic_load_n(&hv_s2r_rehearsing, __ATOMIC_RELAXED),
    };

    printf("HV: s2r: epoch rehearsals ok %u on cpus 0x%lx, refused %u (last reason %u)%s\n", ok,
           cpus, refused, __atomic_load_n(&hv_s2r_last_refusal, __ATOMIC_RELAXED),
           __atomic_load_n(&hv_s2r_rehearsing, __ATOMIC_RELAXED) ? "" : ", stopped by a failure");
    hv_s2r_cpu_epoch_end(&r);
    if (mode >= HV_S2R_SOC)
        hv_s2r_soc_epoch_end(&r);
    __atomic_store_n(&hv_s2r_last_word, hv_s2r_report_word(&r), __ATOMIC_RELEASE);
}

/* Failure modes 8 and 11. */
u32 hv_s2r_exit_word(void)
{
    if (!hv_s2r_rehearsals)
        return 1;
    if (__atomic_load_n(&hv_s2r_mode, __ATOMIC_ACQUIRE) < HV_S2R_REHEARSE)
        return 1;
    return __atomic_load_n(&hv_s2r_last_word, __ATOMIC_ACQUIRE);
}
