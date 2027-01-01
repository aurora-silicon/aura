/* SPDX-License-Identifier: MIT */
/*
 * Failure-first host E2E replay of src/hv/windows/hv_csm_smc.c.
 *
 * Exercises both read-only (AURA_CSM_SMC) and opt-in boost (AURA_CSM_BOOST)
 * builds against a deterministic J516c SMC model without hardware access:
 *  - J516c BSP scope gating (wrong chip/board/CPU)
 *  - Read-only telemetry, rate limit, missing key, and transport timeout
 *  - Cold wake from stationary 0/0 RPM in system mode (3/3), asymmetric 3/0
 *    mid-transition tolerance, two-poll >=1000 RPM confirmation, target/RPM
 *    ramp verification, cooldown non-blocking release, and multi-episode reset
 *  - Wake cancellation below 70 C (in 3/3 and 0/0), boundary-poll and delayed
 *    terminal close relock confirmation without repeating SMC writes
 *  - Refusal of cold wake on nonzero targets, pre-existing manual mode, or
 *    pre-existing Ftst=1
 *  - SMC takeover preservation during boost, cold wake spinup, and warm unlock
 *  - Correctness regressions: read_sensor must not fabricate mode1=0 on error,
 *    sub-1000 RPM below 75 C must arm 1-poll deferral, and unconfirmed release
 *    must suppress policy 1 (verified automatic)
 *  - Unlock, spinup, ramp, and relock deadlines plus transport-timeout stop
 */
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ADT_H
#define HV_H
#define SMC_H
#define __SMP_H__
#define __SOC_H__
#define UTILS_H

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define BIT(n)        (1ULL << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define T6030         0x6030
#define T6031         0x6031
#define T6034         0x6034
#define T8142         0x8142

typedef struct smc_dev {
    u32 timeout_usec;
} smc_dev_t;

static void *adt = (void *)1;
static bool mock_has_smc_node = true;
static u32 chip_id = T6031;
static u32 board_id = 0x46;
static int boot_cpu_idx = 0;
static int cur_cpu = 0;

static int adt_path_offset(void *a, const char *path)
{
    if (!a || !mock_has_smc_node)
        return -1;
    return strcmp(path, "/arm-io/smc") == 0 ? 1 : -1;
}

static int smp_id(void)
{
    return cur_cpu;
}

static u64 now_us = 1000000ULL;
static u32 mdelay_calls;
static u32 mdelay_total_ms;

static u64 timeout_calculate(u32 usec)
{
    return now_us + usec;
}

static bool timeout_expired(u64 deadline)
{
    return now_us > deadline;
}

static u32 fourcc(const char s[5])
{
    return ((u32)(u8)s[0] << 24) | ((u32)(u8)s[1] << 16) | ((u32)(u8)s[2] << 8) | (u32)(u8)s[3];
}

static u32 f32_bits(float v)
{
    u32 raw = 0;
    memcpy(&raw, &v, sizeof(raw));
    return raw;
}

struct mock_key {
    u32 key;
    u8 width;
    u32 val;
    int read_ret;
    int write_ret;
    int size_ret;
};

#define MAX_MOCK_KEYS 64
#define MAX_WRITE_LOG 64

struct write_rec {
    u32 key;
    u8 width;
    u32 val;
};

static struct {
    smc_dev_t dev;
    bool active;
    bool fail_init;
    bool reclaim_on_tach;
    u32 init_calls;
    u32 shutdown_calls;
    u32 read_calls;
    u32 write_calls;
    u32 size_calls;
    struct mock_key keys[MAX_MOCK_KEYS];
    size_t nkeys;
    struct write_rec writes[MAX_WRITE_LOG];
    size_t nwrites;
    /* Optional delayed auto-clear for Ftst / F0Md / F1Md during mdelay polling. */
    bool pending_relock_effect;
    u64 relock_effect_at;
    u8 relock_mode0;
    u8 relock_mode1;
    u8 relock_ftst;
} mock;

static char log_buf[16384];
static size_t log_len;

static void log_clear(void)
{
    log_len = 0;
    log_buf[0] = '\0';
}

#ifdef AURA_CSM_BOOST
static int csm_test_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(log_buf + log_len, sizeof(log_buf) - log_len, fmt, ap);
    va_end(ap);
    if (n > 0) {
        size_t avail = sizeof(log_buf) - 1 - log_len;
        log_len += (size_t)n < avail ? (size_t)n : avail;
    }
    return n;
}
#endif

static struct mock_key *find_key(u32 key)
{
    for (size_t i = 0; i < mock.nkeys; i++) {
        if (mock.keys[i].key == key)
            return &mock.keys[i];
    }
    return NULL;
}

static void set_key(const char name[5], u8 width, u32 val)
{
    u32 k = fourcc(name);
    struct mock_key *mk = find_key(k);
    if (!mk) {
        assert(mock.nkeys < MAX_MOCK_KEYS);
        mk = &mock.keys[mock.nkeys++];
        memset(mk, 0, sizeof(*mk));
        mk->key = k;
    }
    mk->width = width;
    mk->val = val;
    mk->read_ret = 0;
    mk->write_ret = 0;
    mk->size_ret = 0;
}

static void set_float(const char name[5], float v)
{
    set_key(name, 4, f32_bits(v));
}

static void set_key_err(const char name[5], int read_ret, int write_ret, int size_ret)
{
    struct mock_key *mk = find_key(fourcc(name));
    assert(mk != NULL);
    mk->read_ret = read_ret;
    mk->write_ret = write_ret;
    mk->size_ret = size_ret;
}

static void maybe_apply_delayed_relock(void)
{
    if (mock.pending_relock_effect && now_us >= mock.relock_effect_at) {
        mock.pending_relock_effect = false;
        set_key("F0Md", 1, mock.relock_mode0);
        set_key("F1Md", 1, mock.relock_mode1);
        set_key("Ftst", 1, mock.relock_ftst);
    }
}

#ifdef AURA_CSM_BOOST
static void mdelay(u32 ms)
{
    now_us += (u64)ms * 1000ULL;
    mdelay_calls++;
    mdelay_total_ms += ms;
    maybe_apply_delayed_relock();
}
#endif

static smc_dev_t *smc_init_timed(u32 timeout_usec)
{
    (void)timeout_usec;
    mock.init_calls++;
    if (mock.fail_init)
        return NULL;
    mock.active = true;
    mock.dev.timeout_usec = 0;
    return &mock.dev;
}

static void smc_set_timeout(smc_dev_t *smc, u32 usec)
{
    assert(smc == &mock.dev);
    smc->timeout_usec = usec;
}

static void smc_shutdown_timed(smc_dev_t *smc, u32 timeout_usec)
{
    (void)timeout_usec;
    if (!smc)
        return;
    assert(smc == &mock.dev);
    mock.shutdown_calls++;
    mock.active = false;
}

#ifdef AURA_CSM_BOOST
static int smc_key_size(smc_dev_t *smc, u32 key, u8 *size)
{
    assert(smc == &mock.dev && mock.active);
    mock.size_calls++;
    struct mock_key *mk = find_key(key);
    if (!mk)
        return 132;
    if (mk->size_ret)
        return mk->size_ret;
    *size = mk->width;
    return 0;
}
#endif

static int smc_read_key(smc_dev_t *smc, u32 key, void *buf, u32 size)
{
    assert(smc == &mock.dev && mock.active);
    mock.read_calls++;
    maybe_apply_delayed_relock();
    if (mock.reclaim_on_tach && key == fourcc("F0Ac")) {
        mock.reclaim_on_tach = false;
        set_key("F0Md", 1, 3);
        set_key("F1Md", 1, 3);
    }
    struct mock_key *mk = find_key(key);
    if (!mk)
        return 132;
    if (mk->read_ret)
        return mk->read_ret;
    u32 n = size < mk->width ? size : mk->width;
    memcpy(buf, &mk->val, n);
    return 0;
}

#ifdef AURA_CSM_BOOST
static int smc_write_u8(smc_dev_t *smc, u32 key, u8 value)
{
    assert(smc == &mock.dev && mock.active);
    mock.write_calls++;
    if (mock.nwrites < MAX_WRITE_LOG) {
        mock.writes[mock.nwrites++] = (struct write_rec){.key = key, .width = 1, .val = value};
    }
    struct mock_key *mk = find_key(key);
    if (!mk)
        return 132;
    if (mk->write_ret)
        return mk->write_ret;
    /* By default simulate realistic J516c SMC latency: do NOT auto-flip F0Md/F1Md/Ftst
     * until the scenario advances state explicitly or delayed relock fires. */
    return 0;
}

static int smc_write_u32(smc_dev_t *smc, u32 key, u32 value)
{
    assert(smc == &mock.dev && mock.active);
    mock.write_calls++;
    if (mock.nwrites < MAX_WRITE_LOG) {
        mock.writes[mock.nwrites++] = (struct write_rec){.key = key, .width = 4, .val = value};
    }
    struct mock_key *mk = find_key(key);
    if (!mk)
        return 132;
    if (mk->write_ret)
        return mk->write_ret;
    return 0;
}
#endif

#define printf csm_test_printf
#include "../../src/hv/windows/hv_csm_smc.c"
#undef printf

static void reset_env(void)
{
    adt = (void *)1;
    mock_has_smc_node = true;
    chip_id = T6031;
    board_id = 0x46;
    boot_cpu_idx = 0;
    cur_cpu = 0;
    hv_csm_power_close();
    probe_state = 0;
    memset(&mock, 0, sizeof(mock));
    now_us = 1000000ULL;
    mdelay_calls = 0;
    mdelay_total_ms = 0;
    log_clear();

    set_key("BUIC", 1, 88);
    set_key("CHIS", 4, 0);
    set_key("CHSC", 1, 0);
    set_key("B0TE", 2, 120);
    set_key("B0AT", 2, 3052); /* 32.0 C */
    set_float("TVD0", 60.0f);
    set_key("FNum", 1, 2);
    set_key("F0Md", 1, 3);
    set_key("F1Md", 1, 3);
    set_float("F0Ac", 0.0f);
    set_float("F1Ac", 0.0f);
    set_float("F0Mx", 5600.0f);
    set_float("F1Mx", 6050.0f);
    set_float("F0Mn", 1000.0f);
    set_float("F1Mn", 1000.0f);
    set_float("F0Tg", 0.0f);
    set_float("F1Tg", 0.0f);
    set_key("Ftst", 1, 0);
}

static void poll_step(u64 dt_us, u64 out[3])
{
    now_us += dt_us;
    hv_csm_power_read(out);
}

static u32 fan_policy(const u64 out[3])
{
    if (!(out[0] & BIT(3)))
        return 0;
    return (u32)((out[0] >> 40) & 0xffu);
}

#ifdef AURA_CSM_BOOST
static size_t count_substr(const char *hay, const char *needle)
{
    size_t c = 0, nlen = strlen(needle);
    const char *p = hay;
    while ((p = strstr(p, needle)) != NULL) {
        c++;
        p += nlen;
    }
    return c;
}
#endif

static void test_scope_gate(void)
{
    u64 out[3];
    reset_env();
    /* Unprobed state: cached query must stay false with zero SMC calls. */
    assert(!hv_csm_power_probed());
    assert(mock.init_calls == 0 && mock.shutdown_calls == 0);
    /* J516c (T6031 0x46): probes once and caches result, closing temporary probe handle. */
    assert(hv_csm_power_available());
    assert(mock.init_calls == 1 && mock.shutdown_calls == 1 && !mock.active);
    assert(hv_csm_power_probed());
    assert(hv_csm_power_available());
    assert(mock.init_calls == 1); /* cached */
    cur_cpu = 1;
    assert(!hv_csm_power_probed());
    cur_cpu = 0;

    /* Sibling MBPs (J514c 0x45, T6034, T6030, etc.) work via runtime SMC/ADT probe. */
    reset_env();
    chip_id = T6031;
    board_id = 0x45;
    assert(hv_csm_power_available());

    reset_env();
    chip_id = T6034;
    board_id = 0x44;
    assert(hv_csm_power_available());

    reset_env();
    chip_id = T6030;
    board_id = 0x40;
    assert(hv_csm_power_available());

    /* Single-fan MBP (FNum == 1, BUIC present): available for telemetry without 2-fan boost. */
    reset_env();
    set_key("FNum", 1, 1);
    assert(hv_csm_power_available());
    poll_step(2000000ULL, out);
    assert((out[0] & BIT(0)) && (out[0] & BIT(6)) && (out[0] & BIT(8)) && !(out[0] & BIT(7)));

    /* Fanless MacBook Air (FNum == 0 or missing): cleanly reports unavailable,
     * and close keeps the negative cache intact without re-probing SMC. */
    reset_env();
    chip_id = T8142;
    board_id = 0x24;
    set_key("FNum", 1, 0);
    assert(!hv_csm_power_available());
    assert(!hv_csm_power_probed());
    assert(mock.init_calls == 1 && mock.shutdown_calls == 1 && !mock.active);
    assert(!hv_csm_power_close());
    assert(!hv_csm_power_available());
    assert(mock.init_calls == 1 && mock.shutdown_calls == 1);
    poll_step(2000000ULL, out);
    assert(out[0] == 0 && out[1] == 0 && out[2] == 0 && mock.init_calls == 1);

    reset_env();
    set_key_err("FNum", 132, 0, 0);
    assert(!hv_csm_power_available());
    poll_step(2000000ULL, out);
    assert(out[0] == 0 && mock.init_calls == 1);

    /* Desktop Mac (no BUIC battery): cleanly reports unavailable. */
    reset_env();
    set_key_err("BUIC", 132, 0, 0);
    assert(!hv_csm_power_available());
    poll_step(2000000ULL, out);
    assert(out[0] == 0 && mock.init_calls == 1);

    /* Missing /arm-io/smc in ADT or NULL ADT: zero SMC calls and close refuses. */
    reset_env();
    mock_has_smc_node = false;
    assert(!hv_csm_power_available());
    assert(!hv_csm_power_close());
    poll_step(2000000ULL, out);
    assert(out[0] == 0 && mock.init_calls == 0);

    reset_env();
    adt = NULL;
    assert(!hv_csm_power_available());
    assert(!hv_csm_power_close());
    poll_step(2000000ULL, out);
    assert(out[0] == 0 && mock.init_calls == 0);

    /* Secondary CPU or unknown boot CPU: zero SMC calls and close refuses. */
    reset_env();
    cur_cpu = 1;
    assert(!hv_csm_power_available());
    assert(!hv_csm_power_close());
    poll_step(2000000ULL, out);
    assert(out[0] == 0 && mock.init_calls == 0);

    reset_env();
    boot_cpu_idx = -1;
    assert(!hv_csm_power_available());
    assert(!hv_csm_power_close());
    poll_step(2000000ULL, out);
    assert(out[0] == 0 && mock.init_calls == 0);

    /* hv_csm_power_close() when never opened or called twice performs zero extra SMC calls. */
    reset_env();
    assert(hv_csm_power_close());
    assert(hv_csm_power_close());
    assert(mock.init_calls == 0 && mock.shutdown_calls == 0);

    /* Secondary-CPU close must refuse without dropping an active BSP session;
     * BSP close shuts down once and keeps the positive probe cache so a subsequent
     * hv_csm_power_available() (e.g. hv_csm_set_tso(false) -> hv_csm_query_caps())
     * performs zero SMC init/shutdown calls. */
    reset_env();
    poll_step(2000000ULL, out);
    assert(mock.init_calls == 1 && mock.shutdown_calls == 0 && mock.active);
    cur_cpu = 1;
    assert(!hv_csm_power_close());
    assert(mock.init_calls == 1 && mock.shutdown_calls == 0 && mock.active);
    cur_cpu = 0;
    assert(hv_csm_power_close());
    assert(mock.init_calls == 1 && mock.shutdown_calls == 1 && !mock.active);
    assert(hv_csm_power_available());
    assert(mock.init_calls == 1 && mock.shutdown_calls == 1 && !mock.active);
    assert(hv_csm_power_close());
    assert(mock.init_calls == 1 && mock.shutdown_calls == 1 && !mock.active);

    /* SMC init failure caches unavailable without repeated retries. */
    reset_env();
    mock.fail_init = true;
    assert(!hv_csm_power_available());
    assert(!hv_csm_power_available());
    assert(mock.init_calls == 1);
}

static void test_telemetry_and_rate_limit(void)
{
    u64 out[3];
    reset_env();
    set_key("CHIS", 4, 0);
    set_key("CHSC", 1, 0);
    set_float("TVD0", 72.5f);
    set_float("F0Ac", 1450.0f);
    set_float("F1Ac", 1550.0f);
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);

    poll_step(2000000ULL, out);
    assert((out[0] & 0x3ffu) == 0x3ffu);
    assert(((out[0] >> 16) & 0xffu) == 88);
    assert(((out[0] >> 24) & 0xffu) == 0);
    assert(((out[0] >> 32) & 0xffu) == 0);
    assert(fan_policy(out) == 1);
    assert((u16)(out[1] & 0xffffu) == 725);
    assert((u16)((out[1] >> 16) & 0xffffu) == 320);
    assert((u16)((out[1] >> 32) & 0xffffu) == 1450);
    assert((u16)((out[1] >> 48) & 0xffffu) == 1550);
    assert((u16)(out[2] & 0xffffu) == 5600);
    assert((u16)((out[2] >> 16) & 0xffffu) == 6050);
    assert((u16)((out[2] >> 32) & 0xffffu) == 120);

    /* Rate limited within 1 second: zero SMC reads. */
    u32 reads_before = mock.read_calls;
    poll_step(500000ULL, out);
    assert(out[0] == 0 && out[1] == 0 && out[2] == 0);
    assert(mock.read_calls == reads_before);

    /* Missing non-critical key clears only its own bit. */
    set_key_err("BUIC", 132, 0, 0);
    poll_step(1100000ULL, out);
    assert((out[0] & 0x3ffu) == 0x3feu);

    /* Transport timeout (< 0) suppresses all further samples until close. */
    set_key_err("BUIC", -1, 0, 0);
    poll_step(2000000ULL, out);
    assert(out[0] == 0 && out[1] == 0 && out[2] == 0);
    u32 reads_after_fail = mock.read_calls;
    set_key_err("BUIC", 0, 0, 0);
    poll_step(2000000ULL, out);
    assert(out[0] == 0 && mock.read_calls == reads_after_fail);

    hv_csm_power_close();
    assert(mock.shutdown_calls == 1);
    assert(!mock.active);

#ifndef AURA_CSM_BOOST
    /* In read-only build, even hot samples must never issue any SMC write. */
    reset_env();
    set_float("TVD0", 85.0f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out);
    assert(mock.write_calls == 0);
    hv_csm_power_close();
    assert(mock.write_calls == 0);
#endif
}

#ifdef AURA_CSM_BOOST
static void test_cold_wake_boost_cooldown_and_second_episode(void)
{
    u64 out[3];
    reset_env();

    /* Poll 1: first stopped sample at 72.0 C in system mode (3/3). */
    set_float("TVD0", 72.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 1 && mock.write_calls == 0);

    /* Poll 2: second consecutive stopped sample at 74.0 C -> cold wake Ftst=1. */
    set_float("TVD0", 74.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 0);
    assert(mock.nwrites == 1);
    assert(mock.writes[0].key == fourcc("Ftst") && mock.writes[0].val == 1);
    assert(strstr(log_buf, "HV: CSM wake system poll=2 hot=740 rpm=0/0\n") != NULL);

    /* Poll 3: asymmetric 3/0 mid-transition must NOT disarm boost! */
    set_float("TVD0", 74.5f);
    set_key("F0Md", 1, 3);
    set_key("F1Md", 1, 0);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 0);
    assert(mock.nwrites == 1);
    assert(strstr(log_buf, "disarmed") == NULL);

    /* Poll 4: both fans reach automatic (0/0) with Ftst=1, rotors at 500 RPM (< 1000). */
    set_float("TVD0", 75.0f);
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_key("Ftst", 1, 1);
    set_float("F0Ac", 500.0f);
    set_float("F1Ac", 500.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 0 && mock.nwrites == 1);
    assert(strstr(log_buf, "HV: CSM wake automatic poll=4 hot=750 rpm=500/500\n") != NULL);

    /* Poll 5: first poll >= 1000 RPM -> must defer acquisition by one poll. */
    set_float("TVD0", 75.5f);
    set_float("F0Ac", 1200.0f);
    set_float("F1Ac", 1250.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 0 && mock.nwrites == 1);
    assert(strstr(log_buf, "HV: CSM fans spinning, deferring acquisition for one poll\n") != NULL);

    /* Poll 6: second consecutive poll >= 1000 RPM -> acquires manual + raw F0Mx/F1Mx. */
    set_float("TVD0", 76.0f);
    set_float("F0Ac", 1400.0f);
    set_float("F1Ac", 1450.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 0);
    assert(mock.nwrites == 5);
    assert(mock.writes[1].key == fourcc("F0Md") && mock.writes[1].val == 1);
    assert(mock.writes[2].key == fourcc("F0Tg") && mock.writes[2].val == f32_bits(5600.0f));
    assert(mock.writes[3].key == fourcc("F1Md") && mock.writes[3].val == 1);
    assert(mock.writes[4].key == fourcc("F1Tg") && mock.writes[4].val == f32_bits(6050.0f));
    assert(strstr(log_buf, "HV: CSM wake manual poll=6 hot=760 rpm=1400/1450\n") != NULL);

    /* Poll 7: manual 1/1, targets set, RPM still below 80% max -> policy stays 0. */
    set_key("F0Md", 1, 1);
    set_key("F1Md", 1, 1);
    set_float("F0Tg", 5600.0f);
    set_float("F1Tg", 6050.0f);
    set_float("F0Ac", 3200.0f);
    set_float("F1Ac", 3500.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 0);

    /* Poll 8: both fans >= 80% max (4480 / 4840) -> verified policy 2! */
    set_float("F0Ac", 4900.0f);
    set_float("F1Ac", 5300.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 2);

    /* Cooldown: <= 65.0 C for 20s starts non-blocking release without mdelay. */
    set_float("TVD0", 65.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 2);
    poll_step(20000000ULL + 1000ULL, out);
    assert(fan_policy(out) == 0);
    assert(mdelay_calls == 0);
    assert(mock.nwrites == 8);
    assert(mock.writes[5].key == fourcc("F0Md") && mock.writes[5].val == 0);
    assert(mock.writes[6].key == fourcc("F1Md") && mock.writes[6].val == 0);
    assert(mock.writes[7].key == fourcc("Ftst") && mock.writes[7].val == 0);
    assert(strstr(log_buf, "HV: CSM fan release verified") == NULL);

    /* Poll arrives at +6.002s (e.g. 2s cadence) with SMC already relocked:
     * must verify live state once rather than falsely failing unconfirmed. */
    set_key("F0Md", 1, 3);
    set_key("F1Md", 1, 3);
    set_key("Ftst", 1, 0);
    poll_step(6002000ULL, out);
    assert(mock.nwrites == 8);
    assert(fan_policy(out) == 1);
    assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 1);
    assert(strstr(log_buf, "unconfirmed") == NULL);

    /* Second episode: warm boost -> terminal close waits with mdelay until Ftst clears. */
    set_float("TVD0", 76.0f);
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 1500.0f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 12); /* F0Md=1, F0Tg, F1Md=1, F1Tg (no Ftst needed in 0/0) */
    set_key("F0Md", 1, 1);
    set_key("F1Md", 1, 1);
    set_float("F0Ac", 5100.0f);
    set_float("F1Ac", 5500.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 2);

    /* Terminal close waits up to 6s with mdelay(20) for F0Md/F1Md to become 0/0. */
    mock.pending_relock_effect = true;
    mock.relock_effect_at = now_us + 80000ULL;
    mock.relock_mode0 = 0;
    mock.relock_mode1 = 0;
    mock.relock_ftst = 0;
    hv_csm_power_close();
    assert(mdelay_calls >= 4);
    assert(mock.nwrites == 14); /* F0Md=0, F1Md=0 only; never wrote Ftst=0 */
    assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 2);
    assert(strstr(log_buf, "unconfirmed") == NULL);
    assert(strstr(log_buf, "disarmed") == NULL);
}

static void test_wake_cancel_and_close_pending_relock(void)
{
    u64 out[3];
    /* Subcase A: cancel in 3/3 below 70 C, confirmed on next live poll. */
    reset_env();
    set_float("TVD0", 73.0f);
    poll_step(2000000ULL, out);
    set_float("TVD0", 74.2f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 1);
    set_key("Ftst", 1, 1);
    set_float("TVD0", 69.5f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 2 && mock.writes[1].key == fourcc("Ftst") && mock.writes[1].val == 0);
    assert(strstr(log_buf, "HV: CSM wake cancel poll=3 hot=695 rpm=0/0\n") != NULL);
    assert(fan_policy(out) == 0 && mdelay_calls == 0);

    set_key("Ftst", 1, 0);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 1);
    assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 1);
    assert(mock.nwrites == 2);

    /* Subcase B: cancel after automatic (0/0), then delayed terminal close (7s later)
     * with SMC already relocked: must NOT repeat Ftst=0 and must confirm release. */
    reset_env();
    set_float("TVD0", 74.0f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out); /* wake system */
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_key("Ftst", 1, 1);
    set_float("F0Ac", 600.0f);
    set_float("F1Ac", 600.0f);
    poll_step(2000000ULL, out); /* wake automatic */
    set_float("TVD0", 69.0f);
    poll_step(2000000ULL, out); /* wake cancel -> Ftst=0 written, Ftst still 1 */
    assert(mock.nwrites == 2);
    assert(strstr(log_buf, "HV: CSM wake cancel poll=4 hot=690 rpm=600/600\n") != NULL);
    assert(strstr(log_buf, "HV: CSM fan release verified") == NULL);

    now_us += 7000000ULL;
    set_key("F0Md", 1, 3);
    set_key("F1Md", 1, 3);
    set_key("Ftst", 1, 0);
    hv_csm_power_close();
    assert(mock.nwrites == 2); /* zero repeated writes */
    assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 1);
    assert(strstr(log_buf, "unconfirmed") == NULL);
}

static void test_smc_takeover_never_overridden(void)
{
    u64 out[3];

    /* Subcase A: takeover during active boost (owned == 3). */
    reset_env();
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 1500.0f);
    set_float("TVD0", 76.0f);
    poll_step(2000000ULL, out); /* acquires manual */
    assert(mock.nwrites == 4);
    set_key("F0Md", 1, 3);
    set_key("F1Md", 1, 3);
    poll_step(2000000ULL, out); /* SMC reclaimed 3/3 */
    assert(fan_policy(out) == 1);
    assert(mock.nwrites == 4);
    assert(strstr(log_buf, "HV: CSM fan boost ended by SMC, both fans in system mode\n") != NULL);
    poll_step(2000000ULL, out);
    hv_csm_power_close();
    assert(mock.nwrites == 4); /* never wrote F0Md=0 or Ftst=0 after takeover */

    /* Subcase B: takeover during cold wake spinup (saw_auto + spin_deadline). */
    reset_env();
    set_float("TVD0", 74.5f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out); /* wake system */
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_key("Ftst", 1, 1);
    set_float("F0Ac", 400.0f);
    set_float("F1Ac", 400.0f);
    poll_step(2000000ULL, out); /* wake automatic */
    set_key("F0Md", 1, 3);
    set_key("F1Md", 1, 3);
    poll_step(2000000ULL, out); /* SMC reclaimed 3/3 during spinup */
    assert(fan_policy(out) == 0); /* our Ftst is still active */
    assert(mdelay_calls == 0 && mock.nwrites == 1);
    set_key("Ftst", 1, 0);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 1);
    assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 1);
    assert(mock.nwrites == 1);
    assert(strstr(log_buf, "HV: CSM fan boost ended by SMC, both fans in system mode\n") != NULL);
    hv_csm_power_close();
    assert(mock.nwrites == 1);

    /* Subcase C: takeover during warm unlock after 0/0 observed (regression fix). */
    reset_env();
    set_float("TVD0", 76.0f);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 1500.0f);
    poll_step(2000000ULL, out); /* warm unlock in 3/3 -> Ftst=1 */
    assert(mock.nwrites == 1);
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_key("Ftst", 1, 1);
    set_float("F0Ac", 800.0f); /* dips < 1000 RPM so manual not written yet */
    set_float("F1Ac", 800.0f);
    poll_step(2000000ULL, out); /* observes 0/0 + Ftst=1 -> saw_auto = true */
    assert(mock.nwrites == 1);
    set_key("F0Md", 1, 3);
    set_key("F1Md", 1, 3);
    poll_step(2000000ULL, out); /* SMC reclaims 3/3 */
    assert(fan_policy(out) == 0);
    poll_step(7000000ULL, out);
    assert(fan_policy(out) == 0);
    assert(count_substr(log_buf, "HV: CSM fan release unconfirmed\n") == 1);
    assert(mock.nwrites == 1);
    assert(strstr(log_buf, "HV: CSM fan boost ended by SMC, both fans in system mode\n") != NULL);
    hv_csm_power_close();
    assert(mock.nwrites == 1);

    /* Takeover between the last sample and close. Do not write either
     * mode or Ftst, including when a final mode read fails. */
    for (unsigned int i = 0; i < 3; i++) {
        reset_env();
        set_float("TVD0", 76.0f);
        set_float("F0Ac", 1500.0f);
        set_float("F1Ac", 1500.0f);
        poll_step(2000000ULL, out);
        set_key("F0Md", 1, 0);
        set_key("F1Md", 1, 0);
        set_key("Ftst", 1, 1);
        poll_step(2000000ULL, out);
        assert(mock.nwrites == 5);
        set_key("F0Md", 1, 3);
        set_key("F1Md", 1, 3);
        if (i == 0)
            set_key("Ftst", 1, 0);
        if (i == 2)
            set_key_err("F1Md", -1, 0, 0);
        hv_csm_power_close();
        assert(mock.nwrites == 5);
        assert(count_substr(log_buf, "HV: CSM fan release verified\n") == (i == 0));
        assert(count_substr(log_buf, "HV: CSM fan release unconfirmed\n") == (i != 0));
    }
}

static void test_live_control_guards(void)
{
    u64 out[3];
    /* The first readback can still be automatic after an acknowledged
     * manual write. A rejected rollback must survive that stale sample. */
    for (unsigned int mask = 1; mask <= 3; mask++) {
        reset_env();
        set_key("F0Md", 1, 0);
        set_key("F1Md", 1, 0);
        set_float("F0Ac", 1500.0f);
        set_float("F1Ac", 1500.0f);
        set_float("TVD0", 76.0f);
        poll_step(2000000ULL, out);
        assert(mock.nwrites == 4);
        if (mask & 1)
            set_key_err("F0Md", 0, 132, 0);
        if (mask & 2)
            set_key_err("F1Md", 0, 132, 0);
        hv_csm_power_close();
        assert(mock.nwrites == 6);
        assert(count_substr(log_buf, "HV: CSM fan release unconfirmed\n") == 1);
        assert(!strstr(log_buf, "HV: CSM fan release verified"));
    }

    const char *keys[] = {"FNum", "F0Ac", "F1Ac", "F0Md", "F1Md", "F0Mx", "F1Mx"};
    for (unsigned int i = 0; i < ARRAY_SIZE(keys); i++) {
        reset_env();
        set_float("TVD0", 76.0f);
        find_key(fourcc(keys[i]))->width = 2;
        if (i == 0)
            set_key("FNum", 2, 258);
        poll_step(2000000ULL, out);
        poll_step(2000000ULL, out);
        hv_csm_power_close();
        assert(mock.nwrites == 0);
    }
    /* Both a hot acquisition and a cold cancellation see 0/0 change to
     * system mode after reading the modes but before acting on them. */
    for (unsigned int i = 0; i < 2; i++) {
        reset_env();
        set_float("TVD0", 76.0f);
        set_float("F0Ac", 1500.0f);
        set_float("F1Ac", 1500.0f);
        poll_step(2000000ULL, out);
        set_key("F0Md", 1, 0);
        set_key("F1Md", 1, 0);
        set_key("Ftst", 1, 1);
        if (i)
            set_float("TVD0", 69.0f);
        mock.reclaim_on_tach = true;
        poll_step(2000000ULL, out);
        set_key("Ftst", 1, 0);
        hv_csm_power_close();
        assert(mock.nwrites == 1);
        assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 1);
    }
    /* Partial takeover: roll back only the fan we still control.
     * Neither the reclaimed mode nor the shared Ftst may be written. */
    for (unsigned int i = 0; i < 4; i++) {
        reset_env();
        set_float("TVD0", 76.0f);
        set_float("F0Ac", 1500.0f);
        set_float("F1Ac", 1500.0f);
        poll_step(2000000ULL, out);
        set_key("F0Md", 1, 0);
        set_key("F1Md", 1, 0);
        set_key("Ftst", 1, 1);
        poll_step(2000000ULL, out);
        assert(mock.nwrites == 5);
        set_key("F0Md", 1, (i & 1) ? 1 : 3);
        set_key("F1Md", 1, (i & 1) ? 3 : 1);
        if (i < 2)
            poll_step(2000000ULL, out);
        hv_csm_power_close();
        assert(mock.nwrites == 6 && mock.writes[5].val == 0);
        assert(mock.writes[5].key == fourcc((i & 1) ? "F0Md" : "F1Md"));
        assert(count_substr(log_buf, "HV: CSM fan release unconfirmed\n") == 1);
    }

    reset_env();
    set_float("TVD0", 76.0f);
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 5500.0f);
    poll_step(2000000ULL, out);
    set_key("F0Md", 1, 1);
    set_key("F1Md", 1, 1);
    set_float("F0Mx", 1000.0f);
    set_float("F0Tg", 1000.0f);
    set_float("F1Tg", 6050.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 0 && mock.nwrites == 6);
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    hv_csm_power_close();
}

static void test_preexisting_overrides_and_nonzero_targets(void)
{
    u64 out[3];

    /* Nonzero F0Tg in 3/3 at 0 RPM: do NOT write Ftst and do NOT disarm. */
    reset_env();
    set_float("TVD0", 74.5f);
    set_float("F0Tg", 1200.0f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 0);
    assert(strstr(log_buf, "disarmed") == NULL);

    /* Pre-existing manual mode (1/1): left untouched, boost disarms cleanly. */
    reset_env();
    set_float("TVD0", 76.0f);
    set_key("F0Md", 1, 1);
    set_key("F1Md", 1, 1);
    set_float("F0Ac", 2000.0f);
    set_float("F1Ac", 2000.0f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 0);
    assert(strstr(log_buf, "HV: CSM fan boost disarmed") != NULL);
    hv_csm_power_close();
    assert(mock.nwrites == 0);

    /* Pre-existing Ftst=1 in 3/3: left untouched, boost disarms cleanly. */
    reset_env();
    set_float("TVD0", 76.0f);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 1500.0f);
    set_key("Ftst", 1, 1);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 0);
    assert(strstr(log_buf, "HV: CSM fan boost disarmed") != NULL);
    hv_csm_power_close();
    assert(mock.nwrites == 0);

    /* Automatic mode alone does not prove that Ftst is free. */
    for (unsigned int i = 0; i < 3; i++) {
        reset_env();
        set_float("TVD0", 76.0f);
        set_float("F0Ac", 1500.0f);
        set_float("F1Ac", 1500.0f);
        set_key("F0Md", 1, 0);
        set_key("F1Md", 1, 0);
        set_key("Ftst", i == 2 ? 4 : 1, i == 0);
        if (i == 1)
            set_key_err("Ftst", 132, 0, 0);
        poll_step(2000000ULL, out);
        set_key("Ftst", 1, 0);
        poll_step(2000000ULL, out);
        hv_csm_power_close();
        assert(mock.nwrites == 0);
    }
}

static void test_edge_case_regressions(void)
{
    u64 out[3];

    /* Regression 1: read_sensor must NOT clobber mode1=0xff to 0 on positive SMC error. */
    reset_env();
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 1); /* real state is manual, but read returns SMC error 132 */
    set_key_err("F1Md", 132, 0, 0);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 1500.0f);
    set_float("TVD0", 76.0f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 0);
    assert(strstr(log_buf, "HV: CSM fan boost disarmed (modes 0/255, owned 0)\n") != NULL);

    /* Regression 2: < 1000 RPM seen below 75 C must arm 1-poll spinup deferral. */
    reset_env();
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_float("TVD0", 74.0f);
    set_float("F0Ac", 500.0f);
    set_float("F1Ac", 500.0f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 0);
    set_float("TVD0", 75.5f);
    set_float("F0Ac", 1200.0f);
    set_float("F1Ac", 1200.0f);
    poll_step(2000000ULL, out); /* first poll >= 1000 RPM -> must defer! */
    assert(mock.nwrites == 0);
    assert(strstr(log_buf, "HV: CSM fans spinning, deferring acquisition for one poll\n") != NULL);
    set_float("F0Ac", 1400.0f);
    set_float("F1Ac", 1400.0f);
    poll_step(2000000ULL, out); /* second consecutive poll >= 1000 RPM -> acquires! */
    assert(mock.nwrites == 4);

    /* Regression 3: unconfirmed release must keep policy unknown (not policy 1). */
    reset_env();
    set_float("TVD0", 74.5f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out); /* Ftst=1 */
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_key("Ftst", 1, 1);
    set_float("TVD0", 69.0f);
    poll_step(2000000ULL, out); /* wake cancel -> writes Ftst=0, Ftst stays stuck at 1 */
    assert(fan_policy(out) == 0);
    poll_step(7000000ULL, out); /* > 6s deadline, Ftst STILL 1 -> unconfirmed! */
    assert(strstr(log_buf, "HV: CSM fan release unconfirmed\n") != NULL);
    assert(fan_policy(out) == 0); /* must NOT claim policy 1! */
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 0); /* continues suppressing policy 1 for rest of session */
    hv_csm_power_close();
}

static void test_cold_wake_confirmation(void)
{
    /* J516c dual-CPU Win7: automatic at 122.977289, first fast pair at
     * 132.472505, second at 133.527463. Only the confirmation may be late. */
    static const struct {
        u32 first_us, next_us, right_rpm;
        bool acquire;
    } cases[] = {
        {9495216, 1054958, 1623, true},
        {9495216, 1054958, 999, false},   /* one fan slowed down */
        {9495216, 2000001, 1623, false},  /* stale pair after a stalled poller */
        {10000001, 1054958, 1623, false}, /* first pair already late */
    };
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        u64 out[3];
        reset_env();
        set_float("TVD0", 76.4f);
        poll_step(1055000, out);
        poll_step(1055000, out);
        assert(mock.nwrites == 1 && mock.writes[0].key == fourcc("Ftst"));
        set_key("Ftst", 1, 1);
        set_key("F0Md", 1, 0);
        set_key("F1Md", 1, 0);
        poll_step(1055000, out);
        set_float("F0Ac", 937.0f);
        set_float("F1Ac", 914.0f);
        poll_step(cases[i].first_us - 1055000, out);
        set_float("F0Ac", 1631.0f);
        set_float("F1Ac", 1583.0f);
        poll_step(1055000, out);
        if (cases[i].first_us <= 10000000) {
            assert(mock.nwrites == 1 && fan_policy(out) == 0);
            set_float("F0Ac", 1484.0f);
            set_float("F1Ac", cases[i].right_rpm);
            poll_step(cases[i].next_us, out);
        }
        if (cases[i].acquire) {
            assert(mock.nwrites == 5 && fan_policy(out) == 0);
            assert(mock.writes[2].val == f32_bits(5600.0f));
            assert(mock.writes[4].val == f32_bits(6050.0f));
            assert(strstr(log_buf, "HV: CSM wake manual") != NULL);
        } else {
            assert(mock.nwrites == 2 && mock.writes[1].key == fourcc("Ftst") &&
                   mock.writes[1].val == 0);
            assert(strstr(log_buf, "HV: CSM fan boost disarmed") != NULL);
        }
        set_key("Ftst", 1, 0);
        hv_csm_power_close();
        assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 1);
    }
}

static void test_ac_cooling_thresholds(void)
{
    u64 out[3];

    /* Unreadable CHIS (AC validity bit clear) must stay on conservative battery thresholds. */
    reset_env();
    set_key_err("CHIS", 132, 0, 0);
    set_float("TVD0", 68.5f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out);
    assert((out[0] & BIT(1)) == 0);
    assert(mock.nwrites == 0);

    /* Battery mode (CHIS=0) must NOT wake at 68.5 C stopped or boost at 69.5 C spinning. */
    reset_env();
    set_float("TVD0", 68.5f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 0);
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 1500.0f);
    set_float("TVD0", 69.5f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 0);

    /* AC present (CHIS=1): cold wake stays off at 67.5 C, starts at 68.0 C,
     * does NOT cancel at 62.0 C, and cancels below 62.0 C (61.5 C). */
    reset_env();
    set_key("CHIS", 4, 1);
    set_key("CHSC", 1, 1);
    set_float("TVD0", 67.5f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out);
    assert((out[0] & (BIT(1) | BIT(24))) == (BIT(1) | BIT(24)));
    assert(mock.nwrites == 0);
    set_float("TVD0", 68.0f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 1 && mock.writes[0].key == fourcc("Ftst") && mock.writes[0].val == 1);
    set_key("Ftst", 1, 1);
    set_float("TVD0", 62.0f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 1); /* 62.0 C must NOT cancel on AC */
    set_float("TVD0", 61.5f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 2 && mock.writes[1].key == fourcc("Ftst") && mock.writes[1].val == 0);
    assert(strstr(log_buf, "HV: CSM wake cancel poll=5 hot=615 rpm=0/0\n") != NULL);
    set_key("Ftst", 1, 0);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 1);
    assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 1);

    /* AC present spinning fans: stays off at 68.5 C, acquires at 69.0 C,
     * holds through 59.5 C for >20s, and releases after 20s at 59.0 C. */
    reset_env();
    set_key("CHIS", 4, 1);
    set_key("CHSC", 1, 1);
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 1500.0f);
    set_float("TVD0", 68.5f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 0);
    set_float("TVD0", 69.0f);
    poll_step(2000000ULL, out);
    assert(mock.nwrites == 4); /* F0Md=1, F0Tg, F1Md=1, F1Tg */
    set_key("F0Md", 1, 1);
    set_key("F1Md", 1, 1);
    set_float("F0Tg", 5600.0f);
    set_float("F1Tg", 6050.0f);
    set_float("F0Ac", 5000.0f);
    set_float("F1Ac", 5400.0f);
    set_float("TVD0", 59.5f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 2);
    poll_step(21000000ULL, out);
    assert(fan_policy(out) == 2 && mock.nwrites == 4); /* must NOT release above 59.0 C on AC */
    set_float("TVD0", 59.0f);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 2 && mock.nwrites == 4);
    poll_step(20000000ULL + 1000ULL, out);
    assert(fan_policy(out) == 0 && mock.nwrites == 6); /* F0Md=0, F1Md=0 */
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    poll_step(2000000ULL, out);
    assert(fan_policy(out) == 1);
    assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 1);
    hv_csm_power_close();
}

static void test_deadlines_and_transport_timeout(void)
{
    u64 out[3];

    /* Unlock deadline (10s) expires while stuck in 3/3 -> disarms + releases Ftst=0. */
    reset_env();
    set_float("TVD0", 74.5f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out); /* Ftst=1 */
    set_key("Ftst", 1, 1);
    poll_step(11000000ULL, out); /* > 10s */
    assert(strstr(log_buf, "HV: CSM fan boost disarmed") != NULL);
    assert(mock.nwrites == 2 && mock.writes[1].key == fourcc("Ftst") && mock.writes[1].val == 0);
    set_key("Ftst", 1, 0);
    poll_step(2000000ULL, out);
    assert(count_substr(log_buf, "HV: CSM fan release verified\n") == 1);

    /* Spin deadline (10s) expires while stuck < 1000 RPM -> disarms + releases Ftst=0. */
    reset_env();
    set_float("TVD0", 74.5f);
    poll_step(2000000ULL, out);
    poll_step(2000000ULL, out); /* Ftst=1 */
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_key("Ftst", 1, 1);
    set_float("F0Ac", 400.0f);
    set_float("F1Ac", 400.0f);
    poll_step(2000000ULL, out);  /* wake automatic -> starts 10s spin_deadline */
    poll_step(11000000ULL, out); /* > 10s -> aborts + releases Ftst=0 */
    assert(strstr(log_buf, "HV: CSM fan boost disarmed") != NULL);
    assert(mock.nwrites == 2 && mock.writes[1].key == fourcc("Ftst") && mock.writes[1].val == 0);

    /* Ramp deadline (16s) expires with fan 1 below 80% max -> missed target + release. */
    reset_env();
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 1500.0f);
    set_float("TVD0", 76.0f);
    poll_step(2000000ULL, out); /* acquires manual */
    set_key("F0Md", 1, 1);
    set_key("F1Md", 1, 1);
    set_float("F0Tg", 5600.0f);
    set_float("F1Tg", 6050.0f);
    set_float("F0Ac", 5000.0f);
    set_float("F1Ac", 3000.0f);  /* < 80% of 6050 */
    poll_step(17000000ULL, out); /* > 16s */
    assert(strstr(log_buf, "HV: CSM fan 1 missed target (actual 3000, target 6050, max 6050)\n") !=
           NULL);
    assert(strstr(log_buf, "HV: CSM fan boost disarmed") != NULL);
    assert(mock.nwrites == 6); /* 4 acquire + 2 release */

    /* Transport timeout (< 0) during boost -> zero subsequent SMC writes/reads. */
    reset_env();
    set_key("F0Md", 1, 0);
    set_key("F1Md", 1, 0);
    set_float("F0Ac", 1500.0f);
    set_float("F1Ac", 1500.0f);
    set_float("TVD0", 76.0f);
    poll_step(2000000ULL, out); /* acquires manual */
    set_key("F0Md", 1, 1);
    set_key("F1Md", 1, 1);
    set_key_err("F0Tg", -1, 0, 0);
    u32 writes_before_timeout = mock.write_calls;
    poll_step(2000000ULL, out);
    assert(out[0] == 0);
    assert(mock.write_calls == writes_before_timeout); /* NEVER retries on failed transport */
    assert(strstr(log_buf, "HV: CSM fan release unconfirmed\n") != NULL);
    u32 reads_after = mock.read_calls;
    hv_csm_power_close();
    assert(mock.write_calls == writes_before_timeout);
    assert(mock.read_calls == reads_after);
}
#endif

int main(void)
{
    test_scope_gate();
    test_telemetry_and_rate_limit();
#ifdef AURA_CSM_BOOST
    test_cold_wake_boost_cooldown_and_second_episode();
    test_wake_cancel_and_close_pending_relock();
    test_smc_takeover_never_overridden();
    test_live_control_guards();
    test_preexisting_overrides_and_nonzero_targets();
    test_edge_case_regressions();
    test_cold_wake_confirmation();
    test_ac_cooling_thresholds();
    test_deadlines_and_transport_timeout();
    printf("{\"mode\":\"boost\",\"scenarios\":11,\"result\":\"passed\"}\n");
#else
    printf("{\"mode\":\"readonly\",\"scenarios\":2,\"result\":\"passed\"}\n");
#endif
    return 0;
}
