# SPDX-License-Identifier: GPL-2.0-only
"""Check ownership of FAT buffers after copying into the chainload image."""

from pathlib import Path
import subprocess
import pytest


def test_chainload_releases_loaded_image(tmp_path):
    source = (Path(__file__).resolve().parents[2] / "src/chainload.c").read_text()
    start = source.index("int chainload_load(")
    end = source.index("#else", start)
    source = source[source.index("#ifndef ESP_STAGE2\n/* rust_load_image():"):end]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
static struct { void *entry; } next_stage;
static char image[16];
static int load_error, copy_error, freed, copied, loads, windows, recoveries, inits, trial_copy_error;
static int shutdowns, log_handoffs;
static bool shutdown_ok, request, host, stage1_chained, recovery, recovery_host, marker, in_trial,
    trial_room = true, boosted;
static void cpufreq_payload_boost(bool enable) { boosted = enable; }
static int trials_started, trial_loads;
#define CMDLINE_LENGTH_RV3 1024
static struct { struct { char cmdline[CMDLINE_LENGTH_RV3]; } rv3; } cur_boot_args;
static char trial_path[128];
static bool aura_trial_enabled(void) { return in_trial; }
static void boot_options_set_trial(bool trial) { in_trial = trial; }
/* The real one marks the boot arguments and adds a variable; here it only counts. */
static bool chainload_start_trial(char **vars, size_t *var_cnt, size_t var_capacity)
{
    if (!trial_room)
        return false;
    trials_started++;
    in_trial = true;
    return true;
}
/* An NVMe command that timed out fails the queue: every later command of the session fails. */
static bool io_failed, fail_first_io;
static int failed_loads; /* a failed load hands back no image to free */
static bool nvme_io_failed(void) { return io_failed; }
static bool nvme_init(void) { inits++; io_failed = false; return true; }
static char sart_var[] = "nvme.sart=0";
static char *nvme_sart_var(void) { return sart_var; }
static bool nvme_shutdown(void) { shutdowns++; return shutdown_ok; }
static int rust_load_image(const char *spec, void **data, size_t *size, bool *proxy_request,
                           char *trial, size_t trial_capacity)
{
    assert(boosted);
    loads++;
    if (fail_first_io && loads == 1) {
        /* the marker was taken (or not) when its write timed out; nothing more can be read */
        if (trial && !trial[0])
            marker = false;
        io_failed = true;
        failed_loads++;
        return -1;
    }
    if (io_failed) {
        failed_loads++;
        return -1;
    }
    /* The ESP is read for the request only on the first load. */
    assert(loads == 1 || !proxy_request);
    if (proxy_request)
        *proxy_request = request;
    /* A spent marker never comes back: only the first load may take it. */
    if (trial && !trial[0] && marker) {
        assert(trial_capacity > 4);
        strcpy(trial, "try");
        marker = false;
    }
    if (trial && trial[0])
        trial_loads++;
    *data = image;
    *size = sizeof(image);
    return load_error;
}
/* The images here are good ones: test_stage1_spare.py has the others. */
static bool chainload_is_whole(const void *data, size_t size) { return true; }
static int chainload_image(void *data, size_t size, char **vars, size_t count)
{
    assert(boosted);
    assert(data == image && size == sizeof(image) && freed == loads - 1 - failed_loads);
    assert(count == 1 && vars[0] == sart_var);
    copied++;
    int error = copy_error;
    if (in_trial && trial_copy_error)
        error = trial_copy_error;
    next_stage.entry = error ? NULL : (void *)1;
    return error;
}
static void rust_free_image(void *data, size_t size)
{
    assert(data == image && size == sizeof(image) && freed < loads - failed_loads);
    freed++;
}
/* Model the real stage1_log_handoff(): consumes a free var slot whenever one is available. */
static char log_var[] = "chosen.aurora,stage1-log=0x1000";
static void stage1_log_handoff(char **vars, size_t *var_cnt, size_t var_capacity)
{
    if (*var_cnt >= var_capacity)
        return;
    vars[(*var_cnt)++] = log_var;
    log_handoffs++;
}
/* display.c: only a display handed on live adds a variable; none here. */
static char *display_afk_var(void) { return NULL; }
/* display.c: the T8152 display hand-off before a chainload; not this chip. */
#ifndef T8152
#define T8152 0x8152
#endif
typedef enum { DCP_HANDOFF = 3 } dcp_shutdown_mode;
static int display_shutdown(dcp_shutdown_mode mode) { (void)mode; return 0; }
static int chip_id;
/* secboot.c: no image trailer, nothing enforced */
static int secboot_check_chainload(void *data, size_t *size, char **vars, size_t *var_cnt,
                                   size_t var_capacity)
{
    assert(boosted);
    return 0;
}
/* A recovery window opens before NVMe is touched; a host that takes it supplies the next stage. */
static bool stage1_recovery_window(void)
{
    assert(!boosted);
    if (!recovery)
        return false;
    assert(!inits);
    recoveries++;
    if (recovery_host)
        next_stage.entry = (void *)3;
    return recovery_host;
}
static bool stage1_proxy_request_window(void)
{
    assert(!boosted);
    windows++;
    if (host)
        next_stage.entry = (void *)2;
    return host;
}
''' + source + r'''
int main(void)
{
    for (int failure = 0; failure < 4; failure++) {
        char *vars[1];
        size_t count = 0;
        freed = copied = loads = windows = log_handoffs = 0;
        load_error = failure == 1 ? -1 : 0;
        copy_error = failure == 2 ? -1 : 0;
        shutdown_ok = failure != 3;
        assert(chainload_load("test", vars, &count, 1) == (failure ? -1 : 0));
        assert(!boosted);
        assert(freed == (failure != 1));
        assert(copied == (failure != 1));
        assert(log_handoffs == 0);
        assert(!!next_stage.entry == !failure);
    }
    /* aura-proxy on the ESP, no host: one window, the Stage 2 is read again and booted. */
    request = true;
    host = false;
    shutdown_ok = true;
    load_error = copy_error = 0;
    freed = copied = loads = windows = log_handoffs = 0;
    next_stage.entry = NULL;
    char *vars[1];
    size_t count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(!boosted);
    assert(windows == 1 && loads == 2 && freed == 2 && copied == 1 && log_handoffs == 0 &&
           next_stage.entry == (void *)1);
    /* A host takes the window: nothing is chainloaded and its next stage stands. */
    host = true;
    freed = copied = loads = windows = 0;
    next_stage.entry = NULL;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(!boosted);
    assert(windows == 1 && loads == 1 && freed == 1 && copied == 0 && next_stage.entry == (void *)2);
    /* After a failed boot, no host: the recovery window ends and the Stage 2 boots as normal. */
    request = host = false;
    recovery = true;
    recovery_host = false;
    freed = copied = loads = windows = recoveries = inits = 0;
    next_stage.entry = NULL;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(!boosted);
    assert(recoveries == 1 && inits == 1 && loads == 1 && copied == 1 && next_stage.entry == (void *)1);
    /* A host takes the recovery window: NVMe is never started and the host's next stage stands. */
    recovery_host = true;
    freed = copied = loads = windows = recoveries = inits = 0;
    next_stage.entry = NULL;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(!boosted);
    assert(recoveries == 1 && inits == 0 && loads == 0 && copied == 0 && next_stage.entry == (void *)3);
    recovery = recovery_host = false;

    /* aura-try: the trial image is booted once, marked as a trial */
    request = host = false;
    marker = true;
    freed = copied = loads = windows = trials_started = trial_loads = 0;
    next_stage.entry = NULL;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(trials_started == 1 && in_trial && trial_loads == 1 && loads == 1 && copied == 1);
    /* A stage that already runs in a trial never takes another */
    marker = true;
    freed = copied = loads = trials_started = trial_loads = 0;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(!trials_started && !trial_loads && marker);
    in_trial = false;
    /* With aura-proxy and no host the trial image is read again after the window */
    request = true;
    marker = true;
    freed = copied = loads = windows = trials_started = trial_loads = 0;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(windows == 1 && loads == 2 && trial_loads == 2 && trials_started == 1 && in_trial);
    in_trial = false;
    request = false;
    /* A trial image that cannot be placed falls back to the configured one in the same boot */
    marker = true;
    trial_copy_error = -1;
    freed = copied = loads = trials_started = trial_loads = 0;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(trials_started == 1 && !in_trial && loads == 2 && copied == 2 && freed == 2);
    assert(next_stage.entry == (void *)1);
    trial_copy_error = 0;
    /* No room to mark the trial: the configured image boots instead */
    marker = true;
    trial_room = false;
    freed = copied = loads = trials_started = trial_loads = 0;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(!trials_started && !in_trial && loads == 2 && copied == 1 && freed == 2);
    trial_room = true;
    /*
     * Spending the marker timed out (11-08/11-09 M2): NVMe restarts once and the configured image
     * boots in the same boot, with no trial taken and no second try at the marker.
     */
    marker = true;
    fail_first_io = true;
    shutdown_ok = true;
    freed = copied = loads = trials_started = trial_loads = inits = failed_loads = 0;
    next_stage.entry = NULL;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == 0);
    assert(inits == 2 && loads == 2 && !trials_started && !trial_loads && !in_trial);
    assert(copied == 1 && freed == 1 && next_stage.entry == (void *)1);
    /* NVMe cannot be stopped (post-M4 queue with DMA): no retry, the boot fails as before */
    marker = true;
    shutdown_ok = false;
    freed = copied = loads = trials_started = inits = failed_loads = 0;
    next_stage.entry = NULL;
    count = 0;
    assert(chainload_load("test", vars, &count, 1) == -1);
    assert(!boosted);
    assert(inits == 1 && loads == 1 && !copied && !next_stage.entry);
    fail_first_io = io_failed = false;
    return 0;
}
'''
    binary = tmp_path / "chainload-lifetime"
    subprocess.run(
        ["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
         "-x", "c", "-", "-o", str(binary)],
        input=harness, text=True, check=True,
    )
    subprocess.run([str(binary)], check=True)


@pytest.mark.parametrize("mode", ["stage1", "stage1_debugusb", "sptm_virt", "sptm_virt_debugusb", "esp_stage2"])
def test_chainload_nvme_sart_slot_priority(tmp_path, mode):
    """nvme.sart= takes its reserved slot before optional Stage 1 vars (host-window, stage1-log)."""
    source = (Path(__file__).resolve().parents[2] / "src/chainload.c").read_text()
    start = source.index("int chainload_load(")
    source = source[start:source.index("#else", start)]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define MAX_CHOSEN_VARS 16
#define VAR_CAPACITY (MAX_CHOSEN_VARS + 2)
#define CMDLINE_LENGTH_RV1 256
#define CMDLINE_LENGTH_RV2 608
#define CMDLINE_LENGTH_RV3 1024

static struct { void *entry; } next_stage;
static struct { int revision; struct { char cmdline[CMDLINE_LENGTH_RV3]; } rv3; } cur_boot_args = {
    .revision = 3,
};
static char image[16];
static char trial_path[128];
static char sart_var[] = "nvme.sart=0";
static char log_var[] = "chosen.aurora,stage1-log=0x1000";
static char chosen_filler[] = "chosen.test,filler=1";
static char config_lost_var[] = "m1n1.config-lost=1";

static int loads, failed_loads, freed, copied, inits, shutdowns, windows, log_handoffs;
static bool request, stage1_chained, io_failed, fail_first_io;
static bool sart_live, sart_fallback_on_reinit, window_offered;
static char *seen_vars[VAR_CAPACITY];
static size_t seen_cnt;

/* Only builds without STAGE1 raise the CPU for a load: every return must leave it lowered. */
static bool boosted;
#ifndef STAGE1
static int boosts;
static void cpufreq_payload_boost(bool enable)
{
    assert(enable != boosted);
    boosted = enable;
    boosts += enable;
}
#define BOOSTED true
#else
#define BOOSTED false
#endif

static bool aura_trial_enabled(void) { return false; }
static void boot_options_set_trial(bool trial) { (void)trial; }
static bool chainload_start_trial(char **vars, size_t *var_cnt, size_t var_capacity) { return false; }
static bool nvme_io_failed(void) { return io_failed; }
static bool nvme_init(void)
{
    inits++;
    io_failed = false;
    if (sart_fallback_on_reinit && inits > 1)
        sart_live = false;
    return true;
}
static char *nvme_sart_var(void) { return sart_live ? NULL : sart_var; }
/* The restart after a failed I/O keeps the CPU raised for the second load; every exit lowers it. */
static bool nvme_shutdown(void)
{
    assert(!boosted || io_failed);
    shutdowns++;
    return true;
}
static int rust_load_image(const char *spec, void **data, size_t *size, bool *proxy_request,
                           char *trial, size_t trial_capacity)
{
    assert(boosted == BOOSTED);
    loads++;
    if (fail_first_io && loads == 1) {
        io_failed = true;
        failed_loads++;
        return -1;
    }
    if (proxy_request)
        *proxy_request = request;
    *data = image;
    *size = sizeof(image);
    return 0;
}
static int chainload_image(void *data, size_t size, char **vars, size_t count)
{
    assert(boosted == BOOSTED);
    assert(data == image && size == sizeof(image) && freed == loads - 1 - failed_loads);
    assert(count <= VAR_CAPACITY);
    seen_cnt = count;
    for (size_t i = 0; i < count; i++)
        seen_vars[i] = vars[i];
    copied++;
    next_stage.entry = (void *)1;
    return 0;
}
static void rust_free_image(void *data, size_t size)
{
    assert(data == image && size == sizeof(image) && freed < loads - failed_loads);
    freed++;
}
#ifndef ESP_STAGE2
static void stage1_log_handoff(char **vars, size_t *var_cnt, size_t var_capacity)
{
    if (*var_cnt >= var_capacity)
        return;
    vars[(*var_cnt)++] = log_var;
    log_handoffs++;
}
#ifdef DEBUGUSB_PROXY
static bool stage1_window_offered(void) { return window_offered; }
static bool aura_console_enabled(void) { return false; }
static bool dockchannel_uart_host_seen(void) { return false; }
static bool boot_options_append(char *line, size_t cap, const char *opt) { return true; }
static void boot_options_set_console(bool on) { (void)on; }
#endif
static bool stage1_recovery_window(void) { return false; }
static bool stage1_proxy_request_window(void)
{
    assert(!boosted);
    windows++;
    return false;
}
#endif
static char *display_afk_var(void) { return NULL; }
#ifndef T8152
#define T8152 0x8152
#endif
typedef enum { DCP_HANDOFF = 3 } dcp_shutdown_mode;
static int display_shutdown(dcp_shutdown_mode mode) { (void)mode; return 0; }
static int chip_id;
static int secboot_check_chainload(void *data, size_t *size, char **vars, size_t *var_cnt,
                                   size_t var_capacity)
{
    return 0;
}
''' + source + r'''
static void reset_state(void)
{
    loads = failed_loads = freed = copied = inits = shutdowns = windows = log_handoffs = 0;
    request = stage1_chained = io_failed = fail_first_io = false;
    sart_live = sart_fallback_on_reinit = window_offered = false;
    seen_cnt = 0;
    next_stage.entry = NULL;
    boosted = false;
#ifndef STAGE1
    boosts = 0;
#endif
}

static size_t fill_chosen(char **vars, size_t n_chosen, bool with_config_lost)
{
    size_t count = 0;
    for (size_t i = 0; i < n_chosen; i++)
        vars[count++] = chosen_filler;
    if (with_config_lost)
        vars[count++] = config_lost_var;
    return count;
}

int main(void)
{
    char *vars[VAR_CAPACITY];
    size_t count;

    /*
     * 1. Full 17-of-18 config (16 chosen. + 1 CONFIG_LOST_VAR) with power-off NVMe handoff:
     *    nvme.sart= takes slot 18 and chainload_load() succeeds; optional Stage 1 vars
     *    (host-window, stage1-log) are gracefully omitted.
     */
    reset_state();
    window_offered = true;
    count = fill_chosen(vars, MAX_CHOSEN_VARS, true);
    assert(count == 17);
    assert(chainload_load("test", vars, &count, VAR_CAPACITY) == 0);
    assert(!boosted);
    assert(count == 18 && seen_cnt == 18);
    assert(seen_vars[16] == config_lost_var && seen_vars[17] == sart_var);
    assert(log_handoffs == 0 && copied == 1 && freed == 1 && next_stage.entry == (void *)1);

    /*
     * 2. Live handoff (nvme_sart_var() == NULL) on the same 17-of-18 config:
     *    nvme.sart= is omitted; on Stage 1 the 18th slot goes to stage1-log.
     */
    reset_state();
    sart_live = true;
    count = fill_chosen(vars, MAX_CHOSEN_VARS, true);
    assert(chainload_load("test", vars, &count, VAR_CAPACITY) == 0);
    assert(!boosted);
#ifdef ESP_STAGE2
    assert(count == 17 && seen_cnt == 17 && log_handoffs == 0);
#else
    assert(count == 18 && seen_cnt == 18 && seen_vars[17] == log_var && log_handoffs == 1);
#endif
    assert(copied == 1 && freed == 1 && next_stage.entry == (void *)1);

    /*
     * 3. Room for both (16-of-18 config): nvme.sart= gets slot 17; on Stage 1, stage1-log
     *    gets slot 18 (or host-window gets slot 18 when DEBUGUSB_PROXY window was offered).
     */
    reset_state();
    count = fill_chosen(vars, MAX_CHOSEN_VARS, false);
    assert(chainload_load("test", vars, &count, VAR_CAPACITY) == 0);
    assert(!boosted);
#ifdef ESP_STAGE2
    assert(count == 17 && seen_cnt == 17 && seen_vars[16] == sart_var && log_handoffs == 0);
#else
    assert(count == 18 && seen_cnt == 18);
    assert(seen_vars[16] == sart_var && seen_vars[17] == log_var && log_handoffs == 1);
#endif

#if defined(DEBUGUSB_PROXY) && !defined(ESP_STAGE2)
    reset_state();
    window_offered = true;
    count = fill_chosen(vars, MAX_CHOSEN_VARS, false);
    assert(chainload_load("test", vars, &count, VAR_CAPACITY) == 0);
    assert(!boosted);
    assert(count == 18 && seen_cnt == 18);
    assert(seen_vars[16] == sart_var && !strcmp(seen_vars[17], "aura.host-window=done"));
    assert(log_handoffs == 0);
#endif

#ifndef ESP_STAGE2
    /*
     * 4. Proxy re-init fallback on 17-of-18 config: initially live (no nvme.sart=), after
     *    aura-proxy window re-init falls back to from-off (nvme.sart= non-NULL).
     *    nvme.sart= still gets slot 18 and chainload_load() succeeds.
     */
    reset_state();
    sart_live = true;
    sart_fallback_on_reinit = true;
    request = true;
    window_offered = true;
    count = fill_chosen(vars, MAX_CHOSEN_VARS, true);
    assert(chainload_load("test", vars, &count, VAR_CAPACITY) == 0);
    assert(!boosted);
    assert(inits == 2 && windows == 1 && loads == 2 && freed == 2 && copied == 1);
    assert(count == 18 && seen_cnt == 18 && seen_vars[17] == sart_var && log_handoffs == 0);
#endif

    /*
     * 5. I/O timeout retry fallback on 17-of-18 config: initially live, after retry re-init
     *    falls back to from-off (nvme.sart= non-NULL).
     */
    reset_state();
    sart_live = true;
    sart_fallback_on_reinit = true;
    fail_first_io = true;
    count = fill_chosen(vars, MAX_CHOSEN_VARS, true);
    assert(chainload_load("test", vars, &count, VAR_CAPACITY) == 0);
    assert(!boosted);
    assert(inits == 2 && loads == 2 && failed_loads == 1 && freed == 1 && copied == 1);
    assert(count == 18 && seen_cnt == 18 && seen_vars[17] == sart_var && log_handoffs == 0);

    /*
     * 6. Already completely full (18-of-18 without nvme.sart=): fails cleanly, frees image,
     *    shuts down NVMe, skips stage1_log_handoff, clears next_stage.entry.
     */
    reset_state();
    next_stage.entry = (void *)0xdead;
    count = fill_chosen(vars, MAX_CHOSEN_VARS, true);
    vars[count++] = chosen_filler;
    assert(count == VAR_CAPACITY);
    assert(chainload_load("test", vars, &count, VAR_CAPACITY) == -1);
    assert(loads == 1 && freed == 1 && copied == 0 && shutdowns == 1 && log_handoffs == 0);
    assert(next_stage.entry == NULL);
    /* This exit is inside the raised window: raised once for the load, and put back. */
    assert(!boosted);
#ifndef STAGE1
    assert(boosts == 1);
#endif

    /*
     * 7. Already completely full (18-of-18) with nvme.sart= already present: deduplicated.
     */
    reset_state();
    count = fill_chosen(vars, MAX_CHOSEN_VARS, true);
    vars[count++] = sart_var;
    assert(count == VAR_CAPACITY);
    assert(chainload_load("test", vars, &count, VAR_CAPACITY) == 0);
    assert(!boosted);
    assert(count == VAR_CAPACITY && seen_cnt == VAR_CAPACITY && seen_vars[17] == sart_var);
    assert(copied == 1 && freed == 1 && log_handoffs == 0);

    (void)log_var;
    return 0;
}
'''
    binary = tmp_path / f"chainload-sart-priority-{mode}"
    cmd = ["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter"]
    if mode.startswith("stage1"):
        cmd.append("-DSTAGE1")
    if mode.endswith("debugusb"):
        cmd.append("-DDEBUGUSB_PROXY")
    elif mode == "esp_stage2":
        cmd.append("-DESP_STAGE2")
    cmd += ["-x", "c", "-", "-o", str(binary)]
    subprocess.run(cmd, input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)
