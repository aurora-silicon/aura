/* SPDX-License-Identifier: GPL-2.0-only */
#include "boot_options.h"

#if !__STDC_HOSTED__
#include "../build/build_cfg.h"
#endif

static bool debug_enabled;
static bool console_requested;
static bool proxy_requested;
static bool trial_running;
static bool is_stage1;
#if defined(GL2_PTMON) || defined(GL2_PT_HOST)
static bool ptmon_cmdline_set;
static enum aura_ptmon_mode ptmon_cmdline_mode;
static bool ptmon_cmdline_invalid;
static bool ptmon_var_set;
static enum aura_ptmon_mode ptmon_var_mode;
#endif

static bool boot_space(char c)
{
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

bool boot_option_present(const char *line, size_t capacity, const char *option)
{
    if (!line || !option || !option[0])
        return false;
    size_t length = 0;
    while (length < capacity && line[length])
        length++;
    if (length == capacity)
        return false;
    for (size_t pos = 0; pos < length;) {
        if (boot_space(line[pos])) {
            pos++;
            continue;
        }
        size_t end = pos;
        while (end < length && !boot_space(line[end]))
            end++;
        size_t i = 0;
        while (pos + i < end && option[i] && line[pos + i] == option[i])
            i++;
        if (pos + i == end && !option[i])
            return true;
        pos = end;
    }
    return false;
}

#if defined(GL2_PTMON) || defined(GL2_PT_HOST)
static bool token_eq(const char *s, size_t len, const char *lit)
{
    size_t i = 0;

    while (i < len && lit[i] && s[i] == lit[i])
        i++;
    return i == len && !lit[i];
}

bool aura_ptmon_parse_value(const char *val, size_t len, enum aura_ptmon_mode *out)
{
    enum aura_ptmon_mode mode = AURA_PTMON_OFF;
    bool ok = false;

    if (val) {
        if (token_eq(val, len, "off")) {
            mode = AURA_PTMON_OFF;
            ok = true;
        } else if (token_eq(val, len, "regs")) {
            mode = AURA_PTMON_REGS;
            ok = true;
        } else if (token_eq(val, len, "on") || token_eq(val, len, "full")) {
            mode = AURA_PTMON_FULL;
            ok = true;
        }
    }
    if (out)
        *out = mode;
    return ok;
}

void boot_options_init_ptmon(const char *line, size_t capacity)
{
    ptmon_cmdline_set = false;
    ptmon_cmdline_mode = AURA_PTMON_OFF;
    ptmon_cmdline_invalid = false;
    ptmon_var_set = false;
    ptmon_var_mode = AURA_PTMON_OFF;

    if (!line)
        return;
    size_t length = 0;
    while (length < capacity && line[length])
        length++;
    if (length == capacity)
        return;
    for (size_t pos = 0; pos < length;) {
        if (boot_space(line[pos])) {
            pos++;
            continue;
        }
        size_t end = pos;
        while (end < length && !boot_space(line[end]))
            end++;
        size_t tlen = end - pos;
        const char *tok = line + pos;
        if (token_eq(tok, tlen, "aura-ptmon")) {
            ptmon_cmdline_set = true;
            ptmon_cmdline_mode = AURA_PTMON_FULL;
            ptmon_cmdline_invalid = false;
        } else if (tlen >= 11 && token_eq(tok, 11, "aura-ptmon=")) {
            enum aura_ptmon_mode mode = AURA_PTMON_OFF;
            bool ok = aura_ptmon_parse_value(tok + 11, tlen - 11, &mode);
            ptmon_cmdline_set = true;
            ptmon_cmdline_mode = mode;
            ptmon_cmdline_invalid = !ok;
        }
        pos = end;
    }
}

bool boot_options_set_ptmon_var(const char *val)
{
    size_t len = 0;

    if (val) {
        while (val[len])
            len++;
    }
    enum aura_ptmon_mode mode = AURA_PTMON_OFF;
    bool ok = aura_ptmon_parse_value(val, len, &mode);
    ptmon_var_set = true;
    ptmon_var_mode = mode;
    return ok;
}

bool aura_ptmon_cmdline_invalid(void)
{
    return ptmon_cmdline_invalid;
}
#endif

void boot_options_init(const char *line, size_t capacity)
{
    debug_enabled = boot_option_present(line, capacity, "aura-debug");
    console_requested = boot_option_present(line, capacity, "aura-console");
    proxy_requested = boot_option_present(line, capacity, "aura-proxy");
    trial_running = boot_option_present(line, capacity, "aura-trial");
    is_stage1 = true;
}

bool aura_debug_enabled(void)
{
    return debug_enabled;
}

/* Keep the debug UART as the OS console (stdout-path) without the rest of aura-debug */
bool aura_console_enabled(void)
{
    return console_requested;
}

void boot_options_set_console(bool console)
{
    console_requested = console;
}

void boot_options_set_stage1(bool stage1)
{
    is_stage1 = stage1;
}

bool aura_proxy_enabled(void)
{
    return is_stage1 && proxy_requested;
}

/*
 * Set by the stage that took an aura-try marker (chainload.c, boot_storage.c) in the boot
 * arguments of the next stage, which every later aura stage copies forward: the boot runs under
 * the trial watchdog.
 */
bool aura_trial_enabled(void)
{
    return trial_running;
}

void boot_options_set_trial(bool trial)
{
    trial_running = trial;
}

#if defined(GL2_PTMON) || defined(GL2_PT_HOST)
#if defined(GL2_PTMON_DEFAULT_FULL) && defined(GL2_PTMON_DEFAULT_REGS)
#error "GL2_PTMON_DEFAULT_FULL and GL2_PTMON_DEFAULT_REGS are mutually exclusive"
#endif

enum aura_ptmon_mode aura_ptmon_default_mode(void)
{
#if defined(GL2_PTMON_DEFAULT_FULL)
    return AURA_PTMON_FULL;
#elif defined(GL2_PTMON_DEFAULT_REGS)
    return AURA_PTMON_REGS;
#else
    return AURA_PTMON_OFF;
#endif
}

enum aura_ptmon_mode aura_ptmon_mode(void)
{
    if (ptmon_cmdline_set)
        return ptmon_cmdline_mode;
    if (ptmon_var_set)
        return ptmon_var_mode;
    return aura_ptmon_default_mode();
}

bool aura_ptmon_enabled(void)
{
    return aura_ptmon_mode() != AURA_PTMON_OFF;
}
#endif

bool boot_options_append(char *line, size_t capacity, const char *option)
{
    if (!line || !option || !option[0] || boot_option_present(line, capacity, option))
        return false;
    size_t length = 0, option_length = 0;
    while (length < capacity && line[length])
        length++;
    while (option[option_length])
        option_length++;
    size_t space = length ? 1 : 0;
    if (length == capacity || option_length + space >= capacity - length)
        return false;
    if (space)
        line[length++] = ' ';
    for (size_t i = 0; i <= option_length; i++)
        line[length + i] = option[i];
    return true;
}
