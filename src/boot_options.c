/* SPDX-License-Identifier: GPL-2.0-only */
#include "boot_options.h"

static bool debug_enabled;
static bool console_requested;
static bool proxy_requested;
static bool trial_running;
static enum aura_ptmon_mode ptmon_mode;
static bool is_stage1;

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

static bool token_eq(const char *s, size_t len, const char *lit)
{
    size_t i = 0;

    while (i < len && lit[i] && s[i] == lit[i])
        i++;
    return i == len && !lit[i];
}

static enum aura_ptmon_mode parse_ptmon_mode(const char *line, size_t capacity)
{
    enum aura_ptmon_mode mode = AURA_PTMON_OFF;

    if (!line)
        return mode;
    size_t length = 0;
    while (length < capacity && line[length])
        length++;
    if (length == capacity)
        return mode;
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
        if (token_eq(tok, tlen, "aura-ptmon") ||
            token_eq(tok, tlen, "aura-ptmon=on") ||
            token_eq(tok, tlen, "aura-ptmon=full"))
            mode = AURA_PTMON_FULL;
        else if (token_eq(tok, tlen, "aura-ptmon=regs"))
            mode = AURA_PTMON_REGS;
        else if (token_eq(tok, tlen, "aura-ptmon=off"))
            mode = AURA_PTMON_OFF;
        pos = end;
    }
    return mode;
}

void boot_options_init(const char *line, size_t capacity)
{
    debug_enabled = boot_option_present(line, capacity, "aura-debug");
    console_requested = boot_option_present(line, capacity, "aura-console");
    proxy_requested = boot_option_present(line, capacity, "aura-proxy");
    trial_running = boot_option_present(line, capacity, "aura-trial");
    ptmon_mode = parse_ptmon_mode(line, capacity);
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

enum aura_ptmon_mode aura_ptmon_mode(void)
{
    return ptmon_mode;
}

bool aura_ptmon_enabled(void)
{
    return ptmon_mode != AURA_PTMON_OFF;
}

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
