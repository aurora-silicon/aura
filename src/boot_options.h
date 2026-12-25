/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef AURA_BOOT_OPTIONS_H
#define AURA_BOOT_OPTIONS_H
#include <stdbool.h>
#include <stddef.h>

bool boot_option_present(const char *line, size_t capacity, const char *option);
void boot_options_init(const char *line, size_t capacity);
bool aura_debug_enabled(void);
bool aura_console_enabled(void);
void boot_options_set_console(bool console);
void boot_options_set_stage1(bool stage1);
bool aura_proxy_enabled(void);
bool aura_trial_enabled(void);
void boot_options_set_trial(bool trial);
enum aura_ptmon_mode {
    AURA_PTMON_OFF = 0,
    AURA_PTMON_REGS = 1,
    AURA_PTMON_FULL = 2,
};

bool aura_ptmon_parse_value(const char *val, size_t len, enum aura_ptmon_mode *out);
void boot_options_init_ptmon(const char *line, size_t capacity);
bool boot_options_set_ptmon_var(const char *val);
bool aura_ptmon_cmdline_invalid(void);
enum aura_ptmon_mode aura_ptmon_default_mode(void);
enum aura_ptmon_mode aura_ptmon_mode(void);
bool aura_ptmon_enabled(void);
/* Add a whole-word option to a NUL-terminated line of capacity bytes; false if it does not fit */
bool boot_options_append(char *line, size_t capacity, const char *option);
#endif
