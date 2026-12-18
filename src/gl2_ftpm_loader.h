/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_LOADER_H__
#define __GL2_FTPM_LOADER_H__

#include "../build/build_cfg.h"
#include "types.h"

int gl2_ftpm_install(void *fdt, int fdt_bufsize, const void *kernel);

#ifdef GL2_PTMON
bool gl2_ptmon_is_enabled(void);
u64 gl2_ptmon_carveout_pa(void);
void gl2_ptmon_note_usb_retained(bool usb_stopped);
void gl2_ptmon_mark_handoff(void);
bool gl2_ptmon_is_handoff_done(void);
void gl2_ptmon_enter_boot_reset(void);
bool gl2_ptmon_should_park_current_exc(bool guard_off);
void gl2_ptmon_reset_wait_and_enter(int cpu_id, bool is_wake) __attribute__((noreturn));
void gl2_ptmon_secondary_exc_park(u64 esr, u64 elr, u64 far, u64 spsr,
				  u64 sp_val, u32 kind) __attribute__((noreturn));
void gl2_ptmon_reset_fail_and_park(u32 check_failed, u64 stage, u64 detail)
	__attribute__((noreturn));
#else
static inline bool gl2_ptmon_is_enabled(void)
{
	return false;
}

static inline u64 gl2_ptmon_carveout_pa(void)
{
	return 0;
}

static inline void gl2_ptmon_note_usb_retained(bool usb_stopped)
{
	(void)usb_stopped;
}

static inline void gl2_ptmon_mark_handoff(void)
{
}

static inline bool gl2_ptmon_is_handoff_done(void)
{
	return false;
}

static inline void gl2_ptmon_enter_boot_reset(void)
{
}

static inline bool gl2_ptmon_should_park_current_exc(bool guard_off)
{
	(void)guard_off;
	return false;
}
#endif

#endif /* __GL2_FTPM_LOADER_H__ */
