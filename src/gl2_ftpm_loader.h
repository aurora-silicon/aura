/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_LOADER_H__
#define __GL2_FTPM_LOADER_H__

#include "../build/build_cfg.h"
#include "types.h"

int gl2_ftpm_install(void *fdt, int fdt_bufsize, const void *kernel);

#ifdef GL2_PTMON
bool gl2_ptmon_is_enabled(void);
u64 gl2_ptmon_carveout_pa(void);
void gl2_ptmon_reset_wait_and_enter(int cpu_id, bool is_wake) __attribute__((noreturn));
#else
static inline bool gl2_ptmon_is_enabled(void)
{
	return false;
}

static inline u64 gl2_ptmon_carveout_pa(void)
{
	return 0;
}
#endif

#endif /* __GL2_FTPM_LOADER_H__ */
