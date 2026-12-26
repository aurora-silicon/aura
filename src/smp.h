/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef __SMP_H__
#define __SMP_H__

#include "../build/build_cfg.h"

#include "smp_asm.h"
#include "types.h"
#include "utils.h"

#ifdef SMP_HEAP_STACKS
/* Allocated by smp_init() (smp_asm.h) */
extern u8 *secondary_stacks[SECONDARY_STACKS];
extern u8 *secondary_stacks_el3[MAX_EL3_CPUS];
#else
extern u8 secondary_stacks[SECONDARY_STACKS][SECONDARY_STACK_SIZE];
extern u8 secondary_stacks_el3[MAX_EL3_CPUS][SECONDARY_STACK_SIZE];
#endif

void smp_secondary_entry(void);
u8 *smp_secondary_stack(int index);
bool smp_secondary_block(u64 *base, u64 *size);
int smp_secondary_prepare(void);
void smp_secondary_prep_el3(void);

void smp_shared_init(void);
int smp_init(void);
int smp_start_secondaries(void);
int smp_prepare_guest_resets(void);
int smp_index_for_mpidr(u64 mpidr);
bool smp_cpu_valid(int cpu);
void smp_reset_stack_range(int cpu, u64 *base, u64 *size);
int smp_stop_secondaries(bool deep_sleep);

#define smp_call0(i, f)          smp_call4(i, f, 0, 0, 0, 0)
#define smp_call1(i, f, a)       smp_call4(i, f, a, 0, 0, 0)
#define smp_call2(i, f, a, b)    smp_call4(i, f, a, b, 0, 0)
#define smp_call3(i, f, a, b, c) smp_call4(i, f, a, b, c, 0)

int smp_call4(int cpu, void *func, u64 arg0, u64 arg1, u64 arg2, u64 arg3);

#define SMP_TIMEOUT -2

int smp_wait_timed(int cpu, u64 *retval, u32 timeout_ms);
/* A NULL result discards the callback value, never the completion status. */
int smp_wait(int cpu, u64 *retval);
/* Join even a timed-out or busy dispatch; never treat an ACK timeout as cancellation. */
int smp_call_sync0(int cpu, void *func);
bool smp_has_pending_calls(void);
/* The locked reset vector rewritten to reach this image, or 0 */
u64 smp_rvbar_relay(void);

bool smp_is_alive(int cpu);
uint64_t smp_get_mpidr(int cpu);
u64 smp_get_release_addr(int cpu);
u64 smp_get_kernel_release_addr(int cpu);
int smp_park_for_kernel(void);
/* Let an OS at EL2 that powers cores off come back through this image: the mailbox, in smp.c. */
bool smp_resets_return_here(void);
bool smp_resets_would_return_here(void);
const char *smp_s2r_why(void);
u64 smp_s2r_publish(void);
bool smp_s2r_published(void);
void smp_s2r_return_to_os(void) __attribute__((noreturn));
void smp_set_wfe_mode(bool new_mode);
void smp_send_ipi(int cpu);

/*
 * Take running secondaries through a sleep of the SoC without their spin-table entries noticing
 * (T8142): a core keeps its work in memory and comes back into fn(arg), on the stack given here,
 * with EL2's exceptions set up and the MMU off.  The boot core arms, starts and disarms; the core
 * itself stops, and only for a sleep: one that is off while the SoC stays up does not answer
 * smp_cycle_start().  fn does not return.
 */
bool smp_cycle_arm(int cpu, void *stack_top, void (*fn)(void *arg), void *arg);
void smp_cycle_disarm(int cpu);
void smp_cycle_stop_self(int cpu);
/* From the power manager's own word, which answers with the core's whole cluster off too. */
bool smp_cycle_pmgr_off(int cpu);
/* All of them at once. */
void smp_cycle_start(u64 cores);
/* From the reset path, before smp_secondary_entry(): returns if this core was not armed. */
void smp_cycle_wake(void);
/*
 * The boot core's own way back from a sleep of the SoC (hv_s2r_soc.c): while armed, its reset
 * goes to fn(arg) on the stack given here, through smp_cycle_wake(), and not into aura's boot.
 * Both are read with the MMU off; arm() cleans them to memory.
 */
bool smp_cycle_arm_boot(void *stack_top, void (*fn)(void *arg), void *arg);
void smp_cycle_disarm_boot(void);
bool smp_cycle_boot_armed(void);

static inline int smp_id(void)
{
    if (in_el3())
        return mrs(TPIDR_EL3);
    else if (in_el2())
        return mrs(TPIDR_EL2);
    else
        return mrs(TPIDR_EL1);
}

extern int boot_cpu_idx;
#endif
