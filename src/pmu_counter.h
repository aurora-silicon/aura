/* SPDX-License-Identifier: MIT */

#ifndef PMU_COUNTER_H
#define PMU_COUNTER_H

#include "types.h"

int pmu_clear_panic_counter(void);
int pmu_read_boot_record(u8 *counts, u8 *error_stage);
/* Set the PMU's clean-shutdown stage, and set (off) or clear the power-off flag, before SMC MBSE =
 * off1 or a restart. */
int pmu_prepare_shutdown(bool off);
/*
 * The last step a Windows session's exit reached, kept in two PMU note bytes that survive a reset
 * and a held power button. Taking it reads and clears it, so a boot that ends before the next
 * session cannot report this one again; -1 without such a note.
 */
#define PMU_WIN_RUNNING     0x40 /* the guest runs: no SYSTEM_OFF/RESET has reached aura */
#define PMU_WIN_OFF_CALL    0x41 /* SYSTEM_OFF reached aura, the guest CPUs are being collected */
#define PMU_WIN_RESET_CALL  0x43 /* SYSTEM_RESET reached aura, the same */
#define PMU_WIN_RESET       0x42 /* the restart began, the backstop watchdog was tried */
#define PMU_WIN_NVME_CLOSED 0x44 /* NVMe closed */
#define PMU_WIN_NVME_OPEN   0x45 /* NVMe close not confirmed */
#define PMU_WIN_PHRA        0x46 /* about to ask the SMC for the restart (MBSE = phra) */
#define PMU_WIN_WDT         0x47 /* the SMC did not restart the Mac: watchdog reset */
#define PMU_WIN_OFF         0x48 /* the power-off began: NVMe close, then the SMC */
#define PMU_WIN_OFF_NVME    0x49 /* no power-off: NVMe close not confirmed */
#define PMU_WIN_OFF_NO_SMC  0x4a /* no power-off: SMC unavailable */
#define PMU_WIN_OFF1        0x4b /* about to ask the SMC for the power-off: its normal end */
#define PMU_WIN_OFF_FAILED  0x4c /* still running after that: restart */
int pmu_set_win_note(u8 step);
int pmu_take_win_note(u8 *step);
/* Probe and cache the primary SPMI PMU RTC descriptor + handle before SMP guest entry. */
int pmu_rtc_init(void);
/* Read / update UTC epoch seconds backed by the primary SPMI PMU RTC counter + offset. */
int pmu_read_rtc_epoch(u64 *out_epoch);
int pmu_write_rtc_epoch(u64 target_epoch);

#endif
