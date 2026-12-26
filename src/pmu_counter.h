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
 * The last step a Windows session's start or exit reached, kept in two PMU note bytes that survive
 * a reset and a held power button. Taking it reads and clears it, so a boot that ends before the
 * next session cannot report this one again; -1 without such a note.
 */
#define PMU_WIN_START_STORAGE 0x01 /* set-up: the storage controller's hand-over to Mu */
#define PMU_WIN_START_BUSES   0x02 /* set-up: PCIe, display and USB released for the guest */
#define PMU_WIN_START_CPUS    0x03 /* set-up: the other CPUs, Stage 2, the interrupt controller */
#define PMU_WIN_START_MMIO    0x04 /* set-up: the MMIO map and its hooks */
#define PMU_WIN_START_TOUCHID 0x05 /* set-up: Touch ID */
#define PMU_WIN_START_AUDIO   0x07 /* set-up: audio */
#define PMU_WIN_START_LAYOUT  0x08 /* set-up: guest RAM's place, the device tree, Mu's image */
#define PMU_WIN_START_RAM     0x09 /* set-up: guest RAM mapped, then the guest starts */
#define PMU_WIN_RUNNING       0x40 /* the guest runs: no SYSTEM_OFF/RESET has reached aura */
#define PMU_WIN_OFF_CALL      0x41 /* SYSTEM_OFF reached aura, the guest CPUs are being collected */
#define PMU_WIN_RESET_CALL    0x43 /* SYSTEM_RESET reached aura, the same */
#define PMU_WIN_RESET         0x42 /* the restart began, the backstop watchdog was tried */
#define PMU_WIN_NVME_CLOSED   0x44 /* NVMe closed */
#define PMU_WIN_NVME_OPEN     0x45 /* NVMe close not confirmed */
#define PMU_WIN_PHRA          0x46 /* about to ask the SMC for the restart (MBSE = phra) */
#define PMU_WIN_WDT           0x47 /* the SMC did not restart the Mac: watchdog reset */
#define PMU_WIN_OFF           0x48 /* the power-off began: NVMe close, then the SMC */
#define PMU_WIN_OFF_NVME      0x49 /* no power-off: NVMe close not confirmed */
#define PMU_WIN_OFF_NO_SMC    0x4a /* no power-off: SMC unavailable */
#define PMU_WIN_OFF1          0x4b /* about to ask the SMC for the power-off: its normal end */
#define PMU_WIN_OFF_FAILED    0x4c /* still running after that: restart */
#define PMU_WIN_GUEST_FAULT   0x4d /* a guest trap or SError nobody handled ended the session */
#define PMU_WIN_OWN_FAULT     0x4e /* a fault or panic in aura itself ended it */
/* Added to every later step of this boot, by a trial session only (hv/windows/hv_trial.h). */
#define PMU_WIN_FLAG_TRIAL     0x10 /* a trial session, its watchdog armed and read back */
#define PMU_WIN_FLAG_TRIAL_OFF 0x20 /* SYSTEM_OFF in a trial: a restart follows instead */
#define PMU_WIN_FLAG_DEADLINE  0x80 /* the trial's deadline ended the session, not the guest */
void pmu_win_note_flags(u8 flags);
int pmu_set_win_note(u8 step);
int pmu_take_win_note(u8 *step);
/*
 * Detail of the note in the 18 bytes after it (hv/windows/hv_exit_record.h names its fields). They
 * are scratch of Linux's sleep notes too, and nothing here clears them: only the note's own tag
 * says that they belong to a Windows session. `first`..`first + len` must lie inside the 18 bytes.
 */
#define PMU_NOTE_DETAIL_LEN 18
/* The PMU registers of the note and of its detail, for a sleep that has the bus for itself. */
#define PMU_WIN_NOTE   0x8308
#define PMU_WIN_DETAIL (PMU_WIN_NOTE + 2)
int pmu_set_win_detail(u8 first, const u8 *detail, u8 len);
/* Probe and cache the primary SPMI PMU RTC descriptor + handle before SMP guest entry. */
int pmu_rtc_init(void);
/* Read / update UTC epoch seconds backed by the primary SPMI PMU RTC counter + offset. */
int pmu_read_rtc_epoch(u64 *out_epoch);
int pmu_write_rtc_epoch(u64 target_epoch);

#endif
