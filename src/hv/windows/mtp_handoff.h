/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_MTP_HANDOFF_H
#define HV_WINDOWS_MTP_HANDOFF_H

#include "types.h"

void hv_windows_mtp_init(void);
/* Expected 2 MiB MTP staging carveout physical address for the current SoC. */
u64 hv_windows_mtp_stage_pa(void);
/* Clear a stale macOS dart-mtp stream left behind when the MTP ASC is stopped and unlocked. */
void hv_windows_mtp_clear_stale_dart(void);
bool hv_windows_mtp_prepare(void);
bool hv_windows_mtp_map_guest(void);
bool hv_windows_mtp_stop(void);
void hv_windows_mtp_poll(void);
void hv_windows_mtp_report(void);
/* Whether aura itself services the MTP IOP (the guest's keyboard and trackpad). */
bool hv_windows_mtp_active(void);
/* That MTP is not idle for a sleep of the SoC (hv_s2r_mtp_dart.h, 1): the sleep must wait. */
bool hv_windows_mtp_holds_soc(void);
/* The boot core, every other one off: before the commit (false: no sleep), and on the way back
 * (false: the MTP was given up, keyboard and trackpad gone until a reboot). */
bool hv_windows_mtp_soc_save(void);
bool hv_windows_mtp_soc_woke(void);
/* AURASTBY op 8: the guest's wish for the MTP's AP power (hv_s2r_mtp.h); 0 when refused. */
u64 hv_windows_mtp_ap_power(u64 want);

#endif
