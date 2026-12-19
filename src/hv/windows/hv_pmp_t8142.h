/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_PMP_T8142_H
#define HV_PMP_T8142_H

#include "types.h"

/*
 * T8142 (J815) pre-guest EL2 PMP bring-up, the J804 hv_pmp_j804 design on the T8142 transport.
 *
 * iBoot leaves the PMP firmware resident in SRAM and stopped. Linux's apple_pmp starts it before
 * apple-isp; the ISP firmware's PMP_CTRL_SET and its clock and bandwidth votes need a live PMP.
 * Windows has no PMP driver, so EL2 starts it before the guest runs and services its mailbox from
 * the host tick for the whole session.
 *
 * The PMP stays EL2-owned: its ASC, mailbox, SRAM and DART are unmapped from the guest.
 */
int hv_pmp_t8142_prepare(void);
bool hv_pmp_t8142_running(void);
void hv_pmp_t8142_poll(void);
/* Mailbox service from the guest WFI exit (off the big lock, 1 ms floor, one servicer). */
void hv_pmp_t8142_idle_poll(void);
void hv_pmp_t8142_report(void);
/* The PMP SRAM as the ADT's iop-pmp-nub names it (region-base/size); false if not T8142 or absent.
 */
bool hv_pmp_t8142_sram(u64 *base, u64 *size);

/*
 * Read-only status HVC for the guest's camera driver (AppleIsp), J804 ISP TLBI HVC style:
 *   x0 = HV_WINDOWS_PMP_STATUS_CALL
 * Returns:
 *   x0 = HV_WINDOWS_PMP_STATUS_ACK
 *   x1 = flags: bit 0 PMP running (RTKit up, endpoint 0x20 started), bit 1 PMP crashed
 *   x2 = registry values the PMP took (REGISTER_IOREG count)
 *   x3 = PMP messages serviced since the guest started
 * An image without this module leaves the call unhandled; the driver treats anything but the ACK
 * as "no PMP".
 */
#define HV_WINDOWS_PMP_STATUS_CALL 0x504D505354410001ULL /* "PMPSTA" 1 */
#define HV_WINDOWS_PMP_STATUS_ACK  0x504D5053544F4B00ULL /* "PMPSTOK" */

bool hv_pmp_t8142_status_hvc(u64 regs[4]);

/*
 * Read-only start diagnostics for the same driver (asked when the PMP report reads "not running"):
 *   x0 = HV_WINDOWS_PMP_DIAG_CALL, x1 = chunk (0..5) of the last PMP syslog line
 * Returns x0 = HV_WINDOWS_PMP_STATUS_ACK,
 *   x1 = [7:0] start stage (0 = not started, 10 = running; hv_pmp_t8142.c PMP_STAGE_*),
 *        bit 8 running, bit 9 crashed, bit 10 "PMP started" logged, [15:11] dart-pmp step (b11
 * locked: inherited tables, b12 no usable DART, b13 three tables refused, b14 pool map failed),
 *        [31:16] messages during the start,
 *        [47:32] syslog lines, [63:48] unknown messages
 *   x2, x3 = 16 bytes of the last syslog line at chunk * 16 (NUL padded)
 *   chunk 0xFF instead: x2 = the PMP report status word (/arm-io/pmgr reg[41] + 0x10, 0 if
 * that reg is not the report page) as EL2 last read it at poll
 * time, x3 = [31:0] good reads, [47:32] faulting reads, [63:48] messages serviced after the start
 * loop
 */
#define HV_WINDOWS_PMP_DIAG_CALL 0x504D505354410002ULL /* "PMPSTA" 2 */

bool hv_pmp_t8142_diag_hvc(u64 regs[4]);

#endif
