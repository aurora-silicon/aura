/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef WINDOWS_N1_H
#define WINDOWS_N1_H
#include "types.h"
#define HV_WINDOWS_N1_DESCRIPTOR_SIZE 128
#define HV_WINDOWS_N1_READ_CALL       0x4e3152443332ULL /* "N1RD32" */
#define HV_WINDOWS_N1_READ_ACK        0x4e3141434b31ULL /* "N1ACK1" */
#define HV_WINDOWS_N1_READ_VERSION    1
enum hv_windows_n1_read_status {
    HV_WINDOWS_N1_READ_OK = 0,
    HV_WINDOWS_N1_READ_UNAVAILABLE = -1,
    HV_WINDOWS_N1_READ_INVALID = -2,
    HV_WINDOWS_N1_READ_FAULT = -3,
};
/* Explicit pre-guest operation. -1 rejected/held; -2 cannot prove drain.
 * On failure the descriptor is cleared. No automatic call from hv_init. */
int hv_windows_n1_prepare(void *descriptor, size_t size);
int hv_windows_n1_acquire(void *descriptor, size_t size);
/* HVC #0: x0=CALL, x1=physical address, x2=version, x3=0.
 * Return x0=ACK, x1=status, x2=u32 value (zero on failure), x3=version.
 * Caller holds the HV lock. Unknown magic leaves all registers unchanged. */
bool hv_windows_n1_census_hvc(u64 regs[4]);
/* Capability probe through the census call: x1=CAPS_ADDRESS returns OK with
 * x2=capability bits. Images without relink answer INVALID, so a guest can
 * probe safely before issuing the relink call. */
#define HV_WINDOWS_N1_CAPS_ADDRESS    0x4e3143415053ULL /* "N1CAPS" */
#define HV_WINDOWS_N1_CAP_RELINK      1u
#define HV_WINDOWS_N1_CAP_TLBI        2u
/* HVC #0: x0=RELINK_CALL, x1=0, x2=version, x3=0. Re-runs the handoff's
 * Linux reset/port sequence (SMC N1 reset, port reset, PERST release, root
 * tunables, LTSSM, buses), then the endpoint/DART/BAR checks, and leaves a
 * cold-ROM endpoint with BME off. On failure PERST is held. After 8 failures
 * in a row it is refused (EXHAUSTED) until a sleep of the SoC or a restart.
 * Return x0=RELINK_ACK, x1=status (0 ok, enum below), x2=failed phase,
 * attempt number or failures in a row, x3=version. Same caller rules as the census. */
#define HV_WINDOWS_N1_RELINK_CALL     0x4e31524c4e4bULL /* "N1RLNK" */
#define HV_WINDOWS_N1_RELINK_ACK      0x4e31524c414bULL /* "N1RLAK" */
#define HV_WINDOWS_N1_RELINK_VERSION  1
enum hv_windows_n1_relink_status {
    HV_WINDOWS_N1_RELINK_OK = 0,
    HV_WINDOWS_N1_RELINK_UNAVAILABLE = -1,
    HV_WINDOWS_N1_RELINK_INVALID = -2,
    HV_WINDOWS_N1_RELINK_EXHAUSTED = -4,
    HV_WINDOWS_N1_RELINK_FAILED = -5,
};
bool hv_windows_n1_relink_hvc(u64 regs[4]);
/* T8142 only. Before a sleep of the SoC, on the boot CPU with every other CPU
 * held: whether the N1 can no longer reach memory. Reads only, and nothing past
 * the reset pin while that is held: the port has no clock after a sleep. */
bool hv_windows_n1_quiet(void);
/* T8142 only. After a sleep of the SoC, with the PCIe domains back on: the
 * shared PHY and root complex as at boot, for the SSD's lane. The N1 stays in
 * reset; its driver's next relink trains the link and takes the DART, whose
 * state the sleep lost. Boot CPU, before the guest runs again. */
int hv_windows_n1_after_sleep(void);
/* HVC #0: x0=TLBI_CALL, x1=sid (0 only), x2=version (1), x3=0.
 * T8152 (J804) Gen3 DART TLB invalidation for /arm-io/dart-apcie0 SID 0 via
 * the shared EL2 TLBI aperture.
 * Return x0=TLBI_ACK, x1=status (0 ok, enum below), x2=0, x3=version. */
#define HV_WINDOWS_N1_TLBI_CALL       0x4e31544c4249ULL /* "N1TLBI" */
#define HV_WINDOWS_N1_TLBI_ACK        0x4e31544c414bULL /* "N1TLAK" */
#define HV_WINDOWS_N1_TLBI_VERSION    1
enum hv_windows_n1_tlbi_status {
    HV_WINDOWS_N1_TLBI_OK = 0,
    HV_WINDOWS_N1_TLBI_UNAVAILABLE = -1,
    HV_WINDOWS_N1_TLBI_INVALID = -2,
    HV_WINDOWS_N1_TLBI_FAILED = -3,
};
bool hv_windows_n1_tlbi_hvc(u64 regs[4]);
#endif
