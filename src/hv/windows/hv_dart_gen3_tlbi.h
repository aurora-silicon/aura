/* SPDX-License-Identifier: MIT */

#ifndef HV_DART_GEN3_TLBI_H
#define HV_DART_GEN3_TLBI_H

#include "types.h"

/*
 * ADT-driven Gen3 DART TLBI broadcast HVCs for Apple Silicon (T8152+).
 *
 * Resolves /arm-io/dart-tlbi-aperture and each Gen3 DART node (dart-dcp,
 * dart-disp0, dart-isp/dart-isp0, dart-ane, dart-avd, dart-ave) dynamically
 * from the live ADT with zero hardcoded physical addresses or board IDs.
 */
#define HV_WINDOWS_J804_DISP_TLBI_CALL 0x445350544C420001ULL /* "DSPTLB\0\1" */
#define HV_WINDOWS_J804_DISP_TLBI_ACK  0x445350544C420002ULL /* "DSPTLB\0\2" */

#define HV_WINDOWS_ISP_TLBI_CALL 0x495350544C420001ULL /* "ISPTLB\0\1" */
#define HV_WINDOWS_ISP_TLBI_ACK  0x495350544C424F4BULL /* "ISPTLBOK" */

#define HV_WINDOWS_ANE_TLBI_CALL 0x414E45544C420001ULL /* "ANETLB\0\1" */
#define HV_WINDOWS_ANE_TLBI_ACK  0x414E45544C424F4BULL /* "ANETLBOK" */

#define HV_WINDOWS_AVD_TLBI_CALL 0x415644544C420001ULL /* "AVDTLB\0\1" */
#define HV_WINDOWS_AVD_TLBI_ACK  0x415644544C424F4BULL /* "AVDTLBOK" */

#define HV_WINDOWS_AVE_TLBI_CALL 0x415645544C420001ULL /* "AVETLB\0\1" */
#define HV_WINDOWS_AVE_TLBI_ACK  0x415645544C424F4BULL /* "AVETLBOK" */

void hv_dart_gen3_tlbi_init(void);
bool hv_dart_gen3_tlbi_hvc(u64 regs[4]);

#endif
