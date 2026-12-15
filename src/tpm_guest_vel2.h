/* SPDX-License-Identifier: MIT */

#ifndef TPM_GUEST_VEL2_H
#define TPM_GUEST_VEL2_H

#include "types.h"

/* A guest's TCR_EL2 / CPTR_EL2 write (its HCR_EL2.E2H as given) in the hardware EL1 layout; the
 * TCR's IPS capped at parange (ID_AA64MMFR0_EL1.PARange). */
u64 tpmg_vel2_tcr(u64 value, bool e2h, unsigned parange);
u64 tpmg_vel2_cptr(u64 value, bool e2h);

#endif
