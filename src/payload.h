/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef __PAYLOAD_H__
#define __PAYLOAD_H__

#include "types.h"

bool payload_logo(void **custom_128, void **custom_256);

int payload_run(void);
int payload_boot_storage(const char *spec);
#ifndef STAGE1
/*
 * Scan the payload stream once to verify signatures, load inline payloads and read prior-stage
 * security markers. Idempotent after a successful scan; safe to call before payload_run().
 */
int payload_scan(void);
/*
 * Whether kboot has room for every chosen line of the config, bootargs and extra more. A line
 * given twice under an old and a new name counts twice.
 */
bool payload_chosen_fits(size_t extra);
#endif
#ifdef ESP_STAGE2
/* The PARTUUID this stage's lines will give the next one as aurora,efi-system-partition, or NULL */
const char *payload_esp(void);
#endif

#endif
