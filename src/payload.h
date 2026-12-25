/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef __PAYLOAD_H__
#define __PAYLOAD_H__

#include "types.h"

bool payload_logo(void **custom_128, void **custom_256);

int payload_run(void);
#ifndef STAGE1
const void *payload_fdt(void);
#endif
int payload_boot_storage(const char *spec);
#ifdef ESP_STAGE2
/* The PARTUUID this stage's lines will give the next one as aurora,efi-system-partition, or NULL */
const char *payload_esp(void);
#endif

#endif
