/* SPDX-License-Identifier: MIT */

#ifndef __ATC_H__
#define __ATC_H__

#include "types.h"

int kboot_setup_atc(void *dt);
void kboot_atc_apply_t8103_fuses(int port, u64 core_base);
bool kboot_j614s_hdmi_ready(void);

#endif