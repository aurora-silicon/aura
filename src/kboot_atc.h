/* SPDX-License-Identifier: MIT */

#ifndef __ATC_H__
#define __ATC_H__

#include "types.h"

int kboot_setup_atc(void *dt);
/* The HDMI port's PHY has no tunables: neither the ADT's nor any of its device tree. */
bool kboot_hdmi_tuning_failed(void);

#endif