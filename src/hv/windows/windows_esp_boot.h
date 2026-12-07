/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef WINDOWS_ESP_BOOT_H
#define WINDOWS_ESP_BOOT_H

#include "types.h"

/* `winpart` is the image's winpart= value (windows_esp_part.h); NULL refuses the boot. */
void windows_esp_boot(const void *mu_gz, size_t mu_gz_size, const char *winpart);

#endif
