/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef BOOT_STORAGE_H
#define BOOT_STORAGE_H

struct kernel_header;

int boot_storage_load(const char *spec, struct kernel_header **kernel, void **fdt);
/* Each checkpoint overwrites headless/aura.log from offset 0 so the file retains
 * the latest console tail on boot without growing or modifying FAT metadata. */
void boot_storage_log_checkpoint(const char *tag);
void boot_storage_clear_esp_log(void);
void boot_storage_log_payload_rejection(const char *uuid);

#endif
