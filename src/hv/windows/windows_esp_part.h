/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef WINDOWS_ESP_PART_H
#define WINDOWS_ESP_PART_H

#include "hv_ahci_nvme.h"
#include "types.h"

/*
 * The carrier partition an ESP Stage 2-W boot presents as its AHCI disk, from the image's
 * `winpart=` config line (never compiled in: every installation has its own GPT):
 *
 *   winpart=<disk-guid>;<partition-guid>;<type-guid>;<first-lba>;<last-lba>[;<name>]
 *
 * GUIDs in the usual text form (8-4-4-4-12 hex digits, either case), LBAs in decimal NVMe
 * (4 KiB) blocks, inclusive.  The name is the partition's GPT name in ASCII; without it the
 * partition must be unnamed (gpt_check.c then requires its type GUID to be unique on the disk).
 * The result is an ATTACH_NVME request with HV_AHCI_NVME_RW; the GPT fence (gpt_check_outer())
 * still compares all of it with the disk, so this only decides what the fence looks for.
 *
 * Refused (returns -1 with *why set, request untouched):
 *   - no line, or an empty one;
 *   - fewer than five fields, or more than six;
 *   - a GUID that is not 36 characters, has a '-' anywhere but offsets 8/13/18/23, or has a
 *     non-hex digit;
 *   - an all-zero disk, partition or type GUID (an unused GPT entry has a zero type);
 *   - an LBA that is empty, has a non-digit (no sign, no 0x, no spaces) or overflows 64 bits;
 *   - first LBA > last LBA;
 *   - a name that is empty, longer than 36 characters or has a byte outside printable ASCII.
 */
int windows_esp_part_parse(const char *spec, struct hv_ahci_nvme_req *req, const char **why);

#endif
