/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef BOOT_SPEC_H
#define BOOT_SPEC_H

#ifdef BOOT_SPEC_HOST
#include <stdbool.h>
#include <stddef.h>
#else
#include "types.h"
#endif

/* Longest boot= value, and longest aura-try line, aura takes. */
#define BOOT_SPEC_MAX 1024
/* Initramfs pieces one spec may name. */
#define BOOT_INITRD_MAX 1

/* Room for a reason boot_spec_split() gives. */
#define BOOT_SPEC_WHY_MAX 160

/*
 * One split boot= value: PARTUUID;kernel;dtb;initramfs, the initramfs "-" for none. An aura-try
 * line has the same fields without the PARTUUID; uuid is then NULL. The names point into the
 * string that was split.
 */
struct boot_spec {
    const char *uuid;
    const char *kernel;
    const char *dtb;
    size_t initrds;
    const char *initrd[BOOT_INITRD_MAX];
};

/*
 * Split fields (NUL-terminated, changed in place) into spec. Returns 0, or -1 with why set to a
 * line saying which field was wrong and how.
 */
int boot_spec_split(char *fields, bool has_uuid, struct boot_spec *spec, char *why, size_t why_len);

/*
 * Whether data starts like an initramfs Linux unpacks here: a gzip stream or a newc cpio archive.
 * Returns NULL if so, else what is wrong.
 */
const char *boot_initrd_check(const void *data, size_t size);

#endif
