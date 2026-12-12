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
/*
 * Initramfs pieces one spec may name. Linux unpacks them in order as one initrd, as if
 * concatenated (an initramfs, then for example a vendor firmware archive).
 */
#define BOOT_INITRD_MAX 8

/* Room for a reason boot_spec_split() gives. */
#define BOOT_SPEC_WHY_MAX 160

/*
 * One split boot= value: PARTUUID;kernel;dtb;initramfs[;initramfs...], the initramfs "-" for
 * none. An aura-try line has the same fields without the PARTUUID; uuid is then NULL. The names
 * point into the string that was split.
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
 * Whether data starts like an initramfs Linux unpacks here: a gzip stream, a zstd frame or a newc
 * cpio archive. Returns NULL if so, else what is wrong.
 */
const char *boot_initrd_check(const void *data, size_t size);

/*
 * Lay out n initramfs pieces of the given sizes as one initrd: each piece starts on a 4-byte
 * boundary, as Linux requires of each archive in a concatenated initrd, with zeros between.
 * Sets offsets[0..n-1] and *total. Returns 0, or -1 if n is 0 or the sum overflows.
 */
int boot_initrd_layout(const size_t *sizes, size_t n, size_t *offsets, size_t *total);

/* Copy the pieces to dst (total bytes) at the offsets boot_initrd_layout() gave, zero-padded. */
void boot_initrd_place(void *dst, size_t total, size_t i, const void *piece, size_t size,
                       const size_t *offsets, size_t n);

#endif
