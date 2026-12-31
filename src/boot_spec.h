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

/* Longest direct.conf file and cmdline= value Stage 2 direct boot accepts. */
#define DIRECT_CONF_MAX    4096
#define DIRECT_CMDLINE_MAX 2048

/*
 * Parsed /aurora/direct.conf descriptor. All strings point into the NUL-terminated buffer parsed
 * in place by boot_direct_conf_parse(). dtb is NULL when dtb=- or omitted (reuse Stage 2's
 * already-matched embedded DTB). cmdline is NULL when omitted.
 */
struct boot_direct_conf {
    const char *kernel;
    const char *dtb;
    size_t initrds;
    const char *initrd[BOOT_INITRD_MAX];
    const char *cmdline;
};

/*
 * Validate a FAT path (matching rust/src/chainload.rs valid_fat_path) after stripping at most one
 * leading '/'. Returns the normalized relative path, or NULL if invalid.
 */
const char *boot_normalize_fat_path(const char *path);

/*
 * Split a direct_boot= value ("PARTUUID;conf_path", optional leading '/' on conf_path) in place.
 * Returns 0, or -1 with why set.
 */
int boot_direct_spec_split(char *spec, const char **uuid, const char **conf_path, char *why,
                           size_t why_len);

/*
 * Build a sibling path in the same directory as normalized conf_path (e.g. "aurora/direct.conf" +
 * "direct-skip" -> "aurora/direct-skip", "direct.conf" + "direct-skip" -> "direct-skip").
 * Returns 0 on success, -1 if it does not fit in out_len bytes.
 */
int boot_direct_sibling_path(const char *conf_path, const char *name, char *out, size_t out_len);

/*
 * Parse a direct.conf file buffer (len bytes, NUL-terminated at buf[len], modified in place) into
 * conf. Rejects oversized, empty, binary/NUL-containing, malformed, or path-traversing configs.
 * Returns 0, or -1 with why set.
 */
int boot_direct_conf_parse(char *buf, size_t len, struct boot_direct_conf *conf, char *why,
                           size_t why_len);

#endif
