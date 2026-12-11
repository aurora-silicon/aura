/* SPDX-License-Identifier: GPL-2.0-only */

#ifdef BOOT_SPEC_HOST
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define min(a, b) ((a) < (b) ? (a) : (b))
#endif
#include "boot_spec.h"
#ifndef BOOT_SPEC_HOST
#include "string.h"
#include "utils.h"
#endif

static const char *const field_names[] = {"PARTUUID", "kernel", "dtb", "initramfs"};

int boot_spec_split(char *fields, bool has_uuid, struct boot_spec *spec, char *why, size_t why_len)
{
    const char *form = has_uuid ? "PARTUUID;kernel;dtb;initramfs[;initramfs...]"
                                : "kernel;dtb;initramfs[;initramfs...]";
    size_t lead = has_uuid ? 1 : 0;
    size_t want = lead + 3, most = lead + 2 + BOOT_INITRD_MAX;
    char *part[1 + 2 + BOOT_INITRD_MAX];
    size_t count = 0;

    memset(spec, 0, sizeof(*spec));
    if (why_len)
        why[0] = 0;

    for (char *cursor = fields;;) {
        char *sep = strchr(cursor, ';');
        if (count < most)
            part[count] = cursor;
        count++;
        if (!sep)
            break;
        *sep = 0;
        cursor = sep + 1;
    }
    if (count < want || count > most) {
        snprintf(why, why_len, "%lu fields, expected %lu to %lu: %s (initramfs - for none)",
                 (unsigned long)count, (unsigned long)want, (unsigned long)most, form);
        return -1;
    }
    for (size_t i = 0; i < count; i++) {
        if (!*part[i]) {
            snprintf(why, why_len, "field %lu (%s) is empty: %s", (unsigned long)i + 1,
                     field_names[min(i + 1 - lead, (size_t)3)], form);
            return -1;
        }
    }

    size_t i = 0;
    spec->uuid = has_uuid ? part[i++] : NULL;
    spec->kernel = part[i++];
    spec->dtb = part[i++];
    if (!strcmp(part[i], "-")) {
        if (count > want) {
            snprintf(why, why_len, "field %lu is -, for no initramfs, but more pieces follow",
                     (unsigned long)i + 1);
            return -1;
        }
        return 0;
    }
    for (; i < count; i++) {
        if (!strcmp(part[i], "-")) {
            snprintf(why, why_len, "field %lu is -, which only a lone initramfs field may be",
                     (unsigned long)i + 1);
            return -1;
        }
        spec->initrd[spec->initrds++] = part[i];
    }
    return 0;
}

const char *boot_initrd_check(const void *data, size_t size)
{
    const unsigned char *p = data;

    if (size >= 18 && p[0] == 0x1f && p[1] == 0x8b)
        return NULL;
    if (size >= 4 && p[0] == 0x28 && p[1] == 0xb5 && p[2] == 0x2f && p[3] == 0xfd)
        return NULL;
    if (size >= 6 && (!memcmp(p, "070701", 6) || !memcmp(p, "070702", 6)))
        return NULL;
    if (size >= 6 && !memcmp(p, "070707", 6))
        return "an old-format cpio archive (Linux unpacks newc only)";
    return "neither gzip, zstd nor newc cpio";
}

int boot_initrd_layout(const size_t *sizes, size_t n, size_t *offsets, size_t *total)
{
    size_t at = 0;

    if (!n)
        return -1;
    for (size_t i = 0; i < n; i++) {
        if (i) {
            if (at > SIZE_MAX - 3)
                return -1;
            at = (at + 3) & ~(size_t)3;
        }
        offsets[i] = at;
        if (sizes[i] > SIZE_MAX - at)
            return -1;
        at += sizes[i];
    }
    *total = at;
    return 0;
}

void boot_initrd_place(void *dst, size_t total, size_t i, const void *piece, size_t size,
                       const size_t *offsets, size_t n)
{
    unsigned char *at = (unsigned char *)dst + offsets[i];
    size_t end = i + 1 < n ? offsets[i + 1] : total;

    memcpy(at, piece, size);
    memset(at + size, 0, end - offsets[i] - size);
}
