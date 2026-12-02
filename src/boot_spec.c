/* SPDX-License-Identifier: GPL-2.0-only */

#ifdef BOOT_SPEC_HOST
#include <stdio.h>
#include <string.h>
#endif
#include "boot_spec.h"
#ifndef BOOT_SPEC_HOST
#include "string.h"
#include "utils.h"
#endif

static const char *const field_names[] = {"PARTUUID", "kernel", "dtb", "initramfs"};

int boot_spec_split(char *fields, bool has_uuid, struct boot_spec *spec, char *why, size_t why_len)
{
    const char *form = has_uuid ? "PARTUUID;kernel;dtb;initramfs" : "kernel;dtb;initramfs";
    const char *const *names = field_names + (has_uuid ? 0 : 1);
    size_t want = has_uuid ? 4 : 3;
    char *part[4];
    size_t count = 0;

    memset(spec, 0, sizeof(*spec));
    if (why_len)
        why[0] = 0;

    for (char *cursor = fields;;) {
        char *sep = strchr(cursor, ';');
        if (count < want)
            part[count] = cursor;
        count++;
        if (!sep)
            break;
        *sep = 0;
        cursor = sep + 1;
    }
    if (count != want) {
        snprintf(why, why_len, "%lu fields, expected %lu: %s (initramfs - for none)",
                 (unsigned long)count, (unsigned long)want, form);
        return -1;
    }
    for (size_t i = 0; i < want; i++) {
        if (!*part[i]) {
            snprintf(why, why_len, "field %lu (%s) is empty: %s", (unsigned long)i + 1, names[i],
                     form);
            return -1;
        }
    }

    size_t i = 0;
    spec->uuid = has_uuid ? part[i++] : NULL;
    spec->kernel = part[i++];
    spec->dtb = part[i++];
    if (strcmp(part[i], "-")) {
        spec->initrd[0] = part[i];
        spec->initrds = 1;
    }
    return 0;
}

const char *boot_initrd_check(const void *data, size_t size)
{
    const unsigned char *p = data;

    if (size >= 18 && p[0] == 0x1f && p[1] == 0x8b)
        return NULL;
    if (size >= 6 && (!memcmp(p, "070701", 6) || !memcmp(p, "070702", 6)))
        return NULL;
    if (size >= 6 && !memcmp(p, "070707", 6))
        return "an old-format cpio archive (Linux unpacks newc only)";
    return "neither gzip nor newc cpio";
}
