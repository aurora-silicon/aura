/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Host check of the boot= splitter and initramfs check (src/boot_spec.c): every refusal names
 * what was wrong, and the accepted forms split as boot_storage.c reads them.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "boot_spec.h"

static int split(const char *line, bool has_uuid, struct boot_spec *spec, char *why)
{
    static char buf[BOOT_SPEC_MAX + 1];
    assert(strlen(line) <= BOOT_SPEC_MAX);
    strcpy(buf, line);
    return boot_spec_split(buf, has_uuid, spec, why, BOOT_SPEC_WHY_MAX);
}

static void refused(const char *line, bool has_uuid, const char *expect)
{
    struct boot_spec spec;
    char why[BOOT_SPEC_WHY_MAX];
    assert(split(line, has_uuid, &spec, why) == -1);
    if (!strstr(why, expect)) {
        fprintf(stderr, "%s: reason \"%s\" lacks \"%s\"\n", line, why, expect);
        assert(0);
    }
}

int main(void)
{
    struct boot_spec spec;
    char why[BOOT_SPEC_WHY_MAX];

    assert(!split("U;aurora/Image;aurora/x.dtb;aurora/initramfs.cpio.gz", true, &spec, why));
    assert(!strcmp(spec.uuid, "U") && !strcmp(spec.kernel, "aurora/Image"));
    assert(!strcmp(spec.dtb, "aurora/x.dtb") && spec.initrds == 1);
    assert(!strcmp(spec.initrd[0], "aurora/initramfs.cpio.gz"));

    assert(!split("U;u-boot.bin;x.dtb;-", true, &spec, why));
    assert(spec.initrds == 0);

    assert(!split("Image;x.dtb;initramfs", false, &spec, why));
    assert(!spec.uuid && !strcmp(spec.kernel, "Image") && spec.initrds == 1);

    /* A field count other than four says how many there were and what is expected. */
    refused("U;Image;x.dtb", true, "3 fields, expected 4");
    refused("U;Image;x.dtb;initramfs;extra", true, "fields, expected");
    refused("Image;x.dtb", false, "2 fields, expected 3");
    refused("U;Image;;initramfs", true, "field 3 (dtb) is empty");
    refused(";Image;x.dtb;-", true, "field 1 (PARTUUID) is empty");
    refused("U;Image;x.dtb;", true, "field 4 (initramfs) is empty");
    refused("Image;x.dtb;", false, "field 3 (initramfs) is empty");

    static const unsigned char gz[18] = {0x1f, 0x8b};
    assert(!boot_initrd_check(gz, sizeof(gz)));
    assert(boot_initrd_check(gz, 17));
    assert(!boot_initrd_check("070701", 6) && !boot_initrd_check("070702", 6));
    assert(strstr(boot_initrd_check("070707", 6), "newc"));
    assert(boot_initrd_check("\0\0\0\0\0\0", 6));

    printf("PASS: boot= refusals name the field, accepted forms split\n");
    return 0;
}
