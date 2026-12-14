/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Host check of the boot= splitter and initramfs checks (src/boot_spec.c): every refusal names
 * what was wrong, the accepted forms split as boot_storage.c reads them, and several initramfs
 * pieces join into one initrd with each piece on a 4-byte boundary.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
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

    /* Initramfs pieces after the first: an initramfs and a vendor firmware archive. */
    assert(!split("U;Image;x.dtb;initramfs.cpio.gz;vendorfw.cpio", true, &spec, why));
    assert(spec.initrds == 2 && !strcmp(spec.initrd[0], "initramfs.cpio.gz"));
    assert(!strcmp(spec.initrd[1], "vendorfw.cpio"));
    assert(!split("Image;x.dtb;a;b;c", false, &spec, why));
    assert(spec.initrds == 3 && !strcmp(spec.initrd[2], "c"));
    assert(!split("U;K;D;1;2;3;4;5;6;7;8", true, &spec, why) && spec.initrds == BOOT_INITRD_MAX);

    /* Too few or too many fields say how many there were and what is expected. */
    refused("U;Image;x.dtb", true, "3 fields, expected 4 to 11");
    refused("U;K;D;1;2;3;4;5;6;7;8;9", true, "12 fields, expected 4 to 11");
    refused("Image;x.dtb", false, "2 fields, expected 3 to 10");
    refused("U;Image;x.dtb;-;vendorfw.cpio", true, "field 4 is -, for no initramfs");
    refused("U;Image;x.dtb;initramfs;-", true, "field 5 is -");
    refused("U;Image;x.dtb;initramfs;", true, "field 5 (initramfs) is empty");
    refused("U;Image;;initramfs", true, "field 3 (dtb) is empty");
    refused(";Image;x.dtb;-", true, "field 1 (PARTUUID) is empty");
    refused("U;Image;x.dtb;", true, "field 4 (initramfs) is empty");
    refused("Image;x.dtb;", false, "field 3 (initramfs) is empty");

    static const unsigned char gz[18] = {0x1f, 0x8b};
    static const unsigned char zstd[4] = {0x28, 0xb5, 0x2f, 0xfd};
    assert(!boot_initrd_check(gz, sizeof(gz)));
    assert(boot_initrd_check(gz, 17));
    assert(!boot_initrd_check(zstd, sizeof(zstd)));
    assert(boot_initrd_check(zstd, 3));
    assert(!boot_initrd_check("070701", 6) && !boot_initrd_check("070702", 6));
    assert(strstr(boot_initrd_check("070707", 6), "newc"));
    assert(boot_initrd_check("\0\0\0\0\0\0", 6));

    /*
     * An unaligned first piece (660203 bytes, as an initramfs.cpio.gz was) puts the next on the
     * following 4-byte boundary, with zeros between; an aligned one leaves no gap.
     */
    size_t sizes[3] = {660203, 1000, 7}, offsets[3], total;
    assert(!boot_initrd_layout(sizes, 3, offsets, &total));
    assert(offsets[0] == 0 && offsets[1] == 660204 && offsets[2] == 661204);
    assert(total == 661211);
    unsigned char *pieces[3], *joined = malloc(total);
    memset(joined, 0xaa, total);
    for (int i = 0; i < 3; i++) {
        pieces[i] = malloc(sizes[i]);
        memset(pieces[i], 0x11 * (i + 1), sizes[i]);
        boot_initrd_place(joined, total, i, pieces[i], sizes[i], offsets, 3);
    }
    for (int i = 0; i < 3; i++) {
        assert(!memcmp(joined + offsets[i], pieces[i], sizes[i]));
        size_t end = i < 2 ? offsets[i + 1] : total;
        for (size_t at = offsets[i] + sizes[i]; at < end; at++)
            assert(joined[at] == 0);
        assert(offsets[i] % 4 == 0);
        free(pieces[i]);
    }
    free(joined);

    size_t aligned[2] = {8, 4};
    assert(!boot_initrd_layout(aligned, 2, offsets, &total) && offsets[1] == 8 && total == 12);
    size_t one[1] = {5};
    assert(!boot_initrd_layout(one, 1, offsets, &total) && offsets[0] == 0 && total == 5);
    assert(boot_initrd_layout(one, 0, offsets, &total) == -1);
    size_t huge[2] = {SIZE_MAX - 4, 4};
    assert(boot_initrd_layout(huge, 2, offsets, &total) == -1);
    size_t huge2[2] = {SIZE_MAX - 1, 0};
    assert(boot_initrd_layout(huge2, 2, offsets, &total) == -1);

    printf("PASS: boot= refusals name the field, several initramfs pieces join 4-byte aligned\n");
    return 0;
}
