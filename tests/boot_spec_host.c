/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Host check of the boot= splitter and initramfs checks (src/boot_spec.c): every refusal names
 * what was wrong, the accepted forms split as boot_storage.c reads them, and several initramfs
 * pieces join into one initrd with each piece on a 4-byte boundary.
 */
#include <assert.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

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

static int parse_direct(const char *text, struct boot_direct_conf *conf, char *why)
{
    static char buf[DIRECT_CONF_MAX + 32];
    size_t len = strlen(text);
    assert(len < sizeof(buf));
    memcpy(buf, text, len + 1);
    return boot_direct_conf_parse(buf, len, conf, why, BOOT_SPEC_WHY_MAX);
}

static void direct_refused(const char *text, const char *expect)
{
    struct boot_direct_conf conf;
    char why[BOOT_SPEC_WHY_MAX];
    assert(parse_direct(text, &conf, why) == -1);
    if (!strstr(why, expect)) {
        fprintf(stderr, "direct.conf refused with \"%s\", expected \"%s\"\n", why, expect);
        assert(0);
    }
}

/*
 * A directory of more than INT_MAX bytes, one block of 'a' mapped again and again: its length would
 * be a negative "%.*s" precision, which prints all of it.
 */
static void test_sibling_path_directory_length(void)
{
    const size_t chunk = 1 << 24, chunks = ((size_t)INT_MAX + 1) / chunk + 1;
    FILE *file = tmpfile();
    char *fill = malloc(chunk);
    assert(file && fill);
    memset(fill, 'a', chunk);
    assert(fwrite(fill, chunk, 1, file) == 1 && !fflush(file));
    free(fill);
    char *path = mmap(NULL, chunks * chunk, PROT_READ, MAP_PRIVATE | MAP_ANON, -1, 0);
    assert(path != MAP_FAILED);
    for (size_t i = 0; i < chunks; i++)
        assert(mmap(path + i * chunk, chunk, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_FIXED,
                    fileno(file), 0) != MAP_FAILED);
    char out[16] = "untouched";
    path[chunks * chunk - 1] = 0;
    /* INT_MAX + 1 bytes with the slash, then INT_MAX: only out_len refuses that one. */
    path[INT_MAX] = '/';
    assert(boot_direct_sibling_path(path, "x", out, SIZE_MAX) == -1);
    assert(!strcmp(out, "untouched"));
    path[INT_MAX] = 'a';
    path[INT_MAX - 1] = '/';
    assert(boot_direct_sibling_path(path, "x", out, sizeof(out)) == -1);
    munmap(path, chunks * chunk);
    fclose(file);
}

static void test_direct_boot_spec_and_conf(void)
{
    /* FAT path normalization and traversal rejection. */
    assert(!strcmp(boot_normalize_fat_path("/aurora/direct.conf"), "aurora/direct.conf"));
    assert(!strcmp(boot_normalize_fat_path("aurora/direct.conf"), "aurora/direct.conf"));
    assert(!strcmp(boot_normalize_fat_path("/Image"), "Image"));
    assert(!strcmp(boot_normalize_fat_path("Image"), "Image"));
    const char *bad_paths[] = {
        NULL,
        "",
        "/",
        "//aurora/Image",
        "/aurora//Image",
        "aurora/Image/",
        "../Image",
        "/../Image",
        "aurora/../Image",
        "aurora/./Image",
        ".",
        "..",
        "aurora\\Image",
        "aurora;Image",
        "aurora/\x1fImage",
        "aurora/\x7fImage",
    };
    for (size_t i = 0; i < sizeof(bad_paths) / sizeof(bad_paths[0]); i++)
        assert(!boot_normalize_fat_path(bad_paths[i]));

    /* direct_boot= spec splitting. */
    char spec_buf[128];
    const char *uuid = NULL, *conf_path = NULL;
    char why[BOOT_SPEC_WHY_MAX];

    strcpy(spec_buf, "11111111-2222-3333-4444-555555555555;/aurora/direct.conf");
    assert(!boot_direct_spec_split(spec_buf, &uuid, &conf_path, why, sizeof(why)));
    assert(!strcmp(uuid, "11111111-2222-3333-4444-555555555555"));
    assert(!strcmp(conf_path, "aurora/direct.conf"));

    strcpy(spec_buf, "ESP-UUID;direct.conf");
    assert(!boot_direct_spec_split(spec_buf, &uuid, &conf_path, why, sizeof(why)));
    assert(!strcmp(uuid, "ESP-UUID") && !strcmp(conf_path, "direct.conf"));

    const char *bad_specs[] = {
        "ESP-UUID",
        ";aurora/direct.conf",
        "ESP-UUID;",
        "ESP-UUID;/aurora/../direct.conf",
        "ESP-UUID;aurora/direct.conf;extra",
        "ESP UUID;aurora/direct.conf",
    };
    for (size_t i = 0; i < sizeof(bad_specs) / sizeof(bad_specs[0]); i++) {
        strcpy(spec_buf, bad_specs[i]);
        assert(boot_direct_spec_split(spec_buf, &uuid, &conf_path, why, sizeof(why)) == -1);
    }

    /* Sibling marker paths. */
    char sibling[64];
    assert(
        !boot_direct_sibling_path("aurora/direct.conf", "direct-skip", sibling, sizeof(sibling)));
    assert(!strcmp(sibling, "aurora/direct-skip"));
    assert(!boot_direct_sibling_path("direct.conf", "direct-once", sibling, sizeof(sibling)));
    assert(!strcmp(sibling, "direct-once"));
    assert(boot_direct_sibling_path("aurora/direct.conf", "direct-skip", sibling, 10) == -1);

    /* Valid direct.conf with dtb=-, multi-initrd, comments, blank lines, CRLF, cmdline=. */
    struct boot_direct_conf conf;
    assert(!parse_direct("# Aurora Stage 2 direct boot\r\n"
                         "\r\n"
                         "kernel=/Aurora/direct/Image\r\n"
                         "dtb=-\r\n"
                         "initrd=/Aurora/direct/initramfs.img;Aurora/direct/fw.cpio\r\n"
                         "initrd=Aurora/direct/extra.cpio  \r\n"
                         "cmdline=root=UUID=abc quiet loglevel=3\r\n",
                         &conf, why));
    assert(!strcmp(conf.kernel, "Aurora/direct/Image"));
    assert(conf.dtb == NULL);
    assert(conf.initrds == 3);
    assert(!strcmp(conf.initrd[0], "Aurora/direct/initramfs.img"));
    assert(!strcmp(conf.initrd[1], "Aurora/direct/fw.cpio"));
    assert(!strcmp(conf.initrd[2], "Aurora/direct/extra.cpio"));
    assert(!strcmp(conf.cmdline, "root=UUID=abc quiet loglevel=3"));

    /* Valid direct.conf with explicit dtb path and no initrd/cmdline. */
    assert(!parse_direct("kernel=aurora/Image.gz\ndtb=/aurora/board.dtb\ninitrd=-\n", &conf, why));
    assert(!strcmp(conf.kernel, "aurora/Image.gz"));
    assert(!strcmp(conf.dtb, "aurora/board.dtb"));
    assert(conf.initrds == 0);
    assert(conf.cmdline == NULL);

    /* Omitting dtb defaults to embedded DTB (NULL). */
    assert(!parse_direct("kernel=Image", &conf, why));
    assert(!strcmp(conf.kernel, "Image") && !conf.dtb && !conf.initrds && !conf.cmdline);

    /* Reject malformed, duplicate, unknown, traversal, and oversized configs. */
    direct_refused("", "empty");
    direct_refused("# only comments\n\n", "missing kernel=");
    direct_refused("dtb=-\n", "missing kernel=");
    direct_refused("kernel=Image\nbadline\n", "no '='");
    direct_refused("kernel=\n", "empty value");
    direct_refused("kernel=Image\nunknown=1\n", "unknown key");
    direct_refused("kernel=Image\nkernel=Image2\n", "duplicate kernel=");
    direct_refused("kernel=Image\ndtb=-\ndtb=a.dtb\n", "duplicate dtb=");
    direct_refused("kernel=Image\ncmdline=a\ncmdline=b\n", "duplicate cmdline=");
    direct_refused("kernel=../Image\n", "invalid kernel path");
    direct_refused("kernel=aurora//Image\n", "invalid kernel path");
    direct_refused("kernel=Image\ndtb=/aurora/../bad.dtb\n", "invalid dtb path");
    direct_refused("kernel=Image\ninitrd=/aurora/../bad.img\n", "invalid initrd path");
    direct_refused("kernel=Image\ninitrd=a;../b\n", "invalid initrd path");
    direct_refused("kernel=Image\ninitrd=a;;b\n", "empty initrd path");
    direct_refused("kernel=Image\ninitrd=-;a\n", "initrd - must appear alone");
    direct_refused("kernel=Image\ninitrd=-\ninitrd=a\n", "cannot be combined");
    direct_refused("kernel=Image\ninitrd=a\ninitrd=-\n", "cannot be combined");
    direct_refused("kernel=Image\ninitrd=1;2;3;4;5;6;7;8;9\n", "more than 8 initrd");
    direct_refused("kernel=Image\ncmdline=ok\x01"
                   "bad\n",
                   "non-printable");
    direct_refused("kernel=Image\rbad\n", "bare CR");

    /* Embedded NUL and oversized file rejection. */
    char nul_buf[] = "kernel=Image\0\n";
    assert(boot_direct_conf_parse(nul_buf, sizeof(nul_buf) - 1, &conf, why, sizeof(why)) == -1);
    assert(strstr(why, "NUL"));

    char *big = malloc(DIRECT_CONF_MAX + 2);
    assert(big);
    memset(big, 'a', DIRECT_CONF_MAX + 1);
    big[DIRECT_CONF_MAX + 1] = '\0';
    assert(boot_direct_conf_parse(big, DIRECT_CONF_MAX + 1, &conf, why, sizeof(why)) == -1);
    assert(strstr(why, "exceeds"));
    free(big);

    /* Oversized cmdline (> DIRECT_CMDLINE_MAX). */
    size_t clen = strlen("kernel=Image\ncmdline=") + DIRECT_CMDLINE_MAX + 1;
    char *big_cmd = malloc(clen + 2);
    assert(big_cmd);
    strcpy(big_cmd, "kernel=Image\ncmdline=");
    memset(big_cmd + strlen("kernel=Image\ncmdline="), 'x', DIRECT_CMDLINE_MAX + 1);
    big_cmd[clen] = '\n';
    big_cmd[clen + 1] = '\0';
    assert(boot_direct_conf_parse(big_cmd, clen + 1, &conf, why, sizeof(why)) == -1);
    assert(strstr(why, "cmdline exceeds"));
    free(big_cmd);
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

    test_direct_boot_spec_and_conf();
    test_sibling_path_directory_length();

    printf("PASS: boot= refusals name the field, several initramfs pieces join 4-byte aligned, "
           "direct.conf parser validated\n");
    return 0;
}
