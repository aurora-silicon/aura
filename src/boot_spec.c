/* SPDX-License-Identifier: GPL-2.0-only */

#include <limits.h>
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

const char *boot_normalize_fat_path(const char *path)
{
    if (!path)
        return NULL;
    if (*path == '/')
        path++;
    if (!*path)
        return NULL;

    size_t len = 0;
    const char *comp = path;
    for (const char *p = path;; p++) {
        unsigned char c = (unsigned char)*p;
        if (c == '\0' || c == '/') {
            size_t clen = (size_t)(p - comp);
            if (!clen || (clen == 1 && comp[0] == '.') ||
                (clen == 2 && comp[0] == '.' && comp[1] == '.'))
                return NULL;
            if (c == '\0')
                break;
            comp = p + 1;
        } else if (c < 0x20 || c >= 0x7f || c == ';' || c == '\\') {
            return NULL;
        }
        if (++len > BOOT_SPEC_MAX)
            return NULL;
    }
    return path;
}

int boot_direct_spec_split(char *spec, const char **uuid, const char **conf_path, char *why,
                           size_t why_len)
{
    if (why_len)
        why[0] = 0;
    if (!spec || !uuid || !conf_path)
        return -1;
    *uuid = NULL;
    *conf_path = NULL;

    char *sep = strchr(spec, ';');
    if (!sep) {
        snprintf(why, why_len, "expected PARTUUID;conf_path");
        return -1;
    }
    if (strchr(sep + 1, ';')) {
        snprintf(why, why_len, "too many fields, expected PARTUUID;conf_path");
        return -1;
    }
    *sep = 0;

    if (!*spec) {
        snprintf(why, why_len, "PARTUUID is empty");
        return -1;
    }
    for (const char *p = spec; *p; p++) {
        unsigned char c = (unsigned char)*p;
        if (c <= 0x20 || c >= 0x7f) {
            snprintf(why, why_len, "PARTUUID contains invalid characters");
            return -1;
        }
    }

    const char *norm = boot_normalize_fat_path(sep + 1);
    if (!norm) {
        snprintf(why, why_len, "config path is invalid");
        return -1;
    }

    *uuid = spec;
    *conf_path = norm;
    return 0;
}

int boot_direct_sibling_path(const char *conf_path, const char *name, char *out, size_t out_len)
{
    if (!conf_path || !name || !out || !out_len)
        return -1;

    const char *slash = strrchr(conf_path, '/');
    int n;
    if (slash) {
        size_t dir_len = (size_t)(slash - conf_path + 1);
        if (dir_len > INT_MAX)
            return -1;
        n = snprintf(out, out_len, "%.*s%s", (int)dir_len, conf_path, name);
    } else {
        n = snprintf(out, out_len, "%s", name);
    }
    return (n < 0 || (size_t)n >= out_len) ? -1 : 0;
}

int boot_direct_conf_parse(char *buf, size_t len, struct boot_direct_conf *conf, char *why,
                           size_t why_len)
{
    memset(conf, 0, sizeof(*conf));
    if (why_len)
        why[0] = 0;

    if (!buf || !len) {
        snprintf(why, why_len, "direct.conf is empty");
        return -1;
    }
    if (len > DIRECT_CONF_MAX) {
        snprintf(why, why_len, "direct.conf exceeds %d bytes", DIRECT_CONF_MAX);
        return -1;
    }
    if (memchr(buf, '\0', len)) {
        snprintf(why, why_len, "direct.conf contains a NUL byte");
        return -1;
    }
    if (buf[len] != '\0') {
        snprintf(why, why_len, "direct.conf buffer is not NUL-terminated");
        return -1;
    }

    bool dtb_seen = false;
    bool initrd_none = false;
    unsigned long lineno = 0;
    char *cursor = buf;
    char *end = buf + len;

    while (cursor < end) {
        lineno++;
        char *nl = memchr(cursor, '\n', (size_t)(end - cursor));
        char *line_end = nl ? nl : end;
        if (nl)
            *nl = '\0';

        if (line_end > cursor && line_end[-1] == '\r')
            *--line_end = '\0';
        if (memchr(cursor, '\r', (size_t)(line_end - cursor))) {
            snprintf(why, why_len, "line %lu contains a bare CR", lineno);
            return -1;
        }

        char *line = cursor;
        while (*line == ' ' || *line == '\t')
            line++;
        if (*line == '\0' || *line == '#') {
            cursor = nl ? nl + 1 : end;
            continue;
        }

        char *eq = strchr(line, '=');
        if (!eq) {
            snprintf(why, why_len, "line %lu has no '='", lineno);
            return -1;
        }
        *eq = '\0';
        const char *key = line;
        char *val = eq + 1;
        while (line_end > val && (line_end[-1] == ' ' || line_end[-1] == '\t'))
            *--line_end = '\0';

        if (!*val) {
            snprintf(why, why_len, "line %lu (%s) has an empty value", lineno, key);
            return -1;
        }

        if (!strcmp(key, "kernel")) {
            if (conf->kernel) {
                snprintf(why, why_len, "line %lu: duplicate kernel=", lineno);
                return -1;
            }
            const char *norm = boot_normalize_fat_path(val);
            if (!norm) {
                snprintf(why, why_len, "line %lu: invalid kernel path", lineno);
                return -1;
            }
            conf->kernel = norm;
        } else if (!strcmp(key, "dtb")) {
            if (dtb_seen) {
                snprintf(why, why_len, "line %lu: duplicate dtb=", lineno);
                return -1;
            }
            dtb_seen = true;
            if (!strcmp(val, "-")) {
                conf->dtb = NULL;
            } else {
                const char *norm = boot_normalize_fat_path(val);
                if (!norm) {
                    snprintf(why, why_len, "line %lu: invalid dtb path", lineno);
                    return -1;
                }
                conf->dtb = norm;
            }
        } else if (!strcmp(key, "initrd")) {
            if (!strcmp(val, "-")) {
                if (conf->initrds || initrd_none) {
                    snprintf(why, why_len,
                             "line %lu: initrd=- cannot be combined with other initrds", lineno);
                    return -1;
                }
                initrd_none = true;
            } else {
                if (initrd_none) {
                    snprintf(why, why_len,
                             "line %lu: initrd=- cannot be combined with other initrds", lineno);
                    return -1;
                }
                for (char *tok = val;;) {
                    char *sep = strchr(tok, ';');
                    if (sep)
                        *sep = '\0';
                    if (!*tok) {
                        snprintf(why, why_len, "line %lu: empty initrd path", lineno);
                        return -1;
                    }
                    if (!strcmp(tok, "-")) {
                        snprintf(why, why_len, "line %lu: initrd - must appear alone", lineno);
                        return -1;
                    }
                    if (conf->initrds >= BOOT_INITRD_MAX) {
                        snprintf(why, why_len, "line %lu: more than %d initrd paths", lineno,
                                 BOOT_INITRD_MAX);
                        return -1;
                    }
                    const char *norm = boot_normalize_fat_path(tok);
                    if (!norm) {
                        snprintf(why, why_len, "line %lu: invalid initrd path", lineno);
                        return -1;
                    }
                    conf->initrd[conf->initrds++] = norm;
                    if (!sep)
                        break;
                    tok = sep + 1;
                }
            }
        } else if (!strcmp(key, "cmdline")) {
            if (conf->cmdline) {
                snprintf(why, why_len, "line %lu: duplicate cmdline=", lineno);
                return -1;
            }
            size_t clen = (size_t)(line_end - val);
            if (clen > DIRECT_CMDLINE_MAX) {
                snprintf(why, why_len, "line %lu: cmdline exceeds %d bytes", lineno,
                         DIRECT_CMDLINE_MAX);
                return -1;
            }
            for (const char *p = val; *p; p++) {
                unsigned char c = (unsigned char)*p;
                if (c < 0x20 || c >= 0x7f) {
                    snprintf(why, why_len, "line %lu: cmdline contains non-printable bytes",
                             lineno);
                    return -1;
                }
            }
            conf->cmdline = val;
        } else {
            snprintf(why, why_len, "line %lu: unknown key %s", lineno, key);
            return -1;
        }

        cursor = nl ? nl + 1 : end;
    }

    if (!conf->kernel) {
        snprintf(why, why_len, "missing kernel=");
        return -1;
    }

    return 0;
}
