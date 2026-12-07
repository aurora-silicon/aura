/* SPDX-License-Identifier: GPL-2.0-only */

#include "windows_esp_part.h"

/* Pure: no I/O, no allocation, no libc.  The refusals are listed in windows_esp_part.h. */

#define REFUSE(msg)                                                                                \
    do {                                                                                           \
        *why = (msg);                                                                              \
        return -1;                                                                                 \
    } while (0)

static int hexval(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

/* One field: [s, end) */
static bool parse_guid(const char *s, const char *end, u8 out[16])
{
    /* Text byte i (in reading order) goes to on-disk byte order[i]: the first three groups
     * are little-endian (UEFI 2.10 appendix A, EFI_GUID). */
    static const u8 order[16] = {3, 2, 1, 0, 5, 4, 7, 6, 8, 9, 10, 11, 12, 13, 14, 15};
    u8 b[16];
    bool nonzero = false;

    if (end - s != 36)
        return false;
    for (int i = 0, n = 0; i < 36; n++) {
        if (i == 8 || i == 13 || i == 18 || i == 23) {
            if (s[i] != '-')
                return false;
            i++;
        }
        int hi = hexval(s[i]), lo = hexval(s[i + 1]);
        if (hi < 0 || lo < 0)
            return false;
        b[order[n]] = (u8)(hi << 4 | lo);
        nonzero |= b[order[n]] != 0;
        i += 2;
    }
    if (!nonzero)
        return false;
    for (int i = 0; i < 16; i++)
        out[i] = b[i];
    return true;
}

static bool parse_lba(const char *s, const char *end, u64 *out)
{
    u64 v = 0;

    if (s == end)
        return false;
    for (; s < end; s++) {
        if (*s < '0' || *s > '9')
            return false;
        u64 d = (u64)(*s - '0');
        if (v > (UINT64_MAX - d) / 10)
            return false;
        v = v * 10 + d;
    }
    *out = v;
    return true;
}

int windows_esp_part_parse(const char *spec, struct hv_ahci_nvme_req *req, const char **why)
{
    const char *field[7];
    const char *fend[7];
    int n = 0;
    struct hv_ahci_nvme_req r;
    u8 *rb = (u8 *)&r;

    if (!spec || !*spec)
        REFUSE("no winpart= line: the image does not name its carrier partition");
    for (const char *p = spec;; p++) {
        if (*p == ';' || !*p) {
            if (n == 7)
                REFUSE("winpart= has more than six fields");
            fend[n++] = p;
            if (!*p)
                break;
        }
    }
    if (n < 5)
        REFUSE("winpart= needs disk GUID, partition GUID, type GUID, first LBA and last LBA");
    if (n > 6)
        REFUSE("winpart= has more than six fields");
    field[0] = spec;
    for (int i = 1; i < n; i++)
        field[i] = fend[i - 1] + 1;

    for (u32 i = 0; i < sizeof(r); i++)
        rb[i] = 0;
    for (int i = 0; i < 8; i++)
        r.magic[i] = HV_AHCI_NVME_REQ_MAGIC[i];
    r.version = HV_AHCI_NVME_REQ_VERSION;
    r.flags = HV_AHCI_NVME_RW;

    if (!parse_guid(field[0], fend[0], r.disk_guid))
        REFUSE("winpart= disk GUID is malformed or zero");
    if (!parse_guid(field[1], fend[1], r.part_guid))
        REFUSE("winpart= partition GUID is malformed or zero");
    if (!parse_guid(field[2], fend[2], r.type_guid))
        REFUSE("winpart= type GUID is malformed or zero");
    if (!parse_lba(field[3], fend[3], &r.first_lba))
        REFUSE("winpart= first LBA is not a decimal number below 2^64");
    if (!parse_lba(field[4], fend[4], &r.last_lba))
        REFUSE("winpart= last LBA is not a decimal number below 2^64");
    if (r.first_lba > r.last_lba)
        REFUSE("winpart= first LBA is above the last LBA");
    if (n == 6) {
        long len = fend[5] - field[5];
        if (len < 1 || len > HV_AHCI_NVME_NAME_UNITS)
            REFUSE("winpart= name is empty or longer than 36 characters");
        for (long i = 0; i < len; i++) {
            char c = field[5][i];
            if (c < 0x20 || c > 0x7e)
                REFUSE("winpart= name is not printable ASCII");
            r.name[i] = (u16)c;
        }
    }

    *req = r;
    return 0;
}
