/* SPDX-License-Identifier: MIT */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define STATIC static
#define IN
#define CONST const
#define VOID void
#define TRUE true
#define FALSE false
#define DEBUG(x) ((void)0)
#define CompareMem memcmp
#define CopyMem memcpy
#define SIGNATURE_32(a, b, c, d) \
    ((uint32_t)(a) | ((uint32_t)(b) << 8) | ((uint32_t)(c) << 16) | ((uint32_t)(d) << 24))

typedef bool BOOLEAN;
typedef size_t UINTN;
typedef uint32_t UINT32;
typedef char CHAR8;

typedef struct __attribute__((packed)) {
    uint32_t Signature;
    uint32_t Length;
    uint8_t Revision;
    uint8_t Checksum;
    uint8_t OemId[6];
    uint64_t OemTableId;
    uint32_t OemRevision;
    uint32_t CreatorId;
    uint32_t CreatorRevision;
} EFI_ACPI_DESCRIPTION_HEADER;

_Static_assert(sizeof(EFI_ACPI_DESCRIPTION_HEADER) == 36, "ACPI header size");

static BOOLEAN pcd_cpufreq_policy = TRUE;
static UINT32 pcd_soc_identifier = 0x8142;
#define PcdAppleCpuFreqAcpiPolicy pcd_cpufreq_policy
#define PcdAppleSocIdentifier pcd_soc_identifier
#define FixedPcdGetBool(name) (name)
#define FixedPcdGet32(name) (name)

static uint8_t marker_buf[16];
static uint8_t chip_buf[16];
static size_t marker_len;
static size_t chip_len;
static bool marker_present;
static bool chip_present;
static unsigned marker_reads;
static unsigned chip_reads;

static void set_u32(uint8_t dst[16], uint32_t value)
{
    memset(dst, 0, 16);
    dst[0] = (uint8_t)(value & 0xffu);
    dst[1] = (uint8_t)((value >> 8) & 0xffu);
    dst[2] = (uint8_t)((value >> 16) & 0xffu);
    dst[3] = (uint8_t)((value >> 24) & 0xffu);
}

static void reset_dt(void)
{
    pcd_cpufreq_policy = TRUE;
    pcd_soc_identifier = 0x8142;
    marker_present = true;
    marker_len = 4;
    set_u32(marker_buf, 1);
    chip_present = true;
    chip_len = 4;
    set_u32(chip_buf, 0x8142);
    marker_reads = 0;
    chip_reads = 0;
}

static const void *dt_get_prop(const char *path, const char *name, size_t *len)
{
    assert(!strcmp(path, "/chosen"));
    if (!strcmp(name, "aura,windows-cpufreq-v1")) {
        marker_reads++;
        *len = marker_len;
        return marker_present ? marker_buf : NULL;
    }
    if (!strcmp(name, "chip-id")) {
        chip_reads++;
        *len = chip_len;
        return chip_present ? chip_buf : NULL;
    }
    /* Mu 132 gates on marker + chip-id only; board-id checks live at the host boundary. */
    abort();
}

#include "cpufreq-gate.inc"

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F')
        return 10 + (c - 'A');
    return -1;
}

static bool parse_hex(const char *s, uint8_t out[16], size_t *len_out)
{
    size_t n = strlen(s);
    if (n % 2 != 0 || n / 2 > 16)
        return false;
    memset(out, 0, 16);
    for (size_t i = 0; i < n / 2; i++) {
        int hi = hex_nibble(s[2 * i]);
        int lo = hex_nibble(s[2 * i + 1]);
        if (hi < 0 || lo < 0)
            return false;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    *len_out = n / 2;
    return true;
}

int main(int argc, char **argv)
{
    assert(argc == 2 || argc == 5);
    unsigned char data[4096];
    FILE *f = fopen(argv[1], "rb");
    assert(f);
    size_t size = fread(data, 1, sizeof(data), f);
    fclose(f);
    assert(size >= sizeof(EFI_ACPI_DESCRIPTION_HEADER) && size < sizeof(data));

    EFI_ACPI_DESCRIPTION_HEADER *h = (void *)data;
    assert(size == h->Length);
    assert(h->Signature == SIGNATURE_32('S', 'S', 'D', 'T'));
    assert(memcmp((const char *)&h->OemTableId, "J813CPUF", 8) == 0);

    if (argc == 5) {
        reset_dt();
        pcd_soc_identifier = (uint32_t)strtoul(argv[2], NULL, 0);
        set_u32(chip_buf, (uint32_t)strtoul(argv[3], NULL, 0));
        if (!strcmp(argv[4], "absent")) {
            marker_present = false;
            marker_len = 0;
        } else {
            assert(parse_hex(argv[4], marker_buf, &marker_len));
            marker_present = true;
        }
        BOOLEAN admitted = AppleCpuFreqTableAdmitted(h, size);
        printf("admitted=%d marker_reads=%u chip_reads=%u\n",
               admitted ? 1 : 0, marker_reads, chip_reads);
        return 0;
    }

    unsigned cases = 0;

    /* 1..10: J813CPUF admission vs marker & chip-id failure modes. */
    for (int test = 0; test < 10; test++) {
        reset_dt();
        if (test == 1) marker_present = false;            /* absent (boot-dvfs / disabled) */
        if (test == 2) set_u32(marker_buf, 0);            /* marker zero */
        if (test == 3) set_u32(marker_buf, 2);            /* marker bad version */
        if (test == 4) marker_len = 1;                    /* marker too short */
        if (test == 5) marker_len = 8;                    /* marker too long */
        if (test == 6) set_u32(chip_buf, 0x8152);         /* wrong chip-id */
        if (test == 7) chip_present = false;              /* missing chip-id */
        if (test == 8) chip_len = 1;                      /* chip-id too short */
        if (test == 9) chip_len = 8;                      /* chip-id too long */
        assert(AppleCpuFreqTableAdmitted(h, size) == (test == 0));
        if (test == 0)
            assert(marker_reads == 1 && chip_reads == 1);
        if (test >= 1 && test <= 5)
            assert(marker_reads == 1 && chip_reads == 0);
        if (test >= 6)
            assert(marker_reads == 1 && chip_reads == 1);
        cases++;
    }

    /* 11: truncated table fails closed before inspecting /chosen. */
    reset_dt();
    assert(!AppleCpuFreqTableAdmitted(h, sizeof(*h) - 1));
    assert(marker_reads == 0 && chip_reads == 0);
    cases++;

    /* 12: policy PCD disabled passes through even with marker absent. */
    reset_dt();
    pcd_cpufreq_policy = FALSE;
    marker_present = false;
    assert(AppleCpuFreqTableAdmitted(h, size));
    assert(marker_reads == 0 && chip_reads == 0);
    cases++;

    /* 13..15: non-CPUF OemTableId (suffix check) and non-SSDT pass through without marker. */
    unsigned char copy[4096];
    EFI_ACPI_DESCRIPTION_HEADER *m = (void *)copy;

    memcpy(copy, data, size);
    memcpy(&m->OemTableId, "OTHERCPU", 8);
    reset_dt();
    marker_present = false;
    assert(AppleCpuFreqTableAdmitted(m, size));
    assert(marker_reads == 0 && chip_reads == 0);
    cases++;

    memcpy(copy, data, size);
    memcpy(&m->OemTableId, "CPUFOTHR", 8);
    reset_dt();
    marker_present = false;
    assert(AppleCpuFreqTableAdmitted(m, size));
    assert(marker_reads == 0 && chip_reads == 0);
    cases++;

    memcpy(copy, data, size);
    m->Signature = SIGNATURE_32('D', 'S', 'D', 'T');
    reset_dt();
    marker_present = false;
    assert(AppleCpuFreqTableAdmitted(m, size));
    assert(marker_reads == 0 && chip_reads == 0);
    cases++;

    /* 16..18: sibling T8142 table J815CPUF gated by OemTableId+4 == "CPUF" and SoC 0x8142. */
    memcpy(copy, data, size);
    memcpy(&m->OemTableId, "J815CPUF", 8);
    reset_dt();
    marker_present = false;
    assert(!AppleCpuFreqTableAdmitted(m, size));
    cases++;

    reset_dt();
    assert(AppleCpuFreqTableAdmitted(m, size));
    cases++;

    reset_dt();
    set_u32(chip_buf, 0x8152);
    assert(!AppleCpuFreqTableAdmitted(m, size));
    cases++;

    /* 19..21: sibling T8152 table J804CPUF tracks PcdAppleSocIdentifier == 0x8152. */
    memcpy(copy, data, size);
    memcpy(&m->OemTableId, "J804CPUF", 8);
    reset_dt();
    pcd_soc_identifier = 0x8152;
    marker_present = false;
    set_u32(chip_buf, 0x8152);
    assert(!AppleCpuFreqTableAdmitted(m, size));
    cases++;

    reset_dt();
    pcd_soc_identifier = 0x8152;
    set_u32(chip_buf, 0x8142);
    assert(!AppleCpuFreqTableAdmitted(m, size));
    cases++;

    reset_dt();
    pcd_soc_identifier = 0x8152;
    set_u32(chip_buf, 0x8152);
    assert(AppleCpuFreqTableAdmitted(m, size));
    cases++;

    printf("%u admission cases passed\n", cases);
    return 0;
}
