/* SPDX-License-Identifier: MIT */
/* Host ASan+UBSan regression tests for src/secboot.c bounds and chain-enforcement paths. */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "secboot.h"
#include "sep_csr.h"

void *adt;

int adt_path_offset(const void *a, const char *p)
{
    (void)a;
    (void)p;
    return -1;
}

const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    (void)a;
    (void)node;
    (void)name;
    (void)len;
    return NULL;
}

unsigned int tinf_crc32(const void *data, unsigned int length)
{
    (void)data;
    (void)length;
    return 0;
}

void aura_sha256(const void *data, size_t size, u8 digest[32])
{
    (void)data;
    (void)size;
    memset(digest, 0x5a, 32);
}

static u32 fake_verify_verdict = SECBOOT_VERIFIED;

u32 aura_secboot_verify(const u8 *body, size_t body_len, const u8 *covered, size_t covered_len,
                        const u8 *pubkey, u32 min_security_version, u32 form, u8 *digest,
                        u32 *security_version, u8 *key_id)
{
    (void)body;
    (void)body_len;
    (void)covered;
    (void)covered_len;
    (void)pubkey;
    (void)min_security_version;
    (void)form;
    memset(digest, 0x5a, 32);
    *security_version = 1;
    memset(key_id, 0x11, 8);
    return fake_verify_verdict;
}

void sep_csr_record_failed(void)
{
}

u32 sep_csr_event_type_for_component(const char *component)
{
    (void)component;
    return 0;
}

int sep_csr_record(u32 type, u32 verdict, const char *name, const void *data, size_t len)
{
    (void)type;
    (void)verdict;
    (void)name;
    (void)data;
    (void)len;
    return 0;
}

/* Minimal libfdt stubs so secboot_export_fdt() can be exercised with exact-sized heap props. */
static const void *fake_flavour_prop;
static int fake_flavour_len;
static char exported_stage1_flavour[32];
static bool exported_stage1_flavour_set;

int fdt_path_offset(const void *fdt, const char *path)
{
    (void)fdt;
    return !strcmp(path, "/chosen") ? 1 : -1;
}

int fdt_add_subnode(void *fdt, int parentoffset, const char *name)
{
    (void)fdt;
    (void)parentoffset;
    (void)name;
    return 2;
}

int fdt_subnode_offset(const void *fdt, int parentoffset, const char *name)
{
    (void)fdt;
    (void)parentoffset;
    (void)name;
    return 2;
}

int fdt_setprop(void *fdt, int nodeoffset, const char *name, const void *val, int len)
{
    (void)fdt;
    (void)nodeoffset;
    (void)name;
    (void)val;
    (void)len;
    return 0;
}

int fdt_setprop_u32(void *fdt, int nodeoffset, const char *name, u32 val)
{
    (void)fdt;
    (void)nodeoffset;
    (void)name;
    (void)val;
    return 0;
}

int fdt_setprop_string(void *fdt, int nodeoffset, const char *name, const char *val)
{
    (void)fdt;
    (void)nodeoffset;
    if (!strcmp(name, "stage1-flavour")) {
        size_t n = strlen(val);
        assert(n < sizeof(exported_stage1_flavour));
        memcpy(exported_stage1_flavour, val, n + 1);
        exported_stage1_flavour_set = true;
    }
    return 0;
}

const void *fdt_getprop(const void *fdt, int nodeoffset, const char *name, int *lenp)
{
    (void)fdt;
    (void)nodeoffset;
    if (!strcmp(name, "aurora,stage1-flavour") && fake_flavour_prop) {
        if (lenp)
            *lenp = fake_flavour_len;
        return fake_flavour_prop;
    }
    if (lenp)
        *lenp = 0;
    return NULL;
}

int fdt_delprop(void *fdt, int nodeoffset, const char *name)
{
    (void)fdt;
    (void)nodeoffset;
    (void)name;
    return 0;
}

static void fill_sig_header(u8 *buf, u32 record_size, u64 covered_len)
{
    memcpy(buf, "aura_sig", 8);
    memcpy(buf + 8, &record_size, 4);
    if (record_size >= 12 + 32)
        memcpy(buf + 12 + 24, &covered_len, 8);
}

#ifdef TEST_AUDIT
static void test_chain_enforces_payload_next(void)
{
    u32 rec_size = 0x100;
    u64 covered = 0x40;
    const char *tail = "boot=evil\nchainload=evil\nnvme.adopt=1\n";
    size_t tail_len = strlen(tail) + 1;
    u8 *buf = calloc(1, rec_size + covered + tail_len);
    assert(buf != NULL);

    fill_sig_header(buf, rec_size, covered);
    memcpy(buf + rec_size + covered, tail, tail_len);

    u8 *p = NULL;
    assert(secboot_check_payloads(buf, &p) == 0);
    assert(p == buf + rec_size);

    /* Stage 1 enforced: this audit Stage 2 must filter unsigned lines after covered_end. */
    secboot_note_chosen("chosen.aurora,measure-0=stage1;enforce;stage2;verified;0000");

    u8 *next = secboot_payload_next(p + covered);
    assert(next != NULL);
    assert(!strncmp((const char *)next, "nvme.adopt=1\n", strlen("nvme.adopt=1\n")));

    free(buf);
}

static void test_malformed_record_size_audit(void)
{
    u8 buf[32];
    u8 *next = buf;

    memset(buf, 0, sizeof(buf));
    fill_sig_header(buf, 0, 0);
    assert(secboot_check_payloads(buf, &next) == 0);
    assert(next == NULL);

    next = buf;
    fill_sig_header(buf, 8, 0);
    assert(secboot_check_payloads(buf, &next) == 0);
    assert(next == NULL);
}

static void test_export_fdt_unterminated_flavour(void)
{
    u8 dummy_dt[64];
    char *unterminated = malloc(3);
    char *valid = malloc(7);
    assert(unterminated != NULL && valid != NULL);
    memcpy(unterminated, "dev", 3);
    memcpy(valid, "secure", 7);

    /* Non-NUL-terminated property must not read past flen or export stage1-flavour. */
    exported_stage1_flavour_set = false;
    fake_flavour_prop = unterminated;
    fake_flavour_len = 3;
    secboot_export_fdt(dummy_dt);
    assert(!exported_stage1_flavour_set);

    /* Valid NUL-terminated property must be exported cleanly. */
    exported_stage1_flavour_set = false;
    fake_flavour_prop = valid;
    fake_flavour_len = 7;
    secboot_export_fdt(dummy_dt);
    assert(exported_stage1_flavour_set);
    assert(!strcmp(exported_stage1_flavour, "secure"));

    fake_flavour_prop = NULL;
    free(unterminated);
    free(valid);
}
#endif

#ifdef TEST_ENFORCE
static void test_short_tail_no_oob(void)
{
    u32 rec_size = 0x100;
    u64 covered = 0x40;
    static const u8 gzip_tail[4] = {0x1f, 0x8b, 0x08, 0x00};
    u8 *buf = calloc(1, rec_size + covered + sizeof(gzip_tail));
    assert(buf != NULL);

    fill_sig_header(buf, rec_size, covered);
    memcpy(buf + rec_size + covered, gzip_tail, sizeof(gzip_tail));

    u8 *p = NULL;
    assert(secboot_check_payloads(buf, &p) == 0);
    assert(p == buf + rec_size);
    assert(secboot_payload_next(p + covered) == NULL);
    free(buf);

    static const u8 short_text[2] = {'x', '\0'};
    buf = calloc(1, rec_size + covered + sizeof(short_text));
    assert(buf != NULL);
    fill_sig_header(buf, rec_size, covered);
    memcpy(buf + rec_size + covered, short_text, sizeof(short_text));
    assert(secboot_check_payloads(buf, &p) == 0);
    assert(secboot_payload_next(p + covered) == NULL);
    free(buf);

    /* Real DER IMG4 header after covered_end must still terminate cleanly at p. */
    static const u8 img4_tail[11] = {0x30, 0x83, 0x01, 0x02, 0x00, 0x16, 0x04, 'I', 'M', 'G', '4'};
    buf = calloc(1, rec_size + covered + sizeof(img4_tail));
    assert(buf != NULL);
    fill_sig_header(buf, rec_size, covered);
    memcpy(buf + rec_size + covered, img4_tail, sizeof(img4_tail));
    assert(secboot_check_payloads(buf, &p) == 0);
    assert(secboot_payload_next(p + covered) == p + covered);
    free(buf);
}
#endif

#ifdef TEST_OFF
static void test_malformed_record_size_off(void)
{
    u8 buf[32];
    u8 *next = buf;

    memset(buf, 0, sizeof(buf));
    fill_sig_header(buf, 0, 0);
    assert(secboot_check_payloads(buf, &next) == 0);
    assert(next == NULL);
}
#endif

int main(int argc, char **argv)
{
    assert(argc == 2);
#ifdef TEST_AUDIT
    if (!strcmp(argv[1], "chain_enforces_payload_next")) {
        test_chain_enforces_payload_next();
        return 0;
    }
    if (!strcmp(argv[1], "malformed_record_size_audit")) {
        test_malformed_record_size_audit();
        return 0;
    }
    if (!strcmp(argv[1], "export_fdt_unterminated_flavour")) {
        test_export_fdt_unterminated_flavour();
        return 0;
    }
#endif
#ifdef TEST_ENFORCE
    if (!strcmp(argv[1], "short_tail_no_oob")) {
        test_short_tail_no_oob();
        return 0;
    }
#endif
#ifdef TEST_OFF
    if (!strcmp(argv[1], "malformed_record_size_off")) {
        test_malformed_record_size_off();
        return 0;
    }
#endif
    fprintf(stderr, "unknown test case: %s\n", argv[1]);
    return 2;
}
