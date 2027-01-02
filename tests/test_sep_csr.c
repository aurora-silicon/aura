/* SPDX-License-Identifier: MIT */
/*
 * Host unit tests for Stage 2 SEP CSR measured boot & FDT handoff (src/sep_csr.c).
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adt.h"
#include "secboot.h"
#include "sep_csr.h"
#include "sep_xarm.h"

#include "libfdt/libfdt.h"

/* Host stand-ins for the target SHA-256 entry point (via src/sha256.c) and absent iBoot ADT. */
extern void sha256(const void *data, u64 len, u8 out[32]);

void aura_sha256(const void *data, size_t len, u8 out[32])
{
    sha256(data, len, out);
}

void *adt;

int adt_path_offset(const void *tree, const char *path)
{
    (void)tree;
    (void)path;
    abort();
}

const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    (void)tree;
    (void)node;
    (void)name;
    (void)len;
    abort();
}

int adt_get_property_count(const void *tree, int node)
{
    (void)tree;
    (void)node;
    abort();
}

int adt_first_property_offset(const void *tree, int node)
{
    return adt_get_property_count(tree, node);
}

int adt_next_property_offset(const void *tree, int node)
{
    return adt_get_property_count(tree, node);
}

static int failures;

static void check(int ok, const char *what)
{
    printf("%s %s\n", ok ? "ok" : "FAIL", what);
    if (!ok)
        failures++;
}

static void hex_to_bytes(const char *hex, u8 *out, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        unsigned int hi = 0, lo = 0;
        char c0 = hex[2 * i], c1 = hex[2 * i + 1];
        hi = (c0 >= '0' && c0 <= '9') ? (unsigned int)(c0 - '0') : (unsigned int)(c0 - 'a' + 10);
        lo = (c1 >= '0' && c1 <= '9') ? (unsigned int)(c1 - '0') : (unsigned int)(c1 - 'a' + 10);
        out[i] = (u8)((hi << 4) | lo);
    }
}

static u32 rd_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static u64 rd_le64(const u8 *p)
{
    return (u64)rd_le32(p) | ((u64)rd_le32(p + 4) << 32);
}

static void wr_le32(u8 *p, u32 v)
{
    p[0] = (u8)v;
    p[1] = (u8)(v >> 8);
    p[2] = (u8)(v >> 16);
    p[3] = (u8)(v >> 24);
}

/* ---- 1. Struct sizes, offsets, and canonical slot UUID ---- */

static void test_abi_and_uuid(void)
{
    static const u8 expected_uuid[16] = {
        0xeb, 0xf9, 0x55, 0xd9, 0xc5, 0x65, 0x5d, 0x26,
        0xa5, 0x9b, 0xab, 0xed, 0xaa, 0xfd, 0xcc, 0x7f,
    };
    check(sizeof(struct aurora_mbl_header) == 88, "sizeof(aurora_mbl_header) == 88");
    check(sizeof(struct aurora_mbl_entry) == 128, "sizeof(aurora_mbl_entry) == 128");
    check(memcmp(sep_csr_slot_uuid, expected_uuid, 16) == 0,
          "canonical UUIDv5(DNS, aurora.silicon.measured-boot.v1)");
}

/* ---- 2. FIPS 180-4 SHA-256 & SHA-384 vectors ---- */

static void test_hashes(void)
{
    u8 got256[32], exp256[32];

    /* SHA-256("") & SHA-256("abc") via aura_sha256 */
    aura_sha256("", 0, got256);
    hex_to_bytes("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855", exp256, 32);
    check(memcmp(got256, exp256, 32) == 0, "SHA-256 empty string");

    aura_sha256("abc", 3, got256);
    hex_to_bytes("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", exp256, 32);
    check(memcmp(got256, exp256, 32) == 0, "SHA-256(\"abc\")");

    /* SHA-384("") */
    u8 got384[48], exp384[48];
    sep_sha384("", 0, got384);
    hex_to_bytes("38b060a751ac96384cd9327eb1b1e36a21fdb71114be07434c0cc7bf63f6e1da"
                 "274edebfe76f65fbd51ad2f14898b95b",
                 exp384, 48);
    check(memcmp(got384, exp384, 48) == 0, "SHA-384 empty string");

    /* SHA-384("abc") */
    sep_sha384("abc", 3, got384);
    hex_to_bytes("cb00753f45a35e8bb5a03d699ac65007272c32ab0eded1631a8b605a43ff5bed"
                 "8086072ba1e7cc2358baeca134c825a7",
                 exp384, 48);
    check(memcmp(got384, exp384, 48) == 0, "SHA-384(\"abc\")");

    /* SHA-384 112-byte FIPS 180-4 multi-block vector, fed in irregular chunks */
    static const char msg112[] = "abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmn"
                                 "hijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu";
    struct sep_sha384_ctx c384;
    sep_sha384_init(&c384);
    sep_sha384_update(&c384, msg112, 13);
    sep_sha384_update(&c384, msg112 + 13, 64);
    sep_sha384_update(&c384, msg112 + 77, 35);
    sep_sha384_final(&c384, got384);
    hex_to_bytes("09330c33f71147e83d192fc782cd1b4753111b173b3b05d22fa08086e3b0f712"
                 "fcc7c71a557e2db966c3e9fa91746039",
                 exp384, 48);
    check(memcmp(got384, exp384, 48) == 0, "SHA-384 112-byte multi-block streamed");
}

/* Independent reference values from Python hashlib over bytes(range(n)). */
static void test_hash_boundaries(void)
{
    static const struct {
        size_t len;
        const char *sha256, *sha384;
    } vectors[] = {
        {55, "463eb28e72f82e0a96c0a4cc53690c571281131f672aa229e0d45ae59b598b59",
         "dcedb6b590edb4efa849c801e6b6490657a5c1e64f69269f5f63c9267f6223de24cea7aaa6b267d9bcecc1514"
         "7b6c875"},
        {56, "da2ae4d6b36748f2a318f23e7ab1dfdf45acdc9d049bd80e59de82a60895f562",
         "7b9132d597b8873ad55bbc30f18ed3f2c9f340e7de69fb5774056c71a06d9bc2b14137e9e1c68b6b645fed28b"
         "188249d"},
        {57, "2fe741af801cc238602ac0ec6a7b0c3a8a87c7fc7d7f02a3fe03d1c12eac4d8f",
         "0901b1e5b13fce000486bda64fbe45c79fce15f38a4ddd9335a521d98829d267abccd84284bef1ea3c2d4e468"
         "7c6d3b8"},
        {63, "29af2686fd53374a36b0846694cc342177e428d1647515f078784d69cdb9e488",
         "dd66b519f51a925814407a449c60b34c553d7652d41783ee903a810a4c9f833b8181c91c7f12283eacd6a5f8a"
         "2639ddf"},
        {64, "fdeab9acf3710362bd2658cdc9a29e8f9c757fcf9811603a8c447cd1d9151108",
         "9f2c9eb7116b3d7a4ba84a74a4d4eff8a5efcf54b6d7b662693c38577914c73a214766f0a175339bb0895a863"
         "824fc0a"},
        {65, "4bfd2c8b6f1eec7a2afeb48b934ee4b2694182027e6d0fc075074f2fabb31781",
         "14b0a9ffce149426bf5045ffc24c057451d2473186deb4f150117b855911a7641651fb1e15df406eb373d7115"
         "1c46f25"},
        {111, "60780e9451bdc43cf4530ffc95cbb0c4eb24dae2c39f55f334d679e076c08065",
         "f5f9fe110d809d34029de262a01b208356caec6e054c7f926b2591f6c9780579d4b59f5578c6f531a84f158a3"
         "3660cef"},
        {112, "09373f127d34e61dbbaa8bc4499c87074f2ddb10e1b465f506d7d70a15011979",
         "33ba080ec0ccb378e4e95fed3b26c23aa1a280476e007519ee47f60cd9c5c8a65d627259a9aa2fd33ca06d3c1"
         "4ee5548"},
        {113, "13aaa9b5fb739cdb0e2af99d9ac0a409390adc4d1cb9b41f1ef94f8552060e92",
         "f14fc73c4192759b70993dc35fbee193a60a98dbd1f8b2421afa253dec63015a0d6b75fb50f9f9a5f7fb8e724"
         "1540699"},
        {127, "92ca0fa6651ee2f97b884b7246a562fa71250fedefe5ebf270d31c546bfea976",
         "d5fcfe2fcf6b3ef375ede37c8123d9b78065fecc1d55197e2f7721e6e9a93d0ba4d7fd15f9b96dea2744df241"
         "41ba2ef"},
        {128, "471fb943aa23c511f6f72f8d1652d9c880cfa392ad80503120547703e56a2be5",
         "ca2385773319124534111a36d0581fc3f00815e907034b90cff9c3a861e126a741d5dfcff65a417b6d7296863"
         "ac0ec17"},
        {129, "5099c6a56203f9687f7d33f4bfdf576d31dc91f6b695ecea38b2770c87631135",
         "ef49ae5b9ad51433d00323528d81ea8d2e4d2b507dbd9f1cb84f952b66249a788b1c89fcdb77a0db9f1feb901"
         "d47fc73"},
    };
    u8 storage[130] ALIGNED(8);
    u8 *data = storage + 1;
    for (size_t i = 0; i < 129; i++)
        data[i] = i;
    for (size_t i = 0; i < sizeof(vectors) / sizeof(vectors[0]); i++) {
        size_t n = vectors[i].len;
        u8 expected256[32], expected384[48], got256[32], got384[48];
        hex_to_bytes(vectors[i].sha256, expected256, 32);
        hex_to_bytes(vectors[i].sha384, expected384, 48);
        aura_sha256(data, n, got256);
        check(!memcmp(got256, expected256, 32), "unaligned SHA-256 padding boundary");
        for (size_t chunk = 7; chunk <= 129; chunk += 122) {
            struct sep_sha384_ctx b;
            sep_sha384_init(&b);
            for (size_t off = 0; off < n; off += chunk) {
                size_t take = n - off < chunk ? n - off : chunk;
                sep_sha384_update(&b, data + off, take);
            }
            sep_sha384_final(&b, got384);
            check(!memcmp(got384, expected384, 48), "unaligned SHA-384 padding boundary");
        }
    }
}

static void test_incomplete_log(void)
{
    struct sep_csr_log log;
    u8 digest[48] = {0};
    const char *bad[] = {
        "",     NULL,     "\xff",
        "a\nb", "kernel", "0123456789012345678901234567890123456789012345678901234567891234"};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        sep_csr_log_init(&log);
        assert(!sep_csr_record_to(&log, 5, 0, "kernel", "K", 1));
        check(sep_csr_record_to(&log, 5, 0, bad[i], "K", 1) && log.record_failed &&
                  sep_csr_finalize_log(&log, 6, NULL, 0, NULL),
              "bad or duplicate label permanently invalidates the log");
    }
    sep_csr_log_init(&log);
    check(sep_csr_record_to(&log, 5, 0, "kernel", NULL, 5) && log.record_failed,
          "missing component data fails recording");
    sep_csr_log_init(&log);
    check(sep_csr_record_to(&log, 5, 0, "kernel", "K", (size_t)UINT32_MAX + 1) && log.record_failed,
          "oversize component rejected before hashing");
    sep_csr_log_init(&log);
    check(sep_csr_record_digest_to(&log, 5, 0, "kernel", (size_t)UINT32_MAX + 1, digest) &&
              log.record_failed,
          "oversize digest source length rejected");
    sep_csr_log_init(&log);
    for (size_t i = 0; i < AURORA_MBL_MAX_ENTRIES; i++) {
        char name[32];
        snprintf(name, sizeof(name), "component-%zu", i);
        assert(!sep_csr_record_to(&log, 5, 0, name, "K", 1));
    }
    check(sep_csr_record_to(&log, 5, 0, "extra", "K", 1) && log.record_failed &&
              sep_csr_finalize_log(&log, 6, NULL, 0, NULL),
          "overflow cannot seal a truncated log");
}

/* ---- 3. AURMBL01 event log serialization & streaming SHA-384 replay ---- */

static void test_mbl_serialization(const char *dump_path)
{
    struct sep_csr_log log;
    sep_csr_log_init(&log);

    /* Reject empty finalize */
    u8 buf[2048];
    size_t mbl_len = 0;
    check(sep_csr_finalize_log(&log, SEP_CSR_FLAG_RACHET_LOCK, buf, sizeof(buf), &mbl_len) != 0,
          "MBL rejects finalizing 0 entries");

    /* Record 4 components */
    static const char c0[] = "tbpm-stage1-bytes";
    static const char c1[] = "dummy-dtb-blob";
    static const char c2[] = "dummy-linux-image-bytes";
    static const char c3[] = "console=tty0 root=PARTUUID=1234";

    check(sep_csr_record_to(&log, AURORA_MBL_EVENT_STAGE1_INFO, 0, "stage1-info", c0,
                            sizeof(c0) - 1) == 0,
          "MBL record stage1-info");
    check(sep_csr_record_to(&log, AURORA_MBL_EVENT_DTB, 6, "dtb", c1, sizeof(c1) - 1) == 0,
          "MBL record dtb");
    check(sep_csr_record_to(&log, AURORA_MBL_EVENT_KERNEL, 0, "kernel", c2, sizeof(c2) - 1) == 0,
          "MBL record kernel");
    check(sep_csr_record_to(&log, AURORA_MBL_EVENT_CMDLINE, 6, "cmdline", c3, sizeof(c3) - 1) == 0,
          "MBL record cmdline");

    /* Reject invalid slot_flags (unlocked ratchet 0x02) and undersized output buffer */
    check(sep_csr_finalize_log(&log, SEP_CSR_FLAG_RACHET, buf, sizeof(buf), &mbl_len) != 0,
          "MBL rejects unlocked slot_flags 0x02");
    check(sep_csr_finalize_log(&log, SEP_CSR_FLAG_RACHET_LOCK, buf, 88 + 4 * 128 - 1, &mbl_len) !=
              0,
          "MBL rejects undersized buffer");

    check(sep_csr_finalize_log(&log, SEP_CSR_FLAG_RACHET_LOCK, buf, sizeof(buf), &mbl_len) == 0,
          "MBL finalize succeeds");
    check(mbl_len == 88 + 4 * 128, "MBL total_bytes == 88 + 4 * 128");
    check(sep_csr_record_to(&log, AURORA_MBL_EVENT_UKI, 0, "uki", c0, 1) != 0,
          "MBL rejects new record after finalize");

    /* Check binary header wire fields */
    check(memcmp(buf, "AURMBL01", 8) == 0, "MBL header magic == AURMBL01");
    check(rd_le32(buf + 8) == 1, "MBL header version == 1");
    check(rd_le32(buf + 12) == 4, "MBL header count == 4");
    check(rd_le32(buf + 16) == 0x06, "MBL header slot_flags == 0x06");
    check(rd_le32(buf + 20) == 88 + 4 * 128, "MBL header total_bytes");
    check(memcmp(buf + 24, sep_csr_slot_uuid, 16) == 0, "MBL header slot_uuid");

    /* Independently replay the binary buffer byte-for-byte */
    struct sep_sha384_ctx replay;
    sep_sha384_init(&replay);
    for (u32 i = 0; i < 4; i++) {
        const u8 *ent = buf + 88 + i * 128;
        u32 seq = rd_le32(ent + 0);
        u32 ev_type = rd_le32(ent + 4);
        u32 verdict = rd_le32(ent + 8);
        const u8 *comp_sha = ent + 16;
        const char *comp = (const char *)(ent + 64);
        size_t clen = strlen(comp);
        check(seq == i, "MBL entry seq monotonic");

        /* Verify NUL padding after component string */
        int pad_ok = (clen > 0 && clen < 64);
        for (size_t j = clen; j < 64; j++) {
            if (comp[j] != '\0')
                pad_ok = 0;
        }
        check(pad_ok, "MBL entry component NUL-padded");

        struct sep_sha384_ctx ev_ctx;
        u8 ev_hdr[8];
        wr_le32(ev_hdr, ev_type);
        wr_le32(ev_hdr + 4, verdict);
        sep_sha384_init(&ev_ctx);
        sep_sha384_update(&ev_ctx, "AURORA-MBL-V1\0", 14);
        sep_sha384_update(&ev_ctx, ev_hdr, 8);
        sep_sha384_update(&ev_ctx, comp, clen + 1);
        sep_sha384_update(&ev_ctx, comp_sha, 48);
        u8 ev_digest[48];
        sep_sha384_final(&ev_ctx, ev_digest);
        sep_sha384_update(&replay, ev_digest, 48);
    }
    u8 replayed_final[48];
    sep_sha384_final(&replay, replayed_final);
    check(memcmp(buf + 40, replayed_final, 48) == 0,
          "MBL header final_digest matches independent streaming SHA-384 replay");
    check(memcmp(log.final_digest, replayed_final, 48) == 0,
          "MBL struct final_digest matches binary header");

    /* Optional dump for cross-checking with Python verify_attestation.py */
    if (dump_path) {
        FILE *fp = fopen(dump_path, "wb");
        check(fp != NULL && fwrite(buf, 1, mbl_len, fp) == mbl_len, "MBL dump written");
        if (fp)
            fclose(fp);
    }

    /* Check component-to-event-type helper */
    check(sep_csr_event_type_for_component("dtb") == AURORA_MBL_EVENT_DTB, "map dtb");
    check(sep_csr_event_type_for_component("esp-dtb") == AURORA_MBL_EVENT_DTB, "map esp-dtb");
    check(sep_csr_event_type_for_component("kernel") == AURORA_MBL_EVENT_KERNEL, "map kernel");
    check(sep_csr_event_type_for_component("esp-initramfs") == AURORA_MBL_EVENT_INITRAMFS,
          "map esp-initramfs");
    check(sep_csr_event_type_for_component("u-boot") == AURORA_MBL_EVENT_UBOOT, "map u-boot");
    check(sep_csr_event_type_for_component("cmdline") == AURORA_MBL_EVENT_CMDLINE, "map cmdline");
    check(sep_csr_event_type_for_component("secboot-policy") == AURORA_MBL_EVENT_SECBOOT_POLICY,
          "map secboot-policy");
    check(sep_csr_event_type_for_component("uki") == AURORA_MBL_EVENT_UKI, "map uki");
}

/* ---- 4. DER + V1 OOL image + MAC + mailbox encoding vectors ---- */

static void test_sks_wire_encoding(void)
{
    u8 digest[48];
    for (size_t i = 0; i < 48; i++)
        digest[i] = (u8)(0xa0u + i);

    /* DER vector: flags = 0x06, 48-byte digest */
    u8 der[SEP_CSR_MAX_DER_LEN];
    size_t der_len = 0;
    check(sep_csr_build_der(sep_csr_slot_uuid, 0x06, digest, 48, der, sizeof(der), &der_len) == 0,
          "DER build flags=0x06 digest=48B");
    /* 2 + (2+16) + (2+1) + (2+48) = 73 bytes */
    check(der_len == 73, "DER len == 73");
    check(der[0] == 0x30 && der[1] == 71, "DER outer SEQUENCE header");
    check(der[2] == 0x04 && der[3] == 16 && memcmp(der + 4, sep_csr_slot_uuid, 16) == 0,
          "DER element 0 OCTET STRING uuid");
    check(der[20] == 0x02 && der[21] == 1 && der[22] == 0x06, "DER element 1 INTEGER 0x06");
    check(der[23] == 0x04 && der[24] == 48 && memcmp(der + 25, digest, 48) == 0,
          "DER element 2 OCTET STRING digest");

    /* DER minimal positive INTEGER boundary cases: 0x00, 0x80, 0x80000000 */
    check(sep_csr_build_der(sep_csr_slot_uuid, 0x00, digest, 0, der, sizeof(der), &der_len) == 0,
          "DER build flags=0x00 empty digest");
    check(der_len == 25 && der[20] == 0x02 && der[21] == 1 && der[22] == 0x00 && der[23] == 0x04 &&
              der[24] == 0x00,
          "DER INTEGER 0x00 and 0-byte digest");

    check(sep_csr_build_der(sep_csr_slot_uuid, 0x80, digest, 1, der, sizeof(der), &der_len) == 0,
          "DER build flags=0x80");
    check(der[20] == 0x02 && der[21] == 2 && der[22] == 0x00 && der[23] == 0x80,
          "DER INTEGER 0x80 leading 0x00 sign byte");

    check(sep_csr_build_der(sep_csr_slot_uuid, 0x80000000u, digest, 2, der, sizeof(der),
                            &der_len) == 0,
          "DER build flags=0x80000000");
    check(der[20] == 0x02 && der[21] == 5 && der[22] == 0x00 && der[23] == 0x80 &&
              der[24] == 0x00 && der[25] == 0x00 && der[26] == 0x00,
          "DER INTEGER 0x80000000 5-byte positive encoding");

    /* Reject > 48B digest */
    u8 big_digest[49] = {0};
    check(sep_csr_build_der(sep_csr_slot_uuid, 0x00, big_digest, 49, der, sizeof(der), &der_len) !=
              0,
          "DER rejects 49-byte digest");

    /* V1 OOL image for all 4 DER alignment remainders (0, 1, 2, 3) */
    for (size_t dlen = 45; dlen <= 48; dlen++) {
        check(sep_csr_build_der(sep_csr_slot_uuid, 0x06, digest, dlen, der, sizeof(der),
                                &der_len) == 0,
              "DER build alignment sweep");

        u8 img[SEP_CSR_MAX_IMAGE_LEN];
        size_t img_len = 0;
        u64 ts = 0x1122334455667788ULL;
        check(sep_csr_build_sks_image(ts, der, der_len, img, sizeof(img), &img_len) == 0,
              "V1 OOL image build");

        size_t expected_pad = (4u - (der_len & 3u)) & 3u;
        size_t expected_body = 0x18u + der_len + expected_pad;
        check(img_len == 0x54u + expected_body, "V1 OOL total length 4-byte aligned");
        check(rd_le32(img) == 0x50u, "V1 OOL header size == 0x50");

        const u8 *hdr = img + 4;
        const u8 *body = img + 0x54;
        check(rd_le32(hdr + 0x10) == 1u, "V1 header version == 1");
        check(rd_le64(hdr + 0x14) == ts, "V1 header timestamp_us");

        int hdr_zero_ok = 1;
        for (size_t i = 0x1c; i < 0x50; i++) {
            if (hdr[i] != 0)
                hdr_zero_ok = 0;
        }
        check(hdr_zero_ok, "V1 header reserved/trailer bytes zero");

        /* Body layout check */
        static const u8 expected_client_id_le[8] = {0x53, 0x4b, 0x53, 0x58, 0x55, 0x4e, 0x49, 0x4c};
        check(rd_le32(body + 0x00) == 0u, "SKS body +0x00 == 0");
        check(rd_le64(body + 0x04) == 0x4c494e5558534b53ULL, "SKS body client_id u64 value");
        check(memcmp(body + 0x04, expected_client_id_le, 8) == 0,
              "SKS body client_id LE wire bytes");
        check(rd_le32(body + 0x0c) == 0x12u, "SKS body generic_op == 0x12");
        check((s32)rd_le32(body + 0x10) == -1, "SKS body bag_handle == -1");
        check(rd_le32(body + 0x14) == (u32)der_len, "SKS body der_len");
        check(memcmp(body + 0x18, der, der_len) == 0, "SKS body der bytes");
        int pad_zero = 1;
        for (size_t i = 0; i < expected_pad; i++) {
            if (body[0x18 + der_len + i] != 0)
                pad_zero = 0;
        }
        check(pad_zero, "SKS body trailing pad bytes zero");

        /* Independent V1 MAC check over hdr[0x10..0x48] || body (excluding hdr[0x48..0x50]) */
        u8 mac_in[SEP_CSR_MAX_IMAGE_LEN];
        u8 mac[32];
        memcpy(mac_in, hdr + 0x10, 0x38);
        memcpy(mac_in + 0x38, body, expected_body);
        aura_sha256(mac_in, 0x38 + expected_body, mac);
        check(memcmp(hdr, mac, 16) == 0, "V1 header truncated SHA-256 MAC matches");
    }

    /* Mailbox 64-bit word encoding */
    check(sep_csr_sks_seq_wire(0) == 0x60u, "SKS seq counter 0 -> 0x60");
    check(sep_csr_sks_seq_wire(1) == 0x61u, "SKS seq counter 1 -> 0x61");
    check(sep_csr_sks_seq_wire(32) == 0x60u, "SKS seq counter 32 -> 0x60");
    check(sep_csr_encode_mbox(0x60u, 0x00b8u) == 0x00b8000000601a12ULL,
          "SKS mailbox word 0x12 | (0x1a<<8) | (0x60<<16) | (0x00b8<<48)");
    check(sep_csr_encode_mbox(0x7fu, 0x1234u) == 0x12340000007f1a12ULL,
          "SKS mailbox word vector 2");

    /* SHMEM registration word matches Linux proto.rs static_assert */
    check(sep_csr_encode_shmem_reg(0xBEE00000ULL, 0x40000u) == 0x000bee00004000feULL,
          "SET_SHMEM word matches Linux proto.rs vector");

    /* Response image parser */
    u8 resp[0x54 + 8];
    memset(resp, 0, sizeof(resp));
    wr_le32(resp, 0x50u);
    wr_le32(resp + 0x54, 0u);
    s32 st = -99;
    check(sep_csr_parse_sks_response(resp, sizeof(resp), &st) == 0 && st == 0,
          "SKS response parser status 0");
    wr_le32(resp + 0x54, (u32)-1);
    check(sep_csr_parse_sks_response(resp, sizeof(resp), &st) == 0 && st == -1,
          "SKS response parser status -1");
    check(sep_csr_parse_sks_response(resp, 3, &st) != 0, "SKS response parser rejects truncated");
}

/* ---- 5. SHMEM builder + Mock SEP transport ratchet/lock flow ---- */

static const u8 initial_eps[] = {0, 0x0e, 0x10, 0x13, 0x14, 0x15, 0x18};

static u64 discovery(u8 id, u8 type)
{
    return 0x43464700000000fdULL | ((u64)id << 32) | ((u64)id << 24) | ((u64)type << 16);
}

struct mock_sep {
    u64 now_us;
    u32 discovery_delay_us;
    bool serviced;
    bool reject_xarm;
    bool empty_reply;
    bool query_early;
    u32 ready_calls;
    bool timeout;
    size_t extra_configs;
    u8 sks_in[SEP_HANDOFF_SKS_SIZE];
    u8 sks_out[SEP_HANDOFF_SKS_SIZE];
    u64 rx_q[96];
    size_t rx_head;
    size_t rx_tail;
    u64 sent_msgs[32];
    size_t sent_cnt;
    u32 sks_calls;
    u32 seen_flags[8];
    struct sep_sha384_ctx ratchet_ctx;
    u8 latched_digest[48];
    bool locked;
    /* Cold SEP: answer TZ0 and SET_SHMEM as a SEP the boot loader did not start. */
    bool cold;
    int cold_fault;
};

enum {
    COLD_OK,
    COLD_STRAY_BEFORE_HANDOFF, /* accepted, as in Linux */
    COLD_NO_ACK2,
    COLD_UNKNOWN_BOOT_TYPE,
    COLD_IMG4_ACK_EARLY,
    COLD_ACK2_REPEATED,
    COLD_ACK1_AFTER_HANDOFF,
    COLD_SET_SHMEM_SEND_FAILS,
    COLD_FAULTS,
};
#define COLD_FIRST_FAULT COLD_NO_ACK2

static u64 boot_msg(u8 type)
{
    return (u64)SEP_CSR_EP_BOOT | ((u64)type << 16);
}

static void mock_push_rx(struct mock_sep *m, u64 msg0)
{
    assert(m->rx_tail < sizeof(m->rx_q) / sizeof(m->rx_q[0]));
    m->rx_q[m->rx_tail++] = msg0;
}

static int mock_send(void *ctx, u64 msg0, u32 msg1)
{
    (void)msg1;
    struct mock_sep *m = ctx;
    assert(m->sent_cnt < 32);
    m->sent_msgs[m->sent_cnt++] = msg0;

    u8 ep = (u8)(msg0 & 0xffu);
    if (ep == SEP_CSR_EP_BOOT) {
        assert(m->cold);
        if ((u8)(msg0 >> 16) != SEP_CSR_BOOT_TZ0)
            return 0; /* IMG4: acknowledged after SET_SHMEM */
        if (m->cold_fault == COLD_IMG4_ACK_EARLY) {
            mock_push_rx(m, boot_msg(SEP_CSR_BOOT_IMG4_ACK));
            return 0;
        }
        mock_push_rx(m, boot_msg(SEP_CSR_BOOT_TZ0_ACK1));
        if (m->cold_fault == COLD_STRAY_BEFORE_HANDOFF)
            mock_push_rx(m, discovery(0, 0));
        if (m->cold_fault == COLD_UNKNOWN_BOOT_TYPE)
            mock_push_rx(m, boot_msg(0x77));
        if (m->cold_fault != COLD_NO_ACK2)
            mock_push_rx(m, boot_msg(SEP_CSR_BOOT_TZ0_ACK2));
        return 0;
    }
    if (ep == SEP_CSR_EP_SHMEM) {
        if (m->cold) {
            assert((u8)(msg0 >> 16) == SEP_CSR_SET_SHMEM);
            /* A late ack is followed by the real one, so only rejecting it at once fails. */
            if (m->cold_fault == COLD_ACK2_REPEATED)
                mock_push_rx(m, boot_msg(SEP_CSR_BOOT_TZ0_ACK2));
            if (m->cold_fault == COLD_ACK1_AFTER_HANDOFF)
                mock_push_rx(m, boot_msg(SEP_CSR_BOOT_TZ0_ACK1));
            mock_push_rx(m, boot_msg(SEP_CSR_BOOT_IMG4_ACK));
        }
        for (size_t i = 0; i < m->extra_configs; i++)
            mock_push_rx(m, discovery(0, 1));
        for (size_t i = 0; i < sizeof(initial_eps); i++) {
            mock_push_rx(m, discovery(initial_eps[i], 0));
            mock_push_rx(m, discovery(initial_eps[i], 1));
        }
        /* The SEP can ask about protected data before its xARM buffers are registered. */
        if (m->query_early)
            mock_push_rx(m, (u64)SEP_CSR_EP_XARM | (0x41ULL << 8) |
                                ((u64)SEP_XARM_OP_QUERY_PROTECTED << 16));
        /* An ambiguous failure: the SEP got the table but the send reported an error. */
        return m->cold && m->cold_fault == COLD_SET_SHMEM_SEND_FAILS ? -1 : 0;
    }
    if (ep == SEP_CSR_EP_XARM)
        return 0;
    if (ep == SEP_CSR_EP_CONTROL) {
        u8 tag = (u8)((msg0 >> 8) & 0xffu);
        mock_push_rx(m, (u64)SEP_CSR_EP_CONTROL | ((u64)tag << 8) | (0x01ULL << 16));
        if ((u8)(msg0 >> 24) == SEP_CSR_EP_XARM && (u8)(msg0 >> 16) == 3)
            mock_push_rx(m, 0x00134213); /* op 0x13, tag 0x42 */
        return 0;
    }
    if (ep == SEP_CSR_EP_SKS) {
        u8 op = (u8)((msg0 >> 8) & 0xffu);
        u8 seq = (u8)((msg0 >> 16) & 0xffu);
        u16 ilen = (u16)(msg0 >> 48);
        assert(op == SEP_CSR_SKS_OP_GENERIC);
        assert(ilen >= 0x54 + 0x18);

        /* Parse DER flags & digest from sks_in */
        const u8 *body = m->sks_in + 0x54;
        assert(rd_le32(body + 0x0c) == SEP_CSR_SKS_SUBOP_SET_HASH);
        assert((s32)rd_le32(body + 0x10) == -1);
        const u8 *der = body + 0x18;
        assert(der[0] == 0x30 && der[2] == 0x04 && der[3] == 16);
        assert(der[20] == 0x02 && der[21] == 1);
        u8 fl = der[22];
        assert(der[23] == 0x04);
        u8 dlen = der[24];
        const u8 *dig = der + 25;

        s32 sks_status = 0;
        if (m->locked) {
            sks_status = -1;
        } else {
            assert(m->sks_calls < 8);
            m->seen_flags[m->sks_calls++] = fl;
            if (fl == SEP_CSR_FLAG_NONE) {
                assert(dlen == 48);
                memcpy(m->latched_digest, dig, 48);
                m->locked = true;
            } else if (fl & SEP_CSR_FLAG_RACHET) {
                sep_sha384_update(&m->ratchet_ctx, dig, dlen);
                if (fl & SEP_CSR_FLAG_RACHET_LOCKED) {
                    struct sep_sha384_ctx copy = m->ratchet_ctx;
                    sep_sha384_final(&copy, m->latched_digest);
                    m->locked = true;
                }
            }
        }

        memset(m->sks_out, 0, 0x54 + 8);
        wr_le32(m->sks_out, 0x50u);
        wr_le32(m->sks_out + 0x54, (u32)sks_status);
        u64 reply = (u64)SEP_CSR_EP_SKS | ((u64)(op | SEP_CSR_SKS_REPLY_BIT) << 8) |
                    ((u64)seq << 16) | ((u64)(0x54 + 8) << 48);
        mock_push_rx(m, m->empty_reply ? reply & 0xffffffffffffULL : reply);
        return 0;
    }
    return -1;
}

static int mock_recv(void *ctx, u64 *msg0, u32 *msg1, u32 timeout_us)
{
    struct mock_sep *m = ctx;
    if (!m->rx_head && m->discovery_delay_us) {
        if (timeout_us < m->discovery_delay_us)
            return -1;
        m->now_us += m->discovery_delay_us;
    }
    if (m->rx_head == m->rx_tail && m->serviced && m->now_us == m->discovery_delay_us &&
        !m->timeout && timeout_us >= 1770000) {
        m->now_us += 1770000;
        mock_push_rx(m, discovery(SEP_CSR_EP_SKS, 0));
        mock_push_rx(m, discovery(SEP_CSR_EP_SKS, 1));
    }
    if (m->rx_head >= m->rx_tail)
        return -1;
    *msg0 = m->rx_q[m->rx_head++];
    *msg1 = 0;
    return 0;
}

static u64 mock_now_us(void *ctx)
{
    return ((struct mock_sep *)ctx)->now_us;
}

static int mock_xarm(const struct sep_csr_transport *tp, const struct sep_csr_handoff *h, u64 msg0,
                     u32 msg1)
{
    struct mock_sep *m = tp->ctx;
    assert(msg0 == 0x00134213 && !msg1 && !m->serviced);
    assert(h->flags == (SEP_HANDOFF_FLAG_SHMEM_LIVE | SEP_HANDOFF_FLAG_XARM_OOL_LIVE));
    assert(h->discovered_endpoint_count == 7);
    assert(!memcmp(h->discovered_endpoints, initial_eps, 7));
    m->serviced = true;
    return m->reject_xarm ? -1 : 0;
}

static int mock_xarm_ready(const struct sep_csr_transport *tp, const struct sep_csr_handoff *h)
{
    struct mock_sep *m = tp->ctx;
    assert(h->flags == (SEP_HANDOFF_FLAG_SHMEM_LIVE | SEP_HANDOFF_FLAG_XARM_OOL_LIVE));
    m->ready_calls++;
    return 0;
}

#define SEP_PATH     "/soc/sep@3aa600000"
#define HANDOFF_PATH "/chosen/aurora,sep-handoff"

static void build_fixture(void *dt, int size, bool neo)
{
    /* Both hardware windows start at BIT(40) + 16 KiB. Exercise both property locations. */
    fdt64_t range[] = {cpu_to_fdt64(0x10000004000ULL), cpu_to_fdt64(0xffff0000)};
    fdt32_t iommus[] = {cpu_to_fdt32(3), 0};
    assert(!fdt_create(dt, size));
    assert(!fdt_finish_reservemap(dt));
    assert(!fdt_begin_node(dt, ""));
    assert(!fdt_property_u32(dt, "#address-cells", 2));
    assert(!fdt_property_u32(dt, "#size-cells", 2));
    assert(!fdt_begin_node(dt, "chosen"));
    assert(!fdt_end_node(dt));
    assert(!fdt_begin_node(dt, "aliases"));
    assert(!fdt_property_string(dt, "sep", SEP_PATH));
    assert(!fdt_end_node(dt));
    assert(!fdt_begin_node(dt, "reserved-memory"));
    assert(!fdt_property_u32(dt, "#address-cells", 2));
    assert(!fdt_property_u32(dt, "#size-cells", 2));
    assert(!fdt_property(dt, "ranges", "", 0));
    assert(!fdt_begin_node(dt, "sep-firmware"));
    assert(!fdt_property_u32(dt, "phandle", 1));
    assert(!fdt_end_node(dt));
    assert(!fdt_end_node(dt));
    assert(!fdt_begin_node(dt, "soc"));
    assert(!fdt_property_u32(dt, "#address-cells", 2));
    assert(!fdt_property_u32(dt, "#size-cells", 2));
    assert(!fdt_begin_node(dt, "sep@3aa600000"));
    assert(!fdt_property_string(dt, "compatible", "apple,sep"));
    assert(!fdt_property_u32(dt, "phandle", 2));
    assert(!fdt_property_u32(dt, "memory-region", 1));
    assert(!fdt_property_string(dt, "memory-region-names", "sepfw"));
    assert(!fdt_property(dt, "iommus", iommus, sizeof(iommus)));
    assert(!fdt_property_u32(dt, "aurora,sep-handoff-version", 1));
    if (!neo)
        assert(!fdt_property(dt, "apple,dma-range", range, sizeof(range)));
    assert(!fdt_end_node(dt));
    assert(!fdt_begin_node(dt, "iommu"));
    assert(!fdt_property_u32(dt, "phandle", 3));
    if (neo)
        assert(!fdt_property(dt, "apple,dma-range", range, sizeof(range)));
    assert(!fdt_property_u64(dt, "apple,dma-offset", 0));
    assert(!fdt_end_node(dt));
    assert(!fdt_end_node(dt));
    assert(!fdt_end_node(dt));
    assert(!fdt_finish(dt));
    assert(!fdt_open_into(dt, dt, size));
}

static void test_secboot_import(void)
{
    static const char prior[] = "stage1;enforce;next-stage;verified;0123456789abcdef;7;"
                                "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
    u8 dt[16384] ALIGNED(8);
    build_fixture(dt, sizeof(dt), false);
    int chosen = fdt_path_offset(dt, "/chosen");
    assert(!fdt_setprop_string(dt, chosen, "aurora,measure-0", prior));
    assert(!fdt_setprop_string(dt, chosen, "bootargs", "quiet"));
    sep_csr_reset();
    secboot_measure("initramfs", "cpio", 4, SECBOOT_MEASURED);
    secboot_export_fdt(dt);
    const struct sep_csr_log *log = sep_csr_get_log();
    assert(!log->record_failed && log->count == 4);
    const struct aurora_mbl_entry *entries = log->entries;
    check(entries[0].event_type == AURORA_MBL_EVENT_INITRAMFS && entries[0].data_len == 4,
          "embedded initramfs measurement");
    u8 digest[48];
    sep_sha384(prior, sizeof(prior) - 1, digest);
    check(entries[1].event_type == AURORA_MBL_EVENT_STAGE2 &&
              entries[1].verdict == SECBOOT_VERIFIED &&
              !strcmp(entries[1].component, "prev-stage-0") &&
              entries[1].data_len == sizeof(prior) - 1 &&
              !memcmp(entries[1].component_sha384, digest, sizeof(digest)),
          "import binds the exact previous-stage evidence and verdict");
    check(entries[2].event_type == AURORA_MBL_EVENT_SECBOOT_POLICY &&
              entries[3].event_type == AURORA_MBL_EVENT_CMDLINE && entries[3].data_len == 5,
          "policy and command line follow previous-stage measurement");
    chosen = fdt_path_offset(dt, "/chosen");
    check(!fdt_getprop(dt, chosen, "aurora,measure-0", NULL) &&
              fdt_path_offset(dt, "/chosen/aurora,boot-security/measurement@0") >= 0,
          "previous-stage record also reaches boot-security");
    build_fixture(dt, sizeof(dt), false);
    chosen = fdt_path_offset(dt, "/chosen");
    assert(!fdt_setprop_string(dt, chosen, "aurora,measure-0", "truncated"));
    sep_csr_reset();
    secboot_export_fdt(dt);
    check(sep_csr_get_log()->record_failed, "malformed previous-stage evidence prevents sealing");
    sep_csr_reset();
    secboot_measure("kernel", "x", (size_t)UINT32_MAX + 1, SECBOOT_MEASURED);
    check(sep_csr_get_log()->record_failed, "secboot rejects oversized data before SHA-256");
    sep_csr_reset();
    for (int i = 0; i < 12; i++) {
        char name[16];
        snprintf(name, sizeof(name), "boot-%u", (unsigned)i);
        secboot_measure(name, "x", 1, SECBOOT_MEASURED);
    }
    check(sep_csr_get_log()->record_failed, "boot-security log overflow prevents sealing");
    /* Policy-off build always yields SECBOOT_MEASURED; verified vs measured differ in CSR. */
    check(secboot_payload_verdict(prior, sizeof(prior) - 1) == SECBOOT_MEASURED,
          "policy-off secboot_payload_verdict returns SECBOOT_MEASURED");
    struct sep_csr_log log_v, log_m;
    u8 wire_v[AURORA_MBL_HEADER_SIZE + 2 * AURORA_MBL_ENTRY_SIZE];
    u8 wire_m[AURORA_MBL_HEADER_SIZE + 2 * AURORA_MBL_ENTRY_SIZE];
    size_t len_v = 0, len_m = 0;
    sep_csr_log_init(&log_v);
    sep_csr_log_init(&log_m);
    check(!sep_csr_record_to(&log_v, AURORA_MBL_EVENT_DTB, SECBOOT_VERIFIED, "dtb", "fdt", 3) &&
              !sep_csr_record_to(&log_v, AURORA_MBL_EVENT_KERNEL, SECBOOT_VERIFIED, "kernel",
                                 "uboot", 5) &&
              !sep_csr_finalize_log(&log_v, SEP_CSR_FLAG_RACHET_LOCK, wire_v, sizeof(wire_v),
                                    &len_v),
          "verified payload log finalizes cleanly");
    check(!sep_csr_record_to(&log_m, AURORA_MBL_EVENT_DTB, SECBOOT_MEASURED, "dtb", "fdt", 3) &&
              !sep_csr_record_to(&log_m, AURORA_MBL_EVENT_KERNEL, SECBOOT_MEASURED, "kernel",
                                 "uboot", 5) &&
              !sep_csr_finalize_log(&log_m, SEP_CSR_FLAG_RACHET_LOCK, wire_m, sizeof(wire_m),
                                    &len_m),
          "measured payload log finalizes cleanly");
    check(rd_le32(wire_v + AURORA_MBL_HEADER_SIZE + 8) == SECBOOT_VERIFIED &&
              rd_le32(wire_v + AURORA_MBL_HEADER_SIZE + AURORA_MBL_ENTRY_SIZE + 8) ==
                  SECBOOT_VERIFIED &&
              rd_le32(wire_m + AURORA_MBL_HEADER_SIZE + 8) == SECBOOT_MEASURED &&
              memcmp(log_v.final_digest, log_m.final_digest, SEP_CSR_DIGEST_LEN) != 0,
          "SEP log binds VERIFIED (0) distinctly from MEASURED (6) into final CSR digest");
}

static void test_os_identity_file(void)
{
    static const char good[] = "01234567-89ab-cdef-0123-456789abcdef";
    static const u8 want[16] = {0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef,
                                0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef};
    u8 uuid[16];
    bool found = true;

    memset(uuid, 0xee, sizeof(uuid));
    check(!sep_csr_os_identity_file(NULL, 0, uuid, &found) && !found, "no ESP identity file");
    check(uuid[0] == 0xee, "no file leaves the identity alone");

    check(!sep_csr_os_identity_file(good, 36, uuid, &found) && found && !memcmp(uuid, want, 16),
          "ESP identity without a newline");
    char nl[37];
    memcpy(nl, good, 36);
    nl[36] = '\n';
    found = false;
    check(!sep_csr_os_identity_file(nl, 37, uuid, &found) && found && !memcmp(uuid, want, 16),
          "ESP identity with one newline");

    char bad[40];
    static const size_t lens[] = {0, 1, 35, 38};
    for (size_t i = 0; i < sizeof(lens) / sizeof(lens[0]); i++) {
        memset(bad, 'a', sizeof(bad));
        memcpy(bad, good, lens[i] < 36 ? lens[i] : 36);
        if (lens[i] > 36)
            bad[36] = '\n', bad[37] = '\n';
        found = true;
        check(sep_csr_os_identity_file(bad, lens[i], uuid, &found) == -1 && !found,
              "ESP identity of the wrong length is malformed");
    }
    memcpy(bad, good, 36);
    bad[36] = '\r';
    bad[37] = '\n';
    check(sep_csr_os_identity_file(bad, 38, uuid, &found) == -1, "CRLF is malformed");
    memcpy(bad, good, 36);
    bad[8] = 'x';
    check(sep_csr_os_identity_file(bad, 36, uuid, &found) == -1, "non-hex is malformed");
    memcpy(bad, good, 36);
    bad[8] = '0';
    check(sep_csr_os_identity_file(bad, 36, uuid, &found) == -1, "missing dash is malformed");
    memcpy(bad, good, 36);
    bad[20] = '\0';
    check(sep_csr_os_identity_file(bad, 36, uuid, &found) == -1, "embedded NUL is malformed");
}

static void test_attach_kernel_gate(void)
{
    u8 dt[16384] ALIGNED(8);
    build_fixture(dt, sizeof(dt), false);
    int chosen = fdt_path_offset(dt, "/chosen");
    int sep = fdt_node_offset_by_compatible(dt, -1, "apple,sep");
    assert(sep >= 0 && !fdt_delprop(dt, sep, "aurora,sep-handoff-version"));
    sep_csr_reset();
    assert(!sep_csr_record(AURORA_MBL_EVENT_INITRAMFS, 6, "initramfs", "test", 4));
    assert(fdt_add_subnode(dt, chosen, "aurora,sep-handoff") >= 0);
    check(!sep_csr_stage2_finish(dt) && fdt_path_offset(dt, HANDOFF_PATH) == -FDT_ERR_NOTFOUND,
          "pre-handoff kernel DT: no attach, boot continues, stale handoff removed");
    sep_csr_record_failed();
    check(!sep_csr_stage2_finish(dt),
          "pre-handoff kernel DT: no seal, so an incomplete log does not block boot");
    assert(!fdt_setprop_empty(dt, chosen, "aurora,sep-csr-required"));
    check(sep_csr_stage2_finish(dt),
          "required policy fails closed when the kernel cannot take the handoff");
    assert(!fdt_delprop(dt, chosen, "aurora,sep-csr-required"));
    /* Stage 2 configuration in /chosen cannot stand in for the kernel's own declaration. */
    assert(!fdt_setprop_u32(dt, chosen, "aurora,sep-handoff-version", 1));
    assert(!fdt_setprop_string(dt, chosen, "aurora,sep-csr-attach", "ro"));
    sep_csr_reset();
    assert(!sep_csr_record(AURORA_MBL_EVENT_INITRAMFS, 6, "initramfs", "test", 4));
    sep_csr_record_failed();
    check(!sep_csr_stage2_finish(dt), "/chosen cannot assert kernel handoff support");
    sep = fdt_node_offset_by_compatible(dt, -1, "apple,sep"); /* offsets move on writes */
    assert(!fdt_setprop_u32(dt, sep, "aurora,sep-handoff-version", 0));
    check(!sep_csr_stage2_finish(dt), "handoff version 0 is not support");
    sep = fdt_node_offset_by_compatible(dt, -1, "apple,sep"); /* offsets move on writes */
    assert(!fdt_setprop_empty(dt, sep, "aurora,sep-handoff-version"));
    check(!sep_csr_stage2_finish(dt), "malformed handoff version is not support");
    sep = fdt_node_offset_by_compatible(dt, -1, "apple,sep"); /* offsets move on writes */
    assert(!fdt_setprop_u32(dt, sep, "aurora,sep-handoff-version", 2));
    check(sep_csr_stage2_finish(dt), "newer kernel version still takes the v1 handoff path (fails "
                                     "closed here on the incomplete log)");
}

static void test_attach_policy(void)
{
    u8 dt[16384] ALIGNED(8);
    build_fixture(dt, sizeof(dt), false);
    int chosen = fdt_path_offset(dt, "/chosen");
    sep_csr_reset();
    assert(!sep_csr_record(AURORA_MBL_EVENT_INITRAMFS, 6, "initramfs", "test", 4));
    check(!sep_csr_stage2_finish(dt) && fdt_path_offset(dt, HANDOFF_PATH) == -FDT_ERR_NOTFOUND,
          "default boot omits SEP handoff");
    assert(fdt_add_subnode(dt, chosen, "aurora,sep-csr-xarm") >= 0);
    check(!sep_csr_stage2_finish(dt) &&
              fdt_path_offset(dt, "/chosen/aurora,sep-csr-xarm") == -FDT_ERR_NOTFOUND,
          "a supplied xART log is removed");
    assert(fdt_add_subnode(dt, chosen, "aurora,sep-handoff") >= 0);
    assert(!fdt_setprop_string(dt, chosen, "aurora,sep-csr-attach", "ro"));
    check(!sep_csr_stage2_finish(dt) && fdt_path_offset(dt, HANDOFF_PATH) == -FDT_ERR_NOTFOUND,
          "optional attach without xART removes stale handoff");
    assert(!fdt_delprop(dt, chosen, "aurora,sep-csr-attach"));
    assert(!fdt_setprop_empty(dt, chosen, "aurora,sep-csr-required"));
    check(sep_csr_stage2_finish(dt) && fdt_path_offset(dt, HANDOFF_PATH) == -FDT_ERR_NOTFOUND,
          "required alone fails closed when xART unavailable");
    sep_csr_reset();
    check(sep_csr_stage2_finish(dt), "required mode rejects missing log");
    assert(!fdt_delprop(dt, chosen, "aurora,sep-csr-required"));
    assert(!fdt_setprop_empty(dt, chosen, "aurora,sep-csr-attach"));
    sep_csr_record_failed();
    check(sep_csr_stage2_finish(dt), "incomplete global log fails closed");
    /* Measured boot is always on: legacy opt-out properties are ignored and still fail closed. */
    assert(fdt_add_subnode(dt, chosen, "aurora,sep-handoff") >= 0);
    assert(!fdt_setprop_empty(dt, chosen, "aurora,no-sep-csr"));
    check(sep_csr_stage2_finish(dt) && fdt_path_offset(dt, HANDOFF_PATH) == -FDT_ERR_NOTFOUND,
          "aurora,no-sep-csr cannot opt out and still strips stale handoff");
    assert(!fdt_delprop(dt, chosen, "aurora,no-sep-csr"));
    assert(!fdt_setprop_string(dt, chosen, "aurora,sep-csr", "0"));
    check(sep_csr_stage2_finish(dt), "aurora,sep-csr=0 cannot opt out");
    assert(!fdt_delprop(dt, chosen, "aurora,sep-csr"));
    assert(!fdt_setprop_string(dt, chosen, "aurora,sep-csr-attach", "off"));
    check(sep_csr_stage2_finish(dt), "aurora,sep-csr-attach=off cannot opt out");
    assert(!fdt_delprop(dt, chosen, "aurora,sep-csr-attach"));
    sep_csr_reset();

    int sep = fdt_path_offset(dt, SEP_PATH);
    u64 base, offset;
    assert(!fdt_delprop(dt, sep, "apple,dma-range"));
    check(!sep_csr_dma_window(dt, &base, &offset) && base == 0x10000004000ULL && !offset,
          "absent window uses the common SEP aperture");
    fdt64_t range[] = {cpu_to_fdt64(0x8000), cpu_to_fdt64(0x80000)};
    assert(!fdt_setprop(dt, sep, "apple,dma-range", range, sizeof(range)));
    assert(!fdt_setprop_u64(dt, sep, "apple,dma-offset", 1ULL << 40));
    check(!sep_csr_dma_window(dt, &base, &offset) && base == 0x8000 && offset == 1ULL << 40,
          "DART alias offset kept separate from SEP-visible IOVA");
    range[1] = cpu_to_fdt64(0x4000);
    assert(!fdt_setprop(dt, sep, "apple,dma-range", range, sizeof(range)));
    check(sep_csr_dma_window(dt, &base, &offset), "too-small DMA window refused");
    assert(!fdt_setprop_u64(dt, sep, "apple,dma-range", 0));
    check(sep_csr_dma_window(dt, &base, &offset), "malformed DMA range refused");
}

static void test_fdt(struct sep_csr_handoff h, const struct sep_csr_log *log, bool neo)
{
    u8 fdt_buf[16384] ALIGNED(8);
    build_fixture(fdt_buf, sizeof(fdt_buf), neo);
    u64 base, offset;
    check(!sep_csr_dma_window(fdt_buf, &base, &offset) && base == 0x10000004000ULL && !offset,
          neo ? "Neo DART DMA aperture" : "M4 SEP DMA aperture");
    struct sep_csr_handoff invalid = h;
    invalid.flags = 0;
    check(sep_csr_export_fdt(fdt_buf, &invalid), "unattached handoff refused");
    invalid.flags = h.flags | 0x10;
    check(sep_csr_export_fdt(fdt_buf, &invalid), "unknown live flags refused");
    invalid = h;
    invalid.discovered_endpoint_count = 0;
    check(sep_csr_export_fdt(fdt_buf, &invalid), "empty discovery refused");
    invalid = h;
    invalid.csr_slot_flags = 2;
    check(sep_csr_export_fdt(fdt_buf, &invalid), "unlocked slot refused");
    invalid.csr_slot_flags = 0x86;
    check(sep_csr_export_fdt(fdt_buf, &invalid), "unknown slot flags refused");
    check(fdt_path_offset(fdt_buf, HANDOFF_PATH) == -FDT_ERR_NOTFOUND, "no invalid handoff");
    assert(!sep_csr_export_fdt(fdt_buf, &h));
    check(!fdt_check_full(fdt_buf, fdt_totalsize(fdt_buf)), "FDT valid after export");
    int sep = fdt_path_offset(fdt_buf, SEP_PATH);
    int plen;
    const fdt32_t *refs = fdt_getprop(fdt_buf, sep, "memory-region", &plen);
    assert(refs && plen == 24 && fdt32_ld(refs) == 1);
    check(fdt_node_offset_by_phandle(fdt_buf, 1) ==
              fdt_path_offset(fdt_buf, "/reserved-memory/sep-firmware"),
          "original firmware phandle stays first");
    check(fdt_stringlist_count(fdt_buf, sep, "memory-region-names") == 6 &&
              !strcmp(fdt_stringlist_get(fdt_buf, sep, "memory-region-names", 0, NULL), "sepfw"),
          "sepfw name preserved alongside five DMA buffer names");
    const char *names[] = {"shmem", "xarm-in", "xarm-out", "sks-in", "sks-out", "mbl"};
    const u64 sizes[] = {0x40000, 0x8000, 0x8000, 0x8000, 0x8000, 0x4000};
    u64 pa = 0x880000000ULL;
    for (size_t i = 0; i < 6; i++) {
        char path[96];
        snprintf(path, sizeof(path), "/reserved-memory/aurora-sep-%s@%llx", names[i],
                 (unsigned long long)pa);
        int node = fdt_path_offset(fdt_buf, path);
        assert(node >= 0);
        const fdt64_t *reg = fdt_getprop(fdt_buf, node, "reg", &plen);
        check(reg && plen == 16 && fdt64_ld(reg) == pa && fdt64_ld(reg + 1) == sizes[i] &&
                  fdt_getprop(fdt_buf, node, "no-map", NULL),
              path);
        const fdt32_t *iommu = fdt_getprop(fdt_buf, node, "iommu-addresses", &plen);
        if (i < 5) {
            check(fdt_node_offset_by_phandle(fdt_buf, fdt32_ld(refs + i + 1)) == node,
                  "memory-region references DMA buffer in order");
            check(iommu && plen == 20 && fdt32_ld(iommu) == 2 &&
                      fdt32_ld(iommu + 1) == base >> 32 && fdt32_ld(iommu + 2) == (u32)base &&
                      !fdt32_ld(iommu + 3) && fdt32_ld(iommu + 4) == sizes[i],
                  "iommu-addresses maps SEP phandle, IOVA and size");
        } else {
            check(!iommu && !fdt_get_phandle(fdt_buf, node), "MBL is outside the SEP DMA set");
        }
        base += sizes[i];
        pa += sizes[i];
    }
    /* Check all 23 properties of the handoff. */
    int hnode = fdt_path_offset(fdt_buf, "/chosen/aurora,sep-handoff");
    check(hnode >= 0, "FDT /chosen/aurora,sep-handoff present");

    const fdt32_t *p32;
    const fdt64_t *p64;
    const u8 *pb;

    p32 = fdt_getprop(fdt_buf, hnode, "version", &plen);
    check(p32 && plen == 4 && fdt32_ld(p32) == 1, "FDT version == 1");

    p32 = fdt_getprop(fdt_buf, hnode, "flags", &plen);
    check(p32 && plen == 4 && fdt32_ld(p32) == 0x0fu, "FDT flags == 0x0f");

    p64 = fdt_getprop(fdt_buf, hnode, "shmem-pa", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.shmem_pa, "FDT shmem-pa");
    p64 = fdt_getprop(fdt_buf, hnode, "shmem-iova", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.shmem_iova, "FDT shmem-iova");
    p32 = fdt_getprop(fdt_buf, hnode, "shmem-size", &plen);
    check(p32 && plen == 4 && fdt32_ld(p32) == h.shmem_size, "FDT shmem-size");

    p64 = fdt_getprop(fdt_buf, hnode, "xarm-in-pa", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.xarm_in_pa, "FDT xarm-in-pa");
    p64 = fdt_getprop(fdt_buf, hnode, "xarm-in-iova", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.xarm_in_iova, "FDT xarm-in-iova");
    p64 = fdt_getprop(fdt_buf, hnode, "xarm-out-pa", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.xarm_out_pa, "FDT xarm-out-pa");
    p64 = fdt_getprop(fdt_buf, hnode, "xarm-out-iova", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.xarm_out_iova, "FDT xarm-out-iova");
    p32 = fdt_getprop(fdt_buf, hnode, "xarm-size", &plen);
    check(p32 && plen == 4 && fdt32_ld(p32) == h.xarm_size, "FDT xarm-size");

    p64 = fdt_getprop(fdt_buf, hnode, "sks-in-pa", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.sks_in_pa, "FDT sks-in-pa");
    p64 = fdt_getprop(fdt_buf, hnode, "sks-in-iova", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.sks_in_iova, "FDT sks-in-iova");
    p64 = fdt_getprop(fdt_buf, hnode, "sks-out-pa", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.sks_out_pa, "FDT sks-out-pa");
    p64 = fdt_getprop(fdt_buf, hnode, "sks-out-iova", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.sks_out_iova, "FDT sks-out-iova");
    p32 = fdt_getprop(fdt_buf, hnode, "sks-size", &plen);
    check(p32 && plen == 4 && fdt32_ld(p32) == h.sks_size, "FDT sks-size");

    pb = fdt_getprop(fdt_buf, hnode, "discovered-endpoints", &plen);
    check(pb && plen == 8 && !memcmp(pb, initial_eps, 7) && pb[7] == 0x12,
          "FDT discovered-endpoints");
    p64 = fdt_getprop(fdt_buf, hnode, "discovered-messages", &plen);
    assert(p64 && plen == 16 * 8);
    for (u32 i = 0; i < 16; i++) {
        u8 id = i < 14 ? initial_eps[i / 2] : SEP_CSR_EP_SKS;
        check(fdt64_ld(p64 + i) == discovery(id, i % 2), "big-endian raw discovery msg0");
    }

    p32 = fdt_getprop(fdt_buf, hnode, "sks-seq", &plen);
    check(p32 && plen == 4 && fdt32_ld(p32) == 3, "FDT sks-seq == 3");

    p64 = fdt_getprop(fdt_buf, hnode, "mbl-pa", &plen);
    check(p64 && plen == 8 && fdt64_ld(p64) == h.mbl_pa, "FDT mbl-pa");
    p32 = fdt_getprop(fdt_buf, hnode, "mbl-size", &plen);
    check(p32 && plen == 4 && fdt32_ld(p32) == h.mbl_size, "FDT mbl-size");

    pb = fdt_getprop(fdt_buf, hnode, "csr-slot-uuid", &plen);
    check(pb && plen == 16 && memcmp(pb, sep_csr_slot_uuid, 16) == 0, "FDT csr-slot-uuid");
    p32 = fdt_getprop(fdt_buf, hnode, "csr-slot-flags", &plen);
    check(p32 && plen == 4 && fdt32_ld(p32) == 0x06u, "FDT csr-slot-flags == 0x06");
    pb = fdt_getprop(fdt_buf, hnode, "csr-digest", &plen);
    check(pb && plen == 48 && memcmp(pb, log->final_digest, 48) == 0, "FDT csr-digest");
}

static void test_shmem_and_mock_attach(void)
{
    /* Test shmem table layout matches shmem.rs */
    u8 *shm = calloc(1, SEP_HANDOFF_SHMEM_SIZE_DEFAULT);
    assert(shm != NULL);
    static const u8 fake_opla[32] = {0x30, 0x1e, 0x01};
    static const u8 fake_ipis[48] = {0x30, 0x2e, 0x02};
    check(sep_csr_build_shmem(shm, SEP_HANDOFF_SHMEM_SIZE_DEFAULT, "CINP", fake_opla,
                              sizeof(fake_opla), fake_ipis, sizeof(fake_ipis)) == 0,
          "shmem build succeeds");
    check(memcmp(shm + 0, "CINP", 4) == 0 && rd_le32(shm + 4) == 0x8000u &&
              rd_le64(shm + 8) == 0x4000ULL,
          "shmem entry 0 CINP");
    check(memcmp(shm + 16, "OPLA", 4) == 0 && rd_le32(shm + 20) == 0x4000u &&
              rd_le64(shm + 24) == 0xc000ULL,
          "shmem entry 1 OPLA");
    check(memcmp(shm + 32, "IPIS", 4) == 0 && rd_le32(shm + 36) == 0x4000u &&
              rd_le64(shm + 40) == 0x10000ULL,
          "shmem entry 2 IPIS");
    check(memcmp(shm + 48, "llun", 4) == 0 && rd_le32(shm + 52) == 0u && rd_le64(shm + 56) == 0ULL,
          "shmem entry 3 llun terminator");
    check(rd_le32(shm + 0xc000) == sizeof(fake_opla) &&
              memcmp(shm + 0xc004, fake_opla, sizeof(fake_opla)) == 0,
          "shmem OPLA payload matches");
    check(rd_le32(shm + 0x10000) == sizeof(fake_ipis) &&
              memcmp(shm + 0x10004, fake_ipis, sizeof(fake_ipis)) == 0,
          "shmem IPIS payload matches");
    free(shm);

    /* Test full ratchet + lock flow over mock SEP */
    struct sep_csr_log log;
    sep_csr_log_init(&log);
    check(sep_csr_record_to(&log, AURORA_MBL_EVENT_DTB, 6, "dtb", "dtb-v1", 6) == 0,
          "mock record dtb");
    check(sep_csr_record_to(&log, AURORA_MBL_EVENT_KERNEL, 0, "kernel", "kern-v1", 7) == 0,
          "mock record kernel");
    check(sep_csr_record_to(&log, AURORA_MBL_EVENT_CMDLINE, 6, "cmdline", "quiet", 5) == 0,
          "mock record cmdline");
    u8 mbl_bin[1024];
    size_t mbl_len = 0;
    check(sep_csr_finalize_log(&log, SEP_CSR_FLAG_RACHET_LOCK, mbl_bin, sizeof(mbl_bin),
                               &mbl_len) == 0,
          "mock finalize ratchet log");

    struct mock_sep *mock = calloc(1, sizeof(*mock));
    assert(mock != NULL);
    sep_sha384_init(&mock->ratchet_ctx);

    struct sep_csr_transport tp = {
        .ctx = mock,
        .send_msg = mock_send,
        .recv_msg = mock_recv,
        .now_us = mock_now_us,
    };

    struct sep_csr_handoff h;
    sep_csr_layout_region(&h, 0x880000000ULL, SEP_HANDOFF_DEFAULT_IOVA_BASE, 0);
    h.mbl_size = (u32)mbl_len;
    check(sep_csr_attach_and_lock(&tp, &h, &log, mock->sks_in, mock->sks_out) && !mock->sent_cnt &&
              !h.flags,
          "missing xART provider refuses before SET_SHMEM");
    tp.xarm_service = mock_xarm;
    tp.xarm_ready = mock_xarm_ready;
    /* Warm discovery can exceed two seconds. The DT budget can shorten or extend it. */
    u64 timeout_dt[512];
    build_fixture(timeout_dt, sizeof(timeout_dt), false);
    int sep_node = fdt_path_offset(timeout_dt, SEP_PATH);
    const struct {
        u32 budget_ms, delay_us;
        bool expires;
    } cases[] = {
        {0, 3000000, false}, /* property absent */
        {2500, 3000000, true},
        {6000, 5500000, false},
        {60001, 5500000, true}, /* invalid override falls back to five seconds */
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        struct sep_csr_handoff warm = h;
        if (cases[i].budget_ms)
            assert(!fdt_setprop_u32(timeout_dt, sep_node, "apple,sep-boot-timeout-ms",
                                    cases[i].budget_ms));
        warm.boot_timeout_us = sep_csr_boot_timeout_us(timeout_dt, sep_node);
        memset(mock, 0, sizeof(*mock));
        sep_sha384_init(&mock->ratchet_ctx);
        mock->discovery_delay_us = cases[i].delay_us;
        int ret = sep_csr_attach_and_lock(&tp, &warm, &log, mock->sks_in, mock->sks_out);
        if (cases[i].expires)
            check(ret && warm.flags == SEP_HANDOFF_FLAG_SHMEM_LIVE && !mock->sks_calls,
                  "warm discovery stops before lock when the boot budget expires");
        else
            check(!ret && warm.flags == SEP_HANDOFF_LIVE_FLAGS && mock->locked,
                  "warm discovery uses the full SEP boot budget");
    }
    for (int mode = 0; mode < 3; mode++) {
        struct sep_csr_handoff failed = h;
        memset(mock, 0, sizeof(*mock));
        sep_sha384_init(&mock->ratchet_ctx);
        mock->reject_xarm = mode == 0;
        mock->timeout = mode == 1;
        mock->empty_reply = mode == 2;
        check(sep_csr_attach_and_lock(&tp, &failed, &log, mock->sks_in, mock->sks_out) &&
                  !(failed.flags & SEP_HANDOFF_FLAG_CSR_LOCKED),
              "failed xARM service, SKS timeout or empty reply never confirms a lock");
    }
    memset(mock, 0, sizeof(*mock));
    sep_sha384_init(&mock->ratchet_ctx);
    check(!sep_csr_attach_and_lock(&tp, &h, &log, mock->sks_in, mock->sks_out) && mock->serviced &&
              mock->now_us == 1770000 && h.flags == SEP_HANDOFF_LIVE_FLAGS &&
              mock->ready_calls == 1,
          "Probe D2 xARM service precedes delayed SKS discovery and lock");
    check(h.discovered_endpoint_count == 8 && h.discovered_endpoints[7] == 0x12 &&
              h.discovered_message_count == 16,
          "all descriptors and configs retained");
    check(mock->sks_calls == 3 && mock->seen_flags[0] == 0x02 && mock->seen_flags[1] == 0x02 &&
              mock->seen_flags[2] == 0x06,
          "mock saw exact flags sequence [0x02, 0x02, 0x06]");
    check(mock->locked, "mock SEP slot is locked");
    check(memcmp(mock->latched_digest, log.final_digest, 48) == 0,
          "mock SEP latched digest equals MBL final_digest");
    check((h.flags & SEP_HANDOFF_FLAG_CSR_LOCKED) != 0 && h.sks_seq == 3,
          "handoff csr_locked set and sks_seq == 3");

    test_fdt(h, &log, false);
    test_fdt(h, &log, true);

    /* Attached first, measured after: nothing is sealed until the lock, then all of the log. */
    struct mock_sep *split_mock = calloc(1, sizeof(*split_mock));
    assert(split_mock != NULL);
    sep_sha384_init(&split_mock->ratchet_ctx);
    struct sep_csr_transport split_tp = tp;
    split_tp.ctx = split_mock;
    struct sep_csr_handoff split;
    sep_csr_layout_region(&split, 0x880000000ULL, SEP_HANDOFF_DEFAULT_IOVA_BASE, 0);
    check(!sep_csr_attach(&split_tp, &split) && !split_mock->sks_calls && !split_mock->locked &&
              split.flags == (SEP_HANDOFF_FLAG_SHMEM_LIVE | SEP_HANDOFF_FLAG_XARM_OOL_LIVE |
                              SEP_HANDOFF_FLAG_SKS_OOL_LIVE),
          "attach alone opens the key store and seals nothing");
    struct sep_csr_log late;
    sep_csr_log_init(&late);
    for (u32 i = 0; i < log.count; i++)
        assert(!sep_csr_record_digest_to(&late, log.entries[i].event_type, log.entries[i].verdict,
                                         log.entries[i].component, log.entries[i].data_len,
                                         log.entries[i].component_sha384));
    assert(
        !sep_csr_finalize_log(&late, SEP_CSR_FLAG_RACHET_LOCK, mbl_bin, sizeof(mbl_bin), &mbl_len));
    check(!sep_csr_ratchet_and_lock(&split_tp, &split, &late, split_mock->sks_in,
                                    split_mock->sks_out, late.slot_flags) &&
              split.flags == SEP_HANDOFF_LIVE_FLAGS && split_mock->locked &&
              !memcmp(split_mock->latched_digest, mock->latched_digest, 48),
          "events recorded after the attach are sealed like any other");
    check(split_mock->sent_cnt == mock->sent_cnt &&
              !memcmp(split_mock->sent_msgs, mock->sent_msgs, sizeof(mock->sent_msgs)) &&
              split.discovered_message_count == h.discovered_message_count &&
              split.sks_seq == h.sks_seq,
          "attach, then lock sends the SEP the same words as both at once");
    free(split_mock);

    /* Post-lock write must be rejected by SEP */
    check(sep_csr_send_sealed_hash(&tp, &h, mock->sks_in, mock->sks_out, sep_csr_slot_uuid, 0x02,
                                   log.final_digest, 48) != 0,
          "mock rejects post-lock write");

    for (size_t extra = 48; extra <= 49; extra++) {
        memset(mock, 0, sizeof(*mock));
        sep_sha384_init(&mock->ratchet_ctx);
        mock->extra_configs = extra;
        struct sep_csr_handoff full;
        sep_csr_layout_region(&full, 0x880000000ULL, SEP_HANDOFF_DEFAULT_IOVA_BASE, 0);
        int ret = sep_csr_attach_and_lock(&tp, &full, &log, mock->sks_in, mock->sks_out);
        check(full.discovered_message_count == 64 && (extra == 48 ? !ret : ret && !mock->locked),
              "64 discovery words fit, the 65th prevents sealing");
    }

    /* Also test single-shot RO mode (flags = 0x00) */
    memset(mock, 0, sizeof(*mock));
    sep_sha384_init(&mock->ratchet_ctx);
    struct sep_csr_log ro_log;
    sep_csr_log_init(&ro_log);
    check(sep_csr_record_to(&ro_log, AURORA_MBL_EVENT_KERNEL, 0, "kernel", "ro-kern", 7) == 0,
          "ro record kernel");
    check(sep_csr_finalize_log(&ro_log, SEP_CSR_FLAG_NONE, mbl_bin, sizeof(mbl_bin), &mbl_len) == 0,
          "ro finalize flags=0x00");
    struct sep_csr_handoff h_ro;
    sep_csr_layout_region(&h_ro, 0x890000000ULL, SEP_HANDOFF_DEFAULT_IOVA_BASE,
                          SEP_HANDOFF_SHMEM_SIZE_DEFAULT);
    h_ro.mbl_size = mbl_len;
    check(sep_csr_attach_and_lock(&tp, &h_ro, &ro_log, mock->sks_in, mock->sks_out) == 0,
          "mock single-shot RO lock succeeds");
    check(mock->sks_calls == 1 && mock->seen_flags[0] == 0x00 && mock->locked &&
              memcmp(mock->latched_digest, ro_log.final_digest, 48) == 0,
          "mock single-shot RO latched exact digest with flags=0x00");

    /* The real xARM service holds an early protected-data query until the buffers are live. */
    memset(mock, 0, sizeof(*mock));
    sep_sha384_init(&mock->ratchet_ctx);
    mock->query_early = true;
    mock->serviced = true;
    static u8 e2e_in[SEP_HANDOFF_XARM_SIZE], e2e_out[SEP_HANDOFF_XARM_SIZE];
    memset(e2e_out, SEP_XARM_POISON_OUT, sizeof(e2e_out));
    struct sep_xarm_ctx e2e_xc = {
        .xarm_in = e2e_in, .xarm_out = e2e_out, .os_uuid = {1, 2, 3}, .has_os_uuid = true};
    struct sep_csr_transport real_tp = tp;
    real_tp.xarm_ctx = &e2e_xc;
    real_tp.xarm_service = sep_xarm_service;
    real_tp.xarm_ready = sep_xarm_release_query;
    struct sep_csr_handoff h_e2e;
    sep_csr_layout_region(&h_e2e, 0x8a0000000ULL, SEP_HANDOFF_DEFAULT_IOVA_BASE,
                          SEP_HANDOFF_SHMEM_SIZE_DEFAULT);
    h_e2e.mbl_size = mbl_len;
    check(!sep_csr_attach_and_lock(&real_tp, &h_e2e, &ro_log, mock->sks_in, mock->sks_out),
          "attach with the real xARM service locks");
    size_t reg = SIZE_MAX, query = SIZE_MAX, uuid = SIZE_MAX;
    for (size_t i = 0; i < mock->sent_cnt; i++) {
        u64 m0 = mock->sent_msgs[i];
        if ((u8)m0 == SEP_CSR_EP_CONTROL && (u8)(m0 >> 24) == SEP_CSR_EP_XARM &&
            (u8)(m0 >> 16) == 3)
            reg = i;
        if ((u8)m0 == SEP_CSR_EP_XARM && (u8)(m0 >> 8) == 0x41)
            query = i;
        if ((u8)m0 == SEP_CSR_EP_XARM && (u8)(m0 >> 8) == 0x42)
            uuid = i;
    }
    check(reg != SIZE_MAX && query != SIZE_MAX && query > reg &&
              (u8)(mock->sent_msgs[query] >> 16) == SEP_XARM_STATUS_OK &&
              (u8)(mock->sent_msgs[query] >> 40) == 1,
          "early QUERY_PROTECTED is answered only after the xARM buffers are registered");
    check(uuid != SIZE_MAX && uuid > query &&
              (u8)(mock->sent_msgs[uuid] >> 16) == SEP_XARM_STATUS_OK &&
              !memcmp(e2e_in, e2e_xc.os_uuid, 16),
          "GET_OS_UUID after registration is served, not refused");
    check(!e2e_xc.query_deferred && e2e_xc.log_count == 2 && !e2e_xc.refused &&
              e2e_xc.log[0][0] == ((u64)SEP_CSR_EP_XARM | (0x41ULL << 8) |
                                   ((u64)SEP_XARM_OP_QUERY_PROTECTED << 16)) &&
              e2e_xc.log[0][1] == mock->sent_msgs[query] &&
              e2e_xc.log[1][1] == mock->sent_msgs[uuid],
          "xART log records both requests with their replies and no refusals");
    free(mock);

    /* The warm firmware split removes both sepfw properties before handoff. */
    u8 dt[16384] ALIGNED(8);
    build_fixture(dt, sizeof(dt), true);
    int sep = fdt_path_offset(dt, SEP_PATH);
    assert(!fdt_delprop(dt, sep, "memory-region"));
    assert(!fdt_delprop(dt, sep, "memory-region-names"));
    assert(!fdt_delprop(dt, sep, "phandle"));
    assert(!fdt_del_node(dt, fdt_path_offset(dt, "/reserved-memory/sep-firmware")));
    assert(!sep_csr_export_fdt(dt, &h_ro));
    sep = fdt_path_offset(dt, SEP_PATH);
    int len;
    int node = fdt_path_offset(dt, HANDOFF_PATH);
    const fdt32_t *flags = fdt_getprop(dt, node, "csr-slot-flags", &len);
    check(flags && len == 4 && !fdt32_ld(flags) && fdt_get_phandle(dt, sep) &&
              fdt_getprop(dt, sep, "memory-region", &len) && len == 20,
          "RO handoff after firmware split assigns SEP phandle and five DMA references");
}

/* ---- Cold SEP: Stage 2 starts a SEP the boot loader left loaded but not running ---- */

static void test_cold_sep_boot(void)
{
    struct sep_csr_log log;
    sep_csr_log_init(&log);
    check(!sep_csr_record_to(&log, AURORA_MBL_EVENT_KERNEL, 0, "kernel", "cold-k", 6) &&
              !sep_csr_record_to(&log, AURORA_MBL_EVENT_CMDLINE, 6, "cmdline", "quiet", 5),
          "cold: record kernel and cmdline");
    u8 mbl_bin[1024];
    size_t mbl_len = 0;
    check(!sep_csr_finalize_log(&log, SEP_CSR_FLAG_RACHET_LOCK, mbl_bin, sizeof(mbl_bin), &mbl_len),
          "cold: finalize ratchet log");

    struct mock_sep *mock = calloc(1, sizeof(*mock));
    assert(mock != NULL);
    struct sep_csr_transport tp = {
        .ctx = mock,
        .send_msg = mock_send,
        .recv_msg = mock_recv,
        .now_us = mock_now_us,
        .xarm_service = mock_xarm,
        .xarm_ready = mock_xarm_ready,
    };
    const u64 base = SEP_HANDOFF_DEFAULT_IOVA_BASE;
    const u64 fw_iova = base + SEP_HANDOFF_TOTAL_SIZE - SEP_HANDOFF_MBL_CAP;
    struct sep_csr_handoff h;
    sep_csr_layout_region(&h, 0x880000000ULL, base, SEP_HANDOFF_SHMEM_SIZE_M1);
    h.mbl_size = (u32)mbl_len;

    /* Every argument is checked before TZ0: nothing reaches the SEP if one is wrong. */
    const u64 bad_iova[] = {fw_iova + 0x800, 1ULL << 45, fw_iova};
    const u32 bad_budget[] = {SEP_CSR_BOOT_TIMEOUT_US, SEP_CSR_BOOT_TIMEOUT_US, 0};
    for (size_t i = 0; i < 3; i++) {
        memset(mock, 0, sizeof(*mock));
        sep_sha384_init(&mock->ratchet_ctx);
        mock->cold = true;
        struct sep_csr_handoff bad = h;
        bad.cold_fw_iova = bad_iova[i];
        bad.boot_timeout_us = bad_budget[i];
        check(sep_csr_attach_and_lock(&tp, &bad, &log, mock->sks_in, mock->sks_out) &&
                  !mock->sent_cnt && !bad.flags,
              "cold: unaligned or out-of-range firmware IOVA, or no budget, refused before TZ0");
    }

    memset(mock, 0, sizeof(*mock));
    sep_sha384_init(&mock->ratchet_ctx);
    mock->cold = true;
    struct sep_csr_handoff ok = h;
    ok.cold_fw_iova = fw_iova;
    ok.boot_timeout_us = SEP_CSR_BOOT_TIMEOUT_US;
    check(!sep_csr_attach_and_lock(&tp, &ok, &log, mock->sks_in, mock->sks_out) &&
              ok.flags == SEP_HANDOFF_LIVE_FLAGS && mock->locked &&
              !memcmp(mock->latched_digest, log.final_digest, 48),
          "cold: TZ0 handshake then the same attach locks the exact digest");
    check(mock->sent_cnt >= 3 && mock->sent_msgs[0] == boot_msg(SEP_CSR_BOOT_TZ0) &&
              mock->sent_msgs[1] == (boot_msg(SEP_CSR_BOOT_IMG4) | ((fw_iova >> 12) << 32)) &&
              mock->sent_msgs[2] ==
                  ((u64)SEP_CSR_EP_SHMEM | ((u64)SEP_CSR_SET_SHMEM << 16) | ((base >> 12) << 32)),
          "cold: TZ0, IMG4 with the firmware IOVA, SET_SHMEM with the table IOVA, in order");
    size_t shmem_msgs = 0;
    for (size_t i = 0; i < mock->sent_cnt; i++)
        shmem_msgs += (u8)mock->sent_msgs[i] == SEP_CSR_EP_SHMEM;
    check(shmem_msgs == 1 && ok.discovered_endpoint_count == 8,
          "cold: no warm registration on top, discovery retained");

    memset(mock, 0, sizeof(*mock));
    sep_sha384_init(&mock->ratchet_ctx);
    mock->cold = true;
    mock->cold_fault = COLD_STRAY_BEFORE_HANDOFF;
    struct sep_csr_handoff stray = h;
    stray.cold_fw_iova = fw_iova;
    stray.boot_timeout_us = SEP_CSR_BOOT_TIMEOUT_US;
    check(!sep_csr_attach_and_lock(&tp, &stray, &log, mock->sks_in, mock->sks_out) &&
              mock->locked && stray.discovered_message_count == 17,
          "cold: a discovery message before the handoff is kept, as Linux does");

    for (int fault = COLD_FIRST_FAULT; fault < COLD_FAULTS; fault++) {
        memset(mock, 0, sizeof(*mock));
        sep_sha384_init(&mock->ratchet_ctx);
        mock->cold = true;
        mock->cold_fault = fault;
        struct sep_csr_handoff failed = h;
        failed.cold_fw_iova = fw_iova;
        failed.boot_timeout_us = SEP_CSR_BOOT_TIMEOUT_US;
        bool img4_sent = false;
        int ret = sep_csr_attach_and_lock(&tp, &failed, &log, mock->sks_in, mock->sks_out);
        for (size_t i = 0; i < mock->sent_cnt; i++)
            img4_sent |=
                mock->sent_msgs[i] == (boot_msg(SEP_CSR_BOOT_IMG4) | ((fw_iova >> 12) << 32));
        bool handed = fault >= COLD_ACK2_REPEATED;
        check(ret && !mock->locked && !(failed.flags & SEP_HANDOFF_FLAG_CSR_LOCKED) &&
                  img4_sent == handed,
              "cold: missing ack, unknown boot message, early IMG4 ack, repeated or late ack, or "
              "a failed SET_SHMEM send fails closed without a lock");
    }
    /* The handshake itself fails at the faulty message, with at most one IMG4 sent. */
    for (int fault = COLD_FIRST_FAULT; fault < COLD_FAULTS; fault++) {
        memset(mock, 0, sizeof(*mock));
        mock->cold = true;
        mock->cold_fault = fault;
        struct sep_csr_handoff hs = h;
        hs.cold_fw_iova = fw_iova;
        hs.boot_timeout_us = SEP_CSR_BOOT_TIMEOUT_US;
        size_t img4 = 0;
        int ret = sep_csr_cold_boot(&tp, &hs);
        for (size_t i = 0; i < mock->sent_cnt; i++)
            img4 += (u8)mock->sent_msgs[i] == SEP_CSR_EP_BOOT &&
                    (u8)(mock->sent_msgs[i] >> 16) == SEP_CSR_BOOT_IMG4;
        bool handed = fault >= COLD_ACK2_REPEATED;
        check(ret && img4 == handed && !!(hs.flags & SEP_HANDOFF_FLAG_SHMEM_LIVE) == handed,
              "cold: the handshake rejects the faulty message itself");
    }

    /* IOVAs travel as 32-bit page numbers: 2^44 is the first address that cannot. */
    const u64 edge[] = {1ULL << 44, (1ULL << 44) - 0x1000};
    for (size_t i = 0; i < 2; i++) {
        for (int which = 0; which < 2; which++) {
            memset(mock, 0, sizeof(*mock));
            mock->cold = true;
            mock->cold_fault = COLD_NO_ACK2;
            struct sep_csr_handoff e = h;
            e.cold_fw_iova = which ? fw_iova : edge[i];
            e.shmem_iova = which ? edge[i] : base;
            e.boot_timeout_us = SEP_CSR_BOOT_TIMEOUT_US;
            check(sep_csr_cold_boot(&tp, &e) && (mock->sent_cnt == 0) == (i == 0),
                  "cold: a firmware or table IOVA at 2^44 is refused before TZ0, below it is sent");
        }
    }

    /* The decision itself: only no sepfw-booted at all plus a usable SEPFW range is cold. */
    const u64 fwr[2] = {0x9f0000000ULL, 0x5b0000}, zero_base[2] = {0, 0x5b0000},
              zero_len[2] = {0x9f0000000ULL, 0}, wrap[2] = {UINT64_MAX - 0x1000, 0x2000};
    check(sep_csr_sep_is_cold(false, 16, fwr) && !sep_csr_sep_is_cold(true, 16, fwr) &&
              !sep_csr_sep_is_cold(false, 8, fwr) && !sep_csr_sep_is_cold(false, -1, fwr) &&
              !sep_csr_sep_is_cold(false, 16, zero_base) &&
              !sep_csr_sep_is_cold(false, 16, zero_len) && !sep_csr_sep_is_cold(false, 16, wrap),
          "cold: decided by sepfw-booted absence and a valid SEPFW range only");
    memset(mock, 0, sizeof(*mock));
    mock->cold = true;
    struct sep_csr_handoff hs = h;
    hs.cold_fw_iova = fw_iova;
    hs.boot_timeout_us = SEP_CSR_BOOT_TIMEOUT_US;
    check(!sep_csr_cold_boot(&tp, &hs) && hs.flags == SEP_HANDOFF_FLAG_SHMEM_LIVE &&
              mock->sent_cnt == 3 && !hs.discovered_message_count,
          "cold: the handshake ends at the IMG4 acknowledgement");
    free(mock);

    /* The firmware region comes from the SEP's sepfw memory-region, as Linux reads it. */
    u8 dt[16384] ALIGNED(8);
    build_fixture(dt, sizeof(dt), false);
    u64 pa = 0, size = 0, iova = 0;
    check(sep_csr_cold_fw_region(dt, &pa, &size), "cold: sepfw without reg refused");
    fdt64_t reg[] = {cpu_to_fdt64(0x9f0000000ULL), cpu_to_fdt64(0x5b0000)};
    int fw = fdt_path_offset(dt, "/reserved-memory/sep-firmware");
    assert(!fdt_setprop(dt, fw, "reg", reg, sizeof(reg)));
    check(!sep_csr_cold_fw_region(dt, &pa, &size) && pa == 0x9f0000000ULL && size == 0x5b0000,
          "cold: sepfw region read");
    check(!sep_csr_cold_fw_iova(dt, size, &iova) && iova == fw_iova,
          "cold: firmware IOVA follows the handoff buffers");
    check(!sep_csr_reserve_cold_fw(dt, iova, size), "cold: firmware IOVA reserved");
    int len;
    fw = fdt_path_offset(dt, "/reserved-memory/sep-firmware");
    const fdt32_t *ia = fdt_getprop(dt, fw, "iommu-addresses", &len);
    check(ia && len == 20 && fdt32_ld(&ia[0]) == 2 && fdt32_ld(&ia[1]) == (u32)(fw_iova >> 32) &&
              fdt32_ld(&ia[2]) == (u32)fw_iova && !fdt32_ld(&ia[3]) && fdt32_ld(&ia[4]) == 0x5b0000,
          "cold: iommu-addresses names the SEP, the IOVA and the mapped size");

    int sep = fdt_path_offset(dt, SEP_PATH);
    fdt64_t small[] = {cpu_to_fdt64(base), cpu_to_fdt64(0x100000)};
    assert(!fdt_setprop(dt, sep, "apple,dma-range", small, sizeof(small)));
    u64 wb, wo;
    check(!sep_csr_dma_window(dt, &wb, &wo) && sep_csr_cold_fw_iova(dt, size, &iova),
          "cold: a DMA window too small for the firmware refuses only the cold path");

    /* No declared window on a later DART: the BIT(40) default, as before. */
    assert(!fdt_delprop(dt, sep, "apple,dma-range"));
    int dart_node = fdt_node_offset_by_phandle(dt, 3);
    assert(!fdt_setprop_string(dt, dart_node, "compatible", "apple,t6020-dart"));
    check(!sep_csr_dma_window(dt, &wb, &wo) && wb == SEP_HANDOFF_DEFAULT_IOVA_BASE,
          "cold: a later DART with no declared window keeps the BIT(40) default");
    /* A first-generation DART that declares no window (M1 family): 32-bit IOVAs from 16 KiB. */
    dart_node = fdt_node_offset_by_phandle(dt, 3);
    assert(!fdt_setprop_string(dt, dart_node, "compatible", "apple,t6000-dart"));
    sep = fdt_path_offset(dt, SEP_PATH);
    check(!sep_csr_dma_window(dt, &wb, &wo) && wb == SEP_HANDOFF_NO_WINDOW_IOVA_BASE && !wo &&
              !sep_csr_cold_fw_iova(dt, size, &iova) &&
              iova ==
                  SEP_HANDOFF_NO_WINDOW_IOVA_BASE + SEP_HANDOFF_TOTAL_SIZE - SEP_HANDOFF_MBL_CAP,
          "cold: no declared window gives a 32-bit window at 16 KiB, firmware after the buffers");
    check(sep_csr_cold_fw_iova(dt, (1ULL << 32) - 0x10000, &iova),
          "cold: a firmware image that would cross 4 GiB without a declared window is refused");
    /* The M1 (t8103) SEP DART is first-generation too. */
    dart_node = fdt_node_offset_by_phandle(dt, 3);
    assert(!fdt_setprop_string(dt, dart_node, "compatible", "apple,t8103-dart"));
    check(!sep_csr_dma_window(dt, &wb, &wo) && wb == SEP_HANDOFF_NO_WINDOW_IOVA_BASE && !wo,
          "cold: a t8103 DART with no declared window gets the 32-bit window too");
    sep = fdt_path_offset(dt, SEP_PATH);
    fw = fdt_path_offset(dt, "/reserved-memory/sep-firmware");

    reg[0] = cpu_to_fdt64(0x9f0002000ULL);
    assert(!fdt_setprop(dt, fw, "reg", reg, sizeof(reg)));
    check(sep_csr_cold_fw_region(dt, &pa, &size), "cold: unaligned firmware region refused");
    reg[0] = cpu_to_fdt64(0x9f0000000ULL);
    assert(!fdt_setprop(dt, fw, "reg", reg, sizeof(reg)));
    sep = fdt_path_offset(dt, SEP_PATH);
    assert(!fdt_setprop_string(dt, sep, "memory-region-names", "other"));
    check(sep_csr_cold_fw_region(dt, &pa, &size) && sep_csr_reserve_cold_fw(dt, fw_iova, size),
          "cold: no region named sepfw, no cold path");
}

/* ---- 9. Stage 2 read-only GPT/APFS xART loader & EP_XARM service ---- */

static void wr_le16(u8 *p, u16 v)
{
    p[0] = (u8)v;
    p[1] = (u8)(v >> 8);
}

static void wr_le64(u8 *p, u64 v)
{
    wr_le32(p, (u32)v);
    wr_le32(p + 4, (u32)(v >> 32));
}

static void apfs_sign_block(u8 blk[SEP_XARM_BLOCK_SIZE])
{
    u64 s1 = 0, s2 = 0;
    for (size_t off = 8; off < SEP_XARM_BLOCK_SIZE; off += 4) {
        s1 = (s1 + rd_le32(blk + off)) % 0xffffffffULL;
        s2 = (s2 + s1) % 0xffffffffULL;
    }
    u64 c1 = (0xffffffffULL - (s1 + s2) % 0xffffffffULL) % 0xffffffffULL;
    u64 c2 = (0xffffffffULL - (s1 + c1) % 0xffffffffULL) % 0xffffffffULL;
    wr_le64(blk, (c2 << 32) | c1);
}

static u32 test_crc32(const u8 *data, size_t len)
{
    u32 crc = 0xffffffffu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xedb88320u & (u32) - (s32)(crc & 1u));
    }
    return ~crc;
}

struct mock_disk {
    u8 *img;
    u64 blocks;
};

static int mock_disk_read(void *ctx, u64 lba, void *buf, u32 count)
{
    const struct mock_disk *d = ctx;
    if (lba > d->blocks || count > d->blocks - lba)
        return -1;
    memcpy(buf, d->img + lba * SEP_XARM_BLOCK_SIZE, (size_t)count * SEP_XARM_BLOCK_SIZE);
    return 0;
}

static void write_gl_slot(u8 *gl, u32 slot, u8 kind, const u8 uuid[16], u64 rev, const void *val,
                          u32 len)
{
    u8 *p = gl + (size_t)slot * SEP_XARM_SLOT_SIZE;
    memset(p, 0, SEP_XARM_SLOT_SIZE);
    p[0x01] = kind;
    memcpy(p + 0x02, uuid, 16);
    wr_le32(p + 0x12, len);
    wr_le32(p + 0x16, test_crc32(val, len));
    wr_le64(p + 0x1a, rev);
    memcpy(p + 0x22, val, len);
}

struct xarm_reply_cap {
    u64 msg0;
    int sent;
};

static int xarm_cap_send(void *ctx, u64 msg0, u32 msg1)
{
    (void)msg1;
    struct xarm_reply_cap *c = ctx;
    c->msg0 = msg0;
    c->sent++;
    return 0;
}

static void test_xarm_apfs_and_service(void)
{
    u8 parsed_uuid[16];
    const char *uuid_str = "01234567-89ab-cdef-0123-456789abcdef";
    check(!sep_xarm_parse_uuid(uuid_str, 37, parsed_uuid) && parsed_uuid[0] == 0x01 &&
              parsed_uuid[15] == 0xef,
          "xarm UUID parser accepts canonical preboot UUID");
    check(sep_xarm_parse_uuid("00000000-0000-0000-0000-000000000000", 37, parsed_uuid),
          "xarm UUID parser rejects all-zero UUID");
    check(sep_xarm_parse_uuid("not-a-uuid", 11, parsed_uuid),
          "xarm UUID parser rejects malformed string");

    /* Build a minimal synthetic NVMe disk: GPT + APFS container + 6 MiB .gl extent. */
    const u64 part_lba = 8;
    const u64 gl_blk = 20;
    const u64 gl_blks = SEP_XARM_STORE_SIZE / SEP_XARM_BLOCK_SIZE;
    const u64 cont_blks = gl_blk + gl_blks + 4;
    const u64 disk_blks = part_lba + cont_blks;
    u8 *img = calloc(disk_blks, SEP_XARM_BLOCK_SIZE);
    assert(img);

    /* GPT header at LBA 1, entries at LBA 2 */
    u8 *gpt = img + 1 * SEP_XARM_BLOCK_SIZE;
    memcpy(gpt, "EFI PART", 8);
    wr_le32(gpt + 12, 92);
    wr_le64(gpt + 72, 2);
    wr_le32(gpt + 80, 4);
    wr_le32(gpt + 84, 128);

    u8 *ent = img + 2 * SEP_XARM_BLOCK_SIZE;
    ent[0] = 0x7c; /* nonzero type GUID */
    wr_le64(ent + 32, part_lba);
    wr_le64(ent + 40, part_lba + cont_blks - 1);
    const char *isc = "iBootSystemContainer";
    for (size_t i = 0; isc[i]; i++)
        wr_le16(ent + 56 + i * 2, (u16)isc[i]);

    u8 *cont = img + part_lba * SEP_XARM_BLOCK_SIZE;
    /* Block 0: NXSB; Desc ring [1..3): block 1 = cmap, block 2 = checkpoint NXSB (xid=5) */
    const u64 xid = 5;
    for (u64 b = 0; b <= 2; b += 2) {
        u8 *sb = cont + b * SEP_XARM_BLOCK_SIZE;
        wr_le64(sb + 8, 1);
        wr_le64(sb + 16, b == 0 ? 1 : xid);
        wr_le32(sb + 24, 0x80000001u);
        memcpy(sb + 32, "NXSB", 4);
        wr_le32(sb + 36, SEP_XARM_BLOCK_SIZE);
        wr_le64(sb + 40, cont_blks);
        wr_le64(sb + 56, 0);
        wr_le64(sb + 64, 2);
        wr_le32(sb + 104, 2);   /* desc_count */
        wr_le64(sb + 112, 1);   /* desc_base */
        wr_le32(sb + 136, 0);   /* xp_desc_index */
        wr_le32(sb + 140, 2);   /* xp_desc_len */
        wr_le64(sb + 160, 4);   /* container omap paddr */
        wr_le64(sb + 184, 100); /* volume oid 100 */
        apfs_sign_block(sb);
    }

    /* Block 1: checkpoint map (1 ephemeral object at paddr 3) */
    u8 *cmap = cont + 1 * SEP_XARM_BLOCK_SIZE;
    wr_le64(cmap + 8, 1);
    wr_le64(cmap + 16, xid);
    wr_le32(cmap + 24, 0x4000000cu);
    wr_le32(cmap + 32, 1);           /* last map flag */
    wr_le32(cmap + 36, 1);           /* count */
    wr_le32(cmap + 40, 0x80000005u); /* type */
    wr_le32(cmap + 48, SEP_XARM_BLOCK_SIZE);
    wr_le64(cmap + 64, 77); /* oid */
    wr_le64(cmap + 72, 3);  /* paddr */
    apfs_sign_block(cmap);

    u8 *eph = cont + 3 * SEP_XARM_BLOCK_SIZE;
    wr_le64(eph + 8, 77);
    wr_le64(eph + 16, xid);
    wr_le32(eph + 24, 0x80000005u);
    apfs_sign_block(eph);

    /* Block 4: container omap -> tree at block 5 mapping vol oid 100 -> paddr 6 */
    u8 *comap = cont + 4 * SEP_XARM_BLOCK_SIZE;
    wr_le64(comap + 8, 4);
    wr_le64(comap + 48, 5);
    apfs_sign_block(comap);

    u8 *ctree = cont + 5 * SEP_XARM_BLOCK_SIZE;
    wr_le64(ctree + 8, 5);
    wr_le16(ctree + 32, 5); /* root | fixed */
    wr_le16(ctree + 34, 0);
    wr_le32(ctree + 36, 1);
    wr_le16(ctree + 40, 0);
    wr_le16(ctree + 42, 4);
    wr_le16(ctree + 56, 0);
    wr_le16(ctree + 58, 16);
    size_t cks = 60, cve = SEP_XARM_BLOCK_SIZE - 40;
    wr_le64(ctree + cks, 100);
    wr_le64(ctree + cks + 8, xid);
    wr_le32(ctree + cve - 16, 0);
    wr_le32(ctree + cve - 12, SEP_XARM_BLOCK_SIZE);
    wr_le64(ctree + cve - 8, 6);
    apfs_sign_block(ctree);

    /* Block 6: APSB volume (oid 100, XART_ROLE 0x100, unencrypted, omap=7, root_oid=200) */
    u8 *vol = cont + 6 * SEP_XARM_BLOCK_SIZE;
    wr_le64(vol + 8, 100);
    wr_le64(vol + 16, xid);
    memcpy(vol + 32, "APSB", 4);
    wr_le64(vol + 128, 7);
    wr_le64(vol + 136, 200);
    wr_le64(vol + 264, 1);
    wr_le16(vol + 964, 0x0100);
    apfs_sign_block(vol);

    /* Block 7: vol omap -> tree at block 8 mapping root_oid 200 -> paddr 9 */
    u8 *vomap = cont + 7 * SEP_XARM_BLOCK_SIZE;
    wr_le64(vomap + 8, 7);
    wr_le64(vomap + 48, 8);
    apfs_sign_block(vomap);

    u8 *vtree = cont + 8 * SEP_XARM_BLOCK_SIZE;
    wr_le64(vtree + 8, 8);
    wr_le16(vtree + 32, 5);
    wr_le16(vtree + 34, 0);
    wr_le32(vtree + 36, 1);
    wr_le16(vtree + 40, 0);
    wr_le16(vtree + 42, 4);
    wr_le16(vtree + 56, 0);
    wr_le16(vtree + 58, 16);
    wr_le64(vtree + cks, 200);
    wr_le64(vtree + cks + 8, xid);
    wr_le32(vtree + cve - 16, 0);
    wr_le32(vtree + cve - 12, SEP_XARM_BLOCK_SIZE);
    wr_le64(vtree + cve - 8, 9);
    apfs_sign_block(vtree);

    /* Block 9: volume root B-tree (3 variable entries: drec ".gl", inode 42, extent -> gl_blk) */
    u8 *root = cont + 9 * SEP_XARM_BLOCK_SIZE;
    wr_le64(root + 8, 200);
    wr_le16(root + 32, 1); /* root, variable */
    wr_le16(root + 34, 0);
    wr_le32(root + 36, 3);
    wr_le16(root + 40, 0);
    wr_le16(root + 42, 24);
    size_t rks = 80, rve = SEP_XARM_BLOCK_SIZE - 40;
    /* Entry 0: drec ".gl" -> inode 42 */
    wr_le16(root + 56, 0);
    wr_le16(root + 58, 16);
    wr_le16(root + 60, 8);
    wr_le16(root + 62, 8);
    wr_le64(root + rks, (9ULL << 60) | 2ULL);
    wr_le32(root + rks + 8, 4);
    memcpy(root + rks + 12, ".gl", 4);
    wr_le64(root + rve - 8, 42);
    /* Entry 1: inode 42 -> private_id 99 */
    wr_le16(root + 64, 16);
    wr_le16(root + 66, 8);
    wr_le16(root + 68, 100);
    wr_le16(root + 70, 92);
    wr_le64(root + rks + 16, (3ULL << 60) | 42ULL);
    wr_le64(root + rve - 100 + 8, 99);
    /* Entry 2: extent private_id 99 -> gl_blk, len=0x600000 */
    wr_le16(root + 72, 24);
    wr_le16(root + 74, 16);
    wr_le16(root + 76, 124);
    wr_le16(root + 78, 24);
    wr_le64(root + rks + 24, (8ULL << 60) | 99ULL);
    wr_le64(root + rks + 32, 0);
    wr_le64(root + rve - 124, SEP_XARM_STORE_SIZE);
    wr_le64(root + rve - 124 + 8, gl_blk);
    wr_le64(root + rve - 124 + 16, 0);
    apfs_sign_block(root);

    u8 *gl = cont + gl_blk * SEP_XARM_BLOCK_SIZE;
    const u8 z[16] = {0};
    const u8 sess_uuid[16] = {0xaa, 0xbb, 0xcc, 0xdd, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    write_gl_slot(gl, 0, 1, z, 10, "OLD-ROOT1", 9);
    write_gl_slot(gl, 1, 1, z, 20, "NEW-ROOT1", 9);
    write_gl_slot(gl, 2, 2, z, 15, "ROOT2-DATA", 10);
    write_gl_slot(gl, 3, 4, sess_uuid, 30, "SESS-PAYLOAD", 12);

    struct mock_disk disk = {.img = img, .blocks = disk_blks};
    struct sep_xarm_store store;
    check(!sep_xarm_load(mock_disk_read, &disk, &store) && store.count == 3,
          "APFS .gl locator and RO gigalocker loader resolve 3 live records");

    /* Missing root 2 must fail closed */
    memset(gl + 2 * SEP_XARM_SLOT_SIZE, 0, SEP_XARM_SLOT_SIZE);
    struct sep_xarm_store bad_store;
    check(sep_xarm_load(mock_disk_read, &disk, &bad_store),
          "gigalocker loader refuses store missing root family 2");

    /* Exercise EP_XARM service callback (RO reads + write refusal) */
    u8 xarm_in[512], xarm_out[512];
    memset(xarm_in, 0, sizeof(xarm_in));
    memset(xarm_out, SEP_XARM_POISON_OUT, sizeof(xarm_out));
    struct sep_xarm_ctx xc = {
        .store = &store,
        .xarm_in = xarm_in,
        .xarm_out = xarm_out,
        .has_os_uuid = true,
    };
    memcpy(xc.os_uuid, parsed_uuid, 16);
    struct xarm_reply_cap cap = {0};
    struct sep_csr_transport tp = {.ctx = &cap, .xarm_ctx = &xc, .send_msg = xarm_cap_send};
    struct sep_csr_handoff h = {.flags = SEP_HANDOFF_FLAG_XARM_OOL_LIVE, .xarm_size = 512};

    /* QUERY_PROTECTED (0x0e) */
    u64 q = SEP_CSR_EP_XARM | (7ULL << 8) | ((u64)SEP_XARM_OP_QUERY_PROTECTED << 16);
    check(!sep_xarm_service(&tp, &h, q, 0) && cap.sent == 1 && ((cap.msg0 >> 16) & 0xff) == 0 &&
              ((cap.msg0 >> 40) & 0xff) == 1,
          "xarm QUERY_PROTECTED replies OK with protected_data=1");

    /* GET_OS_UUID (0x13) echoes req.length */
    u64 gu = SEP_CSR_EP_XARM | (8ULL << 8) | ((u64)SEP_XARM_OP_GET_OS_UUID << 16) | (32ULL << 24);
    check(!sep_xarm_service(&tp, &h, gu, 0) && ((cap.msg0 >> 16) & 0xff) == 0 &&
              ((cap.msg0 >> 24) & 0xffff) == 32 && !memcmp(xarm_in, parsed_uuid, 16),
          "xarm GET_OS_UUID copies UUID and echoes req.length");

    /* ROOT_READ (0x00, arg0=0 -> kind 1) gets NEW-ROOT1 with 17-byte zero prefix */
    u64 rr = SEP_CSR_EP_XARM | (9ULL << 8) | ((u64)SEP_XARM_OP_ROOT_READ << 16);
    check(!sep_xarm_service(&tp, &h, rr, 0) && ((cap.msg0 >> 16) & 0xff) == 0 &&
              ((cap.msg0 >> 24) & 0xffff) == 26 && !memcmp(xarm_in + 17, "NEW-ROOT1", 9),
          "xarm ROOT_READ returns highest-revision root record with 17B prefix");

    /* SESSION_READ (0x05, arg0=1 -> kind 4) reads UUID from xarm_out and re-poisons */
    memcpy(xarm_out, sess_uuid, 16);
    u64 sr = SEP_CSR_EP_XARM | (10ULL << 8) | ((u64)SEP_XARM_OP_SESSION_READ << 16) |
             (16ULL << 24) | (1ULL << 40);
    check(!sep_xarm_service(&tp, &h, sr, 0) && ((cap.msg0 >> 16) & 0xff) == 0 &&
              ((cap.msg0 >> 24) & 0xffff) == 12 && !memcmp(xarm_in, "SESS-PAYLOAD", 12) &&
              xarm_out[0] == SEP_XARM_POISON_OUT,
          "xarm SESSION_READ serves live record and re-poisons outbound buffer");

    /* Writes are refused (RO) */
    u64 wr =
        SEP_CSR_EP_XARM | (11ULL << 8) | ((u64)SEP_XARM_OP_SESSION_WRITE << 16) | (32ULL << 24);
    check(!sep_xarm_service(&tp, &h, wr, 0) && ((cap.msg0 >> 16) & 0xff) == SEP_XARM_STATUS_FAILED,
          "xarm SESSION_WRITE refused with STATUS_FAILED (read-only)");

    /* Deleting a record that is not stored succeeds, as in Linux: there is nothing to remove. */
    const u8 gone_uuid[16] = {0xde, 0xad, 0xbe, 0xef, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    memcpy(xarm_out, gone_uuid, 16);
    u64 del = SEP_CSR_EP_XARM | (13ULL << 8) | ((u64)SEP_XARM_OP_SESSION_DELETE << 16) |
              (16ULL << 24) | (1ULL << 40);
    check(!sep_xarm_service(&tp, &h, del, 0) && ((cap.msg0 >> 16) & 0xff) == 0 &&
              ((cap.msg0 >> 24) & 0xffff) == 0 && ((cap.msg0 >> 8) & 0xff) == 13 &&
              xarm_out[0] == SEP_XARM_POISON_OUT,
          "xarm SESSION_DELETE of an absent record replies OK and re-poisons");

    /* Same UUID in the other session family (kind 3) is also absent. */
    memcpy(xarm_out, sess_uuid, 16);
    u64 del3 =
        SEP_CSR_EP_XARM | (14ULL << 8) | ((u64)SEP_XARM_OP_SESSION_DELETE << 16) | (16ULL << 24);
    check(!sep_xarm_service(&tp, &h, del3, 0) && ((cap.msg0 >> 16) & 0xff) == 0,
          "xarm SESSION_DELETE picks the session family from arg0");

    /* Deleting a stored record would change xART, so it is refused. */
    memcpy(xarm_out, sess_uuid, 16);
    u64 del4 = SEP_CSR_EP_XARM | (15ULL << 8) | ((u64)SEP_XARM_OP_SESSION_DELETE << 16) |
               (16ULL << 24) | (1ULL << 40);
    check(!sep_xarm_service(&tp, &h, del4, 0) &&
              ((cap.msg0 >> 16) & 0xff) == SEP_XARM_STATUS_FAILED &&
              xarm_out[0] == SEP_XARM_POISON_OUT,
          "xarm SESSION_DELETE of a stored record is refused");

    u64 short_del =
        SEP_CSR_EP_XARM | (16ULL << 8) | ((u64)SEP_XARM_OP_SESSION_DELETE << 16) | (8ULL << 24);
    check(!sep_xarm_service(&tp, &h, short_del, 0) &&
              ((cap.msg0 >> 16) & 0xff) == SEP_XARM_STATUS_FAILED,
          "xarm SESSION_DELETE shorter than a UUID is refused");

    /* Silent notify sends no reply */
    int before = cap.sent;
    u64 nf = SEP_CSR_EP_XARM | (12ULL << 8) | ((u64)SEP_XARM_OP_NOTIFY_FIRST << 16);
    check(!sep_xarm_service(&tp, &h, nf, 0) && cap.sent == before,
          "xarm silent notify sends no reply");

    /* Every reply is logged; refusals are counted. */
    check(xc.log_count == 9 && xc.refused == 3 && xc.log[7][0] == del4 &&
              (u8)(xc.log[7][1] >> 16) == SEP_XARM_STATUS_FAILED && xc.log[5][0] == del,
          "xarm log holds each request and reply and counts refusals");

    u8 dt[4096] ALIGNED(8);
    assert(!fdt_create(dt, sizeof(dt)) && !fdt_finish_reservemap(dt) && !fdt_begin_node(dt, "") &&
           !fdt_begin_node(dt, "chosen") && !fdt_end_node(dt) && !fdt_end_node(dt) &&
           !fdt_finish(dt) && !fdt_open_into(dt, dt, sizeof(dt)));
    check(!sep_csr_export_xarm_log(dt, &xc), "xarm log exports to the DT");
    int node = fdt_path_offset(dt, "/chosen/aurora,sep-csr-xarm"), len;
    const fdt32_t *p32 = fdt_getprop(dt, node, "requests", &len);
    bool ok = p32 && len == 4 && fdt32_ld(p32) == 9;
    p32 = fdt_getprop(dt, node, "refused", &len);
    ok = ok && p32 && len == 4 && fdt32_ld(p32) == 3;
    const fdt64_t *p64 = fdt_getprop(dt, node, "log", &len);
    ok = ok && p64 && len == 9 * 16 && fdt64_ld(&p64[14]) == del4 &&
         fdt64_ld(&p64[15]) == xc.log[7][1];
    check(ok, "DT xarm log carries request count, refusals and request/reply pairs");

    /* Before the buffers are registered, only the protected-data query waits; reads fail. */
    struct sep_xarm_ctx early = {.store = &store, .xarm_in = xarm_in, .xarm_out = xarm_out};
    tp.xarm_ctx = &early;
    struct sep_csr_handoff cold = {.xarm_size = 512};
    before = cap.sent;
    check(!sep_xarm_service(&tp, &cold, q, 0) && cap.sent == before && early.query_deferred,
          "xarm QUERY_PROTECTED waits while the buffers are not registered");
    check(!sep_xarm_service(&tp, &cold, rr, 0) && cap.sent == before + 1 &&
              ((cap.msg0 >> 16) & 0xff) == SEP_XARM_STATUS_FAILED,
          "xarm reads before the buffers are registered are refused");
    check(!sep_xarm_release_query(&tp, &h) && cap.sent == before + 2 &&
              ((cap.msg0 >> 8) & 0xff) == 7 && ((cap.msg0 >> 16) & 0xff) == 0 &&
              ((cap.msg0 >> 40) & 0xff) == 1 && !early.query_deferred,
          "held QUERY_PROTECTED is answered once the buffers are registered");
    check(!sep_xarm_release_query(&tp, &h) && cap.sent == before + 2,
          "nothing more is sent when no query is held");

    sep_xarm_free(&store);
    free(img);
}

struct mock_xarm_nvme_state {
    bool post_m4;
    bool init_ok;
    bool shutdown_ok;
    int load_ret;
    bool load_alloc_record;
    bool *keep_running_ptr;
    u64 hw_after_init;
    u64 hw_current;
    int init_calls;
    int shutdown_calls;
    bool keep_running_at_shutdown;
    int load_calls;
    int while_up_calls;
    bool while_up_saw_nvme_up;
    bool while_up_before_load;
};

static struct mock_xarm_nvme_state g_nvme_mock;

static bool mock_nvme_init(void)
{
    g_nvme_mock.init_calls++;
    if (!g_nvme_mock.init_ok)
        return false;
    g_nvme_mock.hw_current = g_nvme_mock.hw_after_init;
    return true;
}

static bool mock_nvme_shutdown(void)
{
    g_nvme_mock.shutdown_calls++;
    g_nvme_mock.keep_running_at_shutdown = *g_nvme_mock.keep_running_ptr;
    return g_nvme_mock.shutdown_ok;
}

static bool mock_nvme_post_m4(void)
{
    return g_nvme_mock.post_m4;
}

static u64 mock_nvme_high_water(void)
{
    return g_nvme_mock.hw_current;
}

static int mock_nvme_load(struct sep_xarm_store *store)
{
    g_nvme_mock.load_calls++;
    memset(store, 0, sizeof(*store));
    /* Simulate transient xART scan allocation past nvme_init() high water. */
    g_nvme_mock.hw_current += 0x100000ULL;
    if (g_nvme_mock.load_alloc_record) {
        store->records[0].data = calloc(1, 32);
        assert(store->records[0].data != NULL);
        store->records[0].len = 32;
        store->count = 1;
    }
    return g_nvme_mock.load_ret;
}

static void mock_nvme_while_up(void *arg)
{
    (void)arg;
    g_nvme_mock.while_up_calls++;
    g_nvme_mock.while_up_saw_nvme_up =
        *g_nvme_mock.keep_running_ptr || g_nvme_mock.init_calls > g_nvme_mock.shutdown_calls;
    g_nvme_mock.while_up_before_load = g_nvme_mock.load_calls == 0;
}

static void test_xarm_nvme_handoff_policy(void)
{
    static const struct sep_xarm_nvme_ops ops = {
        .init = mock_nvme_init,
        .shutdown = mock_nvme_shutdown,
        .post_m4 = mock_nvme_post_m4,
        .high_water = mock_nvme_high_water,
        .load = mock_nvme_load,
    };
    struct sep_xarm_store store;
    bool keep;
    u64 retained_hi;

    /* 1. Post-M4 U-Boot (started_here=true): must keep ANS running before shutdown and record
     * nvme_init() high-water mark (excluding transient xART scan allocations). */
    keep = false;
    retained_hi = 0xdeadbeefULL;
    g_nvme_mock = (struct mock_xarm_nvme_state){
        .post_m4 = true,
        .init_ok = true,
        .shutdown_ok = true,
        .load_ret = 0,
        .keep_running_ptr = &keep,
        .hw_after_init = 0x802400000ULL,
        .hw_current = 0x802000000ULL,
    };
    check(sep_xarm_load_nvme_with_ops(&ops, &keep, &retained_hi, &store) == 0 &&
              g_nvme_mock.init_calls == 1 && g_nvme_mock.shutdown_calls == 1 && keep &&
              g_nvme_mock.keep_running_at_shutdown && retained_hi == 0x802400000ULL,
          "post-M4 U-Boot keeps ANS live before nvme_shutdown and records nvme_init high-water");

    /* 2. Post-M4 U-Boot when xART load fails: STILL keeps ANS running and records high-water. */
    keep = false;
    retained_hi = 0;
    g_nvme_mock = (struct mock_xarm_nvme_state){
        .post_m4 = true,
        .init_ok = true,
        .shutdown_ok = true,
        .load_ret = -1,
        .keep_running_ptr = &keep,
        .hw_after_init = 0x802500000ULL,
        .hw_current = 0x802000000ULL,
    };
    check(sep_xarm_load_nvme_with_ops(&ops, &keep, &retained_hi, &store) == -1 &&
              g_nvme_mock.init_calls == 1 && g_nvme_mock.shutdown_calls == 1 && keep &&
              g_nvme_mock.keep_running_at_shutdown && retained_hi == 0x802500000ULL,
          "post-M4 U-Boot xART miss still keeps ANS live and reserves nvme_init buffers");

    /* 3. M1-M3 (post_m4=false): normal shutdown with keep_running=false and retained_hi=0. */
    keep = false;
    retained_hi = 0xdeadbeefULL;
    g_nvme_mock = (struct mock_xarm_nvme_state){
        .post_m4 = false,
        .init_ok = true,
        .shutdown_ok = true,
        .load_ret = 0,
        .keep_running_ptr = &keep,
        .hw_after_init = 0x802400000ULL,
        .hw_current = 0x802000000ULL,
    };
    check(sep_xarm_load_nvme_with_ops(&ops, &keep, &retained_hi, &store) == 0 &&
              g_nvme_mock.init_calls == 1 && g_nvme_mock.shutdown_calls == 1 && !keep &&
              !g_nvme_mock.keep_running_at_shutdown && retained_hi == 0,
          "M1-M3 shuts NVMe down normally without marking keep_running");

    /* 4. Direct boot= (keep_running=true): never re-inits or shuts down NVMe. */
    keep = true;
    retained_hi = 0xdeadbeefULL;
    g_nvme_mock = (struct mock_xarm_nvme_state){
        .post_m4 = true,
        .init_ok = true,
        .shutdown_ok = true,
        .load_ret = 0,
        .keep_running_ptr = &keep,
        .hw_after_init = 0x802400000ULL,
        .hw_current = 0x802000000ULL,
    };
    check(sep_xarm_load_nvme_with_ops(&ops, &keep, &retained_hi, &store) == 0 &&
              g_nvme_mock.init_calls == 0 && g_nvme_mock.shutdown_calls == 0 && keep &&
              retained_hi == 0,
          "already-live NVMe session skips init/shutdown and leaves retained_hi=0");

    /* 5. nvme_shutdown() failure frees loaded records and returns -1. */
    keep = false;
    retained_hi = 0;
    g_nvme_mock = (struct mock_xarm_nvme_state){
        .post_m4 = true,
        .init_ok = true,
        .shutdown_ok = false,
        .load_ret = 0,
        .load_alloc_record = true,
        .keep_running_ptr = &keep,
        .hw_after_init = 0x802600000ULL,
        .hw_current = 0x802000000ULL,
    };
    check(sep_xarm_load_nvme_with_ops(&ops, &keep, &retained_hi, &store) == -1 &&
              store.count == 0 && g_nvme_mock.shutdown_calls == 1 && keep &&
              retained_hi == 0x802600000ULL,
          "nvme_shutdown failure frees loaded xART store and returns -1");

    /* 6. The while_up hook (ESP OS identity read) runs inside the NVMe window, before the load. */
    struct sep_xarm_nvme_ops hooked = ops;
    hooked.while_up = mock_nvme_while_up;
    keep = false;
    g_nvme_mock = (struct mock_xarm_nvme_state){
        .post_m4 = false,
        .init_ok = true,
        .shutdown_ok = true,
        .keep_running_ptr = &keep,
    };
    check(sep_xarm_load_nvme_with_ops(&hooked, &keep, &retained_hi, &store) == 0 &&
              g_nvme_mock.while_up_calls == 1 && g_nvme_mock.while_up_saw_nvme_up &&
              g_nvme_mock.while_up_before_load && g_nvme_mock.shutdown_calls == 1,
          "M1-M3: while_up runs once after nvme_init, before the xART load and the shutdown");
    keep = false;
    g_nvme_mock = (struct mock_xarm_nvme_state){
        .post_m4 = false,
        .init_ok = false,
        .keep_running_ptr = &keep,
    };
    check(sep_xarm_load_nvme_with_ops(&hooked, &keep, &retained_hi, &store) == -1 &&
              g_nvme_mock.while_up_calls == 0,
          "while_up does not run when nvme_init fails");
    keep = true;
    g_nvme_mock = (struct mock_xarm_nvme_state){
        .post_m4 = true,
        .init_ok = true,
        .shutdown_ok = true,
        .keep_running_ptr = &keep,
    };
    check(sep_xarm_load_nvme_with_ops(&hooked, &keep, &retained_hi, &store) == 0 &&
              g_nvme_mock.while_up_calls == 1 && g_nvme_mock.init_calls == 0,
          "already-live NVMe: while_up still runs, without a second init");
}

/*
 * Builds a DT whose root children are /reserved-memory (when resv_first is set), /chosen with an
 * APFS preboot UUID, then /reserved-memory (when resv_last is set).
 */
static void build_uuid_fixture(void *dt, int size, bool resv_first, bool resv_last)
{
    static const char uuid[] = "01234567-89ab-cdef-0123-456789abcdef";
    assert(!fdt_create(dt, size));
    assert(!fdt_finish_reservemap(dt));
    assert(!fdt_begin_node(dt, ""));
    for (int pass = 0; pass < 3; pass++) {
        if ((pass == 0 && resv_first) || (pass == 2 && resv_last)) {
            assert(!fdt_begin_node(dt, "reserved-memory"));
            assert(!fdt_property_u32(dt, "#address-cells", 2));
            assert(!fdt_property_u32(dt, "#size-cells", 2));
            assert(!fdt_property(dt, "ranges", "", 0));
            assert(!fdt_end_node(dt));
        } else if (pass == 1) {
            assert(!fdt_begin_node(dt, "chosen"));
            assert(!fdt_property(dt, "apfs-preboot-uuid", uuid, sizeof(uuid)));
            assert(!fdt_end_node(dt));
        }
    }
    assert(!fdt_end_node(dt));
    assert(!fdt_finish(dt));
    assert(!fdt_open_into(dt, dt, size));
}

/* J713 and J413 put /reserved-memory before /chosen: reserving the DART tables moves /chosen. */
static void test_dart_reservation_keeps_os_uuid(void)
{
    static const u8 want[16] = {0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef,
                                0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef};
    static const char *const layouts[] = {"/reserved-memory before /chosen",
                                          "/reserved-memory after /chosen",
                                          "no /reserved-memory yet"};
    const u64 pages[3] = {0x9f0000000ULL, 0x9f0004000ULL, 0x9f0008000ULL};
    for (int layout = 0; layout < 3; layout++) {
        u8 dt[16384] ALIGNED(8);
        build_uuid_fixture(dt, sizeof(dt), layout == 0, layout == 1);
        int before = fdt_path_offset(dt, "/chosen");
        struct sep_xarm_ctx xc = {0};
        int ret = sep_csr_reserve_dart_read_uuid(dt, pages, 3, &xc);
        int resv = fdt_path_offset(dt, "/reserved-memory");
        char msg[96];
        snprintf(msg, sizeof(msg), "DART tables reserved and OS UUID still read (%s)",
                 layouts[layout]);
        check(!ret && xc.has_os_uuid && !memcmp(xc.os_uuid, want, 16) && resv >= 0 &&
                  fdt_subnode_offset(dt, resv, "aurora-sep-dart@9f0004000") >= 0,
              msg);
        if (layout != 1)
            check(fdt_path_offset(dt, "/chosen") != before, "the reservations moved /chosen");
    }

    u8 dt[16384] ALIGNED(8);
    build_uuid_fixture(dt, sizeof(dt), true, false);
    int chosen = fdt_path_offset(dt, "/chosen");
    assert(!fdt_delprop(dt, chosen, "apfs-preboot-uuid"));
    struct sep_xarm_ctx xc = {.has_os_uuid = true};
    check(!sep_csr_reserve_dart_read_uuid(dt, pages, 0, &xc) && !xc.has_os_uuid,
          "no preboot UUID leaves the OS UUID unavailable");
}

/* The inherited policy is sticky, so this test runs after the other tests. */
static void test_trusted_required_policy(void)
{
    u8 dt[16384] ALIGNED(8);
    build_fixture(dt, sizeof(dt), false);
    int chosen = fdt_path_offset(dt, "/chosen");
    sep_csr_reset();
    assert(!sep_csr_record(AURORA_MBL_EVENT_INITRAMFS, 6, "initramfs", "test", 4));
    check(!secboot_refuses_unverified(), "ordinary host fixture is measured-only");
    check(!sep_csr_stage2_finish(dt), "optional measurement stays compatible");
    assert(!fdt_setprop_empty(dt, chosen, "aurora,sep-csr-required"));
    check(sep_csr_stage2_finish(dt), "explicit required refuses unavailable handoff");
    assert(!fdt_delprop(dt, chosen, "aurora,sep-csr-required"));
    secboot_note_chosen("chosen.aurora,measure-0=stage1;enforce;fixture");
    check(secboot_refuses_unverified(), "inherited enforcing policy is sticky");
    check(sep_csr_stage2_finish(dt), "inherited enforcing refuses unavailable handoff");
    sep_csr_reset();
}

int main(int argc, char **argv)
{
    const char *dump_path = NULL;
    if (argc == 3 && strcmp(argv[1], "--dump-mbl") == 0)
        dump_path = argv[2];

    test_abi_and_uuid();
    test_hashes();
    test_hash_boundaries();
    test_incomplete_log();
    test_mbl_serialization(dump_path);
    test_sks_wire_encoding();
    test_secboot_import();
    test_attach_policy();
    test_attach_kernel_gate();
    test_os_identity_file();
    test_dart_reservation_keeps_os_uuid();
    test_shmem_and_mock_attach();
    test_cold_sep_boot();
    test_xarm_apfs_and_service();
    test_xarm_nvme_handoff_policy();
    test_trusted_required_policy();

    if (failures) {
        fprintf(stderr, "sep_csr host tests: %d failure(s)\n", failures);
        return 1;
    }
    printf("sep_csr host tests: all passed\n");
    return 0;
}
