/* SPDX-License-Identifier: MIT */
/*
 * Measure the iBoot-loaded dual-ASC GPU firmware __TEXT (gfx-asc + gfx1-asc)
 * and identify known builds for /chosen/aura,windows-gpu-fw-v1.
 * See docs/windows-gpu-fw.md for the wire format and digest semantics.
 */
#include "windows_gpu_fw.h"

#include "adt.h"
#include "exception.h"
#include "malloc.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define GPU_FW_MAX_TEXT_SIZE (16U << 20)

struct t8142_gpu_fw_build {
    u32 build;
    u32 text_size;
    u32 entropy[2][2];
    u32 fill[8][2];
    u8 sha[32];
};

static const struct t8142_gpu_fw_build t8142_gpu_fw_builds[] = {
    {T8142_GPU_FW_26B123,
     0x9c000,
     {{0x49d54, 0x49e37}, {0x997e4, 0x998c7}},
     {{0x224, 4},
      {0x23c, 8},
      {0x49614, 0x740},
      {0x49d54, 0x231},
      {0x50224, 4},
      {0x5023c, 8},
      {0x990a4, 0x740},
      {0x997e4, 0x231}},
     {0xe3, 0xab, 0x32, 0x7b, 0x73, 0x1b, 0xf2, 0xf1, 0x74, 0x9b, 0x04,
      0x44, 0x1f, 0x5c, 0xb5, 0xab, 0xfc, 0x23, 0xf3, 0x41, 0xc3, 0x99,
      0x72, 0x8e, 0x2c, 0xb4, 0x6f, 0x68, 0xb1, 0x7a, 0x39, 0xb9}},
    /* macOS 27.3 (26C60 and 26C62 share identical armfw_g17g/armfw1_g17g, RTKit-3514.60.8):
     * c000+c010 (production C0), b000+b010 (B0), and a000+a010 (A0). */
    {T8142_GPU_FW_26C62,
     0x9c000,
     {{0x49d6c, 0x49e4f}, {0x997e4, 0x998c7}},
     {{0x224, 4},
      {0x23c, 8},
      {0x4962c, 0x740},
      {0x49d6c, 0x231},
      {0x50224, 4},
      {0x5023c, 8},
      {0x990a4, 0x740},
      {0x997e4, 0x231}},
     {0x91, 0x48, 0x28, 0x06, 0x28, 0x6b, 0x3a, 0x35, 0x44, 0x57, 0x0a,
      0x2e, 0xae, 0x58, 0xcc, 0xb8, 0x4a, 0x69, 0x14, 0xc9, 0x5e, 0xc4,
      0xe3, 0xae, 0x26, 0xc6, 0x32, 0x14, 0xc4, 0x8f, 0x16, 0xc0}},
    {T8142_GPU_FW_26C62,
     0x9c000,
     {{0x49d6c, 0x49e4f}, {0x997e4, 0x998c7}},
     {{0x224, 4},
      {0x23c, 8},
      {0x4962c, 0x740},
      {0x49d6c, 0x231},
      {0x50224, 4},
      {0x5023c, 8},
      {0x990a4, 0x740},
      {0x997e4, 0x231}},
     {0x3d, 0x6a, 0xab, 0xd4, 0x23, 0xa6, 0x11, 0x58, 0x37, 0x3a, 0x85,
      0x9a, 0x2b, 0xaa, 0xb4, 0x9d, 0xc6, 0x3f, 0xc7, 0xb9, 0xcf, 0x2e,
      0x21, 0x4f, 0x38, 0x86, 0x0d, 0x6f, 0xfd, 0xa8, 0xf4, 0x98}},
    {T8142_GPU_FW_26C62,
     0x9c000,
     {{0x49d6c, 0x49e4f}, {0x997e4, 0x998c7}},
     {{0x224, 4},
      {0x23c, 8},
      {0x4962c, 0x740},
      {0x49d6c, 0x231},
      {0x50224, 4},
      {0x5023c, 8},
      {0x990a4, 0x740},
      {0x997e4, 0x231}},
     {0x44, 0x34, 0xbb, 0x15, 0x14, 0xe7, 0x8a, 0xb2, 0x70, 0x4b, 0xb6,
      0x4e, 0xe4, 0xfa, 0xc3, 0xf0, 0xbf, 0x19, 0x63, 0xae, 0xf3, 0xc2,
      0x55, 0xe0, 0xf3, 0xf9, 0x34, 0x7b, 0xfb, 0x31, 0x46, 0xba}},
};

extern void aura_sha256(const void *data, size_t size, u8 digest[32]);

/* A role's __TEXT from its ASC node's first segment-ranges entry, named __TEXT. */
static bool gpu_fw_read_text_range(const char *path, u64 *phys, u32 *size)
{
    int node = adt_path_offset(adt, path);
    u32 len = 0;
    const struct adt_segment_ranges *seg =
        node < 0 ? NULL : adt_getprop(adt, node, "segment-ranges", &len);
    if (!seg || len < sizeof(*seg) || len % sizeof(*seg))
        return false;
    const char *names = adt_getprop(adt, node, "segment-names", &len);
    if (!names || len < 6 || memcmp(names, "__TEXT", 6) || (len > 6 && names[6] != ';' && names[6] != '\0'))
        return false;
    *phys = seg[0].phys;
    *size = seg[0].size;
    return *phys && *size && !(*phys & (SZ_16K - 1));
}

/* Public T8152 (G18G) __TEXT structural check: look for the Apple RTKit
 * TLV records _COS (u32 == 0x8152) and dArW inside the copied __TEXT bytes.
 * Requires no proprietary hashes or private build tables. */
static bool gpu_fw_check_t8152_tlvs(const u8 *buf, size_t len)
{
    bool saw_cos = false;
    bool saw_darw = false;

    if (!buf || len < 16)
        return false;
    for (size_t off = 0; off + 12 <= len; off += 4) {
        if (!saw_cos && !memcmp(buf + off, "_COS", 4)) {
            u32 tlv_len = 0, val = 0;
            memcpy(&tlv_len, buf + off + 4, 4);
            memcpy(&val, buf + off + 8, 4);
            if (tlv_len == 4 && val == 0x8152U)
                saw_cos = true;
        }
        if (!saw_darw && !memcmp(buf + off, "dArW", 4)) {
            u32 tlv_len = 0;
            memcpy(&tlv_len, buf + off + 4, 4);
            if (tlv_len >= 4 && tlv_len <= 64 && off + 8 + tlv_len <= len)
                saw_darw = true;
        }
        if (saw_cos && saw_darw)
            return true;
    }
    return false;
}

/* Check the +0x200 image-info header RTKit version string for macOS 27.3
 * (RTKit 3514.60.* or newer) without hardcoding proprietary digests. */
static bool gpu_fw_is_rtkit_27_3(const u8 *buf, size_t len)
{
    u32 magic = 0, ver = 0, rtk_off = 0;

    if (!buf || len < 0x210)
        return false;
    memcpy(&magic, buf + 0x204, 4);
    memcpy(&ver, buf + 0x208, 4);
    memcpy(&rtk_off, buf + 0x20c, 4);
    if (magic != 0x64697575U || ver != 5U || rtk_off >= len)
        return false;

    size_t max_scan = len - rtk_off;
    if (max_scan > 128)
        max_scan = 128;
    const char *s = (const char *)(buf + rtk_off);
    for (size_t i = 0; i + 8 < max_scan && s[i]; i++) {
        if (s[i] == '-' && !memcmp(s + i + 1, "3514.", 5)) {
            u32 minor = 0;
            size_t j = i + 6;
            if (j >= max_scan || s[j] < '0' || s[j] > '9')
                return false;
            while (j < max_scan && s[j] >= '0' && s[j] <= '9') {
                minor = minor * 10U + (u32)(s[j] - '0');
                j++;
            }
            return minor >= 60U;
        }
    }
    return false;
}

bool hv_windows_gpu_fw_measure(struct windows_gpu_fw *fw)
{
    u64 gfx = 0, gfx1 = 0;
    u32 gfx_size = 0, gfx1_size = 0;
    bool contiguous;

    if (!fw)
        return false;
    memset(fw, 0, sizeof(*fw));
    if (!gpu_fw_read_text_range("/arm-io/gfx-asc", &gfx, &gfx_size) ||
        !gpu_fw_read_text_range("/arm-io/gfx1-asc", &gfx1, &gfx1_size) ||
        gfx_size + gfx1_size < gfx_size || gfx_size + gfx1_size > GPU_FW_MAX_TEXT_SIZE) {
        printf("HV: GPU firmware: missing gfx/gfx1 __TEXT in the ADT\n");
        return false;
    }
    contiguous = (gfx1 == gfx + gfx_size);
    if (!contiguous && chip_id != T8152) {
        printf("HV: GPU firmware: no contiguous gfx/gfx1 __TEXT in the ADT\n");
        return false;
    }
    fw->text_phys = gfx;
    fw->text_size = gfx_size + gfx1_size;

    u8 *raw = malloc(fw->text_size);
    u8 *work = malloc(fw->text_size);
    if (!raw || !work) {
        printf("HV: GPU firmware: no memory for 0x%x byte copy\n", fw->text_size);
        free(work);
        free(raw);
        return false;
    }

    enum exc_guard_t guard = exc_guard;
    int faults = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    if (contiguous) {
        memcpy(raw, (const void *)gfx, fw->text_size);
    } else {
        memcpy(raw, (const void *)gfx, gfx_size);
        memcpy(raw + gfx_size, (const void *)gfx1, gfx1_size);
    }
    exc_guard = guard;
    if (exc_count != faults) {
        printf("HV: GPU firmware: __TEXT 0x%lx+0x%x (gfx1 0x%lx+0x%x) faulted\n", gfx, gfx_size,
               gfx1, gfx1_size);
        free(work);
        free(raw);
        return false;
    }

    /* Without a known build match, fw->digest stays the raw unnormalized SHA-256. */
    aura_sha256(raw, fw->text_size, fw->digest);

    if (chip_id == T8152) {
        if (gfx_size >= 0x40000U && gfx1_size >= 0x40000U &&
            gpu_fw_check_t8152_tlvs(raw, gfx_size) &&
            gpu_fw_check_t8152_tlvs(raw + gfx_size, gfx1_size)) {
            if (gfx_size == 0x50000U && gfx1_size == 0x54000U) {
                fw->build = gpu_fw_is_rtkit_27_3(raw, gfx_size) ? T8152_GPU_FW_26C62
                                                                : T8152_GPU_FW_26B123;
            } else {
                fw->build = T8152_GPU_FW_PUBLIC;
            }
        }
    } else {
        for (size_t b = 0; b < ARRAY_SIZE(t8142_gpu_fw_builds); b++) {
            const struct t8142_gpu_fw_build *k = &t8142_gpu_fw_builds[b];
            static const char tags[2][4] = {"GKTS", "ECAP"};
            bool records = k->text_size == fw->text_size;

            for (int r = 0; records && r < 2; r++) {
                for (int t = 0; records && t < 2; t++) {
                    u32 off = k->entropy[r][t];
                    records = off <= fw->text_size && fw->text_size - off >= 16 &&
                              !memcmp(raw + off, tags[t], 4) && raw[off + 4] == 8 &&
                              !raw[off + 5] && !raw[off + 6] && !raw[off + 7];
                }
            }
            if (!records)
                continue;

            /* Normalize on a fresh copy of raw so later entries and fallback digest stay pristine. */
            memcpy(work, raw, fw->text_size);
            for (int r = 0; r < 2; r++)
                for (int t = 0; t < 2; t++)
                    memset(work + k->entropy[r][t] + 8, 0, 8);
            for (int i = 0; i < 8; i++) {
                u32 off = k->fill[i][0];
                u32 len = k->fill[i][1];
                if (off <= fw->text_size && len <= fw->text_size - off)
                    memset(work + off, 0, len);
            }

            u8 cand[32];
            aura_sha256(work, fw->text_size, cand);
            if (!memcmp(cand, k->sha, sizeof(cand))) {
                fw->build = k->build;
                memcpy(fw->digest, cand, sizeof(fw->digest));
                break;
            }
        }
    }

    free(work);
    free(raw);

    printf("HV: GPU firmware __TEXT 0x%lx+0x%x build 0x%x, digest ", fw->text_phys, fw->text_size,
           fw->build);
    for (int i = 0; i < 32; i++)
        printf("%02x", fw->digest[i]);
    printf("\n");
    return true;
}

bool hv_windows_adt_set_or_insert(u8 *buf, size_t *size, size_t capacity, const char *path,
                                  const char *name, const void *val, u32 val_len)
{
    int node = adt_path_offset(buf, path);
    if (node < 0)
        return false;

    u32 existing_len = 0;
    if (adt_getprop(buf, node, name, &existing_len) && existing_len == val_len)
        return adt_setprop(buf, node, name, (void *)val, val_len) == (int)val_len;

    u32 rec_len = 32u + 4u + ALIGN_UP(val_len, 4u);
    if (*size + rec_len > capacity)
        return false;

    size_t insert_off = (size_t)node + sizeof(struct adt_node_hdr);
    memmove(buf + insert_off + rec_len, buf + insert_off, *size - insert_off);
    memset(buf + insert_off, 0, rec_len);
    size_t nlen = strlen(name);
    if (nlen >= 32)
        nlen = 31;
    memcpy(buf + insert_off, name, nlen);
    memcpy(buf + insert_off + 32, &val_len, 4);
    if (val_len)
        memcpy(buf + insert_off + 36, val, val_len);

    struct adt_node_hdr hdr;
    memcpy(&hdr, buf + node, sizeof(hdr));
    hdr.property_count += 1;
    memcpy(buf + node, &hdr, sizeof(hdr));
    *size += rec_len;
    return true;
}
