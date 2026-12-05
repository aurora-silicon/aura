/* SPDX-License-Identifier: MIT */
#ifndef __GFX_FW_IMAGE_INFO_H__
#define __GFX_FW_IMAGE_INFO_H__

#include "firmware.h"
#include "string.h"

#define GFX_FW_HDR_OFFSET  0x4200
#define GFX_FW_HDR_BRANCH  0x14000011
#define GFX_FW_HDR_MAGIC   0x64697575
#define GFX_FW_HDR_VER     5
#define GFX_FW_HDR_SIZE    0x38
#define GFX_FW_VERSION_MAX 64

/* The 27.2 images: the same header at another __TEXT offset, behind a longer branch */
#define GFX_FW_HDR_OFFSET_27     0x200
#define GFX_FW_HDR_IS_BRANCH(op) (((op) & 0xfc000000) == 0x14000000) /* A64 B <label> */

static inline int gfx_fw_hex_digit(char ch)
{
    if (ch >= '0' && ch <= '9')
        return ch - '0';
    if (ch >= 'a' && ch <= 'f')
        return ch - 'a' + 10;
    if (ch >= 'A' && ch <= 'F')
        return ch - 'A' + 10;
    return -1;
}

static inline bool gfx_fw_parse_uuid_hex(const char *text, int len, u8 uuid[16])
{
    if (!text || !uuid || len != 33 || text[32] != '\0')
        return false;
    for (int i = 0; i < 16; i++) {
        int hi = gfx_fw_hex_digit(text[2 * i]);
        int lo = gfx_fw_hex_digit(text[2 * i + 1]);
        if (hi < 0 || lo < 0)
            return false;
        uuid[i] = (hi << 4) | lo;
    }
    return true;
}

/* The fields after the branch; the caller has checked the branch for the header's place. */
static inline bool gfx_fw_parse_image_fields(const u32 hdr[GFX_FW_HDR_SIZE / 4], u32 segment_size,
                                             struct gfx_fw_image_info *out)
{
    if (hdr[1] != GFX_FW_HDR_MAGIC || hdr[2] != GFX_FW_HDR_VER || !hdr[13] ||
        hdr[13] > segment_size || hdr[11] > hdr[13] || hdr[12] > hdr[13] - hdr[11])
        return false;

    struct gfx_fw_image_info found = {
        .rtkit_version_offset = hdr[3],
        .patchbay_offset = hdr[11],
        .patchbay_size = hdr[12],
        .text_size = hdr[13],
    };
    memcpy(found.uuid, &hdr[5], sizeof(found.uuid));
    *out = found;
    return true;
}

/* Parse an already-read image-info header; it is an identity, not ABI approval. */
static inline bool gfx_fw_parse_image_info(const u32 hdr[GFX_FW_HDR_SIZE / 4], u32 segment_size,
                                           struct gfx_fw_image_info *out)
{
    return hdr && out && hdr[0] == GFX_FW_HDR_BRANCH &&
           gfx_fw_parse_image_fields(hdr, segment_size, out);
}

/* The same for the header of a 27.2 image, read at GFX_FW_HDR_OFFSET_27 */
static inline bool gfx_fw_parse_image_info_27(const u32 hdr[GFX_FW_HDR_SIZE / 4], u32 segment_size,
                                              struct gfx_fw_image_info *out)
{
    return hdr && out && GFX_FW_HDR_IS_BRANCH(hdr[0]) &&
           gfx_fw_parse_image_fields(hdr, segment_size, out);
}

/* Whether `text` is the 8-4-4-4-12 digit string (and its NUL) of `uuid`, as an ADT uuid is */
static inline bool gfx_fw_uuid_is(const u8 uuid[16], const char *text, u32 len)
{
    if (!uuid || !text || len != 37 || text[36])
        return false;
    for (u32 i = 0, n = 0; i < 36; i++) {
        if (i == 8 || i == 13 || i == 18 || i == 23) {
            if (text[i] != '-')
                return false;
            continue;
        }
        int digit = gfx_fw_hex_digit(text[i]);
        if (digit < 0 || digit != ((n & 1) ? uuid[n / 2] & 0xf : uuid[n / 2] >> 4))
            return false;
        n++;
    }
    return true;
}

/* Accept only one bounded, printable RTKit version string. Never infer ABI. */
static inline bool gfx_fw_parse_rtkit_version(const u8 bytes[GFX_FW_VERSION_MAX],
                                              char out[GFX_FW_VERSION_MAX])
{
    if (!bytes || !out || memcmp(bytes, "RTKit-", 6))
        return false;
    for (size_t i = 0; i < GFX_FW_VERSION_MAX; i++) {
        if (bytes[i] == 0) {
            if (i <= 6)
                return false;
            memcpy(out, bytes, i + 1);
            return true;
        }
        if (bytes[i] < 0x20 || bytes[i] > 0x7e)
            return false;
    }
    return false;
}

#endif
