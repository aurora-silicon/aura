/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_GPU_FW_H
#define HV_WINDOWS_GPU_FW_H

#include "../../types.h"

/*
 * /chosen/aura,windows-gpu-fw-v1 wire layout (see docs/windows-gpu-fw.md).
 *
 * All integer fields are little-endian:
 *   - build != 0: digest is the matched normalized SHA-256 for that build;
 *   - build == 0: digest is the raw unnormalized __TEXT SHA-256.
 */
#define HV_WINDOWS_GPU_FW_PROPERTY "aura,windows-gpu-fw-v1"

#define T8142_GPU_FW_26B123 0x0026b123U
#define T8142_GPU_FW_26C62  0x00026c62U
#define T8152_GPU_FW_26A428 0x0026a428U
#define T8152_GPU_FW_26B123 0x0026b123U
#define T8152_GPU_FW_26C62  0x00026c62U
#define T8152_GPU_FW_PUBLIC 0x00815201U

struct windows_gpu_fw {
    u32 build;
    u32 text_size;
    u64 text_phys;
    u8 digest[32];
} PACKED;

/* Measure contiguous gfx-asc + gfx1-asc __TEXT into *fw. Returns false if unavailable. */
bool hv_windows_gpu_fw_measure(struct windows_gpu_fw *fw);

/* Insert or overwrite a property in a writable ADT buffer copy. */
bool hv_windows_adt_set_or_insert(u8 *buf, size_t *size, size_t capacity, const char *path,
                                  const char *name, const void *val, u32 val_len);

#endif
