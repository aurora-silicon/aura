/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef KBOOT_GPU_HANDOFF_H
#define KBOOT_GPU_HANDOFF_H

#include "types.h"

/*
 * T6000/G13S preboot initdata handoff for the Windows personality.
 *
 * The ABI is the AppleAgxGpu stamp and geometry contract in
 * drivers/AppleAgxGpu/cores/agx-initdata-core/agx_initdata.h (signature
 * "AGG1", 160-byte stamps at map_size - 160, builder arm 3 = G13/V13.5).
 * The placement is m1n1's canonical reservation: DRAM top - 0x400000 -
 * (0x8000 + 0x4000 + 0x14000), 16 KiB aligned, published on /arm-io/sgx as
 * hw-data-a/b and gpu-globals base/size.
 */
#define GPU_HANDOFF_T6000_HWDATA_A_SIZE 0x421c
#define GPU_HANDOFF_T6000_HWDATA_B_SIZE 0x1884
#define GPU_HANDOFF_T6000_GLOBALS_SIZE 0x12394
#define GPU_HANDOFF_T6000_HWDATA_A_MAP  0x8000
#define GPU_HANDOFF_T6000_HWDATA_B_MAP  0x4000
#define GPU_HANDOFF_T6000_GLOBALS_MAP   0x14000
#define GPU_HANDOFF_T6000_RESERVATION_SIZE                                                         \
    (GPU_HANDOFF_T6000_HWDATA_A_MAP + GPU_HANDOFF_T6000_HWDATA_B_MAP +                             \
     GPU_HANDOFF_T6000_GLOBALS_MAP)
#define GPU_HANDOFF_T6000_TOP_MARGIN 0x400000

bool kboot_gpu_handoff_t6000_applies(u32 chip_id, u32 compat_maj, u32 compat_min, size_t data_a_size,
                                     size_t data_b_size, size_t globals_size);

int kboot_gpu_handoff_t6000_reserve(void *dt, u64 *base);

int kboot_gpu_handoff_t6000_publish(u64 base, const void *data_a, size_t data_a_size,
                                    const void *data_b, size_t data_b_size, const void *globals,
                                    size_t globals_size);

/*
 * AGBP v1 (GpuBackingPool.h, KMD agxw_backing_pool.h): 16 KiB header plus a
 * native-16K pool (2.5 GiB when guest RAM >= 8 GiB, 1 GiB otherwise) at the
 * top of the Mu RAM window. Returns the reservation base and shrinks
 * cur_boot_args.mem_size to it, or 0.
 */
u64 kboot_gpu_agbp_t6000_reserve(void *dt, u64 initdata_base, u64 initdata_size);
int kboot_gpu_handoff_t6000_reserve_guest_top(u64 *base);

#endif
