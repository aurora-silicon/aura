/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "kboot_gpu_handoff.h"

#include "adt.h"
#include "malloc.h"
#include "memory.h"
#include "soc.h"
#include "string.h"
#include "tinf/tinf.h"
#include "utils.h"
#include "xnuboot.h"

#include "libfdt/libfdt.h"

#define GPU_HANDOFF_SIGNATURE     0x31474741u /* "AGG1" */
#define GPU_HANDOFF_VERSION       1u
#define GPU_HANDOFF_STRUCT_SIZE   160u
#define GPU_HANDOFF_GENERATOR_ABI 1u

#define GPU_HANDOFF_ROLE_HWDATA_A 0u
#define GPU_HANDOFF_ROLE_HWDATA_B 1u
#define GPU_HANDOFF_ROLE_GLOBALS  2u

/* agx_initdata.h NTASI_AGX_HANDOFF_BUILDER_G13_V13_5. */
#define GPU_HANDOFF_BUILDER_G13_V13_5 3u

/* rust/src/gpu/hw/mod.rs: GpuCore::G13S = 12, GpuVariant::S = 'S'. */
#define GPU_HANDOFF_T6000_CORE 12u
#define GPU_HANDOFF_T6000_VARIANT 0x53u

#define GPU_HANDOFF_SGX_ID_VERSION 0xd04000
#define GPU_HANDOFF_SGX_ID_COUNTS  0xd04010
#define GPU_HANDOFF_SGX_ID_CLUSTER 0xd0401c

struct gpu_handoff_stamp {
    u32 signature;
    u16 version;
    u16 structure_size;
    u32 generator_abi;
    u32 role;
    u32 chip_id;
    u32 gpu_gen;
    u32 gpu_variant;
    u32 gpu_core;
    u32 gpu_rev_id;
    u32 num_cores;
    u32 firmware_compat_maj;
    u32 firmware_compat_min;
    u32 builder_arm;
    u32 os_firmware_0;
    u32 os_firmware_1;
    u32 os_firmware_2;
    u32 hwdata_a_size;
    u32 hwdata_b_size;
    u32 globals_size;
    u32 hwdata_a_map_size;
    u32 hwdata_b_map_size;
    u32 globals_map_size;
    u32 reserved0;
    u32 reserved1;
    u64 reservation_base;
    u64 reservation_size;
    u64 hwdata_a_base;
    u64 hwdata_b_base;
    u64 globals_base;
    u32 hwdata_a_crc32;
    u32 hwdata_b_crc32;
    u32 globals_crc32;
    u32 reserved2;
    u32 reserved3;
    u32 stamp_crc32;
} PACKED;

_Static_assert(sizeof(struct gpu_handoff_stamp) == GPU_HANDOFF_STRUCT_SIZE,
               "AGG1 stamp must match AppleAgxGpu agx_initdata.h");

struct gpu_handoff_adt_prop {
    const char *name;
    u64 value;
};

static u32 gpu_handoff_stamp_crc(const struct gpu_handoff_stamp *stamp)
{
    struct gpu_handoff_stamp copy = *stamp;
    copy.stamp_crc32 = 0;
    return tinf_crc32(&copy, sizeof(copy));
}

static u32 gpu_handoff_rev_id(u32 id_version)
{
    /* rust/src/gpu/initdata.rs raw_rev_to_id(). */
    switch ((id_version >> 8) & 0xff) {
        case 0x00:
            return 1; /* A0 */
        case 0x01:
            return 2; /* A1 */
        case 0x10:
            return 3; /* B0 */
        case 0x11:
            return 4; /* B1 */
        case 0x20:
            return 5; /* C0 */
        case 0x21:
            return 6; /* C1 */
        default:
            return 0;
    }
}

static bool gpu_handoff_adt_in_heap;

static bool gpu_handoff_resv_overlaps(void *dt, u64 base, u64 size)
{
    if (!dt)
        return false;
    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (resv < 0)
        return false;

    u64 end = base + size;
    int node;
    fdt_for_each_subnode(node, dt, resv)
    {
        int len;
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        if (!reg || len != 16)
            continue;
        u64 start = fdt64_ld(reg), span = fdt64_ld(reg + 1);
        if (!span || start > UINT64_MAX - span)
            continue;
        if (start < end && base < start + span)
            return true;
    }
    return false;
}

bool kboot_gpu_handoff_t6000_applies(u32 chip_id, u32 compat_maj, u32 compat_min, size_t data_a_size,
                                     size_t data_b_size, size_t globals_size)
{
    return chip_id == T6000 && compat_maj == 13 && compat_min == 5 &&
           data_a_size == GPU_HANDOFF_T6000_HWDATA_A_SIZE &&
           data_b_size == GPU_HANDOFF_T6000_HWDATA_B_SIZE &&
           globals_size == GPU_HANDOFF_T6000_GLOBALS_SIZE;
}

int kboot_gpu_handoff_t6000_reserve(void *dt, u64 *base)
{
    if (!base || !mem_size_actual || !cur_boot_args.mem_size)
        return -1;

    /* m1n1 gpu_canonical_reservation_base(): ALIGN_DOWN(phys_base, 4 GiB) + mem_size_actual. */
    u64 dram_base = cur_boot_args.phys_base & ~(0x100000000ULL - 1);
    if (dram_base > UINT64_MAX - mem_size_actual)
        return -1;
    u64 dram_top = dram_base + mem_size_actual;
    u64 span = GPU_HANDOFF_T6000_TOP_MARGIN + GPU_HANDOFF_T6000_RESERVATION_SIZE;
    if (dram_top <= span)
        return -1;

    u64 candidate = (dram_top - span) & ~(u64)(SZ_16K - 1);
    if (candidate < dram_base || candidate > UINT64_MAX - GPU_HANDOFF_T6000_RESERVATION_SIZE)
        return -1;
    if (candidate + GPU_HANDOFF_T6000_RESERVATION_SIZE > dram_top - GPU_HANDOFF_T6000_TOP_MARGIN)
        return -1;

    /* Mu's PrePi SystemMemoryTop is the end of this guest window; the handoff must be outside it. */
    if (cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size)
        return -1;
    u64 guest_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    if (candidate < guest_top)
        return -1;

    if (gpu_handoff_resv_overlaps(dt, candidate, GPU_HANDOFF_T6000_RESERVATION_SIZE))
        return -1;

    *base = candidate;
    return 0;
}

int kboot_gpu_handoff_t6000_reserve_guest_top(u64 *base)
{
    if (!base || !cur_boot_args.mem_size ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size)
        return -1;
    u64 top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    if (top < GPU_HANDOFF_T6000_RESERVATION_SIZE)
        return -1;
    u64 candidate = (top - GPU_HANDOFF_T6000_RESERVATION_SIZE) & ~(u64)(SZ_16K - 1);
    if (candidate < cur_boot_args.phys_base || candidate < cur_boot_args.top_of_kernel_data)
        return -1;
    if (cur_boot_args.video.base && cur_boot_args.video.stride && cur_boot_args.video.height) {
        u64 fb_size = (u64)cur_boot_args.video.stride * cur_boot_args.video.height;
        if (cur_boot_args.video.base < top && candidate < cur_boot_args.video.base + fb_size)
            return -1;
    }
    cur_boot_args.mem_size = candidate - cur_boot_args.phys_base;
    if (boot_args_addr) {
        memcpy((void *)(uintptr_t)boot_args_addr, &cur_boot_args, sizeof(cur_boot_args));
        dc_civac_range((void *)(uintptr_t)boot_args_addr, sizeof(cur_boot_args));
    }
    gpu_handoff_adt_in_heap = true;
    *base = candidate;
    return 0;
}

static u32 gpu_handoff_cores_per_cluster;
static u32 gpu_handoff_clusters;
static u32 gpu_handoff_revision;

static int gpu_handoff_read_identity(void)
{
    int trace[8];
    if (adt_path_offset_trace(adt, "/arm-io/sgx", trace) < 0)
        return -1;
    u64 sgx;
    if (adt_get_reg(adt, trace, "reg", 0, &sgx, NULL) < 0 || !sgx)
        return -1;

    u32 id_version = read32(sgx + GPU_HANDOFF_SGX_ID_VERSION);
    gpu_handoff_revision = gpu_handoff_rev_id(id_version);
    gpu_handoff_cores_per_cluster = read32(sgx + GPU_HANDOFF_SGX_ID_COUNTS) & 0xff;
    gpu_handoff_clusters = (read32(sgx + GPU_HANDOFF_SGX_ID_CLUSTER) >> 12) & 0xff;
    return 0;
}

static void gpu_handoff_stamp_fill(struct gpu_handoff_stamp *stamp, u32 role, u64 base,
                                   const struct gpu_handoff_adt_prop *props)
{
    memset(stamp, 0, sizeof(*stamp));
    stamp->signature = GPU_HANDOFF_SIGNATURE;
    stamp->version = GPU_HANDOFF_VERSION;
    stamp->structure_size = GPU_HANDOFF_STRUCT_SIZE;
    stamp->generator_abi = GPU_HANDOFF_GENERATOR_ABI;
    stamp->role = role;
    stamp->chip_id = 0x6000;
    stamp->gpu_gen = 13;
    stamp->gpu_variant = GPU_HANDOFF_T6000_VARIANT;
    stamp->gpu_core = GPU_HANDOFF_T6000_CORE;
    stamp->gpu_rev_id = gpu_handoff_revision;
    stamp->num_cores = gpu_handoff_cores_per_cluster * gpu_handoff_clusters;
    stamp->firmware_compat_maj = 13;
    stamp->firmware_compat_min = 5;
    stamp->builder_arm = GPU_HANDOFF_BUILDER_G13_V13_5;
    stamp->os_firmware_0 = 13;
    stamp->os_firmware_1 = 5;
    stamp->os_firmware_2 = 0;
    stamp->hwdata_a_size = GPU_HANDOFF_T6000_HWDATA_A_SIZE;
    stamp->hwdata_b_size = GPU_HANDOFF_T6000_HWDATA_B_SIZE;
    stamp->globals_size = GPU_HANDOFF_T6000_GLOBALS_SIZE;
    stamp->hwdata_a_map_size = GPU_HANDOFF_T6000_HWDATA_A_MAP;
    stamp->hwdata_b_map_size = GPU_HANDOFF_T6000_HWDATA_B_MAP;
    stamp->globals_map_size = GPU_HANDOFF_T6000_GLOBALS_MAP;
    stamp->reservation_base = base;
    stamp->reservation_size = GPU_HANDOFF_T6000_RESERVATION_SIZE;
    for (u32 i = 0; i < 6; i++) {
        u64 value = props[i].value;
        if (!strcmp(props[i].name, "hw-data-a-base"))
            stamp->hwdata_a_base = value;
        else if (!strcmp(props[i].name, "hw-data-b-base"))
            stamp->hwdata_b_base = value;
        else if (!strcmp(props[i].name, "gpu-globals-base"))
            stamp->globals_base = value;
    }
    stamp->hwdata_a_crc32 =
        tinf_crc32((const void *)(uintptr_t)stamp->hwdata_a_base, stamp->hwdata_a_size);
    stamp->hwdata_b_crc32 =
        tinf_crc32((const void *)(uintptr_t)stamp->hwdata_b_base, stamp->hwdata_b_size);
    stamp->globals_crc32 =
        tinf_crc32((const void *)(uintptr_t)stamp->globals_base, stamp->globals_size);
    stamp->stamp_crc32 = gpu_handoff_stamp_crc(stamp);
}

static size_t gpu_handoff_adt_prop_bytes(const struct adt_property *prop)
{
    return sizeof(*prop) + ALIGN_UP((size_t)prop->size, 4);
}

static int gpu_handoff_adt_node_size(const u8 *tree, size_t off, size_t limit, size_t *out)
{
    if (off > limit || limit - off < sizeof(struct adt_node_hdr))
        return -1;
    const struct adt_node_hdr *hdr = (const struct adt_node_hdr *)(tree + off);
    if (hdr->property_count == 0 || hdr->property_count > 2048 || hdr->child_count > 2048)
        return -1;

    size_t pos = off + sizeof(*hdr);
    for (u32 i = 0; i < hdr->property_count; i++) {
        if (pos > limit || limit - pos < sizeof(struct adt_property))
            return -1;
        const struct adt_property *prop = (const struct adt_property *)(tree + pos);
        size_t bytes = gpu_handoff_adt_prop_bytes(prop);
        if (bytes < sizeof(*prop) || pos > limit - bytes)
            return -1;
        pos += bytes;
    }
    for (u32 i = 0; i < hdr->child_count; i++) {
        size_t child;
        if (gpu_handoff_adt_node_size(tree, pos, limit, &child))
            return -1;
        pos += child;
    }
    *out = pos - off;
    return 0;
}

static int gpu_handoff_adt_clone(const u8 *src, size_t soff, size_t limit, u8 *dst, size_t doff,
                                 size_t cap, size_t insert_off,
                                 const struct gpu_handoff_adt_prop *extra, u32 nextra,
                                 size_t *written)
{
    if (soff > limit || limit - soff < sizeof(struct adt_node_hdr))
        return -1;
    const struct adt_node_hdr *hdr = (const struct adt_node_hdr *)(src + soff);
    u32 extra_here = soff == insert_off ? nextra : 0;
    if (doff > cap || cap - doff < sizeof(*hdr))
        return -1;

    struct adt_node_hdr out = {
        .property_count = hdr->property_count + extra_here,
        .child_count = hdr->child_count,
    };
    memcpy(dst + doff, &out, sizeof(out));

    size_t sp = soff + sizeof(*hdr), dp = doff + sizeof(out);
    for (u32 i = 0; i < hdr->property_count; i++) {
        const struct adt_property *prop = (const struct adt_property *)(src + sp);
        size_t bytes = gpu_handoff_adt_prop_bytes(prop);
        if (sp > limit - bytes || dp > cap - bytes)
            return -1;
        memcpy(dst + dp, src + sp, bytes);
        sp += bytes;
        dp += bytes;
    }
    for (u32 i = 0; i < extra_here; i++) {
        size_t bytes = sizeof(struct adt_property) + 8;
        if (dp > cap - bytes)
            return -1;
        struct adt_property *prop = (struct adt_property *)(dst + dp);
        memset(prop, 0, sizeof(*prop));
        size_t name_len = strlen(extra[i].name);
        if (name_len >= sizeof(prop->name))
            return -1;
        memcpy(prop->name, extra[i].name, name_len);
        prop->size = 8;
        memcpy(prop->value, &extra[i].value, 8);
        dp += bytes;
    }
    for (u32 i = 0; i < hdr->child_count; i++) {
        size_t child_src, child_dst;
        if (gpu_handoff_adt_node_size(src, sp, limit, &child_src))
            return -1;
        if (sp > limit - child_src)
            return -1;
        if (gpu_handoff_adt_clone(src, sp, limit, dst, dp, cap, insert_off, extra, nextra,
                                  &child_dst))
            return -1;
        sp += child_src;
        dp += child_dst;
    }
    *written = dp - doff;
    return 0;
}

static int gpu_handoff_publish_adt(const struct gpu_handoff_adt_prop *props, u32 count)
{
    int sgx = adt_path_offset(adt, "/arm-io/sgx");
    if (sgx < 0)
        return -1;

    size_t old_size = adt_get_size();
    size_t tree_size;
    if (gpu_handoff_adt_node_size(adt, 0, old_size, &tree_size))
        return -1;
    size_t extra_bytes = 0;
    for (u32 i = 0; i < count; i++)
        extra_bytes += sizeof(struct adt_property) + 8;
    if (tree_size > UINT32_MAX - extra_bytes)
        return -1;
    size_t new_size = tree_size + extra_bytes;

    size_t alloc = ALIGN_UP(new_size, SZ_16K);
    u64 raw = gpu_handoff_adt_in_heap ? (u64)(uintptr_t)memalign(SZ_16K, alloc)
                                      : top_of_memory_alloc(alloc);
    if (!raw)
        return -1;
    u64 pa = ALIGN_UP(raw, 16);
    if (pa > raw + alloc || new_size > raw + alloc - pa)
        return -1;

    size_t written;
    if (gpu_handoff_adt_clone(adt, 0, old_size, (u8 *)(uintptr_t)pa, 0, alloc, (size_t)sgx, props,
                              count, &written) ||
        written != new_size)
        return -1;

    void *old_adt = adt;
    u64 delta = (u64)cur_boot_args.devtree - (u64)(uintptr_t)old_adt;
    adt = (void *)(uintptr_t)pa;
    cur_boot_args.devtree = (void *)(uintptr_t)(pa + delta);
    cur_boot_args.devtree_size = new_size;
    if (boot_args_addr)
        memcpy((void *)(uintptr_t)boot_args_addr, &cur_boot_args, sizeof(cur_boot_args));
    dc_civac_range((void *)(uintptr_t)pa, alloc);
    if (boot_args_addr)
        dc_civac_range((void *)(uintptr_t)boot_args_addr, sizeof(cur_boot_args));

    printf("ADT: GPU: published hw-data-a/hw-data-b/gpu-globals base/size on /arm-io/sgx "
           "(tree 0x%lx -> 0x%lx bytes)\n",
           (u64)old_size, (u64)new_size);
    return 0;
}

#define AGBP_SIGNATURE      0x50424741u /* "AGBP" */
#define AGBP_VERSION        1u
#define AGBP_STRUCT_SIZE    128u
#define AGBP_HEADER_SIZE    0x4000
#define AGBP_DATA_SIZE      0x40000000ULL
#define AGBP_DATA_SIZE_T6000 0xA0000000ULL
#define AGBP_RESERVATION_SIZE (AGBP_HEADER_SIZE + AGBP_DATA_SIZE)
#define AGBP_PAGE_SHIFT     14u
#define AGBP_PAGE_COUNT     65536u
#define AGBP_FLAG_RESERVED  BIT(0)
#define AGBP_FLAG_INSTALLED BIT(1)
#define AGBP_FLAG_SEALED    BIT(2)
#define AGBP_FLAG_ZERO      BIT(3)
#define AGBP_FLAG_TAIL      BIT(4)
#define AGBP_FLAG_INITDATA  BIT(5)

struct agbp_header {
    u32 signature;
    u16 version;
    u16 structure_size;
    u32 flags;
    u32 header_crc32;
    u64 reservation_base;
    u64 reservation_size;
    u64 data_base;
    u64 data_size;
    u64 guest_memory_base;
    u64 original_guest_top;
    u64 physical_memory_top;
    u32 page_shift;
    u32 page_count;
    u32 chip_id;
    u16 gpu_generation;
    u8 gpu_variant;
    u8 reserved0;
    u64 gpu_initdata_base;
    u64 gpu_initdata_size;
    u64 wireless_base;
    u64 wireless_size;
    u64 reserved1;
} PACKED;

_Static_assert(sizeof(struct agbp_header) == AGBP_STRUCT_SIZE, "AGBP v1 header size");

u64 kboot_gpu_agbp_t6000_reserve(void *dt, u64 initdata_base, u64 initdata_size)
{
    if (!mem_size_actual || !cur_boot_args.mem_size)
        return 0;
    if (cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size)
        return 0;

    u64 data_size = (cur_boot_args.mem_size >= 0x200000000ULL) ? AGBP_DATA_SIZE_T6000 : AGBP_DATA_SIZE;
    u64 resv_size = AGBP_HEADER_SIZE + data_size;
    u32 page_count = (u32)(data_size >> AGBP_PAGE_SHIFT);

    u64 guest_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    if (guest_top < resv_size + SZ_16K)
        return 0;
    u64 base = (guest_top - resv_size) & ~(u64)(SZ_16K - 1);
    if (base < cur_boot_args.phys_base || base > UINT64_MAX - resv_size ||
        base + resv_size > guest_top)
        return 0;
    if (base < cur_boot_args.top_of_kernel_data)
        return 0;
    if (initdata_base && (base + resv_size > initdata_base ||
                          initdata_base > UINT64_MAX - initdata_size))
        return 0;
    if (gpu_handoff_resv_overlaps(dt, base, resv_size))
        return 0;
    if (cur_boot_args.video.base && cur_boot_args.video.stride && cur_boot_args.video.height &&
        cur_boot_args.video.stride <= UINT64_MAX / cur_boot_args.video.height) {
        u64 fb_size = (u64)cur_boot_args.video.stride * cur_boot_args.video.height;
        if (fb_size && cur_boot_args.video.base <= UINT64_MAX - fb_size &&
            cur_boot_args.video.base < base + resv_size &&
            base < cur_boot_args.video.base + fb_size)
            return 0;
    }

    u64 dram_base = cur_boot_args.phys_base & ~(0x100000000ULL - 1);
    if (dram_base > UINT64_MAX - mem_size_actual)
        return 0;
    u64 dram_top = dram_base + mem_size_actual;

    memset((void *)(uintptr_t)base, 0, AGBP_HEADER_SIZE);
    struct agbp_header h = {
        .signature = AGBP_SIGNATURE,
        .version = AGBP_VERSION,
        .structure_size = AGBP_STRUCT_SIZE,
        .flags = AGBP_FLAG_RESERVED | AGBP_FLAG_INSTALLED | AGBP_FLAG_SEALED | AGBP_FLAG_ZERO |
                 AGBP_FLAG_TAIL | (initdata_size ? AGBP_FLAG_INITDATA : 0),
        .reservation_base = base,
        .reservation_size = resv_size,
        .data_base = base + AGBP_HEADER_SIZE,
        .data_size = data_size,
        .guest_memory_base = cur_boot_args.phys_base,
        .original_guest_top = base + resv_size,
        .physical_memory_top = dram_top,
        .page_shift = AGBP_PAGE_SHIFT,
        .page_count = page_count,
        .chip_id = 0x6000,
        .gpu_generation = 13,
        .gpu_variant = 'S',
        .gpu_initdata_base = initdata_base,
        .gpu_initdata_size = initdata_size,
    };
    h.header_crc32 = tinf_crc32(&h, sizeof(h));
    memcpy((void *)(uintptr_t)base, &h, sizeof(h));
    dc_civac_range((void *)(uintptr_t)base, AGBP_HEADER_SIZE);

    cur_boot_args.mem_size = base - cur_boot_args.phys_base;
    if (boot_args_addr)
        memcpy((void *)(uintptr_t)boot_args_addr, &cur_boot_args, sizeof(cur_boot_args));
    if (boot_args_addr)
        dc_civac_range((void *)(uintptr_t)boot_args_addr, sizeof(cur_boot_args));

    printf("GPU: T6000 AGBP at 0x%lx+0x%lx, guest top 0x%lx, initdata 0x%lx+0x%lx\n", base,
           resv_size, guest_top, initdata_base, initdata_size);
    return base;
}

int kboot_gpu_handoff_t6000_publish(u64 base, const void *data_a, size_t data_a_size,
                                    const void *data_b, size_t data_b_size, const void *globals,
                                    size_t globals_size)
{
    if (!data_a || !data_b || !globals || gpu_handoff_read_identity())
        return -1;

    struct gpu_handoff_adt_prop props[6] = {
        {"hw-data-a-base", base},
        {"hw-data-a-size", GPU_HANDOFF_T6000_HWDATA_A_MAP},
        {"hw-data-b-base", base + GPU_HANDOFF_T6000_HWDATA_A_MAP},
        {"hw-data-b-size", GPU_HANDOFF_T6000_HWDATA_B_MAP},
        {"gpu-globals-base", base + GPU_HANDOFF_T6000_HWDATA_A_MAP + GPU_HANDOFF_T6000_HWDATA_B_MAP},
        {"gpu-globals-size", GPU_HANDOFF_T6000_GLOBALS_MAP},
    };
    (void)data_a_size;
    (void)data_b_size;
    (void)globals_size;

    for (u32 role = 0; role < 3; role++) {
        struct gpu_handoff_stamp stamp;
        gpu_handoff_stamp_fill(&stamp, role, base, props);
        u64 aperture = stamp.reservation_base;
        u64 map_size;
        switch (role) {
            case GPU_HANDOFF_ROLE_HWDATA_A:
                aperture = stamp.hwdata_a_base;
                map_size = stamp.hwdata_a_map_size;
                break;
            case GPU_HANDOFF_ROLE_HWDATA_B:
                aperture = stamp.hwdata_b_base;
                map_size = stamp.hwdata_b_map_size;
                break;
            default:
                aperture = stamp.globals_base;
                map_size = stamp.globals_map_size;
                break;
        }
        u64 off = aperture + map_size - sizeof(stamp);
        memcpy((void *)(uintptr_t)off, &stamp, sizeof(stamp));
        dc_civac_range((void *)(uintptr_t)aperture, map_size);
    }

    printf("GPU: T6000 G13/V13.5 arm-3 handoff at 0x%lx: HwDataA 0x%lx+0x%x, HwDataB 0x%lx+0x%x, "
           "Globals 0x%lx+0x%x, revision 0x%x, %u cores\n",
           base, base, GPU_HANDOFF_T6000_HWDATA_A_SIZE, base + GPU_HANDOFF_T6000_HWDATA_A_MAP,
           GPU_HANDOFF_T6000_HWDATA_B_SIZE,
           base + GPU_HANDOFF_T6000_HWDATA_A_MAP + GPU_HANDOFF_T6000_HWDATA_B_MAP,
           GPU_HANDOFF_T6000_GLOBALS_SIZE, gpu_handoff_revision,
           gpu_handoff_cores_per_cluster * gpu_handoff_clusters);

    if (gpu_handoff_publish_adt(props, 6)) {
        printf("GPU: /arm-io/sgx handoff properties not published; Mu will use placeholders\n");
        return -1;
    }
    return 0;
}
