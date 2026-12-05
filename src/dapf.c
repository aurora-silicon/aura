/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "dapf.h"
#include "adt.h"
#include "asc.h"
#include "assert.h"
#include "malloc.h"
#include "memory.h"
#include "pmgr.h"
#include "string.h"
#include "utils.h"

#include "libfdt/libfdt.h"

struct dapf_t8020_config {
    u64 start;
    u64 end;
    u8 unk1;
    u8 r0_hi;
    u8 r0_lo;
    u8 unk2;
    u32 r4;
} PACKED;

/* One ADT "segment-ranges" entry (adt.h's struct adt_segment_ranges). */
struct dapf_segment {
    u64 phys;
    u64 iova;
    u64 remap;
    u32 size;
    u32 flags;
} PACKED;
static_assert(sizeof(struct dapf_segment) == 32, "Invalid segment-ranges entry size");

/*
 * The CPU DART of video encoder N is /arm-io/dart-ave<N>, the encoder /arm-io/ave<N>; that of a
 * SoC's one encoder is /arm-io/dart-ave, the encoder /arm-io/ave. Return the encoder's name
 * ("ave<N>" or "ave") for such a DART name, or NULL.
 */
static const char *dapf_ave_of_dart(const char *name)
{
    const char *p;

    if (!name || strncmp(name, "dart-ave", 8))
        return NULL;
    for (p = name + 8; *p; p++)
        if (*p < '0' || *p > '9')
            return NULL;
    return name + 5;
}

/*
 * A coprocessor whose firmware iBoot preloads fetches its __TEXT physically at the
 * address iBoot latched in its reset vector, through its CPU DART's filter. The
 * filter must admit that range. Return the preloaded __TEXT range of the ADT node
 * that owns the DART at @path, or false when there is none.
 */
static bool dapf_preload_text(const char *path, u64 *start, u64 *end)
{
    char encoder[32];
    const char *ave =
        strncmp(path, "/arm-io/", 8) ? NULL : dapf_ave_of_dart(path + strlen("/arm-io/"));
    if (!ave || snprintf(encoder, sizeof(encoder), "/arm-io/%s", ave) >= (int)sizeof(encoder))
        return false;

    u32 len, preloaded;
    int node = adt_path_offset(adt, encoder);
    const void *pl = node < 0 ? NULL : adt_getprop(adt, node, "pre-loaded", &len);
    /* The same test as kboot.c's encoder handoff: pre-loaded is 1, not merely present. */
    if (!pl || len != sizeof(preloaded))
        return false;
    memcpy(&preloaded, pl, sizeof(preloaded));
    if (preloaded != 1)
        return false;
    const struct dapf_segment *seg = adt_getprop(adt, node, "segment-ranges", &len);
    if (!seg || len < sizeof(*seg) || seg[0].size < 4 || (seg[0].phys & 3))
        return false;
    *start = seg[0].phys;
    *end = seg[0].phys + ALIGN_DOWN(seg[0].size, 4) - 4;
    return true;
}

static int dapf_init_t8020(const char *path, u64 base, int node)
{
    u32 length;
    const char *prop = "filter-data-instance-0";
    const struct dapf_t8020_config *config = adt_getprop(adt, node, prop, &length);

    if (!config || !length || (length % sizeof(*config)) != 0) {
        printf("dapf: Error getting ADT node %s property %s.\n", path, prop);
        return -1;
    }

    int count = length / sizeof(*config);
    u64 text_start = 0, text_end = 0;
    bool text = dapf_preload_text(path, &text_start, &text_end);

    for (int i = 0; i < count; i++) {
        write32(base + 0x04, config[i].r4);
        write64(base + 0x08, config[i].start);
        write64(base + 0x10, config[i].end);
        write32(base + 0x00, (config[i].r0_hi << 4) | config[i].r0_lo);
        base += 0x40;
        if (text && config[i].start <= text_start && config[i].end >= text_end)
            text = false;
    }

    /*
     * The preloaded __TEXT is admitted read-only (r0 0x11, as iBoot's own entry
     * for ISP's preloaded firmware). Only when no ADT entry covers it already.
     */
    if (text) {
        if (count >= 16) {
            printf("dapf: %s: no free entry for the preloaded TEXT\n", path);
            return -1;
        }
        write32(base + 0x04, 1);
        write64(base + 0x08, text_start);
        write64(base + 0x10, text_end);
        write32(base + 0x00, 0x11);
        printf("dapf: %s: admitted preloaded TEXT 0x%lx-0x%lx\n", path, text_start, text_end);
    }
    return 0;
}

struct dapf_t8110_config {
    u64 start;
    u64 end;
    u32 r20;
    u32 unk1;
    u32 r4;
    u32 unk2[5];
    u8 unk3;
    u8 r0_hi;
    u8 r0_lo;
    u8 unk4;
} PACKED;
static_assert(sizeof(struct dapf_t8110_config) == 52, "Invalid T8110 DAPF entry size");

struct dapf_t8110b_config {
    u64 start;
    u64 end;
    u32 r20;
    u32 unk1;
    u32 r4;
    u32 unk2[5];
    u8 unk3;
    u8 r0_hi;
    u8 r0_lo;
    u8 unk4;
    u32 pad;
} PACKED;

/*
 * Each T8110 entry consumes 0x40 bytes of register space. The ADT property's length and the
 * register window are independent, and a mis-sized property walks straight off the end of the
 * window into unmapped MMIO: an external abort, reported as an asynchronous SError at whatever PC
 * the CPU is at by then. Returns how many of @count entries the window holds, or -1 when it holds
 * none (a zero or sub-entry span): nothing is programmed then.
 */
static int dapf_t8110_fit(u64 base, u64 size, int count)
{
    if (size < 0x40) {
        printf("dapf: refusing %d entries: window 0x%lx at 0x%lx holds none\n", count, size, base);
        return -1;
    }
    if ((u64)count * 0x40 > size) {
        printf("dapf: clamping %d entries to %ld (window 0x%lx at 0x%lx)\n", count, size / 0x40,
               size, base);
        count = size / 0x40;
    }
    return count;
}

static int dapf_init_t8110a(u64 base, u64 size, struct dapf_t8110_config *config, u32 length)
{
    int count = dapf_t8110_fit(base, size, length / sizeof(*config));

    if (count < 0)
        return -1;
    for (int i = 0; i < count; i++) {
        write32(base + 0x04, config[i].r4);
        write64(base + 0x08, config[i].start);
        write64(base + 0x10, config[i].end);
        write32(base + 0x00, (config[i].r0_hi << 4) | config[i].r0_lo);
        write32(base + 0x20, config[i].r20);
        base += 0x40;
    }
    return 0;
}

static int dapf_init_t8110b(u64 base, u64 size, struct dapf_t8110b_config *config, u32 length)
{
    int count = dapf_t8110_fit(base, size, length / sizeof(*config));

    if (count < 0)
        return -1;
    for (int i = 0; i < count; i++) {
        write32(base + 0x04, config[i].r4);
        write64(base + 0x08, config[i].start);
        write64(base + 0x10, config[i].end);
        write32(base + 0x00, (config[i].r0_hi << 4) | config[i].r0_lo);
        write32(base + 0x20, config[i].r20);
        base += 0x40;
    }
    return 0;
}

static int dapf_init_t8110(const char *path, u64 base, u64 size, int node)
{
    u32 length = 0;
    char prop[32];
    const void *config = NULL;
    int instance;

    for (instance = 0; instance < 8; instance++) {
        snprintf(prop, sizeof(prop), "dapf-instance-%d", instance);
        config = adt_getprop(adt, node, prop, &length);
        if (config && length)
            break;
    }

    if (instance == 8) {
        printf("dapf: no non-empty dapf-instance property on %s\n", path);
        return -1;
    }
    printf("dapf: %s uses dapf-instance-%d\n", path, instance);

    // The least common multiple of 52 and 56 is 728 which is in the range of
    // the observed lengthe for "dapf-instance-0". The 52 byte variant is more
    // common and prefering that works so far.
    if (length % sizeof(struct dapf_t8110_config) == 0) {
        return dapf_init_t8110a(base, size, (struct dapf_t8110_config *)config, length);
    } else if (length % sizeof(struct dapf_t8110b_config) == 0) {
        return dapf_init_t8110b(base, size, (struct dapf_t8110b_config *)config, length);
    } else {
        printf("dapf: Invalid length for %s property %s\n", path, prop);
        return -1;
    }
}

enum dapf_instance_type {
    DAPF_INSTANCE_DART = 0x44415254,
    DAPF_INSTANCE_DAPF = 0x44415046,
    DAPF_INSTANCE_GAPF = 0x47415046,
    DAPF_INSTANCE_SMMU = 0x534d4d55,
};

struct dapf_instance {
    u32 type;
    u32 instance;
    char name[8];
} PACKED;

static_assert(sizeof(struct dapf_instance) == 16, "Invalid DAPF instance size");

/* A T8132 DAPF bank has 16 slices of 0x40 bytes. */
#define T8132_DAPF_SLICES 16

struct dapf_slice {
    u64 start;
    u64 end;
    u32 r0;
    u32 r4;
    u32 r20;
};

static void dapf_t8132_put(u64 base, const struct dapf_slice *slice)
{
    write32(base + 0x04, slice->r4);
    write64(base + 0x08, slice->start);
    write64(base + 0x10, slice->end);
    write32(base + 0x00, slice->r0);
    write32(base + 0x20, slice->r20);
}

static const struct dapf_t8110_config *dapf_t8110_slices(const char *path, int node, u32 instance,
                                                         u32 *count)
{
    char prop[32];
    u32 length = 0;

    snprintf(prop, sizeof(prop), "dapf-instance-%u", instance);
    const struct dapf_t8110_config *config = adt_getprop(adt, node, prop, &length);
    if (!config || !length || length % sizeof(*config) ||
        length / sizeof(*config) > T8132_DAPF_SLICES) {
        printf("dapf: Invalid %s for %s (len %u)\n", prop, path, length);
        return NULL;
    }

    *count = length / sizeof(*config);
    for (u32 i = 0; i < *count; i++) {
        struct dapf_t8110_config entry;
        memcpy(&entry, &config[i], sizeof(entry));
        if (entry.end < entry.start) {
            printf("dapf: Invalid %s slice %u for %s\n", prop, i, path);
            return NULL;
        }
    }
    return config;
}

/*
 * Program a genuine T8132 DAPF bank with the t8110 records of its
 * dapf-instance property, in the t8110 register order, then read every slice
 * back. The low two bits of an end and all but the low byte of r0 do not read
 * back. On any mismatch, every slice gets its previous values back.
 */
static int dapf_program_t8132(const char *path, u64 base, int node, u32 instance)
{
    struct dapf_slice want[T8132_DAPF_SLICES], had[T8132_DAPF_SLICES];
    u32 count;
    const struct dapf_t8110_config *config = dapf_t8110_slices(path, node, instance, &count);

    if (!config)
        return -1;

    for (u32 i = 0; i < count; i++) {
        u64 slice = base + 0x40 * i;

        had[i] = (struct dapf_slice){
            .start = read64(slice + 0x08),
            .end = read64(slice + 0x10),
            .r0 = read32(slice + 0x00),
            .r4 = read32(slice + 0x04),
            .r20 = read32(slice + 0x20),
        };
        want[i] = (struct dapf_slice){
            .start = config[i].start,
            .end = config[i].end,
            .r0 = (config[i].r0_hi << 4) | config[i].r0_lo,
            .r4 = config[i].r4,
            .r20 = config[i].r20,
        };
    }

    for (u32 i = 0; i < count; i++)
        dapf_t8132_put(base + 0x40 * i, &want[i]);

    for (u32 i = 0; i < count; i++) {
        u64 slice = base + 0x40 * i;

        if (read32(slice + 0x04) != want[i].r4 || read64(slice + 0x08) != want[i].start ||
            (read64(slice + 0x10) & ~3UL) != (want[i].end & ~3UL) ||
            (read32(slice + 0x00) & 0xff) != want[i].r0 || read32(slice + 0x20) != want[i].r20) {
            for (u32 j = 0; j < count; j++)
                dapf_t8132_put(base + 0x40 * j, &had[j]);
            printf("dapf: T8132 DAPF slice %u for %s did not read back; restored\n", i, path);
            return -1;
        }
    }

    printf("dapf: Programmed %u T8132 DAPF slices for %s\n", count, path);
    return 0;
}

/*
 * Validate the typed instance metadata of a T8110-style DART and the bank selected
 * by index: 1 for a genuine DAPF bank, its instance number in *instance; 0 for
 * a selected GAPF bank with no DAPF instance, whose state is preserved; -1
 * otherwise.
 */
static int dapf_select_instance(const char *path, int index, int node, int *dart_path,
                                u32 *instance)
{
    u32 length;
    const struct dapf_instance *instances = adt_getprop(adt, node, "instance", &length);

    if (!instances || !length || length % sizeof(*instances) || index < 0 ||
        (u32)index >= length / sizeof(*instances)) {
        printf("dapf: Invalid instance metadata for %s\n", path);
        return -1;
    }

    bool has_dart = false, has_dapf = false;
    u32 count = length / sizeof(*instances);
    for (u32 i = 0; i < count; i++) {
        switch (instances[i].type) {
            case DAPF_INSTANCE_DART:
                has_dart = true;
                break;
            case DAPF_INSTANCE_DAPF:
                has_dapf = true;
                break;
            case DAPF_INSTANCE_GAPF:
            case DAPF_INSTANCE_SMMU: /* the ISP DART's stream MMU banks */
                break;
            default:
                printf("dapf: Unknown instance type for %s\n", path);
                return -1;
        }
        for (u32 j = 0; j < i; j++) {
            if (instances[i].type == instances[j].type &&
                instances[i].instance == instances[j].instance) {
                printf("dapf: Duplicate instance for %s\n", path);
                return -1;
            }
        }
        u64 base, size;
        if (adt_get_reg(adt, dart_path, "reg", i, &base, &size) < 0 || !size ||
            base + size < base ||
            (instances[i].type != DAPF_INSTANCE_DART && ((base & 0x3fff) || size != 0x4000))) {
            printf("dapf: Invalid instance resource for %s\n", path);
            return -1;
        }
    }

    if (!has_dart) {
        printf("dapf: Missing DART instance for %s\n", path);
        return -1;
    }

    if (!has_dapf && instances[index].type == DAPF_INSTANCE_GAPF) {
        /* Native PMP has GAPF only; its DAPF property does not create an APF. */
        printf("dapf: No DAPF instance for %s; preserving filter state\n", path);
        return 0;
    }

    if (instances[index].type != DAPF_INSTANCE_DAPF) {
        printf("dapf: Selected resource is not DAPF for %s\n", path);
        return -1;
    }

    *instance = instances[index].instance;
    return 1;
}

/*
 * Program the T8132 DAPF bank of a consumer whose handoff the OS requested
 * and whose firmware the caller checked is halted (the J713 AOP).
 */
int dapf_init_t8132_halted(const char *path, int index)
{
    int dart_path[8];
    int node = adt_path_offset_trace(adt, path, dart_path);
    u32 instance;
    u64 base;

    if (chip_id != T8132 || node < 0) {
        printf("dapf: No T8132 DAPF %s\n", path);
        return -1;
    }
    if (dapf_select_instance(path, index, node, dart_path, &instance) != 1)
        return -1;
    if (adt_get_reg(adt, dart_path, "reg", index, &base, NULL) < 0) {
        printf("dapf: Error getting DAPF %s base address.\n", path);
        return -1;
    }
    return dapf_program_t8132(path, base, node, instance);
}

/*
 * The windows of a T8132 DAPF bank, merged to whole 16K pages and sorted:
 * the MMIO its consumer's firmware reaches through the DART at the windows'
 * physical addresses. Returns their count, at most max, or -1.
 */
int dapf_t8132_windows(const char *path, int index, struct dapf_window *out, int max)
{
    int dart_path[8];
    int node = adt_path_offset_trace(adt, path, dart_path);
    u32 instance, count;

    if (chip_id != T8132 || node < 0 || max <= 0 ||
        dapf_select_instance(path, index, node, dart_path, &instance) != 1)
        return -1;

    const struct dapf_t8110_config *config = dapf_t8110_slices(path, node, instance, &count);
    if (!config)
        return -1;

    int used = 0;
    for (u32 i = 0; i < count; i++) {
        /* The end of a DAPF slice is inclusive. */
        struct dapf_window window = {
            .start = ALIGN_DOWN(config[i].start, SZ_16K),
            .end = ALIGN_UP(config[i].end + 1, SZ_16K),
        };
        int pos = used;

        if (window.end <= window.start)
            return -1;
        while (pos > 0 && out[pos - 1].start > window.start)
            pos--;
        if (pos > 0 && window.start <= out[pos - 1].end) {
            /* Coalesce from the window that grew. */
            pos--;
            out[pos].end = max(out[pos].end, window.end);
        } else {
            if (used == max)
                return -1;
            memmove(&out[pos + 1], &out[pos], (used - pos) * sizeof(*out));
            out[pos] = window;
            used++;
        }
        /* A grown window may now reach the ones after it. */
        while (pos + 1 < used && out[pos + 1].start <= out[pos].end) {
            out[pos].end = max(out[pos].end, out[pos + 1].end);
            memmove(&out[pos + 1], &out[pos + 2], (used - pos - 2) * sizeof(*out));
            used--;
        }
    }
    return used;
}

/*
 * The index of a T8132 DART's one genuine DAPF bank in its instance metadata, found by type.
 * A DART with none, or with more than one, has no bank to pick: -1.
 */
static int dapf_instance_index(const char *path, int node)
{
    u32 length;
    const struct dapf_instance *instances = adt_getprop(adt, node, "instance", &length);
    int found = -1;

    if (!instances || !length || length % sizeof(*instances))
        return -1;
    for (u32 i = 0; i < length / sizeof(*instances); i++) {
        if (instances[i].type != DAPF_INSTANCE_DAPF)
            continue;
        if (found >= 0) {
            printf("dapf: %s has more than one DAPF bank\n", path);
            return -1;
        }
        found = i;
    }
    if (found < 0)
        printf("dapf: %s has no DAPF bank\n", path);
    return found;
}

/*
 * The records of a T8132 DART's DAPF bank as start and end pairs, both inclusive, in record
 * order, for a consumer that programs the bank itself after each of its power-ups with the
 * register words r0, r4 and r20 given here. A record with other words is refused. Returns the
 * pair count, at most max, or -1.
 */
int dapf_t8132_ranges(const char *path, u32 r0, u32 r4, u32 r20, u64 *ranges, int max)
{
    int dart_path[8];
    int node = adt_path_offset_trace(adt, path, dart_path);
    u32 instance, count;

    if (chip_id != T8132 || node < 0 || max <= 0)
        return -1;
    int index = dapf_instance_index(path, node);
    if (index < 0 || dapf_select_instance(path, index, node, dart_path, &instance) != 1)
        return -1;

    const struct dapf_t8110_config *config = dapf_t8110_slices(path, node, instance, &count);
    if (!config || !count || count > (u32)max)
        return -1;

    for (u32 i = 0; i < count; i++) {
        if ((u32)((config[i].r0_hi << 4) | config[i].r0_lo) != r0 || config[i].r4 != r4 ||
            config[i].r20 != r20) {
            printf("dapf: %s slice %u has r0 0x%x r4 0x%x r20 0x%x\n", path, i,
                   (config[i].r0_hi << 4) | config[i].r0_lo, config[i].r4, config[i].r20);
            return -1;
        }
        ranges[2 * i] = config[i].start;
        ranges[2 * i + 1] = config[i].end;
    }
    return count;
}

/*
 * Return the raw inclusive [start, end] slices of a T8110 DART's dapf-instance
 * property (up to max entries), or -1 on missing or malformed ADT metadata.
 */
int dapf_t8110_ranges(const char *path, u32 instance, struct dapf_window *out, int max)
{
    int node = adt_path_offset(adt, path);
    u32 count = 0;

    if (node < 0 || max <= 0) {
        printf("dapf: Missing ADT node %s for dapf-instance-%u\n", path, instance);
        return -1;
    }

    const struct dapf_t8110_config *config = dapf_t8110_slices(path, node, instance, &count);
    if (!config || (int)count > max)
        return -1;

    for (u32 i = 0; i < count; i++) {
        struct dapf_t8110_config entry;
        memcpy(&entry, &config[i], sizeof(entry));
        out[i] = (struct dapf_window){.start = entry.start, .end = entry.end};
    }
    return (int)count;
}

#ifdef ESP_STAGE2
/* Export the exact filter for a kernel DART that can replay it after power loss. */
int dapf_t8110_replay_ranges(const char *path, u64 base, u64 size, struct dapf_window *ranges,
                             u32 *ctrl, u32 *r20, unsigned int max)
{
    int trace[8];
    u32 instance, count;
    u64 adt_base, adt_size;
    int adt_node = adt_path_offset_trace(adt, path, trace);
    if (adt_node < 0 || !adt_is_compatible(adt, adt_node, "dart,t8110"))
        return -1;
    int index = dapf_instance_index(path, adt_node);
    if (index < 0 || dapf_select_instance(path, index, adt_node, trace, &instance) != 1 ||
        adt_get_reg(adt, trace, "reg", index, &adt_base, &adt_size) < 0 || adt_base != base ||
        adt_size != size)
        return -1;

    const struct dapf_t8110_config *config = dapf_t8110_slices(path, adt_node, instance, &count);
    if (!config || count > max)
        return -1;
    for (u32 i = 0; i < count; i++) {
        struct dapf_t8110_config entry;
        memcpy(&entry, &config[i], sizeof(entry));
        /* The kernel replay path writes zero for the secondary control word. */
        if (entry.r4 || entry.r0_hi > 0xf || entry.r0_lo > 0xf)
            return -1;
        ranges[i] = (struct dapf_window){.start = entry.start, .end = entry.end};
        ctrl[i] = (entry.r0_hi << 4) | entry.r0_lo;
        r20[i] = entry.r20;
    }

    return (int)count;
}
#endif

static bool dapf_is_j614s(void)
{
    return chip_id == T6040 && board_id == 4 && adt_is_compatible(adt, 0, "J614sAP");
}

static bool j614s_aop_ready;
static bool j614s_isp_ready;

bool dapf_j614s_aop_ready(void)
{
    return j614s_aop_ready;
}

bool dapf_j614s_isp_ready(void)
{
    return j614s_isp_ready;
}

int dapf_init(const char *path, int index)
{
    int ret = -1;
    int dart_path[8];
    int node = adt_path_offset_trace(adt, path, dart_path);
    if (node < 0) {
        printf("dapf: Error getting DAPF %s node.\n", path);
        return -1;
    }

    if (chip_id == T8132) {
        u32 instance;
        int ret = dapf_select_instance(path, index, node, dart_path, &instance);

        if (ret <= 0)
            return ret;
        /* Do not admit the legacy writer, even for a genuine T8132 DAPF bank. */
        printf("dapf: T8132 DAPF programming is unsupported for %s; preserving filter state\n",
               path);
        return -1;
    }

    u32 pwr;
    if (!adt_getprop(adt, node, "clock-gates", &pwr))
        pwr = 0;
    if (pwr && (pmgr_adt_power_enable(path) < 0))
        return -1;

    /*
     * The ADT's "instance" property names each reg entry as 8-byte
     * (byte-reversed FOURCC, name) pairs, e.g. "TRAD" "DART", "FPAD" "DAPF",
     * "FPAG" "PS_PROT". When it is present, use the entry tagged DAPF rather
     * than a fixed index: T6040's dart-pmp has only DART and PS_PROT entries,
     * and programming its second reg as a DAPF raises an SError.
     */
    u32 inst_len;
    const char *inst = adt_getprop(adt, node, "instance", &inst_len);
    if (inst && inst_len >= 16 && !(inst_len % 16)) {
        int found = -1;
        for (u32 i = 0; i < inst_len / 16; i++) {
            if (!memcmp(inst + i * 16, "FPAD", 4)) {
                found = i;
                break;
            }
        }
        if (found < 0) {
            printf("dapf: %s has no DAPF instance; leaving it to firmware\n", path);
            ret = 0;
            goto out_nodapf;
        }
        if (found != index)
            printf("dapf: %s: using DAPF reg %d from the ADT (not %d)\n", path, found, index);
        index = found;
    }

    u64 base, size = 0;
    if (adt_get_reg(adt, dart_path, "reg", index, &base, &size) < 0) {
        printf("dapf: Error getting DAPF %s base address.\n", path);
        goto out;
    }

    if (adt_is_compatible(adt, node, "dart,t8020")) {
        ret = dapf_init_t8020(path, base, node);
    } else if (adt_is_compatible(adt, node, "dart,t6000")) {
        ret = dapf_init_t8020(path, base, node);
    } else if (adt_is_compatible(adt, node, "dart,t8110")) {
        ret = dapf_init_t8110(path, base, size, node);
    } else {
        printf("dapf: DAPF %s at 0x%lx is of an unknown type\n", path, base);
        goto out;
    }

out:
    if (pwr && pmgr_adt_power_disable(path)) {
        printf("dapf: failed to power down %s\n", path);
        ret = -1;
    }

    if (!ret)
        printf("dapf: Initialized %s\n", path);

    return ret;

out_nodapf:
    if (pwr && pmgr_adt_power_disable(path)) {
        printf("dapf: failed to power down %s\n", path);
        return -1;
    }
    return 0;
}

struct entry {
    const char *path;
    int index;
    const char *alias;
    /* An encoder's CPU DART: kboot's encoder handoff programs it for each encoder it keeps */
    bool encoder;
};

struct entry dapf_entries[] = {
    /* Keep dart-ane out: its Linux driver owns that DAPF on T8140. */
    {"/arm-io/dart-aop", 1, "aop", false},
    {"/arm-io/dart-mtp", 1, "mtp", false},
    {"/arm-io/dart-pmp", 1, "pmp", false},
    /* T6050: the PMP's DART is dart-pmp0 (dart,t8110; DAPF aperture reg[1], live-verified on the
     * J714c). */
    {"/arm-io/dart-pmp0", 1, "pmp0", false},
    {"/arm-io/dart-isp", 5, "isp", false},
    {"/arm-io/dart-isp0", 5, "isp", false},
    {"/arm-io/dart-ave0", 3, "ave", true},
    {"/arm-io/dart-ave1", 3, "ave1", true},
    {NULL, -1, NULL, false},
};

/*
 * The dapf_entries filters dapf_init_fdt() programmed, and those it failed to program, on this
 * boot. An entry it skipped (its DT alias absent or disabled, its DART not in the ADT) is in
 * neither.
 */
static const char *dapf_programmed_paths[16], *dapf_failed_paths[16];
static unsigned int dapf_nprogrammed, dapf_nfailed;

static bool dapf_listed(const char *const *paths, unsigned int n, const char *path)
{
    for (unsigned int i = 0; i < n; i++)
        if (!strcmp(paths[i], path))
            return true;
    return false;
}

/* dapf_init_fdt() programmed the filter of the DART at @path on this boot. */
bool dapf_programmed(const char *path)
{
    return dapf_listed(dapf_programmed_paths, dapf_nprogrammed, path);
}

/* dapf_init_fdt() tried to program the filter of the DART at @path on this boot and failed. */
bool dapf_failed(const char *path)
{
    return dapf_listed(dapf_failed_paths, dapf_nfailed, path);
}

/*
 * dart-ave, the CPU DART of the one encoder of the M2 through M5 and T8152 (ADT ave), is in
 * neither dapf_entries nor programmed by kboot.c: its filter is the one iBoot left, which admits
 * the encoder's preloaded firmware (rows on M2, M3 and M4).
 *
 * The M1's dart-ave is not: like the M1 Pro's dart-ave0 it is a T8020-type DART whose filter the
 * ADT gives as filter-data-instance-0, and nothing before the OS programs it. The J313's admits
 * TEXT at its physical address, where iBoot points the encoder's code base, and the window its
 * firmware reaches the DART through; left as it was, the coprocessor got no further than RUN.
 * kboot.c programs that filter, like every further encoder's.
 */
bool dapf_ave_filter_inherited(const char *path)
{
    if (strcmp(path, "/arm-io/dart-ave"))
        return false;

    int node = adt_path_offset(adt, path);
    if (node >= 0 &&
        (adt_is_compatible(adt, node, "dart,t8020") ||
         adt_is_compatible(adt, node, "dart,t6000")) &&
        adt_getprop(adt, node, "filter-data-instance-0", NULL))
        return false;
    return true;
}

/*
 * T8140 programs only its MTP and PMP DART filters and keeps every other filter as inherited
 * (programming the rest raised an SError on a J700). dapf_init_fdt() and the encoder filters in
 * kboot.c both ask this, so the two cannot drift.
 */
bool dapf_keeps_inherited(const char *path)
{
    return chip_id == T8140 && strcmp(path, "/arm-io/dart-mtp") && strcmp(path, "/arm-io/dart-pmp");
}

/*
 * A T8110 DART's ADT can carry allow-dram-apf-slices-<n> next to its dapf-instance-<n>. Where it
 * is 0, leave that DAPF as the firmware programmed it instead of writing the ADT's entries again.
 * The 27.2 device trees carry it, as 0, on the dart-aop of every M5-family Mac (J700, J704,
 * J714c/s, J716c/s, J775c/d, J813, J815, J873s) and on no other DART. On the J716s, writing
 * dart-aop's entries raises an asynchronous SError at its slice 6 (L2C_ERR_ADR = base + 0x180).
 * Returns the instance, or -1 when the ADT does not ask for this.
 */
static int dapf_adt_keeps_firmware_filter(const char *path)
{
    int node = adt_path_offset(adt, path);
    if (node < 0 || !adt_is_compatible(adt, node, "dart,t8110"))
        return -1;
    for (int i = 0; i < 8; i++) {
        char prop[32];
        u32 len = 0, slices;
        snprintf(prop, sizeof(prop), "dapf-instance-%d", i);
        if (!adt_getprop(adt, node, prop, &len) || !len)
            continue;
        /* The instance dapf_init_t8110() would write */
        snprintf(prop, sizeof(prop), "allow-dram-apf-slices-%d", i);
        const void *val = adt_getprop(adt, node, prop, &len);
        if (!val || len != sizeof(slices))
            return -1;
        memcpy(&slices, val, sizeof(slices));
        return slices ? -1 : i;
    }
    return -1;
}

static int dapf_init_j713(void *dt)
{
    int ret = 0;
    int count = 0;
    static const struct {
        const char *path;
        const char *consumer;
        int index;
    } entries[] = {
        {"/arm-io/dart-aop", "/arm-io/aop", 1},   {"/arm-io/dart-mtp", "/arm-io/mtp", 1},
        {"/arm-io/dart-pmp", "/arm-io/pmp", 1},   {"/arm-io/dart-isp", "/arm-io/isp", 5},
        {"/arm-io/dart-isp0", "/arm-io/isp0", 5}, {NULL, NULL, -1},
    };
    const typeof(entries[0]) *entry = entries;
    int chosen = dt ? fdt_path_offset(dt, "/chosen") : -1;
    bool described =
        chosen >= 0 && fdt_getprop(dt, chosen, "linux-enablement-mac,dapf-handoff", NULL);

    if (!described) {
        printf("dapf: No J713 consumer handoff requested; preserving firmware state\n");
        return 0;
    }

    while (entry->path != NULL) {
        if (adt_path_offset(adt, entry->path) < 0) {
            entry++;
            continue;
        }

        /* kboot programs the AOP's with its firmware handoff, once the AOP is
         * known to be halted. */
        if (!strcmp(entry->consumer, "/arm-io/aop")) {
            entry++;
            continue;
        }

        if (described) {
            if (fdt_stringlist_search(dt, chosen, "linux-enablement-mac,dapf-handoff",
                                      entry->consumer) < 0) {
                printf("dapf: Skipping %s; consumer %s is not requested for handoff\n", entry->path,
                       entry->consumer);
                entry++;
                continue;
            }

            if (fdt_stringlist_search(dt, chosen, "linux-enablement-mac,dapf-power-on-handoff",
                                      entry->consumer) >= 0) {
                if (pmgr_adt_power_enable(entry->consumer) < 0) {
                    printf("dapf: Failed to power requested consumer %s\n", entry->consumer);
                    ret = -1;
                    entry++;
                    continue;
                }
                printf("dapf: Preserving requested consumer %s in the active state\n",
                       entry->consumer);
            }

            int powered = pmgr_adt_is_powered(entry->consumer);
            /* A consumer iBoot left off (the J604's MTP) that Linux cold-starts: the board's
             * tree asks for its filter, programmed as for the halted J713 AOP. */
            if (powered <= 0 &&
                fdt_stringlist_search(dt, chosen, "linux-enablement-mac,dapf-halted-handoff",
                                      entry->consumer) >= 0) {
                /* Only a consumer whose CPU is seen stopped, as kboot checks the AOP's. */
                asc_dev_t *asc = asc_init(entry->consumer);
                bool running = !asc || asc_cpu_running(asc);

                if (asc)
                    asc_free(asc);
                if (running) {
                    printf("dapf: Skipping %s; %s is not seen halted\n", entry->path,
                           entry->consumer);
                    entry++;
                    continue;
                }
                printf("dapf: Programming %s for the halted %s\n", entry->path, entry->consumer);
                if (dapf_init_t8132_halted(entry->path, entry->index) < 0)
                    ret = -1;
                entry++;
                count++;
                continue;
            }
            if (powered <= 0) {
                printf("dapf: Skipping %s; consumer %s is inactive or its state is unknown\n",
                       entry->path, entry->consumer);
                entry++;
                continue;
            }
        }

        if (dapf_init(entry->path, entry->index) < 0) {
            ret = -1;
        }
        entry++;
        count += 1;
    }
    return ret ? ret : count;
}

/*
 * Program the filters of dapf_entries: with @fdt, those whose device the tree hands to the next
 * stage; without, every one the ADT has, except the encoders' unless @encoders.
 */
static int dapf_init_entries(const void *fdt, bool encoders)
{
    j614s_aop_ready = false;
    j614s_isp_ready = false;
    dapf_nprogrammed = dapf_nfailed = 0;
    if (chip_id == T8132) {
        /*
         * The tree states the handoff contract itself: /chosen's
         * linux-enablement-mac,dapf-handoff names the consumers whose filters
         * are handed off, and dapf_init_j713() preserves the firmware state
         * of a tree that names none. No board list: a T8132 Mac whose tree
         * carries the property gets the handoff with no change here.
         */
        return fdt ? dapf_init_j713((void *)fdt) : 0;
    }

    int ret = 0;
    int count = 0;
    struct entry *entry = dapf_entries;

    while (entry->path != NULL) {
        if (dapf_keeps_inherited(entry->path)) {
            printf("dapf: preserving inherited %s state on T8140\n", entry->path);
            entry++;
            continue;
        }
        if (!encoders && entry->encoder) {
            entry++;
            continue;
        }
        /* Only prepare DMA for devices handed to the next stage. In
         * particular, an initial J813 FDT has no AOP, MTP, PMP or ISP.
         * Their firmware-owned protection registers must remain intact.
         */
        if (fdt) {
            int node = fdt_path_offset(fdt, entry->alias);
            if (node < 0) {
                entry++;
                continue;
            }
            const char *status = fdt_getprop(fdt, node, "status", NULL);
            if (status && strcmp(status, "okay") && strcmp(status, "ok")) {
                entry++;
                continue;
            }
        }
        if (adt_path_offset(adt, entry->path) < 0) {
            entry++;
            continue;
        }
        int kept = dapf_adt_keeps_firmware_filter(entry->path);
        if (kept >= 0) {
            printf("dapf: %s: allow-dram-apf-slices-%d is 0, leaving its DAPF as the firmware "
                   "set it\n",
                   entry->path, kept);
            entry++;
            continue;
        }
        if (dapf_init(entry->path, entry->index) < 0) {
            /* dapf_entries has fewer entries than this has slots. */
            if (dapf_nfailed < sizeof(dapf_failed_paths) / sizeof(dapf_failed_paths[0]))
                dapf_failed_paths[dapf_nfailed++] = entry->path;
            ret = -1;
        } else {
            if (dapf_nprogrammed < sizeof(dapf_programmed_paths) / sizeof(dapf_programmed_paths[0]))
                dapf_programmed_paths[dapf_nprogrammed++] = entry->path;
            if (dapf_is_j614s() && !strcmp(entry->path, "/arm-io/dart-aop"))
                j614s_aop_ready = true;
            else if (dapf_is_j614s() && !strcmp(entry->path, "/arm-io/dart-isp0"))
                j614s_isp_ready = true;
        }
        entry++;
        count += 1;
    }
    return ret ? ret : count;
}

int dapf_init_fdt(const void *fdt)
{
    return dapf_init_entries(fdt, true);
}

int dapf_init_all(void)
{
    return dapf_init_entries(NULL, true);
}

/*
 * Every filter the ADT has except the encoders'. Without a tree to say which encoders the next
 * stage gets, programming an encoder's filter raises the encoder's power domains for an encoder
 * that may stay off and leaves them up (its DART's power-down lowers only the clock gates). The
 * encoder handoff, dt_set_ave_dapf(), programs the filter of each encoder it keeps instead
 * (except one whose filter is kept as inherited, as dapf_keeps_inherited() says).
 */
int dapf_init_all_but_encoders(void)
{
    return dapf_init_entries(NULL, false);
}
