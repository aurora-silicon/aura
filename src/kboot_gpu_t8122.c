/* SPDX-License-Identifier: MIT */

#include <malloc.h>

#include "adt.h"
#include "firmware.h"
#include "gfx_fw_image_info.h"
#include "kboot.h"
#include "kboot_gpu_t8122.h"

#include "libfdt/libfdt.h"

/*
 * The Air has no grounded GPU DT or hardware configuration yet. Preserve a
 * small, explicit set of iBoot's ADT metadata for Linux-side inspection before
 * anyone guesses resources from the Pro. These are raw little-endian ADT
 * properties, not Linux device bindings. Revision 4 also reads the short
 * RTKit version string at the fixed image-info header's bounded text offset.
 * Only identity fields are exported, with no GPU MMIO reads.
 *
 * No export unless chosen.aurora,t8122-gpu-diag=1. The caller selects T8122.
 * Build in a private FDT copy and publish only on success, including strings.
 * Failure is non-fatal to kboot. A pre-existing export is never overwritten.
 */
#define EXPORT_NAME        "aurora,t8122-gpu-diagnostics"
#define EXPORT_PATH        "/chosen/" EXPORT_NAME
#define MAX_PROPERTY_BYTES 32768u
#define MAX_TOTAL_BYTES    49152u

static const char node_paths[] = "arm-io\0/arm-io\0"
                                 "sgx\0/arm-io/sgx\0"
                                 "gfx-asc\0/arm-io/gfx-asc\0"
                                 "pmgr\0/arm-io/pmgr\0"
                                 "mapper-gfx-asc\0/arm-io/mapper-gfx-asc\0"
                                 "gfx-nub\0/arm-io/gfx-asc/iop-gfx-nub\0"
                                 "chosen\0/chosen\0"
                                 "root\0/\0";

/* Only named hardware-description fields, never arbitrary node contents. */
static const char properties[] = "compatible\0"
                                 "chip-revision\0"
                                 "#address-cells\0"
                                 "#size-cells\0"
                                 "ranges\0"
                                 "reg\0"
                                 "interrupts\0"
                                 "interrupts-valid\0"
                                 "device\0"
                                 "devices\0"
                                 "ps-regs\0"
                                 "clock-gates\0"
                                 "AAPL,phandle\0"
                                 "iommu-parent\0"
                                 "gpu-num-perf-states\0"
                                 "gpu-perf-base-pstate\0"
                                 "gptbat-ready\0"
                                 "power-gates\0"
                                 "perf-state-count\0"
                                 "perf-state-table-count\0"
                                 "perf-states\0"
                                 "perf-states-sram\0"
                                 "gpu-core-count\0"
                                 "gpu-core-mask\0"
                                 "gpu-count\0"
                                 "gpu-num-mgpus\0"
                                 "gpu-num-cores\0"
                                 "gpu-num-frags\0"
                                 "gfx-handoff-base\0"
                                 "gfx-handoff-size\0"
                                 "gfx-shared-region-base\0"
                                 "gfx-shared-region-size\0"
                                 "gfx-shared-l2-region-base\0"
                                 "gfx-shared-l2-region-size\0"
                                 "gpu-region-base\0"
                                 "gpu-region-size\0";

/* Additive revision 2 fields. No wildcard property or firmware-memory copying. */
static const char segment_properties[] = "segment-names\0"
                                         "segment-ranges\0"
                                         "pre-loaded\0";
static const char dram_properties[] = "dram-base\0"
                                      "dram-size\0";
static const char root_properties[] = "#address-cells\0"
                                      "#size-cells\0";
static const char tuning_properties[] = "gpu-fast-die0-sensor-mask\0"
                                        "gpu-fast-die0-alarm-threshold\0"
                                        "gpu-fast-die0-target\0"
                                        "gpu-fast-die0-integral-gain\0"
                                        "gpu-fast-die0-proportional-gain\0"
                                        "gpu-sochot-temp\0"
                                        "gpu-se-tgt\0"
                                        "gpu-se-engagement-criteria\0"
                                        "gpu-se-inactive-threshold\0"
                                        "gpu-se-reset-criteria\0"
                                        "gpu-se-filter-time-constant\0"
                                        "gpu-se-filter-time-constant-1\0"
                                        "gpu-se-ki\0"
                                        "gpu-se-ki-1\0"
                                        "gpu-se-kp\0"
                                        "gpu-se-kp-1\0"
                                        "gpu-avg-power-filter-tc-ms\0"
                                        "gpu-avg-power-ki-only\0"
                                        "gpu-avg-power-kp\0"
                                        "gpu-avg-power-min-duty-cycle\0"
                                        "gpu-avg-power-target-filter-tc\0"
                                        "gpu-idleoff-standby-timer\0"
                                        "gpu-idleoff-min_conf\0"
                                        "gpu-perf-boost-ce-step\0"
                                        "gpu-perf-boost-min-util\0"
                                        "gpu-perf-filter-drop-threshold\0"
                                        "gpu-perf-filter-time-constant\0"
                                        "gpu-perf-filter-time-constant2\0"
                                        "gpu-perf-integral-gain\0"
                                        "gpu-perf-integral-gain2\0"
                                        "gpu-perf-integral-min-clamp\0"
                                        "gpu-perf-proportional-gain\0"
                                        "gpu-perf-proportional-gain2\0"
                                        "gpu-perf-tgt-utilization\0"
                                        "gpu-power-sample-period\0"
                                        "gpu-ppm-filter-time-constant-ms\0"
                                        "gpu-ppm-ki\0"
                                        "gpu-ppm-kp\0"
                                        "gpu-pwr-filter-time-constant\0"
                                        "gpu-pwr-integral-gain\0"
                                        "gpu-pwr-integral-min-clamp\0"
                                        "gpu-pwr-min-duty-cycle\0"
                                        "gpu-pwr-proportional-gain\0"
                                        "gpu-pwr-sample-period-aic-clks\0";

static int copy_properties(void *dt, int child, int in, const char *props, u32 *total)
{
    for (const char *prop = props; *prop; prop += strlen(prop) + 1) {
        u32 size = 0;
        const void *value = adt_getprop(adt, in, prop, &size);
        if (!value)
            continue;
        if (size > MAX_PROPERTY_BYTES || size > MAX_TOTAL_BYTES - *total)
            return -1;
        *total += size;
        char name[64] = "adt,";
        size_t n = strlen(prop);
        if (n >= sizeof(name) - 4)
            return -1;
        memcpy(name + 4, prop, n + 1);
        if (fdt_setprop(dt, child, name, value, size))
            return -1;
    }
    return 0;
}
#define COPY_PROPS(props) copy_properties(dt, child, in, props, &total)

static int export_metadata(void *dt, int chosen)
{
    int out = fdt_add_subnode(dt, chosen, EXPORT_NAME);
    if (out < 0)
        return -1;
    if (fdt_setprop_u32(dt, out, "schema-version", 1) ||
        fdt_setprop_string(dt, out, "encoding", "raw-adt-little-endian") ||
        fdt_setprop_u32(dt, out, "exporter-revision", 4))
        goto fail;

    /* Unlike adt,* properties this is an ordinary big-endian FDT pair. */
    fdt64_t usable[] = {cpu_to_fdt64(kboot_ram_base()), cpu_to_fdt64(kboot_ram_size())};
    if (fdt_setprop(dt, out, "usable-memory", usable, sizeof(usable)))
        goto fail;

    u32 total = 0;
    unsigned int i = 0;
    for (const char *p = node_paths; *p; i++) {
        const char *node = p;
        const char *path = node + strlen(node) + 1;
        p = path + strlen(path) + 1;
        int in = adt_path_offset(adt, path);
        /* Missing optional nodes remain absent; sgx and gfx-asc are required. */
        if (in < 0) {
            if (i == 1 || i == 2)
                goto fail;
            continue;
        }
        int child = fdt_add_subnode(dt, out, node);
        if (child < 0 || fdt_setprop_string(dt, child, "adt-path", path))
            goto fail;
        if (i < 5 && COPY_PROPS(properties))
            goto fail;
        if (i == 1 && COPY_PROPS(tuning_properties))
            goto fail;
        if ((i == 2 || i == 5) && COPY_PROPS(segment_properties))
            goto fail;
        if (i == 6 && COPY_PROPS(dram_properties))
            goto fail;
        if (i == 7 && COPY_PROPS(root_properties))
            goto fail;
    }
    struct gfx_fw_image_info image;
    if (firmware_gfx_image_info(&image)) {
        if (fdt_setprop(dt, out, "image-uuid", image.uuid, sizeof(image.uuid)) ||
            fdt_setprop_u32(dt, out, "image-patchbay-offset", image.patchbay_offset) ||
            fdt_setprop_u32(dt, out, "image-patchbay-size", image.patchbay_size) ||
            fdt_setprop_u32(dt, out, "image-text-size", image.text_size))
            goto fail;
        char version[GFX_FW_VERSION_MAX];
        if (firmware_gfx_rtkit_version(version) &&
            fdt_setprop_string(dt, out, "image-rtkit-version", version))
            goto fail;
    }
    if (fdt_setprop(dt, out, "complete", NULL, 0))
        goto fail;
    return 0;

fail:
    return -1;
}

int dt_gpu_t8122_diagnostics(void *dt)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    int len = 0;
    const char *opt = chosen < 0 ? NULL : fdt_getprop(dt, chosen, "aurora,t8122-gpu-diag", &len);
    if (!opt || len != 2 || opt[0] != '1' || opt[1] != '\0')
        return 0;
    if (fdt_path_offset(dt, EXPORT_PATH) >= 0)
        return 0;

    size_t size = fdt_totalsize(dt);
    void *copy = malloc(size);
    if (!copy)
        return 0;
    memcpy(copy, dt, size);
    if (!export_metadata(copy, chosen))
        memcpy(dt, copy, size);
    free(copy);
    return 0;
}
