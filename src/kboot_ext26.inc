/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Handoff of the running external display processor of an M3 MacBook Air
 * (J613) on macOS 26.6.2 firmware. Included by kboot.c, whose device tree
 * helpers this uses. See t8122_25g83.h for the rest of that support.
 */

/* Native26 validates the inherited stream using the public locked-DART walker. */
static const char *ext26_step = "not-started";
static char ext26_detail[256];

static void dt_ext26_step(const char *step)
{
    ext26_step = step;
    ext26_detail[0] = 0;
    printf("FDT: J613 ext26 step=%s\n", step);
}

/* This receipt is written to the original tree after commit/rollback. */
static void dt_ext26_result(int error)
{
    char result[512];
    snprintf(result, sizeof(result), "step=%s error=%d%s%s", ext26_step, error,
             ext26_detail[0] ? " " : "", ext26_detail);
    printf("FDT: J613 ext26 result: %s\n", result);
    int chosen = fdt_path_offset(dt, "/chosen");
    int ret = chosen < 0
                  ? chosen
                  : fdt_setprop_string(dt, chosen, "aurora,j613-25g83-dcpext-result", result);
    if (ret)
        printf("FDT: J613 ext26 result publication failed: %d\n", ret);
}

struct dt_ext26_pages {
    const struct adt_segment_ranges *segments;
    u64 seen[4];
};

static int dt_ext26_page(u64 iova, u64 physical, void *cookie)
{
    struct dt_ext26_pages *p = cookie;
    for (unsigned int index = 0; index < 4; index++) {
        const struct adt_segment_ranges *s = p->segments + index;
        u64 bytes = ALIGN_UP((u64)s->size, SZ_16K);
        u64 start = s->remap & ((1UL << 36) - 1);
        if (index == 2 || iova < start || iova - start >= bytes)
            continue;
        if (physical != s->phys + iova - start)
            return -1;
        p->seen[index] += SZ_16K;
        return 0;
    }
    return -1;
}

/* No power or DART writes: an unlocked inherited stream is refused. */
static int dt_ext26_power(const struct pmgr_gate *gate, unsigned int depth)
{
    if (!gate->found || depth == 16)
        return -1;
    if (!gate->virt) {
        if (!gate->psreg)
            return -1;
        u32 state = read32(gate->psreg);
        printf("FDT: J613 ext26 power gate=%u address=%lx state=%x\n", gate->id, gate->psreg,
               state);
        if (((state >> 4) & 15) != 15 && !((state & BIT(28)) && (state & 15) == 15))
            return -1;
    }
    for (unsigned int parent = 0; parent < 2; parent++) {
        struct pmgr_gate ancestor;
        u16 id = gate->parent[parent];
        if (!id || id == gate->id)
            continue;
        if (pmgr_device_gate(gate->die, id, &ancestor) || dt_ext26_power(&ancestor, depth + 1))
            return -1;
    }
    return 0;
}

/* Hold the inherited CPU carrier before Linux's power-domain provider probes. */
static int dt_ext26_retain_cpu(const char *alias)
{
    int ext = fdt_path_offset(dt, alias), len;
    const fdt32_t *pd = ext < 0 ? NULL : fdt_getprop(dt, ext, "power-domains", &len);
    if (!pd || len != sizeof(*pd))
        return -1;
    int cpu = fdt_node_offset_by_phandle(dt, fdt32_ld(pd));
    const char *label = cpu < 0 ? NULL : fdt_getprop(dt, cpu, "label", &len);
    if (!label || len != sizeof("dispext_cpu") || memcmp(label, "dispext_cpu", len) ||
        fdt_node_check_compatible(dt, cpu, "apple,t8122-pmgr-pwrstate"))
        return -1;
    const fdt32_t *reg = fdt_getprop(dt, cpu, "reg", &len);
    if (!reg || len != 8 || fdt32_ld(reg) != 0x488 || fdt32_ld(reg + 1) != 4)
        return -1;
    if (fdt_setprop(dt, cpu, "apple,firmware-owned", NULL, 0))
        return -1;
    printf("FDT: J613 ext26 CPU domain retained before Linux PMGR probe; no power/reset write\n");
    return 0;
}

static int dt_ext26_publish(const char *alias, const u32 state[4], const char *uuid)
{
    int node = fdt_path_offset(dt, alias);
    const fdt32_t compat[] = {cpu_to_fdt32(26), cpu_to_fdt32(6), cpu_to_fdt32(2)};
    if (node < 0 || fdt_setprop(dt, node, "apple,firmware-compat", compat, sizeof(compat)) ||
        fdt_setprop(dt, node, "apple,j613-25g83-dcpext-boot-state", state, 4 * sizeof(*state)) ||
        fdt_setprop_string(dt, node, "apple,firmware-uuid", uuid))
        return -1;
    node = fdt_path_offset(dt, alias);
    return node < 0 ? -1 : fdt_setprop_u32(dt, node, "apple,j613-25g83-dcpext-handoff", 1);
}

static int dt_ext26_snapshot_inner(const char *alias)
{
    int panel = fdt_path_offset(dt, "dcp"), ext = fdt_path_offset(dt, alias), length;
    dt_ext26_step("internal-mapping-handoff");
    if (panel < 0 || !fdt_getprop(dt, panel, "apple,j613-25g83-mapping-handoff", NULL))
        return os_firmware.version == V26_6_2 ? -1
                                              : 0; /* The unchanged classic reservation path. */
    dt_ext26_step("board-firmware-alias");
    if (ext < 0 || chip_id != T8122 || os_firmware.version != V26_6_2 ||
        fdt_node_check_compatible(dt, 0, "apple,j613") || strcmp(alias, "dcpext"))
        return -1;
    dt_ext26_step("ADT-external-nub");
    int nub = adt_path_offset(adt, "/arm-io/dcpext/iop-dcpext-nub");
    u32 bytes, loaded;
    if (nub < 0)
        return -1;
    dt_ext26_step("ADT-segments-UUID-preloaded");
    const struct adt_segment_ranges *segments = adt_getprop(adt, nub, "segment-ranges", &bytes);
    const char *uuid = adt_getprop(adt, nub, "uuid", &loaded);
    if (!segments || bytes != 4 * sizeof(*segments) || !uuid ||
        loaded != sizeof("C042E95C-B9D8-3F0E-94B3-582A08AA6FDD") ||
        memcmp(uuid, "C042E95C-B9D8-3F0E-94B3-582A08AA6FDD", loaded) ||
        ADT_GETPROP(adt, nub, "pre-loaded", &loaded) != sizeof(loaded) || loaded != 1)
        return -1;
    dt_ext26_step("segment-flags");
    const u32 flags[] = {1, 0, 10, 2};
    for (unsigned int i = 0; i < 4; i++)
        if (segments[i].unk != flags[i])
            return -1;
    /* Require the complete power ancestry before reading processor MMIO. */
    dt_ext26_step("power-ancestry");
    struct pmgr_gate gate;
    unsigned int gates = 0;
    while (!pmgr_adt_gate("/arm-io/dcpext", "clock-gates", gates, &gate)) {
        if (gates++ == 16 || dt_ext26_power(&gate, 0))
            return -1;
    }
    if (!gates)
        return -1;
    dt_ext26_step("ADT-register-resources");
    u64 coproc, span, iommu;
    int path[8];
    if (adt_path_offset_trace(adt, "/arm-io/dcpext", path) < 0 ||
        adt_get_reg(adt, path, "reg", 0, &coproc, &span) ||
        adt_path_offset_trace(adt, "/arm-io/dart-dcpext", path) < 0 ||
        adt_get_reg(adt, path, "reg", 0, &iommu, &span))
        return -1;
    dt_ext26_step("DT-coproc-register");
    const fdt64_t *reg = fdt_getprop(dt, ext, "reg", &length);
    if (!reg || length < 16 || fdt64_ld(reg) != coproc)
        return -1;
    dt_ext26_step("DT-firmware-DART-register");
    int provider = dt_get_iommu_node(ext, 0);
    reg = provider < 0 ? NULL : fdt_getprop(dt, provider, "reg", &length);
    if (!reg || length < 16 || fdt64_ld(reg) != iommu)
        return -1;
    dt_ext26_step("ADT-DART-window");
    u64 window, window_size;
    int adart = adt_path_offset(adt, "/arm-io/dart-dcpext");
    if (adart < 0 || !adt_is_compatible(adt, adart, "dart,t8110"))
        return -1;
    if (ADT_GETPROP(adt, adart, "vm-base", &window) != sizeof(window) ||
        ADT_GETPROP(adt, adart, "vm-size", &window_size) != sizeof(window_size))
        return -1;
    dt_ext26_step("DT-DART-window");
    const fdt64_t *range = fdt_getprop(dt, provider, "apple,dma-range", &length);
    if (!range || length != 16 || fdt64_ld(range) != window || fdt64_ld(range + 1) != window_size)
        return -1;
    dt_ext26_step("hardware-boot-state");
    u32 state[4] = {1, read32(coproc + 0x44), read32(coproc + 0x48), read32(iommu + 0x200)};
    printf("FDT: J613 ext26 power=%u control=%x status=%x protect=%x\n", state[0], state[1],
           state[2], state[3]);
    if (!(state[3] & 1))
        return -1;
    dt_ext26_step("ADT-DRAM");
    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram, size;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram) != sizeof(dram) ||
        ADT_GETPROP(adt, chosen, "dram-size", &size) != sizeof(size))
        return -1;
    dt_ext26_step("locked-stream5-pages");
    struct dt_ext26_pages maps = {.segments = segments};
    if (dart_walk_locked_t8110(iommu, min(span, fdt64_ld(reg + 1)), 5, dram, size, dt_ext26_page,
                               &maps))
        return -1;
    dt_ext26_step("segment-page-coverage");
    for (unsigned int i = 0; i < 4; i++)
        if (i != 2 && maps.seen[i] != ALIGN_UP((u64)segments[i].size, SZ_16K))
            return -1;
    /* Reserve every inherited root/leaf page, retaining the public DART view. */
    dt_ext26_step("locked-table-collection");
    u64 *tables = malloc(2049 * sizeof(*tables));
    size_t count = 0;
    int result = -1;
    if (!tables) {
        snprintf(ext26_detail, sizeof(ext26_detail),
                 "substep=allocation expected-bytes=%zu actual=null", 2049 * sizeof(*tables));
        result = -12;
        goto done;
    }
    result = dart_collect_native_t8110(iommu, 5, dram, size, tables, 2049, &count, ext26_detail,
                                       sizeof(ext26_detail));
    if (result)
        goto done;
    result = -1;
    dt_ext26_step("table-reservations");
    for (size_t i = 0; i < count; i++) {
        char name[64];
        snprintf(name, sizeof(name), "dcpext26-tables@%lx", tables[i]);
        if (dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, tables[i], SZ_16K) < 0)
            goto done;
    }
    for (unsigned int i = 0; i < 4; i++)
        state[i] = cpu_to_fdt32(state[i]);
    dt_ext26_step("identity-state-publication");
    result = dt_ext26_publish(alias, state, uuid);
done:
    free(tables);
    return result;
}

static int dt_ext26_snapshot(const char *alias)
{
    int previous = exc_guard;
    int faults = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    int result = dt_ext26_snapshot_inner(alias);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = previous;
    if (exc_count != faults) {
        char prior_detail[sizeof(ext26_detail)];
        memcpy(prior_detail, ext26_detail, sizeof(prior_detail));
        snprintf(ext26_detail, sizeof(ext26_detail), "substep=guard-fault prior=%.190s",
                 prior_detail);
        printf("FDT: J613 ext26 MMIO fault during %s\n", ext26_step);
        return -1;
    }
    return result;
}

static int dt_ext26_reserve(const char *alias)
{
    int nub = adt_path_offset(adt, "/arm-io/dcpext/iop-dcpext-nub");
    u32 length;
    const struct adt_segment_ranges *segments = adt_getprop(adt, nub, "segment-ranges", &length);
    int owner = fdt_path_offset(dt, alias);
    u32 phandle = fdt_get_phandle(dt, owner);
    if (!phandle &&
        (fdt_generate_phandle(dt, &phandle) || fdt_setprop_u32(dt, owner, "phandle", phandle)))
        return -1;
    const char *names[] = {"asc-firmware", "dcp_data", "os_log", "heap"};
    for (unsigned int i = 0; i < 4; i++) {
        u64 physical = segments[i].phys;
        u64 bytes = ALIGN_UP((u64)segments[i].size, SZ_16K);
        /* Only firmware text and the log buffer are shared with the internal DCP. */
        int found = dt_dcpext_existing_reservation(physical, bytes, i == 0 || i == 2);
        if (found == -FDT_ERR_INTERNAL)
            return -1;
        if (found < 0) {
            char name[64];
            snprintf(name, sizeof(name), "ext26-%s@%lx", names[i], physical);
            found = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, physical, bytes);
        }
        if (found < 0)
            return -1;
        u32 mem = fdt_get_phandle(dt, found);
        if (!mem)
            return -1;
        if (i != 2 &&
            dt_device_set_reserved_mem(found, names[i], phandle, segments[i].remap, bytes))
            return -1;
        if (i == 2 && fdt_getprop(dt, found, "iommu-addresses", NULL))
            return -1;
        if (dt_device_add_mem_region(alias, mem, names[i]))
            return -1;
    }
    return dt_set_dcp_firmware(alias);
}
