/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * PMP values for a DT without the pmp alias (T6050, whose PMP is pmp0): pair each enabled PMP
 * with its ADT node by register window and copy this Mac's values onto it, as kboot.c's alias
 * path does, without touching its status. A board DT carries one Mac's values, and they vary from
 * Mac to Mac (the DRAM vendor, for one). Never fatal and all or nothing: an unpaired or ambiguous
 * window, a missing nub, a malformed value or a full DT leaves the node as the DT has it.
 *
 * The code goes in .rodata (AURA_XTEXT): the raw image puts kboot.o's code in the .init slot, and
 * neither that nor .text has room for it.
 */

#include "kboot_pmp.h"
#include "adt.h"
#include "devicetree.h"
#include "malloc.h"
#include "string.h"
#include "types.h"
#include "utils.h"
#include "vsprintf.h"

#include "libfdt/libfdt.h"

static AURA_XTEXT bool adt_name_is_component(const char *s, u32 nlen)
{
    if (!s || nlen < 2 || s[nlen - 1] != '\0')
        return false;
    for (u32 i = 0; i < nlen - 1; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x21 || c > 0x7e || c == '/')
            return false;
    }
    return true;
}

static AURA_XTEXT int adt_find_pmp_nub(int pmp_anode, const char *name)
{
    char expected[64];
    int elen = snprintf(expected, sizeof(expected), "iop-%s-nub", name);

    if (elen <= 0 || (size_t)elen >= sizeof(expected))
        return -1;
    int child = pmp_anode;
    ADT_FOREACH_CHILD(adt, child)
    {
        u32 nlen = 0;
        const char *cname = adt_getprop(adt, child, "name", &nlen);
        if (cname && nlen == (u32)elen + 1 && !memcmp(cname, expected, nlen))
            return child;
    }
    return -1;
}

/*
 * The ADT node of device_type "pmp" that has a register window at @address, with its name in
 * @name and the window's size in @window: -1 if none has it, -2 if more than one does. The window
 * joins the two trees, as for the DARTs: names need not match (T6050's DT has pmp@284e00000, whose
 * first reg, the PMP window 0x284500000, is the ADT pmp0's third).
 */
static AURA_XTEXT int adt_find_pmp_by_window(u64 address, u64 *window, char *name, size_t name_size)
{
    int path[8];
    int arm_io = adt_path_offset_trace(adt, "/arm-io", path);
    int depth = 0, found = -1;

    if (arm_io < 0)
        return -1;
    while (depth < (int)ARRAY_SIZE(path) && path[depth])
        depth++;
    if (depth + 1 >= (int)ARRAY_SIZE(path))
        return -1;
    path[depth + 1] = 0;

    int node = arm_io;
    ADT_FOREACH_CHILD(adt, node)
    {
        u32 len = 0, nlen = 0;
        const char *type = adt_getprop(adt, node, "device_type", &len);

        if (!type || len != sizeof("pmp") || memcmp(type, "pmp", sizeof("pmp")))
            continue;
        const char *child = adt_getprop(adt, node, "name", &nlen);
        if (nlen > name_size || !adt_name_is_component(child, nlen))
            continue;
        path[depth] = node;
        for (int i = 0; i < 16; i++) {
            u64 base, size;

            if (adt_get_reg(adt, path, "reg", i, &base, &size) < 0)
                break;
            if (base != address)
                continue;
            if (found >= 0)
                return -2;
            found = node;
            *window = size;
            memcpy(name, child, nlen);
            break;
        }
    }
    return found;
}

/* The size of @node's first reg entry, at its bus's #address-cells and #size-cells: 0 if none */
static AURA_XTEXT u64 dt_first_reg_size(void *dt, int node)
{
    int bus = fdt_parent_offset(dt, node), len;
    int ac = bus < 0 ? -1 : fdt_address_cells(dt, bus);
    int sc = bus < 0 ? -1 : fdt_size_cells(dt, bus);
    const fdt32_t *reg = fdt_getprop(dt, node, "reg", &len);

    if (ac < 1 || ac > 2 || sc < 1 || sc > 2 || !reg || len < (int)((ac + sc) * sizeof(*reg)))
        return 0;
    return sc == 2 ? ((u64)fdt32_ld(&reg[ac]) << 32) | fdt32_ld(&reg[ac + 1]) : fdt32_ld(&reg[ac]);
}

/*
 * The SRAM a system sleep must keep for the PMP whose SRAM window, at @base, is @size bytes: its
 * firmware's __DATA segment, as an offset into the window and a length in @keep. ADT @anode's
 * segment-names gives one non-empty name per segment-ranges entry, separated by ';' and ended by
 * at most one NUL as its last byte, and exactly one of them is __DATA. Linux keeps the range a
 * 32-bit word at a time, so both ends are word aligned. 0 when all of that holds and the segment
 * lies inside the window, -1 otherwise.
 */
static AURA_XTEXT int adt_pmp_sram_keep(int anode, u64 base, u64 size, u32 keep[2])
{
    u32 names_len = 0, seg_len = 0, count = 0, data_index = 0, found = 0;
    const char *names = adt_getprop(adt, anode, "segment-names", &names_len);
    const struct adt_segment_ranges *seg = adt_getprop(adt, anode, "segment-ranges", &seg_len);

    if (!names || !seg || !seg_len || seg_len % sizeof(*seg))
        return -1;
    for (u32 i = 0, start = 0; i <= names_len; i++) {
        bool last = i == names_len || names[i] == '\0';

        /* A NUL ends the list only as the property's last byte */
        if (i < names_len && names[i] == '\0' && i != names_len - 1)
            return -1;
        if (!last && names[i] != ';')
            continue;
        if (i == start)
            return -1;
        if (i - start == sizeof("__DATA") - 1 && !memcmp(names + start, "__DATA", i - start)) {
            data_index = count;
            found++;
        }
        count++;
        if (last)
            break;
        start = i + 1;
    }
    if (found != 1 || count != seg_len / sizeof(*seg))
        return -1;

    struct adt_segment_ranges data;
    memcpy(&data, &seg[data_index], sizeof(data));
    if (!data.size || data.phys < base || data.phys - base > size ||
        data.size > size - (data.phys - base) || data.phys - base > 0xffffffff ||
        (data.phys - base) % sizeof(u32) || data.size % sizeof(u32))
        return -1;
    keep[0] = data.phys - base;
    keep[1] = data.size;
    return 0;
}

AURA_XTEXT int kboot_pmp_set_sram_keep(void *dt, int pmp_node)
{
    u64 address = dt_get_address(dt, pmp_node);
    u64 dt_window = dt_first_reg_size(dt, pmp_node);

    if (!address || !dt_window)
        return 0;

    u64 window = 0;
    char name[32];
    int anode = adt_find_pmp_by_window(address, &window, name, sizeof(name));
    if (anode < 0)
        return 0;

    u32 keep[2] = {0, 0};
    if (adt_pmp_sram_keep(anode, address, min(window, dt_window), keep))
        return 0;

    fdt32_t keep_be[2] = {cpu_to_fdt32(keep[0]), cpu_to_fdt32(keep[1])};
    if (fdt_setprop(dt, pmp_node, "apple,sram-keep", keep_be, sizeof(keep_be)))
        return -1;

    printf("FDT: pmp: keeping 0x%x bytes at 0x%x of SRAM over a sleep (ADT %s __DATA)\n", keep[1],
           keep[0], name);
    return 0;
}

AURA_XTEXT int kboot_pmp_set_by_window(void *dt, int dt_bufsize,
                                       int (*fill)(int pmp_node, int nub_anode))
{
    int node = -1, enabled = 0;

    while ((node = fdt_node_offset_by_compatible(dt, node, "apple,t6000-pmp-v2")) >= 0) {
        int len;
        const char *status = fdt_getprop(dt, node, "status", &len);
        if (status ? (len <= 0 || status[len - 1] != '\0' ||
                      (strcmp(status, "okay") && strcmp(status, "ok")))
                   : len != -FDT_ERR_NOTFOUND)
            continue;
        enabled++;

        char path[64], name[32];
        if (fdt_get_path(dt, node, path, sizeof(path)))
            snprintf(path, sizeof(path), "pmp");
        u64 address = dt_get_address(dt, node), window = 0;
        int anode = address ? adt_find_pmp_by_window(address, &window, name, sizeof(name)) : -1;
        if (anode < 0) {
            printf("FDT: %s: %s at 0x%lx; keeping the DT's values\n", path,
                   !address      ? "no register window"
                   : anode == -2 ? "more than one ADT PMP has its window"
                                 : "no ADT PMP has its window",
                   address);
            continue;
        }
        int nub_anode = adt_find_pmp_nub(anode, name);
        void *saved = nub_anode < 0 ? NULL : malloc(dt_bufsize);
        if (!saved) {
            printf("FDT: %s: %s; keeping the DT's values\n", path,
                   nub_anode < 0 ? "no ADT PMP nub" : "no memory for the PMP values");
            continue;
        }
        memcpy(saved, dt, dt_bufsize);
        u32 keep[2] = {0, 0};
        u64 dt_window = dt_first_reg_size(dt, node);
        bool have_keep = !adt_pmp_sram_keep(anode, address, min(window, dt_window), keep);
        fdt32_t keep_be[2] = {cpu_to_fdt32(keep[0]), cpu_to_fdt32(keep[1])};
        if (fill(node, nub_anode) ||
            (have_keep && fdt_setprop(dt, node, "apple,sram-keep", keep_be, sizeof(keep_be)))) {
            memcpy(dt, saved, dt_bufsize);
            printf("FDT: %s: ADT %s values not copied; keeping the DT's values\n", path, name);
        } else {
            if (have_keep)
                printf("FDT: %s: keeping 0x%x bytes at 0x%x of SRAM over a sleep (ADT %s __DATA)\n",
                       path, keep[1], keep[0], name);
            else
                printf(
                    "FDT: %s: no usable __DATA range in ADT %s; keeping the DT's apple,sram-keep\n",
                    path, name);
            const fdt32_t *bdid = fdt_getprop(dt, node, "apple,board-id", NULL);
            const fdt32_t *dvid = fdt_getprop(dt, node, "apple,dram-vendor-id", NULL);
            printf("FDT: %s: this Mac's PMP values from ADT %s (board-id %u, dram-vendor-id %u)\n",
                   path, name, fdt32_ld(bdid), fdt32_ld(dvid));
        }
        free(saved);
    }
    if (!enabled)
        printf("FDT: pmp not found in devtree\n");
    return 0;
}
