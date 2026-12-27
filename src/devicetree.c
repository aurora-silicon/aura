/* SPDX-License-Identifier: MIT */

#include "devicetree.h"
#include "utils.h"

#include "libfdt/libfdt.h"

static u64 dt_read_cells(const fdt32_t *cells, int count)
{
    u64 value = 0;

    while (count--)
        value = (value << 32) | fdt32_ld(cells++);
    return value;
}

void dt_parse_ranges(void *dt, int node, struct dt_ranges_tbl *ranges)
{
    if (!ranges)
        return;

    for (int i = 0; i < DT_MAX_RANGES; i++)
        ranges[i] = (struct dt_ranges_tbl){0};

    if (!dt || node < 0)
        return;

    int len;
    const fdt32_t *cells = fdt_getprop(dt, node, "ranges", &len);
    int parent = fdt_parent_offset(dt, node);

    if (!cells || len <= 0 || parent < 0)
        return;

    /* Each entry is (child address, parent address, size), at the nodes' own cell widths. */
    int child_ac = fdt_address_cells(dt, node);
    int child_sc = fdt_size_cells(dt, node);
    int parent_ac = fdt_address_cells(dt, parent);
    if (child_ac < 1 || child_ac > 2 || child_sc < 1 || child_sc > 2 || parent_ac < 1 ||
        parent_ac > 2)
        return;

    int stride = child_ac + parent_ac + child_sc;
    int entry_size = stride * (int)sizeof(fdt32_t);
    if (len % entry_size)
        return;

    int num_entries = len / entry_size;
    int idx = 0;

    for (int i = 0; i < num_entries && idx < DT_MAX_RANGES; i++, cells += stride) {
        u64 size = dt_read_cells(cells + child_ac + parent_ac, child_sc);
        if (!size)
            continue;
        ranges[idx].start = dt_read_cells(cells, child_ac);
        ranges[idx].parent = dt_read_cells(cells + child_ac, parent_ac);
        ranges[idx].size = size;
        idx++;
    }
}

u64 dt_translate_address(struct dt_ranges_tbl *ranges, u64 addr)
{
    if (!ranges)
        return addr;

    for (int idx = 0; idx < DT_MAX_RANGES; ++idx) {
        if (ranges[idx].size == 0)
            break;
        /* An offset into the window, so that a window that ends at 2^64 does not wrap */
        if (addr >= ranges[idx].start && addr - ranges[idx].start < ranges[idx].size) {
            u64 offset = addr - ranges[idx].start;
            if (offset > ~(u64)0 - ranges[idx].parent)
                return 0;
            return ranges[idx].parent + offset;
        }
    }

    return addr;
}

/*
 * The first address of node's reg, read at the #address-cells of its parent
 * bus. False if a width is not one or two cells (the size may also be none),
 * or there is no reg or it is not a whole number of entries.
 */
bool dt_reg_address(void *dt, int bus, int node, u64 *addr)
{
    int len;
    int ac, sc, entry_size;
    const fdt32_t *reg;

    if (!dt || !addr || bus < 0 || node < 0)
        return false;

    ac = fdt_address_cells(dt, bus);
    sc = fdt_size_cells(dt, bus);
    if (ac < 1 || ac > 2 || sc < 0 || sc > 2)
        return false;

    reg = fdt_getprop(dt, node, "reg", &len);
    entry_size = (ac + sc) * (int)sizeof(*reg);
    if (!reg || len < entry_size || len % entry_size)
        return false;

    *addr = dt_read_cells(reg, ac);
    return true;
}

/*
 * The CPU address of node's first reg entry: read at its bus's #address-cells,
 * then mapped through the ranges of every bus up to the root, each entry read
 * at the bus's own and its parent's cell widths. An empty ranges maps one to
 * one, and so does a bus none of whose entries holds the address, as the
 * nearest-ranges translation this replaces did: some trees place nodes outside
 * their soc's ranges. Below the root's children that is logged, since the
 * address is then matched against the next bus's ranges as if it already were
 * one of that bus's addresses. 0 if a bus has no ranges, a width is not one or
 * two cells, the reg or a ranges is not a whole number of entries, or a parent
 * translation wraps 64-bit address space.
 */
u64 dt_get_address(void *dt, int node)
{
    int bus;
    int len;
    u64 addr;

    if (!dt || node < 0)
        return 0;

    bus = fdt_parent_offset(dt, node);
    if (bus < 0 || !dt_reg_address(dt, bus, node, &addr))
        return 0;

    /* The root's children already use the CPU's address space. */
    while (bus > 0) {
        int parent = fdt_parent_offset(dt, bus);
        const fdt32_t *ranges = fdt_getprop(dt, bus, "ranges", &len);

        if (parent < 0 || !ranges || len < 0)
            return 0;
        if (len) {
            int child_ac = fdt_address_cells(dt, bus);
            int child_sc = fdt_size_cells(dt, bus);
            int parent_ac = fdt_address_cells(dt, parent);
            if (child_ac < 1 || child_ac > 2 || child_sc < 1 || child_sc > 2 || parent_ac < 1 ||
                parent_ac > 2)
                return 0;

            int stride = child_ac + parent_ac + child_sc;
            int entry_size = stride * (int)sizeof(*ranges);
            if (len % entry_size)
                return 0;

            int num_entries = len / entry_size;
            int i;

            for (i = 0; i < num_entries; i++, ranges += stride) {
                u64 start = dt_read_cells(ranges, child_ac);
                u64 size = dt_read_cells(ranges + child_ac + parent_ac, child_sc);

                if (addr >= start && addr - start < size) {
                    u64 parent_base = dt_read_cells(ranges + child_ac, parent_ac);
                    u64 offset = addr - start;
                    if (offset > ~(u64)0 - parent_base)
                        return 0;
                    addr = parent_base + offset;
                    break;
                }
            }
            if (i == num_entries && parent > 0) {
                const char *node_name = fdt_get_name(dt, node, NULL);
                const char *bus_name = fdt_get_name(dt, bus, NULL);
                (void)node_name;
                (void)bus_name;
                printf("FDT: %s: 0x%llx is outside the ranges of %s\n",
                       node_name ? node_name : "<unknown>", (unsigned long long)addr,
                       bus_name ? bus_name : "<unknown>");
            }
        }
        bus = parent;
    }

    return addr;
}
