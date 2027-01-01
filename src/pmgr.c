/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "pmgr.h"
#include "adt.h"
#include "string.h"
#include "types.h"
#include "utils.h"

#define PMGR_RESET        BIT(31)
#define PMGR_AUTO_ENABLE  BIT(28)
#define PMGR_PS_AUTO      GENMASK(27, 24)
#define PMGR_PARENT_OFF   BIT(11)
#define PMGR_DEV_DISABLE  BIT(10)
#define PMGR_WAS_CLKGATED BIT(9)
#define PMGR_WAS_PWRGATED BIT(8)
#define PMGR_PS_ACTUAL    GENMASK(7, 4)
#define PMGR_PS_TARGET    GENMASK(3, 0)

#define PMGR_POLL_TIMEOUT 10000

#define PMGR_FLAG_VIRTUAL     0x10
#define PMGR_MAX_PARENT_DEPTH 32

struct pmgr_device {
    u8 flags;
    u16 unk1;
    u8 id1;
    union {
        struct {
            u8 parent[2];
            u8 unk2[2];
        } u8id;
        struct {
            u16 parent[2];
        } u16id;
    };
    u8 unk3[2];
    u8 addr_offset;
    u8 psreg_idx;
    u8 unk4[4];
    struct {
        u32 offset : 24;
        u32 group : 8;
    } group_and_offset;
    u8 unk5[6];
    u16 id2;
    u8 unk6[4];
    const char name[0x10];
} PACKED;

static int pmgr_initialized = 0;

static int pmgr_path[8];
static int pmgr_offset;
static int pmgr_dies;
static const char pmgr_name_t8103[] = "/arm-io/pmgr";
static const char pmgr_name_t8152[] = "/arm-io/pmgr-child";
const char *pmgr_name = pmgr_name_t8103;

static const u32 *pmgr_ps_regs = NULL;
static u32 pmgr_ps_regs_len = 0;

static const struct pmgr_device *pmgr_devices = NULL;
static u32 pmgr_devices_len = 0;

static bool pmgr_u8id = false;
static bool pmgr_use_group_and_offset = false;
static bool pmgr_protected_addr(uintptr_t addr);
/* While a running OS owns the PMGR (the debug link's re-take under the virtualized SPTM): a domain
 * that is already on keeps its word, including the auto bits the OS configured. */
bool pmgr_keep_configured;

static bool pmgr_protected_device(const struct pmgr_device *device)
{
    return chip_id == T8140 && (!strncmp(device->name, "DISP_CPU", sizeof(device->name)) ||
                                !strncmp(device->name, "DISPEXT0_CPU", sizeof(device->name)));
}

static uintptr_t pmgr_get_psreg(u8 idx)
{
    if (((u32)idx + 1) * 12 > pmgr_ps_regs_len) {
        printf("pmgr: Index %d is out of bounds for ps-regs\n", idx);
        return 0;
    }

    u32 reg_idx = pmgr_ps_regs[3 * idx];
    u32 reg_offset = pmgr_ps_regs[3 * idx + 1];

    u64 pmgr_reg;
    if (adt_get_reg(adt, pmgr_path, "reg", reg_idx, &pmgr_reg, NULL) < 0) {
        printf("pmgr: Error getting %s regs\n", pmgr_name);
        return 0;
    }

    return pmgr_reg + reg_offset;
}

int pmgr_set_mode(uintptr_t addr, u8 target_mode)
{
    if (!addr)
        return -1;
    if (pmgr_protected_addr(addr)) {
        if (FIELD_GET(PMGR_PS_ACTUAL, read32(addr)) == target_mode)
            return 0;
        printf("pmgr: refusing protected display CPU power transition at 0x%lx\n", addr);
        return -1;
    }
    if (pmgr_keep_configured && target_mode && (read32(addr) & PMGR_PS_TARGET) &&
        (read32(addr) & PMGR_PS_ACTUAL))
        return 0;
    mask32(addr, PMGR_AUTO_ENABLE | PMGR_WAS_CLKGATED | PMGR_WAS_PWRGATED | PMGR_PS_TARGET,
           FIELD_PREP(PMGR_PS_TARGET, target_mode));
    if (poll32(addr, PMGR_PS_ACTUAL, FIELD_PREP(PMGR_PS_ACTUAL, target_mode), PMGR_POLL_TIMEOUT) <
        0) {
        printf("pmgr: timeout while trying to set mode %x for device at 0x%lx: %x\n", target_mode,
               addr, read32(addr));
        return -1;
    }

    return 0;
}

static u16 pmgr_adt_get_id(const struct pmgr_device *device)
{
    if (pmgr_u8id)
        return device->id1;
    else
        return device->id2;
}

static int pmgr_find_device(u16 id, const struct pmgr_device **device)
{
    for (size_t i = 0; i < pmgr_devices_len; ++i) {
        const struct pmgr_device *i_device = &pmgr_devices[i];
        if (pmgr_adt_get_id(i_device) != id)
            continue;

        *device = i_device;
        return 0;
    }

    return -1;
}

/* T6050 has die-stride 0x4000000000; at 0x2000000000 its die 1 lands in die 0's MMIO. */
u64 pmgr_die_stride(void)
{
    static u64 stride;

    if (!stride) {
        int node = adt_path_offset(adt, "/arm-io/pmgr");
        if (node < 0 || ADT_GETPROP(adt, node, "die-stride", &stride) < 0 || !stride)
            stride = PMGR_DIE_OFFSET;
    }
    return stride;
}

static uintptr_t pmgr_device_get_addr(u8 die, const struct pmgr_device *device)
{
    if (die >= pmgr_dies)
        return 0;
    uintptr_t addr;
    if (pmgr_use_group_and_offset)
        addr = pmgr_get_psreg(device->group_and_offset.group);
    else
        addr = pmgr_get_psreg(device->psreg_idx);
    if (addr == 0)
        return 0;

    addr += pmgr_die_stride() * die;

    if (pmgr_use_group_and_offset)
        addr += device->group_and_offset.offset;
    else
        addr += (device->addr_offset << 3);

    return addr;
}

static bool pmgr_protected_addr(uintptr_t addr)
{
    if (chip_id != T8140 || !pmgr_devices)
        return false;
    for (size_t i = 0; i < pmgr_devices_len; i++) {
        if (!pmgr_protected_device(&pmgr_devices[i]))
            continue;
        for (u8 die = 0; die < pmgr_dies; die++) {
            if (pmgr_device_get_addr(die, &pmgr_devices[i]) == addr)
                return true;
        }
    }
    return false;
}

static void pmgr_adt_get_parents(const struct pmgr_device *device, u16 parent[2])
{
    if (pmgr_u8id) {
        parent[0] = device->u8id.parent[0];
        parent[1] = device->u8id.parent[1];
    } else {
        parent[0] = device->u16id.parent[0];
        parent[1] = device->u16id.parent[1];
    }
}

/* IDs whose ancestry is already known to be acyclic and complete. Without
 * this, multi-parent domains make the walk exponential in the depth. */
static u8 pmgr_valid_ids[0x10000 / 8];

static int pmgr_validate_parents(u16 id, u16 *ancestors, size_t depth)
{
    const struct pmgr_device *device;
    u16 parents[2];

    if (pmgr_valid_ids[id / 8] & BIT(id % 8))
        return 0;
    if (depth >= PMGR_MAX_PARENT_DEPTH)
        return -1;
    if (pmgr_find_device(id, &device)) {
        /*
         * Apple's tables name parents they do not list: C0-USBCTL-V's parent 81 on
         * base M1, and ISP_CPU_CORE0/1's parent 176 on base M3. As upstream does, a
         * missing parent only fails a request that has to power it, not the whole table.
         */
        if (!depth)
            return -1;
        printf("pmgr: ignoring parent %u, which the ADT does not list\n", id);
        return 0;
    }
    for (size_t i = 0; i < depth; i++) {
        if (ancestors[i] == id)
            return -1;
    }
    ancestors[depth] = id;
    pmgr_adt_get_parents(device, parents);
    for (size_t i = 0; i < ARRAY_SIZE(parents); i++) {
        if (parents[i] && pmgr_validate_parents(parents[i], ancestors, depth + 1))
            return -1;
    }
    pmgr_valid_ids[id / 8] |= BIT(id % 8);
    return 0;
}

static int pmgr_validate_topology(void)
{
    memset(pmgr_valid_ids, 0, sizeof(pmgr_valid_ids));
    for (size_t i = 0; i < pmgr_devices_len; i++) {
        const struct pmgr_device *device = &pmgr_devices[i];
        u16 id = pmgr_adt_get_id(device);
        u16 ancestors[PMGR_MAX_PARENT_DEPTH];

        if (!id || pmgr_validate_parents(id, ancestors, 0))
            return -1;
        for (size_t j = 0; j < i; j++) {
            if (pmgr_adt_get_id(&pmgr_devices[j]) == id)
                return -1;
        }
        if (!(device->flags & PMGR_FLAG_VIRTUAL)) {
            for (u8 die = 0; die < pmgr_dies; die++) {
                if (!pmgr_device_get_addr(die, device))
                    return -1;
            }
        }
    }
    return 0;
}

static int pmgr_set_mode_traced(u8 die, u16 id, const struct pmgr_device *device, u8 mode,
                                bool trace)
{
    uintptr_t addr = pmgr_device_get_addr(die, device);
    if (!addr)
        return -1;

    int ret = pmgr_set_mode(addr, mode);
    if (trace)
        printf("pmgr: %d.%s (%u) mode %x at 0x%lx: 0x%x%s\n", die, device->name, id, mode, addr,
               read32(addr), ret ? " failed" : "");
    return ret;
}

static int pmgr_set_mode_recursive_inner(u8 die, u16 id, u8 target_mode, bool recurse, bool trace,
                                         unsigned int depth)
{
    if (!pmgr_initialized) {
        printf("pmgr: pmgr_set_mode_recursive() called before successful pmgr_init()\n");
        return -1;
    }

    if (id == 0 || die >= pmgr_dies || depth >= PMGR_MAX_PARENT_DEPTH)
        return -1;

    const struct pmgr_device *device;

    if (pmgr_find_device(id, &device))
        return -1;

    if (target_mode == 0 && !(device->flags & PMGR_FLAG_VIRTUAL)) {
        if (pmgr_set_mode_traced(die, id, device, target_mode, trace))
            return -1;
    }

    if (recurse)
        for (int i = 0; i < 2; i++) {
            u16 parents[2];
            pmgr_adt_get_parents(device, parents);
            if (parents[i]) {
                int ret = pmgr_set_mode_recursive_inner(die, parents[i], target_mode, true, trace,
                                                        depth + 1);
                if (ret < 0)
                    return ret;
            }
        }

    if (target_mode != 0 && !(device->flags & PMGR_FLAG_VIRTUAL)) {
        if (pmgr_set_mode_traced(die, id, device, target_mode, trace))
            return -1;
    }

    return 0;
}

static int pmgr_device_is_off_recursive(u8 die, u16 id, unsigned int depth)
{
    const struct pmgr_device *device;

    if (!pmgr_initialized || !id || depth > 16 || pmgr_find_device(id, &device))
        return -1;
    if (!(device->flags & PMGR_FLAG_VIRTUAL)) {
        uintptr_t addr = pmgr_device_get_addr(die, device);
        if (!addr)
            return -1;
        if (FIELD_GET(PMGR_PS_ACTUAL, read32(addr)) != PMGR_PS_PWRGATE)
            return 0;
    }
    u16 parents[2];
    pmgr_adt_get_parents(device, parents);
    for (int i = 0; i < 2; i++) {
        if (!parents[i])
            continue;
        int ret = pmgr_device_is_off_recursive(die, parents[i], depth + 1);
        if (ret != 1)
            return ret;
    }
    return 1;
}

static int pmgr_set_mode_recursive(u8 die, u16 id, u8 target_mode, bool recurse, bool trace)
{
    return pmgr_set_mode_recursive_inner(die, id, target_mode, recurse, trace, 0);
}

int pmgr_power_enable(u32 id)
{
    u16 device = FIELD_GET(PMGR_DEVICE_ID, id);
    u8 die = FIELD_GET(PMGR_DIE_ID, id);
    return pmgr_set_mode_recursive(die, device, PMGR_PS_ACTIVE, true, false);
}

int pmgr_power_disable(u32 id)
{
    u16 device = FIELD_GET(PMGR_DEVICE_ID, id);
    u8 die = FIELD_GET(PMGR_DIE_ID, id);
    return pmgr_set_mode_recursive(die, device, PMGR_PS_PWRGATE, false, false);
}

static int pmgr_adt_find_devices(const char *path, const u32 **devices, u32 *n_devices)
{
    int node_offset = adt_path_offset(adt, path);
    if (node_offset < 0) {
        printf("pmgr: Error getting node %s\n", path);
        return -1;
    }

    *devices = adt_getprop(adt, node_offset, "clock-gates", n_devices);
    if (*devices == NULL || *n_devices == 0 || (*n_devices & 3)) {
        printf("pmgr: Error getting %s clock-gates.\n", path);
        return -1;
    }

    *n_devices /= 4;

    return 0;
}

/*
 * PS register addresses (per die) of a node's clock-gates and all their ancestors, with their ADT
 * flags if asked, for a caller that must keep a device powered (the virtualized SPTM keeps its
 * debug link up under macOS).
 */
int pmgr_adt_collect_psregs(const char *path, u64 *out, u8 *flags, int max)
{
    const u32 *devices;
    u32 n_devices;
    u32 stack[64]; /* die and device id, as in the ADT */
    int sp = 0, cnt = 0;

    if (!pmgr_devices || pmgr_adt_find_devices(path, &devices, &n_devices) < 0)
        return -1;
    for (u32 i = 0; i < n_devices && sp < (int)ARRAY_SIZE(stack); i++)
        stack[sp++] = devices[i] & (PMGR_DIE_ID | PMGR_DEVICE_ID);
    while (sp) {
        const struct pmgr_device *device;
        u8 die = FIELD_GET(PMGR_DIE_ID, stack[--sp]);
        u16 id = FIELD_GET(PMGR_DEVICE_ID, stack[sp]), parents[2];
        if (!id || pmgr_find_device(id, &device))
            continue;
        /* A virtual device has no PS word: its address computes to the group base, which is the
         * first real domain's (ECPU_0). Follow its parents, but don't list it. */
        if (!(device->flags & PMGR_FLAG_VIRTUAL)) {
            u64 addr = pmgr_device_get_addr(die, device);
            bool dup = !addr;
            for (int i = 0; i < cnt; i++)
                dup |= out[i] == addr;
            if (dup)
                continue;
            if (cnt < max) {
                if (flags)
                    flags[cnt] = device->flags;
                out[cnt++] = addr;
            }
        }
        pmgr_adt_get_parents(device, parents);
        for (int i = 0; i < 2 && sp < (int)ARRAY_SIZE(stack); i++)
            if (parents[i])
                stack[sp++] = FIELD_PREP(PMGR_DIE_ID, die) | parents[i];
    }
    return cnt;
}

static int pmgr_save_parents(u8 die, u16 id, struct pmgr_saved_modes *saved, size_t depth)
{
    const struct pmgr_device *device;
    if (depth >= PMGR_MAX_PARENT_DEPTH || pmgr_find_device(id, &device))
        return -1;
    u16 parents[2];
    pmgr_adt_get_parents(device, parents);
    for (size_t i = 0; i < ARRAY_SIZE(parents); i++)
        if (parents[i] && pmgr_save_parents(die, parents[i], saved, depth + 1))
            return -1;
    if (device->flags & PMGR_FLAG_VIRTUAL)
        return 0;
    uintptr_t addr = pmgr_device_get_addr(die, device);
    if (!addr)
        return -1;
    for (size_t i = 0; i < saved->count; i++)
        if (saved->modes[i].addr == addr)
            return 0;
    if (saved->count == ARRAY_SIZE(saved->modes))
        return -1;
    u32 reg = read32(addr);
    saved->modes[saved->count++] = (struct pmgr_saved_mode){
        .addr = addr,
        .target = FIELD_GET(PMGR_PS_TARGET, reg),
    };
    return 0;
}

void pmgr_restore_modes(struct pmgr_saved_modes *saved)
{
    while (saved->count) {
        struct pmgr_saved_mode *entry = &saved->modes[--saved->count];
        u32 reg = read32(entry->addr);
        // The saved target is the firmware's requested steady state. Its actual
        // mode may still have been moving when the snapshot was taken.
        if ((FIELD_GET(PMGR_PS_ACTUAL, reg) != entry->target ||
             FIELD_GET(PMGR_PS_TARGET, reg) != entry->target) &&
            pmgr_set_mode(entry->addr, entry->target))
            printf("pmgr: failed to restore 0x%lx to its saved mode\n", entry->addr);
    }
}

int pmgr_adt_power_enable_traced_saved(const char *path, struct pmgr_saved_modes *saved)
{
    const u32 *devices;
    u32 n_devices;
    if (pmgr_adt_find_devices(path, &devices, &n_devices))
        return -1;
    saved->count = 0;
    for (u32 i = 0; i < n_devices; i++) {
        u16 id = FIELD_GET(PMGR_DEVICE_ID, devices[i]);
        u8 die = FIELD_GET(PMGR_DIE_ID, devices[i]);
        if (pmgr_save_parents(die, id, saved, 0))
            return -1;
    }
    if (!pmgr_adt_power_enable_traced(path))
        return 0;
    pmgr_restore_modes(saved);
    return -1;
}

static int pmgr_adt_devices_set_mode(const char *path, u8 target_mode, int recurse, bool trace)
{
    const u32 *devices;
    u32 n_devices;
    int ret = 0;

    if (pmgr_adt_find_devices(path, &devices, &n_devices) < 0)
        return -1;

    for (u32 i = 0; i < n_devices; ++i) {
        u16 device = FIELD_GET(PMGR_DEVICE_ID, devices[i]);
        u8 die = FIELD_GET(PMGR_DIE_ID, devices[i]);
        if (pmgr_set_mode_recursive(die, device, target_mode, recurse, trace))
            ret = -1;
    }

    return ret;
}

static int pmgr_adt_device_set_mode(const char *path, u32 index, u8 target_mode, int recurse)
{
    const u32 *devices;
    u32 n_devices;
    int ret = 0;

    if (pmgr_adt_find_devices(path, &devices, &n_devices) < 0)
        return -1;

    if (index >= n_devices)
        return -1;

    u16 device = FIELD_GET(PMGR_DEVICE_ID, devices[index]);
    u8 die = FIELD_GET(PMGR_DIE_ID, devices[index]);
    if (pmgr_set_mode_recursive(die, device, target_mode, recurse, false))
        ret = -1;

    return ret;
}

int pmgr_adt_power_enable(const char *path)
{
    int ret = pmgr_adt_devices_set_mode(path, PMGR_PS_ACTIVE, true, false);
    return ret;
}

int pmgr_adt_power_disable(const char *path)
{
    return pmgr_adt_devices_set_mode(path, PMGR_PS_PWRGATE, false, false);
}

int pmgr_adt_power_off_reverse(const char *path)
{
    const u32 *devices;
    u32 n_devices;
    int ret = 0;

    if (pmgr_adt_find_devices(path, &devices, &n_devices) < 0)
        return -1;
    for (int i = (int)n_devices - 1; i >= 0; --i) {
        const struct pmgr_device *device;
        u16 id = FIELD_GET(PMGR_DEVICE_ID, devices[i]);
        u8 die = FIELD_GET(PMGR_DIE_ID, devices[i]);

        if (pmgr_find_device(id, &device) || pmgr_protected_device(device)) {
            ret = -1;
            continue;
        }
        uintptr_t addr = pmgr_device_get_addr(die, device);
        if (!addr || pmgr_set_mode(addr, PMGR_PS_PWRGATE)) {
            ret = -1;
            continue;
        }
    }
    return ret;
}

int pmgr_adt_power_enable_traced(const char *path)
{
    return pmgr_adt_devices_set_mode(path, PMGR_PS_ACTIVE, true, true);
}

int pmgr_adt_power_disable_recursive(const char *path)
{
    return pmgr_adt_devices_set_mode(path, PMGR_PS_PWRGATE, true, false);
}

static bool pmgr_depends_on(u16 id, u16 root, size_t depth)
{
    const struct pmgr_device *device;
    u16 parents[2];

    if (id == root)
        return true;
    if (depth >= PMGR_MAX_PARENT_DEPTH || pmgr_find_device(id, &device))
        return false;
    pmgr_adt_get_parents(device, parents);
    return (parents[0] && pmgr_depends_on(parents[0], root, depth + 1)) ||
           (parents[1] && pmgr_depends_on(parents[1], root, depth + 1));
}

/*
 * Power off the gates of the ADT node at path that are the device named name or depend on it,
 * children first. A virtual gate stands for its parent. The node's other gates stay on.
 */
int pmgr_adt_power_disable_under(const char *path, const char *name)
{
    const struct pmgr_device *device;
    const u32 *devices;
    u32 n_devices;
    u16 root = 0, ids[16], parents[2];
    u8 dies[16];
    size_t count = 0;
    bool has_root = false;

    for (size_t i = 0; i < pmgr_devices_len; i++)
        if (!(pmgr_devices[i].flags & PMGR_FLAG_VIRTUAL) &&
            !strncmp(pmgr_devices[i].name, name, sizeof(pmgr_devices[i].name)))
            root = pmgr_adt_get_id(&pmgr_devices[i]);
    if (!root || pmgr_adt_find_devices(path, &devices, &n_devices) < 0)
        return -1;

    for (u32 i = 0; i < n_devices; i++) {
        u16 id = FIELD_GET(PMGR_DEVICE_ID, devices[i]);
        while (id && !pmgr_find_device(id, &device) && (device->flags & PMGR_FLAG_VIRTUAL)) {
            pmgr_adt_get_parents(device, parents);
            id = parents[0];
        }
        bool seen = false;
        for (size_t j = 0; j < count; j++)
            seen |= ids[j] == id;
        if (!id || seen || !pmgr_depends_on(id, root, 0))
            continue;
        if (count == ARRAY_SIZE(ids))
            return -1;
        has_root |= id == root;
        dies[count] = FIELD_GET(PMGR_DIE_ID, devices[i]);
        ids[count++] = id;
    }
    if (!has_root) {
        printf("pmgr: %s has no %s gate\n", path, name);
        return -1;
    }

    while (count) {
        size_t i = 0;
        /* A gate no other remaining one depends on. The topology is validated acyclic. */
        for (size_t j = 0; j < count; j++)
            if (j != i && pmgr_depends_on(ids[j], ids[i], 0))
                i = j, j = (size_t)-1;
        if (pmgr_find_device(ids[i], &device) ||
            pmgr_set_mode(pmgr_device_get_addr(dies[i], device), PMGR_PS_PWRGATE))
            return -1;
        ids[i] = ids[--count];
        dies[i] = dies[count];
    }
    return 0;
}

/* macOS's steps both ways (T6050 run 28): auto off with the domain on, then off, or auto on. */
int pmgr_power_steps(int die, const char *name, bool on)
{
    uintptr_t a = 0;
    u32 v;

    for (size_t i = 0; i < pmgr_devices_len && !a; i++)
        if (!(pmgr_devices[i].flags & PMGR_FLAG_VIRTUAL) &&
            !strncmp(pmgr_devices[i].name, name, sizeof(pmgr_devices[i].name)))
            a = pmgr_device_get_addr(die, &pmgr_devices[i]);
    if (!a)
        return -1;
    v = read32(a) & ~(PMGR_AUTO_ENABLE | PMGR_WAS_CLKGATED | PMGR_WAS_PWRGATED | PMGR_PS_TARGET);
    write32(a, v | PMGR_PS_ACTIVE);
    if (poll32(a, PMGR_PS_ACTUAL, FIELD_PREP(PMGR_PS_ACTUAL, PMGR_PS_ACTIVE), PMGR_POLL_TIMEOUT) <
        0)
        return -1;
    write32(a, on ? v | PMGR_AUTO_ENABLE | PMGR_PS_ACTIVE : v | PMGR_PS_PWRGATE);
    return on ? 0 : poll32(a, PMGR_PS_ACTUAL, 0, PMGR_POLL_TIMEOUT);
}

int pmgr_adt_power_is_off(const char *path)
{
    const u32 *devices;
    u32 n_devices;

    if (pmgr_adt_find_devices(path, &devices, &n_devices) < 0)
        return -1;
    for (u32 i = 0; i < n_devices; i++) {
        u16 device = FIELD_GET(PMGR_DEVICE_ID, devices[i]);
        u8 die = FIELD_GET(PMGR_DIE_ID, devices[i]);
        int ret = pmgr_device_is_off_recursive(die, device, 0);
        if (ret != 1)
            return ret;
    }
    return 1;
}

int pmgr_adt_power_enable_index(const char *path, u32 index)
{
    int ret = pmgr_adt_device_set_mode(path, index, PMGR_PS_ACTIVE, true);
    return ret;
}

int pmgr_adt_power_disable_index(const char *path, u32 index)
{
    return pmgr_adt_device_set_mode(path, index, PMGR_PS_PWRGATE, false);
}

int pmgr_adt_is_powered(const char *path)
{
    if (!pmgr_initialized) {
        printf("pmgr: pmgr_adt_is_powered() called before successful pmgr_init()\n");
        return -1;
    }

    int node = adt_path_offset(adt, path);
    if (node < 0)
        return -1;

    u32 len;
    const u32 *devices = adt_getprop(adt, node, "clock-gates", &len);
    if (!devices || !len)
        return -1;
    if (len % sizeof(*devices))
        return -1;

    u32 stack[64];
    u32 seen[64];
    u32 sp = 0, n_seen = 0, checked = 0;

    for (u32 i = 0; i < len / sizeof(*devices); i++) {
        if (sp >= ARRAY_SIZE(stack))
            return -1;
        stack[sp++] = devices[i] & (PMGR_DIE_ID | PMGR_DEVICE_ID);
    }

    while (sp) {
        u32 entry = stack[--sp];
        u16 id = FIELD_GET(PMGR_DEVICE_ID, entry);
        u8 die = FIELD_GET(PMGR_DIE_ID, entry);
        const struct pmgr_device *device;

        if (!id)
            return -1;

        bool dup = false;
        for (u32 j = 0; j < n_seen; j++) {
            if (seen[j] == entry) {
                dup = true;
                break;
            }
        }
        if (dup)
            continue;
        if (n_seen >= ARRAY_SIZE(seen))
            return -1;
        seen[n_seen++] = entry;

        if (pmgr_find_device(id, &device))
            return -1;

        /*
         * Virtual entries have no PS register of their own: walk their parents so
         * nodes whose clock-gates list only a -V alias (such as T8140 /arm-io/ans
         * APCIE_SYS_ST-V) still check their real hardware parent(s). On PMGR2/ps-groups
         * tables, real hardware domains also set PMGR_FLAG_VIRTUAL while carrying a
         * non-zero group/offset; only group 0 && offset 0 entries are virtual there.
         */
        bool is_virtual = (device->flags & PMGR_FLAG_VIRTUAL) &&
                          !(pmgr_use_group_and_offset &&
                            (device->group_and_offset.group || device->group_and_offset.offset));
        if (is_virtual) {
            u16 parents[2];
            pmgr_adt_get_parents(device, parents);
            for (int p = 0; p < 2; p++) {
                if (!parents[p])
                    continue;
                if (sp >= ARRAY_SIZE(stack))
                    return -1;
                stack[sp++] = FIELD_PREP(PMGR_DIE_ID, die) | parents[p];
            }
            continue;
        }

        uintptr_t addr = pmgr_device_get_addr(die, device);
        if (!addr)
            return -1;

        if (FIELD_GET(PMGR_PS_ACTUAL, read32(addr)) != PMGR_PS_ACTIVE)
            return 0;
        checked++;
    }

    return checked ? 1 : -1;
}

static void pmgr_gate_fill(u8 die, u16 id, struct pmgr_gate *gate)
{
    const struct pmgr_device *device;

    gate->id = id;
    gate->die = die;
    gate->found = id && !pmgr_find_device(id, &device);
    gate->virt = false;
    gate->name = NULL;
    gate->psreg = 0;
    gate->parent[0] = gate->parent[1] = 0;
    if (!gate->found)
        return;
    gate->name = device->name;
    gate->virt = device->flags & PMGR_FLAG_VIRTUAL;
    pmgr_adt_get_parents(device, gate->parent);
    if (!gate->virt)
        gate->psreg = pmgr_device_get_addr(die, device);
}

/*
 * Read only, ADT only: entry `index` of the clock-gates or power-gates list `prop` of the ADT node
 * at `path`, resolved through the ADT's PMGR table. Returns -1 past the last entry, without that
 * list, or before pmgr_init(); 0 otherwise, also for an entry that is not a PMGR device.
 */
int pmgr_adt_gate(const char *path, const char *prop, u32 index, struct pmgr_gate *gate)
{
    u32 len = 0, entry;

    if (!pmgr_initialized)
        return -1;
    int node = adt_path_offset(adt, path);
    if (node < 0)
        return -1;
    const u32 *entries = adt_getprop(adt, node, prop, &len);
    if (!entries || index >= len / 4)
        return -1;
    memcpy(&entry, &entries[index], sizeof(entry));
    gate->entry = entry;
    pmgr_gate_fill(FIELD_GET(PMGR_DIE_ID, entry), FIELD_GET(PMGR_DEVICE_ID, entry), gate);
    return 0;
}

/* Read only, ADT only: PMGR device `id` on `die`, such as a parent of another one */
int pmgr_device_gate(u8 die, u16 id, struct pmgr_gate *gate)
{
    if (!pmgr_initialized || !id)
        return -1;
    gate->entry = FIELD_PREP(PMGR_DIE_ID, die) | id;
    pmgr_gate_fill(die, id, gate);
    return 0;
}

int pmgr_device_count(void)
{
    return pmgr_initialized ? pmgr_devices_len * pmgr_dies : -1;
}

int pmgr_device_at(u32 index, struct pmgr_gate *gate)
{
    if (!pmgr_initialized || !pmgr_devices_len || index >= pmgr_devices_len * pmgr_dies)
        return -1;
    const struct pmgr_device *device = &pmgr_devices[index % pmgr_devices_len];
    u8 die = index / pmgr_devices_len;
    u16 id = pmgr_adt_get_id(device);
    *gate = (struct pmgr_gate){.entry = FIELD_PREP(PMGR_DIE_ID, die) | id,
                               .id = id,
                               .die = die,
                               .found = true,
                               .virt = !!(device->flags & PMGR_FLAG_VIRTUAL),
                               .name = device->name};
    pmgr_adt_get_parents(device, gate->parent);
    if (!gate->virt)
        gate->psreg = pmgr_device_get_addr(die, device);
    return 0;
}

static int pmgr_reset_device(int die, const struct pmgr_device *dev)
{
    if (pmgr_protected_device(dev))
        return -1;
    if (die < 0 || die >= pmgr_dies) {
        printf("pmgr: invalid die id %d for device %s\n", die, dev->name);
        return -1;
    }

    uintptr_t addr = pmgr_device_get_addr(die, dev);
    if (!addr)
        return -1;

    u32 reg = read32(addr);
    if (FIELD_GET(PMGR_PS_ACTUAL, reg) != PMGR_PS_ACTIVE) {
        printf("pmgr: will not reset disabled device %d.%s\n", die, dev->name);
        return -1;
    }

    printf("pmgr: resetting device %d.%s\n", die, dev->name);

    set32(addr, PMGR_DEV_DISABLE);
    set32(addr, PMGR_RESET);
    udelay(10);
    clear32(addr, PMGR_RESET);
    clear32(addr, PMGR_DEV_DISABLE);

    return 0;
}

int pmgr_adt_reset(const char *path)
{
    const u32 *devices;
    u32 n_devices;
    int ret = 0;

    if (pmgr_adt_find_devices(path, &devices, &n_devices) < 0)
        return -1;

    for (u32 i = 0; i < n_devices; ++i) {
        const struct pmgr_device *device;
        u16 id = FIELD_GET(PMGR_DEVICE_ID, devices[i]);
        u8 die = FIELD_GET(PMGR_DIE_ID, devices[i]);

        if (pmgr_find_device(id, &device)) {
            ret = -1;
            continue;
        }

        if (pmgr_reset_device(die, device))
            ret = -1;
    }

    return ret;
}

/* The real device named `name`: a virtual (no_ps) child may share its parent's name (T6050
 * APCIE_PHY_SW), so prefer a non-virtual match. On PMGR2/ps-groups tables, real hardware domains
 * such as T8152 DPTX_PHY also carry PMGR_FLAG_VIRTUAL while still having a non-zero PS register
 * group/offset; fall back to such an entry when no non-virtual match exists, while keeping true
 * virtual devices (group 0, offset 0) excluded. */
static const struct pmgr_device *pmgr_find_device_by_name(const char *name)
{
    const struct pmgr_device *fallback = NULL;

    for (size_t i = 0; i < pmgr_devices_len; i++) {
        const struct pmgr_device *dev = &pmgr_devices[i];
        if (strncmp(dev->name, name, sizeof(dev->name)))
            continue;
        if (!(dev->flags & PMGR_FLAG_VIRTUAL))
            return dev;
        if (!fallback && pmgr_use_group_and_offset &&
            (dev->group_and_offset.group || dev->group_and_offset.offset))
            fallback = dev;
    }
    return fallback;
}

int pmgr_name_is_powered(int die, const char *name)
{
    if (!pmgr_initialized || !name)
        return -1;

    const struct pmgr_device *dev = pmgr_find_device_by_name(name);
    if (!dev)
        return -1;

    uintptr_t addr = pmgr_device_get_addr(die, dev);
    if (!addr)
        return -1;

    return FIELD_GET(PMGR_PS_ACTUAL, read32(addr)) == PMGR_PS_ACTIVE ? 1 : 0;
}

int pmgr_reset(int die, const char *name)
{
    const struct pmgr_device *dev = pmgr_find_device_by_name(name);

    if (!dev)
        return -1;

    return pmgr_reset_device(die, dev);
}

/*
 * A device's reset, with the device held on for it (an idle one won't take a reset), then its
 * target and auto-enable as they were.
 */
int pmgr_reset_held(int die, const char *name)
{
    const struct pmgr_device *dev = NULL;

    for (unsigned int i = 0; i < pmgr_devices_len; ++i) {
        if (strncmp(pmgr_devices[i].name, name, 0x10) == 0) {
            dev = &pmgr_devices[i];
            break;
        }
    }
    if (!dev || die < 0 || die >= pmgr_dies)
        return -1;
    uintptr_t addr = pmgr_device_get_addr(die, dev);
    if (!addr)
        return -1;

    u32 was = read32(addr);
    int ret = pmgr_set_mode(addr, PMGR_PS_ACTIVE);
    if (!ret)
        ret = pmgr_reset_device(die, dev);
    mask32(addr, PMGR_AUTO_ENABLE | PMGR_PS_TARGET, was & (PMGR_AUTO_ENABLE | PMGR_PS_TARGET));
    printf("pmgr: %d.%.16s 0x%x before, 0x%x after%s\n", die, dev->name, was, read32(addr),
           ret ? ", NOT reset" : "");
    return ret;
}

/*
 * Whether the named device is targeted on with AUTO_ENABLE set: left under hardware control by
 * whoever configured it, which gates it while it idles. The actual state is not looked at, as it
 * follows the device's activity. Read only.
 */
int pmgr_power_is_auto(int die, const char *name)
{
    uintptr_t addr = pmgr_psreg_by_name(die, name);

    if (!addr)
        return -1;
    u32 reg = read32(addr);
    return FIELD_GET(PMGR_PS_TARGET, reg) == PMGR_PS_ACTIVE && (reg & PMGR_AUTO_ENABLE);
}

uintptr_t pmgr_psreg_by_name(int die, const char *name)
{
    if (die < 0 || die >= pmgr_dies)
        return 0;
    const struct pmgr_device *dev = pmgr_find_device_by_name(name);

    return dev ? pmgr_device_get_addr(die, dev) : 0;
}

int pmgr_power_on(int die, const char *name)
{
    uintptr_t addr = pmgr_psreg_by_name(die, name);

    if (!addr)
        return -1;

    return pmgr_set_mode(addr, PMGR_PS_ACTIVE);
}

int pmgr_power_is_on(int die, const char *name)
{
    uintptr_t addr = pmgr_psreg_by_name(die, name);

    if (!addr)
        return -1;
    return FIELD_GET(PMGR_PS_ACTUAL, read32(addr)) == PMGR_PS_ACTIVE;
}

/*
 * Whether the named device's power state is on or will be: actually on, or targeted on with
 * hardware gating it while idle (AUTO_ENABLE). Read only.
 */
int pmgr_power_is_requested(int die, const char *name)
{
    if (die < 0 || die >= pmgr_dies)
        return -1;
    for (size_t i = 0; i < pmgr_devices_len; i++) {
        const struct pmgr_device *dev = &pmgr_devices[i];
        if (strncmp(dev->name, name, sizeof(dev->name)))
            continue;
        uintptr_t addr = pmgr_device_get_addr(die, dev);
        if (!addr)
            return -1;
        u32 reg = read32(addr);
        return FIELD_GET(PMGR_PS_ACTUAL, reg) == PMGR_PS_ACTIVE ||
               (FIELD_GET(PMGR_PS_TARGET, reg) == PMGR_PS_ACTIVE && (reg & PMGR_AUTO_ENABLE));
    }
    return -1;
}

int pmgr_adt_path_offset_trace(const void *adt_ptr, int *path)
{
    int offset = adt_path_offset_trace(adt_ptr, pmgr_name, path);
    if (offset < 0)
        return offset;

    /* M6 and hopefully later SoC moved the used pmgr functionality to "/arm-io/pmgr-child"
     * and have a generic looking "pmgr2,arch" as compatible in "/arm-io/pmgr".
     */
    if (!adt_is_compatible(adt, offset, "pmgr2,arch"))
        return offset;
    pmgr_name = pmgr_name_t8152;

    return adt_path_offset_trace(adt, pmgr_name, path);
}

/*
 * Turn the off parents of an active device on, each one's own off parents first. A stage that
 * powered ANS off through its storage gates (T8142) leaves APCIE_PHY_SW on under an off
 * APCIE_SYS_ST, whose parents ANS and APCIE_ST are off too: APCIE_SYS_ST must not be raised
 * before them.
 */
static int pmgr_enable_parents(u8 die, const struct pmgr_device *device, const char *active,
                               unsigned int depth)
{
    u16 parent[2];

    if (depth >= PMGR_MAX_PARENT_DEPTH)
        return -1;
    pmgr_adt_get_parents(device, parent);
    for (int j = 0; j < 2; j++) {
        const struct pmgr_device *pdevice;

        if (!parent[j])
            continue;
        if (pmgr_find_device(parent[j], &pdevice)) {
            /* As pmgr_validate_parents(): only a direct parent the ADT doesn't list fails. */
            if (depth)
                continue;
            printf("pmgr: Failed to find parent #%d for %s\n", parent[j], device->name);
            return -1;
        }
        if ((pdevice->flags & PMGR_FLAG_VIRTUAL) || pmgr_protected_device(pdevice))
            continue;

        uintptr_t addr = pmgr_device_get_addr(die, pdevice);
        if (!addr)
            return -1;
        u32 reg = read32(addr);
        if (reg & PMGR_AUTO_ENABLE || FIELD_GET(PMGR_PS_TARGET, reg) == PMGR_PS_ACTIVE)
            continue;
        if (pmgr_enable_parents(die, pdevice, active, depth + 1))
            return -1;
        printf("pmgr: Enabling %d.%s, parent of active device %s\n", die, pdevice->name, active);
        if (pmgr_set_mode(addr, PMGR_PS_ACTIVE))
            return -1;
    }
    return 0;
}

int pmgr_init(void)
{
    pmgr_initialized = 0;
    pmgr_name = pmgr_name_t8103;
    pmgr_ps_regs = NULL;
    pmgr_ps_regs_len = 0;
    pmgr_devices = NULL;
    pmgr_devices_len = 0;
    pmgr_u8id = false;
    pmgr_use_group_and_offset = false;

    int node = adt_path_offset(adt, "/arm-io");
    if (node < 0) {
        printf("pmgr: Error getting /arm-io node\n");
        return -1;
    }
    if (ADT_GETPROP(adt, node, "die-count", &pmgr_dies) < 0)
        pmgr_dies = 1;
    if (pmgr_dies < 1 || pmgr_dies > 16)
        return -1;

    pmgr_offset = pmgr_adt_path_offset_trace(adt, pmgr_path);
    if (pmgr_offset < 0) {
        printf("pmgr: Error getting %s node\n", pmgr_name);
        return -1;
    }
    pmgr_ps_regs = adt_getprop(adt, pmgr_offset, "ps-regs", &pmgr_ps_regs_len);
    if (pmgr_ps_regs == NULL || pmgr_ps_regs_len == 0) {
        pmgr_use_group_and_offset = true;
        pmgr_ps_regs = adt_getprop(adt, pmgr_offset, "ps-groups", &pmgr_ps_regs_len);
        if (pmgr_ps_regs == NULL || pmgr_ps_regs_len == 0) {
            printf("pmgr: Error getting %s ps-regs\n.", pmgr_name);
            return -1;
        }
    }
    if (pmgr_ps_regs_len % 12)
        return -1;

    pmgr_devices = adt_getprop(adt, pmgr_offset, "devices", &pmgr_devices_len);
    if (pmgr_devices == NULL || pmgr_devices_len == 0) {
        printf("pmgr: Error getting %s devices.\n", pmgr_name);
        return -1;
    }

    if (pmgr_devices_len % sizeof(*pmgr_devices))
        return -1;

    pmgr_devices_len /= sizeof(*pmgr_devices);

    // detect whether u8 or u16 PMGR IDs are used by comparing the IDs of the
    // first 2 devices
    if (pmgr_devices_len >= 2)
        pmgr_u8id = pmgr_devices[0].id1 != pmgr_devices[1].id1;

    if (pmgr_validate_topology()) {
        printf("pmgr: Invalid ADT power-state topology\n");
        return -1;
    }

    printf("pmgr: Cleaning up device states...\n");

    for (u8 die = 0; die < pmgr_dies; ++die) {
        for (size_t i = 0; i < pmgr_devices_len; ++i) {
            const struct pmgr_device *device = &pmgr_devices[i];

            if ((device->flags & PMGR_FLAG_VIRTUAL))
                continue;

            if (pmgr_protected_device(device))
                continue;

            uintptr_t addr = pmgr_device_get_addr(die, device);
            if (!addr)
                return -1;

            u32 reg = read32(addr);
            if ((reg & PMGR_AUTO_ENABLE || FIELD_GET(PMGR_PS_TARGET, reg) == PMGR_PS_ACTIVE) &&
                pmgr_enable_parents(die, device, device->name, 0))
                return -1;
        }
    }

    pmgr_initialized = 1;
    printf("pmgr: initialized, %d devices on %u dies found.\n", pmgr_devices_len, pmgr_dies);

    return 0;
}

u32 pmgr_get_feature(const char *name)
{
    u32 val = 0;

    int node = adt_path_offset(adt, "/arm-io/pmgr");
    if (node < 0)
        return 0;

    if (ADT_GETPROP(adt, node, name, &val) < 0)
        return 0;

    return val;
}

int pmgr_set_voltage_ctl(uint32_t offset)
{
    u64 pmgr_reg;

    if (!pmgr_initialized) {
        printf("pmgr: pmgr_set_voltage_ctl() called before successful pmgr_init()\n");
        return -1;
    }

    if (adt_get_reg(adt, pmgr_path, "reg", 0, &pmgr_reg, NULL) < 0) {
        printf("Error getting /arm-io/pmgr regs\n");
        return -1;
    }

    write32(pmgr_reg + offset, 1);

    return 0;
}
