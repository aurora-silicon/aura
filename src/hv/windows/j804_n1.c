/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) Apple N1 Wi-Fi/Bluetooth (AppleCentauriBus,
 * ACPI\AURA8040) pre-guest bring-up, Stage-2 pass-through, guarded census,
 * SMC-free relink, and Gen3 DART TLBI HVC.
 *
 * Pre-guest bring-up runs while EL2 still owns SMC (j873_n1_power() pulses
 * pKW8('pcIO', 0x800000, 0x130000) and immediately shuts down SMC).
 * After guest entry, Windows AppleSmcGpio.sys owns SMC, so N1RLNK on J804
 * MUST NEVER touch SMC.
 */

#include "j804_n1.h"
#include "adt.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_audio_j804.h"
#include "hv_t8152.h"
#include "bringup_t8152.h"
#include "smc.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "tunables.h"
#include "utils.h"
#include "windows_n1.h"

#define J804_BOARD_ID 0x22

#define J804_APCIE      "/arm-io/apcie"
#define J804_APCIE_PORT "/arm-io/apcie/pci-bridge0"
#define J804_DART_PATH  "/arm-io/dart-apcie0"

#define J804_N1_ECAM 0x1cb0000000ULL
#define J804_N1_DART 0x388000000ULL
#define J804_N1_PORT 0x388028000ULL
#define J804_N1_PHY  0x38f010000ULL
#define J804_N1_GPIO 0x31a000000ULL
#define J804_N1_PAD  0x31a00000cULL
#define J804_N1_BAR  0xb80000000ULL
#define J804_N1_CTRL (J804_N1_ECAM + 0x100000ULL)

#define J804_N1_ECAM_SIZE    0x200000ULL
#define J804_N1_DART_SIZE    0x20000ULL
#define J804_N1_PORT_SIZE    0x4000ULL
#define J804_N1_PHY_DESC_LEN 0x1000ULL
#define J804_N1_PHY_MAP_SIZE 0x4000ULL /* 16 KiB Stage-2 leaf */
#define J804_N1_GPIO_SIZE    0x4000ULL
#define J804_N1_PAD_OFFSET   0x00cULL
#define J804_N1_BAR_SIZE     0x600000ULL

#define J804_PORT_LTSSMCTL 0x80
#define J804_PORT_PIPE_STS 0xa8
#define J804_PORT_LINKSTS  0x208
#define J804_PORT_APPCLK   0x800
#define J804_PORT_STATUS   0x804
#define J804_PORT_PERST    0x82c
#define J804_DBI_RO_WR     0x8bc

#define J804_DART_GEN3_PARAMS3 0x2a2a0300U
#define J804_GPIO_FOURCC       0x4750494fU /* "OIPG" */
#define J804_PERST_PIN         3U

static const u64 j804_n1_resources[6][2] = {
    {J804_N1_ECAM, J804_N1_ECAM_SIZE},   {J804_N1_DART, J804_N1_DART_SIZE},
    {J804_N1_PORT, J804_N1_PORT_SIZE},   {J804_N1_PHY, J804_N1_PHY_DESC_LEN},
    {J804_N1_PAD, 4ULL},                 {J804_N1_BAR, J804_N1_BAR_SIZE},
};

static bool j804_n1_prepared;
static bool j804_n1_attempted;
static unsigned j804_n1_relinks;
static DECLARE_SPINLOCK(j804_n1_tlbi_lock);

static u32 j804_le32(const void *data)
{
    const u8 *p = data;
    return (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}

static u64 j804_le64(const void *data)
{
    const u8 *p = data;
    return j804_le32(p) | (u64)j804_le32(p + 4) << 32;
}

static void j804_put_le(u8 *p, u64 value, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; i++, value >>= 8)
        p[i] = value;
}

static int j804_prop_u32(int node, const char *name, u32 *words, unsigned count)
{
    u32 length;
    const u8 *p = adt_getprop(adt, node, name, &length);
    if (!p || length != count * 4)
        return -1;
    for (unsigned i = 0; i < count; i++)
        words[i] = j804_le32(p + i * 4);
    return 0;
}

static int j804_reg_min(const char *path, int index, u64 base, u64 min_size)
{
    int offsets[8];
    u64 address, size;
    if (adt_path_offset_trace(adt, path, offsets) < 0 ||
        adt_get_reg(adt, offsets, "reg", index, &address, &size) < 0)
        return -1;
    return (address == base && size >= min_size) ? 0 : -1;
}

static int j804_read(u64 address, unsigned width, u32 *value)
{
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    *value = width == 2 ? read16(address) : read32(address);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    return before == exc_count ? 0 : -1;
}

static int j804_write(u64 address, unsigned width, u32 value)
{
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_SKIP | GUARD_SILENT;
    if (width == 2)
        write16(address, value);
    else
        write32(address, value);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    return before == exc_count ? 0 : -1;
}

static int j804_checked(u64 address, unsigned width, u32 value, u32 mask)
{
    u32 back;
    return j804_write(address, width, value) || j804_read(address, width, &back) ||
                   ((back ^ value) & mask)
               ? -1
               : 0;
}

static int j804_poll(u64 address, u32 mask, u32 target, unsigned timeout)
{
    for (unsigned elapsed = 0; elapsed < timeout; elapsed += 100) {
        u32 value;
        if (j804_read(address, 4, &value))
            return -1;
        if ((value & mask) == target)
            return 0;
        udelay(100);
    }
    return -1;
}

static int j804_n1_tlbi_sid(unsigned sid)
{
    int ret;
    spin_lock(&j804_n1_tlbi_lock);
    ret = dart_gen3_tlbi_adt(J804_DART_PATH, 0, (int)sid);
    spin_unlock(&j804_n1_tlbi_lock);
    return ret;
}

/*
 * Stage-2 hook for shared gpio0 page (0x31a000000, 16 KiB):
 * forward ONLY aligned 32-bit reads/writes at exact offset 0x00c (PERST# pin 3)
 * to physical 0x31a00000c.  Every other offset/width is RAZ/WI so no other
 * gpio0 pin can be read or modified by the guest.
 */
static bool j804_n1_gpio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_N1_GPIO;

    if (off == J804_N1_PAD_OFFSET && width == 2) {
        if (write)
            write32(J804_N1_PAD, (u32)val[0]);
        else
            val[0] = read32(J804_N1_PAD);
        return true;
    }

    if (hv_audio_j804_gpio_hook(ctx, addr, val, write, width))
        return true;

    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

bool hv_j804_n1_prepared(void)
{
    return j804_n1_prepared;
}

static int j804_n1_identity(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID)
        return -1;
    int chosen = adt_path_offset(adt, "/chosen");
    int apcie = adt_path_offset(adt, J804_APCIE);
    int bridge = adt_path_offset(adt, J804_APCIE_PORT);
    int dart = adt_path_offset(adt, J804_DART_PATH);
    int gpio = adt_path_offset(adt, "/arm-io/gpio0");
    u32 val;
    if (chosen < 0 || apcie < 0 || bridge < 0 || dart < 0 || gpio < 0)
        return -1;
    if (j804_prop_u32(chosen, "chip-id", &val, 1) || val != T8152 ||
        j804_prop_u32(chosen, "board-id", &val, 1) || val != J804_BOARD_ID ||
        !adt_is_compatible(adt, dart, "dart,gen3"))
        return -1;
    if (j804_reg_min(J804_APCIE, 0, J804_N1_ECAM, J804_N1_ECAM_SIZE) ||
        j804_reg_min(J804_APCIE, 10, J804_N1_PORT, J804_N1_PORT_SIZE) ||
        j804_reg_min(J804_APCIE, 12, J804_N1_PHY, J804_N1_PHY_DESC_LEN) ||
        j804_reg_min(J804_DART_PATH, 0, J804_N1_DART, J804_N1_DART_SIZE) ||
        j804_reg_min("/arm-io/gpio0", 0, J804_N1_GPIO, 0x10)) {
        printf("Windows N1 (J804): ADT reg mismatch\n");
        return -1;
    }

    u32 fn[4], phandle;
    if (j804_prop_u32(gpio, "AAPL,phandle", &phandle, 1) ||
        j804_prop_u32(bridge, "function-perst", fn, 4) || fn[0] != phandle ||
        fn[1] != J804_GPIO_FOURCC || fn[2] != J804_PERST_PIN) {
        printf("Windows N1 (J804): function-perst mismatch\n");
        return -1;
    }

    u32 len;
    const u8 *ranges = adt_getprop(adt, apcie, "ranges", &len);
    if (!ranges || len % 28)
        return -1;
    unsigned found = 0;
    for (u32 off = 0; off < len; off += 28) {
        if (j804_le32(ranges + off) == 0x02000000 &&
            j804_le64(ranges + off + 4) == 0x80000000ULL &&
            j804_le64(ranges + off + 12) == J804_N1_BAR &&
            j804_le64(ranges + off + 20) >= J804_N1_BAR_SIZE)
            found++;
    }
    return found == 1 ? 0 : -1;
}

static int j804_n1_apply_optional_tunables(int bridge, const char *prop, u64 base)
{
    u32 len = 0;
    if (!adt_getprop(adt, bridge, prop, &len) || !len)
        return 0;
    if (tunables_apply_local_addr(J804_APCIE_PORT, prop, base) < 0) {
        printf("Windows N1 (J804): applying %s failed\n", prop);
        return -1;
    }
    return 0;
}

static int j804_n1_validate_tunables(void)
{
    int bridge = adt_path_offset(adt, J804_APCIE_PORT);
    if (bridge < 0)
        return -1;
    if (tunables_validate_local(J804_APCIE_PORT, "apcie-config-tunables", 0x8000) ||
        tunables_validate_local(J804_APCIE_PORT, "pcie-rc-tunables", 0x1000))
        return -1;

    static const char *const shadows[] = {
        "pcie-rc-gen3-shadow-tunables",
        "pcie-rc-gen4-shadow-tunables",
        "pcie-rc-gen5-shadow-tunables",
    };
    for (unsigned i = 0; i < ARRAY_SIZE(shadows); i++) {
        u32 len = 0;
        if (adt_getprop(adt, bridge, shadows[i], &len) && len &&
            tunables_validate_local(J804_APCIE_PORT, shadows[i], 0x1000))
            return -1;
    }
    return 0;
}

static int j804_n1_gpio_hold(void)
{
    u32 pad;
    return j804_read(J804_N1_PAD, 4, &pad) || (pad & BIT(21)) ||
                   j804_checked(J804_N1_PAD, 4, (pad & ~15U) | 2U, 15U)
               ? -1
               : 0;
}

static int j804_n1_port_train(bool *port_ready)
{
    int bridge = adt_path_offset(adt, J804_APCIE_PORT);
    if (bridge < 0)
        return -1;

    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;

    /* J804 T8152 port reset: PORT+0x130 = 0x208 (vs J813 0x3020000). */
    static const u32 port_reset[][2] = {
        {0x88, 0x110},       {0x148, 0xffffffff}, {0x210, 0xffffffff}, {0x84, 0},
        {0x104, 0xfffffff0}, {0x124, 0x100},      {0x16c, 0},          {0x13c, 0},
        {0x800, 0x100100},   {0x808, 0x1001ff},   {0x82c, 0x10000},    {0x130, 0x208},
        {0x140, 0x10},       {0x144, 0x253770},   {0x834, 0},          {0x83c, 0},
    };
    int ret = -1;
    for (size_t i = 0; i < ARRAY_SIZE(port_reset); i++)
        write32(J804_N1_PORT + port_reset[i][0], port_reset[i][1]);
    if (tunables_apply_local_addr(J804_APCIE_PORT, "apcie-config-tunables", J804_N1_PORT) < 0)
        goto out;
    set32(J804_N1_PORT + J804_PORT_APPCLK, BIT(0));

    /* Refclk buffer on PHY lane 0 */
    set32(J804_N1_PHY, BIT(0));
    if (poll32(J804_N1_PHY, BIT(2), BIT(2), 100000))
        goto out;
    set32(J804_N1_PHY, BIT(1));
    if (poll32(J804_N1_PHY, BIT(3), BIT(3), 100000))
        goto out;
    clear32(J804_N1_PHY, BIT(4));
    udelay(1000);
    set32(J804_N1_PHY, BIT(9));
    set32(J804_N1_PHY, BIT(10));
    udelay(1000); /* t-refclk-to-perst */

    /* Release PERST# (gpio0 pin 3 low nibble = 3) */
    set32(J804_N1_PORT + J804_PORT_PERST, BIT(0));
    mask32(J804_N1_PAD, 0xf, 0x3);
    if (poll32(J804_N1_PORT + J804_PORT_PIPE_STS, BIT(0), BIT(0), 100000) ||
        poll32(J804_N1_PORT + J804_PORT_STATUS, BIT(0), BIT(0), 250000) ||
        poll32(J804_N1_PORT + J804_PORT_LINKSTS, BIT(2), 0, 500000))
        goto out;

    /* Root port DBI + gen3/4/5 shadow tunables under DBI_RO_WR */
    set32(J804_N1_ECAM + J804_DBI_RO_WR, BIT(0));
    if (tunables_apply_local_addr(J804_APCIE_PORT, "pcie-rc-tunables", J804_N1_ECAM) < 0 ||
        j804_n1_apply_optional_tunables(bridge, "pcie-rc-gen3-shadow-tunables", J804_N1_ECAM) < 0 ||
        j804_n1_apply_optional_tunables(bridge, "pcie-rc-gen4-shadow-tunables", J804_N1_ECAM) < 0 ||
        j804_n1_apply_optional_tunables(bridge, "pcie-rc-gen5-shadow-tunables", J804_N1_ECAM) < 0) {
        clear32(J804_N1_ECAM + J804_DBI_RO_WR, BIT(0));
        goto out;
    }
    clear32(J804_N1_ECAM + J804_DBI_RO_WR, BIT(0));

    sysop("dsb sy");
    sysop("isb");
    if (exc_count != before)
        goto out;
    if (port_ready)
        *port_ready = true;

    /* Start LTSSM and wait for link up */
    write32(J804_N1_PORT + J804_PORT_LTSSMCTL, 1);
    if (poll32(J804_N1_PORT + J804_PORT_LINKSTS, BIT(0), BIT(0), 1000000))
        goto out;

    write32(J804_N1_ECAM + 0x18, 0x00010100);
    mdelay(100);
    u32 linksts = read32(J804_N1_PORT + J804_PORT_LINKSTS);
    u32 rc_id = read32(J804_N1_ECAM);
    u32 ep_id = read32(J804_N1_CTRL);
    printf("Windows N1 (J804): link up (0x%x), RC %04x:%04x, EP %04x:%04x\n", linksts,
           rc_id & 0xffff, rc_id >> 16, ep_id & 0xffff, ep_id >> 16);
    sysop("dsb sy");
    sysop("isb");
    if ((linksts & BIT(0)) && exc_count == before)
        ret = 0;
out:
    exc_guard = saved;
    return ret;
}

static int j804_n1_endpoints_clean(void)
{
    u32 id = 0, command = 0;
    if (j804_read(J804_N1_ECAM, 4, &id) || (id & 0xffffU) != 0x106bU ||
        ((id >> 16) & 0xff00U) != 0x1000U) {
        printf("N1 ep rc=%#x\n", id);
        return -1;
    }
    for (unsigned function = 0; function < 3; function++) {
        u64 base = J804_N1_CTRL + function * 0x1000ULL;
        if (j804_read(base, 4, &id)) {
            printf("N1 ep f%u rd\n", function);
            return -1;
        }
        if (function && (id & 0xffffU) == 0xffffU)
            continue;
        if ((!function && id != 0x1900106bU && id != 0x1901106bU) ||
            (function && id != (((0x1901U + function) << 16) | 0x106bU)) ||
            j804_read(base + 4, 2, &command) || (command & 4U)) {
            printf("N1 ep f%u %#x/%#x\n", function, id, command);
            return -1;
        }
    }
    return 0;
}

/* Gen3 DART (PARAMS3 == 0x2a2a0300): never touch +0x80 command register. */
static int j804_n1_dart_clean(void)
{
    const u32 offsets[] = {0, 8, 12, 0x200, 0x1000, 0x1400};
    u32 v[ARRAY_SIZE(offsets)];
    for (unsigned i = 0; i < ARRAY_SIZE(offsets); i++) {
        if (j804_read(J804_N1_DART + offsets[i], 4, &v[i]))
            return -1;
    }
    u32 p1 = v[0], p3 = v[1], p4 = v[2], protect = v[3], tcr = v[4], ttbr = v[5];
    u32 sids = p4 & 0x1ffU;
    if (((p1 >> 24) & 15U) != 14U || p3 != J804_DART_GEN3_PARAMS3 || !sids || sids > 256U ||
        (protect & 1U) || tcr || ttbr) {
        printf("N1 dart %#x %#x %#x %#x\n", p3, protect, tcr, ttbr);
        return -1;
    }
    return 0;
}

static int j804_n1_dart_acquire(bool allow_stale_ttbr)
{
    u32 p1, p3, p4, protect;
    if (j804_read(J804_N1_DART, 4, &p1) || j804_read(J804_N1_DART + 8, 4, &p3) ||
        j804_read(J804_N1_DART + 12, 4, &p4) || j804_read(J804_N1_DART + 0x200, 4, &protect))
        return -1;
    u32 sids = p4 & 0x1ffU;
    if (((p1 >> 24) & 15U) != 14U || p3 != J804_DART_GEN3_PARAMS3 || !sids || sids > 256U ||
        (protect & 1U)) {
        printf("Windows N1 (J804): Gen3 DART params rejected (p1=%#x p3=%#x p4=%#x prot=%#x)\n", p1,
               p3, p4, protect);
        return -1;
    }

    for (unsigned sid = 0; sid < sids; sid++) {
        u32 tcr, ttbr;
        if (j804_read(J804_N1_DART + 0x1000 + 4 * sid, 4, &tcr) ||
            j804_read(J804_N1_DART + 0x1400 + 4 * sid, 4, &ttbr))
            return -1;
        if (tcr > 1U || (!allow_stale_ttbr && (ttbr & 1U))) {
            printf("Windows N1 (J804): active DART SID%u (TCR=%#x TTBR=%#x)\n", sid, tcr, ttbr);
            return -1;
        }
    }
    for (unsigned sid = 0; sid < sids; sid++) {
        if (j804_checked(J804_N1_DART + 0x1000 + 4 * sid, 4, 0, ~0U) ||
            j804_checked(J804_N1_DART + 0x1400 + 4 * sid, 4, 0, ~0U))
            return -1;
    }
    if (j804_write(J804_N1_DART + 0xc00, 4, ~0U))
        return -1;

    u32 pending;
    if (j804_read(J804_N1_DART + 0x4000, 4, &pending))
        return -1;
    if (pending && j804_write(J804_N1_DART + 0x4000, 4, pending))
        return -1;
    if (j804_read(J804_N1_DART + 0x4000, 4, &pending) || pending)
        return -1;
    if (j804_checked(J804_N1_DART + 0x104, 4, 0, ~0U))
        return -1;

    /* Gen3 DART invalidation uses the shared TLBI aperture (never +0x80). */
    for (unsigned sid = 0; sid < sids; sid++) {
        if (j804_n1_tlbi_sid(sid) < 0) {
            printf("Windows N1 (J804): Gen3 DART TLBI failed on SID%u\n", sid);
            return -1;
        }
    }

    for (unsigned sid = 0; sid < sids; sid++) {
        u32 tcr, ttbr;
        if (j804_read(J804_N1_DART + 0x1000 + 4 * sid, 4, &tcr) ||
            j804_read(J804_N1_DART + 0x1400 + 4 * sid, 4, &ttbr) || tcr || ttbr)
            return -1;
    }
    return 0;
}

static int j804_n1_assign_control(void)
{
    u32 old, high = 0, mask = 0, high_mask = ~0U;
    if (j804_checked(J804_N1_CTRL + 4, 2, 0, 7) || j804_read(J804_N1_CTRL + 0x10, 4, &old))
        return -1;
    u32 memory_type = old & 6U;
    if ((old & 1U) || (memory_type != 0 && memory_type != 4U))
        return -1;
    bool wide = (old & 6U) == 4U;
    if ((wide && j804_read(J804_N1_CTRL + 0x14, 4, &high)) ||
        j804_write(J804_N1_CTRL + 0x10, 4, ~0U) ||
        (wide && j804_write(J804_N1_CTRL + 0x14, 4, ~0U)))
        return -1;
    int res = j804_read(J804_N1_CTRL + 0x10, 4, &mask) ||
              (wide && j804_read(J804_N1_CTRL + 0x14, 4, &high_mask));
    if (j804_write(J804_N1_CTRL + 0x10, 4, old) || (wide && j804_write(J804_N1_CTRL + 0x14, 4, high)))
        return -1;
    u32 size = ~(mask & ~15U) + 1U;
    if (res || high_mask != ~0U || (mask & 15U) != (old & 15U) || !size || (size & (size - 1U)) ||
        size < 0x10000U || size > 0x200000U)
        return -1;
    return j804_checked(J804_N1_ECAM + 0x18, 4, 0x00010100U, 0x00ffffffU) ||
                   j804_checked(J804_N1_ECAM + 0x20, 4, 0x80508000U, 0xfff0fff0U) ||
                   j804_checked(J804_N1_ECAM + 0x24, 4, 0x0000fff0U, 0xfff0fff0U) ||
                   j804_checked(J804_N1_ECAM + 4, 2, 2U, 7U) ||
                   j804_checked(J804_N1_CTRL + 0x10, 4, 0x80000000U | (old & 15U), ~0U) ||
                   (wide && j804_checked(J804_N1_CTRL + 0x14, 4, 0, ~0U)) ||
                   j804_checked(J804_N1_CTRL + 4, 2, 2U, 7U)
               ? -1
               : 0;
}

static int j804_n1_hold(void)
{
    u32 pad, value;
    int failed = 0;
    if (j804_read(J804_N1_PAD, 4, &pad) || (pad & BIT(21)))
        return -1;
    if (j804_read(J804_N1_PORT + 0x800, 4, &value) ||
        j804_write(J804_N1_PORT + 0x800, 4, value | 0x100U))
        failed = 1;
    if (j804_write(J804_N1_PORT + 0x88, 4, 0x11U))
        failed = 1;
    (void)j804_poll(J804_N1_PORT + 0x88, 1, 0, 500000);
    if (j804_write(J804_N1_ECAM + 4, 2, 0) || j804_write(J804_N1_ECAM + 0x18, 4, 0))
        failed = 1;
    if (j804_read(J804_N1_PHY, 4, &value) || j804_write(J804_N1_PHY, 4, value & ~0x80000000U))
        failed = 1;
    if (j804_checked(J804_N1_PAD, 4, (pad & ~15U) | 2U, 15U))
        failed = 1;
    if (j804_poll(J804_N1_PORT + 0x804, 4, 0, 50000) ||
        j804_poll(J804_N1_PORT + 0x820, 0x1ff, 0, 100000) ||
        j804_read(J804_N1_PORT + 0x13c, 4, &value) ||
        j804_write(J804_N1_PORT + 0x13c, 4, value | 0x100U) ||
        j804_poll(J804_N1_ECAM + 0x728, 0x3f, 0x14, 200000) ||
        j804_poll(J804_N1_PORT + 0x208, 0x1001, 0, 200000))
        failed = 1;
    return failed ? -1 : 0;
}

static int j804_n1_map_stage2(void)
{
    static const struct {
        u64 base;
        u64 size;
        const char *name;
    } hw_regions[] = {
        {J804_N1_ECAM, J804_N1_ECAM_SIZE, "J804 N1 ECAM"},
        {J804_N1_DART, J804_N1_DART_SIZE, "J804 N1 dart-apcie0"},
        {J804_N1_PORT, J804_N1_PORT_SIZE, "J804 N1 port0"},
        {J804_N1_PHY, J804_N1_PHY_MAP_SIZE, "J804 N1 PHY lane 0"},
        {J804_N1_BAR, J804_N1_BAR_SIZE, "J804 N1 BAR window"},
    };

    for (unsigned i = 0; i < ARRAY_SIZE(hw_regions); i++) {
        if (hv_t8152_borealis_mmio_allow(hw_regions[i].base, hw_regions[i].size,
                                         hw_regions[i].name) < 0)
            return -1;
    }
    if (hv_map_hook(J804_N1_GPIO, j804_n1_gpio_hook, J804_N1_GPIO_SIZE) < 0) {
        printf("Windows N1 (J804): gpio0 PERST# hook failed at 0x%llx\n",
               (unsigned long long)J804_N1_GPIO);
        return -1;
    }
    return 0;
}

int hv_j804_n1_prepare(void *descriptor, size_t size)
{
    if (!descriptor || size != HV_WINDOWS_N1_DESCRIPTOR_SIZE) {
        printf("Windows N1 (J804): descriptor buffer/size rejected\n");
        return -1;
    }
    memset(descriptor, 0, size);
    if (!hv_windows_can_prepare_device()) {
        printf("Windows N1 (J804): Windows lifecycle rejected before admission\n");
        return -1;
    }
    if (j804_n1_attempted) {
        printf("Windows N1 (J804): repeated attempt rejected\n");
        return -1;
    }
    if (j804_n1_identity() || j804_n1_validate_tunables()) {
        printf("Windows N1 (J804): identity or tunables rejected before hardware changes\n");
        return -1;
    }
    j804_n1_attempted = true;

    bool port_ready = false;
    u32 rom_stage;
    const char *phase = "GPIO clamp";
    if (j804_n1_gpio_hold())
        goto fail;

    phase = "t8152_pcie_prep";
    if (t8152_pcie_prep())
        goto fail;

    /* Pre-guest only: EL2 owns SMC before Windows boots; t8152_n1_power() calls smc_shutdown(). */
    phase = "t8152_n1_power";
    if (t8152_n1_power())
        goto fail;
    mdelay(100);

    phase = "port/LTSSM training";
    if (j804_n1_port_train(&port_ready))
        goto fail;

    phase = "initial endpoint BME";
    if (j804_n1_endpoints_clean())
        goto fail;

    phase = "Gen3 DART acquire";
    if (j804_n1_dart_acquire(false))
        goto fail;

    phase = "DART before BAR";
    if (j804_n1_dart_clean())
        goto fail;

    phase = "control BAR assign";
    if (j804_n1_assign_control())
        goto fail;

    phase = "DART after BAR";
    if (j804_n1_dart_clean())
        goto fail;

    phase = "final endpoint BME";
    if (j804_n1_endpoints_clean())
        goto fail;

    phase = "control ROM";
    if (j804_read(J804_N1_BAR + 0x8000, 4, &rom_stage) || rom_stage != 0)
        goto fail;

    phase = "Stage-2 mapping";
    if (j804_n1_map_stage2())
        goto fail;

    u8 *out = descriptor;
    j804_put_le(out, 0x4831574eU, 4); /* "NW1H" */
    j804_put_le(out + 4, 1U, 2);
    j804_put_le(out + 6, size, 2);
    j804_put_le(out + 8, 7U, 4);
    j804_put_le(out + 12, T8152, 4);
    j804_put_le(out + 16, J804_BOARD_ID, 4);
    j804_put_le(out + 20, 0x32354776U, 4);
    for (unsigned i = 0; i < 3; i++)
        j804_put_le(out + 24 + i * 2, 0x100U + i, 2);
    for (unsigned i = 0; i < 6; i++) {
        j804_put_le(out + 32 + i * 16, j804_n1_resources[i][0], 8);
        j804_put_le(out + 40 + i * 16, j804_n1_resources[i][1], 8);
    }
    j804_n1_prepared = true;
    printf("Windows N1 (J804): NW1H v1 ready; cold ROM, Gen3 DART SID0 clean, Stage-2 mapped\n");
    return 0;

fail:
    printf("Windows N1 (J804): failure at %s (port_ready=%d)\n", phase, port_ready);
    if (!port_ready) {
        if (j804_n1_gpio_hold()) {
            printf("Windows N1 (J804): GPIO PERST clamp failed; quarantining session\n");
            return -2;
        }
        printf("Windows N1 (J804): PERST held; continuing without N1\n");
        return -1;
    }
    if (j804_n1_hold()) {
        printf("Windows N1 (J804): cannot prove PERST/link drain; quarantining session\n");
        return -2;
    }
    printf("Windows N1 (J804): held in reset; continuing without N1\n");
    return -1;
}

static bool j804_n1_census_address(u64 address)
{
    static const u64 addresses[] = {
        J804_N1_PORT + 0x208,  J804_N1_ECAM,          J804_N1_CTRL,          J804_N1_CTRL + 4,
        J804_N1_CTRL + 0x10,   J804_N1_CTRL + 0x14,   J804_N1_CTRL + 0x1000, J804_N1_CTRL + 0x1004,
        J804_N1_CTRL + 0x2000, J804_N1_CTRL + 0x2004, J804_N1_BAR + 0x8000,  J804_N1_DART,
        J804_N1_DART + 8,      J804_N1_DART + 0xc,    J804_N1_DART + 0x200,  J804_N1_DART + 0x1000,
        J804_N1_DART + 0x1400,
    };
    for (unsigned i = 0; i < ARRAY_SIZE(addresses); ++i)
        if (address == addresses[i])
            return true;
    return false;
}

bool hv_j804_n1_census_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_N1_READ_CALL)
        return false;

    int status = HV_WINDOWS_N1_READ_UNAVAILABLE;
    u32 value = 0;
    if (!j804_n1_prepared || smp_id() != boot_cpu_idx || exc_guard != GUARD_OFF ||
        (mrs(DAIF) & BIT(8)) || (mrs(ISR_EL1) & BIT(8)))
        goto out;
    status = HV_WINDOWS_N1_READ_INVALID;
    if (regs[1] == HV_WINDOWS_N1_CAPS_ADDRESS && regs[2] == HV_WINDOWS_N1_READ_VERSION &&
        !regs[3]) {
        status = HV_WINDOWS_N1_READ_OK;
        value = HV_WINDOWS_N1_CAP_RELINK | HV_WINDOWS_N1_CAP_TLBI;
        goto out;
    }
    if (regs[2] != HV_WINDOWS_N1_READ_VERSION || regs[3] || !j804_n1_census_address(regs[1]))
        goto out;
    status = j804_read(regs[1], 4, &value) ? HV_WINDOWS_N1_READ_FAULT : HV_WINDOWS_N1_READ_OK;
out:
    regs[0] = HV_WINDOWS_N1_READ_ACK;
    regs[1] = (u64)(long long)status;
    regs[2] = status == HV_WINDOWS_N1_READ_OK ? value : 0;
    regs[3] = HV_WINDOWS_N1_READ_VERSION;
    return true;
}

/*
 * Guest-requested relink on J804: N1 requires its SMC function-reset pulse
 * (pKW8 'pcIO') to wake back up after cold ROM idle timeout (same as J813's
 * j813_endpoint_reset). Uses smc_adt_function_reset_keep_awake() so SMC RTKit
 * stays awake for Borealis AppleSmcGpio.sys.
 */
static int j804_n1_relink(u32 *detail)
{
    u32 value;
    bool port_ready = false;
    if (j804_n1_relinks >= 8) {
        *detail = j804_n1_relinks;
        return HV_WINDOWS_N1_RELINK_EXHAUSTED;
    }
    j804_n1_relinks++;
    printf("Windows N1 (J804): guest relink %u requested; clamping PERST + SMC radio reset\n",
           j804_n1_relinks);
    *detail = 1;
    if (j804_n1_gpio_hold())
        goto fail;
    mdelay(20);
    if (smc_adt_function_reset_keep_awake(J804_APCIE_PORT, 50))
        goto fail;
    mdelay(100);
    *detail = 2;
    if (j804_n1_port_train(&port_ready))
        goto fail;
    *detail = 3;
    if (j804_n1_endpoints_clean())
        goto fail;
    if (j804_n1_dart_clean()) {
        /* PERST# is clamped + BME=0 verified; clear stale guest TTBR while TCR<=1. */
        if (j804_n1_dart_acquire(true) || j804_n1_dart_clean())
            goto fail;
    }
    *detail = 4;
    if (j804_n1_assign_control())
        goto fail;
    *detail = 5;
    if (j804_n1_dart_clean() || j804_n1_endpoints_clean())
        goto fail;
    *detail = 6;
    if (j804_read(J804_N1_BAR + 0x8000, 4, &value) || value != 0)
        goto fail;
    *detail = j804_n1_relinks;
    printf("Windows N1 (J804): guest relink %u complete\n", j804_n1_relinks);
    return HV_WINDOWS_N1_RELINK_OK;
fail:
    printf("Windows N1 (J804): guest relink %u failed at phase %u (port_ready=%d); holding PERST\n",
           j804_n1_relinks, *detail, port_ready);
    (void)j804_n1_gpio_hold();
    return HV_WINDOWS_N1_RELINK_FAILED;
}

bool hv_j804_n1_relink_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_N1_RELINK_CALL)
        return false;
    int status = HV_WINDOWS_N1_RELINK_UNAVAILABLE;
    u32 detail = 0;
    if (!j804_n1_prepared || smp_id() != boot_cpu_idx || exc_guard != GUARD_OFF ||
        (mrs(DAIF) & BIT(8)) || (mrs(ISR_EL1) & BIT(8)))
        goto out;
    status = HV_WINDOWS_N1_RELINK_INVALID;
    if (regs[1] || regs[2] != HV_WINDOWS_N1_RELINK_VERSION || regs[3])
        goto out;
    status = j804_n1_relink(&detail);
out:
    regs[0] = HV_WINDOWS_N1_RELINK_ACK;
    regs[1] = (u64)(long long)status;
    regs[2] = detail;
    regs[3] = HV_WINDOWS_N1_RELINK_VERSION;
    return true;
}

bool hv_j804_n1_tlbi_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_N1_TLBI_CALL)
        return false;
    int status = HV_WINDOWS_N1_TLBI_UNAVAILABLE;
    if (!j804_n1_prepared || smp_id() != boot_cpu_idx)
        goto out;
    status = HV_WINDOWS_N1_TLBI_INVALID;
    if (regs[1] != 0 || regs[2] != HV_WINDOWS_N1_TLBI_VERSION || regs[3] != 0)
        goto out;
    status = j804_n1_tlbi_sid(0) == 0 ? HV_WINDOWS_N1_TLBI_OK : HV_WINDOWS_N1_TLBI_FAILED;
out:
    regs[0] = HV_WINDOWS_N1_TLBI_ACK;
    regs[1] = (u64)(long long)status;
    regs[2] = 0;
    regs[3] = HV_WINDOWS_N1_TLBI_VERSION;
    return true;
}
