/* SPDX-License-Identifier: GPL-2.0-only */
/* Optional J813 ownership transfer. The ordinary Windows path never calls this. */
#include "windows_n1.h"
#include "adt.h"
#include "exception.h"
#include "hv.h"
#include "hv_nv2.h"
#include "pcie_t8142.h"
#include "pmgr.h"
#include "smp.h"
#include "string.h"
#include "utils.h"
#ifdef AURA_WINDOWS
#include "bringup_t8152.h"
#include "dart.h"
#include "smc.h"
#include "tunables.h"
#endif
#include "t6050_n1.h"

#define ECAM 0x1cb0000000ULL
#define DART 0x488000000ULL
#define PORT 0x488028000ULL
#define PHY  0x48f010000ULL
#define PAD  0x39a000300ULL
#define BAR  0xb80000000ULL
#define CTRL (ECAM + 0x100000)

static const u64 n1_resources[6][2] = {
    {ECAM, 0x200000}, {DART, 0x20000}, {PORT, 0x4000}, {PHY, 0x1000}, {PAD, 4}, {BAR, 0x600000},
};
static bool n1_prepared;

static u32 le32(const void *data)
{
    const u8 *p = data;
    return (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}

static u64 le64(const void *data)
{
    const u8 *p = data;
    return le32(p) | (u64)le32(p + 4) << 32;
}

static void put_le(u8 *p, u64 value, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; i++, value >>= 8)
        p[i] = value;
}

static int n1_property(int node, const char *name, u32 *words, unsigned count)
{
    u32 length;
    const u8 *p = adt_getprop(adt, node, name, &length);
    if (!p || length != count * 4)
        return -1;
    for (unsigned i = 0; i < count; i++)
        words[i] = le32(p + i * 4);
    return 0;
}

static int n1_reg(const char *path, int index, u64 base, u64 length)
{
    int offsets[8];
    u64 address, size;
    return adt_path_offset_trace(adt, path, offsets) < 0 ||
                   adt_get_reg(adt, offsets, "reg", index, &address, &size) < 0 ||
                   address != base || size != length
               ? -1
               : 0;
}

/* Check the parent apertures, from which the six exclusive subranges derive. */
static int n1_identity(void)
{
    if (chip_id != T8142 || (board_id != 0x24 && board_id != 0x26))
        return -1;
    const char *expected_model = (board_id == 0x26) ? "Mac17,4" : "Mac17,3";
    const u32 expected_model_len = sizeof("Mac17,3"); /* both 8 bytes incl. NUL */
    u32 len, value;
    const char *model = adt_getprop(adt, 0, "model", &len);
    int chosen = adt_path_offset(adt, "/chosen");
    int bridge = adt_path_offset(adt, "/arm-io/apcie/pci-bridge0");
    int apcie = adt_path_offset(adt, "/arm-io/apcie");
    int dart = adt_path_offset(adt, "/arm-io/dart-apcie0");
    int gpio = adt_path_offset(adt, "/arm-io/gpio0");
    int smc = adt_path_offset(adt, "/arm-io/smc");
    int smc_nub = adt_path_offset(adt, "/arm-io/smc/iop-smc-nub");
    int smc_pmu = adt_path_offset(adt, "/arm-io/smc/iop-smc-nub/smc-pmu");
    if (!model || len != expected_model_len || memcmp(model, expected_model, len) || chosen < 0 ||
        bridge < 0 || apcie < 0 || dart < 0 || gpio < 0 || smc < 0 || smc_nub < 0 || smc_pmu < 0 ||
        n1_property(chosen, "chip-id", &value, 1) || value != T8142 ||
        n1_property(chosen, "board-id", &value, 1) || value != board_id ||
        !adt_is_compatible(adt, apcie, "apcie,t8142") ||
        !adt_is_compatible(adt, dart, "dart,t8110") ||
        !adt_is_compatible(adt, gpio, "gpio,t8101") ||
        !adt_is_compatible(adt, smc, "iop,ascwrap-v6") ||
        !adt_is_compatible(adt, smc_nub, "iop-nub,rtbuddy-v2") ||
        !adt_is_compatible(adt, smc_pmu, "smc-pmu"))
        return -1;
    if (n1_reg("/arm-io/apcie", 0, ECAM, 0x10000000) || n1_reg("/arm-io/apcie", 8, PORT, 0x8000) ||
        n1_reg("/arm-io/apcie", 10, PHY, 0x4000) ||
        n1_reg("/arm-io/dart-apcie0", 0, DART, 0x20000) ||
        n1_reg("/arm-io/gpio0", 0, PAD - 0x300, 0x100000))
        return -1;
    /* Training also touches these public Linux PHY/root-controller ranges. */
    if (n1_reg("/arm-io/apcie", 1, 0x48c000000, 0x4000) ||
        n1_reg("/arm-io/apcie", 2, 0x48f000000, 0x40000) ||
        n1_reg("/arm-io/apcie", 3, 0x48f020000, 0x4000) ||
        n1_reg("/arm-io/apcie", 4, 0x48f040000, 0x20000) ||
        n1_reg("/arm-io/apcie", 5, 0x48e000000, 0x1000000))
        return -1;
    u32 function[4], phandle;
    if (n1_property(gpio, "AAPL,phandle", &phandle, 1) ||
        n1_property(bridge, "function-perst", function, 4) || function[0] != phandle ||
        function[1] != 0x4750494f || function[2] != 192 || function[3] != 0 ||
        /* The function provider is the PMU child, not the ASC controller. */
        n1_property(smc_pmu, "AAPL,phandle", &phandle, 1) ||
        n1_property(bridge, "function-reset", function, 4) || function[0] != phandle ||
        function[1] != 0x704b5734 || function[2] != 0x67503133 || function[3] != 0x800000)
        return -1;
    const u8 *ranges = adt_getprop(adt, apcie, "ranges", &len);
    if (!ranges || len % 28)
        return -1;
    unsigned found = 0;
    for (u32 off = 0; off < len; off += 28)
        if (le32(ranges + off) == 0x02000000 && le64(ranges + off + 4) == 0x80000000 &&
            le64(ranges + off + 12) == BAR && le64(ranges + off + 20) == 0x40000000)
            found++;
    return found == 1 ? 0 : -1;
}

/* Do not turn a guarded bus fault into a valid register value. */
static int n1_read(u64 address, unsigned width, u32 *value)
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
/* Mu's v1 census only; resource membership alone never authorizes a read. */
static bool n1_census_address(u64 address)
{
    static const u64 addresses[] = {
        PORT + 0x208,  ECAM,          CTRL,          CTRL + 4,      CTRL + 0x10,   CTRL + 0x14,
        CTRL + 0x1000, CTRL + 0x1004, CTRL + 0x2000, CTRL + 0x2004, BAR + 0x8000,  DART,
        DART + 8,      DART + 0xc,    DART + 0x200,  DART + 0x1000, DART + 0x1400,
    };
    for (unsigned i = 0; i < ARRAY_SIZE(addresses); ++i)
        if (address == addresses[i])
            return true;
    return false;
}
bool hv_windows_n1_census_hvc(u64 regs[4]);
#ifdef AURA_WINDOWS
static bool n1_gen3_prepared;
static bool n1_gen3_census_hvc(u64 regs[4]);
static int n1_gen3_prepare(void *descriptor, size_t size);
static bool n1_gen3_relink_hvc(u64 regs[4]);
static bool n1_gen3_tlbi_hvc(u64 regs[4]);
static bool n1_is_gen3_apcie(void)
{
    int apcie = adt_path_offset(adt, "/arm-io/apcie");
    return apcie >= 0 && adt_is_compatible(adt, apcie, "apcie,t8152");
}
#endif

bool hv_windows_n1_census_hvc(u64 regs[4])
{
#ifdef AURA_WINDOWS
    if (n1_gen3_prepared || n1_is_gen3_apcie())
        return n1_gen3_census_hvc(regs);
#endif
    if (chip_id == T6050)
        return hv_t6050_n1_census_hvc(regs);
    if (regs[0] != HV_WINDOWS_N1_READ_CALL)
        return false;

    int status = HV_WINDOWS_N1_READ_UNAVAILABLE;
    u32 value = 0;
    /* The shared exception guard is used under the HV lock, on the BSP only.
     * A pending/masked SError cannot safely be attributed to this read. */
    if (!n1_prepared || smp_id() != boot_cpu_idx || exc_guard != GUARD_OFF ||
        (mrs(DAIF) & BIT(8)) || (mrs(ISR_EL1) & BIT(8)))
        goto out;
    status = HV_WINDOWS_N1_READ_INVALID;
    if (regs[1] == HV_WINDOWS_N1_CAPS_ADDRESS && regs[2] == HV_WINDOWS_N1_READ_VERSION && !regs[3]) {
        status = HV_WINDOWS_N1_READ_OK;
        value = HV_WINDOWS_N1_CAP_RELINK;
        goto out;
    }
    if (regs[2] != HV_WINDOWS_N1_READ_VERSION || regs[3] || !n1_census_address(regs[1]))
        goto out;
    status = n1_read(regs[1], 4, &value) ? HV_WINDOWS_N1_READ_FAULT : HV_WINDOWS_N1_READ_OK;
out:
    regs[0] = HV_WINDOWS_N1_READ_ACK;
    regs[1] = status;
    regs[2] = status == HV_WINDOWS_N1_READ_OK ? value : 0;
    regs[3] = HV_WINDOWS_N1_READ_VERSION;
    return true;
}

static int n1_write(u64 address, unsigned width, u32 value)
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

static int n1_checked(u64 address, unsigned width, u32 value, u32 mask)
{
    u32 back;
    return n1_write(address, width, value) || n1_read(address, width, &back) ||
                   ((back ^ value) & mask)
               ? -1
               : 0;
}

static int n1_poll(u64 address, u32 mask, u32 target, unsigned timeout)
{
    for (unsigned elapsed = 0; elapsed < timeout; elapsed += 100) {
        u32 value;
        if (n1_read(address, 4, &value))
            return -1;
        if ((value & mask) == target)
            return 0;
        udelay(100);
    }
    return -1;
}

static int n1_dart_clean(void)
{
    const u32 offsets[] = {0, 8, 12, 0x200, 0x1000, 0x1400, 0x80};
    u32 value[ARRAY_SIZE(offsets)];
    for (unsigned i = 0; i < ARRAY_SIZE(offsets); i++) {
        printf("Windows N1: DART read %#llx begin\n", (unsigned long long)(DART + offsets[i]));
        if (n1_read(DART + offsets[i], 4, &value[i])) {
            printf("Windows N1: DART read fault\n");
            return -1;
        }
        printf("Windows N1: DART read complete %#x\n", value[i]);
    }
    u32 p1 = value[0], p3 = value[1], p4 = value[2], protect = value[3];
    u32 tcr = value[4], ttbr = value[5], command = value[6];
    return ((p1 >> 24) & 15) != 14 || ((p3 >> 24) & 63) != 42 || ((p3 >> 16) & 63) < 36 ||
                   ((p3 >> 16) & 63) > 42 || (p3 & 0xffff) < 0x100 || (p3 & 0xffff) >= 0x300 ||
                   !(p4 & 511) || (p4 & 511) > 256 || (protect & 1) || tcr || ttbr ||
                   (command & 0x80000000)
               ? -1
               : 0;
}

/* Do not infer cold ownership from ANS or shared parents. State 4 retains
 * clock-gated hardware; only power-gated target/actual state 0 is admitted. */
static int n1_cold(void)
{
    static const struct {
        u16 id, parent[2];
        const char *name;
    } expected[] = {
        {74, {60, 0}, "APCIE_GP"},         {109, {74, 0}, "APCIE_SYS_GP"},
        {110, {76, 0}, "APCIE_ST"},        {144, {76, 110}, "APCIE_SYS_ST"},
        {152, {144, 109}, "APCIE_PHY_SW"}, {155, {152, 0}, "ST0_AUS5_AON"},
        {156, {155, 0}, "ST0_AUS5"},
    };
    u32 gates[8];
    int apcie = adt_path_offset(adt, "/arm-io/apcie");
    if (n1_property(apcie, "clock-gates", gates, ARRAY_SIZE(gates)) || gates[0] != 76)
        return -1;
    struct pmgr_gate gate[ARRAY_SIZE(expected)];
    for (unsigned i = 0; i < ARRAY_SIZE(expected); i++) {
        if (gates[i + 1] != expected[i].id ||
            pmgr_adt_gate("/arm-io/apcie", "clock-gates", i + 1, &gate[i]) || !gate[i].found ||
            gate[i].virt || gate[i].die || gate[i].id != expected[i].id ||
            gate[i].entry != expected[i].id || !gate[i].name ||
            strncmp(gate[i].name, expected[i].name, 16) || !gate[i].psreg ||
            gate[i].parent[0] != expected[i].parent[0] ||
            gate[i].parent[1] != expected[i].parent[1])
            return -1;
        for (unsigned j = 0; j < i; j++)
            if (gate[j].psreg == gate[i].psreg)
                return -1;
    }
    bool cold = true;
    for (unsigned i = 0; i < ARRAY_SIZE(expected); i++) {
        u32 state;
        if (n1_read(gate[i].psreg, 4, &state))
            return -1;
        printf("Windows N1: cold gate %s target=%u actual=%u reset=%u auto=%u raw=%#x\n",
               expected[i].name, state & 15, (state >> 4) & 15, (state >> 31) & 1,
               (state >> 28) & 1, state);
        if (state & (0xffU | (1U << 31) | (1U << 28)))
            cold = false;
    }
    return cold ? 0 : -1;
}

static int n1_gpio_hold(void)
{
    u32 pad;
    return n1_read(PAD, 4, &pad) || (pad & BIT(21)) || n1_checked(PAD, 4, (pad & ~15U) | 2, 15) ? -1
                                                                                                : 0;
}

static int n1_endpoints_clean(void)
{
    u32 id, command;
    if (n1_read(ECAM, 4, &id) || id != 0x100c106b)
        return -1;
    for (unsigned function = 0; function < 3; function++) {
        u64 base = CTRL + function * 0x1000;
        if (n1_read(base, 4, &id))
            return -1;
        if (function && (id & 0xffff) == 0xffff)
            continue;
        if ((!function && id != 0x1900106b && id != 0x1901106b) ||
            (function && id != ((0x1901 + function) << 16 | 0x106b)) ||
            n1_read(base + 4, 2, &command) || (command & 4))
            return -1;
    }
    return 0;
}

/* Same owned-controller PERST/port drain used by the public Windows PCIe core.
 * Never depend on further endpoint reads once the reset starts. */
static int n1_hold(void)
{
    u32 pad, value;
    int failed = 0;
    if (n1_read(PAD, 4, &pad) || (pad & BIT(21)))
        return -1;
    if (n1_read(PORT + 0x800, 4, &value) || n1_write(PORT + 0x800, 4, value | 0x100))
        failed = 1;
    if (n1_write(PORT + 0x88, 4, 0x11))
        failed = 1;
    (void)n1_poll(PORT + 0x88, 1, 0, 500000);
    if (n1_write(ECAM + 4, 2, 0) || n1_write(ECAM + 0x18, 4, 0))
        failed = 1;
    if (n1_read(PHY, 4, &value) || n1_write(PHY, 4, value & ~0x80000000U))
        failed = 1;
    /* Assert PERST even when earlier port operations failed. */
    if (n1_checked(PAD, 4, (pad & ~15U) | 2, 15))
        failed = 1;
    if (n1_poll(PORT + 0x804, 4, 0, 50000) || n1_poll(PORT + 0x820, 0x1ff, 0, 100000) ||
        n1_read(PORT + 0x13c, 4, &value) || n1_write(PORT + 0x13c, 4, value | 0x100) ||
        n1_poll(ECAM + 0x728, 0x3f, 0x14, 200000) || n1_poll(PORT + 0x208, 0x1001, 0, 200000))
        failed = 1;
    return failed ? -1 : 0;
}

/* Assignment diagnostics reuse the original accesses: no failure-only MMIO. */
static int n1_assign_read(const char *stage, u64 address, u32 *value)
{
    if (n1_read(address, 4, value)) {
        printf("Windows N1: BAR %s read fault at %#llx\n", stage, (unsigned long long)address);
        return -1;
    }
    printf("Windows N1: BAR %s address=%#llx value=%#x\n", stage, (unsigned long long)address,
           *value);
    return 0;
}

static int n1_assign_write(const char *stage, u64 address, u32 value)
{
    int result = n1_write(address, 4, value);
    printf("Windows N1: BAR %s address=%#llx value=%#x status=%d\n", stage,
           (unsigned long long)address, value, result);
    return result;
}

static int n1_assign_checked(const char *stage, u64 address, unsigned width, u32 value, u32 mask)
{
    u32 back;
    if (n1_write(address, width, value)) {
        printf("Windows N1: BAR %s write fault at %#llx\n", stage, (unsigned long long)address);
        return -1;
    }
    if (n1_read(address, width, &back)) {
        printf("Windows N1: BAR %s readback fault at %#llx\n", stage, (unsigned long long)address);
        return -1;
    }
    printf("Windows N1: BAR %s address=%#llx readback=%#x expected=%#x mask=%#x\n", stage,
           (unsigned long long)address, back, value, mask);
    return ((back ^ value) & mask) ? -1 : 0;
}

static int n1_assign_control(void)
{
    u32 old, high = 0, mask = 0, high_mask = ~0U;
    if (n1_assign_checked("control-command-off", CTRL + 4, 2, 0, 7) ||
        n1_assign_read("original-low", CTRL + 0x10, &old))
        return -1;
    /* PCI PREFETCH bit3 is independent of memory type bits2:1. Keep it in
     * the assigned BAR; Linux also permits this BAR in a nonprefetch window. */
    u32 memory_type = old & 6;
    if ((old & 1) || (memory_type != 0 && memory_type != 4))
        return -1;
    bool wide = (old & 6) == 4;
    if ((wide && n1_assign_read("original-high", CTRL + 0x14, &high)) ||
        n1_assign_write("probe-low", CTRL + 0x10, ~0U) ||
        (wide && n1_assign_write("probe-high", CTRL + 0x14, ~0U)))
        return -1;
    int result = n1_assign_read("mask-low", CTRL + 0x10, &mask) ||
                 (wide && n1_assign_read("mask-high", CTRL + 0x14, &high_mask));
    /* Restore the probe before validation, including a failed read. */
    if (n1_assign_write("restore-low", CTRL + 0x10, old) ||
        (wide && n1_assign_write("restore-high", CTRL + 0x14, high)))
        return -1;
    u32 size = ~(mask & ~15U) + 1;
    printf("Windows N1: BAR probe old=%#x high=%#x mask=%#x high_mask=%#x size=%#x status=%d\n",
           old, high, mask, high_mask, size, result);
    if (result || high_mask != ~0U || (mask & 15) != (old & 15) || !size || (size & (size - 1)) ||
        size < 0x10000 || size > 0x200000)
        return -1;
    return n1_assign_checked("root-buses", ECAM + 0x18, 4, 0x00010100, 0x00ffffff) ||
                   n1_assign_checked("root-memory-window", ECAM + 0x20, 4, 0x80508000,
                                     0xfff0fff0) ||
                   n1_assign_checked("root-prefetch-disable", ECAM + 0x24, 4, 0x0000fff0,
                                     0xfff0fff0) ||
                   n1_assign_checked("root-memory-enable", ECAM + 4, 2, 2, 7) ||
                   n1_assign_checked("control-address-low", CTRL + 0x10, 4, 0x80000000 | (old & 15),
                                     ~0U) ||
                   (wide && n1_assign_checked("control-address-high", CTRL + 0x14, 4, 0, ~0U)) ||
                   n1_assign_checked("control-memory-enable", CTRL + 4, 2, 2, 7)
               ? -1
               : 0;
}

#include "windows_n1_dart.h"
#include "windows_n1_scope.h"

static int n1_prepare(void *descriptor, size_t size, bool acquire)
{
    static bool attempted;
    if (!descriptor || size != HV_WINDOWS_N1_DESCRIPTOR_SIZE) {
        printf("Windows N1: descriptor buffer/size rejected before admission\n");
        return -1;
    }
    memset(descriptor, 0, size);
    if (!hv_windows_can_prepare_device()) {
        printf("Windows N1: Windows lifecycle rejected before admission\n");
        return -1;
    }
    if (attempted) {
        printf("Windows N1: repeated attempt rejected before admission\n");
        return -1;
    }
    if (acquire && n1_scope_tree()) {
        printf("Windows N1: ADT structure rejected before ownership admission\n");
        return -1;
    }
    if (n1_identity()) {
        printf("Windows N1: J813 identity/resources rejected before ownership admission\n");
        return -1;
    }
    attempted = true;
    if (j813_n1_validate_windows() || (acquire ? n1_scope_admit() : n1_cold())) {
        printf("Windows N1: ownership/tunable admission rejected before reset or power changes\n");
        return -1;
    }
    bool port_ready = false;
    u32 link;
    const char *phase = "GPIO/power/Linux fabric";
    printf("Windows N1: %s ownership admitted; clamping GPIO PERST\n",
           acquire ? "whole-N1 scope" : "cold gate");
    if (n1_gpio_hold() ||
        (acquire ? (n1_scope_power() || j813_n1_prepare_fabric_acquired_windows() ||
                    n1_scope_preserved())
                 : j813_n1_prepare_fabric_windows()))
        goto fail;
    /* The PHY/root prefix does not make DART accessible on J813. Match the
     * Linux loader's complete port/refclk/reset sequence first. The selected
     * admission proved ownership above; no endpoint command enables bus mastering.
     * Check every present endpoint before DART reads or BAR assignment. */
    printf("Windows N1: finishing Linux reset/port sequence before DART census\n");
    phase = "Linux reset/port";
    if (j813_n1_finish_windows(&port_ready) || n1_poll(PORT + 0x208, 1, 1, 1000000))
        goto fail;
    phase = "initial endpoint BME";
    if (n1_endpoints_clean())
        goto fail;
    phase = "N1 controller acquisition";
    if (acquire && (n1_scope_preserved() || n1_dart_acquire() || n1_scope_preserved()))
        goto fail;
    phase = "DART before BAR assignment";
    if (n1_dart_clean())
        goto fail;
    phase = "control BAR assignment";
    if (n1_assign_control())
        goto fail;
    phase = "DART after BAR assignment";
    if (n1_dart_clean())
        goto fail;
    phase = "final N1 ownership";
    if (acquire && (n1_dart_all_clean() || n1_scope_preserved()))
        goto fail;
    phase = "final endpoint BME";
    if (n1_endpoints_clean())
        goto fail;
    phase = "control ROM";
    if (n1_read(BAR + 0x8000, 4, &link) || link != 0)
        goto fail;
    goto publish;
fail:
    printf("Windows N1: primary failure at %s; starting owned-controller quarantine\n", phase);
    if (!port_ready) {
        int clamped = n1_gpio_hold();
        printf("Windows N1: pre-port failure; GPIO clamp %s; drain unproved, quarantined\n",
               clamped ? "failed" : "held");
        return -2;
    }
    if (n1_hold()) {
        printf("Windows N1: cannot prove PERST/link drain; quarantined\n");
        return -2;
    }
    printf("Windows N1: handoff rejected; held in reset\n");
    return -1;
publish:;
    u8 *out = descriptor;
    put_le(out, 0x4831574e, 4);
    put_le(out + 4, 1, 2);
    put_le(out + 6, size, 2);
    put_le(out + 8, 7, 4);
    put_le(out + 12, T8142, 4);
    put_le(out + 16, board_id, 4);
    put_le(out + 20, 0x32354776, 4);
    for (unsigned i = 0; i < 3; i++)
        put_le(out + 24 + i * 2, 0x100 + i, 2);
    for (unsigned i = 0; i < 6; i++) {
        put_le(out + 32 + i * 16, n1_resources[i][0], 8);
        put_le(out + 40 + i * 16, n1_resources[i][1], 8);
    }
    printf("Windows N1: NW1H v1 ready; cold ROM, SID0 disabled, BME off\n");
    n1_prepared = true;
    return 0;
}

int hv_windows_n1_prepare(void *descriptor, size_t size)
{
#ifdef AURA_WINDOWS
    if (n1_is_gen3_apcie())
        return n1_gen3_prepare(descriptor, size);
#endif
    if (chip_id == T6050)
        return hv_t6050_n1_prepare(descriptor, size);
    return n1_prepare(descriptor, size, false);
}

int hv_windows_n1_acquire(void *descriptor, size_t size)
{
#ifdef AURA_WINDOWS
    if (n1_is_gen3_apcie())
        return n1_gen3_prepare(descriptor, size);
#endif
    if (chip_id == T6050)
        return hv_t6050_n1_prepare(descriptor, size);
    return n1_prepare(descriptor, size, true);
}

/* Guest-requested re-link (N1-09: by the time Windows starts its bus driver
 * the endpoint is silent, the root port's buses/windows are cleared and the
 * link no longer trains from PERST alone). Re-run the handoff's proven
 * Linux reset/port sequence, which includes the SMC N1 reset, then the same
 * endpoint, DART and BAR checks as the initial handoff. The port/PHY prefix
 * is not repeated: the N1-09 snapshot shows it retained, and after a sleep of
 * the SoC hv_windows_n1_after_sleep() has run it. */
static unsigned n1_relinks;
/* Failed ones in a row. Only these are bounded: a link that came back needs no more retries, and
 * Windows asks for a relink after every standby, however often that is. */
static unsigned n1_relink_fails;
#define N1_RELINK_MAX_FAILS 8
/* A sleep of the SoC took the DART's state: the next relink takes it again as the handoff did. */
static bool n1_dart_lost;

int hv_windows_n1_after_sleep(void)
{
    /* A link the sleep took is not a broken one. */
    n1_relinks = 0;
    n1_relink_fails = 0;
    n1_dart_lost = true;
    if (j813_n1_fabric_after_sleep_windows()) {
        printf("Windows N1: shared PCIe block did not come back after the sleep\n");
        return -1;
    }
    return 0;
}

static bool n1_quiet_now(void)
{
    u32 value;

    if (n1_read(PAD, 4, &value))
        return false;
    if ((value & 15) == 2) /* PERST held */
        return true;
    if (n1_read(PORT + 0x208, 4, &value))
        return false;
    if (!(value & 1)) /* no link */
        return true;
    if (n1_read(ECAM + 4, 2, &value))
        return false;
    /* The root port passes nothing up, or no function of the N1 may ask it to. */
    return !(value & 4) || !n1_endpoints_clean();
}

bool hv_windows_n1_quiet(void)
{
    /* Never handed to the guest, so nothing of the guest's runs behind it. */
    if (!n1_prepared)
        return true;
    if (exc_guard != GUARD_OFF || (mrs(ISR_EL1) & BIT(8)))
        return false;

    /* The caller has SErrors masked: a read's own would reach the guest, as nobody's. */
    u64 daif = mrs(DAIF);

    msr(DAIF, daif & ~BIT(8));
    sysop("isb");

    bool quiet = n1_quiet_now();

    msr(DAIF, daif);
    return quiet;
}

static int n1_relink(u32 *detail)
{
    u32 value;
    bool port_ready = false;
    if (n1_relink_fails >= N1_RELINK_MAX_FAILS) {
        *detail = n1_relink_fails;
        return HV_WINDOWS_N1_RELINK_EXHAUSTED;
    }
    n1_relinks++;
    printf("Windows N1: guest relink %u requested; clamping GPIO PERST\n", n1_relinks);
    *detail = 1;
    if (n1_gpio_hold())
        goto fail;
    *detail = 2;
    if (j813_n1_relink_windows(&port_ready) || n1_poll(PORT + 0x208, 1, 1, 1000000))
        goto fail;
    *detail = 3;
    if (n1_endpoints_clean() || (n1_dart_lost && n1_dart_acquire()) || n1_dart_clean())
        goto fail;
    n1_dart_lost = false;
    *detail = 4;
    if (n1_assign_control())
        goto fail;
    *detail = 5;
    if (n1_dart_clean() || n1_endpoints_clean())
        goto fail;
    *detail = 6;
    if (n1_read(BAR + 0x8000, 4, &value) || value != 0)
        goto fail;
    n1_relink_fails = 0;
    *detail = n1_relinks;
    printf("Windows N1: guest relink %u complete; cold ROM, SID0 disabled, BME off\n", n1_relinks);
    return HV_WINDOWS_N1_RELINK_OK;
fail:
    n1_relink_fails++;
    printf("Windows N1: guest relink %u failed at phase %u (port_ready=%d); holding PERST\n",
           n1_relinks, *detail, port_ready);
    (void)n1_gpio_hold();
    return HV_WINDOWS_N1_RELINK_FAILED;
}

bool hv_windows_n1_relink_hvc(u64 regs[4])
{
#ifdef AURA_WINDOWS
    if (n1_gen3_prepared || n1_is_gen3_apcie())
        return n1_gen3_relink_hvc(regs);
#endif
    if (chip_id == T6050)
        return hv_t6050_n1_relink_hvc(regs);
    if (regs[0] != HV_WINDOWS_N1_RELINK_CALL)
        return false;
    int status = HV_WINDOWS_N1_RELINK_UNAVAILABLE;
    u32 detail = 0;
    /* Same rules as the census: under the HV lock, BSP only, guard free and
     * no pending or masked SError that could be misattributed. Under nested
     * EL2 (Hyper-V), refuse immediately rather than holding the global HV lock
     * across an SMC RTKit timeout (~1 s) that trips Hyper-V's IPI watchdog. */
    if (hv_nv2_cpu_armed() || !n1_prepared || smp_id() != boot_cpu_idx || exc_guard != GUARD_OFF ||
        (mrs(DAIF) & BIT(8)) || (mrs(ISR_EL1) & BIT(8)))
        goto out;
    status = HV_WINDOWS_N1_RELINK_INVALID;
    if (regs[1] || regs[2] != HV_WINDOWS_N1_RELINK_VERSION || regs[3])
        goto out;
    status = n1_relink(&detail);
out:
    regs[0] = HV_WINDOWS_N1_RELINK_ACK;
    regs[1] = (u64)(long long)status;
    regs[2] = detail;
    regs[3] = HV_WINDOWS_N1_RELINK_VERSION;
    return true;
}

bool hv_windows_n1_tlbi_hvc(u64 regs[4])
{
#ifdef AURA_WINDOWS
    if (n1_gen3_prepared || n1_is_gen3_apcie())
        return n1_gen3_tlbi_hvc(regs);
#endif
    if (regs[0] != HV_WINDOWS_N1_TLBI_CALL)
        return false;
    regs[0] = HV_WINDOWS_N1_TLBI_ACK;
    regs[1] = (u64)(long long)HV_WINDOWS_N1_TLBI_UNAVAILABLE;
    regs[2] = 0;
    regs[3] = HV_WINDOWS_N1_TLBI_VERSION;
    return true;
}

#ifdef AURA_WINDOWS
/*
 * Unified ADT-driven apcie,t8152 + dart,gen3 Apple N1 Wi-Fi/BT bring-up,
 * guarded census, relink, and Gen3 DART TLBI HVC (zero hardcoded board PAs).
 */
#define N1_GEN3_APCIE         "/arm-io/apcie"
#define N1_GEN3_APCIE_PORT    "/arm-io/apcie/pci-bridge0"
#define N1_GEN3_DART_PATH     "/arm-io/dart-apcie0"
#define N1_GEN3_ECAM_SIZE     0x200000ULL
#define N1_GEN3_DART_SIZE     0x20000ULL
#define N1_GEN3_PORT_SIZE     0x4000ULL
#define N1_GEN3_PHY_DESC_LEN  0x1000ULL
#define N1_GEN3_BAR_SIZE      0x600000ULL
#define N1_GEN3_PORT_LTSSMCTL 0x80
#define N1_GEN3_PORT_PIPE_STS 0xa8
#define N1_GEN3_PORT_LINKSTS  0x208
#define N1_GEN3_PORT_APPCLK   0x800
#define N1_GEN3_PORT_STATUS   0x804
#define N1_GEN3_PORT_PERST    0x82c
#define N1_GEN3_DBI_RO_WR     0x8bc
#define N1_GEN3_DART_PARAMS3  0x2a2a0300U
#define N1_GEN3_GPIO_FOURCC   0x4750494fU /* "OIPG" */

struct n1_gen3_hw {
    u64 ecam;
    u64 ctrl;
    u64 dart;
    u64 port;
    u64 phy;
    u64 pad;
    u64 bar;
};

static struct n1_gen3_hw n1_gen3_hw;
static bool n1_gen3_attempted;
static unsigned n1_gen3_relinks;
static unsigned n1_gen3_relink_fails; /* in a row, bounded like n1_relink_fails */
static DECLARE_SPINLOCK(n1_gen3_tlbi_lock);

static int n1_gen3_reg_get(const char *path, int index, u64 min_size, u64 *base_out)
{
    int offsets[8];
    u64 address = 0, size = 0;
    if (adt_path_offset_trace(adt, path, offsets) < 0 ||
        adt_get_reg(adt, offsets, "reg", index, &address, &size) < 0 || !address || size < min_size)
        return -1;
    *base_out = address;
    return 0;
}

static int n1_gen3_discover(struct n1_gen3_hw *hw)
{
    memset(hw, 0, sizeof(*hw));
    int chosen = adt_path_offset(adt, "/chosen");
    int apcie = adt_path_offset(adt, N1_GEN3_APCIE);
    int bridge = adt_path_offset(adt, N1_GEN3_APCIE_PORT);
    int dart = adt_path_offset(adt, N1_GEN3_DART_PATH);
    int arm_io = adt_path_offset(adt, "/arm-io");
    u32 val = 0;

    if (chosen < 0 || apcie < 0 || bridge < 0 || dart < 0 || arm_io < 0)
        return -1;
    if (n1_property(chosen, "chip-id", &val, 1) || val != chip_id ||
        n1_property(chosen, "board-id", &val, 1) || val != board_id ||
        !adt_is_compatible(adt, apcie, "apcie,t8152") || !adt_is_compatible(adt, dart, "dart,gen3"))
        return -1;

    if (n1_gen3_reg_get(N1_GEN3_APCIE, 0, N1_GEN3_ECAM_SIZE, &hw->ecam) ||
        n1_gen3_reg_get(N1_GEN3_APCIE, 10, N1_GEN3_PORT_SIZE, &hw->port) ||
        n1_gen3_reg_get(N1_GEN3_APCIE, 12, N1_GEN3_PHY_DESC_LEN, &hw->phy) ||
        n1_gen3_reg_get(N1_GEN3_DART_PATH, 0, N1_GEN3_DART_SIZE, &hw->dart)) {
        printf("Windows N1 (apcie,t8152): ADT reg discovery failed\n");
        return -1;
    }
    hw->ctrl = hw->ecam + 0x100000ULL;

    /* Resolve PERST# GPIO pin & controller base purely from function-perst phandle. */
    u32 fn[4];
    if (n1_property(bridge, "function-perst", fn, 4) || fn[1] != N1_GEN3_GPIO_FOURCC) {
        printf("Windows N1 (apcie,t8152): function-perst missing or invalid\n");
        return -1;
    }
    bool found_gpio = false;
    int child = arm_io;
    ADT_FOREACH_CHILD(adt, child)
    {
        u32 ph = 0;
        if (n1_property(child, "AAPL,phandle", &ph, 1) || ph != fn[0])
            continue;
        const char *gname = adt_get_name(adt, child);
        if (!gname)
            return -1;
        char gpath[96];
        snprintf(gpath, sizeof(gpath), "/arm-io/%s", gname);
        int goff[8];
        u64 gbase = 0, gsize = 0;
        if (adt_path_offset_trace(adt, gpath, goff) < 0 ||
            adt_get_reg(adt, goff, "reg", 0, &gbase, &gsize) < 0 || !gbase ||
            4ULL * ((u64)fn[2] + 1ULL) > gsize)
            return -1;
        hw->pad = gbase + 4ULL * (u64)fn[2];
        found_gpio = true;
        break;
    }
    if (!found_gpio) {
        printf("Windows N1 (apcie,t8152): function-perst GPIO phandle not found\n");
        return -1;
    }

    u32 len = 0;
    const u8 *ranges = adt_getprop(adt, apcie, "ranges", &len);
    if (!ranges || len % 28)
        return -1;
    unsigned found_bar = 0;
    for (u32 off = 0; off < len; off += 28) {
        if (le32(ranges + off) == 0x02000000 && le64(ranges + off + 4) == 0x80000000ULL &&
            le64(ranges + off + 20) >= N1_GEN3_BAR_SIZE) {
            hw->bar = le64(ranges + off + 12);
            found_bar++;
        }
    }
    return (found_bar == 1 && hw->bar) ? 0 : -1;
}

static int n1_gen3_tlbi_sid(unsigned sid)
{
    int ret;
    spin_lock(&n1_gen3_tlbi_lock);
    ret = dart_gen3_tlbi_adt(N1_GEN3_DART_PATH, 0, (int)sid);
    spin_unlock(&n1_gen3_tlbi_lock);
    return ret;
}

static int n1_gen3_apply_optional_tunables(int bridge, const char *prop, u64 base)
{
    u32 len = 0;
    if (!adt_getprop(adt, bridge, prop, &len) || !len)
        return 0;
    if (tunables_apply_local_addr(N1_GEN3_APCIE_PORT, prop, base) < 0) {
        printf("Windows N1 (apcie,t8152): applying %s failed\n", prop);
        return -1;
    }
    return 0;
}

static int n1_gen3_validate_tunables(void)
{
    int bridge = adt_path_offset(adt, N1_GEN3_APCIE_PORT);
    if (bridge < 0)
        return -1;
    if (tunables_validate_local(N1_GEN3_APCIE_PORT, "apcie-config-tunables", 0x8000) ||
        tunables_validate_local(N1_GEN3_APCIE_PORT, "pcie-rc-tunables", 0x1000))
        return -1;

    static const char *const shadows[] = {
        "pcie-rc-gen3-shadow-tunables",
        "pcie-rc-gen4-shadow-tunables",
        "pcie-rc-gen5-shadow-tunables",
    };
    for (unsigned i = 0; i < ARRAY_SIZE(shadows); i++) {
        u32 len = 0;
        if (adt_getprop(adt, bridge, shadows[i], &len) && len &&
            tunables_validate_local(N1_GEN3_APCIE_PORT, shadows[i], 0x1000))
            return -1;
    }
    return 0;
}

static int n1_gen3_gpio_hold(void)
{
    u32 pad;
    return n1_read(n1_gen3_hw.pad, 4, &pad) || (pad & BIT(21)) ||
                   n1_checked(n1_gen3_hw.pad, 4, (pad & ~15U) | 2U, 15U)
               ? -1
               : 0;
}

static int n1_gen3_port_train(bool *port_ready)
{
    int bridge = adt_path_offset(adt, N1_GEN3_APCIE_PORT);
    if (bridge < 0)
        return -1;

    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;

    static const u32 port_reset[][2] = {
        {0x88, 0x110},       {0x148, 0xffffffff}, {0x210, 0xffffffff}, {0x84, 0},
        {0x104, 0xfffffff0}, {0x124, 0x100},      {0x16c, 0},          {0x13c, 0},
        {0x800, 0x100100},   {0x808, 0x1001ff},   {0x82c, 0x10000},    {0x130, 0x208},
        {0x140, 0x10},       {0x144, 0x253770},   {0x834, 0},          {0x83c, 0},
    };
    int ret = -1;
    for (size_t i = 0; i < ARRAY_SIZE(port_reset); i++)
        write32(n1_gen3_hw.port + port_reset[i][0], port_reset[i][1]);
    if (tunables_apply_local_addr(N1_GEN3_APCIE_PORT, "apcie-config-tunables", n1_gen3_hw.port) < 0)
        goto out;
    set32(n1_gen3_hw.port + N1_GEN3_PORT_APPCLK, BIT(0));

    set32(n1_gen3_hw.phy, BIT(0));
    if (poll32(n1_gen3_hw.phy, BIT(2), BIT(2), 100000))
        goto out;
    set32(n1_gen3_hw.phy, BIT(1));
    if (poll32(n1_gen3_hw.phy, BIT(3), BIT(3), 100000))
        goto out;
    clear32(n1_gen3_hw.phy, BIT(4));
    udelay(1000);
    set32(n1_gen3_hw.phy, BIT(9));
    set32(n1_gen3_hw.phy, BIT(10));
    udelay(1000);

    set32(n1_gen3_hw.port + N1_GEN3_PORT_PERST, BIT(0));
    mask32(n1_gen3_hw.pad, 0xf, 0x3);
    if (poll32(n1_gen3_hw.port + N1_GEN3_PORT_PIPE_STS, BIT(0), BIT(0), 100000) ||
        poll32(n1_gen3_hw.port + N1_GEN3_PORT_STATUS, BIT(0), BIT(0), 250000) ||
        poll32(n1_gen3_hw.port + N1_GEN3_PORT_LINKSTS, BIT(2), 0, 500000))
        goto out;

    set32(n1_gen3_hw.ecam + N1_GEN3_DBI_RO_WR, BIT(0));
    if (tunables_apply_local_addr(N1_GEN3_APCIE_PORT, "pcie-rc-tunables", n1_gen3_hw.ecam) < 0 ||
        n1_gen3_apply_optional_tunables(bridge, "pcie-rc-gen3-shadow-tunables", n1_gen3_hw.ecam) <
            0 ||
        n1_gen3_apply_optional_tunables(bridge, "pcie-rc-gen4-shadow-tunables", n1_gen3_hw.ecam) <
            0 ||
        n1_gen3_apply_optional_tunables(bridge, "pcie-rc-gen5-shadow-tunables", n1_gen3_hw.ecam) <
            0) {
        clear32(n1_gen3_hw.ecam + N1_GEN3_DBI_RO_WR, BIT(0));
        goto out;
    }
    clear32(n1_gen3_hw.ecam + N1_GEN3_DBI_RO_WR, BIT(0));

    sysop("dsb sy");
    sysop("isb");
    if (exc_count != before)
        goto out;
    if (port_ready)
        *port_ready = true;

    write32(n1_gen3_hw.port + N1_GEN3_PORT_LTSSMCTL, 1);
    if (poll32(n1_gen3_hw.port + N1_GEN3_PORT_LINKSTS, BIT(0), BIT(0), 1000000))
        goto out;

    write32(n1_gen3_hw.ecam + 0x18, 0x00010100);
    mdelay(100);
    u32 linksts = read32(n1_gen3_hw.port + N1_GEN3_PORT_LINKSTS);
    u32 rc_id = read32(n1_gen3_hw.ecam);
    u32 ep_id = read32(n1_gen3_hw.ctrl);
    printf("Windows N1 (apcie,t8152): link up (0x%x), RC %04x:%04x, EP %04x:%04x\n", linksts,
           rc_id & 0xffff, rc_id >> 16, ep_id & 0xffff, ep_id >> 16);
    sysop("dsb sy");
    sysop("isb");
    if ((linksts & BIT(0)) && exc_count == before)
        ret = 0;
out:
    exc_guard = saved;
    return ret;
}

static int n1_gen3_endpoints_clean(void)
{
    u32 id = 0, command = 0;
    if (n1_read(n1_gen3_hw.ecam, 4, &id) || (id & 0xffffU) != 0x106bU ||
        ((id >> 16) & 0xff00U) != 0x1000U)
        return -1;
    for (unsigned function = 0; function < 3; function++) {
        u64 base = n1_gen3_hw.ctrl + function * 0x1000ULL;
        if (n1_read(base, 4, &id))
            return -1;
        if (function && (id & 0xffffU) == 0xffffU)
            continue;
        if ((!function && id != 0x1900106bU && id != 0x1901106bU) ||
            (function && id != (((0x1901U + function) << 16) | 0x106bU)) ||
            n1_read(base + 4, 2, &command) || (command & 4U))
            return -1;
    }
    return 0;
}

static int n1_gen3_dart_clean(void)
{
    const u32 offsets[] = {0, 8, 12, 0x200, 0x1000, 0x1400};
    u32 v[ARRAY_SIZE(offsets)];
    for (unsigned i = 0; i < ARRAY_SIZE(offsets); i++) {
        if (n1_read(n1_gen3_hw.dart + offsets[i], 4, &v[i]))
            return -1;
    }
    u32 p1 = v[0], p3 = v[1], p4 = v[2], protect = v[3], tcr = v[4], ttbr = v[5];
    u32 sids = p4 & 0x1ffU;
    if (((p1 >> 24) & 15U) != 14U || p3 != N1_GEN3_DART_PARAMS3 || !sids || sids > 256U ||
        (protect & 1U) || tcr || ttbr)
        return -1;
    return 0;
}

static int n1_gen3_dart_acquire(bool allow_stale_ttbr)
{
    u32 p1, p3, p4, protect;
    if (n1_read(n1_gen3_hw.dart, 4, &p1) || n1_read(n1_gen3_hw.dart + 8, 4, &p3) ||
        n1_read(n1_gen3_hw.dart + 12, 4, &p4) || n1_read(n1_gen3_hw.dart + 0x200, 4, &protect))
        return -1;
    u32 sids = p4 & 0x1ffU;
    if (((p1 >> 24) & 15U) != 14U || p3 != N1_GEN3_DART_PARAMS3 || !sids || sids > 256U ||
        (protect & 1U))
        return -1;

    for (unsigned sid = 0; sid < sids; sid++) {
        u32 tcr, ttbr;
        if (n1_read(n1_gen3_hw.dart + 0x1000 + 4 * sid, 4, &tcr) ||
            n1_read(n1_gen3_hw.dart + 0x1400 + 4 * sid, 4, &ttbr))
            return -1;
        if (tcr > 1U || (!allow_stale_ttbr && (ttbr & 1U)))
            return -1;
    }
    for (unsigned sid = 0; sid < sids; sid++) {
        if (n1_checked(n1_gen3_hw.dart + 0x1000 + 4 * sid, 4, 0, ~0U) ||
            n1_checked(n1_gen3_hw.dart + 0x1400 + 4 * sid, 4, 0, ~0U))
            return -1;
    }
    if (n1_write(n1_gen3_hw.dart + 0xc00, 4, ~0U))
        return -1;

    u32 pending;
    if (n1_read(n1_gen3_hw.dart + 0x4000, 4, &pending))
        return -1;
    if (pending && n1_write(n1_gen3_hw.dart + 0x4000, 4, pending))
        return -1;
    if (n1_read(n1_gen3_hw.dart + 0x4000, 4, &pending) || pending)
        return -1;
    if (n1_checked(n1_gen3_hw.dart + 0x104, 4, 0, ~0U))
        return -1;

    for (unsigned sid = 0; sid < sids; sid++) {
        if (n1_gen3_tlbi_sid(sid) < 0)
            return -1;
    }

    for (unsigned sid = 0; sid < sids; sid++) {
        u32 tcr, ttbr;
        if (n1_read(n1_gen3_hw.dart + 0x1000 + 4 * sid, 4, &tcr) ||
            n1_read(n1_gen3_hw.dart + 0x1400 + 4 * sid, 4, &ttbr) || tcr || ttbr)
            return -1;
    }
    return 0;
}

static int n1_gen3_assign_control(void)
{
    u32 old, high = 0, mask = 0, high_mask = ~0U;
    if (n1_checked(n1_gen3_hw.ctrl + 4, 2, 0, 7) || n1_read(n1_gen3_hw.ctrl + 0x10, 4, &old))
        return -1;
    u32 memory_type = old & 6U;
    if ((old & 1U) || (memory_type != 0 && memory_type != 4U))
        return -1;
    bool wide = (old & 6U) == 4U;
    if ((wide && n1_read(n1_gen3_hw.ctrl + 0x14, 4, &high)) ||
        n1_write(n1_gen3_hw.ctrl + 0x10, 4, ~0U) ||
        (wide && n1_write(n1_gen3_hw.ctrl + 0x14, 4, ~0U)))
        return -1;
    int res = n1_read(n1_gen3_hw.ctrl + 0x10, 4, &mask) ||
              (wide && n1_read(n1_gen3_hw.ctrl + 0x14, 4, &high_mask));
    if (n1_write(n1_gen3_hw.ctrl + 0x10, 4, old) ||
        (wide && n1_write(n1_gen3_hw.ctrl + 0x14, 4, high)))
        return -1;
    u32 size = ~(mask & ~15U) + 1U;
    if (res || high_mask != ~0U || (mask & 15U) != (old & 15U) || !size || (size & (size - 1U)) ||
        size < 0x10000U || size > 0x200000U)
        return -1;
    return n1_checked(n1_gen3_hw.ecam + 0x18, 4, 0x00010100U, 0x00ffffffU) ||
                   n1_checked(n1_gen3_hw.ecam + 0x20, 4, 0x80508000U, 0xfff0fff0U) ||
                   n1_checked(n1_gen3_hw.ecam + 0x24, 4, 0x0000fff0U, 0xfff0fff0U) ||
                   n1_checked(n1_gen3_hw.ecam + 4, 2, 2U, 7U) ||
                   n1_checked(n1_gen3_hw.ctrl + 0x10, 4, 0x80000000U | (old & 15U), ~0U) ||
                   (wide && n1_checked(n1_gen3_hw.ctrl + 0x14, 4, 0, ~0U)) ||
                   n1_checked(n1_gen3_hw.ctrl + 4, 2, 2U, 7U)
               ? -1
               : 0;
}

static int n1_gen3_hold(void)
{
    u32 pad, value;
    int failed = 0;
    if (n1_read(n1_gen3_hw.pad, 4, &pad) || (pad & BIT(21)))
        return -1;
    if (n1_read(n1_gen3_hw.port + 0x800, 4, &value) ||
        n1_write(n1_gen3_hw.port + 0x800, 4, value | 0x100U))
        failed = 1;
    if (n1_write(n1_gen3_hw.port + 0x88, 4, 0x11U))
        failed = 1;
    (void)n1_poll(n1_gen3_hw.port + 0x88, 1, 0, 500000);
    if (n1_write(n1_gen3_hw.ecam + 4, 2, 0) || n1_write(n1_gen3_hw.ecam + 0x18, 4, 0))
        failed = 1;
    if (n1_read(n1_gen3_hw.phy, 4, &value) || n1_write(n1_gen3_hw.phy, 4, value & ~0x80000000U))
        failed = 1;
    if (n1_checked(n1_gen3_hw.pad, 4, (pad & ~15U) | 2U, 15U))
        failed = 1;
    if (n1_poll(n1_gen3_hw.port + 0x804, 4, 0, 50000) ||
        n1_poll(n1_gen3_hw.port + 0x820, 0x1ff, 0, 100000) ||
        n1_read(n1_gen3_hw.port + 0x13c, 4, &value) ||
        n1_write(n1_gen3_hw.port + 0x13c, 4, value | 0x100U) ||
        n1_poll(n1_gen3_hw.ecam + 0x728, 0x3f, 0x14, 200000) ||
        n1_poll(n1_gen3_hw.port + 0x208, 0x1001, 0, 200000))
        failed = 1;
    return failed ? -1 : 0;
}

static int n1_gen3_prepare(void *descriptor, size_t size)
{
    if (!descriptor || size != HV_WINDOWS_N1_DESCRIPTOR_SIZE) {
        printf("Windows N1 (apcie,t8152): descriptor buffer/size rejected\n");
        return -1;
    }
    memset(descriptor, 0, size);
    if (!hv_windows_can_prepare_device()) {
        printf("Windows N1 (apcie,t8152): Windows lifecycle rejected before admission\n");
        return -1;
    }
    if (n1_gen3_attempted) {
        printf("Windows N1 (apcie,t8152): repeated attempt rejected\n");
        return -1;
    }
    if (n1_gen3_discover(&n1_gen3_hw) || n1_gen3_validate_tunables()) {
        printf("Windows N1 (apcie,t8152): ADT identity or tunables rejected\n");
        return -1;
    }
    n1_gen3_attempted = true;

    bool port_ready = false;
    u32 rom_stage = 0;
    const char *phase = "GPIO clamp";
    if (n1_gen3_gpio_hold())
        goto fail;

    phase = "t8152_pcie_prep";
    if (t8152_pcie_prep())
        goto fail;

    phase = "t8152_n1_power";
    if (t8152_n1_power())
        goto fail;
    mdelay(100);

    phase = "port/LTSSM training";
    if (n1_gen3_port_train(&port_ready))
        goto fail;

    phase = "initial endpoint BME";
    if (n1_gen3_endpoints_clean())
        goto fail;

    phase = "Gen3 DART acquire";
    if (n1_gen3_dart_acquire(false))
        goto fail;

    phase = "DART before BAR";
    if (n1_gen3_dart_clean())
        goto fail;

    phase = "control BAR assign";
    if (n1_gen3_assign_control())
        goto fail;

    phase = "DART after BAR";
    if (n1_gen3_dart_clean())
        goto fail;

    phase = "final endpoint BME";
    if (n1_gen3_endpoints_clean())
        goto fail;

    phase = "control ROM";
    if (n1_read(n1_gen3_hw.bar + 0x8000, 4, &rom_stage) || rom_stage != 0)
        goto fail;

    const u64 resources[6][2] = {
        {n1_gen3_hw.ecam, N1_GEN3_ECAM_SIZE},
        {n1_gen3_hw.dart, N1_GEN3_DART_SIZE},
        {n1_gen3_hw.port, N1_GEN3_PORT_SIZE},
        {n1_gen3_hw.phy, N1_GEN3_PHY_DESC_LEN},
        {n1_gen3_hw.pad, 4ULL},
        {n1_gen3_hw.bar, N1_GEN3_BAR_SIZE},
    };
    u8 *out = descriptor;
    put_le(out, 0x4831574eU, 4); /* "NW1H" */
    put_le(out + 4, 1U, 2);
    put_le(out + 6, size, 2);
    put_le(out + 8, 7U, 4);
    put_le(out + 12, chip_id, 4);
    put_le(out + 16, board_id, 4);
    put_le(out + 20, 0x32354776U, 4);
    for (unsigned i = 0; i < 3; i++)
        put_le(out + 24 + i * 2, 0x100U + i, 2);
    for (unsigned i = 0; i < 6; i++) {
        put_le(out + 32 + i * 16, resources[i][0], 8);
        put_le(out + 40 + i * 16, resources[i][1], 8);
    }
    n1_gen3_prepared = true;
    printf("Windows N1 (apcie,t8152): NW1H v1 ready; cold ROM, Gen3 DART SID0 clean\n");
    return 0;

fail:
    printf("Windows N1 (apcie,t8152): failure at %s (port_ready=%d)\n", phase, port_ready);
    if (!port_ready) {
        if (n1_gen3_gpio_hold()) {
            printf("Windows N1 (apcie,t8152): GPIO PERST clamp failed; quarantining\n");
            return -2;
        }
        return -1;
    }
    if (n1_gen3_hold()) {
        printf("Windows N1 (apcie,t8152): cannot prove PERST/link drain; quarantining\n");
        return -2;
    }
    return -1;
}

static bool n1_gen3_census_address(u64 address)
{
    const u64 addresses[] = {
        n1_gen3_hw.port + 0x208,  n1_gen3_hw.ecam,          n1_gen3_hw.ctrl,
        n1_gen3_hw.ctrl + 4,      n1_gen3_hw.ctrl + 0x10,   n1_gen3_hw.ctrl + 0x14,
        n1_gen3_hw.ctrl + 0x1000, n1_gen3_hw.ctrl + 0x1004, n1_gen3_hw.ctrl + 0x2000,
        n1_gen3_hw.ctrl + 0x2004, n1_gen3_hw.bar + 0x8000,  n1_gen3_hw.dart,
        n1_gen3_hw.dart + 8,      n1_gen3_hw.dart + 0xc,    n1_gen3_hw.dart + 0x200,
        n1_gen3_hw.dart + 0x1000, n1_gen3_hw.dart + 0x1400,
    };
    for (unsigned i = 0; i < ARRAY_SIZE(addresses); ++i)
        if (address == addresses[i])
            return true;
    return false;
}

static bool n1_gen3_census_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_N1_READ_CALL)
        return false;

    int status = HV_WINDOWS_N1_READ_UNAVAILABLE;
    u32 value = 0;
    if (!n1_gen3_prepared || smp_id() != boot_cpu_idx || exc_guard != GUARD_OFF ||
        (mrs(DAIF) & BIT(8)) || (mrs(ISR_EL1) & BIT(8)))
        goto out;
    status = HV_WINDOWS_N1_READ_INVALID;
    if (regs[1] == HV_WINDOWS_N1_CAPS_ADDRESS && regs[2] == HV_WINDOWS_N1_READ_VERSION &&
        !regs[3]) {
        status = HV_WINDOWS_N1_READ_OK;
        value = HV_WINDOWS_N1_CAP_RELINK | HV_WINDOWS_N1_CAP_TLBI;
        goto out;
    }
    if (regs[2] != HV_WINDOWS_N1_READ_VERSION || regs[3] || !n1_gen3_census_address(regs[1]))
        goto out;
    status = n1_read(regs[1], 4, &value) ? HV_WINDOWS_N1_READ_FAULT : HV_WINDOWS_N1_READ_OK;
out:
    regs[0] = HV_WINDOWS_N1_READ_ACK;
    regs[1] = (u64)(long long)status;
    regs[2] = status == HV_WINDOWS_N1_READ_OK ? value : 0;
    regs[3] = HV_WINDOWS_N1_READ_VERSION;
    return true;
}

static int n1_gen3_relink(u32 *detail)
{
    u32 value = 0;
    bool port_ready = false;
    if (n1_gen3_relink_fails >= N1_RELINK_MAX_FAILS) {
        *detail = n1_gen3_relink_fails;
        return HV_WINDOWS_N1_RELINK_EXHAUSTED;
    }
    n1_gen3_relinks++;
    printf("Windows N1 (apcie,t8152): guest relink %u requested; clamping PERST + SMC reset\n",
           n1_gen3_relinks);
    *detail = 1;
    if (n1_gen3_gpio_hold())
        goto fail;
    mdelay(20);
    if (smc_adt_function_reset_keep_awake(N1_GEN3_APCIE_PORT, 50))
        goto fail;
    mdelay(100);
    *detail = 2;
    if (n1_gen3_port_train(&port_ready))
        goto fail;
    *detail = 3;
    if (n1_gen3_endpoints_clean())
        goto fail;
    if (n1_gen3_dart_clean()) {
        if (n1_gen3_dart_acquire(true) || n1_gen3_dart_clean())
            goto fail;
    }
    *detail = 4;
    if (n1_gen3_assign_control())
        goto fail;
    *detail = 5;
    if (n1_gen3_dart_clean() || n1_gen3_endpoints_clean())
        goto fail;
    *detail = 6;
    if (n1_read(n1_gen3_hw.bar + 0x8000, 4, &value) || value != 0)
        goto fail;
    n1_gen3_relink_fails = 0;
    *detail = n1_gen3_relinks;
    printf("Windows N1 (apcie,t8152): guest relink %u complete\n", n1_gen3_relinks);
    return HV_WINDOWS_N1_RELINK_OK;
fail:
    n1_gen3_relink_fails++;
    printf("Windows N1 (apcie,t8152): guest relink %u failed at phase %u (port_ready=%d)\n",
           n1_gen3_relinks, *detail, port_ready);
    (void)n1_gen3_gpio_hold();
    return HV_WINDOWS_N1_RELINK_FAILED;
}

static bool n1_gen3_relink_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_N1_RELINK_CALL)
        return false;
    int status = HV_WINDOWS_N1_RELINK_UNAVAILABLE;
    u32 detail = 0;
    if (!n1_gen3_prepared || smp_id() != boot_cpu_idx || exc_guard != GUARD_OFF ||
        (mrs(DAIF) & BIT(8)) || (mrs(ISR_EL1) & BIT(8)))
        goto out;
    status = HV_WINDOWS_N1_RELINK_INVALID;
    if (regs[1] || regs[2] != HV_WINDOWS_N1_RELINK_VERSION || regs[3])
        goto out;
    status = n1_gen3_relink(&detail);
out:
    regs[0] = HV_WINDOWS_N1_RELINK_ACK;
    regs[1] = (u64)(long long)status;
    regs[2] = detail;
    regs[3] = HV_WINDOWS_N1_RELINK_VERSION;
    return true;
}

static bool n1_gen3_tlbi_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_N1_TLBI_CALL)
        return false;
    int status = HV_WINDOWS_N1_TLBI_UNAVAILABLE;
    if (!n1_gen3_prepared || smp_id() != boot_cpu_idx)
        goto out;
    status = HV_WINDOWS_N1_TLBI_INVALID;
    if (regs[1] != 0 || regs[2] != HV_WINDOWS_N1_TLBI_VERSION || regs[3] != 0)
        goto out;
    status = n1_gen3_tlbi_sid(0) == 0 ? HV_WINDOWS_N1_TLBI_OK : HV_WINDOWS_N1_TLBI_FAILED;
out:
    regs[0] = HV_WINDOWS_N1_TLBI_ACK;
    regs[1] = (u64)(long long)status;
    regs[2] = 0;
    regs[3] = HV_WINDOWS_N1_TLBI_VERSION;
    return true;
}
#endif
