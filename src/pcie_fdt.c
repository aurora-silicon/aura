/* SPDX-License-Identifier: GPL-2.0-only OR MIT */

#include "pcie.h"
#include "adt.h"
#include "dart.h"
#include "malloc.h"
#include "smc.h"
#include "utils.h"

#include "libfdt/libfdt.h"

/* /amfm/function-reg_on pKW4 template. Its firmware bit meaning is opaque. */
#define SMC_RADIO_REG_ON_TEMPLATE BIT(23)

static bool pcie_fdt_node_enabled(void *dt, int node)
{
    const char *status = fdt_getprop(dt, node, "status", NULL);

    return !status || !strcmp(status, "okay") || !strcmp(status, "ok");
}

/* Whether node and every node above it are enabled: Linux makes no device below a disabled bus. */
static bool pcie_fdt_node_populated(void *dt, int node)
{
    while (node >= 0 && pcie_fdt_node_enabled(dt, node))
        node = fdt_parent_offset(dt, node);
    return node == -FDT_ERR_NOTFOUND;
}

/*
 * A failed handoff disables the whole built-in host. Check what is physically
 * attached even if the OS tree omits a port or marks it disabled. The radio
 * occupies one bridge, optionally alongside a separate SD reader. In
 * particular, never claim a host shared with Ethernet.
 */
bool pcie_radio_board_fdt(void *dt)
{
    int host = fdt_node_offset_by_compatible(dt, -1, "apple,t8132-pcie");
    if (host < 0 || !pcie_fdt_node_populated(dt, host) ||
        fdt_node_offset_by_compatible(dt, host, "apple,t8132-pcie") != -FDT_ERR_NOTFOUND)
        return false;

    int apcie = adt_path_offset(adt, "/arm-io/apcie");
    int bridge = adt_path_offset(adt, "/arm-io/apcie/pci-bridge0");
    if (apcie < 0 || bridge < 0 || adt_get_child_count(adt, bridge) != 2 ||
        adt_path_offset(adt, "/arm-io/apcie/pci-bridge0/wlan") < 0 ||
        adt_path_offset(adt, "/arm-io/apcie/pci-bridge0/bluetooth-pcie") < 0)
        return false;

    int ports = adt_get_child_count(adt, apcie);
    if (ports == 2) {
        int sd = adt_path_offset(adt, "/arm-io/apcie/pci-bridge2");
        if (sd < 0 || adt_get_child_count(adt, sd) != 1 ||
            adt_path_offset(adt, "/arm-io/apcie/pci-bridge2/pcie-sdreader") < 0)
            return false;
    } else if (ports != 1) {
        return false;
    }

    /* Qualify the topology separately from the rail and stream checks below:
     * a broken mapping on an optional host must still take the failure path. */
    bool radio = false, reader = false;
    int port;
    fdt_for_each_subnode(port, dt, host)
    {
        if (!pcie_fdt_node_enabled(dt, port))
            continue;
        bool wifi = false, bt = false, sd = false;
        int ep;
        fdt_for_each_subnode(ep, dt, port)
        {
            if (!pcie_fdt_node_enabled(dt, ep))
                continue;
            if (!wifi && !fdt_node_check_compatible(dt, ep, "pci14e4,4434"))
                wifi = true;
            else if (!bt && !fdt_node_check_compatible(dt, ep, "pci14e4,5f72"))
                bt = true;
            else if (!sd && !fdt_node_check_compatible(dt, ep, "pci17a0,9755"))
                sd = true;
            else
                return false;
        }
        if (ep != -FDT_ERR_NOTFOUND)
            return false;
        if (sd && !wifi && !bt && !reader && ports == 2)
            reader = true;
        else if ((wifi || bt) && !sd && !radio)
            radio = true;
        else
            return false;
    }
    return port == -FDT_ERR_NOTFOUND && radio;
}

static int pcie_fdt_endpoint_rid(void *dt, int endpoint, u32 *rid)
{
    int len;
    const fdt32_t *reg = fdt_getprop(dt, endpoint, "reg", &len);
    if (!reg || len <= 0 || len % (5 * sizeof(*reg)))
        return -1;

    *rid = (fdt32_ld(reg) >> 8) & 0xffff;
    return 0;
}

static int pcie_fdt_map_rid(void *dt, int host, u32 rid, u32 *phandle, u8 *sid)
{
    int len, mask_len;
    u32 mask = ~0U;
    const fdt32_t *map = fdt_getprop(dt, host, "iommu-map", &len);
    const fdt32_t *mask_prop = fdt_getprop(dt, host, "iommu-map-mask", &mask_len);

    if (!map || len < 4 * (int)sizeof(*map) || len % (4 * sizeof(*map)))
        return -1;
    if (mask_prop) {
        if (mask_len != (int)sizeof(*mask_prop))
            return -1;
        mask = fdt32_ld(mask_prop);
    } else if (mask_len != -FDT_ERR_NOTFOUND) {
        return -1;
    }
    rid &= mask;

    int cells = len / sizeof(*map);
    for (int pos = 0; pos < cells;) {
        if (cells - pos < 4)
            return -1;

        u32 rid_base = fdt32_ld(&map[pos]);
        if (rid_base & ~mask)
            return -1;
        u32 provider_phandle = fdt32_ld(&map[pos + 1]);
        int provider = fdt_node_offset_by_phandle(dt, provider_phandle);
        if (provider < 0)
            return -1;

        int iommu_len;
        const fdt32_t *iommu_cells = fdt_getprop(dt, provider, "#iommu-cells", &iommu_len);
        if (!iommu_cells || iommu_len != (int)sizeof(*iommu_cells) || fdt32_ld(iommu_cells) != 1)
            return -1;

        u32 sid_base = fdt32_ld(&map[pos + 2]);
        u32 count = fdt32_ld(&map[pos + 3]);
        if (count && rid >= rid_base && rid - rid_base < count) {
            u32 offset = rid - rid_base;
            /* Bound each term before adding; a wrapped sum can look valid. */
            if (sid_base > 0xff || offset > 0xff - sid_base)
                return -1;
            *phandle = provider_phandle;
            *sid = sid_base + offset;
            return 0;
        }

        pos += 4;
    }

    return -1;
}

static int pcie_fdt_resolve_iommu(void *dt, int host, int port, u32 *phandle, u8 *sid)
{
    /* One function identifies the port for the legacy pwren binding. */
    int ep;
    fdt_for_each_subnode(ep, dt, port)
    {
        u32 rid;
        if (!pcie_fdt_node_enabled(dt, ep))
            continue;
        if (pcie_fdt_endpoint_rid(dt, ep, &rid))
            return -1;
        return pcie_fdt_map_rid(dt, host, rid, phandle, sid);
    }
    return -1;
}

/*
 * Trees that list the radio's ordinary streams in apple,managed-sids leave them
 * to the OS, which adopts them only while they are inactive; the radio's
 * boot-time DMA goes through the DART's static SID16 bypass role instead
 * (bindings: apple,pcie.yaml and apple,dart.yaml). Older trees map the endpoint
 * to SID16 directly. Either way SID16 is the stream to bypass, and a mapped
 * stream outside the managed list is refused.
 */
#define PCIE_STATIC_BYPASS_SID 16

static int pcie_fdt_bypass_sid(void *dt, int host, u8 sid, u8 *bypass)
{
    int len;
    const fdt32_t *managed = fdt_getprop(dt, host, "apple,managed-sids", &len);

    if (!managed) {
        *bypass = sid;
        return len == -FDT_ERR_NOTFOUND ? 0 : -1;
    }
    if (len <= 0 || len % (int)sizeof(*managed))
        return -1;

    /* Admit the whole list before using it: a bad cell anywhere refuses it. */
    bool member = false;
    for (int i = 0; i < len / (int)sizeof(*managed); i++) {
        u32 managed_sid = fdt32_ld(&managed[i]);

        if (managed_sid == PCIE_STATIC_BYPASS_SID || managed_sid > 0xff)
            return -1;
        if (managed_sid == sid)
            member = true;
    }
    if (!member)
        return -1;
    *bypass = PCIE_STATIC_BYPASS_SID;
    return 0;
}

/*
 * A port of a host that carries the managed radio contract, whose own DART
 * does not: an ordinary port the OS brings up by itself, like the J604's SD
 * card reader on dart-apcie2 (bindings: the radio DART and the PCI host both
 * describe the managed streams). Its rail and DART are not the radio's and
 * stay the OS's: no rail action, no bypass. A port whose mapping cannot be
 * resolved is not treated as ordinary.
 */
static bool pcie_fdt_ordinary_port(void *dt, int host, int port)
{
    u32 phandle;
    u8 sid;

    if (!fdt_getprop(dt, host, "apple,managed-sids", NULL) ||
        pcie_fdt_resolve_iommu(dt, host, port, &phandle, &sid))
        return false;

    int dart = fdt_node_offset_by_phandle(dt, phandle);
    return dart >= 0 && !fdt_getprop(dt, dart, "apple,managed-sids", NULL);
}

static bool pcie_fdt_t8132_port(void *dt, int host, int port, u32 *phandle, u8 *bypass)
{
    u8 sid;

    if (pcie_fdt_resolve_iommu(dt, host, port, phandle, &sid) ||
        pcie_fdt_bypass_sid(dt, host, sid, bypass))
        return false;

    int dart = fdt_node_offset_by_phandle(dt, *phandle);
    return dart >= 0 && !fdt_node_check_compatible(dt, dart, "apple,t8132-dart");
}

static u8 pcie_hex_digit(u32 value)
{
    return value < 10 ? '0' + value : 'a' + value - 10;
}

/* Only the upper-case gP13 action has a qualified template. */
static int pcie_fdt_radio_gpio(void *dt, const fdt32_t *spec, int len)
{
    if (!spec || len != 3 * (int)sizeof(*spec) || fdt32_ld(spec + 1) != 0x13 || fdt32_ld(spec + 2))
        return -1;
    int gpio = fdt_node_offset_by_phandle(dt, fdt32_ld(spec));
    if (gpio < 0 || fdt_node_check_compatible(dt, gpio, "apple,smc-gpio"))
        return -1;
    return gpio;
}

static bool pcie_fdt_radio_sids(void *dt, int node)
{
    int len;
    const fdt32_t *ids = fdt_getprop(dt, node, "apple,managed-sids", &len);
    return ids && len == 2 * sizeof(*ids) && fdt32_ld(ids) == 1 && fdt32_ld(ids + 1) == 2;
}

/* Linux checks both functions and the idle streams before switching on this supply.
 * Qualify the fixed regulator without opening an SMC session or driving its GPIO. */
static bool pcie_fdt_cold_radio(void *dt, int host, int port, u32 *phandle)
{
    int len;
    const fdt32_t *supply = fdt_getprop(dt, port, "vpcie3v3-supply", &len);
    if (!supply || len != sizeof(*supply))
        return false;
    int reg = fdt_node_offset_by_phandle(dt, fdt32_ld(supply));
    if (reg < 0 || !pcie_fdt_node_populated(dt, reg) ||
        fdt_node_check_compatible(dt, reg, "regulator-fixed") ||
        !fdt_getprop(dt, reg, "enable-active-high", NULL))
        return false;
    const fdt32_t *spec = fdt_getprop(dt, reg, "gpio", &len);
    int gpio = pcie_fdt_radio_gpio(dt, spec, len);
    if (gpio < 0 || !pcie_fdt_node_populated(dt, gpio))
        return false;
    const fdt32_t *cells = fdt_getprop(dt, gpio, "#gpio-cells", &len);
    if (!cells || len != sizeof(*cells) || fdt32_ld(cells) != 2)
        return false;

    /* The managed radio occupies 01:00.0 and 01:00.1 on the same DART. */
    const fdt32_t *mask = fdt_getprop(dt, host, "iommu-map-mask", &len);
    if (!mask || len != sizeof(*mask) || fdt32_ld(mask) != 0xffff || !pcie_fdt_radio_sids(dt, host))
        return false;
    int ep;
    u32 functions = 0;
    *phandle = 0;
    fdt_for_each_subnode(ep, dt, port)
    {
        if (!pcie_fdt_node_enabled(dt, ep))
            continue;
        u32 rid, provider;
        u8 sid;
        /* pcie_radio_board_fdt() already rejects duplicate or mixed endpoints. */
        u32 fn = !fdt_node_check_compatible(dt, ep, "pci14e4,5f72");
        if (pcie_fdt_endpoint_rid(dt, ep, &rid) || rid != 0x100 + fn ||
            pcie_fdt_map_rid(dt, host, rid, &provider, &sid) || sid != fn + 1 ||
            (*phandle && provider != *phandle))
            return false;
        *phandle = provider;
        functions |= BIT(fn);
    }
    if (functions != (BIT(0) | BIT(1)))
        return false;

    int dart = fdt_node_offset_by_phandle(dt, *phandle);
    return dart >= 0 && pcie_fdt_node_populated(dt, dart) &&
           !fdt_node_check_compatible(dt, dart, "apple,t8132-dart") &&
           pcie_fdt_radio_sids(dt, dart);
}

static int pcie_fdt_enable_pwren(void *dt, int port)
{
    int len;
    const fdt32_t *pwren = fdt_getprop(dt, port, "pwren-gpios", &len);
    if (!pwren)
        return 0;
    if (pcie_fdt_radio_gpio(dt, pwren, len) < 0) {
        printf("pcie: invalid pwren-gpios on %s\n", fdt_get_name(dt, port, NULL));
        return -1;
    }

    u32 key = 0x67500000; /* gP00 */
    u32 line = fdt32_ld(&pwren[1]);
    key |= (u32)pcie_hex_digit(line >> 4) << 8;
    key |= pcie_hex_digit(line & 0xf);

    smc_dev_t *smc = smc_init();
    if (!smc)
        return -1;

    int ret = smc_write_u32(smc, key, SMC_RADIO_REG_ON_TEMPLATE | 1);
    smc_shutdown(smc);
    /* Firmware refusal is positive; do not count it as a prepared rail. */
    if (ret)
        return -1;

    printf("pcie: enabled described rail %c%c%02x for %s\n", key >> 24, key >> 16, line,
           fdt_get_name(dt, port, NULL));
    return 1;
}

int pcie_prepare_fdt(void *dt)
{
    int host = -1;
    int prepared = 0;

    if (!pcie_radio_board_fdt(dt))
        return 0;

    while ((host = fdt_node_offset_by_compatible(dt, host, "apple,t8132-pcie")) >= 0) {
        if (!pcie_fdt_node_enabled(dt, host))
            continue;

        int port;
        fdt_for_each_subnode(port, dt, host)
        {
            u32 phandle;
            u8 sid;

            if (!pcie_fdt_node_enabled(dt, port) || !fdt_getprop(dt, port, "pwren-gpios", NULL))
                continue;
            if (pcie_fdt_ordinary_port(dt, host, port)) {
                printf("pcie: %s is an ordinary port; its rail stays the OS's\n",
                       fdt_get_name(dt, port, NULL));
                continue;
            }
            if (!pcie_fdt_t8132_port(dt, host, port, &phandle, &sid))
                continue;

            int ret = pcie_fdt_enable_pwren(dt, port);
            if (ret < 0)
                return -1;
            prepared += ret;
        }
    }

    return prepared;
}

int pcie_handoff_fdt(void *dt)
{
    int host = -1;
    int prepared = 0;

    if (!pcie_radio_board_fdt(dt))
        return 0;

    while ((host = fdt_node_offset_by_compatible(dt, host, "apple,t8132-pcie")) >= 0) {
        if (!pcie_fdt_node_enabled(dt, host))
            continue;

        int port;
        fdt_for_each_subnode(port, dt, host)
        {
            u32 phandle;
            u8 sid;

            if (!pcie_fdt_node_enabled(dt, port))
                continue;
            if (!fdt_getprop(dt, port, "pwren-gpios", NULL)) {
                if (!pcie_fdt_cold_radio(dt, host, port, &phandle))
                    continue;
                sid = PCIE_STATIC_BYPASS_SID;
            } else if (pcie_fdt_ordinary_port(dt, host, port)) {
                continue;
            } else if (!pcie_fdt_t8132_port(dt, host, port, &phandle, &sid)) {
                printf("pcie: cannot resolve IOMMU mapping for described port %s\n",
                       fdt_get_name(dt, port, NULL));
                return -1;
            }
            if (dart_set_bypass_fdt(dt, phandle, sid))
                return -1;

            /* Keep the GPIO binding: Linux owns the endpoint rail after
             * adoption and may need to power-cycle the device later. */

            printf("pcie: resolved %s through DART phandle %u stream %u\n",
                   fdt_get_name(dt, port, NULL), phandle, sid);
            prepared++;
        }
    }

    return prepared;
}

/* The ADT's local tunable format. */
struct pcie_adt_tunable {
    u32 offset;
    u32 size;
    u64 mask;
    u64 value;
} PACKED;

/*
 * Post-M4: what an OS needs to bring the APCIe block ANS runs on back by itself after its power
 * was cycled, as Linux's deep sleep does, which only the ADT has. Each
 * table is <offset mask value> records relative to its /arm-io/apcie window, named as in the DT
 * PCIe node: reg[0] "config", reg[2] "phy-block", reg[3] "phy-ip", reg[4] "axi2af", reg[5]
 * "cio3pll", reg[6] "clkgen" and reg[7] "port0". The port's own come from pci-bridge0, and go on
 * the DT's pci@0,0.
 */
static const struct {
    const char *adt;
    const char *fdt;
    int reg;
    bool port;
} pcie_apcie_tables[] = {
    {"apcie-axi2af-tunables", "apple,tunable-axi2af", 4, false},
    {"apcie-phy-tunables", "apple,tunable-phy", 2, false},
    {"apcie-phy-ip-pll-tunables", "apple,tunable-phy-ip-pll", 3, false},
    {"apcie-phy-ip-auspma-tunables", "apple,tunable-phy-ip-auspma", 3, false},
    {"apcie-cio3pllcore-tunables", "apple,tunable-cio3pll", 5, false},
    {"apcie-pcieclkgen-tunables", "apple,tunable-clkgen", 6, false},
    {"apcie-config-tunables", "apple,tunable-port", 7, true},
    {"pcie-rc-tunables", "apple,tunable-rc", 0, true},
    {"pcie-rc-gen3-shadow-tunables", "apple,tunable-rc-gen3", 0, true},
    {"pcie-rc-gen4-shadow-tunables", "apple,tunable-rc-gen4", 0, true},
};

/* Adding to the host moves its ports, so a port is looked up each time. */
static int pcie_apcie_table_node(void *dt, int host, size_t i, u32 port)
{
    char name[16];

    if (!pcie_apcie_tables[i].port)
        return host;
    snprintf(name, sizeof(name), "pci@%u,0", port);
    return fdt_subnode_offset(dt, host, name);
}

/* One ADT table onto a DT node as <offset mask value> records, whole or not at all. */
static int pcie_adt_table_fdt(void *dt, int node, int adt_node, int *path, const char *adt_name,
                              const char *fdt_name, int reg)
{
    const struct pcie_adt_tunable *t;
    u64 base, size;
    u32 len;

    t = adt_getprop(adt, adt_node, adt_name, &len);
    if (!t || !len || len % sizeof(*t) || adt_get_reg(adt, path, "reg", reg, &base, &size) < 0 ||
        size < 4) {
        printf("FDT: %s missing or malformed\n", adt_name);
        return -1;
    }

    u32 n = len / sizeof(*t);
    fdt32_t *cells = malloc(n * 3 * sizeof(*cells));
    if (!cells)
        return -1;
    for (u32 j = 0; j < n; j++) {
        if (t[j].size != 4 || t[j].offset % 4 || t[j].offset > size - 4 || t[j].mask >> 32 ||
            t[j].value >> 32) {
            printf("FDT: %s record %u unsupported\n", adt_name, j);
            free(cells);
            return -1;
        }
        cells[3 * j] = cpu_to_fdt32(t[j].offset);
        cells[3 * j + 1] = cpu_to_fdt32(t[j].mask);
        cells[3 * j + 2] = cpu_to_fdt32(t[j].value);
    }

    int ret = fdt_setprop(dt, node, fdt_name, cells, n * 3 * sizeof(*cells));
    free(cells);
    if (ret < 0) {
        printf("FDT: couldn't add %s: %s\n", fdt_name, fdt_strerror(ret));
        return -1;
    }
    return n;
}

/*
 * One table, whole or not at all. A port's own window follows the host's
 * windows, one stride of reg entries per port: reg[7] is port 0's.
 */
static int pcie_apcie_table_fdt(void *dt, int host, int adt_node, int *path, size_t i, u32 port,
                                u32 stride)
{
    int node = pcie_apcie_table_node(dt, host, i, port);
    int reg = pcie_apcie_tables[i].reg;

    if (node < 0)
        return -1;
    if (pcie_apcie_tables[i].port && reg)
        reg += port * stride;
    return pcie_adt_table_fdt(dt, node, adt_node, path, pcie_apcie_tables[i].adt,
                              pcie_apcie_tables[i].fdt, reg);
}

/* The DT PCIe host whose "rc" window is the ADT controller's reg[1]. */
static int pcie_apcie_host(void *dt, int *path)
{
    u64 rc;
    int parents[32];
    int depth = -1;

    if (adt_get_reg(adt, path, "reg", 1, &rc, NULL) < 0)
        return -1;
    for (int node = fdt_next_node(dt, -1, &depth); node >= 0 && depth >= 0;
         node = fdt_next_node(dt, node, &depth)) {
        if (depth < (int)ARRAY_SIZE(parents))
            parents[depth] = node;

        int idx = fdt_stringlist_search(dt, node, "reg-names", "rc"), len;
        if (idx < 0)
            continue;
        const fdt32_t *reg = fdt_getprop(dt, node, "reg", &len);
        if (!reg || len < (idx + 1) * 16)
            continue;
        int parent = (depth > 0 && depth <= (int)ARRAY_SIZE(parents)) ? parents[depth - 1]
                                                                      : fdt_parent_offset(dt, node);
        if (parent < 0 || fdt_address_cells(dt, parent) != 2 || fdt_size_cells(dt, parent) != 2)
            continue;
        if (((u64)fdt32_to_cpu(reg[4 * idx]) << 32 | fdt32_to_cpu(reg[4 * idx + 1])) == rc)
            return node;
    }
    return -1;
}

/*
 * Whether a node of the tree that is enabled, and every node above it too, names the DT host of
 * ADT controller path in apple,pcie-host: an OS driver that takes that host's bring-up itself.
 * Linux's T6030 sleep controller names that way the general-purpose host it parks and restores
 * across a sleep, in macOS's order, from its own wake (apple,t6030-sleep.yaml).
 */
bool pcie_os_restores_host_fdt(void *dt, const char *path)
{
    int adt_path[8];

    if (adt_path_offset_trace(adt, path, adt_path) < 0)
        return false;
    int host = pcie_apcie_host(dt, adt_path);
    u32 phandle = host < 0 ? 0 : fdt_get_phandle(dt, host);
    if (!phandle)
        return false;

    fdt32_t cell = cpu_to_fdt32(phandle);
    for (int node = fdt_node_offset_by_prop_value(dt, -1, "apple,pcie-host", &cell, sizeof(cell));
         node >= 0;
         node = fdt_node_offset_by_prop_value(dt, node, "apple,pcie-host", &cell, sizeof(cell)))
        if (pcie_fdt_node_populated(dt, node))
            return true;
    return false;
}

/* The reg entries per port after the host's seven, from the controller's #ports, or 0. */
static u32 pcie_apcie_port_stride(int adt_node, u32 *nports)
{
    const u32 *ports;
    u32 len, entries;

    *nports = 0;
    ports = adt_getprop(adt, adt_node, "#ports", &len);
    if (!ports || len != sizeof(*ports) || !*ports || *ports > 8 ||
        !adt_getprop(adt, adt_node, "reg", &len) || len % 16)
        return 0;
    entries = len / 16;
    if (entries < 7 + 3 * *ports || (entries - 7) % *ports)
        return 0;
    *nports = *ports;
    return (entries - 7) / *ports;
}

/*
 * Another root port's own four tables, from its pci-bridgeN to the DT's pci@N,0: all four or
 * none. A port the ADT or the DT doesn't have publishes nothing; one that fails takes nothing
 * from port 0 or the host.
 */
static int pcie_apcie_port_publish(void *dt, int host, const char *apcie, int *path, u32 port,
                                   u32 stride, u32 nports)
{
    char bridge[32], name[16];
    int adt_bridge, records = 0;

    snprintf(bridge, sizeof(bridge), "%s/pci-bridge%u", apcie, port);
    snprintf(name, sizeof(name), "pci@%u,0", port);
    adt_bridge = adt_path_offset(adt, bridge);
    if (adt_bridge < 0 || fdt_subnode_offset(dt, host, name) < 0)
        return 0;

    for (size_t i = 0; i < ARRAY_SIZE(pcie_apcie_tables); i++) {
        if (!pcie_apcie_tables[i].port)
            continue;
        int n = (stride && port < nports)
                    ? pcie_apcie_table_fdt(dt, host, adt_bridge, path, i, port, stride)
                    : -1;
        if (n < 0) {
            for (size_t j = 0; j < i; j++)
                if (pcie_apcie_tables[j].port)
                    fdt_delprop(dt, pcie_apcie_table_node(dt, host, j, port),
                                pcie_apcie_tables[j].fdt);
            printf("FDT: %s port %u tables left out\n", apcie, port);
            return -1;
        }
        records += n;
    }
    return records;
}

/* 0 on a Mac whose ANS doesn't run on the APCIe block: nothing to publish. */
static int pcie_apcie_tables_publish(void *dt, const char *apcie, u32 *ports)
{
    char bridge[32];
    int path[8], bridge_path[8];
    snprintf(bridge, sizeof(bridge), "%s/pci-bridge0", apcie);
    int adt_node = adt_path_offset_trace(adt, apcie, path);
    int adt_bridge = adt_path_offset_trace(adt, bridge, bridge_path);
    int host = adt_node < 0 ? -1 : pcie_apcie_host(dt, path);
    int records = 0;

    if (adt_bridge < 0 || host < 0 || fdt_subnode_offset(dt, host, "pci@0,0") < 0) {
        printf("FDT: no PCIe host or port in the DT for %s's tables\n", apcie);
        return -1;
    }

    /* Properties added to the host or its port leave the host's offset as it is. */
    for (size_t i = 0; i < ARRAY_SIZE(pcie_apcie_tables); i++) {
        int from = pcie_apcie_tables[i].port ? adt_bridge : adt_node;
        int n = pcie_apcie_table_fdt(dt, host, from, path, i, 0, 0);
        if (n < 0)
            return -1;
        records += n;
    }
    *ports = BIT(0);

    /* Other root ports on the block (e.g. J604's SD reader on port 2) restart after it too. */
    u32 nports;
    u32 stride = pcie_apcie_port_stride(adt_node, &nports);
    for (u32 port = 1; port < 8; port++) {
        int n = pcie_apcie_port_publish(dt, host, apcie, path, port, stride, nports);
        if (n > 0) {
            records += n;
            *ports |= BIT(port);
        }
    }

    return records;
}

/*
 * M3 Pro: the general-purpose host's own APCIe block, which ANS doesn't run on, loses its
 * power in a deep sleep, and Linux's sleep driver brings it back for the GP ports. It programs
 * the same tables this image applies at boot (pcie_init_controller()), from the same ADT
 * windows, so they go on the DT host under the same names as the post-M4 ones. The DT names
 * each window; one that is missing or at another address than the ADT's means a tree this
 * contract doesn't describe, and nothing is published (the driver then refuses a deep sleep).
 * Older ADTs call the CIO3 PLL's table apcie-cio3pllcore-tunables.
 */
struct pcie_gp_table {
    const char *adt;
    const char *adt_alt;
    const char *fdt;
    const char *window;
    int reg;
};

static const struct pcie_gp_table pcie_gp_tables_t6030[] = {
    {"apcie-axi2af-tunables", NULL, "apple,tunable-axi2af", "axi2af", 4},
    {"apcie-cio3pll-tunables", "apcie-cio3pllcore-tunables", "apple,tunable-cio3pll", "cio3pll", 5},
    {"apcie-pcieclkgen-tunables", NULL, "apple,tunable-clkgen", "clkgen", 6},
    {"apcie-phy-tunables", NULL, "apple,tunable-phy", "phy-block", 2},
    {"apcie-phy-ip-pll-tunables", NULL, "apple,tunable-phy-ip-pll", "phy-ip", 3},
    {"apcie-phy-ip-auspma-tunables", NULL, "apple,tunable-phy-ip-auspma", "phy-ip", 3},
};

/*
 * The apcie,t6031 controller at /arm-io/apcie0 reports separate apcie-gp-axi2af-tunables
 * and apcie-ge-axi2af-tunables. Its reg[4] is GP and reg[5] is GE, so the CIO3 PLL and clock
 * generator follow at reg[6] and reg[7]. Export only the GP AXI2AF table. The two
 * PHY IP tables share reg[3] and this layout has no generic apcie-phy-tunables.
 */
static const struct pcie_gp_table pcie_gp_tables_t6031[] = {
    {"apcie-gp-axi2af-tunables", NULL, "apple,tunable-axi2af", "axi2af", 4},
    {"apcie-cio3pllcore-tunables", NULL, "apple,tunable-cio3pll", "cio3pll", 6},
    {"apcie-pcieclkgen-tunables", NULL, "apple,tunable-clkgen", "clkgen", 7},
    {"apcie-phy-ip-pll-tunables", NULL, "apple,tunable-phy-ip-pll", "phy-ip", 3},
    {"apcie-phy-ip-auspma-tunables", NULL, "apple,tunable-phy-ip-auspma", "phy-ip", 3},
};

static const struct pcie_gp_host {
    const char *compatible;
    const char *path;
    const char *dt_compatible;
    const struct pcie_gp_table *tables;
    size_t n_tables;
} pcie_gp_hosts[] = {
    {"apcie,t6030", "/arm-io/apcie", NULL, pcie_gp_tables_t6030, ARRAY_SIZE(pcie_gp_tables_t6030)},
    {"apcie,t6031", "/arm-io/apcie0", "apple,t6031-pcie", pcie_gp_tables_t6031,
     ARRAY_SIZE(pcie_gp_tables_t6031)},
};

/* The DT host's window called name, which must be the ADT's reg[reg]. */
static bool pcie_gp_window_ok(void *dt, int host, int *path, const char *name, int reg)
{
    int idx = fdt_stringlist_search(dt, host, "reg-names", name), len;
    const fdt32_t *cells = fdt_getprop(dt, host, "reg", &len);
    u64 base, size;

    if (idx < 0 || !cells || len < (idx + 1) * 16 ||
        adt_get_reg(adt, path, "reg", reg, &base, &size) < 0)
        return false;
    return ((u64)fdt32_to_cpu(cells[4 * idx]) << 32 | fdt32_to_cpu(cells[4 * idx + 1])) == base &&
           ((u64)fdt32_to_cpu(cells[4 * idx + 2]) << 32 | fdt32_to_cpu(cells[4 * idx + 3])) == size;
}

static int pcie_gp_tables_publish(void *dt, const struct pcie_gp_host *gp)
{
    const struct pcie_gp_table *tables = gp->tables;
    int path[8];
    int adt_node = adt_path_offset_trace(adt, gp->path, path);
    int host = adt_node < 0 ? -1 : pcie_apcie_host(dt, path);
    int records = 0;

    if (host < 0) {
        printf("FDT: no PCIe host in the DT for %s's tables\n", gp->path);
        return -1;
    }
    for (size_t i = 0; i < gp->n_tables; i++)
        if (!pcie_gp_window_ok(dt, host, path, tables[i].window, tables[i].reg)) {
            printf("FDT: PCIe host has no %s window at the ADT's reg[%d]\n", tables[i].window,
                   tables[i].reg);
            return -1;
        }

    /* Properties added to the host leave its offset as it is. */
    for (size_t i = 0; i < gp->n_tables; i++) {
        const char *name = tables[i].adt;

        if (tables[i].adt_alt && !adt_getprop(adt, adt_node, name, NULL))
            name = tables[i].adt_alt;
        int n = pcie_adt_table_fdt(dt, host, adt_node, path, name, tables[i].fdt, tables[i].reg);
        if (n < 0)
            return -1;
        records += n;
    }
    return records;
}

/* Like pcie_apcie_tables_fdt(), for the GP host's tables: 0 on other SoCs. */
static int pcie_gp_tables_fdt(void *dt, int capacity)
{
    const struct pcie_gp_host *gp = NULL;

    /* Match the ADT controller, never a board or one of the tunnel hosts. */
    for (size_t i = 0; i < ARRAY_SIZE(pcie_gp_hosts); i++) {
        int apcie = adt_path_offset(adt, pcie_gp_hosts[i].path);
        if (apcie >= 0 && adt_is_compatible(adt, apcie, pcie_gp_hosts[i].compatible)) {
            gp = &pcie_gp_hosts[i];
            break;
        }
    }
    if (!gp)
        return 0;

    /* The split GP/GE layout is opt-in. Older trees name only the ordinary port and PHY
     * windows. Leave those alone without allocating or repacking a second tree. */
    if (gp->dt_compatible) {
        int path[8];
        if (adt_path_offset_trace(adt, gp->path, path) < 0)
            return -1;
        int host = pcie_apcie_host(dt, path);
        if (host < 0 || fdt_node_check_compatible(dt, host, gp->dt_compatible) ||
            fdt_stringlist_search(dt, host, "reg-names", "axi2af") < 0)
            return 0;
        if (!pcie_gp_window_ok(dt, host, path, "rc", 1))
            return -1;
    }
    if (capacity <= 0 || (u32)capacity < fdt_totalsize(dt))
        return -1;

    void *staged = malloc(capacity);
    if (!staged)
        return -1;
    int ret = fdt_open_into(dt, staged, capacity);
    if (!ret)
        ret = pcie_gp_tables_publish(staged, gp);
    if (ret >= 0) {
        if (fdt_pack(staged))
            ret = -1;
        else {
            memcpy(dt, staged, fdt_totalsize(staged));
            printf("FDT: %s GP tables published, %d records\n", gp->path, ret);
        }
    }
    free(staged);
    return ret;
}

/* Use the already reserved buffer size, even if the caller packed the tree.
 * Commit all ten properties together; an error preserves the original DT,
 * including any properties that were present before this export attempt.
 */
int pcie_apcie_tables_fdt(void *dt, int capacity)
{
    int ans = adt_path_offset(adt, "/arm-io/ans");
    if (ans < 0 || !adt_get_property(adt, ans, "nvme-secure-bar")) {
        /* The OS restores no ANS block here: aura's own sleep handling is unchanged. */
        if (pcie_gp_tables_fdt(dt, capacity) < 0)
            printf("FDT: GP PCIe tables not published; deep sleep stays refused\n");
        return 0;
    }
    if (capacity <= 0 || (u32)capacity < fdt_totalsize(dt))
        return -1;

    void *staged = malloc(capacity);
    if (!staged)
        return -1;
    const char *apcie =
        adt_path_offset(adt, "/arm-io/apcie") >= 0 ? "/arm-io/apcie" : "/arm-io/apcie0";
    u32 ports = 0;
    int ret = fdt_open_into(dt, staged, capacity);
    if (!ret)
        ret = pcie_apcie_tables_publish(staged, apcie, &ports);
    if (ret >= 0) {
        if (fdt_pack(staged))
            ret = -1;
        else {
            memcpy(dt, staged, fdt_totalsize(staged));
            printf("FDT: %s tables published, %d records\n", apcie, ret);
            printf("FDT: %s port tables published for ports 0x%x\n", apcie, ports);
        }
    }
    free(staged);
    return ret;
}

int pcie_disable_j713_fdt(void *dt)
{
    int host = -1;
    if (!pcie_radio_board_fdt(dt))
        return -1;
    while ((host = fdt_node_offset_by_compatible(dt, host, "apple,t8132-pcie")) >= 0) {
        int ret = fdt_setprop_string(dt, host, "status", "disabled");
        if (ret)
            return ret;
    }
    printf("pcie: optional radio controller disabled after failed handoff\n");
    return 0;
}
