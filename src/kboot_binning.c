/* SPDX-License-Identifier: MIT */
/*
 * The DT describes a family. /arm-io describes this part. Restrict the final
 * handoff before importing DART tables, including when a client was already
 * disabled in the DT. This pass never turns a device or a clock on.
 */
#include "kboot_binning.h"
#include "adt.h"
#include "devicetree.h"
#include "malloc.h"
#include "string.h"
#include "utils.h"

enum block {
    OTHER,
    AVE,
    AVD,
    APR,
    JPEG,
    ANE,
    ISP,
    GPU,
    DCP,
    ACIO,
    TOUCH,
    DART,
    PIPE,
    DISPLAY,
    TUNNEL,
};

struct window {
    enum block kind;
    u64 base, size;
    const char *name;
    int offset;
};

struct device {
    int offset, parent;
    u32 phandle;
    enum block kind;
    struct device *tunnel;
    bool enabled, drop, needed, candidate;
    bool dart_checked;
    const struct window *dart;
    fdt32_t *scanouts;
    int kept;
};

struct link {
    struct device *user, *supplier;
    bool prune;
};

struct inventory {
    void *dt;
    struct device *nodes;
    struct device **index;
    size_t count;
    struct window *windows;
    size_t nwin;
    struct link *links;
    size_t nlinks;
};

static bool numbered(const char *name, const char *prefix)
{
    size_t n = strlen(prefix);
    if (strncmp(name, prefix, n))
        return false;
    for (name += n; *name; name++)
        if (*name < '0' || *name > '9')
            return false;
    return true;
}

static enum block adt_kind(const char *name)
{
    static const char *const prefixes[] = {
        [AVE] = "ave", [AVD] = "avd", [APR] = "apr", [JPEG] = "jpeg", [ANE] = "ane",
        [ISP] = "isp", [GPU] = "sgx", [DCP] = "dcp", [ACIO] = "acio", [TOUCH] = "spi",
    };
    for (size_t i = 1; i < ARRAY_SIZE(prefixes); i++)
        if (numbered(name, prefixes[i]))
            return i;
    if (!strncmp(name, "dart-", 5))
        return DART;
    if (numbered(name, "dcpext"))
        return DCP;
    if (!strcmp(name, "dispdfr"))
        return PIPE;
    if (!strcmp(name, "gfx-asc"))
        return GPU;
    return OTHER;
}

static bool suffix(const char *s, const char *tail)
{
    size_t n = strlen(s), m = strlen(tail);
    return n >= m && !strcmp(s + n - m, tail);
}

static enum block dt_kind(void *dt, int node)
{
    int len;
    const char *c = fdt_getprop(dt, node, "compatible", &len);
    if (!c || len < 7 || c[len - 1] || strncmp(c, "apple,", 6))
        return OTHER;
    if (!strncmp(c, "apple,agx-", 10))
        return GPU;
    if (suffix(c, "-usb4-acio"))
        return ACIO;
    if (suffix(c, "-dcpext") || suffix(c, "-dcp-iboot"))
        return DCP;
    if (suffix(c, "-display-pipe"))
        return PIPE;
    if (suffix(c, "-display-subsystem") || !strcmp(c, "apple,display-subsystem"))
        return DISPLAY;
    if (suffix(c, "-spi")) {
        int child;
        fdt_for_each_subnode(child, dt, node)
        {
            if (!fdt_node_check_compatible(dt, child, "apple,mesa-fingerprint"))
                return TOUCH;
        }
    }
    const char *last = strrchr(c, '-');
    last = last ? last + 1 : c + 6;
    if (!strcmp(last, "prores"))
        return APR;
    if (!strcmp(last, "ave"))
        return AVE;
    if (!strcmp(last, "avd"))
        return AVD;
    if (!strcmp(last, "jpeg"))
        return JPEG;
    if (!strcmp(last, "ane"))
        return ANE;
    if (!strcmp(last, "isp"))
        return ISP;
    if (!strcmp(last, "dcp"))
        return DCP;
    return OTHER;
}

/* For example, the decoder's first Linux register can be inside ADT reg[0].
 * DART instances, in contrast, start exactly at the corresponding reg[i]. */
static int read_windows(struct inventory *inv)
{
    int path[8] = {0};
    int io = adt_path_offset_trace(adt, "/arm-io", path);
    if (io < 0)
        return -1;
    size_t capacity = 0;
    int child = io;
    ADT_FOREACH_CHILD(adt, child)
    {
        const char *name = adt_get_name(adt, child);
        enum block kind = name ? adt_kind(name) : OTHER;
        if (kind == OTHER)
            continue;

        path[1] = child;
        u64 base, size;
        for (int i = 0; !adt_get_reg(adt, path, "reg", i, &base, &size); i++) {
            if (!size)
                continue;
            if (inv->nwin == capacity) {
                capacity = capacity ? capacity * 2 : 64;
                void *next = realloc(inv->windows, capacity * sizeof(*inv->windows));
                if (!next)
                    return -1;
                inv->windows = next;
            }
            inv->windows[inv->nwin++] = (struct window){kind, base, size, name, child};
        }
    }
    return 0;
}

static const struct window *match(struct inventory *inv, int node, enum block kind)
{
    u64 addr = dt_get_address(inv->dt, node);
    if (addr)
        for (size_t i = 0; i < inv->nwin; i++) {
            const struct window *w = &inv->windows[i];
            if (w->kind == kind && addr >= w->base &&
                (kind == DART ? addr == w->base : addr - w->base < w->size))
                return w;
        }
    return NULL;
}

/* Pipe names can be numbered even when their coprocessor is not. */
static bool scanout(const char *name)
{
    bool external = !strncmp(name, "dcpext", 6);
    const char *index = name + (external ? 6 : 3);
    char path[48];
    snprintf(path, sizeof(path), "/arm-io/%s%s", external ? "dispext" : "disp",
             *index ? index : "0");
    return adt_path_offset(adt, path) >= 0;
}

static bool present(struct inventory *inv, struct device *dev)
{
    const struct window *w = match(inv, dev->offset, dev->kind);
    if (!w)
        return false;
    switch (dev->kind) {
        case TOUCH:
            return adt_subnode_offset(adt, w->offset, "mesa") >= 0;
        case GPU:
            return adt_path_offset(adt, "/arm-io/sgx") >= 0;
        case DCP:
            return scanout(w->name);
        default:
            return true;
    }
}

static bool available(void *dt, int node)
{
    int len;
    const char *s = fdt_getprop(dt, node, "status", &len);
    return !s || (len == 5 && !memcmp(s, "okay", 5)) || (len == 3 && !memcmp(s, "ok", 3));
}

static int read_devices(struct inventory *inv)
{
    void *dt = inv->dt;
    size_t count = 0;
    for (int n = fdt_next_node(dt, -1, NULL); n >= 0; n = fdt_next_node(dt, n, NULL))
        count++;
    inv->nodes = calloc(count, sizeof(*inv->nodes));
    inv->index = calloc(count, sizeof(*inv->index));
    if (!inv->nodes || !inv->index)
        return -1;
    int depth = -1;
    for (int n = fdt_next_node(dt, -1, &depth), prev = -1; n >= 0 && depth >= 0;
         n = fdt_next_node(dt, n, &depth)) {
        int parent = (int)inv->count - 1;
        for (int i = prev; i >= depth; i--)
            parent = inv->nodes[parent].parent;
        prev = depth;

        struct device *dev = &inv->nodes[inv->count++];
        dev->offset = n;
        dev->parent = parent;
        dev->phandle = fdt_get_phandle(dt, n);
        if (dev->phandle && dev->phandle < count) {
            if (inv->index[dev->phandle])
                return -1;
            inv->index[dev->phandle] = dev;
        }
        dev->enabled = available(dt, n) && (parent < 0 || inv->nodes[parent].enabled);
        dev->kind = dt_kind(dt, n);
        if (dev->kind != OTHER && dev->kind != DISPLAY)
            dev->drop = !present(inv, dev);
        /* On a multiplexed SPI bus only the absent sensor can be withdrawn. */
        if (dev->kind == TOUCH && dev->drop) {
            int child;
            fdt_for_each_subnode(child, dt, n)
            {
                if (available(dt, child) &&
                    fdt_node_check_compatible(dt, child, "apple,mesa-fingerprint")) {
                    dev->drop = false;
                    break;
                }
            }
        }
        if (parent >= 0 && inv->nodes[parent].kind == TOUCH &&
            !fdt_node_check_compatible(dt, n, "apple,mesa-fingerprint"))
            dev->drop = !present(inv, &inv->nodes[parent]);
    }
    return inv->count == count ? 0 : -1;
}

static struct device *lookup(struct inventory *inv, u32 phandle)
{
    /* dtc assigns dense phandles. Do not size an allocation by a sparse one. */
    if (phandle < inv->count)
        return inv->index[phandle];
    for (size_t i = 0; i < inv->count; i++)
        if (inv->nodes[i].phandle == phandle)
            return &inv->nodes[i];
    return NULL;
}

static int add_link(struct inventory *inv, struct device *user, struct device *supplier, bool prune)
{
    if (!(inv->nlinks % 128)) {
        void *next = realloc(inv->links, (inv->nlinks + 128) * sizeof(*inv->links));
        if (!next)
            return -1;
        inv->links = next;
    }
    inv->links[inv->nlinks++] = (struct link){user, supplier, prune};
    return 0;
}

/* A router's NHI is a child, but the PCIe tunnel can be a separate bus.
 * Never drop a tunnel shared with another available router. */
static void find_tunnels(struct inventory *inv)
{
    for (size_t i = 0; i < inv->count; i++) {
        struct device *router = &inv->nodes[i];
        if (router->kind != ACIO)
            continue;
        int len;
        const fdt32_t *prop = fdt_getprop(inv->dt, router->offset, "apple,pcie-tunnel", &len);
        if (!prop || len != 4)
            continue;
        struct device *bus = lookup(inv, fdt32_ld(prop));
        const char *name = bus ? fdt_get_name(inv->dt, bus->offset, NULL) : NULL;
        if (name &&
            (!strncmp(name, "usb4-pcie-tunnel", 16) || !strncmp(name, "pcie-tunnel-", 12))) {
            router->tunnel = bus;
            bus->kind = TUNNEL;
        }
    }
}

static void mark_tunnels(struct inventory *inv)
{
    for (size_t i = 0; i < inv->count; i++) {
        struct device *router = &inv->nodes[i];
        struct device *bus = router->tunnel;
        if (!bus)
            continue;
        /* A missing PCIe mapper disqualifies the tunnel and all its routers. */
        if (bus->drop)
            router->drop = true;
        if (router->drop)
            bus->candidate = true;
        else if (router->enabled)
            bus->needed = true;
    }
    for (size_t i = 0; i < inv->count; i++) {
        struct device *dev = &inv->nodes[i];
        if ((dev->kind == TUNNEL && dev->candidate && !dev->needed) ||
            (dev->parent >= 0 && inv->nodes[dev->parent].drop))
            dev->drop = true;
    }
}

enum reference { IOMMUS, MAP, POWER, RESET, MBOX, REPORT, ENTRY };

static bool private_mailbox(void *dt, int node)
{
    int len;
    const char *c = fdt_getprop(dt, node, "compatible", &len);
    if (!c || len < 7 || c[len - 1] || strncmp(c, "apple,", 6))
        return false;
    return suffix(c, "-asc-mailbox") || suffix(c, "-ane-mailbox") || suffix(c, "-m3-mailbox") ||
           suffix(c, "-cio-mailbox") || suffix(c, "-ascwrap-v6") || suffix(c, "-ascwrap-v8") ||
           suffix(c, "-ascwrap-v8-mailbox");
}

/* A display master can map several independent scanouts. Keep surviving
 * specifiers intact, including their stream IDs and any mapping arguments. */
static bool has_scanout(const struct window *dart)
{
    if (!dart)
        return false;
    const char *name = dart->name + strlen("dart-");
    if (!numbered(name, "disp") && !numbered(name, "dispext"))
        return true;
    return adt_subnode_offset(adt, adt_path_offset(adt, "/arm-io"), name) >= 0;
}

/* Record both directions of interest before editing the tree. An unrelated
 * reset or PCI mapping can keep a provider alive. A missing client can only
 * take its DARTs and individual power states with it. */
static int read_links(struct inventory *inv, struct device *dev, enum reference type)
{
    static const char *const property[] = {
        "iommus", "iommu-map",        "power-domains",         "resets",
        "mboxes", "apple,pmp-report", "apple,pmp-report-entry"};
    static const char *const cells[] = {"#iommu-cells", "#iommu-cells", "#power-domain-cells",
                                        "#reset-cells", "#mbox-cells"};
    void *dt = inv->dt;
    int len;
    const fdt32_t *p = fdt_getprop(dt, dev->offset, property[type], &len);
    if (!p)
        return 0;
    if (len % 4)
        goto unknown;
    bool display = dev->kind == DISPLAY && type == IOMMUS;
    for (int pos = 0; pos < len / 4;) {
        int start = pos;
        if (type == MAP && ++pos == len / 4)
            goto unknown;
        u32 phandle = fdt32_ld(p + pos++);
        if (!phandle && type != MAP)
            continue;
        struct device *provider = lookup(inv, phandle);
        if (!provider)
            goto unknown;
        /* These phandles can also appear without a power-domains edge.
         * Their live users pin a report, but they do not own a gate. */
        if (type == REPORT || type == ENTRY) {
            if (add_link(inv, dev, provider, false))
                return -1;
            continue;
        }
        int n = provider->offset, size;
        const fdt32_t *v = fdt_getprop(dt, n, cells[type], &size);
        if (!v || size != 4 || fdt32_ld(v) > (u32)(len / 4 - pos))
            goto unknown;
        pos += fdt32_ld(v);
        if (type == MAP && ++pos > len / 4)
            goto unknown;

        bool prune = false;
        if (type == IOMMUS || type == MAP) {
            const char *c = fdt_getprop(dt, n, "compatible", &size);
            prune = c && size > 6 && !c[size - 1] && !strncmp(c, "apple,", 6) &&
                    (suffix(c, "-dart") || suffix(c, "-dart-gen3"));
            struct device *owner = dev;
            for (int i = dev->parent; i >= 0; i = inv->nodes[i].parent) {
                struct device *parent = &inv->nodes[i];
                if (parent->kind == ACIO || parent->kind == DCP || parent->kind == TUNNEL) {
                    owner = parent;
                    break;
                }
            }
            if (prune && owner->kind != OTHER && !owner->drop) {
                if (!provider->dart_checked) {
                    provider->dart = match(inv, n, DART);
                    provider->dart_checked = true;
                }
                if (display && !has_scanout(provider->dart)) {
                    if (fdt_getprop(dt, dev->offset, "iommu-names", NULL))
                        return -1;
                    if (!dev->scanouts) {
                        dev->scanouts = malloc(len);
                        if (!dev->scanouts)
                            return -1;
                        memcpy(dev->scanouts, p, start * sizeof(*p));
                        dev->kept = start;
                    }
                    provider->candidate = true;
                    continue;
                }
                if (!provider->dart)
                    owner->drop = true;
            }
        } else if (type == MBOX) {
            prune = !fdt32_ld(v) && private_mailbox(dt, n);
        } else if (type == POWER) {
            prune = !fdt32_ld(v) && !fdt_getprop(dt, n, "apple,always-on", NULL) &&
                    (!fdt_node_check_compatible(dt, n, "apple,t8103-pmgr-pwrstate") ||
                     !fdt_node_check_compatible(dt, n, "apple,pmgr-pwrstate") ||
                     !fdt_node_check_compatible(dt, n, "apple,t6000-pmp-v2-report-entry") ||
                     !fdt_node_check_compatible(dt, n, "apple,t8140-pmp-v2-report-entry") ||
                     !fdt_node_check_compatible(dt, n, "apple,t8152-psd"));
        }
        if (display && dev->scanouts) {
            memcpy(dev->scanouts + dev->kept, p + start, (pos - start) * sizeof(*p));
            dev->kept += pos - start;
        }
        if (add_link(inv, dev, provider, prune))
            return -1;
    }
    if (display && dev->scanouts && !dev->kept)
        dev->drop = true;
    return 0;

unknown:
    /* An unrelated payload device with a malformed list cannot establish
     * exclusive ownership. Pin every possible provider it names. */
    if (dev->kind != OTHER && type == IOMMUS)
        return -1;
    for (int i = 0; i < len / 4; i++) {
        struct device *provider = lookup(inv, fdt32_ld(p + i));
        if (provider)
            provider->needed = true;
    }
    return 0;
}

/* Follow the missing clients up through their DARTs and gate parents. Then
 * subtract the entire dependency closure of surviving users. No ordering of
 * phandles, provider depths, maximum number of domains or stream IDs assumed. */
static void prune_suppliers(struct inventory *inv)
{
    bool changed;
    do {
        changed = false;
        for (size_t i = 0; i < inv->nlinks; i++) {
            struct link *l = &inv->links[i];
            if ((l->user->drop || l->user->candidate) && l->prune && !l->supplier->candidate) {
                l->supplier->candidate = true;
                changed = true;
            }
        }
    } while (changed);
    for (size_t i = 0; i < inv->count; i++) {
        struct device *dev = &inv->nodes[i];
        if (dev->enabled && !dev->drop && !dev->candidate)
            dev->needed = true;
    }
    do {
        changed = false;
        for (size_t i = 0; i < inv->nlinks; i++) {
            struct link *l = &inv->links[i];
            if (l->user->needed && !l->supplier->needed) {
                l->supplier->needed = true;
                changed = true;
            }
        }
    } while (changed);
}

int dt_prune_absent_blocks(void *dt)
{
    struct inventory inv = {.dt = dt};
    int ret = -1;
    if (fdt_check_full(dt, fdt_totalsize(dt)) || read_windows(&inv) || read_devices(&inv))
        goto done;
    find_tunnels(&inv);
    for (size_t i = 0; i < inv.count; i++)
        for (enum reference type = IOMMUS; type <= ENTRY; type++)
            if (read_links(&inv, &inv.nodes[i], type)) {
                printf("FDT: cannot resolve provider list %d on %s\n", type,
                       fdt_get_name(dt, inv.nodes[i].offset, NULL));
                goto done;
            }
    mark_tunnels(&inv);
    prune_suppliers(&inv);

    /* RTKit has already published its buffers. Never leave a live session
     * without a Linux receiver, even on a late handoff retry. */
    for (size_t i = 0; i < inv.count; i++) {
        struct device *dev = &inv.nodes[i];
        if ((!dev->enabled || dev->drop || (dev->candidate && !dev->needed)) &&
            fdt_getprop(dt, dev->offset, "apple,rtkit-handoff", NULL)) {
            printf("FDT: cannot withdraw a live RTKit receiver\n");
            goto done;
        }
    }

    /* A write moves later nodes. Clients often have no phandle. */
    for (size_t i = inv.count; i; i--) {
        struct device *dev = &inv.nodes[i - 1];
        int n = dev->offset;
        if (dev->scanouts && dev->kept &&
            fdt_setprop(dt, n, "iommus", dev->scanouts, dev->kept * sizeof(fdt32_t)))
            goto done;
        if ((!dev->drop && (!dev->candidate || dev->needed)) || !available(dt, n))
            continue;
        printf("FDT: disabling %s (absent ADT block or exclusive supplier)\n",
               fdt_get_name(dt, n, NULL));
        if (fdt_setprop_string(dt, n, "status", "disabled"))
            goto done;
    }
    ret = 0;
done:
    for (size_t i = 0; i < inv.count; i++)
        free(inv.nodes[i].scanouts);
    free(inv.index);
    free(inv.links);
    free(inv.nodes);
    free(inv.windows);
    return ret;
}
