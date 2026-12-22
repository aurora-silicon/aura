/* SPDX-License-Identifier: GPL-2.0-only */

#include "display_route.h"
#include "adt.h"
#include "pmgr.h"
#include "string.h"
#include "utils.h"

#include "dcp/dptx_phy.h"

#define ROUTE_LOG(fmt, ...) printf("display: HDMI route: " fmt, ##__VA_ARGS__)

static int route_u32(int node, const char *name, u32 *val)
{
    return ADT_GETPROP(adt, node, name, val) == sizeof(*val) ? 0 : -1;
}

/* The /arm-io child, or child of one, whose AAPL,phandle is @phandle; *@parent gets the
 * /arm-io child it is or sits under. */
static int route_by_phandle(int arm_io, u32 phandle, int *parent)
{
    int child = arm_io;
    u32 ph;

    ADT_FOREACH_CHILD(adt, child)
    {
        if (!route_u32(child, "AAPL,phandle", &ph) && ph == phandle) {
            *parent = child;
            return child;
        }
        int sub = child;
        ADT_FOREACH_CHILD(adt, sub)
        {
            if (!route_u32(sub, "AAPL,phandle", &ph) && ph == phandle) {
                *parent = child;
                return sub;
            }
        }
    }
    return -1;
}

static int route_path(char *out, const char *name)
{
    size_t len = strlen(name);

    if (len + sizeof("/arm-io/") > DISPLAY_ROUTE_PATH)
        return -1;
    memcpy(out, "/arm-io/", sizeof("/arm-io/") - 1);
    memcpy(out + sizeof("/arm-io/") - 1, name, len + 1);
    return 0;
}

/* The DART of a node, from the first phandle of its iommu-parent (a mapper inside the DART). */
static int route_dart(int arm_io, int node, char *out)
{
    u32 len;
    const u32 *iommu = adt_getprop(adt, node, "iommu-parent", &len);
    u32 phandle;
    int dart;

    if (!iommu || len < sizeof(phandle))
        return -1;
    memcpy(&phandle, iommu, sizeof(phandle));
    if (route_by_phandle(arm_io, phandle, &dart) < 0)
        return -1;
    return route_path(out, adt_get_name(adt, dart));
}

/* pmgr names are up to 16 characters and not always NUL-terminated */
static void route_gate_name(const struct pmgr_gate *gate, char name[17])
{
    size_t len = strnlen(gate->name, 16);

    memcpy(name, gate->name, len);
    name[len] = 0;
}

static bool route_gate_is_processor(const struct pmgr_gate *gate)
{
    char name[17];

    route_gate_name(gate, name);
    return strstr(name, "CPU");
}

/*
 * The parent of a virtual gate that leads to the engine's processor: the first one, unless only
 * the second is a processor. The M2 Pro's macOS 13.2 ADT names the display's front end first.
 */
static int route_processor_parent(const struct pmgr_gate *gate, struct pmgr_gate *parent)
{
    struct pmgr_gate second;

    if (!gate->parent[0] || pmgr_device_gate(gate->die, gate->parent[0], parent) < 0 ||
        !parent->found)
        return -1;
    if (!route_gate_is_processor(parent) && gate->parent[1] &&
        !pmgr_device_gate(gate->die, gate->parent[1], &second) && second.found &&
        route_gate_is_processor(&second))
        *parent = second;
    return 0;
}

/*
 * The engine's processor: the device its first power gate names or, for a virtual gate, the
 * first non-virtual device up its parents. dcp_init() powers the engine and resets this device,
 * so whether the boot loader left it on does not matter.
 */
static int route_engine_processor(const char *path, char *name)
{
    struct pmgr_gate gate, parent;

    if (pmgr_adt_gate(path, "power-gates", 0, &gate) < 0 || !gate.found)
        return -1;
    for (int depth = 0; gate.virt; depth++) {
        if (depth >= 8 || route_processor_parent(&gate, &parent) < 0)
            return -1;
        gate = parent;
    }

    route_gate_name(&gate, name);
    return 0;
}

static bool route_is_type(int node, const char *want)
{
    u32 len, want_len = strlen(want) + 1;
    const char *type = adt_getprop(adt, node, "device_type", &len);

    return type && len == want_len && !memcmp(type, want, want_len);
}

/*
 * The display subsystem of the engine at @path: the one whose register windows hold the engine's.
 * The crossbar's name for the engine's input does not tell: it names dispext0 for the input of the
 * T8112's internal engine, which drives disp0.
 */
static int route_subsystem(int arm_io, const char *path)
{
    int trace[8], node = arm_io, found = -1;
    u64 engine, base, size;

    if (adt_path_offset_trace(adt, path, trace) < 0 ||
        adt_get_reg(adt, trace, "reg", 0, &engine, NULL) < 0)
        return -1;
    ADT_FOREACH_CHILD(adt, node)
    {
        char disp[DISPLAY_ROUTE_PATH];

        if ((!route_is_type(node, "display-subsystem") &&
             !route_is_type(node, "ext-display-subsystem")) ||
            route_path(disp, adt_get_name(adt, node)) ||
            adt_path_offset_trace(adt, disp, trace) < 0)
            continue;
        for (int i = 0; adt_get_reg(adt, trace, "reg", i, &base, &size) >= 0; i++) {
            if (engine < base || engine - base >= size)
                continue;
            if (found >= 0)
                return -1;
            found = node;
            break;
        }
    }
    return found;
}

/* Entry @index of a NUL-separated string list, NULL past its end. */
static const char *route_list_entry(const char *list, u32 len, u32 index)
{
    const char *end = list + len;

    while (list < end) {
        size_t n = strnlen(list, end - list);
        if (n == (size_t)(end - list))
            return NULL; /* unterminated */
        if (!index--)
            return n ? list : NULL;
        list += n + 1;
    }
    return NULL;
}

int display_route_hdmi(struct display_route *route)
{
    int arm_io = adt_path_offset(adt, "/arm-io");
    int disp0 = adt_path_offset(adt, "/arm-io/disp0");
    int node, phy = -1, phys = 0;

    if (arm_io < 0 || (disp0 >= 0 && !adt_getprop(adt, disp0, "external", NULL)))
        return DISPLAY_ROUTE_NONE;

    node = arm_io;
    ADT_FOREACH_CHILD(adt, node)
    {
        /* Only a PHY this stage can bring the link up on: otherwise the internal engine stays */
        if (adt_getprop(adt, node, "dp2hdmi-gpio-parent", NULL) &&
            adt_getprop(adt, node, "dp-switch-parent", NULL) && dptx_phy_drives(node)) {
            phy = node;
            phys++;
        }
    }
    if (!phys)
        return DISPLAY_ROUTE_NONE;
    if (phys > 1) {
        ROUTE_LOG("%d DPTX PHYs have a DP-to-HDMI converter\n", phys);
        return DISPLAY_ROUTE_AMBIGUOUS;
    }

    memset(route, 0, sizeof(*route));
    u32 gpio_ph, xbar_ph, phy_die = 0, offset = 0;
    int gpio, xbar, unused;
    if (route_u32(phy, "dp2hdmi-gpio-parent", &gpio_ph) ||
        route_u32(phy, "dp-switch-parent", &xbar_ph) ||
        (gpio = route_by_phandle(arm_io, gpio_ph, &unused)) < 0 || gpio != unused ||
        (xbar = route_by_phandle(arm_io, xbar_ph, &unused)) < 0 || xbar != unused ||
        route_path(route->dptx_phy, adt_get_name(adt, phy)) ||
        route_path(route->dp2hdmi_gpio, adt_get_name(adt, gpio))) {
        ROUTE_LOG("%s: converter or crossbar not found\n", adt_get_name(adt, phy));
        return DISPLAY_ROUTE_MALFORMED;
    }
    adt_getprop_copy(adt, phy, "dp-switch-dfp-domain", &phy_die, sizeof(phy_die));
    adt_getprop_copy(adt, phy, "source-select-offset", &offset, sizeof(offset));

    u32 inputs_len;
    const char *inputs = adt_getprop(adt, xbar, "ufp-endpoints", &inputs_len);
    if (!inputs) {
        ROUTE_LOG("%s has no ufp-endpoints\n", adt_get_name(adt, xbar));
        return DISPLAY_ROUTE_MALFORMED;
    }

    /*
     * The engine: the DCP on the crossbar input with the lowest number that the crossbar routes
     * to the PHY. The crossbar can route any of its inputs to the PHY (the PHY's source select
     * picks one), and nothing in the ADT ties the port to one engine; the boot loader may not
     * have driven the port at all (on the J775c it can leave only a dummy framebuffer and the
     * PHY on source 0), so what the PHY was left selecting and which engine was left on do not
     * decide it either. The lowest input is the same engine on every boot.
     */
    int engine = -1, engines = 0;
    u32 input = 0;
    node = arm_io;
    ADT_FOREACH_CHILD(adt, node)
    {
        u32 parent, ep, ep_die = 0;

        /* The crossbar's inputs also carry DPTX AUX engines: only a DCP drives the output */
        if (!route_is_type(node, "dcp") || route_u32(node, "dp-switch-parent", &parent) ||
            parent != xbar_ph || route_u32(node, "dp-switch-ufp-endpoint", &ep) ||
            !route_list_entry(inputs, inputs_len, ep))
            continue;
        adt_getprop_copy(adt, node, "dp-switch-ufp-domain", &ep_die, sizeof(ep_die));
        if (ep_die != phy_die || (engines && ep > input))
            continue;
        if (engines && ep == input) {
            engines++;
            continue;
        }
        engine = node;
        input = ep;
        engines = 1;
    }
    if (!engines) {
        ROUTE_LOG("no DCP on a %s input\n", adt_get_name(adt, xbar));
        return DISPLAY_ROUTE_UNROUTED;
    }
    if (engines > 1) {
        ROUTE_LOG("%d DCPs on %s input %u\n", engines, adt_get_name(adt, xbar), input);
        return DISPLAY_ROUTE_AMBIGUOUS;
    }

    char path[DISPLAY_ROUTE_PATH], reset[DISPLAY_ROUTE_PATH];
    if (route_path(path, adt_get_name(adt, engine)) || route_engine_processor(path, reset) < 0) {
        ROUTE_LOG("%s: processor not found\n", adt_get_name(adt, engine));
        return DISPLAY_ROUTE_MALFORMED;
    }

    const char *engine_name = adt_get_name(adt, engine);
    int disp = route_subsystem(arm_io, path);
    if (strlen(engine_name) >= DISPLAY_ROUTE_ALIAS || route_path(route->dcp, engine_name) ||
        disp < 0 || route_dart(arm_io, engine, route->dcp_dart) ||
        route_dart(arm_io, disp, route->disp_dart)) {
        ROUTE_LOG("%s: DARTs or display subsystem not found\n", engine_name);
        return DISPLAY_ROUTE_MALFORMED;
    }
    memcpy(route->dcp_alias, engine_name, strlen(engine_name) + 1);
    memcpy(route->pmgr_dev, reset, sizeof(reset));
    route->source = input + offset;
    route->die = phy_die;
    ROUTE_LOG("%s (%s) -> %s source %u -> %s\n", route->dcp, adt_get_name(adt, disp),
              adt_get_name(adt, xbar), route->source, route->dptx_phy);
    return DISPLAY_ROUTE_FOUND;
}
