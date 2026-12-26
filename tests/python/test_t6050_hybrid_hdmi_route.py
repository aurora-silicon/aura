# SPDX-License-Identifier: MIT
"""T6050 hybrid display engine: the HDMI port's fixed route beside typec-routes.

On the 14-inch M5 Pro/Max MacBook Pros dcpext0 drives the HDMI port (a fixed DP PHY, its
crossbar output and the converter's GPIOs, first in their lists as dp-phy and dp-xbar) and has
typec-routes too. A Type-C route the walk cannot take (here: a PHY claimed by an atc-handoff group
that is not activated) makes the whole-route walk refuse everything; the fixed route must still be
enabled on its own, and nothing of the Type-C routes with it.

The route walk is extracted from src/kboot_display_handoff.c and src/kboot_display_routes.c and
built against the in-tree libfdt; the device tree is synthetic and built here.
"""
from fdt_harness import PRELUDE, REPO, definition, run


def test_t6050_hybrid_engine_fixed_route(tmp_path):
    handoff = (REPO / "src/kboot_display_handoff.c").read_text()
    routes = (REPO / "src/kboot_display_routes.c").read_text()
    code = PRELUDE + r'''
#include <stdarg.h>
#define T6050_TEXT
#define ROUTES_TEXT
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
enum { DCP_TYPEC_ROUTE_DONE = -1, DCP_TYPEC_ROUTE_BAD = -2 };
static int kboot_fdt_path_exact(const void *fdt, const char *path)
{
    return fdt_path_offset(fdt, path);
}
static char logbuf[4096];
static void dlog(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(logbuf + strlen(logbuf), sizeof(logbuf) - strlen(logbuf), fmt, ap);
    va_end(ap);
}
int dcp_typec_route_refs(void *dt, int node, const char *prop, const char *cells, int depth,
                         bool all);
''' + definition(routes, "static ROUTES_TEXT bool dt_enabled(") + \
        definition(routes, "static ROUTES_TEXT bool dt_takeable(") + \
        definition(routes, "ROUTES_TEXT bool dcp_typec_atc_handoff_pending(") + \
        definition(routes, "ROUTES_TEXT int dcp_typec_route_controller(") + \
        definition(routes, "ROUTES_TEXT int dcp_typec_route_node(") + \
        definition(routes, "ROUTES_TEXT int dcp_typec_route_refs(") + \
        "enum { T6050_ROUTE_DONE = DCP_TYPEC_ROUTE_DONE, T6050_ROUTE_BAD = DCP_TYPEC_ROUTE_BAD };\n" + \
        definition(handoff, "static T6050_TEXT int t6050_route_first(") + \
        definition(handoff, "static T6050_TEXT int t6050_route_next(") + \
        definition(handoff, "static T6050_TEXT int t6050_route(") + r'''
enum { PD = 1, DP_PHY, DP_XBAR, GPIO_HPD, GPIO_PWR, TC0_PHY, TC0_XBAR, TC1_PHY, TC1_XBAR,
       EP0, EP1, CEP0, CEP1 };
#define EXT "/soc/dcp@500000000"

static int dev(const char *name, unsigned ph, const char *cells, unsigned n, const char *status)
{
    int node = node_at("/soc", name);
    if (cells)
        assert(!fdt_setprop_u32(tree, node, cells, n));
    if (status)
        assert(!fdt_setprop_string(tree, node, "status", status));
    assert(!fdt_setprop_u32(tree, node, "phandle", ph));
    return node;
}
static void u32s(const char *path, const char *name, const unsigned *v, int n)
{
    fdt32_t c[8];
    for (int i = 0; i < n; i++)
        c[i] = cpu_to_fdt32(v[i]);
    assert(!fdt_setprop(tree, fdt_path_offset(tree, path), name, c, n * 4));
}
static void route(const char *name, unsigned ep, unsigned remote, const char *status)
{
    char path[96];
    int rt = node_at(EXT "/typec-routes", name);
    if (status)
        assert(!fdt_setprop_string(tree, rt, "status", status));
    snprintf(path, sizeof(path), EXT "/typec-routes/%s", name);
    node_at(path, "port");
    strcat(path, "/port");
    int e = node_at(path, "endpoint");
    assert(!fdt_setprop_u32(tree, e, "phandle", ep));
    assert(!fdt_setprop_u32(tree, e, "remote-endpoint", remote));
}
static const char *status(unsigned ph)
{
    const char *s = fdt_getprop(tree, fdt_node_offset_by_phandle(tree, ph), "status", NULL);
    return s ? s : "(none)";
}

/* dcpext0 shaped as on J714s: the HDMI output first, two Type-C routes, typec1 in a group */
static void hybrid(void)
{
    fresh();
    node_at("/", "soc");
    dev("power-controller@100", PD, "#power-domain-cells", 0, "disabled");
    int phy = dev("phy@200", DP_PHY, "#phy-cells", 0, "disabled");
    assert(!fdt_setprop_u32(tree, phy, "power-domains", PD));
    dev("mux@210", DP_XBAR, "#mux-control-cells", 1, "disabled");
    dev("pinctrl@300", GPIO_HPD, "#gpio-cells", 2, "okay");
    dev("gpio@310", GPIO_PWR, "#gpio-cells", 2, "disabled");
    dev("phy@400", TC0_PHY, "#phy-cells", 1, "okay");
    dev("mux@410", TC0_XBAR, "#mux-control-cells", 1, "okay");
    dev("phy@500", TC1_PHY, "#phy-cells", 1, "disabled");
    dev("mux@510", TC1_XBAR, "#mux-control-cells", 1, "disabled");
    node_at("/soc", "i2c@600");
    node_at("/soc/i2c@600", "hpm@38");
    int con = node_at("/soc/i2c@600/hpm@38", "connector");
    assert(!fdt_setprop_string(tree, con, "compatible", "usb-c-connector"));
    int cep = node_at("/soc/i2c@600/hpm@38/connector", "endpoint");
    assert(!fdt_setprop_u32(tree, cep, "phandle", CEP0));
    assert(!fdt_setprop_u32(tree, cep, "remote-endpoint", EP0));
    cep = node_at("/soc", "endpoint");
    assert(!fdt_setprop_u32(tree, cep, "phandle", CEP1));
    assert(!fdt_setprop_u32(tree, cep, "remote-endpoint", EP1));
    node_at("/", "firmware");
    int g = node_at("/firmware", "atc1-handoff");
    assert(!fdt_setprop_string(tree, g, "compatible", "apple,atc-handoff"));
    assert(!fdt_setprop_u32(tree, g, "apple,phy", TC1_PHY));
    const unsigned grp[] = {TC1_PHY, TC1_XBAR};
    u32s("/firmware/atc1-handoff", "apple,devices", grp, 2);

    node_at("/soc", "dcp@500000000");
    static const char pn[] = "dp-phy\0typec0\0typec1", mn[] = "dp-xbar\0typec0\0typec1";
    const unsigned phys[] = {DP_PHY, TC0_PHY, 5, TC1_PHY, 5};
    const unsigned mux[] = {DP_XBAR, 0, TC0_XBAR, 0, TC1_XBAR, 0};
    const unsigned hpd[] = {GPIO_HPD, 14, 0}, pwr[] = {GPIO_PWR, 2, 0}, conv[] = {GPIO_PWR, 1, 0};
    u32s(EXT, "phys", phys, 5);
    u32s(EXT, "mux-controls", mux, 6);
    u32s(EXT, "hdmi-hpd-gpios", hpd, 3);
    u32s(EXT, "hdmi-pwren-gpios", pwr, 3);
    u32s(EXT, "dp2hdmi-pwren-gpios", conv, 3);
    int ext = fdt_path_offset(tree, EXT);
    assert(!fdt_setprop(tree, ext, "phy-names", pn, sizeof(pn)));
    assert(!fdt_setprop(tree, ext, "mux-control-names", mn, sizeof(mn)));
    node_at(EXT, "typec-routes");
    route("route@0", EP0, CEP0, "okay");
    route("route@1", EP1, CEP1, NULL);
}

static bool fixed_enabled(void)
{
    return !strcmp(status(DP_PHY), "okay") && !strcmp(status(PD), "okay") &&
           !strcmp(status(DP_XBAR), "okay") && !strcmp(status(GPIO_PWR), "okay");
}
static bool typec1_untouched(void)
{
    return !strcmp(status(TC1_PHY), "disabled") && !strcmp(status(TC1_XBAR), "disabled");
}

int main(void)
{
    int cases = 0;

    /* The whole route: typec1's PHY waits for its atc-handoff group, so nothing is enabled */
    hybrid();
    logbuf[0] = 0;
    assert(t6050_route(tree, EXT, 0, false) == 0);
    assert(strstr(logbuf, "dcpext0: its route is not fully described"));
    assert(!strcmp(status(DP_PHY), "disabled") && typec1_untouched()); cases++;

    /* The fixed route on its own: the PHY, its domain, the crossbar and the GPIO controller */
    logbuf[0] = 0;
    assert(t6050_route(tree, EXT, 0, true) == 0);
    printf("%s", logbuf);
    assert(strstr(logbuf, "dcpext0: 4 route node(s) enabled"));
    assert(fixed_enabled() && typec1_untouched());
    assert(!strcmp(status(TC0_PHY), "okay") && !strcmp(status(GPIO_HPD), "okay")); cases++;

    /* Again: nothing left to enable */
    logbuf[0] = 0;
    assert(t6050_route(tree, EXT, 0, true) == 0 && !logbuf[0]); cases++;

    /* A fixed PHY not first in phys is not taken for the HDMI port's */
    hybrid();
    static const char swapped[] = "typec0\0dp-phy\0typec1";
    assert(!fdt_setprop(tree, fdt_path_offset(tree, EXT), "phy-names", swapped,
                        sizeof(swapped)));
    logbuf[0] = 0;
    assert(t6050_route(tree, EXT, 0, true) == 0);
    assert(strstr(logbuf, "dcpext0: its route is not fully described"));
    assert(!strcmp(status(DP_PHY), "disabled") && !strcmp(status(DP_XBAR), "disabled")); cases++;

    /* A crossbar entry without its selector cell is not taken: nothing is enabled */
    hybrid();
    const unsigned short_mux[] = {DP_XBAR};
    u32s(EXT, "mux-controls", short_mux, 1);
    logbuf[0] = 0;
    assert(t6050_route(tree, EXT, 0, true) == 0);
    assert(strstr(logbuf, "dcpext0: its route is not fully described"));
    assert(!strcmp(status(DP_PHY), "disabled") && !strcmp(status(DP_XBAR), "disabled")); cases++;

    /* No crossbar named: the PHY and GPIOs alone */
    hybrid();
    int ext = fdt_path_offset(tree, EXT);
    assert(!fdt_delprop(tree, ext, "mux-controls"));
    assert(!fdt_delprop(tree, fdt_path_offset(tree, EXT), "mux-control-names"));
    logbuf[0] = 0;
    assert(t6050_route(tree, EXT, 0, true) == 0);
    assert(strstr(logbuf, "dcpext0: 3 route node(s) enabled"));
    assert(!strcmp(status(DP_PHY), "okay") && !strcmp(status(DP_XBAR), "disabled")); cases++;

    printf("t6050 hybrid fixed route: %d cases pass\n", cases);
    return 0;
}
'''
    run(tmp_path, "t6050_hybrid_hdmi_route", code, "t6050 hybrid fixed route: 6 cases pass")
