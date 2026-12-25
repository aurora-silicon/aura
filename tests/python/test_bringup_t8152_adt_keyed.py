# SPDX-License-Identifier: GPL-2.0-only
"""src/bringup_t8152.c runs on what the ADT describes, not on a board id.

src/bringup_t8152.c is built on the host against stub headers (a sparse MMIO model and a
table-driven ADT) and run against four ADTs: the J873g's, a sibling T8152 board with fewer ports
and no hub, another chip's, and an active-high hub reset pin. The J873g's is handed to a kernel
with a port-controller driver and to one without.
"""

from pathlib import Path
import shutil
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]

STUBS = {
    "types.h": r'''
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef unsigned long u64;
#define PACKED __attribute__((packed))
#define BIT(n) (1U << (n))
#define GENMASK(h, l) (((~0U) << (l)) & (~0U >> (31 - (h))))
#define FIELD_PREP(m, v) (((u32)(v) << __builtin_ctz(m)) & (m))
#define FIELD_GET(m, v) (((v) & (m)) >> __builtin_ctz(m))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
''',
    "utils.h": r'''
#pragma once
#include "types.h"
#include <stdio.h>
#define T8152 0x8152
extern u32 chip_id;
u32 read32(u64 addr);
void write32(u64 addr, u32 val);
u32 mask32(u64 addr, u32 clear, u32 set);
static inline u32 set32(u64 a, u32 s) { return mask32(a, 0, s); }
static inline u32 clear32(u64 a, u32 c) { return mask32(a, c, 0); }
int poll32(u64 addr, u32 mask, u32 target, u32 timeout);
extern u64 now_us;
static inline void mdelay(int ms) { now_us += ms * 1000; }
static inline void udelay(int us) { (void)us; }
#define max(a, b) (((a) > (b)) ? (a) : (b))
u64 timeout_calculate(u32 usec);
bool timeout_expired(u64 timeout);
''',
    "adt.h": r'''
#pragma once
#include "types.h"
extern void *adt;
int adt_path_offset(const void *adt, const char *path);
int adt_path_offset_trace(const void *adt, const char *path, int *offsets);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *lenp);
int adt_get_reg(const void *adt, int *path, const char *prop, int idx, u64 *addr, u64 *size);
bool adt_is_compatible(const void *adt, int node, const char *compat);
#define ADT_GETPROP(adt, node, name, ptr) fake_getprop(node, name, ptr, sizeof(*(ptr)))
int fake_getprop(int node, const char *name, void *out, u32 size);
''',
    "malloc.h": "#pragma once\n#include <stdlib.h>\n",
    "smc.h": "#pragma once\n#include \"types.h\"\ntypedef struct smc_dev smc_dev_t;\n"
             "struct smc_adt_function { u32 key; u32 lo; u32 hi; bool wide; };\n"
             "smc_dev_t *smc_init(void);\nvoid smc_shutdown(smc_dev_t *smc);\n"
             "int smc_adt_function_get(const char *path, const char *prop, struct smc_adt_function *fn);\n"
             "int smc_adt_function_write(smc_dev_t *smc, const struct smc_adt_function *fn, u32 level);\n"
             "int smc_adt_function_reset(const char *path, u32 settle_ms);\n",
    "spmi.h": "#pragma once\ntypedef struct spmi_dev spmi_dev_t;\n"
              "spmi_dev_t *spmi_init(const char *node);\nvoid spmi_shutdown(spmi_dev_t *dev);\n",
    "i2c.h": "#pragma once\ntypedef struct i2c_dev i2c_dev_t;\n",
    "libfdt/libfdt.h": "#pragma once\n#include \"types.h\"\ntypedef u32 fdt32_t;\n"
                       "static inline u32 fdt32_to_cpu(fdt32_t x) { return __builtin_bswap32(x); }\n"
                       "int fdt_node_offset_by_compatible(const void *fdt, int start, const char *compat);\n"
                       "const void *fdt_getprop(const void *fdt, int node, const char *name, int *lenp);\n"
                       "int fdt_parent_offset(const void *fdt, int node);\n",
    "tunables.h": "#pragma once\nint tunables_apply_local(const char *path, const char *prop, u32 idx);\n",
}

HARNESS = r'''
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "adt_gpio.h"
#include "bringup_t8152.h"
#include "libfdt/libfdt.h"
#include "smc.h"
#include "spmi.h"
#include "tps6598x.h"
#include "utils.h"

void *adt = (void *)1;
u32 chip_id = T8152;

/* Sparse MMIO: unset addresses read as 0; every access is counted. */
#define NREG 512
static struct { u64 addr; u32 val; } regs[NREG];
static unsigned nregs, accesses;
static u32 *slot(u64 addr)
{
    for (unsigned i = 0; i < nregs; i++)
        if (regs[i].addr == addr)
            return &regs[i].val;
    assert(nregs < NREG);
    regs[nregs].addr = addr;
    regs[nregs].val = 0;
    return &regs[nregs++].val;
}
static u32 peek(u64 addr) { return *slot(addr); }
static void poke(u64 addr, u32 val) { *slot(addr) = val; }
u32 read32(u64 addr) { accesses++; return *slot(addr); }
void write32(u64 addr, u32 val) { accesses++; *slot(addr) = val; }
u32 mask32(u64 addr, u32 clear, u32 set)
{
    accesses++;
    u32 *v = slot(addr);
    *v = (*v & ~clear) | set;
    return *v;
}
/* The hardware answers every wait. */
int poll32(u64 addr, u32 mask, u32 target, u32 timeout)
{
    (void)timeout;
    accesses++;
    u32 *v = slot(addr);
    *v = (*v & ~mask) | target;
    if (mask == 0xf0 && target == 0xf0) /* a power state that reached 15 reads back 0x3ff */
        *v |= 0x3f0;
    return 0;
}

/* Table-driven ADT. */
struct node {
    const char *path, *compat;
    u64 reg[4];
    bool has_gpio;
    struct adt_gpio_pin pin;
    u32 spmi_addr;
};
static struct node nodes[32];
static unsigned nnodes;
static unsigned hpm_wakes, hpm_resets, hpm_sleeps, smc_resets, smc_writes, tunables;

/* Port controllers by SPMI address: power state, status, and the reads a reset takes to end. */
struct hpm {
    u8 state;
    u32 status, data_status;
    const char *mode;     /* NULL: "APP " */
    unsigned read_faults; /* power state reads that fail first */
    unsigned glitches;    /* power state reads that come back as 7 first */
    unsigned unsettled;   /* status reads that show the sink role first, as before an attach ends */
    unsigned busy;        /* CMD1 reads that still show a command; ~0U: it never ends */
    unsigned resetting;
    bool was_reset;
};
static struct hpm hpms[16];
struct tps6598x_dev {
    struct hpm *hpm;
    bool resetting;
};

/* The kernel's device tree: the port controllers it has a driver for. Node n is a controller's,
 * node 100 + n its bus. */
static struct { u32 addr; u64 bus; const char *status, *bus_status; } fdt_hpms[4];
static unsigned nfdt_hpms;
static fdt32_t fdt_cells[2];
static const char *tunable_paths[8];

static void add(const char *path, const char *compat, u64 r0, u64 r1, u64 r2, u64 r3)
{
    nodes[nnodes++] = (struct node){path, compat, {r0, r1, r2, r3}, false, {0, false}, 0};
}
#define SPMI_A0 0x308908000UL
#define SPMI_A1 0x308a08000UL
static void hpm(const char *path, u32 addr)
{
    add(path, NULL, 0, 0, 0, 0);
    nodes[nnodes - 1].spmi_addr = addr;
    hpms[addr] = (struct hpm){.state = 7};
}
static void fdt_hpm(u32 addr, u64 bus, const char *status)
{
    fdt_hpms[nfdt_hpms].addr = addr;
    fdt_hpms[nfdt_hpms].bus = bus;
    fdt_hpms[nfdt_hpms].bus_status = NULL;
    fdt_hpms[nfdt_hpms++].status = status;
}
int fdt_node_offset_by_compatible(const void *fdt, int start, const char *compat)
{
    (void)fdt;
    assert(!strcmp(compat, "apple,sn201202x"));
    return start + 1 < (int)nfdt_hpms ? start + 1 : -1;
}
const void *fdt_getprop(const void *fdt, int node, const char *name, int *lenp)
{
    (void)fdt;
    if (!strcmp(name, "status"))
        return node >= 100 ? fdt_hpms[node - 100].bus_status : fdt_hpms[node].status;
    assert(!strcmp(name, "reg"));
    if (node >= 100) {
        fdt_cells[0] = __builtin_bswap32(fdt_hpms[node - 100].bus >> 32);
        fdt_cells[1] = __builtin_bswap32((u32)fdt_hpms[node - 100].bus);
        *lenp = 16;
    } else {
        fdt_cells[0] = __builtin_bswap32(fdt_hpms[node].addr);
        *lenp = 8;
    }
    return fdt_cells;
}
int fdt_parent_offset(const void *fdt, int node) { (void)fdt; return 100 + node; }
/* A wait for a controller whose command never ends is the only one that runs out. */
static bool stuck;
u64 now_us;
u64 timeout_calculate(u32 usec) { return now_us + usec; }
bool timeout_expired(u64 timeout) { return stuck || now_us > timeout; }
int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    for (unsigned i = 0; i < nnodes; i++)
        if (!strcmp(nodes[i].path, path))
            return i;
    return -1;
}
int adt_path_offset_trace(const void *a, const char *path, int *offsets)
{
    int n = adt_path_offset(a, path);
    offsets[0] = n;
    return n;
}
const void *adt_getprop(const void *a, int node, const char *name, u32 *lenp)
{
    (void)a;
    if (strcmp(name, "reg") || !nodes[node].spmi_addr)
        return NULL;
    *lenp = 24;
    return &nodes[node].spmi_addr;
}
int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)a; (void)prop;
    if (path[0] < 0 || idx > 3 || !nodes[path[0]].reg[idx])
        return -1;
    *addr = nodes[path[0]].reg[idx];
    if (size)
        *size = 0x4000;
    return 0;
}
bool adt_is_compatible(const void *a, int node, const char *compat)
{
    (void)a;
    return nodes[node].compat && !strcmp(nodes[node].compat, compat);
}
int fake_getprop(int node, const char *name, void *out, u32 size)
{
    if (strcmp(name, "lane-cfg") || size != 4 || strcmp(nodes[node].path, "/arm-io/apcie"))
        return -1;
    *(u32 *)out = 0x101;
    return 4;
}
int adt_gpio_function_pin(const void *a, int node, const char *prop, struct adt_gpio_pin *pin)
{
    (void)a;
    assert(!strcmp(prop, "function-usb3hub_rst"));
    if (!nodes[node].has_gpio)
        return 1;
    *pin = nodes[node].pin;
    return 0;
}
spmi_dev_t *spmi_init(const char *node)
{
    assert(adt_path_offset(adt, node) >= 0);
    return (spmi_dev_t *)1;
}
void spmi_shutdown(spmi_dev_t *dev) { (void)dev; }
tps6598x_dev_t *tps6598x_init_spmi(const char *path, spmi_dev_t *spmi)
{
    (void)spmi;
    int node = adt_path_offset(adt, path);
    assert(node >= 0 && nodes[node].spmi_addr); /* only port controllers the ADT has */
    tps6598x_dev_t *dev = calloc(1, sizeof(*dev));
    dev->hpm = &hpms[nodes[node].spmi_addr];
    return dev;
}
int tps6598x_powerup(tps6598x_dev_t *dev) { dev->hpm->state = 0; hpm_wakes++; return 0; }
int tps6598x_power_state(tps6598x_dev_t *dev, u8 *state)
{
    if (dev->hpm->resetting)
        return -1;
    if (dev->hpm->read_faults) {
        dev->hpm->read_faults--;
        return -1;
    }
    if (dev->hpm->glitches) {
        dev->hpm->glitches--;
        *state = 7;
        return 0;
    }
    *state = dev->hpm->state;
    return 0;
}
int tps6598x_read_mode(tps6598x_dev_t *dev, u8 mode[4])
{
    memcpy(mode, dev->hpm->mode ? dev->hpm->mode : "APP ", 4);
    return 0;
}
int tps6598x_command_busy(tps6598x_dev_t *dev)
{
    if (dev->hpm->busy == ~0U) {
        stuck = true;
        return 1;
    }
    if (dev->hpm->busy) {
        dev->hpm->busy--;
        return 1;
    }
    return 0;
}
int tps6598x_read_status(tps6598x_dev_t *dev, u32 *status, u32 *data_status)
{
    *status = dev->hpm->status;
    *data_status = dev->hpm->data_status;
    if (dev->hpm->unsettled) {
        dev->hpm->unsettled--;
        *status &= ~TPS6598X_STATUS_PORT_ROLE_SOURCE;
    }
    return 0;
}
/* A reset detaches the partner and ends in the boot power state, a few reads later. */
int tps6598x_cold_reset(tps6598x_dev_t *dev)
{
    assert(!dev->hpm->state && !dev->hpm->busy); /* in S0, and not over a running command */
    dev->hpm->resetting = 3;
    dev->hpm->was_reset = true;
    dev->hpm->state = 7;
    dev->hpm->status = dev->hpm->data_status = 0;
    dev->resetting = true;
    hpm_resets++;
    return 0;
}
int tps6598x_wait_app(tps6598x_dev_t *dev, unsigned timeout_ms)
{
    assert(!timeout_ms);
    if (dev->hpm->resetting && --dev->hpm->resetting)
        return -1;
    return 0;
}
void tps6598x_shutdown(tps6598x_dev_t *dev)
{
    if (!dev->resetting) {
        /* nothing is sent to a controller that is starting or has just started */
        assert(!dev->hpm->resetting && !dev->hpm->was_reset);
        hpm_sleeps++;
    }
    free(dev);
}
smc_dev_t *smc_init(void) { return (smc_dev_t *)1; }
void smc_shutdown(smc_dev_t *smc) { (void)smc; }
int smc_adt_function_get(const char *path, const char *prop, struct smc_adt_function *fn)
{
    assert(!strcmp(prop, "function-sd_pwr_en"));
    if (adt_path_offset(adt, path) < 0)
        return 1;
    *fn = (struct smc_adt_function){.key = 0x53445057, .lo = 0, .hi = 0, .wide = false};
    return 0;
}
int smc_adt_function_write(smc_dev_t *smc, const struct smc_adt_function *fn, u32 level)
{
    (void)smc; (void)fn;
    assert(level == 1);
    smc_writes++;
    return 0;
}
int smc_adt_function_reset(const char *path, u32 settle_ms)
{
    (void)path; (void)settle_ms;
    smc_resets++;
    return 0;
}
int tunables_apply_local(const char *path, const char *prop, u32 idx)
{
    (void)prop; (void)idx;
    assert(adt_path_offset(adt, path) >= 0);
    tunable_paths[tunables++] = path;
    return 0;
}

/* Controller i's register blocks (the bringup_t8152.c table) and iBoot's cold state for them. */
static const u64 aon[] = {0x308290100, 0x308290140, 0x308290180, 0x3082901c0};
static const u64 bank[] = {0x303a14700, 0x303a14800, 0x303a14900, 0x303a14a00};
static const u64 gate[] = {0x308290120, 0x308290160, 0x3082901a0, 0x3082901e0};
static const u64 base[] = {0x402400000, 0x40a400000, 0x382400000, 0x412400000};
#define DWC(i)  (base[i] + 0x30000)
#define PIPE(i) (base[i] + 0x14000)
#define PHY(i)  (base[i] + 0x18000)
#define EVT(i)  (base[i] + 0x48000)
#define HUB_PIN 0x3081f009cUL

static void cold(unsigned i)
{
    poke(aon[i], 0x300);
    poke(bank[i] + 0x80, 6);
    poke(gate[i], 0x300);
    poke(PIPE(i) + 0xc, 66);
    poke(PHY(i), 4);
    poke(PHY(i) + 4, 11);
    poke(DWC(i) + 0xc120, 0x33313130);
    poke(EVT(i) + 0x20, 1);
}
static bool host(unsigned i)
{
    return peek(aon[i]) == 1023 && peek(gate[i]) == 1023 &&
           (peek(DWC(i) + 0xc110) & 0x3000) == 0x1000;
}

static void world(void)
{
    nnodes = nregs = accesses = hpm_wakes = smc_resets = smc_writes = tunables = 0;
    hpm_resets = hpm_sleeps = nfdt_hpms = 0;
    stuck = false;
    memset(hpms, 0, sizeof(hpms));
    for (unsigned i = 0; i < 4; i++)
        cold(i);
    poke(HUB_PIN, 2); /* output, driving RESET# low */
    poke(0x38c000000 + 0x50, 1);
    poke(0x38f020000 + 4, 0x20);
    accesses = 0;
}
static void drd(unsigned i, const char *compat)
{
    static const char *paths[] = {"/arm-io/usb-drd0", "/arm-io/usb-drd1", "/arm-io/usb-drd2",
                                  "/arm-io/usb-drd3"};
    add(paths[i], compat, DWC(i), 1, 1, PIPE(i));
}
static void hub(bool active_high)
{
    add("/arm-io/spi3/usb3hub-flash/usb3hub-fw", NULL, 0, 0, 0, 0);
    nodes[nnodes - 1].has_gpio = true;
    nodes[nnodes - 1].pin = (struct adt_gpio_pin){HUB_PIN, active_high};
}
static void apcie(u64 rc)
{
    add("/arm-io/apcie", NULL, 1, rc, 0x38f000000, 0x38f020000);
    add("/arm-io/apcie/pci-bridge0", NULL, 0, 0, 0, 0);
    add("/arm-io/dart-apcie0", NULL, 0, 0, 0, 0);
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    /* J873g: four T8152 DRDs, three port controllers, the VL822 behind usb-drd2. */
    world();
    for (unsigned i = 0; i < 4; i++)
        drd(i, "usb-drd,t8152");
    add("/arm-io/nub-spmi-a0", NULL, SPMI_A0, 0, 0, 0);
    hpm("/arm-io/nub-spmi-a0/hpm0", 0xc);
    hpm("/arm-io/nub-spmi-a0/hpm1", 0xa);
    hpm("/arm-io/nub-spmi-a0/hpm3", 0x8);
    hub(false);
    apcie(0x38c000000);
    add("/arm-io/dart-apcie2", NULL, 0, 0, 0, 0);
    assert(!t8152_usb_prep());
    assert(!host(0) && host(1) && host(2) && host(3));
    /* The hub is released; no port controller leaves its boot power state. */
    assert(peek(HUB_PIN) == 3);
    assert(!hpm_wakes && hpms[0xa].state == 7 && hpms[0x8].state == 7);
    /* A kernel with a driver for all three: found in their boot power state, they are left. */
    fdt_hpm(0x8, SPMI_A0, "okay");
    fdt_hpm(0xa, SPMI_A0, NULL);
    fdt_hpm(0xc, SPMI_A0, NULL);
    assert(!t8152_usb_handoff((void *)1) && host(0));
    assert(!hpm_wakes && !hpm_resets && hpm_sleeps == 3);
    assert(hpms[0xc].state == 7 && hpms[0xa].state == 7 && hpms[0x8].state == 7);
    /* A second stage finds the hosts up and the hub released. */
    assert(!t8152_usb_prep() && peek(HUB_PIN) == 3);
    /*
     * Controllers an earlier stage took to S0, each powering its partner as its USB host: hpm1
     * with a keyboard (the words read on a J873g), hpm0 with a monitor on all four lanes, hpm3
     * with one that carries USB3 next to DisplayPort. The boot display can be on either monitor:
     * both are left. hpm1 is reset and ends in its boot power state.
     */
#define KBD_STATUS 0x100248edU /* plug, source, DFP */
#define KBD_DATA   0x80000071U /* data connection, USB2 and USB3 */
#define PLUG       TPS6598X_STATUS_PLUG_PRESENT
#define SOURCE     TPS6598X_STATUS_PORT_ROLE_SOURCE
#define CONN       TPS6598X_DATA_CONNECTION
#define UFP        TPS6598X_DATA_ROLE_UFP
#define DP         TPS6598X_DATA_DP_CONNECTION
#define USB3       TPS6598X_DATA_USB3_CONNECTION
#define HPD        TPS6598X_DATA_HPD_LEVEL
#define USB4       TPS6598X_DATA_USB4_CONNECTION
    hpm_sleeps = 0;
    hpms[0xa] = (struct hpm){.state = 0, .status = KBD_STATUS, .data_status = KBD_DATA};
    hpms[0xc] = (struct hpm){.state = 0, .status = PLUG | SOURCE, .data_status = CONN | DP | HPD};
    hpms[0x8] = (struct hpm){.state = 0, .status = PLUG | SOURCE,
                             .data_status = CONN | DP | HPD | USB3};
    assert(!t8152_usb_handoff((void *)1));
    assert(hpm_resets == 1 && !hpm_wakes && hpms[0xa].state == 7 && !hpms[0xa].resetting);
    assert(!hpms[0xc].state && !hpms[0x8].state && hpm_sleeps == 2);
    /*
     * Left attached in S0: a partner that is the USB host (the debug link), one that supplies
     * the power, and a controller outside its plain application mode. In S0 with nothing
     * attached (after the display probe, the word an empty J873g port reads): reset.
     */
    hpm_resets = hpm_sleeps = 0;
    hpms[0xa] = (struct hpm){.state = 0, .status = PLUG | SOURCE, .data_status = CONN | UFP};
    hpms[0xc] = (struct hpm){.state = 0, .status = PLUG, .data_status = CONN};
    hpms[0x8] = (struct hpm){.state = 0, .status = 0x10000000};
    assert(!t8152_usb_handoff((void *)1) && hpm_resets == 1 && hpm_sleeps == 2);
    assert(!hpms[0xa].state && !hpms[0xc].state && hpms[0x8].state == 7);
    hpm_resets = 0;
    hpms[0xa] = (struct hpm){.state = 0, .status = KBD_STATUS, .data_status = KBD_DATA,
                             .mode = "DBMa"};
    hpms[0xc].state = hpms[0x8].state = 7;
    hpms[0x8].was_reset = false;
    assert(!t8152_usb_handoff((void *)1) && !hpm_resets && !hpms[0xa].state);
    /*
     * No boot display: a monitor that does not assert hot plug, and one behind USB4, which the
     * display probe leaves alone. No host: a data role without a data connection. All are reset.
     */
    hpms[0xa] = (struct hpm){.state = 0, .status = PLUG | SOURCE, .data_status = UFP};
    hpms[0xc] = (struct hpm){.state = 0, .status = PLUG | SOURCE,
                             .data_status = CONN | DP | HPD | USB4};
    hpms[0x8] = (struct hpm){.state = 0, .status = PLUG | SOURCE, .data_status = CONN | DP | USB3};
    assert(!t8152_usb_handoff((void *)1) && hpm_resets == 3);
    assert(hpms[0xa].state == 7 && hpms[0xc].state == 7 && hpms[0x8].state == 7);
    /*
     * The state is what two readings in a row give: reads that fail, a power state misread as
     * the boot one, and a status caught before the attach settled are read again, and a command
     * that is still running is waited for. The reset follows each time.
     */
    hpm_resets = 0;
    hpms[0xc] = hpms[0x8] = (struct hpm){.state = 7};
    hpms[0xa] = (struct hpm){.state = 0, .status = KBD_STATUS, .data_status = KBD_DATA,
                             .read_faults = 2, .busy = 2};
    assert(!t8152_usb_handoff((void *)1) && hpm_resets == 1 && hpms[0xa].state == 7);
    hpms[0xa] = (struct hpm){.state = 0, .status = KBD_STATUS, .data_status = KBD_DATA,
                             .glitches = 1};
    assert(!t8152_usb_handoff((void *)1) && hpm_resets == 2 && hpms[0xa].state == 7);
    hpms[0xa] = (struct hpm){.state = 0, .status = KBD_STATUS, .data_status = KBD_DATA,
                             .unsettled = 1};
    assert(!t8152_usb_handoff((void *)1) && hpm_resets == 3 && hpms[0xa].state == 7);
    /* A state that stays unreadable, or a command that never ends, leaves the controller alone
     * and fails the handoff. */
    hpms[0xa] = (struct hpm){.state = 0, .status = KBD_STATUS, .data_status = KBD_DATA,
                             .read_faults = 100};
    assert(t8152_usb_handoff((void *)1) == -1 && hpm_resets == 3 && !hpms[0xa].state);
    hpms[0xa] = (struct hpm){.state = 0, .status = KBD_STATUS, .data_status = KBD_DATA,
                             .busy = ~0U};
    assert(t8152_usb_handoff((void *)1) == -1 && hpm_resets == 3 && !hpms[0xa].state);
    stuck = false;
    hpms[0xa] = (struct hpm){.state = 7};
    /*
     * A kernel without a driver for them (a disabled one, one on another bus, one on a disabled
     * bus): woken to S0 as before, and never reset.
     */
    nfdt_hpms = hpm_resets = 0;
    fdt_hpm(0x8, SPMI_A0, "disabled");
    fdt_hpm(0xa, SPMI_A1, NULL);
    fdt_hpm(0xc, SPMI_A0, "okay");
    fdt_hpms[2].bus_status = "disabled";
    assert(!t8152_usb_handoff((void *)1) && hpm_wakes == 3 && !hpm_resets);
    assert(!hpms[0xc].state && !hpms[0xa].state && !hpms[0x8].state);
    assert(!t8152_n1_power() && smc_resets == 1);
    assert(!t8152_sdreader_power() && smc_writes == 0);
    assert(!t8152_pcie_prep() && tunables == 3 && peek(0x38c000000 + 4) == 0x101);
    assert(!strcmp(tunable_paths[2], "/arm-io/dart-apcie2"));

    /*
     * The J873g again, its resets sent ahead of the handoff: hpm1 with a keyboard and the empty
     * hpm3 are resetting while something else goes on, hpm0 may have the boot display and is
     * left. usb-drd0, which can be a proxy's console, waits for the handoff.
     */
    world();
    for (unsigned i = 0; i < 4; i++)
        drd(i, "usb-drd,t8152");
    add("/arm-io/nub-spmi-a0", NULL, SPMI_A0, 0, 0, 0);
    hpm("/arm-io/nub-spmi-a0/hpm0", 0xc);
    hpm("/arm-io/nub-spmi-a0/hpm1", 0xa);
    hpm("/arm-io/nub-spmi-a0/hpm3", 0x8);
    fdt_hpm(0x8, SPMI_A0, NULL);
    fdt_hpm(0xa, SPMI_A0, NULL);
    fdt_hpm(0xc, SPMI_A0, NULL);
    assert(!t8152_usb_prep());
    accesses = 0;
    const struct hpm keyboard = {.state = 0, .status = KBD_STATUS, .data_status = KBD_DATA};
    const struct hpm display = {.state = 0, .status = PLUG | SOURCE,
                                .data_status = CONN | DP | HPD};
    hpms[0xa] = keyboard;
    hpms[0xc] = display;
    hpms[0x8] = (struct hpm){.state = 0, .status = 0x10000000};
    t8152_usb_reset_early((void *)1);
    assert(hpm_resets == 2 && hpms[0xa].resetting && hpms[0x8].resetting && hpm_sleeps == 1);
    assert(!accesses && !host(0) && !hpm_wakes);
    /* The handoff only waits for those two. It does not even look at hpm0 again. */
    hpms[0xc].read_faults = 100;
    assert(!t8152_usb_handoff((void *)1) && host(0));
    assert(hpm_resets == 2 && !hpms[0xa].resetting && !hpms[0x8].resetting && hpm_sleeps == 1);
    assert(hpms[0xa].state == 7 && hpms[0x8].state == 7 && hpms[0xc].read_faults == 100);
    /* That counts once: the next handoff looks at every controller. */
    hpms[0xa] = keyboard;
    hpms[0xc] = display;
    hpms[0x8] = (struct hpm){.state = 7};
    assert(!t8152_usb_handoff((void *)1) && hpm_resets == 3 && hpms[0xa].state == 7);
    assert(hpm_sleeps == 3);
    /*
     * The boot fails in between, and the proxy takes over: it can wait for the resets before it
     * wakes the controllers, and a handoff after that starts from the beginning.
     */
    hpms[0xa] = keyboard;
    t8152_usb_reset_early((void *)1);
    assert(hpm_resets == 4 && hpms[0xa].resetting);
    t8152_usb_reset_early_wait();
    assert(!hpms[0xa].resetting && hpms[0xa].state == 7);
    hpms[0xa] = keyboard;
    hpms[0x8] = (struct hpm){.state = 0, .status = 0x10000000};
    assert(!t8152_usb_handoff((void *)1) && hpm_resets == 6);
    assert(hpms[0xa].state == 7 && hpms[0x8].state == 7);
    /* What could not be read early is read again. */
    hpms[0xa] = keyboard;
    hpms[0xa].read_faults = 6;
    hpms[0x8] = (struct hpm){.state = 7};
    t8152_usb_reset_early((void *)1);
    assert(hpm_resets == 6 && !hpms[0xa].read_faults);
    assert(!t8152_usb_handoff((void *)1) && hpm_resets == 7 && hpms[0xa].state == 7);
    /* A controller that does not come back fails the handoff, as without the head start. */
    hpms[0xa] = keyboard;
    t8152_usb_reset_early((void *)1);
    hpms[0xa].resetting = 1000;
    stuck = true;
    assert(t8152_usb_handoff((void *)1) == -1 && hpm_resets == 8);
    stuck = false;
    /* Slow steps between use up the time for the reset: a failed read is still not the last. */
    hpms[0xa] = keyboard;
    t8152_usb_reset_early((void *)1);
    now_us += 10000000;
    hpms[0xa].read_faults = 3;
    assert(!t8152_usb_handoff((void *)1) && hpm_resets == 9 && hpms[0xa].state == 7);
    /* A tree without a driver gets the controllers awake at the handoff, and no reset. */
    nfdt_hpms = 0;
    hpms[0xa] = keyboard;
    t8152_usb_reset_early((void *)1);
    assert(hpm_resets == 9 && !hpm_wakes);
    assert(!t8152_usb_handoff((void *)1) && hpm_wakes == 3 && hpm_resets == 9);

    /* A sibling T8152 board: no usb-drd1, no hub, hpm3 on nub-spmi-a1, SD reader SMC gate. */
    world();
    drd(0, "usb-drd,t8152");
    drd(2, "usb-drd,t8152");
    drd(3, "usb-drd,t8152");
    add("/arm-io/nub-spmi-a0", NULL, SPMI_A0, 0, 0, 0);
    add("/arm-io/nub-spmi-a1", NULL, SPMI_A1, 0, 0, 0);
    hpm("/arm-io/nub-spmi-a0/hpm0", 0xc);
    hpm("/arm-io/nub-spmi-a1/hpm3", 0x8);
    add("/pcie-sdreader-helper", NULL, 0, 0, 0, 0);
    apcie(0x38c000000);
    assert(!t8152_usb_prep());
    assert(!host(1) && host(2) && host(3) && !hpm_wakes);
    assert(peek(aon[1]) == 0x300 && peek(HUB_PIN) == 2);
    /* hpm3's driver is on its own bus; hpm0 has none. */
    fdt_hpm(0x8, SPMI_A1, NULL);
    hpms[0x8].state = 0;
    assert(!t8152_usb_handoff((void *)1) && host(0));
    assert(hpm_wakes == 1 && hpm_resets == 1 && !hpms[0xc].state && hpms[0x8].state == 7);
    assert(!t8152_sdreader_power() && smc_writes == 1);
    assert(!t8152_pcie_prep() && tunables == 2);

    /* Another chip: its DRDs and apcie are not these blocks. Nothing is touched. */
    world();
    for (unsigned i = 0; i < 4; i++)
        add(i == 0 ? "/arm-io/usb-drd0" : i == 1 ? "/arm-io/usb-drd1" :
            i == 2 ? "/arm-io/usb-drd2" : "/arm-io/usb-drd3",
            "usb-drd,t8122", DWC(i), 1, 1, PIPE(i));
    add("/arm-io/nub-spmi-a0", NULL, SPMI_A0, 0, 0, 0);
    hpm("/arm-io/nub-spmi-a0/hpm0", 0xc);
    hub(false);
    apcie(0x690000000);
    assert(!t8152_usb_prep());
    assert(!t8152_usb_handoff((void *)1));
    assert(t8152_n1_power() == -1 && t8152_pcie_prep() == -1);
    assert(!t8152_sdreader_power());
    assert(!accesses && !hpm_wakes && !hpm_resets && !hpm_sleeps && !smc_resets && !smc_writes &&
           !tunables);
    /* A T8152 compatible at another address is not this controller either. */
    world();
    add("/arm-io/usb-drd0", "usb-drd,t8152", DWC(0) + 0x100000, 1, 1, PIPE(0));
    assert(!t8152_usb_handoff((void *)1) && !accesses);

    /* An active-high reset pin: asserted = data 1, released by clearing it. */
    world();
    drd(2, "usb-drd,t8152");
    hub(true);
    poke(HUB_PIN, 3);
    assert(!t8152_usb_prep() && host(2) && peek(HUB_PIN) == 2);
    /* A pin left in another state is not touched. */
    world();
    drd(2, "usb-drd,t8152");
    hub(false);
    poke(HUB_PIN, 0xe);
    assert(t8152_usb_prep() == -1 && peek(HUB_PIN) == 0xe);

    printf("ok\n");
    return 0;
}
'''


def test_t8152_bringup_follows_the_adt(tmp_path):
    for name, text in STUBS.items():
        (tmp_path / name).parent.mkdir(exist_ok=True)
        (tmp_path / name).write_text(text)
    for name in ("bringup_t8152.c", "bringup_t8152.h", "adt_gpio.h", "tps6598x.h"):
        shutil.copy(REPO / "src" / name, tmp_path / name)
    (tmp_path / "harness.c").write_text(HARNESS)
    exe = tmp_path / "t8152_host"
    subprocess.run(host_cc() + ["-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                                "-fsanitize=address,undefined", "-I", str(tmp_path),
                                str(tmp_path / "bringup_t8152.c"), str(tmp_path / "harness.c"),
                                "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
    assert out.stdout.strip().endswith("ok")


def c_function(text, signature):
    start = text.index(signature)
    end, depth = text.index("{", start) + 1, 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


def test_handoff_keeps_what_the_display_probe_takes(tmp_path):
    """The handoff leaves a port controller alone when the boot display may be on its port. That
    is the partner the display probe takes (atc_data_is_dp_sink() in src/dcp/atc_phy.c), so the
    two answers match for every combination of the DATA_STATUS bits either one reads."""
    probe = c_function((REPO / "src/dcp/atc_phy.c").read_text(),
                       "static bool atc_data_is_dp_sink(")
    for name in ("types.h", "i2c.h", "spmi.h"):
        (tmp_path / name).write_text(STUBS[name])
    shutil.copy(REPO / "src/tps6598x.h", tmp_path / "tps6598x.h")
    (tmp_path / "agree.c").write_text(r'''
#include <assert.h>
#include <stdio.h>
#include "types.h"
#include "tps6598x.h"
''' + probe + r'''
int main(void)
{
    static const u32 bits[] = {
        TPS6598X_DATA_CONNECTION, TPS6598X_DATA_USB3_CONNECTION, TPS6598X_DATA_ROLE_UFP,
        TPS6598X_DATA_DP_CONNECTION, TPS6598X_DATA_DP_SINK, TPS6598X_DATA_HPD_LEVEL,
        TPS6598X_DATA_TBT_CONNECTION, TPS6598X_DATA_USB4_CONNECTION,
    };
    unsigned taken = 0;

    for (unsigned set = 0; set < 1U << ARRAY_SIZE(bits); set++) {
        u32 data_status = 0;
        for (unsigned i = 0; i < ARRAY_SIZE(bits); i++)
            if (set & (1U << i))
                data_status |= bits[i];
        assert(tps6598x_dp_display(data_status) == atc_data_is_dp_sink(data_status));
        taken += tps6598x_dp_display(data_status);
    }
    /* DisplayPort with hot plug, free of the three exclusions; the other three bits either way. */
    assert(taken == 8);
    printf("ok\n");
    return 0;
}
''')
    exe = tmp_path / "agree"
    subprocess.run(host_cc() + ["-std=gnu11", "-Wall", "-Wextra", "-Werror", "-I", str(tmp_path),
                                str(tmp_path / "agree.c"), "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
    assert out.stdout.strip() == "ok"
