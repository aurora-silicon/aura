# SPDX-License-Identifier: GPL-2.0-only
"""src/j873.c runs on what the ADT describes, not on a board id.

src/j873.c is built on the host against stub headers (a sparse MMIO model and a table-driven ADT)
and run against four ADTs: the J873g's, a sibling T8152 board with fewer ports and no hub, another
chip's, and an active-high hub reset pin.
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
u32 read32(u64 addr);
void write32(u64 addr, u32 val);
u32 mask32(u64 addr, u32 clear, u32 set);
static inline u32 set32(u64 a, u32 s) { return mask32(a, 0, s); }
static inline u32 clear32(u64 a, u32 c) { return mask32(a, c, 0); }
int poll32(u64 addr, u32 mask, u32 target, u32 timeout);
static inline void mdelay(int ms) { (void)ms; }
static inline void udelay(int us) { (void)us; }
/* The harness sets each awaited register before the wait, so a deadline expires at once */
static inline u64 timeout_calculate(u32 usec) { return usec; }
static inline bool timeout_expired(u64 timeout) { (void)timeout; return true; }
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
    "tps6598x.h": "#pragma once\n#include \"spmi.h\"\ntypedef struct tps tps6598x_dev_t;\n"
                  "tps6598x_dev_t *tps6598x_init_spmi(const char *path, spmi_dev_t *spmi);\n"
                  "int tps6598x_powerup(tps6598x_dev_t *dev);\n",
    "tunables.h": "#pragma once\nint tunables_apply_local(const char *path, const char *prop, u32 idx);\n",
}

HARNESS = r'''
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "adt_gpio.h"
#include "j873.h"
#include "smc.h"
#include "spmi.h"
#include "tps6598x.h"
#include "utils.h"

void *adt = (void *)1;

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
};
static struct node nodes[32];
static unsigned nnodes;
static unsigned hpm_wakes, smc_resets, smc_writes, tunables;
static const char *tunable_paths[8];

static void add(const char *path, const char *compat, u64 r0, u64 r1, u64 r2, u64 r3)
{
    nodes[nnodes++] = (struct node){path, compat, {r0, r1, r2, r3}, false, {0, false}};
}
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
    (void)a; (void)node; (void)name; (void)lenp;
    return NULL;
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
spmi_dev_t *spmi_init(const char *node) { (void)node; return (spmi_dev_t *)1; }
void spmi_shutdown(spmi_dev_t *dev) { (void)dev; }
tps6598x_dev_t *tps6598x_init_spmi(const char *path, spmi_dev_t *spmi)
{
    (void)spmi;
    assert(adt_path_offset(adt, path) >= 0); /* only port controllers the ADT has */
    return malloc(1);
}
int tps6598x_powerup(tps6598x_dev_t *dev) { (void)dev; hpm_wakes++; return 0; }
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

/* Controller i's register blocks (the j873.c table) and iBoot's cold state for them. */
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
    add("/arm-io/nub-spmi-a0/hpm0", NULL, 0, 0, 0, 0);
    add("/arm-io/nub-spmi-a0/hpm1", NULL, 0, 0, 0, 0);
    add("/arm-io/nub-spmi-a0/hpm3", NULL, 0, 0, 0, 0);
    hub(false);
    apcie(0x38c000000);
    add("/arm-io/dart-apcie2", NULL, 0, 0, 0, 0);
    assert(!j873_usb_prep());
    assert(!host(0) && host(1) && host(2) && host(3));
    assert(hpm_wakes == 2 && peek(HUB_PIN) == 3);
    assert(!j873_usb_prep_host0() && host(0) && hpm_wakes == 3);
    hpm_wakes = 0;
    j873_usb_wake_hpms();
    assert(hpm_wakes == 3);
    assert(!j873_n1_power() && smc_resets == 1);
    assert(!j873_sdreader_power() && smc_writes == 0);
    assert(!j873_pcie_prep() && tunables == 3 && peek(0x38c000000 + 4) == 0x101);
    assert(!strcmp(tunable_paths[2], "/arm-io/dart-apcie2"));

    /* A sibling T8152 board: no usb-drd1, no hub, hpm3 on nub-spmi-a1, SD reader SMC gate. */
    world();
    drd(0, "usb-drd,t8152");
    drd(2, "usb-drd,t8152");
    drd(3, "usb-drd,t8152");
    add("/arm-io/nub-spmi-a0/hpm0", NULL, 0, 0, 0, 0);
    add("/arm-io/nub-spmi-a1/hpm3", NULL, 0, 0, 0, 0);
    add("/pcie-sdreader-helper", NULL, 0, 0, 0, 0);
    apcie(0x38c000000);
    assert(!j873_usb_prep());
    assert(!host(1) && host(2) && host(3) && hpm_wakes == 1);
    assert(peek(aon[1]) == 0x300 && peek(HUB_PIN) == 2);
    assert(!j873_usb_prep_host0() && host(0) && hpm_wakes == 2);
    hpm_wakes = 0;
    j873_usb_wake_hpms();
    assert(hpm_wakes == 2);
    assert(!j873_sdreader_power() && smc_writes == 1);
    assert(!j873_pcie_prep() && tunables == 2);

    /* Another chip: its DRDs and apcie are not these blocks. Nothing is touched. */
    world();
    for (unsigned i = 0; i < 4; i++)
        add(i == 0 ? "/arm-io/usb-drd0" : i == 1 ? "/arm-io/usb-drd1" :
            i == 2 ? "/arm-io/usb-drd2" : "/arm-io/usb-drd3",
            "usb-drd,t8122", DWC(i), 1, 1, PIPE(i));
    add("/arm-io/nub-spmi-a0/hpm0", NULL, 0, 0, 0, 0);
    hub(false);
    apcie(0x690000000);
    assert(!j873_usb_prep());
    assert(j873_usb_prep_host0() == -1);
    j873_usb_wake_hpms();
    assert(j873_n1_power() == -1 && j873_pcie_prep() == -1);
    assert(!j873_sdreader_power());
    assert(!accesses && !hpm_wakes && !smc_resets && !smc_writes && !tunables);
    /* A T8152 compatible at another address is not this controller either. */
    world();
    add("/arm-io/usb-drd0", "usb-drd,t8152", DWC(0) + 0x100000, 1, 1, PIPE(0));
    assert(j873_usb_prep_host0() == -1 && !accesses);

    /* An active-high reset pin: asserted = data 1, released by clearing it. */
    world();
    drd(2, "usb-drd,t8152");
    hub(true);
    poke(HUB_PIN, 3);
    assert(!j873_usb_prep() && host(2) && peek(HUB_PIN) == 2);
    /* A pin left in another state is not touched. */
    world();
    drd(2, "usb-drd,t8152");
    hub(false);
    poke(HUB_PIN, 0xe);
    assert(j873_usb_prep() == -1 && peek(HUB_PIN) == 0xe);

    printf("ok\n");
    return 0;
}
'''


def test_j873_follows_the_adt(tmp_path):
    for name, text in STUBS.items():
        (tmp_path / name).write_text(text)
    for name in ("j873.c", "j873.h", "adt_gpio.h"):
        shutil.copy(REPO / "src" / name, tmp_path / name)
    (tmp_path / "harness.c").write_text(HARNESS)
    exe = tmp_path / "j873_host"
    subprocess.run(host_cc() + ["-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                                "-fsanitize=address,undefined", "-I", str(tmp_path),
                                str(tmp_path / "j873.c"), str(tmp_path / "harness.c"), "-o",
                                str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
    assert out.stdout.strip().endswith("ok")
