# SPDX-License-Identifier: GPL-2.0-only
"""Check the HPM index bounds and guest USB-C handoff."""

from pathlib import Path
import subprocess

from host_compiler import host_cc


def test_hpm_restore_index_bounds(tmp_path):
    source = (Path(__file__).resolve().parents[2] / "src/usb.c").read_text()
    idx = source[source.index("static int hpm_idx("):source.index("static bool usb_init_match(")]
    restore = source[source.index("static bool usb_hpm_restore_irqs_match("):
                     source.index("void usb_hpm_restore_irqs(")]
    attach = source[source.index("static int usb_hpm_fresh_attach_one("):
                    source.index("void usb_hpm_fresh_attach(")]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
#define FIRST_USB_IODEV 0
#define USB_IODEV_COUNT 4
#define IODEV_USB0 5
typedef struct { bool valid; } tps6598x_irq_state_t;
static tps6598x_irq_state_t tps6598x_irq_state[USB_IODEV_COUNT];
static int iodev_get_usage(int dev) { return dev == IODEV_USB0; }

static int node_offset, type_len;
static u32 port_type;
#define adt_path_offset(tree, path) (assert(!strcmp(path, "/arm-io/spmi/hpm3")), node_offset)
#define ADT_GETPROP(tree, n, key, out) \
    (assert((n) >= 0 && !strcmp(key, "port-type")), *(out) = port_type, type_len)
typedef struct { int resets, waits, powerups, restores; } tps6598x_dev_t;
static int tps6598x_cold_reset(tps6598x_dev_t *dev) { dev->resets++; return 0; }
static int tps6598x_wait_app(tps6598x_dev_t *dev, unsigned ms)
{ assert(ms); dev->waits++; return 0; }
static int tps6598x_powerup(tps6598x_dev_t *dev) { dev->powerups++; return 0; }
static int tps6598x_restore_irqs(tps6598x_dev_t *dev, tps6598x_irq_state_t *state)
{
    assert(state == &tps6598x_irq_state[3]);
    dev->restores++;
    return 0;
}
''' + idx + restore + attach + r'''
static void handoff(int offset, u32 type, int len, bool reset)
{
    tps6598x_dev_t dev = {0};
    node_offset = offset;
    port_type = type;
    type_len = len;
    bool force = false;
    char path[] = "/arm-io/spmi/hpm3";
    assert(usb_hpm_restore_irqs_match(path, &force));
    assert(!usb_hpm_fresh_attach_one(path, &dev, &force));
    assert(dev.resets == reset && dev.waits == reset && dev.powerups == reset);
    assert(dev.restores == 1);
}
int main(void)
{
    bool force = true;
    tps6598x_irq_state[3].valid = true;
    assert(usb_hpm_restore_irqs_match("/arm-io/hpm3", &force));
    assert(!usb_hpm_restore_irqs_match("/arm-io/hpm4", &force));
    assert(!usb_hpm_restore_irqs_match("/arm-io/hpm9", &force));
    assert(!usb_hpm_restore_irqs_match("/arm-io/hpmx", &force));
    force = false;
    tps6598x_irq_state[0].valid = true;
    assert(!usb_hpm_restore_irqs_match("/arm-io/hpm0", &force)); /* proxy */
    assert(!usb_hpm_restore_irqs_match("/arm-io/hpm1", &force)); /* no saved mask */
    handoff(1, 2, 4, true);    /* USB-C */
    handoff(1, 17, 4, false);  /* MagSafe */
    handoff(1, 2, -1, false);  /* absent port-type */
    handoff(1, 2, -20, false); /* malformed port-type */
    handoff(-1, 2, 4, false);  /* missing node */
    return 0;
}
'''
    binary = tmp_path / "usb-hpm-bounds"
    subprocess.run([*host_cc(), "-DSPTM_VIRT=1", "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-x", "c", "-", "-o", str(binary)], input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)
