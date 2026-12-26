# SPDX-License-Identifier: GPL-2.0-only
"""The boot CPU takes no regular IRQ before the AIC driver can acknowledge it.

Ways this can fail:
- exception_initialize() unmasks IRQ on the cold boot CPU, so an IRQ pending before
  aic_init() reaches aic_ack() through a NULL aic.
- The fix masks more than IRQ, losing early FIQ (timers, fast IPI) or SError diagnosis.
- The secondary, T8152, live-SPTM-guest or S2R-wake masks change.
- The boot CPU, back from a power cycle under a sleeping guest, is taken for a cold boot.
- A secondary is taken for that boot CPU because its cycle is armed.
- aic_init() fails a lookup but leaves aic pointing at a driver with no base.
- aic_init() succeeds without reporting it, leaving the boot CPU's IRQ masked for good.
- A failed reinitialization stores NULL to aic or mutates the descriptor other CPUs hold.
- AIC1/2/3 reads MMIO at a missing, unaligned, negative, or out-of-window register offset.
- The EL3 -> EL1h trampoline erets with IRQ (or any DAIF bit) unmasked before EL1 vectors.
- aura_main() unmasks IRQ before aic_init(), or after aic_init() failed.
"""

from pathlib import Path
import os
import re
import subprocess

from host_compiler import host_cc


REPO = Path(os.environ.get("AURA_IRQ_SOURCE", Path(__file__).resolve().parents[2]))

DAIF_F, DAIF_I, DAIF_A, DAIF_D = 1 << 6, 1 << 7, 1 << 8, 1 << 9


def compile_and_run(tmp_path, name, source):
    binary = tmp_path / name
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
         "-Wno-format", "-I", str(REPO / "src"), "-x", "c", "-", "-o", str(binary)],
        input=source, text=True, check=True,
    )
    return subprocess.run([str(binary)], check=True, text=True, capture_output=True).stdout


def function(source, start, end):
    begin = source.index(start)
    return source[begin:source.index(end, begin)]


def test_exception_initialize_daif_policy(tmp_path):
    body = function((REPO / "src/exception.c").read_text(), "void exception_initialize(void)",
                    "void exception_shutdown(void)")
    harness = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint64_t u64;
enum { UNCORE_NONE, UNCORE_V1, UNCORE_V2 };
enum { T8152 = 0x8152, T6031 = 0x6031 };
#define IPI_SR_PENDING 1
#define sysop(op) ((void)0)
#define reg_clr(reg, bits) ((void)0)
static u64 daif = ~0ull;
static void msr_record(const char *reg, u64 val) { if (!strcmp(reg, "DAIF")) daif = val; }
/* Like the real msr(): a statement expression, which exception_initialize() relies on. */
#define msr(reg, val) ({ u64 __val = (u64)val; msr_record(#reg, __val); })
#define BIT(n) (1ull << (n))
static char _vectors_start[1], _el1_vectors_start[1];
static struct { bool fast_ipi; int uncore_version; } features, *cpu_features = &features;
static bool el2 = true, boot, s2r, cycle, sptm_virt_guest_live;
static int chip_id = T6031;
static bool in_el3(void) { return false; }
static bool in_el2(void) { return el2; }
static bool is_boot_cpu(void) { return boot; }
static bool smp_s2r_published(void) { return s2r; }
static bool smp_cycle_boot_armed(void) { return cycle; }
''' + body + r'''
static void run(const char *name, bool b, int chip, bool live, bool wake)
{
    boot = b; chip_id = chip; sptm_virt_guest_live = live; s2r = wake; daif = ~0ull;
    exception_initialize();
    printf("%s %llu\n", name, (unsigned long long)daif);
}
int main(void)
{
    run("boot", true, T6031, false, false);
    run("secondary", false, T6031, false, false);
    run("t8152_boot", true, T8152, false, false);
    run("sptm_live_boot", true, T6031, true, false);
    run("s2r_boot", true, T6031, false, true);
    run("s2r_secondary", false, T6031, false, true);
    cycle = true;
    run("cycle_boot", true, T6031, false, false);
    run("cycle_secondary", false, T6031, false, false);
    return 0;
}
'''
    out = dict(line.split() for line in compile_and_run(tmp_path, "exc", harness).splitlines())
    daif = {k: int(v) for k, v in out.items()}
    assert daif["boot"] == DAIF_I  # IRQ waits for the AIC; FIQ, SError and debug stay open
    for name in ("secondary", "t8152_boot", "sptm_live_boot", "cycle_secondary"):
        assert daif[name] == DAIF_F | DAIF_I, name
    for name in ("s2r_boot", "s2r_secondary", "cycle_boot"):
        assert daif[name] == DAIF_F | DAIF_I | DAIF_A | DAIF_D, name


def test_aic_init_publishes_only_validated_descriptors(tmp_path):
    source = (REPO / "src/aic.c").read_text()
    real = function(source, "#define MASK_REG", "void aic_set_sw(")
    harness = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "aic.h"
#include "aic_regs.h"
#define sysop(op) __asm__ volatile("" ::: "memory")
static void *adt;
static int node_ret, reg_ret, mmio_reads;
static const char *compat;
static u32 mmio_cap0, mmio_max;
static struct { const char *name; u64 val; bool present; } props[8]; /* little-endian: fits u32 and u64 props */
static u32 read32(u64 addr)
{
    mmio_reads++;
    if (addr == 0x2e100000 + 0x14) return mmio_cap0;
    if (addr == 0x2e100000 + 0x18) return mmio_max;
    if (addr == 0x2e100000 + AIC2_CAP0) return mmio_cap0;
    if (addr == 0x2e100000 + AIC2_MAXNUMIRQ) return mmio_max;
    assert(!"MMIO read at an unvalidated offset");
    return 0;
}
static void mask32(u64 addr, u32 clr, u32 set) {}
static int adt_path_offset_trace(void *a, const char *p, int *path) { return node_ret; }
static bool adt_is_compatible(void *a, int node, const char *c) { return !strcmp(c, compat); }
static u64 reg_window_size = 0x10000;
static int adt_get_reg(void *a, int *path, const char *p, int i, u64 *base, u64 *size)
{
    if (reg_ret)
        return reg_ret;
    *base = 0x2e100000;
    if (size)
        *size = reg_window_size;
    return 0;
}
static int adt_getprop_copy(void *a, int node, const char *name, void *val, size_t len)
{
    for (unsigned i = 0; i < sizeof(props) / sizeof(props[0]); i++)
        if (props[i].name && !strcmp(props[i].name, name)) {
            if (!props[i].present)
                return -1;
            memcpy(val, &props[i].val, len);
            return len;
        }
    return -1;
}
static const void *adt_getprop(void *a, int node, const char *name, u32 *len) { return NULL; }
#define ADT_GETPROP(adt, node, name, val) adt_getprop_copy(adt, node, name, (val), sizeof(*(val)))
""" + real + r"""
static void ok_adt(const char *c)
{
    static const char *names[] = {"aic-iack-offset", "cap0-offset", "maxnumirq-offset",
                                  "extint-baseaddress"};
    static const u32 vals[] = {0xc000, 0x14, 0x18, 0x10000};
    memset(props, 0, sizeof(props));
    for (int i = 0; i < 4; i++)
        props[i].name = names[i], props[i].val = vals[i], props[i].present = true;
    compat = c; node_ret = 0; reg_ret = 0; reg_window_size = 0x10000; mmio_reads = 0;
    mmio_cap0 = (1u << 24) | 0x3a0; /* two dies, 0x3a0 IRQs each */
    mmio_max = (1u << 24) | 0x400;
}
static void drop(const char *name)
{
    for (int i = 0; i < 8; i++)
        if (props[i].name && !strcmp(props[i].name, name))
            props[i].present = false;
}
/* A failing attempt must neither publish nor touch what is published. */
static void fails(struct aic *prev, int reads)
{
    struct aic snap;
    if (prev)
        snap = *prev;
    assert(!aic_init());
    assert(aic == prev);
    if (prev)
        assert(!memcmp(&snap, prev, sizeof(snap)));
    assert(mmio_reads == reads);
}
int main(void)
{
    /* First boot failures leave aic NULL. */
    ok_adt("aic,3"); node_ret = -1; fails(NULL, 0);
    ok_adt("aic,9"); fails(NULL, 0);
    ok_adt("aic,3"); reg_ret = -1; fails(NULL, 0);
    ok_adt("aic,3"); drop("cap0-offset"); fails(NULL, 0);
    ok_adt("aic,3"); drop("maxnumirq-offset"); fails(NULL, 0);
    ok_adt("aic,3"); props[1].val = (u32)-4; fails(NULL, 0); /* negative cap0-offset */
    ok_adt("aic,3"); props[1].val = 0x15; fails(NULL, 0); /* unaligned cap0-offset */
    ok_adt("aic,3"); props[2].val = 0x10000; fails(NULL, 0); /* maxnumirq past reg_size */
    ok_adt("aic,3"); props[0].val = 0xfffd; fails(NULL, 0); /* unaligned event offset */
    ok_adt("aic,3"); reg_window_size = 0x18; fails(NULL, 0); /* maxnumirq at 0x18 doesn't fit */
    ok_adt("aic,1"); reg_window_size = AIC_INFO + 3; fails(NULL, 0); /* AIC_INFO doesn't fit */
    ok_adt("aic,1"); reg_window_size = AIC_EVENT + 3; fails(NULL, 0); /* AIC_INFO fits, AIC_EVENT doesn't */

    ok_adt("aic,3");
    assert(aic_init());
    struct aic *first = aic;
    assert(first && first->version == 3 && first->base == 0x2e100000);
    assert(first->nr_die == 2 && first->nr_irq == 0x3a0 && first->max_irq == 0x400);
    assert(first->regs.event == 0xc000 && first->regs.config == 0x10000);
    assert(mmio_reads == 2);

    /* Every reinitialization failure keeps the published descriptor, byte for byte. */
    ok_adt("aic,3"); drop("aic-iack-offset"); fails(first, 0);
    ok_adt("aic,3"); drop("cap0-offset"); fails(first, 0);
    ok_adt("aic,3"); drop("maxnumirq-offset"); fails(first, 0);
    ok_adt("aic,3"); drop("extint-baseaddress"); fails(first, 2);
    ok_adt("aic,3"); mmio_max = AIC_MAX_HW_NUM + 1; fails(first, 2);
    ok_adt("aic,3"); mmio_cap0 = 0; fails(first, 2);
    ok_adt("aic,3"); mmio_cap0 = 4u << 24 | 1; fails(first, 2);
    ok_adt("aic,3"); reg_ret = -1; fails(first, 0);

    /* A successful reinitialization publishes the other slot; the old one stays intact. */
    struct aic snap = *first;
    ok_adt("aic,2");
    assert(aic_init());
    assert(aic && aic != first && aic->version == 2 && aic->regs.config == 0x10000);
    assert(!memcmp(&snap, first, sizeof(snap)));
    assert(aic3.cap0_offset == -1 && aic3.maxnumirq_offset == -1 && aic3.base == 0);

    ok_adt("aic,1"); mmio_cap0 = 0;
    assert(aic_init() && aic == first && aic->version == 1 && aic->max_irq == AIC1_MAX_IRQ);
    puts("ok");
    return 0;
}
"""
    assert compile_and_run(tmp_path, "aic", harness).splitlines()[-1] == "ok"
    assert re.search(r"^bool aic_init\(void\);$", (REPO / "src/aic.h").read_text(), re.M)


def test_el3_trampoline_keeps_daif_masked():
    source = (REPO / "src/start.S").read_text()
    tramp = function(source, "el3_eret_to_el1:", "\n    eret")
    spsr = re.findall(r"mov x8, #(0x[0-9a-f]+)[^\n]*\n\s*msr spsr_el3, x8", tramp)
    assert len(spsr) == 1 and len(re.findall(r"msr spsr_el3", source)) == 1
    assert int(spsr[0], 16) == 0x3c5  # EL1h with D, A, I and F masked


def test_aura_main_unmasks_irq_only_after_aic_init():
    source = (REPO / "src/main.c").read_text()
    main = function(source, "void aura_main(void)", "\n}\n")
    assert "daif" not in source.replace(main, "").lower()
    gate = re.search(r"mmu_init\(\);\n\s*if \(aic_init\(\)\)\n\s*sysop\(\"msr daifclr, 2\"\);", main)
    assert gate, "IRQ must be unmasked only by a successful aic_init() after mmu_init()"
    assert main.lower().count("daif") == 1
