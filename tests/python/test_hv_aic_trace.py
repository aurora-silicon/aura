# SPDX-License-Identifier: GPL-2.0-only
"""HV AIC IRQ tracing validates controller presence, die/IRQ bounds, and decoded events.

Ways this can fail:
- hv_trace_irq() dereferences aic or divides by aic->max_irq before checking aic or geometry.
- hv_trace_irq() bounds die by max_irq instead of min(aic->nr_die, AIC_MAX_DIES), or fails on
  flat ranges crossing a die boundary.
- trace_aic_event() dereferences NULL aic, accepts die == AIC_MAX_DIES / die >= aic->nr_die,
  or indexes trace_hw_num[][] past AIC_MAX_HW_NUM / aic->max_irq.
"""

from pathlib import Path
import os
import subprocess

from host_compiler import host_cc


REPO = Path(os.environ.get("AURA_HV_AIC_SOURCE", Path(__file__).resolve().parents[2]))


def compile_and_run(tmp_path, name, source):
    binary = tmp_path / name
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
         "-I", str(REPO / "src"), "-x", "c", "-", "-o", str(binary)],
        input=source, text=True, check=True,
    )
    return subprocess.run([str(binary)], check=True, text=True, capture_output=True).stdout


def test_hv_aic_trace_bounds_and_event_decoding(tmp_path):
    source = (REPO / "src/hv/hv_aic.c").read_text()
    real = source[source.index("#define IRQTRACE_IRQ"):]
    harness = r"""
#include <assert.h>
#include <stdio.h>
#include "aic.h"
#include "aic_regs.h"
#define dprintf(...) ((void)0)
#define EVT_IRQTRACE 1
struct exc_info;
struct hv_evt_irqtrace { u32 flags; u16 type, num; };
typedef bool hook_fn(struct exc_info *, u64, u64 *, bool, int);
#define min(a, b) ((a) < (b) ? (a) : (b))
static int hooks, emitted;
static struct hv_evt_irqtrace last_evt;
static void hv_wdt_suspend(void) {}
static void hv_wdt_resume(void) {}
static void uartproxy_send_event(int t, void *e, size_t l)
{
    assert(t == EVT_IRQTRACE && l == sizeof(last_evt));
    last_evt = *(struct hv_evt_irqtrace *)e;
    emitted++;
}
static bool hv_pa_rw(struct exc_info *c, u64 a, u64 *v, bool w, int width) { return true; }
static void hv_map_hook(u64 a, hook_fn *fn, u64 size) { hooks++; }
struct aic *aic;
bool hv_trace_irq(u32 type, u32 num, u32 count, u32 flags);
""" + real + r"""
int main(void)
{
    /* Missing controller: reject trace setup and ignore event callback safely. */
    aic = NULL;
    assert(!hv_trace_irq(AIC_EVENT_TYPE_HW, 5, 1, 1));
    assert(!hv_trace_irq(AIC_EVENT_TYPE_IPI, 5, 1, 1));
    u64 ev_null = FIELD_PREP(AIC_EVENT_TYPE, AIC_EVENT_TYPE_HW) | FIELD_PREP(AIC_EVENT_DIE, 0) |
                  FIELD_PREP(AIC_EVENT_NUM, 5);
    assert(trace_aic_event(NULL, 0x2e10c000, &ev_null, false, 2));
    assert(hooks == 0 && emitted == 0);

    /* Zero geometry must be rejected before division. */
    static struct aic zero_dies = {.base = 0x2e100000, .nr_die = 0, .max_irq = 0x400};
    static struct aic zero_irqs = {.base = 0x2e100000, .nr_die = 2, .max_irq = 0};
    aic = &zero_dies;
    assert(!hv_trace_irq(AIC_EVENT_TYPE_HW, 0, 1, 1));
    aic = &zero_irqs;
    assert(!hv_trace_irq(AIC_EVENT_TYPE_HW, 0, 1, 1));
    assert(hooks == 0);

    /* Two populated dies, 0x400 IRQs per die. */
    static struct aic a = {.base = 0x2e100000,
                           .nr_die = 2,
                           .max_irq = 0x400,
                           .regs = {.reg_size = 0x8000, .event = 0xc000}};
    aic = &a;
    assert(!hv_trace_irq(AIC_EVENT_TYPE_HW, 2 * 0x400, 1, 1));      /* past nr_die */
    assert(!hv_trace_irq(AIC_EVENT_TYPE_HW, 2 * 0x400 - 1, 2, 1));  /* count past total */
    assert(!hv_trace_irq(AIC_EVENT_TYPE_HW, 0, 0xffffffffu, 1));    /* huge count */
    assert(hv_trace_irq(AIC_EVENT_TYPE_HW, 0x3ff, 2, 1));           /* crosses die 0 -> die 1 */
    assert(trace_hw_num[0][0x3ff / 32] == (1u << 31));
    assert(trace_hw_num[1][0] == 1u);
    assert(hv_trace_irq(AIC_EVENT_TYPE_HW, 0x400 + 7, 1, 1));
    assert(trace_hw_num[1][0] == ((1u << 7) | 1u));

    /* Callback ignores out-of-range hardware IRQ numbers and unpopulated dies without OOB read. */
    u64 ev_oob_irq = FIELD_PREP(AIC_EVENT_TYPE, AIC_EVENT_TYPE_HW) |
                     FIELD_PREP(AIC_EVENT_DIE, 0) | FIELD_PREP(AIC_EVENT_NUM, 0xffff);
    assert(trace_aic_event(NULL, a.base + a.regs.event, &ev_oob_irq, false, 2));
    u64 ev_edge_irq = FIELD_PREP(AIC_EVENT_TYPE, AIC_EVENT_TYPE_HW) |
                      FIELD_PREP(AIC_EVENT_DIE, 0) | FIELD_PREP(AIC_EVENT_NUM, 0x400);
    assert(trace_aic_event(NULL, a.base + a.regs.event, &ev_edge_irq, false, 2));
    u64 ev_oob_die = FIELD_PREP(AIC_EVENT_TYPE, AIC_EVENT_TYPE_HW) |
                     FIELD_PREP(AIC_EVENT_DIE, 2) | FIELD_PREP(AIC_EVENT_NUM, 0);
    assert(trace_aic_event(NULL, a.base + a.regs.event, &ev_oob_die, false, 2));
    u64 ev_max_die = FIELD_PREP(AIC_EVENT_TYPE, AIC_EVENT_TYPE_HW) |
                     FIELD_PREP(AIC_EVENT_DIE, AIC_MAX_DIES) | FIELD_PREP(AIC_EVENT_NUM, 0);
    assert(trace_aic_event(NULL, a.base + a.regs.event, &ev_max_die, false, 2));
    assert(emitted == 0);

    /* Valid event on die 1, IRQ 7 emits flat IRQ 0x407. */
    u64 ev_ok = FIELD_PREP(AIC_EVENT_TYPE, AIC_EVENT_TYPE_HW) | FIELD_PREP(AIC_EVENT_DIE, 1) |
                FIELD_PREP(AIC_EVENT_NUM, 7);
    assert(trace_aic_event(NULL, a.base + a.regs.event, &ev_ok, false, 2));
    assert(emitted == 1 && last_evt.type == AIC_EVENT_TYPE_HW && last_evt.num == 0x407);

    /* Clearing a traced range disables emission. */
    assert(hv_trace_irq(AIC_EVENT_TYPE_HW, 0x400 + 7, 1, 0));
    assert(trace_aic_event(NULL, a.base + a.regs.event, &ev_ok, false, 2));
    assert(emitted == 1);
    assert(hooks == 1);
    puts("ok");
    return 0;
}
"""
    assert compile_and_run(tmp_path, "hvaic", harness).splitlines()[-1] == "ok"
