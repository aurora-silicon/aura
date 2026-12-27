# SPDX-License-Identifier: MIT
"""A core's guest timers across a sleep of the SoC (src/hv/windows/hv_s2r_soc.h, 13 and 29).

Firmware leaves the physical timer on and expired on every core but the boot core.  Windows never
uses that timer.  The interrupt of a timer the guest has no handler for stays active for good and
blocks every tick of the clock after it: Windows would stand still without a crash.  The functions
under test are compiled from the source, on a model of one core's registers.
"""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"


def fn(name, text):
    """The whole definition of a function."""
    m = re.search(r"^(?:static )?[\w ]*\b%s\([^;{]*\)\n\{.*?^\}\n" % name, text, re.M | re.S)
    assert m, name
    return m.group(0)


MODEL = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "hv_s2r_soc.h"

typedef uint32_t u32;
typedef uint64_t u64;
#define ENABLE_VGIC_MODULE
#define BIT(n) (1ULL << (n))
#define MAX_CPUS 10
#define HZ 1000000000ULL
#define HV_VGIC_TIMER_P_INTID 17
#define HV_VGIC_TIMER_V_INTID 18

static u64 CNTP_CVAL_EL02, CNTV_CVAL_EL02;
#define mrs(r) (r)

struct gicv3_cpuif { bool valid; };
struct hv_t8152_cpuif_aux { u64 stale_cval_p, stale_cval_v; bool stale_p, stale_v; };
static struct gicv3_cpuif t8152_cpuif[MAX_CPUS];
static struct hv_t8152_cpuif_aux t8152_cpuif_aux[MAX_CPUS];
static u32 redist, pended;
static int self;

static u64 smp_id(void) { return self; }
static bool hv_soft_gic_cpuif(void) { return true; }
static bool hv_t8152_gic(void) { return false; }
static void hv_t8152_gic_timer_pend(bool p, u32 i) { (void)p; (void)i; assert(0); }
static u32 hv_vgic3_redist_enabled0(int cpu) { (void)cpu; return redist; }
static void hv_gic_cpuif_set_pending(u32 intid) { pended |= BIT(intid); }

enum { HV_VCPU_REG_CNTP_CVAL_EL02, HV_VCPU_REG_CNTVOFF_EL2, HV_VCPU_REG_COUNT };
struct s2r_cpu {
    struct { u64 v_CNTP_CVAL_EL0, v_CNTV_CVAL_EL0; } el2;
    struct { unsigned long long reg[HV_VCPU_REG_COUNT]; } guest;
};
static void dc_cvac_range(void *p, size_t n) { (void)p; (void)n; }

FUNCTIONS

static bool timer_gets(bool physical)
{
    pended = 0;
    hv_gic_cpuif_timer_pend(physical);
    return pended != 0;
}

/* The core sleeps @s seconds with the counter stopped: its registers saved, shifted, put back. */
static void sleeps(u64 s)
{
    static struct s2r_cpu c;

    c.guest.reg[HV_VCPU_REG_CNTP_CVAL_EL02] = CNTP_CVAL_EL02;
    s2r_cpu_shift(self, &c, -(s * HZ));
    CNTP_CVAL_EL02 = c.guest.reg[HV_VCPU_REG_CNTP_CVAL_EL02];
}

static void inherit(u64 cval)
{
    CNTP_CVAL_EL02 = cval;
    t8152_cpuif[self] = (struct gicv3_cpuif){.valid = true};
    t8152_cpuif_aux[self] = (struct hv_t8152_cpuif_aux){.stale_p = true, .stale_cval_p = cval};
}

int main(void)
{
    self = 3;
    for (int known = 0; known < 2; known++) {
        redist = known ? BIT(HV_VGIC_TIMER_V_INTID) | 0xff : 0;

        /* firmware's: refused before the sleep, and after it, and after the next */
        inherit(9 * HZ);
        assert(!timer_gets(true));
        sleeps(368);
        assert(CNTP_CVAL_EL02 == 9 * HZ);
        assert(!timer_gets(true));
        sleeps(4);
        assert(!timer_gets(true) && t8152_cpuif_aux[self].stale_p);
        assert(timer_gets(false)); /* the guest's clock */
    }

    /* a guest that does use it: on at the redistributor, its own value, moved with the counter */
    redist |= BIT(HV_VGIC_TIMER_P_INTID);
    CNTP_CVAL_EL02 = 1000 * HZ;
    sleeps(300);
    assert(CNTP_CVAL_EL02 == 700 * HZ && !t8152_cpuif_aux[self].stale_p && timer_gets(true));

    /* and one that ends up at firmware's value by the shift is still the guest's */
    inherit(0);
    CNTP_CVAL_EL02 = 5 * HZ;
    sleeps(300);
    assert(CNTP_CVAL_EL02 == 0 && timer_gets(true));

    /* off at the redistributor: not delivered, whoever set it */
    redist &= ~(u32)BIT(HV_VGIC_TIMER_P_INTID);
    assert(!timer_gets(true));
    assert(!hv_gic_cpuif_timer_inherited(-1, 0) && !hv_gic_cpuif_timer_inherited(MAX_CPUS, 0));
    printf("ok\n");
    return 0;
}
"""


def test_a_timer_the_guest_does_not_use_stays_quiet_after_a_sleep(tmp_path):
    gic = (WIN / "hv_exc_gic.c").read_text()
    cpu = (WIN / "hv_s2r_cpu.c").read_text()
    functions = "\n".join(fn(n, t) for n, t in (
        ("hv_gic_cpuif_ppi_on", gic), ("hv_gic_cpuif_timer_pend", gic),
        ("hv_gic_cpuif_timer_inherited", gic), ("s2r_cpu_shift", cpu)))
    (tmp_path / "t.c").write_text(MODEL.replace("FUNCTIONS", functions))
    exe = tmp_path / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Werror", "-Wno-incompatible-pointer-types",
                    f"-I{WIN}", str(tmp_path / "t.c"), "-o", str(exe)], check=True)
    run = subprocess.run([str(exe)], capture_output=True, text=True)
    assert run.returncode == 0 and run.stdout.strip() == "ok", run.stdout + run.stderr


def test_every_saved_core_is_shifted_as_itself():
    cpu = (WIN / "hv_s2r_cpu.c").read_text()
    saved = fn("hv_s2r_cpu_shift_saved", cpu)
    assert "s2r_cpu_shift(i, s2r_cpus[i], add)" in saved
    assert "s2r_cpu_shift(boot_cpu_idx, s2r_boot, add)" in saved


def test_the_guests_own_compare_value_goes_through_the_skew():
    """hv_s2r_clock.h, 6: a write less the skew, a read plus it, the relative one untouched."""
    sysreg = (WIN / "hv_exc_sysreg.c").read_text()
    case = sysreg[sysreg.index("case SYSREG_ISS(SYS_CNTP_CVAL_EL0):"):]
    case = case[:case.index("SYSREG_MAP_REFLECT(")]
    assert re.search(r"mrs\(CNTP_CVAL_EL02\)\),\s*hv_timer_skew\)", case)
    assert "msr(CNTP_CVAL_EL02, hv_s2r_soc_shift(regs[rt], -hv_timer_skew))" in case
    assert "hv_timer_reflect_guest_rearm(true, false, regs[rt], regs[18] != 0)" in case
    assert "SYSREG_MAP_REFLECT(SYS_CNTP_CVAL_EL0" not in sysreg
    own = fn("hv_soc_sleep_own_deadline", (WIN / "hv_soc_sleep.c").read_text())
    assert "(vctl, vcval, voff + hv_timer_skew)" in own and "(pctl, pcval, hv_timer_skew)" in own


def test_one_enable_word_at_the_redistributor():
    """A write of 1 to GICR_ISENABLER0 sets, to GICR_ICENABLER0 clears, and neither drops others."""
    vgic = (WIN / "hv_vgic.c").read_text()
    write = vgic[vgic.index("case GIC_REDIST_ISENABLER0:\n                // u32"):]
    enable, rest = write.split("case GIC_REDIST_ICENABLER0:", 1)
    disable = rest[:rest.index("break;")]
    assert re.search(r"__atomic_fetch_or\(&\S*gicr_isenabler0, \(u32\)\*val", enable)
    assert re.search(r"__atomic_fetch_and\(&\S*gicr_isenabler0, ~\(u32\)\*val", disable)


def test_what_a_tick_says_after_a_sleep(tmp_path):
    header = (WIN / "hv_exit_record.h").read_text().replace('#include "../../types.h"', "")
    (tmp_path / "r.c").write_text(r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;
#define BIT(n) (1UL << (n))
""" + header + r"""
int main(void)
{
    struct hv_exit_slept o = {.wakes = 2, .clock_flags = 3, .failure = 7, .standby = true,
                              .ssd_on = true, .slept_s = 421, .alarm_s = 423, .woke = 1 << 6,
                              .late = hv_exit_slept_word(true, 0xc8), .clocked = 0x041};
    u64 esr, addr;

    assert(o.late == (0x1000 | 0xc8 >> 3) && hv_exit_slept_word(false, 0x10068) == (4 << 9 | 0xd));
    hv_exit_slept_encode(&o, &esr, &addr);
    assert(esr == (0xfeull << 24 | 2 << 22 | 105 << 12 | 1 << 11 | 1 << 9 | 2 << 7 | 7 << 3 | 3));
    assert(addr == ((u64)(0xc8 >> 3) << 29 | 105ull << 19 | 1 << 16 | 0x41));
    /* nothing runs into its neighbour */
    o = (struct hv_exit_slept){.wakes = 70000, .left = true, .slept_s = 3600, .alarm_s = 100000,
                               .woke = ~0u, .late = HV_EXIT_SLEPT_NONE, .clocked = ~0ull};
    hv_exit_slept_encode(&o, &esr, &addr);
    assert(esr == (0xfeull << 24 | 3 << 22 | 900 << 12 | 1 << 10 | 3 << 7) && addr == (1ull << 40) - 1);
    return 0;
}
""")
    exe = tmp_path / "r"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function",
                    str(tmp_path / "r.c"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
    tick = fn("hv_windows_trial_tick", (WIN / "hv.c").read_text())
    assert tick.index("hv_s2r_test_record(") < tick.index("hv_s2r_soc_slept(") < tick.index(
        "hv_exit_slept_encode(") < tick.index("hv_windows_exit_record(&r)")
    # nothing in it may touch a device the guest runs: only the power word of the SSD's
    slept = fn("hv_s2r_soc_slept", (WIN / "hv_s2r_soc.c").read_text())
    assert "read32" not in slept and "_r32" not in slept
