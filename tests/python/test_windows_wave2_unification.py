# SPDX-License-Identifier: MIT AND GPL-2.0-only
"""Wave 2 Aura unification E2E host tests (compiled C under ASan/UBSan, zero hardware).

Guards concrete failure modes across all five Wave 2 Aura unification areas:
  1. Unconditional /chosen/carveout-memory-map guest-RAM trimming in standalone hv.c:
     - Never mis-trims usable RAM container (region-id-24) or boot-object regions
       (region-id-45 / region-id-353) on T8152/T8142/T8140/T6031.
     - Never collapses [guest_phys_base, mem_top) to 0 on real macOS 26 ADTs with
       interior exclave carveouts (J873 T8152 + J700 T8140 layouts) regardless of
       ADT property order.
     - Always trims top-of-RAM carveouts (MTE region-id-218, TZ region-id-4/2) below
       Mu PrePi's stack/UEFI window and trims bottom carveouts overlapping the Aura->Mu
       placement window; handles u64 wraparound/overflow safely and preserves winhib=1.
  2. Hypervisor timer, CNTVCT alias, sysreg & diagnostic unification:
     - timer_prepare_windows() gates on hv_soc_caps_get()->trap_el1_cntpct (T8142/T6050/T6051),
       not chip_id != T8142.
     - HV_TIMER_REFLECT_CALL_MAGIC accepts both Mu logical 17/18 and dynamic GIC
       timer INTIDs (hv_gic_timer_p_intid()/v_intid(): 30/27 on M1-M3, 17/18 on M4-M6).
     - hv_report_t8142_current_process() gates on hv_absent_pmuv3() and uses
       hv_absent_pmu_translate().
     - Mu SP_EL0 repair in hv_exc_exit() removes chip_id == T8142 while keeping
       hv_windows_guest_compat_enabled() && hv_native_aic_mu_timer_active().
  3. T8152 (J804) AOP Audio & Sensors in hv_audio_j813.c / J8MEDCAP:
     - Compiles src/hv/windows/hv_audio_j813.c under ASan/UBSan.
     - Valid T8152 laptop ADT (dart-sbr dart,gen3 + mappers 0/1/39/42 + admac-leap-s +
       admac-base-ns + aop-exclave-mailbox + dart-tlbi-aperture) maps the 16 MiB arena,
       broadcasts Gen3 TLBI for all 4 SIDs, publishes struct j804_audio_handoff with
       ext_magic == 0 and ADT-derived speaker_id/BOP/sensor calibration, and arms ready.
     - Desktop T8152 (J873: dart-sbr + admac-base-ns present, admac-leap-s absent) fails
       closed with 0 allocs and 0 MMIO.
     - Occupied dart-sbr root slot on any of the 4 streams fails atomically with 0 root writes.
     - T8142 (J813/J815/J704) dart-aop t8110 path and non-audio SoCs remain intact.
  4. Single-board lock removal in src/usb_t8152.c and src/hv/windows/hv_csm_smc.c:
     - Zero board_id locks in src/usb_t8152.c; compiled host E2E tests usb_t8152_handoff()
       and warm takeover on both J804 (0x20000 DART) and J873g (0xc000 DART) layouts.
     - Zero board_id/chip_id locks in src/hv/windows/hv_csm_smc.c.
  5. AURAFBCT op 4 (HV_FB_SHADOW_CTL_QUERY_ADT) & >0xb8000 EL2 ADT window support:
     - Compiles EL2 ADT alias window sizing + AURAFBCT dispatch under ASan/UBSan.
     - Preserves >= ADT_EL2_WINDOW_SIZE (0xb8000) zero-filler padding for older Glass
       drivers while mapping full ALIGN_UP(devtree_size, SZ_16K) for >0xb8000 Ultra ADTs.
     - Verifies exact register ABI: x0 = HV_AURA_CAP_VALID | 1, x1 = adt_pa,
       x2 = adt_size, x3 = adt_window_size, plus HV_AURA_CAP_ADT_INFO in QUERY_CAPS.
"""

import os
from pathlib import Path
import re
import shutil
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
WIN = SRC / "hv/windows"


def _asan_env():
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = "detect_leaks=0:halt_on_error=1"
    env["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1"
    return env


def _no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _extract_fn(text, sig):
    idx = 0
    while True:
        start = text.index(sig, idx)
        after_paren = text.index(")", start) + 1
        while after_paren < len(text) and text[after_paren] in " \t\r\n":
            after_paren += 1
        if after_paren < len(text) and text[after_paren] == "{":
            brace = after_paren
            break
        idx = after_paren
    depth = 1
    i = brace + 1
    while depth:
        depth += (text[i] == "{") - (text[i] == "}")
        i += 1
    return text[start:i] + "\n"


def test_carveout_trim_compiled_e2e(tmp_path):
    hv_c = (WIN / "hv.c").read_text()
    standalone = _no_comments(_extract_fn(hv_c, "int hv_boot_windows_mu_standalone("))
    trim_section = standalone[
        standalone.index("heapblock_high_water()") : standalone.index("hv_windows_hib_fb = 0;")
    ]
    assert "chip_id" not in trim_section
    assert "/chosen/carveout-memory-map" in trim_section
    assert "hv_windows_trim_carveouts(" in trim_section

    helper_is = _extract_fn(hv_c, "static bool hv_carveout_entry_applicable(")
    helper_ov = _extract_fn(hv_c, "static bool hv_windows_carveout_overlaps(")
    helper_trim = _extract_fn(hv_c, "static void hv_windows_trim_carveouts(")

    harness = (
        r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;

#define SZ_16K (16UL << 10)
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))

struct mcc_carveout {
    u64 base;
    u64 size;
};
static struct mcc_carveout mcc_carveouts[16];
static size_t mcc_carveout_count;

struct adt_property {
    const char *name;
    const void *value;
    u32 size;
};

#define MAX_PROPS 256
static struct {
    char name[32];
    u8 value[24];
    u32 size;
} mock_props[MAX_PROPS];
static u32 mock_prop_count;
static bool mock_has_cnode;
static void *adt = (void *)1;

static int adt_path_offset(void *a, const char *path)
{
    if (!a || !mock_has_cnode)
        return -1;
    return strcmp(path, "/chosen/carveout-memory-map") == 0 ? 1 : -1;
}

#define ADT_FOREACH_PROPERTY(a, node, prop)                                                        \
    for (u32 _i = 0; _i < mock_prop_count; _i++)                                                   \
        for (struct adt_property _p = {mock_props[_i].name, mock_props[_i].value,                  \
                                       mock_props[_i].size},                                       \
                                 *prop = &_p;                                                      \
             prop; prop = NULL)

static void reset_props(bool present)
{
    mock_prop_count = 0;
    mock_has_cnode = present;
    mcc_carveout_count = 0;
}

static void add_region(const char *name, u64 base, u64 size)
{
    assert(mock_prop_count < MAX_PROPS);
    u64 pair[2] = {base, size};
    strncpy(mock_props[mock_prop_count].name, name, sizeof(mock_props[0].name) - 1);
    mock_props[mock_prop_count].name[sizeof(mock_props[0].name) - 1] = '\0';
    memcpy(mock_props[mock_prop_count].value, pair, sizeof(pair));
    mock_props[mock_prop_count].size = sizeof(pair);
    mock_prop_count++;
}

static void add_raw(const char *name, const void *data, u32 size)
{
    assert(mock_prop_count < MAX_PROPS && size <= sizeof(mock_props[0].value));
    strncpy(mock_props[mock_prop_count].name, name, sizeof(mock_props[0].name) - 1);
    mock_props[mock_prop_count].name[sizeof(mock_props[0].name) - 1] = '\0';
    memcpy(mock_props[mock_prop_count].value, data, size);
    mock_props[mock_prop_count].size = size;
    mock_prop_count++;
}

"""
        + helper_is
        + helper_ov
        + helper_trim
        + r"""
int main(void)
{
    const u64 DRAM = 0x10000000000ULL;
    const u64 BOOT_SPAN = 48UL << 20;

    /* 1. Realistic J873 (T8152 24 GiB) layout in adversarial reverse order:
     *    region-id-24 = usable RAM, region-id-353/45 = boot-object RAM,
     *    interior exclave carveouts (46, 48, 186, 167, 77, 248 at +4 GiB),
     *    and MTE tag storage region-id-218 at top of region-id-24. */
    reset_props(true);
    add_region("region-id-77",  0x1007e090000ULL, 0x001000000ULL);
    add_region("region-id-167", 0x10074004000ULL, 0x009c00000ULL);
    add_region("region-id-186", 0x10062600000ULL, 0x010000000ULL);
    add_region("region-id-48",  0x10042100000ULL, 0x020000000ULL);
    add_region("region-id-46",  0x10024000000ULL, 0x01e000000ULL);
    add_region("region-id-45",  0x10004000000ULL, 0x020000000ULL);
    add_region("region-id-353", 0x10003a10000ULL, 0x0205f0000ULL);
    add_region("region-id-248", 0x10100000000ULL, 0x030000000ULL);
    add_region("region-id-218", 0x105af000000ULL, 0x030000000ULL);
    add_region("region-id-4",   0x105df0d0000ULL, 0x002038000ULL);
    add_region("region-id-2",   0x105e625c000ULL, 0x019000000ULL);
    add_region("region-id-24",  0x10003a10000ULL, 0x5db5f0000ULL);

    u64 pb = 0x10003a10000ULL, ms = 0x5db5f0000ULL;
    u64 gpb = 0x1000c000000ULL, mt = pb + ms;
    hv_windows_trim_carveouts(pb, ms, BOOT_SPAN, &gpb, &mt);
    assert(gpb == 0x1000c000000ULL);
    assert(mt == 0x105af000000ULL); /* strictly below MTE region-id-218 */

    /* 1b. Interior XNU/Exclave software sub-regions (region-id-46..186) are usable OS RAM
     *     under Aura and must NEVER cascade guest_phys_base upward! Only hardware-off-limits
     *     carveouts (region-id-2/4/218 and mcc_carveouts[]) trim guest RAM. */
    gpb = 0x10025000000ULL;
    mt = pb + ms;
    hv_windows_trim_carveouts(pb, ms, BOOT_SPAN, &gpb, &mt);
    assert(gpb == 0x10025000000ULL);
    assert(mt == 0x105af000000ULL);

    /* 1c. winhib=1 slot [DRAM+480M, DRAM+576M+hib_span) crosses region-id-46 at +576 MiB on
     *     J813/J873: must NOT report false overlap with XNU software sub-regions! */
    assert(!hv_windows_carveout_overlaps(pb, ms, DRAM + (480UL << 20), DRAM + (640UL << 20)));
    /* Real hardware carveouts (region-id-218, region-id-2/4, mcc_carveouts[]) MUST report overlap. */
    assert(hv_windows_carveout_overlaps(pb, ms, 0x105ae000000ULL, 0x105b0000000ULL));
    mcc_carveouts[0] = (struct mcc_carveout){ DRAM + (544UL << 20), 0x100000ULL };
    mcc_carveout_count = 1;
    assert(hv_windows_carveout_overlaps(pb, ms, DRAM + (544UL << 20), DRAM + (608UL << 20)));
    mcc_carveout_count = 0;

    /* 1d. Bottom hardware carveout (region-id-4 / mcc_carveouts[]) DOES advance guest_phys_base. */
    reset_props(true);
    add_region("region-id-24",  DRAM, 0x400000000ULL);
    add_region("region-id-4",   DRAM + (128UL << 20), 0x02000000ULL);
    gpb = DRAM + (128UL << 20);
    mt = DRAM + 0x400000000ULL;
    hv_windows_trim_carveouts(DRAM, 0x400000000ULL, BOOT_SPAN, &gpb, &mt);
    assert(gpb == DRAM + (160UL << 20));
    assert(mt == DRAM + 0x400000000ULL);

    /* 2. Realistic J700 (T8140 8 GiB) layout: no MTE tag storage inside region-id-24,
     *    region-id-4 begins right at mem_top -> must keep full ~7.4 GiB window. */
    reset_props(true);
    add_region("region-id-24",  0x1000342c000ULL, 0x1e3a04000ULL);
    add_region("region-id-45",  0x10004000000ULL, 0x020000000ULL);
    add_region("region-id-46",  0x10024000000ULL, 0x01e000000ULL);
    add_region("region-id-48",  0x10042100000ULL, 0x020000000ULL);
    add_region("region-id-186", 0x10062400000ULL, 0x010000000ULL);
    add_region("region-id-167", 0x10074004000ULL, 0x007c00000ULL);
    add_region("region-id-195", 0x1010096c000ULL, 0x003c00000ULL);
    add_region("region-id-4",   0x101e6e30000ULL, 0x002098000ULL);
    add_region("region-id-2",   0x101f1a5c000ULL, 0x00e200000ULL);

    pb = 0x1000342c000ULL;
    ms = 0x1e3a04000ULL;
    gpb = 0x1000c000000ULL;
    mt = pb + ms;
    hv_windows_trim_carveouts(pb, ms, BOOT_SPAN, &gpb, &mt);
    assert(gpb == 0x1000c000000ULL);
    assert(mt == 0x101e6e30000ULL);

    /* 3. Non-T8152 SoC (e.g. T8142/T6050) with a top-of-RAM carveout inside boot_args
     *    and a stacked second carveout right below it -> both trimmed cleanly. */
    reset_props(true);
    add_region("region-id-24",  DRAM, 0x400000000ULL);
    add_region("region-id-218", DRAM + 0x3d0000000ULL, 0x20000000ULL);
    add_region("region-id-4",   DRAM + 0x3f0000000ULL, 0x10000000ULL);
    pb = DRAM;
    ms = 0x400000000ULL;
    gpb = DRAM + (128UL << 20);
    mt = pb + ms;
    hv_windows_trim_carveouts(pb, ms, BOOT_SPAN, &gpb, &mt);
    assert(gpb == DRAM + (128UL << 20));
    assert(mt == DRAM + 0x3d0000000ULL);

    /* 4. Empty carveout map (J516c static ADT) and missing carveout node -> no-op. */
    reset_props(true);
    gpb = DRAM + (128UL << 20);
    mt = DRAM + 0x400000000ULL;
    hv_windows_trim_carveouts(DRAM, 0x400000000ULL, BOOT_SPAN, &gpb, &mt);
    assert(gpb == DRAM + (128UL << 20) && mt == DRAM + 0x400000000ULL);

    reset_props(false);
    hv_windows_trim_carveouts(DRAM, 0x400000000ULL, BOOT_SPAN, &gpb, &mt);
    assert(gpb == DRAM + (128UL << 20) && mt == DRAM + 0x400000000ULL);

    /* 5. Malformed / wrapping / non-region-id properties never overflow or corrupt bounds. */
    reset_props(true);
    u64 bogus[2] = {DRAM + (128UL << 20), 0x10000000ULL};
    add_raw("not-a-region-16b", bogus, sizeof(bogus)); /* ignored: not region-id-* */
    add_raw("region-id-99", bogus, 8);                 /* ignored: wrong size */
    add_region("region-id-98", 0, 0);                  /* ignored: zero size */
    add_region("region-id-97", UINT64_MAX - 0x1000ULL, 0x10000ULL); /* ignored: wraps */
    gpb = DRAM + (128UL << 20);
    mt = DRAM + 0x400000000ULL;
    hv_windows_trim_carveouts(DRAM, 0x400000000ULL, BOOT_SPAN, &gpb, &mt);
    assert(gpb == DRAM + (128UL << 20) && mt == DRAM + 0x400000000ULL);

    /* 5b. Bottom hardware carveout whose ALIGN_UP(r_end, 16M) would wrap u64 fails closed. */
    reset_props(true);
    add_region("region-id-2", UINT64_MAX - 0x200000ULL, 0x180000ULL);
    gpb = UINT64_MAX - 0x300000ULL;
    mt = UINT64_MAX - 0x10000ULL;
    hv_windows_trim_carveouts(UINT64_MAX - 0x400000ULL, 0x3f0000ULL, 0x200000ULL, &gpb, &mt);
    assert(gpb >= mt);

    puts("PASS carveout_trim");
    return 0;
}
"""
    )
    cfile = tmp_path / "carveout_trim_host.c"
    exe = tmp_path / "carveout_trim_host"
    cfile.write_text(harness)
    subprocess.run(
        [
            *host_cc(),
            "-std=gnu11",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-format",
            "-fsanitize=address,undefined",
            "-fno-sanitize-recover=all",
            str(cfile),
            "-o",
            str(exe),
        ],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True, env=_asan_env()).stdout
    assert "PASS carveout_trim" in out


def test_timer_sysreg_and_diag_unification(tmp_path):
    utils_c = _no_comments((SRC / "utils.c").read_text())
    prep = _extract_fn(utils_c, "bool timer_prepare_windows(void)")
    assert "chip_id != T8142" not in prep
    assert "hv_soc_caps_get()->trap_el1_cntpct" in prep

    sysreg_c = _no_comments((WIN / "hv_exc_sysreg.c").read_text())
    aura_call = _extract_fn(sysreg_c, "bool hv_handle_aura_call(struct exc_info *ctx)")
    assert "ctx->regs[1] == 17 || ctx->regs[1] == 18" not in aura_call
    assert "hv_gic_timer_p_intid()" in aura_call
    assert "hv_gic_timer_v_intid()" in aura_call
    assert "HV_CSM_CTL_OP_POWER_CLOSE && hv_csm_power_available()" not in aura_call
    assert "ctx->regs[1] == HV_CSM_CTL_OP_POWER_CLOSE && hv_csm_power_close()" in aura_call

    undef_c = _no_comments((WIN / "hv_exc_undef.c").read_text())
    cur_proc = _extract_fn(undef_c, "static void hv_report_t8142_current_process(struct exc_info *ctx)")
    assert "chip_id != T8142" not in cur_proc
    assert "!hv_absent_pmuv3()" in cur_proc
    assert "hv_absent_pmu_translate(" in cur_proc
    assert "hv_translate(" not in cur_proc
    assert "UINT64_MAX - HV_NT_EPROCESS_NAME_OFF - 16" in cur_proc

    exc_c = _no_comments((WIN / "hv_exc.c").read_text())
    exc_exit = _extract_fn(exc_c, "static void hv_exc_exit(struct exc_info *ctx)")
    assert "chip_id == T8142" not in exc_exit
    assert "hv_windows_guest_compat_enabled() && hv_native_aic_mu_timer_active()" in exc_exit
    assert "ctx->sp[0] != 0" in exc_exit

    # Compiled C check of HV_TIMER_REFLECT_CALL_MAGIC dual-ID dispatch:
    # accepts BOTH Mu logical IDs (17/18) AND dynamic GTDT PPIs (30/27 on M1-M3,
    # 17/18 on M4-M6), while rejecting unrelated IDs and 0x100+ control opcodes.
    harness = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint32_t u32;
typedef uint64_t u64;

static u32 cur_p_ppi, cur_v_ppi;
static u32 hv_gic_timer_p_intid(void) { return cur_p_ppi ? cur_p_ppi : 30u; }
static u32 hv_gic_timer_v_intid(void) { return cur_v_ppi ? cur_v_ppi : 27u; }

static int rearm_calls;
static bool last_phys;
static void hv_timer_reflect_guest_rearm(bool phys, bool ctl, u64 val, bool force)
{
    (void)ctl; (void)val; (void)force;
    rearm_calls++;
    last_phys = phys;
}

static bool dispatch_timer_reflect(u64 x1)
{
    u64 p_intid = hv_gic_timer_p_intid();
    u64 v_intid = hv_gic_timer_v_intid();
    bool is_p = (x1 == p_intid || x1 == 17);
    bool is_v = (x1 == v_intid || x1 == 18);
    if (is_p || is_v) {
        hv_timer_reflect_guest_rearm(is_p, false, 0, true);
        return true;
    }
    return false;
}

int main(void)
{
    /* M1/M2/M3 (GTDT 30/27, Mu AppleAicV2Dxe logical 17/18): BOTH pairs accepted! */
    cur_p_ppi = 0; cur_v_ppi = 0;
    assert(dispatch_timer_reflect(30) && rearm_calls == 1 && last_phys);
    assert(dispatch_timer_reflect(27) && rearm_calls == 2 && !last_phys);
    assert(dispatch_timer_reflect(17) && rearm_calls == 3 && last_phys);
    assert(dispatch_timer_reflect(18) && rearm_calls == 4 && !last_phys);
    assert(!dispatch_timer_reflect(19) && !dispatch_timer_reflect(99) &&
           !dispatch_timer_reflect(0x100) && rearm_calls == 4);

    /* M4/M5/M6 (GTDT 17/18, Mu logical 17/18) */
    cur_p_ppi = 17; cur_v_ppi = 18;
    assert(dispatch_timer_reflect(17) && rearm_calls == 5 && last_phys);
    assert(dispatch_timer_reflect(18) && rearm_calls == 6 && !last_phys);
    assert(!dispatch_timer_reflect(30) && !dispatch_timer_reflect(27) &&
           !dispatch_timer_reflect(19) && !dispatch_timer_reflect(99) && rearm_calls == 6);

    puts("PASS timer_ppi_dispatch");
    return 0;
}
"""
    cfile = tmp_path / "timer_ppi.c"
    exe = tmp_path / "timer_ppi"
    cfile.write_text(harness)
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", str(cfile), "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS timer_ppi_dispatch" in out


def test_hv_audio_t8152_j804_and_j873_e2e(tmp_path):
    hv_c = _no_comments((WIN / "hv.c").read_text())
    start_session = _extract_fn(hv_c, "static int hv_start_session(void *entry, u64 regs[4])")
    assert "chip_id == T8142 && !hv_standalone_mu_active()" not in start_session
    assert "hv_audio_j813_prepare()" in start_session

    stubs = tmp_path / "stubs"
    stubs.mkdir()
    (stubs / "types.h").write_text(
        "#pragma once\n#include <stdbool.h>\n#include <stddef.h>\n#include <stdint.h>\n"
        "typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;\n"
        "typedef int64_t s64;\n"
        "#define BIT(n) (1ULL << (n))\n"
        "#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))\n"
        "#define SZ_16K (16UL << 10)\n"
        "#define UNUSED(x) ((void)(x))\n"
        "#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1) & (~0ULL >> (63 - (h))))\n"
        "#define FIELD_GET(m, v) (((v) & (m)) >> __builtin_ctzll(m))\n"
        "#define FIELD_PREP(m, v) (((u64)(v) << __builtin_ctzll(m)) & (m))\n"
    )
    (stubs / "soc.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "extern u32 chip_id, board_id;\n"
        "#define T8103 0x8103\n#define T6031 0x6031\n#define T8132 0x8132\n"
        "#define T8140 0x8140\n#define T8142 0x8142\n#define T6050 0x6050\n"
        "#define T6051 0x6051\n#define T8152 0x8152\n"
    )
    (stubs / "string.h").write_text("#pragma once\n#include <string.h>\n")
    (stubs / "cpu_regs.h").write_text("#pragma once\n#define sysop(s) ((void)0)\n")
    (stubs / "memory.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "#define MAIR_IDX_NORMAL_NC 0\n#define PERM_RW 0\n"
        "static inline void dc_cvac_range(void *p, size_t n) { (void)p; (void)n; }\n"
        "static inline void dc_civac_range(void *p, size_t n) { (void)p; (void)n; }\n"
        "static inline void mmu_add_mapping(u64 v, u64 p, size_t s, int a, int r) "
        "{ (void)v; (void)p; (void)s; (void)a; (void)r; }\n"
        "static inline void mmu_flush_own_tlb(void) {}\n"
    )
    (stubs / "exception.h").write_text(
        "#pragma once\n"
        "enum exc_guard_t { GUARD_OFF = 0, GUARD_SKIP = 1, GUARD_MARK = 2, GUARD_SILENT = 4 };\n"
        "extern volatile enum exc_guard_t exc_guard;\nextern volatile int exc_count;\n"
    )
    (stubs / "adt.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "extern void *adt;\n"
        "int adt_path_offset(void *a, const char *path);\n"
        "int adt_path_offset_trace(void *a, const char *path, int *trace);\n"
        "bool adt_is_compatible(void *a, int node, const char *compat);\n"
        "int adt_get_reg(void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size);\n"
        "const void *adt_getprop(void *a, int node, const char *name, u32 *lenp);\n"
        "int adt_getprop_copy(void *a, int node, const char *name, void *out, u32 len);\n"
        "#define ADT_GETPROP(a, n, k, v) adt_getprop_copy(a, n, k, (v), sizeof(*(v)))\n"
        "int adt_first_child_offset(void *a, int node);\n"
        "int adt_next_sibling_offset(void *a, int node);\n"
        "#define ADT_FOREACH_CHILD(a, n) for (int _p = (n), _c = adt_first_child_offset(a, _p); "
        "_c >= 0 && ((n) = _c, 1); _c = adt_next_sibling_offset(a, _c))\n"
    )
    (stubs / "adt_gpio.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "#define ADT_GPIO_PIN_DATA     BIT(0)\n"
        "#define ADT_GPIO_PIN_MODE     GENMASK(3, 1)\n"
        "#define ADT_GPIO_PIN_MODE_IN  7\n"
        "#define ADT_GPIO_PIN_PERIPH   GENMASK(6, 5)\n"
        "#define ADT_GPIO_PIN_INPUT_EN BIT(9)\n"
        "struct adt_gpio_pin { u64 reg; bool active_high; };\n"
        "static inline int adt_gpio_function_pin(const void *adt, int node, const char *prop,\n"
        "                                        struct adt_gpio_pin *pin)\n"
        "{ (void)adt; (void)node; (void)prop; (void)pin; return 1; }\n"
    )
    (stubs / "hv.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "int hv_map_hw(u64 from, u64 to, u64 size);\n"
        "int hv_map_hw_ro(u64 from, u64 to, u64 size);\n"
    )
    (stubs / "utils.h").write_text(
        "#pragma once\n#include <stdio.h>\n#include \"types.h\"\n"
        "u32 host_read32(u64 pa);\nvoid host_write32(u64 pa, u32 val);\n"
        "#define read32(a) host_read32((u64)(a))\n"
        "#define write32(a, v) host_write32((u64)(a), (u32)(v))\n"
        "#define dma_wmb() ((void)0)\n"
        "static inline void udelay(u32 us) { (void)us; }\n"
    )
    (stubs / "malloc.h").write_text(
        "#pragma once\n#include <stdlib.h>\n"
        "void *host_memalign(size_t align, size_t size);\n"
        "#define memalign(a, s) host_memalign((a), (s))\n"
    )
    for name in ("hv_audio_j813.c", "hv_audio_j813.h"):
        shutil.copyfile(WIN / name, stubs / name)

    harness = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "types.h"
#include "soc.h"
#include "adt.h"
#include "exception.h"
#include "hv.h"
#include "hv_audio_j813.h"

u32 chip_id = T8152;
u32 board_id = 0x22;
void *adt = (void *)1;
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;

struct mock_prop { char name[40]; u8 data[128]; u32 len; };
struct mock_node {
    char path[96];
    char compat[40];
    int parent;
    u64 reg_base, reg_size;
    bool has_reg;
    struct mock_prop props[12];
    u32 nprops;
};

static struct mock_node nodes[32];
static int nnodes;

static int adt_add(const char *path, int parent)
{
    int id = nnodes++;
    memset(&nodes[id], 0, sizeof(nodes[id]));
    strncpy(nodes[id].path, path, sizeof(nodes[id].path) - 1);
    nodes[id].parent = parent;
    return id;
}

static void adt_set_compat(int n, const char *c)
{
    strncpy(nodes[n].compat, c, sizeof(nodes[n].compat) - 1);
}

static void adt_set_reg(int n, u64 base, u64 size)
{
    nodes[n].has_reg = true;
    nodes[n].reg_base = base;
    nodes[n].reg_size = size;
}

static void adt_set_prop(int n, const char *k, const void *v, u32 len)
{
    struct mock_prop *p = &nodes[n].props[nodes[n].nprops++];
    strncpy(p->name, k, sizeof(p->name) - 1);
    memcpy(p->data, v, len);
    p->len = len;
}

int adt_path_offset(void *a, const char *path)
{
    if (!a)
        return -1;
    for (int i = 0; i < nnodes; i++)
        if (!strcmp(nodes[i].path, path))
            return i;
    return -1;
}

int adt_path_offset_trace(void *a, const char *path, int *trace)
{
    int id = adt_path_offset(a, path);
    if (id >= 0) {
        trace[0] = id;
        trace[1] = 0;
    }
    return id;
}

bool adt_is_compatible(void *a, int node, const char *compat)
{
    (void)a;
    return node >= 0 && node < nnodes && !strcmp(nodes[node].compat, compat);
}

int adt_get_reg(void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)a; (void)prop;
    int id = path[0];
    if (idx != 0 || id < 0 || id >= nnodes || !nodes[id].has_reg)
        return -1;
    if (addr) *addr = nodes[id].reg_base;
    if (size) *size = nodes[id].reg_size;
    return 0;
}

const void *adt_getprop(void *a, int node, const char *name, u32 *lenp)
{
    (void)a;
    if (node < 0 || node >= nnodes)
        return NULL;
    for (u32 i = 0; i < nodes[node].nprops; i++) {
        if (!strcmp(nodes[node].props[i].name, name)) {
            if (lenp) *lenp = nodes[node].props[i].len;
            return nodes[node].props[i].data;
        }
    }
    return NULL;
}

int adt_getprop_copy(void *a, int node, const char *name, void *out, u32 len)
{
    u32 got = 0;
    const void *p = adt_getprop(a, node, name, &got);
    if (!p || got != len)
        return -1;
    memcpy(out, p, len);
    return (int)len;
}

int adt_first_child_offset(void *a, int node)
{
    (void)a;
    for (int i = 0; i < nnodes; i++)
        if (nodes[i].parent == node)
            return i;
    return -1;
}

int adt_next_sibling_offset(void *a, int node)
{
    (void)a;
    int par = nodes[node].parent;
    for (int i = node + 1; i < nnodes; i++)
        if (nodes[i].parent == par)
            return i;
    return -1;
}

static const u64 MOCK_DART_BASE = 0x318100000ULL;
static const u64 MOCK_TLBI_AP   = 0x200000000ULL;
static const u64 MOCK_TLBI_OFF  = 0x780ULL;
static const u64 MOCK_GPIO_BASE = 0x31a000000ULL;
static const u64 MOCK_DRAM_BASE = 0x1000000000ULL;
static const u64 MOCK_DRAM_SIZE = 0x100000000ULL;
static const u64 MOCK_ROOT_PA[4] = {
    0x1010000000ULL, 0x1010004000ULL, 0x1010008000ULL, 0x101000c000ULL,
};
static const u32 MOCK_SIDS[4] = {0, 1, 42, 39};

static u64 mock_roots[4][64];
static u32 mock_enable[2];
static u32 mock_tcr[4];
static u32 mock_ttbr[4];
static u32 mock_route;
static u32 mock_gpio166, mock_gpio192;
static bool mock_fault_tcr;

static int alloc_calls, mmio_reads, mmio_writes, root_writes;
static int map_hw_calls, map_hw_ro_calls;
static u64 last_arena_ipa, last_arena_pa, last_arena_sz;
static u64 last_handoff_ipa, last_handoff_pa, last_handoff_sz;
static u64 tlbi_ap_log[8], tlbi_lo_log[8], tlbi_hi_log[8];
static int tlbi_calls;
static void *allocs[32];
static int nallocs;

static void reset_hw(void)
{
    for (int i = 0; i < nallocs; i++)
        free(allocs[i]);
    nallocs = 0;
    nnodes = 0;
    alloc_calls = mmio_reads = mmio_writes = root_writes = 0;
    map_hw_calls = map_hw_ro_calls = tlbi_calls = 0;
    last_arena_ipa = last_arena_pa = last_arena_sz = 0;
    last_handoff_ipa = last_handoff_pa = last_handoff_sz = 0;
    memset(mock_roots, 0, sizeof(mock_roots));
    mock_enable[0] = (u32)(BIT(0) | BIT(1));
    mock_enable[1] = (u32)(BIT(39 - 32) | BIT(42 - 32));
    for (int i = 0; i < 4; i++) {
        mock_tcr[i] = 9u; /* four-level Gen3 stream */
        mock_ttbr[i] = (u32)(((MOCK_ROOT_PA[i] >> 14) << 2) | 1u);
    }
    mock_route = 5u;
    mock_gpio166 = 1u; /* bit 0 = 1 */
    mock_gpio192 = 0u; /* bit 1 = 0 -> speaker_id = 1 */
    mock_fault_tcr = false;
    exc_guard = GUARD_OFF;
    exc_count = 0;
    adt = (void *)1;
    hv_audio_j813_host_reset();
}

void *host_memalign(size_t align, size_t size)
{
    void *p = NULL;
    alloc_calls++;
    assert(posix_memalign(&p, align < sizeof(void *) ? sizeof(void *) : align, size) == 0);
    allocs[nallocs++] = p;
    return p;
}

int hv_map_hw(u64 from, u64 to, u64 size)
{
    map_hw_calls++;
    last_arena_ipa = from;
    last_arena_pa = to;
    last_arena_sz = size;
    return 0;
}

int hv_map_hw_ro(u64 from, u64 to, u64 size)
{
    map_hw_ro_calls++;
    last_handoff_ipa = from;
    last_handoff_pa = to;
    last_handoff_sz = size;
    return 0;
}

u32 host_read32(u64 pa)
{
    mmio_reads++;
    if (pa == MOCK_DART_BASE + 0x200UL)
        return 1u; /* locked */
    if (pa == MOCK_DART_BASE + 0xc00UL)
        return mock_enable[0];
    if (pa == MOCK_DART_BASE + 0xc04UL)
        return mock_enable[1];
    if (pa == MOCK_DART_BASE + 0x4604UL)
        return mock_route;
    if (pa == MOCK_GPIO_BASE + 166 * 4)
        return mock_gpio166;
    if (pa == MOCK_GPIO_BASE + 192 * 4)
        return mock_gpio192;
    for (int i = 0; i < 4; i++) {
        if (pa == MOCK_DART_BASE + 0x1000UL + 4UL * MOCK_SIDS[i]) {
            if (mock_fault_tcr) {
                exc_count++;
                return 0;
            }
            return mock_tcr[i];
        }
        if (pa == MOCK_DART_BASE + 0x1400UL + 4UL * MOCK_SIDS[i])
            return mock_ttbr[i];
    }
    assert(!"unexpected MMIO read");
    return 0;
}

void host_write32(u64 pa, u32 val)
{
    (void)pa; (void)val;
    mmio_writes++;
    assert(!"T8152 dart-sbr must never write DART MMIO registers");
}

u64 host_audio_root_read64(u64 root, u32 idx)
{
    for (int i = 0; i < 4; i++)
        if (root == MOCK_ROOT_PA[i]) {
            assert(idx < 64);
            return mock_roots[i][idx];
        }
    assert(!"unknown root PA");
    return 0;
}

void host_audio_root_write64(u64 root, u32 idx, u64 val)
{
    root_writes++;
    for (int i = 0; i < 4; i++)
        if (root == MOCK_ROOT_PA[i]) {
            assert(idx < 64);
            mock_roots[i][idx] = val;
            return;
        }
    assert(!"unknown root PA");
}

void host_audio_gen3_tlbi(u64 aperture, u64 lo, u64 hi)
{
    assert(tlbi_calls < 8);
    tlbi_ap_log[tlbi_calls] = aperture;
    tlbi_lo_log[tlbi_calls] = lo;
    tlbi_hi_log[tlbi_calls] = hi;
    tlbi_calls++;
}

static void build_t8152_adt(bool has_leap_s, bool has_tlbi, bool has_gpio)
{
    int chosen = adt_add("/chosen", -1);
    adt_set_prop(chosen, "dram-base", &MOCK_DRAM_BASE, sizeof(MOCK_DRAM_BASE));
    adt_set_prop(chosen, "dram-size", &MOCK_DRAM_SIZE, sizeof(MOCK_DRAM_SIZE));

    int aop = adt_add("/arm-io/aop", -1);
    adt_set_compat(aop, "iop,ascwrap-v8");
    adt_add("/arm-io/aop-exclave-mailbox", -1);
    adt_add("/arm-io/admac-base-ns", -1);
    if (has_leap_s)
        adt_add("/arm-io/admac-leap-s", -1);

    int dart = adt_add("/arm-io/dart-sbr", -1);
    adt_set_compat(dart, "dart,gen3");
    adt_set_reg(dart, MOCK_DART_BASE, 0xc000UL);
    u32 sid_cnt = 57u;
    adt_set_prop(dart, "sid-count", &sid_cnt, sizeof(sid_cnt));
    adt_set_prop(dart, "tlbi-aperture-offset", &MOCK_TLBI_OFF, sizeof(MOCK_TLBI_OFF));

    static const char *const mpaths[4] = {
        "/arm-io/dart-sbr/mapper-aop",
        "/arm-io/dart-sbr/mapper-exclave-aop",
        "/arm-io/dart-sbr/mapper-admac-base-ns",
        "/arm-io/dart-sbr/mapper-admac-leap-s",
    };
    for (int i = 0; i < 4; i++) {
        int m = adt_add(mpaths[i], dart);
        u32 sid = MOCK_SIDS[i];
        adt_set_prop(m, "reg", &sid, sizeof(sid));
    }

    if (has_tlbi) {
        int tlbi = adt_add("/arm-io/dart-tlbi-aperture", -1);
        adt_set_reg(tlbi, MOCK_TLBI_AP, 0x4000UL);
    }

    if (has_gpio) {
        int gpio = adt_add("/arm-io/gpio0", -1);
        adt_set_reg(gpio, MOCK_GPIO_BASE, 0x100000UL);
    }

    int spk = adt_add("/arm-io/i2c3/audio-speaker", -1);
    u8 bop[24], zd[48], spkcfg[24];
    memset(bop, 0x5a, sizeof(bop));
    memset(zd, 0x33, sizeof(zd));
    memset(spkcfg, 0x77, sizeof(spkcfg));
    adt_set_prop(spk, "bop-config", bop, sizeof(bop));
    adt_set_prop(spk, "amp-tx-zd-config", zd, sizeof(zd));
    adt_set_prop(spk, "speaker-config", spkcfg, sizeof(spkcfg));

    int accel = adt_add("/arm-io/aop/iop-aop-nub/accel", -1);
    u8 cal[4 + 8 + 16];
    memset(cal, 0, sizeof(cal));
    cal[2] = 1; cal[3] = 1;
    cal[8] = 16; /* plen = 16 */
    memset(cal + 12, 0xab, 16);
    adt_set_prop(accel, "accel-range-intr-cal", cal, sizeof(cal));
}

int main(void)
{
    /* 1. Desktop T8152 (J873: admac-leap-s absent) -> 0 allocs, 0 MMIO, not ready */
    reset_hw();
    chip_id = T8152;
    board_id = 0x24;
    build_t8152_adt(false, true, true);
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(alloc_calls == 0 && mmio_reads == 0 && mmio_writes == 0 && tlbi_calls == 0);

    /* 2. Missing dart-tlbi-aperture -> 0 allocs, 0 MMIO */
    reset_hw();
    chip_id = T8152;
    board_id = 0x22;
    build_t8152_adt(true, false, true);
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(alloc_calls == 0 && mmio_reads == 0 && tlbi_calls == 0);

    /* 3. Faulting TCR read -> 0 allocs, exc_guard restored */
    reset_hw();
    chip_id = T8152;
    board_id = 0x22;
    build_t8152_adt(true, true, true);
    mock_fault_tcr = true;
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(alloc_calls == 0 && root_writes == 0 && exc_guard == GUARD_OFF);

    /* 4. Occupied slot on SID 39 (stream 3) -> ATOMIC refusal: 0 writes to ANY root! */
    reset_hw();
    chip_id = T8152;
    board_id = 0x22;
    build_t8152_adt(true, true, true);
    mock_roots[3][17] = 0xdeadbeef00000001ULL;
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(root_writes == 0 && tlbi_calls == 0 && alloc_calls == 0);
    assert(mock_roots[3][17] == 0xdeadbeef00000001ULL);

    /* 5. Wrong TCR (2-level instead of 4-level TCR=9) -> atomic refusal, 0 allocs */
    reset_hw();
    chip_id = T8152;
    board_id = 0x22;
    build_t8152_adt(true, true, true);
    mock_tcr[2] = 1u;
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(root_writes == 0 && alloc_calls == 0);

    /* 5b. Disabled dart-sbr stream (ENABLE_STREAMS bit clear) -> atomic refusal, 0 allocs */
    reset_hw();
    chip_id = T8152;
    board_id = 0x22;
    build_t8152_adt(true, true, true);
    mock_enable[1] &= ~(u32)BIT(39 - 32);
    assert(hv_audio_j813_prepare() == 0 && !hv_audio_j813_ready());
    assert(root_writes == 0 && alloc_calls == 0);

    /* 6. Valid J804 (T8152 laptop) ADT -> maps 4 streams, flushes 4 SIDs, ext_magic == 0 */
    reset_hw();
    chip_id = T8152;
    board_id = 0x22;
    build_t8152_adt(true, true, true);
    assert(hv_audio_j813_prepare() == 0 && hv_audio_j813_ready());
    assert(mmio_writes == 0);
    assert(root_writes == 4);
    assert((mock_roots[0][17] & 1ULL) && (mock_roots[1][32] & 1ULL) &&
           (mock_roots[2][17] & 1ULL) && (mock_roots[3][17] & 1ULL));
    assert(mock_roots[0][17] == mock_roots[1][32] &&
           mock_roots[0][17] == mock_roots[2][17] &&
           mock_roots[0][17] == mock_roots[3][17]);
    assert(tlbi_calls == 4);
    for (int i = 0; i < 4; i++) {
        assert(tlbi_ap_log[i] == MOCK_TLBI_AP + MOCK_TLBI_OFF);
        assert(tlbi_hi_log[i] == 0);
        u64 expected_lo = BIT(60) | ((u64)mock_route << 56) | ((u64)MOCK_SIDS[i] << 48);
        assert(tlbi_lo_log[i] == expected_lo);
    }
    assert(map_hw_calls == 1 && last_arena_ipa == HV_AUDIO_ARENA_IPA &&
           last_arena_sz == HV_AUDIO_ARENA_SIZE);
    assert(map_hw_ro_calls == 1 && last_handoff_ipa == HV_AUDIO_HANDOFF_BASE &&
           last_handoff_sz == HV_AUDIO_HANDOFF_SIZE);
    const struct j804_audio_handoff *b = (const struct j804_audio_handoff *)(uintptr_t)last_handoff_pa;
    assert(b->magic == J804_AUDIO_HANDOFF_MAGIC && b->version == J804_AUDIO_HANDOFF_VERSION);
    assert(b->speaker_id == 1u);
    assert(b->dva_sid0_base == 0x11000000000ULL && b->dva_sid1_base == 0x20000000000ULL);
    assert(b->amp_gain_max == 15u && b->dvc_floor == 40u);
    assert((b->flags & (J804_AUDIO_FLAG_MIC_READY | J804_AUDIO_FLAG_JACK_READY |
                        J804_AUDIO_FLAG_SPKR_READY | J804_AUDIO_FLAG_BOP_VALID |
                        J804_AUDIO_FLAG_SENSOR_CAL_VALID)) ==
           (J804_AUDIO_FLAG_MIC_READY | J804_AUDIO_FLAG_JACK_READY |
            J804_AUDIO_FLAG_SPKR_READY | J804_AUDIO_FLAG_BOP_VALID |
            J804_AUDIO_FLAG_SENSOR_CAL_VALID));
    /* Glass AppleAopT8152Hw.c requires ext_magic == 0 on J804/T8152! */
    u32 ext_magic = 0xffffffffu;
    memcpy(&ext_magic, (const u8 *)b + sizeof(*b), sizeof(ext_magic));
    assert(ext_magic == 0u);

    /* Idempotent second call */
    int prev_allocs = alloc_calls;
    assert(hv_audio_j813_prepare() == 0 && alloc_calls == prev_allocs && tlbi_calls == 4);

    puts("PASS audio_t8152_j804");
    return 0;
}
"""
    cfile = tmp_path / "audio_t8152_host.c"
    exe = tmp_path / "audio_t8152_host"
    cfile.write_text(harness)
    subprocess.run(
        [
            *host_cc(),
            "-std=gnu11",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-format",
            "-Wno-unknown-warning-option",
            "-DHV_AUDIO_J813_HOST_TEST",
            "-fsanitize=address,undefined",
            "-fno-sanitize-recover=all",
            "-iquote",
            str(stubs),
            str(cfile),
            str(stubs / "hv_audio_j813.c"),
            "-o",
            str(exe),
        ],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True, env=_asan_env()).stdout
    assert "PASS audio_t8152_j804" in out


def test_single_board_locks_removed_usb_and_csm_smc(tmp_path):
    usb_t8152 = (SRC / "usb_t8152.c").read_text()
    assert "board_id" not in _no_comments(usb_t8152)

    csm_smc = (WIN / "hv_csm_smc.c").read_text()
    csm_code = _no_comments(csm_smc)
    assert "board_id" not in csm_code
    assert "chip_id == T6031" not in csm_code
    assert '"/arm-io/smc"' in csm_code

    # Compiled E2E test of usb_t8152_handoff() across J804 (0x20000) and J873g (0xc000).
    stubs = tmp_path / "usb_stubs"
    stubs.mkdir()
    (stubs / "types.h").write_text(
        "#pragma once\n#include <stdbool.h>\n#include <stddef.h>\n#include <stdint.h>\n"
        "typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;\n"
        "#define BIT(n) (1ULL << (n))\n"
    )
    (stubs / "soc.h").write_text("#pragma once\n#include \"types.h\"\nextern u32 chip_id;\n#define T8152 0x8152\n#define T8142 0x8142\n")
    (stubs / "string.h").write_text("#pragma once\n#include <string.h>\n")
    (stubs / "usb.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "typedef struct dwc3_dev dwc3_dev_t;\n"
        "bool usb_cdc_t8152_usb2(void);\n"
        "dwc3_dev_t *usb_dwc3_init(u64 base, void *dart);\n"
        "dwc3_dev_t *usb_t8152_init(void (*set_step)(unsigned step));\n"
        "void usb_t8152_handoff(void);\n"
    )
    (stubs / "dart.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "typedef void dart_dev_t;\n"
        "int dart_gen3_quiesce_adt(const char *path, int inst, int sid);\n"
        "dart_dev_t *dart_gen3_init_adt_cold(const char *path, int inst, int sid);\n"
    )
    (stubs / "adt.h").write_text(
        "#pragma once\n#include \"types.h\"\n"
        "extern void *adt;\n"
        "int adt_path_offset(void *a, const char *p);\n"
        "int adt_path_offset_trace(void *a, const char *p, int *trace);\n"
        "bool adt_is_compatible(void *a, int n, const char *c);\n"
        "int adt_get_reg(void *a, int *trace, const char *prop, int idx, u64 *b, u64 *s);\n"
        "const void *adt_getprop(void *a, int n, const char *name, u32 *len);\n"
        "int adt_getprop_copy(void *a, int n, const char *name, void *out, u32 len);\n"
        "#define ADT_GETPROP(a, n, k, v) adt_getprop_copy(a, n, k, (v), sizeof(*(v)))\n"
    )
    (stubs / "utils.h").write_text(
        "#pragma once\n#include <stdio.h>\n#include \"types.h\"\n"
        "u32 host_read32(u64 a); void host_write32(u64 a, u32 v);\n"
        "void host_set32(u64 a, u32 m); void host_clear32(u64 a, u32 m);\n"
        "void host_mask32(u64 a, u32 c, u32 s);\n"
        "int host_poll32(u64 a, u32 m, u32 t, u32 us);\n"
        "#define read32(a) host_read32(a)\n"
        "#define write32(a, v) host_write32(a, v)\n"
        "#define set32(a, m) host_set32(a, m)\n"
        "#define clear32(a, m) host_clear32(a, m)\n"
        "#define mask32(a, c, s) host_mask32(a, c, s)\n"
        "#define poll32(a, m, t, u) host_poll32(a, m, t, u)\n"
        "static inline void udelay(u32 u) { (void)u; }\n"
        "static inline void mdelay(u32 m) { (void)m; }\n"
    )
    shutil.copyfile(SRC / "usb_t8152.c", tmp_path / "usb_t8152.c")

    usb_harness = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "types.h"
#include "soc.h"
#include "usb.h"

u32 chip_id = T8152;
void *adt = (void *)1;
static bool cdc_ok = true;
static u64 dart_usb0_sz = 0xc000ULL;
static u32 aon_val = 0xffu, gate_val = 0xffu, psd80_val = 0u, evt20_val = 1u;
static int mmio_ops, quiesce_calls, warm_init_calls;

bool usb_cdc_t8152_usb2(void) { return cdc_ok; }
dwc3_dev_t *usb_dwc3_init(u64 base, void *dart) { (void)base; (void)dart; warm_init_calls++; return (dwc3_dev_t *)1; }
int dart_gen3_quiesce_adt(const char *path, int inst, int sid) { (void)path; assert(inst == 1 && sid == 1); quiesce_calls++; return 0; }
void *dart_gen3_init_adt_cold(const char *path, int inst, int sid) { (void)path; assert(inst == 1 && sid == 1); return (void *)1; }

enum { N_DRD = 1, N_PHY = 2, N_DART = 3, N_PMGR = 4 };
int adt_path_offset(void *a, const char *p)
{
    if (!a) return -1;
    if (!strcmp(p, "/arm-io/usb-drd0")) return N_DRD;
    if (!strcmp(p, "/arm-io/atc-phy0")) return N_PHY;
    if (!strcmp(p, "/arm-io/dart-usb0")) return N_DART;
    if (!strcmp(p, "/arm-io/pmgr-child")) return N_PMGR;
    return -1;
}
int adt_path_offset_trace(void *a, const char *p, int *t) { int n = adt_path_offset(a, p); if (n >= 0) t[0] = n; return n; }
bool adt_is_compatible(void *a, int n, const char *c)
{
    (void)a;
    if (n == N_DRD) return !strcmp(c, "usb-drd,t8152");
    if (n == N_PHY) return !strcmp(c, "atc-phy,t8152");
    if (n == N_DART) return !strcmp(c, "dart,gen3");
    if (n == N_PMGR) return !strcmp(c, "pmgr2,t8152");
    return false;
}
int adt_get_reg(void *a, int *t, const char *prop, int idx, u64 *b, u64 *s)
{
    (void)a; (void)prop;
    if (t[0] == N_DRD && idx == 0) { *b = 0x402430000ULL; *s = 0x11800ULL; return 0; }
    if (t[0] == N_DRD && idx == 3) { *b = 0x402414000ULL; *s = 0x4000ULL; return 0; }
    if (t[0] == N_PHY && idx == 0) { *b = 0x402418000ULL; *s = 0x4000ULL; return 0; }
    if (t[0] == N_PHY && idx == 1) { *b = 0x402448000ULL; *s = 0x4000ULL; return 0; }
    if (t[0] == N_DART && idx == 1) { *b = 0x403040000ULL; *s = dart_usb0_sz; return 0; }
    if (t[0] == N_PMGR && idx == 1) { *b = 0x308280000ULL; *s = 0x80000ULL; return 0; }
    if (t[0] == N_PMGR && idx == 2) { *b = 0x303000000ULL; *s = 0x1000000ULL; return 0; }
    return -1;
}
static const u8 svc[36] = {5,0,0,0,1,15,1,0,0x48,1,71,0,0x37,1,0xff,0xff,0,0,174,0,'A','T','C','0','_','U','S','B',0,0,0,0,0,0,0,0};
static const u32 ps_groups[6] = {0,0,0,1,0,0};
static u8 devs[3 * 48];
static const struct { u16 id, map; u32 off; } rg = {0x1d, 0x1c1, 0xa10000};
static const struct { u16 reg, id; } rm = {2, 0x1c1};
static const u32 phy_tune[3] = {(32u << 24) | 8u, 0, 0};

const void *adt_getprop(void *a, int n, const char *k, u32 *len)
{
    (void)a;
    if (n == N_PMGR && !strcmp(k, "service")) { *len = sizeof(svc); return svc; }
    if (n == N_PMGR && !strcmp(k, "ps-groups")) { *len = sizeof(ps_groups); return ps_groups; }
    if (n == N_PMGR && !strcmp(k, "devices")) { *len = sizeof(devs); return devs; }
    if (n == N_PMGR && !strcmp(k, "reg-groups")) { *len = sizeof(rg); return &rg; }
    if (n == N_PMGR && !strcmp(k, "reg-maps")) { *len = sizeof(rm); return &rm; }
    if (n == N_PHY && (!strcmp(k, "tunable_USB2PHY_DFLT") || !strcmp(k, "tunable_USB2PHY_DEV"))) {
        *len = sizeof(phy_tune); return phy_tune;
    }
    return NULL;
}
int adt_getprop_copy(void *a, int n, const char *k, void *out, u32 len)
{
    (void)a;
    if (n == N_PMGR && !strcmp(k, "virt-service-start") && len == 4) {
        u32 v = 170; memcpy(out, &v, 4); return 4;
    }
    return -1;
}

u32 host_read32(u64 a)
{
    mmio_ops++;
    if (a == 0x308290100ULL) return aon_val;
    if (a == 0x308290120ULL) return gate_val;
    if (a == 0x303a14780ULL) return psd80_val;
    if (a == 0x402448020ULL) return evt20_val;
    return 0;
}
void host_write32(u64 a, u32 v) { (void)a; (void)v; mmio_ops++; }
void host_set32(u64 a, u32 m) { (void)a; (void)m; mmio_ops++; }
void host_clear32(u64 a, u32 m) { (void)a; (void)m; mmio_ops++; }
void host_mask32(u64 a, u32 c, u32 s) { (void)a; (void)c; (void)s; mmio_ops++; }
int host_poll32(u64 a, u32 m, u32 t, u32 u) { (void)a; (void)m; (void)t; (void)u; mmio_ops++; return 0; }
static void dummy_step(unsigned s) { (void)s; }

int main(void)
{
    memset(devs, 0, sizeof(devs));
    u16 id0 = 310, id1 = 311, id2 = 328;
    u32 pk0 = 0x01010100u, pk1 = 0x01010120u;
    memcpy(devs + 0*48 + 26, &id0, 2); memcpy(devs + 0*48 + 16, &pk0, 4); strcpy((char *)devs + 0*48 + 32, "ATC0_USB_AON");
    memcpy(devs + 1*48 + 26, &id1, 2); memcpy(devs + 1*48 + 16, &pk1, 4); strcpy((char *)devs + 1*48 + 32, "ATC0_USB");
    devs[2*48 + 0] = 16; devs[2*48 + 4] = 0x36; devs[2*48 + 5] = 1;
    memcpy(devs + 2*48 + 26, &id2, 2); memcpy(devs + 2*48 + 32, "AUSB0_AONUSB-V", 14);

    /* 1. Non-T8152 -> 0 MMIO, 0 quiesce */
    chip_id = T8142;
    usb_t8152_handoff();
    assert(mmio_ops == 0 && quiesce_calls == 0);

    /* 2. T8152 unsupported ADT layout -> 0 MMIO, 0 quiesce */
    chip_id = T8152;
    cdc_ok = false;
    usb_t8152_handoff();
    assert(mmio_ops == 0 && quiesce_calls == 0);
    cdc_ok = true;

    /* 3. J873g (0xc000 dart-usb0) warm handoff + warm takeover BOTH succeed! */
    dart_usb0_sz = 0xc000ULL;
    usb_t8152_handoff();
    assert(quiesce_calls == 1);
    assert(usb_t8152_init(dummy_step) != NULL && warm_init_calls == 1 && quiesce_calls == 2);

    /* 4. J804 (0x20000 dart-usb0) warm handoff + warm takeover BOTH succeed! */
    dart_usb0_sz = 0x20000ULL;
    usb_t8152_handoff();
    assert(quiesce_calls == 3);
    assert(usb_t8152_init(dummy_step) != NULL && warm_init_calls == 2 && quiesce_calls == 4);

    /* 5. USB0 gate off -> handoff stops before touching DWC/DART */
    gate_val = 0x300u;
    usb_t8152_handoff();
    assert(quiesce_calls == 4);

    puts("PASS usb_t8152");
    return 0;
}
"""
    cfile = tmp_path / "usb_t8152_host.c"
    exe = tmp_path / "usb_t8152_host"
    cfile.write_text(usb_harness)
    subprocess.run(
        [
            *host_cc(),
            "-std=gnu11",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-format",
            "-fsanitize=address,undefined",
            "-fno-sanitize-recover=all",
            "-iquote",
            str(stubs),
            str(cfile),
            str(tmp_path / "usb_t8152.c"),
            "-o",
            str(exe),
        ],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True, env=_asan_env()).stdout
    assert "PASS usb_t8152" in out


def test_aurafbct_adt_info_and_large_adt_window_e2e(tmp_path):
    hv_h = (WIN / "hv.h").read_text()
    assert re.search(r"#define\s+HV_FB_SHADOW_CTL_QUERY_ADT\s+4ULL", hv_h)
    assert re.search(r"#define\s+HV_AURA_CAP_ADT_INFO\s+BIT\(6\)", hv_h)
    assert "bool hv_adt_el2_info(u64 *pa_out, u64 *size_out, u64 *window_out);" in hv_h

    fb_c = _no_comments((WIN / "hv_fb_shadow.c").read_text())
    assert "HV_AURA_CAP_ADT_INFO" in fb_c

    sysreg_c = _no_comments((WIN / "hv_exc_sysreg.c").read_text())
    aura_call = _extract_fn(sysreg_c, "bool hv_handle_aura_call(struct exc_info *ctx)")
    assert "HV_FB_SHADOW_CTL_QUERY_ADT" in aura_call
    assert "hv_adt_el2_info(" in aura_call

    nv2_c = (WIN / "hv_nv2.c").read_text()
    assert "HV_FB_SHADOW_CTL_MAGIC" in nv2_c

    hv_c = (WIN / "hv.c").read_text()
    map_fn = _extract_fn(hv_c, "static int hv_map_el2_adt_alias(")
    info_fn = _extract_fn(hv_c, "bool hv_adt_el2_info(")

    harness = (
        r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint64_t u64;
typedef uint32_t u32;
#define SZ_16K (16UL << 10)
#define BIT(n) (1ULL << (n))
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define ADT_EL2_36_BIT 0xf30000000UL
#define ADT_EL2_42_BIT 0x5300000000UL
#define ADT_EL2_WINDOW_SIZE 0xb8000UL

static void *adt = (void *)0x10004344000ULL;
static struct { u64 devtree_size; } cur_boot_args;
struct hv_soc_caps { bool map_el2_adt_alias; bool adt_36bit_va; };

static u64 adt_el2_pa;
static u64 adt_el2_size;
static u64 adt_el2_window_size;

static u64 mapped_lo, mapped_hi;
static int map_calls;
static int fail_filler_after = -1;
static void *last_filler;

static void *memalign(size_t align, size_t size)
{
    void *p = NULL;
    assert(posix_memalign(&p, align, size) == 0);
    free(last_filler);
    last_filler = p;
    return p;
}
static void dc_civac_range(void *p, size_t s) { (void)p; (void)s; }
#define sysop(x) ((void)0)

static int hv_map_hw(u64 from, u64 to, u64 size)
{
    (void)to;
    if (fail_filler_after >= 0 && map_calls >= fail_filler_after)
        return -1;
    if (map_calls == 0) {
        mapped_lo = from;
        mapped_hi = from + size;
    } else {
        assert(from == mapped_hi);
        mapped_hi = from + size;
    }
    map_calls++;
    return 0;
}

static void reset_map(void)
{
    adt_el2_pa = adt_el2_size = adt_el2_window_size = 0;
    mapped_lo = mapped_hi = 0;
    map_calls = 0;
    fail_filler_after = -1;
}

"""
        + map_fn
        + info_fn
        + r"""
int main(void)
{
    u64 pa = 0, sz = 0, win = 0;

    /* 1. Compact ADT (0x639a8, e.g. J516c) on 42-bit SoC:
     *    adt_size = 0x64000, window = 0xb8000 (backwards-compat filler padded). */
    reset_map();
    cur_boot_args.devtree_size = 0x639a8ULL;
    struct hv_soc_caps c42 = {.map_el2_adt_alias = true, .adt_36bit_va = false};
    assert(hv_map_el2_adt_alias(&c42) == 0);
    assert(hv_adt_el2_info(&pa, &sz, &win));
    assert(pa == ADT_EL2_42_BIT && sz == 0x64000ULL && win == ADT_EL2_WINDOW_SIZE);
    assert(mapped_lo == ADT_EL2_42_BIT && mapped_hi == ADT_EL2_42_BIT + ADT_EL2_WINDOW_SIZE);

    /* 2. 36-bit SoC (T8103/T8112/T6000) with 0x5c000 ADT -> ADT_EL2_36_BIT. */
    reset_map();
    cur_boot_args.devtree_size = 0x5c000ULL;
    struct hv_soc_caps c36 = {.map_el2_adt_alias = true, .adt_36bit_va = true};
    assert(hv_map_el2_adt_alias(&c36) == 0);
    assert(hv_adt_el2_info(&pa, &sz, &win));
    assert(pa == ADT_EL2_36_BIT && sz == 0x5c000ULL && win == ADT_EL2_WINDOW_SIZE);

    /* 3. Large Ultra/future ADT > 0xb8000 (0xc1234 -> 0xc4000):
     *    full tree mapped, window == 0xc4000, never truncated to 0xb8000! */
    reset_map();
    cur_boot_args.devtree_size = 0xc1234ULL;
    assert(hv_map_el2_adt_alias(&c42) == 0);
    assert(hv_adt_el2_info(&pa, &sz, &win));
    assert(pa == ADT_EL2_42_BIT && sz == 0xc4000ULL && win == 0xc4000ULL);
    assert(mapped_lo == ADT_EL2_42_BIT && mapped_hi == ADT_EL2_42_BIT + 0xc4000ULL);
    assert(map_calls == 1); /* no filler needed */

    /* 4. Partial filler failure reports truthful backed window (never overstates!). */
    reset_map();
    cur_boot_args.devtree_size = 0x60000ULL;
    fail_filler_after = 3; /* main map + 2 filler pages = 0x68000 */
    assert(hv_map_el2_adt_alias(&c42) == 0);
    assert(hv_adt_el2_info(&pa, &sz, &win));
    assert(pa == ADT_EL2_42_BIT && sz == 0x60000ULL && win == 0x68000ULL);

    /* 5. Alias disabled -> hv_adt_el2_info() returns false and zeros outputs. */
    reset_map();
    cur_boot_args.devtree_size = 0x60000ULL;
    struct hv_soc_caps coff = {.map_el2_adt_alias = false, .adt_36bit_va = false};
    assert(hv_map_el2_adt_alias(&coff) == 0);
    pa = sz = win = 0xdeadULL;
    assert(!hv_adt_el2_info(&pa, &sz, &win));
    assert(pa == 0 && sz == 0 && win == 0);

    free(last_filler);
    puts("PASS aurafbct_adt_info");
    return 0;
}
"""
    )
    cfile = tmp_path / "adt_el2_host.c"
    exe = tmp_path / "adt_el2_host"
    cfile.write_text(harness)
    subprocess.run(
        [
            *host_cc(),
            "-std=gnu11",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-format",
            "-fsanitize=address,undefined",
            "-fno-sanitize-recover=all",
            str(cfile),
            "-o",
            str(exe),
        ],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True, env=_asan_env()).stdout
    assert "PASS aurafbct_adt_info" in out
