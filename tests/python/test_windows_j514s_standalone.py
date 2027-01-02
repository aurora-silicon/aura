# SPDX-License-Identifier: MIT
"""Host tests for native standalone winmu= support on T6030 (J514s, Mac15,6).

Exercises:
1. Compiled C host verification (ASan+UBSan) of src/hv/windows/hv_pcie_t6030.c:
   - NWH2 v2 PTE encoding, reservation bounds + pmap-io-ranges / mcc_carveouts
     overlap rejection, apcie ADT port geometry, function-perst parsing, and
     byte-for-byte 64 KiB carveout equivalence with proxyclient/aura/windows_pcie_t6031.py.
2. Compiled C host verification (ASan+UBSan) of hv_windows_mtp_clear_stale_dart()
   and hv_windows_mtp_stage_pa() in src/hv/windows/mtp_handoff.c.
3. Declarative hv_soc_caps, standalone USB Port 0 PMGR reset, and
   hv_boot_windows_mu_standalone() ordering contracts.
"""

from pathlib import Path
import re
import struct
import subprocess
import sys
import zlib

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"
sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_windows_t8142_caps import caps_rows, field  # noqa: E402


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def extract_c_fn(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth = 0
    for i in range(brace, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(f"unterminated body for {signature}")


def _python_nwh2_carveout(rsv_base, guest_top, phys_top, dart0_base):
    """Reference 64 KiB NWH2 v2 carveout matching proxyclient/aura/windows_pcie_t6031.py."""
    def _pte(pa):
        return (0xfff << 40) | (((pa >> 14) & 0x3fffffff) << 10) | 1

    rsv_size = 0x10000
    l1_phys = rsv_base
    msi_l2_phys = rsv_base + 0x4000
    desc_phys = rsv_base + 0xc000

    l1 = bytearray(0x4000)
    msi_l2 = bytearray(0x4000)
    client_l2 = bytearray(0x4000)
    desc_page = bytearray(0x4000)

    struct.pack_into("<Q", l1, 127 * 8, _pte(msi_l2_phys))
    struct.pack_into("<Q", msi_l2, 2047 * 8, _pte(0xffffc000))

    l1_crc = zlib.crc32(l1) & 0xffffffff
    msi_l2_crc = zlib.crc32(msi_l2) & 0xffffffff

    def _pack(crc):
        return struct.pack(
            "<IHHIHHQQQQQQQQIIII",
            0x3248574e, 2, 96, 1, 1, 14,
            rsv_base, rsv_size, guest_top, phys_top, dart0_base,
            l1_phys, msi_l2_phys, desc_phys,
            l1_crc, msi_l2_crc, crc, 0,
        )

    desc_crc = zlib.crc32(_pack(0)) & 0xffffffff
    desc_page[:96] = _pack(desc_crc)
    return bytes(l1 + msi_l2 + client_l2 + desc_page), desc_crc


def test_pcie_t6030_helpers_and_nwh2_carveout_match_python(tmp_path):
    rsv_base = 0x1047fff0000
    guest_top = 0x10430000000
    phys_top = 0x10480000000
    dart0_base = 0x594000000
    expected_blob, expected_crc = _python_nwh2_carveout(rsv_base, guest_top, phys_top, dart0_base)

    out_bin = tmp_path / "carveout.bin"
    harness = tmp_path / "pcie_t6030_host.c"
    harness.write_text(f"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define PACKED __attribute__((packed))
#define TYPES_H
#define MCC_H
struct mcc_carveout {{ u64 base; u64 size; }};

#include "src/hv/windows/hv_pcie_t6030.h"

static void put_u32(u8 *p, u32 v) {{ memcpy(p, &v, 4); }}
static void put_u64(u8 *p, u64 v) {{ memcpy(p, &v, 8); }}

int main(void)
{{
    /* 1. apcie ADT port geometry */
    u32 preg = 0, phy = 0;
    assert(hv_apcie_port_regs_from_geometry(7, 23, 4, 0, &preg, &phy) && preg == 7 && phy == 9);
    assert(hv_apcie_port_regs_from_geometry(7, 23, 4, 1, &preg, &phy) && preg == 11 && phy == 13);
    assert(hv_apcie_port_regs_from_geometry(7, 15, 2, 0, &preg, &phy) && preg == 7 && phy == 9);
    assert(hv_apcie_port_regs_from_geometry(7, 15, 2, 1, &preg, &phy) && preg == 11 && phy == 13);
    assert(!hv_apcie_port_regs_from_geometry(7, 23, 1, 0, &preg, &phy));
    assert(!hv_apcie_port_regs_from_geometry(7, 24, 4, 0, &preg, &phy));
    assert(!hv_apcie_port_regs_from_geometry(7, 15, 4, 0, &preg, &phy));
    assert(!hv_apcie_port_regs_from_geometry(7, 23, 4, 4, &preg, &phy));
    assert(!hv_apcie_port_regs_from_geometry(7, 39, 9, 0, &preg, &phy));
    assert(!hv_apcie_port_regs_from_geometry(UINT32_MAX - 2U, UINT32_MAX, 4, 0, &preg, &phy));

    /* 2. function-perst parsing */
    u8 fp[16];
    u32 pin = 0;
    put_u32(fp + 0, 0x55);
    put_u32(fp + 4, HV_ADT_GPIO_FOURCC);
    put_u32(fp + 8, 0xA7);
    put_u32(fp + 12, 0);
    assert(hv_apcie_parse_function_perst(fp, sizeof(fp), 0x55, &pin) && pin == 0xA7);
    assert(!hv_apcie_parse_function_perst(fp, 12, 0x55, &pin));
    assert(!hv_apcie_parse_function_perst(fp, sizeof(fp), 0x56, &pin));
    put_u32(fp + 4, 0x504d4752);
    assert(!hv_apcie_parse_function_perst(fp, sizeof(fp), 0x55, &pin));
    put_u32(fp + 4, HV_ADT_GPIO_FOURCC);
    put_u32(fp + 8, 256);
    assert(!hv_apcie_parse_function_perst(fp, sizeof(fp), 0x55, &pin));

    /* 3. NWH2 reservation bounds & overlap checks */
    u8 pmap[48];
    memset(pmap, 0, sizeof(pmap));
    put_u64(pmap + 0, 0x10440000000ULL);
    put_u64(pmap + 8, 0x10000000ULL);
    struct mcc_carveout mcc[1] = {{{{ 0x10460000000ULL, 0x10000000ULL }}}};
    u64 rsv = 0;
    assert(hv_nwh2_derive_reservation({guest_top}ULL, {phys_top}ULL, pmap, sizeof(pmap),
                                      mcc, 1, &rsv));
    assert(rsv == {rsv_base}ULL);

    /* Reject NULL pmap, NULL carveouts with non-zero count, too-small phys_top,
     * TTBR 28-bit PFN overflow, guest_top too close, overflow. */
    assert(!hv_nwh2_derive_reservation({guest_top}ULL, {phys_top}ULL, NULL, 0, mcc, 1, &rsv));
    assert(!hv_nwh2_derive_reservation({guest_top}ULL, {phys_top}ULL, pmap, sizeof(pmap), NULL, 1, &rsv));
    assert(!hv_nwh2_derive_reservation(0, 0x10000ULL, pmap, sizeof(pmap), NULL, 0, &rsv));
    assert(!hv_nwh2_derive_reservation({guest_top}ULL, (1ULL << 42) + 0x10000ULL, pmap, sizeof(pmap),
                                       NULL, 0, &rsv));
    assert(!hv_nwh2_derive_reservation({rsv_base}ULL - 0x3fffULL, {phys_top}ULL, pmap, sizeof(pmap),
                                       NULL, 0, &rsv));
    assert(!hv_nwh2_derive_reservation(UINT64_MAX - 0x1000ULL, {phys_top}ULL, pmap, sizeof(pmap),
                                       NULL, 0, &rsv));

    /* Reject overlap with pmap-io-ranges. */
    put_u64(pmap + 24, {rsv_base}ULL);
    put_u64(pmap + 32, 0x4000ULL);
    assert(!hv_nwh2_derive_reservation({guest_top}ULL, {phys_top}ULL, pmap, sizeof(pmap),
                                       mcc, 1, &rsv));
    put_u64(pmap + 24, 0);
    put_u64(pmap + 32, 0);

    /* Reject overlap with mcc_carveouts. */
    mcc[0].base = {rsv_base}ULL + 0xc000ULL;
    mcc[0].size = 0x4000ULL;
    assert(!hv_nwh2_derive_reservation({guest_top}ULL, {phys_top}ULL, pmap, sizeof(pmap),
                                       mcc, 1, &rsv));

    /* 4. Carveout blob generation */
    static u8 blob[HV_NWH2_RSV_SIZE];
    u32 crc = 0;
    hv_nwh2_build_carveout(blob, {rsv_base}ULL, {guest_top}ULL, {phys_top}ULL,
                           {dart0_base}ULL, &crc);
    assert(crc == {expected_crc}U);

    FILE *f = fopen("{out_bin}", "wb");
    assert(f != NULL);
    assert(fwrite(blob, 1, sizeof(blob), f) == sizeof(blob));
    fclose(f);
    puts("PASS pcie_t6030_host");
    return 0;
}}
""")
    exe = tmp_path / "pcie_t6030_host"
    subprocess.run(
        [*host_cc(), "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
         "-fno-sanitize-recover=all", "-DHV_PCIE_T6030_HOST",
         f"-I{REPO}", f"-I{REPO / 'src'}", f"-I{WIN}",
         str(harness), str(WIN / "hv_pcie_t6030.c"), str(REPO / "src/tinf/crc32.c"),
         "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS pcie_t6030_host" in out
    assert out_bin.read_bytes() == expected_blob


def test_mtp_clear_stale_dart_guards_and_stage_pa(tmp_path):
    mtp_src = (WIN / "mtp_handoff.c").read_text()
    stage_fn = extract_c_fn(mtp_src, "static u64 mtp_stage_pa_for_soc(u32 soc_chip_id)")
    res_fn = extract_c_fn(mtp_src, "bool hv_windows_mtp_reservation(")
    clear_fn = extract_c_fn(mtp_src, "void hv_windows_mtp_clear_stale_dart(void)")

    harness = tmp_path / "mtp_stale_host.c"
    harness.write_text(f"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef unsigned long u64;
_Static_assert(sizeof(u64) == 8, "u64 must be 64-bit");
#define BIT(x) (1ULL << (x))
#define MTP_PATH "/arm-io/mtp"
#define DART_PATH "/arm-io/dart-mtp"
#define MTP_T8132_STAGE_PA 0x10110000000ULL
#define MTP_RESERVE_SIZE 0x200000ULL
#define MTP_V8_RESERVE_SIZE 0x1000000ULL
#define DART_PROTECT 0x200
#define DART_ENABLE  0xc00
#define DART_DISABLE 0xc20
#define DART_TCR     0x1000
#define DART_TTBR    0x1400
#define DART_TLBI    0x80
#define T8112 0x8112
#define T6020 0x6020
#define T6021 0x6021
#define T8122 0x8122
#define T8132 0x8132
#define T6030 0x6030
#define T6031 0x6031
#define T6034 0x6034
#define T6040 0x6040
#define T6041 0x6041
#define T8140 0x8140
#define T8142 0x8142
#define T6050 0x6050
#define T6051 0x6051
#define T8152 0x8152

enum exc_guard_t {{ GUARD_OFF, GUARD_MARK = 1, GUARD_SILENT = 0x100 }};
static enum exc_guard_t exc_guard = GUARD_OFF;
static int exc_count = 0;
static void *adt = (void *)1;
static u32 chip_id = T6030;

static const char *mtp_compat = "iop,ascwrap-v6";
static const char *dart_compat = "dart,t8110";
static u32 model_sid = 1;
static const u64 ASC_BASE = 0x294600000ULL;
static const u64 DART_BASE = 0x294800000ULL;
static u32 reg_ctrl, reg_prot, reg_en, reg_tcr, reg_ttbr, reg_tlbi;
static unsigned write_count, disable_mask, tlbi_cmd;
static bool fault_on_read;

static int adt_path_offset(const void *t, const char *p)
{{
    (void)t;
    if (!strcmp(p, MTP_PATH)) return 1;
    if (!strcmp(p, DART_PATH)) return 2;
    if (!strcmp(p, DART_PATH "/mapper-mtp")) return 3;
    return -1;
}}
static bool adt_is_compatible(const void *t, int node, const char *c)
{{
    (void)t;
    if (node == 1) return !strcmp(c, mtp_compat);
    if (node == 2) return !strcmp(c, dart_compat);
    return false;
}}
static bool prop32(int node, const char *name, u32 *v)
{{
    if (node == 3 && !strcmp(name, "reg")) {{ *v = model_sid; return true; }}
    return false;
}}
static bool reg(const char *path, int idx, u64 *base, u64 *size)
{{
    if (idx != 0) return false;
    if (!strcmp(path, MTP_PATH)) {{ *base = ASC_BASE; *size = 0x8000; return true; }}
    if (!strcmp(path, DART_PATH)) {{ *base = DART_BASE; *size = 0x4000; return true; }}
    return false;
}}
static bool power(const char *path) {{ (void)path; return true; }}
static u32 read32(u64 addr)
{{
    if (fault_on_read) exc_count++;
    if (addr == ASC_BASE + 0x44) return reg_ctrl;
    if (addr == DART_BASE + DART_PROTECT) return reg_prot;
    if (addr == DART_BASE + DART_ENABLE) return reg_en;
    if (addr == DART_BASE + DART_TCR + 4 * model_sid) return reg_tcr;
    if (addr == DART_BASE + DART_TTBR + 4 * model_sid) return reg_ttbr;
    if (addr == DART_BASE + DART_TLBI) return reg_tlbi;
    assert(!"unexpected read32");
    return 0;
}}
static void write32(u64 addr, u32 v)
{{
    write_count++;
    if (addr == DART_BASE + DART_TCR + 4 * model_sid) reg_tcr = v;
    else if (addr == DART_BASE + DART_TTBR + 4 * model_sid) reg_ttbr = v;
    else if (addr == DART_BASE + DART_DISABLE) {{ disable_mask = v; reg_en &= ~v; }}
    else if (addr == DART_BASE + DART_TLBI) {{ tlbi_cmd = v; reg_tlbi = 0; }}
    else assert(!"unexpected write32");
}}
static int poll32(u64 addr, u32 mask, u32 target, u32 timeout)
{{
    (void)timeout;
    return (read32(addr) & mask) != target;
}}
static void sysop(const char *op) {{ assert(!strcmp(op, "dsb sy") || !strcmp(op, "isb")); }}

{stage_fn}
{res_fn}
{clear_fn}

static void reset_state(void)
{{
    exc_guard = GUARD_OFF;
    exc_count = 0;
    mtp_compat = "iop,ascwrap-v6";
    dart_compat = "dart,t8110";
    reg_ctrl = 0; reg_prot = 0; reg_en = 0; reg_tcr = 0; reg_ttbr = 0; reg_tlbi = 0;
    write_count = 0; disable_mask = 0; tlbi_cmd = 0; fault_on_read = false;
}}

int main(void)
{{
    u64 base = 0, sz = 0;
    bool below = false;
    chip_id = T6030;
    assert(hv_windows_mtp_reservation(&base, &sz, &below) &&
           base == 0x10100000000ULL && sz == 0x200000ULL && !below);
    chip_id = T8142;
    assert(hv_windows_mtp_reservation(&base, &sz, &below) &&
           base == 0x10020000000ULL && sz == 0x200000ULL && below);

    /* Case 1: Stale macOS TCR + TTBR + ENABLE cleared when ASC stopped & DART unlocked. */
    reset_state();
    reg_tcr = 0x701; reg_ttbr = 0x40012345; reg_en = BIT(1);
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 4 && reg_tcr == 0 && reg_ttbr == 0 && reg_en == 0);
    assert(disable_mask == BIT(1) && tlbi_cmd == ((1U << 8) | 1U) && exc_guard == GUARD_OFF);

    /* Case 2: Stale ENABLE alone is also cleared. */
    reset_state();
    reg_en = BIT(1);
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 4 && reg_en == 0);

    /* Case 3: Running ASC must NEVER be torn down. */
    reset_state();
    reg_ctrl = BIT(4); reg_tcr = 0x701; reg_ttbr = 1; reg_en = BIT(1);
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0 && reg_tcr == 0x701 && exc_guard == GUARD_OFF);

    /* Case 4: Locked DART must NEVER be written. */
    reset_state();
    reg_prot = 1; reg_tcr = 0x701; reg_ttbr = 1;
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0 && reg_tcr == 0x701);

    /* Case 5: Busy TLBI must NEVER be written. */
    reset_state();
    reg_tlbi = BIT(31); reg_tcr = 0x701;
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0);

    /* Case 6: Already clean stream (TCR=0 or TCR=1, TTBR=0, EN=0) is untouched. */
    reset_state();
    reg_tcr = 1;
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0);

    /* Case 7: T8152 ascwrap-v8 is untouched. */
    reset_state();
    mtp_compat = "iop,ascwrap-v8"; reg_tcr = 0x701;
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0);

    /* Case 8: MMIO fault during probe skips writes cleanly and restores exc_guard. */
    reset_state();
    fault_on_read = true; reg_tcr = 0x701;
    hv_windows_mtp_clear_stale_dart();
    assert(write_count == 0 && exc_guard == GUARD_OFF);

    puts("PASS mtp_stale_host");
    return 0;
}}
""")
    exe = tmp_path / "mtp_stale_host"
    subprocess.run(
        [*host_cc(), "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
         "-fno-sanitize-recover=all", str(harness), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS mtp_stale_host" in out


def test_t6030_standalone_caps_and_wiring():
    rows = caps_rows((WIN / "hv_platform.c").read_text())
    t6030 = [r for r in rows if field(r, "chip_id") == "T6030" and field(r, "board_id") == "0"]
    assert len(t6030) == 1
    row = t6030[0]
    for cap in ("standalone_board_prep", "standalone_mtp", "standalone_launcher_map",
                "standalone_unified_display", "standalone_hide_logstrip", "standalone_cpufreq_init",
                "guest_owns_ans", "release_non_proxy_usb", "restore_hpm_irqs",
                "restore_proxy_hpm_irqs", "alias_port2_axi2af"):
        assert field(row, cap) == "true", cap

    # T8152 keeps T6030 standalone-only caps off; T8142 keeps standalone_hide_logstrip off.
    for r in [x for x in rows if field(x, "chip_id") == "T8152"]:
        assert field(r, "standalone_mtp") != "true"
        assert field(r, "standalone_launcher_map") != "true"
        assert field(r, "standalone_hide_logstrip") != "true"
    for r in [x for x in rows if field(x, "chip_id") == "T8142"]:
        assert field(r, "standalone_hide_logstrip") != "true"

    hv_c = no_comments((WIN / "hv.c").read_text())

    # hv_init() leaves standalone USB release to point-of-no-return in hv_boot_windows_mu_standalone().
    hv_init_fn = extract_c_fn(hv_c, "int hv_init(void)")
    assert "if (caps->release_non_proxy_usb && !hv_standalone_mu_active())" in hv_init_fn
    assert "usb_release_non_proxy_for_guest(uartproxy_iodev);" in hv_init_fn

    # src/usb.c resets ATC0_USB / ATC0_USB_AON too when port 0 is released (keep != IODEV_USB0).
    usb_c = no_comments((REPO / "src/usb.c").read_text())
    rel_fn = extract_c_fn(usb_c, "void usb_release_non_proxy_for_guest(iodev_id_t keep)")
    assert "if ((iodev_id_t)(IODEV_USB0 + idx) == keep)" in rel_fn
    assert "if (usb_windows_proxy_usb0_only() && idx != 0)" not in rel_fn
    assert "if (usb_windows_proxy_usb0_only()) {" in rel_fn

    # hv_standalone_prepare_board() checks /arm-io/spi3 presence before powering it.
    prep_fn = extract_c_fn(hv_c, "static void hv_standalone_prepare_board(void)")
    assert 'adt_path_offset(adt, "/arm-io/spi3") >= 0' in prep_fn

    # hv_boot_windows_mu_standalone() ordering invariants.
    boot_fn = extract_c_fn(hv_c, "int hv_boot_windows_mu_standalone(void *mu_image, size_t mu_size)")
    i_mtp_clear = boot_fn.index("hv_windows_mtp_clear_stale_dart();")
    i_mtp_flag = boot_fn.index("flags |= HV_WINDOWS_MTP;")
    i_pcie_pwr = boot_fn.index("hv_pcie_t6030_power_rails()")
    i_cfg = boot_fn.index("hv_windows_configure(flags)")
    i_init = boot_fn.index("hv_init()")
    i_armio = boot_fn.index("hv_standalone_map_low()")
    i_pcie_ho = boot_fn.index("hv_pcie_t6030_handoff(")
    i_mu_slot = boot_fn.index("u64 mu_slot = ALIGN_UP((u64)mu_size, mu_slot_align);")
    i_mtp_ovl = boot_fn.index("mtp_stage < cursor")
    i_usb_prop = boot_fn.index('"aura,windows-usb-j514s-v1"')
    i_wl_prop = boot_fn.index('"aura,windows-wireless-v2"')
    i_disp_prop = boot_fn.index("HV_WINDOWS_UNIFIED_DISPLAY_PROPERTY")
    i_top_dram = boot_fn.index("hv_standalone_map_high_ram(orig_mem_top)")
    i_usb_rel = boot_fn.index("usb_release_non_proxy_for_guest(IODEV_MAX);")
    assert i_mtp_clear < i_mtp_flag < i_pcie_pwr < i_cfg < i_init < i_armio < i_pcie_ho
    assert i_pcie_ho < i_mu_slot < i_mtp_ovl < i_usb_prop < i_wl_prop < i_top_dram < i_usb_rel
    assert "if (t6030_pcie_handed_off)" in boot_fn
    assert '"aura,windows-mtp-disabled"' in boot_fn
    assert '"aura,mtp-afe-reset-hvc-v1"' in boot_fn
    assert "memset((u8 *)mu_base + mu_size, 0, mu_slot - mu_size);" in boot_fn
    assert "if (!caps->standalone_hide_logstrip)" in boot_fn
    assert "hv_pcie_t6030_teardown();" in boot_fn
    assert i_disp_prop < i_top_dram
    high_fn = extract_c_fn(hv_c, "static bool hv_standalone_map_high_ram(u64 orig_mem_top)")
    assert "if (hv_unmap(ustart, uend - ustart) < 0)" in high_fn

    # PCIe handoff quiesces dart-apcie0 SID 1 before zeroing rsv on fail, uses poll32() for TLBI,
    # and validates minimum MMIO window sizes.
    pcie_c = no_comments((WIN / "hv_pcie_t6030.c").read_text())
    handoff_fn = extract_c_fn(pcie_c, "int hv_pcie_t6030_handoff(u64 guest_top, u64 phys_top)")
    assert "poll32(dart0 + 0x80, 0x80000000U, 0, HV_PCIE_T6030_TLBI_TIMEOUT) < 0" in handoff_fn
    assert handoff_fn.index("pcie_dart_quiesce_sid1(dart0)") < handoff_fn.index("memset((void *)rsv, 0, HV_NWH2_RSV_SIZE)")
    assert "HV_PCIE_T6030_ECAM_MIN_SIZE" in handoff_fn
    assert "HV_PCIE_T6030_PORT_MIN_SIZE" in handoff_fn
    assert "HV_PCIE_T6030_DART_MIN_SIZE" in handoff_fn
    quiesce_fn = extract_c_fn(pcie_c, "static int pcie_dart_quiesce_sid1(u64 dart_base)")
    assert "poll32(dart_base + 0x80, 0x80000000U, 0, HV_PCIE_T6030_TLBI_TIMEOUT) < 0" in quiesce_fn
    td_fn = extract_c_fn(pcie_c, "void hv_pcie_t6030_teardown(void)")
    assert td_fn.index("pcie_dart_quiesce_sid1(t6030_handoff_dart0)") < td_fn.index("memset((void *)t6030_handoff_rsv, 0, HV_NWH2_RSV_SIZE)")
    assert td_fn.index("memset((void *)t6030_handoff_rsv, 0, HV_NWH2_RSV_SIZE)") < td_fn.index("pcie_shutdown();")

    # Clean exit respects standalone_hide_logstrip while fatal paths still force the strip.
    exit_fn = extract_c_fn(hv_c, "void hv_windows_system_exit(bool reset)")
    assert "if (!(hv_standalone_mu_active() && hv_soc_caps_get()->standalone_hide_logstrip))" in exit_fn
    fb_c = no_comments((WIN / "hv_fb_shadow.c").read_text())
    fatal_fn = extract_c_fn(fb_c, "void hv_fb_logstrip_fatal(u32 seconds)")
    i_clean_hide = fatal_fn.index("hv_logstrip_exit_was_clean() && hv_standalone_mu_active()")
    i_force = fatal_fn.index("hv_logstrip_force();")
    assert i_clean_hide < i_force


def test_standalone_map_armio_and_low_ram_host(tmp_path):
    hv_c = (WIN / "hv.c").read_text()
    hw_fn = extract_c_fn(hv_c, "static int hv_standalone_map_hw_range(u64 pa, u64 size)")
    cells_fn = extract_c_fn(hv_c, "static bool hv_adt_read_cells(int node, const char *name, u32 *out)")
    map_fn = extract_c_fn(hv_c, "static bool hv_standalone_map_low(void)")

    harness = tmp_path / "armio_map_host.c"
    harness.write_text(f"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef unsigned long u64;
_Static_assert(sizeof(u64) == 8, "u64 must be 64-bit");
#define SZ_16K 0x4000ULL
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define min(a, b) ((a) < (b) ? (a) : (b))

static void *adt = (void *)1;
static u64 ram_base = 0x10000000000ULL;
static struct {{ u64 phys_base; }} cur_boot_args = {{ 0x10001f98000ULL }};

static int armio_node = 1;
static u32 prop_ac = 2, prop_sc = 2, prop_pac = 2;
static u8 ranges_buf[128];
static u32 ranges_len = 0;

struct map_call {{ bool sw; u64 pa; u64 size; }};
static struct map_call calls[32];
static size_t call_count = 0;

static int adt_path_offset(const void *t, const char *p)
{{
    (void)t;
    return !strcmp(p, "/arm-io") ? armio_node : -1;
}}
static const void *adt_getprop(const void *t, int node, const char *name, u32 *len)
{{
    (void)t;
    if (node == 1 && !strcmp(name, "ranges")) {{
        if (len) *len = ranges_len;
        return ranges_len ? ranges_buf : NULL;
    }}
    if (node == 1 && !strcmp(name, "#address-cells")) {{
        if (len) *len = 4;
        return &prop_ac;
    }}
    if (node == 1 && !strcmp(name, "#size-cells")) {{
        if (len) *len = 4;
        return &prop_sc;
    }}
    if (node == 0 && !strcmp(name, "#address-cells")) {{
        if (len) *len = 4;
        return &prop_pac;
    }}
    return NULL;
}}
static int hv_map_hw(u64 ipa, u64 pa, u64 size)
{{
    assert(ipa == pa && ((pa | size) & (SZ_16K - 1)) == 0);
    assert(call_count < 32);
    calls[call_count++] = (struct map_call){{ false, pa, size }};
    return 0;
}}
static int hv_map_sw(u64 ipa, u64 pa, u64 size)
{{
    assert(ipa == pa && size > 0);
    assert(call_count < 32);
    calls[call_count++] = (struct map_call){{ true, pa, size }};
    return 0;
}}

{hw_fn}
{cells_fn}
{map_fn}

static void add_range(u64 child, u64 parent, u64 size)
{{
    memcpy(ranges_buf + ranges_len, &child, 8);
    memcpy(ranges_buf + ranges_len + 8, &parent, 8);
    memcpy(ranges_buf + ranges_len + 16, &size, 8);
    ranges_len += 24;
}}

int main(void)
{{
    /* 1. Valid /arm-io ranges (including unaligned edges & zero-page clip) + RAM-LOW. */
    ranges_len = 0; call_count = 0;
    add_range(0x0, 0x2000, 0x6000);                /* clipped to 0x4000..0x8000 */
    add_range(0x210000000ULL, 0x210000000ULL, 0x190000000ULL);
    add_range(0x700001000ULL, 0x700001000ULL, 0x9000ULL); /* 3K sw + 4K hw + 2K sw */
    assert(hv_standalone_map_low());
    assert(call_count == 6);
    assert(!calls[0].sw && calls[0].pa == 0x4000ULL && calls[0].size == 0x4000ULL);
    assert(!calls[1].sw && calls[1].pa == 0x210000000ULL && calls[1].size == 0x190000000ULL);
    assert(calls[2].sw && calls[2].pa == 0x700001000ULL && calls[2].size == 0x3000ULL);
    assert(!calls[3].sw && calls[3].pa == 0x700004000ULL && calls[3].size == 0x4000ULL);
    assert(calls[4].sw && calls[4].pa == 0x700008000ULL && calls[4].size == 0x2000ULL);
    assert(!calls[5].sw && calls[5].pa == 0x10000000000ULL && calls[5].size == 0x1f98000ULL);

    /* 2. Reject /arm-io range overlapping ram_base / cur_boot_args.phys_base or wrapping u64. */
    ranges_len = 0; call_count = 0;
    add_range(0x10000000000ULL, 0x10000000000ULL, 0x10000ULL);
    assert(!hv_standalone_map_low());
    ranges_len = 0; call_count = 0;
    add_range(0, 0xfffffffffffff000ULL, 0x4000ULL);
    assert(!hv_standalone_map_low());

    /* 3. Reject invalid cells / truncated ranges / missing /arm-io. */
    ranges_len = 0; add_range(0x210000000ULL, 0x210000000ULL, 0x4000ULL);
    prop_ac = 0; assert(!hv_standalone_map_low());
    prop_ac = 3; assert(!hv_standalone_map_low());
    prop_ac = 2; ranges_len -= 4; assert(!hv_standalone_map_low());
    ranges_len += 4; armio_node = -1; assert(!hv_standalone_map_low());

    puts("PASS armio_map_host");
    return 0;
}}
""")
    exe = tmp_path / "armio_map_host"
    subprocess.run(
        [*host_cc(), "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
         "-fno-sanitize-recover=all", str(harness), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS armio_map_host" in out
