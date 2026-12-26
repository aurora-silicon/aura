# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for Stage 1 slimming (STAGE1 build flag, T8103 ATC fuse split, proxy/payload gates)."""

from pathlib import Path
import re
import subprocess
import sys

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


def _make_vars(*extra):
    out = subprocess.check_output(
        ["make", "-pn", *extra, "all"],
        cwd=ROOT,
        text=True,
        stderr=subprocess.DEVNULL,
    )
    res = {}
    for name in ("CFG", "BUILD_ALL_OBJS", "STAGE1_BUILD"):
        m = re.search(rf"^{name}\s*:?=\s*(.*)$", out, re.M)
        res[name] = m.group(1).split() if m else []
    return res


def test_makefile_stage1_object_partition():
    stage1 = _make_vars("CHAINLOADING=1")
    assert "STAGE1" in stage1["CFG"]
    objs = set(stage1["BUILD_ALL_OBJS"])
    assert "build/atc_fuses_t8103.o" in objs
    assert "build/pcie.o" in objs
    assert "build/nvme.o" in objs
    assert "build/chainload.o" in objs
    assert "build/display.o" in objs

    stage2_only = {
        "build/kboot.o",
        "build/kboot_atc.o",
        "build/kboot_gpu.o",
        "build/kboot_display_handoff.o",
        "build/hv/hv.o",
        "build/dapf.o",
        "build/cpufreq.o",
        "build/bringup_t8152.o",
        "build/gxf.o",
        "build/gxf_asm.o",
        "build/minilzlib/lzmadec.o",
        "build/libfdt/fdt.o",
        "build/boot_storage.o",
        "build/boot_spec.o",
        "build/isp.o",
        "build/sio.o",
        "build/sep.o",
        "build/clk.o",
        "build/pcie_t8142.o",
        "build/pcie_fdt.o",
        "build/pcie_t6050.o",
        "build/mitigations.o",
    }
    assert objs.isdisjoint(stage2_only), f"Stage 1 unexpectedly links: {sorted(objs & stage2_only)}"

    for label, flags in (
        ("esp-stage2", ("CHAINLOADING=1", "ESP_STAGE2=1")),
        ("sptm-virt", ("CHAINLOADING=1", "SPTM_VIRT=1")),
        ("plain-dev", ()),
    ):
        v = _make_vars(*flags)
        assert "STAGE1" not in v["CFG"], label
        missing = stage2_only - set(v["BUILD_ALL_OBJS"])
        assert not missing, f"{label} missing objects: {sorted(missing)}"


def test_atc_fuses_t8103_host(tmp_path):
    """Verify extracted T8103 ATC fuse reader and port 0/1 application."""
    inc = tmp_path / "inc"
    inc.mkdir()
    (inc / "utils.h").write_text(
        r"""
#ifndef MOCK_UTILS_H
#define MOCK_UTILS_H
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include "types.h"
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BIT(x) (1ULL << (x))
#define GENMASK(msb, lsb) (((~0ULL) - (1ULL << (lsb)) + 1) & (~0ULL >> (63 - (msb))))
#define FIELD_PREP(mask, val) ((((u64)(val)) << __builtin_ctzll(mask)) & (mask))
u32 read32(u64 addr);
void write32(u64 addr, u32 val);
#endif
"""
    )
    (inc / "types.h").write_text(
        r"""
#ifndef MOCK_TYPES_H
#define MOCK_TYPES_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef unsigned long u64;
#endif
"""
    )
    driver = tmp_path / "driver.c"
    driver.write_text(
        r"""
#include <assert.h>
#include <string.h>
#include "utils.h"
#include "atc_fuses.h"

struct mmio_slot {
    u64 addr;
    u32 val;
};
static struct mmio_slot slots[64];
static size_t slot_count;
static int reads, writes;

static struct mmio_slot *find_slot(u64 addr, bool create)
{
    for (size_t i = 0; i < slot_count; i++)
        if (slots[i].addr == addr)
            return &slots[i];
    if (!create)
        return NULL;
    assert(slot_count < 64);
    slots[slot_count].addr = addr;
    slots[slot_count].val = 0;
    return &slots[slot_count++];
}

u32 read32(u64 addr)
{
    reads++;
    struct mmio_slot *s = find_slot(addr, false);
    return s ? s->val : 0;
}

void write32(u64 addr, u32 val)
{
    writes++;
    find_slot(addr, true)->val = val;
}

int main(void)
{
    /* Out-of-range fuse must return 0 without touching MMIO. */
    struct atc_fuse_info bad = {0x23d2bc430, 60, 8, CIO3PLL_DCO_NCTRL, CIO3PLL_DCO_COARSEBIN_EFUSE0};
    assert(atc_fuse_read(&bad) == 0);
    assert(reads == 0 && writes == 0);

    /* Port 0: seed fuse words and pre-existing core register bits; verify preservation. */
    find_slot(0x23d2bc430, true)->val = (0x5u << 26) | (0x2u << 29) | (1u << 31);
    find_slot(0x23d2bc434, true)->val =
        0x1u | (0x3u << 2) | (0x15u << 4) | (0x2au << 9) | (0x1bu << 15) | (0x2u << 21) | (0x6u << 23);
    const u64 core0 = 0x100000;
    find_slot(core0 + CIO3PLL_DCO_NCTRL, true)->val = 0xff00ff00u;

    atc_apply_t8103_fuses(0, core0);
    assert(writes == 10);
    u32 dco = find_slot(core0 + CIO3PLL_DCO_NCTRL, false)->val;
    assert((dco & 0x0000007fu) == 0x2au);
    assert(((dco >> 17) & 0x7fu) == 0x1bu);
    /* Unrelated bits in CIO3PLL_DCO_NCTRL preserved. */
    assert((dco & 0xff000000u) == 0xff000000u);
    assert((find_slot(core0 + AUS_COMMON_SHIM_BLK_VREG, false)->val & AUS_VREG_TRIM) ==
           (0x15u << 2));
    /* Bit 31 of 0x23d2bc430 + bits 0..1 of 0x23d2bc434 -> 3-bit value 0b011 = 3. */
    assert((find_slot(core0 + AUSPLL_CLKOUT_DTC_VREG, false)->val & AUSPLL_DTC_VREG_ADJUST) ==
           (0x3u << 14));

    /* Port 1: 11 entries. */
    reads = writes = 0;
    const u64 core1 = 0x200000;
    find_slot(0x23d2bc438, true)->val = (1u << 31) | (0x1fu << 14);
    find_slot(0x23d2bc43c, true)->val = 0x1u | (0x4u << 1);
    atc_apply_t8103_fuses(1, core1);
    assert(writes == 11);

    /* Unknown port: no accesses. */
    reads = writes = 0;
    atc_apply_t8103_fuses(2, 0x300000);
    assert(reads == 0 && writes == 0);
    return 0;
}
"""
    )
    (inc / "atc_fuses.h").write_text((ROOT / "src/atc_fuses.h").read_text())
    src_file = tmp_path / "atc_fuses_t8103.c"
    src_file.write_text((ROOT / "src/atc_fuses_t8103.c").read_text())
    binary = tmp_path / "test_atc_fuses"
    subprocess.run(
        host_cc()
        + [
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-I{inc}",
            str(src_file),
            str(driver),
            "-o",
            str(binary),
        ],
        check=True,
    )
    subprocess.run([str(binary)], check=True)


def test_stage1_payload_compiles_without_kboot_and_chainloads(tmp_path):
    """STAGE1 payload.c compiles without kboot/libfdt/minilzlib and forwards chainload= + chosen."""
    build_dir = tmp_path / "build"
    build_dir.mkdir()
    (build_dir / "build_cfg.h").write_text("#define CHAINLOADING\n#define STAGE1\n")
    (build_dir / "build_tag.h").write_text('#define BUILD_TAG "test-stage1"\n')

    src_dir = tmp_path / "src"
    src_dir.mkdir()
    payload_src = (ROOT / "src/payload.c").read_text()
    if sys.platform == "darwin":
        payload_src = payload_src.replace(' __attribute__((section(".data")))', "")
    (src_dir / "payload.c").write_text(payload_src)

    inc = tmp_path / "inc"
    inc.mkdir()
    (inc / "types.h").write_text(
        "#pragma once\n"
        "#include <stdbool.h>\n#include <stddef.h>\n#include <stdint.h>\n"
        "typedef uint8_t u8; typedef uint32_t u32; typedef unsigned long u64;\n"
        "typedef void (*generic_func)(u64, u64, u64, u64, u64);\n"
        "struct vector_args { generic_func entry; u64 args[5]; bool restore_logo; };\n"
    )
    (inc / "utils.h").write_text(
        "#include <stdio.h>\n"
        "#include \"types.h\"\n"
        "#define UNUSED(x) (void)(x)\n"
        "#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))\n"
        "extern u8 _base[], _payload_start[];\n"
    )
    for h in (
        "adt.h",
        "boot_options.h",
        "firmware.h",
        "heapblock.h",
        "smp.h",
    ):
        (inc / h).write_text("\n")
    (inc / "payload.h").write_text(
        "#include <stdbool.h>\n#include \"types.h\"\n"
        "int payload_run(void);\nbool payload_logo(void **a, void **b);\n"
    )
    (inc / "chainload.h").write_text(
        "#include <stddef.h>\n"
        "extern struct vector_args next_stage;\n"
        "int chainload_load(const char *spec, char **vars, size_t *var_cnt, size_t var_cap);\n"
    )
    (inc / "display.h").write_text(
        "#include <stdbool.h>\n"
        "bool display_set_afk_live(const char *val);\n"
        "int display_configure(const char *config);\n"
        "int display_configure_second(const char *config);\n"
    )
    (inc / "nvme.h").write_text(
        "#include <stdbool.h>\n"
        "bool nvme_set_sart_var(const char *val);\n"
        "bool nvme_shutdown(void);\n"
    )
    (inc / "secboot.h").write_text(
        "#include <stdbool.h>\n"
        "int secboot_check_payloads(u8 *start, u8 **out);\n"
        "u8 *secboot_payload_next(u8 *p);\n"
        "void secboot_note_chosen(const char *line);\n"
    )
    (inc / "stage1_config.h").write_text(
        "const char *stage1_config_target(void);\n"
        "const char *stage1_config_esp_uuid(void);\n"
    )

    driver = tmp_path / "driver.c"
    driver.write_text(
        r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "types.h"
#include "payload.h"

u8 _base[64];
u8 _payload_start[512];
struct vector_args next_stage;

static char seen_spec[128];
static size_t seen_vars;
static char seen_chosen[8][128];

static const char *embedded;
static unsigned checks;
int secboot_check_payloads(u8 *start, u8 **out)
{
    checks++;
    *out = start;
    /* In the enforcing cases there is no valid payload signature. */
    return embedded ? -1 : 0;
}
u8 *secboot_payload_next(u8 *p) { return p; }
void secboot_note_chosen(const char *line) { (void)line; }
const char *stage1_config_target(void) { return embedded; }
const char *stage1_config_esp_uuid(void) { return ""; }
bool display_set_afk_live(const char *val) { (void)val; return true; }
int display_configure(const char *config) { (void)config; return 0; }
int display_configure_second(const char *config) { (void)config; return 0; }
bool nvme_set_sart_var(const char *val) { (void)val; return false; }
bool nvme_shutdown(void) { return true; }

int chainload_load(const char *spec, char **vars, size_t *var_cnt, size_t var_cap)
{
    (void)var_cap;
    snprintf(seen_spec, sizeof(seen_spec), "%s", spec);
    seen_vars = *var_cnt;
    for (size_t i = 0; i < *var_cnt && i < 8; i++)
        snprintf(seen_chosen[i], sizeof(seen_chosen[i]), "%s", vars[i]);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        embedded = "12345678-1234-1234-1234-123456789abc;aurora/stage2.bin";
        memcpy(_payload_start, argv[1], strlen(argv[1]));
        if (argc > 2) {
            /* Real appended bytes must still pass the signature check before any ESP load. */
            assert(payload_run() == -1 && checks == 1 && !seen_spec[0]);
        } else {
            assert(payload_run() == 0 && !checks && !strcmp(seen_spec, embedded));
            assert(seen_vars == 2);
        }
        return 0;
    }
    /* Include Stage 2-only vars (boot=, hib=, mitigations=) alongside chosen. and chainload=
     * to prove Stage 1 scans past them without failing or losing chainload=. */
    const char *blob =
        "chosen.test,foo=bar\n"
        "hib=1\n"
        "mitigations=gofetch\n"
        "chainload=12345678-1234-1234-1234-123456789abc;aurora/stage2.bin\n";
    memset(_payload_start, 0, sizeof(_payload_start));
    memcpy(_payload_start, blob, strlen(blob));
    assert(payload_run() == 0);
    assert(!strcmp(seen_spec, "12345678-1234-1234-1234-123456789abc;aurora/stage2.bin"));
    assert(seen_vars == 2);
    assert(!strcmp(seen_chosen[0], "chosen.aurora,aura-stage1-version=test-stage1"));
    assert(!strcmp(seen_chosen[1], "chosen.test,foo=bar"));
    return 0;
}
"""
    )
    binary = tmp_path / "test_stage1_payload"
    subprocess.run(
        host_cc()
        + [
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-I{inc}",
            str(src_dir / "payload.c"),
            str(driver),
            "-o",
            str(binary),
        ],
        check=True,
    )
    subprocess.run([str(binary)], check=True)
    # No appended payload after STACKBOT, including the two firmware end markers.
    for end in ("", "<?xml ", "12345\x16\x04IMG4"):
        subprocess.run([str(binary), end], check=True)
    for refused in ("chosen.test=unsigned\n", "aura_sig"):
        subprocess.run([str(binary), refused, "refuse"], check=True)
