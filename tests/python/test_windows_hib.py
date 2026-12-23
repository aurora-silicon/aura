# SPDX-License-Identifier: MIT
"""Windows hibernation (S4) on T8142: the winhib=1 opt-in (src/payload.c, src/hv/windows/hv.c,
src/nvme.c).

A winhib=1 boot must:

  H1  place guest RAM and the framebuffer at fixed offsets from the start of DRAM
      (src/hv/windows/hv_hib_layout.h), so the memory map and the framebuffer Windows saved in
      the image are the ones it finds at resume.  If aura's heap reaches the slot, the boot says
      so and is an ordinary one, without the marker below;
  H2  publish /chosen/aura,windows-hiber-write-v1 = 1, which lets Mu's NAND driver write the
      Windows volume so winresume can mark the image used (without it every boot resumes the
      same image);
  H3  shut the guest's NVMe controller down (CC.SHN) before SYSTEM_OFF or any reset, so the
      image just written is on the media.  T8142's ANS keeps its NVMe registers in reg[9]
      (split secure BAR), not reg[3].

Without winhib=1 nothing changes: no marker, the usual placement, and no T8142 controller
shutdown.  Source rules; nothing here touches hardware.
"""

from pathlib import Path
import re
import shutil
import subprocess

import pytest

REPO = Path(__file__).resolve().parents[2]
HV = REPO / "src/hv/windows/hv.c"


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def section(text, start, end):
    head = text.index(start)
    return text[head:text.index(end, head)]


def standalone():
    code = no_comments(HV.read_text())
    return section(code, "int hv_boot_windows_mu_standalone(void *mu_image, size_t mu_size)",
                   "\n}\n")


def test_winhib_is_an_esp_stage2_windows_var_that_accepts_only_one():
    payload = (REPO / "src/payload.c").read_text()
    names = section(payload, "config_names[] = {", "};")
    guarded = re.search(r"#if defined\(AURA_WINDOWS\) && defined\(ESP_STAGE2\)(.*?)#endif", names,
                        re.S)
    assert guarded and '"winhib="' in guarded.group(1)
    assert names.count('"winhib="') == 1
    code = no_comments(payload)
    m = re.search(r'IS_VAR\("winhib="\)\)\s*\{\s*(.*?)\n\s*\}', code, re.S)
    assert m
    assert "hv_windows_set_hib(val[0] == '1' && (val[1] == '\\0' || val[1] == '\\n'));" in m.group(1)


# iBoot leaves aura the RAM from here up; it moved between 17 boots of a J815, and so did the heap.
DRAM = 0x10000000000
J815_HEAP_BASES = 0x1001175c000, 0x100134c8000
MIB = 1 << 20

LAYOUT = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
typedef uint64_t u64;
#include "hv_hib_layout.h"
int main(int argc, char **argv)
{
    struct hv_hib_layout l = hv_hib_layout(strtoull(argv[1], 0, 0));
    printf("%lu %lu\n", l.fb_slot, l.guest_base);
    return argc != 2;
}
"""


def test_h1_layout_depends_on_the_start_of_dram_only(tmp_path):
    cc = shutil.which("cc") or shutil.which("clang")
    if not cc:
        pytest.skip("no C compiler")
    (tmp_path / "l.c").write_text(LAYOUT)
    subprocess.run([cc, "-Wall", "-Werror", f"-I{REPO}/src/hv/windows", "-o", tmp_path / "l",
                    tmp_path / "l.c"], check=True)
    out = subprocess.run([tmp_path / "l", str(DRAM)], check=True, capture_output=True, text=True)
    fb, guest = map(int, out.stdout.split())
    assert guest == DRAM + 512 * MIB
    assert fb + 32 * MIB == guest
    # The J815 panel (2880x1864, 32 bits) fits the slot, and every heap ended below it.
    assert 2880 * 1864 * 4 <= 32 * MIB
    assert max(J815_HEAP_BASES) + (91 + 64) * MIB <= fb


def test_h1_fixed_addresses_or_an_ordinary_boot():
    fn = standalone()
    block = section(fn, "if (chip_id != T8152 && hv_windows_hib_requested) {",
                    "size_t guest_adt_size")
    assert "hv_hib_layout(ram_base)" in block
    fits, falls_back = block.split("} else {")
    assert "heap_end <= l.fb_slot" in fits
    assert "l.fb_slot >= cur_boot_args.phys_base" in fits
    assert "guest_phys_base = l.guest_base;" in fits
    assert "hv_windows_hib_fb = l.fb_slot;" in fits
    assert "no hibernation on this boot" in falls_back
    assert "guest_phys_base =" not in falls_back
    # After the heap-based placement, before anything is laid out in the window.
    assert fn.index("heapblock_high_water() + (64UL << 20)") < fn.index(block)
    assert fn.index(block) < fn.index("u64 cursor = guest_phys_base")
    # Placement and unconditional 512 KiB nvstore_pa reservation; the marker needs the placement.
    assert fn.count("hv_windows_hib_requested") == 2
    shadow = no_comments((REPO / "src/hv/windows/hv_fb_shadow.c").read_text())
    assert re.search(r"hv_fb_shadow = \(u32 \*\)hv_windows_hib_fb_slot\(size\);\s*"
                     r"if \(!hv_fb_shadow\)\s*hv_fb_shadow = memalign\(SZ_16K, size\);", shadow)


def test_h2_marker_is_universal_and_opt_in():
    hv = HV.read_text()
    assert '#define HV_WINDOWS_HIBER_WRITE_PROPERTY "aura,windows-hiber-write-v1"' in hv
    fn = standalone()
    t8142 = section(fn, "if (chip_id == T8142 || chip_id == T6050) {",
                    "} else if (chip_id == T8152) {")
    assert "HV_WINDOWS_HIBER_WRITE_PROPERTY" not in t8142
    gate = fn.index("if (hv_windows_hib_fb) {")
    assert fn.index("} else if (chip_id == T8152) {") < gate < fn.index("HV_WINDOWS_HIBER_WRITE_PROPERTY")
    assert no_comments(hv).count("HV_WINDOWS_HIBER_WRITE_PROPERTY") == 3  # define, insert, log


def test_h3_guest_nvme_shutdown_on_non_t8152_winhib():
    code = no_comments(HV.read_text())
    gate = section(code, "bool hv_guest_nvme_reset_close(void)", "\n}\n")
    assert ("bool owns = hv_soc_caps_get()->guest_owns_ans || "
            "(chip_id != T8152 && hv_windows_hib_requested);") in gate
    assert "if (!owns || !hv_windows_entered)" in gate
    off = section(code, "static void hv_windows_standalone_power_off(void)", "\n}\n")
    assert off.index("hv_guest_nvme_reset_close()") < off.index("SMC_MBSE_OFF1")


def test_h3_split_secure_bar_uses_reg9():
    nvme = no_comments((REPO / "src/nvme.c").read_text())
    fn = section(nvme, "bool nvme_guest_controller_shutdown(void)", "\n}\n")
    assert 'adt_getprop(adt, node, "nvme-secure-bar", &secure_len)' in fn
    assert 'adt_is_compatible(adt, node, "iop,ascwrap-v6")' in fn
    assert '"reg", split ? 9 : 3, &base, &size' in fn
    # T8152's single-window secure layout is still refused.
    assert 'adt_get_property(adt, node, "nvme-secure-reg-layout")' in fn
    # Same rule as nvme_init() and the cold handoff.
    assert nvme.count('split ? 9 : 3') == 2
