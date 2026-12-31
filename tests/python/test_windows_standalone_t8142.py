# SPDX-License-Identifier: MIT
"""A Windows boot without a host on T8142 sets up what the launcher's profile sets up.

Failure modes:
1. Another chip's boot changes: every standalone_* field this set-up reads is set in the T8142
   row only, or was set there before.
2. An /arm-io hole gets mapped (an access ends as an SError with no address), or a range that
   reaches into RAM or covers the page at zero does.
3. RAM below aura shares a mapping with MMIO, so hv_map() builds it from blocks.
4. No usable range, or a failed map: the boot must be refused, not go on with half a map.
5. The hibernation layout puts the framebuffer or the guest over the MTP staging pages, or moves
   on a chip without them; aura's heap grows into them.
6. ANS is powered off before Mu, which can only wake a running one on this chip.
7. A start that fails after hv_init() goes back to aura with the MTP still writing to memory, or
   with a half-built stage 2 that a later guest entry would use.
"""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc
from test_windows_t8142_caps import caps_rows, field

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"
MIB = 1 << 20
DRAM = 0x10000000000
STAGE = 0x10020000000


def function(text, signature):
    start = text.index(signature)
    return text[start:text.index("\n}\n", start) + 3]


def boot():
    return function((WIN / "hv.c").read_text(), "int hv_boot_windows_mu_standalone(")


def test_only_t8142_gets_the_new_set_up():
    rows = caps_rows((WIN / "hv_platform.c").read_text())
    for name in ("standalone_ans_running", "standalone_launcher_map", "standalone_no_tso", "standalone_guest_compat",
                 "standalone_mtp", "standalone_n1", "standalone_unified_display"):
        assert [field(r, "chip_id") for r in rows if field(r, name) == "true"] == ["T8142"], name
        assert name == "standalone_ans_running" or f"caps->{name}" in boot()


def test_ans_is_handed_on_running():
    text = (REPO / "src/payload.c").read_text()
    ask = text.index("if (hv_soc_caps_get()->standalone_ans_running) {")
    block = text[ask:text.index("}", ask)]
    assert "nvme_quiesce_for_next = true;" in block and "nvme_request_normal_shutdown();" in block
    # after the last read from the ESP, and before the shutdown it is for
    assert text.rindex("rust_load_image(", 0, ask) < ask < text.index("nvme_shutdown()", ask) < \
        text.index("nvme_quiesce_for_next = false;", ask) < text.index("hv_boot_windows_mu_standalone(", ask)
    # nvme_shutdown() leaves the CPU running then, instead of powering ANS off
    nvme = function((REPO / "src/nvme.c").read_text(), "bool nvme_shutdown(void)")
    off = nvme.index("nvme_ans_power_off()")
    assert "!nvme_quiesce_for_next" in nvme[nvme.rindex("if (nvme_type == NVME_T8132", 0, off):off]


def test_guest_ram_starts_above_the_staging_pages():
    fn = boot()
    # with the heap's reserve, not the heap as it is at that moment
    assert fn.index("u64 guest_phys_base = heapblock_high_water() + HV_STANDALONE_HEAP_RESERVE;") < \
        fn.index("if (guest_phys_base > mtp_stage)")
    guard = fn.index("if (guest_phys_base > mtp_stage)")
    assert fn.index("hv_windows_mtp_reservation(") < fn.index("hv_windows_configure(flags)") < guard
    assert guard < fn.index("guest_phys_base = mtp_stage + mtp_stage_size;")
    assert fn.index("guest_phys_base = mtp_stage + mtp_stage_size;") < fn.index("u64 cursor =")
    assert fn.index("hv_windows_n1_acquire(") < fn.index("hv_audio_j813_prepare()")


def test_the_heap_reserve_is_free_before_the_mtp_starts():
    fn = boot()
    ask = fn.index("if (heapblock_high_water() + HV_STANDALONE_HEAP_RESERVE > mtp_stage)")
    assert fn.index("hv_windows_mtp_reservation(") < ask < fn.index("flags |= HV_WINDOWS_MTP;") < \
        fn.index("if (hv_init() < 0)")
    assert "return -1;" in fn[ask:fn.index("}", ask)]


def test_a_failure_after_hv_init_stops_the_mtp_and_refuses_the_guest():
    fn = re.sub(r"/\*.*?\*/", "", boot(), flags=re.S)
    init = fn.index("if (hv_init() < 0)")
    started = fn.index("}", init)
    label = fn.index("\nfail:\n")
    # every way out behind it goes through the label, except the one after the guest ran, which reboots
    assert not re.search(r"return -1;|standalone_mu_active = false;", fn[started:label])
    assert re.findall(r"\breturn\b[^;]*;", fn[started:label]) == ["return ret;"]
    assert fn.index("hv_start(mu_base, regs)") < fn.rindex("flush_and_reboot();", 0, label) < \
        fn.index("return ret;")
    assert "goto fail;" not in fn[:started]
    steps = ("hv_windows_mtp_stop();", "hv_windows_quarantine();", "standalone_mu_active = false;",
             "return -1;")
    at = [fn.index(s, label) for s in steps]
    assert at == sorted(at)
    messages = [m.start() for m in re.finditer(r'printf\("HV: failed to (un)?map ', fn)]
    messages += [fn.index(m) for m in ("is past the MTP staging pages", "too small",
                                       "aura,windows-mtp-disabled\\n",
                                       "secboot handoff preparation failed")]
    assert len(messages) > 8
    for m in messages:
        assert "goto fail;" in fn[m:].split("}", 1)[0], fn[m:m + 80]
    assert "goto fail;" in fn[fn.index("if (!hv_standalone_map_low())"):].split("}", 1)[0]


MAP_HOST = r"""
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define SZ_16K 0x4000UL
#define ALIGN_UP(x, a) (((x) + ((a)-1)) & ~((a)-1))
#define ALIGN_DOWN(x, a) ((x) & ~((a)-1))
static struct { u64 phys_base; } cur_boot_args = {0x10001000000};
static u64 ram_base = 0x10000000000;
static void *adt;
static u32 ranges[64], ranges_len;
static int calls, fail_at;
static int adt_path_offset(void *a, const char *p) { return ranges_len ? 0 : -1; }
static const void *adt_getprop(void *a, int n, const char *p, u32 *len)
{ *len = ranges_len; return ranges; }
static int hv_map_hw(u64 from, u64 to, u64 size)
{
    if (++calls == fail_at) return -1;
    fprintf(stderr, "%llx %llx %llx\n", (unsigned long long)from, (unsigned long long)to,
            (unsigned long long)size);
    return 0;
}
%FN%
int main(int argc, char **argv)
{
    fail_at = atoi(argv[1]);
    for (int i = 2; i + 1 < argc; i += 2) {
        u64 v[2] = {strtoull(argv[i], 0, 0), strtoull(argv[i + 1], 0, 0)};
        u32 *r = &ranges[ranges_len / 4];
        r[2] = v[0]; r[3] = v[0] >> 32; r[4] = v[1]; r[5] = v[1] >> 32;
        ranges_len += 24;
    }
    return hv_standalone_map_low() ? 0 : 1;
}
"""


def build(tmp_path, source, *flags):
    exe = tmp_path / "t"
    (tmp_path / "t.c").write_text(source)
    subprocess.run([*host_cc(), "-w", *flags, "-o", str(exe), str(tmp_path / "t.c")], check=True)
    return exe


def test_low_map_covers_the_ranges_and_nothing_between(tmp_path):
    fn = function((WIN / "hv.c").read_text(), "static bool hv_standalone_map_low(void)")
    exe = build(tmp_path, MAP_HOST.replace("%FN%", fn))

    def run(fail_at, *ranges):
        args = [hex(v) for r in ranges for v in r]
        r = subprocess.run([exe, str(fail_at), *args], capture_output=True, text=True)
        return r.returncode, [tuple(int(v, 16) for v in line.split())
                              for line in r.stderr.splitlines()]

    ram = (DRAM, DRAM, 0x1000000)
    first, second = (0x210000000, 0x3f0000000), (0x800000000, 0x2e0000000)
    assert run(0, first, second) == (0, [(first[0], first[0], first[1]),
                                         (second[0], second[0], second[1]), ram])
    # Not a whole page: rounded outwards.  Empty, at zero or into RAM: left out.
    assert run(0, (0x210000100, 0x100), (0x300000000, 0), (0, 0x8000), (DRAM - 0x4000, 0x8000)) \
        == (0, [(0x210000000, 0x210000000, 0x4000), ram])
    # A length that wraps, alone or once rounded: left out.
    for bad in ((0x210000000, 2**64 - 0x210000000), (0x210000000, 2**64 - 1),
                (2**64 - 0x4000, 0x4000), (2**64 - 1, 2**64 - 1), (0x210000000, DRAM),
                (0x210000000, DRAM + 0x4000)):
        assert run(0, first, bad) == (0, [(first[0], first[0], first[1]), ram]), bad
    assert run(0, (DRAM - 0x4000, 0x4000)) == (0, [(DRAM - 0x4000, DRAM - 0x4000, 0x4000), ram])
    assert run(0)[0] == 1
    assert run(0, (0, 0x8000)) == (1, [])
    assert run(1, first)[0] == 1
    assert run(2, first)[0] == 1


LAYOUT_HOST = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
typedef uint64_t u64;
#define ALIGN_UP(x, a) (((x) + ((a)-1)) & ~((a)-1))
#include "hv_hib_layout.h"
int main(int c, char **v)
{
    struct hv_hib_layout l =
        hv_hib_layout(strtoull(v[1], 0, 0), strtoull(v[2], 0, 0), strtoull(v[3], 0, 0));
    printf("%llu %llu %llu\n", (unsigned long long)l.heap_limit, (unsigned long long)l.fb_slot,
           (unsigned long long)l.guest_base);
}
"""


def test_hibernation_layout_leaves_the_staging_pages_alone(tmp_path):
    exe = build(tmp_path, LAYOUT_HOST, f"-I{WIN}")

    def layout(stage, size):
        out = subprocess.run([exe, str(DRAM), str(stage), str(size)], capture_output=True,
                             text=True, check=True).stdout
        return tuple(int(v) for v in out.split())

    plain = (DRAM + 480 * MIB, DRAM + 480 * MIB, DRAM + 512 * MIB)
    assert layout(0, 0) == plain
    # Below the slot: nothing moves, but the heap ends earlier.
    assert layout(DRAM + 256 * MIB, 2 * MIB) == (DRAM + 256 * MIB, *plain[1:])
    assert layout(DRAM + 478 * MIB, 2 * MIB) == (DRAM + 478 * MIB, *plain[1:])
    heap, fb, guest = layout(STAGE, 2 * MIB)
    assert heap == STAGE
    assert STAGE + 2 * MIB <= fb and fb + 32 * MIB == guest
    assert guest % (32 * MIB) == 0
    size = re.search(r"#define MTP_RESERVE_SIZE\s+(\w+)ULL", (WIN / "mtp_handoff.c").read_text())
    assert int(size.group(1), 16) == 2 * MIB
