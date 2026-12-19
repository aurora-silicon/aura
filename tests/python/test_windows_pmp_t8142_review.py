# SPDX-License-Identifier: MIT
"""The T8142 PMP start at EL2 (src/hv/windows/hv_pmp_t8142.c): source rules, nothing here touches
hardware."""

from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]


def code(path):
    text = re.sub(r"/\*.*?\*/", "", (REPO / path).read_text(), flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def body(text, start):
    head = text.index(start)
    return text[head:text.index("\n}\n", head)]


def in_order(text, items):
    at = 0
    for item in items:
        at = text.index(item, at) + len(item)


PMP = code("src/hv/windows/hv_pmp_t8142.c")


def test_pmp_pool_is_checked_uncached_before_use():
    fn = body(PMP, "static bool pmp_pool_uncached(void)")
    in_order(fn, ["dc_civac_range(", "mmu_add_mapping(pool, pool", "REGION_RWX_EL0",
                  "REGION_RW_EL0", "REGION_RX_EL1", "mmu_flush_own_tlb()", "mmu_probe_attr(",
                  "return false", "dc_civac_range(", "memset("])


def test_pmp_runs_only_after_its_endpoint_answered():
    fn = body(PMP, "int hv_pmp_t8142_prepare(void)")
    in_order(fn, ["pmp_ep_bitmap & BIT(PMP_ENDPOINT)", "!pmp_send(", "break;",
                  "ep20_started = true", "!ep20_rx && !pmp_started_seen", "return -1",
                  "pmp_ready = true"])


def test_pmp_pool_fits_the_bits_the_stream_walks():
    """A vm-base above a two-table stream's 36 bits is a tag, not an error (J815: 1 TiB)."""
    fn = body(PMP, "int hv_pmp_t8142_prepare(void)")
    in_order(fn, ["dart_iova_mask(pmp_dart)", "(pmp_dva_base & walked) > walked + 1 - PMP_POOL_SZ",
                  "dart_map(pmp_dart"])
    pool = 8 << 20

    def fits(base, bits):
        walked = (1 << bits) - 1
        return not (base & walked) > walked + 1 - pool

    assert fits(1 << 40, 36) and fits(1 << 40, 42)
    assert fits((1 << 36) - pool, 36) and not fits((1 << 36) - pool + 0x4000, 36)
    assert not fits((1 << 42) - 0x4000, 42)
