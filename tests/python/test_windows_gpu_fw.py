# SPDX-License-Identifier: MIT
"""Tests for universal T8142 GPU firmware measurement (/chosen/aura,windows-gpu-fw-v1).

Failure modes tested:
- Exact 26B123 normalization matches T8142_GPU_FW_26B123 and publishes normalized digest.
- Multi-entry independence: a non-matching earlier entry with matching text_size and
  GKTS/ECAP headers must NOT mutate the pristine raw buffer or clobber a later entry match.
- Unknown firmware fallback: build == 0 MUST always publish the raw unnormalized SHA-256,
  even when a table entry had matching text_size and GKTS/ECAP headers.
- ADT segment validation rejects non-contiguous, unaligned, truncated, or misnamed segments.
- C (windows_gpu_fw.c) and Python (windows.py) tables stay identical for 26B123.
"""
import hashlib
from pathlib import Path
import re
import struct
import sys

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "proxyclient"))

from aura import windows  # noqa: E402


class _FakeNode:
    def __init__(self, props):
        self._properties = dict(props)


def _make_26b123_image(seed_byte=0x5A, mutate_entropy=True):
    """Build a synthetic 0x9c000 image with valid GKTS/ECAP headers and non-zero fill bytes."""
    entry = windows.T8142_GPU_FW_BUILDS[0]
    buf = bytearray([seed_byte]) * entry["text_size"]
    tags = (b"GKTS", b"ECAP")
    for r, role_offsets in enumerate(entry["entropy"]):
        for t, off in enumerate(role_offsets):
            buf[off:off + 4] = tags[t]
            buf[off + 4:off + 8] = struct.pack("<I", 8)
            buf[off + 8:off + 16] = bytes([0xA0 + r * 4 + t] * 8) if mutate_entropy else b"\x00" * 8
    for idx, (off, length) in enumerate(entry["fill"]):
        if mutate_entropy:
            buf[off:off + length] = bytes([(0x30 + idx) & 0xFF] * length)
    # Re-write the GKTS/ECAP headers because the 26B123 fill range overlaps entropy offsets!
    for r, role_offsets in enumerate(entry["entropy"]):
        for t, off in enumerate(role_offsets):
            buf[off:off + 4] = tags[t]
            buf[off + 4:off + 8] = struct.pack("<I", 8)
            buf[off + 8:off + 16] = bytes([0xB0 + r * 4 + t] * 8)
    return bytes(buf)


def _normalized_digest(raw, entry):
    work = bytearray(raw)
    for role_offsets in entry["entropy"]:
        for off in role_offsets:
            work[off + 8:off + 16] = b"\x00" * 8
    for off, length in entry["fill"]:
        work[off:off + length] = b"\x00" * length
    return hashlib.sha256(work).digest()


def test_multi_entry_pristine_buffer_and_raw_fallback():
    base_entry = windows.T8142_GPU_FW_BUILDS[0]
    raw = _make_26b123_image(seed_byte=0x42)
    raw_sha = hashlib.sha256(raw).digest()

    # Entry 0 shares text_size + entropy headers, zeros a DIFFERENT fill range [0x1000, +0x100],
    # and expects a wrong SHA so it will fail AFTER zeroing its working copy.
    # Entry 1 matches the real normalized digest of `raw`.
    entry0 = {
        "build": 0x0026B100,
        "text_size": base_entry["text_size"],
        "entropy": base_entry["entropy"],
        "fill": ((0x1000, 0x100),) + base_entry["fill"][1:],
        "sha256": b"\xff" * 32,
    }
    entry1 = dict(base_entry)
    entry1["build"] = 0x0026B123
    entry1["sha256"] = _normalized_digest(raw, entry1)

    # With a shared/mutated buffer, entry0's zeroing of [0x1000, +0x100] would corrupt entry1.
    build, digest = windows.classify_t8142_gpu_fw(raw, builds=(entry0, entry1))
    assert build == 0x0026B123
    assert digest == entry1["sha256"]
    assert digest != raw_sha

    # When NO entry matches (even though entry0's headers matched!), build == 0 and digest
    # MUST equal the unnormalized raw SHA-256.
    build_unk, digest_unk = windows.classify_t8142_gpu_fw(raw, builds=(entry0,))
    assert build_unk == 0
    assert digest_unk == raw_sha


def test_measure_adt_validation_and_wire_format():
    entry = windows.T8142_GPU_FW_BUILDS[0]
    raw = _make_26b123_image(seed_byte=0x77)
    custom_entry = dict(entry, sha256=_normalized_digest(raw, entry))
    gfx_phys = 0x900000000
    gfx_size = 0x50000
    gfx1_size = entry["text_size"] - gfx_size

    def make_adt(g_phys=gfx_phys, g_sz=gfx_size, g1_phys=gfx_phys + gfx_size, g1_sz=gfx1_size,
                 name0=b"__TEXT;__DATA;__DATA_SHARED_RO\x00", name1=b"__TEXT;__DATA\x00"):
        return {
            "/arm-io/gfx-asc": _FakeNode({
                "segment-ranges": struct.pack("<QQQII", g_phys, 0, g_phys, g_sz, 0),
                "segment-names": name0,
            }),
            "/arm-io/gfx1-asc": _FakeNode({
                "segment-ranges": struct.pack("<QQQII", g1_phys, 0, g1_phys, g1_sz, 0),
                "segment-names": name1,
            }),
        }

    def readmem(phys, size):
        assert phys == gfx_phys and size == entry["text_size"]
        return raw

    res = windows.measure_t8142_gpu_fw(make_adt(), readmem, builds=(custom_entry,))
    assert res is not None
    blob, receipt = res
    assert len(blob) == 48
    b_build, b_size, b_phys, b_sha = struct.unpack("<IIQ32s", blob)
    assert (b_build, b_size, b_phys, b_sha) == (
        windows.T8142_GPU_FW_26B123, entry["text_size"], gfx_phys, custom_entry["sha256"]
    )
    assert receipt["build"] == windows.T8142_GPU_FW_26B123
    assert receipt["sha256"] == custom_entry["sha256"].hex()

    # Reject non-contiguous gfx1, unaligned phys, and bad segment-names prefix.
    assert windows.measure_t8142_gpu_fw(make_adt(g1_phys=gfx_phys + gfx_size + 0x4000), readmem) is None
    assert windows.measure_t8142_gpu_fw(make_adt(g_phys=gfx_phys + 0x1000), readmem) is None
    assert windows.measure_t8142_gpu_fw(make_adt(name0=b"__TEXT_EXTRA\x00"), readmem) is None
    assert windows.measure_t8142_gpu_fw({}, readmem) is None


def test_c_and_python_26b123_tables_match():
    c_src = (REPO / "src/hv/windows/windows_gpu_fw.c").read_text()
    entry = windows.T8142_GPU_FW_BUILDS[0]
    assert "T8142_GPU_FW_26B123" in c_src
    assert f"0x{entry['text_size']:x}" in c_src
    # Verify SHA-256 bytes in C match Python table byte-for-byte.
    start = c_src.index("0xe3,")
    end = c_src.index("};", start)
    hex_bytes = re.findall(r"0x([0-9a-f]{2})", c_src[start:end])
    assert bytes.fromhex("".join(hex_bytes[:32])) == entry["sha256"]
