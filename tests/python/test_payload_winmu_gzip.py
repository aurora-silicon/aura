# SPDX-License-Identifier: MIT
"""winmu= may name a gzip file; the code is winmu_unpack() of src/payload.c with aura's own tinf."""
import gzip
import re
import struct
import subprocess
from pathlib import Path

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]
PAYLOAD = (ROOT / "src/payload.c").read_text()

PROGRAM = r"""
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tinf/tinf.h"
typedef uint8_t u8; typedef uint32_t u32;
static const u8 gz_magic[] = {0x1f, 0x8b};
static bool heapblock_malloc_fits(size_t size) { return !getenv("HEAP") || size <= (size_t)atol(getenv("HEAP")); }
@CODE@
int main(int argc, char **argv)
{
    FILE *f = fopen(argv[1], "rb");
    fseek(f, 0, SEEK_END);
    size_t size = ftell(f), stored = size;
    rewind(f);
    void *file = malloc(size ? size : 1), *unpacked = &size; /* exact size: ASan sees a read past it */
    if (argc != 3 || fread(file, 1, size, f) != size)
        return 2;
    fclose(f);
    tinf_init();
    void *run = winmu_unpack(file, &size, &unpacked);
    printf("RESULT %s\n", !run ? "refused" : run == file ? "as stored" : "unpacked");
    if ((run == file || !run) && (unpacked || size != stored))
        return 3;
    if (unpacked && unpacked != run)
        return 4;
    if (run) {
        f = fopen(argv[2], "wb");
        fwrite(run, 1, size, f);
        fclose(f);
    }
    free(unpacked);
    free(file);
    return 0;
}
"""


@pytest.fixture(scope="module")
def unpack(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("winmu")
    code = re.search(r"^#define WINMU_IMAGE_CAP.*?^\}\n", PAYLOAD, re.M | re.S).group(0)
    (tmp / "t.c").write_text(PROGRAM.replace("@CODE@", code))
    tinf = [str(ROOT / "src/tinf" / name) for name in ("tinflate.c", "tinfgzip.c", "crc32.c")]
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-I", str(ROOT / "src"), str(tmp / "t.c"), *tinf,
                    "-o", str(tmp / "t")], check=True)

    def go(data):
        (tmp / "in").write_bytes(data)
        (tmp / "out").unlink(missing_ok=True)
        run = subprocess.run([str(tmp / "t"), str(tmp / "in"), str(tmp / "out")],
                             check=True, capture_output=True, text=True)
        word = run.stdout.strip().splitlines()[-1].removeprefix("RESULT ")
        return word, (tmp / "out").read_bytes() if (tmp / "out").exists() else None
    return go


IMAGE = b"\x00\x00\x00\x14" + bytes(range(256)) * 700 + b"\xff" * (3 << 20)


def test_plain_image_is_used_as_it_is(unpack):
    assert unpack(IMAGE) == ("as stored", IMAGE)
    assert unpack(b"\x1f") == ("as stored", b"\x1f")


@pytest.mark.parametrize("level", [1, 9])
def test_gzip_is_unpacked(unpack, level):
    packed = gzip.compress(IMAGE, level)
    assert len(packed) < len(IMAGE) // 4
    assert unpack(packed) == ("unpacked", IMAGE)


def test_a_file_too_short_for_gzip_never_runs(unpack):
    for size in (2, 3, 17, 18, 19):
        assert unpack(gzip.compress(b"")[:size]) == ("refused", None)


# A stored block of 510 bytes that begins where the trailer is: with no data before the trailer the
# decoder must not start, since it takes a length of 0 as "no limit".
@pytest.mark.parametrize("flag,options", [
    (0, b""), (4, struct.pack("<H", 0)), (4, struct.pack("<H", 6) + b"extra."), (8, b"mu.fd\0"),
    (16, b"a comment\0"), (4 | 8 | 16, struct.pack("<H", 2) + b"ex" + b"mu.fd\0" + b"c\0")])
@pytest.mark.parametrize("data", [b"", b"\x01"])
def test_no_data_before_the_trailer_is_refused(unpack, flag, options, data):
    header = b"\x1f\x8b\x08" + bytes([flag]) + bytes(6) + options
    trailer = bytes.fromhex("01000100fffe010000")[-8:] if data else bytes.fromhex("010001fffe010000")
    assert unpack(header + data + trailer) == ("refused", None)


def test_header_options_are_skipped(unpack):
    packed = gzip.compress(IMAGE)
    options = struct.pack("<H", 6) + b"extra." + b"mu.fd\0" + b"a comment\0"
    assert unpack(packed[:3] + bytes([4 | 8 | 16]) + packed[4:10] + options + packed[10:]) == ("unpacked", IMAGE)


def test_no_room_in_the_heap_is_refused(unpack, monkeypatch):
    monkeypatch.setenv("HEAP", str(len(IMAGE) - 1))
    assert unpack(gzip.compress(IMAGE)) == ("refused", None)
    monkeypatch.setenv("HEAP", str(len(IMAGE)))
    assert unpack(gzip.compress(IMAGE)) == ("unpacked", IMAGE)


def test_damaged_files_are_refused(unpack):
    packed = gzip.compress(IMAGE)
    middle = len(packed) // 2
    for bad in (packed[:-1], packed[:middle], packed + b"\0",
                packed[:middle] + bytes([packed[middle] ^ 0xff]) + packed[middle + 1:],
                packed[:-8] + b"\0\0\0\0" + packed[-4:]):
        assert unpack(bad) == ("refused", None)


@pytest.mark.parametrize("size", [0, 1, len(IMAGE) - 1, len(IMAGE) + 1, (64 << 20) + 1, 0xffffffff])
def test_wrong_size_in_the_trailer_is_refused(unpack, size):
    assert unpack(gzip.compress(IMAGE)[:-4] + struct.pack("<I", size)) == ("refused", None)


def test_unpacked_after_the_signature_and_freed_on_every_way_out():
    body = PAYLOAD[PAYLOAD.index('printf("Payload: winmu=%s'):PAYLOAD.index("#ifdef SPTM_VIRT_ESP\n    if (macos_spec)")]
    assert body.index("secboot_check_windows_image(") < body.index("winmu_unpack(")
    assert body.index("winmu_unpack(") < body.index("hv_windows_secboot_set_mu_verdict(")
    tail = body[body.index("hv_boot_windows_mu_standalone(mu_img, mu_size)"):]
    assert tail.index("free(mu_unpacked)") < tail.index("return -1")
    assert tail.index("rust_free_image(mu_file, mu_alloc_size)") < tail.index("return -1")
