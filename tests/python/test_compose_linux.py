# SPDX-License-Identifier: GPL-2.0-only
"""aura's payload reader takes a Stage 2 composed with a kernel and an initramfs apart again."""

import os
from pathlib import Path
import struct
import subprocess
import sys

import pytest

from host_compiler import host_cc
from test_compose_stage2 import inputs  # noqa: F401 (fixture)
from test_payload_bounds import HARNESS_C, ROOT, STUB_HEADERS
from tools import compose_stage2 as tool

BOOTARGS = "root=UUID=1234 ro"
MAIN_C = r"""
#include PAYLOAD_C_PATH

static u8 *slurp(const char *path, size_t *len, size_t spare)
{
    FILE *f = fopen(path, "rb");
    assert(f && !fseek(f, 0, SEEK_END));
    *len = ftell(f);
    rewind(f);
    u8 *data = calloc(1, *len + spare);
    assert(data && fread(data, 1, *len, f) == *len && !fclose(f));
    return data;
}

/* image, size of the aura in it, kernel, initramfs, bootargs */
int main(int argc, char **argv)
{
    /* As Stage 1 hands it on: its own lines after the image, then the terminator. */
    static const char stage1[] = "chosen.aurora,efi-system-partition=esp\n\0\0\0";
    size_t image_len, kernel_len, initrd_len;
    assert(argc == 6);
    u8 *image = slurp(argv[1], &image_len, sizeof(stage1));
    u8 *want_kernel = slurp(argv[3], &kernel_len, 0), *want_initrd = slurp(argv[4], &initrd_len, 0);
    memcpy(image + image_len, stage1, sizeof(stage1));

    for (u8 *p = image + atol(argv[2]); p;)
        p = load_one_payload(p, 0);

    assert(kernel && !((uintptr_t)kernel & (KERNEL_ALIGN - 1)));
    assert(kernel_payload_size == kernel_len && !memcmp(kernel, want_kernel, kernel_len));
    assert(initrd_calls == 1 && initrd_last_size == initrd_len);
    assert(!memcmp(initrd_last_start, want_initrd, initrd_len));
    assert(!config_lost && chosen_cnt == 2 && !boot_spec && !chainload_spec);
    assert(!strncmp(chosen[0], "chosen.bootargs=", 16) && !strcmp(chosen[0] + 16, argv[5]));
    assert(!strcmp(chosen[1], "chosen.aurora,efi-system-partition=esp"));
    puts("all parts found");
    return 0;
}
"""


@pytest.fixture(scope="module")
def reader(tmp_path_factory):
    path = tmp_path_factory.mktemp("reader")
    for name, text in STUB_HEADERS.items():
        header = path / name
        header.parent.mkdir(parents=True, exist_ok=True)
        header.write_text(text)
    # Everything but the stub of the inflater: that one is the real code here.
    stubs = HARNESS_C.split("int tinf_gzip_uncompress(")[0].replace("4 << 20", "HEAP_SIZE")
    xz = "bool XzDecode(uint8_t *a, uint32_t *b, uint8_t *c, uint32_t *d) { return false; }\n"
    # payload.c includes its headers relative to src/
    payload = path / "src/payload.c"
    payload.parent.mkdir(exist_ok=True)
    payload_src = (ROOT / "src/payload.c").read_text()
    if sys.platform == "darwin":
        payload_src = payload_src.replace(' __attribute__((section(".data")))', "")
    payload.write_text(payload_src)
    source = path / "reader.c"
    source.write_text(stubs + xz + MAIN_C)
    binary = path / "reader"
    subprocess.run([*host_cc(), "-w", "-O1", f"-DHEAP_SIZE={64 << 20}",
                    f'-DPAYLOAD_C_PATH="{payload}"', f"-I{path}", str(source),
                    *(str(ROOT / "src/tinf" / n) for n in ("tinflate.c", "tinfgzip.c", "crc32.c")),
                    "-o", str(binary)], check=True)
    return binary


def read_back(reader, image, aura_size, kernel, initramfs, bootargs):
    return subprocess.run([str(reader), str(image), str(aura_size), str(kernel), str(initramfs),
                           bootargs], check=True, capture_output=True, text=True).stdout


@pytest.mark.parametrize("magic", [b"\x1f\x8b", b"\x28\xb5\x2f\xfd", b"070701"])
def test_reader_finds_every_part(inputs, reader, tmp_path, magic):  # noqa: F811
    aura, dtb, _ = inputs
    kernel, initramfs, image = (tmp_path / n for n in ("Image", "initramfs.img", "stage2.bin"))
    body = os.urandom(70000)
    kernel.write_bytes(bytes(16) + struct.pack("<Q", 200000) + bytes(32) + b"ARM\x64" + body)
    # A size that leaves the lines after it unaligned
    initramfs.write_bytes(magic + os.urandom(33333))
    data, manifest = tool.compose(aura, [dtb], kernel, "a" * 40,
                                  f"chosen.bootargs={BOOTARGS}\n".encode(), "kernel", initramfs)
    image.write_bytes(data)
    assert [part["kind"] for part in manifest["parts"]] == ["aura", "dtb", "kernel-gzip",
                                                            "initramfs"]
    out = read_back(reader, image, aura.stat().st_size, kernel, initramfs, BOOTARGS)
    assert "all parts found" in out


def test_reject_wrong_initramfs(inputs, tmp_path):  # noqa: F811
    aura, dtb, uboot = inputs
    initramfs = tmp_path / "initramfs.img"
    for data, kind in ((b"", "kernel"), (b"not an archive", "kernel"), (b"070701", "uboot")):
        initramfs.write_bytes(data)
        with pytest.raises(ValueError):
            tool.compose(aura, [dtb], uboot, "a" * 40, b"", kind, initramfs)


def test_cli_takes_one_of_uboot_and_kernel(inputs, monkeypatch, tmp_path):  # noqa: F811
    aura, dtb, image = inputs
    args = ["compose_stage2.py", "--aura", str(aura), "--dtb", str(dtb), "--kernel-commit",
            "a" * 40, "--output", str(tmp_path / "stage2.bin")]
    for extra in ([], ["--uboot", str(image), "--kernel", str(image)]):
        monkeypatch.setattr(sys, "argv", args + extra)
        with pytest.raises(SystemExit):
            tool.main()
    monkeypatch.setattr(sys, "argv", args + ["--kernel", str(image)])
    tool.main()
    assert Path(tmp_path / "stage2.bin").exists()
