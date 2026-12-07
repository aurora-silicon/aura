# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for the ESP Stage 2-W `winpart=` line (src/hv/windows/windows_esp_part.c).

An ESP Stage 2-W image boots the carrier partition its `winpart=` config line names; nothing
about the partition is compiled in.  The parser decides what the GPT fence looks for, so a
wrong byte order or a half-parsed line would make the fence look for a different partition.
How it could fail, each checked below:

- the mixed-endian GUID encoding (first three groups little-endian on disk) done wrong;
- a malformed GUID (length, dash position, non-hex digit) or an all-zero GUID accepted;
- an LBA with a sign, a 0x, a space, a non-digit or 2^64 accepted, or wrapped to a small value;
- first > last accepted;
- too few or too many fields, or an empty name, accepted;
- the request partly written on a refusal;
- a name stored as anything but UTF-16LE, zero padded.

The GUIDs are made up.  Nothing here touches hardware.
"""

from pathlib import Path
import subprocess

import pytest

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

DRIVER = r"""
#include <stdio.h>
#include <string.h>
#include "windows_esp_part.h"

static void hex(const u8 *b, int n)
{
    for (int i = 0; i < n; i++)
        printf("%02x", b[i]);
    printf(" ");
}

int main(int argc, char **argv)
{
    for (int i = 1; i < argc; i++) {
        struct hv_ahci_nvme_req r;
        memset(&r, 0xa5, sizeof(r));
        const char *why = NULL;
        const char *spec = strcmp(argv[i], "<null>") ? argv[i] : NULL;
        if (windows_esp_part_parse(spec, &r, &why) < 0) {
            const u8 *b = (const u8 *)&r;
            for (size_t k = 0; k < sizeof(r); k++)
                if (b[k] != 0xa5) {
                    printf("TOUCHED\n");
                    return 1;
                }
            printf("refused %s\n", why ? why : "(no reason)");
            continue;
        }
        printf("ok %.8s %u %u ", r.magic, r.version, r.flags);
        hex(r.disk_guid, 16);
        hex(r.part_guid, 16);
        hex(r.type_guid, 16);
        printf("%llu %llu %llu %llu ", (unsigned long long)r.first_lba,
               (unsigned long long)r.last_lba, (unsigned long long)r.min_bytes,
               (unsigned long long)r.reserved);
        hex((const u8 *)r.name, sizeof(r.name));
        hex(r.pad, sizeof(r.pad));
        printf("\n");
    }
    return 0;
}
"""

DISK = "11223344-5566-7788-99aa-bbccddeeff00"
DISK_LE = "443322116655887799aabbccddeeff00"
PART = "0f1e2d3c-4b5a-6978-8796-a5b4c3d2e1f0"
PART_LE = "3c2d1e0f5a4b78698796a5b4c3d2e1f0"
TYPE = "DEADBEEF-CAFE-F00D-0123-456789ABCDEF"
TYPE_LE = "efbeaddefeca0df00123456789abcdef"
GOOD = f"{DISK};{PART};{TYPE};256;1023"


@pytest.fixture(scope="module")
def parse(tmp_path_factory):
    out = tmp_path_factory.mktemp("esp-part")
    (out / "driver.c").write_text(DRIVER)
    exe = out / "driver"
    subprocess.run(
        ["cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-I", str(WIN), "-I", str(REPO / "src"),
         str(out / "driver.c"), str(WIN / "windows_esp_part.c"), "-o", str(exe)],
        check=True, capture_output=True, text=True)

    def run(*specs):
        res = subprocess.run([str(exe), *specs], capture_output=True, text=True)
        assert res.returncode == 0, res.stdout + res.stderr
        lines = res.stdout.splitlines()
        assert len(lines) == len(specs), res.stdout
        return lines

    return run


def test_guids_take_the_on_disk_mixed_endian_order(parse):
    (line,) = parse(GOOD)
    f = line.split()
    assert f[:4] == ["ok", "AWNVME01", "1", "1"]  # magic, version, HV_AHCI_NVME_RW
    assert f[4:7] == [DISK_LE, PART_LE, TYPE_LE]
    assert f[7:11] == ["256", "1023", "0", "0"]
    assert f[11] == "00" * 72  # unnamed: the fence then wants a unique type GUID
    assert f[12] == "00" * 0x18


def test_name_is_utf16le_zero_padded(parse):
    (line,) = parse(GOOD + ";Win")
    name = line.split()[11]
    assert name == "570069006e00" + "00" * 66
    (line,) = parse(GOOD + ";" + "N" * 36)
    assert line.split()[11] == "4e00" * 36


def test_largest_lba_and_equal_first_last(parse):
    top = str(2**64 - 1)
    (line,) = parse(f"{DISK};{PART};{TYPE};{top};{top}")
    assert line.split()[7:9] == [top, top]


@pytest.mark.parametrize("spec", [
    "<null>",
    "",
    f"{DISK};{PART};{TYPE};256",                          # four fields
    f"{GOOD};Win;extra",                                    # seven fields
    f"{GOOD};",                                             # empty name
    f"{GOOD};" + "N" * 37,                                  # name too long
    f"{GOOD};Wi\x01n",                                      # control byte in the name
    f"{GOOD};Wi\x7fn",
    f"{DISK[:-1]};{PART};{TYPE};256;1023",                  # 35 characters
    f"{DISK}0;{PART};{TYPE};256;1023",                      # 37 characters
    f"{DISK.replace('-', '', 1)}-;{PART};{TYPE};256;1023",  # dash moved
    f"{DISK[:9]}g{DISK[10:]};{PART};{TYPE};256;1023",       # non-hex digit
    f"{DISK};{PART[:8]}x{PART[9:]};{TYPE};256;1023",        # no dash at offset 8
    f"00000000-0000-0000-0000-000000000000;{PART};{TYPE};256;1023",
    f"{DISK};00000000-0000-0000-0000-000000000000;{TYPE};256;1023",
    f"{DISK};{PART};00000000-0000-0000-0000-000000000000;256;1023",
    f"{DISK};{PART};{TYPE};;1023",                          # empty LBA
    f"{DISK};{PART};{TYPE};256;",
    f"{DISK};{PART};{TYPE};+256;1023",
    f"{DISK};{PART};{TYPE};-1;1023",
    f"{DISK};{PART};{TYPE};0x100;1023",
    f"{DISK};{PART};{TYPE}; 256;1023",
    f"{DISK};{PART};{TYPE};256 ;1023",
    f"{DISK};{PART};{TYPE};256;{2**64}",                    # wraps to 0 if unchecked
    f"{DISK};{PART};{TYPE};256;{2**64 + 1023}",
    f"{DISK};{PART};{TYPE};1024;1023",                      # first > last
])
def test_refused_and_request_untouched(parse, spec):
    (line,) = parse(spec)
    assert line.startswith("refused "), (spec, line)
    assert line != "refused (no reason)"
