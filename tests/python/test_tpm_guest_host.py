# SPDX-License-Identifier: MIT
"""TPM_GUEST (EAC-SEP P1): the guest-visible parts that do not need a Mac.

Builds src/tpm_guest_log.c and the stub TPM back end (src/tpm_guest_stub.c) on the host and
drives them the way U-Boot and Linux do:

- the event log aura hands over must pass U-Boot's tcg2_log_parse() rules (a Spec ID event of
  exactly the computed size, SHA-256 only, zero digest on the header) and walk to its end the way
  tcg2_replay_eventlog() does (a zero event type ends it), and replaying it must give the PCR
  values aura extends;
- the TIS window must answer the register sequence of Linux tpm_tis_core / U-Boot tpm2_tis_core
  (locality request, DID_VID, a command through the FIFO, tpmGo, the response) and must not
  serve localities 1-4.

The artifacts (the log and a decoded listing) are written next to the test's binary so a run can
be compared with what the Mac later reports in binary_bios_measurements.
"""

import hashlib
import os
import struct
import subprocess
from pathlib import Path

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]

HARNESS = r'''
#include <stdio.h>
#include <string.h>
#include "types.h"
#include "tpm_guest_backend.h"
#include "tpm_guest_log.h"

static u8 buf[65536];

static void fill(u8 *d, u8 v) { memset(d, v, 32); }

int main(int argc, char **argv)
{
    struct tpmg_log l;
    u8 d[32];
    if (tpmg_log_init(&l, buf, sizeof(buf)))
        return 1;
    if (tpmg_log_startup_locality(&l, 3))
        return 2;
    fill(d, 0x11);
    if (tpmg_log_event(&l, 0, 0x7, d, "lp-coih", 7))
        return 3;
    fill(d, 0x22);
    if (tpmg_log_event(&l, 0, 0x7, d, "aura-stage2", 11))
        return 4;
    fill(d, 0x33);
    if (tpmg_log_blob2(&l, 0, d, "u-boot", 0x10000000000ULL, 0x123456))
        return 5;
    fill(d, 0x44);
    if (tpmg_log_event(&l, 1, 0xa, d, "dt", 2))
        return 6;
    /* Overflow is refused, not truncated. */
    struct tpmg_log small;
    static u8 tiny[100];
    if (tpmg_log_init(&small, tiny, sizeof(tiny)) || !tpmg_log_event(&small, 0, 7, d, buf, 200))
        return 7;
    FILE *f = fopen(argv[1], "wb");
    fwrite(buf, 1, sizeof(buf), f);
    fclose(f);
    printf("%u\n", l.pos);

    /* TIS, as tpm_tis_core does it. */
    u8 loc = 0xee;
    if (tpmg_backend_init(d, &loc))
        return 10;
    u64 acc = tpmg_backend_tis_read(0x0, 1);
    if (!(acc & 0x80) || (acc & 0x20))
        return 11; /* valid, not yet active */
    tpmg_backend_tis_write(0x0, 1, 0x02); /* requestUse */
    if (!(tpmg_backend_tis_read(0x0, 1) & 0x20))
        return 12;
    u32 didvid = tpmg_backend_tis_read(0xf00, 4);
    if (didvid == 0 || (didvid & 0xffff) == 0xffff)
        return 13;
    u32 sts = tpmg_backend_tis_read(0x18, 4);
    if (((sts >> 26) & 3) != 1)
        return 14; /* tpmFamily = TPM 2.0 */
    tpmg_backend_tis_write(0x18, 1, 0x40); /* commandReady */
    if (!(tpmg_backend_tis_read(0x18, 1) & 0x40))
        return 15;
    /* TPM2_GetCapability(TPM_CAP_TPM_PROPERTIES, TPM_PT_TOTAL_COMMANDS, 1): Linux tpm2_probe */
    static const u8 cmd[] = {0x80, 0x01, 0, 0, 0, 22, 0, 0, 0x01, 0x7a, 0, 0, 0, 6,
                             0,    0,    1, 0x29, 0, 0, 0, 1};
    for (unsigned i = 0; i < sizeof(cmd); i++) {
        sts = tpmg_backend_tis_read(0x18, 4);
        if (!((sts >> 8) & 0xffff))
            return 16; /* burstCount */
        if (i && !(sts & 0x08))
            return 17; /* Expect while bytes are missing */
        tpmg_backend_tis_write(0x24, 1, cmd[i]);
    }
    if (tpmg_backend_tis_read(0x18, 1) & 0x08)
        return 18; /* no Expect once the command is complete */
    tpmg_backend_tis_write(0x18, 1, 0x20); /* tpmGo */
    sts = tpmg_backend_tis_read(0x18, 4);
    if ((sts & 0x90) != 0x90)
        return 19; /* stsValid | dataAvail */
    u8 rsp[64];
    unsigned n = 0;
    while ((tpmg_backend_tis_read(0x18, 1) & 0x10) && n < sizeof(rsp))
        rsp[n++] = tpmg_backend_tis_read(0x24, 1);
    printf("rsp");
    for (unsigned i = 0; i < n; i++)
        printf(" %02x", rsp[i]);
    printf("\n");
    tpmg_backend_tis_write(0x18, 1, 0x40);
    tpmg_backend_tis_write(0x0, 1, 0x20); /* relinquish */
    if (tpmg_backend_tis_read(0x0, 1) & 0x20)
        return 20;
    /* Localities 1-4 are not the guest's. */
    for (u32 l4 = 1; l4 < 5; l4++) {
        tpmg_backend_tis_write(l4 << 12, 1, 0x02);
        if (tpmg_backend_tis_read(l4 << 12, 1) != 0xff)
            return 21;
    }
    if (tpmg_backend_tis_read(0x5000, 4) != 0xffffffff)
        return 22;
    return 0;
}
'''


def parse_log(data):
    """Decode a crypto-agile log under U-Boot's tcg2_log_parse/tcg2_replay_eventlog rules."""
    pcr, etype = struct.unpack_from("<II", data, 0)
    assert (pcr, etype) == (0, 3)
    assert data[8:28] == bytes(20)
    evsz = struct.unpack_from("<I", data, 28)[0]
    ev = data[32:32 + evsz]
    assert ev[:16] == b"Spec ID Event03\0"
    _platform, minor, major, errata, uintn, nalg = struct.unpack_from("<IBBBBI", ev, 16)
    assert (minor, major, errata, uintn) == (0, 2, 2, 2)
    assert nalg == 1
    assert evsz == 28 + 4 * nalg + 1  # U-Boot requires the exact size (vendorInfoSize 0)
    assert struct.unpack_from("<HH", ev, 28) == (0x000B, 32)
    pos = 32 + evsz
    events = []
    while pos + 12 < len(data):
        pcr, etype = struct.unpack_from("<II", data, pos)
        if etype == 0:
            break
        count, alg = struct.unpack_from("<IH", data, pos + 8)
        assert (count, alg) == (1, 0x000B)
        digest = data[pos + 14:pos + 46]
        size = struct.unpack_from("<I", data, pos + 46)[0]
        body = data[pos + 50:pos + 50 + size]
        events.append((pcr, etype, digest, body))
        pos += 50 + size
    assert all(b == 0 for b in data[pos:])
    return pos, events


def test_tpm_guest_log_and_tis(tmp_path):
    binary = tmp_path / "tpm_guest_host"
    src = tmp_path / "harness.c"
    src.write_text(HARNESS)
    subprocess.run(
        host_cc() + ["-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                     "-DTPM_GUEST_HOST_TEST", "-I", str(REPO / "src"), str(src),
                     str(REPO / "src/tpm_guest_log.c"), str(REPO / "src/tpm_guest_stub.c"),
                     "-o", str(binary)],
        check=True)
    log = tmp_path / "eventlog.bin"
    out = subprocess.run([str(binary), str(log)], capture_output=True, text=True)
    assert out.returncode == 0, (out.returncode, out.stdout, out.stderr)
    lines = out.stdout.splitlines()
    end, events = parse_log(log.read_bytes())
    assert end == int(lines[0])

    # StartupLocality (EV_NO_ACTION, zero digest, PCR0 starts at 00..03), then aura's events.
    assert events[0][0:2] == (0, 3) and events[0][2] == bytes(32)
    assert events[0][3] == b"StartupLocality\0\x03"
    assert [(e[0], e[1]) for e in events[1:]] == [(0, 7), (0, 7), (0, 0x8000000A), (1, 0xA)]
    blob = events[3][3]
    assert blob[0] == 6 and blob[1:7] == b"u-boot"
    assert struct.unpack_from("<QQ", blob, 7) == (0x10000000000, 0x123456)

    pcrs = {0: bytes(31) + b"\x03", 1: bytes(32)}
    for pcr, etype, digest, _ in events:
        if etype != 3:
            pcrs[pcr] = hashlib.sha256(pcrs[pcr] + digest).digest()
    with open(tmp_path / "eventlog.txt", "w") as f:
        for pcr, etype, digest, body in events:
            f.write(f"pcr{pcr} type 0x{etype:x} {digest.hex()} {body!r}\n")
        for pcr, value in sorted(pcrs.items()):
            f.write(f"replay pcr{pcr} {value.hex()}\n")

    # The stub TPM answers every command with TPM_RC_FAILURE in a TPM 2.0 frame: enough for
    # Linux's tpm2_probe() to see a 2.0 TPM, and an honest "not working" for everything else.
    rsp = bytes(int(x, 16) for x in lines[1].split()[1:])
    assert rsp == bytes([0x80, 0x01, 0, 0, 0, 10, 0, 0, 1, 1])


VEL2_HARNESS = r"""
#include <stdio.h>
#include "types.h"
#include "tpm_guest_vel2.h"
int main(void)
{
    /* U-Boot's get_tcr() for the J413 map (max address 0xa_0000_0000: ips 1, 36-bit VA), at an
     * effective EL1 (E2H set) and at a real non-VHE EL2. */
    unsigned long long el1 = (1ULL << 31) | (1ULL << 32) | (1ULL << 23) | 0x3000 | 0x400 | 0x100 | 28;
    unsigned long long el2 = (1ULL << 31) | (1ULL << 23) | (1ULL << 16) | 0x3000 | 0x400 | 0x100 | 28;
    printf("%llx %llx %llx %llx\n", (unsigned long long)tpmg_vel2_tcr(el1, true, 1),
           (unsigned long long)tpmg_vel2_tcr(el2, false, 1),
           (unsigned long long)tpmg_vel2_tcr(0x200803519ULL, true, 1),
           (unsigned long long)tpmg_vel2_tcr(0x200803519ULL, true, 3));
    printf("%llx %llx %llx\n", (unsigned long long)tpmg_vel2_cptr(3ULL << 20, true),
           (unsigned long long)tpmg_vel2_cptr(0x33ff, false),
           (unsigned long long)tpmg_vel2_cptr(0x33ff | (1 << 10), false));
    return 0;
}
"""


def test_tpm_guest_vel2_layouts(tmp_path):
    src = tmp_path / "vel2.c"
    src.write_text(VEL2_HARNESS)
    binary = tmp_path / "vel2"
    subprocess.run(host_cc() + ["-std=gnu11", "-Wall", "-Wextra", "-Werror", "-I", str(REPO / "src"),
                                str(src), str(REPO / "src/tpm_guest_vel2.c"), "-o", str(binary)],
                   check=True)
    out = subprocess.run([str(binary)], capture_output=True, text=True, check=True).stdout.split()
    # E2H set: the VHE TCR_EL2 is the TCR_EL1 layout, passed as is (IPS stays at [34:32]).
    assert int(out[0], 16) == 0x18080351C
    # E2H clear: the non-VHE TCR_EL2 (PS at [18:16]) converts to exactly what U-Boot writes at EL1.
    assert int(out[1], 16) == 0x18080351C
    # The S1 smoke's TCR (IPS 2 = 40 bits) on the J413 (PARange 1 = 36 bits): IPS capped, the rest
    # (T0SZ 25 and all) as written; on a 42-bit part it passes unchanged.
    assert int(out[2], 16) == 0x100803519
    assert int(out[3], 16) == 0x200803519
    assert int(out[4], 16) == 3 << 20
    assert int(out[5], 16) & (3 << 20) == 3 << 20       # TFP clear: FP on
    assert int(out[6], 16) & (3 << 20) == 0             # TFP set: FP trapped
