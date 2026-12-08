# SPDX-License-Identifier: MIT
"""T8152 carrier virtual-device planners (AHCI, NVMe, USB, GPU, input, scanout)."""
from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import re
import struct
import zlib

from .windows import (
    CAPS2_AHCI,
    CAPS2_AHCI_NVME,
    CAPS2_GPU,
    CAPS2_GPU_G2,
    CAPS2_GPU_PROBE,
    CAPS2_INPUT,
    CAPS2_MAGIC,
    CAPS2_SCANOUT,
    CAPS2_USB,
    T8152_CHIP,
    T8152_ENTRY_OFFSET,
    T8152_GUEST_ALIGN,
    WindowsLaunchRefused,
    _aligned,
    number,
    require,
    validate_t8152_window,
)

# ---- D1: the carrier-emulated AHCI disk (src/hv/windows/hv_ahci.h) -------------------------
#
# The carrier emulates one AHCI 1.3.1 HBA at a fixed guest IPA and keeps the disk in DRAM at
# the top of the --windows-guest-ram window.  The guest RAM becomes [BASE, store_base); the
# store, its slack and a 64 KiB descriptor fill [store_base, TOP).  Contract values must match
# the resident (P_HV_WINDOWS_AHCI QUERY), Mu's J804Windows.h and the FD marker at 0x110.
CONFIG_T8152_AHCI = 0x80000                # hv_windows_configure BIT(19)
AHCI_VERSION = 1
AHCI_ABAR = 0xF40000000
AHCI_ABAR_SIZE = 0x4000
AHCI_GSIV = 990
AHCI_CAP = 0x81341F00
AHCI_PROPERTY = "aura,windows-ahci-v1"
AHCI_BOOT = {"disk": 0, "ramdisk": 1}
AHCI_DESC_SIZE = 0x10000
AHCI_STORE_ALIGN = 32 << 20
AHCI_MIN_GUEST = 4 << 30
AHCI_MIN_DISK = 1 << 20
AHCI_SIZE_ROUND = 256 << 20
AHCI_UEFI_TOP = 128 << 20                 # PrePi's UEFI region at the guest RAM top
J804_HANDOFF = (0x10220000000, 0x10220204000)   # Mu J804Windows.h J804_HANDOFF_BASE/TOP
AHCI_FD_MARKER_OFFSET = 0x110
AHCI_FD_MARKER = b"J804AHC1"
AHCI_CHUNK = 16 << 20
AHCI_OP_QUERY, AHCI_OP_ATTACH, AHCI_OP_SEAL_UPLOAD, AHCI_OP_SEAL_EXIT, AHCI_OP_STATUS = range(5)
AHCI_Q = {"version": 0, "abar": 1, "abar_size": 2, "intid": 3, "cap": 4, "min_guest": 5,
          "store_align": 6, "desc_size": 7}
AHCI_ATTACH_KEEP = 0x1
AHCI_ATTACH_ACCEPT_UNSEALED = 0x2
AHCI_ATTACH_OVERWRITE = 0x4
AHCI_LIVE_STATES = ("READY", "RUNNING", "SEALED")   # a fresh attach refuses these by default
AHCI_ERROR = (1 << 64) - 1
AHCI_STATES = ("EMPTY", "LOADING", "READY", "RUNNING", "SEALED")
AHCI_DESC_MAGIC = b"AWAHCI01"
AHCI_DESC_FORMAT = "<8sIIQQQIIIiQ"        # up to desc_crc32 (0x40 bytes), then <I crc
AHCI_DESC_CRC_OFF = 0x40
AHCI_NOTE_OFF = 0x200
AHCI_NOTE_SIZE = 256


@dataclass(frozen=True)
class AhciPlan:
    window_base: int
    window_top: int
    store_base: int
    disk_bytes: int

    @property
    def desc_base(self):
        return self.window_top - AHCI_DESC_SIZE

    @property
    def guest_top(self):
        return self.store_base

    @property
    def guest_bytes(self):
        return self.store_base - self.window_base


def parse_size(text):
    """'12G', '12GiB', '512M', '0x300000000' or a byte count."""
    if isinstance(text, int):
        return text
    m = re.fullmatch(r"\s*(0x[0-9a-fA-F]+|\d+)\s*([KMGT]?)(?:i?B)?\s*", str(text))
    require(m is not None, f"cannot read the size {text!r} (examples: 12G, 13000M, 0x300000000)")
    value = int(m.group(1), 0)
    return value << {"": 0, "K": 10, "M": 20, "G": 30, "T": 40}[m.group(2)]


def ahci_default_disk_bytes(image_bytes):
    """The image size rounded up to 256 MiB."""
    return max(AHCI_SIZE_ROUND, _aligned(image_bytes, AHCI_SIZE_ROUND))


def ahci_max_disk_bytes(base, top):
    """The largest disk the window [base, top) can hold with 4 GiB of guest RAM left."""
    floor = _aligned(base + AHCI_MIN_GUEST, AHCI_STORE_ALIGN)
    desc = top - AHCI_DESC_SIZE
    return max(0, (desc - floor) & ~511)


def plan_t8152_ahci(base, top, disk_bytes, image_bytes=None):
    """Split the T8152 guest RAM window into guest RAM and the AHCI store (D1-AHCI-DESIGN 4.1).

    Raises ValueError with the reason.  The resident re-checks the store against every
    carve-out, CTXR range, aura, its heaps, the ADT and the scanout (hv_t8152_reserve_store)."""
    validate_t8152_window(base, top)
    require(top % AHCI_DESC_SIZE == 0, "guest_ram top must be 64 KiB aligned for the AHCI "
            "store descriptor")
    require(isinstance(disk_bytes, int) and disk_bytes % 512 == 0 and disk_bytes >= AHCI_MIN_DISK,
            f"AHCI disk size {disk_bytes} must be a multiple of 512 bytes and at least 1 MiB")
    if image_bytes is not None:
        require(image_bytes <= disk_bytes, f"the disk image ({image_bytes} bytes) is larger "
                f"than the AHCI store ({disk_bytes} bytes)")
    cap = ahci_max_disk_bytes(base, top)
    require(disk_bytes <= cap, f"an AHCI disk of {disk_bytes / 2**30:.2f} GiB leaves less than "
            f"4 GiB of guest RAM in [{base:#x}, {top:#x}); the largest is {cap} bytes "
            f"({cap / 2**30:.2f} GiB)")
    store_base = (top - AHCI_DESC_SIZE - disk_bytes) & ~(AHCI_STORE_ALIGN - 1)
    plan = AhciPlan(base, top, store_base, disk_bytes)
    require(plan.guest_bytes >= AHCI_MIN_GUEST, "guest RAM below 4 GiB")
    lo, hi = J804_HANDOFF
    require(base <= lo and hi <= store_base - AHCI_UEFI_TOP,
            f"the PrePi hand-off copies [{lo:#x}, {hi:#x}) must lie in guest RAM below the "
            f"128 MiB UEFI region at its top ({store_base - AHCI_UEFI_TOP:#x})")
    return plan


def check_t8152_ahci_layout(plan, adt_base, image_end):
    """After load_raw: the ADT/TrustCache/FD/blobs/boot_args span [adt_base, image_end) must lie
    in guest RAM, clear of the hand-off copies and below the UEFI region at the RAM top."""
    lo, hi = J804_HANDOFF
    uefi = plan.guest_top - AHCI_UEFI_TOP
    require(plan.window_base <= adt_base < image_end <= uefi,
            f"the loaded payload [{adt_base:#x}, {image_end:#x}) must end below the UEFI region "
            f"at {uefi:#x}")
    require(image_end <= lo or hi <= adt_base,
            f"the loaded payload [{adt_base:#x}, {image_end:#x}) overlaps the PrePi hand-off "
            f"copies [{lo:#x}, {hi:#x})")


def ahci_handshake(plan, boot):
    """The /chosen/aura,windows-ahci-v1 property (Mu J804Windows.h, 40-byte form)."""
    return struct.pack("<QQIIQQ", AHCI_ABAR, AHCI_ABAR_SIZE, AHCI_GSIV, AHCI_BOOT[boot],
                       plan.store_base, plan.window_top)


def resolve_ahci_boot(boot, appended_ramdisk):
    """--windows-ahci-boot auto: the appended RAM disk if there is one, else the AHCI disk."""
    require(boot in ("auto", "disk", "ramdisk"), "AHCI boot must be auto, disk or ramdisk")
    if boot == "auto":
        return "ramdisk" if appended_ramdisk else "disk"
    if boot == "ramdisk":
        require(appended_ramdisk, "--windows-ahci-boot ramdisk needs an appended RAM disk (-a)")
    return boot


def fd_ahci_marker(fd):
    """(ABAR, GSIV) from an AHCI FD's raw marker at 0x110, or None for any other FD."""
    block = bytes(fd[AHCI_FD_MARKER_OFFSET:AHCI_FD_MARKER_OFFSET + 16])
    if len(block) != 16 or block[:8] != AHCI_FD_MARKER:
        return None
    page, gsiv = struct.unpack("<II", block[8:])
    return page << 12, gsiv


def validate_ahci_contract(caps2, query, fd):
    """The resident's CAPS2 and QUERY answers and the FD marker must all be the D1 contract.

    query(name) returns the resident's QUERY value.  Raises ValueError with the reason."""
    require(isinstance(caps2, int) and caps2 >> 32 == CAPS2_MAGIC >> 32 and caps2 & CAPS2_AHCI,
            "the resident has no AHCI disk (P_HV_WINDOWS_CAPS2 bit 0): rebuild the carrier "
            "from j804-windows with D1")
    expect = {"version": AHCI_VERSION, "abar": AHCI_ABAR, "abar_size": AHCI_ABAR_SIZE,
              "intid": AHCI_GSIV, "cap": AHCI_CAP, "min_guest": AHCI_MIN_GUEST,
              "store_align": AHCI_STORE_ALIGN, "desc_size": AHCI_DESC_SIZE}
    for name, value in expect.items():
        got = query(name)
        require(got == value, f"resident AHCI {name} is {got:#x}, this launcher expects "
                f"{value:#x}")
    marker = fd_ahci_marker(fd)
    require(marker is not None, "the payload is not an AHCI FD (no J804AHC1 marker at 0x110): "
            "build Mu with J804_WINDOWS_AHCI=TRUE (out/j804-windows-ahci)")
    require(marker == (AHCI_ABAR, AHCI_GSIV), f"the FD's AHCI marker {marker[0]:#x}/{marker[1]} "
            f"differs from the carrier's {AHCI_ABAR:#x}/{AHCI_GSIV}")


def pack_ahci_desc(window_top, store_base, disk_bytes, state, generation=0, disk_crc=0,
                   last_exit=0, alive_cntpct=0):
    head = struct.pack(AHCI_DESC_FORMAT, AHCI_DESC_MAGIC, AHCI_VERSION, AHCI_DESC_CRC_OFF,
                       window_top, store_base, disk_bytes, state, generation, disk_crc,
                       last_exit, alive_cntpct)
    return head + struct.pack("<I", zlib.crc32(head))


def parse_ahci_desc(blob):
    """The store descriptor's header (see hv_ahci.h); ValueError if it is not a valid one."""
    blob = bytes(blob)
    require(len(blob) >= AHCI_DESC_CRC_OFF + 4, "AHCI store descriptor is truncated")
    fields = struct.unpack(AHCI_DESC_FORMAT, blob[:AHCI_DESC_CRC_OFF])
    (crc,) = struct.unpack("<I", blob[AHCI_DESC_CRC_OFF:AHCI_DESC_CRC_OFF + 4])
    require(fields[0] == AHCI_DESC_MAGIC and fields[1] == AHCI_VERSION and
            fields[2] == AHCI_DESC_CRC_OFF, "no AHCI store descriptor here (magic/version): "
            "nothing to keep")
    require(zlib.crc32(blob[:AHCI_DESC_CRC_OFF]) == crc, "AHCI store descriptor CRC mismatch")
    names = ("magic", "version", "header_size", "window_top", "store_base", "disk_bytes",
             "state", "generation", "disk_crc32", "last_exit", "alive_cntpct")
    desc = dict(zip(names, fields))
    desc["desc_crc32"] = crc
    desc["state_name"] = AHCI_STATES[desc["state"]] if desc["state"] < len(AHCI_STATES) else "?"
    return desc


def ahci_keep_plan(base, top, desc, accept_unsealed=False):
    """The plan of a kept store, from its descriptor (the resident re-verifies the disk CRC)."""
    require(desc["window_top"] == top, f"the kept store belongs to a window ending at "
            f"{desc['window_top']:#x}, not {top:#x}")
    ok = ("READY", "SEALED") + (("RUNNING",) if accept_unsealed else ())
    require(desc["state_name"] in ok, f"the kept store is {desc['state_name']}"
            + ("" if accept_unsealed else "; only a sealed store is kept "
               "(--windows-ahci-keep-unsealed accepts a RUNNING one)"))
    plan = plan_t8152_ahci(base, top, desc["disk_bytes"])
    require(plan.store_base == desc["store_base"], "the kept store's base does not match this "
            "window's plan")
    return plan


def parse_ahci_note(blob):
    """The host note at +0x200 of a descriptor blob: {"sha256", "bytes", "uploaded"} or None
    when there is none or it is not one this launcher wrote."""
    raw = bytes(blob[AHCI_NOTE_OFF:AHCI_NOTE_OFF + AHCI_NOTE_SIZE]).split(b"\0", 1)[0]
    m = re.fullmatch(rb"image sha256 ([0-9a-f]{64}) bytes (\d+) uploaded (\S+)", raw)
    if not m:
        return None
    return {"sha256": m.group(1).decode(), "bytes": int(m.group(2)),
            "uploaded": m.group(3).decode()}


def describe_ahci_note(note):
    if note is None:
        return "none (the store records no image)"
    return f"image sha256 {note['sha256']}, {note['bytes']} bytes, uploaded {note['uploaded']}"


def check_ahci_keep_expect(note, expect):
    """--windows-ahci-keep-expect: the kept store must come from the image with this SHA-256."""
    if not expect:
        return
    expect = expect.strip().lower()
    require(re.fullmatch(r"[0-9a-f]{64}", expect) is not None,
            "--windows-ahci-keep-expect takes a 64-digit SHA-256")
    require(note is not None, "the kept store has no host note, so its image cannot be "
            "checked against --windows-ahci-keep-expect")
    require(note["sha256"] == expect, f"the kept store holds image sha256 {note['sha256']}, "
            f"not {expect}")


def check_ahci_fresh_overwrite(blob, top, overwrite):
    """A fresh upload zeroes [store_base, top): refuse it over a live store at this window's
    top unless --windows-ahci-overwrite.  Returns the descriptor found (or None)."""
    try:
        desc = parse_ahci_desc(blob)
    except ValueError:
        return None
    if desc["window_top"] != top or desc["state_name"] not in AHCI_LIVE_STATES:
        return None
    what = (f"a {desc['state_name']} store, generation {desc['generation']}, "
            f"{desc['disk_bytes'] / 2**30:.2f} GiB; {describe_ahci_note(parse_ahci_note(blob))}")
    require(overwrite, f"the window top already holds {what}. Keep it with "
            "--windows-ahci-keep, or pass --windows-ahci-overwrite to zero it")
    print(f"T8152 AHCI: overwriting {what}")
    return desc


def ahci_image_info(path):
    """(size, warnings) of a raw GPT disk image; ValueError if it is not one."""
    path = Path(path)
    size = path.stat().st_size
    require(size >= 34 * 512 and size % 512 == 0, f"{path} is not a raw disk image (size "
            f"{size} is not a multiple of 512 bytes of at least 34 sectors)")
    warnings = []
    with path.open("rb") as f:
        mbr = f.read(512)
        gpt = f.read(512)
        f.seek(size - 512)
        backup = f.read(512)
    require(mbr[510:512] == b"\x55\xaa" and any(mbr[446 + 16 * i + 4] == 0xEE for i in range(4)),
            f"{path} has no protective MBR: pass a raw GPT disk (qemu-img convert -O raw)")
    require(gpt[:8] == b"EFI PART", f"{path} has no GPT header at LBA 1")
    if backup[:8] != b"EFI PART":
        warnings.append("no backup GPT header at the last LBA")
    return size, warnings


def ahci_image_chunks(f, size, disk_bytes, chunk=AHCI_CHUNK):
    """(offset, data or None) for every chunk of the disk; None for a chunk that is a hole or
    all zero in the image (or beyond it).  Holes are found with SEEK_DATA where the host has
    it, so a sparse image is never read in full."""
    zero = bytes(chunk)
    seek_data = getattr(os, "SEEK_DATA", None)
    fd = f.fileno()
    for off in range(0, disk_bytes, chunk):
        n = min(chunk, disk_bytes - off)
        if off >= size:
            yield off, n, None
            continue
        if seek_data is not None:
            try:
                data_at = os.lseek(fd, off, seek_data)
            except OSError:
                data_at = size  # ENXIO: only a hole follows
            if data_at >= off + n:
                yield off, n, None
                continue
        f.seek(off)
        data = f.read(min(n, size - off))
        if len(data) < n:
            data += bytes(n - len(data))
        yield off, n, (None if data == zero[:n] else data)


def upload_ahci_image(path, disk_bytes, write, chunk=AHCI_CHUNK, progress=None):
    """Stream the image into the store with write(offset, data), skipping zero chunks (the
    resident zero-filled the store).  Returns (crc32 over all disk_bytes, image sha256,
    uploaded bytes)."""
    crc, sha, sent = 0, hashlib.sha256(), 0
    zero = bytes(chunk)
    size = Path(path).stat().st_size
    with open(path, "rb") as f:
        for off, n, data in ahci_image_chunks(f, size, disk_bytes, chunk):
            block = data if data is not None else zero[:n]
            crc = zlib.crc32(block, crc)
            if off < size:
                sha.update(block[:min(n, size - off)])
            if data is not None:
                write(off, data)
                sent += n
            if progress:
                progress(off + n, disk_bytes, sent)
    return crc, sha.hexdigest(), sent


def ahci_host_note(sha256, image_bytes, when):
    note = f"image sha256 {sha256} bytes {image_bytes} uploaded {when}".encode()
    return note[:AHCI_NOTE_SIZE - 1].ljust(AHCI_NOTE_SIZE, b"\0")


# ---- D5: the AHCI disk on an internal NVMe partition (src/hv/windows/hv_ahci_nvme.h) --------
#
# Windows keeps seeing the same carrier-emulated AHCI disk; its backend is a dedicated GPT
# partition of nvme0n1, read and written by aura's EL2 NVMe driver.  The partition is chosen by
# the owner's private configuration (never by number): disk GUID, unique partition GUID, type
# GUID, name and first/last LBA, all re-checked by the resident against the live GPT.  The
# values below must agree with the resident (CAPS2 bit 5, P_HV_WINDOWS_AHCI ops 5-8).
AHCI_OP_ATTACH_NVME, AHCI_OP_DETACH, AHCI_OP_NVME_STATUS, AHCI_OP_NVME_TEST = 5, 6, 7, 8
NVME_REQ_MAGIC = b"AWNVME01"
NVME_REQ_VERSION = 1
NVME_REQ_SIZE = 0xC0
NVME_REQ_FORMAT = "<8sII16s16s16sQQQQ72s24s"
NVME_NAME_UNITS = 36
NVME_RW, NVME_FLUSH_EVERY, NVME_GATE, NVME_SCRATCH = 0x1, 0x2, 0x4, 0x8
NVME_STATES = ("DETACHED", "ATTACHED", "RUNNING", "CLEAN", "FAILED")
NVME_STATUS = {"state": 0, "flags": 1, "commands": 2, "dev_commands": 3, "longest_us": 4,
               "flushes": 5, "rmw": 6, "guard_hits": 7, "first": 8, "last": 9, "wrote": 10,
               "failed_commands": 11, "blocks_read": 12, "blocks_written": 13,
               "inner_bytes": 14, "longest_flush_us": 15}
NVME_TEST = {"write": 1, "verify": 2, "flush": 3, "crc": 4}
NVME_LBA_BYTES = 4096
NVME_ALIGN = 1 << 20
NVME_CONFIG_NAME = "d5/windows-partition.env"
NVME_CONFIG_REQUIRED = ("J804_WIN_PART_TYPE", "J804_WIN_PART_UUID", "J804_WIN_PART_NAME",
                        "J804_WIN_DISK_GUID", "J804_WIN_PART_FIRST_LBA", "J804_WIN_PART_LAST_LBA",
                        "J804_WIN_LBA_BYTES", "J804_WIN_IMAGE_BYTES")
# P_REBOOT args[0] that resets even after an unconfirmed close (src/proxy.h P_REBOOT_FORCE).
REBOOT_FORCE = int.from_bytes(b"FORCE", "little")
# Public type GUIDs another OS owns (gpt_check.c denied_types): never the Windows partition.
NVME_DENIED_TYPES = frozenset(t.upper() for t in (
    "C12A7328-F81F-11D2-BA4B-00A0C93EC93B", "024DEE41-33E7-11D3-9D69-0008C781F39F",
    "7C3457EF-0000-11AA-AA11-00306543ECAC", "48465300-0000-11AA-AA11-00306543ECAC",
    "426F6F74-0000-11AA-AA11-00306543ECAC", "69646961-6700-11AA-AA11-00306543ECAC",
    "52637672-7900-11AA-AA11-00306543ECAC", "0FC63DAF-8483-4772-8E79-3D69D8477DE4",
    "B921B045-1DF0-41C3-AF44-4C6F280D3FAE", "933AC7E1-2EB4-4F13-B844-0E14E2AEF915",
    "0657FD6D-A4AB-43C4-84E5-0933C84B4F4F", "E6D6D379-F507-44C2-A23C-238F2A3DF928",
    "A19D880F-05FC-4D3B-A006-743F0F84911E", "CA7D7CCB-63ED-4C53-861C-1742536059CC",
    "BC13C2FF-59E6-4262-A352-B275FD6F7172", "EBD0A0A2-B9E5-4433-87C0-68B6B72699C7",
    "E3C9E316-0B5C-4DB8-817D-F92DF00215AE", "DE94BBA4-06D1-4D40-A16A-BFD50179D6AC"))


def parse_env_file(text):
    """KEY=VALUE lines (shell style: comments, optional quotes, no expansion)."""
    values = {}
    for number_, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[7:].lstrip()
        key, sep, value = line.partition("=")
        require(sep and re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", key),
                f"line {number_} of the partition config is not KEY=VALUE")
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        values[key] = value
    return values


def _guid(text, label):
    import uuid
    try:
        return uuid.UUID(text)
    except (ValueError, AttributeError, TypeError):
        raise ValueError(f"{label} {text!r} is not a GUID") from None


def _lba(text, label):
    require(isinstance(text, str) and re.fullmatch(r"[0-9]+", text.replace("_", "")),
            f"{label} {text!r} is not a decimal LBA")
    return int(text.replace("_", ""))


@dataclass(frozen=True)
class NvmePartition:
    disk_guid: object
    part_guid: object
    type_guid: object
    name: str
    first: int
    last: int
    lba_bytes: int
    image_bytes: int
    image_sha256: str = ""

    @property
    def blocks(self):
        return self.last - self.first + 1

    @property
    def size(self):
        return self.blocks * self.lba_bytes

    @property
    def sectors(self):
        return self.size // 512


def nvme_partition_config(values):
    """The private config's values -> NvmePartition, refusing anything incomplete or unsafe."""
    missing = [k for k in NVME_CONFIG_REQUIRED if not values.get(k)]
    require(not missing, f"the partition config lacks {', '.join(missing)} (written by "
            "j804-private-data/d5/install-windows-partition.sh at install)")
    name = values["J804_WIN_PART_NAME"]
    require(0 < len(name.encode("utf-16-le")) // 2 <= NVME_NAME_UNITS,
            f"the partition name must be 1-{NVME_NAME_UNITS} UTF-16 units")
    part = NvmePartition(
        disk_guid=_guid(values["J804_WIN_DISK_GUID"], "J804_WIN_DISK_GUID"),
        part_guid=_guid(values["J804_WIN_PART_UUID"], "J804_WIN_PART_UUID"),
        type_guid=_guid(values["J804_WIN_PART_TYPE"], "J804_WIN_PART_TYPE"),
        name=name,
        first=_lba(values["J804_WIN_PART_FIRST_LBA"], "J804_WIN_PART_FIRST_LBA"),
        last=_lba(values["J804_WIN_PART_LAST_LBA"], "J804_WIN_PART_LAST_LBA"),
        lba_bytes=_lba(values["J804_WIN_LBA_BYTES"], "J804_WIN_LBA_BYTES"),
        image_bytes=_lba(values["J804_WIN_IMAGE_BYTES"], "J804_WIN_IMAGE_BYTES"),
        image_sha256=values.get("J804_WIN_IMAGE_SHA256", ""))
    require(part.lba_bytes == NVME_LBA_BYTES, "the internal NVMe has 4096-byte LBAs; the config "
            f"says {part.lba_bytes}")
    require(part.first <= part.last, "the partition's first LBA is after its last")
    require(part.first * part.lba_bytes % NVME_ALIGN == 0,
            "the partition does not start on a 1 MiB boundary")
    require(str(part.type_guid).upper() not in NVME_DENIED_TYPES,
            "the partition type is a well-known type (EFI, APFS, Linux, Microsoft basic data, "
            "...): the Windows partition needs its own private type GUID")
    require(part.image_bytes > 0 and part.image_bytes % 512 == 0,
            "J804_WIN_IMAGE_BYTES must be a positive multiple of 512")
    require(part.size >= part.image_bytes,
            f"the partition ({part.size} bytes) is smaller than the image ({part.image_bytes})")
    for spec in filter(None, values.get("J804_WIN_OTHER_PARTS", "").replace(" ", "").split(",")):
        lo, sep, hi = spec.partition("-")
        require(sep, f"J804_WIN_OTHER_PARTS entry {spec!r} is not FIRST-LAST")
        lo, hi = _lba(lo, "J804_WIN_OTHER_PARTS"), _lba(hi, "J804_WIN_OTHER_PARTS")
        require(hi < part.first or lo > part.last,
                f"the Windows partition [{part.first}, {part.last}] overlaps another partition "
                f"[{lo}, {hi}] recorded in the config")
    return part


def load_nvme_config(path):
    path = Path(path)
    require(path.is_file(), f"no partition config at {path} (pass --windows-ahci-nvme-config, "
            "or set J804_PRIVATE_DATA)")
    return nvme_partition_config(parse_env_file(path.read_text()))


def default_nvme_config_path(environ=os.environ):
    root = environ.get("J804_PRIVATE_DATA")
    return Path(root) / NVME_CONFIG_NAME if root else None


def resolve_nvme_partition(part, key):
    """--windows-ahci-partition KEY: the partition's unique GUID or its GPT name, as the config
    records them.  A number is refused: GPT numbers change (macOS 27.2 renumbered this disk)."""
    require(isinstance(key, str) and key.strip(), "--windows-ahci-partition needs the partition's "
            "GPT GUID or GPT name")
    key = key.strip()
    require(not re.fullmatch(r"(p|nvme0n1p|/dev/nvme0n1p)?[0-9]+", key),
            f"--windows-ahci-partition {key!r} looks like a partition number: partitions are "
            "chosen by GUID or name only")
    try:
        import uuid
        if uuid.UUID(key) == part.part_guid:
            return part
    except ValueError:
        pass
    require(key == part.name, "--windows-ahci-partition matches neither the configured partition "
            "GUID nor its name")
    return part


def nvme_request(part, flags):
    """The 192-byte ATTACH_NVME request (hv_ahci_nvme.h struct hv_ahci_nvme_req)."""
    require(flags & ~(NVME_RW | NVME_FLUSH_EVERY | NVME_GATE | NVME_SCRATCH) == 0,
            "bad NVMe attach flags")
    require(not (flags & NVME_SCRATCH) or flags & NVME_GATE, "scratch is a gate-test attach only")
    name = part.name.encode("utf-16-le").ljust(2 * NVME_NAME_UNITS, b"\0")
    blob = struct.pack(NVME_REQ_FORMAT, NVME_REQ_MAGIC, NVME_REQ_VERSION, flags,
                       part.disk_guid.bytes_le, part.part_guid.bytes_le, part.type_guid.bytes_le,
                       part.first, part.last, part.image_bytes, 0, name, b"\0" * 24)
    assert len(blob) == NVME_REQ_SIZE
    return blob


def validate_nvme_contract(caps2):
    require(isinstance(caps2, int) and caps2 >> 32 == CAPS2_MAGIC >> 32 and
            caps2 & CAPS2_AHCI_NVME and caps2 & CAPS2_AHCI,
            "the resident has no NVMe-backed AHCI disk (P_HV_WINDOWS_CAPS2 bit 5): rebuild the "
            "carrier from j804-windows-nvme or later")


def nvme_ahci_plan(base, top):
    """With the NVMe backend there is no DRAM store: guest RAM is the whole window."""
    return AhciPlan(window_base=base, window_top=top, store_base=top, disk_bytes=0)


def ahci_nvme_handshake(boot):
    """The 24-byte /chosen/aura,windows-ahci-v1 (no store range; Mu J804AhciDxe accepts it)."""
    return struct.pack("<QQII", AHCI_ABAR, AHCI_ABAR_SIZE, AHCI_GSIV, AHCI_BOOT[boot])


def describe_nvme_state(state):
    return NVME_STATES[state] if 0 <= state < len(NVME_STATES) else f"unknown ({state})"


def nvme_test_pattern(seed, rel_block, word):
    """hv_ahci_nvme_pattern(): the W0 gate's 64-bit word `word` (0..511) of partition block
    `rel_block`, to check blocks from Linux after the carrier-closed reset."""
    m = (1 << 64) - 1
    z = seed ^ (rel_block * 0x9E3779B97F4A7C15 & m) ^ (word << 32 | word)
    z = (z + 0x9E3779B97F4A7C15) & m
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & m
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & m
    return z ^ (z >> 31)


# ---- D4: usb-drd1 (and drd3) xHCI passthrough (src/hv/windows/hv_usb.h) ---------------------
#
# The carrier passes only the xHCI registers through, publishes AIC 1692 as SPI 995 and gives
# the controller a DART identity map of guest RAM.  These values must agree with the resident
# (CAPS2 bit 1, P_HV_WINDOWS_USB) and with Mu's J804Windows.h: the FD marker at 0x120 and the
# 40-byte /chosen/aura,windows-usb-v1 handshake, without which Mu's J804XhciAcpiDxe installs no
# SSDT J804XHC1 (\_SB.XHC1) and Windows never sees the controller.
CONFIG_T8152_USB = 0x100000                 # hv_windows_configure BIT(20)
USB_OP_ATTACH, USB_OP_STATUS, USB_OP_DETACH = 1, 2, 3
USB_STATUS = {"attached": 0, "usbsts": 1, "portsc1": 2, "portsc2": 3, "irqs": 4,
              "dart0_exc": 5, "dart1_exc": 6, "gctl": 7, "unowned": 8, "storm": 9}
# Port-independent STATUS indices: the DART identity window of the live attach (2**64 - 1 when
# nothing is attached).  Read once after ATTACH for the handshake, not at exit.
USB_STATUS_DMA_BASE, USB_STATUS_DMA_TOP = 10, 11
USB_ERRORS = {-1: "not configured, not J804, no guest RAM, the guest already started or an "
                  "earlier ATTACH this session",
              -2: "bad port mask (drd0 or an unknown port)",
              -3: "the port is not in host mode as aura's j804_usb_prep leaves it",
              -4: "the ADT does not describe the expected controller, line or DARTs",
              -5: "the DART is protected, live or not the Gen3 USB DART",
              -6: "the xHCI is running, not ready, or outside its 0x8000 window",
              -7: "the DART tables do not fit or failed their self check",
              -8: "programming the DART or stage 2 failed (torn down again)"}
USB_PORTS = {"drd1": 1, "drd3": 3}
USB_PORT_BIT = {1: 0x2, 3: 0x8}
USB_XHCI = {1: 0x40A430000, 3: 0x412430000}
USB_XHCI_SIZE = 0x8000
USB_GSIV = {1: 995, 3: 997}
USB_FD_MARKER = {1: (0x120, b"J804USB1"), 3: (0x130, b"J804USB3")}
USB_CHOICES = ("off", "drd1", "drd1+drd3", "drd3")
USB_PROPERTY = "aura,windows-usb"          # diagnostic: the port mask asked for
USB_DISABLED_PROPERTY = "aura,windows-usb-disabled"
# Mu J804Windows.h J804_USB_ADT_PROPERTY / _SIZE / J804_USB_PORT_DRD1 (layout below).
USB_HANDSHAKE_PROPERTY = "aura,windows-usb-v1"
USB_HANDSHAKE_SIZE = 40
USB_HANDSHAKE_FORMAT = "<IIQQQQ"   # mask, GSIV, xHCI base, xHCI size, DMA base, DMA top
USB_DMA_ALIGN = 0x4000
J804_BOARD_ID = 0x22


def parse_windows_usb(value):
    """--windows-usb: "off" (or "disabled") -> (), else the sorted port numbers.  usb-drd0 is the
    proxy's own link and is refused in every spelling."""
    require(isinstance(value, str), "--windows-usb takes off, drd1, drd3 or drd1+drd3")
    text = value.strip().lower()
    if text in ("off", "disabled", "none", ""):
        return ()
    ports = []
    for part in re.split(r"[+,\s]+", text):
        name = re.sub(r"^usb-", "", part)
        if re.fullmatch(r"(?:usb|drd|port)?-?(?:0x)?0+", name):
            raise ValueError("usb-drd0 is the proxy's CDC link to this Mac: it is never passed "
                             "through (--windows-usb takes drd1 and/or drd3)")
        require(name in USB_PORTS, f"--windows-usb: unknown port {part!r} (off, drd1, drd3, "
                "drd1+drd3)")
        ports.append(USB_PORTS[name])
    require(len(set(ports)) == len(ports), "--windows-usb names a port twice")
    return tuple(sorted(ports))


def usb_port_mask(ports):
    mask = 0
    for port in ports:
        mask |= USB_PORT_BIT[port]
    return mask


def usb_spelling(ports):
    return "+".join(f"drd{p}" for p in ports) if ports else "disabled"


def fd_usb_markers(fd):
    """{port: (xHCI base, GSIV)} for every D4 marker in the FD (16 bytes each: magic, u32
    base >> 12, u32 GSIV); empty for an FD without USB."""
    found = {}
    for port, (offset, magic) in USB_FD_MARKER.items():
        block = bytes(fd[offset:offset + 16])
        if len(block) == 16 and block[:8] == magic:
            base, gsiv = struct.unpack_from("<II", block, 8)
            found[port] = (base << 12, gsiv)
    return found


def validate_usb_request(ports, chip, board, caps2, fd):
    """Before anything is uploaded: the chip and board, the resident's CAPS2 bit and the FD's
    XHC1/XHC2 markers must all agree with --windows-usb, in both directions."""
    markers = fd_usb_markers(fd)
    for port, (base, gsiv) in markers.items():
        require(port in ports, f"this FD describes usb-drd{port} to Windows (marker "
                f"{USB_FD_MARKER[port][1].decode()} at {USB_FD_MARKER[port][0]:#x}) but "
                f"--windows-usb does not pass it through: Windows would touch a denied page. "
                f"Pass --windows-usb {usb_spelling(tuple(sorted(markers)))} or use an FD built "
                f"without J804_WINDOWS_USB")
        require((base, gsiv) == (USB_XHCI[port], USB_GSIV[port]),
                f"the FD's usb-drd{port} marker {base:#x}/{gsiv} differs from the carrier's "
                f"{USB_XHCI[port]:#x}/{USB_GSIV[port]}")
    if not ports:
        return
    require(chip == T8152_CHIP, "--windows-usb is a T8152 (J804) option")
    require(board == J804_BOARD_ID, f"--windows-usb needs the J804 board (0x22), not {board:#x}")
    require(isinstance(caps2, int) and caps2 >> 32 == CAPS2_MAGIC >> 32 and caps2 & CAPS2_USB,
            "the resident has no USB passthrough (P_HV_WINDOWS_CAPS2 bit 1): rebuild the "
            "carrier at or after the D4 commit")
    for port in ports:
        require(port in markers, f"--windows-usb drd{port}: the FD has no "
                f"{USB_FD_MARKER[port][1].decode()} marker at {USB_FD_MARKER[port][0]:#x}, so "
                f"Windows has no XHC{1 if port == 1 else 2} to bind: build Mu with "
                f"J804_WINDOWS_USB=TRUE (out/j804-windows-usb)")


def usb_handshake(ports, dma_base, dma_top, guest_ram, ahci_plan=None):
    """/chosen/aura,windows-usb-v1 for Mu's J804XhciAcpiDxe, written only after ATTACH returned
    0.  dma_base/dma_top are the window the resident's DART actually maps (STATUS 10/11); they
    must equal the guest RAM window the launcher configured, be 16 KiB aligned, non-empty, clear
    of every enabled xHCI window and of the AHCI store.  Mu re-checks all of it and fails closed."""
    ports_tuple = tuple(sorted(ports))
    require(ports_tuple in ((1,), (3,), (1, 3)),
            f"Mu's v1 USB handshake supports drd1, drd3, or drd1+drd3; got "
            f"--windows-usb {usb_spelling(ports_tuple)}")
    for name, value in (("base", dma_base), ("top", dma_top)):
        require(isinstance(value, int) and 0 <= value < 1 << 64 and value != (1 << 64) - 1,
                f"the resident reported no DART window {name} ({value!r}): nothing is attached")
        require(value % USB_DMA_ALIGN == 0, f"the DART window {name} {value:#x} is not 16 KiB "
                "aligned")
    require(dma_base < dma_top, f"the DART window [{dma_base:#x}, {dma_top:#x}) is empty")
    require((dma_base, dma_top) == tuple(guest_ram),
            f"the resident's DART window [{dma_base:#x}, {dma_top:#x}) is not the guest RAM "
            f"window [{guest_ram[0]:#x}, {guest_ram[1]:#x}) the launcher configured")
    size = USB_XHCI_SIZE
    for port in ports_tuple:
        xhci_p = USB_XHCI[port]
        require(dma_top <= xhci_p or xhci_p + size <= dma_base,
                f"the DART window overlaps the usb-drd{port} xHCI registers")
    if ahci_plan is not None:
        store = (ahci_plan.store_base, ahci_plan.window_top)
        require(dma_top <= store[0] or store[1] <= dma_base,
                f"the DART window [{dma_base:#x}, {dma_top:#x}) reaches the AHCI store "
                f"[{store[0]:#x}, {store[1]:#x}): the store must never be DMA-reachable")
    primary = 1 if 1 in ports_tuple else 3
    value = struct.pack(USB_HANDSHAKE_FORMAT, usb_port_mask(ports_tuple), USB_GSIV[primary],
                        USB_XHCI[primary], size, dma_base, dma_top)
    assert len(value) == USB_HANDSHAKE_SIZE
    return value


def describe_usb_attach(result):
    """P_HV_WINDOWS_USB ATTACH's answer as text (0 is success)."""
    value = result - (1 << 64) if result >= 1 << 63 else result
    return "attached" if value == 0 else USB_ERRORS.get(value, f"error {value}")


# ---- G0: GPU admission and logging hooks (src/hv/windows/hv_gpu.h) ----------------------------
#
# Off by default.  "admit" runs the resident's admission port once (both firmware identities
# against the live ADT, the range table, the firmware classes, the read-only handoff page);
# "log" also puts read-as-zero / write-ignored logging hooks on the sgx window and the
# post-office page.  Neither powers the GPU, starts its firmware, passes a register through or
# publishes an interrupt.  Mu's GPU0 node is described by the handoff page, which the 16-byte
# /chosen/aura,windows-gpu-v1 handshake points at; it is written only after ADMIT returned 0.
# Contract: windows-m6/G0-CARRIER-CONTRACT.md.
#
# G1 adds "probe": after ADMIT the resident powers the GPU on (PSD, its private recipe), once per
# boot (the boot marker /chosen/memory-map/MemoryMapReserved-15 in the live ADT, which an in-place
# carrier reload keeps and a reboot clears), then forwards exactly the measured registers through
# its hooks (GPU ID words, CPU_CONTROL with RUN guarded, CPU_STATUS, the GFX post-office windows),
# maps the UAT regions RW and the DATA regions RO, and logs every guest access by offset.  The
# firmware then runs for the rest of the boot; the pool stays reserved (MemoryMapReserved-14).
#
# G2 adds "g2": "probe" plus the resident's G2 guards (op 7, between ADMIT and POWER): whole
# 128-bit mailbox messages only, init data once per firmware role, the private recipe's refused
# message types (the recovery request) never forwarded, the guest's sgx and CPU_CONTROL/STATUS
# access locked once init data went out, every message counted by kind, and an audit of the GPU
# page tables (UAT) before every message on the two application endpoints and at teardown.  No
# register is forwarded beyond G1's.  Two owner decisions are separate, explicit grants
# (--windows-gpu-g2-grant): "fw-mmio" (G2-D1) declares the firmware register windows the GPU
# firmware's page tables may map in the handoff page (class 12), "boot-control" (G2-D2) lets
# POWER do the one checked sgx boot-control step (a pmgr-child register).  Needs a G2 Mu FD (the
# G1 FD refuses a page with state bit 7, word 0xec or class-12 ranges, so GPU0 would be missing).
GPU_MODES = ("off", "admit", "log", "probe", "g2")
GPU_PROBE_MODES = ("probe", "g2")         # the modes that power the GPU and forward
GPU_OP_ADMIT, GPU_OP_HOOK, GPU_OP_STATUS = 1, 2, 3
GPU_OP_POWER, GPU_OP_PROBE, GPU_OP_STOP = 4, 5, 6
GPU_OP_G2 = 7
GPU_STATUS_STATE, GPU_STATUS_HANDOFF_IPA, GPU_STATUS_HANDOFF_SIZE = 0, 1, 2
GPU_STATUS_RANGES, GPU_STATUS_ACCESSES, GPU_STATUS_MAILBOX_GFX = 3, 4, 5
GPU_STATUS_BOOT, GPU_STATUS_FORWARDED, GPU_STATUS_DENIED = 6, 7, 8
GPU_STATUS_RUN_REFUSED, GPU_STATUS_FAULTS, GPU_STATUS_MAP_COUNT = 9, 10, 11
GPU_STATUS_MAP_DROPPED, GPU_STATUS_POWER_RECIPE = 12, 13
GPU_STATUS_G2_RECIPE, GPU_STATUS_G2, GPU_STATUS_DECLARED = 14, 15, 16
GPU_STATUS_BOOT_CONTROL = 0x48            # + 0 before, + 1 after the boot-control step
GPU_STATUS_MSG = 0x400                    # + 0x10 * (2 * role + tx) + kind
GPU_STATUS_GUARD = 0x460                  # + guard
GPU_STATUS_AUDIT = 0x480                  # + audit field
GPU_STATUS_AUDIT_FRESH = 0x4c0            # + 4 i + {0 entry, 1 descriptor, 2 kind}
GPU_STATUS_PSD_BEFORE, GPU_STATUS_PSD_AFTER, GPU_STATUS_GPU_ID, GPU_STATUS_CPU = \
    0x20, 0x28, 0x30, 0x40
GPU_STATUS_CLASS = 0x100
GPU_STATUS_MAP = 0x1000
GPU_BOOT_FOREIGN, GPU_BOOT_NO_SLOT = 1 << 31, 1 << 30
GPU_BOOT_BITS = ("claimed", "powered", "power failed", "found on", "forwarding", "ended",
                 "boot-control step done", "G2 armed", "G2 guard fired")
GPU_DISPOSITIONS = ("denied", "passed", "mediated", "refused", "fault", "locked", "blocked")
GPU_BOOT_MARKER_SLOT = "MemoryMapReserved-15"
GPU_POOL_SLOT = "MemoryMapReserved-14"
GPU_CLASSES = ("none", "sgx", "sgx-hole", "asc-ctrl", "asc", "iop-vbar", "mailbox", "fw-rw",
               "fw-ro", "fw-text", "pool", "handoff", "fw-mmio")
# G2 (hv_gpu.h, gpu_t8152_g2.h, gpu_t8152_uat.h)
GPU_G2_GRANTS = {"fw-mmio": 0x1, "boot-control": 0x2}
GPU_G2_FLAGS = ("armed", "fw-mmio declared", "boot-control granted", "boot-control done",
                "sgx locked")
GPU_G2_INIT_SHIFT = 8                     # bit 8 + role: init data forwarded to that role
GPU_MSG_KINDS = ("mgmt", "crashlog", "init-data", "init-ack", "event", "gfx-other", "post-init",
                 "doorbell", "fw-control", "ep21-other", "other-ep", "half")
GPU_GUARDS = ("second init-data refused", "refused types", "refused by the UAT audit",
              "sgx accesses locked", "mailbox halves denied")
GPU_UAT_CLASSES = ("pool", "uat", "data", "fw-mmio", "text", "dram", "mmio", "bad", "table")
GPU_AUDIT = {"audits": 0, "roots": 1, "tables": 2, "leaves": 3, "outliers": 12, "known": 13,
             "fresh": 14, "fresh_guest": 15, "capped": 16, "baseline": 17, "baseline_overflow": 18,
             "fresh_max": 19}
GPU_ERRORS = {-1: "not T8152, the policy is not armed, no guest RAM, the guest already entered, "
                  "ADMIT already ran this carrier session, or HOOK before ADMIT",
              -2: "the pool is not 32 MiB aligned inside guest RAM (nothing was spent)",
              -3: "the admission refused (firmware identity, ADT shape or layout)",
              -4: "the range table does not fit or breaks a rule",
              -5: "the stage-2 policy refused a firmware class, or a map or hook failed",
              -6: "no memory for the handoff page",
              -7: "this carrier has no GPU power recipe (built without the private file), or a "
                  "PSD block is not inside an ADT pmgr range (nothing was touched)",
              -8: "this boot's GPU firmware session is already used (boot marker), cannot be "
                  "claimed, or the GPU was found on: reboot the M6",
              -9: "a PSD power-on step failed; the GPU state is unknown: reboot the M6",
              -10: "G2: the sgx boot-control step refused the value it read or read back the "
                   "wrong one (the GPU is powered): reboot the M6",
              -11: "G2: no private G2 recipe in the resident, unknown grant bits, or a firmware "
                   "register window or the boot-control register failed its ADT check (nothing "
                   "was touched)"}
GPU_HANDSHAKE_PROPERTY = "aura,windows-gpu-v1"
GPU_HANDSHAKE_SIZE = 16
GPU_HANDSHAKE_FORMAT = "<QQ"     # handoff page IPA, handoff page size
GPU_HANDOFF_SIZE = 0x4000
GPU_POOL_ALIGN = 32 << 20


def parse_windows_gpu(value):
    """--windows-gpu: off (or disabled), admit, log, probe or g2."""
    require(isinstance(value, str), "--windows-gpu takes off, admit, log, probe or g2")
    text = value.strip().lower()
    if text in ("off", "disabled"):
        return "off"
    require(text in GPU_MODES,
            f"--windows-gpu: unknown mode {value!r} (off, admit, log, probe, g2)")
    return text


def parse_windows_gpu_g2_grant(value, mode):
    """--windows-gpu-g2-grant: "none" or a comma list of fw-mmio (G2-D1) and boot-control
    (G2-D2); only with --windows-gpu g2.  Returns the grant bits for op 7."""
    require(isinstance(value, str), "--windows-gpu-g2-grant takes none, fw-mmio, boot-control")
    names = [n.strip().lower() for n in value.split(",") if n.strip()]
    if names in ([], ["none"]):
        return 0
    require(mode == "g2", "--windows-gpu-g2-grant needs --windows-gpu g2")
    bits = 0
    for name in names:
        require(name in GPU_G2_GRANTS, f"--windows-gpu-g2-grant: unknown grant {name!r} "
                f"({', '.join(GPU_G2_GRANTS)})")
        require(not bits & GPU_G2_GRANTS[name], f"--windows-gpu-g2-grant: {name} given twice")
        bits |= GPU_G2_GRANTS[name]
    return bits


def describe_gpu_g2_grants(bits):
    names = [n for n, b in GPU_G2_GRANTS.items() if bits & b]
    return "+".join(names) if names else "none"


def validate_gpu_request(mode, chip, board, caps2, recipe=None, boot=None, g2_recipe=None):
    """Before anything is uploaded: the chip, the board and the resident's CAPS2 bit 2; for
    "probe" and "g2" also CAPS2 bit 4, the resident's power recipe (STATUS 13) and a free boot
    marker (STATUS 6), so a used boot is refused before the upload, not after hv_init(); for
    "g2" also CAPS2 bit 6 and the resident's G2 recipe (STATUS 14)."""
    if mode == "off":
        return
    require(chip == T8152_CHIP, "--windows-gpu is a T8152 (J804) option")
    require(board == J804_BOARD_ID, f"--windows-gpu needs the J804 board (0x22), not {board:#x}")
    require(isinstance(caps2, int) and caps2 >> 32 == CAPS2_MAGIC >> 32 and caps2 & CAPS2_GPU,
            "the resident has no G0 GPU admission (P_HV_WINDOWS_CAPS2 bit 2): rebuild the "
            "carrier at or after the G0 commit")
    if mode not in GPU_PROBE_MODES:
        return
    require(caps2 & CAPS2_GPU_PROBE, "the resident has no G1 GPU power-on (P_HV_WINDOWS_CAPS2 "
            "bit 4): rebuild the carrier at or after the G1 commit")
    if mode == "g2":
        require(caps2 & CAPS2_GPU_G2, "the resident has no G2 GPU guards (P_HV_WINDOWS_CAPS2 "
                "bit 6): rebuild the carrier at or after the G5b merge (gpu3 had G2 on bit 5)")
        require(g2_recipe == 1, "the resident was built without the private G2 recipe "
                "(J804_PRIVATE_DATA/gpu/carrier/g18g-j804-gpu-g2.h): --windows-gpu g2 is refused")
    require(recipe == 1, "the resident was built without the private GPU power recipe "
            "(J804_PRIVATE_DATA/aura/g18g-j804-gpu-power.h): --windows-gpu probe cannot power "
            "the GPU")
    require(boot == 0, f"this boot's GPU firmware session is already used: "
            f"{describe_gpu_boot(boot)}. Reboot the M6 before another --windows-gpu {mode}")


def describe_gpu_boot(value):
    """STATUS 6 (the boot marker) as text."""
    if not isinstance(value, int):
        return f"unknown ({value!r})"
    if value == 0:
        return "free"
    if value & GPU_BOOT_FOREIGN:
        return f"/chosen/memory-map/{GPU_BOOT_MARKER_SLOT} is set but holds no GPU marker"
    if value & GPU_BOOT_NO_SLOT:
        return f"this ADT has no /chosen/memory-map/{GPU_BOOT_MARKER_SLOT}"
    bits = [name for i, name in enumerate(GPU_BOOT_BITS) if value & (1 << i)]
    return "marker " + (", ".join(bits) if bits else f"{value:#x}")


def gpu_map_entry(addr, count, kind, first):
    """One access-map entry from STATUS 0x1000 + 4 i (+0 address, +1 count, +2 kind, +3 first)."""
    width, write, disp, cls = kind & 0xff, (kind >> 8) & 1, (kind >> 16) & 0xff, kind >> 24
    return {"addr": addr, "count": count, "bits": 8 << width, "write": bool(write),
            "disposition": GPU_DISPOSITIONS[disp] if disp < len(GPU_DISPOSITIONS) else str(disp),
            "class": GPU_CLASSES[cls] if cls < len(GPU_CLASSES) else str(cls), "first": first}


def gpu_pool(ram_base, ram_top, mib):
    """The GPU pool: the top `mib` MiB of guest RAM, 32 MiB aligned, at most half of it."""
    require(isinstance(mib, int) and mib > 0 and mib % 32 == 0,
            f"--windows-gpu-pool-mib {mib!r} must be a positive multiple of 32")
    size = mib << 20
    require(ram_top % GPU_POOL_ALIGN == 0, f"guest RAM top {ram_top:#x} is not 32 MiB aligned")
    require(size <= (ram_top - ram_base) // 2, f"a {mib} MiB pool is more than half of guest RAM "
            f"[{ram_base:#x}, {ram_top:#x})")
    return ram_top - size, size


def gpu_pool_check_layout(pool, ram_base, image_end, floor=None):
    """The pool against what the launcher loaded: everything from guest RAM base to image_end
    (ADT, trust cache, Mu FD, appended payloads, SEPFW, preoslog, boot_args) must end at or
    below the pool base, or Mu refuses the pool and the GPU0 node silently disappears.  With
    `floor` (bytes; the AHCI layout's 4 GiB), guest RAM below the pool must keep at least that."""
    pool_base, _ = pool
    require(isinstance(image_end, int) and ram_base <= image_end,
            f"the loaded image end {image_end!r} is not in guest RAM")
    require(image_end <= pool_base,
            f"the loaded image ends at {image_end:#x}, inside the GPU pool from {pool_base:#x}: "
            "use a smaller --windows-gpu-pool-mib or a smaller payload")
    if floor is not None:
        require(pool_base - ram_base >= floor,
                f"guest RAM below the GPU pool is {(pool_base - ram_base) >> 20} MiB, under the "
                f"{floor >> 20} MiB Windows floor of the AHCI layout")


def gpu_handshake(ipa, size):
    """/chosen/aura,windows-gpu-v1 for Mu's GPU0 node: where the read-only handoff page is."""
    require(isinstance(ipa, int) and 0 < ipa < (1 << 64) - 1 and ipa % GPU_HANDOFF_SIZE == 0,
            f"the resident reported no 16 KiB-aligned handoff page ({ipa!r})")
    require(size == GPU_HANDOFF_SIZE, f"the handoff page is {size!r} bytes, not 16 KiB")
    value = struct.pack(GPU_HANDSHAKE_FORMAT, ipa, size)
    assert len(value) == GPU_HANDSHAKE_SIZE
    return value


def describe_gpu(result):
    """P_HV_WINDOWS_GPU ADMIT/HOOK answer as text (0 is success)."""
    value = result - (1 << 64) if result >= 1 << 63 else result
    return "ok" if value == 0 else GPU_ERRORS.get(value, f"error {value}")
# ---- I0: Mac-fed keyboard and pointer (src/hv/windows/hv_input.h, input_model.h) -----------
#
# The carrier emulates one register page (0xF50000000, 16 KiB) and SPI 991 and parses host
# frames from the RX direction of the vUART CDC pipe.  These values must agree with the
# resident (CAPS2 bit 3, P_HV_WINDOWS_INPUT QUERY) and with Mu's J804Windows.h: the FD marker
# "J804INP1" at 0x140 and the 24-byte /chosen/aura,windows-input-v1 handshake, without which
# Mu installs no SSDT J804INP0 (\_SB.INP0, _HID NTAS2040) and Windows never sees the device.
CONFIG_T8152_INPUT = 0x200000               # hv_windows_configure BIT(21)
INPUT_OP_QUERY, INPUT_OP_ATTACH, INPUT_OP_STATUS, INPUT_OP_DETACH, INPUT_OP_PROBE = 0, 1, 2, 3, 4
INPUT_Q = {"version": 0, "base": 1, "size": 2, "intid": 3, "features": 4, "sources": 5}
INPUT_VERSION = 1
INPUT_BASE = 0xF50000000
INPUT_SIZE = 0x4000
INPUT_GSIV = 991
INPUT_FEATURES_REPORTS = 0x000F           # keyboard, absolute, relative, consumer
INPUT_FEATURES_OPTIONAL = 0x0030          # PTP (bit 4) | HAPTICS (bit 5)
INPUT_SRC = {"host": 0x1, "kbd": 0x2, "tp": 0x4}
INPUT_SRC_FEATURE_SHIFT = 16              # FEATURES bits 16-23 are the live sources
INPUT_CHOICES = ("off", "host", "host+kbd", "host+kbd+tp")
INPUT_CARRIER_SOURCES = ("host", "kbd", "tp")  # I0 host feed, I1 keyboard, I2 trackpad
INPUT_FD_MARKER_OFFSET = 0x140
INPUT_FD_MARKER = b"J804INP1"
# Mu J804Windows.h J804_INPUT_ADT_PROPERTY / _SIZE (layout below).
INPUT_HANDSHAKE_PROPERTY = "aura,windows-input-v1"
INPUT_HANDSHAKE_FORMAT = "<QIIII"         # base, size, GSIV, feature mask, version
INPUT_HANDSHAKE_SIZE = 24
INPUT_STATUS = {"frames_ok": 0, "bad_crc": 1, "bad_header": 2, "bad_payload": 3, "skipped": 4,
                "seq_gaps": 5, "watchdog": 6, "reports": 7, "high_water": 8, "mtp": 9,
                "out_ok": 10, "out_bad": 11, "hellos": 12, "bad_access": 13, "rx_bytes": 14,
                "dropped": 15, "attached": 16, "ctrl": 17, "depth": 18, "dropped_now": 19,
                "leds": 20, "line": 21, "owns_rx": 22}
# I1/I2: the MTP's STATUS indices (hv_input.h) and its reasons (mtp_bringup.h).
INPUT_STATUS_MTP = {"mtp_state": 23, "mtp_reason": 24, "mtp_kbd": 25, "mtp_tp": 26,
                    "mtp_rtkit": 27, "mtp_poll_us": 28, "mtp_errors": 29, "mtp_smc": 30,
                    "mtp_gpio": 31}
MTP_STATES = {0: "off", 1: "identity", 2: "power", 3: "dart", 4: "rtkit", 5: "scm", 6: "init",
              7: "keyboard ready", 8: "trackpad ready"}
MTP_REASONS = {0: "none", 1: "identity", 2: "area", 3: "MTP already running (reboot through iBoot)",
               4: "TTBR", 5: "TCR", 6: "DART root", 7: "stream-4 map", 8: "PMGR power",
               9: "RTKit", 10: "SCM send", 11: "SCM timeout", 12: "INIT timeout",
               13: "keyboard layout", 14: "TX ring", 15: "keyboard enable unacknowledged",
               16: "keyboard enable refused", 17: "keyboard READY", 18: "RTKit at run time",
               19: "ring", 20: "checksums", 21: "trackpad parameter page or firmware CRC",
               22: "no multi-touch INIT", 23: "multi-touch enable", 24: "SMC pcIO write",
               25: "firmware unacknowledged or refused", 26: "power method 2 step",
               27: "multi-touch READY", 28: "no multi-touch AFE function in the ADT"}
INPUT_OPT_FN_FKEYS = 0x100                # ATTACH a1 bit 8: F1-F12 without Fn
# The MTP's RUN bit and its 13 PMGR states (mtp_bringup.h), for the launch-time check.
MTP_ASC_CPU_CONTROL = 0x314600044
MTP_RUN = 0x10
MTP_PMGR_PS = 0x30828c000
MTP_PMGR_COUNT = 13
MTP_PMGR_STRIDE = 0x20


def t8152_mtp_running(read32):
    """Is the M6's MTP running (RUN set), read-only and without ever reading an unpowered ASC?

    `read32(addr)` reads one register (the proxy's).  The 13 PMGR states come first (PMGR is
    always powered): with any MTP domain off the MTP cannot be running and ASC_CPU_CONTROL is
    not read (an unpowered ASC faults); with all on it is read.  Returns (running, detail).
    Nothing is ever written."""
    states = [read32(MTP_PMGR_PS + i * MTP_PMGR_STRIDE) for i in range(MTP_PMGR_COUNT)]
    off = [i for i, v in enumerate(states) if (v >> 4) & 0xF != 0xF]
    if off:
        return False, (f"MTP domains off ({len(off)} of {MTP_PMGR_COUNT}): not started since "
                       "iBoot")
    ctrl = read32(MTP_ASC_CPU_CONTROL)
    return bool(ctrl & MTP_RUN), f"MTP domains on, ASC_CPU_CONTROL {ctrl:#x}"


T8152_MTP_RUNNING_REFUSAL = (
    "the M6's MTP is running (ASC_CPU_CONTROL RUN set): an earlier carrier session in this "
    "power cycle brought up the internal keyboard/trackpad, and the MTP keeps DMAing into that "
    "session's area through its stream-4 entries, which may be RAM this launch uses. Leave by a "
    "reboot through iBoot (the carrier's P_REBOOT: proxyclient/tools/reboot.py) and start again "
    "from the fresh proxy")
# The reserved MTP area (mtp_bringup.h): 8 MiB, 2 MiB aligned, carved off the top of the guest
# RAM window; the launcher writes the parameter page at +0 and, with the trackpad, the
# firmware payload at +0x700000 before ATTACH.
INPUT_AREA_SIZE = 0x800000
INPUT_AREA_ALIGN = 0x200000
INPUT_AREA_FW = 0x700000
INPUT_AREA_FW_SIZE = 0x20000
INPUT_PARAMS_MAGIC = b"AWMTPP01"
INPUT_PARAMS_VERSION = 1
INPUT_PARAMS_LEN = 64
INPUT_PARAMS_TAP, INPUT_PARAMS_NATURAL = 0x1, 0x2
# The trackpad firmware container (the owner's own file, lifted from their recoveryOS by
# tools/j804-mtfw.py in linux-j804; never in a repo): <IIIII magic "HIDF", version 1, header
# length, payload length, interface-byte offset>, the header, the payload.
TP_FW_MAGIC = 0x46444948
TP_FW_VERSION = 1
TP_FW_HEADER = "<IIIII"
TP_FW_DEFAULT_NAME = "firmware/tpmtfw-j804.bin"
INPUT_ERRORS = {-1: "not configured, not J804, the guest already started or an earlier ATTACH "
                    "this session",
                -2: "bad source mask, or a source this carrier does not run",
                -3: "a reserved area was given for the host source",
                -4: "the register page could not be hooked"}

# The host feed's wire protocol v1 (input_model.h): little-endian frames
#   'M' '6' type len seq:u16 payload[len] crc32:u32 (zlib, over type .. payload)
INPUT_SYNC = b"M6"
INPUT_MAX_PAYLOAD = 64
INPUT_PROTO = 1
INPUT_HELLO, INPUT_KEYS, INPUT_ABS, INPUT_REL, INPUT_CONSUMER, INPUT_KEEPALIVE, \
    INPUT_RELEASE_ALL = range(1, 8)
INPUT_MAX_KEYS = 16
INPUT_ABS_MAX = 32767
INPUT_WATCHDOG_S = 2.0                    # the carrier releases held host keys after this
INPUT_KEEPALIVE_S = 0.5                   # a feeder holding keys sends KEEPALIVE this often


def parse_windows_input(value):
    """--windows-input: "off" -> (), else the source names in order: host, host+kbd (I1, the
    M6's own keyboard) or host+kbd+tp (I2, its trackpad too).  The host feed is always in: the
    Mac-fed path stays the fallback.  Whether the resident runs them is QUERY Q_SOURCES."""
    require(isinstance(value, str), "--windows-input takes off, host, host+kbd or host+kbd+tp")
    text = value.strip().lower()
    if text in ("off", "disabled", "none", ""):
        return ()
    require(text in INPUT_CHOICES, f"--windows-input: unknown choice {value!r} "
            f"({', '.join(INPUT_CHOICES)}; the Mac-fed host source always stays on)")
    sources = tuple(text.split("+"))
    missing = [s for s in sources if s not in INPUT_CARRIER_SOURCES]
    require(not missing, f"--windows-input {text}: {'+'.join(missing)} is not in this launcher")
    return sources


def input_needs_area(sources):
    """The internal keyboard (and the trackpad with it) runs the MTP in the reserved area."""
    return "kbd" in sources


def plan_t8152_input_area(top):
    """(area base, new window top): the 8 MiB area at the top of the guest RAM window, 2 MiB
    aligned; everything else (guest RAM, the AHCI store, the GPU pool) plans below it."""
    end = top & ~(INPUT_AREA_ALIGN - 1)
    base = end - INPUT_AREA_SIZE
    require(base > 0, f"the guest RAM window top {top:#x} leaves no room for the input area")
    return base, base


def default_tp_firmware_path(environ=os.environ):
    root = environ.get("J804_PRIVATE_DATA")
    return Path(root) / TP_FW_DEFAULT_NAME if root else None


def parse_tp_firmware(blob):
    """(payload, interface-byte offset) from the owner's HIDF container.  The checks are the
    container's own (the Linux driver makes the same ones); the payload must fit the area's
    128 KiB slot."""
    head = struct.calcsize(TP_FW_HEADER)
    require(isinstance(blob, (bytes, bytearray)) and len(blob) >= head,
            "the trackpad firmware is shorter than its container header")
    magic, version, hdr_len, data_len, iface_off = struct.unpack_from(TP_FW_HEADER, blob)
    require(magic == TP_FW_MAGIC, "the trackpad firmware is not a HIDF container")
    require(version == TP_FW_VERSION, f"trackpad firmware container version {version}, not 1")
    require(head <= hdr_len <= len(blob) and hdr_len + data_len <= len(blob),
            "the trackpad firmware's header or payload length runs past the file")
    require(0 < data_len <= INPUT_AREA_FW_SIZE,
            f"the trackpad firmware payload ({data_len} bytes) does not fit 128 KiB")
    require(iface_off < data_len, "the trackpad firmware's interface offset is past its payload")
    return bytes(blob[hdr_len:hdr_len + data_len]), iface_off


@dataclass(frozen=True)
class TpOptions:
    """The trackpad's tunables (input_tp.h); the defaults are the carrier's."""
    tap: bool = True
    natural: bool = False
    gain: float = 6.0          # pointer counts per mm, slow
    accel: float = 3.0         # extra factor at accel_hi (0: none)
    accel_lo: int = 15         # mm/s
    accel_hi: int = 150        # mm/s
    scroll_mm: float = 5.0     # finger travel per wheel or pan detent
    tap_ms: int = 180
    tap_travel_mm: float = 1.5
    tap_key_quiet_ms: int = 300
    click_settle_ms: int = 40
    palm_major: int = 2200     # 0: off


def input_params(payload, iface_off, opts=TpOptions()):
    """The area's 64-byte parameter page for mtp_params_parse() (mtp_bringup.h)."""
    require(0 < len(payload) <= INPUT_AREA_FW_SIZE and 0 <= iface_off < len(payload),
            "bad trackpad firmware payload")
    gain, accel = round(opts.gain * 256), round(opts.accel * 256)
    scroll, travel = round(opts.scroll_mm * 1000), round(opts.tap_travel_mm * 1000)
    require(16 <= gain <= 0xFFFF, "--windows-input-tp-gain must be between 1/16 and 255")
    require(0 <= accel <= 0xFFFF, "--windows-input-tp-accel must be between 0 and 255")
    require(not accel or 0 <= opts.accel_lo < opts.accel_hi <= 0xFFFF,
            "the acceleration needs accel_lo < accel_hi")
    require(500 <= scroll <= 0xFFFF, "--windows-input-tp-scroll-mm must be between 0.5 and 65")
    require(0 <= opts.tap_ms <= 1000 and 0 <= travel <= 0xFFFF and
            0 <= opts.tap_key_quiet_ms <= 5000 and 0 <= opts.click_settle_ms <= 500 and
            0 <= opts.palm_major <= 0xFFFF, "a trackpad tunable is out of range")
    flags = (INPUT_PARAMS_TAP if opts.tap else 0) | (INPUT_PARAMS_NATURAL if opts.natural else 0)
    body = INPUT_PARAMS_MAGIC + struct.pack(
        "<IIIIIIIHHHHHHHHHHI", INPUT_PARAMS_VERSION, INPUT_PARAMS_LEN, INPUT_AREA_FW, len(payload),
        zlib.crc32(payload) & 0xFFFFFFFF, iface_off, flags, gain, accel, opts.accel_lo,
        opts.accel_hi, scroll, opts.tap_ms, travel, opts.tap_key_quiet_ms, opts.click_settle_ms,
        opts.palm_major, 0)
    assert len(body) == INPUT_PARAMS_LEN - 4
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)


def input_attach_mask(sources, fn_default="media"):
    """ATTACH a1: the source bits, and bit 8 for the "fkeys" Fn default (keyboard only)."""
    require(fn_default in ("media", "fkeys"), "--windows-input-fn-default is media or fkeys")
    mask = input_source_mask(sources)
    if fn_default == "fkeys":
        require("kbd" in sources, "--windows-input-fn-default fkeys needs the internal keyboard")
        mask |= INPUT_OPT_FN_FKEYS
    return mask


def check_input_sources(sources, carrier_sources):
    """QUERY Q_SOURCES must cover what is asked (an I0-only carrier answers 1, I1 3, I2 7)."""
    want = input_source_mask(sources)
    require(isinstance(carrier_sources, int) and carrier_sources & want == want,
            f"the resident runs input sources {carrier_sources:#x}, this launch asks for "
            f"{want:#x}: rebuild the carrier at or after the I1 (keyboard) / I2 (trackpad) commit")


def input_live_sources(sources, features):
    """After ATTACH: the asked sources FEATURES says are live, and those that are not."""
    live = [s for s in sources if features >> INPUT_SRC_FEATURE_SHIFT & INPUT_SRC[s]]
    return live, [s for s in sources if s not in live]


def describe_mtp_status(st):
    """STATUS 23..31 as one line (the run log's exit summary and the probe tool)."""
    state = st["mtp_state"]
    reason = st["mtp_reason"]
    failed = state & 0x80
    text = (f"MTP {'stopped at ' if failed else ''}{MTP_STATES.get(state & 0x7f, state)}"
            f"{', reason ' + MTP_REASONS.get(reason & 0xff, str(reason & 0xff)) if reason & 0xff else ''}")
    if reason >> 8 & 0xff:
        text += (f"; trackpad not up: {MTP_REASONS.get(reason >> 8 & 0xff, reason >> 8 & 0xff)} "
                 f"(step {reason >> 16 & 0xff})")
    return (f"{text}; keyboard reports {st['mtp_kbd'] & 0xffffffff} (bad {st['mtp_kbd'] >> 32}), "
            f"trackpad frames {st['mtp_tp'] & 0xffffffff} (bad {st['mtp_tp'] >> 32}), longest "
            f"service {st['mtp_poll_us']} us, ring errors {st['mtp_errors']:#x}, SMC pcIO writes "
            f"{st['mtp_smc'] & 0xffff} (failed {st['mtp_smc'] >> 16}), GPIO refused "
            f"{st['mtp_gpio']}")


def input_source_mask(sources):
    mask = 0
    for name in sources:
        mask |= INPUT_SRC[name]
    return mask


def fd_input_marker(fd):
    """(page base, GSIV) from an input FD's raw marker at 0x140 (magic, u32 base >> 12, u32
    GSIV), or None for any other FD."""
    block = bytes(fd[INPUT_FD_MARKER_OFFSET:INPUT_FD_MARKER_OFFSET + 16])
    if len(block) != 16 or block[:8] != INPUT_FD_MARKER:
        return None
    page, gsiv = struct.unpack("<II", block[8:])
    return page << 12, gsiv


def validate_input_request(sources, chip, board, caps2, fd, serial):
    """Before anything is uploaded: --windows-input against the chip, the board, the
    resident's CAPS2 bit, the FD's INP0 marker (both directions) and the serial mode."""
    marker = fd_input_marker(fd)
    if marker is not None:
        require(sources, "this FD describes the input device to Windows (marker J804INP1 at "
                "0x140) but --windows-input is off: Windows would touch an unhooked page. Pass "
                "--windows-input host or use an FD built without J804_WINDOWS_INPUT")
        require(marker == (INPUT_BASE, INPUT_GSIV), f"the FD's input marker {marker[0]:#x}/"
                f"{marker[1]} differs from the carrier's {INPUT_BASE:#x}/{INPUT_GSIV}")
    if not sources:
        return
    require(chip == T8152_CHIP, "--windows-input is a T8152 (J804) option")
    require(board == J804_BOARD_ID, f"--windows-input needs the J804 board (0x22), not "
            f"{board:#x}")
    require(isinstance(caps2, int) and caps2 >> 32 == CAPS2_MAGIC >> 32 and caps2 & CAPS2_INPUT,
            "the resident has no input device (P_HV_WINDOWS_CAPS2 bit 3): rebuild the carrier "
            "at or after the I0 commit")
    require(marker is not None, "--windows-input: the FD has no J804INP1 marker at 0x140, so "
            "Windows has no INP0 to bind: use a Mu FD built with J804_WINDOWS_INPUT=TRUE "
            "(WM6_J804_INPUT=TRUE Tools/build-j804-windows.sh in Mu j804-windows-next; "
            "out/j804-windows-next/artifacts/J804WIN_EFI.fd)")
    if "host" in sources:
        require(serial == "cdc", "--windows-input host feeds input over the vUART CDC pipe: "
                "it needs --windows-serial cdc (the default)")


def validate_input_contract(query):
    """The resident's QUERY answers must be this launcher's contract.  query(name) returns
    the value; raises ValueError with the reason."""
    expect = {"version": INPUT_VERSION, "base": INPUT_BASE, "size": INPUT_SIZE,
              "intid": INPUT_GSIV}
    for name, value in expect.items():
        got = query(name)
        require(got == value, f"resident input {name} is {got:#x}, this launcher expects "
                f"{value:#x}")
    features = query("features")
    require(features & INPUT_FEATURES_REPORTS == INPUT_FEATURES_REPORTS,
            f"resident input features {features:#x} lack the v1 reports")
    return features


def input_handshake(sources, features):
    """/chosen/aura,windows-input-v1 for Mu's J804InputAcpiDxe, written only after ATTACH
    returned 0: page base, size, GSIV, the feature mask the guest will read (report bits and
    the attached sources in bits 16-23), version 1."""
    require(sources, "no input handshake without a source")
    # The sources the resident says are live after ATTACH (bit 17 only once the keyboard is
    # READY, 18 the trackpad), never more than were asked for.
    asked = input_source_mask(sources) << INPUT_SRC_FEATURE_SHIFT
    mask = (features & (INPUT_FEATURES_REPORTS | INPUT_FEATURES_OPTIONAL)) | (features & asked)
    require(mask & INPUT_SRC["host"] << INPUT_SRC_FEATURE_SHIFT,
            "the resident's FEATURES lack the host source")
    value = struct.pack(INPUT_HANDSHAKE_FORMAT, INPUT_BASE, INPUT_SIZE, INPUT_GSIV, mask,
                        INPUT_VERSION)
    assert len(value) == INPUT_HANDSHAKE_SIZE
    return value


def describe_input_attach(result):
    """P_HV_WINDOWS_INPUT ATTACH's answer as text (0 is success)."""
    value = result - (1 << 64) if result >= 1 << 63 else result
    return "attached" if value == 0 else INPUT_ERRORS.get(value, f"error {value}")


def input_frame(kind, payload=b"", seq=0):
    """One host-feed frame (wire protocol v1)."""
    require(isinstance(payload, (bytes, bytearray)) and len(payload) <= INPUT_MAX_PAYLOAD,
            "an input frame carries at most 64 payload bytes")
    body = struct.pack("<BBH", kind, len(payload), seq & 0xFFFF) + bytes(payload)
    return INPUT_SYNC + body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)


def input_keys(modifiers, usages, seq=0):
    """KEYS: the full host keyboard state (modifier bits for usages 0xE0-0xE7, up to 16
    Keyboard-page usages 0x04-0x9F)."""
    usages = list(usages)
    require(0 <= modifiers <= 0xFF, "modifiers are one byte")
    require(len(usages) <= INPUT_MAX_KEYS, "at most 16 keys at once")
    require(all(0x04 <= u <= 0x9F for u in usages), "key usages are 0x04..0x9F")
    return input_frame(INPUT_KEYS, bytes([modifiers, len(usages), *usages]), seq)


def input_abs(buttons, x, y, wheel=0, pan=0, seq=0):
    require(0 <= buttons <= 0x1F and 0 <= x <= INPUT_ABS_MAX and 0 <= y <= INPUT_ABS_MAX and
            -127 <= wheel <= 127 and -127 <= pan <= 127, "ABS out of range")
    return input_frame(INPUT_ABS, struct.pack("<BHHbb", buttons, x, y, wheel, pan), seq)


def input_rel(buttons, dx, dy, wheel=0, pan=0, seq=0):
    require(0 <= buttons <= 0x1F and -32767 <= dx <= 32767 and -32767 <= dy <= 32767 and
            -127 <= wheel <= 127 and -127 <= pan <= 127, "REL out of range")
    return input_frame(INPUT_REL, struct.pack("<Bhhbb", buttons, dx, dy, wheel, pan), seq)


def input_consumer(usage, seq=0):
    require(0 <= usage <= 0x3FF, "consumer usages are 0..0x3FF")
    return input_frame(INPUT_CONSUMER, struct.pack("<H", usage), seq)


def input_hello(seq=0):
    return input_frame(INPUT_HELLO, struct.pack("<HH", INPUT_PROTO, 0), seq)


# ---- G6-S: the scanout service (src/hv/windows/hv_scanout.h, scanout_model.h) ---------------
#
# A register page (0xF60000000, 16 KiB) and SPI 992 for the WDDM driver: a virtual vblank at the
# panel rate from the system counter and FLIP, which copies a guest buffer into the iBoot
# scanout (the DCP is never touched).  The page needs the BGRA shadow.  Values must agree with
# the resident (CAPS2 bit 7, P_HV_WINDOWS_SCANOUT QUERY) and with Mu's J804Windows.h: the FD
# marker "J804SCN1" at 0x150 and the 32-byte /chosen/aura,windows-scanout-v1 handshake, without
# which Mu leaves the page and the SPI out of GPU0's resources.
CONFIG_T8152_SCANOUT = 0x400000             # hv_windows_configure BIT(22)
SCANOUT_OP_QUERY, SCANOUT_OP_ATTACH, SCANOUT_OP_STATUS, SCANOUT_OP_DETACH = 0, 1, 2, 3
SCANOUT_Q = {"version": 0, "base": 1, "size": 2, "intid": 3, "features": 4, "refresh": 5}
SCANOUT_S = {"attached": 16, "ctrl": 17, "line": 18, "vblank_count": 19, "done_cookie": 20,
             "owns_panel": 21, "geometry": 22}
SCANOUT_STATS = {"vblanks": 0, "submitted": 1, "done": 2, "refused": 3, "busy": 4, "late": 5,
                 "rows": 6, "retired": 7, "bad_access": 8, "missed": 9, "stale_bands": 10}
SCANOUT_VERSION = 1
SCANOUT_BASE = 0xF60000000
SCANOUT_SIZE = 0x4000
SCANOUT_GSIV = 992
SCANOUT_FEATURES = 0x1F                   # timer vblank, copy flip, BGRA, A2R10G10B10, rect
SCANOUT_MIN_MHZ, SCANOUT_MAX_MHZ, SCANOUT_DEFAULT_MHZ = 1000, 240000, 60000
SCANOUT_FD_MARKER_OFFSET = 0x150
SCANOUT_FD_MARKER = b"J804SCN1"
# Mu J804Windows.h J804_SCANOUT_ADT_PROPERTY / _SIZE.
SCANOUT_HANDSHAKE_PROPERTY = "aura,windows-scanout-v1"
SCANOUT_HANDSHAKE_FORMAT = "<QIIIII4x"    # base, size, GSIV, features, refresh mHz, version
SCANOUT_HANDSHAKE_SIZE = 32
# The page's registers (scanout_model.h), for tools that read it from the host side.
SCANOUT_REGS = {"ID": 0x000, "VERSION_REG": 0x004, "FEATURES": 0x008, "CTRL": 0x00C,
                "STATUS": 0x010, "WIDTH": 0x014, "HEIGHT": 0x018, "PANEL_FORMAT": 0x01C,
                "REFRESH_MHZ": 0x020, "PERIOD_TICKS": 0x024, "SHADOW_LO": 0x028,
                "SHADOW_HI": 0x02C, "SHADOW_STRIDE": 0x030, "COUNTER_HZ": 0x034,
                "VBLANK_COUNT_LO": 0x038, "VBLANK_COUNT_HI": 0x03C, "VBLANK_TIME_LO": 0x040,
                "VBLANK_TIME_HI": 0x044, "FLIP_ADDR_LO": 0x080, "FLIP_ADDR_HI": 0x084,
                "FLIP_STRIDE": 0x088, "FLIP_FORMAT": 0x08C, "FLIP_RECT_TL": 0x090,
                "FLIP_RECT_BR": 0x094, "FLIP_SUBMIT": 0x098, "FLIP_ERROR": 0x09C,
                "PENDING_COOKIE": 0x0A0, "ACTIVE_COOKIE": 0x0A4, "DONE_COOKIE": 0x0A8,
                "ERROR_COOKIE": 0x0AC, "DONE_VBLANK_LO": 0x0B0, "DONE_VBLANK_HI": 0x0B4,
                "STATS": 0x100, "REG_END": 0x200}
SCANOUT_ERRORS = {-1: "not configured, not J804, the guest already started or an earlier ATTACH "
                      "this session", -2: "refresh outside 1..240 Hz",
                  -4: "the page could not be hooked"}


def parse_scanout_flag(value):
    """--windows-scanout: off, on (60 Hz), a rate in Hz (60, 120) or in mHz (59940).  Returns
    the refresh in mHz, 0 for off."""
    require(isinstance(value, str) and value, "--windows-scanout takes off, on, Hz or mHz")
    if value in ("off", "disabled"):
        return 0
    if value == "on":
        return SCANOUT_DEFAULT_MHZ
    require(value.isdigit(), f"--windows-scanout {value!r}: off, on, a rate in Hz or mHz")
    n = int(value)
    mhz = n * 1000 if n <= SCANOUT_MAX_MHZ // 1000 else n
    require(SCANOUT_MIN_MHZ <= mhz <= SCANOUT_MAX_MHZ and n,
            f"--windows-scanout {value}: the refresh must be 1..240 Hz")
    return mhz


def scanout_fd_marker_bytes():
    """The 16-byte FD marker a scanout build carries at 0x150 (Mu's FDF writes the same)."""
    return SCANOUT_FD_MARKER + struct.pack("<II", SCANOUT_BASE >> 12, SCANOUT_GSIV)


def fd_scanout_marker(fd):
    """(page base, GSIV) from a scanout FD's marker at 0x150, None for any other FD; a marker
    with other values is refused."""
    block = bytes(fd[SCANOUT_FD_MARKER_OFFSET:SCANOUT_FD_MARKER_OFFSET + 16])
    if len(block) != 16 or block[:8] != SCANOUT_FD_MARKER:
        return None
    page, gsiv = struct.unpack("<II", block[8:])
    require((page << 12, gsiv) == (SCANOUT_BASE, SCANOUT_GSIV),
            f"the FD's scanout marker {page << 12:#x}/{gsiv} differs from the carrier's "
            f"{SCANOUT_BASE:#x}/{SCANOUT_GSIV}")
    return page << 12, gsiv


def check_scanout_request(mhz, chip, board, caps2, fd_has_marker, fb_shadow):
    """Before anything is uploaded: --windows-scanout against the chip, the board, the
    resident's CAPS2 bit 7, the FD's marker (both directions) and the BGRA shadow."""
    if fd_has_marker:
        require(mhz, "this FD gives GPU0 the scanout page (marker J804SCN1 at 0x150) but "
                "--windows-scanout is off: Windows would touch an unhooked page. Pass "
                "--windows-scanout on or use an FD built without J804_WINDOWS_SCANOUT")
    if not mhz:
        return
    require(chip == T8152_CHIP, "--windows-scanout is a T8152 (J804) option")
    require(board == J804_BOARD_ID, f"--windows-scanout needs the J804 board (0x22), not "
            f"{board:#x}")
    require(isinstance(caps2, int) and caps2 >> 32 == CAPS2_MAGIC >> 32 and
            caps2 & CAPS2_SCANOUT, "the resident has no scanout service (P_HV_WINDOWS_CAPS2 "
            "bit 7): rebuild the carrier at or after the G6-S commit")
    require(fd_has_marker, "--windows-scanout: the FD has no J804SCN1 marker at 0x150, so GPU0 "
            "has no scanout resources: use a Mu FD built with WM6_J804_SCANOUT=TRUE")
    require(fb_shadow, "--windows-scanout copies flips into the panel next to the BGRA shadow: "
            "it needs --windows-fb-shadow (the T8152 default)")


def validate_scanout_contract(query):
    """The resident's QUERY answers must be this launcher's contract."""
    want = {"version": SCANOUT_VERSION, "base": SCANOUT_BASE, "size": SCANOUT_SIZE,
            "intid": SCANOUT_GSIV, "features": SCANOUT_FEATURES}
    for name, value in want.items():
        got = query(name)
        require(got == value, f"the resident's scanout {name} is {got:#x}, this launcher "
                f"expects {value:#x}")


def scanout_handshake(mhz):
    """/chosen/aura,windows-scanout-v1 for Mu's J804GpuAcpiDxe, written only after ATTACH
    returned 0: page base, size, GSIV, FEATURES, refresh in mHz, version 1, 4 bytes zero."""
    require(SCANOUT_MIN_MHZ <= mhz <= SCANOUT_MAX_MHZ, "no scanout handshake without a rate")
    value = struct.pack(SCANOUT_HANDSHAKE_FORMAT, SCANOUT_BASE, SCANOUT_SIZE, SCANOUT_GSIV,
                        SCANOUT_FEATURES, mhz, SCANOUT_VERSION)
    assert len(value) == SCANOUT_HANDSHAKE_SIZE
    return value


def describe_scanout_attach(result):
    """P_HV_WINDOWS_SCANOUT ATTACH's answer as text (0 is success)."""
    value = result - (1 << 64) if result >= 1 << 63 else result
    return "attached" if value == 0 else SCANOUT_ERRORS.get(value, f"error {value}")


