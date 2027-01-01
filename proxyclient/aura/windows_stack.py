# SPDX-License-Identifier: MIT
"""Best-effort ARM64 Windows kernel frame walk on a forwarded exception."""
import struct
import time

KERNEL = 0xffff800000000000


def _image(read, base, pc):
    """Return the image end and CodeView basename for a containing PE32+ image."""
    head = read(base, 0x400)
    if not head or head[:2] != b'MZ':
        return None
    pe, = struct.unpack_from('<I', head, 0x3c)
    if pe + 0xc0 > len(head) or head[pe:pe + 4] != b'PE\0\0':
        return None
    if struct.unpack_from('<H', head, pe + 0x18)[0] != 0x20b:
        return None
    size, = struct.unpack_from('<I', head, pe + 0x50)
    if pc - base >= size:
        return None
    debug, length = struct.unpack_from('<II', head, pe + 0xb8)
    if debug and debug + length <= size:
        for i in range(min(length // 28, 8)):
            entry = read(base + debug + 28 * i, 28)
            if not entry:
                break
            kind, count, rva = struct.unpack_from('<III', entry, 12)
            if kind != 2 or count <= 24 or rva + count > size:
                continue
            record = read(base + rva, min(count, 224))
            if record and record.startswith(b'RSDS'):
                name = record[24:].split(b'\0', 1)[0].replace(b'\\', b'/').rsplit(b'/', 1)[-1]
                if name and all(32 <= c < 127 for c in name):
                    return base + size, name.decode('ascii')
    return base + size, '?'


def log_stack(hv, ctx):
    """Read frames first so symbol lookup cannot starve the walk or delay exit indefinitely."""
    if ctx.elr < KERNEL:
        return
    deadline = time.monotonic() + 2
    top = hv.u.ba.phys_base + hv.u.ba.mem_size

    def read(va, size):
        # Translate each Windows page separately. Never issue a physical read to MMIO.
        if va < KERNEL or va + size > 1 << 64:
            return None
        data = bytearray()
        while size:
            if time.monotonic() >= deadline:
                return None
            n = min(size, 0x1000 - (va & 0xfff))
            pa = hv.p.hv_translate(va, False, False)
            if pa < hv.guest_base or pa + n > top or time.monotonic() >= deadline:
                return None
            data.extend(hv.iface.readmem(pa, n))
            va += n
            size -= n
        return data

    pcs = [ctx.elr]
    frame = ctx.regs[29]
    lr = ctx.regs[30]
    if lr & (1 << 47):
        pcs.append(lr | 0xffff000000000000)
    while len(pcs) < 32 and frame >= KERNEL and not frame & 15:
        pair = read(frame, 16)
        if not pair:
            break
        next_frame, lr = struct.unpack('<QQ', pair)
        # Strip the return address signature only for kernel addresses.
        if not lr & (1 << 47):
            break
        pcs.append(lr | 0xffff000000000000)
        if next_frame <= frame:
            break
        frame = next_frame

    images = []
    for depth, pc in enumerate(pcs):
        where = '?'
        for base, end, name in images:
            if base <= pc < end:
                where = f'{name}+{pc - base:#x}'
                break
        else:
            # Loaded images are 64 KiB aligned. Limit the search to 64 MiB.
            base = pc & ~0xffff
            for _ in range(1024):
                if base < KERNEL or time.monotonic() >= deadline:
                    break
                image = _image(read, base, pc)
                if image:
                    end, name = image
                    images.append((base, end, name))
                    where = f'{name}+{pc - base:#x}'
                    break
                base -= 0x10000
        hv.log(f'Guest stack {depth}: {pc:#x} {where}')
