# SPDX-License-Identifier: MIT
"""Best-effort ARM64 Windows kernel frame walk on a forwarded exception."""
import struct
import time

KERNEL = 0xffff800000000000
KERNEL_LR_BITS = (1 << 55) | (1 << 47)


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
    # Fields must fit in the optional header, not just in the bytes we
    # happened to read: first SizeOfImage, then debug directory entry 6.
    optional_size, = struct.unpack_from('<H', head, pe + 0x14)
    if optional_size < 0x3c:
        return None
    size, = struct.unpack_from('<I', head, pe + 0x50)
    if pc - base >= size:
        return None
    if optional_size < 0xa8 or struct.unpack_from('<I', head, pe + 0x84)[0] <= 6:
        return base + size, '?'
    debug, length = struct.unpack_from('<II', head, pe + 0xb8)
    if debug and debug + length <= size:
        for i in range(min(length // 28, 8)):
            entry = read(base + debug + 28 * i, 28)
            if not entry:
                break
            kind, count, rva = struct.unpack_from('<III', entry, 12)
            # A zero RVA means the record is not mapped with the image.
            if kind != 2 or count <= 24 or not rva or rva + count > size:
                continue
            record = read(base + rva, min(count, 1024))
            if record and record.startswith(b'RSDS'):
                path, end, _ = record[24:].partition(b'\0')
                if not end:  # cut off, so the last component is not the name
                    continue
                name = path.replace(b'\\', b'/').rsplit(b'/', 1)[-1]
                if name and all(32 <= c < 127 for c in name):
                    return base + size, name.decode('ascii')
    return base + size, '?'


def log_stack(hv, ctx):
    """Read frames first so symbol lookup cannot starve the walk or delay exit indefinitely."""
    # Windows also owns the RAM between phys_base and the image at guest_base.
    bottom = getattr(hv, 'phys_base', None)
    if ctx.elr < KERNEL or bottom is None:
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
            if pa < bottom or pa + n > top or time.monotonic() >= deadline:
                return None
            chunk = hv.iface.readmem(pa, n)
            if len(chunk) != n:
                return None
            data.extend(chunk)
            va += n
            size -= n
        return data

    pcs = [ctx.elr]
    frame = ctx.regs[29]
    lr = ctx.regs[30]
    # PAC may change the high bits, but bit 55 must still select the
    # upper translation range and bit 47 must be in Windows kernel space.
    if lr & KERNEL_LR_BITS == KERNEL_LR_BITS:
        pcs.append(lr | 0xffff000000000000)
    while len(pcs) < 32 and frame >= KERNEL and not frame & 7:
        pair = read(frame, 16)
        if not pair:
            break
        next_frame, lr = struct.unpack('<QQ', pair)
        if lr & KERNEL_LR_BITS != KERNEL_LR_BITS:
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
