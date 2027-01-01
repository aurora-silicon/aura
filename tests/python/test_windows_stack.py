# SPDX-License-Identifier: MIT
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'proxyclient'))
from aura import windows_stack as stack
from aura.hv import HV
from aura.proxy import EXC_RET, START, ExcInfo


BASE = stack.KERNEL + 0x10000
RAM = 0x800000000


def debug_image(path, directories=7, optional_size=0xf0, rva=0xff0):
    image = bytearray(0x4000)
    image[:2] = b'MZ'
    struct.pack_into('<I', image, 0x3c, 0x80)
    image[0x80:0x84] = b'PE\0\0'
    struct.pack_into('<H', image, 0x94, optional_size)
    struct.pack_into('<I', image, 0x104, directories)
    struct.pack_into('<H', image, 0x98, 0x20b)
    struct.pack_into('<I', image, 0xd0, len(image))
    struct.pack_into('<II', image, 0x138, 0x600, 28)
    struct.pack_into('<III', image, 0x60c, 2, 24 + len(path), rva)
    image[0xff0:0xff4] = b'RSDS'
    image[0x1008:0x1008 + len(path)] = path
    return image


def guest(image, lines, read=None):
    return SimpleNamespace(
        phys_base=RAM, guest_base=RAM + 0x1000000, log=lines.append,
        iface=SimpleNamespace(readmem=read or (lambda pa, size: image[pa - RAM:pa - RAM + size])),
        p=SimpleNamespace(hv_translate=lambda va, *_: RAM + va - BASE),
        u=SimpleNamespace(ba=SimpleNamespace(phys_base=RAM, mem_size=len(image))))


@pytest.mark.parametrize('directories, optional_size, symbol', [
    (7, 0xf0, 'driver.pdb'),
    (6, 0xf0, '?'),
    (7, 0xa0, '?'),
])
def test_signed_frames_and_split_debug_record(directories, optional_size, symbol):
    image = debug_image(b'C:\\private\\driver.pdb\0', directories, optional_size)
    # A cycle must stop the walk. The saved return address has a PAC.
    struct.pack_into('<QQ', image, 0x3000, BASE + 0x3000, 0xabcd800000010420)
    lines = []

    def read(pa, size):
        assert (pa & 0xfff) + size <= 4096
        if symbol == '?':
            assert pa - RAM in (0, 0x3000)
        return image[pa - RAM:pa - RAM + size]

    ctx = SimpleNamespace(elr=BASE + 0x400, regs=[0] * 29 + [BASE + 0x3000, BASE + 0x410])
    stack.log_stack(guest(image, lines, read), ctx)
    assert [line.split()[-1] for line in lines] == [
        f'{symbol}+0x400', f'{symbol}+0x410', f'{symbol}+0x420']
    assert 'private' not in ''.join(lines)


@pytest.mark.parametrize('path, rva, symbol', [
    (b'C:\\' + b'd' * 300 + b'\\driver.pdb\0', 0xff0, 'driver.pdb'),
    (b'C:\\build\\driver.pdb', 0xff0, '?'),
    (b'C:\\' + b'd' * 1100 + b'\\driver.pdb\0', 0xff0, '?'),
    (b'C:\\driver.pdb\0', 0, '?'),
], ids=['long', 'unterminated', 'over-cap', 'unmapped'])
def test_pdb_name_is_whole_or_absent(path, rva, symbol):
    lines = []
    stack.log_stack(guest(debug_image(path, rva=rva), lines),
                    SimpleNamespace(elr=BASE + 0x400, regs=[0] * 31))
    assert [line.split()[-1] for line in lines] == [f'{symbol}+0x400']


def test_unmapped_debug_record_is_not_read_from_the_image_base():
    image = debug_image(b'C:\\driver.pdb\0', rva=0)
    reads = []

    def read(pa, size):
        reads.append((pa - RAM, size))
        return image[pa - RAM:pa - RAM + size]

    stack.log_stack(guest(image, [], read), SimpleNamespace(elr=BASE + 0x400, regs=[0] * 31))
    assert reads == [(0, 0x400), (0x600, 28)]


@pytest.mark.parametrize('optional_size, symbol', [(0x38, '?'), (0x3c, '?+0x400')])
def test_image_size_must_fit_in_the_optional_header(optional_size, symbol):
    lines = []
    stack.log_stack(guest(debug_image(b'C:\\driver.pdb\0', optional_size=optional_size), lines),
                    SimpleNamespace(elr=BASE + 0x400, regs=[0] * 31))
    assert [line.split()[-1] for line in lines] == [symbol]


def test_eight_byte_aligned_frame_crosses_a_page():
    image = bytearray(0x4000)
    struct.pack_into('<QQ', image, 0x2ff8, 0, BASE + 0x420)
    lines = []
    stack.log_stack(guest(image, lines), SimpleNamespace(
        elr=BASE + 0x400, regs=[0] * 29 + [BASE + 0x2ff8, 0]))
    assert [line.split()[3] for line in lines] == [hex(BASE + 0x400), hex(BASE + 0x420)]


@pytest.mark.parametrize('short', [0, 0x3000, 0x600, 0xff0, 0x1000])
def test_short_read_ends_that_probe_only(short):
    image = debug_image(b'C:\\driver.pdb\0')
    struct.pack_into('<QQ', image, 0x3000, 0, BASE + 0x420)
    lines = []

    def read(pa, size):
        return image[pa - RAM:pa - RAM + size - (pa - RAM == short)]

    stack.log_stack(guest(image, lines, read), SimpleNamespace(
        elr=BASE + 0x400, regs=[0] * 29 + [BASE + 0x3000, 0]))
    want = ['?'] * 2 if short == 0 else ['?+0x400', '?+0x420']
    if short == 0x3000:
        want = ['driver.pdb+0x400']
    assert [line.split()[-1] for line in lines] == want


@pytest.mark.parametrize('lr', [0x0000800000010420, 0x0080000000010420])
def test_non_kernel_return_addresses_are_not_sign_extended(lr):
    lines = []
    frame = BASE + 0x3000
    reads = []

    def translate(va, *_):
        reads.append(va)
        return RAM if va == frame else 0

    hv = SimpleNamespace(phys_base=RAM, log=lines.append, p=SimpleNamespace(hv_translate=translate),
                         iface=SimpleNamespace(readmem=lambda *_: struct.pack('<QQ', frame + 16, lr)),
                         u=SimpleNamespace(ba=SimpleNamespace(phys_base=RAM, mem_size=4096)))
    stack.log_stack(hv, SimpleNamespace(elr=BASE, regs=[0] * 29 + [frame, lr]))
    assert len(lines) == 1
    assert reads == [frame, BASE, stack.KERNEL]


@pytest.mark.parametrize('mode', ['off', 'mmio', 'timeout', 'user', 'deadline', 'missing-base', 'unexpected'])
def test_forwarded_exception_still_exits(monkeypatch, mode):
    monkeypatch.setenv('AURA_WINDOWS_STACK', '0' if mode == 'off' else '1')
    if mode == 'deadline':
        clock = iter([0, 3, 3])
        monkeypatch.setattr(stack, 'time', SimpleNamespace(monotonic=lambda: next(clock)))
    frame = bytearray(ExcInfo.sizeof())
    struct.pack_into('<Q', frame, 33 * 8, 0x10000 if mode == 'user' else BASE)
    exits, reads, translated, log = [], [], [], []

    def translate(va, *_):
        translated.append(va)
        if mode == 'timeout':
            raise TimeoutError('no reply')
        if mode == 'unexpected':
            raise RuntimeError('unexpected translation failure')
        return RAM - 0x4000

    def read(pa, size):
        reads.append((pa, size))
        return bytes(frame)

    hv = HV(SimpleNamespace(readmem=read), SimpleNamespace(hv_translate=translate, exit=exits.append),
            SimpleNamespace(ba=SimpleNamespace(phys_base=RAM, mem_size=0x10000)), windows=True)
    if mode != 'missing-base':
        hv.phys_base = RAM
    hv.log = log.append
    hv._abort_windows_guest(START.EXCEPTION_LOWER, 0, 0x1234)
    assert exits == [EXC_RET.EXIT_GUEST]
    assert reads == [(0x1234, len(frame))]
    assert bool(translated) == (mode in ('mmio', 'timeout', 'unexpected'))
    assert any('Guest stack' in line for line in log) == (mode not in ('off', 'user', 'missing-base'))
