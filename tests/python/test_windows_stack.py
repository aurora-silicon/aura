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


def test_signed_frames_and_split_debug_record():
    image = bytearray(0x4000)
    image[:2] = b'MZ'
    struct.pack_into('<I', image, 0x3c, 0x80)
    image[0x80:0x84] = b'PE\0\0'
    struct.pack_into('<H', image, 0x98, 0x20b)
    struct.pack_into('<I', image, 0xd0, len(image))
    struct.pack_into('<II', image, 0x138, 0x600, 28)
    path = b'C:\\private\\driver.pdb\0'
    struct.pack_into('<III', image, 0x60c, 2, 24 + len(path), 0xff0)
    image[0xff0:0xff4] = b'RSDS'
    image[0x1008:0x1008 + len(path)] = path
    # A cycle must stop the walk. The saved return address has a PAC.
    struct.pack_into('<QQ', image, 0x3000, BASE + 0x3000, 0xabcd800000010420)
    lines = []

    def read(pa, size):
        assert (pa & 0xfff) + size <= 4096
        return image[pa - RAM:pa - RAM + size]

    hv = SimpleNamespace(guest_base=RAM, log=lines.append, iface=SimpleNamespace(readmem=read),
                         p=SimpleNamespace(hv_translate=lambda va, *_: RAM + va - BASE),
                         u=SimpleNamespace(ba=SimpleNamespace(phys_base=RAM, mem_size=len(image))))
    ctx = SimpleNamespace(elr=BASE + 0x400, regs=[0] * 29 + [BASE + 0x3000, BASE + 0x410])
    stack.log_stack(hv, ctx)
    assert [line.split()[-1] for line in lines] == [
        'driver.pdb+0x400', 'driver.pdb+0x410', 'driver.pdb+0x420']
    assert 'private' not in ''.join(lines)


@pytest.mark.parametrize('mode', ['off', 'mmio', 'timeout', 'user', 'deadline'])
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
        return RAM - 0x4000

    def read(pa, size):
        reads.append((pa, size))
        return bytes(frame)

    hv = HV(SimpleNamespace(readmem=read), SimpleNamespace(hv_translate=translate, exit=exits.append),
            SimpleNamespace(ba=SimpleNamespace(phys_base=RAM, mem_size=0x10000)), windows=True)
    hv.guest_base = RAM
    hv.log = log.append
    hv._abort_windows_guest(START.EXCEPTION_LOWER, 0, 0x1234)
    assert exits == [EXC_RET.EXIT_GUEST]
    assert reads == [(0x1234, len(frame))]
    assert bool(translated) == (mode in ('mmio', 'timeout'))
    assert any('Guest stack' in line for line in log) == (mode not in ('off', 'user'))
