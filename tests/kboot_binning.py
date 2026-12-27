#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Synthetic binary ADTs, no hardware or downloaded firmware required."""
import os
from pathlib import Path
from struct import pack
import subprocess
import sys
import tempfile

import libfdt

from kboot_audio_adt import Node, cstr, u32


def fixture(parts):
    bus = {'#address-cells': u32(2), '#size-cells': u32(2)}
    # Deliberately different ADT bus and DT addresses.
    io = Node('arm-io', dict(bus, ranges=pack('<QQQ', 0, 1 << 32, 1 << 32)), [
        Node(name, {'reg': b''.join(pack('<QQ', base, size) for base, size in regs)})
        for name, regs in parts.items()
    ])
    return Node('device-tree', dict(bus, compatible=cstr('test')), [io]).encode()


def run(root, nodes, parts, *, no_room=False, refuse=False):
    src = '/dts-v1/; / { #address-cells = <2>; #size-cells = <1>; ' + nodes + ' };'
    dtb = root / 'input.dtb'
    subprocess.run(['dtc', '-q', '-I', 'dts', '-O', 'dtb', '-o', dtb],
                   input=src.encode(), check=True)
    adt, out = root / 'input.adt', root / 'out.dtb'
    adt.write_bytes(fixture(parts))
    out.unlink(missing_ok=True)
    env = os.environ.copy()
    if no_room:
        env['BINNING_NO_ROOM'] = '1'
    result = subprocess.run([sys.argv[1], adt, dtb, out], env=env, timeout=10, capture_output=True)
    if no_room or refuse:
        assert result.returncode == 1 and not out.exists(), result
        return
    assert result.returncode == 0, (result.stdout, result.stderr)
    return libfdt.Fdt(out.read_bytes())


def check(dt, *, off=(), on=()):
    for path in (*off, *on):
        status = dt.getprop(dt.path_offset('/' + path), 'status', quiet=(libfdt.NOTFOUND,))
        enabled = isinstance(status, int) or status in (b'okay\0', b'ok\0')
        assert enabled == (path in on), (path, status)


MEDIA = """
    parent: parent { compatible = "apple,pmgr-pwrstate"; #power-domain-cells = <0>; };
    leaf: leaf { compatible = "apple,pmgr-pwrstate"; #power-domain-cells = <0>;
                 power-domains = <&parent>; };
    fixed: fixed { compatible = "apple,pmgr-pwrstate"; #power-domain-cells = <0>;
                   apple,always-on; };
    other { power-domains = <&parent>; };
    map0: mapper-a { compatible = "apple,test-dart"; reg = <1 0x10000 0x1000>;
                     #iommu-cells = <1>; power-domains = <&leaf>; };
    map1: mapper-b { compatible = "apple,test-dart"; reg = <1 0x20000 0x1000>;
                     #iommu-cells = <1>; };
    decoder { compatible = "apple,test-avd"; reg = <1 0x38000 0x1000>;
              iommus = <&map0 2 &map1 3>; power-domains = <&fixed>; };
"""


def media(root):
    regs = {'avd7': [(0x30000, 0x10000)], 'dart-avd7': [(0x20000, 0x1000), (0x10000, 0x1000)]}
    keep = ('parent', 'fixed', 'other')
    remove = ('decoder', 'mapper-a', 'mapper-b', 'leaf')
    check(run(root, MEDIA, regs), on=keep + remove)
    # Drop just the second DART window. A working first stream cannot substitute for it.
    missing = dict(regs, **{'dart-avd7': [(0x20000, 0x1000)]})
    check(run(root, MEDIA, missing), off=remove, on=keep)
    # A lookalike node and a range ending exactly at the device cannot establish presence.
    absent = {'avd7-fake': regs['avd7'], 'avd': [(0x30000, 0x8000)], 'dart-avd7': regs['dart-avd7']}
    check(run(root, MEDIA, absent), off=remove, on=keep)
    check(run(root, MEDIA.replace('decoder {', 'decoder { status = "disabled";'), absent),
          off=remove, on=keep)
    run(root, MEDIA, absent, no_room=True)
    for user in ('pci { iommu-map = <0 &map0 1 8>; };',
                 'other-bus { iommus = <&map0>; };'):
        check(run(root, MEDIA + user, absent), off=('decoder', 'mapper-b'),
              on=keep + ('mapper-a', 'leaf'))


def display(root):
    nodes = """
        a: mapper-a { compatible = "apple,example-dart"; #iommu-cells = <1>;
                      reg = <1 0x40000 0x1000>; };
        b: mapper-b { compatible = "apple,example-dart-gen3"; #iommu-cells = <2>;
                      reg = <1 0x50000 0x1000>; };
        screen { compatible = "apple,display-subsystem"; iommus = <&a 1 &b 2 3>; };
    """
    parts = {'disp0': [(0x60000, 0x1000)], 'dart-disp0': [(0x40000, 0x1000)],
             'dispext3': [(0x70000, 0x1000)], 'dart-dispext3': [(0x50000, 0x1000)]}
    check(run(root, nodes, parts), on=('screen', 'mapper-a', 'mapper-b'))
    del parts['disp0']
    dt = run(root, nodes, parts)
    check(dt, on=('screen', 'mapper-b'), off=('mapper-a',))
    assert dt.getprop(dt.path_offset('/screen'), 'iommus') == pack(
        '>III', dt.get_phandle(dt.path_offset('/mapper-b')), 2, 3)
    del parts['dart-dispext3']
    check(run(root, nodes, parts), off=('screen', 'mapper-a', 'mapper-b'))


def live_receiver(root):
    nodes = """
        io: mapper { compatible = "apple,example-dart"; #iommu-cells = <1>;
                     reg = <1 0x40000 0x1000>; };
        dcp { compatible = "apple,example-dcp"; iommus = <&io 0>;
              reg = <1 0x50000 0x1000>; apple,rtkit-handoff = "dcp-live-v1"; };
    """
    parts = {'dcp': [(0x50000, 0x1000)], 'disp0': [(0x60000, 0x1000)],
             'dart-dcp': [(0x40000, 0x1000)]}
    check(run(root, nodes, parts), on=('mapper', 'dcp'))
    for name in parts:
        absent = {k: v for k, v in parts.items() if k != name}
        run(root, nodes, absent, refuse=True)


def tunnel(root):
    nodes = """
        io: mapper { compatible = "apple,example-dart"; #iommu-cells = <1>;
                     reg = <1 0x40000 0x1000>; };
        box: mailbox { compatible = "apple,example-cio-mailbox"; #mbox-cells = <0>; };
        bus: usb4-pcie-tunnel0 { bridge { iommu-map = <0 &io 1 8>; }; };
        port0 { compatible = "apple,example-usb4-acio"; mboxes = <&box>;
                reg = <1 0x60000 0x1000>; apple,pcie-tunnel = <&bus>; };
        port2 { compatible = "apple,example-usb4-acio"; mboxes = <&box>;
                reg = <1 0x80000 0x1000>; apple,pcie-tunnel = <&bus>; };
    """
    shared = ('mapper', 'mailbox', 'usb4-pcie-tunnel0', 'usb4-pcie-tunnel0/bridge')
    parts = {'acio2': [(0x80000, 0x1000)], 'dart-apciec': [(0x40000, 0x1000)]}
    check(run(root, nodes, parts), on=shared + ('port2',), off=('port0',))
    del parts['dart-apciec']
    check(run(root, nodes, parts), off=shared + ('port0', 'port2'))


def report(root):
    nodes = """
        gate: service { compatible = "apple,t8152-psd"; #power-domain-cells = <0>; };
        entry: report { compatible = "apple,t6000-pmp-v2-report-entry";
                        power-domains = <&gate>; #power-domain-cells = <0>; };
        first { compatible = "apple,test-ave"; reg = <1 0x10000 0x1000>;
                power-domains = <&entry>; };
        second { compatible = "apple,test-ave"; reg = <1 0x30000 0x1000>;
                 power-domains = <&entry>; };
    """
    both = ('first', 'second')
    providers = ('report', 'service')
    for engine, addr in zip(both, (0x10000, 0x30000)):
        check(run(root, nodes, {'ave': [(addr, 0x1000)]}), on=providers + (engine,),
              off=tuple(p for p in both if p != engine))
    check(run(root, nodes, {}), off=both + providers)
    for key in ('apple,pmp-report', 'apple,pmp-report-entry'):
        user = 'output { ' + key + ' = <&entry>; };'
        check(run(root, nodes + user, {}), off=both, on=providers + ('output',))


def spi(root):
    nodes = """
        spi { compatible = "apple,example-spi"; reg = <1 0x10000 0x1000>;
              sensor { compatible = "apple,mesa-fingerprint"; };
              flash { status = "okay"; }; };
    """
    # A controller alone does not establish that a sensor is wired.
    parts = {'spi2': [(0x10000, 0x1000)]}
    check(run(root, nodes, parts), off=('spi/sensor',), on=('spi', 'spi/flash'))
    check(run(root, nodes.replace('"okay"', '"disabled"'), parts), off=('spi', 'spi/sensor'))


with tempfile.TemporaryDirectory() as tmp:
    media(Path(tmp))
    display(Path(tmp))
    spi(Path(tmp))
    live_receiver(Path(tmp))
    tunnel(Path(tmp))
    report(Path(tmp))
print('PASS: translated ranges, missing mapper, shared reports and domains, live display, SPI and PCIe tunnel')
