#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Exercise the handoff using synthetic ADTs and the 63 distinct Beta 4 Linux trees.

Usage: python3 tests/kboot_binning_fleet.py HOST_EXECUTABLE DTB_DIR
Requires pylibfdt. No ADT dump or board-specific firmware is needed.
"""
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from struct import pack
import subprocess
import sys
import tempfile

import libfdt

from kboot_audio_adt import Node, cstr, u32

# Installer board IDs, plus the distinct firmware-specific alternatives.
BOARDS = """
j180d j274 j293 j313 j314c j314s j316c j316s j375c j375d j413 j414c j414s j415
j416c j416s j433 j434 j456 j457 j473 j474s j475c j475d j493 j504 j514s j516c
j516s j575c j604 j613 j614c j614s j615 j616c j616s j623 j624 j700 j704 j713
j714c j714s j715 j716c j716s j773g j775c j775d j804 j813 j815 j873g k114c k114s
k116c k116s
""".split()
VARIANTS = "j413-fw27 j415-fw27 j493-fw27 j613-25g83 j615-25g83".split()
MAILBOX_TYPES = ('-asc-mailbox', '-ane-mailbox', '-m3-mailbox', '-cio-mailbox',
                 '-ascwrap-v6', '-ascwrap-v8', '-ascwrap-v8-mailbox')


def walk(dt):
    # Avoid fdt_path_offset() matching "soc@..." before the exact sibling "soc".
    path = []
    node, depth = -1, -1
    while True:
        node, depth = dt.next_node(node, depth, quiet=(libfdt.NOTFOUND,))
        if node < 0 or depth < 0:
            break
        path[depth:] = [dt.get_name(node)]
        yield '/'.join(path) or '/', node


def parent(path):
    return path.rsplit('/', 1)[0] or '/'


def prop(dt, node, key):
    value = dt.getprop(node, key, quiet=(libfdt.NOTFOUND,))
    return b'' if isinstance(value, int) else value


def cells(data):
    return [int.from_bytes(data[i:i+4], 'big') for i in range(0, len(data), 4)]


def address(props, path):
    """Translate first reg through every parent, including nested NHI and other dies."""
    bus = parent(path)

    def width(p, k):
        return 4 * int.from_bytes(props[p][k], 'big')

    addr = int.from_bytes(props[path]['reg'][:width(bus, '#address-cells')], 'big')
    while bus != '/':
        outer = parent(bus)
        a = width(bus, '#address-cells')
        b = a + width(outer, '#address-cells')
        stride = b + width(bus, '#size-cells')
        ranges = props[bus]['ranges']
        for i in range(0, len(ranges), stride):
            start = int.from_bytes(ranges[i:i+a], 'big')
            if start <= addr < start + int.from_bytes(ranges[i+b:i+stride], 'big'):
                addr += int.from_bytes(ranges[i+a:i+b], 'big') - start
                break
        bus = outer
    return addr


def compatible(props):
    return props.get('compatible', b'').split(b'\0')[0].decode()


def blocks(nodes):
    for p, props in nodes.items():
        c = compatible(props)
        if c.startswith('apple,agx-'):
            yield p, 'sgx'
        elif c.endswith('-display-pipe'):
            yield p, 'dispdfr'
        elif c.endswith('-dcp-iboot'):
            yield p, 'dcpext' if cells(props['apple,dp-source'])[0] else 'dcp'
        elif b'apple,mesa-fingerprint' in props.get('compatible', b'').split(b'\0'):
            yield parent(p), 'spi'
        elif c.startswith('apple,'):
            kind = c.rsplit('-', 1)[-1]
            if kind in ('ave', 'avd', 'ane', 'isp', 'jpeg', 'prores', 'dcp', 'dcpext', 'acio'):
                yield p, 'apr' if kind == 'prores' else kind


def build_adt(nodes, engines, darts, scanouts):
    counts = Counter()
    parts = defaultdict(list)
    pipes = []
    for (kind, base), paths in engines.items():
        p = min(paths)
        i = counts[kind]
        counts[kind] += 1
        name = kind + (str(i) if i or kind in ('acio', 'dcpext', 'jpeg') else '')
        if kind == 'spi':
            name = 'spi2'
        # Exercise a gap in the numbering, independently of the order of the DT nodes.
        if kind == 'acio' and i >= 2:
            name = 'acio' + str(i + 1)
        regs = {'reg': pack('<QQ', base - (0x10 if kind == 'avd' else 0), 0x1000)}
        parts[p].append(Node(name, regs, [Node('mesa')] if kind == 'spi' else []))
        if kind in ('dcp', 'dcpext'):
            pipes.append(Node('disp' + ('ext' if kind == 'dcpext' else '') + str(i), regs))
        if kind == 'sgx':
            parts[p].append(Node('gfx-asc', regs))
    # The scanout is independent of the coprocessor. Its DART can have
    # another live user in the display subsystem when the DCP is missing.
    names = {p: 'dart-' + pipes[i].name for i, p in enumerate(sorted(scanouts))}
    for i, p in enumerate(sorted(darts)):
        name = names.get(p, f'dart-test{i}')
        parts[p].append(Node(name, {'reg': pack('<QQ', address(nodes, p), 0x1000)}))

    def make(absent, no_pipes=False):
        children = [n for p, group in parts.items() if p not in absent for n in group]
        if not no_pipes:
            children += pipes
        bus = {'#address-cells': u32(2), '#size-cells': u32(2)}
        io = Node('arm-io', dict(bus, ranges=pack('<QQQ', 0, 0, 1 << 48)), children)
        return Node('device-tree', dict(bus, compatible=cstr('test')), [io]).encode()
    return make


class Fixture:
    def __init__(self, path):
        dt = libfdt.Fdt(path.read_bytes())
        offsets = dict(walk(dt))
        nodes = {}
        for p, n in offsets.items():
            props = nodes[p] = {}
            i = dt.first_property_offset(n, quiet=(libfdt.NOTFOUND,))
            while i >= 0:
                v = dt.get_property_by_offset(i)
                props[v.name] = bytes(v)
                i = dt.next_property_offset(i, quiet=(libfdt.NOTFOUND,))
        board = path.stem.split('-')[1]
        if f'apple,{board}'.encode() not in nodes['/']['compatible'].split(b'\0'):
            raise ValueError(f'wrong board in {path.name}')
        self.devices = dict(blocks(nodes))
        if not {'ave', 'avd', 'ane', 'jpeg', 'sgx'} <= set(self.devices.values()):
            raise ValueError(f'incomplete Linux tree {path.name}')
        self.darts = {p for p, v in nodes.items() if '#iommu-cells' in v}
        # Only dedicated domain types are candidates, never whole power controllers.
        domains = {b'apple,t8103-pmgr-pwrstate', b'apple,pmgr-pwrstate', b'apple,t8152-psd',
                   b'apple,t6000-pmp-v2-report-entry', b'apple,t8140-pmp-v2-report-entry'}
        self.power = {p for p, v in nodes.items() if v.get('#power-domain-cells') == bytes(4)
                      and 'apple,always-on' not in v
                      and domains.intersection(v.get('compatible', b'').split(b'\0'))}
        self.mailboxes = {p for p, v in nodes.items()
                          if v.get('#mbox-cells') == bytes(4) and compatible(v).startswith('apple,')
                          and compatible(v).endswith(MAILBOX_TYPES)}
        # J775c has two Linux ANE nodes at the same address. Remove one ADT
        # engine and check that both Linux aliases disappear together.
        self.engines = defaultdict(set)
        for p, kind in self.devices.items():
            self.engines[kind, address(nodes, p)].add(p)
        ph = {cells(v['phandle'])[0]: p for p, v in nodes.items() if 'phandle' in v}
        self.clients = defaultdict(set)
        self.tunnels = {}
        self.report_users = defaultdict(set)
        for p, props in nodes.items():
            for key in ('apple,pmp-report', 'apple,pmp-report-entry'):
                for handle in cells(props.get(key, b'')):
                    if handle in ph:
                        self.report_users[ph[handle]].add(p)
            if 'apple,pcie-tunnel' in props:
                self.tunnels[p] = ph[cells(props['apple,pcie-tunnel'])[0]]
            for key, count in [('iommus', '#iommu-cells'), ('iommu-map', '#iommu-cells'),
                               ('power-domains', '#power-domain-cells'), ('resets', '#reset-cells'),
                               ('mboxes', '#mbox-cells')]:
                words = cells(props.get(key, b''))
                i = 0
                while i < len(words):
                    supplier = ph[words[i + (key == 'iommu-map')]]
                    self.clients[supplier].add(p)
                    i += 1 + cells(nodes[supplier][count])[0] + 2 * (key == 'iommu-map')
        # A PCIe-C mapper can be referenced by a tunnel's DMA engine and by
        # a separate PCI bridge. Omit one provider at a time, keeping the NHI.
        self.pcie_mappers = defaultdict(set)
        for router, tunnel in self.tunnels.items():
            for dart in sorted(self.darts):
                if any(p == tunnel or p.startswith(tunnel + '/') for p in self.clients[dart]):
                    self.pcie_mappers[dart].add(router)
        if set(self.tunnels) != set().union(*self.pcie_mappers.values()):
            raise ValueError(f'USB4 tunnel without a PCIe mapper in {path.name}')
        # Force the possible clients and their dependencies on, even for boards
        # where a static status would otherwise make a missing-device test pass.
        self.display = {p for p, v in nodes.items() if compatible(v).endswith('display-subsystem')}
        scanouts = {p for p in self.darts if self.clients[p] & self.display}
        # Keep the single-alias controls, and also remove whole groups. A decoder
        # can be described twice with different first registers but a common DART.
        self.groups = {kind: {p for p, k in self.devices.items() if k == kind}
                       for kind in ('ave', 'avd', 'apr', 'ane', 'acio')
                       if sum(k == kind for k, _ in self.engines) > 1}
        self.make = build_adt(nodes, self.engines, self.darts, scanouts)
        self.targets = set(self.devices) | self.darts | set(self.tunnels.values()) | self.display
        prefixes = tuple(q + '/' for q in self.targets)
        port_children = tuple(q + '/' for q in set(self.tunnels.values()) |
                              {p for p, k in self.devices.items() if k == 'acio'})
        self.targets.update(p for p in nodes if p.startswith(port_children) or
                            (p.startswith(prefixes) and ('iommus' in nodes[p] or '/fingerprint@' in p)))
        suppliers = self.power | self.mailboxes
        while True:
            prev = len(self.targets)
            self.targets.update(q for q, users in self.clients.items()
                                if q in suppliers and users & self.targets)
            if len(self.targets) == prev:
                break
        dt.resize(dt.totalsize() + 65536)
        for p, n in reversed(offsets.items()):
            if p in self.targets and 'status' in nodes[p]:
                dt.setprop_str(n, 'status', 'okay')
        dt.pack()
        self.input = dt.as_bytearray()
        self.active = {'/'}
        for p, v in nodes.items():
            enabled = v.get('status', b'okay\0') in (b'okay\0', b'ok\0')
            if p in self.targets or (enabled and parent(p) in self.active):
                self.active.add(p)
        self.controls = {p for p, v in nodes.items()
                         if ('#mbox-cells' in v or '#power-domain-cells' in v
                             or compatible(v).endswith('-spi'))
                         and p not in self.targets and p in self.active}
        self.original = {p: nodes[p].get('status', b'') for p in self.targets | self.controls}

    def expected_off(self, absent):
        retained = {t for p, t in self.tunnels.items() if p not in absent}
        off = absent | (set(self.tunnels.values()) - retained)
        prefixes = tuple(q + '/' for q in off)
        off |= {p for p in self.active if p.startswith(prefixes)}
        # Reach a fixed point on suppliers, independently of the order of the DT.
        while True:
            prev = len(off)
            for provider in self.targets & (self.power | self.darts | self.mailboxes):
                clients = self.clients[provider] & self.active
                if clients and clients <= off and (self.report_users[provider] & self.active) <= off:
                    off.add(provider)
            if len(off) == prev:
                return off & self.targets

    def run(self, host, root, absent, *, stock=False, no_pipes=False, missing=None):
        adt, dtb, output = root / 'in.adt', root / 'in.dtb', root / 'out.dtb'
        adt.write_bytes(self.make(absent if missing is None else missing, no_pipes))
        output.unlink(missing_ok=True)
        proc = subprocess.run([host, adt, dtb, output], stdout=subprocess.PIPE, timeout=30)
        if proc.returncode:
            raise RuntimeError(f"host failed ({proc.returncode}): {proc.stdout.decode(errors='replace')}")
        result = libfdt.Fdt(output.read_bytes())
        status = {p: prop(result, n, 'status') for p, n in walk(result) if p in self.original}
        if status.keys() != self.original.keys():
            raise AssertionError(f'missing Linux nodes {sorted(self.original.keys() - status.keys())}')
        if stock:
            if status != self.original:
                raise AssertionError('complete ADT changed a stock node status')
            return 0, 0, 0
        expected = self.expected_off(absent)
        actual = {p for p, s in status.items() if s == b'disabled\0'}
        if expected != actual:
            raise AssertionError(f"missing {sorted(absent)}: still on {sorted(expected - actual)}, "
                                 f"unexpectedly off {sorted(actual - expected)}")
        return len(expected & self.darts), len(expected & self.power), len(expected & self.mailboxes)


def test_variant(args):
    host, path = args
    try:
        test = Fixture(path)
        counts = Counter(test.devices.values())
        cases = [set(), *test.engines.values()]
        # When JPEG engines share a mapper it must survive either engine alone,
        # but must go away when both are missing.
        jpeg = {p for p, k in test.devices.items() if k == 'jpeg'}
        pipes = test.display | {p for p, k in test.devices.items() if k in ('dcp', 'dcpext')}
        mappers = {p for p in test.darts if test.clients[p] & jpeg}
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'in.dtb').write_bytes(path.read_bytes())
            results = [test.run(host, root, set(), stock=True)]
            (root / 'in.dtb').write_bytes(test.input)
            results.extend(test.run(host, root, absent) for absent in cases + [jpeg])
            results.extend(test.run(host, root, group) for group in test.groups.values())
            # Independent failures: remove JPEG mappers alone, or the scanout
            # pipes alone. All engines and coprocessors remain named in the ADT.
            results.append(test.run(host, root, jpeg, missing=mappers))
            results.append(test.run(host, root, pipes, missing=set(), no_pipes=True))
            for mapper, owners in test.pcie_mappers.items():
                results.append(test.run(host, root, owners, missing={mapper}))
        darts, domains, mailboxes = map(sum, zip(*results))
        detail = ' '.join(f'{k}={v}' for k, v in sorted(counts.items()))
        return path.stem, len(results), darts, domains, mailboxes, detail
    except Exception as err:
        raise RuntimeError(f'{path.stem}: {err}') from err


def main(host, directory):
    paths = []
    for board in BOARDS + VARIANTS:
        match = list(directory.glob(f't*-{board}.dtb'))
        if len(match) != 1:
            raise SystemExit(f'expected one Linux DTB for {board}, found {match}')
        paths.extend(match)
    total = 0
    with ProcessPoolExecutor(max_workers=4) as pool:
        for name, cases, darts, domains, boxes, detail in pool.map(test_variant, [(host, p) for p in paths]):
            total += cases
            print(f'{name}: {cases} cases, {darts} DARTs, {domains} power, {boxes} mailboxes, {detail}',
                  flush=True)
    print(f'PASS: {len(BOARDS)} boards, {len(paths)} DTBs, {total} cases')


if __name__ == '__main__':
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(Path(sys.argv[1]).resolve(), Path(sys.argv[2]))
