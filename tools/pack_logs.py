# SPDX-License-Identifier: MIT
"""Pack direct, ordinary ASCII debug_printf literals in preprocessed Stage 2 C."""
from collections import Counter
import heapq
from pathlib import Path
import re
import sys

# Skip strings, character constants, member references and preprocessor lines.
# Only accept escapes whose value is independent of the execution character set.
quoted = rb'"(?:[^"\\\n]|\\.)*"'
tokens = re.compile(
    rb'^[ \t]*\#[^\n]*|'+quoted+rb"|'" + rb"(?:[^'\\\n]|\\.)*'|"
    rb'(?:(?:->|\.)\s*)?\bdebug_printf\s*\(\s*(?P<fmt>(?:'+quoted+rb'\s*)+)(?=[,)])',
    re.M)
escapes = {rb'\n': b'\n', rb'\r': b'\r', rb'\t': b'\t', rb'\"': b'"',
           rb'\\': b'\\', rb"\'": b"'", rb'\?': b'?'}


def formats(data):
    for m in tokens.finditer(data):
        if not m['fmt'] or not m[0].startswith(b'debug_printf'):
            continue
        try:
            msg = b''.join(re.sub(rb'\\.', lambda x: escapes[x[0]], s[1:-1])
                           for s in re.findall(quoted, m['fmt']))
        except KeyError:
            continue
        if 0 < len(msg) < 144 and msg.isascii() and b'\0' not in msg and b'??' not in msg:
            yield m, msg


def table(pool):
    if not pool:
        raise ValueError("No eligible Stage 2 log messages")
    # Replace frequent pairs, keeping literals 1..127 and terminator 0.
    text = '\0'.join(s.decode('ascii') for s in pool) + '\0'
    rules = []
    depth = [0] * 128
    for k in range(128, 1528):
        pairs = Counter(zip(text, text[1:]))
        for (a, b), count in pairs.most_common():
            if a != '\0' and b != '\0':
                break
        # Each phrase costs two 16-bit entries.
        if count < 5:
            break
        left, right = ord(a), ord(b)
        if left == 0 or right == 0:
            break
        depth.append(max(depth[left] + 1, depth[right]))
        rules.append((left, right))
        text = text.replace(a + b, chr(k))

    # Deterministic Huffman codes, one byte boundary per message.
    queue = [(n, sym) for sym, n in Counter(map(ord, text)).items()]
    heapq.heapify(queue)
    tree = []
    base = len(depth)
    while len(queue) > 1:
        p, a = heapq.heappop(queue)
        q, b = heapq.heappop(queue)
        heapq.heappush(queue, (p + q, base + len(tree)))
        tree.append((a, b))
    codes = {}

    def walk(node, path):
        if node < base:
            codes[node] = path
        else:
            a, b = tree[node - base]
            walk(a, path+'0')
            walk(b, path+'1')

    root = queue[0][1]
    walk(root, '')
    offsets = [0]
    stream = bytearray()
    for msg in text.split('\0')[:-1]:
        bits = ''.join(codes[ord(c)] for c in msg+'\0')
        bits += '0' * (-len(bits) % 8)
        stream.extend(int(bits[i:i+8][::-1], 2) for i in range(0, len(bits), 8))
        offsets.append(len(stream))
    if len(stream) >= 65536 or root >= 65536 or max(depth) > 16:
        raise ValueError('Stage 2 log dictionary exceeds decoder bounds')
    header = '#define LOG_CAP 144u\n'
    for name, value in [('DEPTH', max(1, max(depth))), ('COUNT', len(pool)),
                        ('ROOT', root), ('LEAVES', base)]:
        header += f'#define LOG_{name} {value}u\n'
    for name, kind, arr in [('tree', 'short', [x for ab in tree for x in ab]),
                            ('phrases', 'short', [x for ab in rules for x in ab] or [0]),
                            ('offsets', 'short', offsets), ('stream', 'char', stream)]:
        header += f'static const unsigned {kind} log_{name}[] = {{' + ','.join(map(str, arr)) + '};\n'
    return header


def main(out, *inputs):
    paths = list(map(Path, inputs))
    calls = {p: list(formats(p.read_bytes())) for p in paths}
    pool = sorted({v for row in calls.values() for m, v in row})
    ids = {msg: i for i, msg in enumerate(pool)}
    print('LOG', len(paths), 'sources,', sum(map(len, calls.values())), 'calls,',
          len(pool), 'messages', flush=True)
    header = table(pool)
    for p, row in calls.items():
        start = 0
        data = p.read_bytes()
        chunks = [b'extern char log_marker[1];\n'] if row else []
        for m, msg in row:
            chunks.append(data[start:m.start()])
            chunks.append(b'debug_printf(log_marker, %du' % ids[msg] + b'\n' * m[0].count(b'\n'))
            start = m.end()
        chunks.append(data[start:])
        p.with_suffix('.packed.i').write_bytes(b''.join(chunks))
    Path(out).write_text(header)


if __name__ == '__main__':
    main(*sys.argv[1:])
