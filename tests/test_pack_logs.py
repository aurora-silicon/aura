# SPDX-License-Identifier: MIT
"""Run with python3 tests/test_pack_logs.py from the source tree."""
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import pack_logs


class TestPackLogs(unittest.TestCase):
    def test_ordinary_literals_only(self):
        raw = br'''
# 1 "debug_printf(\"file\")"
debug_printf("left" " right\n", x);
debug_printf("");
debug_printf("escaped \" and \\");
debug_printf("unsupported \x01");
debug_printf("embedded\0nul");
debug_printf("prefix" + 1);
debug_printf(variable, y);
debug_printf(L"wide");
my_debug_printf("other");
p->debug_printf("other");
obj. debug_printf("other");
char *text = "debug_printf(\"other\")";
'''
        values = [value for _, value in pack_logs.formats(raw)]
        self.assertEqual(values, [b"left right\n", b'escaped " and \\'])

    def test_size_limit(self):
        for size in (1, 143, 144, 512):
            raw = b'debug_printf("' + b'x' * size + b'")'
            self.assertEqual(len(list(pack_logs.formats(raw))), int(size < 144))

    def test_rewrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            unit = Path(tmp) / "calls.i"
            out = unit.with_suffix(".packed.i")
            table = unit.with_name("table.h")
            unit.write_bytes(b'debug_printf("z", f()); debug_printf("a"); debug_printf(p);')
            pack_logs.main(table, unit)
            self.assertIn(b'debug_printf(log_marker, 1u, f());', out.read_bytes())
            self.assertIn(b'debug_printf(log_marker, 0u);', out.read_bytes())
            self.assertIn(b'debug_printf(p);', out.read_bytes())
            self.assertEqual(out.read_bytes().count(b'f()'), 1)

    def test_variadic(self):
        # The first and last arguments straddle the AArch64 register/stack boundary.
        program = r'''
#include <stdio.h>
#include <string.h>
#include "log_print.h"

static int render(char *out, const char *fmt, ...)
{
    va_list args;
    char message[LOG_CAP];
    va_start(args, fmt);
    fmt = log_format(fmt, &args, message);
    int n = vsnprintf(out, 512, fmt, args);
    va_end(args);
    return n;
}

int main(void)
{
    char actual[512], expected[512];
    const char *fmt = "%ld %d %s %08x %d %d %d %d %d %d %d %llu";
#define ARGS -123456789L, 56, "hello", 0x465abcU, 1, 2, 3, 4, 5, 6, 7, 1ULL<<48
    int n = snprintf(expected, sizeof(expected), fmt, ARGS);
    if (render(actual, log_marker, 0u, ARGS) != n || strcmp(actual, expected))
        return 1;
    if (render(actual, fmt, ARGS) != n || strcmp(actual, expected))
        return 2;
    if (render(actual, log_marker, 2u) != 21 || strcmp(actual, "[invalid log message]"))
        return 3;
    if (render(actual, "") || actual[0])
        return 4;
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            tree = Path(tmp)
            src = tree / "src"
            src.mkdir()
            (tree / "build").mkdir()
            for header in ["log_print.h", "log_decode.h"]:
                shutil.copyfile(ROOT / "src" / header, src / header)
            msgs = [b"%ld %d %s %08x %d %d %d %d %d %d %d %llu", b"second string"]
            (tree / "build/log_table.h").write_text(pack_logs.table(msgs))
            exe = tree / "test"
            subprocess.run([os.environ.get("HOSTCC", "cc"), "-Wall", "-Wextra",
                            "-Werror", "-O2", "-I", src, "-x", "c", "-", "-o", exe],
                           input=program, text=True, check=True)
            subprocess.run([exe], check=True)


if __name__ == "__main__":
    unittest.main()
