# SPDX-License-Identifier: MIT
"""Supply the production hex helper to host handoff harnesses.

The host models physical addresses, so it must not dereference them for hashing.
These handoff tests exercise layout and publication, not SHA-256 itself.
"""


def handoff_sha256_source(kboot):
    start = kboot.index("static void handoff_sha256_hex(")
    end = kboot.index("\n}", start) + len("\n}")
    return r"""
static void aura_sha256(const void *data, size_t size, u8 digest[32])
{
    (void)data;
    (void)size;
    memset(digest, 0, 32);
}
""" + kboot[start:end] + "\n"
