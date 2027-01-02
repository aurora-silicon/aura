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
    u64 value = (u64)(uintptr_t)data ^ ((u64)size * 0x9e3779b97f4a7c15ULL);
    for (unsigned i = 0; i < 32; i++)
        digest[i] = (u8)(value >> ((i % 8) * 8));
}
""" + kboot[start:end] + "\n"
