# SPDX-License-Identifier: MIT
"""The bytes measured into PCR 1 should be stable across boot seeds."""
from fdt_harness import PRELUDE, REPO, definition, run

SETUP = r'''
#include <stdlib.h>
#define SZ_16K 16384UL
#define TPMG_LOG_SIZE (64UL << 10)
#define ATTEST_PAGE_SIZE 16384U
#define TPM_GUEST_TIS_BASE 0x250000000UL
#define TPMG_TIS_SIZE 0x5000UL
#define ALIGN_DOWN(x,n) ((x) & ~((n)-1))
#define ALIGN_UP(x,n) ALIGN_DOWN((x)+(n)-1,n)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define _base 0x800000000UL
#define _end 0x800400000UL
static struct { void *log; void *attest_bounce; u64 tis_base; } tpmg;
static u8 output[6 * SZ_16K], logbuf[TPMG_LOG_SIZE], bouncebuf[ATTEST_PAGE_SIZE], captured[sizeof(output)];
static size_t captured_size;
static int allocation;
static void *memalign(size_t align, size_t size)
{
    assert(align == SZ_16K);
    int idx = allocation++;
    if (idx == 0) {
        assert(size <= sizeof(output));
        return output;
    }
    if (idx == 1) {
        assert(size == sizeof(logbuf));
        return logbuf;
    }
    assert(idx == 2 && size == sizeof(bouncebuf));
    return bouncebuf;
}
static const char *tpmg_backend_name(void) { return "tcg-ref"; }

/* Compare the complete input to SHA-256 so a failure identifies the bytes. */
static void aura_sha256(const void *data, size_t size, u8 *digest)
{
    assert(size <= sizeof(captured));
    memcpy(captured, data, size);
    captured_size = size;
    memset(digest, 0, 32);
}
'''

MAIN = r'''
static void measure(u8 seed, u32 marker)
{
    fresh();
    node_at("/", "reserved-memory");
    node_at("/", "cpus");
    int chosen = node_at("/", "chosen");
    u8 random[64], digest[32];
    memset(random, seed, sizeof(random));
    assert(!fdt_setprop_u32(tree, chosen, "marker", marker));
    assert(!fdt_setprop(tree, chosen, "kaslr-seed", random, 8));
    assert(!fdt_setprop(tree, chosen, "rng-seed", random, sizeof(random)));
    assert(!fdt_pack(tree));
    allocation = 0;
    void *out = tpmg_prepare_dt(tree);
    assert(out && allocation == 3);
    int att = fdt_path_offset(out, "/aurora-attest");
    assert(att >= 0);
    int alen;
    const char *acomp = fdt_getprop(out, att, "compatible", &alen);
    assert(acomp && !strcmp(acomp, "aurora,monitor-attest-v1"));
    tpmg_dt_digest(out, digest);
    chosen = fdt_path_offset(out, "/chosen");
    int len;
    const void *rng = fdt_getprop(out, chosen, "rng-seed", &len);
    assert(rng && len == 64 && !memcmp(rng, random, 64));
    const void *kaslr = fdt_getprop(out, chosen, "kaslr-seed", &len);
    assert(kaslr && len == 8 && !memcmp(kaslr, random, 8));
}

int main(void)
{
    static u8 first[sizeof(output)];
    measure(1, 7);
    size_t size = captured_size;
    assert(size);
    memcpy(first, captured, size);
    measure(2, 7);
    assert(size == captured_size && !memcmp(first, captured, size));
    measure(2, 8);
    assert(size == captured_size && memcmp(first, captured, size));
    puts("stable across seeds, sensitive to chosen data");
    return 0;
}
'''


def test_tpm_guest_seed_padding(tmp_path):
    source = (REPO / "src/tpm_guest.c").read_text()
    names = ("static int tpmg_dt_reserve(", "static int tpmg_dt_psci(",
             "static int tpmg_dt_tpm(", "static int tpmg_dt_attest(",
             "static void *tpmg_prepare_dt(", "static void tpmg_dt_digest(")
    code = PRELUDE + SETUP + "".join(definition(source, sig) for sig in names) + MAIN
    run(tmp_path, "tpmg_seed", code, "stable across seeds, sensitive to chosen data")
