/* SPDX-License-Identifier: MIT */
/*
 * Host regression test for cache range maintenance in src/memory.c:
 * - non-destructive range ops align down and cover every line including the tail
 * - zero-length ranges emit no operations
 * - ranges reaching or overflowing UINT64_MAX terminate without wrapping
 * - dc_zva_range only zeroes full 64-byte-aligned lines strictly inside [addr, addr + length)
 * - dc_civac_range preserves the Cyclone HID4 workaround toggle
 */

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint64_t u64;

#define ALIGN_DOWN(x, a)    ((x) & ~((a) - 1))
#define SYS_IMP_APL_HID4    0
#define HID4_DISABLE_DC_MVA (1ULL << 11)

struct midr_part_features {
    bool workaround_cyclone_cache;
};

static struct midr_part_features test_features;
static const struct midr_part_features *cpu_features = &test_features;

#define MAX_EVENTS 128

enum event_kind {
    EV_CACHEOP,
    EV_REG_CLR,
    EV_REG_SET,
    EV_SYSOP,
};

struct event {
    enum event_kind kind;
    const char *op;
    u64 addr;
};

static struct event events[MAX_EVENTS];
static size_t event_count;

static void reset_events(void)
{
    event_count = 0;
}

static void record_event(enum event_kind kind, const char *op, u64 addr)
{
    assert(event_count < MAX_EVENTS);
    events[event_count].kind = kind;
    events[event_count].op = op;
    events[event_count].addr = addr;
    event_count++;
}

#define cacheop(op, p)     record_event(EV_CACHEOP, (op), (u64)(p))
#define reg_clr(reg, bits) record_event(EV_REG_CLR, "hid4_clr", (u64)(bits))
#define reg_set(reg, bits) record_event(EV_REG_SET, "hid4_set", (u64)(bits))
#define sysop(op)          record_event(EV_SYSOP, (op), 0)

void ic_ivau_range(void *addr, size_t length);
void dc_ivac_range(void *addr, size_t length);
void dc_zva_range(void *addr, size_t length);
void dc_cvac_range(void *addr, size_t length);
void dc_cvau_range(void *addr, size_t length);
void dc_civac_range(void *addr, size_t length);

#include "cache_range_ops.inc"

typedef void (*cache_range_fn)(void *addr, size_t length);

struct cache_op_spec {
    const char *op;
    cache_range_fn fn;
};

static const struct cache_op_spec nondestructive_ops[] = {
    {"ic ivau", ic_ivau_range}, {"dc ivac", dc_ivac_range},   {"dc cvac", dc_cvac_range},
    {"dc cvau", dc_cvau_range}, {"dc civac", dc_civac_range},
};

static void check_nondestructive_case(const struct cache_op_spec *spec, u64 start, size_t length)
{
    reset_events();
    spec->fn((void *)(uintptr_t)start, length);

    if (length == 0) {
        assert(event_count == 0);
        return;
    }

    __uint128_t end = (__uint128_t)start + (__uint128_t)length;
    __uint128_t max_end = ((__uint128_t)1 << 64);
    if (end > max_end)
        end = max_end;
    __uint128_t last = end - 1;

    u64 expected_first = (u64)(start & ~(u64)(CACHE_LINE_SIZE - 1));
    u64 expected_last = (u64)(last & ~(u64)(CACHE_LINE_SIZE - 1));
    size_t expected_count = (size_t)((expected_last - expected_first) / CACHE_LINE_SIZE) + 1;

    assert(event_count == expected_count);
    for (size_t i = 0; i < expected_count; i++) {
        u64 expected_addr = expected_first + (u64)i * CACHE_LINE_SIZE;
        assert(events[i].kind == EV_CACHEOP);
        assert(strcmp(events[i].op, spec->op) == 0);
        assert((events[i].addr & (CACHE_LINE_SIZE - 1)) == 0);
        assert(events[i].addr == expected_addr);
    }
}

static void check_zva_case(u64 start, size_t length)
{
    reset_events();
    dc_zva_range((void *)(uintptr_t)start, length);

    if (length == 0) {
        assert(event_count == 0);
        return;
    }

    __uint128_t end = (__uint128_t)start + (__uint128_t)length;
    __uint128_t max_end = ((__uint128_t)1 << 64);
    if (end > max_end)
        end = max_end;

    /* First 64B-aligned line >= start, and last 64B-aligned line whose 64 bytes fit in [start,
     * end). */
    __uint128_t first =
        ((__uint128_t)start + (CACHE_LINE_SIZE - 1)) & ~((__uint128_t)CACHE_LINE_SIZE - 1);
    size_t expected_count = 0;
    if (first + CACHE_LINE_SIZE <= end) {
        __uint128_t last = (end - CACHE_LINE_SIZE) & ~((__uint128_t)CACHE_LINE_SIZE - 1);
        expected_count = (size_t)((last - first) / CACHE_LINE_SIZE) + 1;
    }

    assert(event_count == expected_count);
    for (size_t i = 0; i < expected_count; i++) {
        u64 line = (u64)(first + (__uint128_t)i * CACHE_LINE_SIZE);
        assert(events[i].kind == EV_CACHEOP);
        assert(strcmp(events[i].op, "dc zva") == 0);
        assert((events[i].addr & (CACHE_LINE_SIZE - 1)) == 0);
        assert(events[i].addr == line);
        /* Every byte zeroed by hardware DC ZVA must stay strictly inside [start, end). */
        assert((__uint128_t)line >= (__uint128_t)start);
        assert((__uint128_t)line + CACHE_LINE_SIZE <= end);
    }
}

static void test_nondestructive_exhaustive(void)
{
    size_t op_count = sizeof(nondestructive_ops) / sizeof(nondestructive_ops[0]);

    /* Explicit witness cases across all 5 non-destructive ops. */
    static const struct {
        u64 addr;
        size_t len;
        size_t lines;
        u64 first;
        u64 last;
    } witnesses[] = {
        {0x1030ULL, 0x20, 2, 0x1000ULL, 0x1040ULL},
        {0x1001ULL, 0x100, 5, 0x1000ULL, 0x1100ULL},
        {0x1038ULL, 16, 2, 0x1000ULL, 0x1040ULL},
        {0x1000ULL, 64, 1, 0x1000ULL, 0x1000ULL},
        {0x1000ULL, 128, 2, 0x1000ULL, 0x1040ULL},
        {0x1000ULL, 0, 0, 0, 0},
        {0ULL, 0, 0, 0, 0},
        {0ULL, 1, 1, 0ULL, 0ULL},
        {UINT64_MAX - 10ULL, 11, 1, 0xffffffffffffffc0ULL, 0xffffffffffffffc0ULL},
        {UINT64_MAX - 10ULL, 100, 1, 0xffffffffffffffc0ULL, 0xffffffffffffffc0ULL},
        {UINT64_MAX - 80ULL, 100, 2, 0xffffffffffffff80ULL, 0xffffffffffffffc0ULL},
        {UINT64_MAX, 1, 1, 0xffffffffffffffc0ULL, 0xffffffffffffffc0ULL},
        {UINT64_MAX, SIZE_MAX, 1, 0xffffffffffffffc0ULL, 0xffffffffffffffc0ULL},
        {0xffffffffffffffc0ULL, 64, 1, 0xffffffffffffffc0ULL, 0xffffffffffffffc0ULL},
        {0xffffffffffffffc0ULL, 65, 1, 0xffffffffffffffc0ULL, 0xffffffffffffffc0ULL},
        {0xffffffffffffff80ULL, 128, 2, 0xffffffffffffff80ULL, 0xffffffffffffffc0ULL},
        {0xffffffffffffffbfULL, 1, 1, 0xffffffffffffff80ULL, 0xffffffffffffff80ULL},
        {0xffffffffffffffbfULL, 2, 2, 0xffffffffffffff80ULL, 0xffffffffffffffc0ULL},
        {0xffffffffffffffc0ULL, 0, 0, 0, 0},
    };

    for (size_t k = 0; k < op_count; k++) {
        for (size_t i = 0; i < sizeof(witnesses) / sizeof(witnesses[0]); i++) {
            check_nondestructive_case(&nondestructive_ops[k], witnesses[i].addr, witnesses[i].len);
            assert(event_count == witnesses[i].lines);
            if (witnesses[i].lines > 0) {
                assert(events[0].addr == witnesses[i].first);
                assert(events[event_count - 1].addr == witnesses[i].last);
            }
        }
    }

    /* Exhaustive 8,192 16-byte-aligned cases: offsets 0x00..0xf0 (step 16) x lengths 1..512. */
    size_t sweep16_cases = 0;
    for (u64 off = 0; off < 0x100; off += 16) {
        for (size_t len = 1; len <= 512; len++) {
            for (size_t k = 0; k < op_count; k++)
                check_nondestructive_case(&nondestructive_ops[k], 0x10000ULL + off, len);
            sweep16_cases++;
        }
    }
    assert(sweep16_cases == 8192);

    /* Exhaustive byte-unaligned sweep: every offset 0..63 x lengths 0..192 (incl. 64B multiples).
     */
    for (u64 off = 0; off < CACHE_LINE_SIZE; off++) {
        for (size_t len = 0; len <= 3 * CACHE_LINE_SIZE; len++) {
            for (size_t k = 0; k < op_count; k++)
                check_nondestructive_case(&nondestructive_ops[k], 0x20000ULL + off, len);
        }
    }

    /* Near-UINT64_MAX sweep: all start addresses in the top 3 cache lines across lengths 0..256. */
    for (u64 d = 0; d < 3 * CACHE_LINE_SIZE; d++) {
        u64 start = UINT64_MAX - d;
        for (size_t len = 0; len <= 4 * CACHE_LINE_SIZE; len++) {
            check_nondestructive_case(&nondestructive_ops[0], start, len);
            check_nondestructive_case(&nondestructive_ops[4], start, len);
        }
    }
}

static void test_dc_zva_safe_contract(void)
{
    /* Explicit boundary cases: never zero bytes outside [addr, addr + length). */
    check_zva_case(0x1000ULL, 0);
    assert(event_count == 0);

    check_zva_case(0x1000ULL, 63);
    assert(event_count == 0);

    check_zva_case(0x1000ULL, 64);
    assert(event_count == 1 && events[0].addr == 0x1000ULL);

    check_zva_case(0x1000ULL, 127);
    assert(event_count == 1 && events[0].addr == 0x1000ULL);

    check_zva_case(0x1000ULL, 128);
    assert(event_count == 2 && events[0].addr == 0x1000ULL && events[1].addr == 0x1040ULL);

    check_zva_case(0x1010ULL, 0x20);
    assert(event_count == 0);

    check_zva_case(0x1010ULL, 0x6f);
    assert(event_count == 0);

    check_zva_case(0x1010ULL, 0x70);
    assert(event_count == 1 && events[0].addr == 0x1040ULL);

    check_zva_case(0x1010ULL, 0x80);
    assert(event_count == 1 && events[0].addr == 0x1040ULL);

    check_zva_case(0xffffffffffffffc0ULL, 64);
    assert(event_count == 1 && events[0].addr == 0xffffffffffffffc0ULL);

    check_zva_case(0xffffffffffffffc0ULL, 100);
    assert(event_count == 1 && events[0].addr == 0xffffffffffffffc0ULL);

    check_zva_case(0xffffffffffffffc1ULL, 100);
    assert(event_count == 0);

    check_zva_case(0xffffffffffffff81ULL, 200);
    assert(event_count == 1 && events[0].addr == 0xffffffffffffffc0ULL);

    check_zva_case(0xffffffffffffff80ULL, 128);
    assert(event_count == 2 && events[0].addr == 0xffffffffffffff80ULL &&
           events[1].addr == 0xffffffffffffffc0ULL);

    check_zva_case(UINT64_MAX - 10ULL, 11);
    assert(event_count == 0);

    check_zva_case(UINT64_MAX, SIZE_MAX);
    assert(event_count == 0);

    /* Exhaustive byte-offset x length sweep for dc_zva_range. */
    for (u64 off = 0; off < CACHE_LINE_SIZE; off++) {
        for (size_t len = 0; len <= 4 * CACHE_LINE_SIZE; len++)
            check_zva_case(0x30000ULL + off, len);
    }

    /* Near-UINT64_MAX sweep for dc_zva_range. */
    for (u64 d = 0; d < 3 * CACHE_LINE_SIZE; d++) {
        u64 start = UINT64_MAX - d;
        for (size_t len = 0; len <= 4 * CACHE_LINE_SIZE; len++)
            check_zva_case(start, len);
    }
}

static void test_cyclone_workaround(void)
{
    test_features.workaround_cyclone_cache = true;

    reset_events();
    dc_civac_range((void *)0x1030ULL, 0x20);
    assert(event_count == 6);
    assert(events[0].kind == EV_REG_CLR && events[0].addr == HID4_DISABLE_DC_MVA);
    assert(events[1].kind == EV_SYSOP && strcmp(events[1].op, "isb") == 0);
    assert(events[2].kind == EV_CACHEOP && strcmp(events[2].op, "dc civac") == 0 &&
           events[2].addr == 0x1000ULL);
    assert(events[3].kind == EV_CACHEOP && strcmp(events[3].op, "dc civac") == 0 &&
           events[3].addr == 0x1040ULL);
    assert(events[4].kind == EV_REG_SET && events[4].addr == HID4_DISABLE_DC_MVA);
    assert(events[5].kind == EV_SYSOP && strcmp(events[5].op, "isb") == 0);

    /* Zero-length dc_civac_range returns early without touching HID4. */
    reset_events();
    dc_civac_range((void *)0x1030ULL, 0);
    assert(event_count == 0);

    /* Other range ops do not toggle HID4 even when the workaround is enabled. */
    reset_events();
    dc_cvac_range((void *)0x1030ULL, 0x20);
    assert(event_count == 2);
    assert(events[0].kind == EV_CACHEOP && events[0].addr == 0x1000ULL);
    assert(events[1].kind == EV_CACHEOP && events[1].addr == 0x1040ULL);

    test_features.workaround_cyclone_cache = false;
}

int main(void)
{
    test_nondestructive_exhaustive();
    test_dc_zva_safe_contract();
    test_cyclone_workaround();
    puts("cache range host OK");
    return 0;
}
