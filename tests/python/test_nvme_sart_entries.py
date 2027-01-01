# SPDX-License-Identifier: MIT
"""nvme_sart_entries() must not touch /arm-io/sart-ans while ANS is powered off.

When an earlier stage powered ANS off and a chainloaded stage prepares a Linux DT without
starting NVMe (nvme_initialized == false, nvme_sart_saved_cnt == 0), probing /arm-io/sart-ans
while ANS is power-gated triggers a synchronous external abort. Guard sart_init() with a PMGR
power check on ANS's die, falling back to ANS2 only when ANS is absent from the PMGR table.
"""

from pathlib import Path
import os
import subprocess

from host_compiler import host_cc


def _extract_functions(source: str) -> str:
    post_m4 = source[source.index("/* The ADT describes a post-M4 ANS"):source.index(
        "\n/* ANS is powered through its own storage gates")]
    sart_entries = source[source.index("static int nvme_ans_die(void)\n{"):source.index(
        "bool nvme_set_sart_var(")]
    return post_m4 + "\n" + sart_entries


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef unsigned long u64;

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define BIT(n) (1ULL << (n))
#define GENMASK(h, l) ((BIT((h) + 1) - 1) & ~(BIT(l) - 1))
#define FIELD_GET(mask, value) (((value) & (mask)) >> __builtin_ctzll(mask))
#define FIELD_PREP(mask, value) (((u64)(value) << __builtin_ctzll(mask)) & (mask))
#define PMGR_DIE_ID GENMASK(31, 28)

enum { NVME_T8103, NVME_T8132 };
struct sart_entry {
    u8 index, flags;
    u64 paddr, size;
};
typedef struct sart_dev {
    int dummy;
} sart_dev_t;

static void *adt;
static bool nvme_initialized, nvme_secure_regs, nvme_keep_running_for_linux, nvme_handed_on_live;
static int nvme_type = NVME_T8132;
static sart_dev_t *nvme_sart;
static struct sart_entry nvme_sart_saved[16];
static int nvme_sart_saved_cnt;

/* Test fixture controls */
static bool ans_node_present = true;
static bool ans_post_m4 = true;
static u32 ans_clock_gates[2];
static u32 ans_clock_gates_len = 0;
static u64 ans_reg3_base = 0;
static u64 ans_reg0_base = 0;
static int pmgr_ans_state[4] = {0, 0, 0, 0};
static int pmgr_ans2_state[4] = {-1, -1, -1, -1};
static int pmgr_queries = 0;
static int pmgr_last_die = -1;
static char pmgr_last_name[16];
static int sart_init_calls = 0;
static int sart_release_calls = 0;
static bool sart_init_forbid = false;
static sart_dev_t fake_sart;

static bool nvme_will_hand_on_live(void)
{
    return false;
}

static int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    if (ans_node_present && !strcmp(path, "/arm-io/ans"))
        return 1;
    return -1;
}

static int adt_path_offset_trace(const void *a, const char *path, int *offsets)
{
    int node = adt_path_offset(a, path);
    if (node >= 0) {
        offsets[0] = node;
        offsets[1] = 0;
    }
    return node;
}

static const void *adt_get_property(const void *a, int node, const char *name)
{
    (void)a;
    if (node == 1 && ans_post_m4 && !strcmp(name, "nvme-secure-bar"))
        return (const void *)1;
    return NULL;
}

static const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    (void)a;
    if (node == 1 && !strcmp(name, "clock-gates") && ans_clock_gates_len > 0) {
        if (len)
            *len = ans_clock_gates_len;
        return ans_clock_gates;
    }
    if (len)
        *len = 0;
    return NULL;
}

static int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)a;
    (void)path;
    (void)prop;
    if (size)
        *size = 0x10000;
    if (idx == 3 && ans_reg3_base) {
        *addr = ans_reg3_base;
        return 0;
    }
    if (idx == 0 && ans_reg0_base) {
        *addr = ans_reg0_base;
        return 0;
    }
    return -1;
}

static int pmgr_power_is_on(int die, const char *name)
{
    pmgr_queries++;
    pmgr_last_die = die;
    snprintf(pmgr_last_name, sizeof(pmgr_last_name), "%s", name);
    if (die < 0 || die >= 4)
        return -1;
    if (!strcmp(name, "ANS"))
        return pmgr_ans_state[die];
    if (!strcmp(name, "ANS2"))
        return pmgr_ans2_state[die];
    return -1;
}

static sart_dev_t *sart_init(const char *path)
{
    assert(!strcmp(path, "/arm-io/sart-ans"));
    assert(!sart_init_forbid && "sart_init called while ANS is powered off");
    sart_init_calls++;
    return &fake_sart;
}

static void sart_release(sart_dev_t *sart)
{
    assert(sart == &fake_sart);
    sart_release_calls++;
}

static int sart_get_entries(sart_dev_t *sart, struct sart_entry *entries, int max)
{
    assert(sart == &fake_sart);
    if (max < 1)
        return 0;
    entries[0] = (struct sart_entry){.index = 2, .flags = 0xff, .paddr = 0x800000000ULL, .size = 0x40000};
    return 1;
}

@CODE@

static void reset_state(void)
{
    nvme_initialized = false;
    nvme_secure_regs = false;
    nvme_keep_running_for_linux = false;
    nvme_handed_on_live = false;
    nvme_type = NVME_T8132;
    nvme_sart = NULL;
    nvme_sart_saved_cnt = 0;
    memset(nvme_sart_saved, 0, sizeof(nvme_sart_saved));

    ans_node_present = true;
    ans_post_m4 = true;
    memset(ans_clock_gates, 0, sizeof(ans_clock_gates));
    ans_clock_gates_len = 0;
    ans_reg3_base = 0;
    ans_reg0_base = 0;
    for (int i = 0; i < 4; i++) {
        pmgr_ans_state[i] = 0;
        pmgr_ans2_state[i] = -1;
    }
    pmgr_queries = 0;
    pmgr_last_die = -1;
    pmgr_last_name[0] = '\0';
    sart_init_calls = 0;
    sart_release_calls = 0;
    sart_init_forbid = false;
}

int main(void)
{
    struct sart_entry out[4];
    bool off;

    /* 1. ANS powered off on die 0: must return 0 without calling sart_init(). */
    reset_state();
    ans_clock_gates[0] = FIELD_PREP(PMGR_DIE_ID, 0) | 0x42;
    ans_clock_gates_len = sizeof(u32);
    pmgr_ans_state[0] = 0;
    sart_init_forbid = true;
    off = true;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 0);
    assert(!off);
    assert(pmgr_queries == 1 && pmgr_last_die == 0 && !strcmp(pmgr_last_name, "ANS"));
    assert(sart_init_calls == 0 && sart_release_calls == 0);

    /* 2. ANS powered off must NOT fall back to ANS2 even if ANS2 is on. */
    reset_state();
    ans_clock_gates[0] = FIELD_PREP(PMGR_DIE_ID, 0) | 0x42;
    ans_clock_gates_len = sizeof(u32);
    pmgr_ans_state[0] = 0;
    pmgr_ans2_state[0] = 1;
    sart_init_forbid = true;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 0);
    assert(pmgr_queries == 1 && !strcmp(pmgr_last_name, "ANS"));
    assert(sart_init_calls == 0);

    /* 3. ANS absent from PMGR (-1) and ANS2 also absent (-1): fail closed. */
    reset_state();
    pmgr_ans_state[0] = -1;
    pmgr_ans2_state[0] = -1;
    sart_init_forbid = true;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 0);
    assert(pmgr_queries == 2 && !strcmp(pmgr_last_name, "ANS2"));
    assert(sart_init_calls == 0);

    /* 4. ANS powered on on die 0: probes sart-ans and returns entries. */
    reset_state();
    ans_clock_gates[0] = FIELD_PREP(PMGR_DIE_ID, 0) | 0x42;
    ans_clock_gates_len = sizeof(u32);
    pmgr_ans_state[0] = 1;
    off = true;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 1);
    assert(!off);
    assert(out[0].index == 2 && out[0].paddr == 0x800000000ULL && out[0].size == 0x40000);
    assert(pmgr_queries == 1 && pmgr_last_die == 0);
    assert(sart_init_calls == 1 && sart_release_calls == 1);

    /* 5. ANS absent (-1) but ANS2 powered on (1): falls back to ANS2 and probes sart-ans. */
    reset_state();
    ans_clock_gates[0] = FIELD_PREP(PMGR_DIE_ID, 0) | 0x42;
    ans_clock_gates_len = sizeof(u32);
    pmgr_ans_state[0] = -1;
    pmgr_ans2_state[0] = 1;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 1);
    assert(pmgr_queries == 2 && !strcmp(pmgr_last_name, "ANS2"));
    assert(sart_init_calls == 1 && sart_release_calls == 1);

    /* 6. Multi-die resolution via clock-gates: die 0 on, die 1 off -> must NOT probe sart-ans. */
    reset_state();
    ans_clock_gates[0] = FIELD_PREP(PMGR_DIE_ID, 1) | 0x42;
    ans_clock_gates[1] = FIELD_PREP(PMGR_DIE_ID, 0) | 0x99;
    ans_clock_gates_len = 2 * sizeof(u32);
    pmgr_ans_state[0] = 1;
    pmgr_ans_state[1] = 0;
    sart_init_forbid = true;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 0);
    assert(pmgr_queries == 1 && pmgr_last_die == 1);
    assert(sart_init_calls == 0);

    /* 7. Multi-die resolution via clock-gates: die 0 off, die 1 on -> probes sart-ans. */
    reset_state();
    ans_clock_gates[0] = FIELD_PREP(PMGR_DIE_ID, 1) | 0x42;
    ans_clock_gates_len = sizeof(u32);
    pmgr_ans_state[0] = 0;
    pmgr_ans_state[1] = 1;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 1);
    assert(pmgr_queries == 1 && pmgr_last_die == 1);
    assert(sart_init_calls == 1 && sart_release_calls == 1);

    /* 8. Fallback die resolution via reg[3] when clock-gates is absent: die 1 off. */
    reset_state();
    ans_reg3_base = (1ULL << 37) | 0x485cc0000ULL;
    pmgr_ans_state[0] = 1;
    pmgr_ans_state[1] = 0;
    sart_init_forbid = true;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 0);
    assert(pmgr_queries == 1 && pmgr_last_die == 1);
    assert(sart_init_calls == 0);

    /* 9. Saved SART entries from an earlier power-off are still returned when ANS is off. */
    reset_state();
    nvme_sart_saved[0] = (struct sart_entry){.index = 1, .flags = 0xff, .paddr = 0x900000000ULL, .size = 0x10000};
    nvme_sart_saved_cnt = 1;
    pmgr_ans_state[0] = 0;
    sart_init_forbid = true;
    off = false;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 1);
    assert(off);
    assert(out[0].paddr == 0x900000000ULL);
    assert(pmgr_queries == 0 && sart_init_calls == 0);

    /* 10. Pre-M4 (nvme_post_m4() == false): returns 0 without querying PMGR or SART. */
    reset_state();
    ans_post_m4 = false;
    pmgr_ans_state[0] = 1;
    sart_init_forbid = true;
    assert(nvme_sart_entries(out, ARRAY_SIZE(out), &off) == 0);
    assert(pmgr_queries == 0 && sart_init_calls == 0);

    return 0;
}
'''


def test_nvme_sart_entries_ans_power_guard(tmp_path):
    source = Path(
        os.environ.get("NVME_SOURCE", Path(__file__).resolve().parents[2] / "src/nvme.c")
    ).read_text()
    c = tmp_path / "nvme_sart_entries_host.c"
    c.write_text(HARNESS.replace("@CODE@", _extract_functions(source)))
    exe = tmp_path / "nvme_sart_entries_host"
    subprocess.run(
        [
            *host_cc(),
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-unused-function",
            "-o",
            str(exe),
            str(c),
        ],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
