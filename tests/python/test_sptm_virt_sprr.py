# SPDX-License-Identifier: MIT
"""SPTM_VIRT builds program SPRR on every core that reports GXF, not only features_m4."""

from test_cache_range import _extract_fn
from test_locked_dart_tables import function
from test_smp_timeouts import REPO, compile_and_run


def _run_sprr_case(tmp_path, name, prelude):
    utils = (REPO / "src/utils.c").read_text()
    mmu_uses_sprr = function(utils, "mmu_uses_sprr")
    supports_gxf = function(utils, "supports_gxf")
    harness = prelude + r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

typedef uint64_t u64;
#define AIDR_EL1_GXF (1ULL << 16)

struct midr_part_features {
    bool mmu_sprr;
};

static u64 fake_aidr;
static struct midr_part_features fake_features;
static const struct midr_part_features *cpu_features = &fake_features;

#define mrs(reg) (fake_aidr)
''' + mmu_uses_sprr + supports_gxf + r'''
int main(void)
{
    /* No GXF in AIDR_EL1: only cpu_features->mmu_sprr enables SPRR, never GXF. */
    fake_aidr = 0;
    fake_features.mmu_sprr = false;
    assert(!mmu_uses_sprr());
    assert(!supports_gxf());

    fake_features.mmu_sprr = true;
    assert(mmu_uses_sprr());
    assert(!supports_gxf());

    /* Core reports GXF in AIDR_EL1, cpu_features->mmu_sprr = false (M4 Pro/Max, M5 Pro/Max/Ultra): */
    fake_aidr = AIDR_EL1_GXF;
    fake_features.mmu_sprr = false;
#ifdef SPTM_VIRT
    assert(mmu_uses_sprr());
    assert(supports_gxf());
#else
    assert(!mmu_uses_sprr());
    assert(!supports_gxf());
#endif

    /* Core reports GXF and cpu_features->mmu_sprr = true (M1-M3): always on. */
    fake_features.mmu_sprr = true;
    assert(mmu_uses_sprr());
    assert(supports_gxf());
    return 0;
}
'''
    compile_and_run(tmp_path, name, harness)


def test_mmu_uses_sprr_follows_gxf_under_sptm_virt(tmp_path):
    _run_sprr_case(tmp_path, "sprr_plain", "")
    _run_sprr_case(tmp_path, "sprr_sptm_virt", "#define SPTM_VIRT 1\n")


def test_wake_stage2_before_sprr_and_gxf(tmp_path):
    """Only the selected wake CPU may enable stage 2, after the TWE barrier and before SPRR."""
    source = (REPO / "src/sptm_virt.c").read_text()
    arm = _extract_fn(source, "void sptm_virt_cpu_arm(void)")
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
#define MAX_CPUS 64

static u32 sptm_virt_cpu_entries[MAX_CPUS], sptm_virt_s2r_early_s2;
static bool sptm_cpu_in_xnu[MAX_CPUS], sptm_virt_guest_live;
static int current_cpu;

#define smp_id() current_cpu
#define printf(...) ((void)0)
#define sptm_virt_crumb(...) ((void)0)
#define sptm_virt_park_check() ((void)0)
#define sptm_virt_world_arm(...) ((void)0)
#define sptm_virt_cl4_seed(...) ((void)0)
#define sptm_virt_amx_host() ((void)0)
#define sptm_virt_sample_arm_here() ((void)0)

static const char **next;

static void expect(const char *event)
{
    if (!*next || strcmp(*next, event)) {
        fprintf(stderr, "cpu%d: expected %s, got %s\n", current_cpu, *next ? *next : "end", event);
        abort();
    }
    next++;
}

#define msr(reg, val) expect(#reg)
#define reg_clr(reg, bits) expect(#bits)
#define reg_set(reg, bits) expect(#bits)
#define sysop(op) expect(op)

static bool nv2_l1_stage2_enable_here(void)
{
    assert(!sptm_virt_s2r_early_s2);
    expect("stage2");
    return true;
}
''' + arm + r'''
int main(void)
{
    const char *normal[] = {"HACR_EL2", "HCR_TIDCP", "HCR_TWE", "isb",
                            "SYS_IMP_APL_SPRR_CONFIG_EL1", "isb",
                            "SYS_IMP_APL_GXF_CONFIG_EL1", "isb", NULL};
    const char *wake[] = {"HACR_EL2", "HCR_TIDCP", "HCR_TWE", "isb", "stage2",
                          "SYS_IMP_APL_SPRR_CONFIG_EL1", "isb",
                          "SYS_IMP_APL_GXF_CONFIG_EL1", "isb", NULL};

    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        current_cpu = cpu;
        for (u32 key = 0; key <= MAX_CPUS; key++) {
            bool selected = key == (u32)cpu + 1;
            next = selected ? wake : normal;
            sptm_virt_s2r_early_s2 = key;
            sptm_virt_cpu_arm();
            assert(!*next);
            assert(sptm_virt_s2r_early_s2 == (selected ? 0 : key));
        }
    }
    return 0;
}
'''
    compile_and_run(tmp_path, "wake_stage2", harness)
