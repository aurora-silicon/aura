# SPDX-License-Identifier: MIT
"""Exercise the GPU trace setup, ring and host-port decoder with a modeled ADT."""

import pytest

from test_smp_timeouts import REPO, compile_and_run


@pytest.mark.parametrize("port", [False, True])
def test_trace_windows_and_kick_park(tmp_path, port):
    source = (REPO / "src/sptm_virt_gpu.c").read_text()
    trace = source[source.index("#define GPU_RING_BYTES_MIN"):source.index("static void gpu_park(")]
    hook = source[source.index("static void gpu_hook_adt("):source.index("#define ANE_TRACE_MAX_REGS")]
    setup = source[source.index("void sptm_virt_gpu_setup(void)"):]
    options = r'''
#define SPTM_VIRT_GPU_HOP_PAGES 0,0x8000
#define SPTM_VIRT_GPU_ASC_PAGE 0x4000
#define SPTM_VIRT_GPU_HOST_PORT 0x8090
#define SPTM_VIRT_GPU_PARK_ARM_SECS 1
#define SPTM_VIRT_GPU_PARK_KICKS 2
#define SPTM_VIRT_GPU_PARK_BIG 2
#define SPTM_VIRT_GPU_PARK_BURST 2
''' if port else ""
    harness = options + r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef unsigned long u64;
typedef uint32_t u32;
struct exc_info { u64 elr; };
#define SZ_16K 0x4000
#define ALIGN_DOWN(x,a) ((x) & ~((a) - 1))
#define ALIGN_UP(x,a) ALIGN_DOWN((x) + (a) - 1,a)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define GENMASK(hi,lo) ((1UL << ((hi) + 1)) - 1)
#define SPTM_VIRT_GPU 64
#define SPTM_VIRT_ANE_TRACE 4096
#define DECLARE_SPINLOCK(name) int name
#define mrs(reg) 1000UL
#define smp_id() 0
#define panic(...) abort()
#define dc_cvac_range(p,n) ((void)0)
static u64 sptm_virt_flags = SPTM_VIRT_GPU, sptm_virt_bss_canary;
static int adt, gpu_hook, mapped, ane, allocations;
static u64 skew, last_base, last_size;
static void *memalign(size_t alignment, size_t bytes)
{
    allocations++;
    return bytes > (16UL << 20) ? NULL : malloc(bytes);
}
static void ane_trace_setup(void) { ane++; }
static int adt_path_offset_trace(int tree, const char *path, int *p)
{
    p[0] = !strcmp(path, "/arm-io/sgx") ? 1 : 2;
    return 0;
}
static int adt_get_reg(int tree, int *p, const char *name, int idx, u64 *pa, u64 *sz)
{
    *pa = p[0] * 0x100000UL + skew;
    *sz = 0xc000;
    return 0;
}
static int hv_map_hook(u64 base, int hook, u64 size)
{
    mapped++; last_base = base; last_size = size;
    return 0;
}
''' + trace + hook + setup + r'''
int main(void)
{
    (void)gpu_port_lock; (void)gpu_printed; (void)gpu_stop_t; (void)gpu_parked;
    sptm_virt_gpu_setup();
    assert(allocations == 2 && sptm_virt_gpu_nrec == (16UL << 20) / 32);
    assert(sptm_virt_gpu_keep == 16384 && !ane);
#ifdef SPTM_VIRT_GPU_HOST_PORT
    assert(mapped == 4 && gpu_port == 0x108090 && sptm_virt_gpu_configs);
    assert(gpu_ranges[2].base == 0x204000 && gpu_ranges[2].size == SZ_16K);
    u64 off;
    assert(!strcmp(gpu_range_name(gpu_port, &off), "sgx") && off == 0x8090);
    gpu_hook_adt("/arm-io/sgx", 0, "sgx", 1, SZ_16K);
    gpu_hook_adt("/arm-io/sgx", 0, "sgx", 0xc000, SZ_16K);
    gpu_hook_adt("/arm-io/sgx", 0, "sgx", ~0x3fffUL, SZ_16K);
    assert(mapped == 4);

    gpu_first_t = 100;
    u64 config[] = {5UL << 44, 1UL << 60}, kick[] = {(5UL << 44) | 0x18, 1};
    assert(!gpu_port_write(gpu_port, config, 4, 1099));
    assert(!gpu_port_write(gpu_port, kick, 4, 1200));
    assert(!sptm_virt_gpu_app_kicks);
    assert(!gpu_port_write(gpu_port, config, 3, 1201));
    assert(!gpu_port_write(gpu_port + 8, config + 1, 3, 1202));
    assert(sptm_virt_gpu_nconfigs == 1 && sptm_virt_gpu_configs[0].t == 1099);
    assert(!gpu_port_write(gpu_port, kick, 4, 1300));
    assert(!gpu_port_write(gpu_port + 8, kick + 1, 3, 1301));
    assert(sptm_virt_gpu_app_kicks == 1);
    assert(!gpu_port_write(gpu_port, kick, 4, 2800)); /* short burst ignored */
    assert(!gpu_port_write(gpu_port, kick, 4, 2801));
    assert(!gpu_port_write(gpu_port, kick, 4, 4301));
    assert(gpu_port_write(gpu_port, kick, 4, 4302));
    assert(sptm_virt_gpu_bursts_done == 1 && sptm_virt_gpu_park_ring == 5);
#else
    assert(mapped == 6 && !gpu_port && !sptm_virt_gpu_configs);
#endif
    skew = 8;
    gpu_nranges = 0;
    gpu_hook_adt("/arm-io/sgx", 0, "sgx", 0, 0);
    assert(last_base == 0x100000 && last_size == 0x10000);
    u64 relative;
    assert(!strcmp(gpu_range_name(0x10c000, &relative), "sgx") && relative == 0xbff8);
    assert(!strcmp(gpu_range_name(0x10c008, &relative), "?"));
#ifdef SPTM_VIRT_GPU_HOST_PORT
    assert(gpu_port == 0x108098);
#endif
    sptm_virt_gpu_nrec = 5;
    sptm_virt_gpu_keep = 2;
    for (int i = 0; i < 9; i++)
        gpu_note(NULL, 0, i, true, 3);
    const u64 slots[] = {0, 1, 8, 6, 7};
    for (int i = 0; i < 5; i++)
        assert(sptm_virt_gpu_ring[i].val == slots[i]);

    free(sptm_virt_gpu_ring); free(sptm_virt_gpu_configs); free(gpu_seen);
    sptm_virt_flags = SPTM_VIRT_ANE_TRACE;
    allocations = 0;
    sptm_virt_gpu_setup();
    assert(ane == 1 && allocations == 1 && !sptm_virt_gpu_keep);
    free(sptm_virt_gpu_ring); free(gpu_seen);
    return 0;
}
'''
    compile_and_run(tmp_path, "gpu-trace", harness)
