# SPDX-License-Identifier: MIT
"""Host test for the Stage 2 secondary stack layout using the real C helpers."""
import subprocess
import os
import tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
def test_layout():
    src = (ROOT/'src/smp.c').read_text()
    hdr = (ROOT/'src/smp.h').read_text()
    def section(code, start, end):
        first = code.index(start)
        return code[first:code.index(end, first)]
    decls = section(hdr,'#ifdef SMP_HEAP_STACKS','void smp_secondary_entry')
    defs = section(src,'#ifdef SMP_HEAP_STACKS','static bool wfe_mode')
    helpers = section(src,'static u8 stack_slot','static u64 secondary_stack_top')
    assert src.count('if (!smp_stack_layout_valid())') == src.count('    smp_assign_stacks();') == 2
    assert src.count('return -1;\n    }\n#endif\n    smp_assign_stacks();') == 2
    reset = section(src,'    if (has_el3()) {\n        _reset_stack = secondary_stacks_el3','    sysop("dsb sy");')
    code = r"""
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "smp_asm.h"
#define ALIGNED(a) __attribute__((aligned(a)))
#define SMP_SHARED
typedef unsigned char u8;
static int cpu_nodes[MAX_CPUS];
static bool el3;
static bool has_el3(void) { return el3; }
static void *_reset_stack, *_reset_stack_el1;
_Static_assert(SECONDARY_STACK_SIZE == 65536 && SECONDARY_STACKS == 36, "capacity");
_Static_assert(MAX_EL3_CPUS == 4 && MAX_CPUS == 64, "test dimensions");
""" + decls + defs + helpers + r"""
static uintptr_t secondary_stack_top(int index)
{
    return (uintptr_t)cpu_stack(index) + SECONDARY_STACK_SIZE;
}
static void reset(int index)
{
    _reset_stack = _reset_stack_el1 = NULL;
""" + reset + r"""
}
static void exercise(uint64_t mask)
{
    uintptr_t top[2 * SECONDARY_STACKS];
    int n = 0;
    assert(!smp_alloc_stacks());
    memset(stack_slot, 0xff, sizeof(stack_slot));
    for (int i=0; i<MAX_CPUS; ++i)
        cpu_nodes[i] = (mask >> i) & 1;
#ifdef TPM_GUEST
    assert(smp_stack_layout_valid());
#endif
    smp_assign_stacks();
    for (int i=0; i<MAX_CPUS; ++i) {
        if (!cpu_nodes[i]) continue;
        reset(i);
        assert(_reset_stack);
        top[n++] = (uintptr_t)_reset_stack;
        if (el3) {
            assert(_reset_stack_el1 && _reset_stack_el1 == (void *)secondary_stack_top(i));
            top[n++] = (uintptr_t)_reset_stack_el1;
        } else {
            assert(!_reset_stack_el1 && _reset_stack == (void *)secondary_stack_top(i));
        }
    }
    assert(n == __builtin_popcountll(mask) * (1 + el3));
    for (int i=0; i<n; ++i) {
        assert(top[i] % 16384 == 0);
        uintptr_t base = top[i] - SECONDARY_STACK_SIZE;
#ifdef TPM_GUEST
        assert(base >= (uintptr_t)secondary_stacks);
        assert(top[i] <= (uintptr_t)secondary_stacks + sizeof(secondary_stacks));
#endif
        for (int j=0; j<i; ++j)
            assert(top[j] <= base || top[i] <= top[j] - SECONDARY_STACK_SIZE);
        memset((void *)base, i + 1, SECONDARY_STACK_SIZE);
    }
    for (int i=0; i<n; ++i) {
        const u8 *p=(const u8 *)(top[i]-SECONDARY_STACK_SIZE);
        for (unsigned j=0; j<SECONDARY_STACK_SIZE; ++j)
            assert(p[j]==i+1);
    }
}
int main(void) {
    el3=true;
    for (int mask=1; mask<16; ++mask) exercise(mask);
    puts("15 EL3 layouts with independent EL1 and EL3 stacks passed");
#ifdef TPM_GUEST
    for (int i=4; i<64; ++i) {
        memset(cpu_nodes, 0, sizeof(cpu_nodes));
        cpu_nodes[0]=cpu_nodes[i]=1;
        assert(!smp_stack_layout_valid());
    }
    puts("60 out-of-range EL3 indices refused");
#endif
    el3=false;
    for (int n=1; n<=36; ++n) {
        uint64_t m=(1ULL<<n)-1;
        exercise(m);
        exercise(m<<(64-n));
        uint64_t sparse=0;
        for (int i=0; i<n; ++i) sparse|=1ULL<<((i*29)%64);
        exercise(sparse);
    }
    puts("108 non-EL3 layouts up to 36 CPUs, sparse IDs through 63 passed");
}
"""
    with tempfile.TemporaryDirectory() as tmp:
        for guest in (False,True):
            print('guest',guest,flush=True)
            exe = Path(tmp)/'stack-check'
            flags = ['-DTPM_GUEST'] if guest else []
            subprocess.run(['cc','-std=c11','-O2','-g','-Wall','-Wextra','-Werror',
                            '-fsanitize=undefined','-fno-sanitize-recover=all',
                            '-DESP_STAGE2',*flags,'-I',ROOT/'src','-xc','-','-o',exe],
                           input=code,text=True,check=True,timeout=38)
            subprocess.run([exe],check=True,timeout=30)
if __name__=='__main__':
    test_layout()
