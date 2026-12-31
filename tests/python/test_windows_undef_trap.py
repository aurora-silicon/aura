# SPDX-License-Identifier: MIT
"""The HVCs aura plants in guest code (src/hv/windows/hv_undef_trap.h).

A hibernation image brings them back under an instance of aura that did not write them, so an
immediate has to name the instruction it replaced, and its meaning is a format stored on disk.
"""
from pathlib import Path
import re
import subprocess

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / 'src/hv/windows'
UNDEF = (WIN / 'hv_exc_undef.c').read_text()


def function(text, signature):
    start = text.index(signature)
    return text[start:text.index('\n}\n', start) + 3]


def test_every_trap_decodes_without_state(tmp_path):
    header = (WIN / 'hv_undef_trap.h').read_text().replace('#include "../../types.h"', '')
    source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
struct exc_info { u64 regs[32], spsr, elr, sp[2]; };
static u64 model_mrs(const char *reg) { return (u64)(uintptr_t)reg; }
#define mrs(reg) model_mrs(#reg)
''' + header + function(UNDEF, 'static bool hv_replay_vector_insn(') + r'''
static u32 imm_of(u32 hvc)
{
    assert((hvc & 0xffe0001f) == 0xd4000002 && hv_undef_trap_hvc_imm(hvc) == ((hvc >> 5) & 0xffff));
    return hv_undef_trap_hvc_imm(hvc);
}

int main(void)
{
    /* every op0 = 3 access: refused, or an immediate that decodes to exactly that access */
    u32 named = 0;
    for (u32 word = 0xd5180000; word <= 0xd53fffff; word++) {
        u32 hvc = hv_undef_trap_encode_site(word);
        if (!hvc)
            continue;
        u32 imm = imm_of(hvc);
        assert((word & 0xffd80000) == 0xd5180000);
        assert(imm >= HV_UNDEF_TRAP_IMM_SITE && imm < HV_UNDEF_TRAP_IMM_VECTOR);
        assert(hv_undef_trap_site_insn(imm) == word && !hv_undef_trap_vector_insn(imm));
        named++;
    }
    assert(named == (3 + 8 + 1 + 1 + 8) * 8 * 2 * 32);
    assert(!hv_undef_trap_encode_site(0xd5380000)); /* MIDR_EL1 */

    /* all supported stack, fixed and register vector prologues */
    static const u32 top[] = {0x91, 0xd1, 0xd5};
    u32 vectors = 0;
    for (u32 t = 0; t < 3; t++)
        for (u32 low = 0; low < 1u << 24; low++) {
            u32 word = top[t] << 24 | low, hvc = hv_undef_trap_encode_vector(word);
            assert(!!hvc == hv_replay_vector_insn(NULL, 0, word, false));
            if (!hvc)
                continue;
            u32 imm = imm_of(hvc);
            assert(imm >= HV_UNDEF_TRAP_IMM_VECTOR && hv_undef_trap_vector_insn(imm) == word);
            assert(!hv_undef_trap_site_insn(imm));
            vectors++;
        }
    assert(vectors == 8 + 2 * 4096 + 4 * 32);
    /* Save and resume at a different VA with no vector table, as on S4.
     * The last register group ends at 0xa9ff. A B stores its word offset. */
    for (u32 delta = 0; delta < 0x1600; delta++) {
        u32 branch = 0x14000000U | delta;
        u32 imm = imm_of(hv_undef_trap_encode_vector(branch));
        assert(imm == 0xaa00 + delta && !hv_undef_trap_site_insn(imm));
        u32 restored = hv_undef_trap_vector_insn(imm);
        assert(restored == branch);
        struct exc_info ctx = {0};
        u64 relocated = 0xfffff80010000200ULL;
        assert(hv_replay_vector_insn(&ctx, relocated, restored, true));
        assert(ctx.elr == relocated + 4 * delta);
        vectors++;
    }
    assert(!hv_undef_trap_encode_vector(0x14001600)); /* too far */
    assert(!hv_undef_trap_encode_vector(0x17ffffff)); /* B -4 */
    assert(!hv_undef_trap_encode_vector(0x94000001)); /* BL */
    assert(!hv_undef_trap_vector_insn(0x4d31)); /* still requires its record */

    /* No other callers' HVCs or indices written by older instances decode. */
    u32 sites = 0, firsts = 0;
    for (u32 imm = 0; imm <= 0xffff; imm++) {
        sites += !!hv_undef_trap_site_insn(imm);
        firsts += !!hv_undef_trap_vector_insn(imm);
        if (imm < 0x8000)
            assert(!hv_undef_trap_site_insn(imm) && !hv_undef_trap_vector_insn(imm));
        assert(hv_undef_trap_is_ours(imm) == (imm == 0x4d31 || imm >= 0x4e00));
    }
    assert(sites == named && firsts == vectors);
    assert(!hv_undef_trap_hvc_imm(0xd4000003) && !hv_undef_trap_hvc_imm(0xd503201f));

    /* the format on disk: one of each group and form */
    static const u32 site[][2] = {
        {0xd538cc09, 0xa229}, {0xd518cc20, 0xa240}, {0xd5184600, 0x9800}, {0xd518cba1, 0xa141},
        {0xd53b9c08, 0x8028}, {0xd51befe8, 0x95c8}, {0xd53be802, 0x8622}, {0xd5189e48, 0x9688},
    };
    for (u32 i = 0; i < sizeof(site) / sizeof(site[0]); i++)
        if (imm_of(hv_undef_trap_encode_site(site[i][0])) != site[i][1])
            return printf("%08x is %04x\n", site[i][0], imm_of(hv_undef_trap_encode_site(site[i][0])));
    static const u32 vector[][2] = {
        {0xd5384112, 0xf072}, {0xd10dc3ff, 0xd370}, {0x910043ff, 0xe010}, {0xd5385200, 0xf040},
        {0xd5384000, 0xf020}, {0xd5384020, 0xf000}, {0xd503201f, 0xc000}, {0xd503241f, 0xc001},
        {0xd503245f, 0xc002}, {0xd503249f, 0xc003}, {0xd50324df, 0xc004}, {0xd50040bf, 0xc005},
        {0xd518421f, 0xc006}, {0xd50041bf, 0xc007},
        {0x1400019b, 0xab9b}, {0x14001400, 0xbe00}, /* Hyper-V and NT on J813 */
    };
    for (u32 i = 0; i < sizeof(vector) / sizeof(vector[0]); i++)
        if (imm_of(hv_undef_trap_encode_vector(vector[i][0])) != vector[i][1])
            return printf("%08x is %04x\n", vector[i][0], imm_of(hv_undef_trap_encode_vector(vector[i][0])));
    return 0;
}
'''
    binary = tmp_path / 'trap'
    subprocess.run(['cc', '-O2', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                    '-x', 'c', '-', '-o', str(binary)], input=source, text=True, check=True)
    done = subprocess.run([str(binary)], capture_output=True, text=True)
    assert not done.returncode, done.stdout + done.stderr


def defines():
    regs = {}
    for name in ('src/arm_cpu_regs.h', 'src/cpu_regs.h', 'src/hv/windows/windows_regs.h',
                 'src/hv/windows/hv_exc_gic.c', 'src/hv/windows/hv_exc_internal.h'):
        for m in re.finditer(r'#define (\w+)\s+sys_reg\((\d+), (\d+), (\d+), (\d+), (\d+)\)',
                             (REPO / name).read_text()):
            regs[m[1]] = tuple(int(v) for v in m.groups()[1:])
    return regs


def test_every_emulated_register_has_a_name():
    """A register aura can emulate but not name would go on faulting at every access."""
    header = (WIN / 'hv_undef_trap.h').read_text()
    groups = [tuple(map(int, g)) for g in
              re.findall(r'^    \{(\d+), (\d+), (\d+), (\d+), (\d+)\},', header, re.M)]
    assert len(groups) == 5
    regs, seen = defines(), 0
    for name in re.findall(r'SYSREG_ISS\((\w+)\)',
                           function((WIN / 'hv_exc_sysreg.c').read_text(),
                                    'bool hv_handle_software_pmu(')):
        op0, op1, crn, crm, _ = regs[name]
        assert op0 == 3 and any(op1 == g[0] and crn == g[1] and g[2] <= crm < g[2] + g[3]
                                for g in groups), name
        seen += 1
    cpuif_h = (WIN / 'hv_gic_cpuif.h').read_text()
    for name, crn_s, crm_s in re.findall(r'#define (GICV3_ICC_\w+)(?:\(n\))?\s+GICV3_CPUIF_REG\((\d+), (\d+),',
                                         cpuif_h):
        crn, crm = int(crn_s), int(crm_s)
        assert any(g[0] == 0 and crn == g[1] and g[2] <= crm < g[2] + g[3]
                   for g in groups), name
        seen += 1
    assert seen >= 20


def test_a_trap_nobody_can_serve_stops_the_guest():
    exc = (WIN / 'hv_exc.c').read_text()
    slow = exc[exc.index('hv_undef_trap_is_ours(FIELD_GET(ESR_ISS, ctx->esr) & 0xffff)'):]
    assert re.match(r'[^}]*handled = hv_handle_t8142_undef_trampoline\(ctx\);\n\s*break;', slow)
    # and no HVC of ours reaches the guest's own calls, a nested hypervisor's included
    assert slow.index('hv_handle_smc(ctx)') > 0
    assert 'if (hv_undef_trap_is_ours(imm))\n                return HV_NV2_NOT_HANDLED;' in \
        (WIN / 'hv_nv2.c').read_text()
    trampoline = function(UNDEF, 'bool hv_handle_t8142_undef_trampoline(')
    assert trampoline.rstrip().endswith('return false;\n}')
