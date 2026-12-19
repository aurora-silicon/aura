# SPDX-License-Identifier: MIT
"""Forward a reset vector locked at an earlier stage's base below this image, on any chip.

A stage 1 that is not aura can place this image far above the base iBoot locked every core's
RVBAR to (its own). The table there is not a retired aura image, and the image can be out of a
branch's reach. How that goes wrong:

  - nothing is forwarded, so no secondary starts and the payload hand-off is refused;
  - the relay is written somewhere that is not that stage's base: outside RAM, at or above the
    inherited top, over this image, in the firmware RO range or an armed CTRR range (a store
    there faults), or below EL2;
  - the relay is written but does not read back, or is written again by every secondary;
  - a second, different locked address is accepted after a relay;
  - the boot object's own header position (no earlier stage ran there) is overwritten;
  - the paths that work today (header branch, retired aura image) change.

MMIO is modeled; smp_write_veneer(), smp_forward_rvbar() and smp_prepare_rvbar() are the
production bodies.
"""
from test_smp_timeouts import REPO, compile_and_run
from test_locked_dart_tables import function


def test_earlier_stage_base_is_forwarded_by_an_absolute_veneer(tmp_path):
    source = (REPO / "src/smp.c").read_text()
    bodies = "\n".join(function(source, name) for name in (
        "smp_veneer_matches", "smp_write_veneer", "smp_forward_rvbar",
        "smp_rvbar_branch", "smp_relay_locked_rvbar",
        "smp_prepare_rvbar", "smp_all_rvbars_locked", "smp_verify_locked_reset_entries"))
    loader = (REPO / "src/gl2_ftpm_loader.c").read_text()
    bodies += "\n" + function(loader, "gl2_pt_check_reset_vectors")
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef unsigned long u64;
typedef uint32_t u32;
_Static_assert(sizeof(u64) == 8, "production u64 ABI");
#define RVBAR_LOCK 1
#define RVBAR_ADDR 0x0000fffffffff000UL
#define MAIR_IDX_NORMAL 0
#define PERM_RW 0
#define PERM_RX 1
#define SMP_VENEER_LDR 0x58000050u
#define SMP_VENEER_BR  0xd61f0200u
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define sysop(op) ((void)(op))
enum ctxr_range { CTXR_RANGE_A, CTXR_RANGE_B, CTXR_RANGE_C, CTXR_RANGE_D, CTRR_RANGE_C,
                  CTRR_RANGE_D };
#define RVBAR_ADDR_UNLOCKED 0x00000ffffffff000UL
#define MAX_CPUS 3
struct cpu_info { u64 impl_reg; bool valid; };
static struct cpu_info cpu_info[MAX_CPUS] = {{16, true}, {0, false}, {8, true}};
static bool smp_initialized = true;
static int boot_cpu_idx;
static struct { bool apple_sysregs_unlocked; } features, *cpu_features = &features;
static struct { u64 phys_base, mem_size, top_of_kernel_data; } cur_boot_args;
/* Never dereferenced: every access below the image goes through read32/read64. */
static u64 image_base, vectors;
#define _base ((char *)image_base)
#define _end ((char *)(vectors + 0x40000))
#define _vectors_start ((unsigned char *)vectors)
static u64 installed_relay, relocated_from, rvbar, locked;
static u64 ctrr[2][2], ro[2];
static int el2, ro_status, writes, nmap, owned_asks;
static bool owned;
static u32 word0, word1;  /* the 16 bytes at the locked address */
static u64 quad;
enum aura_ptmon_mode { AURA_PTMON_OFF, AURA_PTMON_REGS, AURA_PTMON_FULL };
static bool gl2_pt_loader_seal_reset_vectors;
static bool mapped = true;
static bool smp_rvbar_readable(u64 addr) { assert(addr == locked); return mapped; }
static bool smp_resets_return_here(void) { return true; }
static bool smp_reset_vectors_sealable(void) { return true; }
static void gl2_pt_get_dram_bounds(u64 *base, u64 *size)
{
    *base = cur_boot_args.phys_base;
    *size = cur_boot_args.mem_size;
}
static u64 read64(u64 a)
{
    if (a == 16)
        return vectors | RVBAR_LOCK;
    if (a == 8)
        return rvbar;
    assert(mapped && a == locked + 8);
    return quad;
}
static u32 read32(u64 a)
{
    assert(mapped && (a == locked || a == locked + 4));
    return a == locked ? word0 : word1;
}
static void write32(u64 a, u32 v)
{
    assert(a == locked || a == locked + 4);
    writes++;
    if (a == locked)
        word0 = v;
    else
        word1 = v;
}
static void write64(u64 a, u64 v) { assert(a == locked + 8); writes++; quad = v; }
static int in_el2(void) { return el2; }
static u64 old_vectors_start(void) { return 0; }
static bool smp_old_vector_owned(u64 a) { assert(a == locked); owned_asks++; return owned; }
static int memory_fw_ro_range(u64 *start, u64 *end)
{
    if (ro_status > 0) {
        *start = ro[0];
        *end = ro[1];
    }
    return ro_status;
}
static bool ctxr_range(enum ctxr_range r, u64 *start, u64 *end)
{
    assert(r == CTRR_RANGE_C || r == CTRR_RANGE_D);
    u64 *range = ctrr[r == CTRR_RANGE_D];
    if (!range[1])
        return false;
    *start = range[0];
    *end = range[1];
    return true;
}
static bool mmu_active(void) { return true; }
static u64 get_page_size(void) { return 0x4000; }
static void mmu_add_mapping(u64 a, u64 b, u64 size, int attr, int perm)
{
    assert(a == ALIGN_DOWN(locked, 0x4000) && b == a && size == 0x4000 &&
           attr == MAIR_IDX_NORMAL);
    assert(perm == (nmap % 2 ? PERM_RX : PERM_RW));
    nmap++;
}
static void dc_cvac_range(void *a, u64 n) { assert((u64)a == locked && (n == 16 || n == 4)); }
static void ic_ivau_range(void *a, u64 n) { assert((u64)a == locked && (n == 16 || n == 4)); }
''' + bodies + r'''
/*
 * A J716s behind a stage 1 that is not aura: RAM, the base the cores are locked to, the
 * inherited top above the stage 2 and its payload, and this image about 125 MiB above that base.
 */
static void setup(u64 distance)
{
    features.apple_sysregs_unlocked = false;
    cur_boot_args.phys_base = 0x10000000000UL;
    cur_boot_args.mem_size = 0xbc4e94000UL;
    cur_boot_args.top_of_kernel_data = 0x1000eba0000UL;
    locked = 0x10004160000UL;
    vectors = locked + distance;
    image_base = vectors - 0x4000;
    rvbar = locked | RVBAR_LOCK;
    installed_relay = relocated_from = 0;
    el2 = 1;
    ro_status = 0;
    memset(ctrr, 0, sizeof(ctrr));
    ctrr[0][0] = 0x10004cbc000UL; /* armed CTRR_C, above the locked base */
    ctrr[0][1] = 0x10004cc8000UL;
    writes = nmap = owned_asks = 0;
    owned = false;
    word0 = 0xd503201f;
    word1 = 0xd503201f;
    quad = 0;
}
static bool veneer(void)
{
    return word0 == SMP_VENEER_LDR && word1 == SMP_VENEER_BR && quad == vectors;
}
int main(void)
{
    struct cpu_info cpu = {8, true};
    const u64 near = 0x7d64000, far = 0xc800000;

    /* Within and beyond a branch's reach: one absolute veneer, written once and read back. */
    for (int i = 0; i < 2; i++) {
        setup(i ? far : near);
        assert(smp_prepare_rvbar(&cpu) == 0);
        assert(veneer() && installed_relay == locked && writes == 3 && nmap == 2);
        /* Every later core finds it and writes nothing. */
        assert(smp_prepare_rvbar(&cpu) == 0 && writes == 3 && nmap == 2);
        /* A different locked address after the relay is refused. */
        locked += 0x4000;
        rvbar = locked | RVBAR_LOCK;
        assert(smp_prepare_rvbar(&cpu) == -1 && writes == 3);
        locked -= 0x4000;
        rvbar = locked | RVBAR_LOCK;
        /* A relay that no longer reads back is refused. */
        quad = 0;
        assert(smp_prepare_rvbar(&cpu) == -1 && writes == 3);
    }

    /* Refused with nothing written: not RAM, */
    setup(near);
    cur_boot_args.phys_base = locked + 0x4000;
    assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);
    setup(near);
    cur_boot_args.mem_size = locked - cur_boot_args.phys_base;
    assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);
    /* at or above the inherited top, */
    setup(near);
    cur_boot_args.top_of_kernel_data = locked;
    assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);
    /* at or above this image, */
    setup(near);
    image_base = locked;
    assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);
    setup(near);
    rvbar = (vectors + 0x4000) | RVBAR_LOCK;
    locked = vectors + 0x4000;
    assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);
    /* in the firmware RO range, or with one that cannot be read, */
    setup(near);
    ro_status = 1;
    ro[0] = locked;
    ro[1] = locked + 0xc000;
    assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);
    setup(near);
    ro_status = -1;
    assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);
    /* in an armed CTRR range (C or D), */
    for (int r = 0; r < 2; r++) {
        setup(near);
        ctrr[r][0] = locked - 0x4000;
        ctrr[r][1] = locked + 0x4000;
        assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);
    }
    /* and below EL2. */
    setup(near);
    el2 = 0;
    assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);

    /* A firmware RO range above the locked base and a CTRR range ending at it admit it. */
    setup(near);
    ro_status = 1;
    ro[0] = locked + 0x4000;
    ro[1] = locked + 0x10000;
    ctrr[1][0] = locked - 0x12c000;
    ctrr[1][1] = locked;
    assert(smp_prepare_rvbar(&cpu) == 0 && veneer());

    /* The boot object's header position: iBoot loaded this image there, no earlier stage. */
    setup(0x10000);
    word0 = 0;
    assert(smp_prepare_rvbar(&cpu) == -1 && !writes && !installed_relay);

    /* Unchanged: the header is forwarded with a branch, a retired aura image too. */
    setup(0x10000);
    word0 = 0xfeedfacf;
    assert(smp_prepare_rvbar(&cpu) == 0 && word0 == (0x14000000u | (0x10000 / 4)) &&
           writes == 1 && installed_relay == locked);
    setup(near);
    owned = true;
    assert(smp_prepare_rvbar(&cpu) == 0 && word0 == (0x14000000u | (near / 4)) && writes == 1);
    assert(smp_prepare_rvbar(&cpu) == 0 && writes == 1);

    /* CPU 0 enters directly. CPU 2 must independently pass the full-mode check,
     * even though the modeled sleep and seal checks always succeed. */
    assert(gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    word0 ^= 1;
    assert(!gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    assert(!gl2_pt_loader_seal_reset_vectors && writes == 1);
    assert(gl2_pt_check_reset_vectors(AURA_PTMON_REGS));

    setup(far);
    assert(smp_prepare_rvbar(&cpu) == 0 && veneer());
    assert(gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    installed_relay = 0;
    relocated_from = locked;
    assert(gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    quad ^= 0x4000;
    assert(!gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    quad = vectors;
    word1 ^= 1;
    assert(!gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    word1 ^= 1;
    word0 ^= 1;
    assert(!gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    assert(writes == 3);

    /* An arbitrary address in the image is not the reset entry. */
    locked = vectors + 0x4000;
    rvbar = locked | RVBAR_LOCK;
    word0 = 0;
    assert(!gl2_pt_check_reset_vectors(AURA_PTMON_FULL));

    /* No load from a hole or from outside RAM, even near the vectors. */
    setup(0x10000);
    mapped = false;
    assert(!gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    rvbar = (cur_boot_args.phys_base - 0x1000) | RVBAR_LOCK;
    assert(!gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    rvbar = (cur_boot_args.phys_base + cur_boot_args.mem_size) | RVBAR_LOCK;
    assert(!gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    rvbar = vectors | RVBAR_LOCK;
    assert(gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    rvbar = vectors;
    assert(gl2_pt_check_reset_vectors(AURA_PTMON_FULL));
    assert(gl2_pt_loader_seal_reset_vectors && !writes);

    puts("forward RVBAR PASS");
    return 0;
}
'''
    compile_and_run(tmp_path, "smp-forward-rvbar", harness)


def test_relay_reserved_after_the_chosen_node():
    """dt_set_chosen() can install the relay (the S2R mailbox with the secondaries left off), so
    kboot_prepare_dt() reserves the relay's page only after it."""
    source = (REPO / "src/kboot.c").read_text()
    start = source.index("int kboot_prepare_dt(void *fdt)")
    body = source[start:source.index("\n}\n", start)]
    assert body.index("if (dt_set_chosen())") < body.index("smp_rvbar_relay()")
    assert body.index("smp_rvbar_relay()") < body.index("return dt_prepare_t8152()")
