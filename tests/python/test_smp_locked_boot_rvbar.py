# SPDX-License-Identifier: MIT
"""A7 to M3: never store to a core's RVBAR while its lock bit is set.

smp_point_rvbar_here() runs the production body against modeled MMIO in which a
store to a register with RVBAR_LOCK set aborts (a T8122 boot core takes an SError
there, aurora-silicon/aura#231). When Stage 1 kept Stage 2 staged above a live
coprocessor log, the locked RVBAR still points at the retired Stage 1 image and
is forwarded via smp_relay_locked_rvbar() without writing the locked register.
"""
from test_smp_timeouts import REPO, compile_and_run
from test_locked_dart_tables import function


def test_locked_rvbar_is_never_written(tmp_path):
    source = (REPO / "src/smp.c").read_text()
    bodies = "\n".join(function(source, name) for name in (
        "smp_veneer_matches", "smp_write_veneer", "smp_forward_rvbar",
        "smp_rvbar_branch", "smp_relay_locked_rvbar",
        "smp_rvbar_reaches_here", "smp_point_rvbar_here"))
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef unsigned long u64;
typedef uint32_t u32;
_Static_assert(sizeof(u64) == 8, "production u64 ABI");
#define MAX_CPUS 8
#define RVBAR_LOCK 1UL
#define RVBAR_ADDR 0x0000fffffffff000UL
#define RVBAR_ADDR_UNLOCKED 0x00000ffffffff000UL
#define MAIR_IDX_NORMAL 0
#define PERM_RW 0
#define PERM_RX 1
#define SMP_VENEER_LDR 0x58000050u
#define SMP_VENEER_BR  0xd61f0200u
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define sysop(op) ((void)(op))
enum ctxr_range { CTXR_RANGE_A, CTXR_RANGE_B, CTXR_RANGE_C, CTXR_RANGE_D, CTRR_RANGE_C,
                  CTRR_RANGE_D };
struct cpu_info { bool valid; u64 impl_reg; };
static struct cpu_info cpu_info[MAX_CPUS];
static struct { u64 phys_base, mem_size, top_of_kernel_data; } cur_boot_args;
static int boot_cpu_idx;
static u64 installed_relay, relocated_from, image_base, vectors;
#define _base ((char *)image_base)
#define _vectors_start ((unsigned char *)vectors)
static char smp_s2r_why_buf[96];
static u64 rvbars[MAX_CPUS];
static unsigned rvbar_writes, relay_writes;
static bool owned, owned_any, allow_forward;
static u64 relay_addr;
static u32 relay_word0, relay_word1;
static u64 relay_quad;
static u64 old_vectors_start(void) { return 0; }
static bool smp_is_alive(int i) { (void)i; return true; }
static int in_el2(void) { return allow_forward ? 1 : 0; }
static int memory_fw_ro_range(u64 *start, u64 *end) { (void)start; (void)end; return 0; }
static bool ctxr_range(enum ctxr_range r, u64 *start, u64 *end)
{
    (void)r; (void)start; (void)end;
    return false;
}
static bool smp_old_vector_owned(u64 a) { return owned_any || (owned && a == relay_addr); }
static bool mmu_active(void) { return true; }
static u64 get_page_size(void) { return 0x4000; }
static void mmu_add_mapping(u64 a, u64 b, u64 size, int attr, int perm)
{
    (void)a; (void)b; (void)size; (void)attr; (void)perm;
}
static void dc_cvac_range(void *a, u64 n) { (void)a; (void)n; }
static void ic_ivau_range(void *a, u64 n) { (void)a; (void)n; }
static u64 read64(u64 a)
{
    if (a < MAX_CPUS)
        return rvbars[a];
    assert(a == relay_addr + 8);
    return relay_quad;
}
static void write64(u64 a, u64 v)
{
    if (a < MAX_CPUS) {
        assert(!(rvbars[a] & RVBAR_LOCK)); /* the SError */
        rvbars[a] = v;
        rvbar_writes++;
        return;
    }
    assert(a == relay_addr + 8);
    relay_quad = v;
    relay_writes++;
}
static u32 read32(u64 a)
{
    if (a == relay_addr)
        return relay_word0;
    if (a == relay_addr + 4)
        return relay_word1;
    return 0;
}
static void write32(u64 a, u32 v)
{
    assert(a == relay_addr || a == relay_addr + 4);
    if (a == relay_addr)
        relay_word0 = v;
    else
        relay_word1 = v;
    relay_writes++;
}
''' + bodies + r'''
static void setup(int boot, u64 boot_rvbar, u64 vec)
{
    memset(smp_s2r_why_buf, 0, sizeof(smp_s2r_why_buf));
    installed_relay = relocated_from = 0;
    rvbar_writes = relay_writes = 0;
    owned = owned_any = allow_forward = false;
    relay_addr = boot_rvbar & RVBAR_ADDR_UNLOCKED;
    relay_word0 = relay_word1 = 0;
    relay_quad = 0;
    vectors = vec;
    image_base = vec;
    cur_boot_args.phys_base = 0x800000000UL;
    cur_boot_args.mem_size = 0x400000000UL;
    cur_boot_args.top_of_kernel_data = vec + 0x400000UL;
    boot_cpu_idx = boot;
    for (int i = 0; i < MAX_CPUS; i++) {
        cpu_info[i] = (struct cpu_info){true, (u64)i};
        /* Secondaries: smp_start_cpu() already pointed them here, unlocked. */
        rvbars[i] = vectors;
    }
    rvbars[boot] = boot_rvbar;
}
int main(void)
{
    const u64 here = 0x804ef8000UL;
    const u64 stage1 = 0x8070a4000UL;
    const u64 staged_near = stage1 + 0x2000000UL;
    const u64 staged_far = stage1 + 0xc800000UL;

    for (int boot = 0; boot < MAX_CPUS; boot += 4) {
        /* Unlocked boot core (M1/M2 as tested): pointed here, mailbox published. */
        setup(boot, 0x800000000UL, here);
        assert(smp_point_rvbar_here());
        assert(rvbar_writes == 1 && rvbars[boot] == here && !relay_writes);

        /* Locked elsewhere and unowned (even at EL2, near or far): never overwrite an
         * unverified page; no store, no mailbox, a reason. */
        setup(boot, 0x800000000UL | RVBAR_LOCK, here);
        allow_forward = true;
        assert(!smp_point_rvbar_here());
        assert(rvbar_writes == 0 && relay_writes == 0 && !installed_relay &&
               rvbars[boot] == (0x800000000UL | RVBAR_LOCK));
        assert(strstr(smp_s2r_why_buf, "is locked at 0x800000000"));

        setup(boot, stage1 | RVBAR_LOCK, staged_far);
        allow_forward = true;
        assert(!smp_point_rvbar_here());
        assert(rvbar_writes == 0 && relay_writes == 0 && !installed_relay);
        assert(strstr(smp_s2r_why_buf, "is locked at 0x8070a4000"));

        /* Locked 64 KiB below vectors with MH_MAGIC_64 and unowned: refused in the S2R path. */
        setup(boot, stage1 | RVBAR_LOCK, stage1 + 0x10000UL);
        relay_word0 = 0xfeedfacfu;
        allow_forward = true;
        assert(!smp_point_rvbar_here());
        assert(rvbar_writes == 0 && relay_writes == 0 && !installed_relay &&
               relay_word0 == 0xfeedfacfu);
        assert(strstr(smp_s2r_why_buf, "is locked at 0x8070a4000"));

        /* Locked here already: no store, mailbox published. */
        setup(boot, here | RVBAR_LOCK, here);
        assert(smp_point_rvbar_here());
        assert(rvbar_writes == 0 && relay_writes == 0);

        /* Stage 1 kept Stage 2 staged above a live log (within branch reach):
         * never write the locked RVBAR register; install a branch relay at Stage 1's base. */
        setup(boot, stage1 | RVBAR_LOCK, staged_near);
        owned = true;
        assert(smp_point_rvbar_here());
        assert(rvbar_writes == 0 && relay_writes == 1);
        assert(installed_relay == stage1);
        assert(relay_word0 == (0x14000000U | (0x2000000U / 4)));

        /* Stage 2 staged beyond branch reach over a verified retired Stage 1 image:
         * absolute veneer via smp_forward_rvbar(). */
        setup(boot, stage1 | RVBAR_LOCK, staged_far);
        owned = true;
        allow_forward = true;
        assert(smp_point_rvbar_here());
        assert(rvbar_writes == 0 && relay_writes == 3);
        assert(installed_relay == stage1);
        assert(relay_word0 == SMP_VENEER_LDR && relay_word1 == SMP_VENEER_BR &&
               relay_quad == staged_far);

        /* A second core locked at the same address reuses the installed relay without rewriting. */
        int other = (boot + 1) % MAX_CPUS;
        setup(boot, stage1 | RVBAR_LOCK, staged_near);
        rvbars[other] = stage1 | RVBAR_LOCK;
        owned = true;
        assert(smp_point_rvbar_here());
        assert(rvbar_writes == 0 && relay_writes == 1 && installed_relay == stage1);

        /* A second core locked at a different address that is also independently owned is
         * refused by the single-relay guard without overwriting the first relay. */
        setup(boot, stage1 | RVBAR_LOCK, staged_near);
        rvbars[other] = (stage1 + 0x4000UL) | RVBAR_LOCK;
        owned_any = true;
        assert(!smp_point_rvbar_here());
        assert(rvbar_writes == 0 && relay_writes == 1 && installed_relay == stage1);
        assert(strstr(smp_s2r_why_buf, "is locked at 0x8070a8000"));
    }
    puts("locked boot RVBAR PASS");
    return 0;
}
'''
    compile_and_run(tmp_path, "smp-locked-boot-rvbar", harness)


def test_stage1_build_never_installs_unreserved_s2r_relay(tmp_path):
    """A CHAINLOADING=1 build without ESP_STAGE2 omits kboot's relay reservation, so
    smp_point_rvbar_here() must not install a relay in that build."""
    source = (REPO / "src/smp.c").read_text()
    bodies = "\n".join(function(source, name) for name in (
        "smp_rvbar_branch", "smp_rvbar_reaches_here", "smp_point_rvbar_here"))
    harness = r'''
#define CHAINLOADING 1
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef unsigned long u64;
typedef uint32_t u32;
#define MAX_CPUS 8
#define RVBAR_LOCK 1UL
#define RVBAR_ADDR_UNLOCKED 0x00000ffffffff000UL
struct cpu_info { bool valid; u64 impl_reg; };
static struct cpu_info cpu_info[MAX_CPUS];
static int boot_cpu_idx;
static u64 installed_relay, relocated_from;
#define _vectors_start ((unsigned char *)0x8090a4000UL)
static char smp_s2r_why_buf[96];
static u64 rvbars[MAX_CPUS];
static u64 old_vectors_start(void) { return 0; }
static bool smp_is_alive(int i) { (void)i; return true; }
static u64 read64(u64 a) { assert(a < MAX_CPUS); return rvbars[a]; }
static void write64(u64 a, u64 v) { (void)a; (void)v; assert(0); }
static u32 read32(u64 a) { (void)a; return 0; }
''' + bodies + r'''
int main(void)
{
    boot_cpu_idx = 0;
    for (int i = 0; i < MAX_CPUS; i++) {
        cpu_info[i] = (struct cpu_info){true, (u64)i};
        rvbars[i] = (u64)_vectors_start;
    }
    rvbars[0] = 0x8070a4000UL | RVBAR_LOCK;
    assert(!smp_point_rvbar_here());
    assert(!installed_relay);
    assert(strstr(smp_s2r_why_buf, "is locked at 0x8070a4000"));
    puts("stage1 locked boot RVBAR PASS");
    return 0;
}
'''
    compile_and_run(tmp_path, "smp-stage1-locked-boot-rvbar", harness)


def test_old_vector_owned_recognizes_auraload_header(tmp_path):
    """A retired Stage 1 that actually ran overwrote its _stack_bot STACKBOT marker with its
    first stack frame; smp_old_vector_owned() must still recognize it via AURALOAD at
    CHAINLOAD_HDR_OFFSET while continuing to reject unowned pages and accept legacy STACKBOT."""
    source = (REPO / "src/smp.c").read_text()
    body = function(source, "smp_old_vector_owned")
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef unsigned long u64;
typedef uint32_t u32;
#define SZ_1M (1024UL * 1024UL)
#define CHAINLOAD_HDR_OFFSET 0x808UL
#define CHAINLOAD_HDR_MAGIC 0x44414f4c41525541ULL
#define CHAINLOAD_HDR_VERSION 1U
#define CHAINLOAD_HDR_SIZE 0x20UL
#define min(a, b) ((a) < (b) ? (a) : (b))
static struct { u64 phys_base, mem_size, top_of_kernel_data; } cur_boot_args;
static unsigned char ram[0x10000] __attribute__((aligned(0x4000)));
static unsigned char _vectors_start[0x200] __attribute__((aligned(0x1000)));
#define _base (ram + 0x8000)
#define _end (ram + 0xc000)
static int memory_fw_ro_range(u64 *start, u64 *end) { (void)start; (void)end; return 0; }
static u32 read32(u64 a) { u32 v; memcpy(&v, (const void *)a, sizeof(v)); return v; }
static u64 read64(u64 a) { u64 v; memcpy(&v, (const void *)a, sizeof(v)); return v; }
''' + body + r'''
int main(void)
{
    u64 locked = (u64)ram;
    cur_boot_args.phys_base = (u64)ram;
    cur_boot_args.mem_size = sizeof(ram);
    cur_boot_args.top_of_kernel_data = (u64)(ram + 0xe000);

    for (u64 off = 0; off <= 0x180; off += 0x80) {
        u32 tag = 0x52800609u + (u32)(off << 5);
        memcpy(_vectors_start + off, &tag, sizeof(tag));
        memcpy(ram + off, &tag, sizeof(tag));
    }

    /* Without AURALOAD or STACKBOT (e.g. reused page): refused. */
    assert(!smp_old_vector_owned(locked));

    /* Retired Stage 1 with AURALOAD header and overwritten stack (no STACKBOT): accepted. */
    u64 magic = CHAINLOAD_HDR_MAGIC;
    u32 ver = CHAINLOAD_HDR_VERSION;
    memcpy(ram + CHAINLOAD_HDR_OFFSET, &magic, sizeof(magic));
    memcpy(ram + CHAINLOAD_HDR_OFFSET + 8, &ver, sizeof(ver));
    assert(smp_old_vector_owned(locked));

    /* Wrong version: refused. */
    u32 bad_ver = 2;
    memcpy(ram + CHAINLOAD_HDR_OFFSET + 8, &bad_ver, sizeof(bad_ver));
    assert(!smp_old_vector_owned(locked));

    /* Wrong vector tag: refused even with valid AURALOAD. */
    memcpy(ram + CHAINLOAD_HDR_OFFSET + 8, &ver, sizeof(ver));
    u32 zero = 0;
    memcpy(ram + 0x180, &zero, sizeof(zero));
    assert(!smp_old_vector_owned(locked));
    memcpy(ram + 0x180, _vectors_start + 0x180, sizeof(zero));

    /* Legacy image without AURALOAD but with 8-byte-aligned STACKBOT: accepted. */
    memset(ram + CHAINLOAD_HDR_OFFSET, 0, CHAINLOAD_HDR_SIZE);
    memcpy(ram + 0x2000, "STACKBOT", 8);
    assert(smp_old_vector_owned(locked));

    puts("old vector owned PASS");
    return 0;
}
'''
    compile_and_run(tmp_path, "smp-old-vector-owned", harness)
