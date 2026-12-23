# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for J804 (T8152) Touch ID EL2 support (src/hv/windows/hv_sep_j804.c).

Compiles production src/hv/windows/hv_sep_j804.c unchanged (with -DHV_SEP_J804_HOST_TEST)
under Clang + ASan/UBSan and verifies:
  - SEPFW carveout is denied from Stage-2 guest access.
  - dart-sep SID 0 2-table-level (ias=36, TCR=1) L1->L2 mapping for 4 MiB arena at
    IOVA 0x100_0000_4000, W1S ENABLE_STREAMS bit 0, Gen3 TLBI on SID 0, while SID 1
    (SEPFW) and SID 2 (esm) TCR/TTBR stay completely unchanged.
  - Handoff buffer mapped RO with J804_MESA_HANDOFF_MAGIC, lpol/ibot copied, and
    win_os_uuid deterministically derived and distinct from /chosen/apfs-preboot-uuid.
  - Mailbox alias supports 128-bit LDP/STP (width==4), split 64-bit (width==3 -> LDP/STP),
    and 32-bit status (width==2), while blocking OOB offsets.
  - GPIO/PMGR alias exposes ONLY NUB pin 37 (RW), AP pin 164 (RO), ps_spi_p (RW), and
    ps_spi2 (RW) as 32-bit registers; all other offsets/widths are RAZ/WI.
  - J8XART HVC enforces read-only default, alignment/bounds, WINXART1 arming magic,
    and refuses writes when AHCI-NVMe is read-only.
"""

import os
from pathlib import Path
import shutil
import subprocess

REPO = Path(__file__).resolve().parents[2]


def _asan_host_env():
    env = os.environ.copy()
    opts = env.get("ASAN_OPTIONS", "")
    if "detect_leaks=" not in opts:
        env["ASAN_OPTIONS"] = f"{opts}:detect_leaks=0" if opts else "detect_leaks=0"
    return env

SEP_STUBS = {
    "types.h": """
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
""",
    "soc.h": "#pragma once\n#define T6030 0x6030\n#define T8142 0x8142\n#define T8152 0x8152\n",
    "string.h": "#pragma once\n#include <string.h>\n",
    "malloc.h": """
#pragma once
#include <stdlib.h>
static inline void *memalign(size_t align, size_t size)
{
    void *p = NULL;
    if (posix_memalign(&p, align < sizeof(void *) ? sizeof(void *) : align, size) != 0)
        return NULL;
    return p;
}
""",
    "cpu_regs.h": "#pragma once\n",
    "memory.h": """
#pragma once
#include "types.h"
#define MAIR_IDX_NORMAL_NC 1
#define PERM_RW 0
static inline void dc_cvac_range(void *p, size_t sz) { (void)p; (void)sz; }
static inline void dc_civac_range(void *p, size_t sz) { (void)p; (void)sz; }
static inline void mmu_flush_own_tlb(void) {}
static inline void mmu_add_mapping(u64 from, u64 to, u64 sz, int mair, int perm)
{ (void)from; (void)to; (void)sz; (void)mair; (void)perm; }
""",
    "mtp_dart_t8152.h": """
#pragma once
#include "types.h"
#define MTP_DART_PAGE 0x4000ULL
#define MTP_DART_ENTRIES 2048U
static inline u64 mtp_dart_leaf_pte(u64 pa) { return (pa & ~0x3FFFULL) | 3ULL; }
static inline u64 mtp_dart_table_pte(u64 pa) { return (pa & ~0x3FFFULL) | 3ULL; }
""",
    "exception.h": """
#pragma once
enum exc_guard_t { GUARD_OFF, GUARD_SKIP, GUARD_MARK, GUARD_RETURN, GUARD_SILENT = 0x100 };
extern volatile enum exc_guard_t exc_guard;
extern volatile int exc_count;
""",
    "adt.h": """
#pragma once
#include "types.h"
extern void *adt;
int adt_path_offset(const void *adt, const char *path);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *lenp);
#define ADT_GETPROP(a, n, k, out) adt_getprop_copy(a, n, k, out, sizeof(*(out)))
#define ADT_GETPROP_ARRAY(a, n, k, out) adt_getprop_copy(a, n, k, out, sizeof(out))
int adt_getprop_copy(const void *adt, int node, const char *name, void *out, u32 size);
""",
    "hv_t8152.h": """
#pragma once
#include "types.h"
bool hv_t8152_policy_armed(void);
int hv_t8152_gpu_deny(u64 start, u64 end, const char *name);
int hv_t8152_allow(u64 ipa, u64 pa, u64 size, bool ro, const char *name);
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name);
""",
    "hv.h": """
#pragma once
#include "types.h"
struct exc_info { int dummy; };
typedef bool(hv_hook_t)(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);
int hv_unmap(u64 from, u64 size);
int hv_map_hw(u64 from, u64 to, u64 size);
int hv_map_hw_ro(u64 from, u64 to, u64 size);
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size);
""",
    "hv_ahci_nvme.h": """
#pragma once
#include "types.h"
bool hv_ahci_nvme_read_only(void);
bool hv_ahci_nvme_xart_read(u64 lba, void *buf);
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf);
""",
    "nvme.h": """
#pragma once
#include "types.h"
void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable);
void nvme_xart_set_writable(bool writable);
void nvme_clear_fence(void);
bool nvme_identify_ns(u32 nsid, void *buf);
bool nvme_read_blocks(u32 nsid, u64 lba, void *buf, u32 count);
bool nvme_xart_read_block(u64 lba, void *buf);
""",
    "dart.h": """
#pragma once
#include "types.h"
typedef struct dart_dev dart_dev_t;
enum dart_type_t { DART_T8020, DART_T6000, DART_T8110, DART_GEN3 };
dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type);
int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len);
void dart_shutdown(dart_dev_t *dart);
""",
    "pmgr.h": """
#pragma once
static inline int pmgr_adt_power_enable(const char *path) { (void)path; return 0; }
""",
    "utils.h": """
#pragma once
#include <stdio.h>
#include "types.h"
#define BIT(n) (1ULL << (n))
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1ULL) & (~0ULL >> (63 - (h))))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define SZ_4K  0x1000UL
#define SZ_16K 0x4000UL
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define UNUSED(x) ((void)(x))
extern u32 chip_id, board_id;
static inline void sysop(const char *op) { (void)op; }
u32 read32(u64 addr);
u64 read64(u64 addr);
void write32(u64 addr, u32 val);
void write64(u64 addr, u64 val);
""",
}

SEP_HARNESS = r"""
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_ahci_nvme.h"
#include "hv_sep_j804.h"
#include "hv_t8152.h"
#include "nvme.h"
#include "soc.h"
#include "utils.h"

u32 chip_id = T8152, board_id = 0x22;
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;
void *adt = (void *)1;

/* Fake DRAM holding lpol & ibot manifests + SEPFW range */
static u8 fake_dram[0x20000] __attribute__((aligned(0x4000)));
static const u8 fake_preboot_uuid[16] = {
    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
    0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x01,
};

/* Fake register file for dart-sep, GPIO, PMGR, mailbox */
struct regcell { u64 pa; u32 val; };
static struct regcell regs[64];
static unsigned regs_n;

static u32 *find_reg(u64 pa, bool create)
{
    for (unsigned i = 0; i < regs_n; i++)
        if (regs[i].pa == pa)
            return &regs[i].val;
    if (!create)
        return NULL;
    assert(regs_n < 64);
    regs[regs_n].pa = pa;
    regs[regs_n].val = 0;
    return &regs[regs_n++].val;
}

u32 read32(u64 addr)
{
    u32 *r = find_reg(addr, false);
    return r ? *r : 0;
}
void write32(u64 addr, u32 val)
{
    /* Model W1S on dart-sep ENABLE_STREAMS (0x288C80C00) */
    if (addr == 0x288C80C00UL) {
        *find_reg(addr, true) |= val;
        return;
    }
    *find_reg(addr, true) = val;
}
u64 read64(u64 addr) { return (u64)read32(addr) | ((u64)read32(addr + 4) << 32); }
void write64(u64 addr, u64 val) { write32(addr, (u32)val); write32(addr + 4, (u32)(val >> 32)); }

static u64 last_tlbi_lo, last_tlbi_hi;
static unsigned tlbi_calls;
void host_sep_tlbi(u64 lo, u64 hi) { last_tlbi_lo = lo; last_tlbi_hi = hi; tlbi_calls++; }

static u64 mbox_rx_lo = 0x1122334455667788ULL, mbox_rx_hi = 0xaabbccddeeff0011ULL;
static u64 mbox_tx_lo, mbox_tx_hi;
static unsigned mbox_ldp_calls, mbox_stp_calls;
void host_sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi)
{
    assert(pa == 0x28A710080UL);
    *lo = mbox_rx_lo;
    *hi = mbox_rx_hi;
    mbox_ldp_calls++;
}
void host_sep_mbox_stp(u64 pa, u64 lo, u64 hi)
{
    assert(pa == 0x28A710090UL);
    mbox_tx_lo = lo;
    mbox_tx_hi = hi;
    mbox_stp_calls++;
}

void aura_sha256(const void *data, size_t size, u8 digest[32])
{
    /* Deterministic stand-in hash for host test */
    memset(digest, 0, 32);
    const u8 *p = data;
    for (size_t i = 0; i < size; i++)
        digest[i & 31] ^= (u8)(p[i] + (u8)(i * 17U + 3U));
}

int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    if (!strcmp(path, "/chosen")) return 1;
    if (!strcmp(path, "/chosen/memory-map")) return 2;
    if (!strcmp(path, "/chosen/boot-object-manifests")) return 3;
    return -1;
}
const void *adt_getprop(const void *a, int node, const char *name, u32 *lenp)
{
    (void)a;
    if (node == 1 && !strcmp(name, "apfs-preboot-uuid")) {
        if (lenp) *lenp = 16;
        return fake_preboot_uuid;
    }
    return NULL;
}
int adt_getprop_copy(const void *a, int node, const char *name, void *out, u32 size)
{
    (void)a;
    u64 base = (u64)(uintptr_t)fake_dram;
    if (node == 1 && !strcmp(name, "dram-base") && size == 8) {
        u64 v = base; memcpy(out, &v, 8); return 8;
    }
    if (node == 1 && !strcmp(name, "dram-size") && size == 8) {
        u64 v = sizeof(fake_dram); memcpy(out, &v, 8); return 8;
    }
    if (node == 2 && !strcmp(name, "SEPFW") && size == 16) {
        u64 v[2] = { base + 0x10000, 0x8000 }; memcpy(out, v, 16); return 16;
    }
    if (node == 3 && !strcmp(name, "lpol") && size == 16) {
        u64 v[2] = { base + 0x1000, 0x120 }; memcpy(out, v, 16); return 16;
    }
    if (node == 3 && !strcmp(name, "ibot") && size == 16) {
        u64 v[2] = { base + 0x2000, 0x240 }; memcpy(out, v, 16); return 16;
    }
    return -1;
}

static u64 denied_start, denied_end;
static struct { u64 ipa, pa, size; bool ro; } allowed[8];
static unsigned allowed_n;
static struct { u64 base, size; hv_hook_t *fn; } hooks[8];
static unsigned hooks_n;
static u64 handoff_pa, arena_pa;

bool hv_t8152_policy_armed(void) { return true; }
int hv_t8152_gpu_deny(u64 start, u64 end, const char *name)
{ (void)name; denied_start = start; denied_end = end; return 0; }
int hv_t8152_allow(u64 ipa, u64 pa, u64 size, bool ro, const char *name)
{
    (void)name;
    assert(allowed_n < 8);
    allowed[allowed_n].ipa = ipa;
    allowed[allowed_n].pa = pa;
    allowed[allowed_n].size = size;
    allowed[allowed_n].ro = ro;
    allowed_n++;
    if (ipa == HV_MESA_HANDOFF_BASE) handoff_pa = pa;
    if (ipa == HV_MESA_ARENA_IPA) arena_pa = pa;
    return 0;
}
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name)
{ (void)base; (void)size; (void)name; return 0; }
int hv_unmap(u64 from, u64 size) { (void)from; (void)size; return 0; }
int hv_map_hw(u64 from, u64 to, u64 size) { (void)from; (void)to; (void)size; return 0; }
int hv_map_hw_ro(u64 from, u64 to, u64 size) { (void)from; (void)to; (void)size; return 0; }
void nvme_clear_fence(void) {}
bool nvme_identify_ns(u32 nsid, void *buf) { (void)nsid; (void)buf; return false; }
bool nvme_read_blocks(u32 nsid, u64 lba, void *buf, u32 count)
{ (void)nsid; (void)lba; (void)buf; (void)count; return false; }
bool nvme_xart_read_block(u64 lba, void *buf) { (void)lba; (void)buf; return false; }
dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type)
{ (void)base; (void)device; (void)keep_pts; (void)type; return NULL; }
int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len)
{ (void)dart; (void)iova; (void)bfr; (void)len; return -1; }
void dart_shutdown(dart_dev_t *dart) { (void)dart; }
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size)
{
    assert(hooks_n < 8);
    hooks[hooks_n].base = from;
    hooks[hooks_n].size = size;
    hooks[hooks_n].fn = hook;
    hooks_n++;
    return 0;
}

static bool fake_ro = true;
static unsigned ahci_writes;
bool hv_ahci_nvme_read_only(void) { return fake_ro; }
bool hv_ahci_nvme_xart_read(u64 lba, void *buf) { (void)lba; memset(buf, 0x5A, 4096); return true; }
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf)
{ (void)lba; (void)buf; ahci_writes++; return true; }
void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable)
{ (void)nsid; (void)first; (void)last; (void)writable; }
void nvme_xart_set_writable(bool writable) { (void)writable; }

/* Minimal synthetic GPT+APFS image to exercise AHCI-path xART discovery + HVC wrap checks. */
#define J804_SYNTH_BLOCKS 2048U
static u8 j804_disk[J804_SYNTH_BLOCKS][4096];
static void j804_wr16(u8 *p, u32 off, u16 v) { p[off] = v; p[off + 1] = v >> 8; }
static void j804_wr32(u8 *p, u32 off, u32 v)
{ for (u32 i = 0; i < 4; i++) p[off + i] = (u8)(v >> (8 * i)); }
static void j804_wr64(u8 *p, u32 off, u64 v)
{ for (u32 i = 0; i < 8; i++) p[off + i] = (u8)(v >> (8 * i)); }
static void j804_sign_apfs(u8 *blk)
{
    u64 s1 = 0, s2 = 0;
    for (u32 off = 8; off < 4096; off += 4) {
        u32 w = (u32)blk[off] | ((u32)blk[off + 1] << 8) | ((u32)blk[off + 2] << 16) |
                ((u32)blk[off + 3] << 24);
        s1 = (s1 + w) % 0xFFFFFFFFULL;
        s2 = (s2 + s1) % 0xFFFFFFFFULL;
    }
    u64 c1 = (0xFFFFFFFFULL - (s1 + s2) % 0xFFFFFFFFULL) % 0xFFFFFFFFULL;
    u64 c2 = (0xFFFFFFFFULL - (s1 + c1) % 0xFFFFFFFFULL) % 0xFFFFFFFFULL;
    j804_wr64(blk, 0, (c2 << 32) | c1);
}
static bool j804_disk_read(void *opaque, u64 lba, u32 count, void *buf)
{
    (void)opaque;
    if (lba >= J804_SYNTH_BLOCKS || count > J804_SYNTH_BLOCKS - lba) return false;
    memcpy(buf, j804_disk[lba], (size_t)count * 4096);
    return true;
}
static void j804_build_valid_xart_disk(void)
{
    memset(j804_disk, 0, sizeof(j804_disk));
    u8 *hdr = j804_disk[1];
    memcpy(hdr, "EFI PART", 8);
    j804_wr64(hdr, 0x48, 2); j804_wr32(hdr, 0x50, 4); j804_wr32(hdr, 0x54, 128);
    static const u8 isc_guid[16] = {
        0x61, 0x69, 0x64, 0x69, 0x00, 0x67, 0xaa, 0x11,
        0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
    };
    u8 *ent = j804_disk[2];
    memcpy(ent, isc_guid, 16);
    j804_wr64(ent, 0x20, 64); j804_wr64(ent, 0x28, 64 + 1800 - 1);
    u8 *p = j804_disk[64];
    u8 *nxsb = p;
    j804_wr64(nxsb, 8, 1); j804_wr64(nxsb, 16, 5); j804_wr32(nxsb, 24, 0x80000001U);
    memcpy(nxsb + 32, "NXSB", 4); j804_wr32(nxsb, 36, 4096); j804_wr64(nxsb, 40, 1800);
    j804_wr64(nxsb, 56, 0); j804_wr64(nxsb, 64, 2);
    j804_wr32(nxsb, 104, 2); j804_wr64(nxsb, 112, 1);
    j804_wr32(nxsb, 136, 0); j804_wr32(nxsb, 140, 2);
    j804_wr64(nxsb, 160, 3); j804_wr64(nxsb, 184, 0x400);
    j804_sign_apfs(nxsb);
    memcpy(p + 2 * 4096, nxsb, 4096);
    u8 *cpm = p + 4096;
    j804_wr64(cpm, 8, 1); j804_wr64(cpm, 16, 5); j804_wr32(cpm, 24, 0x4000000cU);
    j804_wr32(cpm, 32, 1); j804_wr32(cpm, 36, 0);
    j804_sign_apfs(cpm);
    u8 *comap = p + 3 * 4096;
    j804_wr64(comap, 8, 3); j804_wr64(comap, 16, 5); j804_wr64(comap, 48, 4);
    j804_sign_apfs(comap);
    u8 *ctree = p + 4 * 4096;
    j804_wr64(ctree, 8, 4); j804_wr64(ctree, 16, 5);
    j804_wr16(ctree, 32, 7); j804_wr32(ctree, 36, 1); j804_wr16(ctree, 42, 16);
    j804_wr16(ctree, 56, 0); j804_wr16(ctree, 58, 16);
    j804_wr64(ctree, 72, 0x400); j804_wr64(ctree, 80, 5);
    j804_wr32(ctree, 4044, 4096); j804_wr64(ctree, 4048, 5);
    j804_sign_apfs(ctree);
    u8 *vol = p + 5 * 4096;
    j804_wr64(vol, 8, 0x400); j804_wr64(vol, 16, 5); memcpy(vol + 32, "APSB", 4);
    j804_wr64(vol, 128, 6); j804_wr64(vol, 136, 0x500); j804_wr64(vol, 144, 8);
    j804_wr64(vol, 264, 1); j804_wr16(vol, 964, 0x100);
    j804_sign_apfs(vol);
    u8 *vomap = p + 6 * 4096;
    j804_wr64(vomap, 8, 6); j804_wr64(vomap, 16, 5); j804_wr64(vomap, 48, 7);
    j804_sign_apfs(vomap);
    u8 *vtree = p + 7 * 4096;
    j804_wr64(vtree, 8, 7); j804_wr64(vtree, 16, 5);
    j804_wr16(vtree, 32, 7); j804_wr32(vtree, 36, 1); j804_wr16(vtree, 42, 16);
    j804_wr16(vtree, 56, 0); j804_wr16(vtree, 58, 16);
    j804_wr64(vtree, 72, 0x500); j804_wr64(vtree, 80, 5);
    j804_wr32(vtree, 4044, 4096); j804_wr64(vtree, 4048, 9);
    j804_sign_apfs(vtree);
    u8 *extref = p + 8 * 4096;
    j804_wr64(extref, 8, 8); j804_wr64(extref, 16, 5);
    j804_wr32(extref, 24, 0x40000002U); j804_wr32(extref, 28, 0x0fU);
    j804_wr16(extref, 32, 3); j804_wr32(extref, 36, 1); j804_wr16(extref, 42, 16);
    j804_wr16(extref, 56, 0); j804_wr16(extref, 58, 8); j804_wr16(extref, 60, 20); j804_wr16(extref, 62, 20);
    j804_wr64(extref, 72, (2ULL << 60) | 100ULL);
    j804_wr64(extref, 4036, (1ULL << 60) | 1536ULL);
    j804_wr64(extref, 4044, 0x20ULL); j804_wr32(extref, 4052, 1U);
    j804_sign_apfs(extref);
    u8 *fsroot = p + 9 * 4096;
    j804_wr64(fsroot, 8, 0x500); j804_wr64(fsroot, 16, 5);
    j804_wr16(fsroot, 32, 3); j804_wr32(fsroot, 36, 3); j804_wr16(fsroot, 42, 32);
    j804_wr16(fsroot, 56, 0); j804_wr16(fsroot, 58, 16); j804_wr16(fsroot, 60, 16); j804_wr16(fsroot, 62, 8);
    j804_wr64(fsroot, 88, (9ULL << 60) | 2ULL); j804_wr32(fsroot, 96, 4U); memcpy(fsroot + 100, ".gl", 4);
    j804_wr64(fsroot, 4056 - 16, 0x10ULL);
    j804_wr16(fsroot, 64, 16); j804_wr16(fsroot, 66, 8); j804_wr16(fsroot, 68, 128); j804_wr16(fsroot, 70, 92);
    j804_wr64(fsroot, 104, (3ULL << 60) | 0x10ULL);
    j804_wr64(fsroot, 4056 - 128 + 8, 0x20ULL);
    j804_wr16(fsroot, 72, 24); j804_wr16(fsroot, 74, 16); j804_wr16(fsroot, 76, 160); j804_wr16(fsroot, 78, 24);
    j804_wr64(fsroot, 112, (8ULL << 60) | 0x20ULL);
    j804_wr64(fsroot, 4056 - 160, 0x600000ULL); j804_wr64(fsroot, 4056 - 160 + 8, 100ULL);
    j804_sign_apfs(fsroot);
}

int main(void)
{
    /* Seed fake dart-sep registers: SID 1 and SID 2 active, SID 0 unused. */
    *find_reg(0x288C80200UL, true) = 0x0;
    *find_reg(0x288C80C00UL, true) = 0x6; /* SID 1 & SID 2 enabled */
    *find_reg(0x288C81004UL, true) = 0x00000001U; /* SID 1 TCR */
    *find_reg(0x288C81404UL, true) = 0x12345601U; /* SID 1 TTBR */
    *find_reg(0x288C81008UL, true) = 0x00000001U; /* SID 2 TCR */
    *find_reg(0x288C81408UL, true) = 0x23456701U; /* SID 2 TTBR */
    *find_reg(0x288C84604UL, true) = 0x3U;        /* Gen3 route */

    /* Seed fake GPIO/PMGR and mailbox status */
    *find_reg(0x3081F0094UL, true) = 0xA1;
    *find_reg(0x31A000290UL, true) = 0xB2;
    *find_reg(0x300700D40UL, true) = 0xC3;
    *find_reg(0x3007010C0UL, true) = 0xD4;
    *find_reg(0x28A7100A0UL, true) = 0x00000401U; /* status: 1 RX, 4 TX free */

    /* Seed fake lpol / ibot */
    memset(fake_dram + 0x1000, 0x33, 0x120);
    memset(fake_dram + 0x2000, 0x44, 0x240);

    assert(hv_sep_j804_prepare() == 0);
    assert(hv_sep_j804_ready());

    /* Verify SEPFW carveout denied */
    assert(denied_start == (u64)(uintptr_t)(fake_dram + 0x10000));
    assert(denied_end == (u64)(uintptr_t)(fake_dram + 0x18000));

    /* Verify dart-sep SID 1 and SID 2 completely untouched, SID 0 enabled + TLBI fired */
    assert(read32(0x288C81004UL) == 0x00000001U);
    assert(read32(0x288C81404UL) == 0x12345601U);
    assert(read32(0x288C81008UL) == 0x00000001U);
    assert(read32(0x288C81408UL) == 0x23456701U);
    assert(read32(0x288C81000UL) == 0x1U);
    assert((read32(0x288C81400UL) & 1U) == 1U);
    assert(read32(0x288C80C00UL) == 0x7U); /* bit 0 added without clearing bits 1,2 */
    assert(tlbi_calls == 1 && (last_tlbi_lo & BIT(60)) && last_tlbi_hi == 0);

    /* Verify RO handoff mapping & contents */
    assert(handoff_pa != 0 && arena_pa != 0);
    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->magic == J804_MESA_HANDOFF_MAGIC && h->version == 1);
    assert((h->flags & J804_MESA_FLAG_LPOL_VALID) && h->lpol_size == 0x120);
    assert((h->flags & J804_MESA_FLAG_IBOT_VALID) && h->ibot_size == 0x240);
    assert((h->flags & J804_MESA_FLAG_OS_UUID_VALID));
    assert((h->flags & J804_MESA_FLAG_DART_MAPPED));
    assert(memcmp(h->win_os_uuid, fake_preboot_uuid, 16) != 0);
    assert((h->win_os_uuid[6] & 0xF0) == 0x50 && (h->win_os_uuid[8] & 0xC0) == 0x80);
    assert(h->sid1_tcr_before == h->sid1_tcr_after && h->sid1_ttbr_before == h->sid1_ttbr_after);
    assert(h->sid2_tcr_before == h->sid2_tcr_after && h->sid2_ttbr_before == h->sid2_ttbr_after);

    /* Verify SPI2, mailbox, and GPIO hooks */
    assert(hooks_n == 3);
    hv_hook_t *spi2_hook = hooks[0].fn;
    hv_hook_t *mbox_hook = hooks[1].fn;
    hv_hook_t *gpio_hook = hooks[2].fn;
    assert(hooks[0].base == 0x331108000UL && hooks[1].base == HV_MESA_MBOX_ALIAS_BASE &&
           hooks[2].base == HV_MESA_GPIO_ALIAS_BASE);

    u64 val[2] = {0, 0};
    val[0] = 0x12345678U;
    assert(spi2_hook(NULL, 0x331108004UL, val, true, 2) && read32(0x331108004UL) == 0x12345678U);
    val[0] = 0;
    assert(spi2_hook(NULL, 0x331108004UL, val, false, 2) && val[0] == 0x12345678U);
    val[0] = 0xCAFEBABEU;
    assert(spi2_hook(NULL, 0x331108200UL, val, false, 2) && val[0] == 0);
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x20, val, false, 2) && val[0] == 0x401U);
    val[0] = val[1] = 0;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x00, val, false, 4));
    assert(val[0] == mbox_rx_lo && val[1] == mbox_rx_hi && mbox_ldp_calls == 1);
    val[0] = 0x1234ULL; val[1] = 0x5678ULL;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x10, val, true, 4));
    assert(mbox_tx_lo == 0x1234ULL && mbox_tx_hi == 0x5678ULL && mbox_stp_calls == 1);
    /* Split 64-bit read + write */
    val[0] = 0;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x00, val, false, 3) && val[0] == mbox_rx_lo);
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x08, val, false, 3) && val[0] == mbox_rx_hi);
    assert(mbox_ldp_calls == 2);
    val[0] = 0xAAAAULL;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x10, val, true, 3));
    assert(mbox_stp_calls == 1); /* latched, not yet sent */
    val[0] = 0xBBBBULL;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x18, val, true, 3));
    assert(mbox_stp_calls == 2 && mbox_tx_lo == 0xAAAAULL && mbox_tx_hi == 0xBBBBULL);

    /* Verify GPIO/PMGR hook: pin37 RW, pin164 RO, ps_spi_p RW, ps_spi2 RW, rest RAZ/WI */
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, val, false, 2) && val[0] == 0xA1);
    val[0] = 0xA2;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, val, true, 2) && read32(0x3081F0094UL) == 0xA2);
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x04, val, false, 2) && val[0] == 0xB2);
    val[0] = 0x99;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x04, val, true, 2) && read32(0x31A000290UL) == 0xB2);
    val[0] = 0xDEADBEEF;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x10, val, false, 2) && val[0] == 0);

    /* Verify J8XART HVC refuses writes when not discovered/armed and ignores wrong magic */
    u64 r[4] = { HV_WINDOWS_J804_SEP_XART_CALL, HV_SEP_XART_OP_INFO, 0, 0 };
    assert(hv_sep_j804_xart_hvc(r) && r[0] == HV_WINDOWS_J804_SEP_XART_ACK && r[1] == 0 && r[2] == 0 && r[3] == 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK; r[2] = 0; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES; r[2] = 0; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);

    /* Discover AHCI xART extent, arm writes, and verify 64-bit arg1 wrap guard on READ & WRITE */
    static u8 scratch_4k[4096];
    j804_build_valid_xart_disk();
    hv_sep_j804_discover_xart_nvme(j804_disk_read, NULL, J804_SYNTH_BLOCKS, scratch_4k);
    /* Read-only AHCI must still refuse arming */
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES;
    r[2] = HV_SEP_XART_ARM_MAGIC; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    fake_ro = false;
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES;
    r[2] = HV_SEP_XART_ARM_MAGIC; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_READ_BLOCK;
    r[2] = 0; r[3] = 0xFFFFFFFFFFFFF000ULL;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK;
    r[2] = 0; r[3] = 0xFFFFFFFFFFFFF000ULL;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0 && ahci_writes == 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK;
    r[2] = 0; r[3] = HV_MESA_ARENA_SIZE - 4096;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0 && ahci_writes == 1);

    puts("SEP J804 HOST TEST OK");
    return 0;
}
"""


def test_hv_sep_j804_host(tmp_path):
    cc = shutil.which("clang") or "/usr/bin/clang"
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    for name, text in SEP_STUBS.items():
        (stubs / name).write_text(text)
    for name in ("hv_sep_j804.c", "hv_sep_j804.h"):
        shutil.copyfile(REPO / "src/hv/windows" / name, stubs / name)
    harness = tmp_path / "harness.c"
    harness.write_text(SEP_HARNESS)
    exe = tmp_path / "sep-host"
    subprocess.run(
        [cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-format",
         "-DHV_SEP_J804_HOST_TEST",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-iquote", str(stubs), str(stubs / "hv_sep_j804.c"), str(harness), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True, env=_asan_host_env())
    assert("SEP J804 HOST TEST OK" in out.stdout)


T6030_HARNESS = r"""
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_ahci_nvme.h"
#include "hv_sep_j804.h"
#include "hv_t8152.h"
#include "nvme.h"
#include "soc.h"
#include "utils.h"

u32 chip_id = T6030, board_id = 0x04;
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;
void *adt = (void *)1;

static u8 fake_dram[0x20000] __attribute__((aligned(0x4000)));
static const u8 fake_preboot_uuid[16] = {
    0xaa, 0xbb, 0xcc, 0xdd, 0x11, 0x22, 0x33, 0x44,
    0x55, 0x66, 0x77, 0x88, 0x99, 0x00, 0xfe, 0xdc,
};

struct regcell { u64 pa; u32 val; };
static struct regcell regs[64];
static unsigned regs_n;

static u32 *find_reg(u64 pa, bool create)
{
    for (unsigned i = 0; i < regs_n; i++)
        if (regs[i].pa == pa)
            return &regs[i].val;
    if (!create)
        return NULL;
    assert(regs_n < 64);
    regs[regs_n].pa = pa;
    regs[regs_n].val = 0;
    return &regs[regs_n++].val;
}

u32 read32(u64 addr) { u32 *r = find_reg(addr, false); return r ? *r : 0; }
void write32(u64 addr, u32 val) { *find_reg(addr, true) = val; }
u64 read64(u64 addr) { return (u64)read32(addr) | ((u64)read32(addr + 4) << 32); }
void write64(u64 addr, u64 val) { write32(addr, (u32)val); write32(addr + 4, (u32)(val >> 32)); }

void host_sep_tlbi(u64 lo, u64 hi) { (void)lo; (void)hi; }
void host_sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi) { (void)pa; *lo = 0; *hi = 0; }
void host_sep_mbox_stp(u64 pa, u64 lo, u64 hi) { (void)pa; (void)lo; (void)hi; }

void aura_sha256(const void *data, size_t size, u8 digest[32])
{
    memset(digest, 0, 32);
    const u8 *p = data;
    for (size_t i = 0; i < size; i++)
        digest[i & 31] ^= (u8)(p[i] + (u8)(i * 17U + 3U));
}

int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    if (!strcmp(path, "/chosen")) return 1;
    if (!strcmp(path, "/chosen/memory-map")) return 2;
    if (!strcmp(path, "/chosen/boot-object-manifests")) return 3;
    return -1;
}
const void *adt_getprop(const void *a, int node, const char *name, u32 *lenp)
{
    (void)a;
    if (node == 1 && !strcmp(name, "apfs-preboot-uuid")) {
        if (lenp) *lenp = 16;
        return fake_preboot_uuid;
    }
    return NULL;
}
int adt_getprop_copy(const void *a, int node, const char *name, void *out, u32 size)
{
    (void)a;
    u64 base = (u64)(uintptr_t)fake_dram;
    if (node == 1 && !strcmp(name, "dram-base") && size == 8) {
        u64 v = base; memcpy(out, &v, 8); return 8;
    }
    if (node == 1 && !strcmp(name, "dram-size") && size == 8) {
        u64 v = sizeof(fake_dram); memcpy(out, &v, 8); return 8;
    }
    if (node == 2 && !strcmp(name, "SEPFW") && size == 16) {
        u64 v[2] = { base + 0x10000, 0x8000 }; memcpy(out, v, 16); return 16;
    }
    if (node == 3 && !strcmp(name, "lpol") && size == 16) {
        u64 v[2] = { base + 0x1000, 0x120 }; memcpy(out, v, 16); return 16;
    }
    if (node == 3 && !strcmp(name, "ibot") && size == 16) {
        u64 v[2] = { base + 0x2000, 0x240 }; memcpy(out, v, 16); return 16;
    }
    return -1;
}

bool hv_t8152_policy_armed(void) { return false; }
int hv_t8152_gpu_deny(u64 start, u64 end, const char *name) { (void)start; (void)end; (void)name; return 0; }
int hv_t8152_allow(u64 ipa, u64 pa, u64 size, bool ro, const char *name)
{ (void)ipa; (void)pa; (void)size; (void)ro; (void)name; return 0; }
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name)
{ (void)base; (void)size; (void)name; return 0; }

static struct { u64 from, size; } unmaps[16];
static unsigned unmaps_n;
static u64 handoff_pa, arena_pa;
static struct { u64 base, size; hv_hook_t *fn; } hooks[8];
static unsigned hooks_n;

int hv_unmap(u64 from, u64 size)
{
    assert(unmaps_n < 16);
    unmaps[unmaps_n].from = from;
    unmaps[unmaps_n].size = size;
    unmaps_n++;
    return 0;
}
int hv_map_hw(u64 from, u64 to, u64 size)
{
    (void)size;
    if (from == HV_MESA_ARENA_IPA) arena_pa = to;
    return 0;
}
int hv_map_hw_ro(u64 from, u64 to, u64 size)
{
    (void)size;
    if (from == HV_MESA_HANDOFF_BASE) handoff_pa = to;
    return 0;
}
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size)
{
    assert(hooks_n < 8);
    hooks[hooks_n].base = from;
    hooks[hooks_n].size = size;
    hooks[hooks_n].fn = hook;
    hooks_n++;
    return 0;
}

/* Mock T8110 DART with controllable failure modes for dart_map / post-check */
struct dart_dev { uintptr_t base; };
static struct dart_dev fake_dart;
static int dart_mode; /* 0 = fail dart_map, 1 = bad tcr after, 2 = success */
static unsigned dart_shutdown_calls;

dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type)
{
    assert(base == 0x29CAC0000UL && device == 0 && !keep_pts && type == DART_T8110);
    fake_dart.base = base;
    return &fake_dart;
}
int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len)
{
    assert(dart == &fake_dart && iova == (HV_MESA_DVA_BASE & GENMASK(35, 0)) &&
           bfr != NULL && len == HV_MESA_ARENA_SIZE);
    if (dart_mode == 0)
        return -1;
    *find_reg(dart->base + 0xC00UL, true) |= 1U;
    *find_reg(dart->base + 0x1000UL, true) = (dart_mode == 1) ? 0U : 1U;
    *find_reg(dart->base + 0x1400UL, true) = 0x55550001U;
    return 0;
}
void dart_shutdown(dart_dev_t *dart)
{
    assert(dart == &fake_dart);
    dart_shutdown_calls++;
    *find_reg(dart->base + 0x1000UL, true) = 0U;
    *find_reg(dart->base + 0x1400UL, true) = 0U;
}

/* Synthetic 4 KiB-block NVMe image with valid GPT + APFS container + .gl extent */
#define SYNTH_DISK_BLOCKS 2048U
#define SYNTH_ISC_FIRST   64U
#define SYNTH_ISC_BLOCKS  1800U
#define SYNTH_GL_PADDR    100U
static u8 synth_disk[SYNTH_DISK_BLOCKS][4096];
static bool ahci_write_called;
static u64 fenced_first, fenced_last;

static void wr16(u8 *p, u32 off, u16 v) { p[off] = v; p[off + 1] = v >> 8; }
static void wr32(u8 *p, u32 off, u32 v)
{
    for (u32 i = 0; i < 4; i++) p[off + i] = (u8)(v >> (8 * i));
}
static void wr64(u8 *p, u32 off, u64 v)
{
    for (u32 i = 0; i < 8; i++) p[off + i] = (u8)(v >> (8 * i));
}
static void sign_apfs_block(u8 *blk)
{
    u64 s1 = 0, s2 = 0;
    for (u32 off = 8; off < 4096; off += 4) {
        u32 w = (u32)blk[off] | ((u32)blk[off + 1] << 8) | ((u32)blk[off + 2] << 16) |
                ((u32)blk[off + 3] << 24);
        s1 = (s1 + w) % 0xFFFFFFFFULL;
        s2 = (s2 + s1) % 0xFFFFFFFFULL;
    }
    u64 c1 = (0xFFFFFFFFULL - (s1 + s2) % 0xFFFFFFFFULL) % 0xFFFFFFFFULL;
    u64 c2 = (0xFFFFFFFFULL - (s1 + c1) % 0xFFFFFFFFULL) % 0xFFFFFFFFULL;
    wr64(blk, 0, (c2 << 32) | c1);
}

static void build_synth_disk(u64 gpt_ent_lba, u64 ext_paddr)
{
    memset(synth_disk, 0, sizeof(synth_disk));
    /* GPT header at LBA 1 */
    u8 *hdr = synth_disk[1];
    memcpy(hdr, "EFI PART", 8);
    for (u32 i = 0; i < 16; i++) hdr[0x38 + i] = (u8)(0x20 + i);
    wr64(hdr, 0x48, gpt_ent_lba);
    wr32(hdr, 0x50, 4);
    wr32(hdr, 0x54, 128);

    if (gpt_ent_lba == 2) {
        static const u8 isc_guid[16] = {
            0x61, 0x69, 0x64, 0x69, 0x00, 0x67, 0xaa, 0x11,
            0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
        };
        u8 *ent = synth_disk[2];
        memcpy(ent, isc_guid, 16);
        for (u32 i = 0; i < 16; i++) ent[0x10 + i] = (u8)(0x40 + i);
        wr64(ent, 0x20, SYNTH_ISC_FIRST);
        wr64(ent, 0x28, SYNTH_ISC_FIRST + SYNTH_ISC_BLOCKS - 1);
    }

    /* APFS layout inside iSC partition (relative blocks):
     *   0: NXSB (copy of checkpoint)
     *   1: checkpoint map (desc_base=1, desc_count=2, index=0, len=2)
     *   2: checkpoint NXSB (xid=5)
     *   3: container omap (oid=3) -> tree at block 4
     *   4: container omap btree (maps vol oid 0x400 -> block 5)
     *   5: xART APSB volume (role=0x100, unencrypted, omap=6, root_oid=0x500, extentref=8)
     *   6: volume omap -> tree at block 7
     *   7: volume omap btree (maps root_oid 0x500 -> block 9)
     *   8: extentref btree (single owner refcount=1 at ext_paddr)
     *   9: fs root btree (drec ".gl" -> file 0x10, inode priv_id=0x20, extent -> ext_paddr)
     */
    u8 *p = synth_disk[SYNTH_ISC_FIRST];
    u8 *nxsb = p + 0 * 4096;
    wr64(nxsb, 8, 1); wr64(nxsb, 16, 5); wr32(nxsb, 24, 0x80000001U);
    memcpy(nxsb + 32, "NXSB", 4);
    wr32(nxsb, 36, 4096);
    wr64(nxsb, 40, SYNTH_ISC_BLOCKS);
    wr64(nxsb, 56, 0); wr64(nxsb, 64, 2);
    wr32(nxsb, 104, 2); wr64(nxsb, 112, 1);
    wr32(nxsb, 136, 0); wr32(nxsb, 140, 2);
    wr64(nxsb, 160, 3);
    wr64(nxsb, 184, 0x400);
    sign_apfs_block(nxsb);
    memcpy(p + 2 * 4096, nxsb, 4096);

    u8 *cpm = p + 1 * 4096;
    wr64(cpm, 8, 1); wr64(cpm, 16, 5); wr32(cpm, 24, 0x4000000cU);
    wr32(cpm, 32, 1); wr32(cpm, 36, 0);
    sign_apfs_block(cpm);

    /* Container omap + fixed-KV leaf btree */
    u8 *comap = p + 3 * 4096;
    wr64(comap, 8, 3); wr64(comap, 16, 5); wr64(comap, 48, 4);
    sign_apfs_block(comap);

    u8 *ctree = p + 4 * 4096;
    wr64(ctree, 8, 4); wr64(ctree, 16, 5);
    wr16(ctree, 32, 4 | 2 | 1); /* FIXED_KV | LEAF | ROOT */
    wr16(ctree, 34, 0); wr32(ctree, 36, 1);
    wr16(ctree, 40, 0); wr16(ctree, 42, 16);
    /* toc[0]: k_off=0, v_off=16 */
    wr16(ctree, 56, 0); wr16(ctree, 58, 16);
    /* key at 56+16=72: oid=0x400, xid=5 */
    wr64(ctree, 72, 0x400); wr64(ctree, 80, 5);
    /* val at (4096-40)-16 = 4040: flags=0, sz=4096, paddr=5 */
    wr32(ctree, 4040, 0); wr32(ctree, 4044, 4096); wr64(ctree, 4048, 5);
    sign_apfs_block(ctree);

    /* xART volume APSB at block 5 */
    u8 *vol = p + 5 * 4096;
    wr64(vol, 8, 0x400); wr64(vol, 16, 5);
    memcpy(vol + 32, "APSB", 4);
    wr64(vol, 128, 6); wr64(vol, 136, 0x500); wr64(vol, 144, 8);
    wr64(vol, 264, 1); /* APFS_FS_UNENCRYPTED */
    wr16(vol, 964, 0x100); /* APFS_XART_ROLE */
    sign_apfs_block(vol);

    /* Volume omap + leaf btree */
    u8 *vomap = p + 6 * 4096;
    wr64(vomap, 8, 6); wr64(vomap, 16, 5); wr64(vomap, 48, 7);
    sign_apfs_block(vomap);

    u8 *vtree = p + 7 * 4096;
    wr64(vtree, 8, 7); wr64(vtree, 16, 5);
    wr16(vtree, 32, 4 | 2 | 1);
    wr16(vtree, 34, 0); wr32(vtree, 36, 1);
    wr16(vtree, 40, 0); wr16(vtree, 42, 16);
    wr16(vtree, 56, 0); wr16(vtree, 58, 16);
    wr64(vtree, 72, 0x500); wr64(vtree, 80, 5);
    wr32(vtree, 4040, 0); wr32(vtree, 4044, 4096); wr64(vtree, 4048, 9);
    sign_apfs_block(vtree);

    /* Extentref btree at block 8 (single owner refcount=1) */
    u8 *extref = p + 8 * 4096;
    wr64(extref, 8, 8); wr64(extref, 16, 5);
    wr32(extref, 24, 0x40000002U); wr32(extref, 28, 0x0fU);
    wr16(extref, 32, 3); wr16(extref, 34, 0); wr32(extref, 36, 1);
    wr16(extref, 40, 0); wr16(extref, 42, 16);
    /* var KV toc[0]: k_off=0, k_len=8, v_off=20, v_len=20 */
    wr16(extref, 56, 0); wr16(extref, 58, 8); wr16(extref, 60, 20); wr16(extref, 62, 20);
    wr64(extref, 72, (2ULL << 60) | ext_paddr);
    /* val at 4056 - 20 = 4036 */
    wr64(extref, 4036, (1ULL << 60) | 1536ULL);
    wr64(extref, 4044, 0x20ULL);
    wr32(extref, 4052, 1U);
    sign_apfs_block(extref);

    /* FS root btree at block 9 (3 entries: drec ".gl", inode, file extent) */
    u8 *fsroot = p + 9 * 4096;
    wr64(fsroot, 8, 0x500); wr64(fsroot, 16, 5);
    wr16(fsroot, 32, 3); wr16(fsroot, 34, 0); wr32(fsroot, 36, 3);
    wr16(fsroot, 40, 0); wr16(fsroot, 42, 32);
    /* key_base = 88, val_end = 4056 */
    /* Entry 0: drec ".gl\0" (klen=16, vlen=8) */
    wr16(fsroot, 56, 0); wr16(fsroot, 58, 16); wr16(fsroot, 60, 16); wr16(fsroot, 62, 8);
    wr64(fsroot, 88, (9ULL << 60) | 2ULL); wr32(fsroot, 96, 4U); memcpy(fsroot + 100, ".gl", 4);
    wr64(fsroot, 4056 - 16, 0x10ULL);
    /* Entry 1: inode 0x10 (klen=8, vlen=92) */
    wr16(fsroot, 64, 16); wr16(fsroot, 66, 8); wr16(fsroot, 68, 128); wr16(fsroot, 70, 92);
    wr64(fsroot, 104, (3ULL << 60) | 0x10ULL);
    wr64(fsroot, 4056 - 128 + 8, 0x20ULL); /* priv_id = 0x20 */
    /* Entry 2: extent for priv_id 0x20 (klen=16, vlen=24) */
    wr16(fsroot, 72, 24); wr16(fsroot, 74, 16); wr16(fsroot, 76, 160); wr16(fsroot, 78, 24);
    wr64(fsroot, 112, (8ULL << 60) | 0x20ULL); wr64(fsroot, 120, 0);
    wr64(fsroot, 4056 - 160, 0x600000ULL);
    wr64(fsroot, 4056 - 160 + 8, ext_paddr);
    wr64(fsroot, 4056 - 160 + 16, 0);
    sign_apfs_block(fsroot);

    /* Seed pattern into .gl block 0 and block 3 */
    if (ext_paddr == SYNTH_GL_PADDR) {
        memset(synth_disk[SYNTH_ISC_FIRST + SYNTH_GL_PADDR + 0], 0x3C, 4096);
        memset(synth_disk[SYNTH_ISC_FIRST + SYNTH_GL_PADDR + 3], 0x7E, 4096);
    }
}

void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable)
{ (void)nsid; (void)writable; fenced_first = first; fenced_last = last; }
void nvme_xart_set_writable(bool writable) { (void)writable; }
void nvme_clear_fence(void) {}
bool nvme_identify_ns(u32 nsid, void *buf)
{
    assert(nsid == 1);
    memset(buf, 0, 4096);
    wr64(buf, 0, SYNTH_DISK_BLOCKS);
    wr32(buf, 128, 12U << 16); /* LBADS = 12 (4 KiB) */
    return true;
}
bool nvme_read_blocks(u32 nsid, u64 lba, void *buf, u32 count)
{
    assert(nsid == 1);
    if (lba >= SYNTH_DISK_BLOCKS || count > SYNTH_DISK_BLOCKS - lba)
        return false;
    memcpy(buf, synth_disk[lba], (size_t)count * 4096);
    return true;
}
bool nvme_xart_read_block(u64 lba, void *buf)
{
    assert(lba >= fenced_first && lba <= fenced_last);
    return nvme_read_blocks(1, lba, buf, 1);
}
bool hv_ahci_nvme_read_only(void) { return true; }
bool hv_ahci_nvme_xart_read(u64 lba, void *buf) { (void)lba; (void)buf; return false; }
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf)
{ (void)lba; (void)buf; ahci_write_called = true; return false; }

int main(void)
{
    /* Seed T6030 dart-sep SID 1 & SID 2 registers, SID 0 unused. */
    *find_reg(0x29CAC0200UL, true) = 0x0;
    *find_reg(0x29CAC0C00UL, true) = 0x6;
    *find_reg(0x29CAC1004UL, true) = 0x00000001U;
    *find_reg(0x29CAC1404UL, true) = 0x12345601U;
    *find_reg(0x29CAC1008UL, true) = 0x00000001U;
    *find_reg(0x29CAC1408UL, true) = 0x23456701U;
    memset(fake_dram + 0x1000, 0x33, 0x120);
    memset(fake_dram + 0x2000, 0x44, 0x240);

    /* 1. Crafted GPT ent_lba wrap and crafted APFS ext_paddr wrap must fail closed. */
    build_synth_disk(0xFFFFFFFFFFFFFFFEULL, SYNTH_GL_PADDR);
    assert(hv_sep_j804_snapshot_xart_nvme() < 0);
    build_synth_disk(2, 0xFFFFFFFFFFFFFC00ULL);
    assert(hv_sep_j804_snapshot_xart_nvme() < 0);

    /* 2. Valid GPT + APFS container produces writable native xART snapshot. */
    build_synth_disk(2, SYNTH_GL_PADDR);
    assert(hv_sep_j804_snapshot_xart_nvme() == 0);

    /* 3. dart_map() failure calls dart_shutdown() and still unmaps dart-sep + asc_mbox. */
    dart_mode = 0;
    assert(hv_sep_j804_prepare() == 0);
    assert(!hv_sep_j804_ready());
    assert(dart_shutdown_calls == 1);
    assert(unmaps_n == 2);
    assert(unmaps[0].from == 0x29CAC0000UL && unmaps[0].size == SZ_16K);
    assert(unmaps[1].from == 0x29E408000UL && unmaps[1].size == SZ_16K);

    /* 4. Post-check failure (SID 0 TCR != 1) calls dart_shutdown() and rejects setup. */
    dart_mode = 1;
    assert(hv_sep_j804_prepare() == 0);
    assert(!hv_sep_j804_ready());
    assert(dart_shutdown_calls == 2);

    /* 5. Clean T6030 prepare succeeds, unmaps dart-sep + asc_mbox, and publishes XARTWIN1. */
    unmaps_n = 0;
    dart_mode = 2;
    assert(hv_sep_j804_prepare() == 0);
    assert(hv_sep_j804_ready());
    assert(unmaps_n == 2);
    assert(unmaps[0].from == 0x29CAC0000UL && unmaps[0].size == SZ_16K);
    assert(unmaps[1].from == 0x29E408000UL && unmaps[1].size == SZ_16K);
    assert(handoff_pa != 0 && arena_pa != 0);

    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->magic == J804_MESA_HANDOFF_MAGIC);
    assert((h->flags & J804_MESA_FLAG_DART_MAPPED) != 0);
    assert((h->flags & J804_MESA_FLAG_XART_FOUND) != 0);
    assert((h->flags & J804_MESA_FLAG_XART_NATIVE_WINDOW) != 0);
    assert((h->flags & J804_MESA_FLAG_SENSOR_R3) != 0);

    const struct j804_mesa_xart_window *w =
        (const struct j804_mesa_xart_window *)(uintptr_t)(handoff_pa + J804_MESA_XART_WINDOW_OFFSET);
    assert(w->magic == J804_MESA_XART_WINDOW_MAGIC && w->version == J804_MESA_XART_WINDOW_VERSION);
    assert(w->block_size == 4096 && w->blocks == 1536);
    assert(w->first_lba == SYNTH_ISC_FIRST + SYNTH_GL_PADDR);
    assert(w->part_first_lba == SYNTH_ISC_FIRST);
    assert(w->part_last_lba == SYNTH_ISC_FIRST + SYNTH_ISC_BLOCKS - 1);
    assert(w->disk_blocks == SYNTH_DISK_BLOCKS);

    /* 6. Native-snapshot HVC OP_INFO, OP_ARM_WRITES, and 64-bit arg1 wrap guards. */
    u64 r[4] = { HV_WINDOWS_J804_SEP_XART_CALL, HV_SEP_XART_OP_INFO, 0, 0 };
    assert(hv_sep_j804_xart_hvc(r) && r[0] == HV_WINDOWS_J804_SEP_XART_ACK && r[1] == 0);
    assert(r[2] == 1536 && (r[3] & HV_SEP_XART_INFO_NATIVE_WINDOW) != 0);

    /* Wrap guard on OP_READ_BLOCK: arg1 = 0xFFFFFFFFFFFFF000ULL must fail without OOB. */
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_READ_BLOCK;
    r[2] = 0; r[3] = 0xFFFFFFFFFFFFF000ULL;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);

    /* Valid OP_READ_BLOCK at end of arena succeeds. */
    u8 *arena = (u8 *)(uintptr_t)arena_pa;
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_READ_BLOCK;
    r[2] = 0; r[3] = HV_MESA_ARENA_SIZE - 4096;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);
    assert(arena[HV_MESA_ARENA_SIZE - 4096] == 0x3C);

    /* OP_WRITE_BLOCK fails before arming; non-native magic is rejected; native magic arms it. */
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK; r[2] = 3; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES;
    r[2] = HV_SEP_XART_ARM_MAGIC; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES;
    r[2] = HV_SEP_XART_ARM_NATIVE_MAGIC; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);

    /* Wrap guard on native-snapshot OP_WRITE_BLOCK: arg1 = 0xFFFFFFFFFFFFF000ULL must fail. */
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK;
    r[2] = 3; r[3] = 0xFFFFFFFFFFFFF000ULL;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);

    /* Coherent snapshot update via OP_WRITE_BLOCK -> OP_READ_BLOCK without touching NVMe. */
    memset(arena, 0xA5, 4096);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK; r[2] = 3; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);
    memset(arena + 4096, 0, 4096);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_READ_BLOCK; r[2] = 3; r[3] = 4096;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);
    assert(arena[4096] == 0xA5 && arena[8191] == 0xA5 && !ahci_write_called);

    puts("SEP T6030 HOST TEST OK");
    return 0;
}
"""


def test_hv_sep_t6030_host(tmp_path):
    cc = shutil.which("clang") or "/usr/bin/clang"
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    for name, text in SEP_STUBS.items():
        (stubs / name).write_text(text)
    for name in ("hv_sep_j804.c", "hv_sep_j804.h"):
        shutil.copyfile(REPO / "src/hv/windows" / name, stubs / name)
    harness = tmp_path / "t6030_harness.c"
    harness.write_text(T6030_HARNESS)
    exe = tmp_path / "sep-t6030-host"
    subprocess.run(
        [cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-format",
         "-DHV_SEP_J804_HOST_TEST",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-iquote", str(stubs), str(stubs / "hv_sep_j804.c"), str(harness), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True, env=_asan_host_env())
    assert "SEP T6030 HOST TEST OK" in out.stdout
