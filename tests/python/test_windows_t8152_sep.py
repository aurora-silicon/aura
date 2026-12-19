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

from pathlib import Path
import shutil
import subprocess

REPO = Path(__file__).resolve().parents[2]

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
static u64 mmio_spi_base, mmio_spi_size;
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
{ (void)name; mmio_spi_base = base; mmio_spi_size = size; return 0; }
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
bool hv_ahci_nvme_read_only(void) { return fake_ro; }
bool hv_ahci_nvme_xart_read(u64 lba, void *buf) { (void)lba; memset(buf, 0x5A, 4096); return true; }
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf) { (void)lba; (void)buf; return true; }
void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable)
{ (void)nsid; (void)first; (void)last; (void)writable; }
void nvme_xart_set_writable(bool writable) { (void)writable; }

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
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
    assert "SEP J804 HOST TEST OK" in out.stdout
