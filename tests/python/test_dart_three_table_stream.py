# SPDX-License-Identifier: MIT
"""A locked T8110 stream whose TCR selects four levels walks three tables.

T8110 TCR bit 3 (four levels, counting the TTBR's) makes the DART walk the TTBR's root by IOVA
bits 41:36, then a table by bits 35:25, then the page table by bits 24:14, as Linux's
io-pgtable-dart does for a 42-bit input space. iBoot leaves an external DCP's DARTs locked this
way (TCR 0x9) with its firmware mapped at 1 TiB. Walked as two tables, every page the running
firmware uses looks unmapped, a high vm-base is cut to 36 bits, and what aura maps lands in root
entries the hardware reads as tables for other addresses, so the firmware never sees it.

The unit is the whole of src/dart.c (as tests/python/test_display_dart_view.py builds it) against
a register file and an in-memory ADT. The hardware is a separate three-table walker over the same
memory. Tables live in a low mapping found without replacing any other (the PTE address field
holds 44-bit physical addresses), so this runs on macOS and Linux.

The RTKit cases compile rtkit_handle_buffer_request(): a buffer the firmware placed at 1 TiB is
looked up at its whole address.
"""
from pathlib import Path
import importlib.util
import os
import re
import subprocess

import pytest

REPO = Path(os.environ.get("DART_DISPLAY_SOURCE", Path(__file__).resolve().parents[2]))


def display_view_module():
    path = Path(__file__).resolve().parent / "test_display_dart_view.py"
    spec = importlib.util.spec_from_file_location("display_dart_view_unit", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.SOURCE = REPO
    return module


HARNESS = r'''
/* ---- memory: pages at a low host address, tables and heap ---- */
static u64 mem_base;
#define MEM_PAGES 64
#define PAGE(n) (mem_base + (u64)(n) * SZ_16K)
enum { ROOT = 0, L1 = 1, L2 = 2, DATA = 3, BUF = 4, BUF2 = 5, HEAP = 16, HEAP_PAGES = 48 };
static unsigned int heap_used, heap_frees;
static u8 snapshot[MEM_PAGES * SZ_16K];

bool is_heap(void *addr) { return (u64)addr >= PAGE(HEAP) && (u64)addr < PAGE(HEAP + HEAP_PAGES); }
static void *test_memalign(size_t align, size_t size)
{
    assert(align == SZ_16K && size == SZ_16K);
    if (heap_used == HEAP_PAGES)
        return NULL;
    return (void *)PAGE(HEAP + heap_used++);
}
static void *test_calloc(size_t count, size_t size) { return (calloc)(count, size); }
static void test_free(void *ptr)
{
    if (!ptr)
        return;
    if ((u64)ptr >= PAGE(0) && (u64)ptr < PAGE(MEM_PAGES)) {
        assert(is_heap(ptr) && "freed a page that is not heap");
        heap_frees++;
        return;
    }
    (free)(ptr);
}

/* ---- registers ---- */
#define REGS 0x2b2340000UL
#define SID 23
static u32 regs[0x2000 / 4];
static u32 *reg(u64 addr)
{
    assert(addr >= REGS && addr < REGS + sizeof(regs) && !(addr & 3));
    return &regs[(addr - REGS) / 4];
}
static u32 read32(u64 addr) { return *reg(addr); }
static void write32(u64 addr, u32 data)
{
    /* Only the TLB command is the view's to write on a locked DART. */
    assert(addr == REGS + DART_T8110_TLB_CMD);
    *reg(addr) = data;
}
static u32 set32(u64 addr, u32 set) { write32(addr, read32(addr) | set); return *reg(addr); }
static int poll32(u64 addr, u32 mask, u32 target, u32 timeout)
{
    (void)timeout;
    return (read32(addr) & mask) == target ? 0 : -1;
}

static void dc_cvac_range(void *addr, size_t size)
{
    (void)addr;
    (void)size;
}

/* ---- ADT: one DART node ---- */
static const char *dart_path = "/arm-io/dart-dcpext0";
static u64 vm_base_prop;
static int dummy_adt;
void *adt = &dummy_adt;
static _Alignas(8) u8 vm_base_raw[sizeof(struct adt_property) + 8];
int adt_path_offset(const void *tree, const char *path) { (void)tree; return strcmp(path, dart_path) ? -1 : 0; }
int adt_path_offset_trace(const void *tree, const char *path, int *offsets)
{
    offsets[0] = adt_path_offset(tree, path);
    offsets[1] = 0;
    return offsets[0];
}
int adt_get_reg(const void *tree, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)tree;
    assert(!strcmp(prop, "reg") && idx == 0 && path[0] == 0);
    *addr = REGS;
    if (size)
        *size = 0x4000;
    return 0;
}
bool adt_is_compatible(const void *tree, int node, const char *compat)
{
    (void)tree;
    (void)node;
    return !strcmp(compat, "dart,t8110");
}
const struct adt_property *adt_get_property(const void *tree, int node, const char *name)
{
    (void)tree;
    (void)node;
    if (strcmp(name, "vm-base"))
        return NULL;
    struct adt_property *p = (struct adt_property *)vm_base_raw;
    strcpy(p->name, "vm-base");
    p->size = sizeof(vm_base_prop);
    memcpy(p->value, &vm_base_prop, sizeof(vm_base_prop));
    return p;
}
const void *adt_getprop(const void *tree, int node, const char *name, u32 *lenp)
{
    const struct adt_property *p = adt_get_property(tree, node, name);
    if (p && lenp)
        *lenp = p->size;
    return p ? p->value : NULL;
}
int adt_getprop_copy(const void *tree, int node, const char *name, void *out, size_t len)
{
    const struct adt_property *p = adt_get_property(tree, node, name);
    if (!p || p->size != len)
        return -1;
    memcpy(out, p->value, len);
    return len;
}
int adt_setprop(void *tree, int node, const char *name, void *value, size_t len)
{
    (void)tree; (void)node; (void)name; (void)value; (void)len;
    assert(!"no ADT write");
    return -1;
}
int fdt_node_offset_by_phandle(const void *fdt, uint32_t phandle) { (void)fdt; (void)phandle; return -1; }
const char *fdt_get_name(const void *fdt, int nodeoffset, int *len) { (void)fdt; (void)nodeoffset; (void)len; return NULL; }
int fdt_node_check_compatible(const void *fdt, int nodeoffset, const char *compatible) { (void)fdt; (void)nodeoffset; (void)compatible; return 1; }
u64 dt_get_address(void *dt, int node) { (void)dt; (void)node; return 0; }
int fdt_add_mem_rsv(void *fdt, uint64_t address, uint64_t size) { (void)fdt; (void)address; (void)size; return -1; }
int fdt_parent_offset(const void *fdt, int nodeoffset) { (void)fdt; (void)nodeoffset; return -1; }
const void *fdt_getprop(const void *fdt, int nodeoffset, const char *name, int *lenp) { (void)fdt; (void)nodeoffset; (void)name; if (lenp) *lenp = -1; return NULL; }
int fdt_address_cells(const void *fdt, int nodeoffset) { (void)fdt; (void)nodeoffset; return 2; }
int fdt_size_cells(const void *fdt, int nodeoffset) { (void)fdt; (void)nodeoffset; return 2; }

/* ---- the hardware: a three-table walk, independent of dart.c ---- */
#define PTE_ADDR(e) ((((e) >> 10) & ((1ULL << 30) - 1)) << 14)
static u64 hw_walk(u64 iova)
{
    u64 *t = (u64 *)PAGE(ROOT);
    if (iova >> 42)
        return 0;
    for (int shift = 36; shift >= 25; shift -= 11) {
        u64 e = t[(iova >> shift) & 0x7ff];
        if (!(e & 1))
            return 0;
        t = (u64 *)PTE_ADDR(e);
    }
    u64 e = t[(iova >> 14) & 0x7ff];
    return (e & 1) ? PTE_ADDR(e) | (iova & 0x3fff) : 0;
}

/* ---- fixture: iBoot's mapping of a firmware page at 1 TiB ---- */
#define FW_IOVA ((0x10ULL << 36) | (1ULL << 25) | (0x142ULL << 14))
static u64 table(unsigned int page) { return FIELD_PREP(DART_T6000_PTE_OFFSET, PAGE(page) >> DART_PTE_OFFSET_SHIFT) | DART_PTE_VALID; }
static u64 leaf(unsigned int page) { return FIELD_PREP(DART_T6000_PTE_OFFSET, PAGE(page) >> DART_PTE_OFFSET_SHIFT) | dart_t8110.pte_flags; }
static u64 *at(unsigned int page) { return (u64 *)PAGE(page); }

static dart_dev_t *open_stream(u32 tcr)
{
    memset((void *)PAGE(0), 0, MEM_PAGES * SZ_16K);
    memset(regs, 0, sizeof(regs));
    heap_used = heap_frees = 0;
    legacy_l2_count = 0;
    memset(legacy_l2_pages, 0, sizeof(legacy_l2_pages));
    chip_id = 0x6050;
    vm_base_prop = 1ULL << 40;
    *reg(REGS + DART_T8110_PROTECT) = DART_T8110_PROTECT_TTBR_TCR;
    *reg(REGS + DART_T8110_ENABLE_STREAMS + 4 * (SID >> 5)) = BIT(SID & 31);
    *reg(REGS + DART_T8110_TCR_OFF + 4 * SID) = tcr;
    *reg(REGS + DART_T8110_TTBR_OFF + 4 * SID) =
        DART_T8110_TTBR_VALID | FIELD_PREP(DART_T8110_TTBR_ADDR, PAGE(ROOT) >> DART_T8110_TTBR_SHIFT);
    if (tcr & DART_T8110_TCR_FOUR_LEVEL) {
        at(ROOT)[0x10] = table(L1);
        at(L1)[1] = table(L2);
    } else {
        at(ROOT)[1] = table(L2);
    }
    at(L2)[0x142] = leaf(DATA);
    dart_dev_t *dart = dart_init_adt_display(dart_path, 0, SID);
    assert(dart);
    return dart;
}
static void take_snapshot(void) { memcpy(snapshot, (void *)PAGE(0), sizeof(snapshot)); }
static bool unchanged_except(unsigned int page, unsigned int index)
{
    for (unsigned int i = 0; i < MEM_PAGES * SZ_16K / 8; i++) {
        if (page != ~0u && i == page * (SZ_16K / 8) + index)
            continue;
        if (((u64 *)snapshot)[i] != ((u64 *)PAGE(0))[i])
            return false;
    }
    return true;
}
static unsigned int root_entries(void)
{
    unsigned int n = 0;
    for (unsigned int i = 0; i < 2048; i++)
        n += at(ROOT)[i] & 1;
    return n;
}
static bool recorded(u64 page)
{
    for (size_t i = 0; i < legacy_l2_count; i++)
        if (legacy_l2_pages[i] == page)
            return true;
    return false;
}

/* The firmware's own mapping is seen, and the window is the ADT's. */
static void inherited(void)
{
    dart_dev_t *dart = open_stream(DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL);
    assert(dart_vm_base(dart) == 1ULL << 40);
    assert(dart_translate_silent(dart, FW_IOVA + 0x123) == (void *)(PAGE(DATA) + 0x123));
    assert(dart_translate_range(dart, FW_IOVA, SZ_16K) == (void *)PAGE(DATA));
    assert(dart_search(dart, (void *)PAGE(DATA)) == FW_IOVA);
    assert(dart_search_range(dart, PAGE(DATA), SZ_16K) == FW_IOVA);
    /* Nothing at the same bits 35:14 under another root entry. */
    assert(!dart_translate_silent(dart, FW_IOVA & GENMASK(35, 0)));
#ifdef HAVE_DART_IOVA_MASK
    assert(dart_iova_mask(dart) == GENMASK(41, 0));
#endif
    assert(root_entries() == 1 && !heap_used);
}

/* What aura maps in the window is where the hardware looks for it. */
static void map_in_window(void)
{
    dart_dev_t *dart = open_stream(DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL);
    u64 iova = dart_vm_base(dart) + 0x10000000;
    take_snapshot();
    assert(dart_map(dart, iova, (void *)PAGE(BUF), SZ_16K) == 0);
    assert(hw_walk(iova) == PAGE(BUF));
    assert(hw_walk(FW_IOVA) == PAGE(DATA));
    /* One new page table, under the inherited table at root entry 0x10, recorded. */
    assert(heap_used == 1 && root_entries() == 1 && at(L1)[8] == table(HEAP) && recorded(PAGE(HEAP)));
    assert(dart_translate_silent(dart, iova) == (void *)PAGE(BUF));
    assert(dart_search(dart, (void *)PAGE(BUF)) == iova);
    u64 free_iova = dart_find_iova(dart, dart_vm_base(dart) + SZ_16K, SZ_16K);
    assert(!DART_IS_ERR(free_iova) && free_iova >= dart_vm_base(dart) && !hw_walk(free_iova));
    assert(dart_unmap_checked(dart, iova, SZ_16K));
    assert(!hw_walk(iova) && hw_walk(FW_IOVA) == PAGE(DATA));
    /* Shutdown frees aura's empty page table and leaves iBoot's tables as they were. */
    assert(dart_shutdown_checked(dart));
    assert(heap_frees == 1 && at(L1)[8] == 0 && unchanged_except(~0u, 0));
}

/* An address under a root entry iBoot left empty gets its own table under the root. */
static void map_new_root_entry(void)
{
    dart_dev_t *dart = open_stream(DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL);
    u64 iova = (0x11ULL << 36) | (3ULL << 25);
    take_snapshot();
    assert(dart_map(dart, iova, (void *)PAGE(BUF2), SZ_16K) == 0);
    assert(hw_walk(iova) == PAGE(BUF2) && hw_walk(FW_IOVA) == PAGE(DATA));
    assert(at(ROOT)[0x11] == table(HEAP) && recorded(PAGE(HEAP)) && recorded(PAGE(HEAP + 1)));
    assert(root_entries() == 2);
    assert(dart_unmap_checked(dart, iova, SZ_16K) && !hw_walk(iova));
    assert(dart_shutdown_checked(dart));
    /* The table under the root stays published and recorded, for the reservation at handoff. */
    assert(at(ROOT)[0x11] == table(HEAP) && recorded(PAGE(HEAP)) && heap_frees == 1);
}

/* Nothing past 42 bits is mapped or translated, and nothing changes trying. */
static void out_of_range(void)
{
    dart_dev_t *dart = open_stream(DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL);
    take_snapshot();
    assert(dart_map(dart, 1ULL << 42, (void *)PAGE(BUF), SZ_16K) == -1);
    assert(!dart_translate_silent(dart, FW_IOVA | (1ULL << 42)));
    assert(unchanged_except(~0u, 0) && !heap_used);
}

/* Reverse lookup finds the last valid slot (0x7ff) in both L1 and L2 tables. */
static void search_boundary(void)
{
    dart_dev_t *dart = open_stream(DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL);
    u64 l2_last = (1ULL << 40) | (0x7ffULL << 14);
    u64 both_last = (1ULL << 40) | (0x7ffULL << 25) | (0x7ffULL << 14);
    assert(dart_map(dart, l2_last, (void *)PAGE(BUF), SZ_16K) == 0);
    assert(dart_map(dart, both_last, (void *)PAGE(BUF2), SZ_16K) == 0);
    assert(dart_translate_silent(dart, l2_last) == (void *)PAGE(BUF));
    assert(dart_translate_silent(dart, both_last) == (void *)PAGE(BUF2));
    assert(dart_search(dart, (void *)PAGE(BUF)) == l2_last);
    assert(dart_search(dart, (void *)PAGE(BUF2)) == both_last);
    assert(dart_search_range(dart, PAGE(BUF), SZ_16K) == l2_last);
    assert(dart_search_range(dart, PAGE(BUF2), SZ_16K) == both_last);
}

/* A two-table stream is walked as before. */
static void two_tables(void)
{
    dart_dev_t *dart = open_stream(DART_T8110_TCR_TRANSLATE_ENABLE);
    assert(dart_vm_base(dart) == 0);
    u64 iova = (1ULL << 25) | (0x142ULL << 14);
    assert(dart_translate_silent(dart, iova) == (void *)PAGE(DATA));
#ifdef HAVE_DART_IOVA_MASK
    assert(dart_iova_mask(dart) == GENMASK(35, 0));
#endif
    assert(dart_map(dart, 0x10000000, (void *)PAGE(BUF), SZ_16K) == 0);
    assert(at(ROOT)[8] == table(HEAP));
    assert(dart_translate_silent(dart, 0x10000000) == (void *)PAGE(BUF));
}

static void *map_low(void)
{
    for (u64 i = 0; i < 64; i++) {
        void *want = (void *)(0x100000000ULL + i * 0x10000000ULL);
        void *got = mmap(want, MEM_PAGES * SZ_16K, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (got == want)
            return got;
        if (got != MAP_FAILED)
            munmap(got, MEM_PAGES * SZ_16K);
    }
    return NULL;
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    void *mem = map_low();
    assert(mem);
    mem_base = (u64)mem;
    static const struct { const char *name; void (*run)(void); } cases[] = {
        {"inherited", inherited}, {"map-in-window", map_in_window},
        {"map-new-root-entry", map_new_root_entry}, {"out-of-range", out_of_range},
        {"search-boundary", search_boundary}, {"two-tables", two_tables},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        if (!strcmp(argv[1], cases[i].name)) {
            cases[i].run();
            puts("PASS");
            return 0;
        }
    }
    return 2;
}
'''

CASES = ["inherited", "map-in-window", "map-new-root-entry", "out-of-range", "search-boundary", "two-tables"]


@pytest.fixture(scope="module")
def dart_binary(tmp_path_factory):
    view = display_view_module()
    unit = view.production_unit()
    source = (REPO / "src/dart.c").read_text()
    prelude = ("#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n#include <stdio.h>\n"
               "#include <stdlib.h>\n#include <string.h>\n#include <sys/mman.h>\n")
    defines = ["-DHAVE_DART_IOVA_MASK"] if "u64 dart_iova_mask(dart_dev_t *dart)" in source else []
    code = tmp_path_factory.mktemp("dart-three-table") / "unit.c"
    code.write_text(prelude + unit + HARNESS)
    binary = code.with_suffix("")
    subprocess.run(["cc", "-std=gnu11", "-D_GNU_SOURCE", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-parameter", "-Wno-unused-function", "-Wno-format",
                    "-fsanitize=undefined", *defines, str(code), "-o", str(binary)], check=True)
    return binary


@pytest.mark.parametrize("case", CASES)
def test_three_table_stream(dart_binary, case):
    result = subprocess.run([str(dart_binary), case], capture_output=True, text=True)
    assert result.returncode == 0 and "PASS" in result.stdout, result.stdout + result.stderr


RTKIT_HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (1ULL << (n))
#define GENMASK(h, l) (((~0ULL) << (l)) & (~0ULL >> (63 - (h))))
#define FIELD_GET(m, v) (((v) & (m)) >> __builtin_ctzll(m))
#define FIELD_PREP(m, v) (((u64)(v) << __builtin_ctzll(m)) & (m))
#define rtkit_printf(...) printf(__VA_ARGS__)
typedef struct dart_dev dart_dev_t;
struct rtkit_buffer { void *bfr; u64 dva; size_t sz; bool owned; };
struct asc_message { u64 msg0; u32 msg1; };
struct rtkit_message { u8 ep; u64 msg; };
typedef struct {
    dart_dev_t *dart;
    bool sram;
    u64 phys_window_base;
    size_t phys_window_size;
    u64 dva_base;
    void *asc;
} rtkit_dev_t;
static u64 looked_up;
static char placed[0x4000];
/* The session's DART translates 42 bits, as a three-table stream does. */
u64 dart_iova_mask(dart_dev_t *dart) { (void)dart; return GENMASK(41, 0); }
static void *dart_translate_range(dart_dev_t *dart, u64 iova, size_t size)
{
    (void)dart;
    (void)size;
    looked_up = iova;
    return iova == 0x10002508000ULL ? placed : NULL;
}
static bool rtkit_alloc_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr, size_t sz)
{
    (void)rtk; (void)bfr; (void)sz;
    assert(!"a placed buffer is not allocated");
    return false;
}
static bool rtkit_free_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr)
{
    (void)rtk; (void)bfr;
    return true;
}
static bool asc_send(void *asc, const struct asc_message *msg) { (void)asc; (void)msg; return true; }
'''


def rtkit_function(source, signature):
    start = source.index(signature)
    return source[start:source.index("\n}", source.index("{", start)) + 2] + "\n"


def test_rtkit_takes_a_placed_buffer_at_its_whole_address(tmp_path):
    source = (REPO / "src/rtkit.c").read_text()
    macros = "\n".join(re.findall(r"^#define (?:MGMT_TYPE|MSG_BUFFER_REQUEST\w*|IOVA_MASK)\b.*$",
                                  source, re.M))
    body = ""
    if "static u64 rtkit_iova_mask(" in source:
        body += rtkit_function(source, "static u64 rtkit_iova_mask(")
    body += rtkit_function(source, "static bool rtkit_handle_buffer_request(")
    main = r'''
int main(void)
{
    rtkit_dev_t rtk = {.dart = (dart_dev_t *)1};
    struct rtkit_buffer bfr = {0};
    struct rtkit_message msg = {.ep = 2};
    msg.msg = FIELD_PREP(MGMT_TYPE, 1) | FIELD_PREP(MSG_BUFFER_REQUEST_SIZE, 4) |
              FIELD_PREP(MSG_BUFFER_REQUEST_IOVA, 0x10002508000ULL);
    bool ok = rtkit_handle_buffer_request(&rtk, &msg, &bfr);
    printf("looked up %#llx\n", (unsigned long long)looked_up);
    assert(looked_up == 0x10002508000ULL);
    assert(ok && bfr.bfr == placed && !bfr.owned && bfr.sz == 0x4000 && bfr.dva == 0x10002508000ULL);
    puts("PASS");
    return 0;
}
'''
    code = tmp_path / "rtkit.c"
    code.write_text(RTKIT_HARNESS + macros + "\n" + body + main)
    binary = tmp_path / "rtkit"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                    "-Wno-unused-function", str(code), "-o", str(binary)], check=True)
    result = subprocess.run([str(binary)], capture_output=True, text=True)
    assert result.returncode == 0 and "PASS" in result.stdout, result.stdout + result.stderr
