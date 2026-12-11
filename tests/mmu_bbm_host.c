/* SPDX-License-Identifier: GPL-2.0-only */

/* Included after memory.c's table builder by the host harness. */
#undef printf

enum event_kind { CLEAR, INSTALL, PUBLISH };
static struct {
    enum event_kind kind;
    u64 *entry;
    u64 value;
} events[12000];
static size_t nevents, next;
static bool identity_stores;
static const char *expected_tlbi;
static unsigned int barrier_step;

static void record(enum event_kind kind, u64 *entry, u64 value)
{
    assert(nevents < ARRAY_SIZE(events));
    events[nevents].kind = kind;
    events[nevents].entry = entry;
    events[nevents++].value = value;
}

static void store(u64 *entry, u64 value, u64 addr)
{
    assert((DAIF & 0x3c0) == 0x3c0);
    assert(addr == (identity_stores ? (u64)entry : ((u64)entry | REGION_RW_EL0)));
    assert(barrier_step <= 1);
    assert(value ? !(*entry & PTE_VALID) : (*entry & PTE_VALID));
    barrier_step = 0;
    record(value ? INSTALL : CLEAR, entry, value);
}

static void barrier(const char *op)
{
    if (!strcmp(op, "dsb ishst")) {
        assert(barrier_step == 0);
        barrier_step = 1;
    } else if (!strcmp(op, expected_tlbi)) {
        assert(barrier_step == 1);
        barrier_step = 2;
    } else if (!strcmp(op, "dsb ish")) {
        assert(barrier_step == 2);
        barrier_step = 3;
    } else {
        assert(!strcmp(op, "isb") && barrier_step == 3);
        barrier_step = 0;
        record(PUBLISH, NULL, 0);
    }
}

static void expect(enum event_kind kind, u64 *entry, u64 value)
{
    assert(next < nevents && events[next].kind == kind);
    assert(events[next].entry == entry && events[next].value == value);
    next++;
}

static void end_trace(void)
{
    assert(next == nevents && !barrier_step);
    assert(DAIF == 0x80);
    next = nevents = 0;
}

static u64 *leaf(u64 va)
{
    return &mmu_pt_get_l3(va, false)[(va / PAGE_SIZE) % ENTRIES_PER_L3_TABLE];
}

static u64 descriptor(u64 pa, u8 attr)
{
    return pa | PTE_VALID | FIELD_PREP(PTE_TYPE, PTE_PAGE) | PTE_ACCESS | PTE_SH_OS |
           PTE_MAIR_IDX(attr);
}

static void framebuffer(size_t pages)
{
    /* Start one page before an L2 boundary so even the smallest case spans tables. */
    u64 va = (1UL << 32) - PAGE_SIZE, size = pages * PAGE_SIZE;
    mmu_on = false;
    mmu_pt_map_l3(va, descriptor(va, 1), size);
    mmu_on = true;

    for (u8 attr = 0; attr <= 1; attr++) {
        mmu_rm_mapping(va, size);
        for (size_t i = 0; i < pages; i++) {
            u64 *entry = leaf(va + i * PAGE_SIZE);
            expect(CLEAR, entry, 0);
            assert(!*entry);
        }
        expect(PUBLISH, NULL, 0);
        end_trace();
        mmu_add_mapping(va, va, size, attr, 0);
        for (size_t i = 0; i < pages; i++) {
            u64 addr = va + i * PAGE_SIZE;
            expect(INSTALL, leaf(addr), descriptor(addr, attr));
            assert(*leaf(addr) == descriptor(addr, attr));
        }
        expect(PUBLISH, NULL, 0);
        end_trace();
    }
    assert(6 * pages + 2 > 1000 * 4);
    mmu_add_mapping(va, va, size, 0, 0);
    for (size_t i = 0; i < pages; i++)
        expect(CLEAR, leaf(va + i * PAGE_SIZE), 0);
    expect(PUBLISH, NULL, 0);
    for (size_t i = 0; i < pages; i++) {
        u64 addr = va + i * PAGE_SIZE;
        expect(INSTALL, leaf(addr), descriptor(addr, 0));
        assert(*leaf(addr) == descriptor(addr, 0));
    }
    expect(PUBLISH, NULL, 0);
    end_trace();
    printf("%zu pages of %lu KiB: fb_init %zu -> 4, remap %zu -> 2 invalidations\n", pages,
           PAGE_SIZE / 1024, 6 * pages + 2, 2 * pages + 1);
}

static void mixed_remap(void)
{
    u64 va = (1UL << 32) - PAGE_SIZE;
    u64 to = va + (1UL << 30);
    /* Keep one entry, install one missing entry and replace the other two across the boundary. */
    mmu_rm_mapping(va + PAGE_SIZE, PAGE_SIZE);
    expect(CLEAR, leaf(va + PAGE_SIZE), 0);
    expect(PUBLISH, NULL, 0);
    end_trace();
    mmu_on = false;
    *leaf(va + 2 * PAGE_SIZE) = descriptor(to + 2 * PAGE_SIZE, 0);
    mmu_on = true;
    mmu_add_mapping(va, to, 4 * PAGE_SIZE, 0, 0);
    expect(CLEAR, leaf(va), 0);
    expect(CLEAR, leaf(va + 3 * PAGE_SIZE), 0);
    expect(PUBLISH, NULL, 0);
    for (int i = 0; i < 4; i++) {
        u64 *entry = leaf(va + i * PAGE_SIZE);
        u64 value = descriptor(to + i * PAGE_SIZE, 0);
        if (i != 2)
            expect(INSTALL, entry, value);
        assert(*entry == value);
    }
    expect(PUBLISH, NULL, 0);
    end_trace();
    mmu_add_mapping(va, to, 4 * PAGE_SIZE, 0, 0);
    end_trace();
    mmu_rm_mapping(2UL << 32, 2 * PAGE_SIZE);
    end_trace();
}

static void fallback(u64 va)
{
    mmu_on = false;
    mmu_pt_map_l3(va, descriptor(0, 1), 2 * PAGE_SIZE);
    mmu_on = true;
    mmu_add_mapping(va, 0, 2 * PAGE_SIZE, 0, 0);
    for (int i = 0; i < 2; i++) {
        u64 *entry = leaf(va + i * PAGE_SIZE);
        expect(CLEAR, entry, 0);
        expect(PUBLISH, NULL, 0);
        expect(INSTALL, entry, descriptor(i * PAGE_SIZE, 0));
        expect(PUBLISH, NULL, 0);
    }
    end_trace();
    mmu_rm_mapping(va, 2 * PAGE_SIZE);
    for (int i = 0; i < 2; i++) {
        expect(CLEAR, leaf(va + i * PAGE_SIZE), 0);
        expect(PUBLISH, NULL, 0);
    }
    end_trace();
}

/* Break an L2 block before publishing its replacement table; keep the other leaves intact. */
static void split_block(bool grow_into_request)
{
    u64 va = (grow_into_request ? 6UL : 5UL) << 32;
    u64 block = BIT(VADDR_L2_OFFSET_BITS);
    mmu_on = false;
    mmu_pt_map_l2(va, descriptor(va, 1) & ~PTE_TYPE, block);
    u64 *parent = &mmu_pt_get_l2(va, false)[(va / block) % ENTRIES_PER_L2_TABLE];
    if (grow_into_request) {
        heap_start = va - PAGE_SIZE;
        heap_end = va;
    }
    mmu_on = true;
    mmu_add_mapping(va, va, 2 * PAGE_SIZE, 0, 0);
    expect(CLEAR, parent, 0);
    expect(PUBLISH, NULL, 0);
    expect(INSTALL, parent, *parent);
    expect(PUBLISH, NULL, 0);
    if (grow_into_request) {
        for (int i = 0; i < 2; i++) {
            u64 addr = va + i * PAGE_SIZE;
            expect(CLEAR, leaf(addr), 0);
            expect(PUBLISH, NULL, 0);
            expect(INSTALL, leaf(addr), descriptor(addr, 0));
            expect(PUBLISH, NULL, 0);
        }
    } else {
        expect(CLEAR, leaf(va), 0);
        expect(CLEAR, leaf(va + PAGE_SIZE), 0);
        expect(PUBLISH, NULL, 0);
        expect(INSTALL, leaf(va), descriptor(va, 0));
        expect(INSTALL, leaf(va + PAGE_SIZE), descriptor(va + PAGE_SIZE, 0));
        expect(PUBLISH, NULL, 0);
    }
    end_trace();
    assert(*leaf(va + 2 * PAGE_SIZE) == descriptor(va + 2 * PAGE_SIZE, 1));
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    granule_16k = !strcmp(argv[1], "16k");
    mmu_init_pagetables();
    DAIF = 0x80;
    on_store = store;
    on_sysop = barrier;
    expected_tlbi = "tlbi vmalle1is";
    framebuffer(1920);
    chip_id = T6031;
    CurrentEL = 8;
    HCR_EL2 = HCR_E2H;
    expected_tlbi = "tlbi alle2is";
    framebuffer(3600);
    mixed_remap();
    chip_id = T6040;
    framebuffer(4970);
    mixed_remap();
    split_block(false);
    split_block(true);
    HCR_EL2 |= HCR_TGE;
    expected_tlbi = "tlbi vmalle1is";
    _base = 3UL << 32;
    _end = _base + PAGE_SIZE;
    fallback(_base - PAGE_SIZE);
    heap_start = 4UL << 32;
    heap_end = heap_start + PAGE_SIZE;
    fallback(heap_start);
    identity_stores = true;
    fallback(REGION_RW_EL0);
    assert(!register_reads && !frees);
    return 0;
}
