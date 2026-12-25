/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Host differential test for the FEAT_NV2 shadow stage-2 (src/hv/windows/hv_shadow_s2.c).
 *
 * The production file is compiled verbatim (transform.py only turns its inline `tlbi`s into
 * host_tlbi() calls). A random L1 ("Hyper-V") stage-2 is built in host memory, Aura's L0
 * stage-2 is a fixed mock, and a random sequence of L2 faults and L1 table changes runs. Every
 * L1 change is followed by the TLBI the Arm ARM says is enough for it, and only that one. After
 * each step two things must hold for every page:
 *
 *   1. every valid shadow entry equals what a fresh L1 walk + L0 lookup gives now;
 *   2. every entry a hardware TLB could still hold (the model below: anything the shadow ever
 *      had valid, minus what a host_tlbi() under the shadow VMID removed) equals it too.
 *
 * Ways the code under test can fail, written down before the exact invalidation was written:
 *   F1  IPAS2E1 at one address of a multi-page L1 leaf (2M/1G block, 16K/64K page) leaves the
 *       leaf's other shadow pages mapped.
 *   F2  a shadow 2M block made from an L1 1G block survives an IPAS2E1 outside its own 2M.
 *   F3  a range TLBI misses the ends of its range, or a leaf that only partly overlaps it.
 *   F4  RIPAS2* decode: SCALE weighted 2*SCALE instead of 5*SCALE, granule shift, OS forms
 *       (CRm=4, op2=3/7) decoded as single-IPA ops.
 *   F5  a shadow entry is cleared but no hardware TLBI under the shadow VMID follows.
 *   F6  a fault reports MAPPED for an access L1 denies, or INJECT for one it allows.
 *
 * Single-threaded: the fault/invalidation race the code also closes (shadow_inv_seq) is not
 * exercised here.
 *
 * Output: "PASS <check>" lines, a final "RESULT ok steps=<n> ..." line; exit 1 on the first
 * failure with the step, the page and both entries.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Count the bytes zeroed by the production code, excluding the host TLB model. */
static size_t cleared;
static void *count_clear(void *dst, int c, size_t size)
{
    if (c == 0)
        cleared += size;
    return memset(dst, c, size);
}

#define memset count_clear
#include "hv_shadow_s2.c"
#undef memset

u64 mock_VTTBR_EL2, mock_ID_AA64MMFR0_EL1 = 3 /* 42-bit PA */, mock_cnt;

#define GiB       (1ULL << 30)
#define WIN_GB    4ULL
#define WIN_PAGES (WIN_GB * GiB >> 12)
#define CMP_MASK  (GENMASK(47, 12) | BIT(10) | GENMASK(9, 2) | GENMASK(54, 53))

static u64 rng_state;
static u64 rnd(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return rng_state;
}
static u64 rndn(u64 n)
{
    return n ? rnd() % n : 0;
}

static unsigned long step;
static u64 *l1_root; /* 1024 entries, 2 concatenated pages: 40-bit IPA, start level 1 */
static u64 l1_vttbr, l1_vtcr;
static u64 *tlb_pte; /* per 4K page of the L2 window: what a hardware TLB may hold (0: nothing) */
static u8 *tlb_blk;  /* the TLB entry is a 2M block entry */
static unsigned long n_fault[4], n_inv, n_full;

static void fail(const char *what, u64 ipa, u64 got, u64 want)
{
    fprintf(stderr, "FAIL step %lu: %s ipa=0x%llx got=0x%llx want=0x%llx\n", step, what,
            (unsigned long long)ipa, (unsigned long long)got, (unsigned long long)want);
    exit(1);
}

/* ---- L0 mock (Aura's stage-2, L1 IPA -> PA) ---- */
bool hv_pt_is_ram(u64 ipa)
{
    UNUSED(ipa);
    return true;
}
bool hv_pt_lookup_hw(u64 ipa, struct hv_pt_hw_info *o)
{
    o->pa = 0, o->span_size = 0, o->memattr = 0xf, o->writable = false, o->is_hw = false,
    o->is_mapped = false;
    if (ipa < 4 * GiB) { /* 32M blocks, read-only at [3G, 3G+32M) */
        o->span_size = 1ULL << 25;
        o->pa = ipa + 0x1000000000ULL;
        o->writable = !(ipa >= 3 * GiB && ipa < 3 * GiB + (1ULL << 25));
    } else if (ipa < 5 * GiB) { /* 16K pages; above 4.5G pages 6/7 of each 2M swap places */
        u64 pg = ipa >> 14;
        if (ipa >= 4 * GiB + GiB / 2 && (pg & 126) == 6)
            pg ^= 1;
        o->span_size = 1ULL << 14;
        o->pa = ((pg << 14) | (ipa & 0x3fff)) + 0x2000000000ULL;
        o->writable = !((ipa >> 21) % 3 == 0 && ((ipa >> 14) & 7) == 3);
        o->memattr = ((ipa >> 21) % 5 == 0) ? 0x5 : 0xf;
    } else if (ipa < 5 * GiB + (64ULL << 20)) { /* passthrough device */
        o->span_size = 1ULL << 14;
        o->pa = ipa + 0x3000000000ULL;
        o->writable = true;
        o->memattr = 0x0;
    } else if (ipa < 5 * GiB + (128ULL << 20)) { /* L0-trapped (emulated) */
        o->is_mapped = true;
        return false;
    } else {
        return false;
    }
    o->is_hw = o->is_mapped = true;
    return true;
}

/* ---- hardware TLB model ---- */
static u16 root_vmid(void)
{
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++)
        if (shadow_roots[i].in_use && shadow_roots[i].l1_vttbr == l1_vttbr)
            return shadow_roots[i].hw_vmid;
    return 0xffff;
}

static void tlb_drop_page(u64 p)
{
    if (p >= WIN_PAGES || !tlb_pte[p])
        return;
    if (tlb_blk[p]) {
        u64 b = p & ~511ULL;
        for (u64 k = 0; k < 512; k++)
            if (tlb_blk[b + k])
                tlb_pte[b + k] = 0, tlb_blk[b + k] = 0;
    } else {
        tlb_pte[p] = 0;
    }
}

void host_tlbi(const char *op, u64 arg)
{
    u16 vmid = (u16)(mock_VTTBR_EL2 >> 48);
    if (!strcmp(op, "alle1is")) {
        memset(tlb_pte, 0, WIN_PAGES * 8);
        memset(tlb_blk, 0, WIN_PAGES);
    } else if (!strcmp(op, "vmalls12e1is")) {
        if (vmid == root_vmid()) {
            memset(tlb_pte, 0, WIN_PAGES * 8);
            memset(tlb_blk, 0, WIN_PAGES);
        }
    } else if (!strcmp(op, "ipas2e1is")) {
        if (vmid == root_vmid())
            tlb_drop_page(arg & GENMASK(35, 0));
    } else if (!strcmp(op, "vmalle1is")) {
        /* stage-1 only */
    } else {
        fprintf(stderr, "FAIL unknown tlbi %s\n", op);
        exit(1);
    }
}

static struct shadow_root *test_root(void)
{
    for (u32 i = 0; i < SHADOW_MAX_ROOTS; i++)
        if (shadow_roots[i].in_use && shadow_roots[i].l1_vttbr == l1_vttbr)
            return &shadow_roots[i];
    return NULL;
}

/* Shadow entry for one 4K page as a page-form PTE (blocks expanded); 0 when none. */
static u64 shadow_entry(u64 ipa, bool *blk)
{
    struct shadow_root *r = test_root();
    *blk = false;
    if (!r)
        return 0;
    u64 d1 = r->l1_table[(ipa >> 30) & (shadow_l1_entries - 1)];
    if (!(d1 & 1))
        return 0;
    u64 d2 = ((u64 *)(d1 & SHADOW_PTE_OA_MASK))[(ipa >> 21) & 511];
    if (!(d2 & 1))
        return 0;
    if (!(d2 & 2)) {
        *blk = true;
        return (d2 & ~GENMASK(20, 12)) | (ipa & GENMASK(20, 12));
    }
    u64 d3 = ((u64 *)(d2 & SHADOW_PTE_OA_MASK))[(ipa >> 12) & 511];
    return (d3 & 1) ? d3 : 0;
}

/* After a fault: anything the shadow has in that 2M may now be in the TLB. */
static void tlb_fill_slot(u64 ipa)
{
    u64 base = ipa & ~((2ULL << 20) - 1);
    for (u64 k = 0; k < 512; k++) {
        u64 p = (base >> 12) + k;
        bool blk;
        u64 e = shadow_entry(base + (k << 12), &blk);
        if (!e)
            continue;
        if (tlb_pte[p] && (tlb_pte[p] & CMP_MASK) != (e & CMP_MASK))
            fail("live shadow entry rewritten without a TLBI (F8)", base + (k << 12), e,
                 tlb_pte[p]);
        tlb_pte[p] = e;
        tlb_blk[p] = blk;
    }
}

/* ---- reference L1 walk (4K granule, start level 1) ---- */
struct ref_leaf {
    u64 desc, size, base, *slot;
    int level;
};

static bool ref_walk(u64 ipa, struct ref_leaf *o)
{
    u64 *slot = &l1_root[(ipa >> 30) & 1023];
    if (!(*slot & 1))
        return false;
    if ((*slot & 3) == 1) {
        *o = (struct ref_leaf){*slot, GiB, ipa & ~(GiB - 1), slot, 1};
        return true;
    }
    slot = &((u64 *)(*slot & GENMASK(47, 12)))[(ipa >> 21) & 511];
    if (!(*slot & 1))
        return false;
    if ((*slot & 3) == 1) {
        *o = (struct ref_leaf){*slot, 2ULL << 20, ipa & ~((2ULL << 20) - 1), slot, 2};
        return true;
    }
    slot = &((u64 *)(*slot & GENMASK(47, 12)))[(ipa >> 12) & 511];
    if ((*slot & 3) != 3)
        return false;
    *o = (struct ref_leaf){*slot, 4096, ipa & ~4095ULL, slot, 3};
    return true;
}

/* What any shadow/TLB entry for this page must equal; false: nothing may be cached. */
static bool ref_expected(u64 ipa, u64 *pte)
{
    struct ref_leaf lf;
    if (!ref_walk(ipa, &lf) || !(lf.desc & BIT(10)))
        return false;
    u64 l1_ipa = (lf.desc & GENMASK(47, 12) & ~(lf.size - 1)) | (ipa & (lf.size - 1) & ~4095ULL);
    struct hv_pt_hw_info l0;
    if (!hv_pt_lookup_hw(l1_ipa, &l0))
        return false;
    u32 s2ap = (lf.desc >> 6) & 3, mem = (lf.desc >> 2) & 15, l0m = l0.memattr;
    if (!l0.writable)
        s2ap &= 1;
    if ((l0m & 0xc) == 0) { /* L0 Device wins; the stronger Device type of the two */
        if ((mem & 0xc) != 0 || l0m < mem)
            mem = l0m;
    } else if (l0m == 5 && (mem & 0xc) != 0) { /* L0 Normal-NC over L1 Normal */
        mem = 5;
    }
    *pte = (l0.pa & GENMASK(47, 12)) | BIT(10) | ((u64)mem << 2) | ((u64)s2ap << 6) |
           (lf.desc & GENMASK(9, 8)) | (lf.desc & GENMASK(54, 53));
    return true;
}

static void check_pages(u64 lo, u64 hi)
{
    if (hi > WIN_GB * GiB)
        hi = WIN_GB * GiB;
    for (u64 ipa = lo & ~4095ULL; ipa < hi; ipa += 4096) {
        u64 p = ipa >> 12, want = 0;
        bool blk, have = ref_expected(ipa, &want);
        u64 sh = shadow_entry(ipa, &blk);
        if (sh && (!have || (sh & CMP_MASK) != want))
            fail("stale shadow entry", ipa, sh, have ? want : 0);
        if (tlb_pte[p] && (!have || (tlb_pte[p] & CMP_MASK) != want))
            fail("stale TLB entry survives (no hardware TLBI)", ipa, tlb_pte[p], have ? want : 0);
    }
}

/* ---- L1 table construction ---- */
static u64 *new_table(void)
{
    u64 *t = aligned_alloc(4096, 4096);
    memset(t, 0, 4096);
    return t;
}

/* L1 uses a concatenated root. Only table descriptors above L3 own children. */
static void free_table(u64 *table, unsigned level)
{
    if (level < 3) {
        unsigned entries = level == 1 ? 1024 : 512;
        for (unsigned i = 0; i < entries; i++)
            if ((table[i] & 3) == 3)
                free_table((u64 *)(table[i] & GENMASK(47, 12)), level + 1);
    }
    free(table);
}

static u64 rnd_attrs(void)
{
    static const u32 mem[] = {0xf, 0xf, 0xf, 0xf, 0x5, 0x0};
    u64 s2ap = rndn(8) < 6 ? 3 : rndn(3);
    u64 xn = rndn(4) == 0 ? 2 : (rndn(8) == 0 ? rndn(4) : 0);
    u64 af = rndn(16) ? BIT(10) : 0;
    return af | ((u64)mem[rndn(ARRAY_SIZE(mem))] << 2) | (s2ap << 6) | (3ULL << 8) | (xn << 53);
}

/* A random L1 IPA for a leaf of `size`, inside the L0 mock's interesting regions. */
static u64 rnd_oa(u64 size)
{
    static const u64 lo[] = {
        0, 3 * GiB, 4 * GiB, 4 * GiB + GiB / 2, 5 * GiB, 5 * GiB + (64ULL << 20)};
    static const u64 len[] = {3 * GiB, 64ULL << 20, GiB / 2, GiB / 2, 64ULL << 20, 64ULL << 20};
    u32 i = (u32)rndn(ARRAY_SIZE(lo));
    if (size > len[i])
        i = 0;
    return (lo[i] + rndn(len[i] / size) * size) & GENMASK(47, 12);
}

static u64 *new_l3(u64 oa_base, bool linear)
{
    u64 *t = new_table();
    u64 attrs = rnd_attrs();
    for (u64 k = 0; k < 512; k++) {
        if (rndn(10) < 2)
            continue;
        if (rndn(4) == 0)
            attrs = rnd_attrs();
        u64 oa = linear ? oa_base + (k << 12) : rnd_oa(4096);
        t[k] = oa | attrs | 3;
    }
    return t;
}

static u64 *new_l2(void)
{
    u64 *t = new_table();
    for (u64 j = 0; j < 512; j++) {
        u64 c = rndn(8);
        if (c < 2)
            continue;
        if (c < 4)
            t[j] = rnd_oa(2ULL << 20) | rnd_attrs() | 1;
        else
            t[j] = (u64)new_l3(rnd_oa(2ULL << 20), rndn(4) != 0) | 3;
    }
    return t;
}

static void build_l1(void)
{
    l1_root = aligned_alloc(8192, 8192);
    memset(l1_root, 0, 8192);
    l1_root[0] = (u64)new_l2() | 3;
    l1_root[1] = (1 * GiB) | BIT(10) | (0xfULL << 2) | (3ULL << 6) | (3ULL << 8) | 1;
    l1_root[2] = (4 * GiB) | BIT(10) | (0xfULL << 2) | (3ULL << 6) | (3ULL << 8) | 1;
    l1_root[3] = (u64)new_l2() | 3;
    l1_vttbr = (5ULL << 48) | (u64)l1_root;
    /* T0SZ=24 (40-bit), SL0=1 (level 1), 4K granule, inner shareable WB */
    l1_vtcr = 24 | (1ULL << 6) | (1ULL << 8) | (1ULL << 10) | (3ULL << 12);
}

/* ---- the operations ---- */
static u64 rnd_ipa(void)
{
    return rndn(WIN_GB) * GiB + rndn(GiB);
}

static void do_fault(void)
{
    u64 ipa = rnd_ipa();
    bool w = rndn(10) < 3, x = !w && rndn(7) == 0, el0 = rndn(4) == 0;
    u64 l1_ipa = 0;
    u32 fsc = 0;
    enum hv_s2_fault_res res =
        hv_shadow_s2_handle_fault(l1_vttbr, l1_vtcr, ipa, w, x, el0, &l1_ipa, &fsc);
    n_fault[res]++;

    struct ref_leaf lf;
    bool ok = ref_walk(ipa, &lf) && (lf.desc & BIT(10));
    if (ok) {
        u32 s2ap = (lf.desc >> 6) & 3, xn = (lf.desc >> 53) & 3;
        if (x)
            ok = !(xn == 2 || (el0 && xn == 3) || (!el0 && xn == 1));
        else
            ok = w ? (s2ap & 2) : (s2ap & 1);
    }
    enum hv_s2_fault_res want = HV_S2_INJECT_L1;
    if (ok) {
        u64 l1i = (lf.desc & GENMASK(47, 12) & ~(lf.size - 1)) | (ipa & (lf.size - 1));
        struct hv_pt_hw_info l0;
        want = hv_pt_lookup_hw(l1i, &l0) ? HV_S2_MAPPED
               : l0.is_mapped            ? HV_S2_EMULATE_L0
                                         : HV_S2_UNMAPPED_L0;
    }
    if (res != want)
        fail("fault result (F6)", ipa, res, want);
    if (res == HV_S2_MAPPED) {
        bool blk;
        if (!shadow_entry(ipa, &blk))
            fail("MAPPED but no shadow entry", ipa, 0, 0);
    }
    tlb_fill_slot(ipa);
    check_pages(ipa & ~((2ULL << 20) - 1), (ipa & ~((2ULL << 20) - 1)) + (2ULL << 20));
}

/* The TLBI L1 must issue after changing (or removing) the leaf [base, base+size). */
static void tlbi_for_leaf(u64 base, u64 size, bool single_ok)
{
    u64 c = rndn(200);
    n_inv++;
    if (single_ok && c < 110) {
        hv_shadow_s2_inv_ipa(l1_vttbr, base + (rndn(size) & ~4095ULL));
    } else if (c < 170) {
        u64 lo = base - rndn(4) * 4096, hi = base + size + rndn(4) * 4096;
        if (lo > base)
            lo = 0;
        hv_shadow_s2_inv_ipa_range(l1_vttbr, lo, (hi - lo) >> 12);
    } else if (c < 199) {
        hv_shadow_s2_inv_vm(l1_vttbr);
    } else {
        hv_shadow_s2_inv_all();
    }
}

static void do_modify(void)
{
    u64 ipa = rnd_ipa();
    struct ref_leaf lf;
    if (ref_walk(ipa, &lf)) {
        u64 old = lf.desc, c = rndn(5);
        if (c == 0)
            *lf.slot = 0;
        else if (c == 1)
            *lf.slot = old & ~BIT(10);
        else if (c == 2)
            *lf.slot = (old & ~(GENMASK(9, 2) | GENMASK(54, 53))) | (rnd_attrs() & ~BIT(10)) |
                       (old & BIT(10));
        else
            *lf.slot = (old & ~GENMASK(47, 12)) | rnd_oa(lf.size);
        tlbi_for_leaf(lf.base, lf.size, true);
        check_pages(lf.base, lf.base + lf.size);
        return;
    }
    /* Invalid somewhere: make it valid (no TLBI needed for invalid -> valid). */
    if (!(l1_root[ipa >> 30] & 1)) {
        l1_root[ipa >> 30] =
            rndn(4) ? ((u64)new_l2() | 3) : ((rndn(3) * GiB) | rnd_attrs() | BIT(10) | 1);
        return;
    }
    u64 *l2 = (u64 *)(l1_root[ipa >> 30] & GENMASK(47, 12));
    if ((l1_root[ipa >> 30] & 3) != 3)
        return;
    u64 *s2 = &l2[(ipa >> 21) & 511];
    if (!(*s2 & 1)) {
        *s2 = rndn(2) ? (rnd_oa(2ULL << 20) | rnd_attrs() | 1)
                      : ((u64)new_l3(rnd_oa(2ULL << 20), true) | 3);
        return;
    }
    if ((*s2 & 3) == 3) {
        u64 *s3 = &((u64 *)(*s2 & GENMASK(47, 12)))[(ipa >> 12) & 511];
        *s3 = rnd_oa(4096) | rnd_attrs() | 3;
    }
}

/* Break-before-make: block -> table of the same OA with new per-entry attributes. */
static void do_split(void)
{
    u64 ipa = rnd_ipa();
    struct ref_leaf lf;
    if (!ref_walk(ipa, &lf) || lf.level == 3 || (lf.level == 1 && rndn(8)))
        return;
    u64 old = lf.desc;
    *lf.slot = 0;
    tlbi_for_leaf(lf.base, lf.size, true);
    check_pages(lf.base, lf.base + lf.size);
    u64 *t = new_table(), sub = lf.size >> 9;
    u64 attrs = rnd_attrs();
    for (u64 k = 0; k < 512; k++) {
        if (rndn(8) == 0)
            attrs = rnd_attrs();
        u64 oa = (old & GENMASK(47, 12) & ~(lf.size - 1)) + k * sub;
        t[k] = oa | attrs | (lf.level == 2 ? 3 : 1);
    }
    *lf.slot = (u64)t | 3;
}

/* Break-before-make: L3 table -> 2M block. One IPA TLBI is not enough here: range or VMALLS12. */
static void do_collapse(void)
{
    u64 ipa = rnd_ipa();
    u64 d1 = l1_root[ipa >> 30];
    if ((d1 & 3) != 3)
        return;
    u64 *s2 = &((u64 *)(d1 & GENMASK(47, 12)))[(ipa >> 21) & 511];
    if ((*s2 & 3) != 3)
        return;
    u64 base = ipa & ~((2ULL << 20) - 1);
    u64 *old = (u64 *)(*s2 & GENMASK(47, 12));
    *s2 = 0;
    tlbi_for_leaf(base, 2ULL << 20, false);
    check_pages(base, base + (2ULL << 20));
    free_table(old, 3);
    *s2 = rnd_oa(2ULL << 20) | rnd_attrs() | 1;
}

/* Break-before-make: a GiB's L2 table -> one 1G block (range over the GiB, or VMALLS12). */
static void do_collapse_1g(void)
{
    u64 gb = rndn(WIN_GB);
    if ((l1_root[gb] & 3) != 3)
        return;
    u64 *old = (u64 *)(l1_root[gb] & GENMASK(47, 12));
    l1_root[gb] = 0;
    tlbi_for_leaf(gb * GiB, GiB, false);
    check_pages(gb * GiB, (gb + 1) * GiB);
    free_table(old, 2);
    static const u64 oa[] = {0, 1 * GiB, 2 * GiB, 4 * GiB};
    l1_root[gb] = oa[rndn(4)] | (rnd_attrs() | BIT(10)) | 1;
}

/* Change a run of 4K pages, then one range TLBI over exactly that run. */
static void do_range(void)
{
    u64 ipa = rnd_ipa();
    u64 d1 = l1_root[ipa >> 30];
    if ((d1 & 3) != 3)
        return;
    u64 d2 = ((u64 *)(d1 & GENMASK(47, 12)))[(ipa >> 21) & 511];
    if ((d2 & 3) != 3)
        return;
    u64 *l3 = (u64 *)(d2 & GENMASK(47, 12));
    u64 i = (ipa >> 12) & 511, n = 1 + rndn(64);
    if (i + n > 512)
        n = 512 - i;
    for (u64 k = 0; k < n; k++)
        if (l3[i + k] & 1)
            l3[i + k] =
                rndn(4) ? ((l3[i + k] & ~(GENMASK(9, 2) | GENMASK(54, 53) | BIT(10))) | rnd_attrs())
                        : 0;
    n_inv++;
    u64 base = ipa & ~4095ULL;
    hv_shadow_s2_inv_ipa_range(l1_vttbr, base, n);
    check_pages(base, base + (n << 12));
}

/* The random walk need not populate the last page before a range changes.
 * Exercise both ends of the half-open interval on every compiler and seed. */
static void check_range_edges(void)
{
    const u64 page = 4096;
    const u64 pte = shadow_sw_leaf(page);
    for (u64 i = 0; i < 4; i++) {
        bool expected = i == 1 || i == 2;
        bool overlaps = shadow_leaf_overlaps(i * page, pte, page, 3 * page);
        if (overlaps != expected)
            fail("range edge (F3)", i * page, overlaps, expected);
    }
    printf("PASS range_edges\n");
}

/* ---- RIPAS2/IPAS2 decode against the Arm ARM (F4) ---- */
static void check_decode(void)
{
    for (unsigned crm = 0; crm < 16; crm++)
        for (unsigned op2 = 0; op2 < 8; op2++) {
            bool ipa_op = (crm == 0 && (op2 == 1 || op2 == 2 || op2 == 5 || op2 == 6)) || crm == 4;
            bool range = (crm == 0 && (op2 == 2 || op2 == 6)) ||
                         (crm == 4 && (op2 == 2 || op2 == 3 || op2 == 6 || op2 == 7));
            for (int t = 0; t < 2000; t++) {
                u64 val = rnd(), base = 0, pages = 0;
                bool r = hv_shadow_s2_decode_ipa_tlbi(crm, op2, val, &base, &pages);
                if (r != ipa_op)
                    fail("decode: op class", crm * 8 + op2, r, ipa_op);
                if (!r)
                    continue;
                u64 wb, wp;
                if (range) {
                    u64 tg = (val >> 46) & 3, sh = tg == 2 ? 14 : tg == 3 ? 16 : 12;
                    u64 scale = (val >> 44) & 3, num = (val >> 39) & 31;
                    wb = (val & GENMASK(36, 0)) << sh;
                    wp = ((num + 1) << (5 * scale + 1)) << (sh - 12);
                } else {
                    wb = (val & GENMASK(35, 0)) << 12;
                    wp = 1;
                }
                if (base != wb || pages != wp)
                    fail("decode: base/pages (F4)", val, base ^ pages, wb ^ wp);
            }
        }
    printf("PASS decode_ipa_tlbi\n");
}

static void map_slot(struct shadow_root *r, u64 slot)
{
    bool replaced;
    if (!shadow_map_leaf_locked(r, slot * GiB, 0, SZ_2M, shadow_sw_leaf(SZ_2M), &replaced, NULL))
        fail("map root slot", slot * GiB, 0, 1);
}

static void check_empty(struct shadow_root *r)
{
    for (u64 i = 0; i < shadow_l1_entries; i++)
        if (r->l1_table[i])
            fail("stale root descriptor", i * GiB, r->l1_table[i], 0);
}

static void check_root_clears(void)
{
    struct shadow_root *a = shadow_find_or_alloc_locked(1ULL << 48);
    struct shadow_root *b = shadow_find_or_alloc_locked(2ULL << 48);
    map_slot(a, 4);
    map_slot(a, 2);
    map_slot(a, 5);
    map_slot(b, shadow_l1_entries - 1);
    cleared = 0;
    hv_shadow_s2_inv_vm(a->l1_vttbr);
    check_empty(a);
    if (cleared > 4 * sizeof(u64))
        fail("VM clear bytes", 0, cleared, 4 * sizeof(u64));
    if (!b->l1_table[shadow_l1_entries - 1])
        fail("unrelated VM lost mapping", 0, 0, 1);

    map_slot(a, 0);
    cleared = 0;
    hv_shadow_s2_inv_all();
    check_empty(a);
    check_empty(b);
    if (cleared > 2 * sizeof(u64))
        fail("global clear bytes", 0, cleared, 2 * sizeof(u64));
    cleared = 0;
    hv_shadow_s2_inv_all();
    if (cleared)
        fail("empty clear bytes", 0, cleared, 0);

    /* Fill the remaining slots and evict the oldest binding. */
    map_slot(a, shadow_l1_entries - 1);
    for (u64 i = 3; i <= SHADOW_MAX_ROOTS; i++)
        shadow_find_or_alloc_locked(i << 48);
    cleared = 0;
    struct shadow_root *next = shadow_find_or_alloc_locked((SHADOW_MAX_ROOTS + 1ULL) << 48);
    if (next != a)
        fail("unexpected eviction", 0, next->hw_vmid, a->hw_vmid);
    check_empty(next);
    if (cleared > sizeof(u64))
        fail("eviction clear bytes", 0, cleared, sizeof(u64));
    printf("PASS root_clears\n");
}

int main(int argc, char **argv)
{
    unsigned long steps = argc > 1 ? strtoul(argv[1], NULL, 0) : 20000;
    unsigned seeds = argc > 2 ? (unsigned)strtoul(argv[2], NULL, 0) : 4;
    tlb_pte = calloc(WIN_PAGES, 8);
    tlb_blk = calloc(WIN_PAGES, 1);
    rng_state = 0x9e3779b97f4a7c15ULL;
    check_range_edges();
    check_decode();
    hv_shadow_s2_init();
    check_root_clears();
    for (unsigned s = 0; s < seeds; s++) {
        rng_state = 0x243f6a8885a308d3ULL * (s + 1);
        hv_shadow_s2_inv_all();
        mock_VTTBR_EL2 = 0;
        build_l1();
        for (step = 0; step < steps; step++) {
            u64 c = rndn(1000);
            if (c < 550)
                do_fault();
            else if (c < 750)
                do_modify();
            else if (c < 830)
                do_split();
            else if (c < 890)
                do_collapse();
            else if (c < 990)
                do_range();
            else if (c < 998)
                do_collapse_1g();
            else
                hv_shadow_s2_inv_all();
            if (step % 512 == 511) {
                check_pages(0, WIN_GB * GiB);
                n_full++;
            }
        }
        check_pages(0, WIN_GB * GiB);
        free_table(l1_root, 1);
        printf("PASS seed %u\n", s);
    }
    free(tlb_blk);
    free(tlb_pte);
    u64 used, total, flushes, roots;
    hv_shadow_s2_stats(&used, &total, &flushes, &roots);
    printf("RESULT ok steps=%lu seeds=%u mapped=%lu emul=%lu inject=%lu unmapped=%lu inv=%lu "
           "full_checks=%lu pool=%llu/%llu flushes=%llu\n",
           steps, seeds, n_fault[HV_S2_MAPPED], n_fault[HV_S2_EMULATE_L0], n_fault[HV_S2_INJECT_L1],
           n_fault[HV_S2_UNMAPPED_L0], n_inv, n_full, (unsigned long long)used,
           (unsigned long long)total, (unsigned long long)flushes);
    return 0;
}
