# SPDX-License-Identifier: MIT
"""The stock-SPTM AMCC shadow reads /chosen/lock-regs/amcc on every chip.

The reader, the shadow and the AMCC hook are the production source, compiled
against a modeled ADT and MCC driver: a well-formed node of any geometry is
admitted when its apertures are the memory controller's AMCC windows (the MCC
driver's, or /arm-io/mcc reg[amcc-reg-idx + i] where there is no driver), and a
missing, malformed or MCC-inconsistent one is refused.
"""
from test_smp_timeouts import REPO, compile_and_run


def reader_source():
    source = (REPO / "src/sptm_virt_s2.c").read_text()
    start = source.index("static u64 amcc_lock_shadow[")
    end = source.index("/*\n * T8142 keeps its own plane-offset shadow")
    return source[start:end]


def test_no_chip_or_aperture_numbers_in_reader():
    source = reader_source()
    for token in ("T8122", "0x220000000", "0x222000000", "0x690", "0x1c00", "25G83", "J613"):
        assert token not in source
    full = (REPO / "src/sptm_virt_s2.c").read_text()
    assert "return amcc_uses_plane_offsets() || amcc_lockregs_parse(&lr);" in full
    assert 'panic("SPTM-virt[amcc]: lock-regs shadow setup failed' in full


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint16_t u16;
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define BIT(x) (1UL << (x))
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-const-variable"
static u32 sptm_virt_amcc_nolock = 1; /* defined just before the slice */
/* aura's printf takes u64 as %lx; a host's u64 may be unsigned long long. */
static int model_printf(const char *fmt, ...) { (void)fmt; return 0; }
#define printf model_printf
static const void *adt = (const void *)1;

/* A modeled ADT: node 1 is /chosen/lock-regs/amcc, nodes 2.. its children, node 40 is
 * /arm-io/mcc (when have_mcc) with its translated reg entries in mcc_reg[]. */
struct prop { int node; const char *name; u32 len; unsigned char data[72]; };
static struct prop props[128];
static int nprops, nchildren, have_node;
static int adt_path_offset(const void *t, const char *path)
{
    (void)t;
    return have_node && !strcmp(path, "/chosen/lock-regs/amcc") ? 1 : -1;
}
static const void *adt_getprop(const void *t, int node, const char *name, u32 *len)
{
    (void)t;
    for (int i = 0; i < nprops; i++)
        if (props[i].node == node && !strcmp(props[i].name, name)) {
            if (len)
                *len = props[i].len;
            return props[i].data;
        }
    return NULL;
}
#define MCC_NODE 40
static int have_mcc, mcc_nreg;
static u64 mcc_reg[64][2];
static int adt_path_offset_trace(const void *t, const char *path, int *offsets)
{
    (void)t;
    offsets[0] = MCC_NODE;
    return have_mcc && !strcmp(path, "/arm-io/mcc") ? MCC_NODE : -1;
}
static int adt_get_reg(const void *t, int *path, const char *prop, int idx, u64 *a, u64 *s)
{
    (void)t;
    assert(path[0] == MCC_NODE && !strcmp(prop, "reg"));
    if (idx < 0 || idx >= mcc_nreg)
        return -1;
    *a = mcc_reg[idx][0];
    *s = mcc_reg[idx][1];
    return 0;
}

/* The hook's view of the hardware: every access that reaches it is counted. */
struct exc_info { u64 elr; };
static int mmio_calls;
static u64 mmio_value;
static void sptm_virt_mmio_rw(u64 addr, u64 *val, bool write, int width)
{
    (void)addr; (void)width;
    mmio_calls++;
    if (!write)
        *val = mmio_value;
}

static int adt_get_child_count(const void *t, int node) { (void)t; return node == 1 ? nchildren : 0; }
static int adt_first_child_offset(const void *t, int node) { (void)t; (void)node; return 2; }
static int adt_next_sibling_offset(const void *t, int node) { (void)t; return node + 1; }
#define ADT_FOREACH_CHILD(adt, node)                                                     \
    for (int _child_count = adt_get_child_count(adt, node); _child_count; _child_count = 0) \
        for (node = adt_first_child_offset(adt, node); _child_count--;                   \
             node = adt_next_sibling_offset(adt, node))

static u64 mcc_base[16], mcc_stride;
static int mcc_n, mcc_planes;
static int mcc_plane_info(int mcc, u64 *base, u64 *stride, int *count)
{
    if (mcc < 0 || mcc >= mcc_n)
        return -1;
    *base = mcc_base[mcc];
    *stride = mcc_stride;
    *count = mcc_planes;
    return 0;
}

static void del(int node, const char *name)
{
    for (int i = 0; i < nprops; i++)
        if (props[i].node == node && !strcmp(props[i].name, name))
            props[i] = props[--nprops];
}
static void set(int node, const char *name, const void *data, u32 len)
{
    del(node, name);
    props[nprops].node = node;
    props[nprops].name = name;
    props[nprops].len = len;
    memcpy(props[nprops].data, data, len);
    nprops++;
}
static void set32(int node, const char *name, u32 v) { set(node, name, &v, 4); }
static void bank(int node, u32 first)
{
    static const char *const names[] = {"lower-limit-reg-offset", "upper-limit-reg-offset",
        "enable-reg-offset", "lock-reg-offset", "write-disable-reg-offset"};
    for (int i = 0; i < 5; i++)
        set32(node, names[i], first + 4 * i);
    set32(node, "lock-reg-mask", 1); /* unrelated properties are ignored */
}
/* Geometry A: two apertures of two planes, one bank, a cache status. */
static void geometry_a(void)
{
    const u64 ap[2] = {0x200000000ULL, 0x204000000ULL};
    nprops = 0;
    have_node = 1;
    have_mcc = 0;
    mcc_nreg = 0;
    nchildren = 1;
    set(1, "aperture-phys-addr", ap, sizeof(ap));
    set32(1, "aperture-count", 2);
    set32(1, "aperture-size", 0x200000);
    set32(1, "plane-count", 2);
    set32(1, "plane-stride", 0x40000);
    set32(1, "cache-status-reg-offset", 0x1800);
    set32(1, "cache-status-reg-mask", 1);
    set32(1, "cache-status-reg-value", 0);
    bank(2, 0x600);
    mcc_n = 2;
    mcc_base[0] = ap[0];
    mcc_base[1] = ap[1];
    mcc_stride = 0x40000;
    mcc_planes = 2;
}
'''


def test_lockregs_reader(tmp_path):
    harness = HARNESS + reader_source() + r'''
int main(void)
{
    struct amcc_lockregs lr;

    geometry_a();
    assert(amcc_lockregs_parse(&lr));
    assert(lr.napertures == 2 && lr.nplanes == 2 && lr.nbanks == 1);
    assert(lr.aperture[1] == 0x204000000ULL && lr.plane_stride == 0x40000);
    assert(lr.bank_reg[0][0] == 0x600 && lr.bank_reg[0][4] == 0x610);
    assert(lr.has_cache_status && lr.cache_status == 0x1800 && lr.cache_status_mask == 1);
    /* 8-byte counts are read as mcc_get_count() reads them. */
    { u64 v = 2; set(1, "plane-count", &v, 8); }
    assert(amcc_lockregs_parse(&lr) && lr.nplanes == 2);

    /* Geometry B: one aperture of four planes, two banks, no cache status. */
    {
        const u64 ap[1] = {0x300000000ULL};
        geometry_a();
        set(1, "aperture-phys-addr", ap, sizeof(ap));
        set32(1, "aperture-count", 1);
        set32(1, "plane-count", 4);
        set32(1, "plane-stride", 0x8000);
        del(1, "cache-status-reg-offset");
        del(1, "cache-status-reg-mask");
        del(1, "cache-status-reg-value");
        nchildren = 2;
        bank(3, 0x700);
        mcc_n = 1;
        mcc_base[0] = ap[0];
        mcc_stride = 0x8000;
        mcc_planes = 4;
        assert(amcc_lockregs_parse(&lr));
        assert(lr.nbanks == 2 && lr.nplanes == 4 && !lr.has_cache_status);
        amcc_lr = lr;
        assert(amcc_lr_is_shadow(0x300008000ULL + 0x70c));
        assert(!amcc_lr_is_shadow(0x300008000ULL + 0x614));
    }

    /* Empty sibling children (no *-reg-offset properties) are skipped, as on
     * live ADTs with unpopulated secondary CTRR banks; partial banks still fail. */
    {
        geometry_a();
        nchildren = 4; /* node 2 is populated; nodes 3, 4, 5 have no bank props */
        set32(3, "lock-reg-mask", 1); /* unrelated property on an empty bank */
        assert(amcc_lockregs_parse(&lr));
        assert(lr.nbanks == 1);
        /* A single bank property on node 3 makes it a partial bank -> refused. */
        set32(3, "lower-limit-reg-offset", 0x700);
        assert(!amcc_lockregs_parse(&lr));
    }

    /* Multi-aperture 4-bank geometries up to 8 apertures x 4 planes x 4 banks (640 regs). */
    {
        const struct { u32 naps; u32 nplanes; } cases[] = {
            {2, 2}, /* 80 shadow regs */
            {4, 4}, /* 320 shadow regs */
            {8, 2}, /* 320 shadow regs */
            {8, 4}, /* 640 shadow regs (max capacity) */
        };
        for (unsigned c = 0; c < ARRAY_SIZE(cases); c++) {
            u64 ap[8];
            geometry_a();
            for (u32 i = 0; i < cases[c].naps; i++) {
                ap[i] = 0x200000000ULL + (u64)i * 0x4000000ULL;
                mcc_base[i] = ap[i];
            }
            set(1, "aperture-phys-addr", ap, cases[c].naps * sizeof(u64));
            set32(1, "aperture-count", cases[c].naps);
            set32(1, "plane-count", cases[c].nplanes);
            nchildren = 4;
            for (int b = 0; b < 4; b++)
                bank(2 + b, 0x600 + 0x40 * b);
            mcc_n = (int)cases[c].naps;
            mcc_planes = (int)cases[c].nplanes;
            assert(amcc_lockregs_parse(&lr));
            assert(lr.napertures == cases[c].naps && lr.nplanes == cases[c].nplanes &&
                   lr.nbanks == 4);
        }
        /* 9 apertures exceeds AMCC_LR_MAX_APERTURES -> refused. */
        u64 ap9[9];
        geometry_a();
        for (u32 i = 0; i < 9; i++) {
            ap9[i] = 0x200000000ULL + (u64)i * 0x4000000ULL;
            mcc_base[i] = ap9[i];
        }
        set(1, "aperture-phys-addr", ap9, sizeof(ap9));
        set32(1, "aperture-count", 9);
        mcc_n = 9;
        assert(!amcc_lockregs_parse(&lr));
    }

    /* Refusals. Each starts from the admitted geometry A. */
    geometry_a(); have_node = 0; assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set32(1, "aperture-count", 3); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); del(1, "aperture-size"); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set(1, "aperture-phys-addr", "\0\0\0", 3); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set32(1, "plane-stride", 0x41000); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set32(1, "plane-count", 0); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set32(1, "plane-stride", 0x200000); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); { u64 v = 1ULL << 32; set(1, "plane-count", &v, 8); }
    assert(!amcc_lockregs_parse(&lr));
    geometry_a(); { u16 v = 2; set(1, "plane-count", &v, 2); } assert(!amcc_lockregs_parse(&lr));
    geometry_a(); del(1, "cache-status-reg-value"); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set32(1, "cache-status-reg-value", 2); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); del(2, "lock-reg-offset"); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set32(2, "lock-reg-offset", 0x4000); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set32(2, "lock-reg-offset", 0x602); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set32(2, "lock-reg-offset", 0x600); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); set32(2, "lock-reg-offset", 0x1800); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); nchildren = 0; assert(!amcc_lockregs_parse(&lr));
    geometry_a(); nchildren = 2; bank(3, 0x600); assert(!amcc_lockregs_parse(&lr));
    geometry_a(); nchildren = 5; for (int n = 2; n < 7; n++) bank(n, 0x100 * n);
    assert(!amcc_lockregs_parse(&lr));
    geometry_a(); mcc_base[1] += 0x4000; assert(!amcc_lockregs_parse(&lr));
    geometry_a(); mcc_planes = 4; assert(!amcc_lockregs_parse(&lr));
    geometry_a(); mcc_stride = 0x80000; assert(!amcc_lockregs_parse(&lr));
    geometry_a(); mcc_n = 1; assert(!amcc_lockregs_parse(&lr));
    geometry_a(); mcc_n = 3; assert(!amcc_lockregs_parse(&lr));
    return 0;
}
'''
    compile_and_run(tmp_path, "amcc-lockregs", harness)


def test_lockregs_shadow(tmp_path):
    harness = HARNESS + reader_source() + r'''
int main(void)
{
    geometry_a();
    assert(amcc_lockregs_parse(&amcc_lr));
    amcc_lr_shadow_fill();
    /* Every bank register of every plane is in the table before the guest runs. */
    assert(amcc_lr_nshadow == 2 * 2 * 1 * 5);
    const u64 pages[] = {0x200000000ULL, 0x200040000ULL, 0x204000000ULL, 0x204040000ULL};
    for (unsigned p = 0; p < ARRAY_SIZE(pages); p++) {
        for (u32 r = 0; r < 5; r++) {
            u64 pa = pages[p] + 0x600 + 4 * r, value = ~0ULL;
            /* A bank register the guest reads before writing starts at zero (unlocked). */
            assert(amcc_shadow_rw(pa, &value, false) && value == 0);
        }
    }
    for (unsigned p = 0; p < ARRAY_SIZE(pages); p++) {
        for (u32 r = 0; r < 5; r++) {
            u64 pa = pages[p] + 0x600 + 4 * r, value = 0xfeed0000 + p * 16 + r;
            assert(amcc_lr_is_shadow(pa));
            assert(amcc_shadow_rw(pa, &value, true));
            value = ~0ULL;
            assert(amcc_shadow_rw(pa, &value, false));
            assert(value == 0xfeed0000 + p * 16 + r);
        }
    }
    /* Nothing is allocated at run time: an address outside the planes has no entry, and the
     * table does not grow. */
    u64 other = 1;
    assert(!amcc_shadow_rw(0x208000600ULL, &other, true));
    assert(!amcc_shadow_rw(0x208000600ULL, &other, false));
    assert(amcc_lr_nshadow == 20);
    assert(!amcc_lr_is_shadow(0x200001800ULL));
    assert(!amcc_lr_is_shadow(0x200000614ULL));
    return 0;
}
'''
    compile_and_run(tmp_path, "amcc-lockregs-shadow", harness)


# The lock-regs and /arm-io/mcc shapes of the live ADTs of the lab Macs (traces/boot/
# 20261128-live-adts, 20261127-kboard-adts on the swarm store): node and property values
# only (hardware facts), reg entries already translated through /arm-io's ranges. The
# four CTRR banks share one layout on T6040, T6050 and T8140: bank k's lower/upper limit,
# enable, lock and write-disable registers at 0xaa0/0xab0/0xac0/0xad0/0xae0 + 4 * k.
SHAPES = r'''
struct shape {
    const char *mcc;         /* /arm-io/mcc compatible, for messages only */
    u32 reg_idx, count, enable;
    u64 window0, window_step, window_size; /* reg[reg_idx + i] = window0 + i * window_step */
    u32 cs_off, cs_mask, cs_value;
};
/* K116s, K114s and J714s (mcc,t6050): AMCCs 4-7 are fused off, lock-regs lists AMCCs 0-3. */
static const struct shape t6050_k116s = {"mcc,t6050", 14, 8, 0x0f, 0x2220000000ULL, 0x2000000,
                                         0x140000, 0x82c, 1, 1};
/* J716c (mcc,t6050): all eight AMCCs; 8 x 4 planes x 4 banks x 5 = 640 shadowed registers. */
static const struct shape t6050_j716c = {"mcc,t6050", 14, 8, 0xff, 0x2220000000ULL, 0x2000000,
                                         0x140000, 0x82c, 1, 1};
/* J616s, M4 Pro (mcc,t6041). */
static const struct shape t6040_j616s = {"mcc,t6041", 12, 4, 0x0f, 0x220000000ULL, 0x2000000,
                                         0x200000, 0x2800, 0x1f, 0};
/* J700 (mcc,t8140): one AMCC. */
static const struct shape t8140_j700 = {"mcc,t8140", 2, 1, 0x01, 0x220000000ULL, 0,
                                        0x140000, 0x2800, 0x1f, 0};

static void ctrr_banks(void)
{
    static const char *const names[] = {"lower-limit-reg-offset", "upper-limit-reg-offset",
        "enable-reg-offset", "lock-reg-offset", "write-disable-reg-offset"};
    nchildren = 4;
    for (int k = 0; k < 4; k++) {
        for (int r = 0; r < 5; r++)
            set32(2 + k, names[r], 0xaa0 + 0x10 * r + 4 * k);
        set32(2 + k, "page-size-shift", 14);
    }
}

/* The ADT of a Mac of this shape: /arm-io/mcc with its AMCC windows after unrelated reg
 * entries, and lock-regs listing the enabled AMCCs in AMCC order. No MCC driver. */
static void shape(const struct shape *s)
{
    u64 ap[8];
    u32 n = 0;
    nprops = 0;
    have_node = 1;
    have_mcc = 1;
    mcc_n = 0;
    mcc_nreg = s->reg_idx + s->count;
    for (u32 i = 0; i < s->reg_idx; i++) {
        mcc_reg[i][0] = 0x80000000ULL + i * 0x10000;
        mcc_reg[i][1] = 0x4000;
    }
    for (u32 i = 0; i < s->count; i++) {
        mcc_reg[s->reg_idx + i][0] = s->window0 + i * s->window_step;
        mcc_reg[s->reg_idx + i][1] = s->window_size;
        if (s->enable & (1u << i))
            ap[n++] = s->window0 + i * s->window_step;
    }
    set32(MCC_NODE, "amcc-reg-idx", s->reg_idx);
    set32(MCC_NODE, "amcc-count", s->count);
    set32(MCC_NODE, "amcc-enable-mask", s->enable);
    set32(MCC_NODE, "dcs-count-per-amcc", 4);
    set(1, "aperture-phys-addr", ap, n * sizeof(u64));
    set32(1, "aperture-count", n);
    set32(1, "aperture-size", (u32)s->window_size);
    set32(1, "plane-count", 4);
    set32(1, "plane-stride", 0x40000);
    set32(1, "cache-status-reg-offset", s->cs_off);
    set32(1, "cache-status-reg-mask", s->cs_mask);
    set32(1, "cache-status-reg-value", s->cs_value);
    ctrr_banks();
}

/* The MCC driver's instances, in the order given (indices into lock-regs' apertures). */
static void driver(const int *order, int n)
{
    const u64 *ap = NULL;
    for (int i = 0; i < nprops; i++)
        if (props[i].node == 1 && !strcmp(props[i].name, "aperture-phys-addr"))
            ap = (const u64 *)props[i].data;
    assert(ap);
    mcc_n = n;
    for (int i = 0; i < n; i++)
        mcc_base[i] = ap[order[i]];
    mcc_stride = 0x40000;
    mcc_planes = 4;
}
'''


def test_lockregs_admits_live_adt_shapes(tmp_path):
    harness = HARNESS + reader_source() + SHAPES + r'''
int main(void)
{
    struct amcc_lockregs lr;

    /* T6050 (J716c, K116s): no MCC driver; the apertures are /arm-io/mcc's enabled AMCC windows. */
    shape(&t6050_k116s);
    assert(amcc_lockregs_parse(&lr));
    assert(lr.napertures == 4 && lr.nplanes == 4 && lr.nbanks == 4 && lr.has_cache_status);
    assert(lr.aperture[3] == 0x2226000000ULL && lr.cache_status == 0x82c);
    shape(&t6050_j716c);
    assert(amcc_lockregs_parse(&amcc_lr));
    assert(amcc_lr.napertures == 8);
    amcc_lr_shadow_fill();
    assert(amcc_lr_nshadow == 640);

    /* T6040 (J616s): the driver's order is not lock-regs' order; matched by address. */
    {
        static const int same[] = {0, 1, 2, 3}, other[] = {2, 0, 3, 1};
        shape(&t6040_j616s);
        driver(same, 4);
        assert(amcc_lockregs_parse(&lr));
        driver(other, 4);
        assert(amcc_lockregs_parse(&lr));
        /* The driver refuses an MCC whose cache status iBoot did not leave: the ADT decides. */
        mcc_n = 0;
        assert(amcc_lockregs_parse(&lr));
        /* A fused-off AMCC 1: lock-regs and the driver both leave it out. */
        {
            struct shape fused = t6040_j616s;
            static const int three[] = {2, 0, 1};
            fused.enable = 0x0d;
            shape(&fused);
            assert(amcc_lockregs_parse(&lr) && lr.napertures == 3);
            assert(lr.aperture[1] == 0x224000000ULL);
            driver(three, 3);
            assert(amcc_lockregs_parse(&lr));
        }
    }

    /* T8140 (J700): one AMCC, with and without the driver. */
    {
        static const int one[] = {0};
        shape(&t8140_j700);
        driver(one, 1);
        assert(amcc_lockregs_parse(&lr));
        assert(lr.napertures == 1 && lr.aperture[0] == 0x220000000ULL && lr.nbanks == 4);
        mcc_n = 0;
        assert(amcc_lockregs_parse(&lr));
    }
    return 0;
}
'''
    compile_and_run(tmp_path, "amcc-lockregs-live-shapes", harness)


def test_lockregs_refuses_apertures_that_are_not_amcc_windows(tmp_path):
    harness = HARNESS + reader_source() + SHAPES + r'''
int main(void)
{
    struct amcc_lockregs lr;

    /* A fused-off AMCC listed as an aperture. */
    {
        u64 ap[4] = {0x2220000000ULL, 0x2222000000ULL, 0x2224000000ULL, 0x2228000000ULL};
        shape(&t6050_k116s);
        set(1, "aperture-phys-addr", ap, sizeof(ap));
        assert(!amcc_lockregs_parse(&lr));
    }
    /* An enabled AMCC that lock-regs does not list. */
    shape(&t6050_k116s); set32(MCC_NODE, "amcc-enable-mask", 0x1f); assert(!amcc_lockregs_parse(&lr));
    /* An AMCC window of another size. */
    shape(&t6050_k116s); mcc_reg[15][1] = 0x100000; assert(!amcc_lockregs_parse(&lr));
    /* An aperture at an address no AMCC window has. */
    shape(&t6050_k116s); mcc_reg[16][0] += 0x4000; assert(!amcc_lockregs_parse(&lr));
    /* The same aperture twice. */
    {
        u64 ap[4] = {0x2220000000ULL, 0x2222000000ULL, 0x2222000000ULL, 0x2226000000ULL};
        shape(&t6050_k116s);
        set(1, "aperture-phys-addr", ap, sizeof(ap));
        assert(!amcc_lockregs_parse(&lr));
    }
    /* Enable mask past amcc-count, or empty; AMCC windows past the reg list. */
    shape(&t6050_k116s); set32(MCC_NODE, "amcc-enable-mask", 0x10f); assert(!amcc_lockregs_parse(&lr));
    shape(&t6050_k116s); set32(MCC_NODE, "amcc-enable-mask", 0); assert(!amcc_lockregs_parse(&lr));
    shape(&t6050_k116s); mcc_nreg = 17; assert(!amcc_lockregs_parse(&lr));
    shape(&t6050_k116s); set32(MCC_NODE, "amcc-count", 0); assert(!amcc_lockregs_parse(&lr));
    /* Neither an MCC driver nor amcc-reg-idx: nothing to check the apertures against. */
    shape(&t6050_k116s); del(MCC_NODE, "amcc-reg-idx"); assert(!amcc_lockregs_parse(&lr));
    shape(&t6050_k116s); have_mcc = 0; assert(!amcc_lockregs_parse(&lr));
    /* A driver that disagrees does not override the ADT, and the ADT does not rescue a
     * lock-regs node the ADT itself contradicts. */
    {
        static const int same[] = {0, 1, 2, 3};
        shape(&t6040_j616s);
        driver(same, 4);
        mcc_stride = 0x80000;
        assert(amcc_lockregs_parse(&lr));
        mcc_reg[13][0] += 0x4000;
        assert(!amcc_lockregs_parse(&lr));
    }
    return 0;
}
'''
    compile_and_run(tmp_path, "amcc-lockregs-not-windows", harness)


def test_amcc_hook_refuses_wide_and_narrow_shadow_accesses(tmp_path):
    harness = HARNESS + reader_source() + SHAPES + r'''
static struct exc_info ctx;
static bool hook(u64 addr, u64 *val, bool write, int width)
{
    return amcc_hook(&ctx, addr, val, write, width);
}
int main(void)
{
    u64 v[4] = {0};
    /* A plane page of K116s: aperture 1, plane 2. Lock bank a at +0xad0, cache status +0x82c. */
    const u64 page = 0x2222000000ULL + 2 * 0x40000;

    shape(&t6050_k116s);
    assert(amcc_lockregs_parse(&amcc_lr));
    amcc_lr_shadow_fill();
    amcc_lr_ready = true;

    /* 32-bit accesses use the shadow and never reach the hardware. */
    mmio_calls = 0;
    v[0] = 1;
    assert(hook(page + 0xad0, v, true, 2));
    v[0] = 0;
    assert(hook(page + 0xad0, v, false, 2) && v[0] == 1);
    assert(mmio_calls == 0);

    /* 64-bit at the lock offset and at lock offset - 4; a pair; a byte; a halfword; a
     * misaligned word; reads too: refused, the hardware untouched. */
    struct { u32 off; int width; } refused[] = {
        {0xad0, 3}, {0xacc, 3}, {0xac8, 4}, {0xad0, 4}, {0xad3, 0}, {0xad2, 1}, {0xace, 2},
        {0xa9c, 3}, /* reaches bank a's lower limit at 0xaa0 */
        {0x828, 3}, {0x82c, 3}, {0x82f, 0}, {0x820, 4}, /* the cache-status word */
        {0xac0, 6}, /* a cache-line-sized access (DC ZVA) */
    };
    for (unsigned i = 0; i < ARRAY_SIZE(refused); i++) {
        for (int w = 0; w < 2; w++) {
            mmio_calls = 0;
            v[0] = v[1] = ~0ULL;
            assert(!hook(page + refused[i].off, v, w, refused[i].width));
            assert(mmio_calls == 0);
        }
    }
    /* The shadow did not change. */
    assert(hook(page + 0xad0, v, false, 2) && v[0] == 1);

    /* Next to the shadowed words, any width reaches the hardware. */
    struct { u32 off; int width; } passed[] = {{0xa98, 3}, {0xa90, 4}, {0xaf0, 3}, {0x830, 3},
                                               {0x824, 3}, {0xa9f, 0}};
    for (unsigned i = 0; i < ARRAY_SIZE(passed); i++) {
        mmio_calls = 0;
        assert(hook(page + passed[i].off, v, true, passed[i].width));
        assert(mmio_calls == 1);
    }

    /* The cache status reads back as the value the node gives. */
    mmio_value = 0;
    assert(hook(page + 0x82c, v, false, 2) && v[0] == 1);

    /* T8142's plane-offset locks (no lock-regs shadow): a wide write that reaches a lock is
     * refused, a read still goes to the hardware, as does a lock not yet written. */
    amcc_lr_ready = false;
    sptm_virt_amcc_nolock = 7;
    mmio_calls = 0;
    assert(!hook(0x220000000ULL + 0xac8, v, true, 3));
    assert(!hook(0x220000000ULL + 0xacd, v, true, 0));
    assert(mmio_calls == 0);
    assert(hook(0x220000000ULL + 0xac8, v, false, 3) && mmio_calls == 1);
    mmio_value = 0x55;
    assert(hook(0x220000000ULL + 0xadc, v, false, 2) && v[0] == 0x55 && mmio_calls == 2);
    v[0] = 1;
    assert(hook(0x220000000ULL + 0xacc, v, true, 2) && mmio_calls == 2);
    v[0] = 0;
    assert(hook(0x220000000ULL + 0xacc, v, false, 2) && v[0] == 1 && mmio_calls == 2);
    return 0;
}
'''
    compile_and_run(tmp_path, "amcc-hook-widths", harness)
