/* SPDX-License-Identifier: MIT */
/*
 * T8142's steps around a sleep of the SoC.  See hv_s2r_t8142.h for what can go wrong here.
 *
 * Lists, order and register use are those of the Linux sleep driver (drivers/soc/apple/sleep.c,
 * GPL-2.0-only OR MIT), which takes a J815 through a deep sleep and back.
 */

#include "hv_s2r_t8142_ps.h"

#define BIT64(n) (1ULL << (n))

#define PWRGATE_BASE 0x380724000ULL
#define CLLT_BASE    0x380768000ULL
#define CLUSTER_BASE 0x380780000ULL
#define MEM_CLK      0x380038000ULL
#define CLK_SLOT(n)  (0x380038100ULL + (n) * 0x20ULL)
#define VOTER_AP     0x38270c000ULL
#define AMCC(n)      (0x220028000ULL + (n) * 0x40000ULL)
#define AMCC_CFG(n)  (0x22002a000ULL + (n) * 0x40000ULL)
#define SOCNI(n)     (0x24f010000ULL + (n) * 0x1000000ULL)
#define MCC(n)       (0x221000580ULL + (n) * 0x200000ULL)

#define PMGR "/arm-io/pmgr"
#define DRAM "/arm-io/mcc"

/* clang-format off */
const struct hv_s2r_t8142_window hv_s2r_t8142_windows[] = {
    {PMGR, 32, 0x380700000ULL, 0x0, 0x18000},    /* power-state words */
    {PMGR, 1, 0x388280000ULL, 0x0, 0x10000},     /* the always-on ones */
    {PMGR, 34, 0x380724000ULL, 0x0, 0x2000},     /* power gates */
    {PMGR, 45, 0x380768000ULL, 0x0, 0x54},       /* early wake-up */
    {PMGR, 36, 0x380780000ULL, 0x0, 0x8},        /* clusters */
    {PMGR, 47, 0x382000000ULL, 0x70c000, 0x8},   /* the AP's vote for the memory clock */
    {PMGR, 2, 0x380000000ULL, 0x38000, 0x4},     /* memory clock */
    {PMGR, 2, 0x380000000ULL, 0x38100, 0xfc0},   /* clock slots */
    {DRAM, 1, 0x220000000ULL, 0x28000, 0x8},     /* memory planes: enables */
    {DRAM, 1, 0x220000000ULL, 0x68000, 0x8},
    {DRAM, 1, 0x220000000ULL, 0xa8000, 0x8},
    {DRAM, 1, 0x220000000ULL, 0xe8000, 0x8},
    {DRAM, 1, 0x220000000ULL, 0x2a000, 0x4004},  /* memory planes: settings */
    {DRAM, 1, 0x220000000ULL, 0x6a000, 0x4004},
    {DRAM, 1, 0x220000000ULL, 0xaa000, 0x4004},
    {DRAM, 1, 0x220000000ULL, 0xea000, 0x4004},
    {DRAM, 2, 0x24f010000ULL, 0x0, 0x104},       /* fabric tables */
    {DRAM, 3, 0x250010000ULL, 0x0, 0x104},
    {DRAM, 4, 0x251010000ULL, 0x0, 0x104},
    {DRAM, 5, 0x252010000ULL, 0x0, 0x104},
    {DRAM, 6, 0x253010000ULL, 0x0, 0x104},
    {DRAM, 7, 0x254010000ULL, 0x0, 0x104},
    {DRAM, 10, 0x221000000ULL, 0x580, 0x104},    /* memory channels */
    {DRAM, 11, 0x221200000ULL, 0x580, 0x104},
    {DRAM, 12, 0x221400000ULL, 0x580, 0x104},
    {DRAM, 13, 0x221600000ULL, 0x580, 0x104},
    {DRAM, 14, 0x221800000ULL, 0x580, 0x104},
    {DRAM, 15, 0x221a00000ULL, 0x580, 0x104},
    {DRAM, 16, 0x221c00000ULL, 0x580, 0x104},
    {DRAM, 17, 0x221e00000ULL, 0x580, 0x104},
};
const size_t hv_s2r_t8142_window_count = COUNT_OF(hv_s2r_t8142_windows);

/*
 * The power-state words the OS owns.  Left out on purpose: every word the ADT keeps from the OS,
 * the memory slices' at 0x1d8..0x1f0 and 0x218..0x230 first of all, which hang a J815.
 */
static const uint32_t ps_words[HV_S2R_T8142_PS_WORDS] = {
    0x8, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40, 0x48, 0x50,
    0x58, 0x110, 0x118, 0x120, 0x138, 0x140, 0x148, 0x150, 0x158, 0x160,
    0x168, 0x170, 0x178, 0x180, 0x190, 0x198, 0x1a0, 0x1a8, 0x1b0, 0x290,
    0x298, 0x2a0, 0x2a8, 0x2b8, 0x2c0, 0x2c8, 0x2d0, 0x2d8, 0x2e0, 0x2e8,
    0x2f0, 0x2f8, 0x300, 0x308, 0x310, 0x318, 0x320, 0x328, 0x330, 0x340,
    0x348, 0x350, 0x358, 0x360, 0x368, 0x370, 0x378, 0x380, 0x388, 0x390,
    0x398, 0x3a0, 0x3a8, 0x3b0, 0x3b8, 0x3c0, 0x3c8, 0x3d0, 0x3d8, 0x3e0,
    0x3e8, 0x3f0, 0x3f8, 0x400, 0x408, 0x410, 0x418, 0x420, 0x428, 0x430,
    0x438, 0x440, 0x448, 0x450, 0x458, 0x460, 0x468, 0x470, 0x478, 0x480,
    0x488, 0x490, 0x498, 0x4a0, 0x4a8, 0x4b0, 0x4b8, 0x4c0, 0x4c8, 0x4d0,
    0x4d8, 0x4e0, 0x4e8, 0x4f0, 0x4f8, 0x500, 0x508, 0x510, 0x518, 0x520,
    0x528, 0x530, 0x538, 0x540, 0x548, 0x550, 0x558, 0x560, 0x568, 0x570,
    0x578, 0x580, 0x598, 0x5a0, 0xc00, 0x4020, 0x4028, 0x4030, 0x4038, 0x4040,
    0x4048, 0x4050, 0x4058, 0x4060, 0x8000, 0x8008, 0x8010, 0x8018, 0x8020, 0xc000,
    0xc008, 0xc010, 0x10000, 0x10008, 0x10010, 0x10018, 0x10020, 0x10028, 0x10030, 0x10038,
    0x10040, 0x10048, 0x10050, 0x10068, 0x10070, 0x10078,
};

static const uint32_t ps_aon_words[HV_S2R_T8142_PS_AON_WORDS] = {
    0x58, 0x60, 0x68, 0x70, 0x78, 0x88, 0x98, 0xa0, 0xa8, 0xc8,
    0xd0, 0xd8, 0xe0, 0xe8, 0xf0, 0xf8, 0x100, 0x4000, 0x4008, 0x4010,
    0x4018, 0x4028, 0x4030, 0x4038, 0x4048, 0x4050, 0x4058, 0x4060, 0x4068, 0x4070,
    0x4078, 0x4080, 0x4088, 0x4090, 0x40a0, 0x40a8, 0x40b8, 0x40c0, 0x40c8, 0x40d0,
    0x40d8, 0x40e0, 0x40e8, 0x40f0, 0x40f8, 0x4100, 0x4108, 0x4110, 0x4118, 0x4120,
    0x4128, 0x4130, 0x4138, 0x4140, 0x4148, 0x4150, 0x4158, 0x4160, 0x4168, 0x4170,
    0x4178, 0x4180, 0x4188, 0x8000, 0x8008, 0x8010, 0x8018, 0x8020, 0x8028, 0x8030,
    0x8038, 0x8040, 0x8048, 0x8050, 0x8058, 0x8060, 0x8068, 0x8070, 0x8078, 0x8080,
    0x8088, 0xc000, 0xc008, 0xc010, 0xc018, 0xc020, 0xc028, 0xc030, 0xc038, 0xc040,
    0xc048, 0xc050, 0xc058, 0xc060,
};

static const uint32_t ps_wake_order[] = {
    0xc00, 0x118, 0x120, 0x138, 0x170, 0x178, 0x180, 0x348, 0x358, 0x368,
    0x390, 0x398, 0x430, 0x438, 0x448, 0x458, 0x468, 0x470, 0x478, 0x480,
    0x488, 0x5a0, 0x598, 0x300, 0x2f0, 0x408, 0x410, 0x520, 0x560, 0x328,
    0x2a8, 0x320, 0x2b8, 0x3a8, 0x3b8, 0x290, 0x318, 0x10000, 0x308, 0x418,
    0x428, 0x440, 0x360,
};

static const uint32_t ps_aon_wake_order[] = {
    0x88, 0x98, 0xa0, 0xa8,
};

static const uint32_t quiesce_words[] = {
    0x2c8, 0x2d0, 0x2d8, 0x2e0, 0x290, 0x308, 0x2b8, 0x300, 0x310, 0x298,
    0x2a0, 0x408,
};
/* clang-format on */

#define PS_PASSES 2

#define PS_SEP          0xc00
#define PS_ATC0_COMMON  0x2c8
#define PS_AON_ATC0_AON 0xc8
#define PS_AON_ATC0_USB 0xd0

#define PWRGATE_ON        BIT32(31)
#define CLUSTER_ON        0xfU
#define CLUSTER_BUSY      BIT32(4)
#define CLUSTER_WAIT_US   5000
#define CLLT_EARLY_WAKE   0x50
#define CLLT_EARLY_WAKE_M (0x3U << 16)

#define AMCC_SLEEP_BITS 0x1feULL
#define AMCC_PAIR(p)    (0x3ULL << (2 * (p) + 1))
#define AMCC_CFG_CTL    0x4000
#define SOCNI_STROBE    0x100

#define MCC_ENABLES      0x4
#define MCC_LANES        0x8
#define MCC_LANES_MASK   0xc
#define MCC_GROUP(k)     (0x10 + (k) * 0x18)
#define MCC_GROUPS       10
#define MCC_GROUP_WORDS  6
#define MCC_LANE_EXTRA   0x100
#define MCC_LANE(n)      BIT32(4 * (n))
#define MCC_LANE_STRB(n) BIT32(16 + 4 * (n))

#define MEM_CLK_SLEEP 0x30000
#define CLK_SLOT_LO   0x10
#define CLK_SLOT_HI   0x14
#define CLK_TRIES     4

/* The first cores' power gates, and the clusters' power manager gates. */
static const uint32_t pwrgate_wake[] = {0x0, 0x60};
static const uint32_t pwrgate_cpm[] = {0xa0, 0xa8};

/* The efficiency cores' word, then the performance cores'. */
static const uint32_t cluster_words[] = {0x0, 0x4};

static const uint8_t socni_words[HV_S2R_T8142_SOCNI] = {15, 16, 28, 30, 21, 14};

/* The memory planes' enables go down, and come back, in pairs: plane, pair. */
static const uint8_t amcc_order[][2] = {
    {1, 0}, {2, 2}, {1, 2}, {0, 1}, {1, 3}, {0, 0}, {1, 1}, {2, 3}, {0, 3}, {2, 1}, {0, 2}, {2, 0},
};

/* Which clock slots take command 5 after their value; the others take 4. */
static const uint64_t clk_slot_cmd5[2] = {0x54aaaaaaaa000000ULL, 0x02aaaaaaa9555555ULL};

uint32_t hv_s2r_t8142_ps_offset(uint64_t pa, int *aon)
{
    *aon = pa >= PS_AON_BASE;
    return (uint32_t)(pa - (*aon ? PS_AON_BASE : PS_BASE));
}

/* It was on, and the wake left it otherwise.  Off under AUTO is fine. */
static int ps_dropped(uint32_t saved, uint32_t woke)
{
    if (!(saved & PS_TARGET))
        return 0;
    if ((saved ^ woke) & (PS_AUTO_ENABLE | PS_DEV_DISABLE | PS_TARGET))
        return 1;
    return !(saved & PS_AUTO_ENABLE) && PS_ACTUAL(woke) != (saved & PS_TARGET);
}

enum ps_todo {
    PS_UNTOUCHED = 0,
    PS_DONE,
    PS_AGAIN,
};

struct ps_bank {
    uint64_t base;
    const uint32_t *words;
    unsigned int count;
    const uint32_t *order;
    unsigned int order_count;
    const uint32_t *saved;
    uint32_t *woke;
    uint8_t *todo;
};

static void ps_bank_one(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io,
                        const struct ps_bank *b, unsigned int i)
{
    if (b->todo[i] == PS_UNTOUCHED)
        s->ps_rewoken++;
    b->todo[i] = ps_restore(io, b->base + b->words[i], b->saved[i]) ? PS_AGAIN : PS_DONE;
}

/*
 * Every domain back as the commit had it.  First the ones the others hang on, in their order,
 * whatever they read now; then any other the wake left different, and once more for one whose
 * parent came later.
 */
static void ps_rewake(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io)
{
    uint8_t todo[HV_S2R_T8142_PS_WORDS] = {0}, todo_aon[HV_S2R_T8142_PS_AON_WORDS] = {0};
    const struct ps_bank banks[] = {
        {PS_BASE, ps_words, COUNT_OF(ps_words), ps_wake_order, COUNT_OF(ps_wake_order), s->ps,
         s->ps_woke, todo},
        {PS_AON_BASE, ps_aon_words, COUNT_OF(ps_aon_words), ps_aon_wake_order,
         COUNT_OF(ps_aon_wake_order), s->ps_aon, s->ps_aon_woke, todo_aon},
    };

    s->ps_rewoken = 0;
    s->ps_late = 0;
    s->late_pa = 0;
    for (unsigned int n = 0; n < COUNT_OF(banks); n++)
        for (unsigned int i = 0; i < banks[n].count; i++)
            banks[n].woke[i] = rd(io, banks[n].base + banks[n].words[i]);

    for (unsigned int n = 0; n < COUNT_OF(banks); n++) {
        const struct ps_bank *b = &banks[n];

        for (unsigned int j = 0; j < b->order_count; j++)
            for (unsigned int i = 0; i < b->count; i++)
                if (b->words[i] == b->order[j] && (b->saved[i] & PS_TARGET))
                    ps_bank_one(s, io, b, i);
    }

    for (unsigned int pass = 0; pass < PS_PASSES; pass++) {
        for (unsigned int n = 0; n < COUNT_OF(banks); n++) {
            const struct ps_bank *b = &banks[n];

            for (unsigned int i = 0; i < b->count; i++)
                if (b->todo[i] == PS_AGAIN ||
                    (b->todo[i] == PS_UNTOUCHED && ps_dropped(b->saved[i], b->woke[i])))
                    ps_bank_one(s, io, b, i);
        }
    }

    for (unsigned int n = 0; n < COUNT_OF(banks); n++)
        for (unsigned int i = 0; i < banks[n].count; i++) {
            if (banks[n].todo[i] != PS_AGAIN)
                continue;
            if (!s->ps_late++)
                s->late_pa = banks[n].base + banks[n].words[i];
        }
}

static void amcc_clear(const struct hv_s2r_t8142_io *io, unsigned int plane, uint64_t bits)
{
    uint64_t val = io->r64(io->ctx, AMCC(plane));

    for (unsigned int b = 0; b < 64; b++) {
        if (!(bits & val & BIT64(b)))
            continue;
        io->w64(io->ctx, AMCC(plane), val & ~BIT64(b));
        val = io->r64(io->ctx, AMCC(plane));
    }
}

static void amcc_set(const struct hv_s2r_t8142_io *io, unsigned int plane, uint64_t bits)
{
    uint64_t val = io->r64(io->ctx, AMCC(plane));

    for (unsigned int b = 0; b < 64; b++) {
        if (!(bits & ~val & BIT64(b)))
            continue;
        io->w64(io->ctx, AMCC(plane), val | BIT64(b));
        val = io->r64(io->ctx, AMCC(plane));
    }
}

static void mem_save(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < HV_S2R_T8142_AMCC; i++) {
        s->amcc[i] = io->r64(io->ctx, AMCC(i));
        for (unsigned int n = 0; n < 3; n++)
            s->amcc_cfg[i][n] = io->r64(io->ctx, AMCC_CFG(i) + 8 * n);
        s->amcc_ctl[i] = rd(io, AMCC_CFG(i) + AMCC_CFG_CTL);
    }
    for (unsigned int i = 0; i < HV_S2R_T8142_SOCNI; i++)
        for (unsigned int n = 0; n < socni_words[i]; n++)
            s->socni[i][n] = rd(io, SOCNI(i) + 4 * n);
    for (unsigned int i = 0; i < HV_S2R_T8142_MCC; i++)
        for (unsigned int n = 0; n < HV_S2R_T8142_MCC_WORDS; n++)
            s->mcc[i][n] = rd(io, MCC(i) + 4 * n);
}

static void mem_stop(const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < COUNT_OF(amcc_order); i++)
        amcc_clear(io, amcc_order[i][0], AMCC_PAIR(amcc_order[i][1]));
    for (unsigned int i = 0; i < HV_S2R_T8142_AMCC; i++)
        amcc_clear(io, i, AMCC_SLEEP_BITS);

    for (unsigned int i = 0; i < HV_S2R_T8142_SOCNI; i++)
        for (unsigned int n = 0; n < socni_words[i]; n++)
            wr(io, SOCNI(i) + 4 * n, 0);

    for (unsigned int ch = 0; ch < HV_S2R_T8142_MCC; ch++) {
        uint32_t val = rd(io, MCC(ch) + MCC_ENABLES);

        for (unsigned int n = 0; val && n < 32; n++) {
            wr(io, MCC(ch) + MCC_ENABLES, val & (val - 1));
            val = rd(io, MCC(ch) + MCC_ENABLES);
        }
    }

    /* Two lanes of every channel, then the other two. */
    for (unsigned int pass = 0; pass < 2; pass++)
        for (unsigned int ch = 0; ch < HV_S2R_T8142_MCC; ch++)
            for (unsigned int n = 2 * pass; n < 2 * pass + 2; n++) {
                uint64_t mcc = MCC(ch);

                if (!(rd(io, mcc + MCC_LANES) & MCC_LANE(n)))
                    continue;
                wr(io, mcc + MCC_LANE_EXTRA, rd(io, mcc + MCC_LANE_EXTRA));
                wr(io, mcc + MCC_LANES_MASK, rd(io, mcc + MCC_LANES_MASK));
                set_bits(io, mcc + MCC_LANES, MCC_LANE_STRB(n));
                wr(io, mcc + MCC_LANES, rd(io, mcc + MCC_LANES) & ~MCC_LANE(n));
            }
}

static void clk_save(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io)
{
    s->clk_unsteady = 0;
    for (unsigned int i = 0; i < HV_S2R_T8142_CLK_SLOTS; i++) {
        uint32_t hi, lo, again;
        unsigned int tries = CLK_TRIES;

        do {
            hi = rd(io, CLK_SLOT(i) + CLK_SLOT_HI);
            lo = rd(io, CLK_SLOT(i) + CLK_SLOT_LO);
            again = rd(io, CLK_SLOT(i) + CLK_SLOT_HI);
        } while (again != hi && --tries);
        s->clk_unsteady += again != hi;
        s->clk[i][0] = lo;
        s->clk[i][1] = hi;
    }
}

static void clk_restore(const struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < HV_S2R_T8142_CLK_SLOTS; i++) {
        wr(io, CLK_SLOT(i) + CLK_SLOT_LO, s->clk[i][0]);
        wr(io, CLK_SLOT(i) + CLK_SLOT_HI, s->clk[i][1]);
        wr(io, CLK_SLOT(i), clk_slot_cmd5[i / 64] & BIT64(i % 64) ? 5 : 4);
    }
    wr(io, MEM_CLK, s->mem_clk);
}

static void byte_restore(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t saved,
                         unsigned int n)
{
    uint32_t mask = 0xffU << (8 * n);

    wr(io, pa, (rd(io, pa) & ~mask) | (saved & mask));
}

static void restore_if_changed(const struct hv_s2r_t8142_io *io, uint64_t pa, uint32_t saved)
{
    if (rd(io, pa) != saved)
        wr(io, pa, saved);
}

static void mem_restore(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < COUNT_OF(amcc_order); i++)
        amcc_set(io, amcc_order[i][0], s->amcc[amcc_order[i][0]] & AMCC_PAIR(amcc_order[i][1]));
    for (unsigned int i = 0; i < HV_S2R_T8142_AMCC; i++)
        amcc_set(io, i, s->amcc[i] & AMCC_SLEEP_BITS);

    for (unsigned int i = 0; i < HV_S2R_T8142_SOCNI; i++)
        for (unsigned int n = 0; n < socni_words[i]; n++) {
            wr(io, SOCNI(i) + 4 * n, s->socni[i][n]);
            wr(io, SOCNI(i) + SOCNI_STROBE, 1);
        }

    for (unsigned int ch = 0; ch < HV_S2R_T8142_MCC; ch++) {
        const uint32_t *saved = s->mcc[ch];
        uint32_t on = 0, groups = 0;

        /* Each group's settings, then the group. */
        for (unsigned int k = 0; k < MCC_GROUPS; k++) {
            if (!(saved[MCC_ENABLES / 4] & BIT32(k)))
                continue;
            for (unsigned int n = 0; n < MCC_GROUP_WORDS; n++)
                wr(io, MCC(ch) + MCC_GROUP(k) + 4 * n, saved[MCC_GROUP(k) / 4 + n]);
            on |= 0xfU | BIT32(4 + k);
            groups |= BIT32(k);
            set_bits(io, MCC(ch), saved[0] & on);
            set_bits(io, MCC(ch) + MCC_ENABLES, saved[MCC_ENABLES / 4] & groups);
        }
        restore_if_changed(io, MCC(ch), saved[0]);
        restore_if_changed(io, MCC(ch) + MCC_ENABLES, saved[MCC_ENABLES / 4]);
    }

    for (unsigned int pass = 0; pass < 2; pass++)
        for (unsigned int ch = 0; ch < HV_S2R_T8142_MCC; ch++)
            for (unsigned int n = 2 * pass; n < 2 * pass + 2; n++) {
                const uint32_t *saved = s->mcc[ch];
                uint64_t mcc = MCC(ch);

                if (!(saved[MCC_LANES / 4] & MCC_LANE(n)))
                    continue;
                byte_restore(io, mcc + MCC_LANE_EXTRA, saved[MCC_LANE_EXTRA / 4], n);
                byte_restore(io, mcc + MCC_LANES_MASK, saved[MCC_LANES_MASK / 4], n);
                set_bits(io, mcc + MCC_LANES, MCC_LANE_STRB(n));
                set_bits(io, mcc + MCC_LANES, MCC_LANE(n));
            }
    for (unsigned int ch = 0; ch < HV_S2R_T8142_MCC; ch++) {
        restore_if_changed(io, MCC(ch) + MCC_LANE_EXTRA, s->mcc[ch][MCC_LANE_EXTRA / 4]);
        restore_if_changed(io, MCC(ch) + MCC_LANES_MASK, s->mcc[ch][MCC_LANES_MASK / 4]);
    }

    s->cfg_lost = 0;
    for (unsigned int i = 0; i < HV_S2R_T8142_AMCC; i++) {
        /* Linux writes the third setting of the first plane only.  Say if another lost it. */
        if (i == 0)
            io->w64(io->ctx, AMCC_CFG(i) + 0x10, s->amcc_cfg[i][2]);
        else if (io->r64(io->ctx, AMCC_CFG(i) + 0x10) != s->amcc_cfg[i][2])
            s->cfg_lost |= BIT32(i);
        wr(io, AMCC_CFG(i) + AMCC_CFG_CTL, s->amcc_ctl[i]);
        io->w64(io->ctx, AMCC_CFG(i) + 0x8, s->amcc_cfg[i][1]);
        io->w64(io->ctx, AMCC_CFG(i), s->amcc_cfg[i][0]);
    }
}

static void cpm_on(const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < COUNT_OF(pwrgate_cpm); i++)
        set_bits(io, PWRGATE_BASE + pwrgate_cpm[i], PWRGATE_ON);
}

void hv_s2r_t8142_usb_down(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io)
{
    s->atc0[0] = rd(io, PS_AON_BASE + PS_AON_ATC0_USB);
    s->atc0[1] = rd(io, PS_AON_BASE + PS_AON_ATC0_AON);
    s->atc0[2] = rd(io, PS_BASE + PS_ATC0_COMMON);
    ps_lower(io, PS_AON_BASE + PS_AON_ATC0_USB);
    ps_lower(io, PS_AON_BASE + PS_AON_ATC0_AON);
    ps_lower(io, PS_BASE + PS_ATC0_COMMON);
}

void hv_s2r_t8142_memory_down(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io)
{
    mem_save(s, io);
    mem_stop(io);
    s->mem_clk = rd(io, MEM_CLK);
    wr(io, MEM_CLK, MEM_CLK_SLEEP);
    clk_save(s, io);

    /* The AP's vote for the memory clock goes, between the power managers' gates. */
    cpm_on(io);
    cpm_on(io);
    rd(io, VOTER_AP);
    wr(io, VOTER_AP, 0);
    rd(io, VOTER_AP + 4);
    cpm_on(io);
}

void hv_s2r_t8142_pwrgate_enable(const struct hv_s2r_t8142_io *io)
{
    for (unsigned int i = 0; i < COUNT_OF(pwrgate_wake); i++)
        set_bits(io, PWRGATE_BASE + pwrgate_wake[i], PWRGATE_ON);
}

void hv_s2r_t8142_power_down(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io)
{
    hv_s2r_t8142_pwrgate_enable(io);
    for (unsigned int i = 0; i < COUNT_OF(cluster_words); i++)
        wr(io, CLUSTER_BASE + cluster_words[i],
           rd(io, CLUSTER_BASE + cluster_words[i]) & ~CLUSTER_ON);

    s->still_on = 0;
    for (unsigned int i = 0; i < COUNT_OF(quiesce_words); i++)
        if (PS_ACTUAL(rd(io, PS_BASE + quiesce_words[i])))
            s->still_on |= BIT32(i);

    wr(io, CLLT_BASE + CLLT_EARLY_WAKE, rd(io, CLLT_BASE + CLLT_EARLY_WAKE) & ~CLLT_EARLY_WAKE_M);

    for (unsigned int i = 0; i < COUNT_OF(ps_words); i++)
        s->ps[i] = rd(io, PS_BASE + ps_words[i]);
    for (unsigned int i = 0; i < COUNT_OF(ps_aon_words); i++)
        s->ps_aon[i] = rd(io, PS_AON_BASE + ps_aon_words[i]);
}

void hv_s2r_t8142_up(struct hv_s2r_t8142 *s, const struct hv_s2r_t8142_io *io)
{
    uint32_t sep;

    s->cluster_late = 0;
    for (unsigned int i = 0; i < COUNT_OF(cluster_words); i++) {
        set_bits(io, CLUSTER_BASE + cluster_words[i], CLUSTER_ON);
        if (wait_for(io, CLUSTER_BASE + cluster_words[i], CLUSTER_BUSY, 0, CLUSTER_WAIT_US))
            s->cluster_late |= BIT32(i);
    }
    for (unsigned int i = 0; i < COUNT_OF(pwrgate_wake); i++)
        set_bits(io, PWRGATE_BASE + pwrgate_wake[i], PWRGATE_ON);

    ps_rewake(s, io);
    /* Already off when the words were recorded, so not among those. */
    ps_restore(io, PS_BASE + PS_ATC0_COMMON, s->atc0[2]);
    ps_restore(io, PS_AON_BASE + PS_AON_ATC0_AON, s->atc0[1]);
    ps_restore(io, PS_AON_BASE + PS_AON_ATC0_USB, s->atc0[0]);
    sep = rd(io, PS_BASE + PS_SEP);
    if (sep & PS_DEV_DISABLE)
        wr(io, PS_BASE + PS_SEP, sep & ~PS_DEV_DISABLE);

    clk_restore(s, io);
    cpm_on(io);
    mem_restore(s, io);
}
